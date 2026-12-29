// SPDX-License-Identifier: Zlib
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_pm.c: system suspend and resume for GHCI GPUs.
 *
 * Pre-allocates host backup pages for local VRAM BOs during PM_SUSPEND_PREPARE,
 * suspends KMS displays and drains scheduler jobs, backs up unprotected VRAM
 * via CMD_COPY_BUFFER (Session 0 MMU windows when CAP_MMU == 1, direct physical
 * addresses without CMD_VM_MAP when flat with VRAM), halts the CP, and detects
 * register survival vs power loss on resume.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/jiffies.h>
#include <linux/mm.h>
#include <linux/pci.h>
#include <linux/pm.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/suspend.h>

#include <drm/drm_modeset_helper.h>
#include <drm/drm_print.h>

#include "ghci_drv.h"
#include "ghci_pm_calc.h"

#define GHCI_PM_CHUNK_MAX		(8u << 20)
#define GHCI_PM_KVA_SRC			GHCI_VA_START
#define GHCI_PM_KVA_DST			(GHCI_VA_START + GHCI_PM_CHUNK_MAX)
#define GHCI_PM_COPY_WAIT_MS		10000u
#define GHCI_PM_JOB_DRAIN_MS		5000u
#define GHCI_PM_MAX_RETRIES		3u

struct ghci_vram_backup {
	struct list_head node;
	struct ghci_bo *bo;
	u64 vram_pa;
	u64 size;
	bool protected;
	struct page **pages;
	unsigned int nr_pages;
	struct sg_table sgt;
	bool sgt_alloc;
	bool dma_mapped;
	struct ghci_pm_span *host_spans;
	size_t num_host_spans;
};

/* ---- VRAM backup memory lifecycle ---- */

static void ghci_vram_backup_free_one(struct ghci_device *gdev,
				      struct ghci_vram_backup *entry)
{
	unsigned int i;

	if (entry->dma_mapped)
		dma_unmap_sgtable(gdev->dev, &entry->sgt,
				  DMA_BIDIRECTIONAL, 0);
	if (entry->sgt_alloc)
		sg_free_table(&entry->sgt);
	if (entry->pages) {
		for (i = 0; i < entry->nr_pages; i++) {
			if (entry->pages[i])
				__free_page(entry->pages[i]);
		}
		kvfree(entry->pages);
	}
	kvfree(entry->host_spans);
	if (entry->bo)
		drm_gem_object_put(&entry->bo->base.base);
	kfree(entry);
}

static void ghci_vram_free_backups(struct ghci_device *gdev)
{
	struct ghci_vram_backup *entry;
	struct ghci_vram_backup *tmp;

	mutex_lock(&gdev->pm_backup_lock);
	list_for_each_entry_safe(entry, tmp, &gdev->pm_backups, node) {
		list_del(&entry->node);
		ghci_vram_backup_free_one(gdev, entry);
	}
	gdev->pm_backed_up = false;
	gdev->pm_prepare_err = 0;
	mutex_unlock(&gdev->pm_backup_lock);
}

static bool ghci_pm_host_span_valid(const struct ghci_device *gdev,
				    u64 addr, u64 len)
{
	u64 end;

	if (len == 0u)
		return true;
	if (check_add_overflow(addr, len, &end))
		return false;
	if (gdev->host_limit && end > gdev->host_limit)
		return false;
	if (gdev->local_size &&
	    addr < gdev->local_base + gdev->local_size &&
	    end > gdev->local_base)
		return false;
	return true;
}

static int ghci_vram_backup_alloc_host(struct ghci_device *gdev,
				       struct ghci_vram_backup *entry)
{
	gfp_t gfp;
	struct scatterlist *sg;
	unsigned int i;
	size_t idx;
	int ret;

	entry->nr_pages = (unsigned int)DIV_ROUND_UP_ULL(entry->size, PAGE_SIZE);
	if (entry->nr_pages == 0u)
		return 0;

	entry->pages = kvcalloc(entry->nr_pages, sizeof(*entry->pages),
				GFP_KERNEL);
	if (!entry->pages)
		return -ENOMEM;

	gfp = GFP_KERNEL;
	if (gdev->dma_bits <= 32u ||
	    (gdev->host_limit != 0u && gdev->host_limit <= (1ULL << 32)))
		gfp |= __GFP_DMA32;

	for (i = 0; i < entry->nr_pages; i++) {
		entry->pages[i] = alloc_page(gfp);
		if (!entry->pages[i])
			return -ENOMEM;
	}

	ret = sg_alloc_table_from_pages(&entry->sgt, entry->pages,
					entry->nr_pages, 0,
					(unsigned long)entry->size, GFP_KERNEL);
	if (ret)
		return ret;
	entry->sgt_alloc = true;

	ret = dma_map_sgtable(gdev->dev, &entry->sgt, DMA_BIDIRECTIONAL, 0);
	if (ret)
		return ret;
	entry->dma_mapped = true;

	entry->host_spans = kvcalloc(entry->sgt.nents,
				     sizeof(*entry->host_spans), GFP_KERNEL);
	if (!entry->host_spans)
		return -ENOMEM;

	idx = 0u;
	for_each_sgtable_dma_sg(&entry->sgt, sg, i) {
		u64 addr = (u64)sg_dma_address(sg);
		u64 len = (u64)sg_dma_len(sg);

		if (!ghci_pm_host_span_valid(gdev, addr, len))
			return -ERANGE;
		entry->host_spans[idx].addr = addr;
		entry->host_spans[idx].len = len;
		idx++;
	}
	entry->num_host_spans = idx;
	return 0;
}

/* Pre-allocates host backup buffers for all live local VRAM BOs. */
static int ghci_vram_prepare_backups(struct ghci_device *gdev)
{
	struct drm_mm_node *node;
	struct ghci_vram_backup *entry;
	struct ghci_vram_backup *tmp;
	LIST_HEAD(local_list);
	int ret;

	if (!gdev->vram_mm_init || gdev->local_size == 0u)
		return 0;

	mutex_lock(&gdev->pm_backup_lock);
	if (!list_empty(&gdev->pm_backups)) {
		mutex_unlock(&gdev->pm_backup_lock);
		return 0;
	}
	mutex_unlock(&gdev->pm_backup_lock);

	/* Snapshot live VRAM BOs under vram_lock with GEM references held. */
	mutex_lock(&gdev->vram_lock);
	drm_mm_for_each_node(node, &gdev->vram_mm) {
		struct ghci_bo *bo;

		/* Skip firmware reservations and page-table blocks; only BOs are backed up. */
		if (!ghci_vram_node_needs_backup(node->color))
			continue;

		bo = container_of(node, struct ghci_bo, vram_node);
		if (!kref_get_unless_zero(&bo->base.base.refcount))
			continue;

		entry = kzalloc(sizeof(*entry), GFP_ATOMIC);
		if (!entry) {
			drm_gem_object_put(&bo->base.base);
			mutex_unlock(&gdev->vram_lock);
			ret = -ENOMEM;
			goto err_free;
		}
		entry->bo = bo;
		entry->vram_pa = node->start;
		entry->size = bo->base.base.size;
		list_add_tail(&entry->node, &local_list);
	}
	mutex_unlock(&gdev->vram_lock);

	/* Classify protection and allocate host backup pages sleepably. */
	list_for_each_entry(entry, &local_list, node) {
		mutex_lock(&entry->bo->lock);
		entry->protected = (entry->bo->prot_maps != 0u);
		mutex_unlock(&entry->bo->lock);

		if (entry->protected)
			continue;

		ret = ghci_vram_backup_alloc_host(gdev, entry);
		if (ret)
			goto err_free;
	}

	mutex_lock(&gdev->pm_backup_lock);
	list_splice_tail(&local_list, &gdev->pm_backups);
	gdev->pm_prepare_err = 0;
	mutex_unlock(&gdev->pm_backup_lock);
	return 0;

err_free:
	list_for_each_entry_safe(entry, tmp, &local_list, node) {
		list_del(&entry->node);
		ghci_vram_backup_free_one(gdev, entry);
	}
	return ret;
}

/* Marks all protected client VMs INNOCENT when protected VRAM cannot be saved. */
static void ghci_pm_invalidate_protected_vms(struct ghci_device *gdev)
{
	struct ghci_vm *vm;

	mutex_lock(&gdev->vm_list_lock);
	list_for_each_entry(vm, &gdev->vm_list, dev_node) {
		if (vm->protected)
			ghci_vm_mark_innocent(vm);
	}
	mutex_unlock(&gdev->vm_list_lock);
}

/* ---- CMD_COPY_BUFFER execution (MMU Session 0 and flat physical) ---- */

/* Unmaps a Session 0 KVA range under vm_comp_lock and ring_lock, freeing PTs. */
static int ghci_pm_unmap_kva_locked(struct ghci_device *gdev, u64 kva, u64 len)
{
	GhciVmUnmapComp *comp;
	u32 pkt[12 + 6];
	u64 epoch;
	u64 seq;
	u32 written;
	u32 i;
	int ret;

	comp = gdev->vm_comp_buf;
	memset(comp, 0, PAGE_SIZE);
	wmb();

	pkt[0] = GHCI_MAKE_HEADER(GHCI_CMD_VM_UNMAP, 12, 0);
	pkt[1] = GHCI_SESSION_KERNEL;
	pkt[2] = 0u;
	pkt[3] = 0u;
	pkt[4] = lower_32_bits(kva);
	pkt[5] = upper_32_bits(kva);
	pkt[6] = lower_32_bits(len);
	pkt[7] = upper_32_bits(len);
	pkt[8] = lower_32_bits(gdev->vm_comp_dma);
	pkt[9] = upper_32_bits(gdev->vm_comp_dma);
	pkt[10] = PAGE_SIZE;
	pkt[11] = 0u;

	epoch = atomic64_read(&gdev->reset_epoch);
	seq = gdev->fence_emitted + 1u;
	ghci_fence_packet(gdev, &pkt[12], seq);

	ret = ghci_ring_emit_locked(gdev, pkt, ARRAY_SIZE(pkt));
	if (ret)
		return ret;
	gdev->fence_emitted = seq;

	mutex_unlock(&gdev->ring_lock);
	ret = ghci_fence_wait_epoch(gdev, seq, epoch, GHCI_PM_COPY_WAIT_MS);
	mutex_lock(&gdev->ring_lock);
	if (ret)
		return ret;

	dma_rmb();
	written = le32_to_cpu(READ_ONCE(comp->written_count));
	if (written > (PAGE_SIZE - sizeof(*comp)) / sizeof(GhciVmUnmapEntry))
		written = (PAGE_SIZE - sizeof(*comp)) / sizeof(GhciVmUnmapEntry);

	for (i = 0; i < written; i++) {
		u64 pa = le64_to_cpu(READ_ONCE(comp->entries[i].pa));
		u32 bytes = le32_to_cpu(READ_ONCE(comp->entries[i].bytes));

		if (pa != 0u && bytes != 0u)
			ghci_pt_free(gdev, pa, bytes);
	}

	return 0;
}

/* Maps one contiguous physical span into Session 0 KVA under vm_comp_lock + ring_lock. */
static int ghci_pm_map_kva_locked(struct ghci_device *gdev, u64 kva, u64 pa,
				  u64 len, u32 vm_flags, u64 pt_pa,
				  u32 pt_bytes, u32 *used_out)
{
	GhciVmMapComp *comp;
	u32 pkt[16 + 6];
	u64 epoch;
	u64 seq;
	u32 status;
	u32 used;
	int ret;

	comp = gdev->vm_comp_buf;
	memset(comp, 0, sizeof(*comp));
	wmb();

	pkt[0] = GHCI_MAKE_HEADER(GHCI_CMD_VM_MAP, 16, 0);
	pkt[1] = GHCI_SESSION_KERNEL;
	pkt[2] = vm_flags;
	pkt[3] = 0u;
	pkt[4] = lower_32_bits(kva);
	pkt[5] = upper_32_bits(kva);
	pkt[6] = lower_32_bits(pa);
	pkt[7] = upper_32_bits(pa);
	pkt[8] = lower_32_bits(len);
	pkt[9] = upper_32_bits(len);
	pkt[10] = lower_32_bits(pt_pa);
	pkt[11] = upper_32_bits(pt_pa);
	pkt[12] = pt_bytes;
	pkt[13] = 0u;
	pkt[14] = lower_32_bits(gdev->vm_comp_dma);
	pkt[15] = upper_32_bits(gdev->vm_comp_dma);

	epoch = atomic64_read(&gdev->reset_epoch);
	seq = gdev->fence_emitted + 1u;
	ghci_fence_packet(gdev, &pkt[16], seq);

	ret = ghci_ring_emit_locked(gdev, pkt, ARRAY_SIZE(pkt));
	if (ret)
		return ret;
	gdev->fence_emitted = seq;

	mutex_unlock(&gdev->ring_lock);
	ret = ghci_fence_wait_epoch(gdev, seq, epoch, GHCI_PM_COPY_WAIT_MS);
	mutex_lock(&gdev->ring_lock);
	if (ret)
		return ret;

	dma_rmb();
	status = le32_to_cpu(READ_ONCE(comp->status));
	used = le32_to_cpu(READ_ONCE(comp->used_bytes));
	if (used_out)
		*used_out = used;
	if (status != GHCI_VM_MAP_OK)
		return -EIO;
	return 0;
}

/* Executes one contiguous copy through Session 0 MMU windows (CAP_MMU == 1). */
static int ghci_pm_copy_op_mmu(struct ghci_device *gdev,
			       const struct ghci_pm_copy_op *op)
{
	u32 tbl_bytes;
	u32 tbl_align;
	u32 pt_bytes;
	u64 pt_src = 0u;
	u64 pt_dst = 0u;
	u32 used_src = 0u;
	u32 used_dst = 0u;
	bool mapped_src = false;
	bool mapped_dst = false;
	u32 pkt[1 + 2 + 8 + 6];
	u32 idx;
	u64 epoch;
	u64 seq;
	int ret;

	tbl_bytes = gdev->table_page_bytes ? gdev->table_page_bytes : PAGE_SIZE;
	tbl_align = gdev->table_page_align ? gdev->table_page_align : PAGE_SIZE;
	pt_bytes = max_t(u32, 8u, (u32)(DIV_ROUND_UP_ULL(op->len, 2ULL << 20) + 4ULL)) *
		   tbl_bytes;

	/* Pre-allocate PT memory with GFP_KERNEL outside vm_comp_lock. */
	ret = ghci_pt_alloc_session(gdev, GHCI_SESSION_KERNEL, false,
				    pt_bytes, tbl_align, &pt_src);
	if (ret)
		return ret;
	ret = ghci_pt_alloc_session(gdev, GHCI_SESSION_KERNEL, false,
				    pt_bytes, tbl_align, &pt_dst);
	if (ret) {
		ghci_pt_free(gdev, pt_src, pt_bytes);
		return ret;
	}

	mutex_lock(&gdev->vm_comp_lock);
	mutex_lock(&gdev->ring_lock);
	if (!READ_ONCE(gdev->running)) {
		ret = -ENODEV;
		goto out_unlock;
	}

	(void)ghci_pm_unmap_kva_locked(gdev, GHCI_PM_KVA_SRC, GHCI_PM_CHUNK_MAX);
	(void)ghci_pm_unmap_kva_locked(gdev, GHCI_PM_KVA_DST, GHCI_PM_CHUNK_MAX);

	ret = ghci_pm_map_kva_locked(gdev, GHCI_PM_KVA_SRC, op->src, op->len,
				     GHCI_VM_FLAG_READ, pt_src, pt_bytes,
				     &used_src);
	if (used_src < pt_bytes)
		ghci_pt_free(gdev, pt_src + used_src, pt_bytes - used_src);
	pt_src = 0u;
	if (ret)
		goto out_unlock;
	mapped_src = true;

	ret = ghci_pm_map_kva_locked(gdev, GHCI_PM_KVA_DST, op->dst, op->len,
				     GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
				     pt_dst, pt_bytes, &used_dst);
	if (used_dst < pt_bytes)
		ghci_pt_free(gdev, pt_dst + used_dst, pt_bytes - used_dst);
	pt_dst = 0u;
	if (ret)
		goto out_unmap;
	mapped_dst = true;

	if (!READ_ONCE(gdev->running)) {
		ret = -ENODEV;
		goto out_unmap;
	}

	idx = 0u;
	if (gdev->active_session != GHCI_SESSION_KERNEL)
		pkt[idx++] = GHCI_MAKE_HEADER(GHCI_CMD_END_RENDER_PASS, 1, 0);
	pkt[idx++] = GHCI_MAKE_HEADER(GHCI_CMD_BIND_SESSION, 2, 0);
	pkt[idx++] = GHCI_SESSION_KERNEL;
	pkt[idx++] = GHCI_MAKE_HEADER(GHCI_CMD_COPY_BUFFER, 8, 0);
	pkt[idx++] = lower_32_bits(GHCI_PM_KVA_SRC);
	pkt[idx++] = upper_32_bits(GHCI_PM_KVA_SRC);
	pkt[idx++] = lower_32_bits(GHCI_PM_KVA_DST);
	pkt[idx++] = upper_32_bits(GHCI_PM_KVA_DST);
	pkt[idx++] = op->len;
	pkt[idx++] = GHCI_COPY_BUFFER_FLAG_FLUSH_SRC |
		     GHCI_COPY_BUFFER_FLAG_FLUSH_DST;
	pkt[idx++] = 0u;

	epoch = atomic64_read(&gdev->reset_epoch);
	seq = gdev->fence_emitted + 1u;
	ghci_fence_packet(gdev, &pkt[idx], seq);
	idx += 6u;

	ret = ghci_ring_emit_locked(gdev, pkt, idx);
	if (!ret) {
		gdev->active_session = GHCI_SESSION_KERNEL;
		gdev->fence_emitted = seq;
		mutex_unlock(&gdev->ring_lock);
		ret = ghci_fence_wait_epoch(gdev, seq, epoch,
					    GHCI_PM_COPY_WAIT_MS);
		mutex_lock(&gdev->ring_lock);
	}

out_unmap:
	if (mapped_dst && READ_ONCE(gdev->running))
		(void)ghci_pm_unmap_kva_locked(gdev, GHCI_PM_KVA_DST, op->len);
	if (mapped_src && READ_ONCE(gdev->running))
		(void)ghci_pm_unmap_kva_locked(gdev, GHCI_PM_KVA_SRC, op->len);

out_unlock:
	mutex_unlock(&gdev->ring_lock);
	mutex_unlock(&gdev->vm_comp_lock);

	if (pt_src)
		ghci_pt_free(gdev, pt_src, pt_bytes);
	if (pt_dst)
		ghci_pt_free(gdev, pt_dst, pt_bytes);
	return ret;
}

/*
 * Executes one contiguous copy using direct physical addresses (CAP_MMU == 0).
 * Never emits CMD_VM_MAP on flat-VRAM hardware.
 */
static int ghci_pm_copy_op_flat(struct ghci_device *gdev,
				const struct ghci_pm_copy_op *op)
{
	u32 pkt[1 + 8 + 6];
	u64 epoch;
	u64 seq;
	int ret;

	mutex_lock(&gdev->ring_lock);
	if (!READ_ONCE(gdev->running)) {
		mutex_unlock(&gdev->ring_lock);
		return -ENODEV;
	}

	epoch = atomic64_read(&gdev->reset_epoch);
	seq = gdev->fence_emitted + 1u;

	pkt[0] = GHCI_MAKE_HEADER(GHCI_CMD_END_RENDER_PASS, 1, 0);
	pkt[1] = GHCI_MAKE_HEADER(GHCI_CMD_COPY_BUFFER, 8, 0);
	pkt[2] = lower_32_bits(op->src);
	pkt[3] = upper_32_bits(op->src);
	pkt[4] = lower_32_bits(op->dst);
	pkt[5] = upper_32_bits(op->dst);
	pkt[6] = op->len;
	pkt[7] = GHCI_COPY_BUFFER_FLAG_FLUSH_SRC |
		 GHCI_COPY_BUFFER_FLAG_FLUSH_DST;
	pkt[8] = 0u;
	ghci_fence_packet(gdev, &pkt[9], seq);

	ret = ghci_ring_emit_locked(gdev, pkt, ARRAY_SIZE(pkt));
	if (!ret)
		gdev->fence_emitted = seq;
	mutex_unlock(&gdev->ring_lock);
	if (ret)
		return ret;

	return ghci_fence_wait_epoch(gdev, seq, epoch, GHCI_PM_COPY_WAIT_MS);
}

static int ghci_pm_copy_vram_bo(struct ghci_device *gdev,
				const struct ghci_vram_backup *entry,
				bool to_host)
{
	struct ghci_pm_span vram_span;
	const struct ghci_pm_span *src_spans;
	size_t num_src;
	const struct ghci_pm_span *dst_spans;
	size_t num_dst;
	struct ghci_pm_copy_iter it;
	struct ghci_pm_copy_op op;
	int ret;

	vram_span.addr = entry->vram_pa;
	vram_span.len = entry->size;

	if (to_host) {
		src_spans = &vram_span;
		num_src = 1u;
		dst_spans = entry->host_spans;
		num_dst = entry->num_host_spans;
	} else {
		src_spans = entry->host_spans;
		num_src = entry->num_host_spans;
		dst_spans = &vram_span;
		num_dst = 1u;
	}

	ret = ghci_pm_copy_iter_init(&it, src_spans, num_src,
				     dst_spans, num_dst,
				     entry->size, GHCI_PM_CHUNK_MAX);
	if (ret)
		return ret;

	while (ghci_pm_copy_next(&it, &op)) {
		if (ghci_has_walker(gdev))
			ret = ghci_pm_copy_op_mmu(gdev, &op);
		else
			ret = ghci_pm_copy_op_flat(gdev, &op);
		if (ret)
			return ret;
	}

	return 0;
}

/* Copies all unprotected VRAM BOs to host backup pages (with reset retry). */
static int ghci_vram_backup(struct ghci_device *gdev)
{
	struct ghci_vram_backup *entry;
	bool saw_protected;
	u32 attempt;
	int ret;

	if (!gdev->vram_mm_init || gdev->local_size == 0u)
		return 0;

	/* Fail here if pre-allocation already ran out of pages during prepare. */
	mutex_lock(&gdev->pm_backup_lock);
	ret = gdev->pm_prepare_err;
	mutex_unlock(&gdev->pm_backup_lock);
	if (ret)
		return ret;

	/* Ensure backups exist even if PM_SUSPEND_PREPARE did not run. */
	ret = ghci_vram_prepare_backups(gdev);
	if (ret)
		return ret;

	for (attempt = 0; attempt < GHCI_PM_MAX_RETRIES; attempt++) {
		saw_protected = false;
		ret = 0;

		mutex_lock(&gdev->pm_backup_lock);
		list_for_each_entry(entry, &gdev->pm_backups, node) {
			if (entry->protected) {
				saw_protected = true;
				continue;
			}
			ret = ghci_pm_copy_vram_bo(gdev, entry, true);
			if (ret)
				break;
		}
		if (ret == 0)
			gdev->pm_backed_up = true;
		mutex_unlock(&gdev->pm_backup_lock);

		if (ret == 0) {
			if (saw_protected)
				ghci_pm_invalidate_protected_vms(gdev);
			return 0;
		}

		flush_work(&gdev->fault_work);
		if (!READ_ONCE(gdev->running))
			break;
	}

	return ret ? ret : -EIO;
}

/* Restores backed-up VRAM BOs from host pages after cold resume. */
static int ghci_vram_restore(struct ghci_device *gdev)
{
	struct ghci_vram_backup *entry;
	int ret = 0;

	if (!gdev->vram_mm_init || gdev->local_size == 0u)
		return 0;

	mutex_lock(&gdev->pm_backup_lock);
	if (!gdev->pm_backed_up) {
		mutex_unlock(&gdev->pm_backup_lock);
		return 0;
	}

	list_for_each_entry(entry, &gdev->pm_backups, node) {
		if (entry->protected)
			continue;
		ret = ghci_pm_copy_vram_bo(gdev, entry, false);
		if (ret)
			break;
	}
	mutex_unlock(&gdev->pm_backup_lock);
	return ret;
}

/* ---- Display and scheduler helpers ---- */

static void ghci_pm_cancel_display_works(struct ghci_device *gdev)
{
	u32 i;

	if (!READ_ONCE(gdev->has_display) || !gdev->dcs)
		return;

	for (i = 0; i < gdev->display_count; i++) {
		struct ghci_dc *dc = &gdev->dcs[i];

		cancel_delayed_work_sync(&dc->hpd_work);
		cancel_work_sync(&dc->push_work);
		cancel_work_sync(&dc->heal_work);
		cancel_delayed_work_sync(&dc->watch);
		hrtimer_cancel(&dc->dark_timer);
	}
}

static int ghci_pm_drain_sched(struct ghci_device *gdev)
{
	unsigned long deadline;
	unsigned long flags;

	if (!READ_ONCE(gdev->sched_ready))
		return 0;

	drm_sched_wqueue_stop(&gdev->sched);
	deadline = jiffies + msecs_to_jiffies(GHCI_PM_JOB_DRAIN_MS);

	for (;;) {
		bool empty;

		if (gdev->polled)
			ghci_fence_process(gdev);

		spin_lock_irqsave(&gdev->sched.job_list_lock, flags);
		empty = list_empty(&gdev->sched.pending_list);
		spin_unlock_irqrestore(&gdev->sched.job_list_lock, flags);
		if (empty)
			return 0;

		if (time_after(jiffies, deadline))
			return -EBUSY;

		usleep_range(500, 2000);
	}
}

static void ghci_pm_stop_poll(struct ghci_device *gdev)
{
	unsigned long flags;

	if (!gdev->polled)
		return;

	spin_lock_irqsave(&gdev->fence_lock, flags);
	gdev->poll_stopped = true;
	spin_unlock_irqrestore(&gdev->fence_lock, flags);

	hrtimer_cancel(&gdev->poll_timer);

	spin_lock_irqsave(&gdev->fence_lock, flags);
	gdev->poll_running = false;
	gdev->poll_requested = false;
	spin_unlock_irqrestore(&gdev->fence_lock, flags);
}

static void ghci_pm_resume_poll(struct ghci_device *gdev)
{
	unsigned long flags;

	if (!gdev->polled)
		return;

	spin_lock_irqsave(&gdev->fence_lock, flags);
	gdev->poll_stopped = false;
	spin_unlock_irqrestore(&gdev->fence_lock, flags);
	ghci_sched_kick_poll(gdev);
}

static void ghci_pm_resume_displays_locked(struct ghci_device *gdev,
					   bool state_lost)
{
	u32 i;

	lockdep_assert_held(&gdev->reset_lock);

	if (!READ_ONCE(gdev->has_display) || !gdev->dcs)
		return;

	mutex_lock(&gdev->ring_lock);
	ghci_disp_reset_begin(gdev);
	atomic64_inc(&gdev->reset_epoch);
	mutex_unlock(&gdev->ring_lock);

	for (i = 0; i < gdev->display_count; i++)
		ghci_dc_mark(&gdev->dcs[i], GHCI_MARK_RESUME, 0u);

	ghci_disp_restore(gdev, state_lost);
}

/* ---- PM ops and notifier ---- */

static int ghci_pm_suspend(struct device *dev)
{
	struct ghci_device *gdev;
	bool kms_suspended = false;
	bool disp_suspended = false;
	bool sched_stopped = false;
	int ret;

	gdev = dev_get_drvdata(dev);
	if (!gdev)
		return 0;

	/* 1. Turn off displays via DRM atomic helper. */
	if (READ_ONCE(gdev->has_display) && gdev->kms_ready) {
		ret = drm_mode_config_helper_suspend(&gdev->drm);
		if (ret) {
			drm_err(&gdev->drm, "KMS suspend failed (%d)\n", ret);
			return -EBUSY;
		}
		kms_suspended = true;
	}

	/* 2. Mark all displays SUSPENDED and flush/cancel all display works. */
	if (READ_ONCE(gdev->has_display) && gdev->dcs) {
		mutex_lock(&gdev->reset_lock);
		ghci_disp_suspend(gdev);
		mutex_unlock(&gdev->reset_lock);
		ghci_pm_cancel_display_works(gdev);
		disp_suspended = true;
	}

	/* 3. Stop new scheduler submissions and wait for in-flight jobs. */
	ret = ghci_pm_drain_sched(gdev);
	if (ret) {
		drm_err(&gdev->drm, "in-flight GPU jobs did not drain before suspend\n");
		sched_stopped = true;
		goto err_unwind;
	}
	sched_stopped = true;

	flush_work(&gdev->fault_work);

	/* 4. Back up VRAM to pre-allocated host pages for non-s2idle sleep. */
	if (pm_suspend_target_state != PM_SUSPEND_TO_IDLE) {
		ret = ghci_vram_backup(gdev);
		if (ret) {
			drm_err(&gdev->drm, "VRAM backup failed (%d)\n", ret);
			goto err_unwind;
		}
	}

	/* 5. Stop CP and clear Bus Master Enable under reset_lock. */
	mutex_lock(&gdev->reset_lock);
	ghci_pm_stop_poll(gdev);
	mutex_lock(&gdev->ring_lock);
	ghci_hw_pm_halt_cp(gdev);
	mutex_unlock(&gdev->ring_lock);
	mutex_unlock(&gdev->reset_lock);

#ifdef CONFIG_PCI
	if (dev_is_pci(dev) && pm_suspend_target_state == PM_SUSPEND_TO_IDLE) {
		/* Save state early so PCI core leaves the function in D0. */
		pci_save_state(to_pci_dev(dev));
	}
#endif

	return 0;

err_unwind:
	if (disp_suspended) {
		mutex_lock(&gdev->reset_lock);
		ghci_pm_resume_displays_locked(gdev, false);
		mutex_unlock(&gdev->reset_lock);
	}
	if (sched_stopped && READ_ONCE(gdev->sched_ready))
		drm_sched_wqueue_start(&gdev->sched);
	if (kms_suspended)
		(void)drm_mode_config_helper_resume(&gdev->drm);
	return -EBUSY;
}

static int ghci_pm_resume(struct device *dev)
{
	struct ghci_device *gdev;
	bool state_lost;
	int ret = 0;

	gdev = dev_get_drvdata(dev);
	if (!gdev)
		return 0;

#ifdef CONFIG_PCI
	if (dev_is_pci(dev)) {
		struct pci_dev *pdev = to_pci_dev(dev);

		pci_restore_state(pdev);
		ret = pci_enable_device(pdev);
		if (ret) {
			drm_err(&gdev->drm,
				"pci_enable_device failed on resume (%d)\n",
				ret);
			mutex_lock(&gdev->reset_lock);
			goto err_fail;
		}
	}
#endif

	mutex_lock(&gdev->reset_lock);

	state_lost = !ghci_hw_pm_regs_intact(gdev);
	if (!state_lost) {
		ret = ghci_hw_pm_resume_warm(gdev);
		if (ret) {
			drm_warn(&gdev->drm,
				 "warm resume failed (%d); falling back to cold reset\n",
				 ret);
			state_lost = true;
		}
	}

	if (state_lost) {
		ret = ghci_hw_pm_resume_cold(gdev);
		if (ret) {
			drm_err(&gdev->drm, "cold resume failed (%d)\n", ret);
			goto err_fail;
		}

		ret = ghci_vram_restore(gdev);
		if (ret) {
			drm_err(&gdev->drm, "VRAM restore failed (%d)\n", ret);
			goto err_fail;
		}

		(void)ghci_vm_replay_all(gdev);
	}

	/* Synchronize settled_epoch and restore display controllers. */
	ghci_pm_resume_displays_locked(gdev, state_lost);

	ghci_pm_resume_poll(gdev);
	if (READ_ONCE(gdev->sched_ready))
		drm_sched_wqueue_start(&gdev->sched);

	mutex_unlock(&gdev->reset_lock);

	ghci_vram_free_backups(gdev);

	if (READ_ONCE(gdev->has_display) && gdev->kms_ready) {
		ret = drm_mode_config_helper_resume(&gdev->drm);
		if (ret)
			drm_err(&gdev->drm, "KMS resume failed (%d)\n", ret);
	}

	return ret;

err_fail:
	/* Stop the CP if cold resume restarted it before VRAM restore failed. */
	if (READ_ONCE(gdev->running)) {
		mutex_lock(&gdev->ring_lock);
		ghci_hw_pm_halt_cp(gdev);
		mutex_unlock(&gdev->ring_lock);
	}
	ghci_fence_abort_all(gdev, -ENODEV);
	wake_up_all(&gdev->fence_wq);
	ghci_disp_reset_failed(gdev);
	/* Restart the scheduler so pending and new jobs complete with -ENODEV. */
	if (READ_ONCE(gdev->sched_ready))
		drm_sched_wqueue_start(&gdev->sched);
	mutex_unlock(&gdev->reset_lock);
	ghci_vram_free_backups(gdev);

	/*
	 * The displays are dead and refuse the commit; this drops the state
	 * saved by the suspend and what it refers to. ret stays the first error.
	 */
	if (READ_ONCE(gdev->has_display) && gdev->kms_ready)
		(void)drm_mode_config_helper_resume(&gdev->drm);
	return ret;
}

DEFINE_SIMPLE_DEV_PM_OPS(ghci_pm_ops, ghci_pm_suspend, ghci_pm_resume);

static int ghci_pm_notifier_fn(struct notifier_block *nb,
			       unsigned long action, void *data)
{
	struct ghci_device *gdev;
	int ret;

	(void)data;
	gdev = container_of(nb, struct ghci_device, pm_nb);

	switch (action) {
	case PM_SUSPEND_PREPARE:
		/*
		 * s2idle does not back up VRAM and pm_suspend_target_state is
		 * not set yet at prepare time; record the error and warn here,
		 * then fail in ghci_vram_backup() if a deeper sleep is entered.
		 */
		ret = ghci_vram_prepare_backups(gdev);
		if (ret) {
			mutex_lock(&gdev->pm_backup_lock);
			gdev->pm_prepare_err = ret;
			mutex_unlock(&gdev->pm_backup_lock);
			drm_warn(&gdev->drm,
				 "unable to pre-allocate VRAM suspend backup (%d); non-s2idle suspend will fail\n",
				 ret);
		}
		break;

	case PM_HIBERNATION_PREPARE:
		ret = ghci_vram_prepare_backups(gdev);
		if (ret) {
			drm_err(&gdev->drm,
				"unable to allocate VRAM suspend backup (%d)\n",
				ret);
			return notifier_from_errno(ret);
		}
		break;

	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
		ghci_vram_free_backups(gdev);
		break;

	default:
		break;
	}

	return NOTIFY_DONE;
}

int ghci_pm_init(struct ghci_device *gdev)
{
	int ret;

	mutex_init(&gdev->pm_backup_lock);
	INIT_LIST_HEAD(&gdev->pm_backups);
	gdev->pm_nb.notifier_call = ghci_pm_notifier_fn;

	ret = register_pm_notifier(&gdev->pm_nb);
	if (ret)
		return ret;

	gdev->pm_nb_registered = true;
	return 0;
}

void ghci_pm_fini(struct ghci_device *gdev)
{
	if (gdev->pm_nb_registered) {
		unregister_pm_notifier(&gdev->pm_nb);
		gdev->pm_nb_registered = false;
	}
	ghci_vram_free_backups(gdev);
}
