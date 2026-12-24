// SPDX-License-Identifier: Zlib
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_vm.c: GPU virtual memory, MMU sessions (1..15), and VM_BIND (ghci.md
 * 11.2, 11.6).
 *
 * Each MMU VM owns a hardware session ID in 1..15 (0 is kernel-reserved) and
 * an RB-tree of non-overlapping mapped GPU virtual address ranges.  Page
 * table allocation and TLB invalidation are autonomous inside the CP; the
 * kernel emits CMD_SESSION_OPEN, CMD_VM_MAP, CMD_VM_UNMAP and
 * CMD_SESSION_CLOSE onto the command ring and holds GEM object references
 * until after the post-UNMAP CMD_FENCE signals (ghci.md 6.4).
 */

#include <linux/bitmap.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>

#include <drm/drm_gem.h>
#include <drm/drm_managed.h>
#include <drm/drm_print.h>

#include "ghci_drv.h"

#define GHCI_VM_OPEN_WAIT_MS	2000u

struct ghci_vma {
	struct rb_node node;
	struct list_head unref_node;
	u64 va;
	u64 size;
	u64 bo_offset;
	u32 vm_flags;
	struct drm_gem_object *obj;
};

static u32 ghci_compute_va_bits(const struct ghci_device *gdev)
{
	u32 ext_feat = ghci_caps_word(gdev, GHCI_CAPS_WORD_EXT_CAP_FEATURE);
	u32 enc;

	if (ext_feat)
		enc = GHCI_EXT_FEAT_VA_BITS(ext_feat);
	else
		enc = GHCI_BOOT_CAP_VA_BITS(gdev->boot_caps);

	return clamp_t(u32, 30u + enc, 30u, 40u);
}

int ghci_vm_init_dev(struct ghci_device *gdev)
{
	int ret;

	ret = drmm_mutex_init(&gdev->drm, &gdev->session_lock);
	if (ret)
		return ret;

	ret = drmm_mutex_init(&gdev->drm, &gdev->vm_list_lock);
	if (ret)
		return ret;

	INIT_LIST_HEAD(&gdev->vm_list);
	gdev->session_bitmap = BIT(0);	/* Session 0 is reserved for kernel. */
	memset(gdev->sessions, 0, sizeof(gdev->sessions));

	if (ghci_has_walker(gdev)) {
		u32 va_bits = ghci_compute_va_bits(gdev);

		gdev->va_start = GHCI_VA_START;
		gdev->va_end = 1ULL << va_bits;
	} else {
		gdev->va_start = 0;
		gdev->va_end = 0;
	}

	return 0;
}

static struct ghci_vma *ghci_vma_find_overlap(struct rb_root *root, u64 start,
					      u64 size)
{
	struct rb_node *node = root->rb_node;
	u64 end = start + size;

	while (node) {
		struct ghci_vma *vma = rb_entry(node, struct ghci_vma, node);

		if (end <= vma->va) {
			node = node->rb_left;
		} else if (start >= vma->va + vma->size) {
			node = node->rb_right;
		} else {
			return vma;
		}
	}

	return NULL;
}

static void ghci_vma_insert(struct rb_root *root, struct ghci_vma *new_vma)
{
	struct rb_node **link = &root->rb_node;
	struct rb_node *parent = NULL;

	while (*link) {
		struct ghci_vma *vma = rb_entry(*link, struct ghci_vma, node);

		parent = *link;
		if (new_vma->va < vma->va)
			link = &(*link)->rb_left;
		else
			link = &(*link)->rb_right;
	}

	rb_link_node(&new_vma->node, parent, link);
	rb_insert_color(&new_vma->node, root);
}

static void ghci_vm_destroy_vmas(struct ghci_vm *vm)
{
	struct rb_node *node;

	mutex_lock(&vm->lock);
	while ((node = rb_first(&vm->vma_root)) != NULL) {
		struct ghci_vma *vma = rb_entry(node, struct ghci_vma, node);

		rb_erase(&vma->node, &vm->vma_root);
		drm_gem_object_put(vma->obj);
		kfree(vma);
	}
	mutex_unlock(&vm->lock);
}

struct ghci_pt_block {
	u64 base_pa;
	u32 total_bytes;
	void *cpu;
	struct drm_mm_node mm_node;
	bool is_vram;
	u32 live_pages;
};

struct ghci_pt_page {
	struct list_head node;
	struct ghci_pt_block *block;
	u64 pa;
	u32 bytes;
	u32 session_id;
	bool is_root;
};

int ghci_pt_alloc_session(struct ghci_device *gdev, u32 session_id, bool is_root,
			  u32 bytes, u32 align, u64 *pa_out)
{
	struct ghci_pt_block *blk;
	u32 page_sz = gdev->table_page_bytes ? gdev->table_page_bytes : PAGE_SIZE;
	u32 num_pages;
	struct ghci_pt_page **pages;
	u32 i;
	int ret;

	if (bytes < page_sz)
		bytes = page_sz;
	num_pages = DIV_ROUND_UP(bytes, page_sz);
	bytes = num_pages * page_sz;

	blk = kzalloc(sizeof(*blk), GFP_KERNEL);
	pages = kcalloc(num_pages, sizeof(*pages), GFP_KERNEL);
	if (!blk || !pages) {
		kfree(blk);
		kfree(pages);
		return -ENOMEM;
	}

	for (i = 0; i < num_pages; i++) {
		pages[i] = kzalloc(sizeof(*pages[i]), GFP_KERNEL);
		if (!pages[i]) {
			while (i--)
				kfree(pages[i]);
			kfree(pages);
			kfree(blk);
			return -ENOMEM;
		}
	}

	blk->total_bytes = bytes;
	blk->live_pages = num_pages;
	if (gdev->vram_mm_init) {
		mutex_lock(&gdev->vram_lock);
		ret = drm_mm_insert_node_generic(&gdev->vram_mm,
						 &blk->mm_node, bytes,
						 align ? align : page_sz, 0,
						 DRM_MM_INSERT_BEST);
		if (!ret) {
			blk->base_pa = blk->mm_node.start;
			blk->is_vram = true;
		}
		mutex_unlock(&gdev->vram_lock);
		if (ret) {
			for (i = 0; i < num_pages; i++)
				kfree(pages[i]);
			kfree(pages);
			kfree(blk);
			return ret;
		}
	} else {
		dma_addr_t dma = 0;

		blk->cpu = dma_alloc_coherent(&gdev->pdev->dev, bytes, &dma,
					      GFP_KERNEL);
		if (!blk->cpu) {
			for (i = 0; i < num_pages; i++)
				kfree(pages[i]);
			kfree(pages);
			kfree(blk);
			return -ENOMEM;
		}
		memset(blk->cpu, 0, bytes);
		blk->base_pa = dma;
	}

	mutex_lock(&gdev->pt_lock);
	for (i = 0; i < num_pages; i++) {
		pages[i]->block = blk;
		pages[i]->pa = blk->base_pa + (u64)i * page_sz;
		pages[i]->bytes = page_sz;
		pages[i]->session_id = session_id;
		pages[i]->is_root = is_root;
		list_add(&pages[i]->node, &gdev->pt_pages);
	}
	mutex_unlock(&gdev->pt_lock);

	kfree(pages);
	*pa_out = blk->base_pa;
	return 0;
}

int ghci_pt_alloc(struct ghci_device *gdev, u32 bytes, u32 align, u64 *pa_out)
{
	return ghci_pt_alloc_session(gdev, GHCI_SESSION_KERNEL, true, bytes,
				     align, pa_out);
}

static void ghci_pt_free_one(struct ghci_device *gdev, u64 pa)
{
	struct ghci_pt_page *pg, *tmp;

	mutex_lock(&gdev->pt_lock);
	list_for_each_entry_safe(pg, tmp, &gdev->pt_pages, node) {
		if (pg->pa == pa) {
			struct ghci_pt_block *blk = pg->block;

			list_del(&pg->node);
			kfree(pg);
			if (--blk->live_pages == 0) {
				bool is_vram = blk->is_vram;

				mutex_unlock(&gdev->pt_lock);
				if (is_vram) {
					mutex_lock(&gdev->vram_lock);
					drm_mm_remove_node(&blk->mm_node);
					mutex_unlock(&gdev->vram_lock);
				} else if (blk->cpu) {
					dma_free_coherent(&gdev->pdev->dev,
							  blk->total_bytes,
							  blk->cpu,
							  blk->base_pa);
				}
				kfree(blk);
				return;
			}
			mutex_unlock(&gdev->pt_lock);
			return;
		}
	}
	mutex_unlock(&gdev->pt_lock);
}

void ghci_pt_free(struct ghci_device *gdev, u64 pa, u32 bytes)
{
	u32 page_sz = gdev->table_page_bytes ? gdev->table_page_bytes : PAGE_SIZE;
	u32 off;

	if (!pa)
		return;
	if (bytes <= page_sz) {
		ghci_pt_free_one(gdev, pa);
		return;
	}
	for (off = 0; off < bytes; off += page_sz)
		ghci_pt_free_one(gdev, pa + off);
}

void ghci_pt_free_session(struct ghci_device *gdev, u32 session_id,
			  bool keep_root)
{
	struct ghci_pt_page *pg, *tmp;

	mutex_lock(&gdev->pt_lock);
	list_for_each_entry_safe(pg, tmp, &gdev->pt_pages, node) {
		struct ghci_pt_block *blk = pg->block;

		if (session_id != GHCI_SESSION_ALL &&
		    pg->session_id != session_id)
			continue;
		if (keep_root && pg->is_root)
			continue;

		list_del(&pg->node);
		kfree(pg);
		if (--blk->live_pages == 0) {
			if (blk->is_vram) {
				mutex_lock(&gdev->vram_lock);
				drm_mm_remove_node(&blk->mm_node);
				mutex_unlock(&gdev->vram_lock);
			} else if (blk->cpu) {
				dma_free_coherent(&gdev->pdev->dev,
						  blk->total_bytes,
						  blk->cpu, blk->base_pa);
			}
			kfree(blk);
		}
	}
	mutex_unlock(&gdev->pt_lock);
}

void ghci_pt_free_all(struct ghci_device *gdev)
{
	struct ghci_pt_page *pg, *tmp;

	mutex_lock(&gdev->pt_lock);
	list_for_each_entry_safe(pg, tmp, &gdev->pt_pages, node) {
		struct ghci_pt_block *blk = pg->block;

		list_del(&pg->node);
		kfree(pg);
		if (--blk->live_pages == 0) {
			if (blk->is_vram) {
				mutex_lock(&gdev->vram_lock);
				drm_mm_remove_node(&blk->mm_node);
				mutex_unlock(&gdev->vram_lock);
			} else if (blk->cpu) {
				dma_free_coherent(&gdev->pdev->dev,
						  blk->total_bytes,
						  blk->cpu, blk->base_pa);
			}
			kfree(blk);
		}
	}
	gdev->mmu_root_pt_pa = 0;
	gdev->mmu_root_pt_bytes = 0;
	mutex_unlock(&gdev->pt_lock);
}

static int ghci_hw_session_open_impl(struct ghci_device *gdev,
				     struct ghci_vm *vm, bool lock_reset)
{
	u32 session_id = vm->session_id;
	u32 p[6 + 6];
	u64 pt_pa = 0;
	u32 pt_bytes = 0;
	u64 seq;
	int ret;

	if (ghci_has_walker(gdev)) {
		if (!vm->init_pt_pa) {
			u32 bytes = gdev->init_pt_bytes ?
				gdev->init_pt_bytes : PAGE_SIZE;

			ret = ghci_pt_alloc_session(gdev, session_id, true,
						    bytes, PAGE_SIZE,
						    &vm->init_pt_pa);
			if (ret)
				return ret;
			vm->init_pt_bytes = bytes;
		}
		pt_pa = vm->init_pt_pa;
		pt_bytes = vm->init_pt_bytes;
	}

	p[0] = GHCI_MAKE_HEADER(GHCI_CMD_SESSION_OPEN, 6, 0);
	p[1] = session_id;
	p[2] = vm->protected ? GHCI_SESSION_FLAG_PROTECTED : 0;
	p[3] = lower_32_bits(pt_pa);
	p[4] = upper_32_bits(pt_pa);
	p[5] = pt_bytes;

	mutex_lock(&gdev->ring_lock);
	seq = gdev->fence_emitted + 1;
	ghci_fence_packet(gdev, &p[6], seq);
	ret = ghci_ring_emit_locked(gdev, p, ARRAY_SIZE(p));
	if (!ret)
		gdev->fence_emitted = seq;
	mutex_unlock(&gdev->ring_lock);
	if (ret)
		return ret;

	ret = ghci_fence_wait(gdev, seq, GHCI_VM_OPEN_WAIT_MS);
	if (ret) {
		ghci_vm_close_hw_session(gdev, vm);
		return ret;
	}

	{
		bool failed = false;

		if (lock_reset)
			mutex_lock(&gdev->reset_lock);
		{
			u32 fi = ghci_read(gdev, GHCI_REG_FAULT_INFO);
			u32 fsid = GHCI_FAULT_SESSION_ID(
				ghci_read(gdev, GHCI_REG_FAULT_SESSION));

			if (GHCI_FAULT_KIND(fi) != GHCI_FAULT_KIND_NONE &&
			    (fsid == session_id || fsid == 0)) {
				ghci_write(gdev, GHCI_REG_FAULT_INFO, fi);
				failed = true;
			} else if (READ_ONCE(vm->state) != DRM_GHCI_VM_USABLE) {
				failed = true;
			}
		}
		if (lock_reset)
			mutex_unlock(&gdev->reset_lock);
		if (failed) {
			ghci_vm_close_hw_session(gdev, vm);
			return -ENOMEM;
		}
	}

	return 0;
}

static int ghci_hw_session_open(struct ghci_device *gdev, struct ghci_vm *vm)
{
	return ghci_hw_session_open_impl(gdev, vm, true);
}

int ghci_vm_close_hw_session(struct ghci_device *gdev, struct ghci_vm *vm)
{
	u32 p[2 + 6];
	u64 seq;
	int ret;

	if (!ghci_has_sessions(gdev) || !vm->session_id || vm->session_closed)
		return 0;

	if (!READ_ONCE(gdev->running)) {
		vm->session_closed = true;
		return 0;
	}

	p[0] = GHCI_MAKE_HEADER(GHCI_CMD_SESSION_CLOSE, 2, 0);
	p[1] = vm->session_id;

	mutex_lock(&gdev->ring_lock);
	seq = gdev->fence_emitted + 1;
	ghci_fence_packet(gdev, &p[2], seq);
	ret = ghci_ring_emit_locked(gdev, p, ARRAY_SIZE(p));
	if (!ret) {
		gdev->fence_emitted = seq;
		if (gdev->active_session == vm->session_id)
			gdev->active_session = 0;
	}
	mutex_unlock(&gdev->ring_lock);
	if (ret)
		return ret;

	vm->session_closed = true;
	return ghci_fence_wait(gdev, seq, GHCI_VM_OPEN_WAIT_MS);
}

static void ghci_vm_release(struct kref *kref)
{
	struct ghci_vm *vm = container_of(kref, struct ghci_vm, refcount);
	struct ghci_device *gdev = vm->gdev;

	if (ghci_has_sessions(gdev) && vm->session_id)
		ghci_vm_close_hw_session(gdev, vm);

	ghci_vm_destroy_vmas(vm);
	if (vm->session_id)
		ghci_pt_free_session(gdev, vm->session_id, false);
	else if (vm->init_pt_pa)
		ghci_pt_free(gdev, vm->init_pt_pa, vm->init_pt_bytes);
	vm->init_pt_pa = 0;

	if (ghci_has_sessions(gdev) && vm->session_id) {
		mutex_lock(&gdev->session_lock);
		if (gdev->sessions[vm->session_id] == vm)
			gdev->sessions[vm->session_id] = NULL;
		clear_bit(vm->session_id, &gdev->session_bitmap);
		mutex_unlock(&gdev->session_lock);
	}

	mutex_destroy(&vm->lock);
	kfree(vm);
}

struct ghci_vm *ghci_vm_get(struct ghci_vm *vm)
{
	if (vm && kref_get_unless_zero(&vm->refcount))
		return vm;
	return NULL;
}

void ghci_vm_put(struct ghci_vm *vm)
{
	if (vm)
		kref_put(&vm->refcount, ghci_vm_release);
}

struct ghci_vm *ghci_vm_create(struct ghci_file *gfile, u32 flags,
			       int *err_out)
{
	struct ghci_device *gdev = gfile->gdev;
	struct drm_gpu_scheduler *sched = &gdev->sched;
	struct ghci_vm *vm;
	int sid = 0;
	int ret;

	if (flags & ~DRM_GHCI_VM_CREATE_PROTECTED) {
		*err_out = -EINVAL;
		return NULL;
	}
	if ((flags & DRM_GHCI_VM_CREATE_PROTECTED) &&
	    (!ghci_has_sessions(gdev) ||
	     !(gdev->ext_cap_feature2 & GHCI_CAP2_PROTECTED_MEMORY))) {
		*err_out = -EOPNOTSUPP;
		return NULL;
	}

	vm = kzalloc(sizeof(*vm), GFP_KERNEL);
	if (!vm) {
		*err_out = -ENOMEM;
		return NULL;
	}

	kref_init(&vm->refcount);
	vm->gdev = gdev;
	vm->state = DRM_GHCI_VM_USABLE;
	vm->protected = !!(flags & DRM_GHCI_VM_CREATE_PROTECTED);
	vm->vma_root = RB_ROOT;
	INIT_LIST_HEAD(&vm->dev_node);
	mutex_init(&vm->lock);

	ret = drm_sched_entity_init(&vm->entity, DRM_SCHED_PRIORITY_NORMAL,
				    &sched, 1, NULL);
	if (ret) {
		mutex_destroy(&vm->lock);
		kfree(vm);
		*err_out = ret;
		return NULL;
	}

	/*
	 * Open a hardware session only when CAP_MMU == 1 or CAP_PROT == 1.
	 * Flat-physical and flat-physical + local-VRAM devices skip session
	 * management completely and execute directly in Session 0 (§11.2).
	 */
	if (ghci_has_sessions(gdev)) {
		u32 max_total = (gdev->max_client_sessions ?
			gdev->max_client_sessions : GHCI_MAX_CLIENT_SESSIONS) + 1u;

		mutex_lock(&gdev->session_lock);
		sid = find_first_zero_bit(&gdev->session_bitmap, max_total);
		if (sid >= max_total) {
			mutex_unlock(&gdev->session_lock);
			drm_sched_entity_destroy(&vm->entity);
			mutex_destroy(&vm->lock);
			kfree(vm);
			*err_out = -ENOSPC;
			return NULL;
		}
		set_bit(sid, &gdev->session_bitmap);
		vm->session_id = sid;
		mutex_unlock(&gdev->session_lock);

		ret = ghci_hw_session_open(gdev, vm);
		if (ret) {
			ghci_pt_free_session(gdev, sid, false);
			mutex_lock(&gdev->session_lock);
			clear_bit(sid, &gdev->session_bitmap);
			mutex_unlock(&gdev->session_lock);
			drm_sched_entity_destroy(&vm->entity);
			mutex_destroy(&vm->lock);
			kfree(vm);
			*err_out = ret;
			return NULL;
		}

		mutex_lock(&gdev->session_lock);
		gdev->sessions[sid] = vm;
		mutex_unlock(&gdev->session_lock);
	}

	mutex_lock(&gdev->vm_list_lock);
	list_add_tail(&vm->dev_node, &gdev->vm_list);
	mutex_unlock(&gdev->vm_list_lock);

	return vm;
}

void ghci_vm_close(struct ghci_vm *vm)
{
	struct ghci_device *gdev = vm->gdev;
	bool destroy_entity = false;

	mutex_lock(&gdev->vm_list_lock);
	list_del_init(&vm->dev_node);
	if (!vm->entity_destroyed) {
		vm->entity_destroyed = true;
		destroy_entity = true;
	}
	vm->destroyed = true;
	mutex_unlock(&gdev->vm_list_lock);

	if (destroy_entity)
		drm_sched_entity_destroy(&vm->entity);

	ghci_vm_put(vm);
}

void ghci_vm_drain_entities(struct ghci_device *gdev)
{
	for (;;) {
		struct ghci_vm *vm = NULL;

		mutex_lock(&gdev->vm_list_lock);
		if (!list_empty(&gdev->vm_list)) {
			vm = list_first_entry(&gdev->vm_list, struct ghci_vm,
					      dev_node);
			list_del_init(&vm->dev_node);
			if (!vm->entity_destroyed && ghci_vm_get(vm))
				vm->entity_destroyed = true;
			else
				vm = NULL;
		}
		mutex_unlock(&gdev->vm_list_lock);

		if (!vm)
			break;

		drm_sched_entity_destroy(&vm->entity);
		ghci_vm_put(vm);
	}
}

void ghci_vm_free_unref_vmas(struct ghci_job *job)
{
	struct ghci_vma *vma, *tmp;
	u32 i;

	list_for_each_entry_safe(vma, tmp, &job->unref_vmas, unref_node) {
		list_del(&vma->unref_node);
		drm_gem_object_put(vma->obj);
		kfree(vma);
	}

	for (i = 0; i < job->num_prealloc_vmas; i++)
		kfree(job->prealloc_vmas[i]);
	kfree(job->prealloc_vmas);
	job->prealloc_vmas = NULL;
	job->num_prealloc_vmas = 0;
}

struct ghci_vm *ghci_vm_lookup_session(struct ghci_device *gdev, u32 session_id)
{
	struct ghci_vm *vm = NULL;

	if (session_id >= GHCI_TOTAL_SESSIONS)
		return NULL;

	mutex_lock(&gdev->session_lock);
	vm = ghci_vm_get(gdev->sessions[session_id]);
	mutex_unlock(&gdev->session_lock);

	return vm;
}

void ghci_vm_mark_guilty(struct ghci_vm *vm)
{
	if (vm)
		WRITE_ONCE(vm->state, DRM_GHCI_VM_GUILTY);
}

void ghci_vm_mark_innocent(struct ghci_vm *vm)
{
	if (!vm)
		return;

	cmpxchg(&vm->state, DRM_GHCI_VM_USABLE, DRM_GHCI_VM_INNOCENT);
}

static u32 ghci_bind_flags_to_vm_flags(u32 bind_flags)
{
	u32 f = 0;

	if (bind_flags & DRM_GHCI_VM_BIND_READ)
		f |= GHCI_VM_FLAG_READ;
	if (bind_flags & DRM_GHCI_VM_BIND_WRITE)
		f |= GHCI_VM_FLAG_WRITE;
	if (bind_flags & DRM_GHCI_VM_BIND_EXEC)
		f |= GHCI_VM_FLAG_EXEC;
	if (bind_flags & DRM_GHCI_VM_BIND_COHERENT)
		f |= GHCI_VM_FLAG_COHERENT;
	if (bind_flags & DRM_GHCI_VM_BIND_WC)
		f |= GHCI_VM_FLAG_WC;
	if (bind_flags & DRM_GHCI_VM_BIND_PROTECTED)
		f |= GHCI_VM_FLAG_PROTECTED;
	return f;
}

static int ghci_build_map_segs(struct ghci_device *gdev, struct ghci_bo *bo,
			       u64 bo_offset, u64 va, u64 size,
			       struct ghci_vm_map_seg **out_segs,
			       u32 *out_num_segs)
{
	struct ghci_vm_map_seg *segs;
	struct sg_table *sgt;
	struct scatterlist *sg;
	u64 skip = bo_offset;
	u64 rem = size;
	u64 cur_va = va;
	unsigned int i;
	u32 count = 0;
	u32 idx = 0;
	int ret;

	ret = ghci_bo_get_sgt(gdev, bo, &sgt);
	if (ret)
		return ret;

	for_each_sgtable_dma_sg(sgt, sg, i) {
		u64 len = sg_dma_len(sg);

		if (skip >= len) {
			skip -= len;
			continue;
		}
		len -= skip;
		skip = 0;
		if (len > rem)
			len = rem;
		count++;
		rem -= len;
		if (!rem)
			break;
	}

	if (rem)
		return -EINVAL;

	segs = kcalloc(count, sizeof(*segs), GFP_KERNEL);
	if (!segs)
		return -ENOMEM;

	skip = bo_offset;
	rem = size;
	for_each_sgtable_dma_sg(sgt, sg, i) {
		u64 dma_addr = sg_dma_address(sg);
		u64 len = sg_dma_len(sg);

		if (skip >= len) {
			skip -= len;
			continue;
		}
		dma_addr += skip;
		len -= skip;
		skip = 0;
		if (len > rem)
			len = rem;

		segs[idx].va = cur_va;
		segs[idx].phys = dma_addr;
		segs[idx].len = len;
		idx++;

		cur_va += len;
		rem -= len;
		if (!rem)
			break;
	}

	*out_segs = segs;
	*out_num_segs = count;
	return 0;
}

int ghci_vm_bind_prepare(struct ghci_vm *vm, struct drm_file *file,
			 const struct drm_ghci_vm_bind_op *ops, u32 num_ops,
			 struct ghci_job *job)
{
	struct ghci_device *gdev = vm->gdev;
	struct ghci_vm_bind_op_exec *exec_ops;
	struct ghci_vma **prealloc = NULL;
	struct drm_gem_object **map_bos = NULL;
	u32 num_map_bos = 0;
	u32 i;
	int ret = 0;

	if (!num_ops)
		return 0;

	exec_ops = kcalloc(num_ops, sizeof(*exec_ops), GFP_KERNEL);
	prealloc = kcalloc(num_ops * 2, sizeof(*prealloc), GFP_KERNEL);
	map_bos = kcalloc(num_ops, sizeof(*map_bos), GFP_KERNEL);
	if (!exec_ops || !prealloc || !map_bos) {
		kfree(exec_ops);
		kfree(prealloc);
		kfree(map_bos);
		return -ENOMEM;
	}

	for (i = 0; i < num_ops; i++) {
		const struct drm_ghci_vm_bind_op *op = &ops[i];
		u64 va_end, bo_end;

		if (op->pad) {
			ret = -EINVAL;
			goto err;
		}

		if (!op->size || !PAGE_ALIGNED(op->size) ||
		    !PAGE_ALIGNED(op->va)) {
			ret = -EINVAL;
			goto err;
		}

		if (check_add_overflow(op->va, op->size, &va_end)) {
			ret = -EINVAL;
			goto err;
		}
		if (ghci_has_walker(gdev) &&
		    (op->va < gdev->va_start || va_end > gdev->va_end)) {
			ret = -EINVAL;
			goto err;
		}

		prealloc[2 * i] = kzalloc(sizeof(*prealloc[0]), GFP_KERNEL);
		if (!prealloc[2 * i]) {
			ret = -ENOMEM;
			goto err;
		}
		if (op->op == DRM_GHCI_VM_BIND_OP_MAP) {
			prealloc[2 * i + 1] = kzalloc(sizeof(*prealloc[0]),
						      GFP_KERNEL);
			if (!prealloc[2 * i + 1]) {
				ret = -ENOMEM;
				goto err;
			}
		}

		exec_ops[i].op = op->op;
		exec_ops[i].va = op->va;
		exec_ops[i].size = op->size;

		switch (op->op) {
		case DRM_GHCI_VM_BIND_OP_MAP: {
			struct drm_gem_object *obj;
			struct ghci_bo *bo;
			u32 allowed_flags = DRM_GHCI_VM_BIND_READ |
					    DRM_GHCI_VM_BIND_WRITE;

			if (ghci_has_walker(gdev)) {
				allowed_flags |= DRM_GHCI_VM_BIND_EXEC |
						 DRM_GHCI_VM_BIND_WC;
				if (ghci_is_v11(gdev))
					allowed_flags |= DRM_GHCI_VM_BIND_COHERENT;
			}
			if (gdev->ext_cap_feature2 & GHCI_CAP2_PROTECTED_MEMORY)
				allowed_flags |= DRM_GHCI_VM_BIND_PROTECTED;

			if (!(op->flags & DRM_GHCI_VM_BIND_READ) ||
			    (op->flags & ~allowed_flags)) {
				ret = -EINVAL;
				goto err;
			}
			if ((op->flags & DRM_GHCI_VM_BIND_PROTECTED) &&
			    !vm->protected) {
				ret = -EPERM;
				goto err;
			}
			if (!PAGE_ALIGNED(op->bo_offset)) {
				ret = -EINVAL;
				goto err;
			}

			obj = drm_gem_object_lookup(file, op->handle);
			if (!obj) {
				ret = -ENOENT;
				goto err;
			}
			map_bos[num_map_bos++] = obj;
			bo = to_ghci_bo(obj);

			/* §11.6: PROTECTED mappings target local VRAM when discrete. */
			if ((op->flags & DRM_GHCI_VM_BIND_PROTECTED) &&
			    gdev->local_size != 0 && !bo->is_vram) {
				ret = -EINVAL;
				goto err;
			}

			if (check_add_overflow(op->bo_offset, op->size, &bo_end) ||
			    bo_end > obj->size) {
				ret = -EINVAL;
				goto err;
			}

			exec_ops[i].vm_flags = ghci_bind_flags_to_vm_flags(op->flags);
			ret = ghci_build_map_segs(gdev, bo,
						  op->bo_offset, op->va,
						  op->size, &exec_ops[i].segs,
						  &exec_ops[i].num_segs);
			if (ret)
				goto err;
			/* CAP_PROT (CAP_MMU == 0) requires gpu_va == phys (§7.3). */
			if (!ghci_has_walker(gdev) &&
			    (exec_ops[i].num_segs != 1 ||
			     exec_ops[i].segs[0].va != exec_ops[i].segs[0].phys)) {
				ret = -EINVAL;
				goto err;
			}
			break;
		}
		case DRM_GHCI_VM_BIND_OP_UNMAP:
			if (op->flags || op->handle || op->bo_offset) {
				ret = -EINVAL;
				goto err;
			}
			break;
		default:
			ret = -EINVAL;
			goto err;
		}
	}

	job->bind_ops = exec_ops;
	job->num_bind_ops = num_ops;
	job->prealloc_vmas = prealloc;
	job->num_prealloc_vmas = num_ops * 2;
	job->bos = map_bos;
	job->num_bos = num_map_bos;
	return 0;

err:
	for (i = 0; i < num_ops; i++) {
		kfree(exec_ops[i].segs);
		kfree(prealloc[2 * i]);
		kfree(prealloc[2 * i + 1]);
	}
	kfree(exec_ops);
	kfree(prealloc);
	for (i = 0; i < num_map_bos; i++)
		drm_gem_object_put(map_bos[i]);
	kfree(map_bos);
	return ret;
}

static void ghci_vm_apply_unmap_locked(struct ghci_vm *vm, u64 start, u64 size,
				       struct ghci_vma **spare_vma,
				       struct list_head *unref_vmas)
{
	u64 end = start + size;
	struct ghci_vma *vma;

	while ((vma = ghci_vma_find_overlap(&vm->vma_root, start, size)) != NULL) {
		u64 vma_start = vma->va;
		u64 vma_end = vma->va + vma->size;

		if (start <= vma_start && end >= vma_end) {
			/* Whole VMA removed; defer BO put until fence done. */
			rb_erase(&vma->node, &vm->vma_root);
			list_add_tail(&vma->unref_node, unref_vmas);
		} else if (start <= vma_start && end < vma_end) {
			/* Trim left head. */
			u64 cut = end - vma_start;

			vma->va = end;
			vma->size -= cut;
			vma->bo_offset += cut;
		} else if (start > vma_start && end >= vma_end) {
			/* Trim right tail. */
			vma->size = start - vma_start;
		} else {
			/* Split in the middle using preallocated spare VMA. */
			struct ghci_vma *right = *spare_vma;

			*spare_vma = NULL;
			right->va = end;
			right->size = vma_end - end;
			right->bo_offset = vma->bo_offset + (end - vma_start);
			right->vm_flags = vma->vm_flags;
			right->obj = vma->obj;
			drm_gem_object_get(right->obj);

			vma->size = start - vma_start;
			ghci_vma_insert(&vm->vma_root, right);
		}
	}
}

void ghci_vm_bind_commit(struct ghci_vm *vm,
			 const struct drm_ghci_vm_bind_op *ops, u32 num_ops,
			 struct ghci_job *job)
{
	u32 map_idx = 0;
	u32 i;

	/*
	 * Zero-allocation commit: every MAP op uses its preallocated VMA, and
	 * any UNMAP split consumes the UNMAP op's preallocated VMA.  Unmapped
	 * VMAs move to job->unref_vmas so free_job() puts their BOs only after
	 * the post-UNMAP CMD_FENCE signals (ghci.md 6.4).
	 */
	mutex_lock(&vm->lock);
	for (i = 0; i < num_ops; i++) {
		const struct drm_ghci_vm_bind_op *op = &ops[i];
		struct ghci_vma *vma = job->prealloc_vmas[2 * i];

		if (op->op == DRM_GHCI_VM_BIND_OP_UNMAP) {
			ghci_vm_apply_unmap_locked(vm, op->va, op->size,
						   &job->prealloc_vmas[2 * i],
						   &job->unref_vmas);
		} else {
			struct drm_gem_object *obj = job->bos[map_idx++];

			ghci_vm_apply_unmap_locked(vm, op->va, op->size,
						   &job->prealloc_vmas[2 * i + 1],
						   &job->unref_vmas);

			job->prealloc_vmas[2 * i] = NULL;
			vma->va = op->va;
			vma->size = op->size;
			vma->bo_offset = op->bo_offset;
			vma->vm_flags = job->bind_ops[i].vm_flags;
			vma->obj = obj;
			ghci_vma_insert(&vm->vma_root, vma);
		}
	}
	mutex_unlock(&vm->lock);

	for (i = 0; i < job->num_prealloc_vmas; i++) {
		kfree(job->prealloc_vmas[i]);
		job->prealloc_vmas[i] = NULL;
	}
	kfree(job->prealloc_vmas);
	job->prealloc_vmas = NULL;
	job->num_prealloc_vmas = 0;

	kfree(job->bos);
	job->bos = NULL;
	job->num_bos = 0;
}

static int ghci_emit_vm_unmap_range(struct ghci_device *gdev, u32 session_id,
				    u64 va, u64 size)
{
	u32 buf_bytes = PAGE_SIZE;
	void *comp_buf = NULL;
	dma_addr_t comp_dma = 0;
	bool temp_buf = false;
	int ret = 0;

	lockdep_assert_held(&gdev->ring_lock);

	if (!ghci_has_walker(gdev)) {
		u32 p[12];

		p[0] = GHCI_MAKE_HEADER(GHCI_CMD_VM_UNMAP, 12, 0);
		p[1] = session_id;
		p[2] = 0;
		p[3] = 0;
		p[4] = lower_32_bits(va);
		p[5] = upper_32_bits(va);
		p[6] = lower_32_bits(size);
		p[7] = upper_32_bits(size);
		p[8] = lower_32_bits(gdev->vm_comp_dma);
		p[9] = upper_32_bits(gdev->vm_comp_dma);
		p[10] = gdev->vm_comp_buf ? PAGE_SIZE : 0;
		p[11] = 0;
		return ghci_ring_emit_locked(gdev, p, ARRAY_SIZE(p));
	}

	comp_buf = gdev->vm_comp_buf;
	comp_dma = gdev->vm_comp_dma;

	for (;;) {
		GhciVmUnmapComp *comp = comp_buf;
		u32 p[12 + 6];
		u64 seq;
		u32 j;

		memset(comp_buf, 0, sizeof(*comp));
		p[0] = GHCI_MAKE_HEADER(GHCI_CMD_VM_UNMAP, 12, 0);
		p[1] = session_id;
		p[2] = 0;
		p[3] = 0;
		p[4] = lower_32_bits(va);
		p[5] = upper_32_bits(va);
		p[6] = lower_32_bits(size);
		p[7] = upper_32_bits(size);
		p[8] = lower_32_bits(comp_dma);
		p[9] = upper_32_bits(comp_dma);
		p[10] = buf_bytes;
		p[11] = 0;

		seq = gdev->fence_emitted + 1;
		ghci_fence_packet(gdev, &p[12], seq);
		ret = ghci_ring_emit_locked(gdev, p, ARRAY_SIZE(p));
		if (ret)
			break;
		gdev->fence_emitted = seq;
		mutex_unlock(&gdev->ring_lock);

		ret = ghci_fence_wait(gdev, seq, GHCI_VM_OPEN_WAIT_MS);
		if (ret) {
			mutex_lock(&gdev->ring_lock);
			break;
		}

		for (j = 0; j < comp->written_count; j++)
			ghci_pt_free(gdev, comp->entries[j].pa,
				     comp->entries[j].bytes);

		if (comp->status == GHCI_VM_UNMAP_NEED_BUF) {
			u32 req_bytes = ALIGN(comp->required_bytes, PAGE_SIZE);
			void *new_buf;
			dma_addr_t new_dma = 0;

			if (req_bytes <= buf_bytes)
				req_bytes = buf_bytes * 2;
			new_buf = dma_alloc_coherent(&gdev->pdev->dev,
						     req_bytes, &new_dma,
						     GFP_KERNEL);
			mutex_lock(&gdev->ring_lock);
			if (!new_buf) {
				ret = -ENOMEM;
				break;
			}
			if (temp_buf)
				dma_free_coherent(&gdev->pdev->dev, buf_bytes,
						  comp_buf, comp_dma);
			comp_buf = new_buf;
			comp_dma = new_dma;
			buf_bytes = req_bytes;
			temp_buf = true;
			continue;
		}

		mutex_lock(&gdev->ring_lock);
		if (comp->status != GHCI_VM_UNMAP_OK)
			ret = -EINVAL;
		break;
	}

	if (temp_buf)
		dma_free_coherent(&gdev->pdev->dev, buf_bytes, comp_buf,
				  comp_dma);
	return ret;
}

static int ghci_emit_vm_map_segs(struct ghci_device *gdev, u32 session_id,
				 u32 vm_flags,
				 const struct ghci_vm_map_seg *segs,
				 u32 num_segs)
{
	u32 i;

	lockdep_assert_held(&gdev->ring_lock);

	for (i = 0; i < num_segs; i++) {
		u64 pt_pa = 0;
		u32 pt_bytes = 0;

		for (;;) {
			u32 p[16 + 6];
			u64 seq;
			int ret;

			if (!ghci_has_walker(gdev)) {
				p[0] = GHCI_MAKE_HEADER(GHCI_CMD_VM_MAP, 16, 0);
				p[1] = session_id;
				p[2] = vm_flags;
				p[3] = 0;
				p[4] = lower_32_bits(segs[i].va);
				p[5] = upper_32_bits(segs[i].va);
				p[6] = lower_32_bits(segs[i].phys);
				p[7] = upper_32_bits(segs[i].phys);
				p[8] = lower_32_bits(segs[i].len);
				p[9] = upper_32_bits(segs[i].len);
				p[10] = 0;
				p[11] = 0;
				p[12] = 0;
				p[13] = 0;
				p[14] = lower_32_bits(gdev->vm_comp_dma);
				p[15] = upper_32_bits(gdev->vm_comp_dma);
				ret = ghci_ring_emit_locked(gdev, p, 16);
				if (ret)
					return ret;
				break;
			}

			GhciVmMapComp *comp = gdev->vm_comp_buf;
			memset(comp, 0, sizeof(*comp));

			p[0] = GHCI_MAKE_HEADER(GHCI_CMD_VM_MAP, 16, 0);
			p[1] = session_id;
			p[2] = vm_flags;
			p[3] = 0;
			p[4] = lower_32_bits(segs[i].va);
			p[5] = upper_32_bits(segs[i].va);
			p[6] = lower_32_bits(segs[i].phys);
			p[7] = upper_32_bits(segs[i].phys);
			p[8] = lower_32_bits(segs[i].len);
			p[9] = upper_32_bits(segs[i].len);
			p[10] = lower_32_bits(pt_pa);
			p[11] = upper_32_bits(pt_pa);
			p[12] = pt_bytes;
			p[13] = 0;
			p[14] = lower_32_bits(gdev->vm_comp_dma);
			p[15] = upper_32_bits(gdev->vm_comp_dma);

			seq = gdev->fence_emitted + 1;
			ghci_fence_packet(gdev, &p[16], seq);
			ret = ghci_ring_emit_locked(gdev, p, ARRAY_SIZE(p));
			if (ret) {
				if (pt_pa)
					ghci_pt_free(gdev, pt_pa, pt_bytes);
				return ret;
			}
			gdev->fence_emitted = seq;
			mutex_unlock(&gdev->ring_lock);

			ret = ghci_fence_wait(gdev, seq, GHCI_VM_OPEN_WAIT_MS);
			if (ret) {
				if (pt_pa)
					ghci_pt_free(gdev, pt_pa, pt_bytes);
				mutex_lock(&gdev->ring_lock);
				return ret;
			}

			if (comp->status == GHCI_VM_MAP_NEED_PT_MEM) {
				u32 tbl_sz = gdev->table_page_bytes ?
					gdev->table_page_bytes : PAGE_SIZE;
				u32 req_bytes = ALIGN(comp->required_bytes ?
					comp->required_bytes : tbl_sz, tbl_sz);
				u32 req_align = comp->required_align ?
					comp->required_align : tbl_sz;

				if (pt_pa)
					ghci_pt_free(gdev, pt_pa, pt_bytes);
				ret = ghci_pt_alloc_session(gdev, session_id,
							    false, req_bytes,
							    req_align, &pt_pa);
				mutex_lock(&gdev->ring_lock);
				if (ret)
					return ret;
				pt_bytes = req_bytes;
				continue;
			}

			if (pt_pa && comp->used_bytes < pt_bytes) {
				u32 tbl_sz = gdev->table_page_bytes ?
					gdev->table_page_bytes : PAGE_SIZE;
				u32 used_aligned = ALIGN(comp->used_bytes, tbl_sz);

				if (used_aligned < pt_bytes)
					ghci_pt_free(gdev, pt_pa + used_aligned,
						     pt_bytes - used_aligned);
			}

			mutex_lock(&gdev->ring_lock);
			if (comp->status != GHCI_VM_MAP_OK)
				return (comp->status == GHCI_VM_MAP_NO_GRANT) ?
					-ENOSPC : -EINVAL;
			break;
		}
	}

	return 0;
}

int ghci_vm_emit_bind_locked(struct ghci_device *gdev, struct ghci_job *job)
{
	struct ghci_vm *vm = job->vm;
	u32 i;
	int ret;

	lockdep_assert_held(&gdev->ring_lock);

	for (i = 0; i < job->num_bind_ops; i++) {
		const struct ghci_vm_bind_op_exec *op = &job->bind_ops[i];

		if (op->op == DRM_GHCI_VM_BIND_OP_MAP) {
			if (ghci_has_walker(gdev)) {
				ret = ghci_emit_vm_unmap_range(gdev,
							       vm->session_id,
							       op->va,
							       op->size);
				if (ret)
					return ret;
			}
			ret = ghci_emit_vm_map_segs(gdev, vm->session_id,
						    op->vm_flags, op->segs,
						    op->num_segs);
		} else {
			ret = ghci_emit_vm_unmap_range(gdev, vm->session_id,
						       op->va, op->size);
		}

		if (ret)
			return ret;
	}

	return 0;
}

/*
 * Re-opens surviving USABLE client sessions and replays their page mappings
 * after a whole-device reset (ghci.md 5.2 step 7).
 */
int ghci_vm_replay_all(struct ghci_device *gdev)
{
	u32 sid;
	int ret = 0;

	if (!ghci_has_sessions(gdev))
		return 0;

	for (sid = 1; sid <= (gdev->max_client_sessions ?
			      gdev->max_client_sessions :
			      GHCI_MAX_CLIENT_SESSIONS); sid++) {
		struct ghci_vm *vm = ghci_vm_lookup_session(gdev, sid);
		struct rb_node *node;

		if (!vm)
			continue;

		if (READ_ONCE(vm->state) != DRM_GHCI_VM_USABLE ||
		    vm->session_closed) {
			ghci_vm_put(vm);
			continue;
		}

		ret = ghci_hw_session_open_impl(gdev, vm, false);
		if (ret) {
			ghci_vm_mark_innocent(vm);
			ghci_vm_put(vm);
			continue;
		}

		mutex_lock(&vm->lock);
		for (node = rb_first(&vm->vma_root); node; node = rb_next(node)) {
			struct ghci_vma *vma = rb_entry(node, struct ghci_vma,
							node);
			struct ghci_vm_map_seg *segs = NULL;
			u32 num_segs = 0;

			ret = ghci_build_map_segs(gdev, to_ghci_bo(vma->obj),
						  vma->bo_offset, vma->va,
						  vma->size, &segs, &num_segs);
			if (ret)
				break;

			mutex_lock(&gdev->ring_lock);
			ret = ghci_emit_vm_map_segs(gdev, vm->session_id,
						    vma->vm_flags, segs,
						    num_segs);
			mutex_unlock(&gdev->ring_lock);
			kfree(segs);
			if (ret)
				break;
		}
		mutex_unlock(&vm->lock);

		if (!ret) {
			u64 seq = ghci_ring_emit_fence(gdev);

			ret = ghci_fence_wait(gdev, seq, GHCI_VM_OPEN_WAIT_MS);
		}
		if (ret)
			ghci_vm_mark_innocent(vm);

		ghci_vm_put(vm);
	}

	return 0;
}
