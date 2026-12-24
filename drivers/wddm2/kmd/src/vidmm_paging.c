/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * WDDM 2.x VidMm paging operations (transfer and page-table update).
 */

#include "ghci_vidmm.h"
#include "ghci_hw.h"
#include "ghci_ring.h"
#include "ghci_pkt_emit.h"

/*
 * Dedicated page-aligned Session 0 paging windows (< 2^30 so valid for all
 * VA_BITS >= 30). Each window maps up to 16 MiB at a time.
 */
#define GHCI_S0_PAGING_SRC_VA		0x00010000ULL
#define GHCI_S0_PAGING_DST_VA		0x10010000ULL
#define GHCI_S0_PAGING_WIN_BYTES	0x01000000ULL /* 16 MiB */

/* Validates that [addr, addr + size) lies inside usable host RAM or usable VRAM. */
static uint8_t
ghci_phys_span_valid(
	const GHCI_ADAPTER *a,
	uint64_t addr,
	uint64_t size)
{
	uint64_t end;
	uint64_t pa_max;
	uint64_t host_lim;

	if (a == NULL || size == 0 || addr > UINT64_MAX - size)
		return 0u;
	end = addr + size;

	pa_max = (a->pa_bits >= 64u) ? UINT64_MAX : (1ULL << a->pa_bits);
	if (end > pa_max)
		return 0u;

	if (a->vram_size != 0 && addr >= a->vram_base) {
		uint64_t vram_end = a->vram_base + a->vram_size;

		if (end > vram_end)
			return 0u;
		if (a->fw_vram_size != 0) {
			uint64_t fw_end = a->fw_vram_base + a->fw_vram_size;
			if (addr < fw_end && end > a->fw_vram_base)
				return 0u;
		}
		if (a->vram_pt_pool_size != 0) {
			uint64_t pt_end = a->vram_pt_pool_base + a->vram_pt_pool_size;
			if (addr < pt_end && end > a->vram_pt_pool_base)
				return 0u;
		}
		return 1u;
	}

	host_lim = a->effective_host_limit ? a->effective_host_limit : pa_max;
	if (end > host_lim)
		return 0u;
	if (a->vram_size != 0) {
		uint64_t vram_end = a->vram_base + a->vram_size;
		if (addr < vram_end && end > a->vram_base)
			return 0u;
	}
	return 1u;
}

/* Maps a page-aligned range into Session 0 (ring.lock held). */
static NTSTATUS
s0_vm_map_locked(
	GHCI_ADAPTER *a,
	uint64_t gpu_va,
	uint64_t phys,
	uint64_t size,
	uint32_t vm_flags)
{
	GhciVmMapComp *comp = (GhciVmMapComp *)a->vm_comp_buf.cpu_va;
	uint64_t pt_pa = 0;
	uint32_t pt_bytes = 0;
	uint32_t attempts;

	for (attempts = 0; attempts < 16u; attempts++) {
		uint32_t dwords = sizeof(GhciCmdVmMap) / 4u;
		uint32_t *pkt;
		GhciPktWriter w;
		NTSTATUS st;

		memset(comp, 0, sizeof(*comp));
		pkt = ghci_ring_begin_packet(a, dwords);
		if (pkt == NULL)
			return STATUS_IO_TIMEOUT;

		ghci_pkt_writer_init(&w, pkt, dwords);
		ghci_pkt_emit_vm_map(&w,
				     GHCI_SESSION_KERNEL,
				     vm_flags,
				     gpu_va,
				     phys,
				     size,
				     pt_pa,
				     pt_bytes,
				     a->vm_comp_buf.dma_pa);
		ghci_ring_commit(a);

		st = ghci_ring_emit_fence_and_wait(a, NULL);
		if (!NT_SUCCESS(st))
			return st;

		if (comp->status == GHCI_VM_MAP_OK)
			return STATUS_SUCCESS;

		if (comp->status == GHCI_VM_MAP_NEED_PT_MEM) {
			GHCI_S0_PT_NODE *node;
			uint32_t req_bytes = comp->required_bytes ?
					     comp->required_bytes :
					     a->pt_mem_info.table_page_bytes;
			uint32_t req_align = comp->required_align ?
					     comp->required_align :
					     a->pt_mem_info.table_page_align;

			if (req_bytes == 0)
				req_bytes = 4096u;
			if (req_align < 4096u)
				req_align = 4096u;

			node = (GHCI_S0_PT_NODE *)ghci_kalloc(sizeof(*node));
			if (node == NULL)
				return STATUS_NO_MEMORY;
			if (ghci_pt_alloc_mem(a, req_bytes, req_align, &node->buf) != 0) {
				ghci_kfree(node);
				return STATUS_NO_MEMORY;
			}
			if (!node->buf.is_vram && node->buf.cpu_va != NULL)
				memset(node->buf.cpu_va, 0, node->buf.size_bytes);
			node->next = a->session0_pt_allocs;
			a->session0_pt_allocs = node;
			pt_pa = node->buf.dma_pa;
			pt_bytes = node->buf.size_bytes;
			continue;
		}

		return STATUS_UNSUCCESSFUL;
	}

	return STATUS_UNSUCCESSFUL;
}

/* Unmaps a Session 0 paging window and checks completion status (ring.lock held). */
static NTSTATUS
s0_vm_unmap_locked(
	GHCI_ADAPTER *a,
	uint64_t gpu_va,
	uint64_t size)
{
	GhciVmUnmapComp *comp = (GhciVmUnmapComp *)a->vm_comp_buf.cpu_va;
	uint32_t dwords = sizeof(GhciCmdVmUnmap) / 4u;
	uint32_t *pkt;
	GhciPktWriter w;
	NTSTATUS st;

	memset(comp, 0, sizeof(*comp));
	pkt = ghci_ring_begin_packet(a, dwords);
	if (pkt == NULL)
		return STATUS_IO_TIMEOUT;

	ghci_pkt_writer_init(&w, pkt, dwords);
	ghci_pkt_emit_vm_unmap(&w,
			       GHCI_SESSION_KERNEL,
			       gpu_va,
			       size,
			       a->vm_comp_buf.dma_pa,
			       a->vm_comp_buf.size_bytes);
	ghci_ring_commit(a);

	st = ghci_ring_emit_fence_and_wait(a, NULL);
	if (!NT_SUCCESS(st))
		return st;

	if (comp->status != GHCI_VM_UNMAP_OK)
		return STATUS_UNSUCCESSFUL;

	return STATUS_SUCCESS;
}

/*
 * Copies a contiguous physical buffer range via CMD_COPY_BUFFER under Session 0.
 * When CAP_MMU == 1, establishes temporary Session 0 VA mappings per §7.3 / §5.
 */
NTSTATUS
ghci_vidmm_paging_transfer(
	GHCI_ADAPTER *a,
	uint64_t src_pa,
	uint64_t dst_pa,
	uint32_t size_bytes)
{
	uint32_t *pkt;
	GhciPktWriter w;
	uint32_t dwords;
	NTSTATUS status;

	/* Rejects null adapters or empty transfers.
	 * GHCI 1.1 §7.3: CMD_COPY_BUFFER (FILL_PATTERN==0) is byte-granular;
	 * GHCI 1.0 requires 4-byte alignment on size_bytes. */
	if (a == NULL || size_bytes == 0)
		return STATUS_INVALID_PARAMETER;
	if (!a->is_v11 && (size_bytes & 3u) != 0)
		return STATUS_INVALID_PARAMETER;

	/* Enforce physical span validity and MEM_FW_VRAM exclusion in ALL modes. */
	if (!a->cap_mmu) {
		if (!ghci_flat_span_valid(a, src_pa, size_bytes) ||
		    !ghci_flat_span_valid(a, dst_pa, size_bytes))
			return STATUS_ACCESS_VIOLATION;
	} else {
		if (!ghci_phys_span_valid(a, src_pa, size_bytes) ||
		    !ghci_phys_span_valid(a, dst_pa, size_bytes))
			return STATUS_ACCESS_VIOLATION;
	}

	/* In MMU mode, map source and destination into Session 0 GPU VA windows. */
	if (a->cap_mmu) {
		uint32_t done = 0;
		const uint32_t max_chunk = (uint32_t)(GHCI_S0_PAGING_WIN_BYTES - 4096ULL);

		ghci_lock_acquire(&a->ring.lock);
		while (done < size_bytes) {
			uint32_t chunk = size_bytes - done;
			uint64_t cur_src = src_pa + done;
			uint64_t cur_dst = dst_pa + done;
			uint64_t src_base, dst_base;
			uint64_t src_off, dst_off;
			uint64_t src_map_sz, dst_map_sz;
			NTSTATUS unmap_st;

			if (chunk > max_chunk)
				chunk = max_chunk;

			src_base = cur_src & ~4095ULL;
			src_off = cur_src - src_base;
			src_map_sz = (src_off + chunk + 4095ULL) & ~4095ULL;

			dst_base = cur_dst & ~4095ULL;
			dst_off = cur_dst - dst_base;
			dst_map_sz = (dst_off + chunk + 4095ULL) & ~4095ULL;

			status = s0_vm_map_locked(a,
						  GHCI_S0_PAGING_SRC_VA,
						  src_base,
						  src_map_sz,
						  GHCI_VM_FLAG_READ);
			if (!NT_SUCCESS(status)) {
				ghci_lock_release(&a->ring.lock);
				return status;
			}

			status = s0_vm_map_locked(a,
						  GHCI_S0_PAGING_DST_VA,
						  dst_base,
						  dst_map_sz,
						  GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE);
			if (!NT_SUCCESS(status)) {
				(void)s0_vm_unmap_locked(a, GHCI_S0_PAGING_SRC_VA, src_map_sz);
				ghci_lock_release(&a->ring.lock);
				return status;
			}

			/* Bind Session 0 and execute VA-addressed CMD_COPY_BUFFER. */
			{
				uint32_t saved_wptr = a->ring.wptr;
				uint32_t saved_nop = a->ring.nop_pad_count;

				dwords = sizeof(GhciCmdBindSession) / 4u;
				pkt = ghci_ring_begin_packet(a, dwords);
				if (pkt == NULL) {
					a->ring.wptr = saved_wptr;
					a->ring.nop_pad_count = saved_nop;
					(void)s0_vm_unmap_locked(a, GHCI_S0_PAGING_DST_VA, dst_map_sz);
					(void)s0_vm_unmap_locked(a, GHCI_S0_PAGING_SRC_VA, src_map_sz);
					ghci_lock_release(&a->ring.lock);
					return STATUS_IO_TIMEOUT;
				}
				ghci_pkt_writer_init(&w, pkt, dwords);
				ghci_pkt_emit_bind_session(&w, GHCI_SESSION_KERNEL);

				dwords = sizeof(GhciCmdCopyBuffer) / 4u;
				pkt = ghci_ring_begin_packet(a, dwords);
				if (pkt == NULL) {
					a->ring.wptr = saved_wptr;
					a->ring.nop_pad_count = saved_nop;
					(void)s0_vm_unmap_locked(a, GHCI_S0_PAGING_DST_VA, dst_map_sz);
					(void)s0_vm_unmap_locked(a, GHCI_S0_PAGING_SRC_VA, src_map_sz);
					ghci_lock_release(&a->ring.lock);
					return STATUS_IO_TIMEOUT;
				}
				ghci_pkt_writer_init(&w, pkt, dwords);
				ghci_pkt_emit_copy_buffer(&w,
							  GHCI_S0_PAGING_SRC_VA + src_off,
							  GHCI_S0_PAGING_DST_VA + dst_off,
							  chunk,
							  0,
							  0);

				ghci_ring_commit(a);
				status = ghci_ring_emit_fence_and_wait(a, NULL);
			}

			/* Always unmap Session 0 paging windows after copy completes. */
			unmap_st = s0_vm_unmap_locked(a, GHCI_S0_PAGING_DST_VA, dst_map_sz);
			if (NT_SUCCESS(status) && !NT_SUCCESS(unmap_st))
				status = unmap_st;
			unmap_st = s0_vm_unmap_locked(a, GHCI_S0_PAGING_SRC_VA, src_map_sz);
			if (NT_SUCCESS(status) && !NT_SUCCESS(unmap_st))
				status = unmap_st;

			if (!NT_SUCCESS(status)) {
				ghci_lock_release(&a->ring.lock);
				return status;
			}

			done += chunk;
		}
		ghci_lock_release(&a->ring.lock);
		return STATUS_SUCCESS;
	}

	/* Flat mode: binds kernel Session 0 before issuing the physical copy. */
	ghci_lock_acquire(&a->ring.lock);
	{
		uint32_t saved_wptr = a->ring.wptr;
		uint32_t saved_nop = a->ring.nop_pad_count;

		dwords = sizeof(GhciCmdBindSession) / 4u;
		pkt = ghci_ring_begin_packet(a, dwords);
		if (pkt == NULL) {
			a->ring.wptr = saved_wptr;
			a->ring.nop_pad_count = saved_nop;
			ghci_lock_release(&a->ring.lock);
			return STATUS_IO_TIMEOUT;
		}

		ghci_pkt_writer_init(&w, pkt, dwords);
		ghci_pkt_emit_bind_session(&w, GHCI_SESSION_KERNEL);

		/* Emits the physical-to-physical copy packet. */
		dwords = sizeof(GhciCmdCopyBuffer) / 4u;
		pkt = ghci_ring_begin_packet(a, dwords);
		if (pkt == NULL) {
			a->ring.wptr = saved_wptr;
			a->ring.nop_pad_count = saved_nop;
			ghci_lock_release(&a->ring.lock);
			return STATUS_IO_TIMEOUT;
		}

		ghci_pkt_writer_init(&w, pkt, dwords);
		ghci_pkt_emit_copy_buffer(&w, src_pa, dst_pa, size_bytes, 0, 0);

		/* Submits the ring packets and waits for completion. */
		ghci_ring_commit(a);
		status = ghci_ring_emit_fence_and_wait(a, NULL);
	}
	ghci_lock_release(&a->ring.lock);
	if (!NT_SUCCESS(status))
		return status;

	/* Succeeded: paging transfer completed. */
	return STATUS_SUCCESS;
}

/*
 * Translates a VidMm page-table update into a shadow VMA map or unmap.
 */
NTSTATUS
ghci_vidmm_update_page_table(
	GHCI_ADAPTER *a,
	GHCI_PROCESS_VM *vm,
	uint64_t gpu_va,
	uint64_t phys,
	uint64_t size,
	uint32_t vm_flags,
	uint8_t valid)
{
	NTSTATUS status;

	/* In flat-physical + local-VRAM mode (CAP_MMU==0 && CAP_PROT==0), no
	 * hardware sessions or CMD_VM_MAP exist; physical addresses are used
	 * directly under Session 0 (§3.2.0, §11.2). */
	if (a != NULL && !ghci_adapter_has_sessions(a))
		return STATUS_SUCCESS;

	/* Maps or unmaps the virtual range depending on the PTE valid flag. */
	if (valid != 0) {
		status = ghci_vm_map_range(a, vm, gpu_va, phys, size, vm_flags);
		if (!NT_SUCCESS(status))
			return status;
	} else {
		status = ghci_vm_unmap_range(a, vm, gpu_va, size);
		if (!NT_SUCCESS(status))
			return status;
	}

	/* Succeeded: shadow VMA and hardware page table updated. */
	return STATUS_SUCCESS;
}
