/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * WDDM 2.x VidMm paging operations (transfer and page-table update)
 * (W-07, W-38, W-41, W-42, W-43, W-44).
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

/*
 * Unmaps a Session 0 paging window, handling NEED_BUF and reclaiming freed
 * intermediate PT pages from GhciVmUnmapComp.entries[] back to the VRAM PT pool
 * (W-38, W-42, W-43). Caller holds paging_mutex (NOT ring.lock).
 */
static NTSTATUS
s0_vm_unmap(
	GHCI_ADAPTER *a,
	uint64_t gpu_va,
	uint64_t size)
{
	uint32_t dwords = sizeof(GhciCmdVmUnmap) / 4u;
	GHCI_DMA_BUF comp_buf;
	uint8_t is_temp_buf = 0u;
	uint32_t attempt;
	NTSTATUS st = STATUS_UNSUCCESSFUL;

	ghci_mutex_acquire(&a->vm_op_mutex);
	comp_buf = a->vm_comp_buf;

	for (attempt = 0; attempt < 2u; attempt++) {
		GhciVmUnmapComp *comp = (GhciVmUnmapComp *)comp_buf.cpu_va;
		uint32_t *pkt;
		GhciPktWriter w;

		memset(comp, 0, comp_buf.size_bytes);
		ghci_mem_barrier();

		for (;;) {
			st = ghci_ring_lock_with_space(a, dwords * 2u);
			if (!NT_SUCCESS(st))
				break;
			pkt = ghci_ring_reserve_locked(a, dwords);
			if (pkt != NULL)
				break;
			ghci_lock_release(&a->ring.lock);
		}
		if (!NT_SUCCESS(st))
			break;

		ghci_pkt_writer_init(&w, pkt, dwords);
		ghci_pkt_emit_vm_unmap(&w,
				       GHCI_SESSION_KERNEL,
				       gpu_va,
				       size,
				       comp_buf.dma_pa,
				       comp_buf.size_bytes);
		ghci_ring_commit(a);
		ghci_lock_release(&a->ring.lock);

		st = ghci_ring_emit_fence_and_wait(a, NULL);
		if (!NT_SUCCESS(st)) {
			if (is_temp_buf) {
				ghci_adapter_defer_zombie_dma(a, &comp_buf);
				is_temp_buf = 0u;
			}
			break;
		}

		ghci_mem_barrier();
		if (comp->status == GHCI_VM_UNMAP_NEED_BUF && attempt == 0) {
			uint32_t req_bytes = comp->required_bytes;
			GHCI_DMA_BUF big_buf;

			if (req_bytes < comp_buf.size_bytes || req_bytes > (16u * 1024u * 1024u)) {
				st = STATUS_UNSUCCESSFUL;
				break;
			}
			req_bytes = (req_bytes + 4095u) & ~4095u;
			memset(&big_buf, 0, sizeof(big_buf));
			if (a->alloc_dma_fn == NULL ||
			    a->alloc_dma_fn(a, req_bytes, 64u, a->effective_host_limit, &big_buf) != 0) {
				st = STATUS_NO_MEMORY;
				break;
			}
			comp_buf = big_buf;
			is_temp_buf = 1u;
			continue;
		}

		if (comp->status != GHCI_VM_UNMAP_OK) {
			st = STATUS_UNSUCCESSFUL;
			break;
		}

		/* Reclaim freed Session 0 intermediate PT pages AFTER fence completes (W-38). */
		{
			uint32_t max_ent = (comp_buf.size_bytes > sizeof(GhciVmUnmapComp)) ?
					   (uint32_t)((comp_buf.size_bytes - sizeof(GhciVmUnmapComp)) /
						      sizeof(GhciVmUnmapEntry)) : 0u;
			uint32_t n = comp->written_count;
			uint32_t i;

			if (n > max_ent)
				n = max_ent;
			for (i = 0; i < n; i++)
				ghci_s0_reclaim_pt_range(a, comp->entries[i].pa, comp->entries[i].bytes);
		}

		st = STATUS_SUCCESS;
		break;
	}

	if (is_temp_buf && a->free_dma_fn != NULL)
		a->free_dma_fn(a, &comp_buf);

	ghci_mutex_release(&a->vm_op_mutex);
	return st;
}

/*
 * Maps a page-aligned range into Session 0 (caller holds paging_mutex, NOT ring.lock).
 * Acquires vm_op_mutex around vm_comp_buf and PT allocation (with LRU eviction, W-41).
 */
static NTSTATUS
s0_vm_map(
	GHCI_ADAPTER *a,
	uint64_t gpu_va,
	uint64_t phys,
	uint64_t size,
	uint32_t vm_flags)
{
	GhciVmMapComp *comp;
	uint64_t pt_pa = 0;
	uint32_t pt_bytes = 0;
	uint32_t attempts;
	uint32_t dwords = sizeof(GhciCmdVmMap) / 4u;
	NTSTATUS st = STATUS_UNSUCCESSFUL;

	ghci_mutex_acquire(&a->vm_op_mutex);
	comp = (GhciVmMapComp *)a->vm_comp_buf.cpu_va;

	for (attempts = 0; attempts < 16u; attempts++) {
		uint32_t *pkt;
		GhciPktWriter w;

		memset(comp, 0, sizeof(*comp));
		ghci_mem_barrier();

		for (;;) {
			st = ghci_ring_lock_with_space(a, dwords * 2u);
			if (!NT_SUCCESS(st))
				break;
			pkt = ghci_ring_reserve_locked(a, dwords);
			if (pkt != NULL)
				break;
			ghci_lock_release(&a->ring.lock);
		}
		if (!NT_SUCCESS(st))
			break;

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
		ghci_lock_release(&a->ring.lock);

		st = ghci_ring_emit_fence_and_wait(a, NULL);
		if (!NT_SUCCESS(st))
			break;

		ghci_mem_barrier();
		if (comp->status == GHCI_VM_MAP_OK) {
			st = STATUS_SUCCESS;
			break;
		}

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
			if (node == NULL) {
				st = STATUS_NO_MEMORY;
				break;
			}
			if (ghci_pt_alloc_with_evict_locked(a, NULL, req_bytes, req_align, &node->buf) != 0) {
				ghci_kfree(node);
				st = STATUS_NO_MEMORY;
				break;
			}
			if (!node->buf.is_vram && node->buf.cpu_va != NULL)
				memset(node->buf.cpu_va, 0, node->buf.size_bytes);
			node->next = a->session0_pt_allocs;
			a->session0_pt_allocs = node;
			pt_pa = node->buf.dma_pa;
			pt_bytes = node->buf.size_bytes;
			continue;
		}

		/* Unexpected COLLISION or error: escalate to reset so window cannot wedge (W-43). */
		a->reset_required = 1u;
		st = STATUS_UNSUCCESSFUL;
		break;
	}

	ghci_mutex_release(&a->vm_op_mutex);
	return st;
}

/*
 * Copies a contiguous physical buffer range via CMD_COPY_BUFFER under Session 0.
 * Serialized at PASSIVE_LEVEL via a->paging_mutex (NEVER holds ring.lock across
 * fence waits, W-42). When CAP_MMU == 1, establishes temporary Session 0 VA
 * mappings per §7.3 / §5 and reclaims freed PT pages on unmap (W-38).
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

	ghci_mutex_acquire(&a->paging_mutex);

	if (a->device_faulted || a->reset_required) {
		ghci_mutex_release(&a->paging_mutex);
		return STATUS_DEVICE_HUNG;
	}

	/* In MMU mode, map source and destination into Session 0 GPU VA windows. */
	if (a->cap_mmu) {
		uint32_t done = 0;
		const uint32_t max_chunk = (uint32_t)(GHCI_S0_PAGING_WIN_BYTES - 4096ULL);
		/* W-44: on UMA (vram_size == 0), map Session 0 windows COHERENT so L2 never serves stale host writes. */
		uint32_t src_flags = GHCI_VM_FLAG_READ |
				     ((a->vram_size == 0) ? GHCI_VM_FLAG_COHERENT : 0u);
		uint32_t dst_flags = GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE |
				     ((a->vram_size == 0) ? GHCI_VM_FLAG_COHERENT : 0u);

		/* Clean up any stale Session 0 windows if a prior non-timeout error left them mapped (W-43). */
		if (a->s0_dst_mapped_size != 0) {
			status = s0_vm_unmap(a, GHCI_S0_PAGING_DST_VA, a->s0_dst_mapped_size);
			if (!NT_SUCCESS(status)) {
				a->reset_required = 1u;
				ghci_mutex_release(&a->paging_mutex);
				return status;
			}
			a->s0_dst_mapped_size = 0;
		}
		if (a->s0_src_mapped_size != 0) {
			status = s0_vm_unmap(a, GHCI_S0_PAGING_SRC_VA, a->s0_src_mapped_size);
			if (!NT_SUCCESS(status)) {
				a->reset_required = 1u;
				ghci_mutex_release(&a->paging_mutex);
				return status;
			}
			a->s0_src_mapped_size = 0;
		}

		while (done < size_bytes) {
			uint32_t chunk = size_bytes - done;
			uint64_t cur_src = src_pa + done;
			uint64_t cur_dst = dst_pa + done;
			uint64_t src_base, dst_base;
			uint64_t src_off, dst_off;
			uint64_t src_map_sz, dst_map_sz;
			uint32_t need_dw;
			uint8_t emit_inval_l2 = (a->vram_size == 0 && a->l2_kb > 0 && a->is_v11) ? 1u : 0u;
			NTSTATUS unmap_st;

			if (chunk > max_chunk)
				chunk = max_chunk;

			src_base = cur_src & ~4095ULL;
			src_off = cur_src - src_base;
			src_map_sz = (src_off + chunk + 4095ULL) & ~4095ULL;

			dst_base = cur_dst & ~4095ULL;
			dst_off = cur_dst - dst_base;
			dst_map_sz = (dst_off + chunk + 4095ULL) & ~4095ULL;

			status = s0_vm_map(a, GHCI_S0_PAGING_SRC_VA, src_base, src_map_sz, src_flags);
			if (!NT_SUCCESS(status)) {
				ghci_mutex_release(&a->paging_mutex);
				return status;
			}
			a->s0_src_mapped_size = src_map_sz;

			status = s0_vm_map(a, GHCI_S0_PAGING_DST_VA, dst_base, dst_map_sz, dst_flags);
			if (!NT_SUCCESS(status)) {
				if (!a->reset_required) {
					if (NT_SUCCESS(s0_vm_unmap(a, GHCI_S0_PAGING_SRC_VA, src_map_sz)))
						a->s0_src_mapped_size = 0;
					else
						a->reset_required = 1u;
				}
				ghci_mutex_release(&a->paging_mutex);
				return status;
			}
			a->s0_dst_mapped_size = dst_map_sz;

			/* Bind Session 0 (+ GHCI 1.0 END_RENDER_PASS W-31 + optional UMA L2 invalidate W-44) and copy (W-53). */
			need_dw = 1u + (sizeof(GhciCmdBindSession) +
					sizeof(GhciCmdCopyBuffer) +
					(emit_inval_l2 ? sizeof(GhciCmdBarrier) : 0u)) / 4u;
			for (;;) {
				uint32_t saved_wptr;
				uint32_t saved_nop;
				uint32_t saved_sess;

				status = ghci_ring_lock_with_space(a, need_dw * 2u);
				if (!NT_SUCCESS(status))
					break;

				saved_wptr = a->ring.wptr;
				saved_nop = a->ring.nop_pad_count;
				saved_sess = a->active_session;

				if (!a->is_v11 && a->active_session != 0u) {
					pkt = ghci_ring_reserve_locked(a, 1u);
					if (pkt == NULL) {
						a->ring.wptr = saved_wptr;
						a->ring.nop_pad_count = saved_nop;
						a->active_session = saved_sess;
						ghci_lock_release(&a->ring.lock);
						continue;
					}
					ghci_pkt_writer_init(&w, pkt, 1u);
					ghci_pkt_emit_end_render_pass(&w);
				}

				dwords = sizeof(GhciCmdBindSession) / 4u;
				pkt = ghci_ring_reserve_locked(a, dwords);
				if (pkt == NULL) {
					a->ring.wptr = saved_wptr;
					a->ring.nop_pad_count = saved_nop;
					a->active_session = saved_sess;
					ghci_lock_release(&a->ring.lock);
					continue;
				}
				ghci_pkt_writer_init(&w, pkt, dwords);
				ghci_pkt_emit_bind_session(&w, GHCI_SESSION_KERNEL);
				a->active_session = GHCI_SESSION_KERNEL;

				if (emit_inval_l2) {
					dwords = sizeof(GhciCmdBarrier) / 4u;
					pkt = ghci_ring_reserve_locked(a, dwords);
					if (pkt == NULL) {
						a->ring.wptr = saved_wptr;
						a->ring.nop_pad_count = saved_nop;
						a->active_session = saved_sess;
						ghci_lock_release(&a->ring.lock);
						continue;
					}
					ghci_pkt_writer_init(&w, pkt, dwords);
					ghci_pkt_emit_barrier(&w,
							      GHCI_STAGE_BLT | GHCI_STAGE_CS | GHCI_STAGE_ROP,
							      GHCI_STAGE_BLT,
							      GHCI_BARRIER_FLAG_WAIT_IDLE |
							      GHCI_BARRIER_FLAG_INVAL_L2);
				}

				dwords = sizeof(GhciCmdCopyBuffer) / 4u;
				pkt = ghci_ring_reserve_locked(a, dwords);
				if (pkt == NULL) {
					a->ring.wptr = saved_wptr;
					a->ring.nop_pad_count = saved_nop;
					a->active_session = saved_sess;
					ghci_lock_release(&a->ring.lock);
					continue;
				}
				ghci_pkt_writer_init(&w, pkt, dwords);
				ghci_pkt_emit_copy_buffer(&w,
							  GHCI_S0_PAGING_SRC_VA + src_off,
							  GHCI_S0_PAGING_DST_VA + dst_off,
							  chunk,
							  0,
							  0);
				ghci_ring_commit(a);
				ghci_lock_release(&a->ring.lock);
				break;
			}
			if (NT_SUCCESS(status))
				status = ghci_ring_emit_fence_and_wait(a, NULL);

			/* Unmap Session 0 windows unless device timed out / needs reset (W-43). */
			if (!a->reset_required) {
				unmap_st = s0_vm_unmap(a, GHCI_S0_PAGING_DST_VA, dst_map_sz);
				if (NT_SUCCESS(unmap_st))
					a->s0_dst_mapped_size = 0;
				else
					a->reset_required = 1u;
				if (NT_SUCCESS(status) && !NT_SUCCESS(unmap_st))
					status = unmap_st;

				if (!a->reset_required) {
					unmap_st = s0_vm_unmap(a, GHCI_S0_PAGING_SRC_VA, src_map_sz);
					if (NT_SUCCESS(unmap_st))
						a->s0_src_mapped_size = 0;
					else
						a->reset_required = 1u;
					if (NT_SUCCESS(status) && !NT_SUCCESS(unmap_st))
						status = unmap_st;
				}
			}

			if (!NT_SUCCESS(status)) {
				ghci_mutex_release(&a->paging_mutex);
				return status;
			}

			done += chunk;
		}

		ghci_mutex_release(&a->paging_mutex);
		return STATUS_SUCCESS;
	}

	/* Flat mode: hold ring.lock ONLY for writing packets + doorbell, wait outside (W-17, W-53). */
	{
		uint32_t need_dw = (sizeof(GhciCmdBindSession) + sizeof(GhciCmdCopyBuffer)) / 4u;

		for (;;) {
			uint32_t saved_wptr;
			uint32_t saved_nop;

			status = ghci_ring_lock_with_space(a, need_dw * 2u);
			if (!NT_SUCCESS(status)) {
				ghci_mutex_release(&a->paging_mutex);
				return status;
			}

			saved_wptr = a->ring.wptr;
			saved_nop = a->ring.nop_pad_count;

			dwords = sizeof(GhciCmdBindSession) / 4u;
			pkt = ghci_ring_reserve_locked(a, dwords);
			if (pkt == NULL) {
				a->ring.wptr = saved_wptr;
				a->ring.nop_pad_count = saved_nop;
				ghci_lock_release(&a->ring.lock);
				continue;
			}

			ghci_pkt_writer_init(&w, pkt, dwords);
			ghci_pkt_emit_bind_session(&w, GHCI_SESSION_KERNEL);

			dwords = sizeof(GhciCmdCopyBuffer) / 4u;
			pkt = ghci_ring_reserve_locked(a, dwords);
			if (pkt == NULL) {
				a->ring.wptr = saved_wptr;
				a->ring.nop_pad_count = saved_nop;
				ghci_lock_release(&a->ring.lock);
				continue;
			}

			ghci_pkt_writer_init(&w, pkt, dwords);
			ghci_pkt_emit_copy_buffer(&w, src_pa, dst_pa, size_bytes, 0, 0);
			ghci_ring_commit(a);
			ghci_lock_release(&a->ring.lock);
			break;
		}

		status = ghci_ring_emit_fence_and_wait(a, NULL);
	}
	ghci_mutex_release(&a->paging_mutex);
	return status;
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

	if (valid != 0) {
		status = ghci_vm_map_range(a, vm, gpu_va, phys, size, vm_flags);
		if (!NT_SUCCESS(status))
			return status;
	} else {
		status = ghci_vm_unmap_range(a, vm, gpu_va, size);
		if (!NT_SUCCESS(status))
			return status;
	}

	return STATUS_SUCCESS;
}
