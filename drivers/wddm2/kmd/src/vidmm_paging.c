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
#include "ghci_ring.h"
#include "ghci_pkt_emit.h"

/*
 * Copies a contiguous physical buffer range via CMD_COPY_BUFFER under Session 0.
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

	/* In flat mode (incl. flat-physical + local-VRAM), enforce non-crossing
	 * single-range spans and MEM_FW_VRAM exclusion (§11.2, §13.3). */
	if (!a->cap_mmu) {
		if (!ghci_flat_span_valid(a, src_pa, size_bytes) ||
		    !ghci_flat_span_valid(a, dst_pa, size_bytes))
			return STATUS_ACCESS_VIOLATION;
	}

	/* Binds kernel Session 0 before issuing the paging copy. */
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
			return STATUS_TIMEOUT;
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
			return STATUS_TIMEOUT;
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
