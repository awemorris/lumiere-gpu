/*
 * Lumiere GPU — WDDM 2.x VidMm Paging Operations (Transfer & UpdatePageTable)
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "ghci_vidmm.h"
#include "ghci_ring.h"
#include "ghci_pkt_emit.h"

NTSTATUS
ghci_vidmm_paging_transfer(GHCI_ADAPTER *a, uint64_t src_pa,
			    uint64_t dst_pa, uint32_t size_bytes)
{
	uint32_t *pkt;
	GhciPktWriter w;
	uint32_t dwords;

	if (!a || size_bytes == 0 || (size_bytes & 3u) != 0)
		return STATUS_INVALID_PARAMETER;

	if (!a->cap_blt)
		return STATUS_NOT_SUPPORTED;

	/* Bind Session 0 for kernel paging transfer */
	dwords = sizeof(GhciCmdBindSession) / 4u;
	pkt = ghci_ring_begin_packet(a, dwords);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, dwords);
	ghci_pkt_emit_bind_session(&w, GHCI_SESSION_KERNEL);

	dwords = sizeof(GhciCmdCopyBuffer) / 4u;
	pkt = ghci_ring_begin_packet(a, dwords);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, dwords);
	ghci_pkt_emit_copy_buffer(&w, src_pa, dst_pa, size_bytes, 0, 0);

	ghci_ring_commit(a);
	return ghci_ring_emit_fence_and_wait(a, NULL);
}

NTSTATUS
ghci_vidmm_update_page_table(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm,
			      uint64_t gpu_va, uint64_t phys,
			      uint64_t size, uint32_t vm_flags,
			      uint8_t valid)
{
	if (valid)
		return ghci_vm_map_range(a, vm, gpu_va, phys, size, vm_flags);
	return ghci_vm_unmap_range(a, vm, gpu_va, size);
}
