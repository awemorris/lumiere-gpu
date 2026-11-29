/*
 * Lumiere GPU — TDR Reset, Recovery & Debug Info Collection
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "ghci_sched.h"
#include "ghci_hw.h"

typedef struct GhciTdrDbgSnapshot {
	uint32_t magic;
	uint32_t status;
	uint32_t ctrl;
	uint32_t fault_info;
	uint32_t fault_session;
	uint64_t fault_addr;
	uint32_t ring_wptr;
	uint32_t ring_rptr;
	uint32_t session_active;
	uint32_t tdr_reset_count;
	uint32_t fault_count;
} GhciTdrDbgSnapshot;

NTSTATUS
ghci_tdr_reset_from_timeout(GHCI_ADAPTER *a)
{
	if (!a || !a->mmio_base)
		return STATUS_INVALID_PARAMETER;
	return ghci_hw_reset_and_reinit(a);
}

NTSTATUS
ghci_tdr_restart_from_timeout(GHCI_ADAPTER *a)
{
	UNREFERENCED_PARAMETER(a);
	return STATUS_SUCCESS;
}

void
ghci_tdr_collect_dbg_info(GHCI_ADAPTER *a, void *buf, uint32_t buf_bytes,
			  uint32_t *out_written)
{
	GhciTdrDbgSnapshot snap;
	uint32_t copy_bytes;

	if (out_written)
		*out_written = 0;
	if (!a || !a->mmio_base || !buf || buf_bytes == 0)
		return;

	memset(&snap, 0, sizeof(snap));
	snap.magic = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_MAGIC);
	snap.status = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_STATUS);
	snap.ctrl = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_CTRL);
	snap.fault_info = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_INFO);
	snap.fault_session = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_SESSION);
	snap.fault_addr = (uint64_t)GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_ADDR_LO) |
			  ((uint64_t)GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_ADDR_HI) << 32);
	snap.ring_wptr = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_RING_WPTR);
	snap.ring_rptr = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_RING_RPTR);
	snap.session_active = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_SESSION_ACTIVE);
	snap.tdr_reset_count = a->tdr_reset_count;
	snap.fault_count = a->fault_count;

	copy_bytes = (buf_bytes < sizeof(snap)) ? buf_bytes : (uint32_t)sizeof(snap);
	memcpy(buf, &snap, copy_bytes);
	if (out_written)
		*out_written = copy_bytes;
}
