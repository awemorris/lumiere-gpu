/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * TDR reset, recovery, and debug info collection.
 */

#include "ghci_sched.h"
#include "ghci_hw.h"

/*
 * Register and diagnostic counter snapshot written to TDR debug buffers.
 */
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

/*
 * Resets and reinitializes the adapter in response to a TDR timeout.
 */
NTSTATUS
ghci_tdr_reset_from_timeout(
	GHCI_ADAPTER *a)
{
	NTSTATUS status;

	/* Rejects adapters without a mapped MMIO window. */
	if (a == NULL || a->mmio_base == NULL)
		return STATUS_INVALID_PARAMETER;

	/* Performs a full hardware reset and reinitialization. */
	status = ghci_hw_reset_and_reinit(a);
	if (!NT_SUCCESS(status))
		return status;

	/* Succeeded: adapter reset complete. */
	return STATUS_SUCCESS;
}

/*
 * Completes the TDR restart phase after dxgkrnl finishes timeout recovery.
 */
NTSTATUS
ghci_tdr_restart_from_timeout(
	GHCI_ADAPTER *a)
{
	UNREFERENCED_PARAMETER(a);

	/* Succeeded: all state was restored during reset. */
	return STATUS_SUCCESS;
}

/*
 * Collects a register and fault-counter snapshot into a caller debug buffer.
 */
void
ghci_tdr_collect_dbg_info(
	GHCI_ADAPTER *a,
	void *buf,
	uint32_t buf_bytes,
	uint32_t *out_written)
{
	GhciTdrDbgSnapshot snap;
	uint32_t copy_bytes;

	/* Clears the written byte count before validating arguments. */
	if (out_written != NULL)
		*out_written = 0;

	/* Ignores calls with missing adapter, MMIO window, or output buffer. */
	if (a == NULL || a->mmio_base == NULL || buf == NULL || buf_bytes == 0)
		return;

	/* Samples the hardware registers and driver fault counters. */
	memset(&snap, 0, sizeof(snap));
	snap.magic = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_MAGIC);
	snap.status = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_STATUS);
	snap.ctrl = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_CTRL);
	snap.fault_info = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_INFO);
	snap.fault_session = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_SESSION);
	snap.fault_addr =
		(uint64_t)GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_ADDR_LO) |
		((uint64_t)GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_ADDR_HI) << 32);
	snap.ring_wptr = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_RING_WPTR);
	snap.ring_rptr = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_RING_RPTR);
	snap.session_active = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_SESSION_ACTIVE);
	snap.tdr_reset_count = a->tdr_reset_count;
	snap.fault_count = a->fault_count;

	/* Copies as much of the snapshot as fits in the caller's buffer. */
	copy_bytes = (uint32_t)sizeof(snap);
	if (buf_bytes < sizeof(snap))
		copy_bytes = buf_bytes;

	memcpy(buf, &snap, copy_bytes);
	if (out_written != NULL)
		*out_written = copy_bytes;
}
