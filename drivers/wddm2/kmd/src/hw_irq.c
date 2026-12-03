/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Interrupt and polling completion handler.
 */

#include "ghci_sched.h"
#include "ghci_hw.h"
#include "ghci_ring.h"
#include "ghci_disp.h"

/*
 * Drains completed ring fences, fault notifications, and display events.
 */
void
ghci_process_irq_or_poll(
	GHCI_ADAPTER *a)
{
	uint32_t irq_st;
	uint64_t comp_seq;
	uint32_t i;
	GHCI_INFLIGHT_FENCE *f;
	uint32_t status;
	uint32_t finfo;
	uint16_t fsid;

	/* Ignores adapters whose MMIO window is not mapped. */
	if (a == NULL || a->mmio_base == NULL)
		return;

	/* Reads and acknowledges any latched hardware interrupt bits. */
	irq_st = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_IRQ_STATUS);
	if (irq_st != 0)
		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_IRQ_STATUS, irq_st);

	/* Retires every in-flight fence whose hardware sequence has completed. */
	comp_seq = ghci_ring_completed_seq(a);
	for (i = 0; i < GHCI_KMD_MAX_INFLIGHT_SEQ; i++) {
		f = &a->inflight[i];
		if (f->valid && (int64_t)(comp_seq - f->hw_seq) >= 0) {
			if (a->notify_dma_completed_fn != NULL)
				a->notify_dma_completed_fn(a,
							   f->node_ordinal,
							   f->submission_fence_id);
			f->valid = 0;
		}
	}

	/* Captures fault telemetry and isolates per-session faults when reported. */
	if ((irq_st & (GHCI_IRQ_FAULT | GHCI_IRQ_WATCHDOG)) != 0) {
		status = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_STATUS);
		finfo = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_INFO);
		fsid = ghci_hw_read_fault_session(a);

		a->fault_count++;
		a->last_fault_info = finfo;
		a->last_fault_session = fsid;
		a->last_fault_addr =
			(uint64_t)GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_ADDR_LO) |
			((uint64_t)GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_ADDR_HI) << 32);

		/* W1C clear FAULT_INFO so subsequent faults can latch hardware registers. */
		if (finfo != 0)
			GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_FAULT_INFO, finfo);

		/* Closes only the offending client session when the device is not globally faulted. */
		if ((status & GHCI_STATUS_FAULTED) == 0 && fsid >= GHCI_SESSION_CLIENT_MIN)
			ghci_session_handle_fault(a, fsid);
	}

	/* Polls display events on display interrupts or in polled mode. */
	if (a->cap_disp && ((irq_st & GHCI_IRQ_DISPLAY) != 0 || a->polled_mode))
		ghci_disp_poll_events(a);
}
