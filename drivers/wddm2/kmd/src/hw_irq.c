/*
 * Lumiere GPU — Interrupt & Polling Completion Handler
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "ghci_sched.h"
#include "ghci_hw.h"
#include "ghci_ring.h"
#include "ghci_disp.h"

void
ghci_process_irq_or_poll(GHCI_ADAPTER *a)
{
	uint32_t irq_st;
	uint64_t comp_seq;
	uint32_t i;

	if (!a || !a->mmio_base)
		return;

	irq_st = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_IRQ_STATUS);
	if (irq_st)
		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_IRQ_STATUS, irq_st);

	comp_seq = ghci_ring_completed_seq(a);
	for (i = 0; i < GHCI_KMD_MAX_INFLIGHT_SEQ; i++) {
		GHCI_INFLIGHT_FENCE *f = &a->inflight[i];
		if (f->valid && (int64_t)(comp_seq - f->hw_seq) >= 0) {
			if (a->notify_dma_completed_fn)
				a->notify_dma_completed_fn(a, f->node_ordinal,
							   f->submission_fence_id);
			f->valid = 0;
		}
	}

	if (irq_st & (GHCI_IRQ_FAULT | GHCI_IRQ_WATCHDOG)) {
		uint32_t status = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_STATUS);
		uint32_t finfo = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_INFO);
		uint16_t fsid = ghci_hw_read_fault_session(a);

		a->fault_count++;
		a->last_fault_info = finfo;
		a->last_fault_session = fsid;
		a->last_fault_addr =
			(uint64_t)GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_ADDR_LO) |
			((uint64_t)GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_ADDR_HI) << 32);

		if ((status & GHCI_STATUS_FAULTED) == 0 && fsid >= GHCI_SESSION_CLIENT_MIN) {
			/* Per-session fault isolation: only VictimVm is closed */
			ghci_session_handle_fault(a, fsid);
		}
	}

	if (a->cap_disp && ((irq_st & GHCI_IRQ_DISPLAY) || a->polled_mode))
		ghci_disp_poll_events(a);
}
