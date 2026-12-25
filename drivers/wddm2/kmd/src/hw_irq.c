/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Interrupt and polling completion handler (W-05, W-26, W-40).
 */

#include "ghci_sched.h"
#include "ghci_hw.h"
#include "ghci_ring.h"
#include "ghci_disp.h"

/*
 * Drains completed ring fences (strict FIFO, W-26), fault log ring records
 * (W-05, without closing sessions or freeing PTs in IRQ, W-40), and display
 * events, signaling PASSIVE_LEVEL wait events.
 */
void
ghci_process_irq_or_poll(
	GHCI_ADAPTER *a)
{
	uint32_t irq_st;
	uint64_t comp_seq;
	GHCI_INFLIGHT_FENCE completed[GHCI_KMD_MAX_INFLIGHT_SEQ];
	uint32_t completed_cnt = 0;
	uint32_t i;
	uint32_t status;
	uint32_t finfo;
	uint16_t fsid;

	/* Ignores adapters whose MMIO window is not mapped. */
	if (a == NULL || a->mmio_base == NULL)
		return;

	GHCI_DBG_IRQ_ENTER();

	/* Reads and acknowledges any latched hardware interrupt bits. */
	irq_st = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_IRQ_STATUS);
	if (irq_st != 0)
		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_IRQ_STATUS, irq_st);

	/*
	 * W-56 (c): Snapshot completed fence BEFORE draining fault telemetry /
	 * per-session fault log records, followed by a memory barrier, then retire
	 * inflight fences up to that earlier snapshot. Any concurrent fault + fence
	 * arriving after this snapshot waits for the next IRQ instead of retiring
	 * without its fault record processed (spec §10.2 l.2380).
	 */
	comp_seq = ghci_ring_completed_seq(a);
	ghci_mem_barrier();

	if ((irq_st & (GHCI_IRQ_FAULT | GHCI_IRQ_WATCHDOG)) != 0 ||
	    a->fault_log_ring.cpu_va != NULL) {
		uint8_t fault_log_active =
			(a->fault_log_ring.cpu_va != NULL &&
			 a->fault_log_setup_next_seq != 0) ? 1u : 0u;

		status = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_STATUS);

		/* Whole-device fatal fault (STATUS.FAULTED): preserve MMIO FAULT_INFO for TDR! */
		if ((status & GHCI_STATUS_FAULTED) != 0) {
			finfo = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_INFO);
			fsid = ghci_hw_read_fault_session(a);

			if (!a->device_faulted) {
				a->fault_count++;
				a->last_fault_info = finfo;
				a->last_fault_session = fsid;
				a->last_fault_addr =
					(uint64_t)GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_ADDR_LO) |
					((uint64_t)GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_ADDR_HI) << 32);
			}
			a->device_faulted = 1u;
			a->reset_required = 1u;

			/* Wake any PASSIVE_LEVEL waiters immediately so they observe STATUS.FAULTED. */
			ghci_event_signal(&a->fence_event);
			ghci_event_signal(&a->disp_event);
		} else if (fault_log_active) {
			/* Drain per-session records from the hardware fault log ring (§10.2, W-05, W-56a). */
			const volatile GhciFaultRecord *recs =
				(const volatile GhciFaultRecord *)a->fault_log_ring.cpu_va;
			uint32_t guard;

			for (guard = 0; guard < GHCI_KMD_FAULT_LOG_CAP; guard++) {
				uint64_t expect_seq = a->fault_log_next_seq;
				uint32_t slot = (uint32_t)((expect_seq - a->fault_log_setup_next_seq) %
							   GHCI_KMD_FAULT_LOG_CAP);
				uint64_t rec_seq;
				uint16_t rec_sid;
				uint32_t rec_info;
				uint64_t rec_addr;

				ghci_mem_barrier();
				rec_seq = recs[slot].seq;
				if (rec_seq < expect_seq)
					break;
				if (rec_seq > expect_seq) {
					/* W-56 (a): Ring overflow gap — resync across all live slots (§10.2 l.2365). */
					uint64_t max_seq = rec_seq;
					uint32_t k;

					for (k = 0; k < GHCI_KMD_FAULT_LOG_CAP; k++) {
						uint64_t s = recs[k].seq;
						if (s >= expect_seq) {
							uint16_t ksid = (uint16_t)(recs[k].session_id & 0xFFFFu);
							if (ksid >= GHCI_SESSION_CLIENT_MIN)
								ghci_session_handle_fault(a, ksid);
							if (s > max_seq)
								max_seq = s;
						}
					}
					a->fault_log_next_seq = max_seq + 1u;
					a->fault_count++;
					break;
				}

				ghci_mem_barrier();
				rec_sid = (uint16_t)(recs[slot].session_id & 0xFFFFu);
				rec_info = recs[slot].fault_info_word;
				rec_addr = recs[slot].fault_addr;

				a->fault_log_next_seq++;
				a->fault_count++;
				a->last_fault_info = rec_info;
				a->last_fault_session = rec_sid;
				a->last_fault_addr = rec_addr;

				/* Marks session guilty/pending-close ONLY (no ring/PT free in IRQ!). */
				if (rec_sid >= GHCI_SESSION_CLIENT_MIN)
					ghci_session_handle_fault(a, rec_sid);
			}
		} else if ((irq_st & (GHCI_IRQ_FAULT | GHCI_IRQ_WATCHDOG)) != 0) {
			/* W-56 (b): MMIO fallback ONLY when fault log ring is absent/inactive. */
			finfo = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_INFO);
			fsid = ghci_hw_read_fault_session(a);

			a->fault_count++;
			a->last_fault_info = finfo;
			a->last_fault_session = fsid;
			a->last_fault_addr =
				(uint64_t)GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_ADDR_LO) |
				((uint64_t)GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_ADDR_HI) << 32);

			/* Safe to W1C clear only when STATUS.FAULTED == 0. */
			if (finfo != 0)
				GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_FAULT_INFO, finfo);

			if (fsid >= GHCI_SESSION_CLIENT_MIN)
				ghci_session_handle_fault(a, fsid);
		}
	}

	/* Retires completed in-flight fences in strict FIFO order up to the
	 * pre-fault-drain comp_seq snapshot under inflight_lock (W-26, W-56c). */
	ghci_lock_acquire(&a->inflight_lock);
	while (a->inflight_count > 0) {
		GHCI_INFLIGHT_FENCE *f = &a->inflight[a->inflight_tail];

		if (!f->valid || (int64_t)(comp_seq - f->hw_seq) < 0)
			break;

		completed[completed_cnt++] = *f;
		f->valid = 0;
		a->inflight_tail = (a->inflight_tail + 1u) % GHCI_KMD_MAX_INFLIGHT_SEQ;
		a->inflight_count--;
	}
	ghci_lock_release(&a->inflight_lock);

	for (i = 0; i < completed_cnt; i++) {
		if (a->notify_dma_completed_fn != NULL)
			a->notify_dma_completed_fn(a,
						   completed[i].node_ordinal,
						   completed[i].submission_fence_id);
	}

	if ((irq_st & GHCI_IRQ_FENCE) != 0 || completed_cnt > 0)
		ghci_event_signal(&a->fence_event);

	/* Signals DSQ completion waiters and polls display events. */
	if ((irq_st & GHCI_IRQ_DISPLAY) != 0)
		ghci_event_signal(&a->disp_event);

	if (a->cap_disp && ((irq_st & GHCI_IRQ_DISPLAY) != 0 || a->polled_mode))
		ghci_disp_poll_events(a);

	GHCI_DBG_IRQ_EXIT();
}
