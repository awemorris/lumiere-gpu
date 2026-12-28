/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Display Service Queue (DSQ 0x50..0x57) and VidPn management
 * (W-12, W-13, W-45, W-46, W-47, W-48).
 */

#include "ghci_disp.h"
#include "ghci_hw.h"
#include "ghci_ring.h"
#include "ghci_pkt_emit.h"

#define GHCI_DISP_COMP_WAIT_US		1000000ULL
/* W-54(a): Progress-stall limit while primary ring still has client work ahead
 * of CMD_DISP_* (> 2 s WDT so long single jobs do not falsely reset the GPU). */
#define GHCI_DISP_RING_STALL_WAIT_US	5000000ULL

/* Allocates a non-zero 56-bit DSQ completion token (caller holds d->cmd_mutex, W-47). */
static uint64_t
ghci_disp_next_comp_val_locked(
	GHCI_DISP_STATE *d)
{
	uint64_t v = d->next_comp_val & GHCI_DISP_COMP_VAL_MASK;

	if (v == 0)
		v = 1u;
	d->next_comp_val = (v + 1u) & GHCI_DISP_COMP_VAL_MASK;
	if (d->next_comp_val == 0)
		d->next_comp_val = 1u;
	return v;
}

/*
 * Waits asynchronously for a DSQ COMP_WRITE completion word written by the
 * display service queue (§13.2) at PASSIVE_LEVEL using IRQ-signaled events
 * instead of 1 s KeStallExecutionProcessor busy-wait (W-12, W-45, W-48).
 * Must be called WITHOUT holding ring.lock.
 *
 * Unified timeout policy (W-45): on STATUS_IO_TIMEOUT, sets a->reset_required
 * so callers NEVER free or reuse live DSQ buffers until CTRL.RESET cancels the
 * display queue (§13.2 l.3519).
 */
static NTSTATUS
ghci_disp_wait_comp(
	GHCI_ADAPTER *a,
	volatile uint64_t *comp_ptr,
	uint64_t expected_val,
	uint8_t is_event_setup,
	uint64_t *out_word)
{
	uint64_t stall_start_us;
	uint32_t last_rptr;
	uint64_t last_comp;

	if (a == NULL || comp_ptr == NULL)
		return STATUS_INVALID_PARAMETER;

	stall_start_us = ghci_monotonic_us();
	last_rptr = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_RING_RPTR);
	last_comp = ghci_ring_completed_seq(a);
	for (;;) {
		uint32_t snap = ghci_event_snapshot(&a->disp_event);
		uint64_t word;
		uint32_t hw_st;
		uint32_t cur_rptr;
		uint64_t cur_comp;
		uint64_t now_us;
		uint64_t limit_us;
		uint64_t elapsed;

		ghci_mem_barrier();
		word = *comp_ptr;
		if (is_event_setup) {
			if (word != 0) {
				if (out_word != NULL)
					*out_word = word;
				if ((word & GHCI_DISP_COMP_CANCEL_BIT) != 0)
					return STATUS_CANCELLED;
				return STATUS_SUCCESS;
			}
		} else {
			if ((word & GHCI_DISP_COMP_VAL_MASK) == expected_val) {
				uint32_t comp_status =
					(uint32_t)((word >> GHCI_DISP_COMP_STATUS_SHIFT) &
						   GHCI_DISP_COMP_STATUS_MASK);

				if (out_word != NULL)
					*out_word = word;
				if ((word & GHCI_DISP_COMP_CANCEL_BIT) != 0)
					return STATUS_CANCELLED;
				if (comp_status != 0)
					return STATUS_INVALID_DEVICE_STATE;
				return STATUS_SUCCESS;
			}
		}

		hw_st = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_STATUS);
		if ((hw_st & GHCI_STATUS_FAULTED) != 0) {
			a->device_faulted = 1u;
			a->reset_required = 1u;
			return STATUS_DEVICE_HUNG;
		}

		/*
		 * W-54(a): Progress-aware wait — re-arm stall deadline whenever
		 * primary ring RPTR or completed fence advances. While the ring
		 * still has queued work ahead of CMD_DISP_* (cur_rptr != wptr),
		 * use GHCI_DISP_RING_STALL_WAIT_US (5 s > 2 s WDT) so a single
		 * legitimate long client job never triggers a false GPU reset.
		 */
		cur_rptr = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_RING_RPTR);
		cur_comp = ghci_ring_completed_seq(a);
		now_us = ghci_monotonic_us();
		if (cur_rptr != last_rptr || cur_comp != last_comp) {
			last_rptr = cur_rptr;
			last_comp = cur_comp;
			stall_start_us = now_us;
		}

		limit_us = (cur_rptr != a->ring.wptr)
			   ? GHCI_DISP_RING_STALL_WAIT_US
			   : GHCI_DISP_COMP_WAIT_US;
		elapsed = now_us - stall_start_us;
		if (elapsed >= limit_us)
			break;

		{
			uint64_t rem = limit_us - elapsed;
			uint32_t wait_us = (rem > 20000ULL) ? 20000u : (uint32_t)rem;

			ghci_event_wait_since_us(&a->disp_event, snap, wait_us);
		}
	}

	/* Unified timeout policy (W-45): mark adapter for reset; do not free/reuse buffers. */
	a->reset_required = 1u;
	return STATUS_IO_TIMEOUT;
}

/* Registers all per-DC display event rings (caller holds d->cmd_mutex). */
static NTSTATUS
ghci_disp_register_event_rings_locked(
	GHCI_ADAPTER *a,
	GHCI_DISP_STATE *d)
{
	uint32_t dc;
	uint32_t *pkt;
	GhciPktWriter w;
	NTSTATUS st;

	for (dc = 0; dc < d->display_count; dc++) {
		volatile uint64_t *comp_ptr = (volatile uint64_t *)d->dc[dc].event_comp_buf.cpu_va;
		uint64_t comp_word = 0;
		uint8_t mask = GHCI_DISP_EVENT_MASK_HOTPLUG |
			       GHCI_DISP_EVENT_MASK_UNDERFLOW |
			       GHCI_DISP_EVENT_MASK_DISP_ERROR;

		if (d->dc[dc].vsync_enabled)
			mask |= GHCI_DISP_EVENT_MASK_VSYNC;

		memset(d->dc[dc].event_ring_buf.cpu_va, 0, d->dc[dc].event_ring_buf.size_bytes);
		*comp_ptr = 0;
		ghci_mem_barrier();

		for (;;) {
			st = ghci_ring_lock_with_space(a, (sizeof(GhciCmdDispEventSetup) / 4u) * 2u);
			if (!NT_SUCCESS(st))
				return st;
			pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdDispEventSetup) / 4u);
			if (pkt != NULL)
				break;
			ghci_lock_release(&a->ring.lock);
		}

		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispEventSetup) / 4u);
		ghci_pkt_emit_disp_event_setup(&w,
					       GHCI_DISP_EVENT_FLAG_ENABLE |
					       GHCI_DISP_FLAG_COMP_WRITE |
					       GHCI_DISP_FLAG_COMP_IRQ,
					       dc,
					       d->dc[dc].event_ring_buf.dma_pa,
					       GHCI_KMD_DISP_EVENT_CAP,
					       mask,
					       d->dc[dc].event_comp_buf.dma_pa);
		ghci_ring_commit(a);
		ghci_lock_release(&a->ring.lock);

		st = ghci_disp_wait_comp(a, comp_ptr, 0, 1u, &comp_word);
		if (!NT_SUCCESS(st))
			return st;

		/*
		 * W-59: Preserve mode_valid / enabled / scdc_active across
		 * event-ring re-registration (spec §13.2 l.3527: scanout
		 * persists across CTRL.RESET).
		 */
		d->dc[dc].setup_next_seq = comp_word & GHCI_DISP_COMP_VAL_MASK;
		d->dc[dc].last_event_seq = (d->dc[dc].setup_next_seq > 0) ?
					   (d->dc[dc].setup_next_seq - 1u) : 0;
	}

	return STATUS_SUCCESS;
}

/* Queries display controller state after reset before re-enabling events (W-15, §13.2). */
static NTSTATUS
ghci_disp_query_state_locked(
	GHCI_ADAPTER *a,
	GHCI_DISP_STATE *d,
	uint32_t display_id,
	GhciDisplayState *out_state)
{
	volatile uint64_t *comp_ptr = (volatile uint64_t *)d->dc[display_id].comp_buf.cpu_va;
	uint64_t comp_val = ghci_disp_next_comp_val_locked(d);
	uint32_t *pkt;
	GhciPktWriter w;
	NTSTATUS st;

	memset(d->state_buf.cpu_va, 0, sizeof(GhciDisplayState));
	*comp_ptr = 0;
	ghci_mem_barrier();

	for (;;) {
		st = ghci_ring_lock_with_space(a, (sizeof(GhciCmdDispQueryState) / 4u) * 2u);
		if (!NT_SUCCESS(st))
			return st;
		pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdDispQueryState) / 4u);
		if (pkt != NULL)
			break;
		ghci_lock_release(&a->ring.lock);
	}
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispQueryState) / 4u);
	ghci_pkt_emit_disp_query_state(&w,
				       GHCI_DISP_FLAG_COMP_WRITE |
				       GHCI_DISP_FLAG_COMP_IRQ,
				       display_id,
				       d->state_buf.dma_pa,
				       d->dc[display_id].comp_buf.dma_pa,
				       comp_val);
	ghci_ring_commit(a);
	ghci_lock_release(&a->ring.lock);

	st = ghci_disp_wait_comp(a, comp_ptr, comp_val, 0, NULL);
	if (!NT_SUCCESS(st))
		return st;

	if (out_state != NULL)
		memcpy(out_state, d->state_buf.cpu_va, sizeof(*out_state));
	return STATUS_SUCCESS;
}

/* Emits an HDMI 2.0 SCDC TMDS_Config write (slave 0x54, offset 0x20) over I2C (W-13). */
static NTSTATUS
ghci_disp_write_scdc_locked(
	GHCI_ADAPTER *a,
	GHCI_DISP_STATE *d,
	uint32_t display_id,
	uint8_t tmds_config_val)
{
	volatile uint64_t *comp_ptr = (volatile uint64_t *)d->dc[display_id].comp_buf.cpu_va;
	uint64_t comp_val = ghci_disp_next_comp_val_locked(d);
	GhciDisplayI2cBufHeader *hdr = (GhciDisplayI2cBufHeader *)d->i2c_buf.cpu_va;
	uint8_t *payload = (uint8_t *)d->i2c_buf.cpu_va + sizeof(*hdr);
	uint32_t *pkt;
	GhciPktWriter w;
	NTSTATUS st;

	memset(d->i2c_buf.cpu_va, 0, sizeof(*hdr) + 4u);
	payload[0] = tmds_config_val;
	*comp_ptr = 0;
	ghci_mem_barrier();

	for (;;) {
		st = ghci_ring_lock_with_space(a, (sizeof(GhciCmdDispI2cXfer) / 4u) * 2u);
		if (!NT_SUCCESS(st))
			return st;
		pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdDispI2cXfer) / 4u);
		if (pkt != NULL)
			break;
		ghci_lock_release(&a->ring.lock);
	}
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispI2cXfer) / 4u);
	ghci_pkt_emit_disp_i2c_xfer(&w,
				    GHCI_DISP_I2C_FLAG_WRITE |
				    GHCI_DISP_I2C_FLAG_HAS_OFFSET |
				    GHCI_DISP_FLAG_COMP_WRITE |
				    GHCI_DISP_FLAG_COMP_IRQ,
				    display_id,
				    0x54u, /* HDMI 2.0 SCDC slave address */
				    0x20u, /* TMDS_Config register offset */
				    0x00u,
				    1u,
				    d->i2c_buf.dma_pa,
				    d->dc[display_id].comp_buf.dma_pa,
				    comp_val);
	ghci_ring_commit(a);
	ghci_lock_release(&a->ring.lock);

	st = ghci_disp_wait_comp(a, comp_ptr, comp_val, 0, NULL);
	if (!NT_SUCCESS(st))
		return st;

	if (hdr->status != GHCI_DISP_I2C_STATUS_OK)
		return STATUS_UNSUCCESSFUL;
	return STATUS_SUCCESS;
}

/*
 * Initializes the display subsystem, allocates DSQ DMA buffers, and
 * registers the hardware display event rings.
 *
 * W-45: On failure AFTER submitting any DSQ command, does NOT free DMA buffers
 * while the device is still running; ghci_hw_init() invokes ghci_hw_fini()
 * which issues CTRL.RESET first (canceling queued DSQ commands) before calling
 * ghci_disp_fini().
 */
NTSTATUS
ghci_disp_init(
	GHCI_ADAPTER *a)
{
	GHCI_DISP_STATE *d;
	uint32_t pclk_info;
	uint32_t lim_h;
	uint32_t lim_v;
	uint32_t blank_h;
	uint32_t blank_v;
	uint32_t dc;
	int rc;
	NTSTATUS st;

	if (a == NULL || !a->cap_disp)
		return STATUS_SUCCESS;

	d = (GHCI_DISP_STATE *)ghci_kalloc(sizeof(*d));
	if (d == NULL)
		return STATUS_NO_MEMORY;

	ghci_mutex_init(&d->cmd_mutex);

	pclk_info = a->caps_dwords[GHCI_CAP_WORD_DISP_PCLK_INFO];
	lim_h = a->caps_dwords[GHCI_CAP_WORD_DISP_LIMITS_H];
	lim_v = a->caps_dwords[GHCI_CAP_WORD_DISP_LIMITS_V];
	blank_h = a->caps_dwords[GHCI_CAP_WORD_DISP_MIN_H_BLANK];
	blank_v = a->caps_dwords[GHCI_CAP_WORD_DISP_MIN_V_BLANK];

	d->present = 1;
	d->display_count = (uint8_t)GHCI_DISP_INFO_DISPLAY_COUNT(pclk_info);
	if (d->display_count == 0)
		d->display_count = 1;
	if (d->display_count > GHCI_DISP_MAX_DISPLAYS)
		d->display_count = GHCI_DISP_MAX_DISPLAYS;

	d->has_cursor = ((pclk_info & GHCI_DISP_INFO_HAS_CURSOR) != 0) ? 1u : 0u;
	d->has_sense = ((pclk_info & GHCI_DISP_INFO_HAS_SENSE) != 0) ? 1u : 0u;
	d->has_i2c = ((pclk_info & GHCI_DISP_INFO_HAS_I2C) != 0) ? 1u : 0u;
	d->arbitrary_pclk = ((pclk_info & GHCI_DISP_INFO_ARBITRARY_PCLK) != 0) ? 1u : 0u;
	d->tmds_scramble = ((pclk_info & GHCI_DISP_INFO_TMDS_SCRAMBLE) != 0) ? 1u : 0u;

	d->pclk_min_khz = a->caps_dwords[GHCI_CAP_WORD_DISP_PCLK_MIN_KHZ];
	d->pclk_max_khz = a->caps_dwords[GHCI_CAP_WORD_DISP_PCLK_MAX_KHZ];
	d->max_hactive = (uint16_t)GHCI_DISP_LIMIT_ACTIVE(lim_h);
	d->max_htotal = (uint16_t)GHCI_DISP_LIMIT_TOTAL(lim_h);
	d->max_vactive = (uint16_t)GHCI_DISP_LIMIT_ACTIVE(lim_v);
	d->max_vtotal = (uint16_t)GHCI_DISP_LIMIT_TOTAL(lim_v);
	d->min_hfp = (uint8_t)GHCI_DISP_BLANK_FP(blank_h);
	d->min_hsync = (uint8_t)GHCI_DISP_BLANK_SYNC(blank_h);
	d->min_hbp = (uint8_t)GHCI_DISP_BLANK_BP(blank_h);
	d->min_vfp = (uint8_t)GHCI_DISP_BLANK_FP(blank_v);
	d->min_vsync = (uint8_t)GHCI_DISP_BLANK_SYNC(blank_v);
	d->min_vbp = (uint8_t)GHCI_DISP_BLANK_BP(blank_v);
	d->next_comp_val = 1;
	d->next_flip_cookie = 1;

	a->disp = d;

	/* Allocates per-DC display event rings, flip records, and completion buffers (W-30). */
	for (dc = 0; dc < d->display_count; dc++) {
		rc = a->alloc_dma_fn(a,
				     GHCI_KMD_DISP_EVENT_CAP * sizeof(GhciDisplayEventRecord),
				     64u,
				     a->effective_host_limit,
				     &d->dc[dc].event_ring_buf);
		if (rc != 0)
			return STATUS_NO_MEMORY;

		rc = a->alloc_dma_fn(a, 64u, 8u, a->effective_host_limit, &d->dc[dc].event_comp_buf);
		if (rc != 0)
			return STATUS_NO_MEMORY;

		rc = a->alloc_dma_fn(a, 64u, 8u, a->effective_host_limit, &d->dc[dc].flip_record_buf);
		if (rc != 0)
			return STATUS_NO_MEMORY;

		rc = a->alloc_dma_fn(a, 64u, 8u, a->effective_host_limit, &d->dc[dc].comp_buf);
		if (rc != 0)
			return STATUS_NO_MEMORY;
	}
	d->event_ring_buf = d->dc[0].event_ring_buf;
	d->event_comp_buf = d->dc[0].event_comp_buf;
	d->flip_record_buf = d->dc[0].flip_record_buf;
	d->comp_buf = d->dc[0].comp_buf;

	rc = a->alloc_dma_fn(a, 64u, 64u, a->effective_host_limit, &d->mode_desc_buf);
	if (rc != 0)
		return STATUS_NO_MEMORY;

	rc = a->alloc_dma_fn(a, 4096u, 64u, a->effective_host_limit, &d->modes_list_buf);
	if (rc != 0)
		return STATUS_NO_MEMORY;

	rc = a->alloc_dma_fn(a, sizeof(GhciDisplayState), 64u, a->effective_host_limit, &d->state_buf);
	if (rc != 0)
		return STATUS_NO_MEMORY;

	rc = a->alloc_dma_fn(a, 512u, 4u, a->effective_host_limit, &d->i2c_buf);
	if (rc != 0)
		return STATUS_NO_MEMORY;

	rc = a->alloc_dma_fn(a,
			     GHCI_DISP_CURSOR_SIZE * GHCI_DISP_CURSOR_SIZE * 4u,
			     64u,
			     a->effective_host_limit,
			     &d->cursor_buf);
	if (rc != 0)
		return STATUS_NO_MEMORY;

	ghci_mutex_acquire(&d->cmd_mutex);
	st = ghci_disp_register_event_rings_locked(a, d);
	ghci_mutex_release(&d->cmd_mutex);
	if (!NT_SUCCESS(st))
		return st;

	/* W-30: Cache fixed mode list per DC when ARBITRARY_PCLK == 0. */
	if (!d->arbitrary_pclk) {
		for (dc = 0; dc < d->display_count; dc++) {
			uint32_t cnt = 0;
			if (NT_SUCCESS(ghci_disp_query_modes(a, dc, d->dc[dc].fixed_modes,
							     GHCI_DISP_MAX_MODES, &cnt)))
				d->dc[dc].fixed_mode_count = cnt;
		}
		memcpy(d->fixed_modes, d->dc[0].fixed_modes, sizeof(d->fixed_modes));
		d->fixed_mode_count = d->dc[0].fixed_mode_count;
	}

	return STATUS_SUCCESS;
}

/*
 * Re-queries display state and re-registers display event rings after
 * CTRL.RESET in ghci_hw_reset_and_reinit (W-15, W-45, §13.2).
 */
NTSTATUS
ghci_disp_reinit_after_reset(
	GHCI_ADAPTER *a)
{
	GHCI_DISP_STATE *d;
	uint32_t dc;
	NTSTATUS st;

	if (a == NULL || a->disp == NULL)
		return STATUS_SUCCESS;

	d = a->disp;
	ghci_mutex_acquire(&d->cmd_mutex);
	for (dc = 0; dc < d->display_count; dc++) {
		GhciDisplayState dst;

		d->dc[dc].last_event_seq = 0u;
		d->dc[dc].setup_next_seq = 0u;
		memset(&dst, 0, sizeof(dst));
		st = ghci_disp_query_state_locked(a, d, dc, &dst);
		if (!NT_SUCCESS(st)) {
			ghci_mutex_release(&d->cmd_mutex);
			return st;
		}
		if ((dst.event_status & 2u) != 0)
			d->dc[dc].event_write_errors++;

		/* W-59 / N-3: Synchronize surviving scanout/mode/stride/format from HW (§13.2 l.3527). */
		d->dc[dc].enabled = ((dst.state_flags & 1u) != 0) ? 1u : 0u;
		if (dst.active_mode.hactive != 0 && dst.active_mode.vactive != 0) {
			d->dc[dc].active_mode = dst.active_mode;
			if (dst.active_fb_base != 0)
				d->dc[dc].active_fb_pa = dst.active_fb_base;
			if (dst.active_fb_stride_bytes != 0)
				d->dc[dc].active_stride = dst.active_fb_stride_bytes;
			if (dst.scanout_format != 0)
				d->dc[dc].active_format = dst.scanout_format;
			d->dc[dc].mode_valid = 1u;
		}
	}
	d->last_event_seq = 0u;
	st = ghci_disp_register_event_rings_locked(a, d);
	ghci_mutex_release(&d->cmd_mutex);
	return st;
}

/*
 * Disables cursor planes and display scanout on all DCs and waits for
 * completion BEFORE CTRL.RESET / DMA free (W-14, W-33, §13.2).
 * Sets d->disable_succeeded = 1 ONLY if every DC disabled cleanly; otherwise
 * ghci_disp_fini() retains cursor/flip DMA buffers rather than causing UAF.
 */
NTSTATUS
ghci_disp_disable_all(
	GHCI_ADAPTER *a)
{
	GHCI_DISP_STATE *d;
	uint32_t dc;
	NTSTATUS final_st = STATUS_SUCCESS;

	if (a == NULL || a->disp == NULL)
		return STATUS_SUCCESS;

	d = a->disp;
	d->disable_succeeded = 0u;
	if (!a->hw_running || a->device_faulted || a->reset_required)
		return STATUS_DEVICE_HUNG;

	ghci_mutex_acquire(&d->cmd_mutex);
	for (dc = 0; dc < d->display_count; dc++) {
		volatile uint64_t *comp_ptr = (volatile uint64_t *)d->dc[dc].comp_buf.cpu_va;
		uint64_t comp_val;
		uint32_t *pkt = NULL;
		GhciPktWriter w;
		NTSTATUS st;

		if (d->has_cursor &&
		    NT_SUCCESS(ghci_ring_lock_with_space(a, (sizeof(GhciCmdDispSetCursor) / 4u) * 2u))) {
			pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdDispSetCursor) / 4u);
			if (pkt != NULL) {
				ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispSetCursor) / 4u);
				ghci_pkt_emit_disp_set_cursor(&w, dc, 0, 0, 0u);
				ghci_ring_commit(a);
			}
			ghci_lock_release(&a->ring.lock);
		}

		comp_val = ghci_disp_next_comp_val_locked(d);
		*comp_ptr = 0;
		ghci_mem_barrier();

		pkt = NULL;
		st = ghci_ring_lock_with_space(a, (sizeof(GhciCmdDispSet) / 4u) * 2u);
		if (NT_SUCCESS(st)) {
			pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdDispSet) / 4u);
			if (pkt != NULL) {
				ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispSet) / 4u);
				ghci_pkt_emit_disp_set(&w,
						       GHCI_DISP_FLAG_COMP_WRITE |
						       GHCI_DISP_FLAG_COMP_IRQ,
						       dc,
						       d->dc[dc].comp_buf.dma_pa,
						       comp_val);
				ghci_ring_commit(a);
			}
			ghci_lock_release(&a->ring.lock);
			if (pkt != NULL)
				st = ghci_disp_wait_comp(a, comp_ptr, comp_val, 0, NULL);
			else
				st = STATUS_INSUFFICIENT_RESOURCES;
		}
		if (!NT_SUCCESS(st))
			final_st = st;
		else
			d->dc[dc].enabled = 0u;
	}
	if (NT_SUCCESS(final_st))
		d->disable_succeeded = 1u;
	ghci_mutex_release(&d->cmd_mutex);
	return final_st;
}

/*
 * Frees all DSQ DMA buffers and releases the display state structure.
 * Called ONLY from ghci_hw_fini() after CTRL.RESET has completed.
 */
void
ghci_disp_fini(
	GHCI_ADAPTER *a)
{
	GHCI_DISP_STATE *d;
	uint32_t dc;

	if (a == NULL || a->disp == NULL)
		return;

	d = a->disp;

	if (a->free_dma_fn != NULL) {
		for (dc = 0; dc < GHCI_DISP_MAX_DISPLAYS; dc++) {
			a->free_dma_fn(a, &d->dc[dc].event_ring_buf);
			a->free_dma_fn(a, &d->dc[dc].event_comp_buf);
			/* W-14: Scanout/cursor/accepted flips survive CTRL.RESET (§13.2 l.3527);
			 * only free flip_record_buf and cursor_buf if disable_all succeeded. */
			if (d->disable_succeeded)
				a->free_dma_fn(a, &d->dc[dc].flip_record_buf);
			a->free_dma_fn(a, &d->dc[dc].comp_buf);
		}
		memset(&d->event_ring_buf, 0, sizeof(d->event_ring_buf));
		memset(&d->event_comp_buf, 0, sizeof(d->event_comp_buf));
		memset(&d->flip_record_buf, 0, sizeof(d->flip_record_buf));
		memset(&d->comp_buf, 0, sizeof(d->comp_buf));
		a->free_dma_fn(a, &d->mode_desc_buf);
		a->free_dma_fn(a, &d->modes_list_buf);
		a->free_dma_fn(a, &d->state_buf);
		a->free_dma_fn(a, &d->i2c_buf);
		if (d->disable_succeeded)
			a->free_dma_fn(a, &d->cursor_buf);
	}

	ghci_kfree(d);
	a->disp = NULL;
}

/*
 * Verifies all 8 bytes of the EDID 1.x header (00 FF FF FF FF FF FF 00) and
 * the 128-byte modulo-256 checksum (W-30).
 */
uint8_t
ghci_disp_verify_edid_checksum(
	const uint8_t *edid128)
{
	static const uint8_t hdr[8] = {
		0x00u, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0x00u
	};
	uint32_t i;
	uint8_t sum = 0;

	if (edid128 == NULL)
		return 0;

	if (memcmp(edid128, hdr, sizeof(hdr)) != 0)
		return 0;

	for (i = 0; i < 128u; i++)
		sum = (uint8_t)(sum + edid128[i]);

	return (sum == 0) ? 1u : 0u;
}

/*
 * Reads the 128-byte base EDID block for display_id over DSQ I2C (W-45, W-47, W-48).
 */
NTSTATUS
ghci_disp_read_edid(
	GHCI_ADAPTER *a,
	uint32_t display_id,
	uint8_t *out_edid128)
{
	GHCI_DISP_STATE *d;
	uint32_t *pkt;
	GhciPktWriter w;
	GhciDisplayI2cBufHeader *hdr;
	uint8_t valid;
	NTSTATUS st;

	if (a == NULL || a->disp == NULL || out_edid128 == NULL)
		return STATUS_INVALID_PARAMETER;

	d = a->disp;
	if (display_id >= d->display_count)
		return STATUS_INVALID_PARAMETER;
	if (!d->has_i2c)
		return STATUS_NOT_SUPPORTED;

	ghci_mutex_acquire(&d->cmd_mutex);
	if (a->device_faulted || a->reset_required) {
		ghci_mutex_release(&d->cmd_mutex);
		return STATUS_DEVICE_HUNG;
	}

	{
		volatile uint64_t *comp_ptr = (volatile uint64_t *)d->dc[display_id].comp_buf.cpu_va;
		uint64_t comp_val = ghci_disp_next_comp_val_locked(d);

		memset(d->i2c_buf.cpu_va, 0, d->i2c_buf.size_bytes);
		*comp_ptr = 0;
		ghci_mem_barrier();

		for (;;) {
			st = ghci_ring_lock_with_space(a, (sizeof(GhciCmdDispI2cXfer) / 4u) * 2u);
			if (!NT_SUCCESS(st)) {
				ghci_mutex_release(&d->cmd_mutex);
				return st;
			}
			pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdDispI2cXfer) / 4u);
			if (pkt != NULL)
				break;
			ghci_lock_release(&a->ring.lock);
		}

		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispI2cXfer) / 4u);
		ghci_pkt_emit_disp_i2c_xfer(&w,
					    GHCI_DISP_I2C_FLAG_HAS_OFFSET |
					    GHCI_DISP_FLAG_COMP_WRITE |
					    GHCI_DISP_FLAG_COMP_IRQ,
					    display_id,
					    0x50u,
					    0x00u,
					    0x00u,
					    128u,
					    d->i2c_buf.dma_pa,
					    d->dc[display_id].comp_buf.dma_pa,
					    comp_val);
		ghci_ring_commit(a);
		ghci_lock_release(&a->ring.lock);

		st = ghci_disp_wait_comp(a, comp_ptr, comp_val, 0, NULL);
		if (!NT_SUCCESS(st)) {
			ghci_mutex_release(&d->cmd_mutex);
			return st;
		}
	}

	hdr = (GhciDisplayI2cBufHeader *)d->i2c_buf.cpu_va;
	if (hdr->status != GHCI_DISP_I2C_STATUS_OK || hdr->bytes_done < 128u) {
		ghci_mutex_release(&d->cmd_mutex);
		return STATUS_UNSUCCESSFUL;
	}

	memcpy(out_edid128, (const uint8_t *)d->i2c_buf.cpu_va + sizeof(*hdr), 128u);
	ghci_mutex_release(&d->cmd_mutex);

	valid = ghci_disp_verify_edid_checksum(out_edid128);
	if (valid == 0)
		return STATUS_DEVICE_CONFIGURATION_ERROR;

	return STATUS_SUCCESS;
}

/*
 * Queries supported display modes for display_id via CMD_DISP_QUERY_MODES (W-45, W-47, W-48).
 */
NTSTATUS
ghci_disp_query_modes(
	GHCI_ADAPTER *a,
	uint32_t display_id,
	GhciDisplayModeDesc *out_modes,
	uint32_t max_modes,
	uint32_t *out_count)
{
	GHCI_DISP_STATE *d;
	uint32_t *pkt;
	GhciPktWriter w;
	GhciCmdDispQueryModes *q;
	GhciDisplayModesHeader *hdr;
	uint32_t count;
	NTSTATUS st;

	if (out_count != NULL)
		*out_count = 0;

	if (a == NULL || a->disp == NULL || out_modes == NULL || max_modes == 0)
		return STATUS_INVALID_PARAMETER;

	d = a->disp;
	if (display_id >= d->display_count)
		return STATUS_INVALID_PARAMETER;

	ghci_mutex_acquire(&d->cmd_mutex);
	if (a->device_faulted || a->reset_required) {
		ghci_mutex_release(&d->cmd_mutex);
		return STATUS_DEVICE_HUNG;
	}

	{
		volatile uint64_t *comp_ptr = (volatile uint64_t *)d->dc[display_id].comp_buf.cpu_va;
		uint64_t comp_val = ghci_disp_next_comp_val_locked(d);
		/* W-60: Clamp max_modes to modes_list_buf capacity (63 entries in 4 KiB). */
		uint32_t buf_max = (d->modes_list_buf.size_bytes > sizeof(GhciDisplayModesHeader)) ?
				   (uint32_t)((d->modes_list_buf.size_bytes - sizeof(GhciDisplayModesHeader)) /
					      sizeof(GhciDisplayModeDesc)) : 0u;
		uint32_t req_max = (max_modes > buf_max) ? buf_max : max_modes;

		if (req_max == 0u) {
			ghci_mutex_release(&d->cmd_mutex);
			return STATUS_INSUFFICIENT_RESOURCES;
		}

		memset(d->modes_list_buf.cpu_va, 0, d->modes_list_buf.size_bytes);
		*comp_ptr = 0;
		ghci_mem_barrier();

		for (;;) {
			st = ghci_ring_lock_with_space(a, (sizeof(GhciCmdDispQueryModes) / 4u) * 2u);
			if (!NT_SUCCESS(st)) {
				ghci_mutex_release(&d->cmd_mutex);
				return st;
			}
			pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdDispQueryModes) / 4u);
			if (pkt != NULL)
				break;
			ghci_lock_release(&a->ring.lock);
		}

		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispQueryModes) / 4u);
		q = (GhciCmdDispQueryModes *)ghci_pkt_alloc(&w, sizeof(*q) / 4u);
		q->header = GHCI_MAKE_HEADER(GHCI_CMD_DISP_QUERY_MODES,
					     sizeof(*q) / 4u,
					     GHCI_DISP_FLAG_COMP_WRITE |
					     GHCI_DISP_FLAG_COMP_IRQ);
		q->display_id = display_id;
		q->dst_pa_lo = (uint32_t)(d->modes_list_buf.dma_pa & 0xFFFFFFFFu);
		q->dst_pa_hi = (uint32_t)(d->modes_list_buf.dma_pa >> 32);
		q->max_modes = req_max;
		q->comp_pa_lo = (uint32_t)(d->dc[display_id].comp_buf.dma_pa & 0xFFFFFFFFu);
		q->comp_pa_hi = (uint32_t)(d->dc[display_id].comp_buf.dma_pa >> 32);
		q->comp_val_lo = (uint32_t)(comp_val & 0xFFFFFFFFu);
		q->comp_val_hi = (uint32_t)(comp_val >> 32);
		ghci_ring_commit(a);
		ghci_lock_release(&a->ring.lock);

		st = ghci_disp_wait_comp(a, comp_ptr, comp_val, 0, NULL);
		if (!NT_SUCCESS(st)) {
			ghci_mutex_release(&d->cmd_mutex);
			return st;
		}

		hdr = (GhciDisplayModesHeader *)d->modes_list_buf.cpu_va;
		count = hdr->returned_modes;
		if (count > req_max)
			count = req_max;
	}

	if (count > 0) {
		memcpy(out_modes,
		       (const uint8_t *)d->modes_list_buf.cpu_va + sizeof(*hdr),
		       count * sizeof(GhciDisplayModeDesc));
	}
	ghci_mutex_release(&d->cmd_mutex);

	if (out_count != NULL)
		*out_count = count;

	return STATUS_SUCCESS;
}

/*
 * Validates that a scanout stride covers width and is 64-byte aligned.
 */
NTSTATUS
ghci_disp_validate_stride(
	uint32_t width,
	uint32_t bpp,
	uint32_t stride_bytes)
{
	uint64_t min_bytes;

	if (width == 0 || bpp == 0 || (bpp % 8u) != 0)
		return STATUS_INVALID_PARAMETER;
	min_bytes = (uint64_t)width * (uint64_t)(bpp / 8u);
	if ((uint64_t)stride_bytes < min_bytes)
		return STATUS_INVALID_PARAMETER;
	if ((stride_bytes & 63u) != 0)
		return STATUS_INVALID_PARAMETER;

	return STATUS_SUCCESS;
}

/*
 * Validates a free HDMI / display timing descriptor against DSQ limits for display_id (§13.2, W-30).
 */
NTSTATUS
ghci_disp_validate_mode_dc(
	const GHCI_ADAPTER *a,
	uint32_t display_id,
	const GhciDisplayModeDesc *mode)
{
	const GHCI_DISP_STATE *d;
	uint32_t hfp, hsync, hbp;
	uint32_t vfp, vsync, vbp;

	if (a == NULL || a->disp == NULL || mode == NULL)
		return STATUS_INVALID_PARAMETER;

	d = a->disp;

	/* Spec §13.2 l.3504 allows hsync_start == hactive and vsync_start == vactive. */
	if (mode->hactive == 0 || mode->vactive == 0 ||
	    mode->hsync_start < mode->hactive ||
	    mode->hsync_end <= mode->hsync_start ||
	    mode->htotal <= mode->hsync_end ||
	    mode->vsync_start < mode->vactive ||
	    mode->vsync_end <= mode->vsync_start ||
	    mode->vtotal <= mode->vsync_end)
		return STATUS_INVALID_PARAMETER;

	if (d->max_hactive != 0 && mode->hactive > d->max_hactive)
		return STATUS_INVALID_PARAMETER;
	if (d->max_htotal != 0 && mode->htotal > d->max_htotal)
		return STATUS_INVALID_PARAMETER;
	if (d->max_vactive != 0 && mode->vactive > d->max_vactive)
		return STATUS_INVALID_PARAMETER;
	if (d->max_vtotal != 0 && mode->vtotal > d->max_vtotal)
		return STATUS_INVALID_PARAMETER;

	hfp = (uint32_t)(mode->hsync_start - mode->hactive);
	hsync = (uint32_t)(mode->hsync_end - mode->hsync_start);
	hbp = (uint32_t)(mode->htotal - mode->hsync_end);
	vfp = (uint32_t)(mode->vsync_start - mode->vactive);
	vsync = (uint32_t)(mode->vsync_end - mode->vsync_start);
	vbp = (uint32_t)(mode->vtotal - mode->vsync_end);

	if (hfp < d->min_hfp || hsync < d->min_hsync || hbp < d->min_hbp ||
	    vfp < d->min_vfp || vsync < d->min_vsync || vbp < d->min_vbp)
		return STATUS_INVALID_PARAMETER;

	if (d->pclk_min_khz != 0 && mode->pixel_clock_khz < d->pclk_min_khz)
		return STATUS_INVALID_PARAMETER;
	if (d->pclk_max_khz != 0 && mode->pixel_clock_khz > d->pclk_max_khz)
		return STATUS_INVALID_PARAMETER;

	/* HDMI 2.0 (> 340 MHz) requires hardware TMDS scrambling (§13.2). */
	if (mode->pixel_clock_khz > 340000u && !d->tmds_scramble)
		return STATUS_NOT_SUPPORTED;

	/* W-30: When ARBITRARY_PCLK == 0 and fixed modes exist for display_id,
	 * require exact match on ALL timing fields and flags (§13.2 l.3519). */
	if (!d->arbitrary_pclk) {
		const GhciDisplayModeDesc *fmodes = d->fixed_modes;
		uint32_t fcnt = d->fixed_mode_count;

		if (display_id < d->display_count &&
		    d->dc[display_id].fixed_mode_count > 0u) {
			fmodes = d->dc[display_id].fixed_modes;
			fcnt = d->dc[display_id].fixed_mode_count;
		}
		if (fcnt > 0u) {
			uint32_t i;
			uint8_t matched = 0u;

			for (i = 0; i < fcnt; i++) {
				const GhciDisplayModeDesc *fm = &fmodes[i];
				if (fm->pixel_clock_khz == mode->pixel_clock_khz &&
				    fm->hactive == mode->hactive &&
				    fm->hsync_start == mode->hsync_start &&
				    fm->hsync_end == mode->hsync_end &&
				    fm->htotal == mode->htotal &&
				    fm->vactive == mode->vactive &&
				    fm->vsync_start == mode->vsync_start &&
				    fm->vsync_end == mode->vsync_end &&
				    fm->vtotal == mode->vtotal &&
				    fm->flags == mode->flags) {
					matched = 1u;
					break;
				}
			}
			if (!matched)
				return STATUS_NOT_SUPPORTED;
		}
	}

	return STATUS_SUCCESS;
}

NTSTATUS
ghci_disp_validate_mode(
	const GHCI_ADAPTER *a,
	const GhciDisplayModeDesc *mode)
{
	return ghci_disp_validate_mode_dc(a, 0u, mode);
}

/* Helper: programs mode + SCDC (if >340 MHz) + flip + enable while disabled (W-13, W-30, W-46). */
static NTSTATUS
ghci_disp_program_and_enable_locked(
	GHCI_ADAPTER *a,
	GHCI_DISP_STATE *d,
	uint32_t display_id,
	const GhciDisplayModeDesc *mode,
	uint64_t fb_pa,
	uint32_t stride_bytes,
	uint32_t format)
{
	GhciDisplayModeDesc *md_buf = (GhciDisplayModeDesc *)d->mode_desc_buf.cpu_va;
	volatile uint64_t *comp_ptr = (volatile uint64_t *)d->dc[display_id].comp_buf.cpu_va;
	volatile GhciFlipRecord *flip_rec = (volatile GhciFlipRecord *)d->dc[display_id].flip_record_buf.cpu_va;
	uint64_t comp_val;
	uint32_t flip_cookie;
	uint32_t *pkt;
	GhciPktWriter w;
	uint32_t need_dw;
	NTSTATUS st;

	/* Apply mode timing while disabled (§13.2 l.3493), clearing reserved fields (W-30). */
	memset(md_buf, 0, sizeof(*md_buf));
	*md_buf = *mode;
	md_buf->struct_bytes = sizeof(*md_buf);
	md_buf->flags &= 0x3u;
	md_buf->actual_pclk_khz = 0u;
	md_buf->status = 0u;
	memset(md_buf->reserved, 0, sizeof(md_buf->reserved));

	comp_val = ghci_disp_next_comp_val_locked(d);
	*comp_ptr = 0;
	ghci_mem_barrier();

	for (;;) {
		st = ghci_ring_lock_with_space(a, (sizeof(GhciCmdDispSetMode) / 4u) * 2u);
		if (!NT_SUCCESS(st))
			return st;
		pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdDispSetMode) / 4u);
		if (pkt != NULL)
			break;
		ghci_lock_release(&a->ring.lock);
	}
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispSetMode) / 4u);
	ghci_pkt_emit_disp_set_mode(&w,
				    GHCI_DISP_FLAG_COMP_WRITE |
				    GHCI_DISP_FLAG_COMP_IRQ,
				    display_id,
				    d->mode_desc_buf.dma_pa,
				    d->dc[display_id].comp_buf.dma_pa,
				    comp_val);
	ghci_ring_commit(a);
	ghci_lock_release(&a->ring.lock);

	st = ghci_disp_wait_comp(a, comp_ptr, comp_val, 0, NULL);
	if (!NT_SUCCESS(st))
		return st;
	if (md_buf->status != GHCI_DISP_MODE_STATUS_OK)
		return STATUS_NOT_SUPPORTED;

	/* W-13: Configure HDMI 2.0 SCDC scrambling over I2C before ENABLE=1 (§13.2). */
	if (d->has_i2c) {
		if (mode->pixel_clock_khz > 340000u) {
			st = ghci_disp_write_scdc_locked(a, d, display_id, 0x03u);
			if (!NT_SUCCESS(st))
				return st;
			d->dc[display_id].scdc_active = 1u;
		} else if (d->dc[display_id].scdc_active) {
			(void)ghci_disp_write_scdc_locked(a, d, display_id, 0x00u);
			d->dc[display_id].scdc_active = 0u;
		}
	}

	/* Optional pre-flip L2 flush + immediate flip + enable display. */
	comp_val = ghci_disp_next_comp_val_locked(d);
	flip_cookie = (d->next_flip_cookie++) & 0x7FFFFFFFu;
	if (flip_cookie == 0)
		flip_cookie = (d->next_flip_cookie++) & 0x7FFFFFFFu;

	memset((void *)d->dc[display_id].flip_record_buf.cpu_va, 0, sizeof(GhciFlipRecord));
	*comp_ptr = 0;
	ghci_mem_barrier();

	need_dw = ((a->l2_kb > 0u ? sizeof(GhciCmdBarrier) : 0u) +
		   sizeof(GhciCmdFlip) +
		   sizeof(GhciCmdDispSet)) / 4u;
	for (;;) {
		uint32_t saved_wptr;
		uint32_t saved_nop;

		st = ghci_ring_lock_with_space(a, need_dw * 2u);
		if (!NT_SUCCESS(st))
			return st;

		saved_wptr = a->ring.wptr;
		saved_nop = a->ring.nop_pad_count;

		if (a->l2_kb > 0u) {
			pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdBarrier) / 4u);
			if (pkt == NULL) {
				a->ring.wptr = saved_wptr;
				a->ring.nop_pad_count = saved_nop;
				ghci_lock_release(&a->ring.lock);
				continue;
			}
			ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdBarrier) / 4u);
			ghci_pkt_emit_barrier(&w, GHCI_STAGE_ROP | GHCI_STAGE_BLT | GHCI_STAGE_CS,
					      GHCI_STAGE_ROP,
					      GHCI_BARRIER_FLAG_WAIT_IDLE | GHCI_BARRIER_FLAG_FLUSH_L2);
		}

		pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdFlip) / 4u);
		if (pkt == NULL) {
			a->ring.wptr = saved_wptr;
			a->ring.nop_pad_count = saved_nop;
			ghci_lock_release(&a->ring.lock);
			continue;
		}
		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFlip) / 4u);
		ghci_pkt_emit_flip(&w,
				   display_id,
				   fb_pa,
				   stride_bytes,
				   format,
				   GHCI_FLIP_FLAG_IMMEDIATE |
				   GHCI_FLIP_FLAG_WAIT_GPU_IDLE |
				   GHCI_FLIP_FLAG_RECORD_ENABLE,
				   flip_cookie,
				   d->dc[display_id].flip_record_buf.dma_pa);

		pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdDispSet) / 4u);
		if (pkt == NULL) {
			a->ring.wptr = saved_wptr;
			a->ring.nop_pad_count = saved_nop;
			ghci_lock_release(&a->ring.lock);
			continue;
		}
		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispSet) / 4u);
		ghci_pkt_emit_disp_set(&w,
				       GHCI_DISP_SET_FLAG_ENABLE |
				       GHCI_DISP_FLAG_COMP_WRITE |
				       GHCI_DISP_FLAG_COMP_IRQ,
				       display_id,
				       d->dc[display_id].comp_buf.dma_pa,
				       comp_val);
		ghci_ring_commit(a);
		ghci_lock_release(&a->ring.lock);
		break;
	}

	st = ghci_disp_wait_comp(a, comp_ptr, comp_val, 0, NULL);
	if (!NT_SUCCESS(st))
		return st;

	/* W-46: verify GhciFlipRecord was not cancelled (bit 31, e.g., protected scanout). */
	ghci_mem_barrier();
	if ((flip_rec->value & (1u << 31)) != 0 ||
	    (flip_rec->value & 0x7FFFFFFFu) != flip_cookie)
		return STATUS_ACCESS_VIOLATION;

	return STATUS_SUCCESS;
}

/*
 * Commits a display mode, programs the primary scanout surface, and enables
 * the display output (W-12, W-13, W-45, W-46, W-47, W-48).
 */
NTSTATUS
ghci_disp_commit_mode(
	GHCI_ADAPTER *a,
	uint32_t display_id,
	const GhciDisplayModeDesc *mode,
	uint64_t fb_pa,
	uint32_t stride_bytes,
	uint32_t format)
{
	GHCI_DISP_STATE *d;
	GHCI_DISP_DC_STATE *dc_st;
	uint32_t *pkt;
	GhciPktWriter w;
	NTSTATUS st;

	if (a == NULL || a->disp == NULL || mode == NULL)
		return STATUS_INVALID_PARAMETER;

	d = a->disp;
	if (display_id >= d->display_count)
		return STATUS_INVALID_PARAMETER;

	if ((stride_bytes & 63u) != 0 || (fb_pa & 63u) != 0)
		return STATUS_INVALID_PARAMETER;

	st = ghci_disp_validate_mode_dc(a, display_id, mode);
	if (!NT_SUCCESS(st))
		return st;

	ghci_mutex_acquire(&d->cmd_mutex);
	if (a->device_faulted || a->reset_required) {
		ghci_mutex_release(&d->cmd_mutex);
		return STATUS_DEVICE_HUNG;
	}

	dc_st = &d->dc[display_id];
	{
		GhciDisplayModeDesc *md_buf = (GhciDisplayModeDesc *)d->mode_desc_buf.cpu_va;
		volatile uint64_t *comp_ptr = (volatile uint64_t *)dc_st->comp_buf.cpu_va;
		uint64_t comp_val;

		/* Step 0 (W-46): CHECK_ONLY validation while existing scanout stays ON (§13.2 l.3510). */
		memset(md_buf, 0, sizeof(*md_buf));
		*md_buf = *mode;
		md_buf->struct_bytes = sizeof(*md_buf);
		md_buf->flags &= 0x3u;
		md_buf->actual_pclk_khz = 0u;
		md_buf->status = 0u;
		memset(md_buf->reserved, 0, sizeof(md_buf->reserved));

		comp_val = ghci_disp_next_comp_val_locked(d);
		*comp_ptr = 0;
		ghci_mem_barrier();

		for (;;) {
			st = ghci_ring_lock_with_space(a, (sizeof(GhciCmdDispSetMode) / 4u) * 2u);
			if (!NT_SUCCESS(st)) {
				ghci_mutex_release(&d->cmd_mutex);
				return st;
			}
			pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdDispSetMode) / 4u);
			if (pkt != NULL)
				break;
			ghci_lock_release(&a->ring.lock);
		}
		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispSetMode) / 4u);
		ghci_pkt_emit_disp_set_mode(&w,
					    GHCI_DISP_SET_MODE_FLAG_CHECK_ONLY |
					    GHCI_DISP_FLAG_COMP_WRITE |
					    GHCI_DISP_FLAG_COMP_IRQ,
					    display_id,
					    d->mode_desc_buf.dma_pa,
					    dc_st->comp_buf.dma_pa,
					    comp_val);
		ghci_ring_commit(a);
		ghci_lock_release(&a->ring.lock);

		st = ghci_disp_wait_comp(a, comp_ptr, comp_val, 0, NULL);
		if (!NT_SUCCESS(st)) {
			ghci_mutex_release(&d->cmd_mutex);
			return st;
		}
		if (md_buf->status != GHCI_DISP_MODE_STATUS_OK) {
			ghci_mutex_release(&d->cmd_mutex);
			return STATUS_NOT_SUPPORTED;
		}

		/* Step 1: Disable scanout before CMD_DISP_SET_MODE (§13.2 l.3493). */
		comp_val = ghci_disp_next_comp_val_locked(d);
		*comp_ptr = 0;
		ghci_mem_barrier();

		for (;;) {
			st = ghci_ring_lock_with_space(a, (sizeof(GhciCmdDispSet) / 4u) * 2u);
			if (!NT_SUCCESS(st)) {
				ghci_mutex_release(&d->cmd_mutex);
				return st;
			}
			pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdDispSet) / 4u);
			if (pkt != NULL)
				break;
			ghci_lock_release(&a->ring.lock);
		}
		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispSet) / 4u);
		ghci_pkt_emit_disp_set(&w,
				       GHCI_DISP_FLAG_COMP_WRITE |
				       GHCI_DISP_FLAG_COMP_IRQ,
				       display_id,
				       dc_st->comp_buf.dma_pa,
				       comp_val);
		ghci_ring_commit(a);
		ghci_lock_release(&a->ring.lock);

		st = ghci_disp_wait_comp(a, comp_ptr, comp_val, 0, NULL);
		if (!NT_SUCCESS(st)) {
			ghci_mutex_release(&d->cmd_mutex);
			return st;
		}

		/* Step 2 + 3: Apply mode, flip, enable, and check GhciFlipRecord (W-46). */
		st = ghci_disp_program_and_enable_locked(a, d, display_id, mode,
							 fb_pa, stride_bytes, format);
		if (!NT_SUCCESS(st)) {
			/* W-46/W-59 rollback: if device is healthy and a prior mode was active, restore it. */
			if (!a->reset_required && !a->device_faulted &&
			    dc_st->mode_valid && dc_st->enabled) {
				comp_val = ghci_disp_next_comp_val_locked(d);
				*comp_ptr = 0;
				ghci_mem_barrier();
				pkt = NULL;
				if (NT_SUCCESS(ghci_ring_lock_with_space(a, (sizeof(GhciCmdDispSet) / 4u) * 2u))) {
					pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdDispSet) / 4u);
					if (pkt != NULL) {
						ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispSet) / 4u);
						ghci_pkt_emit_disp_set(&w,
								       GHCI_DISP_FLAG_COMP_WRITE |
								       GHCI_DISP_FLAG_COMP_IRQ,
								       display_id,
								       dc_st->comp_buf.dma_pa,
								       comp_val);
						ghci_ring_commit(a);
					}
					ghci_lock_release(&a->ring.lock);
					if (pkt != NULL &&
					    NT_SUCCESS(ghci_disp_wait_comp(a, comp_ptr, comp_val, 0, NULL))) {
						(void)ghci_disp_program_and_enable_locked(
							a, d, display_id,
							&dc_st->active_mode,
							dc_st->active_fb_pa,
							dc_st->active_stride,
							dc_st->active_format);
					}
				}
			}
			ghci_mutex_release(&d->cmd_mutex);
			return st;
		}

		dc_st->active_mode = *mode;
		dc_st->active_fb_pa = fb_pa;
		dc_st->active_stride = stride_bytes;
		dc_st->active_format = format;
		dc_st->mode_valid = 1u;
		dc_st->enabled = 1u;
	}

	if (!d->takeover_done) {
		d->takeover_done = 1;
		ghci_hw_close_boot_window(a);
	}

	ghci_mutex_release(&d->cmd_mutex);
	return STATUS_SUCCESS;
}

/*
 * Queues a primary surface flip for display_id, immediate or VSync-paced (W-47).
 */
NTSTATUS
ghci_disp_flip(
	GHCI_ADAPTER *a,
	uint32_t display_id,
	uint64_t fb_pa,
	uint32_t stride_bytes,
	uint32_t format,
	uint8_t immediate)
{
	GHCI_DISP_STATE *d;
	uint32_t *pkt;
	GhciPktWriter w;
	uint32_t flags;
	uint32_t need_dw;
	NTSTATUS st;

	if (a == NULL ||
	    a->disp == NULL ||
	    (fb_pa & 63u) != 0 ||
	    (stride_bytes & 63u) != 0)
		return STATUS_INVALID_PARAMETER;

	d = a->disp;
	if (display_id >= d->display_count)
		return STATUS_INVALID_PARAMETER;

	flags = GHCI_FLIP_FLAG_VSYNC_WAIT |
		GHCI_FLIP_FLAG_WAIT_GPU_IDLE |
		GHCI_FLIP_FLAG_RECORD_ENABLE |
		GHCI_FLIP_FLAG_RECORD_IRQ;
	if (immediate != 0) {
		flags = GHCI_FLIP_FLAG_IMMEDIATE |
			GHCI_FLIP_FLAG_WAIT_GPU_IDLE |
			GHCI_FLIP_FLAG_RECORD_ENABLE |
			GHCI_FLIP_FLAG_RECORD_IRQ;
	}

	ghci_mutex_acquire(&d->cmd_mutex);
	if (a->device_faulted || a->reset_required) {
		ghci_mutex_release(&d->cmd_mutex);
		return STATUS_DEVICE_HUNG;
	}

	need_dw = ((a->l2_kb > 0u ? sizeof(GhciCmdBarrier) : 0u) +
		   sizeof(GhciCmdFlip)) / 4u;

	{
		uint32_t flip_cookie = (d->next_flip_cookie++) & 0x7FFFFFFFu;
		volatile GhciFlipRecord *flip_rec =
			(volatile GhciFlipRecord *)d->dc[display_id].flip_record_buf.cpu_va;

		if (flip_cookie == 0)
			flip_cookie = (d->next_flip_cookie++) & 0x7FFFFFFFu;

		if (!d->takeover_done) {
			memset((void *)d->dc[display_id].flip_record_buf.cpu_va, 0,
			       sizeof(GhciFlipRecord));
			ghci_mem_barrier();
		}

		for (;;) {
			uint32_t saved_wptr;
			uint32_t saved_nop;

			st = ghci_ring_lock_with_space(a, need_dw * 2u);
			if (!NT_SUCCESS(st)) {
				ghci_mutex_release(&d->cmd_mutex);
				return st;
			}

			saved_wptr = a->ring.wptr;
			saved_nop = a->ring.nop_pad_count;

			if (a->l2_kb > 0u) {
				pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdBarrier) / 4u);
				if (pkt == NULL) {
					a->ring.wptr = saved_wptr;
					a->ring.nop_pad_count = saved_nop;
					ghci_lock_release(&a->ring.lock);
					continue;
				}
				ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdBarrier) / 4u);
				ghci_pkt_emit_barrier(&w, GHCI_STAGE_ROP | GHCI_STAGE_BLT | GHCI_STAGE_CS,
						      GHCI_STAGE_ROP,
						      GHCI_BARRIER_FLAG_WAIT_IDLE | GHCI_BARRIER_FLAG_FLUSH_L2);
			}
			pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdFlip) / 4u);
			if (pkt == NULL) {
				a->ring.wptr = saved_wptr;
				a->ring.nop_pad_count = saved_nop;
				ghci_lock_release(&a->ring.lock);
				continue;
			}

			ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFlip) / 4u);
			ghci_pkt_emit_flip(&w,
					   display_id,
					   fb_pa,
					   stride_bytes,
					   format,
					   flags,
					   flip_cookie,
					   d->dc[display_id].flip_record_buf.dma_pa);
			ghci_ring_commit(a);
			ghci_lock_release(&a->ring.lock);
			/* N-3: Keep active scanout FB metadata current so a later failed
			 * mode-commit rollback never restores an older/freed framebuffer. */
			d->dc[display_id].active_fb_pa = fb_pa;
			d->dc[display_id].active_stride = stride_bytes;
			d->dc[display_id].active_format = format;
			break;
		}

		/* W-30 / W-54(a): Progress-aware takeover flip wait (§13.3). */
		if (!d->takeover_done) {
			uint64_t stall_start_us = ghci_monotonic_us();
			uint32_t last_rptr = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_RING_RPTR);
			uint64_t last_comp = ghci_ring_completed_seq(a);

			for (;;) {
				uint32_t snap = ghci_event_snapshot(&a->disp_event);
				uint32_t v;
				uint32_t cur_rptr;
				uint64_t cur_comp;
				uint64_t now_us;
				uint64_t limit_us;
				uint64_t elapsed;

				ghci_mem_barrier();
				v = flip_rec->value;
				if ((v & 0x7FFFFFFFu) == flip_cookie) {
					if ((v & (1u << 31)) == 0) {
						d->takeover_done = 1;
						ghci_hw_close_boot_window(a);
					}
					break;
				}
				cur_rptr = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_RING_RPTR);
				cur_comp = ghci_ring_completed_seq(a);
				now_us = ghci_monotonic_us();
				if (cur_rptr != last_rptr || cur_comp != last_comp) {
					last_rptr = cur_rptr;
					last_comp = cur_comp;
					stall_start_us = now_us;
				}
				limit_us = (cur_rptr != a->ring.wptr)
					   ? GHCI_DISP_RING_STALL_WAIT_US
					   : GHCI_DISP_COMP_WAIT_US;
				elapsed = now_us - stall_start_us;
				if (elapsed >= limit_us)
					break;
				{
					uint64_t rem = limit_us - elapsed;
					uint32_t wait_us = (rem > 20000ULL) ? 20000u : (uint32_t)rem;

					ghci_event_wait_since_us(&a->disp_event, snap, wait_us);
				}
			}
		}
	}

	ghci_mutex_release(&d->cmd_mutex);
	return STATUS_SUCCESS;
}

/*
 * Uploads a 64x64 ARGB cursor bitmap and flips it to the cursor plane (W-47).
 */
NTSTATUS
ghci_disp_set_cursor_shape(
	GHCI_ADAPTER *a,
	uint32_t display_id,
	const uint32_t *argb_64x64)
{
	GHCI_DISP_STATE *d;
	uint32_t *pkt;
	GhciPktWriter w;
	NTSTATUS st;

	if (a == NULL || a->disp == NULL || argb_64x64 == NULL)
		return STATUS_INVALID_PARAMETER;

	d = a->disp;
	if (display_id >= d->display_count)
		return STATUS_INVALID_PARAMETER;
	if (!d->has_cursor)
		return STATUS_NOT_SUPPORTED;

	ghci_mutex_acquire(&d->cmd_mutex);
	if (a->device_faulted || a->reset_required) {
		ghci_mutex_release(&d->cmd_mutex);
		return STATUS_DEVICE_HUNG;
	}

	memcpy(d->cursor_buf.cpu_va,
	       argb_64x64,
	       GHCI_DISP_CURSOR_SIZE * GHCI_DISP_CURSOR_SIZE * 4u);

	for (;;) {
		st = ghci_ring_lock_with_space(a, (sizeof(GhciCmdFlip) / 4u) * 2u);
		if (!NT_SUCCESS(st)) {
			ghci_mutex_release(&d->cmd_mutex);
			return st;
		}
		pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdFlip) / 4u);
		if (pkt != NULL)
			break;
		ghci_lock_release(&a->ring.lock);
	}

	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFlip) / 4u);
	ghci_pkt_emit_flip(&w,
			   display_id,
			   d->cursor_buf.dma_pa,
			   0,
			   0,
			   GHCI_FLIP_FLAG_PLANE_CURSOR | GHCI_FLIP_FLAG_IMMEDIATE,
			   (d->next_flip_cookie++) & 0x7FFFFFFFu,
			   d->dc[display_id].flip_record_buf.dma_pa);
	ghci_ring_commit(a);
	ghci_lock_release(&a->ring.lock);
	ghci_mutex_release(&d->cmd_mutex);

	return STATUS_SUCCESS;
}

/*
 * Updates the hardware cursor screen position and visibility (W-47).
 */
NTSTATUS
ghci_disp_set_cursor_pos(
	GHCI_ADAPTER *a,
	uint32_t display_id,
	int16_t x,
	int16_t y,
	uint8_t visible)
{
	GHCI_DISP_STATE *d;
	uint32_t *pkt;
	GhciPktWriter w;
	uint32_t ctrl;
	NTSTATUS st;

	if (a == NULL || a->disp == NULL)
		return STATUS_INVALID_PARAMETER;

	d = a->disp;
	if (display_id >= d->display_count)
		return STATUS_INVALID_PARAMETER;
	if (!d->has_cursor)
		return STATUS_NOT_SUPPORTED;

	ctrl = (visible != 0) ? GHCI_DISP_CURSOR_SHOW : 0u;

	ghci_mutex_acquire(&d->cmd_mutex);
	if (a->device_faulted || a->reset_required) {
		ghci_mutex_release(&d->cmd_mutex);
		return STATUS_DEVICE_HUNG;
	}

	for (;;) {
		st = ghci_ring_lock_with_space(a, (sizeof(GhciCmdDispSetCursor) / 4u) * 2u);
		if (!NT_SUCCESS(st)) {
			ghci_mutex_release(&d->cmd_mutex);
			return st;
		}
		pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdDispSetCursor) / 4u);
		if (pkt != NULL)
			break;
		ghci_lock_release(&a->ring.lock);
	}

	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispSetCursor) / 4u);
	ghci_pkt_emit_disp_set_cursor(&w, display_id, x, y, ctrl);
	ghci_ring_commit(a);
	ghci_lock_release(&a->ring.lock);
	ghci_mutex_release(&d->cmd_mutex);

	return STATUS_SUCCESS;
}

/*
 * Enables or disables VSync event delivery for display_id (W-45, W-47, W-48).
 */
NTSTATUS
ghci_disp_control_vsync(
	GHCI_ADAPTER *a,
	uint32_t display_id,
	uint8_t enable)
{
	GHCI_DISP_STATE *d;
	uint32_t *pkt;
	GhciPktWriter w;
	uint8_t mask;
	NTSTATUS st;

	if (a == NULL || a->disp == NULL)
		return STATUS_INVALID_PARAMETER;

	d = a->disp;
	if (display_id >= d->display_count)
		return STATUS_INVALID_PARAMETER;

	ghci_mutex_acquire(&d->cmd_mutex);
	if (a->device_faulted || a->reset_required) {
		ghci_mutex_release(&d->cmd_mutex);
		return STATUS_DEVICE_HUNG;
	}

	mask = GHCI_DISP_EVENT_MASK_HOTPLUG |
	       GHCI_DISP_EVENT_MASK_UNDERFLOW |
	       GHCI_DISP_EVENT_MASK_DISP_ERROR;
	if (enable != 0)
		mask |= GHCI_DISP_EVENT_MASK_VSYNC;

	{
		volatile uint64_t *comp_ptr =
			(volatile uint64_t *)d->dc[display_id].event_comp_buf.cpu_va;
		uint64_t comp_word = 0;

		*comp_ptr = 0;
		ghci_mem_barrier();

		for (;;) {
			st = ghci_ring_lock_with_space(a, (sizeof(GhciCmdDispEventSetup) / 4u) * 2u);
			if (!NT_SUCCESS(st)) {
				ghci_mutex_release(&d->cmd_mutex);
				return st;
			}
			pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdDispEventSetup) / 4u);
			if (pkt != NULL)
				break;
			ghci_lock_release(&a->ring.lock);
		}

		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispEventSetup) / 4u);
		ghci_pkt_emit_disp_event_setup(&w,
					       GHCI_DISP_EVENT_FLAG_ENABLE |
					       GHCI_DISP_FLAG_COMP_WRITE |
					       GHCI_DISP_FLAG_COMP_IRQ,
					       display_id,
					       d->dc[display_id].event_ring_buf.dma_pa,
					       GHCI_KMD_DISP_EVENT_CAP,
					       mask,
					       d->dc[display_id].event_comp_buf.dma_pa);
		ghci_ring_commit(a);
		ghci_lock_release(&a->ring.lock);

		st = ghci_disp_wait_comp(a, comp_ptr, 0, 1u, &comp_word);
		if (!NT_SUCCESS(st)) {
			ghci_mutex_release(&d->cmd_mutex);
			return st;
		}

		{
			uint64_t next_seq = comp_word & GHCI_DISP_COMP_VAL_MASK;

			d->dc[display_id].vsync_enabled = (enable != 0) ? 1u : 0u;
			if (display_id == 0u)
				d->vsync_enabled = d->dc[0].vsync_enabled;
			d->dc[display_id].setup_next_seq = next_seq;
			/* Align last_event_seq to setup_next_seq - 1 so next event maps to slot 0. */
			d->dc[display_id].last_event_seq = (next_seq > 0u) ? (next_seq - 1u) : 0u;
			if (display_id == 0u)
				d->last_event_seq = d->dc[0].last_event_seq;
		}
	}

	ghci_mutex_release(&d->cmd_mutex);
	return STATUS_SUCCESS;
}

/*
 * Drains new display event records across all DCs in strict sequence order
 * with overflow gap resynchronization (W-30, §13.2).
 */
void
ghci_disp_poll_events(
	GHCI_ADAPTER *a)
{
	GHCI_DISP_STATE *d;
	uint32_t dc;

	if (a == NULL || a->disp == NULL)
		return;

	d = a->disp;

	for (dc = 0; dc < d->display_count; dc++) {
		GHCI_DISP_DC_STATE *s = &d->dc[dc];
		const GhciDisplayEventRecord *recs;
		uint64_t base_seq;
		uint32_t taken;

		if (s->event_ring_buf.cpu_va == NULL)
			continue;

		recs = (const GhciDisplayEventRecord *)s->event_ring_buf.cpu_va;
		base_seq = s->setup_next_seq ? s->setup_next_seq : 1u;

		for (taken = 0; taken < GHCI_KMD_DISP_EVENT_CAP; taken++) {
			uint64_t expected = s->last_event_seq + 1u;
			uint32_t slot = (uint32_t)((expected - base_seq) % GHCI_KMD_DISP_EVENT_CAP);
			const GhciDisplayEventRecord *r = &recs[slot];
			uint64_t seq;

			ghci_mem_barrier();
			seq = r->seq;
			if (seq != expected) {
				/* W-30: resync if ring wrapped past expected. */
				if (seq > expected) {
					uint64_t max_seq = seq;
					uint32_t k;

					for (k = 0; k < GHCI_KMD_DISP_EVENT_CAP; k++) {
						if (recs[k].seq > max_seq)
							max_seq = recs[k].seq;
					}
					s->last_event_seq = max_seq;
				}
				break;
			}

			if (r->event_type == GHCI_DISP_EVENT_VSYNC &&
			    a->notify_vsync_fn != NULL) {
				a->notify_vsync_fn(a, r->display_id);
			} else if (r->event_type == GHCI_DISP_EVENT_DISP_ERROR) {
				if (r->payload == GHCI_DISP_ERR_PROTECTED_SCANOUT)
					s->protected_scanout_errors++;
				else
					s->event_write_errors++;
			}
			s->last_event_seq = expected;
		}
	}
	d->last_event_seq = d->dc[0].last_event_seq;
}
