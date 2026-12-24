/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Display Service Queue (DSQ 0x50..0x57) and VidPn management.
 */

#include "ghci_disp.h"
#include "ghci_hw.h"
#include "ghci_ring.h"
#include "ghci_pkt_emit.h"

/*
 * Initializes the display subsystem, allocates DSQ DMA buffers, and
 * registers the hardware display event ring.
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
	uint32_t *pkt;
	GhciPktWriter w;
	uint32_t dc;
	int rc;
	NTSTATUS st;

	/* Skips display setup when the adapter has no display engine. */
	if (a == NULL || !a->cap_disp)
		return STATUS_SUCCESS;

	/* Allocates the per-adapter display state record. */
	d = (GHCI_DISP_STATE *)ghci_kalloc(sizeof(*d));
	if (d == NULL)
		return STATUS_NO_MEMORY;

	/* Decodes display limits and timing constraints from cached capabilities. */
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

	/* Allocates per-DC display event rings and completion buffers. */
	for (dc = 0; dc < d->display_count; dc++) {
		rc = a->alloc_dma_fn(a,
				     GHCI_KMD_DISP_EVENT_CAP * sizeof(GhciDisplayEventRecord),
				     64u,
				     a->host_limit,
				     &d->dc[dc].event_ring_buf);
		if (rc != 0) {
			ghci_disp_fini(a);
			return STATUS_NO_MEMORY;
		}

		rc = a->alloc_dma_fn(a, 64u, 8u, a->host_limit, &d->dc[dc].event_comp_buf);
		if (rc != 0) {
			ghci_disp_fini(a);
			return STATUS_NO_MEMORY;
		}
	}
	d->event_ring_buf = d->dc[0].event_ring_buf;
	d->event_comp_buf = d->dc[0].event_comp_buf;

	/* Allocates the mode descriptor staging buffer. */
	rc = a->alloc_dma_fn(a, 64u, 64u, a->host_limit, &d->mode_desc_buf);
	if (rc != 0) {
		ghci_disp_fini(a);
		return STATUS_NO_MEMORY;
	}

	/* Allocates the mode list query output buffer. */
	rc = a->alloc_dma_fn(a, 4096u, 64u, a->host_limit, &d->modes_list_buf);
	if (rc != 0) {
		ghci_disp_fini(a);
		return STATUS_NO_MEMORY;
	}

	/* Allocates the display state query output buffer. */
	rc = a->alloc_dma_fn(a, 128u, 64u, a->host_limit, &d->state_buf);
	if (rc != 0) {
		ghci_disp_fini(a);
		return STATUS_NO_MEMORY;
	}

	/* Allocates the flip completion record buffer. */
	rc = a->alloc_dma_fn(a, 64u, 8u, a->host_limit, &d->flip_record_buf);
	if (rc != 0) {
		ghci_disp_fini(a);
		return STATUS_NO_MEMORY;
	}

	/* Allocates the EDID I2C transfer staging buffer. */
	rc = a->alloc_dma_fn(a, 512u, 4u, a->host_limit, &d->i2c_buf);
	if (rc != 0) {
		ghci_disp_fini(a);
		return STATUS_NO_MEMORY;
	}

	/* Allocates the DSQ completion writeback buffer. */
	rc = a->alloc_dma_fn(a, 64u, 8u, a->host_limit, &d->comp_buf);
	if (rc != 0) {
		ghci_disp_fini(a);
		return STATUS_NO_MEMORY;
	}

	/* Allocates the 64x64 ARGB hardware cursor buffer. */
	rc = a->alloc_dma_fn(a,
			     GHCI_DISP_CURSOR_SIZE * GHCI_DISP_CURSOR_SIZE * 4u,
			     64u,
			     a->host_limit,
			     &d->cursor_buf);
	if (rc != 0) {
		ghci_disp_fini(a);
		return STATUS_NO_MEMORY;
	}

	/* Registers each DC's display event ring via CMD_DISP_EVENT_SETUP. */
	ghci_lock_acquire(&a->ring.lock);
	for (dc = 0; dc < d->display_count; dc++) {
		pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdDispEventSetup) / 4u);
		if (pkt == NULL) {
			ghci_lock_release(&a->ring.lock);
			return STATUS_TIMEOUT;
		}

		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispEventSetup) / 4u);
		ghci_pkt_emit_disp_event_setup(&w,
					       GHCI_DISP_EVENT_FLAG_ENABLE,
					       dc,
					       d->dc[dc].event_ring_buf.dma_pa,
					       GHCI_KMD_DISP_EVENT_CAP,
					       GHCI_DISP_EVENT_MASK_HOTPLUG |
					       GHCI_DISP_EVENT_MASK_UNDERFLOW |
					       GHCI_DISP_EVENT_MASK_DISP_ERROR,
					       d->dc[dc].event_comp_buf.dma_pa);
	}
	ghci_ring_commit(a);

	/* Waits for the event-ring setup commands to complete. */
	st = ghci_ring_emit_fence_and_wait(a, NULL);
	ghci_lock_release(&a->ring.lock);
	if (!NT_SUCCESS(st))
		return st;

	/* Succeeded: display subsystem initialized. */
	return STATUS_SUCCESS;
}

/*
 * Frees all DSQ DMA buffers and releases the display state structure.
 */
void
ghci_disp_fini(
	GHCI_ADAPTER *a)
{
	GHCI_DISP_STATE *d;
	uint32_t dc;

	/* Ignores adapters without an active display state. */
	if (a == NULL || a->disp == NULL)
		return;

	d = a->disp;

	/* Releases every DSQ DMA buffer owned by the display state. */
	if (a->free_dma_fn != NULL) {
		for (dc = 0; dc < GHCI_DISP_MAX_DISPLAYS; dc++) {
			a->free_dma_fn(a, &d->dc[dc].event_ring_buf);
			a->free_dma_fn(a, &d->dc[dc].event_comp_buf);
		}
		memset(&d->event_ring_buf, 0, sizeof(d->event_ring_buf));
		memset(&d->event_comp_buf, 0, sizeof(d->event_comp_buf));
		a->free_dma_fn(a, &d->mode_desc_buf);
		a->free_dma_fn(a, &d->modes_list_buf);
		a->free_dma_fn(a, &d->state_buf);
		a->free_dma_fn(a, &d->flip_record_buf);
		a->free_dma_fn(a, &d->i2c_buf);
		a->free_dma_fn(a, &d->comp_buf);
		a->free_dma_fn(a, &d->cursor_buf);
	}

	ghci_kfree(d);
	a->disp = NULL;
}

/*
 * Verifies the 8-byte EDID 1.x header and 128-byte modulo-256 checksum.
 */
uint8_t
ghci_disp_verify_edid_checksum(
	const uint8_t *edid128)
{
	uint32_t i;
	uint8_t sum;

	sum = 0;

	/* Rejects a null EDID block pointer. */
	if (edid128 == NULL)
		return 0;

	/* Validates the fixed EDID 1.x header pattern 00 FF FF FF FF FF FF 00. */
	if (edid128[0] != 0x00u ||
	    edid128[1] != 0xFFu ||
	    edid128[6] != 0xFFu ||
	    edid128[7] != 0x00u)
		return 0;

	/* Sums all 128 bytes; a valid EDID block sums to zero modulo 256. */
	for (i = 0; i < 128u; i++)
		sum = (uint8_t)(sum + edid128[i]);

	if (sum != 0)
		return 0;

	/* Succeeded: EDID header and checksum are valid. */
	return 1u;
}

/*
 * Reads the 128-byte base EDID block for display_id over DSQ I2C.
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

	/* Rejects invalid adapter, display state, or output buffer pointers. */
	if (a == NULL || a->disp == NULL || out_edid128 == NULL)
		return STATUS_INVALID_PARAMETER;

	d = a->disp;

	if (display_id >= d->display_count)
		return STATUS_INVALID_PARAMETER;

	/* Requires hardware display I2C support to read EDID. */
	if (!d->has_i2c)
		return STATUS_NOT_SUPPORTED;

	/* Issues a 128-byte I2C read from DDC slave address 0x50 offset 0. */
	memset(d->i2c_buf.cpu_va, 0, d->i2c_buf.size_bytes);
	ghci_lock_acquire(&a->ring.lock);
	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdDispI2cXfer) / 4u);
	if (pkt == NULL) {
		ghci_lock_release(&a->ring.lock);
		return STATUS_TIMEOUT;
	}

	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispI2cXfer) / 4u);
	ghci_pkt_emit_disp_i2c_xfer(&w,
				    GHCI_DISP_I2C_FLAG_HAS_OFFSET |
				    GHCI_DISP_FLAG_COMP_WRITE,
				    display_id,
				    0x50u,
				    0x00u,
				    0x00u,
				    128u,
				    d->i2c_buf.dma_pa,
				    d->comp_buf.dma_pa,
				    d->next_comp_val++);
	ghci_ring_commit(a);

	/* Waits for the I2C transfer to complete. */
	st = ghci_ring_emit_fence_and_wait(a, NULL);
	ghci_lock_release(&a->ring.lock);
	if (!NT_SUCCESS(st))
		return st;

	/* Verifies that the I2C engine transferred all 128 EDID bytes. */
	hdr = (GhciDisplayI2cBufHeader *)d->i2c_buf.cpu_va;
	if (hdr->status != GHCI_DISP_I2C_STATUS_OK || hdr->bytes_done < 128u)
		return STATUS_UNSUCCESSFUL;

	/* Copies the EDID payload and validates its header and checksum. */
	memcpy(out_edid128, (const uint8_t *)d->i2c_buf.cpu_va + sizeof(*hdr), 128u);
	valid = ghci_disp_verify_edid_checksum(out_edid128);
	if (valid == 0)
		return STATUS_DEVICE_CONFIGURATION_ERROR;

	/* Succeeded: valid EDID block returned. */
	return STATUS_SUCCESS;
}

/*
 * Queries supported display modes for display_id via CMD_DISP_QUERY_MODES.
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

	/* Clears the returned mode count before validating arguments. */
	if (out_count != NULL)
		*out_count = 0;

	/* Rejects invalid adapter, output array, or zero capacity. */
	if (a == NULL || a->disp == NULL || out_modes == NULL || max_modes == 0)
		return STATUS_INVALID_PARAMETER;

	d = a->disp;

	if (display_id >= d->display_count)
		return STATUS_INVALID_PARAMETER;

	/* Submits CMD_DISP_QUERY_MODES into the modes_list_buf DMA page. */
	memset(d->modes_list_buf.cpu_va, 0, d->modes_list_buf.size_bytes);
	ghci_lock_acquire(&a->ring.lock);
	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdDispQueryModes) / 4u);
	if (pkt == NULL) {
		ghci_lock_release(&a->ring.lock);
		return STATUS_TIMEOUT;
	}

	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispQueryModes) / 4u);
	q = (GhciCmdDispQueryModes *)ghci_pkt_alloc(&w, sizeof(*q) / 4u);
	q->header = GHCI_MAKE_HEADER(GHCI_CMD_DISP_QUERY_MODES,
				     sizeof(*q) / 4u,
				     GHCI_DISP_FLAG_COMP_WRITE);
	q->display_id = display_id;
	q->dst_pa_lo = (uint32_t)(d->modes_list_buf.dma_pa & 0xFFFFFFFFu);
	q->dst_pa_hi = (uint32_t)(d->modes_list_buf.dma_pa >> 32);
	q->max_modes = max_modes;
	q->comp_pa_lo = (uint32_t)(d->comp_buf.dma_pa & 0xFFFFFFFFu);
	q->comp_pa_hi = (uint32_t)(d->comp_buf.dma_pa >> 32);
	q->comp_val_lo = (uint32_t)(d->next_comp_val & 0xFFFFFFFFu);
	q->comp_val_hi = (uint32_t)(d->next_comp_val >> 32);
	d->next_comp_val++;
	ghci_ring_commit(a);

	/* Waits for the mode list writeback to complete. */
	st = ghci_ring_emit_fence_and_wait(a, NULL);
	ghci_lock_release(&a->ring.lock);
	if (!NT_SUCCESS(st))
		return st;

	/* Copies up to max_modes returned mode descriptors to the caller. */
	hdr = (GhciDisplayModesHeader *)d->modes_list_buf.cpu_va;
	count = hdr->returned_modes;
	if (count > max_modes)
		count = max_modes;

	if (count > 0) {
		memcpy(out_modes,
		       (const uint8_t *)d->modes_list_buf.cpu_va + sizeof(*hdr),
		       count * sizeof(GhciDisplayModeDesc));
	}

	if (out_count != NULL)
		*out_count = count;

	/* Succeeded: display mode list populated. */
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
	uint32_t min_bytes;

	/* Computes the minimum byte pitch required for one scanline. */
	min_bytes = width * (bpp / 8u);
	if (width == 0 || bpp == 0 || stride_bytes < min_bytes)
		return STATUS_INVALID_PARAMETER;

	/* Requires 64-byte stride alignment per the GHCI scanout contract. */
	if ((stride_bytes & 63u) != 0)
		return STATUS_INVALID_PARAMETER;

	/* Succeeded: scanout stride is valid. */
	return STATUS_SUCCESS;
}

/*
 * Validates a free HDMI / display timing descriptor against DSQ limits (§9).
 */
NTSTATUS
ghci_disp_validate_mode(
	const GHCI_ADAPTER *a,
	const GhciDisplayModeDesc *mode)
{
	const GHCI_DISP_STATE *d;
	uint32_t hfp, hsync, hbp;
	uint32_t vfp, vsync, vbp;

	if (a == NULL || a->disp == NULL || mode == NULL)
		return STATUS_INVALID_PARAMETER;

	d = a->disp;

	if (mode->hactive == 0 || mode->vactive == 0 ||
	    mode->hsync_start <= mode->hactive ||
	    mode->hsync_end <= mode->hsync_start ||
	    mode->htotal <= mode->hsync_end ||
	    mode->vsync_start <= mode->vactive ||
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

	/* HDMI 2.0 (> 340 MHz) requires hardware TMDS scrambling (§9). */
	if (mode->pixel_clock_khz > 340000u && !d->tmds_scramble)
		return STATUS_NOT_SUPPORTED;

	return STATUS_SUCCESS;
}

/*
 * Commits a display mode, programs the primary scanout surface, and enables
 * the display output.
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
	uint32_t *pkt;
	GhciPktWriter w;
	NTSTATUS st;

	/* Rejects invalid adapter or mode descriptor pointers. */
	if (a == NULL || a->disp == NULL || mode == NULL)
		return STATUS_INVALID_PARAMETER;

	d = a->disp;
	if (display_id >= d->display_count)
		return STATUS_INVALID_PARAMETER;

	/* Requires 64-byte alignment on both framebuffer address and stride. */
	if ((stride_bytes & 63u) != 0 || (fb_pa & 63u) != 0)
		return STATUS_INVALID_PARAMETER;

	/* Validates free timing parameters against hardware DC limits. */
	st = ghci_disp_validate_mode(a, mode);
	if (!NT_SUCCESS(st))
		return st;

	/* Stages the mode descriptor in coherent DMA memory. */
	memcpy(d->mode_desc_buf.cpu_va, mode, sizeof(*mode));

	/* Emits optional pre-flip L2 flush, CMD_DISP_SET_MODE, CMD_FLIP, CMD_DISP_SET. */
	ghci_lock_acquire(&a->ring.lock);
	{
		uint32_t saved_wptr = a->ring.wptr;
		uint32_t saved_nop = a->ring.nop_pad_count;

		if (a->l2_kb > 0u) {
			pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdBarrier) / 4u);
			if (pkt == NULL) {
				a->ring.wptr = saved_wptr;
				a->ring.nop_pad_count = saved_nop;
				ghci_lock_release(&a->ring.lock);
				return STATUS_TIMEOUT;
			}
			ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdBarrier) / 4u);
			ghci_pkt_emit_barrier(&w, GHCI_STAGE_ROP | GHCI_STAGE_BLT | GHCI_STAGE_CS,
					      GHCI_STAGE_ROP,
					      GHCI_BARRIER_FLAG_WAIT_IDLE | GHCI_BARRIER_FLAG_FLUSH_L2);
		}

		pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdDispSetMode) / 4u);
		if (pkt == NULL) {
			a->ring.wptr = saved_wptr;
			a->ring.nop_pad_count = saved_nop;
			ghci_lock_release(&a->ring.lock);
			return STATUS_TIMEOUT;
		}

		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispSetMode) / 4u);
		ghci_pkt_emit_disp_set_mode(&w,
					    GHCI_DISP_FLAG_COMP_WRITE,
					    display_id,
					    d->mode_desc_buf.dma_pa,
					    d->comp_buf.dma_pa,
					    d->next_comp_val++);

		/* Emits an immediate flip to bind the new primary framebuffer. */
		pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdFlip) / 4u);
		if (pkt == NULL) {
			a->ring.wptr = saved_wptr;
			a->ring.nop_pad_count = saved_nop;
			ghci_lock_release(&a->ring.lock);
			return STATUS_TIMEOUT;
		}

		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFlip) / 4u);
		ghci_pkt_emit_flip(&w,
				   display_id,
				   fb_pa,
				   stride_bytes,
				   format,
				   GHCI_FLIP_FLAG_IMMEDIATE | GHCI_FLIP_FLAG_RECORD_ENABLE,
				   d->next_flip_cookie++,
				   d->flip_record_buf.dma_pa);

		/* Enables the display output via CMD_DISP_SET. */
		pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdDispSet) / 4u);
		if (pkt == NULL) {
			a->ring.wptr = saved_wptr;
			a->ring.nop_pad_count = saved_nop;
			ghci_lock_release(&a->ring.lock);
			return STATUS_TIMEOUT;
		}

		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispSet) / 4u);
		ghci_pkt_emit_disp_set(&w,
				       GHCI_DISP_SET_FLAG_ENABLE | GHCI_DISP_FLAG_COMP_WRITE,
				       display_id,
				       d->comp_buf.dma_pa,
				       d->next_comp_val++);

		/* Commits the mode-set sequence and waits for hardware completion. */
		ghci_ring_commit(a);
		st = ghci_ring_emit_fence_and_wait(a, NULL);
	}
	ghci_lock_release(&a->ring.lock);
	if (!NT_SUCCESS(st))
		return st;

	/* Closes the pre-OS boot framebuffer window on first OS takeover. */
	if (!d->takeover_done) {
		d->takeover_done = 1;
		ghci_hw_close_boot_window(a);
	}

	/* Succeeded: display mode committed and scanout enabled. */
	return STATUS_SUCCESS;
}

/*
 * Queues a primary surface flip for display_id, immediate or VSync-paced.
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

	/* Rejects invalid adapters or unaligned framebuffer parameters. */
	if (a == NULL ||
	    a->disp == NULL ||
	    (fb_pa & 63u) != 0 ||
	    (stride_bytes & 63u) != 0)
		return STATUS_INVALID_PARAMETER;

	d = a->disp;
	if (display_id >= d->display_count)
		return STATUS_INVALID_PARAMETER;

	/* Selects immediate or VSync-paced flip mode with completion IRQ. */
	flags = GHCI_FLIP_FLAG_VSYNC_WAIT |
		GHCI_FLIP_FLAG_RECORD_ENABLE |
		GHCI_FLIP_FLAG_RECORD_IRQ;
	if (immediate != 0) {
		flags = GHCI_FLIP_FLAG_IMMEDIATE |
			GHCI_FLIP_FLAG_RECORD_ENABLE |
			GHCI_FLIP_FLAG_RECORD_IRQ;
	}

	/* Emits optional pre-flip L2 flush and CMD_FLIP, then rings the doorbell. */
	ghci_lock_acquire(&a->ring.lock);
	if (a->l2_kb > 0u) {
		pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdBarrier) / 4u);
		if (pkt == NULL) {
			ghci_lock_release(&a->ring.lock);
			return STATUS_TIMEOUT;
		}
		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdBarrier) / 4u);
		ghci_pkt_emit_barrier(&w, GHCI_STAGE_ROP | GHCI_STAGE_BLT | GHCI_STAGE_CS,
				      GHCI_STAGE_ROP,
				      GHCI_BARRIER_FLAG_WAIT_IDLE | GHCI_BARRIER_FLAG_FLUSH_L2);
	}
	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdFlip) / 4u);
	if (pkt == NULL) {
		ghci_lock_release(&a->ring.lock);
		return STATUS_TIMEOUT;
	}

	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFlip) / 4u);
	ghci_pkt_emit_flip(&w,
			   display_id,
			   fb_pa,
			   stride_bytes,
			   format,
			   flags,
			   d->next_flip_cookie++,
			   d->flip_record_buf.dma_pa);
	ghci_ring_commit(a);
	ghci_lock_release(&a->ring.lock);

	/* Closes the pre-OS boot framebuffer window on first OS flip. */
	if (!d->takeover_done) {
		d->takeover_done = 1;
		ghci_hw_close_boot_window(a);
	}

	/* Succeeded: primary flip queued. */
	return STATUS_SUCCESS;
}

/*
 * Uploads a 64x64 ARGB cursor bitmap and flips it to the cursor plane.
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

	/* Rejects invalid adapter or cursor bitmap pointers. */
	if (a == NULL || a->disp == NULL || argb_64x64 == NULL)
		return STATUS_INVALID_PARAMETER;

	d = a->disp;
	if (display_id >= d->display_count)
		return STATUS_INVALID_PARAMETER;

	/* Requires hardware cursor plane support. */
	if (!d->has_cursor)
		return STATUS_NOT_SUPPORTED;

	/* Copies the 64x64 ARGB cursor image into coherent DMA memory. */
	memcpy(d->cursor_buf.cpu_va,
	       argb_64x64,
	       GHCI_DISP_CURSOR_SIZE * GHCI_DISP_CURSOR_SIZE * 4u);

	/* Flips the cursor plane immediately to the updated bitmap. */
	ghci_lock_acquire(&a->ring.lock);
	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdFlip) / 4u);
	if (pkt == NULL) {
		ghci_lock_release(&a->ring.lock);
		return STATUS_TIMEOUT;
	}

	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFlip) / 4u);
	ghci_pkt_emit_flip(&w,
			   display_id,
			   d->cursor_buf.dma_pa,
			   0,
			   0,
			   GHCI_FLIP_FLAG_PLANE_CURSOR | GHCI_FLIP_FLAG_IMMEDIATE,
			   d->next_flip_cookie++,
			   d->flip_record_buf.dma_pa);
	ghci_ring_commit(a);
	ghci_lock_release(&a->ring.lock);

	/* Succeeded: cursor shape updated. */
	return STATUS_SUCCESS;
}

/*
 * Updates the hardware cursor screen position and visibility.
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

	/* Rejects calls on adapters without an active display state. */
	if (a == NULL || a->disp == NULL)
		return STATUS_INVALID_PARAMETER;

	d = a->disp;
	if (display_id >= d->display_count)
		return STATUS_INVALID_PARAMETER;

	/* Requires hardware cursor plane support. */
	if (!d->has_cursor)
		return STATUS_NOT_SUPPORTED;

	/* Encodes cursor visibility and emits CMD_DISP_SET_CURSOR. */
	ctrl = 0u;
	if (visible != 0)
		ctrl = GHCI_DISP_CURSOR_SHOW;

	ghci_lock_acquire(&a->ring.lock);
	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdDispSetCursor) / 4u);
	if (pkt == NULL) {
		ghci_lock_release(&a->ring.lock);
		return STATUS_TIMEOUT;
	}

	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispSetCursor) / 4u);
	ghci_pkt_emit_disp_set_cursor(&w, display_id, x, y, ctrl);
	ghci_ring_commit(a);
	ghci_lock_release(&a->ring.lock);

	/* Succeeded: cursor position updated. */
	return STATUS_SUCCESS;
}

/*
 * Enables or disables VSync event delivery for display_id.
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

	/* Rejects calls on adapters without an active display state. */
	if (a == NULL || a->disp == NULL)
		return STATUS_INVALID_PARAMETER;

	d = a->disp;
	if (display_id >= d->display_count)
		return STATUS_INVALID_PARAMETER;

	/* Updates the event mask to include or exclude VSync notifications. */
	d->dc[display_id].vsync_enabled = (enable != 0) ? 1u : 0u;
	if (display_id == 0u)
		d->vsync_enabled = d->dc[0].vsync_enabled;

	mask = GHCI_DISP_EVENT_MASK_HOTPLUG |
	       GHCI_DISP_EVENT_MASK_UNDERFLOW |
	       GHCI_DISP_EVENT_MASK_DISP_ERROR;
	if (d->dc[display_id].vsync_enabled != 0)
		mask |= GHCI_DISP_EVENT_MASK_VSYNC;

	/* Reprograms the display event ring with the updated mask. */
	ghci_lock_acquire(&a->ring.lock);
	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdDispEventSetup) / 4u);
	if (pkt == NULL) {
		ghci_lock_release(&a->ring.lock);
		return STATUS_TIMEOUT;
	}

	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispEventSetup) / 4u);
	ghci_pkt_emit_disp_event_setup(&w,
				       GHCI_DISP_EVENT_FLAG_ENABLE,
				       display_id,
				       d->dc[display_id].event_ring_buf.dma_pa,
				       GHCI_KMD_DISP_EVENT_CAP,
				       mask,
				       d->dc[display_id].event_comp_buf.dma_pa);
	ghci_ring_commit(a);
	ghci_lock_release(&a->ring.lock);

	/* Succeeded: VSync event mask updated. */
	return STATUS_SUCCESS;
}

/*
 * Drains new display event records across all DCs and handles VSync and
 * GHCI 1.1 protected-scanout / event-ring write errors (§9).
 */
void
ghci_disp_poll_events(
	GHCI_ADAPTER *a)
{
	GHCI_DISP_STATE *d;
	uint32_t dc;
	uint32_t i;

	if (a == NULL || a->disp == NULL)
		return;

	d = a->disp;

	for (dc = 0; dc < d->display_count; dc++) {
		GHCI_DISP_DC_STATE *s = &d->dc[dc];
		const GhciDisplayEventRecord *recs;
		uint64_t max_seq;

		if (s->event_ring_buf.cpu_va == NULL)
			continue;

		if (s->event_comp_buf.cpu_va != NULL) {
			uint64_t comp_word = *(const volatile uint64_t *)s->event_comp_buf.cpu_va;
			if ((comp_word & GHCI_DISP_EVENT_STATUS_WRITE_ERROR) != 0)
				s->event_write_errors++;
		}

		recs = (const GhciDisplayEventRecord *)s->event_ring_buf.cpu_va;
		max_seq = s->last_event_seq;
		for (i = 0; i < GHCI_KMD_DISP_EVENT_CAP; i++) {
			const GhciDisplayEventRecord *r = &recs[i];

			if ((int64_t)(r->seq - s->last_event_seq) > 0) {
				if ((int64_t)(r->seq - max_seq) > 0)
					max_seq = r->seq;
				if (r->event_type == GHCI_DISP_EVENT_VSYNC &&
				    a->notify_vsync_fn != NULL) {
					a->notify_vsync_fn(a, r->display_id);
				} else if (r->event_type == GHCI_DISP_EVENT_DISP_ERROR &&
					   r->payload == GHCI_DISP_ERR_PROTECTED_SCANOUT) {
					s->protected_scanout_errors++;
				}
			}
		}
		s->last_event_seq = max_seq;
	}
	d->last_event_seq = d->dc[0].last_event_seq;
}
