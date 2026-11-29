/*
 * Lumiere GPU — Display Service Queue (DSQ 0x50..0x57) & VidPn Management
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "ghci_disp.h"
#include "ghci_hw.h"
#include "ghci_ring.h"
#include "ghci_pkt_emit.h"

NTSTATUS
ghci_disp_init(GHCI_ADAPTER *a)
{
	GHCI_DISP_STATE *d;
	uint32_t pclk_info, lim_h, lim_v, blank_h, blank_v;
	uint32_t *pkt;
	GhciPktWriter w;
	NTSTATUS st;

	if (!a || !a->cap_disp)
		return STATUS_SUCCESS;

	d = (GHCI_DISP_STATE *)ghci_kalloc(sizeof(*d));
	if (!d)
		return STATUS_NO_MEMORY;

	pclk_info = a->caps_dwords[GHCI_CAP_WORD_DISP_PCLK_INFO];
	lim_h = a->caps_dwords[GHCI_CAP_WORD_DISP_LIMITS_H];
	lim_v = a->caps_dwords[GHCI_CAP_WORD_DISP_LIMITS_V];
	blank_h = a->caps_dwords[GHCI_CAP_WORD_DISP_MIN_H_BLANK];
	blank_v = a->caps_dwords[GHCI_CAP_WORD_DISP_MIN_V_BLANK];

	d->present = 1;
	d->display_count = (uint8_t)GHCI_DISP_INFO_DISPLAY_COUNT(pclk_info);
	if (d->display_count == 0)
		d->display_count = 1;
	d->has_cursor = (pclk_info & GHCI_DISP_INFO_HAS_CURSOR) ? 1u : 0u;
	d->has_sense = (pclk_info & GHCI_DISP_INFO_HAS_SENSE) ? 1u : 0u;
	d->has_i2c = (pclk_info & GHCI_DISP_INFO_HAS_I2C) ? 1u : 0u;
	d->arbitrary_pclk = (pclk_info & GHCI_DISP_INFO_ARBITRARY_PCLK) ? 1u : 0u;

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

	if (a->alloc_dma_fn(a, GHCI_KMD_DISP_EVENT_CAP * sizeof(GhciDisplayEventRecord),
			    64u, a->host_limit, &d->event_ring_buf) != 0 ||
	    a->alloc_dma_fn(a, 64u, 8u, a->host_limit, &d->event_comp_buf) != 0 ||
	    a->alloc_dma_fn(a, 64u, 64u, a->host_limit, &d->mode_desc_buf) != 0 ||
	    a->alloc_dma_fn(a, 4096u, 64u, a->host_limit, &d->modes_list_buf) != 0 ||
	    a->alloc_dma_fn(a, 128u, 64u, a->host_limit, &d->state_buf) != 0 ||
	    a->alloc_dma_fn(a, 64u, 8u, a->host_limit, &d->flip_record_buf) != 0 ||
	    a->alloc_dma_fn(a, 512u, 4u, a->host_limit, &d->i2c_buf) != 0 ||
	    a->alloc_dma_fn(a, 64u, 8u, a->host_limit, &d->comp_buf) != 0 ||
	    a->alloc_dma_fn(a, GHCI_DISP_CURSOR_SIZE * GHCI_DISP_CURSOR_SIZE * 4u,
			    64u, a->host_limit, &d->cursor_buf) != 0) {
		a->disp = d;
		ghci_disp_fini(a);
		return STATUS_NO_MEMORY;
	}

	a->disp = d;

	/* Setup Display Event Ring (CMD_DISP_EVENT_SETUP 0x56) */
	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdDispEventSetup) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispEventSetup) / 4u);
	ghci_pkt_emit_disp_event_setup(&w, GHCI_DISP_EVENT_FLAG_ENABLE, 0,
				       d->event_ring_buf.dma_pa,
				       GHCI_KMD_DISP_EVENT_CAP,
				       GHCI_DISP_EVENT_MASK_HOTPLUG |
				       GHCI_DISP_EVENT_MASK_UNDERFLOW |
				       GHCI_DISP_EVENT_MASK_DISP_ERROR,
				       d->event_comp_buf.dma_pa);
	ghci_ring_commit(a);

	st = ghci_ring_emit_fence_and_wait(a, NULL);
	return st;
}

void
ghci_disp_fini(GHCI_ADAPTER *a)
{
	GHCI_DISP_STATE *d;

	if (!a || !a->disp)
		return;
	d = a->disp;
	if (a->free_dma_fn) {
		a->free_dma_fn(a, &d->event_ring_buf);
		a->free_dma_fn(a, &d->event_comp_buf);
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

uint8_t
ghci_disp_verify_edid_checksum(const uint8_t *edid128)
{
	uint32_t i;
	uint8_t sum = 0;

	if (!edid128)
		return 0;
	/* EDID 1.x header check: 00 FF FF FF FF FF FF 00 */
	if (edid128[0] != 0x00u || edid128[1] != 0xFFu ||
	    edid128[6] != 0xFFu || edid128[7] != 0x00u)
		return 0;
	for (i = 0; i < 128u; i++)
		sum = (uint8_t)(sum + edid128[i]);
	return (sum == 0) ? 1u : 0u;
}

NTSTATUS
ghci_disp_read_edid(GHCI_ADAPTER *a, uint32_t display_id, uint8_t *out_edid128)
{
	GHCI_DISP_STATE *d;
	uint32_t *pkt;
	GhciPktWriter w;
	GhciDisplayI2cBufHeader *hdr;
	NTSTATUS st;

	if (!a || !a->disp || !out_edid128)
		return STATUS_INVALID_PARAMETER;
	d = a->disp;
	if (!d->has_i2c)
		return STATUS_NOT_SUPPORTED;

	memset(d->i2c_buf.cpu_va, 0, d->i2c_buf.size_bytes);
	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdDispI2cXfer) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispI2cXfer) / 4u);
	ghci_pkt_emit_disp_i2c_xfer(&w,
				    GHCI_DISP_I2C_FLAG_HAS_OFFSET |
				    GHCI_DISP_FLAG_COMP_WRITE,
				    display_id, 0x50u, 0x00u, 0x00u, 128u,
				    d->i2c_buf.dma_pa,
				    d->comp_buf.dma_pa, d->next_comp_val++);
	ghci_ring_commit(a);

	st = ghci_ring_emit_fence_and_wait(a, NULL);
	if (!NT_SUCCESS(st))
		return st;

	hdr = (GhciDisplayI2cBufHeader *)d->i2c_buf.cpu_va;
	if (hdr->status != GHCI_DISP_I2C_STATUS_OK || hdr->bytes_done < 128u)
		return STATUS_UNSUCCESSFUL;

	memcpy(out_edid128, (const uint8_t *)d->i2c_buf.cpu_va + sizeof(*hdr), 128u);
	return ghci_disp_verify_edid_checksum(out_edid128) ?
	       STATUS_SUCCESS : STATUS_DEVICE_CONFIGURATION_ERROR;
}

NTSTATUS
ghci_disp_query_modes(GHCI_ADAPTER *a, uint32_t display_id,
		      GhciDisplayModeDesc *out_modes,
		      uint32_t max_modes, uint32_t *out_count)
{
	GHCI_DISP_STATE *d;
	uint32_t *pkt;
	GhciPktWriter w;
	GhciCmdDispQueryModes *q;
	GhciDisplayModesHeader *hdr;
	uint32_t count;
	NTSTATUS st;

	if (out_count)
		*out_count = 0;
	if (!a || !a->disp || !out_modes || max_modes == 0)
		return STATUS_INVALID_PARAMETER;
	d = a->disp;

	memset(d->modes_list_buf.cpu_va, 0, d->modes_list_buf.size_bytes);
	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdDispQueryModes) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispQueryModes) / 4u);
	q = (GhciCmdDispQueryModes *)ghci_pkt_alloc(&w, sizeof(*q) / 4u);
	q->header = GHCI_MAKE_HEADER(GHCI_CMD_DISP_QUERY_MODES, sizeof(*q) / 4u,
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

	st = ghci_ring_emit_fence_and_wait(a, NULL);
	if (!NT_SUCCESS(st))
		return st;

	hdr = (GhciDisplayModesHeader *)d->modes_list_buf.cpu_va;
	count = hdr->returned_modes;
	if (count > max_modes)
		count = max_modes;
	if (count > 0) {
		memcpy(out_modes,
		       (const uint8_t *)d->modes_list_buf.cpu_va + sizeof(*hdr),
		       count * sizeof(GhciDisplayModeDesc));
	}
	if (out_count)
		*out_count = count;
	return STATUS_SUCCESS;
}

NTSTATUS
ghci_disp_validate_stride(uint32_t width, uint32_t bpp, uint32_t stride_bytes)
{
	uint32_t min_bytes = width * (bpp / 8u);
	if (width == 0 || bpp == 0 || stride_bytes < min_bytes)
		return STATUS_INVALID_PARAMETER;
	if ((stride_bytes & 63u) != 0)
		return STATUS_INVALID_PARAMETER;
	return STATUS_SUCCESS;
}

NTSTATUS
ghci_disp_commit_mode(GHCI_ADAPTER *a, uint32_t display_id,
		      const GhciDisplayModeDesc *mode,
		      uint64_t fb_pa, uint32_t stride_bytes, uint32_t format)
{
	GHCI_DISP_STATE *d;
	uint32_t *pkt;
	GhciPktWriter w;
	NTSTATUS st;

	if (!a || !a->disp || !mode)
		return STATUS_INVALID_PARAMETER;
	if ((stride_bytes & 63u) != 0 || (fb_pa & 63u) != 0)
		return STATUS_INVALID_PARAMETER;
	d = a->disp;

	memcpy(d->mode_desc_buf.cpu_va, mode, sizeof(*mode));

	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdDispSetMode) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispSetMode) / 4u);
	ghci_pkt_emit_disp_set_mode(&w, GHCI_DISP_FLAG_COMP_WRITE, display_id,
				    d->mode_desc_buf.dma_pa,
				    d->comp_buf.dma_pa, d->next_comp_val++);

	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdFlip) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFlip) / 4u);
	ghci_pkt_emit_flip(&w, display_id, fb_pa, stride_bytes, format,
			   GHCI_FLIP_FLAG_IMMEDIATE | GHCI_FLIP_FLAG_RECORD_ENABLE,
			   d->next_flip_cookie++, d->flip_record_buf.dma_pa);

	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdDispSet) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispSet) / 4u);
	ghci_pkt_emit_disp_set(&w, GHCI_DISP_SET_FLAG_ENABLE | GHCI_DISP_FLAG_COMP_WRITE,
			       display_id, d->comp_buf.dma_pa, d->next_comp_val++);

	ghci_ring_commit(a);
	st = ghci_ring_emit_fence_and_wait(a, NULL);
	if (NT_SUCCESS(st) && !d->takeover_done) {
		d->takeover_done = 1;
		ghci_hw_close_boot_window(a);
	}
	return st;
}

NTSTATUS
ghci_disp_flip(GHCI_ADAPTER *a, uint32_t display_id,
	       uint64_t fb_pa, uint32_t stride_bytes,
	       uint32_t format, uint8_t immediate)
{
	GHCI_DISP_STATE *d;
	uint32_t *pkt;
	GhciPktWriter w;
	uint32_t flags;

	if (!a || !a->disp || (fb_pa & 63u) != 0 || (stride_bytes & 63u) != 0)
		return STATUS_INVALID_PARAMETER;
	d = a->disp;

	flags = (immediate ? GHCI_FLIP_FLAG_IMMEDIATE : GHCI_FLIP_FLAG_VSYNC_WAIT) |
		GHCI_FLIP_FLAG_RECORD_ENABLE | GHCI_FLIP_FLAG_RECORD_IRQ;

	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdFlip) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFlip) / 4u);
	ghci_pkt_emit_flip(&w, display_id, fb_pa, stride_bytes, format, flags,
			   d->next_flip_cookie++, d->flip_record_buf.dma_pa);
	ghci_ring_commit(a);

	if (!d->takeover_done) {
		d->takeover_done = 1;
		ghci_hw_close_boot_window(a);
	}
	return STATUS_SUCCESS;
}

NTSTATUS
ghci_disp_set_cursor_shape(GHCI_ADAPTER *a, uint32_t display_id,
			   const uint32_t *argb_64x64)
{
	GHCI_DISP_STATE *d;
	uint32_t *pkt;
	GhciPktWriter w;

	if (!a || !a->disp || !argb_64x64)
		return STATUS_INVALID_PARAMETER;
	d = a->disp;
	if (!d->has_cursor)
		return STATUS_NOT_SUPPORTED;

	memcpy(d->cursor_buf.cpu_va, argb_64x64,
	       GHCI_DISP_CURSOR_SIZE * GHCI_DISP_CURSOR_SIZE * 4u);

	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdFlip) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFlip) / 4u);
	ghci_pkt_emit_flip(&w, display_id, d->cursor_buf.dma_pa, 0, 0,
			   GHCI_FLIP_FLAG_PLANE_CURSOR | GHCI_FLIP_FLAG_IMMEDIATE,
			   d->next_flip_cookie++, d->flip_record_buf.dma_pa);
	ghci_ring_commit(a);
	return STATUS_SUCCESS;
}

NTSTATUS
ghci_disp_set_cursor_pos(GHCI_ADAPTER *a, uint32_t display_id,
			 int16_t x, int16_t y, uint8_t visible)
{
	GHCI_DISP_STATE *d;
	uint32_t *pkt;
	GhciPktWriter w;

	if (!a || !a->disp)
		return STATUS_INVALID_PARAMETER;
	d = a->disp;
	if (!d->has_cursor)
		return STATUS_NOT_SUPPORTED;

	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdDispSetCursor) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispSetCursor) / 4u);
	ghci_pkt_emit_disp_set_cursor(&w, display_id, x, y,
				      visible ? GHCI_DISP_CURSOR_SHOW : 0u);
	ghci_ring_commit(a);
	return STATUS_SUCCESS;
}

NTSTATUS
ghci_disp_control_vsync(GHCI_ADAPTER *a, uint32_t display_id, uint8_t enable)
{
	GHCI_DISP_STATE *d;
	uint32_t *pkt;
	GhciPktWriter w;
	uint8_t mask;

	if (!a || !a->disp)
		return STATUS_INVALID_PARAMETER;
	d = a->disp;
	d->vsync_enabled = enable ? 1u : 0u;
	mask = GHCI_DISP_EVENT_MASK_HOTPLUG | GHCI_DISP_EVENT_MASK_UNDERFLOW |
	       GHCI_DISP_EVENT_MASK_DISP_ERROR |
	       (d->vsync_enabled ? GHCI_DISP_EVENT_MASK_VSYNC : 0u);

	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdDispEventSetup) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdDispEventSetup) / 4u);
	ghci_pkt_emit_disp_event_setup(&w, GHCI_DISP_EVENT_FLAG_ENABLE, display_id,
				       d->event_ring_buf.dma_pa,
				       GHCI_KMD_DISP_EVENT_CAP, mask,
				       d->event_comp_buf.dma_pa);
	ghci_ring_commit(a);
	return STATUS_SUCCESS;
}

void
ghci_disp_poll_events(GHCI_ADAPTER *a)
{
	GHCI_DISP_STATE *d;
	const GhciDisplayEventRecord *recs;
	uint32_t i;

	if (!a || !a->disp || !a->disp->event_ring_buf.cpu_va)
		return;
	d = a->disp;
	recs = (const GhciDisplayEventRecord *)d->event_ring_buf.cpu_va;

	for (i = 0; i < GHCI_KMD_DISP_EVENT_CAP; i++) {
		const GhciDisplayEventRecord *r = &recs[i];
		if (r->seq > d->last_event_seq) {
			d->last_event_seq = r->seq;
			if (r->event_type == GHCI_DISP_EVENT_VSYNC && a->notify_vsync_fn)
				a->notify_vsync_fn(a, r->display_id);
		}
	}
}
