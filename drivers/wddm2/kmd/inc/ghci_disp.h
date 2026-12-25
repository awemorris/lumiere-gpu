/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Display Service Queue (DSQ 0x50..0x57) and VidPn management.
 */

#ifndef GHCI_DISP_H
#define GHCI_DISP_H

#include "ghci_kmd.h"

#define GHCI_DISP_MAX_MODES		16u

/*
 * Per-display event ring and error tracking for multi-DC (up to 7 DCs).
 */
typedef struct GHCI_DISP_DC_STATE {
	uint8_t vsync_enabled;
	uint8_t mode_valid;		/* 1 if active_mode was committed on HW (W-46) */
	uint8_t enabled;		/* 1 if scanout currently enabled (W-46) */
	uint8_t scdc_active;		/* 1 if HDMI 2.0 SCDC scrambling enabled over I2C (W-13) */
	GhciDisplayModeDesc active_mode;
	uint64_t active_fb_pa;
	uint32_t active_stride;
	uint32_t active_format;
	GHCI_DMA_BUF event_ring_buf;
	GHCI_DMA_BUF event_comp_buf;
	GHCI_DMA_BUF flip_record_buf;	/* Per-DC flip record slot (W-30) */
	GHCI_DMA_BUF comp_buf;		/* Per-DC DSQ completion slot (W-30) */
	uint64_t setup_next_seq;
	uint64_t last_event_seq;
	uint32_t protected_scanout_errors;
	uint32_t event_write_errors;
	/* W-30: Per-DC fixed mode list when ARBITRARY_PCLK == 0. */
	GhciDisplayModeDesc fixed_modes[GHCI_DISP_MAX_MODES];
	uint32_t fixed_mode_count;
} GHCI_DISP_DC_STATE;

/*
 * Per-adapter display capability snapshot, DSQ DMA buffers, and sequence state.
 */
typedef struct GHCI_DISP_STATE {
	uint8_t present;
	uint8_t display_count;
	uint8_t has_cursor;
	uint8_t has_sense;
	uint8_t has_i2c;
	uint8_t arbitrary_pclk;
	uint8_t tmds_scramble;
	uint8_t vsync_enabled;
	uint8_t takeover_done;
	uint8_t disable_succeeded;	/* W-14: 1 iff scanout+cursor disable completed cleanly */

	uint32_t pclk_min_khz;
	uint32_t pclk_max_khz;
	uint16_t max_hactive;
	uint16_t max_htotal;
	uint16_t max_vactive;
	uint16_t max_vtotal;
	uint8_t min_hfp;
	uint8_t min_hsync;
	uint8_t min_hbp;
	uint8_t min_vfp;
	uint8_t min_vsync;
	uint8_t min_vbp;

	/* Cached fixed modes when arbitrary_pclk == 0 (W-30). */
	GhciDisplayModeDesc fixed_modes[GHCI_DISP_MAX_MODES];
	uint32_t fixed_mode_count;

	/* Per-DC event rings & error counters (index 0..display_count-1). */
	GHCI_DISP_DC_STATE dc[GHCI_DISP_MAX_DISPLAYS];

	/* Shared DSQ staging DMA buffers (and DC 0 aliases). */
	GHCI_DMA_BUF event_ring_buf;
	GHCI_DMA_BUF event_comp_buf;
	GHCI_DMA_BUF mode_desc_buf;
	GHCI_DMA_BUF modes_list_buf;
	GHCI_DMA_BUF state_buf;
	GHCI_DMA_BUF flip_record_buf;
	GHCI_DMA_BUF i2c_buf;
	GHCI_DMA_BUF comp_buf;
	GHCI_DMA_BUF cursor_buf;

	uint64_t next_comp_val;
	uint32_t next_flip_cookie;
	uint64_t last_event_seq;
	GHCI_MUTEX cmd_mutex;		/* Serializes DSQ commands and shared staging buffers (W-47) */
} GHCI_DISP_STATE;

NTSTATUS ghci_disp_init(GHCI_ADAPTER *a);
NTSTATUS ghci_disp_reinit_after_reset(GHCI_ADAPTER *a);
NTSTATUS ghci_disp_disable_all(GHCI_ADAPTER *a);
void ghci_disp_fini(GHCI_ADAPTER *a);

/* EDID and mode enumeration. */
NTSTATUS ghci_disp_read_edid(GHCI_ADAPTER *a, uint32_t display_id, uint8_t *out_edid128);
uint8_t ghci_disp_verify_edid_checksum(const uint8_t *edid128);
NTSTATUS ghci_disp_query_modes(GHCI_ADAPTER *a, uint32_t display_id, GhciDisplayModeDesc *out_modes, uint32_t max_modes, uint32_t *out_count);

/* VidPn commit and scanout. */
NTSTATUS ghci_disp_validate_stride(uint32_t width, uint32_t bpp, uint32_t stride_bytes);
NTSTATUS ghci_disp_validate_mode_dc(const GHCI_ADAPTER *a, uint32_t display_id, const GhciDisplayModeDesc *mode);
NTSTATUS ghci_disp_validate_mode(const GHCI_ADAPTER *a, const GhciDisplayModeDesc *mode);
NTSTATUS ghci_disp_commit_mode(GHCI_ADAPTER *a, uint32_t display_id, const GhciDisplayModeDesc *mode, uint64_t fb_pa, uint32_t stride_bytes, uint32_t format);
NTSTATUS ghci_disp_flip(GHCI_ADAPTER *a, uint32_t display_id, uint64_t fb_pa, uint32_t stride_bytes, uint32_t format, uint8_t immediate);

/* Cursor and VSync. */
NTSTATUS ghci_disp_set_cursor_shape(GHCI_ADAPTER *a, uint32_t display_id, const uint32_t *argb_64x64);
NTSTATUS ghci_disp_set_cursor_pos(GHCI_ADAPTER *a, uint32_t display_id, int16_t x, int16_t y, uint8_t visible);
NTSTATUS ghci_disp_control_vsync(GHCI_ADAPTER *a, uint32_t display_id, uint8_t enable);
void ghci_disp_poll_events(GHCI_ADAPTER *a);

#endif /* GHCI_DISP_H */
