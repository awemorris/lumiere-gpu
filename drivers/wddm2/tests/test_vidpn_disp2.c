/*
 * Lumiere GPU — DSQ Display, EDID, Stride & BOOT_DISP Handover Unit Tests
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "mock_dxgkrnl.h"
#include <assert.h>
#include <stdio.h>

int
main(void)
{
	MockDxgkrnl m;
	MockGhciHwConfig cfg;
	uint8_t edid[128];
	GhciDisplayModeDesc modes[4];
	uint32_t mode_count = 0;
	uint32_t cursor_argb[64u * 64u];

	memset(&cfg, 0, sizeof(cfg));
	cfg.cap_mem = 1;
	cfg.cap_boot_disp = 1;
	cfg.cap_disp = 1;
	cfg.boot_fb_active = 1;

	assert(mock_dxgkrnl_init(&m, &cfg) == 0);
	assert(m.adapter.cap_disp == 1);
	assert(m.adapter.boot_fb_active == 1);
	assert(m.adapter.boot_fb_width == 1920u);
	assert(m.adapter.boot_fb_height == 1080u);
	/* BAR2 boot window must remain open until first takeover */
	assert((GHCI_MMIO_READ32(m.adapter.mmio_base, GHCI_REG_MEM_WINDOW_CTRL) &
		GHCI_MEM_WINDOW_ENABLE) != 0);

	/* Stride validation (64B alignment required) */
	assert(ghci_disp_validate_stride(1920u, 32u, 1920u * 4u) == STATUS_SUCCESS);
	assert(ghci_disp_validate_stride(1920u, 32u, 1920u * 4u + 4u) == STATUS_INVALID_PARAMETER);

	/* I2C EDID read & checksum */
	assert(NT_SUCCESS(ghci_disp_read_edid(&m.adapter, 0, edid)));
	assert(ghci_disp_verify_edid_checksum(edid) == 1u);
	edid[10] ^= 0x55u;
	assert(ghci_disp_verify_edid_checksum(edid) == 0u);

	/* Fixed mode enumeration via CMD_DISP_QUERY_MODES */
	assert(NT_SUCCESS(ghci_disp_query_modes(&m.adapter, 0, modes, 4u, &mode_count)));
	assert(mode_count == 1u);
	assert(modes[0].hactive == 1920u && modes[0].vactive == 1080u);

	/* Commit VidPn mode -> triggers BOOT_DISP takeover & closes BAR2 window */
	assert(NT_SUCCESS(ghci_disp_commit_mode(&m.adapter, 0, &modes[0],
						0x1000000000ULL, 1920u * 4u,
						GHCI_FMT_B8G8R8A8_UNORM)));
	assert(m.hw.disp_enabled == 1u);
	assert(m.adapter.boot_fb_active == 0);
	assert((GHCI_MMIO_READ32(m.adapter.mmio_base, GHCI_REG_MEM_WINDOW_CTRL) &
		GHCI_MEM_WINDOW_ENABLE) == 0);

	/* Cursor & VSync */
	memset(cursor_argb, 0xFF, sizeof(cursor_argb));
	assert(NT_SUCCESS(ghci_disp_set_cursor_shape(&m.adapter, 0, cursor_argb)));
	assert(NT_SUCCESS(ghci_disp_set_cursor_pos(&m.adapter, 0, 100, 200, 1)));
	assert(NT_SUCCESS(ghci_disp_control_vsync(&m.adapter, 0, 1)));
	assert(m.hw.disp_event_mask & GHCI_DISP_EVENT_MASK_VSYNC);

	mock_dxgkrnl_fini(&m);
	printf("test_vidpn_disp2: ALL PASSED\n");
	return 0;
}
