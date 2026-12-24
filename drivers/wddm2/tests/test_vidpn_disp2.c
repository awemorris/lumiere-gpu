/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Unit tests for DSQ display, EDID, stride validation, and BOOT_DISP handover.
 */

#include "mock_dxgkrnl.h"

#include <stdio.h>

/*
 * Exercises EDID readout, mode enumeration, VidPn commit, cursor, and VSync.
 */
int
main(void)
{
	MockDxgkrnl m;
	MockGhciHwConfig cfg;
	uint8_t edid[128];
	GhciDisplayModeDesc modes[4];
	uint32_t mode_count;
	uint32_t cursor_argb[64u * 64u];

	mode_count = 0;

	/* Initializes a mock adapter with CAP_MEM, CAP_BOOT_DISP, and CAP_DISP. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.cap_mem = 1;
	cfg.cap_boot_disp = 1;
	cfg.cap_disp = 1;
	cfg.boot_fb_active = 1;
	cfg.async_dsq_delay = 5u;

	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);
	TEST_CHECK(m.adapter.cap_disp == 1);
	TEST_CHECK(m.adapter.boot_fb_active == 1);
	TEST_CHECK(m.adapter.boot_fb_width == 1920u);
	TEST_CHECK(m.adapter.boot_fb_height == 1080u);

	/* Verifies the BAR2 boot window stays open until first OS takeover. */
	TEST_CHECK((GHCI_MMIO_READ32(m.adapter.mmio_base, GHCI_REG_MEM_WINDOW_CTRL) &
		GHCI_MEM_WINDOW_ENABLE) != 0);

	/* Verifies 64-byte scanout stride alignment enforcement. */
	TEST_CHECK(ghci_disp_validate_stride(1920u, 32u, 1920u * 4u) == STATUS_SUCCESS);
	TEST_CHECK(ghci_disp_validate_stride(1920u, 32u, 1920u * 4u + 4u) == STATUS_INVALID_PARAMETER);

	/* Reads EDID over DSQ I2C and verifies checksum validation. */
	TEST_CHECK(NT_SUCCESS(ghci_disp_read_edid(&m.adapter, 0, edid)));
	TEST_CHECK(ghci_disp_verify_edid_checksum(edid) == 1u);
	edid[10] ^= 0x55u;
	TEST_CHECK(ghci_disp_verify_edid_checksum(edid) == 0u);

	/* Enumerates fixed display modes via CMD_DISP_QUERY_MODES. */
	TEST_CHECK(NT_SUCCESS(ghci_disp_query_modes(&m.adapter, 0, modes, 4u, &mode_count)));
	TEST_CHECK(mode_count == 1u);
	TEST_CHECK(modes[0].hactive == 1920u && modes[0].vactive == 1080u);

	/* Commits a VidPn mode and verifies BOOT_DISP takeover closes BAR2. */
	TEST_CHECK(NT_SUCCESS(ghci_disp_commit_mode(&m.adapter,
						0,
						&modes[0],
						0x1000000000ULL,
						1920u * 4u,
						GHCI_FMT_B8G8R8A8_UNORM)));
	TEST_CHECK(m.hw.disp_enabled == 1u);
	TEST_CHECK(m.adapter.boot_fb_active == 0);
	TEST_CHECK((GHCI_MMIO_READ32(m.adapter.mmio_base, GHCI_REG_MEM_WINDOW_CTRL) &
		GHCI_MEM_WINDOW_ENABLE) == 0);

	/* Exercises cursor shape, cursor position, and VSync event setup. */
	memset(cursor_argb, 0xFF, sizeof(cursor_argb));
	TEST_CHECK(NT_SUCCESS(ghci_disp_set_cursor_shape(&m.adapter, 0, cursor_argb)));
	TEST_CHECK(NT_SUCCESS(ghci_disp_set_cursor_pos(&m.adapter, 0, 100, 200, 1)));
	TEST_CHECK(NT_SUCCESS(ghci_disp_control_vsync(&m.adapter, 0, 1)));
	TEST_CHECK((m.hw.disp_event_mask & GHCI_DISP_EVENT_MASK_VSYNC) != 0);

	mock_dxgkrnl_fini(&m);
	printf("test_vidpn_disp2: ALL PASSED\n");

	/* Succeeded: display and VidPn tests passed. */
	return 0;
}
