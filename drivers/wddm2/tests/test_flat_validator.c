/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Unit tests for primary-ring / flat-mode packet validation, render-pass
 * state rules, exact per-opcode framing lengths, and 64-bit address patching
 * (W-10, W-36).
 */

#include "mock_dxgkrnl.h"

#include <stdio.h>
#include <stdlib.h>

/*
 * Exercises flat-mode packet validation, exact framing lengths, render-pass
 * balance, privilege rejection, and 64-bit relocation patching.
 */
int
main(void)
{
	MockDxgkrnl m;
	MockGhciHwConfig cfg;
	/* Valid balanced render-pass stream with 64B-aligned RP desc in usable host RAM. */
	uint32_t valid_rp_buf[19] = {
		GHCI_MAKE_HEADER(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0),
		0x00100000u, 0u, 0u, 0u, 64u, 64u, 0u, 0u, 0u,
		GHCI_MAKE_HEADER(GHCI_CMD_DRAW, 5u, 0), 3u, 1u, 0u, 0u,
		GHCI_MAKE_HEADER(GHCI_CMD_END_RENDER_PASS, 1u, 0),
		GHCI_MAKE_HEADER(GHCI_CMD_NOP, 3u, 0), 0u, 0u
	};
	/* W-10: CMD_DRAW outside render pass must fail. */
	uint32_t draw_outside_rp[5] = {
		GHCI_MAKE_HEADER(GHCI_CMD_DRAW, 5u, 0), 3u, 1u, 0u, 0u
	};
	/* W-10: Unclosed render pass at end of stream must fail. */
	uint32_t unclosed_rp[10] = {
		GHCI_MAKE_HEADER(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0),
		0x00100000u, 0u, 0u, 0u, 64u, 64u, 0u, 0u, 0u
	};
	/* W-36: Malformed CMD_DRAW length (6 instead of 5) must fail. */
	uint32_t bad_draw_len[17] = {
		GHCI_MAKE_HEADER(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0),
		0x00100000u, 0u, 0u, 0u, 64u, 64u, 0u, 0u, 0u,
		GHCI_MAKE_HEADER(GHCI_CMD_DRAW, 6u, 0), 3u, 1u, 0u, 0u, 0u,
		GHCI_MAKE_HEADER(GHCI_CMD_END_RENDER_PASS, 1u, 0)
	};
	/* W-10: BLT copy inside render pass must fail. */
	uint32_t copy_in_rp[19] = {
		GHCI_MAKE_HEADER(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0),
		0x00100000u, 0u, 0u, 0u, 64u, 64u, 0u, 0u, 0u,
		GHCI_MAKE_HEADER(GHCI_CMD_COPY_BUFFER, 8u, 0),
		0x00100000u, 0u, 0x00200000u, 0u, 64u, 0u, 0u,
		GHCI_MAKE_HEADER(GHCI_CMD_END_RENDER_PASS, 1u, 0)
	};
	uint32_t zero_dw_buf[2] = {
		GHCI_MAKE_HEADER(GHCI_CMD_NOP, 0u, 0), 0u
	};
	uint32_t overrun_buf[2] = {
		GHCI_MAKE_HEADER(GHCI_CMD_DRAW, 5u, 0), 0u
	};
	static const uint32_t forbidden_ops[] = {
		GHCI_CMD_VM_MAP,
		GHCI_CMD_VM_UNMAP,
		GHCI_CMD_SESSION_OPEN,
		GHCI_CMD_SESSION_CLOSE,
		GHCI_CMD_BIND_SESSION,
		GHCI_CMD_QUERY_CAPS,
		GHCI_CMD_FAULT_LOG_SETUP,
		GHCI_CMD_VM_QUERY_PT_MEM,
		GHCI_CMD_MMU_ENABLE,
		GHCI_CMD_EXECUTE_COMMANDS,
		GHCI_CMD_FENCE,
		GHCI_CMD_WAIT_FENCE,
		GHCI_CMD_DISP_SET,
		GHCI_CMD_FLIP,
		GHCI_CMD_DISP_SET_MODE,
		GHCI_CMD_DISP_QUERY_STATE,
		GHCI_CMD_DISP_SET_CURSOR,
		GHCI_CMD_DISP_QUERY_MODES,
		GHCI_CMD_DISP_EVENT_SETUP,
		GHCI_CMD_DISP_I2C_XFER,
	};
	uint32_t i;
	uint32_t pkt[4];
	uint32_t ts_host[4];
	uint32_t ts_va[4];
	GHCI_PATCH_LOC patch;

	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mem = 1;
	cfg.cap_blt = 1;
	cfg.cap_msaa = 1;
	cfg.cap_indirect_draw = 1;
	cfg.cap_mesh_shader = 1;
	cfg.ext_cap_feature2 = GHCI_CAP2_SYNC2 | GHCI_CAP2_DRAW_INDIRECT_COUNT;
	cfg.has_custom_widths = 1;
	cfg.va_bits_enc = 2u; /* 32-bit flat */
	cfg.has_custom_mem = 1;
	cfg.host_limit = 0x80000000ULL;
	cfg.vram_base = 0x80000000ULL;
	cfg.vram_size = 0x10000000ULL;
	cfg.fw_vram_base = 0x8F000000ULL;
	cfg.fw_vram_size = 0x01000000ULL;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);

	/* W-10: NULL adapter bypass is permanently closed. */
	TEST_CHECK(ghci_validate_flat_packets(valid_rp_buf, 19u) == STATUS_INVALID_PARAMETER);
	TEST_CHECK(ghci_validate_flat_packets_ex(NULL, valid_rp_buf, 19u) == STATUS_INVALID_PARAMETER);

	/* Valid balanced stream passes; malformed framing & RP violations fail. */
	TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, valid_rp_buf, 19u) == STATUS_SUCCESS);
	TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, draw_outside_rp, 5u) == STATUS_INVALID_PARAMETER);
	TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, unclosed_rp, 10u) == STATUS_INVALID_PARAMETER);
	TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, bad_draw_len, 17u) == STATUS_INVALID_PARAMETER);
	TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, copy_in_rp, 19u) == STATUS_INVALID_PARAMETER);
	TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, zero_dw_buf, 2u) == STATUS_INVALID_PARAMETER);
	TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, overrun_buf, 2u) == STATUS_INVALID_PARAMETER);

	/* Verifies every privileged or nested-execute opcode is rejected. */
	for (i = 0; i < sizeof(forbidden_ops) / sizeof(forbidden_ops[0]); i++) {
		pkt[0] = GHCI_MAKE_HEADER(forbidden_ops[i], 4u, 0);
		pkt[1] = 0u;
		pkt[2] = 0u;
		pkt[3] = 0u;
		TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, pkt, 4u) == STATUS_PRIVILEGE_NOT_HELD);
	}

	/* Rejects CMD_WRITE_TIMESTAMP with HOST_PA, allows valid aligned host span, rejects MEM_FW_VRAM. */
	ts_host[0] = GHCI_MAKE_HEADER(GHCI_CMD_WRITE_TIMESTAMP, 4u, GHCI_TIMESTAMP_FLAG_HOST_PA);
	ts_host[1] = 0x00100000u;
	ts_host[2] = 0u;
	ts_host[3] = 0u;
	TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, ts_host, 4u) == STATUS_PRIVILEGE_NOT_HELD);

	ts_va[0] = GHCI_MAKE_HEADER(GHCI_CMD_WRITE_TIMESTAMP, 4u, 0);
	ts_va[1] = 0x00100000u;
	ts_va[2] = 0u;
	ts_va[3] = 0u;
	TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, ts_va, 4u) == STATUS_SUCCESS);

	ts_va[1] = 0x8F000000u; /* MEM_FW_VRAM */
	TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, ts_va, 4u) == STATUS_ACCESS_VIOLATION);

	/* Verifies 64-bit split physical address patching and span check. */
	patch.dword_offset = 1u;
	patch.patch_hi_offset = 2u;
	patch.alloc_phys_addr = 0x123456789ABC0000ULL;
	patch.alloc_offset = 0x1000ULL;
	patch.split_64 = 1;
	TEST_CHECK(ghci_patch_flat_buffer(ts_va, 4u, &patch, 1u) == STATUS_SUCCESS);
	TEST_CHECK(ts_va[1] == 0x9ABC1000u);
	TEST_CHECK(ts_va[2] == 0x12345678u);

	/* Overflowing alloc_phys_addr + alloc_offset must fail. */
	patch.alloc_phys_addr = UINT64_MAX - 8u;
	patch.alloc_offset = 16u;
	TEST_CHECK(ghci_patch_flat_buffer(ts_va, 4u, &patch, 1u) == STATUS_INVALID_PARAMETER);

	/* Span-checked patch rejects MEM_FW_VRAM and accepts usable VRAM. */
	patch.alloc_phys_addr = 0x8F000000ULL;
	patch.alloc_offset = 0u;
	TEST_CHECK(ghci_patch_flat_buffer_ex(&m.adapter, ts_va, 4u, &patch, 1u) == STATUS_ACCESS_VIOLATION);
	patch.alloc_phys_addr = 0x81000000ULL;
	TEST_CHECK(ghci_patch_flat_buffer_ex(&m.adapter, ts_va, 4u, &patch, 1u) == STATUS_SUCCESS);

	/*
	 * W-36 / W-49 (m08): Exhaustive per-opcode exact length table test across
	 * all 29 allowed primary-ring opcodes (valid length passes validator AND
	 * mock HW with 0 framing faults; len - 1 and len + 1 are rejected).
	 */
	{
		typedef struct {
			uint32_t op;
			uint32_t exact_dw;
			uint32_t flags;
			uint8_t in_rp;
			uint8_t has_addr_setup;
		} OpSpec;
		static const OpSpec ops[] = {
			{ GHCI_CMD_BIND_PIPELINE,       3u,  0u, 0u, 1u },
			{ GHCI_CMD_BIND_VERTEX_BUFFERS, 6u,  0u, 0u, 2u },
			{ GHCI_CMD_BIND_INDEX_BUFFER,   4u,  0u, 0u, 1u },
			{ GHCI_CMD_BIND_DESCRIPTOR_TABLE, 4u, 0u, 0u, 3u },
			{ GHCI_CMD_SET_VIEWPORT,        7u,  0u, 0u, 0u },
			{ GHCI_CMD_SET_SCISSOR,         5u,  0u, 0u, 0u },
			{ GHCI_CMD_SET_DYNAMIC_STATE,   6u,  0u, 0u, 9u },
			{ GHCI_CMD_DRAW,                5u,  0u, 1u, 0u },
			{ GHCI_CMD_DRAW_INDEXED,        6u,  0u, 1u, 0u },
			{ GHCI_CMD_DRAW_INDIRECT,       7u,  0u, 1u, 4u },
			{ GHCI_CMD_DRAW_INDIRECT,       8u,  2u, 1u, 5u },
			{ GHCI_CMD_DRAW_MESH_TASKS,     4u,  0u, 1u, 0u },
			{ GHCI_CMD_LOAD_CONST,          4u,  0u, 0u, 6u },
			{ GHCI_CMD_DISPATCH,            4u,  0u, 0u, 0u },
			{ GHCI_CMD_DISPATCH_INDIRECT,   6u,  0u, 0u, 1u },
			{ GHCI_CMD_DISPATCH_BASE,       7u,  0u, 0u, 0u },
			{ GHCI_CMD_BARRIER,             4u,  0u, 0u, 0u },
			{ GHCI_CMD_BARRIER2,           10u,  0u, 0u, 0u },
			{ GHCI_CMD_WRITE_TIMESTAMP,     4u,  0u, 0u, 1u },
			{ GHCI_CMD_BEGIN_QUERY,         4u,  0u, 0u, 1u },
			{ GHCI_CMD_END_QUERY,           4u,  0u, 0u, 1u },
			{ GHCI_CMD_WRITE_MEM,           5u,  0u, 0u, 1u },
			{ GHCI_CMD_COPY_BUFFER,         8u,  0u, 0u, 7u },
			{ GHCI_CMD_COPY_IMAGE,         11u,  0u, 0u, 7u },
			{ GHCI_CMD_BLIT,               12u,  0u, 0u, 7u },
			{ GHCI_CMD_FILL_BUFFER,         5u,  0u, 0u, 8u },
			{ GHCI_CMD_RESOLVE_IMAGE,      11u,  0u, 0u, 10u },
			{ GHCI_CMD_COPY_BUFFER_TO_IMAGE, 10u, 0u, 0u, 7u },
			{ GHCI_CMD_COPY_IMAGE_TO_BUFFER, 10u, 0u, 0u, 7u },
		};
		GHCI_DEVICE fdev;
		GHCI_CONTEXT fctx;
		uint32_t k;

		memset(&fdev, 0, sizeof(fdev));
		memset(&fctx, 0, sizeof(fctx));
		fdev.adapter = &m.adapter;
		fctx.device = &fdev;
		m.adapter.allow_unsafe_flat = 1u;

		for (k = 0; k < sizeof(ops) / sizeof(ops[0]); k++) {
			uint32_t buf[32];
			uint32_t n = 0;
			uint32_t pstart;
			uint32_t exact = ops[k].exact_dw;

			memset(buf, 0, sizeof(buf));
			if (ops[k].in_rp) {
				buf[n++] = GHCI_MAKE_HEADER(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0);
				buf[n++] = 0x00100000u; buf[n++] = 0u;
				buf[n++] = 0u; buf[n++] = 0u;
				buf[n++] = 64u; buf[n++] = 64u;
				n += 3u;
			}
			pstart = n;
			buf[n] = GHCI_MAKE_HEADER(ops[k].op, exact, ops[k].flags);
			if (ops[k].has_addr_setup == 1u) {
				buf[n + 1] = 0x00100000u;
			} else if (ops[k].has_addr_setup == 2u) {
				buf[n + 1] = (1u << 16);
				buf[n + 2] = 0x00100000u;
				buf[n + 4] = 64u;
			} else if (ops[k].has_addr_setup == 3u) {
				buf[n + 1] = 0x00100000u;
				buf[n + 3] = (1u << 16);
			} else if (ops[k].has_addr_setup == 4u) {
				buf[n + 1] = 0x00100000u;
				buf[n + 4] = 1u;
				buf[n + 5] = 16u;
			} else if (ops[k].has_addr_setup == 5u) {
				buf[n + 1] = 0x00100000u;
				buf[n + 4] = 1u;
				buf[n + 5] = 16u;
				buf[n + 6] = 0x00200000u;
			} else if (ops[k].has_addr_setup == 6u) {
				buf[n + 2] = 1u;
			} else if (ops[k].has_addr_setup == 7u) {
				buf[n + 1] = 0x00100000u;
				buf[n + 3] = 0x00200000u;
				buf[n + 5] = 64u;
			} else if (ops[k].has_addr_setup == 8u) {
				buf[n + 1] = 0x00100000u;
				buf[n + 3] = 64u;
			} else if (ops[k].has_addr_setup == 9u) {
				buf[n + 1] = 0x02u; /* BLEND_CONSTANTS */
			} else if (ops[k].has_addr_setup == 10u) {
				buf[n + 1] = 0x00100000u;
				buf[n + 3] = 0x00200000u;
				buf[n + 5] = 64u;
				buf[n + 10] = (1u << 10); /* 2x MSAA */
			}
			n += exact;
			if (ops[k].in_rp)
				buf[n++] = GHCI_MAKE_HEADER(GHCI_CMD_END_RENDER_PASS, 1u, 0);

			TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, buf, n) == STATUS_SUCCESS);
			TEST_CHECK(ghci_submit_flat(&fctx, buf, n, 0, k + 1u) == STATUS_SUCCESS);
			TEST_CHECK(m.hw.framing_fault_seen == 0u);

			/* len - 1 must fail validation */
			if (exact > 1u) {
				uint32_t bad[32];
				uint32_t bn = n - 1u;
				memcpy(bad, buf, sizeof(bad));
				bad[pstart] = GHCI_MAKE_HEADER(ops[k].op, exact - 1u, ops[k].flags);
				if (ops[k].in_rp)
					bad[bn - 1u] = GHCI_MAKE_HEADER(GHCI_CMD_END_RENDER_PASS, 1u, 0);
				TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, bad, bn) != STATUS_SUCCESS);
			}
			/* len + 1 must fail validation */
			{
				uint32_t bad[32];
				uint32_t bn = n + 1u;
				memset(bad, 0, sizeof(bad));
				memcpy(bad, buf, (size_t)(pstart + exact) * sizeof(uint32_t));
				bad[pstart] = GHCI_MAKE_HEADER(ops[k].op, exact + 1u, ops[k].flags);
				if (ops[k].in_rp)
					bad[bn - 1u] = GHCI_MAKE_HEADER(GHCI_CMD_END_RENDER_PASS, 1u, 0);
				TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, bad, bn) != STATUS_SUCCESS);
			}
		}
	}

	/* W-10 + S-8: Verify NUM_SU == 0 rejects draw/dispatch, CAP_BLT == 0 without CPFW rejects BLT,
	 * and CAP_BLT == 0 WITH CPFW allows SW-emulated 0x40..0x43, 0x45..0x46. */
	{
		MockDxgkrnl m_nosu;
		MockGhciHwConfig cfg2;
		uint32_t copy_pkt[8] = {
			GHCI_MAKE_HEADER(GHCI_CMD_COPY_BUFFER, 8u, 0),
			0x00100000u, 0u, 0x00200000u, 0u, 64u, 0u, 0u
		};

		memset(&cfg2, 0, sizeof(cfg2));
		cfg2.ghci_minor = 1;
		cfg2.cap_mem = 0;
		cfg2.cap_blt = 0;
		cfg2.cap_boot_cpfw = 0;
		cfg2.force_zero_su = 1;
		TEST_CHECK(mock_dxgkrnl_init(&m_nosu, &cfg2) == 0);
		TEST_CHECK(ghci_validate_flat_packets_ex(&m_nosu.adapter, valid_rp_buf, 19u) == STATUS_PRIVILEGE_NOT_HELD);
		TEST_CHECK(ghci_validate_flat_packets_ex(&m_nosu.adapter, copy_pkt, 8u) == STATUS_PRIVILEGE_NOT_HELD);
		mock_dxgkrnl_fini(&m_nosu);

		cfg2.cap_boot_cpfw = 1;
		TEST_CHECK(mock_dxgkrnl_init(&m_nosu, &cfg2) == 0);
		TEST_CHECK(ghci_validate_flat_packets_ex(&m_nosu.adapter, copy_pkt, 8u) == STATUS_SUCCESS);
		mock_dxgkrnl_fini(&m_nosu);
	}

	mock_dxgkrnl_fini(&m);
	printf("test_flat_validator: ALL PASSED\n");
	return 0;
}
