/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Host unit test for include/ghci_regs.h and include/ghci_cmd.h.
 * Compiles as both C (C99/C11) and C++ (C++11/C++17) in 32-bit and 64-bit.
 */

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#ifdef TEST_ORDER_CMD_FIRST
#include "ghci_cmd.h"
#include "ghci_regs.h"
#else
#include "ghci_regs.h"
#include "ghci_cmd.h"
#endif

static unsigned g_checks = 0u;
static unsigned g_failures = 0u;

#define CHECK_EQ(got, exp, msg) do { \
	unsigned long long _g = (unsigned long long)(got); \
	unsigned long long _e = (unsigned long long)(exp); \
	g_checks++; \
	if (_g != _e) { \
		fprintf(stderr, "FAIL %s:%d (%s): got 0x%llx, expected 0x%llx\n", \
			__FILE__, __LINE__, (msg), _g, _e); \
		g_failures++; \
	} \
} while (0)

#define CHECK_EQ_I32(got, exp, msg) do { \
	int32_t _g = (int32_t)(got); \
	int32_t _e = (int32_t)(exp); \
	g_checks++; \
	if (_g != _e) { \
		fprintf(stderr, "FAIL %s:%d (%s): got %d, expected %d\n", \
			__FILE__, __LINE__, (msg), (int)_g, (int)_e); \
		g_failures++; \
	} \
} while (0)

static uint32_t
expected_minor0_baseline(uint32_t boot_caps, uint32_t dev_caps)
{
	uint32_t base = 0u;
	uint32_t num_su = GHCI_DEV_CAP_NUM_SU(dev_caps);
	uint32_t va_bits = 30u + GHCI_BOOT_CAP_VA_BITS(boot_caps);

	if ((dev_caps & GHCI_DEV_CAP_INDIRECT_DRAW) != 0u)
		base |= GHCI_CAP2_DRAW_INDIRECT_COUNT;
	if (num_su > 0u && va_bits > 32u)
		base |= GHCI_CAP2_BUFFER_DEVICE_ADDRESS;
	if (num_su > 0u) {
		base |= GHCI_CAP2_MIRROR_CLAMP_TO_EDGE |
			GHCI_CAP2_SEPARATE_DS_LAYOUTS |
			GHCI_CAP2_SHADER_TERMINATE_INVOCATION |
			GHCI_CAP2_SHADER_DEMOTE_HELPER |
			GHCI_CAP2_SUBGROUP_SIZE_CONTROL;
	}
	return base;
}

static void
test_effective_cap2(void)
{
	static const uint32_t va_encs[3] = { 0u, 2u, 10u }; /* 30b, 32b, 40b */
	static const uint32_t minors[3] = { 0u, 1u, 2u };
	const uint32_t pt_mask = (1u << 27) | (1u << 28) | (1u << 29) | (1u << 30);
	unsigned mi, su, vi, ind, b, combo;

	CHECK_EQ(GHCI_CAP2_LOAD_CONST_BUFFER, (1u << 27), "CAP2 bit 27");
	CHECK_EQ(GHCI_CAP2_CONST_BASE, (1u << 28), "CAP2 bit 28");
	CHECK_EQ(GHCI_CAP2_DISP_UNDERLAY, (1u << 29), "CAP2 bit 29");
	CHECK_EQ(GHCI_CAP2_DISP_CURSOR_MONO, (1u << 30), "CAP2 bit 30");
	CHECK_EQ(GHCI_CAP2_MINOR0_PASSTHROUGH_MASK, pt_mask, "passthrough mask");

	for (mi = 0u; mi < 3u; mi++) {
		uint32_t version = (GHCI_VERSION_MAJOR << 16) | minors[mi];
		for (su = 0u; su < 2u; su++) {
			for (vi = 0u; vi < 3u; vi++) {
				uint32_t boot_caps = va_encs[vi] << GHCI_BOOT_CAP_VA_BITS_SHIFT;
				for (ind = 0u; ind < 2u; ind++) {
					uint32_t dev_caps = (su << 16) |
						(ind ? GHCI_DEV_CAP_INDIRECT_DRAW : 0u);
					uint32_t base = expected_minor0_baseline(boot_caps, dev_caps);

					/* Zero and all-ones raw_word18 */
					{
						uint32_t got0 = ghci_v11_effective_cap2(version, boot_caps, dev_caps, 0u);
						uint32_t exp0 = (minors[mi] == 0u) ? base : 0u;
						uint32_t gotf = ghci_v11_effective_cap2(version, boot_caps, dev_caps, 0xFFFFFFFFu);
						uint32_t expf = (minors[mi] == 0u) ? (base | pt_mask) : 0xFFFFFFFFu;
						CHECK_EQ(got0, exp0, "effective_cap2 raw=0");
						CHECK_EQ(gotf, expf, "effective_cap2 raw=0xFFFFFFFF");
					}

					/* Single-bit sweep across all 32 bits */
					for (b = 0u; b < 32u; b++) {
						uint32_t raw = (1u << b);
						uint32_t got = ghci_v11_effective_cap2(version, boot_caps, dev_caps, raw);
						uint32_t exp = (minors[mi] == 0u)
							? (base | (raw & pt_mask))
							: raw;
						CHECK_EQ(got, exp, "effective_cap2 single-bit");
					}

					/* All 16 combinations of bits [30:27], clean and with noise in all other bits */
					for (combo = 0u; combo < 16u; combo++) {
						uint32_t raw_clean = combo << 27;
						uint32_t raw_noisy = raw_clean | ~pt_mask;
						uint32_t got_clean = ghci_v11_effective_cap2(version, boot_caps, dev_caps, raw_clean);
						uint32_t got_noisy = ghci_v11_effective_cap2(version, boot_caps, dev_caps, raw_noisy);
						uint32_t exp_clean = (minors[mi] == 0u)
							? (base | raw_clean)
							: raw_clean;
						uint32_t exp_noisy = (minors[mi] == 0u)
							? (base | raw_clean)
							: raw_noisy;
						CHECK_EQ(got_clean, exp_clean, "effective_cap2 combo clean");
						CHECK_EQ(got_noisy, exp_noisy, "effective_cap2 combo noisy");
					}
				}
			}
		}
	}
}

static void
test_commit_helpers(void)
{
	/* primary_format pack/unpack */
	{
		static const uint32_t fmts[4] = {
			0x00u, GHCI_FMT_R8G8B8A8_UNORM, GHCI_FMT_B8G8R8A8_UNORM, 0xFFu
		};
		static const uint32_t alphas[4] = { 0u, 1u, 2u, 0x100u };
		unsigned fi, ai;

		for (fi = 0u; fi < 4u; fi++) {
			for (ai = 0u; ai < 4u; ai++) {
				uint32_t w = GHCI_COMMIT_PRIMARY_FORMAT_PACK(fmts[fi], alphas[ai]);
				uint32_t exp_a = alphas[ai] ? 1u : 0u;
				CHECK_EQ(w & ~GHCI_COMMIT_PRIMARY_FORMAT_VALID_MASK, 0u, "primary_format reserved 0");
				CHECK_EQ(GHCI_COMMIT_PRIMARY_FORMAT_ID(w), fmts[fi], "primary_format id");
				CHECK_EQ(GHCI_COMMIT_PRIMARY_FORMAT_ALPHA(w), exp_a, "primary_format alpha");
			}
		}
	}

	/* video_format pack/unpack: all combinations of matrix/range/siting/layout */
	{
		uint32_t mat, fr, cx, cy, lay, fmt;

		for (mat = 0u; mat < 4u; mat++) {
			for (fr = 0u; fr < 2u; fr++) {
				for (cx = 0u; cx < 2u; cx++) {
					for (cy = 0u; cy < 2u; cy++) {
						for (lay = 0u; lay < 16u; lay++) {
							uint32_t w = GHCI_VIDEO_FORMAT_PACK(
								GHCI_FMT_G8_B8R8_2PLANE_420_UNORM,
								mat, fr, cx, cy, lay);
							CHECK_EQ(w & ~GHCI_VIDEO_FMT_VALID_MASK, 0u, "video_format reserved 0");
							CHECK_EQ(GHCI_VIDEO_FORMAT_ID(w), GHCI_FMT_G8_B8R8_2PLANE_420_UNORM, "video_format id");
							CHECK_EQ(GHCI_VIDEO_FORMAT_MATRIX(w), mat, "video_format matrix");
							CHECK_EQ(GHCI_VIDEO_FORMAT_FULL_RANGE(w), fr, "video_format full_range");
							CHECK_EQ(GHCI_VIDEO_FORMAT_CHROMA_X_CENTRE(w), cx, "video_format chroma_x");
							CHECK_EQ(GHCI_VIDEO_FORMAT_CHROMA_Y_TOP(w), cy, "video_format chroma_y");
							CHECK_EQ(GHCI_VIDEO_FORMAT_LAYOUT(w), lay, "video_format layout");
						}
					}
				}
			}
		}
		for (fmt = 0u; fmt <= 0xFFu; fmt++) {
			uint32_t w = GHCI_VIDEO_FORMAT_PACK(fmt, GHCI_VIDEO_MATRIX_BT709, 1u, 1u, 1u, 0u);
			CHECK_EQ(GHCI_VIDEO_FORMAT_ID(w), fmt, "video_format id sweep");
		}
	}

	/* src_pos / src_size / dst_size unsigned 16-bit pair helpers */
	{
		static const uint16_t vals[5] = { 0u, 1u, 2u, 640u, 65535u };
		unsigned i, j;

		for (i = 0u; i < 5u; i++) {
			for (j = 0u; j < 5u; j++) {
				uint32_t sp = GHCI_COMMIT_SRC_POS_PACK(vals[i], vals[j]);
				uint32_t ss = GHCI_COMMIT_SRC_SIZE_PACK(vals[i], vals[j]);
				uint32_t ds = GHCI_COMMIT_DST_SIZE_PACK(vals[i], vals[j]);
				CHECK_EQ(GHCI_COMMIT_SRC_POS_X(sp), vals[i], "src_pos x");
				CHECK_EQ(GHCI_COMMIT_SRC_POS_Y(sp), vals[j], "src_pos y");
				CHECK_EQ(GHCI_COMMIT_SRC_SIZE_W(ss), vals[i], "src_size w");
				CHECK_EQ(GHCI_COMMIT_SRC_SIZE_H(ss), vals[j], "src_size h");
				CHECK_EQ(GHCI_COMMIT_DST_SIZE_W(ds), vals[i], "dst_size w");
				CHECK_EQ(GHCI_COMMIT_DST_SIZE_H(ds), vals[j], "dst_size h");
			}
		}
	}

	/* dst_pos signed int16_t pair helpers */
	{
		static const int16_t svals[7] = {
			(int16_t)-32768, (int16_t)-640, (int16_t)-1, 0, 1, 640, 32767
		};
		unsigned i, j;

		for (i = 0u; i < 7u; i++) {
			for (j = 0u; j < 7u; j++) {
				uint32_t dp = GHCI_COMMIT_DST_POS_PACK(svals[i], svals[j]);
				CHECK_EQ_I32(GHCI_COMMIT_DST_POS_X(dp), svals[i], "dst_pos x");
				CHECK_EQ_I32(GHCI_COMMIT_DST_POS_Y(dp), svals[j], "dst_pos y");
			}
		}
	}
}

static void
test_struct_layouts(void)
{
	CHECK_EQ(sizeof(GhciDisplayPlaneCaps), 64u, "sizeof(GhciDisplayPlaneCaps)");
	CHECK_EQ(offsetof(GhciDisplayPlaneCaps, struct_bytes), 0x00u, "PlaneCaps.struct_bytes");
	CHECK_EQ(offsetof(GhciDisplayPlaneCaps, plane_flags), 0x04u, "PlaneCaps.plane_flags");
	CHECK_EQ(offsetof(GhciDisplayPlaneCaps, max_src_w), 0x08u, "PlaneCaps.max_src_w");
	CHECK_EQ(offsetof(GhciDisplayPlaneCaps, max_src_h), 0x0Au, "PlaneCaps.max_src_h");
	CHECK_EQ(offsetof(GhciDisplayPlaneCaps, max_dst_w), 0x0Cu, "PlaneCaps.max_dst_w");
	CHECK_EQ(offsetof(GhciDisplayPlaneCaps, max_dst_h), 0x0Eu, "PlaneCaps.max_dst_h");
	CHECK_EQ(offsetof(GhciDisplayPlaneCaps, max_up_q8), 0x10u, "PlaneCaps.max_up_q8");
	CHECK_EQ(offsetof(GhciDisplayPlaneCaps, max_down_q8), 0x12u, "PlaneCaps.max_down_q8");
	CHECK_EQ(offsetof(GhciDisplayPlaneCaps, scale_clock_khz), 0x14u, "PlaneCaps.scale_clock_khz");
	CHECK_EQ(offsetof(GhciDisplayPlaneCaps, max_fetch_vram_mib_s), 0x18u, "PlaneCaps.max_fetch_vram_mib_s");
	CHECK_EQ(offsetof(GhciDisplayPlaneCaps, max_fetch_host_mib_s), 0x1Cu, "PlaneCaps.max_fetch_host_mib_s");
	CHECK_EQ(offsetof(GhciDisplayPlaneCaps, formats), 0x20u, "PlaneCaps.formats");
	CHECK_EQ(offsetof(GhciDisplayPlaneCaps, colour_flags), 0x28u, "PlaneCaps.colour_flags");
	CHECK_EQ(offsetof(GhciDisplayPlaneCaps, layout_flags), 0x2Cu, "PlaneCaps.layout_flags");
	CHECK_EQ(offsetof(GhciDisplayPlaneCaps, reserved), 0x30u, "PlaneCaps.reserved");

	CHECK_EQ(sizeof(GhciDisplayState), 192u, "sizeof(GhciDisplayState)");
	CHECK_EQ(offsetof(GhciDisplayState, struct_bytes), 0x00u, "State.struct_bytes");
	CHECK_EQ(offsetof(GhciDisplayState, reserved0), 0x04u, "State.reserved0");
	CHECK_EQ(offsetof(GhciDisplayState, state_flags), 0x06u, "State.state_flags");
	CHECK_EQ(offsetof(GhciDisplayState, display_id), 0x08u, "State.display_id");
	CHECK_EQ(offsetof(GhciDisplayState, scanout_format), 0x0Cu, "State.scanout_format");
	CHECK_EQ(offsetof(GhciDisplayState, dc_id), 0x0Du, "State.dc_id");
	CHECK_EQ(offsetof(GhciDisplayState, event_status), 0x0Eu, "State.event_status");
	CHECK_EQ(offsetof(GhciDisplayState, frame_count), 0x10u, "State.frame_count");
	CHECK_EQ(offsetof(GhciDisplayState, current_line), 0x14u, "State.current_line");
	CHECK_EQ(offsetof(GhciDisplayState, reserved1), 0x16u, "State.reserved1");
	CHECK_EQ(offsetof(GhciDisplayState, last_flip_cookie_primary), 0x18u, "State.last_flip_cookie_primary");
	CHECK_EQ(offsetof(GhciDisplayState, last_flip_cookie_cursor), 0x1Cu, "State.last_flip_cookie_cursor");
	CHECK_EQ(offsetof(GhciDisplayState, active_fb_base), 0x20u, "State.active_fb_base");
	CHECK_EQ(offsetof(GhciDisplayState, active_fb_stride_bytes), 0x28u, "State.active_fb_stride_bytes");
	CHECK_EQ(offsetof(GhciDisplayState, cursor_pos), 0x2Cu, "State.cursor_pos");
	CHECK_EQ(offsetof(GhciDisplayState, last_event_seq), 0x30u, "State.last_event_seq");
	CHECK_EQ(offsetof(GhciDisplayState, snapshot_timestamp), 0x38u, "State.snapshot_timestamp");
	CHECK_EQ(offsetof(GhciDisplayState, active_mode), 0x40u, "State.active_mode");
	CHECK_EQ(offsetof(GhciDisplayState, luma_base), 0x80u, "State.luma_base");
	CHECK_EQ(offsetof(GhciDisplayState, chroma_base), 0x88u, "State.chroma_base");
	CHECK_EQ(offsetof(GhciDisplayState, luma_stride_bytes), 0x90u, "State.luma_stride_bytes");
	CHECK_EQ(offsetof(GhciDisplayState, chroma_stride_bytes), 0x94u, "State.chroma_stride_bytes");
	CHECK_EQ(offsetof(GhciDisplayState, video_format), 0x98u, "State.video_format");
	CHECK_EQ(offsetof(GhciDisplayState, src_pos), 0x9Cu, "State.src_pos");
	CHECK_EQ(offsetof(GhciDisplayState, src_size), 0xA0u, "State.src_size");
	CHECK_EQ(offsetof(GhciDisplayState, dst_pos), 0xA4u, "State.dst_pos");
	CHECK_EQ(offsetof(GhciDisplayState, dst_size), 0xA8u, "State.dst_size");
	CHECK_EQ(offsetof(GhciDisplayState, reserved2), 0xACu, "State.reserved2");

	CHECK_EQ(sizeof(GhciCmdDispCommit), 96u, "sizeof(GhciCmdDispCommit)");
	CHECK_EQ(sizeof(GhciCmdDispQueryPlanes), 36u, "sizeof(GhciCmdDispQueryPlanes)");
}

int
main(void)
{
	test_effective_cap2();
	test_commit_helpers();
	test_struct_layouts();

	if (g_failures != 0u) {
		fprintf(stderr, "FAIL test_ghci_headers: %u/%u checks failed (ptr=%uB)\n",
			g_failures, g_checks, (unsigned)sizeof(void *));
		return 1;
	}
	printf("PASS test_ghci_headers: %u checks (ptr=%uB)\n",
	       g_checks, (unsigned)sizeof(void *));
	return 0;
}
