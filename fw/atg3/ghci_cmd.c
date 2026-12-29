/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * ghci_cmd.c: GHCI 1.0 Structured Command Parser and Immutable PSO Dispatcher.
 */

#include "fw.h"
#include "hw.h"
#include "ghci_cmd.h"
#include "ghci_v003.h"
#include "ghci_packets.h"
#include "ghci_regs.h"
#include "atg1_regs.h"

/*
 * The count of session binds the firmware has issued, in the units of
 * HW_BIND_EPOCH; valid once bind_epoch_known is set.  The hardware counter
 * moves when the sequencer executes the bind's SESSION µop, which may be
 * later than the firmware's emit, and only the board reset sets it back.
 */
static uint32_t last_bind_epoch = 0u;
static uint32_t bind_epoch_known = 0u;
static uint32_t mmu_enabled = 0u;
static uint32_t in_render_pass = 0u;
static uint32_t bound_session_dropped = 0u;
static uint32_t bound_session_id = 0u;
static uint64_t fault_log_next_seq = 1u;
static uint64_t fault_log_setup_seq = 1u;
static uint64_t fault_log_ring_pa;
static uint32_t fault_log_capacity;
static uint32_t fault_log_enabled;
static uint64_t bound_index_base = 0ull;
static uint32_t bound_index_format = 0u;
static uint64_t bound_vb_va[16];
static uint32_t bound_vb_size[16];
static uint32_t bound_vb_stride[16];
static uint32_t bound_pso_attributes[16];
static uint32_t bound_pso_strides = 0u;
static uint32_t bound_ds_fmt_bits = (1u << 5);
static uint32_t bound_ds_state = 0u;
static uint32_t bound_raster_state = 0u;
static uint32_t bound_stencil_front = 0x00FFFF00u;
static uint32_t bound_stencil_back = 0x00FFFF00u;
static uint32_t bound_write_mask0 = 0u;
static uint32_t bound_write_mask1 = 0u;
static uint32_t bound_topology = 0u;
static uint32_t bound_rop_ctrl = (1u << 1);
static uint32_t bound_ms_flags = 0u;
static uint32_t bound_rp_ms_mode = 0u;
static uint32_t bound_sample_mask = 0xFu;
static uint64_t bound_rp_resolve_va = 0u;
static uint32_t bound_rp_resolve_pitch = 0u;
static uint32_t bound_rp_resolve_fmt = 0u;
static uint32_t bound_rp_resolve_mode = 0u;
static uint32_t bound_rp_width = 0u;
static uint32_t bound_rp_height = 0u;
static uint32_t bound_rp_off_x = 0u;
static uint32_t bound_rp_off_y = 0u;
static uint32_t bound_rp_ext_w = 0u;
static uint32_t bound_rp_ext_h = 0u;
static uint32_t bound_rp_samples = 1u;
static uint64_t bound_rp_src_va = 0u;
static uint32_t bound_rp_src_pitch = 0u;
static uint32_t bound_rp_layers = 1u;
static uint32_t bound_rp_view_mask = 0u;
static uint32_t bound_rp_color_stride[8];
static uint32_t bound_rp_ds_stride = 0u;
static uint32_t bound_rp_resolve_stride = 0u;
static uint32_t bound_rp_ds_resolve_stride = 0u;
static uint64_t bound_rp_ds_va = 0ull;
static uint32_t bound_rp_ds_pitch = 0u;
static uint32_t bound_rp_ds_fmt = 0u;
static uint64_t bound_rp_ds_rsv_va = 0ull;
static uint32_t bound_rp_ds_rsv_pitch = 0u;
static uint32_t bound_rp_ds_rsv_fmt = 0u;
static uint32_t bound_rp_ds_rsv_modes = 0u;

/* GHCI 1.1 dynamic / extended pipeline & query state shadows */
static uint32_t bound_depth_bounds_en = 0u;
static uint32_t bound_depth_bounds_min = 0u;
static uint32_t bound_depth_bounds_max = 0x3F800000u;
static uint32_t bound_stencil_ops_front = 0u;
static uint32_t bound_stencil_ops_back = 0u;
static uint32_t bound_adj_topology = 0u;
static uint32_t bound_prim_restart = 0u;
static uint32_t bound_early_z = 0u;
static uint32_t bound_active_vp_cnt = 1u;
static uint32_t bound_active_sc_cnt = 1u;
static uint64_t bound_ycbcr_va = 0ull;

/* Active occlusion query & multiview accumulation */
static uint32_t query_active = 0u;
static uint64_t query_pool_va = 0ull;
static uint32_t query_idx = 0u;
static uint32_t query_flags = 0u;
static uint32_t query_mv_used = 0u;
static uint32_t query_mv_count = 0u;
static uint64_t query_mv_accum[32];

/* Track client sessions that have already emitted a fault record (<= 1 record per session) */
#define GHCI_FAULT_REPORTED_SLOTS 32u
static uint16_t fault_reported_sids[GHCI_FAULT_REPORTED_SLOTS];

static uint32_t bound_cs_lds_bytes = 0u;
static uint32_t bound_ms_lds_bytes = 0u;
static uint32_t bound_cs_wg_size = 0u;
static uint32_t bound_ms_wg_size = 0u;
static uint64_t bound_cs_va = 0ull;
static uint32_t bound_cs_limits = 0u;
static uint64_t bound_ms_va = 0ull;
static uint32_t bound_ms_limits = 0u;
static uint64_t bound_fs_va = 0ull;

static uint32_t sec_hdr_active = 0u;
static uint32_t sec_hdr_val = 0u;
static uint64_t sec_fault_va_r = 0ull;
static uint32_t sec_fault_va_valid_r = 0u;

uint64_t
ghci_sec_fault_va(void)
{
	return sec_fault_va_r;
}

uint32_t
ghci_sec_fault_va_valid(void)
{
	return sec_fault_va_valid_r;
}

void
ghci_fault_va_set(uint64_t va)
{
	sec_fault_va_r = va;
	sec_fault_va_valid_r = 1u;
}

void
ghci_fault_va_clear(void)
{
	sec_fault_va_r = 0ull;
	sec_fault_va_valid_r = 0u;
}

static uint32_t
ghci_hdr_flags(void)
{
	return sec_hdr_active ? ((sec_hdr_val >> 16) & 0xFFFFu) :
		((hw_read(HW_PKT_HDR) >> 16) & 0xFFFFu);
}

static int
ghci_check_pkt(
	struct fw_command *command,
	uint32_t expected_total_dwords,
	uint32_t allowed_flags)
{
	if (command->reader->error) {
		command->status = FW_VK_ERROR_FORMAT_NOT_SUPPORTED;
		return 0;
	}
	{
		uint32_t actual_dwords = sec_hdr_active ?
			(GHCI_HEADER_DWORDS(sec_hdr_val) - 1u) :
			hw_read(HW_PKT_DWORDS);
		if (actual_dwords != (expected_total_dwords - 1u)) {
			command->status = FW_VK_ERROR_FORMAT_NOT_SUPPORTED;
			return 0;
		}
		if ((ghci_hdr_flags() & ~allowed_flags) != 0u) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return 0;
		}
	}
	return 1;
}

static uint32_t ghci_pa_valid(uint64_t pa, uint64_t bytes);
static uint32_t ghci_pt_pa_valid(uint64_t pa, uint64_t bytes);
static int ghci_sw_resolve_access(uint64_t va, uint32_t bytes, int write, uint64_t *pa_out, uint32_t *dflags_out);
static uint64_t ghci_img_addr(uint64_t base, uint32_t pitch, uint32_t x, uint32_t y, uint32_t tb, uint32_t tiled);
static int ghci_sw_blit(
	uint64_t src_va, uint64_t dst_va, uint32_t src_pitch, uint32_t dst_pitch,
	uint32_t sx0, uint32_t sy0, uint32_t sx1, uint32_t sy1,
	uint32_t dx0, uint32_t dy0, uint32_t dx1, uint32_t dy1,
	uint32_t src_fmt, uint32_t dst_fmt,
	uint32_t lin_flt, uint32_t src_tiled, uint32_t dst_tiled);

static int ghci_rp_fill_rect(
	uint32_t tag, uint64_t dst_va, uint32_t pitch, uint32_t tb,
	uint32_t samples, const uint32_t *rect, const uint32_t *raw, uint32_t keep);

static int
ghci_has_blt(void)
{
	return ((hw_read(HW_DEVICE_CAPS) & GHCI_CAP_BLT) != 0u) &&
	       ((hw_read(HW_UNITS) & (1u << 1)) != 0u);
}

static int
ghci_require_gfx(
	struct fw_command *command)
{
	if ((hw_read(HW_UNITS) & 0x5Cu) != 0x5Cu) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return 0;
	}
	return 1;
}

static uint32_t
ghci_cap_word(
	uint32_t idx)
{
	hw_write(HW_CAPS_IDX, idx);
	return hw_read(HW_CAPS_DATA);
}

static int
ghci_is_v11(void)
{
	return (ghci_cap_word(GHCI_CAP_W_BLOCK_INFO) & 0xFFFFu) >= 2u;
}

static uint32_t
ghci_ext_cap_feature(void)
{
	return ghci_cap_word(GHCI_CAP_W_EXT_CAP_FEATURE);
}

static uint32_t
ghci_ext_cap_feature2(void)
{
	return ghci_is_v11() ? ghci_cap_word(GHCI_CAP_W_EXT_CAP_FEATURE2) : 0u;
}

/*
 * Whether the format table lets fmt be a depth/stencil attachment
 * (LINEAR.DEPTH_STENCIL of FMT[fmt]).  A device without a format table, which
 * reads 0 for R8G8B8A8_UNORM, leaves the other rules to decide.
 */
static int
ghci_ds_format_ok(
	uint32_t fmt)
{
	if (ghci_cap_word(GHCI_CAP_W_FMT_BASE + 0x20u) == 0u)
		return 1;
	return (ghci_cap_word(GHCI_CAP_W_FMT_BASE + fmt) & (1u << 13)) != 0u;
}

static uint32_t
ghci_max_viewports(void)
{
	uint32_t v;
	if (!ghci_is_v11())
		return 1u;
	v = ((ghci_cap_word(GHCI_CAP_W_FMT_LIMITS) >> 4) & 0xFu) + 1u;
	return (v > 16u) ? 16u : v;
}

static uint32_t
ghci_max_fb_layers(void)
{
	if (!ghci_is_v11())
		return 1u;
	return ((ghci_cap_word(GHCI_CAP_W_TEX_LIMITS_3D) >> 16) & 0xFFFu) + 1u;
}

static uint32_t
ghci_fmt_count(void)
{
	uint32_t c = ghci_cap_word(GHCI_CAP_W_FMT_COUNT);
	return (c != 0u) ? c : 160u;
}

struct ghci_fmt_desc {
	uint8_t bytes;
	uint8_t comps;
	uint8_t max_bpc;
	uint8_t is_int;
	uint8_t is_ds;
	uint8_t is_blk;
	uint8_t bw;
	uint8_t bh;
	uint8_t is_ycbcr;
};

static const uint8_t astc_blk_dims[14][2] = {
	{ 4u,  4u }, { 5u,  4u }, { 5u,  5u }, { 6u,  5u },
	{ 6u,  6u }, { 8u,  5u }, { 8u,  6u }, { 8u,  8u },
	{ 10u, 5u }, { 10u, 6u }, { 10u, 8u }, { 10u, 10u },
	{ 12u, 10u }, { 12u, 12u }
};

static int
ghci_fmt_info(
	uint32_t fmt,
	struct ghci_fmt_desc *out)
{
	out->bytes = 4u;
	out->comps = 4u;
	out->max_bpc = 8u;
	out->is_int = 0u;
	out->is_ds = 0u;
	out->is_blk = 0u;
	out->bw = 1u;
	out->bh = 1u;
	out->is_ycbcr = 0u;
	if (fmt >= GHCI_FMT_ASTC_FIRST && fmt <= GHCI_FMT_ASTC_LDR_LAST) {
		uint32_t idx = (fmt - GHCI_FMT_ASTC_FIRST) >> 1;
		out->bytes = 16u;
		out->comps = 4u;
		out->max_bpc = 8u;
		out->is_blk = 1u;
		out->bw = astc_blk_dims[idx][0];
		out->bh = astc_blk_dims[idx][1];
		return 1;
	}
	if (fmt >= GHCI_FMT_ASTC_HDR_FIRST && fmt <= GHCI_FMT_ASTC_HDR_LAST) {
		uint32_t idx = fmt - GHCI_FMT_ASTC_HDR_FIRST;
		out->bytes = 16u;
		out->comps = 4u;
		out->max_bpc = 16u;
		out->is_blk = 1u;
		out->bw = astc_blk_dims[idx][0];
		out->bh = astc_blk_dims[idx][1];
		return 1;
	}
	if (fmt >= GHCI_FMT_YCBCR_FIRST && fmt <= GHCI_FMT_YCBCR_LAST) {
		out->is_ycbcr = 1u;
		out->comps = 3u;
		out->max_bpc = 8u;
		if (fmt <= 0xD1u) {
			out->bytes = 4u;
			out->bw = 2u;
			out->bh = 1u;
		} else {
			out->bytes = 1u;
		}
		return 1;
	}
	switch (fmt) {
	case 0x01u: case 0x02u: case 0x03u:
		out->bytes = 2u; out->comps = 4u; out->max_bpc = 6u; return 1;
	case 0x04u: case 0x05u:
		out->bytes = 4u; out->comps = 4u; out->max_bpc = 10u; out->is_int = (fmt == 0x05u); return 1;
	case 0x06u: case 0x07u:
		out->bytes = 4u; out->comps = 3u; out->max_bpc = 11u; return 1;
	case 0x10u: case 0x11u: case 0x12u: case 0x13u:
		out->bytes = 1u; out->comps = 1u; out->max_bpc = 8u; out->is_int = (fmt >= 0x12u); return 1;
	case 0x18u: case 0x19u: case 0x1Au: case 0x1Bu:
		out->bytes = 2u; out->comps = 2u; out->max_bpc = 8u; out->is_int = (fmt >= 0x1Au); return 1;
	case 0x20u: case 0x21u: case 0x22u: case 0x23u: case 0x24u: case 0x28u: case 0x2Cu:
		out->bytes = 4u; out->comps = 4u; out->max_bpc = 8u; out->is_int = (fmt == 0x22u || fmt == 0x23u); return 1;
	case 0x30u: case 0x31u: case 0x32u: case 0x33u: case 0x34u:
		out->bytes = 2u; out->comps = 1u; out->max_bpc = 16u; out->is_int = (fmt == 0x32u || fmt == 0x33u); return 1;
	case 0x38u: case 0x39u: case 0x3Au: case 0x3Bu: case 0x3Cu:
		out->bytes = 4u; out->comps = 2u; out->max_bpc = 16u; out->is_int = (fmt == 0x3Au || fmt == 0x3Bu); return 1;
	case 0x40u: case 0x41u: case 0x42u: case 0x43u: case 0x44u:
		out->bytes = 8u; out->comps = 4u; out->max_bpc = 16u; out->is_int = (fmt == 0x42u || fmt == 0x43u); return 1;
	case 0x52u: case 0x53u: case 0x54u:
		out->bytes = 4u; out->comps = 1u; out->max_bpc = 32u; out->is_int = (fmt == 0x52u || fmt == 0x53u); return 1;
	case 0x5Au: case 0x5Bu: case 0x5Cu:
		out->bytes = 8u; out->comps = 2u; out->max_bpc = 32u; out->is_int = (fmt == 0x5Au || fmt == 0x5Bu); return 1;
	case 0x62u: case 0x63u: case 0x64u:
		out->bytes = 12u; out->comps = 3u; out->max_bpc = 32u; out->is_int = (fmt == 0x62u || fmt == 0x63u); return 1;
	case 0x6Au: case 0x6Bu: case 0x6Cu:
		out->bytes = 16u; out->comps = 4u; out->max_bpc = 32u; out->is_int = (fmt == 0x6Au || fmt == 0x6Bu); return 1;
	case 0x70u:
		out->bytes = 2u; out->comps = 1u; out->max_bpc = 16u; out->is_ds = 1u; return 1;
	case 0x71u: case 0x72u:
		out->bytes = 4u; out->comps = 1u; out->max_bpc = 32u; out->is_ds = 1u; return 1;
	case 0x73u:
		out->bytes = 1u; out->comps = 1u; out->max_bpc = 8u; out->is_int = 1u; out->is_ds = 1u; return 1;
	case 0x74u:
		out->bytes = 4u; out->comps = 2u; out->max_bpc = 24u; out->is_ds = 1u; return 1;
	case 0x75u:
		out->bytes = 8u; out->comps = 2u; out->max_bpc = 32u; out->is_ds = 1u; return 1;
	case 0x80u: case 0x81u: case 0x82u: case 0x83u:
	case 0x88u: case 0x89u:
	case 0x90u: case 0x91u: case 0x92u: case 0x93u:
	case 0x96u: case 0x97u:
		out->bytes = 8u; out->comps = 4u; out->max_bpc = 8u; out->is_blk = 1u; out->bw = 4u; out->bh = 4u; return 1;
	case 0x84u: case 0x85u: case 0x86u: case 0x87u:
	case 0x8Au: case 0x8Bu: case 0x8Cu: case 0x8Du: case 0x8Eu: case 0x8Fu:
	case 0x94u: case 0x95u: case 0x98u: case 0x99u:
		out->bytes = 16u; out->comps = 4u; out->max_bpc = 8u; out->is_blk = 1u; out->bw = 4u; out->bh = 4u; return 1;
	default:
		return 0;
	}
}

static uint32_t
ghci_fmt_to_vk(
	uint32_t fmt)
{
	switch (fmt) {
	case 0x01u: return 3u;   /* B4G4R4A4_UNORM_PACK16 */
	case 0x02u: return 4u;   /* R5G6B5_UNORM_PACK16 */
	case 0x03u: return 8u;   /* A1R5G5B5_UNORM_PACK16 */
	case 0x04u: return 64u;  /* A2B10G10R10_UNORM_PACK32 */
	case 0x05u: return 68u;  /* A2B10G10R10_UINT_PACK32 */
	case 0x06u: return 122u; /* B10G11R11_UFLOAT_PACK32 */
	case 0x07u: return 123u; /* E5B9G9R9_UFLOAT_PACK32 */
	case 0x10u: return 9u;   /* R8_UNORM */
	case 0x11u: return 10u;  /* R8_SNORM */
	case 0x12u: return 13u;  /* R8_UINT */
	case 0x13u: return 14u;  /* R8_SINT */
	case 0x18u: return 16u;  /* R8G8_UNORM */
	case 0x19u: return 17u;  /* R8G8_SNORM */
	case 0x1Au: return 20u;  /* R8G8_UINT */
	case 0x1Bu: return 21u;  /* R8G8_SINT */
	case 0x20u: return 37u;  /* R8G8B8A8_UNORM */
	case 0x21u: return 38u;  /* R8G8B8A8_SNORM */
	case 0x22u: return 41u;  /* R8G8B8A8_UINT */
	case 0x23u: return 42u;  /* R8G8B8A8_SINT */
	case 0x24u: return 43u;  /* R8G8B8A8_SRGB */
	case 0x28u: return 44u;  /* B8G8R8A8_UNORM */
	case 0x2Cu: return 50u;  /* B8G8R8A8_SRGB */
	case 0x30u: return 70u;  /* R16_UNORM */
	case 0x31u: return 71u;  /* R16_SNORM */
	case 0x32u: return 74u;  /* R16_UINT */
	case 0x33u: return 75u;  /* R16_SINT */
	case 0x34u: return 76u;  /* R16_SFLOAT */
	case 0x38u: return 77u;  /* R16G16_UNORM */
	case 0x39u: return 78u;  /* R16G16_SNORM */
	case 0x3Au: return 81u;  /* R16G16_UINT */
	case 0x3Bu: return 82u;  /* R16G16_SINT */
	case 0x3Cu: return 83u;  /* R16G16_SFLOAT */
	case 0x40u: return 91u;  /* R16G16B16A16_UNORM */
	case 0x41u: return 92u;  /* R16G16B16A16_SNORM */
	case 0x42u: return 95u;  /* R16G16B16A16_UINT */
	case 0x43u: return 96u;  /* R16G16B16A16_SINT */
	case 0x44u: return 97u;  /* R16G16B16A16_SFLOAT */
	case 0x52u: return 98u;  /* R32_UINT */
	case 0x53u: return 99u;  /* R32_SINT */
	case 0x54u: return 100u; /* R32_SFLOAT */
	case 0x5Au: return 101u; /* R32G32_UINT */
	case 0x5Bu: return 102u; /* R32G32_SINT */
	case 0x5Cu: return 103u; /* R32G32_SFLOAT */
	case 0x62u: return 104u; /* R32G32B32_UINT */
	case 0x63u: return 105u; /* R32G32B32_SINT */
	case 0x64u: return 106u; /* R32G32B32_SFLOAT */
	case 0x6Au: return 107u; /* R32G32B32A32_UINT */
	case 0x6Bu: return 108u; /* R32G32B32A32_SINT */
	case 0x6Cu: return 109u; /* R32G32B32A32_SFLOAT */
	case 0x70u: return 124u; /* D16_UNORM */
	case 0x71u: return 125u; /* X8_D24_UNORM_PACK32 */
	case 0x72u: return 126u; /* D32_SFLOAT */
	case 0x73u: return 127u; /* S8_UINT */
	case 0x74u: return 129u; /* D24_UNORM_S8_UINT */
	case 0x75u: return 130u; /* D32_SFLOAT_S8_UINT */
	default: return 0u;
	}
}

static uint32_t
ghci_u8_to_f32_unorm(
	uint32_t b)
{
	uint32_t q, exp;
	b &= 0xFFu;
	if (b == 0u)
		return 0u;
	if (b == 255u)
		return 0x3F800000u;
	/* Exact (b << 23) / 255 normalized to IEEE binary32 */
	q = (b << 23) / 255u;
	exp = 127u;
	while ((q & 0x00800000u) == 0u) {
		q <<= 1;
		exp--;
	}
	return (exp << 23) | (q & 0x007FFFFFu);
}

static void
ghci_emit_depth_reg(void)
{
	uint32_t stencil = (bound_ds_state >> 5) & 1u;

	/*
	 * No stencil test on a format without stencil: X8D24 has the format
	 * code of D24S8, and the ROP would test and write its unused byte.
	 */
	if (bound_rp_ds_fmt == GHCI_FMT_D16_UNORM ||
	    bound_rp_ds_fmt == GHCI_FMT_X8D24_UNORM_P32 ||
	    bound_rp_ds_fmt == GHCI_FMT_D32_SFLOAT)
		stencil = 0u;
	fw_emit_set(GHCI_S_DEPTH,
		(bound_ds_state & 3u) |
		(((bound_ds_state >> 2) & 7u) << 2) |
		bound_ds_fmt_bits |
		(stencil << 8) |
		((bound_depth_bounds_en & 1u) << 9));
}

static void
ghci_emit_rast_mode_reg(void)
{
	uint32_t bias_fmt = ((bound_ds_fmt_bits >> 7) & 1u) ? 1u :
			    (((bound_ds_fmt_bits >> 5) & 1u) ? 2u :
			    (((bound_ds_fmt_bits >> 6) & 1u) ? 3u : 0u));
	fw_emit_set(GHCI_S_RAST_MODE,
		((bound_raster_state >> 5) & 1u) | (1u << 3) |
		(bias_fmt << 4) | (((bound_raster_state >> 14) & 1u) << 6));
}

static void
ghci_reset_all_state(
	uint32_t tag,
	uint32_t session_id,
	int set_session)
{
	uint32_t i, max_vp;
	bound_index_base = 0u;
	bound_index_format = 0u;
	bound_pso_strides = 0u;
	bound_ds_fmt_bits = (1u << 5);
	bound_rp_ds_fmt = 0u;
	bound_ds_state = 0u;
	bound_raster_state = 0u;
	bound_stencil_front = 0x00FFFF00u;
	bound_stencil_back = 0x00FFFF00u;
	bound_stencil_ops_front = 0u;
	bound_stencil_ops_back = 0u;
	bound_depth_bounds_en = 0u;
	bound_depth_bounds_min = 0u;
	bound_depth_bounds_max = 0x3F800000u;
	bound_adj_topology = 0u;
	bound_prim_restart = 0u;
	bound_early_z = 0u;
	bound_active_vp_cnt = 1u;
	bound_active_sc_cnt = 1u;
	bound_ycbcr_va = 0ull;
	bound_write_mask0 = 0u;
	bound_write_mask1 = 0u;
	bound_topology = 0u;
	bound_rop_ctrl = (1u << 1);
	bound_ms_flags = 0u;
	bound_rp_ms_mode = 0u;
	bound_sample_mask = 0xFu;
	bound_rp_resolve_va = 0u;
	bound_rp_ds_rsv_va = 0ull;
	bound_rp_layers = 1u;
	bound_rp_view_mask = 0u;
	bound_cs_lds_bytes = 0u;
	bound_ms_lds_bytes = 0u;
	bound_cs_wg_size = 0u;
	bound_ms_wg_size = 0u;
	bound_cs_va = 0ull;
	bound_cs_limits = 0u;
	bound_ms_va = 0ull;
	bound_ms_limits = 0u;
	bound_fs_va = 0ull;
	query_active = 0u;
	query_mv_used = 0u;
	query_mv_count = 0u;
	memset(bound_rp_color_stride, 0, sizeof(bound_rp_color_stride));
	bound_rp_ds_stride = 0u;
	bound_rp_resolve_stride = 0u;
	bound_rp_ds_resolve_stride = 0u;
	memset(bound_vb_va, 0, sizeof(bound_vb_va));
	memset(bound_vb_size, 0, sizeof(bound_vb_size));
	memset(bound_vb_stride, 0, sizeof(bound_vb_stride));
	memset(bound_pso_attributes, 0, sizeof(bound_pso_attributes));
	max_vp = ghci_max_viewports();
	fw_emit_begin_hw(set_session ? 0u : tag);
	if (set_session)
		fw_emit_set_self(1);
	{
		static const uint16_t reset_zeros[] = {
			GHCI_S_VS_BASE, GHCI_S_VS_BASE_HI, GHCI_S_FS_BASE, GHCI_S_FS_BASE_HI,
			GHCI_S_CS_BASE, GHCI_S_CS_BASE_HI, GHCI_S_INDEX_BASE, GHCI_S_INDEX_BASE_HI,
			GHCI_S_INDEX_FORMAT, GHCI_S_EARLY_Z_CTRL, GHCI_S_BASE_GROUP_X,
			GHCI_S_BASE_GROUP_Y, GHCI_S_BASE_GROUP_Z, GHCI_S_YCBCR_TBL_LO,
			GHCI_S_YCBCR_TBL_HI, GHCI_S_ZERO_INIT_WG, GHCI_S_BLT_DS_RESOLVE,
			GHCI_S_RX_VTX_EXP_FLAGS, GHCI_S_DS_LAYER_STRIDE, GHCI_S_RT0_LAYER_STRIDE,
			GHCI_S_DEPTH, GHCI_S_DEPTH_BOUNDS_MIN, GHCI_S_STENCIL_OPS, GHCI_S_BLEND,
			GHCI_S_WRITE_MASK, GHCI_S_WRITE_MASK1, GHCI_S_LOGIC_OP,
			GHCI_S_DEPTH_BIAS_CONST, GHCI_S_DEPTH_BIAS_SLOPE, GHCI_S_DEPTH_BIAS_CLAMP,
			GHCI_S_LC_OFFSET, GHCI_S_PROVOKING
		};
		for (i = 0u; i < (uint32_t)(sizeof(reset_zeros) / sizeof(reset_zeros[0])); i++)
			fw_emit_set(reset_zeros[i], 0u);
	}
	for (i = 0u; i < 8u; i++) {
		fw_emit_set(GHCI_S_RT_LAYER_STRIDE_IDX, i);
		fw_emit_set(GHCI_S_RT_LAYER_STRIDE_DATA, 0u);
	}
	for (i = 0u; i < 16u; i++) {
		fw_emit_set(GHCI_S_ATTR + 2u * i, 0u);
		fw_emit_set(GHCI_S_ATTR_BASE_HI + i, 0u);
		fw_emit_set(GHCI_S_ATTR + 2u * i + 1u, 0u);
		fw_emit_set(GHCI_S_ATTR_DST + i, 0u);
		fw_emit_set(GHCI_S_ATTR_LIMIT + i, 0u);
		/*
		 * No write to the TU slot window (GHCI_S_TU): the GHCI 1.0/1.1 paths
		 * do not use it, and a write switches the TU to the legacy
		 * descriptor mode.
		 */
	}
	for (i = 0u; i < max_vp; i++) {
		uint32_t j;
		if (max_vp > 1u)
			fw_emit_set(GHCI_S_VIEWPORT_IDX, i);
		for (j = 0u; j < 6u; j++)
			fw_emit_set(GHCI_S_VIEWPORT + j, 0u);
		fw_emit_set(GHCI_S_SCISSOR_MIN, 0u);
		fw_emit_set(GHCI_S_SCISSOR_MAX, 0u);
	}
	if (max_vp > 1u)
		fw_emit_set(GHCI_S_VIEWPORT_IDX, 0u);
	fw_emit_set(GHCI_S_VP_SC_CNT, (1u << 8) | 1u);
	fw_emit_set(GHCI_S_VIEW_IDX, (1u << 9));
	fw_emit_set(GHCI_S_DEPTH_BOUNDS_MAX, 0x3F800000u);
	fw_emit_set(GHCI_S_STENCIL_FRONT, 0x00FFFF00u);
	fw_emit_set(GHCI_S_STENCIL_BACK, 0x00FFFF00u);
	fw_emit_set(GHCI_S_ROP_CTRL, (1u << 1));
	for (i = 0u; i < 3u; i++)
		fw_emit_set(GHCI_S_BLEND1 + i, 0u);
	for (i = 0u; i < 4u; i++) {
		fw_emit_set(GHCI_S_BLEND4 + i, 0u);
		fw_emit_set(GHCI_S_BLEND_CONST_R + i, 0x3F800000u);
	}
	fw_emit_set(GHCI_S_LINE_WIDTH, 0x0100u);
	for (i = 0u; i < 512u; i++)
		fw_emit_set(GHCI_S_LC_DATA, 0u);
	if (set_session) {
		fw_emit_op(GHCI_OP_WAIT_IDLE, 0u, NULL, 0u);
		fw_emit_set(0x1FCu, session_id & 0xFFFFu);
	}
	if ((hw_read(HW_UNITS) & (1u << 4)) != 0u) {
		uint32_t zero = 0u;
		fw_emit_op(GHCI_OP_QUERY, 1u, &zero, 1u);
	}
	fw_emit_op(GHCI_OP_INVALIDATE, 0x1Fu, NULL, 0);
	(void)fw_emit_end();
	if (set_session) {
		fw_emit_set_self(0);
		hw_write(HW_UOP_SELF, 0u);
	}
}

static int
ghci_va_oob(
	uint64_t va)
{
	uint32_t boot = hw_read(HW_BOOT_CAPS);
	uint32_t va_bits = (boot != 0u) ? (30u + ((boot >> 8) & 0xFu)) : 32u;
	uint32_t pa_bits = (boot != 0u) ? (40u + ((boot >> 12) & 0xFu)) : 40u;
	uint32_t addr_bits;

	if (fw_mmu_walker_present()) {
		addr_bits = va_bits;
	} else {
		uint32_t flat_bits = (va_bits > 32u) ? va_bits : 32u;
		addr_bits = (flat_bits < pa_bits) ? flat_bits : pa_bits;
	}
	if (addr_bits >= 64u)
		return 0;
	return (va >> addr_bits) != 0ull;
}

static int
ghci_copy_in(
	uint64_t gpu_va,
	void *dst,
	uint32_t bytes)
{
	uint32_t off = 0u;
	uint8_t *out = (uint8_t *)dst;

	if (bound_session_dropped != 0u)
		return -1;
	while (off < bytes) {
		uint64_t cur_va = gpu_va + off;
		uint32_t page_rem = 4096u - (uint32_t)(cur_va & 0xFFFu);
		uint32_t chunk = bytes - off;
		uint64_t pa = cur_va;
		uint32_t dflags = 0u, old_mode;
		int err;

		if (chunk > page_rem)
			chunk = page_rem;
		if (fw_mmu_walker_present() && !mmu_enabled)
			return -1;
		if (fw_mmu_walker_present()) {
			int tr = fw_mmu_translate_ex(bound_session_id, cur_va, 0, &pa, &dflags);
			if (tr == -2) {
				ghci_fault_va_set(cur_va);
				return -101;
			}
			if (tr != 0) {
				ghci_fault_va_set(cur_va);
				return -100;
			}
		} else if (fw_prot_present()) {
			if (fw_prot_check_read(bound_session_id, cur_va, chunk) != 0) {
				ghci_fault_va_set(cur_va);
				return -102;
			}
		}
		old_mode = fw_dma_mode(dflags);
		err = fw_copy_in64(pa, out + off, chunk);
		(void)fw_dma_mode(old_mode);
		if (err != 0)
			return -1;
		off += chunk;
	}
	return 0;
}

/* Takes the hardware's bind count as the firmware's own at first use. */
static void
ghci_bind_epoch_init(void)
{
	if (bind_epoch_known != 0u)
		return;
	last_bind_epoch = hw_read(HW_BIND_EPOCH);
	bind_epoch_known = 1u;
}

#ifdef FW_HOST
/* Forgets the bind count, as a firmware start does (the host tests). */
void
fw_ghci_bind_epoch_forget(void)
{
	bind_epoch_known = 0u;
	last_bind_epoch = 0u;
}

/* Resets all firmware GHCI state between host test cases. */
void
fw_ghci_reset_state(void)
{
	bind_epoch_known = 0u;
	last_bind_epoch = 0u;
	mmu_enabled = 0u;
	in_render_pass = 0u;
	bound_session_dropped = 0u;
	bound_session_id = 0u;
	fault_log_next_seq = 1u;
	fault_log_setup_seq = 1u;
	fault_log_ring_pa = 0ull;
	fault_log_capacity = 0u;
	fault_log_enabled = 0u;
	memset(fault_reported_sids, 0, sizeof(fault_reported_sids));
	query_active = 0u;
	query_mv_used = 0u;
	query_mv_count = 0u;
	bound_rp_layers = 1u;
	bound_rp_view_mask = 0u;
	bound_rp_resolve_va = 0ull;
	bound_rp_ds_rsv_va = 0ull;
	bound_depth_bounds_en = 0u;
	bound_depth_bounds_min = 0u;
	bound_depth_bounds_max = 0x3F800000u;
	bound_stencil_ops_front = 0u;
	bound_stencil_ops_back = 0u;
	bound_adj_topology = 0u;
	bound_prim_restart = 0u;
	bound_early_z = 0u;
	bound_active_vp_cnt = 1u;
	bound_active_sc_cnt = 1u;
	bound_ycbcr_va = 0ull;
	bound_ds_state = 0u;
	bound_raster_state = 0u;
	bound_topology = 0u;
	bound_index_base = 0ull;
	bound_index_format = 0u;
	memset(bound_vb_va, 0, sizeof(bound_vb_va));
	memset(bound_vb_size, 0, sizeof(bound_vb_size));
	memset(bound_vb_stride, 0, sizeof(bound_vb_stride));
	memset(bound_pso_attributes, 0, sizeof(bound_pso_attributes));
}
#endif

/*
 * A bind that the firmware did not issue (the counter is past the
 * firmware's) resets the state; a counter that has not yet caught up with
 * the firmware's own binds, or was set back by a board reset, does not.
 */
static void
ghci_sync_session_state(
	uint32_t tag)
{
	uint32_t epoch;

	ghci_bind_epoch_init();
	epoch = hw_read(HW_BIND_EPOCH);
	if ((int32_t)(epoch - last_bind_epoch) <= 0)
		return;
	last_bind_epoch = epoch;
	ghci_reset_all_state(tag, 0u, 0);
}

static int
ghci_blend_valid(
	uint32_t bs)
{
	uint32_t sc = (bs >> 1) & 0x1Fu;
	uint32_t dc = (bs >> 6) & 0x1Fu;
	uint32_t oc = (bs >> 11) & 0x7u;
	uint32_t sa = (bs >> 14) & 0x1Fu;
	uint32_t da = (bs >> 19) & 0x1Fu;
	uint32_t oa = (bs >> 24) & 0x7u;
	uint32_t max_f = ((ghci_ext_cap_feature() >> 8) & 1u) ? 19u : 15u;

	if ((bs & 1u) == 0u)
		return 1;
	return sc < max_f && dc < max_f && sa < max_f && da < max_f && oc < 5u && oa < 5u;
}

static uint32_t
ghci_pack_blend(
	uint32_t bs)
{
	uint32_t s_blend = (bs & 1u) |
		(((bs >> 1) & 0xFu) << 1) |
		(((bs >> 6) & 0xFu) << 5) |
		(((bs >> 11) & 0x7u) << 9) |
		(((bs >> 14) & 0xFu) << 12) |
		(((bs >> 19) & 0xFu) << 16) |
		(((bs >> 24) & 0x7u) << 20) |
		(((bs >> 5) & 1u) << 23) |
		(((bs >> 10) & 1u) << 24) |
		(((bs >> 18) & 1u) << 25) |
		(((bs >> 23) & 1u) << 26);
	return (bs & 1u) ? s_blend : 0u;
}

static void
ghci_apply_vertex_attrs(void)
{
	uint32_t i;
	for (i = 0u; i < 16u; i++) {
		uint32_t raw = bound_pso_attributes[i];
		uint32_t fmt_id = GHCI_VERTEX_ATTR_FORMAT(raw);
		if (fmt_id != 0u) {
			uint32_t b = GHCI_VERTEX_ATTR_BINDING(raw);
			uint32_t off = GHCI_VERTEX_ATTR_OFFSET(raw);
			uint32_t stride = bound_vb_stride[b];
			uint32_t limit = (bound_vb_size[b] > off) ? (bound_vb_size[b] - off) : 0u;
			uint32_t inst = (raw >> 12) & 1u;
			if (stride == GHCI_STRIDE_FROM_PSO && b < 4u)
				stride = (bound_pso_strides >> (8u * b)) & 0xFFu;
			uint64_t attr_va = bound_vb_va[b] + off;
			fw_emit_set(GHCI_S_ATTR + 2u * i, (uint32_t)attr_va);
			fw_emit_set(GHCI_S_ATTR_BASE_HI + i, (uint32_t)(attr_va >> 32));
			/* DESC[21]: the VF checks each element against ATTR_LIMIT (32-bit bytes). */
			fw_emit_set(GHCI_S_ATTR + 2u * i + 1u, (stride & 0xFFFu) | (1u << 21) |
				(inst ? ((1u << 20) | (1u << 24)) : 0u));
			fw_emit_set(GHCI_S_ATTR_LIMIT + i, limit);
		}
	}
}

static int
ghci_require_mmu(
	struct fw_command *command)
{
	if (fw_mmu_walker_present() && !mmu_enabled) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return 0;
	}
	return 1;
}

void
fw_ghci_mark_faulted_session(
	uint32_t sid)
{
	if (sid == 0u || sid >= GHCI_SESSION_ALL)
		return;
	fw_mmu_mark_faulted(sid);
	fw_prot_mark_faulted(sid);
	if (sid == bound_session_id) {
		bound_session_dropped = 1u;
		in_render_pass = 0u;
		bound_rp_resolve_va = 0ull;
		bound_rp_ds_rsv_va = 0ull;
	}
}

void
fw_ghci_mark_faulted(void)
{
	fw_ghci_mark_faulted_session(bound_session_id);
}

/*
 * CMD_BIND_PIPELINE (0x20): [u64 pso_gpu_va]
 * Fetches in-memory immutable GhciPipelineState and dispatches to hardware.
 */
void
fw_cmd_bind_pipeline_pso(
	struct fw_command *command)
{
	GhciPipelineState pso;
	GhciPipelineStateExt pso_ext;
	uint64_t pso_gpu_va;
	uint32_t dev_caps, max_lds_bytes;
	int error, has_mesh_cap, has_gfx, has_cs;

	ghci_sync_session_state(command->tag);

	pso_gpu_va = fw_reader_u64(command->reader);
	if (!ghci_check_pkt(command, 3u, 0u))
		return;
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;

	if (pso_gpu_va == 0u || ghci_va_oob(pso_gpu_va) || (pso_gpu_va & 0x3Fu) != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}

	/* DMA fetch GhciPipelineState (or GhciPipelineStateExt) before emitting any state */
	error = ghci_copy_in(pso_gpu_va, &pso, sizeof(GhciPipelineState));
	if (error != 0) {
		command->status = error;
		return;
	}

	if ((pso.flags & GHCI_PSO_FLAG_HAS_EXT_STAGES) != 0u) {
		error = ghci_copy_in(pso_gpu_va, &pso_ext, sizeof(GhciPipelineStateExt));
		if (error != 0) {
			command->status = error;
			return;
		}
	}

	dev_caps = hw_read(HW_DEVICE_CAPS);
	has_mesh_cap = ((dev_caps >> 28) & 1u) != 0u;
	max_lds_bytes = ((ghci_ext_cap_feature() >> 20) & 0xFFu) * 1024u;
	has_gfx = (pso.vs_code_va != 0u) || (pso.fs_code_va != 0u) || (pso.ms_code_va != 0u);
	has_cs = (pso.cs_code_va != 0u);

	{
		uint32_t lds = pso.compute_lds_and_flags & 0xFFFFu;
		uint32_t u_vs = pso.shader_resource_limits & 0xFFu;
		uint32_t u_fs = (pso.shader_resource_limits >> 8) & 0xFFu;
		uint32_t u_cs = (pso.shader_resource_limits >> 16) & 0xFFu;
		uint32_t var_cnt = (pso.shader_resource_limits >> 24) & 0xFFu;
		uint32_t nregs_hw = (hw_read(HW_SU_CAPS) >> 16) & 0xFFu;
		uint32_t max_regs = (nregs_hw != 0u && nregs_hw < 63u) ? nregs_hw : 63u;
		uint32_t fs_cent = (pso.compute_lds_and_flags >> 16) & 1u;
		uint32_t fs_depth_exp = (pso.compute_lds_and_flags >> 17) & 1u;
		uint32_t fs_force_early = (pso.compute_lds_and_flags >> 20) & 1u;
		uint32_t min_fs_regs = fs_cent ? 10u : 7u;
		uint32_t topo = pso.flags & 7u;
		int v11 = ghci_is_v11();
		uint32_t attr_sum = 0u, ai;
		for (ai = 0u; ai < 16u; ai++) {
			uint32_t afmt = pso.attributes[ai] & 0xFFu;
			if (afmt != 0u) {
				struct ghci_fmt_desc afd;
				attr_sum += ghci_fmt_info(afmt, &afd) ? afd.comps : 4u;
			}
		}
		if ((has_gfx && (hw_read(HW_UNITS) & 0x5Cu) != 0x5Cu) ||
		    (has_cs && (hw_read(HW_UNITS) & (1u << 6)) == 0u)) {
			command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
			return;
		}
		if ((!has_gfx && !has_cs) || (has_gfx && has_cs) ||
		    (pso.flags >> 17) != 0u ||
		    (pso.raster_state >> 15) != 0u || ((pso.raster_state >> 3) & 3u) == 3u ||
		    (has_gfx && ((pso.raster_state >> 3) & 3u) != 0u &&
		     (ghci_ext_cap_feature2() & GHCI_CAP2_FILL_MODE_NON_SOLID) == 0u) ||
		    (pso.depth_stencil_state >> 31) != 0u ||
		    (pso.blend_state >> 31) != 0u ||
		    (v11 ? ((pso.compute_lds_and_flags >> 21) != 0u) : ((pso.compute_lds_and_flags >> 20) != 0u)) ||
		    (fs_force_early != 0u && fs_depth_exp != 0u) ||
		    var_cnt > 16u ||
		    (has_gfx && attr_sum > 60u) ||
		    (has_gfx && pso.fs_code_va == 0u && ((pso.raster_state >> 14) & 1u) == 0u) ||
		    (pso.vs_code_va != 0u && (u_vs == 0u || u_vs > max_regs || u_vs < attr_sum)) ||
		    (pso.fs_code_va != 0u && (u_fs == 0u || u_fs > max_regs || u_fs < min_fs_regs)) ||
		    ((pso.cs_code_va != 0u || pso.ms_code_va != 0u) && (u_cs == 0u || u_cs > max_regs)) ||
		    (has_gfx && (topo == 6u || !ghci_blend_valid(pso.blend_state))) ||
		    ghci_va_oob(pso.vs_code_va) || ghci_va_oob(pso.fs_code_va) ||
		    ghci_va_oob(pso.cs_code_va) || ghci_va_oob(pso.ms_code_va) ||
		    (pso.vs_code_va != 0u && pso.ms_code_va != 0u) ||
		    (pso.ms_code_va != 0u && !has_mesh_cap) ||
		    (pso.fs_code_va != 0u && pso.vs_code_va == 0u && pso.ms_code_va == 0u) ||
		    ((has_cs || pso.ms_code_va != 0u) &&
		     (lds > max_lds_bytes || (lds != 0u && (lds & (lds - 1u)) != 0u))) ||
		    ((pso.flags & GHCI_PSO_FLAG_HAS_EXT_STAGES) != 0u &&
		     (has_cs || pso.ms_code_va != 0u) &&
		     (pso_ext.tcs_code_va != 0u || pso_ext.tes_code_va != 0u || pso_ext.gs_code_va != 0u))) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
		if (has_gfx && topo == 7u &&
		    ((ghci_cap_word(GHCI_CAP_W_SHADER_STAGES) & GHCI_CAP_STAGE_TESSELLATION) == 0u)) {
			command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
			return;
		}
		if ((pso.flags & GHCI_PSO_FLAG_HAS_EXT_STAGES) != 0u &&
		    (pso_ext.tcs_code_va != 0u || pso_ext.tes_code_va != 0u || pso_ext.gs_code_va != 0u)) {
			command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
			return;
		}
		if ((pso.flags & GHCI_PSO_FLAG_HAS_EXT_STAGES) != 0u) {
			uint32_t k;
			if (pso_ext.tess_state != 0u || pso_ext.gs_state != 0u ||
			    pso_ext.shader_resource_limits_ext != 0u ||
			    pso_ext.geom_spill_va_lo != 0u || pso_ext.geom_spill_va_hi != 0u ||
			    (v11 ? ((pso_ext.reserved_ext[0] >> 1) != 0u) : (pso_ext.reserved_ext[0] != 0u))) {
				command->status = FW_VK_ERROR_UNKNOWN;
				return;
			}
			for (k = 1u; k < 19u; k++) {
				if (pso_ext.reserved_ext[k] != 0u) {
					command->status = FW_VK_ERROR_UNKNOWN;
					return;
				}
			}
		}
	}

	if ((pso.flags & GHCI_PSO_FLAG_HAS_EXT_STAGES) != 0u &&
	    pso_ext.tcs_code_va == 0u && pso_ext.tes_code_va == 0u && pso_ext.gs_code_va == 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}

	if (has_cs || pso.ms_code_va != 0u) {
		uint32_t lx = pso.compute_local_size & 0x3FFu;
		uint32_t ly = (pso.compute_local_size >> 10) & 0x3FFu;
		uint32_t lz = (pso.compute_local_size >> 20) & 0x3FFu;
		uint32_t num_su = (dev_caps >> 16) & 0xFFu;
		uint32_t res_warps = hw_read(HW_SU_CAPS) & 0xFFFFu;
		uint32_t max_inv = 256u;
		uint32_t max_z;
		if (num_su != 0u && res_warps != 0u) {
			uint32_t su_inv = 32u * (res_warps / num_su);
			if (su_inv != 0u && su_inv < max_inv)
				max_inv = su_inv;
		}
		max_z = (max_inv < 64u) ? max_inv : 64u;
		if ((pso.compute_local_size >> 30) != 0u ||
		    lx == 0u || ly == 0u || lz == 0u ||
		    lx > max_inv || ly > max_inv || lz > max_z || (lx * ly * lz) > max_inv) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
	} else if (pso.compute_local_size != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}

	fw_emit_begin_hw(command->tag);
	if (has_gfx) {
		bound_ms_flags = ((pso.compute_lds_and_flags & (1u << 16)) ? (1u << 4) : 0u) |
				 ((pso.flags & (1u << 11)) ? (1u << 5) : 0u) |
				 ((pso.flags & (1u << 10)) ? (1u << 8) : 0u);
		bound_sample_mask = (pso.flags >> 12) & 0xFu;
		fw_emit_set(GHCI_S_MS_CTRL, bound_rp_ms_mode | bound_ms_flags);
		fw_emit_set(GHCI_S_SAMPLE_KILL, ~bound_sample_mask & 0xFu);
	}

	/* Dispatch shader programs & resource limits */
	if (pso.vs_code_va != 0u || pso.ms_code_va != 0u) {
		uint64_t v_va = (pso.vs_code_va != 0u) ? pso.vs_code_va : pso.ms_code_va;
		fw_emit_set(GHCI_S_VS_BASE, (uint32_t)v_va);
		fw_emit_set(GHCI_S_VS_BASE_HI, (uint32_t)(v_va >> 32));
		fw_emit_set(GHCI_S_VS_WORDS, pso.shader_resource_limits);
		if (pso.ms_code_va != 0u) {
			bound_ms_va = pso.ms_code_va;
			bound_ms_limits = pso.shader_resource_limits;
			fw_emit_set(GHCI_S_CS_BASE, (uint32_t)v_va);
			fw_emit_set(GHCI_S_CS_BASE_HI, (uint32_t)(v_va >> 32));
			fw_emit_set(GHCI_S_CS_WORDS, pso.shader_resource_limits);
		}
		{
			uint32_t vary_words = ((pso.shader_resource_limits >> 24) & 0x1Fu) * 4u;
			if (vary_words > 64u)
				vary_words = 64u;
			fw_emit_set(GHCI_S_VARYING_COUNT, vary_words);
		}
		/*
		 * LAYER and VIEWPORT_INDEX come from the vertices: a word the
		 * program did not export reads 0.  The primitive's number is
		 * the draw's own, as no vertex program exports one.
		 */
		fw_emit_set(GHCI_S_RX_VTX_EXP_FLAGS, 3u);
	}
	if (pso.fs_code_va != 0u) {
		bound_fs_va = pso.fs_code_va;
		fw_emit_set(GHCI_S_FS_BASE, (uint32_t)pso.fs_code_va);
		fw_emit_set(GHCI_S_FS_BASE_HI, (uint32_t)(pso.fs_code_va >> 32));
	} else if (has_gfx) {
		bound_fs_va = 0ull;
		fw_emit_set(GHCI_S_FS_BASE, 0u);
		fw_emit_set(GHCI_S_FS_BASE_HI, 0u);
	}
	if (pso.cs_code_va != 0u) {
		bound_cs_va = pso.cs_code_va;
		bound_cs_limits = pso.shader_resource_limits;
		fw_emit_set(GHCI_S_CS_BASE, (uint32_t)pso.cs_code_va);
		fw_emit_set(GHCI_S_CS_BASE_HI, (uint32_t)(pso.cs_code_va >> 32));
		fw_emit_set(GHCI_S_CS_WORDS, pso.shader_resource_limits);
	}

	/* Dispatch graphics pipeline state only when graphics stages are present */
	if (has_gfx) {
		/* Dispatch rasterizer & cull state (raster_state[2]: 0=CCW, 1=CW -> GHCI_S_CULL[2]: 1=CCW) */
		fw_emit_set(GHCI_S_CULL, (pso.raster_state & 3u) | ((((pso.raster_state >> 2) & 1u) ^ 1u) << 2));
		bound_raster_state = pso.raster_state;
		ghci_emit_rast_mode_reg();
		{
			uint32_t lw44 = (pso.raster_state >> 6) & 0xFFu;
			if (lw44 < 16u)
				lw44 = 16u;
			fw_emit_set(GHCI_S_LINE_WIDTH, lw44 << 4);
		}
		{
			uint32_t ez = (pso.compute_lds_and_flags >> 20) & 1u;
			if (ez != bound_early_z)
				fw_emit_op(GHCI_OP_WAIT_IDLE, 0x10u, NULL, 0u);
			bound_early_z = ez;
			fw_emit_set(GHCI_S_EARLY_Z_CTRL, ez);
		}

		/* Dispatch depth & stencil state (graphics bind resets depth_bounds_test_enable to 0) */
		{
			uint32_t ds = pso.depth_stencil_state;
			uint32_t sep = (ds >> 30) & 1u;
			uint32_t f_ops = (ds >> 6) & 0x1FFu;
			uint32_t b_ops = sep ? ((ds >> 18) & 0x1FFu) : f_ops;
			uint32_t f_cmp = (ds >> 15) & 7u;
			uint32_t b_cmp = sep ? ((ds >> 27) & 7u) : f_cmp;
			bound_ds_state = ds;
			bound_depth_bounds_en = 0u;
			bound_stencil_ops_front = f_ops;
			bound_stencil_ops_back = b_ops;
			bound_stencil_front = (bound_stencil_front & 0x00FFFFFFu) | (f_cmp << 24);
			bound_stencil_back = (bound_stencil_back & 0x00FFFFFFu) | (b_cmp << 24);
			fw_emit_set(GHCI_S_STENCIL_FRONT, bound_stencil_front);
			fw_emit_set(GHCI_S_STENCIL_BACK, bound_stencil_back);
			ghci_emit_depth_reg();
			fw_emit_set(GHCI_S_STENCIL_OPS, f_ops | (b_ops << 16));
		}
		fw_emit_set(GHCI_S_DEPTH_CLAMP, ((pso.flags >> 4) & 1u) | (1u << 1));

		/* Dispatch blend state across all 8 RTs */
		{
			uint32_t b_val = ghci_pack_blend(pso.blend_state);
			uint32_t wm = (pso.blend_state >> 27) & 0x0Fu;
			uint32_t wm4 = wm | (wm << 4) | (wm << 8) | (wm << 12);
			uint32_t sc = (pso.blend_state >> 1) & 0x1Fu;
			uint32_t dc = (pso.blend_state >> 6) & 0x1Fu;
			uint32_t sa = (pso.blend_state >> 14) & 0x1Fu;
			uint32_t da = (pso.blend_state >> 19) & 0x1Fu;
			uint32_t dual_src = ((pso.blend_state & 1u) != 0u &&
					     (sc >= 15u || dc >= 15u || sa >= 15u || da >= 15u)) ? (1u << 7) : 0u;
			uint32_t bi;
			bound_write_mask0 = wm4;
			bound_write_mask1 = wm4;
			bound_rop_ctrl = (bound_rop_ctrl & 1u) | (1u << 1) | dual_src;
			fw_emit_set(GHCI_S_ROP_CTRL, bound_rop_ctrl);
			fw_emit_set(GHCI_S_BLEND, b_val);
			for (bi = 0u; bi < 3u; bi++)
				fw_emit_set(GHCI_S_BLEND1 + bi, b_val);
			for (bi = 0u; bi < 4u; bi++)
				fw_emit_set(GHCI_S_BLEND4 + bi, b_val);
			fw_emit_set(GHCI_S_WRITE_MASK, wm4);
			fw_emit_set(GHCI_S_WRITE_MASK1, wm4);
		}
		fw_emit_set(GHCI_S_LOGIC_OP, ((pso.flags >> 5) & 1u) | (((pso.flags >> 6) & 0xFu) << 1));

		/* Dispatch topology & vertex input */
		bound_topology = pso.flags & 7u;
		bound_adj_topology = 0u;
		bound_prim_restart = (pso.flags >> 3) & 1u;
		fw_emit_set(GHCI_S_TOPOLOGY, bound_topology);
		fw_emit_set(GHCI_S_PRIM_RESTART, bound_prim_restart);

		/* Save vertex attributes/strides and configure ATTR_DST */
		bound_pso_strides = pso.vertex_strides;
		{
			uint32_t i, base_i = 0;
			for (i = 0; i < 16; i++) {
				uint32_t raw_attr = pso.attributes[i];
				uint32_t fmt_id = raw_attr & 0xFFu;
				bound_pso_attributes[i] = raw_attr;
				if (fmt_id != 0) {
					struct ghci_fmt_desc fd;
					uint32_t comps = ghci_fmt_info(fmt_id, &fd) ? fd.comps : 4u;
					uint32_t attr_dst = base_i | (((comps - 1u) & 3u) << 6) | (fmt_id << 24);
					fw_emit_set(GHCI_S_ATTR_DST + i, attr_dst);
					base_i += comps;
				} else {
					fw_emit_set(GHCI_S_ATTR_DST + i, 0);
				}
			}
		}
		ghci_apply_vertex_attrs();
	}

	/* Compute / Mesh stage configuration */
	if (has_cs) {
		uint32_t lx = pso.compute_local_size & 0x3FFu;
		uint32_t ly = (pso.compute_local_size >> 10) & 0x3FFu;
		uint32_t lz = (pso.compute_local_size >> 20) & 0x3FFu;
		uint32_t lds = pso.compute_lds_and_flags & 0xFFFFu;
		bound_cs_wg_size = (lx & 0xFFu) | ((ly & 0xFFu) << 8) | ((lz & 0xFFu) << 16);
		fw_emit_set(GHCI_S_WG_SIZE, bound_cs_wg_size);
		bound_cs_lds_bytes = lds;
		if ((ghci_ext_cap_feature2() & GHCI_CAP2_ZERO_INIT_WG_MEM) != 0u)
			fw_emit_set(GHCI_S_ZERO_INIT_WG, (lds > 0u) ? 1u : 0u);
	} else if (pso.ms_code_va != 0u) {
		uint32_t lx = pso.compute_local_size & 0x3FFu;
		uint32_t ly = (pso.compute_local_size >> 10) & 0x3FFu;
		uint32_t lz = (pso.compute_local_size >> 20) & 0x3FFu;
		bound_ms_wg_size = (lx & 0xFFu) | ((ly & 0xFFu) << 8) | ((lz & 0xFFu) << 16);
		fw_emit_set(GHCI_S_WG_SIZE, bound_ms_wg_size);
		bound_ms_lds_bytes = pso.compute_lds_and_flags & 0xFFFFu;
	}

	(void)fw_emit_end();
}

/*
 * CMD_BIND_INDEX_BUFFER (0x22): [u64 buffer_gpu_va, u32 index_type_and_flags]
 */
void
fw_cmd_bind_index_buffer_packet(
	struct fw_command *command)
{
	uint64_t index_va;
	uint32_t itype;
	uint32_t fmt, align_mask;

	ghci_sync_session_state(command->tag);
	index_va = fw_reader_u64(command->reader);
	itype = fw_reader_u32(command->reader);
	if (!ghci_check_pkt(command, 4u, 0u))
		return;
	if (!ghci_require_gfx(command))
		return;
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	align_mask = ((itype & 3u) == 0u) ? 1u : 3u;
	if ((itype & ~3u) != 0u || (itype & 3u) > 1u || ghci_va_oob(index_va) || (index_va & align_mask) != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	fmt = ((itype & 3u) == 0u) ? 1u : 2u; /* 1=u16, 2=u32 */
	bound_index_base = index_va;
	bound_index_format = fmt;

	fw_emit_begin_hw(command->tag);
	fw_emit_set(GHCI_S_INDEX_BASE, (uint32_t)bound_index_base);
	fw_emit_set(GHCI_S_INDEX_BASE_HI, (uint32_t)(bound_index_base >> 32));
	fw_emit_set(GHCI_S_INDEX_FORMAT, bound_index_format);
	(void)fw_emit_end();
}

/*
 * CMD_SET_VIEWPORT (0x24): Variable-length dynamic viewport array (1 + 6 * N dwords)
 */
void
fw_cmd_set_viewport_packet(
	struct fw_command *command)
{
	uint32_t hdr_flags = ghci_hdr_flags();
	uint32_t first, count, set_cnt, max_vp, i;
	uint32_t vp[16][6];

	ghci_sync_session_state(command->tag);
	if (!ghci_is_v11() && hdr_flags != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if ((hdr_flags & ~0x01FFu) != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	first = hdr_flags & 0xFu;
	count = ((hdr_flags >> 4) & 0xFu) + 1u;
	set_cnt = (hdr_flags & GHCI_VP_FLAG_SET_COUNT) ? 1u : 0u;
	for (i = 0u; i < count; i++) {
		uint32_t j;
		for (j = 0u; j < 6u; j++)
			vp[i][j] = fw_reader_u32(command->reader);
	}
	if (!ghci_check_pkt(command, 1u + 6u * count, 0x01FFu))
		return;
	if (!ghci_require_gfx(command))
		return;
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	max_vp = ghci_max_viewports();
	if (first + count > max_vp || (set_cnt && first != 0u)) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	for (i = 0u; i < count; i++) {
		uint32_t min_z, max_z;

		/* -0.0 is in the range [0, 1] and is taken as 0.0. */
		if (vp[i][4] == 0x80000000u)
			vp[i][4] = 0u;
		if (vp[i][5] == 0x80000000u)
			vp[i][5] = 0u;
		min_z = vp[i][4];
		max_z = vp[i][5];
		if ((min_z >> 31) != 0u || min_z > 0x3F800000u ||
		    (max_z >> 31) != 0u || max_z > 0x3F800000u) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
	}

	fw_emit_begin_hw(command->tag);
	for (i = 0u; i < count; i++) {
		uint32_t x = vp[i][0], y = vp[i][1], w = vp[i][2], h = vp[i][3];
		uint32_t min_z = vp[i][4], max_z = vp[i][5];
		uint32_t half_w = ((w & 0x7F800000u) > 0x00800000u) ? (w - 0x00800000u) : 0u;
		uint32_t half_h = ((h & 0x7F800000u) > 0x00800000u) ? (h - 0x00800000u) : 0u;
		if (max_vp > 1u)
			fw_emit_set(GHCI_S_VIEWPORT_IDX, first + i);
		fw_emit_set(GHCI_S_VIEWPORT + 0u, half_w);
		fw_emit_set(GHCI_S_VIEWPORT + 1u, half_h);
		fw_emit_set(GHCI_S_VIEWPORT + 2u, fw_f32_add(x, half_w));
		fw_emit_set(GHCI_S_VIEWPORT + 3u, fw_f32_add(y, half_h));
		fw_emit_set(GHCI_S_VIEWPORT + 4u, fw_f32_add(max_z, min_z ^ 0x80000000u));
		fw_emit_set(GHCI_S_VIEWPORT + 5u, min_z);
	}
	if (set_cnt) {
		bound_active_vp_cnt = count;
		fw_emit_set(GHCI_S_VP_SC_CNT, (bound_active_sc_cnt << 8) | bound_active_vp_cnt);
	}
	(void)fw_emit_end();
}

/*
 * CMD_SET_SCISSOR (0x25): Variable-length dynamic scissor array (1 + 4 * N dwords)
 */
void
fw_cmd_set_scissor_packet(
	struct fw_command *command)
{
	uint32_t hdr_flags = ghci_hdr_flags();
	uint32_t first, count, set_cnt, max_vp, i;
	uint32_t sc[16][4];

	ghci_sync_session_state(command->tag);
	if (!ghci_is_v11() && hdr_flags != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if ((hdr_flags & ~0x01FFu) != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	first = hdr_flags & 0xFu;
	count = ((hdr_flags >> 4) & 0xFu) + 1u;
	set_cnt = (hdr_flags & GHCI_VP_FLAG_SET_COUNT) ? 1u : 0u;
	for (i = 0u; i < count; i++) {
		uint32_t j;
		for (j = 0u; j < 4u; j++)
			sc[i][j] = fw_reader_u32(command->reader);
	}
	if (!ghci_check_pkt(command, 1u + 4u * count, 0x01FFu))
		return;
	if (!ghci_require_gfx(command))
		return;
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	max_vp = ghci_max_viewports();
	if (first + count > max_vp || (set_cnt && first != 0u)) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}

	fw_emit_begin_hw(command->tag);
	for (i = 0u; i < count; i++) {
		int32_t sx = (int32_t)sc[i][0];
		int32_t sy = (int32_t)sc[i][1];
		uint32_t sw = sc[i][2];
		uint32_t sh = sc[i][3];
		uint32_t xm, ym;
		if (sx < 0) {
			uint32_t neg = (uint32_t)(-sx);
			sw = (sw > neg) ? (sw - neg) : 0u;
			sx = 0;
		}
		if (sy < 0) {
			uint32_t neg = (uint32_t)(-sy);
			sh = (sh > neg) ? (sh - neg) : 0u;
			sy = 0;
		}
		if (sx >= 0xFFFF || sy >= 0xFFFF) {
			sx = 0; sy = 0; xm = 0u; ym = 0u;
		} else {
			/* sx and sy are below 0xFFFF: compare without a sum that can wrap. */
			xm = (sw > 0xFFFFu - (uint32_t)sx) ? 0xFFFFu : (uint32_t)sx + sw;
			ym = (sh > 0xFFFFu - (uint32_t)sy) ? 0xFFFFu : (uint32_t)sy + sh;
		}
		if (max_vp > 1u)
			fw_emit_set(GHCI_S_VIEWPORT_IDX, first + i);
		fw_emit_set(GHCI_S_SCISSOR_MIN, ((uint32_t)sx & 0xFFFFu) | (((uint32_t)sy & 0xFFFFu) << 16));
		fw_emit_set(GHCI_S_SCISSOR_MAX, (xm & 0xFFFFu) | ((ym & 0xFFFFu) << 16));
	}
	if (set_cnt) {
		bound_active_sc_cnt = count;
		fw_emit_set(GHCI_S_VP_SC_CNT, (bound_active_sc_cnt << 8) | bound_active_vp_cnt);
	}
	(void)fw_emit_end();
}

/*
 * A query has one result slot for each view of the widest multiview pass it
 * covers, drawn in or not.  Called when the pass or the query begins.
 */
static void
ghci_query_note_views(void)
{
	uint32_t mask, count = 0u;

	for (mask = bound_rp_view_mask; mask != 0u; mask &= mask - 1u)
		count++;
	if (count > query_mv_count)
		query_mv_count = count;
	if (count != 0u)
		query_mv_used = 1u;
}

/*
 * With an occlusion query active each view is drawn alone and its count added
 * to the view's sum, then cleared.  Outside of these draws the counter thus
 * holds only what passes without multiview counted; it goes to the first sum,
 * with the next view or at CMD_END_QUERY.
 */
static int
ghci_emit_draw_op_mv(
	uint32_t tag,
	int is_mesh,
	const uint32_t *mesh_grid)
{
	uint32_t v, k = 0u;

	if (bound_fs_va == 0ull && ((bound_raster_state >> 14) & 1u) == 0u)
		return FW_VK_ERROR_UNKNOWN;
	if (bound_rp_view_mask == 0u) {
		if (is_mesh)
			fw_emit_op(GHCI_OP_DISPATCH, 1u, mesh_grid, 3u);
		else
			fw_emit_op(GHCI_OP_DRAW, 0u, NULL, 0u);
		return 0;
	}
	for (v = 0u; v < 32u; v++) {
		if (((bound_rp_view_mask >> v) & 1u) == 0u)
			continue;
		fw_emit_set(GHCI_S_VIEW_IDX, (v & 0x1Fu) | (1u << 8) | ((bound_rp_layers & 0xFFFu) << 9));
		if (query_active != 0u) {
			uint32_t avail = (query_flags >> 1) & 1u;
			uint64_t slot_va = query_pool_va + (uint64_t)(query_idx + k) * (avail ? 16ull : 8ull);
			uint64_t pa = slot_va;
			uint32_t dflags = 0u, old_mode;
			uint64_t val = 0ull;
			int err;
			if (fw_mmu_walker_present()) {
				int tr = fw_mmu_translate_ex(bound_session_id, slot_va, 1, &pa, &dflags);
				if (tr != 0) {
					ghci_fault_va_set(slot_va);
					return (tr == -2) ? -101 : -100;
				}
			} else if (fw_prot_present()) {
				if (fw_prot_check_write(bound_session_id, slot_va, avail ? 16u : 8u) != 0) {
					ghci_fault_va_set(slot_va);
					return -102;
				}
			}
			if (is_mesh)
				fw_emit_op(GHCI_OP_DISPATCH, 1u, mesh_grid, 3u);
			else
				fw_emit_op(GHCI_OP_DRAW, 0u, NULL, 0u);
			fw_emit_op(GHCI_OP_WAIT_IDLE, 0x10u, NULL, 0u);
			if ((pa >> 32) != 0ull) {
				uint32_t addr2[2];
				addr2[0] = (uint32_t)pa;
				addr2[1] = (uint32_t)(pa >> 32);
				fw_emit_op(GHCI_OP_QUERY, 2u, addr2, 2u);
			} else {
				uint32_t addr32 = (uint32_t)pa;
				fw_emit_op(GHCI_OP_QUERY, 2u, &addr32, 1u);
			}
			(void)fw_emit_end();
			(void)fw_wait_units();
			old_mode = fw_dma_mode(dflags);
			err = fw_copy_in64(pa, &val, sizeof(val));
			(void)fw_dma_mode(old_mode);
			fw_emit_begin_hw(tag);
			if (err != 0)
				return FW_VK_ERROR_DEVICE_LOST;
			query_mv_accum[k] += val;
		} else {
			if (is_mesh)
				fw_emit_op(GHCI_OP_DISPATCH, 1u, mesh_grid, 3u);
			else
				fw_emit_op(GHCI_OP_DRAW, 0u, NULL, 0u);
		}
		k++;
	}
	return 0;
}

/*
 * CMD_DRAW (0x27): Direct non-indexed primitive draw
 */
void
fw_cmd_draw_packet(
	struct fw_command *command)
{
	uint32_t vertex_count, instance_count, first_vertex, first_instance;
	int err;

	ghci_sync_session_state(command->tag);
	vertex_count = fw_reader_u32(command->reader);
	instance_count = fw_reader_u32(command->reader);
	first_vertex = fw_reader_u32(command->reader);
	first_instance = fw_reader_u32(command->reader);
	if (!ghci_check_pkt(command, 5u, 0u))
		return;
	if (!ghci_require_gfx(command))
		return;
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	if (in_render_pass == 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (bound_topology == 7u) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}

	fw_emit_begin_hw(command->tag);
	fw_emit_set(GHCI_S_INDEX_FORMAT, 0u);
	fw_emit_set(GHCI_S_COUNT, vertex_count);
	fw_emit_set(GHCI_S_INSTANCE_COUNT, instance_count);
	fw_emit_set(GHCI_S_FIRST, first_vertex);
	fw_emit_set(GHCI_S_FIRST_INSTANCE, first_instance);
	err = ghci_emit_draw_op_mv(command->tag, 0, NULL);
	(void)fw_emit_end();
	if (err != 0)
		command->status = err;
}

/*
 * CMD_DRAW_INDEXED (0x28): Indexed primitive draw
 */
void
fw_cmd_draw_indexed_packet(
	struct fw_command *command)
{
	uint32_t index_count, instance_count, first_index, vertex_offset, first_instance;
	int err;

	ghci_sync_session_state(command->tag);
	index_count = fw_reader_u32(command->reader);
	instance_count = fw_reader_u32(command->reader);
	first_index = fw_reader_u32(command->reader);
	vertex_offset = fw_reader_u32(command->reader);
	first_instance = fw_reader_u32(command->reader);
	if (!ghci_check_pkt(command, 6u, 0u))
		return;
	if (!ghci_require_gfx(command))
		return;
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	if (in_render_pass == 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (bound_topology == 7u) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	if (bound_index_format == 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}

	fw_emit_begin_hw(command->tag);
	fw_emit_set(GHCI_S_INDEX_BASE, (uint32_t)bound_index_base);
	fw_emit_set(GHCI_S_INDEX_BASE_HI, (uint32_t)(bound_index_base >> 32));
	fw_emit_set(GHCI_S_INDEX_FORMAT, bound_index_format);
	fw_emit_set(GHCI_S_COUNT, index_count);
	fw_emit_set(GHCI_S_INSTANCE_COUNT, instance_count);
	fw_emit_set(GHCI_S_FIRST, first_index);
	fw_emit_set(GHCI_S_VERTEX_OFFSET, vertex_offset);
	fw_emit_set(GHCI_S_FIRST_INSTANCE, first_instance);
	err = ghci_emit_draw_op_mv(command->tag, 0, NULL);
	(void)fw_emit_end();
	if (err != 0)
		command->status = err;
}

static void
ghci_emit_dispatch_grid(
	uint32_t tag,
	const uint32_t base[3],
	const uint32_t groups[3])
{
	fw_emit_begin_hw(tag);
	fw_emit_set(GHCI_S_BASE_GROUP_X, base[0]);
	fw_emit_set(GHCI_S_BASE_GROUP_Y, base[1]);
	fw_emit_set(GHCI_S_BASE_GROUP_Z, base[2]);
	fw_emit_set(GHCI_S_CS_BASE, (uint32_t)bound_cs_va);
	fw_emit_set(GHCI_S_CS_BASE_HI, (uint32_t)(bound_cs_va >> 32));
	fw_emit_set(GHCI_S_CS_WORDS, bound_cs_limits);
	fw_emit_set(GHCI_S_WG_SIZE, bound_cs_wg_size);
	fw_emit_set(GHCI_S_LDS_BYTES, bound_cs_lds_bytes);
	fw_emit_set(GHCI_S_GRID_X, groups[0]);
	fw_emit_set(GHCI_S_GRID_Y, groups[1]);
	fw_emit_set(GHCI_S_GRID_Z, groups[2]);
	fw_emit_op(GHCI_OP_DISPATCH, 0, groups, 3);
	(void)fw_emit_end();
}

/*
 * CMD_DISPATCH_BASE (0x2F): GHCI 1.1 compute dispatch with base workgroup offset (7 dwords)
 */
void
fw_cmd_dispatch_base_packet(
	struct fw_command *command)
{
	uint32_t base[3], groups[3];
	uint32_t k;

	for (k = 0u; k < 3u; k++)
		base[k] = fw_reader_u32(command->reader);
	for (k = 0u; k < 3u; k++)
		groups[k] = fw_reader_u32(command->reader);
	if (!ghci_check_pkt(command, 7u, 0u))
		return;
	ghci_sync_session_state(command->tag);
	/* Precedence: (1) GHCI_MINOR == 0 -> INVALID_OP, (2) MMU == OFF -> INVALID_OP, (3) NUM_SU == 0 -> KICK_ABSENT */
	if (!ghci_is_v11()) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (!ghci_require_mmu(command))
		return;
	if ((hw_read(HW_UNITS) & (1u << 6)) == 0u) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	if (bound_session_dropped != 0u)
		return;
	if (in_render_pass != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	for (k = 0u; k < 3u; k++) {
		if ((uint64_t)base[k] + (uint64_t)groups[k] > 65535ull) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
	}
	if (groups[0] == 0u || groups[1] == 0u || groups[2] == 0u)
		return;
	ghci_emit_dispatch_grid(command->tag, base, groups);
}

/*
 * CMD_DISPATCH (0x30): Compute shader workgroup dispatch
 */
void
fw_cmd_dispatch_packet(
	struct fw_command *command)
{
	uint32_t base[3] = { 0u, 0u, 0u };
	uint32_t groups[3];
	groups[0] = fw_reader_u32(command->reader);
	groups[1] = fw_reader_u32(command->reader);
	groups[2] = fw_reader_u32(command->reader);
	if (!ghci_check_pkt(command, 4u, 0u))
		return;
	ghci_sync_session_state(command->tag);
	if ((hw_read(HW_UNITS) & (1u << 6)) == 0u) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	if (in_render_pass != 0u || groups[0] > 65535u || groups[1] > 65535u || groups[2] > 65535u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (groups[0] == 0u || groups[1] == 0u || groups[2] == 0u)
		return;
	ghci_emit_dispatch_grid(command->tag, base, groups);
}

/*
 * CMD_BARRIER (0x31): Pipeline barrier (GHCI 1.1 adds flags[7] INVAL_L2)
 */
void
fw_cmd_barrier_packet(
	struct fw_command *command)
{
	uint32_t src_stage_mask = fw_reader_u32(command->reader);
	uint32_t dst_stage_mask = fw_reader_u32(command->reader);
	uint32_t flags = fw_reader_u32(command->reader);
	uint32_t wait_mask = 0u;
	uint32_t inv_mask = 0u;
	uint32_t allowed_flags;

	if (!ghci_check_pkt(command, 4u, 0u))
		return;
	ghci_sync_session_state(command->tag);
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	allowed_flags = ghci_is_v11() ? 0xFFu : 0x7Fu;
	if ((flags & ~allowed_flags) != 0u ||
	    (src_stage_mask & ~0x5FFu) != 0u ||
	    (dst_stage_mask & ~0x5FFu) != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}

	if (flags & GHCI_BARRIER_FLAG_WAIT_IDLE) {
		wait_mask = 0u;
	} else {
		if (src_stage_mask & GHCI_STAGE_BLT) wait_mask |= 0x02u;
		if (src_stage_mask & GHCI_STAGE_VF) wait_mask |= 0x04u;
		if (src_stage_mask & (GHCI_STAGE_FS | GHCI_STAGE_MS)) wait_mask |= 0x08u;
		if (src_stage_mask & GHCI_STAGE_ROP) wait_mask |= 0x10u;
		if (src_stage_mask & (GHCI_STAGE_VS | GHCI_STAGE_FS | GHCI_STAGE_CS |
		    GHCI_STAGE_TCS | GHCI_STAGE_TES | GHCI_STAGE_GS | GHCI_STAGE_MS))
			wait_mask |= 0x60u;
		if (src_stage_mask != 0u) wait_mask |= 0x01u;
	}
	if (flags & GHCI_BARRIER_FLAG_INVAL_ICACHE) inv_mask |= 0x08u;
	if (flags & GHCI_BARRIER_FLAG_INVAL_TEX) inv_mask |= 0x02u;
	if (flags & (GHCI_BARRIER_FLAG_FLUSH_L1_DATA | GHCI_BARRIER_FLAG_INVAL_L1_DATA)) inv_mask |= 0x01u;
	if (flags & GHCI_BARRIER_FLAG_INVAL_DESCRIPTOR) inv_mask |= 0x10u;

	fw_emit_begin_hw(command->tag);
	if ((flags & GHCI_BARRIER_FLAG_WAIT_IDLE) || (src_stage_mask != 0u))
		fw_emit_op(GHCI_OP_WAIT_IDLE, wait_mask, NULL, 0);
	if (flags & (GHCI_BARRIER_FLAG_FLUSH_L2 | GHCI_BARRIER_FLAG_INVAL_L2)) {
		fw_emit_ghci_fence_l2();
		inv_mask |= 0x01u;
	}
	if (inv_mask != 0u)
		fw_emit_op(GHCI_OP_INVALIDATE, inv_mask, NULL, 0);
	(void)fw_emit_end();
}

/*
 * CMD_BARRIER2 (0x38): GHCI 1.1 Synchronization2 64-bit barrier (10 dwords)
 */
void
fw_cmd_barrier2_packet(
	struct fw_command *command)
{
	uint64_t src_stage = fw_reader_u64(command->reader);
	uint64_t dst_stage = fw_reader_u64(command->reader);
	uint64_t src_acc = fw_reader_u64(command->reader);
	uint64_t dst_acc = fw_reader_u64(command->reader);
	uint32_t cflags = fw_reader_u32(command->reader);
	uint32_t wait_mask = 0u, eff = cflags & 0x17Fu, inv_mask = 0u;
	int do_wait = 0;

	if (!ghci_check_pkt(command, 10u, 0u))
		return;
	ghci_sync_session_state(command->tag);
	/* Precedence: (1) GHCI_MINOR == 0 -> INVALID_OP, (2) MMU == OFF -> INVALID_OP, (3) CAP_SYNC2 == 0 -> KICK_ABSENT */
	if (!ghci_is_v11()) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (!ghci_require_mmu(command))
		return;
	if ((ghci_ext_cap_feature2() & GHCI_CAP2_SYNC2) == 0u) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	if (bound_session_dropped != 0u)
		return;
	if ((src_stage & ~GHCI_STAGE2_VALID_MASK) != 0ull ||
	    (dst_stage & ~GHCI_STAGE2_VALID_MASK) != 0ull ||
	    (src_acc & ~GHCI_ACCESS2_VALID_MASK) != 0ull ||
	    (dst_acc & ~GHCI_ACCESS2_VALID_MASK) != 0ull ||
	    (cflags & ~0x1FFu) != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}

	/* Normative AUTO_CACHE_OPS (cache_flags[7]) derivation */
	if ((cflags & GHCI_BARRIER2_FLAG_AUTO_CACHE_OPS) != 0u) {
		uint64_t any_gpu_wr = GHCI_ACCESS2_SHADER_STORAGE_WRITE |
			GHCI_ACCESS2_COLOR_ATTACHMENT_WRITE |
			GHCI_ACCESS2_DEPTH_STENCIL_WRITE |
			GHCI_ACCESS2_TRANSFER_WRITE |
			GHCI_ACCESS2_MEMORY_WRITE;
		uint64_t any_wr = any_gpu_wr | GHCI_ACCESS2_HOST_WRITE;
		if ((src_acc & (GHCI_ACCESS2_SHADER_STORAGE_WRITE | GHCI_ACCESS2_MEMORY_WRITE)) != 0ull)
			eff |= GHCI_BARRIER_FLAG_FLUSH_L1_DATA;
		if ((src_acc & any_gpu_wr) != 0ull &&
		    (((dst_acc & GHCI_ACCESS2_HOST_READ) != 0ull) || ((dst_stage & GHCI_STAGE2_HOST) != 0ull)))
			eff |= GHCI_BARRIER_FLAG_FLUSH_L2;
		if ((src_acc & any_wr) != 0ull &&
		    (dst_acc & (GHCI_ACCESS2_INDIRECT_COMMAND_READ | GHCI_ACCESS2_INDEX_READ |
		                GHCI_ACCESS2_VERTEX_ATTRIBUTE_READ | GHCI_ACCESS2_UNIFORM_READ |
		                GHCI_ACCESS2_SHADER_STORAGE_READ | GHCI_ACCESS2_TRANSFER_READ |
		                GHCI_ACCESS2_MEMORY_READ)) != 0ull)
			eff |= GHCI_BARRIER_FLAG_INVAL_L1_DATA;
		if ((src_acc & any_wr) != 0ull &&
		    (dst_acc & (GHCI_ACCESS2_SHADER_SAMPLED_READ | GHCI_ACCESS2_INPUT_ATTACHMENT_READ |
		                GHCI_ACCESS2_MEMORY_READ)) != 0ull)
			eff |= GHCI_BARRIER_FLAG_INVAL_TEX;
		if ((src_acc & any_wr) != 0ull && (dst_acc & GHCI_ACCESS2_DESCRIPTOR_READ) != 0ull)
			eff |= GHCI_BARRIER_FLAG_INVAL_DESCRIPTOR;
		if ((src_acc & GHCI_ACCESS2_HOST_WRITE) != 0ull)
			eff |= GHCI_BARRIER2_FLAG_INVAL_L2;
	}

	/* Stage-to-unit wait mask per §7.3 */
	if ((eff & GHCI_BARRIER_FLAG_WAIT_IDLE) != 0u) {
		do_wait = 1;
		wait_mask = 0u;
	} else {
		uint64_t drain_st = src_stage & ~(GHCI_STAGE2_HOST | GHCI_STAGE2_DRAW_INDIRECT);
		if (drain_st != 0ull) {
			do_wait = 1;
			if ((drain_st & GHCI_STAGE2_ALL_COMMANDS) != 0ull) {
				wait_mask = 0x7Fu;
			} else {
				if ((drain_st & GHCI_STAGE2_ALL_GRAPHICS) != 0ull)
					wait_mask |= 0x7Du;
				if ((drain_st & (GHCI_STAGE2_BLT | GHCI_STAGE2_COPY | GHCI_STAGE2_BLIT |
				                 GHCI_STAGE2_RESOLVE | GHCI_STAGE2_CLEAR)) != 0ull)
					wait_mask |= 0x02u;
				if ((drain_st & (GHCI_STAGE2_VF | GHCI_STAGE2_INDEX_INPUT |
				                 GHCI_STAGE2_VERTEX_ATTR_INPUT)) != 0ull)
					wait_mask |= 0x04u;
				if ((drain_st & (GHCI_STAGE2_FS | GHCI_STAGE2_MS | GHCI_STAGE2_EARLY_Z |
				                 GHCI_STAGE2_LATE_Z | GHCI_STAGE2_ROP | GHCI_STAGE2_CLEAR)) != 0ull)
					wait_mask |= 0x08u;
				if ((drain_st & (GHCI_STAGE2_FS | GHCI_STAGE2_EARLY_Z | GHCI_STAGE2_LATE_Z |
				                 GHCI_STAGE2_ROP | GHCI_STAGE2_CLEAR)) != 0ull)
					wait_mask |= 0x10u;
				if ((drain_st & (GHCI_STAGE2_VS | GHCI_STAGE2_FS | GHCI_STAGE2_CS |
				                 GHCI_STAGE2_TCS | GHCI_STAGE2_TES | GHCI_STAGE2_GS |
				                 GHCI_STAGE2_MS | GHCI_STAGE2_PRE_RASTER_SHADERS |
				                 GHCI_STAGE2_EARLY_Z | GHCI_STAGE2_LATE_Z |
				                 GHCI_STAGE2_ROP | GHCI_STAGE2_CLEAR)) != 0ull)
					wait_mask |= 0x60u;
				wait_mask |= 0x01u;
			}
		}
	}

	if ((eff & GHCI_BARRIER_FLAG_INVAL_ICACHE) != 0u) inv_mask |= 0x08u;
	if ((eff & GHCI_BARRIER_FLAG_INVAL_TEX) != 0u) inv_mask |= 0x02u;
	if ((eff & (GHCI_BARRIER_FLAG_FLUSH_L1_DATA | GHCI_BARRIER_FLAG_INVAL_L1_DATA)) != 0u) inv_mask |= 0x01u;
	if ((eff & GHCI_BARRIER_FLAG_INVAL_DESCRIPTOR) != 0u) inv_mask |= 0x10u;

	fw_emit_begin_hw(command->tag);
	if (do_wait)
		fw_emit_op(GHCI_OP_WAIT_IDLE, wait_mask, NULL, 0);
	if ((eff & (GHCI_BARRIER_FLAG_FLUSH_L2 | GHCI_BARRIER2_FLAG_INVAL_L2)) != 0u) {
		fw_emit_ghci_fence_l2();
		inv_mask |= 0x01u;
	}
	if (inv_mask != 0u)
		fw_emit_op(GHCI_OP_INVALIDATE, inv_mask, NULL, 0);
	(void)fw_emit_end();
}

void
fw_cmd_bind_descriptor_table_packet(
	struct fw_command *command)
{
	uint64_t table_va = fw_reader_u64(command->reader);
	uint32_t set_word = fw_reader_u32(command->reader);
	uint32_t hdr_flags = ghci_hdr_flags();
	uint32_t set = set_word & 0xFFFFu;
	uint32_t table_size_16b = (set_word >> 16) & 0xFFFFu;
	uint32_t align_mask = (hdr_flags & 4u) ? 15u : 31u;

	if (!ghci_check_pkt(command, 4u, 7u))
		return;
	ghci_sync_session_state(command->tag);
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	if (set >= 8u || ghci_va_oob(table_va) || (table_va & (uint64_t)align_mask) != 0ull ||
	    (table_va == 0ull && table_size_16b != 0u)) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (sec_hdr_active != 0u) {
		uint32_t payload[3];
		payload[0] = (uint32_t)table_va;
		payload[1] = (uint32_t)(table_va >> 32);
		payload[2] = set_word;
		fw_emit_begin_hw(command->tag);
		fw_emit_op(GHCI_OP_BIND_DESC, hdr_flags & 7u, payload, 3u);
		(void)fw_emit_end();
	}
}

void
fw_cmd_draw_mesh_tasks_packet(
	struct fw_command *command)
{
	uint32_t gx = fw_reader_u32(command->reader);
	uint32_t gy = fw_reader_u32(command->reader);
	uint32_t gz = fw_reader_u32(command->reader);

	if (!ghci_check_pkt(command, 4u, 0u))
		return;
	ghci_sync_session_state(command->tag);
	if (!ghci_require_gfx(command))
		return;
	if (((hw_read(HW_DEVICE_CAPS) >> 28) & 1u) == 0u) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	if (in_render_pass == 0u || gx > 65535u || gy > 65535u || gz > 65535u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (gx == 0u || gy == 0u || gz == 0u)
		return;
	{
		uint32_t grid[3];
		int err;
		grid[0] = gx;
		grid[1] = gy;
		grid[2] = gz;
		fw_emit_begin_hw(command->tag);
		fw_emit_set(GHCI_S_CS_BASE, (uint32_t)bound_ms_va);
		fw_emit_set(GHCI_S_CS_BASE_HI, (uint32_t)(bound_ms_va >> 32));
		fw_emit_set(GHCI_S_CS_WORDS, bound_ms_limits);
		fw_emit_set(GHCI_S_WG_SIZE, bound_ms_wg_size);
		fw_emit_set(GHCI_S_LDS_BYTES, bound_ms_lds_bytes);
		err = ghci_emit_draw_op_mv(command->tag, 1, grid);
		(void)fw_emit_end();
		if (err != 0)
			command->status = err;
	}
}

void
fw_cmd_load_const_packet(
	struct fw_command *command)
{
	uint32_t offset_dwords = fw_reader_u32(command->reader);
	uint32_t count_dwords = fw_reader_u32(command->reader);
	uint32_t actual_dwords = sec_hdr_active ?
		(GHCI_HEADER_DWORDS(sec_hdr_val) - 1u) :
		hw_read(HW_PKT_DWORDS);
	uint32_t hdr_flags = ghci_hdr_flags();
	uint32_t max_cnt = 32u;
	uint32_t i;

	if (command->reader->error || actual_dwords != (2u + count_dwords)) {
		command->status = FW_VK_ERROR_FORMAT_NOT_SUPPORTED;
		return;
	}
	if ((hdr_flags & ~GHCI_LOAD_CONST_FLAG_INLINE_UBO) != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if ((hdr_flags & GHCI_LOAD_CONST_FLAG_INLINE_UBO) != 0u) {
		if (!ghci_is_v11() || ((ghci_ext_cap_feature2() & GHCI_CAP2_INLINE_UNIFORM_BLOCK) == 0u)) {
			command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
			return;
		}
		max_cnt = 64u;
	}
	if (count_dwords == 0u || count_dwords > max_cnt ||
	    (offset_dwords + count_dwords) < offset_dwords ||
	    (offset_dwords + count_dwords) > 512u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	ghci_sync_session_state(command->tag);
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	if (sec_hdr_active != 0u) {
		fw_emit_begin_hw(command->tag);
		fw_emit_set(GHCI_S_LC_OFFSET, offset_dwords);
		for (i = 0u; i < count_dwords; i++)
			fw_emit_set(GHCI_S_LC_DATA, fw_reader_u32(command->reader));
		(void)fw_emit_end();
		return;
	}
	for (i = 0u; i < count_dwords; i++)
		(void)fw_reader_u32(command->reader);
}

static int
ghci_sec_translate_u32(
	uint64_t va,
	uint32_t *out,
	int *status_out)
{
	uint64_t pa = va;
	uint32_t dflags = 0u, old_mode;
	int err;

	if (fw_mmu_walker_present()) {
		int tr = fw_mmu_translate_ex(bound_session_id, va, 0, &pa, &dflags);
		if (tr != 0) {
			*status_out = (tr == -2) ? -101 : -100;
			return -1;
		}
	} else if (fw_prot_present()) {
		if (fw_prot_check_read(bound_session_id, va, 4u) != 0) {
			*status_out = -102;
			return -1;
		}
	}
	old_mode = fw_dma_mode(dflags);
	err = fw_copy_in64(pa, out, 4u);
	(void)fw_dma_mode(old_mode);
	if (err != 0) {
		*status_out = FW_VK_ERROR_DEVICE_LOST;
		return -1;
	}
	return 0;
}

/*
 * CMD_EXECUTE_COMMANDS (0x32): UMA Zero-Copy Secondary Command Stream Fetch
 */
void
fw_cmd_execute_commands_packet(
	struct fw_command *command)
{
	static uint32_t sec_depth = 0;
	uint64_t secondary_va;
	uint32_t command_dwords;
	uint64_t cur_va;
	uint32_t rem_dwords;
	struct fw_reader sec_reader;
	struct fw_command sub_cmd;
	uint32_t hdr;
	uint32_t opcode;
	uint32_t dw_count;

	secondary_va = fw_reader_u64(command->reader);
	command_dwords = fw_reader_u32(command->reader);
	if (!ghci_check_pkt(command, 4u, 0u))
		return;
	ghci_sync_session_state(command->tag);
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	if (sec_depth != 0u || (secondary_va & 0x3Fu) != 0ull ||
	    ghci_va_oob(secondary_va) ||
	    command_dwords > 0x0FFFFFFFu) {
		command->status = FW_VK_ERROR_UNKNOWN;
		command->stop = 1;
		return;
	}
	if (command_dwords == 0u)
		return;

	sec_depth++;
	ghci_fault_va_clear();
	cur_va = secondary_va;
	rem_dwords = command_dwords;
	while (rem_dwords > 0u) {
		uint64_t sec_pa = cur_va;
		uint32_t pay_dwords;
		int tr_st = FW_VK_SUCCESS;

		if (ghci_sec_translate_u32(cur_va, &hdr, &tr_st) != 0) {
			ghci_fault_va_set(cur_va);
			command->status = tr_st;
			command->stop = 1;
			break;
		}
		opcode = GHCI_HEADER_OPCODE(hdr);
		dw_count = GHCI_HEADER_DWORDS(hdr);
		if (dw_count < 1u || dw_count > rem_dwords) {
			ghci_fault_va_set(cur_va);
			command->status = FW_VK_ERROR_FORMAT_NOT_SUPPORTED;
			command->stop = 1;
			break;
		}
		if ((opcode >= 0x10u && opcode <= 0x18u) || (opcode >= 0x50u && opcode <= 0x59u) ||
		    opcode == GHCI_CMD_FENCE || opcode == GHCI_CMD_WAIT_FENCE ||
		    (opcode == GHCI_CMD_WRITE_TIMESTAMP && ((hdr >> 16) & 1u) != 0u)) {
			ghci_fault_va_set(cur_va);
			command->status = -102;
			command->stop = 1;
			break;
		}
		if (opcode == GHCI_CMD_EXECUTE_COMMANDS) {
			ghci_fault_va_set(cur_va);
			command->aux = 0x0001;
			command->status = FW_VK_ERROR_UNKNOWN;
			command->stop = 1;
			break;
		}
		if ((opcode == GHCI_CMD_DISPATCH_BASE || opcode == GHCI_CMD_BARRIER2) && !ghci_is_v11()) {
			ghci_fault_va_set(cur_va);
			command->status = FW_VK_ERROR_UNKNOWN;
			command->stop = 1;
			break;
		}
		{
			uint32_t units = hw_read(HW_UNITS);
			uint32_t dev_caps = hw_read(HW_DEVICE_CAPS);
			int absent = 0;
			if (opcode == 0x2Eu &&
			    (((units & (1u << 6)) == 0u) || ((dev_caps & (1u << 3)) == 0u)))
				absent = 1;
			else if (opcode == 0x29u &&
			    (((units & 0x1Cu) != 0x1Cu) || ((units & (1u << 6)) == 0u) ||
			     ((dev_caps & (1u << 3)) == 0u) ||
			     (((hdr >> 17) & 1u) != 0u && ghci_is_v11() &&
			      ((ghci_ext_cap_feature2() & GHCI_CAP2_DRAW_INDIRECT_COUNT) == 0u))))
				absent = 1;
			else if (opcode == 0x2Au && (((units & 0x1Cu) != 0x1Cu) || ((units & (1u << 6)) == 0u) || (((dev_caps >> 28) & 1u) == 0u)))
				absent = 1;
			else if (opcode == 0x2Du && ((units & (1u << 6)) == 0u ||
			         (((hdr >> 16) & 1u) != 0u && (!ghci_is_v11() || ((ghci_ext_cap_feature2() & GHCI_CAP2_INLINE_UNIFORM_BLOCK) == 0u)))))
				absent = 1;
			else if ((opcode == 0x20u || opcode == 0x23u) &&
			         ((units & (1u << 6)) == 0u))
				absent = 1;
			else if ((opcode >= 0x20u && opcode <= 0x2Eu) &&
			         (((units & 0x1Cu) != 0x1Cu) || ((units & (1u << 6)) == 0u)))
				absent = 1;
			else if ((opcode == 0x2Fu || opcode == 0x30u) && ((units & (1u << 6)) == 0u))
				absent = 1;
			else if (opcode == 0x38u && ((ghci_ext_cap_feature2() & GHCI_CAP2_SYNC2) == 0u))
				absent = 1;
			else if ((opcode == 0x36u || opcode == 0x37u) && ((units & (1u << 4)) == 0u))
				absent = 1;
			if (absent) {
				ghci_fault_va_set(cur_va);
				command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
				command->stop = 1;
				break;
			}
		}
		pay_dwords = dw_count - 1u;
		if (opcode != GHCI_CMD_NOP) {
			uint64_t pay_va = cur_va + 4ull;
			uint64_t pay_pa = pay_va;
			uint32_t pay_dflags = 0u;
			int cross_page = ((pay_va & 0xFFFull) + (uint64_t)pay_dwords * 4ull) > 4096ull;
			if (pay_dwords > 0u) {
				if (fw_mmu_walker_present()) {
					int tr = fw_mmu_translate_ex(bound_session_id, pay_va, 0, &pay_pa, &pay_dflags);
					if (tr != 0) {
						ghci_fault_va_set(cur_va);
						command->status = (tr == -2) ? -101 : -100;
						command->stop = 1;
						break;
					}
				} else if (fw_prot_present()) {
					if (fw_prot_check_read(bound_session_id, pay_va, pay_dwords * 4u) != 0) {
						ghci_fault_va_set(cur_va);
						command->status = -102;
						command->stop = 1;
						break;
					}
				}
			}
			if (pay_dwords > 0u && (cross_page || pay_dflags != 0u)) {
				static uint32_t sec_pay_buf[2][512];
				uint32_t *pay_buf = sec_pay_buf[sec_depth - 1u];
				uint32_t k;
				if (pay_dwords > 512u) {
					ghci_fault_va_set(cur_va);
					command->status = FW_VK_ERROR_OUT_OF_DEVICE_MEMORY;
					command->stop = 1;
					break;
				}
				for (k = 0u; k < pay_dwords; k++) {
					if (ghci_sec_translate_u32(pay_va + (uint64_t)k * 4ull, &pay_buf[k], &tr_st) != 0) {
						ghci_fault_va_set(cur_va);
						command->status = tr_st;
						command->stop = 1;
						break;
					}
				}
				if (command->stop)
					break;
				fw_reader_init_mem(&sec_reader, pay_buf, pay_dwords * 4u);
			} else {
				fw_reader_init(&sec_reader, pay_pa, pay_dwords * 4u);
			}
			{
				uint32_t prev_sec_hdr_active = sec_hdr_active;
				uint32_t prev_sec_hdr_val = sec_hdr_val;
				sec_hdr_active = 1u;
				sec_hdr_val = hdr;
				sub_cmd.number = opcode;
				sub_cmd.tag = command->tag;
				sub_cmd.reader = &sec_reader;
				sub_cmd.stop = 0;
				sub_cmd.aux = 0;
				sub_cmd.status = FW_VK_SUCCESS;
				fw_command_decode(&sub_cmd);
				sec_hdr_active = prev_sec_hdr_active;
				sec_hdr_val = prev_sec_hdr_val;
			}
			if (sub_cmd.status != FW_VK_SUCCESS || sub_cmd.stop) {
				ghci_fault_va_set(cur_va);
				command->aux = sub_cmd.aux;
				command->status = sub_cmd.status;
				command->stop = 1;
				break;
			}
		}
		(void)sec_pa;
		cur_va += (uint64_t)dw_count * 4ull;
		rem_dwords -= dw_count;
	}
	if (command->status == FW_VK_SUCCESS)
		ghci_fault_va_clear();
	sec_depth--;
}

/*
 * CMD_VM_MAP (0x10): 16 dwords
 */
void
fw_cmd_vm_map_packet(
	struct fw_command *command)
{
	uint32_t session_id = fw_reader_u32(command->reader);
	uint32_t flags = fw_reader_u32(command->reader);
	uint32_t reserved0 = fw_reader_u32(command->reader);
	uint64_t gpu_va = fw_reader_u64(command->reader);
	uint64_t phys_addr = fw_reader_u64(command->reader);
	uint64_t size_bytes = fw_reader_u64(command->reader);
	uint64_t pt_mem_pa = fw_reader_u64(command->reader);
	uint32_t pt_mem_bytes = fw_reader_u32(command->reader);
	uint32_t reserved1 = fw_reader_u32(command->reader);
	uint64_t comp_pa = fw_reader_u64(command->reader);
	GhciVmMapComp comp;
	int error;

	if (!ghci_check_pkt(command, 16u, 0u))
		return;
	if (fw_mmu_walker_present() && !mmu_enabled) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if ((flags & GHCI_VM_FLAG_PROTECTED) != 0u && !fw_mmu_pmem_enabled()) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	if ((session_id >> 16) != 0u || (flags & ~0x3Fu) != 0u ||
	    (!fw_mmu_walker_present() && (flags & GHCI_VM_FLAG_READ) == 0u) ||
	    ((flags & GHCI_VM_FLAG_PROTECTED) != 0u &&
	     (session_id == GHCI_SESSION_KERNEL || session_id == GHCI_SESSION_ALL)) ||
	    reserved0 != 0u || reserved1 != 0u ||
	    (!fw_mmu_walker_present() && (pt_mem_pa != 0u || pt_mem_bytes != 0u)) ||
	    (fw_mmu_walker_present() && pt_mem_bytes != 0u &&
	     (pt_mem_pa == 0ull || !ghci_pt_pa_valid(pt_mem_pa, pt_mem_bytes) || (pt_mem_pa & 0xFFFu) != 0u ||
	      (pt_mem_bytes & 0xFFFu) != 0u)) ||
	    !ghci_pa_valid(comp_pa, 32u) || (comp_pa & 0x1Fu) != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}

	if (fw_mmu_walker_present()) {
		uint32_t req_pt_bytes;
		fw_mmu_set_pt_mem(pt_mem_pa, pt_mem_bytes);
		error = fw_mmu_map(session_id, flags, gpu_va, phys_addr, size_bytes);
		memset(&comp, 0, sizeof(comp));
		if (error == 0)
			comp.used_bytes = fw_mmu_used_pt_mem();
		req_pt_bytes = fw_mmu_required_pt_mem();
		fw_mmu_set_pt_mem(0u, 0u);
		if (error == FW_VK_ERROR_OUT_OF_DEVICE_MEMORY) {
			comp.status = GHCI_VM_MAP_NEED_PT_MEM;
			comp.required_bytes = req_pt_bytes;
			comp.required_align = 4096u;
		}
	} else if (fw_prot_present()) {
		memset(&comp, 0, sizeof(comp));
		error = fw_prot_vm_map(session_id, flags, gpu_va, phys_addr, size_bytes);
	} else {
		uint64_t end_va = gpu_va + size_bytes;
		uint64_t end_pa = phys_addr + size_bytes;
		memset(&comp, 0, sizeof(comp));
		if (session_id != GHCI_SESSION_ALL ||
		    (gpu_va & 0xFFFu) != 0u || (phys_addr & 0xFFFu) != 0u ||
		    (size_bytes & 0xFFFu) != 0u || size_bytes == 0u ||
		    end_va < gpu_va || end_pa < phys_addr ||
		    ghci_va_oob(end_va - 1ull) ||
		    !ghci_pa_valid(gpu_va, size_bytes) ||
		    gpu_va != phys_addr ||
		    flags != (GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE)) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
		error = GHCI_VM_MAP_OK;
	}

	if (error == 0) {
		comp.status = GHCI_VM_MAP_OK;
	} else if (error > 0) {
		comp.status = (uint32_t)error;
	} else if (error == FW_VK_ERROR_OUT_OF_DEVICE_MEMORY) {
		comp.status = GHCI_VM_MAP_NEED_PT_MEM;
		if (comp.required_bytes == 0u)
			comp.required_bytes = fw_mmu_required_pt_mem();
		comp.required_align = 4096u;
	} else if (error == FW_VK_ERROR_FEATURE_NOT_PRESENT) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	} else if (error == FW_VK_ERROR_DEVICE_LOST) {
		command->status = FW_VK_ERROR_DEVICE_LOST;
		return;
	} else {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (fw_copy_out64_nc(comp_pa, &comp, sizeof(comp)) != 0) {
		command->status = FW_VK_ERROR_DEVICE_LOST;
		return;
	}
}

/*
 * CMD_VM_UNMAP (0x11): 12 dwords
 */
void
fw_cmd_vm_unmap_packet(
	struct fw_command *command)
{
	uint32_t session_id = fw_reader_u32(command->reader);
	uint32_t flags = fw_reader_u32(command->reader);
	uint32_t reserved0 = fw_reader_u32(command->reader);
	uint64_t gpu_va = fw_reader_u64(command->reader);
	uint64_t size_bytes = fw_reader_u64(command->reader);
	uint64_t comp_pa = fw_reader_u64(command->reader);
	uint32_t comp_bytes = fw_reader_u32(command->reader);
	uint32_t reserved1 = fw_reader_u32(command->reader);
	uint32_t comp_hdr[4];
	uint32_t freed_total = 0u;
	uint32_t max_entries = (comp_bytes >= 16u) ? ((comp_bytes - 16u) / 16u) : 0u;
	int error;

	if (!ghci_check_pkt(command, 12u, 0u))
		return;
	if ((fw_mmu_walker_present() && !mmu_enabled) ||
	    (session_id >> 16) != 0u || flags != 0u ||
	    reserved0 != 0u || reserved1 != 0u ||
	    !ghci_pa_valid(comp_pa, comp_bytes) || (comp_pa & 0x3Fu) != 0u ||
	    comp_bytes < 64u || (comp_bytes & 0x3Fu) != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}

	if (fw_mmu_walker_present()) {
		error = fw_mmu_unmap_ex(session_id, flags, gpu_va, size_bytes, comp_pa, max_entries, &freed_total);
	} else if (fw_prot_present()) {
		error = fw_prot_vm_unmap(session_id, flags, gpu_va, size_bytes);
	} else {
		uint64_t end_va = gpu_va + size_bytes;
		if (session_id != GHCI_SESSION_ALL ||
		    (gpu_va & 0xFFFu) != 0u || (size_bytes & 0xFFFu) != 0u || size_bytes == 0u ||
		    end_va < gpu_va || ghci_va_oob(end_va - 1ull) ||
		    !ghci_pa_valid(gpu_va, size_bytes)) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
		error = GHCI_VM_UNMAP_OK;
	}

	if (error < 0 && error != FW_VK_ERROR_OUT_OF_DEVICE_MEMORY) {
		command->status = (error == FW_VK_ERROR_DEVICE_LOST) ?
			FW_VK_ERROR_DEVICE_LOST : FW_VK_ERROR_UNKNOWN;
		return;
	}
	comp_hdr[0] = (error >= 0) ? (uint32_t)error : GHCI_VM_UNMAP_NEED_BUF;
	comp_hdr[1] = freed_total;
	comp_hdr[2] = (error >= 0) ? ((freed_total <= max_entries) ? freed_total : max_entries) : 0u;
	comp_hdr[3] = (error < 0) ? ((16u + 16u * freed_total + 63u) & ~63u) : 0u;
	if (fw_copy_out64_nc(comp_pa, comp_hdr, sizeof(comp_hdr)) != 0) {
		command->status = FW_VK_ERROR_DEVICE_LOST;
		return;
	}
}

/*
 * CMD_SESSION_OPEN (0x12): 6 dwords
 */
void
fw_cmd_session_open_packet(
	struct fw_command *command)
{
	uint32_t session_id = fw_reader_u32(command->reader);
	uint32_t flags = fw_reader_u32(command->reader);
	uint64_t init_pt_pa = fw_reader_u64(command->reader);
	uint32_t init_pt_bytes = fw_reader_u32(command->reader);
	uint32_t slot;
	int is_prot, error;

	if (!ghci_check_pkt(command, 6u, 0u))
		return;
	if (!fw_mmu_walker_present() && !fw_prot_present()) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	if (fw_mmu_walker_present() && !mmu_enabled) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	is_prot = ((flags & GHCI_SESSION_FLAG_PROTECTED) != 0u) ? 1 : 0;
	if (is_prot && !fw_mmu_pmem_enabled()) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	if ((flags & ~GHCI_SESSION_FLAG_PROTECTED) != 0u || (session_id >> 16) != 0u ||
	    session_id == GHCI_SESSION_KERNEL || session_id >= GHCI_SESSION_ALL) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (fw_mmu_walker_present()) {
		if (init_pt_pa == 0u || !ghci_pt_pa_valid(init_pt_pa, 4096u) ||
		    (init_pt_pa & 0xFFFu) != 0u || init_pt_bytes < 4096u) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
	} else if (init_pt_pa != 0u || init_pt_bytes != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	error = fw_session_open(session_id, 0u);
	if (error != 0) {
		if (fw_prot_slot(session_id) != 0u || fw_mmu_hw_slot(session_id) != 0u)
			command->aux = 0x0020;
		command->status = FW_VK_ERROR_INITIALIZATION_FAILED;
		return;
	}
	if (fw_prot_present()) {
		error = fw_prot_open(session_id);
		if (error != 0) {
			fw_session_close(session_id);
			command->status = (error == -3) ? FW_VK_ERROR_UNKNOWN : FW_VK_ERROR_OUT_OF_DEVICE_MEMORY;
			return;
		}
	}
	if (fw_mmu_walker_present()) {
		error = fw_mmu_session_open_pt_ex(session_id, init_pt_pa, is_prot);
		if (error != 0) {
			fw_prot_close(session_id);
			fw_session_close(session_id);
			command->status = (error == FW_VK_ERROR_DEVICE_LOST) ?
				FW_VK_ERROR_DEVICE_LOST :
				((error == FW_VK_ERROR_FEATURE_NOT_PRESENT) ?
				 FW_VK_ERROR_FEATURE_NOT_PRESENT : FW_VK_ERROR_UNKNOWN);
			return;
		}
	}
	ghci_fault_session_reset(session_id);
	slot = fw_prot_present() ? fw_prot_slot(session_id) : fw_mmu_hw_slot(session_id);
	fw_emit_begin_hw(command->tag);
	fw_emit_set(0x1FDu, ((slot & 0x1Fu) << 16) | (session_id & 0xFFFFu));
	(void)fw_emit_end();
}

/*
 * CMD_SESSION_CLOSE (0x13): 2 dwords
 */
void
fw_cmd_session_close_packet(
	struct fw_command *command)
{
	uint32_t session_id = fw_reader_u32(command->reader);
	if (!ghci_check_pkt(command, 2u, 0u))
		return;
	if (!fw_mmu_walker_present() && !fw_prot_present()) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	if ((fw_mmu_walker_present() && !mmu_enabled) ||
	    (session_id >> 16) != 0u ||
	    session_id == GHCI_SESSION_KERNEL || session_id >= GHCI_SESSION_ALL) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (fw_prot_slot(session_id) != 0u && fw_prot_drain() != 0) {
		command->status = FW_VK_ERROR_DEVICE_LOST;
		return;
	}
	if (fw_mmu_walker_present() && fw_mmu_hw_slot(session_id) != 0u)
		(void)fw_wait_units();
	ghci_fault_poll();
	fw_session_close(session_id);
	fw_prot_close(session_id);
	fw_mmu_session_close(session_id);
	ghci_fault_session_reset(session_id);
	if (session_id == bound_session_id) {
		bound_session_dropped = 1u;
		in_render_pass = 0u;
		bound_rp_resolve_va = 0ull;
		bound_rp_ds_rsv_va = 0ull;
	}
	fw_emit_begin_hw(command->tag);
	fw_emit_set(0x1FEu, session_id);
	(void)fw_emit_end();
}

/*
 * CMD_BIND_SESSION (0x14): 2 dwords
 */
void
fw_cmd_bind_session_packet(
	struct fw_command *command)
{
	uint32_t session_id = fw_reader_u32(command->reader);
	if (!ghci_check_pkt(command, 2u, 0u))
		return;
	if ((fw_mmu_walker_present() && !mmu_enabled) ||
	    (session_id >> 16) != 0u || session_id >= GHCI_SESSION_ALL) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (session_id != GHCI_SESSION_KERNEL && !fw_mmu_walker_present() && !fw_prot_present()) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (in_render_pass != 0u && !bound_session_dropped) {
		/* Implicitly close open RP (StoreOp = DontCare, no resolve). */
		in_render_pass = 0u;
		bound_rp_resolve_va = 0ull;
		bound_rp_ds_rsv_va = 0ull;
		if (bound_session_id == GHCI_SESSION_KERNEL) {
			command->aux = 0x0002u;
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
		/* Outgoing client session: fault ONLY outgoing client session (NEVER Session 0) and complete bind. */
		{
			uint32_t prev_sid = bound_session_id;
			uint64_t pkt_va = (((uint64_t)hw_read(HW_PKT_ADDR_HI) << 32) |
				(uint64_t)hw_read(HW_PKT_ADDR)) - 4ull;
			fw_ghci_mark_faulted_session(prev_sid);
			if (ghci_fault_log_write(prev_sid, pkt_va, 1u | (0x0002u << 20)) != 0)
				return;
			hw_write(HW_FAULT_ADDR_OVR_LO, (uint32_t)pkt_va);
			hw_write(HW_FAULT_ADDR_OVR_HI, (uint32_t)(pkt_va >> 32));
			hw_write(HW_FAULT_SYNDROME, 0x0002u);
			hw_write(HW_UOP_LAST, (0x3Fu << 24) | (1u << 16) | (1u << 8));
		}
	}
	in_render_pass = 0u;
	bound_session_dropped = 0u;
	bound_session_id = session_id;
	if (session_id != GHCI_SESSION_KERNEL) {
		if ((fw_prot_present() && (fw_prot_slot(session_id) == 0u || fw_prot_is_faulted(session_id))) ||
		    (fw_mmu_walker_present() && (fw_mmu_hw_slot(session_id) == 0u || fw_mmu_is_faulted(session_id)))) {
			/* Closed or faulted session: do not fault; drop subsequent draws/dispatches. */
			bound_session_dropped = 1u;
		}
	}
	{
		uint32_t old_epoch;
		uint32_t spin = 0u;

		ghci_bind_epoch_init();
		old_epoch = hw_read(HW_BIND_EPOCH);
		ghci_reset_all_state(command->tag, session_id, 1);
		last_bind_epoch++;
		while (hw_read(HW_BIND_EPOCH) == old_epoch && spin < 1000000u)
			spin++;
	}
}

/*
 * CMD_FAULT_LOG_SETUP (0x16): 7 dwords
 */
void
fw_cmd_fault_log_setup_packet(
	struct fw_command *command)
{
	uint32_t hdr_flags = ghci_hdr_flags();
	uint64_t ring_pa = fw_reader_u64(command->reader);
	uint32_t capacity = fw_reader_u32(command->reader);
	uint32_t reserved = fw_reader_u32(command->reader);
	uint64_t comp_pa = fw_reader_u64(command->reader);
	uint32_t en = (hdr_flags & 1u) != 0u;
	uint32_t comp_wr = (hdr_flags >> 8) & 1u;

	if (!ghci_check_pkt(command, 7u, 0x0101u))
		return;
	if (!fw_mmu_walker_present() && !fw_prot_present()) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	if (reserved != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (en) {
		if (!ghci_pa_valid(ring_pa, (uint64_t)capacity * sizeof(GhciFaultRecord)) ||
		    (ring_pa & 0x1Fu) != 0u ||
		    capacity < 2u || (capacity & (capacity - 1u)) != 0u) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
	} else if (capacity != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (comp_wr != 0u) {
		uint64_t seq = fault_log_next_seq;
		if (!ghci_pa_valid(comp_pa, sizeof(seq)) || (comp_pa & 7u) != 0u) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
		if (fw_copy_out64_nc(comp_pa, &seq, sizeof(seq)) != 0) {
			command->status = FW_VK_ERROR_DEVICE_LOST;
			return;
		}
	}
	fault_log_enabled = en;
	fault_log_setup_seq = fault_log_next_seq;
	fault_log_ring_pa = en ? ring_pa : 0ull;
	fault_log_capacity = en ? capacity : 0u;
	hw_write(HW_FAULT_LOG_CTL, en ? 1u : 0u);
}

static uint64_t
ghci_read_cycle64(void)
{
	uint32_t hi0, lo, hi1;
	do {
		hi0 = hw_read(HW_TS_HI);
		lo = hw_read(HW_TS_LO);
		hi1 = hw_read(HW_TS_HI);
	} while (hi0 != hi1);
	if (hi1 == 0u && lo == 0u) {
		do {
			hi0 = hw_read(HW_CYCLE_HI);
			lo = hw_read(HW_CYCLE);
			hi1 = hw_read(HW_CYCLE_HI);
		} while (hi0 != hi1);
	}
	return ((uint64_t)hi1 << 32) | (uint64_t)lo;
}

static uint32_t
ghci_pa_valid(uint64_t pa, uint64_t bytes)
{
	uint32_t boot = hw_read(HW_BOOT_CAPS);
	uint32_t pa_bits = (boot != 0u) ? (40u + ((boot >> 12) & 0xFu)) : 40u;
	uint64_t vram_base = (uint64_t)hw_read(HW_LOCAL_BASE);
	uint64_t vram_size = (uint64_t)hw_read(HW_LOCAL_BYTES);
	uint64_t host_lim = (uint64_t)hw_read(HW_HOST_LIMIT);
	if (bytes != 0ull && (pa + bytes) < pa)
		return 0u;
	if (pa_bits < 64u) {
		uint64_t last = (bytes != 0ull) ? (pa + bytes - 1ull) : pa;
		if ((last >> pa_bits) != 0ull)
			return 0u;
	}
	if (fw_mmu_pmem_overlaps(pa, bytes ? bytes : 1ull))
		return 0u;
	if ((pa >> 32) == 0ull && bytes != 0ull && (pa + bytes) < pa)
		return 0u;
	if (vram_size != 0ull) {
		if (pa >= vram_base && pa < vram_base + vram_size) {
			if (bytes != 0ull && (pa + bytes) > (vram_base + vram_size))
				return 0u;
			return 1u;
		}
		if (pa < vram_base && bytes != 0ull && (pa + bytes) > vram_base)
			return 0u;
	}
	if (host_lim != 0ull && bytes != 0ull && (pa + bytes) > host_lim)
		return 0u;
	if (host_lim != 0ull && bytes == 0ull && pa >= host_lim)
		return 0u;
	return 1u;
}

static uint32_t
ghci_pt_pa_valid(uint64_t pa, uint64_t bytes)
{
	uint64_t vram_base = (uint64_t)hw_read(HW_LOCAL_BASE);
	uint64_t vram_size = (uint64_t)hw_read(HW_LOCAL_BYTES);
	if (!ghci_pa_valid(pa, bytes))
		return 0u;
	if (vram_size != 0ull &&
	    (pa < vram_base || (bytes != 0ull && (pa + bytes) > (vram_base + vram_size)) ||
	     (bytes == 0ull && pa >= (vram_base + vram_size))))
		return 0u;
	return 1u;
}

uint32_t
ghci_bound_session(void)
{
	return bound_session_id;
}

void
ghci_fault_session_reset(
	uint32_t sid)
{
	uint32_t i;
	uint16_t s16 = (uint16_t)(sid & 0xFFFFu);

	if (s16 == 0u)
		return;
	for (i = 0u; i < GHCI_FAULT_REPORTED_SLOTS; i++) {
		if (fault_reported_sids[i] == s16)
			fault_reported_sids[i] = 0u;
	}
}

int
ghci_fault_log_write(uint32_t sid, uint64_t addr, uint32_t info_word)
{
	uint16_t s16 = (uint16_t)(sid & 0xFFFFu);
	uint32_t i;
	int free_idx = -1;

	if (s16 == 0u)
		return 0;
	/* At most one GhciFaultRecord per client session between open and close (§10). */
	for (i = 0u; i < GHCI_FAULT_REPORTED_SLOTS; i++) {
		if (fault_reported_sids[i] == s16)
			return 0;
		if (free_idx < 0 && fault_reported_sids[i] == 0u)
			free_idx = (int)i;
	}
	if (free_idx >= 0)
		fault_reported_sids[free_idx] = s16;

	if (fault_log_enabled && fault_log_ring_pa != 0ull && fault_log_capacity >= 2u) {
		GhciFaultRecord rec;
		uint32_t idx = (uint32_t)((fault_log_next_seq - fault_log_setup_seq) & (fault_log_capacity - 1u));
		uint64_t rec_pa = fault_log_ring_pa + (uint64_t)idx * sizeof(GhciFaultRecord);
		rec.seq = fault_log_next_seq++;
		rec.fault_addr = addr;
		rec.timestamp = ghci_read_cycle64();
		rec.session_id = s16;
		rec.fault_info_word = info_word;
		if (fw_copy_out64_nc(rec_pa, &rec, sizeof(rec)) != 0) {
			hw_write(HW_FAULT_ADDR_OVR_LO, (uint32_t)rec_pa);
			hw_write(HW_FAULT_ADDR_OVR_HI, (uint32_t)(rec_pa >> 32));
			hw_write(HW_ASYNC_FAULT, 5u); /* GHCI_FAULT_KIND_AXI_ERROR */
			return -1;
		}
		hw_write(HW_FAULT_LOG_CTL, 3u);
	}
	return 0;
}

void
ghci_fault_poll(void)
{
	uint32_t st, hw_slot, sid, cfi, cfs;
	uint64_t va;

	if (fw_mmu_walker_present()) {
		st = hw_read(HW_MMU_STATUS);
		if ((st & 1u) != 0u) {
			uint32_t mc_cli = (st >> 9) & 0xFu;
			uint32_t unit = 0u;
			uint32_t wr = (st >> 13) & 1u;
			va = ((uint64_t)hw_read(HW_MMU_FAULT_VA_HI) << 32) | hw_read(HW_MMU_FAULT_VA);
			hw_write(HW_MMU_STATUS, st);
			hw_slot = (st >> 5) & 0xFu;
			sid = fw_mmu_slot_session(hw_slot);
			if (sid != 0u) {
				fw_mmu_mark_faulted(sid);
				fw_prot_mark_faulted(sid);
				if (sid == bound_session_id) {
					bound_session_dropped = 1u;
					in_render_pass = 0u;
				}
			}
			{
				uint32_t units = hw_read(HW_UNITS);
				uint32_t idx = 0u;
				unit = 0u;
				if ((units & (1u << 1)) != 0u) { if (mc_cli == idx) unit = 6u; idx++; } /* BLT */
				if ((units & (1u << 2)) != 0u) { if (mc_cli == idx) unit = 1u; idx++; } /* VF */
				if ((units & (1u << 5)) != 0u) { if (mc_cli == idx) unit = 4u; idx++; } /* TU */
				if ((units & (1u << 4)) != 0u) { if (mc_cli == idx) unit = 5u; idx++; } /* ROP */
				if ((units & (1u << 6)) != 0u) { if (mc_cli == idx) unit = 2u; idx++; } /* ATOM -> SU */
				if (mc_cli >= idx && (units & (1u << 6)) != 0u) unit = 2u;              /* SU trunks */
			}
			ghci_fault_log_write(sid, va, ((st >> 1) & 0xFu) | (unit << 4) | (wr << 20));
		}
	}
	cfs = hw_read(HW_CLI_FAULT_SESS);
	if ((cfs & 1u) != 0u) {
		cfi = hw_read(HW_CLI_FAULT_INFO);
		va = ((uint64_t)hw_read(HW_CLI_FAULT_ADDR_HI) << 32) | hw_read(HW_CLI_FAULT_ADDR);
		hw_write(HW_CLI_FAULT_INFO, 1u);
		sid = cfs >> 16;
		if (sid != 0u) {
			fw_mmu_mark_faulted(sid);
			fw_prot_mark_faulted(sid);
			if (sid == bound_session_id) {
				bound_session_dropped = 1u;
				in_render_pass = 0u;
			}
		}
		ghci_fault_log_write(sid, va, cfi);
	}
}

/*
 * CMD_VM_QUERY_PT_MEM (0x17): 5 dwords
 */
void
fw_cmd_vm_query_pt_mem_packet(
	struct fw_command *command)
{
	uint64_t dst_pa = fw_reader_u64(command->reader);
	uint32_t dst_bytes = fw_reader_u32(command->reader);
	uint32_t reserved = fw_reader_u32(command->reader);
	GhciVmPtMemInfo info;

	if (!ghci_check_pkt(command, 5u, 0u))
		return;
	if (!fw_mmu_walker_present()) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	if (reserved != 0u || !ghci_pa_valid(dst_pa, dst_bytes) ||
	    (dst_pa & 0x3Fu) != 0u || dst_bytes < 64u || (dst_bytes & 0x3Fu) != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	memset(&info, 0, sizeof(info));
	info.struct_bytes = 64u;
	info.init_pt_bytes = 4096u;
	info.init_pt_align = 4096u;
	info.table_page_bytes = 4096u;
	info.table_page_align = 4096u;
	if (fw_copy_out64_nc(dst_pa, &info, sizeof(info)) != 0) {
		command->status = FW_VK_ERROR_DEVICE_LOST;
		return;
	}
}

/*
 * CMD_MMU_ENABLE (0x18): 6 dwords
 */
void
fw_cmd_mmu_enable_packet(
	struct fw_command *command)
{
	uint32_t flags = fw_reader_u32(command->reader);
	uint64_t init_pt_pa = fw_reader_u64(command->reader);
	uint32_t init_pt_bytes = fw_reader_u32(command->reader);
	uint32_t reserved = fw_reader_u32(command->reader);

	if (!ghci_check_pkt(command, 6u, 0u))
		return;
	if (!fw_mmu_walker_present()) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	if (mmu_enabled != 0u || flags != 0u || reserved != 0u ||
	    init_pt_pa == 0u || !ghci_pt_pa_valid(init_pt_pa, 4096u) ||
	    (init_pt_pa & 0xFFFu) != 0u || init_pt_bytes < 4096u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (fw_mmu_enable_root(init_pt_pa) != 0) {
		command->status = FW_VK_ERROR_DEVICE_LOST;
		return;
	}
	mmu_enabled = 1u;
	fw_emit_begin_hw(0u);
	fw_emit_set(0x1FBu, 1u);
	(void)fw_emit_end();
}

/*
 * CMD_BIND_VERTEX_BUFFERS (0x21): 2 + 4 * binding_count dwords
 */
void
fw_cmd_bind_vertex_buffers_packet(
	struct fw_command *command)
{
	uint32_t range;
	uint32_t first_b, count_b, i;

	ghci_sync_session_state(command->tag);
	range = fw_reader_u32(command->reader);
	if (command->reader->error) {
		command->status = FW_VK_ERROR_FORMAT_NOT_SUPPORTED;
		return;
	}
	first_b = range & 0xFFFFu;
	count_b = (range >> 16) & 0xFFFFu;
	if (!ghci_check_pkt(command, 2u + 4u * count_b, 0u))
		return;
	if (!ghci_require_gfx(command))
		return;
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	if (first_b + count_b > 16u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}

	for (i = 0u; i < count_b; i++) {
		uint64_t va = fw_reader_u64(command->reader);
		uint32_t sz = fw_reader_u32(command->reader);
		uint32_t stride = fw_reader_u32(command->reader);
		uint32_t slot = first_b + i;
		if (command->reader->error)
			return;
		if (ghci_va_oob(va) || (stride > 4095u && (stride != GHCI_STRIDE_FROM_PSO || slot >= 4u))) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
		bound_vb_va[slot] = va;
		bound_vb_size[slot] = sz;
		bound_vb_stride[slot] = stride;
	}

	fw_emit_begin_hw(command->tag);
	ghci_apply_vertex_attrs();
	(void)fw_emit_end();
}

/*
 * CMD_SET_DYNAMIC_STATE (0x26): 6 dwords
 */
void
fw_cmd_set_dynamic_state_packet(
	struct fw_command *command)
{
	uint32_t state_id, p0, p1, p2, p3;

	ghci_sync_session_state(command->tag);
	state_id = fw_reader_u32(command->reader);
	p0 = fw_reader_u32(command->reader);
	p1 = fw_reader_u32(command->reader);
	p2 = fw_reader_u32(command->reader);
	p3 = fw_reader_u32(command->reader);
	if (!ghci_check_pkt(command, 6u, 0u))
		return;
	if (!ghci_require_gfx(command))
		return;
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;

	int v11 = ghci_is_v11();
	int err = 0;

	fw_emit_begin_hw(command->tag);
	switch (state_id) {
	case GHCI_DYNAMIC_STATE_DEPTH_BIAS:
		if (p3 != 0u) { err = FW_VK_ERROR_UNKNOWN; break; }
		fw_emit_set(GHCI_S_DEPTH_BIAS_CONST, p0);
		fw_emit_set(GHCI_S_DEPTH_BIAS_SLOPE, p1);
		fw_emit_set(GHCI_S_DEPTH_BIAS_CLAMP, p2);
		break;
	case GHCI_DYNAMIC_STATE_BLEND_CONSTANTS:
		fw_emit_set(GHCI_S_BLEND_CONST_R + 0u, p0);
		fw_emit_set(GHCI_S_BLEND_CONST_R + 1u, p1);
		fw_emit_set(GHCI_S_BLEND_CONST_R + 2u, p2);
		fw_emit_set(GHCI_S_BLEND_CONST_R + 3u, p3);
		break;
	case GHCI_DYNAMIC_STATE_STENCIL_PARAMS:
		if ((p0 >> 24) != 0u || (p1 >> 24) != 0u || p2 != 0u || p3 != 0u) {
			err = FW_VK_ERROR_UNKNOWN; break;
		}
		bound_stencil_front = (bound_stencil_front & 0x07000000u) |
			((p0 >> 16) & 0xFFu) | ((p0 & 0xFFu) << 8) | (((p0 >> 8) & 0xFFu) << 16);
		bound_stencil_back = (bound_stencil_back & 0x07000000u) |
			((p1 >> 16) & 0xFFu) | ((p1 & 0xFFu) << 8) | (((p1 >> 8) & 0xFFu) << 16);
		fw_emit_set(GHCI_S_STENCIL_FRONT, bound_stencil_front);
		fw_emit_set(GHCI_S_STENCIL_BACK, bound_stencil_back);
		break;
	case GHCI_DYNAMIC_STATE_LINE_WIDTH:
		if (p1 != 0u || p2 != 0u || p3 != 0u) { err = FW_VK_ERROR_UNKNOWN; break; }
		{
			uint32_t exp = (p0 >> 23) & 0xFFu;
			uint32_t frac = p0 & 0x7FFFFFu;
			if ((p0 >> 31) != 0u || (exp == 0xFFu && frac != 0u) || p0 < 0x3F800000u)
				p0 = 0x3F800000u; /* clamp <= 1.0f / NaN -> 1.0f */
			else if (p0 > 0x417F0000u)
				p0 = 0x417F0000u; /* clamp > 15.9375f -> 15.9375f */
		}
		fw_emit_set(GHCI_S_LINE_WIDTH, p0);
		break;
	case GHCI_DYNAMIC_STATE_DEPTH_BOUNDS:
		if (!v11 || p3 != 0u || (p2 & ~0x103u) != 0u) { err = FW_VK_ERROR_UNKNOWN; break; }
		if ((p2 & 2u) != 0u && ((p2 >> 8) & 1u) != 0u &&
		    ((ghci_ext_cap_feature2() & GHCI_CAP2_DEPTH_BOUNDS) == 0u)) {
			err = FW_VK_ERROR_FEATURE_NOT_PRESENT; break;
		}
		if ((p2 & 1u) != 0u) {
			bound_depth_bounds_min = p0;
			bound_depth_bounds_max = p1;
			fw_emit_set(GHCI_S_DEPTH_BOUNDS_MIN, p0);
			fw_emit_set(GHCI_S_DEPTH_BOUNDS_MAX, p1);
		}
		if ((p2 & 2u) != 0u) {
			bound_depth_bounds_en = (p2 >> 8) & 1u;
			ghci_emit_depth_reg();
		}
		break;
	case GHCI_DYNAMIC_STATE_RASTER_EXT:
		if (!v11 || (p0 & ~0xFu) != 0u || (p1 & ~0x4027u) != 0u || p2 != 0u || p3 != 0u) {
			err = FW_VK_ERROR_UNKNOWN; break;
		}
		if (p0 & 1u) bound_raster_state = (bound_raster_state & ~3u) | (p1 & 3u);
		if (p0 & 2u) bound_raster_state = (bound_raster_state & ~(1u << 2)) | (p1 & (1u << 2));
		if (p0 & 4u) bound_raster_state = (bound_raster_state & ~(1u << 14)) | (p1 & (1u << 14));
		if (p0 & 8u) bound_raster_state = (bound_raster_state & ~(1u << 5)) | (p1 & (1u << 5));
		if (p0 & 3u)
			fw_emit_set(GHCI_S_CULL, (bound_raster_state & 3u) | ((((bound_raster_state >> 2) & 1u) ^ 1u) << 2));
		if (p0 & 12u)
			ghci_emit_rast_mode_reg();
		break;
	case GHCI_DYNAMIC_STATE_PRIMITIVE_EXT:
		if (!v11 || (p0 & ~3u) != 0u || (p1 & ~0xFFu) != 0u || p2 != 0u || p3 != 0u) {
			err = FW_VK_ERROR_UNKNOWN; break;
		}
		if (p0 & 1u) {
			uint32_t topo = p1 & 7u;
			uint32_t adj = (p1 >> 4) & 0xFu;
			uint32_t stages = ghci_cap_word(GHCI_CAP_W_SHADER_STAGES);
			if (adj != 0u) {
				if ((stages & GHCI_CAP_STAGE_GEOMETRY) == 0u) {
					err = FW_VK_ERROR_FEATURE_NOT_PRESENT; break;
				}
				if (adj < 6u || adj > 9u || topo != 0u) {
					err = FW_VK_ERROR_UNKNOWN; break;
				}
				bound_adj_topology = adj;
			} else {
				if (topo == 6u) { err = FW_VK_ERROR_UNKNOWN; break; }
				if (topo == 7u && (stages & GHCI_CAP_STAGE_TESSELLATION) == 0u) {
					err = FW_VK_ERROR_FEATURE_NOT_PRESENT; break;
				}
				bound_topology = topo;
				bound_adj_topology = 0u;
				fw_emit_set(GHCI_S_TOPOLOGY, bound_topology);
			}
		}
		if (p0 & 2u) {
			bound_prim_restart = (p1 >> 3) & 1u;
			fw_emit_set(GHCI_S_PRIM_RESTART, bound_prim_restart);
		}
		break;
	case GHCI_DYNAMIC_STATE_DEPTH_EXT:
		if (!v11 || (p0 & ~7u) != 0u || (p1 & ~0x1Fu) != 0u || p2 != 0u || p3 != 0u) {
			err = FW_VK_ERROR_UNKNOWN; break;
		}
		if (p0 & 1u) bound_ds_state = (bound_ds_state & ~1u) | (p1 & 1u);
		if (p0 & 2u) bound_ds_state = (bound_ds_state & ~2u) | (p1 & 2u);
		if (p0 & 4u) bound_ds_state = (bound_ds_state & ~(7u << 2)) | (p1 & (7u << 2));
		if (p0 != 0u)
			ghci_emit_depth_reg();
		break;
	case GHCI_DYNAMIC_STATE_STENCIL_EXT:
		if (!v11 || (p0 & ~7u) != 0u || (p1 & 0xC000001Fu) != 0u || p2 != 0u || p3 != 0u) {
			err = FW_VK_ERROR_UNKNOWN; break;
		}
		if (p0 & 1u) {
			bound_ds_state = (bound_ds_state & ~(1u << 5)) | (p1 & (1u << 5));
			ghci_emit_depth_reg();
		}
		if (p0 & 2u) {
			bound_stencil_ops_front = (p1 >> 6) & 0x1FFu;
			bound_stencil_front = (bound_stencil_front & 0x00FFFFFFu) | (((p1 >> 15) & 7u) << 24);
			fw_emit_set(GHCI_S_STENCIL_FRONT, bound_stencil_front);
		}
		if (p0 & 4u) {
			bound_stencil_ops_back = (p1 >> 18) & 0x1FFu;
			bound_stencil_back = (bound_stencil_back & 0x00FFFFFFu) | (((p1 >> 27) & 7u) << 24);
			fw_emit_set(GHCI_S_STENCIL_BACK, bound_stencil_back);
		}
		if (p0 & 6u)
			fw_emit_set(GHCI_S_STENCIL_OPS, bound_stencil_ops_front | (bound_stencil_ops_back << 16));
		break;
	case GHCI_DYNAMIC_STATE_VERTEX_STRIDE:
		if (!v11 || (p0 & ~0xFu) != 0u || p1 > 4095u || p2 != 0u || p3 != 0u) {
			err = FW_VK_ERROR_UNKNOWN; break;
		}
		bound_vb_stride[p0] = p1;
		{
			uint32_t ai;
			for (ai = 0u; ai < 16u; ai++) {
				uint32_t raw = bound_pso_attributes[ai];
				if (GHCI_VERTEX_ATTR_FORMAT(raw) != 0u && GHCI_VERTEX_ATTR_BINDING(raw) == p0)
					fw_emit_set(GHCI_S_VERTEX_STRIDE_DYN, 0x80000000u | (ai << 16) | (p1 & 0xFFFFu));
			}
			ghci_apply_vertex_attrs();
		}
		break;
	case GHCI_DYNAMIC_STATE_VIEWPORT_SCISSOR_CNT:
		if (!v11 || (p0 & ~3u) != 0u || (p1 >> 16) != 0u || p2 != 0u || p3 != 0u) {
			err = FW_VK_ERROR_UNKNOWN; break;
		}
		{
			uint32_t max_vp = ghci_max_viewports();
			uint32_t nv = p1 & 0xFFu;
			uint32_t ns = (p1 >> 8) & 0xFFu;
			if (((p0 & 1u) != 0u && (nv == 0u || nv > max_vp)) ||
			    ((p0 & 2u) != 0u && (ns == 0u || ns > max_vp))) {
				err = FW_VK_ERROR_UNKNOWN; break;
			}
			if (p0 & 1u) bound_active_vp_cnt = nv;
			if (p0 & 2u) bound_active_sc_cnt = ns;
			if (p0 != 0u)
				fw_emit_set(GHCI_S_VP_SC_CNT, (bound_active_sc_cnt << 8) | bound_active_vp_cnt);
		}
		break;
	case GHCI_DYNAMIC_STATE_YCBCR_TABLE:
		if (!v11) { err = FW_VK_ERROR_UNKNOWN; break; }
		if ((ghci_ext_cap_feature2() & GHCI_CAP2_SAMPLER_YCBCR) == 0u) {
			err = FW_VK_ERROR_FEATURE_NOT_PRESENT; break;
		}
		{
			uint64_t tva = ((uint64_t)p1 << 32) | (uint64_t)p0;
			if (p2 != 0u || p3 != 0u || (tva & 0x3Fu) != 0ull || ghci_va_oob(tva)) {
				err = FW_VK_ERROR_UNKNOWN; break;
			}
			bound_ycbcr_va = tva;
			fw_emit_set(GHCI_S_YCBCR_TBL_LO, p0);
			fw_emit_set(GHCI_S_YCBCR_TBL_HI, p1);
		}
		break;
	case GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_0:
	case GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_1:
	case GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_2:
	case GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_3:
	case GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_4:
	case GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_5:
	case GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_6:
	case GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_7:
		if (((ghci_ext_cap_feature() >> 15) & 1u) == 0u) {
			err = FW_VK_ERROR_FEATURE_NOT_PRESENT; break;
		}
		if (p1 != 0u || p2 != 0u || p3 != 0u || !ghci_blend_valid(p0)) {
			err = FW_VK_ERROR_UNKNOWN; break;
		}
		{
			uint32_t rt = state_id - GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_0;
			uint32_t sh = (rt & 3u) * 4u;
			uint32_t reg = (rt == 0u) ? GHCI_S_BLEND :
				       ((rt < 4u) ? (GHCI_S_BLEND1 + (rt - 1u)) : (GHCI_S_BLEND4 + (rt - 4u)));
			fw_emit_set(reg, ghci_pack_blend(p0));
			if (rt < 4u) {
				bound_write_mask0 = (bound_write_mask0 & ~(0xFu << sh)) | (((p0 >> 27) & 0xFu) << sh);
				fw_emit_set(GHCI_S_WRITE_MASK, bound_write_mask0);
			} else {
				bound_write_mask1 = (bound_write_mask1 & ~(0xFu << sh)) | (((p0 >> 27) & 0xFu) << sh);
				fw_emit_set(GHCI_S_WRITE_MASK1, bound_write_mask1);
			}
		}
		break;
	case GHCI_DYNAMIC_STATE_BORDER_COLOR_TABLE:
		if (p2 != 0u || p3 != 0u || (p0 & 0xFu) != 0u) { err = FW_VK_ERROR_UNKNOWN; break; }
		{
			uint64_t tva = ((uint64_t)p1 << 32) | (uint64_t)p0;
			if (tva != 0ull) {
				uint32_t tbl[64];
				uint32_t k;
				if (ghci_va_oob(tva)) { err = FW_VK_ERROR_UNKNOWN; break; }
				err = ghci_copy_in(tva, tbl, 256u);
				if (err != 0) break;
				fw_emit_set(GHCI_S_BORDER_IDX, 0u);
				for (k = 0u; k < 64u; k++)
					fw_emit_set(GHCI_S_BORDER_DATA, tbl[k]);
			}
		}
		break;
	default:
		err = FW_VK_ERROR_UNKNOWN;
		break;
	}
	if (err != 0)
		command->status = err;
	(void)fw_emit_end();
}

/*
 * CMD_DRAW_INDIRECT (0x29): 7 or 8 dwords
 */
void
fw_cmd_draw_indirect_packet(
	struct fw_command *command)
{
	uint32_t flags = ghci_hdr_flags();
	uint32_t indexed = flags & 1u;
	uint32_t has_count = (flags >> 1) & 1u;
	uint64_t buf_va, count_va = 0u;
	uint32_t offset, draw_count, stride, res = 0u, actual_count, i;

	ghci_sync_session_state(command->tag);
	buf_va = fw_reader_u64(command->reader);
	offset = fw_reader_u32(command->reader);
	draw_count = fw_reader_u32(command->reader);
	stride = fw_reader_u32(command->reader);
	if (has_count)
		count_va = fw_reader_u64(command->reader);
	else
		res = fw_reader_u32(command->reader);
	if (!ghci_check_pkt(command, has_count ? 8u : 7u, 3u))
		return;
	if (!ghci_require_gfx(command))
		return;
	if (((hw_read(HW_UNITS) & (1u << 6)) == 0u) ||
	    (((hw_read(HW_DEVICE_CAPS) >> 3) & 1u) == 0u) ||
	    (has_count && ghci_is_v11() && ((ghci_ext_cap_feature2() & GHCI_CAP2_DRAW_INDIRECT_COUNT) == 0u))) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	if (in_render_pass == 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (bound_topology == 7u) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	if (ghci_va_oob(buf_va) || (offset & 3u) != 0u ||
	    (draw_count > 1u && ((stride & 3u) != 0u || stride < (indexed ? 20u : 16u))) ||
	    (!has_count && res != 0u) ||
	    (has_count && (ghci_va_oob(count_va) || (count_va & 3u) != 0u)) ||
	    (indexed && bound_index_format == 0u)) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}

	actual_count = draw_count;
	if (actual_count == 0u)
		return;
	(void)fw_wait_units();
	if (has_count) {
		uint32_t mem_count = 0u;
		int err = ghci_copy_in(count_va, &mem_count, 4u);
		if (err != 0) {
			command->status = err;
			return;
		}
		if (mem_count < actual_count)
			actual_count = mem_count;
	}
	if (actual_count == 0u)
		return;

	fw_emit_begin_hw(command->tag);
	if (indexed) {
		fw_emit_set(GHCI_S_INDEX_BASE, (uint32_t)bound_index_base);
		fw_emit_set(GHCI_S_INDEX_BASE_HI, (uint32_t)(bound_index_base >> 32));
		fw_emit_set(GHCI_S_INDEX_FORMAT, bound_index_format);
	} else {
		fw_emit_set(GHCI_S_INDEX_FORMAT, 0u);
	}
	for (i = 0u; i < actual_count; i++) {
		uint32_t args[5];
		uint32_t arg_bytes = indexed ? 20u : 16u;
		int err = ghci_copy_in(buf_va + offset + (uint64_t)i * stride, args, arg_bytes);
		if (err != 0) {
			(void)fw_emit_end();
			command->status = err;
			return;
		}
		fw_emit_set(GHCI_S_COUNT, args[0]);
		fw_emit_set(GHCI_S_INSTANCE_COUNT, args[1]);
		fw_emit_set(GHCI_S_FIRST, args[2]);
		if (indexed) {
			fw_emit_set(GHCI_S_VERTEX_OFFSET, args[3]);
			fw_emit_set(GHCI_S_FIRST_INSTANCE, args[4]);
		} else {
			fw_emit_set(GHCI_S_VERTEX_OFFSET, 0u);
			fw_emit_set(GHCI_S_FIRST_INSTANCE, args[3]);
		}
		err = ghci_emit_draw_op_mv(command->tag, 0, NULL);
		if (err != 0) {
			(void)fw_emit_end();
			command->status = err;
			return;
		}
	}
	(void)fw_emit_end();
}

/*
 * CMD_DISPATCH_INDIRECT (0x2E): 6 dwords
 */
void
fw_cmd_dispatch_indirect_packet(
	struct fw_command *command)
{
	uint64_t buf_va;
	uint32_t offset, res0, res1;
	uint32_t base[3] = { 0u, 0u, 0u };
	uint32_t groups[3];

	ghci_sync_session_state(command->tag);
	buf_va = fw_reader_u64(command->reader);
	offset = fw_reader_u32(command->reader);
	res0 = fw_reader_u32(command->reader);
	res1 = fw_reader_u32(command->reader);
	if (!ghci_check_pkt(command, 6u, 0u))
		return;
	if (((hw_read(HW_UNITS) & (1u << 6)) == 0u) ||
	    (((hw_read(HW_DEVICE_CAPS) >> 3) & 1u) == 0u)) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	if (in_render_pass != 0u || ghci_va_oob(buf_va) || (offset & 3u) != 0u || res0 != 0u || res1 != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	(void)fw_wait_units();
	{
		int err = ghci_copy_in(buf_va + offset, groups, sizeof(groups));
		if (err != 0) {
			command->status = err;
			return;
		}
	}
	if (groups[0] > 65535u || groups[1] > 65535u || groups[2] > 65535u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (groups[0] == 0u || groups[1] == 0u || groups[2] == 0u)
		return;
	ghci_emit_dispatch_grid(command->tag, base, groups);
}

static int
ghci_rp_pitch_ok(
	uint32_t width,
	uint32_t samples,
	uint32_t ps,
	uint32_t pitch)
{
	uint32_t p_min = ((width + 1u) & ~1u) * samples * ps;
	uint32_t align = 2u * samples * ps;
	if (align > 64u)
		align = 64u;
	return (pitch >= p_min && (pitch % align) == 0u);
}

static int
ghci_rp_stride_ok(
	uint64_t va,
	uint32_t height,
	uint32_t pitch,
	uint32_t layers,
	uint32_t stride)
{
	uint64_t plane_min;

	if (va == 0ull)
		return (stride == 0u);
	if (layers > 1u && stride == 0u)
		return 0;
	if (stride == 0u)
		return 1;
	plane_min = ((uint64_t)height * (uint64_t)pitch + 63ull) & ~63ull;
	if ((stride & 63u) != 0u || (uint64_t)stride < plane_min)
		return 0;
	if ((uint64_t)layers * (uint64_t)stride > 0x100000000ull)
		return 0;
	return 1;
}

static int
ghci_ds_resolve_mode_ok(uint32_t m)
{
	return (m == 0u || m == 1u || m == 3u || m == 4u);
}

/*
 * CMD_BEGIN_RENDER_PASS (0x2B): 10 dwords
 */
void
fw_cmd_begin_render_pass_packet(
	struct fw_command *command)
{
	uint64_t desc_va;
	uint32_t area_off, area_ext, c_clear, d_clear, s_clear, flags, res;
	GhciRenderPassDescExt rp_ext;
	GhciRenderPassDesc *rp = &rp_ext.base;
	uint32_t clear_tbl[32];
	int has_clear_tbl = 0;
	int v11, has_ext;
	uint32_t rp_flags, max_layers, max_store_op;
	uint32_t i, L, rt_fmts0 = 0u, rt_fmts1 = 0u;
	uint32_t rect[4];

	ghci_sync_session_state(command->tag);
	desc_va = fw_reader_u64(command->reader);
	area_off = fw_reader_u32(command->reader);
	area_ext = fw_reader_u32(command->reader);
	c_clear = fw_reader_u32(command->reader);
	d_clear = fw_reader_u32(command->reader);
	s_clear = fw_reader_u32(command->reader);
	flags = fw_reader_u32(command->reader);
	res = fw_reader_u32(command->reader);
	if (!ghci_check_pkt(command, 10u, 0u))
		return;
	if (!ghci_require_gfx(command))
		return;
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	if (in_render_pass != 0u || res != 0u || (flags & 0xFFFEFC00u) != 0u ||
	    desc_va == 0u || ghci_va_oob(desc_va) || (desc_va & 0x3Fu) != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	memset(&rp_ext, 0, sizeof(rp_ext));
	{
		int err = ghci_copy_in(desc_va, rp, sizeof(GhciRenderPassDesc));
		if (err != 0) {
			command->status = err;
			return;
		}
	}
	v11 = ghci_is_v11();
	rp_flags = rp->reserved0;
	if ((!v11 && rp_flags != 0u) || (rp_flags & ~3u) != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if ((rp_flags & GHCI_RP_FLAG_DYNAMIC_RENDERING) != 0u &&
	    ((ghci_ext_cap_feature2() & GHCI_CAP2_DYNAMIC_RENDERING) == 0u)) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	has_ext = ((rp_flags & GHCI_RP_FLAG_HAS_EXT) != 0u) ? 1 : 0;
	if (has_ext) {
		int err = ghci_copy_in(desc_va + sizeof(GhciRenderPassDesc),
				       &rp_ext.depth_stencil_resolve,
				       sizeof(GhciRenderPassDescExt) - sizeof(GhciRenderPassDesc));
		if (err != 0) {
			command->status = err;
			return;
		}
	}
	max_layers = ghci_max_fb_layers();
	max_store_op = v11 ? 3u : 2u;
	{
		struct ghci_fmt_desc ds_fd, res_fd;
		uint32_t ds_fmt = rp->depth_stencil.format;
		uint32_t res_fmt = rp->resolve.format;
		int ds_ok = (ds_fmt == 0u) ? 1 : (ghci_fmt_info(ds_fmt, &ds_fd) && ds_fd.is_ds &&
			(v11 || (ds_fmt != GHCI_FMT_S8_UINT && ds_fmt != GHCI_FMT_D32_SFLOAT_S8_UINT)) &&
			ghci_ds_format_ok(ds_fmt));
		if (rp->width == 0u || rp->width > 16384u || rp->height == 0u || rp->height > 16384u ||
		    rp->layers == 0u || rp->layers > max_layers ||
		    (rp->layers > 1u && !has_ext) ||
		    (rp->samples != 1u && rp->samples != 2u && rp->samples != 4u) ||
		    rp->reserved1 != 0ull || rp->reserved2 != 0ull ||
		    (rp->resolve.mode >> 2) != 0u ||
		    ghci_va_oob(rp->depth_stencil.depth_stencil_va) ||
		    (rp->depth_stencil.depth_stencil_va & 0x3Fu) != 0u ||
		    rp->depth_stencil.mip_level != 0u || rp->depth_stencil.base_array_layer != 0u ||
		    !ds_ok ||
		    ((rp->depth_stencil.depth_stencil_va == 0ull) != (ds_fmt == 0u)) ||
		    (rp->depth_stencil.depth_stencil_va != 0ull &&
		     !ghci_rp_pitch_ok(rp->width, rp->samples, ds_fd.bytes, rp->depth_stencil.row_pitch_bytes)) ||
		    ghci_va_oob(rp->resolve.resolve_va) ||
		    (rp->resolve.resolve_va & 0x3Fu) != 0u ||
		    rp->resolve.mip_level != 0u || rp->resolve.base_array_layer != 0u ||
		    (rp->resolve.resolve_va == 0ull &&
		     (rp->resolve.row_pitch_bytes != 0u || res_fmt != 0u || rp->resolve.mode != 0u)) ||
		    (rp->resolve.resolve_va != 0ull &&
		     (!ghci_fmt_info(res_fmt, &res_fd) || res_fd.is_blk || res_fd.is_ds ||
		      (res_fd.is_int && (rp->resolve.mode & 3u) == 0u) ||
		      !ghci_rp_pitch_ok(rp->width, 1u, res_fd.bytes, rp->resolve.row_pitch_bytes))) ||
		    (rp->depth_stencil.ops & 3u) == 3u || ((rp->depth_stencil.ops >> 2) & 3u) >= max_store_op ||
		    ((rp->depth_stencil.ops >> 4) & 3u) == 3u || ((rp->depth_stencil.ops >> 6) & 3u) >= max_store_op) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
		if (rp->samples > 1u && (((hw_read(HW_DEVICE_CAPS) >> 31) & 1u) == 0u)) {
			command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
			return;
		}
	}
	for (i = 0u; i < 8u; i++) {
		struct ghci_fmt_desc cfd;
		uint32_t cfmt = rp->colors[i].format;
		int c_ok = (cfmt == 0u) ? 1 : (ghci_fmt_info(cfmt, &cfd) && !cfd.is_blk && !cfd.is_ds && !cfd.is_ycbcr);
		if (ghci_va_oob(rp->colors[i].image_va) ||
		    (rp->colors[i].image_va & 0x3Fu) != 0u ||
		    rp->colors[i].mip_level != 0u || rp->colors[i].base_array_layer != 0u ||
		    !c_ok ||
		    ((rp->colors[i].image_va == 0ull) != (cfmt == 0u)) ||
		    (rp->colors[i].image_va != 0ull &&
		     !ghci_rp_pitch_ok(rp->width, rp->samples, cfd.bytes, rp->colors[i].row_pitch_bytes)) ||
		    (rp->colors[i].ops >> 4) != 0u ||
		    (rp->colors[i].ops & 3u) == 3u || ((rp->colors[i].ops >> 2) & 3u) >= max_store_op) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
	}
	if (has_ext) {
		GhciDepthStencilResolveDesc *dsr = &rp_ext.depth_stencil_resolve;
		/* Validate multiview view_mask */
		if (rp_ext.view_mask != 0u) {
			uint32_t b;
			if ((ghci_ext_cap_feature2() & GHCI_CAP2_MULTIVIEW) == 0u) {
				command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
				return;
			}
			for (b = 0u; b < 32u; b++) {
				if (((rp_ext.view_mask >> b) & 1u) != 0u && b >= rp->layers) {
					command->status = FW_VK_ERROR_UNKNOWN;
					return;
				}
			}
		}
		/* Validate depth_stencil_resolve */
		if (dsr->resolve_va == 0ull) {
			if (dsr->row_pitch_bytes != 0u || dsr->format != 0u ||
			    dsr->resolve_modes != 0u || dsr->mip_level != 0u ||
			    dsr->base_array_layer != 0u) {
				command->status = FW_VK_ERROR_UNKNOWN;
				return;
			}
		} else {
			struct ghci_fmt_desc dsr_fd;
			uint32_t dm = dsr->resolve_modes & 7u;
			uint32_t sm = (dsr->resolve_modes >> 4) & 7u;
			int d_only = (rp->depth_stencil.format == GHCI_FMT_D16_UNORM ||
				      rp->depth_stencil.format == GHCI_FMT_X8D24_UNORM_P32 ||
				      rp->depth_stencil.format == GHCI_FMT_D32_SFLOAT);
			if (((hw_read(HW_DEVICE_CAPS) >> 31) & 1u) == 0u) {
				command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
				return;
			}
			if (rp->samples <= 1u || rp->depth_stencil.depth_stencil_va == 0ull ||
			    ghci_va_oob(dsr->resolve_va) || (dsr->resolve_va & 0x3Fu) != 0ull ||
			    dsr->format != rp->depth_stencil.format ||
			    !ghci_fmt_info(dsr->format, &dsr_fd) ||
			    !ghci_rp_pitch_ok(rp->width, 1u, dsr_fd.bytes, dsr->row_pitch_bytes) ||
			    (dsr->resolve_modes & 0x88u) != 0u ||
			    !ghci_ds_resolve_mode_ok(dm) || !ghci_ds_resolve_mode_ok(sm) ||
			    (dm == 0u && sm == 0u) ||
			    (rp->depth_stencil.format == GHCI_FMT_S8_UINT && dm != 0u) ||
			    (d_only && sm != 0u) ||
			    dsr->mip_level != 0u || dsr->base_array_layer != 0u) {
				command->status = FW_VK_ERROR_UNKNOWN;
				return;
			}
		}
		/* Validate layer strides */
		for (i = 0u; i < 8u; i++) {
			if (!ghci_rp_stride_ok(rp->colors[i].image_va, rp->height,
					       rp->colors[i].row_pitch_bytes, rp->layers,
					       rp_ext.color_layer_stride_bytes[i])) {
				command->status = FW_VK_ERROR_UNKNOWN;
				return;
			}
		}
		if (!ghci_rp_stride_ok(rp->depth_stencil.depth_stencil_va, rp->height,
				       rp->depth_stencil.row_pitch_bytes, rp->layers,
				       rp_ext.ds_layer_stride_bytes) ||
		    !ghci_rp_stride_ok(rp->resolve.resolve_va, rp->height,
				       rp->resolve.row_pitch_bytes, rp->layers,
				       rp_ext.resolve_layer_stride_bytes) ||
		    !ghci_rp_stride_ok(rp_ext.depth_stencil_resolve.resolve_va, rp->height,
				       rp_ext.depth_stencil_resolve.row_pitch_bytes, rp->layers,
				       rp_ext.ds_resolve_layer_stride_bytes)) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
	}
	if (rp->clear_color_table_va != 0u) {
		if (ghci_va_oob(rp->clear_color_table_va) || (rp->clear_color_table_va & 0xFu) != 0u) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
		int err = ghci_copy_in(rp->clear_color_table_va, clear_tbl, sizeof(clear_tbl));
		if (err != 0) {
			command->status = err;
			return;
		}
		has_clear_tbl = 1;
	}

	rect[0] = area_off & 0xFFFFu;
	rect[1] = (area_off >> 16) & 0xFFFFu;
	rect[2] = area_ext & 0xFFFFu;
	rect[3] = (area_ext >> 16) & 0xFFFFu;
	if (rect[2] == 0u || rect[3] == 0u ||
	    rect[0] + rect[2] > rp->width ||
	    rect[1] + rect[3] > rp->height) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}

	if (!has_clear_tbl && rp->colors[0].image_va != 0ull && rect[2] != 0u && rect[3] != 0u &&
	    (((rp->colors[0].ops & 3u) == 1u) || (flags & 1u) != 0u)) {
		uint32_t fmt0 = rp->colors[0].format;
		if (!(fmt0 >= 0x52u && fmt0 <= 0x54u)) {
			struct ghci_fmt_desc fd0;
			memset(&fd0, 0, sizeof(fd0));
			if (ghci_fmt_info(fmt0, &fd0) && fd0.max_bpc > 11u) {
				command->status = FW_VK_ERROR_UNKNOWN;
				return;
			}
		}
	}

	bound_rp_width = rp->width;
	bound_rp_height = rp->height;
	bound_rp_layers = rp->layers;
	bound_rp_view_mask = has_ext ? rp_ext.view_mask : 0u;
	bound_rp_off_x = rect[0];
	bound_rp_off_y = rect[1];
	bound_rp_ext_w = rect[2];
	bound_rp_ext_h = rect[3];
	bound_rp_samples = rp->samples;
	bound_rp_src_va = rp->colors[0].image_va;
	bound_rp_src_pitch = rp->colors[0].row_pitch_bytes;
	bound_rp_resolve_va = rp->resolve.resolve_va;
	bound_rp_resolve_pitch = rp->resolve.row_pitch_bytes;
	bound_rp_resolve_fmt = rp->resolve.format;
	bound_rp_resolve_mode = rp->resolve.mode & 3u;
	bound_rp_ds_va = rp->depth_stencil.depth_stencil_va;
	bound_rp_ds_pitch = rp->depth_stencil.row_pitch_bytes;
	bound_rp_ds_fmt = rp->depth_stencil.format;
	bound_rp_ds_rsv_va = has_ext ? rp_ext.depth_stencil_resolve.resolve_va : 0ull;
	bound_rp_ds_rsv_pitch = has_ext ? rp_ext.depth_stencil_resolve.row_pitch_bytes : 0u;
	bound_rp_ds_rsv_fmt = has_ext ? rp_ext.depth_stencil_resolve.format : 0u;
	bound_rp_ds_rsv_modes = has_ext ? rp_ext.depth_stencil_resolve.resolve_modes : 0u;
	for (i = 0u; i < 8u; i++)
		bound_rp_color_stride[i] = has_ext ? rp_ext.color_layer_stride_bytes[i] : 0u;
	bound_rp_ds_stride = has_ext ? rp_ext.ds_layer_stride_bytes : 0u;
	bound_rp_resolve_stride = has_ext ? rp_ext.resolve_layer_stride_bytes : 0u;
	bound_rp_ds_resolve_stride = has_ext ? rp_ext.ds_resolve_layer_stride_bytes : 0u;

	fw_emit_begin_hw(command->tag);
	fw_emit_set(GHCI_S_RT_SIZE, ((uint32_t)rp->height << 16) | rp->width);
	fw_emit_set(GHCI_S_VIEW_IDX, ((bound_rp_layers & 0xFFFu) << 9));
	bound_rp_ms_mode = (rp->samples == 4u) ? 2u : ((rp->samples == 2u) ? 1u : 0u);
	fw_emit_set(GHCI_S_MS_CTRL, bound_rp_ms_mode | bound_ms_flags);
	fw_emit_set(GHCI_S_SAMPLE_KILL, ~bound_sample_mask & 0xFu);

	for (i = 0u; i < 8u; i++) {
		uint64_t image_va = rp->colors[i].image_va;
		uint32_t base = (uint32_t)image_va;
		uint32_t base_hi = (uint32_t)(image_va >> 32);
		uint32_t pitch = rp->colors[i].row_pitch_bytes;
		uint32_t fmt = rp->colors[i].format;
		if (i < 4u)
			rt_fmts0 |= (fmt & 0xFFu) << (8u * i);
		else
			rt_fmts1 |= (fmt & 0xFFu) << (8u * (i - 4u));
		if (i == 0u) {
			fw_emit_set(GHCI_S_RT_BASE, base);
			fw_emit_set(GHCI_S_RT_BASE_HI, base_hi);
			fw_emit_set(GHCI_S_RT_STRIDE, pitch);
			fw_emit_set(GHCI_S_RT_FORMAT, 0u);
			fw_emit_set(GHCI_S_RT0_LAYER_STRIDE, bound_rp_color_stride[0]);
		} else if (i < 4u) {
			fw_emit_set(GHCI_S_RT1_BASE + 2u * (i - 1u), base);
			fw_emit_set(GHCI_S_RT1_BASE_HI + (i - 1u), base_hi);
			fw_emit_set(GHCI_S_RT1_BASE + 2u * (i - 1u) + 1u, pitch);
		} else {
			fw_emit_set(GHCI_S_RT4_BASE + 2u * (i - 4u), base);
			fw_emit_set(GHCI_S_RT4_BASE_HI + (i - 4u), base_hi);
			fw_emit_set(GHCI_S_RT4_BASE + 2u * (i - 4u) + 1u, pitch);
		}
		if (i > 0u && has_ext) {
			fw_emit_set(GHCI_S_RT_LAYER_STRIDE_IDX, i);
			fw_emit_set(GHCI_S_RT_LAYER_STRIDE_DATA, bound_rp_color_stride[i]);
		}
		if (image_va != 0ull && rect[2] != 0u && rect[3] != 0u &&
		    (((rp->colors[i].ops & 3u) == 1u) || ((flags >> i) & 1u) != 0u)) {
			struct ghci_fmt_desc fd;
			uint32_t tb;
			memset(&fd, 0, sizeof(fd));
			tb = ghci_fmt_info(fmt, &fd) ? fd.bytes : 4u;
			uint32_t vk_fmt = ghci_fmt_to_vk(fmt);
			uint32_t raw[4];
			if (has_clear_tbl) {
				if (vk_fmt == 0u || fw_format_pack_color(vk_fmt, &clear_tbl[4u * i], raw) != 0) {
					raw[0] = clear_tbl[4u * i + 0u];
					raw[1] = clear_tbl[4u * i + 1u];
					raw[2] = clear_tbl[4u * i + 2u];
					raw[3] = clear_tbl[4u * i + 3u];
				}
			} else if (fmt >= 0x52u && fmt <= 0x54u) {
				raw[0] = (i == 0u) ? c_clear : 0u;
				raw[1] = 0u;
				raw[2] = 0u;
				raw[3] = 0u;
			} else if (i > 0u) {
				raw[0] = 0u;
				raw[1] = 0u;
				raw[2] = 0u;
				raw[3] = 0u;
			} else if (fmt == 0x05u || fmt == 0x12u || fmt == 0x13u ||
				   fmt == 0x1Au || fmt == 0x1Bu || fmt == 0x22u || fmt == 0x23u) {
				uint32_t rgba[4];
				if (fd.max_bpc > 11u) {
					(void)fw_emit_end();
					command->status = FW_VK_ERROR_UNKNOWN;
					return;
				}
				rgba[0] = c_clear & 0xFFu;
				rgba[1] = (c_clear >> 8) & 0xFFu;
				rgba[2] = (c_clear >> 16) & 0xFFu;
				rgba[3] = (c_clear >> 24) & 0xFFu;
				if (vk_fmt == 0u || fw_format_pack_color(vk_fmt, rgba, raw) != 0) {
					raw[0] = c_clear;
					raw[1] = 0u;
					raw[2] = 0u;
					raw[3] = 0u;
				}
			} else {
				uint32_t rgba[4];
				if (fd.max_bpc > 11u) {
					(void)fw_emit_end();
					command->status = FW_VK_ERROR_UNKNOWN;
					return;
				}
				rgba[0] = ghci_u8_to_f32_unorm(c_clear);
				rgba[1] = ghci_u8_to_f32_unorm(c_clear >> 8);
				rgba[2] = ghci_u8_to_f32_unorm(c_clear >> 16);
				rgba[3] = ghci_u8_to_f32_unorm(c_clear >> 24);
				if (vk_fmt == 0u || fw_format_pack_color(vk_fmt, rgba, raw) != 0) {
					raw[0] = c_clear;
					raw[1] = 0u;
					raw[2] = 0u;
					raw[3] = 0u;
				}
			}
			for (L = 0u; L < bound_rp_layers; L++) {
				int err;
				if (bound_rp_view_mask != 0u && ((bound_rp_view_mask >> L) & 1u) == 0u)
					continue;
				err = ghci_rp_fill_rect(command->tag,
					image_va + (uint64_t)L * bound_rp_color_stride[i],
					pitch, tb, rp->samples, rect, raw, 0u);
				if (err != 0) {
					(void)fw_emit_end();
					command->status = err;
					return;
				}
			}
		}
	}
	fw_emit_set(GHCI_S_RT_FORMATS, rt_fmts0);
	fw_emit_set(GHCI_S_RT_FORMATS1, rt_fmts1);

	fw_emit_set(GHCI_S_DS_BASE, (uint32_t)rp->depth_stencil.depth_stencil_va);
	fw_emit_set(GHCI_S_DS_BASE_HI, (uint32_t)(rp->depth_stencil.depth_stencil_va >> 32));
	fw_emit_set(GHCI_S_DS_STRIDE, rp->depth_stencil.row_pitch_bytes);
	fw_emit_set(GHCI_S_DS_LAYER_STRIDE, bound_rp_ds_stride);
	if (rp->depth_stencil.format == GHCI_FMT_D16_UNORM)
		bound_ds_fmt_bits = (1u << 7);
	else if (rp->depth_stencil.format == GHCI_FMT_D32_SFLOAT || rp->depth_stencil.format == GHCI_FMT_D32_SFLOAT_S8_UINT)
		bound_ds_fmt_bits = (1u << 6);
	else if (rp->depth_stencil.format == GHCI_FMT_D24_UNORM_S8_UINT || rp->depth_stencil.format == 0x71u)
		bound_ds_fmt_bits = (1u << 5);
	else
		bound_ds_fmt_bits = 0u;
	ghci_emit_depth_reg();
	ghci_emit_rast_mode_reg();
	{
		uint32_t d_clear_op = ((rp->depth_stencil.ops & 3u) == 1u) || (((flags >> 8) & 1u) != 0u);
		uint32_t s_clear_op = (((rp->depth_stencil.ops >> 4) & 3u) == 1u) || (((flags >> 9) & 1u) != 0u);

		/* A clear of an aspect that the format does not have is ignored. */
		if (rp->depth_stencil.format == GHCI_FMT_S8_UINT)
			d_clear_op = 0u;
		if (rp->depth_stencil.format == GHCI_FMT_D16_UNORM ||
		    rp->depth_stencil.format == GHCI_FMT_X8D24_UNORM_P32 ||
		    rp->depth_stencil.format == GHCI_FMT_D32_SFLOAT)
			s_clear_op = 0u;
		if (rp->depth_stencil.depth_stencil_va != 0u && rect[2] != 0u && rect[3] != 0u &&
		    (d_clear_op || s_clear_op)) {
			struct ghci_fmt_desc ds_fd;
			uint32_t ds_tb = ghci_fmt_info(rp->depth_stencil.format, &ds_fd) ? ds_fd.bytes : 4u;
			uint32_t ds_vk = ghci_fmt_to_vk(rp->depth_stencil.format);
			uint32_t raw[4];
			uint32_t keep = 0u;
			uint32_t aspects = (d_clear_op ? FW_ASPECT_DEPTH : 0u) |
					   (s_clear_op ? FW_ASPECT_STENCIL : 0u);
			for (L = 0u; L < bound_rp_layers; L++) {
				uint64_t ds_lva;
				if (bound_rp_view_mask != 0u && ((bound_rp_view_mask >> L) & 1u) == 0u)
					continue;
				ds_lva = rp->depth_stencil.depth_stencil_va + (uint64_t)L * bound_rp_ds_stride;
				if (rp->depth_stencil.format == GHCI_FMT_S8_UINT) {
					if (s_clear_op) {
						int err;
						raw[0] = s_clear & 0xFFu;
						raw[1] = 0u; raw[2] = 0u; raw[3] = 0u;
						err = ghci_rp_fill_rect(command->tag, ds_lva,
							rp->depth_stencil.row_pitch_bytes, ds_tb, rp->samples, rect, raw, 0u);
						if (err != 0) {
							(void)fw_emit_end();
							command->status = err;
							return;
						}
					}
				} else if (rp->depth_stencil.format == GHCI_FMT_D32_SFLOAT_S8_UINT) {
					raw[0] = d_clear;
					raw[1] = s_clear & 0xFFu;
					raw[2] = 0u; raw[3] = 0u;
					if (aspects == (FW_ASPECT_DEPTH | FW_ASPECT_STENCIL)) {
						int err = ghci_rp_fill_rect(command->tag, ds_lva,
							rp->depth_stencil.row_pitch_bytes, 8u, rp->samples, rect, raw, 0u);
						if (err != 0) {
							(void)fw_emit_end();
							command->status = err;
							return;
						}
					} else {
						uint32_t px, s, ns = rp->samples ? rp->samples : 1u;
						uint32_t sub_rect[4];
						uint32_t s_raw[4] = { s_clear & 0xFFu, 0u, 0u, 0u };
						uint32_t d_only = (aspects == FW_ASPECT_DEPTH);
						sub_rect[1] = rect[1];
						sub_rect[2] = 1u;
						sub_rect[3] = rect[3];
						for (px = 0u; px < rect[2]; px++) {
							for (s = 0u; s < ns; s++) {
								int err;
								sub_rect[0] = ((rect[0] + px) * ns + s) * 2u + (d_only ? 0u : 1u);
								err = ghci_rp_fill_rect(command->tag, ds_lva,
									rp->depth_stencil.row_pitch_bytes, 4u, 1u, sub_rect,
									d_only ? raw : s_raw, d_only ? 0u : 0xEu);
								if (err != 0) {
									(void)fw_emit_end();
									command->status = err;
									return;
								}
							}
						}
					}
				} else {
					int err;
					if (ds_vk == 0u || fw_format_pack_depth(ds_vk, d_clear, s_clear, aspects, raw, &keep) != 0) {
						raw[0] = (d_clear & 0xFFFFFFu) | ((s_clear & 0xFFu) << 24);
						raw[1] = s_clear & 0xFFu;
						raw[2] = 0u;
						raw[3] = 0u;
						keep = 0u;
					}
					err = ghci_rp_fill_rect(command->tag, ds_lva,
						rp->depth_stencil.row_pitch_bytes, ds_tb, rp->samples, rect, raw, keep);
					if (err != 0) {
						(void)fw_emit_end();
						command->status = err;
						return;
					}
				}
			}
		}
	}
	in_render_pass = 1u;
	if (query_active != 0u)
		ghci_query_note_views();
	(void)fw_emit_end();
}

static int
ghci_sw_resolve_access(
	uint64_t va,
	uint32_t bytes,
	int write,
	uint64_t *pa_out,
	uint32_t *dflags_out)
{
	*pa_out = va;
	if (dflags_out != NULL)
		*dflags_out = 0u;
	if (fw_mmu_walker_present()) {
		int tr = fw_mmu_translate_ex(bound_session_id, va, write, pa_out, dflags_out);
		if (tr != 0) {
			ghci_fault_va_set(va);
			return (tr == -2) ? -101 : -100;
		}
	} else if (fw_prot_present()) {
		int rc = write ? fw_prot_check_write(bound_session_id, va, bytes)
			       : fw_prot_check_read(bound_session_id, va, bytes);
		if (rc != 0) {
			ghci_fault_va_set(va);
			return -102;
		}
	}
	return 0;
}

static int
ghci_sw_copy_va(
	uint64_t va,
	void *buf,
	uint32_t bytes,
	int write)
{
	uint8_t *p = (uint8_t *)buf;
	while (bytes > 0u) {
		uint32_t pg_rem = 4096u - ((uint32_t)va & 0xFFFu);
		uint32_t chunk = (bytes < pg_rem) ? bytes : pg_rem;
		uint64_t pa = 0ull;
		uint32_t dflags = 0u, old_mode;
		int err = ghci_sw_resolve_access(va, chunk, write, &pa, &dflags);
		if (err != 0)
			return err;
		old_mode = fw_dma_mode(dflags);
		if (write)
			err = fw_copy_out64(pa, p, chunk);
		else
			err = fw_copy_in64(pa, p, chunk);
		(void)fw_dma_mode(old_mode);
		if (err != 0)
			return FW_VK_ERROR_DEVICE_LOST;
		p += chunk;
		va += chunk;
		bytes -= chunk;
	}
	return 0;
}

static int
ghci_sw_fill_va(
	uint64_t dst_va,
	uint32_t size_bytes,
	uint32_t pattern)
{
	uint8_t buf[256];
	uint32_t i, off = 0u;

	for (i = 0u; i < sizeof(buf); i += 4u)
		memcpy(&buf[i], &pattern, 4u);
	fw_wdt_hold(1);
	while (off < size_bytes) {
		uint32_t chunk = size_bytes - off;
		int err;
		if (chunk > sizeof(buf))
			chunk = sizeof(buf);
		err = ghci_sw_copy_va(dst_va + off, buf, chunk, 1);
		if (err != 0) {
			fw_wdt_hold(0);
			return err;
		}
		off += chunk;
	}
	fw_wdt_hold(0);
	return 0;
}

static int
ghci_sw_fill_rect(
	uint64_t dst_va,
	uint32_t pitch,
	uint32_t tb,
	uint32_t samples,
	const uint32_t *rect,
	const uint32_t *raw,
	uint32_t keep)
{
	uint32_t y, x;
	uint32_t w = rect[2] * (samples ? samples : 1u);
	uint32_t x0 = rect[0] * (samples ? samples : 1u);
	uint32_t y0 = rect[1];
	uint32_t h = rect[3];
	uint32_t bmask = (~keep) & 0xFu;

	fw_wdt_hold(1);
	for (y = 0u; y < h; y++) {
		uint64_t row_va = dst_va + (uint64_t)(y0 + y) * pitch + (uint64_t)x0 * tb;
		for (x = 0u; x < w; x++) {
			uint8_t px[16];
			uint64_t pva = row_va + (uint64_t)x * tb;
			int err;
			if (keep != 0u) {
				err = ghci_sw_copy_va(pva, px, tb, 0);
				if (err != 0) {
					fw_wdt_hold(0);
					return err;
				}
				for (uint32_t b = 0u; b < tb && b < 4u; b++) {
					if ((bmask >> b) & 1u)
						px[b] = (uint8_t)((raw[0] >> (b * 8u)) & 0xFFu);
				}
			} else {
				memcpy(px, raw, tb);
			}
			err = ghci_sw_copy_va(pva, px, tb, 1);
			if (err != 0) {
				fw_wdt_hold(0);
				return err;
			}
		}
	}
	fw_wdt_hold(0);
	return 0;
}

static int
ghci_rp_fill_rect(
	uint32_t tag,
	uint64_t dst_va,
	uint32_t pitch,
	uint32_t tb,
	uint32_t samples,
	const uint32_t *rect,
	const uint32_t *raw,
	uint32_t keep)
{
	int err;
	if (ghci_has_blt()) {
		fw_blt_fill_rect(dst_va, pitch, tb, samples, rect, raw, keep);
		return 0;
	}
	fw_emit_op(GHCI_OP_WAIT_IDLE, 0x7Eu, NULL, 0u);
	fw_emit_ghci_fence_l2();
	fw_emit_op(GHCI_OP_INVALIDATE, 0x03u, NULL, 0u);
	(void)fw_emit_end();
	fw_wait_units();
	err = ghci_sw_fill_rect(dst_va, pitch, tb, samples, rect, raw, keep);
	fw_emit_begin_hw(tag);
	fw_emit_op(GHCI_OP_INVALIDATE, 0x03u, NULL, 0u);
	return err;
}

static uint32_t
ghci_f32_ord(uint32_t f)
{
	return (f & 0x80000000u) ? ~f : (f | 0x80000000u);
}

static int
ghci_f32_is_nan(uint32_t f)
{
	return (f & 0x7FFFFFFFu) > 0x7F800000u;
}

/*
 * Whether depth sample f takes the place of best in a Min (max == 0) or Max
 * resolve.  A NaN is ignored: it stays only when all samples are NaN.
 */
static int
ghci_f32_depth_takes(
	uint32_t f,
	uint32_t best,
	int max)
{
	if (ghci_f32_is_nan(f))
		return 0;
	if (ghci_f32_is_nan(best))
		return 1;
	return max ? (ghci_f32_ord(f) > ghci_f32_ord(best)) : (ghci_f32_ord(f) < ghci_f32_ord(best));
}

static uint32_t
ghci_f32_div_n(uint32_t f, uint32_t n)
{
	uint32_t exp = (f >> 23) & 0xFFu;
	uint32_t sh = (n == 4u) ? 2u : ((n == 2u) ? 1u : 0u);
	if (f == 0u || exp <= sh)
		return 0u;
	return f - (sh << 23);
}

static int
ghci_hw_resolve_ok(uint32_t fmt, uint32_t samples, uint32_t mode)
{
	struct ghci_fmt_desc fd;
	if (!ghci_has_blt())
		return 0;
	if (samples != 2u && samples != 4u)
		return 0;
	if (!ghci_fmt_info(fmt, &fd) || fd.is_blk || fd.is_ds || fd.bytes == 12u)
		return 0;
	if (mode == 3u)
		return 1;
	if (mode != 0u)
		return 0;
	return fw_resolve_average(ghci_fmt_to_vk(fmt)) != 2u;
}

static int
ghci_sw_resolve(
	uint64_t src_va,
	uint64_t dst_va,
	uint32_t src_pitch,
	uint32_t dst_pitch,
	uint32_t src_xy,
	uint32_t dst_xy,
	uint32_t extent,
	uint32_t fmt,
	uint32_t tb,
	uint32_t n_samples,
	uint32_t mode)
{
	uint32_t sx0 = src_xy & 0xFFFFu, sy0 = src_xy >> 16;
	uint32_t dx0 = dst_xy & 0xFFFFu, dy0 = dst_xy >> 16;
	uint32_t w = extent & 0xFFFFu, h = extent >> 16;
	uint32_t vk_fmt = ghci_fmt_to_vk(fmt);
	const struct fw_format *info = fw_format_find(vk_fmt);
	uint32_t y, x, i, c;
	(void)fw_wait_units();
	fw_wdt_hold(1);
	for (y = 0u; y < h; y++) {
		for (x = 0u; x < w; x++) {
			uint8_t sbuf[64], out[16];
			uint64_t s_va = (uint64_t)src_va + (uint64_t)(sy0 + y) * src_pitch +
					(uint64_t)(sx0 + x) * n_samples * tb;
			uint64_t d_va = (uint64_t)dst_va + (uint64_t)(dy0 + y) * dst_pitch +
					(uint64_t)(dx0 + x) * tb;
			int err = ghci_sw_copy_va(s_va, sbuf, n_samples * tb, 0);
			if (err != 0) {
				fw_wdt_hold(0);
				return err;
			}
			if (mode == 3u) {
				memcpy(out, sbuf, tb);
			} else if (info == NULL ||
				   fmt == GHCI_FMT_D16_UNORM ||
				   fmt == GHCI_FMT_X8D24_UNORM_P32 ||
				   fmt == GHCI_FMT_D32_SFLOAT ||
				   fmt == GHCI_FMT_D24_UNORM_S8_UINT ||
				   fmt == GHCI_FMT_D32_SFLOAT_S8_UINT) {
				/* Depth/stencil formats (D16_UNORM, D24S8, D32_SFLOAT, D32_SFLOAT_S8) */
				if (fmt == GHCI_FMT_D16_UNORM) {
					uint16_t v0;
					memcpy(&v0, sbuf, 2u);
					for (i = 1u; i < n_samples; i++) {
						uint16_t vi;
						memcpy(&vi, &sbuf[i * 2u], 2u);
						if ((mode == 1u && vi < v0) || (mode == 2u && vi > v0))
							v0 = vi;
					}
					memcpy(out, &v0, 2u);
				} else if (fmt == GHCI_FMT_D24_UNORM_S8_UINT || fmt == GHCI_FMT_X8D24_UNORM_P32) {
					uint32_t v0;
					memcpy(&v0, sbuf, 4u);
					for (i = 1u; i < n_samples; i++) {
						uint32_t vi;
						memcpy(&vi, &sbuf[i * 4u], 4u);
						if ((mode == 1u && (vi & 0xFFFFFFu) < (v0 & 0xFFFFFFu)) ||
						    (mode == 2u && (vi & 0xFFFFFFu) > (v0 & 0xFFFFFFu)))
							v0 = vi;
					}
					memcpy(out, &v0, 4u);
				} else {
					uint32_t v0;
					memcpy(&v0, sbuf, 4u);
					if (tb == 8u)
						memcpy(out, sbuf, 8u);
					for (i = 1u; i < n_samples; i++) {
						uint32_t vi;
						memcpy(&vi, &sbuf[i * tb], 4u);
						if ((mode == 1u && ghci_f32_depth_takes(vi, v0, 0)) ||
						    (mode == 2u && ghci_f32_depth_takes(vi, v0, 1)))
							v0 = vi;
					}
					memcpy(out, &v0, 4u);
				}
			} else {
				uint32_t res_c[4];
				uint32_t s_raw[4], out_raw[4];
				uint32_t s_c[4];
				memset(s_raw, 0, sizeof(s_raw));
				memcpy(s_raw, sbuf, tb);
				(void)fw_format_unpack_color(vk_fmt, s_raw, res_c);
				for (i = 1u; i < n_samples; i++) {
					memset(s_raw, 0, sizeof(s_raw));
					memcpy(s_raw, &sbuf[i * tb], tb);
					(void)fw_format_unpack_color(vk_fmt, s_raw, s_c);
					for (c = 0u; c < 4u; c++) {
						if (mode == 0u) {
							if (info->type == FW_FMT_UINT || info->type == FW_FMT_SINT)
								res_c[c] += s_c[c];
							else
								res_c[c] = fw_f32_add(res_c[c], s_c[c]);
						} else if (info->type == FW_FMT_UINT) {
							if ((mode == 1u && s_c[c] < res_c[c]) ||
							    (mode == 2u && s_c[c] > res_c[c]))
								res_c[c] = s_c[c];
						} else if (info->type == FW_FMT_SINT) {
							if ((mode == 1u && (int32_t)s_c[c] < (int32_t)res_c[c]) ||
							    (mode == 2u && (int32_t)s_c[c] > (int32_t)res_c[c]))
								res_c[c] = s_c[c];
						} else {
							if ((mode == 1u && ghci_f32_ord(s_c[c]) < ghci_f32_ord(res_c[c])) ||
							    (mode == 2u && ghci_f32_ord(s_c[c]) > ghci_f32_ord(res_c[c])))
								res_c[c] = s_c[c];
						}
					}
				}
				if (mode == 0u) {
					for (c = 0u; c < 4u; c++) {
						if (info->type == FW_FMT_UINT)
							res_c[c] = (res_c[c] + (n_samples >> 1)) / n_samples;
						else if (info->type == FW_FMT_SINT)
							res_c[c] = (uint32_t)((int32_t)res_c[c] / (int32_t)n_samples);
						else
							res_c[c] = ghci_f32_div_n(res_c[c], n_samples);
					}
				}
				(void)fw_format_pack_color(vk_fmt, res_c, out_raw);
				memcpy(out, out_raw, tb);
			}
			err = ghci_sw_copy_va(d_va, out, tb, 1);
			if (err != 0) {
				fw_wdt_hold(0);
				return err;
			}
		}
	}
	fw_wdt_hold(0);
	return 0;
}

static int
ghci_sw_ds_resolve(
	uint64_t src_va,
	uint64_t dst_va,
	uint32_t src_pitch,
	uint32_t dst_pitch,
	uint32_t ox, uint32_t oy, uint32_t w, uint32_t h,
	uint32_t fmt, uint32_t tb, uint32_t n_samples, uint32_t modes)
{
	uint32_t dm = modes & 7u;
	uint32_t sm = (modes >> 4) & 7u;
	uint32_t y, x, i;

	(void)fw_wait_units();
	fw_wdt_hold(1);
	for (y = 0u; y < h; y++) {
		for (x = 0u; x < w; x++) {
			uint8_t sbuf[32], dst_cur[8];
			uint64_t s_va = src_va + (uint64_t)(oy + y) * src_pitch + (uint64_t)(ox + x) * n_samples * tb;
			uint64_t d_va = dst_va + (uint64_t)(oy + y) * dst_pitch + (uint64_t)(ox + x) * tb;
			int err = ghci_sw_copy_va(s_va, sbuf, n_samples * tb, 0);
			if (err != 0) {
				fw_wdt_hold(0);
				return err;
			}
			if ((fmt == GHCI_FMT_D24_UNORM_S8_UINT || fmt == GHCI_FMT_D32_SFLOAT_S8_UINT) &&
			    (dm == 0u || sm == 0u)) {
				err = ghci_sw_copy_va(d_va, dst_cur, tb, 0);
				if (err != 0) {
					fw_wdt_hold(0);
					return err;
				}
			} else {
				memset(dst_cur, 0, sizeof(dst_cur));
			}
			if (fmt == GHCI_FMT_D16_UNORM) {
				uint16_t v0;
				memcpy(&v0, sbuf, 2u);
				for (i = 1u; i < n_samples; i++) {
					uint16_t vi;
					memcpy(&vi, &sbuf[i * 2u], 2u);
					if ((dm == GHCI_DS_RESOLVE_MIN && vi < v0) ||
					    (dm == GHCI_DS_RESOLVE_MAX && vi > v0))
						v0 = vi;
				}
				memcpy(dst_cur, &v0, 2u);
			} else if (fmt == GHCI_FMT_S8_UINT) {
				uint8_t s0 = sbuf[0];
				for (i = 1u; i < n_samples; i++) {
					uint8_t si = sbuf[i];
					if ((sm == GHCI_DS_RESOLVE_MIN && si < s0) ||
					    (sm == GHCI_DS_RESOLVE_MAX && si > s0))
						s0 = si;
				}
				dst_cur[0] = s0;
			} else if (fmt == GHCI_FMT_D24_UNORM_S8_UINT || fmt == GHCI_FMT_X8D24_UNORM_P32) {
				uint32_t out_w, v0;
				memcpy(&out_w, dst_cur, 4u);
				memcpy(&v0, sbuf, 4u);
				if (dm != 0u) {
					uint32_t d0 = v0 & 0xFFFFFFu;
					for (i = 1u; i < n_samples; i++) {
						uint32_t vi, di;
						memcpy(&vi, &sbuf[i * 4u], 4u);
						di = vi & 0xFFFFFFu;
						if ((dm == GHCI_DS_RESOLVE_MIN && di < d0) ||
						    (dm == GHCI_DS_RESOLVE_MAX && di > d0))
							d0 = di;
					}
					out_w = (out_w & 0xFF000000u) | d0;
				}
				if (sm != 0u && fmt == GHCI_FMT_D24_UNORM_S8_UINT) {
					uint32_t s0 = v0 >> 24;
					for (i = 1u; i < n_samples; i++) {
						uint32_t vi, si;
						memcpy(&vi, &sbuf[i * 4u], 4u);
						si = vi >> 24;
						if ((sm == GHCI_DS_RESOLVE_MIN && si < s0) ||
						    (sm == GHCI_DS_RESOLVE_MAX && si > s0))
							s0 = si;
					}
					out_w = (out_w & 0x00FFFFFFu) | (s0 << 24);
				}
				memcpy(dst_cur, &out_w, 4u);
			} else {
				/* D32_SFLOAT (4B) or D32_SFLOAT_S8_UINT (8B) */
				if (dm != 0u) {
					uint32_t d0;
					memcpy(&d0, sbuf, 4u);
					for (i = 1u; i < n_samples; i++) {
						uint32_t di;
						memcpy(&di, &sbuf[i * tb], 4u);
						if ((dm == GHCI_DS_RESOLVE_MIN && ghci_f32_depth_takes(di, d0, 0)) ||
						    (dm == GHCI_DS_RESOLVE_MAX && ghci_f32_depth_takes(di, d0, 1)))
							d0 = di;
					}
					memcpy(dst_cur, &d0, 4u);
				}
				if (sm != 0u && tb == 8u) {
					uint8_t s0 = sbuf[4];
					for (i = 1u; i < n_samples; i++) {
						uint8_t si = sbuf[i * 8u + 4u];
						if ((sm == GHCI_DS_RESOLVE_MIN && si < s0) ||
						    (sm == GHCI_DS_RESOLVE_MAX && si > s0))
							s0 = si;
					}
					dst_cur[4] = s0;
				}
			}
			err = ghci_sw_copy_va(d_va, dst_cur, tb, 1);
			if (err != 0) {
				fw_wdt_hold(0);
				return err;
			}
		}
	}
	fw_wdt_hold(0);
	return 0;
}

/*
 * CMD_END_RENDER_PASS (0x2C): 1 dword
 */
void
fw_cmd_end_render_pass_packet(
	struct fw_command *command)
{
	uint32_t L;

	ghci_sync_session_state(command->tag);
	if (!ghci_check_pkt(command, 1u, 0u))
		return;
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	/* When no render pass is open, CMD_END_RENDER_PASS is a benign no-op (§7.2/§7.3). */
	if (in_render_pass == 0u)
		return;
	in_render_pass = 0u;
	fw_emit_begin_hw(command->tag);
	fw_emit_op(GHCI_OP_WAIT_IDLE, 0x7Eu, NULL, 0u);
	if (bound_rp_resolve_va != 0u && bound_rp_src_va != 0u && bound_rp_samples > 1u) {
		struct ghci_fmt_desc rfd;
		uint32_t tb = ghci_fmt_info(bound_rp_resolve_fmt, &rfd) ? rfd.bytes : 4u;
		int hw_ok = ghci_hw_resolve_ok(bound_rp_resolve_fmt, bound_rp_samples, bound_rp_resolve_mode);
		if (hw_ok) {
			uint32_t rsv_avg = (bound_rp_resolve_mode == 3u) ? 2u : fw_resolve_average(ghci_fmt_to_vk(bound_rp_resolve_fmt));
			fw_emit_ghci_fence_l2();
			fw_emit_op(GHCI_OP_INVALIDATE, 0x03u, NULL, 0u);
			for (L = 0u; L < bound_rp_layers; L++) {
				struct fw_blt blt;
				if (bound_rp_view_mask != 0u && ((bound_rp_view_mask >> L) & 1u) == 0u)
					continue;
				memset(&blt, 0, sizeof(blt));
				blt.op = GHCI_BLT_RESOLVE | fw_blt_pixel(tb);
				blt.dst = bound_rp_resolve_va + (uint64_t)L * bound_rp_resolve_stride;
				blt.dst_stride = bound_rp_resolve_pitch;
				blt.src = bound_rp_src_va + (uint64_t)L * bound_rp_color_stride[0];
				blt.src_stride = bound_rp_src_pitch;
				blt.dst_xy = GHCI_XY(bound_rp_off_x, bound_rp_off_y);
				blt.src_xy = GHCI_XY(bound_rp_off_x, bound_rp_off_y);
				blt.size = GHCI_XY(bound_rp_ext_w, bound_rp_ext_h);
				blt.resolve = ((bound_rp_samples == 2u) ? GHCI_BLT_RSV_SAMPLES2 : GHCI_BLT_RSV_SAMPLES4) | (rsv_avg << 4);
				fw_blt_emit(&blt);
			}
			fw_emit_op(GHCI_OP_WAIT_IDLE, 0x02u, NULL, 0u);
			fw_emit_ghci_fence_l2();
		} else {
			int err = 0;
			fw_emit_ghci_fence_l2();
			fw_emit_op(GHCI_OP_INVALIDATE, 0x03u, NULL, 0u);
			(void)fw_emit_end();
			fw_wdt_hold(1);
			for (L = 0u; L < bound_rp_layers; L++) {
				if (bound_rp_view_mask != 0u && ((bound_rp_view_mask >> L) & 1u) == 0u)
					continue;
				err = ghci_sw_resolve(
					bound_rp_src_va + (uint64_t)L * bound_rp_color_stride[0],
					bound_rp_resolve_va + (uint64_t)L * bound_rp_resolve_stride,
					bound_rp_src_pitch, bound_rp_resolve_pitch,
					GHCI_XY(bound_rp_off_x, bound_rp_off_y),
					GHCI_XY(bound_rp_off_x, bound_rp_off_y),
					GHCI_XY(bound_rp_ext_w, bound_rp_ext_h),
					bound_rp_resolve_fmt, tb, bound_rp_samples, bound_rp_resolve_mode);
				if (err != 0)
					break;
			}
			fw_wdt_hold(0);
			bound_rp_resolve_va = 0u;
			if (err != 0) {
				bound_rp_ds_rsv_va = 0ull;
				command->status = err;
				return;
			}
			fw_emit_begin_hw(command->tag);
		}
		bound_rp_resolve_va = 0u;
	}
	if (bound_rp_ds_rsv_va != 0ull && bound_rp_ds_va != 0ull && bound_rp_samples > 1u) {
		struct ghci_fmt_desc dfd;
		uint32_t dtb = ghci_fmt_info(bound_rp_ds_rsv_fmt, &dfd) ? dfd.bytes : 4u;
		uint32_t dm = bound_rp_ds_rsv_modes & 7u;
		uint32_t sm = (bound_rp_ds_rsv_modes >> 4) & 7u;
		int partial_comb = ((bound_rp_ds_rsv_fmt == GHCI_FMT_D24_UNORM_S8_UINT ||
				     bound_rp_ds_rsv_fmt == GHCI_FMT_D32_SFLOAT_S8_UINT) &&
				    (dm == 0u || sm == 0u));
		if (ghci_has_blt() && !partial_comb) {
			uint32_t aspect = (dm != 0u && sm != 0u) ? 0u : ((dm != 0u) ? 1u : 2u);
			uint32_t sl2 = (bound_rp_samples == 4u) ? 2u : 1u;
			uint32_t ds_reg = (1u << 31) | ((bound_rp_ds_rsv_fmt & 0xFFu) << 12) |
				(sl2 << 10) | (aspect << 8) | (sm << 4) | dm;
			fw_emit_ghci_fence_l2();
			fw_emit_op(GHCI_OP_INVALIDATE, 0x03u, NULL, 0u);
			fw_emit_set(GHCI_S_BLT_DS_RESOLVE, ds_reg);
			for (L = 0u; L < bound_rp_layers; L++) {
				struct fw_blt blt;
				if (bound_rp_view_mask != 0u && ((bound_rp_view_mask >> L) & 1u) == 0u)
					continue;
				memset(&blt, 0, sizeof(blt));
				blt.op = GHCI_BLT_RESOLVE | fw_blt_pixel(dtb);
				blt.dst = bound_rp_ds_rsv_va + (uint64_t)L * bound_rp_ds_resolve_stride;
				blt.dst_stride = bound_rp_ds_rsv_pitch;
				blt.src = bound_rp_ds_va + (uint64_t)L * bound_rp_ds_stride;
				blt.src_stride = bound_rp_ds_pitch;
				blt.dst_xy = GHCI_XY(bound_rp_off_x, bound_rp_off_y);
				blt.src_xy = GHCI_XY(bound_rp_off_x, bound_rp_off_y);
				blt.size = GHCI_XY(bound_rp_ext_w, bound_rp_ext_h);
				blt.resolve = ((bound_rp_samples == 2u) ? GHCI_BLT_RSV_SAMPLES2 : GHCI_BLT_RSV_SAMPLES4);
				fw_blt_emit(&blt);
			}
			fw_emit_op(GHCI_OP_WAIT_IDLE, 0x02u, NULL, 0u);
			fw_emit_set(GHCI_S_BLT_DS_RESOLVE, 0u);
			fw_emit_ghci_fence_l2();
		} else {
			int err = 0;
			fw_emit_ghci_fence_l2();
			fw_emit_op(GHCI_OP_INVALIDATE, 0x03u, NULL, 0u);
			(void)fw_emit_end();
			for (L = 0u; L < bound_rp_layers; L++) {
				if (bound_rp_view_mask != 0u && ((bound_rp_view_mask >> L) & 1u) == 0u)
					continue;
				err = ghci_sw_ds_resolve(
					bound_rp_ds_va + (uint64_t)L * bound_rp_ds_stride,
					bound_rp_ds_rsv_va + (uint64_t)L * bound_rp_ds_resolve_stride,
					bound_rp_ds_pitch, bound_rp_ds_rsv_pitch,
					bound_rp_off_x, bound_rp_off_y, bound_rp_ext_w, bound_rp_ext_h,
					bound_rp_ds_rsv_fmt, dtb, bound_rp_samples, bound_rp_ds_rsv_modes);
				if (err != 0)
					break;
			}
			bound_rp_ds_rsv_va = 0ull;
			if (err != 0) {
				command->status = err;
				return;
			}
			fw_emit_begin_hw(command->tag);
		}
		bound_rp_ds_rsv_va = 0ull;
	}
	bound_rp_view_mask = 0u;
	bound_rp_layers = 1u;
	fw_emit_set(GHCI_S_VIEW_IDX, (1u << 9));
	fw_emit_op(GHCI_OP_INVALIDATE, 0x03u, NULL, 0u);
	(void)fw_emit_end();
}

static void
ghci_blt_pre_sync(void)
{
	fw_emit_op(GHCI_OP_WAIT_IDLE, 0x7Eu, NULL, 0u);
	fw_emit_ghci_fence_l2();
}

static void
ghci_blt_post_sync(void)
{
	fw_emit_op(GHCI_OP_WAIT_IDLE, 0x02u, NULL, 0u);
	fw_emit_ghci_fence_l2();
	fw_emit_op(GHCI_OP_INVALIDATE, 0x03u, NULL, 0u);
}

static void
ghci_blt_exec_sync(
	uint32_t tag,
	const struct fw_blt *blt)
{
	fw_emit_begin_hw(tag);
	ghci_blt_pre_sync();
	fw_blt_emit(blt);
	ghci_blt_post_sync();
	(void)fw_emit_end();
}

static void
ghci_sw_prep(
	uint32_t tag)
{
	fw_emit_begin_hw(tag);
	ghci_blt_pre_sync();
	fw_emit_op(GHCI_OP_INVALIDATE, 0x03u, NULL, 0u);
	(void)fw_emit_end();
}

static void
ghci_sw_finish(
	struct fw_command *command,
	int err)
{
	if (err != 0) {
		command->status = err;
	} else {
		fw_emit_begin_hw(command->tag);
		fw_emit_op(GHCI_OP_INVALIDATE, 0x03u, NULL, 0u);
		(void)fw_emit_end();
	}
}

/*
 * CMD_COPY_BUFFER (0x40): 8 dwords
 */
void
fw_cmd_copy_buffer_packet(
	struct fw_command *command)
{
	uint64_t src_va = fw_reader_u64(command->reader);
	uint64_t dst_va = fw_reader_u64(command->reader);
	uint32_t size_bytes = fw_reader_u32(command->reader);
	uint32_t flags = fw_reader_u32(command->reader);
	uint32_t fill_data = fw_reader_u32(command->reader);
	struct fw_blt blt;

	if (!ghci_check_pkt(command, 8u, 0u))
		return;
	ghci_sync_session_state(command->tag);
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	if (in_render_pass != 0u || ghci_va_oob(src_va) || ghci_va_oob(dst_va) || (flags & ~0xFu) != 0u ||
	    ((flags & GHCI_COPY_BUFFER_FLAG_FILL_PATTERN) &&
	     ((dst_va & 3u) != 0u || (size_bytes & 3u) != 0u))) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (size_bytes == 0u)
		return;
	if ((dst_va + size_bytes) < dst_va || ghci_va_oob(dst_va + size_bytes - 1ull) ||
	    (((flags & GHCI_COPY_BUFFER_FLAG_FILL_PATTERN) == 0u) &&
	     ((src_va + size_bytes) < src_va || ghci_va_oob(src_va + size_bytes - 1ull)))) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (!ghci_has_blt() || (!(flags & GHCI_COPY_BUFFER_FLAG_FILL_PATTERN) &&
	    (((src_va | dst_va | size_bytes) & 3u) != 0u))) {
		int err = 0;
		ghci_sw_prep(command->tag);
		fw_wait_units();
		if (flags & GHCI_COPY_BUFFER_FLAG_FILL_PATTERN) {
			err = ghci_sw_fill_va(dst_va, size_bytes, fill_data);
		} else {
			uint32_t off = 0u;
			uint8_t buf[256];
			fw_wdt_hold(1);
			while (off < size_bytes) {
				uint32_t chunk = size_bytes - off;
				if (chunk > sizeof(buf))
					chunk = sizeof(buf);
				err = ghci_sw_copy_va(src_va + off, buf, chunk, 0);
				if (err != 0)
					break;
				err = ghci_sw_copy_va(dst_va + off, buf, chunk, 1);
				if (err != 0)
					break;
				off += chunk;
			}
			fw_wdt_hold(0);
		}
		ghci_sw_finish(command, err);
		return;
	}

	fw_emit_begin_hw(command->tag);
	if ((flags & GHCI_COPY_BUFFER_FLAG_FLUSH_SRC) != 0u) {
		fw_emit_ghci_fence_l2();
		fw_emit_op(GHCI_OP_INVALIDATE, 0x03u, NULL, 0u);
	}
	{
		uint32_t off = 0u;
		while (off < size_bytes) {
			uint32_t chunk = size_bytes - off;
			if (chunk > 65532u)
				chunk = 65532u;
			memset(&blt, 0, sizeof(blt));
			blt.op = (flags & GHCI_COPY_BUFFER_FLAG_FILL_PATTERN) ? GHCI_BLT_FILL : GHCI_BLT_COPY;
			blt.dst = dst_va + off;
			blt.dst_stride = chunk;
			blt.src = src_va + off;
			blt.src_stride = chunk;
			blt.size = GHCI_XY(chunk / 4u, 1u);
			blt.color[0] = fill_data;
			fw_blt_emit(&blt);
			off += chunk;
		}
	}
	if ((flags & GHCI_COPY_BUFFER_FLAG_ASYNC) == 0u)
		fw_emit_op(GHCI_OP_WAIT_IDLE, 0x02u, NULL, 0u);
	if ((flags & GHCI_COPY_BUFFER_FLAG_FLUSH_DST) != 0u) {
		fw_emit_ghci_fence_l2();
		fw_emit_op(GHCI_OP_INVALIDATE, 0x03u, NULL, 0u);
	}
	(void)fw_emit_end();
}

/*
 * CMD_FILL_BUFFER (0x43): 5 dwords
 */
void
fw_cmd_fill_buffer_packet(
	struct fw_command *command)
{
	uint64_t dst_va = fw_reader_u64(command->reader);
	uint32_t size_bytes = fw_reader_u32(command->reader);
	uint32_t pattern = fw_reader_u32(command->reader);
	struct fw_blt blt;

	if (!ghci_check_pkt(command, 5u, 0u))
		return;
	ghci_sync_session_state(command->tag);
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	if (in_render_pass != 0u || ghci_va_oob(dst_va) || (dst_va & 3u) != 0u || (size_bytes & 3u) != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (size_bytes == 0u)
		return;
	if ((dst_va + size_bytes) < dst_va || ghci_va_oob(dst_va + size_bytes - 1ull)) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (!ghci_has_blt()) {
		int err;
		ghci_sw_prep(command->tag);
		fw_wait_units();
		err = ghci_sw_fill_va(dst_va, size_bytes, pattern);
		ghci_sw_finish(command, err);
		return;
	}

	fw_emit_begin_hw(command->tag);
	ghci_blt_pre_sync();
	{
		uint32_t off = 0u;
		while (off < size_bytes) {
			uint32_t chunk = size_bytes - off;
			if (chunk > 65532u)
				chunk = 65532u;
			memset(&blt, 0, sizeof(blt));
			blt.op = GHCI_BLT_FILL;
			blt.dst = dst_va + off;
			blt.dst_stride = chunk;
			blt.size = GHCI_XY(chunk / 4u, 1u);
			blt.color[0] = pattern;
			fw_blt_emit(&blt);
			off += chunk;
		}
	}
	ghci_blt_post_sync();
	(void)fw_emit_end();
}

/*
 * CMD_COPY_IMAGE (0x41): 11 dwords (GHCI 1.1 adds dw10[11:10] aspect & dw10[13:12] samples_log2)
 */
void
fw_cmd_copy_image_packet(
	struct fw_command *command)
{
	uint64_t src_va = fw_reader_u64(command->reader);
	uint64_t dst_va = fw_reader_u64(command->reader);
	uint32_t src_pitch = fw_reader_u32(command->reader);
	uint32_t dst_pitch = fw_reader_u32(command->reader);
	uint32_t src_xy = fw_reader_u32(command->reader);
	uint32_t dst_xy = fw_reader_u32(command->reader);
	uint32_t extent = fw_reader_u32(command->reader);
	uint32_t fmt_flags = fw_reader_u32(command->reader);
	uint32_t fmt_id = fmt_flags & 0xFFu;
	uint32_t raw_st = (fmt_flags >> 8) & 1u;
	uint32_t raw_dt = (fmt_flags >> 9) & 1u;
	uint32_t aspect = (fmt_flags >> 10) & 3u;
	uint32_t samples_l2 = (fmt_flags >> 12) & 3u;
	struct ghci_fmt_desc fd;
	int f_ok = ghci_fmt_info(fmt_id, &fd);
	uint32_t tb = f_ok ? fd.bytes : 4u;
	uint32_t s_tiled, d_tiled;
	struct fw_blt blt;

	if (!ghci_check_pkt(command, 11u, 0u))
		return;
	ghci_sync_session_state(command->tag);
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	if (in_render_pass != 0u || !f_ok || ghci_va_oob(src_va) || ghci_va_oob(dst_va) ||
	    (fmt_flags >> 14) != 0u ||
	    aspect == 3u || samples_l2 == 3u ||
	    (aspect != 0u && fmt_id != GHCI_FMT_D24_UNORM_S8_UINT && fmt_id != GHCI_FMT_D32_SFLOAT_S8_UINT) ||
	    ((raw_st || raw_dt) && (fd.is_blk || (tb != 2u && tb != 4u))) ||
	    (raw_st && (src_va & 0x3Fu) != 0u) ||
	    (raw_dt && (dst_va & 0x3Fu) != 0u) ||
	    (samples_l2 != 0u && (raw_st || raw_dt || fd.is_blk)) ||
	    (extent & 0xFFFFu) == 0u || (extent >> 16) == 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (samples_l2 != 0u && (((hw_read(HW_DEVICE_CAPS) >> 31) & 1u) == 0u)) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	if (fd.is_blk) {
		uint32_t bw = fd.bw, bh = fd.bh;
		uint32_t sx = src_xy & 0xFFFFu, sy = src_xy >> 16;
		uint32_t dx = dst_xy & 0xFFFFu, dy = dst_xy >> 16;
		uint32_t w = extent & 0xFFFFu, h = extent >> 16;
		if ((sx % bw) != 0u || (sy % bh) != 0u || (dx % bw) != 0u || (dy % bh) != 0u) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
		src_xy = GHCI_XY(sx / bw, sy / bh);
		dst_xy = GHCI_XY(dx / bw, dy / bh);
		extent = GHCI_XY((w + bw - 1u) / bw, (h + bh - 1u) / bh);
	} else if (samples_l2 != 0u) {
		uint32_t mult = 1u << samples_l2;
		src_xy = GHCI_XY((src_xy & 0xFFFFu) * mult, src_xy >> 16);
		dst_xy = GHCI_XY((dst_xy & 0xFFFFu) * mult, dst_xy >> 16);
		extent = GHCI_XY((extent & 0xFFFFu) * mult, extent >> 16);
	}
	s_tiled = raw_st && !fd.is_blk && (tb == 2u || tb == 4u);
	d_tiled = raw_dt && !fd.is_blk && (tb == 2u || tb == 4u);
	if (aspect != 0u) {
		if (ghci_has_blt() && fmt_id == GHCI_FMT_D24_UNORM_S8_UINT && !s_tiled && !d_tiled) {
			memset(&blt, 0, sizeof(blt));
			blt.op = GHCI_BLT_COPY | fw_blt_pixel(4u) |
				GHCI_BLT_KEEP((aspect == 1u) ? 0x8u : 0x7u);
			blt.dst = dst_va;
			blt.dst_stride = dst_pitch;
			blt.src = src_va;
			blt.src_stride = src_pitch;
			blt.dst_xy = dst_xy;
			blt.src_xy = src_xy;
			blt.size = extent;
			ghci_blt_exec_sync(command->tag, &blt);
			return;
		}
		{
			uint32_t w = extent & 0xFFFFu, h = extent >> 16;
			uint32_t sx0 = src_xy & 0xFFFFu, sy0 = src_xy >> 16;
			uint32_t dx0 = dst_xy & 0xFFFFu, dy0 = dst_xy >> 16;
			uint32_t off = (aspect == 1u) ? 0u : ((fmt_id == GHCI_FMT_D24_UNORM_S8_UINT) ? 3u : 4u);
			uint32_t ab = (aspect == 1u) ? ((fmt_id == GHCI_FMT_D24_UNORM_S8_UINT) ? 3u : 4u) : 1u;
			uint32_t x, y;
			int err = 0;
			ghci_sw_prep(command->tag);
			(void)fw_wait_units();
			fw_wdt_hold(1);
			for (y = 0u; y < h && err == 0; y++) {
				for (x = 0u; x < w; x++) {
					uint8_t tmp[4];
					uint64_t sa = ghci_img_addr(src_va, src_pitch, sx0 + x, sy0 + y, tb, s_tiled) + off;
					uint64_t da = ghci_img_addr(dst_va, dst_pitch, dx0 + x, dy0 + y, tb, d_tiled) + off;
					err = ghci_sw_copy_va(sa, tmp, ab, 0);
					if (err != 0)
						break;
					err = ghci_sw_copy_va(da, tmp, ab, 1);
					if (err != 0)
						break;
				}
			}
			fw_wdt_hold(0);
			ghci_sw_finish(command, err);
			return;
		}
	}
	memset(&blt, 0, sizeof(blt));
	if (ghci_has_blt() && tb == 12u && !s_tiled && !d_tiled) {
		blt.op = GHCI_BLT_COPY | fw_blt_pixel(4u);
		blt.dst = dst_va;
		blt.dst_stride = dst_pitch;
		blt.src = src_va;
		blt.src_stride = src_pitch;
		blt.dst_xy = GHCI_XY((dst_xy & 0xFFFFu) * 3u, dst_xy >> 16);
		blt.src_xy = GHCI_XY((src_xy & 0xFFFFu) * 3u, src_xy >> 16);
		blt.size = GHCI_XY((extent & 0xFFFFu) * 3u, extent >> 16);
	} else if (!ghci_has_blt() || tb == 12u || (s_tiled && d_tiled)) {
		int err;
		ghci_sw_prep(command->tag);
		err = ghci_sw_blit(src_va, dst_va,
				       src_pitch, dst_pitch,
				       src_xy & 0xFFFFu, src_xy >> 16,
				       (src_xy & 0xFFFFu) + (extent & 0xFFFFu), (src_xy >> 16) + (extent >> 16),
				       dst_xy & 0xFFFFu, dst_xy >> 16,
				       (dst_xy & 0xFFFFu) + (extent & 0xFFFFu), (dst_xy >> 16) + (extent >> 16),
				       fmt_id, fmt_id,
				       0u, s_tiled, d_tiled);
		ghci_sw_finish(command, err);
		return;
	} else {
		blt.op = (s_tiled != d_tiled ?
			(d_tiled ? GHCI_BLT_TILE : GHCI_BLT_UNTILE) : GHCI_BLT_COPY) |
			fw_blt_pixel(tb);
		blt.dst = dst_va;
		blt.dst_stride = dst_pitch;
		blt.src = src_va;
		blt.src_stride = src_pitch;
		blt.dst_xy = dst_xy;
		blt.src_xy = src_xy;
		blt.size = extent;
	}

	ghci_blt_exec_sync(command->tag, &blt);
}

static uint64_t
ghci_img_addr(
	uint64_t base,
	uint32_t pitch,
	uint32_t x,
	uint32_t y,
	uint32_t tb,
	uint32_t tiled)
{
	if (!tiled || (tb != 2u && tb != 4u))
		return base + (uint64_t)y * pitch + (uint64_t)x * tb;
	return base + (uint64_t)(y >> 2) * ((uint64_t)pitch << 2) +
	       (uint64_t)(x >> 2) * (16ull * tb) +
	       (uint64_t)(((y & 3u) * 4u + (x & 3u)) * tb);
}

static uint32_t
ghci_q16_to_f32(int32_t q16)
{
	uint32_t bits, exp;
	if (q16 == 0)
		return 0u;
	bits = fw_f32_from_int(q16);
	exp = (bits >> 23) & 0xFFu;
	if (exp > 16u)
		return bits - (16u << 23);
	return 0u;
}

static __attribute__((noinline)) uint32_t
ghci_blit_div(
	uint64_t num,
	uint32_t den)
{
	return (uint32_t)(num / (uint64_t)den);
}

static __attribute__((noinline)) int32_t
ghci_lerp8(
	int32_t a,
	int32_t b,
	uint32_t f)
{
	return a + (int32_t)(((int64_t)(b - a) * (int64_t)f) >> 8);
}

static int
ghci_sw_blit(
	uint64_t src_va,
	uint64_t dst_va,
	uint32_t src_pitch,
	uint32_t dst_pitch,
	uint32_t sx0, uint32_t sy0, uint32_t sx1, uint32_t sy1,
	uint32_t dx0, uint32_t dy0, uint32_t dx1, uint32_t dy1,
	uint32_t src_fmt, uint32_t dst_fmt,
	uint32_t lin_flt, uint32_t src_tiled, uint32_t dst_tiled)
{
	struct ghci_fmt_desc sfd, dfd;
	uint32_t stb, dtb;
	uint32_t src_vk = ghci_fmt_to_vk(src_fmt);
	uint32_t dst_vk = ghci_fmt_to_vk(dst_fmt);
	uint32_t w = (dx1 >= dx0) ? (dx1 - dx0) : (dx0 - dx1);
	uint32_t h = (dy1 >= dy0) ? (dy1 - dy0) : (dy0 - dy1);
	uint32_t sw = (sx1 >= sx0) ? (sx1 - sx0) : (sx0 - sx1);
	uint32_t sh = (sy1 >= sy0) ? (sy1 - sy0) : (sy0 - sy1);
	uint32_t dy, dx, c;

	(void)ghci_fmt_info(src_fmt, &sfd);
	(void)ghci_fmt_info(dst_fmt, &dfd);
	stb = sfd.bytes;
	dtb = dfd.bytes;
	(void)fw_wait_units();
	fw_wdt_hold(1);

	for (dy = 0u; dy < h; dy++) {
		uint32_t sy_fp = lin_flt ? ghci_blit_div((((uint64_t)dy * 2ull + 1ull) * sh) << 7, h) : 0u;
		uint32_t sy_i = (sy_fp >= 128u) ? ((sy_fp - 128u) >> 8) : 0u;
		uint32_t fy = (sy_fp >= 128u) ? ((sy_fp - 128u) & 0xFFu) : 0u;
		uint32_t dy_pos = (dy1 > dy0) ? (dy0 + dy) : (dy0 - 1u - dy);
		for (dx = 0u; dx < w; dx++) {
			uint32_t dx_pos = (dx1 > dx0) ? (dx0 + dx) : (dx0 - 1u - dx);
			uint64_t d_va = ghci_img_addr(dst_va, dst_pitch, dx_pos, dy_pos, dtb, dst_tiled);
			uint32_t out_raw[4] = {0u, 0u, 0u, 0u};
			int err;
			if (!lin_flt) {
				uint32_t sy_off = ghci_blit_div((uint64_t)dy * sh, h);
				uint32_t sx_off = ghci_blit_div((uint64_t)dx * sw, w);
				uint32_t sy_pos = (sy1 > sy0) ? (sy0 + sy_off) : (sy0 - 1u - sy_off);
				uint32_t sx_pos = (sx1 > sx0) ? (sx0 + sx_off) : (sx0 - 1u - sx_off);
				uint64_t s_va = ghci_img_addr(src_va, src_pitch, sx_pos, sy_pos, stb, src_tiled);
				uint32_t s_raw[4] = {0u, 0u, 0u, 0u};
				err = ghci_sw_copy_va(s_va, s_raw, stb, 0);
				if (err != 0)
					goto blit_done;
				if (src_fmt == dst_fmt) {
					memcpy(out_raw, s_raw, dtb);
				} else {
					uint32_t col[4];
					if (fw_format_unpack_color(src_vk, s_raw, col) != 0 ||
					    fw_format_pack_color(dst_vk, col, out_raw) != 0) {
						err = FW_VK_ERROR_UNKNOWN;
						goto blit_done;
					}
				}
			} else {
				uint32_t sx_fp = ghci_blit_div((((uint64_t)dx * 2ull + 1ull) * sw) << 7, w);
				uint32_t sx_i = (sx_fp >= 128u) ? ((sx_fp - 128u) >> 8) : 0u;
				uint32_t fx = (sx_fp >= 128u) ? ((sx_fp - 128u) & 0xFFu) : 0u;
				uint32_t sx_a = (sx_i < sw) ? sx_i : (sw - 1u);
				uint32_t sx_b = (sx_a + 1u < sw) ? (sx_a + 1u) : sx_a;
				uint32_t sy_a = (sy_i < sh) ? sy_i : (sh - 1u);
				uint32_t sy_b = (sy_a + 1u < sh) ? (sy_a + 1u) : sy_a;
				uint32_t x_idx[2], y_idx[2], cols[4][4], out_c[4];
				uint32_t n;
				x_idx[0] = (sx1 > sx0) ? (sx0 + sx_a) : (sx0 - 1u - sx_a);
				x_idx[1] = (sx1 > sx0) ? (sx0 + sx_b) : (sx0 - 1u - sx_b);
				y_idx[0] = (sy1 > sy0) ? (sy0 + sy_a) : (sy0 - 1u - sy_a);
				y_idx[1] = (sy1 > sy0) ? (sy0 + sy_b) : (sy0 - 1u - sy_b);
				for (n = 0u; n < 4u; n++) {
					uint64_t s_va = ghci_img_addr(src_va, src_pitch,
						x_idx[n & 1u], y_idx[n >> 1], stb, src_tiled);
					uint32_t s_raw[4] = {0u, 0u, 0u, 0u};
					err = ghci_sw_copy_va(s_va, s_raw, stb, 0);
					if (err != 0)
						goto blit_done;
					if (fw_format_unpack_color(src_vk, s_raw, cols[n]) != 0) {
						err = FW_VK_ERROR_UNKNOWN;
						goto blit_done;
					}
				}
				for (c = 0u; c < 4u; c++) {
					int32_t q00 = fw_f32_fixed(cols[0][c], 16u, -65536000, 65536000);
					int32_t q10 = fw_f32_fixed(cols[1][c], 16u, -65536000, 65536000);
					int32_t q01 = fw_f32_fixed(cols[2][c], 16u, -65536000, 65536000);
					int32_t q11 = fw_f32_fixed(cols[3][c], 16u, -65536000, 65536000);
					int32_t top = ghci_lerp8(q00, q10, fx);
					int32_t bot = ghci_lerp8(q01, q11, fx);
					out_c[c] = ghci_q16_to_f32(ghci_lerp8(top, bot, fy));
				}
				if (fw_format_pack_color(dst_vk, out_c, out_raw) != 0) {
					err = FW_VK_ERROR_UNKNOWN;
					goto blit_done;
				}
			}
			err = ghci_sw_copy_va(d_va, out_raw, dtb, 1);
			if (err != 0) {
			blit_done:
				fw_wdt_hold(0);
				return err;
			}
		}
	}
	fw_wdt_hold(0);
	return 0;
}

static void
ghci_fmt_blit_caps(
	uint32_t fmt,
	uint32_t src_tiled,
	uint32_t dst_tiled,
	uint32_t *blit_src,
	uint32_t *blit_dst)
{
	*blit_src = 0u;
	*blit_dst = 0u;
	if (fmt >= ghci_fmt_count())
		return;
	if (ghci_cap_word(GHCI_CAP_W_FMT_BASE + 0x20u) != 0u) {
		uint32_t w = ghci_cap_word(GHCI_CAP_W_FMT_BASE + fmt);
		*blit_src = ((w & (src_tiled ? (1u << 6) : (1u << 15))) != 0u) ? 1u : 0u;
		*blit_dst = ((w & (dst_tiled ? (1u << 7) : (1u << 16))) != 0u) ? 1u : 0u;
		return;
	}
	if (fmt >= 0x80u)
		return;
	switch (fmt) {
	case 0x01u: case 0x06u: case 0x07u:
	case 0x11u: case 0x19u: case 0x21u:
		*blit_src = 1u;
		break;
	case 0x70u: case 0x71u: case 0x72u: case 0x74u:
	case 0x30u: case 0x31u: case 0x38u: case 0x39u:
	case 0x40u: case 0x41u:
	case 0x62u: case 0x63u: case 0x64u:
	case 0x73u: case 0x75u:
		break;
	default:
		*blit_src = 1u;
		*blit_dst = 1u;
		break;
	}
}

/*
 * CMD_BLIT (0x42): 12 dwords
 */
void
fw_cmd_blit_packet(
	struct fw_command *command)
{
	uint64_t src_va = fw_reader_u64(command->reader);
	uint64_t dst_va = fw_reader_u64(command->reader);
	uint32_t src_pitch = fw_reader_u32(command->reader);
	uint32_t dst_pitch = fw_reader_u32(command->reader);
	uint32_t src_min = fw_reader_u32(command->reader);
	uint32_t src_max = fw_reader_u32(command->reader);
	uint32_t dst_min = fw_reader_u32(command->reader);
	uint32_t dst_max = fw_reader_u32(command->reader);
	uint32_t fmt_flt = fw_reader_u32(command->reader);
	struct ghci_fmt_desc sfd, dfd;
	int sf_ok = ghci_fmt_info(fmt_flt & 0xFFu, &sfd);
	uint32_t dst_fmt = (fmt_flt >> 8) & 0xFFu;
	int df_ok = ghci_fmt_info(dst_fmt, &dfd);
	uint32_t tb = sf_ok ? sfd.bytes : 4u;
	uint32_t sx0 = src_min & 0xFFFFu, sy0 = src_min >> 16;
	uint32_t sx1 = src_max & 0xFFFFu, sy1 = src_max >> 16;
	uint32_t dx0 = dst_min & 0xFFFFu, dy0 = dst_min >> 16;
	uint32_t dx1 = dst_max & 0xFFFFu, dy1 = dst_max >> 16;
	uint32_t w = (dx1 >= dx0) ? (dx1 - dx0) : (dx0 - dx1);
	uint32_t h = (dy1 >= dy0) ? (dy1 - dy0) : (dy0 - dy1);
	uint32_t sw = (sx1 >= sx0) ? (sx1 - sx0) : (sx0 - sx1);
	uint32_t sh = (sy1 >= sy0) ? (sy1 - sy0) : (sy0 - sy1);
	uint32_t lin_flt = (fmt_flt >> 16) & 1u;
	uint32_t src_tiled = (fmt_flt >> 17) & 1u;
	uint32_t dst_tiled = (fmt_flt >> 18) & 1u;
	struct fw_blt blt;

	if (!ghci_check_pkt(command, 12u, 0u))
		return;
	ghci_sync_session_state(command->tag);
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	if (ghci_has_blt() && (w != sw || h != sh) &&
	    (((ghci_ext_cap_feature() >> 31) & 1u) == 0u)) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	{
		uint32_t blit_src_ok = 0u, blit_dst_ok = 0u, dummy_ok = 0u;
		if (ghci_has_blt()) {
			ghci_fmt_blit_caps(fmt_flt & 0xFFu, src_tiled, dst_tiled, &blit_src_ok, &dummy_ok);
			ghci_fmt_blit_caps(dst_fmt, src_tiled, dst_tiled, &dummy_ok, &blit_dst_ok);
		} else {
			blit_src_ok = 1u;
			blit_dst_ok = 1u;
		}
		if (in_render_pass != 0u || !sf_ok || !df_ok || dst_fmt == 0u || !blit_src_ok || !blit_dst_ok ||
		    ghci_va_oob(src_va) || ghci_va_oob(dst_va) ||
		    (fmt_flt >> 19) != 0u || w == 0u || h == 0u || sx1 == sx0 || sy1 == sy0 ||
		    ((src_tiled && (sfd.is_blk || (tb != 2u && tb != 4u) || (src_va & 0x3Fu) != 0u)) ||
		     (dst_tiled && (dfd.is_blk || (dfd.bytes != 2u && dfd.bytes != 4u) || (dst_va & 0x3Fu) != 0u))) ||
		    (lin_flt && sfd.is_int)) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
	}
	if (bound_session_dropped != 0u)
		return;
	memset(&blt, 0, sizeof(blt));
	blt.dst = dst_va;
	blt.dst_stride = dst_pitch;
	blt.src = src_va;
	blt.src_stride = src_pitch;

	{
		uint32_t hw_src_tiled = src_tiled && !sfd.is_blk && (tb == 2u || tb == 4u);
		uint32_t hw_dst_tiled = dst_tiled && !dfd.is_blk && (dfd.bytes == 2u || dfd.bytes == 4u);

		if (ghci_has_blt() &&
		    dst_fmt == (fmt_flt & 0xFFu) && !lin_flt &&
		    w == sw && h == sh && sx1 > sx0 && sy1 > sy0 && dx1 > dx0 && dy1 > dy0 &&
		    !(hw_src_tiled && hw_dst_tiled) &&
		    ((hw_src_tiled == hw_dst_tiled) || (tb == 2u || tb == 4u)) &&
		    (tb != 12u || (!hw_src_tiled && !hw_dst_tiled))) {
			if (tb == 12u) {
				blt.op = GHCI_BLT_COPY | fw_blt_pixel(4u);
				blt.dst_xy = GHCI_XY(dx0 * 3u, dy0);
				blt.src_xy = GHCI_XY(sx0 * 3u, sy0);
				blt.size = GHCI_XY(w * 3u, h);
			} else {
				uint32_t op = GHCI_BLT_COPY;
				if (hw_src_tiled && !hw_dst_tiled)
					op = GHCI_BLT_UNTILE;
				else if (!hw_src_tiled && hw_dst_tiled)
					op = GHCI_BLT_TILE;
				blt.op = op | fw_blt_pixel(tb);
				blt.dst_xy = GHCI_XY(dx0, dy0);
				blt.src_xy = GHCI_XY(sx0, sy0);
				blt.size = GHCI_XY(w, h);
			}
			ghci_blt_exec_sync(command->tag, &blt);
		} else {
			int err;
			ghci_sw_prep(command->tag);
			err = ghci_sw_blit(src_va, dst_va,
					       src_pitch, dst_pitch,
					       sx0, sy0, sx1, sy1, dx0, dy0, dx1, dy1,
					       fmt_flt & 0xFFu, dst_fmt,
					       lin_flt, hw_src_tiled, hw_dst_tiled);
			ghci_sw_finish(command, err);
		}
	}
}

/*
 * CMD_RESOLVE_IMAGE (0x44): 11 dwords
 */
void
fw_cmd_resolve_image_packet(
	struct fw_command *command)
{
	uint64_t src_va = fw_reader_u64(command->reader);
	uint64_t dst_va = fw_reader_u64(command->reader);
	uint32_t src_pitch = fw_reader_u32(command->reader);
	uint32_t dst_pitch = fw_reader_u32(command->reader);
	uint32_t src_xy = fw_reader_u32(command->reader);
	uint32_t dst_xy = fw_reader_u32(command->reader);
	uint32_t extent = fw_reader_u32(command->reader);
	uint32_t params = fw_reader_u32(command->reader);
	struct ghci_fmt_desc fd;
	int f_ok = ghci_fmt_info(params & 0xFFu, &fd);
	uint32_t tb = f_ok ? fd.bytes : 4u;
	uint32_t mode = (params >> 8) & 3u;
	uint32_t samples = (params >> 10) & 3u;
	struct fw_blt blt;

	if (!ghci_check_pkt(command, 11u, 0u))
		return;
	ghci_sync_session_state(command->tag);
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	if (((hw_read(HW_DEVICE_CAPS) >> 31) & 1u) == 0u) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	if (in_render_pass != 0u || !f_ok || fd.is_blk || ghci_va_oob(src_va) || ghci_va_oob(dst_va) ||
	    (fd.is_ycbcr && (ghci_ext_cap_feature2() & GHCI_CAP2_SAMPLER_YCBCR) == 0u) ||
	    (params >> 12) != 0u || (samples != 1u && samples != 2u) ||
	    (mode == 0u && f_ok && (fd.is_ds || fd.is_int)) ||
	    (extent & 0xFFFFu) == 0u || (extent >> 16) == 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (!ghci_hw_resolve_ok(params & 0xFFu, (samples == 1u) ? 2u : 4u, mode)) {
		int err;
		ghci_sw_prep(command->tag);
		err = ghci_sw_resolve(src_va, dst_va,
					  src_pitch, dst_pitch, src_xy, dst_xy,
					  extent, params & 0xFFu, tb, (samples == 1u) ? 2u : 4u, mode);
		ghci_sw_finish(command, err);
		return;
	}
	memset(&blt, 0, sizeof(blt));
	blt.op = GHCI_BLT_RESOLVE | fw_blt_pixel(tb);
	blt.dst = dst_va;
	blt.dst_stride = dst_pitch;
	blt.src = src_va;
	blt.src_stride = src_pitch;
	blt.dst_xy = dst_xy;
	blt.src_xy = src_xy;
	blt.size = extent;
	blt.resolve = ((samples == 1u) ? GHCI_BLT_RSV_SAMPLES2 : GHCI_BLT_RSV_SAMPLES4) |
		(((mode == 3u) ? 2u : fw_resolve_average(ghci_fmt_to_vk(params & 0xFFu))) << 4);

	ghci_blt_exec_sync(command->tag, &blt);
}

static int
ghci_emit_aspect_copy(
	uint32_t tag,
	int img_to_buf,
	uint64_t buf_va,
	uint32_t buf_pitch,
	uint64_t img_va,
	uint32_t img_pitch,
	uint32_t img_xy,
	uint32_t extent,
	uint32_t fmt_id,
	uint32_t aspect,
	uint32_t tiled)
{
	struct fw_blt blt;
	uint32_t w = extent & 0xFFFFu;
	uint32_t h = extent >> 16;
	uint32_t ix = img_xy & 0xFFFFu;
	uint32_t iy = img_xy >> 16;
	uint32_t elem_tb, img_bpp, img_off, x, y;

	if (ghci_has_blt() && fmt_id == GHCI_FMT_D24_UNORM_S8_UINT && aspect == 1u && tiled == 0u) {
		if (img_to_buf) {
			uint32_t zero[4] = { 0u, 0u, 0u, 0u };
			uint32_t rect[4] = { 0u, 0u, w, h };
			fw_blt_fill_rect(buf_va, buf_pitch, 4u, 1u, rect, zero, 0u);
		}
		memset(&blt, 0, sizeof(blt));
		blt.op = GHCI_BLT_COPY | fw_blt_pixel(4u) | GHCI_BLT_KEEP(0x8u);
		blt.dst = img_to_buf ? buf_va : img_va;
		blt.dst_stride = img_to_buf ? buf_pitch : img_pitch;
		blt.src = img_to_buf ? img_va : buf_va;
		blt.src_stride = img_to_buf ? img_pitch : buf_pitch;
		if (img_to_buf)
			blt.src_xy = img_xy;
		else
			blt.dst_xy = img_xy;
		blt.size = extent;
		fw_blt_emit(&blt);
		return 0;
	}
	elem_tb = (aspect == 1u) ? 4u : 1u;
	img_bpp = (fmt_id == GHCI_FMT_D24_UNORM_S8_UINT) ? 4u : 8u;
	img_off = (aspect == 1u) ? 0u : ((fmt_id == GHCI_FMT_D24_UNORM_S8_UINT) ? 3u : 4u);
	fw_emit_op(GHCI_OP_WAIT_IDLE, 0x7Eu, NULL, 0u);
	fw_emit_ghci_fence_l2();
	fw_emit_op(GHCI_OP_INVALIDATE, 0x03u, NULL, 0u);
	(void)fw_emit_end();
	(void)fw_wait_units();
	fw_wdt_hold(1);
	for (y = 0u; y < h; y++) {
		for (x = 0u; x < w; x++) {
			uint64_t b_addr = buf_va + (uint64_t)y * buf_pitch + (uint64_t)x * elem_tb;
			uint64_t i_addr = ghci_img_addr(img_va, img_pitch, ix + x, iy + y, img_bpp, tiled) + img_off;
			uint8_t tmp[4] = { 0u, 0u, 0u, 0u };
			int err;
			if (img_to_buf) {
				err = ghci_sw_copy_va(i_addr, tmp, elem_tb, 0);
				if (err != 0)
					goto fail_sw;
				if (fmt_id == GHCI_FMT_D24_UNORM_S8_UINT && aspect == 1u)
					tmp[3] = 0u;
				err = ghci_sw_copy_va(b_addr, tmp, elem_tb, 1);
				if (err != 0)
					goto fail_sw;
			} else {
				err = ghci_sw_copy_va(b_addr, tmp, elem_tb, 0);
				if (err != 0)
					goto fail_sw;
				if (fmt_id == GHCI_FMT_D24_UNORM_S8_UINT && aspect == 1u) {
					uint8_t cur[4] = { 0u, 0u, 0u, 0u };
					err = ghci_sw_copy_va(i_addr, cur, 4u, 0);
					if (err != 0)
						goto fail_sw;
					tmp[3] = cur[3];
				}
				err = ghci_sw_copy_va(i_addr, tmp, elem_tb, 1);
				if (err != 0)
					goto fail_sw;
			}
			continue;
		fail_sw:
			fw_wdt_hold(0);
			fw_emit_begin_hw(tag);
			return err;
		}
	}
	fw_wdt_hold(0);
	fw_emit_begin_hw(tag);
	return 0;
}

static int
ghci_va_aligned(uint64_t va, uint32_t align)
{
	if (align <= 1u)
		return 1;
	if ((align & (align - 1u)) == 0u)
		return (va & (uint64_t)(align - 1u)) == 0ull;
	/* Only non-power-of-two element size in GHCI is 12 (R32G32B32_*): 2^32 mod 3 == 1 */
	return (va & 3ull) == 0ull &&
	       ((((uint32_t)(va >> 32) % 3u) + ((uint32_t)va % 3u)) % 3u) == 0u;
}

static void
ghci_copy_buf_img(
	struct fw_command *command,
	int img_to_buf)
{
	uint64_t src_va = fw_reader_u64(command->reader);
	uint64_t dst_va = fw_reader_u64(command->reader);
	uint32_t p0 = fw_reader_u32(command->reader);
	uint32_t p1 = fw_reader_u32(command->reader);
	uint32_t img_xy = fw_reader_u32(command->reader);
	uint32_t extent = fw_reader_u32(command->reader);
	uint32_t fmt_flags = fw_reader_u32(command->reader);
	uint32_t fmt_id = fmt_flags & 0xFFu;
	uint32_t aspect = ghci_hdr_flags() & 3u;
	uint64_t buf_va = img_to_buf ? dst_va : src_va;
	uint64_t img_va = img_to_buf ? src_va : dst_va;
	uint32_t buf_pitch = img_to_buf ? p1 : p0;
	uint32_t img_pitch = img_to_buf ? p0 : p1;
	struct ghci_fmt_desc fd;
	int f_ok = ghci_fmt_info(fmt_id, &fd);
	uint32_t tb = f_ok ? fd.bytes : 4u;
	struct fw_blt blt;
	uint32_t tiled;

	if (!ghci_check_pkt(command, 10u, 3u))
		return;
	ghci_sync_session_state(command->tag);
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	if (in_render_pass != 0u || !f_ok || aspect == 3u ||
	    (aspect != 0u && fmt_id != GHCI_FMT_D24_UNORM_S8_UINT && fmt_id != GHCI_FMT_D32_SFLOAT_S8_UINT) ||
	    ghci_va_oob(src_va) || ghci_va_oob(dst_va) ||
	    (fmt_flags >> 9) != 0u ||
	    (((fmt_flags >> 8) & 1u) != 0u && (fd.is_blk || (tb != 2u && tb != 4u) || (img_va & 0x3Fu) != 0u)) ||
	    !ghci_va_aligned(buf_va, (aspect != 0u) ? 4u : tb) ||
	    (extent & 0xFFFFu) == 0u || (extent >> 16) == 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (fd.is_blk) {
		uint32_t bw = fd.bw, bh = fd.bh;
		uint32_t ix = img_xy & 0xFFFFu, iy = img_xy >> 16;
		uint32_t w = extent & 0xFFFFu, h = extent >> 16;
		if ((ix % bw) != 0u || (iy % bh) != 0u) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
		img_xy = GHCI_XY(ix / bw, iy / bh);
		extent = GHCI_XY((w + bw - 1u) / bw, (h + bh - 1u) / bh);
	}
	if (aspect != 0u) {
		int err;
		fw_emit_begin_hw(command->tag);
		ghci_blt_pre_sync();
		err = ghci_emit_aspect_copy(command->tag, img_to_buf, buf_va, buf_pitch,
					    img_va, img_pitch, img_xy, extent, fmt_id, aspect,
					    (fmt_flags >> 8) & 1u);
		if (err != 0) {
			(void)fw_emit_end();
			command->status = err;
			return;
		}
		ghci_blt_post_sync();
		(void)fw_emit_end();
		return;
	}
	memset(&blt, 0, sizeof(blt));
	tiled = ((fmt_flags >> 8) & 1u) && !fd.is_blk && (tb == 2u || tb == 4u);
	if (ghci_has_blt() && tb == 12u && !tiled) {
		blt.op = GHCI_BLT_COPY | fw_blt_pixel(4u);
		blt.dst = dst_va;
		blt.dst_stride = p1;
		blt.src = src_va;
		blt.src_stride = p0;
		if (img_to_buf)
			blt.src_xy = GHCI_XY((img_xy & 0xFFFFu) * 3u, img_xy >> 16);
		else
			blt.dst_xy = GHCI_XY((img_xy & 0xFFFFu) * 3u, img_xy >> 16);
		blt.size = GHCI_XY((extent & 0xFFFFu) * 3u, extent >> 16);
	} else if (!ghci_has_blt() || tb == 12u) {
		int err;
		uint32_t ix = img_xy & 0xFFFFu, iy = img_xy >> 16;
		uint32_t w = extent & 0xFFFFu, h = extent >> 16;
		ghci_sw_prep(command->tag);
		err = ghci_sw_blit(src_va, dst_va, p0, p1,
				   img_to_buf ? ix : 0u, img_to_buf ? iy : 0u,
				   img_to_buf ? (ix + w) : w, img_to_buf ? (iy + h) : h,
				   img_to_buf ? 0u : ix, img_to_buf ? 0u : iy,
				   img_to_buf ? w : (ix + w), img_to_buf ? h : (iy + h),
				   fmt_id, fmt_id, 0u,
				   img_to_buf ? tiled : 0u, img_to_buf ? 0u : tiled);
		ghci_sw_finish(command, err);
		return;
	} else {
		blt.op = (tiled ? (img_to_buf ? GHCI_BLT_UNTILE : GHCI_BLT_TILE) : GHCI_BLT_COPY) |
			fw_blt_pixel(tb);
		blt.dst = dst_va;
		blt.dst_stride = p1;
		blt.src = src_va;
		blt.src_stride = p0;
		if (img_to_buf)
			blt.src_xy = img_xy;
		else
			blt.dst_xy = img_xy;
		blt.size = extent;
	}

	ghci_blt_exec_sync(command->tag, &blt);
}

/*
 * CMD_COPY_BUFFER_TO_IMAGE (0x45): 10 dwords
 */
void
fw_cmd_copy_buffer_to_image_packet(
	struct fw_command *command)
{
	ghci_copy_buf_img(command, 0);
}

/*
 * CMD_COPY_IMAGE_TO_BUFFER (0x46): 10 dwords
 */
void
fw_cmd_copy_image_to_buffer_packet(
	struct fw_command *command)
{
	ghci_copy_buf_img(command, 1);
}

/*
 * Narrow 4B/8B non-RMW write to a validated session GPU VA (avoids 64B DMA RMW clobber, M2).
 * Uses 1x1 BLT_FILL (exact 4B/8B req_be, MMU/L2/PROT compliant) when BLT is present;
 * falls back to C_CPU DMA on compute-only builds without BLT.
 */
static int
ghci_write_narrow_va(
	uint32_t tag,
	uint64_t dst_va,
	uint64_t pa,
	uint32_t dflags,
	uint32_t lo,
	uint32_t hi,
	uint32_t is64,
	int inval)
{
	if (ghci_has_blt()) {
		struct fw_blt blt;
		uint32_t bytes = is64 ? 8u : 4u;
		memset(&blt, 0, sizeof(blt));
		blt.op = GHCI_BLT_FILL | fw_blt_pixel(bytes);
		blt.dst = dst_va;
		blt.dst_stride = bytes;
		blt.size = (1u << 16) | 1u;
		blt.color[0] = lo;
		blt.color[1] = hi;
		fw_emit_begin_hw(tag);
		fw_blt_emit(&blt);
		if (inval)
			fw_emit_op(GHCI_OP_INVALIDATE, 0x03u, NULL, 0u);
		(void)fw_emit_end();
		return 0;
	}
	{
		uint32_t vals[2];
		uint32_t old_mode = fw_dma_mode(dflags);
		int err;
		vals[0] = lo;
		vals[1] = hi;
		err = fw_copy_out64(pa, vals, is64 ? 8u : 4u);
		(void)fw_dma_mode(old_mode);
		if (err != 0)
			return -1;
		if (inval) {
			fw_emit_begin_hw(tag);
			fw_emit_op(GHCI_OP_INVALIDATE, 0x03u, NULL, 0u);
			(void)fw_emit_end();
		}
		return 0;
	}
}

/*
 * Narrow atomic 8B non-RMW write to a physical address (L2-bypassing, c_req_prot=0).
 * Uses atg_cp_fence (exact 8B req_be) via OP_RESULT (<4GiB) or CMD_WRITE_MEM (>=4GiB).
 */
static int
ghci_write_narrow_pa64(
	uint64_t pa,
	uint32_t lo,
	uint32_t hi)
{
	if (!bound_session_dropped) {
		if ((pa >> 32) == 0ull) {
			uint32_t pay[3];
			pay[0] = (uint32_t)pa;
			pay[1] = lo;
			pay[2] = hi;
			fw_emit_begin_hw(0u);
			fw_emit_set_self(1);
			fw_emit_op(GHCI_OP_RESULT, 0u, pay, 3u);
			(void)fw_emit_end();
			return 0;
		}
		if (!fw_mmu_walker_present() || mmu_enabled) {
			fw_emit_begin_hw(0u);
			fw_emit_set_self(1);
			fw_emit_ghci_write_mem64(pa, lo, hi);
			(void)fw_emit_end();
			return 0;
		}
	}
	{
		uint32_t vals[2];
		vals[0] = lo;
		vals[1] = hi;
		return fw_copy_out64_nc(pa, vals, 8u);
	}
}

/*
 * CMD_WRITE_TIMESTAMP (0x35): 4 dwords
 */
void
fw_cmd_write_timestamp_packet(
	struct fw_command *command)
{
	uint64_t dst_addr = fw_reader_u64(command->reader);
	uint32_t stage = fw_reader_u32(command->reader);
	uint32_t hdr_flags = ghci_hdr_flags();
	uint64_t pa = dst_addr;
	uint64_t ts;

	if (!ghci_check_pkt(command, 4u, 1u))
		return;
	if (sec_hdr_active && hdr_flags != 0u) {
		command->status = -102;
		return;
	}
	if (hdr_flags == 0u) {
		ghci_sync_session_state(command->tag);
		if (!ghci_require_mmu(command))
			return;
	}
	if ((hdr_flags == 0u && ghci_va_oob(dst_addr)) || (dst_addr & 7u) != 0u || stage > 2u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (hdr_flags == 0u && bound_session_dropped != 0u)
		return;
	if (stage >= 1u)
		(void)fw_wait_units();
	ts = ghci_read_cycle64();
	if (ts == 0ull)
		ts = 1ull;
	if (hdr_flags == 0u) {
		uint32_t dflags = 0u;
		if (fw_mmu_walker_present()) {
			int tr = fw_mmu_translate_ex(bound_session_id, dst_addr, 1, &pa, &dflags);
			if (tr != 0) {
				ghci_fault_va_set(dst_addr);
				command->aux = 1;
				command->status = (tr == -2) ? -101 : -100;
				return;
			}
		} else if (fw_prot_present()) {
			if (fw_prot_check_write(bound_session_id, dst_addr, 8u) != 0) {
				ghci_fault_va_set(dst_addr);
				command->aux = 1;
				command->status = -102;
				return;
			}
		}
		if (!ghci_pa_valid(pa, 8u)) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
		if (ghci_write_narrow_va(command->tag, dst_addr, pa, dflags,
					 (uint32_t)ts, (uint32_t)(ts >> 32), 1u, 0) != 0)
			command->status = FW_VK_ERROR_DEVICE_LOST;
	} else {
		if (!ghci_pa_valid(pa, 8u)) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
		if (ghci_write_narrow_pa64(pa, (uint32_t)ts, (uint32_t)(ts >> 32)) != 0)
			command->status = FW_VK_ERROR_DEVICE_LOST;
	}
}

/*
 * CMD_BEGIN_QUERY (0x36): 4 dwords
 */
void
fw_cmd_begin_query_packet(
	struct fw_command *command)
{
	uint64_t pool_va = fw_reader_u64(command->reader);
	uint32_t idx_flags = fw_reader_u32(command->reader);
	uint32_t q_idx = idx_flags & 0xFFFFFFu;
	uint32_t avail = (idx_flags >> 25) & 1u;
	uint64_t slot_va = pool_va + (uint64_t)q_idx * (avail ? 16ull : 8ull);
	uint32_t bytes = avail ? 16u : 8u;
	uint32_t zero = 0u;

	if (!ghci_check_pkt(command, 4u, 0u))
		return;
	ghci_sync_session_state(command->tag);
	if ((hw_read(HW_UNITS) & (1u << 4)) == 0u) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	if (query_active != 0u ||
	    ghci_va_oob(pool_va) || ghci_va_oob(slot_va) || (avail != 0u && ghci_va_oob(slot_va + 8ull)) ||
	    (pool_va & 7u) != 0u || (idx_flags >> 26) != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (fw_mmu_walker_present()) {
		uint64_t pa = 0ull;
		int tr = fw_mmu_translate_ex(bound_session_id, slot_va, 1, &pa, NULL);
		if (tr != 0) {
			ghci_fault_va_set(slot_va);
			command->aux = 1;
			command->status = (tr == -2) ? -101 : -100;
			return;
		}
		if (avail != 0u) {
			tr = fw_mmu_translate_ex(bound_session_id, slot_va + 8ull, 1, &pa, NULL);
			if (tr != 0) {
				ghci_fault_va_set(slot_va + 8ull);
				command->aux = 1;
				command->status = (tr == -2) ? -101 : -100;
				return;
			}
		}
	} else if (fw_prot_present()) {
		if (fw_prot_check_write(bound_session_id, slot_va, bytes) != 0) {
			ghci_fault_va_set(slot_va);
			command->aux = 1;
			command->status = -102;
			return;
		}
	}
	query_active = 1u;
	query_pool_va = pool_va;
	query_idx = q_idx;
	query_flags = (idx_flags >> 24) & 3u;
	query_mv_used = 0u;
	query_mv_count = 0u;
	memset(query_mv_accum, 0, sizeof(query_mv_accum));
	if (in_render_pass != 0u)
		ghci_query_note_views();
	fw_emit_begin_hw(command->tag);
	fw_emit_op(GHCI_OP_QUERY, 1u, &zero, 1u);
	bound_rop_ctrl |= 1u;
	fw_emit_set(GHCI_S_ROP_CTRL, bound_rop_ctrl);
	(void)fw_emit_end();
}

/*
 * CMD_END_QUERY (0x37): 4 dwords
 */
void
fw_cmd_end_query_packet(
	struct fw_command *command)
{
	uint64_t pool_va = fw_reader_u64(command->reader);
	uint32_t idx_flags = fw_reader_u32(command->reader);
	uint32_t q_idx = idx_flags & 0xFFFFFFu;
	uint32_t avail = (idx_flags >> 25) & 1u;
	uint64_t slot_va = pool_va + (uint64_t)q_idx * (avail ? 16ull : 8ull);
	uint64_t pa = slot_va;
	uint64_t pa_avail = slot_va + 8ull;
	uint32_t dflags = 0u;
	uint32_t dflags_avail = 0u;
	uint32_t addr32;

	if (!ghci_check_pkt(command, 4u, 0u))
		return;
	ghci_sync_session_state(command->tag);
	if ((hw_read(HW_UNITS) & (1u << 4)) == 0u) {
		command->status = FW_VK_ERROR_FEATURE_NOT_PRESENT;
		return;
	}
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	if (query_active == 0u ||
	    pool_va != query_pool_va || q_idx != query_idx || ((idx_flags >> 24) & 3u) != query_flags ||
	    ghci_va_oob(pool_va) || ghci_va_oob(slot_va) || (avail != 0u && ghci_va_oob(slot_va + 8ull)) ||
	    (pool_va & 7u) != 0u || (idx_flags >> 26) != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	query_active = 0u;
	if (fw_mmu_walker_present()) {
		int tr = fw_mmu_translate_ex(bound_session_id, slot_va, 1, &pa, &dflags);
		if (tr != 0) {
			ghci_fault_va_set(slot_va);
			command->aux = 1;
			command->status = (tr == -2) ? -101 : -100;
			return;
		}
		if (avail != 0u) {
			tr = fw_mmu_translate_ex(bound_session_id, slot_va + 8ull, 1, &pa_avail, &dflags_avail);
			if (tr != 0) {
				ghci_fault_va_set(slot_va + 8ull);
				command->aux = 1;
				command->status = (tr == -2) ? -101 : -100;
				return;
			}
		}
	} else if (fw_prot_present()) {
		if (fw_prot_check_write(bound_session_id, slot_va, avail ? 16u : 8u) != 0) {
			ghci_fault_va_set(slot_va);
			command->aux = 1;
			command->status = -102;
			return;
		}
	}
	if ((pa >> 32) != 0ull) {
		uint32_t addr2[2];
		addr2[0] = (uint32_t)pa;
		addr2[1] = (uint32_t)(pa >> 32);
		fw_emit_begin_hw(command->tag);
		fw_emit_op(GHCI_OP_QUERY, 0u, addr2, 2u);
		bound_rop_ctrl &= ~1u;
		fw_emit_set(GHCI_S_ROP_CTRL, bound_rop_ctrl);
		(void)fw_emit_end();
	} else {
		addr32 = (uint32_t)pa;
		fw_emit_begin_hw(command->tag);
		fw_emit_op(GHCI_OP_QUERY, 0u, &addr32, 1u);
		bound_rop_ctrl &= ~1u;
		fw_emit_set(GHCI_S_ROP_CTRL, bound_rop_ctrl);
		(void)fw_emit_end();
	}
	if (query_mv_used != 0u) {
		uint32_t k, old_mode;
		uint64_t val = 0ull;
		uint64_t one = 1ull;
		int err;

		/* The counter is now in the first slot; see ghci_emit_draw_op_mv(). */
		(void)fw_wait_units();
		old_mode = fw_dma_mode(dflags);
		err = fw_copy_in64(pa, &val, sizeof(val));
		(void)fw_dma_mode(old_mode);
		if (err != 0) {
			command->status = FW_VK_ERROR_DEVICE_LOST;
			return;
		}
		query_mv_accum[0] += val;
		for (k = 0u; k < query_mv_count; k++) {
			uint64_t sva = pool_va + (uint64_t)(q_idx + k) * (avail ? 16ull : 8ull);
			err = ghci_sw_copy_va(sva, &query_mv_accum[k], 8u, 1);
			if (err != 0) {
				command->status = err;
				return;
			}
			if (avail != 0u) {
				err = ghci_sw_copy_va(sva + 8ull, &one, 8u, 1);
				if (err != 0) {
					command->status = err;
					return;
				}
			}
		}
		return;
	}
	if (avail != 0u) {
		(void)fw_wait_units();
		if (ghci_write_narrow_va(command->tag, slot_va + 8ull, pa_avail, dflags_avail,
					 1u, 0u, 1u, 0) != 0) {
			command->status = FW_VK_ERROR_DEVICE_LOST;
			return;
		}
	}
}

/*
 * CMD_WRITE_MEM (0x3C): 5 dwords
 */
void
fw_cmd_write_mem_packet(
	struct fw_command *command)
{
	uint64_t dst_va = fw_reader_u64(command->reader);
	uint32_t val_lo = fw_reader_u32(command->reader);
	uint32_t val_hi = fw_reader_u32(command->reader);
	uint32_t hdr_flags = ghci_hdr_flags();
	uint32_t stage = hdr_flags & GHCI_WRITE_MEM_STAGE_MASK;
	uint32_t is64 = (hdr_flags & GHCI_WRITE_MEM_FLAG_64) ? 1u : 0u;
	uint32_t flush = (hdr_flags & GHCI_WRITE_MEM_FLAG_FLUSH_CACHES) ? 1u : 0u;
	uint32_t bytes = is64 ? 8u : 4u;
	uint64_t pa = dst_va;
	uint32_t dflags = 0u;

	if (!ghci_check_pkt(command, 5u, 0x0Fu))
		return;
	ghci_sync_session_state(command->tag);
	if (!ghci_require_mmu(command))
		return;
	if (bound_session_dropped != 0u)
		return;
	if (stage > GHCI_WRITE_MEM_STAGE_BOTTOM ||
	    (stage == GHCI_WRITE_MEM_STAGE_TOP && flush != 0u) ||
	    ghci_va_oob(dst_va) || (dst_va & (bytes - 1u)) != 0ull) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (stage == GHCI_WRITE_MEM_STAGE_BOTTOM)
		(void)fw_wait_units();
	if (flush != 0u) {
		fw_emit_begin_hw(command->tag);
		fw_emit_ghci_fence_l2();
		fw_emit_op(GHCI_OP_INVALIDATE, 0x03u, NULL, 0u);
		(void)fw_emit_end();
		(void)fw_wait_units();
	}
	if (fw_mmu_walker_present()) {
		int tr = fw_mmu_translate_ex(bound_session_id, dst_va, 1, &pa, &dflags);
		if (tr != 0) {
			ghci_fault_va_set(dst_va);
			command->aux = 1;
			command->status = (tr == -2) ? -101 : -100;
			return;
		}
	} else if (fw_prot_present()) {
		if (fw_prot_check_write(bound_session_id, dst_va, bytes) != 0) {
			ghci_fault_va_set(dst_va);
			command->aux = 1;
			command->status = -102;
			return;
		}
	}
	if (!ghci_pa_valid(pa, bytes)) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	if (ghci_write_narrow_va(command->tag, dst_va, pa, dflags, val_lo, val_hi, is64, 1) != 0)
		command->status = FW_VK_ERROR_DEVICE_LOST;
}
