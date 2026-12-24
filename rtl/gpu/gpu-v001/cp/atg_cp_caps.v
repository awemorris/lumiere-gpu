/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_caps: CP internal capabilities register block.
 * Authoritative capability block: device identification, feature flags,
 * format capabilities, memory/cache limits, and protection capabilities.
 * Read-only from inside CP (sub-bus for firmware, seq for CMD_QUERY_CAPS).
 *
 * Block layout (version 1, 192 dwords = 768 bytes):
 *  dw 0: BLOCK_ID (0x50414347 "GCAP")
 *  dw 1: BLOCK_INFO ([15:0] version 1, [31:16] BLOCK_DWORDS 192)
 *  dw 2: DEVICE_CAPS ([0] UMA = (LOCAL_BYTES == 0))
 *  dw 3: EXT_CAP_FEATURE
 *  dw 4: EXT_CAP_FMT0 ([19] TEX_ARRAY, [20] TEX_3D, [21] TEX_CUBE, [22] TEX_TRILINEAR)
 *  dw 5: RESIDENT_WARPS ({8'd0, NREGS, RESIDENT_WARPS})
 *  dw 6: NATIVE_ISA_ID (0x47534931 "GSI1")
 *  dw 7: GCLK_HZ
 *  dw 8: VENDOR_ID
 *  dw 9: DEVICE_ID
 *  dw 10: SUBSYSTEM ({SUBSYSTEM_DEVICE, SUBSYSTEM_VENDOR})
 *  dw 11: DEVICE_VERSION
 *  dw 12: MEM_CACHE_CFG
 *  dw 13: PROT_CAPS ({GRANTS, 8'd12, SLOTS})
 *  dw 14: PERF_SRC (PERF_SRC0..3)
 *  dw 15: FMT_LIMITS ([3:0] colour attachments = MRT_COUNT)
 *  dw 16: FMT_FIRST (32)
 *  dw 17: FMT_COUNT (160)
 *  dw 18: Reserved (0)
 *  dw 19: SHADER_STAGES
 *  dw 20: STAGE_LIMITS (0)
 *  dw 21: DISP_PCLK_MIN_KHZ (0)
 *  dw 22: DISP_PCLK_MAX_KHZ (0)
 *  dw 23: DISP_PCLK_INFO
 *  dw 24: DISP_LIMITS_H
 *  dw 25: DISP_LIMITS_V
 *  dw 26: DESC_LIMITS
 *  dw 27: TEX_LIMITS
 *  dw 28: DISP_MIN_H_BLANK
 *  dw 29: DISP_MIN_V_BLANK
 *  dw 30: TIMESTAMP_HZ
 *  dw 31: TEX_LIMITS_3D
 *  dw 32..191: FMT[v] (GhciFormat v = 0..159 capabilities:
 *               [8:0] OPTIMAL, [17:9] LINEAR,
 *               [21:18] BUFFER, [22] SCANOUT, [31:23] 0)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp_caps #(
	parameter GCLK_HZ = 32'd0,
	parameter VENDOR_ID = 32'h414D4154,	/* "AMAT" */
	parameter DEVICE_ID = 32'h41544731,	/* "ATG1" */
	parameter DEVICE_VERSION = 32'h00000002,
	parameter NATIVE_ISA_ID = 32'h47534931,	/* "GSI1" */
	parameter [15:0] RESIDENT_WARPS = 16'd0,
	parameter [7:0] NREGS = 8'd0,
	parameter [31:0] LOCAL_BASE = 32'd0,
	parameter [31:0] LOCAL_BYTES = 32'd0,
	parameter [31:0] WINDOW_BYTES = 32'd0,
	parameter [31:0] HOST_LIMIT = 32'd0,
	parameter [15:0] SUBSYSTEM_VENDOR = 16'h0000,
	parameter [15:0] SUBSYSTEM_DEVICE = 16'h0000,
	parameter [31:0] MEM_CACHE_CFG = 32'd0,
	parameter [3:0] MRT_COUNT = 4'd1,
	parameter VA_BITS = 32,
	parameter PA_BITS = 40,
	parameter NSU = 0,
`ifdef CFG_SU_NPHYS
	parameter SU_NPHYS = `CFG_SU_NPHYS,
`else
	parameter SU_NPHYS = 8,
`endif
	parameter SU_PACKED = 0,
	parameter SU_SUBGROUP = 0,
	parameter SU_LDS_KB = 0,
	parameter HAS_BLT = 0,
	parameter BLT_SCALE = 1,
	parameter BLT_BLEND = 1,
	parameter BLT_TILE = 1,
	parameter HAS_DISP = 0,
	parameter NUM_DC = 1,
	parameter DC_HAS_CURSOR = 0,
	parameter DC_HAS_I2C = 0,
	parameter DC_TEST_MODE = 0,
	parameter DC_FIXED_VGA = 0,	/* one fixed 640x480@60 mode (atg_cp_disp) */
	parameter DC_ARBITRARY_PCLK = 0,
	parameter DC_TMDS_SCRAMBLE = 0,
	parameter DC_HAS_SENSE = 0,
	parameter [31:0] DC_PCLK_MIN_KHZ = 32'd25000,
	parameter [31:0] DC_PCLK_MAX_KHZ = 32'd600000,
	parameter [15:0] DC_MAX_HACTIVE = 16'd3840,
	parameter [15:0] DC_MAX_HTOTAL = 16'd4400,
	parameter [15:0] DC_MAX_VACTIVE = 16'd2160,
	parameter [15:0] DC_MAX_VTOTAL = 16'd2250,
	parameter [31:0] TIMESTAMP_HZ = 32'd0,
	parameter HAS_TU = 0,
	parameter TU_BILINEAR = 0,
	parameter HAS_FFILT = 0,
	parameter HAS_ROP = 0,
	parameter HAS_ROP_PACK = 0,
	parameter HAS_D16 = 0,
	parameter HAS_D24S8 = 0,
	parameter HAS_D32F = 0,
	parameter HAS_STENCIL = 0,
	parameter HAS_FBLEND = 0,
	parameter HAS_VF = 0,
	parameter HAS_TEX_ARRAY = 1,
	parameter HAS_TEX_3D_CUBE = 1,
	parameter HAS_SEAMLESS_CUBE = 1,
	parameter HAS_TEX_TRILINEAR = 1,
	parameter HAS_FMT_SRGB = 1,
	parameter HAS_FMT_RGB565 = 1,
	parameter HAS_MESH = 0,
	parameter HAS_ETC = 0,
	parameter HAS_BC = 0,
	parameter MS4 = 0,
	parameter HAS_PROT = 0,
	parameter [7:0] PROT_SLOTS = 8'd31,
	parameter [15:0] PROT_GRANTS = 16'd8,
	parameter HAS_INDIRECT_DRAW = 0,
	parameter HAS_SECONDARY_RING = 0,
	parameter HAS_HW_WALKER = 0,
	parameter [15:0] MAX_SESSIONS = 16'd0,
	parameter HAS_CPU = 0,
	parameter HAS_DBG = 0,
	parameter HAS_SA = 0,
	parameter HAS_BOOT_DISP = 0,
	parameter [10:0] XCAP_MASK = 11'd0,
	parameter [31:0] PERF_SRC = 32'hFFFF0801,
	parameter RX_ENABLE_CPOLY = 1,
	parameter RX_ENABLE_EARLY_Z = 0,
	parameter RX_COARSE_SCAN = 0,
	parameter ROP_FAST_CLEAR = 0,
	parameter ROP_ENABLE_LOGICOP = 0,
	parameter ROP_DUAL_SOURCE = 0
) (
	/* Clock & reset (for future synchronous ports/arbitration) */
	input wire clk,
	input wire rst_n,

	/* Read port for block words (index 0..191) */
	input wire [8:0] r_idx,
	output wire [31:0] r_data,

	/* Constant / direct outputs */
	output wire [31:0] boot_caps,
	output wire [31:0] device_caps,
	output wire [31:0] ext_cap_feature,
	output wire [31:0] ext_cap_fmt0,
	output wire [31:0] resident_warps,
	output wire [31:0] native_isa_id,
	output wire [31:0] gclk_hz,
	output wire [31:0] vendor_id,
	output wire [31:0] device_id,
	output wire [31:0] subsystem,
	output wire [31:0] device_version,
	output wire [31:0] mem_cache_cfg,
	output wire [31:0] prot_caps,
	output wire [31:0] fmt_limits,
	output wire [31:0] extcap_present,

	/* Format capability lookup port (for atg_cp_fmt) */
	input wire [7:0] fmt_idx,
	output wire [31:0] fmt_val
);
	`include "atg_fmt_info.vh"

	/* Address width offset encodings */
	localparam [31:0] RAW_VA_ENC = (VA_BITS >= 30) ? (VA_BITS - 30) : 0;
	localparam [3:0] CALC_VA_ENC = RAW_VA_ENC[3:0];
	localparam [31:0] RAW_PA_ENC = (PA_BITS >= 40) ? (PA_BITS - 40) : 0;
	localparam [3:0] CALC_PA_ENC = RAW_PA_ENC[3:0];

	/* Effective PROT and MAX_SESSIONS (W01/W25: PROT only when MMU==0) */
	localparam HAS_PROT_EFF = (HAS_PROT != 0) && (HAS_HW_WALKER == 0);
	localparam [15:0] PROT_MAX_SESSIONS_RAW = ({8'd0, PROT_SLOTS} - 16'd1);
	localparam [15:0] PROT_MAX_SESSIONS =
		(PROT_MAX_SESSIONS_RAW > 16'd30) ? 16'd30 : PROT_MAX_SESSIONS_RAW;
	localparam [15:0] AUTO_MAX_SESSIONS =
		(HAS_HW_WALKER != 0) ? 16'd15 :
		HAS_PROT_EFF         ? PROT_MAX_SESSIONS :
		                       16'd0;
	localparam [15:0] EFF_MAX_SESSIONS_RAW =
		((HAS_HW_WALKER == 0) && !HAS_PROT_EFF) ? 16'd0 :
		((MAX_SESSIONS != 16'd0) ? MAX_SESSIONS : AUTO_MAX_SESSIONS);
	localparam [15:0] EFF_MAX_SESSIONS =
		(HAS_PROT_EFF && (EFF_MAX_SESSIONS_RAW > 16'd30)) ? 16'd30 :
		EFF_MAX_SESSIONS_RAW;

	/* BOOT_CAPS */
	wire [31:0] calc_boot_caps = {
		16'd0,
		CALC_PA_ENC,
		CALC_VA_ENC,
		2'd0,
		((HAS_BOOT_DISP != 0) && (HAS_DISP != 0)) ? 1'b1 : 1'b0,
		(HAS_CPU != 0) ? 1'b1 : 1'b0,
		((LOCAL_BYTES != 32'd0) || (HOST_LIMIT != 32'd0)) ? 1'b1 : 1'b0,
		HAS_PROT_EFF ? 1'b1 : 1'b0,
		(HAS_HW_WALKER != 0) ? 1'b1 : 1'b0,
		1'b1
	};

	/* DEVICE_CAPS (device architecture capabilities) */
	localparam [31:0] calc_device_caps = {
		(MS4 != 0) ? 1'b1 : 1'b0,                  /* [31] MSAA */
		(HAS_DISP != 0) ? 1'b1 : 1'b0,             /* [30] DISP */
		(HAS_BLT != 0) ? 1'b1 : 1'b0,              /* [29] BLT */
		(HAS_MESH != 0) ? 1'b1 : 1'b0,             /* [28] MESH */
		1'b0,                                      /* [27] Reserved (0 in GHCI 1.0) */
		((HAS_ROP_PACK != 0) && (HAS_ROP != 0)) ? 1'b1 : 1'b0, /* [26] ROP_PACK */
		(HAS_FFILT != 0) ? 1'b1 : 1'b0,             /* [25] FFILT */
		HAS_PROT_EFF ? 1'b1 : 1'b0,                /* [24] PROT */
		NSU[7:0],                                  /* [23:16] NUM_SU */
		SU_NPHYS[7:0],                             /* [15:8] PHYS_LANES */
		(NSU != 0) ? 1'b1 : 1'b0,                  /* [7] GSI1 (1 when NSU != 0) */
		((NSU != 0) ? (SU_PACKED != 0) : 1'b0) ? 1'b1 : 1'b0, /* [6] FP16 */
		((HAS_ROP != 0) && (ROP_DUAL_SOURCE != 0)) ? 1'b1 : 1'b0, /* [5] DUAL_SRC */
		(HAS_SECONDARY_RING != 0) ? 1'b1 : 1'b0,   /* [4] SECONDARY_RING */
		((HAS_INDIRECT_DRAW != 0) && (HAS_CPU != 0)) ? 1'b1 : 1'b0,    /* [3] INDIRECT_DRAW */
		(HAS_HW_WALKER != 0) ? 1'b1 : 1'b0,        /* [2] HW_WALKER */
		1'b0,                                      /* [1] IOMMU */
		(LOCAL_BYTES == 32'd0) ? 1'b1 : 1'b0       /* [0] UMA */
	};

	/* EXT_CAP_FEATURE (extended feature register) */
	localparam [31:0] calc_ext_cap_feature = {
		((HAS_BLT != 0) && (BLT_SCALE != 0)) ? 1'b1 : 1'b0, /* [31] BLT_SCALE */
		(RX_ENABLE_CPOLY != 0) ? 1'b1 : 1'b0,      /* [30] CLIP_POLY */
		((NSU != 0) && (SU_SUBGROUP != 0)) ? 1'b1 : 1'b0, /* [29] SUBGROUP */
		((NSU != 0) ? (SU_PACKED != 0) : 1'b0) ? 1'b1 : 1'b0, /* [28] FP16 */
		(NSU != 0) ? SU_LDS_KB[7:0] : 8'd0,        /* [27:20] LDS_KB */
		MRT_COUNT[3:0],                            /* [19:16] MAX_MRT */
		(MRT_COUNT >= 4'd2) ? 1'b1 : 1'b0,         /* [15] MRT_BLEND */
		1'b0,                                      /* [14] COLOR_LUT */
		1'b0,                                      /* [13] Reserved (0 in GHCI 1.0) */
		(RX_ENABLE_EARLY_Z != 0) ? 1'b1 : 1'b0,    /* [12] EARLY_Z */
		(ROP_ENABLE_LOGICOP != 0) ? 1'b1 : 1'b0,   /* [11] LOGICOP */
		1'b0,                                      /* [10] FAST_CLEAR (disabled: no HW fast-clear tagger) */
		(RX_COARSE_SCAN != 0) ? 1'b1 : 1'b0,       /* [9] COARSE_SCAN */
		((HAS_ROP != 0) && (ROP_DUAL_SOURCE != 0)) ? 1'b1 : 1'b0, /* [8] DUAL_SRC */
		CALC_PA_ENC,                               /* [7:4] PA_BITS_ENC */
		CALC_VA_ENC                                /* [3:0] VA_BITS_ENC */
	};

	/* EXT_CAP_FMT0 (format feature summary register) */
	localparam [31:0] calc_ext_cap_fmt0 = {
		9'd0,                                      /* [31:23] reserved */
		((HAS_TU != 0) && (HAS_TEX_TRILINEAR != 0)) ? 1'b1 : 1'b0, /* [22] TEX_TRILINEAR */
		((HAS_TU != 0) && (HAS_TEX_3D_CUBE != 0) && (HAS_SEAMLESS_CUBE != 0)) ? 1'b1 : 1'b0,  /* [21] TEX_CUBE */
		((HAS_TU != 0) && (HAS_TEX_3D_CUBE != 0)) ? 1'b1 : 1'b0,  /* [20] TEX_3D */
		((HAS_TU != 0) && (HAS_TEX_ARRAY != 0)) ? 1'b1 : 1'b0,    /* [19] TEX_ARRAY */
		((HAS_BLT != 0) && (BLT_TILE != 0)) ? 1'b1 : 1'b0,        /* [18] BLT_TILE */
		((HAS_BLT != 0) && (BLT_BLEND != 0)) ? 1'b1 : 1'b0,       /* [17] BLT_BLEND */
		((HAS_TU != 0) && (TU_BILINEAR != 0)) ? 1'b1 : 1'b0,      /* [16] TU_BILINEAR */
		MRT_COUNT[3:0],                            /* [15:12] MAX_MRT */
		(HAS_FFILT != 0) ? 1'b1 : 1'b0,            /* [11] FFILT_FP32 */
		(HAS_FFILT != 0) ? 1'b1 : 1'b0,            /* [10] FFILT_FP16 */
		((HAS_TU != 0 || HAS_ROP != 0 || HAS_DISP != 0 || HAS_BLT != 0) && (HAS_FMT_SRGB != 0)) ? 1'b1 : 1'b0, /* [9] SRGB */
		1'b0,                                      /* [8] ASTC */
		(HAS_ETC != 0) ? 1'b1 : 1'b0,              /* [7] ETC2 */
		(HAS_BC != 0) ? 7'h7F : 7'd0               /* [6:0] BC */
	};

	/* Memory cache config (VF buffer is fixed at 4 lines) */
`define ATG_CAPS_DEF_VF_CACHE_LINES 4'd4

`ifdef CFG_TU_L1_CACHE_KB
`define ATG_CAPS_DEF_TU_L1_CACHE_KB 4'd`CFG_TU_L1_CACHE_KB
`else
`define ATG_CAPS_DEF_TU_L1_CACHE_KB 4'd0
`endif

`ifdef CFG_MC_L2_WAYS
`define ATG_CAPS_DEF_MC_L2_WAYS 8'd`CFG_MC_L2_WAYS
`else
`define ATG_CAPS_DEF_MC_L2_WAYS 8'd0
`endif

`ifdef CFG_MC_L2_CACHE_KB
`define ATG_CAPS_DEF_MC_L2_CACHE_KB 16'd`CFG_MC_L2_CACHE_KB
`else
`define ATG_CAPS_DEF_MC_L2_CACHE_KB 16'd0
`endif

	localparam [31:0] eff_mem_cache_cfg = (MEM_CACHE_CFG != 32'd0) ? MEM_CACHE_CFG : {
		`ATG_CAPS_DEF_VF_CACHE_LINES, `ATG_CAPS_DEF_TU_L1_CACHE_KB,
		`ATG_CAPS_DEF_MC_L2_WAYS, `ATG_CAPS_DEF_MC_L2_CACHE_KB
	};
	localparam [31:0] calc_mem_cache_cfg = eff_mem_cache_cfg;

	/* Session protection caps */
	localparam [31:0] calc_prot_caps = HAS_PROT_EFF ? {PROT_GRANTS[15:0], 8'd12, PROT_SLOTS[7:0]} : 32'd0;

	/* Capability presence mask (dw 18: bit n = capability ID n present) */
	wire [10:0] eff_xcap = (XCAP_MASK != 11'd0) ? XCAP_MASK : (
		11'h004 | 11'h008 |
		(HAS_CPU != 0 ? 11'h020 : 11'h000) |
		(HAS_DBG != 0 ? 11'h002 : 11'h000) |
		((LOCAL_BYTES != 32'd0 || HOST_LIMIT != 32'd0) ? 11'h080 : 11'h000) |
		11'h200 |
		(HAS_PROT_EFF ? 11'h100 : 11'h000) |
		(HAS_SA != 0 ? 11'h040 : 11'h000)
	);
	wire [31:0] calc_extcap_present = {20'd0, eff_xcap, 1'b0};

	/* Format capability word function (OPTIMAL, LINEAR, BUFFER, SCANOUT features) */
	function [31:0] calc_fmt_word;
		input [7:0] fv;
		reg [22:0] f_feat;	/* GHCI 1.0 Word 32 + id */
		reg [67:0] f_info;
		reg f_is_fp;
		reg f_is_p2;
		reg f_is_fblend;
		reg f_base_filter_linear;
		reg f_base_color_att;
		reg f_base_blend;
		reg f_base_depth_stencil;
		reg f_eff_sample;
		reg f_eff_filter_linear;
		reg f_eff_blit_src;
		reg f_eff_lin_blit_src;
		reg f_eff_color_att;
		reg f_eff_blend;
		reg f_eff_depth_stencil;
		reg f_eff_blit_dst;
		reg f_eff_lin_blit_dst;
		reg f_eff_storage_image;
		reg f_eff_storage_atomic;
		reg f_eff_buf_storage_texel;
		reg f_eff_buf_storage_atomic;
		reg f_eff_vertex_buffer;
		reg f_eff_scanout;
		reg [8:0] f_opt_flags;
		reg [8:0] f_lin_flags;
		reg [3:0] f_buf_flags;
		begin
			if (fv >= 8'd160) begin
				calc_fmt_word = 32'd0;
			end else begin
				f_feat = atg_fmt_feat_caps(fv, HAS_ETC != 0, HAS_BC != 0, HAS_BLT != 0);
				f_info = atg_fmt_info(fv);
				if ((HAS_FMT_SRGB == 0) && (f_info[11:9] == ATG_FMT_SRGB)) begin
					calc_fmt_word = 32'd0;
				end else if ((HAS_FMT_RGB565 == 0) &&
				             (fv == 8'h01 || fv == 8'h02 || fv == 8'h03)) begin
					calc_fmt_word = 32'd0;
				end else begin
					f_is_fp = (f_info[11:9] == ATG_FMT_SFLOAT && !f_info[12]);
					f_is_p2 = (f_info[11:9] == ATG_FMT_UINT || f_info[11:9] == ATG_FMT_SINT ||
					           fv == 8'h54 || fv == 8'h5C || fv == 8'h6C);
					f_is_fblend = (fv == 8'h24 || fv == 8'h2C || fv == 8'h04 ||
					               fv == 8'h34 || fv == 8'h3C || fv == 8'h44);

					f_base_filter_linear = f_feat[1] && (TU_BILINEAR != 0) && (!f_is_fp || (HAS_FFILT != 0));
					f_base_color_att = f_feat[2] && (!f_is_p2 || (HAS_ROP_PACK != 0)) && (!f_is_fblend || (HAS_FBLEND != 0));
					f_base_blend = f_feat[3] && (!f_is_p2 || (HAS_ROP_PACK != 0)) && (!f_is_fblend || (HAS_FBLEND != 0));
					f_base_depth_stencil =
						(fv == 8'h70) ? (f_feat[4] && (HAS_D16 != 0)) :
						(fv == 8'h71) ? (f_feat[4] && (HAS_D24S8 != 0)) :
						(fv == 8'h74) ? (f_feat[4] && (HAS_D24S8 != 0) && (HAS_STENCIL != 0)) :
						(fv == 8'h72) ? (f_feat[4] && (HAS_D32F != 0)) :
						f_feat[4];

					f_eff_sample = f_feat[0] && (HAS_TU != 0) && (NSU != 0) && ((HAS_FFILT != 0) || (fv == 8'h28) || (fv == 8'h20) || (fv == 8'h10) || (fv == 8'h18));
					f_eff_filter_linear = f_base_filter_linear && (HAS_TU != 0) && (NSU != 0) && ((HAS_FFILT != 0) || (fv == 8'h28) || (fv == 8'h20) || (fv == 8'h10) || (fv == 8'h18));
					f_eff_blit_src = f_feat[6];
					f_eff_lin_blit_src = f_feat[15];

					f_eff_color_att = f_base_color_att && (HAS_ROP != 0) && (MRT_COUNT != 0);
					f_eff_blend = f_base_blend && (HAS_ROP != 0) && (MRT_COUNT != 0);
					f_eff_depth_stencil = f_base_depth_stencil && (HAS_ROP != 0) && (MRT_COUNT != 0);
					f_eff_blit_dst = f_feat[7];
					f_eff_lin_blit_dst = f_feat[16];

					f_eff_storage_image = f_feat[17] && (NSU != 0);
					f_eff_storage_atomic = f_feat[14] && (NSU != 0);
					f_eff_buf_storage_texel = f_feat[19] && (NSU != 0);
					f_eff_buf_storage_atomic = f_feat[20] && (NSU != 0);
					f_eff_vertex_buffer = f_feat[21] && (HAS_VF != 0);
					f_eff_scanout = f_feat[22] && (HAS_DISP != 0);

					f_opt_flags = {
						1'b0,
						f_eff_blit_dst,
						f_eff_blit_src,
						1'b0,
						f_eff_depth_stencil,
						f_eff_blend,
						f_eff_color_att,
						f_eff_filter_linear,
						f_eff_sample
					};

					f_lin_flags = {
						f_eff_storage_image,
						f_eff_lin_blit_dst,
						f_eff_lin_blit_src,
						f_eff_storage_atomic,
						f_eff_depth_stencil,
						f_eff_blend,
						f_eff_color_att,
						f_eff_filter_linear,
						f_eff_sample
					};

					f_buf_flags = {
						f_eff_vertex_buffer,
						f_eff_buf_storage_atomic,
						f_eff_buf_storage_texel,
						1'b0
					};

					calc_fmt_word = {
						9'd0,
						f_eff_scanout,
						f_buf_flags,
						f_lin_flags,
						f_opt_flags
					};
				end
			end
		end
	endfunction

	/* Constant outputs */
	assign boot_caps = calc_boot_caps;
	assign device_caps = calc_device_caps;
	assign ext_cap_feature = calc_ext_cap_feature;
	assign ext_cap_fmt0 = calc_ext_cap_fmt0;
	assign resident_warps = {8'd0, NREGS[7:0], RESIDENT_WARPS[15:0]};
	assign native_isa_id = NATIVE_ISA_ID;
	assign gclk_hz = GCLK_HZ;
	assign vendor_id = {16'd0, VENDOR_ID[15:0]};
	assign device_id = {16'd0, DEVICE_ID[15:0]};
	assign subsystem = {SUBSYSTEM_DEVICE[15:0], SUBSYSTEM_VENDOR[15:0]};
	assign device_version = DEVICE_VERSION;
	assign mem_cache_cfg = calc_mem_cache_cfg;
	assign prot_caps = calc_prot_caps;
	assign fmt_limits = {28'd0, MRT_COUNT[3:0]};
	assign extcap_present = calc_extcap_present;

	/* Format query port */
	assign fmt_val = calc_fmt_word(fmt_idx);

	/* Extended Words 19..31 */
	localparam [31:0] calc_shader_stages = {
		27'd0,
		1'b0,                                      /* [4] STREAM_OUT */
		1'b0,                                      /* [3] TESSELLATION */
		1'b0,                                      /* [2] GEOMETRY_SHADER */
		(HAS_MESH != 0) ? 1'b1 : 1'b0,             /* [1] MESH_SHADER */
		1'b0                                       /* [0] TASK_SHADER (reserved 0) */
	};
	localparam [2:0] EFF_NUM_DC = (NUM_DC >= 1 && NUM_DC <= 7) ? NUM_DC[2:0] : 3'd1;
	localparam EFF_ARB_PCLK = (DC_FIXED_VGA == 0) && (DC_ARBITRARY_PCLK != 0);
	localparam EFF_SCRAMBLE = (DC_FIXED_VGA == 0) && (DC_TMDS_SCRAMBLE != 0);
	localparam EFF_SENSE    = (DC_FIXED_VGA == 0) && (DC_HAS_SENSE != 0);

	localparam [31:0] calc_disp_pclk_info = (HAS_DISP != 0) ? {
		(DC_TEST_MODE != 0 || DC_FIXED_VGA != 0) ? 8'd1 : 8'd2,	/* [31:24] FIXED_MODE_COUNT */
		EFF_NUM_DC,                                /* [23:21] DISPLAY_COUNT */
		(DC_HAS_I2C != 0) ? 1'b1 : 1'b0,           /* [20] HAS_I2C */
		EFF_SENSE ? 1'b1 : 1'b0,                   /* [19] HAS_SENSE */
		(DC_HAS_CURSOR != 0) ? 1'b1 : 1'b0,        /* [18] HAS_CURSOR */
		EFF_SCRAMBLE ? 1'b1 : 1'b0,                /* [17] TMDS_SCRAMBLE */
		EFF_ARB_PCLK ? 1'b1 : 1'b0,                /* [16] ARBITRARY_PCLK */
		16'd1000                                   /* [15:0] TOL_PPM */
	} : 32'd0;
	/* DC_FIXED_VGA: the one mode's own totals and actives (800x525, 640x480). */
	localparam [31:0] calc_disp_limits_h = (HAS_DISP == 0) ? 32'd0 :
		(DC_FIXED_VGA != 0) ? {16'd800, 16'd640} :
		(EFF_ARB_PCLK ? {DC_MAX_HTOTAL, DC_MAX_HACTIVE} : {16'd2200, 16'd1920});
	localparam [31:0] calc_disp_limits_v = (HAS_DISP == 0) ? 32'd0 :
		(DC_FIXED_VGA != 0) ? {16'd525, 16'd480} :
		(EFF_ARB_PCLK ? {DC_MAX_VTOTAL, DC_MAX_VACTIVE} : {16'd1125, 16'd1080});
	localparam [31:0] calc_disp_min_h_blank = (HAS_DISP != 0) ? {8'd0, 8'd1, 8'd1, 8'd1} : 32'd0;
	localparam [31:0] calc_disp_min_v_blank = (HAS_DISP != 0) ? {8'd0, 8'd1, 8'd1, 8'd1} : 32'd0;
	localparam [31:0] calc_desc_limits = {
		11'd0,                                     /* [31:21] reserved */
		1'b0,                                      /* [20] CAP_NON_UNIFORM_TEX_IDX */
		4'd13,                                     /* [19:16] INDEX_BITS */
		8'd32,                                     /* [15:8] DESC_CACHE_ENTRIES */
		8'd8                                       /* [7:0] MAX_DESCRIPTOR_SETS */
	};
	localparam [31:0] calc_tex_limits = {
		((HAS_TU != 0) && (NSU != 0)) ? 16'd16384 : 16'd0,                          /* [31:16] MAX_TEX_EXTENT */
		((HAS_TU != 0) && (NSU != 0) && (HAS_TEX_ARRAY != 0)) ? 12'd2047 : 12'd0,   /* [15:4] MAX_ARRAY_LAYERS_M1 */
		((HAS_TU != 0) && (NSU != 0)) ? 4'd13 : 4'd1                                /* [3:0] MAX_MIP_LEVELS */
	};
	localparam [31:0] calc_timestamp_hz = (TIMESTAMP_HZ != 32'd0) ? TIMESTAMP_HZ : GCLK_HZ;
	localparam [31:0] calc_tex_limits_3d = {
		16'd0,
		((HAS_TU != 0) && (NSU != 0) && (HAS_TEX_3D_CUBE != 0)) ? 16'd2048 : 16'd0  /* [15:0] MAX_TEX_DEPTH_3D */
	};

	/* Unified parameter-constant ROM for all dwords (0..31, 32..191, zero elsewhere). */
	(* rom_style = "distributed" *) reg [31:0] caps_rom [0:511];
	integer ci;
	initial begin
		for (ci = 0; ci < 512; ci = ci + 1)
			caps_rom[ci] = 32'd0;
		caps_rom[0]  = 32'h50414347;	/* BLOCK_ID ("GCAP") */
		caps_rom[1]  = {16'd192, 16'd1};	/* BLOCK_INFO: 192 dwords, version 1 */
		caps_rom[2]  = calc_device_caps;
		caps_rom[3]  = calc_ext_cap_feature;
		caps_rom[4]  = calc_ext_cap_fmt0;
		caps_rom[5]  = {8'd0, NREGS[7:0], RESIDENT_WARPS[15:0]};
		caps_rom[6]  = NATIVE_ISA_ID;
		caps_rom[7]  = GCLK_HZ;
		caps_rom[8]  = {16'd0, VENDOR_ID[15:0]};
		caps_rom[9]  = {16'd0, DEVICE_ID[15:0]};
		caps_rom[10] = {SUBSYSTEM_DEVICE[15:0], SUBSYSTEM_VENDOR[15:0]};
		caps_rom[11] = DEVICE_VERSION;
		caps_rom[12] = calc_mem_cache_cfg;
		caps_rom[13] = calc_prot_caps;
		caps_rom[14] = {16'd0, EFF_MAX_SESSIONS};
		caps_rom[15] = {28'd0, MRT_COUNT[3:0]};
		caps_rom[16] = 32'd32;	/* FMT_FIRST */
		caps_rom[17] = 32'd160;	/* FMT_COUNT */
		caps_rom[18] = 32'd0;	/* Reserved (0 in GHCI 1.0) */
		caps_rom[19] = calc_shader_stages;
		caps_rom[20] = 32'd0;	/* STAGE_LIMITS (GS/Tess unsupported) */
		caps_rom[21] = (HAS_DISP != 0 && EFF_ARB_PCLK) ? DC_PCLK_MIN_KHZ : 32'd0;	/* DISP_PCLK_MIN_KHZ */
		caps_rom[22] = (HAS_DISP != 0 && EFF_ARB_PCLK) ? DC_PCLK_MAX_KHZ : 32'd0;	/* DISP_PCLK_MAX_KHZ */
		caps_rom[23] = calc_disp_pclk_info;
		caps_rom[24] = calc_disp_limits_h;
		caps_rom[25] = calc_disp_limits_v;
		caps_rom[26] = calc_desc_limits;
		caps_rom[27] = calc_tex_limits;
		caps_rom[28] = calc_disp_min_h_blank;
		caps_rom[29] = calc_disp_min_v_blank;
		caps_rom[30] = calc_timestamp_hz;
		caps_rom[31] = calc_tex_limits_3d;
		for (ci = 0; ci < 32; ci = ci + 1) begin
			caps_rom[{4'd1, ci[4:0]}] = calc_fmt_word({3'd0, ci[4:0]});
			caps_rom[{4'd2, ci[4:0]}] = calc_fmt_word({3'd1, ci[4:0]});
			caps_rom[{4'd3, ci[4:0]}] = calc_fmt_word({3'd2, ci[4:0]});
			caps_rom[{4'd4, ci[4:0]}] = calc_fmt_word({3'd3, ci[4:0]});
			caps_rom[{4'd5, ci[4:0]}] = calc_fmt_word({3'd4, ci[4:0]});
		end
	end

	assign r_data = caps_rom[r_idx];

	wire unused_ok = &{1'b0, clk, rst_n};
endmodule

`default_nettype wire
