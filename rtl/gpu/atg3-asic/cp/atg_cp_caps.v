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
	parameter HAS_D32S8 = 0,
	parameter HAS_S8 = 0,
	parameter HAS_FBLEND = 0,
	parameter HAS_VF = 0,
	parameter HAS_RX = 0,
	parameter HAS_TEX_ARRAY = 1,
	parameter HAS_TEX_3D_CUBE = 1,
	parameter HAS_SEAMLESS_CUBE = 1,
	parameter HAS_TEX_TRILINEAR = 1,
	parameter HAS_TEX_MIPMAP = 1,
	parameter HAS_FMT_SRGB = 1,
	parameter HAS_FMT_RGB565 = 1,
	parameter HAS_MESH = 0,
	parameter HAS_ETC = 0,
	parameter HAS_BC = 0,
	parameter HAS_BC6H = 0,
	parameter HAS_BC7 = 0,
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
	parameter HAS_BOOT_DISP = 0,
	parameter [10:0] XCAP_MASK = 11'd0,
	parameter [31:0] PERF_SRC = 32'hFFFF0801,
	parameter RX_ENABLE_CPOLY = 1,
	parameter RX_ENABLE_POLYGON_MODE = 0,
	parameter RX_ENABLE_EARLY_Z = 0,
	parameter RX_COARSE_SCAN = 0,
	parameter ROP_FAST_CLEAR = 0,
	parameter ROP_ENABLE_LOGICOP = 0,
	parameter ROP_DUAL_SOURCE = 0,
	parameter GHCI_MINOR = 0,
	parameter VK13_PROFILE = 0,
	parameter MAX_VIEWPORTS = 1,
	parameter MAX_FB_LAYERS = 1,
	parameter ENABLE_EDS = 0,
	parameter ENABLE_DISPATCH_BASE = 0,
	parameter ENABLE_TEXEL_BUFFER = 0,
	parameter ENABLE_DS_RESOLVE = 0,
	parameter ENABLE_OPT_STORAGE_IMAGE = 0,
	parameter ENABLE_SYNC2 = 0,
	parameter ENABLE_DEPTH_BOUNDS = 0,
	parameter ENABLE_DYNAMIC_RENDERING = 0,
	parameter ENABLE_BDA = 0,
	parameter ENABLE_DRAW_INDIRECT_COUNT = 0,
	parameter ENABLE_SEPARATE_DS_LAYOUTS = 0,
	parameter ENABLE_NON_UNIFORM_TEX_IDX = 0,
	parameter ENABLE_ZERO_INIT_WG_MEM = 0,
	parameter ENABLE_STORAGE_8BIT = 0,
	parameter ENABLE_STORAGE_16BIT = 0,
	parameter ENABLE_SHADER_INT8 = 0,
	parameter ENABLE_INT64_ATOMIC = 0,
	parameter ENABLE_INT_DOT_PRODUCT = 0,
	parameter ENABLE_ASTC = 0,
	parameter ENABLE_ASTC_HDR = 0,
	parameter ENABLE_SAMPLER_MINMAX = 0,
	parameter ENABLE_MIRROR_CLAMP_TO_EDGE = 1,
	parameter ENABLE_SAMPLER_YCBCR = 0,
	parameter ENABLE_INLINE_UNIFORM_BLOCK = 0,
	parameter ENABLE_MULTIVIEW = 0,
	parameter ENABLE_PROTECTED_MEMORY = 0,
	parameter ENABLE_VULKAN_MEMORY_MODEL = 0,
	parameter ENABLE_DISP_PROTECTED = 0,
	parameter HAS_L2 = 0,
	parameter L2_WAYS = 16,
	parameter L2_SET_W = 8,
	parameter TU_L1_CACHE_KB = 8,
	parameter VF_CACHE_LINES = 8,
	parameter LINE_BYTES = 32
) (
	/* Clock & reset (for future synchronous ports/arbitration) */
	input wire clk,
	input wire rst_n,

	/* Read port for block words (index 0..1023) */
	input wire [9:0] r_idx,
	output wire [31:0] r_data,
	output wire [15:0] cap_dwords_out,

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
	`include "atg_fmt_v003.vh"

	/* GHCI 1.1 derived capabilities and block dimensions */
	localparam HAS_ASTC_EFF = (GHCI_MINOR != 0) && (ENABLE_ASTC != 0) && (HAS_TU != 0) && (HAS_FFILT != 0);
	localparam HAS_ASTC_HDR_EFF = HAS_ASTC_EFF && (ENABLE_ASTC_HDR != 0);
	localparam HAS_YCBCR_EFF = (GHCI_MINOR != 0) && (ENABLE_SAMPLER_YCBCR != 0) && (HAS_TU != 0);
	localparam HAS_BC_EFF = (HAS_BC != 0) && (HAS_FFILT != 0);
	localparam HAS_BC6H_EFF = HAS_BC_EFF && (HAS_BC6H != 0);
	localparam HAS_BC7_EFF = HAS_BC_EFF && (HAS_BC7 != 0);
	localparam [31:0] FMT_COUNT = (GHCI_MINOR == 0) ? 32'd160 :
		(HAS_YCBCR_EFF ? 32'd214 : (HAS_ASTC_HDR_EFF ? 32'd206 : (HAS_ASTC_EFF ? 32'd188 : 32'd160)));
	localparam [31:0] FMT2_FIRST_REG = (GHCI_MINOR != 0) ? (32'd32 + ((FMT_COUNT + 32'd1) & ~32'd1)) : 32'd0;
	localparam [31:0] CAP_DWORDS = (GHCI_MINOR != 0) ? (FMT2_FIRST_REG + 32'd2 * FMT_COUNT) : (32'd32 + FMT_COUNT);
	localparam [31:0] MAX_VP_M1_RAW = ((GHCI_MINOR != 0) && (MAX_VIEWPORTS > 0)) ? (MAX_VIEWPORTS - 1) : 0;
	localparam [3:0]  MAX_VP_M1 = (MAX_VP_M1_RAW > 32'd15) ? 4'd15 : MAX_VP_M1_RAW[3:0];
	localparam [31:0] MAX_FB_M1_RAW = ((GHCI_MINOR != 0) && (MAX_FB_LAYERS > 0)) ? (MAX_FB_LAYERS - 1) : 0;
	localparam [11:0] MAX_FB_M1 = (MAX_FB_M1_RAW > 32'd4095) ? 12'd4095 : MAX_FB_M1_RAW[11:0];
	localparam CAP_PMEM_EFF = (ENABLE_PROTECTED_MEMORY != 0) && (HAS_HW_WALKER != 0) && (LOCAL_BYTES != 32'd0);
	assign cap_dwords_out = CAP_DWORDS[15:0];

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
		((HAS_TU != 0) && (HAS_TEX_MIPMAP != 0) && (HAS_TEX_TRILINEAR != 0)) ? 1'b1 : 1'b0, /* [22] TEX_TRILINEAR */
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
		HAS_ASTC_EFF ? 1'b1 : 1'b0,                /* [8] ASTC */
		(HAS_ETC != 0) ? 1'b1 : 1'b0,              /* [7] ETC2 */
		HAS_BC7_EFF ? 1'b1 : 1'b0,                 /* [6] BC7 */
		HAS_BC6H_EFF ? 1'b1 : 1'b0,                /* [5] BC6H */
		HAS_BC_EFF ? 5'h1F : 5'd0                  /* [4:0] BC1-BC5 */
	};

	/* Memory cache config (Word 12) */
	localparam [31:0] L2_KB_RAW = (L2_WAYS * (32'd1 << L2_SET_W) * LINE_BYTES) >> 10;
	localparam [3:0] TU_L1_CLAMP = (TU_L1_CACHE_KB > 15) ? 4'd15 : TU_L1_CACHE_KB[3:0];
	localparam [3:0] VF_CL_CLAMP = (VF_CACHE_LINES > 15) ? 4'd15 : VF_CACHE_LINES[3:0];
	localparam [31:0] eff_mem_cache_cfg = (MEM_CACHE_CFG != 32'd0) ? MEM_CACHE_CFG : {
		VF_CL_CLAMP,
		TU_L1_CLAMP,
		(HAS_L2 != 0) ? L2_WAYS[7:0] : 8'd0,
		(HAS_L2 != 0) ? L2_KB_RAW[15:0] : 16'd0
	};
	localparam [31:0] calc_mem_cache_cfg = eff_mem_cache_cfg;

	/* Word 18: EXT_CAP_FEATURE2 (0 when GHCI_MINOR == 0) */
	localparam [31:0] calc_ext_cap_feature2 = (GHCI_MINOR == 0) ? 32'd0 : {
		6'd0,                                                                /* [31:26] reserved */
		((RX_ENABLE_POLYGON_MODE != 0) && (HAS_RX != 0)) ? 1'b1 : 1'b0,      /* [25] FILL_MODE_NON_SOLID */
		((ENABLE_DISP_PROTECTED != 0) && (HAS_DISP != 0) && CAP_PMEM_EFF) ? 1'b1 : 1'b0, /* [24] DISP_PROTECTED */
		(NSU > 0) ? 1'b1 : 1'b0,                                             /* [23] SUBGROUP_SIZE_CONTROL */
		((NSU > 0) && (ENABLE_VULKAN_MEMORY_MODEL != 0)) ? 1'b1 : 1'b0,      /* [22] VULKAN_MEMORY_MODEL */
		CAP_PMEM_EFF ? 1'b1 : 1'b0,                                          /* [21] PROTECTED_MEMORY */
		(ENABLE_MULTIVIEW != 0) ? 1'b1 : 1'b0,                               /* [20] MULTIVIEW */
		((NSU > 0) && (ENABLE_ZERO_INIT_WG_MEM != 0)) ? 1'b1 : 1'b0,         /* [19] ZERO_INIT_WG_MEM */
		(ENABLE_INLINE_UNIFORM_BLOCK != 0) ? 1'b1 : 1'b0,                    /* [18] INLINE_UNIFORM_BLOCK */
		HAS_YCBCR_EFF ? 1'b1 : 1'b0,                                         /* [17] SAMPLER_YCBCR */
		((HAS_TU != 0) && (ENABLE_SAMPLER_MINMAX != 0)) ? 1'b1 : 1'b0,       /* [16] SAMPLER_MINMAX */
		HAS_ASTC_HDR_EFF ? 1'b1 : 1'b0,                                      /* [15] ASTC_HDR */
		((NSU > 0) && (ENABLE_INT_DOT_PRODUCT != 0)) ? 1'b1 : 1'b0,          /* [14] SHADER_INT_DOT_PRODUCT */
		((NSU > 0) && (ENABLE_INT64_ATOMIC != 0)) ? 1'b1 : 1'b0,             /* [13] SHADER_INT64_ATOMIC */
		((NSU > 0) && (ENABLE_SHADER_INT8 != 0)) ? 1'b1 : 1'b0,              /* [12] SHADER_INT8 */
		((NSU > 0) && (ENABLE_STORAGE_8BIT != 0)) ? 1'b1 : 1'b0,             /* [11] STORAGE_8BIT */
		((NSU > 0) && (ENABLE_STORAGE_16BIT != 0)) ? 1'b1 : 1'b0,            /* [10] STORAGE_16BIT */
		(NSU > 0) ? 1'b1 : 1'b0,                                             /* [9] SHADER_DEMOTE_HELPER */
		(NSU > 0) ? 1'b1 : 1'b0,                                             /* [8] SHADER_TERMINATE_INVOCATION */
		((NSU > 0) && (ENABLE_SEPARATE_DS_LAYOUTS != 0)) ? 1'b1 : 1'b0,      /* [7] SEPARATE_DS_LAYOUTS */
		((NSU > 0) && (ENABLE_MIRROR_CLAMP_TO_EDGE != 0)) ? 1'b1 : 1'b0,     /* [6] MIRROR_CLAMP_TO_EDGE */
		((HAS_INDIRECT_DRAW != 0) && (HAS_CPU != 0)) ? 1'b1 : 1'b0,          /* [5] DRAW_INDIRECT_COUNT */
		((NSU > 0) && (VA_BITS > 32)) ? 1'b1 : 1'b0,                         /* [4] BUFFER_DEVICE_ADDRESS */
		(ENABLE_DYNAMIC_RENDERING != 0) ? 1'b1 : 1'b0,                       /* [3] DYNAMIC_RENDERING */
		(ENABLE_DEPTH_BOUNDS != 0) ? 1'b1 : 1'b0,                            /* [2] DEPTH_BOUNDS */
		(ENABLE_SYNC2 != 0) ? 1'b1 : 1'b0,                                   /* [1] SYNC2 */
		(VK13_PROFILE != 0) ? 1'b1 : 1'b0                                    /* [0] VK13_PROFILE */
	};

	/* Session protection caps */
	localparam [31:0] calc_prot_caps = HAS_PROT_EFF ? {PROT_GRANTS[15:0], 8'd12, PROT_SLOTS[7:0]} : 32'd0;

	/* Capability presence mask (dw 18: bit n = capability ID n present) */
	wire [10:0] eff_xcap = (XCAP_MASK != 11'd0) ? XCAP_MASK : (
		11'h004 | 11'h008 |
		(HAS_CPU != 0 ? 11'h020 : 11'h000) |
		(HAS_DBG != 0 ? 11'h002 : 11'h000) |
		((LOCAL_BYTES != 32'd0 || HOST_LIMIT != 32'd0) ? 11'h080 : 11'h000) |
		11'h200 |
		(HAS_PROT_EFF ? 11'h100 : 11'h000)
	);
	wire [31:0] calc_extcap_present = {20'd0, eff_xcap, 1'b0};

	/* Format capability word function (OPTIMAL, LINEAR, BUFFER, SCANOUT features) */
	function [31:0] calc_fmt_word;
		input [7:0] fv;
		reg [31:0] f_feat;
		reg [67:0] f_info;
		reg f_is_fp;
		reg f_is_p2;
		reg f_is_fblend;
		reg f_is_ycbcr;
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
		reg f_eff_opt_storage_image;
		reg f_eff_opt_storage_atomic;
		reg f_eff_storage_image;
		reg f_eff_storage_atomic;
		reg f_eff_buf_uniform_texel;
		reg f_eff_buf_storage_texel;
		reg f_eff_buf_storage_atomic;
		reg f_eff_vertex_buffer;
		reg f_eff_scanout;
		reg [8:0] f_opt_flags;
		reg [8:0] f_lin_flags;
		reg [3:0] f_buf_flags;
		begin
			if ({24'd0, fv} >= FMT_COUNT) begin
				calc_fmt_word = 32'd0;
			end else begin
				f_feat = atg_fmt_feat_v3(
					fv,
					(HAS_ETC != 0),
					HAS_BC_EFF,
					(HAS_BLT != 0),
					HAS_ASTC_EFF,
					HAS_ASTC_HDR_EFF,
					HAS_YCBCR_EFF,
					(ENABLE_OPT_STORAGE_IMAGE != 0),
					(ENABLE_TEXEL_BUFFER != 0),
					(HAS_FMT_SRGB != 0),
					(HAS_D16 != 0),
					(HAS_D24S8 != 0),
					(HAS_D32F != 0),
					(HAS_STENCIL != 0),
					(GHCI_MINOR != 0),
					(HAS_D32S8 != 0),
					(HAS_S8 != 0),
					HAS_BC6H_EFF,
					HAS_BC7_EFF
				);
				f_info = atg_fmt_info_v3(fv);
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
					f_is_ycbcr = (fv >= 8'hD0 && fv <= 8'hD5);

					f_base_filter_linear = f_feat[1] && (TU_BILINEAR != 0) && (!f_is_fp || (HAS_FFILT != 0));
					f_base_color_att = f_feat[2] && (!f_is_p2 || (HAS_ROP_PACK != 0)) && (!f_is_fblend || (HAS_FBLEND != 0));
					f_base_blend = f_feat[3] && (!f_is_p2 || (HAS_ROP_PACK != 0)) && (!f_is_fblend || (HAS_FBLEND != 0));
					f_base_depth_stencil =
						(fv == 8'h70) ? (f_feat[4] && (HAS_D16 != 0)) :
						(fv == 8'h71) ? (f_feat[4] && (HAS_D24S8 != 0)) :
						(fv == 8'h74) ? (f_feat[4] && (HAS_D24S8 != 0) && (HAS_STENCIL != 0)) :
						(fv == 8'h72) ? (f_feat[4] && (HAS_D32F != 0)) :
						f_feat[4];

					f_eff_sample = f_feat[0] && (HAS_TU != 0) && (NSU != 0) && ((HAS_FFILT != 0) || f_is_ycbcr || (fv == 8'h28) || (fv == 8'h20) || (fv == 8'h10) || (fv == 8'h18));
					f_eff_filter_linear = f_base_filter_linear && (HAS_TU != 0) && (NSU != 0) && ((HAS_FFILT != 0) || (fv == 8'h28) || (fv == 8'h20) || (fv == 8'h10) || (fv == 8'h18));
					f_eff_blit_src = f_feat[6];
					f_eff_lin_blit_src = f_feat[15];

					f_eff_color_att = f_base_color_att && (HAS_ROP != 0) && (MRT_COUNT != 0);
					f_eff_blend = f_base_blend && (HAS_ROP != 0) && (MRT_COUNT != 0);
					f_eff_depth_stencil = f_base_depth_stencil && (HAS_ROP != 0) && (MRT_COUNT != 0);
					f_eff_blit_dst = f_feat[7];
					f_eff_lin_blit_dst = f_feat[16];

					f_eff_opt_storage_image = f_feat[8] && (NSU != 0);
					f_eff_opt_storage_atomic = f_feat[5] && (NSU != 0);
					f_eff_storage_image = f_feat[17] && (NSU != 0);
					f_eff_storage_atomic = f_feat[14] && (NSU != 0);
					f_eff_buf_uniform_texel = f_feat[18] && f_eff_sample;
					f_eff_buf_storage_texel = f_feat[19] && (NSU != 0);
					f_eff_buf_storage_atomic = f_feat[20] && (NSU != 0);
					f_eff_vertex_buffer = f_feat[21] && (HAS_VF != 0);
					f_eff_scanout = f_feat[22] && (HAS_DISP != 0);

					f_opt_flags = {
						f_eff_opt_storage_image,
						f_eff_blit_dst,
						f_eff_blit_src,
						f_eff_opt_storage_atomic,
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
					} | f_opt_flags;

					f_buf_flags = {
						f_eff_vertex_buffer,
						f_eff_buf_storage_atomic,
						f_eff_buf_storage_texel,
						f_eff_buf_uniform_texel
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
	assign resident_warps = {(GHCI_MINOR != 0) ? 8'd16 : 8'd0, NREGS[7:0], RESIDENT_WARPS[15:0]};
	assign native_isa_id = NATIVE_ISA_ID;
	assign gclk_hz = GCLK_HZ;
	assign vendor_id = {16'd0, VENDOR_ID[15:0]};
	assign device_id = {16'd0, DEVICE_ID[15:0]};
	assign subsystem = {SUBSYSTEM_DEVICE[15:0], SUBSYSTEM_VENDOR[15:0]};
	assign device_version = DEVICE_VERSION;
	assign mem_cache_cfg = calc_mem_cache_cfg;
	assign prot_caps = calc_prot_caps;
	assign fmt_limits = {FMT2_FIRST_REG[15:0], 8'd0, MAX_VP_M1, MRT_COUNT[3:0]};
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
		((GHCI_MINOR != 0) && (ENABLE_NON_UNIFORM_TEX_IDX != 0)) ? 1'b1 : 1'b0, /* [20] CAP_NON_UNIFORM_TEX_IDX */
		4'd13,                                     /* [19:16] INDEX_BITS */
		8'd32,                                     /* [15:8] DESC_CACHE_ENTRIES */
		8'd8                                       /* [7:0] MAX_DESCRIPTOR_SETS */
	};
	localparam [31:0] calc_tex_limits = {
		((HAS_TU != 0) && (NSU != 0)) ? 16'd16384 : 16'd0,                          /* [31:16] MAX_TEX_EXTENT */
		((HAS_TU != 0) && (NSU != 0) && (HAS_TEX_ARRAY != 0)) ? 12'd2047 : 12'd0,   /* [15:4] MAX_ARRAY_LAYERS_M1 */
		((HAS_TU != 0) && (NSU != 0) && (HAS_TEX_MIPMAP != 0)) ? 4'd15 : 4'd1       /* [3:0] MAX_MIP_LEVELS */
	};
	localparam [31:0] calc_timestamp_hz = (TIMESTAMP_HZ != 32'd0) ? TIMESTAMP_HZ : GCLK_HZ;
	localparam [31:0] calc_tex_limits_3d = {
		4'd0,
		MAX_FB_M1,                                                                   /* [27:16] MAX_FB_LAYERS_M1 */
		((HAS_TU != 0) && (NSU != 0) && (HAS_TEX_3D_CUBE != 0)) ? 16'd2048 : 16'd0  /* [15:0] MAX_TEX_DEPTH_3D */
	};

	/* Direct parameter-constant combinational capability lookup (0..CAP_DWORDS-1, zero elsewhere).
	 * Replaces an unsynthesizable 1024x32 initial ROM with a single shared format decoder
	 * (zero UnmapMem, pure ASIC combinational, 0 bare arithmetic). */
	localparam integer FMT1_END_I = 32 + FMT_COUNT;
	localparam [9:0] FMT1_END_10  = FMT1_END_I[9:0];
	localparam [9:0] FMT2_FIRST_10 = FMT2_FIRST_REG[9:0];
	localparam [9:0] CAP_DWORDS_10 = CAP_DWORDS[9:0];

	reg [31:0] hdr_word;
	always @(*) begin
		case (r_idx[4:0])
		5'd0:  hdr_word = 32'h50414347;	/* BLOCK_ID ("GCAP") */
		5'd1:  hdr_word = {CAP_DWORDS[15:0], (GHCI_MINOR != 0) ? 16'd2 : 16'd1};
		5'd2:  hdr_word = calc_device_caps;
		5'd3:  hdr_word = calc_ext_cap_feature;
		5'd4:  hdr_word = calc_ext_cap_fmt0;
		5'd5:  hdr_word = {(GHCI_MINOR != 0) ? 8'd16 : 8'd0, NREGS[7:0], RESIDENT_WARPS[15:0]};
		5'd6:  hdr_word = NATIVE_ISA_ID;
		5'd7:  hdr_word = GCLK_HZ;
		5'd8:  hdr_word = {16'd0, VENDOR_ID[15:0]};
		5'd9:  hdr_word = {16'd0, DEVICE_ID[15:0]};
		5'd10: hdr_word = {SUBSYSTEM_DEVICE[15:0], SUBSYSTEM_VENDOR[15:0]};
		5'd11: hdr_word = DEVICE_VERSION;
		5'd12: hdr_word = calc_mem_cache_cfg;
		5'd13: hdr_word = calc_prot_caps;
		5'd14: hdr_word = {16'd0, EFF_MAX_SESSIONS};
		5'd15: hdr_word = {FMT2_FIRST_REG[15:0], 8'd0, MAX_VP_M1, MRT_COUNT[3:0]};
		5'd16: hdr_word = 32'd32;	/* FMT_FIRST */
		5'd17: hdr_word = FMT_COUNT[31:0];	/* FMT_COUNT */
		5'd18: hdr_word = calc_ext_cap_feature2;	/* EXT_CAP_FEATURE2 */
		5'd19: hdr_word = calc_shader_stages;
		5'd20: hdr_word = 32'd0;	/* STAGE_LIMITS (GS/Tess unsupported) */
		5'd21: hdr_word = (HAS_DISP != 0 && EFF_ARB_PCLK) ? DC_PCLK_MIN_KHZ : 32'd0;	/* DISP_PCLK_MIN_KHZ */
		5'd22: hdr_word = (HAS_DISP != 0 && EFF_ARB_PCLK) ? DC_PCLK_MAX_KHZ : 32'd0;	/* DISP_PCLK_MAX_KHZ */
		5'd23: hdr_word = calc_disp_pclk_info;
		5'd24: hdr_word = calc_disp_limits_h;
		5'd25: hdr_word = calc_disp_limits_v;
		5'd26: hdr_word = calc_desc_limits;
		5'd27: hdr_word = calc_tex_limits;
		5'd28: hdr_word = calc_disp_min_h_blank;
		5'd29: hdr_word = calc_disp_min_v_blank;
		5'd30: hdr_word = calc_timestamp_hz;
		default: hdr_word = calc_tex_limits_3d;
		endcase
	end

	/* Region 1: FMT[id] at r_idx in [32, 32 + FMT_COUNT) -> fmt_id = r_idx - 32. */
	wire [4:0] r_hi = r_idx[9:5];
	wire r_hi_z10 = !(r_hi[1] | r_hi[0]);
	wire r_hi_z20 = !(r_hi[2] | r_hi[1] | r_hi[0]);
	wire r_hi_z32 = !(r_hi[3] | r_hi[2]);
	wire [4:0] fmt1_hi = {
		r_hi[4] ^ (r_hi_z32 & r_hi_z10),
		r_hi[3] ^ r_hi_z20,
		r_hi[2] ^ r_hi_z10,
		r_hi[1] ^ !r_hi[0],
		!r_hi[0]
	};
	wire [9:0] fmt1_off = {fmt1_hi, r_idx[4:0]};
	wire in_hdr  = (r_idx[9:5] == 5'd0);
	wire in_fmt1 = !in_hdr && (r_idx < FMT1_END_10);

	/* Region 2: FMT2[id] at r_idx in [FMT2_FIRST_REG, CAP_DWORDS), 2 dwords/format (GHCI 1.1). */
	wire [9:0] f2_off;
	wire f2_bo;
	am_sub #(.W(10)) u_f2_sub (
		.a(r_idx), .b(FMT2_FIRST_10), .bi(1'b0), .d(f2_off), .bo(f2_bo)
	);
	wire in_fmt2 = (GHCI_MINOR != 0) && !f2_bo && (r_idx < CAP_DWORDS_10);

	wire [7:0] fmt_sel_id = in_fmt2 ? f2_off[8:1] : fmt1_off[7:0];
	wire [31:0] fmt_lo_w = calc_fmt_word(fmt_sel_id);
	wire [31:0] fmt_hi_w = (GHCI_MINOR != 0) ? atg_fmt_feat2_hi_v3(
		fmt_sel_id,
		fmt_lo_w,
		(HAS_BLT != 0),
		((HAS_TU != 0) && (ENABLE_SAMPLER_MINMAX != 0)),
		HAS_YCBCR_EFF
	) : 32'd0;

	assign r_data = in_hdr  ? hdr_word :
	                in_fmt1 ? fmt_lo_w :
	                in_fmt2 ? (r_idx[0] ? fmt_hi_w : fmt_lo_w) : 32'd0;

	wire unused_ok = &{1'b0, clk, rst_n, fmt1_off[9:8], f2_off[9], f2_off[0],
		ENABLE_EDS[0], ENABLE_DISPATCH_BASE[0], ENABLE_DS_RESOLVE[0], ENABLE_BDA[0], ENABLE_DRAW_INDIRECT_COUNT[0]};
endmodule

`default_nettype wire
