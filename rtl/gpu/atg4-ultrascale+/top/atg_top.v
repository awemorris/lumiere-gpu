/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_top: the GPU IP.  An AXI slave for the GHCI registers (s_*, the low
 * 17 address bits of the window), one AXI master to memory (m_*) and a
 * level interrupt.  The CP, the blitter and the MC are always present; the
 * other blocks come with the HAS_* and NSU parameters (design §7.6).
 *
 * One clock (gclk = mclk; the KC705's MIG clock is crossed outside, in its
 * board top) and one synchronous active-low reset, already synchronised to clk.
 * S_ID_W/S_LEN_W fit the host port (12/4 for the Zynq GP0, AXI3); the
 * master is AXI4-shaped (see am_axi_master for an AXI3 port).
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

module atg_top #(
	parameter [31:0] GCLK_HZ = 32'd0,
	parameter S_ID_W = 12,
	parameter S_LEN_W = 4,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter DATA_W = 64,
	/* Address space parameters (docs/addressing_architecture.md) */
	parameter VA_BITS = `ifdef CFG_GPU_VA_BITS `CFG_GPU_VA_BITS `else 32 `endif,
	parameter PA_BITS = `ifdef CFG_HOST_PA_BITS `CFG_HOST_PA_BITS `else 40 `endif,
	/* The MEM capability (GHCI §11.3): local memory and the window onto it
	 * (KC705: 1 GiB of DDR3 at 0x8000_0000, a 64 MiB BAR2); 0 bytes = unified. */
	parameter [31:0] LOCAL_BASE = 32'd0,
	parameter [31:0] LOCAL_BYTES = 32'd0,
	parameter [31:0] WINDOW_BYTES = 32'd0,
	/* The host addresses the GPU reaches: below HOST_LIMIT, outside local memory (MEM
	 * HOST_LIMIT, GHCI §11.2; 0 = all; KC705 0x8000_0000).  With local memory the MC
	 * sends local accesses with AXI ID 0 and host accesses with ID 1 (m_awid/m_arid). */
	parameter [63:0] TIMESTAMP_INIT = 64'd0,
	parameter [31:0] HOST_LIMIT = 32'd0,
	parameter [31:0] APERTURE_BASE_INIT = 32'd0,
	parameter [31:0] APERTURE_LIMIT_INIT = 32'hFFFFFFFF,
	parameter [15:0] SUBSYSTEM_VENDOR = 16'h0000,
	parameter [15:0] SUBSYSTEM_DEVICE = 16'h0000,
	parameter [31:0] DEVICE_VERSION = 32'h00000003,
	parameter [31:0] MEM_CACHE_CFG = 32'd0,
	parameter HAS_DS_CACHE = 1,
`ifdef CFG_TU_ENABLE_BILINEAR
	parameter TU_BILINEAR = `CFG_TU_ENABLE_BILINEAR,
`else
	parameter TU_BILINEAR = 0,
`endif
	/* Which blocks are present (design §7.6; 0 = absent). */
`ifdef CFG_USE_PRESET_DEFAULTS
	parameter HAS_CPU = `ifdef CFG_CP_USE_RV32_CORE (`CFG_CP_USE_RV32_CORE != 0) `else 0 `endif,
	parameter CPU_IMEM_INIT = "",	/* its IMEM image ($readmemh) */
	parameter CPU_DMEM_INIT = "",	/* its DMEM image */
	parameter CPU_DMEM_INIT_B0 = "",	/* its DMEM image, byte column 0 (bits 7:0); "" = CPU_DMEM_INIT */
	parameter CPU_DMEM_INIT_B1 = "",	/* byte column 1 (bits 15:8) */
	parameter CPU_DMEM_INIT_B2 = "",	/* byte column 2 (bits 23:16) */
	parameter CPU_DMEM_INIT_B3 = "",	/* byte column 3 (bits 31:24) */
	parameter CPU_IMEM_WORDS = 8192,	/* its IMEM in 32-bit words (KC705: 32768, 128 KiB) */
	parameter CPU_DMEM_WORDS = 4096,	/* its DMEM in words (KC705: 8192, 32 KiB) */
	parameter NSU = `ifdef CFG_NSU `CFG_NSU `else 0 `endif,	/* shader units */
	parameter HAS_VF = `ifdef CFG_HAS_VF (`CFG_HAS_VF != 0) `else 0 `endif,	/* vertex fetcher */
	parameter HAS_RX = `ifdef CFG_HAS_RX (`CFG_HAS_RX != 0) `else 0 `endif,	/* rasterizer */
	parameter HAS_TU = `ifdef CFG_HAS_TU (`CFG_HAS_TU != 0) `else 0 `endif,	/* texture unit */
	parameter HAS_ROP = `ifdef CFG_HAS_ROP (`CFG_HAS_ROP != 0) `else 0 `endif,	/* buffer writer */
	parameter EXT_CLIENT = 0,	/* one more MC client outside (the KC705's DC), high priority */
	parameter HAS_JTAG = 0,	/* a second register-bus master (am_jtag_regs, KC705) */
	parameter HAS_DISP = `ifdef CFG_HAS_DISP (`CFG_HAS_DISP != 0) `else 0 `endif,
`else
	parameter HAS_CPU = 0,	/* atg_cpu, the CP's firmware processor */
	parameter CPU_IMEM_INIT = "",	/* its IMEM image ($readmemh) */
	parameter CPU_DMEM_INIT = "",	/* its DMEM image */
	parameter CPU_DMEM_INIT_B0 = "",	/* its DMEM image, byte column 0 (bits 7:0); "" = CPU_DMEM_INIT */
	parameter CPU_DMEM_INIT_B1 = "",	/* byte column 1 (bits 15:8) */
	parameter CPU_DMEM_INIT_B2 = "",	/* byte column 2 (bits 23:16) */
	parameter CPU_DMEM_INIT_B3 = "",	/* byte column 3 (bits 31:24) */
	parameter CPU_IMEM_WORDS = 8192,	/* its IMEM in 32-bit words (KC705: 32768, 128 KiB) */
	parameter CPU_DMEM_WORDS = 4096,	/* its DMEM in words (KC705: 8192, 32 KiB) */
	parameter NSU = 0,	/* shader units */
	parameter HAS_VF = 0,	/* vertex fetcher */
	parameter HAS_RX = 0,	/* rasterizer */
	parameter HAS_TU = 0,	/* texture unit */
	parameter HAS_ROP = 0,	/* buffer writer */
	parameter EXT_CLIENT = 0,	/* one more MC client outside (the KC705's DC), high priority */
	parameter HAS_JTAG = 0,	/* a second register-bus master (am_jtag_regs, KC705) */
	parameter HAS_DISP = 0,	/* the display controller atg_dc, a unit of the GPU (KC705): its
				 * registers in the CP's DISP2 window (0x200), MC client C_DC (not with EXT_CLIENT) */
`endif
	parameter DC_HAS_I2C = 0,	/* atg_dc's I2C master (the KC705's ADV7511) */
`ifdef CFG_DC_ENABLE_CURSOR
	parameter DC_HAS_CURSOR = (`CFG_DC_ENABLE_CURSOR != 0),
`else
	parameter DC_HAS_CURSOR = 1,
`endif
	parameter DC_FIFO_LOG2 = 11,	/* atg_dc's pixel FIFO (720p: 11) */
	parameter DC_PX_FMT = 0,	/* atg_dc's parallel output (1: the ADV7511's YCbCr 4:2:2) */
	parameter DC_TEST_MODE = 0,	/* 1: atg_dc names a simulation's one small mode (the Verilator link) */
	parameter DC_FIXED_VGA = 0,	/* 1: atg_dc and atg_cp_disp keep only one fixed 640x480@60 32-bpp DVI mode */
	parameter [31:0] DC_VGA_PCLK_KHZ = 32'd25200,	/* that mode's pixel clock as reported (the board's real clock) */
	parameter ROP_STENCIL = 0,
`ifdef CFG_ROP_MRT_COUNT
	parameter [3:0] MRT_COUNT = `CFG_ROP_MRT_COUNT,
`else
	parameter [3:0] MRT_COUNT = 4'd1,
`endif
`ifdef CFG_ENABLE_MSAA
	parameter MS4 = (`CFG_ENABLE_MSAA != 0 && `CFG_MSAA_SAMPLES == 4),
	parameter RX_ENABLE_MSAA = (`CFG_ENABLE_MSAA != 0),
`else
	parameter MS4 = 0,
	parameter RX_ENABLE_MSAA = 0,
`endif
`ifdef CFG_MSAA_SAMPLES
	parameter RX_MSAA_SAMPLES = `CFG_MSAA_SAMPLES,
`else
	parameter RX_MSAA_SAMPLES = 1,
`endif
`ifdef CFG_ENABLE_EARLY_Z
	parameter RX_ENABLE_EARLY_Z = (`CFG_ENABLE_EARLY_Z != 0),
`else
	parameter RX_ENABLE_EARLY_Z = 0,
`endif
`ifdef CFG_COARSE_SCAN
	parameter RX_COARSE_SCAN = (`CFG_COARSE_SCAN != 0),
`else
	parameter RX_COARSE_SCAN = 0,
`endif
`ifdef CFG_RX_ENABLE_CPOLY
	parameter RX_ENABLE_CPOLY = (`CFG_RX_ENABLE_CPOLY != 0),
`else
	parameter RX_ENABLE_CPOLY = 1,
`endif
`ifdef CFG_RX_ENABLE_POLYGON_MODE
	parameter RX_ENABLE_POLYGON_MODE = (`CFG_RX_ENABLE_POLYGON_MODE != 0),
`else
	parameter RX_ENABLE_POLYGON_MODE = 0,
`endif
`ifdef CFG_FMT_ENABLE_DEPTH32F
	parameter ROP_ENABLE_DEPTH32F = (`CFG_FMT_ENABLE_DEPTH32F != 0),
`else
	parameter ROP_ENABLE_DEPTH32F = 1,
`endif
`ifdef CFG_FMT_ENABLE_DEPTH32F_S8
	parameter ROP_ENABLE_DEPTH32F_S8 = (`CFG_FMT_ENABLE_DEPTH32F_S8 != 0),
`else
	parameter ROP_ENABLE_DEPTH32F_S8 = 0,
`endif
`ifdef CFG_FMT_ENABLE_STENCIL8
	parameter ROP_ENABLE_STENCIL8 = (`CFG_FMT_ENABLE_STENCIL8 != 0),
`else
	parameter ROP_ENABLE_STENCIL8 = 0,
`endif
`ifdef CFG_FMT_ENABLE_DEPTH24_S8
	parameter ROP_ENABLE_DEPTH24_S8 = (`CFG_FMT_ENABLE_DEPTH24_S8 != 0),
`else
	parameter ROP_ENABLE_DEPTH24_S8 = 1,
`endif
`ifdef CFG_FMT_ENABLE_DEPTH16
	parameter ROP_ENABLE_DEPTH16 = (`CFG_FMT_ENABLE_DEPTH16 != 0),
`else
	parameter ROP_ENABLE_DEPTH16 = 1,
`endif
	parameter HAS_BLT = (`CFG_HAS_BLT != 0),
`ifdef CFG_BLT_ENABLE_SCALE
	parameter BLT_SCALE = (`CFG_BLT_ENABLE_SCALE != 0),
`else
	parameter BLT_SCALE = 1,
`endif
`ifdef CFG_BLT_ENABLE_BLEND
	parameter BLT_BLEND = (`CFG_BLT_ENABLE_BLEND != 0),
`else
	parameter BLT_BLEND = 1,
`endif
`ifdef CFG_BLT_ENABLE_TILE
	parameter BLT_TILE = (`CFG_BLT_ENABLE_TILE != 0),
`else
	parameter BLT_TILE = 1,
`endif
`ifdef CFG_TU_ENABLE_FFILT
	parameter HAS_FFILT = (`CFG_TU_ENABLE_FFILT != 0),
`else
	parameter HAS_FFILT = 0,
`endif
`ifdef CFG_ROP_ENABLE_PACK
	parameter HAS_ROP_PACK = (`CFG_ROP_ENABLE_PACK != 0),
`else
	parameter HAS_ROP_PACK = 0,
`endif
`ifdef CFG_ROP_ENABLE_FBLEND
	parameter HAS_ROP_FBLEND = (`CFG_ROP_ENABLE_FBLEND != 0),
`else
	parameter HAS_ROP_FBLEND = 1,
`endif
`ifdef CFG_ROP_ENABLE_LOGICOP
	parameter ROP_ENABLE_LOGICOP = 1,
`else
	parameter ROP_ENABLE_LOGICOP = 0,
`endif
`ifdef CFG_ROP_DUAL_SOURCE
	parameter ROP_DUAL_SOURCE = 1,
`else
	parameter ROP_DUAL_SOURCE = 0,
`endif
`ifdef CFG_ENABLE_ARRAY
	parameter HAS_TEX_ARRAY = (`CFG_ENABLE_ARRAY != 0),
`else
	parameter HAS_TEX_ARRAY = 1,
`endif
`ifdef CFG_ENABLE_3D_CUBE
	parameter HAS_TEX_3D_CUBE = (`CFG_ENABLE_3D_CUBE != 0),
`else
	parameter HAS_TEX_3D_CUBE = 1,
`endif
`ifdef CFG_ENABLE_TRILINEAR
	parameter HAS_TEX_TRILINEAR = (`CFG_ENABLE_TRILINEAR != 0),
`else
	parameter HAS_TEX_TRILINEAR = 1,
`endif
`ifdef CFG_TU_ENABLE_MIPMAP
	parameter HAS_TEX_MIPMAP = (`CFG_TU_ENABLE_MIPMAP != 0),
`else
	parameter HAS_TEX_MIPMAP = 1,
`endif
`ifdef CFG_ENABLE_BC
	parameter TU_ENABLE_BC = (`CFG_ENABLE_BC != 0),
`else
	parameter TU_ENABLE_BC = 1,
`endif
`ifdef CFG_ENABLE_BC6H
	parameter TU_ENABLE_BC6H = (`CFG_ENABLE_BC6H != 0),
`else
	parameter TU_ENABLE_BC6H = 0,
`endif
`ifdef CFG_ENABLE_BC7
	parameter TU_ENABLE_BC7 = (`CFG_ENABLE_BC7 != 0),
`else
	parameter TU_ENABLE_BC7 = 0,
`endif
`ifdef CFG_ENABLE_ANISO
	parameter TU_ENABLE_ANISO = (`CFG_ENABLE_ANISO != 0),
`else
	parameter TU_ENABLE_ANISO = 1,
`endif
`ifdef CFG_ENABLE_SEAMLESS_CUBE
	parameter TU_ENABLE_SEAMLESS_CUBE = (`CFG_ENABLE_SEAMLESS_CUBE != 0),
`else
	parameter TU_ENABLE_SEAMLESS_CUBE = 1,
`endif
	/* The TU's reductions for a small FPGA (atg_tu's NEAREST_ONLY and
	 * ONE_TAP; 0: the full unit).  A board top sets them. */
	parameter TU_NEAREST_ONLY = 0,
	parameter TU_ONE_TAP = 0,
`ifdef CFG_ENABLE_MULTIVIEWPORT
	parameter RX_ENABLE_MULTIVIEWPORT = (`CFG_ENABLE_MULTIVIEWPORT != 0),
`elsif CFG_MAX_VIEWPORTS
	parameter RX_ENABLE_MULTIVIEWPORT = (`CFG_MAX_VIEWPORTS > 1),
`else
	parameter RX_ENABLE_MULTIVIEWPORT = 0,
`endif
	/* Multi-DC & GHCI 1.1 / Vulkan 1.3 parameters (atg3.md §2.5) */
	parameter NUM_DC = 1,
`ifdef CFG_VK13_PROFILE
	parameter VK13_PROFILE = (`CFG_VK13_PROFILE != 0),
`else
	parameter VK13_PROFILE = 0,
`endif
`ifdef CFG_MAX_VIEWPORTS
	parameter MAX_VIEWPORTS = `CFG_MAX_VIEWPORTS,
`else
	parameter MAX_VIEWPORTS = 1,
`endif
`ifdef CFG_MAX_FB_LAYERS
	parameter MAX_FB_LAYERS = `CFG_MAX_FB_LAYERS,
`else
	parameter MAX_FB_LAYERS = 1,
`endif
`ifdef CFG_ENABLE_EDS
	parameter ENABLE_EDS = (`CFG_ENABLE_EDS != 0),
`else
	parameter ENABLE_EDS = 0,
`endif
`ifdef CFG_ENABLE_DISPATCH_BASE
	parameter ENABLE_DISPATCH_BASE = (`CFG_ENABLE_DISPATCH_BASE != 0),
`else
	parameter ENABLE_DISPATCH_BASE = 0,
`endif
`ifdef CFG_ENABLE_TEXEL_BUFFER
	parameter ENABLE_TEXEL_BUFFER = (`CFG_ENABLE_TEXEL_BUFFER != 0),
`else
	parameter ENABLE_TEXEL_BUFFER = 0,
`endif
`ifdef CFG_ENABLE_DS_RESOLVE
	parameter ENABLE_DS_RESOLVE = (`CFG_ENABLE_DS_RESOLVE != 0),
`else
	parameter ENABLE_DS_RESOLVE = 0,
`endif
`ifdef CFG_ENABLE_OPT_STORAGE_IMAGE
	parameter ENABLE_OPT_STORAGE_IMAGE = (`CFG_ENABLE_OPT_STORAGE_IMAGE != 0),
`else
	parameter ENABLE_OPT_STORAGE_IMAGE = 0,
`endif
`ifdef CFG_ENABLE_SYNC2
	parameter ENABLE_SYNC2 = (`CFG_ENABLE_SYNC2 != 0),
`else
	parameter ENABLE_SYNC2 = 0,
`endif
`ifdef CFG_ENABLE_DEPTH_BOUNDS
	parameter ENABLE_DEPTH_BOUNDS = (`CFG_ENABLE_DEPTH_BOUNDS != 0),
`else
	parameter ENABLE_DEPTH_BOUNDS = 0,
`endif
`ifdef CFG_ENABLE_DYNAMIC_RENDERING
	parameter ENABLE_DYNAMIC_RENDERING = (`CFG_ENABLE_DYNAMIC_RENDERING != 0),
`else
	parameter ENABLE_DYNAMIC_RENDERING = 0,
`endif
`ifdef CFG_ENABLE_SEPARATE_DS_LAYOUTS
	parameter ENABLE_SEPARATE_DS_LAYOUTS = (`CFG_ENABLE_SEPARATE_DS_LAYOUTS != 0),
`else
	parameter ENABLE_SEPARATE_DS_LAYOUTS = 0,
`endif
`ifdef CFG_ENABLE_NON_UNIFORM_TEX_IDX
	parameter ENABLE_NON_UNIFORM_TEX_IDX = (`CFG_ENABLE_NON_UNIFORM_TEX_IDX != 0),
`else
	parameter ENABLE_NON_UNIFORM_TEX_IDX = 0,
`endif
`ifdef CFG_ENABLE_ZERO_INIT_WG_MEM
	parameter ENABLE_ZERO_INIT_WG_MEM = (`CFG_ENABLE_ZERO_INIT_WG_MEM != 0),
`else
	parameter ENABLE_ZERO_INIT_WG_MEM = 0,
`endif
`ifdef CFG_ENABLE_STORAGE_8BIT
	parameter ENABLE_STORAGE_8BIT = (`CFG_ENABLE_STORAGE_8BIT != 0),
`else
	parameter ENABLE_STORAGE_8BIT = 0,
`endif
`ifdef CFG_ENABLE_STORAGE_16BIT
	parameter ENABLE_STORAGE_16BIT = (`CFG_ENABLE_STORAGE_16BIT != 0),
`else
	parameter ENABLE_STORAGE_16BIT = 0,
`endif
`ifdef CFG_ENABLE_SHADER_INT8
	parameter ENABLE_SHADER_INT8 = (`CFG_ENABLE_SHADER_INT8 != 0),
`else
	parameter ENABLE_SHADER_INT8 = 0,
`endif
`ifdef CFG_ENABLE_INT64_ATOMIC
	parameter ENABLE_INT64_ATOMIC = (`CFG_ENABLE_INT64_ATOMIC != 0),
`else
	parameter ENABLE_INT64_ATOMIC = 0,
`endif
`ifdef CFG_ENABLE_INT_DOT_PRODUCT
	parameter ENABLE_INT_DOT_PRODUCT = (`CFG_ENABLE_INT_DOT_PRODUCT != 0),
`else
	parameter ENABLE_INT_DOT_PRODUCT = 0,
`endif
`ifdef CFG_ENABLE_ASTC
	parameter ENABLE_ASTC = (`CFG_ENABLE_ASTC != 0),
`else
	parameter ENABLE_ASTC = 0,
`endif
`ifdef CFG_ENABLE_ASTC_HDR
	parameter ENABLE_ASTC_HDR = (`CFG_ENABLE_ASTC_HDR != 0),
`else
	parameter ENABLE_ASTC_HDR = 0,
`endif
`ifdef CFG_ENABLE_SAMPLER_MINMAX
	parameter ENABLE_SAMPLER_MINMAX = (`CFG_ENABLE_SAMPLER_MINMAX != 0),
`else
	parameter ENABLE_SAMPLER_MINMAX = 0,
`endif
`ifdef CFG_ENABLE_MIRROR_CLAMP_TO_EDGE
	parameter ENABLE_MIRROR_CLAMP_TO_EDGE = (`CFG_ENABLE_MIRROR_CLAMP_TO_EDGE != 0),
`else
	parameter ENABLE_MIRROR_CLAMP_TO_EDGE = 1,
`endif
`ifdef CFG_ENABLE_SAMPLER_YCBCR
	parameter ENABLE_SAMPLER_YCBCR = (`CFG_ENABLE_SAMPLER_YCBCR != 0),
`else
	parameter ENABLE_SAMPLER_YCBCR = 0,
`endif
`ifdef CFG_ENABLE_INLINE_UNIFORM_BLOCK
	parameter ENABLE_INLINE_UNIFORM_BLOCK = (`CFG_ENABLE_INLINE_UNIFORM_BLOCK != 0),
`else
	parameter ENABLE_INLINE_UNIFORM_BLOCK = 0,
`endif
`ifdef CFG_ENABLE_MULTIVIEW
	parameter ENABLE_MULTIVIEW = (`CFG_ENABLE_MULTIVIEW != 0),
`else
	parameter ENABLE_MULTIVIEW = 0,
`endif
`ifdef CFG_ENABLE_PROTECTED_MEMORY
	parameter ENABLE_PROTECTED_MEMORY = (`CFG_ENABLE_PROTECTED_MEMORY != 0),
`else
	parameter ENABLE_PROTECTED_MEMORY = 0,
`endif
`ifdef CFG_ENABLE_VULKAN_MEMORY_MODEL
	parameter ENABLE_VULKAN_MEMORY_MODEL = (`CFG_ENABLE_VULKAN_MEMORY_MODEL != 0),
`else
	parameter ENABLE_VULKAN_MEMORY_MODEL = 0,
`endif
	parameter ENABLE_DISP_PROTECTED = 0,
`ifdef CFG_TU_L1_CACHE_KB
	parameter TU_L1_CACHE_KB = `CFG_TU_L1_CACHE_KB,
`else
	parameter TU_L1_CACHE_KB = 8,
`endif
`ifdef CFG_FMT_ENABLE_SRGB
	parameter HAS_FMT_SRGB = (`CFG_FMT_ENABLE_SRGB != 0),
`else
	parameter HAS_FMT_SRGB = 0,
`endif
`ifdef CFG_FMT_ENABLE_RGB565
	parameter HAS_FMT_RGB565 = (`CFG_FMT_ENABLE_RGB565 != 0),
`else
	parameter HAS_FMT_RGB565 = 1,
`endif
`ifdef CFG_ENABLE_ETC2
	parameter HAS_ETC = (`CFG_ENABLE_ETC2 != 0 && `CFG_TU_ENABLE_FFILT != 0),
`else
	parameter HAS_ETC = 0,
`endif
`ifdef CFG_ENABLE_MESH
	parameter HAS_MESH = (`CFG_ENABLE_MESH != 0),
`else
	parameter HAS_MESH = 0,
`endif
`ifdef CFG_CP_ENABLE_INDIRECT_DRAW
	parameter HAS_INDIRECT_DRAW = (`CFG_CP_ENABLE_INDIRECT_DRAW != 0),
`else
	parameter HAS_INDIRECT_DRAW = 0,
`endif
`ifdef CFG_CP_ENABLE_SECONDARY_RING
	parameter HAS_SECONDARY_RING = (`CFG_CP_ENABLE_SECONDARY_RING != 0),
`else
	parameter HAS_SECONDARY_RING = 0,
`endif
`ifdef CFG_CP_AUTONOMOUS_MMU
	parameter HAS_HW_WALKER = (`CFG_CP_AUTONOMOUS_MMU != 0),
`else
	parameter HAS_HW_WALKER = 0,
`endif
	/* The SUs' shape (design §3.7). */
`ifdef CFG_SU_NPHYS
	parameter SU_NPHYS = `CFG_SU_NPHYS,
`else
	parameter SU_NPHYS = 8,	/* Physical lanes of an SU: 4, 8, 16 or 32 */
`endif
`ifdef CFG_USE_PRESET_DEFAULTS
	parameter SU_NWARPS = `ifdef CFG_SU_NWARPS `CFG_SU_NWARPS `else 4 `endif,
	parameter SU_WARP_W = (SU_NWARPS > 4) ? 3 : 2,
`ifdef CFG_SU_GRP_W
	parameter SU_GRP_W = `CFG_SU_GRP_W,	/* log2(32/SU_NPHYS), 1 for SU_NPHYS 32 */
`else
	parameter SU_GRP_W = 2,	/* log2(32/SU_NPHYS), 1 for SU_NPHYS 32 */
`endif
	parameter SU_NREGS = `ifdef CFG_SU_NREGS `CFG_SU_NREGS `else 32 `endif,
`else
	parameter SU_NWARPS = 4,
	parameter SU_WARP_W = 2,	/* log2(SU_NWARPS) */
`ifdef CFG_SU_GRP_W
	parameter SU_GRP_W = `CFG_SU_GRP_W,	/* log2(32/SU_NPHYS), 1 for SU_NPHYS 32 */
`else
	parameter SU_GRP_W = 2,	/* log2(32/SU_NPHYS), 1 for SU_NPHYS 32 */
`endif
	parameter SU_NREGS = 32,
`endif
	parameter SU_SB_ENTRIES = 4,
	parameter SU_SBE_W = 2,	/* log2(SU_SB_ENTRIES) */
`ifdef CFG_ENABLE_FP16
	parameter SU_PACKED = (NSU > 0) ? `CFG_ENABLE_FP16 : 0,
`else
	parameter SU_PACKED = 0,
`endif
	parameter SU_PK_SHARED = 0,	/* with SU_PACKED: the fp16 arithmetic on the FPU's fp32 datapath, a half a cycle (atg_su_fpu) */
`ifdef CFG_ENABLE_SUBGROUP
	parameter SU_SUBGROUP = (NSU > 0) ? `CFG_ENABLE_SUBGROUP : 0,
`else
	parameter SU_SUBGROUP = 0,
`endif
	parameter SU_FRAG_RESERVE = 1,	/* slots kept for fragment warps (design §3.8; KC705 2) */
`ifdef CFG_SU_LDS_KB
	parameter SU_LDS_BYTES = (NSU > 0) ? (`CFG_SU_LDS_KB * 1024) : 0,
`else
	parameter SU_LDS_BYTES = 0,
`endif
	parameter SU_VARY_WORDS = 64,
`ifdef CFG_SU_SKIP_EMPTY
	parameter SU_SKIP_EMPTY = `CFG_SU_SKIP_EMPTY,
`else
	parameter SU_SKIP_EMPTY = 1,
`endif
	/* Session protection (docs/ghci.md section 11.6; needs HAS_CPU): the MC's check, the CP's
	 * atg_cp_prot.  Slots, grant entries (and clog2), PLB lines (and clog2). */
`ifdef CFG_MC_ENABLE_PROT
	parameter HAS_PROT = (`CFG_MC_ENABLE_PROT != 0),
`else
	parameter HAS_PROT = 0,
`endif
	parameter PROT_SLOTS = 31,
	parameter PROT_GRANTS = 8,
	parameter PROT_GIDX_W = 3,
	parameter PROT_PLB = 4,
	parameter PROT_PLB_W = 2,
`ifdef CFG_USE_NOC_FABRIC
	parameter USE_NOC_FABRIC = (`CFG_USE_NOC_FABRIC != 0),
`else
	parameter USE_NOC_FABRIC = 0,
`endif
`ifdef CFG_USE_PRESET_DEFAULTS
	parameter HAS_L2 = `ifdef CFG_MC_L2_CACHE_KB (`CFG_MC_L2_CACHE_KB != 0) `else 0 `endif,
	parameter L2_WAYS = `ifdef CFG_MC_L2_WAYS `CFG_MC_L2_WAYS `else 16 `endif,
`ifdef CFG_MC_L2_CACHE_KB
	parameter L2_SET_W = (`CFG_MC_L2_CACHE_KB != 0) ?
		$clog2((((`CFG_MC_L2_CACHE_KB != 0 ? `CFG_MC_L2_CACHE_KB : 16) * 1024) / (LINE_BYTES * (`ifdef CFG_MC_L2_WAYS `CFG_MC_L2_WAYS `else 4 `endif)))) : 8
`else
	parameter L2_SET_W = 8
`endif
`else
	parameter HAS_L2 = 0,
	parameter L2_WAYS = 16,
	parameter L2_SET_W = 8
`endif
	, parameter [31:0] DC_SCL_TIMEOUT_CYCLES = (GCLK_HZ >= 32'd150000000) ? 32'd5000000 : 32'd2500000,
	parameter HAS_BOOT_DISP = 0,
	parameter [31:0] BOOT_DISP_FORMAT = 32'd0,
	parameter [31:0] BOOT_DISP_WIDTH = 32'd0,
	parameter [31:0] BOOT_DISP_HEIGHT = 32'd0,
	parameter [31:0] BOOT_DISP_STRIDE = 32'd0,
	parameter [31:0] BOOT_DISP_FB_OFFSET_LO = 32'd0,
	parameter [31:0] BOOT_DISP_FB_OFFSET_HI = 32'd0
) (
	input wire clk,
	input wire rst_n,
	output wire irq,
	input wire mem_ready,
	/* MEM WINDOW_CTRL.ENABLE (GHCI §11.1): the board's local window path answers host
	 * accesses itself while it is 0 (1 after rst_n; 0 without a window) */
	output wire win_en,

	input wire [16:0] s_awaddr,
	input wire [S_ID_W-1:0] s_awid,
	input wire s_awvalid,
	output wire s_awready,
	input wire [63:0] s_wdata,
	input wire [7:0] s_wstrb,
	input wire s_wlast,
	input wire s_wvalid,
	output wire s_wready,
	output wire [S_ID_W-1:0] s_bid,
	output wire [1:0] s_bresp,
	output wire s_bvalid,
	input wire s_bready,
	input wire [16:0] s_araddr,
	input wire [S_ID_W-1:0] s_arid,
	input wire [S_LEN_W-1:0] s_arlen,
	input wire s_arvalid,
	output wire s_arready,
	output wire [63:0] s_rdata,
	output wire [S_ID_W-1:0] s_rid,
	output wire [1:0] s_rresp,
	output wire s_rlast,
	output wire s_rvalid,
	input wire s_rready,

	output wire m_awid,
	output wire [63:0] m_awaddr,
	output wire [7:0] m_awlen,
	output wire [2:0] m_awsize,
	output wire [1:0] m_awburst,
	output wire [3:0] m_awcache,
	output wire [2:0] m_awprot,
	output wire m_awvalid,
	input wire m_awready,
	output wire [DATA_W-1:0] m_wdata,
	output wire [DATA_W/8-1:0] m_wstrb,
	output wire m_wlast,
	output wire m_wvalid,
	input wire m_wready,
	input wire m_bid,
	input wire [1:0] m_bresp,
	input wire m_bvalid,
	output wire m_bready,
	output wire m_arid,
	output wire [63:0] m_araddr,
	output wire [7:0] m_arlen,
	output wire [2:0] m_arsize,
	output wire [1:0] m_arburst,
	output wire [3:0] m_arcache,
	output wire [2:0] m_arprot,
	output wire m_arvalid,
	input wire m_arready,
	input wire m_rid,
	input wire [DATA_W-1:0] m_rdata,
	input wire [1:0] m_rresp,
	input wire m_rlast,
	input wire m_rvalid,
	output wire m_rready,

	/*
	 * What lives next to the GPU (the KC705's DC): the register
	 * bus for the window above 0x10000 (the other module returns 0 outside
	 * its registers; the read data is ORed), one MC client (EXT_CLIENT) and
	 * the display's vsync pulse.
	 */
	output wire xr_wr,
	output wire [16:0] xr_waddr,
	output wire [31:0] xr_wdata,
	output wire [3:0] xr_wstrb,
	output wire xr_rd,
	output wire [16:0] xr_raddr,
	input wire [31:0] xr_rdata,
	input wire x_req_valid,
	output wire x_req_ready,
	input wire x_req_write,
	input wire [31-LINE_SHIFT:0] x_req_line,
	input wire [LINE_BYTES-1:0] x_req_be,
	input wire [LINE_BYTES*8-1:0] x_req_wdata,
	input wire [7:0] x_req_tag,
	output wire x_rsp_valid,
	output wire x_rsp_write,
	output wire [7:0] x_rsp_tag,
	output wire [LINE_BYTES*8-1:0] x_rsp_rdata,
	output wire x_rsp_error,
	input wire x_vsync,
	/* The second register-bus master (HAS_JTAG): served when the AXI slave is idle. */
	input wire j_wr,
	input wire [16:0] j_waddr,
	input wire [31:0] j_wdata,
	input wire [3:0] j_wstrb,
	input wire j_rd,
	input wire [16:0] j_raddr,
	output wire [31:0] j_rdata,
	output wire j_busy,
	/* The display controller(s) (HAS_DISP, NUM_DC = 1..7): pixel clock(s) and reset(s),
	 * clock choice, video outputs (pclk) and I2C pins (open drain). */
	input wire [NUM_DC-1:0] pclk,
	input wire [NUM_DC-1:0] prst_n,
	output wire [NUM_DC-1:0] pclk_sel,
	output wire [NUM_DC*30-1:0] tmds,
	output wire [NUM_DC*24-1:0] px_rgb,
	output wire [NUM_DC-1:0] px_de,
	output wire [NUM_DC-1:0] px_hs,
	output wire [NUM_DC-1:0] px_vs,
	output wire [NUM_DC-1:0] scl_t,
	input wire [NUM_DC-1:0] scl_i,
	output wire [NUM_DC-1:0] sda_t,
	input wire [NUM_DC-1:0] sda_i
);
	wire [3:0] active_mmu_session;	/* forward-declared: the fabric and x_fault_tag connections below use it before the MMU block assigns it */
	/*
	 * MC clients: 0 CP, 1 BLT, then the present blocks in this order: CPU,
	 * VF, TU, ROP, the atomic unit (with SUs, unless there is one STC), EXT,
	 * and two per SU.
	 */
	localparam SU_NOC_ACTIVE = (NSU > 0) && ((USE_NOC_FABRIC != 0) || (NSU > 2));
`ifdef CFG_HAS_STG
	localparam USE_STC = 1;
`else
	localparam USE_STC = (NSU == 1) && !SU_NOC_ACTIVE;
`endif
	/* One STC sends its atomics on its D$ port and the MC performs them. */
	localparam HAS_ATOM = (NSU > 0 && !USE_STC) ? 1 : 0;
	/* Vulkan 1.0 core rendering (CAPS[30] and the FMT capability): every graphics block and
	 * Vulkan's 64 varying components (the KC705's shape). */
	localparam CORE1 = HAS_VF != 0 && HAS_RX != 0 && HAS_ROP != 0 && HAS_TU != 0 && NSU != 0 &&
		SU_VARY_WORDS >= 64;
	localparam C_CPU = 2;
	/* RESIDENT_WARPS: the warps the shader units run at once. */
	localparam [31:0] CP_RESIDENT_WARPS = NSU * SU_NWARPS;
	/* RESIDENT_WARPS[23:16]: the general registers of a lane. */
	localparam [31:0] CP_NREGS = NSU != 0 ? SU_NREGS : 0;
	localparam C_VF = C_CPU + (HAS_CPU != 0 ? 1 : 0);
	localparam C_TU = C_VF + (HAS_VF != 0 ? 1 : 0);
	localparam C_ROP = C_TU + (HAS_TU != 0 ? 1 : 0);
	localparam C_ATOM = C_ROP + (HAS_ROP != 0 ? 1 : 0);
	localparam C_MMU = C_ATOM + HAS_ATOM;
	localparam C_EXT = C_MMU + (HAS_HW_WALKER != 0 ? 1 : 0);
	localparam C_DC = C_EXT;	/* the DC takes the outside client's place (HAS_DISP) */
	localparam [7:0] C_DC8 = C_DC;
	localparam HAS_EXT = EXT_CLIENT != 0 || HAS_DISP != 0;
	localparam C_SU = C_EXT + (HAS_EXT ? 1 : 0);	/* SU/trunk base MC client index */
`ifdef CFG_HAS_GPC
	localparam integer GPC_NGPC = `ifdef CFG_NGPC `CFG_NGPC `else 2 `endif;
	localparam integer GPC_W = (GPC_NGPC <= 2) ? 1 : ((GPC_NGPC <= 4) ? 2 : 3);
	localparam SU_TRUNKS = (NSU == 0) ? 0 : (3 * GPC_NGPC);
`elsif CFG_HAS_STG
	localparam SU_TRUNKS = (NSU == 0) ? 0 : 1;
`else
	localparam SU_TRUNKS = (NSU == 0) ? 0 :
	                       (!SU_NOC_ACTIVE ? (2 * NSU) :
	                       ((NSU >= 128) ? 8 : ((NSU >= 16) ? 4 : ((NSU >= 8) ? 2 : 1))));
`endif
	localparam ATOM_PORTS = (NSU == 0 || SU_NOC_ACTIVE) ? 1 : NSU;
	localparam SU_STAT_PORTS = (NSU == 0 || SU_NOC_ACTIVE) ? 1 : NSU;
	localparam NCLIENT = C_SU + SU_TRUNKS;
	/*
	 * With one STC the VF and the ROP of the FPC share one port of the MC
	 * (atg_fpc_port).  The MC's ports are the clients without the ROP: port p
	 * is client port_client(p), and port_mask moves a client mask to the ports.
	 * The client numbers elsewhere do not change.
	 */
	/* In 1-STC builds without an STG, VF and ROP use separate NoC/MC ports (FPC_PORT = 0). */
	localparam FPC_PORT = 0;
	localparam NPORT = NCLIENT - FPC_PORT;
	function integer port_client;
		input integer p;
		begin
			port_client = (FPC_PORT != 0 && p >= C_ROP) ? p + 1 : p;
		end
	endfunction
	function [NPORT-1:0] port_mask;
		input [NCLIENT-1:0] m;
		integer p;
		begin
			for (p = 0; p < NPORT; p = p + 1)
				port_mask[p] = m[port_client(p)];
		end
	endfunction
	localparam [NCLIENT-1:0] HIGH = {{(NCLIENT-1){1'b0}}, 1'b1} |
		({{(NCLIENT-1){1'b0}}, HAS_EXT} << C_EXT);
	localparam UNIT_ADDR_W = (HAS_HW_WALKER != 0) ? VA_BITS : ((PA_BITS < 32) ? 32 : PA_BITS);
	localparam MC_ADDR_W = PA_BITS;
	localparam UNIT_LA_W = UNIT_ADDR_W - LINE_SHIFT;
	localparam MC_LA_W = MC_ADDR_W - LINE_SHIFT;
	localparam LA_W = MC_LA_W;
	localparam LINE_BITS = LINE_BYTES * 8;
	localparam [63:0] P_LOCAL_BASE_64 = {32'd0, LOCAL_BASE};
	localparam [63:0] P_LOCAL_BYTES_64 = {32'd0, LOCAL_BYTES};
	wire unused_addr_params = &{1'b0, VA_BITS[15:0], PA_BITS[15:0]};

	/* The register bus. */
	wire reg_wr;
	wire [16:0] reg_waddr;
	wire [31:0] reg_wdata;
	wire [3:0] reg_wstrb;
	wire reg_rd;
	wire [16:0] reg_raddr;
	wire [31:0] reg_rdata_c;
	reg  [31:0] reg_rdata_q;
	wire [31:0] reg_rdata = reg_rdata_q;
	wire [31:0] cp_reg_rdata;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			reg_rdata_q <= 32'd0;
		else
			reg_rdata_q <= reg_rdata_c;
	end

	/* The AXI slave's bus (a_*) and the JTAG master (j_*, HAS_JTAG) share it. */
	wire a_reg_wr, a_reg_rd;
	wire [16:0] a_reg_waddr, a_reg_raddr;
	wire [31:0] a_reg_wdata;
	wire [3:0] a_reg_wstrb;

`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) wire rst_top_high;
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b01)) u_rst_top (.I0(rst_n), .O(rst_top_high));

	(* keep = "true", dont_touch = "true" *) wire a_busy;
	(* dont_touch = "true" *) LUT2 #(.INIT(4'hE)) u_abusy (.I0(a_reg_wr), .I1(a_reg_rd), .O(a_busy));
	wire j_go = HAS_JTAG != 0 && !a_busy;

	(* keep = "true", dont_touch = "true" *) wire [4:0] a_busy_b;
	genvar gab;
	generate
		for (gab = 0; gab < 5; gab = gab + 1) begin : g_abusy_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_abb (.I0(a_busy), .O(a_busy_b[gab]));
		end
	endgenerate

	(* dont_touch = "true" *) reg [4:0] reg_wr_q;
	(* dont_touch = "true" *) reg [16:0] reg_waddr_cp, reg_waddr_xr;
	(* dont_touch = "true" *) reg [31:0] reg_wdata_cp, reg_wdata_xr;
	(* dont_touch = "true" *) reg [3:0] reg_wstrb_cp, reg_wstrb_xr;

	wire reg_wr_d = a_reg_wr || (j_go && j_wr);
	wire [16:0] reg_waddr_d = a_busy_b[0] ? a_reg_waddr : j_waddr;
	wire [31:0] reg_wdata_d = {
		a_busy_b[2] ? a_reg_wdata[31:16] : j_wdata[31:16],
		a_busy_b[1] ? a_reg_wdata[15:0]  : j_wdata[15:0]
	};
	wire [3:0] reg_wstrb_d = a_busy_b[3] ? a_reg_wstrb : j_wstrb;
	wire reg_rd_d = a_reg_rd || (j_go && j_rd);
	wire [16:0] reg_raddr_d = a_busy_b[4] ? a_reg_raddr : j_raddr;

	always @(posedge clk or posedge rst_top_high) begin
		if (rst_top_high) begin
			reg_wr_q <= 5'd0;
			reg_waddr_cp <= 17'd0;
			reg_waddr_xr <= 17'd0;
			reg_wdata_cp <= 32'd0;
			reg_wdata_xr <= 32'd0;
			reg_wstrb_cp <= 4'd0;
			reg_wstrb_xr <= 4'd0;
		end else begin
			reg_wr_q <= {5{reg_wr_d}};
			reg_waddr_cp <= reg_waddr_d;
			reg_waddr_xr <= reg_waddr_d;
			reg_wdata_cp <= reg_wdata_d;
			reg_wdata_xr <= reg_wdata_d;
			reg_wstrb_cp <= reg_wstrb_d;
			reg_wstrb_xr <= reg_wstrb_d;
		end
	end

	assign reg_wr = reg_wr_q[0];
	assign reg_waddr = reg_waddr_cp;
	assign reg_wdata = reg_wdata_cp;
	assign reg_wstrb = reg_wstrb_cp;
	assign reg_rd = reg_rd_d;
	assign reg_raddr = reg_raddr_d;
	assign j_rdata = reg_rdata;
	assign j_busy = a_busy;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire rst_top_high = !rst_n;

	wire a_busy;
	assign a_busy = a_reg_wr || a_reg_rd;
	wire j_go = HAS_JTAG != 0 && !a_busy;

	wire [4:0] a_busy_b;
	genvar gab;
	generate
		for (gab = 0; gab < 5; gab = gab + 1) begin : g_abusy_buf
			assign a_busy_b[gab] = a_busy;
		end
	endgenerate

	reg [4:0] reg_wr_q;
	reg [16:0] reg_waddr_cp, reg_waddr_xr;
	reg [31:0] reg_wdata_cp, reg_wdata_xr;
	reg [3:0] reg_wstrb_cp, reg_wstrb_xr;

	wire reg_wr_d = a_reg_wr || (j_go && j_wr);
	wire [16:0] reg_waddr_d = a_busy_b[0] ? a_reg_waddr : j_waddr;
	wire [31:0] reg_wdata_d = {
		a_busy_b[2] ? a_reg_wdata[31:16] : j_wdata[31:16],
		a_busy_b[1] ? a_reg_wdata[15:0]  : j_wdata[15:0]
	};
	wire [3:0] reg_wstrb_d = a_busy_b[3] ? a_reg_wstrb : j_wstrb;
	wire reg_rd_d = a_reg_rd || (j_go && j_rd);
	wire [16:0] reg_raddr_d = a_busy_b[4] ? a_reg_raddr : j_raddr;

	always @(posedge clk or posedge rst_top_high) begin
		if (rst_top_high) begin
			reg_wr_q <= 5'd0;
			reg_waddr_cp <= 17'd0;
			reg_waddr_xr <= 17'd0;
			reg_wdata_cp <= 32'd0;
			reg_wdata_xr <= 32'd0;
			reg_wstrb_cp <= 4'd0;
			reg_wstrb_xr <= 4'd0;
		end else begin
			reg_wr_q <= {5{reg_wr_d}};
			reg_waddr_cp <= reg_waddr_d;
			reg_waddr_xr <= reg_waddr_d;
			reg_wdata_cp <= reg_wdata_d;
			reg_wdata_xr <= reg_wdata_d;
			reg_wstrb_cp <= reg_wstrb_d;
			reg_wstrb_xr <= reg_wstrb_d;
		end
	end

	assign reg_wr = reg_wr_q[0];
	assign reg_waddr = reg_waddr_cp;
	assign reg_wdata = reg_wdata_cp;
	assign reg_wstrb = reg_wstrb_cp;
	assign reg_rd = reg_rd_d;
	assign reg_raddr = reg_raddr_d;
	assign j_rdata = reg_rdata;
	assign j_busy = a_busy;
`else
	wire a_busy = a_reg_wr || a_reg_rd;
	wire j_go_wr = (HAS_JTAG != 0) && !a_reg_wr;
	wire j_go_rd = (HAS_JTAG != 0) && !a_reg_rd;
	assign reg_wr    = a_reg_wr || (j_go_wr && j_wr);
	assign reg_waddr = a_reg_wr ? a_reg_waddr : j_waddr;
	assign reg_wdata = a_reg_wr ? a_reg_wdata : j_wdata;
	assign reg_wstrb = a_reg_wr ? a_reg_wstrb : j_wstrb;
	assign reg_rd    = a_reg_rd || (j_go_rd && j_rd);
	assign reg_raddr = a_reg_rd ? a_reg_raddr : j_raddr;
	assign j_rdata   = reg_rdata;
	assign j_busy    = a_busy;
`endif

	/* The DC(s) (HAS_DISP, NUM_DC=1..7) and the CP's atg_cp_disp: register bus, flips and events. */
	wire [NUM_DC-1:0] dc_vsync, dc_ev_error, dc_ev_hotplug, dc_idle, dc_irq_display;
	wire [NUM_DC*3-1:0] dc_ev_packed;
	wire [NUM_DC-1:0] cp_dc_d_we;
	wire [5:0] cp_dc_d_idx;
	wire [31:0] cp_dc_d_wdata, cp_dc_d_wmask;
	reg [NUM_DC-1:0] dc_d_we;
	reg [5:0] dc_d_idx;
	reg [31:0] dc_d_wdata, dc_d_wmask;
	wire [NUM_DC-1:0] cp_dc_flip_valid;
	wire cp_dc_flip_plane;
	wire [31:0] cp_dc_flip_base;
	reg [NUM_DC-1:0] dc_flip_valid;
	reg dc_flip_plane;
	reg [31:0] dc_flip_base;
	wire [5:0] dc_d_ridx;
	wire [NUM_DC*32-1:0] dc_d_rdata, dc_frame_count;
	wire [NUM_DC*2-1:0] dc_taken, dc_taken_cancel, dc_pending, dc_err;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			dc_d_we       <= {NUM_DC{1'b0}};
			dc_d_idx      <= 6'd0;
			dc_d_wdata    <= 32'd0;
			dc_d_wmask    <= 32'd0;
			dc_flip_valid <= {NUM_DC{1'b0}};
			dc_flip_plane <= 1'b0;
			dc_flip_base  <= 32'd0;
		end else begin
			dc_d_we       <= cp_dc_d_we;
			dc_d_idx      <= cp_dc_d_idx;
			dc_d_wdata    <= cp_dc_d_wdata;
			dc_d_wmask    <= cp_dc_d_wmask;
			dc_flip_valid <= cp_dc_flip_valid;
			dc_flip_plane <= cp_dc_flip_plane;
			dc_flip_base  <= cp_dc_flip_base;
		end
	end

	wire [NUM_DC*2-1:0] cp_seen_dc_pending;
	wire [NUM_DC-1:0] cp_seen_dc_idle;
	genvar gdc_p;
	generate
		for (gdc_p = 0; gdc_p < NUM_DC; gdc_p = gdc_p + 1) begin : g_dc_pipe_seen
			assign cp_seen_dc_pending[gdc_p*2 +: 2] = dc_pending[gdc_p*2 +: 2] |
				(dc_flip_valid[gdc_p] ? (dc_flip_plane ? 2'b10 : 2'b01) : 2'b00);
			assign cp_seen_dc_idle[gdc_p] = dc_idle[gdc_p] && !dc_d_we[gdc_p] && !dc_flip_valid[gdc_p];
			assign dc_ev_packed[gdc_p*3 +: 3] = {dc_ev_hotplug[gdc_p], dc_ev_error[gdc_p], dc_vsync[gdc_p]};
		end
	endgenerate
`ifdef SYNTH_KINTEX7
	assign reg_rdata_c = cp_reg_rdata | xr_rdata;
	assign xr_wr = reg_wr_q[1];
	assign xr_waddr = reg_waddr_xr;
	assign xr_wdata = reg_wdata_xr;
	assign xr_wstrb = reg_wstrb_xr;
	assign xr_rd = reg_rd_d;
	assign xr_raddr = reg_raddr_d;
`elsif SYNTH_KINTEX_ULTRASCALE
	assign reg_rdata_c = cp_reg_rdata | xr_rdata;
	assign xr_wr = reg_wr_q[1];
	assign xr_waddr = reg_waddr_xr;
	assign xr_wdata = reg_wdata_xr;
	assign xr_wstrb = reg_wstrb_xr;
	assign xr_rd = reg_rd_d;
	assign xr_raddr = reg_raddr_d;
`else
	assign reg_rdata_c = cp_reg_rdata | xr_rdata;
	assign xr_wr = reg_wr;
	assign xr_waddr = reg_waddr;
	assign xr_wdata = reg_wdata;
	assign xr_wstrb = reg_wstrb;
	assign xr_rd = reg_rd;
	assign xr_raddr = reg_raddr;
`endif

	am_axi_regs #(.ADDR_BITS(17), .ID_W(S_ID_W), .LEN_W(S_LEN_W), .DIRECT_RDATA_LO(1)) regs (
		.clk(clk),
		.rst_n(rst_n),
		.s_awaddr(s_awaddr),
		.s_awid(s_awid),
		.s_awvalid(s_awvalid),
		.s_awready(s_awready),
		.s_wdata(s_wdata),
		.s_wstrb(s_wstrb),
		.s_wlast(s_wlast),
		.s_wvalid(s_wvalid),
		.s_wready(s_wready),
		.s_bid(s_bid),
		.s_bresp(s_bresp),
		.s_bvalid(s_bvalid),
		.s_bready(s_bready),
		.s_araddr(s_araddr),
		.s_arid(s_arid),
		.s_arlen(s_arlen),
		.s_arvalid(s_arvalid),
		.s_arready(s_arready),
		.s_rdata(s_rdata),
		.s_rid(s_rid),
		.s_rresp(s_rresp),
		.s_rlast(s_rlast),
		.s_rvalid(s_rvalid),
		.s_rready(s_rready),
		.reg_wr(a_reg_wr),
		.reg_waddr(a_reg_waddr),
		.reg_wdata(a_reg_wdata),
		.reg_wstrb(a_reg_wstrb),
		.reg_rd(a_reg_rd),
		.reg_raddr(a_reg_raddr),
		.reg_rdata(reg_rdata)
	);

	/* The CP's controls. */
	wire core_rst_n;
	wire mc_quiesce;
	wire mc_flush;
	wire [3:0] mc_flush_rep;
	wire l2_flush;
	wire l2_flush_done;
	wire l2_idle;
	wire cp_rop_wait;
	wire [MC_ADDR_W-1:0] aperture_base;
	wire [MC_ADDR_W-1:0] aperture_limit;
	wire mc_idle;
`ifdef SYNTH_KINTEX_ULTRASCALE
	reg mc_idle_regs_r;
	always @(posedge clk or negedge core_rst_n) begin
		if (!core_rst_n)
			mc_idle_regs_r <= 1'b1;
		else
			mc_idle_regs_r <= mc_idle;
	end
	wire mc_idle_regs = mc_idle_regs_r;
`else
	wire mc_idle_regs = mc_idle;
`endif
	wire mc_fault;
	wire [7:0] mc_fault_client;
	wire [MC_ADDR_W-1:0] mc_fault_addr;
	wire mc_fault_write;
	/*
	 * The MC's clients whose requests unit_idle counts: all but the CP's
	 * (ring, fences, debug port) and the outside client (the DC).
	 */
	localparam [NCLIENT-1:0] MC_UNITS = ~({{(NCLIENT-1){1'b0}}, 1'b1} |
		(HAS_EXT ? {{(NCLIENT-1){1'b0}}, 1'b1} << C_EXT : {NCLIENT{1'b0}}));
	wire mc_unit_idle;
	/* The MC clients that report their own AXI errors: the CP, the BLT and the DC. */
	localparam [NCLIENT-1:0] AXE_SELF = {{(NCLIENT-1){1'b0}}, 1'b1} |
		(HAS_BLT != 0 ? {{(NCLIENT-1){1'b0}}, 1'b1} << 1 : {NCLIENT{1'b0}}) |
		(HAS_DISP != 0 ? {{(NCLIENT-1){1'b0}}, 1'b1} << C_DC : {NCLIENT{1'b0}});
	/* Session protection (UMA-only per atg3.md §4.2) and GHCI 1.1 derived features (§2.5). */
	localparam GHCI_MINOR = ((ENABLE_EDS != 0) && (ENABLE_DISPATCH_BASE != 0) &&
		(ENABLE_TEXEL_BUFFER != 0) && ((MS4 == 0) || (ENABLE_DS_RESOLVE != 0)) &&
		(ENABLE_OPT_STORAGE_IMAGE != 0) && (ENABLE_SEPARATE_DS_LAYOUTS != 0)) ? 1 : 0;
	localparam PROT = 0;
	localparam PMEM = (ENABLE_PROTECTED_MEMORY != 0) && (HAS_HW_WALKER != 0) && (LOCAL_BYTES != 32'd0) && (GHCI_MINOR != 0);
	localparam HAS_ASTC_EFF = (ENABLE_ASTC != 0) && (HAS_TU != 0) && (HAS_FFILT != 0) && (GHCI_MINOR != 0);
	localparam HAS_ASTC_HDR_EFF = (ENABLE_ASTC_HDR != 0) && HAS_ASTC_EFF;
	localparam HAS_YCBCR_EFF = (ENABLE_SAMPLER_YCBCR != 0) && (HAS_TU != 0) && (GHCI_MINOR != 0);
	localparam [NCLIENT-1:0] RMW = HAS_ATOM != 0 ? {{(NCLIENT-1){1'b0}}, 1'b1} << C_ATOM :
		{NCLIENT{1'b0}};
	wire mc_fault_prot, mc_fault_mem, mc_chk_idle, mc_inv_pending, mc_bus_stall;
	wire [5:0] mc_fault_slot;
	wire [7:0] mc_fault_tag;
	wire [7:0] mc_fault_req_tag;
	wire [15:0] prot_fault_session_id, prot_unit_session_id;
	wire [15:0] ctl_mmu_fault_sess_id, mmu_active_sess_id;
	wire [15:0] mmu_sess_protected;
	wire mmu_u_ok, mmu_scrub, mmu_sw_inv;
	wire [NCLIENT-1:0] c_req_chk, c_req_tbl;
	wire [NCLIENT*6-1:0] c_req_slot;
	wire [MC_ADDR_W-1:0] prot_tbase;
	wire [31:0] prot_inv_n;
	wire [MC_ADDR_W-13:0] prot_inv_g;
	wire prot_inv_valid, prot_gw_valid;
	wire [PROT_GIDX_W-1:0] prot_gw_idx;
	wire [73:0] prot_gw_data;
	wire [5:0] prot_unit;
	wire prot_sw_inv;
	wire cp_req_chk, cpu_req_chk, cpu_req_tbl;
	wire cp_req_nocache, cp_req_prot;
	wire cpu_req_nocache, cpu_req_prot, cpu_req_virt, cpu_wdt_hold_fw, cpu_fw_prot_zero_done;
	wire [3:0] cpu_req_session;
	wire disp_prot_chk_valid, disp_prot_chk_ready, disp_prot_chk_hit;
	wire [MC_ADDR_W-1:0] disp_prot_chk_pa;
	wire sess_abort;
	wire [5:0] cp_req_slot, cpu_req_slot;
	wire st_we;
	wire [9:0] st_idx;
	/* The blocks but the TU see STATE[0..511] (0x200-0x2FF is the TU's). */
	wire ust_we = st_we && !st_idx[9];
	wire [8:0] ust_idx = st_idx[8:0];
	wire [31:0] st_wdata;
	wire blt_kick;
	wire blt_busy;
	wire blt_busy_cp, vf_busy_cp, rx_busy_cp, tu_busy_cp, rop_busy_cp, su_busy_cp;
	wire blt_done;
	wire blt_error;
	wire [3:0] blt_error_kind;

	/* The AMB: one request port per client, the responses shared. */
	wire [NCLIENT-1:0] c_req_valid;
	wire [NCLIENT-1:0] c_req_ready;
	wire [NCLIENT-1:0] c_req_write;
	wire [NCLIENT*LA_W-1:0] c_req_line;
	wire [NCLIENT*LINE_BYTES-1:0] c_req_be;
	wire [NCLIENT*LINE_BITS-1:0] c_req_wdata;
	wire [NCLIENT*8-1:0] c_req_tag;
	wire [NCLIENT*4-1:0] c_req_session;
	wire [NCLIENT*2-1:0] c_req_exec_type;
	wire [NCLIENT-1:0] c_req_nocache;
	wire [NCLIENT-1:0] c_req_prot;
	wire [NCLIENT-1:0] c_req_virt;
	wire [NCLIENT-1:0] rsp_valid;
	wire [NCLIENT-1:0] rsp_write_v;
	wire [NCLIENT*8-1:0] rsp_tag_v;
	wire [NCLIENT*LINE_BITS-1:0] rsp_rdata_v;
	wire [NCLIENT-1:0] rsp_error_v;
	wire [NCLIENT-1:0] rsp_nocache;

	/* Upstream GPU-unit AMB ports (before optional atg_mmu_bridge) */
	wire [NCLIENT-1:0] u_req_valid;
	wire [NCLIENT-1:0] u_req_ready;
	wire [NCLIENT-1:0] u_req_write;
	wire [NCLIENT-1:0] u_req_exec;
	wire [NCLIENT*UNIT_LA_W-1:0] u_req_line;
	wire [NCLIENT*LINE_BYTES-1:0] u_req_be;
	wire [NCLIENT*LINE_BITS-1:0] u_req_wdata;
	wire [NCLIENT*8-1:0] u_req_tag;
	wire [NCLIENT-1:0] u_req_chk, u_req_tbl;
	wire [NCLIENT*6-1:0] u_req_slot;
	wire [NCLIENT-1:0] u_rsp_valid;
	wire [NCLIENT-1:0] u_rsp_write;
	wire [NCLIENT*8-1:0] u_rsp_tag;
	wire [NCLIENT*LINE_BITS-1:0] u_rsp_rdata;
	wire [NCLIENT-1:0] u_rsp_error;
	wire [NCLIENT-1:0] u_rsp_nocache;

	/* Hardware MMU & per-client VA->PA bridge signals (HAS_HW_WALKER=1) */
	localparam MMU_BLT  = 0;
	localparam MMU_VF   = (HAS_BLT != 0) ? 1 : 0;
	localparam MMU_TU   = MMU_VF + ((HAS_VF != 0) ? 1 : 0);
	localparam MMU_ROP  = MMU_TU + ((HAS_TU != 0) ? 1 : 0);
	localparam MMU_ATOM = MMU_ROP + ((HAS_ROP != 0) ? 1 : 0);
	localparam MMU_SU   = MMU_ATOM + ((HAS_ATOM != 0) ? 1 : 0);
	localparam MMU_NCLIENTS_RAW = MMU_SU + SU_TRUNKS;
	localparam MMU_NCLIENTS = (MMU_NCLIENTS_RAW > 0) ? MMU_NCLIENTS_RAW : 1;
	localparam MMU_FC_W = (MMU_NCLIENTS > 8) ? 4 : 3;

	wire [3:0] cp_active_session;
	wire [31:0] mmu_sb_rdata;
	wire [31:0] mmu_hcr_rdata;
	wire ctl_mmu_fault;
	wire ctl_mmu_fault_write;
	wire [3:0] ctl_mmu_fault_kind, ctl_mmu_fault_session;
	wire [7:0] ctl_mmu_fault_client;
	wire [VA_BITS-1:0] ctl_mmu_fault_addr;
	wire mmu_walk_req_valid, mmu_walk_req_ready, mmu_walk_rsp_valid, mmu_walk_rsp_error;
	wire [PA_BITS-1:0] mmu_walk_req_addr;
	wire [63:0] mmu_walk_rsp_data;
	wire tlb_mmu_req_valid, tlb_mmu_req_ready, tlb_mmu_req_perm_viol;
	wire [3:0] tlb_mmu_req_session;
	wire [VA_BITS-1:0] tlb_mmu_req_va;
	wire [1:0] tlb_mmu_req_type;
	wire [7:0] tlb_mmu_req_client;
	wire tlb_mmu_rsp_valid, tlb_mmu_rsp_coherent, tlb_mmu_rsp_fault;
	wire [PA_BITS-13:0] tlb_mmu_rsp_ppn;
	wire [5:0] tlb_mmu_rsp_flags;
	wire tlb_flush_valid, tlb_flush_all, tlb_flush_done;
	wire [3:0] tlb_flush_session;
	wire any_brg_inflight;
	wire effective_mc_unit_idle = mc_unit_idle && !any_brg_inflight;
	reg effective_mc_unit_idle_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			effective_mc_unit_idle_r <= 1'b1;
		else
			effective_mc_unit_idle_r <= effective_mc_unit_idle;
	end

	/* The CP's links to the blocks of design §7.6. */
	wire draw_kick, cs_kick, cs_mesh, lc_kick, raw_kick;
	wire [3:0] inv, cp_inv;
	wire hcr_we;
	wire [9:0] hcr_widx, hcr_ridx;
	wire [31:0] hcr_wdata, hcr_wmask;
	wire [7:0] v_tag;
	wire [31:0] diag_pipe_fsm;
	wire [3:0] blt_fsm, mc_fsm, vf_fsm, rx_fsm, rop_fsm;
	wire cp_idle;
	wire [39:0] occ_count;	/* atg_rop's occlusion counter, for QUERY */
	wire occ_clear, cp_occ_clear;
	/* The sequencer's µop and the CPU's window, for atg_cp_prot. */
	wire [6:0] u_side;
	wire u_fw, u_ok, u_active, f_chk;
	wire prot_kick_ok;	/* KICK: the units are session 0's */
	wire [7:0] prot_wdt_tag;	/* a watchdog fault's job tag */
	wire prot_any_open;
	wire [1:0] u_req;
	wire [7:0] u_tag;
	wire [5:0] f_slot, v_slot;
	wire sb_we, sb_re;
	wire [5:0] sb_idx;
	wire [31:0] sb_wdata, prot_sb_rdata, prot_hcr_rdata;
	wire cp_fault_session_clear;
	wire [7:0] cp_fault_session_tag;

	assign inv = cp_inv | {4{prot_sw_inv || mmu_sw_inv}};
	assign occ_clear = cp_occ_clear || prot_sw_inv || mmu_sw_inv;

	wire        cp_desc_bind_valid, cp_desc_bind_cs, cp_desc_bind_kind, cp_desc_inval;
	wire        tu_desc_inval = cp_desc_inval || prot_sw_inv || mmu_sw_inv;
	wire [2:0]  cp_desc_bind_set;
	wire [63:0] cp_desc_bind_va;
	wire [15:0] cp_desc_bind_size;
	atg_cp #(
		.ADDR_W(MC_ADDR_W),
		.LINE_BYTES(LINE_BYTES),
		.LINE_SHIFT(LINE_SHIFT),
		.GCLK_HZ(GCLK_HZ),
		.UNITS({1'b0, NSU != 0, HAS_TU != 0, HAS_ROP != 0, HAS_RX != 0, HAS_VF != 0,
			(HAS_BLT != 0), 1'b1}),
		.HAS_CPU(HAS_CPU),
		.CPU_IMEM_INIT(CPU_IMEM_INIT),
		.CPU_DMEM_INIT(CPU_DMEM_INIT),
		.CPU_DMEM_INIT_B0(CPU_DMEM_INIT_B0),
		.CPU_DMEM_INIT_B1(CPU_DMEM_INIT_B1),
		.CPU_DMEM_INIT_B2(CPU_DMEM_INIT_B2),
		.CPU_DMEM_INIT_B3(CPU_DMEM_INIT_B3),
		.CPU_IMEM_WORDS(CPU_IMEM_WORDS),
		.CPU_DMEM_WORDS(CPU_DMEM_WORDS),
		.HAS_DISP(HAS_DISP),
		.NUM_DC(NUM_DC),
		.DISP_PLANES(DC_HAS_CURSOR ? 2 : 1),
		.DC_HAS_I2C(DC_HAS_I2C),
		.DC_TEST_MODE(DC_TEST_MODE),
		.DC_FIXED_VGA(DC_FIXED_VGA),
		.DC_VGA_PCLK_KHZ(DC_VGA_PCLK_KHZ),
		.DC_CLIENT(C_DC8),
		.HAS_DBG(HAS_JTAG),
		.PACKED(NSU != 0 && SU_PACKED != 0),
		.SUBGROUP(NSU != 0 && SU_SUBGROUP != 0),
		.RESIDENT_WARPS(CP_RESIDENT_WARPS[15:0]),
		.NREGS(CP_NREGS[7:0]),
		.LOCAL_BASE(LOCAL_BASE),
		.LOCAL_BYTES(LOCAL_BYTES),
		.WINDOW_BYTES(WINDOW_BYTES),
		.HOST_LIMIT(HOST_LIMIT),
		.APERTURE_BASE_INIT(APERTURE_BASE_INIT),
		.APERTURE_LIMIT_INIT(APERTURE_LIMIT_INIT),
		.SUBSYSTEM_VENDOR(SUBSYSTEM_VENDOR),
		.SUBSYSTEM_DEVICE(SUBSYSTEM_DEVICE),
		.DEVICE_VERSION(DEVICE_VERSION),
		.MEM_CACHE_CFG(MEM_CACHE_CFG),
		.VA_BITS(VA_BITS),
		.PA_BITS(PA_BITS),
		.NSU(NSU),
		.SU_NPHYS(SU_NPHYS),
		.SU_PACKED(SU_PACKED),
		.SU_SUBGROUP(SU_SUBGROUP),
		.SU_LDS_KB(SU_LDS_BYTES >> 10),
		.HAS_BLT(HAS_BLT),
		.BLT_SCALE(BLT_SCALE),
		.BLT_BLEND(BLT_BLEND),
		.BLT_TILE(BLT_TILE),
		.HAS_TU(HAS_TU),
		.TU_BILINEAR(TU_BILINEAR),
		.HAS_FFILT(HAS_FFILT && (HAS_TU != 0)),
		.HAS_ROP(HAS_ROP),
		.HAS_ROP_PACK(HAS_ROP_PACK && (HAS_ROP != 0)),
		.HAS_D16(ROP_ENABLE_DEPTH16 && (HAS_ROP != 0)),
		.HAS_D24S8(ROP_ENABLE_DEPTH24_S8 && (HAS_ROP != 0)),
		.HAS_D32F(ROP_ENABLE_DEPTH32F && (HAS_ROP != 0)),
		.HAS_STENCIL(ROP_STENCIL && (HAS_ROP != 0)),
		.HAS_D32S8(ROP_ENABLE_DEPTH32F_S8 && (HAS_ROP != 0)),
		.HAS_S8(ROP_ENABLE_STENCIL8 && (HAS_ROP != 0)),
		.HAS_FBLEND(HAS_ROP_FBLEND && (HAS_ROP != 0)),
		.HAS_VF(HAS_VF),
		.HAS_RX(HAS_RX),
		.HAS_TEX_ARRAY(HAS_TEX_ARRAY),
		.HAS_TEX_3D_CUBE(HAS_TEX_3D_CUBE),
		.HAS_SEAMLESS_CUBE(TU_ENABLE_SEAMLESS_CUBE != 0),
		.HAS_TEX_TRILINEAR(HAS_TEX_TRILINEAR),
		.HAS_TEX_MIPMAP(HAS_TEX_MIPMAP),
		.HAS_FMT_SRGB(HAS_FMT_SRGB),
		.HAS_FMT_RGB565(HAS_FMT_RGB565),
		.HAS_MESH((HAS_VF != 0 && HAS_RX != 0 && HAS_ROP != 0) ? HAS_MESH : 0),
		.MS4((HAS_RX != 0 && HAS_ROP != 0) ? MS4 : 0),
		.CORE1(CORE1),
		.HAS_ETC(HAS_ETC && (HAS_TU != 0) && (HAS_FFILT != 0)),
		.HAS_BC(TU_ENABLE_BC && (HAS_TU != 0) && (HAS_FFILT != 0)),
		.HAS_BC6H(TU_ENABLE_BC6H && TU_ENABLE_BC && (HAS_TU != 0) && (HAS_FFILT != 0)),
		.HAS_BC7(TU_ENABLE_BC7 && TU_ENABLE_BC && (HAS_TU != 0) && (HAS_FFILT != 0)),
		.HAS_PROT(PROT),
		.PROT_SLOTS(PROT_SLOTS[7:0]),
		.PROT_GRANTS(PROT_GRANTS[15:0]),
		.HAS_INDIRECT_DRAW(HAS_INDIRECT_DRAW),
		.HAS_SECONDARY_RING(HAS_SECONDARY_RING),
		.HAS_HW_WALKER(HAS_HW_WALKER),
		.TIMESTAMP_INIT(TIMESTAMP_INIT),
		.MRT_COUNT((HAS_VF != 0 && HAS_RX != 0 && HAS_ROP != 0) ? MRT_COUNT : 4'd0),
		.C_CPU(C_CPU),
		.C_VF(C_VF),
		.C_TU(C_TU),
		.C_ROP(C_ROP),
		.C_ATOM(C_ATOM),
		.C_DC(C_DC),
		.C_SU(C_SU),
		.RX_ENABLE_CPOLY((HAS_RX != 0) ? RX_ENABLE_CPOLY : 0),
		.RX_ENABLE_POLYGON_MODE((HAS_RX != 0) ? RX_ENABLE_POLYGON_MODE : 0),
		.RX_ENABLE_EARLY_Z((HAS_RX != 0) ? RX_ENABLE_EARLY_Z : 0),
		.RX_COARSE_SCAN((HAS_RX != 0) ? RX_COARSE_SCAN : 0),
		.ROP_ENABLE_LOGICOP((HAS_ROP != 0) ? ROP_ENABLE_LOGICOP : 0),
		.ROP_DUAL_SOURCE((HAS_ROP != 0) ? ROP_DUAL_SOURCE : 0),
		.HAS_BOOT_DISP(HAS_BOOT_DISP),
		.BOOT_DISP_FORMAT(BOOT_DISP_FORMAT),
		.BOOT_DISP_WIDTH(BOOT_DISP_WIDTH),
		.BOOT_DISP_HEIGHT(BOOT_DISP_HEIGHT),
		.BOOT_DISP_STRIDE(BOOT_DISP_STRIDE),
		.BOOT_DISP_FB_OFFSET_LO(BOOT_DISP_FB_OFFSET_LO),
		.BOOT_DISP_FB_OFFSET_HI(BOOT_DISP_FB_OFFSET_HI),
		.GHCI_MINOR(GHCI_MINOR),
		.VK13_PROFILE(VK13_PROFILE),
		.MAX_VIEWPORTS(MAX_VIEWPORTS),
		.MAX_FB_LAYERS(MAX_FB_LAYERS),
		.ENABLE_EDS(ENABLE_EDS),
		.ENABLE_DISPATCH_BASE(ENABLE_DISPATCH_BASE),
		.ENABLE_TEXEL_BUFFER(ENABLE_TEXEL_BUFFER),
		.ENABLE_DS_RESOLVE(ENABLE_DS_RESOLVE),
		.ENABLE_OPT_STORAGE_IMAGE(ENABLE_OPT_STORAGE_IMAGE),
		.ENABLE_SYNC2(ENABLE_SYNC2),
		.ENABLE_DEPTH_BOUNDS(ENABLE_DEPTH_BOUNDS),
		.ENABLE_DYNAMIC_RENDERING(ENABLE_DYNAMIC_RENDERING),
		.ENABLE_SEPARATE_DS_LAYOUTS(ENABLE_SEPARATE_DS_LAYOUTS),
		.ENABLE_NON_UNIFORM_TEX_IDX(ENABLE_NON_UNIFORM_TEX_IDX),
		.ENABLE_ZERO_INIT_WG_MEM(ENABLE_ZERO_INIT_WG_MEM),
		.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT),
		.ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
		.ENABLE_SHADER_INT8(ENABLE_SHADER_INT8),
		.ENABLE_INT64_ATOMIC(ENABLE_INT64_ATOMIC),
		.ENABLE_INT_DOT_PRODUCT(ENABLE_INT_DOT_PRODUCT),
		.ENABLE_ASTC(HAS_ASTC_EFF),
		.ENABLE_ASTC_HDR(HAS_ASTC_HDR_EFF),
		.ENABLE_SAMPLER_MINMAX(ENABLE_SAMPLER_MINMAX),
		.ENABLE_MIRROR_CLAMP_TO_EDGE(ENABLE_MIRROR_CLAMP_TO_EDGE),
		.ENABLE_SAMPLER_YCBCR(HAS_YCBCR_EFF),
		.ENABLE_INLINE_UNIFORM_BLOCK(ENABLE_INLINE_UNIFORM_BLOCK),
		.ENABLE_MULTIVIEW(ENABLE_MULTIVIEW),
		.ENABLE_PROTECTED_MEMORY(PMEM),
		.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL),
		.ENABLE_DISP_PROTECTED(ENABLE_DISP_PROTECTED),
`ifdef CFG_HAS_STG
		.HAS_L2((HAS_L2 != 0) ? 1 : (NSU > 0)),
		.L2_WAYS((HAS_L2 != 0) ? L2_WAYS : 4),
		.L2_SET_W((HAS_L2 != 0) ? L2_SET_W : 6),
`else
		.HAS_L2(HAS_L2),
		.L2_WAYS(L2_WAYS),
		.L2_SET_W(L2_SET_W),
`endif
		.TU_L1_CACHE_KB(TU_L1_CACHE_KB)
	) cp (
		.clk(clk),
		.rst_n(rst_n),
		.reg_wr(reg_wr),
		.reg_waddr(reg_waddr),
		.reg_wdata(reg_wdata),
		.reg_wstrb(reg_wstrb),
		.reg_rd(reg_rd),
		.reg_raddr(reg_raddr),
		.reg_rdata(cp_reg_rdata),
		.irq(irq),
		.mem_ready(mem_ready),
		.core_rst_n(core_rst_n),
		.sess_abort(sess_abort),
		.win_en(win_en),
		.mc_quiesce(mc_quiesce),
		.mc_flush(mc_flush),
		.mc_flush_rep(mc_flush_rep),
		.l2_flush(l2_flush),
		.l2_flush_done(l2_flush_done),
		.l2_idle(l2_idle),
		.rop_wait(cp_rop_wait),
		.aperture_base(aperture_base),
		.aperture_limit(aperture_limit),
		.mc_idle(mc_idle_regs),
		.mc_bus_stall(mc_bus_stall),
		.mc_fault(mc_fault),
		.mc_fault_client(mc_fault_client),
		.mc_fault_addr(mc_fault_addr),
		.mc_fault_write(mc_fault_write),
		.mc_fault_prot(mc_fault_prot),
		.mc_fault_mem(mc_fault_mem),
		.mc_fault_tag(mc_fault_tag),
		.mc_fault_req_tag(mc_fault_req_tag),
		.mmu_fault(ctl_mmu_fault),
		.mmu_fault_write(ctl_mmu_fault_write),
		.mmu_fault_kind(ctl_mmu_fault_kind),
		.mmu_fault_client(ctl_mmu_fault_client),
		.mmu_fault_session(ctl_mmu_fault_session),
		.mmu_fault_addr(ctl_mmu_fault_addr),
		.st_we(st_we),
		.st_idx(st_idx),
		.st_wdata(st_wdata),
		.blt_kick(blt_kick),
		.blt_busy(blt_busy_cp),
		.blt_error(blt_error),
		.blt_error_kind(blt_error_kind),
		.req_valid(c_req_valid[0]),
		.req_ready(c_req_ready[0]),
		.req_write(c_req_write[0]),
		.req_line(c_req_line[0*LA_W +: LA_W]),
		.req_be(c_req_be[0*LINE_BYTES +: LINE_BYTES]),
		.req_wdata(c_req_wdata[0*LINE_BITS +: LINE_BITS]),
		.req_tag(c_req_tag[0*8 +: 8]),
		.req_chk(cp_req_chk),
		.req_slot(cp_req_slot),
		.req_nocache(cp_req_nocache),
		.req_prot(cp_req_prot),
		.req_virt(),
		.rsp_valid(rsp_valid[0]),
		.rsp_write(rsp_write_v[0]),
		.rsp_tag(rsp_tag_v[0*8 +: 8]),
		.rsp_rdata(rsp_rdata_v[0*LINE_BITS +: LINE_BITS]),
		.rsp_error(rsp_error_v[0]),
		.draw_kick(draw_kick),
		.cs_kick(cs_kick),
		.cs_mesh(cs_mesh),
		.lc_kick(lc_kick),
		.raw_kick(raw_kick),
		.inv(cp_inv),
		.busy_ext({1'b0, su_busy_cp, tu_busy_cp, rop_busy_cp, rx_busy_cp, vf_busy_cp, 1'b0, !effective_mc_unit_idle_r}),
		.vsync(HAS_DISP != 0 ? dc_vsync[0] : x_vsync),
		.x_fault({tu_dt_fault, su_fault}),
		.x_fault_kind({4'd1, su_fault_kind[3:0]}),
		.x_fault_addr(su_fault_addr),
		.x_fault_addr1(tu_dt_fault_addr),
		.x_fault_tag({((HAS_HW_WALKER != 0) ? {4'd0, active_mmu_session} : ((HAS_PROT != 0) ? prot_unit_tag : 8'd0)), ((HAS_HW_WALKER != 0) ? {4'd0, active_mmu_session} : ((HAS_PROT != 0) ? prot_unit_tag : 8'd0))}),
		.su_fault_stage(su_fault_stage),
		.x_fault_wr({1'b0, su_fault_wr}),
		.hcr_we(hcr_we),
		.hcr_widx(hcr_widx),
		.hcr_wdata(hcr_wdata),
		.hcr_wmask(hcr_wmask),
		.hcr_ridx(hcr_ridx),
		.x_rdata(prot_hcr_rdata | mmu_hcr_rdata),
		.v_tag(v_tag),
		.v_slot(v_slot),
		.u_fw(u_fw),
		.u_side(u_side),
		.u_req(u_req),
		.u_tag(u_tag),
		.u_ok(u_ok),
		.u_active(u_active),
		.wdt_tag(prot_wdt_tag),
		.sess_protected(mmu_sess_protected),
		.disp_prot_chk_valid(disp_prot_chk_valid),
		.disp_prot_chk_pa(disp_prot_chk_pa),
		.disp_prot_chk_ready(disp_prot_chk_ready),
		.disp_prot_chk_hit(disp_prot_chk_hit),
		.fault_session_clear(cp_fault_session_clear),
		.fault_session_tag(cp_fault_session_tag),
		.f_chk(f_chk),
		.f_slot(f_slot),
		.cp_idle(cp_idle),
		.prot_sess_open(prot_any_open),
		.cpu_req_valid(c_req_valid[C_CPU]),
		.cpu_req_ready(c_req_ready[C_CPU]),
		.cpu_req_write(c_req_write[C_CPU]),
		.cpu_req_line(c_req_line[C_CPU*LA_W +: LA_W]),
		.cpu_req_be(c_req_be[C_CPU*LINE_BYTES +: LINE_BYTES]),
		.cpu_req_wdata(c_req_wdata[C_CPU*LINE_BITS +: LINE_BITS]),
		.cpu_req_tag(c_req_tag[C_CPU*8 +: 8]),
		.cpu_req_chk(cpu_req_chk),
		.cpu_req_tbl(cpu_req_tbl),
		.cpu_req_slot(cpu_req_slot),
		.cpu_req_nocache(cpu_req_nocache),
		.cpu_req_prot(cpu_req_prot),
		.cpu_req_virt(cpu_req_virt),
		.cpu_req_session(cpu_req_session),
		.cpu_rsp_valid(rsp_valid[C_CPU]),
		.cpu_rsp_write(rsp_write_v[C_CPU]),
		.cpu_rsp_tag(rsp_tag_v[C_CPU*8 +: 8]),
		.cpu_rsp_rdata(rsp_rdata_v[C_CPU*LINE_BITS +: LINE_BITS]),
		.cpu_rsp_error(rsp_error_v[C_CPU]),
		.occ_count(occ_count), .occ_clear(cp_occ_clear),
		.desc_bind_valid(cp_desc_bind_valid),
		.desc_bind_cs(cp_desc_bind_cs),
		.desc_bind_kind(cp_desc_bind_kind),
		.desc_bind_set(cp_desc_bind_set),
		.desc_bind_va(cp_desc_bind_va),
		.desc_bind_size(cp_desc_bind_size),
		.desc_inval(cp_desc_inval),
		.d_we(cp_dc_d_we), .d_idx(cp_dc_d_idx), .d_wdata(cp_dc_d_wdata), .d_wmask(cp_dc_d_wmask),
		.d_ridx(dc_d_ridx), .d_rdata(dc_d_rdata), .flip_valid(cp_dc_flip_valid),
		.flip_plane(cp_dc_flip_plane), .flip_base(cp_dc_flip_base), .taken(dc_taken),
		.taken_cancel(dc_taken_cancel), .dc_pending(cp_seen_dc_pending), .dc_idle(cp_seen_dc_idle),
		.frame_count(dc_frame_count), .dc_err(dc_err),
		.dc_ev(dc_ev_packed),
		.dc_irq_display(dc_irq_display),
		.diag_pipe_fsm(diag_pipe_fsm),
		.sb_we(sb_we),
		.sb_re(sb_re),
		.sb_idx(sb_idx),
		.sb_wdata(sb_wdata),
		.sb_rdata_ext(prot_sb_rdata | mmu_sb_rdata),
		.active_session(cp_active_session),
		.active_sess_id(),
		.mc_fault_sess_id(PROT ? (mc_fault_prot ? prot_fault_session_id : prot_unit_session_id) : 16'd0),
		.mmu_fault_sess_id(ctl_mmu_fault_sess_id),
		.active_sess_id_ext(PROT ? prot_unit_session_id : ((HAS_HW_WALKER != 0) ? mmu_active_sess_id : 16'd0)),
		.submit_epoch(),
		.done_epoch(),
		.boot_caps()
	);

	generate
	if (HAS_BLT != 0) begin : g_blt
		wire        blt_st_we_u;
		wire [8:0]  blt_st_idx_u;
		wire [31:0] blt_st_wdata_u;
		wire        blt_kick_u;
		wire        blt_sess_abort_u;
		wire        blt_rst_n_u;
		atg_cp_st_pipe #(.IDX_W(9), .CTRL_W(2)) u_blt_st_pipe (
			.clk(clk), .rst_n(core_rst_n),
			.in_we(ust_we), .in_idx(ust_idx), .in_wdata(st_wdata), .in_ctrl({sess_abort, blt_kick}),
			.out_we(blt_st_we_u), .out_idx(blt_st_idx_u), .out_wdata(blt_st_wdata_u), .out_ctrl({blt_sess_abort_u, blt_kick_u}),
			.out_rst_n(blt_rst_n_u)
		);

		atg_blt #(
			.ADDR_W(UNIT_ADDR_W),
			.LINE_BYTES(LINE_BYTES),
			.LINE_SHIFT(LINE_SHIFT),
			.MS4((HAS_RX != 0 && HAS_ROP != 0) ? RX_ENABLE_MSAA : 0),
			.ENABLE_SCALE(BLT_SCALE),
			.ENABLE_BLEND(BLT_BLEND),
			.ENABLE_TILE(BLT_TILE),
			.ENABLE_DS_RESOLVE(ENABLE_DS_RESOLVE)
		) blt (
			.clk(clk),
			.rst_n(blt_rst_n_u),
			.sess_abort(blt_sess_abort_u),
			.st_we(blt_st_we_u),
			.st_idx(blt_st_idx_u),
			.st_wdata(blt_st_wdata_u),
			.kick(blt_kick_u),
			.busy(blt_busy),
			.done(blt_done),
			.error(blt_error),
			.error_kind(blt_error_kind),
			.req_valid(u_req_valid[1]),
			.req_ready(u_req_ready[1]),
			.req_write(u_req_write[1]),
			.req_line(u_req_line[1*UNIT_LA_W +: UNIT_LA_W]),
			.req_be(u_req_be[1*LINE_BYTES +: LINE_BYTES]),
			.req_wdata(u_req_wdata[1*LINE_BITS +: LINE_BITS]),
			.req_tag(u_req_tag[1*8 +: 8]),
			.rsp_valid(u_rsp_valid[1]),
			.rsp_write(u_rsp_write[1]),
			.rsp_tag(u_rsp_tag[1*8 +: 8]),
			.rsp_rdata(u_rsp_rdata[1*LINE_BITS +: LINE_BITS]),
			.rsp_error(u_rsp_error[1]),
			.fsm(blt_fsm)
		);
	end else begin : g_no_blt
		reg r_blt_err;
		always @(posedge clk or negedge core_rst_n) begin
			if (!core_rst_n)
				r_blt_err <= 1'b0;
			else
				r_blt_err <= blt_kick;
		end
		assign blt_busy = 1'b0;
		assign blt_done = 1'b0;
		assign blt_error = r_blt_err;
		assign blt_error_kind = 4'd1;	/* OPCODE error */
		assign blt_fsm = 4'd0;
		assign u_req_valid[1] = 1'b0;
		assign u_req_write[1] = 1'b0;
		assign u_req_line[1*UNIT_LA_W +: UNIT_LA_W] = {UNIT_LA_W{1'b0}};
		assign u_req_be[1*LINE_BYTES +: LINE_BYTES] = {LINE_BYTES{1'b0}};
		assign u_req_wdata[1*LINE_BITS +: LINE_BITS] = {LINE_BITS{1'b0}};
		assign u_req_tag[1*8 +: 8] = 8'd0;
	end
	endgenerate

	wire [MC_ADDR_W-1:0] mc_awaddr, mc_araddr;
	assign m_awaddr = {{(64-MC_ADDR_W){1'b0}}, mc_awaddr};
	assign m_araddr = {{(64-MC_ADDR_W){1'b0}}, mc_araddr};

	/* The MC's ports: the clients, the VF and the ROP sharing one. */
	wire [NPORT-1:0] p_req_valid, p_req_ready, p_req_write, p_req_chk, p_req_tbl;
	wire [NPORT*LA_W-1:0] p_req_line;
	wire [NPORT*LINE_BYTES-1:0] p_req_be;
	wire [NPORT*LINE_BITS-1:0] p_req_wdata;
	wire [NPORT*8-1:0] p_req_tag;
	wire [NPORT*6-1:0] p_req_slot;
	wire [NPORT*4-1:0] p_req_session;
	wire [NPORT*2-1:0] p_req_exec_type;
	wire [NPORT-1:0] p_req_nocache, p_req_prot, p_req_virt;
	wire [NPORT-1:0] p_rsp_valid, p_rsp_write, p_rsp_error, p_rsp_nocache;
	wire [NPORT*8-1:0] p_rsp_tag;
	wire [NPORT*LINE_BITS-1:0] p_rsp_rdata;
	wire [7:0] mc_fault_port;
	wire fpc_port_busy;
	/* A fault names the client: the ROP's requests carry port NPORT. */
	assign mc_fault_client = (FPC_PORT == 0) ? mc_fault_port :
		(mc_fault_port == NPORT) ? C_ROP :
		(mc_fault_port >= C_ROP && mc_fault_port < NPORT) ? mc_fault_port + 8'd1 :
		mc_fault_port;

	genvar pp;
	generate
	if (FPC_PORT != 0 && NPORT > 15) begin : g_fpc_port_numbers
		atg_error_the_FPC_port_needs_a_client_number_below_16 u_stop ();
	end
	if (FPC_PORT == 0) begin : g_no_fpc_port
		assign fpc_port_busy = 1'b0;
	end
	for (pp = 0; pp < NPORT; pp = pp + 1) begin : g_port
		localparam CC = port_client(pp);
		if (FPC_PORT != 0 && pp == C_VF) begin : g_fpc
			wire v_rsp_valid, r_rsp_valid;
			wire [7:0] fpc_rsp_tag;
			atg_fpc_port #(
				.ADDR_W(MC_ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT), .SW(16)
			) u_port (
				.clk(clk), .rst_n(core_rst_n), .busy(fpc_port_busy),
				.v_req_valid(c_req_valid[C_VF]), .v_req_ready(c_req_ready[C_VF]),
				.v_req_line(c_req_line[C_VF*LA_W +: LA_W]),
				.v_req_tag(c_req_tag[C_VF*8 +: 8]),
				.v_req_side({c_req_chk[C_VF], c_req_tbl[C_VF], c_req_slot[C_VF*6 +: 6],
					c_req_session[C_VF*4 +: 4], c_req_exec_type[C_VF*2 +: 2],
					c_req_nocache[C_VF], c_req_prot[C_VF]}),
				.v_rsp_valid(v_rsp_valid),
				.r_req_valid(c_req_valid[C_ROP]), .r_req_ready(c_req_ready[C_ROP]),
				.r_req_write(c_req_write[C_ROP]),
				.r_req_line(c_req_line[C_ROP*LA_W +: LA_W]),
				.r_req_be(c_req_be[C_ROP*LINE_BYTES +: LINE_BYTES]),
				.r_req_wdata(c_req_wdata[C_ROP*LINE_BITS +: LINE_BITS]),
				.r_req_tag(c_req_tag[C_ROP*8 +: 8]),
				.r_req_side({c_req_chk[C_ROP], c_req_tbl[C_ROP], c_req_slot[C_ROP*6 +: 6],
					c_req_session[C_ROP*4 +: 4], c_req_exec_type[C_ROP*2 +: 2],
					c_req_nocache[C_ROP], c_req_prot[C_ROP]}),
				.r_rsp_valid(r_rsp_valid), .rsp_tag(fpc_rsp_tag),
				.m_req_valid(p_req_valid[pp]), .m_req_ready(p_req_ready[pp]),
				.m_req_write(p_req_write[pp]),
				.m_req_line(p_req_line[pp*LA_W +: LA_W]),
				.m_req_be(p_req_be[pp*LINE_BYTES +: LINE_BYTES]),
				.m_req_wdata(p_req_wdata[pp*LINE_BITS +: LINE_BITS]),
				.m_req_tag(p_req_tag[pp*8 +: 8]),
				.m_req_side({p_req_chk[pp], p_req_tbl[pp], p_req_slot[pp*6 +: 6],
					p_req_session[pp*4 +: 4], p_req_exec_type[pp*2 +: 2],
					p_req_nocache[pp], p_req_prot[pp]}),
				.m_rsp_valid(p_rsp_valid[pp]), .m_rsp_tag(p_rsp_tag[pp*8 +: 8])
			);
			/* The VF never writes. */
			wire unused_v = &{1'b0, c_req_write[C_VF], c_req_be[C_VF*LINE_BYTES +: LINE_BYTES],
				c_req_wdata[C_VF*LINE_BITS +: LINE_BITS]};
			assign rsp_valid[C_VF] = v_rsp_valid;
			assign rsp_valid[C_ROP] = r_rsp_valid;
			assign rsp_write_v[C_VF] = p_rsp_write[pp];
			assign rsp_write_v[C_ROP] = p_rsp_write[pp];
			assign rsp_tag_v[C_VF*8 +: 8] = fpc_rsp_tag;
			assign rsp_tag_v[C_ROP*8 +: 8] = fpc_rsp_tag;
			assign rsp_rdata_v[C_VF*LINE_BITS +: LINE_BITS] = p_rsp_rdata[pp*LINE_BITS +: LINE_BITS];
			assign rsp_rdata_v[C_ROP*LINE_BITS +: LINE_BITS] = p_rsp_rdata[pp*LINE_BITS +: LINE_BITS];
			assign rsp_error_v[C_VF] = p_rsp_error[pp];
			assign rsp_error_v[C_ROP] = p_rsp_error[pp];
			assign rsp_nocache[C_VF] = p_rsp_nocache[pp];
			assign rsp_nocache[C_ROP] = p_rsp_nocache[pp];
		end else begin : g_client
			assign p_req_valid[pp] = c_req_valid[CC];
			assign c_req_ready[CC] = p_req_ready[pp];
			assign p_req_write[pp] = c_req_write[CC];
			assign p_req_line[pp*LA_W +: LA_W] = c_req_line[CC*LA_W +: LA_W];
			assign p_req_be[pp*LINE_BYTES +: LINE_BYTES] = c_req_be[CC*LINE_BYTES +: LINE_BYTES];
			assign p_req_wdata[pp*LINE_BITS +: LINE_BITS] = c_req_wdata[CC*LINE_BITS +: LINE_BITS];
			assign p_req_tag[pp*8 +: 8] = c_req_tag[CC*8 +: 8];
			assign p_req_chk[pp] = c_req_chk[CC];
			assign p_req_tbl[pp] = c_req_tbl[CC];
			assign p_req_slot[pp*6 +: 6] = c_req_slot[CC*6 +: 6];
			assign p_req_session[pp*4 +: 4] = c_req_session[CC*4 +: 4];
			assign p_req_exec_type[pp*2 +: 2] = c_req_exec_type[CC*2 +: 2];
			assign p_req_nocache[pp] = c_req_nocache[CC];
			assign p_req_prot[pp] = c_req_prot[CC];
			assign p_req_virt[pp] = c_req_virt[CC];
			assign rsp_valid[CC] = p_rsp_valid[pp];
			assign rsp_write_v[CC] = p_rsp_write[pp];
			assign rsp_tag_v[CC*8 +: 8] = p_rsp_tag[pp*8 +: 8];
			assign rsp_rdata_v[CC*LINE_BITS +: LINE_BITS] = p_rsp_rdata[pp*LINE_BITS +: LINE_BITS];
			assign rsp_error_v[CC] = p_rsp_error[pp];
			assign rsp_nocache[CC] = p_rsp_nocache[pp];
		end
	end
	endgenerate

	localparam FAB_HAS_ROOT = (HAS_EXT && (C_EXT - FPC_PORT) >= 0 && (C_EXT - FPC_PORT) < NPORT) ? 1 : 0;
	localparam FAB_NT = NPORT - FAB_HAS_ROOT;
	localparam FAB_TREE_L = FAB_NT > 1 ? $clog2(FAB_NT) : 0;
	localparam FAB_RW = SU_NOC_ACTIVE ? (FAB_HAS_ROOT + 6) : ((FAB_TREE_L + FAB_HAS_ROOT > 0) ? (FAB_TREE_L + FAB_HAS_ROOT) : 1);
	localparam FAB_RFW = LINE_BITS + 10 + FAB_RW + 1;

	wire fab_r_req_valid, fab_r_req_ready, fab_r_req_last;
	wire [LINE_BITS-1:0] fab_r_req_data;
	wire fab_r_rsp_valid, fab_r_rsp_ready, fab_rsp_idle;
	wire [FAB_RFW-1:0] fab_r_rsp_data;
	wire fab_s_req_valid, fab_s_req_ready, fab_s_req_last, fab_s_rsp_valid;
	wire [LINE_BITS-1:0] fab_s_req_data;
	wire [FAB_RFW-1:0] fab_s_rsp_data;
	wire [NPORT-1:0] fab_c_take, fab_c_take_chk, fab_c_rsp_done;

	atg_top_fabric #(
		.NCLIENT(NPORT),
		.HIGH_MASK(port_mask(HIGH)),
		.SPLIT_MASK(FPC_PORT != 0 ? {{(NPORT-1){1'b0}}, 1'b1} << C_VF : {NPORT{1'b0}}),
		.ALT_CLIENT(NPORT),
		/* the CP (its debug port) and the DC (scan-out goes on through HALTED, FAULTED
		 * and RESET; design §18.2) */
		.QUIESCE_EXEMPT(port_mask({{(NCLIENT-1){1'b0}}, 1'b1} |
			(HAS_DISP != 0 ? {{(NCLIENT-1){1'b0}}, 1'b1} << C_DC : {NCLIENT{1'b0}}))),
		.ROOT_CLIENT(HAS_EXT ? C_EXT - FPC_PORT : -1),
		.ROOT_KEEP(HAS_DISP != 0 ? 1 : 0),
		.ADDR_W(MC_ADDR_W),
		.VRAM_AW(MC_ADDR_W),
		.LINE_BYTES(LINE_BYTES),
		.LINE_SHIFT(LINE_SHIFT),
		.HAS_PROT(PROT),
		.HAS_PMEM(PMEM),
		.USE_FLUSH_REP(1),
		.USE_NOC_FABRIC(SU_NOC_ACTIVE ? 1 : 0),
		.SU_BASE(C_SU - FPC_PORT),
		.HAS_BLT(HAS_BLT),
		.RFW(FAB_RFW)
	) fabric (
		.clk(clk),
		.rst_n(rst_n),
		.c_req_valid(p_req_valid),
		.c_req_ready(p_req_ready),
		.c_req_write(p_req_write),
		.c_req_line(p_req_line),
		.c_req_be(p_req_be),
		.c_req_wdata(p_req_wdata),
		.c_req_tag(p_req_tag),
		.c_req_chk(p_req_chk),
		.c_req_tbl(p_req_tbl),
		.c_req_slot(p_req_slot),
		.c_req_session(p_req_session),
		.c_req_exec_type(p_req_exec_type),
		.c_req_nocache(p_req_nocache),
		.c_req_prot(p_req_prot),
		.c_req_virt(p_req_virt),
		.rsp_valid(p_rsp_valid),
		.rsp_write(p_rsp_write),
		.rsp_tag(p_rsp_tag),
		.rsp_rdata(p_rsp_rdata),
		.rsp_error(p_rsp_error),
		.rsp_nocache(p_rsp_nocache),
		.quiesce(mc_quiesce),
		.flush(mc_flush),
		.flush_rep(mc_flush_rep),
		.dc_urgent(dc_urgent),
		.dc_panic(dc_panic),
		.r_req_valid(fab_r_req_valid),
		.r_req_ready(fab_r_req_ready),
		.r_req_data(fab_r_req_data),
		.r_req_last(fab_r_req_last),
		.r_rsp_valid(fab_r_rsp_valid),
		.r_rsp_ready(fab_r_rsp_ready),
		.r_rsp_data(fab_r_rsp_data),
		.s_req_valid(fab_s_req_valid),
		.s_req_ready(fab_s_req_ready),
		.s_req_data(fab_s_req_data),
		.s_req_last(fab_s_req_last),
		.s_rsp_valid(fab_s_rsp_valid),
		.s_rsp_data(fab_s_rsp_data),
		.c_take(fab_c_take),
		.c_take_chk(fab_c_take_chk),
		.c_rsp_done(fab_c_rsp_done),
		.rsp_idle(fab_rsp_idle)
	);

`ifdef CFG_HAS_STG
	wire stg_mc_inv_valid;
	wire [LA_W-1:0] stg_mc_inv_line;
`endif
	atg_mc #(
		.NCLIENT(NPORT),
		.HIGH_MASK(port_mask(HIGH)),
		.SPLIT_MASK(FPC_PORT != 0 ? {{(NPORT-1){1'b0}}, 1'b1} << C_VF : {NPORT{1'b0}}),
		.ALT_CLIENT(NPORT),
		/* the CP (its debug port) and the DC (scan-out goes on through HALTED, FAULTED
		 * and RESET; design §18.2) */
		.QUIESCE_EXEMPT(port_mask({{(NCLIENT-1){1'b0}}, 1'b1} |
			(HAS_DISP != 0 ? {{(NCLIENT-1){1'b0}}, 1'b1} << C_DC : {NCLIENT{1'b0}}))),
		.ROOT_CLIENT(HAS_EXT ? C_EXT - FPC_PORT : -1),
		.ROOT_KEEP(HAS_DISP != 0 ? 1 : 0),	/* flush and axi_idle leave the DC alone */
		.ADDR_W(MC_ADDR_W),
		.VRAM_AW(MC_ADDR_W),
		.LINE_BYTES(LINE_BYTES),
		.LINE_SHIFT(LINE_SHIFT),
		.DATA_W(DATA_W),
		.OUTSTANDING_LOG2(2),
		.LOCAL_BASE(P_LOCAL_BASE_64[MC_ADDR_W-1:0]),
		.LOCAL_BYTES(P_LOCAL_BYTES_64[MC_ADDR_W-1:0]),
		.UNIT_MASK(port_mask(MC_UNITS)),
		.HAS_PROT(PROT),
		.HAS_PMEM(PMEM),
		.RMW_MASK(port_mask(RMW)),
		.PROT_PLB(PROT_PLB),
		.PROT_PLB_W(PROT_PLB_W),
		.PROT_GRANTS(PROT_GRANTS),
		.PROT_GIDX_W(PROT_GIDX_W),
`ifdef CFG_HAS_STG
		.HAS_L2((HAS_L2 != 0) ? 1 : (NSU > 0)),
		.L2_WAYS((HAS_L2 != 0) ? L2_WAYS : 4),
		.L2_SET_W((HAS_L2 != 0) ? L2_SET_W : 6),
`else
		.HAS_L2(HAS_L2),
		.L2_WAYS(L2_WAYS),
		.L2_SET_W(L2_SET_W),
`endif
		.USE_FLUSH_REP(1),
		.HAS_MMU_WALK(0),
		.HAS_MMU_L1(HAS_HW_WALKER != 0 ? 1 : 0),
		.MMU_VA_BITS(VA_BITS),
		.MMU_PA_BITS(PA_BITS),
		.USE_NOC_FABRIC(SU_NOC_ACTIVE ? 1 : 0),
		.SU_BASE(C_SU - FPC_PORT),
		.ATOM_IN_MC(USE_STC ? 1 : 0),
		.ATOM_CLIENT(C_SU - FPC_PORT),	/* the STC's D$ port */
		.HAS_BLT(HAS_BLT),
		.AXE_SELF_MASK(port_mask(AXE_SELF)),
		.RFW_PORT(FAB_RFW)
	) mc (
		.clk(clk),
		.rst_n(rst_n),
		.c_take(fab_c_take),
		.c_take_chk(fab_c_take_chk),
		.c_rsp_done(fab_c_rsp_done),
		.t_req_valid(fab_r_req_valid),
		.t_req_ready(fab_r_req_ready),
		.t_req_data(fab_r_req_data),
		.t_req_last(fab_r_req_last),
		.t_rsp_valid(fab_r_rsp_valid),
		.t_rsp_ready(fab_r_rsp_ready),
		.t_rsp_data(fab_r_rsp_data),
		.s_req_valid(fab_s_req_valid),
		.s_req_ready(fab_s_req_ready),
		.s_req_data(fab_s_req_data),
		.s_req_last(fab_s_req_last),
		.s_rsp_valid(fab_s_rsp_valid),
		.s_rsp_data(fab_s_rsp_data),
		.t_rsp_idle(fab_rsp_idle),
		.quiesce(mc_quiesce),
		.flush(mc_flush),
		.flush_rep(mc_flush_rep),
		.l2_flush(l2_flush),
		.l2_flush_done(l2_flush_done),
		.l2_idle_out(l2_idle),
		.aperture_base(aperture_base),
		.aperture_limit(aperture_limit),
		.axi_idle(mc_idle),
		.mc_bus_stall(mc_bus_stall),
		.fault(mc_fault),
		.fault_client(mc_fault_port),
		.fault_addr(mc_fault_addr),
		.fault_write(mc_fault_write),
		.fault_prot(mc_fault_prot),
		.fault_slot(mc_fault_slot),
		.fault_mem(mc_fault_mem),
		.fault_tag(mc_fault_req_tag),
		.chk_idle(mc_chk_idle),
		.unit_idle(mc_unit_idle),
		.dc_urgent(dc_urgent),
		.dc_panic(dc_panic),
		.dc_prot_allow(ENABLE_DISP_PROTECTED != 0 ? 1'b1 : 1'b0),
		.disp_prot_chk_valid(disp_prot_chk_valid),
		.disp_prot_chk_pa(disp_prot_chk_pa),
		.disp_prot_chk_ready(disp_prot_chk_ready),
		.disp_prot_chk_hit(disp_prot_chk_hit),
		.prot_tbase(prot_tbase),
		.prot_inv_valid(prot_inv_valid),
		.prot_inv_g(prot_inv_g),
		.prot_inv_n(prot_inv_n),
		.prot_inv_pending(mc_inv_pending),
		.prot_gw_valid(prot_gw_valid),
		.prot_gw_idx(prot_gw_idx),
		.prot_gw_data(prot_gw_data),
		.mmu_walk_req_valid(1'b0),
		.mmu_walk_req_ready(),
		.mmu_walk_req_addr({MC_ADDR_W{1'b0}}),
		.mmu_walk_rsp_valid(),
		.mmu_walk_rsp_data(),
		.mmu_walk_rsp_error(),
		.tlb_mmu_req_valid(tlb_mmu_req_valid),
		.tlb_mmu_req_session(tlb_mmu_req_session),
		.tlb_mmu_req_va(tlb_mmu_req_va),
		.tlb_mmu_req_type(tlb_mmu_req_type),
		.tlb_mmu_req_client(tlb_mmu_req_client),
		.tlb_mmu_req_perm_viol(tlb_mmu_req_perm_viol),
		.tlb_mmu_req_ready(tlb_mmu_req_ready),
		.tlb_mmu_rsp_valid(tlb_mmu_rsp_valid),
		.tlb_mmu_rsp_ppn(tlb_mmu_rsp_ppn),
		.tlb_mmu_rsp_flags(tlb_mmu_rsp_flags),
		.tlb_mmu_rsp_coherent(tlb_mmu_rsp_coherent),
		.tlb_mmu_rsp_fault(tlb_mmu_rsp_fault),
		.tlb_flush_valid(tlb_flush_valid),
		.tlb_flush_all(tlb_flush_all),
		.tlb_flush_session(tlb_flush_session),
		.tlb_flush_done(tlb_flush_done),
		.m_awid(m_awid),
		.m_awaddr(mc_awaddr),
		.m_awlen(m_awlen),
		.m_awsize(m_awsize),
		.m_awburst(m_awburst),
		.m_awcache(m_awcache),
		.m_awprot(m_awprot),
		.m_awvalid(m_awvalid),
		.m_awready(m_awready),
		.m_wdata(m_wdata),
		.m_wstrb(m_wstrb),
		.m_wlast(m_wlast),
		.m_wvalid(m_wvalid),
		.m_wready(m_wready),
		.m_bid(m_bid),
		.m_bresp(m_bresp),
		.m_bvalid(m_bvalid),
		.m_bready(m_bready),
		.m_arid(m_arid),
		.m_araddr(mc_araddr),
		.m_arlen(m_arlen),
		.m_arsize(m_arsize),
		.m_arburst(m_arburst),
		.m_arcache(m_arcache),
		.m_arprot(m_arprot),
		.m_arvalid(m_arvalid),
		.m_arready(m_arready),
		.m_rid(m_rid),
		.m_rdata(m_rdata),
		.m_rresp(m_rresp),
		.m_rlast(m_rlast),
		.m_rvalid(m_rvalid),
		.m_rready(m_rready),
`ifdef CFG_HAS_STG
		.mc_inv_valid(stg_mc_inv_valid),
		.mc_inv_line(stg_mc_inv_line),
`endif
		.fsm(mc_fsm)
	);

	/* atg_cpu is instantiated inside atg_cp. */

	/*
	 * Session protection (PROT): atg_cp_prot beside the CPU.  The units'
	 * requests carry prot_unit; the CP's fence unit and the CPU's DMA their
	 * own; the DC's none.  drain_ok: the units idle, none of their requests
	 * waiting at a leaf, none with chk in the MC, all of theirs answered.
	 */
	localparam [NCLIENT-1:0] UNIT_LEAF = MC_UNITS &
		~(HAS_CPU != 0 ? {{(NCLIENT-1){1'b0}}, 1'b1} << C_CPU : {NCLIENT{1'b0}});
	wire prot_scrub, su_scrub_any;
	wire [7:0] prot_fault_tag, prot_unit_tag;
	wire units_busy = blt_busy_cp || vf_busy_cp || rx_busy_cp || rop_busy_cp || tu_busy_cp || su_busy_cp;
	wire drain_ok = !units_busy && !(|(c_req_valid & UNIT_LEAF)) && !any_brg_inflight && mc_chk_idle && mc_unit_idle &&
		!fpc_port_busy;

	genvar pc;
	generate
	for (pc = 0; pc < NCLIENT; pc = pc + 1) begin : g_side
		if (pc == 0) begin : g_cp
			assign c_req_chk[pc] = PROT && cp_req_chk;
			assign c_req_tbl[pc] = 1'b0;
			assign c_req_slot[pc*6 +: 6] = PROT ? cp_req_slot : 6'd0;
			assign c_req_session[pc*4 +: 4] = 4'd0;
			assign c_req_exec_type[pc*2 +: 2] = c_req_write[pc] ? 2'b01 : 2'b00;
			assign c_req_nocache[pc] = cp_req_nocache;
			assign c_req_prot[pc] = PMEM && cp_req_prot;
			assign c_req_virt[pc] = 1'b0;
			assign u_req_chk[pc] = 1'b0;
			assign u_req_tbl[pc] = 1'b0;
			assign u_req_slot[pc*6 +: 6] = 6'd0;
		end else if (HAS_CPU != 0 && pc == C_CPU) begin : g_cpu
			assign c_req_chk[pc] = PROT && cpu_req_chk;
			assign c_req_tbl[pc] = (PROT || PMEM) && cpu_req_tbl;
			assign c_req_slot[pc*6 +: 6] = PROT ? cpu_req_slot : 6'd0;
			assign c_req_session[pc*4 +: 4] = cpu_req_session;
			assign c_req_exec_type[pc*2 +: 2] = c_req_write[pc] ? 2'b01 : 2'b00;
			assign c_req_nocache[pc] = cpu_req_nocache;
			assign c_req_prot[pc] = PMEM && cpu_req_prot;
			assign c_req_virt[pc] = cpu_req_virt;
			assign u_req_chk[pc] = 1'b0;
			assign u_req_tbl[pc] = 1'b0;
			assign u_req_slot[pc*6 +: 6] = 6'd0;
		end else if (HAS_HW_WALKER != 0 && pc == C_MMU) begin : g_mmu_port
			assign c_req_chk[pc] = 1'b0;
			assign c_req_tbl[pc] = 1'b0;
			assign c_req_slot[pc*6 +: 6] = 6'd0;
			assign c_req_session[pc*4 +: 4] = 4'd0;
			assign c_req_exec_type[pc*2 +: 2] = 2'b00;
			assign c_req_nocache[pc] = 1'b0;
			assign c_req_prot[pc] = 1'b0;
			assign c_req_virt[pc] = 1'b0;
			assign u_req_chk[pc] = 1'b0;
			assign u_req_tbl[pc] = 1'b0;
			assign u_req_slot[pc*6 +: 6] = 6'd0;
		end else if (HAS_EXT && pc == C_EXT) begin : g_ext	/* the DC or the outside client: root */
			assign c_req_chk[pc] = 1'b0;
			assign c_req_tbl[pc] = 1'b0;
			assign c_req_slot[pc*6 +: 6] = 6'd0;
			assign c_req_session[pc*4 +: 4] = 4'd0;
			assign c_req_exec_type[pc*2 +: 2] = 2'b00;
			assign c_req_nocache[pc] = HAS_DISP != 0 ? 1'b1 : 1'b0;
			assign c_req_prot[pc] = 1'b0;
			assign c_req_virt[pc] = 1'b0;
			assign u_req_chk[pc] = 1'b0;
			assign u_req_tbl[pc] = 1'b0;
			assign u_req_slot[pc*6 +: 6] = 6'd0;
		end else begin : g_unit
			assign u_req_chk[pc] = PROT && prot_unit != 6'd0;
			assign u_req_tbl[pc] = 1'b0;
			assign u_req_slot[pc*6 +: 6] = PROT ? prot_unit : 6'd0;
		end
	end

	if (PROT) begin : g_prot
		atg_cp_prot #(
			.ADDR_W(MC_ADDR_W), .SLOTS(PROT_SLOTS[7:0]), .GRANTS(PROT_GRANTS[15:0]),
			.GIDX_W(PROT_GIDX_W)
		) prot (
			.clk(clk), .rst_n(core_rst_n), .por_rst_n(rst_n),
			.cp_idle(cp_idle), .any_sess_open(prot_any_open),
			.hcr_we(hcr_we), .hcr_widx(hcr_widx), .hcr_wdata(hcr_wdata), .hcr_wmask(hcr_wmask),
			.hcr_ridx(hcr_ridx), .hcr_rdata(prot_hcr_rdata),
			.aperture_base(aperture_base), .aperture_limit(aperture_limit),
			.sb_we(sb_we), .sb_idx(sb_idx), .sb_wdata(sb_wdata), .sb_rdata(prot_sb_rdata),
			.v_tag(v_tag), .v_slot(v_slot),
			.u_tag(u_tag), .u_fw(u_fw), .u_side(u_side), .u_req(u_req), .u_ok(u_ok),
			.u_active(u_active),
			.f_chk(f_chk), .f_slot(f_slot),
			.drain_ok(drain_ok), .sw_inv(prot_sw_inv), .scrub(prot_scrub),
			.scrub_busy(su_scrub_any), .prot_unit(prot_unit),
			.tbase(prot_tbase), .inv_valid(prot_inv_valid), .inv_g(prot_inv_g),
			.inv_n(prot_inv_n), .inv_pending(mc_inv_pending), .gw_valid(prot_gw_valid),
			.gw_idx(prot_gw_idx), .gw_data(prot_gw_data),
			.fault_slot(mc_fault_slot), .fault_tag(prot_fault_tag), .fault_session_id(prot_fault_session_id),
			.unit_tag(prot_unit_tag), .unit_session_id(prot_unit_session_id),
			.wdt_tag(prot_wdt_tag), .fault_clear_en(cp_fault_session_clear),
			.fault_clear_tag(cp_fault_session_tag),
			.kick_ok(prot_kick_ok), .su_kick(draw_kick || cs_kick)
		);
		/* The MC's refusal: the slot's session; a unit's other faults: prot_unit's. */
		reg [7:0] f_tag;
		integer fc;
		always @(*) begin
			f_tag = 8'd0;
			for (fc = 0; fc < NCLIENT; fc = fc + 1)
				if (UNIT_LEAF[fc] && mc_fault_client == fc[7:0])
					f_tag = prot_unit_tag;
			if (mc_fault_prot)
				f_tag = prot_fault_tag;
		end
		assign mc_fault_tag = f_tag;
		wire unused_p = &{1'b0, sb_re};
	end else if (PMEM) begin : g_pmem_sb
		/* PA-level protected bitmap sub-bus control (0x29, 0x2E, 0x2F, 0x32, 0x33).
		 * Reset on POR rst_n ONLY (preserved across CTRL.RESET / core_rst_n per atg3.md §4.1). */
		reg [31:0] pm_tbase_lo, pm_tbase_hi;
		reg [MC_ADDR_W-13:0] pm_inv_g;
		reg [31:0] pm_inv_n;
		reg pm_inv_v;
		wire [63:0] pm_tbase64 = {pm_tbase_hi, pm_tbase_lo};
		wire [63:0] pm_wdata64 = {32'd0, sb_wdata};
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				pm_tbase_lo <= 32'd0;
				pm_tbase_hi <= 32'd0;
				pm_inv_g    <= {(MC_ADDR_W-12){1'b0}};
				pm_inv_n    <= 32'd0;
				pm_inv_v    <= 1'b0;
			end else begin
				pm_inv_v <= 1'b0;
				if (sb_we) begin
					case (sb_idx)
					6'h29: pm_inv_g    <= pm_wdata64[MC_ADDR_W-13:0];
					6'h2E: pm_tbase_hi <= sb_wdata;
					6'h2F: pm_tbase_lo <= {sb_wdata[31:12], 12'd0};
					6'h33: begin
						pm_inv_n <= sb_wdata;
						pm_inv_v <= 1'b1;
					end
					default: ;
					endcase
				end
			end
		end
		assign prot_any_open = 1'b0;
		assign prot_hcr_rdata = 32'd0;
		assign prot_sb_rdata = sb_re ? (
			(sb_idx == 6'h2E) ? {31'd0, mc_inv_pending} :
			(sb_idx == 6'h2F) ? pm_tbase_lo :
			(sb_idx == 6'h32) ? pm_tbase_hi : 32'd0
		) : 32'd0;
		assign v_slot = 6'd0;
		assign u_ok = mmu_u_ok;
		assign u_active = 1'b1;
		assign f_chk = 1'b0;
		assign f_slot = 6'd0;
		assign prot_sw_inv = 1'b0;
		assign prot_scrub = mmu_scrub;
		assign prot_unit = 6'd0;
		assign prot_tbase = pm_tbase64[MC_ADDR_W-1:0];
		assign prot_inv_valid = pm_inv_v;
		assign prot_inv_g = pm_inv_g;
		assign prot_inv_n = pm_inv_n;
		assign prot_gw_valid = 1'b0;
		assign prot_gw_idx = {PROT_GIDX_W{1'b0}};
		assign prot_gw_data = 74'd0;
		assign prot_fault_tag = 8'd0;
		assign prot_fault_session_id = 16'd0;
		assign prot_unit_tag = 8'd0;
		assign prot_unit_session_id = 16'd0;
		assign prot_wdt_tag = 8'd0;
		assign prot_kick_ok = 1'b1;
		assign mc_fault_tag = 8'd0;
		wire unused_pm = &{1'b0, pm_tbase64, pm_wdata64, u_tag, u_fw, u_side, u_req,
			mc_fault_prot, mc_fault_mem, mc_fault_slot, mc_chk_idle, drain_ok,
			cp_req_chk, cp_req_slot, cpu_req_chk, cpu_req_slot, su_scrub_any, v_slot,
			prot_scrub, prot_fault_tag, prot_unit_tag};
	end else begin : g_no_prot
		assign prot_any_open = 1'b0;
		assign prot_hcr_rdata = 32'd0;
		assign prot_sb_rdata = 32'd0;
		assign v_slot = 6'd0;
		assign u_ok = (HAS_HW_WALKER != 0) ? mmu_u_ok : 1'b1;
		assign u_active = 1'b1;
		assign f_chk = 1'b0;
		assign f_slot = 6'd0;
		assign prot_sw_inv = 1'b0;
		assign prot_scrub = (HAS_HW_WALKER != 0) ? mmu_scrub : 1'b0;
		assign prot_unit = 6'd0;
		assign prot_tbase = {MC_ADDR_W{1'b0}};
		assign prot_inv_valid = 1'b0;
		assign prot_inv_g = {(MC_ADDR_W-12){1'b0}};
		assign prot_inv_n = 32'd0;
		assign prot_gw_valid = 1'b0;
		assign prot_gw_idx = {PROT_GIDX_W{1'b0}};
		assign prot_gw_data = 74'd0;
		assign prot_fault_tag = 8'd0;
		assign prot_fault_session_id = 16'd0;
		assign prot_unit_tag = 8'd0;
		assign prot_unit_session_id = 16'd0;
		assign prot_wdt_tag = 8'd0;
		assign prot_kick_ok = 1'b1;
		assign mc_fault_tag = 8'd0;
		wire unused_np = &{1'b0, sb_we, sb_re, sb_idx, sb_wdata, u_tag, u_fw, u_side, u_req,
			mc_fault_prot, mc_fault_mem, mc_fault_slot, mc_inv_pending, mc_chk_idle, drain_ok,
			cp_req_chk, cp_req_slot, cpu_req_chk, cpu_req_tbl, cpu_req_slot, su_scrub_any, v_slot,
			prot_scrub,
			prot_sb_rdata, prot_fault_tag, prot_unit_tag};
	end
	endgenerate

	/*
	 * The blocks of design §7.6 behind their parameters.  The graphics
	 * links (VF, RX, TU, ROP) go to SU 0 only; the other SUs run
	 * compute (the work is not yet distributed over the SUs).
	 */
	localparam DW = SU_NPHYS * 32;

	wire vf_busy, rx_busy, tu_busy, rop_busy, su_busy, tu_dt_fault;
	wire [63:0] tu_dt_fault_addr;
	reg blt_busy_r, vf_busy_r, rx_busy_r, rop_busy_r, su_busy_r;
	reg [1:0] blt_kick_hold, vf_kick_hold, rx_kick_hold, tu_st_hold, su_kick_hold;
	wire tu_st_hit_cp = st_we && ((st_idx[9:8] == 2'b10) ||
		(!st_idx[9] && (st_idx[8] ? (!st_idx[7] || (st_idx[6:4] == 3'd0)) : (st_idx[7] && (|st_idx[6:4])))));
	always @(posedge clk or negedge core_rst_n) begin
		if (!core_rst_n) begin
			blt_busy_r    <= 1'b0;
			vf_busy_r     <= 1'b0;
			rx_busy_r     <= 1'b0;
			rop_busy_r    <= 1'b0;
			su_busy_r     <= 1'b0;
			blt_kick_hold <= 2'd0;
			vf_kick_hold  <= 2'd0;
			rx_kick_hold  <= 2'd0;
			tu_st_hold    <= 2'd0;
			su_kick_hold  <= 2'd0;
		end else begin
			blt_busy_r    <= blt_busy;
			vf_busy_r     <= vf_busy;
			rx_busy_r     <= rx_busy;
			rop_busy_r    <= rop_busy;
			su_busy_r     <= su_busy;
			blt_kick_hold <= {blt_kick_hold[0], blt_kick};
			vf_kick_hold  <= {vf_kick_hold[0],  draw_kick};
			rx_kick_hold  <= {rx_kick_hold[0],  raw_kick};
			tu_st_hold    <= {tu_st_hold[0],    tu_st_hit_cp};
			su_kick_hold  <= {su_kick_hold[0],  cs_kick || lc_kick};
		end
	end
	assign blt_busy_cp = blt_busy_r || (|blt_kick_hold);
	assign vf_busy_cp  = vf_busy_r  || (|vf_kick_hold);
	assign rx_busy_cp  = rx_busy_r  || (|rx_kick_hold);
	assign tu_busy_cp  = tu_busy    || (|tu_st_hold);
	assign rop_busy_cp = rop_busy_r;
	assign su_busy_cp  = su_busy_r  || (|su_kick_hold);
	wire su_fault;
	wire [7:0] su_fault_kind;
	wire [63:0] su_fault_addr;
	wire [3:0] su_fault_stage;
	wire su_fault_wr;

	/* VF ↔ SU 0. */
	wire vl_req, vl_gnt, vl_we, vl_go;
	wire [7:0] vl_ptbase;
	wire [5:0] vl_reg;
	wire [4:0] vl_lane;
`ifdef CFG_HAS_STG
	localparam SU_BEAT_W = SU_NPHYS * 32;
	wire [SU_NPHYS-1:0] vl_lmask;
	wire [SU_BEAT_W-1:0] vl_data;
	wire [31:0] vl_mask;
`else
	wire [31:0] vl_data, vl_mask;
`endif
	/* RX ↔ SU 0. */
	wire [7:0] pt_done;
	wire pt_rd, pt_free;
	wire [7:0] pt_idx, pt_free_idx;
	wire [6:0] pt_word;
	wire [31:0] pt_rdata;
	wire fl_req, fl_gnt, fl_we, fl_pw_we, fl_go;
	wire [5:0] fl_reg;
	wire [4:0] fl_lane;
`ifdef CFG_HAS_STG
	wire [SU_NPHYS-1:0] fl_lmask;
	wire [SU_BEAT_W-1:0] fl_data;
	wire [31:0] fl_pw_data, fl_mask;
`else
	wire [31:0] fl_data, fl_pw_data, fl_mask;
`endif
	wire [11:0] fl_pw_addr;
	wire [95:0] fl_info;
	/* Mesh Stream: SU 0 → RX */
	wire su_mesh_valid, su_mesh_ready, su_mesh_last;
	wire [701:0] su_mesh_tri;
	wire [15:0] su_mesh_id;
	/* SU 0 ↔ TU. */
	wire su_tx_valid, su_tx_ready, su_tx_last;
	wire [7:0] su_tx_op;
	wire [15:0] su_tx_slot, su_tx_samp_slot; wire [3:0] su_tx_mask;
	wire su_tx_vs, su_tx_cs;
	wire [639:0] su_tx_coord;
	wire [11:0] su_tx_off;
	wire [15:0] su_tx_tag;
	wire tu_tr_valid, tu_tr_ready, tu_tr_last;
	wire [15:0] tu_tr_tag;
	wire [511:0] tu_tr_data;
	wire tx_valid, tx_ready, tx_last, tr_valid, tr_ready, tr_last;
	wire [7:0] tx_op;
	wire [15:0] tx_slot, tx_samp_slot; wire [3:0] tx_mask;
	wire tx_vs, tx_cs;
	wire [639:0] tx_coord;
	wire [11:0] tx_off;
	wire [15:0] tx_tag, tr_tag;
	wire [511:0] tr_data;
	/* SU 0 → ROP. */
	wire su_ex_valid, su_ex_ready, su_ex_last, su_ex_has_src1;
	wire [15:0] su_ex_seq, rop_ex_next;
	wire [31:0] su_ex_xy;
	wire [3:0] su_ex_mask;
	wire [511:0] su_ex_color, su_ex_color1;
	wire [166:0] su_ex_aux;
	wire [127:0] su_ex_depth;
	wire ex_valid, ex_ready, ex_last;
	wire [15:0] ex_seq, ex_next;
	wire [31:0] ex_xy;
	wire [3:0] ex_mask;
	wire [511:0] ex_color, ex_color1;
	wire ex_has_src1;
	wire [166:0] ex_aux;
	wire [127:0] ex_depth;
	/* SUs ↔ the atomic unit. */
	wire [ATOM_PORTS-1:0] su_at_valid, su_at_ready, mc_at_rsp_valid;
	localparam integer ATOM_AW = UNIT_ADDR_W - 2;
	wire [ATOM_PORTS*4-1:0] su_at_op;
	wire [ATOM_PORTS*ATOM_AW-1:0] su_at_addr;
	wire [ATOM_PORTS*32-1:0] su_at_a, su_at_b;
	wire [ATOM_PORTS*2-1:0] su_mc_at_stage;
	wire [31:0] mc_at_old;
	wire mc_at_error;
	wire [ATOM_PORTS-1:0] at_valid, at_ready, at_rsp_valid;
	wire [ATOM_PORTS*4-1:0] at_op;
	wire [ATOM_PORTS*ATOM_AW-1:0] at_addr;
	wire [ATOM_PORTS*32-1:0] at_a, at_b;
	wire [31:0] at_old;
	wire at_error;
	wire [SU_STAT_PORTS-1:0] su_busy_v, su_fault_v, su_scrub_v;
	wire spine_pt_scrub_busy;
	assign su_scrub_any = (NSU > 0 && |su_scrub_v) || spine_pt_scrub_busy;
	wire [SU_STAT_PORTS*8-1:0] su_fault_kind_v;
	wire [SU_STAT_PORTS*64-1:0] su_fault_addr_v;	/* each SU's fault PC */
	wire [SU_STAT_PORTS*4-1:0] su_fault_stage_v;	/* each SU's fault stage */
	wire [SU_STAT_PORTS-1:0] su_fault_wr_v;
	wire [ATOM_PORTS*2-1:0] su_at_stage;

	/* Inter-module NoC / registered repeaters when USE_NOC_FABRIC != 0 */
	generate
`ifdef SYNTH_KINTEX_ULTRASCALE
		if (1'b0) begin : g_noc_inter_rep
`else
		if (USE_NOC_FABRIC != 0) begin : g_noc_inter_rep
`endif
			if (!USE_STC) begin : g_tx_rep
				atg_ex_rt_skid #(.WIDTH(715), .SL_S(7)) u_tx_rep (
					.clk(clk), .rst_n(core_rst_n), .flush(sess_abort),
					.in_valid(su_tx_valid), .in_ready(su_tx_ready),
					.in_data({su_tx_op, su_tx_slot, su_tx_samp_slot, su_tx_vs, su_tx_cs, su_tx_mask, su_tx_coord, su_tx_off, su_tx_tag, su_tx_last}),
					.out_valid(tx_valid), .out_ready(tx_ready),
					.out_data({tx_op, tx_slot, tx_samp_slot, tx_vs, tx_cs, tx_mask, tx_coord, tx_off, tx_tag, tx_last})
				);
				atg_ex_rt_skid #(.WIDTH(529), .SL_S(7)) u_tr_rep (
					.clk(clk), .rst_n(core_rst_n), .flush(sess_abort),
					.in_valid(tu_tr_valid), .in_ready(tu_tr_ready),
					.in_data({tu_tr_tag, tu_tr_data, tu_tr_last}),
					.out_valid(tr_valid), .out_ready(tr_ready),
					.out_data({tr_tag, tr_data, tr_last})
				);
			end
			atg_ex_rt_skid #(.WIDTH(1373), .SL_S(7)) u_ex_rep (
				.clk(clk), .rst_n(core_rst_n), .flush(sess_abort),
				.in_valid(su_ex_valid), .in_ready(su_ex_ready),
				.in_data({su_ex_seq, su_ex_xy, su_ex_mask, su_ex_color, su_ex_color1, su_ex_has_src1, su_ex_depth, su_ex_aux, su_ex_last}),
				.out_valid(ex_valid), .out_ready(ex_ready),
				.out_data({ex_seq, ex_xy, ex_mask, ex_color, ex_color1, ex_has_src1, ex_depth, ex_aux, ex_last})
			);
			reg [15:0] ex_next_r;
			always @(posedge clk or negedge core_rst_n) begin
				if (!core_rst_n)
					ex_next_r <= 16'd0;
				else if (sess_abort)
					ex_next_r <= 16'd0;
				else
					ex_next_r <= rop_ex_next;
			end
			assign ex_next = ex_next_r;

			genvar gat;
			for (gat = 0; gat < ATOM_PORTS; gat = gat + 1) begin : g_at_rep
				atg_ex_rt_skid #(.WIDTH(70 + ATOM_AW), .SL_S(7)) u_at_req_rep (
					.clk(clk), .rst_n(core_rst_n), .flush(sess_abort),
					.in_valid(su_at_valid[gat]), .in_ready(su_at_ready[gat]),
					.in_data({su_at_op[gat*4 +: 4], su_at_addr[gat*ATOM_AW +: ATOM_AW], su_at_a[gat*32 +: 32], su_at_b[gat*32 +: 32], su_at_stage[gat*2 +: 2]}),
					.out_valid(at_valid[gat]), .out_ready(at_ready[gat]),
					.out_data({at_op[gat*4 +: 4], at_addr[gat*ATOM_AW +: ATOM_AW], at_a[gat*32 +: 32], at_b[gat*32 +: 32], su_mc_at_stage[gat*2 +: 2]})
				);
			end
			reg [ATOM_PORTS-1:0] at_rsp_valid_r;
			reg [31:0] at_old_r;
			reg at_error_r;
			always @(posedge clk or negedge core_rst_n) begin
				if (!core_rst_n) begin
					at_rsp_valid_r <= {ATOM_PORTS{1'b0}};
					at_old_r       <= 32'd0;
					at_error_r     <= 1'b0;
				end else if (sess_abort) begin
					at_rsp_valid_r <= {ATOM_PORTS{1'b0}};
					at_old_r       <= 32'd0;
					at_error_r     <= 1'b0;
				end else begin
					at_rsp_valid_r <= mc_at_rsp_valid;
					at_old_r       <= mc_at_old;
					at_error_r     <= mc_at_error;
				end
			end
			assign at_rsp_valid = at_rsp_valid_r;
			assign at_old       = at_old_r;
			assign at_error     = at_error_r;
		end else begin : g_noc_inter_direct
			if (!USE_STC) begin : g_tx_direct
				assign tx_valid      = su_tx_valid;
				assign su_tx_ready   = tx_ready;
				assign tx_op         = su_tx_op;
				assign tx_slot       = su_tx_slot;
				assign tx_samp_slot  = su_tx_samp_slot;
				assign tx_vs         = su_tx_vs;
				assign tx_cs         = su_tx_cs;
				assign tx_mask       = su_tx_mask;
				assign tx_coord      = su_tx_coord;
				assign tx_off        = su_tx_off;
				assign tx_tag        = su_tx_tag;
				assign tx_last       = su_tx_last;
				assign tr_valid      = tu_tr_valid;
				assign tu_tr_ready   = tr_ready;
				assign tr_tag        = tu_tr_tag;
				assign tr_data       = tu_tr_data;
				assign tr_last       = tu_tr_last;
			end else begin : g_tx_stc_unused
				assign su_tx_ready = 1'b0;
				assign tx_valid    = 1'b0;
				assign tx_op       = 8'd0;
				assign tx_slot     = 16'd0;
				assign tx_samp_slot = 16'd0;
				assign tx_vs       = 1'b0;
				assign tx_cs       = 1'b0;
				assign tx_mask     = 4'd0;
				assign tx_coord    = 640'd0;
				assign tx_off      = 12'd0;
				assign tx_tag      = 16'd0;
				assign tx_last     = 1'b0;
				assign tu_tr_ready = 1'b0;
				assign tr_valid    = 1'b0;
				assign tr_tag      = 16'd0;
				assign tr_data     = 512'd0;
				assign tr_last     = 1'b0;
			end
			assign ex_valid      = su_ex_valid;
			assign su_ex_ready   = ex_ready;
			assign ex_seq        = su_ex_seq;
			assign ex_xy         = su_ex_xy;
			assign ex_mask       = su_ex_mask;
			assign ex_color      = su_ex_color;
			assign ex_color1     = su_ex_color1;
			assign ex_has_src1   = su_ex_has_src1;
			assign ex_depth      = su_ex_depth;
			assign ex_aux        = su_ex_aux;
			assign ex_last       = su_ex_last;
			assign ex_next       = rop_ex_next;
			assign at_valid      = su_at_valid;
			assign su_at_ready   = at_ready;
			assign at_op         = su_at_op;
			assign at_addr       = su_at_addr;
			assign at_a          = su_at_a;
			assign at_b          = su_at_b;
			assign su_mc_at_stage = su_at_stage;
			assign at_rsp_valid  = mc_at_rsp_valid;
			assign at_old        = mc_at_old;
			assign at_error      = mc_at_error;
		end
	endgenerate
	wire [SU_STAT_PORTS*4-1:0] su_fsm_v;
	wire [3:0] su_fsm = NSU > 0 ? su_fsm_v[3:0] : 4'd0;
	wire [7:0] pipe_busy_mask = {blt_busy, 1'b0, su_busy, tu_busy, rop_busy, rx_busy, vf_busy, !mc_unit_idle};
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* equivalent_register_removal = "no" *) reg [31:0] diag_pipe_fsm_r;
	always @(posedge clk or negedge core_rst_n) begin
		if (!core_rst_n)
			diag_pipe_fsm_r <= 32'd0;
		else
			diag_pipe_fsm_r <= {pipe_busy_mask, blt_fsm, mc_fsm, su_fsm, rop_fsm, rx_fsm, vf_fsm};
	end
	assign diag_pipe_fsm = diag_pipe_fsm_r;
`else
	assign diag_pipe_fsm = {pipe_busy_mask, blt_fsm, mc_fsm, su_fsm, rop_fsm, rx_fsm, vf_fsm};
`endif
	wire unused_su_fsm = &{1'b0, su_fsm_v};

	/* Registers on the paths VF -> RX and RX -> ROP (atg_fpc). */
`ifdef SYNTH_KINTEX_ULTRASCALE
	localparam FPC_PATH_REGS = 0;
`else
	localparam FPC_PATH_REGS = (USE_NOC_FABRIC != 0) ? 1 : 0;
`endif
	/* With one STC the PT is in the FPC; with several SUs it is outside both. */
	localparam FPC_HAS_PT = (USE_STC && HAS_VF != 0 && HAS_RX != 0) ? 1 : 0;
	localparam SU_PT_ENTRIES = (NSU >= 8) ? 256 : ((NSU >= 4) ? 128 : 64);

	generate
	/*
	 * The fixed pipeline complex: the VF, the RX and the ROP.  The memory
	 * port of the VF or of the ROP joins its MC client only where the block
	 * is present: otherwise C_VF or C_ROP is another client's number.
	 */
	wire fpc_v_req_valid, fpc_v_req_ready, fpc_v_req_write;
	wire [UNIT_LA_W-1:0] fpc_v_req_line;
	wire [LINE_BYTES-1:0] fpc_v_req_be;
	wire [LINE_BITS-1:0] fpc_v_req_wdata;
	wire [7:0] fpc_v_req_tag;
	wire fpc_v_rsp_valid, fpc_v_rsp_write, fpc_v_rsp_error;
	wire [7:0] fpc_v_rsp_tag;
	wire [LINE_BITS-1:0] fpc_v_rsp_rdata;
	wire fpc_r_req_valid, fpc_r_req_ready, fpc_r_req_write;
	wire [UNIT_LA_W-1:0] fpc_r_req_line;
	wire [LINE_BYTES-1:0] fpc_r_req_be;
	wire [LINE_BITS-1:0] fpc_r_req_wdata;
	wire [7:0] fpc_r_req_tag;
	wire fpc_r_rsp_valid, fpc_r_rsp_write, fpc_r_rsp_error;
	wire [7:0] fpc_r_rsp_tag;
	wire [LINE_BITS-1:0] fpc_r_rsp_rdata;
	if (HAS_VF != 0) begin : g_fpc_v_amb
		assign u_req_valid[C_VF] = fpc_v_req_valid;
		assign u_req_write[C_VF] = fpc_v_req_write;
		assign u_req_line[C_VF*UNIT_LA_W +: UNIT_LA_W] = fpc_v_req_line;
		assign u_req_be[C_VF*LINE_BYTES +: LINE_BYTES] = fpc_v_req_be;
		assign u_req_wdata[C_VF*LINE_BITS +: LINE_BITS] = fpc_v_req_wdata;
		assign u_req_tag[C_VF*8 +: 8] = fpc_v_req_tag;
		assign fpc_v_req_ready = u_req_ready[C_VF];
		assign fpc_v_rsp_valid = u_rsp_valid[C_VF];
		assign fpc_v_rsp_write = u_rsp_write[C_VF];
		assign fpc_v_rsp_tag = u_rsp_tag[C_VF*8 +: 8];
		assign fpc_v_rsp_rdata = u_rsp_rdata[C_VF*LINE_BITS +: LINE_BITS];
		assign fpc_v_rsp_error = u_rsp_error[C_VF];
	end else begin : g_fpc_no_v_amb
		assign fpc_v_req_ready = 1'b0;
		assign fpc_v_rsp_valid = 1'b0;
		assign fpc_v_rsp_write = 1'b0;
		assign fpc_v_rsp_tag = 8'd0;
		assign fpc_v_rsp_rdata = {LINE_BITS{1'b0}};
		assign fpc_v_rsp_error = 1'b0;
		wire unused_fpc_v = &{1'b0, fpc_v_req_valid, fpc_v_req_write, fpc_v_req_line,
			fpc_v_req_be, fpc_v_req_wdata, fpc_v_req_tag};
	end
	if (HAS_ROP != 0) begin : g_fpc_r_amb
		assign u_req_valid[C_ROP] = fpc_r_req_valid;
		assign u_req_write[C_ROP] = fpc_r_req_write;
		assign u_req_line[C_ROP*UNIT_LA_W +: UNIT_LA_W] = fpc_r_req_line;
		assign u_req_be[C_ROP*LINE_BYTES +: LINE_BYTES] = fpc_r_req_be;
		assign u_req_wdata[C_ROP*LINE_BITS +: LINE_BITS] = fpc_r_req_wdata;
		assign u_req_tag[C_ROP*8 +: 8] = fpc_r_req_tag;
		assign fpc_r_req_ready = u_req_ready[C_ROP];
		assign fpc_r_rsp_valid = u_rsp_valid[C_ROP];
		assign fpc_r_rsp_write = u_rsp_write[C_ROP];
		assign fpc_r_rsp_tag = u_rsp_tag[C_ROP*8 +: 8];
		assign fpc_r_rsp_rdata = u_rsp_rdata[C_ROP*LINE_BITS +: LINE_BITS];
		assign fpc_r_rsp_error = u_rsp_error[C_ROP];
	end else begin : g_fpc_no_r_amb
		assign fpc_r_req_ready = 1'b0;
		assign fpc_r_rsp_valid = 1'b0;
		assign fpc_r_rsp_write = 1'b0;
		assign fpc_r_rsp_tag = 8'd0;
		assign fpc_r_rsp_rdata = {LINE_BITS{1'b0}};
		assign fpc_r_rsp_error = 1'b0;
		wire unused_fpc_r = &{1'b0, fpc_r_req_valid, fpc_r_req_write, fpc_r_req_line,
			fpc_r_req_be, fpc_r_req_wdata, fpc_r_req_tag};
	end

	/* The FPC's PT and the STC: the exports of vertex warps, the block of the
	 * warp that vl_go starts, the scrub. */
	wire fpc_pt_exp_valid, fpc_pt_exp_ready, fpc_pt_exp_end;
	wire [2:0] fpc_pt_exp_blk;
	wire [SU_GRP_W-1:0] fpc_pt_exp_grp;
	wire [6:0] fpc_pt_exp_word;
	wire [SU_NPHYS-1:0] fpc_pt_exp_mask;
	wire [DW-1:0] fpc_pt_exp_data;
	wire [7:0] fpc_vl_go_ptbase;
	wire fpc_pt_scrub_busy;
	if (!USE_STC) begin : g_fpc_no_stc
		assign fpc_pt_exp_valid = 1'b0;
		assign fpc_pt_exp_end = 1'b0;
		assign fpc_pt_exp_blk = 3'd0;
		assign fpc_pt_exp_grp = {SU_GRP_W{1'b0}};
		assign fpc_pt_exp_word = 7'd0;
		assign fpc_pt_exp_mask = {SU_NPHYS{1'b0}};
		assign fpc_pt_exp_data = {DW{1'b0}};
		wire unused_fpc_pt = &{1'b0, fpc_pt_exp_ready, fpc_vl_go_ptbase, fpc_pt_scrub_busy};
	end

`ifndef CFG_HAS_GPC
	atg_fpc #(
		.HAS_VF(HAS_VF), .HAS_RX(HAS_RX), .HAS_ROP(HAS_ROP), .HAS_SU(NSU > 0 ? 1 : 0),
		.ADDR_W(UNIT_ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.PATH_REGS(FPC_PATH_REGS),
		.RX_ENABLE_MSAA(RX_ENABLE_MSAA),
		.RX_MSAA_SAMPLES(RX_MSAA_SAMPLES),
		.RX_ENABLE_EARLY_Z(RX_ENABLE_EARLY_Z),
		.RX_COARSE_SCAN(RX_COARSE_SCAN),
		.RX_ENABLE_CPOLY(RX_ENABLE_CPOLY),
		.RX_ENABLE_MULTIVIEWPORT(RX_ENABLE_MULTIVIEWPORT),
		.MAX_VIEWPORTS(MAX_VIEWPORTS),
		.MAX_FB_LAYERS(MAX_FB_LAYERS),
		.ROP_STENCIL(ROP_STENCIL),
		.MRT_COUNT((HAS_VF != 0 && HAS_RX != 0 && HAS_ROP != 0) ? MRT_COUNT : 4'd0),
		.ROP_ENABLE_DEPTH32F(ROP_ENABLE_DEPTH32F),
		.ROP_ENABLE_DEPTH24_S8(ROP_ENABLE_DEPTH24_S8),
		.ROP_ENABLE_DEPTH16(ROP_ENABLE_DEPTH16),
		.HAS_ROP_FBLEND(HAS_ROP_FBLEND),
		.HAS_ROP_PACK(HAS_ROP_PACK),
		.HAS_FMT_RGB565(HAS_FMT_RGB565),
		.ENABLE_DEPTH_BOUNDS(ENABLE_DEPTH_BOUNDS),
		.HAS_DS_CACHE(HAS_DS_CACHE),
		.HAS_PT(FPC_HAS_PT), .LINK_FF(FPC_HAS_PT),
		.NPHYS(SU_NPHYS),
`ifdef CFG_HAS_STG
		.BEAT_W(SU_BEAT_W),
`endif
		.GRP_W(SU_GRP_W),
		.PT_ENTRIES(SU_PT_ENTRIES),
		.VARY_WORDS(SU_VARY_WORDS)
	) fpc (
		.clk(clk), .rst_n(core_rst_n), .sess_abort(sess_abort),
		.st_we(ust_we), .st_idx(ust_idx), .st_wdata(st_wdata),
		.draw_kick(draw_kick), .raw_kick(raw_kick), .occ_clear(occ_clear), .occ_count(occ_count),
		.up_busy(vf_busy_r || rx_busy_r || su_busy_r), .flush_hint(cp_rop_wait),
		.vf_busy(vf_busy), .rx_busy(rx_busy), .rop_busy(rop_busy),
		.vf_fsm(vf_fsm), .rx_fsm(rx_fsm), .rop_fsm(rop_fsm),
		.vl_req(vl_req), .vl_gnt(vl_gnt), .vl_ptbase(vl_ptbase), .vl_we(vl_we), .vl_reg(vl_reg),
`ifdef CFG_HAS_STG
		.vl_lmask(vl_lmask),
`endif
		.vl_lane(vl_lane), .vl_data(vl_data), .vl_go(vl_go), .vl_mask(vl_mask),
		.fl_req(fl_req), .fl_gnt(fl_gnt), .fl_we(fl_we), .fl_reg(fl_reg), .fl_lane(fl_lane),
`ifdef CFG_HAS_STG
		.fl_lmask(fl_lmask),
`endif
		.fl_data(fl_data), .fl_pw_we(fl_pw_we), .fl_pw_addr(fl_pw_addr), .fl_pw_data(fl_pw_data),
		.fl_go(fl_go), .fl_mask(fl_mask), .fl_info(fl_info),
		.pt_rd(pt_rd), .pt_idx(pt_idx), .pt_word(pt_word), .pt_rdata(pt_rdata),
		.pt_free(pt_free), .pt_free_idx(pt_free_idx), .pt_done(pt_done),
		.ex_valid(ex_valid), .ex_ready(ex_ready), .ex_seq(ex_seq), .ex_xy(ex_xy), .ex_mask(ex_mask),
		.ex_color(ex_color), .ex_color1(ex_color1), .ex_has_src1(ex_has_src1), .ex_depth(ex_depth),
		.ex_last(ex_last), .ex_aux(ex_aux), .ex_next(rop_ex_next),
		.mesh_valid(su_mesh_valid), .mesh_ready(su_mesh_ready), .mesh_tri(su_mesh_tri),
		.mesh_last(su_mesh_last), .mesh_id(su_mesh_id),
		.v_req_valid(fpc_v_req_valid), .v_req_ready(fpc_v_req_ready), .v_req_write(fpc_v_req_write),
		.v_req_line(fpc_v_req_line), .v_req_be(fpc_v_req_be), .v_req_wdata(fpc_v_req_wdata),
		.v_req_tag(fpc_v_req_tag), .v_rsp_valid(fpc_v_rsp_valid), .v_rsp_write(fpc_v_rsp_write),
		.v_rsp_tag(fpc_v_rsp_tag), .v_rsp_rdata(fpc_v_rsp_rdata), .v_rsp_error(fpc_v_rsp_error),
		.r_req_valid(fpc_r_req_valid), .r_req_ready(fpc_r_req_ready), .r_req_write(fpc_r_req_write),
		.r_req_line(fpc_r_req_line), .r_req_be(fpc_r_req_be), .r_req_wdata(fpc_r_req_wdata),
		.r_req_tag(fpc_r_req_tag), .r_rsp_valid(fpc_r_rsp_valid), .r_rsp_write(fpc_r_rsp_write),
		.r_rsp_tag(fpc_r_rsp_tag), .r_rsp_rdata(fpc_r_rsp_rdata), .r_rsp_error(fpc_r_rsp_error),
		.vl_go_ptbase(fpc_vl_go_ptbase), .scrub(prot_scrub), .pt_scrub_busy(fpc_pt_scrub_busy),
		.pt_exp_valid(fpc_pt_exp_valid), .pt_exp_ready(fpc_pt_exp_ready),
		.pt_exp_end(fpc_pt_exp_end), .pt_exp_blk(fpc_pt_exp_blk), .pt_exp_grp(fpc_pt_exp_grp),
		.pt_exp_word(fpc_pt_exp_word), .pt_exp_mask(fpc_pt_exp_mask), .pt_exp_data(fpc_pt_exp_data)
	);
`else
	assign vf_fsm = 4'd0;
	assign rx_fsm = 4'd0;
	assign rop_fsm = 4'd0;
	assign fpc_v_req_valid = 1'b0;
	assign fpc_v_req_write = 1'b0;
	assign fpc_v_req_line = {UNIT_LA_W{1'b0}};
	assign fpc_v_req_be = {LINE_BYTES{1'b0}};
	assign fpc_v_req_wdata = {LINE_BITS{1'b0}};
	assign fpc_v_req_tag = 8'd0;
	assign fpc_r_req_valid = 1'b0;
	assign fpc_r_req_write = 1'b0;
	assign fpc_r_req_line = {UNIT_LA_W{1'b0}};
	assign fpc_r_req_be = {LINE_BYTES{1'b0}};
	assign fpc_r_req_wdata = {LINE_BITS{1'b0}};
	assign fpc_r_req_tag = 8'd0;
	assign fpc_pt_scrub_busy = 1'b0;
	assign vl_req = 1'b0;
	assign vl_we = 1'b0;
	assign vl_reg = 6'd0;
	assign vl_lane = 5'd0;
	assign vl_lmask = {SU_NPHYS{1'b0}};
	assign vl_data = {SU_BEAT_W{1'b0}};
	assign vl_go = 1'b0;
	assign vl_mask = 32'd0;
	assign fl_req = 1'b0;
	assign fl_we = 1'b0;
	assign fl_reg = 6'd0;
	assign fl_lane = 5'd0;
	assign fl_lmask = {SU_NPHYS{1'b0}};
	assign fl_data = {SU_BEAT_W{1'b0}};
	assign fl_pw_we = 1'b0;
	assign fl_pw_addr = 12'd0;
	assign fl_pw_data = 32'd0;
	assign fl_go = 1'b0;
	assign fl_mask = 32'd0;
	assign fl_info = 96'd0;
	assign pt_rd = 1'b0;
	assign pt_idx = 8'd0;
	assign pt_word = 7'd0;
	assign pt_free = 1'b0;
	assign pt_free_idx = 8'd0;
	assign ex_ready = 1'b1;
	assign rop_ex_next = 16'd0;
	assign su_mesh_ready = 1'b1;
	assign fpc_vl_go_ptbase = 8'd0;
	assign fpc_pt_exp_ready = 1'b1;
	if (NSU == 0) begin : g_no_gpc_su
		assign vf_busy = 1'b0;
		assign rx_busy = 1'b0;
		assign rop_busy = 1'b0;
		assign occ_count = 40'd0;
	end
`endif

	if (!USE_STC && (HAS_TU != 0)) begin : g_tu
		wire        tu_st_we_u;
		wire [9:0]  tu_st_idx_u;
		wire [31:0] tu_st_wdata_u;
		wire        tu_inv1_u;
		wire        tu_sess_abort_u;
		wire        tu_rst_n_u;
		atg_cp_st_pipe #(.IDX_W(10), .CTRL_W(2)) u_tu_st_pipe (
			.clk(clk), .rst_n(core_rst_n),
			.in_we(st_we), .in_idx(st_idx), .in_wdata(st_wdata), .in_ctrl({sess_abort, inv[1]}),
			.out_we(tu_st_we_u), .out_idx(tu_st_idx_u), .out_wdata(tu_st_wdata_u), .out_ctrl({tu_sess_abort_u, tu_inv1_u}),
			.out_rst_n(tu_rst_n_u)
		);

		atg_tu #(
			.ADDR_W(UNIT_ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
			.ENABLE_BILINEAR(TU_BILINEAR != 0),
			.ENABLE_FFILT(HAS_FFILT != 0),
			.ENABLE_ETC2(HAS_ETC != 0 && HAS_FFILT != 0),
			.ENABLE_ARRAY(HAS_TEX_ARRAY != 0),
			.ENABLE_3D_CUBE(HAS_TEX_3D_CUBE != 0),
			.ENABLE_MIPMAP(HAS_TEX_MIPMAP != 0),
			.ENABLE_TRILINEAR((HAS_TEX_MIPMAP != 0) && (HAS_TEX_TRILINEAR != 0)),
			.ENABLE_BC(TU_ENABLE_BC != 0 && HAS_FFILT != 0),
			.ENABLE_BC6H(TU_ENABLE_BC6H != 0 && TU_ENABLE_BC != 0 && HAS_FFILT != 0),
			.ENABLE_BC7(TU_ENABLE_BC7 != 0 && TU_ENABLE_BC != 0 && HAS_FFILT != 0),
			.ENABLE_ANISO(TU_ENABLE_ANISO != 0),
			.ENABLE_SEAMLESS_CUBE(TU_ENABLE_SEAMLESS_CUBE != 0),
			.ENABLE_MSAA(RX_ENABLE_MSAA != 0),
			.NEAREST_ONLY(TU_NEAREST_ONLY != 0),
			.ONE_TAP(TU_ONE_TAP != 0),
			.GHCI_MINOR(GHCI_MINOR),
			.ENABLE_TEXEL_BUFFER(ENABLE_TEXEL_BUFFER),
			.ENABLE_ASTC(HAS_ASTC_EFF),
			.ENABLE_ASTC_HDR(HAS_ASTC_HDR_EFF),
			.ENABLE_SAMPLER_MINMAX(ENABLE_SAMPLER_MINMAX),
		.ENABLE_MIRROR_CLAMP_TO_EDGE(ENABLE_MIRROR_CLAMP_TO_EDGE),
			.ENABLE_SAMPLER_YCBCR(HAS_YCBCR_EFF),
			.ENABLE_NON_UNIFORM_TEX_IDX(ENABLE_NON_UNIFORM_TEX_IDX),
			.ENABLE_DEPTH32F_S8((ROP_ENABLE_DEPTH32F_S8 != 0) && (ROP_ENABLE_DEPTH32F != 0) && (ROP_STENCIL != 0) && (HAS_ROP != 0)),
			.ENABLE_STENCIL8((ROP_ENABLE_STENCIL8 != 0) && (ROP_STENCIL != 0) && (HAS_ROP != 0))
		) tu (
			.clk(clk), .rst_n(tu_rst_n_u), .sess_abort(tu_sess_abort_u), .st_we(tu_st_we_u), .st_idx(tu_st_idx_u), .st_wdata(tu_st_wdata_u),
			.inv(tu_inv1_u), .busy(tu_busy),
			.desc_bind_valid(cp_desc_bind_valid), .desc_bind_cs(cp_desc_bind_cs),
			.desc_bind_kind(cp_desc_bind_kind), .desc_bind_set(cp_desc_bind_set),
			.desc_bind_va(cp_desc_bind_va), .desc_bind_size(cp_desc_bind_size),
			.desc_inval(tu_desc_inval),
			.tx_valid(tx_valid), .tx_ready(tx_ready), .tx_op(tx_op), .tx_slot(tx_slot),
			.tx_samp_slot(tx_samp_slot), .tx_slot_oob(2'd0), .tx_vs(tx_vs), .tx_cs(tx_cs),
			.tx_mask(tx_mask), .tx_coord(tx_coord), .tx_off(tx_off), .tx_tag(tx_tag),
			.tx_last(tx_last),
			.tr_valid(tu_tr_valid), .tr_ready(tu_tr_ready), .tr_tag(tu_tr_tag), .tr_data(tu_tr_data),
			.tr_last(tu_tr_last),
			.req_valid(u_req_valid[C_TU]), .req_ready(u_req_ready[C_TU]),
			.req_write(u_req_write[C_TU]), .req_line(u_req_line[C_TU*UNIT_LA_W +: UNIT_LA_W]),
			.req_be(u_req_be[C_TU*LINE_BYTES +: LINE_BYTES]),
			.req_wdata(u_req_wdata[C_TU*LINE_BITS +: LINE_BITS]),
			.req_tag(u_req_tag[C_TU*8 +: 8]),
			.rsp_valid(u_rsp_valid[C_TU]), .rsp_write(u_rsp_write[C_TU]), .rsp_tag(u_rsp_tag[C_TU*8 +: 8]),
			.rsp_rdata(u_rsp_rdata[C_TU*LINE_BITS +: LINE_BITS]), .rsp_error(u_rsp_error[C_TU]),
			.dt_fault(tu_dt_fault), .dt_fault_addr(tu_dt_fault_addr)
		);
	end else if (!USE_STC) begin : g_no_tu
		assign tu_dt_fault = 1'b0;
		assign tu_dt_fault_addr = 64'd0;
		assign tu_busy = 1'b0;
		assign tx_ready = 1'b0;
		assign tu_tr_valid = 1'b0;
		assign tu_tr_tag = 16'd0;
		assign tu_tr_data = 512'd0;
		assign tu_tr_last = 1'b0;
		wire unused_tu = &{1'b0, tx_valid, tx_op, tx_slot, tx_samp_slot, tx_vs, tx_cs, tx_mask, tx_coord, tx_off, tx_tag, tx_last,
			tu_tr_ready, tu_desc_inval};
	end

	wire dc_urgent, dc_panic;

	if (HAS_DISP != 0) begin : g_dc
		/*
		 * Multi-DC display controller array (NUM_DC = 1..7, board reset only;
		 * CTRL.RESET never resets atg_dc). All DCs merge via round-robin
		 * atg_dc_amb_mux into the single ROOT_CLIENT (C_DC) port of atg_mc.
		 */
		wire [NUM_DC-1:0] dc_urgent_v, dc_panic_v;
		wire [NUM_DC-1:0] dc_req_valid, dc_req_ready, dc_req_write;
		wire [NUM_DC*LA_W-1:0] dc_req_line;
		wire [NUM_DC*LINE_BYTES-1:0] dc_req_be;
		wire [NUM_DC*LINE_BITS-1:0] dc_req_wdata;
		wire [NUM_DC*8-1:0] dc_req_tag;
		wire [NUM_DC-1:0] dc_rsp_valid;
		wire dc_rsp_write;
		wire [7:0] dc_rsp_tag;
		wire [LINE_BITS-1:0] dc_rsp_rdata;
		wire dc_rsp_error;
		wire [NUM_DC*32-1:0] dc_pclk_khz_v;
		genvar gdi;
		for (gdi = 0; gdi < NUM_DC; gdi = gdi + 1) begin : g_dc_inst
			atg_dc #(
				.ADDR_W(MC_ADDR_W),
				.HAS_I2C(DC_HAS_I2C), .HAS_CURSOR(DC_HAS_CURSOR), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
				.FIFO_LOG2(DC_FIFO_LOG2), .PX_FMT(DC_PX_FMT), .TEST_MODE(DC_TEST_MODE), .FIXED_VGA(DC_FIXED_VGA),
				.I2C_CLK_DIV((GCLK_HZ >= 32'd150000000) ? 500 : 250),
				.SCL_TIMEOUT_CYCLES(DC_SCL_TIMEOUT_CYCLES)
			) dc (
				.clk(clk), .rst_n(rst_n), .pclk(pclk[gdi]), .prst_n(prst_n[gdi]),
				.d_we(dc_d_we[gdi]), .d_idx(dc_d_idx), .d_wdata(dc_d_wdata), .d_wmask(dc_d_wmask),
				.d_ridx(dc_d_ridx), .d_rdata(dc_d_rdata[gdi*32 +: 32]),
				.flip_valid(dc_flip_valid[gdi]), .flip_plane(dc_flip_plane), .flip_base(dc_flip_base),
				.taken(dc_taken[gdi*2 +: 2]), .taken_cancel(dc_taken_cancel[gdi*2 +: 2]), .pending(dc_pending[gdi*2 +: 2]),
				.dc_err(dc_err[gdi*2 +: 2]), .idle(dc_idle[gdi]), .frame_count(dc_frame_count[gdi*32 +: 32]),
				.ev_vblank(dc_vsync[gdi]), .ev_error(dc_ev_error[gdi]), .ev_hotplug(dc_ev_hotplug[gdi]),
				.irq_display(dc_irq_display[gdi]),
				.pclk_sel(pclk_sel[gdi]), .pclk_khz(dc_pclk_khz_v[gdi*32 +: 32]),
				.dc_urgent(dc_urgent_v[gdi]), .dc_panic(dc_panic_v[gdi]),
				.req_valid(dc_req_valid[gdi]), .req_ready(dc_req_ready[gdi]),
				.req_write(dc_req_write[gdi]), .req_line(dc_req_line[gdi*LA_W +: LA_W]),
				.req_be(dc_req_be[gdi*LINE_BYTES +: LINE_BYTES]),
				.req_wdata(dc_req_wdata[gdi*LINE_BITS +: LINE_BITS]),
				.req_tag(dc_req_tag[gdi*8 +: 8]),
				.rsp_valid(dc_rsp_valid[gdi]), .rsp_write(dc_rsp_write),
				.rsp_tag(dc_rsp_tag),
				.rsp_rdata(dc_rsp_rdata),
				.rsp_error(dc_rsp_error),
				.tmds(tmds[gdi*30 +: 30]), .px_rgb(px_rgb[gdi*24 +: 24]),
				.px_de(px_de[gdi]), .px_hs(px_hs[gdi]), .px_vs(px_vs[gdi]),
				.scl_t(scl_t[gdi]), .scl_i(scl_i[gdi]), .sda_t(sda_t[gdi]), .sda_i(sda_i[gdi]),
				.hpd_i(1'b1)
			);
		end
		atg_dc_amb_mux #(
			.ADDR_W(MC_ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
			.N(NUM_DC), .ID_W(3)
		) u_dc_amb_mux (
			.clk(clk), .rst_n(rst_n),
			.i_req_valid(dc_req_valid), .i_req_ready(dc_req_ready),
			.i_req_write(dc_req_write), .i_req_line(dc_req_line),
			.i_req_be(dc_req_be), .i_req_wdata(dc_req_wdata), .i_req_tag(dc_req_tag),
			.i_rsp_valid(dc_rsp_valid), .i_rsp_write(dc_rsp_write),
			.i_rsp_tag(dc_rsp_tag), .i_rsp_rdata(dc_rsp_rdata), .i_rsp_error(dc_rsp_error),
			.o_req_valid(c_req_valid[C_DC]), .o_req_ready(c_req_ready[C_DC]),
			.o_req_write(c_req_write[C_DC]), .o_req_line(c_req_line[C_DC*LA_W +: LA_W]),
			.o_req_be(c_req_be[C_DC*LINE_BYTES +: LINE_BYTES]),
			.o_req_wdata(c_req_wdata[C_DC*LINE_BITS +: LINE_BITS]),
			.o_req_tag(c_req_tag[C_DC*8 +: 8]),
			.o_rsp_valid(rsp_valid[C_DC]), .o_rsp_write(rsp_write_v[C_DC]),
			.o_rsp_tag(rsp_tag_v[C_DC*8 +: 8]),
			.o_rsp_rdata(rsp_rdata_v[C_DC*LINE_BITS +: LINE_BITS]),
			.o_rsp_error(rsp_error_v[C_DC])
		);
		assign dc_urgent = |dc_urgent_v;
		assign dc_panic  = |dc_panic_v;
		wire unused_dc_khz = &{1'b0, dc_pclk_khz_v};
	end else begin : g_no_dc
		assign dc_urgent = 1'b0;
		assign dc_panic = 1'b0;
		assign dc_vsync = {NUM_DC{1'b0}};
		assign dc_ev_error = {NUM_DC{1'b0}};
		assign dc_ev_hotplug = {NUM_DC{1'b0}};
		assign dc_irq_display = {NUM_DC{1'b0}};
		assign dc_idle = {NUM_DC{1'b1}};
		assign dc_d_rdata = {(NUM_DC*32){1'b0}};
		assign dc_frame_count = {(NUM_DC*32){1'b0}};
		assign dc_taken = {(NUM_DC*2){1'b0}};
		assign dc_taken_cancel = {(NUM_DC*2){1'b0}};
		assign dc_pending = {(NUM_DC*2){1'b0}};
		assign pclk_sel = {NUM_DC{1'b0}};
		assign tmds = {(NUM_DC*30){1'b0}};
		assign px_rgb = {(NUM_DC*24){1'b0}};
		assign px_de = {NUM_DC{1'b0}};
		assign px_hs = {NUM_DC{1'b0}};
		assign px_vs = {NUM_DC{1'b0}};
		assign scl_t = {NUM_DC{1'b1}};
		assign sda_t = {NUM_DC{1'b1}};
		wire unused_no_dc = &{1'b0, pclk, prst_n, scl_i, sda_i, dc_d_we, dc_d_idx, dc_d_ridx,
			dc_d_wdata, dc_d_wmask, dc_flip_valid, dc_flip_plane, dc_flip_base, dc_err};
	end

	if (HAS_DISP == 0 && EXT_CLIENT != 0) begin : g_ext
		assign c_req_valid[C_EXT] = x_req_valid;
		assign x_req_ready = c_req_ready[C_EXT];
		assign c_req_write[C_EXT] = x_req_write;
		wire [63:0] ext_req_line64 = {{(64-(32-LINE_SHIFT)){1'b0}}, x_req_line};
		assign c_req_line[C_EXT*LA_W +: LA_W] = ext_req_line64[LA_W-1:0];
		assign c_req_be[C_EXT*LINE_BYTES +: LINE_BYTES] = x_req_be;
		assign c_req_wdata[C_EXT*LINE_BITS +: LINE_BITS] = x_req_wdata;
		assign c_req_tag[C_EXT*8 +: 8] = x_req_tag;
		assign x_rsp_valid = rsp_valid[C_EXT];
		assign x_rsp_write = rsp_write_v[C_EXT];
		assign x_rsp_tag = rsp_tag_v[C_EXT*8 +: 8];
		assign x_rsp_rdata = rsp_rdata_v[C_EXT*LINE_BITS +: LINE_BITS];
		assign x_rsp_error = rsp_error_v[C_EXT];
	end else begin : g_no_ext
		assign x_req_ready = 1'b0;
		assign x_rsp_valid = 1'b0;
		assign x_rsp_write = 1'b0;
		assign x_rsp_tag = 8'd0;
		assign x_rsp_rdata = {LINE_BITS{1'b0}};
		assign x_rsp_error = 1'b0;
		wire unused_ext = &{1'b0, x_req_valid, x_req_write, x_req_line, x_req_be, x_req_wdata,
			x_req_tag, HAS_DISP != 0 ? x_vsync : 1'b0};
	end
	endgenerate


	/* The SUs, Spine PT/warp/tex/export interconnect, and MC atomics. */
	localparam SU_HAS_GFX = (HAS_VF != 0) || (HAS_RX != 0) || (HAS_ROP != 0);
	localparam SU_SHARED_PT = (NSU > 1 && SU_HAS_GFX != 0) ? 1 : 0;
	localparam SU_PT_W = 1 + 3 + SU_GRP_W + 7 + SU_NPHYS + DW;
	localparam NSU_V = (NSU > 0) ? NSU : 1;

	genvar k, gs, gg, gl, gt;
	generate
	if (USE_STC) begin : g_stc
		wire stc_vl_avail_u, stc_fl_avail_u;
		wire [SU_WARP_W-1:0] stc_vl_slot_u, stc_fl_slot_u;
		wire [7:0] stc_vl_ptbase_u, stc_pt_done_u;
		wire [31:0] stc_pt_rdata_u;
		wire stc_t_req_valid, stc_t_req_write;
		wire [UNIT_LA_W-1:0] stc_t_req_line;
		wire [LINE_BYTES-1:0] stc_t_req_be;
		wire [LINE_BITS-1:0] stc_t_req_wdata;
		wire [7:0] stc_t_req_tag;

		assign spine_pt_scrub_busy = fpc_pt_scrub_busy;

		/* The STC's own PT outputs serve the VF and the RX only when the FPC
		 * has no PT. */
		if (FPC_HAS_PT == 0) begin : g_stc_pt
			assign vl_ptbase = stc_vl_ptbase_u;
			assign pt_rdata = stc_pt_rdata_u;
			assign pt_done = stc_pt_done_u;
		end else begin : g_stc_no_pt
			assign vl_ptbase = 8'd0;
			assign pt_rdata = 32'd0;
			assign pt_done = 8'd0;
			wire unused_stc_pt = &{1'b0, stc_vl_ptbase_u, stc_pt_rdata_u, stc_pt_done_u};
		end

		if (HAS_TU != 0) begin : g_stc_tu_amb
			assign u_req_valid[C_TU] = stc_t_req_valid;
			assign u_req_write[C_TU] = stc_t_req_write;
			assign u_req_line[C_TU*UNIT_LA_W +: UNIT_LA_W] = stc_t_req_line;
			assign u_req_be[C_TU*LINE_BYTES +: LINE_BYTES] = stc_t_req_be;
			assign u_req_wdata[C_TU*LINE_BITS +: LINE_BITS] = stc_t_req_wdata;
			assign u_req_tag[C_TU*8 +: 8] = stc_t_req_tag;
		end else begin : g_stc_notu_amb
			wire unused_stc_t = &{1'b0, stc_t_req_valid, stc_t_req_write, stc_t_req_line,
				stc_t_req_be, stc_t_req_wdata, stc_t_req_tag};
		end

`ifdef CFG_HAS_STG
		localparam integer STG_NSTC =
`ifdef CFG_NSTC
			`CFG_NSTC;
`else
			2;
`endif
		assign stc_vl_ptbase_u = 8'd0;
		assign stc_pt_rdata_u  = 32'd0;
		assign stc_pt_done_u   = 8'd0;
		assign stc_t_req_valid = 1'b0;
		assign stc_t_req_write = 1'b0;
		assign stc_t_req_line  = {UNIT_LA_W{1'b0}};
		assign stc_t_req_be    = {LINE_BYTES{1'b0}};
		assign stc_t_req_wdata = {LINE_BITS{1'b0}};
		assign stc_t_req_tag   = 8'd0;
		assign su_fsm_v[3:0]   = 4'd0;
		assign su_scrub_v[0]   = 1'b0;
		assign tu_busy         = 1'b0;
		assign tu_dt_fault     = 1'b0;
		assign tu_dt_fault_addr = 64'd0;
		assign su_mesh_valid   = 1'b0;
		assign su_mesh_tri     = 702'd0;
		assign su_mesh_last    = 1'b0;
		assign su_mesh_id      = 16'd0;
`ifdef CFG_HAS_GPC
		localparam integer GPC_CTRL_W = 148;
		localparam integer GPC_MSG_W  = 808;
		wire [GPC_NGPC-1:0] g_ctrl_valid;
		wire [GPC_NGPC*GPC_CTRL_W-1:0] g_ctrl_msg;
		wire [GPC_NGPC*8-1:0] g_ctrl_seq;
		wire [GPC_NGPC-1:0] g_sts_valid, g_sts_vf_busy, g_sts_rx_busy, g_sts_rop_busy, g_sts_su_busy, g_sts_scrub_busy;
		wire [GPC_NGPC*8-1:0] g_sts_seq;
		wire [GPC_NGPC*40-1:0] g_sts_occ;
		wire [GPC_NGPC-1:0] g_flt_valid, g_flt_wr;
		wire [GPC_NGPC*3-1:0] g_flt_unit, g_flt_stage;
		wire [GPC_NGPC*4-1:0] g_flt_kind;
		wire [GPC_NGPC*32-1:0] g_flt_addr;
		wire gpc_scrub_busy, gpc_cpt_stall;
		wire gpc_flt_valid, gpc_flt_wr;
		wire [2:0] gpc_flt_unit, gpc_flt_stage;
		wire [3:0] gpc_flt_kind;
		wire [31:0] gpc_flt_addr;

		assign stc_vl_slot_u   = {SU_WARP_W{1'b0}};
		assign stc_vl_avail_u  = 1'b0;
		assign stc_fl_slot_u   = {SU_WARP_W{1'b0}};
		assign stc_fl_avail_u  = 1'b0;
		assign fpc_pt_exp_valid = 1'b0;
		assign fpc_pt_exp_end   = 1'b0;
		assign fpc_pt_exp_blk   = 3'd0;
		assign fpc_pt_exp_grp   = {SU_GRP_W{1'b0}};
		assign fpc_pt_exp_word  = 7'd0;
		assign fpc_pt_exp_mask  = {SU_NPHYS{1'b0}};
		assign fpc_pt_exp_data  = {DW{1'b0}};
		assign su_ex_valid      = 1'b0;
		assign su_ex_seq        = 16'd0;
		assign su_ex_xy         = 32'd0;
		assign su_ex_mask       = 4'd0;
		assign su_ex_color      = 512'd0;
		assign su_ex_color1     = 512'd0;
		assign su_ex_has_src1   = 1'b0;
		assign su_ex_depth      = 128'd0;
		assign su_ex_last       = 1'b0;
		assign su_ex_aux        = 167'd0;

		atg_g_cpt #(.NGPC(GPC_NGPC), .CTRL_W(GPC_CTRL_W)) u_gcpt (
			.clk(clk), .rst_n(core_rst_n),
			.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
			.draw_kick(draw_kick), .raw_kick(raw_kick), .cs_kick(cs_kick),
			.cs_mesh(cs_mesh), .lc_kick(lc_kick), .inv(inv), .scrub(prot_scrub),
			.inval_l2(tlb_flush_valid || (|inv) || prot_scrub), .occ_clear(occ_clear),
			.desc_bind_valid(cp_desc_bind_valid), .desc_bind_cs(cp_desc_bind_cs),
			.desc_bind_kind({2'd0, cp_desc_bind_kind}), .desc_bind_set({1'b0, cp_desc_bind_set}),
			.desc_bind_va(cp_desc_bind_va), .desc_bind_size(cp_desc_bind_size),
			.desc_inval(tu_desc_inval), .sess_abort(sess_abort), .flush_hint(cp_rop_wait),
			.vf_busy(vf_busy), .rx_busy(rx_busy), .rop_busy(rop_busy),
			.su_busy(su_busy_v[0]), .scrub_busy(gpc_scrub_busy),
			.occ_count(occ_count), .cpt_stall(gpc_cpt_stall),
			.fault_valid(gpc_flt_valid), .fault_unit(gpc_flt_unit),
			.fault_kind(gpc_flt_kind), .fault_addr(gpc_flt_addr),
			.fault_stage(gpc_flt_stage), .fault_wr(gpc_flt_wr),
			.g_ctrl_valid(g_ctrl_valid), .g_ctrl_msg(g_ctrl_msg), .g_ctrl_seq(g_ctrl_seq),
			.g_sts_valid(g_sts_valid), .g_sts_seq(g_sts_seq),
			.g_sts_vf_busy(g_sts_vf_busy), .g_sts_rx_busy(g_sts_rx_busy),
			.g_sts_rop_busy(g_sts_rop_busy), .g_sts_su_busy(g_sts_su_busy),
			.g_sts_scrub_busy(g_sts_scrub_busy), .g_sts_occ(g_sts_occ),
			.g_flt_valid(g_flt_valid), .g_flt_unit(g_flt_unit), .g_flt_kind(g_flt_kind),
			.g_flt_addr(g_flt_addr), .g_flt_stage(g_flt_stage), .g_flt_wr(g_flt_wr)
		);

		assign su_fault_v[0] = gpc_flt_valid;
		assign su_fault_kind_v[7:0] = {4'd0, gpc_flt_kind};
		assign su_fault_addr_v[63:0] = {32'd0, gpc_flt_addr};
		assign su_fault_stage_v[3:0] = {1'b0, gpc_flt_stage};
		assign su_fault_wr_v[0] = gpc_flt_wr;

		wire [GPC_NGPC-1:0] pr_tx_valid, pr_tx_ready, pr_rx_valid, pr_lret_valid, pr_lret_ready, pr_tx_ret_valid;
		wire [GPC_NGPC*GPC_NGPC-1:0] pr_tx_dst_mask;
		wire [GPC_NGPC*GPC_MSG_W-1:0] pr_tx_msg, pr_rx_msg;
		wire [GPC_NGPC*GPC_W-1:0] pr_rx_src, pr_lret_dst, pr_tx_ret_dst;

		atg_primring #(.NGPC(GPC_NGPC), .GPC_W(GPC_W), .MSG_W(GPC_MSG_W)) u_primring (
			.clk(clk), .rst_n(core_rst_n), .sess_abort(sess_abort),
			.tx_valid(pr_tx_valid), .tx_ready(pr_tx_ready),
			.tx_dst_mask(pr_tx_dst_mask), .tx_msg(pr_tx_msg),
			.rx_valid(pr_rx_valid), .rx_src(pr_rx_src), .rx_msg(pr_rx_msg),
			.lret_valid(pr_lret_valid), .lret_ready(pr_lret_ready), .lret_dst(pr_lret_dst),
			.tx_ret_valid(pr_tx_ret_valid), .tx_ret_dst(pr_tx_ret_dst)
		);

		genvar gg;
		for (gg = 0; gg < GPC_NGPC; gg = gg + 1) begin : g_gpc
			localparam integer GM = C_SU + 3 * gg + 0;
			localparam integer GV = C_SU + 3 * gg + 1;
			localparam integer GR = C_SU + 3 * gg + 2;
			atg_gpc #(
				.NGPC(GPC_NGPC), .GPC_W(GPC_W), .MSG_W(GPC_MSG_W), .CTRL_W(GPC_CTRL_W),
				.NSTC(STG_NSTC), .NPHYS(SU_NPHYS), .BEAT_W(SU_BEAT_W),
				.NWARPS(SU_NWARPS), .WARP_W(SU_WARP_W), .GRP_W(SU_GRP_W),
				.NREGS(SU_NREGS), .SB_ENTRIES(SU_SB_ENTRIES), .SBE_W(SU_SBE_W),
				.FRAG_RESERVE(SU_FRAG_RESERVE), .PACKED(SU_PACKED),
				.PK_SHARED(SU_PK_SHARED), .SUBGROUP(SU_SUBGROUP),
				.MS4((HAS_RX != 0 && HAS_ROP != 0) ? MS4 : 0),
				.HAS_MESH((HAS_VF != 0 && HAS_RX != 0 && HAS_ROP != 0) ? HAS_MESH : 0),
				.LDS_BYTES(SU_LDS_BYTES), .PT_ENTRIES(SU_PT_ENTRIES), .VARY_WORDS(SU_VARY_WORDS),
				.ADDR_W(UNIT_ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
				.MRT_COUNT((HAS_VF != 0 && HAS_RX != 0 && HAS_ROP != 0) ? MRT_COUNT : 4'd0),
				.DUAL_SOURCE((HAS_ROP != 0) ? ROP_DUAL_SOURCE : 0),
				.HAS_VF(HAS_VF), .HAS_RX(HAS_RX), .HAS_ROP(HAS_ROP),
				.HAS_TU(HAS_TU != 0 ? 1 : 0), .SKIP_EMPTY(SU_SKIP_EMPTY), .GHCI_MINOR(GHCI_MINOR),
				.RX_ENABLE_MSAA(RX_ENABLE_MSAA), .RX_MSAA_SAMPLES(RX_MSAA_SAMPLES),
				.RX_ENABLE_EARLY_Z(RX_ENABLE_EARLY_Z), .RX_COARSE_SCAN(RX_COARSE_SCAN),
				.RX_ENABLE_CPOLY(RX_ENABLE_CPOLY), .RX_ENABLE_MULTIVIEWPORT(RX_ENABLE_MULTIVIEWPORT),
				.MAX_VIEWPORTS(MAX_VIEWPORTS), .MAX_FB_LAYERS(MAX_FB_LAYERS),
				.ROP_STENCIL(ROP_STENCIL), .ROP_ENABLE_DEPTH32F(ROP_ENABLE_DEPTH32F),
				.ROP_ENABLE_DEPTH24_S8(ROP_ENABLE_DEPTH24_S8), .ROP_ENABLE_DEPTH16(ROP_ENABLE_DEPTH16),
				.HAS_ROP_FBLEND(HAS_ROP_FBLEND), .HAS_ROP_PACK(HAS_ROP_PACK),
				.HAS_FMT_RGB565(HAS_FMT_RGB565), .ENABLE_DEPTH_BOUNDS(ENABLE_DEPTH_BOUNDS),
				.HAS_DS_CACHE(HAS_DS_CACHE),
				.ENABLE_DISPATCH_BASE(ENABLE_DISPATCH_BASE), .ENABLE_MULTIVIEW(ENABLE_MULTIVIEW),
				.ENABLE_NON_UNIFORM_TEX_IDX(ENABLE_NON_UNIFORM_TEX_IDX),
				.ENABLE_ZERO_INIT_WG_MEM(ENABLE_ZERO_INIT_WG_MEM),
				.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT), .ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
				.ENABLE_SHADER_INT8(ENABLE_SHADER_INT8), .ENABLE_INT64_ATOMIC(ENABLE_INT64_ATOMIC),
				.ENABLE_INT_DOT_PRODUCT(ENABLE_INT_DOT_PRODUCT),
				.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL),
				.TU_BILINEAR(TU_BILINEAR != 0), .HAS_FFILT(HAS_FFILT != 0),
				.TU_ENABLE_ETC2(HAS_ETC != 0 && HAS_FFILT != 0),
				.TU_ENABLE_ARRAY(HAS_TEX_ARRAY != 0), .TU_ENABLE_3D_CUBE(HAS_TEX_3D_CUBE != 0),
				.TU_ENABLE_MIPMAP(HAS_TEX_MIPMAP != 0),
				.TU_ENABLE_TRILINEAR((HAS_TEX_MIPMAP != 0) && (HAS_TEX_TRILINEAR != 0)),
				.TU_ENABLE_BC(TU_ENABLE_BC != 0 && HAS_FFILT != 0),
				.TU_ENABLE_BC6H(TU_ENABLE_BC6H != 0 && TU_ENABLE_BC != 0 && HAS_FFILT != 0),
				.TU_ENABLE_BC7(TU_ENABLE_BC7 != 0 && TU_ENABLE_BC != 0 && HAS_FFILT != 0),
				.TU_ENABLE_ANISO(TU_ENABLE_ANISO != 0),
				.TU_ENABLE_SEAMLESS_CUBE(TU_ENABLE_SEAMLESS_CUBE != 0),
				.TU_ENABLE_MSAA(RX_ENABLE_MSAA != 0),
				.TU_NEAREST_ONLY(TU_NEAREST_ONLY != 0), .TU_ONE_TAP(TU_ONE_TAP != 0),
				.ENABLE_TEXEL_BUFFER(ENABLE_TEXEL_BUFFER),
				.TU_ENABLE_ASTC(HAS_ASTC_EFF), .TU_ENABLE_ASTC_HDR(HAS_ASTC_HDR_EFF),
				.ENABLE_SAMPLER_MINMAX(ENABLE_SAMPLER_MINMAX),
				.ENABLE_MIRROR_CLAMP_TO_EDGE(ENABLE_MIRROR_CLAMP_TO_EDGE),
				.TU_ENABLE_SAMPLER_YCBCR(HAS_YCBCR_EFF),
				.TU_ENABLE_DEPTH32F_S8((ROP_ENABLE_DEPTH32F_S8 != 0) && (ROP_ENABLE_DEPTH32F != 0) && (ROP_STENCIL != 0) && (HAS_ROP != 0)),
				.TU_ENABLE_STENCIL8((ROP_ENABLE_STENCIL8 != 0) && (ROP_STENCIL != 0) && (HAS_ROP != 0))
			) u_gpc (
				.clk(clk), .rst_n(core_rst_n),
				.ctrl_valid(g_ctrl_valid[gg]), .ctrl_msg(g_ctrl_msg[gg*GPC_CTRL_W +: GPC_CTRL_W]),
				.ctrl_seq(g_ctrl_seq[gg*8 +: 8]),
				.sts_valid(g_sts_valid[gg]), .sts_seq(g_sts_seq[gg*8 +: 8]),
				.sts_vf_busy(g_sts_vf_busy[gg]), .sts_rx_busy(g_sts_rx_busy[gg]),
				.sts_rop_busy(g_sts_rop_busy[gg]), .sts_su_busy(g_sts_su_busy[gg]),
				.sts_scrub_busy(g_sts_scrub_busy[gg]), .sts_occ(g_sts_occ[gg*40 +: 40]),
				.flt_valid(g_flt_valid[gg]), .flt_unit(g_flt_unit[gg*3 +: 3]),
				.flt_kind(g_flt_kind[gg*4 +: 4]), .flt_addr(g_flt_addr[gg*32 +: 32]),
				.flt_stage(g_flt_stage[gg*3 +: 3]), .flt_wr(g_flt_wr[gg]),
				.pr_tx_valid(pr_tx_valid[gg]), .pr_tx_ready(pr_tx_ready[gg]),
				.pr_tx_dst_mask(pr_tx_dst_mask[gg*GPC_NGPC +: GPC_NGPC]),
				.pr_tx_msg(pr_tx_msg[gg*GPC_MSG_W +: GPC_MSG_W]),
				.pr_rx_valid(pr_rx_valid[gg]), .pr_rx_src(pr_rx_src[gg*GPC_W +: GPC_W]),
				.pr_rx_msg(pr_rx_msg[gg*GPC_MSG_W +: GPC_MSG_W]),
				.pr_lret_valid(pr_lret_valid[gg]), .pr_lret_ready(pr_lret_ready[gg]),
				.pr_lret_dst(pr_lret_dst[gg*GPC_W +: GPC_W]),
				.pr_tx_ret_valid(pr_tx_ret_valid[gg]), .pr_tx_ret_dst(pr_tx_ret_dst[gg*GPC_W +: GPC_W]),
				.v_req_valid(u_req_valid[GV]), .v_req_ready(u_req_ready[GV]), .v_req_write(u_req_write[GV]),
				.v_req_line(u_req_line[GV*UNIT_LA_W +: UNIT_LA_W]), .v_req_be(u_req_be[GV*LINE_BYTES +: LINE_BYTES]),
				.v_req_wdata(u_req_wdata[GV*LINE_BITS +: LINE_BITS]), .v_req_tag(u_req_tag[GV*8 +: 8]),
				.v_rsp_valid(u_rsp_valid[GV]), .v_rsp_write(u_rsp_write[GV]), .v_rsp_tag(u_rsp_tag[GV*8 +: 8]),
				.v_rsp_rdata(u_rsp_rdata[GV*LINE_BITS +: LINE_BITS]), .v_rsp_error(u_rsp_error[GV]),
				.r_req_valid(u_req_valid[GR]), .r_req_ready(u_req_ready[GR]), .r_req_write(u_req_write[GR]),
				.r_req_line(u_req_line[GR*UNIT_LA_W +: UNIT_LA_W]), .r_req_be(u_req_be[GR*LINE_BYTES +: LINE_BYTES]),
				.r_req_wdata(u_req_wdata[GR*LINE_BITS +: LINE_BITS]), .r_req_tag(u_req_tag[GR*8 +: 8]),
				.r_rsp_valid(u_rsp_valid[GR]), .r_rsp_write(u_rsp_write[GR]), .r_rsp_tag(u_rsp_tag[GR*8 +: 8]),
				.r_rsp_rdata(u_rsp_rdata[GR*LINE_BITS +: LINE_BITS]), .r_rsp_error(u_rsp_error[GR]),
				.m_req_valid(u_req_valid[GM]), .m_req_ready(u_req_ready[GM]), .m_req_write(u_req_write[GM]),
				.m_req_line(u_req_line[GM*UNIT_LA_W +: UNIT_LA_W]), .m_req_be(u_req_be[GM*LINE_BYTES +: LINE_BYTES]),
				.m_req_wdata(u_req_wdata[GM*LINE_BITS +: LINE_BITS]), .m_req_tag(u_req_tag[GM*8 +: 8]),
				.m_rsp_valid(u_rsp_valid[GM]), .m_rsp_write(u_rsp_write[GM]), .m_rsp_tag(u_rsp_tag[GM*8 +: 8]),
				.m_rsp_rdata(u_rsp_rdata[GM*LINE_BITS +: LINE_BITS]), .m_rsp_error(u_rsp_error[GM]),
				.m_rsp_nocache(u_rsp_nocache[GM]),
				.mc_inv_valid(stg_mc_inv_valid), .mc_inv_line(stg_mc_inv_line[UNIT_LA_W-1:0])
			);
		end
`else
		wire stg_abort_empty_u;
		atg_stg #(
			.NSTC(STG_NSTC),
			.NPHYS(SU_NPHYS), .BEAT_W(SU_BEAT_W), .NWARPS(SU_NWARPS), .WARP_W(SU_WARP_W), .GRP_W(SU_GRP_W),
			.NREGS(SU_NREGS), .SB_ENTRIES(SU_SB_ENTRIES), .SBE_W(SU_SBE_W),
			.FRAG_RESERVE(SU_FRAG_RESERVE), .PACKED(SU_PACKED),
			.PK_SHARED(SU_PK_SHARED), .SUBGROUP(SU_SUBGROUP),
			.MS4((HAS_RX != 0 && HAS_ROP != 0) ? MS4 : 0),
			.HAS_MESH((HAS_VF != 0 && HAS_RX != 0 && HAS_ROP != 0) ? HAS_MESH : 0),
			.LDS_BYTES(SU_LDS_BYTES), .PT_ENTRIES(SU_PT_ENTRIES), .VARY_WORDS(SU_VARY_WORDS),
			.ADDR_W(UNIT_ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
			.MRT_COUNT((HAS_VF != 0 && HAS_RX != 0 && HAS_ROP != 0) ? MRT_COUNT : 4'd0),
			.DUAL_SOURCE((HAS_ROP != 0) ? ROP_DUAL_SOURCE : 0),
			.HAS_GFX(SU_HAS_GFX ? 1 : 0), .HAS_TU(HAS_TU != 0 ? 1 : 0),
			.SKIP_EMPTY(SU_SKIP_EMPTY), .GHCI_MINOR(GHCI_MINOR),
			.ENABLE_DISPATCH_BASE(ENABLE_DISPATCH_BASE),
			.ENABLE_MULTIVIEW(ENABLE_MULTIVIEW),
			.ENABLE_NON_UNIFORM_TEX_IDX(ENABLE_NON_UNIFORM_TEX_IDX),
			.ENABLE_ZERO_INIT_WG_MEM(ENABLE_ZERO_INIT_WG_MEM),
			.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT),
			.ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
			.ENABLE_SHADER_INT8(ENABLE_SHADER_INT8),
			.ENABLE_INT64_ATOMIC(ENABLE_INT64_ATOMIC),
			.ENABLE_INT_DOT_PRODUCT(ENABLE_INT_DOT_PRODUCT),
			.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL),
			.TU_BILINEAR(TU_BILINEAR != 0),
			.HAS_FFILT(HAS_FFILT != 0),
			.TU_ENABLE_ETC2(HAS_ETC != 0 && HAS_FFILT != 0),
			.TU_ENABLE_ARRAY(HAS_TEX_ARRAY != 0),
			.TU_ENABLE_3D_CUBE(HAS_TEX_3D_CUBE != 0),
			.TU_ENABLE_MIPMAP(HAS_TEX_MIPMAP != 0),
			.TU_ENABLE_TRILINEAR((HAS_TEX_MIPMAP != 0) && (HAS_TEX_TRILINEAR != 0)),
			.TU_ENABLE_BC(TU_ENABLE_BC != 0 && HAS_FFILT != 0),
			.TU_ENABLE_BC6H(TU_ENABLE_BC6H != 0 && TU_ENABLE_BC != 0 && HAS_FFILT != 0),
			.TU_ENABLE_BC7(TU_ENABLE_BC7 != 0 && TU_ENABLE_BC != 0 && HAS_FFILT != 0),
			.TU_ENABLE_ANISO(TU_ENABLE_ANISO != 0),
			.TU_ENABLE_SEAMLESS_CUBE(TU_ENABLE_SEAMLESS_CUBE != 0),
			.TU_ENABLE_MSAA(RX_ENABLE_MSAA != 0),
			.TU_NEAREST_ONLY(TU_NEAREST_ONLY != 0),
			.TU_ONE_TAP(TU_ONE_TAP != 0),
			.ENABLE_TEXEL_BUFFER(ENABLE_TEXEL_BUFFER),
			.TU_ENABLE_ASTC(HAS_ASTC_EFF),
			.TU_ENABLE_ASTC_HDR(HAS_ASTC_HDR_EFF),
			.ENABLE_SAMPLER_MINMAX(ENABLE_SAMPLER_MINMAX),
			.ENABLE_MIRROR_CLAMP_TO_EDGE(ENABLE_MIRROR_CLAMP_TO_EDGE),
			.TU_ENABLE_SAMPLER_YCBCR(HAS_YCBCR_EFF),
			.TU_ENABLE_DEPTH32F_S8((ROP_ENABLE_DEPTH32F_S8 != 0) && (ROP_ENABLE_DEPTH32F != 0) && (ROP_STENCIL != 0) && (HAS_ROP != 0)),
			.TU_ENABLE_STENCIL8((ROP_ENABLE_STENCIL8 != 0) && (ROP_STENCIL != 0) && (HAS_ROP != 0)),
			.STC_TU_PIPE(0)
		) u_stg (
			.clk(clk), .rst_n(core_rst_n), .sess_abort(sess_abort),
			.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
			.cs_kick(cs_kick), .cs_mesh(cs_mesh), .lc_kick(lc_kick), .inv(inv), .scrub(prot_scrub),
			.inval_l2(tlb_flush_valid || (|inv) || prot_scrub),
			.desc_bind_valid(cp_desc_bind_valid), .desc_bind_cs(cp_desc_bind_cs),
			.desc_bind_kind(cp_desc_bind_kind), .desc_bind_set(cp_desc_bind_set),
			.desc_bind_va(cp_desc_bind_va), .desc_bind_size(cp_desc_bind_size),
			.desc_inval(tu_desc_inval),
			.vl_req(vl_req), .vl_gnt(vl_gnt), .vl_slot(stc_vl_slot_u),
			.vl_ptbase(), .vl_avail(stc_vl_avail_u),
			.vl_we(vl_we), .vl_reg(vl_reg), .vl_lane(vl_lane),
`ifdef CFG_HAS_STG
			.vl_lmask(vl_lmask),
`endif
			.vl_data(vl_data),
			.vl_go(vl_go), .vl_mask(vl_mask), .vl_go_ptbase(fpc_vl_go_ptbase),
			.fl_req(fl_req), .fl_gnt(fl_gnt), .fl_slot(stc_fl_slot_u),
			.fl_avail(stc_fl_avail_u),
			.fl_we(fl_we), .fl_reg(fl_reg), .fl_lane(fl_lane),
`ifdef CFG_HAS_STG
			.fl_lmask(fl_lmask),
`endif
			.fl_data(fl_data),
			.fl_pw_we(fl_pw_we), .fl_pw_addr(fl_pw_addr), .fl_pw_data(fl_pw_data),
			.fl_go(fl_go), .fl_mask(fl_mask), .fl_info(fl_info),
			.pt_exp_valid(fpc_pt_exp_valid), .pt_exp_ready(FPC_HAS_PT != 0 ? fpc_pt_exp_ready : 1'b1),
			.pt_exp_end(fpc_pt_exp_end), .pt_exp_blk(fpc_pt_exp_blk),
			.pt_exp_grp(fpc_pt_exp_grp), .pt_exp_word(fpc_pt_exp_word),
			.pt_exp_mask(fpc_pt_exp_mask), .pt_exp_data(fpc_pt_exp_data),
			.ex_valid(su_ex_valid), .ex_ready(su_ex_ready),
			.ex_seq(su_ex_seq), .ex_xy(su_ex_xy),
			.ex_mask(su_ex_mask), .ex_color(su_ex_color), .ex_color1(su_ex_color1),
			.ex_has_src1(su_ex_has_src1), .ex_depth(su_ex_depth),
			.ex_last(su_ex_last), .ex_next(ex_next), .ex_aux(su_ex_aux),
			.m_req_valid(u_req_valid[C_SU]), .m_req_ready(u_req_ready[C_SU]),
			.m_req_write(u_req_write[C_SU]), .m_req_line(u_req_line[C_SU*UNIT_LA_W +: UNIT_LA_W]),
			.m_req_be(u_req_be[C_SU*LINE_BYTES +: LINE_BYTES]),
			.m_req_wdata(u_req_wdata[C_SU*LINE_BITS +: LINE_BITS]),
			.m_req_tag(u_req_tag[C_SU*8 +: 8]),
			.m_rsp_valid(u_rsp_valid[C_SU]), .m_rsp_write(u_rsp_write[C_SU]), .m_rsp_tag(u_rsp_tag[C_SU*8 +: 8]),
			.m_rsp_rdata(u_rsp_rdata[C_SU*LINE_BITS +: LINE_BITS]), .m_rsp_error(u_rsp_error[C_SU]),
			.m_rsp_nocache(u_rsp_nocache[C_SU]),
			.mc_inv_valid(stg_mc_inv_valid), .mc_inv_line(stg_mc_inv_line[UNIT_LA_W-1:0]),
			.stg_busy(su_busy_v[0]), .stg_abort_empty(stg_abort_empty_u),
			.stg_fault(su_fault_v[0]), .stg_fault_kind(su_fault_kind_v[7:0]),
			.stg_fault_addr(su_fault_addr_v[63:0]), .stg_fault_stage(su_fault_stage_v[3:0]),
			.stg_fault_wr(su_fault_wr_v[0])
		);
`endif
`else
		atg_stc #(
			.NPHYS(SU_NPHYS), .NWARPS(SU_NWARPS), .WARP_W(SU_WARP_W), .GRP_W(SU_GRP_W),
			.NREGS(SU_NREGS), .SB_ENTRIES(SU_SB_ENTRIES), .SBE_W(SU_SBE_W), .NSU(NSU),
			.SU_INDEX(0), .FRAG_RESERVE(SU_FRAG_RESERVE), .PACKED(SU_PACKED),
			.PK_SHARED(SU_PK_SHARED), .SUBGROUP(SU_SUBGROUP),
			.MS4((HAS_RX != 0 && HAS_ROP != 0) ? MS4 : 0),
			.HAS_MESH((HAS_VF != 0 && HAS_RX != 0 && HAS_ROP != 0) ? HAS_MESH : 0),
			.LDS_BYTES(SU_LDS_BYTES), .PT_ENTRIES(SU_PT_ENTRIES), .VARY_WORDS(SU_VARY_WORDS),
			.ADDR_W(UNIT_ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
			.MRT_COUNT((HAS_VF != 0 && HAS_RX != 0 && HAS_ROP != 0) ? MRT_COUNT : 4'd0),
			.DUAL_SOURCE((HAS_ROP != 0) ? ROP_DUAL_SOURCE : 0),
			.SHARED_PT(FPC_HAS_PT), .HAS_GFX(SU_HAS_GFX ? 1 : 0), .HAS_TU(HAS_TU != 0 ? 1 : 0),
			.SKIP_EMPTY(SU_SKIP_EMPTY),
			.GHCI_MINOR(GHCI_MINOR),
			.ENABLE_DISPATCH_BASE(ENABLE_DISPATCH_BASE),
			.ENABLE_MULTIVIEW(ENABLE_MULTIVIEW),
			.ENABLE_NON_UNIFORM_TEX_IDX(ENABLE_NON_UNIFORM_TEX_IDX),
			.ENABLE_ZERO_INIT_WG_MEM(ENABLE_ZERO_INIT_WG_MEM),
			.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT),
			.ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
			.ENABLE_SHADER_INT8(ENABLE_SHADER_INT8),
			.ENABLE_INT64_ATOMIC(ENABLE_INT64_ATOMIC),
			.ENABLE_INT_DOT_PRODUCT(ENABLE_INT_DOT_PRODUCT),
			.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL),
			.TU_BILINEAR(TU_BILINEAR != 0),
			.HAS_FFILT(HAS_FFILT != 0),
			.TU_ENABLE_ETC2(HAS_ETC != 0 && HAS_FFILT != 0),
			.TU_ENABLE_ARRAY(HAS_TEX_ARRAY != 0),
			.TU_ENABLE_3D_CUBE(HAS_TEX_3D_CUBE != 0),
			.TU_ENABLE_MIPMAP(HAS_TEX_MIPMAP != 0),
			.TU_ENABLE_TRILINEAR((HAS_TEX_MIPMAP != 0) && (HAS_TEX_TRILINEAR != 0)),
			.TU_ENABLE_BC(TU_ENABLE_BC != 0 && HAS_FFILT != 0),
			.TU_ENABLE_BC6H(TU_ENABLE_BC6H != 0 && TU_ENABLE_BC != 0 && HAS_FFILT != 0),
			.TU_ENABLE_BC7(TU_ENABLE_BC7 != 0 && TU_ENABLE_BC != 0 && HAS_FFILT != 0),
			.TU_ENABLE_ANISO(TU_ENABLE_ANISO != 0),
			.TU_ENABLE_SEAMLESS_CUBE(TU_ENABLE_SEAMLESS_CUBE != 0),
			.TU_ENABLE_MSAA(RX_ENABLE_MSAA != 0),
			.TU_NEAREST_ONLY(TU_NEAREST_ONLY != 0),
			.TU_ONE_TAP(TU_ONE_TAP != 0),
			.ENABLE_TEXEL_BUFFER(ENABLE_TEXEL_BUFFER),
			.TU_ENABLE_ASTC(HAS_ASTC_EFF),
			.TU_ENABLE_ASTC_HDR(HAS_ASTC_HDR_EFF),
			.ENABLE_SAMPLER_MINMAX(ENABLE_SAMPLER_MINMAX),
			.ENABLE_MIRROR_CLAMP_TO_EDGE(ENABLE_MIRROR_CLAMP_TO_EDGE),
			.TU_ENABLE_SAMPLER_YCBCR(HAS_YCBCR_EFF),
			.TU_ENABLE_DEPTH32F_S8((ROP_ENABLE_DEPTH32F_S8 != 0) && (ROP_ENABLE_DEPTH32F != 0) && (ROP_STENCIL != 0) && (HAS_ROP != 0)),
			.TU_ENABLE_STENCIL8((ROP_ENABLE_STENCIL8 != 0) && (ROP_STENCIL != 0) && (HAS_ROP != 0)),
			.STC_TU_PIPE(0)
		) u_stc (
			.clk(clk), .rst_n(core_rst_n), .sess_abort(sess_abort),
			.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
			.cs_kick(cs_kick), .cs_mesh(cs_mesh), .lc_kick(lc_kick), .inv(inv), .scrub(prot_scrub),
			.desc_bind_valid(cp_desc_bind_valid), .desc_bind_cs(cp_desc_bind_cs),
			.desc_bind_kind(cp_desc_bind_kind), .desc_bind_set(cp_desc_bind_set),
			.desc_bind_va(cp_desc_bind_va), .desc_bind_size(cp_desc_bind_size),
			.desc_inval(tu_desc_inval),
			.vl_req(vl_req), .vl_gnt(vl_gnt), .vl_slot(stc_vl_slot_u),
			.vl_ptbase(stc_vl_ptbase_u), .vl_avail(stc_vl_avail_u),
			.vl_we(vl_we), .vl_reg(vl_reg), .vl_lane(vl_lane),
`ifdef CFG_HAS_STG
			.vl_lmask(vl_lmask),
`endif
			.vl_data(vl_data),
			.vl_go(vl_go), .vl_mask(vl_mask), .vl_go_ptbase(fpc_vl_go_ptbase),
			.fl_req(fl_req), .fl_gnt(fl_gnt), .fl_slot(stc_fl_slot_u),
			.fl_avail(stc_fl_avail_u),
			.fl_we(fl_we), .fl_reg(fl_reg), .fl_lane(fl_lane),
`ifdef CFG_HAS_STG
			.fl_lmask(fl_lmask),
`endif
			.fl_data(fl_data),
			.fl_pw_we(fl_pw_we), .fl_pw_addr(fl_pw_addr), .fl_pw_data(fl_pw_data),
			.fl_go(fl_go), .fl_mask(fl_mask), .fl_info(fl_info),
			.pt_rd(pt_rd), .pt_idx(pt_idx), .pt_word(pt_word), .pt_rdata(stc_pt_rdata_u),
			.pt_free(pt_free), .pt_free_idx(pt_free_idx), .pt_done(stc_pt_done_u),
			.pt_exp_valid(fpc_pt_exp_valid), .pt_exp_ready(FPC_HAS_PT != 0 ? fpc_pt_exp_ready : 1'b1),
			.pt_exp_end(fpc_pt_exp_end), .pt_exp_blk(fpc_pt_exp_blk),
			.pt_exp_grp(fpc_pt_exp_grp), .pt_exp_word(fpc_pt_exp_word),
			.pt_exp_mask(fpc_pt_exp_mask), .pt_exp_data(fpc_pt_exp_data),
			.ex_valid(su_ex_valid), .ex_ready(su_ex_ready),
			.ex_seq(su_ex_seq), .ex_xy(su_ex_xy),
			.ex_mask(su_ex_mask), .ex_color(su_ex_color), .ex_color1(su_ex_color1),
			.ex_has_src1(su_ex_has_src1), .ex_depth(su_ex_depth),
			.ex_last(su_ex_last), .ex_next(ex_next), .ex_aux(su_ex_aux),
			.mesh_valid(su_mesh_valid), .mesh_ready(su_mesh_ready), .mesh_tri(su_mesh_tri),
			.mesh_last(su_mesh_last), .mesh_id(su_mesh_id),
			.d_req_valid(u_req_valid[C_SU]), .d_req_ready(u_req_ready[C_SU]),
			.d_req_write(u_req_write[C_SU]), .d_req_line(u_req_line[C_SU*UNIT_LA_W +: UNIT_LA_W]),
			.d_req_be(u_req_be[C_SU*LINE_BYTES +: LINE_BYTES]),
			.d_req_wdata(u_req_wdata[C_SU*LINE_BITS +: LINE_BITS]),
			.d_req_tag(u_req_tag[C_SU*8 +: 8]),
			.d_rsp_valid(u_rsp_valid[C_SU]), .d_rsp_write(u_rsp_write[C_SU]), .d_rsp_tag(u_rsp_tag[C_SU*8 +: 8]),
			.d_rsp_rdata(u_rsp_rdata[C_SU*LINE_BITS +: LINE_BITS]), .d_rsp_error(u_rsp_error[C_SU]),
			.d_rsp_nocache(u_rsp_nocache[C_SU]),
			.i_req_valid(u_req_valid[C_SU + 1]), .i_req_ready(u_req_ready[C_SU + 1]),
			.i_req_write(u_req_write[C_SU + 1]), .i_req_line(u_req_line[(C_SU + 1)*UNIT_LA_W +: UNIT_LA_W]),
			.i_req_be(u_req_be[(C_SU + 1)*LINE_BYTES +: LINE_BYTES]),
			.i_req_wdata(u_req_wdata[(C_SU + 1)*LINE_BITS +: LINE_BITS]),
			.i_req_tag(u_req_tag[(C_SU + 1)*8 +: 8]),
			.i_rsp_valid(u_rsp_valid[C_SU + 1]), .i_rsp_write(u_rsp_write[C_SU + 1]),
			.i_rsp_tag(u_rsp_tag[(C_SU + 1)*8 +: 8]),
			.i_rsp_rdata(u_rsp_rdata[(C_SU + 1)*LINE_BITS +: LINE_BITS]),
			.i_rsp_error(u_rsp_error[C_SU + 1]),
			.t_req_valid(stc_t_req_valid),
			.t_req_ready(HAS_TU != 0 ? u_req_ready[C_TU] : 1'b0),
			.t_req_write(stc_t_req_write),
			.t_req_line(stc_t_req_line),
			.t_req_be(stc_t_req_be),
			.t_req_wdata(stc_t_req_wdata),
			.t_req_tag(stc_t_req_tag),
			.t_rsp_valid(HAS_TU != 0 ? u_rsp_valid[C_TU] : 1'b0),
			.t_rsp_write(HAS_TU != 0 ? u_rsp_write[C_TU] : 1'b0),
			.t_rsp_tag(HAS_TU != 0 ? u_rsp_tag[C_TU*8 +: 8] : 8'd0),
			.t_rsp_rdata(HAS_TU != 0 ? u_rsp_rdata[C_TU*LINE_BITS +: LINE_BITS] : {LINE_BITS{1'b0}}),
			.t_rsp_error(HAS_TU != 0 ? u_rsp_error[C_TU] : 1'b0),
			.su_busy(su_busy_v[0]), .su_fsm(su_fsm_v[3:0]), .su_scrub_busy(su_scrub_v[0]),
			.su_fault(su_fault_v[0]), .su_fault_kind(su_fault_kind_v[7:0]),
			.su_fault_addr(su_fault_addr_v[63:0]), .su_fault_stage(su_fault_stage_v[3:0]),
			.su_fault_wr(su_fault_wr_v[0]),
			.tu_busy(tu_busy), .tu_dt_fault(tu_dt_fault), .tu_dt_fault_addr(tu_dt_fault_addr)
		);
`endif

		/* The STC sends its atomics on its D$ port: none for the MC's atomic unit. */
		assign su_at_valid = 1'b0;
		assign su_at_op = 4'd0;
		assign su_at_addr = {(ATOM_PORTS*ATOM_AW){1'b0}};
		assign su_at_a = 32'd0;
		assign su_at_b = 32'd0;
		assign su_at_stage = 2'd0;

		wire unused_stc = &{1'b0, stc_vl_avail_u, stc_fl_avail_u, stc_vl_slot_u, stc_fl_slot_u,
			su_at_ready, at_rsp_valid, at_old, at_error};
	end else if (NSU > 0 && !SU_NOC_ACTIVE) begin : g_su_legacy_xbar
		/* Packed per-SU fabric vectors (flat crossbar for FPGA NSU <= 2) */
		wire [NSU_V-1:0] su_vl_req_v, su_vl_gnt_v, su_vl_avail_v, su_vl_we_v, su_vl_go_v;
		wire [NSU_V*8-1:0] su_vl_ptbase_v, su_vl_go_ptbase_v;
		wire [NSU_V*6-1:0] su_vl_reg_v;
		wire [NSU_V*5-1:0] su_vl_lane_v;
		wire [NSU_V*32-1:0] su_vl_data_v, su_vl_mask_v;

		wire [NSU_V-1:0] su_fl_req_v, su_fl_gnt_v, su_fl_avail_v, su_fl_we_v, su_fl_pw_we_v, su_fl_go_v;
		wire [NSU_V*6-1:0] su_fl_reg_v;
		wire [NSU_V*5-1:0] su_fl_lane_v;
		wire [NSU_V*32-1:0] su_fl_data_v, su_fl_pw_data_v, su_fl_mask_v;
		wire [NSU_V*12-1:0] su_fl_pw_addr_v;
		wire [NSU_V*96-1:0] su_fl_info_v;

		wire [NSU_V-1:0] su_pt_rd_v, su_pt_free_v;
		wire [NSU_V*8-1:0] su_pt_idx_v, su_pt_free_idx_v, su_pt_done_v;
		wire [NSU_V*7-1:0] su_pt_word_v;
		wire [NSU_V*32-1:0] su_pt_rdata_v;

		wire [NSU_V-1:0] su_pt_exp_valid_v, su_pt_exp_ready_v;
		wire [NSU_V*SU_PT_W-1:0] su_pt_exp_data_v;

		wire [NSU_V-1:0] su_tx_valid_v, su_tx_ready_v, su_tx_vs_v, su_tx_cs_v, su_tx_last_v;
		wire [NSU_V*8-1:0] su_tx_op_v;
		wire [NSU_V*16-1:0] su_tx_slot_v, su_tx_samp_slot_v;
		wire [NSU_V*4-1:0] su_tx_mask_v;
		wire [NSU_V*640-1:0] su_tx_coord_v;
		wire [NSU_V*12-1:0] su_tx_off_v;
		wire [NSU_V*16-1:0] su_tx_tag_v;
		wire [NSU_V-1:0] su_tr_valid_v, su_tr_ready_v, su_tr_last_v;
		wire [NSU_V*16-1:0] su_tr_tag_v;
		wire [NSU_V*512-1:0] su_tr_data_v;

		wire [NSU_V-1:0] su_ex_valid_v, su_ex_ready_v, su_ex_has_src1_v, su_ex_last_v;
		wire [NSU_V*16-1:0] su_ex_seq_v, su_ex_next_v;
		wire [NSU_V*32-1:0] su_ex_xy_v;
		wire [NSU_V*4-1:0] su_ex_mask_v;
		wire [NSU_V*512-1:0] su_ex_color_v, su_ex_color1_v;
		wire [NSU_V*128-1:0] su_ex_depth_v;
		wire [NSU_V*167-1:0] su_ex_aux_v;

	for (k = 0; k < NSU; k = k + 1) begin : g_su
		localparam CD = C_SU + 2 * k;
		localparam CI = C_SU + 2 * k + 1;
		wire s_vl_gnt, s_fl_gnt, s_vl_avail, s_fl_avail;
		wire s_tx_valid, s_tx_last, s_tr_ready, s_ex_valid, s_ex_last;
		wire s_pt_exp_valid, s_pt_exp_end;
		wire [2:0] s_pt_exp_blk;
		wire [SU_GRP_W-1:0] s_pt_exp_grp;
		wire [6:0] s_pt_exp_word;
		wire [SU_NPHYS-1:0] s_pt_exp_mask;
		wire [DW-1:0] s_pt_exp_data;
		wire s_mesh_valid, s_mesh_last;
		wire [701:0] s_mesh_tri;
		wire [15:0] s_mesh_id;
		wire [SU_WARP_W-1:0] s_vl_slot, s_fl_slot;
		wire [7:0] s_vl_ptbase, s_pt_done;
		wire [31:0] s_pt_rdata, s_ex_xy;
		wire [7:0] s_tx_op;
		wire [15:0] s_tx_slot, s_tx_samp_slot; wire [3:0] s_tx_mask, s_ex_mask;
		wire s_tx_vs, s_tx_cs;
		wire [639:0] s_tx_coord;
		wire [11:0] s_tx_off;
		wire [15:0] s_tx_tag, s_ex_seq;
		wire [511:0] s_ex_color, s_ex_color1;
		wire s_ex_has_src1;
		wire [127:0] s_ex_depth;
		wire [166:0] s_ex_aux;
		wire g0 = k == 0;
		wire        su_st_we_u;
		wire [8:0]  su_st_idx_u;
		wire [31:0] su_st_wdata_u;
		wire        su_cs_kick_u, su_cs_mesh_u, su_lc_kick_u, su_scrub_u, su_sess_abort_u;
		wire [3:0]  su_inv_u;
		wire        su_rst_n_u;
		atg_cp_st_pipe #(.IDX_W(9), .CTRL_W(9)) u_su_st_pipe (
			.clk(clk), .rst_n(core_rst_n),
			.in_we(ust_we), .in_idx(ust_idx), .in_wdata(st_wdata),
			.in_ctrl({sess_abort, cs_kick, cs_mesh, lc_kick, inv, prot_scrub}),
			.out_we(su_st_we_u), .out_idx(su_st_idx_u), .out_wdata(su_st_wdata_u),
			.out_ctrl({su_sess_abort_u, su_cs_kick_u, su_cs_mesh_u, su_lc_kick_u, su_inv_u, su_scrub_u}),
			.out_rst_n(su_rst_n_u)
		);

		atg_su #(
`ifdef CFG_HAS_STG
			.BEAT_W(32),
`endif
			.NPHYS(SU_NPHYS), .NWARPS(SU_NWARPS), .WARP_W(SU_WARP_W), .GRP_W(SU_GRP_W),
			.NREGS(SU_NREGS), .SB_ENTRIES(SU_SB_ENTRIES), .SBE_W(SU_SBE_W), .NSU(NSU),
			.SU_INDEX(k), .FRAG_RESERVE(SU_FRAG_RESERVE), .PACKED(SU_PACKED),
			.PK_SHARED(SU_PK_SHARED), .SUBGROUP(SU_SUBGROUP), .MS4((HAS_RX != 0 && HAS_ROP != 0) ? MS4 : 0),
			.HAS_MESH((HAS_VF != 0 && HAS_RX != 0 && HAS_ROP != 0) ? HAS_MESH : 0),
			.LDS_BYTES(SU_LDS_BYTES), .PT_ENTRIES(SU_PT_ENTRIES), .VARY_WORDS(SU_VARY_WORDS),
			.ADDR_W(UNIT_ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
			.MRT_COUNT((HAS_VF != 0 && HAS_RX != 0 && HAS_ROP != 0) ? MRT_COUNT : 4'd0), .DUAL_SOURCE((HAS_ROP != 0) ? ROP_DUAL_SOURCE : 0),
			.SHARED_PT(SU_SHARED_PT), .HAS_GFX(SU_HAS_GFX ? 1 : 0), .HAS_TU(HAS_TU != 0 ? 1 : 0),
			.SKIP_EMPTY(SU_SKIP_EMPTY),
			.GHCI_MINOR(GHCI_MINOR),
			.ENABLE_DISPATCH_BASE(ENABLE_DISPATCH_BASE),
			.ENABLE_MULTIVIEW(ENABLE_MULTIVIEW),
			.ENABLE_NON_UNIFORM_TEX_IDX(ENABLE_NON_UNIFORM_TEX_IDX),
			.ENABLE_ZERO_INIT_WG_MEM(ENABLE_ZERO_INIT_WG_MEM),
			.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT),
			.ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
			.ENABLE_SHADER_INT8(ENABLE_SHADER_INT8),
			.ENABLE_INT64_ATOMIC(ENABLE_INT64_ATOMIC),
			.ENABLE_INT_DOT_PRODUCT(ENABLE_INT_DOT_PRODUCT),
			.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL)
		) su (
			.clk(clk), .rst_n(su_rst_n_u), .sess_abort(su_sess_abort_u), .st_we(su_st_we_u), .st_idx(su_st_idx_u), .st_wdata(su_st_wdata_u),
			.cs_kick(su_cs_kick_u), .cs_mesh(su_cs_mesh_u), .lc_kick(su_lc_kick_u), .inv(su_inv_u),
			.vl_req(su_vl_req_v[k]), .vl_gnt(s_vl_gnt), .vl_slot(s_vl_slot),
			.vl_ptbase(s_vl_ptbase), .vl_avail(s_vl_avail),
			.vl_we(su_vl_we_v[k]), .vl_reg(su_vl_reg_v[k*6 +: 6]),
`ifdef CFG_HAS_STG
			.vl_lmask({SU_NPHYS{1'b0}}),
`endif
			.vl_lane(su_vl_lane_v[k*5 +: 5]), .vl_data(su_vl_data_v[k*32 +: 32]),
			.vl_go(su_vl_go_v[k]), .vl_mask(su_vl_mask_v[k*32 +: 32]),
			.vl_go_ptbase(su_vl_go_ptbase_v[k*8 +: 8]),
			.fl_req(su_fl_req_v[k]), .fl_gnt(s_fl_gnt), .fl_slot(s_fl_slot),
			.fl_avail(s_fl_avail),
			.fl_we(su_fl_we_v[k]), .fl_reg(su_fl_reg_v[k*6 +: 6]),
`ifdef CFG_HAS_STG
			.fl_lmask({SU_NPHYS{1'b0}}),
`endif
			.fl_lane(su_fl_lane_v[k*5 +: 5]), .fl_data(su_fl_data_v[k*32 +: 32]),
			.fl_pw_we(su_fl_pw_we_v[k]), .fl_pw_addr(su_fl_pw_addr_v[k*12 +: 12]),
			.fl_pw_data(su_fl_pw_data_v[k*32 +: 32]),
			.fl_go(su_fl_go_v[k]), .fl_mask(su_fl_mask_v[k*32 +: 32]),
			.fl_info(su_fl_info_v[k*96 +: 96]),
			.pt_rd(su_pt_rd_v[k]), .pt_idx(su_pt_idx_v[k*8 +: 8]),
			.pt_word(su_pt_word_v[k*7 +: 7]), .pt_rdata(s_pt_rdata),
			.pt_free(su_pt_free_v[k]), .pt_free_idx(su_pt_free_idx_v[k*8 +: 8]),
			.pt_done(s_pt_done),
			.pt_exp_valid(s_pt_exp_valid), .pt_exp_ready(su_pt_exp_ready_v[k]),
			.pt_exp_end(s_pt_exp_end), .pt_exp_blk(s_pt_exp_blk),
			.pt_exp_grp(s_pt_exp_grp), .pt_exp_word(s_pt_exp_word),
			.pt_exp_mask(s_pt_exp_mask), .pt_exp_data(s_pt_exp_data),
			.tx_valid(s_tx_valid), .tx_ready(su_tx_ready_v[k]), .tx_op(s_tx_op),
			.tx_slot(s_tx_slot), .tx_samp_slot(s_tx_samp_slot), .tx_slot_oob(), .tx_vs(s_tx_vs), .tx_cs(s_tx_cs),
			.tx_mask(s_tx_mask), .tx_coord(s_tx_coord), .tx_off(s_tx_off),
			.tx_tag(s_tx_tag), .tx_last(s_tx_last),
			.tr_valid(su_tr_valid_v[k]), .tr_ready(s_tr_ready),
			.tr_tag(su_tr_tag_v[k*16 +: 16]), .tr_data(su_tr_data_v[k*512 +: 512]),
			.tr_last(su_tr_last_v[k]),
			.ex_valid(s_ex_valid), .ex_ready(su_ex_ready_v[k]),
			.ex_seq(s_ex_seq), .ex_xy(s_ex_xy),
			.ex_mask(s_ex_mask), .ex_color(s_ex_color), .ex_color1(s_ex_color1),
			.ex_has_src1(s_ex_has_src1), .ex_depth(s_ex_depth),
			.ex_last(s_ex_last), .ex_next(su_ex_next_v[k*16 +: 16]), .ex_aux(s_ex_aux),
			.mesh_valid(s_mesh_valid), .mesh_ready(g0 ? su_mesh_ready : 1'b1), .mesh_tri(s_mesh_tri),
			.mesh_last(s_mesh_last), .mesh_id(s_mesh_id),
			.d_req_valid(u_req_valid[CD]), .d_req_ready(u_req_ready[CD]),
			.d_req_write(u_req_write[CD]), .d_req_line(u_req_line[CD*UNIT_LA_W +: UNIT_LA_W]),
			.d_req_be(u_req_be[CD*LINE_BYTES +: LINE_BYTES]),
			.d_req_wdata(u_req_wdata[CD*LINE_BITS +: LINE_BITS]),
			.d_req_tag(u_req_tag[CD*8 +: 8]),
			.d_rsp_valid(u_rsp_valid[CD]), .d_rsp_write(u_rsp_write[CD]), .d_rsp_tag(u_rsp_tag[CD*8 +: 8]),
			.d_rsp_rdata(u_rsp_rdata[CD*LINE_BITS +: LINE_BITS]), .d_rsp_error(u_rsp_error[CD]),
			.d_rsp_nocache(u_rsp_nocache[CD]),
			.i_req_valid(u_req_valid[CI]), .i_req_ready(u_req_ready[CI]),
			.i_req_write(u_req_write[CI]), .i_req_line(u_req_line[CI*UNIT_LA_W +: UNIT_LA_W]),
			.i_req_be(u_req_be[CI*LINE_BYTES +: LINE_BYTES]),
			.i_req_wdata(u_req_wdata[CI*LINE_BITS +: LINE_BITS]),
			.i_req_tag(u_req_tag[CI*8 +: 8]),
			.i_rsp_valid(u_rsp_valid[CI]), .i_rsp_write(u_rsp_write[CI]), .i_rsp_tag(u_rsp_tag[CI*8 +: 8]),
			.i_rsp_rdata(u_rsp_rdata[CI*LINE_BITS +: LINE_BITS]), .i_rsp_error(u_rsp_error[CI]),
			.at_valid(su_at_valid[k]), .at_stage(su_at_stage[k*2 +: 2]), .at_ready(su_at_ready[k]), .at_op(su_at_op[k*4 +: 4]),
			.at_addr(su_at_addr[k*ATOM_AW +: ATOM_AW]), .at_a(su_at_a[k*32 +: 32]), .at_b(su_at_b[k*32 +: 32]),
			.at_rsp_valid(at_rsp_valid[k]), .at_old(at_old), .at_error(at_error),
			.busy(su_busy_v[k]), .fault(su_fault_v[k]),
			.scrub(su_scrub_u), .scrub_busy(su_scrub_v[k]),
			.fault_kind(su_fault_kind_v[k*8 +: 8]),
			.fault_addr(su_fault_addr_v[k*64 +: 64]),
			.fault_stage(su_fault_stage_v[k*4 +: 4]),
			.fault_wr(su_fault_wr_v[k]),
`ifdef CFG_HAS_STG
			.warp_ret_valid(), .warp_ret_slot(),
`endif
			.fsm(su_fsm_v[k*4 +: 4])
		);

		assign su_vl_gnt_v[k] = s_vl_gnt;
		assign su_vl_ptbase_v[k*8 +: 8] = s_vl_ptbase;
		assign su_vl_avail_v[k] = s_vl_avail;
		assign su_fl_gnt_v[k] = s_fl_gnt;
		assign su_fl_avail_v[k] = s_fl_avail;
		assign su_pt_rdata_v[k*32 +: 32] = s_pt_rdata;
		assign su_pt_done_v[k*8 +: 8] = s_pt_done;
		assign su_pt_exp_valid_v[k] = s_pt_exp_valid;
		assign su_pt_exp_data_v[k*SU_PT_W +: SU_PT_W] = {
			s_pt_exp_end, s_pt_exp_blk, s_pt_exp_grp, s_pt_exp_word, s_pt_exp_mask, s_pt_exp_data
		};
		assign su_tx_valid_v[k] = s_tx_valid;
		assign su_tx_op_v[k*8 +: 8] = s_tx_op;
		assign su_tx_slot_v[k*16 +: 16] = s_tx_slot;
		assign su_tx_samp_slot_v[k*16 +: 16] = s_tx_samp_slot;
		assign su_tx_vs_v[k] = s_tx_vs;
		assign su_tx_cs_v[k] = s_tx_cs;
		assign su_tx_mask_v[k*4 +: 4] = s_tx_mask;
		assign su_tx_coord_v[k*640 +: 640] = s_tx_coord;
		assign su_tx_off_v[k*12 +: 12] = s_tx_off;
		assign su_tx_tag_v[k*16 +: 16] = s_tx_tag;
		assign su_tx_last_v[k] = s_tx_last;
		assign su_tr_ready_v[k] = s_tr_ready;
		assign su_ex_valid_v[k] = s_ex_valid;
		assign su_ex_seq_v[k*16 +: 16] = s_ex_seq;
		assign su_ex_xy_v[k*32 +: 32] = s_ex_xy;
		assign su_ex_mask_v[k*4 +: 4] = s_ex_mask;
		assign su_ex_color_v[k*512 +: 512] = s_ex_color;
		assign su_ex_color1_v[k*512 +: 512] = s_ex_color1;
		assign su_ex_has_src1_v[k] = s_ex_has_src1;
		assign su_ex_depth_v[k*128 +: 128] = s_ex_depth;
		assign su_ex_last_v[k] = s_ex_last;
		assign su_ex_aux_v[k*167 +: 167] = s_ex_aux;

		if (k == 0) begin : g_su0
			assign su_mesh_valid = s_mesh_valid;
			assign su_mesh_tri = s_mesh_tri;
			assign su_mesh_last = s_mesh_last;
			assign su_mesh_id = s_mesh_id;
		end else begin : g_sun
			wire unused_sun = &{1'b0, s_mesh_valid, s_mesh_last, s_mesh_tri, s_mesh_id};
		end
		wire unused_slots = &{1'b0, s_vl_slot, s_fl_slot};
	end

	if (NSU == 1) begin : g_su_spine_1
		assign spine_pt_scrub_busy = 1'b0;
		assign su_vl_req_v[0] = vl_req;
		assign vl_gnt = su_vl_gnt_v[0];
		assign vl_ptbase = su_vl_ptbase_v[7:0];
		assign su_vl_we_v[0] = vl_we;
		assign su_vl_reg_v[5:0] = vl_reg;
		assign su_vl_lane_v[4:0] = vl_lane;
		assign su_vl_data_v[31:0] = vl_data;
		assign su_vl_go_v[0] = vl_go;
		assign su_vl_mask_v[31:0] = vl_mask;
		assign su_vl_go_ptbase_v[7:0] = 8'd0;

		assign su_fl_req_v[0] = fl_req;
		assign fl_gnt = su_fl_gnt_v[0];
		assign su_fl_we_v[0] = fl_we;
		assign su_fl_reg_v[5:0] = fl_reg;
		assign su_fl_lane_v[4:0] = fl_lane;
		assign su_fl_data_v[31:0] = fl_data;
		assign su_fl_pw_we_v[0] = fl_pw_we;
		assign su_fl_pw_addr_v[11:0] = fl_pw_addr;
		assign su_fl_pw_data_v[31:0] = fl_pw_data;
		assign su_fl_go_v[0] = fl_go;
		assign su_fl_mask_v[31:0] = fl_mask;
		assign su_fl_info_v[95:0] = fl_info;

		assign su_pt_rd_v[0] = pt_rd;
		assign su_pt_idx_v[7:0] = pt_idx;
		assign su_pt_word_v[6:0] = pt_word;
		assign pt_rdata = su_pt_rdata_v[31:0];
		assign su_pt_free_v[0] = pt_free;
		assign su_pt_free_idx_v[7:0] = pt_free_idx;
		assign pt_done = su_pt_done_v[7:0];
		assign su_pt_exp_ready_v[0] = 1'b1;

		assign su_tx_valid = su_tx_valid_v[0];
		assign su_tx_ready_v[0] = su_tx_ready;
		assign su_tx_op = su_tx_op_v[7:0];
		assign su_tx_slot = su_tx_slot_v[15:0];
		assign su_tx_samp_slot = su_tx_samp_slot_v[15:0];
		assign su_tx_vs = su_tx_vs_v[0];
		assign su_tx_cs = su_tx_cs_v[0];
		assign su_tx_mask = su_tx_mask_v[3:0];
		assign su_tx_coord = su_tx_coord_v[639:0];
		assign su_tx_off = su_tx_off_v[11:0];
		assign su_tx_tag = su_tx_tag_v[15:0];
		assign su_tx_last = su_tx_last_v[0];
		assign su_tr_valid_v[0] = tr_valid;
		assign tr_ready = su_tr_ready_v[0];
		assign su_tr_tag_v[15:0] = tr_tag;
		assign su_tr_data_v[511:0] = tr_data;
		assign su_tr_last_v[0] = tr_last;

		assign su_ex_valid = su_ex_valid_v[0];
		assign su_ex_ready_v[0] = su_ex_ready;
		assign su_ex_seq = su_ex_seq_v[15:0];
		assign su_ex_xy = su_ex_xy_v[31:0];
		assign su_ex_mask = su_ex_mask_v[3:0];
		assign su_ex_color = su_ex_color_v[511:0];
		assign su_ex_color1 = su_ex_color1_v[511:0];
		assign su_ex_has_src1 = su_ex_has_src1_v[0];
		assign su_ex_depth = su_ex_depth_v[127:0];
		assign su_ex_last = su_ex_last_v[0];
		assign su_ex_next_v[15:0] = ex_next;
		assign su_ex_aux = su_ex_aux_v[166:0];
		wire unused_s1 = &{1'b0, su_vl_avail_v, su_fl_avail_v, su_pt_exp_valid_v, su_pt_exp_data_v};
	end else if (NSU > 1) begin : g_su_spine_n
		/* Temporary Phase 3 K<=4 tree (up to 16 SUs); replaced by atg_su_fabric_n1..n128 in Phase 4 */
		localparam NG = (NSU > 4) ? ((NSU + 3) / 4) : 1;
		assign su_pt_rd_v = {NSU_V{1'b0}};
		assign su_pt_idx_v = {(NSU_V*8){1'b0}};
		assign su_pt_word_v = {(NSU_V*7){1'b0}};
		assign su_pt_free_v = {NSU_V{1'b0}};
		assign su_pt_free_idx_v = {(NSU_V*8){1'b0}};

		if (SU_HAS_GFX != 0) begin : g_sp_gfx
			wire spine_pt_ok;
			wire [7:0] spine_pt_base;
			wire sp_pt_exp_valid, sp_pt_exp_ready;
			wire [SU_PT_W-1:0] sp_pt_exp_data;
			wire sp_pt_exp_end;
			wire [2:0] sp_pt_exp_blk;
			wire [SU_GRP_W-1:0] sp_pt_exp_grp;
			wire [6:0] sp_pt_exp_word;
			wire [SU_NPHYS-1:0] sp_pt_exp_mask;
			wire [DW-1:0] sp_pt_exp_wdata;
			assign {sp_pt_exp_end, sp_pt_exp_blk, sp_pt_exp_grp, sp_pt_exp_word, sp_pt_exp_mask, sp_pt_exp_wdata} = sp_pt_exp_data;

			wire dist_vl_gnt, dist_vl_avail, dist_fl_avail;
			reg spine_vl_wait;
			reg [7:0] vl_ptbase_hold;
			always @(posedge clk or negedge core_rst_n) begin
				if (!core_rst_n) begin
					spine_vl_wait <= 1'b0;
					vl_ptbase_hold <= 8'd0;
				end else if (sess_abort) begin
					spine_vl_wait <= 1'b0;
					vl_ptbase_hold <= 8'd0;
				end else begin
					if (dist_vl_gnt) begin
						spine_vl_wait <= 1'b1;
						vl_ptbase_hold <= spine_pt_base;
					end else if (vl_go) begin
						spine_vl_wait <= 1'b0;
					end
				end
			end

			assign vl_gnt = dist_vl_gnt;
			assign vl_ptbase = spine_pt_base;
			wire dist_vl_req = vl_req && spine_pt_ok && !spine_vl_wait;

			atg_su_pt #(
				.NPHYS(SU_NPHYS), .NWARPS(SU_NWARPS), .WARP_W(SU_WARP_W), .GRP_W(SU_GRP_W),
				.UOP_W(113), .PT_ENTRIES(SU_PT_ENTRIES), .VARY_WORDS(SU_VARY_WORDS), .SHARED_PT(1)
			) spine_pt (
				.clk(clk), .rst_n(core_rst_n), .sess_abort(sess_abort),
				.x_valid(1'b0), .x_warp({SU_WARP_W{1'b0}}), .x_grp({SU_GRP_W{1'b0}}),
				.x_uop(113'd0), .x_b({DW{1'b0}}), .x_mask({(2*SU_NPHYS){1'b0}}), .x_info(32'd0),
				.pt_exp_valid(sp_pt_exp_valid), .pt_exp_ready(sp_pt_exp_ready),
				.pt_exp_end(sp_pt_exp_end), .pt_exp_blk(sp_pt_exp_blk),
				.pt_exp_grp(sp_pt_exp_grp), .pt_exp_word(sp_pt_exp_word),
				.pt_exp_mask(sp_pt_exp_mask), .pt_exp_data(sp_pt_exp_wdata),
				.pt_rd(pt_rd), .pt_idx(pt_idx), .pt_word(pt_word), .pt_rdata(pt_rdata),
				.pt_free(pt_free), .pt_free_idx(pt_free_idx),
				.pt_ok(spine_pt_ok), .pt_take(dist_vl_gnt), .pt_warp({SU_WARP_W{1'b0}}),
				.pt_base(spine_pt_base), .vl_go(vl_go), .vl_mask(vl_mask), .pt_done(pt_done),
				.wc_end(1'b0), .wc_warp({SU_WARP_W{1'b0}}),
				.scrub(prot_scrub), .scrub_busy(spine_pt_scrub_busy)
			);

			if (NG == 1) begin : g_gfx_l1
				wire [5:0] l1_vl_reg, l1_fl_reg;
				wire [4:0] l1_vl_lane, l1_fl_lane;
				wire [31:0] l1_vl_data, l1_vl_mask, l1_fl_data, l1_fl_pw_data, l1_fl_mask;
				wire [7:0] l1_vl_go_ptbase;
				wire [11:0] l1_fl_pw_addr;
				wire [95:0] l1_fl_info;

				atg_warp_dist #(.K(NSU)) u_wdist (
					.clk(clk), .rst_n(core_rst_n), .sess_abort(sess_abort),
					.p_vl_req(dist_vl_req), .p_vl_gnt(dist_vl_gnt), .p_vl_ptbase(), .p_vl_avail(dist_vl_avail),
					.p_vl_we(vl_we), .p_vl_reg(vl_reg), .p_vl_lane(vl_lane), .p_vl_data(vl_data),
					.p_vl_go(vl_go), .p_vl_mask(vl_mask), .p_vl_go_ptbase(vl_ptbase_hold),
					.c_vl_req(su_vl_req_v), .c_vl_gnt(su_vl_gnt_v), .c_vl_ptbase(su_vl_ptbase_v), .c_vl_avail(su_vl_avail_v),
					.c_vl_we(su_vl_we_v), .c_vl_reg(l1_vl_reg), .c_vl_lane(l1_vl_lane),
					.c_vl_data(l1_vl_data), .c_vl_go(su_vl_go_v), .c_vl_mask(l1_vl_mask),
					.c_vl_go_ptbase(l1_vl_go_ptbase),
					.p_fl_req(fl_req), .p_fl_gnt(fl_gnt), .p_fl_avail(dist_fl_avail),
					.p_fl_we(fl_we), .p_fl_reg(fl_reg), .p_fl_lane(fl_lane), .p_fl_data(fl_data),
					.p_fl_pw_we(fl_pw_we), .p_fl_pw_addr(fl_pw_addr), .p_fl_pw_data(fl_pw_data),
					.p_fl_go(fl_go), .p_fl_mask(fl_mask), .p_fl_info(fl_info),
					.c_fl_req(su_fl_req_v), .c_fl_gnt(su_fl_gnt_v), .c_fl_avail(su_fl_avail_v),
					.c_fl_we(su_fl_we_v), .c_fl_reg(l1_fl_reg), .c_fl_lane(l1_fl_lane),
					.c_fl_data(l1_fl_data), .c_fl_pw_we(su_fl_pw_we_v),
					.c_fl_pw_addr(l1_fl_pw_addr), .c_fl_pw_data(l1_fl_pw_data),
					.c_fl_go(su_fl_go_v), .c_fl_mask(l1_fl_mask), .c_fl_info(l1_fl_info)
				);
				for (gs = 0; gs < NSU; gs = gs + 1) begin : g_wd_shr
					assign su_vl_reg_v[gs*6 +: 6] = l1_vl_reg;
					assign su_vl_lane_v[gs*5 +: 5] = l1_vl_lane;
					assign su_vl_data_v[gs*32 +: 32] = l1_vl_data;
					assign su_vl_mask_v[gs*32 +: 32] = l1_vl_mask;
					assign su_vl_go_ptbase_v[gs*8 +: 8] = l1_vl_go_ptbase;
					assign su_fl_reg_v[gs*6 +: 6] = l1_fl_reg;
					assign su_fl_lane_v[gs*5 +: 5] = l1_fl_lane;
					assign su_fl_data_v[gs*32 +: 32] = l1_fl_data;
					assign su_fl_pw_addr_v[gs*12 +: 12] = l1_fl_pw_addr;
					assign su_fl_pw_data_v[gs*32 +: 32] = l1_fl_pw_data;
					assign su_fl_mask_v[gs*32 +: 32] = l1_fl_mask;
					assign su_fl_info_v[gs*96 +: 96] = l1_fl_info;
				end
				atg_pt_exp_rt #(.K(NSU), .W(SU_PT_W)) u_ptrt (
					.clk(clk), .rst_n(core_rst_n), .sess_abort(sess_abort),
					.c_valid(su_pt_exp_valid_v), .c_ready(su_pt_exp_ready_v), .c_data(su_pt_exp_data_v),
					.p_valid(sp_pt_exp_valid), .p_ready(sp_pt_exp_ready), .p_data(sp_pt_exp_data)
				);
			end else begin : g_gfx_l2
				wire [NG-1:0] w_vl_req, w_vl_gnt, w_vl_avail, w_vl_we, w_vl_go;
				wire [NG*8-1:0] w_vl_ptbase;
				wire [5:0] w_vl_reg; wire [4:0] w_vl_lane;
				wire [31:0] w_vl_data, w_vl_mask; wire [7:0] w_vl_go_ptbase;
				wire [NG-1:0] w_fl_req, w_fl_gnt, w_fl_avail, w_fl_we, w_fl_pw_we, w_fl_go;
				wire [5:0] w_fl_reg; wire [4:0] w_fl_lane;
				wire [31:0] w_fl_data, w_fl_pw_data, w_fl_mask; wire [11:0] w_fl_pw_addr; wire [95:0] w_fl_info;
				wire [NG-1:0] w_pt_v, w_pt_r;
				wire [NG*SU_PT_W-1:0] w_pt_d;

				atg_warp_dist #(.K(NG)) u_wdist_root (
					.clk(clk), .rst_n(core_rst_n), .sess_abort(sess_abort),
					.p_vl_req(dist_vl_req), .p_vl_gnt(dist_vl_gnt), .p_vl_ptbase(), .p_vl_avail(dist_vl_avail),
					.p_vl_we(vl_we), .p_vl_reg(vl_reg), .p_vl_lane(vl_lane), .p_vl_data(vl_data),
					.p_vl_go(vl_go), .p_vl_mask(vl_mask), .p_vl_go_ptbase(vl_ptbase_hold),
					.c_vl_req(w_vl_req), .c_vl_gnt(w_vl_gnt), .c_vl_ptbase(w_vl_ptbase), .c_vl_avail(w_vl_avail),
					.c_vl_we(w_vl_we), .c_vl_reg(w_vl_reg), .c_vl_lane(w_vl_lane),
					.c_vl_data(w_vl_data), .c_vl_go(w_vl_go), .c_vl_mask(w_vl_mask), .c_vl_go_ptbase(w_vl_go_ptbase),
					.p_fl_req(fl_req), .p_fl_gnt(fl_gnt), .p_fl_avail(dist_fl_avail),
					.p_fl_we(fl_we), .p_fl_reg(fl_reg), .p_fl_lane(fl_lane), .p_fl_data(fl_data),
					.p_fl_pw_we(fl_pw_we), .p_fl_pw_addr(fl_pw_addr), .p_fl_pw_data(fl_pw_data),
					.p_fl_go(fl_go), .p_fl_mask(fl_mask), .p_fl_info(fl_info),
					.c_fl_req(w_fl_req), .c_fl_gnt(w_fl_gnt), .c_fl_avail(w_fl_avail),
					.c_fl_we(w_fl_we), .c_fl_reg(w_fl_reg), .c_fl_lane(w_fl_lane),
					.c_fl_data(w_fl_data), .c_fl_pw_we(w_fl_pw_we),
					.c_fl_pw_addr(w_fl_pw_addr), .c_fl_pw_data(w_fl_pw_data),
					.c_fl_go(w_fl_go), .c_fl_mask(w_fl_mask), .c_fl_info(w_fl_info)
				);
				atg_pt_exp_rt #(.K(NG), .W(SU_PT_W)) u_ptrt_root (
					.clk(clk), .rst_n(core_rst_n), .sess_abort(sess_abort),
					.c_valid(w_pt_v), .c_ready(w_pt_r), .c_data(w_pt_d),
					.p_valid(sp_pt_exp_valid), .p_ready(sp_pt_exp_ready), .p_data(sp_pt_exp_data)
				);
				for (gg = 0; gg < NG; gg = gg + 1) begin : g_l2_grp
					localparam GB = gg * 4;
					localparam GS = (GB + 4 <= NSU) ? 4 : (NSU - GB);
					if (GS == 1) begin : g_gs1
						assign su_vl_req_v[GB] = w_vl_req[gg];
						assign w_vl_gnt[gg] = su_vl_gnt_v[GB];
						assign w_vl_ptbase[gg*8 +: 8] = su_vl_ptbase_v[GB*8 +: 8];
						assign w_vl_avail[gg] = su_vl_avail_v[GB];
						assign su_vl_we_v[GB] = w_vl_we[gg];
						assign su_vl_reg_v[GB*6 +: 6] = w_vl_reg;
						assign su_vl_lane_v[GB*5 +: 5] = w_vl_lane;
						assign su_vl_data_v[GB*32 +: 32] = w_vl_data;
						assign su_vl_go_v[GB] = w_vl_go[gg];
						assign su_vl_mask_v[GB*32 +: 32] = w_vl_mask;
						assign su_vl_go_ptbase_v[GB*8 +: 8] = w_vl_go_ptbase;
						assign su_fl_req_v[GB] = w_fl_req[gg];
						assign w_fl_gnt[gg] = su_fl_gnt_v[GB];
						assign w_fl_avail[gg] = su_fl_avail_v[GB];
						assign su_fl_we_v[GB] = w_fl_we[gg];
						assign su_fl_reg_v[GB*6 +: 6] = w_fl_reg;
						assign su_fl_lane_v[GB*5 +: 5] = w_fl_lane;
						assign su_fl_data_v[GB*32 +: 32] = w_fl_data;
						assign su_fl_pw_we_v[GB] = w_fl_pw_we[gg];
						assign su_fl_pw_addr_v[GB*12 +: 12] = w_fl_pw_addr;
						assign su_fl_pw_data_v[GB*32 +: 32] = w_fl_pw_data;
						assign su_fl_go_v[GB] = w_fl_go[gg];
						assign su_fl_mask_v[GB*32 +: 32] = w_fl_mask;
						assign su_fl_info_v[GB*96 +: 96] = w_fl_info;
						assign w_pt_v[gg] = su_pt_exp_valid_v[GB];
						assign su_pt_exp_ready_v[GB] = w_pt_r[gg];
						assign w_pt_d[gg*SU_PT_W +: SU_PT_W] = su_pt_exp_data_v[GB*SU_PT_W +: SU_PT_W];
					end else begin : g_gsn
						wire [5:0] g_vl_reg; wire [4:0] g_vl_lane;
						wire [31:0] g_vl_data, g_vl_mask; wire [7:0] g_vl_go_ptbase;
						wire [5:0] g_fl_reg; wire [4:0] g_fl_lane;
						wire [31:0] g_fl_data, g_fl_pw_data, g_fl_mask; wire [11:0] g_fl_pw_addr; wire [95:0] g_fl_info;
						atg_warp_dist #(.K(GS)) u_wdist_l2 (
							.clk(clk), .rst_n(core_rst_n), .sess_abort(sess_abort),
							.p_vl_req(w_vl_req[gg]), .p_vl_gnt(w_vl_gnt[gg]), .p_vl_ptbase(w_vl_ptbase[gg*8 +: 8]), .p_vl_avail(w_vl_avail[gg]),
							.p_vl_we(w_vl_we[gg]), .p_vl_reg(w_vl_reg), .p_vl_lane(w_vl_lane), .p_vl_data(w_vl_data),
							.p_vl_go(w_vl_go[gg]), .p_vl_mask(w_vl_mask), .p_vl_go_ptbase(w_vl_go_ptbase),
							.c_vl_req(su_vl_req_v[GB +: GS]), .c_vl_gnt(su_vl_gnt_v[GB +: GS]),
							.c_vl_ptbase(su_vl_ptbase_v[GB*8 +: GS*8]), .c_vl_avail(su_vl_avail_v[GB +: GS]),
							.c_vl_we(su_vl_we_v[GB +: GS]), .c_vl_reg(g_vl_reg), .c_vl_lane(g_vl_lane),
							.c_vl_data(g_vl_data), .c_vl_go(su_vl_go_v[GB +: GS]), .c_vl_mask(g_vl_mask), .c_vl_go_ptbase(g_vl_go_ptbase),
							.p_fl_req(w_fl_req[gg]), .p_fl_gnt(w_fl_gnt[gg]), .p_fl_avail(w_fl_avail[gg]),
							.p_fl_we(w_fl_we[gg]), .p_fl_reg(w_fl_reg), .p_fl_lane(w_fl_lane), .p_fl_data(w_fl_data),
							.p_fl_pw_we(w_fl_pw_we[gg]), .p_fl_pw_addr(w_fl_pw_addr), .p_fl_pw_data(w_fl_pw_data),
							.p_fl_go(w_fl_go[gg]), .p_fl_mask(w_fl_mask), .p_fl_info(w_fl_info),
							.c_fl_req(su_fl_req_v[GB +: GS]), .c_fl_gnt(su_fl_gnt_v[GB +: GS]),
							.c_fl_avail(su_fl_avail_v[GB +: GS]), .c_fl_we(su_fl_we_v[GB +: GS]),
							.c_fl_reg(g_fl_reg), .c_fl_lane(g_fl_lane), .c_fl_data(g_fl_data),
							.c_fl_pw_we(su_fl_pw_we_v[GB +: GS]), .c_fl_pw_addr(g_fl_pw_addr), .c_fl_pw_data(g_fl_pw_data),
							.c_fl_go(su_fl_go_v[GB +: GS]), .c_fl_mask(g_fl_mask), .c_fl_info(g_fl_info)
						);
						for (gl = 0; gl < GS; gl = gl + 1) begin : g_l2_shr
							assign su_vl_reg_v[(GB+gl)*6 +: 6] = g_vl_reg;
							assign su_vl_lane_v[(GB+gl)*5 +: 5] = g_vl_lane;
							assign su_vl_data_v[(GB+gl)*32 +: 32] = g_vl_data;
							assign su_vl_mask_v[(GB+gl)*32 +: 32] = g_vl_mask;
							assign su_vl_go_ptbase_v[(GB+gl)*8 +: 8] = g_vl_go_ptbase;
							assign su_fl_reg_v[(GB+gl)*6 +: 6] = g_fl_reg;
							assign su_fl_lane_v[(GB+gl)*5 +: 5] = g_fl_lane;
							assign su_fl_data_v[(GB+gl)*32 +: 32] = g_fl_data;
							assign su_fl_pw_addr_v[(GB+gl)*12 +: 12] = g_fl_pw_addr;
							assign su_fl_pw_data_v[(GB+gl)*32 +: 32] = g_fl_pw_data;
							assign su_fl_mask_v[(GB+gl)*32 +: 32] = g_fl_mask;
							assign su_fl_info_v[(GB+gl)*96 +: 96] = g_fl_info;
						end
						atg_pt_exp_rt #(.K(GS), .W(SU_PT_W)) u_ptrt_l2 (
							.clk(clk), .rst_n(core_rst_n), .sess_abort(sess_abort),
							.c_valid(su_pt_exp_valid_v[GB +: GS]),
							.c_ready(su_pt_exp_ready_v[GB +: GS]),
							.c_data(su_pt_exp_data_v[GB*SU_PT_W +: GS*SU_PT_W]),
							.p_valid(w_pt_v[gg]), .p_ready(w_pt_r[gg]), .p_data(w_pt_d[gg*SU_PT_W +: SU_PT_W])
						);
					end
				end
			end
			wire unused_wd_av = &{1'b0, dist_vl_avail, dist_fl_avail};
		end else begin : g_sp_nogfx
			assign spine_pt_scrub_busy = 1'b0;
			assign vl_gnt = 1'b0;
			assign vl_ptbase = 8'd0;
			assign fl_gnt = 1'b0;
			assign pt_rdata = 32'd0;
			assign pt_done = 8'd0;
			assign su_vl_req_v = {NSU_V{1'b0}};
			assign su_vl_we_v = {NSU_V{1'b0}};
			assign su_vl_reg_v = {(NSU_V*6){1'b0}};
			assign su_vl_lane_v = {(NSU_V*5){1'b0}};
			assign su_vl_data_v = {(NSU_V*32){1'b0}};
			assign su_vl_go_v = {NSU_V{1'b0}};
			assign su_vl_mask_v = {(NSU_V*32){1'b0}};
			assign su_vl_go_ptbase_v = {(NSU_V*8){1'b0}};
			assign su_fl_req_v = {NSU_V{1'b0}};
			assign su_fl_we_v = {NSU_V{1'b0}};
			assign su_fl_reg_v = {(NSU_V*6){1'b0}};
			assign su_fl_lane_v = {(NSU_V*5){1'b0}};
			assign su_fl_data_v = {(NSU_V*32){1'b0}};
			assign su_fl_pw_we_v = {NSU_V{1'b0}};
			assign su_fl_pw_addr_v = {(NSU_V*12){1'b0}};
			assign su_fl_pw_data_v = {(NSU_V*32){1'b0}};
			assign su_fl_go_v = {NSU_V{1'b0}};
			assign su_fl_mask_v = {(NSU_V*32){1'b0}};
			assign su_fl_info_v = {(NSU_V*96){1'b0}};
			assign su_pt_exp_ready_v = {NSU_V{1'b1}};
			wire unused_sp_ng = &{1'b0, vl_req, vl_we, vl_reg, vl_lane, vl_data, vl_go, vl_mask,
				fl_req, fl_we, fl_reg, fl_lane, fl_data, fl_pw_we, fl_pw_addr, fl_pw_data,
				fl_go, fl_mask, fl_info, pt_rd, pt_idx, pt_word, pt_free, pt_free_idx,
				su_vl_gnt_v, su_vl_ptbase_v, su_vl_avail_v, su_fl_gnt_v, su_fl_avail_v,
				su_pt_exp_valid_v, su_pt_exp_data_v};
		end

		if (HAS_TU != 0) begin : g_sp_tu
			if (NG == 1) begin : g_tu_l1
				atg_tx_rt #(.K(NSU), .TBIT(14)) u_txrt (
					.clk(clk), .rst_n(core_rst_n), .sess_abort(sess_abort),
					.c_tx_valid(su_tx_valid_v), .c_tx_ready(su_tx_ready_v),
					.c_tx_op(su_tx_op_v), .c_tx_slot(su_tx_slot_v), .c_tx_samp_slot(su_tx_samp_slot_v),
					.c_tx_vs(su_tx_vs_v), .c_tx_cs(su_tx_cs_v), .c_tx_mask(su_tx_mask_v), .c_tx_coord(su_tx_coord_v),
					.c_tx_off(su_tx_off_v), .c_tx_tag(su_tx_tag_v), .c_tx_last(su_tx_last_v),
					.c_tr_valid(su_tr_valid_v), .c_tr_ready(su_tr_ready_v),
					.c_tr_tag(su_tr_tag_v), .c_tr_data(su_tr_data_v), .c_tr_last(su_tr_last_v),
					.p_tx_valid(su_tx_valid), .p_tx_ready(su_tx_ready),
					.p_tx_op(su_tx_op), .p_tx_slot(su_tx_slot), .p_tx_samp_slot(su_tx_samp_slot),
					.p_tx_vs(su_tx_vs), .p_tx_cs(su_tx_cs), .p_tx_mask(su_tx_mask), .p_tx_coord(su_tx_coord),
					.p_tx_off(su_tx_off), .p_tx_tag(su_tx_tag), .p_tx_last(su_tx_last),
					.p_tr_valid(tr_valid), .p_tr_ready(tr_ready),
					.p_tr_tag(tr_tag), .p_tr_data(tr_data), .p_tr_last(tr_last)
				);
			end else begin : g_tu_l2
				wire [NG-1:0] w_tx_v, w_tx_r, w_tx_vs, w_tx_cs, w_tx_l;
				wire [NG*8-1:0] w_tx_op; wire [NG*16-1:0] w_tx_slot, w_tx_samp; wire [NG*4-1:0] w_tx_mask;
				wire [NG*640-1:0] w_tx_coord; wire [NG*12-1:0] w_tx_off; wire [NG*16-1:0] w_tx_tag;
				wire [NG-1:0] w_tr_v, w_tr_r, w_tr_l;
				wire [NG*16-1:0] w_tr_tag; wire [NG*512-1:0] w_tr_data;
				atg_tx_rt #(.K(NG), .TBIT(14)) u_txrt_root (
					.clk(clk), .rst_n(core_rst_n), .sess_abort(sess_abort),
					.c_tx_valid(w_tx_v), .c_tx_ready(w_tx_r), .c_tx_op(w_tx_op), .c_tx_slot(w_tx_slot),
					.c_tx_samp_slot(w_tx_samp), .c_tx_vs(w_tx_vs), .c_tx_cs(w_tx_cs), .c_tx_mask(w_tx_mask),
					.c_tx_coord(w_tx_coord), .c_tx_off(w_tx_off), .c_tx_tag(w_tx_tag), .c_tx_last(w_tx_l),
					.c_tr_valid(w_tr_v), .c_tr_ready(w_tr_r), .c_tr_tag(w_tr_tag),
					.c_tr_data(w_tr_data), .c_tr_last(w_tr_l),
					.p_tx_valid(su_tx_valid), .p_tx_ready(su_tx_ready), .p_tx_op(su_tx_op), .p_tx_slot(su_tx_slot),
					.p_tx_samp_slot(su_tx_samp_slot), .p_tx_vs(su_tx_vs), .p_tx_cs(su_tx_cs), .p_tx_mask(su_tx_mask),
					.p_tx_coord(su_tx_coord), .p_tx_off(su_tx_off), .p_tx_tag(su_tx_tag), .p_tx_last(su_tx_last),
					.p_tr_valid(tr_valid), .p_tr_ready(tr_ready), .p_tr_tag(tr_tag),
					.p_tr_data(tr_data), .p_tr_last(tr_last)
				);
				for (gg = 0; gg < NG; gg = gg + 1) begin : g_tu_grp
					localparam GB = gg * 4;
					localparam GS = (GB + 4 <= NSU) ? 4 : (NSU - GB);
					if (GS == 1) begin : g_tgs1
						assign w_tx_v[gg] = su_tx_valid_v[GB];
						assign su_tx_ready_v[GB] = w_tx_r[gg];
						assign w_tx_op[gg*8 +: 8] = su_tx_op_v[GB*8 +: 8];
						assign w_tx_slot[gg*16 +: 16] = su_tx_slot_v[GB*16 +: 16];
						assign w_tx_samp[gg*16 +: 16] = su_tx_samp_slot_v[GB*16 +: 16];
						assign w_tx_vs[gg] = su_tx_vs_v[GB];
						assign w_tx_cs[gg] = su_tx_cs_v[GB];
						assign w_tx_mask[gg*4 +: 4] = su_tx_mask_v[GB*4 +: 4];
						assign w_tx_coord[gg*640 +: 640] = su_tx_coord_v[GB*640 +: 640];
						assign w_tx_off[gg*12 +: 12] = su_tx_off_v[GB*12 +: 12];
						assign w_tx_tag[gg*16 +: 16] = su_tx_tag_v[GB*16 +: 16];
						assign w_tx_l[gg] = su_tx_last_v[GB];
						assign su_tr_valid_v[GB] = w_tr_v[gg];
						assign w_tr_r[gg] = su_tr_ready_v[GB];
						assign su_tr_tag_v[GB*16 +: 16] = w_tr_tag[gg*16 +: 16];
						assign su_tr_data_v[GB*512 +: 512] = w_tr_data[gg*512 +: 512];
						assign su_tr_last_v[GB] = w_tr_l[gg];
					end else begin : g_tgsn
						atg_tx_rt #(.K(GS), .TBIT(12)) u_txrt_l2 (
							.clk(clk), .rst_n(core_rst_n), .sess_abort(sess_abort),
							.c_tx_valid(su_tx_valid_v[GB +: GS]), .c_tx_ready(su_tx_ready_v[GB +: GS]),
							.c_tx_op(su_tx_op_v[GB*8 +: GS*8]), .c_tx_slot(su_tx_slot_v[GB*16 +: GS*16]),
							.c_tx_samp_slot(su_tx_samp_slot_v[GB*16 +: GS*16]), .c_tx_vs(su_tx_vs_v[GB +: GS]), .c_tx_cs(su_tx_cs_v[GB +: GS]),
							.c_tx_mask(su_tx_mask_v[GB*4 +: GS*4]), .c_tx_coord(su_tx_coord_v[GB*640 +: GS*640]),
							.c_tx_off(su_tx_off_v[GB*12 +: GS*12]), .c_tx_tag(su_tx_tag_v[GB*16 +: GS*16]),
							.c_tx_last(su_tx_last_v[GB +: GS]),
							.c_tr_valid(su_tr_valid_v[GB +: GS]), .c_tr_ready(su_tr_ready_v[GB +: GS]),
							.c_tr_tag(su_tr_tag_v[GB*16 +: GS*16]), .c_tr_data(su_tr_data_v[GB*512 +: GS*512]),
							.c_tr_last(su_tr_last_v[GB +: GS]),
							.p_tx_valid(w_tx_v[gg]), .p_tx_ready(w_tx_r[gg]), .p_tx_op(w_tx_op[gg*8 +: 8]),
							.p_tx_slot(w_tx_slot[gg*16 +: 16]), .p_tx_samp_slot(w_tx_samp[gg*16 +: 16]),
							.p_tx_vs(w_tx_vs[gg]), .p_tx_cs(w_tx_cs[gg]), .p_tx_mask(w_tx_mask[gg*4 +: 4]),
							.p_tx_coord(w_tx_coord[gg*640 +: 640]), .p_tx_off(w_tx_off[gg*12 +: 12]),
							.p_tx_tag(w_tx_tag[gg*16 +: 16]), .p_tx_last(w_tx_l[gg]),
							.p_tr_valid(w_tr_v[gg]), .p_tr_ready(w_tr_r[gg]), .p_tr_tag(w_tr_tag[gg*16 +: 16]),
							.p_tr_data(w_tr_data[gg*512 +: 512]), .p_tr_last(w_tr_l[gg])
						);
					end
				end
			end
		end else begin : g_sp_notu
			assign su_tx_valid = 1'b0;
			assign su_tx_op = 8'd0;
			assign su_tx_slot = 16'd0;
			assign su_tx_samp_slot = 16'd0;
			assign su_tx_vs = 1'b0;
			assign su_tx_cs = 1'b0;
			assign su_tx_mask = 4'd0;
			assign su_tx_coord = 640'd0;
			assign su_tx_off = 12'd0;
			assign su_tx_tag = 16'd0;
			assign su_tx_last = 1'b0;
			assign tr_ready = 1'b1;
			assign su_tx_ready_v = {NSU_V{1'b0}};
			assign su_tr_valid_v = {NSU_V{1'b0}};
			assign su_tr_tag_v = {(NSU_V*16){1'b0}};
			assign su_tr_data_v = {(NSU_V*512){1'b0}};
			assign su_tr_last_v = {NSU_V{1'b0}};
			wire unused_sp_ntu = &{1'b0, su_tx_ready, tr_valid, tr_tag, tr_data, tr_last,
				su_tx_valid_v, su_tx_op_v, su_tx_slot_v, su_tx_samp_slot_v, su_tx_vs_v, su_tx_cs_v,
				su_tx_mask_v, su_tx_coord_v, su_tx_off_v, su_tx_tag_v, su_tx_last_v, su_tr_ready_v};
		end

		if (HAS_ROP != 0) begin : g_sp_rop
			if (NG == 1) begin : g_rop_l1
				wire [15:0] c_ex_next_w;
				atg_ex_rt #(.K(NSU)) u_exrt (
					.clk(clk), .rst_n(core_rst_n), .sess_abort(sess_abort),
					.c_ex_valid(su_ex_valid_v), .c_ex_ready(su_ex_ready_v),
					.c_ex_seq(su_ex_seq_v), .c_ex_xy(su_ex_xy_v), .c_ex_mask(su_ex_mask_v),
					.c_ex_color(su_ex_color_v), .c_ex_color1(su_ex_color1_v),
					.c_ex_has_src1(su_ex_has_src1_v), .c_ex_depth(su_ex_depth_v),
					.c_ex_last(su_ex_last_v), .c_ex_aux(su_ex_aux_v), .c_ex_next(c_ex_next_w),
					.p_ex_valid(su_ex_valid), .p_ex_ready(su_ex_ready),
					.p_ex_seq(su_ex_seq), .p_ex_xy(su_ex_xy), .p_ex_mask(su_ex_mask),
					.p_ex_color(su_ex_color), .p_ex_color1(su_ex_color1),
					.p_ex_has_src1(su_ex_has_src1), .p_ex_depth(su_ex_depth),
					.p_ex_last(su_ex_last), .p_ex_aux(su_ex_aux), .p_ex_next(ex_next)
				);
				assign su_ex_next_v = {NSU_V{c_ex_next_w}};
			end else begin : g_rop_l2
				wire [NG-1:0] w_ex_v, w_ex_r, w_ex_hs1, w_ex_l;
				wire [NG*16-1:0] w_ex_seq; wire [NG*32-1:0] w_ex_xy; wire [NG*4-1:0] w_ex_mask;
				wire [NG*512-1:0] w_ex_col, w_ex_col1; wire [NG*128-1:0] w_ex_dep; wire [NG*167-1:0] w_ex_aux;
				wire [15:0] w_ex_next;
				atg_ex_rt #(.K(NG)) u_exrt_root (
					.clk(clk), .rst_n(core_rst_n), .sess_abort(sess_abort),
					.c_ex_valid(w_ex_v), .c_ex_ready(w_ex_r), .c_ex_seq(w_ex_seq),
					.c_ex_xy(w_ex_xy), .c_ex_mask(w_ex_mask), .c_ex_color(w_ex_col),
					.c_ex_color1(w_ex_col1), .c_ex_has_src1(w_ex_hs1), .c_ex_depth(w_ex_dep),
					.c_ex_last(w_ex_l), .c_ex_aux(w_ex_aux), .c_ex_next(w_ex_next),
					.p_ex_valid(su_ex_valid), .p_ex_ready(su_ex_ready), .p_ex_seq(su_ex_seq),
					.p_ex_xy(su_ex_xy), .p_ex_mask(su_ex_mask), .p_ex_color(su_ex_color),
					.p_ex_color1(su_ex_color1), .p_ex_has_src1(su_ex_has_src1), .p_ex_depth(su_ex_depth),
					.p_ex_last(su_ex_last), .p_ex_aux(su_ex_aux), .p_ex_next(ex_next)
				);
				for (gg = 0; gg < NG; gg = gg + 1) begin : g_rop_grp
					localparam GB = gg * 4;
					localparam GS = (GB + 4 <= NSU) ? 4 : (NSU - GB);
					if (GS == 1) begin : g_egs1
						assign w_ex_v[gg] = su_ex_valid_v[GB];
						assign su_ex_ready_v[GB] = w_ex_r[gg];
						assign w_ex_seq[gg*16 +: 16] = su_ex_seq_v[GB*16 +: 16];
						assign w_ex_xy[gg*32 +: 32] = su_ex_xy_v[GB*32 +: 32];
						assign w_ex_mask[gg*4 +: 4] = su_ex_mask_v[GB*4 +: 4];
						assign w_ex_col[gg*512 +: 512] = su_ex_color_v[GB*512 +: 512];
						assign w_ex_col1[gg*512 +: 512] = su_ex_color1_v[GB*512 +: 512];
						assign w_ex_hs1[gg] = su_ex_has_src1_v[GB];
						assign w_ex_dep[gg*128 +: 128] = su_ex_depth_v[GB*128 +: 128];
						assign w_ex_l[gg] = su_ex_last_v[GB];
						assign w_ex_aux[gg*167 +: 167] = su_ex_aux_v[GB*167 +: 167];
						assign su_ex_next_v[GB*16 +: 16] = w_ex_next;
					end else begin : g_egsn
						wire [15:0] g_ex_next;
						atg_ex_rt #(.K(GS)) u_exrt_l2 (
							.clk(clk), .rst_n(core_rst_n), .sess_abort(sess_abort),
							.c_ex_valid(su_ex_valid_v[GB +: GS]), .c_ex_ready(su_ex_ready_v[GB +: GS]),
							.c_ex_seq(su_ex_seq_v[GB*16 +: GS*16]), .c_ex_xy(su_ex_xy_v[GB*32 +: GS*32]),
							.c_ex_mask(su_ex_mask_v[GB*4 +: GS*4]), .c_ex_color(su_ex_color_v[GB*512 +: GS*512]),
							.c_ex_color1(su_ex_color1_v[GB*512 +: GS*512]), .c_ex_has_src1(su_ex_has_src1_v[GB +: GS]),
							.c_ex_depth(su_ex_depth_v[GB*128 +: GS*128]), .c_ex_last(su_ex_last_v[GB +: GS]),
							.c_ex_aux(su_ex_aux_v[GB*167 +: GS*167]), .c_ex_next(g_ex_next),
							.p_ex_valid(w_ex_v[gg]), .p_ex_ready(w_ex_r[gg]),
							.p_ex_seq(w_ex_seq[gg*16 +: 16]), .p_ex_xy(w_ex_xy[gg*32 +: 32]),
							.p_ex_mask(w_ex_mask[gg*4 +: 4]), .p_ex_color(w_ex_col[gg*512 +: 512]),
							.p_ex_color1(w_ex_col1[gg*512 +: 512]), .p_ex_has_src1(w_ex_hs1[gg]),
							.p_ex_depth(w_ex_dep[gg*128 +: 128]), .p_ex_last(w_ex_l[gg]),
							.p_ex_aux(w_ex_aux[gg*167 +: 167]), .p_ex_next(w_ex_next)
						);
						for (gl = 0; gl < GS; gl = gl + 1) begin : g_ex_shr
							assign su_ex_next_v[(GB+gl)*16 +: 16] = g_ex_next;
						end
					end
				end
			end
		end else begin : g_sp_norop
			assign su_ex_valid = 1'b0;
			assign su_ex_seq = 16'd0;
			assign su_ex_xy = 32'd0;
			assign su_ex_mask = 4'd0;
			assign su_ex_color = 512'd0;
			assign su_ex_color1 = 512'd0;
			assign su_ex_has_src1 = 1'b0;
			assign su_ex_depth = 128'd0;
			assign su_ex_last = 1'b0;
			assign su_ex_aux = 167'd0;
			assign su_ex_ready_v = {NSU_V{1'b0}};
			assign su_ex_next_v = {(NSU_V*16){1'b0}};
			wire unused_sp_nrp = &{1'b0, su_ex_ready, ex_next, su_ex_valid_v, su_ex_seq_v,
				su_ex_xy_v, su_ex_mask_v, su_ex_color_v, su_ex_color1_v,
				su_ex_has_src1_v, su_ex_depth_v, su_ex_last_v, su_ex_aux_v};
		end
	end
	end else if (NSU > 0 && SU_NOC_ACTIVE) begin : g_su_noc_fabric
		/* Unified 2D Fat-Tree NoC fabrics (N = 1, 2, 4, 8, 16, 32, 64, 128) */
		localparam FAB_SU_RW = (NSU >= 64) ? 5 :
		                       ((NSU >= 32) ? 4 :
		                       ((NSU >= 4) ? 3 :
		                       ((NSU >= 2) ? 2 : 1)));
		localparam FAB_FW = LINE_BYTES * 8;
		localparam FAB_RFW = LINE_BYTES * 8 + 10 + FAB_SU_RW + 1;

		wire fab_vl_req, fab_vl_gnt, fab_vl_avail;
		wire [7:0] fab_vl_ptbase, fab_vl_go_ptbase;
		wire fab_fl_req, fab_fl_gnt, fab_fl_avail;
		wire fab_pt_rd, fab_pt_free;
		wire [7:0] fab_pt_idx, fab_pt_free_idx, fab_pt_done;
		wire [6:0] fab_pt_word;
		wire [31:0] fab_pt_rdata;
		wire fab_pt_exp_valid, fab_pt_exp_ready;
		wire [SU_PT_W-1:0] fab_pt_exp_packed;

		wire [SU_TRUNKS-1:0] fab_trunk_req_valid, fab_trunk_req_ready, fab_trunk_req_last;
		wire [SU_TRUNKS*FAB_FW-1:0] fab_trunk_req_data;
		wire [SU_TRUNKS-1:0] fab_trunk_rsp_valid, fab_trunk_rsp_ready;
		wire [SU_TRUNKS*FAB_RFW-1:0] fab_trunk_rsp_data;

		if (NSU == 1) begin : g_fab_sp_1
			assign spine_pt_scrub_busy = 1'b0;
			assign fab_vl_req = vl_req;
			assign vl_gnt = fab_vl_gnt;
			assign vl_ptbase = fab_vl_ptbase;
			assign fab_vl_go_ptbase = 8'd0;
			assign fab_fl_req = fl_req;
			assign fl_gnt = fab_fl_gnt;
			assign fab_pt_rd = pt_rd;
			assign fab_pt_idx = pt_idx;
			assign fab_pt_word = pt_word;
			assign pt_rdata = fab_pt_rdata;
			assign fab_pt_free = pt_free;
			assign fab_pt_free_idx = pt_free_idx;
			assign pt_done = fab_pt_done;
			assign fab_pt_exp_ready = 1'b1;
			wire unused_fab1 = &{1'b0, fab_vl_avail, fab_fl_avail, fab_pt_exp_valid, fab_pt_exp_packed};
		end else if (SU_HAS_GFX != 0) begin : g_fab_sp_gfx
			wire spine_pt_ok;
			wire [7:0] spine_pt_base;
			wire sp_pt_exp_end;
			wire [2:0] sp_pt_exp_blk;
			wire [SU_GRP_W-1:0] sp_pt_exp_grp;
			wire [6:0] sp_pt_exp_word;
			wire [SU_NPHYS-1:0] sp_pt_exp_mask;
			wire [DW-1:0] sp_pt_exp_wdata;
			assign {sp_pt_exp_end, sp_pt_exp_blk, sp_pt_exp_grp, sp_pt_exp_word, sp_pt_exp_mask, sp_pt_exp_wdata} = fab_pt_exp_packed;

			reg spine_vl_wait;
			reg [7:0] vl_ptbase_hold;
			always @(posedge clk or negedge core_rst_n) begin
				if (!core_rst_n) begin
					spine_vl_wait <= 1'b0;
					vl_ptbase_hold <= 8'd0;
				end else if (sess_abort) begin
					spine_vl_wait <= 1'b0;
					vl_ptbase_hold <= 8'd0;
				end else begin
					if (fab_vl_gnt) begin
						spine_vl_wait <= 1'b1;
						vl_ptbase_hold <= spine_pt_base;
					end else if (vl_go) begin
						spine_vl_wait <= 1'b0;
					end
				end
			end

			assign vl_gnt = fab_vl_gnt;
			assign vl_ptbase = spine_pt_base;
			assign fab_vl_req = vl_req && spine_pt_ok && !spine_vl_wait;
			assign fab_vl_go_ptbase = vl_ptbase_hold;
			assign fab_fl_req = fl_req;
			assign fl_gnt = fab_fl_gnt;
			assign fab_pt_rd = 1'b0;
			assign fab_pt_idx = 8'd0;
			assign fab_pt_word = 7'd0;
			assign fab_pt_free = 1'b0;
			assign fab_pt_free_idx = 8'd0;

			atg_su_pt #(
				.NPHYS(SU_NPHYS), .NWARPS(SU_NWARPS), .WARP_W(SU_WARP_W), .GRP_W(SU_GRP_W),
				.UOP_W(113), .PT_ENTRIES(SU_PT_ENTRIES), .VARY_WORDS(SU_VARY_WORDS), .SHARED_PT(1)
			) spine_pt (
				.clk(clk), .rst_n(core_rst_n), .sess_abort(sess_abort),
				.x_valid(1'b0), .x_warp({SU_WARP_W{1'b0}}), .x_grp({SU_GRP_W{1'b0}}),
				.x_uop(113'd0), .x_b({DW{1'b0}}), .x_mask({(2*SU_NPHYS){1'b0}}), .x_info(32'd0),
				.pt_exp_valid(fab_pt_exp_valid), .pt_exp_ready(fab_pt_exp_ready),
				.pt_exp_end(sp_pt_exp_end), .pt_exp_blk(sp_pt_exp_blk),
				.pt_exp_grp(sp_pt_exp_grp), .pt_exp_word(sp_pt_exp_word),
				.pt_exp_mask(sp_pt_exp_mask), .pt_exp_data(sp_pt_exp_wdata),
				.pt_rd(pt_rd), .pt_idx(pt_idx), .pt_word(pt_word), .pt_rdata(pt_rdata),
				.pt_free(pt_free), .pt_free_idx(pt_free_idx),
				.pt_ok(spine_pt_ok), .pt_take(fab_vl_gnt), .pt_warp({SU_WARP_W{1'b0}}),
				.pt_base(spine_pt_base), .vl_go(vl_go), .vl_mask(vl_mask), .pt_done(pt_done),
				.wc_end(1'b0), .wc_warp({SU_WARP_W{1'b0}}),
				.scrub(prot_scrub), .scrub_busy(spine_pt_scrub_busy)
			);
			wire unused_fab_gfx = &{1'b0, fab_vl_ptbase, fab_vl_avail, fab_fl_avail, fab_pt_rdata, fab_pt_done};
		end else begin : g_fab_sp_nogfx
			assign spine_pt_scrub_busy = 1'b0;
			assign vl_gnt = 1'b0;
			assign vl_ptbase = 8'd0;
			assign fl_gnt = 1'b0;
			assign pt_rdata = 32'd0;
			assign pt_done = 8'd0;
			assign fab_vl_req = 1'b0;
			assign fab_vl_go_ptbase = 8'd0;
			assign fab_fl_req = 1'b0;
			assign fab_pt_rd = 1'b0;
			assign fab_pt_idx = 8'd0;
			assign fab_pt_word = 7'd0;
			assign fab_pt_free = 1'b0;
			assign fab_pt_free_idx = 8'd0;
			assign fab_pt_exp_ready = 1'b1;
			wire unused_fab_ng = &{1'b0, vl_req, vl_we, vl_reg, vl_lane, vl_data, vl_go, vl_mask,
				fl_req, fl_we, fl_reg, fl_lane, fl_data, fl_pw_we, fl_pw_addr, fl_pw_data,
				fl_go, fl_mask, fl_info, pt_rd, pt_idx, pt_word, pt_free, pt_free_idx,
				fab_vl_gnt, fab_vl_ptbase, fab_vl_avail, fab_fl_gnt, fab_fl_avail,
				fab_pt_rdata, fab_pt_done, fab_pt_exp_valid, fab_pt_exp_packed};
		end

		wire        noc_st_we_u;
		wire [8:0]  noc_st_idx_u;
		wire [31:0] noc_st_wdata_u;
		wire        noc_cs_kick_u, noc_cs_mesh_u, noc_lc_kick_u, noc_scrub_u, noc_sess_abort_u;
		wire [3:0]  noc_inv_u;
		wire        noc_rst_n_u;
		wire        unused_noc_rst_pipe = noc_rst_n_u;
		atg_cp_st_pipe #(.IDX_W(9), .CTRL_W(9)) u_noc_st_pipe (
			.clk(clk), .rst_n(core_rst_n),
			.in_we(ust_we), .in_idx(ust_idx), .in_wdata(st_wdata),
			.in_ctrl({sess_abort, cs_kick, cs_mesh, lc_kick, inv, prot_scrub}),
			.out_we(noc_st_we_u), .out_idx(noc_st_idx_u), .out_wdata(noc_st_wdata_u),
			.out_ctrl({noc_sess_abort_u, noc_cs_kick_u, noc_cs_mesh_u, noc_lc_kick_u, noc_inv_u, noc_scrub_u}),
			.out_rst_n(noc_rst_n_u)
		);

		`define ATG_FAB_CONNS \
			.clk(clk), .rst_n(core_rst_n), .flush(1'b0), .sess_abort(noc_sess_abort_u), \
			.st_we(noc_st_we_u), .st_idx(noc_st_idx_u), .st_wdata(noc_st_wdata_u), \
			.cs_kick(noc_cs_kick_u), .cs_mesh(noc_cs_mesh_u), .lc_kick(noc_lc_kick_u), .inv(noc_inv_u), \
			.scrub(noc_scrub_u), .session_id(active_mmu_session), \
			.vl_req(fab_vl_req), .vl_gnt(fab_vl_gnt), .vl_ptbase(fab_vl_ptbase), .vl_avail(fab_vl_avail), \
			.vl_we(vl_we), .vl_reg(vl_reg), .vl_lane(vl_lane), .vl_data(vl_data), \
			.vl_go(vl_go), .vl_mask(vl_mask), .vl_go_ptbase(fab_vl_go_ptbase), \
			.fl_req(fab_fl_req), .fl_gnt(fab_fl_gnt), .fl_avail(fab_fl_avail), \
			.fl_we(fl_we), .fl_reg(fl_reg), .fl_lane(fl_lane), .fl_data(fl_data), \
			.fl_pw_we(fl_pw_we), .fl_pw_addr(fl_pw_addr), .fl_pw_data(fl_pw_data), \
			.fl_go(fl_go), .fl_mask(fl_mask), .fl_info(fl_info), \
			.pt_rd(fab_pt_rd), .pt_idx(fab_pt_idx), .pt_word(fab_pt_word), .pt_rdata(fab_pt_rdata), \
			.pt_free(fab_pt_free), .pt_free_idx(fab_pt_free_idx), .pt_done(fab_pt_done), \
			.pt_exp_valid(fab_pt_exp_valid), .pt_exp_ready(fab_pt_exp_ready), .pt_exp_packed(fab_pt_exp_packed), \
			.tx_valid(su_tx_valid), .tx_ready(su_tx_ready), .tx_op(su_tx_op), \
			.tx_slot(su_tx_slot), .tx_samp_slot(su_tx_samp_slot), .tx_vs(su_tx_vs), .tx_cs(su_tx_cs), \
			.tx_mask(su_tx_mask), .tx_coord(su_tx_coord), .tx_off(su_tx_off), \
			.tx_tag(su_tx_tag), .tx_last(su_tx_last), \
			.tr_valid(tr_valid), .tr_ready(tr_ready), .tr_tag(tr_tag), \
			.tr_data(tr_data), .tr_last(tr_last), \
			.ex_valid(su_ex_valid), .ex_ready(su_ex_ready), .ex_seq(su_ex_seq), \
			.ex_xy(su_ex_xy), .ex_mask(su_ex_mask), .ex_color(su_ex_color), .ex_color1(su_ex_color1), \
			.ex_has_src1(su_ex_has_src1), .ex_depth(su_ex_depth), .ex_last(su_ex_last), \
			.ex_aux(su_ex_aux), .ex_next(ex_next), \
			.trunk_req_valid(fab_trunk_req_valid), .trunk_req_ready(fab_trunk_req_ready), \
			.trunk_req_data(fab_trunk_req_data), .trunk_req_last(fab_trunk_req_last), \
			.trunk_rsp_valid(fab_trunk_rsp_valid), .trunk_rsp_ready(fab_trunk_rsp_ready), \
			.trunk_rsp_data(fab_trunk_rsp_data), \
			.at_valid(su_at_valid[0]), .at_ready(su_at_ready[0]), .at_op(su_at_op[3:0]), \
			.at_addr(su_at_addr[ATOM_AW-1:0]), .at_a(su_at_a[31:0]), .at_b(su_at_b[31:0]), \
			.at_stage(su_at_stage[1:0]), .at_rsp_valid(at_rsp_valid[0]), .at_old(at_old), .at_error(at_error), \
			.su0_mesh_valid(su_mesh_valid), .su0_mesh_ready(su_mesh_ready), .su0_mesh_tri(su_mesh_tri), \
			.su0_mesh_last(su_mesh_last), .su0_mesh_id(su_mesh_id), \
			.busy(su_busy_v[0]), .scrub_busy(su_scrub_v[0]), .fault(su_fault_v[0]), \
			.fault_kind(su_fault_kind_v[7:0]), .fault_addr(su_fault_addr_v[63:0]), .fault_stage(su_fault_stage_v[3:0]), .fault_wr(su_fault_wr_v[0]), .fsm0(su_fsm_v[3:0])

		`define ATG_FAB_PARAMS \
			.NPHYS(SU_NPHYS), .NWARPS(SU_NWARPS), .WARP_W(SU_WARP_W), .GRP_W(SU_GRP_W), \
			.NREGS(SU_NREGS), .SB_ENTRIES(SU_SB_ENTRIES), .SBE_W(SU_SBE_W), \
			.FRAG_RESERVE(SU_FRAG_RESERVE), .PACKED(SU_PACKED), \
			.PK_SHARED(SU_PK_SHARED), .SUBGROUP(SU_SUBGROUP), .MS4((HAS_RX != 0 && HAS_ROP != 0) ? MS4 : 0), \
			.HAS_MESH((HAS_VF != 0 && HAS_RX != 0 && HAS_ROP != 0) ? HAS_MESH : 0), .LDS_BYTES(SU_LDS_BYTES), .PT_ENTRIES(SU_PT_ENTRIES), \
			.VARY_WORDS(SU_VARY_WORDS), .ADDR_W(UNIT_ADDR_W), .LINE_BYTES(LINE_BYTES), \
			.LINE_SHIFT(LINE_SHIFT), .MRT_COUNT((HAS_VF != 0 && HAS_RX != 0 && HAS_ROP != 0) ? MRT_COUNT : 4'd0), .DUAL_SOURCE((HAS_ROP != 0) ? ROP_DUAL_SOURCE : 0), \
			.SHARED_PT(SU_SHARED_PT), .HAS_GFX(SU_HAS_GFX ? 1 : 0), .HAS_TU(HAS_TU != 0 ? 1 : 0), \
			.SKIP_EMPTY(SU_SKIP_EMPTY), \
			.GHCI_MINOR(GHCI_MINOR), \
			.ENABLE_DISPATCH_BASE(ENABLE_DISPATCH_BASE), \
			.ENABLE_MULTIVIEW(ENABLE_MULTIVIEW), \
			.ENABLE_NON_UNIFORM_TEX_IDX(ENABLE_NON_UNIFORM_TEX_IDX), \
			.ENABLE_ZERO_INIT_WG_MEM(ENABLE_ZERO_INIT_WG_MEM), \
			.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT), \
			.ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT), \
			.ENABLE_SHADER_INT8(ENABLE_SHADER_INT8), \
			.ENABLE_INT64_ATOMIC(ENABLE_INT64_ATOMIC), \
			.ENABLE_INT_DOT_PRODUCT(ENABLE_INT_DOT_PRODUCT), \
			.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL), \
			.HAS_ROP(HAS_ROP != 0 ? 1 : 0), .SU_RW(FAB_SU_RW), .FW(FAB_FW), .RFW(FAB_RFW), .PT_W(SU_PT_W)

		if (NSU == 1) begin : g_fab_n1
			atg_su_fabric_n1 #(`ATG_FAB_PARAMS) u_fab (`ATG_FAB_CONNS);
		end else if (NSU == 2) begin : g_fab_n2
			atg_su_fabric_n2 #(`ATG_FAB_PARAMS) u_fab (`ATG_FAB_CONNS);
		end else if (NSU == 4) begin : g_fab_n4
			atg_su_fabric_n4 #(`ATG_FAB_PARAMS) u_fab (`ATG_FAB_CONNS);
		end else if (NSU == 8) begin : g_fab_n8
			atg_su_fabric_n8 #(`ATG_FAB_PARAMS) u_fab (`ATG_FAB_CONNS);
		end else if (NSU == 16) begin : g_fab_n16
			atg_su_fabric_n16 #(`ATG_FAB_PARAMS) u_fab (`ATG_FAB_CONNS);
		end else if (NSU == 32) begin : g_fab_n32
			atg_su_fabric_n32 #(`ATG_FAB_PARAMS) u_fab (`ATG_FAB_CONNS);
		end else if (NSU == 64) begin : g_fab_n64
			atg_su_fabric_n64 #(`ATG_FAB_PARAMS) u_fab (`ATG_FAB_CONNS);
		end else begin : g_fab_n128
			atg_su_fabric_n128 #(`ATG_FAB_PARAMS) u_fab (`ATG_FAB_CONNS);
		end
		`undef ATG_FAB_CONNS
		`undef ATG_FAB_PARAMS

		for (gt = 0; gt < SU_TRUNKS; gt = gt + 1) begin : g_trunk_amb
			atg_rt_to_amb #(
				.ADDR_W(UNIT_ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
				.RW(FAB_SU_RW), .FW(FAB_FW), .RFW(FAB_RFW)
			) u_rt_to_amb (
				.clk(clk), .rst_n(core_rst_n), .flush(1'b0),
				.t_req_valid(fab_trunk_req_valid[gt]), .t_req_ready(fab_trunk_req_ready[gt]),
				.t_req_data(fab_trunk_req_data[gt*FAB_FW +: FAB_FW]), .t_req_last(fab_trunk_req_last[gt]),
				.t_rsp_valid(fab_trunk_rsp_valid[gt]), .t_rsp_ready(fab_trunk_rsp_ready[gt]),
				.t_rsp_data(fab_trunk_rsp_data[gt*FAB_RFW +: FAB_RFW]),
				.m_req_valid(u_req_valid[C_SU + gt]), .m_req_ready(u_req_ready[C_SU + gt]),
				.m_req_write(u_req_write[C_SU + gt]), .m_req_exec(u_req_exec[C_SU + gt]),
				.m_req_line(u_req_line[(C_SU + gt)*UNIT_LA_W +: UNIT_LA_W]),
				.m_req_be(u_req_be[(C_SU + gt)*LINE_BYTES +: LINE_BYTES]),
				.m_req_wdata(u_req_wdata[(C_SU + gt)*LINE_BITS +: LINE_BITS]),
				.m_req_tag(u_req_tag[(C_SU + gt)*8 +: 8]),
				.m_req_chk(), .m_req_tbl(), .m_req_slot(), .m_req_session(),
				.m_rsp_valid(u_rsp_valid[C_SU + gt]), .m_rsp_write(u_rsp_write[C_SU + gt]),
				.m_rsp_tag(u_rsp_tag[(C_SU + gt)*8 +: 8]),
				.m_rsp_rdata(u_rsp_rdata[(C_SU + gt)*LINE_BITS +: LINE_BITS]),
				.m_rsp_error(u_rsp_error[C_SU + gt]),
				.m_rsp_nocache(u_rsp_nocache[C_SU + gt])
			);
		end
	end

	if (NSU > 0) begin : g_atom
		/*
		 * The SUs' ISA fault: the OR, and FAULT_ADDR = the PC of the
		 * lowest-numbered SU that faults in that cycle (ghci §12.6).
		 */
		wire atom_busy;
		reg [7:0] fkind;
		reg [63:0] fault_pc;
		reg [3:0] fault_stg;
		reg fault_w;
		integer j;

		always @(*) begin
			fkind = 8'h01;
			fault_pc = 64'd0;
			fault_stg = 4'd0;
			fault_w = 1'b0;
			for (j = SU_STAT_PORTS - 1; j >= 0; j = j - 1)
				if (su_fault_v[j]) begin
					fkind = su_fault_kind_v[j*8 +: 8];
					fault_pc = su_fault_addr_v[j*64 +: 64];
					fault_stg = su_fault_stage_v[j*4 +: 4];
					fault_w = su_fault_wr_v[j];
				end
		end
		assign su_busy = |su_busy_v || atom_busy;
		assign su_fault = |su_fault_v;
		assign su_fault_kind = fkind;
		assign su_fault_addr = fault_pc;
		assign su_fault_stage = fault_stg;
		assign su_fault_wr = fault_w;

		if (HAS_ATOM != 0) begin : g_mc_atom
			atg_mc_atom #(
				.ADDR_W(UNIT_ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT), .NATOM(ATOM_PORTS),
				.AW(ATOM_PORTS > 1 ? $clog2(ATOM_PORTS) : 1),
				.ENABLE_INT64_ATOMIC(ENABLE_INT64_ATOMIC)
			) atom (
				.clk(clk), .rst_n(core_rst_n), .sess_abort(sess_abort),
				.at_valid(at_valid), .at_ready(at_ready), .at_op(at_op), .at_addr(at_addr),
				.at_a(at_a), .at_b(at_b), .at_stage(su_mc_at_stage), .at_rsp_valid(mc_at_rsp_valid), .at_old(mc_at_old),
				.at_error(mc_at_error), .busy(atom_busy),
				.req_valid(u_req_valid[C_ATOM]), .req_ready(u_req_ready[C_ATOM]),
				.req_write(u_req_write[C_ATOM]), .req_line(u_req_line[C_ATOM*UNIT_LA_W +: UNIT_LA_W]),
				.req_be(u_req_be[C_ATOM*LINE_BYTES +: LINE_BYTES]),
				.req_wdata(u_req_wdata[C_ATOM*LINE_BITS +: LINE_BITS]),
				.req_tag(u_req_tag[C_ATOM*8 +: 8]),
				.rsp_valid(u_rsp_valid[C_ATOM]), .rsp_write(u_rsp_write[C_ATOM]), .rsp_tag(u_rsp_tag[C_ATOM*8 +: 8]),
				.rsp_rdata(u_rsp_rdata[C_ATOM*LINE_BITS +: LINE_BITS]), .rsp_error(u_rsp_error[C_ATOM])
			);
		end else begin : g_atom_in_mc
			/* The STC's busy covers its atomic. */
			assign atom_busy = 1'b0;
			assign at_ready = {ATOM_PORTS{1'b0}};
			assign mc_at_rsp_valid = {ATOM_PORTS{1'b0}};
			assign mc_at_old = 32'd0;
			assign mc_at_error = 1'b0;
			wire unused_at = &{1'b0, at_valid, at_op, at_addr, at_a, at_b, su_mc_at_stage};
		end
	end else begin : g_no_su
		assign spine_pt_scrub_busy = 1'b0;
		assign su_at_stage = 2'd0;
		assign su_busy = 1'b0;
		assign su_fault = 1'b0;
		assign su_fault_kind = 8'h01;
		assign su_fault_addr = 64'd0;
		assign su_fault_stage = 4'd0;
		assign su_fault_wr = 1'b0;
		assign vl_gnt = 1'b0;
		assign vl_ptbase = 8'd0;
		assign fl_gnt = 1'b0;
		assign pt_rdata = 32'd0;
		assign pt_done = 8'd0;
		assign su_tx_valid = 1'b0;
		assign su_tx_op = 8'd0;
		assign su_tx_slot = 16'd0;
		assign su_tx_samp_slot = 16'd0;
		assign su_tx_vs = 1'b0;
			assign su_tx_cs = 1'b0;
		assign su_tx_mask = 4'd0;
		assign su_tx_coord = 640'd0;
		assign su_tx_off = 12'd0;
		assign su_tx_tag = 16'd0;
		assign su_tx_last = 1'b0;
		assign tr_ready = 1'b0;
		assign su_ex_valid = 1'b0;
		assign su_ex_seq = 16'd0;
		assign su_ex_xy = 32'd0;
		assign su_ex_mask = 4'd0;
		assign su_ex_color = 512'd0;
		assign su_ex_color1 = 512'd0;
		assign su_ex_has_src1 = 1'b0;
		assign su_ex_depth = 128'd0;
		assign su_ex_last = 1'b0;
		assign su_ex_aux = 167'd0;
		assign su_at_valid = 1'b0;
		assign su_at_op = 4'd0;
		assign su_at_addr = {(ATOM_PORTS*ATOM_AW){1'b0}};
		assign su_at_a = 32'd0;
		assign su_at_b = 32'd0;
		assign at_ready = 1'b0;
		assign mc_at_rsp_valid = 1'b0;
		assign mc_at_old = 32'd0;
		assign mc_at_error = 1'b0;
		assign su_busy_v = 1'b0;
		assign su_fault_v = 1'b0;
		assign su_scrub_v = 1'b0;
		assign su_fault_kind_v = 8'd0;
		assign su_fault_addr_v = 64'd0;
		assign su_fsm_v = 4'd0;
		assign su_mesh_valid = 1'b0;
		assign su_mesh_tri = 702'd0;
		assign su_mesh_last = 1'b0;
		assign su_mesh_id = 16'd0;
		wire unused_su = &{1'b0, cs_kick, lc_kick, inv, vl_req, vl_we, vl_reg, vl_lane, vl_data,
			vl_go, vl_mask, fl_req, fl_we, fl_reg, fl_lane, fl_data, fl_pw_we, fl_pw_addr,
			fl_pw_data, fl_go, fl_mask, fl_info, pt_rd, pt_idx, pt_word, pt_free, pt_free_idx,
			su_tx_ready, tr_valid, tr_tag, tr_data, tr_last, su_ex_ready, ex_next,
			su_at_ready, at_rsp_valid,
			at_old, at_error, su_busy_v, su_fault_v, su_fault_kind_v, su_fault_addr_v, su_at_valid, su_at_op, su_at_addr,
			su_at_a, su_at_b, su_mesh_ready,
			at_valid, at_op, at_addr, at_a, at_b, su_mc_at_stage, at_ready, mc_at_rsp_valid, mc_at_old, mc_at_error};
	end
	endgenerate

	/* Hardware MMU node on atg_top_fabric (HAS_HW_WALKER=1) or flat bypass */
	assign active_mmu_session = (PROT && prot_unit != 6'd0) ? prot_unit_tag[3:0] : cp_active_session;
	wire [MMU_NCLIENTS*8-1:0] mmu_client_mc_map;

	genvar gi;
	generate
	for (gi = 0; gi < NCLIENT; gi = gi + 1) begin : g_mmu_port
		localparam IS_UNIT_CLIENT = (gi == 1 && HAS_BLT != 0) ||
		                            (HAS_VF != 0 && gi == C_VF) ||
		                            (HAS_TU != 0 && gi == C_TU) ||
		                            (HAS_ROP != 0 && gi == C_ROP) ||
		                            (HAS_ATOM != 0 && gi == C_ATOM) ||
		                            (gi >= C_SU);
		localparam GI_MMU_IDX = (gi == 1 && HAS_BLT != 0) ? MMU_BLT :
		                        (HAS_VF != 0 && gi == C_VF) ? MMU_VF :
		                        (HAS_TU != 0 && gi == C_TU) ? MMU_TU :
		                        (HAS_ROP != 0 && gi == C_ROP) ? MMU_ROP :
		                        (HAS_ATOM != 0 && gi == C_ATOM) ? MMU_ATOM :
		                        (gi >= C_SU) ? (MMU_SU + (gi - C_SU)) : 0;
		localparam GI_EXEC = (gi >= C_SU) && !SU_NOC_ACTIVE && (((gi - C_SU) & 1) != 0);

		if ((gi < C_SU) || !SU_NOC_ACTIVE) begin : g_exec_static
			assign u_req_exec[gi] = GI_EXEC ? 1'b1 : 1'b0;
		end

		if (IS_UNIT_CLIENT) begin : g_u
			wire [63:0] u_line64 = {{(64-UNIT_LA_W){1'b0}}, u_req_line[gi*UNIT_LA_W +: UNIT_LA_W]};
			assign mmu_client_mc_map[GI_MMU_IDX*8 +: 8] = gi[7:0];
			assign c_req_valid[gi] = u_req_valid[gi];
			assign u_req_ready[gi] = c_req_ready[gi];
			assign c_req_write[gi] = u_req_write[gi];
			assign c_req_line[gi*LA_W +: LA_W] = u_line64[LA_W-1:0];
			assign c_req_be[gi*LINE_BYTES +: LINE_BYTES] = u_req_be[gi*LINE_BYTES +: LINE_BYTES];
			assign c_req_wdata[gi*LINE_BITS +: LINE_BITS] = u_req_wdata[gi*LINE_BITS +: LINE_BITS];
			assign c_req_tag[gi*8 +: 8] = u_req_tag[gi*8 +: 8];
			assign c_req_chk[gi] = u_req_chk[gi];
			assign c_req_tbl[gi] = u_req_tbl[gi];
			assign c_req_slot[gi*6 +: 6] = u_req_slot[gi*6 +: 6];
			assign c_req_session[gi*4 +: 4] = active_mmu_session;
			assign c_req_exec_type[gi*2 +: 2] = u_req_exec[gi] ? 2'b10 : (u_req_write[gi] ? 2'b01 : 2'b00);
			assign c_req_nocache[gi] = 1'b0;
			assign c_req_prot[gi] = 1'b0;
			assign c_req_virt[gi] = (HAS_HW_WALKER != 0) ? 1'b1 : 1'b0;
			assign u_rsp_valid[gi] = rsp_valid[gi];
			assign u_rsp_write[gi] = rsp_write_v[gi];
			assign u_rsp_tag[gi*8 +: 8] = rsp_tag_v[gi*8 +: 8];
			assign u_rsp_rdata[gi*LINE_BITS +: LINE_BITS] = rsp_rdata_v[gi*LINE_BITS +: LINE_BITS];
			assign u_rsp_error[gi] = rsp_error_v[gi];
			assign u_rsp_nocache[gi] = rsp_nocache[gi];
		end else begin : g_phys_unused
			assign u_req_ready[gi] = 1'b0;
			assign u_rsp_valid[gi] = 1'b0;
			assign u_rsp_write[gi] = 1'b0;
			assign u_rsp_tag[gi*8 +: 8] = 8'd0;
			assign u_rsp_rdata[gi*LINE_BITS +: LINE_BITS] = {LINE_BITS{1'b0}};
			assign u_rsp_error[gi] = 1'b0;
			assign u_rsp_nocache[gi] = 1'b0;
			if (gi != 1) begin : g_phys_zero
				assign u_req_valid[gi] = 1'b0;
				assign u_req_write[gi] = 1'b0;
				assign u_req_line[gi*UNIT_LA_W +: UNIT_LA_W] = {UNIT_LA_W{1'b0}};
				assign u_req_be[gi*LINE_BYTES +: LINE_BYTES] = {LINE_BYTES{1'b0}};
				assign u_req_wdata[gi*LINE_BITS +: LINE_BITS] = {LINE_BITS{1'b0}};
				assign u_req_tag[gi*8 +: 8] = 8'd0;
				wire unused_phys_u = &{1'b0, u_req_chk[gi], u_req_tbl[gi], u_req_slot[gi*6 +: 6], u_req_exec[gi]};
			end else begin : g_no_blt_sink
				assign c_req_valid[1] = u_req_valid[1];
				assign c_req_write[1] = u_req_write[1];
				assign c_req_line[1*LA_W +: LA_W] = {LA_W{1'b0}};
				assign c_req_be[1*LINE_BYTES +: LINE_BYTES] = u_req_be[1*LINE_BYTES +: LINE_BYTES];
				assign c_req_wdata[1*LINE_BITS +: LINE_BITS] = u_req_wdata[1*LINE_BITS +: LINE_BITS];
				assign c_req_tag[1*8 +: 8] = u_req_tag[1*8 +: 8];
				assign c_req_chk[1] = 1'b0;
				assign c_req_tbl[1] = 1'b0;
				assign c_req_slot[1*6 +: 6] = 6'd0;
				assign c_req_session[1*4 +: 4] = 4'd0;
				assign c_req_exec_type[1*2 +: 2] = 2'd0;
				assign c_req_nocache[1] = 1'b0;
				assign c_req_prot[1] = 1'b0;
				assign c_req_virt[1] = 1'b0;
				wire unused_no_blt = &{1'b0, u_req_line[1*UNIT_LA_W +: UNIT_LA_W],
					u_req_chk[1], u_req_tbl[1], u_req_slot[1*6 +: 6], u_req_exec[1]};
			end
		end
	end

	if (HAS_HW_WALKER != 0) begin : g_mmu
		wire mmu_cp_pt_we, mmu_cp_fl_trig, mmu_cp_fl_all, mmu_cp_fl_busy;
		wire [3:0] mmu_cp_pt_sess, mmu_cp_fl_sess;
		wire [PA_BITS-13:0] mmu_cp_pt_base;
		wire mmu_f_valid, mmu_f_write;
		wire [3:0] mmu_f_kind, mmu_f_sess;
		wire mmu_mb_valid, mmu_mb_write;
		wire [3:0] mmu_mb_kind, mmu_mb_sess;
		wire [7:0] mmu_mb_client;
		wire [VA_BITS-1:0] mmu_mb_addr;
		reg mmu_mb_sent_r;
		wire mmu_mb_pulse = mmu_mb_valid && !mmu_mb_sent_r;
		wire [MMU_FC_W-1:0] mmu_f_client;
		wire [VA_BITS-1:0] mmu_f_addr;

		if (MMU_NCLIENTS_RAW == 0) begin : g_mmu_empty_client
			assign mmu_client_mc_map = 8'd0;
		end

		assign any_brg_inflight = 1'b0;

		atg_cp_mmu #(
			.VA_BITS(VA_BITS),
			.PA_BITS(PA_BITS),
			.NUM_CLIENTS(MMU_NCLIENTS),
			.FC_W(MMU_FC_W),
			.USE_MAP_PORT(1),
			.HAS_PMEM(PMEM)
		) u_cp_mmu (
			.clk(clk),
			.rst_n(core_rst_n),
			.sb_we(sb_we),
			.sb_re(sb_re),
			.sb_idx(sb_idx),
			.sb_wdata(sb_wdata),
			.sb_rdata(mmu_sb_rdata),
			.boot_caps(32'd0),
			.device_caps(32'd0),
			.cp_pt_root_we(mmu_cp_pt_we),
			.cp_pt_root_session(mmu_cp_pt_sess),
			.cp_pt_root_base(mmu_cp_pt_base),
			.cp_flush_trigger(mmu_cp_fl_trig),
			.cp_flush_all(mmu_cp_fl_all),
			.cp_flush_session(mmu_cp_fl_sess),
			.mmu_flush_busy(mmu_cp_fl_busy),
			.bridge_inflight({MMU_NCLIENTS*8{1'b0}}),
			.client_mc_map(mmu_client_mc_map),
			.mmu_fault_valid(mmu_f_valid),
			.mmu_fault_kind(mmu_f_kind),
			.mmu_fault_session(mmu_f_sess),
			.mmu_fault_client(mmu_f_client),
			.mmu_mc_client_valid(mmu_mb_pulse),
			.mmu_mc_client(mmu_mb_client),
			.mmu_fault_addr(mmu_f_addr),
			.mmu_fault_write(mmu_f_write),
			.brg_fault_valid({MMU_NCLIENTS{1'b0}}),
			.brg_fault_session({MMU_NCLIENTS*4{1'b0}}),
			.brg_fault_addr({MMU_NCLIENTS*VA_BITS{1'b0}}),
			.brg_fault_write({MMU_NCLIENTS{1'b0}}),
			.ctl_fault_valid(ctl_mmu_fault),
			.ctl_fault_kind(ctl_mmu_fault_kind),
			.ctl_fault_session(ctl_mmu_fault_session),
			.ctl_fault_sess_id(ctl_mmu_fault_sess_id),
			.ctl_fault_mc_client(ctl_mmu_fault_client),
			.ctl_fault_addr(ctl_mmu_fault_addr),
			.ctl_fault_write(ctl_mmu_fault_write),
			.hcr_ridx(hcr_ridx),
			.hcr_rdata(mmu_hcr_rdata),
			.fault_session_clear(cp_fault_session_clear),
			.fault_session_tag(cp_fault_session_tag),
			.u_req(u_req),
			.active_session(active_mmu_session),
			.drain_ok(drain_ok),
			.scrub_busy(su_scrub_any),
			.su_kick(draw_kick || cs_kick),
			.u_ok(mmu_u_ok),
			.sw_inv(mmu_sw_inv),
			.su_scrub(mmu_scrub),
			.active_sess_id(mmu_active_sess_id),
			.sess_protected(mmu_sess_protected)
		);

		wire mmu_mb_ready = mmu_mb_sent_r && ctl_mmu_fault;
		always @(posedge clk or negedge core_rst_n) begin
			if (!core_rst_n)
				mmu_mb_sent_r <= 1'b0;
			else if (mmu_mb_pulse)
				mmu_mb_sent_r <= 1'b1;
			else if (mmu_mb_ready)
				mmu_mb_sent_r <= 1'b0;
		end
		assign mmu_f_valid = mmu_mb_pulse;
		assign mmu_f_kind = mmu_mb_kind;
		assign mmu_f_sess = mmu_mb_sess;
		assign mmu_f_client = {MMU_FC_W{1'b0}};
		assign mmu_f_addr = mmu_mb_addr;
		assign mmu_f_write = mmu_mb_write;
		assign mmu_walk_req_valid = 1'b0;
		assign mmu_walk_req_addr = {PA_BITS{1'b0}};

		atg_mmu_node #(
			.VA_BITS(VA_BITS),
			.PA_BITS(PA_BITS),
			.VRAM_AW(MC_ADDR_W),
			.LINE_BYTES(LINE_BYTES),
			.LINE_SHIFT(LINE_SHIFT)
		) u_mmu (
			.clk(clk),
			.rst_n(core_rst_n),
			.tlb_mmu_req_valid(tlb_mmu_req_valid),
			.tlb_mmu_req_session(tlb_mmu_req_session),
			.tlb_mmu_req_va(tlb_mmu_req_va),
			.tlb_mmu_req_type(tlb_mmu_req_type),
			.tlb_mmu_req_client(tlb_mmu_req_client),
			.tlb_mmu_req_perm_viol(tlb_mmu_req_perm_viol),
			.tlb_mmu_req_ready(tlb_mmu_req_ready),
			.tlb_mmu_rsp_valid(tlb_mmu_rsp_valid),
			.tlb_mmu_rsp_ppn(tlb_mmu_rsp_ppn),
			.tlb_mmu_rsp_flags(tlb_mmu_rsp_flags),
			.tlb_mmu_rsp_coherent(tlb_mmu_rsp_coherent),
			.tlb_mmu_rsp_fault(tlb_mmu_rsp_fault),
			.fab_req_valid(c_req_valid[C_MMU]),
			.fab_req_ready(c_req_ready[C_MMU]),
			.fab_req_write(c_req_write[C_MMU]),
			.fab_req_line(c_req_line[C_MMU*LA_W +: LA_W]),
			.fab_req_be(c_req_be[C_MMU*LINE_BYTES +: LINE_BYTES]),
			.fab_req_wdata(c_req_wdata[C_MMU*LINE_BITS +: LINE_BITS]),
			.fab_req_tag(c_req_tag[C_MMU*8 +: 8]),
			.fab_req_virt(),
			.fab_rsp_valid(rsp_valid[C_MMU]),
			.fab_rsp_write(rsp_write_v[C_MMU]),
			.fab_rsp_tag(rsp_tag_v[C_MMU*8 +: 8]),
			.fab_rsp_rdata(rsp_rdata_v[C_MMU*LINE_BITS +: LINE_BITS]),
			.fab_rsp_error(rsp_error_v[C_MMU]),
			.cp_pt_root_we(mmu_cp_pt_we),
			.cp_pt_root_session(mmu_cp_pt_sess),
			.cp_pt_root_base(mmu_cp_pt_base),
			.cp_flush_trigger(mmu_cp_fl_trig),
			.cp_flush_all(mmu_cp_fl_all),
			.cp_flush_session(mmu_cp_fl_sess),
			.tlb_flush_valid(tlb_flush_valid),
			.tlb_flush_all(tlb_flush_all),
			.tlb_flush_session(tlb_flush_session),
			.tlb_flush_done(tlb_flush_done),
			.cp_flush_busy(mmu_cp_fl_busy),
			.mb_valid(mmu_mb_valid),
			.mb_ready(mmu_mb_ready),
			.mb_kind(mmu_mb_kind),
			.mb_session(mmu_mb_sess),
			.mb_client(mmu_mb_client),
			.mb_addr(mmu_mb_addr),
			.mb_write(mmu_mb_write)
		);
		wire unused_mmu_node = &{1'b0, rsp_nocache[C_MMU]};
	end else begin : g_no_mmu
		assign tlb_mmu_req_ready = 1'b0;
		assign tlb_mmu_rsp_valid = 1'b0;
		assign tlb_mmu_rsp_ppn = {(PA_BITS-12){1'b0}};
		assign tlb_mmu_rsp_flags = 6'd0;
		assign tlb_mmu_rsp_coherent = 1'b0;
		assign tlb_mmu_rsp_fault = 1'b0;
		assign tlb_flush_valid = 1'b0;
		assign tlb_flush_all = 1'b0;
		assign tlb_flush_session = 4'd0;
		assign any_brg_inflight = 1'b0;
		assign mmu_sb_rdata = 32'd0;
		assign mmu_hcr_rdata = 32'd0;
		assign ctl_mmu_fault = 1'b0;
		assign ctl_mmu_fault_write = 1'b0;
		assign ctl_mmu_fault_kind = 4'd0;
		assign ctl_mmu_fault_session = 4'd0;
		assign ctl_mmu_fault_sess_id = 16'd0;
		assign ctl_mmu_fault_client = 8'd0;
		assign ctl_mmu_fault_addr = {VA_BITS{1'b0}};
		assign mmu_u_ok = 1'b1;
		assign mmu_sw_inv = 1'b0;
		assign mmu_scrub = 1'b0;
		assign mmu_active_sess_id = 16'd0;
		assign mmu_sess_protected = 16'd0;
		assign mmu_walk_req_valid = 1'b0;
		assign mmu_walk_req_addr = {PA_BITS{1'b0}};
		assign mmu_client_mc_map = {MMU_NCLIENTS*8{1'b0}};
		wire unused_no_mmu = &{1'b0, active_mmu_session, mmu_walk_req_ready, mmu_walk_rsp_valid,
			mmu_walk_rsp_data, mmu_walk_rsp_error, mmu_client_mc_map};
	end
	endgenerate

	/* Unimplemented optional features do not elaborate when enabled. */
	generate
	if (RX_ENABLE_POLYGON_MODE != 0) begin : g_bad_polygon_mode
		atg_top_error_polygon_mode_not_implemented u_bad ();
	end
	if (ROP_ENABLE_DEPTH32F_S8 != 0) begin : g_bad_d32s8
		atg_top_error_depth32f_s8_not_implemented u_bad ();
	end
	if (ROP_ENABLE_STENCIL8 != 0) begin : g_bad_s8
		atg_top_error_stencil8_not_implemented u_bad ();
	end
	endgenerate

	wire unused_ok = &{1'b0, blt_done, rsp_nocache, u_rsp_nocache};
endmodule

`default_nettype wire
