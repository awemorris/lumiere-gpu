/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg1_regs.vh: Lumiere GPU (ATG1) vendor CPFW control-path window
 * definitions (0x170..0x17F and 0x1A0..0x1BF), moved from ghci_regs.vh
 * because CPFW register contents are vendor-defined (ghci.md §4).
 */

/* verilator lint_off UNUSEDPARAM */

localparam [16:0] GHCI_CPFW_CTRL    = 17'h00170;
localparam [16:0] GHCI_CPFW_STATUS  = 17'h00174;
localparam [16:0] GHCI_CPFW_VERSION = 17'h00178;
localparam [16:0] GHCI_CPFW_IBASE   = 17'h001A0;
localparam [16:0] GHCI_CPFW_IWORDS  = 17'h001A4;
localparam [16:0] GHCI_CPFW_DBASE   = 17'h001A8;
localparam [16:0] GHCI_CPFW_DWORDS  = 17'h001AC;
localparam [16:0] GHCI_CPFW_MBOX0   = 17'h001B0;

/*
 * Lumiere debug words in GHCI reserved offsets (debug only, temporary, not
 * part of the GHCI specification; a later revision may remove or move them).
 * ATG1_DBG_PIPE_FSM is the live unit-busy and state word; ATG1_DBG_PIPE_FSM_WDT
 * is a copy latched when the watchdog fault is taken (cleared only by the
 * power-on reset).  Layout: docs/rtl_guide_for_sw.md section 3.1.1.
 */
localparam [16:0] ATG1_DBG_PIPE_FSM     = 17'h0007C;
localparam [16:0] ATG1_DBG_PIPE_FSM_WDT = 17'h00088;

/* CPFW_CTRL and CPFW_STATUS bits. */
localparam GHCI_CPFW_CTRL_LOAD    = 0;
localparam GHCI_CPFW_CTRL_RUN     = 1;
localparam GHCI_CPFW_CTRL_HALT    = 2;
localparam GHCI_CPFW_STATUS_READY   = 0;
localparam GHCI_CPFW_STATUS_FAULT   = 1;
localparam GHCI_CPFW_STATUS_ALIVE   = 2;
localparam GHCI_CPFW_STATUS_STOPPED = 3;	/* the core is stopped or held in reset */
localparam GHCI_CPFW_STATUS_LOADING = 4;

/*
 * Internal STATE register file of the ATG1 command processor (not part of
 * the GHCI host interface; moved from ghci_regs.vh, review item W12).  The
 * public MMIO is only the control path 0x000..0x1FF (ghci.md section 3).
 */
localparam [16:0] GHCI_STATE_BASE   = 17'h01000;	/* Internal STATE[0..511] */

/* STATE indices of the BLT range (0x000-0x01F). */
localparam [8:0] GHCI_S_BLT_OP = 9'h000;
localparam [8:0] GHCI_S_BLT_DST_BASE = 9'h001;
localparam [8:0] GHCI_S_BLT_DST_STRIDE = 9'h002;
localparam [8:0] GHCI_S_BLT_SRC_BASE = 9'h003;
localparam [8:0] GHCI_S_BLT_SRC_STRIDE = 9'h004;
localparam [8:0] GHCI_S_BLT_DST_XY = 9'h005;
localparam [8:0] GHCI_S_BLT_SRC_XY = 9'h006;
localparam [8:0] GHCI_S_BLT_SIZE = 9'h007;
localparam [8:0] GHCI_S_BLT_COLOR = 9'h008;
localparam [8:0] GHCI_S_BLT_CLIP_MIN = 9'h009;
localparam [8:0] GHCI_S_BLT_CLIP_MAX = 9'h00A;
localparam [8:0] GHCI_S_BLT_RESOLVE = 9'h00B;	/* draft, CAPS[29] */
localparam [8:0] GHCI_S_BLT_COLOR1 = 9'h00C;	/* CAPS[30]: bits 63:32 of a 64- or 128-bit FILL */
localparam [8:0] GHCI_S_BLT_COLOR2 = 9'h00D;	/* bits 95:64 */
localparam [8:0] GHCI_S_BLT_COLOR3 = 9'h00E;	/* bits 127:96 */
localparam [8:0] GHCI_S_BLT_SRC_SLICE = 9'h00F;	/* 3D volume source slice stride in bytes */
localparam [8:0] GHCI_S_BLT_DST_SLICE = 9'h010;	/* 3D volume destination slice stride in bytes */
localparam [8:0] GHCI_S_BLT_DEPTH     = 9'h011;	/* 3D volume slice depth count */
localparam [8:0] GHCI_S_BLT_DST_BASE_HI = 9'h012;	/* bits [63:32] of dst VA */
localparam [8:0] GHCI_S_BLT_SRC_BASE_HI = 9'h013;	/* bits [63:32] of src VA */

/*
 * The other STATE ranges.  docs/ghci.md section 8.3 defines the program
 * range; the VF, RX, ROP and TU ranges and the vendor words are
 * Lumiere's layout until the draft defines them (design section 2.3).
 */
localparam [8:0] GHCI_S_BLT = 9'h000;
localparam [8:0] GHCI_S_VF = 9'h020;
localparam [8:0] GHCI_S_RX = 9'h050;
localparam [8:0] GHCI_S_ROP = 9'h070;
localparam [8:0] GHCI_S_TU = 9'h090;	/* 16 slots of 16 words */
localparam [9:0] GHCI_S_TU_VS = 10'h200;	/* CAPS[30]: the vertex stage's 16 slots */
localparam [9:0] GHCI_S_END = 10'h300;	/* CAPS[30]: STATE has 0x000-0x2FF */
localparam [8:0] GHCI_S_PROG = 9'h190;
localparam [8:0] GHCI_S_SA = 9'h1B0;	/* reserved */

/* Extended ROP for MRT 8 attachments (0x1B0-0x1BF, CAPS[30]). */
localparam [8:0] GHCI_S_RT_EXT = 9'h1B0;
localparam [8:0] GHCI_S_RT4_BASE = 9'h1B0;
localparam [8:0] GHCI_S_RT4_STRIDE = 9'h1B1;
localparam [8:0] GHCI_S_RT5_BASE = 9'h1B2;
localparam [8:0] GHCI_S_RT5_STRIDE = 9'h1B3;
localparam [8:0] GHCI_S_RT6_BASE = 9'h1B4;
localparam [8:0] GHCI_S_RT6_STRIDE = 9'h1B5;
localparam [8:0] GHCI_S_RT7_BASE = 9'h1B6;
localparam [8:0] GHCI_S_RT7_STRIDE = 9'h1B7;
localparam [8:0] GHCI_S_BLEND4 = 9'h1B8;
localparam [8:0] GHCI_S_BLEND5 = 9'h1B9;
localparam [8:0] GHCI_S_BLEND6 = 9'h1BA;
localparam [8:0] GHCI_S_BLEND7 = 9'h1BB;
localparam [8:0] GHCI_S_RT_FORMATS1 = 9'h1BC;	/* GhciFormats of attachments 4-7 */
localparam [8:0] GHCI_S_WRITE_MASK1 = 9'h1BD;	/* Write masks for attachments 4-7 */
localparam [8:0] GHCI_S_ATTR_DST = 9'h1C0;	/* VF: ATTR_DST[0..15] */
localparam [8:0] GHCI_S_ATTR_LIMIT = 9'h1D0;	/* VF: ATTR_LIMIT[0..15], draft, CAPS[30] */
localparam [8:0] GHCI_S_ATTR_BASE_HI = 9'h1A0;	/* VF: ATTR[0..15]_BASE bits [63:32] */
localparam [8:0] GHCI_S_VENDOR = 9'h1E0;

/* VF (0x020-0x04F). */
localparam [8:0] GHCI_S_TOPOLOGY = 9'h020;
localparam [8:0] GHCI_S_INDEX_BASE = 9'h021;
localparam [8:0] GHCI_S_INDEX_FORMAT = 9'h022;
localparam [8:0] GHCI_S_FIRST = 9'h023;
localparam [8:0] GHCI_S_COUNT = 9'h024;
localparam [8:0] GHCI_S_PRIM_RESTART = 9'h025;
localparam [8:0] GHCI_S_INSTANCE_COUNT = 9'h026;
localparam [8:0] GHCI_S_FIRST_INSTANCE = 9'h027;
localparam [8:0] GHCI_S_VERTEX_OFFSET = 9'h028;
localparam [8:0] GHCI_S_INDEX_BASE_HI = 9'h02A;
localparam [8:0] GHCI_S_ATTR = 9'h030;	/* ATTR[k]_BASE at +2k, ATTR[k]_DESC at +2k+1 */

/* RX (0x050-0x06F). */
localparam [8:0] GHCI_S_VIEWPORT = 9'h050;	/* 6 words: x/y scale, x/y offset, z scale, z offset */
localparam [8:0] GHCI_S_SCISSOR_MIN = 9'h056;
localparam [8:0] GHCI_S_SCISSOR_MAX = 9'h057;
localparam [8:0] GHCI_S_CULL = 9'h058;
localparam [8:0] GHCI_S_DEPTH_CLAMP = 9'h059;
localparam [8:0] GHCI_S_RAST_MODE = 9'h05A;
localparam [8:0] GHCI_S_VARYING_COUNT = 9'h05B;
localparam [8:0] GHCI_S_DEBUG_COLOR = 9'h05C;
localparam [8:0] GHCI_S_PROVOKING = 9'h05D;
localparam [8:0] GHCI_S_MS_CTRL = 9'h05E;	/* draft, CAPS[29] */
localparam [8:0] GHCI_S_SAMPLE_KILL = 9'h05F;	/* draft, CAPS[29] */
localparam [8:0] GHCI_S_DEPTH_BIAS_CONST = 9'h060;	/* draft, CAPS[30] */
localparam [8:0] GHCI_S_DEPTH_BIAS_SLOPE = 9'h061;	/* draft, CAPS[30] */
localparam [8:0] GHCI_S_DEPTH_BIAS_CLAMP = 9'h062;	/* draft, CAPS[30] */
localparam [8:0] GHCI_S_LINE_WIDTH = 9'h063;
localparam [8:0] GHCI_S_POINT_SIZE = 9'h064;
localparam [8:0] GHCI_S_VIEWPORT_IDX = 9'h065;
localparam [8:0] GHCI_S_DS_BASE_HI = 9'h066;
localparam [8:0] GHCI_S_RT_BASE_HI = 9'h067;
localparam [8:0] GHCI_S_RT1_BASE_HI = 9'h068;
localparam [8:0] GHCI_S_RT2_BASE_HI = 9'h069;
localparam [8:0] GHCI_S_RT3_BASE_HI = 9'h06A;
localparam [8:0] GHCI_S_RT4_BASE_HI = 9'h06B;
localparam [8:0] GHCI_S_RT5_BASE_HI = 9'h06C;
localparam [8:0] GHCI_S_RT6_BASE_HI = 9'h06D;
localparam [8:0] GHCI_S_RT7_BASE_HI = 9'h06E;

/* ROP (0x070-0x08F). */
localparam [8:0] GHCI_S_RT_BASE = 9'h070;
localparam [8:0] GHCI_S_RT_STRIDE = 9'h071;
localparam [8:0] GHCI_S_RT_FORMAT = 9'h072;
localparam [8:0] GHCI_S_RT_SIZE = 9'h073;
localparam [8:0] GHCI_S_DS_BASE = 9'h074;
localparam [8:0] GHCI_S_DS_STRIDE = 9'h075;
localparam [8:0] GHCI_S_DEPTH = 9'h076;
localparam [8:0] GHCI_S_STENCIL_FRONT = 9'h077;
localparam [8:0] GHCI_S_STENCIL_OPS = 9'h078;
localparam [8:0] GHCI_S_STENCIL_BACK = 9'h079;
localparam [8:0] GHCI_S_BLEND = 9'h07A;
localparam [8:0] GHCI_S_BLEND_CONST = 9'h07B;
localparam [8:0] GHCI_S_WRITE_MASK = 9'h07C;
localparam [8:0] GHCI_S_RT_FORMATS = 9'h07D;	/* CAPS[30]: GhciFormats of attachments 0-3 */
localparam [8:0] GHCI_S_RT1_BASE = 9'h07E;	/* RTk_BASE at 0x07E + 2(k - 1), RTk_STRIDE at + 1 */
localparam [8:0] GHCI_S_BLEND1 = 9'h084;	/* BLEND1-BLEND3 */
localparam [8:0] GHCI_S_BLEND_CONST_R = 9'h087;	/* BLEND_CONST_R, _G, _B, _A (fp32) */
localparam [8:0] GHCI_S_DEPTH_BOUNDS_MIN = 9'h08B;
localparam [8:0] GHCI_S_DEPTH_BOUNDS_MAX = 9'h08C;
localparam [8:0] GHCI_S_ROP_CTRL = 9'h08D;	/* [0] occlusion count, [1] fp32 blend constants, [2] logic_op_en, [6:3] logic_op */
localparam [8:0] GHCI_S_LOGIC_OP = 9'h08E;	/* [0] logic_op_en, [4:1] logic_op (0..15) */

/* TU (0x090-0x18F, ghci.md section 8.4): slot s's words at
 * GHCI_S_TU + 16 s + GHCI_TEX_*: the image words (BASE, SIZE, IMAGE,
 * LAYER_STRIDE), the sampler words (SAMPLER, LOD), +6 TEX_FORMAT
 * (CAPS[30], ghci.md section 8.5), +7 TEX_ROW, +8..+15 reserved. */
localparam [3:0] GHCI_TEX_BASE = 4'd0;	/* level 0 of layer 0, a multiple of 64 */
localparam [3:0] GHCI_TEX_SIZE = 4'd1;	/* [15:0] width, [31:16] height */
localparam [3:0] GHCI_TEX_IMAGE = 4'd2;
localparam [3:0] GHCI_TEX_LAYER_STRIDE = 4'd3;	/* bytes between layers, a multiple of 64 */
localparam [3:0] GHCI_TEX_SAMPLER = 4'd4;
localparam [3:0] GHCI_TEX_LOD = 4'd5;
localparam [3:0] GHCI_TEX_FORMAT = 4'd6;	/* CAPS[30]: [7:0] GhciFormat (0: TEX_IMAGE[7:4]) */
localparam [3:0] GHCI_TEX_ROW = 4'd7;	/* [1:0]: rows of w_l rounded up to 2^n texels (0: packed) */
localparam [3:0] GHCI_TEX_BASE_HI = 4'd8;	/* bits [63:32] of level 0 of layer 0 */
localparam GHCI_TROW_ALIGN = 0;	/* TEX_ROW [1:0] */
localparam GHCI_TFMT_STENCIL = 8;	/* TEX_FORMAT [8]: the stencil aspect of D24_UNORM_S8_UINT */
localparam GHCI_TFMT_SWIZZLE = 9;	/* [20:9]: Component swizzle of R, G, B, A, 3 bits each */
localparam GHCI_IMG_LEVELS = 0;	/* TEX_IMAGE [3:0]: the level count (0 reads as 1, > 13 as 13) */
localparam GHCI_IMG_FMT = 4;	/* [7:4]: 0 RGBA8, 1 BGRA8, 2 D24, 3 D32_SFLOAT */
localparam GHCI_IMG_TILED = 8;	/* 4x4 tiles (CAPS[11]) */
localparam GHCI_IMG_TYPE = 9;	/* [11:9]: 0 2D, 1 2D array, 2 3D, 3 cube */
localparam GHCI_IMG_SAMPLES = 12;	/* [15:12]: log2(samples), reserved (0) */
localparam GHCI_IMG_COUNT = 16;	/* [31:16]: depth (3D) or layer count (2D array) */
localparam GHCI_SAMP_WRAP_U = 0;	/* [1:0]: 0 repeat, 1 mirrored, 2 edge, 3 border */
localparam GHCI_SAMP_WRAP_V = 2;	/* [3:2] */
localparam GHCI_SAMP_WRAP_W = 4;	/* [5:4] */
localparam GHCI_SAMP_MAG_LINEAR = 6;
localparam GHCI_SAMP_MIN_LINEAR = 7;
localparam GHCI_SAMP_MIP_LINEAR = 8;
localparam GHCI_SAMP_COMPARE = 9;
localparam GHCI_SAMP_COMPARE_OP = 10;	/* [12:10] CompareOp */
localparam GHCI_SAMP_BORDER = 13;	/* [15:13] BorderColor */
localparam GHCI_SAMP_UNNORM = 16;	/* unnormalizedCoordinates */
localparam GHCI_SAMP_LOD_BIAS = 19;	/* [31:19] mipLodBias, signed 5.8 fixed */
localparam GHCI_TEX_MCE = 0;		/* TEX_LOD [2:0]: mirror-clamp-to-edge of U, V, W; [3] reserved */
localparam GHCI_TEX_MIN_LOD = 4;	/* TEX_LOD [11:4]: minLod, 4.4 fixed */
localparam GHCI_TEX_MAX_LOD = 12;	/* TEX_LOD [23:12]: 15.996 - maxLod, 4.8 fixed */
localparam GHCI_TEX_BORDER_IDX = 24;	/* TEX_LOD [27:24]: custom border color index */

/* The program range (0x190-0x1AF, docs/ghci.md section 8.3). */
localparam [8:0] GHCI_S_VS_BASE = 9'h190;
localparam [8:0] GHCI_S_VS_WORDS = 9'h191;
localparam [8:0] GHCI_S_FS_BASE = 9'h192;
localparam [8:0] GHCI_S_FS_WORDS = 9'h193;
localparam [8:0] GHCI_S_CS_BASE = 9'h194;
localparam [8:0] GHCI_S_CS_WORDS = 9'h195;
localparam [8:0] GHCI_S_CONST_BASE = 9'h196;
localparam [8:0] GHCI_S_CONST_WORDS = 9'h197;
localparam [8:0] GHCI_S_LDS_BYTES = 9'h198;
localparam [8:0] GHCI_S_WG_SIZE = 9'h199;
localparam [8:0] GHCI_S_VS_OUT_WORDS = 9'h19A;
localparam [8:0] GHCI_S_VS_BASE_HI = 9'h19B;
localparam [8:0] GHCI_S_FS_BASE_HI = 9'h19C;
localparam [8:0] GHCI_S_CS_BASE_HI = 9'h19D;
localparam [8:0] GHCI_S_CONST_BASE_HI = 9'h19E;

/* Lumiere's vendor words (0x1E0-0x1FF), written by the µop sequencer. */
localparam [8:0] GHCI_S_RAW = 9'h1E0;	/* DRAW_RAW's 9 words, 0x1E0-0x1E8 */
localparam [8:0] GHCI_S_GRID_X = 9'h1E9;	/* DISPATCH's grid */
localparam [8:0] GHCI_S_GRID_Y = 9'h1EA;
localparam [8:0] GHCI_S_GRID_Z = 9'h1EB;
localparam [8:0] GHCI_S_LC_REGION = 9'h1EC;	/* LOAD_CONST */
localparam [8:0] GHCI_S_LC_ADDR = 9'h1ED;
localparam [8:0] GHCI_S_LC_WORDS = 9'h1EE;
localparam [8:0] GHCI_S_LC_OFFSET = 9'h1EF;	/* CMD_LOAD_CONST (0x2D) bank word offset */
localparam [8:0] GHCI_S_LC_DATA = 9'h1F0;	/* CMD_LOAD_CONST (0x2D) inline data dword */
localparam [8:0] GHCI_S_BORDER_IDX = 9'h1F1;	/* Custom border color table dword index (0..63) */
localparam [8:0] GHCI_S_BORDER_DATA = 9'h1F2;	/* Custom border color table data dword */
localparam [8:0] GHCI_S_LC_ADDR_HI = 9'h1F3;	/* LOAD_CONST GPU address [63:32] */
localparam [8:0] GHCI_S_DBG_MARK = 9'h1FF;

/* BLT_OP[1:0] and the option bits. */
localparam GHCI_BLT_OP_BLEND = 4;
localparam GHCI_BLT_OP_BPP16 = 8;	/* [9:8] = 1 */
localparam GHCI_BLT_OP_REVERSE = 12;
localparam GHCI_BLT_OP_PS128 = 13;	/* CAPS[30]: with [9:8] = 0, 128-bit pixels */
localparam GHCI_BLT_OP_KEEP = 16;	/* CAPS[30]: [19:16] the bytes of a 32-bit pixel not written */
localparam [1:0] GHCI_BLT_FILL = 2'd0;
localparam [1:0] GHCI_BLT_COPY = 2'd1;
localparam [1:0] GHCI_BLT_TILE = 2'd2;
localparam [1:0] GHCI_BLT_UNTILE = 2'd3;
localparam [2:0] GHCI_BLT_RESOLVE = 3'd4;	/* BLT_OP[2:0], draft, CAPS[29] */
/* BLT_RESOLVE[7:4]: the average. */
localparam [3:0] GHCI_RSV_UNORM8 = 4'd0;
localparam [3:0] GHCI_RSV_UNORM565 = 4'd1;
localparam [3:0] GHCI_RSV_SAMPLE0 = 4'd2;
localparam [3:0] GHCI_RSV_SRGB8_A8 = 4'd3;
localparam [3:0] GHCI_RSV_SFLOAT16 = 4'd4;
localparam [3:0] GHCI_RSV_SFLOAT32 = 4'd5;
localparam [3:0] GHCI_RSV_UNORM2_10_10_10 = 4'd6;	/* CAPS[30] */
localparam [3:0] GHCI_RSV_UNORM1555 = 4'd7;	/* CAPS[30] */

/* verilator lint_on UNUSEDPARAM */
