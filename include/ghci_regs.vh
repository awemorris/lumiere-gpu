/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * ghci_regs.vh: the GHCI 1.0 host control register offsets and fields
 * (docs/ghci.md), for the RTL.  Included inside a module body; every name
 * is a localparam.  include/ghci_regs.h holds the same values for C.
 * A module uses only some of them, so Verilator's unused-parameter
 * warning is off inside this file.
 */

/* verilator lint_off UNUSEDPARAM */

/* Identification. */
localparam [31:0] GHCI_MAGIC_VALUE = 32'h47484349;	/* "GHCI" */
localparam [15:0] GHCI_VERSION_MAJOR = 16'd1;
localparam [15:0] GHCI_VERSION_MINOR = 16'd0;

/*
 * ============================================================================
 * GHCI 1.0 Control-Path MMIO Registers (0x000 - 0x1FF; 0x200 - 0xFFF Reserved)
 * ============================================================================
 */
localparam [16:0] GHCI_REG_MAGIC              = 17'h00000;
localparam [16:0] GHCI_REG_VERSION            = 17'h00004;
localparam [16:0] GHCI_REG_BOOT_CAPS          = 17'h00008;
localparam [16:0] GHCI_REG_RESERVED_00C       = 17'h0000C;
localparam [16:0] GHCI_REG_STATUS             = 17'h00010;
localparam [16:0] GHCI_REG_CTRL               = 17'h00014;
localparam [16:0] GHCI_REG_FAULT_INFO         = 17'h00018;
localparam [16:0] GHCI_REG_FAULT_ADDR_LO      = 17'h0001C;
localparam [16:0] GHCI_REG_FAULT_ADDR_HI      = 17'h00020;
localparam [16:0] GHCI_REG_RING_BASE_LO       = 17'h00024;
localparam [16:0] GHCI_REG_RING_BASE_HI       = 17'h00028;
localparam [16:0] GHCI_REG_RING_SIZE          = 17'h0002C;
localparam [16:0] GHCI_REG_RING_WPTR          = 17'h00030;
localparam [16:0] GHCI_REG_RING_RPTR          = 17'h00034;
localparam [16:0] GHCI_REG_IRQ_STATUS         = 17'h00038;
localparam [16:0] GHCI_REG_IRQ_ENABLE         = 17'h0003C;
localparam [16:0] GHCI_REG_RESERVED_040       = 17'h00040;
localparam [16:0] GHCI_REG_RESERVED_044       = 17'h00044;
localparam [16:0] GHCI_REG_WDT_CYCLES         = 17'h00048;
localparam [16:0] GHCI_REG_RESERVED_04C       = 17'h0004C;
localparam [16:0] GHCI_REG_RESERVED_050       = 17'h00050;
localparam [16:0] GHCI_REG_RESERVED_054       = 17'h00054;
localparam [16:0] GHCI_REG_SESSION_ACTIVE     = 17'h00058;	/* RO: [15:0] open, non-faulted client session count */
localparam [16:0] GHCI_REG_FAULT_SESSION      = 17'h0005C;	/* RO: [15:0] session ID of the latched fault */
localparam [16:0] GHCI_REG_RESERVED_060       = 17'h00060;
localparam [16:0] GHCI_REG_RESERVED_064       = 17'h00064;
localparam [16:0] GHCI_REG_RESERVED_068       = 17'h00068;
localparam [16:0] GHCI_REG_RESERVED_074       = 17'h00074;
localparam [16:0] GHCI_REG_RESERVED_078       = 17'h00078;
localparam [16:0] GHCI_REG_RESERVED_080       = 17'h00080;
localparam [16:0] GHCI_REG_RESERVED_084       = 17'h00084;

/* MEM Control-Path Window (0x100 - 0x13F) */
localparam [16:0] GHCI_REG_MEM_VRAM_BASE_LO    = 17'h00100;
localparam [16:0] GHCI_REG_MEM_VRAM_BASE_HI    = 17'h00104;
localparam [16:0] GHCI_REG_MEM_VRAM_SIZE_LO    = 17'h00108;
localparam [16:0] GHCI_REG_MEM_VRAM_SIZE_HI    = 17'h0010C;
localparam [16:0] GHCI_REG_MEM_FW_VRAM_BASE_LO = 17'h00110;
localparam [16:0] GHCI_REG_MEM_FW_VRAM_BASE_HI = 17'h00114;
localparam [16:0] GHCI_REG_MEM_FW_VRAM_SIZE_LO = 17'h00118;
localparam [16:0] GHCI_REG_MEM_FW_VRAM_SIZE_HI = 17'h0011C;
localparam [16:0] GHCI_REG_MEM_HOST_LIMIT_LO   = 17'h00120;
localparam [16:0] GHCI_REG_MEM_HOST_LIMIT_HI   = 17'h00124;
localparam [16:0] GHCI_REG_MEM_WINDOW_SIZE_LO  = 17'h00128;
localparam [16:0] GHCI_REG_MEM_WINDOW_SIZE_HI  = 17'h0012C;
localparam [16:0] GHCI_REG_MEM_WINDOW_CTRL     = 17'h00130;

/* BOOT_DISP Read-Only Window (0x140 - 0x15F, PCIe binding only) */
localparam [16:0] GHCI_REG_BOOT_DISP_STATUS       = 17'h00140;
localparam [16:0] GHCI_REG_BOOT_DISP_FORMAT       = 17'h00144;
localparam [16:0] GHCI_REG_BOOT_DISP_WIDTH        = 17'h00148;
localparam [16:0] GHCI_REG_BOOT_DISP_HEIGHT       = 17'h0014C;
localparam [16:0] GHCI_REG_BOOT_DISP_STRIDE       = 17'h00150;
localparam [16:0] GHCI_REG_RESERVED_154           = 17'h00154;
localparam [16:0] GHCI_REG_BOOT_DISP_FB_OFFSET_LO = 17'h00158;
localparam [16:0] GHCI_REG_BOOT_DISP_FB_OFFSET_HI = 17'h0015C;

/* PROT Control-Path Window (0x1D0 - 0x1DF) */
localparam [16:0] GHCI_REG_PROT_CAPS          = 17'h001D0;
localparam [16:0] GHCI_REG_PROT_TABLE_BYTES   = 17'h001D4;
localparam [16:0] GHCI_REG_PROT_TABLE_LO      = 17'h001D8;
localparam [16:0] GHCI_REG_PROT_TABLE_HI      = 17'h001DC;

/*
 * ============================================================================
 * Capability Block Word Indices (accessed via CMD_QUERY_CAPS packet)
 * ============================================================================
 */
localparam [8:0] GHCI_CAP_WORD_BLOCK_ID        = 9'd0;
localparam [8:0] GHCI_CAP_WORD_BLOCK_INFO      = 9'd1;
localparam [8:0] GHCI_CAP_WORD_DEVICE_CAPS     = 9'd2;
localparam [8:0] GHCI_CAP_WORD_EXT_CAP_FEATURE = 9'd3;
localparam [8:0] GHCI_CAP_WORD_EXT_CAP_FMT0    = 9'd4;
localparam [8:0] GHCI_CAP_WORD_RESIDENT_WARPS  = 9'd5;
localparam [8:0] GHCI_CAP_WORD_NATIVE_ISA_ID   = 9'd6;
localparam [8:0] GHCI_CAP_WORD_GCLK_HZ         = 9'd7;
localparam [8:0] GHCI_CAP_WORD_VENDOR_ID       = 9'd8;
localparam [8:0] GHCI_CAP_WORD_DEVICE_ID       = 9'd9;
localparam [8:0] GHCI_CAP_WORD_SUBSYSTEM       = 9'd10;
localparam [8:0] GHCI_CAP_WORD_DEVICE_VERSION  = 9'd11;
localparam [8:0] GHCI_CAP_WORD_MEM_CACHE_CFG   = 9'd12;
localparam [8:0] GHCI_CAP_WORD_PROT_CAPS       = 9'd13;
localparam [8:0] GHCI_CAP_WORD_SESSION_LIMITS  = 9'd14;	/* [15:0] MAX_SESSIONS */
localparam [8:0] GHCI_CAP_WORD_FMT_LIMITS      = 9'd15;
localparam [8:0] GHCI_CAP_WORD_FMT_FIRST_REG   = 9'd16;
localparam [8:0] GHCI_CAP_WORD_FMT_COUNT       = 9'd17;
/* Word 18 is reserved (0) in GHCI 1.0 */
localparam [8:0] GHCI_CAP_WORD_SHADER_STAGES     = 9'd19;
localparam [8:0] GHCI_CAP_WORD_STAGE_LIMITS      = 9'd20;
localparam [8:0] GHCI_CAP_WORD_DISP_PCLK_MIN_KHZ = 9'd21;
localparam [8:0] GHCI_CAP_WORD_DISP_PCLK_MAX_KHZ = 9'd22;
localparam [8:0] GHCI_CAP_WORD_DISP_PCLK_INFO    = 9'd23;
localparam [8:0] GHCI_CAP_WORD_DISP_LIMITS_H     = 9'd24;
localparam [8:0] GHCI_CAP_WORD_DISP_LIMITS_V     = 9'd25;
localparam [8:0] GHCI_CAP_WORD_DESC_LIMITS       = 9'd26;
localparam [8:0] GHCI_CAP_WORD_TEX_LIMITS        = 9'd27;
localparam [8:0] GHCI_CAP_WORD_DISP_MIN_H_BLANK  = 9'd28;
localparam [8:0] GHCI_CAP_WORD_DISP_MIN_V_BLANK  = 9'd29;
localparam [8:0] GHCI_CAP_WORD_TIMESTAMP_HZ      = 9'd30;
localparam [8:0] GHCI_CAP_WORD_TEX_LIMITS_3D     = 9'd31;
localparam [8:0] GHCI_CAP_WORD_FMT_BASE          = 9'd32;

/* Capability word alias */
localparam [8:0] GHCI_CAP_DEVICE_CAPS          = 9'd2;

/*
 * ============================================================================
 * Canonical HCR Register Indices (Control-Path MMIO, 10-bit word offset)
 * ============================================================================
 */
localparam [9:0] HCR_IDX_MAGIC               = GHCI_REG_MAGIC[11:2];               /* 0   (0x000) */
localparam [9:0] HCR_IDX_VERSION             = GHCI_REG_VERSION[11:2];             /* 1   (0x004) */
localparam [9:0] HCR_IDX_BOOT_CAPS           = GHCI_REG_BOOT_CAPS[11:2];           /* 2   (0x008) */
localparam [9:0] HCR_IDX_STATUS              = GHCI_REG_STATUS[11:2];              /* 4   (0x010) */
localparam [9:0] HCR_IDX_CTRL                = GHCI_REG_CTRL[11:2];                /* 5   (0x014) */
localparam [9:0] HCR_IDX_FAULT_INFO          = GHCI_REG_FAULT_INFO[11:2];          /* 6   (0x018) */
localparam [9:0] HCR_IDX_FAULT_ADDR_LO       = GHCI_REG_FAULT_ADDR_LO[11:2];       /* 7   (0x01C) */
localparam [9:0] HCR_IDX_FAULT_ADDR_HI       = GHCI_REG_FAULT_ADDR_HI[11:2];       /* 8   (0x020) */
localparam [9:0] HCR_IDX_RING_BASE_LO        = GHCI_REG_RING_BASE_LO[11:2];        /* 9   (0x024) */
localparam [9:0] HCR_IDX_RING_BASE_HI        = GHCI_REG_RING_BASE_HI[11:2];        /* 10  (0x028) */
localparam [9:0] HCR_IDX_RING_SIZE           = GHCI_REG_RING_SIZE[11:2];           /* 11  (0x02C) */
localparam [9:0] HCR_IDX_RING_WPTR           = GHCI_REG_RING_WPTR[11:2];           /* 12  (0x030) */
localparam [9:0] HCR_IDX_RING_RPTR           = GHCI_REG_RING_RPTR[11:2];           /* 13  (0x034) */
localparam [9:0] HCR_IDX_IRQ_STATUS          = GHCI_REG_IRQ_STATUS[11:2];          /* 14  (0x038) */
localparam [9:0] HCR_IDX_IRQ_ENABLE          = GHCI_REG_IRQ_ENABLE[11:2];          /* 15  (0x03C) */
localparam [9:0] HCR_IDX_WDT_CYCLES          = GHCI_REG_WDT_CYCLES[11:2];          /* 18  (0x048) */
localparam [9:0] HCR_IDX_SESSION_ACTIVE      = GHCI_REG_SESSION_ACTIVE[11:2];      /* 22  (0x058) */
localparam [9:0] HCR_IDX_FAULT_SESSION       = GHCI_REG_FAULT_SESSION[11:2];       /* 23  (0x05C) */
localparam [9:0] HCR_IDX_MEM_VRAM_BASE_LO    = GHCI_REG_MEM_VRAM_BASE_LO[11:2];    /* 64  (0x100) */
localparam [9:0] HCR_IDX_MEM_VRAM_BASE_HI    = GHCI_REG_MEM_VRAM_BASE_HI[11:2];    /* 65  (0x104) */
localparam [9:0] HCR_IDX_MEM_VRAM_SIZE_LO    = GHCI_REG_MEM_VRAM_SIZE_LO[11:2];    /* 66  (0x108) */
localparam [9:0] HCR_IDX_MEM_VRAM_SIZE_HI    = GHCI_REG_MEM_VRAM_SIZE_HI[11:2];    /* 67  (0x10C) */
localparam [9:0] HCR_IDX_MEM_FW_VRAM_BASE_LO = GHCI_REG_MEM_FW_VRAM_BASE_LO[11:2]; /* 68  (0x110) */
localparam [9:0] HCR_IDX_MEM_FW_VRAM_BASE_HI = GHCI_REG_MEM_FW_VRAM_BASE_HI[11:2]; /* 69  (0x114) */
localparam [9:0] HCR_IDX_MEM_FW_VRAM_SIZE_LO = GHCI_REG_MEM_FW_VRAM_SIZE_LO[11:2]; /* 70  (0x118) */
localparam [9:0] HCR_IDX_MEM_FW_VRAM_SIZE_HI = GHCI_REG_MEM_FW_VRAM_SIZE_HI[11:2]; /* 71  (0x11C) */
localparam [9:0] HCR_IDX_MEM_HOST_LIMIT_LO   = GHCI_REG_MEM_HOST_LIMIT_LO[11:2];   /* 72  (0x120) */
localparam [9:0] HCR_IDX_MEM_HOST_LIMIT_HI   = GHCI_REG_MEM_HOST_LIMIT_HI[11:2];   /* 73  (0x124) */
localparam [9:0] HCR_IDX_MEM_WINDOW_SIZE_LO  = GHCI_REG_MEM_WINDOW_SIZE_LO[11:2];  /* 74  (0x128) */
localparam [9:0] HCR_IDX_MEM_WINDOW_SIZE_HI  = GHCI_REG_MEM_WINDOW_SIZE_HI[11:2];  /* 75  (0x12C) */
localparam [9:0] HCR_IDX_MEM_WINDOW_CTRL     = GHCI_REG_MEM_WINDOW_CTRL[11:2];     /* 76  (0x130) */
localparam [9:0] HCR_IDX_BOOT_DISP_STATUS       = GHCI_REG_BOOT_DISP_STATUS[11:2];       /* 80  (0x140) */
localparam [9:0] HCR_IDX_BOOT_DISP_FORMAT       = GHCI_REG_BOOT_DISP_FORMAT[11:2];       /* 81  (0x144) */
localparam [9:0] HCR_IDX_BOOT_DISP_WIDTH        = GHCI_REG_BOOT_DISP_WIDTH[11:2];        /* 82  (0x148) */
localparam [9:0] HCR_IDX_BOOT_DISP_HEIGHT       = GHCI_REG_BOOT_DISP_HEIGHT[11:2];       /* 83  (0x14C) */
localparam [9:0] HCR_IDX_BOOT_DISP_STRIDE       = GHCI_REG_BOOT_DISP_STRIDE[11:2];       /* 84  (0x150) */
localparam [9:0] HCR_IDX_BOOT_DISP_FB_OFFSET_LO = GHCI_REG_BOOT_DISP_FB_OFFSET_LO[11:2]; /* 86  (0x158) */
localparam [9:0] HCR_IDX_BOOT_DISP_FB_OFFSET_HI = GHCI_REG_BOOT_DISP_FB_OFFSET_HI[11:2]; /* 87  (0x15C) */
localparam [9:0] HCR_IDX_PROT_CAPS           = GHCI_REG_PROT_CAPS[11:2];           /* 116 (0x1D0) */
localparam [9:0] HCR_IDX_PROT_TABLE_BYTES    = GHCI_REG_PROT_TABLE_BYTES[11:2];    /* 117 (0x1D4) */
localparam [9:0] HCR_IDX_PROT_TABLE_LO       = GHCI_REG_PROT_TABLE_LO[11:2];       /* 118 (0x1D8) */
localparam [9:0] HCR_IDX_PROT_TABLE_HI       = GHCI_REG_PROT_TABLE_HI[11:2];       /* 119 (0x1DC) */
localparam [9:0] HCR_IDX_INVALID             = 10'h3FF;

/* Short register aliases mapped to GHCI 1.0 canonical registers */
localparam [16:0] GHCI_MAGIC          = GHCI_REG_MAGIC;
localparam [16:0] GHCI_VERSION        = GHCI_REG_VERSION;
localparam [16:0] GHCI_BOOT_CAPS      = GHCI_REG_BOOT_CAPS;
localparam [16:0] GHCI_STATUS         = GHCI_REG_STATUS;
localparam [16:0] GHCI_CTRL           = GHCI_REG_CTRL;
localparam [16:0] GHCI_FAULT_INFO     = GHCI_REG_FAULT_INFO;
localparam [16:0] GHCI_FAULT_ADDR     = GHCI_REG_FAULT_ADDR_LO;
localparam [16:0] GHCI_FAULT_ADDR_LO  = GHCI_REG_FAULT_ADDR_LO;
localparam [16:0] GHCI_FAULT_ADDR_HI  = GHCI_REG_FAULT_ADDR_HI;
localparam [16:0] GHCI_RING_BASE      = GHCI_REG_RING_BASE_LO;
localparam [16:0] GHCI_RING_BASE_LO   = GHCI_REG_RING_BASE_LO;
localparam [16:0] GHCI_RING_BASE_HI   = GHCI_REG_RING_BASE_HI;
localparam [16:0] GHCI_RING_SIZE      = GHCI_REG_RING_SIZE;
localparam [16:0] GHCI_RING_WPTR      = GHCI_REG_RING_WPTR;
localparam [16:0] GHCI_RING_RPTR      = GHCI_REG_RING_RPTR;
localparam [16:0] GHCI_IRQ_STATUS     = GHCI_REG_IRQ_STATUS;
localparam [16:0] GHCI_IRQ_ENABLE     = GHCI_REG_IRQ_ENABLE;
localparam [16:0] GHCI_WDT_CYCLES     = GHCI_REG_WDT_CYCLES;
localparam [16:0] GHCI_SESSION_ACTIVE = GHCI_REG_SESSION_ACTIVE;
localparam [16:0] GHCI_FAULT_SESSION  = GHCI_REG_FAULT_SESSION;

/* DEVICE_CAPS bits (CMD_QUERY_CAPS Word 2) */
localparam GHCI_DEV_CAP_UMA            = 0;
localparam GHCI_DEV_CAP_IOMMU          = 1;
localparam GHCI_DEV_CAP_MMU            = 2;	/* CAP_MMU, mirrors BOOT_CAPS[1] */
localparam GHCI_DEV_CAP_INDIRECT_DRAW  = 3;
localparam GHCI_DEV_CAP_SECONDARY_RING = 4;
localparam GHCI_DEV_CAP_DUAL_SOURCE    = 5;
localparam GHCI_DEV_CAP_FP16           = 6;
localparam GHCI_DEV_CAP_GSI1           = 7;
localparam GHCI_DEV_CAP_PROT           = 24;	/* CAP_PROT (only when CAP_MMU == 0) */
localparam GHCI_DEV_CAP_TEX_FFILT      = 25;
localparam GHCI_DEV_CAP_ROP_PACK       = 26;
localparam GHCI_DEV_CAP_TASK_SHADER    = 27; /* Reserved (0 in GHCI 1.0) */
localparam GHCI_DEV_CAP_MESH_SHADER    = 28;
localparam GHCI_DEV_CAP_BLT            = 29;
localparam GHCI_DEV_CAP_DISP           = 30;
localparam GHCI_DEV_CAP_MSAA           = 31;

/* EXT_CAP_FMT0 bits (CMD_QUERY_CAPS Word 4) */
localparam GHCI_EXT_FMT_BC1            = 0;
localparam GHCI_EXT_FMT_BC2            = 1;
localparam GHCI_EXT_FMT_BC3            = 2;
localparam GHCI_EXT_FMT_BC4            = 3;
localparam GHCI_EXT_FMT_BC5            = 4;
localparam GHCI_EXT_FMT_BC6H           = 5;
localparam GHCI_EXT_FMT_BC7            = 6;
localparam GHCI_EXT_FMT_ETC2           = 7;
localparam GHCI_EXT_FMT_ASTC           = 8;
localparam GHCI_EXT_FMT_SRGB           = 9;
localparam GHCI_EXT_FMT_FFILT_FP16     = 10;
localparam GHCI_EXT_FMT_FFILT_FP32     = 11;
localparam GHCI_EXT_FMT_MAX_COLOR_ATTACHMENTS_SHIFT = 12;
localparam GHCI_EXT_FMT_TU_BILINEAR     = 16;
localparam GHCI_EXT_FMT_BLT_BLEND       = 17;
localparam GHCI_EXT_FMT_BLT_TILE        = 18;
localparam GHCI_EXT_FMT_TEX_ARRAY       = 19;
localparam GHCI_EXT_FMT_TEX_3D          = 20;
localparam GHCI_EXT_FMT_TEX_CUBE        = 21;
localparam GHCI_EXT_FMT_TEX_TRILINEAR   = 22;

/* BOOT_CAPS bits (0x008, RO) */
localparam GHCI_BOOT_CAP_CP             = 0;
localparam GHCI_BOOT_CAP_MMU            = 1;	/* CAP_MMU (formerly CAP_BOOT_HW_WALKER) */
localparam GHCI_BOOT_CAP_PROT           = 2;
localparam GHCI_BOOT_CAP_MEM            = 3;
localparam GHCI_BOOT_CAP_CPFW           = 4;
localparam GHCI_BOOT_CAP_BOOT_DISP      = 5;
localparam GHCI_BOOT_CAP_VA_BITS_SHIFT  = 8;
localparam GHCI_BOOT_CAP_PA_BITS_SHIFT  = 12;

/* EXT_CAP_FEATURE bits (CMD_QUERY_CAPS Word 3) */
localparam GHCI_EXT_FEAT_VA_BITS_SHIFT  = 0;
localparam GHCI_EXT_FEAT_PA_BITS_SHIFT  = 4;
localparam GHCI_EXT_FEAT_DUAL_SOURCE    = 8;
localparam GHCI_EXT_FEAT_COARSE_SCAN    = 9;
localparam GHCI_EXT_FEAT_FAST_CLEAR     = 10;
localparam GHCI_EXT_FEAT_LOGIC_OP       = 11;
localparam GHCI_EXT_FEAT_EARLY_Z        = 12;
/* [13] Reserved (hardware cursor reported in Word 23[18] HAS_CURSOR) */
/* [14] Reserved in GHCI 1.0 */
localparam GHCI_EXT_FEAT_MRT_BLEND      = 15;
localparam GHCI_EXT_FEAT_MAX_MRT_SHIFT  = 16;
localparam GHCI_EXT_FEAT_LDS_KB_SHIFT   = 20;
localparam GHCI_EXT_FEAT_FP16           = 28;
localparam GHCI_EXT_FEAT_SUBGROUP       = 29;
localparam GHCI_EXT_FEAT_CLIP_POLY      = 30;
localparam GHCI_EXT_FEAT_BLT_SCALE      = 31;

/* CPFW Control-Path Window Ranges (vendor-defined; registers in atg1_regs.vh) */
localparam [16:0] GHCI_CPFW_LO_BASE = 17'h00170;	/* 0x170..0x17F */
localparam [16:0] GHCI_CPFW_LO_SIZE = 17'h00010;
localparam [16:0] GHCI_CPFW_HI_BASE = 17'h001A0;	/* 0x1A0..0x1BF */
localparam [16:0] GHCI_CPFW_HI_SIZE = 17'h00020;

/* CTRL bits (0x014). */
localparam GHCI_CTRL_RESET      = 0;
localparam GHCI_CTRL_RUN        = 1;
localparam GHCI_CTRL_HALT       = 2;
localparam GHCI_CTRL_WDT_EN     = 5;
localparam GHCI_CTRL_IRQ_GLOBAL = 6;

/* STATUS bits (0x010). */
localparam GHCI_STATUS_RUNNING    = 0;
localparam GHCI_STATUS_HALTED     = 1;
localparam GHCI_STATUS_FAULTED    = 2;
localparam GHCI_STATUS_MC_IDLE    = 8;
localparam GHCI_STATUS_RING_EMPTY = 11;
localparam GHCI_STATUS_MEM_READY  = 12;
localparam GHCI_STATUS_AXI_STUCK  = 13;
localparam GHCI_STATUS_QUIESCE    = 14;

/* Driver-Visible Lifecycle States (§5). */
localparam [2:0] GHCI_LC_IDLE       = 3'd0;
localparam [2:0] GHCI_LC_RUNNING    = 3'd1;
localparam [2:0] GHCI_LC_HALTING    = 3'd2;
localparam [2:0] GHCI_LC_HALTED     = 3'd3;
localparam [2:0] GHCI_LC_FAULTED    = 3'd4;
localparam [2:0] GHCI_LC_RESETTING  = 3'd5;

/* IRQ_STATUS / IRQ_ENABLE bits (0x038, 0x03C). */
localparam GHCI_IRQ_FENCE      = 0;
localparam GHCI_IRQ_FAULT      = 1;
localparam GHCI_IRQ_WATCHDOG   = 2;
localparam GHCI_IRQ_DISPLAY    = 3;
localparam GHCI_IRQ_HALTED     = 6;

/* Session IDs (16-bit; ghci.md 1.3, 11.6). */
localparam [15:0] GHCI_SESSION_KERNEL     = 16'h0000;	/* Session 0 (firmware and kernel) */
localparam [15:0] GHCI_SESSION_ALL        = 16'hFFFF;	/* all sessions (CMD_VM_MAP / CMD_VM_UNMAP only) */

/* FAULT_INFO fields (0x018); [15:8] reserved (0), the session ID is in FAULT_SESSION (0x05C). */
localparam [3:0] GHCI_FAULT_KIND_NONE          = 4'd0;
localparam [3:0] GHCI_FAULT_KIND_INVALID_OP    = 4'd1;
localparam [3:0] GHCI_FAULT_KIND_KICK_ABSENT   = 4'd2;
localparam [3:0] GHCI_FAULT_KIND_BAD_REG       = 4'd3;
localparam [3:0] GHCI_FAULT_KIND_WATCHDOG      = 4'd4;
localparam [3:0] GHCI_FAULT_KIND_AXI_ERROR     = 4'd5;
localparam [3:0] GHCI_FAULT_KIND_PROT_FAULT    = 4'd6;
localparam [3:0] GHCI_FAULT_KIND_LOCKED_REG    = 4'd7;
/* Kind 8 is reserved in GHCI 1.0 */
localparam [3:0] GHCI_FAULT_KIND_PAGE_FAULT    = 4'd9;
localparam [3:0] GHCI_FAULT_KIND_PERM_FAULT    = 4'd10;

localparam [3:0] GHCI_FAULT_UNIT_CP  = 4'd0;
localparam [3:0] GHCI_FAULT_UNIT_VF  = 4'd1;
localparam [3:0] GHCI_FAULT_UNIT_SU  = 4'd2;
localparam [3:0] GHCI_FAULT_UNIT_RX  = 4'd3;
localparam [3:0] GHCI_FAULT_UNIT_TU  = 4'd4;
localparam [3:0] GHCI_FAULT_UNIT_ROP = 4'd5;
localparam [3:0] GHCI_FAULT_UNIT_BLT = 4'd6;

/* Shader Stages for FAULT_INFO[19:16] */
localparam [3:0] GHCI_FAULT_STAGE_VS  = 4'd0;
localparam [3:0] GHCI_FAULT_STAGE_FS  = 4'd1;
localparam [3:0] GHCI_FAULT_STAGE_CS  = 4'd2;
localparam [3:0] GHCI_FAULT_STAGE_MS  = 4'd3;
localparam [3:0] GHCI_FAULT_STAGE_TS  = 4'd4; /* Reserved in GHCI 1.0 */
localparam [3:0] GHCI_FAULT_STAGE_TCS = 4'd5;
localparam [3:0] GHCI_FAULT_STAGE_TES = 4'd6;
localparam [3:0] GHCI_FAULT_STAGE_GS  = 4'd7;

/* MEM, BOOT_DISP, and PROT bit positions */
localparam GHCI_MEM_WINDOW_ENABLE      = 0;
localparam GHCI_BOOT_DISP_STATUS_ACTIVE = 0;
localparam GHCI_BOOT_DISP_STATUS_DONE   = 1;
localparam GHCI_PROT_TABLE_ENABLE      = 0;

/* Display Capability Block Word 23 bit indices */
localparam GHCI_DISP_INFO_ARBITRARY_PCLK_BIT  = 16;
localparam GHCI_DISP_INFO_TMDS_SCRAMBLE_BIT   = 17;
localparam GHCI_DISP_INFO_HAS_CURSOR_BIT      = 18;
localparam GHCI_DISP_INFO_HAS_SENSE_BIT       = 19;
localparam GHCI_DISP_INFO_HAS_I2C_BIT         = 20;
localparam GHCI_DISP_INFO_DISPLAY_COUNT_SHIFT = 21;
localparam GHCI_DISP_INFO_FIXED_MODE_SHIFT    = 24;

/* Descriptor & Texture Capability Block Words 26, 27, 31 shifts/masks */
localparam [7:0] GHCI_DESC_MAX_SETS_DEFAULT      = 8'd8;
localparam GHCI_DESC_LIMIT_CACHE_ENTRIES_SHIFT   = 8;
localparam GHCI_DESC_LIMIT_INDEX_BITS_SHIFT      = 16;
localparam GHCI_DESC_LIMIT_NON_UNIFORM_TEX_BIT   = 20;
localparam GHCI_TEX_LIMIT_MAX_MIP_LEVELS_SHIFT   = 0;
localparam GHCI_TEX_LIMIT_MAX_ARRAY_M1_SHIFT     = 4;
localparam GHCI_TEX_LIMIT_MAX_EXTENT_SHIFT       = 16;
localparam GHCI_TEX_LIMIT_MAX_DEPTH_3D_SHIFT     = 0;

/* Per-Format Capability Word Bit Positions (Words 32 + id) */
localparam GHCI_FMT_FEAT_OPTIMAL_SAMPLED_BIT      = 0;
localparam GHCI_FMT_FEAT_OPTIMAL_FILTER_BIT       = 1;
localparam GHCI_FMT_FEAT_OPTIMAL_COLOR_ATT_BIT    = 2;
localparam GHCI_FMT_FEAT_OPTIMAL_BLEND_BIT        = 3;
localparam GHCI_FMT_FEAT_OPTIMAL_DS_BIT           = 4;
localparam GHCI_FMT_FEAT_OPTIMAL_STOR_ATOMIC_BIT  = 5;
localparam GHCI_FMT_FEAT_OPTIMAL_BLIT_SRC_BIT     = 6;
localparam GHCI_FMT_FEAT_OPTIMAL_BLIT_DST_BIT     = 7;
localparam GHCI_FMT_FEAT_OPTIMAL_STORAGE_BIT      = 8;
localparam GHCI_FMT_FEAT_LINEAR_SHIFT             = 9;
localparam GHCI_FMT_FEAT_BUFFER_UNIFORM_TEXEL_BIT = 18;
localparam GHCI_FMT_FEAT_BUFFER_STORAGE_TEXEL_BIT = 19;
localparam GHCI_FMT_FEAT_BUFFER_STORAGE_ATOMIC_BIT= 20;
localparam GHCI_FMT_FEAT_BUFFER_VERTEX_BIT        = 21;
localparam GHCI_FMT_FEAT_SCANOUT_BIT              = 22;

/* verilator lint_on UNUSEDPARAM */
