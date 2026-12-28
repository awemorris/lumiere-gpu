/*
 * Amaterrace GPU — v003 / GHCI 1.1 Definitions
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#ifndef FW_GPU_V003_GHCI_V003_H
#define FW_GPU_V003_GHCI_V003_H

#include <stdint.h>
#include "ghci_cmd.h"

/* New GHCI 1.1 Structured Command Opcodes */
#define GHCI_CMD_DISPATCH_BASE                  0x2Fu
#define GHCI_CMD_BARRIER2                       0x38u

/* Capability Block Word Indices (read via HW_CAPS_IDX / HW_CAPS_DATA) */
#define GHCI_CAP_W_BLOCK_INFO                   1u
#define GHCI_CAP_W_DEVICE_CAPS                  2u
#define GHCI_CAP_W_EXT_CAP_FEATURE              3u
#define GHCI_CAP_W_EXT_CAP_FMT0                 4u
#define GHCI_CAP_W_RESIDENT_WARPS               5u
#define GHCI_CAP_W_MEM_CACHE_CFG                12u
#define GHCI_CAP_W_FMT_LIMITS                   15u
#define GHCI_CAP_W_FMT_COUNT                    17u
#define GHCI_CAP_W_EXT_CAP_FEATURE2             18u
#define GHCI_CAP_W_SHADER_STAGES                19u
#define GHCI_CAP_W_DISP_PCLK_INFO               23u
#define GHCI_CAP_W_DESC_LIMITS                  26u
#define GHCI_CAP_W_TEX_LIMITS                   27u
#define GHCI_CAP_W_TEX_LIMITS_3D                31u
#define GHCI_CAP_W_FMT_BASE                     32u

/* Word 2 (DEVICE_CAPS) bits */
#define GHCI_CAP_DEV_INDIRECT_DRAW              (1u << 3)
#define GHCI_CAP_DEV_SECONDARY_RING             (1u << 4)

/* Word 3 (EXT_CAP_FEATURE) bits */
#define GHCI_CAP_FEAT_DUAL_SOURCE               (1u << 8)
#define GHCI_CAP_FEAT_DYNAMIC_BLEND             (1u << 15)
#define GHCI_CAP_FEAT_BLT_SCALE                 (1u << 31)

/* Word 4 (EXT_CAP_FMT0) bits */
#define GHCI_CAP_FMT0_ASTC                      (1u << 8)

/* Word 18 (EXT_CAP_FEATURE2) bits */
#define GHCI_CAP2_VK13_PROFILE                  (1u << 0)
#define GHCI_CAP2_SYNC2                         (1u << 1)
#define GHCI_CAP2_DEPTH_BOUNDS                  (1u << 2)
#define GHCI_CAP2_DYNAMIC_RENDERING             (1u << 3)
#define GHCI_CAP2_BUFFER_DEVICE_ADDRESS         (1u << 4)
#define GHCI_CAP2_DRAW_INDIRECT_COUNT           (1u << 5)
#define GHCI_CAP2_MIRROR_CLAMP_TO_EDGE          (1u << 6)
#define GHCI_CAP2_SEPARATE_DS_LAYOUTS           (1u << 7)
#define GHCI_CAP2_SHADER_TERMINATE_INVOCATION   (1u << 8)
#define GHCI_CAP2_SHADER_DEMOTE_HELPER          (1u << 9)
#define GHCI_CAP2_STORAGE_16BIT                 (1u << 10)
#define GHCI_CAP2_STORAGE_8BIT                  (1u << 11)
#define GHCI_CAP2_SHADER_INT8                   (1u << 12)
#define GHCI_CAP2_SHADER_INT64_ATOMIC           (1u << 13)
#define GHCI_CAP2_SHADER_INT_DOT_PRODUCT        (1u << 14)
#define GHCI_CAP2_ASTC_HDR                      (1u << 15)
#define GHCI_CAP2_SAMPLER_MINMAX                (1u << 16)
#define GHCI_CAP2_SAMPLER_YCBCR                 (1u << 17)
#define GHCI_CAP2_INLINE_UNIFORM_BLOCK          (1u << 18)
#define GHCI_CAP2_ZERO_INIT_WG_MEM              (1u << 19)
#define GHCI_CAP2_MULTIVIEW                     (1u << 20)
#define GHCI_CAP2_PROTECTED_MEMORY              (1u << 21)
#define GHCI_CAP2_VULKAN_MEMORY_MODEL           (1u << 22)
#define GHCI_CAP2_SUBGROUP_SIZE_CONTROL         (1u << 23)
#define GHCI_CAP2_DISP_PROTECTED                (1u << 24)
#define GHCI_CAP2_FILL_MODE_NON_SOLID           (1u << 25)
#define GHCI_CAP2_LOAD_EXEC                     (1u << 26)

/* Word 19 (SHADER_STAGES) bits */
#define GHCI_CAP_STAGE_MESH                     (1u << 1)
#define GHCI_CAP_STAGE_GEOMETRY                 (1u << 2)
#define GHCI_CAP_STAGE_TESSELLATION             (1u << 3)
#define GHCI_CAP_STAGE_STREAM_OUT               (1u << 4)

/* v003 Hardware STATE Register Indices (bit-exact with rtl/gpu/atg3-ultrascale+) */
#define GHCI_S_VIEW_IDX                         0x02Bu /* [4:0] view_idx, [8] multiview_en, [20:9] fb_layers */
#define GHCI_S_EARLY_Z_CTRL                     0x02Cu /* [0] fs_force_early_tests */
#define GHCI_S_VP_SC_CNT                        0x02Du /* [4:0] active_vp_cnt, [12:8] active_sc_cnt */
#define GHCI_S_VERTEX_STRIDE_DYN                0x02Eu /* [31] en, [19:16] attr, [15:0] stride */
#define GHCI_S_BASE_GROUP_X                     0x02Fu /* [15:0] base_group_x */
#define GHCI_S_DS_LAYER_STRIDE                  0x06Fu /* [31:0] ds_layer_stride_bytes */
#define GHCI_S_RT0_LAYER_STRIDE                 0x08Fu /* [31:0] rt0 layer stride */
#define GHCI_S_RT_LAYER_STRIDE_IDX              0x1BEu /* [2:0] rt index (0..7) */
#define GHCI_S_RT_LAYER_STRIDE_DATA             0x1BFu /* [31:0] rt layer stride */
#define GHCI_S_BASE_GROUP_Y                     0x1F4u /* [15:0] base_group_y */
#define GHCI_S_BASE_GROUP_Z                     0x1F5u /* [15:0] base_group_z */
#define GHCI_S_YCBCR_TBL_LO                     0x1F6u /* [31:0] ycbcr_tbl_va[31:0] */
#define GHCI_S_YCBCR_TBL_HI                     0x1F7u /* [31:0] ycbcr_tbl_va[63:32] */
#define GHCI_S_ZERO_INIT_WG                     0x1F8u /* [0] zero_init_wg_en */
#define GHCI_S_BLT_DS_RESOLVE                   0x1F9u /* [2:0] d_mode, [6:4] s_mode, [9:8] aspect, [11:10] samp_l2, [19:12] fmt, [31] en */
#define GHCI_S_RX_VTX_EXP_FLAGS                 0x1FAu /* [0] exp_layer, [1] exp_vp_idx, [2] exp_prim_id */

/* GHCI 1.1 Dynamic State IDs (CMD_SET_DYNAMIC_STATE 0x26) */
#define GHCI_DYNAMIC_STATE_DEPTH_BOUNDS         0x05u
#define GHCI_DYNAMIC_STATE_RASTER_EXT           0x11u
#define GHCI_DYNAMIC_STATE_PRIMITIVE_EXT        0x12u
#define GHCI_DYNAMIC_STATE_DEPTH_EXT            0x13u
#define GHCI_DYNAMIC_STATE_STENCIL_EXT          0x14u
#define GHCI_DYNAMIC_STATE_VERTEX_STRIDE        0x15u
#define GHCI_DYNAMIC_STATE_VIEWPORT_SCISSOR_CNT 0x16u
#define GHCI_DYNAMIC_STATE_YCBCR_TABLE          0x17u

/* Session / VM / Barrier / LoadConst / Viewport / RenderPass GHCI 1.1 Flags */
#define GHCI_SESSION_FLAG_PROTECTED             (1u << 0)
#define GHCI_VM_FLAG_PROTECTED                  (1u << 5)

#define GHCI_BARRIER_FLAG_INVAL_L2              (1u << 7)
#define GHCI_BARRIER2_FLAG_AUTO_CACHE_OPS       (1u << 7)
#define GHCI_BARRIER2_FLAG_INVAL_L2             (1u << 8)

#define GHCI_LOAD_CONST_FLAG_INLINE_UBO         (1u << 0)
#define GHCI_VP_FLAG_SET_COUNT                  (1u << 8)

#define GHCI_RP_FLAG_HAS_EXT                    (1u << 0)
#define GHCI_RP_FLAG_DYNAMIC_RENDERING          (1u << 1)

/* Depth/Stencil Resolve Modes (GhciDepthStencilResolveDesc.resolve_modes) */
#define GHCI_DS_RESOLVE_NONE                    0u
#define GHCI_DS_RESOLVE_SAMPLE_ZERO             1u
#define GHCI_DS_RESOLVE_AVERAGE_INVALID         2u
#define GHCI_DS_RESOLVE_MIN                     3u
#define GHCI_DS_RESOLVE_MAX                     4u

/* Synchronization2 64-bit Stage Masks (CMD_BARRIER2 0x38) */
#define GHCI_STAGE2_VF                          (1ull << 0)
#define GHCI_STAGE2_VS                          (1ull << 1)
#define GHCI_STAGE2_FS                          (1ull << 2)
#define GHCI_STAGE2_CS                          (1ull << 3)
#define GHCI_STAGE2_ROP                         (1ull << 4)
#define GHCI_STAGE2_BLT                         (1ull << 5)
#define GHCI_STAGE2_TCS                         (1ull << 6)
#define GHCI_STAGE2_TES                         (1ull << 7)
#define GHCI_STAGE2_GS                          (1ull << 8)
/* bit 9 reserved */
#define GHCI_STAGE2_MS                          (1ull << 10)
#define GHCI_STAGE2_DRAW_INDIRECT               (1ull << 11)
#define GHCI_STAGE2_EARLY_Z                     (1ull << 12)
#define GHCI_STAGE2_LATE_Z                      (1ull << 13)
#define GHCI_STAGE2_COPY                        (1ull << 14)
#define GHCI_STAGE2_RESOLVE                     (1ull << 15)
#define GHCI_STAGE2_BLIT                        (1ull << 16)
#define GHCI_STAGE2_CLEAR                       (1ull << 17)
#define GHCI_STAGE2_INDEX_INPUT                 (1ull << 18)
#define GHCI_STAGE2_VERTEX_ATTR_INPUT           (1ull << 19)
#define GHCI_STAGE2_PRE_RASTER_SHADERS          (1ull << 20)
#define GHCI_STAGE2_ALL_GRAPHICS                (1ull << 21)
#define GHCI_STAGE2_ALL_COMMANDS                (1ull << 22)
#define GHCI_STAGE2_HOST                        (1ull << 23)
#define GHCI_STAGE2_VALID_MASK                  (0x00FFFDFFull)

/* Synchronization2 64-bit Access Masks (CMD_BARRIER2 0x38) */
#define GHCI_ACCESS2_INDIRECT_COMMAND_READ      (1ull << 0)
#define GHCI_ACCESS2_INDEX_READ                 (1ull << 1)
#define GHCI_ACCESS2_VERTEX_ATTRIBUTE_READ      (1ull << 2)
#define GHCI_ACCESS2_UNIFORM_READ               (1ull << 3)
#define GHCI_ACCESS2_SHADER_SAMPLED_READ        (1ull << 4)
#define GHCI_ACCESS2_SHADER_STORAGE_READ        (1ull << 5)
#define GHCI_ACCESS2_SHADER_STORAGE_WRITE       (1ull << 6)
#define GHCI_ACCESS2_COLOR_ATTACHMENT_READ      (1ull << 7)
#define GHCI_ACCESS2_COLOR_ATTACHMENT_WRITE     (1ull << 8)
#define GHCI_ACCESS2_DEPTH_STENCIL_READ         (1ull << 9)
#define GHCI_ACCESS2_DEPTH_STENCIL_WRITE        (1ull << 10)
#define GHCI_ACCESS2_TRANSFER_READ              (1ull << 11)
#define GHCI_ACCESS2_TRANSFER_WRITE             (1ull << 12)
#define GHCI_ACCESS2_HOST_READ                  (1ull << 13)
#define GHCI_ACCESS2_HOST_WRITE                 (1ull << 14)
#define GHCI_ACCESS2_MEMORY_READ                (1ull << 15)
#define GHCI_ACCESS2_MEMORY_WRITE               (1ull << 16)
#define GHCI_ACCESS2_DESCRIPTOR_READ            (1ull << 17)
#define GHCI_ACCESS2_INPUT_ATTACHMENT_READ      (1ull << 18)
#define GHCI_ACCESS2_VALID_MASK                 (0x0007FFFFull)

/* GHCI 1.1 Extended Formats */
#define GHCI_FMT_ASTC_FIRST                     0xA0u
#define GHCI_FMT_ASTC_LDR_LAST                  0xBBu
#define GHCI_FMT_ASTC_HDR_FIRST                 0xC0u
#define GHCI_FMT_ASTC_HDR_LAST                  0xCDu
#define GHCI_FMT_YCBCR_FIRST                    0xD0u
#define GHCI_FMT_YCBCR_LAST                     0xD5u

/* GHCI 1.1 Extended Render Pass Descriptor (256 bytes, 64-byte aligned) */
typedef struct GhciDepthStencilResolveDesc {
	uint64_t resolve_va;
	uint32_t row_pitch_bytes;
	uint8_t  format;
	uint8_t  resolve_modes;
	uint8_t  mip_level;
	uint8_t  base_array_layer;
} GhciDepthStencilResolveDesc;

typedef struct GhciRenderPassDescExt {
	GhciRenderPassDesc          base;                       /* 0x00..0xBF (192B) */
	GhciDepthStencilResolveDesc depth_stencil_resolve;      /* 0xC0..0xCF (16B) */
	uint32_t                    color_layer_stride_bytes[8];/* 0xD0..0xEF (32B) */
	uint32_t                    ds_layer_stride_bytes;      /* 0xF0..0xF3 (4B) */
	uint32_t                    resolve_layer_stride_bytes; /* 0xF4..0xF7 (4B) */
	uint32_t                    ds_resolve_layer_stride_bytes; /* 0xF8..0xFB (4B) */
	uint32_t                    view_mask;                  /* 0xFC..0xFF (4B) */
} GhciRenderPassDescExt;

#endif
