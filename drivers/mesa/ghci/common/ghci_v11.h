/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * ghci_v11.h: GHCI 1.1 (spec/ghci-v003.md) userspace/Mesa definitions guarded
 * with #ifndef so the driver compiles cleanly against GHCI 1.0 headers in
 * include/ghci/ and stays forward-compatible when those headers reach 1.1.
 */

#ifndef GHCI_V11_H
#define GHCI_V11_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ghci/ghci_cmd.h"
#include "ghci/ghci_regs.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef GHCI_VERSION_MINOR_1_1
#define GHCI_VERSION_MINOR_1_1			1u
#endif

/* GHCI 1.1 capability block sizing (up to 798 dwords -> 3200 bytes). */
#ifndef GHCI_CAPS_V11_MAX_DWORDS
#define GHCI_CAPS_V11_MAX_DWORDS		800u
#endif
#ifndef GHCI_CAPS_V11_MAX_BUF_BYTES
#define GHCI_CAPS_V11_MAX_BUF_BYTES		3200u
#endif

#ifndef GHCI_CAPS_WORD_EXT_CAP_FEATURE2
#define GHCI_CAPS_WORD_EXT_CAP_FEATURE2		18u
#endif

/* Word 18: EXT_CAP_FEATURE2 bits (ghci-v003.md §3.2.2). */
#ifndef GHCI_CAP2_VK13_PROFILE
#define GHCI_CAP2_VK13_PROFILE			(1u << 0)
#define GHCI_CAP2_SYNC2				(1u << 1)
#define GHCI_CAP2_DEPTH_BOUNDS			(1u << 2)
#define GHCI_CAP2_DYNAMIC_RENDERING		(1u << 3)
#define GHCI_CAP2_BUFFER_DEVICE_ADDRESS		(1u << 4)
#define GHCI_CAP2_DRAW_INDIRECT_COUNT		(1u << 5)
#define GHCI_CAP2_MIRROR_CLAMP_TO_EDGE		(1u << 6)
#define GHCI_CAP2_SEPARATE_DS_LAYOUTS		(1u << 7)
#define GHCI_CAP2_SHADER_TERMINATE_INVOCATION	(1u << 8)
#define GHCI_CAP2_SHADER_DEMOTE_HELPER		(1u << 9)
#define GHCI_CAP2_STORAGE_16BIT			(1u << 10)
#define GHCI_CAP2_STORAGE_8BIT			(1u << 11)
#define GHCI_CAP2_SHADER_INT8			(1u << 12)
#define GHCI_CAP2_SHADER_INT64_ATOMIC		(1u << 13)
#define GHCI_CAP2_SHADER_INT_DOT_PRODUCT	(1u << 14)
#define GHCI_CAP2_ASTC_HDR			(1u << 15)
#define GHCI_CAP2_SAMPLER_MINMAX		(1u << 16)
#define GHCI_CAP2_SAMPLER_YCBCR			(1u << 17)
#define GHCI_CAP2_INLINE_UNIFORM_BLOCK		(1u << 18)
#define GHCI_CAP2_ZERO_INIT_WORKGROUP_MEM	(1u << 19)
#define GHCI_CAP2_MULTIVIEW			(1u << 20)
#define GHCI_CAP2_PROTECTED_MEMORY		(1u << 21)
#define GHCI_CAP2_VULKAN_MEMORY_MODEL		(1u << 22)
#define GHCI_CAP2_SUBGROUP_SIZE_CONTROL		(1u << 23)
#define GHCI_CAP2_DISP_PROTECTED		(1u << 24)
#endif

/* Word 4 EXT_CAP_FMT0 bit 8: CAP_ASTC. */
#ifndef GHCI_EXT_FMT_ASTC
#define GHCI_EXT_FMT_ASTC			(1u << 8)
#endif

/* Word 15: FMT_LIMITS field decoders. */
#ifndef GHCI_FMT_LIMITS_MAX_VIEWPORTS
#define GHCI_FMT_LIMITS_MAX_COLOR(w)		((w) & 0xFu)
#define GHCI_FMT_LIMITS_MAX_VIEWPORTS(w)	((((w) >> 4) & 0xFu) + 1u)
#define GHCI_FMT_LIMITS_FMT2_FIRST_REG(w)	(((w) >> 16) & 0xFFFFu)
#endif

/* Word 26: DESC_LIMITS bit 20. */
#ifndef GHCI_DESC_LIMIT_NON_UNIFORM_TEX_IDX
#define GHCI_DESC_LIMIT_NON_UNIFORM_TEX_IDX	(1u << 20)
#endif

/* Word 31: TEX_LIMITS_3D field decoders. */
#ifndef GHCI_TEX_LIMITS_3D_MAX_FB_LAYERS
#define GHCI_TEX_LIMITS_3D_MAX_DEPTH(w)		((w) & 0xFFFFu)
#define GHCI_TEX_LIMITS_3D_MAX_FB_LAYERS(w)	((((w) >> 16) & 0xFFFu) + 1u)
#endif

/* 64-bit FMT2[id] extended feature bits (§3.2.5). */
#ifndef GHCI_FMT2_OPT_TRANSFER_SRC
#define GHCI_FMT2_OPT_TRANSFER_SRC		(1ULL << 32)
#define GHCI_FMT2_OPT_TRANSFER_DST		(1ULL << 33)
#define GHCI_FMT2_OPT_SAMPLED_FILTER_MINMAX	(1ULL << 34)
#define GHCI_FMT2_OPT_SAMPLED_DEPTH_COMPARE	(1ULL << 35)
#define GHCI_FMT2_OPT_STORAGE_READ_NO_FMT	(1ULL << 36)
#define GHCI_FMT2_OPT_STORAGE_WRITE_NO_FMT	(1ULL << 37)
#define GHCI_FMT2_OPT_MIDPOINT_CHROMA		(1ULL << 38)
#define GHCI_FMT2_OPT_COSITED_CHROMA		(1ULL << 39)
#define GHCI_FMT2_OPT_SAMPLED_YCBCR_LINEAR	(1ULL << 40)
#define GHCI_FMT2_OPT_DISJOINT			(1ULL << 41)

#define GHCI_FMT2_LIN_SHIFT			12u
#define GHCI_FMT2_BUF_STORAGE_READ_NO_FMT	(1ULL << 56)
#define GHCI_FMT2_BUF_STORAGE_WRITE_NO_FMT	(1ULL << 57)
#endif

/* GHCI 1.1 Format IDs: ASTC LDR (0xA0..0xBB), HDR (0xC0..0xCD), YCbCr (0xD0..0xD5). */
#ifndef GHCI_FMT_ASTC_4x4_UNORM_BLK
#define GHCI_FMT_ASTC_4x4_UNORM_BLK		0xA0u
#define GHCI_FMT_ASTC_4x4_SRGB_BLK		0xA1u
#define GHCI_FMT_ASTC_5x4_UNORM_BLK		0xA2u
#define GHCI_FMT_ASTC_5x4_SRGB_BLK		0xA3u
#define GHCI_FMT_ASTC_5x5_UNORM_BLK		0xA4u
#define GHCI_FMT_ASTC_5x5_SRGB_BLK		0xA5u
#define GHCI_FMT_ASTC_6x5_UNORM_BLK		0xA6u
#define GHCI_FMT_ASTC_6x5_SRGB_BLK		0xA7u
#define GHCI_FMT_ASTC_6x6_UNORM_BLK		0xA8u
#define GHCI_FMT_ASTC_6x6_SRGB_BLK		0xA9u
#define GHCI_FMT_ASTC_8x5_UNORM_BLK		0xAAu
#define GHCI_FMT_ASTC_8x5_SRGB_BLK		0xABu
#define GHCI_FMT_ASTC_8x6_UNORM_BLK		0xACu
#define GHCI_FMT_ASTC_8x6_SRGB_BLK		0xADu
#define GHCI_FMT_ASTC_8x8_UNORM_BLK		0xAEu
#define GHCI_FMT_ASTC_8x8_SRGB_BLK		0xAFu
#define GHCI_FMT_ASTC_10x5_UNORM_BLK		0xB0u
#define GHCI_FMT_ASTC_10x5_SRGB_BLK		0xB1u
#define GHCI_FMT_ASTC_10x6_UNORM_BLK		0xB2u
#define GHCI_FMT_ASTC_10x6_SRGB_BLK		0xB3u
#define GHCI_FMT_ASTC_10x8_UNORM_BLK		0xB4u
#define GHCI_FMT_ASTC_10x8_SRGB_BLK		0xB5u
#define GHCI_FMT_ASTC_10x10_UNORM_BLK		0xB6u
#define GHCI_FMT_ASTC_10x10_SRGB_BLK		0xB7u
#define GHCI_FMT_ASTC_12x10_UNORM_BLK		0xB8u
#define GHCI_FMT_ASTC_12x10_SRGB_BLK		0xB9u
#define GHCI_FMT_ASTC_12x12_UNORM_BLK		0xBAu
#define GHCI_FMT_ASTC_12x12_SRGB_BLK		0xBBu

#define GHCI_FMT_ASTC_4x4_SFLOAT_BLK		0xC0u
#define GHCI_FMT_ASTC_5x4_SFLOAT_BLK		0xC1u
#define GHCI_FMT_ASTC_5x5_SFLOAT_BLK		0xC2u
#define GHCI_FMT_ASTC_6x5_SFLOAT_BLK		0xC3u
#define GHCI_FMT_ASTC_6x6_SFLOAT_BLK		0xC4u
#define GHCI_FMT_ASTC_8x5_SFLOAT_BLK		0xC5u
#define GHCI_FMT_ASTC_8x6_SFLOAT_BLK		0xC6u
#define GHCI_FMT_ASTC_8x8_SFLOAT_BLK		0xC7u
#define GHCI_FMT_ASTC_10x5_SFLOAT_BLK		0xC8u
#define GHCI_FMT_ASTC_10x6_SFLOAT_BLK		0xC9u
#define GHCI_FMT_ASTC_10x8_SFLOAT_BLK		0xCAu
#define GHCI_FMT_ASTC_10x10_SFLOAT_BLK		0xCBu
#define GHCI_FMT_ASTC_12x10_SFLOAT_BLK		0xCCu
#define GHCI_FMT_ASTC_12x12_SFLOAT_BLK		0xCDu

#define GHCI_FMT_G8B8G8R8_422_UNORM		0xD0u
#define GHCI_FMT_B8G8R8G8_422_UNORM		0xD1u
#define GHCI_FMT_G8_B8_R8_3PLANE_420_UNORM	0xD2u
#define GHCI_FMT_G8_B8R8_2PLANE_420_UNORM	0xD3u
#define GHCI_FMT_G8_B8_R8_3PLANE_422_UNORM	0xD4u
#define GHCI_FMT_G8_B8R8_2PLANE_422_UNORM	0xD5u
#endif

/* GHCI 1.1 opcodes & flags. */
#ifndef GHCI_CMD_DISPATCH_BASE
#define GHCI_CMD_DISPATCH_BASE			0x2Fu
#endif
#ifndef GHCI_CMD_BARRIER2
#define GHCI_CMD_BARRIER2			0x38u
#endif
#ifndef GHCI_BARRIER_FLAG_INVAL_L2
#define GHCI_BARRIER_FLAG_INVAL_L2		(1u << 7)
#endif
#ifndef GHCI_BARRIER2_FLAG_AUTO_CACHE_OPS
#define GHCI_BARRIER2_FLAG_AUTO_CACHE_OPS	(1u << 7)
#define GHCI_BARRIER2_FLAG_INVAL_L2		(1u << 8)
#endif
#ifndef GHCI_LOAD_CONST_FLAG_INLINE_UBO
#define GHCI_LOAD_CONST_FLAG_INLINE_UBO		(1u << 0)
#endif
#ifndef GHCI_TOPOLOGY_TRIANGLE_FAN
#define GHCI_TOPOLOGY_TRIANGLE_FAN		5u
#endif

/* CMD_SET_VIEWPORT / CMD_SET_SCISSOR GHCI 1.1 header.flags. */
#ifndef GHCI_VP_HDR_FLAGS
#define GHCI_VP_HDR_FLAGS(first, count, set_cnt) \
   (((uint16_t)(first) & 0xFu) |                 \
    ((((uint16_t)((count) - 1u)) & 0xFu) << 4) | \
    ((set_cnt) ? (1u << 8) : 0u))
#endif

/* GHCI 1.1 dynamic state IDs. */
#ifndef GHCI_DYNAMIC_STATE_DEPTH_BOUNDS
#define GHCI_DYNAMIC_STATE_DEPTH_BOUNDS		0x05u
#define GHCI_DYNAMIC_STATE_RASTER_EXT		0x11u
#define GHCI_DYNAMIC_STATE_PRIMITIVE_EXT	0x12u
#define GHCI_DYNAMIC_STATE_DEPTH_EXT		0x13u
#define GHCI_DYNAMIC_STATE_STENCIL_EXT		0x14u
#define GHCI_DYNAMIC_STATE_VERTEX_STRIDE	0x15u
#define GHCI_DYNAMIC_STATE_VIEWPORT_SCISSOR_CNT	0x16u
#define GHCI_DYNAMIC_STATE_YCBCR_TABLE		0x17u
#endif

/* PSO dw15 GHCI 1.1 fragment flags. */
#ifndef GHCI_PSO_FLAG_FS_SIDE_EFFECTS
#define GHCI_PSO_FLAG_FS_SIDE_EFFECTS		(1u << 19)
#define GHCI_PSO_FLAG_FS_FORCE_EARLY_TESTS	(1u << 20)
#endif

/* Texture / Sampler / Buffer descriptor GHCI 1.1 flags. */
#ifndef GHCI_TEX_FLAG_TEXEL_BUFFER
#define GHCI_TEX_FLAG_TEXEL_BUFFER		(1u << 6)
#define GHCI_TEX_FLAG_ROW_ALIGN_64B		(1u << 7)
#endif
#ifndef GHCI_SAMP_REDUCTION_SHIFT
#define GHCI_SAMP_FLAG_UNNORM			(1u << 0)
#define GHCI_SAMP_REDUCTION_SHIFT		1u
#define GHCI_SAMP_REDUCTION_AVG			0u
#define GHCI_SAMP_REDUCTION_MIN			1u
#define GHCI_SAMP_REDUCTION_MAX			2u
#define GHCI_SAMP_FLAG_YCBCR_ENABLE		(1u << 3)
#define GHCI_SAMP_YCBCR_IDX_SHIFT		4u
#endif
#ifndef GHCI_BUF_FLAG_INLINE_CONST
#define GHCI_BUF_FLAG_INLINE_CONST		(1u << 2)
#endif

/* Render Pass GHCI 1.1 flags & D/S resolve modes. */
#ifndef GHCI_RP_FLAG_HAS_EXT
#define GHCI_RP_FLAG_HAS_EXT			(1u << 0)
#define GHCI_RP_FLAG_DYNAMIC_RENDERING		(1u << 1)
#define GHCI_STORE_OP_NONE			2u
#define GHCI_DS_RESOLVE_NONE			0u
#define GHCI_DS_RESOLVE_SAMPLE_ZERO		1u
#define GHCI_DS_RESOLVE_MIN			3u
#define GHCI_DS_RESOLVE_MAX			4u
#endif

/* 64-bit CMD_BARRIER2 stage masks (§7.3). */
#ifndef GHCI_STAGE2_VF
#define GHCI_STAGE2_VF				(1ULL << 0)
#define GHCI_STAGE2_VS				(1ULL << 1)
#define GHCI_STAGE2_FS				(1ULL << 2)
#define GHCI_STAGE2_CS				(1ULL << 3)
#define GHCI_STAGE2_ROP				(1ULL << 4)
#define GHCI_STAGE2_BLT				(1ULL << 5)
#define GHCI_STAGE2_TCS				(1ULL << 6)
#define GHCI_STAGE2_TES				(1ULL << 7)
#define GHCI_STAGE2_GS				(1ULL << 8)
#define GHCI_STAGE2_MS				(1ULL << 10)
#define GHCI_STAGE2_DRAW_INDIRECT		(1ULL << 11)
#define GHCI_STAGE2_EARLY_Z			(1ULL << 12)
#define GHCI_STAGE2_LATE_Z			(1ULL << 13)
#define GHCI_STAGE2_COPY			(1ULL << 14)
#define GHCI_STAGE2_RESOLVE			(1ULL << 15)
#define GHCI_STAGE2_BLIT			(1ULL << 16)
#define GHCI_STAGE2_CLEAR			(1ULL << 17)
#define GHCI_STAGE2_INDEX_INPUT			(1ULL << 18)
#define GHCI_STAGE2_VERTEX_ATTR_INPUT		(1ULL << 19)
#define GHCI_STAGE2_PRE_RASTER_SHADERS		(1ULL << 20)
#define GHCI_STAGE2_ALL_GRAPHICS		(1ULL << 21)
#define GHCI_STAGE2_ALL_COMMANDS		(1ULL << 22)
#define GHCI_STAGE2_HOST			(1ULL << 23)
#endif

/* 64-bit CMD_BARRIER2 access masks (§7.3). */
#ifndef GHCI_ACCESS2_INDIRECT_COMMAND_READ
#define GHCI_ACCESS2_INDIRECT_COMMAND_READ	(1ULL << 0)
#define GHCI_ACCESS2_INDEX_READ			(1ULL << 1)
#define GHCI_ACCESS2_VERTEX_ATTRIBUTE_READ	(1ULL << 2)
#define GHCI_ACCESS2_UNIFORM_READ		(1ULL << 3)
#define GHCI_ACCESS2_SHADER_SAMPLED_READ	(1ULL << 4)
#define GHCI_ACCESS2_SHADER_STORAGE_READ	(1ULL << 5)
#define GHCI_ACCESS2_SHADER_STORAGE_WRITE	(1ULL << 6)
#define GHCI_ACCESS2_COLOR_ATTACHMENT_READ	(1ULL << 7)
#define GHCI_ACCESS2_COLOR_ATTACHMENT_WRITE	(1ULL << 8)
#define GHCI_ACCESS2_DEPTH_STENCIL_READ		(1ULL << 9)
#define GHCI_ACCESS2_DEPTH_STENCIL_WRITE	(1ULL << 10)
#define GHCI_ACCESS2_TRANSFER_READ		(1ULL << 11)
#define GHCI_ACCESS2_TRANSFER_WRITE		(1ULL << 12)
#define GHCI_ACCESS2_HOST_READ			(1ULL << 13)
#define GHCI_ACCESS2_HOST_WRITE			(1ULL << 14)
#define GHCI_ACCESS2_MEMORY_READ		(1ULL << 15)
#define GHCI_ACCESS2_MEMORY_WRITE		(1ULL << 16)
#define GHCI_ACCESS2_DESCRIPTOR_READ		(1ULL << 17)
#define GHCI_ACCESS2_INPUT_ATTACHMENT_READ	(1ULL << 18)
#endif

/* GHCI 1.1 command & descriptor structures (§7.3, §8.3, §8.4). */
#ifndef GHCI_V11_STRUCTS_DEFINED
#define GHCI_V11_STRUCTS_DEFINED

typedef struct GhciCmdDispatchBase {
   uint32_t header; /* GHCI_CMD_DISPATCH_BASE, dwords = 7 */
   uint32_t base_group_x;
   uint32_t base_group_y;
   uint32_t base_group_z;
   uint32_t group_count_x;
   uint32_t group_count_y;
   uint32_t group_count_z;
} GhciCmdDispatchBase;

typedef struct GhciCmdBarrier2 {
   uint32_t header; /* GHCI_CMD_BARRIER2, dwords = 10 */
   uint32_t src_stage_lo;
   uint32_t src_stage_hi;
   uint32_t dst_stage_lo;
   uint32_t dst_stage_hi;
   uint32_t src_access_lo;
   uint32_t src_access_hi;
   uint32_t dst_access_lo;
   uint32_t dst_access_hi;
   uint32_t cache_flags;
} GhciCmdBarrier2;

typedef struct GhciDepthStencilResolveDesc {
   uint64_t resolve_va;
   uint32_t row_pitch_bytes;
   uint8_t format;
   uint8_t resolve_modes; /* [2:0] depth, [6:4] stencil */
   uint8_t mip_level;
   uint8_t base_array_layer;
} GhciDepthStencilResolveDesc;

typedef struct GhciRenderPassDescExt {
   GhciRenderPassDesc base;
   GhciDepthStencilResolveDesc depth_stencil_resolve;
   uint32_t color_layer_stride_bytes[8];
   uint32_t ds_layer_stride_bytes;
   uint32_t resolve_layer_stride_bytes;
   uint32_t ds_resolve_layer_stride_bytes;
   uint32_t view_mask;
} GhciRenderPassDescExt;

typedef struct GhciYcbcrConversionDesc {
   uint8_t ycbcr_model;
   uint8_t ycbcr_range;
   uint8_t x_chroma_offset;
   uint8_t y_chroma_offset;
   uint8_t chroma_filter;
   uint8_t force_explicit_reconstruction;
   uint16_t reserved0;
   uint32_t plane1_offset_bytes;
   uint32_t plane2_offset_bytes;
   uint64_t plane1_va;
   uint64_t plane2_va;
   uint32_t chroma_row_pitch_bytes;
   uint32_t components;
   uint32_t reserved1[6];
} GhciYcbcrConversionDesc;

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(GhciCmdDispatchBase) == 28, "GhciCmdDispatchBase 28B");
_Static_assert(sizeof(GhciCmdBarrier2) == 40, "GhciCmdBarrier2 40B");
_Static_assert(sizeof(GhciDepthStencilResolveDesc) == 16, "GhciDSResolve 16B");
_Static_assert(sizeof(GhciRenderPassDescExt) == 256, "GhciRenderPassDescExt 256B");
_Static_assert(sizeof(GhciYcbcrConversionDesc) == 64, "GhciYcbcrConversionDesc 64B");
#endif

#endif /* GHCI_V11_STRUCTS_DEFINED */

/* GHCI 1.1 GSI1 ISA additions (§12.3, §12.5, §12.10.3). */
#ifndef GSI1_VIEW_IDX
#define GSI1_VIEW_IDX				126u
#endif
#ifndef GSI1_PT_LAYER
#define GSI1_PT_LAYER				68u
#define GSI1_PT_VIEWPORT_INDEX			69u
#endif
#ifndef GSI1_F3_LB
#define GSI1_F3_LB				0u
#define GSI1_F3_LH				1u
#define GSI1_F3_LBU				4u
#define GSI1_F3_LHU				5u
#define GSI1_F3_SB				0u
#define GSI1_F3_SH				1u
#endif
#ifndef GSI1_F3_DOT
#define GSI1_F3_DOT				3u /* custom-2 R4 fmt=01 */
#define GSI1_DOT_SDOT4				0u
#define GSI1_DOT_UDOT4				1u
#define GSI1_DOT_SUDOT4				2u
#define GSI1_DOT_SDOT2				3u
#define GSI1_DOT_UDOT2				4u
#define GSI1_DOT_SUDOT2				5u
#endif

/* Synthesizes effective Word 18 EXT_CAP_FEATURE2 on GHCI 1.0 (§16.1). */
static inline uint32_t
ghci_v11_effective_cap2(uint32_t version, uint32_t boot_caps,
                        uint32_t dev_caps, uint32_t raw_word18)
{
   if ((version & 0xFFFFu) >= GHCI_VERSION_MINOR_1_1)
      return raw_word18;

   uint32_t cap2 = 0;
   bool has_su = GHCI_DEV_CAP_NUM_SU(dev_caps) > 0;
   uint32_t va_bits = 30u + GHCI_BOOT_CAP_VA_BITS(boot_caps);

   if (dev_caps & GHCI_DEV_CAP_INDIRECT_DRAW)
      cap2 |= GHCI_CAP2_DRAW_INDIRECT_COUNT;
   if (has_su && va_bits > 32u)
      cap2 |= GHCI_CAP2_BUFFER_DEVICE_ADDRESS;
   if (has_su) {
      cap2 |= GHCI_CAP2_MIRROR_CLAMP_TO_EDGE |
              GHCI_CAP2_SEPARATE_DS_LAYOUTS |
              GHCI_CAP2_SHADER_TERMINATE_INVOCATION |
              GHCI_CAP2_SHADER_DEMOTE_HELPER |
              GHCI_CAP2_SUBGROUP_SIZE_CONTROL;
   }
   return cap2;
}

#ifdef __cplusplus
}
#endif

#endif /* GHCI_V11_H */
