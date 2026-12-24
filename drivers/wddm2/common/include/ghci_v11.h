/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * ghci_v11.h: GHCI 1.1 (spec/ghci-v003.md) definitions guarded with #ifndef
 * so the WDDM2 driver builds cleanly against GHCI 1.0 headers in include/
 * while remaining forward-compatible with GHCI 1.1 headers.
 */

#ifndef GHCI_V11_H
#define GHCI_V11_H

#include <stdint.h>

#include "ghci_regs.h"
#include "ghci_cmd.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef GHCI_VERSION_MINOR_1_1
#define GHCI_VERSION_MINOR_1_1			1u
#endif

/* Capability block Word 0 magic: "GCAP" (ghci-v003.md §3.2.5 l.466). */
#ifndef GHCI_CAP_BLOCK_MAGIC
#define GHCI_CAP_BLOCK_MAGIC			0x50414347u
#endif

/* CPFW Control-Path Window registers (ghci-v003.md §4.3, BOOT_CAPS[4] == 1). */
#ifndef GHCI_REG_CPFW_CTRL
#define GHCI_REG_CPFW_CTRL			0x170u
#define GHCI_CPFW_CTRL_RUN			(1u << 1)
#endif
#ifndef GHCI_REG_CPFW_STATUS
#define GHCI_REG_CPFW_STATUS			0x174u
#define GHCI_CPFW_STATUS_READY			(1u << 0)
#define GHCI_CPFW_STATUS_FAULT			(1u << 1)
#define GHCI_CPFW_STATUS_STOPPED		(1u << 3)
#define GHCI_CPFW_STATUS_STATE_MASK		0xFF00u
#endif
#ifndef GHCI_REG_CPFW_VERSION
#define GHCI_REG_CPFW_VERSION			0x178u
#endif
#ifndef GHCI_CPFW_START_TIMEOUT_US
#define GHCI_CPFW_START_TIMEOUT_US		100000u
#endif

#ifndef GHCI_CAPS_V11_MAX_DWORDS
#define GHCI_CAPS_V11_MAX_DWORDS		800u
#endif
#ifndef GHCI_CAPS_V11_MAX_BUF_BYTES
#define GHCI_CAPS_V11_MAX_BUF_BYTES		3200u
#endif

/* Capability block word indices (ghci-v003.md §3.2.2). */
#ifndef GHCI_CAP_WORD_FMT_LIMITS
#define GHCI_CAP_WORD_FMT_LIMITS		15u
#endif
#ifndef GHCI_CAP_WORD_EXT_CAP_FEATURE2
#define GHCI_CAP_WORD_EXT_CAP_FEATURE2		18u
#endif
#ifndef GHCI_CAP_WORD_TEX_LIMITS_3D
#define GHCI_CAP_WORD_TEX_LIMITS_3D		31u
#endif

/* Word 18: EXT_CAP_FEATURE2 bits (§3.2.2). */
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

/* Word 15 & Word 31 decoders. */
#ifndef GHCI_FMT_LIMITS_MAX_VIEWPORTS
#define GHCI_FMT_LIMITS_MAX_COLOR(w)		((w) & 0xFu)
#define GHCI_FMT_LIMITS_MAX_VIEWPORTS(w)	((((w) >> 4) & 0xFu) + 1u)
#define GHCI_FMT_LIMITS_FMT2_FIRST_REG(w)	(((w) >> 16) & 0xFFFFu)
#endif
#ifndef GHCI_TEX_LIMITS_3D_MAX_FB_LAYERS
#define GHCI_TEX_LIMITS_3D_MAX_DEPTH(w)		((w) & 0xFFFFu)
#define GHCI_TEX_LIMITS_3D_MAX_FB_LAYERS(w)	((((w) >> 16) & 0xFFFu) + 1u)
#endif

/* GHCI 1.1 opcodes & flags. */
#ifndef GHCI_CMD_DISPATCH_BASE
#define GHCI_CMD_DISPATCH_BASE			0x2Fu
#endif
#ifndef GHCI_CMD_BARRIER2
#define GHCI_CMD_BARRIER2			0x38u
#endif
#ifndef GHCI_SESSION_FLAG_PROTECTED
#define GHCI_SESSION_FLAG_PROTECTED		(1u << 0)
#endif
#ifndef GHCI_VM_FLAG_PROTECTED
#define GHCI_VM_FLAG_PROTECTED			(1u << 6)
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
#ifndef GHCI_PSO_FLAG_FS_SIDE_EFFECTS
#define GHCI_PSO_FLAG_FS_SIDE_EFFECTS		(1u << 19)
#define GHCI_PSO_FLAG_FS_FORCE_EARLY_TESTS	(1u << 20)
#endif

/* CMD_SET_VIEWPORT / CMD_SET_SCISSOR GHCI 1.1 header.flags. */
#ifndef GHCI_VP_HDR_FLAGS
#define GHCI_VP_HDR_FLAGS(first, count, set_cnt) \
	(((uint16_t)(first) & 0xFu) | \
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
#define GHCI_STAGE2_VALID_MASK			((1ULL << 24) - 1ULL)
#define GHCI_STAGE2_RESERVED_BIT9		(1ULL << 9)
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
#define GHCI_ACCESS2_VALID_MASK			((1ULL << 19) - 1ULL)
#endif

/* Display GHCI 1.1 additions (§9). */
#ifndef GHCI_DISP_MAX_DISPLAYS
#define GHCI_DISP_MAX_DISPLAYS			7u
#endif
#ifndef GHCI_DISP_INFO_TMDS_SCRAMBLE
#define GHCI_DISP_INFO_TMDS_SCRAMBLE		(1u << 17)
#endif
#ifndef GHCI_DISP_COMP_VAL_MASK
#define GHCI_DISP_COMP_VAL_MASK			0x00FFFFFFFFFFFFFFULL
#define GHCI_DISP_COMP_STATUS_SHIFT		56u
#define GHCI_DISP_COMP_STATUS_MASK		0x7Fu
#define GHCI_DISP_COMP_CANCEL_BIT		(1ULL << 63)
#endif
#ifndef GHCI_DISP_ERR_PROTECTED_SCANOUT
#define GHCI_DISP_ERR_PROTECTED_SCANOUT		5u
#endif
#ifndef GHCI_DISP_EVENT_STATUS_WRITE_ERROR
#define GHCI_DISP_EVENT_STATUS_WRITE_ERROR	(1u << 16)
#endif

/* GHCI 1.1 packet & descriptor structs. */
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
	uint8_t resolve_modes;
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

/* Synthesizes effective Word 18 EXT_CAP_FEATURE2 on GHCI 1.0 (§16.1). */
static inline uint32_t
ghci_v11_effective_cap2(
	uint32_t version,
	uint32_t boot_caps,
	uint32_t dev_caps,
	uint32_t raw_word18)
{
	uint32_t cap2 = 0;
	uint32_t num_su;
	uint32_t va_bits;

	if ((version & 0xFFFFu) >= GHCI_VERSION_MINOR_1_1)
		return raw_word18;

	num_su = GHCI_DEV_CAP_NUM_SU(dev_caps);
	va_bits = 30u + GHCI_BOOT_CAP_VA_BITS(boot_caps);

	if ((dev_caps & GHCI_DEV_CAP_INDIRECT_DRAW) != 0u)
		cap2 |= GHCI_CAP2_DRAW_INDIRECT_COUNT;
	if (num_su > 0u && va_bits > 32u)
		cap2 |= GHCI_CAP2_BUFFER_DEVICE_ADDRESS;
	if (num_su > 0u) {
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
