/* SPDX-License-Identifier: Zlib */
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_v11.h: GHCI 1.1 (spec/ghci-v003.md) definitions guarded with #ifndef so
 * this driver builds cleanly against GHCI 1.0 shared headers (include/ghci_*.h)
 * and stays forward-compatible when those headers are upgraded to 1.1.
 */

#ifndef GHCI_V11_H
#define GHCI_V11_H

#include "ghci_cmd.h"
#include "ghci_regs.h"

#ifndef GHCI_VERSION_MINOR_1_1
#define GHCI_VERSION_MINOR_1_1			1u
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
#ifndef GHCI_CPFW_START_TIMEOUT_MS
#define GHCI_CPFW_START_TIMEOUT_MS		100u
#endif

/* GHCI 1.1 capability block sizing (up to 798 dwords -> 3200 B / 800 dwords). */
#ifndef GHCI_CAPS_V11_MAX_DWORDS
#define GHCI_CAPS_V11_MAX_DWORDS		800u
#endif
#ifndef GHCI_CAPS_V11_MAX_BUF_BYTES
#define GHCI_CAPS_V11_MAX_BUF_BYTES		3200u
#endif

#ifndef GHCI_CAPS_BLOCK_VER_1
#define GHCI_CAPS_BLOCK_VER_1			1u
#endif
#ifndef GHCI_CAPS_BLOCK_VER_2
#define GHCI_CAPS_BLOCK_VER_2			2u
#endif

/* Capability block word indices (ghci-v003.md §3.2.5). */
#ifndef GHCI_CAPS_WORD_PROT_CAPS
#define GHCI_CAPS_WORD_PROT_CAPS		13u
#endif
#ifndef GHCI_CAPS_WORD_SESSION_LIMITS
#define GHCI_CAPS_WORD_SESSION_LIMITS		14u
#endif
#ifndef GHCI_CAPS_WORD_FMT_LIMITS
#define GHCI_CAPS_WORD_FMT_LIMITS		15u
#endif
#ifndef GHCI_CAPS_WORD_FMT_FIRST_REG
#define GHCI_CAPS_WORD_FMT_FIRST_REG		16u
#endif
#ifndef GHCI_CAPS_WORD_FMT_COUNT
#define GHCI_CAPS_WORD_FMT_COUNT		17u
#endif
#ifndef GHCI_CAPS_WORD_EXT_CAP_FEATURE2
#define GHCI_CAPS_WORD_EXT_CAP_FEATURE2		18u
#endif
#ifndef GHCI_CAPS_WORD_DISP_PCLK_MIN_KHZ
#define GHCI_CAPS_WORD_DISP_PCLK_MIN_KHZ	21u
#endif
#ifndef GHCI_CAPS_WORD_DISP_PCLK_MAX_KHZ
#define GHCI_CAPS_WORD_DISP_PCLK_MAX_KHZ	22u
#endif
#ifndef GHCI_CAPS_WORD_DISP_PCLK_INFO
#define GHCI_CAPS_WORD_DISP_PCLK_INFO		23u
#endif
#ifndef GHCI_CAPS_WORD_DISP_LIMITS_H
#define GHCI_CAPS_WORD_DISP_LIMITS_H		24u
#endif
#ifndef GHCI_CAPS_WORD_DISP_LIMITS_V
#define GHCI_CAPS_WORD_DISP_LIMITS_V		25u
#endif
#ifndef GHCI_CAPS_WORD_DESC_LIMITS
#define GHCI_CAPS_WORD_DESC_LIMITS		26u
#endif
#ifndef GHCI_CAPS_WORD_TEX_LIMITS
#define GHCI_CAPS_WORD_TEX_LIMITS		27u
#endif
#ifndef GHCI_CAPS_WORD_DISP_MIN_H_BLANK
#define GHCI_CAPS_WORD_DISP_MIN_H_BLANK		28u
#endif
#ifndef GHCI_CAPS_WORD_DISP_MIN_V_BLANK
#define GHCI_CAPS_WORD_DISP_MIN_V_BLANK		29u
#endif
#ifndef GHCI_CAPS_WORD_TIMESTAMP_HZ
#define GHCI_CAPS_WORD_TIMESTAMP_HZ		30u
#endif
#ifndef GHCI_CAPS_WORD_TEX_LIMITS_3D
#define GHCI_CAPS_WORD_TEX_LIMITS_3D		31u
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

/* Word 15: FMT_LIMITS field decoders. */
#ifndef GHCI_FMT_LIMITS_MAX_COLOR
#define GHCI_FMT_LIMITS_MAX_COLOR(w)		((w) & 0xFu)
#define GHCI_FMT_LIMITS_MAX_VIEWPORTS(w)	((((w) >> 4) & 0xFu) + 1u)
#define GHCI_FMT_LIMITS_FMT2_FIRST_REG(w)	(((w) >> 16) & 0xFFFFu)
#endif

/* Word 23: DISP_PCLK_INFO field decoders. */
#ifndef GHCI_DISP_INFO_ARBITRARY_PCLK
#define GHCI_DISP_INFO_MAX_PPM(w)		((w) & 0xFFFFu)
#define GHCI_DISP_INFO_ARBITRARY_PCLK		(1u << 16)
#define GHCI_DISP_INFO_TMDS_SCRAMBLE		(1u << 17)
#define GHCI_DISP_INFO_HAS_CURSOR		(1u << 18)
#define GHCI_DISP_INFO_HAS_SENSE		(1u << 19)
#define GHCI_DISP_INFO_HAS_I2C			(1u << 20)
#define GHCI_DISP_INFO_DISPLAY_COUNT(w)		(((w) >> 21) & 0x7u)
#define GHCI_DISP_INFO_FIXED_MODE_COUNT(w)	(((w) >> 24) & 0xFFu)
#endif

/* Word 31: TEX_LIMITS_3D field decoders. */
#ifndef GHCI_TEX_LIMITS_3D_MAX_DEPTH
#define GHCI_TEX_LIMITS_3D_MAX_DEPTH(w)		((w) & 0xFFFFu)
#define GHCI_TEX_LIMITS_3D_MAX_FB_LAYERS(w)	((((w) >> 16) & 0xFFFu) + 1u)
#endif

/* GHCI 1.1 command opcodes and flags. */
#ifndef GHCI_CMD_DISPATCH_BASE
#define GHCI_CMD_DISPATCH_BASE			0x2Fu
#endif
#ifndef GHCI_CMD_BARRIER2
#define GHCI_CMD_BARRIER2			0x38u
#endif
#ifndef GHCI_VM_FLAG_PROTECTED
#define GHCI_VM_FLAG_PROTECTED			(1u << 5)
#endif
#ifndef GHCI_SESSION_FLAG_PROTECTED
#define GHCI_SESSION_FLAG_PROTECTED		(1u << 0)
#endif
#ifndef GHCI_BARRIER_FLAG_INVAL_L2
#define GHCI_BARRIER_FLAG_INVAL_L2		(1u << 7)
#endif
#ifndef GHCI_BARRIER2_FLAG_AUTO_CACHE_OPS
#define GHCI_BARRIER2_FLAG_AUTO_CACHE_OPS	(1u << 7)
#endif
#ifndef GHCI_BARRIER2_FLAG_INVAL_L2
#define GHCI_BARRIER2_FLAG_INVAL_L2		(1u << 8)
#endif
#ifndef GHCI_LOAD_CONST_FLAG_INLINE_UBO
#define GHCI_LOAD_CONST_FLAG_INLINE_UBO		(1u << 0)
#endif

/* GHCI 1.1 dynamic state IDs (CMD_SET_DYNAMIC_STATE 0x26). */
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

/* GHCI 1.1 display constants. */
#ifndef GHCI_DISP_ERR_PROTECTED_SCANOUT
#define GHCI_DISP_ERR_PROTECTED_SCANOUT		5u
#endif
#ifndef GHCI_DISP_EVENT_STATUS_WRITE_ERROR
#define GHCI_DISP_EVENT_STATUS_WRITE_ERROR	(1u << 1)
#endif
#ifndef GHCI_DISP_MAX_DISPLAYS
#define GHCI_DISP_MAX_DISPLAYS			7u
#endif
#ifndef GHCI_HDMI_TMDS_SCRAMBLE_KHZ
#define GHCI_HDMI_TMDS_SCRAMBLE_KHZ		340000u
#endif

/*
 * Synthesizes effective EXT_CAP_FEATURE2 on GHCI 1.0 devices per §16.1
 * ("GHCI 1.1 Driver on a GHCI 1.0 Device").
 */
static inline u32 ghci_v11_effective_cap2(u32 version, u32 boot_caps,
					  u32 dev_caps, u32 raw_word18)
{
	u32 cap2;
	u32 va_bits;
	bool has_su;

	if ((version & 0xFFFFu) >= GHCI_VERSION_MINOR_1_1)
		return raw_word18;

	cap2 = 0;
	has_su = GHCI_DEV_CAP_NUM_SU(dev_caps) > 0;
	va_bits = 30u + GHCI_BOOT_CAP_VA_BITS(boot_caps);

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

#endif /* GHCI_V11_H */
