/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * ghci_cmd.h: GHCI 1.0 Structured Command Packets, Immutable Pipeline State
 * Objects (PSO), and In-Memory Resource Descriptors (ghci.md).
 *
 * All structures are defined with explicit sizing and fixed alignments
 * for zero-copy sharing between host drivers and GPU hardware.
 */

#ifndef GHCI_CMD_H
#define GHCI_CMD_H

#ifdef __KERNEL__
#include <linux/stddef.h>
#include <linux/types.h>
#else
#include <stddef.h>
#include <stdint.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ============================================================================
 * GHCI 1.0 Command Opcodes
 * ============================================================================
 */
#define GHCI_CMD_NOP                    0x00u
/* Structured Virtual Memory & Session Commands (0x10..0x1F) */
#define GHCI_CMD_VM_MAP                 0x10u
#define GHCI_CMD_VM_UNMAP               0x11u
#define GHCI_CMD_SESSION_OPEN           0x12u
#define GHCI_CMD_SESSION_CLOSE          0x13u
#define GHCI_CMD_BIND_SESSION           0x14u
#define GHCI_CMD_QUERY_CAPS             0x15u
#define GHCI_CMD_FAULT_LOG_SETUP        0x16u
#define GHCI_CMD_VM_QUERY_PT_MEM        0x17u
#define GHCI_CMD_MMU_ENABLE             0x18u

/*
 * Capability block dword layout (CMD_QUERY_CAPS, 32 + FMT_COUNT dwords, variable size)
 * Canonical names are GHCI_CAP_WORD_* (matching ghci_regs.h); GHCI_CAPS_* and
 * GHCI_CAPS_WORD_* below are compatibility aliases.
 */
#define GHCI_CAP_WORD_BLOCK_ID          0u
#define GHCI_CAP_WORD_BLOCK_INFO        1u
#define GHCI_CAP_WORD_DEVICE_CAPS       2u
#define GHCI_CAP_WORD_EXT_CAP_FEATURE   3u
#define GHCI_CAP_WORD_EXT_CAP_FMT0      4u
#define GHCI_CAP_WORD_RESIDENT_WARPS    5u
#define GHCI_CAP_WORD_NATIVE_ISA_ID     6u
#define GHCI_CAP_WORD_GCLK_HZ           7u
#define GHCI_CAP_WORD_VENDOR_ID         8u
#define GHCI_CAP_WORD_DEVICE_ID         9u
#define GHCI_CAP_WORD_SUBSYSTEM         10u
#define GHCI_CAP_WORD_DEVICE_VERSION    11u
#define GHCI_CAP_WORD_MEM_CACHE_CFG     12u
#define GHCI_CAP_WORD_PROT_CAPS         13u
#define GHCI_CAP_WORD_SESSION_LIMITS    14u
#define GHCI_CAP_WORD_FMT_LIMITS        15u
#define GHCI_CAP_WORD_FMT_FIRST_REG     16u
#define GHCI_CAP_WORD_FMT_COUNT         17u
#define GHCI_CAP_WORD_EXT_CAP_FEATURE2  18u /* Extended capabilities (bits [26:0] are 0 in GHCI 1.0) */
#define GHCI_CAP_WORD_SHADER_STAGES     19u
#define GHCI_CAP_WORD_STAGE_LIMITS      20u
#define GHCI_CAP_WORD_DISP_PCLK_MIN_KHZ 21u
#define GHCI_CAP_WORD_DISP_PCLK_MAX_KHZ 22u
#define GHCI_CAP_WORD_DISP_PCLK_INFO    23u
#define GHCI_CAP_WORD_DISP_LIMITS_H     24u
#define GHCI_CAP_WORD_DISP_LIMITS_V     25u
#define GHCI_CAP_WORD_DESC_LIMITS       26u
#define GHCI_CAP_WORD_TEX_LIMITS        27u
#define GHCI_CAP_WORD_DISP_MIN_H_BLANK  28u
#define GHCI_CAP_WORD_DISP_MIN_V_BLANK  29u
#define GHCI_CAP_WORD_TIMESTAMP_HZ      30u
#define GHCI_CAP_WORD_TEX_LIMITS_3D     31u
#define GHCI_CAP_WORD_FMT_BASE          32u

#define GHCI_CAPS_BLOCK_ID              GHCI_CAP_WORD_BLOCK_ID
#define GHCI_CAPS_BLOCK_INFO            GHCI_CAP_WORD_BLOCK_INFO
#define GHCI_CAPS_DEVICE_CAPS           GHCI_CAP_WORD_DEVICE_CAPS
#define GHCI_CAPS_EXT_CAP_FEATURE       GHCI_CAP_WORD_EXT_CAP_FEATURE
#define GHCI_CAPS_EXT_CAP_FMT0          GHCI_CAP_WORD_EXT_CAP_FMT0
#define GHCI_CAPS_RESIDENT_WARPS        GHCI_CAP_WORD_RESIDENT_WARPS
#define GHCI_CAPS_NATIVE_ISA_ID         GHCI_CAP_WORD_NATIVE_ISA_ID
#define GHCI_CAPS_GCLK_HZ               GHCI_CAP_WORD_GCLK_HZ
#define GHCI_CAPS_VENDOR_ID             GHCI_CAP_WORD_VENDOR_ID
#define GHCI_CAPS_DEVICE_ID             GHCI_CAP_WORD_DEVICE_ID
#define GHCI_CAPS_SUBSYSTEM             GHCI_CAP_WORD_SUBSYSTEM
#define GHCI_CAPS_DEVICE_VERSION        GHCI_CAP_WORD_DEVICE_VERSION
#define GHCI_CAPS_MEM_CACHE_CFG         GHCI_CAP_WORD_MEM_CACHE_CFG
#define GHCI_CAPS_PROT_CAPS             GHCI_CAP_WORD_PROT_CAPS
#define GHCI_CAPS_SESSION_LIMITS        GHCI_CAP_WORD_SESSION_LIMITS
#define GHCI_CAPS_FMT_LIMITS            GHCI_CAP_WORD_FMT_LIMITS
#define GHCI_CAPS_FMT_FIRST_REG         GHCI_CAP_WORD_FMT_FIRST_REG
#define GHCI_CAPS_FMT_COUNT_REG         GHCI_CAP_WORD_FMT_COUNT
#define GHCI_CAPS_EXT_CAP_FEATURE2      GHCI_CAP_WORD_EXT_CAP_FEATURE2
#define GHCI_CAPS_SHADER_STAGES         GHCI_CAP_WORD_SHADER_STAGES
#define GHCI_CAPS_STAGE_LIMITS          GHCI_CAP_WORD_STAGE_LIMITS
#define GHCI_CAPS_DISP_PCLK_MIN_KHZ     GHCI_CAP_WORD_DISP_PCLK_MIN_KHZ
#define GHCI_CAPS_DISP_PCLK_MAX_KHZ     GHCI_CAP_WORD_DISP_PCLK_MAX_KHZ
#define GHCI_CAPS_DISP_PCLK_INFO        GHCI_CAP_WORD_DISP_PCLK_INFO
#define GHCI_CAPS_DISP_LIMITS_H         GHCI_CAP_WORD_DISP_LIMITS_H
#define GHCI_CAPS_DISP_LIMITS_V         GHCI_CAP_WORD_DISP_LIMITS_V
#define GHCI_CAPS_DESC_LIMITS           GHCI_CAP_WORD_DESC_LIMITS
#define GHCI_CAPS_TEX_LIMITS            GHCI_CAP_WORD_TEX_LIMITS
#define GHCI_CAPS_DISP_MIN_H_BLANK      GHCI_CAP_WORD_DISP_MIN_H_BLANK
#define GHCI_CAPS_DISP_MIN_V_BLANK      GHCI_CAP_WORD_DISP_MIN_V_BLANK
#define GHCI_CAPS_TIMESTAMP_HZ          GHCI_CAP_WORD_TIMESTAMP_HZ
#define GHCI_CAPS_TEX_LIMITS_3D         GHCI_CAP_WORD_TEX_LIMITS_3D
#define GHCI_CAPS_FMT_BASE              GHCI_CAP_WORD_FMT_BASE
#define GHCI_CAPS_MIN_QUERY_BYTES       64u
#define GHCI_CAPS_STD_FMT_COUNT         160u
#define GHCI_CAPS_MAX_FMT_COUNT         255u /* 0x00..0xFE; 0xFF (GHCI_FMT_INVALID) excluded */
#define GHCI_CAPS_STD_DWORDS            (32u + GHCI_CAPS_STD_FMT_COUNT) /* 192 */
#define GHCI_CAPS_STD_BYTES             (GHCI_CAPS_STD_DWORDS * 4u)     /* 768 */
#define GHCI_CAPS_MAX_DWORDS            (32u + GHCI_CAPS_MAX_FMT_COUNT) /* 287 */
#define GHCI_CAPS_MAX_BUF_BYTES         (((GHCI_CAPS_MAX_DWORDS * 4u) + 63u) & ~63u) /* 1152 */

/*
 * GHCI 1.0 Format Identifiers (GhciFormat, 8-bit: 0x00..0xFF)
 */
#define GHCI_FMT_NONE                   0x00u
/* Packed 16/32-bit color formats (0x01..0x0F) */
#define GHCI_FMT_B4G4R4A4_UNORM_P16     0x01u
#define GHCI_FMT_R5G6B5_UNORM_P16       0x02u
#define GHCI_FMT_A1R5G5B5_UNORM_P16     0x03u
#define GHCI_FMT_A2B10G10R10_UNORM_P32  0x04u
#define GHCI_FMT_A2B10G10R10_UINT_P32   0x05u
#define GHCI_FMT_B10G11R11_UFLOAT_P32   0x06u
#define GHCI_FMT_E5B9G9R9_UFLOAT_P32    0x07u
/* 8-bit/channel formats (0x10..0x2F, 8-slot group stride) */
#define GHCI_FMT_R8_UNORM               0x10u
#define GHCI_FMT_R8_SNORM               0x11u
#define GHCI_FMT_R8_UINT                0x12u
#define GHCI_FMT_R8_SINT                0x13u
#define GHCI_FMT_R8G8_UNORM             0x18u
#define GHCI_FMT_R8G8_SNORM             0x19u
#define GHCI_FMT_R8G8_UINT              0x1Au
#define GHCI_FMT_R8G8_SINT              0x1Bu
#define GHCI_FMT_R8G8B8A8_UNORM         0x20u
#define GHCI_FMT_R8G8B8A8_SNORM         0x21u
#define GHCI_FMT_R8G8B8A8_UINT          0x22u
#define GHCI_FMT_R8G8B8A8_SINT          0x23u
#define GHCI_FMT_R8G8B8A8_SRGB          0x24u
#define GHCI_FMT_B8G8R8A8_UNORM         0x28u
#define GHCI_FMT_B8G8R8A8_SRGB          0x2Cu
/* 16-bit/channel formats (0x30..0x4F, 8-slot group stride) */
#define GHCI_FMT_R16_UNORM              0x30u
#define GHCI_FMT_R16_SNORM              0x31u
#define GHCI_FMT_R16_UINT               0x32u
#define GHCI_FMT_R16_SINT               0x33u
#define GHCI_FMT_R16_SFLOAT             0x34u
#define GHCI_FMT_R16G16_UNORM           0x38u
#define GHCI_FMT_R16G16_SNORM           0x39u
#define GHCI_FMT_R16G16_UINT            0x3Au
#define GHCI_FMT_R16G16_SINT            0x3Bu
#define GHCI_FMT_R16G16_SFLOAT          0x3Cu
#define GHCI_FMT_R16G16B16A16_UNORM     0x40u
#define GHCI_FMT_R16G16B16A16_SNORM     0x41u
#define GHCI_FMT_R16G16B16A16_UINT      0x42u
#define GHCI_FMT_R16G16B16A16_SINT      0x43u
#define GHCI_FMT_R16G16B16A16_SFLOAT    0x44u
/* 32-bit/channel formats (0x50..0x6F, 8-slot group stride) */
#define GHCI_FMT_R32_UINT               0x52u
#define GHCI_FMT_R32_SINT               0x53u
#define GHCI_FMT_R32_SFLOAT             0x54u
#define GHCI_FMT_R32G32_UINT            0x5Au
#define GHCI_FMT_R32G32_SINT            0x5Bu
#define GHCI_FMT_R32G32_SFLOAT          0x5Cu
#define GHCI_FMT_R32G32B32_UINT         0x62u
#define GHCI_FMT_R32G32B32_SINT         0x63u
#define GHCI_FMT_R32G32B32_SFLOAT       0x64u
#define GHCI_FMT_R32G32B32A32_UINT      0x6Au
#define GHCI_FMT_R32G32B32A32_SINT      0x6Bu
#define GHCI_FMT_R32G32B32A32_SFLOAT    0x6Cu
/* Depth & Stencil formats (0x70..0x7F) */
#define GHCI_FMT_D16_UNORM              0x70u
#define GHCI_FMT_X8D24_UNORM_P32        0x71u
#define GHCI_FMT_D32_SFLOAT             0x72u
#define GHCI_FMT_S8_UINT                0x73u
#define GHCI_FMT_D24_UNORM_S8_UINT      0x74u
#define GHCI_FMT_D32_SFLOAT_S8_UINT     0x75u
/* Block-compressed formats BC1..BC7 (0x80..0x8F) */
#define GHCI_FMT_BC1_RGB_UNORM_BLK      0x80u
#define GHCI_FMT_BC1_RGB_SRGB_BLK       0x81u
#define GHCI_FMT_BC1_RGBA_UNORM_BLK     0x82u
#define GHCI_FMT_BC1_RGBA_SRGB_BLK      0x83u
#define GHCI_FMT_BC2_UNORM_BLK          0x84u
#define GHCI_FMT_BC2_SRGB_BLK           0x85u
#define GHCI_FMT_BC3_UNORM_BLK          0x86u
#define GHCI_FMT_BC3_SRGB_BLK           0x87u
#define GHCI_FMT_BC4_UNORM_BLK          0x88u
#define GHCI_FMT_BC4_SNORM_BLK          0x89u
#define GHCI_FMT_BC5_UNORM_BLK          0x8Au
#define GHCI_FMT_BC5_SNORM_BLK          0x8Bu
#define GHCI_FMT_BC6H_UFLOAT_BLK        0x8Cu
#define GHCI_FMT_BC6H_SFLOAT_BLK        0x8Du
#define GHCI_FMT_BC7_UNORM_BLK          0x8Eu
#define GHCI_FMT_BC7_SRGB_BLK           0x8Fu
/* Block-compressed formats ETC2/EAC (0x90..0x99) */
#define GHCI_FMT_ETC2_R8G8B8_UNORM_BLK  0x90u
#define GHCI_FMT_ETC2_R8G8B8_SRGB_BLK   0x91u
#define GHCI_FMT_ETC2_R8G8B8A1_UNORM_BLK 0x92u
#define GHCI_FMT_ETC2_R8G8B8A1_SRGB_BLK 0x93u
#define GHCI_FMT_ETC2_R8G8B8A8_UNORM_BLK 0x94u
#define GHCI_FMT_ETC2_R8G8B8A8_SRGB_BLK 0x95u
#define GHCI_FMT_EAC_R11_UNORM_BLK      0x96u
#define GHCI_FMT_EAC_R11_SNORM_BLK      0x97u
#define GHCI_FMT_EAC_R11G11_UNORM_BLK   0x98u
#define GHCI_FMT_EAC_R11G11_SNORM_BLK   0x99u
/* GHCI 1.1 Extended Formats: ASTC LDR (0xA0..0xBB), HDR (0xC0..0xCD), YCbCr (0xD0..0xD5) */
#define GHCI_FMT_ASTC_FIRST             0xA0u
#define GHCI_FMT_ASTC_4x4_UNORM_BLK     0xA0u
#define GHCI_FMT_ASTC_4x4_SRGB_BLK      0xA1u
#define GHCI_FMT_ASTC_5x4_UNORM_BLK     0xA2u
#define GHCI_FMT_ASTC_5x4_SRGB_BLK      0xA3u
#define GHCI_FMT_ASTC_5x5_UNORM_BLK     0xA4u
#define GHCI_FMT_ASTC_5x5_SRGB_BLK      0xA5u
#define GHCI_FMT_ASTC_6x5_UNORM_BLK     0xA6u
#define GHCI_FMT_ASTC_6x5_SRGB_BLK      0xA7u
#define GHCI_FMT_ASTC_6x6_UNORM_BLK     0xA8u
#define GHCI_FMT_ASTC_6x6_SRGB_BLK      0xA9u
#define GHCI_FMT_ASTC_8x5_UNORM_BLK     0xAAu
#define GHCI_FMT_ASTC_8x5_SRGB_BLK      0xABu
#define GHCI_FMT_ASTC_8x6_UNORM_BLK     0xACu
#define GHCI_FMT_ASTC_8x6_SRGB_BLK      0xADu
#define GHCI_FMT_ASTC_8x8_UNORM_BLK     0xAEu
#define GHCI_FMT_ASTC_8x8_SRGB_BLK      0xAFu
#define GHCI_FMT_ASTC_10x5_UNORM_BLK    0xB0u
#define GHCI_FMT_ASTC_10x5_SRGB_BLK     0xB1u
#define GHCI_FMT_ASTC_10x6_UNORM_BLK    0xB2u
#define GHCI_FMT_ASTC_10x6_SRGB_BLK     0xB3u
#define GHCI_FMT_ASTC_10x8_UNORM_BLK    0xB4u
#define GHCI_FMT_ASTC_10x8_SRGB_BLK     0xB5u
#define GHCI_FMT_ASTC_10x10_UNORM_BLK   0xB6u
#define GHCI_FMT_ASTC_10x10_SRGB_BLK    0xB7u
#define GHCI_FMT_ASTC_12x10_UNORM_BLK   0xB8u
#define GHCI_FMT_ASTC_12x10_SRGB_BLK    0xB9u
#define GHCI_FMT_ASTC_12x12_UNORM_BLK   0xBAu
#define GHCI_FMT_ASTC_12x12_SRGB_BLK    0xBBu
#define GHCI_FMT_ASTC_LDR_LAST          0xBBu
#define GHCI_FMT_ASTC_HDR_FIRST         0xC0u
#define GHCI_FMT_ASTC_4x4_SFLOAT_BLK    0xC0u
#define GHCI_FMT_ASTC_5x4_SFLOAT_BLK    0xC1u
#define GHCI_FMT_ASTC_5x5_SFLOAT_BLK    0xC2u
#define GHCI_FMT_ASTC_6x5_SFLOAT_BLK    0xC3u
#define GHCI_FMT_ASTC_6x6_SFLOAT_BLK    0xC4u
#define GHCI_FMT_ASTC_8x5_SFLOAT_BLK    0xC5u
#define GHCI_FMT_ASTC_8x6_SFLOAT_BLK    0xC6u
#define GHCI_FMT_ASTC_8x8_SFLOAT_BLK    0xC7u
#define GHCI_FMT_ASTC_10x5_SFLOAT_BLK   0xC8u
#define GHCI_FMT_ASTC_10x6_SFLOAT_BLK   0xC9u
#define GHCI_FMT_ASTC_10x8_SFLOAT_BLK   0xCAu
#define GHCI_FMT_ASTC_10x10_SFLOAT_BLK  0xCBu
#define GHCI_FMT_ASTC_12x10_SFLOAT_BLK  0xCCu
#define GHCI_FMT_ASTC_12x12_SFLOAT_BLK  0xCDu
#define GHCI_FMT_ASTC_HDR_LAST          0xCDu
#define GHCI_FMT_YCBCR_FIRST            0xD0u
#define GHCI_FMT_G8B8G8R8_422_UNORM     0xD0u
#define GHCI_FMT_B8G8R8G8_422_UNORM     0xD1u
#define GHCI_FMT_G8_B8_R8_3PLANE_420_UNORM 0xD2u
#define GHCI_FMT_G8_B8R8_2PLANE_420_UNORM  0xD3u
#define GHCI_FMT_G8_B8_R8_3PLANE_422_UNORM 0xD4u
#define GHCI_FMT_G8_B8R8_2PLANE_422_UNORM  0xD5u
#define GHCI_FMT_YCBCR_LAST             0xD5u
/* Invalid sentinel (excluded from CMD_QUERY_CAPS per-format table) */
#define GHCI_FMT_INVALID                0xFFu

/* Compatibility aliases for GHCI_CAP_WORD_* */
#define GHCI_CAPS_WORD_BLOCK_ID         GHCI_CAP_WORD_BLOCK_ID
#define GHCI_CAPS_WORD_BLOCK_INFO       GHCI_CAP_WORD_BLOCK_INFO
#define GHCI_CAPS_WORD_DEVICE_CAPS      GHCI_CAP_WORD_DEVICE_CAPS
#define GHCI_CAPS_WORD_EXT_CAP_FEATURE  GHCI_CAP_WORD_EXT_CAP_FEATURE
#define GHCI_CAPS_WORD_EXT_CAP_FMT0     GHCI_CAP_WORD_EXT_CAP_FMT0
#define GHCI_CAPS_WORD_RESIDENT_WARPS   GHCI_CAP_WORD_RESIDENT_WARPS
#define GHCI_CAPS_WORD_NATIVE_ISA_ID    GHCI_CAP_WORD_NATIVE_ISA_ID
#define GHCI_CAPS_WORD_GCLK_HZ          GHCI_CAP_WORD_GCLK_HZ
#define GHCI_CAPS_WORD_VENDOR_ID        GHCI_CAP_WORD_VENDOR_ID
#define GHCI_CAPS_WORD_DEVICE_ID        GHCI_CAP_WORD_DEVICE_ID
#define GHCI_CAPS_WORD_SUBSYSTEM        GHCI_CAP_WORD_SUBSYSTEM
#define GHCI_CAPS_WORD_DEVICE_VERSION   GHCI_CAP_WORD_DEVICE_VERSION
#define GHCI_CAPS_WORD_MEM_CACHE_CFG    GHCI_CAP_WORD_MEM_CACHE_CFG
#define GHCI_CAPS_WORD_PROT_CAPS        GHCI_CAP_WORD_PROT_CAPS
#define GHCI_CAPS_WORD_SESSION_LIMITS   GHCI_CAP_WORD_SESSION_LIMITS
#define GHCI_CAPS_WORD_FMT_LIMITS       GHCI_CAP_WORD_FMT_LIMITS
#define GHCI_CAPS_WORD_FMT_FIRST_REG    GHCI_CAP_WORD_FMT_FIRST_REG
#define GHCI_CAPS_WORD_FMT_COUNT_REG    GHCI_CAP_WORD_FMT_COUNT
#define GHCI_CAPS_WORD_FMT_COUNT        GHCI_CAP_WORD_FMT_COUNT
#define GHCI_CAPS_WORD_EXT_CAP_FEATURE2 GHCI_CAP_WORD_EXT_CAP_FEATURE2
#define GHCI_CAPS_WORD_SHADER_STAGES    GHCI_CAP_WORD_SHADER_STAGES
#define GHCI_CAPS_WORD_STAGE_LIMITS     GHCI_CAP_WORD_STAGE_LIMITS
#define GHCI_CAPS_WORD_DISP_PCLK_MIN_KHZ GHCI_CAP_WORD_DISP_PCLK_MIN_KHZ
#define GHCI_CAPS_WORD_DISP_PCLK_MAX_KHZ GHCI_CAP_WORD_DISP_PCLK_MAX_KHZ
#define GHCI_CAPS_WORD_DISP_PCLK_INFO   GHCI_CAP_WORD_DISP_PCLK_INFO
#define GHCI_CAPS_WORD_DISP_LIMITS_H    GHCI_CAP_WORD_DISP_LIMITS_H
#define GHCI_CAPS_WORD_DISP_LIMITS_V    GHCI_CAP_WORD_DISP_LIMITS_V
#define GHCI_CAPS_WORD_DESC_LIMITS      GHCI_CAP_WORD_DESC_LIMITS
#define GHCI_CAPS_WORD_TEX_LIMITS       GHCI_CAP_WORD_TEX_LIMITS
#define GHCI_CAPS_WORD_DISP_MIN_H_BLANK GHCI_CAP_WORD_DISP_MIN_H_BLANK
#define GHCI_CAPS_WORD_DISP_MIN_V_BLANK GHCI_CAP_WORD_DISP_MIN_V_BLANK
#define GHCI_CAPS_WORD_TIMESTAMP_HZ     GHCI_CAP_WORD_TIMESTAMP_HZ
#define GHCI_CAPS_WORD_TEX_LIMITS_3D    GHCI_CAP_WORD_TEX_LIMITS_3D
#define GHCI_CAPS_WORD_FMT_BASE         GHCI_CAP_WORD_FMT_BASE

/* Pipeline State & Execution Commands (0x20..0x2F) */
#define GHCI_CMD_BIND_PIPELINE          0x20u
#define GHCI_CMD_BIND_VERTEX_BUFFERS    0x21u
#define GHCI_CMD_BIND_INDEX_BUFFER      0x22u
#define GHCI_CMD_BIND_DESCRIPTOR_TABLE  0x23u
#define GHCI_CMD_SET_VIEWPORT           0x24u
#define GHCI_CMD_SET_SCISSOR            0x25u
#define GHCI_CMD_SET_DYNAMIC_STATE      0x26u
#define GHCI_CMD_DRAW                   0x27u
#define GHCI_CMD_DRAW_INDEXED           0x28u
#define GHCI_CMD_DRAW_INDIRECT          0x29u
#define GHCI_CMD_DRAW_MESH_TASKS        0x2Au
#define GHCI_CMD_BEGIN_RENDER_PASS      0x2Bu
#define GHCI_CMD_END_RENDER_PASS        0x2Cu
#define GHCI_CMD_LOAD_CONST             0x2Du

/* Compute & Synchronization Commands (0x2E..0x3F) */
#define GHCI_CMD_DISPATCH_INDIRECT      0x2Eu
#define GHCI_CMD_DISPATCH_BASE          0x2Fu /* GHCI 1.1 */
#define GHCI_CMD_DISPATCH               0x30u
#define GHCI_CMD_BARRIER                0x31u
#define GHCI_CMD_EXECUTE_COMMANDS       0x32u
#define GHCI_CMD_FENCE                  0x33u
#define GHCI_CMD_WAIT_FENCE             0x34u
#define GHCI_CMD_WRITE_TIMESTAMP        0x35u
#define GHCI_CMD_BEGIN_QUERY            0x36u
#define GHCI_CMD_END_QUERY              0x37u
#define GHCI_CMD_BARRIER2               0x38u /* GHCI 1.1 (CAP_SYNC2) */
#define GHCI_CMD_WRITE_MEM              0x3Cu

/* Memory Transfer & Blit Commands (0x40..0x4F, Guarded by CAP_BLT) */
#define GHCI_CMD_COPY_BUFFER            0x40u
#define GHCI_CMD_COPY_IMAGE             0x41u
#define GHCI_CMD_BLIT                   0x42u
#define GHCI_CMD_FILL_BUFFER            0x43u
#define GHCI_CMD_RESOLVE_IMAGE          0x44u
#define GHCI_CMD_COPY_BUFFER_TO_IMAGE   0x45u
#define GHCI_CMD_COPY_IMAGE_TO_BUFFER   0x46u

/* Display Controller Commands (0x50..0x59, Guarded by CAP_DISP, Primary Ring Only) */
#define GHCI_CMD_DISP_SET               0x50u
#define GHCI_CMD_FLIP                   0x51u
#define GHCI_CMD_DISP_SET_MODE          0x52u
#define GHCI_CMD_DISP_QUERY_STATE       0x53u
#define GHCI_CMD_DISP_SET_CURSOR        0x54u
#define GHCI_CMD_DISP_QUERY_MODES       0x55u
#define GHCI_CMD_DISP_EVENT_SETUP       0x56u
#define GHCI_CMD_DISP_I2C_XFER          0x57u
#define GHCI_CMD_DISP_COMMIT            0x58u
#define GHCI_CMD_DISP_QUERY_PLANES      0x59u

/* Packet header helper */
#define GHCI_MAKE_HEADER(opcode, dwords, flags) \
	(((uint32_t)(opcode) & 0xFFu) | (((uint32_t)(dwords) & 0xFFu) << 8) | (((uint32_t)(flags) & 0xFFFFu) << 16))

#define GHCI_HEADER_OPCODE(hdr)         ((hdr) & 0xFFu)
#define GHCI_HEADER_DWORDS(hdr)         (((hdr) >> 8) & 0xFFu)
#define GHCI_HEADER_FLAGS(hdr)          (((hdr) >> 16) & 0xFFFFu)

/*
 * ============================================================================
 * In-Memory Immutable Pipeline State Object (GhciPipelineState) - 128 Bytes
 * ============================================================================
 */
#define GHCI_TOPOLOGY_POINT             0u
#define GHCI_TOPOLOGY_LINE              1u
#define GHCI_TOPOLOGY_LINE_STRIP        2u
#define GHCI_TOPOLOGY_TRIANGLE          3u
#define GHCI_TOPOLOGY_TRIANGLE_STRIP    4u
#define GHCI_TOPOLOGY_TRIANGLE_FAN      5u /* GHCI 1.1 */
#define GHCI_TOPOLOGY_PATCH_LIST        7u

/* Geometry Shader Input Topologies (GhciPipelineStateExt.gs_state[3:0]) */
#define GHCI_GS_INPUT_POINTS                        0u
#define GHCI_GS_INPUT_LINES                         1u
#define GHCI_GS_INPUT_LINE_STRIP                    2u
#define GHCI_GS_INPUT_TRIANGLES                     3u
#define GHCI_GS_INPUT_TRIANGLE_STRIP                4u
#define GHCI_GS_INPUT_LINES_WITH_ADJACENCY          6u
#define GHCI_GS_INPUT_LINE_STRIP_WITH_ADJACENCY     7u
#define GHCI_GS_INPUT_TRIANGLES_WITH_ADJACENCY      8u
#define GHCI_GS_INPUT_TRIANGLE_STRIP_WITH_ADJACENCY 9u

/* Geometry Shader Output Topologies (GhciPipelineStateExt.gs_state[6:4]) */
#define GHCI_GS_OUTPUT_POINTS                       0u
#define GHCI_GS_OUTPUT_LINE_STRIP                   1u
#define GHCI_GS_OUTPUT_TRIANGLE_STRIP               2u

#define GHCI_GS_OUTPUT_STRIDE_WORDS(w)              (((uint32_t)(w) & 0x7Fu) << 24)
#define GHCI_GS_GET_OUTPUT_STRIDE_WORDS(g)          (((g) >> 24) & 0x7Fu)

/* Tessellation Domain & Spacing (GhciPipelineStateExt.tess_state) */
#define GHCI_TESS_DOMAIN_TRIANGLE                   0u
#define GHCI_TESS_DOMAIN_QUAD                       1u
#define GHCI_TESS_DOMAIN_ISOLINE                    2u

#define GHCI_TESS_SPACING_EQUAL                     0u
#define GHCI_TESS_SPACING_FRACTIONAL_EVEN           1u
#define GHCI_TESS_SPACING_FRACTIONAL_ODD            2u

#define GHCI_TESS_WINDING_CCW                       0u
#define GHCI_TESS_WINDING_CW                        1u

#define GHCI_TESS_CP_STRIDE_WORDS(w)                (((uint32_t)(w) & 0x7Fu) << 18)
#define GHCI_TESS_PATCH_STRIDE_128B(s)              (((uint32_t)(s) & 0x7Fu) << 25)
#define GHCI_TESS_GET_CP_STRIDE_WORDS(t)            (((t) >> 18) & 0x7Fu)
#define GHCI_TESS_GET_PATCH_STRIDE_BYTES(t)         ((((t) >> 25) & 0x7Fu) * 128u)

#define GHCI_CULL_NONE                  0u
#define GHCI_CULL_FRONT                 1u
#define GHCI_CULL_BACK                  2u
#define GHCI_CULL_FRONT_AND_BACK        3u

#define GHCI_FRONT_CCW                  0u
#define GHCI_FRONT_CW                   1u

#define GHCI_POLYGON_FILL               0u
#define GHCI_POLYGON_LINE               1u
#define GHCI_POLYGON_POINT              2u

#define GHCI_COMPARE_NEVER              0u
#define GHCI_COMPARE_LESS               1u
#define GHCI_COMPARE_EQUAL              2u
#define GHCI_COMPARE_LEQUAL             3u
#define GHCI_COMPARE_GREATER            4u
#define GHCI_COMPARE_NEQUAL             5u
#define GHCI_COMPARE_GEQUAL             6u
#define GHCI_COMPARE_ALWAYS             7u

#define GHCI_LOGIC_OP_CLEAR             0u
#define GHCI_LOGIC_OP_AND               1u
#define GHCI_LOGIC_OP_AND_REVERSE       2u
#define GHCI_LOGIC_OP_COPY              3u
#define GHCI_LOGIC_OP_AND_INVERTED      4u
#define GHCI_LOGIC_OP_NO_OP             5u
#define GHCI_LOGIC_OP_XOR               6u
#define GHCI_LOGIC_OP_OR                7u
#define GHCI_LOGIC_OP_NOR               8u
#define GHCI_LOGIC_OP_EQUIV             9u
#define GHCI_LOGIC_OP_INVERT            10u
#define GHCI_LOGIC_OP_OR_REVERSE        11u
#define GHCI_LOGIC_OP_COPY_INVERTED     12u
#define GHCI_LOGIC_OP_OR_INVERTED       13u
#define GHCI_LOGIC_OP_NAND              14u
#define GHCI_LOGIC_OP_SET               15u

#define GHCI_STENCIL_OP_KEEP            0u
#define GHCI_STENCIL_OP_ZERO            1u
#define GHCI_STENCIL_OP_REPLACE         2u
#define GHCI_STENCIL_OP_INCR_CLAMP      3u
#define GHCI_STENCIL_OP_DECR_CLAMP      4u
#define GHCI_STENCIL_OP_INVERT          5u
#define GHCI_STENCIL_OP_INCR_WRAP       6u
#define GHCI_STENCIL_OP_DECR_WRAP       7u

#define GHCI_BLEND_OP_ADD               0u
#define GHCI_BLEND_OP_SUBTRACT          1u
#define GHCI_BLEND_OP_REVERSE_SUBTRACT  2u
#define GHCI_BLEND_OP_MIN               3u
#define GHCI_BLEND_OP_MAX               4u

#define GHCI_BLEND_FACTOR_ZERO                     0u
#define GHCI_BLEND_FACTOR_ONE                      1u
#define GHCI_BLEND_FACTOR_SRC_COLOR                2u
#define GHCI_BLEND_FACTOR_ONE_MINUS_SRC_COLOR      3u
#define GHCI_BLEND_FACTOR_DST_COLOR                4u
#define GHCI_BLEND_FACTOR_ONE_MINUS_DST_COLOR      5u
#define GHCI_BLEND_FACTOR_SRC_ALPHA                6u
#define GHCI_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA      7u
#define GHCI_BLEND_FACTOR_DST_ALPHA                8u
#define GHCI_BLEND_FACTOR_ONE_MINUS_DST_ALPHA      9u
#define GHCI_BLEND_FACTOR_CONSTANT_COLOR           10u
#define GHCI_BLEND_FACTOR_ONE_MINUS_CONSTANT_COLOR 11u
#define GHCI_BLEND_FACTOR_CONSTANT_ALPHA           12u
#define GHCI_BLEND_FACTOR_ONE_MINUS_CONSTANT_ALPHA 13u
#define GHCI_BLEND_FACTOR_SRC_ALPHA_SATURATE       14u
#define GHCI_BLEND_FACTOR_SRC1_COLOR               15u
#define GHCI_BLEND_FACTOR_ONE_MINUS_SRC1_COLOR     16u
#define GHCI_BLEND_FACTOR_SRC1_ALPHA               17u
#define GHCI_BLEND_FACTOR_ONE_MINUS_SRC1_ALPHA     18u

/*
 * Vertex Attribute High-Density Packing:
 * 128-byte PSO allocates 64 bytes (0x40 - 0x7F) for 16 vertex attributes (4 bytes each):
 *   [7:0]   format:        GhciFormat ID (0x00..0xFF)
 *   [11:8]  binding_index: Vertex buffer binding slot (0..15)
 *   [12]    input_rate:    0 = PER_VERTEX, 1 = PER_INSTANCE
 *   [31:13] offset:        Byte offset within vertex buffer (0..524287 bytes, up to 512 KiB)
 */
#define GHCI_VERTEX_INPUT_RATE_VERTEX   0u
#define GHCI_VERTEX_INPUT_RATE_INSTANCE 1u

#define GHCI_VERTEX_ATTR_PACK(fmt, binding, rate, offset) \
	(((uint32_t)(fmt) & 0xFFu) | \
	 (((uint32_t)(binding) & 0x0Fu) << 8) | \
	 (((uint32_t)(rate) & 0x01u) << 12) | \
	 (((uint32_t)(offset) & 0x7FFFFu) << 13))
#define GHCI_MAKE_VERTEX_ATTR(fmt, binding, rate, offset) \
	GHCI_VERTEX_ATTR_PACK(fmt, binding, rate, offset)

/*
 * ============================================================================
 * Shader Stage Interface & Register Conventions
 * ============================================================================
 */

/* Vertex Shader General Register Allocation ABI (§12.10.3 Consecutive Register Allocation) */
#define GHCI_VS_REG_ATTR_COMP(base, comp)   (((uint32_t)(base)) + ((uint32_t)(comp) & 3u))
#define GHCI_VS_REG_ATTR(base, comp)        GHCI_VS_REG_ATTR_COMP(base, comp)
#define GHCI_VS_REG_VERTEX_INDEX        60u     /* Vertex index (uint32) */
#define GHCI_VS_REG_INSTANCE_INDEX      61u     /* Instance index (uint32) */
#define GHCI_VS_REG_SCRATCH             62u     /* Compiler scratchpad */

/* Vertex & Geometry Shader Export Targets (exp rs2, target) */
#define GHCI_EXP_POS(c)                 (0x000u + ((uint32_t)(c) & 3u))
#define GHCI_EXP_POINT_SIZE             0x004u
#define GHCI_EXP_LAYER                  0x005u  /* Output layer index (layered render targets) */
#define GHCI_EXP_VIEWPORT_INDEX         0x006u  /* Output viewport index */
#define GHCI_EXP_PRIMITIVE_ID           0x007u  /* Output primitive ID (Geometry Shader) */
#define GHCI_EXP_VARYING(w)             (0x010u + ((uint32_t)(w) & 0x3Fu))
#define GHCI_EXP_GEOM_EMIT              0x200u  /* Emit primitive vertex / stream export */
#define GHCI_EXP_GEOM_CUT               0x201u  /* Terminate current primitive strip */

/* System Built-in Operands for Geometry and Tessellation Stages (§12.3, §12.10) */
/* Note: Primitive ID reuses GSI1 standard operand 113 (prim). */
/* Domain coordinate z (tess_w) is derived by compiler as (1.0 - u - v), saving operand slots. */
#define GHCI_SYS_OPERAND_INVID          122u    /* Invocation ID */
#define GHCI_SYS_OPERAND_PATCH_VTX_IN   123u    /* Input patch vertex count */
#define GHCI_SYS_OPERAND_TESS_COORD_U   124u    /* Tessellation domain coordinate u */
#define GHCI_SYS_OPERAND_TESS_COORD_V   125u    /* Tessellation domain coordinate v */
/* Operands 126..127 are reserved (read 0) for future system built-ins */

/* Fragment Shader Input Registers */
#define GHCI_FS_REG_BARY_B0             0u
#define GHCI_FS_REG_BARY_B1             1u
#define GHCI_FS_REG_BARY_B2             2u
#define GHCI_FS_REG_DEPTH               3u
#define GHCI_FS_REG_FRAGCOORD_X         4u
#define GHCI_FS_REG_FRAGCOORD_Y         5u
#define GHCI_FS_REG_SAMPLE_MASK_IN      6u
#define GHCI_FS_REG_CENTROID_B0         7u
#define GHCI_FS_REG_CENTROID_B1         8u
#define GHCI_FS_REG_CENTROID_B2         9u
#define GHCI_FS_REG_POINT_S             0u
#define GHCI_FS_REG_POINT_T             1u

/* Fragment Shader Export Targets (exp rs2, target) */
#define GHCI_EXP_COLOR(k, c)            (0x100u + 16u * ((uint32_t)(k) & 7u) + ((uint32_t)(c) & 3u))
#define GHCI_EXP_DEPTH                  0x104u
#define GHCI_EXP_SAMPLE_MASK            0x105u
#define GHCI_EXP_COLOR0_SRC1(c)         (0x108u + ((uint32_t)(c) & 3u))

#define GHCI_VERTEX_ATTR_FORMAT(a)     ((a) & 0xFFu)
#define GHCI_VERTEX_ATTR_BINDING(a)    (((a) >> 8) & 0x0Fu)
#define GHCI_VERTEX_ATTR_RATE(a)       (((a) >> 12) & 0x01u)
#define GHCI_VERTEX_ATTR_OFFSET(a)     (((a) >> 13) & 0x7FFFFu)

typedef struct GhciVertexAttribute {
	uint32_t packed_attr; /* [7:0] format, [11:8] binding, [12] input_rate, [31:13] offset */
} GhciVertexAttribute;

typedef struct GhciPipelineState {
	/* 0x00: Shader Stages (64-bit GPU virtual addresses) */
	uint64_t vs_code_va;            /* dw0-1: Vertex Shader instruction base */
	uint64_t fs_code_va;            /* dw2-3: Fragment Shader instruction base */
	uint64_t cs_code_va;            /* dw4-5: Compute Shader instruction base */
	uint64_t ms_code_va;            /* dw6-7: Mesh Shader instruction base (standalone Task shaders unsupported in GHCI 1.0) */

	/* 0x20: Pipeline Creation Flags & Rasterizer State */
	uint32_t flags;                 /* dw8: [2:0] topology, [3] prim restart, [4] depth clamp, [5] logic op enable, [9:6] logic op opcode, [10] alpha to coverage, [11] sample shading, [15:12] sample mask, [16] has_ext_stages */
	uint32_t raster_state;          /* dw9: [1:0] cull mode, [2] front face CW, [4:3] polygon mode, [5] depth bias enable, [13:6] line width */
	uint32_t depth_stencil_state;   /* dw10: [0] depth test, [1] depth write, [4:2] depth op, [5] stencil test, [8:6] front fail op, [11:9] front pass op, [14:12] front depth fail op, [17:15] front compare op, [20:18] back fail op, [23:21] back pass op, [26:24] back depth fail op, [29:27] back compare op, [30] separate back stencil enable */
	uint32_t blend_state;           /* dw11: Color blend factors & ops */
	uint32_t vertex_strides;        /* dw12: Default packed strides for bindings 0..3 (used when CMD_BIND_VERTEX_BUFFERS stride is GHCI_STRIDE_FROM_PSO) */
	uint32_t shader_resource_limits;/* dw13: [7:0] used_regs_vs (1..63), [15:8] used_regs_fs (1..63), [23:16] used_regs_cs/ms (1..63), [31:24] varying_count (0..16) */
	uint32_t compute_local_size;    /* dw14: [9:0] local_size_x, [19:10] local_size_y, [29:20] local_size_z */
	uint32_t compute_lds_and_flags; /* dw15: [15:0] lds_bytes (0..16384), [16] fs_centroid, [17] fs_depth_export, [18] fs_discard */

	/* 0x40: Vertex Attributes Descriptor (64 bytes: 16 attributes x 4 bytes) */
	uint32_t attributes[16];        /* dw16-31: 16 packed vertex attributes */
} GhciPipelineState;

/*
 * ============================================================================
 * Extended Pipeline State Object (GhciPipelineStateExt) - 256 Bytes
 * Active when GhciPipelineState.flags[16] (GHCI_PSO_FLAG_HAS_EXT_STAGES) == 1.
 * Supports Tessellation (TCS/TES) and Geometry Shader (GS) pipeline stages.
 * Alignment: 64-byte aligned in GPU virtual address space.
 * ============================================================================
 */
#define GHCI_PSO_FLAG_HAS_EXT_STAGES    (1u << 16) /* 1 = 256-byte GhciPipelineStateExt */

typedef struct GhciPipelineStateExt {
	/* 0x00..0x7F: Core Pipeline State (128 Bytes, identical to GhciPipelineState) */
	GhciPipelineState core;

	/* 0x80: Extended Shader Stages (64-bit GPU virtual addresses) */
	uint64_t tcs_code_va;            /* dw32-33: Tessellation Control Shader instruction base */
	uint64_t tes_code_va;            /* dw34-35: Tessellation Evaluation Shader instruction base */
	uint64_t gs_code_va;             /* dw36-37: Geometry Shader instruction base */

	/* 0x98: Tessellation and Geometry Shader Pipeline State */
	uint32_t tess_state;             /* dw38: [5:0] input_patch_control_points (1..32), [11:6] output_patch_control_points (1..32), [13:12] domain (0: Tri, 1: Quad, 2: Iso), [15:14] spacing, [16] winding (0: CCW, 1: CW), [17] point_mode, [24:18] cp_stride_words (0..127 words per CP), [31:25] patch_stride_128b (1..127 x 128B patch LDS size; requires 0x220 + output_points*cp_stride_words*4 <= 16256) */
	uint32_t gs_state;               /* dw39: [3:0] input_topology (0..9), [6:4] output_topology (0: Points, 1: LineStrip, 2: TriangleStrip), [15:7] max_vertices (1..256), [21:16] invocations (1..32), [23:22] stream_count (0..3 -> 1..4 streams, reserved), [30:24] output_stride_words (1..127 words per output vertex), [31] reserved */
	uint32_t shader_resource_limits_ext; /* dw40: [7:0] used_regs_tcs (1..63), [15:8] used_regs_tes (1..63), [23:16] used_regs_gs (1..63), [31:24] reserved */

	/* 0xA4: Geometry Shader Spill Memory Buffer (For Amplification Exceeding LDS) */
	uint32_t geom_spill_va_lo;       /* dw41: 64-bit GPU VA [31:0] of spill ring buffer (64B aligned; 0 = LDS only) */
	uint32_t geom_spill_va_hi;       /* dw42: 64-bit GPU VA [63:32] of spill ring buffer */
	uint32_t geom_spill_size_bytes;  /* dw43: Size in bytes of spill ring buffer */
	uint32_t geom_spill_stride_bytes;/* dw44: Maximum per-invocation spill slice size */

	/* 0xB4..0xFF: Reserved for Future Extensions (76 Bytes / 19 Dwords) */
	uint32_t reserved_ext[19];       /* dw45-63: Must be 0 */
} GhciPipelineStateExt;

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(GhciPipelineStateExt) == 256, "GhciPipelineStateExt must be 256 bytes");
_Static_assert(offsetof(GhciPipelineStateExt, geom_spill_va_lo) == 0xA4, "geom_spill_va_lo must be at 0xA4");
_Static_assert(offsetof(GhciPipelineStateExt, reserved_ext) == 0xB4, "reserved_ext must be at 0xB4");
#endif

/*
 * ============================================================================
 * In-Memory Resource Descriptors
 * ============================================================================
 */

/* Texture Descriptor Dimensions and Flags (§8.3) */
#define GHCI_TEX_DIM_1D                 0u
#define GHCI_TEX_DIM_2D                 1u
#define GHCI_TEX_DIM_3D                 2u
#define GHCI_TEX_DIM_CUBE               3u

#define GHCI_TEX_FLAG_TILED             (1u << 0) /* 1 = Optimal tiled, 0 = Linear */
#define GHCI_TEX_FLAG_STENCIL_ASPECT    (1u << 2) /* 1 = Sample stencil aspect of depth-stencil format */
#define GHCI_TEX_FLAG_ROW_ALIGN_SHIFT   3u        /* [4:3] Linear row alignment log2 (0=packed/64B rule) */
#define GHCI_TEX_FLAG_ROW_ALIGN_MASK    (0x3u << 3)
#define GHCI_TEX_FLAG_ROW_ALIGN_LOG2(x) (((uint16_t)(x) & 0x3u) << 3)
#define GHCI_TEX_FLAG_ARRAY             (1u << 5) /* 1 = Arrayed (1D/2D/Cube); 3D with ARRAY=1 is INVALID_OP */

/* Texture Descriptor (32 Bytes) */
typedef struct GhciTextureDescriptor {
	uint64_t base_address;          /* 0x00: GPU virtual address of level 0 texels (64-bit GPU VA) */
	uint16_t width;                 /* 0x08: Texel width (1..MAX_TEX_EXTENT) */
	uint16_t height;                /* 0x0A: Texel height (1..MAX_TEX_EXTENT; 1 for 1D) */
	uint16_t depth;                 /* 0x0C: 1D/2D ARRAY=0: 1; ARRAY=1: layers; 3D: depth; Cube: 6 (ARRAY=0) or 6*cubes (ARRAY=1) */
	uint8_t  format;                /* 0x0E: GhciFormat ID (encoding sRGB/UNORM/INT/FLOAT directly) */
	uint8_t  mip_levels;            /* 0x0F: Number of mip levels (1..Word27[3:0] MAX_MIP_LEVELS) */
	uint32_t row_pitch_bytes;       /* 0x10: Level 0 row pitch in bytes */
	uint32_t slice_pitch_bytes;     /* 0x14: 2D/Cube array layer or 3D slice pitch in bytes */
	uint8_t  sample_count;          /* 0x18: MSAA sample count (1, 2, 4) */
	uint8_t  dimension;             /* 0x19: 0=1D, 1=2D, 2=3D, 3=Cube (GHCI_TEX_DIM_*) */
	uint16_t flags;                 /* 0x1A: [0]=TILED, [2]=STENCIL_ASPECT, [4:3]=ROW_ALIGN_LOG2, [5]=ARRAY (no SRGB bit) */
	uint32_t component_swizzle;     /* 0x1C: [2:0] R, [5:3] G, [8:6] B, [11:9] A, [31:12] reserved (0) */
} GhciTextureDescriptor;

/* Sampler Descriptor (16 Bytes) */
typedef struct GhciSamplerDescriptor {
	uint8_t  min_filter;            /* 0x00: 0=Nearest, 1=Linear */
	uint8_t  mag_filter;            /* 0x01: 0=Nearest, 1=Linear */
	uint8_t  mipmap_mode;           /* 0x02: 0=Nearest, 1=Linear */
	uint8_t  address_mode_u;        /* 0x03: 0=Repeat, 1=Mirrored, 2=ClampToEdge, 3=ClampBorder, 4=MirrorClampToEdge */
	uint8_t  address_mode_v;        /* 0x04: Address mode V */
	uint8_t  address_mode_w;        /* 0x05: Address mode W */
	uint8_t  compare_enable;        /* 0x06: 1=Depth compare active */
	uint8_t  compare_op;            /* 0x07: 0=NEVER, 1=LESS, 2=EQUAL, 3=LEQUAL, 4=GREATER, 5=NOTEQUAL, 6=GEQUAL, 7=ALWAYS */
	int16_t  lod_bias_fx8;          /* 0x08: Fixed-point 8.8 LOD bias */
	uint8_t  min_lod_fx4;           /* 0x0A: Fixed-point 4.4 min LOD */
	uint8_t  max_lod_fx4;           /* 0x0B: Fixed-point 4.4 max LOD */
	uint8_t  max_anisotropy;        /* 0x0C: Max anisotropy (1..16) */
	uint8_t  border_color_type;     /* 0x0D: 0=TransBlack, 1=OpaqueBlack, 2=OpaqueWhite, 3=Custom */
	uint8_t  border_color_idx;      /* 0x0E: Custom 128-bit border color table index (0..15) */
	uint8_t  unnormalized_coords;   /* 0x0F: [0] 0=Normalized [0,1], 1=Unnormalized [0,dim]; [7:1] reserved */
} GhciSamplerDescriptor;

/*
 * ============================================================================
 * Structured Command Packet Binary Layouts
 * ============================================================================
 */

/* CMD_BIND_PIPELINE (0x20): 3 dwords */
typedef struct GhciCmdBindPipeline {
	uint32_t header;                /* GHCI_CMD_BIND_PIPELINE, size = 3 */
	uint32_t pso_gpu_va_lo;
	uint32_t pso_gpu_va_hi;
} GhciCmdBindPipeline;

/* CMD_BIND_VERTEX_BUFFERS (0x21): 2 + 4 * binding_count dwords */
typedef struct GhciVertexBufferBinding {
	uint32_t buffer_va_lo;          /* 64-bit GPU VA [31:0] */
	uint32_t buffer_va_hi;          /* 64-bit GPU VA [63:32] */
	uint32_t size_bytes;            /* Buffer size in bytes */
	uint32_t stride_bytes;          /* 0..4095, or GHCI_STRIDE_FROM_PSO (0xFFFFFFFF) for bindings 0..3 */
} GhciVertexBufferBinding;

typedef struct GhciCmdBindVertexBuffers {
	uint32_t header;                /* GHCI_CMD_BIND_VERTEX_BUFFERS, dwords = 2 + 4 * binding_count */
	uint32_t binding_range;         /* [15:0] first_binding, [31:16] binding_count */
	/* Followed by binding_count GhciVertexBufferBinding entries */
} GhciCmdBindVertexBuffers;

/* CMD_BIND_INDEX_BUFFER (0x22): 4 dwords */
typedef struct GhciCmdBindIndexBuffer {
	uint32_t header;                /* GHCI_CMD_BIND_INDEX_BUFFER, size = 4 */
	uint32_t buffer_va_lo;
	uint32_t buffer_va_hi;
	uint16_t index_type;            /* 0 = UINT16, 1 = UINT32 */
	uint16_t reserved;
} GhciCmdBindIndexBuffer;

/* CMD_BIND_DESCRIPTOR_TABLE (0x23): 4 dwords */
#define GHCI_MAX_DESCRIPTOR_SETS        8u
#define GHCI_BIND_DESC_FLAG_BIND_POINT  (1u << 0) /* 0 = Graphics, 1 = Compute */
#define GHCI_BIND_DESC_FLAG_INVAL_CACHE (1u << 1) /* 1 = Invalidate TU descriptor cache before subsequent draws/dispatches */
#define GHCI_BIND_DESC_FLAG_TABLE_KIND  (1u << 2) /* 0 = Texture table (32B entries), 1 = Sampler table (16B entries) */

typedef struct GhciCmdBindDescriptorTable {
	uint32_t header;                /* GHCI_CMD_BIND_DESCRIPTOR_TABLE, dwords = 4, flags = GHCI_BIND_DESC_FLAG_* */
	uint32_t table_va_lo;           /* 64-bit session GPU VA [31:0] (32B aligned if TABLE_KIND==0, 16B if 1; 0 unbinds) */
	uint32_t table_va_hi;           /* 64-bit session GPU VA [63:32] */
	uint16_t set_index;             /* Descriptor set binding slot (0..7) */
	uint16_t table_size_16b;        /* Table byte length divided by 16 (0 when unbinding) */
} GhciCmdBindDescriptorTable;

/* CMD_SET_VIEWPORT (0x24): 7 dwords */
typedef struct GhciCmdSetViewport {
	uint32_t header;                /* GHCI_CMD_SET_VIEWPORT, size = 7 */
	float    x;
	float    y;
	float    width;
	float    height;
	float    min_depth;
	float    max_depth;
} GhciCmdSetViewport;

/* CMD_SET_SCISSOR (0x25): 5 dwords */
typedef struct GhciCmdSetScissor {
	uint32_t header;                /* GHCI_CMD_SET_SCISSOR, size = 5 */
	int32_t  x;
	int32_t  y;
	uint32_t width;
	uint32_t height;
} GhciCmdSetScissor;

/* CMD_SET_DYNAMIC_STATE (0x26): 6 dwords */
#define GHCI_DYNAMIC_STATE_DEPTH_BIAS         0x01u
#define GHCI_DYNAMIC_STATE_BLEND_CONSTANTS    0x02u
#define GHCI_DYNAMIC_STATE_STENCIL_PARAMS     0x03u
#define GHCI_DYNAMIC_STATE_LINE_WIDTH         0x04u
#define GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_0 0x07u
#define GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_1 0x08u
#define GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_2 0x09u
#define GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_3 0x0Au
#define GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_4 0x0Bu
#define GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_5 0x0Cu
#define GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_6 0x0Du
#define GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_7 0x0Eu
#define GHCI_DYNAMIC_STATE_BORDER_COLOR_TABLE 0x10u

#define GHCI_STRIDE_FROM_PSO                 0xFFFFFFFFu

typedef struct GhciCmdSetDynamicState {
	uint32_t header;                /* GHCI_CMD_SET_DYNAMIC_STATE, size = 6 */
	uint32_t state_id;              /* GHCI_DYNAMIC_STATE_* */
	union {
		struct {
			float    constant_factor;
			float    slope_factor;
			float    clamp;
			uint32_t reserved;
		} depth_bias;
		struct {
			float    rgba[4];
		} blend_constants;
		struct {
			uint32_t front;         /* [7:0] compare_mask, [15:8] write_mask, [23:16] ref */
			uint32_t back;          /* [7:0] compare_mask, [15:8] write_mask, [23:16] ref */
			uint32_t reserved[2];
		} stencil_params;
		struct {
			float    line_width;
			uint32_t reserved[3];
		} line_width;
		struct {
			uint32_t blend_state;   /* Matches PSO dw11 format */
			uint32_t reserved[3];
		} blend_attachment;
		struct {
			uint32_t table_va_lo;   /* 64-bit GPU virtual address [31:0] */
			uint32_t table_va_hi;   /* 64-bit GPU virtual address [63:32] */
			uint32_t reserved[2];
		} border_color_table;
		uint32_t raw_payload[4];
	} data;
} GhciCmdSetDynamicState;

/* CMD_DRAW (0x27): 5 dwords */
typedef struct GhciCmdDraw {
	uint32_t header;                /* GHCI_CMD_DRAW, size = 5 */
	uint32_t vertex_count;
	uint32_t instance_count;
	uint32_t first_vertex;
	uint32_t first_instance;
} GhciCmdDraw;

/* CMD_DRAW_INDEXED (0x28): 6 dwords */
typedef struct GhciCmdDrawIndexed {
	uint32_t header;                /* GHCI_CMD_DRAW_INDEXED, size = 6 */
	uint32_t index_count;
	uint32_t instance_count;
	uint32_t first_index;
	int32_t  vertex_offset;
	uint32_t first_instance;
} GhciCmdDrawIndexed;

/* CMD_DRAW_INDIRECT (0x29): 7 dwords (normal) or 8 dwords (count buffer, header.flags[1] = 1) */
#define GHCI_DRAW_INDIRECT_HDR_FLAG_INDEXED      (1u << 0) /* Packet header.flags[0]: 1 = Indexed indirect arguments */
#define GHCI_DRAW_INDIRECT_HDR_FLAG_COUNT_BUFFER (1u << 1) /* Packet header.flags[1]: 1 = 8-dword form reading count from count_buffer_va */

typedef struct GhciCmdDrawIndirect {
	uint32_t header;                /* GHCI_CMD_DRAW_INDIRECT, size = 7, flags = 0 or INDEXED */
	uint32_t buffer_va_lo;          /* GPU virtual address of draw args [31:0] */
	uint32_t buffer_va_hi;          /* GPU virtual address of draw args [63:32] */
	uint32_t offset_bytes;          /* Byte offset inside buffer */
	uint32_t draw_count;            /* Direct draw count */
	uint32_t stride_bytes;          /* Stride in bytes between draw arguments */
	uint32_t reserved;              /* Must be 0 */
} GhciCmdDrawIndirect;

typedef struct GhciCmdDrawIndirectCount {
	uint32_t header;                /* GHCI_CMD_DRAW_INDIRECT, size = 8, flags |= GHCI_DRAW_INDIRECT_HDR_FLAG_COUNT_BUFFER */
	uint32_t buffer_va_lo;          /* GPU virtual address of draw args [31:0] */
	uint32_t buffer_va_hi;          /* GPU virtual address of draw args [63:32] */
	uint32_t offset_bytes;          /* Byte offset inside buffer */
	uint32_t max_draw_count;        /* Maximum draw count cap */
	uint32_t stride_bytes;          /* Stride in bytes between draw arguments */
	uint32_t count_buffer_va_lo;    /* GPU virtual address of draw count uint32 [31:0] */
	uint32_t count_buffer_va_hi;    /* GPU virtual address of draw count uint32 [63:32] */
} GhciCmdDrawIndirectCount;

/* CMD_DRAW_MESH_TASKS (0x2A): 4 dwords */
typedef struct GhciCmdDrawMeshTasks {
	uint32_t header;                /* GHCI_CMD_DRAW_MESH_TASKS, size = 4 */
	uint32_t group_count_x;
	uint32_t group_count_y;
	uint32_t group_count_z;
} GhciCmdDrawMeshTasks;

/* CMD_DISPATCH (0x30): 4 dwords */
typedef struct GhciCmdDispatch {
	uint32_t header;                /* GHCI_CMD_DISPATCH, size = 4 */
	uint32_t group_count_x;
	uint32_t group_count_y;
	uint32_t group_count_z;
} GhciCmdDispatch;

/* CMD_DISPATCH_INDIRECT (0x2E): 6 dwords */
typedef struct GhciCmdDispatchIndirect {
	uint32_t header;                /* GHCI_CMD_DISPATCH_INDIRECT, dwords = 6 */
	uint32_t buffer_va_lo;          /* GPU VA of { uint32_t x, y, z; } [31:0] */
	uint32_t buffer_va_hi;          /* GPU VA [63:32] */
	uint32_t offset_bytes;          /* Byte offset into buffer (4-byte aligned) */
	uint32_t reserved0;             /* Must be 0 */
	uint32_t reserved1;             /* Must be 0 */
} GhciCmdDispatchIndirect;

/* CMD_BARRIER (0x31): 4 dwords */
#define GHCI_STAGE_VF                   (1u << 0)
#define GHCI_STAGE_VS                   (1u << 1)
#define GHCI_STAGE_FS                   (1u << 2)
#define GHCI_STAGE_CS                   (1u << 3)
#define GHCI_STAGE_ROP                  (1u << 4)
#define GHCI_STAGE_BLT                  (1u << 5)
#define GHCI_STAGE_TCS                  (1u << 6)
#define GHCI_STAGE_TES                  (1u << 7)
#define GHCI_STAGE_GS                   (1u << 8)
#define GHCI_STAGE_TS                   (1u << 9)  /* Reserved (0 in GHCI 1.0) */
#define GHCI_STAGE_MS                   (1u << 10)

#define GHCI_BARRIER_FLAG_WAIT_IDLE        (1u << 0)
#define GHCI_BARRIER_FLAG_INVAL_ICACHE     (1u << 1)
#define GHCI_BARRIER_FLAG_INVAL_TEX        (1u << 2)
#define GHCI_BARRIER_FLAG_FLUSH_L1_DATA    (1u << 3)
#define GHCI_BARRIER_FLAG_INVAL_L1_DATA    (1u << 4)
#define GHCI_BARRIER_FLAG_INVAL_DESCRIPTOR (1u << 5)
#define GHCI_BARRIER_FLAG_FLUSH_L2         (1u << 6)
#define GHCI_BARRIER_FLAG_INVAL_L2         (1u << 7) /* GHCI 1.1 */

/* GHCI 1.1 PSO dw15 fragment flags, descriptor flags, viewport & dynamic state IDs */
#define GHCI_PSO_FLAG_FS_SIDE_EFFECTS           (1u << 19)
#define GHCI_PSO_FLAG_FS_FORCE_EARLY_TESTS      (1u << 20)
/* The fragment program does not read these registers (CAP_FS_INPUT_SKIP) */
#define GHCI_PSO_FLAG_FS_NO_BARYCENTRICS        (1u << 21) /* r0..r2 */
#define GHCI_PSO_FLAG_FS_NO_DEPTH_IN            (1u << 22) /* r3 */
#define GHCI_PSO_FLAG_FS_NO_FRAG_COORD          (1u << 23) /* r4, r5 */
#define GHCI_PSO_FLAG_FS_NO_SAMPLE_MASK_IN      (1u << 24) /* r6 */

#define GHCI_TEX_FLAG_TEXEL_BUFFER              (1u << 6)
#define GHCI_TEX_FLAG_ROW_ALIGN_64B             (1u << 7)

#define GHCI_SAMP_FLAG_UNNORM                   (1u << 0)
#define GHCI_SAMP_REDUCTION_SHIFT               1u
#define GHCI_SAMP_REDUCTION_AVG                 0u
#define GHCI_SAMP_REDUCTION_MIN                 1u
#define GHCI_SAMP_REDUCTION_MAX                 2u
#define GHCI_SAMP_FLAG_YCBCR_ENABLE             (1u << 3)
#define GHCI_SAMP_YCBCR_IDX_SHIFT               4u

#define GHCI_BUF_FLAG_INLINE_CONST              (1u << 2)

#define GHCI_LOAD_CONST_FLAG_INLINE_UBO         (1u << 0)
#define GHCI_VP_FLAG_SET_COUNT                  (1u << 8)
#define GHCI_VP_HDR_FLAGS(first, count, set_cnt) \
	(((uint16_t)(first) & 0xFu) | \
	 ((((uint16_t)((count) - 1u)) & 0xFu) << 4) | \
	 ((set_cnt) ? (1u << 8) : 0u))

#define GHCI_DYNAMIC_STATE_DEPTH_BOUNDS         0x05u
#define GHCI_DYNAMIC_STATE_RASTER_EXT           0x11u
#define GHCI_DYNAMIC_STATE_PRIMITIVE_EXT        0x12u
#define GHCI_DYNAMIC_STATE_DEPTH_EXT            0x13u
#define GHCI_DYNAMIC_STATE_STENCIL_EXT          0x14u
#define GHCI_DYNAMIC_STATE_VERTEX_STRIDE        0x15u
#define GHCI_DYNAMIC_STATE_VIEWPORT_SCISSOR_CNT 0x16u
#define GHCI_DYNAMIC_STATE_YCBCR_TABLE          0x17u

/* CMD_DISPATCH_BASE (0x2F, GHCI 1.1): 7 dwords (28 bytes) */
typedef struct GhciCmdDispatchBase {
	uint32_t header;                /* GHCI_CMD_DISPATCH_BASE, dwords = 7 */
	uint32_t base_group_x;
	uint32_t base_group_y;
	uint32_t base_group_z;
	uint32_t group_count_x;
	uint32_t group_count_y;
	uint32_t group_count_z;
} GhciCmdDispatchBase;

/* CMD_BARRIER2 (0x38, GHCI 1.1 CAP_SYNC2): 10 dwords (40 bytes) */
#define GHCI_BARRIER2_FLAG_AUTO_CACHE_OPS       (1u << 7)
#define GHCI_BARRIER2_FLAG_INVAL_L2             (1u << 8)

#define GHCI_STAGE2_VF                          (1ull << 0)
#define GHCI_STAGE2_VS                          (1ull << 1)
#define GHCI_STAGE2_FS                          (1ull << 2)
#define GHCI_STAGE2_CS                          (1ull << 3)
#define GHCI_STAGE2_ROP                         (1ull << 4)
#define GHCI_STAGE2_BLT                         (1ull << 5)
#define GHCI_STAGE2_TCS                         (1ull << 6)
#define GHCI_STAGE2_TES                         (1ull << 7)
#define GHCI_STAGE2_GS                          (1ull << 8)
#define GHCI_STAGE2_RESERVED_BIT9               (1ull << 9)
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

typedef struct GhciCmdBarrier2 {
	uint32_t header;                /* GHCI_CMD_BARRIER2, dwords = 10 */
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

/* Y'CbCr Conversion Descriptor (64 bytes, 64-byte aligned, GHCI 1.1) */
typedef struct GhciYcbcrConversionDesc {
	uint8_t  ycbcr_model;
	uint8_t  ycbcr_range;
	uint8_t  x_chroma_offset;
	uint8_t  y_chroma_offset;
	uint8_t  chroma_filter;
	uint8_t  force_explicit_reconstruction;
	uint16_t reserved0;
	uint32_t plane1_offset_bytes;
	uint32_t plane2_offset_bytes;
	uint64_t plane1_va;
	uint64_t plane2_va;
	uint32_t chroma_row_pitch_bytes;
	uint32_t components;
	uint32_t reserved1[6];
} GhciYcbcrConversionDesc;

typedef struct GhciCmdBarrier {
	uint32_t header;                /* GHCI_CMD_BARRIER, size = 4 */
	uint32_t src_stage_mask;
	uint32_t dst_stage_mask;
	uint32_t flags;                 /* GHCI_BARRIER_FLAG_* */
} GhciCmdBarrier;

/* CMD_EXECUTE_COMMANDS (0x32): 4 dwords (UMA Secondary Buffer Fetch) */
typedef struct GhciCmdExecuteCommands {
	uint32_t header;                /* GHCI_CMD_EXECUTE_COMMANDS, size = 4 */
	uint32_t secondary_ring_va_lo;
	uint32_t secondary_ring_va_hi;
	uint32_t command_dwords;
} GhciCmdExecuteCommands;

/* CMD_FENCE (0x33): 6 dwords (24 bytes) */
#define GHCI_FENCE_FLAG_IRQ             (1u << 0)
#define GHCI_FENCE_FLAG_MEM_WRITE       (1u << 1)
#define GHCI_FENCE_FLAG_HOST_FLUSH      (1u << 2)

typedef struct GhciCmdFence {
	uint32_t header;                /* GHCI_CMD_FENCE, size = 6 */
	uint32_t fence_addr_lo;         /* 64-bit host DMA address or local DRAM PA [31:0] */
	uint32_t fence_addr_hi;         /* 64-bit host DMA address or local DRAM PA [63:32] */
	uint32_t fence_seq_lo;          /* 64-bit fence sequence value [31:0] */
	uint32_t fence_seq_hi;          /* 64-bit fence sequence value [63:32] */
	uint32_t flags;                 /* GHCI_FENCE_FLAG_* */
} GhciCmdFence;

/* CMD_BEGIN_QUERY (0x36) / CMD_END_QUERY (0x37): 4 dwords */
typedef struct GhciCmdQuery {
	uint32_t header;                /* GHCI_CMD_BEGIN_QUERY / END_QUERY, size = 4 */
	uint32_t query_pool_va_lo;      /* 64-bit session GPU VA [31:0] */
	uint32_t query_pool_va_hi;      /* 64-bit session GPU VA [63:32] */
	uint32_t query_index_and_flags; /* [23:0] query_index, [24] PRECISE, [25] AVAILABILITY */
} GhciCmdQuery;

/* CMD_WRITE_MEM (0x3C): 5 dwords (20 bytes) */
#define GHCI_WRITE_MEM_STAGE_MASK        0x3u
#define GHCI_WRITE_MEM_STAGE_TOP         0u
#define GHCI_WRITE_MEM_STAGE_BOTTOM      1u
#define GHCI_WRITE_MEM_FLAG_64           (1u << 2)
#define GHCI_WRITE_MEM_FLAG_FLUSH_CACHES (1u << 3)

typedef struct GhciCmdWriteMem {
	uint32_t header;                /* opcode: GHCI_CMD_WRITE_MEM, dwords: 5, flags */
	uint32_t dst_va_lo;             /* 64-bit session GPU VA [31:0] (4B/8B aligned) */
	uint32_t dst_va_hi;             /* 64-bit session GPU VA [63:32] */
	uint32_t value_lo;              /* 32-bit value, or low 32 bits if WRITE_64 */
	uint32_t value_hi;              /* High 32 bits if WRITE_64 (ignored when WRITE_64 == 0) */
} GhciCmdWriteMem;

/*
 * ============================================================================
 * Virtual Memory, MMU Bringup & Fault Log Commands (0x10..0x18)
 * ============================================================================
 */
#define GHCI_VM_FLAG_READ       (1u << 0)
#define GHCI_VM_FLAG_WRITE      (1u << 1)
#define GHCI_VM_FLAG_EXEC       (1u << 2)
#define GHCI_VM_FLAG_COHERENT   (1u << 3)
#define GHCI_VM_FLAG_WC         (1u << 4)
#define GHCI_VM_FLAG_PROTECTED  (1u << 5) /* GHCI 1.1 CAP_PROTECTED_MEMORY; target memory determined by phys (§11.3) */
#define GHCI_SESSION_FLAG_PROTECTED (1u << 0) /* GHCI 1.1 CMD_SESSION_OPEN.flags[0] */

/* GhciVmPtMemInfo (64 bytes, 64-byte aligned, output of CMD_VM_QUERY_PT_MEM) */
typedef struct GhciVmPtMemInfo {
	uint32_t struct_bytes;          /* 0x00: 64 */
	uint32_t reserved0;             /* 0x04: 0 */
	uint32_t init_pt_bytes;         /* 0x08: Required bytes for initial session page table */
	uint32_t init_pt_align;         /* 0x0C: Required alignment (power of 2) for initial page table */
	uint32_t table_page_bytes;      /* 0x10: Bytes per intermediate page table unit */
	uint32_t table_page_align;      /* 0x14: Required alignment (power of 2) per intermediate unit */
	uint32_t reserved1;             /* 0x18: 0 */
	uint32_t reserved2;             /* 0x1C: 0 */
	uint32_t reserved[8];           /* 0x20..0x3F: 0 */
} GhciVmPtMemInfo;

/* CMD_VM_QUERY_PT_MEM (0x17): 5 dwords (20 bytes, primary ring only) */
typedef struct GhciCmdVmQueryPtMem {
	uint32_t header;                /* opcode: GHCI_CMD_VM_QUERY_PT_MEM, dwords: 5, flags: 0 */
	uint32_t dst_pa_lo;             /* Destination GhciVmPtMemInfo PA / IOVA [31:0] (64B aligned) */
	uint32_t dst_pa_hi;             /* Destination GhciVmPtMemInfo PA / IOVA [63:32] */
	uint32_t dst_bytes;             /* Buffer length (>= 64 and multiple of 64) */
	uint32_t reserved;              /* 0 */
} GhciCmdVmQueryPtMem;

/* CMD_MMU_ENABLE (0x18): 6 dwords (24 bytes, primary ring only) */
typedef struct GhciCmdMmuEnable {
	uint32_t header;                /* opcode: GHCI_CMD_MMU_ENABLE, dwords: 6, flags: 0 */
	uint32_t flags;                 /* Reserved (0) */
	uint32_t init_pt_pa_lo;         /* Session 0 initial PT PA [31:0] (init_pt_align aligned) */
	uint32_t init_pt_pa_hi;         /* Session 0 initial PT PA [63:32] */
	uint32_t init_pt_bytes;         /* Allocated bytes (>= info.init_pt_bytes) */
	uint32_t reserved;              /* 0 */
} GhciCmdMmuEnable;

/* GhciVmMapComp.status values */
#define GHCI_VM_MAP_OK              0u
#define GHCI_VM_MAP_NEED_PT_MEM     1u
#define GHCI_VM_MAP_COLLISION       2u
#define GHCI_VM_MAP_INVALID_SESSION 3u
#define GHCI_VM_MAP_NO_GRANT           4u /* CAP_PROT: no free PROT grant entry for a READ-only shared map */
#define GHCI_VM_MAP_STATUS_NO_GRANT    GHCI_VM_MAP_NO_GRANT
#define GHCI_VM_MAP_PROTECTED_MISMATCH 5u /* GHCI 1.1: PA/PROT PROTECTED state mismatch without faulting */

/* GhciVmMapComp (32 bytes, 32-byte aligned, written by CMD_VM_MAP) */
typedef struct GhciVmMapComp {
	uint32_t status;                /* 0=OK, 1=NEED_PT_MEM, 2=COLLISION, 3=INVALID_SESSION, 4=NO_GRANT, 5=PROTECTED_MISMATCH */
	uint32_t used_bytes;            /* Bytes consumed from pt_mem (0 if none needed, error, or CAP_MMU == 0) */
	uint32_t required_bytes;        /* Minimum bytes needed when status == NEED_PT_MEM, else 0 */
	uint32_t required_align;        /* Required alignment when status == NEED_PT_MEM, else 0 */
	uint32_t reserved[4];           /* 0 */
} GhciVmMapComp;

/*
 * Session IDs (ghci.md 1.3, 11.6): 16 bits in every packet's session_id
 * dword ([31:16] reserved 0).  0x0000 is Session 0 (firmware and kernel),
 * 0x0001..0xFFFE are client sessions named by the driver (at most
 * MAX_SESSIONS open at once, CMD_QUERY_CAPS Word 14), and 0xFFFF selects
 * all sessions in CMD_VM_MAP / CMD_VM_UNMAP only.
 */
#define GHCI_SESSION_KERNEL         0x0000u
#define GHCI_SESSION_ALL            0xFFFFu
#define GHCI_SESSION_CLIENT_MIN     0x0001u
#define GHCI_SESSION_CLIENT_MAX     0xFFFEu
#define GHCI_SESSION_ID_MASK        0xFFFFu

/* CMD_VM_MAP (0x10): 16 dwords (64 bytes, primary ring only).
 * CAP_MMU == 1: maps into one session's (or, with GHCI_SESSION_ALL, every
 * session's) page table.  CAP_MMU == 0: gpu_va must equal phys, pt_mem_* must
 * be 0, flags only READ or READ|WRITE; with CAP_PROT == 1 it records PROT
 * ownership (READ-only map of another session's range uses a grant;
 * GHCI_SESSION_ALL READ-only makes the range PUBLIC); with CAP_PROT == 0 only
 * GHCI_SESSION_ALL with READ|WRITE is accepted (no-op). */
typedef struct GhciCmdVmMap {
	uint32_t header;                /* opcode: GHCI_CMD_VM_MAP, dwords: 16, flags: 0 */
	uint32_t session_id;            /* [15:0] 0x0000..0xFFFE, or 0xFFFF = all sessions; [31:16] reserved (0) */
	uint32_t flags;                 /* [5:0] GHCI_VM_FLAG_*, [31:6] reserved (0) */
	uint32_t reserved0;             /* 0 */
	uint32_t gpu_va_lo;             /* GPU virtual address (4 KiB aligned) [31:0] (== phys when CAP_MMU == 0) */
	uint32_t gpu_va_hi;             /* GPU virtual address [63:32] */
	uint32_t phys_lo;               /* Backing PA / IOVA [31:0] */
	uint32_t phys_hi;               /* Backing PA / IOVA [63:32] */
	uint32_t size_lo;               /* Mapping size in bytes (4 KiB multiple, > 0) [31:0] */
	uint32_t size_hi;               /* Mapping size in bytes [63:32] */
	uint32_t pt_mem_pa_lo;          /* Intermediate PT memory PA [31:0] (ignored if pt_mem_bytes == 0; 0 when CAP_MMU == 0) */
	uint32_t pt_mem_pa_hi;          /* Intermediate PT memory PA [63:32] */
	uint32_t pt_mem_bytes;          /* 0 or integer multiple of table_page_bytes (0 when CAP_MMU == 0) */
	uint32_t reserved1;             /* 0 */
	uint32_t comp_pa_lo;            /* 32-byte GhciVmMapComp host PA / IOVA [31:0] (32B aligned) */
	uint32_t comp_pa_hi;            /* 32-byte GhciVmMapComp host PA / IOVA [63:32] */
} GhciCmdVmMap;

/* GhciVmUnmapComp.status values */
#define GHCI_VM_UNMAP_OK              0u
#define GHCI_VM_UNMAP_NEED_BUF        1u
#define GHCI_VM_UNMAP_INVALID_SESSION 2u

/* GhciVmUnmapEntry (16 bytes) */
typedef struct GhciVmUnmapEntry {
	uint64_t pa;                    /* Physical address of freed intermediate PT page */
	uint32_t bytes;                 /* Size in bytes (typically table_page_bytes) */
	uint32_t reserved;              /* 0 */
} GhciVmUnmapEntry;

/* GhciVmUnmapComp (16-byte header + entries[], minimum 64 bytes, 64-byte aligned) */
typedef struct GhciVmUnmapComp {
	uint32_t status;                /* 0=OK, 1=NEED_BUF, 2=INVALID_SESSION */
	uint32_t freed_count;           /* Total freed intermediate pages */
	uint32_t written_count;         /* Number of entries written into entries[] */
	uint32_t required_bytes;        /* Required comp_bytes when status == NEED_BUF */
	GhciVmUnmapEntry entries[];     /* Up to (comp_bytes - 16) / 16 entries */
} GhciVmUnmapComp;

/* CMD_VM_UNMAP (0x11): 12 dwords (48 bytes, primary ring only).
 * CAP_MMU == 0 && CAP_PROT == 1: removes the session's PROT ownership / grant
 * (GHCI_SESSION_ALL clears PUBLIC); freed_count is always 0. */
typedef struct GhciCmdVmUnmap {
	uint32_t header;                /* opcode: GHCI_CMD_VM_UNMAP, dwords: 12, flags: 0 */
	uint32_t session_id;            /* [15:0] 0x0000..0xFFFE, or 0xFFFF = all-session mapping; [31:16] reserved (0) */
	uint32_t flags;                 /* Reserved (0) */
	uint32_t reserved0;             /* 0 */
	uint32_t gpu_va_lo;             /* GPU virtual address (4 KiB aligned) [31:0] */
	uint32_t gpu_va_hi;             /* GPU virtual address [63:32] */
	uint32_t size_lo;               /* Unmap size in bytes (4 KiB multiple, > 0) [31:0] */
	uint32_t size_hi;               /* Unmap size in bytes [63:32] */
	uint32_t comp_pa_lo;            /* GhciVmUnmapComp host PA / IOVA [31:0] (64B aligned) */
	uint32_t comp_pa_hi;            /* GhciVmUnmapComp host PA / IOVA [63:32] */
	uint32_t comp_bytes;            /* Buffer size (>= 64 and multiple of 64) */
	uint32_t reserved1;             /* 0 */
} GhciCmdVmUnmap;

/* CMD_SESSION_OPEN (0x12): 6 dwords (24 bytes, primary ring only).
 * Requires CAP_MMU == 1 || CAP_PROT == 1 (else KICK_ABSENT).  0x0000, 0xFFFF,
 * an already open number, or more than MAX_SESSIONS open raises INVALID_OP.
 * flags bit 0 (formerly PROTECTED) is reserved. */
typedef struct GhciCmdSessionOpen {
	uint32_t header;                /* opcode: GHCI_CMD_SESSION_OPEN, dwords: 6, flags: 0 */
	uint32_t session_id;            /* [15:0] client session 0x0001..0xFFFE (driver-chosen); [31:16] reserved (0) */
	uint32_t flags;                 /* Reserved (0) */
	uint32_t init_pt_pa_lo;         /* Session initial PT PA [31:0] (required when CAP_MMU == 1; 0 when CAP_MMU == 0) */
	uint32_t init_pt_pa_hi;         /* Session initial PT PA [63:32] */
	uint32_t init_pt_bytes;         /* Allocated bytes (>= info.init_pt_bytes when CAP_MMU == 1; 0 when CAP_MMU == 0) */
} GhciCmdSessionOpen;

/* CMD_SESSION_CLOSE (0x13): 2 dwords (8 bytes); 0x0000 and 0xFFFF raise INVALID_OP */
typedef struct GhciCmdSessionClose {
	uint32_t header;                /* opcode: GHCI_CMD_SESSION_CLOSE, dwords: 2 */
	uint32_t session_id;            /* [15:0] client session 0x0001..0xFFFE to destroy and flush; [31:16] reserved (0) */
} GhciCmdSessionClose;

/* CMD_BIND_SESSION (0x14): 2 dwords (8 bytes); 0xFFFF raises INVALID_OP */
typedef struct GhciCmdBindSession {
	uint32_t header;                /* opcode: GHCI_CMD_BIND_SESSION, dwords: 2 */
	uint32_t session_id;            /* [15:0] session 0x0000..0xFFFE for subsequent commands; [31:16] reserved (0) */
} GhciCmdBindSession;

/* CMD_FAULT_LOG_SETUP (0x16): 7 dwords (28 bytes, primary ring only) */
#define GHCI_FAULT_LOG_FLAG_ENABLE     (1u << 0)
#define GHCI_FAULT_LOG_FLAG_COMP_WRITE (1u << 8)

typedef struct GhciCmdFaultLogSetup {
	uint32_t header;                /* opcode: GHCI_CMD_FAULT_LOG_SETUP, dwords: 7, flags: [0] ENABLE, [8] COMP_WRITE */
	uint32_t ring_pa_lo;            /* 32B-aligned fault ring host PA / IOVA [31:0] */
	uint32_t ring_pa_hi;            /* 32B-aligned fault ring host PA / IOVA [63:32] */
	uint32_t capacity_entries;      /* Power of 2 >= 2 when ENABLE == 1; 0 when ENABLE == 0 */
	uint32_t reserved;              /* 0 */
	uint32_t comp_pa_lo;            /* 8B-aligned next_seq writeback host PA [31:0] */
	uint32_t comp_pa_hi;            /* 8B-aligned next_seq writeback host PA [63:32] */
} GhciCmdFaultLogSetup;

/* GhciFaultRecord (32 bytes, 32-byte aligned) */
typedef struct GhciFaultRecord {
	uint64_t seq;                   /* 0x00: 1-based monotonic fault sequence number */
	uint64_t fault_addr;            /* 0x08: 64-bit faulting GPU VA, bus PA, or shader PC */
	uint64_t timestamp;             /* 0x10: Constant-rate TIMESTAMP value */
	uint32_t session_id;            /* 0x18: [15:0] 16-bit client session ID (0x0001..0xFFFE), [31:16] 0 */
	uint32_t fault_info_word;       /* 0x1C: Same bit layout as MMIO FAULT_INFO ([15:8] reserved 0) */
} GhciFaultRecord;

/* CMD_QUERY_CAPS (0x15): 5 dwords (20 bytes, primary ring only) */
typedef struct GhciCmdQueryCaps {
	uint32_t header;                /* opcode: GHCI_CMD_QUERY_CAPS, dwords: 5, flags: 0 */
	uint32_t dst_pa_lo;             /* host physical / IOVA destination [31:0], 64B-aligned */
	uint32_t dst_pa_hi;             /* host physical / IOVA destination [63:32] */
	uint32_t dst_bytes;             /* destination buffer size in bytes (>= 64 and multiple of 64) */
	uint32_t reserved;              /* must be 0 */
} GhciCmdQueryCaps;

/*
 * ============================================================================
 * Buffer Descriptor (16 Bytes)
 * ============================================================================
 */
typedef struct GhciBufferDescriptor {
	uint32_t base_address_lo;       /* 0x00: 64-bit GPU VA base [31:0] (forms 64-bit base_address with base_address_hi) */
	uint32_t base_address_hi;       /* 0x04: 64-bit GPU VA base [63:32] */
	uint32_t size_bytes;            /* 0x08: Buffer size in bytes */
	uint16_t stride_bytes;          /* 0x0C: Element stride for texel buffer; 0 for raw/uniform */
	uint8_t  format;                /* 0x0E: GhciFormat ID for texel buffer; 0 for storage/uniform */
	uint8_t  flags;                 /* 0x0F: [0] ReadOnly, [1] Coherent */
} GhciBufferDescriptor;

/*
 * ============================================================================
 * Additional Command Packet Definitions
 * ============================================================================
 */

/*
 * In-Memory Render Pass Descriptor (GhciRenderPassDesc) - 192 Bytes (64-byte aligned)
 * Pointed to by CMD_BEGIN_RENDER_PASS via render_pass_desc_va.
 * Attachments are strictly linear row layout (row_pitch_bytes = normative §8.5.2 row bytes).
 * image_va points directly to the subresource slice base. mip_level and base_array_layer
 * must be 0 (reserved). layers must be 1.
 */
typedef struct GhciColorAttachmentDesc {
	uint64_t image_va;              /* 0x00: Color attachment GPU virtual address of subresource slice (64-bit GPU VA) */
	uint32_t row_pitch_bytes;       /* 0x08: Row pitch in bytes (normative §8.5.2 row bytes, linear layout) */
	uint8_t  format;                /* 0x0C: GhciFormat ID (e.g. GHCI_FMT_R8G8B8A8_UNORM = 0x20) */
	uint8_t  ops;                   /* 0x0D: [1:0] LoadOp (0: Load, 1: Clear, 2: DontCare), [3:2] StoreOp (0: Store, 1: DontCare) */
	uint8_t  mip_level;             /* 0x0E: Reserved (must be 0) */
	uint8_t  base_array_layer;      /* 0x0F: Reserved (must be 0) */
} GhciColorAttachmentDesc;

typedef struct GhciDepthStencilAttachmentDesc {
	uint64_t depth_stencil_va;      /* 0x00: Depth/stencil GPU virtual address of subresource slice */
	uint32_t row_pitch_bytes;       /* 0x08: Row pitch in bytes (normative §8.5.2 row bytes, linear layout) */
	uint8_t  format;                /* 0x0C: Depth/stencil GhciFormat (D16=0x70, X8D24=0x71, D32F=0x72, S8=0x73, D24S8=0x74, D32FS8=0x75) */
	uint8_t  ops;                   /* 0x0D: [1:0] DepthLoad, [3:2] DepthStore, [5:4] StencilLoad, [7:6] StencilStore */
	uint8_t  mip_level;             /* 0x0E: Reserved (must be 0) */
	uint8_t  base_array_layer;      /* 0x0F: Reserved (must be 0) */
} GhciDepthStencilAttachmentDesc;

typedef struct GhciResolveAttachmentDesc {
	uint64_t resolve_va;            /* 0x00: Multisample resolve target GPU virtual address of subresource slice */
	uint32_t row_pitch_bytes;       /* 0x08: Row pitch in bytes (normative §8.5.2 row bytes, linear layout) */
	uint8_t  format;                /* 0x0C: Resolve destination GhciFormat */
	uint8_t  mode;                  /* 0x0D: [1:0] ResolveMode (0: Average, 1: Min, 2: Max, 3: Sample Zero) */
	uint8_t  mip_level;             /* 0x0E: Reserved (must be 0) */
	uint8_t  base_array_layer;      /* 0x0F: Reserved (must be 0) */
} GhciResolveAttachmentDesc;

typedef struct GhciRenderPassDesc {
	/* 0x00 - 0x7F: 8 Color Attachments (16 bytes each = 128 bytes total) */
	GhciColorAttachmentDesc colors[8];
	/* 0x80 - 0x8F: Depth/Stencil Attachment (16 bytes) */
	GhciDepthStencilAttachmentDesc depth_stencil;
	/* 0x90 - 0x9F: Multisample Resolve Attachment (16 bytes) */
	GhciResolveAttachmentDesc resolve;
	/* 0xA0 - 0xBF: Framebuffer Dimensions & Sample/Clear Config (32 bytes) */
	uint16_t width;                 /* 0xA0: Framebuffer width in pixels (1..16384) */
	uint16_t height;                /* 0xA2: Framebuffer height in pixels (1..16384) */
	uint16_t layers;                /* 0xA4: Array layer count (must be 1 in GHCI 1.0) */
	uint8_t  samples;               /* 0xA6: Sample count: 1, 2, or 4 (MSAA) */
	uint8_t  reserved0;             /* 0xA7: Reserved */
	uint64_t clear_color_table_va;  /* 0xA8: 64-bit GPU VA to 8 x 16-byte clear color entries (128 bytes total); 0 = default */
	uint64_t reserved1;             /* 0xB0: Reserved */
	uint64_t reserved2;             /* 0xB8: Reserved (total struct size = 192 bytes, 64-byte aligned) */
} GhciRenderPassDesc;

/* Render Pass GHCI 1.1 flags (GhciRenderPassDesc.reserved0 / rp_flags at 0xA7) */
#define GHCI_RP_FLAG_HAS_EXT                    (1u << 0)
#define GHCI_RP_FLAG_DYNAMIC_RENDERING          (1u << 1)
#define GHCI_STORE_OP_NONE                      2u
#define GHCI_DS_RESOLVE_NONE                    0u
#define GHCI_DS_RESOLVE_SAMPLE_ZERO             1u
#define GHCI_DS_RESOLVE_AVERAGE_INVALID         2u
#define GHCI_DS_RESOLVE_MIN                     3u
#define GHCI_DS_RESOLVE_MAX                     4u

#ifndef FW_LINE_BYTES
/* GHCI 1.1 Extended Render Pass Descriptor (256 bytes, 64-byte aligned) */
typedef struct GhciDepthStencilResolveDesc {
	uint64_t resolve_va;
	uint32_t row_pitch_bytes;
	uint8_t  format;
	uint8_t  resolve_modes; /* [2:0] depth, [6:4] stencil */
	uint8_t  mip_level;
	uint8_t  base_array_layer;
} GhciDepthStencilResolveDesc;

typedef struct GhciRenderPassDescExt {
	GhciRenderPassDesc          base;                          /* 0x00..0xBF (192B) */
	GhciDepthStencilResolveDesc depth_stencil_resolve;         /* 0xC0..0xCF (16B) */
	uint32_t                    color_layer_stride_bytes[8];   /* 0xD0..0xEF (32B) */
	uint32_t                    ds_layer_stride_bytes;         /* 0xF0..0xF3 (4B) */
	uint32_t                    resolve_layer_stride_bytes;    /* 0xF4..0xF7 (4B) */
	uint32_t                    ds_resolve_layer_stride_bytes; /* 0xF8..0xFB (4B) */
	uint32_t                    view_mask;                     /* 0xFC..0xFF (4B) */
} GhciRenderPassDescExt;
#endif

/* CMD_BEGIN_RENDER_PASS (0x2B): 10 dwords */
typedef struct GhciCmdBeginRenderPass {
	uint32_t header;                /* opcode: GHCI_CMD_BEGIN_RENDER_PASS, dwords: 10 */
	uint32_t render_pass_desc_va_lo;/* 64-bit GPU virtual address of GhciRenderPassDesc [31:0] */
	uint32_t render_pass_desc_va_hi;/* 64-bit GPU virtual address of GhciRenderPassDesc [63:32] */
	uint32_t render_area_offset;    /* [15:0] X, [31:16] Y */
	uint32_t render_area_extent;    /* [15:0] Width, [31:16] Height */
	uint32_t color_clear_rgba;      /* Packed RGBA8 or float clear color for attachment 0 */
	uint32_t depth_clear_value;     /* 32-bit float or 24-bit depth clear */
	uint32_t stencil_clear_value;   /* [7:0] Stencil clear value */
	uint32_t flags;                 /* dw8: [7:0] clear_color (attachments 0..7), [8] clear_depth, [9] clear_stencil, [16] inline_secondary */
	uint32_t reserved;              /* Reserved padding to 10 dwords */
} GhciCmdBeginRenderPass;

/* CMD_END_RENDER_PASS (0x2C): 1 dword */
typedef struct GhciCmdEndRenderPass {
	uint32_t header;                /* opcode: GHCI_CMD_END_RENDER_PASS, dwords: 1 */
} GhciCmdEndRenderPass;

/* CMD_LOAD_CONST (0x2D): 3 + N dwords */
typedef struct GhciCmdLoadConst {
	uint32_t header;                /* opcode: GHCI_CMD_LOAD_CONST, dwords: 3 + count */
	uint32_t offset_dwords;         /* Start offset in constant bank (0..511) */
	uint32_t count_dwords;          /* Number of constant dwords to load (1..32) */
	/* Followed by uint32_t data[count_dwords] */
} GhciCmdLoadConst;

/* CMD_WAIT_FENCE (0x34): 5 dwords (64-bit wait value) */
typedef struct GhciCmdWaitFence {
	uint32_t header;                /* opcode: GHCI_CMD_WAIT_FENCE, dwords: 5 */
	uint32_t fence_addr_lo;         /* 64-bit host DMA address or local DRAM PA [31:0] */
	uint32_t fence_addr_hi;         /* 64-bit host DMA address or local DRAM PA [63:32] */
	uint32_t wait_value_lo;         /* 64-bit value to compare [31:0] */
	uint32_t wait_value_hi;         /* 64-bit value to compare [63:32] ((int64_t)(mem - val) >= 0) */
} GhciCmdWaitFence;

/* CMD_WRITE_TIMESTAMP (0x35): 4 dwords */
#define GHCI_TIMESTAMP_FLAG_HOST_PA    (1u << 0) /* 1 = host PA (primary ring only), 0 = session GPU VA */
#define GHCI_TIMESTAMP_STAGE_TOP       0u
#define GHCI_TIMESTAMP_STAGE_POST_RASTER 1u
#define GHCI_TIMESTAMP_STAGE_BOTTOM    2u

typedef struct GhciCmdWriteTimestamp {
	uint32_t header;                /* opcode: GHCI_CMD_WRITE_TIMESTAMP, dwords: 4, flags: [0] HOST_PA */
	uint32_t dst_addr_lo;           /* 64-bit GPU VA or host PA [31:0] (8-byte aligned) */
	uint32_t dst_addr_hi;           /* 64-bit address [63:32] */
	uint32_t pipeline_stage;        /* 0=TOP, 1=POST_RASTER, 2=BOTTOM */
} GhciCmdWriteTimestamp;

/* CMD_COPY_BUFFER (0x40): 8 dwords */
#define GHCI_COPY_BUFFER_FLAG_ASYNC        (1u << 0)
#define GHCI_COPY_BUFFER_FLAG_FILL_PATTERN (1u << 1)
#define GHCI_COPY_BUFFER_FLAG_FLUSH_SRC    (1u << 2)
#define GHCI_COPY_BUFFER_FLAG_FLUSH_DST    (1u << 3)

typedef struct GhciCmdCopyBuffer {
	uint32_t header;                /* opcode: GHCI_CMD_COPY_BUFFER, dwords: 8 */
	uint32_t src_va_lo;             /* Source GPU VA [31:0] */
	uint32_t src_va_hi;             /* Source GPU VA [63:32] */
	uint32_t dst_va_lo;             /* Destination GPU VA [31:0] */
	uint32_t dst_va_hi;             /* Destination GPU VA [63:32] */
	uint32_t size_bytes;            /* Transfer size in bytes (4-byte aligned) */
	uint32_t flags;                 /* GHCI_COPY_BUFFER_FLAG_* */
	uint32_t fill_data;             /* 32-bit fill pattern (used when flags[1] == 1) */
} GhciCmdCopyBuffer;

/* CMD_COPY_IMAGE (0x41): 11 dwords */
typedef struct GhciCmdCopyImage {
	uint32_t header;                /* opcode: GHCI_CMD_COPY_IMAGE, dwords: 11 */
	uint32_t src_va_lo;             /* Source slice GPU VA [31:0] */
	uint32_t src_va_hi;             /* Source slice GPU VA [63:32] */
	uint32_t dst_va_lo;             /* Destination slice GPU VA [31:0] */
	uint32_t dst_va_hi;             /* Destination slice GPU VA [63:32] */
	uint32_t src_pitch;             /* Source surface row pitch in bytes */
	uint32_t dst_pitch;             /* Destination surface row pitch in bytes */
	uint32_t src_xy;                /* [15:0] src_x, [31:16] src_y */
	uint32_t dst_xy;                /* [15:0] dst_x, [31:16] dst_y */
	uint32_t extent;                /* [15:0] width, [31:16] height */
	uint32_t format_and_flags;      /* [7:0] format (GhciFormat), [8] src_tiled, [9] dst_tiled */
} GhciCmdCopyImage;

/* CMD_BLIT (0x42): 12 dwords */
typedef struct GhciCmdBlit {
	uint32_t header;                /* opcode: GHCI_CMD_BLIT, dwords: 12 */
	uint32_t src_va_lo;             /* Source slice GPU VA [31:0] */
	uint32_t src_va_hi;             /* Source slice GPU VA [63:32] */
	uint32_t dst_va_lo;             /* Destination slice GPU VA [31:0] */
	uint32_t dst_va_hi;             /* Destination slice GPU VA [63:32] */
	uint32_t src_pitch;             /* Source surface row pitch in bytes */
	uint32_t dst_pitch;             /* Destination surface row pitch in bytes */
	uint32_t src_min_xy;            /* [15:0] x0, [31:16] y0 */
	uint32_t src_max_xy;            /* [15:0] x1, [31:16] y1 */
	uint32_t dst_min_xy;            /* [15:0] x0, [31:16] y0 */
	uint32_t dst_max_xy;            /* [15:0] x1, [31:16] y1 */
	uint32_t formats_and_filter;    /* [7:0] src_format, [15:8] dst_format, [16] filter, [17] src_tiled, [18] dst_tiled */
} GhciCmdBlit;

/* CMD_FILL_BUFFER (0x43): 5 dwords */
typedef struct GhciCmdFillBuffer {
	uint32_t header;                /* opcode: GHCI_CMD_FILL_BUFFER, dwords: 5 */
	uint32_t dst_va_lo;             /* Destination GPU VA [31:0] */
	uint32_t dst_va_hi;             /* Destination GPU VA [63:32] */
	uint32_t size_bytes;            /* Buffer size to fill in bytes (4-byte multiple) */
	uint32_t pattern_data;          /* 32-bit fill pattern */
} GhciCmdFillBuffer;

/* CMD_RESOLVE_IMAGE (0x44): 11 dwords */
typedef struct GhciCmdResolveImage {
	uint32_t header;                /* opcode: GHCI_CMD_RESOLVE_IMAGE, dwords: 11 */
	uint32_t src_va_lo;             /* Source multisample slice GPU VA [31:0] */
	uint32_t src_va_hi;             /* Source multisample slice GPU VA [63:32] */
	uint32_t dst_va_lo;             /* Destination 1x resolve slice GPU VA [31:0] */
	uint32_t dst_va_hi;             /* Destination 1x resolve slice GPU VA [63:32] */
	uint32_t src_pitch;             /* Source surface row pitch in bytes */
	uint32_t dst_pitch;             /* Destination surface row pitch in bytes */
	uint32_t src_offset_xy;         /* [15:0] src_x, [31:16] src_y */
	uint32_t dst_offset_xy;         /* [15:0] dst_x, [31:16] dst_y */
	uint32_t extent_xy;             /* [15:0] width, [31:16] height */
	uint32_t params;                /* [7:0] format (GhciFormat), [9:8] resolve_mode, [11:10] samples */
} GhciCmdResolveImage;

/* CMD_COPY_BUFFER_TO_IMAGE (0x45): 10 dwords */
typedef struct GhciCmdCopyBufferToImage {
	uint32_t header;                /* opcode: GHCI_CMD_COPY_BUFFER_TO_IMAGE, dwords: 10 */
	uint32_t src_buffer_va_lo;      /* Source linear buffer GPU VA [31:0] */
	uint32_t src_buffer_va_hi;      /* Source linear buffer GPU VA [63:32] */
	uint32_t dst_image_va_lo;       /* Destination tiled image slice GPU VA [31:0] */
	uint32_t dst_image_va_hi;       /* Destination tiled image slice GPU VA [63:32] */
	uint32_t buffer_row_pitch;      /* Buffer row pitch in bytes */
	uint32_t image_row_pitch;       /* Destination image row pitch in bytes */
	uint32_t image_offset_xy;       /* [15:0] dst_x, [31:16] dst_y */
	uint32_t image_extent_xy;       /* [15:0] width, [31:16] height */
	uint32_t format_and_flags;      /* [7:0] format (GhciFormat), [8] tiled */
} GhciCmdCopyBufferToImage;

/* CMD_COPY_IMAGE_TO_BUFFER (0x46): 10 dwords */
typedef struct GhciCmdCopyImageToBuffer {
	uint32_t header;                /* opcode: GHCI_CMD_COPY_IMAGE_TO_BUFFER, dwords: 10 */
	uint32_t src_image_va_lo;       /* Source tiled image slice GPU VA [31:0] */
	uint32_t src_image_va_hi;       /* Source tiled image slice GPU VA [63:32] */
	uint32_t dst_buffer_va_lo;      /* Destination linear buffer GPU VA [31:0] */
	uint32_t dst_buffer_va_hi;      /* Destination linear buffer GPU VA [63:32] */
	uint32_t image_row_pitch;       /* Source image row pitch in bytes */
	uint32_t buffer_row_pitch;      /* Buffer row pitch in bytes */
	uint32_t image_offset_xy;       /* [15:0] src_x, [31:16] src_y */
	uint32_t image_extent_xy;       /* [15:0] width, [31:16] height */
	uint32_t format_and_flags;      /* [7:0] format (GhciFormat), [8] tiled */
} GhciCmdCopyImageToBuffer;

/*
 * ============================================================================
 * Display Service Queue (DSQ), Packets & Structures (0x50..0x59, §13.2)
 * ============================================================================
 */
#define GHCI_DSQ_MIN_DEPTH                  8u
#define GHCI_DISP_MAX_I2C_TIMEOUT_MS        25u

/* Common header.flags for non-flip display commands (0x50, 0x52, 0x53, 0x55, 0x56, 0x57, 0x59) */
#define GHCI_DISP_FLAG_COMP_WRITE           (1u << 8)
#define GHCI_DISP_FLAG_COMP_IRQ             (1u << 9)

/* 64-bit completion writeback encoding: comp_val | (cancel << 63) | (status << 56) */
#define GHCI_DISP_COMP_VAL_MASK             0x00FFFFFFFFFFFFFFULL
#define GHCI_DISP_COMP_CANCEL_BIT           (1ULL << 63)
#define GHCI_DISP_COMP_STATUS_SHIFT         56u
#define GHCI_DISP_COMP_STATUS_MASK          0x7Fu
#define GHCI_DISP_COMP_STATUS_OK            0u
#define GHCI_DISP_COMP_STATUS_INVALID_STATE 1u

/* CMD_DISP_SET (0x50) header.flags[2:0] */
#define GHCI_DISP_SET_FLAG_ENABLE           (1u << 0)
#define GHCI_DISP_SET_FLAG_RESET            (1u << 1)
#define GHCI_DISP_SET_FLAG_TEST_PATTERN     (1u << 2)

/* CMD_DISP_SET_MODE (0x52) header.flags[0] */
#define GHCI_DISP_SET_MODE_FLAG_CHECK_ONLY  (1u << 0)

/* GhciDisplayModeDesc.flags */
#define GHCI_DISP_MODE_FLAG_HSYNC_POS       (1u << 0)
#define GHCI_DISP_MODE_FLAG_VSYNC_POS       (1u << 1)
#define GHCI_DISP_MODE_ID_ARBITRARY         0xFFFFFFFFu

/* GhciDisplayModeDesc.status */
#define GHCI_DISP_MODE_STATUS_OK            0u
#define GHCI_DISP_MODE_STATUS_UNSUPPORTED   1u
#define GHCI_DISP_MODE_STATUS_ENABLED       2u
#define GHCI_DISP_MODE_STATUS_INVALID_DESC  3u
#define GHCI_DISP_MODE_STATUS_CANCELLED     4u

/* Unified 64-byte Display Mode Descriptor (64-byte aligned) */
typedef struct GhciDisplayModeDesc {
	uint32_t struct_bytes;          /* 0x00: 64 */
	uint32_t pixel_clock_khz;       /* 0x04: Pixel clock (kHz, > 0) */
	uint16_t hactive;               /* 0x08: Horizontal active pixels */
	uint16_t hsync_start;           /* 0x0A: Horizontal sync start */
	uint16_t hsync_end;             /* 0x0C: Horizontal sync end */
	uint16_t htotal;                /* 0x0E: Horizontal total pixels */
	uint16_t vactive;               /* 0x10: Vertical active lines */
	uint16_t vsync_start;           /* 0x12: Vertical sync start */
	uint16_t vsync_end;             /* 0x14: Vertical sync end */
	uint16_t vtotal;                /* 0x16: Vertical total lines */
	uint32_t flags;                 /* 0x18: [0] HSYNC_POS, [1] VSYNC_POS, [31:2] reserved (0) */
	uint32_t status;                /* 0x1C: 0=OK, 1=UNSUPPORTED, 2=ENABLED, 3=INVALID_DESC, 4=CANCELLED */
	uint32_t actual_pclk_khz;       /* 0x20: Actual generated pixel clock (kHz) */
	uint32_t mode_id;               /* 0x24: Fixed mode index or 0xFFFFFFFF */
	uint32_t reserved[6];           /* 0x28..0x3F: 0 */
} GhciDisplayModeDesc;

/* GhciDisplayState.state_flags */
#define GHCI_DISP_STATE_ENABLE                  (1u << 0)
#define GHCI_DISP_STATE_TEST_PATTERN            (1u << 1)
#define GHCI_DISP_STATE_SCANOUT_ACTIVE          (1u << 2)
#define GHCI_DISP_STATE_CURSOR_VISIBLE          (1u << 3)
#define GHCI_DISP_STATE_CONNECTED               (1u << 4)
#define GHCI_DISP_STATE_UNDERFLOW               (1u << 5)
#define GHCI_DISP_STATE_PRIMARY_FLIP_PENDING    (1u << 6)
#define GHCI_DISP_STATE_CURSOR_FLIP_PENDING     (1u << 7)
#define GHCI_DISP_STATE_FLIP_RECORD_PENDING     (1u << 8)
#define GHCI_DISP_STATE_FLIP_RECORD_WRITE_ERROR (1u << 9)
#define GHCI_DISP_STATE_HAS_IMAGE               (1u << 10)
#define GHCI_DISP_STATE_HAS_CURSOR_IMAGE        (1u << 11)
#define GHCI_DISP_STATE_UNDERLAY_ENABLED        (1u << 12)
#define GHCI_DISP_STATE_PRIMARY_ALPHA           (1u << 13)
#define GHCI_DISP_STATE_OVER_PRIMARY            (1u << 14)

#define GHCI_DISP_STATE_BASE_BYTES              128u /* struct_bytes when CAP_DISP_UNDERLAY == 0 */
#define GHCI_DISP_STATE_UNDERLAY_BYTES          192u /* struct_bytes when CAP_DISP_UNDERLAY == 1 */
#define GHCI_DISP_QUERY_STATE_MIN_BYTES         128u
#define GHCI_DISP_QUERY_PLANES_MIN_BYTES        64u

/* GhciDisplayState.event_status */
#define GHCI_DISP_EVENT_RING_ENABLED            (1u << 0)
#define GHCI_DISP_EVENT_STATUS_WRITE_ERROR      (1u << 1) /* GHCI 1.1: event ring disabled by DMA write error */

/* Display State Snapshot (128 bytes base; 192 bytes when CAP_DISP_UNDERLAY == 1; 64-byte aligned) */
typedef struct GhciDisplayState {
	uint32_t struct_bytes;          /* 0x00: 128 or 192 */
	uint16_t reserved0;             /* 0x04: 0 */
	uint16_t state_flags;           /* 0x06: GHCI_DISP_STATE_* */
	uint32_t display_id;            /* 0x08: Target display identifier */
	uint8_t  scanout_format;        /* 0x0C: Active / last-taken Plane 0 GhciFormat ID */
	uint8_t  dc_id;                 /* 0x0D: Non-normative diagnostic controller ID */
	uint16_t event_status;          /* 0x0E: [0] EVENT_RING_ENABLED, [1] EVENT_RING_WRITE_ERROR */
	uint32_t frame_count;           /* 0x10: VSYNC frame counter */
	uint16_t current_line;          /* 0x14: Vertical scan line at snapshot_timestamp */
	uint16_t reserved1;             /* 0x16: 0 */
	uint32_t last_flip_cookie_primary; /* 0x18: Last completed/cancelled Primary flip value */
	uint32_t last_flip_cookie_cursor;  /* 0x1C: Last completed/cancelled Cursor flip value */
	uint64_t active_fb_base;        /* 0x20: 64-bit physical scanout base (0 if !HAS_IMAGE) */
	uint32_t active_fb_stride_bytes;/* 0x28: Line stride in bytes (0 if !HAS_IMAGE) */
	uint32_t cursor_pos;            /* 0x2C: [15:0] int16_t x, [31:16] int16_t y */
	uint64_t last_event_seq;        /* 0x30: Sequence number of last written event record */
	uint64_t snapshot_timestamp;    /* 0x38: Constant-rate TIMESTAMP when snapshot was taken */
	GhciDisplayModeDesc active_mode;/* 0x40..0x7F: Embedded 64-byte GhciDisplayModeDesc */
	/* 0x80..0xBF: Active underlay (present when struct_bytes == 192; 0 if !UNDERLAY_ENABLED) */
	uint64_t luma_base;             /* 0x80: Y plane physical address */
	uint64_t chroma_base;           /* 0x88: Interleaved CbCr plane physical address */
	uint32_t luma_stride_bytes;     /* 0x90: Y plane line stride in bytes */
	uint32_t chroma_stride_bytes;   /* 0x94: CbCr plane line stride in bytes */
	uint32_t video_format;          /* 0x98: Underlay format, matrix, range, siting, layout */
	uint32_t src_pos;               /* 0x9C: [15:0] x, [31:16] y in luma samples */
	uint32_t src_size;              /* 0xA0: [15:0] width, [31:16] height in luma samples */
	uint32_t dst_pos;               /* 0xA4: [15:0] int16_t x, [31:16] int16_t y in display pixels */
	uint32_t dst_size;              /* 0xA8: [15:0] width, [31:16] height in display pixels */
	uint32_t reserved2[5];          /* 0xAC..0xBF: 0 */
} GhciDisplayState;

/* GhciDisplayPlaneCaps.plane_flags */
#define GHCI_DISP_PLANE_FLAG_UNDERLAY           (1u << 0)
#define GHCI_DISP_PLANE_FLAG_SCALE_UP           (1u << 1)
#define GHCI_DISP_PLANE_FLAG_SCALE_DOWN         (1u << 2)
#define GHCI_DISP_PLANE_FLAG_PRIMARY_ALPHA      (1u << 3)
#define GHCI_DISP_PLANE_FLAG_CLIP               (1u << 4)
#define GHCI_DISP_PLANE_FLAG_ALPHA_1BIT         (1u << 5)
#define GHCI_DISP_PLANE_FLAG_OVER_PRIMARY       (1u << 6)
#define GHCI_DISP_PLANE_FLAG_CHROMA_SITING      (1u << 7)
#define GHCI_DISP_PLANE_FLAGS_VALID_MASK        0xFFu

/* GhciDisplayPlaneCaps.colour_flags */
#define GHCI_DISP_COLOUR_BT601_LIMITED          (1u << 0)
#define GHCI_DISP_COLOUR_BT709_LIMITED          (1u << 1)
#define GHCI_DISP_COLOUR_BT601_FULL             (1u << 2)
#define GHCI_DISP_COLOUR_BT709_FULL             (1u << 3)
#define GHCI_DISP_COLOUR_FLAGS_VALID_MASK       0x0Fu

/* GhciDisplayPlaneCaps.layout_flags */
#define GHCI_DISP_LAYOUT_FLAG_LINEAR            (1u << 0)

#define GHCI_DISP_PLANE_SCALE_ONE_Q8            0x0100u /* 1.0 in 8.8 fixed point */
#define GHCI_DISP_PLANE_MAX_FORMATS             8u

/* Video Underlay Capabilities (64 bytes, 64-byte aligned, CMD_DISP_QUERY_PLANES output) */
typedef struct GhciDisplayPlaneCaps {
	uint32_t struct_bytes;          /* 0x00: 64 */
	uint32_t plane_flags;           /* 0x04: GHCI_DISP_PLANE_FLAG_* */
	uint16_t max_src_w;             /* 0x08: Max source width in luma samples */
	uint16_t max_src_h;             /* 0x0A: Max source height in luma samples */
	uint16_t max_dst_w;             /* 0x0C: Max destination width in display pixels */
	uint16_t max_dst_h;             /* 0x0E: Max destination height in display pixels */
	uint16_t max_up_q8;             /* 0x10: Largest dst / src (8 fraction bits; 0x100 if no scale) */
	uint16_t max_down_q8;           /* 0x12: Largest src / dst (8 fraction bits; 0x100 if no scale) */
	uint32_t scale_clock_khz;       /* 0x14: Pixels produced by plane in 1 ms */
	uint32_t max_fetch_vram_mib_s;  /* 0x18: Max combined plane read rate from VRAM (0 = no limit) */
	uint32_t max_fetch_host_mib_s;  /* 0x1C: Max combined plane read rate from host memory (0 = no limit) */
	uint8_t  formats[8];            /* 0x20..0x27: Supported GhciFormat IDs (0 = unused) */
	uint32_t colour_flags;          /* 0x28: GHCI_DISP_COLOUR_* */
	uint32_t layout_flags;          /* 0x2C: Bit n = layout value n supported ([0] = linear) */
	uint32_t reserved[4];           /* 0x30..0x3F: 0 */
} GhciDisplayPlaneCaps;

/* CMD_DISP_QUERY_MODES (0x55) output header (64 bytes, followed by 64B-aligned GhciDisplayModeDesc[]) */
typedef struct GhciDisplayModesHeader {
	uint32_t total_modes;           /* Total fixed modes supported by display */
	uint32_t returned_modes;        /* Number of GhciDisplayModeDesc records written */
	uint32_t reserved[14];          /* 0 (padded to 64 bytes for 64B descriptor alignment) */
} GhciDisplayModesHeader;

/* Display Event Ring Record (32 bytes, 32-byte aligned) */
#define GHCI_DISP_EVENT_VSYNC           1u
#define GHCI_DISP_EVENT_HOTPLUG         2u
#define GHCI_DISP_EVENT_UNDERFLOW       3u
#define GHCI_DISP_EVENT_DISP_ERROR      4u

#define GHCI_DISP_EVENT_MASK_VSYNC      (1u << 0)
#define GHCI_DISP_EVENT_MASK_HOTPLUG    (1u << 1)
#define GHCI_DISP_EVENT_MASK_UNDERFLOW  (1u << 2)
#define GHCI_DISP_EVENT_MASK_DISP_ERROR (1u << 3)

#define GHCI_DISP_ERR_SCANOUT_READ      1u
#define GHCI_DISP_ERR_FLIP_RECORD_WRITE 2u
#define GHCI_DISP_ERR_COMP_WRITE        3u
#define GHCI_DISP_ERR_OUTPUT_WRITE      4u
#define GHCI_DISP_ERR_PROTECTED_SCANOUT 5u /* GHCI 1.1: flip targeting PROTECTED page with CAP_DISP_PROTECTED==0 */
#define GHCI_DISP_ERR_UNDERLAY_STARVED  6u /* Underlay data arrived too late for scanout */
#define GHCI_DISP_ERR_PLANE_LIMIT       7u /* CMD_DISP_COMMIT rejected at DSQ runtime */

typedef struct GhciDisplayEventRecord {
	uint64_t seq;                   /* 0x00: 1-based monotonic event sequence number */
	uint64_t timestamp;             /* 0x08: Constant-rate TIMESTAMP value */
	uint32_t event_type;            /* 0x10: GHCI_DISP_EVENT_* */
	uint32_t display_id;            /* 0x14: Target display identifier */
	uint32_t frame_count;           /* 0x18: Frame count at event occurrence */
	uint32_t payload;               /* 0x1C: Event payload (HOTPLUG[0]=connected, DISP_ERROR=code) */
} GhciDisplayEventRecord;

/* CMD_DISP_I2C_XFER (0x57) flags and buffer header (4 bytes + payload) */
#define GHCI_DISP_I2C_FLAG_WRITE        (1u << 0)
#define GHCI_DISP_I2C_FLAG_HAS_OFFSET   (1u << 1)
#define GHCI_DISP_I2C_FLAG_HAS_SEG      (1u << 2)

#define GHCI_DISP_I2C_STATUS_OK         0u
#define GHCI_DISP_I2C_STATUS_NACK       1u
#define GHCI_DISP_I2C_STATUS_BUS_ERROR  2u
#define GHCI_DISP_I2C_STATUS_TIMEOUT    3u
#define GHCI_DISP_I2C_STATUS_CANCELLED  4u

typedef struct GhciDisplayI2cBufHeader {
	uint16_t status;                /* 0x00: GHCI_DISP_I2C_STATUS_* */
	uint16_t bytes_done;            /* 0x02: Payload bytes transferred */
} GhciDisplayI2cBufHeader;

/* 16-byte Flip Completion Record */
#define GHCI_FLIP_COOKIE_MASK           0x7FFFFFFFu
#define GHCI_FLIP_RECORD_CANCELLED      (1u << 31)

typedef struct GhciFlipRecord {
	uint32_t value;                 /* 0x00: [30:0] flip_cookie, [31] 1 = CANCELLED */
	uint32_t frame_count;           /* 0x04: Frame count at take / cancellation */
	uint32_t timestamp_lo;          /* 0x08: Constant-rate TIMESTAMP [31:0] */
	uint32_t timestamp_hi;          /* 0x0C: Constant-rate TIMESTAMP [63:32] */
} GhciFlipRecord;

/* CMD_DISP_SET (0x50): 6 dwords (24 bytes) */
typedef struct GhciCmdDispSet {
	uint32_t header;                /* opcode: GHCI_CMD_DISP_SET, dwords: 6, flags */
	uint32_t display_id;
	uint32_t comp_pa_lo;
	uint32_t comp_pa_hi;
	uint32_t comp_val_lo;
	uint32_t comp_val_hi;
} GhciCmdDispSet;

/* CMD_FLIP (0x51): 10 dwords (40 bytes) */
#define GHCI_FLIP_FLAG_VSYNC_WAIT       (1u << 0)
#define GHCI_FLIP_FLAG_IMMEDIATE        (1u << 1)
#define GHCI_FLIP_FLAG_PLANE_CURSOR     (1u << 2) /* 0 = Plane 0 (Primary), 1 = Plane 1 (Cursor) */
#define GHCI_FLIP_FLAG_RECORD_ENABLE    (1u << 3)
#define GHCI_FLIP_FLAG_WAIT_GPU_IDLE    (1u << 4)
#define GHCI_FLIP_FLAG_RECORD_IRQ       (1u << 5)

/* Plane 1 (Cursor) scanout_format values (CMD_FLIP with PLANE_CURSOR == 1) */
#define GHCI_CURSOR_FMT_BGRA8           0u /* 64x64 BGRA8 premultiplied alpha, 256B rows */
#define GHCI_CURSOR_FMT_2BPP            1u /* 64x64 2 bits per pixel, 16B rows, 1024B aligned */
#define GHCI_CURSOR_2BPP_ROW_BYTES      16u
#define GHCI_CURSOR_2BPP_BYTES          1024u
#define GHCI_CURSOR_2BPP_ALIGN          1024u

/* 2 bits per pixel cursor pixel values */
#define GHCI_CURSOR_2BPP_TRANSPARENT    0u
#define GHCI_CURSOR_2BPP_INVERT         1u
#define GHCI_CURSOR_2BPP_BLACK          2u
#define GHCI_CURSOR_2BPP_WHITE          3u

typedef struct GhciCmdFlip {
	uint32_t header;                /* opcode: GHCI_CMD_FLIP, dwords: 10, flags: 0 */
	uint32_t display_id;
	uint32_t base_lo;               /* 64-bit physical scanout address [31:0] (64B aligned; 1024B for 2-bpp cursor) */
	uint32_t base_hi;               /* 64-bit physical scanout address [63:32] */
	uint32_t stride_bytes;          /* Primary: > 0 & 64B aligned; Cursor: must be 0 */
	uint32_t scanout_format;        /* [7:0] GhciFormat ID (Primary, FMT_SCANOUT==1); Cursor: GHCI_CURSOR_FMT_* */
	uint32_t flags;                 /* GHCI_FLIP_FLAG_* */
	uint32_t value;                 /* [30:0] flip_cookie; [31] reserved (0 on input) */
	uint32_t record_pa_lo;          /* 16-byte GhciFlipRecord physical address [31:0] (8B aligned) */
	uint32_t record_pa_hi;          /* 64-bit physical address [63:32] */
} GhciCmdFlip;

/* CMD_DISP_SET_MODE (0x52): 8 dwords (32 bytes) */
typedef struct GhciCmdDispSetMode {
	uint32_t header;                /* opcode: GHCI_CMD_DISP_SET_MODE, dwords: 8, flags */
	uint32_t display_id;
	uint32_t mode_pa_lo;            /* 64B-aligned PA of GhciDisplayModeDesc [31:0] */
	uint32_t mode_pa_hi;            /* [63:32] */
	uint32_t comp_pa_lo;
	uint32_t comp_pa_hi;
	uint32_t comp_val_lo;
	uint32_t comp_val_hi;
} GhciCmdDispSetMode;

/* CMD_DISP_QUERY_STATE (0x53): 9 dwords (36 bytes) */
typedef struct GhciCmdDispQueryState {
	uint32_t header;                /* opcode: GHCI_CMD_DISP_QUERY_STATE, dwords: 9, flags */
	uint32_t display_id;
	uint32_t dst_pa_lo;             /* 64B-aligned PA for GhciDisplayState [31:0] */
	uint32_t dst_pa_hi;             /* [63:32] */
	uint32_t dst_bytes;             /* >= 128 and multiple of 64 */
	uint32_t comp_pa_lo;
	uint32_t comp_pa_hi;
	uint32_t comp_val_lo;
	uint32_t comp_val_hi;
} GhciCmdDispQueryState;

/* CMD_DISP_SET_CURSOR (0x54): 4 dwords (16 bytes) */
#define GHCI_DISP_CURSOR_SHOW           (1u << 0)

typedef struct GhciCmdDispSetCursor {
	uint32_t header;                /* opcode: GHCI_CMD_DISP_SET_CURSOR, dwords: 4, flags: 0 */
	uint32_t display_id;
	uint32_t pos_xy;                /* [15:0] int16_t x, [31:16] int16_t y */
	uint32_t ctrl;                  /* [0] CURSOR_SHOW, [31:1] reserved (0) */
} GhciCmdDispSetCursor;

/* CMD_DISP_QUERY_MODES (0x55): 9 dwords (36 bytes) */
typedef struct GhciCmdDispQueryModes {
	uint32_t header;                /* opcode: GHCI_CMD_DISP_QUERY_MODES, dwords: 9, flags */
	uint32_t display_id;
	uint32_t dst_pa_lo;             /* 64B-aligned PA for header + GhciDisplayModeDesc[] */
	uint32_t dst_pa_hi;
	uint32_t max_modes;             /* Max mode descriptors that fit after 64B header */
	uint32_t comp_pa_lo;
	uint32_t comp_pa_hi;
	uint32_t comp_val_lo;
	uint32_t comp_val_hi;
} GhciCmdDispQueryModes;

/* CMD_DISP_EVENT_SETUP (0x56): 7 dwords (28 bytes) */
#define GHCI_DISP_EVENT_FLAG_ENABLE     (1u << 0)
#define GHCI_DISP_EVENT_CFG_IRQ_ENABLE  (1u << 20) /* Raise IRQ_DISPLAY after event record becomes visible */

typedef struct GhciCmdDispEventSetup {
	uint32_t header;                /* opcode: GHCI_CMD_DISP_EVENT_SETUP, dwords: 7, flags */
	uint32_t display_id;
	uint32_t event_ring_pa_lo;      /* 64B-aligned PA when ENABLE == 1 */
	uint32_t event_ring_pa_hi;
	uint32_t ring_cfg;              /* [15:0] capacity_entries, [19:16] event_enable_mask, [20] irq_enable, [31:21] 0 */
	uint32_t comp_pa_lo;            /* 8B-aligned PA for 64-bit setup_next_seq */
	uint32_t comp_pa_hi;
} GhciCmdDispEventSetup;

/* CMD_DISP_I2C_XFER (0x57): 10 dwords (40 bytes) */
typedef struct GhciCmdDispI2cXfer {
	uint32_t header;                /* opcode: GHCI_CMD_DISP_I2C_XFER, dwords: 10, flags */
	uint32_t display_id;
	uint32_t addr_cfg;              /* [6:0] slave_addr_7b, [15:8] reg_offset, [23:16] segment */
	uint32_t xfer_bytes;            /* 1..256 */
	uint32_t buf_pa_lo;             /* 4B-aligned PA of GhciDisplayI2cBufHeader + payload */
	uint32_t buf_pa_hi;
	uint32_t comp_pa_lo;
	uint32_t comp_pa_hi;
	uint32_t comp_val_lo;
	uint32_t comp_val_hi;
} GhciCmdDispI2cXfer;

/* CMD_DISP_COMMIT (0x58): 24 dwords (96 bytes) */
#define GHCI_COMMIT_PRIMARY                     (1u << 0)
#define GHCI_COMMIT_UNDERLAY                    (1u << 1)
#define GHCI_COMMIT_UNDERLAY_ENABLE             (1u << 2)
#define GHCI_COMMIT_RECORD_ENABLE               (1u << 3)
#define GHCI_COMMIT_WAIT_GPU_IDLE               (1u << 4)
#define GHCI_COMMIT_RECORD_IRQ                  (1u << 5)
#define GHCI_COMMIT_OVER_PRIMARY                (1u << 6)
#define GHCI_COMMIT_FLAGS_VALID_MASK            0x7Fu

/* CMD_DISP_COMMIT.primary_format (dword 9) */
#define GHCI_COMMIT_PRIMARY_FMT_SHIFT           0u
#define GHCI_COMMIT_PRIMARY_FMT_WIDTH           8u
#define GHCI_COMMIT_PRIMARY_FMT_MASK            0x000000FFu
#define GHCI_COMMIT_PRIMARY_ALPHA_SHIFT         8u
#define GHCI_COMMIT_PRIMARY_ALPHA_WIDTH         1u
#define GHCI_COMMIT_PRIMARY_ALPHA_PREMULTIPLIED (1u << 8)
#define GHCI_COMMIT_PRIMARY_FORMAT_VALID_MASK   0x000001FFu

#define GHCI_COMMIT_PRIMARY_FORMAT_PACK(fmt, alpha_premul) \
	(((uint32_t)(fmt) & GHCI_COMMIT_PRIMARY_FMT_MASK) | \
	 ((alpha_premul) ? GHCI_COMMIT_PRIMARY_ALPHA_PREMULTIPLIED : 0u))
#define GHCI_COMMIT_PRIMARY_FORMAT_ID(v) \
	(((uint32_t)(v) >> GHCI_COMMIT_PRIMARY_FMT_SHIFT) & 0xFFu)
#define GHCI_COMMIT_PRIMARY_FORMAT_ALPHA(v) \
	(((uint32_t)(v) >> GHCI_COMMIT_PRIMARY_ALPHA_SHIFT) & 1u)

/* CMD_DISP_COMMIT.video_format (dword 16) and GhciDisplayState.video_format */
#define GHCI_VIDEO_FMT_ID_SHIFT                 0u
#define GHCI_VIDEO_FMT_ID_WIDTH                 8u
#define GHCI_VIDEO_FMT_ID_MASK                  0x000000FFu
#define GHCI_VIDEO_FMT_MATRIX_SHIFT             8u
#define GHCI_VIDEO_FMT_MATRIX_WIDTH             2u
#define GHCI_VIDEO_FMT_MATRIX_MASK              (0x3u << 8)
#define GHCI_VIDEO_FMT_FULL_RANGE_SHIFT         10u
#define GHCI_VIDEO_FMT_FULL_RANGE_WIDTH         1u
#define GHCI_VIDEO_FMT_FULL_RANGE               (1u << 10)
#define GHCI_VIDEO_FMT_CHROMA_X_CENTRE_SHIFT    11u
#define GHCI_VIDEO_FMT_CHROMA_X_CENTRE_WIDTH    1u
#define GHCI_VIDEO_FMT_CHROMA_X_CENTRE          (1u << 11)
#define GHCI_VIDEO_FMT_CHROMA_Y_TOP_SHIFT       12u
#define GHCI_VIDEO_FMT_CHROMA_Y_TOP_WIDTH       1u
#define GHCI_VIDEO_FMT_CHROMA_Y_TOP             (1u << 12)
#define GHCI_VIDEO_FMT_LAYOUT_SHIFT             16u
#define GHCI_VIDEO_FMT_LAYOUT_WIDTH             4u
#define GHCI_VIDEO_FMT_LAYOUT_MASK              (0xFu << 16)
#define GHCI_VIDEO_FMT_VALID_MASK               0x000F1FFFu

#define GHCI_VIDEO_MATRIX_BT601                 0u
#define GHCI_VIDEO_MATRIX_BT709                 1u

#define GHCI_VIDEO_LAYOUT_LINEAR                0u

#define GHCI_VIDEO_FORMAT_PACK(fmt, matrix, full_range, chroma_x_centre, chroma_y_top, layout) \
	(((uint32_t)(fmt) & 0xFFu) | \
	 (((uint32_t)(matrix) & 0x3u) << GHCI_VIDEO_FMT_MATRIX_SHIFT) | \
	 ((full_range) ? GHCI_VIDEO_FMT_FULL_RANGE : 0u) | \
	 ((chroma_x_centre) ? GHCI_VIDEO_FMT_CHROMA_X_CENTRE : 0u) | \
	 ((chroma_y_top) ? GHCI_VIDEO_FMT_CHROMA_Y_TOP : 0u) | \
	 (((uint32_t)(layout) & 0xFu) << GHCI_VIDEO_FMT_LAYOUT_SHIFT))
#define GHCI_VIDEO_FORMAT_ID(v) \
	(((uint32_t)(v) >> GHCI_VIDEO_FMT_ID_SHIFT) & 0xFFu)
#define GHCI_VIDEO_FORMAT_MATRIX(v) \
	(((uint32_t)(v) >> GHCI_VIDEO_FMT_MATRIX_SHIFT) & 0x3u)
#define GHCI_VIDEO_FORMAT_FULL_RANGE(v) \
	(((uint32_t)(v) >> GHCI_VIDEO_FMT_FULL_RANGE_SHIFT) & 1u)
#define GHCI_VIDEO_FORMAT_CHROMA_X_CENTRE(v) \
	(((uint32_t)(v) >> GHCI_VIDEO_FMT_CHROMA_X_CENTRE_SHIFT) & 1u)
#define GHCI_VIDEO_FORMAT_CHROMA_Y_TOP(v) \
	(((uint32_t)(v) >> GHCI_VIDEO_FMT_CHROMA_Y_TOP_SHIFT) & 1u)
#define GHCI_VIDEO_FORMAT_LAYOUT(v) \
	(((uint32_t)(v) >> GHCI_VIDEO_FMT_LAYOUT_SHIFT) & 0xFu)

/* Packed 16-bit coordinate/extent pairs (dwords 17..20 and GhciDisplayState 0x9C..0xA8) */
#define GHCI_DISP_XY_LO_SHIFT                   0u
#define GHCI_DISP_XY_LO_WIDTH                   16u
#define GHCI_DISP_XY_LO_MASK                    0x0000FFFFu
#define GHCI_DISP_XY_HI_SHIFT                   16u
#define GHCI_DISP_XY_HI_WIDTH                   16u
#define GHCI_DISP_XY_HI_MASK                    0xFFFF0000u

#define GHCI_DISP_PACK_U16_PAIR(lo, hi) \
	(((uint32_t)(uint16_t)(lo) & 0xFFFFu) | \
	 (((uint32_t)(uint16_t)(hi) & 0xFFFFu) << 16))
#define GHCI_DISP_PACK_S16_PAIR(x, y) \
	(((uint32_t)(uint16_t)(int16_t)(x)) | \
	 (((uint32_t)(uint16_t)(int16_t)(y)) << 16))
#define GHCI_DISP_UNPACK_U16_LO(v) \
	((uint16_t)((uint32_t)(v) & 0xFFFFu))
#define GHCI_DISP_UNPACK_U16_HI(v) \
	((uint16_t)(((uint32_t)(v) >> 16) & 0xFFFFu))
#define GHCI_DISP_UNPACK_S16_LO(v) \
	((int16_t)(uint16_t)((uint32_t)(v) & 0xFFFFu))
#define GHCI_DISP_UNPACK_S16_HI(v) \
	((int16_t)(uint16_t)(((uint32_t)(v) >> 16) & 0xFFFFu))

#define GHCI_COMMIT_SRC_POS_PACK(x, y)          GHCI_DISP_PACK_U16_PAIR((x), (y))
#define GHCI_COMMIT_SRC_POS_X(v)                GHCI_DISP_UNPACK_U16_LO(v)
#define GHCI_COMMIT_SRC_POS_Y(v)                GHCI_DISP_UNPACK_U16_HI(v)
#define GHCI_COMMIT_SRC_SIZE_PACK(w, h)         GHCI_DISP_PACK_U16_PAIR((w), (h))
#define GHCI_COMMIT_SRC_SIZE_W(v)               GHCI_DISP_UNPACK_U16_LO(v)
#define GHCI_COMMIT_SRC_SIZE_H(v)               GHCI_DISP_UNPACK_U16_HI(v)
#define GHCI_COMMIT_DST_POS_PACK(x, y)          GHCI_DISP_PACK_S16_PAIR((x), (y))
#define GHCI_COMMIT_DST_POS_X(v)                GHCI_DISP_UNPACK_S16_LO(v)
#define GHCI_COMMIT_DST_POS_Y(v)                GHCI_DISP_UNPACK_S16_HI(v)
#define GHCI_COMMIT_DST_SIZE_PACK(w, h)         GHCI_DISP_PACK_U16_PAIR((w), (h))
#define GHCI_COMMIT_DST_SIZE_W(v)               GHCI_DISP_UNPACK_U16_LO(v)
#define GHCI_COMMIT_DST_SIZE_H(v)               GHCI_DISP_UNPACK_U16_HI(v)

typedef struct GhciCmdDispCommit {
	uint32_t header;                /* opcode: GHCI_CMD_DISP_COMMIT, dwords: 24, flags: 0 */
	uint32_t display_id;
	uint32_t flags;                 /* GHCI_COMMIT_* */
	uint32_t value;                 /* [30:0] flip_cookie; [31] reserved (0 on input) */
	uint32_t record_pa_lo;          /* 16-byte GhciFlipRecord physical address [31:0] (8B aligned) */
	uint32_t record_pa_hi;          /* [63:32] */
	uint32_t primary_base_lo;       /* Plane 0 physical scanout base [31:0] (64B aligned) */
	uint32_t primary_base_hi;       /* [63:32] */
	uint32_t primary_stride_bytes;  /* Plane 0 line stride in bytes (> 0, 64B aligned) */
	uint32_t primary_format;        /* [7:0] GhciFormat ID, [8] ALPHA_PREMULTIPLIED, [31:9] 0 */
	uint32_t luma_base_lo;          /* Underlay Y plane physical address [31:0] (64B aligned) */
	uint32_t luma_base_hi;          /* [63:32] */
	uint32_t chroma_base_lo;        /* Underlay CbCr plane physical address [31:0] (64B aligned) */
	uint32_t chroma_base_hi;        /* [63:32] */
	uint32_t luma_stride_bytes;     /* Y plane stride in bytes (64B aligned, >= src_x + src_w) */
	uint32_t chroma_stride_bytes;   /* CbCr plane stride in bytes (64B aligned, >= src_x + src_w) */
	uint32_t video_format;          /* GHCI_VIDEO_FORMAT_PACK(...) */
	uint32_t src_pos;               /* [15:0] x, [31:16] y in luma samples (both even) */
	uint32_t src_size;              /* [15:0] width, [31:16] height in luma samples (both even, >= 2) */
	uint32_t dst_pos;               /* [15:0] int16_t x, [31:16] int16_t y in display pixels */
	uint32_t dst_size;              /* [15:0] width, [31:16] height in display pixels (both >= 1) */
	uint32_t reserved[3];           /* Must be 0 */
} GhciCmdDispCommit;

/* CMD_DISP_QUERY_PLANES (0x59): 9 dwords (36 bytes) */
typedef struct GhciCmdDispQueryPlanes {
	uint32_t header;                /* opcode: GHCI_CMD_DISP_QUERY_PLANES, dwords: 9, flags */
	uint32_t display_id;
	uint32_t dst_pa_lo;             /* 64B-aligned PA for GhciDisplayPlaneCaps [31:0] */
	uint32_t dst_pa_hi;             /* [63:32] */
	uint32_t dst_bytes;             /* >= 64 and multiple of 64 */
	uint32_t comp_pa_lo;            /* 8B-aligned PA for completion writeback [31:0] */
	uint32_t comp_pa_hi;            /* [63:32] */
	uint32_t comp_val_lo;           /* Completion value [31:0] */
	uint32_t comp_val_hi;           /* Completion value [63:32] ([63:56] must be 0 if COMP_WRITE) */
} GhciCmdDispQueryPlanes;

#if defined(__cplusplus) && __cplusplus >= 201103L
#define GHCI_STATIC_ASSERT(cond, msg) static_assert(cond, msg)
#elif defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
#define GHCI_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#endif

#ifdef GHCI_STATIC_ASSERT
GHCI_STATIC_ASSERT(sizeof(GhciVertexAttribute) == 4, "GhciVertexAttribute must be 4 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciPipelineState) == 128, "GhciPipelineState must be 128 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciTextureDescriptor) == 32, "GhciTextureDescriptor must be 32 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciSamplerDescriptor) == 16, "GhciSamplerDescriptor must be 16 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciBufferDescriptor) == 16, "GhciBufferDescriptor must be 16 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciColorAttachmentDesc) == 16, "GhciColorAttachmentDesc must be 16 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciDepthStencilAttachmentDesc) == 16, "GhciDepthStencilAttachmentDesc must be 16 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciResolveAttachmentDesc) == 16, "GhciResolveAttachmentDesc must be 16 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciRenderPassDesc) == 192, "GhciRenderPassDesc must be 192 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciVertexBufferBinding) == 16, "GhciVertexBufferBinding must be 16 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdBindPipeline) == 12, "GhciCmdBindPipeline must be 12 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdBindVertexBuffers) == 8, "GhciCmdBindVertexBuffers must be 8 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdBindIndexBuffer) == 16, "GhciCmdBindIndexBuffer must be 16 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdBindDescriptorTable) == 16, "GhciCmdBindDescriptorTable must be 16 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdSetViewport) == 28, "GhciCmdSetViewport must be 28 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdSetScissor) == 20, "GhciCmdSetScissor must be 20 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdSetDynamicState) == 24, "GhciCmdSetDynamicState must be 24 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdDraw) == 20, "GhciCmdDraw must be 20 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdDrawIndexed) == 24, "GhciCmdDrawIndexed must be 24 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdDrawIndirect) == 28, "GhciCmdDrawIndirect must be 28 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdDrawIndirectCount) == 32, "GhciCmdDrawIndirectCount must be 32 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdDrawMeshTasks) == 16, "GhciCmdDrawMeshTasks must be 16 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdDispatch) == 16, "GhciCmdDispatch must be 16 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdDispatchIndirect) == 24, "GhciCmdDispatchIndirect must be 24 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdBarrier) == 16, "GhciCmdBarrier must be 16 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdExecuteCommands) == 16, "GhciCmdExecuteCommands must be 16 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdFence) == 24, "GhciCmdFence must be 24 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdQuery) == 16, "GhciCmdQuery must be 16 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdWriteMem) == 20, "GhciCmdWriteMem must be 20 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciVmPtMemInfo) == 64, "GhciVmPtMemInfo must be 64 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdVmQueryPtMem) == 20, "GhciCmdVmQueryPtMem must be 20 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdMmuEnable) == 24, "GhciCmdMmuEnable must be 24 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciVmMapComp) == 32, "GhciVmMapComp must be 32 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdVmMap) == 64, "GhciCmdVmMap must be 64 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciVmUnmapEntry) == 16, "GhciVmUnmapEntry must be 16 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciVmUnmapComp) == 16, "GhciVmUnmapComp must be 16 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdVmUnmap) == 48, "GhciCmdVmUnmap must be 48 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdSessionOpen) == 24, "GhciCmdSessionOpen must be 24 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdSessionClose) == 8, "GhciCmdSessionClose must be 8 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdBindSession) == 8, "GhciCmdBindSession must be 8 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdFaultLogSetup) == 28, "GhciCmdFaultLogSetup must be 28 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciFaultRecord) == 32, "GhciFaultRecord must be 32 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdQueryCaps) == 20, "GhciCmdQueryCaps must be 20 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdBeginRenderPass) == 40, "GhciCmdBeginRenderPass must be 40 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdEndRenderPass) == 4, "GhciCmdEndRenderPass must be 4 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdLoadConst) == 12, "GhciCmdLoadConst must be 12 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdWaitFence) == 20, "GhciCmdWaitFence must be 20 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdWriteTimestamp) == 16, "GhciCmdWriteTimestamp must be 16 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdCopyBuffer) == 32, "GhciCmdCopyBuffer must be 32 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdCopyImage) == 44, "GhciCmdCopyImage must be 44 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdBlit) == 48, "GhciCmdBlit must be 48 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdFillBuffer) == 20, "GhciCmdFillBuffer must be 20 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdResolveImage) == 44, "GhciCmdResolveImage must be 44 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdCopyBufferToImage) == 40, "GhciCmdCopyBufferToImage must be 40 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdCopyImageToBuffer) == 40, "GhciCmdCopyImageToBuffer must be 40 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciDisplayModeDesc) == 64, "GhciDisplayModeDesc must be 64 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciDisplayState) == 192, "GhciDisplayState must be 192 bytes");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, struct_bytes) == 0x00, "GhciDisplayState.struct_bytes offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, reserved0) == 0x04, "GhciDisplayState.reserved0 offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, state_flags) == 0x06, "GhciDisplayState.state_flags offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, display_id) == 0x08, "GhciDisplayState.display_id offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, scanout_format) == 0x0C, "GhciDisplayState.scanout_format offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, dc_id) == 0x0D, "GhciDisplayState.dc_id offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, event_status) == 0x0E, "GhciDisplayState.event_status offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, frame_count) == 0x10, "GhciDisplayState.frame_count offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, current_line) == 0x14, "GhciDisplayState.current_line offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, reserved1) == 0x16, "GhciDisplayState.reserved1 offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, last_flip_cookie_primary) == 0x18, "GhciDisplayState.last_flip_cookie_primary offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, last_flip_cookie_cursor) == 0x1C, "GhciDisplayState.last_flip_cookie_cursor offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, active_fb_base) == 0x20, "GhciDisplayState.active_fb_base offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, active_fb_stride_bytes) == 0x28, "GhciDisplayState.active_fb_stride_bytes offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, cursor_pos) == 0x2C, "GhciDisplayState.cursor_pos offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, last_event_seq) == 0x30, "GhciDisplayState.last_event_seq offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, snapshot_timestamp) == 0x38, "GhciDisplayState.snapshot_timestamp offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, active_mode) == 0x40, "GhciDisplayState.active_mode offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, luma_base) == 0x80, "GhciDisplayState.luma_base offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, chroma_base) == 0x88, "GhciDisplayState.chroma_base offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, luma_stride_bytes) == 0x90, "GhciDisplayState.luma_stride_bytes offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, chroma_stride_bytes) == 0x94, "GhciDisplayState.chroma_stride_bytes offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, video_format) == 0x98, "GhciDisplayState.video_format offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, src_pos) == 0x9C, "GhciDisplayState.src_pos offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, src_size) == 0xA0, "GhciDisplayState.src_size offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, dst_pos) == 0xA4, "GhciDisplayState.dst_pos offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, dst_size) == 0xA8, "GhciDisplayState.dst_size offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayState, reserved2) == 0xAC, "GhciDisplayState.reserved2 offset");
GHCI_STATIC_ASSERT(sizeof(GhciDisplayPlaneCaps) == 64, "GhciDisplayPlaneCaps must be 64 bytes");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayPlaneCaps, struct_bytes) == 0x00, "GhciDisplayPlaneCaps.struct_bytes offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayPlaneCaps, plane_flags) == 0x04, "GhciDisplayPlaneCaps.plane_flags offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayPlaneCaps, max_src_w) == 0x08, "GhciDisplayPlaneCaps.max_src_w offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayPlaneCaps, max_src_h) == 0x0A, "GhciDisplayPlaneCaps.max_src_h offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayPlaneCaps, max_dst_w) == 0x0C, "GhciDisplayPlaneCaps.max_dst_w offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayPlaneCaps, max_dst_h) == 0x0E, "GhciDisplayPlaneCaps.max_dst_h offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayPlaneCaps, max_up_q8) == 0x10, "GhciDisplayPlaneCaps.max_up_q8 offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayPlaneCaps, max_down_q8) == 0x12, "GhciDisplayPlaneCaps.max_down_q8 offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayPlaneCaps, scale_clock_khz) == 0x14, "GhciDisplayPlaneCaps.scale_clock_khz offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayPlaneCaps, max_fetch_vram_mib_s) == 0x18, "GhciDisplayPlaneCaps.max_fetch_vram_mib_s offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayPlaneCaps, max_fetch_host_mib_s) == 0x1C, "GhciDisplayPlaneCaps.max_fetch_host_mib_s offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayPlaneCaps, formats) == 0x20, "GhciDisplayPlaneCaps.formats offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayPlaneCaps, colour_flags) == 0x28, "GhciDisplayPlaneCaps.colour_flags offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayPlaneCaps, layout_flags) == 0x2C, "GhciDisplayPlaneCaps.layout_flags offset");
GHCI_STATIC_ASSERT(offsetof(GhciDisplayPlaneCaps, reserved) == 0x30, "GhciDisplayPlaneCaps.reserved offset");
GHCI_STATIC_ASSERT(sizeof(GhciDisplayModesHeader) == 64, "GhciDisplayModesHeader must be 64 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciDisplayEventRecord) == 32, "GhciDisplayEventRecord must be 32 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciDisplayI2cBufHeader) == 4, "GhciDisplayI2cBufHeader must be 4 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciFlipRecord) == 16, "GhciFlipRecord must be 16 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdDispSet) == 24, "GhciCmdDispSet must be 24 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdFlip) == 40, "GhciCmdFlip must be 40 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdDispSetMode) == 32, "GhciCmdDispSetMode must be 32 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdDispQueryState) == 36, "GhciCmdDispQueryState must be 36 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdDispSetCursor) == 16, "GhciCmdDispSetCursor must be 16 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdDispQueryModes) == 36, "GhciCmdDispQueryModes must be 36 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdDispEventSetup) == 28, "GhciCmdDispEventSetup must be 28 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdDispI2cXfer) == 40, "GhciCmdDispI2cXfer must be 40 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdDispCommit) == 96, "GhciCmdDispCommit must be 96 bytes");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, header) == 0x00, "GhciCmdDispCommit.header offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, display_id) == 0x04, "GhciCmdDispCommit.display_id offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, flags) == 0x08, "GhciCmdDispCommit.flags offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, value) == 0x0C, "GhciCmdDispCommit.value offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, record_pa_lo) == 0x10, "GhciCmdDispCommit.record_pa_lo offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, record_pa_hi) == 0x14, "GhciCmdDispCommit.record_pa_hi offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, primary_base_lo) == 0x18, "GhciCmdDispCommit.primary_base_lo offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, primary_base_hi) == 0x1C, "GhciCmdDispCommit.primary_base_hi offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, primary_stride_bytes) == 0x20, "GhciCmdDispCommit.primary_stride_bytes offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, primary_format) == 0x24, "GhciCmdDispCommit.primary_format offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, luma_base_lo) == 0x28, "GhciCmdDispCommit.luma_base_lo offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, luma_base_hi) == 0x2C, "GhciCmdDispCommit.luma_base_hi offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, chroma_base_lo) == 0x30, "GhciCmdDispCommit.chroma_base_lo offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, chroma_base_hi) == 0x34, "GhciCmdDispCommit.chroma_base_hi offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, luma_stride_bytes) == 0x38, "GhciCmdDispCommit.luma_stride_bytes offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, chroma_stride_bytes) == 0x3C, "GhciCmdDispCommit.chroma_stride_bytes offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, video_format) == 0x40, "GhciCmdDispCommit.video_format offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, src_pos) == 0x44, "GhciCmdDispCommit.src_pos offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, src_size) == 0x48, "GhciCmdDispCommit.src_size offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, dst_pos) == 0x4C, "GhciCmdDispCommit.dst_pos offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, dst_size) == 0x50, "GhciCmdDispCommit.dst_size offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispCommit, reserved) == 0x54, "GhciCmdDispCommit.reserved offset");
GHCI_STATIC_ASSERT(sizeof(GhciCmdDispQueryPlanes) == 36, "GhciCmdDispQueryPlanes must be 36 bytes");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispQueryPlanes, header) == 0x00, "GhciCmdDispQueryPlanes.header offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispQueryPlanes, display_id) == 0x04, "GhciCmdDispQueryPlanes.display_id offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispQueryPlanes, dst_pa_lo) == 0x08, "GhciCmdDispQueryPlanes.dst_pa_lo offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispQueryPlanes, dst_pa_hi) == 0x0C, "GhciCmdDispQueryPlanes.dst_pa_hi offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispQueryPlanes, dst_bytes) == 0x10, "GhciCmdDispQueryPlanes.dst_bytes offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispQueryPlanes, comp_pa_lo) == 0x14, "GhciCmdDispQueryPlanes.comp_pa_lo offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispQueryPlanes, comp_pa_hi) == 0x18, "GhciCmdDispQueryPlanes.comp_pa_hi offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispQueryPlanes, comp_val_lo) == 0x1C, "GhciCmdDispQueryPlanes.comp_val_lo offset");
GHCI_STATIC_ASSERT(offsetof(GhciCmdDispQueryPlanes, comp_val_hi) == 0x20, "GhciCmdDispQueryPlanes.comp_val_hi offset");
GHCI_STATIC_ASSERT(sizeof(GhciCmdDispatchBase) == 28, "GhciCmdDispatchBase must be 28 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciCmdBarrier2) == 40, "GhciCmdBarrier2 must be 40 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciYcbcrConversionDesc) == 64, "GhciYcbcrConversionDesc must be 64 bytes");
#ifndef FW_LINE_BYTES
GHCI_STATIC_ASSERT(sizeof(GhciDepthStencilResolveDesc) == 16, "GhciDepthStencilResolveDesc must be 16 bytes");
GHCI_STATIC_ASSERT(sizeof(GhciRenderPassDescExt) == 256, "GhciRenderPassDescExt must be 256 bytes");
#endif
#undef GHCI_STATIC_ASSERT
#endif


#ifdef __cplusplus
}
#endif

#endif /* GHCI_CMD_H */
