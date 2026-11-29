/*
 * Lumiere GPU — WDDM 2.x KMD/UMD Private Driver Interface
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#ifndef GHCI_KMD_UMD_IFACE_H
#define GHCI_KMD_UMD_IFACE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GHCI_UMD_IFACE_MAGIC   0x47485549u /* "GHUI" */
#define GHCI_UMD_IFACE_VERSION 1u

/*
 * Private Adapter Data returned by DxgkDdiQueryAdapterInfo(DXGKQAITYPE_UMDRIVERPRIVATE)
 * and consumed by both Path A (ghci_vk.dll) and Path B (ghci_umd.dll).
 */
typedef struct GhciUmdAdapterInfo {
	uint32_t magic;              /* GHCI_UMD_IFACE_MAGIC */
	uint32_t version;            /* GHCI_UMD_IFACE_VERSION */
	uint32_t device_caps;        /* CMD_QUERY_CAPS Word 2 */
	uint32_t ext_cap_feature;    /* CMD_QUERY_CAPS Word 3 */
	uint32_t ext_cap_fmt0;       /* CMD_QUERY_CAPS Word 4 */
	uint32_t resident_warps;     /* CMD_QUERY_CAPS Word 5 */
	uint32_t native_isa_id;      /* CMD_QUERY_CAPS Word 6 */
	uint32_t gclk_hz;            /* CMD_QUERY_CAPS Word 7 */
	uint32_t shader_stages;      /* CMD_QUERY_CAPS Word 19 */
	uint32_t stage_limits;       /* CMD_QUERY_CAPS Word 20 */
	uint32_t desc_limits;        /* CMD_QUERY_CAPS Word 26 */
	uint32_t tex_limits;         /* CMD_QUERY_CAPS Word 27 */
	uint32_t timestamp_hz;       /* CMD_QUERY_CAPS Word 30 */
	uint32_t max_sessions;       /* CMD_QUERY_CAPS Word 14 [15:0] */
	uint32_t va_bits;            /* 32 or 40 */
	uint32_t pa_bits;            /* 40..48 */
	uint64_t vram_size_bytes;    /* Usable local VRAM (0 = UMA) */
	uint64_t aperture_size_bytes;
	uint8_t  mmu_enabled;        /* 1 = CAP_MMU, 0 = Flat (+ optional PROT) */
	uint8_t  prot_enabled;       /* 1 = CAP_PROT (when mmu_enabled == 0) */
	uint8_t  reserved[6];
} GhciUmdAdapterInfo;

/* Allocation usage flags in GhciUmdAllocationPriv */
#define GHCI_ALLOC_FLAG_VRAM          (1u << 0)
#define GHCI_ALLOC_FLAG_CPU_VISIBLE   (1u << 1)
#define GHCI_ALLOC_FLAG_COHERENT      (1u << 2)
#define GHCI_ALLOC_FLAG_WC            (1u << 3)
#define GHCI_ALLOC_FLAG_PRIMARY       (1u << 4)
#define GHCI_ALLOC_FLAG_CURSOR        (1u << 5)
#define GHCI_ALLOC_FLAG_CMD_BUFFER    (1u << 6)
#define GHCI_ALLOC_FLAG_SHADER_CODE   (1u << 7)

typedef struct GhciUmdAllocationPriv {
	uint32_t magic;              /* GHCI_UMD_IFACE_MAGIC */
	uint32_t flags;              /* GHCI_ALLOC_FLAG_* */
	uint64_t size_bytes;
	uint32_t format;             /* GhciFormat */
	uint32_t stride_bytes;       /* 64B-aligned for scanout */
	uint32_t width;
	uint32_t height;
} GhciUmdAllocationPriv;

/* Private context creation data */
#define GHCI_CTX_ENGINE_3D      0u
#define GHCI_CTX_ENGINE_COMPUTE 1u
#define GHCI_CTX_ENGINE_COPY    2u

typedef struct GhciUmdContextPriv {
	uint32_t magic;              /* GHCI_UMD_IFACE_MAGIC */
	uint32_t engine_type;        /* GHCI_CTX_ENGINE_* */
	uint32_t priority;           /* 0 = normal, 1 = high/compositor */
	uint32_t reserved;
} GhciUmdContextPriv;

/* Private command buffer submission header (DxgkDdiSubmitCommandVirtual / Render) */
#define GHCI_SUBMIT_FLAG_SECONDARY_VA (1u << 0)
#define GHCI_SUBMIT_FLAG_FLAT_INLINE  (1u << 1)

typedef struct GhciUmdSubmitPriv {
	uint32_t magic;              /* GHCI_UMD_IFACE_MAGIC */
	uint32_t flags;              /* GHCI_SUBMIT_FLAG_* */
	uint32_t command_dwords;     /* Number of 32-bit dwords in command stream */
	uint32_t reserved;
} GhciUmdSubmitPriv;

#ifdef __cplusplus
}
#endif

#endif /* GHCI_KMD_UMD_IFACE_H */
