/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * VidMm segments, paging, and flat-mode command validator.
 */

#ifndef GHCI_VIDMM_H
#define GHCI_VIDMM_H

#include "ghci_kmd.h"
#include "ghci_session.h"

/*
 * Memory segment descriptor reported to VidMm for UMA or discrete configurations.
 */
typedef struct GHCI_SEGMENT_DESC {
	uint32_t segment_id;
	uint64_t base_pa;
	uint64_t size_bytes;
	uint8_t is_aperture;
	uint8_t cpu_visible;
	uint8_t cache_coherent;
} GHCI_SEGMENT_DESC;

/*
 * Patch location entry for relocating physical addresses in flat command buffers.
 */
typedef struct GHCI_PATCH_LOC {
	uint32_t dword_offset;		/* Dword offset in command buffer */
	uint32_t patch_hi_offset;	/* Optional high-32-bit dword offset */
	uint64_t alloc_phys_addr;
	uint64_t alloc_offset;
	uint8_t split_64;
} GHCI_PATCH_LOC;

/* Queries segment layout for UMA or discrete adapters. */
uint32_t ghci_vidmm_get_segments(const GHCI_ADAPTER *a, GHCI_SEGMENT_DESC *out_segs, uint32_t max_segs);

/* Transfers a buffer via CMD_COPY_BUFFER under Session 0. */
NTSTATUS ghci_vidmm_paging_transfer(GHCI_ADAPTER *a, uint64_t src_pa, uint64_t dst_pa, uint32_t size_bytes);

/* Translates a VidMm page-table update into shadow VMA and CMD_VM_MAP/UNMAP. */
NTSTATUS ghci_vidmm_update_page_table(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm, uint64_t gpu_va, uint64_t phys, uint64_t size, uint32_t vm_flags, uint8_t valid);

/*
 * Deprecated: requires an adapter context (returns STATUS_INVALID_PARAMETER, W-10).
 * Use ghci_validate_flat_packets_ex(a, dwords, num_dwords).
 */
NTSTATUS ghci_validate_flat_packets(const uint32_t *dwords, uint32_t num_dwords);

/* Validates primary-ring / flat-mode command packets with full framing, cap, RP & span checks (W-10, W-36). */
NTSTATUS ghci_validate_flat_packets_ex(const GHCI_ADAPTER *a, const uint32_t *dwords, uint32_t num_dwords);

/* Patches physical allocation addresses into a flat-mode command buffer. */
NTSTATUS ghci_patch_flat_buffer(uint32_t *dwords, uint32_t num_dwords, const GHCI_PATCH_LOC *patches, uint32_t num_patches);
NTSTATUS ghci_patch_flat_buffer_ex(const GHCI_ADAPTER *a, uint32_t *dwords, uint32_t num_dwords, const GHCI_PATCH_LOC *patches, uint32_t num_patches);

#endif /* GHCI_VIDMM_H */
