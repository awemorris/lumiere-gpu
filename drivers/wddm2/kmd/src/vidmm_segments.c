/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * WDDM 2.x VidMm memory segment layout.
 */

#include "ghci_vidmm.h"

/*
 * Populates the VidMm memory segment descriptors for UMA or discrete adapters.
 */
uint32_t
ghci_vidmm_get_segments(
	const GHCI_ADAPTER *a,
	GHCI_SEGMENT_DESC *out_segs,
	uint32_t max_segs)
{
	uint32_t count;
	uint64_t ap_size;

	count = 0;

	/* Rejects null arguments or zero-capacity segment arrays. */
	if (a == NULL || out_segs == NULL || max_segs == 0)
		return 0;

	/* Caps the CPU-visible aperture segment at 1 GiB or effective_host_limit. */
	ap_size = (1ULL << 30);
	if (a->effective_host_limit > 0 && a->effective_host_limit < (1ULL << 30))
		ap_size = a->effective_host_limit;
	else if (a->host_limit > 0 && a->host_limit < (1ULL << 30))
		ap_size = a->host_limit;

	/* Describes Segment 0 as the CPU-visible coherent aperture. */
	out_segs[count].segment_id = 0;
	out_segs[count].base_pa = 0;
	out_segs[count].size_bytes = ap_size;
	out_segs[count].is_aperture = 1;
	out_segs[count].cpu_visible = 1;
	out_segs[count].cache_coherent = 1;
	count++;

	/* Describes Segment 1 as non-CPU-visible discrete VRAM when present. */
	if (a->vram_size > a->fw_vram_size && count < max_segs) {
		uint64_t base = a->vram_base;
		uint64_t size = a->vram_size;
		uint64_t vram_end = a->vram_base + a->vram_size;
		uint64_t fw_end = a->fw_vram_base + a->fw_vram_size;

		if (a->fw_vram_size != 0 && fw_end > a->vram_base && a->fw_vram_base < vram_end) {
			uint64_t pre = (a->fw_vram_base > a->vram_base) ? (a->fw_vram_base - a->vram_base) : 0;
			uint64_t post = (vram_end > fw_end) ? (vram_end - fw_end) : 0;

			if (post > pre) {
				base = fw_end;
				size = post;
			} else {
				size = pre;
			}
		}
		/* Exclude the KMD-owned MMU page-table VRAM carveout when present (§11.2). */
		if (a->vram_pt_pool_size != 0 &&
		    a->vram_pt_pool_base >= base &&
		    a->vram_pt_pool_base < base + size) {
			size = a->vram_pt_pool_base - base;
		}
		if (size != 0) {
			out_segs[count].segment_id = 1;
			out_segs[count].base_pa = base;
			out_segs[count].size_bytes = size;
			out_segs[count].is_aperture = 0;
			out_segs[count].cpu_visible = 0;
			out_segs[count].cache_coherent = 0;
			count++;
		}
	}

	/* Succeeded: returns the number of populated segments. */
	return count;
}
