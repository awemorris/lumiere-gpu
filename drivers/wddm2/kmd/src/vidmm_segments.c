/*
 * Lumiere GPU — WDDM 2.x VidMm Memory Segment Layout
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "ghci_vidmm.h"

uint32_t
ghci_vidmm_get_segments(const GHCI_ADAPTER *a,
			GHCI_SEGMENT_DESC *out_segs,
			uint32_t max_segs)
{
	uint32_t count = 0;
	uint64_t ap_size;

	if (!a || !out_segs || max_segs == 0)
		return 0;

	ap_size = (a->host_limit > 0 && a->host_limit < (1ULL << 30)) ?
		  a->host_limit : (1ULL << 30);

	/* Segment 0: CPU-visible Aperture Segment */
	out_segs[count].segment_id = 0;
	out_segs[count].base_pa = 0;
	out_segs[count].size_bytes = ap_size;
	out_segs[count].is_aperture = 1;
	out_segs[count].cpu_visible = 1;
	out_segs[count].cache_coherent = 1;
	count++;

	/* Segment 1: Discrete Local VRAM (non-CPU-visible; BAR2 is boot-only) */
	if (a->vram_size > a->fw_vram_size && count < max_segs) {
		out_segs[count].segment_id = 1;
		out_segs[count].base_pa = a->vram_base;
		out_segs[count].size_bytes = a->vram_size - a->fw_vram_size;
		out_segs[count].is_aperture = 0;
		out_segs[count].cpu_visible = 0;
		out_segs[count].cache_coherent = 0;
		count++;
	}

	return count;
}
