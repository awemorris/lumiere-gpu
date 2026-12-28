/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * transfer.c: blitter µop helpers used by GHCI 1.0/1.1 transfer, clear,
 * and resolve commands.  Each blit writes every BLT register (CTRL.RESET
 * clears hardware state) and waits for completion.
 */

#include "fw.h"
#include "ghci_packets.h"
#include "ghci_regs.h"
#include "atg1_regs.h"

/* The STATE indices of the blitter's colour words above the first. */
#define XFER_S_BLT_COLOR1 0x00Cu

/*
 * Gives the BLT_OP bits of a pixel size (1, 2, 4, 8 or 16 bytes).
 */
uint32_t
fw_blt_pixel(
	uint32_t bytes)
{
	/* [9:8] 0 32 bits, 1 16, 2 64, 3 8; 128 bits are [13] with [9:8] 0. */
	switch (bytes) {
	case 1:
		return 3u << 8;
	case 2:
		return 1u << 8;
	case 4:
		return 0u;
	case 8:
		return 2u << 8;
	case 16:
		return 1u << 13;
	default:
		return 0u;
	}
}

/*
 * Builds one blit: every BLT word, then BLIT waiting for its end.
 */
void
fw_blt_emit(
	const struct fw_blt *blt)
{
	uint32_t index;

	fw_emit_set(GHCI_S_BLT_OP, blt->op);
	fw_emit_set(GHCI_S_BLT_DST_BASE, (uint32_t)blt->dst);
	fw_emit_set(GHCI_S_BLT_DST_BASE_HI, (uint32_t)(blt->dst >> 32));
	fw_emit_set(GHCI_S_BLT_DST_STRIDE, blt->dst_stride);
	fw_emit_set(GHCI_S_BLT_SRC_BASE, (uint32_t)blt->src);
	fw_emit_set(GHCI_S_BLT_SRC_BASE_HI, (uint32_t)(blt->src >> 32));
	fw_emit_set(GHCI_S_BLT_SRC_STRIDE, blt->src_stride);
	fw_emit_set(GHCI_S_BLT_DST_XY, blt->dst_xy);
	fw_emit_set(GHCI_S_BLT_SRC_XY, blt->src_xy);
	fw_emit_set(GHCI_S_BLT_SIZE, blt->size);
	fw_emit_set(GHCI_S_BLT_COLOR, blt->color[0]);
	fw_emit_set(GHCI_S_BLT_CLIP_MIN, blt->clip_min);
	fw_emit_set(GHCI_S_BLT_CLIP_MAX, blt->clip_max);
	fw_emit_set(GHCI_S_BLT_RESOLVE, blt->resolve);
	for (index = 1; index < 4u; index++)
		fw_emit_set(XFER_S_BLT_COLOR1 + index - 1u, blt->color[index]);

	/* BLIT, waiting for its end: the next command may read what it wrote. */
	fw_emit_op(GHCI_OP_BLIT, GHCI_BLIT_WAIT, NULL, 0);
}

/*
 * Builds the fill of a rectangle of one layer of an image: the texel's
 * bits (raw, up to 16 bytes), the bytes of each texel the blitter keeps
 * (KEEP, 32-bit texels), the samples (a multisampled image's rows hold
 * every sample of a texel side by side).
 */
void
fw_blt_fill_rect(
	uint64_t base,
	uint32_t stride,
	uint32_t texel_bytes,
	uint32_t samples,
	const uint32_t *rect,
	const uint32_t *raw,
	uint32_t keep)
{
	struct fw_blt blt;
	uint32_t index;
	uint32_t s;
	uint32_t max_w;
	uint32_t y_off;

	if (rect[2] == 0 || rect[3] == 0)
		return;

	s = samples ? samples : 1u;
	max_w = 32768u / s;
	y_off = 0u;
	while (y_off < rect[3]) {
		uint32_t ch = rect[3] - y_off;
		uint32_t x_off = 0u;
		uint32_t cur_y = rect[1] + y_off;
		if (ch > 0xFFFFu)
			ch = 0xFFFFu;
		while (x_off < rect[2]) {
			uint32_t cw = rect[2] - x_off;
			uint32_t by = cur_y;
			uint64_t sx = (uint64_t)(rect[0] + x_off) * s;
			if (cw > max_w)
				cw = max_w;
			memset(&blt, 0, sizeof(blt));
			blt.op = GHCI_BLT_FILL | fw_blt_pixel(texel_bytes) | (keep & 0xFu) << 16;
			blt.dst = base;
			if (by > 0xFFFFu || by + ch > 0x10000u) {
				blt.dst += (uint64_t)by * stride;
				by = 0u;
			}
			if (sx > 0xFFFFull || sx + (uint64_t)cw * s > 0x10000ull) {
				blt.dst += sx * texel_bytes;
				sx = 0ull;
			}
			blt.dst_stride = stride;
			blt.dst_xy = (by << 16) | (uint32_t)sx;
			blt.size = (ch << 16) | (cw * s);
			for (index = 0; index < 4u; index++)
				blt.color[index] = raw[index];
			fw_blt_emit(&blt);
			x_off += cw;
		}
		y_off += ch;
	}
}
