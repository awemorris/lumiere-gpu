/* SPDX-License-Identifier: Zlib */
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_validate.h: Shared GHCI 1.0/1.1 primary-ring packet validator used by
 * the Linux kernel driver (ghci_ioctl.c) and compiled directly into the
 * userspace unit test (tests/test_ghci_validate.c, L-04/L-27/L-32).
 */

#ifndef GHCI_VALIDATE_H
#define GHCI_VALIDATE_H

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/overflow.h>
#include <linux/types.h>
#else
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#ifndef DIV_ROUND_UP
#define DIV_ROUND_UP(n, d) (((n) + (d) - 1u) / (d))
#endif
#ifndef ARRAY_SIZE
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#endif
#endif

#ifndef GHCI_CMD_H
#include "ghci_cmd.h"
#endif
#ifndef GHCI_REGS_H
#include "ghci_regs.h"
#endif

struct ghci_validate_ctx {
	bool is_v11;
	uint32_t dev_caps;
	uint32_t ext_feat;
	uint32_t ext_cap_feature2;
	uint32_t shader_stages;
	uint32_t max_viewports;
	uint32_t flat_addr_bits;
	uint64_t host_limit;
	uint64_t local_base;
	uint64_t local_size;
	uint64_t fw_local_base;
	uint64_t fw_local_size;
};

static inline bool ghci_validate_add_overflow_u64(uint64_t a, uint64_t b,
						  uint64_t *res)
{
#ifdef __KERNEL__
	return check_add_overflow(a, b, res);
#else
	return __builtin_add_overflow(a, b, res);
#endif
}

/*
 * Validates a flat-physical range [addr, addr + size) against §11.2 / §11.3:
 * must stay strictly inside either usable host memory [0, H) \ VRAM or usable
 * local VRAM [VRAM_BASE, VRAM_END) \ MEM_FW_VRAM without crossing boundaries.
 */
static inline bool ghci_validate_flat_span(const struct ghci_validate_ctx *ctx,
					   uint64_t addr, uint64_t size,
					   bool allow_vram)
{
	uint64_t end;
	uint64_t flat_limit;
	uint64_t host_end;

	if (!size)
		return true;
	if (ghci_validate_add_overflow_u64(addr, size, &end))
		return false;

	flat_limit = (ctx->flat_addr_bits >= 64u) ? ~0ULL :
		     (1ULL << ctx->flat_addr_bits);
	if (end > flat_limit)
		return false;

	/* Check local VRAM range first when local VRAM exists. */
	if (ctx->local_size != 0 &&
	    addr >= ctx->local_base &&
	    addr < ctx->local_base + ctx->local_size) {
		if (!allow_vram)
			return false;
		if (end > ctx->local_base + ctx->local_size)
			return false;
		/* Must not overlap permanently reserved MEM_FW_VRAM. */
		if (ctx->fw_local_size != 0 &&
		    addr < ctx->fw_local_base + ctx->fw_local_size &&
		    end > ctx->fw_local_base)
			return false;
		return true;
	}

	/* Otherwise must stay strictly within host range [0, host_end) \ VRAM. */
	host_end = flat_limit;
	if (ctx->host_limit != 0 && ctx->host_limit < host_end)
		host_end = ctx->host_limit;
	if (end > host_end)
		return false;
	if (ctx->local_size != 0 && end > ctx->local_base &&
	    addr < ctx->local_base + ctx->local_size)
		return false;

	return true;
}

static inline uint32_t ghci_validate_fmt_block_height(uint8_t fmt)
{
	/* BC1..BC7 (0x80..0x8F) and ETC2/EAC (0x90..0x99) are 4x4 blocks. */
	if ((fmt >= 0x80u && fmt <= 0x8Fu) || (fmt >= 0x90u && fmt <= 0x99u))
		return 4u;
	/* ASTC 2D LDR/sRGB/HDR (0xA0..0xCD): block height per §8.5. */
	if (fmt >= 0xA0u && fmt <= 0xCDu) {
		static const uint8_t astc_bh[14] = {
			4, 4, 5, 5, 5, 6, 5, 6, 8, 5, 6, 8, 10, 12
		};
		uint32_t idx;

		if (fmt <= 0xADu)
			idx = fmt - 0xA0u;
		else if (fmt <= 0xBBu)
			idx = fmt - 0xAEu;
		else if (fmt <= 0xC9u)
			idx = fmt - 0xBCu;
		else
			return 4u;
		if (idx < ARRAY_SIZE(astc_bh))
			return astc_bh[idx];
	}
	return 1u;
}

static inline bool ghci_validate_opcode_allowed(const struct ghci_validate_ctx *ctx,
						uint32_t hdr)
{
	uint32_t op = GHCI_HEADER_OPCODE(hdr);
	uint32_t flags = GHCI_HEADER_FLAGS(hdr);

	switch (op) {
	case GHCI_CMD_NOP:
	case GHCI_CMD_BIND_PIPELINE:
	case GHCI_CMD_BIND_VERTEX_BUFFERS:
	case GHCI_CMD_BIND_INDEX_BUFFER:
	case GHCI_CMD_BIND_DESCRIPTOR_TABLE:
	case GHCI_CMD_SET_VIEWPORT:
	case GHCI_CMD_SET_SCISSOR:
	case GHCI_CMD_SET_DYNAMIC_STATE:
	case GHCI_CMD_DRAW:
	case GHCI_CMD_DRAW_INDEXED:
	case GHCI_CMD_BEGIN_RENDER_PASS:
	case GHCI_CMD_END_RENDER_PASS:
	case GHCI_CMD_LOAD_CONST:
	case GHCI_CMD_DISPATCH:
	case GHCI_CMD_BARRIER:
	case GHCI_CMD_BEGIN_QUERY:
	case GHCI_CMD_END_QUERY:
	case GHCI_CMD_WRITE_MEM:
		return true;
	case GHCI_CMD_DISPATCH_BASE:
		return ctx->is_v11 && GHCI_DEV_CAP_NUM_SU(ctx->dev_caps) > 0;
	case GHCI_CMD_BARRIER2:
		return ctx->is_v11 &&
		       !!(ctx->ext_cap_feature2 & GHCI_CAP2_SYNC2);
	case GHCI_CMD_DRAW_INDIRECT:
		if (!(ctx->dev_caps & GHCI_DEV_CAP_INDIRECT_DRAW))
			return false;
		if ((flags & GHCI_DRAW_INDIRECT_HDR_FLAG_COUNT_BUFFER) &&
		    !(ctx->ext_cap_feature2 & GHCI_CAP2_DRAW_INDIRECT_COUNT))
			return false;
		return true;
	case GHCI_CMD_DISPATCH_INDIRECT:
		return !!(ctx->dev_caps & GHCI_DEV_CAP_INDIRECT_DRAW);
	case GHCI_CMD_DRAW_MESH_TASKS:
		return !!(ctx->dev_caps & GHCI_DEV_CAP_MESH_SHADER);
	case GHCI_CMD_COPY_BUFFER:
	case GHCI_CMD_COPY_IMAGE:
	case GHCI_CMD_BLIT:
	case GHCI_CMD_FILL_BUFFER:
	case GHCI_CMD_COPY_BUFFER_TO_IMAGE:
	case GHCI_CMD_COPY_IMAGE_TO_BUFFER:
		/* CP firmware emulates these in SW when GHCI_DEV_CAP_BLT == 0. */
		return true;
	case GHCI_CMD_RESOLVE_IMAGE:
		return !!(ctx->dev_caps & GHCI_DEV_CAP_MSAA);
	case GHCI_CMD_WRITE_TIMESTAMP:
		/* flags[0] == 1 writes host physical DMA directly (primary only). */
		return flags == 0u;
	default:
		return false;
	}
}

/*
 * Validates a primary-ring command stream against GHCI 1.0/1.1 framing rules,
 * capability gates, and (when check_flat_spans is true) §11.2/§11.3 flat
 * physical span bounds.
 */
static inline int ghci_validate_packets_ctx(const struct ghci_validate_ctx *ctx,
					    const uint32_t *pkts,
					    uint32_t dwords,
					    bool check_flat_spans)
{
	uint32_t max_vp = ctx->max_viewports ? ctx->max_viewports : 1u;
	uint32_t pos = 0;

	while (pos < dwords) {
		uint32_t hdr = pkts[pos];
		uint32_t op = GHCI_HEADER_OPCODE(hdr);
		uint32_t flags = GHCI_HEADER_FLAGS(hdr);
		uint32_t len = GHCI_HEADER_DWORDS(hdr);

		if (!len || len > dwords - pos)
			return -EINVAL;
		if (!ghci_validate_opcode_allowed(ctx, hdr))
			return -EPERM;

		switch (op) {
		case GHCI_CMD_NOP:
			if (flags != 0)
				return -EINVAL;
			break;
		case GHCI_CMD_BIND_PIPELINE: {
			uint64_t va;

			if (len != 3u || flags != 0)
				return -EINVAL;
			va = ((uint64_t)pkts[pos + 2] << 32) | pkts[pos + 1];
			if (va & 63u)
				return -EINVAL;
			if (check_flat_spans &&
			    !ghci_validate_flat_span(ctx, va, 256u, true))
				return -ERANGE;
			break;
		}
		case GHCI_CMD_BIND_VERTEX_BUFFERS: {
			uint32_t first, count, b;

			if (flags != 0 || len < 2u)
				return -EINVAL;
			first = pkts[pos + 1] & 0xFFFFu;
			count = pkts[pos + 1] >> 16;
			if (first + count > 16u || len != 2u + 4u * count)
				return -EINVAL;
			for (b = 0; b < count; b++) {
				uint64_t va = ((uint64_t)pkts[pos + 3 + 4 * b] << 32) |
					      pkts[pos + 2 + 4 * b];
				uint32_t sz = pkts[pos + 4 + 4 * b];
				uint32_t stride = pkts[pos + 5 + 4 * b];

				if (stride > 4095u &&
				    !(stride == 0xFFFFFFFFu && first + b < 4u))
					return -EINVAL;
				if (check_flat_spans && sz > 0 &&
				    !ghci_validate_flat_span(ctx, va, sz, true))
					return -ERANGE;
			}
			break;
		}
		case GHCI_CMD_BIND_INDEX_BUFFER: {
			uint64_t va;
			uint32_t idx_type;

			if (len != 4u || flags != 0)
				return -EINVAL;
			va = ((uint64_t)pkts[pos + 2] << 32) | pkts[pos + 1];
			idx_type = pkts[pos + 3] & 0xFFFFu;
			if ((pkts[pos + 3] >> 16) != 0 || idx_type > 1u)
				return -EINVAL;
			if (va & (idx_type ? 3u : 1u))
				return -EINVAL;
			if (check_flat_spans && va != 0 &&
			    !ghci_validate_flat_span(ctx, va,
						     idx_type ? 4u : 2u, true))
				return -ERANGE;
			break;
		}
		case GHCI_CMD_BIND_DESCRIPTOR_TABLE: {
			uint64_t va;
			uint32_t set_idx, size_16b;
			bool is_samp = !!(flags & 4u);

			if (len != 4u || (flags & ~7u) != 0)
				return -EINVAL;
			va = ((uint64_t)pkts[pos + 2] << 32) | pkts[pos + 1];
			set_idx = pkts[pos + 3] & 0xFFFFu;
			size_16b = pkts[pos + 3] >> 16;
			if (set_idx >= 8u)
				return -EINVAL;
			if (va & (is_samp ? 15u : 31u))
				return -EINVAL;
			if (va == 0 && size_16b != 0)
				return -EINVAL;
			if (check_flat_spans && va != 0) {
				uint64_t span = size_16b ?
					(uint64_t)size_16b * 16u : 16u;

				if (!ghci_validate_flat_span(ctx, va, span, true))
					return -ERANGE;
			}
			break;
		}
		case GHCI_CMD_SET_VIEWPORT: {
			uint32_t first = flags & 0xFu;
			uint32_t count = ((flags >> 4) & 0xFu) + 1u;
			bool set_cnt = !!(flags & GHCI_VP_FLAG_SET_COUNT);

			if (!ctx->is_v11 && flags != 0)
				return -EPERM;
			if ((flags & ~0x1FFu) != 0)
				return -EINVAL;
			if (len != 1u + 6u * count)
				return -EINVAL;
			if (first + count > max_vp || (set_cnt && first != 0))
				return -EINVAL;
			break;
		}
		case GHCI_CMD_SET_SCISSOR: {
			uint32_t first = flags & 0xFu;
			uint32_t count = ((flags >> 4) & 0xFu) + 1u;
			bool set_cnt = !!(flags & GHCI_VP_FLAG_SET_COUNT);

			if (!ctx->is_v11 && flags != 0)
				return -EPERM;
			if ((flags & ~0x1FFu) != 0)
				return -EINVAL;
			if (len != 1u + 4u * count)
				return -EINVAL;
			if (first + count > max_vp || (set_cnt && first != 0))
				return -EINVAL;
			break;
		}
		case GHCI_CMD_SET_DYNAMIC_STATE: {
			uint32_t state_id;

			if (len != 6u || flags != 0)
				return -EINVAL;
			state_id = pkts[pos + 1];
			if (!ctx->is_v11 &&
			    (state_id == GHCI_DYNAMIC_STATE_DEPTH_BOUNDS ||
			     (state_id >= GHCI_DYNAMIC_STATE_RASTER_EXT &&
			      state_id <= GHCI_DYNAMIC_STATE_YCBCR_TABLE)))
				return -EPERM;

			switch (state_id) {
			case 0x01u: /* DEPTH_BIAS */
			case 0x02u: /* BLEND_CONSTANTS */
			case 0x03u: /* STENCIL_PARAMS */
			case 0x04u: /* LINE_WIDTH */
				break;
			case GHCI_DYNAMIC_STATE_DEPTH_BOUNDS:
				if ((pkts[pos + 4] & ~0x103u) != 0 ||
				    pkts[pos + 5] != 0)
					return -EINVAL;
				if ((pkts[pos + 4] & 2u) &&
				    (pkts[pos + 4] & (1u << 8)) &&
				    !(ctx->ext_cap_feature2 &
				      GHCI_CAP2_DEPTH_BOUNDS))
					return -EPERM;
				break;
			case 0x07u ... 0x0Eu: /* BLEND_ATTACHMENT_0..7 */
				if (!(ctx->ext_feat & GHCI_EXT_FEAT_MRT_BLEND))
					return -EPERM;
				break;
			case 0x10u: { /* BORDER_COLOR_TABLE */
				uint64_t va = ((uint64_t)pkts[pos + 3] << 32) |
					      pkts[pos + 2];

				if ((va & 15u) || pkts[pos + 4] || pkts[pos + 5])
					return -EINVAL;
				if (check_flat_spans && va != 0 &&
				    !ghci_validate_flat_span(ctx, va, 256u, true))
					return -ERANGE;
				break;
			}
			case GHCI_DYNAMIC_STATE_RASTER_EXT:
			case GHCI_DYNAMIC_STATE_DEPTH_EXT:
			case GHCI_DYNAMIC_STATE_STENCIL_EXT:
				if (pkts[pos + 4] || pkts[pos + 5])
					return -EINVAL;
				break;
			case GHCI_DYNAMIC_STATE_PRIMITIVE_EXT: {
				uint32_t mask = pkts[pos + 2];
				uint32_t val = pkts[pos + 3];
				uint32_t topo = val & 7u;
				uint32_t adj = (val >> 4) & 0xFu;

				if ((mask & ~3u) || pkts[pos + 4] || pkts[pos + 5])
					return -EINVAL;
				if (mask & 1u) {
					if (adj != 0) {
						if (!(ctx->shader_stages &
						      GHCI_CAP_GEOMETRY_SHADER))
							return -EPERM;
						if (topo != 0 || adj < 6u || adj > 9u)
							return -EINVAL;
					} else {
						if (topo == 6u)
							return -EINVAL;
						if (topo == 7u &&
						    !(ctx->shader_stages &
						      GHCI_CAP_TESSELLATION))
							return -EPERM;
					}
				}
				break;
			}
			case GHCI_DYNAMIC_STATE_VERTEX_STRIDE:
				if ((pkts[pos + 2] & ~0xFu) ||
				    pkts[pos + 3] > 4095u ||
				    pkts[pos + 4] || pkts[pos + 5])
					return -EINVAL;
				break;
			case GHCI_DYNAMIC_STATE_VIEWPORT_SCISSOR_CNT: {
				uint32_t mask = pkts[pos + 2];
				uint32_t vpc = pkts[pos + 3] & 0xFFu;
				uint32_t scc = (pkts[pos + 3] >> 8) & 0xFFu;

				if ((mask & ~3u) || (pkts[pos + 3] >> 16) ||
				    pkts[pos + 4] || pkts[pos + 5])
					return -EINVAL;
				if ((mask & 1u) && (vpc == 0 || vpc > max_vp))
					return -EINVAL;
				if ((mask & 2u) && (scc == 0 || scc > max_vp))
					return -EINVAL;
				break;
			}
			case GHCI_DYNAMIC_STATE_YCBCR_TABLE: {
				uint64_t va = ((uint64_t)pkts[pos + 3] << 32) |
					      pkts[pos + 2];

				if (!(ctx->ext_cap_feature2 &
				      GHCI_CAP2_SAMPLER_YCBCR))
					return -EPERM;
				if ((va & 63u) || pkts[pos + 4] || pkts[pos + 5])
					return -EINVAL;
				if (check_flat_spans && va != 0 &&
				    !ghci_validate_flat_span(ctx, va, 1024u, true))
					return -ERANGE;
				break;
			}
			default:
				return -EINVAL;
			}
			break;
		}
		case GHCI_CMD_DRAW:
			if (len != 5u || flags != 0)
				return -EINVAL;
			break;
		case GHCI_CMD_DRAW_INDEXED:
			if (len != 6u || flags != 0)
				return -EINVAL;
			break;
		case GHCI_CMD_DRAW_INDIRECT: {
			bool indexed = !!(flags & GHCI_DRAW_INDIRECT_HDR_FLAG_INDEXED);
			bool has_cnt = !!(flags & GHCI_DRAW_INDIRECT_HDR_FLAG_COUNT_BUFFER);
			uint64_t buf_va, start_va;
			uint32_t off, cnt, stride;

			if ((flags & ~3u) != 0)
				return -EINVAL;
			if (len != (has_cnt ? 8u : 7u))
				return -EINVAL;
			buf_va = ((uint64_t)pkts[pos + 2] << 32) | pkts[pos + 1];
			off = pkts[pos + 3];
			cnt = pkts[pos + 4];
			stride = pkts[pos + 5];
			if (off & 3u)
				return -EINVAL;
			if (!has_cnt && pkts[pos + 6] != 0)
				return -EINVAL;
			if (cnt > 1u && ((stride & 3u) ||
					 stride < (indexed ? 20u : 16u)))
				return -EINVAL;
			if (has_cnt) {
				uint64_t cnt_va = ((uint64_t)pkts[pos + 7] << 32) |
						  pkts[pos + 6];

				if (cnt_va & 3u)
					return -EINVAL;
				if (check_flat_spans &&
				    !ghci_validate_flat_span(ctx, cnt_va, 4u, true))
					return -ERANGE;
			}
			if (check_flat_spans && cnt > 0) {
				uint64_t elem = indexed ? 20u : 16u;
				uint64_t span = (cnt == 1u) ? elem :
					((uint64_t)(cnt - 1u) * stride + elem);

				if (ghci_validate_add_overflow_u64(buf_va,
								   (uint64_t)off,
								   &start_va) ||
				    !ghci_validate_flat_span(ctx, start_va,
							     span, true))
					return -ERANGE;
			}
			break;
		}
		case GHCI_CMD_DRAW_MESH_TASKS:
			if (len != 4u || flags != 0)
				return -EINVAL;
			if (pkts[pos + 1] > 65535u || pkts[pos + 2] > 65535u ||
			    pkts[pos + 3] > 65535u)
				return -EINVAL;
			break;
		case GHCI_CMD_BEGIN_RENDER_PASS: {
			uint64_t rp_va;

			if (len != 10u || flags != 0)
				return -EINVAL;
			rp_va = ((uint64_t)pkts[pos + 2] << 32) | pkts[pos + 1];
			if ((rp_va & 63u) ||
			    (pkts[pos + 8] & ~(0x3FFu | (1u << 16))) ||
			    pkts[pos + 9] != 0)
				return -EINVAL;
			if (check_flat_spans &&
			    !ghci_validate_flat_span(ctx, rp_va, 256u, true))
				return -ERANGE;
			break;
		}
		case GHCI_CMD_END_RENDER_PASS:
			if (len != 1u || flags != 0)
				return -EINVAL;
			break;
		case GHCI_CMD_LOAD_CONST: {
			uint32_t off, cnt;

			if (len < 3u)
				return -EINVAL;
			off = pkts[pos + 1];
			cnt = pkts[pos + 2];
			if (len != 3u + cnt)
				return -EINVAL;
			if (flags & GHCI_LOAD_CONST_FLAG_INLINE_UBO) {
				if ((flags & ~GHCI_LOAD_CONST_FLAG_INLINE_UBO) ||
				    !ctx->is_v11 ||
				    !(ctx->ext_cap_feature2 &
				      GHCI_CAP2_INLINE_UNIFORM_BLOCK) ||
				    cnt == 0 || cnt > 64u)
					return -EPERM;
			} else if (flags != 0 || cnt == 0 || cnt > 32u) {
				return -EINVAL;
			}
			if ((uint64_t)off + cnt > 512u)
				return -EINVAL;
			break;
		}
		case GHCI_CMD_DISPATCH_INDIRECT: {
			uint64_t buf_va, start_va;
			uint32_t off;

			if (len != 6u || flags != 0)
				return -EINVAL;
			buf_va = ((uint64_t)pkts[pos + 2] << 32) | pkts[pos + 1];
			off = pkts[pos + 3];
			if ((off & 3u) || pkts[pos + 4] || pkts[pos + 5])
				return -EINVAL;
			if (check_flat_spans &&
			    (ghci_validate_add_overflow_u64(buf_va,
							    (uint64_t)off,
							    &start_va) ||
			     !ghci_validate_flat_span(ctx, start_va, 12u, true)))
				return -ERANGE;
			break;
		}
		case GHCI_CMD_DISPATCH_BASE: {
			uint32_t k;

			if (len != 7u || flags != 0)
				return -EINVAL;
			for (k = 0; k < 3u; k++) {
				uint64_t sum = (uint64_t)pkts[pos + 1 + k] +
					       (uint64_t)pkts[pos + 4 + k];
				if (sum > 65535u)
					return -EINVAL;
			}
			break;
		}
		case GHCI_CMD_DISPATCH:
			if (len != 4u || flags != 0)
				return -EINVAL;
			if (pkts[pos + 1] > 65535u || pkts[pos + 2] > 65535u ||
			    pkts[pos + 3] > 65535u)
				return -EINVAL;
			break;
		case GHCI_CMD_BARRIER:
			if (len != 4u || flags != 0)
				return -EINVAL;
			if ((pkts[pos + 1] & ~0x5FFu) ||
			    (pkts[pos + 2] & ~0x5FFu) ||
			    (pkts[pos + 3] & ~0xFFu))
				return -EINVAL;
			if (!ctx->is_v11 &&
			    (pkts[pos + 3] & GHCI_BARRIER_FLAG_INVAL_L2))
				return -EPERM;
			break;
		case GHCI_CMD_WRITE_TIMESTAMP: {
			uint64_t dst;

			if (len != 4u || flags != 0)
				return -EINVAL;
			dst = ((uint64_t)pkts[pos + 2] << 32) | pkts[pos + 1];
			if ((dst & 7u) || pkts[pos + 3] > 2u)
				return -EINVAL;
			if (check_flat_spans &&
			    !ghci_validate_flat_span(ctx, dst, 8u, true))
				return -ERANGE;
			break;
		}
		case GHCI_CMD_BEGIN_QUERY:
		case GHCI_CMD_END_QUERY: {
			uint64_t pool_va, slot_va;
			uint32_t qword, qidx, stride;

			if (len != 4u || flags != 0)
				return -EINVAL;
			pool_va = ((uint64_t)pkts[pos + 2] << 32) | pkts[pos + 1];
			qword = pkts[pos + 3];
			if ((pool_va & 7u) || (qword >> 26) != 0)
				return -EINVAL;
			qidx = qword & 0xFFFFFFu;
			stride = (qword & (1u << 25)) ? 16u : 8u;
			if (check_flat_spans &&
			    (ghci_validate_add_overflow_u64(pool_va,
							    (uint64_t)qidx * stride,
							    &slot_va) ||
			     !ghci_validate_flat_span(ctx, slot_va, stride, true)))
				return -ERANGE;
			break;
		}
		case GHCI_CMD_BARRIER2: {
			uint64_t s_stage, d_stage, s_acc, d_acc;

			if (len != 10u || flags != 0)
				return -EINVAL;
			s_stage = ((uint64_t)pkts[pos + 2] << 32) | pkts[pos + 1];
			d_stage = ((uint64_t)pkts[pos + 4] << 32) | pkts[pos + 3];
			s_acc = ((uint64_t)pkts[pos + 6] << 32) | pkts[pos + 5];
			d_acc = ((uint64_t)pkts[pos + 8] << 32) | pkts[pos + 7];
			if ((s_stage & ~GHCI_STAGE2_VALID_MASK) ||
			    (d_stage & ~GHCI_STAGE2_VALID_MASK) ||
			    (s_acc & ~GHCI_ACCESS2_VALID_MASK) ||
			    (d_acc & ~GHCI_ACCESS2_VALID_MASK) ||
			    (pkts[pos + 9] & ~0x1FFu))
				return -EINVAL;
			break;
		}
		case GHCI_CMD_WRITE_MEM: {
			uint32_t stage = flags & 3u;
			bool w64 = !!(flags & GHCI_WRITE_MEM_FLAG_64);
			bool flush = !!(flags & GHCI_WRITE_MEM_FLAG_FLUSH_CACHES);
			uint64_t dst;

			if (len != 5u || (flags & ~0xFu) || stage > 1u ||
			    (stage == 0u && flush))
				return -EINVAL;
			dst = ((uint64_t)pkts[pos + 2] << 32) | pkts[pos + 1];
			if (dst & (w64 ? 7u : 3u))
				return -EINVAL;
			if (check_flat_spans &&
			    !ghci_validate_flat_span(ctx, dst,
						     w64 ? 8u : 4u, true))
				return -ERANGE;
			break;
		}
		case GHCI_CMD_COPY_BUFFER: {
			uint64_t src, dst;
			uint32_t sz, cflags;

			if (len != 8u || flags != 0)
				return -EINVAL;
			src = ((uint64_t)pkts[pos + 2] << 32) | pkts[pos + 1];
			dst = ((uint64_t)pkts[pos + 4] << 32) | pkts[pos + 3];
			sz = pkts[pos + 5];
			cflags = pkts[pos + 6];
			if (cflags & ~0xFu)
				return -EINVAL;

			/* 4-byte alignment required only when FILL_PATTERN == 1 (§7.3). */
			if (cflags & GHCI_COPY_BUFFER_FLAG_FILL_PATTERN) {
				if ((dst & 3u) || (sz & 3u))
					return -EINVAL;
			} else if (check_flat_spans) {
				if (!ghci_validate_flat_span(ctx, src, sz, true))
					return -ERANGE;
			}
			if (check_flat_spans &&
			    !ghci_validate_flat_span(ctx, dst, sz, true))
				return -ERANGE;
			break;
		}
		case GHCI_CMD_COPY_IMAGE: {
			uint64_t src, dst;
			uint32_t spitch, dpitch, sy, dy, w, h, ff, bh;

			if (len != 11u || flags != 0)
				return -EINVAL;
			ff = pkts[pos + 10];
			if ((ff >> 14) != 0 || ((ff >> 10) & 3u) == 3u ||
			    ((ff >> 12) & 3u) == 3u)
				return -EINVAL;
			if (((ff >> 12) & 3u) != 0 &&
			    !(ctx->dev_caps & GHCI_DEV_CAP_MSAA))
				return -EPERM;
			src = ((uint64_t)pkts[pos + 2] << 32) | pkts[pos + 1];
			dst = ((uint64_t)pkts[pos + 4] << 32) | pkts[pos + 3];
			spitch = pkts[pos + 5];
			dpitch = pkts[pos + 6];
			sy = pkts[pos + 7] >> 16;
			dy = pkts[pos + 8] >> 16;
			w = pkts[pos + 9] & 0xFFFFu;
			h = pkts[pos + 9] >> 16;
			bh = ghci_validate_fmt_block_height(ff & 0xFFu);
			if (check_flat_spans && w && h) {
				uint64_t sspan = (uint64_t)DIV_ROUND_UP(sy + h, bh) * spitch;
				uint64_t dspan = (uint64_t)DIV_ROUND_UP(dy + h, bh) * dpitch;

				if (!ghci_validate_flat_span(ctx, src,
							     sspan ? sspan : 1u,
							     true) ||
				    !ghci_validate_flat_span(ctx, dst,
							     dspan ? dspan : 1u,
							     true))
					return -ERANGE;
			}
			break;
		}
		case GHCI_CMD_BLIT: {
			uint64_t src, dst;
			uint32_t spitch, dpitch, sy0, sy1, sy, dy0, dy1, dy, ff, sbh, dbh;

			if (len != 12u || flags != 0)
				return -EINVAL;
			ff = pkts[pos + 11];
			if (ff >> 19)
				return -EINVAL;
			src = ((uint64_t)pkts[pos + 2] << 32) | pkts[pos + 1];
			dst = ((uint64_t)pkts[pos + 4] << 32) | pkts[pos + 3];
			spitch = pkts[pos + 5];
			dpitch = pkts[pos + 6];
			sy0 = pkts[pos + 7] >> 16;
			sy1 = pkts[pos + 8] >> 16;
			sy = sy0 > sy1 ? sy0 : sy1;
			dy0 = pkts[pos + 9] >> 16;
			dy1 = pkts[pos + 10] >> 16;
			dy = dy0 > dy1 ? dy0 : dy1;
			sbh = ghci_validate_fmt_block_height(ff & 0xFFu);
			dbh = ghci_validate_fmt_block_height((ff >> 8) & 0xFFu);
			if (check_flat_spans) {
				uint64_t sspan = (uint64_t)DIV_ROUND_UP(sy, sbh) * spitch;
				uint64_t dspan = (uint64_t)DIV_ROUND_UP(dy, dbh) * dpitch;

				if (!ghci_validate_flat_span(ctx, src,
							     sspan ? sspan : 1u,
							     true) ||
				    !ghci_validate_flat_span(ctx, dst,
							     dspan ? dspan : 1u,
							     true))
					return -ERANGE;
			}
			break;
		}
		case GHCI_CMD_FILL_BUFFER: {
			uint64_t dst;
			uint32_t sz;

			if (len != 5u || flags != 0)
				return -EINVAL;
			dst = ((uint64_t)pkts[pos + 2] << 32) | pkts[pos + 1];
			sz = pkts[pos + 3];
			if ((dst & 3u) || (sz & 3u))
				return -EINVAL;
			if (check_flat_spans &&
			    !ghci_validate_flat_span(ctx, dst, sz, true))
				return -ERANGE;
			break;
		}
		case GHCI_CMD_RESOLVE_IMAGE: {
			uint64_t src, dst;
			uint32_t spitch, dpitch, sy, dy, w, h, params, samples;

			if (len != 11u || flags != 0)
				return -EINVAL;
			params = pkts[pos + 10];
			samples = (params >> 10) & 3u;
			if ((params >> 12) != 0 || samples == 0 || samples == 3u)
				return -EINVAL;
			src = ((uint64_t)pkts[pos + 2] << 32) | pkts[pos + 1];
			dst = ((uint64_t)pkts[pos + 4] << 32) | pkts[pos + 3];
			spitch = pkts[pos + 5];
			dpitch = pkts[pos + 6];
			sy = pkts[pos + 7] >> 16;
			dy = pkts[pos + 8] >> 16;
			w = pkts[pos + 9] & 0xFFFFu;
			h = pkts[pos + 9] >> 16;
			if (check_flat_spans && w && h) {
				uint64_t sspan = (uint64_t)(sy + h) * spitch;
				uint64_t dspan = (uint64_t)(dy + h) * dpitch;

				if (!ghci_validate_flat_span(ctx, src,
							     sspan ? sspan : 1u,
							     true) ||
				    !ghci_validate_flat_span(ctx, dst,
							     dspan ? dspan : 1u,
							     true))
					return -ERANGE;
			}
			break;
		}
		case GHCI_CMD_COPY_BUFFER_TO_IMAGE:
		case GHCI_CMD_COPY_IMAGE_TO_BUFFER: {
			uint64_t va1, va2;
			uint32_t p1, p2, iy, w, h, ff, bh;

			if (len != 10u || (flags & ~3u) != 0 || (flags & 3u) == 3u)
				return -EINVAL;
			ff = pkts[pos + 9];
			if (ff >> 9)
				return -EINVAL;
			va1 = ((uint64_t)pkts[pos + 2] << 32) | pkts[pos + 1];
			va2 = ((uint64_t)pkts[pos + 4] << 32) | pkts[pos + 3];
			p1 = pkts[pos + 5];
			p2 = pkts[pos + 6];
			iy = pkts[pos + 7] >> 16;
			w = pkts[pos + 8] & 0xFFFFu;
			h = pkts[pos + 8] >> 16;
			bh = ghci_validate_fmt_block_height(ff & 0xFFu);
			if (check_flat_spans && w && h) {
				uint64_t span1, span2;

				if (op == GHCI_CMD_COPY_BUFFER_TO_IMAGE) {
					span1 = (uint64_t)DIV_ROUND_UP(h, bh) * p1;
					span2 = (uint64_t)DIV_ROUND_UP(iy + h, bh) * p2;
				} else {
					span1 = (uint64_t)DIV_ROUND_UP(iy + h, bh) * p1;
					span2 = (uint64_t)DIV_ROUND_UP(h, bh) * p2;
				}
				if (!ghci_validate_flat_span(ctx, va1,
							     span1 ? span1 : 1u,
							     true) ||
				    !ghci_validate_flat_span(ctx, va2,
							     span2 ? span2 : 1u,
							     true))
					return -ERANGE;
			}
			break;
		}
		default:
			return -EPERM;
		}

		pos += len;
	}

	return 0;
}

#endif /* GHCI_VALIDATE_H */
