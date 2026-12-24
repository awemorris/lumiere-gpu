/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Primary-ring and flat-mode command packet validator and address patching
 * (W-10, W-36).
 */

#include "ghci_vidmm.h"

static bool ghci_primary_opcode_allowed(const GHCI_ADAPTER *a, uint32_t opcode, uint32_t flags);

static uint32_t
ghci_fmt_block_height(
	uint8_t fmt)
{
	/* BC1..BC7 (0x80..0x8F) and ETC2/EAC (0x90..0x99) use 4x4 blocks. */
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
		if (idx < 14u)
			return astc_bh[idx];
	}
	return 1u;
}

static uint32_t
div_round_up_u32(
	uint32_t n,
	uint32_t d)
{
	if (d <= 1u)
		return n;
	return (n + d - 1u) / d;
}

/*
 * Validates a user-submitted primary-ring / flat-mode command stream against
 * GHCI 1.0 / 1.1 exact per-opcode framing lengths, reserved flag/payload bits,
 * capability gates, balanced render-pass rules, and (when operating in flat
 * mode without MMU/PROT) §11.2/§11.3 physical span bounds (W-10, W-36).
 *
 * Security boundary: a NULL adapter is always rejected, and every whitelisted
 * opcode must have an explicit entry in the validation switch below.
 */
NTSTATUS
ghci_validate_flat_packets_ex(
	const GHCI_ADAPTER *a,
	const uint32_t *dwords,
	uint32_t num_dwords)
{
	uint32_t idx = 0;
	uint8_t is_v11;
	uint8_t check_flat_spans;
	uint32_t dev_caps;
	uint32_t ext_feat;
	uint32_t shader_stages;
	uint32_t max_vp;
	bool in_render_pass = false;

	/* Never bypass adapter capability/span validation with a NULL adapter (W-10). */
	if (a == NULL)
		return STATUS_INVALID_PARAMETER;

	if (dwords == NULL && num_dwords > 0)
		return STATUS_INVALID_PARAMETER;

	is_v11 = a->is_v11;
	check_flat_spans = (!a->cap_mmu && !a->cap_prot) ? 1u : 0u;
	dev_caps = a->caps_dwords[GHCI_CAP_WORD_DEVICE_CAPS];
	ext_feat = a->caps_dwords[GHCI_CAP_WORD_EXT_CAP_FEATURE];
	shader_stages = a->caps_dwords[GHCI_CAP_WORD_SHADER_STAGES];
	max_vp = a->max_viewports ? a->max_viewports : 1u;

	while (idx < num_dwords) {
		const uint32_t *pkt = &dwords[idx];
		uint32_t hdr = pkt[0];
		uint32_t op = GHCI_HEADER_OPCODE(hdr);
		uint32_t pkt_dw = GHCI_HEADER_DWORDS(hdr);
		uint32_t flags = GHCI_HEADER_FLAGS(hdr);

		/* Reject zero-length packets or packets that overrun the stream. */
		if (pkt_dw == 0 || pkt_dw > num_dwords - idx)
			return STATUS_INVALID_PARAMETER;

		/* Reject any privileged or capability-absent opcode. */
		if (!ghci_primary_opcode_allowed(a, op, flags))
			return STATUS_PRIVILEGE_NOT_HELD;

		switch (op) {
		case GHCI_CMD_NOP:
			if (flags != 0)
				return STATUS_INVALID_PARAMETER;
			break;

		case GHCI_CMD_BIND_PIPELINE: {
			uint64_t va;

			if (pkt_dw != 3u || flags != 0)
				return STATUS_INVALID_PARAMETER;
			va = (uint64_t)pkt[1] | ((uint64_t)pkt[2] << 32);
			if ((va & 63u) != 0)
				return STATUS_INVALID_PARAMETER;
			if (check_flat_spans && !ghci_flat_span_valid(a, va, 256u))
				return STATUS_ACCESS_VIOLATION;
			break;
		}

		case GHCI_CMD_BIND_VERTEX_BUFFERS: {
			uint32_t first, count, b;

			if (flags != 0 || pkt_dw < 2u)
				return STATUS_INVALID_PARAMETER;
			first = pkt[1] & 0xFFFFu;
			count = pkt[1] >> 16;
			if (first + count > 16u || pkt_dw != 2u + 4u * count)
				return STATUS_INVALID_PARAMETER;
			for (b = 0; b < count; b++) {
				uint64_t va = (uint64_t)pkt[2u + 4u * b] |
					      ((uint64_t)pkt[3u + 4u * b] << 32);
				uint32_t sz = pkt[4u + 4u * b];
				uint32_t stride = pkt[5u + 4u * b];

				if (stride > 4095u &&
				    !(stride == 0xFFFFFFFFu && first + b < 4u))
					return STATUS_INVALID_PARAMETER;
				if (check_flat_spans && sz > 0 &&
				    !ghci_flat_span_valid(a, va, sz))
					return STATUS_ACCESS_VIOLATION;
			}
			break;
		}

		case GHCI_CMD_BIND_INDEX_BUFFER: {
			uint64_t va;
			uint32_t idx_type;

			if (pkt_dw != 4u || flags != 0)
				return STATUS_INVALID_PARAMETER;
			va = (uint64_t)pkt[1] | ((uint64_t)pkt[2] << 32);
			idx_type = pkt[3] & 0xFFFFu;
			if ((pkt[3] >> 16) != 0 || idx_type > 1u)
				return STATUS_INVALID_PARAMETER;
			if ((va & (idx_type ? 3u : 1u)) != 0)
				return STATUS_INVALID_PARAMETER;
			if (check_flat_spans && va != 0 &&
			    !ghci_flat_span_valid(a, va, idx_type ? 4u : 2u))
				return STATUS_ACCESS_VIOLATION;
			break;
		}

		case GHCI_CMD_BIND_DESCRIPTOR_TABLE: {
			uint64_t va;
			uint32_t set_idx, size_16b;
			bool is_samp = (flags & 4u) != 0;

			if (pkt_dw != 4u || (flags & ~7u) != 0)
				return STATUS_INVALID_PARAMETER;
			va = (uint64_t)pkt[1] | ((uint64_t)pkt[2] << 32);
			set_idx = pkt[3] & 0xFFFFu;
			size_16b = pkt[3] >> 16;
			if (set_idx >= 8u)
				return STATUS_INVALID_PARAMETER;
			if ((va & (is_samp ? 15u : 31u)) != 0)
				return STATUS_INVALID_PARAMETER;
			if (va == 0 && size_16b != 0)
				return STATUS_INVALID_PARAMETER;
			if (check_flat_spans && va != 0) {
				uint64_t span = size_16b ? ((uint64_t)size_16b * 16ULL) : 16ULL;
				if (!ghci_flat_span_valid(a, va, span))
					return STATUS_ACCESS_VIOLATION;
			}
			break;
		}

		case GHCI_CMD_SET_VIEWPORT: {
			uint32_t first = flags & 0xFu;
			uint32_t count = ((flags >> 4) & 0xFu) + 1u;
			bool set_cnt = (flags & GHCI_VP_FLAG_SET_COUNT) != 0;

			if (!is_v11 && flags != 0)
				return STATUS_NOT_SUPPORTED;
			if ((flags & ~0x1FFu) != 0)
				return STATUS_INVALID_PARAMETER;
			if (pkt_dw != 1u + 6u * count)
				return STATUS_INVALID_PARAMETER;
			if (first + count > max_vp || (set_cnt && first != 0))
				return STATUS_INVALID_PARAMETER;
			break;
		}

		case GHCI_CMD_SET_SCISSOR: {
			uint32_t first = flags & 0xFu;
			uint32_t count = ((flags >> 4) & 0xFu) + 1u;
			bool set_cnt = (flags & GHCI_VP_FLAG_SET_COUNT) != 0;

			if (!is_v11 && flags != 0)
				return STATUS_NOT_SUPPORTED;
			if ((flags & ~0x1FFu) != 0)
				return STATUS_INVALID_PARAMETER;
			if (pkt_dw != 1u + 4u * count)
				return STATUS_INVALID_PARAMETER;
			if (first + count > max_vp || (set_cnt && first != 0))
				return STATUS_INVALID_PARAMETER;
			break;
		}

		case GHCI_CMD_SET_DYNAMIC_STATE: {
			uint32_t sid;

			if (pkt_dw != 6u || flags != 0)
				return STATUS_INVALID_PARAMETER;
			sid = pkt[1];
			if (!is_v11 &&
			    (sid == GHCI_DYNAMIC_STATE_DEPTH_BOUNDS ||
			     (sid >= GHCI_DYNAMIC_STATE_RASTER_EXT &&
			      sid <= GHCI_DYNAMIC_STATE_YCBCR_TABLE)))
				return STATUS_NOT_SUPPORTED;

			switch (sid) {
			case 0x01u: /* DEPTH_BIAS */
			case 0x02u: /* BLEND_CONSTANTS */
			case 0x03u: /* STENCIL_PARAMS */
			case 0x04u: /* LINE_WIDTH */
				break;
			case GHCI_DYNAMIC_STATE_DEPTH_BOUNDS:
				if ((pkt[4] & ~0x103u) != 0 || pkt[5] != 0)
					return STATUS_INVALID_PARAMETER;
				if ((pkt[4] & 2u) != 0 &&
				    (pkt[4] & (1u << 8)) != 0 &&
				    (a->ext_cap_feature2 & GHCI_CAP2_DEPTH_BOUNDS) == 0)
					return STATUS_NOT_SUPPORTED;
				break;
			case 0x07u:
			case 0x08u:
			case 0x09u:
			case 0x0Au:
			case 0x0Bu:
			case 0x0Cu:
			case 0x0Du:
			case 0x0Eu: /* BLEND_ATTACHMENT_0..7 */
				if ((ext_feat & GHCI_EXT_FEAT_MRT_BLEND) == 0)
					return STATUS_NOT_SUPPORTED;
				break;
			case 0x10u: { /* BORDER_COLOR_TABLE */
				uint64_t va = (uint64_t)pkt[2] | ((uint64_t)pkt[3] << 32);

				if ((va & 15u) != 0 || pkt[4] != 0 || pkt[5] != 0)
					return STATUS_INVALID_PARAMETER;
				if (check_flat_spans && va != 0 &&
				    !ghci_flat_span_valid(a, va, 256u))
					return STATUS_ACCESS_VIOLATION;
				break;
			}
			case GHCI_DYNAMIC_STATE_RASTER_EXT:
			case GHCI_DYNAMIC_STATE_DEPTH_EXT:
			case GHCI_DYNAMIC_STATE_STENCIL_EXT:
				if (pkt[4] != 0 || pkt[5] != 0)
					return STATUS_INVALID_PARAMETER;
				break;
			case GHCI_DYNAMIC_STATE_PRIMITIVE_EXT: {
				uint32_t mask = pkt[2];
				uint32_t val = pkt[3];
				uint32_t topo = val & 7u;
				uint32_t adj = (val >> 4) & 0xFu;

				if ((mask & ~3u) != 0 || pkt[4] != 0 || pkt[5] != 0)
					return STATUS_INVALID_PARAMETER;
				if ((mask & 1u) != 0) {
					if (adj != 0) {
						if ((shader_stages & GHCI_CAP_GEOMETRY_SHADER) == 0)
							return STATUS_NOT_SUPPORTED;
						if (topo != 0 || adj < 6u || adj > 9u)
							return STATUS_INVALID_PARAMETER;
					} else {
						if (topo == 6u)
							return STATUS_INVALID_PARAMETER;
						if (topo == 7u &&
						    (shader_stages & GHCI_CAP_TESSELLATION) == 0)
							return STATUS_NOT_SUPPORTED;
					}
				}
				break;
			}
			case GHCI_DYNAMIC_STATE_VERTEX_STRIDE:
				if ((pkt[2] & ~0xFu) != 0 || pkt[3] > 4095u ||
				    pkt[4] != 0 || pkt[5] != 0)
					return STATUS_INVALID_PARAMETER;
				break;
			case GHCI_DYNAMIC_STATE_VIEWPORT_SCISSOR_CNT: {
				uint32_t mask = pkt[2];
				uint32_t vpc = pkt[3] & 0xFFu;
				uint32_t scc = (pkt[3] >> 8) & 0xFFu;

				if ((mask & ~3u) != 0 || (pkt[3] >> 16) != 0 ||
				    pkt[4] != 0 || pkt[5] != 0)
					return STATUS_INVALID_PARAMETER;
				if ((mask & 1u) != 0 && (vpc == 0 || vpc > max_vp))
					return STATUS_INVALID_PARAMETER;
				if ((mask & 2u) != 0 && (scc == 0 || scc > max_vp))
					return STATUS_INVALID_PARAMETER;
				break;
			}
			case GHCI_DYNAMIC_STATE_YCBCR_TABLE: {
				uint64_t va = (uint64_t)pkt[2] | ((uint64_t)pkt[3] << 32);

				if ((a->ext_cap_feature2 & GHCI_CAP2_SAMPLER_YCBCR) == 0)
					return STATUS_NOT_SUPPORTED;
				if ((va & 63u) != 0 || pkt[4] != 0 || pkt[5] != 0)
					return STATUS_INVALID_PARAMETER;
				if (check_flat_spans && va != 0 &&
				    !ghci_flat_span_valid(a, va, 1024u))
					return STATUS_ACCESS_VIOLATION;
				break;
			}
			default:
				return STATUS_INVALID_PARAMETER;
			}
			break;
		}

		case GHCI_CMD_DRAW:
			if (!in_render_pass || pkt_dw != 5u || flags != 0)
				return STATUS_INVALID_PARAMETER;
			break;

		case GHCI_CMD_DRAW_INDEXED:
			if (!in_render_pass || pkt_dw != 6u || flags != 0)
				return STATUS_INVALID_PARAMETER;
			break;

		case GHCI_CMD_DRAW_INDIRECT: {
			bool indexed = (flags & GHCI_DRAW_INDIRECT_HDR_FLAG_INDEXED) != 0;
			bool has_cnt = (flags & GHCI_DRAW_INDIRECT_HDR_FLAG_COUNT_BUFFER) != 0;
			uint64_t buf_va;
			uint32_t off, cnt, stride;

			if (!in_render_pass || (flags & ~3u) != 0)
				return STATUS_INVALID_PARAMETER;
			if (pkt_dw != (has_cnt ? 8u : 7u))
				return STATUS_INVALID_PARAMETER;
			buf_va = (uint64_t)pkt[1] | ((uint64_t)pkt[2] << 32);
			off = pkt[3];
			cnt = pkt[4];
			stride = pkt[5];
			if ((off & 3u) != 0)
				return STATUS_INVALID_PARAMETER;
			if (!has_cnt && pkt[6] != 0)
				return STATUS_INVALID_PARAMETER;
			if (cnt > 1u && ((stride & 3u) != 0 ||
					 stride < (indexed ? 20u : 16u)))
				return STATUS_INVALID_PARAMETER;
			if (has_cnt) {
				uint64_t cnt_va = (uint64_t)pkt[6] | ((uint64_t)pkt[7] << 32);
				if ((cnt_va & 3u) != 0)
					return STATUS_INVALID_PARAMETER;
				if (check_flat_spans && !ghci_flat_span_valid(a, cnt_va, 4u))
					return STATUS_ACCESS_VIOLATION;
			}
			if (check_flat_spans && cnt > 0) {
				uint64_t elem = indexed ? 20ULL : 16ULL;
				uint64_t span = (cnt == 1u) ? elem :
						((uint64_t)(cnt - 1u) * (uint64_t)stride + elem);
				if (buf_va > UINT64_MAX - (uint64_t)off ||
				    !ghci_flat_span_valid(a, buf_va + (uint64_t)off, span))
					return STATUS_ACCESS_VIOLATION;
			}
			break;
		}

		case GHCI_CMD_DRAW_MESH_TASKS:
			if (!in_render_pass || pkt_dw != 4u || flags != 0)
				return STATUS_INVALID_PARAMETER;
			if (pkt[1] > 65535u || pkt[2] > 65535u || pkt[3] > 65535u)
				return STATUS_INVALID_PARAMETER;
			break;

		case GHCI_CMD_BEGIN_RENDER_PASS: {
			uint64_t rp_va;

			if (in_render_pass || pkt_dw != 10u || flags != 0)
				return STATUS_INVALID_PARAMETER;
			rp_va = (uint64_t)pkt[1] | ((uint64_t)pkt[2] << 32);
			if ((rp_va & 63u) != 0 ||
			    (pkt[8] & ~(0x3FFu | (1u << 16))) != 0 ||
			    pkt[9] != 0)
				return STATUS_INVALID_PARAMETER;
			if (check_flat_spans && !ghci_flat_span_valid(a, rp_va, 256u))
				return STATUS_ACCESS_VIOLATION;
			in_render_pass = true;
			break;
		}

		case GHCI_CMD_END_RENDER_PASS:
			if (!in_render_pass || pkt_dw != 1u || flags != 0)
				return STATUS_INVALID_PARAMETER;
			in_render_pass = false;
			break;

		case GHCI_CMD_LOAD_CONST: {
			uint32_t off, cnt;

			if (pkt_dw < 3u)
				return STATUS_INVALID_PARAMETER;
			off = pkt[1];
			cnt = pkt[2];
			if (pkt_dw != 3u + cnt)
				return STATUS_INVALID_PARAMETER;
			if ((flags & GHCI_LOAD_CONST_FLAG_INLINE_UBO) != 0) {
				if ((flags & ~GHCI_LOAD_CONST_FLAG_INLINE_UBO) != 0 ||
				    !is_v11 ||
				    (a->ext_cap_feature2 & GHCI_CAP2_INLINE_UNIFORM_BLOCK) == 0 ||
				    cnt == 0 || cnt > 64u)
					return STATUS_NOT_SUPPORTED;
			} else if (flags != 0 || cnt == 0 || cnt > 32u) {
				return STATUS_INVALID_PARAMETER;
			}
			if ((uint64_t)off + (uint64_t)cnt > 512ULL)
				return STATUS_INVALID_PARAMETER;
			break;
		}

		case GHCI_CMD_DISPATCH:
			if (in_render_pass || pkt_dw != 4u || flags != 0)
				return STATUS_INVALID_PARAMETER;
			if (pkt[1] > 65535u || pkt[2] > 65535u || pkt[3] > 65535u)
				return STATUS_INVALID_PARAMETER;
			break;

		case GHCI_CMD_DISPATCH_INDIRECT: {
			uint64_t buf_va;
			uint32_t off;

			if (in_render_pass || pkt_dw != 6u || flags != 0)
				return STATUS_INVALID_PARAMETER;
			buf_va = (uint64_t)pkt[1] | ((uint64_t)pkt[2] << 32);
			off = pkt[3];
			if ((off & 3u) != 0 || pkt[4] != 0 || pkt[5] != 0)
				return STATUS_INVALID_PARAMETER;
			if (check_flat_spans &&
			    (buf_va > UINT64_MAX - (uint64_t)off ||
			     !ghci_flat_span_valid(a, buf_va + (uint64_t)off, 12u)))
				return STATUS_ACCESS_VIOLATION;
			break;
		}

		case GHCI_CMD_DISPATCH_BASE:
			if (in_render_pass || pkt_dw != 7u || flags != 0 || !is_v11 || a->num_su == 0u)
				return STATUS_INVALID_PARAMETER;
			if ((uint64_t)pkt[1] + (uint64_t)pkt[4] > 65535ULL ||
			    (uint64_t)pkt[2] + (uint64_t)pkt[5] > 65535ULL ||
			    (uint64_t)pkt[3] + (uint64_t)pkt[6] > 65535ULL)
				return STATUS_INVALID_PARAMETER;
			break;

		case GHCI_CMD_BARRIER:
			if (pkt_dw != 4u || flags != 0)
				return STATUS_INVALID_PARAMETER;
			if ((pkt[1] & ~0x5FFu) != 0 ||
			    (pkt[2] & ~0x5FFu) != 0 ||
			    (pkt[3] & ~0xFFu) != 0)
				return STATUS_INVALID_PARAMETER;
			if (!is_v11 && (pkt[3] & GHCI_BARRIER_FLAG_INVAL_L2) != 0)
				return STATUS_INVALID_PARAMETER;
			break;

		case GHCI_CMD_BARRIER2: {
			uint64_t src_s, dst_s, src_a, dst_a;

			if (pkt_dw != 10u || flags != 0 || !is_v11 || !a->cap_sync2)
				return STATUS_NOT_SUPPORTED;
			src_s = (uint64_t)pkt[1] | ((uint64_t)pkt[2] << 32);
			dst_s = (uint64_t)pkt[3] | ((uint64_t)pkt[4] << 32);
			src_a = (uint64_t)pkt[5] | ((uint64_t)pkt[6] << 32);
			dst_a = (uint64_t)pkt[7] | ((uint64_t)pkt[8] << 32);
			if ((src_s & ~GHCI_STAGE2_VALID_MASK) != 0 ||
			    (dst_s & ~GHCI_STAGE2_VALID_MASK) != 0 ||
			    ((src_s | dst_s) & GHCI_STAGE2_RESERVED_BIT9) != 0 ||
			    (src_a & ~GHCI_ACCESS2_VALID_MASK) != 0 ||
			    (dst_a & ~GHCI_ACCESS2_VALID_MASK) != 0 ||
			    (pkt[9] & ~0x1FFu) != 0)
				return STATUS_INVALID_PARAMETER;
			break;
		}

		case GHCI_CMD_WRITE_TIMESTAMP: {
			uint64_t dst;

			if (pkt_dw != 4u || flags != 0)
				return STATUS_INVALID_PARAMETER;
			dst = (uint64_t)pkt[1] | ((uint64_t)pkt[2] << 32);
			if ((dst & 7u) != 0 || pkt[3] > 2u)
				return STATUS_INVALID_PARAMETER;
			if (check_flat_spans && !ghci_flat_span_valid(a, dst, 8u))
				return STATUS_ACCESS_VIOLATION;
			break;
		}

		case GHCI_CMD_BEGIN_QUERY:
		case GHCI_CMD_END_QUERY: {
			uint64_t pool_va, slot_off;
			uint32_t qword, qidx, stride;

			if (pkt_dw != 4u || flags != 0)
				return STATUS_INVALID_PARAMETER;
			pool_va = (uint64_t)pkt[1] | ((uint64_t)pkt[2] << 32);
			qword = pkt[3];
			if ((pool_va & 7u) != 0 || (qword >> 26) != 0)
				return STATUS_INVALID_PARAMETER;
			qidx = qword & 0xFFFFFFu;
			stride = (qword & (1u << 25)) ? 16u : 8u;
			slot_off = (uint64_t)qidx * (uint64_t)stride;
			if (check_flat_spans &&
			    (pool_va > UINT64_MAX - slot_off ||
			     !ghci_flat_span_valid(a, pool_va + slot_off, stride)))
				return STATUS_ACCESS_VIOLATION;
			break;
		}

		case GHCI_CMD_WRITE_MEM: {
			uint32_t stage = flags & 3u;
			bool w64 = (flags & GHCI_WRITE_MEM_FLAG_64) != 0;
			bool flush = (flags & GHCI_WRITE_MEM_FLAG_FLUSH_CACHES) != 0;
			uint64_t dst;

			if (pkt_dw != 5u || (flags & ~0xFu) != 0 || stage > 1u ||
			    (stage == 0u && flush))
				return STATUS_INVALID_PARAMETER;
			dst = (uint64_t)pkt[1] | ((uint64_t)pkt[2] << 32);
			if ((dst & (w64 ? 7u : 3u)) != 0)
				return STATUS_INVALID_PARAMETER;
			if (check_flat_spans && !ghci_flat_span_valid(a, dst, w64 ? 8u : 4u))
				return STATUS_ACCESS_VIOLATION;
			break;
		}

		case GHCI_CMD_COPY_BUFFER: {
			uint64_t src_pa, dst_pa;
			uint32_t sz, cflags;

			if (in_render_pass || pkt_dw != 8u || flags != 0)
				return STATUS_INVALID_PARAMETER;
			src_pa = (uint64_t)pkt[1] | ((uint64_t)pkt[2] << 32);
			dst_pa = (uint64_t)pkt[3] | ((uint64_t)pkt[4] << 32);
			sz = pkt[5];
			cflags = pkt[6];
			if ((cflags & ~0xFu) != 0)
				return STATUS_INVALID_PARAMETER;
			if (sz > 0) {
				if ((cflags & GHCI_COPY_BUFFER_FLAG_FILL_PATTERN) != 0) {
					if ((dst_pa & 3u) != 0 || (sz & 3u) != 0)
						return STATUS_INVALID_PARAMETER;
				} else if (check_flat_spans && !ghci_flat_span_valid(a, src_pa, sz)) {
					return STATUS_ACCESS_VIOLATION;
				}
				if (check_flat_spans && !ghci_flat_span_valid(a, dst_pa, sz))
					return STATUS_ACCESS_VIOLATION;
			}
			break;
		}

		case GHCI_CMD_COPY_IMAGE: {
			uint64_t src, dst;
			uint32_t spitch, dpitch, sy, dy, w, h, ff, bh;

			if (in_render_pass || pkt_dw != 11u || flags != 0)
				return STATUS_INVALID_PARAMETER;
			ff = pkt[10];
			if ((ff >> 14) != 0 || ((ff >> 10) & 3u) == 3u ||
			    ((ff >> 12) & 3u) == 3u)
				return STATUS_INVALID_PARAMETER;
			if (((ff >> 12) & 3u) != 0 && (dev_caps & GHCI_DEV_CAP_MSAA) == 0)
				return STATUS_NOT_SUPPORTED;
			src = (uint64_t)pkt[1] | ((uint64_t)pkt[2] << 32);
			dst = (uint64_t)pkt[3] | ((uint64_t)pkt[4] << 32);
			spitch = pkt[5];
			dpitch = pkt[6];
			sy = pkt[7] >> 16;
			dy = pkt[8] >> 16;
			w = pkt[9] & 0xFFFFu;
			h = pkt[9] >> 16;
			bh = ghci_fmt_block_height((uint8_t)(ff & 0xFFu));
			if (check_flat_spans && w && h) {
				uint64_t sspan = (uint64_t)div_round_up_u32(sy + h, bh) * spitch;
				uint64_t dspan = (uint64_t)div_round_up_u32(dy + h, bh) * dpitch;
				if (!ghci_flat_span_valid(a, src, sspan ? sspan : 1u) ||
				    !ghci_flat_span_valid(a, dst, dspan ? dspan : 1u))
					return STATUS_ACCESS_VIOLATION;
			}
			break;
		}

		case GHCI_CMD_BLIT: {
			uint64_t src, dst;
			uint32_t spitch, dpitch, sy0, sy1, sy, dy0, dy1, dy, ff, sbh, dbh;

			if (in_render_pass || pkt_dw != 12u || flags != 0)
				return STATUS_INVALID_PARAMETER;
			ff = pkt[11];
			if ((ff >> 19) != 0)
				return STATUS_INVALID_PARAMETER;
			src = (uint64_t)pkt[1] | ((uint64_t)pkt[2] << 32);
			dst = (uint64_t)pkt[3] | ((uint64_t)pkt[4] << 32);
			spitch = pkt[5];
			dpitch = pkt[6];
			sy0 = pkt[7] >> 16;
			sy1 = pkt[8] >> 16;
			sy = (sy0 > sy1) ? sy0 : sy1;
			dy0 = pkt[9] >> 16;
			dy1 = pkt[10] >> 16;
			dy = (dy0 > dy1) ? dy0 : dy1;
			sbh = ghci_fmt_block_height((uint8_t)(ff & 0xFFu));
			dbh = ghci_fmt_block_height((uint8_t)((ff >> 8) & 0xFFu));
			if (check_flat_spans) {
				uint64_t sspan = (uint64_t)div_round_up_u32(sy, sbh) * spitch;
				uint64_t dspan = (uint64_t)div_round_up_u32(dy, dbh) * dpitch;
				if (!ghci_flat_span_valid(a, src, sspan ? sspan : 1u) ||
				    !ghci_flat_span_valid(a, dst, dspan ? dspan : 1u))
					return STATUS_ACCESS_VIOLATION;
			}
			break;
		}

		case GHCI_CMD_FILL_BUFFER: {
			uint64_t dst_pa;
			uint32_t sz;

			if (in_render_pass || pkt_dw != 5u || flags != 0)
				return STATUS_INVALID_PARAMETER;
			dst_pa = (uint64_t)pkt[1] | ((uint64_t)pkt[2] << 32);
			sz = pkt[3];
			if ((dst_pa & 3u) != 0 || (sz & 3u) != 0)
				return STATUS_INVALID_PARAMETER;
			if (check_flat_spans && sz > 0 && !ghci_flat_span_valid(a, dst_pa, sz))
				return STATUS_ACCESS_VIOLATION;
			break;
		}

		case GHCI_CMD_RESOLVE_IMAGE: {
			uint64_t src, dst;
			uint32_t spitch, dpitch, sy, dy, w, h, params, samples;

			if (in_render_pass || pkt_dw != 11u || flags != 0)
				return STATUS_INVALID_PARAMETER;
			params = pkt[10];
			samples = (params >> 10) & 3u;
			if ((params >> 12) != 0 || samples == 0 || samples == 3u)
				return STATUS_INVALID_PARAMETER;
			src = (uint64_t)pkt[1] | ((uint64_t)pkt[2] << 32);
			dst = (uint64_t)pkt[3] | ((uint64_t)pkt[4] << 32);
			spitch = pkt[5];
			dpitch = pkt[6];
			sy = pkt[7] >> 16;
			dy = pkt[8] >> 16;
			w = pkt[9] & 0xFFFFu;
			h = pkt[9] >> 16;
			if (check_flat_spans && w && h) {
				uint64_t sspan = (uint64_t)(sy + h) * spitch;
				uint64_t dspan = (uint64_t)(dy + h) * dpitch;
				if (!ghci_flat_span_valid(a, src, sspan ? sspan : 1u) ||
				    !ghci_flat_span_valid(a, dst, dspan ? dspan : 1u))
					return STATUS_ACCESS_VIOLATION;
			}
			break;
		}

		case GHCI_CMD_COPY_BUFFER_TO_IMAGE:
		case GHCI_CMD_COPY_IMAGE_TO_BUFFER: {
			uint64_t va1, va2;
			uint32_t p1, p2, iy, w, h, ff, bh;

			if (in_render_pass || pkt_dw != 10u ||
			    (flags & ~3u) != 0 || (flags & 3u) == 3u)
				return STATUS_INVALID_PARAMETER;
			ff = pkt[9];
			if ((ff >> 9) != 0)
				return STATUS_INVALID_PARAMETER;
			va1 = (uint64_t)pkt[1] | ((uint64_t)pkt[2] << 32);
			va2 = (uint64_t)pkt[3] | ((uint64_t)pkt[4] << 32);
			p1 = pkt[5];
			p2 = pkt[6];
			iy = pkt[7] >> 16;
			w = pkt[8] & 0xFFFFu;
			h = pkt[8] >> 16;
			bh = ghci_fmt_block_height((uint8_t)(ff & 0xFFu));
			if (check_flat_spans && w && h) {
				uint64_t span1, span2;
				if (op == GHCI_CMD_COPY_BUFFER_TO_IMAGE) {
					span1 = (uint64_t)div_round_up_u32(h, bh) * p1;
					span2 = (uint64_t)div_round_up_u32(iy + h, bh) * p2;
				} else {
					span1 = (uint64_t)div_round_up_u32(iy + h, bh) * p1;
					span2 = (uint64_t)div_round_up_u32(h, bh) * p2;
				}
				if (!ghci_flat_span_valid(a, va1, span1 ? span1 : 1u) ||
				    !ghci_flat_span_valid(a, va2, span2 ? span2 : 1u))
					return STATUS_ACCESS_VIOLATION;
			}
			break;
		}

		default:
			/* Security boundary: any opcode without an explicit length entry is rejected. */
			return STATUS_PRIVILEGE_NOT_HELD;
		}

		idx += pkt_dw;
	}

	/* A submitted stream must not leave a render pass open on the shared ring (W-10). */
	if (in_render_pass)
		return STATUS_INVALID_PARAMETER;

	return STATUS_SUCCESS;
}

/*
 * Deprecated: NULL-adapter validation is rejected (W-10).
 */
NTSTATUS
ghci_validate_flat_packets(
	const uint32_t *dwords,
	uint32_t num_dwords)
{
	(void)dwords;
	(void)num_dwords;
	return STATUS_INVALID_PARAMETER;
}

/*
 * Patches physical allocation addresses into a flat-mode command buffer with
 * optional adapter span validation (W-10).
 */
NTSTATUS
ghci_patch_flat_buffer_ex(
	const GHCI_ADAPTER *a,
	uint32_t *dwords,
	uint32_t num_dwords,
	const GHCI_PATCH_LOC *patches,
	uint32_t num_patches)
{
	uint32_t i;
	const GHCI_PATCH_LOC *p;
	uint64_t addr;
	uint32_t hi_off;

	if (dwords == NULL || (patches == NULL && num_patches > 0))
		return STATUS_INVALID_PARAMETER;

	for (i = 0; i < num_patches; i++) {
		p = &patches[i];
		if (p->alloc_phys_addr > UINT64_MAX - p->alloc_offset)
			return STATUS_INVALID_PARAMETER;
		addr = p->alloc_phys_addr + p->alloc_offset;

		if (a != NULL && !a->cap_mmu && !a->cap_prot &&
		    !ghci_flat_span_valid(a, addr, 4u))
			return STATUS_ACCESS_VIOLATION;

		if (p->dword_offset >= num_dwords)
			return STATUS_INVALID_PARAMETER;

		if (p->split_64) {
			hi_off = (p->patch_hi_offset != 0) ? p->patch_hi_offset : (p->dword_offset + 1u);
			if (hi_off >= num_dwords)
				return STATUS_INVALID_PARAMETER;
			dwords[p->dword_offset] = (uint32_t)(addr & 0xFFFFFFFFu);
			dwords[hi_off] = (uint32_t)(addr >> 32);
		} else {
			dwords[p->dword_offset] = (uint32_t)(addr & 0xFFFFFFFFu);
		}
	}

	return STATUS_SUCCESS;
}

NTSTATUS
ghci_patch_flat_buffer(
	uint32_t *dwords,
	uint32_t num_dwords,
	const GHCI_PATCH_LOC *patches,
	uint32_t num_patches)
{
	return ghci_patch_flat_buffer_ex(NULL, dwords, num_dwords, patches, num_patches);
}

/* Returns true if opcode/flags are permitted in primary-ring / flat user streams. */
static bool
ghci_primary_opcode_allowed(
	const GHCI_ADAPTER *a,
	uint32_t opcode,
	uint32_t flags)
{
	uint32_t dev_caps = a->caps_dwords[GHCI_CAP_WORD_DEVICE_CAPS];
	bool has_su = (a->num_su > 0u);
	/* S-8: 0x40..0x43, 0x45..0x46 are always executable via CPFW SW fallback
	 * when CAP_BLT == 0; require hardware BLT only if CPFW is absent. */
	bool has_blt_or_cpfw = (a->cap_blt != 0u) ||
			       ((a->boot_caps & GHCI_BOOT_CAP_CPFW) != 0u);

	switch (opcode) {
	case GHCI_CMD_NOP:
	case GHCI_CMD_BARRIER:
	case GHCI_CMD_WRITE_MEM:
		return true;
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
	case GHCI_CMD_BEGIN_QUERY:
	case GHCI_CMD_END_QUERY:
		return has_su;
	case GHCI_CMD_COPY_BUFFER:
	case GHCI_CMD_COPY_IMAGE:
	case GHCI_CMD_BLIT:
	case GHCI_CMD_FILL_BUFFER:
	case GHCI_CMD_COPY_BUFFER_TO_IMAGE:
	case GHCI_CMD_COPY_IMAGE_TO_BUFFER:
		return has_blt_or_cpfw;
	case GHCI_CMD_DRAW_INDIRECT:
		if (!has_su || (dev_caps & GHCI_DEV_CAP_INDIRECT_DRAW) == 0)
			return false;
		if ((flags & GHCI_DRAW_INDIRECT_HDR_FLAG_COUNT_BUFFER) != 0 &&
		    (a->ext_cap_feature2 & GHCI_CAP2_DRAW_INDIRECT_COUNT) == 0)
			return false;
		return true;
	case GHCI_CMD_DISPATCH_INDIRECT:
		return has_su && ((dev_caps & GHCI_DEV_CAP_INDIRECT_DRAW) != 0);
	case GHCI_CMD_DRAW_MESH_TASKS:
		return has_su && ((dev_caps & GHCI_DEV_CAP_MESH_SHADER) != 0);
	case GHCI_CMD_RESOLVE_IMAGE:
		return (dev_caps & GHCI_DEV_CAP_MSAA) != 0;
	case GHCI_CMD_DISPATCH_BASE:
		return (a->is_v11 != 0 && has_su);
	case GHCI_CMD_BARRIER2:
		return (a->is_v11 != 0 && a->cap_sync2 != 0);
	case GHCI_CMD_WRITE_TIMESTAMP:
		return (flags == 0u);
	default:
		return false;
	}
}
