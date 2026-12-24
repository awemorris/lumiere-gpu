/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Flat-mode command packet validator and address patching.
 */

#include "ghci_vidmm.h"

static bool ghci_flat_opcode_allowed(const GHCI_ADAPTER *a, uint32_t opcode, uint32_t flags);

/*
 * Validates a user-submitted flat-mode command buffer with full GHCI 1.0 / 1.1
 * capability, packet-length, dynamic-state, and flat-memory span enforcement.
 */
NTSTATUS
ghci_validate_flat_packets_ex(
	const GHCI_ADAPTER *a,
	const uint32_t *dwords,
	uint32_t num_dwords)
{
	uint32_t idx;
	uint32_t hdr;
	uint32_t opcode;
	uint32_t pkt_dw;
	uint32_t flags;
	uint8_t is_v11;

	idx = 0;
	is_v11 = (a != NULL) ? a->is_v11 : 0u;

	/* Rejects null command buffers when a nonzero dword count is given. */
	if (dwords == NULL && num_dwords > 0)
		return STATUS_INVALID_PARAMETER;

	/* Walks every packet header sequentially through the buffer. */
	while (idx < num_dwords) {
		const uint32_t *pkt = &dwords[idx];

		hdr = pkt[0];
		opcode = GHCI_HEADER_OPCODE(hdr);
		pkt_dw = GHCI_HEADER_DWORDS(hdr);
		flags = GHCI_HEADER_FLAGS(hdr);

		/* Rejects zero-length packets or packets that overrun the buffer. */
		if (pkt_dw == 0 || idx + pkt_dw > num_dwords)
			return STATUS_INVALID_PARAMETER;

		/* Rejects any opcode not on the flat-mode allowlist. */
		if (!ghci_flat_opcode_allowed(a, opcode, flags))
			return STATUS_PRIVILEGE_NOT_HELD;

		/* Rejects nested secondary execution in flat command buffers. */
		if (opcode == GHCI_CMD_EXECUTE_COMMANDS)
			return STATUS_PRIVILEGE_NOT_HELD;

		/* GHCI 1.1 per-packet validation when adapter context is present. */
		if (a != NULL) {
			if (opcode == GHCI_CMD_DISPATCH_BASE) {
				if (pkt_dw != 7u || !is_v11 || a->num_su == 0u)
					return STATUS_INVALID_PARAMETER;
				if ((uint64_t)pkt[1] + (uint64_t)pkt[4] > 65535ULL ||
				    (uint64_t)pkt[2] + (uint64_t)pkt[5] > 65535ULL ||
				    (uint64_t)pkt[3] + (uint64_t)pkt[6] > 65535ULL)
					return STATUS_INVALID_PARAMETER;
			} else if (opcode == GHCI_CMD_BARRIER2) {
				uint64_t src_s, dst_s, src_a, dst_a;

				if (pkt_dw != 10u || !is_v11 || !a->cap_sync2)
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
			} else if (opcode == GHCI_CMD_BARRIER) {
				if (pkt_dw != 4u)
					return STATUS_INVALID_PARAMETER;
				if (!is_v11 && (pkt[3] & GHCI_BARRIER_FLAG_INVAL_L2) != 0)
					return STATUS_INVALID_PARAMETER;
			} else if (opcode == GHCI_CMD_LOAD_CONST) {
				if (pkt_dw < 3u)
					return STATUS_INVALID_PARAMETER;
				if (!is_v11 && (flags & GHCI_LOAD_CONST_FLAG_INLINE_UBO) != 0)
					return STATUS_INVALID_PARAMETER;
			} else if (opcode == GHCI_CMD_SET_DYNAMIC_STATE) {
				uint32_t sid;

				if (pkt_dw != 6u)
					return STATUS_INVALID_PARAMETER;
				sid = pkt[1];
				if (sid == GHCI_DYNAMIC_STATE_DEPTH_BOUNDS ||
				    (sid >= GHCI_DYNAMIC_STATE_RASTER_EXT &&
				     sid <= GHCI_DYNAMIC_STATE_YCBCR_TABLE)) {
					if (!is_v11)
						return STATUS_NOT_SUPPORTED;
					if (sid == GHCI_DYNAMIC_STATE_YCBCR_TABLE &&
					    (a->ext_cap_feature2 & GHCI_CAP2_SAMPLER_YCBCR) == 0)
						return STATUS_NOT_SUPPORTED;
					if (sid == GHCI_DYNAMIC_STATE_VERTEX_STRIDE &&
					    (pkt[2] > 15u || pkt[3] > 4095u))
						return STATUS_INVALID_PARAMETER;
				}
			} else if (opcode == GHCI_CMD_COPY_BUFFER && !a->cap_mmu) {
				uint64_t src_pa, dst_pa;
				uint32_t sz, cflags;

				if (pkt_dw != 8u)
					return STATUS_INVALID_PARAMETER;
				src_pa = (uint64_t)pkt[1] | ((uint64_t)pkt[2] << 32);
				dst_pa = (uint64_t)pkt[3] | ((uint64_t)pkt[4] << 32);
				sz = pkt[5];
				cflags = pkt[6];
				if (sz > 0) {
					if ((cflags & GHCI_COPY_BUFFER_FLAG_FILL_PATTERN) != 0) {
						if ((dst_pa & 3u) != 0 || (sz & 3u) != 0)
							return STATUS_INVALID_PARAMETER;
					} else if (!ghci_flat_span_valid(a, src_pa, sz)) {
						return STATUS_ACCESS_VIOLATION;
					}
					if (!ghci_flat_span_valid(a, dst_pa, sz))
						return STATUS_ACCESS_VIOLATION;
				}
			} else if (opcode == GHCI_CMD_FILL_BUFFER && !a->cap_mmu) {
				uint64_t dst_pa;
				uint32_t sz;

				if (pkt_dw != 5u)
					return STATUS_INVALID_PARAMETER;
				dst_pa = (uint64_t)pkt[1] | ((uint64_t)pkt[2] << 32);
				sz = pkt[3];
				if ((dst_pa & 3u) != 0 || (sz & 3u) != 0)
					return STATUS_INVALID_PARAMETER;
				if (sz > 0 && !ghci_flat_span_valid(a, dst_pa, sz))
					return STATUS_ACCESS_VIOLATION;
			}
		}

		idx += pkt_dw;
	}

	/* Succeeded: all packets in the flat buffer are valid and unprivileged. */
	return STATUS_SUCCESS;
}

/*
 * Validates a user-submitted flat-mode command buffer, rejecting malformed
 * packet headers, privileged opcodes, and nested secondary execution.
 */
NTSTATUS
ghci_validate_flat_packets(
	const uint32_t *dwords,
	uint32_t num_dwords)
{
	return ghci_validate_flat_packets_ex(NULL, dwords, num_dwords);
}

/*
 * Patches physical allocation addresses into a flat-mode command buffer.
 */
NTSTATUS
ghci_patch_flat_buffer(
	uint32_t *dwords,
	uint32_t num_dwords,
	const GHCI_PATCH_LOC *patches,
	uint32_t num_patches)
{
	uint32_t i;
	const GHCI_PATCH_LOC *p;
	uint64_t addr;
	uint32_t hi_off;

	/* Rejects a null command buffer pointer. */
	if (dwords == NULL)
		return STATUS_INVALID_PARAMETER;

	/* Applies each relocation patch to the target dword offsets. */
	for (i = 0; i < num_patches; i++) {
		p = &patches[i];
		addr = p->alloc_phys_addr + p->alloc_offset;

		/* Rejects out-of-bounds low-dword patch offsets. */
		if (p->dword_offset >= num_dwords)
			return STATUS_INVALID_PARAMETER;

		dwords[p->dword_offset] = (uint32_t)(addr & 0xFFFFFFFFu);
		if (p->split_64) {
			hi_off = p->dword_offset + 1u;
			if (p->patch_hi_offset != 0)
				hi_off = p->patch_hi_offset;

			/* Rejects out-of-bounds high-dword patch offsets. */
			if (hi_off >= num_dwords)
				return STATUS_INVALID_PARAMETER;

			dwords[hi_off] = (uint32_t)(addr >> 32);
		}
	}

	/* Succeeded: all relocation patches applied. */
	return STATUS_SUCCESS;
}

/* Returns true if opcode/flags are permitted in flat-mode user buffers. */
static bool
ghci_flat_opcode_allowed(
	const GHCI_ADAPTER *a,
	uint32_t opcode,
	uint32_t flags)
{
	switch (opcode) {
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
	case GHCI_CMD_DRAW_INDIRECT:
	case GHCI_CMD_DRAW_MESH_TASKS:
	case GHCI_CMD_BEGIN_RENDER_PASS:
	case GHCI_CMD_END_RENDER_PASS:
	case GHCI_CMD_LOAD_CONST:
	case GHCI_CMD_DISPATCH:
	case GHCI_CMD_DISPATCH_INDIRECT:
	case GHCI_CMD_BARRIER:
	case GHCI_CMD_BEGIN_QUERY:
	case GHCI_CMD_END_QUERY:
	case GHCI_CMD_WRITE_MEM:
	case GHCI_CMD_COPY_BUFFER:
	case GHCI_CMD_COPY_IMAGE:
	case GHCI_CMD_BLIT:
	case GHCI_CMD_FILL_BUFFER:
	case GHCI_CMD_RESOLVE_IMAGE:
	case GHCI_CMD_COPY_BUFFER_TO_IMAGE:
	case GHCI_CMD_COPY_IMAGE_TO_BUFFER:
		return true;
	case GHCI_CMD_DISPATCH_BASE:
		return (a != NULL && a->is_v11 != 0);
	case GHCI_CMD_BARRIER2:
		return (a != NULL && a->is_v11 != 0 && a->cap_sync2 != 0);
	case GHCI_CMD_WRITE_TIMESTAMP:
		return (flags & GHCI_TIMESTAMP_FLAG_HOST_PA) == 0;
	default:
		return false;
	}
}
