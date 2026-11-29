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

static bool ghci_is_privileged_opcode(uint32_t opcode, uint32_t flags);

/*
 * Validates a user-submitted flat-mode command buffer, rejecting malformed
 * packet headers, privileged opcodes, and nested secondary execution.
 */
NTSTATUS
ghci_validate_flat_packets(
	const uint32_t *dwords,
	uint32_t num_dwords)
{
	uint32_t idx;
	uint32_t hdr;
	uint32_t opcode;
	uint32_t pkt_dw;
	uint32_t flags;
	bool privileged;

	idx = 0;

	/* Rejects null command buffers when a nonzero dword count is given. */
	if (dwords == NULL && num_dwords > 0)
		return STATUS_INVALID_PARAMETER;

	/* Walks every packet header sequentially through the buffer. */
	while (idx < num_dwords) {
		hdr = dwords[idx];
		opcode = GHCI_HEADER_OPCODE(hdr);
		pkt_dw = GHCI_HEADER_DWORDS(hdr);
		flags = GHCI_HEADER_FLAGS(hdr);

		/* Rejects zero-length packets or packets that overrun the buffer. */
		if (pkt_dw == 0 || idx + pkt_dw > num_dwords)
			return STATUS_INVALID_PARAMETER;

		/* Rejects kernel-only privileged opcodes in user buffers. */
		privileged = ghci_is_privileged_opcode(opcode, flags);
		if (privileged)
			return STATUS_PRIVILEGE_NOT_HELD;

		/* Rejects nested secondary execution in flat command buffers. */
		if (opcode == GHCI_CMD_EXECUTE_COMMANDS)
			return STATUS_PRIVILEGE_NOT_HELD;

		idx += pkt_dw;
	}

	/* Succeeded: all packets in the flat buffer are valid and unprivileged. */
	return STATUS_SUCCESS;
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

/* Returns true if opcode/flags require kernel Session 0 privilege. */
static bool
ghci_is_privileged_opcode(
	uint32_t opcode,
	uint32_t flags)
{
	/* Classifies GHCI opcodes that are restricted to kernel submissions. */
	switch (opcode) {
	case GHCI_CMD_VM_MAP:
	case GHCI_CMD_VM_UNMAP:
	case GHCI_CMD_SESSION_OPEN:
	case GHCI_CMD_SESSION_CLOSE:
	case GHCI_CMD_BIND_SESSION:
	case GHCI_CMD_QUERY_CAPS:
	case GHCI_CMD_FAULT_LOG_SETUP:
	case GHCI_CMD_VM_QUERY_PT_MEM:
	case GHCI_CMD_MMU_ENABLE:
	case GHCI_CMD_FENCE:
	case GHCI_CMD_WAIT_FENCE:
	case GHCI_CMD_DISP_SET:
	case GHCI_CMD_FLIP:
	case GHCI_CMD_DISP_SET_MODE:
	case GHCI_CMD_DISP_QUERY_STATE:
	case GHCI_CMD_DISP_SET_CURSOR:
	case GHCI_CMD_DISP_QUERY_MODES:
	case GHCI_CMD_DISP_EVENT_SETUP:
	case GHCI_CMD_DISP_I2C_XFER:
		return true;
	case GHCI_CMD_WRITE_TIMESTAMP:
		if ((flags & GHCI_TIMESTAMP_FLAG_HOST_PA) != 0)
			return true;

		return false;
	default:
		return false;
	}
}
