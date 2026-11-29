/*
 * Lumiere GPU — Flat-Mode Command Packet Validator & Address Patching
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "ghci_vidmm.h"

static bool
ghci_is_privileged_opcode(uint32_t opcode, uint32_t flags)
{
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
		return (flags & GHCI_TIMESTAMP_FLAG_HOST_PA) != 0;
	default:
		return false;
	}
}

NTSTATUS
ghci_validate_flat_packets(const uint32_t *dwords, uint32_t num_dwords)
{
	uint32_t idx = 0;

	if (!dwords && num_dwords > 0)
		return STATUS_INVALID_PARAMETER;

	while (idx < num_dwords) {
		uint32_t hdr = dwords[idx];
		uint32_t opcode = GHCI_HEADER_OPCODE(hdr);
		uint32_t pkt_dw = GHCI_HEADER_DWORDS(hdr);
		uint32_t flags = GHCI_HEADER_FLAGS(hdr);

		if (pkt_dw == 0 || idx + pkt_dw > num_dwords)
			return STATUS_INVALID_PARAMETER;

		if (ghci_is_privileged_opcode(opcode, flags))
			return STATUS_PRIVILEGE_NOT_HELD;

		/* Nested secondary execution is forbidden in command buffers */
		if (opcode == GHCI_CMD_EXECUTE_COMMANDS)
			return STATUS_PRIVILEGE_NOT_HELD;

		idx += pkt_dw;
	}

	return STATUS_SUCCESS;
}

NTSTATUS
ghci_patch_flat_buffer(uint32_t *dwords, uint32_t num_dwords,
		       const GHCI_PATCH_LOC *patches, uint32_t num_patches)
{
	uint32_t i;

	if (!dwords)
		return STATUS_INVALID_PARAMETER;

	for (i = 0; i < num_patches; i++) {
		const GHCI_PATCH_LOC *p = &patches[i];
		uint64_t addr = p->alloc_phys_addr + p->alloc_offset;

		if (p->dword_offset >= num_dwords)
			return STATUS_INVALID_PARAMETER;

		dwords[p->dword_offset] = (uint32_t)(addr & 0xFFFFFFFFu);
		if (p->split_64) {
			uint32_t hi_off = p->patch_hi_offset ?
					  p->patch_hi_offset : (p->dword_offset + 1u);
			if (hi_off >= num_dwords)
				return STATUS_INVALID_PARAMETER;
			dwords[hi_off] = (uint32_t)(addr >> 32);
		}
	}

	return STATUS_SUCCESS;
}
