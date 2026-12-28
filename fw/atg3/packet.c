/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * packet.c: structured GHCI 1.0/1.1 ring packet dispatch (GHCI_ONLY=1).
 *
 * Each packet delivered by atg_cp_ring carries its header in HW_PKT_HDR
 * (opcode in [7:0], dword count in [15:8], flags in [31:16]), its payload
 * address in HW_PKT_ADDR{_HI}, and its payload length in HW_PKT_DWORDS.
 * Errors are surfaced to the CP sequencer as a fault µop (op 0x3F) with
 * HW_FAULT_ADDR_OVR and optional HW_FAULT_SYNDROME / single-record fault log.
 */

#include "fw.h"
#include "hw.h"

void
fw_packet_run(
	uint32_t info)
{
	struct fw_reader packet;
	struct fw_command command;
	uint32_t tag;
	uint32_t hdr;
	uint64_t pkt_addr;

	tag = info & 0xFFu;
	hdr = hw_read(HW_PKT_HDR);
	pkt_addr = ((uint64_t)hw_read(HW_PKT_ADDR_HI) << 32) | hw_read(HW_PKT_ADDR);
	fw_reader_init(&packet, pkt_addr, hw_read(HW_PKT_DWORDS) * 4u);

	if ((hdr & 0x0000FF00u) == 0u || (hdr & 0xFFu) == 0u) {
		uint32_t fkind = 3u; /* GHCI_FAULT_KIND_BAD_REG */
		uint64_t fva = pkt_addr - 4ull;
		hw_write(HW_FAULT_ADDR_OVR_LO, (uint32_t)fva);
		hw_write(HW_FAULT_ADDR_OVR_HI, (uint32_t)(fva >> 32));
		hw_write(HW_UOP_LAST, (0x3Fu << 24) | ((fkind & 0xFu) << 8));
		hw_write(HW_DONE, 1);
		return;
	}

	command.number = hdr & 0xFFu;
	command.tag = tag;
	command.reader = &packet;
	command.aux = 0;
	command.status = FW_VK_SUCCESS;
	command.stop = 0;
	ghci_fault_va_clear();
	fw_command_decode(&command);

	if (command.status != FW_VK_SUCCESS) {
		uint32_t fkind = 1u; /* GHCI_FAULT_KIND_INVALID_OP */
		uint32_t op8 = hdr & 0xFFu;
		uint64_t fva;
		if (command.status == FW_VK_ERROR_FEATURE_NOT_PRESENT)
			fkind = 2u; /* GHCI_FAULT_KIND_KICK_ABSENT */
		else if (command.status == FW_VK_ERROR_FORMAT_NOT_SUPPORTED)
			fkind = 3u; /* GHCI_FAULT_KIND_BAD_REG */
		else if (command.status == -100)
			fkind = 9u; /* GHCI_FAULT_KIND_PAGE_FAULT */
		else if (command.status == -101)
			fkind = 10u; /* GHCI_FAULT_KIND_PERM_FAULT */
		else if (command.status == -102)
			fkind = 6u; /* GHCI_FAULT_KIND_PROT_FAULT */
		else if (command.status == FW_VK_ERROR_DEVICE_LOST)
			fkind = 5u; /* GHCI_FAULT_KIND_AXI_ERROR */
		if ((op8 >= 0x10u && op8 <= 0x18u) ||
		    (fkind == 3u && (op8 != 0x32u || !ghci_sec_fault_va_valid())) ||
		    (op8 == 0x35u && ((hdr >> 16) & 1u) != 0u))
			tag = 0u;
		fva = ghci_sec_fault_va_valid() ? ghci_sec_fault_va() : (pkt_addr - 4ull);
		hw_write(HW_FAULT_ADDR_OVR_LO, (uint32_t)fva);
		hw_write(HW_FAULT_ADDR_OVR_HI, (uint32_t)(fva >> 32));
		if (tag != 0u) {
			fw_ghci_mark_faulted();
			if (ghci_fault_log_write(ghci_bound_session(), fva,
				(fkind & 0xFu) | ((command.aux & 0xFFFu) << 20)) != 0) {
				hw_write(HW_DONE, 1);
				return;
			}
		}
		if (command.aux != 0u)
			hw_write(HW_FAULT_SYNDROME, command.aux & 0xFFFFu);
		hw_write(HW_UOP_LAST, (0x3Fu << 24) | ((tag & 0xFFu) << 16) | ((fkind & 0xFu) << 8));
	}

	/* The ring moves on once the µops of the packet are taken. */
	hw_write(HW_DONE, 1);
}
