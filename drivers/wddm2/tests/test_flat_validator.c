/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Unit tests for flat-mode packet validation and address patching.
 */

#include "ghci_vidmm.h"

#include <stdio.h>
#include <stdlib.h>

#define TEST_CHECK(cond) do { \
	if (!(cond)) { \
		fprintf(stderr, "TEST_CHECK failed at %s:%d: %s\n", \
			__FILE__, __LINE__, #cond); \
		abort(); \
	} \
} while (0)

/*
 * Exercises flat-mode packet validation, privilege rejection, and 64-bit
 * relocation patching.
 */
int
main(void)
{
	uint32_t valid_buf[8] = {
		GHCI_MAKE_HEADER(GHCI_CMD_DRAW, 5u, 0), 3u, 1u, 0u, 0u,
		GHCI_MAKE_HEADER(GHCI_CMD_NOP, 3u, 0), 0u, 0u
	};
	uint32_t zero_dw_buf[2] = {
		GHCI_MAKE_HEADER(GHCI_CMD_NOP, 0u, 0), 0u
	};
	uint32_t overrun_buf[2] = {
		GHCI_MAKE_HEADER(GHCI_CMD_DRAW, 5u, 0), 0u
	};
	static const uint32_t forbidden_ops[] = {
		GHCI_CMD_VM_MAP,
		GHCI_CMD_VM_UNMAP,
		GHCI_CMD_SESSION_OPEN,
		GHCI_CMD_SESSION_CLOSE,
		GHCI_CMD_BIND_SESSION,
		GHCI_CMD_QUERY_CAPS,
		GHCI_CMD_FAULT_LOG_SETUP,
		GHCI_CMD_VM_QUERY_PT_MEM,
		GHCI_CMD_MMU_ENABLE,
		GHCI_CMD_EXECUTE_COMMANDS,
		GHCI_CMD_FENCE,
		GHCI_CMD_WAIT_FENCE,
		GHCI_CMD_DISP_SET,
		GHCI_CMD_FLIP,
		GHCI_CMD_DISP_SET_MODE,
		GHCI_CMD_DISP_QUERY_STATE,
		GHCI_CMD_DISP_SET_CURSOR,
		GHCI_CMD_DISP_QUERY_MODES,
		GHCI_CMD_DISP_EVENT_SETUP,
		GHCI_CMD_DISP_I2C_XFER,
	};
	uint32_t i;
	uint32_t pkt[4];
	uint32_t ts_host[4];
	uint32_t ts_va[4];
	GHCI_PATCH_LOC patch;

	/* Verifies valid packets pass while zero-dword and overrun packets fail. */
	TEST_CHECK(ghci_validate_flat_packets(valid_buf, 8u) == STATUS_SUCCESS);
	TEST_CHECK(ghci_validate_flat_packets(zero_dw_buf, 2u) == STATUS_INVALID_PARAMETER);
	TEST_CHECK(ghci_validate_flat_packets(overrun_buf, 2u) == STATUS_INVALID_PARAMETER);

	/* Verifies every privileged or nested-execute opcode is rejected. */
	for (i = 0; i < sizeof(forbidden_ops) / sizeof(forbidden_ops[0]); i++) {
		pkt[0] = GHCI_MAKE_HEADER(forbidden_ops[i], 4u, 0);
		pkt[1] = 0u;
		pkt[2] = 0u;
		pkt[3] = 0u;
		TEST_CHECK(ghci_validate_flat_packets(pkt, 4u) == STATUS_PRIVILEGE_NOT_HELD);
	}

	/* Rejects CMD_WRITE_TIMESTAMP with HOST_PA, but allows GPUVA timestamps. */
	ts_host[0] = GHCI_MAKE_HEADER(GHCI_CMD_WRITE_TIMESTAMP, 4u, GHCI_TIMESTAMP_FLAG_HOST_PA);
	ts_host[1] = 0u;
	ts_host[2] = 0u;
	ts_host[3] = 0u;
	TEST_CHECK(ghci_validate_flat_packets(ts_host, 4u) == STATUS_PRIVILEGE_NOT_HELD);

	ts_va[0] = GHCI_MAKE_HEADER(GHCI_CMD_WRITE_TIMESTAMP, 4u, 0);
	ts_va[1] = 0u;
	ts_va[2] = 0u;
	ts_va[3] = 0u;
	TEST_CHECK(ghci_validate_flat_packets(ts_va, 4u) == STATUS_SUCCESS);

	/* Verifies 64-bit split physical address patching into command dwords. */
	patch.dword_offset = 1u;
	patch.patch_hi_offset = 2u;
	patch.alloc_phys_addr = 0x123456789ABC0000ULL;
	patch.alloc_offset = 0x1000ULL;
	patch.split_64 = 1;
	TEST_CHECK(ghci_patch_flat_buffer(ts_va, 4u, &patch, 1u) == STATUS_SUCCESS);
	TEST_CHECK(ts_va[1] == 0x9ABC1000u);
	TEST_CHECK(ts_va[2] == 0x12345678u);

	printf("test_flat_validator: ALL PASSED\n");

	/* Succeeded: all flat validator tests passed. */
	return 0;
}
