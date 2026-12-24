/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Unit tests for primary ring wrap-around and CMD_NOP tail padding.
 */

#include "mock_dxgkrnl.h"

#include <stdio.h>

/*
 * Drives odd-sized packets across multiple ring wraps and verifies drainage.
 */
int
main(void)
{
	MockDxgkrnl m;
	MockGhciHwConfig cfg;
	uint32_t i;
	uint32_t j;
	uint32_t cap;
	uint32_t dwords;
	uint32_t *pkt;

	/* Initializes a minimal mock adapter without MMU or PROT. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.cap_mmu = 0;
	cfg.cap_prot = 0;

	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);
	cap = m.adapter.ring.capacity_dwords;
	TEST_CHECK(cap == GHCI_KMD_RING_DWORDS);

	/* Advances the ring past multiple full wraps with odd-sized NOP packets. */
	for (i = 0; i < 15000u; i++) {
		dwords = 5u + (i % 13u);
		pkt = ghci_ring_begin_packet(&m.adapter, dwords);
		TEST_CHECK(pkt != NULL);

		pkt[0] = GHCI_MAKE_HEADER(GHCI_CMD_NOP, dwords, 0);
		for (j = 1; j < dwords; j++)
			pkt[j] = 0;

		ghci_ring_commit(&m.adapter);
	}

	/* Verifies tail padding occurred and the ring drained to WPTR == RPTR. */
	TEST_CHECK(m.adapter.ring.nop_pad_count > 0);
	TEST_CHECK(NT_SUCCESS(ghci_ring_emit_fence_and_wait(&m.adapter, NULL)));
	TEST_CHECK(GHCI_MMIO_READ32(m.adapter.mmio_base, GHCI_REG_RING_RPTR) ==
	       GHCI_MMIO_READ32(m.adapter.mmio_base, GHCI_REG_RING_WPTR));

	mock_dxgkrnl_fini(&m);
	printf("test_ring_wrap: ALL PASSED\n");

	/* Succeeded: ring wrap tests passed. */
	return 0;
}
