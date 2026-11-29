/*
 * Lumiere GPU — Ring Wrap-Around & CMD_NOP Tail Padding Unit Tests
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "mock_dxgkrnl.h"
#include <assert.h>
#include <stdio.h>

int
main(void)
{
	MockDxgkrnl m;
	MockGhciHwConfig cfg;
	uint32_t i;
	uint32_t cap;

	memset(&cfg, 0, sizeof(cfg));
	cfg.cap_mmu = 0;
	cfg.cap_prot = 0;

	assert(mock_dxgkrnl_init(&m, &cfg) == 0);
	cap = m.adapter.ring.capacity_dwords;
	assert(cap == GHCI_KMD_RING_DWORDS);

	/* Advance ring past multiple full wraps with odd-sized packets */
	for (i = 0; i < 15000u; i++) {
		uint32_t dwords = 5u + (i % 13u);
		uint32_t *pkt = ghci_ring_begin_packet(&m.adapter, dwords);
		uint32_t j;
		assert(pkt != NULL);
		pkt[0] = GHCI_MAKE_HEADER(GHCI_CMD_NOP, dwords, 0);
		for (j = 1; j < dwords; j++)
			pkt[j] = 0;
		ghci_ring_commit(&m.adapter);
	}

	assert(m.adapter.ring.nop_pad_count > 0);
	assert(NT_SUCCESS(ghci_ring_emit_fence_and_wait(&m.adapter, NULL)));
	assert(GHCI_MMIO_READ32(m.adapter.mmio_base, GHCI_REG_RING_RPTR) ==
	       GHCI_MMIO_READ32(m.adapter.mmio_base, GHCI_REG_RING_WPTR));

	mock_dxgkrnl_fini(&m);
	printf("test_ring_wrap: ALL PASSED\n");
	return 0;
}
