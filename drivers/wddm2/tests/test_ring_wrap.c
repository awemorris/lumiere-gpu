/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Unit tests for primary ring wrap-around, chained CMD_NOP tail padding
 * (> 255 dwords, W-11), and packet-by-packet flat stream wrapping.
 */

#include "mock_dxgkrnl.h"

#include <stdio.h>

/*
 * Drives odd-sized packets and large tail wraps (> 255 dwords) across multiple
 * ring wraps and verifies zero framing faults and clean drainage.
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

	/* Advances the ring past multiple full wraps using production ghci_ring_reserve_locked (W-61). */
	for (i = 0; i < 15000u; i++) {
		dwords = 5u + (i % 13u);
		TEST_CHECK(NT_SUCCESS(ghci_ring_lock_with_space(&m.adapter, dwords * 2u)));
		pkt = ghci_ring_reserve_locked(&m.adapter, dwords);
		TEST_CHECK(pkt != NULL);

		pkt[0] = GHCI_MAKE_HEADER(GHCI_CMD_NOP, dwords, 0);
		for (j = 1; j < dwords; j++)
			pkt[j] = 0;

		ghci_ring_commit(&m.adapter);
		ghci_lock_release(&m.adapter.ring.lock);
	}

	/*
	 * W-11: Position wptr so tail == 300 (> 255), then reserve a 400-dword
	 * slot. Must emit chained CMD_NOP packets (255 + 45) without truncating
	 * the 8-bit header dwords field!
	 */
	while (m.adapter.ring.wptr != cap - 300u) {
		uint32_t rem = (m.adapter.ring.wptr < cap - 300u) ?
			       ((cap - 300u) - m.adapter.ring.wptr) :
			       ((cap - m.adapter.ring.wptr) + (cap - 300u));
		uint32_t step = (rem > 200u) ? 200u : rem;
		if (m.adapter.ring.wptr + step > cap)
			step = cap - m.adapter.ring.wptr;
		TEST_CHECK(NT_SUCCESS(ghci_ring_lock_with_space(&m.adapter, step * 2u)));
		pkt = ghci_ring_reserve_locked(&m.adapter, step);
		TEST_CHECK(pkt != NULL);
		pkt[0] = GHCI_MAKE_HEADER(GHCI_CMD_NOP, step, 0);
		for (j = 1; j < step; j++)
			pkt[j] = 0;
		ghci_ring_commit(&m.adapter);
		ghci_lock_release(&m.adapter.ring.lock);
	}
	TEST_CHECK(m.adapter.ring.wptr == cap - 300u);
	{
		uint32_t pads_before = m.adapter.ring.nop_pad_count;
		TEST_CHECK(NT_SUCCESS(ghci_ring_lock_with_space(&m.adapter, 800u)));
		pkt = ghci_ring_reserve_locked(&m.adapter, 400u);
		TEST_CHECK(pkt != NULL);
		/* 300 dwords padded as 255 + 45 = 2 chained NOP packets. */
		TEST_CHECK(m.adapter.ring.nop_pad_count == pads_before + 2u);
		TEST_CHECK(GHCI_HEADER_DWORDS(m.adapter.ring.cpu_va[cap - 300u]) == 255u);
		TEST_CHECK(GHCI_HEADER_DWORDS(m.adapter.ring.cpu_va[cap - 45u]) == 45u);
		/* Fill the 400-dword reservation with two valid <= 255 NOPs. */
		pkt[0] = GHCI_MAKE_HEADER(GHCI_CMD_NOP, 200u, 0);
		for (j = 1; j < 200u; j++)
			pkt[j] = 0;
		pkt[200] = GHCI_MAKE_HEADER(GHCI_CMD_NOP, 200u, 0);
		for (j = 201; j < 400u; j++)
			pkt[j] = 0;
		ghci_ring_commit(&m.adapter);
		ghci_lock_release(&m.adapter.ring.lock);
	}

	/* W-10: Flat submission denied by default; enabled only with allow_unsafe_flat. */
	{
		GHCI_DEVICE dev;
		GHCI_CONTEXT ctx;
		uint32_t stream[512];
		uint32_t k;

		memset(&dev, 0, sizeof(dev));
		memset(&ctx, 0, sizeof(ctx));
		dev.adapter = &m.adapter;
		ctx.device = &dev;

		for (k = 0; k < 128u; k++) {
			stream[k * 4u + 0u] = GHCI_MAKE_HEADER(GHCI_CMD_BARRIER, 4u, 0);
			stream[k * 4u + 1u] = GHCI_STAGE_CS;
			stream[k * 4u + 2u] = GHCI_STAGE_CS;
			stream[k * 4u + 3u] = 0u;
		}
		TEST_CHECK(ghci_submit_flat(&ctx, stream, 512u, 0, 1u) == STATUS_ACCESS_DENIED);
		m.adapter.allow_unsafe_flat = 1u;
		TEST_CHECK(ghci_submit_flat(&ctx, stream, 512u, 0, 1u) == STATUS_SUCCESS);
	}

	/* Verifies zero framing faults and full drainage to WPTR == RPTR. */
	TEST_CHECK(m.hw.framing_fault_seen == 0);
	TEST_CHECK(m.adapter.ring.nop_pad_count > 0);
	TEST_CHECK(NT_SUCCESS(ghci_ring_emit_fence_and_wait(&m.adapter, NULL)));
	TEST_CHECK(GHCI_MMIO_READ32(m.adapter.mmio_base, GHCI_REG_RING_RPTR) ==
	       GHCI_MMIO_READ32(m.adapter.mmio_base, GHCI_REG_RING_WPTR));

	mock_dxgkrnl_fini(&m);
	printf("test_ring_wrap: ALL PASSED\n");
	return 0;
}
