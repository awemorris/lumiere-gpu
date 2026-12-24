/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Unit tests for session virtualization, monitored fences, fault isolation,
 * and TDR recovery.
 */

#include "mock_dxgkrnl.h"

#include <stdio.h>
#include <stdlib.h>

static void test_eviction_over_max_sessions(void);
static void test_no_eviction_when_within_max_sessions(void);
static void test_prot_mode_no_grant(void);

/*
 * Runs all session virtualizer, monitored fence, and TDR unit tests.
 */
int
main(void)
{
	/* Runs LRU eviction, no-eviction, and PROT grant exhaustion suites. */
	test_eviction_over_max_sessions();
	test_no_eviction_when_within_max_sessions();
	test_prot_mode_no_grant();
	printf("test_session_virt: ALL PASSED\n");

	/* Succeeded: all session virtualizer tests passed. */
	return 0;
}

/* Verifies LRU eviction, pinned compositor retention, fault isolation, and TDR. */
static void
test_eviction_over_max_sessions(void)
{
	MockDxgkrnl m;
	MockGhciHwConfig cfg;
	GHCI_PROCESS_VM *vms[64];
	GHCI_DEVICE devs[64];
	GHCI_CONTEXT ctxs[64];
	uint32_t i;
	uint8_t pinned;

	/* Configures a 15-slot MMU adapter with forced NEED_PT_MEM retry. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.cap_mmu = 1;
	cfg.cap_mem = 1;
	cfg.max_sessions = 15;
	cfg.force_need_pt_mem_once = 1;

	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);
	TEST_CHECK(m.hw.mmu_enabled == 1);
	TEST_CHECK(m.adapter.max_sessions == 15);

	/* Creates 64 logical process VMs with VM 0 pinned for the compositor. */
	for (i = 0; i < 64u; i++) {
		pinned = 0u;
		if (i == 0)
			pinned = 1u;

		TEST_CHECK(NT_SUCCESS(ghci_vm_create(&m.adapter, pinned, &vms[i])));
		TEST_CHECK(vms[i]->logical_session_id >= GHCI_SESSION_CLIENT_MIN);
		TEST_CHECK(vms[i]->logical_session_id <= GHCI_SESSION_CLIENT_MAX);
		TEST_CHECK(NT_SUCCESS(ghci_vidmm_update_page_table(&m.adapter,
							       vms[i],
							       0x100000ULL + i * 0x10000ULL,
							       0x20000000ULL + i * 0x10000ULL,
							       0x4000ULL,
							       GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
							       1)));
		devs[i].adapter = &m.adapter;
		devs[i].vm = vms[i];
		ctxs[i].device = &devs[i];
		ctxs[i].node_ordinal = 0;
		ctxs[i].invalidated = 0;
	}

	/* Submits across all 64 VMs, forcing LRU eviction above 15 HW slots. */
	for (i = 0; i < 64u; i++) {
		TEST_CHECK(NT_SUCCESS(ghci_submit_virtual(&ctxs[i],
						      0x100000ULL + i * 0x10000ULL,
						      16u,
						      0,
						      i + 1u)));
	}

	ghci_process_irq_or_poll(&m.adapter);

	TEST_CHECK(m.hw.illegal_session_packet_seen == 0);
	TEST_CHECK(m.hw.max_concurrent_sessions_seen <= 15u);
	TEST_CHECK(m.adapter.session_mgr->eviction_count == (64u - 15u));
	TEST_CHECK(m.adapter.session_mgr->replay_map_count > 0);
	TEST_CHECK(vms[0]->hw_session_open == 1);

	/* Exercises monitored fence signal (CMD_WRITE_MEM); ring wait is NOT_SUPPORTED (W-09). */
	TEST_CHECK(NT_SUCCESS(ghci_signal_monitored_fence(&ctxs[0], 0x100000ULL, 42ULL)));
	TEST_CHECK(m.hw.cnt_write_mem == 1);
	TEST_CHECK(ghci_wait_monitored_fence(&ctxs[0], 0x100000ULL, 42ULL) == STATUS_NOT_SUPPORTED);
	TEST_CHECK(m.hw.cnt_wait_fence == 0);

	/*
	 * W-05 + W-40: Injects a fault on VM 0 via the hardware fault log ring.
	 * In IRQ context, VM 0 is marked guilty & fault_close_pending WITHOUT
	 * closing the session or freeing PT pages; PASSIVE_LEVEL reap emits
	 * CMD_SESSION_CLOSE + fence and ONLY THEN frees slot and PT pages.
	 */
	{
		uint64_t closes_before = m.hw.cnt_session_close;
		uint32_t open_before = m.hw.open_count;

		mock_ghci_hw_inject_session_fault(&m.hw,
						  vms[0]->logical_session_id,
						  GHCI_FAULT_KIND_PAGE_FAULT,
						  0xDEAD0000ULL);
		ghci_process_irq_or_poll(&m.adapter);
		TEST_CHECK(vms[0]->guilty_fault == 1);
		TEST_CHECK(vms[0]->fault_close_pending == 1);
		TEST_CHECK(vms[0]->hw_session_open == 1);
		TEST_CHECK(vms[0]->init_pt.dma_pa != 0);
		TEST_CHECK(m.hw.open_count == open_before);
		TEST_CHECK(m.hw.cnt_session_close == closes_before);
		TEST_CHECK(vms[63]->guilty_fault == 0);
		TEST_CHECK(ghci_submit_virtual(&ctxs[0], 0x100000ULL, 8u, 0, 99u) == STATUS_DEVICE_HUNG);

		/* PASSIVE_LEVEL reap closes the faulted session and releases PT pages. */
		TEST_CHECK(NT_SUCCESS(ghci_session_reap_faulted(&m.adapter)));
		TEST_CHECK(vms[0]->hw_session_open == 0);
		TEST_CHECK(vms[0]->fault_close_pending == 0);
		TEST_CHECK(vms[0]->init_pt.dma_pa == 0);
		TEST_CHECK(m.hw.cnt_session_close == closes_before + 1u);
		TEST_CHECK(m.hw.open_count == open_before - 1u);
		TEST_CHECK(m.hw.pt_double_alloc_seen == 0);
	}

	TEST_CHECK(NT_SUCCESS(ghci_submit_virtual(&ctxs[63],
					      0x100000ULL + 63u * 0x10000ULL,
					      8u,
					      0,
					      100u)));

	/* Exercises TDR reset and lazy shadow VMA replay on next submit. */
	TEST_CHECK(NT_SUCCESS(ghci_tdr_reset_from_timeout(&m.adapter)));
	TEST_CHECK(m.adapter.tdr_reset_count == 1);
	TEST_CHECK(m.hw.mmu_enabled == 1);
	TEST_CHECK(vms[63]->hw_session_open == 0);
	TEST_CHECK(NT_SUCCESS(ghci_submit_virtual(&ctxs[63],
					      0x100000ULL + 63u * 0x10000ULL,
					      8u,
					      0,
					      101u)));
	TEST_CHECK(vms[63]->hw_session_open == 1);

	for (i = 0; i < 64u; i++)
		ghci_vm_destroy(&m.adapter, vms[i]);

	mock_dxgkrnl_fini(&m);
}

/* Verifies zero evictions occur when live VMs fit within max_sessions. */
static void
test_no_eviction_when_within_max_sessions(void)
{
	MockDxgkrnl m;
	MockGhciHwConfig cfg;
	GHCI_PROCESS_VM *vms[40];
	GHCI_DEVICE devs[40];
	GHCI_CONTEXT ctxs[40];
	uint32_t i;

	/* Configures a 64-slot MMU adapter for 40 concurrent VMs. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.cap_mmu = 1;
	cfg.max_sessions = 64;

	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);
	TEST_CHECK(m.adapter.max_sessions == 64);

	/* Creates and submits on 40 VMs without exceeding hardware slots. */
	for (i = 0; i < 40u; i++) {
		TEST_CHECK(NT_SUCCESS(ghci_vm_create(&m.adapter, 0, &vms[i])));
		TEST_CHECK(NT_SUCCESS(ghci_vidmm_update_page_table(&m.adapter,
							       vms[i],
							       0x200000ULL,
							       0x30000000ULL,
							       0x1000ULL,
							       GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
							       1)));
		devs[i].adapter = &m.adapter;
		devs[i].vm = vms[i];
		ctxs[i].device = &devs[i];
		ctxs[i].invalidated = 0;
		TEST_CHECK(NT_SUCCESS(ghci_submit_virtual(&ctxs[i], 0x200000ULL, 8u, 0, i + 1u)));
	}

	/* Verifies zero evictions and zero session-close packets were emitted. */
	TEST_CHECK(m.hw.illegal_session_packet_seen == 0);
	TEST_CHECK(m.adapter.session_mgr->eviction_count == 0);
	TEST_CHECK(m.hw.cnt_session_close == 0);
	TEST_CHECK(m.hw.open_count == 40u);

	for (i = 0; i < 40u; i++)
		ghci_vm_destroy(&m.adapter, vms[i]);

	mock_dxgkrnl_fini(&m);
}

/* Verifies PROT-mode grant exhaustion returns STATUS_NO_MEMORY. */
static void
test_prot_mode_no_grant(void)
{
	MockDxgkrnl m;
	MockGhciHwConfig cfg;
	GHCI_PROCESS_VM *vm;

	/* Configures a PROT-only adapter with a single read-only grant slot. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.cap_mmu = 0;
	cfg.cap_prot = 1;
	cfg.max_sessions = 15;
	cfg.prot_grants_max = 1;

	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);
	TEST_CHECK(m.adapter.cap_mmu == 0);
	TEST_CHECK(m.adapter.cap_prot == 1);
	TEST_CHECK(NT_SUCCESS(ghci_vm_create(&m.adapter, 0, &vm)));

	TEST_CHECK(NT_SUCCESS(ghci_acquire_hw_session(&m.adapter, vm)));

	/* Consumes the single read-only grant, then expects STATUS_NO_MEMORY. */
	TEST_CHECK(NT_SUCCESS(ghci_vm_map_range(&m.adapter,
					    vm,
					    0x1000ULL,
					    0x1000ULL,
					    0x1000ULL,
					    GHCI_VM_FLAG_READ)));
	TEST_CHECK(ghci_vm_map_range(&m.adapter,
				 vm,
				 0x2000ULL,
				 0x2000ULL,
				 0x1000ULL,
				 GHCI_VM_FLAG_READ) == STATUS_NO_MEMORY);

	ghci_vm_destroy(&m.adapter, vm);
	mock_dxgkrnl_fini(&m);
}
