/*
 * Lumiere GPU — Session Virtualizer, Monitored Fence & TDR Unit Tests
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "mock_dxgkrnl.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

static void
test_eviction_over_max_sessions(void)
{
	MockDxgkrnl m;
	MockGhciHwConfig cfg;
	GHCI_PROCESS_VM *vms[64];
	GHCI_DEVICE devs[64];
	GHCI_CONTEXT ctxs[64];
	uint32_t i;

	memset(&cfg, 0, sizeof(cfg));
	cfg.cap_mmu = 1;
	cfg.cap_mem = 1;
	cfg.max_sessions = 15;
	cfg.force_need_pt_mem_once = 1;

	assert(mock_dxgkrnl_init(&m, &cfg) == 0);
	assert(m.hw.mmu_enabled == 1);
	assert(m.adapter.max_sessions == 15);

	/* Create 64 logical processes (0 = pinned compositor) */
	for (i = 0; i < 64u; i++) {
		assert(NT_SUCCESS(ghci_vm_create(&m.adapter, (i == 0) ? 1u : 0u, &vms[i])));
		assert(vms[i]->logical_session_id >= GHCI_SESSION_CLIENT_MIN);
		assert(vms[i]->logical_session_id <= GHCI_SESSION_CLIENT_MAX);
		assert(NT_SUCCESS(ghci_vidmm_update_page_table(
			&m.adapter, vms[i], 0x100000ULL + i * 0x10000ULL,
			0x20000000ULL + i * 0x10000ULL, 0x4000ULL,
			GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE, 1)));
		devs[i].adapter = &m.adapter;
		devs[i].vm = vms[i];
		ctxs[i].device = &devs[i];
		ctxs[i].node_ordinal = 0;
		ctxs[i].invalidated = 0;
	}

	/* Submit across all 64 VMs, forcing LRU eviction above 15 */
	for (i = 0; i < 64u; i++) {
		assert(NT_SUCCESS(ghci_submit_virtual(&ctxs[i], 0x100000ULL + i * 0x10000ULL,
						      16u, 0, i + 1u)));
	}
	ghci_process_irq_or_poll(&m.adapter);

	assert(m.hw.illegal_session_packet_seen == 0);
	assert(m.hw.max_concurrent_sessions_seen <= 15u);
	assert(m.adapter.session_mgr->eviction_count == (64u - 15u));
	assert(m.adapter.session_mgr->replay_map_count > 0);
	/* Pinned compositor (VM 0) must still be open */
	assert(vms[0]->hw_session_open == 1);

	/* Monitored fence signal (CMD_WRITE_MEM) & wait (CMD_WAIT_FENCE) */
	assert(NT_SUCCESS(ghci_signal_monitored_fence(&ctxs[0], 0x100000ULL, 42ULL)));
	assert(m.hw.cnt_write_mem == 1);
	assert(NT_SUCCESS(ghci_wait_monitored_fence(&ctxs[0], 0x100000ULL, 42ULL)));

	/* Per-session fault isolation: fault VM 0, innocent VM 63 remains unaffected */
	mock_ghci_hw_inject_session_fault(&m.hw, vms[0]->logical_session_id,
					  GHCI_FAULT_KIND_PAGE_FAULT, 0xDEAD0000ULL);
	ghci_process_irq_or_poll(&m.adapter);
	assert(vms[0]->guilty_fault == 1);
	assert(vms[0]->hw_session_open == 0);
	assert(vms[63]->guilty_fault == 0);
	assert(ghci_submit_virtual(&ctxs[0], 0x100000ULL, 8u, 0, 99u) == STATUS_DEVICE_HUNG);
	assert(NT_SUCCESS(ghci_submit_virtual(&ctxs[63], 0x100000ULL + 63u * 0x10000ULL,
					      8u, 0, 100u)));

	/* TDR reset & recovery */
	assert(NT_SUCCESS(ghci_tdr_reset_from_timeout(&m.adapter)));
	assert(m.adapter.tdr_reset_count == 1);
	assert(m.hw.mmu_enabled == 1);
	assert(vms[63]->hw_session_open == 0); /* Lazy replay on next submit */
	assert(NT_SUCCESS(ghci_submit_virtual(&ctxs[63], 0x100000ULL + 63u * 0x10000ULL,
					      8u, 0, 101u)));
	assert(vms[63]->hw_session_open == 1);

	for (i = 0; i < 64u; i++)
		ghci_vm_destroy(&m.adapter, vms[i]);
	mock_dxgkrnl_fini(&m);
}

static void
test_no_eviction_when_within_max_sessions(void)
{
	MockDxgkrnl m;
	MockGhciHwConfig cfg;
	GHCI_PROCESS_VM *vms[40];
	GHCI_DEVICE devs[40];
	GHCI_CONTEXT ctxs[40];
	uint32_t i;

	memset(&cfg, 0, sizeof(cfg));
	cfg.cap_mmu = 1;
	cfg.max_sessions = 64;

	assert(mock_dxgkrnl_init(&m, &cfg) == 0);
	assert(m.adapter.max_sessions == 64);

	for (i = 0; i < 40u; i++) {
		assert(NT_SUCCESS(ghci_vm_create(&m.adapter, 0, &vms[i])));
		assert(NT_SUCCESS(ghci_vidmm_update_page_table(
			&m.adapter, vms[i], 0x200000ULL, 0x30000000ULL, 0x1000ULL,
			GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE, 1)));
		devs[i].adapter = &m.adapter;
		devs[i].vm = vms[i];
		ctxs[i].device = &devs[i];
		ctxs[i].invalidated = 0;
		assert(NT_SUCCESS(ghci_submit_virtual(&ctxs[i], 0x200000ULL, 8u, 0, i + 1u)));
	}

	assert(m.hw.illegal_session_packet_seen == 0);
	assert(m.adapter.session_mgr->eviction_count == 0);
	assert(m.hw.cnt_session_close == 0);
	assert(m.hw.open_count == 40u);

	for (i = 0; i < 40u; i++)
		ghci_vm_destroy(&m.adapter, vms[i]);
	mock_dxgkrnl_fini(&m);
}

static void
test_prot_mode_no_grant(void)
{
	MockDxgkrnl m;
	MockGhciHwConfig cfg;
	GHCI_PROCESS_VM *vm;

	memset(&cfg, 0, sizeof(cfg));
	cfg.cap_mmu = 0;
	cfg.cap_prot = 1;
	cfg.max_sessions = 15;
	cfg.prot_grants_max = 1;

	assert(mock_dxgkrnl_init(&m, &cfg) == 0);
	assert(m.adapter.cap_mmu == 0);
	assert(m.adapter.cap_prot == 1);
	assert(NT_SUCCESS(ghci_vm_create(&m.adapter, 0, &vm)));

	assert(NT_SUCCESS(ghci_acquire_hw_session(&m.adapter, vm)));
	/* First READ-only map consumes the 1 grant */
	assert(NT_SUCCESS(ghci_vm_map_range(&m.adapter, vm, 0x1000ULL, 0x1000ULL,
					    0x1000ULL, GHCI_VM_FLAG_READ)));
	/* Second READ-only map hits GHCI_VM_MAP_NO_GRANT -> STATUS_NO_MEMORY */
	assert(ghci_vm_map_range(&m.adapter, vm, 0x2000ULL, 0x2000ULL,
				 0x1000ULL, GHCI_VM_FLAG_READ) == STATUS_NO_MEMORY);

	ghci_vm_destroy(&m.adapter, vm);
	mock_dxgkrnl_fini(&m);
}

int
main(void)
{
	test_eviction_over_max_sessions();
	test_no_eviction_when_within_max_sessions();
	test_prot_mode_no_grant();
	printf("test_session_virt: ALL PASSED\n");
	return 0;
}
