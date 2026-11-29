/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Host mock dxgkrnl and software GHCI 1.0 hardware simulator.
 */

#ifndef MOCK_DXGKRNL_H
#define MOCK_DXGKRNL_H

#include "ghci_kmd.h"
#include "ghci_hw.h"
#include "ghci_ring.h"
#include "ghci_session.h"
#include "ghci_sched.h"
#include "ghci_vidmm.h"
#include "ghci_disp.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOCK_HW_MAX_TRACKED_SESSIONS	128u
#define MOCK_HW_MAX_MODES		4u

/*
 * Capability and fault-injection knobs for the software GHCI hardware mock.
 */
typedef struct MockGhciHwConfig {
	uint8_t cap_mmu;
	uint8_t cap_prot;
	uint8_t cap_mem;
	uint8_t cap_boot_disp;
	uint8_t cap_disp;
	uint8_t cap_blt;
	uint16_t max_sessions;
	uint16_t prot_grants_max;
	uint8_t boot_fb_active;
	uint8_t force_need_pt_mem_once;
} MockGhciHwConfig;

/*
 * Software-simulated GHCI 1.0 device registers, session table, and counters.
 */
typedef struct MockGhciHw {
	MockGhciHwConfig cfg;

	/* Register file. */
	uint32_t regs[0x200u / 4u];
	uint8_t mmu_enabled;
	uint8_t prot_enabled;
	uint16_t bound_session;

	/* Open sessions tracked by simulated CP. */
	uint16_t open_sessions[MOCK_HW_MAX_TRACKED_SESSIONS];
	uint32_t open_count;
	uint32_t max_concurrent_sessions_seen;
	uint32_t prot_grants_used;
	uint8_t need_pt_mem_injected;

	/* Fault and display state. */
	uint64_t fault_log_ring_pa;
	uint32_t fault_log_cap;
	uint64_t fault_log_comp_pa;
	uint64_t fault_log_seq;

	uint64_t disp_event_ring_pa;
	uint32_t disp_event_cap;
	uint8_t disp_event_mask;
	uint64_t disp_event_seq;
	uint8_t disp_enabled;
	uint64_t active_fb_pa;
	uint32_t active_fb_stride;

	uint8_t edid[128];
	GhciDisplayModeDesc fixed_modes[MOCK_HW_MAX_MODES];
	uint32_t fixed_mode_count;

	/* Packet trace counters. */
	uint64_t cnt_session_open;
	uint64_t cnt_session_close;
	uint64_t cnt_vm_map;
	uint64_t cnt_vm_unmap;
	uint64_t cnt_bind_session;
	uint64_t cnt_exec;
	uint64_t cnt_fence;
	uint64_t cnt_write_mem;
	uint64_t cnt_copy_buffer;
	uint64_t cnt_disp_set;
	uint64_t cnt_disp_flip;
	uint64_t cnt_disp_set_mode;
	uint64_t cnt_disp_i2c;
	uint64_t cnt_disp_event_setup;
	uint32_t illegal_session_packet_seen;
} MockGhciHw;

/*
 * Host test harness pairing a MockGhciHw instance with a GHCI_ADAPTER.
 */
typedef struct MockDxgkrnl {
	MockGhciHw hw;
	GHCI_ADAPTER adapter;
	uint64_t completed_fences[4];
	uint32_t dma_completed_events;
	uint32_t vsync_events;
} MockDxgkrnl;

/* Global active mock HW pointer for MMIO hooks. */
void mock_ghci_hw_bind(MockGhciHw *hw);
void mock_ghci_hw_init(MockGhciHw *hw, const MockGhciHwConfig *cfg);
void mock_ghci_hw_inject_session_fault(MockGhciHw *hw, uint16_t session_id, uint32_t fault_kind, uint64_t fault_addr);

int mock_dxgkrnl_init(MockDxgkrnl *m, const MockGhciHwConfig *cfg);
void mock_dxgkrnl_fini(MockDxgkrnl *m);

#ifdef __cplusplus
}
#endif

#endif /* MOCK_DXGKRNL_H */
