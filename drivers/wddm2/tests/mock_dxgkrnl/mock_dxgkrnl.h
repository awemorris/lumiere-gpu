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

#include <stdio.h>
#include <stdlib.h>

/* Always-evaluated test assertion (never compiled out under -DNDEBUG, W-35). */
#define TEST_CHECK(cond) do { \
	if (!(cond)) { \
		fprintf(stderr, "TEST_CHECK failed at %s:%d: %s\n", \
			__FILE__, __LINE__, #cond); \
		abort(); \
	} \
} while (0)

#ifdef __cplusplus
extern "C" {
#endif

#define MOCK_HW_MAX_TRACKED_SESSIONS	128u
#define MOCK_HW_MAX_MODES		4u
#define MOCK_HW_MAX_S0_MAPS		16u
#define MOCK_HW_MAX_CLIENT_MAPS		64u
#define MOCK_HW_MAX_DSQ_QUEUE		32u
#define MOCK_HW_MAX_OWNED_PT		512u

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

	/* GHCI 1.1 & custom geometry/capability knobs (0 = GHCI 1.0 defaults). */
	uint16_t ghci_minor;
	uint8_t has_custom_widths;
	uint8_t va_bits_enc;
	uint8_t pa_bits_enc;
	uint32_t ext_cap_feature2;
	uint8_t has_custom_mem;
	uint64_t vram_base;
	uint64_t vram_size;
	uint64_t fw_vram_base;
	uint64_t fw_vram_size;
	uint64_t host_limit;
	uint8_t display_count;
	uint8_t tmds_scramble;
	uint32_t pclk_min_khz;
	uint32_t pclk_max_khz;
	uint8_t l2_kb;
	uint8_t num_su;
	uint8_t force_zero_su;
	uint8_t cap_msaa;
	uint8_t cap_indirect_draw;
	uint8_t cap_mesh_shader;

	/* Spec-driven test & fault-injection knobs (W-01..W-07, W-12, W-23, W-49). */
	uint8_t cap_boot_cpfw;
	uint8_t cpfw_no_image;
	uint8_t cpfw_hang;
	uint8_t disable_secondary_ring;
	uint16_t force_cap_block_ver;
	uint8_t stall_ring;
	uint8_t stall_reset;
	uint32_t async_dsq_delay;
	uint32_t sim_tick_us; /* Simulated sleep tick in us (0 => 1000 us, W-54) */

	/* W-49: PT tracking, unmap NEED_BUF, DSQ stall/reject/cancel, S0 fail knobs. */
	uint8_t always_need_pt_mem;
	uint32_t need_pt_mem_bytes;
	uint8_t need_pt_mem_per_2mib;
	uint8_t force_unmap_need_buf_once;
	uint8_t stall_dsq;
	uint32_t reject_mode_pclk_khz;
	uint8_t cancel_next_flip;
	uint32_t fail_s0_map_after_n; /* Fail N-th S0 CMD_VM_MAP with COLLISION (W-43) */
	uint32_t paced_job_us;        /* W-54(a): per-EXECUTE_COMMANDS simulated execution duration */
} MockGhciHwConfig;

typedef struct MockS0Mapping {
	uint8_t valid;
	uint16_t session_id;
	uint64_t gpu_va;
	uint64_t phys;
	uint64_t size;
	uint32_t flags;
} MockS0Mapping;

typedef struct MockOwnedPt {
	uint8_t valid;
	uint16_t owner_sid;
	uint64_t pa;
	uint32_t bytes;
	uint64_t map_va;
	uint64_t map_size;
} MockOwnedPt;

typedef struct MockDsqEntry {
	uint8_t valid;
	uint32_t ticks_left;
	uint32_t dwords;
	uint32_t pkt[16];
} MockDsqEntry;

/*
 * Software-simulated GHCI 1.0/1.1 device registers, session table, and counters.
 */
typedef struct MockGhciHw {
	MockGhciHwConfig cfg;

	/* Register file. */
	uint32_t regs[0x200u / 4u];
	uint8_t mmu_enabled;
	uint8_t prot_enabled;
	uint8_t cpfw_running;
	uint16_t bound_session;
	uint32_t cpfw_start_count;

	/* Session 0 and client VA mapping tables tracked by simulated MMU (W-07, W-43, W-50). */
	MockS0Mapping s0_maps[MOCK_HW_MAX_S0_MAPS];
	MockS0Mapping client_maps[MOCK_HW_MAX_CLIENT_MAPS];
	uint32_t s0_map_call_count;
	uint64_t sim_time_us;
	uint64_t ring_resume_us;
	uint32_t ts_stages[8];
	uint32_t ts_stage_count;

	/* Hardware-owned page-table pages tracked for reuse/leak checks (W-38..W-41, W-49). */
	MockOwnedPt owned_pt[MOCK_HW_MAX_OWNED_PT];
	uint32_t owned_pt_count;
	uint32_t pt_double_alloc_seen;
	uint8_t unmap_need_buf_injected;

	/* Deferred asynchronous DSQ FIFO queue (W-12, W-45, W-49). */
	MockDsqEntry dsq_queue[MOCK_HW_MAX_DSQ_QUEUE];
	uint32_t dsq_head;
	uint32_t dsq_tail;
	uint32_t dsq_count;
	uint32_t dsq_deferred_completed;
	uint32_t dsq_cancelled_on_reset;

	/* Open sessions tracked by simulated CP (faulted sessions stay open until CLOSE). */
	uint16_t open_sessions[MOCK_HW_MAX_TRACKED_SESSIONS];
	uint8_t session_faulted[MOCK_HW_MAX_TRACKED_SESSIONS];
	uint32_t open_count;
	uint32_t max_concurrent_sessions_seen;
	uint32_t prot_grants_used;
	uint8_t need_pt_mem_injected;

	/* Fault and display state. */
	uint8_t fault_log_enabled;
	uint64_t fault_log_ring_pa;
	uint32_t fault_log_cap;
	uint64_t fault_log_comp_pa;
	uint64_t fault_log_setup_next_seq;
	uint64_t fault_log_seq;

	uint64_t disp_event_ring_pa;
	uint32_t disp_event_cap;
	uint8_t disp_event_mask;
	uint64_t disp_event_seq;
	uint8_t disp_enabled;
	uint64_t active_fb_pa;
	uint32_t active_fb_stride;

	/* Per-DC display tracking (GHCI 1.1 multi-DC). */
	uint64_t disp_dc_event_ring_pa[GHCI_DISP_MAX_DISPLAYS];
	uint32_t disp_dc_event_cap[GHCI_DISP_MAX_DISPLAYS];
	uint8_t disp_dc_event_mask[GHCI_DISP_MAX_DISPLAYS];
	uint32_t disp_dc_event_seq[GHCI_DISP_MAX_DISPLAYS];
	uint8_t disp_dc_enabled[GHCI_DISP_MAX_DISPLAYS];
	uint8_t disp_dc_mode_set[GHCI_DISP_MAX_DISPLAYS];
	GhciDisplayModeDesc disp_dc_active_mode[GHCI_DISP_MAX_DISPLAYS];
	uint64_t disp_dc_fb_pa[GHCI_DISP_MAX_DISPLAYS];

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
	uint64_t cnt_wait_fence;
	uint64_t cnt_write_mem;
	uint64_t cnt_copy_buffer;
	uint64_t cnt_barrier;
	uint64_t cnt_barrier2;
	uint64_t cnt_dispatch_base;
	uint64_t cnt_disp_set;
	uint64_t cnt_disp_flip;
	uint64_t cnt_disp_set_mode;
	uint64_t cnt_disp_i2c;
	uint64_t cnt_disp_event_setup;
	uint64_t cnt_disp_query_state;
	uint64_t cnt_scdc_writes;
	uint8_t last_scdc_val;
	uint32_t last_session_open_flags;
	uint32_t last_vm_map_flags;
	uint32_t last_barrier_flags;
	uint32_t illegal_session_packet_seen;
	uint32_t framing_fault_seen;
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
	uint32_t alloc_max_pa_violations;
	uint32_t alloc_count;
	uint32_t free_count;
} MockDxgkrnl;

/* Global active mock HW pointer for MMIO hooks. */
void mock_ghci_hw_bind(MockGhciHw *hw);
void mock_ghci_hw_init(MockGhciHw *hw, const MockGhciHwConfig *cfg);
void mock_ghci_hw_inject_session_fault(MockGhciHw *hw, uint16_t session_id, uint32_t fault_kind, uint64_t fault_addr);
void mock_ghci_hw_inject_disp_event(MockGhciHw *hw, uint32_t display_id, uint32_t event_type, uint32_t data0);

int mock_dxgkrnl_init(MockDxgkrnl *m, const MockGhciHwConfig *cfg);
void mock_dxgkrnl_fini(MockDxgkrnl *m);

#ifdef __cplusplus
}
#endif

#endif /* MOCK_DXGKRNL_H */
