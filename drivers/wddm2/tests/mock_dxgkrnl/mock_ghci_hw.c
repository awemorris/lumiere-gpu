/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Software GHCI 1.0 hardware and command-processor simulator for host tests.
 */

#include "mock_dxgkrnl.h"

#include <string.h>

/*
 * Currently bound mock hardware instance for MMIO register hooks.
 *
 * Host tests are single-threaded and bind one active MockGhciHw via
 * mock_ghci_hw_bind() before calling KMD entrypoints.
 */
static MockGhciHw *g_active_hw = NULL;
static void mock_tick_dsq(MockGhciHw *hw);

/*
 * Host-side lock, IRQL, sleep, and lock-order verifier state (W-49).
 * Catches double lock acquire, unlock of unheld lock, mutex/sleep while
 * holding a spinlock, mutex/sleep in IRQ context, and paging_mutex/vm_op_mutex
 * lock-order inversions (m14 / m14b).
 */
static uint32_t g_dbg_spinlock_depth = 0;
static uint32_t g_dbg_irq_depth = 0;
static uint32_t g_dbg_vm_op_mutex_held = 0;
static uint64_t g_fallback_time_us = 0;

void
ghci_mock_dbg_spinlock_acquire(
	volatile uint32_t *locked)
{
	TEST_CHECK(locked != NULL);
	TEST_CHECK(*locked == 0u);
	*locked = 1u;
	g_dbg_spinlock_depth++;
}

void
ghci_mock_dbg_spinlock_release(
	volatile uint32_t *locked)
{
	TEST_CHECK(locked != NULL);
	TEST_CHECK(*locked != 0u);
	TEST_CHECK(g_dbg_spinlock_depth > 0u);
	*locked = 0u;
	g_dbg_spinlock_depth--;
}

void
ghci_mock_dbg_mutex_acquire(
	volatile uint32_t *locked,
	uint32_t rank)
{
	TEST_CHECK(locked != NULL);
	TEST_CHECK(g_dbg_spinlock_depth == 0u);
	TEST_CHECK(g_dbg_irq_depth == 0u);
	TEST_CHECK(*locked == 0u);
	/* Enforce lock order: paging_mutex (rank 1) MUST be acquired before vm_op_mutex (rank 2). */
	if (rank == GHCI_MUTEX_RANK_PAGING)
		TEST_CHECK(g_dbg_vm_op_mutex_held == 0u);
	*locked = 1u;
	if (rank == GHCI_MUTEX_RANK_VM_OP)
		g_dbg_vm_op_mutex_held = 1u;
}

void
ghci_mock_dbg_mutex_release(
	volatile uint32_t *locked,
	uint32_t rank)
{
	TEST_CHECK(locked != NULL);
	TEST_CHECK(*locked != 0u);
	*locked = 0u;
	if (rank == GHCI_MUTEX_RANK_VM_OP)
		g_dbg_vm_op_mutex_held = 0u;
}

void
ghci_mock_dbg_assert_can_sleep(void)
{
	TEST_CHECK(g_dbg_spinlock_depth == 0u);
	TEST_CHECK(g_dbg_irq_depth == 0u);
}

void
ghci_mock_dbg_irq_enter(void)
{
	g_dbg_irq_depth++;
}

void
ghci_mock_dbg_irq_exit(void)
{
	TEST_CHECK(g_dbg_irq_depth > 0u);
	g_dbg_irq_depth--;
}

uint64_t
ghci_mock_monotonic_us(void)
{
	if (g_active_hw != NULL)
		return g_active_hw->sim_time_us;
	return g_fallback_time_us;
}

static void drain_ring(MockGhciHw *hw);

void
ghci_mock_sleep_us(
	uint32_t us)
{
	if (g_active_hw != NULL) {
		uint32_t tick = g_active_hw->cfg.sim_tick_us ? g_active_hw->cfg.sim_tick_us : 1000u;
		g_active_hw->sim_time_us += tick;
		if (g_active_hw->cfg.paced_job_us > 0u &&
		    !g_active_hw->cfg.stall_ring &&
		    (g_active_hw->regs[GHCI_REG_STATUS / 4u] & GHCI_STATUS_RUNNING) != 0 &&
		    g_active_hw->sim_time_us >= g_active_hw->ring_resume_us)
			drain_ring(g_active_hw);
		mock_tick_dsq(g_active_hw);
	} else {
		g_fallback_time_us += (us ? us : 1000u);
	}
}

/*
 * Independent spec constants transcribed from spec/ghci-1.1.md so the mock
 * does not hide driver header bugs (W-23, W-49).
 */
#define MOCK_SPEC_GCAP_MAGIC			0x50414347u /* §3.2.5 l.466 "GCAP" */
#define MOCK_SPEC_BOOT_CAP_CPFW			(1u << 4)   /* §4.3 */
#define MOCK_SPEC_REG_CPFW_CTRL			0x170u      /* §4.3 */
#define MOCK_SPEC_CPFW_CTRL_RUN			(1u << 1)
#define MOCK_SPEC_REG_CPFW_STATUS		0x174u      /* §4.3 */
#define MOCK_SPEC_CPFW_STATUS_READY		(1u << 0)
#define MOCK_SPEC_CPFW_STATUS_FAULT		(1u << 1)
#define MOCK_SPEC_CPFW_STATUS_STOPPED		(1u << 3)
#define MOCK_SPEC_REG_CPFW_VERSION		0x178u      /* §4.3 */
#define MOCK_SPEC_CAP_WORD_MEM_CACHE_CFG	12u         /* §3.2.5 l.478 */
#define MOCK_SPEC_DISP_INFO_TMDS_SCRAMBLE	(1u << 17)  /* §3.2.5 l.489 */
#define MOCK_SPEC_DISP_COMP_STATUS_INV_STATE	(1ULL << 56)
#define MOCK_SPEC_DISP_COMP_CANCEL		(1ULL << 63)
#define MOCK_SPEC_DISP_FLAG_COMP_WRITE		(1u << 8)
#define MOCK_SPEC_DISP_FLAG_COMP_IRQ		(1u << 9)
#define MOCK_SPEC_DISP_SET_MODE_CHECK_ONLY	(1u << 0)
#define MOCK_SPEC_FLIP_CANCEL			(1u << 31)
#define MOCK_SPEC_VM_FLAG_VALID_MASK		0x3Fu       /* bits [5:0], PROTECTED=bit 5 (§7.3) */
#define MOCK_SPEC_CMD_WAIT_FENCE		0x34u

static void *pa_to_ptr(uint64_t pa);
static uint64_t read_u64_pair(uint32_t lo, uint32_t hi);
static int find_open_session(const MockGhciHw *hw, uint16_t sid);
static void latch_fault(MockGhciHw *hw, uint16_t session_id, uint32_t kind, uint64_t addr, uint8_t whole_device);
static uint8_t mock_pt_pa_valid(const MockGhciHw *hw, uint64_t pt_pa, uint32_t pt_bytes);
static uint8_t mock_pt_claim(MockGhciHw *hw, uint16_t sid, uint64_t pa, uint32_t bytes, uint64_t map_va, uint64_t map_size);
static void mock_pt_release_session(MockGhciHw *hw, uint16_t sid);
static uint8_t mock_s0_va_mapped(const MockGhciHw *hw, uint64_t va, uint64_t sz, uint32_t req_flags);
static uint8_t mock_s0_va_overlaps(const MockGhciHw *hw, uint64_t va, uint64_t sz);
static uint8_t mock_op_needs_cpfw(uint32_t op);
static uint8_t mock_validate_primary_framing(const uint32_t *pkt, uint32_t dwords);
static void mock_cancel_dsq_queue(MockGhciHw *hw);
static void mock_exec_dsq_packet(MockGhciHw *hw, const uint32_t *pkt, uint32_t dwords);
static void mock_tick_dsq(MockGhciHw *hw);
static void process_packet(MockGhciHw *hw, const uint32_t *pkt, uint32_t dwords);
static void drain_ring(MockGhciHw *hw);

/*
 * Binds the active MockGhciHw instance used by MMIO read/write hooks.
 */
void
mock_ghci_hw_bind(
	MockGhciHw *hw)
{
	g_active_hw = hw;
	g_dbg_spinlock_depth = 0;
	g_dbg_irq_depth = 0;
	g_dbg_vm_op_mutex_held = 0;
}

/*
 * Initializes simulated GHCI 1.0 registers, EDID, and fixed display modes.
 */
void
mock_ghci_hw_init(
	MockGhciHw *hw,
	const MockGhciHwConfig *cfg)
{
	uint32_t bc;
	uint32_t va_enc;
	uint32_t pa_enc;
	uint32_t i;
	uint8_t sum;

	sum = 0;

	/* Clears all simulator state and builds the BOOT_CAPS register word. */
	memset(hw, 0, sizeof(*hw));
	hw->cfg = *cfg;

	if (cfg->has_custom_widths) {
		va_enc = cfg->va_bits_enc;
		pa_enc = cfg->pa_bits_enc;
	} else {
		/* Flat + local VRAM defaults to VA_BITS=40 (enc=10) so default VRAM
		 * at 0x10_0000_0000 fits 2^max(VA_BITS, 32) per §3.2.0. */
		va_enc = (cfg->cap_mem && !cfg->cap_mmu) ? 10u : 2u;
		pa_enc = 0u;
	}

	bc = GHCI_BOOT_CAP_CP |
	     ((va_enc & 0xFu) << GHCI_BOOT_CAP_VA_BITS_SHIFT) |
	     ((pa_enc & 0xFu) << GHCI_BOOT_CAP_PA_BITS_SHIFT);

	if (cfg->cap_mmu)
		bc |= GHCI_BOOT_CAP_MMU;
	if (cfg->cap_prot)
		bc |= GHCI_BOOT_CAP_PROT;
	if (cfg->cap_mem)
		bc |= GHCI_BOOT_CAP_MEM;
	if (cfg->cap_boot_disp)
		bc |= GHCI_BOOT_CAP_BOOT_DISP;
	if (cfg->cap_boot_cpfw)
		bc |= MOCK_SPEC_BOOT_CAP_CPFW;

	/* Populates core GHCI identification and status registers. */
	hw->regs[GHCI_REG_MAGIC / 4u] = GHCI_MAGIC_VALUE;
	hw->regs[GHCI_REG_VERSION / 4u] = ((uint32_t)GHCI_VERSION_MAJOR << 16) |
					  (uint32_t)cfg->ghci_minor;
	hw->regs[GHCI_REG_BOOT_CAPS / 4u] = bc;
	hw->regs[GHCI_REG_STATUS / 4u] = GHCI_STATUS_MEM_READY | GHCI_STATUS_MC_IDLE;
	hw->regs[GHCI_REG_PROT_TABLE_BYTES / 4u] = 4096u;
	hw->regs[GHCI_REG_MEM_WINDOW_CTRL / 4u] = GHCI_MEM_WINDOW_ENABLE;

	/* CPFW window initial reset state: core stopped until driver writes RUN (§4.3). */
	if (cfg->cap_boot_cpfw) {
		hw->cpfw_running = 0u;
		hw->regs[MOCK_SPEC_REG_CPFW_CTRL / 4u] = 0u;
		hw->regs[MOCK_SPEC_REG_CPFW_VERSION / 4u] = 0u;
		hw->regs[MOCK_SPEC_REG_CPFW_STATUS / 4u] =
			MOCK_SPEC_CPFW_STATUS_STOPPED |
			(cfg->cpfw_no_image ? 0u : MOCK_SPEC_CPFW_STATUS_READY);
	}

	/* Populates discrete VRAM geometry when CAP_MEM is enabled. */
	if (cfg->cap_mem) {
		uint64_t vb = cfg->has_custom_mem ? cfg->vram_base : 0x1000000000ULL;
		uint64_t vs = cfg->has_custom_mem ? cfg->vram_size : 0x10000000ULL;
		uint64_t fb = cfg->has_custom_mem ? cfg->fw_vram_base : 0x100F000000ULL;
		uint64_t fs = cfg->has_custom_mem ? cfg->fw_vram_size : 0x01000000ULL;
		uint64_t hl = cfg->has_custom_mem ? cfg->host_limit : 0x1000000000ULL;

		hw->regs[GHCI_REG_MEM_VRAM_BASE_LO / 4u] = (uint32_t)(vb & 0xFFFFFFFFu);
		hw->regs[GHCI_REG_MEM_VRAM_BASE_HI / 4u] = (uint32_t)(vb >> 32);
		hw->regs[GHCI_REG_MEM_VRAM_SIZE_LO / 4u] = (uint32_t)(vs & 0xFFFFFFFFu);
		hw->regs[GHCI_REG_MEM_VRAM_SIZE_HI / 4u] = (uint32_t)(vs >> 32);
		hw->regs[GHCI_REG_MEM_FW_VRAM_BASE_LO / 4u] = (uint32_t)(fb & 0xFFFFFFFFu);
		hw->regs[GHCI_REG_MEM_FW_VRAM_BASE_HI / 4u] = (uint32_t)(fb >> 32);
		hw->regs[GHCI_REG_MEM_FW_VRAM_SIZE_LO / 4u] = (uint32_t)(fs & 0xFFFFFFFFu);
		hw->regs[GHCI_REG_MEM_FW_VRAM_SIZE_HI / 4u] = (uint32_t)(fs >> 32);
		hw->regs[GHCI_REG_MEM_HOST_LIMIT_LO / 4u] = (uint32_t)(hl & 0xFFFFFFFFu);
		hw->regs[GHCI_REG_MEM_HOST_LIMIT_HI / 4u] = (uint32_t)(hl >> 32);
		hw->regs[GHCI_REG_MEM_WINDOW_SIZE_LO / 4u] = 0x01000000u;
	}

	/* Populates pre-OS boot framebuffer registers when BOOT_DISP is active. */
	if (cfg->cap_boot_disp && cfg->boot_fb_active) {
		hw->regs[GHCI_REG_BOOT_DISP_STATUS / 4u] =
			GHCI_BOOT_DISP_STATUS_ACTIVE | GHCI_BOOT_DISP_STATUS_DONE;
		hw->regs[GHCI_REG_BOOT_DISP_FORMAT / 4u] = GHCI_FMT_B8G8R8A8_UNORM;
		hw->regs[GHCI_REG_BOOT_DISP_WIDTH / 4u] = 1920u;
		hw->regs[GHCI_REG_BOOT_DISP_HEIGHT / 4u] = 1080u;
		hw->regs[GHCI_REG_BOOT_DISP_STRIDE / 4u] = 1920u * 4u;
	}

	/* Synthesizes a valid 128-byte EDID 1.3 block with modulo-256 checksum. */
	hw->edid[0] = 0x00u;
	for (i = 1; i < 7u; i++)
		hw->edid[i] = 0xFFu;

	hw->edid[7] = 0x00u;
	hw->edid[18] = 1u;
	hw->edid[19] = 3u;

	for (i = 0; i < 127u; i++)
		sum = (uint8_t)(sum + hw->edid[i]);

	hw->edid[127] = (uint8_t)(0u - sum);

	/* Populates a default 1920x1080@60 fixed display mode. */
	hw->fixed_mode_count = 1;
	hw->fixed_modes[0].struct_bytes = sizeof(GhciDisplayModeDesc);
	hw->fixed_modes[0].pixel_clock_khz = 148500u;
	hw->fixed_modes[0].hactive = 1920u;
	hw->fixed_modes[0].hsync_start = 2008u;
	hw->fixed_modes[0].hsync_end = 2052u;
	hw->fixed_modes[0].htotal = 2200u;
	hw->fixed_modes[0].vactive = 1080u;
	hw->fixed_modes[0].vsync_start = 1084u;
	hw->fixed_modes[0].vsync_end = 1089u;
	hw->fixed_modes[0].vtotal = 1125u;
}

/*
 * Injects a per-session GPU fault without latching whole-device FAULTED.
 * Per spec §10.2 / §11.6: a faulted session stays OPEN (occupying its slot
 * and retaining its PT pages) until the driver emits CMD_SESSION_CLOSE.
 * When the fault log ring is enabled, the record is written to the fault log
 * ring without latching MMIO FAULT_INFO.
 */
void
mock_ghci_hw_inject_session_fault(
	MockGhciHw *hw,
	uint16_t session_id,
	uint32_t fault_kind,
	uint64_t fault_addr)
{
	int idx;

	idx = find_open_session(hw, session_id);
	if (idx >= 0)
		hw->session_faulted[idx] = 1u;

	if (hw->fault_log_enabled &&
	    hw->fault_log_ring_pa != 0 &&
	    hw->fault_log_cap != 0) {
		GhciFaultRecord *recs = (GhciFaultRecord *)pa_to_ptr(hw->fault_log_ring_pa);
		uint64_t seq = ++hw->fault_log_seq;
		uint32_t slot = (uint32_t)((seq - hw->fault_log_setup_next_seq) % hw->fault_log_cap);

		memset(&recs[slot], 0, sizeof(recs[slot]));
		recs[slot].fault_addr = fault_addr;
		recs[slot].timestamp = seq * 1000u;
		recs[slot].session_id = session_id;
		recs[slot].fault_info_word = (fault_kind & 0xFu);
		recs[slot].seq = seq;
		hw->regs[GHCI_REG_IRQ_STATUS / 4u] |= GHCI_IRQ_FAULT;
		return;
	}

	/* Fallback when fault log ring is not enabled: latch MMIO registers. */
	latch_fault(hw, session_id, fault_kind, fault_addr, 0);
}

/*
 * Injects a display event record into the specified DC's event ring.
 */
void
mock_ghci_hw_inject_disp_event(
	MockGhciHw *hw,
	uint32_t display_id,
	uint32_t event_type,
	uint32_t data0)
{
	GhciDisplayEventRecord *recs;
	uint32_t cap;
	uint32_t slot;

	if (hw == NULL || display_id >= GHCI_DISP_MAX_DISPLAYS)
		return;
	if (hw->disp_dc_event_ring_pa[display_id] == 0 ||
	    hw->disp_dc_event_cap[display_id] == 0)
		return;

	cap = hw->disp_dc_event_cap[display_id];
	recs = (GhciDisplayEventRecord *)pa_to_ptr(hw->disp_dc_event_ring_pa[display_id]);
	hw->disp_dc_event_seq[display_id]++;
	slot = (hw->disp_dc_event_seq[display_id] - 1u) % cap;
	memset(&recs[slot], 0, sizeof(recs[slot]));
	recs[slot].seq = hw->disp_dc_event_seq[display_id];
	recs[slot].display_id = display_id;
	recs[slot].event_type = event_type;
	recs[slot].payload = data0;
	hw->regs[GHCI_REG_IRQ_STATUS / 4u] |= GHCI_IRQ_DISPLAY;
}

/*
 * Reads a 32-bit register from the active simulated GHCI MMIO window.
 */
uint32_t
ghci_mock_mmio_read32(
	volatile void *base,
	uint32_t offset)
{
	(void)base;

	/* Returns zero when no mock device is bound or offset is out of range. */
	if (g_active_hw == NULL || offset >= sizeof(g_active_hw->regs))
		return 0;

	/* Succeeded: returns the simulated register value. */
	return g_active_hw->regs[offset / 4u];
}

/*
 * Writes a 32-bit register in the active simulated GHCI MMIO window.
 */
void
ghci_mock_mmio_write32(
	volatile void *base,
	uint32_t offset,
	uint32_t val)
{
	MockGhciHw *hw;

	hw = g_active_hw;
	(void)base;

	/* Ignores writes when no mock device is bound or offset is out of range. */
	if (hw == NULL || offset >= sizeof(hw->regs))
		return;

	/* Applies write-1-to-clear semantics on IRQ_STATUS. */
	if (offset == GHCI_REG_IRQ_STATUS) {
		hw->regs[offset / 4u] &= ~val;
		return;
	}

	/* Handles CPFW_CTRL writes (§4.3). */
	if (offset == MOCK_SPEC_REG_CPFW_CTRL && hw->cfg.cap_boot_cpfw) {
		hw->regs[offset / 4u] = val;
		if ((val & MOCK_SPEC_CPFW_CTRL_RUN) != 0 &&
		    !hw->cfg.cpfw_no_image && !hw->cfg.cpfw_hang &&
		    (hw->regs[MOCK_SPEC_REG_CPFW_STATUS / 4u] & MOCK_SPEC_CPFW_STATUS_FAULT) == 0) {
			hw->cpfw_running = 1u;
			hw->cpfw_start_count++;
			hw->regs[MOCK_SPEC_REG_CPFW_STATUS / 4u] =
				MOCK_SPEC_CPFW_STATUS_READY | 0x0100u;
			hw->regs[MOCK_SPEC_REG_CPFW_VERSION / 4u] = 0x00010001u;
		}
		return;
	}

	/* Handles CTRL reset, run, and halt transitions. */
	if (offset == GHCI_REG_CTRL) {
		if ((val & GHCI_CTRL_RESET) != 0) {
			if (hw->cfg.stall_reset) {
				hw->regs[GHCI_REG_CTRL / 4u] = GHCI_CTRL_RESET;
				hw->regs[GHCI_REG_STATUS / 4u] &= ~GHCI_STATUS_MEM_READY;
				return;
			}
			/* Spec §13.2 l.3519: CTRL.RESET cancels queued DSQ commands with cancel tokens. */
			mock_cancel_dsq_queue(hw);

			hw->regs[GHCI_REG_CTRL / 4u] = 0;
			hw->regs[GHCI_REG_STATUS / 4u] =
				GHCI_STATUS_MEM_READY | GHCI_STATUS_MC_IDLE;
			hw->regs[GHCI_REG_RING_RPTR / 4u] = 0;
			hw->regs[GHCI_REG_RING_WPTR / 4u] = 0;
			hw->regs[GHCI_REG_IRQ_STATUS / 4u] = 0;
			hw->regs[GHCI_REG_FAULT_INFO / 4u] = 0;
			hw->regs[GHCI_REG_FAULT_SESSION / 4u] = 0;
			hw->regs[GHCI_REG_FAULT_ADDR_LO / 4u] = 0;
			hw->regs[GHCI_REG_FAULT_ADDR_HI / 4u] = 0;
			hw->open_count = 0;
			memset(hw->session_faulted, 0, sizeof(hw->session_faulted));
			hw->regs[GHCI_REG_SESSION_ACTIVE / 4u] = 0;
			hw->mmu_enabled = 0;
			hw->prot_enabled = 0;
			hw->fault_log_enabled = 0;
			hw->fault_log_seq = 0;
			hw->bound_session = 0;
			memset(hw->s0_maps, 0, sizeof(hw->s0_maps));
			memset(hw->client_maps, 0, sizeof(hw->client_maps));
			/* Spec §5 l.746: CTRL.RESET returns all page-table memory to the driver. */
			memset(hw->owned_pt, 0, sizeof(hw->owned_pt));
			hw->owned_pt_count = 0;
			/*
			 * Spec §13.2 l.3527 (W-49, W-59): Active display scanout
			 * (ENABLE, timing, active_fb) SURVIVES CTRL.RESET; display
			 * event ring sequence counters reset to start at 1.
			 */
			memset(hw->disp_dc_event_seq, 0, sizeof(hw->disp_dc_event_seq));
			hw->disp_event_seq = 0;
			/* Reset stops CPFW core and clears CPFW_CTRL.RUN (§4.3, §5). */
			if (hw->cfg.cap_boot_cpfw) {
				hw->cpfw_running = 0u;
				hw->regs[MOCK_SPEC_REG_CPFW_CTRL / 4u] = 0u;
				hw->regs[MOCK_SPEC_REG_CPFW_VERSION / 4u] = 0u;
				hw->regs[MOCK_SPEC_REG_CPFW_STATUS / 4u] =
					MOCK_SPEC_CPFW_STATUS_STOPPED |
					(hw->cfg.cpfw_no_image ? 0u : MOCK_SPEC_CPFW_STATUS_READY);
			}
			return;
		}

		if ((val & GHCI_CTRL_RUN) != 0)
			hw->regs[GHCI_REG_STATUS / 4u] |= GHCI_STATUS_RUNNING;

		if ((val & GHCI_CTRL_HALT) != 0) {
			hw->regs[GHCI_REG_STATUS / 4u] &= ~GHCI_STATUS_RUNNING;
			hw->regs[GHCI_REG_STATUS / 4u] |= GHCI_STATUS_HALTED;
		}

		hw->regs[offset / 4u] = val;
		return;
	}

	hw->regs[offset / 4u] = val;

	/* Drains the primary ring synchronously when WPTR advances while running. */
	if (offset == GHCI_REG_RING_WPTR &&
	    !hw->cfg.stall_ring &&
	    (hw->regs[GHCI_REG_STATUS / 4u] & GHCI_STATUS_RUNNING) != 0)
		drain_ring(hw);
}

/*
 * Advances simulated time by 1 tick for deferred asynchronous DSQ completion.
 */
void
ghci_mock_udelay(
	uint32_t us)
{
	if (g_active_hw != NULL) {
		g_active_hw->sim_time_us += (us ? us : 1u);
		if (g_active_hw->cfg.paced_job_us > 0u &&
		    !g_active_hw->cfg.stall_ring &&
		    (g_active_hw->regs[GHCI_REG_STATUS / 4u] & GHCI_STATUS_RUNNING) != 0 &&
		    g_active_hw->sim_time_us >= g_active_hw->ring_resume_us)
			drain_ring(g_active_hw);
		mock_tick_dsq(g_active_hw);
	} else {
		g_fallback_time_us += (us ? us : 1u);
	}
}

/* Converts a 64-bit simulated physical address back to a host pointer. */
static void *
pa_to_ptr(
	uint64_t pa)
{
	/* Succeeded: returns the host pointer encoded in pa. */
	return (void *)(uintptr_t)pa;
}

/* Combines low and high 32-bit register words into a 64-bit value. */
static uint64_t
read_u64_pair(
	uint32_t lo,
	uint32_t hi)
{
	/* Succeeded: returns the combined 64-bit integer. */
	return (uint64_t)lo | ((uint64_t)hi << 32);
}

/* Returns the slot index of sid in hw->open_sessions, or -1 if absent. */
static int
find_open_session(
	const MockGhciHw *hw,
	uint16_t sid)
{
	uint32_t i;

	/* Scans the active hardware session table. */
	for (i = 0; i < hw->open_count; i++) {
		if (hw->open_sessions[i] == sid)
			return (int)i;
	}

	/* Session is not currently open on the simulated hardware. */
	return -1;
}

/* Latches fault telemetry registers and optionally marks the device FAULTED. */
static void
latch_fault(
	MockGhciHw *hw,
	uint16_t session_id,
	uint32_t kind,
	uint64_t addr,
	uint8_t whole_device)
{
	/* Records fault kind, offending session, address, and IRQ bit. */
	hw->regs[GHCI_REG_FAULT_INFO / 4u] = (kind & 0xFu);
	hw->regs[GHCI_REG_FAULT_SESSION / 4u] = (uint32_t)session_id;
	hw->regs[GHCI_REG_FAULT_ADDR_LO / 4u] = (uint32_t)(addr & 0xFFFFFFFFu);
	hw->regs[GHCI_REG_FAULT_ADDR_HI / 4u] = (uint32_t)(addr >> 32);
	hw->regs[GHCI_REG_IRQ_STATUS / 4u] |= GHCI_IRQ_FAULT;
	if (whole_device != 0)
		hw->regs[GHCI_REG_STATUS / 4u] |= GHCI_STATUS_FAULTED;
}

/* Validates page-table placement per spec §11.2 l.2455-2458 (W-04). */
static uint8_t
mock_pt_pa_valid(
	const MockGhciHw *hw,
	uint64_t pt_pa,
	uint32_t pt_bytes)
{
	uint64_t vram_base, vram_size, fw_base, fw_size;

	if (pt_bytes == 0 || (pt_pa & 4095ULL) != 0 || pt_pa > UINT64_MAX - pt_bytes)
		return 0u;

	vram_base = read_u64_pair(hw->regs[GHCI_REG_MEM_VRAM_BASE_LO / 4u],
				  hw->regs[GHCI_REG_MEM_VRAM_BASE_HI / 4u]);
	vram_size = read_u64_pair(hw->regs[GHCI_REG_MEM_VRAM_SIZE_LO / 4u],
				  hw->regs[GHCI_REG_MEM_VRAM_SIZE_HI / 4u]);
	if (vram_size != 0) {
		uint64_t pt_end = pt_pa + pt_bytes;
		uint64_t vram_end = vram_base + vram_size;

		if (pt_pa < vram_base || pt_end > vram_end)
			return 0u;
		fw_base = read_u64_pair(hw->regs[GHCI_REG_MEM_FW_VRAM_BASE_LO / 4u],
					hw->regs[GHCI_REG_MEM_FW_VRAM_BASE_HI / 4u]);
		fw_size = read_u64_pair(hw->regs[GHCI_REG_MEM_FW_VRAM_SIZE_LO / 4u],
					hw->regs[GHCI_REG_MEM_FW_VRAM_SIZE_HI / 4u]);
		if (fw_size != 0 && pt_pa < fw_base + fw_size && pt_end > fw_base)
			return 0u;
		return 1u;
	}

	/* UMA: host address non-zero and aligned. */
	return (pt_pa != 0) ? 1u : 0u;
}

/* Records a PT memory range owned by the hardware; faults on overlap (W-39/W-40/W-49). */
static uint8_t
mock_pt_claim(
	MockGhciHw *hw,
	uint16_t sid,
	uint64_t pa,
	uint32_t bytes,
	uint64_t map_va,
	uint64_t map_size)
{
	uint32_t i;
	uint64_t end = pa + bytes;
	int free_slot = -1;

	for (i = 0; i < MOCK_HW_MAX_OWNED_PT; i++) {
		if (hw->owned_pt[i].valid) {
			uint64_t opa = hw->owned_pt[i].pa;
			uint64_t oend = opa + hw->owned_pt[i].bytes;
			if (pa < oend && end > opa) {
				hw->pt_double_alloc_seen++;
				hw->illegal_session_packet_seen++;
				latch_fault(hw, GHCI_SESSION_KERNEL, GHCI_FAULT_KIND_INVALID_OP, pa, 1);
				return 0u;
			}
		} else if (free_slot < 0) {
			free_slot = (int)i;
		}
	}

	if (free_slot >= 0) {
		hw->owned_pt[free_slot].valid = 1u;
		hw->owned_pt[free_slot].owner_sid = sid;
		hw->owned_pt[free_slot].pa = pa;
		hw->owned_pt[free_slot].bytes = bytes;
		hw->owned_pt[free_slot].map_va = map_va;
		hw->owned_pt[free_slot].map_size = map_size;
		hw->owned_pt_count++;
	}
	return 1u;
}

/* Releases all hardware-owned PT memory belonging to a closed session. */
static void
mock_pt_release_session(
	MockGhciHw *hw,
	uint16_t sid)
{
	uint32_t i;

	for (i = 0; i < MOCK_HW_MAX_OWNED_PT; i++) {
		if (hw->owned_pt[i].valid && hw->owned_pt[i].owner_sid == sid) {
			hw->owned_pt[i].valid = 0u;
			if (hw->owned_pt_count > 0)
				hw->owned_pt_count--;
		}
	}
}

/* Checks whether [va, va + sz) is covered by a Session 0 VA mapping (W-07). */
static uint8_t
mock_s0_va_mapped(
	const MockGhciHw *hw,
	uint64_t va,
	uint64_t sz,
	uint32_t req_flags)
{
	uint32_t i;

	if (sz == 0 || va > UINT64_MAX - sz)
		return 0u;
	for (i = 0; i < MOCK_HW_MAX_S0_MAPS; i++) {
		const MockS0Mapping *m = &hw->s0_maps[i];
		if (!m->valid)
			continue;
		if (va >= m->gpu_va && (va + sz) <= (m->gpu_va + m->size) &&
		    (m->flags & req_flags) == req_flags)
			return 1u;
	}
	return 0u;
}

/* Checks whether [va, va + sz) overlaps an existing Session 0 mapping (W-43). */
static uint8_t
mock_s0_va_overlaps(
	const MockGhciHw *hw,
	uint64_t va,
	uint64_t sz)
{
	uint32_t i;

	if (sz == 0 || va > UINT64_MAX - sz)
		return 0u;
	for (i = 0; i < MOCK_HW_MAX_S0_MAPS; i++) {
		const MockS0Mapping *m = &hw->s0_maps[i];
		if (!m->valid)
			continue;
		if (va < m->gpu_va + m->size && va + sz > m->gpu_va)
			return 1u;
	}
	return 0u;
}

/*
 * Independent primary-ring packet framing validator (spec §3.3 l.599, §7.1 l.900).
 * Catches W-11 (NOP > 255), W-36 (malformed client packet length), and W-09.
 */
static uint8_t
mock_validate_primary_framing(
	const uint32_t *pkt,
	uint32_t dwords)
{
	uint32_t hdr = pkt[0];
	uint32_t op = GHCI_HEADER_OPCODE(hdr);
	uint32_t flags = GHCI_HEADER_FLAGS(hdr);

	if (dwords == 0 || dwords > 255u)
		return 0u;

	switch (op) {
	case GHCI_CMD_NOP:
		return (flags == 0) ? 1u : 0u;
	case GHCI_CMD_BIND_PIPELINE:
		return (dwords == 3u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_BIND_VERTEX_BUFFERS: {
		uint32_t count;
		if (flags != 0 || dwords < 2u)
			return 0u;
		count = pkt[1] >> 16;
		return (dwords == 2u + 4u * count) ? 1u : 0u;
	}
	case GHCI_CMD_BIND_INDEX_BUFFER:
		return (dwords == 4u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_BIND_DESCRIPTOR_TABLE:
		return (dwords == 4u && (flags & ~7u) == 0) ? 1u : 0u;
	case GHCI_CMD_SET_VIEWPORT: {
		uint32_t count = ((flags >> 4) & 0xFu) + 1u;
		return (dwords == 1u + 6u * count) ? 1u : 0u;
	}
	case GHCI_CMD_SET_SCISSOR: {
		uint32_t count = ((flags >> 4) & 0xFu) + 1u;
		return (dwords == 1u + 4u * count) ? 1u : 0u;
	}
	case GHCI_CMD_SET_DYNAMIC_STATE:
		return (dwords == 6u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_DRAW:
		return (dwords == 5u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_DRAW_INDEXED:
		return (dwords == 6u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_DRAW_INDIRECT:
		return (dwords == ((flags & 2u) ? 8u : 7u)) ? 1u : 0u;
	case GHCI_CMD_DRAW_MESH_TASKS:
		return (dwords == 4u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_BEGIN_RENDER_PASS:
		return (dwords == 10u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_END_RENDER_PASS:
		return (dwords == 1u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_LOAD_CONST:
		return (dwords >= 3u && dwords == 3u + pkt[2]) ? 1u : 0u;
	case GHCI_CMD_DISPATCH:
		return (dwords == 4u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_DISPATCH_INDIRECT:
		return (dwords == 6u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_DISPATCH_BASE:
		return (dwords == 7u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_BARRIER:
		return (dwords == 4u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_BARRIER2:
		return (dwords == 10u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_WRITE_TIMESTAMP:
	case GHCI_CMD_BEGIN_QUERY:
	case GHCI_CMD_END_QUERY:
		return (dwords == 4u) ? 1u : 0u;
	case GHCI_CMD_WRITE_MEM:
		return (dwords == 5u) ? 1u : 0u;
	case GHCI_CMD_COPY_BUFFER:
		return (dwords == 8u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_COPY_IMAGE:
	case GHCI_CMD_RESOLVE_IMAGE:
		return (dwords == 11u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_BLIT:
		return (dwords == 12u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_FILL_BUFFER:
		return (dwords == 5u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_COPY_BUFFER_TO_IMAGE:
	case GHCI_CMD_COPY_IMAGE_TO_BUFFER:
		return (dwords == 10u) ? 1u : 0u;
	case GHCI_CMD_VM_MAP:
		return (dwords == 16u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_VM_UNMAP:
		return (dwords == 12u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_SESSION_OPEN:
		return (dwords == 6u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_SESSION_CLOSE:
	case GHCI_CMD_BIND_SESSION:
		return (dwords == 2u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_QUERY_CAPS:
	case GHCI_CMD_VM_QUERY_PT_MEM:
		return (dwords == 5u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_MMU_ENABLE:
		return (dwords == 6u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_FAULT_LOG_SETUP:
		return (dwords == 7u) ? 1u : 0u;
	case GHCI_CMD_EXECUTE_COMMANDS:
		return (dwords == 4u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_FENCE:
		return (dwords == 6u && flags == 0) ? 1u : 0u;
	case MOCK_SPEC_CMD_WAIT_FENCE:
		return (dwords == 5u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_DISP_SET:
		return (dwords == 6u) ? 1u : 0u;
	case GHCI_CMD_FLIP:
		return (dwords == 10u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_DISP_SET_MODE:
		return (dwords == 8u) ? 1u : 0u;
	case GHCI_CMD_DISP_QUERY_STATE:
		return (dwords == 9u) ? 1u : 0u;
	case GHCI_CMD_DISP_SET_CURSOR:
		return (dwords == 4u && flags == 0) ? 1u : 0u;
	case GHCI_CMD_DISP_QUERY_MODES:
		return (dwords == 9u) ? 1u : 0u;
	case GHCI_CMD_DISP_EVENT_SETUP:
		return (dwords == 7u) ? 1u : 0u;
	case GHCI_CMD_DISP_I2C_XFER:
		return (dwords == 10u) ? 1u : 0u;
	default:
		/* W-49 (spec §3.3 l.599): Unknown / reserved opcodes MUST fault. */
		return 0u;
	}
}

/* Cancels all queued DSQ entries on CTRL.RESET, writing cancel tokens (§13.2 l.3519). */
static void
mock_cancel_dsq_queue(
	MockGhciHw *hw)
{
	while (hw->dsq_count > 0) {
		MockDsqEntry *e = &hw->dsq_queue[hw->dsq_head];
		uint32_t hdr = e->pkt[0];
		uint32_t op = GHCI_HEADER_OPCODE(hdr);
		uint32_t flags = GHCI_HEADER_FLAGS(hdr);

		if (e->valid) {
			uint64_t comp_pa = 0;
			uint64_t comp_val = 0;

			if (op == GHCI_CMD_DISP_SET) {
				const GhciCmdDispSet *p = (const GhciCmdDispSet *)e->pkt;
				comp_pa = read_u64_pair(p->comp_pa_lo, p->comp_pa_hi);
				comp_val = read_u64_pair(p->comp_val_lo, p->comp_val_hi);
			} else if (op == GHCI_CMD_DISP_SET_MODE) {
				const GhciCmdDispSetMode *p = (const GhciCmdDispSetMode *)e->pkt;
				comp_pa = read_u64_pair(p->comp_pa_lo, p->comp_pa_hi);
				comp_val = read_u64_pair(p->comp_val_lo, p->comp_val_hi);
			} else if (op == GHCI_CMD_DISP_QUERY_MODES) {
				const GhciCmdDispQueryModes *p = (const GhciCmdDispQueryModes *)e->pkt;
				comp_pa = read_u64_pair(p->comp_pa_lo, p->comp_pa_hi);
				comp_val = read_u64_pair(p->comp_val_lo, p->comp_val_hi);
			} else if (op == GHCI_CMD_DISP_QUERY_STATE) {
				const GhciCmdDispQueryState *p = (const GhciCmdDispQueryState *)e->pkt;
				comp_pa = read_u64_pair(p->comp_pa_lo, p->comp_pa_hi);
				comp_val = read_u64_pair(p->comp_val_lo, p->comp_val_hi);
			} else if (op == GHCI_CMD_DISP_I2C_XFER) {
				const GhciCmdDispI2cXfer *p = (const GhciCmdDispI2cXfer *)e->pkt;
				comp_pa = read_u64_pair(p->comp_pa_lo, p->comp_pa_hi);
				comp_val = read_u64_pair(p->comp_val_lo, p->comp_val_hi);
			} else if (op == GHCI_CMD_DISP_EVENT_SETUP) {
				const GhciCmdDispEventSetup *p = (const GhciCmdDispEventSetup *)e->pkt;
				comp_pa = read_u64_pair(p->comp_pa_lo, p->comp_pa_hi);
				comp_val = 0;
			} else if (op == GHCI_CMD_FLIP) {
				const GhciCmdFlip *p = (const GhciCmdFlip *)e->pkt;
				uint64_t rec_pa = read_u64_pair(p->record_pa_lo, p->record_pa_hi);
				if ((p->flags & GHCI_FLIP_FLAG_RECORD_ENABLE) != 0 && rec_pa != 0) {
					GhciFlipRecord *rec = (GhciFlipRecord *)pa_to_ptr(rec_pa);
					rec->value = (p->value & 0x7FFFFFFFu) | MOCK_SPEC_FLIP_CANCEL;
				}
			}

			if ((flags & MOCK_SPEC_DISP_FLAG_COMP_WRITE) != 0 && comp_pa != 0) {
				*(uint64_t *)pa_to_ptr(comp_pa) =
					(comp_val & 0x00FFFFFFFFFFFFFFULL) | MOCK_SPEC_DISP_COMP_CANCEL;
			}
			hw->dsq_cancelled_on_reset++;
			e->valid = 0u;
		}
		hw->dsq_head = (hw->dsq_head + 1u) % MOCK_HW_MAX_DSQ_QUEUE;
		hw->dsq_count--;
	}
	hw->dsq_head = 0;
	hw->dsq_tail = 0;
}

/* Returns 1 if opcode is executed by the CP firmware core (Class V, §4.3). */
static uint8_t
mock_op_needs_cpfw(
	uint32_t op)
{
	if (op == 0x00u || op == 0x15u || op == 0x23u || op == 0x2Du ||
	    op == 0x31u || op == 0x33u || op == 0x34u ||
	    (op >= 0x50u && op <= 0x59u))
		return 0u;
	return 1u;
}

/* Executes a single DSQ command (called immediately or after async delay). */
static void
mock_exec_dsq_packet(
	MockGhciHw *hw,
	const uint32_t *pkt,
	uint32_t dwords)
{
	uint32_t hdr = pkt[0];
	uint32_t op = GHCI_HEADER_OPCODE(hdr);
	uint32_t flags = GHCI_HEADER_FLAGS(hdr);
	uint64_t comp_pa;
	uint64_t comp_val;
	uint8_t *dst_bytes;
	(void)dwords;

	switch (op) {
	case GHCI_CMD_DISP_SET: {
		const GhciCmdDispSet *dset = (const GhciCmdDispSet *)pkt;
		uint64_t status_bits = 0;
		uint8_t en = ((flags & GHCI_DISP_SET_FLAG_ENABLE) != 0) ? 1u : 0u;

		comp_pa = read_u64_pair(dset->comp_pa_lo, dset->comp_pa_hi);
		comp_val = read_u64_pair(dset->comp_val_lo, dset->comp_val_hi);
		hw->cnt_disp_set++;

		/* Spec §13.2 l.3492: ENABLE==1 without a programmed mode -> INVALID_STATE. */
		if (en != 0 &&
		    dset->display_id < GHCI_DISP_MAX_DISPLAYS &&
		    hw->disp_dc_mode_set[dset->display_id] == 0) {
			status_bits = MOCK_SPEC_DISP_COMP_STATUS_INV_STATE;
		} else {
			hw->disp_enabled = en;
			if (dset->display_id < GHCI_DISP_MAX_DISPLAYS)
				hw->disp_dc_enabled[dset->display_id] = en;
		}

		if ((flags & MOCK_SPEC_DISP_FLAG_COMP_WRITE) != 0 && comp_pa != 0)
			*(uint64_t *)pa_to_ptr(comp_pa) = comp_val | status_bits;
		if ((flags & MOCK_SPEC_DISP_FLAG_COMP_IRQ) != 0)
			hw->regs[GHCI_REG_IRQ_STATUS / 4u] |= GHCI_IRQ_DISPLAY;
		break;
	}
	case GHCI_CMD_DISP_SET_MODE: {
		const GhciCmdDispSetMode *dmode = (const GhciCmdDispSetMode *)pkt;
		GhciDisplayModeDesc *md =
			(GhciDisplayModeDesc *)pa_to_ptr(read_u64_pair(dmode->mode_pa_lo, dmode->mode_pa_hi));
		uint64_t status_bits = 0;
		uint8_t check_only = ((flags & MOCK_SPEC_DISP_SET_MODE_CHECK_ONLY) != 0) ? 1u : 0u;

		comp_pa = read_u64_pair(dmode->comp_pa_lo, dmode->comp_pa_hi);
		comp_val = read_u64_pair(dmode->comp_val_lo, dmode->comp_val_hi);
		hw->cnt_disp_set_mode++;

		/* Spec §13.2 l.3493: SET_MODE (CHECK_ONLY==0) while ENABLE==1 fails. */
		if (!check_only &&
		    dmode->display_id < GHCI_DISP_MAX_DISPLAYS &&
		    hw->disp_dc_enabled[dmode->display_id] != 0) {
			md->status = 2u; /* ENABLED */
			status_bits = MOCK_SPEC_DISP_COMP_STATUS_INV_STATE;
		} else if (hw->cfg.reject_mode_pclk_khz != 0 &&
			   md->pixel_clock_khz == hw->cfg.reject_mode_pclk_khz) {
			md->status = 1u; /* UNSUPPORTED */
		} else {
			md->status = GHCI_DISP_MODE_STATUS_OK;
			md->actual_pclk_khz = md->pixel_clock_khz;
			if (!check_only && dmode->display_id < GHCI_DISP_MAX_DISPLAYS) {
				hw->disp_dc_mode_set[dmode->display_id] = 1u;
				hw->disp_dc_active_mode[dmode->display_id] = *md;
			}
		}

		if ((flags & MOCK_SPEC_DISP_FLAG_COMP_WRITE) != 0 && comp_pa != 0)
			*(uint64_t *)pa_to_ptr(comp_pa) = comp_val | status_bits;
		if ((flags & MOCK_SPEC_DISP_FLAG_COMP_IRQ) != 0)
			hw->regs[GHCI_REG_IRQ_STATUS / 4u] |= GHCI_IRQ_DISPLAY;
		break;
	}
	case GHCI_CMD_DISP_QUERY_MODES: {
		const GhciCmdDispQueryModes *dqm = (const GhciCmdDispQueryModes *)pkt;
		GhciDisplayModesHeader *hdr_out;
		uint32_t ret_modes;

		dst_bytes = (uint8_t *)pa_to_ptr(read_u64_pair(dqm->dst_pa_lo, dqm->dst_pa_hi));
		hdr_out = (GhciDisplayModesHeader *)dst_bytes;
		ret_modes = dqm->max_modes;
		if (hw->fixed_mode_count < dqm->max_modes)
			ret_modes = hw->fixed_mode_count;

		hdr_out->total_modes = hw->fixed_mode_count;
		hdr_out->returned_modes = ret_modes;
		if (ret_modes > 0) {
			memcpy(dst_bytes + sizeof(*hdr_out),
			       hw->fixed_modes,
			       ret_modes * sizeof(GhciDisplayModeDesc));
		}

		comp_pa = read_u64_pair(dqm->comp_pa_lo, dqm->comp_pa_hi);
		comp_val = read_u64_pair(dqm->comp_val_lo, dqm->comp_val_hi);
		if ((flags & MOCK_SPEC_DISP_FLAG_COMP_WRITE) != 0 && comp_pa != 0)
			*(uint64_t *)pa_to_ptr(comp_pa) = comp_val;
		if ((flags & MOCK_SPEC_DISP_FLAG_COMP_IRQ) != 0)
			hw->regs[GHCI_REG_IRQ_STATUS / 4u] |= GHCI_IRQ_DISPLAY;
		break;
	}
	case GHCI_CMD_DISP_EVENT_SETUP: {
		const GhciCmdDispEventSetup *devt = (const GhciCmdDispEventSetup *)pkt;
		uint64_t next_seq = 1u;

		hw->cnt_disp_event_setup++;
		hw->disp_event_ring_pa = read_u64_pair(devt->event_ring_pa_lo, devt->event_ring_pa_hi);
		hw->disp_event_cap = devt->ring_cfg & 0xFFFFu;
		hw->disp_event_mask = (uint8_t)((devt->ring_cfg >> 16) & 0xFu);
		if (devt->display_id < GHCI_DISP_MAX_DISPLAYS) {
			hw->disp_dc_event_ring_pa[devt->display_id] = hw->disp_event_ring_pa;
			hw->disp_dc_event_cap[devt->display_id] = hw->disp_event_cap;
			hw->disp_dc_event_mask[devt->display_id] = hw->disp_event_mask;
			next_seq = (uint64_t)hw->disp_dc_event_seq[devt->display_id] + 1u;
		}
		comp_pa = read_u64_pair(devt->comp_pa_lo, devt->comp_pa_hi);
		if ((flags & MOCK_SPEC_DISP_FLAG_COMP_WRITE) != 0 && comp_pa != 0)
			*(uint64_t *)pa_to_ptr(comp_pa) = next_seq;
		if ((flags & MOCK_SPEC_DISP_FLAG_COMP_IRQ) != 0)
			hw->regs[GHCI_REG_IRQ_STATUS / 4u] |= GHCI_IRQ_DISPLAY;
		break;
	}
	case GHCI_CMD_DISP_QUERY_STATE: {
		const GhciCmdDispQueryState *dqs = (const GhciCmdDispQueryState *)pkt;
		GhciDisplayState st;
		uint32_t write_bytes;

		/* The snapshot is 192 bytes only when the device reports the underlay. */
		memset(&st, 0, sizeof(st));
		st.struct_bytes = GHCI_DISP_STATE_BASE_BYTES;
		if ((hw->cfg.ext_cap_feature2 & GHCI_CAP2_DISP_UNDERLAY) != 0)
			st.struct_bytes = GHCI_DISP_STATE_UNDERLAY_BYTES;
		st.display_id = dqs->display_id;
		if (dqs->display_id < GHCI_DISP_MAX_DISPLAYS) {
			st.state_flags = hw->disp_dc_enabled[dqs->display_id] ? 1u : 0u;
			st.active_mode = hw->disp_dc_active_mode[dqs->display_id];
			st.active_fb_base = hw->disp_dc_fb_pa[dqs->display_id];
		}

		/* Writes no more than the buffer that the driver gave. */
		write_bytes = dqs->dst_bytes;
		if (write_bytes > st.struct_bytes)
			write_bytes = st.struct_bytes;
		dst_bytes = (uint8_t *)pa_to_ptr(read_u64_pair(dqs->dst_pa_lo, dqs->dst_pa_hi));
		memcpy(dst_bytes, &st, write_bytes);
		hw->cnt_disp_query_state++;

		comp_pa = read_u64_pair(dqs->comp_pa_lo, dqs->comp_pa_hi);
		comp_val = read_u64_pair(dqs->comp_val_lo, dqs->comp_val_hi);
		if ((flags & MOCK_SPEC_DISP_FLAG_COMP_WRITE) != 0 && comp_pa != 0)
			*(uint64_t *)pa_to_ptr(comp_pa) = comp_val;
		if ((flags & MOCK_SPEC_DISP_FLAG_COMP_IRQ) != 0)
			hw->regs[GHCI_REG_IRQ_STATUS / 4u] |= GHCI_IRQ_DISPLAY;
		break;
	}
	case GHCI_CMD_DISP_I2C_XFER: {
		const GhciCmdDispI2cXfer *di2c = (const GhciCmdDispI2cXfer *)pkt;
		GhciDisplayI2cBufHeader *ih;
		uint32_t n = 128u;
		uint8_t slave = (uint8_t)(di2c->addr_cfg & 0x7Fu);
		uint8_t reg_off = (uint8_t)((di2c->addr_cfg >> 8) & 0xFFu);

		dst_bytes = (uint8_t *)pa_to_ptr(read_u64_pair(di2c->buf_pa_lo, di2c->buf_pa_hi));
		ih = (GhciDisplayI2cBufHeader *)dst_bytes;
		if (di2c->xfer_bytes <= 128u)
			n = di2c->xfer_bytes;

		hw->cnt_disp_i2c++;
		ih->status = GHCI_DISP_I2C_STATUS_OK;
		ih->bytes_done = (uint16_t)n;
		if ((flags & GHCI_DISP_I2C_FLAG_WRITE) != 0) {
			/* W-13: Record HDMI 2.0 SCDC TMDS_Config write (slave 0x54, offset 0x20). */
			if (slave == 0x54u && reg_off == 0x20u && n >= 1u) {
				hw->cnt_scdc_writes++;
				hw->last_scdc_val = dst_bytes[sizeof(*ih)];
			}
		} else {
			memcpy(dst_bytes + sizeof(*ih), hw->edid, n);
		}

		comp_pa = read_u64_pair(di2c->comp_pa_lo, di2c->comp_pa_hi);
		comp_val = read_u64_pair(di2c->comp_val_lo, di2c->comp_val_hi);
		if ((flags & MOCK_SPEC_DISP_FLAG_COMP_WRITE) != 0 && comp_pa != 0)
			*(uint64_t *)pa_to_ptr(comp_pa) = comp_val;
		if ((flags & MOCK_SPEC_DISP_FLAG_COMP_IRQ) != 0)
			hw->regs[GHCI_REG_IRQ_STATUS / 4u] |= GHCI_IRQ_DISPLAY;
		break;
	}
	case GHCI_CMD_FLIP: {
		const GhciCmdFlip *dflip = (const GhciCmdFlip *)pkt;
		uint64_t rec_pa = read_u64_pair(dflip->record_pa_lo, dflip->record_pa_hi);
		uint8_t cancelled = 0u;

		hw->cnt_disp_flip++;
		if (hw->cfg.cancel_next_flip) {
			cancelled = 1u;
			hw->cfg.cancel_next_flip = 0u;
		}
		if (!cancelled && (dflip->flags & GHCI_FLIP_FLAG_PLANE_CURSOR) == 0) {
			hw->active_fb_pa = read_u64_pair(dflip->base_lo, dflip->base_hi);
			hw->active_fb_stride = dflip->stride_bytes;
			if (dflip->display_id < GHCI_DISP_MAX_DISPLAYS)
				hw->disp_dc_fb_pa[dflip->display_id] = hw->active_fb_pa;
			hw->regs[GHCI_REG_BOOT_DISP_STATUS / 4u] &= ~GHCI_BOOT_DISP_STATUS_ACTIVE;
		}
		if ((dflip->flags & GHCI_FLIP_FLAG_RECORD_ENABLE) != 0 && rec_pa != 0) {
			GhciFlipRecord *rec = (GhciFlipRecord *)pa_to_ptr(rec_pa);
			rec->value = (dflip->value & 0x7FFFFFFFu) |
				     (cancelled ? MOCK_SPEC_FLIP_CANCEL : 0u);
			rec->frame_count++;
		}
		if ((dflip->flags & GHCI_FLIP_FLAG_RECORD_IRQ) != 0)
			hw->regs[GHCI_REG_IRQ_STATUS / 4u] |= GHCI_IRQ_DISPLAY;
		break;
	}
	default:
		break;
	}
}

/* Enqueues a DSQ command into the true FIFO queue (or executes immediately). */
static void
mock_enqueue_dsq(
	MockGhciHw *hw,
	const uint32_t *pkt,
	uint32_t dwords)
{
	if (!hw->cfg.stall_dsq && hw->cfg.async_dsq_delay == 0 && hw->dsq_count == 0) {
		mock_exec_dsq_packet(hw, pkt, dwords);
		return;
	}

	if (hw->dsq_count < MOCK_HW_MAX_DSQ_QUEUE && dwords <= 16u) {
		MockDsqEntry *e = &hw->dsq_queue[hw->dsq_tail];
		e->valid = 1u;
		e->ticks_left = hw->cfg.async_dsq_delay ? hw->cfg.async_dsq_delay : 1u;
		e->dwords = dwords;
		memcpy(e->pkt, pkt, (size_t)dwords * sizeof(uint32_t));
		hw->dsq_tail = (hw->dsq_tail + 1u) % MOCK_HW_MAX_DSQ_QUEUE;
		hw->dsq_count++;
		return;
	}

	if (!hw->cfg.stall_dsq)
		mock_exec_dsq_packet(hw, pkt, dwords);
}

/* Advances deferred DSQ entries by one tick in strict FIFO order (§13.2 l.3467). */
static void
mock_tick_dsq(
	MockGhciHw *hw)
{
	MockDsqEntry *e;

	if (hw->cfg.stall_dsq || hw->dsq_count == 0)
		return;

	e = &hw->dsq_queue[hw->dsq_head];
	if (!e->valid)
		return;
	if (e->ticks_left > 1u) {
		e->ticks_left--;
	} else {
		e->valid = 0u;
		hw->dsq_head = (hw->dsq_head + 1u) % MOCK_HW_MAX_DSQ_QUEUE;
		hw->dsq_count--;
		mock_exec_dsq_packet(hw, e->pkt, e->dwords);
		hw->dsq_deferred_completed++;
	}
}

/* Executes one GHCI command packet from the primary ring. */
static void
process_packet(
	MockGhciHw *hw,
	const uint32_t *pkt,
	uint32_t dwords)
{
	uint32_t hdr;
	uint32_t op;
	uint32_t flags;
	const GhciCmdQueryCaps *qcaps;
	const GhciCmdFaultLogSetup *flog;
	const GhciCmdVmQueryPtMem *qpt;
	const GhciCmdMmuEnable *mmuen;
	const GhciCmdSessionOpen *sopen;
	const GhciCmdSessionClose *sclose;
	const GhciCmdBindSession *sbind;
	const GhciCmdVmMap *vmap;
	const GhciCmdVmUnmap *vunmap;
	const GhciCmdWriteMem *wmem;
	const GhciCmdCopyBuffer *cbuf;
	const GhciCmdFence *fence;
	const GhciCmdWaitFence *wfence;
	uint64_t dst_pa;
	uint64_t pa;
	uint64_t seq;
	uint32_t *out;
	uint32_t dev_caps;
	uint64_t *p64;
	volatile uint64_t *fp;
	GhciVmPtMemInfo *pt_info;
	GhciVmMapComp *map_comp;
	GhciVmUnmapComp *unmap_comp;
	uint16_t sid;
	int idx;

	hdr = pkt[0];
	op = GHCI_HEADER_OPCODE(hdr);
	flags = GHCI_HEADER_FLAGS(hdr);

	/* Spec §3.3 l.599 & §7.1 l.900: primary-ring framing error faults Session 0. */
	if (!mock_validate_primary_framing(pkt, dwords)) {
		hw->framing_fault_seen++;
		latch_fault(hw, GHCI_SESSION_KERNEL, GHCI_FAULT_KIND_BAD_REG, 0, 1);
		return;
	}

	/* If bound client session is faulted, consume client GPU work as NOPs (§10.2). */
	if (hw->bound_session >= GHCI_SESSION_CLIENT_MIN) {
		int bidx = find_open_session(hw, hw->bound_session);
		if (bidx >= 0 && hw->session_faulted[bidx]) {
			if (op != GHCI_CMD_FENCE && op != GHCI_CMD_SESSION_CLOSE &&
			    op != GHCI_CMD_BIND_SESSION && op != GHCI_CMD_SESSION_OPEN &&
			    op != GHCI_CMD_VM_MAP && op != GHCI_CMD_VM_UNMAP &&
			    op != GHCI_CMD_NOP)
				return;
		}
	}

	/* Dispatches the packet opcode to the simulated command processor. */
	switch (op) {
	case GHCI_CMD_NOP:
		break;

	case GHCI_CMD_QUERY_CAPS:
		qcaps = (const GhciCmdQueryCaps *)pkt;
		dst_pa = read_u64_pair(qcaps->dst_pa_lo, qcaps->dst_pa_hi);
		out = (uint32_t *)pa_to_ptr(dst_pa);
		{
			uint32_t num_su = hw->cfg.force_zero_su ? 0u : (hw->cfg.num_su ? hw->cfg.num_su : 1u);
			uint32_t l2_kb = hw->cfg.l2_kb;
			uint32_t dc_cnt = hw->cfg.display_count ? hw->cfg.display_count : 1u;
			uint32_t pmin = hw->cfg.pclk_min_khz ? hw->cfg.pclk_min_khz : 25000u;
			uint32_t pmax = hw->cfg.pclk_max_khz ? hw->cfg.pclk_max_khz : 300000u;
			uint32_t bc = hw->regs[GHCI_REG_BOOT_CAPS / 4u];
			uint32_t width_mirror = (GHCI_BOOT_CAP_PA_BITS(bc) << 4) |
						GHCI_BOOT_CAP_VA_BITS(bc);
			uint32_t blk_ver;

			/* Spec l.332: DEVICE_CAPS[15:8] is PHYS_LANES (32), NOT L2 size. */
			dev_caps = GHCI_DEV_CAP_GSI1 |
				   (hw->cfg.disable_secondary_ring ? 0u : GHCI_DEV_CAP_SECONDARY_RING) |
				   (hw->cfg.cap_msaa ? GHCI_DEV_CAP_MSAA : 0u) |
				   (hw->cfg.cap_indirect_draw ? GHCI_DEV_CAP_INDIRECT_DRAW : 0u) |
				   (hw->cfg.cap_mesh_shader ? GHCI_DEV_CAP_MESH_SHADER : 0u) |
				   (32u << 8) |
				   ((num_su & 0xFu) << 16);

			if (hw->cfg.cap_mmu)
				dev_caps |= GHCI_DEV_CAP_MMU;
			if (hw->cfg.cap_prot && !hw->cfg.cap_mmu)
				dev_caps |= GHCI_DEV_CAP_PROT;
			if (hw->cfg.cap_disp)
				dev_caps |= GHCI_DEV_CAP_DISP;
			if (hw->cfg.cap_blt)
				dev_caps |= GHCI_DEV_CAP_BLT;

			memset(out, 0, qcaps->dst_bytes);
			/* Spec §3.2.5 l.466: Block ID is "GCAP" (0x50414347). */
			out[GHCI_CAP_WORD_BLOCK_ID] = MOCK_SPEC_GCAP_MAGIC;
			if (hw->cfg.ghci_minor >= GHCI_VERSION_MINOR_1_1 &&
			    qcaps->dst_bytes >= GHCI_CAPS_V11_MAX_BUF_BYTES) {
				blk_ver = hw->cfg.force_cap_block_ver ? hw->cfg.force_cap_block_ver : 2u;
				out[GHCI_CAP_WORD_BLOCK_INFO] = (798u << 16) | (blk_ver & 0xFFFFu);
			} else {
				blk_ver = hw->cfg.force_cap_block_ver ? hw->cfg.force_cap_block_ver : 1u;
				out[GHCI_CAP_WORD_BLOCK_INFO] = (GHCI_CAPS_STD_DWORDS << 16) | (blk_ver & 0xFFFFu);
			}
			out[GHCI_CAP_WORD_DEVICE_CAPS] = dev_caps;
			out[GHCI_CAP_WORD_EXT_CAP_FEATURE] = width_mirror | (16u << 20);
			out[GHCI_CAP_WORD_RESIDENT_WARPS] = (63u << 16) | 8u;
			out[GHCI_CAP_WORD_GCLK_HZ] = 500000000u;
			/* Spec l.478: Word 12 MEM_CACHE_CFG[15:0] is L2 size in KiB. */
			out[MOCK_SPEC_CAP_WORD_MEM_CACHE_CFG] = l2_kb & 0xFFFFu;
			out[GHCI_CAP_WORD_PROT_CAPS] =
				((uint32_t)hw->cfg.prot_grants_max << 16) |
				(12u << 8) |
				(uint32_t)(hw->cfg.max_sessions + 1u);

			out[GHCI_CAP_WORD_SESSION_LIMITS] = 0u;
			if (hw->cfg.cap_mmu || hw->cfg.cap_prot)
				out[GHCI_CAP_WORD_SESSION_LIMITS] = hw->cfg.max_sessions;

			if (hw->cfg.ghci_minor >= GHCI_VERSION_MINOR_1_1) {
				out[GHCI_CAP_WORD_FMT_LIMITS] = 8u | (15u << 4) | (288u << 16);
				out[GHCI_CAP_WORD_EXT_CAP_FEATURE2] = hw->cfg.ext_cap_feature2;
				out[GHCI_CAP_WORD_TEX_LIMITS_3D] = 2048u | (255u << 16);
			} else {
				out[GHCI_CAP_WORD_FMT_LIMITS] = 1u;
				out[GHCI_CAP_WORD_EXT_CAP_FEATURE2] =
					hw->cfg.ext_cap_feature2 & GHCI_CAP2_MINOR0_PASSTHROUGH_MASK;
			}

			out[GHCI_CAP_WORD_DISP_PCLK_MIN_KHZ] = pmin;
			out[GHCI_CAP_WORD_DISP_PCLK_MAX_KHZ] = pmax;
			out[GHCI_CAP_WORD_DISP_PCLK_INFO] =
				GHCI_DISP_INFO_ARBITRARY_PCLK |
				GHCI_DISP_INFO_HAS_CURSOR |
				GHCI_DISP_INFO_HAS_SENSE |
				GHCI_DISP_INFO_HAS_I2C |
				(hw->cfg.tmds_scramble ? MOCK_SPEC_DISP_INFO_TMDS_SCRAMBLE : 0u) |
				((dc_cnt & 0x7u) << 21) |
				((hw->fixed_mode_count & 0xFFu) << 24);
			out[GHCI_CAP_WORD_DISP_LIMITS_H] = (4096u << 16) | 3840u;
			out[GHCI_CAP_WORD_DISP_LIMITS_V] = (2304u << 16) | 2160u;
			out[GHCI_CAP_WORD_DISP_MIN_H_BLANK] = (16u << 16) | (16u << 8) | 16u;
			out[GHCI_CAP_WORD_DISP_MIN_V_BLANK] = (4u << 16) | (2u << 8) | 2u;
			out[GHCI_CAP_WORD_TIMESTAMP_HZ] = 100000000u;
		}
		break;

	case GHCI_CMD_FAULT_LOG_SETUP:
		flog = (const GhciCmdFaultLogSetup *)pkt;
		hw->fault_log_enabled = ((flags & GHCI_FAULT_LOG_FLAG_ENABLE) != 0) ? 1u : 0u;
		hw->fault_log_ring_pa = read_u64_pair(flog->ring_pa_lo, flog->ring_pa_hi);
		hw->fault_log_cap = flog->capacity_entries;
		hw->fault_log_comp_pa = read_u64_pair(flog->comp_pa_lo, flog->comp_pa_hi);
		hw->fault_log_setup_next_seq = hw->fault_log_seq + 1u;
		if ((flags & GHCI_FAULT_LOG_FLAG_COMP_WRITE) != 0 &&
		    hw->fault_log_comp_pa != 0) {
			p64 = (uint64_t *)pa_to_ptr(hw->fault_log_comp_pa);
			*p64 = hw->fault_log_setup_next_seq;
		}
		break;

	case GHCI_CMD_VM_QUERY_PT_MEM:
		qpt = (const GhciCmdVmQueryPtMem *)pkt;
		pt_info = (GhciVmPtMemInfo *)pa_to_ptr(read_u64_pair(qpt->dst_pa_lo, qpt->dst_pa_hi));
		memset(pt_info, 0, sizeof(*pt_info));
		pt_info->struct_bytes = sizeof(*pt_info);
		pt_info->init_pt_bytes = 4096u;
		pt_info->init_pt_align = 4096u;
		pt_info->table_page_bytes = 4096u;
		pt_info->table_page_align = 4096u;
		break;

	case GHCI_CMD_MMU_ENABLE:
		mmuen = (const GhciCmdMmuEnable *)pkt;
		pa = read_u64_pair(mmuen->init_pt_pa_lo, mmuen->init_pt_pa_hi);
		/* Spec §11.2 l.2455-2458: PT memory must be in VRAM on discrete (W-04). */
		if (!mock_pt_pa_valid(hw, pa, mmuen->init_pt_bytes)) {
			hw->illegal_session_packet_seen++;
			latch_fault(hw, GHCI_SESSION_KERNEL, GHCI_FAULT_KIND_INVALID_OP, pa, 1);
			break;
		}
		if (!mock_pt_claim(hw, GHCI_SESSION_KERNEL, pa, mmuen->init_pt_bytes, 0, 0))
			break;
		hw->mmu_enabled = 1;
		break;

	case GHCI_CMD_SESSION_OPEN:
		sopen = (const GhciCmdSessionOpen *)pkt;
		sid = (uint16_t)(sopen->session_id & 0xFFFFu);
		hw->cnt_session_open++;
		hw->last_session_open_flags = sopen->flags;

		idx = find_open_session(hw, sid);
		if ((sopen->session_id >> 16) != 0 ||
		    sid == GHCI_SESSION_KERNEL ||
		    sid == GHCI_SESSION_ALL ||
		    idx >= 0 ||
		    hw->open_count >= hw->cfg.max_sessions) {
			hw->illegal_session_packet_seen++;
			latch_fault(hw, GHCI_SESSION_KERNEL, GHCI_FAULT_KIND_INVALID_OP, 0, 1);
			break;
		}

		if (hw->cfg.cap_mmu) {
			pa = read_u64_pair(sopen->init_pt_pa_lo, sopen->init_pt_pa_hi);
			if (!mock_pt_pa_valid(hw, pa, sopen->init_pt_bytes)) {
				hw->illegal_session_packet_seen++;
				latch_fault(hw, GHCI_SESSION_KERNEL, GHCI_FAULT_KIND_INVALID_OP, pa, 1);
				break;
			}
			if (!mock_pt_claim(hw, sid, pa, sopen->init_pt_bytes, 0, 0))
				break;
		}

		hw->open_sessions[hw->open_count] = sid;
		hw->session_faulted[hw->open_count] = 0u;
		hw->open_count++;
		if (hw->open_count > hw->max_concurrent_sessions_seen)
			hw->max_concurrent_sessions_seen = hw->open_count;
		hw->regs[GHCI_REG_SESSION_ACTIVE / 4u] = hw->open_count;
		break;

	case GHCI_CMD_SESSION_CLOSE:
		sclose = (const GhciCmdSessionClose *)pkt;
		sid = (uint16_t)(sclose->session_id & 0xFFFFu);
		idx = find_open_session(hw, sid);
		hw->cnt_session_close++;

		if ((sclose->session_id >> 16) != 0 ||
		    sid == GHCI_SESSION_KERNEL ||
		    sid == GHCI_SESSION_ALL ||
		    idx < 0) {
			hw->illegal_session_packet_seen++;
			latch_fault(hw, GHCI_SESSION_KERNEL, GHCI_FAULT_KIND_INVALID_OP, 0, 1);
			break;
		}

		hw->open_sessions[idx] = hw->open_sessions[hw->open_count - 1u];
		hw->session_faulted[idx] = hw->session_faulted[hw->open_count - 1u];
		hw->open_count--;
		hw->regs[GHCI_REG_SESSION_ACTIVE / 4u] = hw->open_count;
		mock_pt_release_session(hw, sid);
		{
			uint32_t ci;
			for (ci = 0; ci < MOCK_HW_MAX_CLIENT_MAPS; ci++) {
				if (hw->client_maps[ci].valid && hw->client_maps[ci].session_id == sid)
					hw->client_maps[ci].valid = 0u;
			}
		}
		break;

	case GHCI_CMD_BIND_SESSION:
		sbind = (const GhciCmdBindSession *)pkt;
		sid = (uint16_t)(sbind->session_id & 0xFFFFu);
		hw->cnt_bind_session++;

		if ((sbind->session_id >> 16) != 0 || sid == GHCI_SESSION_ALL) {
			hw->illegal_session_packet_seen++;
			latch_fault(hw, GHCI_SESSION_KERNEL, GHCI_FAULT_KIND_INVALID_OP, 0, 1);
			break;
		}

		hw->bound_session = sid;
		break;

	case GHCI_CMD_VM_MAP:
		vmap = (const GhciCmdVmMap *)pkt;
		map_comp = (GhciVmMapComp *)pa_to_ptr(read_u64_pair(vmap->comp_pa_lo, vmap->comp_pa_hi));
		hw->cnt_vm_map++;
		hw->last_vm_map_flags = vmap->flags;
		memset(map_comp, 0, sizeof(*map_comp));

		/* Spec §7.3 / §11.6: flags[31:6] reserved 0 -> fatal Session 0 INVALID_OP (W-08). */
		if ((vmap->flags & ~MOCK_SPEC_VM_FLAG_VALID_MASK) != 0) {
			hw->illegal_session_packet_seen++;
			latch_fault(hw, GHCI_SESSION_KERNEL, GHCI_FAULT_KIND_INVALID_OP, 0, 1);
			break;
		}

		{
			uint64_t va = read_u64_pair(vmap->gpu_va_lo, vmap->gpu_va_hi);
			uint64_t phys = read_u64_pair(vmap->phys_lo, vmap->phys_hi);
			uint64_t sz = read_u64_pair(vmap->size_lo, vmap->size_hi);
			uint16_t msid = (uint16_t)(vmap->session_id & 0xFFFFu);
			uint32_t req_pt = 0;

			/* Spec §7.3: overlapping Session 0 mapping returns COLLISION (W-43). */
			if (hw->cfg.cap_mmu && msid == GHCI_SESSION_KERNEL) {
				hw->s0_map_call_count++;
				if (hw->cfg.fail_s0_map_after_n != 0 &&
				    hw->s0_map_call_count == hw->cfg.fail_s0_map_after_n) {
					map_comp->status = GHCI_VM_MAP_COLLISION;
					break;
				}
				if (mock_s0_va_overlaps(hw, va, sz)) {
					map_comp->status = GHCI_VM_MAP_COLLISION;
					break;
				}
			}

			if (hw->cfg.cap_mmu) {
				if (hw->cfg.need_pt_mem_per_2mib) {
					uint64_t tables = (sz + 0x1FFFFFULL) / 0x200000ULL;
					if (tables == 0)
						tables = 1u;
					req_pt = (uint32_t)(tables * 4096ULL);
				} else if (hw->cfg.always_need_pt_mem) {
					req_pt = hw->cfg.need_pt_mem_bytes ? hw->cfg.need_pt_mem_bytes : 4096u;
				} else if (hw->cfg.force_need_pt_mem_once && !hw->need_pt_mem_injected) {
					req_pt = hw->cfg.need_pt_mem_bytes ? hw->cfg.need_pt_mem_bytes : 4096u;
				}
			}

			if (hw->cfg.cap_mmu && req_pt != 0 && vmap->pt_mem_bytes < req_pt) {
				if (hw->cfg.force_need_pt_mem_once)
					hw->need_pt_mem_injected = 1u;
				map_comp->status = GHCI_VM_MAP_NEED_PT_MEM;
				map_comp->required_bytes = req_pt;
				map_comp->required_align = 4096u;
				break;
			}

			if (hw->cfg.cap_mmu && vmap->pt_mem_bytes != 0) {
				uint64_t pt_pa = read_u64_pair(vmap->pt_mem_pa_lo, vmap->pt_mem_pa_hi);
				if (!mock_pt_pa_valid(hw, pt_pa, vmap->pt_mem_bytes)) {
					hw->illegal_session_packet_seen++;
					latch_fault(hw, GHCI_SESSION_KERNEL, GHCI_FAULT_KIND_INVALID_OP, pt_pa, 1);
					break;
				}
				if (!mock_pt_claim(hw, msid, pt_pa, vmap->pt_mem_bytes, va, sz))
					break;
			}

			if (!hw->cfg.cap_mmu &&
			    hw->cfg.cap_prot &&
			    vmap->session_id != GHCI_SESSION_ALL &&
			    (vmap->flags & (GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE)) == GHCI_VM_FLAG_READ) {
				if (hw->cfg.prot_grants_max > 0 &&
				    hw->prot_grants_used >= hw->cfg.prot_grants_max) {
					map_comp->status = GHCI_VM_MAP_NO_GRANT;
					break;
				}

				hw->prot_grants_used++;
			}

			/* Track Session 0 and client mappings (W-07, W-49, W-50). */
			if (hw->cfg.cap_mmu && msid == GHCI_SESSION_KERNEL) {
				uint32_t slot;

				for (slot = 0; slot < MOCK_HW_MAX_S0_MAPS; slot++) {
					if (!hw->s0_maps[slot].valid) {
						hw->s0_maps[slot].valid = 1u;
						hw->s0_maps[slot].session_id = msid;
						hw->s0_maps[slot].gpu_va = va;
						hw->s0_maps[slot].phys = phys;
						hw->s0_maps[slot].size = sz;
						hw->s0_maps[slot].flags = vmap->flags;
						break;
					}
				}
			} else if (msid >= GHCI_SESSION_CLIENT_MIN) {
				uint32_t slot;

				for (slot = 0; slot < MOCK_HW_MAX_CLIENT_MAPS; slot++) {
					if (!hw->client_maps[slot].valid) {
						hw->client_maps[slot].valid = 1u;
						hw->client_maps[slot].session_id = msid;
						hw->client_maps[slot].gpu_va = va;
						hw->client_maps[slot].phys = phys;
						hw->client_maps[slot].size = sz;
						hw->client_maps[slot].flags = vmap->flags;
						break;
					}
				}
			}

			map_comp->status = GHCI_VM_MAP_OK;
			map_comp->used_bytes = vmap->pt_mem_bytes;
		}
		break;

	case GHCI_CMD_VM_UNMAP:
		vunmap = (const GhciCmdVmUnmap *)pkt;
		unmap_comp = (GhciVmUnmapComp *)pa_to_ptr(read_u64_pair(vunmap->comp_pa_lo, vunmap->comp_pa_hi));
		hw->cnt_vm_unmap++;
		memset(unmap_comp, 0, vunmap->comp_bytes);
		{
			uint16_t usid = (uint16_t)(vunmap->session_id & 0xFFFFu);
			uint64_t va = read_u64_pair(vunmap->gpu_va_lo, vunmap->gpu_va_hi);
			uint64_t sz = read_u64_pair(vunmap->size_lo, vunmap->size_hi);
			uint32_t freed = 0;
			uint32_t i;
			uint32_t req_bytes;

			/* W-49/W-50: Unmap on closed/faulted client session returns INVALID_SESSION (§7.3 l.1026). */
			if (usid >= GHCI_SESSION_CLIENT_MIN) {
				int uidx = find_open_session(hw, usid);
				if (uidx < 0 || hw->session_faulted[uidx]) {
					unmap_comp->status = GHCI_VM_UNMAP_INVALID_SESSION;
					break;
				}
			}

			/* Count owned intermediate PT ranges covered by this unmap (§7.3 l.1026-1046). */
			if (hw->cfg.cap_mmu) {
				for (i = 0; i < MOCK_HW_MAX_OWNED_PT; i++) {
					const MockOwnedPt *op_ent = &hw->owned_pt[i];
					if (op_ent->valid &&
					    op_ent->owner_sid == usid &&
					    op_ent->map_size != 0 &&
					    op_ent->map_va >= va &&
					    op_ent->map_va + op_ent->map_size <= va + sz)
						freed++;
				}
			}

			req_bytes = (uint32_t)(sizeof(GhciVmUnmapComp) +
					       (size_t)freed * sizeof(GhciVmUnmapEntry));
			if (req_bytes < 64u)
				req_bytes = 64u;
			req_bytes = (req_bytes + 63u) & ~63u;

			if (hw->cfg.force_unmap_need_buf_once && !hw->unmap_need_buf_injected) {
				hw->unmap_need_buf_injected = 1u;
				unmap_comp->status = GHCI_VM_UNMAP_NEED_BUF;
				unmap_comp->freed_count = freed;
				unmap_comp->written_count = 0;
				unmap_comp->required_bytes =
					(vunmap->comp_bytes + 4096u > req_bytes) ?
					(vunmap->comp_bytes + 4096u) : req_bytes;
				break;
			}
			if (vunmap->comp_bytes < req_bytes) {
				unmap_comp->status = GHCI_VM_UNMAP_NEED_BUF;
				unmap_comp->freed_count = freed;
				unmap_comp->written_count = 0;
				unmap_comp->required_bytes = req_bytes;
				break;
			}

			/* Populate entries[] and release hardware ownership of freed PT pages (W-38). */
			unmap_comp->status = GHCI_VM_UNMAP_OK;
			unmap_comp->freed_count = freed;
			unmap_comp->written_count = 0;
			if (hw->cfg.cap_mmu && freed > 0) {
				for (i = 0; i < MOCK_HW_MAX_OWNED_PT; i++) {
					MockOwnedPt *op_ent = &hw->owned_pt[i];
					if (op_ent->valid &&
					    op_ent->owner_sid == usid &&
					    op_ent->map_size != 0 &&
					    op_ent->map_va >= va &&
					    op_ent->map_va + op_ent->map_size <= va + sz) {
						uint32_t k = unmap_comp->written_count++;
						unmap_comp->entries[k].pa = op_ent->pa;
						unmap_comp->entries[k].bytes = op_ent->bytes;
						unmap_comp->entries[k].reserved = 0;
						op_ent->valid = 0u;
						if (hw->owned_pt_count > 0)
							hw->owned_pt_count--;
					}
				}
			}

			if (hw->cfg.cap_mmu && usid == GHCI_SESSION_KERNEL) {
				uint32_t slot;
				for (slot = 0; slot < MOCK_HW_MAX_S0_MAPS; slot++) {
					if (hw->s0_maps[slot].valid &&
					    hw->s0_maps[slot].gpu_va >= va &&
					    hw->s0_maps[slot].gpu_va + hw->s0_maps[slot].size <= va + sz)
						hw->s0_maps[slot].valid = 0u;
				}
			} else if (usid >= GHCI_SESSION_CLIENT_MIN) {
				uint32_t slot;
				for (slot = 0; slot < MOCK_HW_MAX_CLIENT_MAPS; slot++) {
					if (hw->client_maps[slot].valid &&
					    hw->client_maps[slot].session_id == usid &&
					    hw->client_maps[slot].gpu_va < va + sz &&
					    hw->client_maps[slot].gpu_va + hw->client_maps[slot].size > va)
						hw->client_maps[slot].valid = 0u;
				}
			}
		}
		break;

	case GHCI_CMD_EXECUTE_COMMANDS:
		if (hw->cfg.disable_secondary_ring) {
			/* Spec §7.2: 0x32 without CAP_SECONDARY_RING -> KICK_ABSENT (W-06). */
			hw->illegal_session_packet_seen++;
			latch_fault(hw, hw->bound_session, GHCI_FAULT_KIND_KICK_ABSENT,
				    0, hw->bound_session == GHCI_SESSION_KERNEL ? 1u : 0u);
			break;
		}
		hw->cnt_exec++;
		break;

	case GHCI_CMD_WRITE_MEM:
		wmem = (const GhciCmdWriteMem *)pkt;
		(void)read_u64_pair(wmem->value_lo, wmem->value_hi);
		hw->cnt_write_mem++;
		break;

	case GHCI_CMD_COPY_BUFFER:
		cbuf = (const GhciCmdCopyBuffer *)pkt;
		/* Spec §7.3 l.1588: under CAP_MMU==1, Session 0 COPY_BUFFER uses mapped GPU VAs (W-07). */
		if (hw->cfg.cap_mmu && hw->bound_session == GHCI_SESSION_KERNEL) {
			uint64_t sva = read_u64_pair(cbuf->src_va_lo, cbuf->src_va_hi);
			uint64_t dva = read_u64_pair(cbuf->dst_va_lo, cbuf->dst_va_hi);
			uint8_t is_fill = (cbuf->flags & GHCI_COPY_BUFFER_FLAG_FILL_PATTERN) != 0;

			if ((!is_fill && !mock_s0_va_mapped(hw, sva, cbuf->size_bytes, GHCI_VM_FLAG_READ)) ||
			    !mock_s0_va_mapped(hw, dva, cbuf->size_bytes, GHCI_VM_FLAG_WRITE)) {
				hw->illegal_session_packet_seen++;
				latch_fault(hw, GHCI_SESSION_KERNEL, GHCI_FAULT_KIND_PAGE_FAULT,
					    !is_fill && !mock_s0_va_mapped(hw, sva, cbuf->size_bytes, GHCI_VM_FLAG_READ) ? sva : dva,
					    1);
				break;
			}
		}
		hw->cnt_copy_buffer++;
		break;

	case GHCI_CMD_BARRIER:
		hw->cnt_barrier++;
		hw->last_barrier_flags = pkt[3];
		break;

	case GHCI_CMD_BARRIER2:
		hw->cnt_barrier2++;
		break;

	case GHCI_CMD_WRITE_TIMESTAMP:
		if (hw->ts_stage_count < 8u && dwords >= 4u)
			hw->ts_stages[hw->ts_stage_count++] = pkt[3];
		break;

	case GHCI_CMD_DISPATCH_BASE:
		hw->cnt_dispatch_base++;
		break;

	case GHCI_CMD_FENCE:
		fence = (const GhciCmdFence *)pkt;
		pa = read_u64_pair(fence->fence_addr_lo, fence->fence_addr_hi);
		seq = read_u64_pair(fence->fence_seq_lo, fence->fence_seq_hi);
		hw->cnt_fence++;

		if ((fence->flags & GHCI_FENCE_FLAG_MEM_WRITE) != 0 && pa != 0) {
			fp = (volatile uint64_t *)pa_to_ptr(pa);
			*fp = seq;
		}

		if ((fence->flags & GHCI_FENCE_FLAG_IRQ) != 0)
			hw->regs[GHCI_REG_IRQ_STATUS / 4u] |= GHCI_IRQ_FENCE;
		break;

	case MOCK_SPEC_CMD_WAIT_FENCE:
		wfence = (const GhciCmdWaitFence *)pkt;
		pa = read_u64_pair(wfence->fence_addr_lo, wfence->fence_addr_hi);
		hw->cnt_wait_fence++;
		/* Spec §7.3 l.1544-1555: fence_addr must be 8-byte aligned (W-09). */
		if ((pa & 7ULL) != 0) {
			hw->framing_fault_seen++;
			latch_fault(hw, GHCI_SESSION_KERNEL, GHCI_FAULT_KIND_BAD_REG, pa, 1);
		}
		break;

	case GHCI_CMD_DISP_SET:
	case GHCI_CMD_DISP_SET_MODE:
	case GHCI_CMD_DISP_QUERY_STATE:
	case GHCI_CMD_DISP_QUERY_MODES:
	case GHCI_CMD_DISP_EVENT_SETUP:
	case GHCI_CMD_DISP_I2C_XFER:
	case GHCI_CMD_FLIP:
		mock_enqueue_dsq(hw, pkt, dwords);
		break;

	default:
		break;
	}
}

/* Consumes all pending packets from the primary ring up to WPTR. */
static void
drain_ring(
	MockGhciHw *hw)
{
	uint64_t rbase;
	uint32_t rsize;
	uint32_t cap;
	uint32_t wptr;
	uint32_t rptr;
	const uint32_t *ring;
	uint32_t hdr;
	uint32_t dw;
	uint32_t op;

	rbase = read_u64_pair(hw->regs[GHCI_REG_RING_BASE_LO / 4u],
			      hw->regs[GHCI_REG_RING_BASE_HI / 4u]);
	rsize = hw->regs[GHCI_REG_RING_SIZE / 4u];
	cap = rsize / 4u;
	wptr = hw->regs[GHCI_REG_RING_WPTR / 4u];
	rptr = hw->regs[GHCI_REG_RING_RPTR / 4u];
	ring = (const uint32_t *)pa_to_ptr(rbase);

	/* Ignores ring drains before the ring base and size are programmed. */
	if (ring == NULL || cap == 0)
		return;

	/* Steps packet by packet until RPTR catches up to WPTR, stalls, or faults. */
	while (rptr != wptr) {
		if ((hw->regs[GHCI_REG_STATUS / 4u] & GHCI_STATUS_FAULTED) != 0)
			break;
		if (hw->cfg.paced_job_us > 0u && hw->sim_time_us < hw->ring_resume_us)
			break;
		hdr = ring[rptr];
		dw = GHCI_HEADER_DWORDS(hdr);
		op = GHCI_HEADER_OPCODE(hdr);
		if (dw == 0 || rptr + dw > cap) {
			latch_fault(hw, GHCI_SESSION_KERNEL, GHCI_FAULT_KIND_BAD_REG, 0, 1);
			break;
		}
		/* Spec §4.3: firmware-executed commands stall at RPTR while CPFW is stopped. */
		if (hw->cfg.cap_boot_cpfw && !hw->cpfw_running && mock_op_needs_cpfw(op))
			break;

		process_packet(hw, &ring[rptr], dw);
		rptr = (rptr + dw) % cap;
		if (hw->cfg.paced_job_us > 0u && op == GHCI_CMD_EXECUTE_COMMANDS) {
			hw->ring_resume_us = hw->sim_time_us + hw->cfg.paced_job_us;
			break;
		}
	}

	hw->regs[GHCI_REG_RING_RPTR / 4u] = rptr;
}
