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

/*
 * Independent spec constants transcribed from spec/ghci-v003.md so the mock
 * does not hide driver header bugs (W-23).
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

static void *pa_to_ptr(uint64_t pa);
static uint64_t read_u64_pair(uint32_t lo, uint32_t hi);
static int find_open_session(const MockGhciHw *hw, uint16_t sid);
static void latch_fault(MockGhciHw *hw, uint16_t session_id, uint32_t kind, uint64_t addr, uint8_t whole_device);
static uint8_t mock_pt_pa_valid(const MockGhciHw *hw, uint64_t pt_pa, uint32_t pt_bytes);
static uint8_t mock_s0_va_mapped(const MockGhciHw *hw, uint64_t va, uint64_t sz, uint32_t req_flags);
static uint8_t mock_op_needs_cpfw(uint32_t op);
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
 */
void
mock_ghci_hw_inject_session_fault(
	MockGhciHw *hw,
	uint16_t session_id,
	uint32_t fault_kind,
	uint64_t fault_addr)
{
	int idx;

	/* Closes the faulting session in the simulated CP table if open. */
	idx = find_open_session(hw, session_id);
	if (idx >= 0) {
		hw->open_sessions[idx] = hw->open_sessions[hw->open_count - 1u];
		hw->open_count--;
		hw->regs[GHCI_REG_SESSION_ACTIVE / 4u] = hw->open_count;
	}

	/* Latches the per-session fault telemetry registers and IRQ bit. */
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
			hw->regs[GHCI_REG_SESSION_ACTIVE / 4u] = 0;
			hw->mmu_enabled = 0;
			hw->prot_enabled = 0;
			hw->bound_session = 0;
			memset(hw->s0_maps, 0, sizeof(hw->s0_maps));
			memset(hw->dsq_queue, 0, sizeof(hw->dsq_queue));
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
	(void)us;
	if (g_active_hw != NULL)
		mock_tick_dsq(g_active_hw);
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

/* Returns 1 if opcode is executed by the CP firmware core (Class V, §4.3). */
static uint8_t
mock_op_needs_cpfw(
	uint32_t op)
{
	if (op == 0x00u || op == 0x15u || op == 0x23u || op == 0x2Du ||
	    op == 0x31u || op == 0x33u || op == 0x34u ||
	    (op >= 0x50u && op <= 0x57u))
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
		comp_pa = read_u64_pair(dset->comp_pa_lo, dset->comp_pa_hi);
		comp_val = read_u64_pair(dset->comp_val_lo, dset->comp_val_hi);
		hw->cnt_disp_set++;

		hw->disp_enabled = ((flags & GHCI_DISP_SET_FLAG_ENABLE) != 0) ? 1u : 0u;
		if (dset->display_id < GHCI_DISP_MAX_DISPLAYS)
			hw->disp_dc_enabled[dset->display_id] = hw->disp_enabled;

		if ((flags & GHCI_DISP_FLAG_COMP_WRITE) != 0 && comp_pa != 0)
			*(uint64_t *)pa_to_ptr(comp_pa) = comp_val;
		break;
	}
	case GHCI_CMD_DISP_SET_MODE: {
		const GhciCmdDispSetMode *dmode = (const GhciCmdDispSetMode *)pkt;
		GhciDisplayModeDesc *md =
			(GhciDisplayModeDesc *)pa_to_ptr(read_u64_pair(dmode->mode_pa_lo, dmode->mode_pa_hi));
		uint64_t status_bits = 0;

		comp_pa = read_u64_pair(dmode->comp_pa_lo, dmode->comp_pa_hi);
		comp_val = read_u64_pair(dmode->comp_val_lo, dmode->comp_val_hi);
		hw->cnt_disp_set_mode++;

		/* Spec §13.2 l.3493: SET_MODE (CHECK_ONLY==0) while ENABLE==1 fails. */
		if ((flags & 1u) == 0 &&
		    dmode->display_id < GHCI_DISP_MAX_DISPLAYS &&
		    hw->disp_dc_enabled[dmode->display_id] != 0) {
			md->status = 2u; /* ENABLED */
			status_bits = MOCK_SPEC_DISP_COMP_STATUS_INV_STATE;
		} else {
			md->status = GHCI_DISP_MODE_STATUS_OK;
			md->actual_pclk_khz = md->pixel_clock_khz;
		}

		if ((flags & GHCI_DISP_FLAG_COMP_WRITE) != 0 && comp_pa != 0)
			*(uint64_t *)pa_to_ptr(comp_pa) = comp_val | status_bits;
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
		if ((flags & GHCI_DISP_FLAG_COMP_WRITE) != 0 && comp_pa != 0)
			*(uint64_t *)pa_to_ptr(comp_pa) = comp_val;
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
		if ((flags & GHCI_DISP_FLAG_COMP_WRITE) != 0 && comp_pa != 0)
			*(uint64_t *)pa_to_ptr(comp_pa) = next_seq;
		break;
	}
	case GHCI_CMD_DISP_I2C_XFER: {
		const GhciCmdDispI2cXfer *di2c = (const GhciCmdDispI2cXfer *)pkt;
		GhciDisplayI2cBufHeader *ih;
		uint32_t n = 128u;

		dst_bytes = (uint8_t *)pa_to_ptr(read_u64_pair(di2c->buf_pa_lo, di2c->buf_pa_hi));
		ih = (GhciDisplayI2cBufHeader *)dst_bytes;
		if (di2c->xfer_bytes <= 128u)
			n = di2c->xfer_bytes;

		hw->cnt_disp_i2c++;
		ih->status = GHCI_DISP_I2C_STATUS_OK;
		ih->bytes_done = (uint16_t)n;
		memcpy(dst_bytes + sizeof(*ih), hw->edid, n);

		comp_pa = read_u64_pair(di2c->comp_pa_lo, di2c->comp_pa_hi);
		comp_val = read_u64_pair(di2c->comp_val_lo, di2c->comp_val_hi);
		if ((flags & GHCI_DISP_FLAG_COMP_WRITE) != 0 && comp_pa != 0)
			*(uint64_t *)pa_to_ptr(comp_pa) = comp_val;
		break;
	}
	default:
		break;
	}
}

/* Enqueues a DSQ command (or executes immediately if async_dsq_delay == 0). */
static void
mock_enqueue_dsq(
	MockGhciHw *hw,
	const uint32_t *pkt,
	uint32_t dwords)
{
	uint32_t i;

	if (hw->cfg.async_dsq_delay == 0 || dwords > 16u) {
		mock_exec_dsq_packet(hw, pkt, dwords);
		return;
	}

	for (i = 0; i < MOCK_HW_MAX_DSQ_QUEUE; i++) {
		if (!hw->dsq_queue[i].valid) {
			hw->dsq_queue[i].valid = 1u;
			hw->dsq_queue[i].ticks_left = hw->cfg.async_dsq_delay;
			hw->dsq_queue[i].dwords = dwords;
			memcpy(hw->dsq_queue[i].pkt, pkt, (size_t)dwords * sizeof(uint32_t));
			return;
		}
	}
	mock_exec_dsq_packet(hw, pkt, dwords);
}

/* Advances deferred DSQ entries by one tick (strict FIFO per DSQ control rules). */
static void
mock_tick_dsq(
	MockGhciHw *hw)
{
	uint32_t i;

	for (i = 0; i < MOCK_HW_MAX_DSQ_QUEUE; i++) {
		if (!hw->dsq_queue[i].valid)
			continue;
		if (hw->dsq_queue[i].ticks_left > 1u) {
			hw->dsq_queue[i].ticks_left--;
		} else {
			hw->dsq_queue[i].valid = 0u;
			mock_exec_dsq_packet(hw, hw->dsq_queue[i].pkt, hw->dsq_queue[i].dwords);
			hw->dsq_deferred_completed++;
		}
		/* Control queue runs one entry at a time in FIFO order (§13.2). */
		break;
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
	const GhciCmdFlip *dflip;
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
	(void)dwords;

	/* Dispatches the packet opcode to the simulated command processor. */
	switch (op) {
	case GHCI_CMD_NOP:
		break;

	case GHCI_CMD_QUERY_CAPS:
		qcaps = (const GhciCmdQueryCaps *)pkt;
		dst_pa = read_u64_pair(qcaps->dst_pa_lo, qcaps->dst_pa_hi);
		out = (uint32_t *)pa_to_ptr(dst_pa);
		{
			uint32_t num_su = hw->cfg.num_su ? hw->cfg.num_su : 1u;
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
		hw->fault_log_ring_pa = read_u64_pair(flog->ring_pa_lo, flog->ring_pa_hi);
		hw->fault_log_cap = flog->capacity_entries;
		hw->fault_log_comp_pa = read_u64_pair(flog->comp_pa_lo, flog->comp_pa_hi);
		if ((flags & GHCI_FAULT_LOG_FLAG_COMP_WRITE) != 0 &&
		    hw->fault_log_comp_pa != 0) {
			p64 = (uint64_t *)pa_to_ptr(hw->fault_log_comp_pa);
			*p64 = hw->fault_log_seq + 1u;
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
		hw->mmu_enabled = 1;
		break;

	case GHCI_CMD_SESSION_OPEN:
		sopen = (const GhciCmdSessionOpen *)pkt;
		sid = (uint16_t)(sopen->session_id & 0xFFFFu);
		hw->cnt_session_open++;
		hw->last_session_open_flags = sopen->flags;

		if (hw->cfg.cap_mmu) {
			pa = read_u64_pair(sopen->init_pt_pa_lo, sopen->init_pt_pa_hi);
			if (!mock_pt_pa_valid(hw, pa, sopen->init_pt_bytes)) {
				hw->illegal_session_packet_seen++;
				latch_fault(hw, GHCI_SESSION_KERNEL, GHCI_FAULT_KIND_INVALID_OP, pa, 1);
				break;
			}
		}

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

		hw->open_sessions[hw->open_count++] = sid;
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
		hw->open_count--;
		hw->regs[GHCI_REG_SESSION_ACTIVE / 4u] = hw->open_count;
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

		if (hw->cfg.cap_mmu && vmap->pt_mem_bytes != 0) {
			uint64_t pt_pa = read_u64_pair(vmap->pt_mem_pa_lo, vmap->pt_mem_pa_hi);
			if (!mock_pt_pa_valid(hw, pt_pa, vmap->pt_mem_bytes)) {
				hw->illegal_session_packet_seen++;
				latch_fault(hw, GHCI_SESSION_KERNEL, GHCI_FAULT_KIND_INVALID_OP, pt_pa, 1);
				break;
			}
		}

		if (hw->cfg.cap_mmu &&
		    hw->cfg.force_need_pt_mem_once &&
		    !hw->need_pt_mem_injected &&
		    vmap->pt_mem_bytes == 0) {
			hw->need_pt_mem_injected = 1;
			map_comp->status = GHCI_VM_MAP_NEED_PT_MEM;
			map_comp->required_bytes = 4096u;
			map_comp->required_align = 4096u;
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

		/* Track Session 0 mappings so CMD_COPY_BUFFER validates MMU VAs (W-07). */
		if (hw->cfg.cap_mmu && vmap->session_id == GHCI_SESSION_KERNEL) {
			uint32_t slot;
			uint64_t va = read_u64_pair(vmap->gpu_va_lo, vmap->gpu_va_hi);
			uint64_t phys = read_u64_pair(vmap->phys_lo, vmap->phys_hi);
			uint64_t sz = read_u64_pair(vmap->size_lo, vmap->size_hi);

			for (slot = 0; slot < MOCK_HW_MAX_S0_MAPS; slot++) {
				if (!hw->s0_maps[slot].valid) {
					hw->s0_maps[slot].valid = 1u;
					hw->s0_maps[slot].gpu_va = va;
					hw->s0_maps[slot].phys = phys;
					hw->s0_maps[slot].size = sz;
					hw->s0_maps[slot].flags = vmap->flags;
					break;
				}
			}
		}

		map_comp->status = GHCI_VM_MAP_OK;
		map_comp->used_bytes = vmap->pt_mem_bytes;
		break;

	case GHCI_CMD_VM_UNMAP:
		vunmap = (const GhciCmdVmUnmap *)pkt;
		unmap_comp = (GhciVmUnmapComp *)pa_to_ptr(read_u64_pair(vunmap->comp_pa_lo, vunmap->comp_pa_hi));
		hw->cnt_vm_unmap++;
		if (hw->cfg.cap_mmu && vunmap->session_id == GHCI_SESSION_KERNEL) {
			uint32_t slot;
			uint64_t va = read_u64_pair(vunmap->gpu_va_lo, vunmap->gpu_va_hi);
			uint64_t sz = read_u64_pair(vunmap->size_lo, vunmap->size_hi);

			for (slot = 0; slot < MOCK_HW_MAX_S0_MAPS; slot++) {
				if (hw->s0_maps[slot].valid &&
				    hw->s0_maps[slot].gpu_va == va &&
				    hw->s0_maps[slot].size == sz)
					hw->s0_maps[slot].valid = 0u;
			}
		}
		memset(unmap_comp, 0, vunmap->comp_bytes);
		unmap_comp->status = GHCI_VM_UNMAP_OK;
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
		break;

	case GHCI_CMD_BARRIER2:
		hw->cnt_barrier2++;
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

	case GHCI_CMD_DISP_SET:
	case GHCI_CMD_DISP_SET_MODE:
	case GHCI_CMD_DISP_QUERY_MODES:
	case GHCI_CMD_DISP_EVENT_SETUP:
	case GHCI_CMD_DISP_I2C_XFER:
		mock_enqueue_dsq(hw, pkt, dwords);
		break;

	case GHCI_CMD_FLIP:
		dflip = (const GhciCmdFlip *)pkt;
		hw->cnt_disp_flip++;

		if ((dflip->flags & GHCI_FLIP_FLAG_PLANE_CURSOR) == 0) {
			hw->active_fb_pa = read_u64_pair(dflip->base_lo, dflip->base_hi);
			hw->active_fb_stride = dflip->stride_bytes;
			if (dflip->display_id < GHCI_DISP_MAX_DISPLAYS)
				hw->disp_dc_fb_pa[dflip->display_id] = hw->active_fb_pa;
			hw->regs[GHCI_REG_BOOT_DISP_STATUS / 4u] &= ~GHCI_BOOT_DISP_STATUS_ACTIVE;
		}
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
	}

	hw->regs[GHCI_REG_RING_RPTR / 4u] = rptr;
}
