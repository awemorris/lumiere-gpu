/*
 * Lumiere GPU — Software GHCI 1.0 Hardware / CP Simulator
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "mock_dxgkrnl.h"
#include <string.h>

static MockGhciHw *g_active_hw = NULL;

void
mock_ghci_hw_bind(MockGhciHw *hw)
{
	g_active_hw = hw;
}

static void *
pa_to_ptr(uint64_t pa)
{
	return (void *)(uintptr_t)pa;
}

static uint64_t
read_u64_pair(uint32_t lo, uint32_t hi)
{
	return (uint64_t)lo | ((uint64_t)hi << 32);
}

static int
find_open_session(const MockGhciHw *hw, uint16_t sid)
{
	uint32_t i;
	for (i = 0; i < hw->open_count; i++) {
		if (hw->open_sessions[i] == sid)
			return (int)i;
	}
	return -1;
}

static void
latch_fault(MockGhciHw *hw, uint16_t session_id, uint32_t kind,
	    uint64_t addr, uint8_t whole_device)
{
	hw->regs[GHCI_REG_FAULT_INFO / 4u] = (kind & 0xFu);
	hw->regs[GHCI_REG_FAULT_SESSION / 4u] = (uint32_t)session_id;
	hw->regs[GHCI_REG_FAULT_ADDR_LO / 4u] = (uint32_t)(addr & 0xFFFFFFFFu);
	hw->regs[GHCI_REG_FAULT_ADDR_HI / 4u] = (uint32_t)(addr >> 32);
	hw->regs[GHCI_REG_IRQ_STATUS / 4u] |= GHCI_IRQ_FAULT;
	if (whole_device)
		hw->regs[GHCI_REG_STATUS / 4u] |= GHCI_STATUS_FAULTED;
}

static void
process_packet(MockGhciHw *hw, const uint32_t *pkt, uint32_t dwords)
{
	uint32_t hdr = pkt[0];
	uint32_t op = GHCI_HEADER_OPCODE(hdr);
	uint32_t flags = GHCI_HEADER_FLAGS(hdr);
	(void)dwords;

	switch (op) {
	case GHCI_CMD_NOP:
		break;

	case GHCI_CMD_QUERY_CAPS: {
		const GhciCmdQueryCaps *c = (const GhciCmdQueryCaps *)pkt;
		uint64_t dst_pa = read_u64_pair(c->dst_pa_lo, c->dst_pa_hi);
		uint32_t *out = (uint32_t *)pa_to_ptr(dst_pa);
		uint32_t dev_caps = GHCI_DEV_CAP_GSI1 | GHCI_DEV_CAP_SECONDARY_RING;

		if (hw->cfg.cap_mmu)
			dev_caps |= GHCI_DEV_CAP_MMU;
		if (hw->cfg.cap_prot && !hw->cfg.cap_mmu)
			dev_caps |= GHCI_DEV_CAP_PROT;
		if (hw->cfg.cap_disp)
			dev_caps |= GHCI_DEV_CAP_DISP;
		if (hw->cfg.cap_blt)
			dev_caps |= GHCI_DEV_CAP_BLT;

		memset(out, 0, c->dst_bytes);
		out[GHCI_CAP_WORD_BLOCK_ID] = GHCI_MAGIC_VALUE;
		out[GHCI_CAP_WORD_BLOCK_INFO] = 1u;
		out[GHCI_CAP_WORD_DEVICE_CAPS] = dev_caps;
		out[GHCI_CAP_WORD_RESIDENT_WARPS] = (63u << 16) | 8u;
		out[GHCI_CAP_WORD_GCLK_HZ] = 500000000u;
		out[GHCI_CAP_WORD_PROT_CAPS] =
			((uint32_t)hw->cfg.prot_grants_max << 16) |
			(12u << 8) |
			(uint32_t)(hw->cfg.max_sessions + 1u);
		out[GHCI_CAP_WORD_SESSION_LIMITS] =
			(hw->cfg.cap_mmu || hw->cfg.cap_prot) ?
			hw->cfg.max_sessions : 0u;
		out[GHCI_CAP_WORD_DISP_PCLK_MIN_KHZ] = 25000u;
		out[GHCI_CAP_WORD_DISP_PCLK_MAX_KHZ] = 300000u;
		out[GHCI_CAP_WORD_DISP_PCLK_INFO] =
			GHCI_DISP_INFO_ARBITRARY_PCLK |
			GHCI_DISP_INFO_HAS_CURSOR |
			GHCI_DISP_INFO_HAS_SENSE |
			GHCI_DISP_INFO_HAS_I2C |
			(1u << 21) |
			((hw->fixed_mode_count & 0xFFu) << 24);
		out[GHCI_CAP_WORD_DISP_LIMITS_H] = (4096u << 16) | 3840u;
		out[GHCI_CAP_WORD_DISP_LIMITS_V] = (2304u << 16) | 2160u;
		out[GHCI_CAP_WORD_DISP_MIN_H_BLANK] = (16u << 16) | (16u << 8) | 16u;
		out[GHCI_CAP_WORD_DISP_MIN_V_BLANK] = (4u << 16) | (2u << 8) | 2u;
		out[GHCI_CAP_WORD_TIMESTAMP_HZ] = 100000000u;
		break;
	}

	case GHCI_CMD_FAULT_LOG_SETUP: {
		const GhciCmdFaultLogSetup *c = (const GhciCmdFaultLogSetup *)pkt;
		hw->fault_log_ring_pa = read_u64_pair(c->ring_pa_lo, c->ring_pa_hi);
		hw->fault_log_cap = c->capacity_entries;
		hw->fault_log_comp_pa = read_u64_pair(c->comp_pa_lo, c->comp_pa_hi);
		if ((flags & GHCI_FAULT_LOG_FLAG_COMP_WRITE) && hw->fault_log_comp_pa) {
			uint64_t *p = (uint64_t *)pa_to_ptr(hw->fault_log_comp_pa);
			*p = hw->fault_log_seq + 1u;
		}
		break;
	}

	case GHCI_CMD_VM_QUERY_PT_MEM: {
		const GhciCmdVmQueryPtMem *c = (const GhciCmdVmQueryPtMem *)pkt;
		GhciVmPtMemInfo *info = (GhciVmPtMemInfo *)pa_to_ptr(
			read_u64_pair(c->dst_pa_lo, c->dst_pa_hi));
		memset(info, 0, sizeof(*info));
		info->struct_bytes = sizeof(*info);
		info->init_pt_bytes = 4096u;
		info->init_pt_align = 4096u;
		info->table_page_bytes = 4096u;
		info->table_page_align = 4096u;
		break;
	}

	case GHCI_CMD_MMU_ENABLE:
		hw->mmu_enabled = 1;
		break;

	case GHCI_CMD_SESSION_OPEN: {
		const GhciCmdSessionOpen *c = (const GhciCmdSessionOpen *)pkt;
		uint16_t sid = (uint16_t)(c->session_id & 0xFFFFu);
		hw->cnt_session_open++;

		if ((c->session_id >> 16) != 0 ||
		    sid == GHCI_SESSION_KERNEL ||
		    sid == GHCI_SESSION_ALL ||
		    find_open_session(hw, sid) >= 0 ||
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
	}

	case GHCI_CMD_SESSION_CLOSE: {
		const GhciCmdSessionClose *c = (const GhciCmdSessionClose *)pkt;
		uint16_t sid = (uint16_t)(c->session_id & 0xFFFFu);
		int idx = find_open_session(hw, sid);
		hw->cnt_session_close++;

		if ((c->session_id >> 16) != 0 ||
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
	}

	case GHCI_CMD_BIND_SESSION: {
		const GhciCmdBindSession *c = (const GhciCmdBindSession *)pkt;
		uint16_t sid = (uint16_t)(c->session_id & 0xFFFFu);
		hw->cnt_bind_session++;
		if ((c->session_id >> 16) != 0 || sid == GHCI_SESSION_ALL) {
			hw->illegal_session_packet_seen++;
			latch_fault(hw, GHCI_SESSION_KERNEL, GHCI_FAULT_KIND_INVALID_OP, 0, 1);
			break;
		}
		hw->bound_session = sid;
		break;
	}

	case GHCI_CMD_VM_MAP: {
		const GhciCmdVmMap *c = (const GhciCmdVmMap *)pkt;
		GhciVmMapComp *comp = (GhciVmMapComp *)pa_to_ptr(
			read_u64_pair(c->comp_pa_lo, c->comp_pa_hi));
		hw->cnt_vm_map++;
		memset(comp, 0, sizeof(*comp));
		if (hw->cfg.cap_mmu && hw->cfg.force_need_pt_mem_once &&
		    !hw->need_pt_mem_injected && c->pt_mem_bytes == 0) {
			hw->need_pt_mem_injected = 1;
			comp->status = GHCI_VM_MAP_NEED_PT_MEM;
			comp->required_bytes = 4096u;
			comp->required_align = 4096u;
			break;
		}
		if (!hw->cfg.cap_mmu && hw->cfg.cap_prot &&
		    c->session_id != GHCI_SESSION_ALL &&
		    (c->flags & (GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE)) == GHCI_VM_FLAG_READ) {
			if (hw->cfg.prot_grants_max > 0 &&
			    hw->prot_grants_used >= hw->cfg.prot_grants_max) {
				comp->status = GHCI_VM_MAP_NO_GRANT;
				break;
			}
			hw->prot_grants_used++;
		}
		comp->status = GHCI_VM_MAP_OK;
		comp->used_bytes = c->pt_mem_bytes;
		break;
	}

	case GHCI_CMD_VM_UNMAP: {
		const GhciCmdVmUnmap *c = (const GhciCmdVmUnmap *)pkt;
		GhciVmUnmapComp *comp = (GhciVmUnmapComp *)pa_to_ptr(
			read_u64_pair(c->comp_pa_lo, c->comp_pa_hi));
		hw->cnt_vm_unmap++;
		memset(comp, 0, c->comp_bytes);
		comp->status = GHCI_VM_UNMAP_OK;
		break;
	}

	case GHCI_CMD_EXECUTE_COMMANDS:
		hw->cnt_exec++;
		break;

	case GHCI_CMD_WRITE_MEM: {
		const GhciCmdWriteMem *c = (const GhciCmdWriteMem *)pkt;
		uint64_t val = read_u64_pair(c->value_lo, c->value_hi);
		(void)val;
		hw->cnt_write_mem++;
		break;
	}

	case GHCI_CMD_COPY_BUFFER:
		hw->cnt_copy_buffer++;
		break;

	case GHCI_CMD_FENCE: {
		const GhciCmdFence *c = (const GhciCmdFence *)pkt;
		uint64_t pa = read_u64_pair(c->fence_addr_lo, c->fence_addr_hi);
		uint64_t seq = read_u64_pair(c->fence_seq_lo, c->fence_seq_hi);
		hw->cnt_fence++;
		if ((c->flags & GHCI_FENCE_FLAG_MEM_WRITE) && pa != 0) {
			volatile uint64_t *fp = (volatile uint64_t *)pa_to_ptr(pa);
			*fp = seq;
		}
		if (c->flags & GHCI_FENCE_FLAG_IRQ)
			hw->regs[GHCI_REG_IRQ_STATUS / 4u] |= GHCI_IRQ_FENCE;
		break;
	}

	case GHCI_CMD_DISP_SET: {
		const GhciCmdDispSet *c = (const GhciCmdDispSet *)pkt;
		uint64_t comp_pa = read_u64_pair(c->comp_pa_lo, c->comp_pa_hi);
		uint64_t comp_val = read_u64_pair(c->comp_val_lo, c->comp_val_hi);
		hw->cnt_disp_set++;
		hw->disp_enabled = (flags & GHCI_DISP_SET_FLAG_ENABLE) ? 1u : 0u;
		if ((flags & GHCI_DISP_FLAG_COMP_WRITE) && comp_pa)
			*(uint64_t *)pa_to_ptr(comp_pa) = comp_val;
		break;
	}

	case GHCI_CMD_FLIP: {
		const GhciCmdFlip *c = (const GhciCmdFlip *)pkt;
		hw->cnt_disp_flip++;
		if (!(c->flags & GHCI_FLIP_FLAG_PLANE_CURSOR)) {
			hw->active_fb_pa = read_u64_pair(c->base_lo, c->base_hi);
			hw->active_fb_stride = c->stride_bytes;
			hw->regs[GHCI_REG_BOOT_DISP_STATUS / 4u] &= ~GHCI_BOOT_DISP_STATUS_ACTIVE;
		}
		break;
	}

	case GHCI_CMD_DISP_SET_MODE: {
		const GhciCmdDispSetMode *c = (const GhciCmdDispSetMode *)pkt;
		GhciDisplayModeDesc *md = (GhciDisplayModeDesc *)pa_to_ptr(
			read_u64_pair(c->mode_pa_lo, c->mode_pa_hi));
		uint64_t comp_pa = read_u64_pair(c->comp_pa_lo, c->comp_pa_hi);
		uint64_t comp_val = read_u64_pair(c->comp_val_lo, c->comp_val_hi);
		hw->cnt_disp_set_mode++;
		md->status = GHCI_DISP_MODE_STATUS_OK;
		md->actual_pclk_khz = md->pixel_clock_khz;
		if ((flags & GHCI_DISP_FLAG_COMP_WRITE) && comp_pa)
			*(uint64_t *)pa_to_ptr(comp_pa) = comp_val;
		break;
	}

	case GHCI_CMD_DISP_QUERY_MODES: {
		const GhciCmdDispQueryModes *c = (const GhciCmdDispQueryModes *)pkt;
		uint8_t *dst = (uint8_t *)pa_to_ptr(read_u64_pair(c->dst_pa_lo, c->dst_pa_hi));
		GhciDisplayModesHeader *hdr_out = (GhciDisplayModesHeader *)dst;
		uint32_t ret = (hw->fixed_mode_count < c->max_modes) ?
			       hw->fixed_mode_count : c->max_modes;
		hdr_out->total_modes = hw->fixed_mode_count;
		hdr_out->returned_modes = ret;
		if (ret > 0)
			memcpy(dst + sizeof(*hdr_out), hw->fixed_modes,
			       ret * sizeof(GhciDisplayModeDesc));
		break;
	}

	case GHCI_CMD_DISP_EVENT_SETUP: {
		const GhciCmdDispEventSetup *c = (const GhciCmdDispEventSetup *)pkt;
		hw->cnt_disp_event_setup++;
		hw->disp_event_ring_pa = read_u64_pair(c->event_ring_pa_lo, c->event_ring_pa_hi);
		hw->disp_event_cap = c->ring_cfg & 0xFFFFu;
		hw->disp_event_mask = (uint8_t)((c->ring_cfg >> 16) & 0xFu);
		break;
	}

	case GHCI_CMD_DISP_I2C_XFER: {
		const GhciCmdDispI2cXfer *c = (const GhciCmdDispI2cXfer *)pkt;
		uint8_t *buf = (uint8_t *)pa_to_ptr(read_u64_pair(c->buf_pa_lo, c->buf_pa_hi));
		GhciDisplayI2cBufHeader *ih = (GhciDisplayI2cBufHeader *)buf;
		uint32_t n = (c->xfer_bytes <= 128u) ? c->xfer_bytes : 128u;
		hw->cnt_disp_i2c++;
		ih->status = GHCI_DISP_I2C_STATUS_OK;
		ih->bytes_done = (uint16_t)n;
		memcpy(buf + sizeof(*ih), hw->edid, n);
		break;
	}

	default:
		break;
	}
}

static void
drain_ring(MockGhciHw *hw)
{
	uint64_t rbase = read_u64_pair(hw->regs[GHCI_REG_RING_BASE_LO / 4u],
				       hw->regs[GHCI_REG_RING_BASE_HI / 4u]);
	uint32_t rsize = hw->regs[GHCI_REG_RING_SIZE / 4u];
	uint32_t cap = rsize / 4u;
	uint32_t wptr = hw->regs[GHCI_REG_RING_WPTR / 4u];
	uint32_t rptr = hw->regs[GHCI_REG_RING_RPTR / 4u];
	const uint32_t *ring = (const uint32_t *)pa_to_ptr(rbase);

	if (!ring || cap == 0)
		return;

	while (rptr != wptr) {
		uint32_t hdr = ring[rptr];
		uint32_t dw = GHCI_HEADER_DWORDS(hdr);
		if (dw == 0 || rptr + dw > cap) {
			latch_fault(hw, GHCI_SESSION_KERNEL, GHCI_FAULT_KIND_BAD_REG, 0, 1);
			break;
		}
		process_packet(hw, &ring[rptr], dw);
		rptr = (rptr + dw) % cap;
	}
	hw->regs[GHCI_REG_RING_RPTR / 4u] = rptr;
}

void
mock_ghci_hw_init(MockGhciHw *hw, const MockGhciHwConfig *cfg)
{
	uint32_t bc = GHCI_BOOT_CAP_CP | (2u << GHCI_BOOT_CAP_VA_BITS_SHIFT);
	uint32_t i;
	uint8_t sum = 0;

	memset(hw, 0, sizeof(*hw));
	hw->cfg = *cfg;

	if (cfg->cap_mmu)
		bc |= GHCI_BOOT_CAP_MMU;
	if (cfg->cap_prot && !cfg->cap_mmu)
		bc |= GHCI_BOOT_CAP_PROT;
	if (cfg->cap_mem)
		bc |= GHCI_BOOT_CAP_MEM;
	if (cfg->cap_boot_disp)
		bc |= GHCI_BOOT_CAP_BOOT_DISP;

	hw->regs[GHCI_REG_MAGIC / 4u] = GHCI_MAGIC_VALUE;
	hw->regs[GHCI_REG_VERSION / 4u] = GHCI_VERSION_VALUE;
	hw->regs[GHCI_REG_BOOT_CAPS / 4u] = bc;
	hw->regs[GHCI_REG_STATUS / 4u] = GHCI_STATUS_MEM_READY | GHCI_STATUS_MC_IDLE;
	hw->regs[GHCI_REG_PROT_TABLE_BYTES / 4u] = 4096u;
	hw->regs[GHCI_REG_MEM_WINDOW_CTRL / 4u] = GHCI_MEM_WINDOW_ENABLE;

	if (cfg->cap_mem) {
		hw->regs[GHCI_REG_MEM_VRAM_BASE_LO / 4u] = 0x00000000u;
		hw->regs[GHCI_REG_MEM_VRAM_BASE_HI / 4u] = 0x10u; /* 64 GiB */
		hw->regs[GHCI_REG_MEM_VRAM_SIZE_LO / 4u] = 0x10000000u; /* 256 MiB */
		hw->regs[GHCI_REG_MEM_FW_VRAM_SIZE_LO / 4u] = 0x01000000u; /* 16 MiB */
		hw->regs[GHCI_REG_MEM_WINDOW_SIZE_LO / 4u] = 0x01000000u;
	}

	if (cfg->cap_boot_disp && cfg->boot_fb_active) {
		hw->regs[GHCI_REG_BOOT_DISP_STATUS / 4u] =
			GHCI_BOOT_DISP_STATUS_ACTIVE | GHCI_BOOT_DISP_STATUS_DONE;
		hw->regs[GHCI_REG_BOOT_DISP_FORMAT / 4u] = GHCI_FMT_B8G8R8A8_UNORM;
		hw->regs[GHCI_REG_BOOT_DISP_WIDTH / 4u] = 1920u;
		hw->regs[GHCI_REG_BOOT_DISP_HEIGHT / 4u] = 1080u;
		hw->regs[GHCI_REG_BOOT_DISP_STRIDE / 4u] = 1920u * 4u;
	}

	/* Valid 128-byte EDID 1.3 block */
	hw->edid[0] = 0x00u;
	for (i = 1; i < 7u; i++)
		hw->edid[i] = 0xFFu;
	hw->edid[7] = 0x00u;
	hw->edid[18] = 1u;
	hw->edid[19] = 3u;
	for (i = 0; i < 127u; i++)
		sum = (uint8_t)(sum + hw->edid[i]);
	hw->edid[127] = (uint8_t)(0u - sum);

	/* Default fixed mode 1920x1080@60 */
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

void
mock_ghci_hw_inject_session_fault(MockGhciHw *hw, uint16_t session_id,
				  uint32_t fault_kind, uint64_t fault_addr)
{
	int idx = find_open_session(hw, session_id);
	if (idx >= 0) {
		hw->open_sessions[idx] = hw->open_sessions[hw->open_count - 1u];
		hw->open_count--;
		hw->regs[GHCI_REG_SESSION_ACTIVE / 4u] = hw->open_count;
	}
	latch_fault(hw, session_id, fault_kind, fault_addr, 0);
}

uint32_t
ghci_mock_mmio_read32(volatile void *base, uint32_t offset)
{
	(void)base;
	if (!g_active_hw || offset >= sizeof(g_active_hw->regs))
		return 0;
	return g_active_hw->regs[offset / 4u];
}

void
ghci_mock_mmio_write32(volatile void *base, uint32_t offset, uint32_t val)
{
	MockGhciHw *hw = g_active_hw;
	(void)base;
	if (!hw || offset >= sizeof(hw->regs))
		return;

	if (offset == GHCI_REG_IRQ_STATUS) {
		hw->regs[offset / 4u] &= ~val; /* W1C */
		return;
	}

	if (offset == GHCI_REG_CTRL) {
		if (val & GHCI_CTRL_RESET) {
			hw->regs[GHCI_REG_CTRL / 4u] = 0;
			hw->regs[GHCI_REG_STATUS / 4u] =
				GHCI_STATUS_MEM_READY | GHCI_STATUS_MC_IDLE;
			hw->regs[GHCI_REG_RING_RPTR / 4u] = 0;
			hw->regs[GHCI_REG_RING_WPTR / 4u] = 0;
			hw->open_count = 0;
			hw->regs[GHCI_REG_SESSION_ACTIVE / 4u] = 0;
			hw->mmu_enabled = 0;
			return;
		}
		if (val & GHCI_CTRL_RUN)
			hw->regs[GHCI_REG_STATUS / 4u] |= GHCI_STATUS_RUNNING;
		if (val & GHCI_CTRL_HALT) {
			hw->regs[GHCI_REG_STATUS / 4u] &= ~GHCI_STATUS_RUNNING;
			hw->regs[GHCI_REG_STATUS / 4u] |= GHCI_STATUS_HALTED;
		}
		hw->regs[offset / 4u] = val;
		return;
	}

	hw->regs[offset / 4u] = val;

	if (offset == GHCI_REG_RING_WPTR &&
	    (hw->regs[GHCI_REG_STATUS / 4u] & GHCI_STATUS_RUNNING)) {
		drain_ring(hw);
	}
}

void
ghci_mock_udelay(uint32_t us)
{
	(void)us;
}
