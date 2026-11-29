/*
 * Lumiere GPU — Hardware Initialization, Reset & Capability Discovery
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "ghci_hw.h"
#include "ghci_ring.h"
#include "ghci_session.h"
#include "ghci_disp.h"
#include "ghci_pkt_emit.h"

static uint64_t
ghci_mmio_read64(volatile void *base, uint32_t off_lo, uint32_t off_hi)
{
	uint64_t lo = GHCI_MMIO_READ32(base, off_lo);
	uint64_t hi = GHCI_MMIO_READ32(base, off_hi);
	return lo | (hi << 32);
}

static NTSTATUS
ghci_hw_reset_wait_ready(GHCI_ADAPTER *a)
{
	uint32_t spin;

	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_CTRL, GHCI_CTRL_RESET);
	for (spin = 0; spin < 1000000u; spin++) {
		uint32_t ctrl = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_CTRL);
		uint32_t st = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_STATUS);
		if ((ctrl & GHCI_CTRL_RESET) == 0 && (st & GHCI_STATUS_MEM_READY) != 0)
			return STATUS_SUCCESS;
		if (st & GHCI_STATUS_AXI_STUCK)
			return STATUS_DEVICE_HUNG;
		GHCI_UDELAY(1);
	}
	return STATUS_TIMEOUT;
}

static NTSTATUS
ghci_hw_setup_prot(GHCI_ADAPTER *a)
{
	uint32_t pt_bytes;
	int rc;

	if (a->cap_mmu || !a->cap_prot)
		return STATUS_SUCCESS;

	pt_bytes = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_PROT_TABLE_BYTES);
	if (pt_bytes == 0)
		return STATUS_DEVICE_CONFIGURATION_ERROR;

	if (!a->prot_table_buf.cpu_va) {
		rc = a->alloc_dma_fn(a, pt_bytes, 4096u, a->host_limit,
				     &a->prot_table_buf);
		if (rc != 0)
			return STATUS_NO_MEMORY;
	}
	memset(a->prot_table_buf.cpu_va, 0, a->prot_table_buf.size_bytes);

	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_PROT_TABLE_HI,
			  (uint32_t)(a->prot_table_buf.dma_pa >> 32));
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_PROT_TABLE_LO,
			  ((uint32_t)a->prot_table_buf.dma_pa & GHCI_PROT_TABLE_ADDR_MASK) |
			  GHCI_PROT_TABLE_ENABLE);
	return STATUS_SUCCESS;
}

static NTSTATUS
ghci_hw_run_bringup_cmds(GHCI_ADAPTER *a)
{
	uint32_t *pkt;
	GhciPktWriter w;
	NTSTATUS st;
	uint32_t dwords;
	uint32_t dev_caps;

	/* 1. CMD_QUERY_CAPS */
	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdQueryCaps) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdQueryCaps) / 4u);
	ghci_pkt_emit_query_caps(&w, a->caps_buf.dma_pa, GHCI_CAPS_STD_BYTES);
	ghci_ring_commit(a);

	st = ghci_ring_emit_fence_and_wait(a, NULL);
	if (!NT_SUCCESS(st))
		return st;

	memcpy(a->caps_dwords, a->caps_buf.cpu_va, sizeof(a->caps_dwords));
	dev_caps = a->caps_dwords[GHCI_CAP_WORD_DEVICE_CAPS];
	a->cap_disp = (dev_caps & GHCI_DEV_CAP_DISP) ? 1u : 0u;
	a->cap_blt = (dev_caps & GHCI_DEV_CAP_BLT) ? 1u : 0u;
	a->cap_secondary_ring = (dev_caps & GHCI_DEV_CAP_SECONDARY_RING) ? 1u : 0u;

	a->max_sessions = GHCI_CAP_MAX_SESSIONS(
		a->caps_dwords[GHCI_CAP_WORD_SESSION_LIMITS]);
	if (a->cap_prot && !a->cap_mmu) {
		uint32_t prot_slots = GHCI_PROT_SLOTS(
			a->caps_dwords[GHCI_CAP_WORD_PROT_CAPS]);
		if (prot_slots > 1u && (a->max_sessions == 0 || prot_slots - 1u < a->max_sessions))
			a->max_sessions = prot_slots - 1u;
	}
	a->effective_max_sessions = a->max_sessions;

	/* 2. CMD_FAULT_LOG_SETUP when CAP_MMU || CAP_PROT */
	if (a->cap_mmu || a->cap_prot) {
		dwords = sizeof(GhciCmdFaultLogSetup) / 4u;
		pkt = ghci_ring_begin_packet(a, dwords);
		if (!pkt)
			return STATUS_TIMEOUT;
		ghci_pkt_writer_init(&w, pkt, dwords);
		ghci_pkt_emit_fault_log_setup(&w,
			GHCI_FAULT_LOG_FLAG_ENABLE | GHCI_FAULT_LOG_FLAG_COMP_WRITE,
			a->fault_log_ring.dma_pa, GHCI_KMD_FAULT_LOG_CAP,
			a->fault_log_comp.dma_pa);
		ghci_ring_commit(a);
	}

	/* 3. CMD_VM_QUERY_PT_MEM -> CMD_MMU_ENABLE when CAP_MMU == 1 */
	if (a->cap_mmu) {
		dwords = sizeof(GhciCmdVmQueryPtMem) / 4u;
		pkt = ghci_ring_begin_packet(a, dwords);
		if (!pkt)
			return STATUS_TIMEOUT;
		ghci_pkt_writer_init(&w, pkt, dwords);
		ghci_pkt_emit_vm_query_pt_mem(&w, a->pt_query_buf.dma_pa, 64u);
		ghci_ring_commit(a);

		st = ghci_ring_emit_fence_and_wait(a, NULL);
		if (!NT_SUCCESS(st))
			return st;

		memcpy(&a->pt_mem_info, a->pt_query_buf.cpu_va, sizeof(a->pt_mem_info));
		if (a->pt_mem_info.init_pt_bytes == 0)
			return STATUS_DEVICE_CONFIGURATION_ERROR;

		if (!a->session0_pt.cpu_va) {
			uint32_t align = a->pt_mem_info.init_pt_align;
			if (align < 64u)
				align = 4096u;
			if (a->alloc_dma_fn(a, a->pt_mem_info.init_pt_bytes, align,
					    a->host_limit, &a->session0_pt) != 0)
				return STATUS_NO_MEMORY;
		}
		memset(a->session0_pt.cpu_va, 0, a->session0_pt.size_bytes);

		dwords = sizeof(GhciCmdMmuEnable) / 4u;
		pkt = ghci_ring_begin_packet(a, dwords);
		if (!pkt)
			return STATUS_TIMEOUT;
		ghci_pkt_writer_init(&w, pkt, dwords);
		ghci_pkt_emit_mmu_enable(&w, a->session0_pt.dma_pa,
					 a->session0_pt.size_bytes);
		ghci_ring_commit(a);

		st = ghci_ring_emit_fence_and_wait(a, NULL);
		if (!NT_SUCCESS(st))
			return st;
	}

	return STATUS_SUCCESS;
}

NTSTATUS
ghci_hw_init(GHCI_ADAPTER *a)
{
	uint32_t magic;
	uint32_t ver;
	uint32_t ctrl;
	NTSTATUS st;

	if (!a || !a->mmio_base || !a->alloc_dma_fn)
		return STATUS_INVALID_PARAMETER;

	magic = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_MAGIC);
	ver = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_VERSION);
	if (magic != GHCI_MAGIC_VALUE || (ver >> 16) != GHCI_VERSION_MAJOR)
		return STATUS_DEVICE_CONFIGURATION_ERROR;

	a->boot_caps = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_BOOT_CAPS);
	if ((a->boot_caps & GHCI_BOOT_CAP_CP) == 0)
		return STATUS_DEVICE_CONFIGURATION_ERROR;

	a->cap_mmu = (a->boot_caps & GHCI_BOOT_CAP_MMU) ? 1u : 0u;
	a->cap_prot = (!a->cap_mmu && (a->boot_caps & GHCI_BOOT_CAP_PROT)) ? 1u : 0u;
	a->cap_mem = (a->boot_caps & GHCI_BOOT_CAP_MEM) ? 1u : 0u;
	a->cap_boot_disp = (a->boot_caps & GHCI_BOOT_CAP_BOOT_DISP) ? 1u : 0u;
	a->va_bits = 30u + GHCI_BOOT_CAP_VA_BITS(a->boot_caps);
	a->pa_bits = 40u + GHCI_BOOT_CAP_PA_BITS(a->boot_caps);

	if (a->cap_mem) {
		a->vram_base = ghci_mmio_read64(a->mmio_base,
						GHCI_REG_MEM_VRAM_BASE_LO,
						GHCI_REG_MEM_VRAM_BASE_HI);
		a->vram_size = ghci_mmio_read64(a->mmio_base,
						GHCI_REG_MEM_VRAM_SIZE_LO,
						GHCI_REG_MEM_VRAM_SIZE_HI);
		a->fw_vram_base = ghci_mmio_read64(a->mmio_base,
						   GHCI_REG_MEM_FW_VRAM_BASE_LO,
						   GHCI_REG_MEM_FW_VRAM_BASE_HI);
		a->fw_vram_size = ghci_mmio_read64(a->mmio_base,
						   GHCI_REG_MEM_FW_VRAM_SIZE_LO,
						   GHCI_REG_MEM_FW_VRAM_SIZE_HI);
		a->host_limit = ghci_mmio_read64(a->mmio_base,
						 GHCI_REG_MEM_HOST_LIMIT_LO,
						 GHCI_REG_MEM_HOST_LIMIT_HI);
		a->window_size = ghci_mmio_read64(a->mmio_base,
						  GHCI_REG_MEM_WINDOW_SIZE_LO,
						  GHCI_REG_MEM_WINDOW_SIZE_HI);
	}

	if (a->cap_boot_disp) {
		uint32_t bstat = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_BOOT_DISP_STATUS);
		if (bstat & GHCI_BOOT_DISP_STATUS_ACTIVE) {
			a->boot_fb_active = 1;
			a->boot_fb_format = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_BOOT_DISP_FORMAT) & 0xFFu;
			a->boot_fb_width = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_BOOT_DISP_WIDTH);
			a->boot_fb_height = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_BOOT_DISP_HEIGHT);
			a->boot_fb_stride = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_BOOT_DISP_STRIDE);
			a->boot_fb_offset = ghci_mmio_read64(a->mmio_base,
							     GHCI_REG_BOOT_DISP_FB_OFFSET_LO,
							     GHCI_REG_BOOT_DISP_FB_OFFSET_HI);
		}
	}

	st = ghci_hw_reset_wait_ready(a);
	if (!NT_SUCCESS(st))
		return st;

	if (a->alloc_dma_fn(a, 4096u, 64u, a->host_limit, &a->fence_buf) != 0 ||
	    a->alloc_dma_fn(a, 4096u, 64u, a->host_limit, &a->caps_buf) != 0 ||
	    a->alloc_dma_fn(a, 4096u, 64u, a->host_limit, &a->pt_query_buf) != 0 ||
	    a->alloc_dma_fn(a, 4096u, 64u, a->host_limit, &a->vm_comp_buf) != 0)
		return STATUS_NO_MEMORY;

	if (a->cap_mmu || a->cap_prot) {
		if (a->alloc_dma_fn(a, GHCI_KMD_FAULT_LOG_CAP * sizeof(GhciFaultRecord),
				    32u, a->host_limit, &a->fault_log_ring) != 0 ||
		    a->alloc_dma_fn(a, 64u, 8u, a->host_limit, &a->fault_log_comp) != 0)
			return STATUS_NO_MEMORY;
	}

	st = ghci_hw_setup_prot(a);
	if (!NT_SUCCESS(st))
		return st;

	st = ghci_ring_init(a);
	if (!NT_SUCCESS(st))
		return st;

	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_WDT_CYCLES, 100000000u);
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_IRQ_ENABLE,
			  a->polled_mode ? 0u :
			  (GHCI_IRQ_FENCE | GHCI_IRQ_FAULT | GHCI_IRQ_WATCHDOG | GHCI_IRQ_DISPLAY));

	ctrl = GHCI_CTRL_RUN | GHCI_CTRL_WDT_EN;
	if (!a->polled_mode)
		ctrl |= GHCI_CTRL_IRQ_GLOBAL;
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_CTRL, ctrl);

	st = ghci_hw_run_bringup_cmds(a);
	if (!NT_SUCCESS(st))
		return st;

	if (a->cap_mmu || a->cap_prot) {
		st = ghci_session_mgr_init(a);
		if (!NT_SUCCESS(st))
			return st;
	}

	if (a->cap_disp) {
		st = ghci_disp_init(a);
		if (!NT_SUCCESS(st))
			return st;
	}

	if (!a->boot_fb_active && a->cap_mem)
		ghci_hw_close_boot_window(a);

	return STATUS_SUCCESS;
}

void
ghci_hw_fini(GHCI_ADAPTER *a)
{
	if (!a)
		return;
	ghci_disp_fini(a);
	ghci_session_mgr_fini(a);
	ghci_ring_fini(a);

	if (a->free_dma_fn) {
		a->free_dma_fn(a, &a->fence_buf);
		a->free_dma_fn(a, &a->caps_buf);
		a->free_dma_fn(a, &a->pt_query_buf);
		a->free_dma_fn(a, &a->session0_pt);
		a->free_dma_fn(a, &a->prot_table_buf);
		a->free_dma_fn(a, &a->fault_log_ring);
		a->free_dma_fn(a, &a->fault_log_comp);
		a->free_dma_fn(a, &a->vm_comp_buf);
	}
}

NTSTATUS
ghci_hw_reset_and_reinit(GHCI_ADAPTER *a)
{
	NTSTATUS st;
	uint32_t ctrl;

	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_CTRL, 0);

	if (a->cap_prot && !a->cap_mmu) {
		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_PROT_TABLE_LO, 0);
	}

	st = ghci_hw_reset_wait_ready(a);
	if (!NT_SUCCESS(st))
		return st;

	if (a->cap_prot && !a->cap_mmu) {
		st = ghci_hw_setup_prot(a);
		if (!NT_SUCCESS(st))
			return st;
	}

	a->ring.wptr = 0;
	a->ring.cached_rptr = 0;
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_RING_BASE_LO,
			  (uint32_t)(a->ring.dma_pa & 0xFFFFFFFFu));
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_RING_BASE_HI,
			  (uint32_t)(a->ring.dma_pa >> 32));
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_RING_SIZE, a->ring.size_bytes);
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_RING_WPTR, 0);

	ctrl = GHCI_CTRL_RUN | GHCI_CTRL_WDT_EN;
	if (!a->polled_mode)
		ctrl |= GHCI_CTRL_IRQ_GLOBAL;
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_CTRL, ctrl);

	st = ghci_hw_run_bringup_cmds(a);
	if (!NT_SUCCESS(st))
		return st;

	ghci_session_invalidate_all_hw(a);
	a->tdr_reset_count++;
	return STATUS_SUCCESS;
}

void
ghci_hw_close_boot_window(GHCI_ADAPTER *a)
{
	if (a && a->mmio_base && a->cap_mem) {
		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_MEM_WINDOW_CTRL, 0);
		a->boot_fb_active = 0;
	}
}

void
ghci_hw_fill_umd_adapter_info(const GHCI_ADAPTER *a, GhciUmdAdapterInfo *out)
{
	memset(out, 0, sizeof(*out));
	out->magic = GHCI_UMD_IFACE_MAGIC;
	out->version = GHCI_UMD_IFACE_VERSION;
	out->device_caps = a->caps_dwords[GHCI_CAP_WORD_DEVICE_CAPS];
	out->ext_cap_feature = a->caps_dwords[GHCI_CAP_WORD_EXT_CAP_FEATURE];
	out->ext_cap_fmt0 = a->caps_dwords[GHCI_CAP_WORD_EXT_CAP_FMT0];
	out->resident_warps = a->caps_dwords[GHCI_CAP_WORD_RESIDENT_WARPS];
	out->native_isa_id = a->caps_dwords[GHCI_CAP_WORD_NATIVE_ISA_ID];
	out->gclk_hz = a->caps_dwords[GHCI_CAP_WORD_GCLK_HZ];
	out->shader_stages = a->caps_dwords[GHCI_CAP_WORD_SHADER_STAGES];
	out->stage_limits = a->caps_dwords[GHCI_CAP_WORD_STAGE_LIMITS];
	out->desc_limits = a->caps_dwords[GHCI_CAP_WORD_DESC_LIMITS];
	out->tex_limits = a->caps_dwords[GHCI_CAP_WORD_TEX_LIMITS];
	out->timestamp_hz = a->caps_dwords[GHCI_CAP_WORD_TIMESTAMP_HZ];
	out->max_sessions = a->max_sessions;
	out->va_bits = a->va_bits;
	out->pa_bits = a->pa_bits;
	out->vram_size_bytes = (a->vram_size > a->fw_vram_size) ?
			       (a->vram_size - a->fw_vram_size) : 0;
	out->aperture_size_bytes = (a->host_limit > 0 && a->host_limit < (1ULL << 30)) ?
				   a->host_limit : (1ULL << 30);
	out->mmu_enabled = a->cap_mmu;
	out->prot_enabled = a->cap_prot;
}
