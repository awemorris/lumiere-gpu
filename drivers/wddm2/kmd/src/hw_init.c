/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Hardware initialization, reset, and capability discovery.
 */

#include "ghci_hw.h"
#include "ghci_ring.h"
#include "ghci_session.h"
#include "ghci_disp.h"
#include "ghci_pkt_emit.h"

static uint64_t ghci_mmio_read64(volatile void *base, uint32_t off_lo, uint32_t off_hi);
static NTSTATUS ghci_hw_reset_wait_ready(GHCI_ADAPTER *a);
static NTSTATUS ghci_hw_start_cpfw(GHCI_ADAPTER *a);
static NTSTATUS ghci_hw_setup_prot(GHCI_ADAPTER *a);
static NTSTATUS ghci_hw_run_bringup_cmds(GHCI_ADAPTER *a);
static NTSTATUS ghci_vram_pt_pool_init(GHCI_ADAPTER *a);
static void ghci_vram_pt_pool_fini(GHCI_ADAPTER *a);

/*
 * Initializes the GHCI adapter, discovers capabilities, allocates core DMA
 * buffers, starts the primary ring, and initializes subsystems.
 */
NTSTATUS
ghci_hw_init(
	GHCI_ADAPTER *a)
{
	uint32_t magic;
	uint32_t ver;
	uint32_t ctrl;
	uint32_t bstat;
	uint32_t irq_mask;
	int rc;
	NTSTATUS st;

	/* Rejects adapters missing an MMIO mapping or DMA allocator callback. */
	if (a == NULL || a->mmio_base == NULL || a->alloc_dma_fn == NULL)
		return STATUS_INVALID_PARAMETER;

	/* Verifies the GHCI magic and major version (accepts GHCI 1.0 and 1.1+). */
	magic = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_MAGIC);
	ver = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_VERSION);
	if (magic != GHCI_MAGIC_VALUE || (ver >> 16) != GHCI_VERSION_MAJOR)
		return STATUS_DEVICE_CONFIGURATION_ERROR;

	a->ghci_version = ver;
	a->is_v11 = ((ver & 0xFFFFu) >= GHCI_VERSION_MINOR_1_1) ? 1u : 0u;

	/* Reads boot capabilities and requires a command processor. */
	a->boot_caps = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_BOOT_CAPS);
	if ((a->boot_caps & GHCI_BOOT_CAP_CP) == 0)
		return STATUS_DEVICE_CONFIGURATION_ERROR;

	/* Decodes MMU, PROT, memory, display, and addressing width flags. */
	a->cap_mmu = ((a->boot_caps & GHCI_BOOT_CAP_MMU) != 0) ? 1u : 0u;
	a->cap_prot = ((a->boot_caps & GHCI_BOOT_CAP_PROT) != 0) ? 1u : 0u;

	/* CAP_MMU and CAP_PROT are mutually exclusive (§3.2.0). */
	if (a->cap_mmu && a->cap_prot)
		return STATUS_DEVICE_CONFIGURATION_ERROR;

	a->cap_mem = ((a->boot_caps & GHCI_BOOT_CAP_MEM) != 0) ? 1u : 0u;
	a->cap_boot_disp = ((a->boot_caps & GHCI_BOOT_CAP_BOOT_DISP) != 0) ? 1u : 0u;

	{
		uint32_t va_enc = GHCI_BOOT_CAP_VA_BITS(a->boot_caps);
		uint32_t pa_enc = GHCI_BOOT_CAP_PA_BITS(a->boot_caps);

		if (va_enc == 1u || (va_enc >= 3u && va_enc <= 9u) || va_enc > 10u ||
		    (pa_enc >= 1u && pa_enc <= 7u) || pa_enc > 8u)
			return STATUS_NOT_SUPPORTED;
		a->va_bits = 30u + va_enc;
		a->pa_bits = 40u + pa_enc;
		a->flat_addr_bits = (a->va_bits > 32u) ? a->va_bits : 32u;
	}

	/* Reads and validates local VRAM and host limits (§3.2.0). */
	{
		uint64_t pa_max = (a->pa_bits >= 64u) ? UINT64_MAX : (1ULL << a->pa_bits);
		uint64_t flat_max = (a->flat_addr_bits >= 64u) ? UINT64_MAX : (1ULL << a->flat_addr_bits);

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

			/* All MEM_* base/size/limit registers must be 4 KiB aligned. */
			if (((a->vram_base | a->vram_size | a->fw_vram_base |
			      a->fw_vram_size | a->host_limit) & 0xFFFull) != 0)
				return STATUS_DEVICE_CONFIGURATION_ERROR;

			if (a->host_limit > pa_max)
				return STATUS_DEVICE_CONFIGURATION_ERROR;

			if (a->vram_size != 0) {
				uint64_t vram_end;

				/* CAP_PROT + local VRAM is forbidden (§3.2.0);
				 * flat-physical + local VRAM (CAP_MMU==0 && CAP_PROT==0) is valid. */
				if (a->cap_prot)
					return STATUS_NOT_SUPPORTED;

				if (a->vram_base > UINT64_MAX - a->vram_size)
					return STATUS_DEVICE_CONFIGURATION_ERROR;
				vram_end = a->vram_base + a->vram_size;

				if (vram_end > pa_max)
					return STATUS_DEVICE_CONFIGURATION_ERROR;

				/* Flat-physical + local VRAM must fit in 2^max(VA_BITS, 32). */
				if (!a->cap_mmu && vram_end > flat_max)
					return STATUS_NOT_SUPPORTED;

				/* Discrete PCIe separation: HOST_LIMIT != 0 && VRAM_BASE >= HOST_LIMIT. */
				if (a->host_limit == 0 || a->vram_base < a->host_limit)
					return STATUS_DEVICE_CONFIGURATION_ERROR;

				/* MEM_FW_VRAM must lie strictly inside [VRAM_BASE, VRAM_END). */
				if (a->fw_vram_size != 0) {
					if (a->fw_vram_base > UINT64_MAX - a->fw_vram_size)
						return STATUS_DEVICE_CONFIGURATION_ERROR;
					if (a->fw_vram_base < a->vram_base ||
					    a->fw_vram_base + a->fw_vram_size > vram_end)
						return STATUS_DEVICE_CONFIGURATION_ERROR;
				}
			} else if (a->fw_vram_size != 0) {
				return STATUS_DEVICE_CONFIGURATION_ERROR;
			}
		}

		a->effective_host_limit = (a->host_limit != 0) ? a->host_limit : pa_max;
		if (!a->cap_mmu && a->effective_host_limit > flat_max)
			a->effective_host_limit = flat_max;
	}

	/* Captures pre-OS boot framebuffer geometry when BOOT_DISP is active. */
	if (a->cap_boot_disp) {
		bstat = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_BOOT_DISP_STATUS);
		if ((bstat & GHCI_BOOT_DISP_STATUS_ACTIVE) != 0) {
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

	/* Resets the device and waits for memory readiness. */
	st = ghci_hw_reset_wait_ready(a);
	if (!NT_SUCCESS(st))
		return st;

	/* Carves a KMD-owned VRAM page-table pool when MMU + local VRAM exist (§11.2). */
	st = ghci_vram_pt_pool_init(a);
	if (!NT_SUCCESS(st))
		return st;

	/* Allocates the coherent fence writeback page. */
	rc = a->alloc_dma_fn(a, 4096u, 64u, a->effective_host_limit, &a->fence_buf);
	if (rc != 0)
		return STATUS_NO_MEMORY;

	/* Allocates the CMD_QUERY_CAPS output buffer. */
	rc = a->alloc_dma_fn(a, 4096u, 64u, a->effective_host_limit, &a->caps_buf);
	if (rc != 0)
		return STATUS_NO_MEMORY;

	/* Allocates the CMD_VM_QUERY_PT_MEM output buffer. */
	rc = a->alloc_dma_fn(a, 4096u, 64u, a->effective_host_limit, &a->pt_query_buf);
	if (rc != 0)
		return STATUS_NO_MEMORY;

	/* Allocates the scratch completion buffer for VM map/unmap commands. */
	rc = a->alloc_dma_fn(a, 4096u, 64u, a->effective_host_limit, &a->vm_comp_buf);
	if (rc != 0)
		return STATUS_NO_MEMORY;

	/* Allocates the fault log ring and completion word when isolation is supported. */
	if (a->cap_mmu || a->cap_prot) {
		rc = a->alloc_dma_fn(a,
				     GHCI_KMD_FAULT_LOG_CAP * sizeof(GhciFaultRecord),
				     32u,
				     a->effective_host_limit,
				     &a->fault_log_ring);
		if (rc != 0)
			return STATUS_NO_MEMORY;

		rc = a->alloc_dma_fn(a, 64u, 8u, a->effective_host_limit, &a->fault_log_comp);
		if (rc != 0)
			return STATUS_NO_MEMORY;
	}

	/* Configures the PROT table if running without an MMU. */
	st = ghci_hw_setup_prot(a);
	if (!NT_SUCCESS(st))
		return st;

	/* Allocates and programs the primary command ring. */
	st = ghci_ring_init(a);
	if (!NT_SUCCESS(st))
		return st;

	/* Starts the CP firmware core before asserting CTRL.RUN (§4.3). */
	st = ghci_hw_start_cpfw(a);
	if (!NT_SUCCESS(st))
		return st;

	/* Programs the watchdog, interrupt mask, and starts the command processor. */
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_WDT_CYCLES, 100000000u);

	irq_mask = GHCI_IRQ_FENCE | GHCI_IRQ_FAULT | GHCI_IRQ_WATCHDOG | GHCI_IRQ_DISPLAY;
	if (a->polled_mode)
		irq_mask = 0u;
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_IRQ_ENABLE, irq_mask);

	ctrl = GHCI_CTRL_RUN | GHCI_CTRL_WDT_EN;
	if (!a->polled_mode)
		ctrl |= GHCI_CTRL_IRQ_GLOBAL;
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_CTRL, ctrl);

	/* Queries device capabilities and enables fault logging and the MMU. */
	st = ghci_hw_run_bringup_cmds(a);
	if (!NT_SUCCESS(st))
		return st;

	/* Starts the software session virtualizer when session isolation exists. */
	if (a->cap_mmu || a->cap_prot) {
		st = ghci_session_mgr_init(a);
		if (!NT_SUCCESS(st))
			return st;
	}

	/* Starts the display subsystem if the device advertises CAP_DISP. */
	if (a->cap_disp) {
		st = ghci_disp_init(a);
		if (!NT_SUCCESS(st))
			return st;
	}

	/* Closes the boot BAR2 window when no pre-OS scanout is active. */
	if (!a->boot_fb_active && a->cap_mem)
		ghci_hw_close_boot_window(a);

	/* Succeeded: GHCI hardware and subsystems initialized. */
	return STATUS_SUCCESS;
}

/*
 * Tears down adapter subsystems, primary ring, and core DMA allocations.
 */
void
ghci_hw_fini(
	GHCI_ADAPTER *a)
{
	/* Ignores a null adapter pointer. */
	if (a == NULL)
		return;

	/* Stops the command processor and resets hardware before freeing DMA. */
	if (a->mmio_base != NULL) {
		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_IRQ_ENABLE, 0);
		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_CTRL, 0);
		(void)ghci_hw_reset_wait_ready(a);
	}

	/* Stops subsystems in reverse initialization order. */
	ghci_disp_fini(a);
	ghci_session_mgr_fini(a);
	ghci_s0_free_pt_allocs(a);
	ghci_pt_free_mem(a, &a->session0_pt);
	ghci_ring_fini(a);

	/* Releases every core DMA allocation owned by the adapter. */
	if (a->free_dma_fn != NULL) {
		a->free_dma_fn(a, &a->fence_buf);
		a->free_dma_fn(a, &a->caps_buf);
		a->free_dma_fn(a, &a->pt_query_buf);
		a->free_dma_fn(a, &a->prot_table_buf);
		a->free_dma_fn(a, &a->fault_log_ring);
		a->free_dma_fn(a, &a->fault_log_comp);
		a->free_dma_fn(a, &a->vm_comp_buf);
	}
	ghci_vram_pt_pool_fini(a);
}

/*
 * Performs a full hardware reset and reinitialization for TDR or D0 resume.
 */
NTSTATUS
ghci_hw_reset_and_reinit(
	GHCI_ADAPTER *a)
{
	NTSTATUS st;
	uint32_t ctrl;

	/* Stops the command processor and resets the device before touching PROT. */
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_CTRL, 0);

	/* Resets the device and waits for memory readiness. */
	st = ghci_hw_reset_wait_ready(a);
	if (!NT_SUCCESS(st))
		return st;

	/* CTRL.RESET returned all Session 0 intermediate page-table pages (§5). */
	ghci_s0_free_pt_allocs(a);

	if (a->cap_prot && !a->cap_mmu)
		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_PROT_TABLE_LO, 0);

	/* Re-arms the PROT table if running without an MMU. */
	if (a->cap_prot && !a->cap_mmu) {
		st = ghci_hw_setup_prot(a);
		if (!NT_SUCCESS(st))
			return st;
	}

	/* Resets the ring pointers and reprograms the ring MMIO registers. */
	a->ring.wptr = 0;
	a->ring.cached_rptr = 0;
	GHCI_MMIO_WRITE32(a->mmio_base,
			  GHCI_REG_RING_BASE_LO,
			  (uint32_t)(a->ring.dma_pa & 0xFFFFFFFFu));
	GHCI_MMIO_WRITE32(a->mmio_base,
			  GHCI_REG_RING_BASE_HI,
			  (uint32_t)(a->ring.dma_pa >> 32));
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_RING_SIZE, a->ring.size_bytes);
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_RING_WPTR, 0);

	/* Restarts the CP firmware core before CTRL.RUN (§4.3, §5 step 5). */
	st = ghci_hw_start_cpfw(a);
	if (!NT_SUCCESS(st))
		return st;

	/* Restarts the command processor with watchdog and optional interrupts. */
	ctrl = GHCI_CTRL_RUN | GHCI_CTRL_WDT_EN;
	if (!a->polled_mode)
		ctrl |= GHCI_CTRL_IRQ_GLOBAL;
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_CTRL, ctrl);

	/* Re-runs bringup capability, fault-log, and MMU setup commands. */
	st = ghci_hw_run_bringup_cmds(a);
	if (!NT_SUCCESS(st))
		return st;

	/* Marks all hardware sessions closed so next submit replays shadow VMAs. */
	ghci_session_invalidate_all_hw(a);
	a->tdr_reset_count++;

	/* Succeeded: adapter reset and reinitialized. */
	return STATUS_SUCCESS;
}

/*
 * Closes the pre-OS BAR2 boot framebuffer window once OS scanout takes over.
 */
void
ghci_hw_close_boot_window(
	GHCI_ADAPTER *a)
{
	/* Clears the boot window control register when CAP_MEM is present. */
	if (a != NULL && a->mmio_base != NULL && a->cap_mem) {
		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_MEM_WINDOW_CTRL, 0);
		a->boot_fb_active = 0;
	}
}

/*
 * Populates the public UMD adapter capability structure from cached HW caps.
 */
void
ghci_hw_fill_umd_adapter_info(
	const GHCI_ADAPTER *a,
	GhciUmdAdapterInfo *out)
{
	uint64_t vram_bytes;
	uint64_t ap_bytes;

	/* Copies the capability words and addressing parameters for UMDs. */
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

	/* Computes usable local VRAM excluding firmware-reserved space. */
	vram_bytes = 0;
	if (a->vram_size > a->fw_vram_size)
		vram_bytes = a->vram_size - a->fw_vram_size;
	out->vram_size_bytes = vram_bytes;

	/* Caps the reported aperture size at 1 GiB or effective_host_limit. */
	ap_bytes = (1ULL << 30);
	if (a->effective_host_limit > 0 && a->effective_host_limit < (1ULL << 30))
		ap_bytes = a->effective_host_limit;
	out->aperture_size_bytes = ap_bytes;

	out->mmu_enabled = a->cap_mmu;
	out->prot_enabled = a->cap_prot;
	out->has_v11 = a->is_v11;
	out->display_count = (a->disp != NULL) ? a->disp->display_count : 0u;
	out->ghci_version = a->ghci_version;
	out->ext_cap_feature2 = a->ext_cap_feature2;
	out->fmt_limits = a->caps_dwords[GHCI_CAP_WORD_FMT_LIMITS];
	out->tex_limits_3d = a->caps_dwords[GHCI_CAP_WORD_TEX_LIMITS_3D];
	out->vram_base = a->vram_base;
	out->fw_vram_base = a->fw_vram_base;
	out->fw_vram_size = a->fw_vram_size;
	out->host_limit = a->effective_host_limit;
}

/* Reads a 64-bit MMIO register pair as low then high 32-bit words. */
static uint64_t
ghci_mmio_read64(
	volatile void *base,
	uint32_t off_lo,
	uint32_t off_hi)
{
	uint64_t lo;
	uint64_t hi;

	lo = GHCI_MMIO_READ32(base, off_lo);
	hi = GHCI_MMIO_READ32(base, off_hi);

	/* Succeeded: returns the combined 64-bit register value. */
	return lo | (hi << 32);
}

/* Issues a hardware reset and polls until MEM_READY is asserted. */
static NTSTATUS
ghci_hw_reset_wait_ready(
	GHCI_ADAPTER *a)
{
	uint32_t spin;
	uint32_t ctrl;
	uint32_t st;

	/* Writes the reset bit and polls for completion or AXI hang. */
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_CTRL, GHCI_CTRL_RESET);
	for (spin = 0; spin < 1000000u; spin++) {
		ctrl = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_CTRL);
		st = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_STATUS);
		if ((ctrl & GHCI_CTRL_RESET) == 0 && (st & GHCI_STATUS_MEM_READY) != 0)
			return STATUS_SUCCESS;

		if ((st & GHCI_STATUS_AXI_STUCK) != 0)
			return STATUS_DEVICE_HUNG;

		GHCI_UDELAY(1);
	}

	/* Timed out waiting for the GPU reset sequence to complete. */
	return STATUS_IO_TIMEOUT;
}

/* Starts the CP firmware core when BOOT_CAPS[4] is set (§4.3, §5 step 5). */
static NTSTATUS
ghci_hw_start_cpfw(
	GHCI_ADAPTER *a)
{
	uint32_t st;
	uint32_t spin;

	if ((a->boot_caps & GHCI_BOOT_CAP_CPFW) == 0)
		return STATUS_SUCCESS;

	st = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_CPFW_STATUS);
	if ((st & GHCI_CPFW_STATUS_READY) == 0 ||
	    (st & GHCI_CPFW_STATUS_FAULT) != 0)
		return STATUS_DEVICE_CONFIGURATION_ERROR;

	/* Writes RUN=1 with all other bits 0 per §4.3 step 2. */
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_CPFW_CTRL, GHCI_CPFW_CTRL_RUN);
	ghci_mem_barrier();

	for (spin = 0; spin < GHCI_CPFW_START_TIMEOUT_US; spin++) {
		st = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_CPFW_STATUS);
		if ((st & GHCI_CPFW_STATUS_FAULT) != 0)
			return STATUS_DEVICE_HUNG;
		if ((st & GHCI_CPFW_STATUS_STOPPED) == 0 &&
		    (st & GHCI_CPFW_STATUS_STATE_MASK) != 0)
			return STATUS_SUCCESS;
		GHCI_UDELAY(1);
	}

	return STATUS_IO_TIMEOUT;
}

/* Carves a KMD-owned VRAM pool for MMU page tables outside MEM_FW_VRAM (§11.2). */
static NTSTATUS
ghci_vram_pt_pool_init(
	GHCI_ADAPTER *a)
{
	uint64_t base;
	uint64_t size;
	uint64_t vram_end;
	uint64_t fw_end;
	uint64_t pool_bytes;
	uint32_t pages;
	uint32_t bm_bytes;

	if (!a->cap_mmu || a->vram_size == 0)
		return STATUS_SUCCESS;

	base = a->vram_base;
	size = a->vram_size;
	vram_end = a->vram_base + a->vram_size;
	fw_end = a->fw_vram_base + a->fw_vram_size;

	if (a->fw_vram_size != 0 && fw_end > a->vram_base && a->fw_vram_base < vram_end) {
		uint64_t pre = (a->fw_vram_base > a->vram_base) ? (a->fw_vram_base - a->vram_base) : 0;
		uint64_t post = (vram_end > fw_end) ? (vram_end - fw_end) : 0;

		if (post > pre) {
			base = fw_end;
			size = post;
		} else {
			size = pre;
		}
	}

	if (size < 8192u)
		return STATUS_NO_MEMORY;

	/* Reserve up to 16 MiB (1/16 of usable VRAM, min 1 MiB when >= 2 MiB). */
	pool_bytes = size / 16u;
	if (pool_bytes < (1024u * 1024u) && size >= (2u * 1024u * 1024u))
		pool_bytes = 1024u * 1024u;
	if (pool_bytes > (16u * 1024u * 1024u))
		pool_bytes = 16u * 1024u * 1024u;
	pool_bytes &= ~4095ULL;
	if (pool_bytes < 4096u)
		pool_bytes = 4096u;
	if (pool_bytes > size)
		pool_bytes = size & ~4095ULL;

	pages = (uint32_t)(pool_bytes / 4096u);
	bm_bytes = (pages + 7u) / 8u;
	a->vram_pt_bitmap = (uint8_t *)ghci_kalloc(bm_bytes);
	if (a->vram_pt_bitmap == NULL)
		return STATUS_NO_MEMORY;

	/* Place PT pool at the top of the usable VRAM range (excluded from VidMm Seg 1). */
	a->vram_pt_pool_base = (base + size - pool_bytes) & ~4095ULL;
	a->vram_pt_pool_size = pool_bytes;
	a->vram_pt_pool_pages = pages;
	return STATUS_SUCCESS;
}

static void
ghci_vram_pt_pool_fini(
	GHCI_ADAPTER *a)
{
	if (a->vram_pt_bitmap != NULL) {
		ghci_kfree(a->vram_pt_bitmap);
		a->vram_pt_bitmap = NULL;
	}
	a->vram_pt_pool_base = 0;
	a->vram_pt_pool_size = 0;
	a->vram_pt_pool_pages = 0;
}

/*
 * Allocates page-table memory: from local VRAM carveout when vram_size != 0
 * (spec §11.2 l.2455-2458, no CPU mapping/memset), or host DMA on UMA.
 */
int
ghci_pt_alloc_mem(
	GHCI_ADAPTER *a,
	uint32_t bytes,
	uint32_t align,
	GHCI_DMA_BUF *out)
{
	uint32_t need_pages;
	uint32_t align_pages;
	uint32_t p;
	uint32_t k;

	if (a == NULL || out == NULL || bytes == 0)
		return -1;

	memset(out, 0, sizeof(*out));
	if (align < 4096u)
		align = 4096u;

	if (a->vram_size != 0) {
		if (a->vram_pt_bitmap == NULL || a->vram_pt_pool_pages == 0)
			return -1;

		need_pages = (bytes + 4095u) / 4096u;
		align_pages = (align + 4095u) / 4096u;
		if (align_pages == 0)
			align_pages = 1u;

		for (p = 0; p + need_pages <= a->vram_pt_pool_pages; p++) {
			uint64_t pa = a->vram_pt_pool_base + (uint64_t)p * 4096ULL;
			uint8_t free_run = 1u;

			if ((pa & ((uint64_t)align - 1ULL)) != 0)
				continue;

			for (k = 0; k < need_pages; k++) {
				uint32_t idx = p + k;
				if ((a->vram_pt_bitmap[idx >> 3] & (1u << (idx & 7u))) != 0) {
					free_run = 0u;
					break;
				}
			}

			if (free_run) {
				for (k = 0; k < need_pages; k++) {
					uint32_t idx = p + k;
					a->vram_pt_bitmap[idx >> 3] |= (uint8_t)(1u << (idx & 7u));
				}
				out->cpu_va = NULL;
				out->dma_pa = pa;
				out->size_bytes = need_pages * 4096u;
				out->is_vram = 1u;
				return 0;
			}
		}
		return -1;
	}

	if (a->alloc_dma_fn == NULL)
		return -1;
	if (a->alloc_dma_fn(a, bytes, align, a->effective_host_limit, out) != 0)
		return -1;
	out->is_vram = 0u;
	return 0;
}

/* Releases page-table memory back to the VRAM PT pool or host DMA allocator. */
void
ghci_pt_free_mem(
	GHCI_ADAPTER *a,
	GHCI_DMA_BUF *buf)
{
	if (a == NULL || buf == NULL || buf->size_bytes == 0)
		return;

	if (buf->is_vram) {
		if (a->vram_pt_bitmap != NULL &&
		    buf->dma_pa >= a->vram_pt_pool_base &&
		    buf->dma_pa + buf->size_bytes <= a->vram_pt_pool_base + a->vram_pt_pool_size) {
			uint32_t start = (uint32_t)((buf->dma_pa - a->vram_pt_pool_base) / 4096ULL);
			uint32_t cnt = (buf->size_bytes + 4095u) / 4096u;
			uint32_t k;

			for (k = 0; k < cnt && start + k < a->vram_pt_pool_pages; k++) {
				uint32_t idx = start + k;
				a->vram_pt_bitmap[idx >> 3] &= (uint8_t)~(1u << (idx & 7u));
			}
		}
		memset(buf, 0, sizeof(*buf));
		return;
	}

	if (buf->cpu_va != NULL && a->free_dma_fn != NULL)
		a->free_dma_fn(a, buf);
	memset(buf, 0, sizeof(*buf));
}

/* Releases all intermediate page-table allocations owned by Session 0. */
void
ghci_s0_free_pt_allocs(
	GHCI_ADAPTER *a)
{
	GHCI_S0_PT_NODE *cur;
	GHCI_S0_PT_NODE *next;

	if (a == NULL)
		return;

	cur = a->session0_pt_allocs;
	while (cur != NULL) {
		next = cur->next;
		ghci_pt_free_mem(a, &cur->buf);
		ghci_kfree(cur);
		cur = next;
	}
	a->session0_pt_allocs = NULL;
}

/* Allocates and enables the PROT table when CAP_PROT is active without MMU. */
static NTSTATUS
ghci_hw_setup_prot(
	GHCI_ADAPTER *a)
{
	uint32_t pt_bytes;
	int rc;

	/* Skips PROT setup when MMU is enabled or PROT is unsupported. */
	if (a->cap_mmu || !a->cap_prot)
		return STATUS_SUCCESS;

	/* Queries the required PROT table byte size from hardware. */
	pt_bytes = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_PROT_TABLE_BYTES);
	if (pt_bytes == 0)
		return STATUS_DEVICE_CONFIGURATION_ERROR;

	/* Allocates the PROT table DMA buffer on first initialization. */
	if (a->prot_table_buf.cpu_va == NULL) {
		rc = a->alloc_dma_fn(a, pt_bytes, 4096u, a->effective_host_limit, &a->prot_table_buf);
		if (rc != 0)
			return STATUS_NO_MEMORY;
	}

	/* Zeroes the PROT table and enables it in the hardware registers. */
	memset(a->prot_table_buf.cpu_va, 0, a->prot_table_buf.size_bytes);
	GHCI_MMIO_WRITE32(a->mmio_base,
			  GHCI_REG_PROT_TABLE_HI,
			  (uint32_t)(a->prot_table_buf.dma_pa >> 32));
	GHCI_MMIO_WRITE32(a->mmio_base,
			  GHCI_REG_PROT_TABLE_LO,
			  ((uint32_t)a->prot_table_buf.dma_pa & GHCI_PROT_TABLE_ADDR_MASK) |
			  GHCI_PROT_TABLE_ENABLE);

	/* Succeeded: PROT table configured and enabled. */
	return STATUS_SUCCESS;
}

/* Executes bringup ring commands to query caps, fault log, and enable MMU. */
static NTSTATUS
ghci_hw_run_bringup_cmds(
	GHCI_ADAPTER *a)
{
	uint32_t *pkt;
	GhciPktWriter w;
	NTSTATUS st;
	uint32_t dwords;
	uint32_t dev_caps;
	uint32_t prot_slots;
	uint32_t align;
	int rc;

	/* Submits CMD_QUERY_CAPS and waits for the capability block writeback. */
	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdQueryCaps) / 4u);
	if (pkt == NULL)
		return STATUS_IO_TIMEOUT;

	{
		uint32_t query_bytes = a->is_v11 ? GHCI_CAPS_V11_MAX_BUF_BYTES
						 : GHCI_CAPS_STD_BYTES;
		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdQueryCaps) / 4u);
		ghci_pkt_emit_query_caps(&w, a->caps_buf.dma_pa, query_bytes);
	}
	ghci_ring_commit(a);

	st = ghci_ring_emit_fence_and_wait(a, NULL);
	if (!NT_SUCCESS(st))
		return st;

	/* Validates capability block header ("GCAP", version >= 1, §3.2.5 / §16.1)
	 * and copies up to GHCI_KMD_MAX_CAPS_DWORDS. */
	memset(a->caps_dwords, 0, sizeof(a->caps_dwords));
	{
		const uint32_t *raw = (const uint32_t *)a->caps_buf.cpu_va;
		uint32_t blk_info = raw[GHCI_CAP_WORD_BLOCK_INFO];
		uint32_t blk_ver = blk_info & 0xFFFFu;
		uint32_t blk_dw = (blk_info >> 16) & 0xFFFFu;
		uint32_t copy_dw;

		if (raw[GHCI_CAP_WORD_BLOCK_ID] != GHCI_CAP_BLOCK_MAGIC ||
		    blk_ver < 1u)
			return STATUS_DEVICE_CONFIGURATION_ERROR;

		copy_dw = blk_dw ? blk_dw : GHCI_CAPS_STD_DWORDS;
		if (!a->is_v11 && copy_dw > GHCI_CAPS_STD_DWORDS)
			copy_dw = GHCI_CAPS_STD_DWORDS;
		if (copy_dw > GHCI_KMD_MAX_CAPS_DWORDS)
			copy_dw = GHCI_KMD_MAX_CAPS_DWORDS;
		memcpy(a->caps_dwords, raw, (size_t)copy_dw * sizeof(uint32_t));
		a->caps_dwords_count = copy_dw;
	}

	dev_caps = a->caps_dwords[GHCI_CAP_WORD_DEVICE_CAPS];
	a->num_su = GHCI_DEV_CAP_NUM_SU(dev_caps);
	a->l2_kb = a->caps_dwords[GHCI_CAP_WORD_MEM_CACHE_CFG] & 0xFFFFu;

	a->cap_disp = ((dev_caps & GHCI_DEV_CAP_DISP) != 0) ? 1u : 0u;
	a->cap_blt = ((dev_caps & GHCI_DEV_CAP_BLT) != 0) ? 1u : 0u;
	a->cap_secondary_ring = ((dev_caps & GHCI_DEV_CAP_SECONDARY_RING) != 0) ? 1u : 0u;

	if ((a->caps_dwords[GHCI_CAP_WORD_EXT_CAP_FEATURE] & 0xffu) !=
	    ((GHCI_BOOT_CAP_PA_BITS(a->boot_caps) << 4) |
	     GHCI_BOOT_CAP_VA_BITS(a->boot_caps)))
		return STATUS_NOT_SUPPORTED;

	a->ext_cap_feature2 = ghci_v11_effective_cap2(
		a->ghci_version,
		a->boot_caps,
		dev_caps,
		a->caps_dwords[GHCI_CAP_WORD_EXT_CAP_FEATURE2]);
	a->cap_sync2 = (a->is_v11 && (a->ext_cap_feature2 & GHCI_CAP2_SYNC2) != 0) ? 1u : 0u;
	a->cap_protected_mem = (a->is_v11 && (a->ext_cap_feature2 & GHCI_CAP2_PROTECTED_MEMORY) != 0) ? 1u : 0u;
	a->cap_disp_protected = (a->is_v11 && (a->ext_cap_feature2 & GHCI_CAP2_DISP_PROTECTED) != 0) ? 1u : 0u;
	a->max_viewports = a->is_v11 ? GHCI_FMT_LIMITS_MAX_VIEWPORTS(a->caps_dwords[GHCI_CAP_WORD_FMT_LIMITS]) : 1u;
	a->max_fb_layers = a->is_v11 ? GHCI_TEX_LIMITS_3D_MAX_FB_LAYERS(a->caps_dwords[GHCI_CAP_WORD_TEX_LIMITS_3D]) : 1u;

	a->max_sessions = GHCI_CAP_MAX_SESSIONS(a->caps_dwords[GHCI_CAP_WORD_SESSION_LIMITS]);
	if (a->cap_prot && !a->cap_mmu) {
		prot_slots = GHCI_PROT_SLOTS(a->caps_dwords[GHCI_CAP_WORD_PROT_CAPS]);
		if (prot_slots > 1u &&
		    (a->max_sessions == 0 || prot_slots - 1u < a->max_sessions))
			a->max_sessions = prot_slots - 1u;
	}

	a->effective_max_sessions = a->max_sessions;

	/* Configures the hardware fault log ring when isolation is enabled. */
	if (a->cap_mmu || a->cap_prot) {
		dwords = sizeof(GhciCmdFaultLogSetup) / 4u;
		pkt = ghci_ring_begin_packet(a, dwords);
		if (pkt == NULL)
			return STATUS_IO_TIMEOUT;

		ghci_pkt_writer_init(&w, pkt, dwords);
		ghci_pkt_emit_fault_log_setup(&w,
					      GHCI_FAULT_LOG_FLAG_ENABLE |
					      GHCI_FAULT_LOG_FLAG_COMP_WRITE,
					      a->fault_log_ring.dma_pa,
					      GHCI_KMD_FAULT_LOG_CAP,
					      a->fault_log_comp.dma_pa);
		ghci_ring_commit(a);
	}

	/* Queries MMU page-table memory sizing and enables the MMU. */
	if (a->cap_mmu) {
		dwords = sizeof(GhciCmdVmQueryPtMem) / 4u;
		pkt = ghci_ring_begin_packet(a, dwords);
		if (pkt == NULL)
			return STATUS_IO_TIMEOUT;

		ghci_pkt_writer_init(&w, pkt, dwords);
		ghci_pkt_emit_vm_query_pt_mem(&w, a->pt_query_buf.dma_pa, 64u);
		ghci_ring_commit(a);

		st = ghci_ring_emit_fence_and_wait(a, NULL);
		if (!NT_SUCCESS(st))
			return st;

		memcpy(&a->pt_mem_info, a->pt_query_buf.cpu_va, sizeof(a->pt_mem_info));
		if (a->pt_mem_info.init_pt_bytes == 0)
			return STATUS_DEVICE_CONFIGURATION_ERROR;

		/* Allocates the Session 0 root page table on first bringup:
		 * VRAM carveout on discrete, host DMA on UMA (§11.2 l.2455-2458). */
		if (a->session0_pt.dma_pa == 0) {
			align = a->pt_mem_info.init_pt_align;
			if (align < 64u)
				align = 4096u;

			rc = ghci_pt_alloc_mem(a,
					       a->pt_mem_info.init_pt_bytes,
					       align,
					       &a->session0_pt);
			if (rc != 0)
				return STATUS_NO_MEMORY;
		}

		/* Only zero host PT memory; VRAM PT is initialized by the CP (§11.2 l.2461). */
		if (!a->session0_pt.is_vram && a->session0_pt.cpu_va != NULL)
			memset(a->session0_pt.cpu_va, 0, a->session0_pt.size_bytes);

		/* Enables the hardware MMU with Session 0's root page table. */
		dwords = sizeof(GhciCmdMmuEnable) / 4u;
		pkt = ghci_ring_begin_packet(a, dwords);
		if (pkt == NULL)
			return STATUS_IO_TIMEOUT;

		ghci_pkt_writer_init(&w, pkt, dwords);
		ghci_pkt_emit_mmu_enable(&w,
					 a->session0_pt.dma_pa,
					 a->session0_pt.size_bytes);
		ghci_ring_commit(a);

		st = ghci_ring_emit_fence_and_wait(a, NULL);
		if (!NT_SUCCESS(st))
			return st;
	}

	/* Succeeded: bringup commands completed. */
	return STATUS_SUCCESS;
}
