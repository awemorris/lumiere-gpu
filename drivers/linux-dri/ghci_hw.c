// SPDX-License-Identifier: Zlib
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_hw.c: bringing a GHCI GPU up and down, following ghci.md
 * Appendix A: identify the window, read BOOT_CAPS and the extended
 * capability list, reset and wait for the memory, check SCRATCH, set the
 * ring, start the command processor, write one fence and read the
 * capability block.
 *
 * The order and the waits follow the GHCI driver of zedBSD
 * (src/drivers/gpu/ghci/ghci.c, cp.c and caps.c, Zlib, same author),
 * rewritten for Linux.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/iommu.h>

#include <drm/drm_print.h>

#include "ghci_drv.h"

/* The waits before the core clock is known, and their bounds (ghci.md 10). */
#define GHCI_WAIT_UNKNOWN_MS	10000u
#define GHCI_WAIT_MIN_MS	1000u
#define GHCI_WAIT_MARGIN_MS	500u
#define GHCI_QUIESCE_PERIODS	4u
#define GHCI_MEMORY_WAIT_MS	1000u
#define GHCI_FIRST_FENCE_MS	1000u
/* Protected VRAM scrub after CTRL.RESET holds ring fetch (~2.5-5 ms/MiB). */
#define GHCI_FIRST_FENCE_PMEM_MS 10000u

/* The capability entries a window may hold (ghci.md 4.1: 8 of them). */
#define GHCI_EXTCAP_MAX		8u

static int ghci_wait_reg(struct ghci_device *gdev, u32 reg, u32 mask,
			 u32 value, u32 timeout_ms)
{
	u32 v;

	return read_poll_timeout(ghci_read, v, (v & mask) == value, 1000,
				 (u64)timeout_ms * 1000, false, gdev, reg);
}

/*
 * A wait that covers a watchdog period (HALTING ends with the packet in
 * flight) or several (a quiesce ends within 4 x WDT_CYCLES), with a margin.
 */
static u32 ghci_period_ms(struct ghci_device *gdev, u32 periods)
{
	u32 gclk_hz = ghci_caps_word(gdev, GHCI_CAPS_WORD_GCLK_HZ);
	u64 ms;

	if (!gclk_hz)
		return GHCI_WAIT_UNKNOWN_MS;

	ms = div_u64((u64)periods * gdev->wdt_cycles * 1000, gclk_hz);
	ms += GHCI_WAIT_MARGIN_MS;

	return clamp_t(u64, ms, GHCI_WAIT_MIN_MS, U32_MAX);
}

static void ghci_set_waits(struct ghci_device *gdev)
{
	u32 gclk_hz = ghci_caps_word(gdev, GHCI_CAPS_WORD_GCLK_HZ);

	/* derive WDT_CYCLES from GCLK_HZ (~2 s) once caps are known (§10). */
	if (gclk_hz) {
		u64 target = (u64)gclk_hz * 2ULL;

		gdev->wdt_cycles = (u32)min_t(u64, target, U32_MAX);
		if (READ_ONCE(gdev->running))
			ghci_write(gdev, GHCI_REG_WDT_CYCLES, gdev->wdt_cycles);
	} else {
		gdev->wdt_cycles = ghci_read(gdev, GHCI_REG_WDT_CYCLES);
	}
	gdev->halt_wait_ms = ghci_period_ms(gdev, 1);
	gdev->reset_wait_ms = ghci_period_ms(gdev, GHCI_QUIESCE_PERIODS);
}

static int ghci_identify(struct ghci_device *gdev)
{
	u32 magic = ghci_read(gdev, GHCI_REG_MAGIC);

	gdev->version = ghci_read(gdev, GHCI_REG_VERSION);
	if (magic != GHCI_MAGIC_VALUE ||
	    (gdev->version >> 16) != GHCI_VERSION_MAJOR) {
		drm_err(&gdev->drm, "not GHCI 1.x (magic %08x, version %08x)\n",
			magic, gdev->version);
		return -ENODEV;
	}

	gdev->is_v11 = (gdev->version & 0xFFFFu) >= GHCI_VERSION_MINOR_1_1;
	return 0;
}

/*
 * BOOT_CAPS, the extended capability list (ghci-1.1.md §3.2.0) and the MEM
 * registers (§11.3).  Validates all GHCI 1.0 / 1.1 attach invariants,
 * including flat-physical + local-VRAM mode (CAP_MMU==0 && CAP_PROT==0 &&
 * MEM_VRAM_SIZE!=0), PCIe MEM_HOST_LIMIT ordering, and MEM_FW_VRAM containment.
 */
static int ghci_read_boot_caps(struct ghci_device *gdev)
{
	u32 va_enc;
	u32 pa_enc;
	u64 pa_limit;
	u64 flat_limit;

	gdev->boot_caps = ghci_read(gdev, GHCI_REG_BOOT_CAPS);
	if (!(gdev->boot_caps & GHCI_BOOT_CAP_CP)) {
		drm_info(&gdev->drm,
			 "no command processor (BOOT_CAPS %08x); not driven\n",
			 gdev->boot_caps);
		return -ENODEV;
	}

	va_enc = GHCI_BOOT_CAP_VA_BITS(gdev->boot_caps);
	pa_enc = GHCI_BOOT_CAP_PA_BITS(gdev->boot_caps);
	if ((va_enc != 0u && va_enc != 2u && va_enc != 10u) ||
	    (pa_enc != 0u && pa_enc != 8u)) {
		drm_err(&gdev->drm,
			"unsupported BOOT_CAPS %08x address widths (va_enc=%u pa_enc=%u)\n",
			gdev->boot_caps, va_enc, pa_enc);
		return -ENODEV;
	}

	gdev->va_bits = 30u + va_enc;
	gdev->pa_bits = 40u + pa_enc;
	gdev->flat_addr_bits = max(gdev->va_bits, 32u);
	pa_limit = 1ULL << gdev->pa_bits;
	flat_limit = 1ULL << gdev->flat_addr_bits;

	if (gdev->boot_caps & GHCI_BOOT_CAP_MEM) {
		gdev->mem_regs = GHCI_REG_MEM_VRAM_BASE_LO;
		gdev->local_base = ((u64)ghci_read(gdev, GHCI_REG_MEM_VRAM_BASE_HI) << 32) |
				   ghci_read(gdev, GHCI_REG_MEM_VRAM_BASE_LO);
		gdev->local_size = ((u64)ghci_read(gdev, GHCI_REG_MEM_VRAM_SIZE_HI) << 32) |
				   ghci_read(gdev, GHCI_REG_MEM_VRAM_SIZE_LO);
		gdev->host_limit = ((u64)ghci_read(gdev, GHCI_REG_MEM_HOST_LIMIT_HI) << 32) |
				   ghci_read(gdev, GHCI_REG_MEM_HOST_LIMIT_LO);
		gdev->fw_local_base = ((u64)ghci_read(gdev, GHCI_REG_MEM_FW_VRAM_BASE_HI) << 32) |
				      ghci_read(gdev, GHCI_REG_MEM_FW_VRAM_BASE_LO);
		gdev->fw_local_size = ((u64)ghci_read(gdev, GHCI_REG_MEM_FW_VRAM_SIZE_HI) << 32) |
				      ghci_read(gdev, GHCI_REG_MEM_FW_VRAM_SIZE_LO);
	}
	if (gdev->boot_caps & GHCI_BOOT_CAP_PROT)
		gdev->prot_regs = GHCI_REG_PROT_CAPS;

	if (ghci_has_walker(gdev) && ghci_has_prot(gdev)) {
		drm_err(&gdev->drm,
			"invalid BOOT_CAPS %08x: CAP_MMU and CAP_PROT both set\n",
			gdev->boot_caps);
		return -ENODEV;
	}
	/* PROT is strictly UMA-only (§3.2.0, §11.6). */
	if (gdev->local_size != 0 && ghci_has_prot(gdev)) {
		drm_err(&gdev->drm,
			"invalid BOOT_CAPS %08x: local VRAM present with CAP_PROT\n",
			gdev->boot_caps);
		return -ENODEV;
	}

	if (gdev->mem_regs) {
		u64 vram_end = 0;

		if (!IS_ALIGNED(gdev->local_base, PAGE_SIZE) ||
		    !IS_ALIGNED(gdev->local_size, PAGE_SIZE) ||
		    !IS_ALIGNED(gdev->fw_local_base, PAGE_SIZE) ||
		    !IS_ALIGNED(gdev->fw_local_size, PAGE_SIZE) ||
		    (gdev->host_limit && !IS_ALIGNED(gdev->host_limit, PAGE_SIZE))) {
			drm_err(&gdev->drm,
				"unaligned MEM registers (vram=%#llx+%#llx fw=%#llx+%#llx host_limit=%#llx)\n",
				gdev->local_base, gdev->local_size,
				gdev->fw_local_base, gdev->fw_local_size,
				gdev->host_limit);
			return -ENODEV;
		}

		if (gdev->host_limit > pa_limit) {
			drm_err(&gdev->drm,
				"MEM_HOST_LIMIT %#llx exceeds PA_BITS (%u)\n",
				gdev->host_limit, gdev->pa_bits);
			return -ENODEV;
		}

		if (gdev->local_size != 0) {
			if (check_add_overflow(gdev->local_base,
					       gdev->local_size, &vram_end) ||
			    vram_end > pa_limit) {
				drm_err(&gdev->drm,
					"MEM_VRAM %#llx+%#llx overflows PA_BITS (%u)\n",
					gdev->local_base, gdev->local_size,
					gdev->pa_bits);
				return -ENODEV;
			}
			/*
			 * §3.2.0 flat-physical + local-VRAM fit check: without
			 * an MMU, VRAM must fit within 2^max(VA_BITS, 32).
			 */
			if (!ghci_has_walker(gdev) && vram_end > flat_limit) {
				drm_err(&gdev->drm,
					"flat-physical VRAM %#llx+%#llx exceeds 2^%u\n",
					gdev->local_base, gdev->local_size,
					gdev->flat_addr_bits);
				return -ENODEV;
			}
			/* PCIe binding (§3.2.0 / §11.3): VRAM must sit >= HOST_LIMIT > 0. */
			if (gdev->host_limit == 0 ||
			    gdev->local_base < gdev->host_limit) {
				drm_err(&gdev->drm,
					"PCIe MEM_VRAM_BASE %#llx below MEM_HOST_LIMIT %#llx\n",
					gdev->local_base, gdev->host_limit);
				return -ENODEV;
			}
		}

		if (gdev->fw_local_size != 0) {
			u64 fw_end;

			if (gdev->local_size == 0 ||
			    check_add_overflow(gdev->fw_local_base,
					       gdev->fw_local_size, &fw_end) ||
			    gdev->fw_local_base < gdev->local_base ||
			    fw_end > vram_end) {
				drm_err(&gdev->drm,
					"MEM_FW_VRAM %#llx+%#llx outside MEM_VRAM %#llx+%#llx\n",
					gdev->fw_local_base, gdev->fw_local_size,
					gdev->local_base, gdev->local_size);
				return -ENODEV;
			}
		}
	}

	return 0;
}

/*
 * The DMA mask: the GPU's physical address width (BOOT_CAPS PA_BITS),
 * clamped by MEM_HOST_LIMIT rounded DOWN to a power of two when
 * non-zero (rounded UP where the system refuses that mask), and in
 * flat-physical mode (CAP_MMU == 0) additionally clamped to
 * 2^max(VA_BITS, 32) (§11.2, §11.3).
 */
static int ghci_set_dma_mask(struct ghci_device *gdev)
{
	unsigned int max_bits = gdev->pa_bits;
	unsigned int bits;
	int ret;

	if (!ghci_has_walker(gdev))
		max_bits = min_t(unsigned int, max_bits, gdev->flat_addr_bits);

	bits = max_bits;
	if (gdev->host_limit) {
		/* round down (ilog2) so non-power-of-two limits never
		 * allow DMA addresses >= host_limit. */
		bits = min_t(unsigned int, bits, ilog2(gdev->host_limit));
	}

	ret = dma_set_mask(gdev->dev, DMA_BIT_MASK(bits));
	if (ret && gdev->host_limit) {
		/* Where RAM starts at or above the power of two below the
		 * limit, that mask reaches no RAM and is refused.  Take the
		 * mask that covers the limit: every allocation and mapping
		 * is checked against host_limit itself. */
		bits = min_t(unsigned int, max_bits,
			     fls64(gdev->host_limit - 1));
		ret = dma_set_mask(gdev->dev, DMA_BIT_MASK(bits));
	}
	if (ret) {
		drm_err(&gdev->drm, "no DMA mask of %u bits (%d)\n", bits, ret);
		return ret;
	}
	gdev->dma_bits = bits;

	ret = dma_set_coherent_mask(gdev->dev,
				    DMA_BIT_MASK(min(bits, 32u)));
	if (ret)
		return ret;

	/* One buffer object is one run of bus addresses where the system
	 * IOMMU can make it so. */
	dma_set_max_seg_size(gdev->dev, UINT_MAX);

	return 0;
}

static int ghci_reset(struct ghci_device *gdev)
{
	u32 status;
	int ret;

	ghci_write(gdev, GHCI_REG_CTRL, GHCI_CTRL_RESET);
	ret = ghci_wait_reg(gdev, GHCI_REG_CTRL, GHCI_CTRL_RESET, 0,
			    gdev->reset_wait_ms);
	status = ghci_read(gdev, GHCI_REG_STATUS);
	if (ret || (status & GHCI_STATUS_AXI_STUCK)) {
		drm_err(&gdev->drm, "reset did not end (status %08x)\n",
			status);
		return -EIO;
	}

	ret = ghci_wait_reg(gdev, GHCI_REG_STATUS, GHCI_STATUS_MEM_READY,
			    GHCI_STATUS_MEM_READY, GHCI_MEMORY_WAIT_MS);
	if (ret) {
		drm_err(&gdev->drm, "memory not ready (status %08x)\n",
			ghci_read(gdev, GHCI_REG_STATUS));
		return -EIO;
	}

	return 0;
}

/*
 * The ring, the fence page, the capability buffer and CP_HEAP.  They are
 * not device-managed: a GPU that does not stop may still write them, and
 * then they are kept rather than freed (ghci_free_memory()).
 */
static void ghci_free_memory(struct ghci_device *gdev)
{
	struct device *dev = gdev->dev;

	ghci_pt_free_all(gdev);

	if (gdev->vram_mm_init) {
		mutex_lock(&gdev->vram_lock);
		if (gdev->fw_vram_reserved) {
			drm_mm_remove_node(&gdev->fw_vram_node);
			gdev->fw_vram_reserved = false;
		}
		drm_mm_takedown(&gdev->vram_mm);
		gdev->vram_mm_init = false;
		mutex_unlock(&gdev->vram_lock);
	}

	if (gdev->prot_table) {
		dma_free_coherent(dev, gdev->prot_table_bytes, gdev->prot_table,
				  gdev->prot_table_dma);
	}

	if (gdev->fault_ring) {
		dma_free_coherent(dev, PAGE_SIZE, gdev->fault_ring,
				  gdev->fault_ring_dma);
	}

	if (gdev->vm_comp_buf) {
		dma_free_coherent(dev, PAGE_SIZE, gdev->vm_comp_buf,
				  gdev->vm_comp_dma);
	}

	if (gdev->cp_heap) {
		dma_free_coherent(dev, GHCI_CP_HEAP_BYTES, gdev->cp_heap,
				  gdev->cp_heap_dma);
	}

	if (gdev->caps_buf) {
		dma_free_coherent(dev, PAGE_SIZE, gdev->caps_buf,
				  gdev->caps_dma);
	}

	if (gdev->fence) {
		dma_free_coherent(dev, PAGE_SIZE, gdev->fence, gdev->fence_dma);
	}

	if (gdev->ring) {
		dma_free_coherent(dev, gdev->ring_bytes, gdev->ring,
				  gdev->ring_dma);
	}

	gdev->prot_table = NULL;
	gdev->prot_table_bytes = 0;
	gdev->fault_ring = NULL;
	gdev->vm_comp_buf = NULL;
	gdev->cp_heap = NULL;
	gdev->caps_buf = NULL;
	gdev->fence = NULL;
	gdev->ring = NULL;
}

static bool ghci_host_dma_in_range(const struct ghci_device *gdev,
				   dma_addr_t dma, size_t size)
{
	u64 end;

	if (check_add_overflow((u64)dma, (u64)size, &end))
		return false;
	if (gdev->host_limit && end > gdev->host_limit)
		return false;
	if (gdev->local_size &&
	    (u64)dma < gdev->local_base + gdev->local_size &&
	    end > gdev->local_base)
		return false;
	return true;
}

static int ghci_alloc_memory(struct ghci_device *gdev)
{
	struct device *dev = gdev->dev;

	BUILD_BUG_ON(GHCI_CAPS_V11_MAX_BUF_BYTES > PAGE_SIZE);

	gdev->ring = dma_alloc_coherent(dev, gdev->ring_bytes, &gdev->ring_dma,
					GFP_KERNEL);

	gdev->fence = dma_alloc_coherent(dev, PAGE_SIZE, &gdev->fence_dma,
					 GFP_KERNEL);

	gdev->caps_buf = dma_alloc_coherent(dev, PAGE_SIZE,
					    &gdev->caps_dma, GFP_KERNEL);

	/* 4 KiB scratch page for CMD_VM_QUERY_PT_MEM and 1.0 timestamps. */
	gdev->cp_heap = dma_alloc_coherent(dev, GHCI_CP_HEAP_BYTES,
					   &gdev->cp_heap_dma,
					   GFP_KERNEL);

	if (ghci_has_sessions(gdev)) {
		gdev->vm_comp_buf = dma_alloc_coherent(dev, PAGE_SIZE,
						       &gdev->vm_comp_dma,
						       GFP_KERNEL);
		gdev->fault_ring = dma_alloc_coherent(dev, PAGE_SIZE,
						      &gdev->fault_ring_dma,
						      GFP_KERNEL);
	}

	if (ghci_has_prot(gdev)) {
		u32 pbytes = ghci_read(gdev, GHCI_REG_PROT_TABLE_BYTES);

		/* CAP_PROT with PROT_TABLE_BYTES == 0 cannot enable PROT (§11.6). */
		if (!pbytes) {
			drm_err(&gdev->drm,
				"CAP_PROT set but PROT_TABLE_BYTES is 0\n");
			ghci_free_memory(gdev);
			return -ENODEV;
		}
		pbytes = PAGE_ALIGN(pbytes);
		gdev->prot_table = dma_alloc_coherent(dev, pbytes,
						      &gdev->prot_table_dma,
						      GFP_KERNEL);
		if (!gdev->prot_table) {
			ghci_free_memory(gdev);
			return -ENOMEM;
		}
		gdev->prot_table_bytes = pbytes;
	}

	if (!gdev->ring || !gdev->fence || !gdev->caps_buf || !gdev->cp_heap ||
	    (ghci_has_sessions(gdev) && (!gdev->vm_comp_buf ||
					 !gdev->fault_ring))) {
		ghci_free_memory(gdev);
		return -ENOMEM;
	}

	/* verify all core coherent allocations stay strictly < host_limit. */
	if (!ghci_host_dma_in_range(gdev, gdev->ring_dma, gdev->ring_bytes) ||
	    !ghci_host_dma_in_range(gdev, gdev->fence_dma, PAGE_SIZE) ||
	    !ghci_host_dma_in_range(gdev, gdev->caps_dma, PAGE_SIZE) ||
	    !ghci_host_dma_in_range(gdev, gdev->cp_heap_dma, GHCI_CP_HEAP_BYTES) ||
	    (gdev->vm_comp_buf &&
	     !ghci_host_dma_in_range(gdev, gdev->vm_comp_dma, PAGE_SIZE)) ||
	    (gdev->fault_ring &&
	     !ghci_host_dma_in_range(gdev, gdev->fault_ring_dma, PAGE_SIZE)) ||
	    (gdev->prot_table &&
	     !ghci_host_dma_in_range(gdev, gdev->prot_table_dma, gdev->prot_table_bytes))) {
		drm_err(&gdev->drm,
			"core DMA allocation exceeds host_limit %#llx\n",
			gdev->host_limit);
		ghci_free_memory(gdev);
		return -ERANGE;
	}

	return 0;
}

void ghci_hw_update_irq_mask(struct ghci_device *gdev)
{
	gdev->irq_mask = GHCI_IRQ_FENCE | GHCI_IRQ_FAULT | GHCI_IRQ_WATCHDOG;
	if (gdev->has_display)
		gdev->irq_mask |= GHCI_IRQ_DISPLAY;
	ghci_write(gdev, GHCI_REG_IRQ_ENABLE, gdev->polled ? 0 : gdev->irq_mask);
}

static void ghci_irq_enable(struct ghci_device *gdev)
{
	ghci_write(gdev, GHCI_REG_IRQ_STATUS, ~0u);
	ghci_hw_update_irq_mask(gdev);
}

/*
 * Starts the CP firmware core when BOOT_CAPS[4] (CAP_BOOT_CPFW) is set
 * (ghci-1.1.md §4.3, §5 recovery step 5). Must be called with CTRL.RUN == 0.
 */
static int ghci_hw_start_cpfw(struct ghci_device *gdev)
{
	unsigned long deadline;
	u32 st;

	if (!(gdev->boot_caps & GHCI_BOOT_CAP_CPFW))
		return 0;

	st = ghci_read(gdev, GHCI_REG_CPFW_STATUS);
	if (!(st & GHCI_CPFW_STATUS_READY) || (st & GHCI_CPFW_STATUS_FAULT)) {
		drm_err(&gdev->drm,
			"CP firmware not runnable before start (CPFW_STATUS %08x)\n",
			st);
		return -EIO;
	}

	/* Write RUN=1 with all other bits 0 per §4.3 step 2. */
	ghci_write(gdev, GHCI_REG_CPFW_CTRL, GHCI_CPFW_CTRL_RUN);
	wmb();

	deadline = jiffies + msecs_to_jiffies(GHCI_CPFW_START_TIMEOUT_MS);
	for (;;) {
		/* test deadline before reading status so a descheduled
		 * thread always performs a final read after the deadline. */
		bool expired = time_after(jiffies, deadline);

		st = ghci_read(gdev, GHCI_REG_CPFW_STATUS);
		if (st & GHCI_CPFW_STATUS_FAULT) {
			drm_err(&gdev->drm,
				"CP firmware faulted during start (CPFW_STATUS %08x)\n",
				st);
			return -EIO;
		}
		if (!(st & GHCI_CPFW_STATUS_STOPPED) &&
		    (st & GHCI_CPFW_STATUS_STATE_MASK) != 0)
			return 0;
		if (expired) {
			drm_err(&gdev->drm,
				"CP firmware did not start within %u ms (CPFW_STATUS %08x)\n",
				GHCI_CPFW_START_TIMEOUT_MS, st);
			return -ETIMEDOUT;
		}
		usleep_range(100, 500);
	}
}

/*
 * Sets the ring and CP_HEAP while the CP is idle, starts CPFW if present,
 * then runs the CP (Appendix A steps 6 to 8, §4.3).
 */
static int ghci_cp_run(struct ghci_device *gdev)
{
	u32 ctrl = GHCI_CTRL_RUN | GHCI_CTRL_WDT_EN;
	int ret;

	gdev->ring_dwords = gdev->ring_bytes / 4;
	gdev->wptr = 0;
	gdev->active_session = 0;
	/*
	 * Keep fence_emitted strictly monotonic across resets (ghci-1.1.md
	 * §9.1) and write the last emitted sequence to the fence page
	 * before restarting so the fence location never decreases.
	 */
	WRITE_ONCE(*gdev->fence, cpu_to_le64(gdev->fence_emitted));
	wmb();

	ghci_write(gdev, GHCI_REG_RING_BASE_LO, lower_32_bits(gdev->ring_dma));
	ghci_write(gdev, GHCI_REG_RING_BASE_HI, upper_32_bits(gdev->ring_dma));
	ghci_write(gdev, GHCI_REG_RING_SIZE, gdev->ring_bytes);
	ghci_write(gdev, GHCI_REG_RING_WPTR, 0);

	if (gdev->wdt_cycles)
		ghci_write(gdev, GHCI_REG_WDT_CYCLES, gdev->wdt_cycles);

	ghci_irq_enable(gdev);
	if (!gdev->polled)
		ctrl |= GHCI_CTRL_IRQ_GLOBAL;

	/* The GPU makes no memory access before Bus Master Enable
	 * (ghci.md 15.2); enable bus mastering before starting CPFW so
	 * firmware boot initialization can access DMA memory if required. */
	WRITE_ONCE(gdev->hw_configured, true);
	ghci_set_master(gdev, true);
	wmb();

	ret = ghci_hw_start_cpfw(gdev);
	if (ret) {
		/* reset the device so CPFW_CTRL.RUN and PROT_TABLE_LO.ENABLE
		 * do not remain active pointing at soon-to-be-freed memory. */
		ghci_write(gdev, GHCI_REG_IRQ_ENABLE, 0);
		ghci_set_master(gdev, false);
		WRITE_ONCE(gdev->running, false);
		if (!ghci_reset(gdev)) {
			ghci_write(gdev, GHCI_REG_CTRL, 0);
			WRITE_ONCE(gdev->hw_configured, false);
		}
		return ret;
	}

	ghci_write(gdev, GHCI_REG_CTRL, ctrl);
	WRITE_ONCE(gdev->running, true);
	return 0;
}

void ghci_hw_log_fault(struct ghci_device *gdev, const char *what)
{
	drm_err(&gdev->drm,
		"%s: STATUS %08x CTRL %08x FAULT_INFO %08x FAULT_ADDR %08x%08x RPTR %u WPTR %u FAULT_SESS %08x SESS_ACT %08x\n",
		what, ghci_read(gdev, GHCI_REG_STATUS),
		ghci_read(gdev, GHCI_REG_CTRL),
		ghci_read(gdev, GHCI_REG_FAULT_INFO),
		ghci_read(gdev, GHCI_REG_FAULT_ADDR_HI),
		ghci_read(gdev, GHCI_REG_FAULT_ADDR_LO),
		ghci_read(gdev, GHCI_REG_RING_RPTR), gdev->wptr,
		ghci_read(gdev, GHCI_REG_FAULT_SESSION),
		ghci_read(gdev, GHCI_REG_SESSION_ACTIVE));
}

/*
 * Stops the CP: halt, then reset, so that it makes no more memory
 * accesses.  Returns false when the GPU did not stop: the caller must then
 * keep the memory the GPU may still write.
 */
static bool ghci_cp_stop(struct ghci_device *gdev)
{
	bool stopped = true;
	bool was_running = READ_ONCE(gdev->running);

	if (!was_running && !READ_ONCE(gdev->hw_configured))
		return true;

	ghci_write(gdev, GHCI_REG_IRQ_ENABLE, 0);
	if (was_running &&
	    !(ghci_read(gdev, GHCI_REG_STATUS) & GHCI_STATUS_FAULTED)) {
		ghci_write(gdev, GHCI_REG_CTRL, GHCI_CTRL_HALT);
		if (ghci_wait_reg(gdev, GHCI_REG_STATUS, GHCI_STATUS_HALTED,
				  GHCI_STATUS_HALTED, gdev->halt_wait_ms))
			drm_warn(&gdev->drm, "the CP did not halt; resetting it\n");
	}

	if (ghci_reset(gdev)) {
		stopped = false;
		gdev->reset_failed = true;
	}

	ghci_write(gdev, GHCI_REG_CTRL, 0);
	WRITE_ONCE(gdev->running, false);
	if (stopped) {
		gdev->reset_failed = false;
		WRITE_ONCE(gdev->hw_configured, false);
	}

	return stopped;
}

static void ghci_hw_setup_prot(struct ghci_device *gdev)
{
	if (!ghci_has_prot(gdev) || !gdev->prot_table)
		return;

	memset(gdev->prot_table, 0, gdev->prot_table_bytes);
	wmb();
	WRITE_ONCE(gdev->hw_configured, true);
	ghci_write(gdev, GHCI_REG_PROT_TABLE_HI,
		   upper_32_bits(gdev->prot_table_dma));
	ghci_write(gdev, GHCI_REG_PROT_TABLE_LO,
		   (lower_32_bits(gdev->prot_table_dma) & ~0xFFFu) | 1u);
}

static int ghci_hw_enable_fault_log(struct ghci_device *gdev)
{
	u32 fl[7 + 6];
	u64 comp_off = PAGE_SIZE - 64u;
	dma_addr_t comp_dma = gdev->fault_ring_dma + comp_off;
	__le64 *comp_ptr = (__le64 *)((u8 *)gdev->fault_ring + comp_off);
	u64 seq;
	u64 epoch;
	u64 setup_seq;
	int ret;

	if (!gdev->fault_ring)
		return 0;

	BUILD_BUG_ON(GHCI_FAULT_RING_ENTRIES * sizeof(GhciFaultRecord) >
		     PAGE_SIZE - 64u);

	memset(gdev->fault_ring, 0, PAGE_SIZE);
	gdev->fault_setup_seq = 1;
	gdev->fault_seq = 1;
	wmb();

	fl[0] = GHCI_MAKE_HEADER(GHCI_CMD_FAULT_LOG_SETUP, 7,
				 GHCI_FAULT_LOG_FLAG_ENABLE |
				 GHCI_FAULT_LOG_FLAG_COMP_WRITE);
	fl[1] = lower_32_bits(gdev->fault_ring_dma);
	fl[2] = upper_32_bits(gdev->fault_ring_dma);
	fl[3] = GHCI_FAULT_RING_ENTRIES;
	fl[4] = lower_32_bits(comp_dma);
	fl[5] = upper_32_bits(comp_dma);
	fl[6] = 0;

	mutex_lock(&gdev->ring_lock);
	epoch = atomic64_read(&gdev->reset_epoch);
	seq = gdev->fence_emitted + 1;
	ghci_fence_packet(gdev, &fl[7], seq);
	ret = ghci_ring_emit_locked(gdev, fl, ARRAY_SIZE(fl));
	if (!ret)
		gdev->fence_emitted = seq;
	mutex_unlock(&gdev->ring_lock);
	if (ret)
		return ret;

	ret = ghci_fence_wait_epoch(gdev, seq, epoch,
				    ghci_first_fence_timeout_ms(gdev));
	if (ret)
		return ret;

	dma_rmb();
	setup_seq = le64_to_cpu(READ_ONCE(*comp_ptr));
	if (!setup_seq)
		setup_seq = 1;
	gdev->fault_setup_seq = setup_seq;
	gdev->fault_seq = setup_seq;
	return 0;
}

static int ghci_hw_enable_mmu(struct ghci_device *gdev);

int ghci_hw_reset_and_restart(struct ghci_device *gdev)
{
	bool stopped;
	int ret;

	mutex_lock(&gdev->ring_lock);
	ghci_disp_reset_begin(gdev);
	stopped = ghci_cp_stop(gdev);
	if (!stopped) {
		ghci_set_master(gdev, false);
		mutex_unlock(&gdev->ring_lock);
		ghci_disp_reset_failed(gdev);
		return -EIO;
	}

	/*
	 * Advance reset_epoch under ring_lock before restarting so any
	 * pre-reset waiter wakes and sees the reset instead of mistaking
	 * the monotonic fence writeback for command completion.
	 */
	atomic64_inc(&gdev->reset_epoch);
	ghci_hw_setup_prot(gdev);
	ret = ghci_cp_run(gdev);
	mutex_unlock(&gdev->ring_lock);
	if (ret) {
		ghci_set_master(gdev, false);
		ghci_disp_reset_failed(gdev);
		return ret;
	}

	/* 1.0 reset erratum (§5 l.746): wait for first HOST_FLUSH fence
	 * using VRAM-scaled timeout so protected-VRAM scrub finishes cleanly. */
	{
		u64 f_epoch = 0;
		u64 f_seq = ghci_ring_emit_fence_epoch(gdev, &f_epoch);

		ret = ghci_fence_wait_epoch(gdev, f_seq, f_epoch,
					    ghci_first_fence_timeout_ms(gdev));
	}
	if (ret)
		goto fail_stop;

	if (ghci_has_walker(gdev)) {
		ghci_pt_free_session(gdev, GHCI_SESSION_ALL, true);
		ret = ghci_hw_enable_mmu(gdev);
		if (ret)
			goto fail_stop;
	} else if (ghci_has_prot(gdev)) {
		ret = ghci_hw_enable_fault_log(gdev);
		if (ret)
			goto fail_stop;
	}

	/* CTRL.RESET disables DSQ event rings; restore displays after restart. */
	if (gdev->has_display)
		ghci_disp_restore(gdev, false);

	return 0;

fail_stop:
	/* never leave gdev->running == true if MMU / fault log setup failed. */
	mutex_lock(&gdev->ring_lock);
	ghci_cp_stop(gdev);
	ghci_set_master(gdev, false);
	mutex_unlock(&gdev->ring_lock);
	ghci_disp_reset_failed(gdev);
	return ret;
}

void ghci_hw_close_local_window(struct ghci_device *gdev)
{
	if (!gdev->mem_regs)
		return;

	if (ghci_read(gdev, GHCI_REG_MEM_WINDOW_CTRL) &
	    GHCI_MEM_WINDOW_ENABLE)
		ghci_write(gdev, GHCI_REG_MEM_WINDOW_CTRL, 0);
}

/*
 * Halts the CP for system suspend while preserving ring registers and writing a
 * non-zero IRQ_ENABLE sentinel (with CTRL.IRQ_GLOBAL cleared) so resume can
 * reliably distinguish preserved D0 registers from power-lost hardware.
 * Caller holds reset_lock and ring_lock.
 */
void ghci_hw_pm_halt_cp(struct ghci_device *gdev)
{
	u32 sentinel;

	if (!READ_ONCE(gdev->running)) {
		gdev->pm_saved_irq_en = 0u;
		ghci_set_master(gdev, false);
		return;
	}

	if (ghci_read(gdev, GHCI_REG_STATUS) & GHCI_STATUS_FAULTED)
		goto fallback_reset;

	ghci_write(gdev, GHCI_REG_CTRL, GHCI_CTRL_HALT);
	if (ghci_wait_reg(gdev, GHCI_REG_STATUS, GHCI_STATUS_HALTED,
			  GHCI_STATUS_HALTED, gdev->halt_wait_ms)) {
		drm_warn(&gdev->drm, "CP did not halt for suspend; resetting\n");
		goto fallback_reset;
	}

	sentinel = gdev->irq_mask ? gdev->irq_mask : GHCI_IRQ_FENCE;
	ghci_write(gdev, GHCI_REG_IRQ_ENABLE, sentinel);
	gdev->pm_saved_irq_en = sentinel;
	gdev->pm_saved_ring_lo = lower_32_bits(gdev->ring_dma);
	gdev->pm_saved_ring_hi = upper_32_bits(gdev->ring_dma);

	ghci_set_master(gdev, false);
	WRITE_ONCE(gdev->running, false);
	return;

fallback_reset:
	(void)ghci_cp_stop(gdev);
	ghci_set_master(gdev, false);
	gdev->pm_saved_irq_en = 0u;
}

/*
 * Detects whether hardware registers survived suspend by matching the
 * IRQ_ENABLE and RING_BASE_LO/HI values recorded before stopping the CP.
 */
bool ghci_hw_pm_regs_intact(struct ghci_device *gdev)
{
	if (gdev->pm_saved_irq_en == 0u)
		return false;
	if (ghci_read(gdev, GHCI_REG_MAGIC) != GHCI_MAGIC)
		return false;
	if (ghci_read(gdev, GHCI_REG_STATUS) & GHCI_STATUS_FAULTED)
		return false;
	if (ghci_read(gdev, GHCI_REG_IRQ_ENABLE) != gdev->pm_saved_irq_en)
		return false;
	if (ghci_read(gdev, GHCI_REG_RING_BASE_LO) != gdev->pm_saved_ring_lo)
		return false;
	if (ghci_read(gdev, GHCI_REG_RING_BASE_HI) != gdev->pm_saved_ring_hi)
		return false;
	return true;
}

/* Resumes a halted CP whose register state survived suspend (s2idle / D0). */
int ghci_hw_pm_resume_warm(struct ghci_device *gdev)
{
	u32 ctrl;
	u64 f_epoch;
	u64 f_seq;

	lockdep_assert_held(&gdev->reset_lock);

	mutex_lock(&gdev->ring_lock);
	ghci_irq_enable(gdev);
	ctrl = GHCI_CTRL_RUN | GHCI_CTRL_WDT_EN;
	if (!gdev->polled)
		ctrl |= GHCI_CTRL_IRQ_GLOBAL;
	ghci_set_master(gdev, true);
	wmb();
	ghci_write(gdev, GHCI_REG_CTRL, ctrl);
	WRITE_ONCE(gdev->running, true);
	mutex_unlock(&gdev->ring_lock);

	f_epoch = 0u;
	f_seq = ghci_ring_emit_fence_epoch(gdev, &f_epoch);
	return ghci_fence_wait_epoch(gdev, f_seq, f_epoch,
				     ghci_first_fence_timeout_ms(gdev));
}

/*
 * Performs full hardware re-initialization after power loss (S3 / hibernate):
 * CTRL.RESET, PROT, CPFW + CP restart, capability verification, and MMU/fault
 * log setup. Does not restore displays or replay VMs (handled by ghci_pm.c).
 */
int ghci_hw_pm_resume_cold(struct ghci_device *gdev)
{
	u32 saved_dev_caps;
	u32 saved_ext;
	u32 saved_ext2;
	u64 f_epoch;
	u64 f_seq;
	bool stopped;
	int ret;

	lockdep_assert_held(&gdev->reset_lock);

	if (ghci_read(gdev, GHCI_REG_MAGIC) != GHCI_MAGIC ||
	    ghci_read(gdev, GHCI_REG_VERSION) != gdev->version) {
		drm_err(&gdev->drm, "device identity mismatch on resume\n");
		return -ENODEV;
	}

	saved_dev_caps = ghci_caps_word(gdev, GHCI_CAPS_WORD_DEVICE_CAPS);
	saved_ext = ghci_caps_word(gdev, GHCI_CAPS_WORD_EXT_CAP_FEATURE);
	saved_ext2 = gdev->ext_cap_feature2;

	mutex_lock(&gdev->ring_lock);
	stopped = ghci_cp_stop(gdev);
	if (!stopped) {
		ghci_set_master(gdev, false);
		mutex_unlock(&gdev->ring_lock);
		return -EIO;
	}
	atomic64_inc(&gdev->reset_epoch);
	ghci_hw_setup_prot(gdev);
	ret = ghci_cp_run(gdev);
	mutex_unlock(&gdev->ring_lock);
	if (ret) {
		ghci_set_master(gdev, false);
		return ret;
	}

	f_epoch = 0u;
	f_seq = ghci_ring_emit_fence_epoch(gdev, &f_epoch);
	ret = ghci_fence_wait_epoch(gdev, f_seq, f_epoch,
				    ghci_first_fence_timeout_ms(gdev));
	if (ret)
		goto fail_stop;

	ret = ghci_ring_query_caps(gdev);
	if (ret)
		goto fail_stop;
	if (ghci_caps_word(gdev, GHCI_CAPS_WORD_DEVICE_CAPS) != saved_dev_caps ||
	    ghci_caps_word(gdev, GHCI_CAPS_WORD_EXT_CAP_FEATURE) != saved_ext ||
	    gdev->ext_cap_feature2 != saved_ext2) {
		drm_err(&gdev->drm, "hardware capabilities changed across resume\n");
		ret = -ENODEV;
		goto fail_stop;
	}

	if (ghci_has_walker(gdev)) {
		ghci_pt_free_session(gdev, GHCI_SESSION_ALL, true);
		ret = ghci_hw_enable_mmu(gdev);
		if (ret)
			goto fail_stop;
	} else if (ghci_has_prot(gdev)) {
		ret = ghci_hw_enable_fault_log(gdev);
		if (ret)
			goto fail_stop;
	}

	return 0;

fail_stop:
	mutex_lock(&gdev->ring_lock);
	(void)ghci_cp_stop(gdev);
	ghci_set_master(gdev, false);
	mutex_unlock(&gdev->ring_lock);
	return ret;
}

/*
 * The protection the hardware gives (enum drm_ghci_protection): the GPU
 * MMU, the PROT unit, the system IOMMU, or nothing.
 */
u32 ghci_protection(const struct ghci_device *gdev)
{
	if (ghci_has_walker(gdev))
		return DRM_GHCI_PROTECTION_MMU;

	if (ghci_has_prot(gdev))
		return DRM_GHCI_PROTECTION_PROT;

	if (device_iommu_mapped(gdev->dev))
		return DRM_GHCI_PROTECTION_IOMMU;

	return DRM_GHCI_PROTECTION_NONE;
}

irqreturn_t ghci_irq_handler(int irq, void *arg)
{
	struct ghci_device *gdev = arg;
	u32 status = ghci_read(gdev, GHCI_REG_IRQ_STATUS) & gdev->irq_mask;

	if (!status)
		return IRQ_NONE;

	/* W1C clear IRQ_STATUS BEFORE draining display/event rings so
	 * events arriving during the drain re-assert IRQ_STATUS cleanly.
	 * KMS-1: Read back IRQ_STATUS to flush the posted PCIe W1C write; the
	 * MMIO read completion guarantees prior device DMA writes are visible
	 * and subsequent events trigger a clean 0->1 MSI transition. */
	ghci_write(gdev, GHCI_REG_IRQ_STATUS, status);
	(void)ghci_read(gdev, GHCI_REG_IRQ_STATUS);

	if (status & GHCI_IRQ_FENCE) {
		ghci_fence_process(gdev);
		wake_up_all(&gdev->fence_wq);
	}

	if (status & (GHCI_IRQ_DISPLAY | GHCI_IRQ_FENCE))
		ghci_disp_irq(gdev);

	if (status & (GHCI_IRQ_FAULT | GHCI_IRQ_WATCHDOG)) {
		drm_err_ratelimited(&gdev->drm,
				    "fault: IRQ_STATUS %08x FAULT_INFO %08x\n",
				    status,
				    ghci_read(gdev, GHCI_REG_FAULT_INFO));
		wake_up_all(&gdev->fence_wq);
		ghci_sched_queue_fault(gdev);
	}

	return IRQ_HANDLED;
}

static void ghci_log_caps(struct ghci_device *gdev)
{
	u32 dc = ghci_caps_word(gdev, GHCI_CAPS_WORD_DEVICE_CAPS);
	u32 feat = ghci_caps_word(gdev, GHCI_CAPS_WORD_EXT_CAP_FEATURE);
	static const char * const prot[] = {
		[DRM_GHCI_PROTECTION_NONE] = "none",
		[DRM_GHCI_PROTECTION_IOMMU] = "system IOMMU",
		[DRM_GHCI_PROTECTION_PROT] = "PROT",
		[DRM_GHCI_PROTECTION_MMU] = "GPU MMU",
	};

	drm_info(&gdev->drm,
		 "GHCI %u.%u, %04x:%04x, %u SU x %u lanes, %u MHz, %s%s, %s, DMA %u bits, protection: %s\n",
		 gdev->version >> 16, gdev->version & 0xffff,
		 ghci_caps_word(gdev, GHCI_CAPS_WORD_VENDOR_ID) & 0xffff,
		 ghci_caps_word(gdev, GHCI_CAPS_WORD_DEVICE_ID) & 0xffff,
		 GHCI_DEV_CAP_NUM_SU(dc), GHCI_DEV_CAP_PHYS_LANES(dc),
		 ghci_caps_word(gdev, GHCI_CAPS_WORD_GCLK_HZ) / 1000000,
		 ghci_has_walker(gdev) ? "GPU MMU" : "flat addresses",
		 ghci_is_flat_vram(gdev) ? " + local VRAM" : "",
		 gdev->polled ? "polled" : "interrupt", gdev->dma_bits,
		 prot[ghci_protection(gdev)]);

	drm_dbg_driver(&gdev->drm,
		       "DEVICE_CAPS %08x EXT_CAP_FEATURE %08x EXT_CAP_FEATURE2 %08x\n",
		       dc, feat, gdev->ext_cap_feature2);

	if (ghci_protection(gdev) == DRM_GHCI_PROTECTION_NONE ||
	    ghci_protection(gdev) == DRM_GHCI_PROTECTION_IOMMU) {
		drm_warn(&gdev->drm,
			 "no GPU MMU/PROT isolation: unprivileged SUBMIT requires allow_unsafe_flat=1 or CAP_SYS_ADMIN (host limit %#llx)\n",
			 gdev->host_limit ? gdev->host_limit : DMA_BIT_MASK(gdev->dma_bits));
	}
}

static int ghci_hw_enable_mmu(struct ghci_device *gdev)
{
	u32 qp[5 + 6];
	u32 en[6 + 6];
	u64 seq;
	u64 epoch;
	u32 init_bytes;
	u32 init_align;
	u32 tbl_bytes;
	u32 tbl_align;
	int ret;

	memset(gdev->cp_heap, 0, 64);
	qp[0] = GHCI_MAKE_HEADER(GHCI_CMD_VM_QUERY_PT_MEM, 5, 0);
	qp[1] = lower_32_bits(gdev->cp_heap_dma);
	qp[2] = upper_32_bits(gdev->cp_heap_dma);
	qp[3] = 64;
	qp[4] = 0;

	mutex_lock(&gdev->ring_lock);
	epoch = atomic64_read(&gdev->reset_epoch);
	seq = gdev->fence_emitted + 1;
	ghci_fence_packet(gdev, &qp[5], seq);
	ret = ghci_ring_emit_locked(gdev, qp, ARRAY_SIZE(qp));
	if (!ret)
		gdev->fence_emitted = seq;
	mutex_unlock(&gdev->ring_lock);
	if (ret)
		return ret;

	ret = ghci_fence_wait_epoch(gdev, seq, epoch,
				    ghci_first_fence_timeout_ms(gdev));
	if (ret)
		return ret;

	dma_rmb();
	init_bytes = le32_to_cpu(((__le32 *)gdev->cp_heap)[2]);
	init_align = le32_to_cpu(((__le32 *)gdev->cp_heap)[3]);
	tbl_bytes = le32_to_cpu(((__le32 *)gdev->cp_heap)[4]);
	tbl_align = le32_to_cpu(((__le32 *)gdev->cp_heap)[5]);
	if (init_bytes == 0 || init_bytes > (16u << 20)) {
		drm_err(&gdev->drm, "MMU init_pt_bytes=%u out of range\n",
			init_bytes);
		return -ENOMEM;
	}
	/* record and honor init_pt_align and table_page_align (§11.2). */
	gdev->init_pt_bytes = init_bytes;
	gdev->init_pt_align = max_t(u32, init_align, PAGE_SIZE);
	gdev->table_page_bytes = tbl_bytes ? tbl_bytes : PAGE_SIZE;
	gdev->table_page_align = max_t(u32, tbl_align, PAGE_SIZE);

	if (!gdev->mmu_root_pt_pa) {
		ret = ghci_pt_alloc(gdev, init_bytes, gdev->init_pt_align,
				    &gdev->mmu_root_pt_pa);
		if (ret)
			return ret;
		gdev->mmu_root_pt_bytes = init_bytes;
	}

	en[0] = GHCI_MAKE_HEADER(GHCI_CMD_MMU_ENABLE, 6, 0);
	en[1] = 0;
	en[2] = lower_32_bits(gdev->mmu_root_pt_pa);
	en[3] = upper_32_bits(gdev->mmu_root_pt_pa);
	en[4] = gdev->mmu_root_pt_bytes;
	en[5] = 0;

	mutex_lock(&gdev->ring_lock);
	epoch = atomic64_read(&gdev->reset_epoch);
	seq = gdev->fence_emitted + 1;
	ghci_fence_packet(gdev, &en[6], seq);
	ret = ghci_ring_emit_locked(gdev, en, ARRAY_SIZE(en));
	if (!ret)
		gdev->fence_emitted = seq;
	mutex_unlock(&gdev->ring_lock);
	if (ret)
		return ret;

	ret = ghci_fence_wait_epoch(gdev, seq, epoch,
				    ghci_first_fence_timeout_ms(gdev));
	if (ret)
		return ret;

	return ghci_hw_enable_fault_log(gdev);
}

int ghci_hw_init(struct ghci_device *gdev)
{
	int ret;

	init_waitqueue_head(&gdev->fence_wq);
	spin_lock_init(&gdev->fence_lock);
	INIT_LIST_HEAD(&gdev->pending_fences);
	gdev->fence_context = dma_fence_context_alloc(1);
	atomic64_set(&gdev->reset_epoch, 0);
	atomic64_set(&gdev->force_reset_epoch, -1);

	/* & Initialize VM lists and locks BEFORE any goto fail path
	 * can reach ghci_hw_fini() -> ghci_vm_reap_zombies(). */
	INIT_LIST_HEAD(&gdev->vm_list);
	INIT_LIST_HEAD(&gdev->zombie_vm_list);
	INIT_LIST_HEAD(&gdev->zombie_comp_bufs);
	mutex_init(&gdev->session_lock);
	mutex_init(&gdev->vm_list_lock);
	mutex_init(&gdev->vm_comp_lock);

	mutex_init(&gdev->pt_lock);
	INIT_LIST_HEAD(&gdev->pt_pages);
	mutex_init(&gdev->vram_lock);
	mutex_init(&gdev->vram_clear_lock);

	ret = devm_mutex_init(gdev->drm.dev, &gdev->ring_lock);
	if (ret)
		return ret;

	ret = devm_mutex_init(gdev->drm.dev, &gdev->reset_lock);
	if (ret)
		return ret;

	ret = ghci_identify(gdev);
	if (ret)
		return ret;

	ret = ghci_read_boot_caps(gdev);
	if (ret)
		return ret;

	/*
	 * Initialize the local VRAM allocator for both MMU and flat+VRAM
	 * devices, reserving MEM_FW_VRAM so neither BOs nor page tables touch it.
	 */
	if (gdev->local_size != 0) {
		drm_mm_init(&gdev->vram_mm, gdev->local_base, gdev->local_size);
		gdev->vram_mm_init = true;
		if (gdev->fw_local_size != 0) {
			gdev->fw_vram_node.start = gdev->fw_local_base;
			gdev->fw_vram_node.size = gdev->fw_local_size;
			gdev->fw_vram_node.color = GHCI_VRAM_NODE_FW;
			ret = drm_mm_reserve_node(&gdev->vram_mm,
						  &gdev->fw_vram_node);
			if (ret) {
				drm_err(&gdev->drm,
					"failed to reserve MEM_FW_VRAM %#llx+%#llx (%d)\n",
					gdev->fw_local_base,
					gdev->fw_local_size, ret);
				goto fail;
			}
			gdev->fw_vram_reserved = true;
		}
	}

	ret = ghci_set_dma_mask(gdev);
	if (ret)
		goto fail;

	/* The clock is not known before the capability block: the waits
	 * take their long defaults. */
	ghci_set_waits(gdev);
	ret = ghci_reset(gdev);
	if (ret)
		goto fail;

	ret = ghci_alloc_memory(gdev);
	if (ret)
		goto fail;

	ghci_hw_setup_prot(gdev);
	ret = ghci_cp_run(gdev);
	if (ret)
		goto fail;

	/* One fence must be written before anything else is trusted.
	 * size timeout from MEM_VRAM_SIZE for protected scrub. */
	{
		u64 f_epoch = 0;
		u64 f_seq = ghci_ring_emit_fence_epoch(gdev, &f_epoch);

		ret = ghci_fence_wait_epoch(gdev, f_seq, f_epoch,
					    ghci_first_fence_timeout_ms(gdev));
	}
	if (ret) {
		ghci_hw_log_fault(gdev, "first fence not written");
		goto fail;
	}

	ret = ghci_ring_query_caps(gdev);
	if (ret) {
		ghci_hw_log_fault(gdev, "capability block not written");
		goto fail;
	}
	if (gdev->caps[GHCI_CAPS_WORD_BLOCK_ID] != GHCI_CAPS_MAGIC) {
		drm_err(&gdev->drm,
			"capability block not readable (id %08x, info %08x)\n",
			gdev->caps[GHCI_CAPS_WORD_BLOCK_ID],
			gdev->caps[GHCI_CAPS_WORD_BLOCK_INFO]);
		ret = -EIO;
		goto fail;
	}
	{
		u32 ext_feat = ghci_caps_word(gdev, GHCI_CAP_WORD_EXT_CAP_FEATURE);
		u32 dev_caps = ghci_caps_word(gdev, GHCI_CAPS_WORD_DEVICE_CAPS);
		u32 raw_cap2 = ghci_caps_word(gdev, GHCI_CAPS_WORD_EXT_CAP_FEATURE2);
		u32 va_enc = GHCI_BOOT_CAP_VA_BITS(gdev->boot_caps);
		u32 pa_enc = GHCI_BOOT_CAP_PA_BITS(gdev->boot_caps);

		if ((ext_feat & 0xffu) != ((pa_enc << 4) | va_enc)) {
			drm_err(&gdev->drm,
				"BOOT_CAPS %08x mismatches EXT_CAP_FEATURE %08x\n",
				gdev->boot_caps, ext_feat);
			ret = -ENODEV;
			goto fail;
		}
		gdev->ext_cap_feature2 = ghci_v11_effective_cap2(gdev->version,
								 gdev->boot_caps,
								 dev_caps,
								 raw_cap2);
	}
	if (ghci_has_walker(gdev)) {
		ret = ghci_hw_enable_mmu(gdev);
		if (ret) {
			ghci_hw_log_fault(gdev, "MMU enable failed");
			goto fail;
		}
	} else if (ghci_has_prot(gdev)) {
		ret = ghci_hw_enable_fault_log(gdev);
		if (ret) {
			ghci_hw_log_fault(gdev, "PROT fault log setup failed");
			goto fail;
		}
	}
	if (ghci_has_sessions(gdev)) {
		u32 slim = ghci_caps_word(gdev, GHCI_CAP_WORD_SESSION_LIMITS);
		u32 max_sess = GHCI_CAP_MAX_SESSIONS(slim);

		if (ghci_has_prot(gdev)) {
			u32 pcaps = ghci_caps_word(gdev, GHCI_CAPS_WORD_PROT_CAPS);
			u32 pslots = pcaps & 0xFFu;

			if (pslots > 1u && (!max_sess || pslots - 1u < max_sess))
				max_sess = pslots - 1u;
		}

		gdev->max_client_sessions = max_sess ?
			min_t(u32, GHCI_MAX_CLIENT_SESSIONS, max_sess) :
			GHCI_MAX_CLIENT_SESSIONS;
	}
	gdev->caps_blob.data = gdev->caps;
	gdev->caps_blob.size = gdev->caps_bytes ? gdev->caps_bytes :
			       sizeof(gdev->caps);

	/* The clock is known now. */
	ghci_set_waits(gdev);
	ghci_log_caps(gdev);

	/* Close local window if there is no active boot framebuffer. */
	if (!(gdev->boot_caps & GHCI_BOOT_CAP_BOOT_DISP) ||
	    !(ghci_read(gdev, GHCI_REG_BOOT_DISP_STATUS) & 1u))
		ghci_hw_close_local_window(gdev);

	return 0;

fail:
	ghci_hw_fini(gdev);
	return ret;
}

void ghci_hw_fini(struct ghci_device *gdev)
{
	/* if an earlier reset already failed, never free GPU DMA memory. */
	if (!gdev->reset_failed && ghci_cp_stop(gdev)) {
		ghci_set_master(gdev, false);
		ghci_vm_reap_zombies(gdev);
		ghci_free_memory(gdev);
	} else {
		ghci_set_master(gdev, false);
		/* The GPU may still write the ring and the fence page: they
		 * stay allocated for the life of the system. */
		drm_err(&gdev->drm, "the GPU did not stop; its memory is kept\n");
	}
}
