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
	gdev->wdt_cycles = ghci_read(gdev, GHCI_REG_WDT_CYCLES);
	gdev->halt_wait_ms = ghci_period_ms(gdev, 1);
	gdev->reset_wait_ms = ghci_period_ms(gdev, GHCI_QUIESCE_PERIODS);
}

static int ghci_identify(struct ghci_device *gdev)
{
	u32 magic = ghci_read(gdev, GHCI_REG_MAGIC);

	gdev->version = ghci_read(gdev, GHCI_REG_VERSION);
	if (magic != GHCI_MAGIC_VALUE ||
	    (gdev->version >> 16) != GHCI_VERSION_MAJOR) {
		drm_err(&gdev->drm, "not GHCI 1.0 (magic %08x, version %08x)\n",
			magic, gdev->version);
		return -ENODEV;
	}

	return 0;
}

/*
 * BOOT_CAPS, the extended capability list (ghci.md 4) and the MEM
 * registers (ghci.md 11.3).  The list is walked with bounds: a broken
 * list ends the walk, it does not loop.
 */
static int ghci_read_boot_caps(struct ghci_device *gdev)
{
	gdev->boot_caps = ghci_read(gdev, GHCI_REG_BOOT_CAPS);
	if (!(gdev->boot_caps & GHCI_BOOT_CAP_CP)) {
		drm_info(&gdev->drm,
			 "no command processor (BOOT_CAPS %08x); not driven\n",
			 gdev->boot_caps);
		return -ENODEV;
	}

	if (gdev->boot_caps & GHCI_BOOT_CAP_MEM) {
		gdev->mem_regs = GHCI_REG_MEM_VRAM_BASE_LO;
		gdev->local_base = ((u64)ghci_read(gdev, GHCI_REG_MEM_VRAM_BASE_HI) << 32) |
				   ghci_read(gdev, GHCI_REG_MEM_VRAM_BASE_LO);
		gdev->local_size = ((u64)ghci_read(gdev, GHCI_REG_MEM_VRAM_SIZE_HI) << 32) |
				   ghci_read(gdev, GHCI_REG_MEM_VRAM_SIZE_LO);
		gdev->host_limit = ((u64)ghci_read(gdev, GHCI_REG_MEM_HOST_LIMIT_HI) << 32) |
				   ghci_read(gdev, GHCI_REG_MEM_HOST_LIMIT_LO);
	}
	if (gdev->boot_caps & GHCI_BOOT_CAP_PROT)
		gdev->prot_regs = GHCI_REG_PROT_CAPS;

	if (ghci_has_walker(gdev) && ghci_has_prot(gdev)) {
		drm_err(&gdev->drm,
			"invalid BOOT_CAPS %08x: CAP_MMU and CAP_PROT both set\n",
			gdev->boot_caps);
		return -ENODEV;
	}
	if (gdev->local_size != 0 && !ghci_has_walker(gdev)) {
		drm_err(&gdev->drm,
			"invalid BOOT_CAPS %08x: local VRAM present without CAP_MMU\n",
			gdev->boot_caps);
		return -ENODEV;
	}
	{
		u32 va_enc = GHCI_BOOT_CAP_VA_BITS(gdev->boot_caps);
		u32 pa_enc = GHCI_BOOT_CAP_PA_BITS(gdev->boot_caps);

		if (va_enc == 1u || (va_enc >= 3u && va_enc <= 9u) || va_enc > 10u ||
		    (pa_enc >= 1u && pa_enc <= 7u) || pa_enc > 8u) {
			drm_err(&gdev->drm,
				"unsupported BOOT_CAPS %08x address widths\n",
				gdev->boot_caps);
			return -ENODEV;
		}
	}

	return 0;
}

/*
 * The DMA mask: the GPU's physical address width (BOOT_CAPS PA_BITS) and,
 * when MEM gives one, HOST_LIMIT, which a 32-bit PCIe window (the KC705's
 * is 2 GiB) sets lower.
 */
static int ghci_set_dma_mask(struct ghci_device *gdev)
{
	unsigned int bits = 40 + GHCI_BOOT_CAP_PA_BITS(gdev->boot_caps);
	int ret;

	if (gdev->host_limit)
		bits = min_t(unsigned int, bits, fls64(gdev->host_limit - 1));

	gdev->dma_bits = bits;

	ret = dma_set_mask(&gdev->pdev->dev, DMA_BIT_MASK(bits));
	if (ret)
		return ret;

	ret = dma_set_coherent_mask(&gdev->pdev->dev,
				    DMA_BIT_MASK(min(bits, 32u)));
	if (ret)
		return ret;

	/* One buffer object is one run of bus addresses where the system
	 * IOMMU can make it so. */
	dma_set_max_seg_size(&gdev->pdev->dev, UINT_MAX);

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
	struct device *dev = &gdev->pdev->dev;

	ghci_pt_free_all(gdev);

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
		dma_free_coherent(dev, GHCI_CAPS_MAX_BUF_BYTES, gdev->caps_buf,
				  gdev->caps_dma);
	}

	if (gdev->fence) {
		dma_free_coherent(dev, PAGE_SIZE, gdev->fence, gdev->fence_dma);
	}

	if (gdev->ring) {
		dma_free_coherent(dev, gdev->ring_bytes, gdev->ring,
				  gdev->ring_dma);
	}

	gdev->fault_ring = NULL;
	gdev->vm_comp_buf = NULL;
	gdev->cp_heap = NULL;
	gdev->caps_buf = NULL;
	gdev->fence = NULL;
	gdev->ring = NULL;
}

static int ghci_alloc_memory(struct ghci_device *gdev)
{
	struct device *dev = &gdev->pdev->dev;

	gdev->ring = dma_alloc_coherent(dev, gdev->ring_bytes, &gdev->ring_dma,
					GFP_KERNEL);

	gdev->fence = dma_alloc_coherent(dev, PAGE_SIZE, &gdev->fence_dma,
					 GFP_KERNEL);

	gdev->caps_buf = dma_alloc_coherent(dev, GHCI_CAPS_MAX_BUF_BYTES,
					    &gdev->caps_dma, GFP_KERNEL);

	if (ghci_has_walker(gdev)) {
		gdev->cp_heap = dma_alloc_coherent(dev, GHCI_CP_HEAP_BYTES,
						   &gdev->cp_heap_dma,
						   GFP_KERNEL);
		gdev->vm_comp_buf = dma_alloc_coherent(dev, PAGE_SIZE,
						       &gdev->vm_comp_dma,
						       GFP_KERNEL);
		gdev->fault_ring = dma_alloc_coherent(dev, PAGE_SIZE,
						      &gdev->fault_ring_dma,
						      GFP_KERNEL);
	}

	if (!gdev->ring || !gdev->fence || !gdev->caps_buf ||
	    (ghci_has_walker(gdev) && (!gdev->cp_heap || !gdev->vm_comp_buf ||
				       !gdev->fault_ring))) {
		ghci_free_memory(gdev);
		return -ENOMEM;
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
 * Sets the ring and CP_HEAP while the CP is idle, then runs it
 * (Appendix A steps 4 to 6).
 */
static void ghci_cp_run(struct ghci_device *gdev)
{
	u32 ctrl = GHCI_CTRL_RUN | GHCI_CTRL_WDT_EN;

	gdev->ring_dwords = gdev->ring_bytes / 4;
	gdev->wptr = 0;
	gdev->active_session = 0;
	gdev->fence_emitted = 0;
	WRITE_ONCE(*gdev->fence, cpu_to_le64(0));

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
	 * (ghci.md 15.2). */
	pci_set_master(gdev->pdev);
	wmb();
	ghci_write(gdev, GHCI_REG_CTRL, ctrl);
	WRITE_ONCE(gdev->running, true);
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

	if (!READ_ONCE(gdev->running))
		return true;

	ghci_write(gdev, GHCI_REG_IRQ_ENABLE, 0);
	ghci_write(gdev, GHCI_REG_CTRL, GHCI_CTRL_HALT);
	if (ghci_wait_reg(gdev, GHCI_REG_STATUS, GHCI_STATUS_HALTED,
			  GHCI_STATUS_HALTED, gdev->halt_wait_ms))
		drm_warn(&gdev->drm, "the CP did not halt; resetting it\n");

	if (ghci_reset(gdev))
		stopped = false;

	ghci_write(gdev, GHCI_REG_CTRL, 0);
	pci_clear_master(gdev->pdev);
	WRITE_ONCE(gdev->running, false);

	return stopped;
}

static int ghci_hw_enable_mmu(struct ghci_device *gdev);

int ghci_hw_reset_and_restart(struct ghci_device *gdev)
{
	bool stopped;

	mutex_lock(&gdev->ring_lock);
	stopped = ghci_cp_stop(gdev);
	if (!stopped) {
		mutex_unlock(&gdev->ring_lock);
		return -EIO;
	}

	ghci_cp_run(gdev);
	mutex_unlock(&gdev->ring_lock);

	if (ghci_has_walker(gdev)) {
		int ret;

		ghci_pt_free_session(gdev, GHCI_SESSION_ALL, true);
		ret = ghci_hw_enable_mmu(gdev);
		if (ret)
			return ret;
	}

	return 0;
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
 * The protection the hardware gives (enum drm_ghci_protection): the GPU
 * MMU, the PROT unit, the system IOMMU, or nothing.
 */
u32 ghci_protection(const struct ghci_device *gdev)
{
	if (ghci_has_walker(gdev))
		return DRM_GHCI_PROTECTION_MMU;

	if (device_iommu_mapped(&gdev->pdev->dev))
		return DRM_GHCI_PROTECTION_IOMMU;

	return DRM_GHCI_PROTECTION_NONE;
}

irqreturn_t ghci_irq_handler(int irq, void *arg)
{
	struct ghci_device *gdev = arg;
	u32 status = ghci_read(gdev, GHCI_REG_IRQ_STATUS) & gdev->irq_mask;

	if (!status)
		return IRQ_NONE;

	if (status & GHCI_IRQ_DISPLAY)
		ghci_disp_irq(gdev);

	ghci_write(gdev, GHCI_REG_IRQ_STATUS, status);

	if (status & GHCI_IRQ_FENCE) {
		ghci_fence_process(gdev);
		wake_up_all(&gdev->fence_wq);
	}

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
		 "GHCI %u.%u, %04x:%04x, %u SU x %u lanes, %u MHz, %s, %s, DMA %u bits, protection: %s\n",
		 gdev->version >> 16, gdev->version & 0xffff,
		 ghci_caps_word(gdev, GHCI_CAPS_WORD_VENDOR_ID) & 0xffff,
		 ghci_caps_word(gdev, GHCI_CAPS_WORD_DEVICE_ID) & 0xffff,
		 GHCI_DEV_CAP_NUM_SU(dc), GHCI_DEV_CAP_PHYS_LANES(dc),
		 ghci_caps_word(gdev, GHCI_CAPS_WORD_GCLK_HZ) / 1000000,
		 ghci_has_walker(gdev) ? "GPU MMU" : "flat addresses",
		 gdev->polled ? "polled" : "interrupt", gdev->dma_bits,
		 prot[ghci_protection(gdev)]);

	drm_dbg_driver(&gdev->drm, "DEVICE_CAPS %08x EXT_CAP_FEATURE %08x\n",
		       dc, feat);

	if (ghci_protection(gdev) == DRM_GHCI_PROTECTION_NONE) {
		drm_warn(&gdev->drm,
			 "neither a GPU MMU nor a system IOMMU: a client of the GPU can reach all host memory below %#llx\n",
			 gdev->host_limit ? gdev->host_limit : DMA_BIT_MASK(gdev->dma_bits));
	}
}

static int ghci_hw_enable_mmu(struct ghci_device *gdev)
{
	u32 qp[5 + 6];
	u32 en[6 + 6];
	u64 seq;
	u32 init_bytes;
	u32 tbl_bytes;
	int ret;

	memset(gdev->cp_heap, 0, 64);
	qp[0] = GHCI_MAKE_HEADER(GHCI_CMD_VM_QUERY_PT_MEM, 5, 0);
	qp[1] = lower_32_bits(gdev->cp_heap_dma);
	qp[2] = upper_32_bits(gdev->cp_heap_dma);
	qp[3] = 64;
	qp[4] = 0;

	mutex_lock(&gdev->ring_lock);
	seq = gdev->fence_emitted + 1;
	ghci_fence_packet(gdev, &qp[5], seq);
	ret = ghci_ring_emit_locked(gdev, qp, ARRAY_SIZE(qp));
	if (!ret)
		gdev->fence_emitted = seq;
	mutex_unlock(&gdev->ring_lock);
	if (ret)
		return ret;

	ret = ghci_fence_wait(gdev, seq, 1000);
	if (ret)
		return ret;

	init_bytes = le32_to_cpu(((__le32 *)gdev->cp_heap)[2]);
	tbl_bytes = le32_to_cpu(((__le32 *)gdev->cp_heap)[4]);
	if (init_bytes == 0 || init_bytes > GHCI_CP_HEAP_BYTES) {
		drm_err(&gdev->drm, "MMU init_pt_bytes=%u out of range (heap=%u)\n",
			init_bytes, GHCI_CP_HEAP_BYTES);
		return -ENOMEM;
	}
	gdev->init_pt_bytes = init_bytes;
	gdev->table_page_bytes = tbl_bytes ? tbl_bytes : PAGE_SIZE;

	if (!gdev->mmu_root_pt_pa) {
		ret = ghci_pt_alloc(gdev, init_bytes, PAGE_SIZE,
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
	seq = gdev->fence_emitted + 1;
	ghci_fence_packet(gdev, &en[6], seq);
	ret = ghci_ring_emit_locked(gdev, en, ARRAY_SIZE(en));
	if (!ret)
		gdev->fence_emitted = seq;
	mutex_unlock(&gdev->ring_lock);
	if (ret)
		return ret;

	ret = ghci_fence_wait(gdev, seq, 1000);
	if (ret || !gdev->fault_ring)
		return ret;

	memset(gdev->fault_ring, 0, PAGE_SIZE);
	gdev->fault_seq = 1;
	wmb();

	{
		u32 fl[7 + 6];

		fl[0] = GHCI_MAKE_HEADER(GHCI_CMD_FAULT_LOG_SETUP, 7,
					 GHCI_FAULT_LOG_FLAG_ENABLE);
		fl[1] = lower_32_bits(gdev->fault_ring_dma);
		fl[2] = upper_32_bits(gdev->fault_ring_dma);
		fl[3] = GHCI_FAULT_RING_ENTRIES;
		fl[4] = 0;
		fl[5] = 0;
		fl[6] = 0;

		mutex_lock(&gdev->ring_lock);
		seq = gdev->fence_emitted + 1;
		ghci_fence_packet(gdev, &fl[7], seq);
		ret = ghci_ring_emit_locked(gdev, fl, ARRAY_SIZE(fl));
		if (!ret)
			gdev->fence_emitted = seq;
		mutex_unlock(&gdev->ring_lock);
		if (ret)
			return ret;

		return ghci_fence_wait(gdev, seq, 1000);
	}
}

int ghci_hw_init(struct ghci_device *gdev)
{
	int ret;

	init_waitqueue_head(&gdev->fence_wq);
	spin_lock_init(&gdev->fence_lock);
	INIT_LIST_HEAD(&gdev->pending_fences);
	gdev->fence_context = dma_fence_context_alloc(1);

	mutex_init(&gdev->pt_lock);
	INIT_LIST_HEAD(&gdev->pt_pages);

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

	if (ghci_has_walker(gdev) && gdev->local_size != 0) {
		u64 mm_base = gdev->local_base;
		u64 mm_size = gdev->local_size;

		if (gdev->mem_regs) {
			u64 fw_base = ((u64)ghci_read(gdev, GHCI_REG_MEM_FW_VRAM_BASE_HI) << 32) |
				      ghci_read(gdev, GHCI_REG_MEM_FW_VRAM_BASE_LO);
			u64 fw_size = ((u64)ghci_read(gdev, GHCI_REG_MEM_FW_VRAM_SIZE_HI) << 32) |
				      ghci_read(gdev, GHCI_REG_MEM_FW_VRAM_SIZE_LO);
			u64 mm_end = mm_base + mm_size;
			u64 fw_end = fw_base + fw_size;

			if (fw_size != 0 && fw_end > mm_base && fw_base < mm_end) {
				u64 pre = (fw_base > mm_base) ? (fw_base - mm_base) : 0;
				u64 post = (mm_end > fw_end) ? (mm_end - fw_end) : 0;

				if (post > pre) {
					mm_base = fw_end;
					mm_size = post;
				} else {
					mm_size = pre;
				}
			}
		}
		if (mm_size != 0) {
			drm_mm_init(&gdev->vram_pt_mm, mm_base, mm_size);
			gdev->vram_pt_mm_init = true;
		}
	}

	ret = ghci_set_dma_mask(gdev);
	if (ret)
		return ret;

	/* The clock is not known before the capability block: the waits
	 * take their long defaults. */
	ghci_set_waits(gdev);
	ret = ghci_reset(gdev);
	if (ret)
		return ret;

	ret = ghci_alloc_memory(gdev);
	if (ret)
		return ret;

	ghci_cp_run(gdev);

	/* One fence must be written before anything else is trusted. */
	ret = ghci_fence_wait(gdev, ghci_ring_emit_fence(gdev),
			      GHCI_FIRST_FENCE_MS);
	if (ret) {
		ghci_hw_log_fault(gdev, "first fence not written");
		goto fail;
	}

	ret = ghci_ring_query_caps(gdev);
	if (ret) {
		ghci_hw_log_fault(gdev, "capability block not written");
		goto fail;
	}
	if (ghci_has_walker(gdev)) {
		ret = ghci_hw_enable_mmu(gdev);
		if (ret) {
			ghci_hw_log_fault(gdev, "MMU enable failed");
			goto fail;
		}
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
		u32 va_enc = GHCI_BOOT_CAP_VA_BITS(gdev->boot_caps);
		u32 pa_enc = GHCI_BOOT_CAP_PA_BITS(gdev->boot_caps);

		if ((ext_feat & 0xffu) != ((pa_enc << 4) | va_enc)) {
			drm_err(&gdev->drm,
				"BOOT_CAPS %08x mismatches EXT_CAP_FEATURE %08x\n",
				gdev->boot_caps, ext_feat);
			ret = -ENODEV;
			goto fail;
		}
	}
	if (ghci_has_walker(gdev)) {
		u32 slim = ghci_caps_word(gdev, GHCI_CAP_WORD_SESSION_LIMITS);
		u32 max_sess = GHCI_CAP_MAX_SESSIONS(slim);

		gdev->max_client_sessions = max_sess ?
			min_t(u32, GHCI_MAX_CLIENT_SESSIONS, max_sess) :
			GHCI_MAX_CLIENT_SESSIONS;
	}
	gdev->caps_blob.data = gdev->caps;
	gdev->caps_blob.size = sizeof(gdev->caps);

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
	if (ghci_cp_stop(gdev)) {
		ghci_free_memory(gdev);
	} else {
		/* The GPU may still write the ring and the fence page: they
		 * stay allocated for the life of the system. */
		drm_err(&gdev->drm, "the GPU did not stop; its memory is kept\n");
	}
}
