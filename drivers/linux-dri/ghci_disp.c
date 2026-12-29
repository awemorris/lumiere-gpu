// SPDX-License-Identifier: Zlib
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_disp.c: device-wide display coordination across all display
 * controllers: bring-up, teardown, interrupt dispatch, polled-mode liveness,
 * and post-reset / suspend / failure transitions.
 */

#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/slab.h>

#include <drm/drm_managed.h>
#include <drm/drm_print.h>

#include "ghci_drv.h"

/* Maximum consecutive failed restores before giving up display restoration. */
#define GHCI_DISP_MAX_RESTORE_FAILS	3u
/* Maximum fixed-mode buffer size (header + up to 255 descriptors = 16 KiB). */
#define GHCI_DISP_MAX_FIXED_MODES	255u

/* Reads and validates the fixed mode table for a display without arbitrary pclk. */
static int ghci_disp_query_fixed_modes(struct ghci_device *gdev,
				       struct ghci_dc *dc, u32 pclk_info)
{
	struct ghci_dc_cmd cmd;
	GhciDisplayModesHeader *hdr;
	const GhciDisplayModeDesc *src;
	GhciDisplayModeDesc *dst;
	void *buf;
	dma_addr_t buf_pa;
	size_t buf_bytes;
	enum ghci_res res;
	u32 fixed_cnt;
	u32 returned;
	u32 valid;
	u32 k;
	u64 end;

	if (pclk_info & GHCI_DISP_INFO_ARBITRARY_PCLK)
		return 0;

	fixed_cnt = GHCI_DISP_INFO_FIXED_MODE_COUNT(pclk_info);
	if (fixed_cnt == 0u)
		fixed_cnt = 1u;
	if (fixed_cnt > GHCI_DISP_MAX_FIXED_MODES)
		fixed_cnt = GHCI_DISP_MAX_FIXED_MODES;

	buf_bytes = sizeof(GhciDisplayModesHeader) +
		    (size_t)fixed_cnt * sizeof(GhciDisplayModeDesc);
	buf = dma_alloc_coherent(gdev->dev, buf_bytes, &buf_pa, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	if (check_add_overflow((u64)buf_pa, (u64)buf_bytes, &end) ||
	    (gdev->host_limit && end > gdev->host_limit) ||
	    (gdev->local_size && (u64)buf_pa < gdev->local_base + gdev->local_size &&
	     end > gdev->local_base)) {
		dma_free_coherent(gdev->dev, buf_bytes, buf, buf_pa);
		return -ERANGE;
	}

	memset(buf, 0, buf_bytes);
	dma_wmb();

	memset(&cmd, 0, sizeof(cmd));
	cmd.op = GHCI_CMD_DISP_QUERY_MODES;
	cmd.ext_pa = buf_pa;
	cmd.arg[0] = fixed_cnt;

	mutex_lock(&dc->ctrl_mutex);
	res = ghci_dc_ctrl_run(dc, GHCI_SLOT_CTRL, &cmd);
	mutex_unlock(&dc->ctrl_mutex);

	if (res == GHCI_RES_GONE) {
		drm_err(&gdev->drm,
			"display %u: fixed mode query did not complete; keeping DMA buffer\n",
			dc->id);
		return -EIO;
	}

	if (res != GHCI_RES_OK) {
		dma_free_coherent(gdev->dev, buf_bytes, buf, buf_pa);
		return -EIO;
	}

	dma_rmb();
	hdr = (GhciDisplayModesHeader *)buf;
	returned = min_t(u32, le32_to_cpu(hdr->returned_modes), fixed_cnt);
	src = (const GhciDisplayModeDesc *)((const u8 *)buf +
					    sizeof(GhciDisplayModesHeader));

	if (returned > 0u) {
		dst = drmm_kcalloc(&gdev->drm, returned, sizeof(*dst),
				   GFP_KERNEL);
		if (!dst) {
			dma_free_coherent(gdev->dev, buf_bytes, buf, buf_pa);
			return -ENOMEM;
		}

		valid = 0u;
		for (k = 0; k < returned; k++) {
			if (ghci_mode_desc_ok(&src[k]))
				dst[valid++] = src[k];
		}

		if (valid > 0u) {
			dc->fixed = dst;
			dc->num_fixed = valid;
		} else {
			drmm_kfree(&gdev->drm, dst);
		}
	}

	dma_free_coherent(gdev->dev, buf_bytes, buf, buf_pa);
	return 0;
}

/* Drains deferred scanout reference frees during final DRM device teardown. */
static void ghci_disp_release_action(struct drm_device *dev, void *res)
{
	struct ghci_device *gdev;

	(void)res;
	gdev = to_ghci(dev);
	flush_work(&gdev->scan_free_work);
}

/* Initializes display controllers when CAP_DISP is advertised. */
int ghci_disp_init(struct ghci_device *gdev)
{
	u32 dev_caps;
	u32 pclk_info;
	u32 count;
	u32 i;
	int ret;

	spin_lock_init(&gdev->dsq_use.lock);
	gdev->dsq_use.epoch = atomic64_read(&gdev->reset_epoch);
	gdev->dsq_use.ctrl = 0;
	gdev->dsq_use.prim = 0;
	gdev->dsq_use.curs = 0;
	init_llist_head(&gdev->scan_free);
	INIT_WORK(&gdev->scan_free_work, ghci_scan_free_work_fn);

	gdev->has_display = false;
	gdev->disp_fini_done = false;
	gdev->display_count = 0;
	gdev->dcs = NULL;
	gdev->disp_restore_fails = 0;

	/*
	 * Register before drmm_mode_config_init() so LIFO cleanup flushes
	 * scan_free_work after plane states drop their final scan_ref.
	 */
	ret = drmm_add_action_or_reset(&gdev->drm, ghci_disp_release_action,
				       NULL);
	if (ret)
		return ret;

	dev_caps = ghci_caps_word(gdev, GHCI_CAP_WORD_DEVICE_CAPS);
	if (!(dev_caps & GHCI_DEV_CAP_DISP))
		return 0;

	pclk_info = ghci_caps_word(gdev, GHCI_CAP_WORD_DISP_PCLK_INFO);
	count = GHCI_DISP_INFO_DISPLAY_COUNT(pclk_info);
	if (count == 0u)
		count = 1u;
	if (count > GHCI_DISP_MAX_DISPLAYS)
		count = GHCI_DISP_MAX_DISPLAYS;

	/* Tie dcs array lifetime to drm_device so late DRM/I2C readers stay safe. */
	gdev->dcs = drmm_kcalloc(&gdev->drm, count, sizeof(*gdev->dcs),
				 GFP_KERNEL);
	if (!gdev->dcs) {
		drm_warn(&gdev->drm,
			 "failed to allocate display state; continuing render-only\n");
		return 0;
	}

	for (i = 0; i < count; i++) {
		ret = ghci_dc_init(gdev, &gdev->dcs[i], i);
		if (ret) {
			drm_warn(&gdev->drm,
				 "display %u init failed (%d); continuing render-only\n",
				 i, ret);
			gdev->display_count = i;
			ghci_disp_fini(gdev);
			return 0;
		}
	}

	gdev->display_count = count;
	WRITE_ONCE(gdev->has_display, true);
	ghci_hw_update_irq_mask(gdev);

	/* Enable event rings and capture initial display state for each DC. */
	for (i = 0; i < count; i++) {
		struct ghci_dc *dc;
		GhciDisplayState st;
		enum ghci_res res;
		int qret;

		dc = &gdev->dcs[i];
		mutex_lock(&dc->ctrl_mutex);
		res = ghci_dc_event_setup(dc, GHCI_SLOT_CTRL, true);
		mutex_unlock(&dc->ctrl_mutex);
		if (res != GHCI_RES_OK) {
			drm_warn(&gdev->drm,
				 "display %u event ring setup failed; continuing render-only\n",
				 i);
			ghci_disp_fini(gdev);
			return 0;
		}

		qret = ghci_dc_query_state(dc, &st, GHCI_WHY_BASE);
		if (qret) {
			drm_warn(&gdev->drm,
				 "display %u initial state query failed (%d); continuing render-only\n",
				 i, qret);
			ghci_disp_fini(gdev);
			return 0;
		}

		qret = ghci_disp_query_fixed_modes(gdev, dc, pclk_info);
		if (qret) {
			drm_warn(&gdev->drm,
				 "display %u fixed mode query failed (%d); continuing render-only\n",
				 i, qret);
			ghci_disp_fini(gdev);
			return 0;
		}
	}

	drm_info(&gdev->drm,
		 "GHCI DSQ display ready: %u display controller(s), arbitrary_pclk=%u, tmds_scramble=%u\n",
		 gdev->display_count,
		 !!(pclk_info & GHCI_DISP_INFO_ARBITRARY_PCLK),
		 !!(pclk_info & GHCI_DISP_INFO_TMDS_SCRAMBLE));
	return 0;
}

/*
 * Disables event rings, synchronizes IRQs/timers/works, and frees DMA pages
 * for proven-idle controllers. The dcs array itself stays alive with the
 * drm_device via drmm. Safe to call more than once (shutdown then remove).
 */
void ghci_disp_fini(struct ghci_device *gdev)
{
	u32 i;

	if (!gdev->dcs || READ_ONCE(gdev->disp_fini_done)) {
		flush_work(&gdev->scan_free_work);
		return;
	}

	if (READ_ONCE(gdev->running) && READ_ONCE(gdev->has_display)) {
		for (i = 0; i < gdev->display_count; i++) {
			struct ghci_dc *dc;
			unsigned long flags;
			bool need_darken;

			dc = &gdev->dcs[i];
			spin_lock_irqsave(&dc->lock, flags);
			need_darken = dc->o.taken_over &&
				      dc->o.hw != GHCI_HW_CLEAR &&
				      !dc->o.wedged &&
				      dc->o.life == GHCI_LIFE_RUN;
			spin_unlock_irqrestore(&dc->lock, flags);
			if (need_darken)
				(void)ghci_dc_disable(dc);

			mutex_lock(&dc->ctrl_mutex);
			(void)ghci_dc_event_setup(dc, GHCI_SLOT_CTRL, false);
			mutex_unlock(&dc->ctrl_mutex);
		}
	}

	/*
	 * Serialize teardown state transition with GPU reset/restore under
	 * reset_lock so a concurrent recovery cannot re-enable displays or
	 * event rings after has_display becomes false.
	 */
	mutex_lock(&gdev->reset_lock);
	if (gdev->disp_fini_done) {
		mutex_unlock(&gdev->reset_lock);
		flush_work(&gdev->scan_free_work);
		return;
	}

	WRITE_ONCE(gdev->has_display, false);

	if (READ_ONCE(gdev->running)) {
		for (i = 0; i < gdev->display_count; i++) {
			struct ghci_dc *dc;
			unsigned long flags;
			bool need_ev_off;

			dc = &gdev->dcs[i];
			spin_lock_irqsave(&dc->lock, flags);
			need_ev_off = dc->ev_base != 0u &&
				      dc->o.life == GHCI_LIFE_RUN &&
				      !dc->o.wedged &&
				      dc->slot[GHCI_SLOT_RESTORE].st ==
					GHCI_SLOT_FREE;
			spin_unlock_irqrestore(&dc->lock, flags);
			if (need_ev_off)
				(void)ghci_dc_event_setup(dc, GHCI_SLOT_RESTORE,
							  false);
		}
	}

	for (i = 0; i < gdev->display_count; i++)
		ghci_dc_stop(&gdev->dcs[i]);

	if (READ_ONCE(gdev->running))
		ghci_hw_update_irq_mask(gdev);

	ghci_sched_sync_poll(gdev);
	WRITE_ONCE(gdev->disp_fini_done, true);
	mutex_unlock(&gdev->reset_lock);

	if (!gdev->polled && gdev->irq > 0)
		synchronize_irq(gdev->irq);

	for (i = 0; i < gdev->display_count; i++)
		ghci_dc_fini(&gdev->dcs[i]);

	flush_work(&gdev->scan_free_work);
}

/* Processes display events, flip records, and Control completions for all DCs. */
void ghci_disp_irq(struct ghci_device *gdev)
{
	u32 i;

	if (!READ_ONCE(gdev->has_display) || !gdev->dcs)
		return;

	for (i = 0; i < gdev->display_count; i++)
		ghci_dc_process(&gdev->dcs[i]);
}

/* Reports whether polled mode must keep running for active display work. */
bool ghci_disp_needs_poll(struct ghci_device *gdev)
{
	u32 i;

	if (!READ_ONCE(gdev->has_display) || !gdev->dcs)
		return false;

	for (i = 0; i < gdev->display_count; i++) {
		struct ghci_dc *dc;
		unsigned long flags;
		bool need;

		dc = &gdev->dcs[i];
		need = false;

		spin_lock_irqsave(&dc->lock, flags);
		if (!dc->o.wedged && dc->o.life == GHCI_LIFE_RUN) {
			if ((dc->o.taken_over && dc->o.hw == GHCI_HW_ON) ||
			    dc->o.pl[GHCI_PL_PRIM].st != GHCI_PL_IDLE ||
			    dc->o.pl[GHCI_PL_CURS].st != GHCI_PL_IDLE ||
			    dc->o.pos_inflight ||
			    dc->slot[0].st == GHCI_SLOT_BUSY ||
			    dc->slot[1].st == GHCI_SLOT_BUSY)
				need = true;
		}
		spin_unlock_irqrestore(&dc->lock, flags);

		if (need)
			return true;
	}

	return false;
}

/* Drains events/records and closes every display gate before CTRL.RESET. */
void ghci_disp_reset_begin(struct ghci_device *gdev)
{
	u32 i;

	lockdep_assert_held(&gdev->ring_lock);

	if (!READ_ONCE(gdev->has_display) || !gdev->dcs)
		return;

	for (i = 0; i < gdev->display_count; i++)
		ghci_dc_reset_begin(&gdev->dcs[i]);
}

/* Restores all display controllers after CTRL.RESET completes. */
void ghci_disp_restore(struct ghci_device *gdev, bool state_lost)
{
	u32 i;
	u32 j;
	bool exited;

	lockdep_assert_held(&gdev->reset_lock);

	if (!READ_ONCE(gdev->has_display) || !gdev->dcs)
		return;

	mutex_lock(&gdev->ring_lock);
	ghci_dsq_reset(gdev, atomic64_read(&gdev->reset_epoch));
	mutex_unlock(&gdev->ring_lock);

	if (gdev->disp_restore_fails >= GHCI_DISP_MAX_RESTORE_FAILS) {
		drm_err(&gdev->drm,
			"display restore failed %u times; keeping displays wedged\n",
			gdev->disp_restore_fails);
		for (i = 0; i < gdev->display_count; i++) {
			struct ghci_dc *dc;
			unsigned long flags;

			dc = &gdev->dcs[i];
			ghci_dc_mark(dc, GHCI_MARK_WEDGE, 0u);
			spin_lock_irqsave(&dc->lock, flags);
			dc->o.heal_at = 0u;
			spin_unlock_irqrestore(&dc->lock, flags);
			ghci_dc_settle(dc);
		}
		return;
	}

	for (i = 0; i < gdev->display_count; i++)
		ghci_dc_restore_begin(&gdev->dcs[i]);

	exited = false;
	for (i = 0; i < gdev->display_count; i++) {
		if (!ghci_dc_restore_one(&gdev->dcs[i], state_lost)) {
			unsigned long flags;

			exited = true;
			gdev->disp_restore_fails++;
			spin_lock_irqsave(&gdev->dcs[i].lock, flags);
			gdev->dcs[i].stats.restore_exits++;
			spin_unlock_irqrestore(&gdev->dcs[i].lock, flags);

			for (j = i; j < gdev->display_count; j++)
				ghci_dc_mark(&gdev->dcs[j], GHCI_MARK_WEDGE, 0u);
			break;
		}
	}

	if (!exited)
		gdev->disp_restore_fails = 0u;

	for (i = 0; i < gdev->display_count; i++)
		ghci_dc_settle(&gdev->dcs[i]);
}

/* Marks all displays DEAD when a device reset fails to complete. */
void ghci_disp_reset_failed(struct ghci_device *gdev)
{
	u32 i;

	lockdep_assert_held(&gdev->reset_lock);

	if (!READ_ONCE(gdev->has_display) || !gdev->dcs)
		return;

	for (i = 0; i < gdev->display_count; i++)
		ghci_dc_mark(&gdev->dcs[i], GHCI_MARK_DEAD, 0u);
}

/* Marks all displays SUSPENDED before putting the device to sleep. */
void ghci_disp_suspend(struct ghci_device *gdev)
{
	u32 i;

	lockdep_assert_held(&gdev->reset_lock);

	if (!READ_ONCE(gdev->has_display) || !gdev->dcs)
		return;

	for (i = 0; i < gdev->display_count; i++)
		ghci_dc_mark(&gdev->dcs[i], GHCI_MARK_SUSPEND, 0u);
}
