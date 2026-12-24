// SPDX-License-Identifier: Zlib
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_disp.c: GHCI 1.0/1.1 Display Service Queue (DSQ) multi-DC support
 * (spec/ghci-v003.md §7.3, §13.2; L-13, L-19, L-20, L-21).
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/slab.h>

#include <drm/drm_print.h>

#include "ghci_drv.h"

#define GHCI_DISP_EVENT_RING_ENTRIES	32u
#define GHCI_DISP_EVENT_RING_BYTES	(GHCI_DISP_EVENT_RING_ENTRIES * \
					 sizeof(GhciDisplayEventRecord))
#define GHCI_DISP_WAIT_MS		1000u

/* Scratch layout inside 4 KiB disp_scratch DMA page. */
#define GHCI_DISP_SCRATCH_MODE_OFF	0x000u	/* 64B GhciDisplayModeDesc */
#define GHCI_DISP_SCRATCH_COMP_OFF	0x100u	/* 8B completion value */
/* L-21: per-DC flip record slot (up to GHCI_DISP_MAX_DISPLAYS * 16B). */
#define GHCI_DISP_SCRATCH_FLIP_OFF	0x140u

/*
 * L-13: Waits for an asynchronous DSQ COMP_WRITE writeback word (never relies
 * on a ring CMD_FENCE for DSQ completion, spec §13.2 l.3463/l.3491/l.1757).
 */
static int ghci_disp_wait_comp(struct ghci_device *gdev, __le64 *comp,
			       u64 expected_val, bool is_event_setup,
			       u64 *out_word)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(GHCI_DISP_WAIT_MS);

	for (;;) {
		bool expired = time_after(jiffies, deadline);
		u64 word;

		dma_rmb();
		word = le64_to_cpu(READ_ONCE(*comp));
		if (is_event_setup) {
			if (word != 0) {
				if (out_word)
					*out_word = word;
				if (word & GHCI_DISP_COMP_CANCEL_BIT)
					return -ECANCELED;
				return 0;
			}
		} else {
			if ((word & GHCI_DISP_COMP_VAL_MASK) == expected_val) {
				u32 status = (u32)((word >> GHCI_DISP_COMP_STATUS_SHIFT) &
						   GHCI_DISP_COMP_STATUS_MASK);
				if (out_word)
					*out_word = word;
				if (word & GHCI_DISP_COMP_CANCEL_BIT)
					return -ECANCELED;
				if (status != 0)
					return -EINVAL;
				return 0;
			}
		}

		if (!READ_ONCE(gdev->running) ||
		    (ghci_read(gdev, GHCI_REG_STATUS) & GHCI_STATUS_FAULTED))
			return -EIO;

		if (expired)
			return -ETIMEDOUT;

		if (gdev->polled) {
			usleep_range(200, 1000);
		} else {
			wait_event_timeout(gdev->disp_wq,
					   le64_to_cpu(READ_ONCE(*comp)) != 0 ||
					   !READ_ONCE(gdev->running),
					   msecs_to_jiffies(5));
		}
	}
}

/*
 * L-19 + L-20: Drains display events for DC dc using the spec slot formula
 * (seq - setup_next_seq) % capacity, with resynchronization on ring overflow.
 */
static void ghci_disp_poll_ring(struct ghci_device *gdev, u32 dc)
{
	GhciDisplayEventRecord *ring = gdev->disp_event_rings[dc];
	u64 base_seq = gdev->disp_event_setup_seq[dc];
	u32 taken;

	if (!ring)
		return;
	if (!base_seq)
		base_seq = 1u;

	for (taken = 0; taken < GHCI_DISP_EVENT_RING_ENTRIES; taken++) {
		u64 expected = gdev->disp_event_seq[dc];
		u32 slot = (u32)((expected - base_seq) % GHCI_DISP_EVENT_RING_ENTRIES);
		u64 seq = le64_to_cpu(READ_ONCE(ring[slot].seq));
		u32 ev_type;
		u32 payload;

		if (seq != expected) {
			/* L-20: resync if ring wrapped past expected. */
			if (seq > expected) {
				u64 max_seq = seq;
				u32 k;

				for (k = 0; k < GHCI_DISP_EVENT_RING_ENTRIES; k++) {
					u64 s = le64_to_cpu(READ_ONCE(ring[k].seq));
					if (s > max_seq)
						max_seq = s;
				}
				dev_warn_ratelimited(gdev->drm.dev,
						     "display %u: event ring overflow (%llu -> %llu)\n",
						     dc,
						     (unsigned long long)expected,
						     (unsigned long long)max_seq);
				gdev->disp_event_seq[dc] = max_seq + 1u;
			}
			break;
		}
		rmb();

		ev_type = le32_to_cpu(ring[slot].event_type);
		payload = le32_to_cpu(ring[slot].payload);
		if (ev_type == GHCI_DISP_EVENT_DISP_ERROR) {
			if (payload == GHCI_DISP_ERR_PROTECTED_SCANOUT)
				dev_warn_ratelimited(gdev->drm.dev,
						     "display %u: protected scanout refused\n",
						     dc);
			else
				drm_err_ratelimited(&gdev->drm,
						    "display %u: DISP_ERROR code %u\n",
						    dc, payload);
		} else if (ev_type == GHCI_DISP_EVENT_UNDERFLOW) {
			dev_warn_ratelimited(gdev->drm.dev,
					     "display %u: scanout underflow\n",
					     dc);
		} else if (ev_type == GHCI_DISP_EVENT_HOTPLUG) {
			drm_dbg_driver(&gdev->drm,
				       "display %u: hotplug connected=%u\n",
				       dc, payload & 1u);
		}

		gdev->disp_event_seq[dc] = expected + 1u;
	}
}

void ghci_disp_irq(struct ghci_device *gdev)
{
	u32 dc;

	if (!READ_ONCE(gdev->has_display))
		return;

	for (dc = 0; dc < gdev->display_count; dc++)
		ghci_disp_poll_ring(gdev, dc);
}

void ghci_disp_poll_all(struct ghci_device *gdev)
{
	ghci_disp_irq(gdev);
}

/*
 * Validates a free HDMI / arbitrary timing descriptor against capability block
 * Words 21..25 and 28..29 (ghci-v003.md §3.2.5, §13.2).
 */
int ghci_disp_validate_mode(const struct ghci_device *gdev,
			    const GhciDisplayModeDesc *mode)
{
	u32 pclk_min, pclk_max, pclk_info;
	u32 lim_h, lim_v, min_h, min_v;
	u32 max_hactive, max_htotal, max_vactive, max_vtotal;
	u32 hfp, hsync, hbp, vfp, vsync, vbp;

	if (!mode || mode->struct_bytes != sizeof(*mode) ||
	    mode->pixel_clock_khz == 0 ||
	    mode->hactive == 0 || mode->vactive == 0)
		return -EINVAL;

	if (mode->flags & ~(GHCI_DISP_MODE_FLAG_HSYNC_POS |
			    GHCI_DISP_MODE_FLAG_VSYNC_POS))
		return -EINVAL;

	if (!(mode->hactive <= mode->hsync_start &&
	      mode->hsync_start < mode->hsync_end &&
	      mode->hsync_end < mode->htotal))
		return -EINVAL;

	if (!(mode->vactive <= mode->vsync_start &&
	      mode->vsync_start < mode->vsync_end &&
	      mode->vsync_end < mode->vtotal))
		return -EINVAL;

	pclk_min = ghci_caps_word(gdev, GHCI_CAPS_WORD_DISP_PCLK_MIN_KHZ);
	pclk_max = ghci_caps_word(gdev, GHCI_CAPS_WORD_DISP_PCLK_MAX_KHZ);
	pclk_info = ghci_caps_word(gdev, GHCI_CAPS_WORD_DISP_PCLK_INFO);
	lim_h = ghci_caps_word(gdev, GHCI_CAPS_WORD_DISP_LIMITS_H);
	lim_v = ghci_caps_word(gdev, GHCI_CAPS_WORD_DISP_LIMITS_V);
	min_h = ghci_caps_word(gdev, GHCI_CAPS_WORD_DISP_MIN_H_BLANK);
	min_v = ghci_caps_word(gdev, GHCI_CAPS_WORD_DISP_MIN_V_BLANK);

	if (mode->mode_id == GHCI_DISP_MODE_ID_ARBITRARY &&
	    !(pclk_info & GHCI_DISP_INFO_ARBITRARY_PCLK))
		return -EOPNOTSUPP;

	if (pclk_min && mode->pixel_clock_khz < pclk_min)
		return -ERANGE;
	if (pclk_max && mode->pixel_clock_khz > pclk_max)
		return -ERANGE;
	if (mode->pixel_clock_khz > GHCI_HDMI_TMDS_SCRAMBLE_KHZ &&
	    !(pclk_info & GHCI_DISP_INFO_TMDS_SCRAMBLE))
		return -EOPNOTSUPP;

	max_hactive = lim_h & 0xFFFFu;
	max_htotal = lim_h >> 16;
	max_vactive = lim_v & 0xFFFFu;
	max_vtotal = lim_v >> 16;
	if ((max_hactive && mode->hactive > max_hactive) ||
	    (max_htotal && mode->htotal > max_htotal) ||
	    (max_vactive && mode->vactive > max_vactive) ||
	    (max_vtotal && mode->vtotal > max_vtotal))
		return -ERANGE;

	hfp = mode->hsync_start - mode->hactive;
	hsync = mode->hsync_end - mode->hsync_start;
	hbp = mode->htotal - mode->hsync_end;
	vfp = mode->vsync_start - mode->vactive;
	vsync = mode->vsync_end - mode->vsync_start;
	vbp = mode->vtotal - mode->vsync_end;

	if (hfp < (min_h & 0xFFu) ||
	    hsync < ((min_h >> 8) & 0xFFu) ||
	    hbp < ((min_h >> 16) & 0xFFu) ||
	    vfp < (min_v & 0xFFu) ||
	    vsync < ((min_v >> 8) & 0xFFu) ||
	    vbp < ((min_v >> 16) & 0xFFu))
		return -EINVAL;

	return 0;
}

int ghci_disp_set_mode(struct ghci_device *gdev, u32 display_id,
		       const GhciDisplayModeDesc *mode, bool check_only,
		       u32 *out_status)
{
	GhciDisplayModeDesc *dm;
	__le64 *comp;
	u64 comp_val;
	u32 p[8];
	u32 hdr_flags = GHCI_DISP_FLAG_COMP_WRITE | GHCI_DISP_FLAG_COMP_IRQ;
	int ret;

	if (!gdev->has_display || !gdev->disp_scratch ||
	    display_id >= gdev->display_count)
		return -EINVAL;

	ret = ghci_disp_validate_mode(gdev, mode);
	if (ret)
		return ret;

	if (check_only)
		hdr_flags |= GHCI_DISP_SET_MODE_FLAG_CHECK_ONLY;

	mutex_lock(&gdev->disp_lock);
	dm = (GhciDisplayModeDesc *)((u8 *)gdev->disp_scratch +
				     GHCI_DISP_SCRATCH_MODE_OFF);
	comp = (__le64 *)((u8 *)gdev->disp_scratch +
			  GHCI_DISP_SCRATCH_COMP_OFF);

	memcpy(dm, mode, sizeof(*dm));
	dm->status = 0;
	comp_val = (++gdev->disp_comp_seq) & GHCI_DISP_COMP_VAL_MASK;
	if (!comp_val)
		comp_val = (++gdev->disp_comp_seq) & GHCI_DISP_COMP_VAL_MASK;
	WRITE_ONCE(*comp, 0);
	wmb();

	p[0] = GHCI_MAKE_HEADER(GHCI_CMD_DISP_SET_MODE, 8, hdr_flags);
	p[1] = display_id;
	p[2] = lower_32_bits(gdev->disp_scratch_dma + GHCI_DISP_SCRATCH_MODE_OFF);
	p[3] = upper_32_bits(gdev->disp_scratch_dma + GHCI_DISP_SCRATCH_MODE_OFF);
	p[4] = lower_32_bits(gdev->disp_scratch_dma + GHCI_DISP_SCRATCH_COMP_OFF);
	p[5] = upper_32_bits(gdev->disp_scratch_dma + GHCI_DISP_SCRATCH_COMP_OFF);
	p[6] = lower_32_bits(comp_val);
	p[7] = upper_32_bits(comp_val);

	{
		u64 req_epoch = atomic64_read(&gdev->reset_epoch);

		ret = ghci_ring_emit(gdev, p, ARRAY_SIZE(p));
		if (!ret)
			/* L-13: wait for DSQ COMP_WRITE completion word, NOT ring fence. */
			ret = ghci_disp_wait_comp(gdev, comp, comp_val, false, NULL);

		if (!ret && out_status) {
			dma_rmb();
			*out_status = le32_to_cpu(dm->status);
		}
		if (ret == -ETIMEDOUT)
			ghci_request_reset(gdev, req_epoch);
	}
	mutex_unlock(&gdev->disp_lock);
	return ret;
}

/*
 * Queues a multi-DC CMD_FLIP (L-21): uses a privileged CMD_FENCE(HOST_FLUSH)
 * instead of a client-session CMD_BARRIER (so a faulted bound session cannot
 * drop the flush as a NOP), sets WAIT_GPU_IDLE, and uses a per-DC flip record.
 */
int ghci_disp_flip(struct ghci_device *gdev, u32 display_id, u64 base_pa,
		   u32 stride_bytes, u8 scanout_format, u32 flags,
		   u32 flip_cookie)
{
	u32 pkt[6 + 10];
	u32 count = 0;
	u32 flip_flags = flags | GHCI_FLIP_FLAG_WAIT_GPU_IDLE;
	u64 rec_pa = 0;
	u64 seq;
	int ret;

	if (!gdev->has_display || display_id >= gdev->display_count)
		return -EINVAL;
	if (!IS_ALIGNED(base_pa, 64u) ||
	    (base_pa >> gdev->pa_bits) != 0)
		return -EINVAL;
	if (flip_flags & GHCI_FLIP_FLAG_PLANE_CURSOR) {
		u32 pclk_info = ghci_caps_word(gdev, GHCI_CAPS_WORD_DISP_PCLK_INFO);

		if (!(pclk_info & GHCI_DISP_INFO_HAS_CURSOR) ||
		    stride_bytes != 0 || scanout_format != 0)
			return -EINVAL;
	} else {
		if (!stride_bytes || !IS_ALIGNED(stride_bytes, 64u))
			return -EINVAL;
	}

	if ((flip_flags & GHCI_FLIP_FLAG_RECORD_ENABLE) && gdev->disp_scratch) {
		rec_pa = gdev->disp_scratch_dma + GHCI_DISP_SCRATCH_FLIP_OFF +
			 (u64)display_id * sizeof(GhciFlipRecord);
	} else {
		flip_flags &= ~(GHCI_FLIP_FLAG_RECORD_ENABLE |
				GHCI_FLIP_FLAG_RECORD_IRQ);
	}

	mutex_lock(&gdev->ring_lock);
	/* Privileged HOST_FLUSH fence always drains & flushes L1/L2 (L-21). */
	seq = gdev->fence_emitted + 1u;
	ghci_fence_packet(gdev, &pkt[count], seq);
	count += 6u;

	pkt[count++] = GHCI_MAKE_HEADER(GHCI_CMD_FLIP, 10, 0);
	pkt[count++] = display_id;
	pkt[count++] = lower_32_bits(base_pa);
	pkt[count++] = upper_32_bits(base_pa);
	pkt[count++] = stride_bytes;
	pkt[count++] = scanout_format;
	pkt[count++] = flip_flags;
	pkt[count++] = flip_cookie & 0x7FFFFFFFu;
	pkt[count++] = lower_32_bits(rec_pa);
	pkt[count++] = upper_32_bits(rec_pa);

	ret = ghci_ring_emit_locked(gdev, pkt, count);
	if (!ret)
		gdev->fence_emitted = seq;
	mutex_unlock(&gdev->ring_lock);

	return ret;
}

/*
 * Configures or disables a DC's event ring and waits for the DSQ COMP_WRITE
 * completion word (L-13, L-19). Caller holds gdev->disp_lock.
 */
static int ghci_disp_setup_event_ring_locked(struct ghci_device *gdev, u32 dc,
					     bool enable)
{
	u32 p[7];
	u32 hdr_flags = GHCI_DISP_FLAG_COMP_WRITE | GHCI_DISP_FLAG_COMP_IRQ |
			(enable ? GHCI_DISP_EVENT_FLAG_ENABLE : 0u);
	u32 ring_cfg = 0;
	u64 ring_pa = enable ? gdev->disp_event_dmas[dc] : 0;
	u64 comp_pa = gdev->disp_scratch_dma + GHCI_DISP_SCRATCH_COMP_OFF;
	__le64 *comp = (__le64 *)((u8 *)gdev->disp_scratch +
				  GHCI_DISP_SCRATCH_COMP_OFF);
	u64 comp_word = 0;
	int ret;

	if (enable) {
		ring_cfg = (GHCI_DISP_EVENT_RING_ENTRIES & 0xFFFFu) |
			   ((GHCI_DISP_EVENT_MASK_VSYNC |
			     GHCI_DISP_EVENT_MASK_HOTPLUG |
			     GHCI_DISP_EVENT_MASK_UNDERFLOW |
			     GHCI_DISP_EVENT_MASK_DISP_ERROR) << 16);
		if (!gdev->polled)
			ring_cfg |= GHCI_DISP_EVENT_CFG_IRQ_ENABLE;
		memset(gdev->disp_event_rings[dc], 0, GHCI_DISP_EVENT_RING_BYTES);
	}

	WRITE_ONCE(*comp, 0);
	wmb();

	p[0] = GHCI_MAKE_HEADER(GHCI_CMD_DISP_EVENT_SETUP, 7, hdr_flags);
	p[1] = dc;
	p[2] = lower_32_bits(ring_pa);
	p[3] = upper_32_bits(ring_pa);
	p[4] = ring_cfg;
	p[5] = lower_32_bits(comp_pa);
	p[6] = upper_32_bits(comp_pa);

	ret = ghci_ring_emit(gdev, p, ARRAY_SIZE(p));
	if (ret)
		return ret;

	/* L-13: ALWAYS wait for DSQ completion on both enable and disable! */
	ret = ghci_disp_wait_comp(gdev, comp, 0, true, &comp_word);
	if (!ret && enable) {
		/* L-19: mask cancel bit [63] and store setup_next_seq for slot math. */
		u64 next_seq = comp_word & GHCI_DISP_COMP_VAL_MASK;

		if (!next_seq)
			next_seq = 1u;
		gdev->disp_event_setup_seq[dc] = next_seq;
		gdev->disp_event_seq[dc] = next_seq;
	}
	return ret;
}

int ghci_disp_reinit_after_reset(struct ghci_device *gdev)
{
	u32 dc;
	int ret = 0;

	if (!gdev->has_display || !gdev->disp_scratch)
		return 0;

	mutex_lock(&gdev->disp_lock);
	for (dc = 0; dc < gdev->display_count; dc++) {
		if (!gdev->disp_event_rings[dc])
			continue;
		ret = ghci_disp_setup_event_ring_locked(gdev, dc, true);
		if (ret)
			break;
	}
	mutex_unlock(&gdev->disp_lock);
	return ret;
}

int ghci_disp_init(struct ghci_device *gdev)
{
	struct device *dev = &gdev->pdev->dev;
	u32 dev_caps = ghci_caps_word(gdev, GHCI_CAPS_WORD_DEVICE_CAPS);
	u32 pclk_info = ghci_caps_word(gdev, GHCI_CAPS_WORD_DISP_PCLK_INFO);
	u32 count;
	u32 dc;
	int ret;

	gdev->has_display = false;
	gdev->display_count = 0;

	if (!(dev_caps & GHCI_DEV_CAP_DISP))
		return 0;

	count = GHCI_DISP_INFO_DISPLAY_COUNT(pclk_info);
	if (!count)
		count = 1u;
	if (count > GHCI_DISP_MAX_DISPLAYS)
		count = GHCI_DISP_MAX_DISPLAYS;

	gdev->disp_scratch = dma_alloc_coherent(dev, PAGE_SIZE,
						&gdev->disp_scratch_dma,
						GFP_KERNEL);
	if (!gdev->disp_scratch)
		return -ENOMEM;

	for (dc = 0; dc < count; dc++) {
		gdev->disp_event_rings[dc] =
			dma_alloc_coherent(dev, GHCI_DISP_EVENT_RING_BYTES,
					   &gdev->disp_event_dmas[dc],
					   GFP_KERNEL);
		if (!gdev->disp_event_rings[dc]) {
			gdev->display_count = dc;
			ghci_disp_fini(gdev);
			return -ENOMEM;
		}
		gdev->disp_event_setup_seq[dc] = 1u;
		gdev->disp_event_seq[dc] = 1u;
	}

	gdev->display_count = count;
	mutex_lock(&gdev->disp_lock);
	for (dc = 0; dc < count; dc++) {
		ret = ghci_disp_setup_event_ring_locked(gdev, dc, true);
		if (ret) {
			mutex_unlock(&gdev->disp_lock);
			drm_warn(&gdev->drm,
				 "display %u event ring setup failed (%d)\n",
				 dc, ret);
			ghci_disp_fini(gdev);
			return 0;
		}
	}
	mutex_unlock(&gdev->disp_lock);

	WRITE_ONCE(gdev->has_display, true);
	ghci_hw_update_irq_mask(gdev);
	drm_info(&gdev->drm,
		 "GHCI DSQ display ready: %u display controller(s), arbitrary_pclk=%u, tmds_scramble=%u\n",
		 gdev->display_count,
		 !!(pclk_info & GHCI_DISP_INFO_ARBITRARY_PCLK),
		 !!(pclk_info & GHCI_DISP_INFO_TMDS_SCRAMBLE));
	return 0;
}

void ghci_disp_fini(struct ghci_device *gdev)
{
	struct device *dev = &gdev->pdev->dev;
	bool disable_ok = true;
	u32 dc;

	/* L-13: disable each event ring and wait for DSQ COMP_WRITE before freeing! */
	if (gdev->disp_scratch && READ_ONCE(gdev->running)) {
		mutex_lock(&gdev->disp_lock);
		for (dc = 0; dc < gdev->display_count; dc++) {
			if (!gdev->disp_event_rings[dc])
				continue;
			if (ghci_disp_setup_event_ring_locked(gdev, dc, false))
				disable_ok = false;
		}
		mutex_unlock(&gdev->disp_lock);
	}

	WRITE_ONCE(gdev->has_display, false);
	if (READ_ONCE(gdev->running))
		ghci_hw_update_irq_mask(gdev);

	/* L-19: wait for any in-flight IRQ handler to leave ghci_disp_irq(). */
	if (!gdev->polled && gdev->irq > 0)
		synchronize_irq(gdev->irq);

	/*
	 * Unified timeout policy (L-13): if DSQ disable timed out while the
	 * device is still running, DO NOT free event rings / scratch memory
	 * while the DSQ may still DMA into them.
	 */
	if (!disable_ok && READ_ONCE(gdev->running)) {
		drm_err(&gdev->drm,
			"display event disable timed out; keeping DSQ DMA memory until reset\n");
		return;
	}

	for (dc = 0; dc < GHCI_DISP_MAX_DISPLAYS; dc++) {
		if (gdev->disp_event_rings[dc]) {
			dma_free_coherent(dev, GHCI_DISP_EVENT_RING_BYTES,
					  gdev->disp_event_rings[dc],
					  gdev->disp_event_dmas[dc]);
			gdev->disp_event_rings[dc] = NULL;
			gdev->disp_event_dmas[dc] = 0;
		}
	}

	if (gdev->disp_scratch) {
		dma_free_coherent(dev, PAGE_SIZE, gdev->disp_scratch,
				  gdev->disp_scratch_dma);
		gdev->disp_scratch = NULL;
		gdev->disp_scratch_dma = 0;
	}
	gdev->display_count = 0;
}
