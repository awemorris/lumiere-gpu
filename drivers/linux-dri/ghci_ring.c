// SPDX-License-Identifier: Zlib
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_ring.c: the command ring (ghci.md 6) and its fences (ghci.md 9.1).
 *
 * The kernel alone writes the ring.  RING_WPTR is the doorbell; both
 * indices count dwords and one slot stays empty.  A packet never crosses
 * the end of the ring: the rest of the ring is filled with one-dword NOPs
 * first.  A fence is a CMD_FENCE that writes the next 64-bit sequence to
 * the fence page; sequences compare as signed 64-bit differences.
 *
 * When the function has no interrupt (the KC705's PCIe IP has neither MSI
 * nor INTx), waits poll the fence page and an hrtimer advances pending
 * dma_fence objects.
 */

#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/slab.h>

#include <drm/drm_print.h>

#include "ghci_drv.h"

/* How long a writer waits for the CP to free room in the ring. */
#define GHCI_RING_ROOM_MS	2000u

static const char *ghci_fence_get_driver_name(struct dma_fence *fence)
{
	return DRM_GHCI_DRIVER_NAME;
}

static const char *ghci_fence_get_timeline_name(struct dma_fence *fence)
{
	return "ghci_ring";
}

static void ghci_fence_release(struct dma_fence *fence)
{
	struct ghci_hw_fence *hf = container_of(fence, struct ghci_hw_fence, base);

	kfree_rcu(hf, base.rcu);
}

static const struct dma_fence_ops ghci_fence_ops = {
	.get_driver_name = ghci_fence_get_driver_name,
	.get_timeline_name = ghci_fence_get_timeline_name,
	.release = ghci_fence_release,
};

static u32 ghci_ring_room(struct ghci_device *gdev)
{
	u32 rptr = ghci_read(gdev, GHCI_REG_RING_RPTR);
	u32 n = gdev->ring_dwords;

	if (rptr >= n)
		return 0;	/* not a valid pointer: no room */
	return (rptr + n - gdev->wptr - 1) % n;
}

static int ghci_ring_wait_room(struct ghci_device *gdev, u32 need)
{
	unsigned long end = jiffies + msecs_to_jiffies(GHCI_RING_ROOM_MS);

	while (ghci_ring_room(gdev) < need) {
		if (!READ_ONCE(gdev->running))
			return -ENODEV;
		if (time_after(jiffies, end))
			return -ETIMEDOUT;
		/* The doorbell lets the CP see what is already written. */
		ghci_write(gdev, GHCI_REG_RING_WPTR, gdev->wptr);
		usleep_range(100, 500);
	}
	return 0;
}

/* Fills the ring to its end with one-dword NOPs (ghci.md 6.2). */
static int ghci_ring_pad(struct ghci_device *gdev)
{
	u32 left = gdev->ring_dwords - gdev->wptr;
	int ret = ghci_ring_wait_room(gdev, left);

	if (ret)
		return ret;
	while (gdev->wptr < gdev->ring_dwords)
		gdev->ring[gdev->wptr++] =
			cpu_to_le32(GHCI_MAKE_HEADER(GHCI_CMD_NOP, 1, 0));
	gdev->wptr = 0;
	return 0;
}

/*
 * Writes whole packets to the ring and rings the doorbell.  The packets
 * come from the kernel (or validated flat chunks); their lengths are
 * checked all the same, so that a bad one cannot leave the ring out of
 * step with the CP.
 */
int ghci_ring_emit_locked(struct ghci_device *gdev, const u32 *packets,
			  u32 dwords)
{
	u32 i = 0;
	int ret;

	lockdep_assert_held(&gdev->ring_lock);
	if (!READ_ONCE(gdev->running))
		return -ENODEV;

	while (i < dwords) {
		u32 len = GHCI_HEADER_DWORDS(packets[i]);

		if (!len || len > dwords - i || len >= gdev->ring_dwords)
			return -EINVAL;
		if (gdev->ring_dwords - gdev->wptr < len) {
			ret = ghci_ring_pad(gdev);
			if (ret)
				return ret;
		}
		ret = ghci_ring_wait_room(gdev, len);
		if (ret)
			return ret;
		while (len--)
			gdev->ring[gdev->wptr++] = cpu_to_le32(packets[i++]);
		if (gdev->wptr == gdev->ring_dwords)
			gdev->wptr = 0;
	}

	/* The packets reach memory before the doorbell (ghci.md 6.3). */
	wmb();
	ghci_write(gdev, GHCI_REG_RING_WPTR, gdev->wptr);
	return 0;
}

int ghci_ring_emit(struct ghci_device *gdev, const u32 *packets, u32 dwords)
{
	int ret;

	mutex_lock(&gdev->ring_lock);
	ret = ghci_ring_emit_locked(gdev, packets, dwords);
	mutex_unlock(&gdev->ring_lock);
	return ret;
}

void ghci_fence_packet(struct ghci_device *gdev, u32 *p, u64 seq)
{
	u32 flags = GHCI_FENCE_FLAG_MEM_WRITE | GHCI_FENCE_FLAG_HOST_FLUSH;

	if (!gdev->polled)
		flags |= GHCI_FENCE_FLAG_IRQ;
	p[0] = GHCI_MAKE_HEADER(GHCI_CMD_FENCE, 6, 0);
	p[1] = lower_32_bits(gdev->fence_dma);
	p[2] = upper_32_bits(gdev->fence_dma);
	p[3] = lower_32_bits(seq);
	p[4] = upper_32_bits(seq);
	p[5] = flags;
}

/*
 * Writes a fence of the next sequence after everything already in the
 * ring.  Returns the sequence, or 0 when the ring could not take it.
 */
u64 ghci_ring_emit_fence(struct ghci_device *gdev)
{
	u32 p[6];
	u64 seq;

	mutex_lock(&gdev->ring_lock);
	seq = gdev->fence_emitted + 1;
	ghci_fence_packet(gdev, p, seq);
	if (ghci_ring_emit_locked(gdev, p, ARRAY_SIZE(p)))
		seq = 0;
	else
		gdev->fence_emitted = seq;
	mutex_unlock(&gdev->ring_lock);
	return seq;
}

/*
 * Allocates and emits a tracked dma_fence for the scheduler.
 * Returns a dma_fence reference owned by the caller, or an ERR_PTR.
 */
struct dma_fence *ghci_ring_submit_fence_locked(struct ghci_device *gdev)
{
	struct ghci_hw_fence *hf;
	unsigned long flags;
	u32 p[6];
	u64 seq;
	int ret;

	lockdep_assert_held(&gdev->ring_lock);

	hf = kzalloc(sizeof(*hf), GFP_KERNEL);
	if (!hf)
		return ERR_PTR(-ENOMEM);

	seq = gdev->fence_emitted + 1;
	dma_fence_init(&hf->base, &ghci_fence_ops, &gdev->fence_lock,
		       gdev->fence_context, seq);
	hf->seq = seq;

	/*
	 * Add to pending_fences before ringing the doorbell so an immediate
	 * completion IRQ cannot miss it.
	 */
	spin_lock_irqsave(&gdev->fence_lock, flags);
	list_add_tail(&hf->node, &gdev->pending_fences);
	dma_fence_get(&hf->base);
	spin_unlock_irqrestore(&gdev->fence_lock, flags);

	ghci_fence_packet(gdev, p, seq);
	ret = ghci_ring_emit_locked(gdev, p, ARRAY_SIZE(p));
	if (ret) {
		spin_lock_irqsave(&gdev->fence_lock, flags);
		if (!hf->completed) {
			list_del_init(&hf->node);
			hf->completed = true;
		}
		spin_unlock_irqrestore(&gdev->fence_lock, flags);
		dma_fence_put(&hf->base);
		dma_fence_put(&hf->base);
		return ERR_PTR(ret);
	}

	gdev->fence_emitted = seq;

	if (gdev->polled)
		ghci_sched_kick_poll(gdev);

	return &hf->base;
}

u64 ghci_fence_read(struct ghci_device *gdev)
{
	__le64 v = READ_ONCE(*gdev->fence);

	/* What the GPU wrote before the fence is visible after it. */
	dma_rmb();
	return le64_to_cpu(v);
}

static bool ghci_fence_passed(struct ghci_device *gdev, u64 seq)
{
	return (s64)(ghci_fence_read(gdev) - seq) >= 0;
}

void ghci_fence_process(struct ghci_device *gdev)
{
	struct ghci_hw_fence *hf, *tmp;
	unsigned long flags;
	u64 hw_seq;

	if (!gdev->fence)
		return;

	hw_seq = ghci_fence_read(gdev);

	spin_lock_irqsave(&gdev->fence_lock, flags);
	list_for_each_entry_safe(hf, tmp, &gdev->pending_fences, node) {
		if ((s64)(hw_seq - hf->seq) < 0)
			break;
		list_del_init(&hf->node);
		hf->completed = true;
		dma_fence_signal_locked(&hf->base);
		dma_fence_put(&hf->base);
	}
	spin_unlock_irqrestore(&gdev->fence_lock, flags);
}

void ghci_fence_abort_all(struct ghci_device *gdev, int err)
{
	struct ghci_hw_fence *hf, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&gdev->fence_lock, flags);
	list_for_each_entry_safe(hf, tmp, &gdev->pending_fences, node) {
		list_del_init(&hf->node);
		hf->completed = true;
		if (err)
			dma_fence_set_error(&hf->base, err);
		dma_fence_signal_locked(&hf->base);
		dma_fence_put(&hf->base);
	}
	spin_unlock_irqrestore(&gdev->fence_lock, flags);
}

int ghci_fence_wait(struct ghci_device *gdev, u64 seq, unsigned int timeout_ms)
{
	unsigned long end;

	if (!seq)
		return -EIO;

	if (!gdev->polled) {
		long left = wait_event_timeout(gdev->fence_wq,
					       ghci_fence_passed(gdev, seq),
					       msecs_to_jiffies(timeout_ms));
		if (left) {
			ghci_fence_process(gdev);
			return 0;
		}
		return -ETIMEDOUT;
	}

	end = jiffies + msecs_to_jiffies(timeout_ms);
	while (!ghci_fence_passed(gdev, seq)) {
		if (time_after(jiffies, end)) {
			if (ghci_fence_passed(gdev, seq)) {
				ghci_fence_process(gdev);
				return 0;
			}
			return -ETIMEDOUT;
		}
		usleep_range(200, 1000);
	}
	ghci_fence_process(gdev);
	return 0;
}

/*
 * Has the CP write its capability block (CMD_QUERY_CAPS, ghci-v003.md §3.2.5,
 * §7.3) and keeps a copy.  Supports both GHCI 1.0 (BLOCK_INFO version 1,
 * up to 287 dwords) and GHCI 1.1 (BLOCK_INFO version >= 2 with 64-bit FMT2,
 * up to 798 dwords / 3200 bytes).
 */
int ghci_ring_query_caps(struct ghci_device *gdev)
{
	u32 p[5 + 6];
	u32 block_info;
	u32 cap_dwords;
	unsigned int i;
	u64 seq;
	int ret;

	memset(gdev->caps_buf, 0, GHCI_CAPS_V11_MAX_BUF_BYTES);
	memset(gdev->caps, 0, sizeof(gdev->caps));

	p[0] = GHCI_MAKE_HEADER(GHCI_CMD_QUERY_CAPS, 5, 0);
	p[1] = lower_32_bits(gdev->caps_dma);
	p[2] = upper_32_bits(gdev->caps_dma);
	p[3] = GHCI_CAPS_V11_MAX_BUF_BYTES;
	p[4] = 0;

	mutex_lock(&gdev->ring_lock);
	seq = gdev->fence_emitted + 1;
	ghci_fence_packet(gdev, &p[5], seq);
	ret = ghci_ring_emit_locked(gdev, p, ARRAY_SIZE(p));
	if (!ret)
		gdev->fence_emitted = seq;
	mutex_unlock(&gdev->ring_lock);
	if (ret)
		return ret;

	ret = ghci_fence_wait(gdev, seq, 1000);
	if (ret)
		return ret;

	block_info = le32_to_cpu(((__le32 *)gdev->caps_buf)[GHCI_CAPS_WORD_BLOCK_INFO]);
	cap_dwords = block_info >> 16;
	if (!cap_dwords)
		cap_dwords = GHCI_CAPS_MAX_DWORDS;
	if (cap_dwords > GHCI_CAPS_V11_MAX_DWORDS)
		cap_dwords = GHCI_CAPS_V11_MAX_DWORDS;

	for (i = 0; i < cap_dwords; i++)
		gdev->caps[i] = le32_to_cpu(((__le32 *)gdev->caps_buf)[i]);

	gdev->caps_dwords = cap_dwords;
	gdev->caps_bytes = round_up(cap_dwords * sizeof(u32), 64u);
	return 0;
}
