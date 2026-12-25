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

/* L-37(b): Stall timeout (no RPTR / fence progress) while waiting for ring room.
 * Kept strictly above GHCI_JOB_TIMEOUT_MS (5 s) and WDT so per-job / per-session
 * timeouts fire before a ring-room wait triggers whole-device recovery. */
#define GHCI_RING_ROOM_MS	10000u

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

int ghci_ring_wait_room_locked(struct ghci_device *gdev, u32 need)
{
	u32 stall_ms = max_t(u32, gdev->halt_wait_ms * 2u, GHCI_RING_ROOM_MS);
	unsigned long stall_end = jiffies + msecs_to_jiffies(stall_ms);
	u32 last_rptr = ghci_read(gdev, GHCI_REG_RING_RPTR);
	u64 last_fence = gdev->fence ? ghci_fence_read(gdev) : 0;

	lockdep_assert_held(&gdev->ring_lock);
	if (need >= gdev->ring_dwords)
		return -EINVAL;

	/* L-37: Progress-based wait — re-arm stall deadline whenever RPTR or
	 * completed fence advances so legitimate long queues never false-timeout. */
	while (ghci_ring_room(gdev) < need) {
		u32 cur_rptr;
		u64 cur_fence;

		if (!READ_ONCE(gdev->running))
			return -ENODEV;
		if (ghci_read(gdev, GHCI_REG_STATUS) & GHCI_STATUS_FAULTED)
			return -EIO;
		cur_rptr = ghci_read(gdev, GHCI_REG_RING_RPTR);
		cur_fence = gdev->fence ? ghci_fence_read(gdev) : 0;
		if (cur_rptr != last_rptr || cur_fence != last_fence) {
			last_rptr = cur_rptr;
			last_fence = cur_fence;
			stall_end = jiffies + msecs_to_jiffies(stall_ms);
		} else if (time_after(jiffies, stall_end)) {
			return -ETIMEDOUT;
		}
		usleep_range(100, 500);
	}
	return 0;
}

/* Fills the ring to its end with one-dword NOPs (ghci.md 6.2). Caller has
 * already reserved room or will wait when streaming oversized batches. */
static void ghci_ring_pad_nowait(struct ghci_device *gdev)
{
	while (gdev->wptr < gdev->ring_dwords)
		gdev->ring[gdev->wptr++] =
			cpu_to_le32(GHCI_MAKE_HEADER(GHCI_CMD_NOP, 1, 0));
	gdev->wptr = 0;
}

/*
 * Writes whole packets to the ring and rings the doorbell.  All-or-nothing
 * for any batch that fits in the ring (L-02): validates every packet header
 * and waits for the full batch's room (including wrap padding) BEFORE
 * modifying gdev->ring, gdev->wptr, or RING_WPTR, so a timeout never
 * publishes a partial batch.
 */
int ghci_ring_emit_locked(struct ghci_device *gdev, const u32 *packets,
			  u32 dwords)
{
	u32 n = gdev->ring_dwords;
	u32 sim_wptr = gdev->wptr;
	u64 total_need = 0;
	u32 i = 0;
	int ret;

	lockdep_assert_held(&gdev->ring_lock);
	if (!READ_ONCE(gdev->running))
		return -ENODEV;
	if (!dwords)
		return 0;

	/* Pass 1: validate every packet length and compute exact ring room. */
	while (i < dwords) {
		u32 len = GHCI_HEADER_DWORDS(packets[i]);

		if (!len || len > dwords - i || len >= n)
			return -EINVAL;
		if (n - sim_wptr < len) {
			total_need += (u64)(n - sim_wptr);
			sim_wptr = 0;
		}
		total_need += len;
		sim_wptr += len;
		if (sim_wptr == n)
			sim_wptr = 0;
		i += len;
	}

	if (total_need < n) {
		ret = ghci_ring_wait_room_locked(gdev, (u32)total_need);
		if (ret)
			return ret;

		i = 0;
		while (i < dwords) {
			u32 len = GHCI_HEADER_DWORDS(packets[i]);

			if (n - gdev->wptr < len)
				ghci_ring_pad_nowait(gdev);
			while (len--)
				gdev->ring[gdev->wptr++] =
					cpu_to_le32(packets[i++]);
			if (gdev->wptr == n)
				gdev->wptr = 0;
		}

		/* The packets reach memory before the doorbell (ghci.md 6.3). */
		wmb();
		ghci_write(gdev, GHCI_REG_RING_WPTR, gdev->wptr);
		return 0;
	}

	/*
	 * Streaming path for oversized flat-mode batches (> ring size):
	 * publish packet-by-packet as room opens. Callers track emitted_any
	 * and escalate to reset rather than freeing BOs on mid-stream timeout.
	 */
	i = 0;
	while (i < dwords) {
		u32 len = GHCI_HEADER_DWORDS(packets[i]);

		if (n - gdev->wptr < len) {
			u32 pad = n - gdev->wptr;

			ret = ghci_ring_wait_room_locked(gdev, pad);
			if (ret)
				return ret;
			ghci_ring_pad_nowait(gdev);
		}
		ret = ghci_ring_wait_room_locked(gdev, len);
		if (ret)
			return ret;
		while (len--)
			gdev->ring[gdev->wptr++] = cpu_to_le32(packets[i++]);
		if (gdev->wptr == n)
			gdev->wptr = 0;
		wmb();
		ghci_write(gdev, GHCI_REG_RING_WPTR, gdev->wptr);
	}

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
u64 ghci_ring_emit_fence_epoch(struct ghci_device *gdev, u64 *epoch_out)
{
	u32 p[6];
	u64 seq;

	mutex_lock(&gdev->ring_lock);
	if (epoch_out)
		*epoch_out = atomic64_read(&gdev->reset_epoch);
	seq = gdev->fence_emitted + 1;
	ghci_fence_packet(gdev, p, seq);
	if (ghci_ring_emit_locked(gdev, p, ARRAY_SIZE(p)))
		seq = 0;
	else
		gdev->fence_emitted = seq;
	mutex_unlock(&gdev->ring_lock);
	return seq;
}

u64 ghci_ring_emit_fence(struct ghci_device *gdev)
{
	return ghci_ring_emit_fence_epoch(gdev, NULL);
}

struct ghci_hw_fence *ghci_hw_fence_alloc(void)
{
	return kzalloc(sizeof(struct ghci_hw_fence), GFP_KERNEL);
}

/*
 * Emits a tracked dma_fence using a caller-preallocated ghci_hw_fence.
 * KMS-3: Reserves ring room BEFORE touching hf or pending_fences so an error
 * return leaves hf uninitialized and still owned by the caller (allowing
 * run_job() to reuse hf for a reset/aborted fence with zero allocation).
 * On success, ownership of hf is transferred to the returned dma_fence.
 */
struct dma_fence *ghci_ring_submit_fence_prealloc_locked(struct ghci_device *gdev,
							 struct ghci_hw_fence *hf)
{
	unsigned long flags;
	u32 p[6];
	u32 n = gdev->ring_dwords;
	u32 need = ARRAY_SIZE(p);
	u64 seq;
	u32 i;
	int ret;

	lockdep_assert_held(&gdev->ring_lock);

	if (!READ_ONCE(gdev->running))
		return ERR_PTR(-ENODEV);
	if (n - gdev->wptr < ARRAY_SIZE(p))
		need += n - gdev->wptr;

	ret = ghci_ring_wait_room_locked(gdev, need);
	if (ret)
		return ERR_PTR(ret);

	seq = gdev->fence_emitted + 1;
	dma_fence_init(&hf->base, &ghci_fence_ops, &gdev->fence_lock,
		       gdev->fence_context, seq);
	hf->seq = seq;
	hf->completed = false;
	hf->requires_reset = false;

	/*
	 * Add to pending_fences before ringing the doorbell so an immediate
	 * completion IRQ cannot miss it.
	 */
	spin_lock_irqsave(&gdev->fence_lock, flags);
	list_add_tail(&hf->node, &gdev->pending_fences);
	dma_fence_get(&hf->base);
	spin_unlock_irqrestore(&gdev->fence_lock, flags);

	ghci_fence_packet(gdev, p, seq);
	if (n - gdev->wptr < ARRAY_SIZE(p))
		ghci_ring_pad_nowait(gdev);
	for (i = 0; i < ARRAY_SIZE(p); i++)
		gdev->ring[gdev->wptr++] = cpu_to_le32(p[i]);
	if (gdev->wptr == n)
		gdev->wptr = 0;
	wmb();
	ghci_write(gdev, GHCI_REG_RING_WPTR, gdev->wptr);

	gdev->fence_emitted = seq;

	if (gdev->polled)
		ghci_sched_kick_poll(gdev);

	return &hf->base;
}

/*
 * Queues an unsignaled fence that will ONLY be signaled by ghci_fence_abort_all
 * after CTRL.RESET completes (L-02). Consumes hf.
 */
struct dma_fence *ghci_ring_queue_reset_fence_locked(struct ghci_device *gdev,
						     struct ghci_hw_fence *hf,
						     int err)
{
	unsigned long flags;

	lockdep_assert_held(&gdev->ring_lock);

	dma_fence_init(&hf->base, &ghci_fence_ops, &gdev->fence_lock,
		       gdev->fence_context, gdev->fence_emitted);
	hf->seq = U64_MAX;
	hf->completed = false;
	hf->requires_reset = true;
	dma_fence_set_error(&hf->base, err ? err : -ETIMEDOUT);

	spin_lock_irqsave(&gdev->fence_lock, flags);
	list_add_tail(&hf->node, &gdev->pending_fences);
	dma_fence_get(&hf->base);
	spin_unlock_irqrestore(&gdev->fence_lock, flags);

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
		if (hf->requires_reset)
			continue;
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

int ghci_fence_wait_epoch(struct ghci_device *gdev, u64 seq, u64 epoch,
			  unsigned int timeout_ms)
{
	unsigned long stall_jiffies = msecs_to_jiffies(timeout_ms);
	unsigned long step_jiffies = msecs_to_jiffies(min_t(u32, timeout_ms, 500u));
	unsigned long stall_end = jiffies + stall_jiffies;
	u32 last_rptr = ghci_read(gdev, GHCI_REG_RING_RPTR);
	u64 last_fence = ghci_fence_read(gdev);

	if (!seq)
		return -EIO;
	if (!step_jiffies)
		step_jiffies = 1;

	/*
	 * L-37: Progress-based fence wait — re-arm the stall timeout whenever
	 * RING_RPTR or completed fence sequence advances so privileged ops
	 * queued behind legitimate long client workloads do not false-reset.
	 */
	for (;;) {
		u32 cur_rptr;
		u64 cur_fence;

		if (atomic64_read(&gdev->reset_epoch) != (s64)epoch)
			return -ECANCELED;
		if (ghci_fence_passed(gdev, seq)) {
			ghci_fence_process(gdev);
			return 0;
		}
		if (!READ_ONCE(gdev->running))
			return -ENODEV;
		if (ghci_read(gdev, GHCI_REG_STATUS) & GHCI_STATUS_FAULTED)
			return -EIO;

		cur_rptr = ghci_read(gdev, GHCI_REG_RING_RPTR);
		cur_fence = ghci_fence_read(gdev);
		if (cur_rptr != last_rptr || cur_fence != last_fence) {
			last_rptr = cur_rptr;
			last_fence = cur_fence;
			stall_end = jiffies + stall_jiffies;
		} else if (time_after(jiffies, stall_end)) {
			/* L-30: final post-deadline check before reporting timeout. */
			if (atomic64_read(&gdev->reset_epoch) != (s64)epoch)
				return -ECANCELED;
			if (ghci_fence_passed(gdev, seq)) {
				ghci_fence_process(gdev);
				return 0;
			}
			return -ETIMEDOUT;
		}

		if (!gdev->polled) {
			wait_event_timeout(gdev->fence_wq,
					   ghci_fence_passed(gdev, seq) ||
					   atomic64_read(&gdev->reset_epoch) != (s64)epoch ||
					   !READ_ONCE(gdev->running),
					   step_jiffies);
		} else {
			usleep_range(200, 1000);
		}
	}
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
	u64 epoch;
	int ret;

	memset(gdev->caps_buf, 0, GHCI_CAPS_V11_MAX_BUF_BYTES);
	memset(gdev->caps, 0, sizeof(gdev->caps));

	p[0] = GHCI_MAKE_HEADER(GHCI_CMD_QUERY_CAPS, 5, 0);
	p[1] = lower_32_bits(gdev->caps_dma);
	p[2] = upper_32_bits(gdev->caps_dma);
	p[3] = GHCI_CAPS_V11_MAX_BUF_BYTES;
	p[4] = 0;

	mutex_lock(&gdev->ring_lock);
	epoch = atomic64_read(&gdev->reset_epoch);
	seq = gdev->fence_emitted + 1;
	ghci_fence_packet(gdev, &p[5], seq);
	ret = ghci_ring_emit_locked(gdev, p, ARRAY_SIZE(p));
	if (!ret)
		gdev->fence_emitted = seq;
	mutex_unlock(&gdev->ring_lock);
	if (ret)
		return ret;

	ret = ghci_fence_wait_epoch(gdev, seq, epoch,
				    ghci_first_fence_timeout_ms(gdev));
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
