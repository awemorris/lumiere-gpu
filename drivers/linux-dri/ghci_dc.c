// SPDX-License-Identifier: Zlib
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_dc.c: command layer for a single GHCI display controller.
 *
 * Manages one display's 4 KiB DMA page, two Control command slots, flip and
 * cursor submission, event ring draining, ring-stall watchdog, and reference-
 * counted scanout image ownership. All state transitions are decided by
 * ghci_disp_logic.h.
 *
 * Control command dword encoding used by ghci_dc_ctrl_run():
 *
 *   Op                        Dwords  arg[0]      arg[1]       payload / ext_pa
 *   GHCI_CMD_DISP_SET         6       unused      unused       len 0
 *   GHCI_CMD_DISP_SET_MODE    8       unused      unused       len 64 (in/out)
 *   GHCI_CMD_DISP_QUERY_STATE 9       dst_bytes   unused       len arg[0] (out)
 *   GHCI_CMD_DISP_QUERY_MODES 9       max_modes   unused       len 0, ext_pa
 *   GHCI_CMD_DISP_EVENT_SETUP 7       ring_cfg    unused       len 0, ext_pa
 *   GHCI_CMD_DISP_I2C_XFER    10      addr_cfg    xfer_bytes   len 4+arg[1] (in/out)
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/slab.h>
#include <linux/version.h>

#include <drm/drm_gem.h>
#include <drm/drm_print.h>
#include <drm/drm_vblank.h>

#include "ghci_drv.h"

/* Minimum delay before watch re-arms itself, even when a deadline passed. */
#define GHCI_WATCH_MIN_MS		10u
/* Maximum watch polling interval while a flip or slot is active. */
#define GHCI_WATCH_ACTIVE_MAX_MS	1000u
/* DSQ room wait timeout for normal and restore Control commands. */
#define GHCI_CTRL_ROOM_WAIT_NS		(2000ULL * GHCI_MS)
#define GHCI_RESTORE_ROOM_WAIT_NS	(1000ULL * GHCI_MS)
/* Maximum time the restore loop waits without ring progress. */
#define GHCI_RESTORE_STALL_NS		(2000ULL * GHCI_MS)
/* Maximum I2C retry attempts after a reset cancels a transfer. */
#define GHCI_I2C_MAX_RETRIES		3u

static void ghci_dc_resched_watch(struct ghci_dc *dc, u64 deadline,
				  bool active, bool immediate);
static void ghci_dc_run_actions(struct ghci_dc *dc, struct ghci_act *act,
				bool from_push_work, u64 watch_dl,
				bool watch_active);
static void ghci_dc_process_impl(struct ghci_dc *dc, bool from_push_work);
static bool ghci_dc_try_issue_probe(struct ghci_dc *dc, u32 slot_idx);
static bool ghci_dc_goal_run(struct ghci_dc *dc, u32 slot_idx,
			     const GhciDisplayModeDesc *active_mode,
			     bool in_restore, bool owner);

/* ---- Scanout image reference counting ---- */

/* Drops GEM object references queued from atomic or interrupt contexts. */
void ghci_scan_free_work_fn(struct work_struct *work)
{
	struct ghci_device *gdev;
	struct llist_node *nodes;
	struct ghci_scan_ref *ref;
	struct ghci_scan_ref *tmp;

	gdev = container_of(work, struct ghci_device, scan_free_work);
	nodes = llist_del_all(&gdev->scan_free);

	llist_for_each_entry_safe(ref, tmp, nodes, free_node) {
		drm_gem_object_put(ref->obj);
		kfree(ref);
	}
}

/* Defers GEM object release to process context when the final scan ref drops. */
static void ghci_scan_ref_release(struct kref *kref)
{
	struct ghci_scan_ref *ref;

	ref = container_of(kref, struct ghci_scan_ref, ref);
	llist_add(&ref->free_node, &ref->gdev->scan_free);
	schedule_work(&ref->gdev->scan_free_work);
}

/* Allocates one counted scanout reference holding the underlying GEM object. */
struct ghci_scan_ref *ghci_scan_ref_new(struct ghci_device *gdev,
					struct drm_gem_object *obj)
{
	struct ghci_scan_ref *ref;

	ref = kzalloc(sizeof(*ref), GFP_KERNEL);
	if (!ref)
		return NULL;

	kref_init(&ref->ref);
	drm_gem_object_get(obj);
	ref->obj = obj;
	ref->gdev = gdev;
	ref->img.ref = ref;
	return ref;
}

/* Increments a scanout reference count. Safe under dc->lock. */
void ghci_scan_ref_get(struct ghci_scan_ref *ref)
{
	if (ref)
		kref_get(&ref->ref);
}

/* Decrements a scanout reference count from any context. */
void ghci_scan_ref_put(struct ghci_scan_ref *ref)
{
	if (ref)
		kref_put(&ref->ref, ghci_scan_ref_release);
}

/* ---- Device-wide DSQ occupancy tracking ---- */

/* Resets all DSQ occupancy counters to zero for a new reset epoch. */
void ghci_dsq_reset(struct ghci_device *gdev, u64 epoch)
{
	unsigned long flags;

	lockdep_assert_held(&gdev->ring_lock);

	spin_lock_irqsave(&gdev->dsq_use.lock, flags);
	gdev->dsq_use.epoch = epoch;
	gdev->dsq_use.ctrl = 0;
	gdev->dsq_use.prim = 0;
	gdev->dsq_use.curs = 0;
	spin_unlock_irqrestore(&gdev->dsq_use.lock, flags);
}

/* Subtracts one epoch-tagged DSQ release if it belongs to the current epoch. */
static bool ghci_dsq_sub(u8 *count, const struct ghci_rel *rel, u64 cur_epoch)
{
	u8 drop;

	if (rel->n == 0u || rel->epoch != cur_epoch)
		return false;

	drop = min_t(u8, *count, rel->n);
	*count -= drop;
	return drop != 0u;
}

/* Returns DSQ occupancy entries and wakes every DC when space opens up. */
static void ghci_dsq_put(struct ghci_device *gdev, const struct ghci_act *act)
{
	unsigned long flags;
	bool freed;
	u32 i;

	spin_lock_irqsave(&gdev->dsq_use.lock, flags);
	freed = false;
	freed |= ghci_dsq_sub(&gdev->dsq_use.ctrl, &act->rel_ctrl[0],
			      gdev->dsq_use.epoch);
	freed |= ghci_dsq_sub(&gdev->dsq_use.ctrl, &act->rel_ctrl[1],
			      gdev->dsq_use.epoch);
	freed |= ghci_dsq_sub(&gdev->dsq_use.prim, &act->rel_prim,
			      gdev->dsq_use.epoch);
	freed |= ghci_dsq_sub(&gdev->dsq_use.curs, &act->rel_curs,
			      gdev->dsq_use.epoch);
	freed |= ghci_dsq_sub(&gdev->dsq_use.curs, &act->rel_pos,
			      gdev->dsq_use.epoch);
	spin_unlock_irqrestore(&gdev->dsq_use.lock, flags);

	if (!freed || !gdev->dcs || !READ_ONCE(gdev->has_display))
		return;

	for (i = 0; i < gdev->display_count; i++) {
		wake_up_all(&gdev->dcs[i].wq);
		if (!READ_ONCE(gdev->dcs[i].stopping))
			schedule_work(&gdev->dcs[i].push_work);
	}
}

/* Reads available Primary and Cursor DSQ entries for the given epoch. */
static void ghci_dsq_room(struct ghci_device *gdev, u64 epoch,
			  u8 *room_prim, u8 *room_curs)
{
	unsigned long flags;

	spin_lock_irqsave(&gdev->dsq_use.lock, flags);
	if (gdev->dsq_use.epoch != epoch) {
		*room_prim = GHCI_DSQ_PRIM;
		*room_curs = GHCI_DSQ_CURS;
	} else {
		*room_prim = gdev->dsq_use.prim < GHCI_DSQ_PRIM ?
			     GHCI_DSQ_PRIM - gdev->dsq_use.prim : 0u;
		*room_curs = gdev->dsq_use.curs < GHCI_DSQ_CURS ?
			     GHCI_DSQ_CURS - gdev->dsq_use.curs : 0u;
	}
	spin_unlock_irqrestore(&gdev->dsq_use.lock, flags);
}

/* ---- Watchdog, ring emit, and action runner ---- */

/* Reports whether any flip or Control slot needs periodic stall/timeout polling. */
static bool ghci_dc_has_active_wait_locked(const struct ghci_dc *dc)
{
	if (dc->o.life != GHCI_LIFE_RUN || dc->o.in_reset)
		return false;

	if (dc->o.pl[GHCI_PL_PRIM].st == GHCI_PL_QUEUED ||
	    dc->o.pl[GHCI_PL_CURS].st == GHCI_PL_QUEUED)
		return true;

	if (dc->slot[0].st == GHCI_SLOT_BUSY ||
	    dc->slot[0].st == GHCI_SLOT_TIMEDOUT ||
	    dc->slot[1].st == GHCI_SLOT_BUSY ||
	    dc->slot[1].st == GHCI_SLOT_TIMEDOUT)
		return true;

	return false;
}

/* Schedules debounced HPD work unless display teardown has started. */
static void ghci_dc_hpd_schedule(struct ghci_dc *dc)
{
	if (!READ_ONCE(dc->gdev->has_display) || READ_ONCE(dc->stopping))
		return;
	if (!dc->connector)
		return;

	mod_delayed_work(system_wq, &dc->hpd_work, msecs_to_jiffies(100));
}

/* Schedules or adjusts dc->watch for the next deadline or active stall check. */
static void ghci_dc_resched_watch(struct ghci_dc *dc, u64 deadline,
				  bool active, bool immediate)
{
	u64 now;
	u64 delay_ns;
	unsigned long delay_j;

	if (!READ_ONCE(dc->gdev->has_display) || READ_ONCE(dc->stopping))
		return;

	if (immediate) {
		mod_delayed_work(system_wq, &dc->watch, 0);
		return;
	}

	if (deadline == 0u && !active)
		return;

	now = ktime_get_ns();
	if (deadline != 0u) {
		delay_ns = deadline > now ? deadline - now : 0u;
		if (active && delay_ns > (u64)GHCI_WATCH_ACTIVE_MAX_MS * GHCI_MS)
			delay_ns = (u64)GHCI_WATCH_ACTIVE_MAX_MS * GHCI_MS;
	} else {
		delay_ns = (u64)GHCI_WATCH_ACTIVE_MAX_MS * GHCI_MS;
	}

	if (delay_ns < (u64)GHCI_WATCH_MIN_MS * GHCI_MS)
		delay_ns = (u64)GHCI_WATCH_MIN_MS * GHCI_MS;

	delay_j = nsecs_to_jiffies(delay_ns);
	if (delay_j == 0)
		delay_j = 1;

	/*
	 * Use schedule_delayed_work for the 1 s periodic stall fallback so
	 * frequent VSYNC interrupts do not keep pushing it forward.
	 */
	if (deadline == 0u)
		schedule_delayed_work(&dc->watch, delay_j);
	else
		mod_delayed_work(system_wq, &dc->watch, delay_j);
}

/*
 * Appends CMD_FENCE to pkt[0..dwords-1] and emits the batch in one atomic
 * ring call. Caller must reserve 6 trailing dwords in pkt[] and hold ring_lock.
 */
static int ghci_dc_emit_locked(struct ghci_dc *dc, u32 *pkt, u32 dwords,
			       u64 epoch, u64 *fence_out)
{
	struct ghci_device *gdev;
	u64 seq;
	int ret;

	gdev = dc->gdev;
	lockdep_assert_held(&gdev->ring_lock);

	seq = gdev->fence_emitted + 1u;
	ghci_fence_packet(gdev, &pkt[dwords], seq);
	ret = ghci_ring_emit_locked(gdev, pkt, dwords + 6u);
	if (ret == 0) {
		gdev->fence_emitted = seq;
		if (fence_out)
			*fence_out = seq;
		return 0;
	}

	if (ret == -ETIMEDOUT) {
		drm_err_ratelimited(&gdev->drm,
				    "display %u: ring room timed out; requesting reset\n",
				    dc->id);
		ghci_request_reset(gdev, epoch);
	}

	return ret;
}

/* Executes actions collected under dc->lock after the spinlock is released. */
static void ghci_dc_run_actions(struct ghci_dc *dc, struct ghci_act *act,
				bool from_push_work, u64 watch_dl,
				bool watch_active)
{
	struct ghci_device *gdev;
	u64 frame_ns;
	u32 i;

	gdev = dc->gdev;

	if (dc->crtc) {
		if ((act->flags & GHCI_ACT_VBLANK) || act->event)
			drm_crtc_handle_vblank(dc->crtc);
		if (act->event) {
			unsigned long ev_flags;

			spin_lock_irqsave(&gdev->drm.event_lock, ev_flags);
			drm_crtc_send_vblank_event(dc->crtc, act->event);
			spin_unlock_irqrestore(&gdev->drm.event_lock, ev_flags);
			drm_crtc_vblank_put(dc->crtc);
		}
	}

	for (i = 0; i < act->nput; i++)
		ghci_scan_ref_put(act->put[i]);

	ghci_dsq_put(gdev, act);

	if (act->flags & GHCI_ACT_REFUSED)
		dev_warn_ratelimited(gdev->drm.dev,
				     "display %u: flip refused by device\n",
				     dc->id);

	if (act->flags & GHCI_ACT_HANG)
		drm_err_ratelimited(&gdev->drm,
				    "display %u: display hung; entering dark mode\n",
				    dc->id);

	if (act->flags & GHCI_ACT_DARK_OFF) {
		hrtimer_try_to_cancel(&dc->dark_timer);
	} else if (act->flags & GHCI_ACT_DARK_ON) {
		unsigned long lock_flags;
		bool stopped;

		/*
		 * Arm dark_timer under dc->lock only while !dc->stopping so
		 * ghci_dc_stop() + hrtimer_cancel() cannot race with re-arming.
		 */
		spin_lock_irqsave(&dc->lock, lock_flags);
		stopped = dc->stopping;
		if (!stopped) {
			frame_ns = dc->o.frame_ns;
			if (frame_ns == 0u)
				frame_ns = GHCI_FRAME_NS_DEFAULT;
			hrtimer_start(&dc->dark_timer, ns_to_ktime(frame_ns),
				      HRTIMER_MODE_REL);
		}
		spin_unlock_irqrestore(&dc->lock, lock_flags);
		if (stopped)
			hrtimer_try_to_cancel(&dc->dark_timer);
	}

	if (act->flags & GHCI_ACT_WAKE)
		wake_up_all(&dc->wq);

	if (READ_ONCE(gdev->has_display) && !READ_ONCE(dc->stopping)) {
		if ((act->flags & GHCI_ACT_KICK) && !from_push_work)
			schedule_work(&dc->push_work);
		if (act->flags & GHCI_ACT_HEAL)
			schedule_work(&dc->heal_work);
		if (act->flags & GHCI_ACT_PROBE)
			ghci_dc_resched_watch(dc, watch_dl, watch_active, true);
		else
			ghci_dc_resched_watch(dc, watch_dl, watch_active, false);
	}
}

/* ---- Event ring draining and state processing ---- */

/* Resynchronizes ev_next after event ring wrap-over. Caller holds dc->lock. */
static void ghci_dc_evring_resync_locked(struct ghci_dc *dc)
{
	u64 seqs[GHCI_DC_EVENTS];
	u64 old_next;
	u32 k;

	old_next = dc->ev_next;
	for (k = 0; k < GHCI_DC_EVENTS; k++)
		seqs[k] = le64_to_cpu(READ_ONCE(dc->page->event[k].seq));

	dc->ev_next = ghci_evring_resync(seqs, GHCI_DC_EVENTS, old_next);
	dc->edid_stale = true;
	dc->stats.event_skips++;

	dev_warn_ratelimited(dc->gdev->drm.dev,
			     "display %u: event ring overflow (%llu -> %llu)\n",
			     dc->id, (unsigned long long)old_next,
			     (unsigned long long)dc->ev_next);
}

/* Drains ready records from the display's event ring under dc->lock. */
static bool ghci_dc_read_events_locked(struct ghci_dc *dc, u64 now,
				       struct ghci_act *act)
{
	u32 taken;
	bool hpd_needed;

	hpd_needed = false;
	if (dc->ev_base == 0u || !dc->page)
		return false;

	for (taken = 0; taken < GHCI_DC_EVENTS; taken++) {
		u32 idx;
		const GhciDisplayEventRecord *rec;
		u64 seq1;
		u64 seq2;
		enum ghci_evring_look look;
		u32 ev_type;
		u32 frame;
		u32 payload;
		u64 ts;

		idx = ghci_evring_slot(dc->ev_next, dc->ev_base, GHCI_DC_EVENTS);
		rec = &dc->page->event[idx];

		seq1 = le64_to_cpu(READ_ONCE(rec->seq));
		look = ghci_evring_look(seq1, dc->ev_next);
		if (look == GHCI_EVRING_EMPTY)
			break;
		if (look == GHCI_EVRING_LOST) {
			ghci_dc_evring_resync_locked(dc);
			hpd_needed = true;
			break;
		}

		dma_rmb();
		ev_type = le32_to_cpu(READ_ONCE(rec->event_type));
		frame = le32_to_cpu(READ_ONCE(rec->frame_count));
		ts = le64_to_cpu(READ_ONCE(rec->timestamp));
		payload = le32_to_cpu(READ_ONCE(rec->payload));
		dma_rmb();

		seq2 = le64_to_cpu(READ_ONCE(rec->seq));
		if (ghci_evring_look(seq2, dc->ev_next) != GHCI_EVRING_READY) {
			ghci_dc_evring_resync_locked(dc);
			hpd_needed = true;
			break;
		}

		dc->ev_next++;

		if (ev_type == GHCI_DISP_EVENT_VSYNC) {
			ghci_out_vsync(&dc->o, frame, ts, now, act);
		} else if (ev_type == GHCI_DISP_EVENT_HOTPLUG) {
			bool was_connected;
			bool now_connected;

			was_connected = dc->connected;
			now_connected = (payload & 1u) != 0u;
			dc->connected = now_connected;
			dc->edid_stale = true;
			if (!was_connected && now_connected)
				dc->link_bad = true;
			hpd_needed = true;
		} else if (ev_type == GHCI_DISP_EVENT_UNDERFLOW) {
			dc->stats.underflows++;
			dev_warn_ratelimited(dc->gdev->drm.dev,
					     "display %u: scanout underflow\n",
					     dc->id);
		} else if (ev_type == GHCI_DISP_EVENT_DISP_ERROR) {
			dc->stats.event_errors++;
			if (payload == GHCI_DISP_ERR_PROTECTED_SCANOUT)
				dev_warn_ratelimited(dc->gdev->drm.dev,
						     "display %u: protected scanout refused\n",
						     dc->id);
			else
				drm_err_ratelimited(&dc->gdev->drm,
						    "display %u: display error code %u\n",
						    dc->id, payload);
		}
	}

	return hpd_needed;
}

/* Runs one pass of event, record, completion, and deadline processing. */
static void ghci_dc_process_impl(struct ghci_dc *dc, bool from_push_work)
{
	struct ghci_device *gdev;
	struct ghci_step_in sin;
	struct ghci_act act;
	unsigned long flags;
	u64 fence;
	u64 now;
	u64 watch_dl;
	bool watch_active;
	bool was_wedged;
	bool hpd_needed;
	u32 s;
	int pl;

	gdev = dc->gdev;
	fence = gdev->fence ? ghci_fence_read(gdev) : 0u;
	now = ktime_get_ns();
	memset(&act, 0, sizeof(act));
	memset(&sin, 0, sizeof(sin));
	sin.now = now;
	sin.fence = fence;

	spin_lock_irqsave(&dc->lock, flags);

	was_wedged = dc->o.wedged;

	/* Read STATUS MMIO only when at least one active deadline has elapsed. */
	{
		u64 dl;

		dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
		if (dl != 0u && now >= dl) {
			u32 st;

			if (!READ_ONCE(gdev->running)) {
				sin.faulted = true;
			} else {
				st = ghci_read(gdev, GHCI_REG_STATUS);
				sin.faulted = (st & (GHCI_STATUS_FAULTED |
						     GHCI_STATUS_HALTED)) != 0u;
			}
		}
	}

	/* 1. Drain display event ring. */
	hpd_needed = ghci_dc_read_events_locked(dc, now, &act);

	/* 2. Sample in-flight flip completion records. */
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		sin.rec[pl].value = GHCI_REC_EMPTY;
		if (dc->o.pl[pl].st != GHCI_PL_IDLE && dc->page) {
			u32 ridx;
			const GhciFlipRecord *rec;
			u32 val;

			ridx = dc->o.pl[pl].cookie % GHCI_DC_RECORDS;
			rec = &dc->page->record[pl][ridx];
			val = le32_to_cpu(READ_ONCE(rec->value));
			sin.rec[pl].value = val;
			if ((val & GHCI_FLIP_COOKIE_MASK) == dc->o.pl[pl].cookie) {
				dma_rmb();
				sin.rec[pl].frame = le32_to_cpu(READ_ONCE(rec->frame_count));
				sin.rec[pl].ts =
					((u64)le32_to_cpu(READ_ONCE(rec->timestamp_hi)) << 32) |
					le32_to_cpu(READ_ONCE(rec->timestamp_lo));
			}
		}
	}

	/* 3. Step both Control slots and apply restore-slot release proof. */
	for (s = 0; s < 2u; s++) {
		u64 word;
		enum ghci_res sres;

		word = dc->page ? le64_to_cpu(READ_ONCE(dc->page->comp[s])) : 0u;
		if (word != 0u)
			dma_rmb();

		sres = ghci_slot_step(&dc->slot[s], word, &sin, &dc->o, &act);
		if (s == GHCI_SLOT_RESTORE && dc->slot[0].st == GHCI_SLOT_DONE) {
			enum ghci_slot_st prev_st;

			prev_st = dc->slot[1].st;
			ghci_slot_release_older(&dc->slot[1], &dc->slot[0]);
			if (prev_st == GHCI_SLOT_BUSY &&
			    dc->slot[1].st == GHCI_SLOT_DONE)
				act.flags |= GHCI_ACT_WAKE;
		}
		if (sres == GHCI_RES_TIMEOUT)
			ghci_out_mark(&dc->o, GHCI_MARK_WEDGE, 0u, now, &act);
	}

	/* 4. Advance flip state machine, deadlines, events, and heal timer. */
	sin.slots_free = (dc->slot[0].st == GHCI_SLOT_FREE &&
			  dc->slot[1].st == GHCI_SLOT_FREE);
	ghci_out_step(&dc->o, &sin, &act);

	/* 5. Take any completed async PROBE slots and resolve them immediately. */
	for (s = 0; s < 2u; s++) {
		if (dc->slot[s].st == GHCI_SLOT_DONE && dc->slot[s].async) {
			GhciDisplayState st_copy;
			enum ghci_res r;

			memset(&st_copy, 0, sizeof(st_copy));
			if (dc->slot[s].res == GHCI_RES_OK && dc->page) {
				dma_rmb();
				memcpy(&st_copy, dc->page->payload[s],
				       min_t(size_t, sizeof(st_copy),
					     GHCI_DC_PAYLOAD));
			}
			r = ghci_slot_take(&dc->slot[s]);
			ghci_out_probe_done(&dc->o, &dc->slot[s], r, &st_copy,
					    now, &act);
		}
	}

	if (act.flags & GHCI_ACT_REFUSED)
		dc->stats.refused++;
	if (!was_wedged && dc->o.wedged)
		dc->stats.hangs++;

	/* Acquire any references requested before releasing dc->lock. */
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		if (act.get[pl])
			ghci_scan_ref_get(act.get[pl]);
	}

	watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
	watch_active = ghci_dc_has_active_wait_locked(dc);

	spin_unlock_irqrestore(&dc->lock, flags);

	ghci_dc_run_actions(dc, &act, from_push_work, watch_dl, watch_active);
	if (hpd_needed)
		ghci_dc_hpd_schedule(dc);
}

/* Public entry point: drains events, records, completions, and acts. */
void ghci_dc_process(struct ghci_dc *dc)
{
	ghci_dc_process_impl(dc, false);
}

/* ---- Flip and cursor submission ---- */

/* Queues whatever flips and cursor position ghci_out_plan selects. */
int ghci_dc_push(struct ghci_dc *dc, u32 who)
{
	struct ghci_device *gdev;
	struct ghci_plan_in pin;
	struct ghci_issue iss;
	struct ghci_act act;
	unsigned long flags;
	u32 pkt[10 + 10 + 4 + 6];
	u32 count;
	u64 epoch;
	u64 watch_dl;
	bool watch_active;
	bool planned;
	int pl;
	int ret;

	gdev = dc->gdev;
	if (!READ_ONCE(dc->page) || READ_ONCE(dc->stopping))
		return -ENODEV;

	mutex_lock(&gdev->ring_lock);
	epoch = atomic64_read(&gdev->reset_epoch);
	memset(&pin, 0, sizeof(pin));
	pin.now = ktime_get_ns();
	pin.epoch = epoch;
	pin.fence = gdev->fence_emitted + 1u;
	ghci_dsq_room(gdev, epoch, &pin.room_prim, &pin.room_curs);

	spin_lock_irqsave(&dc->lock, flags);
	if (!dc->page || dc->stopping)
		planned = false;
	else
		planned = ghci_out_plan(&dc->o, who, &pin, &iss);
	if (planned) {
		for (pl = 0; pl < GHCI_PL_NUM; pl++) {
			if (iss.flip[pl])
				ghci_scan_ref_get(iss.img[pl].ref);
		}
	}
	watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
	watch_active = ghci_dc_has_active_wait_locked(dc);
	spin_unlock_irqrestore(&dc->lock, flags);

	if (!planned) {
		mutex_unlock(&gdev->ring_lock);
		ghci_dc_resched_watch(dc, watch_dl, watch_active, false);
		return 0;
	}

	/* Arm flip record slots and assemble packets before ringing doorbell. */
	count = 0;
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		u32 ridx;
		dma_addr_t rec_pa;
		u32 flip_flags;

		if (!iss.flip[pl])
			continue;

		ridx = iss.cookie[pl] % GHCI_DC_RECORDS;
		WRITE_ONCE(dc->page->record[pl][ridx].value,
			   cpu_to_le32(GHCI_REC_EMPTY));
		rec_pa = dc->page_pa +
			 offsetof(struct ghci_dc_page, record[pl][ridx]);

		flip_flags = GHCI_FLIP_FLAG_VSYNC_WAIT |
			     GHCI_FLIP_FLAG_RECORD_ENABLE;
		if (!gdev->polled)
			flip_flags |= GHCI_FLIP_FLAG_RECORD_IRQ;
		if (pl == GHCI_PL_CURS)
			flip_flags |= GHCI_FLIP_FLAG_PLANE_CURSOR;

		pkt[count++] = GHCI_MAKE_HEADER(GHCI_CMD_FLIP, 10, 0);
		pkt[count++] = dc->id;
		pkt[count++] = lower_32_bits(iss.img[pl].pa);
		pkt[count++] = upper_32_bits(iss.img[pl].pa);
		pkt[count++] = iss.img[pl].stride;
		pkt[count++] = iss.img[pl].format;
		pkt[count++] = flip_flags;
		pkt[count++] = iss.cookie[pl] & GHCI_FLIP_COOKIE_MASK;
		pkt[count++] = lower_32_bits(rec_pa);
		pkt[count++] = upper_32_bits(rec_pa);
	}

	if (iss.pos) {
		pkt[count++] = GHCI_MAKE_HEADER(GHCI_CMD_DISP_SET_CURSOR, 4, 0);
		pkt[count++] = dc->id;
		pkt[count++] = ((u32)(u16)iss.x) | ((u32)(u16)iss.y << 16);
		pkt[count++] = iss.show ? GHCI_DISP_CURSOR_SHOW : 0u;
	}

	dma_wmb();
	ret = ghci_dc_emit_locked(dc, pkt, count, epoch, NULL);
	if (ret == 0) {
		unsigned long dsq_flags;

		spin_lock_irqsave(&gdev->dsq_use.lock, dsq_flags);
		if (gdev->dsq_use.epoch == epoch) {
			if (iss.flip[GHCI_PL_PRIM])
				gdev->dsq_use.prim++;
			if (iss.flip[GHCI_PL_CURS])
				gdev->dsq_use.curs++;
			if (iss.pos)
				gdev->dsq_use.curs++;
		}
		spin_unlock_irqrestore(&gdev->dsq_use.lock, dsq_flags);

		spin_lock_irqsave(&dc->lock, flags);
		if (iss.flip[GHCI_PL_PRIM])
			dc->stats.flips++;
		if (iss.flip[GHCI_PL_CURS])
			dc->stats.flips++;
		watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
		watch_active = ghci_dc_has_active_wait_locked(dc);
		spin_unlock_irqrestore(&dc->lock, flags);

		mutex_unlock(&gdev->ring_lock);
		if (gdev->polled)
			ghci_sched_kick_poll(gdev);
		ghci_dc_resched_watch(dc, watch_dl, watch_active, false);
		return 0;
	}

	/* Emit failed: revert state machine and drop the references we took. */
	memset(&act, 0, sizeof(act));
	spin_lock_irqsave(&dc->lock, flags);
	ghci_out_undo(&dc->o, &iss, &act);
	watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
	watch_active = ghci_dc_has_active_wait_locked(dc);
	spin_unlock_irqrestore(&dc->lock, flags);
	mutex_unlock(&gdev->ring_lock);

	ghci_dc_run_actions(dc, &act, false, watch_dl, watch_active);
	return ret;
}

/* ---- Control command submission and completion ---- */

/* Builds the Control command packet dwords according to the header table. */
static u32 ghci_dc_build_ctrl_pkt(struct ghci_dc *dc, u32 slot_idx,
				  const struct ghci_dc_cmd *cmd, u64 comp_val,
				  u32 *pkt)
{
	struct ghci_device *gdev;
	dma_addr_t comp_pa;
	dma_addr_t payload_pa;
	u32 hdr_flags;
	u32 n;

	gdev = dc->gdev;
	comp_pa = dc->page_pa + offsetof(struct ghci_dc_page, comp[slot_idx]);
	payload_pa = dc->page_pa +
		     offsetof(struct ghci_dc_page, payload[slot_idx][0]);
	hdr_flags = cmd->flags | GHCI_DISP_FLAG_COMP_WRITE;
	if (!gdev->polled)
		hdr_flags |= GHCI_DISP_FLAG_COMP_IRQ;

	n = 0;
	switch (cmd->op) {
	case GHCI_CMD_DISP_SET:
		pkt[n++] = GHCI_MAKE_HEADER(GHCI_CMD_DISP_SET, 6, hdr_flags);
		pkt[n++] = dc->id;
		pkt[n++] = lower_32_bits(comp_pa);
		pkt[n++] = upper_32_bits(comp_pa);
		pkt[n++] = lower_32_bits(comp_val);
		pkt[n++] = upper_32_bits(comp_val);
		break;

	case GHCI_CMD_DISP_SET_MODE:
		pkt[n++] = GHCI_MAKE_HEADER(GHCI_CMD_DISP_SET_MODE, 8, hdr_flags);
		pkt[n++] = dc->id;
		pkt[n++] = lower_32_bits(payload_pa);
		pkt[n++] = upper_32_bits(payload_pa);
		pkt[n++] = lower_32_bits(comp_pa);
		pkt[n++] = upper_32_bits(comp_pa);
		pkt[n++] = lower_32_bits(comp_val);
		pkt[n++] = upper_32_bits(comp_val);
		break;

	case GHCI_CMD_DISP_QUERY_STATE:
		pkt[n++] = GHCI_MAKE_HEADER(GHCI_CMD_DISP_QUERY_STATE, 9, hdr_flags);
		pkt[n++] = dc->id;
		pkt[n++] = lower_32_bits(payload_pa);
		pkt[n++] = upper_32_bits(payload_pa);
		pkt[n++] = cmd->arg[0];
		pkt[n++] = lower_32_bits(comp_pa);
		pkt[n++] = upper_32_bits(comp_pa);
		pkt[n++] = lower_32_bits(comp_val);
		pkt[n++] = upper_32_bits(comp_val);
		break;

	case GHCI_CMD_DISP_QUERY_MODES:
		pkt[n++] = GHCI_MAKE_HEADER(GHCI_CMD_DISP_QUERY_MODES, 9, hdr_flags);
		pkt[n++] = dc->id;
		pkt[n++] = lower_32_bits(cmd->ext_pa);
		pkt[n++] = upper_32_bits(cmd->ext_pa);
		pkt[n++] = cmd->arg[0];
		pkt[n++] = lower_32_bits(comp_pa);
		pkt[n++] = upper_32_bits(comp_pa);
		pkt[n++] = lower_32_bits(comp_val);
		pkt[n++] = upper_32_bits(comp_val);
		break;

	case GHCI_CMD_DISP_EVENT_SETUP:
		pkt[n++] = GHCI_MAKE_HEADER(GHCI_CMD_DISP_EVENT_SETUP, 7, hdr_flags);
		pkt[n++] = dc->id;
		pkt[n++] = lower_32_bits(cmd->ext_pa);
		pkt[n++] = upper_32_bits(cmd->ext_pa);
		pkt[n++] = cmd->arg[0];
		pkt[n++] = lower_32_bits(comp_pa);
		pkt[n++] = upper_32_bits(comp_pa);
		break;

	case GHCI_CMD_DISP_I2C_XFER:
		pkt[n++] = GHCI_MAKE_HEADER(GHCI_CMD_DISP_I2C_XFER, 10, hdr_flags);
		pkt[n++] = dc->id;
		pkt[n++] = cmd->arg[0];
		pkt[n++] = cmd->arg[1];
		pkt[n++] = lower_32_bits(payload_pa);
		pkt[n++] = upper_32_bits(payload_pa);
		pkt[n++] = lower_32_bits(comp_pa);
		pkt[n++] = upper_32_bits(comp_pa);
		pkt[n++] = lower_32_bits(comp_val);
		pkt[n++] = upper_32_bits(comp_val);
		break;

	default:
		break;
	}

	return n;
}

/* Reports whether waiting on dc->wq for a BUSY slot can now return. */
static bool ghci_dc_slot_wait_done(struct ghci_dc *dc, u32 slot_idx)
{
	unsigned long flags;
	bool done;

	spin_lock_irqsave(&dc->lock, flags);
	done = !ghci_slot_wait_can_block(&dc->slot[slot_idx], &dc->o);
	spin_unlock_irqrestore(&dc->lock, flags);
	return done;
}

/*
 * Waits briefly between polling iterations. Blocks on dc->wq only when
 * interrupts are active and the slot is genuinely BUSY; otherwise sleeps with
 * usleep_range() so non-BUSY waits (in_reset, TIMEDOUT, DSQ room, S2 flips)
 * never spin on PREEMPT_NONE kernels. Sleepable process context only.
 */
static void ghci_dc_wait_brief(struct ghci_dc *dc, u32 slot_idx)
{
	if (slot_idx == GHCI_SLOT_RESTORE || dc->gdev->polled) {
		usleep_range(100, 500);
		return;
	}

	if (ghci_dc_slot_wait_done(dc, slot_idx)) {
		usleep_range(100, 500);
		return;
	}

	wait_event_timeout(dc->wq, ghci_dc_slot_wait_done(dc, slot_idx),
			   msecs_to_jiffies(5));
}

/*
 * Attempts to issue an asynchronous QUERY_STATE probe without waiting.
 * Caller holds ctrl_mutex for GHCI_SLOT_CTRL or reset_lock for GHCI_SLOT_RESTORE.
 */
static bool ghci_dc_try_issue_probe(struct ghci_dc *dc, u32 slot_idx)
{
	struct ghci_device *gdev;
	struct ghci_dc_cmd cmd;
	unsigned long flags;
	unsigned long dsq_flags;
	u32 pkt[10 + 6];
	u32 pkt_dw;
	u64 epoch;
	u64 comp_val;
	u64 watch_dl;
	bool watch_active;
	bool has_room;
	int ret;

	gdev = dc->gdev;
	if (!READ_ONCE(dc->page) || READ_ONCE(dc->stopping) ||
	    !READ_ONCE(gdev->running))
		return false;

	mutex_lock(&gdev->ring_lock);
	epoch = atomic64_read(&gdev->reset_epoch);

	spin_lock_irqsave(&dc->lock, flags);
	if (!dc->page || dc->stopping || dc->o.probe != GHCI_PROBE_WANTED ||
	    ghci_slot_may_issue(&dc->slot[slot_idx], &dc->o) != GHCI_RES_OK) {
		spin_unlock_irqrestore(&dc->lock, flags);
		mutex_unlock(&gdev->ring_lock);
		return false;
	}

	spin_lock_irqsave(&gdev->dsq_use.lock, dsq_flags);
	has_room = (gdev->dsq_use.epoch != epoch) ||
		   (gdev->dsq_use.ctrl < GHCI_DSQ_CTRL);
	spin_unlock_irqrestore(&gdev->dsq_use.lock, dsq_flags);

	if (!has_room) {
		spin_unlock_irqrestore(&dc->lock, flags);
		mutex_unlock(&gdev->ring_lock);
		return false;
	}

	dc->comp_seq = (dc->comp_seq + 1u) & GHCI_DISP_COMP_VAL_MASK;
	if (dc->comp_seq == 0u)
		dc->comp_seq = 1u;
	comp_val = dc->comp_seq;

	/* Clear any previous completion word under dc->lock before exposing BUSY. */
	WRITE_ONCE(dc->page->comp[slot_idx], 0);
	ghci_slot_issue(&dc->slot[slot_idx], GHCI_CMD_DISP_QUERY_STATE,
			comp_val, gdev->fence_emitted + 1u, epoch, true,
			&dc->o);
	spin_unlock_irqrestore(&dc->lock, flags);

	memset(&cmd, 0, sizeof(cmd));
	cmd.op = GHCI_CMD_DISP_QUERY_STATE;
	cmd.arg[0] = (u32)sizeof(GhciDisplayState);

	memset(dc->page->payload[slot_idx], 0, sizeof(GhciDisplayState));
	dma_wmb();

	pkt_dw = ghci_dc_build_ctrl_pkt(dc, slot_idx, &cmd, comp_val, pkt);
	ret = ghci_dc_emit_locked(dc, pkt, pkt_dw, epoch, NULL);
	if (ret != 0) {
		spin_lock_irqsave(&dc->lock, flags);
		ghci_slot_undo(&dc->slot[slot_idx], &dc->o, ktime_get_ns());
		watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
		watch_active = ghci_dc_has_active_wait_locked(dc);
		spin_unlock_irqrestore(&dc->lock, flags);
		mutex_unlock(&gdev->ring_lock);
		ghci_dc_resched_watch(dc, watch_dl, watch_active, false);
		return false;
	}

	spin_lock_irqsave(&gdev->dsq_use.lock, dsq_flags);
	if (gdev->dsq_use.epoch == epoch)
		gdev->dsq_use.ctrl++;
	spin_unlock_irqrestore(&gdev->dsq_use.lock, dsq_flags);

	spin_lock_irqsave(&dc->lock, flags);
	watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
	watch_active = ghci_dc_has_active_wait_locked(dc);
	spin_unlock_irqrestore(&dc->lock, flags);
	mutex_unlock(&gdev->ring_lock);

	if (gdev->polled && slot_idx != GHCI_SLOT_RESTORE)
		ghci_sched_kick_poll(gdev);
	ghci_dc_resched_watch(dc, watch_dl, watch_active, false);
	return true;
}

/* Executes one synchronous Control command on the given slot. */
enum ghci_res ghci_dc_ctrl_run(struct ghci_dc *dc, u32 slot_idx,
			       struct ghci_dc_cmd *cmd)
{
	struct ghci_device *gdev;
	struct ghci_stall restore_stall;
	unsigned long flags;
	u64 room_deadline;
	u64 room_limit;
	u64 watch_dl;
	bool watch_active;

	gdev = dc->gdev;
	if (!READ_ONCE(dc->page) || READ_ONCE(dc->stopping) ||
	    slot_idx >= 2u || cmd->len > GHCI_DC_PAYLOAD)
		return GHCI_RES_GONE;

	room_deadline = 0u;
	room_limit = (slot_idx == GHCI_SLOT_RESTORE) ?
		     GHCI_RESTORE_ROOM_WAIT_NS : GHCI_CTRL_ROOM_WAIT_NS;

	/* Stage 1: wait for slot/gate availability and DSQ room, then emit. */
	for (;;) {
		enum ghci_res may;
		unsigned long dsq_flags;
		u64 epoch;
		u64 comp_val;
		u32 pkt[10 + 6];
		u32 pkt_dw;
		bool has_room;
		int ret;

		if (slot_idx == GHCI_SLOT_RESTORE) {
			if (!READ_ONCE(gdev->running) ||
			    (ghci_read(gdev, GHCI_REG_STATUS) &
			     GHCI_STATUS_FAULTED))
				return GHCI_RES_GONE;
		}

		mutex_lock(&gdev->ring_lock);
		epoch = atomic64_read(&gdev->reset_epoch);

		spin_lock_irqsave(&dc->lock, flags);
		if (!dc->page || dc->stopping) {
			spin_unlock_irqrestore(&dc->lock, flags);
			mutex_unlock(&gdev->ring_lock);
			return GHCI_RES_GONE;
		}
		may = ghci_slot_may_issue(&dc->slot[slot_idx], &dc->o);
		if (may == GHCI_RES_GONE) {
			spin_unlock_irqrestore(&dc->lock, flags);
			mutex_unlock(&gdev->ring_lock);
			return GHCI_RES_GONE;
		}
		if (may == GHCI_RES_WAIT) {
			spin_unlock_irqrestore(&dc->lock, flags);
			mutex_unlock(&gdev->ring_lock);
			ghci_dc_process(dc);
			ghci_dc_wait_brief(dc, slot_idx);
			continue;
		}

		if (cmd->check_epoch && dc->o.settled_epoch != cmd->epoch) {
			spin_unlock_irqrestore(&dc->lock, flags);
			mutex_unlock(&gdev->ring_lock);
			return GHCI_RES_CANCELLED;
		}

		spin_lock_irqsave(&gdev->dsq_use.lock, dsq_flags);
		has_room = (gdev->dsq_use.epoch != epoch) ||
			   (gdev->dsq_use.ctrl < GHCI_DSQ_CTRL);
		spin_unlock_irqrestore(&gdev->dsq_use.lock, dsq_flags);

		if (!has_room) {
			u64 now;

			spin_unlock_irqrestore(&dc->lock, flags);
			mutex_unlock(&gdev->ring_lock);

			now = ktime_get_ns();
			if (room_deadline == 0u)
				room_deadline = now + room_limit;
			if (now >= room_deadline)
				return GHCI_RES_TIMEOUT;

			ghci_dc_process(dc);
			ghci_dc_wait_brief(dc, slot_idx);
			continue;
		}

		if (cmd->op == GHCI_CMD_DISP_EVENT_SETUP) {
			comp_val = 0u;
		} else {
			dc->comp_seq = (dc->comp_seq + 1u) & GHCI_DISP_COMP_VAL_MASK;
			if (dc->comp_seq == 0u)
				dc->comp_seq = 1u;
			comp_val = dc->comp_seq;
		}

		/* Clear any previous completion word under dc->lock before exposing BUSY. */
		WRITE_ONCE(dc->page->comp[slot_idx], 0);
		ghci_slot_issue(&dc->slot[slot_idx], cmd->op, comp_val,
				gdev->fence_emitted + 1u, epoch, false, &dc->o);
		spin_unlock_irqrestore(&dc->lock, flags);

		if (cmd->payload && cmd->len > 0u) {
			if (cmd->op == GHCI_CMD_DISP_SET_MODE ||
			    cmd->op == GHCI_CMD_DISP_I2C_XFER)
				memcpy(dc->page->payload[slot_idx],
				       cmd->payload, cmd->len);
			else
				memset(dc->page->payload[slot_idx], 0, cmd->len);
		}
		dma_wmb();

		pkt_dw = ghci_dc_build_ctrl_pkt(dc, slot_idx, cmd, comp_val, pkt);
		if (pkt_dw == 0u)
			ret = -EINVAL;
		else
			ret = ghci_dc_emit_locked(dc, pkt, pkt_dw, epoch, NULL);

		if (ret != 0) {
			spin_lock_irqsave(&dc->lock, flags);
			ghci_slot_undo(&dc->slot[slot_idx], &dc->o, ktime_get_ns());
			watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
			watch_active = ghci_dc_has_active_wait_locked(dc);
			spin_unlock_irqrestore(&dc->lock, flags);
			mutex_unlock(&gdev->ring_lock);
			ghci_dc_resched_watch(dc, watch_dl, watch_active, false);
			return GHCI_RES_CANCELLED;
		}

		spin_lock_irqsave(&gdev->dsq_use.lock, dsq_flags);
		if (gdev->dsq_use.epoch == epoch)
			gdev->dsq_use.ctrl++;
		spin_unlock_irqrestore(&gdev->dsq_use.lock, dsq_flags);

		spin_lock_irqsave(&dc->lock, flags);
		watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
		watch_active = ghci_dc_has_active_wait_locked(dc);
		spin_unlock_irqrestore(&dc->lock, flags);
		mutex_unlock(&gdev->ring_lock);

		if (gdev->polled && slot_idx != GHCI_SLOT_RESTORE)
			ghci_sched_kick_poll(gdev);
		ghci_dc_resched_watch(dc, watch_dl, watch_active, false);
		break;
	}

	/* Stage 2: wait for completion, cancellation, or timeout/give-up. */
	memset(&restore_stall, 0, sizeof(restore_stall));
	for (;;) {
		enum ghci_res res;

		ghci_dc_process(dc);

		spin_lock_irqsave(&dc->lock, flags);
		if (dc->slot[slot_idx].st == GHCI_SLOT_DONE) {
			if (cmd->payload && cmd->len > 0u &&
			    dc->slot[slot_idx].res != GHCI_RES_CANCELLED) {
				dma_rmb();
				memcpy(cmd->payload,
				       dc->page->payload[slot_idx], cmd->len);
			}
			res = ghci_slot_take(&dc->slot[slot_idx]);
			spin_unlock_irqrestore(&dc->lock, flags);
			return res;
		}

		if (dc->slot[slot_idx].st != GHCI_SLOT_BUSY) {
			spin_unlock_irqrestore(&dc->lock, flags);
			return GHCI_RES_GONE;
		}

		if (dc->o.life != GHCI_LIFE_RUN || dc->o.wedged) {
			ghci_slot_abandon(&dc->slot[slot_idx]);
			spin_unlock_irqrestore(&dc->lock, flags);
			return GHCI_RES_GONE;
		}
		spin_unlock_irqrestore(&dc->lock, flags);

		if (slot_idx == GHCI_SLOT_RESTORE) {
			u32 rptr;
			u64 fence;
			bool stalled;
			bool bad_hw;

			bad_hw = !READ_ONCE(gdev->running) ||
				 (ghci_read(gdev, GHCI_REG_STATUS) &
				  GHCI_STATUS_FAULTED) != 0u;
			rptr = bad_hw ? 0u : ghci_read(gdev, GHCI_REG_RING_RPTR);
			fence = gdev->fence ? ghci_fence_read(gdev) : 0u;
			stalled = ghci_stall_step(&restore_stall, true, rptr,
						  fence, ktime_get_ns(),
						  GHCI_RESTORE_STALL_NS);
			if (bad_hw || stalled) {
				spin_lock_irqsave(&dc->lock, flags);
				ghci_slot_abandon(&dc->slot[slot_idx]);
				spin_unlock_irqrestore(&dc->lock, flags);
				return GHCI_RES_GONE;
			}
		}

		ghci_dc_wait_brief(dc, slot_idx);
	}
}

/* ---- High-level display control operations ---- */

/* Queries live display state and resolves it according to why. */
int ghci_dc_query_state(struct ghci_dc *dc, GhciDisplayState *state,
			enum ghci_why why)
{
	struct ghci_dc_cmd cmd;
	struct ghci_act act;
	enum ghci_res res;
	unsigned long flags;
	u64 watch_dl;
	bool watch_active;
	int pl;

	memset(state, 0, sizeof(*state));
	memset(&cmd, 0, sizeof(cmd));
	cmd.op = GHCI_CMD_DISP_QUERY_STATE;
	cmd.arg[0] = (u32)sizeof(*state);
	cmd.payload = state;
	cmd.len = (u32)sizeof(*state);

	mutex_lock(&dc->ctrl_mutex);
	res = ghci_dc_ctrl_run(dc, GHCI_SLOT_CTRL, &cmd);
	mutex_unlock(&dc->ctrl_mutex);

	if (res == GHCI_RES_TIMEOUT)
		return -EBUSY;
	if (res != GHCI_RES_OK)
		return -EIO;

	memset(&act, 0, sizeof(act));
	spin_lock_irqsave(&dc->lock, flags);
	dc->connected = (state->state_flags & GHCI_DISP_STATE_CONNECTED) != 0u;
	ghci_out_resolve(&dc->o, &dc->slot[GHCI_SLOT_CTRL], state, why,
			 ktime_get_ns(), &act);
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		if (act.get[pl])
			ghci_scan_ref_get(act.get[pl]);
	}
	watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
	watch_active = ghci_dc_has_active_wait_locked(dc);
	spin_unlock_irqrestore(&dc->lock, flags);

	ghci_dc_run_actions(dc, &act, false, watch_dl, watch_active);
	return 0;
}

/* Executes one DDC/SCDC I2C transfer, retrying up to 3 times across resets. */
int ghci_dc_i2c(struct ghci_dc *dc, const struct ghci_i2c_cmd *cmd, u8 *buf,
		u32 *done)
{
	u8 xfer_buf[sizeof(GhciDisplayI2cBufHeader) + GHCI_I2C_MAX_BYTES];
	u32 attempt;

	if (cmd->len == 0u || cmd->len > GHCI_I2C_MAX_BYTES)
		return -EINVAL;
	if (done)
		*done = 0u;

	for (attempt = 0; attempt <= GHCI_I2C_MAX_RETRIES; attempt++) {
		struct ghci_dc_cmd dcmd;
		GhciDisplayI2cBufHeader *hdr;
		enum ghci_res res;
		u16 status;
		u16 bytes_done;

		memset(xfer_buf, 0, sizeof(GhciDisplayI2cBufHeader));
		if (cmd->flags & GHCI_DISP_I2C_FLAG_WRITE)
			memcpy(xfer_buf + sizeof(GhciDisplayI2cBufHeader),
			       buf, cmd->len);

		memset(&dcmd, 0, sizeof(dcmd));
		dcmd.op = GHCI_CMD_DISP_I2C_XFER;
		dcmd.flags = cmd->flags;
		dcmd.arg[0] = cmd->addr_cfg;
		dcmd.arg[1] = cmd->len;
		dcmd.payload = xfer_buf;
		dcmd.len = (u32)sizeof(GhciDisplayI2cBufHeader) + cmd->len;

		mutex_lock(&dc->ctrl_mutex);
		res = ghci_dc_ctrl_run(dc, GHCI_SLOT_CTRL, &dcmd);
		mutex_unlock(&dc->ctrl_mutex);

		if (res == GHCI_RES_TIMEOUT)
			return -EBUSY;
		if (res == GHCI_RES_CANCELLED) {
			wait_event_timeout(dc->wq,
					   !dc->o.in_reset || dc->o.wedged ||
					   dc->o.life != GHCI_LIFE_RUN,
					   msecs_to_jiffies(500));
			continue;
		}
		if (res != GHCI_RES_OK)
			return -EIO;

		hdr = (GhciDisplayI2cBufHeader *)xfer_buf;
		status = le16_to_cpu(hdr->status);
		bytes_done = min_t(u16, le16_to_cpu(hdr->bytes_done),
				   (u16)cmd->len);
		if (done)
			*done = bytes_done;

		if (status == GHCI_DISP_I2C_STATUS_OK) {
			if (!(cmd->flags & GHCI_DISP_I2C_FLAG_WRITE))
				memcpy(buf,
				       xfer_buf + sizeof(GhciDisplayI2cBufHeader),
				       bytes_done);
			return 0;
		}
		if (status == GHCI_DISP_I2C_STATUS_CANCELLED) {
			wait_event_timeout(dc->wq,
					   !dc->o.in_reset || dc->o.wedged ||
					   dc->o.life != GHCI_LIFE_RUN,
					   msecs_to_jiffies(500));
			continue;
		}
		if (status == GHCI_DISP_I2C_STATUS_NACK)
			return -ENXIO;
		if (status == GHCI_DISP_I2C_STATUS_TIMEOUT)
			return -ETIMEDOUT;
		return -EIO;
	}

	return -EIO;
}

/* Enables or disables the display event ring on the given Control slot. */
enum ghci_res ghci_dc_event_setup(struct ghci_dc *dc, u32 slot_idx, bool on)
{
	struct ghci_device *gdev;
	struct ghci_dc_cmd cmd;
	enum ghci_res res;
	unsigned long flags;
	u32 ring_cfg;

	gdev = dc->gdev;
	if (!READ_ONCE(dc->page) || READ_ONCE(dc->stopping))
		return GHCI_RES_GONE;

	memset(&cmd, 0, sizeof(cmd));
	cmd.op = GHCI_CMD_DISP_EVENT_SETUP;
	if (on) {
		memset(dc->page->event, 0, sizeof(dc->page->event));
		dma_wmb();

		/*
		 * A starved display can report an underflow for every pixel,
		 * which fills the ring and raises an interrupt each time.  The
		 * sticky UNDERFLOW bit of the display state tells it instead.
		 */
		ring_cfg = (GHCI_DC_EVENTS & 0xFFFFu) |
			   ((GHCI_DISP_EVENT_MASK_VSYNC |
			     GHCI_DISP_EVENT_MASK_HOTPLUG |
			     GHCI_DISP_EVENT_MASK_DISP_ERROR) << 16);
		if (!gdev->polled)
			ring_cfg |= GHCI_DISP_EVENT_CFG_IRQ_ENABLE;

		cmd.flags = GHCI_DISP_EVENT_FLAG_ENABLE;
		cmd.ext_pa = dc->page_pa + offsetof(struct ghci_dc_page, event);
		cmd.arg[0] = ring_cfg;
	}

	res = ghci_dc_ctrl_run(dc, slot_idx, &cmd);
	if (res == GHCI_RES_OK) {
		spin_lock_irqsave(&dc->lock, flags);
		if (on) {
			u64 next_seq;

			next_seq = dc->slot[slot_idx].word &
				   GHCI_DISP_COMP_VAL_MASK;
			if (next_seq == 0u)
				next_seq = 1u;
			dc->ev_base = next_seq;
			dc->ev_next = next_seq;
		} else {
			dc->ev_base = 0u;
			dc->ev_next = 0u;
		}
		spin_unlock_irqrestore(&dc->lock, flags);
	}

	return res;
}

/* ---- Vblank callbacks (never sleep, safe under DRM vblank locks) ---- */

void ghci_dc_vblank_enable(struct ghci_dc *dc, bool on)
{
	unsigned long flags;
	u64 watch_dl;
	bool watch_active;

	spin_lock_irqsave(&dc->lock, flags);
	ghci_out_vbl_enable(&dc->o, on, ktime_get_ns());
	watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
	watch_active = ghci_dc_has_active_wait_locked(dc);
	spin_unlock_irqrestore(&dc->lock, flags);

	if (on)
		ghci_dc_resched_watch(dc, watch_dl, watch_active, false);
}

u32 ghci_dc_vblank_count(struct ghci_dc *dc)
{
	unsigned long flags;
	u32 count;

	spin_lock_irqsave(&dc->lock, flags);
	count = dc->o.vbl_count;
	spin_unlock_irqrestore(&dc->lock, flags);
	return count;
}

bool ghci_dc_vblank_time(struct ghci_dc *dc, ktime_t *time)
{
	unsigned long flags;
	u64 ns;

	spin_lock_irqsave(&dc->lock, flags);
	ns = dc->o.vbl_ns;
	spin_unlock_irqrestore(&dc->lock, flags);

	if (ns == 0u)
		return false;

	*time = ns_to_ktime(ns);
	return true;
}

/* ---- Lifecycle marks and reset/restore helpers ---- */

/* Applies a lifecycle mark under dc->lock and runs its resulting actions. */
void ghci_dc_mark(struct ghci_dc *dc, enum ghci_mark what, u64 epoch)
{
	struct ghci_act act;
	unsigned long flags;
	u64 watch_dl;
	bool watch_active;
	bool was_wedged;
	int pl;

	memset(&act, 0, sizeof(act));
	spin_lock_irqsave(&dc->lock, flags);
	was_wedged = dc->o.wedged;
	ghci_out_mark(&dc->o, what, epoch, ktime_get_ns(), &act);
	if (!was_wedged && dc->o.wedged)
		dc->stats.hangs++;
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		if (act.get[pl])
			ghci_scan_ref_get(act.get[pl]);
	}
	watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
	watch_active = ghci_dc_has_active_wait_locked(dc);
	spin_unlock_irqrestore(&dc->lock, flags);

	ghci_dc_run_actions(dc, &act, false, watch_dl, watch_active);
}

/* Drains any ready records before reset and closes the submission gate. */
void ghci_dc_reset_begin(struct ghci_dc *dc)
{
	lockdep_assert_held(&dc->gdev->ring_lock);

	ghci_dc_process(dc);
	ghci_dc_mark(dc, GHCI_MARK_RESET_BEGIN, 0u);
}

/* Prepares one DC for post-reset restoration while reset_lock is held. */
void ghci_dc_restore_begin(struct ghci_dc *dc)
{
	struct ghci_act act;
	unsigned long flags;
	u64 now;
	u64 watch_dl;
	bool watch_active;

	memset(&act, 0, sizeof(act));
	now = ktime_get_ns();

	spin_lock_irqsave(&dc->lock, flags);
	dc->slot[GHCI_SLOT_RESTORE].st = GHCI_SLOT_FREE;
	dc->slot[GHCI_SLOT_RESTORE].async = false;
	dc->slot[GHCI_SLOT_RESTORE].deadline = 0u;
	ghci_out_mark(&dc->o, GHCI_MARK_UNWEDGE, 0u, now, &act);
	if (dc->o.life == GHCI_LIFE_DEAD)
		ghci_out_mark(&dc->o, GHCI_MARK_RESUME, 0u, now, &act);
	watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
	watch_active = ghci_dc_has_active_wait_locked(dc);
	spin_unlock_irqrestore(&dc->lock, flags);

	ghci_dc_run_actions(dc, &act, false, watch_dl, watch_active);
}

/* Opens the post-reset gate under ring_lock and dc->lock and marks EDID stale. */
void ghci_dc_settle(struct ghci_dc *dc)
{
	struct ghci_device *gdev;
	struct ghci_act act;
	unsigned long flags;
	u64 epoch;
	u64 watch_dl;
	bool watch_active;

	gdev = dc->gdev;
	memset(&act, 0, sizeof(act));

	mutex_lock(&gdev->ring_lock);
	epoch = atomic64_read(&gdev->reset_epoch);
	spin_lock_irqsave(&dc->lock, flags);
	ghci_out_mark(&dc->o, GHCI_MARK_SETTLE, epoch, ktime_get_ns(), &act);
	dc->edid_stale = true;
	watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
	watch_active = ghci_dc_has_active_wait_locked(dc);
	spin_unlock_irqrestore(&dc->lock, flags);
	mutex_unlock(&gdev->ring_lock);

	ghci_dc_run_actions(dc, &act, false, watch_dl, watch_active);
	ghci_dc_hpd_schedule(dc);
	if (gdev->polled)
		ghci_sched_kick_poll(gdev);
}

/*
 * Classifies a failed slot-0 restore command: returns false when the ring
 * faulted, stopped, or stalled (restore exit), or true after wedging just this
 * display controller.
 */
static bool ghci_dc_restore_handle_err(struct ghci_dc *dc, enum ghci_res res)
{
	struct ghci_device *gdev;
	unsigned long flags;
	bool wedged;

	gdev = dc->gdev;
	if (!READ_ONCE(gdev->running) ||
	    (ghci_read(gdev, GHCI_REG_STATUS) & GHCI_STATUS_FAULTED) ||
	    res == GHCI_RES_CANCELLED)
		return false;

	if (res == GHCI_RES_TIMEOUT) {
		ghci_dc_mark(dc, GHCI_MARK_WEDGE, 0u);
		return true;
	}

	spin_lock_irqsave(&dc->lock, flags);
	wedged = dc->o.wedged;
	spin_unlock_irqrestore(&dc->lock, flags);

	if (wedged)
		return true;

	return false;
}

/* Waits for the ring fence of a restore push while watching for restore exit. */
static bool ghci_dc_restore_wait_fence(struct ghci_dc *dc, u64 target_fence)
{
	struct ghci_device *gdev;
	struct ghci_stall stall;

	gdev = dc->gdev;
	memset(&stall, 0, sizeof(stall));

	for (;;) {
		u32 rptr;
		u64 fence;

		ghci_dc_process(dc);

		if (!READ_ONCE(gdev->running) ||
		    (ghci_read(gdev, GHCI_REG_STATUS) & GHCI_STATUS_FAULTED))
			return false;

		fence = gdev->fence ? ghci_fence_read(gdev) : 0u;
		if ((s64)(fence - target_fence) >= 0)
			return true;

		rptr = ghci_read(gdev, GHCI_REG_RING_RPTR);
		if (ghci_stall_step(&stall, true, rptr, fence,
				    ktime_get_ns(), GHCI_RESTORE_STALL_NS))
			return false;

		usleep_range(100, 500);
	}
}

/*
 * Runs post-reset restoration steps R1 to R4 on one display controller with
 * reset_lock held. Returns false if the ring faulted or stalled and the whole
 * restore must exit immediately.
 */
bool ghci_dc_restore_one(struct ghci_dc *dc, bool state_lost)
{
	GhciDisplayState state;
	struct ghci_dc_cmd cmd;
	struct ghci_act act;
	enum ghci_res res;
	unsigned long flags;
	u64 watch_dl;
	bool watch_active;
	int pl;

	spin_lock_irqsave(&dc->lock, flags);
	if (dc->o.life == GHCI_LIFE_SUSPENDED) {
		spin_unlock_irqrestore(&dc->lock, flags);
		return true;
	}
	spin_unlock_irqrestore(&dc->lock, flags);

	if (state_lost)
		ghci_dc_mark(dc, GHCI_MARK_CLEAR_OK, 0u);

	/* R1: query live state to settle pre-reset flips and inspect hw state. */
	memset(&state, 0, sizeof(state));
	memset(&cmd, 0, sizeof(cmd));
	cmd.op = GHCI_CMD_DISP_QUERY_STATE;
	cmd.arg[0] = (u32)sizeof(state);
	cmd.payload = &state;
	cmd.len = (u32)sizeof(state);

	res = ghci_dc_ctrl_run(dc, GHCI_SLOT_RESTORE, &cmd);
	if (res != GHCI_RES_OK)
		return ghci_dc_restore_handle_err(dc, res);

	memset(&act, 0, sizeof(act));
	spin_lock_irqsave(&dc->lock, flags);
	dc->connected = (state.state_flags & GHCI_DISP_STATE_CONNECTED) != 0u;
	ghci_out_resolve(&dc->o, &dc->slot[GHCI_SLOT_RESTORE], &state,
			 GHCI_WHY_RESTORE, ktime_get_ns(), &act);
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		if (act.get[pl])
			ghci_scan_ref_get(act.get[pl]);
	}
	watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
	watch_active = ghci_dc_has_active_wait_locked(dc);
	spin_unlock_irqrestore(&dc->lock, flags);
	ghci_dc_run_actions(dc, &act, false, watch_dl, watch_active);

	/* R2: zero and re-enable the display event ring. */
	res = ghci_dc_event_setup(dc, GHCI_SLOT_RESTORE, true);
	if (res != GHCI_RES_OK)
		return ghci_dc_restore_handle_err(dc, res);

	/* R3: query state again to refresh connection and vblank baseline. */
	memset(&state, 0, sizeof(state));
	memset(&cmd, 0, sizeof(cmd));
	cmd.op = GHCI_CMD_DISP_QUERY_STATE;
	cmd.arg[0] = (u32)sizeof(state);
	cmd.payload = &state;
	cmd.len = (u32)sizeof(state);

	res = ghci_dc_ctrl_run(dc, GHCI_SLOT_RESTORE, &cmd);
	if (res != GHCI_RES_OK)
		return ghci_dc_restore_handle_err(dc, res);

	memset(&act, 0, sizeof(act));
	spin_lock_irqsave(&dc->lock, flags);
	dc->connected = (state.state_flags & GHCI_DISP_STATE_CONNECTED) != 0u;
	ghci_out_resolve(&dc->o, &dc->slot[GHCI_SLOT_RESTORE], &state,
			 GHCI_WHY_BASE, ktime_get_ns(), &act);
	watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
	watch_active = ghci_dc_has_active_wait_locked(dc);
	spin_unlock_irqrestore(&dc->lock, flags);
	ghci_dc_run_actions(dc, &act, false, watch_dl, watch_active);

	/* R4: converge hardware to want using the shared goal runner. */
	return ghci_dc_goal_run(dc, GHCI_SLOT_RESTORE, &state.active_mode,
				true, false);
}

/* Converges one display to want for both post-reset restore and heal_work. */
static bool ghci_dc_goal_run(struct ghci_dc *dc, u32 slot_idx,
			     const GhciDisplayModeDesc *active_mode,
			     bool in_restore, bool owner)
{
	struct ghci_device *gdev;
	enum ghci_goal goal;
	enum ghci_seq_cmd end;
	unsigned long flags;

	gdev = dc->gdev;

	spin_lock_irqsave(&dc->lock, flags);
	goal = ghci_out_goal(&dc->o, active_mode, owner);
	spin_unlock_irqrestore(&dc->lock, flags);

	switch (goal) {
	case GHCI_GOAL_NONE:
		return true;

	case GHCI_GOAL_PUSH: {
		int ret;

		ret = ghci_dc_push(dc, in_restore ? GHCI_WHO_RESTORE : 0u);
		if (ret != 0)
			return false;

		if (in_restore) {
			u64 f_target;

			mutex_lock(&gdev->ring_lock);
			f_target = gdev->fence_emitted;
			mutex_unlock(&gdev->ring_lock);

			if (!ghci_dc_restore_wait_fence(dc, f_target))
				return false;
		}

		ghci_dc_mark(dc, GHCI_MARK_ON_OK, 0u);
		return true;
	}

	case GHCI_GOAL_DARKEN:
	case GHCI_GOAL_LINK_BAD:
		spin_lock_irqsave(&dc->lock, flags);
		memset(&dc->seq, 0, sizeof(dc->seq));
		dc->seq.kind = GHCI_SEQ_DARKEN;
		dc->seq.nested = true;
		dc->seq.in_restore = in_restore;
		(void)ghci_seq_start(&dc->seq, &dc->o);
		spin_unlock_irqrestore(&dc->lock, flags);

		end = ghci_dc_seq_run(dc, slot_idx);
		if (in_restore && end != GHCI_SEQ_DONE) {
			if (!ghci_dc_restore_handle_err(dc, dc->seq.gone ?
							GHCI_RES_GONE :
							GHCI_RES_OK))
				return false;
		}

		if (goal == GHCI_GOAL_LINK_BAD) {
			ghci_dc_mark(dc, GHCI_MARK_DARK, 0u);
			spin_lock_irqsave(&dc->lock, flags);
			dc->link_bad = true;
			spin_unlock_irqrestore(&dc->lock, flags);
			ghci_dc_hpd_schedule(dc);
		}
		return true;

	case GHCI_GOAL_LIGHT:
		spin_lock_irqsave(&dc->lock, flags);
		memset(&dc->seq, 0, sizeof(dc->seq));
		dc->seq.kind = GHCI_SEQ_LIGHT;
		dc->seq.nested = true;
		dc->seq.in_restore = in_restore;
		(void)ghci_seq_start(&dc->seq, &dc->o);
		spin_unlock_irqrestore(&dc->lock, flags);

		end = ghci_dc_seq_run(dc, slot_idx);
		if (in_restore && end != GHCI_SEQ_DONE) {
			if (!ghci_dc_restore_handle_err(dc, dc->seq.gone ?
							GHCI_RES_GONE :
							GHCI_RES_OK))
				return false;
		}
		return true;
	}

	return true;
}

/* ---- Enable / disable sequences and fast plane updates ---- */

/* Executes one Control command for a sequence, taking ctrl_mutex for slot 1. */
static enum ghci_res ghci_dc_seq_ctrl(struct ghci_dc *dc, u32 slot_idx,
				      struct ghci_dc_cmd *cmd)
{
	enum ghci_res res;

	if (slot_idx == GHCI_SLOT_CTRL) {
		mutex_lock(&dc->ctrl_mutex);
		res = ghci_dc_ctrl_run(dc, slot_idx, cmd);
		mutex_unlock(&dc->ctrl_mutex);
	} else {
		res = ghci_dc_ctrl_run(dc, slot_idx, cmd);
	}

	if (res == GHCI_RES_TIMEOUT) {
		ghci_dc_mark(dc, GHCI_MARK_WEDGE, 0u);
		return GHCI_RES_GONE;
	}

	return res;
}

/* Waits for S2 flips and cursor position to settle on the given slot. */
static enum ghci_res ghci_dc_seq_do_flips(struct ghci_dc *dc, u32 slot_idx)
{
	struct ghci_device *gdev;
	struct ghci_stall stall;
	unsigned long flags;
	u32 who;

	gdev = dc->gdev;
	who = GHCI_WHO_SEQ;
	if (slot_idx == GHCI_SLOT_RESTORE)
		who |= GHCI_WHO_RESTORE;
	memset(&stall, 0, sizeof(stall));

	for (;;) {
		enum ghci_res fl;
		int ret;

		spin_lock_irqsave(&dc->lock, flags);
		fl = ghci_seq_flips(&dc->seq, &dc->o);
		spin_unlock_irqrestore(&dc->lock, flags);
		if (fl != GHCI_RES_WAIT)
			return fl;

		ret = ghci_dc_push(dc, who);
		if (ret != 0)
			return dc->seq.in_restore ? GHCI_RES_GONE :
						    GHCI_RES_CANCELLED;

		ghci_dc_process(dc);

		spin_lock_irqsave(&dc->lock, flags);
		fl = ghci_seq_flips(&dc->seq, &dc->o);
		spin_unlock_irqrestore(&dc->lock, flags);
		if (fl != GHCI_RES_WAIT)
			return fl;

		if (slot_idx == GHCI_SLOT_RESTORE) {
			u32 rptr;
			u64 fence;
			bool bad_hw;
			bool need_probe;

			spin_lock_irqsave(&dc->lock, flags);
			need_probe = (dc->o.probe == GHCI_PROBE_WANTED);
			spin_unlock_irqrestore(&dc->lock, flags);
			if (need_probe)
				(void)ghci_dc_try_issue_probe(dc, GHCI_SLOT_RESTORE);

			bad_hw = !READ_ONCE(gdev->running) ||
				 (ghci_read(gdev, GHCI_REG_STATUS) &
				  GHCI_STATUS_FAULTED) != 0u;
			rptr = bad_hw ? 0u : ghci_read(gdev, GHCI_REG_RING_RPTR);
			fence = gdev->fence ? ghci_fence_read(gdev) : 0u;
			if (bad_hw ||
			    ghci_stall_step(&stall, true, rptr, fence,
					    ktime_get_ns(),
					    GHCI_RESTORE_STALL_NS))
				return GHCI_RES_GONE;
		}

		ghci_dc_wait_brief(dc, slot_idx);
	}
}

/* Reports whether a GHCI_SEQ_RETRY wait can leave its wait loop. */
static bool ghci_dc_seq_retry_ready(struct ghci_dc *dc)
{
	unsigned long flags;
	bool ready;

	spin_lock_irqsave(&dc->lock, flags);
	ready = ghci_seq_may_retry(&dc->seq, &dc->o);
	spin_unlock_irqrestore(&dc->lock, flags);
	return ready;
}

/* Reports whether programming ownership wait in ghci_dc_prog_begin can resume. */
static bool ghci_dc_prog_ready(struct ghci_dc *dc)
{
	unsigned long flags;
	bool ready;

	spin_lock_irqsave(&dc->lock, flags);
	ready = (!dc->o.programming && !dc->o.in_reset) ||
		dc->o.wedged || dc->o.life != GHCI_LIFE_RUN;
	spin_unlock_irqrestore(&dc->lock, flags);
	return ready;
}

/* Sends want.mode to the device, for the step GHCI_SEQ_MODE. */
static enum ghci_res ghci_dc_seq_mode(struct ghci_dc *dc, u32 slot_idx,
				      struct ghci_dc_cmd *cmd)
{
	GhciDisplayModeDesc want, desc;
	enum ghci_res res;
	unsigned long flags;
	u32 mstat;
	u32 try;

	spin_lock_irqsave(&dc->lock, flags);
	want = dc->o.want.mode;
	spin_unlock_irqrestore(&dc->lock, flags);

	cmd->op = GHCI_CMD_DISP_SET_MODE;
	cmd->payload = &desc;
	cmd->len = (u32)sizeof(desc);
	for (try = 0u;; try++) {
		desc = want;
		/* Pre-fill sentinel so a bus error cannot leave status == 0 (OK). */
		desc.status = GHCI_DISP_MODE_STATUS_UNWRITTEN;
		cmd->flags = try == 0u ? GHCI_DISP_SET_MODE_FLAG_CHECK_ONLY : 0u;
		res = ghci_dc_seq_ctrl(dc, slot_idx, cmd);
		mstat = le32_to_cpu(desc.status);
		res = ghci_mode_cmd_result(try, res, mstat);
		if (res != GHCI_RES_WAIT)
			break;
	}

	if (res != GHCI_RES_REJECTED)
		return res;

	/* Once for each mode; dc->refused is written at the end of the sequence. */
	if (!ghci_mode_same(&dc->refused, &want)) {
		drm_err(&dc->gdev->drm,
			"display %u: mode refused (status %u): sent %*ph\n",
			dc->id, mstat, 28, &want);
		if (dc->num_fixed > 0u)
			drm_err(&dc->gdev->drm,
				"display %u: the device's first mode: %*ph\n",
				dc->id, 28, &dc->fixed[0]);
	}
	return GHCI_RES_REJECTED;
}

/* Executes the sequence in dc->seq until DONE, FAIL, or YIELD. */
enum ghci_seq_cmd ghci_dc_seq_run(struct ghci_dc *dc, u32 slot_idx)
{
	unsigned long flags;

	for (;;) {
		struct ghci_dc_cmd dcmd;
		struct ghci_act act;
		enum ghci_seq_cmd at;
		enum ghci_seq_cmd next;
		enum ghci_res res;
		u64 watch_dl;
		bool watch_active;
		bool notify;
		int pl;

		spin_lock_irqsave(&dc->lock, flags);
		at = dc->seq.at;
		spin_unlock_irqrestore(&dc->lock, flags);

		if (at == GHCI_SEQ_DONE || at == GHCI_SEQ_FAIL ||
		    at == GHCI_SEQ_YIELD)
			return at;

		if (at == GHCI_SEQ_RETRY) {
			for (;;) {
				bool ready;

				ghci_dc_process(dc);
				spin_lock_irqsave(&dc->lock, flags);
				ready = ghci_seq_may_retry(&dc->seq, &dc->o);
				if (ready)
					next = ghci_seq_start(&dc->seq, &dc->o);
				spin_unlock_irqrestore(&dc->lock, flags);
				if (ready)
					break;
				wait_event_timeout(dc->wq,
						   ghci_dc_seq_retry_ready(dc),
						   msecs_to_jiffies(20));
			}
			continue;
		}

		memset(&dcmd, 0, sizeof(dcmd));
		dcmd.check_epoch = !dc->seq.in_restore;
		dcmd.epoch = dc->seq.epoch;
		res = GHCI_RES_GONE;

		switch (at) {
		case GHCI_SEQ_CLEAR:
			dcmd.op = GHCI_CMD_DISP_SET;
			dcmd.flags = GHCI_DISP_SET_FLAG_RESET;
			res = ghci_dc_seq_ctrl(dc, slot_idx, &dcmd);
			/*
			 * Completing the first DISP_SET(RESET=1) hands display
			 * ownership over from any boot framebuffer; close the
			 * local BAR window now.
			 */
			if (res == GHCI_RES_OK &&
			    (dc->gdev->boot_caps & GHCI_BOOT_CAP_BOOT_DISP))
				ghci_hw_close_local_window(dc->gdev);
			break;

		case GHCI_SEQ_FLIPS:
			res = ghci_dc_seq_do_flips(dc, slot_idx);
			break;

		case GHCI_SEQ_MODE:
			res = ghci_dc_seq_mode(dc, slot_idx, &dcmd);
			break;

		case GHCI_SEQ_ON:
			dcmd.op = GHCI_CMD_DISP_SET;
			dcmd.flags = GHCI_DISP_SET_FLAG_ENABLE;
			res = ghci_dc_seq_ctrl(dc, slot_idx, &dcmd);
			break;

		case GHCI_SEQ_QUERY: {
			GhciDisplayState st;

			memset(&st, 0, sizeof(st));
			dcmd.op = GHCI_CMD_DISP_QUERY_STATE;
			dcmd.arg[0] = (u32)sizeof(st);
			dcmd.payload = &st;
			dcmd.len = (u32)sizeof(st);
			res = ghci_dc_seq_ctrl(dc, slot_idx, &dcmd);
			if (res == GHCI_RES_OK) {
				memset(&act, 0, sizeof(act));
				spin_lock_irqsave(&dc->lock, flags);
				dc->connected = (st.state_flags &
						 GHCI_DISP_STATE_CONNECTED) != 0u;
				ghci_out_resolve(&dc->o, &dc->slot[slot_idx],
						 &st, GHCI_WHY_BASE,
						 ktime_get_ns(), &act);
				watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
				watch_active = ghci_dc_has_active_wait_locked(dc);
				spin_unlock_irqrestore(&dc->lock, flags);
				ghci_dc_run_actions(dc, &act, false,
						    watch_dl, watch_active);
			}
			break;
		}

		default:
			return at;
		}

		memset(&act, 0, sizeof(act));
		spin_lock_irqsave(&dc->lock, flags);
		next = ghci_seq_step(&dc->seq, res, &dc->o, ktime_get_ns(), &act);
		if (next == GHCI_SEQ_YIELD || next == GHCI_SEQ_DONE)
			memset(&dc->refused, 0, sizeof(dc->refused));
		notify = next == GHCI_SEQ_FAIL && dc->seq.bad_mode &&
			 ghci_mode_refused(&dc->refused, &dc->o.want.mode);
		if (notify)
			dc->link_bad = true;
		for (pl = 0; pl < GHCI_PL_NUM; pl++) {
			if (act.get[pl])
				ghci_scan_ref_get(act.get[pl]);
		}
		watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
		watch_active = ghci_dc_has_active_wait_locked(dc);
		spin_unlock_irqrestore(&dc->lock, flags);

		ghci_dc_run_actions(dc, &act, false, watch_dl, watch_active);
		if (notify)
			ghci_dc_hpd_schedule(dc);

		if (next == GHCI_SEQ_DONE || next == GHCI_SEQ_FAIL ||
		    next == GHCI_SEQ_YIELD)
			return next;
	}
}

/* Takes sequence ownership and writes want atomically under ring_lock + dc->lock. */
int ghci_dc_prog_begin(struct ghci_dc *dc, const struct ghci_want *want)
{
	struct ghci_device *gdev;
	struct ghci_act act;
	unsigned long flags;
	u64 watch_dl;
	bool watch_active;

	gdev = dc->gdev;

	for (;;) {
		enum ghci_res r;

		memset(&act, 0, sizeof(act));
		mutex_lock(&gdev->ring_lock);
		spin_lock_irqsave(&dc->lock, flags);
		if (dc->stopping) {
			/* Drop caller's references without installing want after teardown. */
			ghci_out_put(&act, want->img[GHCI_PL_PRIM].ref);
			ghci_out_put(&act, want->img[GHCI_PL_CURS].ref);
			spin_unlock_irqrestore(&dc->lock, flags);
			mutex_unlock(&gdev->ring_lock);
			ghci_dc_run_actions(dc, &act, false, 0u, false);
			return -EIO;
		}
		r = ghci_out_prog_begin(&dc->o, &dc->seq, false);
		if (r == GHCI_RES_WAIT) {
			spin_unlock_irqrestore(&dc->lock, flags);
			mutex_unlock(&gdev->ring_lock);
			ghci_dc_process(dc);
			wait_event_timeout(dc->wq,
					   ghci_dc_prog_ready(dc),
					   msecs_to_jiffies(20));
			continue;
		}

		/* Takes ownership of want's image references for both OK and GONE. */
		(void)ghci_out_set_want(&dc->o, want,
					GHCI_CH_MODE | GHCI_CH_PRIM |
					GHCI_CH_CURS | GHCI_CH_POS,
					NULL, ktime_get_ns(), &act);
		watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
		watch_active = ghci_dc_has_active_wait_locked(dc);
		spin_unlock_irqrestore(&dc->lock, flags);
		mutex_unlock(&gdev->ring_lock);

		ghci_dc_run_actions(dc, &act, false, watch_dl, watch_active);
		return (r == GHCI_RES_OK) ? 0 : -EIO;
	}
}

/* Releases sequence ownership under ring_lock + dc->lock and kicks pending work. */
void ghci_dc_prog_end(struct ghci_dc *dc)
{
	struct ghci_device *gdev;
	struct ghci_act act;
	unsigned long flags;
	u64 watch_dl;
	bool watch_active;

	gdev = dc->gdev;
	memset(&act, 0, sizeof(act));

	mutex_lock(&gdev->ring_lock);
	spin_lock_irqsave(&dc->lock, flags);
	ghci_out_prog_end(&dc->o, &dc->seq, ktime_get_ns(), &act);
	watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
	watch_active = ghci_dc_has_active_wait_locked(dc);
	spin_unlock_irqrestore(&dc->lock, flags);
	mutex_unlock(&gdev->ring_lock);

	ghci_dc_run_actions(dc, &act, false, watch_dl, watch_active);
	if (gdev->polled)
		ghci_sched_kick_poll(gdev);
}

/* Runs S0 to S4 (YIELD) of the LIGHT sequence and reports the sequence epoch. */
int ghci_dc_prepare(struct ghci_dc *dc, u64 *epoch)
{
	unsigned long flags;
	enum ghci_seq_cmd end;

	spin_lock_irqsave(&dc->lock, flags);
	if (dc->seq.at != GHCI_SEQ_YIELD) {
		dc->seq.kind = GHCI_SEQ_LIGHT;
		dc->seq.nested = false;
		dc->seq.in_restore = false;
		(void)ghci_seq_start(&dc->seq, &dc->o);
	}
	spin_unlock_irqrestore(&dc->lock, flags);

	end = ghci_dc_seq_run(dc, GHCI_SLOT_CTRL);
	if (end == GHCI_SEQ_YIELD) {
		*epoch = dc->seq.epoch;
		return 0;
	}

	return -EIO;
}

/* Resumes from S4 (YIELD) through S5 and S6, returning -EAGAIN to re-run SCDC. */
int ghci_dc_enable(struct ghci_dc *dc, u64 epoch)
{
	struct ghci_act act;
	unsigned long flags;
	enum ghci_seq_cmd next;
	enum ghci_seq_cmd end;
	enum ghci_res res;
	u64 watch_dl;
	bool watch_active;

	memset(&act, 0, sizeof(act));
	spin_lock_irqsave(&dc->lock, flags);
	if (dc->seq.at == GHCI_SEQ_YIELD && !dc->o.in_reset &&
	    dc->o.settled_epoch == epoch && dc->o.life == GHCI_LIFE_RUN &&
	    !dc->o.wedged)
		res = GHCI_RES_OK;
	else
		res = GHCI_RES_CANCELLED;
	next = ghci_seq_step(&dc->seq, res, &dc->o, ktime_get_ns(), &act);
	watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
	watch_active = ghci_dc_has_active_wait_locked(dc);
	spin_unlock_irqrestore(&dc->lock, flags);

	ghci_dc_run_actions(dc, &act, false, watch_dl, watch_active);

	if (next == GHCI_SEQ_FAIL)
		return -EIO;

	end = ghci_dc_seq_run(dc, GHCI_SLOT_CTRL);
	if (end == GHCI_SEQ_DONE)
		return 0;
	if (end == GHCI_SEQ_YIELD)
		return -EAGAIN;

	return -EIO;
}

/* Turns the display off via DARKEN (DISP_SET RESET=1) and releases images. */
int ghci_dc_disable(struct ghci_dc *dc)
{
	struct ghci_want want;
	unsigned long flags;
	enum ghci_seq_cmd end;
	int ret;

	memset(&want, 0, sizeof(want));
	want.on = false;

	ret = ghci_dc_prog_begin(dc, &want);
	if (ret != 0)
		return ret;

	spin_lock_irqsave(&dc->lock, flags);
	dc->seq.kind = GHCI_SEQ_DARKEN;
	dc->seq.nested = true;
	dc->seq.in_restore = false;
	(void)ghci_seq_start(&dc->seq, &dc->o);
	spin_unlock_irqrestore(&dc->lock, flags);

	end = ghci_dc_seq_run(dc, GHCI_SLOT_CTRL);
	ghci_dc_prog_end(dc);

	return (end == GHCI_SEQ_DONE) ? 0 : -EIO;
}

/* Updates wanted images and/or cursor position and pushes without waiting. */
bool ghci_dc_update(struct ghci_dc *dc, const struct ghci_want *want,
		    u32 change, struct drm_pending_vblank_event *event)
{
	struct ghci_act act;
	unsigned long flags;
	u64 watch_dl;
	bool watch_active;
	bool taken;

	memset(&act, 0, sizeof(act));
	spin_lock_irqsave(&dc->lock, flags);
	if (dc->stopping) {
		int pl;

		for (pl = 0; pl < GHCI_PL_NUM; pl++) {
			if (change & (1u << pl))
				ghci_out_put(&act, want->img[pl].ref);
		}
		spin_unlock_irqrestore(&dc->lock, flags);
		ghci_dc_run_actions(dc, &act, false, 0u, false);
		return false;
	}
	taken = ghci_out_set_want(&dc->o, want, change, event, ktime_get_ns(),
				  &act);
	watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
	watch_active = ghci_dc_has_active_wait_locked(dc);
	spin_unlock_irqrestore(&dc->lock, flags);

	ghci_dc_run_actions(dc, &act, false, watch_dl, watch_active);
	(void)ghci_dc_push(dc, 0u);
	return taken;
}

/* ---- Workqueues and timers ---- */

/* Processes once and pushes pending flips/cursor without self-requeue loops. */
static void ghci_dc_push_fn(struct work_struct *work)
{
	struct ghci_dc *dc;

	dc = container_of(work, struct ghci_dc, push_work);
	if (READ_ONCE(dc->stopping))
		return;
	ghci_dc_process_impl(dc, true);
	(void)ghci_dc_push(dc, 0u);
}

/* Monitors display deadlines and pre-decode primary ring progress. */
static void ghci_dc_watch_fn(struct work_struct *work)
{
	struct ghci_dc *dc;
	struct ghci_device *gdev;
	unsigned long flags;
	u64 now;
	u64 fence;
	u64 epoch;
	u64 limit;
	u64 watch_dl;
	u32 status;
	u32 rptr;
	bool waiting_decode;
	bool need_probe;
	bool faulted;
	bool watch_active;

	dc = container_of(work, struct ghci_dc, watch.work);
	gdev = dc->gdev;

	if (READ_ONCE(dc->stopping))
		return;

	if (!READ_ONCE(gdev->running)) {
		ghci_dc_process(dc);
		return;
	}

	status = ghci_read(gdev, GHCI_REG_STATUS);
	faulted = (status & (GHCI_STATUS_FAULTED | GHCI_STATUS_HALTED)) != 0u;
	if (status & GHCI_STATUS_FAULTED)
		ghci_sched_queue_fault(gdev);

	ghci_dc_process(dc);

	/* Issue an async QUERY_STATE probe if requested and slot 1 is available. */
	spin_lock_irqsave(&dc->lock, flags);
	need_probe = !faulted && dc->o.probe == GHCI_PROBE_WANTED &&
		     !dc->o.in_reset && !dc->o.wedged &&
		     dc->o.life == GHCI_LIFE_RUN;
	spin_unlock_irqrestore(&dc->lock, flags);

	if (need_probe && mutex_trylock(&dc->ctrl_mutex)) {
		(void)ghci_dc_try_issue_probe(dc, GHCI_SLOT_CTRL);
		mutex_unlock(&dc->ctrl_mutex);
	}

	/* Watch for a primary ring stall before decode of queued display work. */
	spin_lock_irqsave(&dc->lock, flags);
	waiting_decode = false;
	if (dc->o.life == GHCI_LIFE_RUN && !dc->o.in_reset &&
	    !dc->o.wedged && !faulted) {
		if (dc->o.pl[GHCI_PL_PRIM].st == GHCI_PL_QUEUED ||
		    dc->o.pl[GHCI_PL_CURS].st == GHCI_PL_QUEUED ||
		    (dc->slot[0].st == GHCI_SLOT_BUSY && dc->slot[0].deadline == 0u) ||
		    (dc->slot[1].st == GHCI_SLOT_BUSY && dc->slot[1].deadline == 0u))
			waiting_decode = true;
	}
	watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
	watch_active = ghci_dc_has_active_wait_locked(dc);
	spin_unlock_irqrestore(&dc->lock, flags);

	now = ktime_get_ns();
	rptr = ghci_read(gdev, GHCI_REG_RING_RPTR);
	fence = gdev->fence ? ghci_fence_read(gdev) : 0u;
	limit = (max_t(u64, (u64)gdev->halt_wait_ms * 2ULL, 5000ULL) + 1000ULL) *
		GHCI_MS;

	if (ghci_stall_step(&dc->stall, waiting_decode, rptr, fence, now, limit)) {
		epoch = atomic64_read(&gdev->reset_epoch);
		drm_err_ratelimited(&gdev->drm,
				    "display %u: ring stalled before decode; requesting reset\n",
				    dc->id);
		ghci_request_reset(gdev, epoch);
	}

	ghci_dc_resched_watch(dc, watch_dl, watch_active, false);
}

/* Attempts to recover a wedged or ring-disabled display controller. */
static void ghci_dc_heal_fn(struct work_struct *work)
{
	struct ghci_dc *dc;
	struct ghci_device *gdev;
	unsigned long flags;
	enum ghci_res r;
	u32 attempt;

	dc = container_of(work, struct ghci_dc, heal_work);
	gdev = dc->gdev;

	if (!READ_ONCE(gdev->has_display) || READ_ONCE(dc->stopping))
		return;

	/* Take programming ownership without blocking; step retries in 1 s if busy. */
	mutex_lock(&gdev->ring_lock);
	spin_lock_irqsave(&dc->lock, flags);
	r = ghci_out_prog_begin(&dc->o, &dc->seq, true);
	if (r == GHCI_RES_OK)
		dc->stats.heals++;
	spin_unlock_irqrestore(&dc->lock, flags);
	mutex_unlock(&gdev->ring_lock);

	if (r != GHCI_RES_OK)
		return;

	for (attempt = 0; attempt <= GHCI_SEQ_TRIES; attempt++) {
		GhciDisplayState state;
		struct ghci_dc_cmd cmd;
		struct ghci_act act;
		enum ghci_res res;
		u64 watch_dl;
		bool watch_active;
		bool need_ring;
		int pl;

		/* Wait for any active reset to settle before querying. */
		wait_event_timeout(dc->wq,
				   !dc->o.in_reset ||
				   dc->o.life != GHCI_LIFE_RUN,
				   msecs_to_jiffies(2000));

		spin_lock_irqsave(&dc->lock, flags);
		if (dc->o.life != GHCI_LIFE_RUN || dc->o.in_reset) {
			spin_unlock_irqrestore(&dc->lock, flags);
			break;
		}
		spin_unlock_irqrestore(&dc->lock, flags);

		ghci_dc_mark(dc, GHCI_MARK_UNWEDGE, 0u);

		memset(&state, 0, sizeof(state));
		memset(&cmd, 0, sizeof(cmd));
		cmd.op = GHCI_CMD_DISP_QUERY_STATE;
		cmd.arg[0] = (u32)sizeof(state);
		cmd.payload = &state;
		cmd.len = (u32)sizeof(state);

		mutex_lock(&dc->ctrl_mutex);
		res = ghci_dc_ctrl_run(dc, GHCI_SLOT_CTRL, &cmd);
		mutex_unlock(&dc->ctrl_mutex);

		if (res == GHCI_RES_TIMEOUT) {
			ghci_dc_mark(dc, GHCI_MARK_WEDGE, 0u);
			break;
		}
		if (res == GHCI_RES_CANCELLED) {
			if (attempt == GHCI_SEQ_TRIES) {
				spin_lock_irqsave(&dc->lock, flags);
				dc->o.heal_at = ktime_get_ns() + GHCI_T_HEAL_LONG;
				spin_unlock_irqrestore(&dc->lock, flags);
				break;
			}
			continue;
		}
		if (res != GHCI_RES_OK)
			break;

		memset(&act, 0, sizeof(act));
		spin_lock_irqsave(&dc->lock, flags);
		dc->connected = (state.state_flags &
				 GHCI_DISP_STATE_CONNECTED) != 0u;
		ghci_out_resolve(&dc->o, &dc->slot[GHCI_SLOT_CTRL], &state,
				 GHCI_WHY_HEAL, ktime_get_ns(), &act);
		need_ring = dc->o.ring_bad ||
			    !(state.event_status & GHCI_DISP_EVENT_RING_ENABLED);
		for (pl = 0; pl < GHCI_PL_NUM; pl++) {
			if (act.get[pl])
				ghci_scan_ref_get(act.get[pl]);
		}
		watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
		watch_active = ghci_dc_has_active_wait_locked(dc);
		spin_unlock_irqrestore(&dc->lock, flags);
		ghci_dc_run_actions(dc, &act, false, watch_dl, watch_active);

		/* Re-initialize the event ring if hardware disabled it on DMA error. */
		if (need_ring) {
			mutex_lock(&dc->ctrl_mutex);
			res = ghci_dc_event_setup(dc, GHCI_SLOT_CTRL, false);
			if (res == GHCI_RES_OK)
				res = ghci_dc_event_setup(dc, GHCI_SLOT_CTRL, true);
			mutex_unlock(&dc->ctrl_mutex);

			if (res == GHCI_RES_TIMEOUT) {
				ghci_dc_mark(dc, GHCI_MARK_WEDGE, 0u);
				break;
			}
			if (res == GHCI_RES_CANCELLED) {
				if (attempt == GHCI_SEQ_TRIES) {
					spin_lock_irqsave(&dc->lock, flags);
					dc->o.heal_at = ktime_get_ns() +
							GHCI_T_HEAL_LONG;
					spin_unlock_irqrestore(&dc->lock, flags);
					break;
				}
				continue;
			}
			if (res != GHCI_RES_OK)
				break;

			spin_lock_irqsave(&dc->lock, flags);
			dc->o.ring_bad = false;
			spin_unlock_irqrestore(&dc->lock, flags);
		}

		(void)ghci_dc_goal_run(dc, GHCI_SLOT_CTRL, &state.active_mode,
				       false, true);
		break;
	}

	ghci_dc_prog_end(dc);
}

/* Debounced HPD work: updates link_status and emits hotplug events in KMS. */
static void ghci_dc_hpd_fn(struct work_struct *work)
{
	struct ghci_dc *dc;

	dc = container_of(to_delayed_work(work), struct ghci_dc, hpd_work);
	if (READ_ONCE(dc->stopping))
		return;
	ghci_kms_hpd_work(dc);
}

/* Synthetic vblank timer for dark displays (wired to DRM vblank later). */
static enum hrtimer_restart ghci_dc_dark_timer_fn(struct hrtimer *timer)
{
	struct ghci_dc *dc;
	struct ghci_act act;
	unsigned long flags;
	bool keep;
	u64 frame_ns;
	u64 watch_dl;
	bool watch_active;

	dc = container_of(timer, struct ghci_dc, dark_timer);
	memset(&act, 0, sizeof(act));

	spin_lock_irqsave(&dc->lock, flags);
	if (dc->stopping) {
		spin_unlock_irqrestore(&dc->lock, flags);
		return HRTIMER_NORESTART;
	}
	keep = ghci_out_dark_tick(&dc->o, ktime_get_ns(), &act);
	frame_ns = dc->o.frame_ns;
	watch_dl = ghci_out_deadline(&dc->o, dc->slot, 2u);
	watch_active = ghci_dc_has_active_wait_locked(dc);
	spin_unlock_irqrestore(&dc->lock, flags);

	ghci_dc_run_actions(dc, &act, false, watch_dl, watch_active);

	if (!keep)
		return HRTIMER_NORESTART;

	hrtimer_forward_now(timer, ns_to_ktime(frame_ns));
	return HRTIMER_RESTART;
}

/* ---- Initialization and teardown ---- */

/* Initializes one display controller structure and allocates its 4 KiB DMA page. */
int ghci_dc_init(struct ghci_device *gdev, struct ghci_dc *dc, u32 id)
{
	u32 pclk_info;
	u32 ts_hz;
	u64 end;
	bool has_cursor;

	memset(dc, 0, sizeof(*dc));
	dc->gdev = gdev;
	dc->id = id;
	spin_lock_init(&dc->lock);
	mutex_init(&dc->ctrl_mutex);
	init_waitqueue_head(&dc->wq);

	dc->slot[GHCI_SLOT_RESTORE].restore = true;
	dc->slot[GHCI_SLOT_CTRL].restore = false;

	INIT_WORK(&dc->push_work, ghci_dc_push_fn);
	INIT_DELAYED_WORK(&dc->watch, ghci_dc_watch_fn);
	INIT_WORK(&dc->heal_work, ghci_dc_heal_fn);
	INIT_DELAYED_WORK(&dc->hpd_work, ghci_dc_hpd_fn);
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 13, 0)
	hrtimer_setup(&dc->dark_timer, ghci_dc_dark_timer_fn, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
#else
	hrtimer_init(&dc->dark_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	dc->dark_timer.function = ghci_dc_dark_timer_fn;
#endif

	pclk_info = ghci_caps_word(gdev, GHCI_CAP_WORD_DISP_PCLK_INFO);
	ts_hz = ghci_caps_word(gdev, GHCI_CAP_WORD_TIMESTAMP_HZ);
	has_cursor = (pclk_info & GHCI_DISP_INFO_HAS_CURSOR) != 0u;
	ghci_out_init(&dc->o, has_cursor, ts_hz,
		      atomic64_read(&gdev->reset_epoch));

	dc->page = dma_alloc_coherent(gdev->dev, sizeof(*dc->page),
				      &dc->page_pa, GFP_KERNEL);
	if (!dc->page)
		return -ENOMEM;

	if (check_add_overflow((u64)dc->page_pa, (u64)sizeof(*dc->page), &end) ||
	    (gdev->host_limit && end > gdev->host_limit) ||
	    (gdev->local_size && (u64)dc->page_pa < gdev->local_base + gdev->local_size &&
	     end > gdev->local_base)) {
		dma_free_coherent(gdev->dev, sizeof(*dc->page), dc->page,
				  dc->page_pa);
		dc->page = NULL;
		dc->page_pa = 0;
		return -ERANGE;
	}

	return 0;
}

/* Marks one display controller DEAD and blocks future work/timer arming. */
void ghci_dc_stop(struct ghci_dc *dc)
{
	struct ghci_act act;
	unsigned long flags;

	if (!dc->gdev)
		return;

	memset(&act, 0, sizeof(act));
	spin_lock_irqsave(&dc->lock, flags);
	dc->stopping = true;
	ghci_out_mark(&dc->o, GHCI_MARK_DEAD, 0u, ktime_get_ns(), &act);
	/* Never arm dark_timer during display teardown. */
	act.flags &= ~GHCI_ACT_DARK_ON;
	act.flags |= GHCI_ACT_DARK_OFF;
	spin_unlock_irqrestore(&dc->lock, flags);

	ghci_dc_run_actions(dc, &act, false, 0u, false);
}

/* Stops works and frees the DMA page only when the device is proven idle. */
void ghci_dc_fini(struct ghci_dc *dc)
{
	struct ghci_device *gdev;
	struct ghci_dc_page *page;
	dma_addr_t page_pa;
	struct ghci_act act;
	unsigned long flags;
	bool safe_to_free;
	u32 kept_imgs;
	u32 stuck_slots;
	int pl;
	u32 i;

	gdev = dc->gdev;
	if (!gdev || dc->fini_done)
		return;
	dc->fini_done = true;

	/* Ensure stopping/DEAD is set even if called directly without ghci_dc_stop. */
	if (!READ_ONCE(dc->stopping))
		ghci_dc_stop(dc);

	/* Permanently disable all display works so nothing can re-queue them. */
	disable_work_sync(&dc->push_work);
	disable_delayed_work_sync(&dc->watch);
	disable_work_sync(&dc->heal_work);
	disable_delayed_work_sync(&dc->hpd_work);
	hrtimer_cancel(&dc->dark_timer);

	/*
	 * Wait for any concurrent ctrl/push caller that started before
	 * stopping/DEAD became visible to exit before freeing dc->page.
	 */
	mutex_lock(&dc->ctrl_mutex);
	mutex_unlock(&dc->ctrl_mutex);
	mutex_lock(&gdev->ring_lock);
	mutex_unlock(&gdev->ring_lock);

	memset(&act, 0, sizeof(act));
	kept_imgs = 0;
	stuck_slots = 0;
	page = NULL;
	page_pa = 0;

	spin_lock_irqsave(&dc->lock, flags);
	/* Always release wanted-state references; the device never reads want directly. */
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		ghci_out_put(&act, dc->o.want.img[pl].ref);
		ghci_img_clear(&dc->o.want.img[pl]);
	}

	safe_to_free = (dc->o.hw == GHCI_HW_CLEAR || !dc->o.taken_over) &&
		       dc->ev_base == 0u &&
		       dc->slot[0].st == GHCI_SLOT_FREE &&
		       dc->slot[1].st == GHCI_SLOT_FREE &&
		       dc->o.pl[0].st == GHCI_PL_IDLE &&
		       dc->o.pl[1].st == GHCI_PL_IDLE;

	if (safe_to_free) {
		ghci_out_mark(&dc->o, GHCI_MARK_CLEAR_OK, 0u, ktime_get_ns(),
			      &act);
		page = dc->page;
		page_pa = dc->page_pa;
		dc->page = NULL;
		dc->page_pa = 0;
	} else {
		for (pl = 0; pl < GHCI_PL_NUM; pl++) {
			if (dc->o.pl[pl].cur.ref)
				kept_imgs++;
			if (dc->o.pl[pl].next.ref)
				kept_imgs++;
			if (dc->o.pl[pl].retire.ref)
				kept_imgs++;
		}
		if (dc->slot[0].st != GHCI_SLOT_FREE)
			stuck_slots++;
		if (dc->slot[1].st != GHCI_SLOT_FREE)
			stuck_slots++;
		dc->stats.kept_images = kept_imgs;
		dc->stats.stuck_slots = stuck_slots;
	}
	spin_unlock_irqrestore(&dc->lock, flags);

	if (act.event && dc->crtc) {
		unsigned long ev_flags;

		spin_lock_irqsave(&gdev->drm.event_lock, ev_flags);
		drm_crtc_send_vblank_event(dc->crtc, act.event);
		spin_unlock_irqrestore(&gdev->drm.event_lock, ev_flags);
		drm_crtc_vblank_put(dc->crtc);
	}

	for (i = 0; i < act.nput; i++)
		ghci_scan_ref_put(act.put[i]);

	if (safe_to_free) {
		if (page)
			dma_free_coherent(gdev->dev, sizeof(*page), page,
					  page_pa);
	} else {
		drm_err(&gdev->drm,
			"display %u: keeping DMA page and %u image(s) (%u stuck slot(s))\n",
			dc->id, kept_imgs, stuck_slots);
	}
}
