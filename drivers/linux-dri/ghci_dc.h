/* SPDX-License-Identifier: Zlib */
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_dc.h: the command layer of the displays.
 *
 * ghci_dc.c owns one display: its DMA page, its two Control slots, its flips
 * and events. ghci_disp.c owns what concerns all displays of the device:
 * start and end, interrupts, and the restore after a reset. ghci_kms.c, which
 * holds the DRM objects, calls both and touches neither the ring nor a
 * register. All decisions are made in ghci_disp_logic.h.
 *
 * Locks, from the outside in:
 *   DRM modeset locks, i2c bus lock, dc->ctrl_mutex, ring_lock, dc->lock
 *   reset_lock, VM locks, ring_lock, dc->lock
 * Inside dc->lock only dsq_use.lock may be taken; no DRM event or vblank
 * lock. The path that holds reset_lock never waits for a modeset lock, for
 * ctrl_mutex, for the i2c bus or for a sequence. No memory is allocated under
 * ring_lock.
 */

#ifndef GHCI_DC_H
#define GHCI_DC_H

#include <linux/hrtimer.h>
#include <linux/kref.h>
#include <linux/llist.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include "ghci_disp_logic.h"

struct drm_connector;
struct drm_crtc;
struct drm_gem_object;
struct drm_pending_vblank_event;
struct ghci_device;

/*
 * One counted use of an image by the wanted state or by the device. It holds
 * the GEM object. The last put may come from an interrupt, so the object is
 * dropped by a work item.
 */
struct ghci_scan_ref {
	struct kref ref;
	struct drm_gem_object *obj;
	struct ghci_device *gdev;
	struct llist_node free_node;
	struct ghci_img img;		/* img.ref points to this structure */
};

/* The DMA page of one display. record[] is indexed by cookie % 8. */
#define GHCI_DC_RECORDS		8u
#define GHCI_DC_EVENTS		64u
#define GHCI_DC_PAYLOAD		384u
struct ghci_dc_page {
	GhciFlipRecord record[GHCI_PL_NUM][GHCI_DC_RECORDS];	/* 0x000 */
	__le64 comp[2];						/* 0x100 */
	u8 pad0[0xf0];
	u8 payload[2][GHCI_DC_PAYLOAD] __aligned(64);		/* 0x200 */
	u8 pad1[0x300];
	GhciDisplayEventRecord event[GHCI_DC_EVENTS];		/* 0x800 */
};
static_assert(offsetof(struct ghci_dc_page, comp) == 0x100);
static_assert(offsetof(struct ghci_dc_page, payload) == 0x200);
static_assert(offsetof(struct ghci_dc_page, event) == 0x800);
static_assert(sizeof(struct ghci_dc_page) == 0x1000);

/* Counted where it happens, in ghci_dc.c. */
struct ghci_dc_stats {
	u64 flips, refused, reissued;	/* reissued: lost by a reset */
	u64 underflows, event_skips, event_errors;
	u64 hangs, heals, restore_exits;
	u32 stuck_slots, kept_images;	/* kept for want of a proof */
};

#define GHCI_SLOT_RESTORE	0u	/* the restore only; no mutex */
#define GHCI_SLOT_CTRL		1u	/* the holder of ctrl_mutex */

struct ghci_dc {
	struct ghci_device *gdev;
	u32 id;
	spinlock_t lock;		/* o, slot, ev_*, the flags below */
	struct mutex ctrl_mutex;	/* one command with GHCI_SLOT_CTRL */
	wait_queue_head_t wq;		/* any change a waiter may look for */

	struct ghci_out o;
	struct ghci_seq seq;		/* the owner of programming, or the restore */
	struct ghci_slot slot[2];
	u64 comp_seq;			/* the comp values, from 1, never reused */

	struct ghci_dc_page *page;
	dma_addr_t page_pa;
	u64 ev_base, ev_next;		/* ev_base 0: do not read the ring */

	bool connected, link_bad, edid_stale;
	bool scdc_on;			/* ghci_kms.c only */
	bool stopping;			/* under lock: block new works/timers */
	bool fini_done;			/* teardown ran for this DC */
	GhciDisplayModeDesc *fixed;
	u32 num_fixed;
	GhciDisplayModeDesc refused;	/* the last mode refused, or 0 */

	struct work_struct push_work;	/* one ghci_dc_process, then a push */
	struct delayed_work watch;	/* wakes at ghci_out_deadline */
	struct work_struct heal_work;
	struct delayed_work hpd_work;	/* detect, link status, uevent */
	struct hrtimer dark_timer;
	struct ghci_stall stall;	/* watch only */
	struct ghci_dc_stats stats;	/* under lock; for debugfs */
	struct drm_crtc *crtc;		/* NULL until the DRM objects exist */
	struct drm_connector *connector;
};

/* The DSQ entries in use, over all displays: the device has one queue each. */
#define GHCI_DSQ_CTRL		2u
#define GHCI_DSQ_PRIM		2u
#define GHCI_DSQ_CURS		8u
struct ghci_dsq_use {
	spinlock_t lock;		/* the innermost lock */
	u64 epoch;
	u8 ctrl, prim, curs;
};

/* ---- ghci_dc.c ---- */

/* 0, -ENOMEM. Nothing is written into the ring. */
int ghci_dc_init(struct ghci_device *gdev, struct ghci_dc *dc, u32 id);
/* Marks the display DEAD and stops future work/timer arming under lock. */
void ghci_dc_stop(struct ghci_dc *dc);
/*
 * Stops the works and timers and frees the page. If the display was not seen
 * to be CLEAR with its event ring off, the page and the images stay allocated
 * and are counted in the log.
 */
void ghci_dc_fini(struct ghci_dc *dc);

/* Reads events, records, completions and the time, and acts. Never sleeps. */
void ghci_dc_process(struct ghci_dc *dc);
/* Queues what ghci_out_plan chooses. 0, or the error of the ring. Sleeps. */
int ghci_dc_push(struct ghci_dc *dc, u32 who);

/*
 * One Control command and its completion. The caller of ghci_dc_ctrl_run
 * holds ctrl_mutex (GHCI_SLOT_CTRL) or is the restore (GHCI_SLOT_RESTORE).
 * payload is copied in before and out after, len bytes, at most
 * GHCI_DC_PAYLOAD. arg[] are the dwords that differ between the commands;
 * see the table in ghci_dc.c. A command whose output does not fit has len 0
 * and the address in ext_pa.
 *
 * Waits without a limit while the gate is closed (the display is given up in
 * the end, or the restore opens it), and for DSQ room 2 s, or 1 s for the
 * restore. The return value is the result of ghci_slot_take, or:
 * CANCELLED  the ring refused it, or check_epoch is set and the settled epoch
 *            is not epoch; then nothing was written. Also when the slot was
 *            released while this function waited.
 * TIMEOUT    no DSQ room; nothing was written, and the caller decides whether
 *            that is a WEDGE. A command that times out is marked WEDGE by
 *            ghci_dc_process and gives GONE.
 * GONE       the display is given up; the slot was abandoned.
 */
struct ghci_dc_cmd {
	u8 op;
	u32 flags;
	u32 arg[2];
	void *payload;
	u32 len;
	dma_addr_t ext_pa;
	bool check_epoch;
	u64 epoch;
};
enum ghci_res ghci_dc_ctrl_run(struct ghci_dc *dc, u32 slot,
			       struct ghci_dc_cmd *cmd);

/*
 * The sequence. begin writes want (whose references it takes in any case) and
 * returns 0 with programming held, or -EIO: the display is given up, only
 * want was written. prepare runs S0 to S4 and gives the epoch enable needs;
 * enable runs S5 and S6 and returns -EAGAIN when prepare must run again.
 */
int ghci_dc_prog_begin(struct ghci_dc *dc, const struct ghci_want *want);
void ghci_dc_prog_end(struct ghci_dc *dc);
int ghci_dc_prepare(struct ghci_dc *dc, u64 *epoch);
int ghci_dc_enable(struct ghci_dc *dc, u64 epoch);
int ghci_dc_disable(struct ghci_dc *dc);
/* Runs dc->seq to its end or to YIELD, with the given slot. */
enum ghci_seq_cmd ghci_dc_seq_run(struct ghci_dc *dc, u32 slot);

/*
 * Writes images and position (change: GHCI_CH_PRIM, _CURS, _POS) and pushes.
 * True if the event was taken; the vblank reference the caller holds goes
 * with it. Never waits for the device.
 */
bool ghci_dc_update(struct ghci_dc *dc, const struct ghci_want *want,
		    u32 change, struct drm_pending_vblank_event *event);

/* 0, -EBUSY, -EIO. */
int ghci_dc_query_state(struct ghci_dc *dc, GhciDisplayState *state,
			enum ghci_why why);
/* 0, -ENXIO, -ETIMEDOUT, -EIO, -EBUSY. *done: payload bytes on the bus. */
int ghci_dc_i2c(struct ghci_dc *dc, const struct ghci_i2c_cmd *cmd, u8 *buf,
		u32 *done);

/* These three never sleep and may be called with the vblank locks held. */
void ghci_dc_vblank_enable(struct ghci_dc *dc, bool on);
u32 ghci_dc_vblank_count(struct ghci_dc *dc);
bool ghci_dc_vblank_time(struct ghci_dc *dc, ktime_t *time);

/* ghci_out_mark under the lock, and its actions. epoch is for SETTLE. */
void ghci_dc_mark(struct ghci_dc *dc, enum ghci_mark what, u64 epoch);
/*
 * Turns the event ring on (clears it first, ev_base = ev_next = 1) or off
 * (ev_base = 0). The rules of ghci_dc_ctrl_run for slot apply.
 */
enum ghci_res ghci_dc_event_setup(struct ghci_dc *dc, u32 slot, bool on);

/* ring_lock held: one ghci_dc_process, then RESET_BEGIN. */
void ghci_dc_reset_begin(struct ghci_dc *dc);
/*
 * reset_lock held. begin: the slot of the restore is FREE (restore stays set),
 * UNWEDGE, and RESUME if life is DEAD, not if it is SUSPENDED. one: the steps
 * R1 to R4, after CLEAR_OK if state_lost; false when the restore must leave
 * (the caller then marks this display and the rest WEDGE). settle: SETTLE,
 * edid_stale, and hpd_work.
 */
void ghci_dc_restore_begin(struct ghci_dc *dc);
bool ghci_dc_restore_one(struct ghci_dc *dc, bool state_lost);
void ghci_dc_settle(struct ghci_dc *dc);

/* All counts are 0 and belong to epoch. ring_lock held. */
void ghci_dsq_reset(struct ghci_device *gdev, u64 epoch);

struct ghci_scan_ref *ghci_scan_ref_new(struct ghci_device *gdev,
					struct drm_gem_object *obj);
void ghci_scan_ref_get(struct ghci_scan_ref *ref);
void ghci_scan_ref_put(struct ghci_scan_ref *ref);	/* any context */

/* ---- ghci_disp.c ---- */

int ghci_disp_init(struct ghci_device *gdev);
void ghci_disp_fini(struct ghci_device *gdev);
void ghci_disp_irq(struct ghci_device *gdev);		/* never sleeps */
bool ghci_disp_needs_poll(struct ghci_device *gdev);	/* never sleeps */
void ghci_disp_reset_begin(struct ghci_device *gdev);	/* ring_lock held */
/* reset_lock held for these three. */
void ghci_disp_restore(struct ghci_device *gdev, bool state_lost);
void ghci_disp_reset_failed(struct ghci_device *gdev);
void ghci_disp_suspend(struct ghci_device *gdev);

#endif /* GHCI_DC_H */
