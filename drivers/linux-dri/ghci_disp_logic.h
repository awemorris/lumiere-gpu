/* SPDX-License-Identifier: Zlib */
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_disp_logic.h: the state machine of one display.
 *
 * Every decision that is dangerous when it is wrong is made here: when the
 * reference of an image may be dropped, when an event is returned, what is
 * put into the ring next, and when the driver gives a display up. The code
 * in ghci_dc.c only carries out what these functions return.
 *
 * The file is compiled both into the kernel module and into the user space
 * tests. The functions take no lock, read no clock, allocate nothing and
 * never sleep. The caller holds dc->lock around every call, passes the time,
 * and performs the returned actions after it has dropped the lock. Lost
 * actions do no harm: the same request can always be read from the state
 * (probe, heal_at, ghci_out_has_work).
 *
 * The rule behind all of it: the device keeps the addresses of images across
 * CTRL.RESET and across ENABLE = 0, and reads them again. An image is held
 * until the device has shown that it will not read it.
 *
 * Section numbers are those of spec/ghci-v003.md.
 */

#ifndef GHCI_DISP_LOGIC_H
#define GHCI_DISP_LOGIC_H

#ifdef __KERNEL__
#include <linux/bug.h>
#include <linux/string.h>
#else
#include <assert.h>
#include <string.h>
#endif

#include "ghci_disp_calc.h"

/* ---- Constants. Times are in ns. ---- */

#define GHCI_MS			1000000ull
#define GHCI_T_CTRL		(1000 * GHCI_MS)	/* Control, after its fence */
#define GHCI_T_ROOM		(1000 * GHCI_MS)	/* room for a flip */
#define GHCI_T_LATE		(200 * GHCI_MS)		/* added to 4 frames */
#define GHCI_T_PROBE		(100 * GHCI_MS)		/* one try to queue a query */
#define GHCI_PROBE_TRIES	10u
#define GHCI_T_HEAL		(1000 * GHCI_MS)	/* first try after a hang */
#define GHCI_T_HEAL_LONG	(60000 * GHCI_MS)	/* the next ones */
#define GHCI_T_HEAL_AGAIN	(120000 * GHCI_MS)	/* what counts as "again" */
#define GHCI_SEQ_TRIES		3u
#define GHCI_FRAME_NS_DEFAULT	16666667ull		/* 60 Hz, when no mode is set */
#define GHCI_COOKIE_MAX		0x7ffffffeu		/* cookies are 1..this */
#define GHCI_REC_EMPTY		0xffffffffu		/* record.value before the flip */
#define GHCI_REC_CANCELLED	0x80000000u

/* ---- The wanted picture and the state ---- */

enum { GHCI_PL_PRIM, GHCI_PL_CURS, GHCI_PL_NUM };

/* What ghci_out_set_want changes. */
#define GHCI_CH_PRIM	(1u << 0)	/* img[GHCI_PL_PRIM] */
#define GHCI_CH_CURS	(1u << 1)	/* img[GHCI_PL_CURS] */
#define GHCI_CH_POS	(1u << 2)	/* x, y, show */
#define GHCI_CH_MODE	(1u << 3)	/* on, need_scdc, mode */

struct ghci_img {			/* ref == NULL: no image */
	void *ref;			/* one counted reference */
	uint64_t pa;
	uint32_t stride;		/* 0 for the cursor */
	uint8_t format;			/* 0 for the cursor */
};

struct ghci_want {			/* what the display should show */
	bool on;
	bool need_scdc;			/* the mode is above 340 MHz */
	GhciDisplayModeDesc mode;
	struct ghci_img img[GHCI_PL_NUM];
	int16_t x, y;
	bool show;
};

/*
 * IDLE: no flip is out. QUEUED: written to the ring. DECODED: its fence has
 * passed, the record is awaited. PROBE: the record is late, a query of the
 * display state will settle it.
 */
enum ghci_pl_st { GHCI_PL_IDLE, GHCI_PL_QUEUED, GHCI_PL_DECODED, GHCI_PL_PROBE };

/*
 * ON: scanning out, or not known. HELD: off, but the device may remember an
 * address or a mode. CLEAR: off, and the device remembers nothing.
 */
enum ghci_hw_st { GHCI_HW_ON, GHCI_HW_HELD, GHCI_HW_CLEAR };
enum ghci_life { GHCI_LIFE_RUN, GHCI_LIFE_SUSPENDED, GHCI_LIFE_DEAD };
enum ghci_probe { GHCI_PROBE_NONE, GHCI_PROBE_WANTED, GHCI_PROBE_SENT };

struct ghci_pl {
	enum ghci_pl_st st;
	struct ghci_img cur;		/* the last image seen taken */
	struct ghci_img next;		/* the image of the flip that is out */
	struct ghci_img retire;		/* the image before cur */
	uint32_t want_gen;		/* generation of want.img */
	uint32_t next_gen;		/* generation next was copied from */
	uint32_t done_gen;		/* generation shown, or given up */
	uint32_t cookie;		/* of the flip that is out */
	uint32_t last_cookie;		/* 0 at first */
	uint64_t fence, epoch;		/* of the flip that is out */
	uint64_t deadline;		/* DECODED only, 0: none */
	uint32_t take_frame;		/* frame_count of the last take */
	uint64_t take_ts;		/* TIMESTAMP of the last take */
};

struct ghci_out {
	struct ghci_want want;
	struct ghci_pl pl[GHCI_PL_NUM];
	uint32_t gen;			/* counted up for every image written */

	void *event;			/* the event to return, or NULL */
	uint32_t ev_need[GHCI_PL_NUM];	/* return it when done_gen got here */
	uint8_t ev_mask;		/* bit per plane of ev_need */
	bool ev_wait_vbl;		/* done, waits for the VSYNC event */
	uint64_t ev_ts;			/* the latest take_ts of its planes */

	bool pos_dirty;			/* SET_CURSOR is to be queued */
	bool pos_inflight;		/* one is out */
	bool pos_sent;			/* one was queued after the last clear */
	uint64_t pos_fence, pos_epoch;
	uint32_t pos_vbl;		/* vbl_count when it was queued */
	uint64_t room_deadline;		/* 0: not waiting for DSQ room */

	enum ghci_probe probe;
	bool probe_vbl;			/* the vblank watch asked for it */
	uint8_t probe_tries;
	uint64_t probe_deadline;

	enum ghci_hw_st hw;
	enum ghci_life life;
	bool has_cursor;
	bool taken_over;		/* the first modeset was made */
	bool programming;		/* someone runs a sequence */
	bool in_reset;			/* the gate: from RESET_BEGIN to SETTLE */
	bool dark;			/* the vblanks are made by a timer */
	bool wedged;			/* given up; nothing is queued */
	bool refused;			/* a flip was cancelled; the sequence clears it */
	bool ring_bad;			/* heal_work sets the event ring up again */
	uint64_t settled_epoch;		/* the reset epoch that was restored last */
	uint64_t hang_time;		/* of the last WEDGE, 0: none */
	uint64_t heal_at;		/* 0: no try is planned */

	uint32_t vbl_count;		/* what DRM sees */
	uint64_t vbl_ns;		/* the time vbl_count last changed, 0: never */
	uint32_t vbl_frame;		/* frame_count of the last VSYNC event */
	uint64_t vbl_ts;		/* its timestamp */
	bool vbl_valid;			/* vbl_frame may be subtracted from */
	bool vbl_on;			/* DRM waits for vblanks */
	uint64_t vbl_deadline;		/* 0: not watched */
	uint32_t ts_hz;			/* TIMESTAMP_HZ, 0: unknown */
	uint64_t frame_ns, half_ticks;	/* one frame; half a frame in ticks */
};

/* ---- What the caller has to do ---- */

#define GHCI_ACT_VBLANK		(1u << 0)	/* drm_crtc_handle_vblank */
#define GHCI_ACT_KICK		(1u << 1)	/* run push_work */
#define GHCI_ACT_PROBE		(1u << 2)	/* run watch now */
#define GHCI_ACT_HEAL		(1u << 3)	/* run heal_work */
#define GHCI_ACT_DARK_ON	(1u << 4)	/* start dark_timer */
#define GHCI_ACT_DARK_OFF	(1u << 5)
#define GHCI_ACT_WAKE		(1u << 6)	/* wake the waiters */
#define GHCI_ACT_REFUSED	(1u << 7)	/* warn */
#define GHCI_ACT_HANG		(1u << 8)	/* log; the state is changed already */

/*
 * Collected over several calls under one hold of the lock; the caller sets
 * it to 0 first and the functions only add. get[] is done before the lock is
 * dropped, all the rest after it, in the order VBLANK, event, put, wake,
 * work. put[] is large enough for one hold (2 planes, 5 images each).
 */
#define GHCI_ACT_PUTS		16u
struct ghci_rel {
	uint8_t n;
	uint64_t epoch;
};
struct ghci_act {
	uint32_t flags;
	void *event;
	void *get[GHCI_PL_NUM];
	void *put[GHCI_ACT_PUTS];
	uint32_t nput;
	/* DSQ entries to give back, with the epoch they were counted in. */
	struct ghci_rel rel_prim, rel_curs, rel_pos;
	struct ghci_rel rel_ctrl[2];	/* of the restore slot, of the other */
};

/* ---- Slots: one Control command and its completion word ---- */

/* The result of a command or of S2. */
enum ghci_res {
	GHCI_RES_WAIT,
	GHCI_RES_OK,
	GHCI_RES_BADSTATE,	/* comp status 1; SET_MODE status 2 */
	GHCI_RES_REJECTED,	/* SET_MODE status 1 or 3 */
	GHCI_RES_REFUSED,	/* a flip of S2 was cancelled by the device */
	GHCI_RES_CANCELLED,	/* by a reset, or not written into the ring */
	GHCI_RES_TIMEOUT,
	GHCI_RES_GONE,		/* wedged, or life is not RUN */
};

enum ghci_slot_st { GHCI_SLOT_FREE, GHCI_SLOT_BUSY, GHCI_SLOT_DONE, GHCI_SLOT_TIMEDOUT };

/*
 * TIMEDOUT means that nobody waits any more but the device may still write
 * the completion or the payload, so the memory must not be used again.
 */
struct ghci_slot {
	enum ghci_slot_st st;
	uint8_t op;			/* GHCI_CMD_DISP_* */
	bool restore;			/* the slot of the restore (slot 0), fixed */
	bool async;			/* the probe: nobody waits for it */
	uint64_t val;			/* comp value; not for EVENT_SETUP */
	uint64_t fence, epoch;
	uint64_t deadline;		/* 0 until the fence has passed */
	uint32_t pl_cookie[GHCI_PL_NUM];	/* flips out at the time, or 0 */
	uint64_t word;			/* the completion seen */
	enum ghci_res res;		/* valid in DONE */
};

/* ---- Sequences: turning the display on and off ---- */

enum ghci_seq_kind { GHCI_SEQ_LIGHT, GHCI_SEQ_DARKEN };

/* What the runner does next. The first column is the step of the sequence. */
enum ghci_seq_cmd {
	GHCI_SEQ_CLEAR,		/* S1: CMD_DISP_SET with RESET = 1 */
	GHCI_SEQ_FLIPS,		/* S2: queue the images until ghci_seq_flips is not WAIT */
	GHCI_SEQ_MODE,		/* S3: CMD_DISP_SET_MODE with want.mode */
	GHCI_SEQ_YIELD,		/* S4: return to the caller, which sets up the sink */
	GHCI_SEQ_ON,		/* S5: CMD_DISP_SET with ENABLE = 1 */
	GHCI_SEQ_QUERY,		/* S6: CMD_DISP_QUERY_STATE, resolved as BASE */
	GHCI_SEQ_RETRY,		/* wait for ghci_seq_may_retry, then ghci_seq_start */
	GHCI_SEQ_DONE,
	GHCI_SEQ_FAIL,
};

struct ghci_seq {
	enum ghci_seq_kind kind;
	enum ghci_seq_cmd at;
	bool nested;			/* skip YIELD (restore, heal_work) */
	bool in_restore;		/* never RETRY: FAIL */
	bool failing;			/* clear once more, then FAIL */
	bool bad_mode;			/* the device refused the mode */
	bool gone;			/* ended because the display was given up */
	bool wait_settle;		/* RETRY waits for the next restore */
	uint8_t tries;
	uint64_t epoch;			/* settled_epoch at ghci_seq_start */
	uint32_t gen[GHCI_PL_NUM];	/* want_gen when S2 began */
};

/* ---- Inputs ---- */

struct ghci_step_in {
	uint64_t now;
	uint64_t fence;			/* the value in the fence page */
	bool faulted;			/* STATUS.FAULTED or HALTED */
	bool slots_free;		/* both slots are FREE */
	/* The record of the flip that is out (index cookie % 8). */
	struct { uint32_t value, frame; uint64_t ts; } rec[GHCI_PL_NUM];
};

#define GHCI_WHO_SEQ		(1u << 0)	/* from S2 */
#define GHCI_WHO_RESTORE	(1u << 1)	/* from inside the restore */
struct ghci_plan_in {
	uint64_t now, epoch;
	uint64_t fence;			/* fence_emitted + 1 */
	uint8_t room_prim, room_curs;	/* free DSQ entries */
};

struct ghci_issue {			/* what to write into the ring */
	bool flip[GHCI_PL_NUM];
	struct ghci_img img[GHCI_PL_NUM];	/* get ref before the lock is dropped */
	uint32_t cookie[GHCI_PL_NUM];
	bool pos;
	int16_t x, y;
	bool show;
};

enum ghci_goal {
	GHCI_GOAL_NONE, GHCI_GOAL_DARKEN, GHCI_GOAL_PUSH, GHCI_GOAL_LINK_BAD,
	GHCI_GOAL_LIGHT,
};
enum ghci_why {				/* why the state was queried */
	GHCI_WHY_PROBE,			/* a late flip or a missing vblank */
	GHCI_WHY_HEAL,			/* first command of heal_work */
	GHCI_WHY_RESTORE,		/* first command of the restore */
	GHCI_WHY_BASE,			/* new start of the frame count */
	GHCI_WHY_LOOK,			/* debugfs, detect: changes nothing */
};
enum ghci_mark {
	GHCI_MARK_CLEAR_OK, GHCI_MARK_ON_OK, GHCI_MARK_RESET_BEGIN,
	GHCI_MARK_SETTLE, GHCI_MARK_WEDGE, GHCI_MARK_UNWEDGE, GHCI_MARK_DARK,
	GHCI_MARK_SUSPEND, GHCI_MARK_RESUME, GHCI_MARK_DEAD,
};

/* ---- Internal helpers ---- */

static inline bool ghci_pl_settled(const struct ghci_out *o, int pl);
static inline bool ghci_out_has_work(const struct ghci_out *o);
static inline void ghci_out_mark(struct ghci_out *o, enum ghci_mark what,
				 uint64_t epoch, uint64_t now,
				 struct ghci_act *act);

/* Resets an image descriptor to the empty state. */
static inline void ghci_img_clear(struct ghci_img *img)
{
	img->ref = NULL;
	img->pa = 0u;
	img->stride = 0u;
	img->format = 0u;
}

/* Schedules an image reference to be dropped after the lock is released. */
static inline void ghci_out_put(struct ghci_act *act, void *ref)
{
	if (ref == NULL)
		return;

	if (act->nput < GHCI_ACT_PUTS) {
		act->put[act->nput++] = ref;
		return;
	}

#ifdef __KERNEL__
	WARN_ON_ONCE(1);
#else
	assert(act->nput < GHCI_ACT_PUTS);
#endif
}

/* Records one DSQ entry release tagged with the epoch in which it was taken. */
static inline void ghci_rel_add(struct ghci_rel *rel, uint64_t epoch)
{
	rel->n++;
	rel->epoch = epoch;
}

/* Releases one flip DSQ entry for the given plane. */
static inline void ghci_pl_rel(int pl, uint64_t epoch, struct ghci_act *act)
{
	if (pl == GHCI_PL_PRIM)
		ghci_rel_add(&act->rel_prim, epoch);
	else
		ghci_rel_add(&act->rel_curs, epoch);
}

/* Releases an in-flight cursor position entry if one is outstanding. */
static inline void ghci_pos_drop(struct ghci_out *o, struct ghci_act *act)
{
	if (!o->pos_inflight)
		return;

	o->pos_inflight = false;
	ghci_rel_add(&act->rel_pos, o->pos_epoch);
}

/* Hands the held DRM event back to the caller through act. */
static inline void ghci_ev_return(struct ghci_out *o, struct ghci_act *act)
{
	if (o->event == NULL)
		return;

	act->event = o->event;
	o->event = NULL;
	o->ev_mask = 0u;
	o->ev_wait_vbl = false;
	o->ev_ts = 0u;
}

/* Computes one frame duration in ns and half a frame in device timestamp ticks. */
static inline void ghci_calc_frame_timing(const GhciDisplayModeDesc *mode,
					  uint32_t ts_hz,
					  uint64_t *frame_ns_out,
					  uint64_t *half_ticks_out)
{
	uint64_t frame_ns;
	uint64_t half_ticks;

	if (mode != NULL && mode->pixel_clock_khz != 0u &&
	    mode->htotal != 0u && mode->vtotal != 0u) {
		uint64_t num;

		num = (uint64_t)mode->htotal * (uint64_t)mode->vtotal * 1000000ULL;
#ifdef __KERNEL__
		frame_ns = div_u64(num, mode->pixel_clock_khz);
#else
		frame_ns = num / (uint64_t)mode->pixel_clock_khz;
#endif
		if (frame_ns == 0u)
			frame_ns = 1u;
	} else {
		frame_ns = GHCI_FRAME_NS_DEFAULT;
	}

	if (ts_hz == 0u) {
		half_ticks = 0u;
	} else {
		uint64_t q;
		uint64_t r;
		uint64_t hi;
		uint64_t lo;

#ifdef __KERNEL__
		q = div64_u64_rem(frame_ns, 2000000000ULL, &r);
		lo = div64_u64(r * (uint64_t)ts_hz, 2000000000ULL);
#else
		q = frame_ns / 2000000000ULL;
		r = frame_ns % 2000000000ULL;
		lo = (r * (uint64_t)ts_hz) / 2000000000ULL;
#endif
		if (ghci_u64_mul_ovf(q, (uint64_t)ts_hz, &hi) ||
		    ghci_u64_add_ovf(hi, lo, &half_ticks))
			half_ticks = (~(uint64_t)0);
	}

	*frame_ns_out = frame_ns;
	*half_ticks_out = half_ticks;
}

/* Reports whether an epoch belongs to the current active command era. */
static inline bool ghci_out_current(const struct ghci_out *o, uint64_t epoch)
{
	if (o->life != GHCI_LIFE_RUN)
		return false;

	if (o->in_reset)
		return epoch > o->settled_epoch;

	return epoch == o->settled_epoch;
}

/* Reports whether fences and deadlines for epoch may be trusted now. */
static inline bool ghci_out_trust(const struct ghci_out *o, uint64_t epoch,
				  bool faulted)
{
	if (!ghci_out_current(o, epoch))
		return false;
	if (faulted || o->wedged)
		return false;

	return true;
}

/* Advances and returns the next non-zero flip cookie within GHCI_COOKIE_MAX. */
static inline uint32_t ghci_next_cookie(struct ghci_pl *p)
{
	p->last_cookie++;
	if (p->last_cookie == 0u || p->last_cookie > GHCI_COOKIE_MAX)
		p->last_cookie = 1u;

	return p->last_cookie;
}

/* Checks whether the gate allows ghci_out_plan to queue work for who. */
static inline bool ghci_out_gate_open(const struct ghci_out *o, uint32_t who)
{
	if (o->life != GHCI_LIFE_RUN || o->wedged)
		return false;
	if ((who & GHCI_WHO_RESTORE) == 0u && o->in_reset)
		return false;
	if ((who & GHCI_WHO_SEQ) == 0u) {
		if (o->programming || o->hw != GHCI_HW_ON)
			return false;
	}

	return true;
}

/* Reports whether a pending cursor position update is waiting on the next vblank. */
static inline bool ghci_pos_waiting_vbl(const struct ghci_out *o)
{
	if (!o->has_cursor || !o->pos_dirty || o->pos_inflight)
		return false;
	if (!ghci_pl_settled(o, GHCI_PL_CURS))
		return false;

	return o->vbl_count == o->pos_vbl;
}

/* Reports whether the vblank watchdog condition holds right now. */
static inline bool ghci_vbl_watch_needed(const struct ghci_out *o)
{
	if (o->life != GHCI_LIFE_RUN || o->wedged)
		return false;
	if (o->hw != GHCI_HW_ON || o->dark || o->programming || o->in_reset)
		return false;

	if (o->vbl_on || o->ev_wait_vbl)
		return true;

	return ghci_pos_waiting_vbl(o);
}

/* Reports whether every plane tracked by the held event has reached its target generation. */
static inline bool ghci_ev_planes_done(const struct ghci_out *o)
{
	int pl;

	if (o->event == NULL)
		return false;

	/* Checks each plane listed in ev_mask against its required generation. */
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		if ((o->ev_mask & (uint8_t)(1u << pl)) == 0u)
			continue;
		if (o->want.img[pl].ref == NULL)
			continue;
		if ((int32_t)(o->pl[pl].done_gen - o->ev_need[pl]) < 0)
			return false;
	}

	return true;
}

/* Evaluates the held event and either returns it now or waits for the matching VSYNC. */
static inline void ghci_ev_check(struct ghci_out *o, struct ghci_act *act)
{
	if (!ghci_ev_planes_done(o))
		return;

	if (o->ev_wait_vbl)
		return;

	if (o->ts_hz == 0u) {
		o->ev_wait_vbl = true;
		return;
	}

	if (o->ev_ts != 0u &&
	    (int64_t)(o->ev_ts - o->vbl_ts) >= (int64_t)o->half_ticks) {
		o->ev_wait_vbl = true;
		return;
	}

	ghci_ev_return(o, act);
}

/* Requests an asynchronous QUERY_STATE probe if one is not already active. */
static inline void ghci_ask_probe(struct ghci_out *o, uint64_t now, bool vbl,
				  struct ghci_act *act)
{
	if (vbl)
		o->probe_vbl = true;

	if (o->probe == GHCI_PROBE_NONE) {
		o->probe = GHCI_PROBE_WANTED;
		o->probe_tries = 0u;
		o->probe_deadline = now + GHCI_T_PROBE;
		act->flags |= GHCI_ACT_PROBE;
	}
}

/* Handles a taken flip: advances cur/retire, releases DSQ, and updates event timestamp. */
static inline void ghci_pl_take(struct ghci_out *o, int pl, uint32_t frame,
				uint64_t ts, struct ghci_act *act)
{
	struct ghci_pl *p;

	p = &o->pl[pl];
	ghci_out_put(act, p->retire.ref);
	p->retire = p->cur;
	p->cur = p->next;
	ghci_img_clear(&p->next);
	p->done_gen = p->next_gen;
	p->take_frame = frame;
	p->take_ts = ts;
	p->st = GHCI_PL_IDLE;
	p->deadline = 0u;
	ghci_pl_rel(pl, p->epoch, act);

	if (o->event != NULL && (o->ev_mask & (uint8_t)(1u << pl)) != 0u) {
		if (o->ev_ts == 0u || (int64_t)(ts - o->ev_ts) > 0)
			o->ev_ts = ts;
	}
}

/* Handles a device-refused flip: drops next, reverts unchanged want to cur, marks refused. */
static inline void ghci_pl_refuse(struct ghci_out *o, int pl,
				  struct ghci_act *act)
{
	struct ghci_pl *p;

	p = &o->pl[pl];
	ghci_out_put(act, p->next.ref);
	ghci_img_clear(&p->next);
	p->done_gen = p->next_gen;
	p->st = GHCI_PL_IDLE;
	p->deadline = 0u;
	ghci_pl_rel(pl, p->epoch, act);
	o->refused = true;
	act->flags |= GHCI_ACT_REFUSED;

	if (o->event != NULL && (o->ev_mask & (uint8_t)(1u << pl)) != 0u)
		o->ev_wait_vbl = true;

	/* Reverts want to cur if no newer image superseded the refused flip. */
	if (p->want_gen == p->next_gen) {
		bool old_has;
		bool new_has;

		old_has = (o->want.img[pl].ref != NULL);
		new_has = (p->cur.ref != NULL);
		ghci_out_put(act, o->want.img[pl].ref);
		o->want.img[pl] = p->cur;
		if (p->cur.ref != NULL)
			act->get[pl] = p->cur.ref;
		if (pl == GHCI_PL_CURS && o->has_cursor && old_has != new_has)
			o->pos_dirty = true;
	}
}

/* Handles a flip discarded by a reset: drops next and keeps done_gen so it re-queues. */
static inline void ghci_pl_lost(struct ghci_out *o, int pl,
				struct ghci_act *act)
{
	struct ghci_pl *p;

	p = &o->pl[pl];
	ghci_out_put(act, p->next.ref);
	ghci_img_clear(&p->next);
	p->st = GHCI_PL_IDLE;
	p->deadline = 0u;
	ghci_pl_rel(pl, p->epoch, act);
}

/* Clears all hardware image tracking after the display forgot every address. */
static inline void ghci_pl_clear(struct ghci_out *o, int pl,
				 struct ghci_act *act)
{
	struct ghci_pl *p;

	p = &o->pl[pl];
	if (p->st != GHCI_PL_IDLE)
		ghci_pl_rel(pl, p->epoch, act);

	ghci_out_put(act, p->next.ref);
	ghci_out_put(act, p->cur.ref);
	ghci_out_put(act, p->retire.ref);
	ghci_img_clear(&p->next);
	ghci_img_clear(&p->cur);
	ghci_img_clear(&p->retire);
	p->st = GHCI_PL_IDLE;
	p->deadline = 0u;

	if (o->want.img[pl].ref != NULL)
		p->done_gen = p->want_gen - 1u;
}

/* ---- Functions ---- */

/*
 * Makes the state of a display that has not been touched: hw is ON (not
 * known), life is RUN, everything else is 0. epoch is the reset epoch now.
 */
static inline void ghci_out_init(struct ghci_out *o, bool has_cursor,
				 uint32_t ts_hz, uint64_t epoch)
{
	memset(o, 0, sizeof(*o));
	o->hw = GHCI_HW_ON;
	o->life = GHCI_LIFE_RUN;
	o->has_cursor = has_cursor;
	o->ts_hz = ts_hz;
	o->settled_epoch = epoch;
	ghci_calc_frame_timing(NULL, ts_hz, &o->frame_ns, &o->half_ticks);
}

/*
 * Whether plane pl shows what is wanted: want.img[pl] has no image, or
 * done_gen is equal to want_gen. This is the only place that decides it.
 */
static inline bool ghci_pl_settled(const struct ghci_out *o, int pl)
{
	if (o->want.img[pl].ref == NULL)
		return true;

	return o->pl[pl].done_gen == o->pl[pl].want_gen;
}

/*
 * The only function that writes want and takes an event. change (GHCI_CH_*)
 * tells which parts of *want are valid; the image references in those parts
 * become the property of the state, the old ones are put. GHCI_CH_MODE is for
 * the owner of a sequence only; it also computes frame_ns and half_ticks and
 * drops room_deadline.
 *
 * - An image written: gen goes up and is copied to want_gen. When the cursor
 *   gets its first image or loses it, pos_dirty is set too.
 * - want.on changed while dark: DARK_ON or DARK_OFF.
 * - event != NULL: an event that is still held is returned at once. The new
 *   one is taken (true) only if life is RUN, neither wedged nor dark, hw is
 *   ON, and a plane in change has a new image; ev_need is the want_gen of
 *   those planes. Otherwise false, and the event stays with the caller.
 */
static inline bool ghci_out_set_want(struct ghci_out *o,
				     const struct ghci_want *want,
				     uint32_t change, void *event,
				     uint64_t now, struct ghci_act *act)
{
	uint8_t ev_mask;
	bool taken;
	int pl;

	(void)now;

	if ((change & GHCI_CH_MODE) != 0u) {
		bool old_on;

		old_on = o->want.on;
		o->want.on = want->on;
		o->want.need_scdc = want->need_scdc;
		o->want.mode = want->mode;
		ghci_calc_frame_timing(want->on ? &want->mode : NULL, o->ts_hz,
				       &o->frame_ns, &o->half_ticks);
		o->room_deadline = 0u;
		if (o->dark && o->want.on != old_on) {
			if (o->want.on)
				act->flags |= GHCI_ACT_DARK_ON;
			else
				act->flags |= GHCI_ACT_DARK_OFF;
		}
	}

	ev_mask = 0u;

	/* Updates each plane whose image is part of this change. */
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		bool old_has;
		bool new_has;

		if ((change & (1u << pl)) == 0u)
			continue;

		old_has = (o->want.img[pl].ref != NULL);
		new_has = (want->img[pl].ref != NULL);
		ghci_out_put(act, o->want.img[pl].ref);
		o->want.img[pl] = want->img[pl];
		o->gen++;
		o->pl[pl].want_gen = o->gen;

		if (pl == GHCI_PL_CURS && o->has_cursor && old_has != new_has)
			o->pos_dirty = true;
		if (new_has)
			ev_mask |= (uint8_t)(1u << pl);
	}

	if ((change & GHCI_CH_POS) != 0u) {
		o->want.x = want->x;
		o->want.y = want->y;
		o->want.show = want->show;
		if (o->has_cursor)
			o->pos_dirty = true;
	}

	taken = false;
	if (event != NULL) {
		ghci_ev_return(o, act);

		if (o->life == GHCI_LIFE_RUN && !o->wedged && !o->dark &&
		    o->hw == GHCI_HW_ON && ev_mask != 0u) {
			o->event = event;
			o->ev_mask = ev_mask;
			o->ev_wait_vbl = false;
			o->ev_ts = 0u;
			for (pl = 0; pl < GHCI_PL_NUM; pl++) {
				if ((ev_mask & (uint8_t)(1u << pl)) != 0u)
					o->ev_need[pl] = o->pl[pl].want_gen;
			}
			taken = true;
		}
	} else if (o->event != NULL && ghci_ev_planes_done(o)) {
		act->flags |= GHCI_ACT_KICK;
	}

	return taken;
}

/*
 * The only function that decides what is queued. The caller holds ring_lock
 * as well, and calls it before the doorbell is written. who: GHCI_WHO_*.
 *
 * Nothing is queued unless life is RUN and the display is not wedged, and,
 * without RESTORE, in_reset is false, and, without SEQ, programming is false
 * and hw is ON. Then:
 * - a flip for each plane that is IDLE and not settled, if there is room;
 * - the cursor position if has_cursor, pos_dirty, not pos_inflight, there is
 *   room, the cursor plane is settled or its flip is in this issue, and
 *   (without any who bit) vbl_count is not pos_vbl. show is 0 when the plane
 *   has no image. With SEQ it sets pos_sent.
 * Flip and position share the room of the cursor queue; the flip is first.
 *
 * Changes the state to QUEUED with the next cookie, in.fence and in.epoch.
 * When something is left only because there was no room, room_deadline is set
 * if it is 0. When nothing is left for that reason (all is queued, or the
 * rest waits for something else, such as pos_vbl), it is 0 again. A plan that
 * a closed gate stopped does not touch room_deadline. Returns whether *issue
 * has anything in it.
 */
static inline bool ghci_out_plan(struct ghci_out *o, uint32_t who,
				 const struct ghci_plan_in *in,
				 struct ghci_issue *issue)
{
	uint8_t room_curs;
	bool room_blocked;
	bool any;
	bool want_pos;
	int pl;

	memset(issue, 0, sizeof(*issue));

	if (!ghci_out_gate_open(o, who))
		return false;

	room_curs = in->room_curs;
	room_blocked = false;
	any = false;

	/* Selects pending plane flips in primary-then-cursor order. */
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		struct ghci_pl *p;
		uint8_t room;

		p = &o->pl[pl];
		if (p->st != GHCI_PL_IDLE || ghci_pl_settled(o, pl))
			continue;

		room = (pl == GHCI_PL_PRIM) ? in->room_prim : room_curs;
		if (room == 0u) {
			room_blocked = true;
			continue;
		}

		if (pl == GHCI_PL_CURS)
			room_curs--;

		p->st = GHCI_PL_QUEUED;
		p->next = o->want.img[pl];
		p->next_gen = p->want_gen;
		p->cookie = ghci_next_cookie(p);
		p->fence = in->fence;
		p->epoch = in->epoch;
		p->deadline = 0u;

		issue->flip[pl] = true;
		issue->img[pl] = p->next;
		issue->cookie[pl] = p->cookie;
		any = true;
	}

	/* Evaluates cursor position update after cursor flip claims its slot. */
	want_pos = false;
	if (o->has_cursor && o->pos_dirty && !o->pos_inflight &&
	    (ghci_pl_settled(o, GHCI_PL_CURS) || issue->flip[GHCI_PL_CURS]) &&
	    (who == GHCI_WHO_RESTORE ||
	     ((who & GHCI_WHO_SEQ) != 0u && !o->pos_sent) ||
	     o->vbl_count != o->pos_vbl))
		want_pos = true;

	if (want_pos) {
		if (room_curs == 0u) {
			room_blocked = true;
		} else {
			o->pos_dirty = false;
			o->pos_inflight = true;
			o->pos_fence = in->fence;
			o->pos_epoch = in->epoch;
			o->pos_vbl = o->vbl_count;
			if ((who & GHCI_WHO_SEQ) != 0u)
				o->pos_sent = true;

			issue->pos = true;
			issue->x = o->want.x;
			issue->y = o->want.y;
			issue->show = (o->want.img[GHCI_PL_CURS].ref != NULL) &&
				      o->want.show;
			any = true;
		}
	}

	if (room_blocked) {
		if (o->room_deadline == 0u)
			o->room_deadline = in->now + GHCI_T_ROOM;
	} else {
		o->room_deadline = 0u;
	}

	return any;
}

/*
 * Takes back what ghci_out_plan chose, when the ring refused it. next is
 * put, done_gen stays, the position is dirty again and pos_sent is false.
 */
static inline void ghci_out_undo(struct ghci_out *o,
				 const struct ghci_issue *issue,
				 struct ghci_act *act)
{
	int pl;

	/* Reverts every plane flip that was part of the failed emit. */
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		struct ghci_pl *p;

		if (!issue->flip[pl])
			continue;

		p = &o->pl[pl];
		ghci_out_put(act, p->next.ref);
		ghci_img_clear(&p->next);
		p->st = GHCI_PL_IDLE;
		p->cookie = 0u;
		p->fence = 0u;
		p->epoch = 0u;
		p->deadline = 0u;
	}

	if (issue->pos) {
		o->pos_inflight = false;
		o->pos_dirty = true;
		o->pos_sent = false;
		o->pos_fence = 0u;
		o->pos_epoch = 0u;
		o->pos_vbl = o->vbl_count - 1u;
	}
}

/*
 * Whether ghci_out_plan without a who bit would queue something if there was
 * room. False while room_deadline is set: the return of an entry starts
 * push_work then. ghci_out_step, _vsync and _resolve, and the marks that open
 * a gate, end with KICK if this is true.
 */
static inline bool ghci_out_has_work(const struct ghci_out *o)
{
	int pl;

	if (o->room_deadline != 0u)
		return false;
	if (!ghci_out_gate_open(o, 0u))
		return false;

	/* Checks whether any plane flip would be selected. */
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		if (o->pl[pl].st == GHCI_PL_IDLE && !ghci_pl_settled(o, pl))
			return true;
	}

	if (o->has_cursor && o->pos_dirty && !o->pos_inflight &&
	    ghci_pl_settled(o, GHCI_PL_CURS) && o->vbl_count != o->pos_vbl)
		return true;

	return false;
}

/*
 * Reads the records, the fence and the time.
 *
 * A flip, a position or a slot is current when life is RUN and its epoch is
 * settled_epoch, or, while in_reset, larger than settled_epoch. Of one that is
 * not current only a take (the record has the cookie without the cancel bit)
 * is believed; its cancelled record and its fence say nothing. A fault and a
 * wedged display do not start or end any deadline. In
 * the order: records (take, refuse), fences (QUEUED to DECODED, the position
 * is done), deadlines (flip and vblank: ask for a query; probe_deadline: the
 * GHCI_PROBE_TRIES-th time it passes WEDGE, before that PROBE again and
 * GHCI_T_PROBE more; room: WEDGE), the event, heal_at.
 *
 * heal_at in the past, slots_free, life RUN, no sequence and no reset: HEAL,
 * and heal_at moves one second on, so that a lost action comes again.
 * GHCI_MARK_UNWEDGE sets it to 0.
 *
 * The vblank watch runs while hw is ON, someone waits (vbl_on, ev_wait_vbl, or
 * a position that waits for pos_vbl), and none of dark, programming and
 * in_reset. While it does not run, vbl_deadline is 0. While it runs and
 * vbl_deadline is 0 and probe_vbl is false, it is set to 4 frames +
 * GHCI_T_LATE; a VSYNC event sets it anew. When it passes, it becomes 0 and a
 * query is asked for with probe_vbl.
 */
static inline void ghci_out_step(struct ghci_out *o,
				 const struct ghci_step_in *in,
				 struct ghci_act *act)
{
	int pl;

	/* Step 1: check flip completion records for every active plane flip. */
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		struct ghci_pl *p;
		uint32_t val;

		p = &o->pl[pl];
		if (p->st == GHCI_PL_IDLE)
			continue;

		val = in->rec[pl].value;
		if (val == p->cookie) {
			ghci_pl_take(o, pl, in->rec[pl].frame, in->rec[pl].ts,
				     act);
		} else if (val == (p->cookie | GHCI_REC_CANCELLED)) {
			if (ghci_out_current(o, p->epoch))
				ghci_pl_refuse(o, pl, act);
		}
	}

	/* Step 2: advance ring fences for flips and cursor position. */
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		struct ghci_pl *p;

		p = &o->pl[pl];
		if (p->st != GHCI_PL_QUEUED)
			continue;
		if (!ghci_out_trust(o, p->epoch, in->faulted))
			continue;
		if ((int64_t)(in->fence - p->fence) >= 0) {
			p->st = GHCI_PL_DECODED;
			p->deadline = in->now + 4ULL * o->frame_ns + GHCI_T_LATE;
		}
	}

	if (o->pos_inflight && o->pl[GHCI_PL_CURS].st == GHCI_PL_IDLE &&
	    in->slots_free && ghci_out_trust(o, o->pos_epoch, in->faulted)) {
		if ((int64_t)(in->fence - o->pos_fence) >= 0)
			ghci_pos_drop(o, act);
	}

	/* Step 3: evaluate flip deadlines, vblank watch, probe tries, and DSQ room. */
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		struct ghci_pl *p;

		p = &o->pl[pl];
		if (p->st != GHCI_PL_DECODED || p->deadline == 0u)
			continue;
		if (!ghci_out_trust(o, p->epoch, in->faulted))
			continue;
		if (in->now >= p->deadline) {
			p->st = GHCI_PL_PROBE;
			p->deadline = 0u;
			ghci_ask_probe(o, in->now, false, act);
		}
	}

	if (!ghci_vbl_watch_needed(o)) {
		o->vbl_deadline = 0u;
	} else if (!in->faulted) {
		if (o->vbl_deadline != 0u) {
			if (in->now >= o->vbl_deadline) {
				o->vbl_deadline = 0u;
				ghci_ask_probe(o, in->now, true, act);
			}
		} else if (!o->probe_vbl) {
			o->vbl_deadline = in->now + 4ULL * o->frame_ns +
					  GHCI_T_LATE;
		}
	}

	if (o->probe == GHCI_PROBE_WANTED && o->probe_deadline != 0u &&
	    o->life == GHCI_LIFE_RUN && !in->faulted && !o->wedged) {
		if (in->now >= o->probe_deadline) {
			o->probe_tries++;
			if (o->probe_tries >= GHCI_PROBE_TRIES) {
				ghci_out_mark(o, GHCI_MARK_WEDGE, 0u, in->now,
					      act);
			} else {
				o->probe_deadline = in->now + GHCI_T_PROBE;
				act->flags |= GHCI_ACT_PROBE;
			}
		}
	}

	if (o->room_deadline != 0u && o->life == GHCI_LIFE_RUN &&
	    !in->faulted && !o->wedged) {
		if (in->now >= o->room_deadline)
			ghci_out_mark(o, GHCI_MARK_WEDGE, 0u, in->now, act);
	}

	/* Step 4: check whether a held DRM flip event can now be returned. */
	ghci_ev_check(o, act);

	/* Step 5: check scheduled recovery attempt for a wedged or failed display. */
	if (o->heal_at != 0u && in->slots_free && o->life == GHCI_LIFE_RUN &&
	    !o->programming && !o->in_reset && !in->faulted) {
		if (in->now >= o->heal_at) {
			act->flags |= GHCI_ACT_HEAL;
			o->heal_at = in->now + GHCI_T_HEAL;
		}
	}

	if (ghci_out_has_work(o))
		act->flags |= GHCI_ACT_KICK;
}

/*
 * One VSYNC event. The step is the signed difference of the frame counts, or
 * 1 when vbl_valid is false or the difference is negative; 0 stays 0. Unless
 * dark or 0, vbl_count goes on by the step, vbl_ns becomes now, and VBLANK is
 * asked for. vbl_frame and vbl_ts are the start of the next difference. A
 * plane drops retire when frame is take_frame + 1 or later (signed
 * difference), also when dark. A waiting event is returned. Ends probe_vbl.
 */
static inline void ghci_out_vsync(struct ghci_out *o, uint32_t frame,
				  uint64_t ts, uint64_t now,
				  struct ghci_act *act)
{
	uint32_t step;
	int pl;

	if (!o->vbl_valid) {
		step = 1u;
	} else {
		int32_t diff;

		diff = (int32_t)(frame - o->vbl_frame);
		if (diff == 0)
			step = 0u;
		else if (diff < 0)
			step = 1u;
		else
			step = (uint32_t)diff;
	}

	o->vbl_frame = frame;
	o->vbl_ts = ts;
	o->vbl_valid = true;

	if (!o->dark && step != 0u) {
		o->vbl_count += step;
		o->vbl_ns = now;
		act->flags |= GHCI_ACT_VBLANK;
	}

	/* Retires previously replaced images once the next hardware VSYNC arrives. */
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		struct ghci_pl *p;

		p = &o->pl[pl];
		if (p->retire.ref == NULL)
			continue;
		if ((int32_t)(frame - (p->take_frame + 1u)) >= 0) {
			ghci_out_put(act, p->retire.ref);
			ghci_img_clear(&p->retire);
		}
	}

	o->probe_vbl = false;

	if (ghci_ev_planes_done(o))
		ghci_ev_return(o, act);

	if (ghci_vbl_watch_needed(o))
		o->vbl_deadline = now + 4ULL * o->frame_ns + GHCI_T_LATE;
	else
		o->vbl_deadline = 0u;

	if (ghci_out_has_work(o))
		act->flags |= GHCI_ACT_KICK;
}

/*
 * The timer of a dark display. When dark and want.on, vbl_count goes on by 1,
 * vbl_ns becomes now, VBLANK is asked for, and true is returned: start the
 * timer again after frame_ns. Drops no image.
 */
static inline bool ghci_out_dark_tick(struct ghci_out *o, uint64_t now,
				      struct ghci_act *act)
{
	if (!o->dark || !o->want.on)
		return false;

	o->vbl_count++;
	o->vbl_ns = now;
	act->flags |= GHCI_ACT_VBLANK;
	return true;
}

/*
 * Uses the answer of CMD_DISP_QUERY_STATE. why says which parts:
 *
 *            settles flips   reads hw   frame count
 *   PROBE    yes             no         only if probe_vbl
 *   HEAL     yes             yes        new start
 *   RESTORE  yes             yes        no
 *   BASE     no              no         new start
 *   LOOK     no              no         no
 *
 * A flip is settled only if slot->pl_cookie is its cookie. If the epoch of
 * the flip is that of the slot: the same cookie is a take, the cookie with
 * the cancel bit a refuse, anything else a WEDGE. If the flip is older: the
 * same cookie is a take, anything else means it was lost (next is put,
 * done_gen stays, so that it is queued again).
 *
 * PROBE makes probe NONE; a flip that is still in PROBE asks again. With
 * probe_vbl, a frame count that is 2 or more ahead of vbl_frame means that the
 * event ring is dead: ring_bad, and heal_at is now. Less than 2: WEDGE.
 * "reads hw": ENABLE is ON, else HAS_IMAGE or HAS_CURSOR_IMAGE is HELD, else
 * CLEAR, which then does all that GHCI_MARK_CLEAR_OK does.
 */
static inline void ghci_out_resolve(struct ghci_out *o,
				    const struct ghci_slot *slot,
				    const GhciDisplayState *state,
				    enum ghci_why why, uint64_t now,
				    struct ghci_act *act)
{
	bool settle_flips;
	bool read_hw;
	bool new_base;
	bool was_vbl;
	int pl;

	if (why == GHCI_WHY_LOOK || state == NULL)
		return;

	settle_flips = (why == GHCI_WHY_PROBE || why == GHCI_WHY_HEAL ||
			why == GHCI_WHY_RESTORE);
	read_hw = (why == GHCI_WHY_HEAL || why == GHCI_WHY_RESTORE);
	new_base = (why == GHCI_WHY_HEAL || why == GHCI_WHY_BASE);

	/* Settles any in-flight flips that were already out when this query was issued. */
	if (settle_flips && slot != NULL) {
		for (pl = 0; pl < GHCI_PL_NUM; pl++) {
			struct ghci_pl *p;
			uint32_t last_cookie;

			p = &o->pl[pl];
			if (p->st == GHCI_PL_IDLE)
				continue;
			if (slot->pl_cookie[pl] != p->cookie)
				continue;

			last_cookie = (pl == GHCI_PL_PRIM) ?
				      state->last_flip_cookie_primary :
				      state->last_flip_cookie_cursor;

			if (p->epoch == slot->epoch) {
				if (last_cookie == p->cookie) {
					ghci_pl_take(o, pl, state->frame_count,
						     state->snapshot_timestamp,
						     act);
				} else if (last_cookie ==
					   (p->cookie | GHCI_REC_CANCELLED)) {
					ghci_pl_refuse(o, pl, act);
				} else {
					ghci_out_mark(o, GHCI_MARK_WEDGE, 0u,
						      now, act);
				}
			} else {
				if (last_cookie == p->cookie) {
					ghci_pl_take(o, pl, state->frame_count,
						     state->snapshot_timestamp,
						     act);
				} else {
					ghci_pl_lost(o, pl, act);
				}
			}
		}
	}

	/* Updates hardware power/memory state from the snapshot. */
	if (read_hw && !o->wedged) {
		if ((state->state_flags & GHCI_DISP_STATE_ENABLE) != 0u) {
			o->hw = GHCI_HW_ON;
		} else if ((state->state_flags &
			    (GHCI_DISP_STATE_HAS_IMAGE |
			     GHCI_DISP_STATE_HAS_CURSOR_IMAGE)) != 0u) {
			o->hw = GHCI_HW_HELD;
		} else {
			ghci_out_mark(o, GHCI_MARK_CLEAR_OK, 0u, now, act);
		}
	}

	/* Finishes a PROBE query, checking vblank progress and remaining late flips. */
	if (why == GHCI_WHY_PROBE) {
		was_vbl = o->probe_vbl;
		o->probe = GHCI_PROBE_NONE;
		o->probe_vbl = false;
		o->probe_deadline = 0u;

		if (was_vbl && !o->wedged) {
			int32_t diff;

			diff = (int32_t)(state->frame_count - o->vbl_frame);
			if (diff >= 2) {
				o->ring_bad = true;
				o->heal_at = now;
			} else {
				ghci_out_mark(o, GHCI_MARK_WEDGE, 0u, now, act);
			}
		}

		if (!o->wedged &&
		    (o->pl[GHCI_PL_PRIM].st == GHCI_PL_PROBE ||
		     o->pl[GHCI_PL_CURS].st == GHCI_PL_PROBE))
			ghci_ask_probe(o, now, false, act);
	}

	/* Resets the VSYNC frame baseline so the next VSYNC counts as +1. */
	if (new_base) {
		o->vbl_frame = state->frame_count;
		o->vbl_ts = state->snapshot_timestamp;
		o->vbl_valid = false;
		o->vbl_deadline = 0u;
	}

	ghci_ev_check(o, act);

	if (ghci_out_has_work(o))
		act->flags |= GHCI_ACT_KICK;
}

/*
 * Tells the state that something happened. epoch is read for SETTLE only.
 *
 * Wherever probe becomes NONE, probe_vbl is dropped too. Wherever a flip
 * becomes IDLE or pos_inflight ends, the DSQ entry goes into act with the
 * epoch it was queued in.
 *
 * CLEAR_OK     The device forgot everything: put cur, next and retire, make
 *              the planes IDLE and those with an image not settled, return
 *              the event; drop vbl_valid, vbl_deadline, probe, room_deadline,
 *              pos_inflight and pos_sent; pos_dirty if has_cursor. hw is
 *              CLEAR.
 * ON_OK        The display shows want, after S5 or because a reset left it
 *              on: dark ends (DARK_OFF), vbl_valid is dropped.
 * RESET_BEGIN  in_reset. Drops all deadlines, probe and heal_at. Flips stay.
 * SETTLE       in_reset ends, settled_epoch is epoch, also when the display
 *              is wedged or suspended. pos_inflight ends and pos_dirty is
 *              set, if has_cursor. WAKE.
 * WEDGE        wedged and dark, drops all deadlines and probe, returns the
 *              event, sets hang_time and heal_at. No image is put. HANG,
 *              WAKE, and DARK_ON if want.on. Nothing on a wedged display.
 * UNWEDGE      wedged ends, heal_at is 0. dark stays.
 * DARK         dark without wedged: returns the event, DARK_ON if want.on.
 * SUSPEND      life SUSPENDED; drops probe and heal_at. WAKE.
 * RESUME       life RUN, from SUSPENDED or DEAD.
 * DEAD         life DEAD, in_reset ends, dark; returns the event. No image
 *              is put. WAKE.
 */
static inline void ghci_out_mark(struct ghci_out *o, enum ghci_mark what,
				 uint64_t epoch, uint64_t now,
				 struct ghci_act *act)
{
	int pl;

	/* Dispatches each lifecycle or hardware transition to update state flags. */
	switch (what) {
	case GHCI_MARK_CLEAR_OK:
		for (pl = 0; pl < GHCI_PL_NUM; pl++)
			ghci_pl_clear(o, pl, act);
		ghci_ev_return(o, act);
		ghci_pos_drop(o, act);
		o->pos_sent = false;
		if (o->has_cursor)
			o->pos_dirty = true;
		o->vbl_valid = false;
		o->vbl_deadline = 0u;
		o->probe = GHCI_PROBE_NONE;
		o->probe_vbl = false;
		o->probe_deadline = 0u;
		o->room_deadline = 0u;
		o->hw = GHCI_HW_CLEAR;
		break;

	case GHCI_MARK_ON_OK:
		if (o->dark) {
			o->dark = false;
			act->flags |= GHCI_ACT_DARK_OFF;
		}
		o->vbl_valid = false;
		o->vbl_deadline = 0u;
		if (ghci_out_has_work(o))
			act->flags |= GHCI_ACT_KICK;
		break;

	case GHCI_MARK_RESET_BEGIN:
		o->in_reset = true;
		for (pl = 0; pl < GHCI_PL_NUM; pl++)
			o->pl[pl].deadline = 0u;
		o->room_deadline = 0u;
		o->vbl_deadline = 0u;
		o->probe = GHCI_PROBE_NONE;
		o->probe_vbl = false;
		o->probe_deadline = 0u;
		o->heal_at = 0u;
		break;

	case GHCI_MARK_SETTLE:
		o->in_reset = false;
		o->settled_epoch = epoch;
		ghci_pos_drop(o, act);
		if (o->has_cursor)
			o->pos_dirty = true;
		act->flags |= GHCI_ACT_WAKE;
		if (ghci_out_has_work(o))
			act->flags |= GHCI_ACT_KICK;
		break;

	case GHCI_MARK_WEDGE:
		if (o->wedged)
			break;
		o->wedged = true;
		o->dark = true;
		for (pl = 0; pl < GHCI_PL_NUM; pl++)
			o->pl[pl].deadline = 0u;
		o->room_deadline = 0u;
		o->vbl_deadline = 0u;
		o->probe = GHCI_PROBE_NONE;
		o->probe_vbl = false;
		o->probe_deadline = 0u;
		ghci_ev_return(o, act);
		if (o->hang_time != 0u && now >= o->hang_time &&
		    (now - o->hang_time) <= GHCI_T_HEAL_AGAIN)
			o->heal_at = now + GHCI_T_HEAL_LONG;
		else
			o->heal_at = now + GHCI_T_HEAL;
		o->hang_time = now;
		act->flags |= GHCI_ACT_HANG | GHCI_ACT_WAKE;
		if (o->want.on)
			act->flags |= GHCI_ACT_DARK_ON;
		break;

	case GHCI_MARK_UNWEDGE:
		o->wedged = false;
		o->heal_at = 0u;
		break;

	case GHCI_MARK_DARK:
		o->dark = true;
		o->vbl_deadline = 0u;
		ghci_ev_return(o, act);
		if (o->want.on)
			act->flags |= GHCI_ACT_DARK_ON;
		break;

	case GHCI_MARK_SUSPEND:
		o->life = GHCI_LIFE_SUSPENDED;
		o->probe = GHCI_PROBE_NONE;
		o->probe_vbl = false;
		o->probe_deadline = 0u;
		o->vbl_deadline = 0u;
		o->heal_at = 0u;
		act->flags |= GHCI_ACT_WAKE;
		break;

	case GHCI_MARK_RESUME:
		o->life = GHCI_LIFE_RUN;
		if (ghci_out_has_work(o))
			act->flags |= GHCI_ACT_KICK;
		break;

	case GHCI_MARK_DEAD:
		o->life = GHCI_LIFE_DEAD;
		o->in_reset = false;
		o->dark = true;
		for (pl = 0; pl < GHCI_PL_NUM; pl++)
			o->pl[pl].deadline = 0u;
		o->room_deadline = 0u;
		o->vbl_deadline = 0u;
		o->probe = GHCI_PROBE_NONE;
		o->probe_vbl = false;
		o->probe_deadline = 0u;
		o->heal_at = 0u;
		ghci_ev_return(o, act);
		act->flags |= GHCI_ACT_WAKE;
		if (o->want.on)
			act->flags |= GHCI_ACT_DARK_ON;
		break;
	}
}

/*
 * What brings the device to want, from the state read last. active is the
 * active_mode of the last query, compared with ghci_mode_same. owner: the
 * caller holds programming itself.
 */
static inline enum ghci_goal ghci_out_goal(const struct ghci_out *o,
					   const GhciDisplayModeDesc *active,
					   bool owner)
{
	if (o->life != GHCI_LIFE_RUN || o->wedged ||
	    (!owner && o->programming) || !o->taken_over)
		return GHCI_GOAL_NONE;

	if (!o->want.on && o->hw != GHCI_HW_CLEAR)
		return GHCI_GOAL_DARKEN;

	if (!o->want.on)
		return GHCI_GOAL_NONE;

	if (o->hw == GHCI_HW_ON && active != NULL &&
	    ghci_mode_same(active, &o->want.mode))
		return GHCI_GOAL_PUSH;

	if (o->want.need_scdc)
		return GHCI_GOAL_LINK_BAD;

	return GHCI_GOAL_LIGHT;
}

/* DRM starts or stops to wait for vblanks: writes vbl_on. */
static inline void ghci_out_vbl_enable(struct ghci_out *o, bool on,
				       uint64_t now)
{
	o->vbl_on = on;
	if (!ghci_vbl_watch_needed(o)) {
		o->vbl_deadline = 0u;
	} else if (o->vbl_deadline == 0u && !o->probe_vbl) {
		o->vbl_deadline = now + 4ULL * o->frame_ns + GHCI_T_LATE;
	}
}

/*
 * Asks for the ownership of the sequence. OK: programming is set. WAIT: a
 * sequence or a reset runs, nothing changed, wait and ask again. GONE: the
 * display is given up, nothing is set. heal is true for heal_work, which may
 * start on a wedged display. OK also sets all of *seq to 0, so that nothing
 * of an older sequence is left. Without heal, OK and GONE set taken_over, and the
 * caller writes want under the same hold of the lock; with that, a restore
 * that ends "wedged" always sees the want of the commit it passed.
 */
static inline enum ghci_res ghci_out_prog_begin(struct ghci_out *o,
						struct ghci_seq *seq, bool heal)
{
	if (o->life != GHCI_LIFE_RUN) {
		if (!heal)
			o->taken_over = true;
		return GHCI_RES_GONE;
	}

	if (!heal && o->wedged) {
		o->taken_over = true;
		return GHCI_RES_GONE;
	}

	if (o->programming || o->in_reset)
		return GHCI_RES_WAIT;

	o->programming = true;
	if (!heal)
		o->taken_over = true;
	if (seq != NULL)
		memset(seq, 0, sizeof(*seq));

	return GHCI_RES_OK;
}

/*
 * Gives the ownership back. WAKE, and KICK if there is work. When the
 * sequence ended because the display was given up, but it is not given up any
 * more, heal_at becomes now: nobody else would turn the display on.
 */
static inline void ghci_out_prog_end(struct ghci_out *o,
				     const struct ghci_seq *seq, uint64_t now,
				     struct ghci_act *act)
{
	o->programming = false;
	act->flags |= GHCI_ACT_WAKE;

	if (seq != NULL && seq->gone && o->life == GHCI_LIFE_RUN && !o->wedged)
		o->heal_at = now;

	if (ghci_out_has_work(o))
		act->flags |= GHCI_ACT_KICK;
}

/*
 * Whether a Control command may be written now. The caller holds ring_lock
 * too. GONE for a display that is given up; WAIT when the slot is not FREE,
 * or in_reset is set and it is not the slot of the restore; otherwise OK.
 */
static inline enum ghci_res ghci_slot_may_issue(const struct ghci_slot *slot,
						const struct ghci_out *o)
{
	if (o->life != GHCI_LIFE_RUN || o->wedged)
		return GHCI_RES_GONE;

	if (slot->st != GHCI_SLOT_FREE)
		return GHCI_RES_WAIT;

	if (o->in_reset && !slot->restore)
		return GHCI_RES_WAIT;

	return GHCI_RES_OK;
}

/*
 * Fills a FREE slot for a command that is about to be written, before the
 * doorbell. The caller must clear the slot's DMA completion word to 0 under
 * dc->lock before calling ghci_slot_issue(), so a concurrent ghci_slot_step()
 * cannot match a stale completion word (in particular for EVENT_SETUP).
 * async is for the query that probe asks for, in either slot: probe becomes
 * SENT and its deadline ends here, so that an answer that comes at once finds
 * it. restore is not changed.
 */
static inline void ghci_slot_issue(struct ghci_slot *slot, uint8_t op,
				   uint64_t val, uint64_t fence, uint64_t epoch,
				   bool async, struct ghci_out *o)
{
	int pl;

	slot->st = GHCI_SLOT_BUSY;
	slot->op = op;
	slot->async = async;
	slot->val = val;
	slot->fence = fence;
	slot->epoch = epoch;
	slot->deadline = 0u;
	slot->word = 0u;
	slot->res = GHCI_RES_WAIT;

	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		if (o->pl[pl].st != GHCI_PL_IDLE)
			slot->pl_cookie[pl] = o->pl[pl].cookie;
		else
			slot->pl_cookie[pl] = 0u;
	}

	if (async) {
		o->probe = GHCI_PROBE_SENT;
		o->probe_deadline = 0u;
	}
}

/*
 * The ring refused the command: the slot is FREE. For an async one, probe goes
 * back from SENT to WANTED, probe_tries is kept, and the next try is
 * GHCI_T_PROBE away.
 */
static inline void ghci_slot_undo(struct ghci_slot *slot, struct ghci_out *o,
				  uint64_t now)
{
	bool was_async;

	was_async = slot->async;
	slot->st = GHCI_SLOT_FREE;
	slot->async = false;
	slot->deadline = 0u;
	slot->res = GHCI_RES_WAIT;

	if (was_async && o->probe == GHCI_PROBE_SENT) {
		o->probe = GHCI_PROBE_WANTED;
		o->probe_deadline = now + GHCI_T_PROBE;
	}
}

/* Checks whether a completion word belongs to slot. */
static inline bool ghci_slot_word_matches(const struct ghci_slot *slot,
					  uint64_t word)
{
	if (slot->op == GHCI_CMD_DISP_EVENT_SETUP)
		return word != 0u;

	if (slot->val == 0u)
		return false;

	return (word & GHCI_DISP_COMP_VAL_MASK) == slot->val;
}

/*
 * Reads the completion word. Returns WAIT, or the result, which is then also
 * kept in the slot (DONE) until ghci_slot_take. TIMEOUT makes the slot
 * TIMEDOUT and the caller marks WEDGE. An EVENT_SETUP is done when the word
 * is not 0; for the others the value must match. A TIMEDOUT slot becomes FREE
 * when its own word arrives. The word is looked at first. Then an async slot of
 * a display that is given up becomes TIMEDOUT (GONE is returned), and the slot
 * that is not of the restore becomes DONE with CANCELLED when the display is
 * not wedged and settled_epoch is past its epoch. The DSQ entry goes into
 * act->rel_ctrl when the word came or the slot was cancelled, not when it timed
 * out. In DONE, FREE and TIMEDOUT without a word: WAIT.
 */
static inline enum ghci_res ghci_slot_step(struct ghci_slot *slot,
					   uint64_t word,
					   const struct ghci_step_in *in,
					   const struct ghci_out *o,
					   struct ghci_act *act)
{
	int idx;
	bool matched;

	idx = slot->restore ? 0 : 1;

	if (slot->st == GHCI_SLOT_FREE || slot->st == GHCI_SLOT_DONE)
		return GHCI_RES_WAIT;

	matched = ghci_slot_word_matches(slot, word);

	if (slot->st == GHCI_SLOT_TIMEDOUT) {
		if (matched) {
			slot->word = word;
			slot->st = GHCI_SLOT_FREE;
			slot->async = false;
			slot->deadline = 0u;
			ghci_rel_add(&act->rel_ctrl[idx], slot->epoch);
		}
		return GHCI_RES_WAIT;
	}

	/* BUSY: inspect completion word first. */
	if (matched) {
		slot->word = word;
		slot->deadline = 0u;
		slot->st = GHCI_SLOT_DONE;
		ghci_rel_add(&act->rel_ctrl[idx], slot->epoch);

		if ((word & GHCI_DISP_COMP_CANCEL_BIT) != 0u) {
			slot->res = GHCI_RES_CANCELLED;
		} else if (slot->op == GHCI_CMD_DISP_EVENT_SETUP) {
			slot->res = GHCI_RES_OK;
		} else {
			uint32_t status;

			status = (uint32_t)((word >> GHCI_DISP_COMP_STATUS_SHIFT) &
					    GHCI_DISP_COMP_STATUS_MASK);
			if (status == 0u)
				slot->res = GHCI_RES_OK;
			else
				slot->res = GHCI_RES_BADSTATE;
		}

		act->flags |= GHCI_ACT_WAKE;
		return slot->res;
	}

	/* An async slot on a given-up display has no waiter to abandon it. */
	if (slot->async && (o->wedged || o->life != GHCI_LIFE_RUN)) {
		slot->st = GHCI_SLOT_TIMEDOUT;
		slot->deadline = 0u;
		return GHCI_RES_GONE;
	}

	/* Non-restore slot is cancelled once a restore settles past its epoch. */
	if (!slot->restore && !o->wedged && !o->in_reset &&
	    o->life == GHCI_LIFE_RUN && o->settled_epoch > slot->epoch) {
		slot->st = GHCI_SLOT_DONE;
		slot->res = GHCI_RES_CANCELLED;
		slot->deadline = 0u;
		ghci_rel_add(&act->rel_ctrl[idx], slot->epoch);
		act->flags |= GHCI_ACT_WAKE;
		return GHCI_RES_CANCELLED;
	}

	/* Evaluates decode fence and post-decode completion deadline. */
	if (ghci_out_trust(o, slot->epoch, in->faulted)) {
		if (slot->deadline == 0u) {
			if ((int64_t)(in->fence - slot->fence) >= 0)
				slot->deadline = in->now + GHCI_T_CTRL;
		} else if (in->now >= slot->deadline) {
			slot->st = GHCI_SLOT_TIMEDOUT;
			slot->deadline = 0u;
			slot->res = GHCI_RES_TIMEOUT;
			act->flags |= GHCI_ACT_WAKE;
			return GHCI_RES_TIMEOUT;
		}
	}

	return GHCI_RES_WAIT;
}

/*
 * Reports whether waiting on dc->wq for a slot to leave BUSY will actually
 * block. Returns false whenever the slot is not BUSY or the display is no
 * longer running cleanly, so callers must sleep explicitly instead of
 * re-checking immediately.
 */
static inline bool ghci_slot_wait_can_block(const struct ghci_slot *slot,
					    const struct ghci_out *o)
{
	if (slot->st != GHCI_SLOT_BUSY)
		return false;
	if (o->wedged || o->life != GHCI_LIFE_RUN)
		return false;

	return true;
}

/*
 * Interprets one CMD_DISP_SET_MODE completion from the Control slot result
 * and the descriptor status word. Returns GHCI_RES_WAIT when another attempt
 * should be issued, or the final result for the GHCI_SEQ_MODE step.
 */
static inline enum ghci_res ghci_mode_cmd_result(uint32_t try,
						 enum ghci_res ctrl_res,
						 uint32_t mstat)
{
	if (ctrl_res != GHCI_RES_OK && ctrl_res != GHCI_RES_BADSTATE)
		return ctrl_res;

	/*
	 * A descriptor bus error finishes the Control slot with BADSTATE
	 * without writing desc.status. Return BADSTATE instead of interpreting
	 * the untouched sentinel as OK or a mode refusal.
	 */
	if (ctrl_res == GHCI_RES_BADSTATE &&
	    mstat == GHCI_DISP_MODE_STATUS_UNWRITTEN)
		return GHCI_RES_BADSTATE;

	if (ghci_mode_ask_again(try, mstat))
		return GHCI_RES_WAIT;

	if (mstat == GHCI_DISP_MODE_STATUS_OK)
		return GHCI_RES_OK;
	if (mstat == GHCI_DISP_MODE_STATUS_ENABLED)
		return GHCI_RES_BADSTATE;
	if (mstat == GHCI_DISP_MODE_STATUS_CANCELLED)
		return GHCI_RES_CANCELLED;

	return GHCI_RES_REJECTED;
}

/*
 * Takes the result of a DONE slot and makes it FREE. WAIT if it is not DONE.
 * op, epoch and pl_cookie stay as they are for ghci_out_resolve.
 */
static inline enum ghci_res ghci_slot_take(struct ghci_slot *slot)
{
	enum ghci_res res;

	if (slot->st != GHCI_SLOT_DONE)
		return GHCI_RES_WAIT;

	res = slot->res;
	slot->st = GHCI_SLOT_FREE;
	slot->async = false;
	slot->deadline = 0u;
	return res;
}

/*
 * The end of an async slot. Whoever calls ghci_slot_step takes a DONE async
 * slot at once and calls this with the result. OK while probe is SENT is
 * ghci_out_resolve with GHCI_WHY_PROBE; CANCELLED while probe is SENT asks
 * again as ghci_slot_undo does; everything else is dropped.
 */
static inline void ghci_out_probe_done(struct ghci_out *o,
				       const struct ghci_slot *slot,
				       enum ghci_res res,
				       const GhciDisplayState *state,
				       uint64_t now, struct ghci_act *act)
{
	if (o->probe != GHCI_PROBE_SENT)
		return;

	if (res == GHCI_RES_OK) {
		ghci_out_resolve(o, slot, state, GHCI_WHY_PROBE, now, act);
		return;
	}

	if (res == GHCI_RES_CANCELLED) {
		o->probe = GHCI_PROBE_WANTED;
		o->probe_deadline = now + GHCI_T_PROBE;
		return;
	}

	o->probe = GHCI_PROBE_NONE;
	o->probe_vbl = false;
	o->probe_deadline = 0u;
}

/* A waiter leaves without a result: BUSY becomes TIMEDOUT, DONE becomes FREE. */
static inline void ghci_slot_abandon(struct ghci_slot *slot)
{
	if (slot->st == GHCI_SLOT_BUSY) {
		slot->st = GHCI_SLOT_TIMEDOUT;
		slot->deadline = 0u;
	} else if (slot->st == GHCI_SLOT_DONE) {
		slot->st = GHCI_SLOT_FREE;
		slot->async = false;
		slot->deadline = 0u;
	}
}

/*
 * The slot of the restore finished a command. Only a completion without the
 * cancel bit, of a command with a newer epoch, proves that the older command
 * of the other slot has written everything: BUSY becomes DONE with CANCELLED,
 * TIMEDOUT becomes FREE. A cancelled one proves nothing, because CTRL.RESET
 * cancels it while an I2C transfer is still running.
 */
static inline void ghci_slot_release_older(struct ghci_slot *other,
					   const struct ghci_slot *done)
{
	if (done->word == 0u || (done->word & GHCI_DISP_COMP_CANCEL_BIT) != 0u)
		return;

	if (done->epoch <= other->epoch)
		return;

	if (other->st == GHCI_SLOT_BUSY) {
		other->st = GHCI_SLOT_DONE;
		other->res = GHCI_RES_CANCELLED;
		other->deadline = 0u;
	} else if (other->st == GHCI_SLOT_TIMEDOUT) {
		other->st = GHCI_SLOT_FREE;
		other->async = false;
		other->deadline = 0u;
	}
}

/* Enters S2 (FLIPS) after setting hw to HELD and snapshotting wanted generations. */
static inline enum ghci_seq_cmd ghci_seq_enter_flips(struct ghci_seq *seq,
						     struct ghci_out *o)
{
	o->hw = GHCI_HW_HELD;
	seq->gen[GHCI_PL_PRIM] = o->pl[GHCI_PL_PRIM].want_gen;
	seq->gen[GHCI_PL_CURS] = o->pl[GHCI_PL_CURS].want_gen;
	seq->at = GHCI_SEQ_FLIPS;
	return GHCI_SEQ_FLIPS;
}

/* Ends the sequence in FAIL, marking the display dark and scheduling heal if needed. */
static inline enum ghci_seq_cmd ghci_seq_fail(struct ghci_seq *seq,
					      struct ghci_out *o, uint64_t now,
					      struct ghci_act *act,
					      bool mode_or_img)
{
	seq->at = GHCI_SEQ_FAIL;
	ghci_out_mark(o, GHCI_MARK_DARK, 0u, now, act);

	if (!mode_or_img && !seq->gone && o->life == GHCI_LIFE_RUN && !o->wedged)
		o->heal_at = now + GHCI_T_HEAL_LONG;

	return GHCI_SEQ_FAIL;
}

/* Schedules a sequence retry or fails when retry budget is exhausted or in_restore. */
static inline enum ghci_seq_cmd ghci_seq_retry(struct ghci_seq *seq,
					       struct ghci_out *o, uint64_t now,
					       struct ghci_act *act,
					       bool wait_settle)
{
	seq->tries++;
	if (seq->in_restore || seq->tries > GHCI_SEQ_TRIES)
		return ghci_seq_fail(seq, o, now, act, false);

	seq->wait_settle = wait_settle;
	seq->at = GHCI_SEQ_RETRY;
	return GHCI_SEQ_RETRY;
}

/*
 * Starts a sequence, or starts it again after RETRY (tries is kept; whoever
 * begins a new one sets seq to 0 first). Clears refused. Outside of the
 * restore it must be called with in_reset false.
 */
static inline enum ghci_seq_cmd ghci_seq_start(struct ghci_seq *seq,
					       struct ghci_out *o)
{
	o->refused = false;
	seq->failing = false;
	seq->bad_mode = false;
	seq->gone = false;
	seq->wait_settle = false;

	if (o->life != GHCI_LIFE_RUN || o->wedged) {
		seq->gone = true;
		seq->at = GHCI_SEQ_FAIL;
		return GHCI_SEQ_FAIL;
	}

	seq->epoch = o->settled_epoch;

	if (seq->kind == GHCI_SEQ_DARKEN) {
		if (o->hw == GHCI_HW_CLEAR) {
			o->dark = false;
			seq->at = GHCI_SEQ_DONE;
			return GHCI_SEQ_DONE;
		}
		seq->at = GHCI_SEQ_CLEAR;
		return GHCI_SEQ_CLEAR;
	}

	if (o->hw == GHCI_HW_CLEAR)
		return ghci_seq_enter_flips(seq, o);

	seq->at = GHCI_SEQ_CLEAR;
	return GHCI_SEQ_CLEAR;
}

/*
 * The state of S2. GONE; CANCELLED when a reset came (not in the restore);
 * REFUSED; OK when every plane is IDLE and has no wanted image or a done_gen
 * at or past seq->gen (signed difference) and, with has_cursor, pos_sent;
 * otherwise WAIT. Changes of the cursor that come later do not prolong S2.
 */
static inline enum ghci_res ghci_seq_flips(const struct ghci_seq *seq,
					   const struct ghci_out *o)
{
	int pl;

	if (o->life != GHCI_LIFE_RUN || o->wedged)
		return GHCI_RES_GONE;

	if (!seq->in_restore && (o->in_reset || o->settled_epoch != seq->epoch))
		return GHCI_RES_CANCELLED;

	if (o->refused)
		return GHCI_RES_REFUSED;

	/* Verifies each plane is idle and has shown at least its S2-entry generation. */
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		if (o->pl[pl].st != GHCI_PL_IDLE)
			return GHCI_RES_WAIT;
		if (o->want.img[pl].ref != NULL &&
		    (int32_t)(o->pl[pl].done_gen - seq->gen[pl]) < 0)
			return GHCI_RES_WAIT;
	}

	if (o->has_cursor && !o->pos_sent)
		return GHCI_RES_WAIT;

	return GHCI_RES_OK;
}

/*
 * Takes the result of the command the last call returned and gives the next
 * one. hw, CLEAR_OK, ON_OK and DARK are handled inside; hw is set before the
 * command that makes it uncertain is returned. A darkened display ends dark
 * (DARK_OFF).
 *
 * A reset (in_reset, or settled_epoch is not seq->epoch) makes any result a
 * CANCELLED, except in the restore. RETRY adds 1 to tries; more than
 * GHCI_SEQ_TRIES, or in_restore, is FAIL instead. FAIL sets dark. If neither
 * the mode nor an image was the reason, it plans a new try: heal_at is
 * GHCI_T_HEAL_LONG from now.
 */
static inline enum ghci_seq_cmd ghci_seq_step(struct ghci_seq *seq,
					      enum ghci_res res,
					      struct ghci_out *o, uint64_t now,
					      struct ghci_act *act)
{
	if (res == GHCI_RES_GONE || o->life != GHCI_LIFE_RUN || o->wedged) {
		seq->gone = true;
		seq->at = GHCI_SEQ_FAIL;
		return GHCI_SEQ_FAIL;
	}

	if (res == GHCI_RES_TIMEOUT) {
		ghci_out_mark(o, GHCI_MARK_WEDGE, 0u, now, act);
		seq->gone = true;
		seq->at = GHCI_SEQ_FAIL;
		return GHCI_SEQ_FAIL;
	}

	if (!seq->in_restore && (o->in_reset || o->settled_epoch != seq->epoch))
		res = GHCI_RES_CANCELLED;

	if (res == GHCI_RES_CANCELLED)
		return ghci_seq_retry(seq, o, now, act, true);

	/* Advances the sequence state machine according to the current step. */
	switch (seq->at) {
	case GHCI_SEQ_CLEAR:
		if (res != GHCI_RES_OK)
			return ghci_seq_fail(seq, o, now, act, false);

		ghci_out_mark(o, GHCI_MARK_CLEAR_OK, 0u, now, act);

		if (seq->kind == GHCI_SEQ_DARKEN) {
			if (o->dark) {
				o->dark = false;
				act->flags |= GHCI_ACT_DARK_OFF;
			}
			seq->at = GHCI_SEQ_DONE;
			return GHCI_SEQ_DONE;
		}

		if (seq->failing)
			return ghci_seq_fail(seq, o, now, act, true);

		return ghci_seq_enter_flips(seq, o);

	case GHCI_SEQ_FLIPS:
		if (res == GHCI_RES_OK) {
			seq->at = GHCI_SEQ_MODE;
			return GHCI_SEQ_MODE;
		}
		if (res == GHCI_RES_REFUSED) {
			o->refused = false;
			seq->failing = true;
			seq->at = GHCI_SEQ_CLEAR;
			return GHCI_SEQ_CLEAR;
		}
		return ghci_seq_fail(seq, o, now, act, false);

	case GHCI_SEQ_MODE:
		if (res == GHCI_RES_OK) {
			if (seq->nested) {
				o->hw = GHCI_HW_ON;
				seq->at = GHCI_SEQ_ON;
				return GHCI_SEQ_ON;
			}
			seq->at = GHCI_SEQ_YIELD;
			return GHCI_SEQ_YIELD;
		}
		if (res == GHCI_RES_REJECTED) {
			seq->failing = true;
			seq->bad_mode = true;
			seq->at = GHCI_SEQ_CLEAR;
			return GHCI_SEQ_CLEAR;
		}
		if (res == GHCI_RES_BADSTATE) {
			o->hw = GHCI_HW_ON;
			return ghci_seq_retry(seq, o, now, act, false);
		}
		return ghci_seq_fail(seq, o, now, act, false);

	case GHCI_SEQ_YIELD:
		if (res == GHCI_RES_OK) {
			o->hw = GHCI_HW_ON;
			seq->at = GHCI_SEQ_ON;
			return GHCI_SEQ_ON;
		}
		return ghci_seq_fail(seq, o, now, act, false);

	case GHCI_SEQ_ON:
		if (res == GHCI_RES_OK) {
			ghci_out_mark(o, GHCI_MARK_ON_OK, 0u, now, act);
			seq->at = GHCI_SEQ_QUERY;
			return GHCI_SEQ_QUERY;
		}
		if (res == GHCI_RES_BADSTATE)
			return ghci_seq_retry(seq, o, now, act, false);
		return ghci_seq_fail(seq, o, now, act, false);

	case GHCI_SEQ_QUERY:
		if (res == GHCI_RES_OK) {
			seq->at = GHCI_SEQ_DONE;
			return GHCI_SEQ_DONE;
		}
		return ghci_seq_fail(seq, o, now, act, false);

	default:
		return seq->at;
	}
}

/*
 * Whether RETRY may go on: the display is given up (ghci_seq_start then
 * returns FAIL), or the gate is open and, with wait_settle, settled_epoch is
 * past seq->epoch.
 */
static inline bool ghci_seq_may_retry(const struct ghci_seq *seq,
				      const struct ghci_out *o)
{
	if (o->life != GHCI_LIFE_RUN || o->wedged)
		return true;

	if (o->in_reset)
		return false;

	if (seq->wait_settle && o->settled_epoch <= seq->epoch)
		return false;

	return true;
}

/* Returns the earlier of two non-zero deadlines, treating 0 as unset. */
static inline uint64_t ghci_min_deadline(uint64_t best, uint64_t cand)
{
	if (cand == 0u)
		return best;
	if (best == 0u || cand < best)
		return cand;

	return best;
}

/*
 * The next time ghci_out_step or ghci_slot_step has something to do, 0 if
 * never. heal_at counts only while a try could start now.
 */
static inline uint64_t ghci_out_deadline(const struct ghci_out *o,
					 const struct ghci_slot *slots,
					 uint32_t num_slots)
{
	uint64_t best;
	bool slots_free;
	uint32_t i;
	int pl;

	best = 0u;

	if (!o->wedged) {
		for (pl = 0; pl < GHCI_PL_NUM; pl++) {
			if (o->pl[pl].st == GHCI_PL_DECODED &&
			    ghci_out_current(o, o->pl[pl].epoch))
				best = ghci_min_deadline(best, o->pl[pl].deadline);
		}

		if (ghci_vbl_watch_needed(o))
			best = ghci_min_deadline(best, o->vbl_deadline);

		if (o->probe == GHCI_PROBE_WANTED && o->life == GHCI_LIFE_RUN)
			best = ghci_min_deadline(best, o->probe_deadline);

		if (o->life == GHCI_LIFE_RUN)
			best = ghci_min_deadline(best, o->room_deadline);
	}

	slots_free = true;
	if (slots != NULL) {
		for (i = 0u; i < num_slots; i++) {
			if (slots[i].st != GHCI_SLOT_FREE)
				slots_free = false;
			if (slots[i].st == GHCI_SLOT_BUSY && !o->wedged &&
			    ghci_out_current(o, slots[i].epoch))
				best = ghci_min_deadline(best, slots[i].deadline);
		}
	}

	if (o->heal_at != 0u && slots_free && o->life == GHCI_LIFE_RUN &&
	    !o->programming && !o->in_reset)
		best = ghci_min_deadline(best, o->heal_at);

	return best;
}

#endif /* GHCI_DISP_LOGIC_H */
