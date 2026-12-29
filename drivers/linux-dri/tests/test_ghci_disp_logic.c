/* SPDX-License-Identifier: Zlib */
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Userspace unit tests for the flip, event, vblank, and lifecycle state
 * machine functions in ghci_disp_logic.h.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ghci_disp_logic.h"

/* Total failed assertions across all test suites. */
static int failures;

/* Total assertions executed across all test suites. */
static int checks_run;

#define CHECK(cond, msg) do { \
	checks_run++; \
	if (!(cond)) { \
		fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg)); \
		failures++; \
	} \
} while (0)

/* Reference-counted mock image for tracking leaks and double-puts. */
struct mock_img {
	int refs;
	uint64_t pa;
};

/* Global pool of mock images verified to hit zero refs at end of each test. */
#define MAX_MOCK_IMGS 16
static struct mock_img mock_pool[MAX_MOCK_IMGS];

static void reset_imgs(void);
static struct ghci_img make_img(int id, uint32_t stride, uint8_t fmt);
static void apply_act_refs(struct ghci_act *act);
static void apply_issue_refs(const struct ghci_issue *iss);
static void drain_all_refs(struct ghci_out *o);
static void check_all_refs_zero(const char *where);
static struct ghci_step_in make_step_in(uint64_t now, uint64_t fence);
static void test_flip_transition_table(void);
static void test_probe_table(void);
static void test_plan_gates_exhaustive(void);
static void test_cursor_position_and_room(void);
static void test_remove_image_during_flip(void);
static void test_events(void);
static void test_vblank_and_wrap(void);
static void test_vblank_watch(void);
static void test_failed_reset_dead(void);
static void test_stale_vsync_after_clear(void);
static void test_retire_and_dark_tick(void);
static void test_room_deadline(void);
static void test_heal_at(void);
static void test_prog_ownership(void);
static void test_dsq_accounting(void);

/* Resets the mock image reference pool before a test case. */
static void
reset_imgs(void)
{
	int i;

	for (i = 0; i < MAX_MOCK_IMGS; i++) {
		mock_pool[i].refs = 0;
		mock_pool[i].pa = 0x100000ULL + (uint64_t)i * 0x10000ULL;
	}
}

/* Takes one reference on mock image id and returns a ghci_img descriptor. */
static struct ghci_img
make_img(
	int id,
	uint32_t stride,
	uint8_t fmt)
{
	struct ghci_img img;

	mock_pool[id].refs++;
	img.ref = &mock_pool[id];
	img.pa = mock_pool[id].pa;
	img.stride = stride;
	img.format = fmt;
	return img;
}

/* Executes act.get before act.put, matching the driver's lock/unlock contract. */
static void
apply_act_refs(
	struct ghci_act *act)
{
	int pl;
	uint32_t i;

	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		if (act->get[pl] != NULL) {
			struct mock_img *m = (struct mock_img *)act->get[pl];
			m->refs++;
		}
	}

	for (i = 0u; i < act->nput; i++) {
		struct mock_img *m = (struct mock_img *)act->put[i];
		CHECK(m->refs > 0, "put must not underflow image refcount");
		m->refs--;
	}
}

/* Takes one reference for each plane flip selected by ghci_out_plan. */
static void
apply_issue_refs(
	const struct ghci_issue *iss)
{
	int pl;

	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		if (iss->flip[pl] && iss->img[pl].ref != NULL) {
			struct mock_img *m = (struct mock_img *)iss->img[pl].ref;
			m->refs++;
		}
	}
}

/* Drops every image reference owned by o (want, cur, next, retire). */
static void
drain_all_refs(
	struct ghci_out *o)
{
	struct ghci_act act;
	struct ghci_want empty;

	memset(&act, 0, sizeof(act));
	memset(&empty, 0, sizeof(empty));
	ghci_out_set_want(o, &empty, GHCI_CH_PRIM | GHCI_CH_CURS, NULL, 0u, &act);
	apply_act_refs(&act);

	memset(&act, 0, sizeof(act));
	ghci_out_mark(o, GHCI_MARK_CLEAR_OK, 0u, 0u, &act);
	apply_act_refs(&act);
}

/* Verifies every mock image in the pool returned to reference count zero. */
static void
check_all_refs_zero(
	const char *where)
{
	int i;

	for (i = 0; i < MAX_MOCK_IMGS; i++) {
		if (mock_pool[i].refs != 0) {
			fprintf(stderr, "LEAK in %s: img %d refs=%d\n",
				where, i, mock_pool[i].refs);
			failures++;
		}
	}
}

/* Builds a default step input with empty records and free slots. */
static struct ghci_step_in
make_step_in(
	uint64_t now,
	uint64_t fence)
{
	struct ghci_step_in in;

	memset(&in, 0, sizeof(in));
	in.now = now;
	in.fence = fence;
	in.slots_free = true;
	in.rec[GHCI_PL_PRIM].value = GHCI_REC_EMPTY;
	in.rec[GHCI_PL_CURS].value = GHCI_REC_EMPTY;
	return in;
}

/* Verifies flip state transitions across IDLE, QUEUED, DECODED, and PROBE. */
static void
test_flip_transition_table(void)
{
	struct ghci_out o;
	struct ghci_out snap;
	struct ghci_want w;
	struct ghci_act act;
	struct ghci_plan_in pin;
	struct ghci_issue iss;
	struct ghci_step_in sin;

	reset_imgs();
	ghci_out_init(&o, true, 1000000000u, 1u);
	o.vbl_count = 1u;

	/* IDLE ignores empty, stale, and matching records without changing state. */
	snap = o;
	sin = make_step_in(100u, 10u);
	sin.rec[0].value = 1u;
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	CHECK(memcmp(&o, &snap, sizeof(o)) == 0,
	      "IDLE ignores record with bit-exact unchanged state");

	/* Plan transitions IDLE -> QUEUED. */
	memset(&w, 0, sizeof(w));
	w.on = true;
	w.img[0] = make_img(0, 2560u, 0x28u);
	memset(&act, 0, sizeof(act));
	ghci_out_set_want(&o, &w, GHCI_CH_PRIM, NULL, 100u, &act);
	apply_act_refs(&act);

	memset(&pin, 0, sizeof(pin));
	pin.now = 100u;
	pin.epoch = 1u;
	pin.fence = 5u;
	pin.room_prim = 2u;
	pin.room_curs = 8u;
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss) && iss.flip[0],
	      "plan selects primary flip");
	apply_issue_refs(&iss);
	CHECK(o.pl[0].st == GHCI_PL_QUEUED, "IDLE -> QUEUED");

	/* Plan does not select an already QUEUED plane. */
	CHECK(!ghci_out_plan(&o, 0u, &pin, &iss), "QUEUED plane not selected again");

	/* Undo returns QUEUED -> IDLE and puts next. */
	memset(&act, 0, sizeof(act));
	ghci_out_undo(&o, &iss, &act);
	/* Re-construct issue to undo the one we actually issued. */
	iss.flip[0] = true;
	ghci_out_undo(&o, &iss, &act);
	apply_act_refs(&act);
	CHECK(o.pl[0].st == GHCI_PL_IDLE && o.pl[0].next.ref == NULL,
	      "undo returns QUEUED -> IDLE");
	CHECK(mock_pool[0].refs == 1, "only want holds img 0 after undo");

	/* Re-queue, check stale record ignored, then fence passes -> DECODED. */
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss) && iss.flip[0], "re-queue img 0");
	apply_issue_refs(&iss);
	snap = o;
	sin = make_step_in(200u, 4u);
	sin.rec[0].value = o.pl[0].cookie + 1u;
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	CHECK(memcmp(&o, &snap, sizeof(o)) == 0,
	      "stale cookie and unpassed fence leave QUEUED bit-exact");

	/* Fence passed -> DECODED with deadline = now + 4 frames + 200 ms. */
	sin = make_step_in(1000u, 5u);
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	CHECK(o.pl[0].st == GHCI_PL_DECODED &&
	      o.pl[0].deadline == 1000u + 4ULL * o.frame_ns + GHCI_T_LATE,
	      "fence passing moves QUEUED -> DECODED with deadline");

	/* Deadline expiry -> PROBE and asks for probe. */
	sin = make_step_in(o.pl[0].deadline, 5u);
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	CHECK(o.pl[0].st == GHCI_PL_PROBE && o.pl[0].deadline == 0u &&
	      o.probe == GHCI_PROBE_WANTED && (act.flags & GHCI_ACT_PROBE) != 0u,
	      "deadline moves DECODED -> PROBE and requests probe");

	/* Late record matching cookie in PROBE still takes the flip. */
	sin = make_step_in(o.probe_deadline - 1u, 5u);
	sin.rec[0].value = o.pl[0].cookie;
	sin.rec[0].frame = 10u;
	sin.rec[0].ts = 5000u;
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	apply_act_refs(&act);
	CHECK(o.pl[0].st == GHCI_PL_IDLE && o.pl[0].cur.ref == &mock_pool[0] &&
	      o.pl[0].take_frame == 10u && act.rel_prim.n == 1u &&
	      act.rel_prim.epoch == 1u,
	      "matching record in PROBE takes flip and releases DSQ");

	/* Second flip: test refuse with current epoch -> reverts want to cur. */
	w.img[0] = make_img(1, 2560u, 0x28u);
	memset(&act, 0, sizeof(act));
	ghci_out_set_want(&o, &w, GHCI_CH_PRIM, NULL, 2000u, &act);
	apply_act_refs(&act);

	pin.fence = 6u;
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss), "plan img 1");
	apply_issue_refs(&iss);

	sin = make_step_in(2100u, 6u);
	sin.rec[0].value = o.pl[0].cookie | GHCI_REC_CANCELLED;
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	apply_act_refs(&act);
	CHECK(o.pl[0].st == GHCI_PL_IDLE && o.refused &&
	      (act.flags & GHCI_ACT_REFUSED) != 0u &&
	      o.want.img[0].ref == &mock_pool[0] &&
	      ghci_pl_settled(&o, 0) && mock_pool[1].refs == 0 &&
	      mock_pool[0].refs == 2,
	      "refuse drops img 1 and reverts want to cur (img 0)");

	/* Non-current cancelled record (during RESET_BEGIN) is ignored. */
	w.img[0] = make_img(2, 2560u, 0x28u);
	memset(&act, 0, sizeof(act));
	ghci_out_set_want(&o, &w, GHCI_CH_PRIM, NULL, 3000u, &act);
	apply_act_refs(&act);
	pin.fence = 7u;
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss), "plan img 2");
	apply_issue_refs(&iss);

	memset(&act, 0, sizeof(act));
	ghci_out_mark(&o, GHCI_MARK_RESET_BEGIN, 0u, 3100u, &act);
	snap = o;
	sin = make_step_in(3200u, 100u);
	sin.rec[0].value = o.pl[0].cookie | GHCI_REC_CANCELLED;
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	CHECK(memcmp(&o, &snap, sizeof(o)) == 0,
	      "cancelled record and fence from non-current epoch ignored");

	/* Matching non-cancelled record STILL takes even during in_reset. */
	sin.rec[0].value = o.pl[0].cookie;
	sin.rec[0].frame = 11u;
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	apply_act_refs(&act);
	CHECK(o.pl[0].st == GHCI_PL_IDLE && o.pl[0].cur.ref == &mock_pool[2] &&
	      o.pl[0].retire.ref == &mock_pool[0],
	      "non-cancelled take accepted even during reset");

	drain_all_refs(&o);
	check_all_refs_zero("test_flip_transition_table");
}

/* Verifies probe retries (9 tries every 100 ms, wedged at 1000 ms) and probe_vbl clearing. */
static void
test_probe_table(void)
{
	struct ghci_out o;
	struct ghci_act act;
	struct ghci_step_in sin;
	uint64_t t;
	int i;

	ghci_out_init(&o, false, 0u, 1u);
	o.want.on = true;

	/* Arm probe via vblank watch expiry. */
	ghci_out_vbl_enable(&o, true, 0u);
	CHECK(o.vbl_deadline == 4ULL * o.frame_ns + GHCI_T_LATE,
	      "vbl_enable arms vbl_deadline");

	t = o.vbl_deadline;
	sin = make_step_in(t, 0u);
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	CHECK(o.probe == GHCI_PROBE_WANTED && o.probe_vbl &&
	      o.probe_tries == 0u && o.probe_deadline == t + GHCI_T_PROBE &&
	      (act.flags & GHCI_ACT_PROBE) != 0u,
	      "vblank expiry enters PROBE_WANTED with probe_vbl");

	/* 9 retries at 100 ms intervals. */
	for (i = 1; i <= 9; i++) {
		sin = make_step_in(t + (uint64_t)i * GHCI_T_PROBE, 0u);
		memset(&act, 0, sizeof(act));
		ghci_out_step(&o, &sin, &act);
		CHECK(!o.wedged && o.probe == GHCI_PROBE_WANTED &&
		      o.probe_tries == (uint8_t)i &&
		      (act.flags & GHCI_ACT_PROBE) != 0u,
		      "probe retry emits ACT_PROBE without wedging");
	}

	/* 999 ms after ask is NOT wedged yet. */
	sin = make_step_in(t + 10ULL * GHCI_T_PROBE - 1u, 0u);
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	CHECK(!o.wedged, "1 ns before 1000 ms does not wedge");

	/* Exactly 1000 ms (10th expiry) wedges and clears probe + probe_vbl. */
	sin = make_step_in(t + 10ULL * GHCI_T_PROBE, 0u);
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	CHECK(o.wedged && o.probe == GHCI_PROBE_NONE && !o.probe_vbl &&
	      (act.flags & GHCI_ACT_HANG) != 0u,
	      "10th probe expiry wedges and clears probe_vbl");

	/* Every mark that clears probe must also clear probe_vbl. */
	{
		static const enum ghci_mark marks[] = {
			GHCI_MARK_RESET_BEGIN,
			GHCI_MARK_WEDGE,
			GHCI_MARK_CLEAR_OK,
			GHCI_MARK_SUSPEND,
			GHCI_MARK_DEAD,
		};
		size_t m;

		for (m = 0; m < sizeof(marks) / sizeof(marks[0]); m++) {
			ghci_out_init(&o, false, 0u, 1u);
			o.probe = GHCI_PROBE_SENT;
			o.probe_vbl = true;
			memset(&act, 0, sizeof(act));
			ghci_out_mark(&o, marks[m], 0u, 1000u, &act);
			CHECK(o.probe == GHCI_PROBE_NONE && !o.probe_vbl,
			      "mark resets probe to NONE and clears probe_vbl");
		}
	}
}

/* Exhaustively tests all 3 * 2 * 2 * 2 * 3 * 4 = 288 gate combinations for ghci_out_plan. */
static void
test_plan_gates_exhaustive(void)
{
	int life_i;
	int wedged_i;
	int reset_i;
	int prog_i;
	int hw_i;
	uint32_t who;

	reset_imgs();
	for (life_i = 0; life_i < 3; life_i++) {
		for (wedged_i = 0; wedged_i < 2; wedged_i++) {
			for (reset_i = 0; reset_i < 2; reset_i++) {
				for (prog_i = 0; prog_i < 2; prog_i++) {
					for (hw_i = 0; hw_i < 3; hw_i++) {
						for (who = 0u; who < 4u; who++) {
							struct ghci_out o;
							struct ghci_want w;
							struct ghci_act act;
							struct ghci_plan_in pin;
							struct ghci_issue iss;
							bool expect;
							bool got;

							ghci_out_init(&o, false, 0u, 1u);
							memset(&w, 0, sizeof(w));
							w.img[0] = make_img(0, 2560u, 0x28u);
							memset(&act, 0, sizeof(act));
							ghci_out_set_want(&o, &w, GHCI_CH_PRIM, NULL, 0u, &act);
							apply_act_refs(&act);

							o.life = (enum ghci_life)life_i;
							o.wedged = (wedged_i != 0);
							o.in_reset = (reset_i != 0);
							o.programming = (prog_i != 0);
							o.hw = (enum ghci_hw_st)hw_i;

							expect = (o.life == GHCI_LIFE_RUN) &&
								 !o.wedged &&
								 (!o.in_reset || (who & GHCI_WHO_RESTORE) != 0u) &&
								 ((!o.programming && o.hw == GHCI_HW_ON) ||
								  (who & GHCI_WHO_SEQ) != 0u);

							memset(&pin, 0, sizeof(pin));
							pin.now = 100u;
							pin.epoch = 1u;
							pin.fence = 1u;
							pin.room_prim = 2u;
							pin.room_curs = 8u;
							got = ghci_out_plan(&o, who, &pin, &iss);
							if (got)
								apply_issue_refs(&iss);
							CHECK(got == expect,
							      "plan gate decision matches table");
							drain_all_refs(&o);
						}
					}
				}
			}
		}
	}

	check_all_refs_zero("test_plan_gates_exhaustive");
}

/* Verifies cursor position scheduling, room sharing with cursor flip, and pos_sent. */
static void
test_cursor_position_and_room(void)
{
	struct ghci_out o;
	struct ghci_want w;
	struct ghci_act act;
	struct ghci_plan_in pin;
	struct ghci_issue iss;
	struct ghci_step_in sin;

	reset_imgs();
	ghci_out_init(&o, true, 0u, 1u);
	o.vbl_count = 1u;

	/* With room_curs == 1, cursor flip takes the slot and position waits for room. */
	memset(&w, 0, sizeof(w));
	w.img[GHCI_PL_CURS] = make_img(0, 0u, 0u);
	w.x = 10;
	w.y = 20;
	w.show = true;
	memset(&act, 0, sizeof(act));
	ghci_out_set_want(&o, &w, GHCI_CH_CURS | GHCI_CH_POS, NULL, 100u, &act);
	apply_act_refs(&act);

	memset(&pin, 0, sizeof(pin));
	pin.now = 100u;
	pin.epoch = 1u;
	pin.fence = 1u;
	pin.room_prim = 2u;
	pin.room_curs = 1u;
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss), "cursor flip queued");
	apply_issue_refs(&iss);
	CHECK(iss.flip[GHCI_PL_CURS] && !iss.pos && o.room_deadline == 100u + GHCI_T_ROOM,
	      "flip gets priority over pos when room_curs == 1");

	/* Complete cursor flip, then queue position with room_curs == 1. */
	sin = make_step_in(150u, 1u);
	sin.rec[GHCI_PL_CURS].value = o.pl[GHCI_PL_CURS].cookie;
	sin.rec[GHCI_PL_CURS].frame = 1u;
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	apply_act_refs(&act);

	pin.now = 200u;
	pin.fence = 2u;
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss) && iss.pos && iss.show &&
	      iss.x == 10 && iss.y == 20 && o.room_deadline == 0u,
	      "position queues after cursor flip settles");

	/* Position completes only when fence passes AND cursor flip is IDLE. */
	sin = make_step_in(250u, 2u);
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	CHECK(!o.pos_inflight && act.rel_pos.n == 1u && act.rel_pos.epoch == 1u,
	      "pos_inflight clears on fence and releases DSQ");

	/* Same frame move waits for vbl_count to advance when who == 0. */
	w.x = 30;
	memset(&act, 0, sizeof(act));
	ghci_out_set_want(&o, &w, GHCI_CH_POS, NULL, 260u, &act);
	pin.now = 270u;
	pin.fence = 3u;
	CHECK(!ghci_out_plan(&o, 0u, &pin, &iss) && o.room_deadline == 0u,
	      "second position in same vbl waits without setting room_deadline");

	/* WHO_SEQ ignores pos_vbl and sets pos_sent; undo clears pos_sent. */
	o.programming = true;
	CHECK(ghci_out_plan(&o, GHCI_WHO_SEQ, &pin, &iss) && iss.pos && o.pos_sent,
	      "WHO_SEQ queues pos and sets pos_sent");
	memset(&act, 0, sizeof(act));
	ghci_out_undo(&o, &iss, &act);
	CHECK(!o.pos_sent && o.pos_dirty && !o.pos_inflight,
	      "undo clears pos_sent and restores pos_dirty");

	/* CLEAR_OK also clears pos_sent. */
	CHECK(ghci_out_plan(&o, GHCI_WHO_SEQ, &pin, &iss) && o.pos_sent,
	      "re-queue with WHO_SEQ sets pos_sent");
	memset(&act, 0, sizeof(act));
	ghci_out_mark(&o, GHCI_MARK_CLEAR_OK, 0u, 300u, &act);
	apply_act_refs(&act);
	CHECK(!o.pos_sent && o.pos_dirty && !o.pos_inflight && act.rel_pos.n == 1u,
	      "CLEAR_OK clears pos_sent and releases pos DSQ");

	drain_all_refs(&o);
	check_all_refs_zero("test_cursor_position_and_room");
}

/* Verifies removing cursor image during an in-flight flip stays settled and sends SHOW=0 once. */
static void
test_remove_image_during_flip(void)
{
	struct ghci_out o;
	struct ghci_want w;
	struct ghci_act act;
	struct ghci_plan_in pin;
	struct ghci_issue iss;
	struct ghci_step_in sin;

	reset_imgs();
	ghci_out_init(&o, true, 0u, 1u);
	o.vbl_count = 1u;

	memset(&w, 0, sizeof(w));
	w.img[GHCI_PL_CURS] = make_img(0, 0u, 0u);
	w.show = true;
	memset(&act, 0, sizeof(act));
	ghci_out_set_want(&o, &w, GHCI_CH_CURS | GHCI_CH_POS, NULL, 100u, &act);
	apply_act_refs(&act);

	memset(&pin, 0, sizeof(pin));
	pin.now = 100u;
	pin.epoch = 1u;
	pin.fence = 1u;
	pin.room_prim = 2u;
	pin.room_curs = 8u;
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss) && iss.flip[GHCI_PL_CURS] && iss.pos && iss.show,
	      "initial cursor flip and show=1 queued");
	apply_issue_refs(&iss);

	/* Remove cursor image while flip is still in flight. */
	memset(&w, 0, sizeof(w));
	memset(&act, 0, sizeof(act));
	ghci_out_set_want(&o, &w, GHCI_CH_CURS, NULL, 120u, &act);
	apply_act_refs(&act);
	CHECK(ghci_pl_settled(&o, GHCI_PL_CURS) && o.pos_dirty,
	      "removing cursor image marks plane settled and pos_dirty");

	/* Flip takes and fence finishes pos_inflight; advance vblank. */
	sin = make_step_in(150u, 1u);
	sin.rec[GHCI_PL_CURS].value = o.pl[GHCI_PL_CURS].cookie;
	sin.rec[GHCI_PL_CURS].frame = 1u;
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	apply_act_refs(&act);
	CHECK(ghci_pl_settled(&o, GHCI_PL_CURS),
	      "cursor plane remains settled after take of old flip");

	memset(&act, 0, sizeof(act));
	ghci_out_vsync(&o, 2u, 1000u, 160u, &act);
	apply_act_refs(&act);

	/* Next plan queues only SHOW=0 once. */
	pin.now = 170u;
	pin.fence = 2u;
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss) && !iss.flip[GHCI_PL_CURS] &&
	      iss.pos && !iss.show,
	      "SHOW=0 queued once with no cursor flip");

	sin = make_step_in(180u, 2u);
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	CHECK(!ghci_out_has_work(&o), "no more work after SHOW=0");

	/* Putting a new cursor image queues a flip (generation did not go backwards). */
	w.img[GHCI_PL_CURS] = make_img(1, 0u, 0u);
	w.show = true;
	memset(&act, 0, sizeof(act));
	ghci_out_set_want(&o, &w, GHCI_CH_CURS | GHCI_CH_POS, NULL, 200u, &act);
	apply_act_refs(&act);
	CHECK(!ghci_pl_settled(&o, GHCI_PL_CURS), "new cursor image is not settled");

	memset(&act, 0, sizeof(act));
	ghci_out_vsync(&o, 3u, 2000u, 210u, &act);
	apply_act_refs(&act);
	pin.now = 220u;
	pin.fence = 3u;
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss) && iss.flip[GHCI_PL_CURS] && iss.pos && iss.show,
	      "new cursor image queues flip and SHOW=1");
	apply_issue_refs(&iss);

	drain_all_refs(&o);
	check_all_refs_zero("test_remove_image_during_flip");
}

/* Verifies DRM event ownership and delivery across all paths. */
static void
test_events(void)
{
	struct ghci_out o;
	struct ghci_want w;
	struct ghci_act act;
	struct ghci_plan_in pin;
	struct ghci_issue iss;
	struct ghci_step_in sin;
	int ev1 = 1;
	int ev2 = 2;

	reset_imgs();
	/* 1 GHz timestamp clock -> half_ticks ~ 8333333. */
	ghci_out_init(&o, true, 1000000000u, 1u);
	o.vbl_count = 1u;
	o.vbl_ts = 10000000ULL;
	o.vbl_frame = 10u;
	o.vbl_valid = true;

	/* Position-only change does not take an event. */
	memset(&w, 0, sizeof(w));
	w.x = 5;
	memset(&act, 0, sizeof(act));
	CHECK(!ghci_out_set_want(&o, &w, GHCI_CH_POS, &ev1, 100u, &act),
	      "position-only commit does not take event");

	/* Primary flip where VSYNC already arrived (take_ts near vbl_ts) returns immediately. */
	w.img[0] = make_img(0, 2560u, 0x28u);
	memset(&act, 0, sizeof(act));
	CHECK(ghci_out_set_want(&o, &w, GHCI_CH_PRIM, &ev1, 100u, &act),
	      "primary commit takes event");
	apply_act_refs(&act);

	memset(&pin, 0, sizeof(pin));
	pin.now = 100u; pin.epoch = 1u; pin.fence = 1u; pin.room_prim = 2u; pin.room_curs = 8u;
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss), "plan ev1");
	apply_issue_refs(&iss);

	sin = make_step_in(200u, 1u);
	sin.rec[0].value = o.pl[0].cookie;
	sin.rec[0].frame = 11u;
	sin.rec[0].ts = 10000002ULL; /* 2 ticks after vbl_ts -> same VSYNC */
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	apply_act_refs(&act);
	CHECK(act.event == &ev1 && o.event == NULL,
	      "record after matching VSYNC returns event immediately");

	/* Two-plane commit where record arrives BEFORE VSYNC (take_ts >= vbl_ts + half_ticks). */
	w.img[0] = make_img(1, 2560u, 0x28u);
	w.img[1] = make_img(2, 0u, 0u);
	memset(&act, 0, sizeof(act));
	CHECK(ghci_out_set_want(&o, &w, GHCI_CH_PRIM | GHCI_CH_CURS, &ev1, 300u, &act),
	      "2-plane commit takes event");
	apply_act_refs(&act);

	pin.fence = 2u;
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss) && iss.flip[0] && iss.flip[1],
	      "plan both planes");
	apply_issue_refs(&iss);

	/* Only primary takes -> event must still wait for cursor. */
	sin = make_step_in(400u, 2u);
	sin.rec[0].value = o.pl[0].cookie;
	sin.rec[0].frame = 12u;
	sin.rec[0].ts = 26666667ULL;
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	apply_act_refs(&act);
	CHECK(act.event == NULL && o.event == &ev1, "waits until second plane finishes");

	/* Cursor takes -> both done, but VSYNC not arrived yet -> ev_wait_vbl. */
	sin = make_step_in(450u, 2u);
	sin.rec[1].value = o.pl[1].cookie;
	sin.rec[1].frame = 12u;
	sin.rec[1].ts = 26666669ULL;
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	apply_act_refs(&act);
	CHECK(act.event == NULL && o.ev_wait_vbl, "waits for matching VSYNC");

	/* Matching VSYNC arrives -> returns event once. */
	memset(&act, 0, sizeof(act));
	ghci_out_vsync(&o, 11u, 26666667ULL, 500u, &act);
	apply_act_refs(&act);
	CHECK(act.event == &ev1 && o.event == NULL && !o.ev_wait_vbl &&
	      (act.flags & GHCI_ACT_VBLANK) != 0u,
	      "VSYNC delivers waiting event");

	/* New event arriving while an old event is still held returns old event at once. */
	w.img[0] = make_img(3, 2560u, 0x28u);
	memset(&act, 0, sizeof(act));
	CHECK(ghci_out_set_want(&o, &w, GHCI_CH_PRIM, &ev1, 600u, &act), "take ev1");
	apply_act_refs(&act);
	w.img[0] = make_img(4, 2560u, 0x28u);
	memset(&act, 0, sizeof(act));
	CHECK(ghci_out_set_want(&o, &w, GHCI_CH_PRIM, &ev2, 610u, &act), "replace with ev2");
	apply_act_refs(&act);
	CHECK(act.event == &ev1 && o.event == &ev2, "previous event returned early");

	/* Refuse with ts_hz != 0 waits for next VSYNC. */
	pin.fence = 3u;
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss), "plan ev2");
	apply_issue_refs(&iss);
	sin = make_step_in(620u, 3u);
	sin.rec[0].value = o.pl[0].cookie | GHCI_REC_CANCELLED;
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	apply_act_refs(&act);
	CHECK(act.event == NULL && o.ev_wait_vbl, "refuse waits for next VSYNC");
	memset(&act, 0, sizeof(act));
	ghci_out_vsync(&o, 12u, 43333333ULL, 630u, &act);
	apply_act_refs(&act);
	CHECK(act.event == &ev2 && o.event == NULL, "VSYNC returns refused event");

	/* ts_hz == 0 always waits for next VSYNC. */
	o.ts_hz = 0u;
	w.img[0] = make_img(5, 2560u, 0x28u);
	memset(&act, 0, sizeof(act));
	CHECK(ghci_out_set_want(&o, &w, GHCI_CH_PRIM, &ev1, 700u, &act), "take ev1 ts_hz=0");
	apply_act_refs(&act);
	pin.fence = 4u;
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss), "plan ts_hz=0");
	apply_issue_refs(&iss);
	sin = make_step_in(710u, 4u);
	sin.rec[0].value = o.pl[0].cookie;
	sin.rec[0].frame = 13u;
	sin.rec[0].ts = 43333334ULL;
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	apply_act_refs(&act);
	CHECK(act.event == NULL && o.ev_wait_vbl, "ts_hz==0 waits for next VSYNC");

	/* Marks CLEAR_OK, WEDGE, DARK, DEAD each return a held event exactly once. */
	{
		static const enum ghci_mark ev_marks[] = {
			GHCI_MARK_CLEAR_OK,
			GHCI_MARK_WEDGE,
			GHCI_MARK_DARK,
			GHCI_MARK_DEAD,
		};
		size_t m;

		for (m = 0; m < sizeof(ev_marks) / sizeof(ev_marks[0]); m++) {
			struct ghci_out o2;
			ghci_out_init(&o2, false, 0u, 1u);
			o2.event = &ev1;
			memset(&act, 0, sizeof(act));
			ghci_out_mark(&o2, ev_marks[m], 0u, 1000u, &act);
			CHECK(act.event == &ev1 && o2.event == NULL,
			      "mark returns held event exactly once");
		}
	}

	drain_all_refs(&o);
	check_all_refs_zero("test_events");
}

/* Verifies vblank counting, diff=0, negative diffs, dark suppression, and 32-bit wrap. */
static void
test_vblank_and_wrap(void)
{
	struct ghci_out o;
	struct ghci_act act;

	ghci_out_init(&o, false, 1000u, 1u);

	/* First VSYNC with vbl_valid==false advances by 1 and updates vbl_ns. */
	memset(&act, 0, sizeof(act));
	ghci_out_vsync(&o, 100u, 10u, 5000u, &act);
	CHECK(o.vbl_count == 1u && o.vbl_ns == 5000u && o.vbl_valid &&
	      (act.flags & GHCI_ACT_VBLANK) != 0u,
	      "first VSYNC advances count by 1");

	/* diff == 0 changes neither vbl_count, vbl_ns, nor VBLANK flag. */
	memset(&act, 0, sizeof(act));
	ghci_out_vsync(&o, 100u, 11u, 6000u, &act);
	CHECK(o.vbl_count == 1u && o.vbl_ns == 5000u &&
	      (act.flags & GHCI_ACT_VBLANK) == 0u,
	      "duplicate frame_count does not advance vbl_count or vbl_ns");

	/* diff == 5 coalesced VSYNCs advances by 5. */
	memset(&act, 0, sizeof(act));
	ghci_out_vsync(&o, 105u, 20u, 7000u, &act);
	CHECK(o.vbl_count == 6u && o.vbl_ns == 7000u &&
	      (act.flags & GHCI_ACT_VBLANK) != 0u,
	      "coalesced VSYNC advances by 5");

	/* Negative diff resets baseline and advances by 1. */
	memset(&act, 0, sizeof(act));
	ghci_out_vsync(&o, 10u, 30u, 8000u, &act);
	CHECK(o.vbl_count == 7u && o.vbl_ns == 8000u && o.vbl_frame == 10u,
	      "negative frame diff advances by 1 and resets baseline");

	/* 2^32 wrap-around: 0xFFFFFFFF -> 0x00000001 is +2. */
	o.vbl_frame = 0xFFFFFFFFu;
	memset(&act, 0, sizeof(act));
	ghci_out_vsync(&o, 1u, 40u, 9000u, &act);
	CHECK(o.vbl_count == 9u && o.vbl_ns == 9000u,
	      "32-bit frame_count wrap computes +2 correctly");

	/* While dark, hardware VSYNC does not advance vbl_count or vbl_ns. */
	o.dark = true;
	memset(&act, 0, sizeof(act));
	ghci_out_vsync(&o, 2u, 50u, 10000u, &act);
	CHECK(o.vbl_count == 9u && o.vbl_ns == 9000u &&
	      (act.flags & GHCI_ACT_VBLANK) == 0u,
	      "dark display suppresses hardware VSYNC counting");
}

/* Verifies vblank watch arming, clearing on off/on, no duplicate probe, and pos_vbl watching. */
static void
test_vblank_watch(void)
{
	struct ghci_out o;
	struct ghci_act act;
	struct ghci_step_in sin;

	ghci_out_init(&o, true, 0u, 1u);
	o.vbl_on = true;

	/* Dropping each enabling condition clears vbl_deadline. */
	sin = make_step_in(1000u, 0u);
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	CHECK(o.vbl_deadline != 0u, "watch armed when all conditions hold");

	o.hw = GHCI_HW_CLEAR;
	ghci_out_step(&o, &sin, &act);
	CHECK(o.vbl_deadline == 0u, "hw != ON clears vbl_deadline");
	o.hw = GHCI_HW_ON;

	ghci_out_step(&o, &sin, &act);
	o.dark = true;
	ghci_out_step(&o, &sin, &act);
	CHECK(o.vbl_deadline == 0u, "dark clears vbl_deadline");
	o.dark = false;

	ghci_out_step(&o, &sin, &act);
	o.programming = true;
	ghci_out_step(&o, &sin, &act);
	CHECK(o.vbl_deadline == 0u, "programming clears vbl_deadline");
	o.programming = false;

	ghci_out_step(&o, &sin, &act);
	o.in_reset = true;
	ghci_out_step(&o, &sin, &act);
	CHECK(o.vbl_deadline == 0u, "in_reset clears vbl_deadline");
	o.in_reset = false;

	/* Turning off and turning back on 10 seconds later does not fire stale deadline. */
	ghci_out_step(&o, &sin, &act);
	memset(&act, 0, sizeof(act));
	ghci_out_mark(&o, GHCI_MARK_CLEAR_OK, 0u, 2000u, &act);
	o.hw = GHCI_HW_ON;
	memset(&act, 0, sizeof(act));
	ghci_out_mark(&o, GHCI_MARK_ON_OK, 0u, 10000000000ULL, &act);
	sin = make_step_in(10000000000ULL, 0u);
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	CHECK(o.probe == GHCI_PROBE_NONE &&
	      o.vbl_deadline == 10000000000ULL + 4ULL * o.frame_ns + GHCI_T_LATE,
	      "re-enable after 10 s starts fresh deadline without false probe");

	/* Once expired, does not re-arm vbl_deadline until VSYNC or probe finishes. */
	sin = make_step_in(o.vbl_deadline, 0u);
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	CHECK(o.probe_vbl && o.vbl_deadline == 0u, "expired sets probe_vbl and clears deadline");

	sin = make_step_in(sin.now + 10u, 0u);
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	CHECK(o.vbl_deadline == 0u, "does not re-arm while probe_vbl is active");

	/* Cursor position waiting on pos_vbl alone triggers vblank watch. */
	ghci_out_init(&o, true, 0u, 1u);
	o.pos_dirty = true;
	o.vbl_count = 5u;
	o.pos_vbl = 5u;
	sin = make_step_in(500u, 0u);
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	CHECK(o.vbl_deadline == 500u + 4ULL * o.frame_ns + GHCI_T_LATE,
	      "position waiting for pos_vbl arms vblank watch");
}

/* Verifies cancelled records and large fences after DEAD do not refuse or advance flips. */
static void
test_failed_reset_dead(void)
{
	struct ghci_out o;
	struct ghci_want w;
	struct ghci_act act;
	struct ghci_plan_in pin;
	struct ghci_issue iss;
	struct ghci_step_in sin;

	reset_imgs();
	ghci_out_init(&o, false, 0u, 1u);
	memset(&w, 0, sizeof(w));
	w.img[0] = make_img(0, 2560u, 0x28u);
	memset(&act, 0, sizeof(act));
	ghci_out_set_want(&o, &w, GHCI_CH_PRIM, NULL, 100u, &act);
	apply_act_refs(&act);

	memset(&pin, 0, sizeof(pin));
	pin.now = 100u; pin.epoch = 1u; pin.fence = 1u; pin.room_prim = 2u; pin.room_curs = 8u;
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss), "plan flip before reset");
	apply_issue_refs(&iss);

	memset(&act, 0, sizeof(act));
	ghci_out_mark(&o, GHCI_MARK_RESET_BEGIN, 0u, 200u, &act);
	ghci_out_mark(&o, GHCI_MARK_DEAD, 0u, 300u, &act);

	sin = make_step_in(400u, 9999u);
	sin.rec[0].value = o.pl[0].cookie | GHCI_REC_CANCELLED;
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	apply_act_refs(&act);
	CHECK(o.pl[0].st == GHCI_PL_QUEUED && !o.refused &&
	      o.want.img[0].ref == &mock_pool[0] && mock_pool[0].refs == 2,
	      "DEAD ignores cancelled record and large fence and keeps want.img");

	drain_all_refs(&o);
	check_all_refs_zero("test_failed_reset_dead");
}

/* Verifies a stale VSYNC with a large frame_count after CLEAR_OK advances by 1 and drops no image. */
static void
test_stale_vsync_after_clear(void)
{
	struct ghci_out o;
	struct ghci_want w;
	struct ghci_act act;

	reset_imgs();
	ghci_out_init(&o, false, 0u, 1u);
	o.vbl_count = 50u;
	o.vbl_frame = 50u;
	o.vbl_valid = true;

	memset(&w, 0, sizeof(w));
	w.img[0] = make_img(0, 2560u, 0x28u);
	memset(&act, 0, sizeof(act));
	ghci_out_set_want(&o, &w, GHCI_CH_PRIM, NULL, 100u, &act);
	apply_act_refs(&act);

	memset(&act, 0, sizeof(act));
	ghci_out_mark(&o, GHCI_MARK_CLEAR_OK, 0u, 200u, &act);
	apply_act_refs(&act);
	CHECK(!o.vbl_valid, "CLEAR_OK invalidates vbl_frame baseline");

	memset(&act, 0, sizeof(act));
	ghci_out_vsync(&o, 999999u, 50000u, 300u, &act);
	apply_act_refs(&act);
	CHECK(o.vbl_count == 51u && act.nput == 0u && mock_pool[0].refs == 1,
	      "stale large frame_count after CLEAR_OK advances vbl_count by 1 only");

	drain_all_refs(&o);
	check_all_refs_zero("test_stale_vsync_after_clear");
}

/* Verifies retire lifetime on take_frame vs take_frame+1, dark hardware VSYNC, and dark_tick. */
static void
test_retire_and_dark_tick(void)
{
	struct ghci_out o;
	struct ghci_want w;
	struct ghci_act act;
	struct ghci_plan_in pin;
	struct ghci_issue iss;
	struct ghci_step_in sin;

	reset_imgs();
	ghci_out_init(&o, false, 0u, 1u);

	/* Flip img 0, take at frame 10. */
	memset(&w, 0, sizeof(w));
	w.on = true;
	w.img[0] = make_img(0, 2560u, 0x28u);
	memset(&act, 0, sizeof(act));
	ghci_out_set_want(&o, &w, GHCI_CH_PRIM | GHCI_CH_MODE, NULL, 100u, &act);
	apply_act_refs(&act);

	memset(&pin, 0, sizeof(pin));
	pin.now = 100u; pin.epoch = 1u; pin.fence = 1u; pin.room_prim = 2u; pin.room_curs = 8u;
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss), "plan img 0");
	apply_issue_refs(&iss);
	sin = make_step_in(110u, 1u);
	sin.rec[0].value = o.pl[0].cookie;
	sin.rec[0].frame = 10u;
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	apply_act_refs(&act);

	/* Flip img 1, take at frame 11 -> img 0 moves to retire. */
	w.img[0] = make_img(1, 2560u, 0x28u);
	memset(&act, 0, sizeof(act));
	ghci_out_set_want(&o, &w, GHCI_CH_PRIM, NULL, 200u, &act);
	apply_act_refs(&act);
	pin.fence = 2u;
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss), "plan img 1");
	apply_issue_refs(&iss);
	sin = make_step_in(210u, 2u);
	sin.rec[0].value = o.pl[0].cookie;
	sin.rec[0].frame = 11u;
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	apply_act_refs(&act);
	CHECK(o.pl[0].retire.ref == &mock_pool[0] && mock_pool[0].refs == 1,
	      "img 0 moved to retire after img 1 taken");

	/* VSYNC at take_frame (11) does NOT drop retire. */
	memset(&act, 0, sizeof(act));
	ghci_out_vsync(&o, 11u, 1000u, 220u, &act);
	apply_act_refs(&act);
	CHECK(o.pl[0].retire.ref == &mock_pool[0] && mock_pool[0].refs == 1,
	      "VSYNC at take_frame keeps retire");

	/* Enter dark; dark_tick advances vbl_count and vbl_ns but NEVER drops retire. */
	memset(&act, 0, sizeof(act));
	ghci_out_mark(&o, GHCI_MARK_DARK, 0u, 230u, &act);
	CHECK((act.flags & GHCI_ACT_DARK_ON) != 0u, "DARK with want.on asks DARK_ON");

	memset(&act, 0, sizeof(act));
	CHECK(ghci_out_dark_tick(&o, 250u, &act) && o.vbl_ns == 250u &&
	      (act.flags & GHCI_ACT_VBLANK) != 0u && act.nput == 0u &&
	      o.pl[0].retire.ref == &mock_pool[0],
	      "dark_tick advances synthetic vblank without dropping retire");

	/* Hardware VSYNC at take_frame + 1 (12) drops retire even while dark. */
	memset(&act, 0, sizeof(act));
	ghci_out_vsync(&o, 12u, 2000u, 260u, &act);
	apply_act_refs(&act);
	CHECK(o.pl[0].retire.ref == NULL && mock_pool[0].refs == 0,
	      "hardware VSYNC at take_frame + 1 drops retire even while dark");

	/* Turning want.on off while dark emits DARK_OFF and stops dark_tick. */
	w.on = false;
	memset(&act, 0, sizeof(act));
	ghci_out_set_want(&o, &w, GHCI_CH_MODE, NULL, 270u, &act);
	CHECK((act.flags & GHCI_ACT_DARK_OFF) != 0u, "want.on=false while dark emits DARK_OFF");
	memset(&act, 0, sizeof(act));
	CHECK(!ghci_out_dark_tick(&o, 280u, &act), "dark_tick returns false when want.on=false");

	drain_all_refs(&o);
	check_all_refs_zero("test_retire_and_dark_tick");
}

/* Verifies DSQ room deadline expiration and all ways it is cleared or preserved. */
static void
test_room_deadline(void)
{
	struct ghci_out o;
	struct ghci_want w;
	struct ghci_act act;
	struct ghci_plan_in pin;
	struct ghci_issue iss;
	struct ghci_step_in sin;

	reset_imgs();
	ghci_out_init(&o, true, 0u, 1u);
	memset(&w, 0, sizeof(w));
	w.img[0] = make_img(0, 2560u, 0x28u);
	memset(&act, 0, sizeof(act));
	ghci_out_set_want(&o, &w, GHCI_CH_PRIM, NULL, 100u, &act);
	apply_act_refs(&act);

	/* No room -> arms room_deadline at now + 1 s; has_work becomes false. */
	memset(&pin, 0, sizeof(pin));
	pin.now = 1000u; pin.epoch = 1u; pin.fence = 1u; pin.room_prim = 0u; pin.room_curs = 8u;
	CHECK(!ghci_out_plan(&o, 0u, &pin, &iss) &&
	      o.room_deadline == 1000u + GHCI_T_ROOM && !ghci_out_has_work(&o),
	      "no room arms 1 s room_deadline and suppresses KICK");

	/* Closed gate in plan must NOT clear room_deadline. */
	o.programming = true;
	CHECK(!ghci_out_plan(&o, 0u, &pin, &iss) &&
	      o.room_deadline == 1000u + GHCI_T_ROOM,
	      "closed gate leaves room_deadline intact");
	o.programming = false;

	/* 1 ns before deadline -> not wedged; at deadline -> wedged. */
	sin = make_step_in(1000u + GHCI_T_ROOM - 1u, 0u);
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	CHECK(!o.wedged, "1 ns before room_deadline does not wedge");

	sin = make_step_in(1000u + GHCI_T_ROOM, 0u);
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	CHECK(o.wedged && o.room_deadline == 0u, "room_deadline expiry wedges");

	/* CLEAR_OK, RESET_BEGIN, and GHCI_CH_MODE each clear room_deadline. */
	o.wedged = false;
	o.dark = false;
	o.room_deadline = 5000u;
	memset(&act, 0, sizeof(act));
	ghci_out_mark(&o, GHCI_MARK_RESET_BEGIN, 0u, 2000u, &act);
	CHECK(o.room_deadline == 0u, "RESET_BEGIN clears room_deadline");

	o.in_reset = false;
	o.room_deadline = 5000u;
	memset(&act, 0, sizeof(act));
	ghci_out_set_want(&o, &w, GHCI_CH_MODE, NULL, 2100u, &act);
	CHECK(o.room_deadline == 0u, "GHCI_CH_MODE clears room_deadline");

	/* Room returns for flip, only pos waiting on pos_vbl remains -> room_deadline = 0. */
	o.room_deadline = 5000u;
	o.pos_dirty = true;
	o.vbl_count = 3u;
	o.pos_vbl = 3u;
	pin.room_prim = 1u;
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss) && iss.flip[0] && !iss.pos &&
	      o.room_deadline == 0u,
	      "room_deadline clears when remaining work waits only on pos_vbl");
	apply_issue_refs(&iss);

	drain_all_refs(&o);
	check_all_refs_zero("test_room_deadline");
}

/* Verifies heal_at gating, 1 s reschedule on lost action, and 119 s vs 121 s backoff. */
static void
test_heal_at(void)
{
	struct ghci_out o;
	struct ghci_act act;
	struct ghci_step_in sin;

	ghci_out_init(&o, false, 0u, 1u);

	/* First hang schedules heal after 1 s. */
	memset(&act, 0, sizeof(act));
	ghci_out_mark(&o, GHCI_MARK_WEDGE, 0u, 1000u, &act);
	CHECK(o.heal_at == 1000u + GHCI_T_HEAL, "first WEDGE sets heal_at +1 s");

	/* Blocked when slots_free is false, programming is true, in_reset is true, or life != RUN. */
	sin = make_step_in(1000u + GHCI_T_HEAL, 0u);
	sin.slots_free = false;
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	CHECK((act.flags & GHCI_ACT_HEAL) == 0u, "slots_free=false blocks HEAL");

	sin.slots_free = true;
	o.programming = true;
	ghci_out_step(&o, &sin, &act);
	CHECK((act.flags & GHCI_ACT_HEAL) == 0u, "programming blocks HEAL");
	o.programming = false;

	o.in_reset = true;
	ghci_out_step(&o, &sin, &act);
	CHECK((act.flags & GHCI_ACT_HEAL) == 0u, "in_reset blocks HEAL");
	o.in_reset = false;

	o.life = GHCI_LIFE_DEAD;
	ghci_out_step(&o, &sin, &act);
	CHECK((act.flags & GHCI_ACT_HEAL) == 0u, "life!=RUN blocks HEAL");
	o.life = GHCI_LIFE_RUN;

	/* All conditions met: emits HEAL and moves heal_at forward by 1 s. */
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	CHECK((act.flags & GHCI_ACT_HEAL) != 0u &&
	      o.heal_at == sin.now + GHCI_T_HEAL,
	      "HEAL emitted and rescheduled 1 s later in case action is lost");

	/* Lost action fires again 1 s later. */
	sin.now += GHCI_T_HEAL;
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	CHECK((act.flags & GHCI_ACT_HEAL) != 0u, "HEAL repeats after 1 s");

	/* Second hang 119 s after first -> 60 s backoff. */
	memset(&act, 0, sizeof(act));
	ghci_out_mark(&o, GHCI_MARK_UNWEDGE, 0u, 119000ULL * GHCI_MS, &act);
	CHECK(o.heal_at == 0u, "UNWEDGE clears heal_at");
	ghci_out_mark(&o, GHCI_MARK_WEDGE, 0u, 1000u + 119000ULL * GHCI_MS, &act);
	CHECK(o.heal_at == 1000u + 119000ULL * GHCI_MS + GHCI_T_HEAL_LONG,
	      "second hang within 119 s uses 60 s backoff");

	/* Third hang 121 s after second -> back to 1 s. */
	ghci_out_mark(&o, GHCI_MARK_UNWEDGE, 0u, 1000u + 240000ULL * GHCI_MS, &act);
	ghci_out_mark(&o, GHCI_MARK_WEDGE, 0u, 1000u + 240000ULL * GHCI_MS, &act);
	CHECK(o.heal_at == 1000u + 240000ULL * GHCI_MS + GHCI_T_HEAL,
	      "hang 121 s after previous uses 1 s backoff");
}

/* Verifies prog_begin (3 results x heal, zeroing seq) and prog_end heal scheduling. */
static void
test_prog_ownership(void)
{
	struct ghci_out o;
	struct ghci_seq seq;
	struct ghci_act act;

	ghci_out_init(&o, false, 0u, 1u);

	/* OK zeroes garbage seq and sets programming + taken_over. */
	memset(&seq, 0xAA, sizeof(seq));
	CHECK(ghci_out_prog_begin(&o, &seq, false) == GHCI_RES_OK, "prog_begin OK");
	CHECK(o.programming && o.taken_over && !seq.gone && !seq.in_restore &&
	      !seq.nested && seq.tries == 0u,
	      "OK zeroes entire seq struct");

	/* WAIT while programming leaves seq untouched. */
	seq.tries = 2u;
	CHECK(ghci_out_prog_begin(&o, &seq, false) == GHCI_RES_WAIT && seq.tries == 2u,
	      "WAIT while programming does not clobber seq");

	/* prog_end clears programming and sets WAKE. */
	memset(&act, 0, sizeof(act));
	ghci_out_prog_end(&o, &seq, 500u, &act);
	CHECK(!o.programming && (act.flags & GHCI_ACT_WAKE) != 0u && o.heal_at == 0u,
	      "normal prog_end clears programming and wakes");

	/* Wedged: non-heal returns GONE (sets taken_over), heal returns OK. */
	ghci_out_init(&o, false, 0u, 1u);
	o.wedged = true;
	memset(&seq, 0x55, sizeof(seq));
	CHECK(ghci_out_prog_begin(&o, &seq, false) == GHCI_RES_GONE &&
	      o.taken_over && !o.programming && seq.tries == 0x55u,
	      "wedged non-heal returns GONE and sets taken_over");

	CHECK(ghci_out_prog_begin(&o, &seq, true) == GHCI_RES_OK &&
	      o.programming && seq.tries == 0u,
	      "wedged heal returns OK and zeroes seq");

	/* Abandoned sequence (seq.gone) when display is no longer wedged sets heal_at=now. */
	o.wedged = false;
	seq.gone = true;
	memset(&act, 0, sizeof(act));
	ghci_out_prog_end(&o, &seq, 9999u, &act);
	CHECK(o.heal_at == 9999u,
	      "prog_end with seq.gone on unwedged RUN display sets heal_at = now");

	/* WAIT during in_reset (both heal and non-heal). */
	o.in_reset = true;
	CHECK(ghci_out_prog_begin(&o, &seq, false) == GHCI_RES_WAIT,
	      "in_reset non-heal returns WAIT");
	CHECK(ghci_out_prog_begin(&o, &seq, true) == GHCI_RES_WAIT,
	      "in_reset heal returns WAIT");

	/* life != RUN returns GONE for both heal and non-heal. */
	o.life = GHCI_LIFE_SUSPENDED;
	CHECK(ghci_out_prog_begin(&o, &seq, false) == GHCI_RES_GONE,
	      "SUSPENDED non-heal returns GONE");
	CHECK(ghci_out_prog_begin(&o, &seq, true) == GHCI_RES_GONE,
	      "SUSPENDED heal returns GONE");
}

/* Verifies DSQ release counts and epoch tags match queued entries across all exit paths. */
static void
test_dsq_accounting(void)
{
	struct ghci_out o;
	struct ghci_want w;
	struct ghci_act act;
	struct ghci_plan_in pin;
	struct ghci_issue iss;
	struct ghci_step_in sin;

	reset_imgs();
	ghci_out_init(&o, true, 0u, 7u);
	o.vbl_count = 1u;

	memset(&w, 0, sizeof(w));
	w.img[0] = make_img(0, 2560u, 0x28u);
	w.img[1] = make_img(1, 0u, 0u);
	w.show = true;
	memset(&act, 0, sizeof(act));
	ghci_out_set_want(&o, &w, GHCI_CH_PRIM | GHCI_CH_CURS | GHCI_CH_POS,
			  NULL, 0u, &act);
	apply_act_refs(&act);

	memset(&pin, 0, sizeof(pin));
	pin.now = 10u; pin.epoch = 7u; pin.fence = 1u; pin.room_prim = 2u; pin.room_curs = 8u;
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss) && iss.flip[0] && iss.flip[1] && iss.pos,
	      "all three DSQ items queued at epoch 7");
	apply_issue_refs(&iss);

	/* SETTLE drops pos_inflight with epoch 7. */
	memset(&act, 0, sizeof(act));
	ghci_out_mark(&o, GHCI_MARK_SETTLE, 8u, 20u, &act);
	CHECK(act.rel_pos.n == 1u && act.rel_pos.epoch == 7u &&
	      act.rel_prim.n == 0u && act.rel_curs.n == 0u,
	      "SETTLE releases pos entry with its queued epoch 7");

	/* CLEAR_OK releases both remaining in-flight flips with epoch 7. */
	memset(&act, 0, sizeof(act));
	ghci_out_mark(&o, GHCI_MARK_CLEAR_OK, 0u, 30u, &act);
	apply_act_refs(&act);
	CHECK(act.rel_prim.n == 1u && act.rel_prim.epoch == 7u &&
	      act.rel_curs.n == 1u && act.rel_curs.epoch == 7u,
	      "CLEAR_OK releases primary and cursor DSQ entries with epoch 7");

	/* ghci_pl_lost releases entry with queued epoch without advancing done_gen. */
	o.hw = GHCI_HW_ON;
	o.vbl_count = 2u;
	pin.epoch = 8u; pin.fence = 2u;
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss) && iss.flip[0] && iss.flip[1] && iss.pos,
	      "re-queue at epoch 8 after CLEAR_OK");
	apply_issue_refs(&iss);
	memset(&act, 0, sizeof(act));
	ghci_pl_lost(&o, GHCI_PL_PRIM, &act);
	apply_act_refs(&act);
	CHECK(act.rel_prim.n == 1u && act.rel_prim.epoch == 8u &&
	      !ghci_pl_settled(&o, GHCI_PL_PRIM),
	      "pl_lost releases DSQ with epoch 8 and keeps plane unsettled");

	sin = make_step_in(40u, 2u);
	sin.rec[GHCI_PL_CURS].value = o.pl[GHCI_PL_CURS].cookie;
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	apply_act_refs(&act);
	CHECK(act.rel_curs.n == 1u && act.rel_curs.epoch == 8u &&
	      act.rel_pos.n == 1u && act.rel_pos.epoch == 8u,
	      "take and fence release cursor and pos DSQ entries with epoch 8");

	drain_all_refs(&o);
	check_all_refs_zero("test_dsq_accounting");
}

int
main(void)
{
	test_flip_transition_table();
	test_probe_table();
	test_plan_gates_exhaustive();
	test_cursor_position_and_room();
	test_remove_image_during_flip();
	test_events();
	test_vblank_and_wrap();
	test_vblank_watch();
	test_failed_reset_dead();
	test_stale_vsync_after_clear();
	test_retire_and_dark_tick();
	test_room_deadline();
	test_heal_at();
	test_prog_ownership();
	test_dsq_accounting();

	if (failures != 0) {
		fprintf(stderr, "test_ghci_disp_logic: %d FAILURE(S) out of %d checks\n",
			failures, checks_run);
		return 1;
	}

	printf("test_ghci_disp_logic: ALL PASSED (%d checks)\n", checks_run);
	return 0;
}
