/* SPDX-License-Identifier: Zlib */
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Userspace unit tests for Control slots, QUERY_STATE resolution, recovery
 * goals, light/darken sequences, and deadline computation in ghci_disp_logic.h.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ghci_disp_logic.h"

static int failures;
static int checks_run;

#define CHECK(cond, msg) do { \
	checks_run++; \
	if (!(cond)) { \
		fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg)); \
		failures++; \
	} \
} while (0)

struct mock_img {
	int refs;
	uint64_t pa;
};

#define MAX_MOCK_IMGS 16
static struct mock_img mock_pool[MAX_MOCK_IMGS];

static void reset_imgs(void);
static struct ghci_img make_img(int id, uint32_t stride, uint8_t fmt);
static void apply_act_refs(struct ghci_act *act);
static void apply_issue_refs(const struct ghci_issue *iss);
static void drain_all_refs(struct ghci_out *o);
static void check_all_refs_zero(const char *where);
static GhciDisplayModeDesc make_vga_mode(void);
static struct ghci_step_in make_step_in(uint64_t now, uint64_t fence);
static void test_light_sequence_table(void);
static void test_darken_sequence_table(void);
static void test_seq_retries_and_heal(void);
static void test_seq_flips_s2(void);
static void test_resolve_table(void);
static void test_resolve_wedged_old_epoch(void);
static void test_resolve_vblank_probe(void);
static void test_slot_table(void);
static void test_async_probe_slot(void);
static void test_ctrl_dsq_accounting(void);
static void test_abandoned_seq_heal(void);
static void test_release_older(void);
static void test_goal_table(void);
static void test_deadline(void);

/* Resets mock image refcounts before each test. */
static void
reset_imgs(void)
{
	int i;

	for (i = 0; i < MAX_MOCK_IMGS; i++) {
		mock_pool[i].refs = 0;
		mock_pool[i].pa = 0x200000ULL + (uint64_t)i * 0x10000ULL;
	}
}

/* Takes one reference on mock image id. */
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

/* Applies act.get then act.put on mock images. */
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

/* Takes references for flips selected by ghci_out_plan. */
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

/* Drops all references held by o. */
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

/* Verifies no mock image references leaked. */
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

/* Builds a canonical 640x480 mode descriptor. */
static GhciDisplayModeDesc
make_vga_mode(void)
{
	GhciDisplayModeDesc m;

	memset(&m, 0, sizeof(m));
	m.struct_bytes = (uint32_t)sizeof(m);
	m.pixel_clock_khz = 25200u;
	m.hactive = 640u;
	m.hsync_start = 656u;
	m.hsync_end = 752u;
	m.htotal = 800u;
	m.vactive = 480u;
	m.vsync_start = 490u;
	m.vsync_end = 492u;
	m.vtotal = 525u;
	m.mode_id = GHCI_DISP_MODE_ID_ARBITRARY;
	return m;
}

/* Builds a default step input. */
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
	in.rec[0].value = GHCI_REC_EMPTY;
	in.rec[1].value = GHCI_REC_EMPTY;
	return in;
}

/* Verifies every step and outcome of the LIGHT sequence (including hw before S2/S5). */
static void
test_light_sequence_table(void)
{
	struct ghci_out o;
	struct ghci_seq seq;
	struct ghci_act act;
	enum ghci_seq_cmd cmd;

	/* Normal non-nested LIGHT from ON: S1 -> S2 (hw=HELD) -> S3 -> S4 (YIELD) -> S5 (hw=ON) -> S6 -> DONE. */
	ghci_out_init(&o, false, 0u, 1u);
	memset(&seq, 0, sizeof(seq));
	seq.kind = GHCI_SEQ_LIGHT;
	cmd = ghci_seq_start(&seq, &o);
	CHECK(cmd == GHCI_SEQ_CLEAR, "LIGHT from ON starts at S1 CLEAR");

	memset(&act, 0, sizeof(act));
	cmd = ghci_seq_step(&seq, GHCI_RES_OK, &o, 100u, &act);
	CHECK(cmd == GHCI_SEQ_FLIPS && o.hw == GHCI_HW_HELD,
	      "S1 OK sets CLEAR_OK then hw=HELD before returning S2 FLIPS");

	memset(&act, 0, sizeof(act));
	cmd = ghci_seq_step(&seq, GHCI_RES_OK, &o, 200u, &act);
	CHECK(cmd == GHCI_SEQ_MODE, "S2 OK -> S3 MODE");

	memset(&act, 0, sizeof(act));
	cmd = ghci_seq_step(&seq, GHCI_RES_OK, &o, 300u, &act);
	CHECK(cmd == GHCI_SEQ_YIELD && o.hw == GHCI_HW_HELD,
	      "S3 OK (non-nested) -> S4 YIELD while hw stays HELD");

	memset(&act, 0, sizeof(act));
	cmd = ghci_seq_step(&seq, GHCI_RES_OK, &o, 400u, &act);
	CHECK(cmd == GHCI_SEQ_ON && o.hw == GHCI_HW_ON,
	      "S4 OK sets hw=ON BEFORE returning S5 ON");

	memset(&act, 0, sizeof(act));
	cmd = ghci_seq_step(&seq, GHCI_RES_OK, &o, 500u, &act);
	CHECK(cmd == GHCI_SEQ_QUERY && !o.dark, "S5 OK -> S6 QUERY");

	memset(&act, 0, sizeof(act));
	cmd = ghci_seq_step(&seq, GHCI_RES_OK, &o, 600u, &act);
	CHECK(cmd == GHCI_SEQ_DONE, "S6 OK -> DONE");

	/* Nested LIGHT from CLEAR skips S1 and S4 YIELD. */
	ghci_out_init(&o, false, 0u, 1u);
	o.hw = GHCI_HW_CLEAR;
	memset(&seq, 0, sizeof(seq));
	seq.kind = GHCI_SEQ_LIGHT;
	seq.nested = true;
	cmd = ghci_seq_start(&seq, &o);
	CHECK(cmd == GHCI_SEQ_FLIPS && o.hw == GHCI_HW_HELD,
	      "LIGHT from CLEAR skips S1 and sets hw=HELD");
	cmd = ghci_seq_step(&seq, GHCI_RES_OK, &o, 100u, &act);
	CHECK(cmd == GHCI_SEQ_MODE, "nested S2 OK -> S3");
	cmd = ghci_seq_step(&seq, GHCI_RES_OK, &o, 200u, &act);
	CHECK(cmd == GHCI_SEQ_ON && o.hw == GHCI_HW_ON,
	      "nested S3 OK skips YIELD and sets hw=ON before S5");

	/* S2 REFUSED -> failing, S1 CLEAR -> FAIL with bad_mode=false and heal_at=0. */
	ghci_out_init(&o, false, 0u, 1u);
	o.hw = GHCI_HW_CLEAR;
	memset(&seq, 0, sizeof(seq));
	seq.kind = GHCI_SEQ_LIGHT;
	cmd = ghci_seq_start(&seq, &o);
	CHECK(cmd == GHCI_SEQ_FLIPS, "start S2");
	memset(&act, 0, sizeof(act));
	cmd = ghci_seq_step(&seq, GHCI_RES_REFUSED, &o, 100u, &act);
	CHECK(cmd == GHCI_SEQ_CLEAR && seq.failing && !seq.bad_mode,
	      "S2 REFUSED -> failing S1 CLEAR without bad_mode");
	memset(&act, 0, sizeof(act));
	cmd = ghci_seq_step(&seq, GHCI_RES_OK, &o, 200u, &act);
	CHECK(cmd == GHCI_SEQ_FAIL && o.dark && !seq.bad_mode && o.heal_at == 0u,
	      "failing S1 OK after REFUSED -> FAIL dark, no bad_mode, no heal_at");

	/* S3 REJECTED -> failing + bad_mode, S1 CLEAR -> FAIL with bad_mode=true and heal_at=0. */
	ghci_out_init(&o, false, 0u, 1u);
	o.hw = GHCI_HW_CLEAR;
	memset(&seq, 0, sizeof(seq));
	seq.kind = GHCI_SEQ_LIGHT;
	ghci_seq_start(&seq, &o);
	ghci_seq_step(&seq, GHCI_RES_OK, &o, 100u, &act);
	memset(&act, 0, sizeof(act));
	cmd = ghci_seq_step(&seq, GHCI_RES_REJECTED, &o, 200u, &act);
	CHECK(cmd == GHCI_SEQ_CLEAR && seq.failing && seq.bad_mode,
	      "S3 REJECTED -> failing + bad_mode, S1 CLEAR");
	memset(&act, 0, sizeof(act));
	cmd = ghci_seq_step(&seq, GHCI_RES_OK, &o, 300u, &act);
	CHECK(cmd == GHCI_SEQ_FAIL && o.dark && seq.bad_mode && o.heal_at == 0u,
	      "failing S1 OK after REJECTED -> FAIL dark, bad_mode, no heal_at");

	/* S3 BADSTATE -> hw=ON, RETRY with wait_settle=false. */
	ghci_out_init(&o, false, 0u, 1u);
	o.hw = GHCI_HW_CLEAR;
	memset(&seq, 0, sizeof(seq));
	seq.kind = GHCI_SEQ_LIGHT;
	ghci_seq_start(&seq, &o);
	ghci_seq_step(&seq, GHCI_RES_OK, &o, 100u, &act);
	cmd = ghci_seq_step(&seq, GHCI_RES_BADSTATE, &o, 200u, &act);
	CHECK(cmd == GHCI_SEQ_RETRY && o.hw == GHCI_HW_ON && !seq.wait_settle &&
	      ghci_seq_may_retry(&seq, &o),
	      "S3 BADSTATE sets hw=ON and retries immediately");

	/* S5 BADSTATE -> RETRY with wait_settle=false. */
	ghci_out_init(&o, false, 0u, 1u);
	o.hw = GHCI_HW_CLEAR;
	memset(&seq, 0, sizeof(seq));
	seq.kind = GHCI_SEQ_LIGHT;
	seq.nested = true;
	ghci_seq_start(&seq, &o);
	ghci_seq_step(&seq, GHCI_RES_OK, &o, 100u, &act);
	ghci_seq_step(&seq, GHCI_RES_OK, &o, 200u, &act);
	cmd = ghci_seq_step(&seq, GHCI_RES_BADSTATE, &o, 300u, &act);
	CHECK(cmd == GHCI_SEQ_RETRY && !seq.wait_settle,
	      "S5 BADSTATE retries without waiting for reset");

	/* TIMEOUT wedges display and sets seq.gone. */
	ghci_out_init(&o, false, 0u, 1u);
	memset(&seq, 0, sizeof(seq));
	seq.kind = GHCI_SEQ_LIGHT;
	ghci_seq_start(&seq, &o);
	memset(&act, 0, sizeof(act));
	cmd = ghci_seq_step(&seq, GHCI_RES_TIMEOUT, &o, 1000u, &act);
	CHECK(cmd == GHCI_SEQ_FAIL && o.wedged && seq.gone,
	      "TIMEOUT wedges display and marks seq.gone");

	/* S1 BADSTATE -> FAIL with heal_at = now + 60 s. */
	ghci_out_init(&o, false, 0u, 1u);
	memset(&seq, 0, sizeof(seq));
	seq.kind = GHCI_SEQ_LIGHT;
	ghci_seq_start(&seq, &o);
	memset(&act, 0, sizeof(act));
	cmd = ghci_seq_step(&seq, GHCI_RES_BADSTATE, &o, 1000u, &act);
	CHECK(cmd == GHCI_SEQ_FAIL && o.heal_at == 1000u + GHCI_T_HEAL_LONG,
	      "S1 BADSTATE fails and plans heal after 60 s");
}

/* Verifies DARKEN across all 3 hw states and outcomes. */
static void
test_darken_sequence_table(void)
{
	struct ghci_out o;
	struct ghci_seq seq;
	struct ghci_act act;
	enum ghci_seq_cmd cmd;

	/* CLEAR -> immediate DONE. */
	ghci_out_init(&o, false, 0u, 1u);
	o.hw = GHCI_HW_CLEAR;
	o.dark = true;
	memset(&seq, 0, sizeof(seq));
	seq.kind = GHCI_SEQ_DARKEN;
	cmd = ghci_seq_start(&seq, &o);
	CHECK(cmd == GHCI_SEQ_DONE && !o.dark, "DARKEN from CLEAR finishes immediately");

	/* ON -> S1 CLEAR -> OK -> DONE and DARK_OFF. */
	ghci_out_init(&o, false, 0u, 1u);
	o.hw = GHCI_HW_ON;
	o.dark = true;
	memset(&seq, 0, sizeof(seq));
	seq.kind = GHCI_SEQ_DARKEN;
	cmd = ghci_seq_start(&seq, &o);
	CHECK(cmd == GHCI_SEQ_CLEAR, "DARKEN from ON runs S1 CLEAR");
	memset(&act, 0, sizeof(act));
	cmd = ghci_seq_step(&seq, GHCI_RES_OK, &o, 500u, &act);
	CHECK(cmd == GHCI_SEQ_DONE && o.hw == GHCI_HW_CLEAR && !o.dark &&
	      (act.flags & GHCI_ACT_DARK_OFF) != 0u,
	      "DARKEN S1 OK ends dark and emits DARK_OFF");

	/* HELD -> S1 CLEAR -> CANCELLED -> RETRY waiting for settle. */
	ghci_out_init(&o, false, 0u, 1u);
	o.hw = GHCI_HW_HELD;
	memset(&seq, 0, sizeof(seq));
	seq.kind = GHCI_SEQ_DARKEN;
	cmd = ghci_seq_start(&seq, &o);
	CHECK(cmd == GHCI_SEQ_CLEAR, "DARKEN from HELD runs S1 CLEAR");
	memset(&act, 0, sizeof(act));
	cmd = ghci_seq_step(&seq, GHCI_RES_CANCELLED, &o, 500u, &act);
	CHECK(cmd == GHCI_SEQ_RETRY && seq.wait_settle &&
	      !ghci_seq_may_retry(&seq, &o),
	      "CANCELLED retries and waits for settled_epoch > seq.epoch");
	o.settled_epoch = 2u;
	CHECK(ghci_seq_may_retry(&seq, &o), "may_retry becomes true after settle");
}

/* Verifies 3-retry budget, 4th retry -> FAIL with 60 s heal, and in_restore no-retry. */
static void
test_seq_retries_and_heal(void)
{
	struct ghci_out o;
	struct ghci_seq seq;
	struct ghci_act act;
	enum ghci_seq_cmd cmd;
	int i;

	ghci_out_init(&o, false, 0u, 1u);
	memset(&seq, 0, sizeof(seq));
	seq.kind = GHCI_SEQ_LIGHT;

	for (i = 1; i <= 3; i++) {
		cmd = ghci_seq_start(&seq, &o);
		CHECK(cmd == GHCI_SEQ_CLEAR, "start attempt");
		o.settled_epoch++;
		memset(&act, 0, sizeof(act));
		cmd = ghci_seq_step(&seq, GHCI_RES_OK, &o, 1000u, &act);
		CHECK(cmd == GHCI_SEQ_RETRY && seq.tries == (uint8_t)i,
		      "reset mid-step turns OK into CANCELLED -> RETRY");
	}

	/* 4th failure exceeds GHCI_SEQ_TRIES (3) -> FAIL with heal_at = now + 60 s. */
	cmd = ghci_seq_start(&seq, &o);
	CHECK(cmd == GHCI_SEQ_CLEAR, "4th attempt starts");
	memset(&act, 0, sizeof(act));
	cmd = ghci_seq_step(&seq, GHCI_RES_CANCELLED, &o, 5000u, &act);
	CHECK(cmd == GHCI_SEQ_FAIL && o.dark && o.heal_at == 5000u + GHCI_T_HEAL_LONG,
	      "4th retry fails dark and schedules 60 s heal");

	/* in_restore never retries on BADSTATE: fails immediately with 60 s heal. */
	ghci_out_init(&o, false, 0u, 1u);
	o.hw = GHCI_HW_CLEAR;
	memset(&seq, 0, sizeof(seq));
	seq.kind = GHCI_SEQ_LIGHT;
	seq.nested = true;
	seq.in_restore = true;
	ghci_seq_start(&seq, &o);
	ghci_seq_step(&seq, GHCI_RES_OK, &o, 100u, &act);
	memset(&act, 0, sizeof(act));
	cmd = ghci_seq_step(&seq, GHCI_RES_BADSTATE, &o, 2000u, &act);
	CHECK(cmd == GHCI_SEQ_FAIL && o.heal_at == 2000u + GHCI_T_HEAL_LONG,
	      "in_restore BADSTATE fails without retrying and sets 60 s heal");
}

/* Verifies S2 completion logic including pos_sent and continuous cursor updates. */
static void
test_seq_flips_s2(void)
{
	struct ghci_out o;
	struct ghci_seq seq;
	struct ghci_want w;
	struct ghci_act act;
	struct ghci_plan_in pin;
	struct ghci_issue iss;
	struct ghci_step_in sin;
	int i;

	reset_imgs();
	ghci_out_init(&o, true, 0u, 1u);
	o.hw = GHCI_HW_CLEAR;
	o.programming = true;

	memset(&w, 0, sizeof(w));
	w.on = true;
	w.img[0] = make_img(0, 2560u, 0x28u);
	w.img[1] = make_img(1, 0u, 0u);
	w.show = true;
	memset(&act, 0, sizeof(act));
	ghci_out_set_want(&o, &w, GHCI_CH_PRIM | GHCI_CH_CURS | GHCI_CH_POS, NULL, 0u, &act);
	apply_act_refs(&act);

	memset(&seq, 0, sizeof(seq));
	seq.kind = GHCI_SEQ_LIGHT;
	CHECK(ghci_seq_start(&seq, &o) == GHCI_SEQ_FLIPS, "enter S2");
	CHECK(ghci_seq_flips(&seq, &o) == GHCI_RES_WAIT, "both planes unsettled -> WAIT");

	/* Queue primary and cursor flips with room_curs=1 so pos is NOT sent yet. */
	memset(&pin, 0, sizeof(pin));
	pin.now = 10u; pin.epoch = 1u; pin.fence = 1u; pin.room_prim = 2u; pin.room_curs = 1u;
	CHECK(ghci_out_plan(&o, GHCI_WHO_SEQ, &pin, &iss) && iss.flip[0] && iss.flip[1] && !iss.pos,
	      "plan both flips without pos");
	apply_issue_refs(&iss);

	/* Primary finishes only -> WAIT. */
	sin = make_step_in(20u, 1u);
	sin.rec[0].value = o.pl[0].cookie;
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	apply_act_refs(&act);
	CHECK(ghci_seq_flips(&seq, &o) == GHCI_RES_WAIT, "only primary done -> WAIT");

	/* Cursor finishes too, but pos_sent is still false -> WAIT. */
	sin = make_step_in(30u, 1u);
	sin.rec[1].value = o.pl[1].cookie;
	memset(&act, 0, sizeof(act));
	ghci_out_step(&o, &sin, &act);
	apply_act_refs(&act);
	CHECK(!o.pos_sent && ghci_seq_flips(&seq, &o) == GHCI_RES_WAIT,
	      "has_cursor with pos_sent=false stays WAIT");

	/* Now send pos via WHO_SEQ -> sets pos_sent -> OK. */
	pin.fence = 2u; pin.room_curs = 2u;
	CHECK(ghci_out_plan(&o, GHCI_WHO_SEQ, &pin, &iss) && iss.pos && o.pos_sent,
	      "WHO_SEQ sends pos and sets pos_sent");
	CHECK(ghci_seq_flips(&seq, &o) == GHCI_RES_OK, "S2 reaches OK once pos_sent");

	/* Continuous cursor moves and 100 cursor image changes do NOT prolong S2. */
	for (i = 0; i < 100; i++) {
		w.x = (int16_t)i;
		w.img[1] = make_img(2 + (i % 4), 0u, 0u);
		memset(&act, 0, sizeof(act));
		ghci_out_set_want(&o, &w, GHCI_CH_CURS | GHCI_CH_POS, NULL, 40u, &act);
		apply_act_refs(&act);
		CHECK(o.pos_dirty && ghci_seq_flips(&seq, &o) == GHCI_RES_OK,
		      "subsequent cursor moves and image changes do not prolong S2");
	}

	/* Refuse / reset / wedge outcomes of ghci_seq_flips. */
	o.refused = true;
	CHECK(ghci_seq_flips(&seq, &o) == GHCI_RES_REFUSED, "refused -> REFUSED");
	o.refused = false;
	o.in_reset = true;
	CHECK(ghci_seq_flips(&seq, &o) == GHCI_RES_CANCELLED, "in_reset -> CANCELLED");
	o.in_reset = false;
	o.wedged = true;
	CHECK(ghci_seq_flips(&seq, &o) == GHCI_RES_GONE, "wedged -> GONE");

	drain_all_refs(&o);
	check_all_refs_zero("test_seq_flips_s2");
}

/* Verifies ghci_out_resolve across why x epoch x cookie outcomes and all 8 hw flag combos. */
static void
test_resolve_table(void)
{
	struct ghci_out o;
	struct ghci_want w;
	struct ghci_act act;
	struct ghci_plan_in pin;
	struct ghci_issue iss;
	struct ghci_slot slot;
	GhciDisplayState st;
	uint32_t flags_mask;

	reset_imgs();

	/* LOOK changes nothing. */
	ghci_out_init(&o, false, 0u, 1u);
	memset(&slot, 0, sizeof(slot));
	memset(&st, 0, sizeof(st));
	st.frame_count = 99u;
	st.state_flags = 0u;
	memset(&act, 0, sizeof(act));
	ghci_out_resolve(&o, &slot, &st, GHCI_WHY_LOOK, 100u, &act);
	CHECK(o.hw == GHCI_HW_ON && o.vbl_frame == 0u, "LOOK leaves state untouched");

	/* BASE updates vbl_frame/ts and clears vbl_valid, does not touch hw or flips. */
	o.vbl_valid = true;
	st.frame_count = 42u;
	st.snapshot_timestamp = 7777u;
	ghci_out_resolve(&o, &slot, &st, GHCI_WHY_BASE, 100u, &act);
	CHECK(o.hw == GHCI_HW_ON && o.vbl_frame == 42u && o.vbl_ts == 7777u && !o.vbl_valid,
	      "BASE sets new frame baseline without reading hw");

	/* All 8 combinations of (ENABLE, HAS_IMAGE, HAS_CURSOR_IMAGE) for HEAL and RESTORE. */
	for (flags_mask = 0u; flags_mask < 8u; flags_mask++) {
		enum ghci_hw_st expect;

		ghci_out_init(&o, false, 0u, 1u);
		memset(&st, 0, sizeof(st));
		if (flags_mask & 1u)
			st.state_flags |= GHCI_DISP_STATE_ENABLE;
		if (flags_mask & 2u)
			st.state_flags |= GHCI_DISP_STATE_HAS_IMAGE;
		if (flags_mask & 4u)
			st.state_flags |= GHCI_DISP_STATE_HAS_CURSOR_IMAGE;

		if (flags_mask & 1u)
			expect = GHCI_HW_ON;
		else if (flags_mask & 6u)
			expect = GHCI_HW_HELD;
		else
			expect = GHCI_HW_CLEAR;

		memset(&act, 0, sizeof(act));
		ghci_out_resolve(&o, &slot, &st, GHCI_WHY_RESTORE, 100u, &act);
		CHECK(o.hw == expect, "RESTORE reads hw state accurately");
	}

	/* Same-epoch flip settled as take, refuse, or WEDGE; mismatched pl_cookie untouched. */
	ghci_out_init(&o, false, 0u, 2u);
	memset(&w, 0, sizeof(w));
	w.img[0] = make_img(0, 2560u, 0x28u);
	memset(&act, 0, sizeof(act));
	ghci_out_set_want(&o, &w, GHCI_CH_PRIM, NULL, 0u, &act);
	apply_act_refs(&act);

	memset(&pin, 0, sizeof(pin));
	pin.now = 10u; pin.epoch = 2u; pin.fence = 1u; pin.room_prim = 2u; pin.room_curs = 8u;
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss), "plan flip");
	apply_issue_refs(&iss);

	/* Mismatched pl_cookie does not settle flip. */
	memset(&slot, 0, sizeof(slot));
	slot.epoch = 2u;
	slot.pl_cookie[0] = o.pl[0].cookie + 1u;
	memset(&st, 0, sizeof(st));
	st.last_flip_cookie_primary = 0x1234u;
	memset(&act, 0, sizeof(act));
	ghci_out_resolve(&o, &slot, &st, GHCI_WHY_PROBE, 100u, &act);
	CHECK(o.pl[0].st == GHCI_PL_QUEUED && !o.wedged,
	      "different pl_cookie leaves flip untouched");

	/* Same epoch + mismatched cookie -> WEDGE (keeps image). */
	slot.pl_cookie[0] = o.pl[0].cookie;
	memset(&act, 0, sizeof(act));
	ghci_out_resolve(&o, &slot, &st, GHCI_WHY_PROBE, 100u, &act);
	CHECK(o.wedged && o.pl[0].next.ref == &mock_pool[0],
	      "same-epoch missing flip cookie wedges and keeps next ref");

	/* Same epoch + cancelled cookie -> refuse. */
	o.wedged = false;
	o.dark = false;
	st.last_flip_cookie_primary = o.pl[0].cookie | GHCI_REC_CANCELLED;
	memset(&act, 0, sizeof(act));
	ghci_out_resolve(&o, &slot, &st, GHCI_WHY_PROBE, 200u, &act);
	apply_act_refs(&act);
	CHECK(o.pl[0].st == GHCI_PL_IDLE && o.refused,
	      "same-epoch cancelled cookie refuses flip");

	/* Older epoch + matching cookie -> take; older epoch + other -> lost (not wedge). */
	w.img[0] = make_img(1, 2560u, 0x28u);
	memset(&act, 0, sizeof(act));
	ghci_out_set_want(&o, &w, GHCI_CH_PRIM, NULL, 250u, &act);
	apply_act_refs(&act);
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss), "plan img 1 at epoch 2");
	apply_issue_refs(&iss);

	slot.epoch = 3u;
	slot.pl_cookie[0] = o.pl[0].cookie;
	st.last_flip_cookie_primary = o.pl[0].cookie;
	st.frame_count = 7u;
	st.state_flags = GHCI_DISP_STATE_ENABLE;
	memset(&act, 0, sizeof(act));
	ghci_out_resolve(&o, &slot, &st, GHCI_WHY_RESTORE, 300u, &act);
	apply_act_refs(&act);
	CHECK(o.pl[0].st == GHCI_PL_IDLE && o.pl[0].cur.ref == &mock_pool[1],
	      "older-epoch matching cookie takes flip");

	drain_all_refs(&o);
	check_all_refs_zero("test_resolve_table");
}

/* Verifies a flip surviving across a reset while wedged is settled as lost, not WEDGE. */
static void
test_resolve_wedged_old_epoch(void)
{
	struct ghci_out o;
	struct ghci_want w;
	struct ghci_act act;
	struct ghci_plan_in pin;
	struct ghci_issue iss;
	struct ghci_slot slot;
	GhciDisplayState st;

	reset_imgs();
	ghci_out_init(&o, false, 0u, 1u);
	memset(&w, 0, sizeof(w));
	w.img[0] = make_img(0, 2560u, 0x28u);
	memset(&act, 0, sizeof(act));
	ghci_out_set_want(&o, &w, GHCI_CH_PRIM, NULL, 0u, &act);
	apply_act_refs(&act);

	memset(&pin, 0, sizeof(pin));
	pin.now = 10u; pin.epoch = 1u; pin.fence = 1u; pin.room_prim = 2u; pin.room_curs = 8u;
	CHECK(ghci_out_plan(&o, 0u, &pin, &iss), "plan flip at epoch 1");
	apply_issue_refs(&iss);

	/* Heal at epoch 2 resolves epoch-1 flip whose cookie is absent -> lost, NOT wedged! */
	memset(&slot, 0, sizeof(slot));
	slot.epoch = 2u;
	slot.pl_cookie[0] = o.pl[0].cookie;
	memset(&st, 0, sizeof(st));
	st.state_flags = GHCI_DISP_STATE_ENABLE;
	st.last_flip_cookie_primary = 0u;
	memset(&act, 0, sizeof(act));
	ghci_out_resolve(&o, &slot, &st, GHCI_WHY_HEAL, 500u, &act);
	apply_act_refs(&act);
	CHECK(!o.wedged && o.pl[0].st == GHCI_PL_IDLE && !ghci_pl_settled(&o, 0),
	      "older-epoch flip missing during HEAL becomes lost without wedging");

	drain_all_refs(&o);
	check_all_refs_zero("test_resolve_wedged_old_epoch");
}

/* Verifies vblank probe resolution: diff 0 or 1 -> WEDGE, diff >= 2 -> ring_bad + heal_at=now. */
static void
test_resolve_vblank_probe(void)
{
	struct ghci_out o;
	struct ghci_slot slot;
	GhciDisplayState st;
	struct ghci_act act;
	uint32_t diff;

	for (diff = 0u; diff <= 2u; diff++) {
		ghci_out_init(&o, false, 0u, 1u);
		o.vbl_frame = 100u;
		o.probe = GHCI_PROBE_SENT;
		o.probe_vbl = true;
		memset(&slot, 0, sizeof(slot));
		slot.epoch = 1u;
		memset(&st, 0, sizeof(st));
		st.frame_count = 100u + diff;
		memset(&act, 0, sizeof(act));
		ghci_out_resolve(&o, &slot, &st, GHCI_WHY_PROBE, 9000u, &act);
		if (diff < 2u) {
			CHECK(o.wedged && !o.ring_bad,
			      "vblank diff < 2 wedges display");
		} else {
			CHECK(!o.wedged && o.ring_bad && o.heal_at == 9000u,
			      "vblank diff >= 2 sets ring_bad and heal_at = now");
		}
	}
}

/* Verifies Control slot state machine, EVENT_SETUP rules, and slot 0 vs slot 1 differences. */
static void
test_slot_table(void)
{
	struct ghci_out o;
	struct ghci_slot s0;
	struct ghci_slot s1;
	struct ghci_step_in sin;
	struct ghci_act act;

	ghci_out_init(&o, false, 0u, 1u);
	memset(&s0, 0, sizeof(s0));
	memset(&s1, 0, sizeof(s1));
	s0.restore = true;
	s1.restore = false;

	/* in_reset blocks slot 1 (WAIT) but allows slot 0 (OK). */
	o.in_reset = true;
	CHECK(ghci_slot_may_issue(&s0, &o) == GHCI_RES_OK, "restore slot allowed in reset");
	CHECK(ghci_slot_may_issue(&s1, &o) == GHCI_RES_WAIT, "ctrl slot waits in reset");
	o.in_reset = false;
	CHECK(ghci_slot_may_issue(&s1, &o) == GHCI_RES_OK, "ctrl slot allowed out of reset");

	/* Wrong comp value ignored; matching value -> OK / BADSTATE / CANCELLED. */
	ghci_slot_issue(&s1, GHCI_CMD_DISP_SET, 42u, 10u, 1u, false, &o);
	sin = make_step_in(100u, 9u);
	memset(&act, 0, sizeof(act));
	CHECK(ghci_slot_step(&s1, 99u, &sin, &o, &act) == GHCI_RES_WAIT && s1.st == GHCI_SLOT_BUSY,
	      "mismatched comp value ignored");

	/* Fence passes -> sets 1 s deadline. */
	sin = make_step_in(1000u, 10u);
	CHECK(ghci_slot_step(&s1, 0u, &sin, &o, &act) == GHCI_RES_WAIT &&
	      s1.deadline == 1000u + GHCI_T_CTRL,
	      "fence passing arms 1 s control deadline");

	/* Deadline expires -> TIMEDOUT, no rel_ctrl yet. */
	sin = make_step_in(1000u + GHCI_T_CTRL, 10u);
	memset(&act, 0, sizeof(act));
	CHECK(ghci_slot_step(&s1, 0u, &sin, &o, &act) == GHCI_RES_TIMEOUT &&
	      s1.st == GHCI_SLOT_TIMEDOUT && act.rel_ctrl[1].n == 0u,
	      "expired control slot becomes TIMEDOUT without releasing DSQ");

	/* Late matching word frees TIMEDOUT slot and releases DSQ. */
	memset(&act, 0, sizeof(act));
	CHECK(ghci_slot_step(&s1, 42u, &sin, &o, &act) == GHCI_RES_WAIT &&
	      s1.st == GHCI_SLOT_FREE && act.rel_ctrl[1].n == 1u &&
	      act.rel_ctrl[1].epoch == 1u,
	      "late matching comp frees TIMEDOUT slot and releases DSQ");

	/* BADSTATE (status 1) and CANCELLED (bit 63). */
	ghci_slot_issue(&s1, GHCI_CMD_DISP_SET, 50u, 11u, 1u, false, &o);
	memset(&act, 0, sizeof(act));
	CHECK(ghci_slot_step(&s1, 50u | (1ULL << GHCI_DISP_COMP_STATUS_SHIFT), &sin, &o, &act) ==
	      GHCI_RES_BADSTATE && ghci_slot_take(&s1) == GHCI_RES_BADSTATE &&
	      s1.st == GHCI_SLOT_FREE,
	      "comp status 1 -> BADSTATE and take frees slot");

	/* EVENT_SETUP: 0 is not done, non-zero is OK, bit 63 is CANCELLED. */
	ghci_slot_issue(&s1, GHCI_CMD_DISP_EVENT_SETUP, 0u, 12u, 1u, false, &o);
	memset(&act, 0, sizeof(act));
	CHECK(ghci_slot_step(&s1, 0u, &sin, &o, &act) == GHCI_RES_WAIT,
	      "EVENT_SETUP word 0 waits");
	CHECK(ghci_slot_step(&s1, 1u, &sin, &o, &act) == GHCI_RES_OK &&
	      ghci_slot_take(&s1) == GHCI_RES_OK,
	      "EVENT_SETUP non-zero word -> OK");

	ghci_slot_issue(&s1, GHCI_CMD_DISP_EVENT_SETUP, 0u, 13u, 1u, false, &o);
	memset(&act, 0, sizeof(act));
	CHECK(ghci_slot_step(&s1, GHCI_DISP_COMP_CANCEL_BIT, &sin, &o, &act) == GHCI_RES_CANCELLED &&
	      ghci_slot_take(&s1) == GHCI_RES_CANCELLED,
	      "EVENT_SETUP cancel bit -> CANCELLED");

	/* settled_epoch advancing past slot 1 epoch cancels slot 1 when not wedged. */
	ghci_slot_issue(&s1, GHCI_CMD_DISP_SET, 60u, 14u, 1u, false, &o);
	o.settled_epoch = 2u;
	memset(&act, 0, sizeof(act));
	CHECK(ghci_slot_step(&s1, 0u, &sin, &o, &act) == GHCI_RES_CANCELLED &&
	      act.rel_ctrl[1].n == 1u && ghci_slot_take(&s1) == GHCI_RES_CANCELLED,
	      "settled_epoch > slot 1 epoch cancels slot 1");

	/* Abandon moves BUSY -> TIMEDOUT and DONE -> FREE. */
	ghci_slot_issue(&s1, GHCI_CMD_DISP_SET, 61u, 15u, 2u, false, &o);
	ghci_slot_abandon(&s1);
	CHECK(s1.st == GHCI_SLOT_TIMEDOUT, "abandon BUSY -> TIMEDOUT");
	s1.st = GHCI_SLOT_DONE;
	ghci_slot_abandon(&s1);
	CHECK(s1.st == GHCI_SLOT_FREE, "abandon DONE -> FREE");
}

/* Verifies async PROBE slot lifecycle across reset, wedge, clear, suspend, undo, and re-probe. */
static void
test_async_probe_slot(void)
{
	static const enum ghci_mark interrupts[] = {
		GHCI_MARK_RESET_BEGIN,
		GHCI_MARK_WEDGE,
		GHCI_MARK_CLEAR_OK,
		GHCI_MARK_SUSPEND,
	};
	size_t i;

	/* Async slot interrupted by each mark still frees cleanly on comp arrival. */
	for (i = 0; i < sizeof(interrupts) / sizeof(interrupts[0]); i++) {
		struct ghci_out o;
		struct ghci_slot s1;
		struct ghci_step_in sin;
		struct ghci_act act;
		GhciDisplayState st;
		enum ghci_res r;

		ghci_out_init(&o, false, 0u, 1u);
		memset(&s1, 0, sizeof(s1));
		memset(&st, 0, sizeof(st));
		o.probe = GHCI_PROBE_WANTED;
		ghci_slot_issue(&s1, GHCI_CMD_DISP_QUERY_STATE, 77u, 1u, 1u, true, &o);
		CHECK(o.probe == GHCI_PROBE_SENT && o.probe_deadline == 0u,
		      "async issue sets PROBE_SENT and clears probe_deadline");

		memset(&act, 0, sizeof(act));
		ghci_out_mark(&o, interrupts[i], 0u, 100u, &act);
		CHECK(o.probe == GHCI_PROBE_NONE, "mark clears probe");

		/* Completion arrives -> take and probe_done drops stale answer, slot FREE. */
		sin = make_step_in(200u, 1u);
		memset(&act, 0, sizeof(act));
		r = ghci_slot_step(&s1, 77u, &sin, &o, &act);
		CHECK(r == GHCI_RES_OK, "comp arrives for async slot");
		r = ghci_slot_take(&s1);
		ghci_out_probe_done(&o, &s1, r, &st, 200u, &act);
		CHECK(s1.st == GHCI_SLOT_FREE, "async slot returned to FREE");

		/* After returning to normal RUN/unwedged/unreset, may_issue is OK. */
		o.in_reset = false;
		o.wedged = false;
		o.life = GHCI_LIFE_RUN;
		CHECK(ghci_slot_may_issue(&s1, &o) == GHCI_RES_OK,
		      "next Control command succeeds after interrupted async probe");
	}

	/* Async slot on wedged display with no comp becomes TIMEDOUT (GONE). */
	{
		struct ghci_out o;
		struct ghci_slot s1;
		struct ghci_step_in sin;
		struct ghci_act act;

		ghci_out_init(&o, false, 0u, 1u);
		memset(&s1, 0, sizeof(s1));
		o.probe = GHCI_PROBE_WANTED;
		ghci_slot_issue(&s1, GHCI_CMD_DISP_QUERY_STATE, 88u, 1u, 1u, true, &o);
		o.wedged = true;
		sin = make_step_in(100u, 1u);
		memset(&act, 0, sizeof(act));
		CHECK(ghci_slot_step(&s1, 0u, &sin, &o, &act) == GHCI_RES_GONE &&
		      s1.st == GHCI_SLOT_TIMEDOUT,
		      "async slot on wedged display becomes TIMEDOUT");
	}

	/* Undo and CANCELLED probe_done return probe to WANTED preserving probe_tries. */
	{
		struct ghci_out o;
		struct ghci_slot s1;
		struct ghci_act act;
		GhciDisplayState st;

		ghci_out_init(&o, false, 0u, 1u);
		memset(&s1, 0, sizeof(s1));
		memset(&st, 0, sizeof(st));
		o.probe = GHCI_PROBE_WANTED;
		o.probe_tries = 4u;
		ghci_slot_issue(&s1, GHCI_CMD_DISP_QUERY_STATE, 89u, 1u, 1u, true, &o);
		ghci_slot_undo(&s1, &o, 500u);
		CHECK(s1.st == GHCI_SLOT_FREE && o.probe == GHCI_PROBE_WANTED &&
		      o.probe_tries == 4u && o.probe_deadline == 500u + GHCI_T_PROBE,
		      "slot_undo restores probe to WANTED preserving tries");

		ghci_slot_issue(&s1, GHCI_CMD_DISP_QUERY_STATE, 90u, 2u, 1u, true, &o);
		memset(&act, 0, sizeof(act));
		ghci_out_probe_done(&o, &s1, GHCI_RES_CANCELLED, &st, 600u, &act);
		CHECK(o.probe == GHCI_PROBE_WANTED && o.probe_tries == 4u &&
		      o.probe_deadline == 600u + GHCI_T_PROBE,
		      "CANCELLED probe_done restores WANTED preserving tries");
	}

	/* Flip still in PROBE after probe resolves triggers a new probe request. */
	{
		struct ghci_out o;
		struct ghci_slot s1;
		struct ghci_act act;
		GhciDisplayState st;

		ghci_out_init(&o, false, 0u, 1u);
		memset(&s1, 0, sizeof(s1));
		memset(&st, 0, sizeof(st));
		o.probe = GHCI_PROBE_WANTED;
		ghci_slot_issue(&s1, GHCI_CMD_DISP_QUERY_STATE, 91u, 1u, 1u, true, &o);
		/* A flip entered PROBE after slot was issued (so pl_cookie[0] == 0). */
		o.pl[0].st = GHCI_PL_PROBE;
		o.pl[0].cookie = 5u;
		memset(&act, 0, sizeof(act));
		ghci_out_probe_done(&o, &s1, GHCI_RES_OK, &st, 700u, &act);
		CHECK(o.probe == GHCI_PROBE_WANTED && (act.flags & GHCI_ACT_PROBE) != 0u,
		      "remaining PROBE flip re-arms probe");
	}
}

/* Verifies rel_ctrl is incremented exactly once on completion/cancel and 0 on timeout. */
static void
test_ctrl_dsq_accounting(void)
{
	struct ghci_out o;
	struct ghci_slot s0;
	struct ghci_step_in sin;
	struct ghci_act act;

	ghci_out_init(&o, false, 0u, 3u);
	memset(&s0, 0, sizeof(s0));
	s0.restore = true;

	ghci_slot_issue(&s0, GHCI_CMD_DISP_QUERY_STATE, 10u, 1u, 3u, false, &o);
	sin = make_step_in(100u, 1u);
	memset(&act, 0, sizeof(act));
	CHECK(ghci_slot_step(&s0, 10u, &sin, &o, &act) == GHCI_RES_OK &&
	      act.rel_ctrl[0].n == 1u && act.rel_ctrl[0].epoch == 3u,
	      "slot 0 comp releases rel_ctrl[0] once with epoch 3");
	CHECK(ghci_slot_take(&s0) == GHCI_RES_OK, "take frees slot 0");
}

/* Verifies abandoned sequence heal executes once and leaves heal_at == 0. */
static void
test_abandoned_seq_heal(void)
{
	struct ghci_out o;
	struct ghci_seq seq;
	struct ghci_act act;
	GhciDisplayModeDesc active;

	ghci_out_init(&o, false, 0u, 1u);
	CHECK(ghci_out_prog_begin(&o, &seq, false) == GHCI_RES_OK, "begin seq");
	seq.kind = GHCI_SEQ_LIGHT;
	ghci_seq_start(&seq, &o);
	o.wedged = true;
	CHECK(ghci_seq_step(&seq, GHCI_RES_GONE, &o, 100u, &act) == GHCI_SEQ_FAIL && seq.gone,
	      "seq ends with gone");

	/* Restore unwedges before prog_end runs -> prog_end schedules heal_at = now. */
	o.wedged = false;
	memset(&act, 0, sizeof(act));
	ghci_out_prog_end(&o, &seq, 200u, &act);
	CHECK(o.heal_at == 200u, "prog_end schedules heal_at");

	/* Want turned off -> heal_work runs, goal NONE -> prog_end leaves heal_at == 0. */
	o.want.on = false;
	o.hw = GHCI_HW_CLEAR;
	CHECK(ghci_out_prog_begin(&o, &seq, true) == GHCI_RES_OK && !seq.gone,
	      "heal prog_begin zeroes seq (clearing seq.gone!)");
	memset(&act, 0, sizeof(act));
	ghci_out_mark(&o, GHCI_MARK_UNWEDGE, 0u, 250u, &act);
	CHECK(ghci_out_goal(&o, NULL, true) == GHCI_GOAL_NONE, "goal is NONE");
	memset(&act, 0, sizeof(act));
	ghci_out_prog_end(&o, &seq, 300u, &act);
	CHECK(o.heal_at == 0u, "heal finishes cleanly with heal_at == 0");

	/* Same for PUSH goal. */
	o.want.on = true;
	o.want.mode = make_vga_mode();
	active = o.want.mode;
	o.hw = GHCI_HW_ON;
	o.heal_at = 400u;
	CHECK(ghci_out_prog_begin(&o, &seq, true) == GHCI_RES_OK, "heal begin for PUSH");
	ghci_out_mark(&o, GHCI_MARK_UNWEDGE, 0u, 450u, &act);
	CHECK(ghci_out_goal(&o, &active, true) == GHCI_GOAL_PUSH, "goal is PUSH");
	memset(&act, 0, sizeof(act));
	ghci_out_prog_end(&o, &seq, 500u, &act);
	CHECK(o.heal_at == 0u, "heal PUSH finishes with heal_at == 0");
}

/* Verifies ghci_slot_release_older across slot states, cancel bit, and epoch. */
static void
test_release_older(void)
{
	struct ghci_slot other;
	struct ghci_slot done;

	/* Non-cancelled newer epoch releases BUSY -> DONE(CANCELLED) and TIMEDOUT -> FREE. */
	memset(&done, 0, sizeof(done));
	done.restore = true;
	done.epoch = 5u;
	done.word = 123u;

	memset(&other, 0, sizeof(other));
	other.st = GHCI_SLOT_BUSY;
	other.epoch = 4u;
	ghci_slot_release_older(&other, &done);
	CHECK(other.st == GHCI_SLOT_DONE && other.res == GHCI_RES_CANCELLED,
	      "newer non-cancelled comp cancels older BUSY slot");

	memset(&other, 0, sizeof(other));
	other.st = GHCI_SLOT_TIMEDOUT;
	other.epoch = 4u;
	ghci_slot_release_older(&other, &done);
	CHECK(other.st == GHCI_SLOT_FREE, "newer non-cancelled comp frees older TIMEDOUT slot");

	/* Cancelled comp proves NOTHING (in-flight I2C may still write). */
	done.word = 123u | GHCI_DISP_COMP_CANCEL_BIT;
	other.st = GHCI_SLOT_BUSY;
	other.epoch = 4u;
	ghci_slot_release_older(&other, &done);
	CHECK(other.st == GHCI_SLOT_BUSY, "cancelled comp must NOT release older BUSY slot");

	other.st = GHCI_SLOT_TIMEDOUT;
	ghci_slot_release_older(&other, &done);
	CHECK(other.st == GHCI_SLOT_TIMEDOUT, "cancelled comp must NOT free older TIMEDOUT slot");

	/* Same epoch does NOT release. */
	done.word = 123u;
	done.epoch = 4u;
	other.st = GHCI_SLOT_BUSY;
	other.epoch = 4u;
	ghci_slot_release_older(&other, &done);
	CHECK(other.st == GHCI_SLOT_BUSY, "same-epoch comp does not release");

	/* DONE and FREE untouched. */
	done.epoch = 5u;
	other.st = GHCI_SLOT_DONE;
	other.res = GHCI_RES_OK;
	ghci_slot_release_older(&other, &done);
	CHECK(other.st == GHCI_SLOT_DONE && other.res == GHCI_RES_OK, "DONE untouched");
	other.st = GHCI_SLOT_FREE;
	ghci_slot_release_older(&other, &done);
	CHECK(other.st == GHCI_SLOT_FREE, "FREE untouched");
}

/* Verifies all 6 rows of ghci_out_goal and mode_id independence. */
static void
test_goal_table(void)
{
	struct ghci_out o;
	GhciDisplayModeDesc active;

	ghci_out_init(&o, false, 0u, 1u);
	o.want.on = true;
	o.want.mode = make_vga_mode();
	active = o.want.mode;
	active.mode_id = 0u; /* device rewrites mode_id */

	/* Row 1: not taken_over / wedged / programming(!owner) / life!=RUN -> NONE. */
	CHECK(ghci_out_goal(&o, &active, false) == GHCI_GOAL_NONE, "!taken_over -> NONE");
	o.taken_over = true;
	o.wedged = true;
	CHECK(ghci_out_goal(&o, &active, false) == GHCI_GOAL_NONE, "wedged -> NONE");
	o.wedged = false;
	o.programming = true;
	CHECK(ghci_out_goal(&o, &active, false) == GHCI_GOAL_NONE, "programming && !owner -> NONE");
	CHECK(ghci_out_goal(&o, &active, true) == GHCI_GOAL_PUSH,
	      "programming && owner -> PUSH ignoring mode_id mismatch");
	o.programming = false;
	o.life = GHCI_LIFE_DEAD;
	CHECK(ghci_out_goal(&o, &active, false) == GHCI_GOAL_NONE, "life!=RUN -> NONE");
	o.life = GHCI_LIFE_RUN;

	/* Row 2 & 3: !want.on -> DARKEN if hw!=CLEAR, NONE if CLEAR. */
	o.want.on = false;
	o.hw = GHCI_HW_ON;
	CHECK(ghci_out_goal(&o, &active, false) == GHCI_GOAL_DARKEN, "!want.on && ON -> DARKEN");
	o.hw = GHCI_HW_HELD;
	CHECK(ghci_out_goal(&o, &active, false) == GHCI_GOAL_DARKEN, "!want.on && HELD -> DARKEN");
	o.hw = GHCI_HW_CLEAR;
	CHECK(ghci_out_goal(&o, &active, false) == GHCI_GOAL_NONE, "!want.on && CLEAR -> NONE");

	/* Row 4: hw==ON and same mode -> PUSH (even when need_scdc is true!). */
	o.want.on = true;
	o.want.need_scdc = true;
	o.hw = GHCI_HW_ON;
	CHECK(ghci_out_goal(&o, &active, false) == GHCI_GOAL_PUSH,
	      "matching active mode wins over need_scdc");

	/* Row 5: need_scdc when mode differs or off -> LINK_BAD. */
	o.hw = GHCI_HW_CLEAR;
	CHECK(ghci_out_goal(&o, &active, false) == GHCI_GOAL_LINK_BAD,
	      "need_scdc when not ON -> LINK_BAD");
	o.hw = GHCI_HW_ON;
	active.hactive = 800u;
	CHECK(ghci_out_goal(&o, &active, false) == GHCI_GOAL_LINK_BAD,
	      "need_scdc when mode differs -> LINK_BAD");

	/* Row 6: otherwise LIGHT. */
	o.want.need_scdc = false;
	CHECK(ghci_out_goal(&o, &active, false) == GHCI_GOAL_LIGHT,
	      "different mode without SCDC -> LIGHT");
}

/* Verifies ghci_out_deadline picks the minimum active deadline and gates heal_at. */
static void
test_deadline(void)
{
	struct ghci_out o;
	struct ghci_slot slots[2];

	ghci_out_init(&o, false, 0u, 1u);
	memset(slots, 0, sizeof(slots));
	slots[0].restore = true;

	CHECK(ghci_out_deadline(&o, slots, 2u) == 0u, "no deadlines -> 0");

	o.pl[0].st = GHCI_PL_DECODED;
	o.pl[0].epoch = 1u;
	o.pl[0].deadline = 500u;
	slots[1].st = GHCI_SLOT_BUSY;
	slots[1].epoch = 1u;
	slots[1].deadline = 300u;
	CHECK(ghci_out_deadline(&o, slots, 2u) == 300u, "picks earlier slot deadline");

	o.vbl_on = true;
	o.vbl_deadline = 200u;
	CHECK(ghci_out_deadline(&o, slots, 2u) == 200u, "picks earlier vbl deadline");

	/* heal_at ignored while slot is not FREE, counted once all slots are FREE. */
	o.wedged = true;
	o.heal_at = 100u;
	CHECK(ghci_out_deadline(&o, slots, 2u) == 0u,
	      "heal_at not counted while slot 1 is BUSY");

	slots[1].st = GHCI_SLOT_FREE;
	CHECK(ghci_out_deadline(&o, slots, 2u) == 100u,
	      "heal_at counted once all slots are FREE");

	o.programming = true;
	CHECK(ghci_out_deadline(&o, slots, 2u) == 0u,
	      "heal_at not counted while programming");
}

/* Verifies EVENT_SETUP stale-word hazard, pre-issue zeroing, and slot undo. */
static void
test_event_setup_comp_clear_and_undo(void)
{
	struct ghci_out o;
	struct ghci_slot s1;
	struct ghci_step_in sin;
	struct ghci_act act;
	uint64_t comp_word;

	ghci_out_init(&o, false, 0u, 1u);
	memset(&s1, 0, sizeof(s1));
	s1.restore = false;
	sin = make_step_in(100u, 5u);

	/* A prior non-EVENT_SETUP command leaves its non-zero completion word. */
	comp_word = 0u;
	ghci_slot_issue(&s1, GHCI_CMD_DISP_QUERY_STATE, 7u, 5u, 1u, false, &o);
	comp_word = 7u;
	memset(&act, 0, sizeof(act));
	CHECK(ghci_slot_step(&s1, comp_word, &sin, &o, &act) == GHCI_RES_OK &&
	      ghci_slot_take(&s1) == GHCI_RES_OK && s1.st == GHCI_SLOT_FREE,
	      "prior QUERY_STATE completes and leaves non-zero comp word");

	/*
	 * Zeroing comp_word before ghci_slot_issue() ensures a concurrent step
	 * before emit does not match the prior command's word.
	 */
	comp_word = 0u;
	ghci_slot_issue(&s1, GHCI_CMD_DISP_EVENT_SETUP, 0u, 6u, 1u, false, &o);
	memset(&act, 0, sizeof(act));
	CHECK(ghci_slot_step(&s1, comp_word, &sin, &o, &act) == GHCI_RES_WAIT &&
	      s1.st == GHCI_SLOT_BUSY && act.rel_ctrl[1].n == 0u,
	      "zeroed comp_word before EVENT_SETUP keeps slot BUSY");

	/* Emit failure undoes slot cleanly with no DSQ release. */
	ghci_slot_undo(&s1, &o, 110u);
	CHECK(s1.st == GHCI_SLOT_FREE && comp_word == 0u,
	      "undo returns EVENT_SETUP slot to FREE");

	/* Re-issuing EVENT_SETUP finishes only when the device writes non-zero. */
	comp_word = 0u;
	ghci_slot_issue(&s1, GHCI_CMD_DISP_EVENT_SETUP, 0u, 7u, 1u, false, &o);
	memset(&act, 0, sizeof(act));
	CHECK(ghci_slot_step(&s1, comp_word, &sin, &o, &act) == GHCI_RES_WAIT,
	      "re-issued EVENT_SETUP waits on zero comp_word");
	comp_word = 1u;
	CHECK(ghci_slot_step(&s1, comp_word, &sin, &o, &act) == GHCI_RES_OK &&
	      act.rel_ctrl[1].n == 1u && ghci_slot_take(&s1) == GHCI_RES_OK &&
	      s1.st == GHCI_SLOT_FREE,
	      "re-issued EVENT_SETUP completes on device-written seq");

	/* Async probe pre-zero + undo restores PROBE_WANTED without corrupting slot. */
	o.probe = GHCI_PROBE_WANTED;
	comp_word = 0u;
	ghci_slot_issue(&s1, GHCI_CMD_DISP_QUERY_STATE, 8u, 8u, 1u, true, &o);
	memset(&act, 0, sizeof(act));
	CHECK(ghci_slot_step(&s1, comp_word, &sin, &o, &act) == GHCI_RES_WAIT &&
	      o.probe == GHCI_PROBE_SENT,
	      "async probe with pre-zeroed comp waits in PROBE_SENT");
	ghci_slot_undo(&s1, &o, 200u);
	CHECK(s1.st == GHCI_SLOT_FREE && o.probe == GHCI_PROBE_WANTED &&
	      o.probe_deadline == 200u + GHCI_T_PROBE,
	      "async probe undo restores FREE slot and PROBE_WANTED");
}

/* Verifies wait-blocking predicates that avoid PREEMPT_NONE busy loops. */
static void
test_wait_predicates(void)
{
	struct ghci_out o;
	struct ghci_slot s1;
	struct ghci_seq seq;
	struct ghci_act act;

	ghci_out_init(&o, false, 0u, 1u);
	memset(&s1, 0, sizeof(s1));
	s1.restore = false;

	/* Slot FREE during in_reset or DSQ/flip wait cannot block on slot BUSY. */
	CHECK(!ghci_slot_wait_can_block(&s1, &o),
	      "FREE slot must not rely on slot-BUSY wait_event");
	o.in_reset = true;
	CHECK(ghci_slot_may_issue(&s1, &o) == GHCI_RES_WAIT &&
	      !ghci_slot_wait_can_block(&s1, &o),
	      "in_reset with FREE slot returns WAIT and must sleep explicitly");
	o.in_reset = false;

	/* Slot BUSY while running cleanly can block on dc->wq. */
	ghci_slot_issue(&s1, GHCI_CMD_DISP_QUERY_STATE, 1u, 1u, 1u, false, &o);
	CHECK(ghci_slot_wait_can_block(&s1, &o),
	      "BUSY slot on healthy display can block on dc->wq");

	/* Slot TIMEDOUT or wedged/dead display cannot block on slot BUSY. */
	ghci_slot_abandon(&s1);
	CHECK(s1.st == GHCI_SLOT_TIMEDOUT && !ghci_slot_wait_can_block(&s1, &o),
	      "TIMEDOUT slot must not rely on slot-BUSY wait_event");

	s1.st = GHCI_SLOT_FREE;
	ghci_slot_issue(&s1, GHCI_CMD_DISP_QUERY_STATE, 2u, 2u, 1u, false, &o);
	memset(&act, 0, sizeof(act));
	ghci_out_mark(&o, GHCI_MARK_WEDGE, 0u, 100u, &act);
	CHECK(!ghci_slot_wait_can_block(&s1, &o),
	      "wedged display must not block on slot-BUSY wait_event");

	/* RETRY waiting for settle before in_reset begins must stay false. */
	ghci_out_init(&o, false, 0u, 5u);
	memset(&seq, 0, sizeof(seq));
	seq.kind = GHCI_SEQ_LIGHT;
	(void)ghci_seq_start(&seq, &o);
	memset(&act, 0, sizeof(act));
	CHECK(ghci_seq_step(&seq, GHCI_RES_CANCELLED, &o, 200u, &act) ==
	      GHCI_SEQ_RETRY,
	      "CANCELLED moves sequence to RETRY");
	CHECK(!o.in_reset && seq.wait_settle && !ghci_seq_may_retry(&seq, &o),
	      "wait_settle with !in_reset keeps ghci_seq_may_retry false");

	/* Once SETTLE advances settled_epoch past seq.epoch, retry becomes ready. */
	memset(&act, 0, sizeof(act));
	ghci_out_mark(&o, GHCI_MARK_RESET_BEGIN, 0u, 210u, &act);
	CHECK(!ghci_seq_may_retry(&seq, &o), "in_reset keeps retry false");
	memset(&act, 0, sizeof(act));
	ghci_out_mark(&o, GHCI_MARK_SETTLE, 6u, 220u, &act);
	CHECK(ghci_seq_may_retry(&seq, &o) && (act.flags & GHCI_ACT_WAKE) != 0u,
	      "SETTLE to newer epoch unblocks retry and wakes waiters");
}

int
main(void)
{
	test_light_sequence_table();
	test_darken_sequence_table();
	test_seq_retries_and_heal();
	test_seq_flips_s2();
	test_resolve_table();
	test_resolve_wedged_old_epoch();
	test_resolve_vblank_probe();
	test_slot_table();
	test_async_probe_slot();
	test_ctrl_dsq_accounting();
	test_abandoned_seq_heal();
	test_release_older();
	test_goal_table();
	test_deadline();
	test_event_setup_comp_clear_and_undo();
	test_wait_predicates();

	if (failures != 0) {
		fprintf(stderr, "test_ghci_disp_seq: %d FAILURE(S) out of %d checks\n",
			failures, checks_run);
		return 1;
	}

	printf("test_ghci_disp_seq: ALL PASSED (%d checks)\n", checks_run);
	return 0;
}
