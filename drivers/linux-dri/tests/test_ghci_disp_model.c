/* SPDX-License-Identifier: Zlib */
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Model-based and randomized verification of ghci_disp_logic.h against the
 * behavioral DSQ hardware model in ghci_dsq_model.h.
 *
 * Includes:
 * - A non-blocking thin command-layer harness exercising the exact event,
 *   record, completion, step, and async-probe processing order.
 * - Nine invariant checkers verifying image lifetimes, event delivery, final
 *   scanout state, DSQ bounds, single-queueing per generation, monotonic
 *   vblank tracking, clean shutdown, bounded latency, and liveness.
 * - Fourteen deterministic scenarios covering normal operation, reset and
 *   flip overlaps, restore faults, I2C outliving reset, dropped records,
 *   VSYNC hang and recovery, multi-DC failure isolation, cursor removal,
 *   continuous cursor updates during enable, stale VSYNC after soft reset,
 *   high-clock mode loss on reset, reset during active probe, dead-to-live
 *   reset recovery, and slow client jobs ahead of a modeset.
 * - Randomized interleaved event testing with pairwise hardware quirk
 *   coverage (10,000 seeds by default; configurable via GHCI_MODEL_SEEDS or a
 *   single seed via argv[1]).
 */

#include <errno.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "ghci_disp_logic.h"
#include "ghci_dsq_model.h"

/* ---- Driver constants ---- */

#define SIM_DSQ_CTRL_LIM        2u
#define SIM_DSQ_PRIM_LIM        2u
#define SIM_DSQ_CURS_LIM        8u

#define SIM_T_CTRL_ROOM         (2000ULL * GHCI_MS)
#define SIM_T_RESTORE_ROOM      (1000ULL * GHCI_MS)
#define SIM_T_RESTORE_STALL     (2000ULL * GHCI_MS)
#define SIM_T_RING_STALL        (6000ULL * GHCI_MS)
#define SIM_T_WATCH_MIN         (10ULL * GHCI_MS)
#define SIM_T_WATCH_POLL        (1000ULL * GHCI_MS)
#define SIM_T_EV_NORMAL_LIM     (1000ULL * GHCI_MS)
#define SIM_T_EV_HANG_LIM       (5000ULL * GHCI_MS)
#define SIM_T_RESTORE_MAX       (30000ULL * GHCI_MS)

#define SIM_MAX_IMGS            24u
#define SIM_PROT_IMG_FIRST      20u
#define SIM_IMG_PA_BASE         0x100000ULL
#define SIM_IMG_PA_STEP         0x10000ULL
#define SIM_MAX_EVS             256u
#define SIM_TRACE_CAP           256u
#define SIM_RANDOM_EVENTS       200u
#define SIM_DEFAULT_SEEDS       10000ULL
#define SIM_MAX_RESTORE_FAILS   3u

/* ---- Mock image and event objects ---- */

struct sim_img {
	int refs;
	uint64_t pa;
	bool is_protected;
};

struct sim_ev {
	bool used;
	bool taken;
	int returned_count;
	uint32_t dc;
	uint64_t timer_start_ns;
	uint64_t pause_ns;
	bool saw_anomaly;
};

/* ---- Lightweight trace ring for failure reporting ---- */

enum sim_trace_op {
	TR_NONE = 0,
	TR_SET_WANT,
	TR_PLAN,
	TR_EMIT_FAIL,
	TR_PROCESS,
	TR_CTRL_ISSUE,
	TR_CTRL_DONE,
	TR_MODESET_START,
	TR_MODESET_END,
	TR_RESET_START,
	TR_RESET_FAIL,
	TR_RESTORE_EXIT,
	TR_RESTORE_DONE,
	TR_FAULT,
	TR_CLOCK_STOP,
	TR_CLOCK_RESUME,
	TR_STUCK_SET,
	TR_I2C_START,
	TR_HEAL_START,
	TR_DROP_INJECT,
	TR_DSQ_BLOCK,
	TR_TIME_ADV
};

struct sim_trace_ent {
	uint64_t t_ns;
	uint32_t dc;
	uint16_t op;
	uint16_t flags;
	uint32_t a;
	uint32_t b;
};

/* ---- Step-by-step asynchronous runner states ---- */

enum sim_ms_st {
	MS_IDLE = 0,
	MS_WAIT_PROG,
	MS_SEQ_CMD,
	MS_WAIT_CTRL,
	MS_WAIT_FLIPS,
	MS_SCDC,
	MS_WAIT_RETRY
};

struct sim_modeset_op {
	enum sim_ms_st st;
	struct ghci_want pending_want;
	bool has_pending_want;
	enum ghci_seq_kind kind;
	uint64_t room_deadline;
	uint64_t scdc_done_at;
	uint64_t enable_epoch;
	uint8_t ctrl_op;
	uint32_t ctrl_flags;
	bool ctrl_issued;
	bool need_scdc_lost;
};

enum sim_heal_st {
	HEAL_IDLE = 0,
	HEAL_WAIT_MUTEX,
	HEAL_QUERY_ISSUE,
	HEAL_QUERY_WAIT,
	HEAL_EV_OFF_ISSUE,
	HEAL_EV_OFF_WAIT,
	HEAL_EV_ON_ISSUE,
	HEAL_EV_ON_WAIT,
	HEAL_GOAL_DISPATCH,
	HEAL_SEQ_CMD,
	HEAL_SEQ_WAIT_CTRL,
	HEAL_SEQ_WAIT_FLIPS,
	HEAL_SEQ_WAIT_RETRY,
	HEAL_WAIT_RESET_RETRY
};

struct sim_heal_op {
	enum sim_heal_st st;
	uint8_t tries;
	uint64_t wait_epoch;
	uint64_t room_deadline;
	GhciDisplayModeDesc active_mode;
	bool has_active_mode;
	uint8_t ctrl_op;
	uint32_t ctrl_flags;
	bool ctrl_issued;
	bool need_scdc_lost;
};

enum sim_i2c_st {
	I2C_IDLE = 0,
	I2C_WAIT_MUTEX,
	I2C_ISSUE,
	I2C_WAIT_COMP,
	I2C_HOLD_MUTEX
};

struct sim_i2c_op {
	enum sim_i2c_st st;
	uint64_t duration_ns;
	uint64_t hold_until_ns;
	uint64_t room_deadline;
	uint16_t status_in;
	uint16_t xfer_bytes;
	uint8_t retries;
	uint64_t wait_epoch;
	bool completed_ok;
	bool failed;
};

enum sim_rst_st {
	RST_IDLE = 0,
	RST_DC_START,
	RST_R1_ISSUE,
	RST_R1_WAIT,
	RST_R2_ISSUE,
	RST_R2_WAIT,
	RST_R3_ISSUE,
	RST_R3_WAIT,
	RST_R4_START,
	RST_R4_PUSH_WAIT,
	RST_R4_SEQ_CMD,
	RST_R4_SEQ_WAIT_CTRL,
	RST_R4_SEQ_WAIT_FLIPS,
	RST_R5_SETTLE
};

struct sim_restore_op {
	enum sim_rst_st st;
	uint32_t cur_dc;
	bool state_lost;
	uint64_t started_at_ns;
	uint32_t steps_taken;
	uint64_t room_deadline;
	uint64_t push_fence;
	struct ghci_stall stall;
	GhciDisplayModeDesc active_mode;
	bool has_active_mode;
	uint8_t ctrl_op;
	uint32_t ctrl_flags;
	bool ctrl_issued;
	bool need_scdc_lost;
};

/* ---- Per-display driver state ---- */

enum sim_mutex_owner {
	MO_NONE = 0,
	MO_MODESET,
	MO_HEAL,
	MO_I2C
};

struct sim_dc {
	uint32_t id;
	struct ghci_out o;
	struct ghci_seq seq;
	struct ghci_slot slot[2];
	uint64_t comp_seq;

	struct ghci_model_page page;
	uint64_t ev_base;
	uint64_t ev_next;

	bool connected;
	bool link_bad;
	bool edid_stale;
	bool scdc_on;
	bool ev_ring_wrapped;
	bool seq_failed_permanent;

	struct ghci_stall stall;
	enum sim_mutex_owner mutex_owner;

	bool push_work_pending;
	bool watch_pending;
	uint64_t watch_at_ns;
	bool heal_work_pending;
	bool dark_timer_on;
	uint64_t dark_timer_at_ns;

	struct sim_modeset_op ms;
	struct sim_heal_op heal;
	struct sim_i2c_op i2c;

	/* Invariant tracking fields. */
	uint32_t prev_vbl_count;
	bool vbl_track_active;
	uint32_t vbl_track_base_drv;
	uint32_t vbl_track_base_hw;

	bool gen_queued[GHCI_PL_NUM];
	uint32_t last_queued_gen[GHCI_PL_NUM];
	bool allow_requeue[GHCI_PL_NUM];

	uint64_t stats_flips;
	uint64_t stats_refused;
	uint64_t stats_hangs;
	uint64_t stats_heals;
	uint64_t stats_underflows;
	uint64_t stats_errors;
	uint64_t stats_skips;
};

/* ---- Device-wide simulation state ---- */

struct sim_drv {
	struct ghci_dsq_model hw;
	struct sim_dc dc[GHCI_MODEL_MAX_DCS];
	uint32_t num_dcs;

	uint64_t now_ns;
	uint64_t reset_epoch;
	uint64_t fence_emitted;

	struct {
		uint64_t epoch;
		uint8_t ctrl;
		uint8_t prim;
		uint8_t curs;
	} dsq;

	uint8_t disp_restore_fails;
	bool disp_abandoned;
	bool reset_requested;
	uint64_t reset_request_count;
	bool inject_emit_fail;
	bool inject_irq_after_slot_issue;

	struct sim_restore_op rst;

	struct sim_img imgs[SIM_MAX_IMGS];
	struct sim_ev evs[SIM_MAX_EVS];
	uint32_t num_evs;
	int outstanding_evs;

	/* Current seed and failure tracking. */
	uint64_t seed;
	const char *case_name;
	bool failed;
	struct sim_trace_ent trace[SIM_TRACE_CAP];
	uint32_t trace_pos;
	uint32_t trace_total;
};

/* ---- Global test counters and reusable driver instance ---- */

static int g_failures;
static uint64_t g_checks;
static bool g_verbose_single;
static struct sim_drv g_drv;

/* ---- Forward declarations ---- */

static void sim_fail(struct sim_drv *drv, const char *file, int line,
		     const char *msg);
static void sim_dc_process(struct sim_drv *drv, uint32_t d, bool from_push);
static int sim_dc_push(struct sim_drv *drv, uint32_t d, uint32_t who);
static void sim_step_all(struct sim_drv *drv);
static void sim_advance_to(struct sim_drv *drv, uint64_t target_ns);
static void sim_start_reset(struct sim_drv *drv, bool state_lost);

#define SIM_CHECK(drv, cond, msg) do { \
	g_checks++; \
	if (!(cond)) { \
		sim_fail((drv), __FILE__, __LINE__, (msg)); \
		return; \
	} \
} while (0)

#define SIM_CHECK_RET(drv, cond, msg, ret) do { \
	g_checks++; \
	if (!(cond)) { \
		sim_fail((drv), __FILE__, __LINE__, (msg)); \
		return (ret); \
	} \
} while (0)

/* ---- PRNG ---- */

static uint64_t
sim_rng_next(uint64_t *state)
{
	uint64_t x;

	x = *state;
	if (x == 0u)
		x = 0x9E3779B97F4A7C15ULL;
	x ^= x >> 12;
	x ^= x << 25;
	x ^= x >> 27;
	*state = x;
	return x * 0x2545F4914F6CDD1DULL;
}

static uint32_t
sim_rng_range(uint64_t *state, uint32_t bound)
{
	if (bound <= 1u)
		return 0u;
	return (uint32_t)(sim_rng_next(state) % (uint64_t)bound);
}

/* ---- Trace and diagnostics ---- */

static const char *
sim_trace_op_name(uint16_t op)
{
	switch ((enum sim_trace_op)op) {
	case TR_SET_WANT:      return "SET_WANT";
	case TR_PLAN:          return "PLAN";
	case TR_EMIT_FAIL:     return "EMIT_FAIL";
	case TR_PROCESS:       return "PROCESS";
	case TR_CTRL_ISSUE:    return "CTRL_ISSUE";
	case TR_CTRL_DONE:     return "CTRL_DONE";
	case TR_MODESET_START: return "MODESET_START";
	case TR_MODESET_END:   return "MODESET_END";
	case TR_RESET_START:   return "RESET_START";
	case TR_RESET_FAIL:    return "RESET_FAIL";
	case TR_RESTORE_EXIT:  return "RESTORE_EXIT";
	case TR_RESTORE_DONE:  return "RESTORE_DONE";
	case TR_FAULT:         return "FAULT";
	case TR_CLOCK_STOP:    return "CLOCK_STOP";
	case TR_CLOCK_RESUME:  return "CLOCK_RESUME";
	case TR_STUCK_SET:     return "STUCK_SET";
	case TR_I2C_START:     return "I2C_START";
	case TR_HEAL_START:    return "HEAL_START";
	case TR_DROP_INJECT:   return "DROP_INJECT";
	case TR_DSQ_BLOCK:     return "DSQ_BLOCK";
	case TR_TIME_ADV:      return "TIME_ADV";
	default:               return "NONE";
	}
}

static void
sim_trace(struct sim_drv *drv, uint32_t d, enum sim_trace_op op,
	  uint16_t flags, uint32_t a, uint32_t b)
{
	struct sim_trace_ent *e;

	e = &drv->trace[drv->trace_pos];
	e->t_ns = drv->now_ns;
	e->dc = d;
	e->op = (uint16_t)op;
	e->flags = flags;
	e->a = a;
	e->b = b;
	drv->trace_pos = (drv->trace_pos + 1u) % SIM_TRACE_CAP;
	drv->trace_total++;
}

static void
sim_dump_trace(const struct sim_drv *drv)
{
	uint32_t count;
	uint32_t start;
	uint32_t i;
	uint32_t d;

	fprintf(stderr,
		"  case=%s seed=%" PRIu64 " now=%" PRIu64 "ms epoch=%" PRIu64
		" dsq=(%u,%u,%u) faulted=%d running=%d rst=%d fails=%u\n",
		drv->case_name ? drv->case_name : "random",
		drv->seed, (uint64_t)(drv->now_ns / GHCI_MS), drv->reset_epoch,
		(unsigned)drv->dsq.ctrl, (unsigned)drv->dsq.prim,
		(unsigned)drv->dsq.curs, (int)drv->hw.faulted,
		(int)drv->hw.running, (int)drv->rst.st,
		(unsigned)drv->disp_restore_fails);
	fprintf(stderr,
		"  cfg: dcs=%u depth=(%u,%u,%u) shared=%d single_busy=%d "
		"reload=%d rec+1=%d ord=%d jit=%u ret_vsync=%d rw_id=%d "
		"stale=%d ts_hz=%u\n",
		drv->hw.cfg.num_dcs, (unsigned)drv->hw.cfg.depth_ctrl,
		(unsigned)drv->hw.cfg.depth_prim,
		(unsigned)drv->hw.cfg.depth_curs,
		(int)drv->hw.cfg.shared_queues,
		(int)drv->hw.cfg.single_busy_flag,
		(int)drv->hw.cfg.cursor_reload_on_enable,
		(int)drv->hw.cfg.record_frame_plus_one,
		(int)drv->hw.cfg.ev_order,
		(unsigned)drv->hw.cfg.ts_jitter_ticks,
		(int)drv->hw.cfg.retire_until_next_vsync,
		(int)drv->hw.cfg.rewrite_mode_id,
		(int)drv->hw.cfg.stale_vsync_after_reset_set,
		drv->hw.cfg.ts_hz);

	for (d = 0u; d < drv->num_dcs; d++) {
		const struct sim_dc *dc;
		const struct ghci_model_dc *hdc;

		dc = &drv->dc[d];
		hdc = &drv->hw.dc[d];
		fprintf(stderr,
			"  dc[%u]: hw=%d life=%d want.on=%d wedged=%d dark=%d "
			"prog=%d rst=%d taken=%d pl=(%d,%d) s0=%d s1=%d "
			"ms=%d heal=%d i2c=%d | HW en=%d img=%d cimg=%d "
			"fc=%u vbl=%u ev=%d\n",
			d, (int)dc->o.hw, (int)dc->o.life, (int)dc->o.want.on,
			(int)dc->o.wedged, (int)dc->o.dark,
			(int)dc->o.programming, (int)dc->o.in_reset,
			(int)dc->o.taken_over, (int)dc->o.pl[0].st,
			(int)dc->o.pl[1].st, (int)dc->slot[0].st,
			(int)dc->slot[1].st, (int)dc->ms.st, (int)dc->heal.st,
			(int)dc->i2c.st, (int)hdc->enable, (int)hdc->has_image,
			(int)hdc->has_cursor_image, hdc->frame_count,
			dc->o.vbl_count, (int)(dc->o.event != NULL));
	}

	count = (drv->trace_total < SIM_TRACE_CAP) ?
		drv->trace_total : SIM_TRACE_CAP;
	start = (drv->trace_total < SIM_TRACE_CAP) ? 0u : drv->trace_pos;
	fprintf(stderr, "  last %u events:\n", count);
	for (i = 0u; i < count; i++) {
		const struct sim_trace_ent *e;

		e = &drv->trace[(start + i) % SIM_TRACE_CAP];
		fprintf(stderr, "    [%3u] t=%7" PRIu64 "ms dc=%u %-13s "
			"f=0x%x a=%u b=%u\n",
			i, (uint64_t)(e->t_ns / GHCI_MS), e->dc, sim_trace_op_name(e->op),
			(unsigned)e->flags, e->a, e->b);
	}
}

static void
sim_fail(struct sim_drv *drv, const char *file, int line, const char *msg)
{
	if (drv->failed)
		return;
	drv->failed = true;
	g_failures++;
	fprintf(stderr, "FAIL [%s:%d]: %s\n", file, line, msg);
	sim_dump_trace(drv);
}

/* ---- Standard display modes ---- */

static GhciDisplayModeDesc
sim_mode_vga(void)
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
	m.flags = 0u;
	m.mode_id = GHCI_DISP_MODE_ID_ARBITRARY;
	return m;
}

static GhciDisplayModeDesc
sim_mode_hd(void)
{
	GhciDisplayModeDesc m;

	memset(&m, 0, sizeof(m));
	m.struct_bytes = (uint32_t)sizeof(m);
	m.pixel_clock_khz = 74250u;
	m.hactive = 1280u;
	m.hsync_start = 1390u;
	m.hsync_end = 1430u;
	m.htotal = 1650u;
	m.vactive = 720u;
	m.vsync_start = 725u;
	m.vsync_end = 730u;
	m.vtotal = 750u;
	m.flags = GHCI_DISP_MODE_FLAG_HSYNC_POS | GHCI_DISP_MODE_FLAG_VSYNC_POS;
	m.mode_id = GHCI_DISP_MODE_ID_ARBITRARY;
	return m;
}

static GhciDisplayModeDesc
sim_mode_4k(void)
{
	GhciDisplayModeDesc m;

	memset(&m, 0, sizeof(m));
	m.struct_bytes = (uint32_t)sizeof(m);
	m.pixel_clock_khz = 594000u;
	m.hactive = 3840u;
	m.hsync_start = 4016u;
	m.hsync_end = 4104u;
	m.htotal = 4400u;
	m.vactive = 2160u;
	m.vsync_start = 2168u;
	m.vsync_end = 2178u;
	m.vtotal = 2250u;
	m.flags = GHCI_DISP_MODE_FLAG_HSYNC_POS | GHCI_DISP_MODE_FLAG_VSYNC_POS;
	m.mode_id = GHCI_DISP_MODE_ID_ARBITRARY;
	return m;
}

/* ---- Image and event pool helpers ---- */

static struct sim_img *
sim_img_from_pa(struct sim_drv *drv, uint64_t pa)
{
	uint64_t off;
	uint64_t idx;

	if (pa < SIM_IMG_PA_BASE)
		return NULL;
	off = pa - SIM_IMG_PA_BASE;
	if ((off & (SIM_IMG_PA_STEP - 1ULL)) != 0u)
		return NULL;
	idx = off >> 16;
	if (idx >= SIM_MAX_IMGS)
		return NULL;
	return &drv->imgs[idx];
}

static struct ghci_img
sim_make_img(struct sim_drv *drv, uint32_t idx, bool is_cursor)
{
	struct ghci_img img;

	drv->imgs[idx].refs++;
	img.ref = &drv->imgs[idx];
	img.pa = drv->imgs[idx].pa;
	img.stride = is_cursor ? 0u : 2560u;
	img.format = is_cursor ? 0u : 0x28u;
	return img;
}

static void
sim_put_img_ref(struct sim_drv *drv, void *ref)
{
	struct sim_img *m;

	if (ref == NULL)
		return;
	m = (struct sim_img *)ref;
	SIM_CHECK(drv, m->refs > 0, "image reference count underflow");
	m->refs--;
}

static struct sim_ev *
sim_alloc_ev(struct sim_drv *drv, uint32_t d)
{
	struct sim_ev *ev;
	uint32_t idx;

	if (drv->num_evs >= SIM_MAX_EVS)
		return NULL;
	idx = drv->num_evs++;
	ev = &drv->evs[idx];
	memset(ev, 0, sizeof(*ev));
	ev->used = true;
	ev->dc = d;
	ev->timer_start_ns = drv->now_ns;
	return ev;
}

static void
sim_mark_ev_anomaly(struct sim_drv *drv, uint32_t d)
{
	struct sim_ev *ev;

	if (d >= drv->num_dcs)
		return;
	ev = (struct sim_ev *)drv->dc[d].o.event;
	if (ev != NULL)
		ev->saw_anomaly = true;
}

static void
sim_mark_all_ev_anomaly(struct sim_drv *drv)
{
	uint32_t d;

	for (d = 0u; d < drv->num_dcs; d++)
		sim_mark_ev_anomaly(drv, d);
}

/* ---- Nine named invariant checkers ---- */

/*
 * Verifies that every image physical address the hardware model currently
 * reads or may still read holds a positive reference count in the driver,
 * and that no in-flight hardware Control write targets a slot marked FREE.
 */
static void
check_readable_images_referenced(struct sim_drv *drv)
{
	uint32_t d;

	if (drv->failed)
		return;

	for (d = 0u; d < drv->num_dcs; d++) {
		uint64_t addrs[16];
		uint32_t n;
		uint32_t i;
		const struct ghci_model_dc *hdc;
		uint32_t qi;
		bool any_ctrl_live;

		n = ghci_model_readable_images(&drv->hw, d, addrs, 16u);
		for (i = 0u; i < n; i++) {
			struct sim_img *im;

			im = sim_img_from_pa(drv, addrs[i]);
			SIM_CHECK(drv, im != NULL,
				  "hardware readable address unknown to driver");
			SIM_CHECK(drv, im->refs > 0,
				  "hardware readable image has zero references");
		}

		hdc = &drv->hw.dc[d];
		qi = ghci_model_q_idx(&drv->hw, d);
		any_ctrl_live = hdc->ctrl_active || hdc->i2c_active ||
				drv->hw.q_ctrl[qi].count > 0u ||
				drv->hw.rptr != drv->hw.wptr;
		if (any_ctrl_live) {
			int s;

			for (s = 0; s < 2; s++) {
				if (drv->dc[d].slot[s].st == GHCI_SLOT_FREE) {
					SIM_CHECK(drv,
						  !ghci_model_slot_dma_live(
							  &drv->hw, d, s),
						  "hardware DMA still active on FREE slot");
				}
			}
		}
	}
}

/*
 * Verifies that every taken DRM event is either still held in its display's
 * event slot or has been returned exactly once, with no leaks or duplicates.
 */
static void
check_events_returned_once(struct sim_drv *drv)
{
	int held;
	uint32_t d;

	if (drv->failed)
		return;

	held = 0;
	for (d = 0u; d < drv->num_dcs; d++) {
		struct sim_ev *ev;

		ev = (struct sim_ev *)drv->dc[d].o.event;
		if (ev != NULL) {
			SIM_CHECK(drv, ev->used && ev->taken,
				  "held event was not marked taken");
			SIM_CHECK(drv, ev->returned_count == 0,
				  "held event was already returned");
			held++;
		}
	}

	SIM_CHECK(drv, held == drv->outstanding_evs,
		  "outstanding taken event count does not match held slots");
}

/*
 * Verifies at quiescence that every lit, healthy display shows the last wanted
 * primary and cursor images and cursor attributes, and every darkened healthy
 * display is off and cleared.
 */
static void
check_final_image_matches_want(struct sim_drv *drv)
{
	uint32_t d;

	if (drv->failed || drv->disp_abandoned)
		return;

	for (d = 0u; d < drv->num_dcs; d++) {
		const struct sim_dc *dc;
		const struct ghci_model_dc *hdc;

		dc = &drv->dc[d];
		hdc = &drv->hw.dc[d];

		if (!dc->o.taken_over || dc->o.life != GHCI_LIFE_RUN ||
		    dc->o.wedged || dc->o.in_reset || dc->o.programming)
			continue;

		if (dc->o.want.on) {
			if (dc->o.dark || dc->seq_failed_permanent ||
			    dc->link_bad)
				continue;

			SIM_CHECK(drv, hdc->enable,
				  "lit display is disabled in hardware");
			if (dc->o.want.img[GHCI_PL_PRIM].ref != NULL) {
				SIM_CHECK(drv, hdc->has_image,
					  "lit display missing primary image");
				SIM_CHECK(drv,
					  hdc->active_fb_base ==
					  dc->o.want.img[GHCI_PL_PRIM].pa,
					  "hardware primary address differs from want");
			}
			if (dc->o.has_cursor) {
				if (dc->o.want.img[GHCI_PL_CURS].ref != NULL) {
					SIM_CHECK(drv, hdc->has_cursor_image,
						  "missing cursor image in hardware");
					SIM_CHECK(drv,
						  hdc->active_cursor_base ==
						  dc->o.want.img[GHCI_PL_CURS].pa,
						  "hardware cursor address differs from want");
					SIM_CHECK(drv,
						  hdc->cursor_visible ==
						  dc->o.want.show,
						  "hardware cursor visibility differs from want");
					SIM_CHECK(drv,
						  hdc->cursor_x == dc->o.want.x &&
						  hdc->cursor_y == dc->o.want.y,
						  "hardware cursor position differs from want");
				} else {
					SIM_CHECK(drv, !hdc->cursor_visible,
						  "cursor still visible after image removal");
				}
			}
		} else {
			SIM_CHECK(drv, !hdc->enable,
				  "darkened display is still enabled");
			SIM_CHECK(drv, !hdc->has_image,
				  "darkened display still remembers primary image");
			SIM_CHECK(drv, !hdc->has_cursor_image,
				  "darkened display still remembers cursor image");
		}
	}
}

/*
 * Verifies that device-wide DSQ usage never exceeds the driver's limits,
 * hardware queues never exceed their configured depths, and CP decode never
 * stalls due to a full DSQ.
 */
static void
check_dsq_within_limits(struct sim_drv *drv)
{
	uint32_t hw_ctrl;
	uint32_t hw_prim;
	uint32_t hw_curs;

	if (drv->failed)
		return;

	SIM_CHECK(drv, drv->dsq.ctrl <= SIM_DSQ_CTRL_LIM,
		  "driver Control DSQ count exceeds limit");
	SIM_CHECK(drv, drv->dsq.prim <= SIM_DSQ_PRIM_LIM,
		  "driver Primary DSQ count exceeds limit");
	SIM_CHECK(drv, drv->dsq.curs <= SIM_DSQ_CURS_LIM,
		  "driver Cursor DSQ count exceeds limit");

	ghci_model_dsq_occupancy(&drv->hw, &hw_ctrl, &hw_prim, &hw_curs);
	if (drv->hw.cfg.shared_queues) {
		SIM_CHECK(drv, hw_ctrl <= drv->hw.cfg.depth_ctrl,
			  "hardware Control DSQ overflow");
		SIM_CHECK(drv, hw_prim <= drv->hw.cfg.depth_prim,
			  "hardware Primary DSQ overflow");
		SIM_CHECK(drv, hw_curs <= drv->hw.cfg.depth_curs,
			  "hardware Cursor DSQ overflow");
	}
	SIM_CHECK(drv, drv->hw.dsq_overflow_stalls == 0u,
		  "CP ring decode stalled on full DSQ");
}

/*
 * Verifies that a plane generation is never emitted to the ring more than once
 * unless explicitly authorized by an emit undo, reset loss, or soft clear.
 */
static void
check_generation_queued_once(struct sim_drv *drv, uint32_t d, int pl,
			     uint32_t gen)
{
	struct sim_dc *dc;

	if (drv->failed)
		return;

	dc = &drv->dc[d];
	if (dc->gen_queued[pl] && dc->last_queued_gen[pl] == gen) {
		SIM_CHECK(drv, dc->allow_requeue[pl],
			  "same plane generation emitted twice without lost or clear");
	}
	dc->gen_queued[pl] = true;
	dc->last_queued_gen[pl] = gen;
	dc->allow_requeue[pl] = false;
}

/*
 * Verifies that vbl_count is strictly monotonic with non-zero timestamps on
 * every advance, and tracks hardware frame_count within 1 frame during active
 * steady-state scanout.
 */
static void
check_vblank_monotonic_and_tracked(struct sim_drv *drv)
{
	uint32_t d;

	if (drv->failed)
		return;

	for (d = 0u; d < drv->num_dcs; d++) {
		struct sim_dc *dc;
		const struct ghci_model_dc *hdc;
		int32_t step;
		bool steady;

		dc = &drv->dc[d];
		hdc = &drv->hw.dc[d];
		step = (int32_t)(dc->o.vbl_count - dc->prev_vbl_count);
		SIM_CHECK(drv, step >= 0, "vbl_count went backwards");
		if (step > 0) {
			SIM_CHECK(drv, dc->o.vbl_ns > 0u,
				  "vbl_ns not updated when vbl_count advanced");
		}
		dc->prev_vbl_count = dc->o.vbl_count;

		steady = (!dc->o.dark && dc->o.hw == GHCI_HW_ON &&
			  !dc->o.in_reset && !dc->o.programming &&
			  !dc->o.wedged && dc->o.life == GHCI_LIFE_RUN &&
			  dc->o.vbl_valid &&
			  hdc->enable && hdc->ev_enabled &&
			  !drv->hw.faulted && !drv->hw.halted &&
			  !dc->ev_ring_wrapped && !hdc->has_def_vsync &&
			  !hdc->has_stale_vsync && dc->ev_base != 0u);

		if (!steady) {
			dc->vbl_track_active = false;
			dc->ev_ring_wrapped = false;
			continue;
		}

		/* Check tracking when event ring has no unread events. */
		if (dc->o.vbl_valid &&
		    dc->ev_next >= hdc->ev_next_seq) {
			if (!dc->vbl_track_active) {
				dc->vbl_track_active = true;
				dc->vbl_track_base_drv = dc->o.vbl_count;
				dc->vbl_track_base_hw = hdc->frame_count;
			} else {
				int32_t d_drv;
				int32_t d_hw;
				int32_t diff;

				d_drv = (int32_t)(dc->o.vbl_count -
						  dc->vbl_track_base_drv);
				d_hw = (int32_t)(hdc->frame_count -
						 dc->vbl_track_base_hw);
				diff = d_drv - d_hw;
				SIM_CHECK(drv, diff >= -1 && diff <= 1,
					  "vbl_count drifted from hardware frame_count");
			}
		}
	}
}

/*
 * Verifies after full shutdown that every mock image reference count returned
 * to zero and no taken DRM events remain unreturned.
 */
static void
check_zero_refs_after_shutdown(struct sim_drv *drv)
{
	uint32_t i;

	if (drv->failed || drv->disp_abandoned)
		return;

	SIM_CHECK(drv, drv->outstanding_evs == 0,
		  "taken DRM events still outstanding after shutdown");

	for (i = 0u; i < SIM_MAX_IMGS; i++) {
		SIM_CHECK(drv, drv->imgs[i].refs == 0,
			  "image reference leaked after shutdown");
	}
}

/*
 * Verifies that active restore passes finish within bounded simulated time and
 * step counts, and that taken DRM events complete within the normal or hang
 * latency budget (excluding reset, fault, and slow-ring pauses).
 */
static void
check_bounded_restore_and_event_latency(struct sim_drv *drv)
{
	uint32_t d;

	if (drv->failed)
		return;

	if (drv->rst.st != RST_IDLE) {
		SIM_CHECK(drv,
			  drv->now_ns - drv->rst.started_at_ns <=
			  SIM_T_RESTORE_MAX,
			  "restore exceeded simulated time bound");
		SIM_CHECK(drv, drv->rst.steps_taken <= 2000u,
			  "restore exceeded step count bound");
	}

	for (d = 0u; d < drv->num_dcs; d++) {
		struct sim_ev *ev;
		uint64_t elapsed;
		uint64_t eff;
		uint64_t lim;

		ev = (struct sim_ev *)drv->dc[d].o.event;
		if (ev == NULL)
			continue;

		elapsed = (drv->now_ns >= ev->timer_start_ns) ?
			  (drv->now_ns - ev->timer_start_ns) : 0u;
		eff = (elapsed > ev->pause_ns) ? (elapsed - ev->pause_ns) : 0u;
		lim = ev->saw_anomaly ? SIM_T_EV_HANG_LIM : SIM_T_EV_NORMAL_LIM;
		SIM_CHECK(drv, eff <= lim,
			  "taken DRM event exceeded latency bound");
	}
}

/*
 * Verifies at quiescence that no display that should be lit remains stuck dark
 * or disabled unless it is wedged, failed permanently, waiting on SCDC link
 * recovery, suspended/dead, or abandoned.
 */
static void
check_wanted_display_not_stuck_dark(struct sim_drv *drv)
{
	uint32_t d;

	if (drv->failed || drv->disp_abandoned)
		return;

	for (d = 0u; d < drv->num_dcs; d++) {
		const struct sim_dc *dc;
		const struct ghci_model_dc *hdc;

		dc = &drv->dc[d];
		hdc = &drv->hw.dc[d];

		if (!dc->o.taken_over || !dc->o.want.on)
			continue;
		if (dc->o.life != GHCI_LIFE_RUN || dc->o.wedged ||
		    dc->seq_failed_permanent || dc->link_bad ||
		    dc->o.in_reset || dc->o.programming)
			continue;

		SIM_CHECK(drv, !dc->o.dark,
			  "wanted display stuck dark without wedge or failure");
		SIM_CHECK(drv, dc->o.hw == GHCI_HW_ON,
			  "wanted display hw state is not ON");
		SIM_CHECK(drv, hdc->enable,
			  "wanted display disabled in hardware");
	}
}

static void
sim_check_step_invariants(struct sim_drv *drv)
{
	check_readable_images_referenced(drv);
	check_events_returned_once(drv);
	check_dsq_within_limits(drv);
	check_vblank_monotonic_and_tracked(drv);
	check_bounded_restore_and_event_latency(drv);
}

/* ---- DSQ accounting and action execution ---- */

static void
sim_dsq_reset(struct sim_drv *drv, uint64_t epoch)
{
	drv->dsq.epoch = epoch;
	drv->dsq.ctrl = 0u;
	drv->dsq.prim = 0u;
	drv->dsq.curs = 0u;
}

static void
sim_dsq_put_rel(struct sim_drv *drv, uint8_t *counter,
		const struct ghci_rel *rel)
{
	uint32_t d;

	if (rel->n == 0u || rel->epoch != drv->dsq.epoch)
		return;
	SIM_CHECK(drv, *counter >= rel->n, "DSQ release counter underflow");
	*counter = (uint8_t)(*counter - rel->n);

	/* Wakes push_work on every display whenever queue space returns. */
	for (d = 0u; d < drv->num_dcs; d++)
		drv->dc[d].push_work_pending = true;
}

static void
sim_update_watch(struct sim_drv *drv, uint32_t d, bool immediate_probe)
{
	struct sim_dc *dc;
	uint64_t dl;
	bool waiting_decode;
	bool has_timedout;
	int pl;
	int s;

	dc = &drv->dc[d];
	dl = ghci_out_deadline(&dc->o, dc->slot, 2u);

	waiting_decode = false;
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		if (dc->o.pl[pl].st == GHCI_PL_QUEUED &&
		    ghci_out_current(&dc->o, dc->o.pl[pl].epoch))
			waiting_decode = true;
	}
	has_timedout = false;
	for (s = 0; s < 2; s++) {
		if (dc->slot[s].st == GHCI_SLOT_BUSY &&
		    dc->slot[s].deadline == 0u &&
		    ghci_out_current(&dc->o, dc->slot[s].epoch))
			waiting_decode = true;
		if (dc->slot[s].st == GHCI_SLOT_TIMEDOUT)
			has_timedout = true;
	}

	if (waiting_decode || has_timedout) {
		uint64_t cap_t;

		cap_t = drv->now_ns + SIM_T_WATCH_POLL;
		if (dl == 0u || cap_t < dl)
			dl = cap_t;
	}

	if (immediate_probe) {
		dc->watch_pending = true;
		dc->watch_at_ns = drv->now_ns;
		return;
	}

	if (dl == 0u) {
		dc->watch_pending = false;
		dc->watch_at_ns = 0u;
		return;
	}

	if (dl < drv->now_ns + SIM_T_WATCH_MIN)
		dl = drv->now_ns + SIM_T_WATCH_MIN;

	/* Never push an already-scheduled earlier watch timer later on VSYNCs. */
	if (dc->watch_pending && dc->watch_at_ns <= dl)
		return;

	dc->watch_pending = true;
	dc->watch_at_ns = dl;
}

/* Executes act in exact lock/unlock order: get -> VBLANK -> event -> put -> DSQ -> work. */
static void
sim_run_act(struct sim_drv *drv, uint32_t d, const struct ghci_act *act,
	    bool suppress_self_kick)
{
	struct sim_dc *dc;
	int pl;
	uint32_t i;

	if (act->flags == 0u && act->event == NULL && act->nput == 0u &&
	    act->get[0] == NULL && act->get[1] == NULL &&
	    act->rel_prim.n == 0u && act->rel_curs.n == 0u &&
	    act->rel_pos.n == 0u && act->rel_ctrl[0].n == 0u &&
	    act->rel_ctrl[1].n == 0u)
		return;

	dc = &drv->dc[d];

	/* References acquired under lock (act.get) happen before any put. */
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		if (act->get[pl] != NULL) {
			struct sim_img *im;

			im = (struct sim_img *)act->get[pl];
			im->refs++;
		}
	}

	/* Event delivery after vblank update. */
	if (act->event != NULL) {
		struct sim_ev *ev;

		ev = (struct sim_ev *)act->event;
		SIM_CHECK(drv, ev->used && ev->taken,
			  "returned event was never taken");
		SIM_CHECK(drv, ev->returned_count == 0,
			  "event returned more than once");
		{
			uint64_t elapsed;
			uint64_t eff;
			uint64_t lim;

			elapsed = (drv->now_ns >= ev->timer_start_ns) ?
				  (drv->now_ns - ev->timer_start_ns) : 0u;
			eff = (elapsed > ev->pause_ns) ?
			      (elapsed - ev->pause_ns) : 0u;
			lim = ev->saw_anomaly ?
			      SIM_T_EV_HANG_LIM : SIM_T_EV_NORMAL_LIM;
			SIM_CHECK(drv, eff <= lim,
				  "returned DRM event exceeded latency bound");
		}
		ev->returned_count++;
		drv->outstanding_evs--;
	}

	/* Image puts after lock release; immediately verify hardware refs. */
	if (act->nput > 0u) {
		for (i = 0u; i < act->nput; i++)
			sim_put_img_ref(drv, act->put[i]);
		check_readable_images_referenced(drv);
	}

	/* DSQ releases tagged with issue epoch. */
	if (act->rel_prim.n != 0u)
		sim_dsq_put_rel(drv, &drv->dsq.prim, &act->rel_prim);
	if (act->rel_curs.n != 0u)
		sim_dsq_put_rel(drv, &drv->dsq.curs, &act->rel_curs);
	if (act->rel_pos.n != 0u)
		sim_dsq_put_rel(drv, &drv->dsq.curs, &act->rel_pos);
	if (act->rel_ctrl[0].n != 0u)
		sim_dsq_put_rel(drv, &drv->dsq.ctrl, &act->rel_ctrl[0]);
	if (act->rel_ctrl[1].n != 0u)
		sim_dsq_put_rel(drv, &drv->dsq.ctrl, &act->rel_ctrl[1]);

	if ((act->flags & GHCI_ACT_DARK_ON) != 0u) {
		dc->dark_timer_on = true;
		dc->dark_timer_at_ns = drv->now_ns + dc->o.frame_ns;
		dc->vbl_track_active = false;
	}
	if ((act->flags & GHCI_ACT_DARK_OFF) != 0u) {
		dc->dark_timer_on = false;
		dc->dark_timer_at_ns = 0u;
		dc->vbl_track_active = false;
	}

	if ((act->flags & GHCI_ACT_REFUSED) != 0u)
		dc->stats_refused++;
	if ((act->flags & GHCI_ACT_HANG) != 0u) {
		dc->stats_hangs++;
		dc->vbl_track_active = false;
		sim_mark_ev_anomaly(drv, d);
	}

	if ((act->flags & GHCI_ACT_KICK) != 0u && !suppress_self_kick)
		dc->push_work_pending = true;
	if ((act->flags & GHCI_ACT_HEAL) != 0u)
		dc->heal_work_pending = true;

	sim_update_watch(drv, d, (act->flags & GHCI_ACT_PROBE) != 0u);
}

/* ---- Ring emission and Control helpers ---- */

static int
sim_emit_ring(struct sim_drv *drv, const struct ghci_model_cmd *cmds,
	      uint32_t n, bool in_restore)
{
	int rc;

	if (drv->inject_emit_fail) {
		drv->inject_emit_fail = false;
		sim_trace(drv, cmds[0].dc, TR_EMIT_FAIL, 1u, n, 0u);
		if (!in_restore) {
			drv->reset_requested = true;
			drv->reset_request_count++;
		}
		return -ETIMEDOUT;
	}

	rc = ghci_model_ring_submit(&drv->hw, cmds, n);
	if (rc == 0)
		return 0;

	sim_trace(drv, cmds[0].dc, TR_EMIT_FAIL, 0u, (uint32_t)(-rc), 0u);
	if (rc == -1)
		return -ENODEV;
	if (rc == -2)
		return -EIO;
	if (!in_restore) {
		drv->reset_requested = true;
		drv->reset_request_count++;
	}
	return -ETIMEDOUT;
}

static void
sim_act_init(struct ghci_act *act)
{
	act->flags = 0u;
	act->event = NULL;
	act->get[0] = NULL;
	act->get[1] = NULL;
	act->nput = 0u;
	act->rel_prim.n = 0u;
	act->rel_curs.n = 0u;
	act->rel_pos.n = 0u;
	act->rel_ctrl[0].n = 0u;
	act->rel_ctrl[1].n = 0u;
}

static void
sim_mark_requeue_from_resolve(struct sim_dc *dc, enum ghci_hw_st prev_hw,
			      const enum ghci_pl_st prev_st[GHCI_PL_NUM],
			      const uint32_t prev_next_gen[GHCI_PL_NUM])
{
	int pl;

	(void)prev_hw;
	if (dc->o.hw == GHCI_HW_CLEAR) {
		dc->allow_requeue[0] = true;
		dc->allow_requeue[1] = true;
		return;
	}
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		if (prev_st[pl] != GHCI_PL_IDLE &&
		    dc->o.pl[pl].st == GHCI_PL_IDLE &&
		    dc->o.pl[pl].done_gen != prev_next_gen[pl]) {
			dc->allow_requeue[pl] = true;
		}
	}
}

/* Resyncs an overflowed display event ring (kept out of hot stack frame). */
static void
sim_dc_evring_resync(struct sim_dc *dc)
{
	uint64_t seqs[GHCI_MODEL_EVENTS];
	uint32_t k;

	for (k = 0u; k < GHCI_MODEL_EVENTS; k++)
		seqs[k] = dc->page.event[k].seq;
	dc->ev_next = ghci_evring_resync(seqs, GHCI_MODEL_EVENTS, dc->ev_next);
	dc->edid_stale = true;
	dc->ev_ring_wrapped = true;
	dc->vbl_track_active = false;
	dc->stats_skips++;
}

/* Takes a completed async PROBE slot and delivers it to ghci_out_probe_done. */
static void
sim_dc_take_async_slot(struct sim_drv *drv, struct sim_dc *dc, int s,
		       struct ghci_act *act)
{
	GhciDisplayState snap;
	enum ghci_res res;
	enum ghci_hw_st prev_hw;
	enum ghci_pl_st prev_st[GHCI_PL_NUM];
	uint32_t prev_ng[GHCI_PL_NUM];
	int pl;

	prev_hw = dc->o.hw;
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		prev_st[pl] = dc->o.pl[pl].st;
		prev_ng[pl] = dc->o.pl[pl].next_gen;
	}

	memcpy(&snap, dc->page.payload[s], sizeof(snap));
	res = ghci_slot_take(&dc->slot[s]);
	if (res == GHCI_RES_OK &&
	    snap.struct_bytes != GHCI_DISP_STATE_BASE_BYTES) {
		ghci_out_mark(&dc->o, GHCI_MARK_WEDGE, 0u, drv->now_ns, act);
		ghci_out_probe_done(&dc->o, &dc->slot[s], GHCI_RES_GONE, NULL,
				    drv->now_ns, act);
	} else {
		ghci_out_probe_done(&dc->o, &dc->slot[s], res,
				    (res == GHCI_RES_OK) ? &snap : NULL,
				    drv->now_ns, act);
	}
	sim_mark_requeue_from_resolve(dc, prev_hw, prev_st, prev_ng);
}

/*
 * Processes events, flip records, slot completions, timeouts, state machine
 * steps, and async probe completions in the driver's defined order.
 */
static void
sim_dc_process(struct sim_drv *drv, uint32_t d, bool from_push)
{
	struct sim_dc *dc;
	struct ghci_act act;
	struct ghci_step_in in;
	uint32_t ev_taken;
	enum ghci_res r0;
	enum ghci_res r1;
	int pl;
	int s;

	dc = &drv->dc[d];
	sim_act_init(&act);

	/* 1. Drain display event ring. */
	if (dc->ev_base != 0u) {
		for (ev_taken = 0u; ev_taken < GHCI_MODEL_EVENTS; ev_taken++) {
			uint32_t slot_i;
			uint64_t seq1;
			uint64_t seq2;
			enum ghci_evring_look lk;
			GhciDisplayEventRecord rec;

			slot_i = ghci_evring_slot(dc->ev_next, dc->ev_base,
						  GHCI_MODEL_EVENTS);
			seq1 = dc->page.event[slot_i].seq;
			lk = ghci_evring_look(seq1, dc->ev_next);
			if (lk == GHCI_EVRING_EMPTY)
				break;
			if (lk == GHCI_EVRING_LOST) {
				sim_dc_evring_resync(dc);
				break;
			}

			rec = dc->page.event[slot_i];
			seq2 = dc->page.event[slot_i].seq;
			if (ghci_evring_look(seq2, dc->ev_next) !=
			    GHCI_EVRING_READY)
				break;

			dc->ev_next++;
			if (rec.event_type == GHCI_DISP_EVENT_VSYNC) {
				uint32_t before_vbl;

				before_vbl = dc->o.vbl_count;
				ghci_out_vsync(&dc->o, rec.frame_count,
					       rec.timestamp, drv->now_ns,
					       &act);
				if (dc->o.vbl_count != before_vbl) {
					SIM_CHECK(drv,
						  dc->o.vbl_ns == drv->now_ns,
						  "vbl_ns did not match now on VSYNC");
				}
			} else if (rec.event_type == GHCI_DISP_EVENT_HOTPLUG) {
				dc->connected = (rec.payload & 1u) != 0u;
				dc->edid_stale = true;
			} else if (rec.event_type == GHCI_DISP_EVENT_UNDERFLOW) {
				dc->stats_underflows++;
			} else if (rec.event_type == GHCI_DISP_EVENT_DISP_ERROR) {
				dc->stats_errors++;
			}
		}
	}

	/* 2. Build step input from fence page, fault status, and flip records. */
	in.now = drv->now_ns;
	in.fence = drv->hw.fence_mem;
	in.faulted = drv->hw.faulted || drv->hw.halted;
	in.slots_free = (dc->slot[0].st == GHCI_SLOT_FREE &&
			 dc->slot[1].st == GHCI_SLOT_FREE);

	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		if (dc->o.pl[pl].st != GHCI_PL_IDLE) {
			const GhciFlipRecord *r;

			r = &dc->page.record[pl][dc->o.pl[pl].cookie %
						 GHCI_MODEL_RECORDS];
			in.rec[pl].value = r->value;
			in.rec[pl].frame = r->frame_count;
			in.rec[pl].ts = (uint64_t)r->timestamp_lo |
					((uint64_t)r->timestamp_hi << 32);
		} else {
			in.rec[pl].value = GHCI_REC_EMPTY;
			in.rec[pl].frame = 0u;
			in.rec[pl].ts = 0u;
		}
	}

	/* 3. Step both Control slots; propagate non-cancelled slot 0 completion. */
	r0 = GHCI_RES_WAIT;
	if (dc->slot[0].st != GHCI_SLOT_FREE &&
	    dc->slot[0].st != GHCI_SLOT_DONE) {
		r0 = ghci_slot_step(&dc->slot[0], dc->page.comp[0], &in,
				    &dc->o, &act);
		if (r0 == GHCI_RES_OK || r0 == GHCI_RES_BADSTATE ||
		    r0 == GHCI_RES_CANCELLED)
			ghci_slot_release_older(&dc->slot[1], &dc->slot[0]);
	}

	r1 = GHCI_RES_WAIT;
	if (dc->slot[1].st != GHCI_SLOT_FREE &&
	    dc->slot[1].st != GHCI_SLOT_DONE) {
		r1 = ghci_slot_step(&dc->slot[1], dc->page.comp[1], &in,
				    &dc->o, &act);
	}
	if (r0 == GHCI_RES_TIMEOUT || r1 == GHCI_RES_TIMEOUT)
		ghci_out_mark(&dc->o, GHCI_MARK_WEDGE, 0u, drv->now_ns, &act);

	in.slots_free = (dc->slot[0].st == GHCI_SLOT_FREE &&
			 dc->slot[1].st == GHCI_SLOT_FREE);

	/* 4. Step the flip, vblank, probe, room, event, and heal logic. */
	ghci_out_step(&dc->o, &in, &act);

	/* 5. Immediately take any async DONE slot (including after release_older). */
	for (s = 0; s < 2; s++) {
		if (dc->slot[s].async && dc->slot[s].st == GHCI_SLOT_DONE)
			sim_dc_take_async_slot(drv, dc, s, &act);
	}

	sim_run_act(drv, d, &act, from_push);
}

/* Queues flips and cursor position updates chosen by ghci_out_plan. */
static int
sim_dc_push(struct sim_drv *drv, uint32_t d, uint32_t who)
{
	struct sim_dc *dc;
	struct ghci_plan_in pin;
	struct ghci_issue iss;
	struct ghci_model_cmd cmds[4];
	uint32_t ncmd;
	int pl;
	int rc;

	dc = &drv->dc[d];
	pin.now = drv->now_ns;
	pin.epoch = drv->reset_epoch;
	pin.fence = drv->fence_emitted + 1ULL;
	pin.room_prim = (drv->dsq.prim < SIM_DSQ_PRIM_LIM) ?
			(uint8_t)(SIM_DSQ_PRIM_LIM - drv->dsq.prim) : 0u;
	pin.room_curs = (drv->dsq.curs < SIM_DSQ_CURS_LIM) ?
			(uint8_t)(SIM_DSQ_CURS_LIM - drv->dsq.curs) : 0u;

	if (!ghci_out_plan(&dc->o, who, &pin, &iss)) {
		sim_update_watch(drv, d, false);
		return 0;
	}

	/* Acquire image references before unlocking and emitting. */
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		if (iss.flip[pl] && iss.img[pl].ref != NULL) {
			struct sim_img *im;

			im = (struct sim_img *)iss.img[pl].ref;
			im->refs++;
		}
	}

	ncmd = 0u;
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		struct sim_img *im;
		struct ghci_model_cmd *c;

		if (!iss.flip[pl])
			continue;

		dc->page.record[pl][iss.cookie[pl] % GHCI_MODEL_RECORDS].value =
			GHCI_REC_EMPTY;

		c = &cmds[ncmd++];
		memset(c, 0, sizeof(*c));
		c->kind = GHCI_MCMD_FLIP;
		c->dc = d;
		c->slot_idx = -1;
		c->plane = (uint8_t)pl;
		c->base = iss.img[pl].pa;
		c->stride = iss.img[pl].stride;
		c->format = iss.img[pl].format;
		c->cookie = iss.cookie[pl];
		c->rec_ptr = &dc->page.record[pl][iss.cookie[pl] %
						  GHCI_MODEL_RECORDS];
		im = (struct sim_img *)iss.img[pl].ref;
		c->protected_page = (im != NULL) && im->is_protected;
	}

	if (iss.pos) {
		struct ghci_model_cmd *c;

		c = &cmds[ncmd++];
		memset(c, 0, sizeof(*c));
		c->kind = GHCI_MCMD_SET_CURSOR;
		c->dc = d;
		c->slot_idx = -1;
		c->cur_x = iss.x;
		c->cur_y = iss.y;
		c->cur_show = iss.show;
	}

	/* Append trailing CMD_FENCE. */
	{
		struct ghci_model_cmd *c;

		c = &cmds[ncmd++];
		memset(c, 0, sizeof(*c));
		c->kind = GHCI_MCMD_FENCE;
		c->dc = d;
		c->slot_idx = -1;
		c->fence_val = pin.fence;
	}

	rc = sim_emit_ring(drv, cmds, ncmd, (who & GHCI_WHO_RESTORE) != 0u);
	if (rc != 0) {
		struct ghci_act act;

		memset(&act, 0, sizeof(act));
		ghci_out_undo(&dc->o, &iss, &act);
		for (pl = 0; pl < GHCI_PL_NUM; pl++) {
			if (iss.flip[pl])
				dc->allow_requeue[pl] = true;
		}
		sim_run_act(drv, d, &act, false);
		return rc;
	}

	drv->fence_emitted = pin.fence;
	if (iss.flip[GHCI_PL_PRIM]) {
		drv->dsq.prim++;
		SIM_CHECK_RET(drv, drv->dsq.prim <= SIM_DSQ_PRIM_LIM,
			      "driver Primary DSQ count exceeds limit", 0);
		dc->stats_flips++;
		check_generation_queued_once(drv, d, GHCI_PL_PRIM,
					     dc->o.pl[GHCI_PL_PRIM].next_gen);
	}
	if (iss.flip[GHCI_PL_CURS]) {
		drv->dsq.curs++;
		SIM_CHECK_RET(drv, drv->dsq.curs <= SIM_DSQ_CURS_LIM,
			      "driver Cursor DSQ count exceeds limit", 0);
		dc->stats_flips++;
		check_generation_queued_once(drv, d, GHCI_PL_CURS,
					     dc->o.pl[GHCI_PL_CURS].next_gen);
	}
	if (iss.pos) {
		drv->dsq.curs++;
		SIM_CHECK_RET(drv, drv->dsq.curs <= SIM_DSQ_CURS_LIM,
			      "driver Cursor DSQ count exceeds limit", 0);
	}

	sim_trace(drv, d, TR_PLAN, (uint16_t)who,
		  (uint32_t)(iss.flip[0] ? 1u : 0u) |
		  (uint32_t)(iss.flip[1] ? 2u : 0u) |
		  (uint32_t)(iss.pos ? 4u : 0u),
		  (uint32_t)pin.fence);
	sim_update_watch(drv, d, false);
	return 0;
}

/* Attempts to issue one Control command into slot_idx (0=restore, 1=ctrl). */
static enum ghci_res
sim_dc_ctrl_try_issue(struct sim_drv *drv, uint32_t d, uint32_t slot_idx,
		      uint8_t op, uint32_t flags, const void *payload_in,
		      uint32_t payload_len, bool async, bool check_epoch,
		      uint64_t expected_epoch, uint64_t i2c_dur_ns,
		      uint16_t i2c_status, uint16_t i2c_bytes,
		      int *emit_err_out)
{
	struct sim_dc *dc;
	struct ghci_slot *slot;
	struct ghci_model_cmd cmds[2];
	enum ghci_res may;
	uint64_t comp_val;
	uint64_t fence;
	int rc;

	dc = &drv->dc[d];
	slot = &dc->slot[slot_idx];
	if (emit_err_out != NULL)
		*emit_err_out = 0;

	may = ghci_slot_may_issue(slot, &dc->o);
	if (may != GHCI_RES_OK)
		return may;

	if (check_epoch && dc->o.settled_epoch != expected_epoch)
		return GHCI_RES_CANCELLED;

	if (drv->dsq.ctrl >= SIM_DSQ_CTRL_LIM)
		return GHCI_RES_WAIT;

	/* Hardware must not still hold a pending DMA write for this slot. */
	SIM_CHECK_RET(drv, !ghci_model_slot_dma_live(&drv->hw, d, (int)slot_idx),
		      "reusing slot while hardware Control DMA is still live",
		      GHCI_RES_GONE);

	comp_val = (op == GHCI_CMD_DISP_EVENT_SETUP) ? 0u : (++dc->comp_seq);
	fence = drv->fence_emitted + 1ULL;
	dc->page.comp[slot_idx] = 0u;
	ghci_slot_issue(slot, op, comp_val, fence, drv->reset_epoch, async,
			&dc->o);
	if (drv->inject_irq_after_slot_issue)
		sim_dc_process(drv, d, false);
	if (payload_in != NULL && payload_len > 0u) {
		memcpy(dc->page.payload[slot_idx], payload_in, payload_len);
	} else if (op == GHCI_CMD_DISP_QUERY_STATE) {
		memset(dc->page.payload[slot_idx], 0, sizeof(GhciDisplayState));
	} else if (op == GHCI_CMD_DISP_I2C_XFER) {
		memset(dc->page.payload[slot_idx], 0,
		       sizeof(GhciDisplayI2cBufHeader));
	}
	if (op == GHCI_CMD_DISP_SET_MODE && payload_in != NULL) {
		GhciDisplayModeDesc *md;

		md = (GhciDisplayModeDesc *)dc->page.payload[slot_idx];
		md->status = GHCI_DISP_MODE_STATUS_UNWRITTEN;
	}

	memset(cmds, 0, sizeof(cmds));
	cmds[0].dc = d;
	cmds[0].flags = flags;
	cmds[0].comp_val = comp_val;
	cmds[0].comp_ptr = &dc->page.comp[slot_idx];
	cmds[0].payload_ptr = dc->page.payload[slot_idx];
	cmds[0].slot_idx = (int)slot_idx;

	if (op == GHCI_CMD_DISP_SET) {
		cmds[0].kind = GHCI_MCMD_DISP_SET;
	} else if (op == GHCI_CMD_DISP_SET_MODE) {
		cmds[0].kind = GHCI_MCMD_DISP_SET_MODE;
	} else if (op == GHCI_CMD_DISP_QUERY_STATE) {
		cmds[0].kind = GHCI_MCMD_QUERY_STATE;
	} else if (op == GHCI_CMD_DISP_EVENT_SETUP) {
		cmds[0].kind = GHCI_MCMD_EVENT_SETUP;
		cmds[0].ev_enable = (flags & GHCI_DISP_EVENT_FLAG_ENABLE) != 0u;
		cmds[0].ev_ring = cmds[0].ev_enable ? dc->page.event : NULL;
		cmds[0].ev_cap = cmds[0].ev_enable ? GHCI_MODEL_EVENTS : 0u;
		cmds[0].ev_mask = cmds[0].ev_enable ?
				  (GHCI_DISP_EVENT_MASK_VSYNC |
				   GHCI_DISP_EVENT_MASK_HOTPLUG |
				   GHCI_DISP_EVENT_MASK_UNDERFLOW |
				   GHCI_DISP_EVENT_MASK_DISP_ERROR) : 0u;
		if (cmds[0].ev_enable)
			memset(dc->page.event, 0, sizeof(dc->page.event));
	} else if (op == GHCI_CMD_DISP_I2C_XFER) {
		cmds[0].kind = GHCI_MCMD_I2C_XFER;
		cmds[0].duration_ns = i2c_dur_ns;
		cmds[0].i2c_status = i2c_status;
		cmds[0].xfer_bytes = i2c_bytes;
	}

	cmds[1].kind = GHCI_MCMD_FENCE;
	cmds[1].dc = d;
	cmds[1].slot_idx = -1;
	cmds[1].fence_val = fence;

	rc = sim_emit_ring(drv, cmds, 2u, slot->restore);
	if (rc != 0) {
		ghci_slot_undo(slot, &dc->o, drv->now_ns);
		if (emit_err_out != NULL)
			*emit_err_out = rc;
		return GHCI_RES_CANCELLED;
	}

	drv->fence_emitted = fence;
	drv->dsq.ctrl++;
	SIM_CHECK_RET(drv, drv->dsq.ctrl <= SIM_DSQ_CTRL_LIM,
		      "driver Control DSQ count exceeds limit", GHCI_RES_GONE);
	sim_trace(drv, d, TR_CTRL_ISSUE, (uint16_t)slot_idx, op, flags);
	sim_update_watch(drv, d, false);
	return GHCI_RES_OK;
}

/* Finishes a completed non-async Control command on slot_idx. */
static enum ghci_res
sim_dc_ctrl_poll_done(struct sim_drv *drv, uint32_t d, uint32_t slot_idx,
		      void *payload_out, uint32_t payload_len,
		      uint64_t *word_out)
{
	struct sim_dc *dc;
	struct ghci_slot *slot;
	enum ghci_res res;

	dc = &drv->dc[d];
	slot = &dc->slot[slot_idx];

	if (slot->st == GHCI_SLOT_DONE) {
		uint64_t w;

		w = slot->word;
		if (payload_out != NULL && payload_len > 0u)
			memcpy(payload_out, dc->page.payload[slot_idx],
			       payload_len);
		if (word_out != NULL)
			*word_out = w;
		res = ghci_slot_take(slot);
		sim_trace(drv, d, TR_CTRL_DONE, (uint16_t)slot_idx,
			  slot->op, (uint32_t)res);
		sim_update_watch(drv, d, false);
		return res;
	}

	if (dc->o.life != GHCI_LIFE_RUN || dc->o.wedged) {
		ghci_slot_abandon(slot);
		sim_update_watch(drv, d, false);
		return GHCI_RES_GONE;
	}

	return GHCI_RES_WAIT;
}

/* Translates SET_MODE completion + descriptor status into a sequence result. */
static enum ghci_res
sim_decode_set_mode_res(enum ghci_res raw, const GhciDisplayModeDesc *md)
{
	if (raw == GHCI_RES_CANCELLED || raw == GHCI_RES_GONE ||
	    raw == GHCI_RES_TIMEOUT)
		return raw;

	if (md->status == GHCI_DISP_MODE_STATUS_OK)
		return GHCI_RES_OK;
	if (md->status == GHCI_DISP_MODE_STATUS_UNSUPPORTED ||
	    md->status == GHCI_DISP_MODE_STATUS_INVALID_DESC)
		return GHCI_RES_REJECTED;
	if (md->status == GHCI_DISP_MODE_STATUS_ENABLED)
		return GHCI_RES_BADSTATE;
	if (md->status == GHCI_DISP_MODE_STATUS_CANCELLED)
		return GHCI_RES_CANCELLED;

	/* Output buffer write failed (status stayed 0xFFFFFFFF). */
	return GHCI_RES_TIMEOUT;
}

/* Helper to apply ghci_seq_step and track CLEAR_OK requeue authorization. */
static enum ghci_seq_cmd
sim_seq_step_wrap(struct sim_drv *drv, uint32_t d, enum ghci_res res)
{
	struct sim_dc *dc;
	struct ghci_act act;
	enum ghci_seq_cmd prev_at;
	enum ghci_seq_cmd next;

	dc = &drv->dc[d];
	prev_at = dc->seq.at;
	memset(&act, 0, sizeof(act));
	next = ghci_seq_step(&dc->seq, res, &dc->o, drv->now_ns, &act);
	if (prev_at == GHCI_SEQ_CLEAR && res == GHCI_RES_OK &&
	    !dc->o.wedged && dc->o.life == GHCI_LIFE_RUN) {
		dc->allow_requeue[0] = true;
		dc->allow_requeue[1] = true;
		dc->vbl_track_active = false;
	}
	sim_run_act(drv, d, &act, false);
	return next;
}

/* ---- Watch, dark timer, and push work ---- */

static void
sim_dc_run_watch(struct sim_drv *drv, uint32_t d)
{
	struct sim_dc *dc;
	bool waiting_decode;
	int pl;
	int s;

	dc = &drv->dc[d];
	dc->watch_pending = false;

	/* Check ring decode progress via ghci_stall_step. */
	waiting_decode = false;
	for (pl = 0; pl < GHCI_PL_NUM; pl++) {
		if (dc->o.pl[pl].st == GHCI_PL_QUEUED &&
		    ghci_out_current(&dc->o, dc->o.pl[pl].epoch))
			waiting_decode = true;
	}
	for (s = 0; s < 2; s++) {
		if (dc->slot[s].st == GHCI_SLOT_BUSY &&
		    dc->slot[s].deadline == 0u &&
		    ghci_out_current(&dc->o, dc->slot[s].epoch))
			waiting_decode = true;
	}

	if (!drv->hw.faulted && !dc->o.in_reset && !dc->o.wedged &&
	    dc->o.life == GHCI_LIFE_RUN) {
		if (ghci_stall_step(&dc->stall, waiting_decode,
				    drv->hw.rptr, drv->hw.fence_mem,
				    drv->now_ns, SIM_T_RING_STALL)) {
			drv->reset_requested = true;
			drv->reset_request_count++;
			dc->stall.armed = false;
		}
	} else {
		dc->stall.armed = false;
	}

	/* Try to issue async PROBE QUERY_STATE if wanted and ctrl_mutex is free. */
	if (dc->o.probe == GHCI_PROBE_WANTED && !dc->o.in_reset &&
	    dc->mutex_owner == MO_NONE && !drv->hw.faulted &&
	    drv->hw.running && drv->dsq.ctrl < SIM_DSQ_CTRL_LIM) {
		(void)sim_dc_ctrl_try_issue(drv, d, 1u,
					    GHCI_CMD_DISP_QUERY_STATE, 0u,
					    NULL, 0u, true, false, 0u,
					    0u, 0u, 0u, NULL);
	}

	sim_update_watch(drv, d, false);
}

static void
sim_dc_run_dark_tick(struct sim_drv *drv, uint32_t d)
{
	struct sim_dc *dc;
	struct ghci_act act;
	uint32_t before_vbl;
	bool again;

	dc = &drv->dc[d];
	sim_act_init(&act);
	before_vbl = dc->o.vbl_count;
	again = ghci_out_dark_tick(&dc->o, drv->now_ns, &act);
	if (dc->o.vbl_count != before_vbl) {
		SIM_CHECK(drv, dc->o.vbl_ns == drv->now_ns,
			  "vbl_ns not updated on dark_tick");
	}
	sim_run_act(drv, d, &act, false);

	if (again) {
		dc->dark_timer_on = true;
		dc->dark_timer_at_ns = drv->now_ns + dc->o.frame_ns;
	} else {
		dc->dark_timer_on = false;
		dc->dark_timer_at_ns = 0u;
	}
}

static void
sim_dc_run_push_work(struct sim_drv *drv, uint32_t d)
{
	drv->dc[d].push_work_pending = false;
	(void)sim_dc_push(drv, d, 0u);
}

/* ---- User modeset runner (atomic_enable / atomic_disable) ---- */

static void
sim_modeset_drop_pending_want(struct sim_drv *drv, struct sim_modeset_op *ms)
{
	if (!ms->has_pending_want)
		return;
	sim_put_img_ref(drv, ms->pending_want.img[GHCI_PL_PRIM].ref);
	sim_put_img_ref(drv, ms->pending_want.img[GHCI_PL_CURS].ref);
	ghci_img_clear(&ms->pending_want.img[GHCI_PL_PRIM]);
	ghci_img_clear(&ms->pending_want.img[GHCI_PL_CURS]);
	ms->has_pending_want = false;
}

static void
sim_request_modeset(struct sim_drv *drv, uint32_t d,
		    const struct ghci_want *want)
{
	struct sim_dc *dc;

	dc = &drv->dc[d];
	if (dc->ms.st != MS_IDLE) {
		/* Ignore overlapping modeset if one is already running. */
		sim_put_img_ref(drv, want->img[GHCI_PL_PRIM].ref);
		sim_put_img_ref(drv, want->img[GHCI_PL_CURS].ref);
		return;
	}

	sim_modeset_drop_pending_want(drv, &dc->ms);
	dc->ms.pending_want = *want;
	dc->ms.has_pending_want = true;
	dc->ms.kind = want->on ? GHCI_SEQ_LIGHT : GHCI_SEQ_DARKEN;
	dc->ms.st = MS_WAIT_PROG;
	dc->ms.ctrl_issued = false;
	dc->ms.room_deadline = 0u;
	sim_trace(drv, d, TR_MODESET_START, (uint16_t)(want->on ? 1u : 0u),
		  want->mode.pixel_clock_khz, (uint32_t)want->need_scdc);
}

static void
sim_modeset_finish(struct sim_drv *drv, uint32_t d, bool ok)
{
	struct sim_dc *dc;
	struct ghci_act act;

	dc = &drv->dc[d];
	if (dc->mutex_owner == MO_MODESET)
		dc->mutex_owner = MO_NONE;

	if (!ok && dc->seq.bad_mode)
		dc->link_bad = true;
	if (!ok && (dc->seq.bad_mode || dc->seq.failing))
		dc->seq_failed_permanent = true;
	else if (ok) {
		dc->seq_failed_permanent = false;
		dc->link_bad = false;
	}

	memset(&act, 0, sizeof(act));
	ghci_out_prog_end(&dc->o, &dc->seq, drv->now_ns, &act);
	sim_run_act(drv, d, &act, false);
	dc->ms.st = MS_IDLE;
	dc->ms.ctrl_issued = false;
	sim_trace(drv, d, TR_MODESET_END, (uint16_t)(ok ? 1u : 0u),
		  (uint32_t)dc->seq.at, (uint32_t)dc->seq.gone);
}

static void
sim_step_modeset(struct sim_drv *drv, uint32_t d)
{
	struct sim_dc *dc;
	struct sim_modeset_op *ms;
	enum ghci_res r;

	dc = &drv->dc[d];
	ms = &dc->ms;
	if (ms->st == MS_IDLE)
		return;

	switch (ms->st) {
	case MS_WAIT_PROG: {
		struct ghci_act act;
		uint32_t ch;

		r = ghci_out_prog_begin(&dc->o, &dc->seq, false);
		if (r == GHCI_RES_WAIT)
			return;

		/* Write want on both OK and GONE under the same lock hold. */
		memset(&act, 0, sizeof(act));
		ch = GHCI_CH_MODE | GHCI_CH_PRIM | GHCI_CH_CURS | GHCI_CH_POS;
		(void)ghci_out_set_want(&dc->o, &ms->pending_want, ch, NULL,
					drv->now_ns, &act);
		ms->has_pending_want = false;
		dc->seq_failed_permanent = false;
		dc->link_bad = false;
		sim_run_act(drv, d, &act, false);

		if (r == GHCI_RES_GONE) {
			ms->st = MS_IDLE;
			sim_trace(drv, d, TR_MODESET_END, 2u, 0u, 0u);
			return;
		}

		dc->seq.kind = ms->kind;
		dc->seq.nested = false;
		dc->seq.in_restore = false;
		(void)ghci_seq_start(&dc->seq, &dc->o);
		ms->st = MS_SEQ_CMD;
		return;
	}

	case MS_SEQ_CMD: {
		enum ghci_seq_cmd cmd;

		cmd = dc->seq.at;
		if (cmd == GHCI_SEQ_DONE) {
			sim_modeset_finish(drv, d, true);
			return;
		}
		if (cmd == GHCI_SEQ_FAIL) {
			sim_modeset_finish(drv, d, false);
			return;
		}
		if (cmd == GHCI_SEQ_RETRY) {
			ms->st = MS_WAIT_RETRY;
			return;
		}
		if (cmd == GHCI_SEQ_YIELD) {
			ms->enable_epoch = dc->seq.epoch;
			ms->scdc_done_at = drv->now_ns +
					   (dc->o.want.need_scdc || dc->scdc_on ?
					    2000000ULL : 0ULL);
			ms->st = MS_SCDC;
			return;
		}
		if (cmd == GHCI_SEQ_FLIPS) {
			ms->st = MS_WAIT_FLIPS;
			return;
		}

		/* Control commands: CLEAR (S1), MODE (S3), ON (S5), QUERY (S6). */
		if (cmd == GHCI_SEQ_CLEAR) {
			ms->ctrl_op = GHCI_CMD_DISP_SET;
			ms->ctrl_flags = GHCI_DISP_SET_FLAG_RESET;
		} else if (cmd == GHCI_SEQ_MODE) {
			ms->ctrl_op = GHCI_CMD_DISP_SET_MODE;
			ms->ctrl_flags = 0u;
		} else if (cmd == GHCI_SEQ_ON) {
			ms->ctrl_op = GHCI_CMD_DISP_SET;
			ms->ctrl_flags = GHCI_DISP_SET_FLAG_ENABLE;
		} else if (cmd == GHCI_SEQ_QUERY) {
			ms->ctrl_op = GHCI_CMD_DISP_QUERY_STATE;
			ms->ctrl_flags = 0u;
		}
		ms->ctrl_issued = false;
		ms->room_deadline = 0u;
		ms->st = MS_WAIT_CTRL;
		return;
	}

	case MS_WAIT_CTRL: {
		if (!ms->ctrl_issued) {
			const void *pin_p;
			uint32_t pin_len;

			if (dc->o.life != GHCI_LIFE_RUN || dc->o.wedged) {
				if (dc->mutex_owner == MO_MODESET)
					dc->mutex_owner = MO_NONE;
				(void)sim_seq_step_wrap(drv, d, GHCI_RES_GONE);
				ms->st = MS_SEQ_CMD;
				return;
			}
			if (dc->mutex_owner != MO_NONE &&
			    dc->mutex_owner != MO_MODESET)
				return;
			dc->mutex_owner = MO_MODESET;

			pin_p = (ms->ctrl_op == GHCI_CMD_DISP_SET_MODE) ?
				(const void *)&dc->o.want.mode : NULL;
			pin_len = (ms->ctrl_op == GHCI_CMD_DISP_SET_MODE) ?
				  (uint32_t)sizeof(dc->o.want.mode) : 0u;

			r = sim_dc_ctrl_try_issue(drv, d, 1u, ms->ctrl_op,
						  ms->ctrl_flags, pin_p,
						  pin_len, false, true,
						  dc->seq.epoch, 0u, 0u, 0u,
						  NULL);
			if (r == GHCI_RES_WAIT) {
				/* Wait without limit for gate/slot; 2 s for DSQ room. */
				if (ghci_slot_may_issue(&dc->slot[1], &dc->o) ==
				    GHCI_RES_OK &&
				    drv->dsq.ctrl >= SIM_DSQ_CTRL_LIM) {
					if (ms->room_deadline == 0u) {
						ms->room_deadline =
							drv->now_ns +
							SIM_T_CTRL_ROOM;
					} else if (drv->now_ns >=
						   ms->room_deadline) {
						dc->mutex_owner = MO_NONE;
						(void)sim_seq_step_wrap(
							drv, d,
							GHCI_RES_TIMEOUT);
						ms->st = MS_SEQ_CMD;
					}
				} else {
					ms->room_deadline = 0u;
				}
				return;
			}
			ms->room_deadline = 0u;
			if (r != GHCI_RES_OK) {
				dc->mutex_owner = MO_NONE;
				(void)sim_seq_step_wrap(drv, d, r);
				ms->st = MS_SEQ_CMD;
				return;
			}
			ms->ctrl_issued = true;
			return;
		}

		/* Poll for completion of slot 1. */
		if (ms->ctrl_op == GHCI_CMD_DISP_SET_MODE) {
			GhciDisplayModeDesc md;

			r = sim_dc_ctrl_poll_done(drv, d, 1u, &md,
						  (uint32_t)sizeof(md), NULL);
			if (r == GHCI_RES_WAIT)
				return;
			dc->mutex_owner = MO_NONE;
			r = sim_decode_set_mode_res(r, &md);
			(void)sim_seq_step_wrap(drv, d, r);
			ms->st = MS_SEQ_CMD;
			return;
		}

		if (ms->ctrl_op == GHCI_CMD_DISP_QUERY_STATE) {
			GhciDisplayState st;

			r = sim_dc_ctrl_poll_done(drv, d, 1u, &st,
						  (uint32_t)sizeof(st), NULL);
			if (r == GHCI_RES_WAIT)
				return;
			dc->mutex_owner = MO_NONE;
			if (r == GHCI_RES_OK) {
				if (st.struct_bytes !=
				    GHCI_DISP_STATE_BASE_BYTES) {
					r = GHCI_RES_TIMEOUT;
				} else {
					struct ghci_act act;

					memset(&act, 0, sizeof(act));
					dc->connected =
						(st.state_flags &
						 GHCI_DISP_STATE_CONNECTED) != 0u;
					ghci_out_resolve(&dc->o, &dc->slot[1],
							 &st, GHCI_WHY_BASE,
							 drv->now_ns, &act);
					sim_run_act(drv, d, &act, false);
				}
			}
			(void)sim_seq_step_wrap(drv, d, r);
			ms->st = MS_SEQ_CMD;
			return;
		}

		r = sim_dc_ctrl_poll_done(drv, d, 1u, NULL, 0u, NULL);
		if (r == GHCI_RES_WAIT)
			return;
		dc->mutex_owner = MO_NONE;
		(void)sim_seq_step_wrap(drv, d, r);
		ms->st = MS_SEQ_CMD;
		return;
	}

	case MS_WAIT_FLIPS: {
		int rc;

		r = ghci_seq_flips(&dc->seq, &dc->o);
		if (r == GHCI_RES_WAIT) {
			rc = sim_dc_push(drv, d, GHCI_WHO_SEQ);
			if (rc != 0) {
				(void)sim_seq_step_wrap(drv, d,
							GHCI_RES_CANCELLED);
				ms->st = MS_SEQ_CMD;
			}
			return;
		}
		(void)sim_seq_step_wrap(drv, d, r);
		ms->st = MS_SEQ_CMD;
		return;
	}

	case MS_SCDC: {
		if (drv->now_ns < ms->scdc_done_at)
			return;
		dc->scdc_on = dc->o.want.need_scdc;
		if (dc->o.settled_epoch != ms->enable_epoch)
			(void)sim_seq_step_wrap(drv, d, GHCI_RES_CANCELLED);
		else
			(void)sim_seq_step_wrap(drv, d, GHCI_RES_OK);
		ms->st = MS_SEQ_CMD;
		return;
	}

	case MS_WAIT_RETRY: {
		if (!ghci_seq_may_retry(&dc->seq, &dc->o))
			return;
		(void)ghci_seq_start(&dc->seq, &dc->o);
		ms->st = MS_SEQ_CMD;
		return;
	}

	default:
		break;
	}
}

/* ---- Heal work runner ---- */

static void
sim_heal_finish(struct sim_drv *drv, uint32_t d, bool schedule_long_heal)
{
	struct sim_dc *dc;
	struct ghci_act act;

	dc = &drv->dc[d];
	if (dc->mutex_owner == MO_HEAL)
		dc->mutex_owner = MO_NONE;
	if (schedule_long_heal && dc->o.life == GHCI_LIFE_RUN && !dc->o.wedged)
		dc->o.heal_at = drv->now_ns + GHCI_T_HEAL_LONG;

	memset(&act, 0, sizeof(act));
	ghci_out_prog_end(&dc->o, &dc->seq, drv->now_ns, &act);
	sim_run_act(drv, d, &act, false);
	dc->heal.st = HEAL_IDLE;
	dc->heal.ctrl_issued = false;
}

static void
sim_step_heal(struct sim_drv *drv, uint32_t d)
{
	struct sim_dc *dc;
	struct sim_heal_op *h;
	enum ghci_res r;

	dc = &drv->dc[d];
	h = &dc->heal;

	if (h->st == HEAL_IDLE) {
		struct ghci_act act;

		if (!dc->heal_work_pending)
			return;
		dc->heal_work_pending = false;

		if (ghci_out_prog_begin(&dc->o, &dc->seq, true) != GHCI_RES_OK)
			return;

		memset(&act, 0, sizeof(act));
		ghci_out_mark(&dc->o, GHCI_MARK_UNWEDGE, 0u, drv->now_ns, &act);
		sim_run_act(drv, d, &act, false);

		dc->stats_heals++;
		h->tries = 0u;
		h->has_active_mode = false;
		h->ctrl_issued = false;
		h->room_deadline = 0u;
		h->st = HEAL_QUERY_ISSUE;
		sim_trace(drv, d, TR_HEAL_START, 0u, 0u, 0u);
		return;
	}

	switch (h->st) {
	case HEAL_QUERY_ISSUE: {
		if (dc->o.life != GHCI_LIFE_RUN || dc->o.wedged) {
			dc->seq.gone = true;
			sim_heal_finish(drv, d, false);
			return;
		}
		if (dc->mutex_owner != MO_NONE && dc->mutex_owner != MO_HEAL)
			return;
		dc->mutex_owner = MO_HEAL;

		r = sim_dc_ctrl_try_issue(drv, d, 1u, GHCI_CMD_DISP_QUERY_STATE,
					  0u, NULL, 0u, false, false, 0u,
					  0u, 0u, 0u, NULL);
		if (r == GHCI_RES_WAIT) {
			if (ghci_slot_may_issue(&dc->slot[1], &dc->o) ==
			    GHCI_RES_OK &&
			    drv->dsq.ctrl >= SIM_DSQ_CTRL_LIM) {
				if (h->room_deadline == 0u) {
					h->room_deadline =
						drv->now_ns + SIM_T_CTRL_ROOM;
				} else if (drv->now_ns >= h->room_deadline) {
					struct ghci_act act;

					memset(&act, 0, sizeof(act));
					ghci_out_mark(&dc->o, GHCI_MARK_WEDGE,
						      0u, drv->now_ns, &act);
					sim_run_act(drv, d, &act, false);
					dc->seq.gone = true;
					sim_heal_finish(drv, d, false);
				}
			} else {
				h->room_deadline = 0u;
			}
			return;
		}
		h->room_deadline = 0u;
		if (r == GHCI_RES_CANCELLED) {
			dc->mutex_owner = MO_NONE;
			h->tries++;
			if (h->tries > GHCI_SEQ_TRIES) {
				sim_heal_finish(drv, d, true);
				return;
			}
			h->wait_epoch = dc->o.settled_epoch;
			h->st = HEAL_WAIT_RESET_RETRY;
			return;
		}
		if (r != GHCI_RES_OK) {
			dc->seq.gone = true;
			sim_heal_finish(drv, d, false);
			return;
		}
		h->st = HEAL_QUERY_WAIT;
		return;
	}

	case HEAL_QUERY_WAIT: {
		GhciDisplayState st;
		enum ghci_hw_st prev_hw;
		enum ghci_pl_st prev_st[GHCI_PL_NUM];
		uint32_t prev_ng[GHCI_PL_NUM];
		struct ghci_act act;
		int pl;

		r = sim_dc_ctrl_poll_done(drv, d, 1u, &st,
					  (uint32_t)sizeof(st), NULL);
		if (r == GHCI_RES_WAIT)
			return;
		dc->mutex_owner = MO_NONE;
		if (r == GHCI_RES_CANCELLED) {
			h->tries++;
			if (h->tries > GHCI_SEQ_TRIES) {
				sim_heal_finish(drv, d, true);
				return;
			}
			h->wait_epoch = dc->o.settled_epoch;
			h->st = HEAL_WAIT_RESET_RETRY;
			return;
		}
		if (r != GHCI_RES_OK ||
		    st.struct_bytes != GHCI_DISP_STATE_BASE_BYTES) {
			if (r == GHCI_RES_OK) {
				memset(&act, 0, sizeof(act));
				ghci_out_mark(&dc->o, GHCI_MARK_WEDGE, 0u,
					      drv->now_ns, &act);
				sim_run_act(drv, d, &act, false);
			}
			dc->seq.gone = true;
			sim_heal_finish(drv, d, false);
			return;
		}

		prev_hw = dc->o.hw;
		for (pl = 0; pl < GHCI_PL_NUM; pl++) {
			prev_st[pl] = dc->o.pl[pl].st;
			prev_ng[pl] = dc->o.pl[pl].next_gen;
		}
		memset(&act, 0, sizeof(act));
		ghci_out_resolve(&dc->o, &dc->slot[1], &st, GHCI_WHY_HEAL,
				 drv->now_ns, &act);
		dc->vbl_track_active = false;
		sim_mark_requeue_from_resolve(dc, prev_hw, prev_st, prev_ng);
		sim_run_act(drv, d, &act, false);

		if (dc->o.wedged || dc->o.life != GHCI_LIFE_RUN) {
			dc->seq.gone = true;
			sim_heal_finish(drv, d, false);
			return;
		}

		h->active_mode = st.active_mode;
		h->has_active_mode = true;
		dc->connected = (st.state_flags & GHCI_DISP_STATE_CONNECTED) != 0u;

		if (dc->o.ring_bad ||
		    (st.event_status & GHCI_DISP_EVENT_RING_ENABLED) == 0u) {
			h->room_deadline = 0u;
			h->st = HEAL_EV_OFF_ISSUE;
		} else {
			h->st = HEAL_GOAL_DISPATCH;
		}
		return;
	}

	case HEAL_EV_OFF_ISSUE:
	case HEAL_EV_ON_ISSUE: {
		bool on;

		on = (h->st == HEAL_EV_ON_ISSUE);
		if (dc->o.life != GHCI_LIFE_RUN || dc->o.wedged) {
			dc->seq.gone = true;
			sim_heal_finish(drv, d, false);
			return;
		}
		if (dc->mutex_owner != MO_NONE && dc->mutex_owner != MO_HEAL)
			return;
		dc->mutex_owner = MO_HEAL;

		r = sim_dc_ctrl_try_issue(drv, d, 1u, GHCI_CMD_DISP_EVENT_SETUP,
					  on ? GHCI_DISP_EVENT_FLAG_ENABLE : 0u,
					  NULL, 0u, false, false, 0u,
					  0u, 0u, 0u, NULL);
		if (r == GHCI_RES_WAIT) {
			if (ghci_slot_may_issue(&dc->slot[1], &dc->o) ==
			    GHCI_RES_OK &&
			    drv->dsq.ctrl >= SIM_DSQ_CTRL_LIM) {
				if (h->room_deadline == 0u) {
					h->room_deadline =
						drv->now_ns + SIM_T_CTRL_ROOM;
				} else if (drv->now_ns >= h->room_deadline) {
					struct ghci_act act;

					memset(&act, 0, sizeof(act));
					ghci_out_mark(&dc->o, GHCI_MARK_WEDGE,
						      0u, drv->now_ns, &act);
					sim_run_act(drv, d, &act, false);
					dc->seq.gone = true;
					sim_heal_finish(drv, d, false);
				}
			} else {
				h->room_deadline = 0u;
			}
			return;
		}
		h->room_deadline = 0u;
		if (r == GHCI_RES_CANCELLED) {
			dc->mutex_owner = MO_NONE;
			h->tries++;
			if (h->tries > GHCI_SEQ_TRIES) {
				sim_heal_finish(drv, d, true);
				return;
			}
			h->wait_epoch = dc->o.settled_epoch;
			h->st = HEAL_WAIT_RESET_RETRY;
			return;
		}
		if (r != GHCI_RES_OK) {
			dc->seq.gone = true;
			sim_heal_finish(drv, d, false);
			return;
		}
		h->st = on ? HEAL_EV_ON_WAIT : HEAL_EV_OFF_WAIT;
		return;
	}

	case HEAL_EV_OFF_WAIT:
	case HEAL_EV_ON_WAIT: {
		bool on;
		uint64_t word;

		on = (h->st == HEAL_EV_ON_WAIT);
		word = 0u;
		r = sim_dc_ctrl_poll_done(drv, d, 1u, NULL, 0u, &word);
		if (r == GHCI_RES_WAIT)
			return;
		dc->mutex_owner = MO_NONE;
		if (r == GHCI_RES_CANCELLED) {
			h->tries++;
			if (h->tries > GHCI_SEQ_TRIES) {
				sim_heal_finish(drv, d, true);
				return;
			}
			h->wait_epoch = dc->o.settled_epoch;
			h->st = HEAL_WAIT_RESET_RETRY;
			return;
		}
		if (r != GHCI_RES_OK) {
			dc->seq.gone = true;
			sim_heal_finish(drv, d, false);
			return;
		}
		if (!on) {
			dc->ev_base = 0u;
			h->room_deadline = 0u;
			h->st = HEAL_EV_ON_ISSUE;
		} else {
			uint64_t base;

			base = word & GHCI_DISP_COMP_VAL_MASK;
			dc->ev_base = (base == 0u) ? 1u : base;
			dc->ev_next = dc->ev_base;
			dc->vbl_track_active = false;
			dc->o.ring_bad = false;
			h->st = HEAL_GOAL_DISPATCH;
		}
		return;
	}

	case HEAL_GOAL_DISPATCH: {
		enum ghci_goal goal;

		goal = ghci_out_goal(&dc->o,
				     h->has_active_mode ?
				     &h->active_mode : NULL,
				     true);
		if (goal == GHCI_GOAL_NONE) {
			sim_heal_finish(drv, d, false);
			return;
		}
		if (goal == GHCI_GOAL_PUSH) {
			struct ghci_act act;

			memset(&act, 0, sizeof(act));
			ghci_out_mark(&dc->o, GHCI_MARK_ON_OK, 0u, drv->now_ns,
				      &act);
			sim_run_act(drv, d, &act, false);
			/* prog_end drops programming and sets KICK if work remains. */
			sim_heal_finish(drv, d, false);
			return;
		}
		if (goal == GHCI_GOAL_LINK_BAD) {
			dc->link_bad = true;
			dc->seq.kind = GHCI_SEQ_DARKEN;
			dc->seq.nested = true;
			dc->seq.in_restore = false;
			(void)ghci_seq_start(&dc->seq, &dc->o);
			h->st = HEAL_SEQ_CMD;
			return;
		}

		dc->seq.kind = (goal == GHCI_GOAL_DARKEN) ?
			       GHCI_SEQ_DARKEN : GHCI_SEQ_LIGHT;
		dc->seq.nested = true;
		dc->seq.in_restore = false;
		(void)ghci_seq_start(&dc->seq, &dc->o);
		h->st = HEAL_SEQ_CMD;
		return;
	}

	case HEAL_SEQ_CMD: {
		enum ghci_seq_cmd cmd;

		cmd = dc->seq.at;
		if (cmd == GHCI_SEQ_DONE) {
			if (dc->link_bad) {
				struct ghci_act act;

				memset(&act, 0, sizeof(act));
				ghci_out_mark(&dc->o, GHCI_MARK_DARK, 0u,
					      drv->now_ns, &act);
				sim_run_act(drv, d, &act, false);
			} else {
				dc->seq_failed_permanent = false;
			}
			sim_heal_finish(drv, d, false);
			return;
		}
		if (cmd == GHCI_SEQ_FAIL) {
			if (dc->seq.bad_mode)
				dc->link_bad = true;
			if (dc->seq.bad_mode || dc->seq.failing)
				dc->seq_failed_permanent = true;
			sim_heal_finish(drv, d, false);
			return;
		}
		if (cmd == GHCI_SEQ_RETRY) {
			h->st = HEAL_SEQ_WAIT_RETRY;
			return;
		}
		if (cmd == GHCI_SEQ_FLIPS) {
			h->st = HEAL_SEQ_WAIT_FLIPS;
			return;
		}

		if (cmd == GHCI_SEQ_CLEAR) {
			h->ctrl_op = GHCI_CMD_DISP_SET;
			h->ctrl_flags = GHCI_DISP_SET_FLAG_RESET;
		} else if (cmd == GHCI_SEQ_MODE) {
			h->ctrl_op = GHCI_CMD_DISP_SET_MODE;
			h->ctrl_flags = 0u;
		} else if (cmd == GHCI_SEQ_ON) {
			h->ctrl_op = GHCI_CMD_DISP_SET;
			h->ctrl_flags = GHCI_DISP_SET_FLAG_ENABLE;
		} else if (cmd == GHCI_SEQ_QUERY) {
			h->ctrl_op = GHCI_CMD_DISP_QUERY_STATE;
			h->ctrl_flags = 0u;
		}
		h->ctrl_issued = false;
		h->room_deadline = 0u;
		h->st = HEAL_SEQ_WAIT_CTRL;
		return;
	}

	case HEAL_SEQ_WAIT_CTRL: {
		if (!h->ctrl_issued) {
			const void *pin_p;
			uint32_t pin_len;

			if (dc->o.life != GHCI_LIFE_RUN || dc->o.wedged) {
				if (dc->mutex_owner == MO_HEAL)
					dc->mutex_owner = MO_NONE;
				(void)sim_seq_step_wrap(drv, d, GHCI_RES_GONE);
				h->st = HEAL_SEQ_CMD;
				return;
			}
			if (dc->mutex_owner != MO_NONE &&
			    dc->mutex_owner != MO_HEAL)
				return;
			dc->mutex_owner = MO_HEAL;

			pin_p = (h->ctrl_op == GHCI_CMD_DISP_SET_MODE) ?
				(const void *)&dc->o.want.mode : NULL;
			pin_len = (h->ctrl_op == GHCI_CMD_DISP_SET_MODE) ?
				  (uint32_t)sizeof(dc->o.want.mode) : 0u;

			r = sim_dc_ctrl_try_issue(drv, d, 1u, h->ctrl_op,
						  h->ctrl_flags, pin_p,
						  pin_len, false, true,
						  dc->seq.epoch, 0u, 0u, 0u,
						  NULL);
			if (r == GHCI_RES_WAIT) {
				if (ghci_slot_may_issue(&dc->slot[1], &dc->o) ==
				    GHCI_RES_OK &&
				    drv->dsq.ctrl >= SIM_DSQ_CTRL_LIM) {
					if (h->room_deadline == 0u) {
						h->room_deadline =
							drv->now_ns +
							SIM_T_CTRL_ROOM;
					} else if (drv->now_ns >=
						   h->room_deadline) {
						dc->mutex_owner = MO_NONE;
						(void)sim_seq_step_wrap(
							drv, d,
							GHCI_RES_TIMEOUT);
						h->st = HEAL_SEQ_CMD;
					}
				} else {
					h->room_deadline = 0u;
				}
				return;
			}
			h->room_deadline = 0u;
			if (r != GHCI_RES_OK) {
				dc->mutex_owner = MO_NONE;
				(void)sim_seq_step_wrap(drv, d, r);
				h->st = HEAL_SEQ_CMD;
				return;
			}
			h->ctrl_issued = true;
			return;
		}

		if (h->ctrl_op == GHCI_CMD_DISP_SET_MODE) {
			GhciDisplayModeDesc md;

			r = sim_dc_ctrl_poll_done(drv, d, 1u, &md,
						  (uint32_t)sizeof(md), NULL);
			if (r == GHCI_RES_WAIT)
				return;
			dc->mutex_owner = MO_NONE;
			r = sim_decode_set_mode_res(r, &md);
			(void)sim_seq_step_wrap(drv, d, r);
			h->st = HEAL_SEQ_CMD;
			return;
		}

		if (h->ctrl_op == GHCI_CMD_DISP_QUERY_STATE) {
			GhciDisplayState st;

			r = sim_dc_ctrl_poll_done(drv, d, 1u, &st,
						  (uint32_t)sizeof(st), NULL);
			if (r == GHCI_RES_WAIT)
				return;
			dc->mutex_owner = MO_NONE;
			if (r == GHCI_RES_OK) {
				if (st.struct_bytes !=
				    GHCI_DISP_STATE_BASE_BYTES) {
					r = GHCI_RES_TIMEOUT;
				} else {
					struct ghci_act act;

					memset(&act, 0, sizeof(act));
					ghci_out_resolve(&dc->o, &dc->slot[1],
							 &st, GHCI_WHY_BASE,
							 drv->now_ns, &act);
					sim_run_act(drv, d, &act, false);
				}
			}
			(void)sim_seq_step_wrap(drv, d, r);
			h->st = HEAL_SEQ_CMD;
			return;
		}

		r = sim_dc_ctrl_poll_done(drv, d, 1u, NULL, 0u, NULL);
		if (r == GHCI_RES_WAIT)
			return;
		dc->mutex_owner = MO_NONE;
		(void)sim_seq_step_wrap(drv, d, r);
		h->st = HEAL_SEQ_CMD;
		return;
	}

	case HEAL_SEQ_WAIT_FLIPS: {
		int rc;

		r = ghci_seq_flips(&dc->seq, &dc->o);
		if (r == GHCI_RES_WAIT) {
			rc = sim_dc_push(drv, d, GHCI_WHO_SEQ);
			if (rc != 0) {
				(void)sim_seq_step_wrap(drv, d,
							GHCI_RES_CANCELLED);
				h->st = HEAL_SEQ_CMD;
			}
			return;
		}
		(void)sim_seq_step_wrap(drv, d, r);
		h->st = HEAL_SEQ_CMD;
		return;
	}

	case HEAL_SEQ_WAIT_RETRY: {
		if (!ghci_seq_may_retry(&dc->seq, &dc->o))
			return;
		(void)ghci_seq_start(&dc->seq, &dc->o);
		h->st = HEAL_SEQ_CMD;
		return;
	}

	case HEAL_WAIT_RESET_RETRY: {
		if (dc->o.life != GHCI_LIFE_RUN || dc->o.wedged) {
			dc->seq.gone = true;
			sim_heal_finish(drv, d, false);
			return;
		}
		if (!dc->o.in_reset && dc->o.settled_epoch > h->wait_epoch) {
			h->room_deadline = 0u;
			h->st = HEAL_QUERY_ISSUE;
		}
		return;
	}

	default:
		break;
	}
}

/* ---- I2C runner (acquires ctrl_mutex on slot 1) ---- */

static void
sim_start_i2c(struct sim_drv *drv, uint32_t d, uint64_t duration_ns,
	      uint64_t hold_mutex_ns, uint16_t status_in)
{
	struct sim_dc *dc;

	dc = &drv->dc[d];
	if (dc->i2c.st != I2C_IDLE)
		return;
	dc->i2c.st = I2C_WAIT_MUTEX;
	dc->i2c.duration_ns = duration_ns;
	dc->i2c.hold_until_ns = (hold_mutex_ns > 0u) ?
				(drv->now_ns + hold_mutex_ns) : 0u;
	dc->i2c.room_deadline = 0u;
	dc->i2c.status_in = status_in;
	dc->i2c.xfer_bytes = 16u;
	dc->i2c.retries = 0u;
	dc->i2c.completed_ok = false;
	dc->i2c.failed = false;
	sim_trace(drv, d, TR_I2C_START, status_in,
		  (uint32_t)(duration_ns / GHCI_MS),
		  (uint32_t)(hold_mutex_ns / GHCI_MS));
}

static void
sim_step_i2c(struct sim_drv *drv, uint32_t d)
{
	struct sim_dc *dc;
	struct sim_i2c_op *i2c;
	enum ghci_res r;

	dc = &drv->dc[d];
	i2c = &dc->i2c;
	if (i2c->st == I2C_IDLE)
		return;

	switch (i2c->st) {
	case I2C_WAIT_MUTEX: {
		if (dc->o.life != GHCI_LIFE_RUN || dc->o.wedged) {
			i2c->failed = true;
			i2c->st = I2C_IDLE;
			return;
		}
		if (dc->mutex_owner != MO_NONE)
			return;
		dc->mutex_owner = MO_I2C;
		i2c->room_deadline = 0u;
		i2c->st = I2C_ISSUE;
		return;
	}

	case I2C_ISSUE: {
		if (dc->o.life != GHCI_LIFE_RUN || dc->o.wedged) {
			dc->mutex_owner = MO_NONE;
			i2c->failed = true;
			i2c->st = I2C_IDLE;
			return;
		}
		if (i2c->hold_until_ns > 0u && i2c->duration_ns == 0u) {
			/* Pure long-mutex hold without issuing HW I2C. */
			i2c->st = I2C_HOLD_MUTEX;
			return;
		}
		r = sim_dc_ctrl_try_issue(drv, d, 1u, GHCI_CMD_DISP_I2C_XFER,
					  0u, NULL, 0u, false, false, 0u,
					  i2c->duration_ns, i2c->status_in,
					  i2c->xfer_bytes, NULL);
		if (r == GHCI_RES_WAIT) {
			if (ghci_slot_may_issue(&dc->slot[1], &dc->o) ==
			    GHCI_RES_OK &&
			    drv->dsq.ctrl >= SIM_DSQ_CTRL_LIM) {
				if (i2c->room_deadline == 0u) {
					i2c->room_deadline =
						drv->now_ns + SIM_T_CTRL_ROOM;
				} else if (drv->now_ns >= i2c->room_deadline) {
					/* I2C returns -EBUSY without wedging DC. */
					dc->mutex_owner = MO_NONE;
					i2c->failed = true;
					i2c->st = I2C_IDLE;
				}
			} else {
				i2c->room_deadline = 0u;
			}
			return;
		}
		i2c->room_deadline = 0u;
		if (r != GHCI_RES_OK) {
			dc->mutex_owner = MO_NONE;
			i2c->failed = true;
			i2c->st = I2C_IDLE;
			return;
		}
		i2c->st = I2C_WAIT_COMP;
		return;
	}

	case I2C_WAIT_COMP: {
		GhciDisplayI2cBufHeader hdr;

		r = sim_dc_ctrl_poll_done(drv, d, 1u, &hdr,
					  (uint32_t)sizeof(hdr), NULL);
		if (r == GHCI_RES_WAIT)
			return;

		if (i2c->hold_until_ns > drv->now_ns) {
			i2c->completed_ok = (r == GHCI_RES_OK &&
					     hdr.status ==
					     GHCI_DISP_I2C_STATUS_OK);
			i2c->st = I2C_HOLD_MUTEX;
			return;
		}

		dc->mutex_owner = MO_NONE;
		if (r == GHCI_RES_OK && hdr.status == GHCI_DISP_I2C_STATUS_OK)
			i2c->completed_ok = true;
		else
			i2c->failed = true;
		i2c->st = I2C_IDLE;
		return;
	}

	case I2C_HOLD_MUTEX: {
		if (drv->now_ns >= i2c->hold_until_ns) {
			dc->mutex_owner = MO_NONE;
			i2c->st = I2C_IDLE;
		}
		return;
	}

	default:
		break;
	}
}

/* ---- Reset and restore runner (R1..R5 on slot 0) ---- */

static void
sim_restore_take_exit(struct sim_drv *drv)
{
	struct sim_restore_op *rst;
	uint32_t d;

	rst = &drv->rst;
	drv->disp_restore_fails++;
	sim_trace(drv, rst->cur_dc, TR_RESTORE_EXIT, 0u,
		  drv->disp_restore_fails, (uint32_t)rst->st);

	/* Abandon BUSY slot 0 on current DC, wedge current and remaining DCs. */
	if (rst->cur_dc < drv->num_dcs)
		ghci_slot_abandon(&drv->dc[rst->cur_dc].slot[0]);

	for (d = rst->cur_dc; d < drv->num_dcs; d++) {
		struct sim_dc *dc;
		struct ghci_act act;

		dc = &drv->dc[d];
		memset(&act, 0, sizeof(act));
		ghci_out_mark(&dc->o, GHCI_MARK_WEDGE, 0u, drv->now_ns, &act);
		ghci_out_mark(&dc->o, GHCI_MARK_SETTLE, drv->reset_epoch,
			      drv->now_ns, &act);
		dc->edid_stale = true;
		sim_run_act(drv, d, &act, false);
	}

	rst->st = RST_IDLE;
	rst->stall.armed = false;
}

static bool
sim_restore_check_exit(struct sim_drv *drv, bool waiting_decode)
{
	if (drv->hw.faulted || !drv->hw.running) {
		sim_restore_take_exit(drv);
		return true;
	}
	if (ghci_stall_step(&drv->rst.stall, waiting_decode,
			    drv->hw.rptr, drv->hw.fence_mem,
			    drv->now_ns, SIM_T_RESTORE_STALL)) {
		sim_restore_take_exit(drv);
		return true;
	}
	return false;
}

static void
sim_restore_wedge_dc_to_r5(struct sim_drv *drv, uint32_t d)
{
	struct sim_dc *dc;
	struct ghci_act act;

	dc = &drv->dc[d];
	ghci_slot_abandon(&dc->slot[0]);
	memset(&act, 0, sizeof(act));
	ghci_out_mark(&dc->o, GHCI_MARK_WEDGE, 0u, drv->now_ns, &act);
	sim_run_act(drv, d, &act, false);
	drv->rst.st = RST_R5_SETTLE;
	drv->rst.stall.armed = false;
}

static void
sim_start_reset(struct sim_drv *drv, bool state_lost)
{
	uint32_t d;
	bool ok;

	drv->reset_requested = false;
	sim_mark_all_ev_anomaly(drv);
	sim_trace(drv, 0u, TR_RESET_START, (uint16_t)(state_lost ? 1u : 0u),
		  (uint32_t)drv->reset_epoch, drv->disp_restore_fails);

	/* If a previous restore was mid-flight, abandon its slot 0 first. */
	if (drv->rst.st != RST_IDLE && drv->rst.cur_dc < drv->num_dcs)
		ghci_slot_abandon(&drv->dc[drv->rst.cur_dc].slot[0]);

	/* reset_begin: one process, then RESET_BEGIN on every DC. */
	for (d = 0u; d < drv->num_dcs; d++) {
		struct ghci_act act;

		drv->dc[d].vbl_track_active = false;
		sim_dc_process(drv, d, false);
		if (drv->failed)
			return;
		memset(&act, 0, sizeof(act));
		ghci_out_mark(&drv->dc[d].o, GHCI_MARK_RESET_BEGIN, 0u,
			      drv->now_ns, &act);
		sim_run_act(drv, d, &act, false);
	}

	/* Hardware CTRL.RESET = 1. */
	ok = ghci_model_ctrl_reset(&drv->hw, state_lost);
	if (!ok) {
		sim_trace(drv, 0u, TR_RESET_FAIL, 0u, 0u, 0u);
		for (d = 0u; d < drv->num_dcs; d++) {
			struct ghci_act act;

			memset(&act, 0, sizeof(act));
			ghci_out_mark(&drv->dc[d].o, GHCI_MARK_DEAD, 0u,
				      drv->now_ns, &act);
			drv->dc[d].ev_base = 0u;
			sim_run_act(drv, d, &act, false);
		}
		drv->rst.st = RST_IDLE;
		return;
	}

	/* Advance reset epoch and sync hardware fence page on restart. */
	drv->reset_epoch++;
	drv->hw.fence_mem = drv->fence_emitted;
	sim_dsq_reset(drv, drv->reset_epoch);

	/* Three consecutive restore exits give up display until reload. */
	if (drv->disp_restore_fails >= SIM_MAX_RESTORE_FAILS) {
		drv->disp_abandoned = true;
		for (d = 0u; d < drv->num_dcs; d++) {
			struct sim_dc *dc;
			struct ghci_act act;

			dc = &drv->dc[d];
			dc->ev_base = 0u;
			memset(&act, 0, sizeof(act));
			ghci_out_mark(&dc->o, GHCI_MARK_WEDGE, 0u, drv->now_ns,
				      &act);
			dc->o.heal_at = 0u;
			ghci_out_mark(&dc->o, GHCI_MARK_SETTLE,
				      drv->reset_epoch, drv->now_ns, &act);
			dc->edid_stale = true;
			sim_run_act(drv, d, &act, false);
		}
		drv->rst.st = RST_IDLE;
		sim_trace(drv, 0u, TR_RESTORE_DONE, 2u, 0u, 0u);
		return;
	}

	/* restore_begin on every DC. */
	for (d = 0u; d < drv->num_dcs; d++) {
		struct sim_dc *dc;
		struct ghci_act act;

		dc = &drv->dc[d];
		dc->ev_base = 0u;
		dc->slot[0].st = GHCI_SLOT_FREE;
		dc->slot[0].async = false;
		dc->slot[0].deadline = 0u;
		dc->slot[0].restore = true;

		memset(&act, 0, sizeof(act));
		ghci_out_mark(&dc->o, GHCI_MARK_UNWEDGE, 0u, drv->now_ns, &act);
		if (dc->o.life == GHCI_LIFE_DEAD)
			ghci_out_mark(&dc->o, GHCI_MARK_RESUME, 0u,
				      drv->now_ns, &act);
		sim_run_act(drv, d, &act, false);
	}

	memset(&drv->rst, 0, sizeof(drv->rst));
	drv->rst.st = RST_DC_START;
	drv->rst.cur_dc = 0u;
	drv->rst.state_lost = state_lost;
	drv->rst.started_at_ns = drv->now_ns;
}

static void
sim_step_restore(struct sim_drv *drv)
{
	struct sim_restore_op *rst;
	struct sim_dc *dc;
	uint32_t d;
	enum ghci_res r;
	int emit_err;

	rst = &drv->rst;
	if (rst->st == RST_IDLE)
		return;

	rst->steps_taken++;
	d = rst->cur_dc;
	if (d >= drv->num_dcs) {
		drv->disp_restore_fails = 0u;
		rst->st = RST_IDLE;
		sim_trace(drv, 0u, TR_RESTORE_DONE, 1u,
			  (uint32_t)drv->reset_epoch, 0u);
		return;
	}

	dc = &drv->dc[d];

	switch (rst->st) {
	case RST_DC_START: {
		if (dc->o.life == GHCI_LIFE_SUSPENDED) {
			rst->st = RST_R5_SETTLE;
			return;
		}
		if (rst->state_lost) {
			struct ghci_act act;

			memset(&act, 0, sizeof(act));
			ghci_out_mark(&dc->o, GHCI_MARK_CLEAR_OK, 0u,
				      drv->now_ns, &act);
			dc->allow_requeue[0] = true;
			dc->allow_requeue[1] = true;
			sim_run_act(drv, d, &act, false);
		}
		rst->has_active_mode = false;
		rst->need_scdc_lost = false;
		rst->room_deadline = 0u;
		rst->stall.armed = false;
		rst->st = RST_R1_ISSUE;
		return;
	}

	case RST_R1_ISSUE: {
		if (sim_restore_check_exit(drv, false))
			return;
		r = sim_dc_ctrl_try_issue(drv, d, 0u, GHCI_CMD_DISP_QUERY_STATE,
					  0u, NULL, 0u, false, false, 0u,
					  0u, 0u, 0u, &emit_err);
		if (emit_err != 0) {
			sim_restore_take_exit(drv);
			return;
		}
		if (r == GHCI_RES_WAIT) {
			if (rst->room_deadline == 0u)
				rst->room_deadline =
					drv->now_ns + SIM_T_RESTORE_ROOM;
			else if (drv->now_ns >= rst->room_deadline)
				sim_restore_wedge_dc_to_r5(drv, d);
			return;
		}
		if (r != GHCI_RES_OK) {
			sim_restore_wedge_dc_to_r5(drv, d);
			return;
		}
		rst->room_deadline = 0u;
		rst->stall.armed = false;
		rst->st = RST_R1_WAIT;
		return;
	}

	case RST_R1_WAIT: {
		GhciDisplayState st;
		enum ghci_hw_st prev_hw;
		enum ghci_pl_st prev_st[GHCI_PL_NUM];
		uint32_t prev_ng[GHCI_PL_NUM];
		struct ghci_act act;
		int pl;

		if (sim_restore_check_exit(
			    drv, dc->slot[0].st == GHCI_SLOT_BUSY &&
				 dc->slot[0].deadline == 0u))
			return;
		r = sim_dc_ctrl_poll_done(drv, d, 0u, &st,
					  (uint32_t)sizeof(st), NULL);
		if (r == GHCI_RES_WAIT)
			return;
		if (r != GHCI_RES_OK ||
		    st.struct_bytes != GHCI_DISP_STATE_BASE_BYTES) {
			sim_restore_wedge_dc_to_r5(drv, d);
			return;
		}

		prev_hw = dc->o.hw;
		for (pl = 0; pl < GHCI_PL_NUM; pl++) {
			prev_st[pl] = dc->o.pl[pl].st;
			prev_ng[pl] = dc->o.pl[pl].next_gen;
		}
		memset(&act, 0, sizeof(act));
		ghci_out_resolve(&dc->o, &dc->slot[0], &st, GHCI_WHY_RESTORE,
				 drv->now_ns, &act);
		sim_mark_requeue_from_resolve(dc, prev_hw, prev_st, prev_ng);
		sim_run_act(drv, d, &act, false);

		if (dc->o.wedged) {
			rst->st = RST_R5_SETTLE;
			return;
		}
		rst->active_mode = st.active_mode;
		rst->has_active_mode = true;
		rst->room_deadline = 0u;
		rst->stall.armed = false;
		rst->st = RST_R2_ISSUE;
		return;
	}

	case RST_R2_ISSUE: {
		if (sim_restore_check_exit(drv, false))
			return;
		r = sim_dc_ctrl_try_issue(drv, d, 0u, GHCI_CMD_DISP_EVENT_SETUP,
					  GHCI_DISP_EVENT_FLAG_ENABLE,
					  NULL, 0u, false, false, 0u,
					  0u, 0u, 0u, &emit_err);
		if (emit_err != 0) {
			sim_restore_take_exit(drv);
			return;
		}
		if (r == GHCI_RES_WAIT) {
			if (rst->room_deadline == 0u)
				rst->room_deadline =
					drv->now_ns + SIM_T_RESTORE_ROOM;
			else if (drv->now_ns >= rst->room_deadline)
				sim_restore_wedge_dc_to_r5(drv, d);
			return;
		}
		if (r != GHCI_RES_OK) {
			sim_restore_wedge_dc_to_r5(drv, d);
			return;
		}
		rst->room_deadline = 0u;
		rst->stall.armed = false;
		rst->st = RST_R2_WAIT;
		return;
	}

	case RST_R2_WAIT: {
		uint64_t word;

		if (sim_restore_check_exit(
			    drv, dc->slot[0].st == GHCI_SLOT_BUSY &&
				 dc->slot[0].deadline == 0u))
			return;
		word = 0u;
		r = sim_dc_ctrl_poll_done(drv, d, 0u, NULL, 0u, &word);
		if (r == GHCI_RES_WAIT)
			return;
		if (r != GHCI_RES_OK) {
			sim_restore_wedge_dc_to_r5(drv, d);
			return;
		}
		dc->ev_base = word & GHCI_DISP_COMP_VAL_MASK;
		if (dc->ev_base == 0u)
			dc->ev_base = 1u;
		dc->ev_next = dc->ev_base;
		dc->o.ring_bad = false;
		rst->room_deadline = 0u;
		rst->stall.armed = false;
		rst->st = RST_R3_ISSUE;
		return;
	}

	case RST_R3_ISSUE: {
		if (sim_restore_check_exit(drv, false))
			return;
		r = sim_dc_ctrl_try_issue(drv, d, 0u, GHCI_CMD_DISP_QUERY_STATE,
					  0u, NULL, 0u, false, false, 0u,
					  0u, 0u, 0u, &emit_err);
		if (emit_err != 0) {
			sim_restore_take_exit(drv);
			return;
		}
		if (r == GHCI_RES_WAIT) {
			if (rst->room_deadline == 0u)
				rst->room_deadline =
					drv->now_ns + SIM_T_RESTORE_ROOM;
			else if (drv->now_ns >= rst->room_deadline)
				sim_restore_wedge_dc_to_r5(drv, d);
			return;
		}
		if (r != GHCI_RES_OK) {
			sim_restore_wedge_dc_to_r5(drv, d);
			return;
		}
		rst->room_deadline = 0u;
		rst->stall.armed = false;
		rst->st = RST_R3_WAIT;
		return;
	}

	case RST_R3_WAIT: {
		GhciDisplayState st;
		struct ghci_act act;

		if (sim_restore_check_exit(
			    drv, dc->slot[0].st == GHCI_SLOT_BUSY &&
				 dc->slot[0].deadline == 0u))
			return;
		r = sim_dc_ctrl_poll_done(drv, d, 0u, &st,
					  (uint32_t)sizeof(st), NULL);
		if (r == GHCI_RES_WAIT)
			return;
		if (r != GHCI_RES_OK ||
		    st.struct_bytes != GHCI_DISP_STATE_BASE_BYTES) {
			sim_restore_wedge_dc_to_r5(drv, d);
			return;
		}

		dc->connected = (st.state_flags & GHCI_DISP_STATE_CONNECTED) != 0u;
		memset(&act, 0, sizeof(act));
		ghci_out_resolve(&dc->o, &dc->slot[0], &st, GHCI_WHY_BASE,
				 drv->now_ns, &act);
		sim_run_act(drv, d, &act, false);
		rst->active_mode = st.active_mode;
		rst->has_active_mode = true;
		rst->st = RST_R4_START;
		return;
	}

	case RST_R4_START: {
		enum ghci_goal goal;

		goal = ghci_out_goal(&dc->o,
				     rst->has_active_mode ?
				     &rst->active_mode : NULL,
				     false);
		if (goal == GHCI_GOAL_NONE) {
			rst->st = RST_R5_SETTLE;
			return;
		}
		if (goal == GHCI_GOAL_PUSH) {
			struct ghci_act act;
			uint64_t before_f;
			int rc;

			memset(&act, 0, sizeof(act));
			ghci_out_mark(&dc->o, GHCI_MARK_ON_OK, 0u, drv->now_ns,
				      &act);
			sim_run_act(drv, d, &act, false);

			before_f = drv->fence_emitted;
			rc = sim_dc_push(drv, d, GHCI_WHO_RESTORE);
			if (rc != 0) {
				sim_restore_take_exit(drv);
				return;
			}
			if (drv->fence_emitted != before_f) {
				rst->push_fence = drv->fence_emitted;
				rst->stall.armed = false;
				rst->st = RST_R4_PUSH_WAIT;
			} else {
				rst->st = RST_R5_SETTLE;
			}
			return;
		}
		if (goal == GHCI_GOAL_LINK_BAD) {
			dc->link_bad = true;
			rst->need_scdc_lost = true;
			memset(&dc->seq, 0, sizeof(dc->seq));
			dc->seq.kind = GHCI_SEQ_DARKEN;
			dc->seq.nested = true;
			dc->seq.in_restore = true;
			(void)ghci_seq_start(&dc->seq, &dc->o);
			rst->st = RST_R4_SEQ_CMD;
			return;
		}

		rst->need_scdc_lost = false;
		memset(&dc->seq, 0, sizeof(dc->seq));
		dc->seq.kind = (goal == GHCI_GOAL_DARKEN) ?
			       GHCI_SEQ_DARKEN : GHCI_SEQ_LIGHT;
		dc->seq.nested = true;
		dc->seq.in_restore = true;
		(void)ghci_seq_start(&dc->seq, &dc->o);
		rst->st = RST_R4_SEQ_CMD;
		return;
	}

	case RST_R4_PUSH_WAIT: {
		if (sim_restore_check_exit(drv, true))
			return;
		if ((int64_t)(drv->hw.fence_mem - rst->push_fence) >= 0)
			rst->st = RST_R5_SETTLE;
		return;
	}

	case RST_R4_SEQ_CMD: {
		enum ghci_seq_cmd cmd;

		cmd = dc->seq.at;
		if (cmd == GHCI_SEQ_DONE) {
			if (rst->need_scdc_lost) {
				struct ghci_act act;

				rst->need_scdc_lost = false;
				memset(&act, 0, sizeof(act));
				ghci_out_mark(&dc->o, GHCI_MARK_DARK, 0u,
					      drv->now_ns, &act);
				sim_run_act(drv, d, &act, false);
			} else {
				dc->seq_failed_permanent = false;
			}
			rst->st = RST_R5_SETTLE;
			return;
		}
		if (cmd == GHCI_SEQ_FAIL) {
			rst->need_scdc_lost = false;
			if (dc->seq.bad_mode)
				dc->link_bad = true;
			if (dc->seq.bad_mode || dc->seq.failing)
				dc->seq_failed_permanent = true;
			rst->st = RST_R5_SETTLE;
			return;
		}
		if (cmd == GHCI_SEQ_FLIPS) {
			rst->stall.armed = false;
			rst->st = RST_R4_SEQ_WAIT_FLIPS;
			return;
		}

		if (cmd == GHCI_SEQ_CLEAR) {
			rst->ctrl_op = GHCI_CMD_DISP_SET;
			rst->ctrl_flags = GHCI_DISP_SET_FLAG_RESET;
		} else if (cmd == GHCI_SEQ_MODE) {
			rst->ctrl_op = GHCI_CMD_DISP_SET_MODE;
			rst->ctrl_flags = 0u;
		} else if (cmd == GHCI_SEQ_ON) {
			rst->ctrl_op = GHCI_CMD_DISP_SET;
			rst->ctrl_flags = GHCI_DISP_SET_FLAG_ENABLE;
		} else if (cmd == GHCI_SEQ_QUERY) {
			rst->ctrl_op = GHCI_CMD_DISP_QUERY_STATE;
			rst->ctrl_flags = 0u;
		}
		rst->ctrl_issued = false;
		rst->room_deadline = 0u;
		rst->stall.armed = false;
		rst->st = RST_R4_SEQ_WAIT_CTRL;
		return;
	}

	case RST_R4_SEQ_WAIT_CTRL: {
		if (!rst->ctrl_issued) {
			const void *pin_p;
			uint32_t pin_len;

			if (sim_restore_check_exit(drv, false))
				return;
			pin_p = (rst->ctrl_op == GHCI_CMD_DISP_SET_MODE) ?
				(const void *)&dc->o.want.mode : NULL;
			pin_len = (rst->ctrl_op == GHCI_CMD_DISP_SET_MODE) ?
				  (uint32_t)sizeof(dc->o.want.mode) : 0u;

			r = sim_dc_ctrl_try_issue(drv, d, 0u, rst->ctrl_op,
						  rst->ctrl_flags, pin_p,
						  pin_len, false, false, 0u,
						  0u, 0u, 0u, &emit_err);
			if (emit_err != 0) {
				sim_restore_take_exit(drv);
				return;
			}
			if (r == GHCI_RES_WAIT) {
				if (rst->room_deadline == 0u) {
					rst->room_deadline =
						drv->now_ns +
						SIM_T_RESTORE_ROOM;
				} else if (drv->now_ns >= rst->room_deadline) {
					(void)sim_seq_step_wrap(
						drv, d, GHCI_RES_TIMEOUT);
					rst->st = RST_R4_SEQ_CMD;
				}
				return;
			}
			if (r != GHCI_RES_OK) {
				(void)sim_seq_step_wrap(drv, d, r);
				rst->st = RST_R4_SEQ_CMD;
				return;
			}
			rst->ctrl_issued = true;
			rst->room_deadline = 0u;
			rst->stall.armed = false;
			return;
		}

		if (sim_restore_check_exit(
			    drv, dc->slot[0].st == GHCI_SLOT_BUSY &&
				 dc->slot[0].deadline == 0u))
			return;

		if (rst->ctrl_op == GHCI_CMD_DISP_SET_MODE) {
			GhciDisplayModeDesc md;

			r = sim_dc_ctrl_poll_done(drv, d, 0u, &md,
						  (uint32_t)sizeof(md), NULL);
			if (r == GHCI_RES_WAIT)
				return;
			r = sim_decode_set_mode_res(r, &md);
			(void)sim_seq_step_wrap(drv, d, r);
			rst->st = RST_R4_SEQ_CMD;
			return;
		}

		if (rst->ctrl_op == GHCI_CMD_DISP_QUERY_STATE) {
			GhciDisplayState st;

			r = sim_dc_ctrl_poll_done(drv, d, 0u, &st,
						  (uint32_t)sizeof(st), NULL);
			if (r == GHCI_RES_WAIT)
				return;
			if (r == GHCI_RES_OK) {
				if (st.struct_bytes !=
				    GHCI_DISP_STATE_BASE_BYTES) {
					r = GHCI_RES_TIMEOUT;
				} else {
					struct ghci_act act;

					memset(&act, 0, sizeof(act));
					ghci_out_resolve(&dc->o, &dc->slot[0],
							 &st, GHCI_WHY_BASE,
							 drv->now_ns, &act);
					sim_run_act(drv, d, &act, false);
				}
			}
			(void)sim_seq_step_wrap(drv, d, r);
			rst->st = RST_R4_SEQ_CMD;
			return;
		}

		r = sim_dc_ctrl_poll_done(drv, d, 0u, NULL, 0u, NULL);
		if (r == GHCI_RES_WAIT)
			return;
		(void)sim_seq_step_wrap(drv, d, r);
		rst->st = RST_R4_SEQ_CMD;
		return;
	}

	case RST_R4_SEQ_WAIT_FLIPS: {
		bool waiting_dec;
		int rc;

		/* Restore loop also services async PROBE requests on slot 0. */
		if (dc->o.probe == GHCI_PROBE_WANTED &&
		    drv->dsq.ctrl < SIM_DSQ_CTRL_LIM &&
		    !drv->hw.faulted && drv->hw.running) {
			(void)sim_dc_ctrl_try_issue(drv, d, 0u,
						    GHCI_CMD_DISP_QUERY_STATE,
						    0u, NULL, 0u, true, false,
						    0u, 0u, 0u, 0u, &emit_err);
			if (emit_err != 0) {
				sim_restore_take_exit(drv);
				return;
			}
		}

		waiting_dec = (dc->o.pl[0].st == GHCI_PL_QUEUED ||
			       dc->o.pl[1].st == GHCI_PL_QUEUED ||
			       (dc->slot[0].st == GHCI_SLOT_BUSY &&
				dc->slot[0].deadline == 0u));
		if (sim_restore_check_exit(drv, waiting_dec))
			return;

		r = ghci_seq_flips(&dc->seq, &dc->o);
		if (r == GHCI_RES_WAIT) {
			rc = sim_dc_push(drv, d,
					 GHCI_WHO_SEQ | GHCI_WHO_RESTORE);
			if (rc != 0) {
				sim_restore_take_exit(drv);
				return;
			}
			return;
		}
		(void)sim_seq_step_wrap(drv, d, r);
		rst->st = RST_R4_SEQ_CMD;
		return;
	}

	case RST_R5_SETTLE: {
		struct ghci_act act;
		struct sim_ev *ev;

		memset(&act, 0, sizeof(act));
		ghci_out_mark(&dc->o, GHCI_MARK_SETTLE, drv->reset_epoch,
			      drv->now_ns, &act);
		dc->edid_stale = true;
		sim_run_act(drv, d, &act, false);

		/* Reset restarts the post-settle event latency clock. */
		ev = (struct sim_ev *)dc->o.event;
		if (ev != NULL) {
			ev->timer_start_ns = drv->now_ns;
			ev->pause_ns = 0u;
		}

		rst->cur_dc++;
		if (rst->cur_dc >= drv->num_dcs) {
			drv->disp_restore_fails = 0u;
			rst->st = RST_IDLE;
			sim_trace(drv, d, TR_RESTORE_DONE, 1u,
				  (uint32_t)drv->reset_epoch, 0u);
		} else {
			rst->st = RST_DC_START;
		}
		return;
	}

	default:
		break;
	}
}

/* ---- Single-step driver scheduler & event-driven clock ---- */

static void
sim_step_core(struct sim_drv *drv, bool skip_process_if_clean)
{
	uint32_t d;
	bool run_proc;

	if (drv->failed)
		return;

	run_proc = !skip_process_if_clean || drv->hw.dirty;
	ghci_model_tick(&drv->hw, drv->now_ns);

	for (d = 0u; d < drv->num_dcs; d++) {
		struct sim_dc *dc;

		if (drv->failed)
			return;
		dc = &drv->dc[d];

		if (run_proc) {
			struct sim_ev *ev;

			ev = (struct sim_ev *)dc->o.event;
			if (ev != NULL && !ev->saw_anomaly) {
				uint32_t k;

				if (drv->hw.dc[d].vsync_stopped ||
				    drv->hw.dc[d].stuck_kind !=
				    GHCI_MODEL_STUCK_NONE ||
				    drv->hw.dc[d].drop_next_flip_rec ||
				    drv->hw.dc[d].drop_next_comp ||
				    drv->hw.dc[d].drop_next_output ||
				    drv->hw.dc[d].fail_next_ev_write ||
				    drv->hw.faulted || drv->hw.ring_paused ||
				    drv->hw.blocked_prim > 0u ||
				    drv->hw.blocked_ctrl > 0u ||
				    dc->o.probe != GHCI_PROBE_NONE ||
				    dc->o.room_deadline != 0u ||
				    dc->i2c.hold_until_ns > drv->now_ns)
					ev->saw_anomaly = true;
				if (drv->hw.cfg.shared_queues ||
				    drv->hw.cfg.single_busy_flag) {
					for (k = 0u; k < drv->num_dcs; k++) {
						if (drv->hw.dc[k].vsync_stopped ||
						    drv->hw.dc[k].stuck_kind !=
						    GHCI_MODEL_STUCK_NONE)
							ev->saw_anomaly = true;
					}
				}
			}

			sim_dc_process(drv, d, false);
			if (drv->failed)
				return;
		}
		if (dc->watch_pending && dc->watch_at_ns <= drv->now_ns) {
			if (!run_proc)
				sim_dc_process(drv, d, false);
			if (!drv->failed)
				sim_dc_run_watch(drv, d);
		}
		if (dc->dark_timer_on && dc->dark_timer_at_ns <= drv->now_ns)
			sim_dc_run_dark_tick(drv, d);
		if (dc->push_work_pending) {
			if (!run_proc)
				sim_dc_process(drv, d, true);
			if (!drv->failed)
				sim_dc_run_push_work(drv, d);
		}

		if (dc->i2c.st != I2C_IDLE)
			sim_step_i2c(drv, d);
		if (dc->heal.st != HEAL_IDLE || dc->heal_work_pending)
			sim_step_heal(drv, d);
		if (dc->ms.st != MS_IDLE)
			sim_step_modeset(drv, d);
	}

	if (drv->rst.st != RST_IDLE)
		sim_step_restore(drv);
}

static void
sim_step_all(struct sim_drv *drv)
{
	sim_step_core(drv, false);
	sim_check_step_invariants(drv);
}

static uint64_t
sim_next_event_ns(const struct sim_drv *drv)
{
	uint64_t best;
	uint32_t d;

	best = ghci_model_next_event_ns(&drv->hw);

	for (d = 0u; d < drv->num_dcs; d++) {
		const struct sim_dc *dc;

		dc = &drv->dc[d];
		if (dc->watch_pending)
			best = ghci_model_min_ts(best, dc->watch_at_ns);
		if (dc->dark_timer_on)
			best = ghci_model_min_ts(best, dc->dark_timer_at_ns);
		if (dc->ms.st == MS_SCDC && dc->ms.scdc_done_at > drv->now_ns)
			best = ghci_model_min_ts(best, dc->ms.scdc_done_at);
		if (dc->ms.room_deadline != 0u)
			best = ghci_model_min_ts(best, dc->ms.room_deadline);
		if (dc->heal.room_deadline != 0u)
			best = ghci_model_min_ts(best, dc->heal.room_deadline);
		if (dc->i2c.room_deadline != 0u)
			best = ghci_model_min_ts(best, dc->i2c.room_deadline);
		if (dc->i2c.st == I2C_HOLD_MUTEX &&
		    dc->i2c.hold_until_ns > drv->now_ns)
			best = ghci_model_min_ts(best, dc->i2c.hold_until_ns);
	}

	if (drv->rst.st != RST_IDLE) {
		if (drv->rst.room_deadline != 0u)
			best = ghci_model_min_ts(best, drv->rst.room_deadline);
		if (drv->rst.stall.armed)
			best = ghci_model_min_ts(best,
						 drv->rst.stall.since +
						 SIM_T_RESTORE_STALL);
		/* Keep restore polling progressing when waiting on hardware. */
		if (best == 0u || best > drv->now_ns + 5ULL * GHCI_MS)
			best = drv->now_ns + 5ULL * GHCI_MS;
	}

	return best;
}

static void
sim_account_ev_pause(struct sim_drv *drv, uint64_t dt)
{
	uint32_t d;

	if (dt == 0u)
		return;
	for (d = 0u; d < drv->num_dcs; d++) {
		struct sim_ev *ev;

		ev = (struct sim_ev *)drv->dc[d].o.event;
		if (ev == NULL)
			continue;
		if (drv->rst.st != RST_IDLE || drv->dc[d].o.in_reset ||
		    drv->hw.faulted || drv->hw.halted || drv->hw.ring_paused ||
		    drv->hw.ring_busy_until_ns > drv->now_ns) {
			ev->pause_ns += dt;
		}
	}
}

static bool
sim_has_immediate_work(const struct sim_drv *drv)
{
	uint32_t d;

	if (drv->rst.st != RST_IDLE) {
		enum sim_rst_st st;

		st = drv->rst.st;
		if (st == RST_DC_START || st == RST_R4_START ||
		    st == RST_R4_SEQ_CMD || st == RST_R5_SETTLE)
			return true;
		if (drv->rst.cur_dc < drv->num_dcs) {
			const struct sim_dc *rdc;

			rdc = &drv->dc[drv->rst.cur_dc];
			if ((st == RST_R1_ISSUE || st == RST_R2_ISSUE ||
			     st == RST_R3_ISSUE ||
			     (st == RST_R4_SEQ_WAIT_CTRL &&
			      !drv->rst.ctrl_issued)) &&
			    (drv->hw.faulted || !drv->hw.running ||
			     rdc->o.wedged || rdc->o.life != GHCI_LIFE_RUN ||
			     (rdc->slot[0].st == GHCI_SLOT_FREE &&
			      drv->dsq.ctrl < SIM_DSQ_CTRL_LIM) ||
			     (drv->rst.room_deadline != 0u &&
			      drv->now_ns >= drv->rst.room_deadline)))
				return true;
			if (rdc->slot[0].st == GHCI_SLOT_DONE)
				return true;
			if (st == RST_R4_PUSH_WAIT &&
			    (drv->hw.faulted || !drv->hw.running ||
			     (int64_t)(drv->hw.fence_mem - drv->rst.push_fence) >= 0))
				return true;
			if (st == RST_R4_SEQ_WAIT_FLIPS &&
			    (drv->hw.faulted || !drv->hw.running ||
			     ghci_seq_flips(&rdc->seq, &rdc->o) != GHCI_RES_WAIT))
				return true;
		}
	}

	for (d = 0u; d < drv->num_dcs; d++) {
		const struct sim_dc *dc;

		dc = &drv->dc[d];
		if (dc->push_work_pending || dc->heal_work_pending)
			return true;
		if (dc->watch_pending && dc->watch_at_ns <= drv->now_ns)
			return true;
		if (dc->dark_timer_on && dc->dark_timer_at_ns <= drv->now_ns)
			return true;
		if (dc->ms.st == MS_IDLE && dc->heal.st == HEAL_IDLE &&
		    dc->i2c.st == I2C_IDLE)
			continue;

		if (dc->ms.st == MS_SEQ_CMD)
			return true;
		if (dc->ms.st == MS_WAIT_PROG &&
		    ((dc->o.life != GHCI_LIFE_RUN || dc->o.wedged) ||
		     (!dc->o.programming && !dc->o.in_reset)))
			return true;
		if (dc->ms.st == MS_SCDC && drv->now_ns >= dc->ms.scdc_done_at)
			return true;
		if (dc->ms.st == MS_WAIT_RETRY &&
		    ghci_seq_may_retry(&dc->seq, &dc->o))
			return true;
		if (dc->ms.st == MS_WAIT_FLIPS &&
		    (ghci_seq_flips(&dc->seq, &dc->o) != GHCI_RES_WAIT ||
		     ((dc->o.pl[0].st == GHCI_PL_IDLE &&
		       !ghci_pl_settled(&dc->o, 0) &&
		       drv->dsq.prim < SIM_DSQ_PRIM_LIM) ||
		      (dc->o.pl[1].st == GHCI_PL_IDLE &&
		       !ghci_pl_settled(&dc->o, 1) &&
		       drv->dsq.curs < SIM_DSQ_CURS_LIM) ||
		      (dc->o.has_cursor && dc->o.pos_dirty &&
		       !dc->o.pos_inflight &&
		       ghci_pl_settled(&dc->o, 1) &&
		       (!dc->o.pos_sent || dc->o.vbl_count != dc->o.pos_vbl) &&
		       drv->dsq.curs < SIM_DSQ_CURS_LIM))))
			return true;
		if (dc->ms.st == MS_WAIT_CTRL) {
			if (dc->ms.ctrl_issued &&
			    (dc->slot[1].st == GHCI_SLOT_DONE ||
			     dc->o.wedged || dc->o.life != GHCI_LIFE_RUN))
				return true;
			if (!dc->ms.ctrl_issued &&
			    (dc->mutex_owner == MO_NONE ||
			     dc->mutex_owner == MO_MODESET) &&
			    (dc->o.wedged || dc->o.life != GHCI_LIFE_RUN ||
			     (ghci_slot_may_issue(&dc->slot[1], &dc->o) ==
			      GHCI_RES_OK &&
			      drv->dsq.ctrl < SIM_DSQ_CTRL_LIM)))
				return true;
		}

		if (dc->heal.st == HEAL_GOAL_DISPATCH ||
		    dc->heal.st == HEAL_SEQ_CMD)
			return true;
		if (dc->heal.st == HEAL_SEQ_WAIT_RETRY &&
		    ghci_seq_may_retry(&dc->seq, &dc->o))
			return true;
		if (dc->heal.st == HEAL_WAIT_RESET_RETRY &&
		    (dc->o.life != GHCI_LIFE_RUN || dc->o.wedged ||
		     (!dc->o.in_reset &&
		      dc->o.settled_epoch > dc->heal.wait_epoch)))
			return true;
		if ((dc->heal.st == HEAL_QUERY_ISSUE ||
		     dc->heal.st == HEAL_EV_OFF_ISSUE ||
		     dc->heal.st == HEAL_EV_ON_ISSUE ||
		     (dc->heal.st == HEAL_SEQ_WAIT_CTRL &&
		      !dc->heal.ctrl_issued)) &&
		    (dc->mutex_owner == MO_NONE || dc->mutex_owner == MO_HEAL) &&
		    (dc->o.wedged || dc->o.life != GHCI_LIFE_RUN ||
		     (ghci_slot_may_issue(&dc->slot[1], &dc->o) ==
		      GHCI_RES_OK && drv->dsq.ctrl < SIM_DSQ_CTRL_LIM)))
			return true;
		if ((dc->heal.st == HEAL_QUERY_WAIT ||
		     dc->heal.st == HEAL_EV_OFF_WAIT ||
		     dc->heal.st == HEAL_EV_ON_WAIT ||
		     (dc->heal.st == HEAL_SEQ_WAIT_CTRL &&
		      dc->heal.ctrl_issued)) &&
		    (dc->slot[1].st == GHCI_SLOT_DONE ||
		     dc->o.wedged || dc->o.life != GHCI_LIFE_RUN))
			return true;
		if (dc->heal.st == HEAL_SEQ_WAIT_FLIPS &&
		    ghci_seq_flips(&dc->seq, &dc->o) != GHCI_RES_WAIT)
			return true;

		if (dc->i2c.st == I2C_WAIT_MUTEX &&
		    (dc->mutex_owner == MO_NONE ||
		     dc->o.wedged || dc->o.life != GHCI_LIFE_RUN))
			return true;
		if (dc->i2c.st == I2C_ISSUE &&
		    (dc->o.wedged || dc->o.life != GHCI_LIFE_RUN ||
		     (ghci_slot_may_issue(&dc->slot[1], &dc->o) ==
		      GHCI_RES_OK && drv->dsq.ctrl < SIM_DSQ_CTRL_LIM)))
			return true;
		if (dc->i2c.st == I2C_WAIT_COMP &&
		    (dc->slot[1].st == GHCI_SLOT_DONE ||
		     dc->o.wedged || dc->o.life != GHCI_LIFE_RUN))
			return true;
		if (dc->i2c.st == I2C_HOLD_MUTEX &&
		    drv->now_ns >= dc->i2c.hold_until_ns)
			return true;
	}

	return false;
}

static void
sim_step_core_until_blocked(struct sim_drv *drv)
{
	uint32_t k;

	for (k = 0u; k < 24u && !drv->failed; k++) {
		sim_step_core(drv, k > 0u);
		if (drv->failed || !sim_has_immediate_work(drv))
			break;
	}
}

static void
sim_step_until_blocked(struct sim_drv *drv)
{
	sim_step_core_until_blocked(drv);
	sim_check_step_invariants(drv);
}

/* Advances simulated time to target_ns, firing intermediate deadlines cleanly. */
static void
sim_advance_to(struct sim_drv *drv, uint64_t target_ns)
{
	uint32_t guard;

	if (target_ns < drv->now_ns)
		return;

	for (guard = 0u; guard < 4096u && !drv->failed; guard++) {
		uint64_t next;

		sim_step_core_until_blocked(drv);
		if (drv->failed || drv->now_ns >= target_ns)
			break;

		next = sim_next_event_ns(drv);
		if (next == 0u || next > target_ns)
			next = target_ns;
		else if (next <= drv->now_ns)
			next = drv->now_ns + 100000ULL;

		if (next > target_ns)
			next = target_ns;

		sim_account_ev_pause(drv, next - drv->now_ns);
		drv->now_ns = next;
	}

	if (!drv->failed)
		sim_check_step_invariants(drv);
}

static void
sim_advance_ms(struct sim_drv *drv, uint64_t ms)
{
	sim_advance_to(drv, drv->now_ns + ms * GHCI_MS);
}

/* ---- Driver initialization & public operations ---- */

static void
sim_init(struct sim_drv *drv, const struct ghci_dsq_cfg *cfg, uint64_t seed,
	 const char *case_name)
{
	uint32_t d;
	uint32_t i;

	drv->seed = seed;
	drv->case_name = case_name;
	drv->failed = false;
	drv->num_dcs = cfg->num_dcs;
	drv->reset_epoch = 1u;
	drv->fence_emitted = 0u;
	drv->dsq.epoch = 1u;
	drv->dsq.ctrl = 0u;
	drv->dsq.prim = 0u;
	drv->dsq.curs = 0u;
	drv->disp_restore_fails = 0u;
	drv->disp_abandoned = false;
	drv->reset_requested = false;
	drv->reset_request_count = 0u;
	drv->inject_emit_fail = false;
	memset(&drv->rst, 0, sizeof(drv->rst));
	drv->num_evs = 0u;
	drv->outstanding_evs = 0;
	drv->trace_pos = 0u;
	drv->trace_total = 0u;
	drv->now_ns = 1000000ULL; /* Start at 1 ms so timestamps are non-zero. */

	ghci_model_init(&drv->hw, cfg);
	drv->hw.now_ns = drv->now_ns;

	for (i = 0u; i < SIM_MAX_IMGS; i++) {
		drv->imgs[i].refs = 0;
		drv->imgs[i].pa = SIM_IMG_PA_BASE +
				  (uint64_t)i * SIM_IMG_PA_STEP;
		drv->imgs[i].is_protected = (i >= SIM_PROT_IMG_FIRST);
	}

	for (d = 0u; d < drv->num_dcs; d++) {
		struct sim_dc *dc;

		dc = &drv->dc[d];
		memset(dc, 0, offsetof(struct sim_dc, page));
		memset(&dc->page.comp, 0, sizeof(dc->page.comp));
		memset(&dc->ev_base, 0,
		       sizeof(*dc) - offsetof(struct sim_dc, ev_base));
		dc->id = d;
		dc->connected = true;
		dc->slot[0].restore = true;
		dc->slot[1].restore = false;
		ghci_out_init(&dc->o, cfg->has_cursor[d], cfg->ts_hz,
			      drv->reset_epoch);
	}

	/* Enable event ring on every display during init, like ghci_disp_init. */
	for (d = 0u; d < drv->num_dcs; d++) {
		uint64_t word;
		enum ghci_res r;

		r = sim_dc_ctrl_try_issue(drv, d, 1u, GHCI_CMD_DISP_EVENT_SETUP,
					  GHCI_DISP_EVENT_FLAG_ENABLE,
					  NULL, 0u, false, false, 0u,
					  0u, 0u, 0u, NULL);
		SIM_CHECK(drv, r == GHCI_RES_OK, "init event setup failed");
		ghci_model_tick(&drv->hw, drv->now_ns);
		drv->now_ns += cfg->ctrl_exec_ns + 10000ULL;
		ghci_model_tick(&drv->hw, drv->now_ns);
		sim_dc_process(drv, d, false);
		word = 0u;
		r = sim_dc_ctrl_poll_done(drv, d, 1u, NULL, 0u, &word);
		SIM_CHECK(drv, r == GHCI_RES_OK, "init event setup did not finish");
		drv->dc[d].ev_base = word & GHCI_DISP_COMP_VAL_MASK;
		if (drv->dc[d].ev_base == 0u)
			drv->dc[d].ev_base = 1u;
		drv->dc[d].ev_next = drv->dc[d].ev_base;
	}
}

/* Submits a flip or cursor position update (equivalent to ghci_dc_update). */
static bool
sim_update(struct sim_drv *drv, uint32_t d, const struct ghci_want *want,
	   uint32_t change, bool with_event, bool push_now)
{
	struct sim_dc *dc;
	struct ghci_act act;
	struct sim_ev *ev;
	bool taken;

	dc = &drv->dc[d];
	ev = with_event ? sim_alloc_ev(drv, d) : NULL;

	memset(&act, 0, sizeof(act));
	taken = ghci_out_set_want(&dc->o, want, change, ev, drv->now_ns, &act);
	if (taken && ev != NULL) {
		ev->taken = true;
		drv->outstanding_evs++;
	}
	sim_trace(drv, d, TR_SET_WANT, (uint16_t)change,
		  (uint32_t)taken, (uint32_t)push_now);
	sim_run_act(drv, d, &act, false);

	if (push_now && !drv->failed)
		(void)sim_dc_push(drv, d, 0u);
	return taken;
}

/* Returns true when all pending driver operations have settled. */
static bool
sim_is_quiescent(const struct sim_drv *drv)
{
	uint32_t d;

	if (drv->rst.st != RST_IDLE || drv->reset_requested)
		return false;
	if (drv->hw.rptr != drv->hw.wptr)
		return false;

	for (d = 0u; d < drv->num_dcs; d++) {
		const struct sim_dc *dc;
		const struct ghci_model_dc *hdc;

		dc = &drv->dc[d];
		hdc = &drv->hw.dc[d];
		if (dc->ms.st != MS_IDLE || dc->heal.st != HEAL_IDLE ||
		    dc->i2c.st != I2C_IDLE)
			return false;
		if (dc->push_work_pending || dc->heal_work_pending)
			return false;
		if (dc->o.event != NULL)
			return false;
		if (dc->o.pl[0].st != GHCI_PL_IDLE ||
		    dc->o.pl[1].st != GHCI_PL_IDLE)
			return false;
		if (dc->slot[0].st != GHCI_SLOT_FREE ||
		    dc->slot[1].st != GHCI_SLOT_FREE)
			return false;
		if (dc->o.pos_inflight)
			return false;
		if (hdc->ctrl_active || hdc->i2c_active ||
		    hdc->has_latched[0] || hdc->has_latched[1] ||
		    hdc->has_def_rec[0] || hdc->has_def_rec[1] ||
		    hdc->has_def_vsync || hdc->has_stale_vsync)
			return false;
		if (!dc->o.wedged && dc->o.life == GHCI_LIFE_RUN &&
		    !dc->o.dark &&
		    (ghci_out_has_work(&dc->o) ||
		     (dc->o.hw == GHCI_HW_ON && dc->o.has_cursor &&
		      dc->o.pos_dirty)))
			return false;
		if (dc->o.heal_at != 0u && dc->o.life == GHCI_LIFE_RUN &&
		    !drv->disp_abandoned)
			return false;
	}

	return true;
}

/*
 * If every display is idle except for waiting on a future heal_at timer
 * (and steady-state idle VSYNCs or dark timers), returns the earliest
 * heal_at timestamp so sim_drain can skip empty waiting seconds cleanly.
 */
static uint64_t
sim_idle_heal_jump_ns(const struct sim_drv *drv)
{
	uint64_t min_heal;
	uint32_t d;

	if (drv->rst.st != RST_IDLE || drv->reset_requested)
		return 0u;
	if (drv->hw.rptr != drv->hw.wptr || drv->hw.faulted || drv->hw.halted)
		return 0u;

	min_heal = 0u;
	for (d = 0u; d < drv->num_dcs; d++) {
		const struct sim_dc *dc;
		const struct ghci_model_dc *hdc;

		dc = &drv->dc[d];
		hdc = &drv->hw.dc[d];
		if (dc->ms.st != MS_IDLE || dc->heal.st != HEAL_IDLE ||
		    dc->i2c.st != I2C_IDLE)
			return 0u;
		if (dc->push_work_pending || dc->heal_work_pending)
			return 0u;
		if (dc->o.event != NULL || dc->o.pos_inflight)
			return 0u;
		if (!dc->o.wedged &&
		    (dc->o.pl[0].st != GHCI_PL_IDLE ||
		     dc->o.pl[1].st != GHCI_PL_IDLE))
			return 0u;
		if (hdc->ev_enabled && hdc->enable &&
		    (dc->o.pl[0].retire.ref != NULL ||
		     dc->o.pl[1].retire.ref != NULL))
			return 0u;
		if (dc->slot[0].st != GHCI_SLOT_FREE ||
		    dc->slot[1].st != GHCI_SLOT_FREE)
			return 0u;
		if (dc->o.probe != GHCI_PROBE_NONE ||
		    dc->o.room_deadline != 0u)
			return 0u;
		if (dc->o.vbl_deadline != 0u &&
		    (!hdc->enable || !hdc->ev_enabled || hdc->vsync_stopped ||
		     hdc->stuck_kind != GHCI_MODEL_STUCK_NONE))
			return 0u;
		if (ghci_out_has_work(&dc->o))
			return 0u;
		if (hdc->ctrl_active || hdc->i2c_active ||
		    hdc->has_latched[0] || hdc->has_latched[1] ||
		    hdc->has_def_rec[0] || hdc->has_def_rec[1] ||
		    hdc->has_def_vsync || hdc->has_stale_vsync)
			return 0u;
		if (hdc->ev_enabled && hdc->enable && !dc->o.dark &&
		    !dc->o.vbl_valid)
			return 0u;
		if (dc->o.heal_at > drv->now_ns &&
		    dc->o.life == GHCI_LIFE_RUN) {
			min_heal = ghci_model_min_ts(min_heal, dc->o.heal_at);
		}
	}

	if (min_heal == 0u)
		return 0u;

	/* Ensure every active vbl_deadline DC gets a VSYNC at min_heal. */
	for (d = 0u; d < drv->num_dcs; d++) {
		if (drv->dc[d].o.vbl_deadline != 0u &&
		    drv->hw.dc[d].next_vsync_ns > min_heal)
			return 0u;
	}

	return min_heal;
}

static bool
sim_has_dead_timedout_slot(const struct sim_drv *drv)
{
	uint32_t d;

	for (d = 0u; d < drv->num_dcs; d++) {
		const struct sim_dc *dc;

		dc = &drv->dc[d];
		if (dc->slot[0].st == GHCI_SLOT_TIMEDOUT &&
		    !ghci_model_slot_dma_live(&drv->hw, d, 0))
			return true;
		if (dc->slot[1].st == GHCI_SLOT_TIMEDOUT &&
		    !ghci_model_slot_dma_live(&drv->hw, d, 1))
			return true;
	}
	return false;
}

/* Returns next event time for sim_drain, skipping purely idle VSYNC ticks. */
static uint64_t
sim_drain_next_event_ns(const struct sim_drv *drv)
{
	uint64_t best;
	uint32_t d;

	best = 0u;

	if (drv->hw.rptr != drv->hw.wptr && drv->hw.running &&
	    !drv->hw.faulted && !drv->hw.halted && !drv->hw.ring_paused) {
		uint64_t t;

		t = (drv->hw.ring_busy_until_ns > drv->hw.now_ns) ?
		    drv->hw.ring_busy_until_ns : drv->hw.now_ns;
		best = ghci_model_min_ts(best, t);
	}

	for (d = 0u; d < drv->num_dcs; d++) {
		const struct sim_dc *dc;
		const struct ghci_model_dc *hdc;
		bool dc_vsync_needed;
		int pl;

		dc = &drv->dc[d];
		hdc = &drv->hw.dc[d];

		if (hdc->i2c_active && !hdc->i2c_deferred_write)
			best = ghci_model_min_ts(best, hdc->i2c_cmd.done_at_ns);

		if (!drv->hw.faulted && !drv->hw.halted) {
			if (hdc->i2c_active && hdc->i2c_deferred_write)
				best = ghci_model_min_ts(best, drv->hw.now_ns);
			if (hdc->ctrl_active &&
			    !(hdc->cursor_reloading &&
			      hdc->stuck_kind == GHCI_MODEL_STUCK_CURSOR_AXI))
				best = ghci_model_min_ts(
					best, hdc->ctrl_cmd.done_at_ns);
			for (pl = 0; pl < 2; pl++) {
				if (hdc->has_def_rec[pl])
					best = ghci_model_min_ts(
						best, hdc->def_rec_at_ns[pl]);
			}
			if (hdc->has_def_vsync)
				best = ghci_model_min_ts(best,
							 hdc->def_vsync_at_ns);
			if (hdc->has_stale_vsync)
				best = ghci_model_min_ts(
					best, hdc->stale_vsync_at_ns);
		}

		dc_vsync_needed = hdc->has_latched[0] || hdc->has_latched[1] ||
				  dc->o.event != NULL ||
				  dc->o.pl[0].retire.ref != NULL ||
				  dc->o.pl[1].retire.ref != NULL ||
				  (dc->o.has_cursor && dc->o.pos_dirty &&
				   !dc->o.pos_inflight &&
				   dc->o.vbl_count == dc->o.pos_vbl) ||
				  (!dc->o.dark && hdc->ev_enabled &&
				   !dc->o.vbl_valid);

		if (dc_vsync_needed && hdc->enable && !hdc->vsync_stopped &&
		    hdc->stuck_kind == GHCI_MODEL_STUCK_NONE &&
		    hdc->next_vsync_ns != 0u) {
			best = ghci_model_min_ts(best, hdc->next_vsync_ns);
		}

		if (dc->watch_pending) {
			/* Skip healthy vbl_deadline wakeups when VSYNC runs freely. */
			bool healthy_vbl_only;

			healthy_vbl_only =
				(dc->o.vbl_deadline != 0u &&
				 dc->watch_at_ns >= dc->o.vbl_deadline &&
				 dc->o.heal_at == 0u &&
				 dc->o.probe == GHCI_PROBE_NONE &&
				 dc->o.room_deadline == 0u &&
				 dc->o.pl[0].st == GHCI_PL_IDLE &&
				 dc->o.pl[1].st == GHCI_PL_IDLE &&
				 dc->slot[0].st == GHCI_SLOT_FREE &&
				 dc->slot[1].st == GHCI_SLOT_FREE &&
				 hdc->enable && hdc->ev_enabled &&
				 !hdc->vsync_stopped &&
				 hdc->stuck_kind == GHCI_MODEL_STUCK_NONE);
			if (!healthy_vbl_only)
				best = ghci_model_min_ts(best, dc->watch_at_ns);
		}
		if (dc->ms.st == MS_SCDC && dc->ms.scdc_done_at > drv->now_ns)
			best = ghci_model_min_ts(best, dc->ms.scdc_done_at);
		if (dc->ms.room_deadline != 0u)
			best = ghci_model_min_ts(best, dc->ms.room_deadline);
		if (dc->heal.room_deadline != 0u)
			best = ghci_model_min_ts(best, dc->heal.room_deadline);
		if (dc->i2c.room_deadline != 0u)
			best = ghci_model_min_ts(best, dc->i2c.room_deadline);
		if (dc->i2c.st == I2C_HOLD_MUTEX &&
		    dc->i2c.hold_until_ns > drv->now_ns)
			best = ghci_model_min_ts(best, dc->i2c.hold_until_ns);
		if (dc->o.heal_at > drv->now_ns &&
		    dc->o.life == GHCI_LIFE_RUN &&
		    dc->slot[0].st == GHCI_SLOT_FREE &&
		    dc->slot[1].st == GHCI_SLOT_FREE)
			best = ghci_model_min_ts(best, dc->o.heal_at);
	}

	if (drv->rst.st != RST_IDLE) {
		if (drv->rst.room_deadline != 0u)
			best = ghci_model_min_ts(best, drv->rst.room_deadline);
		if (drv->rst.stall.armed)
			best = ghci_model_min_ts(best,
						 drv->rst.stall.since +
						 SIM_T_RESTORE_STALL);
		if (best == 0u || best > drv->now_ns + 5ULL * GHCI_MS)
			best = drv->now_ns + 5ULL * GHCI_MS;
	}

	return best;
}

/* Advances time until quiescent or max_ms elapses. */
static void
sim_drain(struct sim_drv *drv, uint64_t max_ms)
{
	uint64_t end_ns;
	uint32_t guard;

	end_ns = drv->now_ns + max_ms * GHCI_MS;
	for (guard = 0u; guard < 8192u && !drv->failed; guard++) {
		uint64_t next;
		uint64_t jump;
		uint32_t d;

		if (drv->reset_requested && drv->rst.st == RST_IDLE)
			sim_start_reset(drv, false);
		sim_step_core_until_blocked(drv);
		if (drv->failed || sim_is_quiescent(drv) ||
		    drv->now_ns >= end_ns)
			break;
		if (drv->rst.st == RST_IDLE && !drv->reset_requested &&
		    sim_has_dead_timedout_slot(drv)) {
			bool any_active;

			any_active = false;
			for (d = 0u; d < drv->num_dcs; d++) {
				if (drv->dc[d].ms.st != MS_IDLE ||
				    drv->dc[d].heal.st != HEAL_IDLE ||
				    drv->dc[d].i2c.st != I2C_IDLE ||
				    drv->dc[d].o.event != NULL)
					any_active = true;
			}
			if (!any_active)
				break;
		}

		jump = sim_idle_heal_jump_ns(drv);
		if (jump != 0u && jump > drv->now_ns) {
			if (jump > end_ns)
				jump = end_ns;
			for (d = 0u; d < drv->num_dcs; d++) {
				if (drv->dc[d].dark_timer_on &&
				    drv->dc[d].dark_timer_at_ns < jump)
					drv->dc[d].dark_timer_at_ns = jump;
			}
			drv->now_ns = jump;
			continue;
		}

		next = sim_drain_next_event_ns(drv);
		if (next == 0u || next > end_ns)
			next = end_ns;
		else if (next <= drv->now_ns)
			next = drv->now_ns + 100000ULL;
		if (next > end_ns)
			next = end_ns;

		for (d = 0u; d < drv->num_dcs; d++) {
			if (drv->dc[d].dark_timer_on &&
			    drv->dc[d].dark_timer_at_ns < next)
				drv->dc[d].dark_timer_at_ns = next;
		}
		sim_account_ev_pause(drv, next - drv->now_ns);
		drv->now_ns = next;
	}
	if (!drv->failed)
		sim_step_until_blocked(drv);
}

/* Darkens every display and verifies zero leaked image references. */
static void
sim_shutdown_all(struct sim_drv *drv)
{
	uint32_t d;

	if (drv->failed || drv->disp_abandoned)
		return;

	for (d = 0u; d < drv->num_dcs; d++) {
		struct ghci_want w;

		memset(&w, 0, sizeof(w));
		w.on = false;
		sim_request_modeset(drv, d, &w);
	}
	sim_drain(drv, 5000u);
	check_zero_refs_after_shutdown(drv);
}

static struct ghci_dsq_cfg
sim_default_cfg(uint32_t num_dcs, bool has_cursor)
{
	struct ghci_dsq_cfg cfg;
	uint32_t d;

	memset(&cfg, 0, sizeof(cfg));
	cfg.num_dcs = num_dcs;
	for (d = 0u; d < GHCI_MODEL_MAX_DCS; d++)
		cfg.has_cursor[d] = has_cursor;
	cfg.depth_ctrl = 2u;
	cfg.depth_prim = 2u;
	cfg.depth_curs = 8u;
	cfg.shared_queues = true;
	cfg.single_busy_flag = true;
	cfg.cursor_reload_on_enable = true;
	cfg.record_frame_plus_one = true;
	cfg.ev_order = GHCI_MODEL_ORD_ALTERNATE;
	cfg.ts_jitter_ticks = 2u;
	cfg.retire_until_next_vsync = true;
	cfg.rewrite_mode_id = true;
	cfg.stale_vsync_after_reset_set = true;
	cfg.cap_disp_protected = false;
	cfg.ts_hz = 100000000u;
	cfg.ctrl_exec_ns = 200000ULL;
	return cfg;
}

static struct ghci_want
sim_make_light_want(struct sim_drv *drv, GhciDisplayModeDesc mode,
		    bool need_scdc, uint32_t prim_idx, int curs_idx,
		    int16_t cx, int16_t cy, bool cshow)
{
	struct ghci_want w;

	memset(&w, 0, sizeof(w));
	w.on = true;
	w.need_scdc = need_scdc;
	w.mode = mode;
	w.img[GHCI_PL_PRIM] = sim_make_img(drv, prim_idx, false);
	if (curs_idx >= 0)
		w.img[GHCI_PL_CURS] = sim_make_img(drv, (uint32_t)curs_idx, true);
	w.x = cx;
	w.y = cy;
	w.show = cshow;
	return w;
}

/* ---- Fourteen deterministic scenarios ---- */

/* 1. Normal light, primary/cursor flips, position updates, and darken. */
static void
scenario_normal_light_flip_darken(void)
{
	struct sim_drv drv;
	struct ghci_dsq_cfg cfg;
	struct ghci_want w;
	uint32_t i;

	cfg = sim_default_cfg(1u, true);
	sim_init(&drv, &cfg, 0u, "normal_light_flip_darken");

	w = sim_make_light_want(&drv, sim_mode_vga(), false, 0u, 1u,
				10, 20, true);
	sim_request_modeset(&drv, 0u, &w);
	sim_drain(&drv, 500u);
	SIM_CHECK(&drv, drv.hw.dc[0].enable, "display should be lit");
	check_final_image_matches_want(&drv);
	check_wanted_display_not_stuck_dark(&drv);

	for (i = 0u; i < 6u && !drv.failed; i++) {
		memset(&w, 0, sizeof(w));
		w.img[GHCI_PL_PRIM] = sim_make_img(&drv, 2u + (i % 3u), false);
		w.img[GHCI_PL_CURS] = sim_make_img(&drv, 6u + (i % 2u), true);
		w.x = (int16_t)(30 + (int)i * 5);
		w.y = (int16_t)(40 + (int)i * 3);
		w.show = true;
		(void)sim_update(&drv, 0u, &w,
				 GHCI_CH_PRIM | GHCI_CH_CURS | GHCI_CH_POS,
				 true, true);
		sim_advance_ms(&drv, 40u);
	}

	sim_drain(&drv, 200u);
	check_final_image_matches_want(&drv);
	check_wanted_display_not_stuck_dark(&drv);
	sim_shutdown_all(&drv);
}

/* 2. Three reset + flip overlaps: before record, after record, and cancelled. */
static void
scenario_reset_flip_three_overlaps(void)
{
	struct sim_drv drv;
	struct ghci_dsq_cfg cfg;
	struct ghci_want w;
	uint64_t reset_sets_before;

	cfg = sim_default_cfg(1u, true);
	cfg.rewrite_mode_id = true;
	sim_init(&drv, &cfg, 0u, "reset_flip_three_overlaps");

	w = sim_make_light_want(&drv, sim_mode_vga(), false, 0u, 1u, 0, 0, true);
	sim_request_modeset(&drv, 0u, &w);
	sim_drain(&drv, 500u);
	reset_sets_before = drv.hw.total_reset_sets[0];

	/* Overlap A: flip latched inside DC, CTRL.RESET before VSYNC/record. */
	memset(&w, 0, sizeof(w));
	w.img[GHCI_PL_PRIM] = sim_make_img(&drv, 2u, false);
	(void)sim_update(&drv, 0u, &w, GHCI_CH_PRIM, true, true);
	sim_advance_ms(&drv, 1u); /* Decoded and latched in DC, before VSYNC. */
	SIM_CHECK(&drv, drv.hw.dc[0].has_latched[0],
		  "flip should be latched inside DC before reset");
	sim_start_reset(&drv, false);
	sim_drain(&drv, 500u);
	SIM_CHECK(&drv, drv.hw.dc[0].active_fb_base == drv.imgs[2].pa,
		  "accepted flip before record should take across reset");
	SIM_CHECK(&drv, drv.hw.total_reset_sets[0] == reset_sets_before,
		  "normal reset must not blank when mode matches despite mode_id");

	/* Overlap B: flip taken and record written right before CTRL.RESET. */
	memset(&w, 0, sizeof(w));
	w.img[GHCI_PL_PRIM] = sim_make_img(&drv, 3u, false);
	(void)sim_update(&drv, 0u, &w, GHCI_CH_PRIM, true, true);
	/* Advance hardware past VSYNC without letting driver process first. */
	drv.now_ns += 25ULL * GHCI_MS;
	ghci_model_tick(&drv.hw, drv.now_ns);
	sim_start_reset(&drv, false);
	sim_drain(&drv, 500u);
	SIM_CHECK(&drv, drv.hw.dc[0].active_fb_base == drv.imgs[3].pa,
		  "flip after record should remain active after reset");

	/* Overlap C: flip cancelled in DSQ (or ring) during CTRL.RESET. */
	ghci_model_trigger_fault(&drv.hw);
	/* Queue a flip while faulted is cleared briefly, then fault before latch. */
	drv.hw.faulted = false;
	drv.hw.ring_paused = true;
	drv.hw.dirty = true;
	memset(&w, 0, sizeof(w));
	w.img[GHCI_PL_PRIM] = sim_make_img(&drv, 4u, false);
	(void)sim_update(&drv, 0u, &w, GHCI_CH_PRIM, true, true);
	/* Undecoded in ring -> discarded by CTRL.RESET -> lost -> reissued in R4. */
	sim_start_reset(&drv, false);
	sim_drain(&drv, 500u);
	SIM_CHECK(&drv, drv.hw.dc[0].active_fb_base == drv.imgs[4].pa,
		  "ring-discarded flip must be reissued after reset");

	/* Also test flip queued unstarted in Primary DSQ behind an active I2C. */
	sim_start_i2c(&drv, 0u, 15ULL * GHCI_MS, 0u, GHCI_DISP_I2C_STATUS_OK);
	sim_advance_ms(&drv, 1u);
	memset(&w, 0, sizeof(w));
	w.img[GHCI_PL_PRIM] = sim_make_img(&drv, 5u, false);
	(void)sim_update(&drv, 0u, &w, GHCI_CH_PRIM, true, true);
	sim_advance_ms(&drv, 1u);
	/* Flip is in Primary DSQ blocked behind active I2C -> cancelled on reset. */
	sim_start_reset(&drv, false);
	sim_drain(&drv, 500u);
	check_final_image_matches_want(&drv);
	check_wanted_display_not_stuck_dark(&drv);
	sim_shutdown_all(&drv);
}

/* 3. Three consecutive restore faults give up display only; GPU ring works. */
static void
scenario_three_restore_faults_give_up_display(void)
{
	struct sim_drv drv;
	struct ghci_dsq_cfg cfg;
	struct ghci_want w;
	struct ghci_model_cmd fcmd;
	uint32_t k;

	cfg = sim_default_cfg(2u, true);
	sim_init(&drv, &cfg, 0u, "three_restore_faults_give_up_display");

	w = sim_make_light_want(&drv, sim_mode_vga(), false, 0u, 1u, 0, 0, true);
	sim_request_modeset(&drv, 0u, &w);
	sim_drain(&drv, 500u);

	for (k = 0u; k < 3u && !drv.failed; k++) {
		drv.hw.fault_on_decode_countdown = 1u;
		sim_start_reset(&drv, false);
		sim_drain(&drv, 500u);
		SIM_CHECK(&drv, drv.disp_restore_fails == (uint8_t)(k + 1u),
			  "restore failure counter did not increment");
		SIM_CHECK(&drv, !drv.disp_abandoned,
			  "display abandoned prematurely");
	}

	/* Fourth restore skips R1..R4, gives up display, keeps ring alive. */
	sim_start_reset(&drv, false);
	sim_drain(&drv, 200u);
	SIM_CHECK(&drv, drv.disp_abandoned,
		  "display should be abandoned after 3 restore faults");
	SIM_CHECK(&drv, drv.dc[0].o.wedged && drv.dc[0].o.heal_at == 0u,
		  "abandoned display 0 must stay wedged with heal_at == 0");
	SIM_CHECK(&drv, drv.dc[1].o.wedged && drv.dc[1].o.heal_at == 0u,
		  "abandoned display 1 must stay wedged with heal_at == 0");

	/* Non-display GPU work still runs cleanly on the ring. */
	memset(&fcmd, 0, sizeof(fcmd));
	fcmd.kind = GHCI_MCMD_FENCE;
	fcmd.slot_idx = -1;
	fcmd.fence_val = drv.fence_emitted + 10ULL;
	SIM_CHECK(&drv, sim_emit_ring(&drv, &fcmd, 1u, false) == 0,
		  "GPU ring should accept non-display work");
	sim_advance_ms(&drv, 5u);
	SIM_CHECK(&drv, drv.hw.fence_mem == fcmd.fence_val,
		  "GPU fence must still complete after display abandonment");
	check_readable_images_referenced(&drv);
	check_events_returned_once(&drv);
}

/* 4. I2C outliving reset + cancelled slot 0 comp must NOT release slot 1. */
static void
scenario_i2c_outlives_reset_and_slot1_release(void)
{
	struct sim_drv drv;
	struct ghci_dsq_cfg cfg;
	struct ghci_want w;

	cfg = sim_default_cfg(1u, false);
	sim_init(&drv, &cfg, 0u, "i2c_outlives_reset_and_slot1_release");

	w = sim_make_light_want(&drv, sim_mode_vga(), false, 0u, -1, 0, 0, false);
	sim_request_modeset(&drv, 0u, &w);
	sim_drain(&drv, 500u);

	/* Start a 25 ms I2C transfer on slot 1 and let HW begin it on the bus. */
	sim_start_i2c(&drv, 0u, 25ULL * GHCI_MS, 0u, GHCI_DISP_I2C_STATUS_OK);
	sim_advance_ms(&drv, 2u);
	SIM_CHECK(&drv, drv.hw.dc[0].i2c_active,
		  "I2C should be active on hardware bus");

	/* Reset #1: I2C stays active; Restore #1 queues R1 on slot 0 behind it. */
	sim_start_reset(&drv, false);
	sim_advance_ms(&drv, 2u);
	SIM_CHECK(&drv, drv.hw.dc[0].i2c_active,
		  "I2C must outlive first CTRL.RESET");
	SIM_CHECK(&drv, drv.dc[0].slot[0].st == GHCI_SLOT_BUSY,
		  "restore slot 0 R1 should be waiting behind active I2C");

	/* Reset #2: cancels unstarted R1 on slot 0 while I2C is still running! */
	ghci_model_ctrl_reset(&drv.hw, false);
	/* Process cancelled comp on slot 0; slot 1 MUST NOT be released yet. */
	sim_dc_process(&drv, 0u, false);
	SIM_CHECK(&drv, drv.hw.dc[0].i2c_active,
		  "I2C must still be active on bus");
	SIM_CHECK(&drv, drv.dc[0].slot[1].st == GHCI_SLOT_BUSY,
		  "cancelled slot 0 comp must not release slot 1 while I2C runs");

	/* Now run full second reset/restore; let I2C finish and slot 1 release. */
	sim_start_reset(&drv, false);
	sim_drain(&drv, 500u);
	SIM_CHECK(&drv, !drv.hw.dc[0].i2c_active, "I2C should have finished");
	SIM_CHECK(&drv, drv.dc[0].slot[1].st == GHCI_SLOT_FREE,
		  "slot 1 should be FREE after I2C and restore complete");

	/* Subsequent Control operation (modeset) on slot 1 succeeds cleanly. */
	w = sim_make_light_want(&drv, sim_mode_hd(), false, 1u, -1, 0, 0, false);
	sim_request_modeset(&drv, 0u, &w);
	sim_drain(&drv, 500u);
	check_final_image_matches_want(&drv);
	check_wanted_display_not_stuck_dark(&drv);
	sim_shutdown_all(&drv);
}

/* 5. Dropped flip record write -> PROBE QUERY_STATE -> take & event return. */
static void
scenario_dropped_record_probe_take(void)
{
	struct sim_drv drv;
	struct ghci_dsq_cfg cfg;
	struct ghci_want w;

	cfg = sim_default_cfg(1u, false);
	sim_init(&drv, &cfg, 0u, "dropped_record_probe_take");

	w = sim_make_light_want(&drv, sim_mode_vga(), false, 0u, -1, 0, 0, false);
	sim_request_modeset(&drv, 0u, &w);
	sim_drain(&drv, 500u);

	drv.hw.dc[0].drop_next_flip_rec = true;
	memset(&w, 0, sizeof(w));
	w.img[GHCI_PL_PRIM] = sim_make_img(&drv, 2u, false);
	(void)sim_update(&drv, 0u, &w, GHCI_CH_PRIM, true, true);

	/* Flip takes at VSYNC without writing record; PROBE resolves after ~270 ms. */
	sim_advance_ms(&drv, 500u);
	SIM_CHECK(&drv, drv.dc[0].o.pl[0].st == GHCI_PL_IDLE,
		  "dropped-record flip must be settled via PROBE");
	SIM_CHECK(&drv, !drv.dc[0].o.wedged,
		  "display should not wedge when PROBE confirms take");
	SIM_CHECK(&drv, drv.dc[0].slot[1].st == GHCI_SLOT_FREE,
		  "async PROBE slot must be taken back to FREE");
	SIM_CHECK(&drv, drv.outstanding_evs == 0,
		  "flip event must be returned after PROBE take");
	SIM_CHECK(&drv, drv.reset_request_count == 0u,
		  "dropped record must not request GPU reset");

	check_final_image_matches_want(&drv);
	sim_shutdown_all(&drv);
}

/* 6. VSYNC stop -> hang/wedge (no reset!) -> 1 s heal recovers display. */
static void
scenario_vsync_stop_hang_and_one_sec_heal(void)
{
	struct sim_drv drv;
	struct ghci_dsq_cfg cfg;
	struct ghci_want w;

	cfg = sim_default_cfg(1u, false);
	sim_init(&drv, &cfg, 0u, "vsync_stop_hang_and_one_sec_heal");

	w = sim_make_light_want(&drv, sim_mode_vga(), false, 0u, -1, 0, 0, false);
	sim_request_modeset(&drv, 0u, &w);
	sim_drain(&drv, 500u);

	ghci_out_vbl_enable(&drv.dc[0].o, true, drv.now_ns);
	sim_update_watch(&drv, 0u, false);

	/* Stop VSYNC and submit a flip with an event. */
	ghci_model_set_vsync_stopped(&drv.hw, 0u, true);
	memset(&w, 0, sizeof(w));
	w.img[GHCI_PL_PRIM] = sim_make_img(&drv, 2u, false);
	(void)sim_update(&drv, 0u, &w, GHCI_CH_PRIM, true, true);

	/* Advance 1.6 s: flip/vbl probe hangs -> WEDGE, event returns, no reset. */
	sim_advance_ms(&drv, 1600u);
	SIM_CHECK(&drv, drv.dc[0].o.wedged, "stalled VSYNC must wedge display");
	SIM_CHECK(&drv, drv.dc[0].o.dark, "wedged display must enter dark mode");
	SIM_CHECK(&drv, drv.outstanding_evs == 0,
		  "held flip event must return on WEDGE");
	SIM_CHECK(&drv, drv.reset_request_count == 0u,
		  "display hang must never request GPU reset");

	/* Resume VSYNC; wait past 1 s heal timer and verify full recovery. */
	ghci_model_set_vsync_stopped(&drv.hw, 0u, false);
	sim_drain(&drv, 2500u);
	SIM_CHECK(&drv, !drv.dc[0].o.wedged && !drv.dc[0].o.dark,
		  "display must recover via 1 s heal after VSYNC resumes");
	SIM_CHECK(&drv, drv.reset_request_count == 0u,
		  "recovery must not have requested any GPU reset");
	check_final_image_matches_want(&drv);
	check_wanted_display_not_stuck_dark(&drv);
	sim_shutdown_all(&drv);
}

/* 7. One of two DCs stuck: independent-queue isolation and shared-queue wedge. */
static void
scenario_one_of_two_dcs_stuck(void)
{
	struct sim_drv drv;
	struct ghci_dsq_cfg cfg;
	struct ghci_want w;
	uint32_t d;

	/* Part A: independent queues -> DC 0 wedges while DC 1 keeps flipping. */
	cfg = sim_default_cfg(2u, false);
	cfg.shared_queues = false;
	cfg.single_busy_flag = false;
	cfg.depth_ctrl = 8u;
	cfg.depth_prim = 8u;
	sim_init(&drv, &cfg, 0u, "one_of_two_dcs_stuck_indep");

	for (d = 0u; d < 2u; d++) {
		w = sim_make_light_want(&drv, sim_mode_vga(), false, d, -1,
					0, 0, false);
		sim_request_modeset(&drv, d, &w);
	}
	sim_drain(&drv, 500u);

	ghci_model_set_stuck(&drv.hw, 0u, GHCI_MODEL_STUCK_CLOCK_STOP);
	memset(&w, 0, sizeof(w));
	w.img[GHCI_PL_PRIM] = sim_make_img(&drv, 3u, false);
	(void)sim_update(&drv, 0u, &w, GHCI_CH_PRIM, true, true);

	/* DC 1 keeps flipping cleanly while DC 0 hangs and wedges. */
	memset(&w, 0, sizeof(w));
	w.img[GHCI_PL_PRIM] = sim_make_img(&drv, 4u, false);
	(void)sim_update(&drv, 1u, &w, GHCI_CH_PRIM, true, true);
	sim_advance_ms(&drv, 1600u);

	SIM_CHECK(&drv, drv.dc[0].o.wedged, "stuck DC 0 must wedge");
	SIM_CHECK(&drv, !drv.dc[1].o.wedged,
		  "healthy DC 1 must remain active on independent queues");
	SIM_CHECK(&drv, drv.hw.dc[1].active_fb_base == drv.imgs[4].pa,
		  "healthy DC 1 flip must succeed");
	SIM_CHECK(&drv, drv.reset_request_count == 0u,
		  "stuck DC must not request reset");

	ghci_model_set_stuck(&drv.hw, 0u, GHCI_MODEL_STUCK_NONE);
	sim_drain(&drv, 3000u);
	check_final_image_matches_want(&drv);
	sim_shutdown_all(&drv);
	if (drv.failed)
		return;

	/* Part B: shared queues + single busy flag -> both wedge safely, then heal. */
	cfg = sim_default_cfg(2u, false);
	cfg.shared_queues = true;
	cfg.single_busy_flag = true;
	cfg.depth_ctrl = 2u;
	cfg.depth_prim = 2u;
	sim_init(&drv, &cfg, 0u, "one_of_two_dcs_stuck_shared");

	for (d = 0u; d < 2u; d++) {
		w = sim_make_light_want(&drv, sim_mode_vga(), false, d, -1,
					0, 0, false);
		sim_request_modeset(&drv, d, &w);
	}
	sim_drain(&drv, 500u);

	ghci_model_set_stuck(&drv.hw, 0u, GHCI_MODEL_STUCK_CLOCK_STOP);
	memset(&w, 0, sizeof(w));
	w.img[GHCI_PL_PRIM] = sim_make_img(&drv, 5u, false);
	(void)sim_update(&drv, 0u, &w, GHCI_CH_PRIM, true, true);
	sim_advance_ms(&drv, 1u);
	memset(&w, 0, sizeof(w));
	w.img[GHCI_PL_PRIM] = sim_make_img(&drv, 6u, false);
	(void)sim_update(&drv, 1u, &w, GHCI_CH_PRIM, true, true);

	sim_advance_ms(&drv, 2500u);
	SIM_CHECK(&drv, drv.dc[0].o.wedged && drv.dc[1].o.wedged,
		  "both DCs must wedge cleanly under shared busy stall");
	SIM_CHECK(&drv, drv.outstanding_evs == 0,
		  "all events must return when shared queues wedge");
	SIM_CHECK(&drv, drv.reset_request_count == 0u,
		  "shared DC hang must not request reset");

	ghci_model_set_stuck(&drv.hw, 0u, GHCI_MODEL_STUCK_NONE);
	sim_drain(&drv, 3000u);
	check_final_image_matches_want(&drv);
	check_wanted_display_not_stuck_dark(&drv);
	sim_shutdown_all(&drv);
}

/* 8. Cursor image removed while cursor flip is in flight. */
static void
scenario_removed_cursor_image(void)
{
	struct sim_drv drv;
	struct ghci_dsq_cfg cfg;
	struct ghci_want w;

	cfg = sim_default_cfg(1u, true);
	sim_init(&drv, &cfg, 0u, "removed_cursor_image");

	w = sim_make_light_want(&drv, sim_mode_vga(), false, 0u, 1u,
				12, 14, true);
	sim_request_modeset(&drv, 0u, &w);
	sim_drain(&drv, 500u);
	SIM_CHECK(&drv, drv.hw.dc[0].cursor_visible, "cursor should be visible");

	/* Launch cursor flip to image 2, then remove cursor image before take. */
	memset(&w, 0, sizeof(w));
	w.img[GHCI_PL_CURS] = sim_make_img(&drv, 2u, true);
	(void)sim_update(&drv, 0u, &w, GHCI_CH_CURS, true, true);
	sim_advance_ms(&drv, 1u);

	memset(&w, 0, sizeof(w));
	w.img[GHCI_PL_CURS].ref = NULL;
	(void)sim_update(&drv, 0u, &w, GHCI_CH_CURS, false, true);

	sim_drain(&drv, 300u);
	SIM_CHECK(&drv, ghci_pl_settled(&drv.dc[0].o, GHCI_PL_CURS),
		  "cursor plane must remain settled after image removal");
	SIM_CHECK(&drv, !drv.hw.dc[0].cursor_visible,
		  "hardware cursor must be hidden via SHOW=0");
	check_final_image_matches_want(&drv);

	/* Re-adding a cursor image must queue and show normally. */
	memset(&w, 0, sizeof(w));
	w.img[GHCI_PL_CURS] = sim_make_img(&drv, 3u, true);
	w.x = 50;
	w.y = 60;
	w.show = true;
	(void)sim_update(&drv, 0u, &w, GHCI_CH_CURS | GHCI_CH_POS, true, true);
	sim_drain(&drv, 300u);
	SIM_CHECK(&drv, drv.hw.dc[0].cursor_visible &&
			drv.hw.dc[0].active_cursor_base == drv.imgs[3].pa,
		  "re-added cursor image must flip and become visible");
	check_final_image_matches_want(&drv);
	sim_shutdown_all(&drv);
}

/* 9. Continuous cursor position/image updates during LIGHT S2 still finish. */
static void
scenario_continuous_cursor_updates_during_light(void)
{
	struct sim_drv drv;
	struct ghci_dsq_cfg cfg;
	struct ghci_want w;
	uint32_t i;

	cfg = sim_default_cfg(1u, true);
	sim_init(&drv, &cfg, 0u, "continuous_cursor_updates_during_light");

	w = sim_make_light_want(&drv, sim_mode_vga(), false, 0u, 1u,
				10, 10, true);
	sim_request_modeset(&drv, 0u, &w);

	/* Interleave cursor updates on every single millisecond during bringup. */
	for (i = 0u; i < 40u && !drv.failed; i++) {
		memset(&w, 0, sizeof(w));
		w.img[GHCI_PL_CURS] = sim_make_img(&drv, 2u + (i % 4u), true);
		w.x = (int16_t)(100 + (int)i);
		w.y = (int16_t)(200 + (int)i);
		w.show = true;
		(void)sim_update(&drv, 0u, &w, GHCI_CH_CURS | GHCI_CH_POS,
				 false, false);
		sim_advance_ms(&drv, 1u);
	}

	sim_drain(&drv, 500u);
	SIM_CHECK(&drv, drv.dc[0].ms.st == MS_IDLE && drv.hw.dc[0].enable,
		  "LIGHT must complete despite continuous cursor updates");
	check_final_image_matches_want(&drv);
	check_wanted_display_not_stuck_dark(&drv);
	sim_shutdown_all(&drv);
}

/* 10. Stale VSYNC event with old large frame_count arriving after RESET=1. */
static void
scenario_stale_vsync_after_reset_set(void)
{
	struct sim_drv drv;
	struct ghci_dsq_cfg cfg;
	struct ghci_want w;
	uint32_t vbl_before;

	cfg = sim_default_cfg(1u, false);
	cfg.stale_vsync_after_reset_set = true;
	cfg.ctrl_exec_ns = 2000000ULL; /* 2 ms RESET=1 execution window. */
	sim_init(&drv, &cfg, 0u, "stale_vsync_after_reset_set");

	w = sim_make_light_want(&drv, sim_mode_vga(), false, 0u, -1, 0, 0, false);
	sim_request_modeset(&drv, 0u, &w);
	sim_drain(&drv, 500u);

	/* Advance 100 frames so hardware frame_count is large. */
	sim_advance_ms(&drv, 1700u);
	SIM_CHECK(&drv, drv.hw.dc[0].frame_count >= 90u,
		  "hardware frame_count should be large before RESET=1");

	/* Align next VSYNC inside the 2 ms RESET=1 execution window. */
	drv.hw.dc[0].next_vsync_ns = drv.now_ns + 1000000ULL;
	vbl_before = drv.dc[0].o.vbl_count;

	/* Trigger a new modeset (S1 runs DISP_SET(RESET=1)). */
	w = sim_make_light_want(&drv, sim_mode_hd(), false, 2u, -1, 0, 0, false);
	sim_request_modeset(&drv, 0u, &w);
	sim_drain(&drv, 500u);

	SIM_CHECK(&drv, drv.hw.dc[0].enable, "modeset after stale VSYNC must light");
	SIM_CHECK(&drv,
		  (int32_t)(drv.dc[0].o.vbl_count - vbl_before) < 40,
		  "stale VSYNC must not jump vbl_count by old frame_count");
	check_final_image_matches_want(&drv);
	check_wanted_display_not_stuck_dark(&drv);
	sim_shutdown_all(&drv);
}

/* 11. High-clock mode (need_scdc): preserved across normal reset, LINK_BAD if lost. */
static void
scenario_need_scdc_mode_lost_on_reset(void)
{
	struct sim_drv drv;
	struct ghci_dsq_cfg cfg;
	struct ghci_want w;

	cfg = sim_default_cfg(1u, false);
	cfg.rewrite_mode_id = true;
	sim_init(&drv, &cfg, 0u, "need_scdc_mode_lost_on_reset");

	/* Light with > 340 MHz mode (need_scdc = true). */
	w = sim_make_light_want(&drv, sim_mode_4k(), true, 0u, -1, 0, 0, false);
	sim_request_modeset(&drv, 0u, &w);
	sim_drain(&drv, 500u);
	SIM_CHECK(&drv, drv.hw.dc[0].enable && drv.dc[0].scdc_on,
		  "4K mode should be lit with SCDC enabled");

	/* Part A: normal reset preserves active mode (with rewritten mode_id) -> PUSH. */
	sim_start_reset(&drv, false);
	sim_drain(&drv, 500u);
	SIM_CHECK(&drv, drv.hw.dc[0].enable && !drv.dc[0].link_bad &&
			!drv.dc[0].o.dark,
		  "preserved need_scdc mode must stay lit across normal reset");

	/* Part B: reset loses active mode -> restore enters LINK_BAD + DARKEN. */
	sim_start_reset(&drv, true);
	sim_drain(&drv, 500u);
	SIM_CHECK(&drv, drv.dc[0].link_bad,
		  "lost need_scdc mode on reset must mark link_bad");
	SIM_CHECK(&drv, !drv.hw.dc[0].enable && drv.dc[0].o.dark,
		  "lost need_scdc mode must darken instead of re-enabling without SCDC");

	/* Subsequent user modeset re-runs SCDC and lights the display cleanly. */
	w = sim_make_light_want(&drv, sim_mode_4k(), true, 1u, -1, 0, 0, false);
	sim_request_modeset(&drv, 0u, &w);
	sim_drain(&drv, 500u);
	SIM_CHECK(&drv, drv.hw.dc[0].enable && !drv.dc[0].link_bad &&
			!drv.dc[0].o.dark,
		  "user modeset must recover from link_bad");
	check_final_image_matches_want(&drv);
	check_wanted_display_not_stuck_dark(&drv);
	sim_shutdown_all(&drv);
}

/* 12. Reset during active async PROBE followed by a modeset. */
static void
scenario_reset_during_active_probe_then_modeset(void)
{
	struct sim_drv drv;
	struct ghci_dsq_cfg cfg;
	struct ghci_want w;

	cfg = sim_default_cfg(1u, false);
	cfg.ctrl_exec_ns = 5000000ULL; /* 5 ms so PROBE stays BUSY across reset. */
	sim_init(&drv, &cfg, 0u, "reset_during_active_probe_then_modeset");

	w = sim_make_light_want(&drv, sim_mode_vga(), false, 0u, -1, 0, 0, false);
	sim_request_modeset(&drv, 0u, &w);
	sim_drain(&drv, 500u);

	/* Drop flip record so watch issues an async PROBE on slot 1. */
	drv.hw.dc[0].drop_next_flip_rec = true;
	memset(&w, 0, sizeof(w));
	w.img[GHCI_PL_PRIM] = sim_make_img(&drv, 2u, false);
	(void)sim_update(&drv, 0u, &w, GHCI_CH_PRIM, true, true);

	/* Advance until async PROBE is actively BUSY on slot 1. */
	{
		uint32_t i;

		for (i = 0u; i < 400u && !drv.failed; i++) {
			if (drv.dc[0].slot[1].async &&
			    drv.dc[0].slot[1].st == GHCI_SLOT_BUSY)
				break;
			sim_advance_ms(&drv, 1u);
		}
	}
	SIM_CHECK(&drv, drv.dc[0].slot[1].async &&
			drv.dc[0].slot[1].st == GHCI_SLOT_BUSY,
		  "async PROBE slot should be BUSY before reset");

	/* Reset while async PROBE is BUSY! */
	sim_start_reset(&drv, false);
	sim_drain(&drv, 500u);
	SIM_CHECK(&drv, drv.dc[0].slot[1].st == GHCI_SLOT_FREE,
		  "async PROBE slot must return to FREE after reset");

	/* Immediate subsequent modeset must succeed without slot starvation. */
	w = sim_make_light_want(&drv, sim_mode_hd(), false, 3u, -1, 0, 0, false);
	sim_request_modeset(&drv, 0u, &w);
	sim_drain(&drv, 500u);
	SIM_CHECK(&drv, drv.hw.dc[0].enable &&
			drv.hw.dc[0].active_fb_base == drv.imgs[3].pa,
		  "modeset after reset during PROBE must succeed");
	check_final_image_matches_want(&drv);
	check_wanted_display_not_stuck_dark(&drv);
	sim_shutdown_all(&drv);
}

/* 13. Failed reset (DEAD via cursor AXI stall) followed by successful reset. */
static void
scenario_failed_reset_dead_then_successful_reset_recovers(void)
{
	struct sim_drv drv;
	struct ghci_dsq_cfg cfg;
	struct ghci_want w;

	cfg = sim_default_cfg(1u, true);
	cfg.cursor_reload_on_enable = true;
	sim_init(&drv, &cfg, 0u, "failed_reset_dead_then_successful_reset");

	/* Inject cursor reload AXI stall during ENABLE 0->1. */
	ghci_model_set_stuck(&drv.hw, 0u, GHCI_MODEL_STUCK_CURSOR_AXI);
	w = sim_make_light_want(&drv, sim_mode_vga(), false, 0u, 1u,
				5, 5, false);
	sim_request_modeset(&drv, 0u, &w);

	/* Advance until hardware enters cursor_reloading stall during S5. */
	{
		uint32_t i;

		for (i = 0u; i < 100u && !drv.failed; i++) {
			if (drv.hw.dc[0].cursor_reloading)
				break;
			sim_advance_ms(&drv, 1u);
		}
	}
	SIM_CHECK(&drv, drv.hw.dc[0].cursor_reloading,
		  "hardware should be stalled in cursor reload on ENABLE 0->1");

	/* Reset fails with AXI_STUCK -> DEAD; image refs must remain held! */
	sim_start_reset(&drv, false);
	sim_advance_ms(&drv, 20u);
	SIM_CHECK(&drv, drv.dc[0].o.life == GHCI_LIFE_DEAD,
		  "failed reset must mark display DEAD");
	SIM_CHECK(&drv, drv.imgs[0].refs > 0 && drv.imgs[1].refs > 0,
		  "DEAD display must keep image references");
	check_readable_images_referenced(&drv);

	/* Hardware recovers and a subsequent reset succeeds -> display returns! */
	ghci_model_set_stuck(&drv.hw, 0u, GHCI_MODEL_STUCK_NONE);
	drv.hw.dc[0].cursor_reloading = false;
	sim_start_reset(&drv, false);
	sim_drain(&drv, 1000u);
	SIM_CHECK(&drv, drv.dc[0].o.life == GHCI_LIFE_RUN,
		  "successful reset after DEAD must return life to RUN");
	SIM_CHECK(&drv, drv.hw.dc[0].enable &&
			drv.hw.dc[0].active_fb_base == drv.imgs[0].pa,
		  "display and image must recover after successful reset");
	check_final_image_matches_want(&drv);
	check_wanted_display_not_stuck_dark(&drv);
	sim_shutdown_all(&drv);
}

/* 14. Long 100 s slowly-advancing client job ahead of modeset: zero resets. */
static void
scenario_long_slow_client_job_behind_modeset_no_reset(void)
{
	struct sim_drv drv;
	struct ghci_dsq_cfg cfg;
	struct ghci_want w;
	uint32_t j;

	cfg = sim_default_cfg(1u, false);
	sim_init(&drv, &cfg, 0u, "long_slow_client_job_behind_modeset");

	/* Enqueue 100 client jobs of 1 s each (100 s total) advancing rptr every 1 s. */
	for (j = 0u; j < 100u; j++) {
		struct ghci_model_cmd job;

		memset(&job, 0, sizeof(job));
		job.kind = GHCI_MCMD_CLIENT_JOB;
		job.slot_idx = -1;
		job.duration_ns = 1000ULL * GHCI_MS;
		SIM_CHECK(&drv, sim_emit_ring(&drv, &job, 1u, false) == 0,
			  "failed to submit client job to ring");
	}

	/* Start modeset immediately behind the 100 s of client work. */
	w = sim_make_light_want(&drv, sim_mode_vga(), false, 0u, -1, 0, 0, false);
	sim_request_modeset(&drv, 0u, &w);

	/* Advance 102 s in 1 s increments; verify zero resets and no wedge. */
	for (j = 0u; j < 102u && !drv.failed; j++) {
		sim_advance_ms(&drv, 1000u);
		SIM_CHECK(&drv, drv.reset_request_count == 0u,
			  "slowly advancing ring must not request GPU reset");
		SIM_CHECK(&drv, !drv.dc[0].o.wedged,
			  "modeset waiting for decode must not wedge display");
	}

	sim_drain(&drv, 1000u);
	SIM_CHECK(&drv, drv.reset_request_count == 0u,
		  "modeset behind 100 s client job must complete with zero resets");
	SIM_CHECK(&drv, drv.hw.dc[0].enable &&
			drv.hw.dc[0].active_fb_base == drv.imgs[0].pa,
		  "modeset behind 100 s client job must finish lighting display");
	check_final_image_matches_want(&drv);
	check_wanted_display_not_stuck_dark(&drv);

	/* Contrast: a genuinely frozen ring (neither rptr nor fence moves) DOES reset. */
	drv.hw.ring_paused = true;
	drv.hw.dirty = true;
	memset(&w, 0, sizeof(w));
	w.img[GHCI_PL_PRIM] = sim_make_img(&drv, 2u, false);
	(void)sim_update(&drv, 0u, &w, GHCI_CH_PRIM, true, true);
	sim_advance_ms(&drv, 7500u);
	SIM_CHECK(&drv, drv.reset_requested && drv.reset_request_count == 1u,
		  "truly stalled ring must request GPU reset");
	sim_start_reset(&drv, false);
	sim_drain(&drv, 500u);
	check_final_image_matches_want(&drv);
	sim_shutdown_all(&drv);
}

/*
 * Scenario 15: Issuing EVENT_SETUP after a prior command left a non-zero word
 * in comp[slot] must not match the stale word if an IRQ runs immediately after
 * ghci_slot_issue(), and emit failure must undo the slot cleanly.
 */
static void
scenario_event_setup_stale_comp_and_undo(void)
{
	struct ghci_dsq_cfg cfg;
	struct sim_drv drv;
	GhciDisplayState st;
	enum ghci_res res;
	uint64_t ev_word;
	int emit_err;

	cfg = sim_default_cfg(1u, false);
	sim_init(&drv, &cfg, 0u, "event_setup_stale_comp_and_undo");

	/* Run QUERY_STATE on slot 1 so comp[1] retains a non-zero completion word. */
	memset(&st, 0, sizeof(st));
	res = sim_dc_ctrl_try_issue(&drv, 0u, 1u, GHCI_CMD_DISP_QUERY_STATE,
				    0u, NULL, 0u, false, false, 0u,
				    0u, 0u, 0u, NULL);
	SIM_CHECK(&drv, res == GHCI_RES_OK, "initial QUERY_STATE issue failed");
	sim_drain(&drv, 500u);
	res = sim_dc_ctrl_poll_done(&drv, 0u, 1u, &st, sizeof(st), NULL);
	SIM_CHECK(&drv, res == GHCI_RES_OK, "initial QUERY_STATE did not complete");
	SIM_CHECK(&drv, drv.dc[0].page.comp[1] != 0u,
		  "expected prior command to leave non-zero comp[1]");

	/*
	 * Trigger a concurrent process pass right after ghci_slot_issue() on
	 * EVENT_SETUP; the slot must stay BUSY until hardware actually writes
	 * the new completion word.
	 */
	drv.inject_irq_after_slot_issue = true;
	res = sim_dc_ctrl_try_issue(&drv, 0u, 1u, GHCI_CMD_DISP_EVENT_SETUP,
				    GHCI_DISP_EVENT_FLAG_ENABLE, NULL, 0u,
				    false, false, 0u, 0u, 0u, 0u, NULL);
	drv.inject_irq_after_slot_issue = false;
	SIM_CHECK(&drv, res == GHCI_RES_OK, "EVENT_SETUP issue failed");
	SIM_CHECK(&drv, drv.dc[0].slot[1].st == GHCI_SLOT_BUSY,
		  "EVENT_SETUP must not finish from stale comp word before emit");

	sim_drain(&drv, 500u);
	ev_word = 0u;
	res = sim_dc_ctrl_poll_done(&drv, 0u, 1u, NULL, 0u, &ev_word);
	SIM_CHECK(&drv, res == GHCI_RES_OK && ev_word != 0u,
		  "EVENT_SETUP must finish with device-written next_seq");

	/* Emitting EVENT_SETUP with a ring refusal must undo cleanly. */
	drv.inject_emit_fail = true;
	drv.inject_irq_after_slot_issue = true;
	emit_err = 0;
	res = sim_dc_ctrl_try_issue(&drv, 0u, 1u, GHCI_CMD_DISP_EVENT_SETUP,
				    0u, NULL, 0u, false, false, 0u,
				    0u, 0u, 0u, &emit_err);
	drv.inject_irq_after_slot_issue = false;
	drv.inject_emit_fail = false;
	SIM_CHECK(&drv, res == GHCI_RES_CANCELLED && emit_err != 0,
		  "failed emit must return CANCELLED");
	SIM_CHECK(&drv, drv.dc[0].slot[1].st == GHCI_SLOT_FREE &&
		  drv.dsq.ctrl == 0u,
		  "failed EVENT_SETUP emit must undo slot and keep DSQ count 0");

	/* Drain the reset requested by the simulated ring timeout before re-issuing. */
	sim_drain(&drv, 500u);

	/* Subsequent EVENT_SETUP disable must still succeed cleanly. */
	res = sim_dc_ctrl_try_issue(&drv, 0u, 1u, GHCI_CMD_DISP_EVENT_SETUP,
				    0u, NULL, 0u, false, false, 0u,
				    0u, 0u, 0u, NULL);
	SIM_CHECK(&drv, res == GHCI_RES_OK, "follow-up EVENT_SETUP issue failed");
	sim_drain(&drv, 500u);
	res = sim_dc_ctrl_poll_done(&drv, 0u, 1u, NULL, 0u, &ev_word);
	SIM_CHECK(&drv, res == GHCI_RES_OK && ev_word != 0u,
		  "follow-up EVENT_SETUP disable did not complete");
	drv.dc[0].ev_base = 0u;
	drv.dc[0].ev_next = 0u;

	sim_shutdown_all(&drv);
}

/*
 * Scenario 16: Teardown marks displays DEAD, returns any pending flip event,
 * blocks late plan/slot/prog attempts without re-arming dark_timer or works,
 * and preserves the safety rule of keeping DMA state when event ring disable
 * or hardware clear cannot be proven.
 */
static void
scenario_teardown_dead_and_late_access(void)
{
	struct ghci_dsq_cfg cfg;
	struct sim_drv drv;
	struct ghci_want w;
	struct ghci_act act;
	struct ghci_plan_in pin;
	struct ghci_issue iss;
	struct ghci_seq late_seq;

	cfg = sim_default_cfg(1u, false);
	sim_init(&drv, &cfg, 0u, "teardown_dead_and_late_access");

	/* Light the display and queue a flip with a pending event. */
	w = sim_make_light_want(&drv, sim_mode_vga(), false, 0u, -1, 0, 0, false);
	sim_request_modeset(&drv, 0u, &w);
	sim_drain(&drv, 500u);
	SIM_CHECK(&drv, drv.hw.dc[0].enable, "display should be lit before teardown");

	/* Hold a flip in flight and pause the ring so the event stays pending. */
	drv.hw.ring_paused = true;
	drv.hw.dirty = true;
	memset(&w, 0, sizeof(w));
	w.img[GHCI_PL_PRIM] = sim_make_img(&drv, 1u, false);
	(void)sim_update(&drv, 0u, &w, GHCI_CH_PRIM, true, true);
	SIM_CHECK(&drv, drv.dc[0].o.event != NULL,
		  "expected pending flip event before DEAD teardown");

	/* Mark DEAD as ghci_dc_stop() does, stripping DARK_ON during teardown. */
	memset(&act, 0, sizeof(act));
	ghci_out_mark(&drv.dc[0].o, GHCI_MARK_DEAD, 0u, drv.now_ns, &act);
	SIM_CHECK(&drv, act.event != NULL && (act.flags & GHCI_ACT_WAKE) != 0u,
		  "DEAD mark must return pending event and wake waiters");
	act.flags &= ~GHCI_ACT_DARK_ON;
	act.flags |= GHCI_ACT_DARK_OFF;
	sim_run_act(&drv, 0u, &act, false);
	SIM_CHECK(&drv, !drv.dc[0].dark_timer_on,
		  "teardown DEAD must not arm dark_timer");

	/* Late callers after DEAD must never queue work, commands, or sequences. */
	memset(&pin, 0, sizeof(pin));
	pin.now = drv.now_ns;
	pin.epoch = drv.reset_epoch;
	pin.fence = drv.fence_emitted + 1u;
	pin.room_prim = SIM_DSQ_PRIM_LIM;
	pin.room_curs = SIM_DSQ_CURS_LIM;
	SIM_CHECK(&drv, !ghci_out_plan(&drv.dc[0].o, 0u, &pin, &iss),
		  "late ghci_out_plan after DEAD must queue nothing");
	SIM_CHECK(&drv, ghci_slot_may_issue(&drv.dc[0].slot[1], &drv.dc[0].o) ==
			GHCI_RES_GONE,
		  "late Control command after DEAD must return GONE");
	memset(&late_seq, 0, sizeof(late_seq));
	SIM_CHECK(&drv, ghci_out_prog_begin(&drv.dc[0].o, &late_seq, false) ==
			GHCI_RES_GONE,
		  "late modeset after DEAD must return GONE");

	/*
	 * While the ring is paused and hardware is not proven CLEAR with event
	 * ring off, readable images must remain referenced.
	 */
	check_readable_images_referenced(&drv);
	check_events_returned_once(&drv);

	/* Unpause ring, reset and restore back to live, then perform clean shutdown. */
	drv.hw.ring_paused = false;
	drv.hw.dirty = true;
	sim_start_reset(&drv, false);
	sim_drain(&drv, 500u);
	sim_shutdown_all(&drv);
}

/* ---- Pairwise hardware toggle generator ---- */

static struct ghci_dsq_cfg
sim_cfg_for_seed(uint64_t seed, uint64_t *rng)
{
	struct ghci_dsq_cfg cfg;
	uint32_t d;
	uint32_t num_dcs;
	bool has_curs;
	bool depth2;
	uint32_t share_mode;
	uint32_t ord;
	uint32_t jit;

	memset(&cfg, 0, sizeof(cfg));

	if (seed < 64ULL) {
		/*
		 * Structured orthogonal-array coverage over the first 64 seeds
		 * so every pair of configuration toggle values appears early.
		 */
		uint32_t s;
		uint32_t a;
		uint32_t b;
		uint32_t c;

		s = (uint32_t)seed;
		a = s & 3u;
		b = (s >> 2) & 3u;
		c = (s >> 4) & 3u;

		num_dcs = (a % 3u) + 1u;
		share_mode = b % 3u;
		ord = ((a + b + c) % 3u);
		jit = ((a + 2u * b + c) % 3u);
		has_curs = ((s & 1u) ^ ((s >> 3) & 1u)) != 0u;
		depth2 = (((s >> 1) & 1u) ^ ((s >> 4) & 1u)) != 0u;
		cfg.cursor_reload_on_enable = (((s >> 2) & 1u) ^ ((s >> 5) & 1u)) != 0u;
		cfg.record_frame_plus_one = ((a ^ c) & 1u) != 0u;
		cfg.retire_until_next_vsync = (((b ^ c) & 1u) == 0u);
		cfg.rewrite_mode_id = (((a ^ b) & 2u) != 0u);
		cfg.stale_vsync_after_reset_set = (((b ^ c) & 2u) != 0u);
		cfg.ts_hz = (((a + b + c) & 1u) != 0u) ? 100000000u : 0u;
	} else {
		num_dcs = 1u + sim_rng_range(rng, 3u);
		has_curs = sim_rng_range(rng, 2u) != 0u;
		depth2 = sim_rng_range(rng, 2u) != 0u;
		share_mode = sim_rng_range(rng, 3u);
		ord = sim_rng_range(rng, 3u);
		jit = sim_rng_range(rng, 3u);
		cfg.cursor_reload_on_enable = sim_rng_range(rng, 2u) != 0u;
		cfg.record_frame_plus_one = sim_rng_range(rng, 2u) != 0u;
		cfg.retire_until_next_vsync = sim_rng_range(rng, 2u) != 0u;
		cfg.rewrite_mode_id = sim_rng_range(rng, 2u) != 0u;
		cfg.stale_vsync_after_reset_set = sim_rng_range(rng, 2u) != 0u;
		cfg.ts_hz = (sim_rng_range(rng, 4u) == 0u) ? 0u : 100000000u;
	}

	cfg.num_dcs = num_dcs;
	for (d = 0u; d < GHCI_MODEL_MAX_DCS; d++)
		cfg.has_cursor[d] = has_curs;
	cfg.depth_ctrl = depth2 ? 2u : 8u;
	cfg.depth_prim = depth2 ? 2u : 8u;
	cfg.depth_curs = 8u;
	cfg.shared_queues = (share_mode != 0u);
	cfg.single_busy_flag = (share_mode == 2u);
	cfg.ev_order = (enum ghci_model_ev_order)ord;
	cfg.ts_jitter_ticks = (uint8_t)jit;
	cfg.cap_disp_protected = false;
	cfg.ctrl_exec_ns = 200000ULL;
	return cfg;
}

/* ---- Randomized interleaved driver (200 events per seed) ---- */

static void
run_random_seed(uint64_t seed)
{
	struct sim_drv *drv;
	struct ghci_dsq_cfg cfg;
	uint64_t rng;
	uint32_t ev_i;
	uint32_t d;

	drv = &g_drv;
	rng = seed ^ 0xA5A55A5A12345678ULL;
	if (rng == 0u)
		rng = 1u;
	cfg = sim_cfg_for_seed(seed, &rng);
	sim_init(drv, &cfg, seed, "random");
	if (drv->failed)
		return;

	/* Start by requesting an initial light on DC 0 so activity begins early. */
	{
		struct ghci_want w;

		w = sim_make_light_want(drv, sim_mode_vga(), false, 0u,
					cfg.has_cursor[0] ? 1 : -1,
					10, 10, true);
		sim_request_modeset(drv, 0u, &w);
	}

	for (ev_i = 0u; ev_i < SIM_RANDOM_EVENTS && !drv->failed; ev_i++) {
		uint32_t roll;

		d = sim_rng_range(&rng, drv->num_dcs);
		roll = sim_rng_range(&rng, 100u);

		if (roll < 22u) {
			/* Flip primary, cursor, or both (occasionally protected). */
			struct ghci_want w;
			uint32_t ch;
			uint32_t p_idx;
			bool with_ev;
			bool push_now;

			memset(&w, 0, sizeof(w));
			ch = 0u;
			if (!cfg.has_cursor[d] || sim_rng_range(&rng, 3u) != 0u) {
				p_idx = (sim_rng_range(&rng, 16u) == 0u) ?
					SIM_PROT_IMG_FIRST :
					sim_rng_range(&rng, 10u);
				w.img[GHCI_PL_PRIM] = sim_make_img(drv, p_idx,
								   false);
				ch |= GHCI_CH_PRIM;
			}
			if (cfg.has_cursor[d] && sim_rng_range(&rng, 2u) != 0u) {
				if (sim_rng_range(&rng, 5u) == 0u) {
					w.img[GHCI_PL_CURS].ref = NULL;
				} else {
					uint32_t c_idx;

					c_idx = 10u + sim_rng_range(&rng, 8u);
					w.img[GHCI_PL_CURS] =
						sim_make_img(drv, c_idx, true);
				}
				ch |= GHCI_CH_CURS;
			}
			if (ch == 0u) {
				w.img[GHCI_PL_PRIM] =
					sim_make_img(drv,
						     sim_rng_range(&rng, 10u),
						     false);
				ch = GHCI_CH_PRIM;
			}
			with_ev = (sim_rng_range(&rng, 2u) != 0u);
			push_now = (sim_rng_range(&rng, 4u) != 0u);
			(void)sim_update(drv, d, &w, ch, with_ev, push_now);
		} else if (roll < 32u) {
			/* Cursor position-only update or show/hide toggle. */
			struct ghci_want w;

			memset(&w, 0, sizeof(w));
			w.x = (int16_t)sim_rng_range(&rng, 400u);
			w.y = (int16_t)sim_rng_range(&rng, 300u);
			w.show = (sim_rng_range(&rng, 3u) != 0u);
			(void)sim_update(drv, d, &w, GHCI_CH_POS,
					 sim_rng_range(&rng, 4u) == 0u,
					 sim_rng_range(&rng, 2u) != 0u);
		} else if (roll < 42u) {
			/* Modeset: LIGHT (VGA / HD / 4K) or DARKEN. */
			struct ghci_want w;
			uint32_t kind;

			kind = sim_rng_range(&rng, 5u);
			if (kind == 0u) {
				memset(&w, 0, sizeof(w));
				w.on = false;
			} else {
				GhciDisplayModeDesc md;
				bool scdc;
				int c_idx;

				scdc = (kind == 4u);
				md = (kind == 4u) ? sim_mode_4k() :
				     ((kind == 3u) ? sim_mode_hd() :
						     sim_mode_vga());
				c_idx = (cfg.has_cursor[d] &&
					 sim_rng_range(&rng, 3u) != 0u) ?
					(int)(10u + sim_rng_range(&rng, 6u)) :
					-1;
				w = sim_make_light_want(
					drv, md, scdc,
					sim_rng_range(&rng, 10u), c_idx,
					(int16_t)sim_rng_range(&rng, 200u),
					(int16_t)sim_rng_range(&rng, 200u),
					sim_rng_range(&rng, 2u) != 0u);
			}
			sim_request_modeset(drv, d, &w);
		} else if (roll < 47u) {
			/* GPU CTRL.RESET (including consecutive reset mid-restore). */
			bool state_lost;

			state_lost = (sim_rng_range(&rng, 10u) == 0u);
			sim_start_reset(drv, state_lost);
		} else if (roll < 51u) {
			/* GPU fault (including fault mid-restore). */
			sim_trace(drv, d, TR_FAULT, 0u, 0u, 0u);
			sim_mark_all_ev_anomaly(drv);
			if (sim_rng_range(&rng, 3u) == 0u)
				drv->hw.fault_on_decode_countdown =
					1u + sim_rng_range(&rng, 3u);
			else
				ghci_model_trigger_fault(&drv->hw);
		} else if (roll < 58u) {
			/* Pixel clock / VSYNC stop or resume, or stuck DC type. */
			uint32_t mode;

			mode = sim_rng_range(&rng, 4u);
			if (mode == 0u) {
				ghci_model_set_vsync_stopped(&drv->hw, d, true);
				sim_mark_ev_anomaly(drv, d);
				sim_trace(drv, d, TR_CLOCK_STOP, 0u, 0u, 0u);
			} else if (mode == 1u) {
				ghci_model_set_vsync_stopped(&drv->hw, d, false);
				ghci_model_set_stuck(&drv->hw, d,
						     GHCI_MODEL_STUCK_NONE);
				sim_trace(drv, d, TR_CLOCK_RESUME, 0u, 0u, 0u);
			} else if (mode == 2u) {
				ghci_model_set_stuck(&drv->hw, d,
						     GHCI_MODEL_STUCK_CLOCK_STOP);
				sim_mark_ev_anomaly(drv, d);
				sim_trace(drv, d, TR_STUCK_SET, 1u, 0u, 0u);
			} else {
				ghci_model_set_stuck(&drv->hw, d,
						     GHCI_MODEL_STUCK_CURSOR_AXI);
				sim_mark_ev_anomaly(drv, d);
				sim_trace(drv, d, TR_STUCK_SET, 2u, 0u, 0u);
			}
		} else if (roll < 65u) {
			/* I2C transfer (short, or long holding ctrl_mutex). */
			bool long_hold;
			uint64_t dur;
			uint64_t hold;

			long_hold = (sim_rng_range(&rng, 4u) == 0u);
			dur = (5ULL + (uint64_t)sim_rng_range(&rng, 20u)) *
			      GHCI_MS;
			hold = long_hold ? (1300ULL * GHCI_MS) : 0u;
			if (long_hold)
				sim_mark_ev_anomaly(drv, d);
			sim_start_i2c(drv, d, dur, hold,
				      (sim_rng_range(&rng, 5u) == 0u) ?
				      GHCI_DISP_I2C_STATUS_NACK :
				      GHCI_DISP_I2C_STATUS_OK);
		} else if (roll < 72u) {
			/* Inject DMA write failure, mode rejection, or emit fail. */
			uint32_t kind;

			kind = sim_rng_range(&rng, 6u);
			sim_mark_ev_anomaly(drv, d);
			sim_trace(drv, d, TR_DROP_INJECT, (uint16_t)kind, 0u, 0u);
			if (kind == 0u)
				drv->hw.dc[d].drop_next_flip_rec = true;
			else if (kind == 1u)
				drv->hw.dc[d].drop_next_comp = true;
			else if (kind == 2u)
				drv->hw.dc[d].fail_next_ev_write = true;
			else if (kind == 3u)
				drv->hw.dc[d].drop_next_output = true;
			else if (kind == 4u)
				drv->inject_emit_fail = true;
			else
				drv->hw.dc[d].reject_mode_status =
					GHCI_DISP_MODE_STATUS_UNSUPPORTED;
		} else if (roll < 77u) {
			/* Toggle vblank watch or temporarily block/unblock DSQ room. */
			uint32_t kind;

			kind = sim_rng_range(&rng, 3u);
			if (kind == 0u) {
				ghci_out_vbl_enable(&drv->dc[d].o,
						    !drv->dc[d].o.vbl_on,
						    drv->now_ns);
				sim_update_watch(drv, d, false);
			} else if (kind == 1u) {
				/* Temporarily saturate DSQ limit via stuck counter. */
				if (drv->dsq.prim < SIM_DSQ_PRIM_LIM &&
				    drv->hw.blocked_prim == 0u) {
					drv->hw.blocked_prim =
						(uint8_t)(SIM_DSQ_PRIM_LIM -
							  drv->dsq.prim);
					drv->dsq.prim = SIM_DSQ_PRIM_LIM;
					sim_mark_all_ev_anomaly(drv);
					sim_trace(drv, d, TR_DSQ_BLOCK, 1u,
						  drv->hw.blocked_prim, 0u);
				}
			} else if (drv->hw.blocked_prim > 0u) {
				if (drv->dsq.prim >= drv->hw.blocked_prim)
					drv->dsq.prim =
						(uint8_t)(drv->dsq.prim -
							  drv->hw.blocked_prim);
				else
					drv->dsq.prim = 0u;
				drv->hw.blocked_prim = 0u;
				drv->hw.dirty = true;
				{
					uint32_t k;

					for (k = 0u; k < drv->num_dcs; k++)
						drv->dc[k].push_work_pending =
							true;
				}
				sim_trace(drv, d, TR_DSQ_BLOCK, 0u, 0u, 0u);
			}
		} else {
			/* Advance time (small/medium step) and step driver. */
			uint32_t sub;

			sub = sim_rng_range(&rng, 4u);
			if (sub == 0u) {
				/* Micro-step to interleave inside Control/VSYNC. */
				sim_account_ev_pause(drv, 150000ULL);
				drv->now_ns += 150000ULL;
				sim_step_all(drv);
			} else if (sub == 1u) {
				sim_advance_ms(drv,
					       1u + sim_rng_range(&rng, 8u));
			} else if (sub == 2u) {
				if (sim_rng_range(&rng, 16u) == 0u)
					sim_advance_ms(drv, 280u);
				else
					sim_advance_ms(drv,
						       16u + sim_rng_range(&rng,
									   6u));
			} else {
				/* One step without advancing time. */
				sim_step_all(drv);
			}
			if (drv->reset_requested && drv->rst.st == RST_IDLE &&
			    sim_rng_range(&rng, 2u) == 0u)
				sim_start_reset(drv, false);
			continue;
		}

		/* Service pending reset requests occasionally (not always immediately). */
		if (drv->reset_requested && drv->rst.st == RST_IDLE &&
		    sim_rng_range(&rng, 2u) == 0u) {
			sim_start_reset(drv, false);
		} else {
			bool hw_was_dirty;

			hw_was_dirty = drv->hw.dirty;
			sim_step_core(drv, true);
			if (hw_was_dirty || drv->hw.dirty || (ev_i & 3u) == 0u)
				sim_check_step_invariants(drv);
			else
				check_events_returned_once(drv);
		}
	}

	if (drv->failed)
		return;

	/* Clean recovery phase: release injected faults, clocks, and DSQ block. */
	if (drv->hw.blocked_prim > 0u) {
		if (drv->dsq.prim >= drv->hw.blocked_prim)
			drv->dsq.prim = (uint8_t)(drv->dsq.prim -
						  drv->hw.blocked_prim);
		else
			drv->dsq.prim = 0u;
		drv->hw.blocked_prim = 0u;
	}
	drv->hw.blocked_ctrl = 0u;
	drv->hw.blocked_curs = 0u;
	drv->hw.fault_on_decode_countdown = 0u;
	drv->hw.ring_paused = false;
	drv->hw.dirty = true;
	drv->inject_emit_fail = false;

	for (d = 0u; d < drv->num_dcs; d++) {
		drv->hw.dc[d].drop_next_flip_rec = false;
		drv->hw.dc[d].drop_next_comp = false;
		drv->hw.dc[d].drop_next_output = false;
		drv->hw.dc[d].fail_next_ev_write = false;
		drv->hw.dc[d].reject_mode_status = 0u;
		ghci_model_set_vsync_stopped(&drv->hw, d, false);
		ghci_model_set_stuck(&drv->hw, d, GHCI_MODEL_STUCK_NONE);
		drv->hw.dc[d].cursor_reloading = false;
		drv->dc[d].push_work_pending = true;
	}

	/* Recover from any active fault, AXI stall, DEAD state, or dropped comp. */
	{
		bool need_reset;

		need_reset = drv->hw.faulted || drv->hw.axi_stuck ||
			     !drv->hw.running || drv->reset_requested;
		for (d = 0u; d < drv->num_dcs; d++) {
			if (drv->dc[d].o.life == GHCI_LIFE_DEAD)
				need_reset = true;
			if ((drv->dc[d].slot[0].st == GHCI_SLOT_TIMEDOUT &&
			     !ghci_model_slot_dma_live(&drv->hw, d, 0)) ||
			    (drv->dc[d].slot[1].st == GHCI_SLOT_TIMEDOUT &&
			     !ghci_model_slot_dma_live(&drv->hw, d, 1)))
				need_reset = true;
		}
		if (need_reset && !drv->disp_abandoned)
			sim_start_reset(drv, false);
	}

	/* Drain up to 65 s so 60 s long-heal timers can complete. */
	sim_drain(drv, drv->disp_abandoned ? 500u : 65000u);
	if (drv->failed)
		return;

	/*
	 * A completion write dropped during the final random events can time
	 * out a slot during drain; a subsequent CTRL.RESET recovers it cleanly.
	 */
	if (!drv->disp_abandoned) {
		bool stuck_slot;

		stuck_slot = false;
		for (d = 0u; d < drv->num_dcs; d++) {
			if ((drv->dc[d].slot[0].st == GHCI_SLOT_TIMEDOUT &&
			     !ghci_model_slot_dma_live(&drv->hw, d, 0)) ||
			    (drv->dc[d].slot[1].st == GHCI_SLOT_TIMEDOUT &&
			     !ghci_model_slot_dma_live(&drv->hw, d, 1)))
				stuck_slot = true;
		}
		if (stuck_slot) {
			sim_start_reset(drv, false);
			sim_drain(drv, 65000u);
			if (drv->failed)
				return;
		}
	}

	/* Verify final scanout state and liveness for all non-abandoned displays. */
	check_final_image_matches_want(drv);
	check_wanted_display_not_stuck_dark(drv);
	if (drv->failed)
		return;

	/* Shut down all displays cleanly and verify zero leaked references. */
	sim_shutdown_all(drv);
}

/* ---- Main entry point ---- */

int
main(int argc, char **argv)
{
	uint64_t num_seeds;
	uint64_t seed;
	clock_t t0;
	clock_t t1;
	double secs;

	t0 = clock();

	if (argc >= 2) {
		char *end;

		end = NULL;
		seed = (uint64_t)strtoull(argv[1], &end, 0);
		if (end == argv[1] || (end != NULL && *end != '\0')) {
			fprintf(stderr, "invalid seed: %s\n", argv[1]);
			return 2;
		}
		g_verbose_single = true;
		run_random_seed(seed);
		t1 = clock();
		secs = (double)(t1 - t0) / (double)CLOCKS_PER_SEC;
		if (g_failures != 0)
			return 1;
		printf("PASS: seed %" PRIu64 " (%" PRIu64 " checks, %.3fs)\n",
		       seed, g_checks, secs);
		return 0;
	}

	/* Run all 14 deterministic scenarios first. */
	scenario_normal_light_flip_darken();
	scenario_reset_flip_three_overlaps();
	scenario_three_restore_faults_give_up_display();
	scenario_i2c_outlives_reset_and_slot1_release();
	scenario_dropped_record_probe_take();
	scenario_vsync_stop_hang_and_one_sec_heal();
	scenario_one_of_two_dcs_stuck();
	scenario_removed_cursor_image();
	scenario_continuous_cursor_updates_during_light();
	scenario_stale_vsync_after_reset_set();
	scenario_need_scdc_mode_lost_on_reset();
	scenario_reset_during_active_probe_then_modeset();
	scenario_failed_reset_dead_then_successful_reset_recovers();
	scenario_long_slow_client_job_behind_modeset_no_reset();
	scenario_event_setup_stale_comp_and_undo();
	scenario_teardown_dead_and_late_access();

	if (g_failures != 0) {
		fprintf(stderr, "FAILED in deterministic scenarios (%d failures)\n",
			g_failures);
		return 1;
	}

	num_seeds = SIM_DEFAULT_SEEDS;
	{
		const char *env;

		env = getenv("GHCI_MODEL_SEEDS");
		if (env != NULL && env[0] != '\0') {
			char *end;
			unsigned long long v;

			end = NULL;
			v = strtoull(env, &end, 10);
			if (end != env && (end == NULL || *end == '\0') &&
			    v > 0ULL)
				num_seeds = (uint64_t)v;
		}
	}

	for (seed = 0u; seed < num_seeds; seed++) {
		run_random_seed(seed);
		if (g_failures != 0)
			break;
	}

	t1 = clock();
	secs = (double)(t1 - t0) / (double)CLOCKS_PER_SEC;

	if (g_failures != 0) {
		fprintf(stderr,
			"FAILED: %d failure(s) after %" PRIu64 " checks (%.3fs)\n",
			g_failures, g_checks, secs);
		return 1;
	}

	printf("PASS: 16 scenarios + %" PRIu64 " randomized seeds "
	       "(%" PRIu64 " checks, %.3fs)\n",
	       num_seeds, g_checks, secs);
	return 0;
}
