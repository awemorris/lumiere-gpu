/* SPDX-License-Identifier: Zlib */
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Behavioral hardware model of the GHCI display service queues (DSQ), primary
 * ring command processor, per-display scanout controllers, completion and flip
 * record writebacks, event rings, and configurable hardware quirks.
 *
 * Written directly from the GHCI display specification and hardware behavior
 * descriptions for host-side verification of the display state machine.
 */

#ifndef GHCI_DSQ_MODEL_H
#define GHCI_DSQ_MODEL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "ghci_cmd.h"
#include "ghci_regs.h"

#define GHCI_MODEL_MAX_DCS          3u
#define GHCI_MODEL_RING_CAP         128u
#define GHCI_MODEL_DSQ_MAX          8u
#define GHCI_MODEL_RECORDS          8u
#define GHCI_MODEL_EVENTS           64u
#define GHCI_MODEL_PAYLOAD          384u
#define GHCI_MODEL_MAX_READ_IMGS    32u
#define GHCI_MODEL_FRAME_NS_DEF     16666667ULL
#define GHCI_MODEL_SPLIT_DELAY_NS   1000ULL
#define GHCI_MODEL_STALE_DELAY_NS   2000ULL

/* Simulated DMA page layout matching the driver's per-display DMA page. */
struct ghci_model_page {
	GhciFlipRecord record[2][GHCI_MODEL_RECORDS];
	uint64_t comp[2];
	uint8_t payload[2][GHCI_MODEL_PAYLOAD];
	GhciDisplayEventRecord event[GHCI_MODEL_EVENTS];
};

/* Stuck display controller failure modes. */
enum ghci_model_stuck {
	GHCI_MODEL_STUCK_NONE = 0,
	/* Pixel clock or VSYNC stops; CTRL.RESET completes, DC stays blocked. */
	GHCI_MODEL_STUCK_CLOCK_STOP,
	/* Cursor reload stalls AXI on ENABLE 0->1; CTRL.RESET fails with AXI_STUCK. */
	GHCI_MODEL_STUCK_CURSOR_AXI
};

/* Relative writeback ordering of VSYNC event vs flip record on one blanking. */
enum ghci_model_ev_order {
	GHCI_MODEL_ORD_EV_FIRST = 0,
	GHCI_MODEL_ORD_REC_FIRST,
	GHCI_MODEL_ORD_ALTERNATE
};

/* Hardware configuration and quirk toggles. */
struct ghci_dsq_cfg {
	uint32_t num_dcs;
	bool has_cursor[GHCI_MODEL_MAX_DCS];
	uint8_t depth_ctrl;
	uint8_t depth_prim;
	uint8_t depth_curs;
	/* Single shared queue per command class across all displays. */
	bool shared_queues;
	/* Single execution busy flag per queue class across all displays. */
	bool single_busy_flag;
	/* Reload preserved cursor buffer on ENABLE 0->1 even when hidden. */
	bool cursor_reload_on_enable;
	/* Flip record and state snapshot report post-increment frame_count. */
	bool record_frame_plus_one;
	enum ghci_model_ev_order ev_order;
	/* Timestamp offset (ticks) between VSYNC event and flip record. */
	uint8_t ts_jitter_ticks;
	/* Replaced primary image stays readable until the following VSYNC. */
	bool retire_until_next_vsync;
	/* Device rewrites active_mode.mode_id in state snapshots. */
	bool rewrite_mode_id;
	/* VSYNC occurring during RESET=1 can emit a stale event after comp. */
	bool stale_vsync_after_reset_set;
	/* Whether display scanout may read protected physical pages. */
	bool cap_disp_protected;
	/* Constant-rate device timestamp frequency in Hz (0 means unknown). */
	uint32_t ts_hz;
	/* Normal Control command execution latency in ns. */
	uint64_t ctrl_exec_ns;
};

/* Packet types accepted by the simulated primary ring. */
enum ghci_model_cmd_kind {
	GHCI_MCMD_NOP = 0,
	GHCI_MCMD_CLIENT_JOB,
	GHCI_MCMD_FENCE,
	GHCI_MCMD_DISP_SET,
	GHCI_MCMD_FLIP,
	GHCI_MCMD_DISP_SET_MODE,
	GHCI_MCMD_QUERY_STATE,
	GHCI_MCMD_SET_CURSOR,
	GHCI_MCMD_EVENT_SETUP,
	GHCI_MCMD_I2C_XFER
};

/* One command packet stored in the primary ring or in a DSQ. */
struct ghci_model_cmd {
	enum ghci_model_cmd_kind kind;
	uint32_t dc;
	uint32_t flags;
	uint64_t fence_val;
	uint64_t comp_val;
	uint64_t *comp_ptr;
	void *payload_ptr;
	int slot_idx;

	/* Flip parameters. */
	uint8_t plane;
	uint64_t base;
	uint32_t stride;
	uint8_t format;
	uint32_t cookie;
	GhciFlipRecord *rec_ptr;
	bool protected_page;

	/* Cursor position parameters. */
	int16_t cur_x;
	int16_t cur_y;
	bool cur_show;

	/* Event ring setup parameters. */
	bool ev_enable;
	GhciDisplayEventRecord *ev_ring;
	uint32_t ev_cap;
	uint32_t ev_mask;

	/* I2C transfer or client job parameters. */
	uint64_t duration_ns;
	uint16_t i2c_status;
	uint16_t xfer_bytes;

	/* Internal ordering and completion timing assigned by CP. */
	uint64_t seq_id;
	uint64_t done_at_ns;
};

/* Fixed-capacity FIFO representing one Display Service Queue. */
struct ghci_model_q {
	struct ghci_model_cmd items[GHCI_MODEL_DSQ_MAX];
	uint8_t head;
	uint8_t count;
	uint8_t cap;
};

/* Per-display hardware controller state. */
struct ghci_model_dc {
	bool enable;
	bool test_pattern;
	bool connected;
	bool underflow;
	bool mode_valid;
	GhciDisplayModeDesc active_mode;
	uint64_t frame_ns;
	uint32_t frame_count;
	uint64_t next_vsync_ns;

	/* Active and retiring scanout image addresses. */
	bool has_image;
	uint64_t active_fb_base;
	uint32_t active_fb_stride;
	uint8_t scanout_format;
	bool has_retire_fb;
	uint64_t retire_fb_base;

	/* Active cursor image and attributes. */
	bool has_cursor_image;
	uint64_t active_cursor_base;
	bool cursor_visible;
	int16_t cursor_x;
	int16_t cursor_y;
	bool cursor_reloading;

	uint32_t last_flip_cookie[2];

	/* Event ring configuration and sequencing. */
	bool ev_enabled;
	bool ev_write_error;
	GhciDisplayEventRecord *ev_ring;
	uint32_t ev_cap;
	uint32_t ev_mask;
	uint64_t ev_setup_base;
	uint64_t ev_next_seq;
	uint64_t last_event_seq;

	/* Latched flips inside the display controller (continue across reset). */
	bool has_latched[2];
	struct ghci_model_cmd latched[2];

	/* Deferred flip record writebacks (held during fault/halt or split order). */
	bool has_def_rec[2];
	GhciFlipRecord *def_rec_ptr[2];
	GhciFlipRecord def_rec_val[2];
	uint64_t def_rec_seq_id[2];
	uint64_t def_rec_at_ns[2];
	bool def_rec_drop[2];

	/* Deferred VSYNC event writeback (for record-before-event ordering). */
	bool has_def_vsync;
	uint32_t def_vsync_frame;
	uint64_t def_vsync_ts;
	uint64_t def_vsync_at_ns;

	/* Delayed stale VSYNC event delivered after DISP_SET(RESET=1) completes. */
	bool has_stale_vsync;
	uint32_t stale_vsync_frame;
	uint64_t stale_vsync_ts;
	uint64_t stale_vsync_at_ns;

	/* Currently executing non-I2C Control command on this display. */
	bool ctrl_active;
	struct ghci_model_cmd ctrl_cmd;

	/* Currently executing I2C transfer (runs to STOP across CTRL.RESET). */
	bool i2c_active;
	bool i2c_deferred_write;
	struct ghci_model_cmd i2c_cmd;

	/* Dynamic fault and error injection knobs for this display. */
	enum ghci_model_stuck stuck_kind;
	bool vsync_stopped;
	bool drop_next_flip_rec;
	bool drop_next_comp;
	bool drop_next_output;
	bool fail_next_ev_write;
	uint32_t reject_mode_status;
	bool ord_flip;
};

/* Top-level hardware model state. */
struct ghci_dsq_model {
	struct ghci_dsq_cfg cfg;
	uint64_t now_ns;

	bool running;
	bool faulted;
	bool halted;
	bool axi_stuck;
	bool ring_paused;
	bool dirty;
	uint32_t fault_on_decode_countdown;

	/* Permanently occupied DSQ slots for full-DSQ stress injection. */
	uint8_t blocked_ctrl;
	uint8_t blocked_prim;
	uint8_t blocked_curs;

	/* Primary command ring. */
	struct ghci_model_cmd ring[GHCI_MODEL_RING_CAP];
	uint32_t rptr;
	uint32_t wptr;
	uint64_t ring_busy_until_ns;
	uint64_t fence_mem;

	/* Service queues (index 0 only when shared_queues is true). */
	struct ghci_model_q q_ctrl[GHCI_MODEL_MAX_DCS];
	struct ghci_model_q q_prim[GHCI_MODEL_MAX_DCS];
	struct ghci_model_q q_curs[GHCI_MODEL_MAX_DCS];

	uint64_t next_seq_id;
	struct ghci_model_dc dc[GHCI_MODEL_MAX_DCS];

	/* Diagnostic counters inspected by test assertions. */
	uint32_t dsq_overflow_stalls;
	uint64_t total_flips_taken[GHCI_MODEL_MAX_DCS];
	uint64_t total_reset_sets[GHCI_MODEL_MAX_DCS];
	uint64_t total_resets;
	uint64_t total_failed_resets;
};

/* Computes one frame duration in nanoseconds from a mode descriptor. */
static inline uint64_t
ghci_model_mode_frame_ns(const GhciDisplayModeDesc *m)
{
	uint64_t num;
	uint64_t ns;

	if (m == NULL || m->pixel_clock_khz == 0u ||
	    m->htotal == 0u || m->vtotal == 0u)
		return GHCI_MODEL_FRAME_NS_DEF;

	num = (uint64_t)m->htotal * (uint64_t)m->vtotal * 1000000ULL;
	ns = num / (uint64_t)m->pixel_clock_khz;
	return (ns == 0u) ? 1ULL : ns;
}

/* Converts nanoseconds to constant-rate device timestamp ticks without overflow. */
static inline uint64_t
ghci_model_ns_to_ticks(uint32_t ts_hz, uint64_t ns)
{
	uint64_t secs;
	uint64_t rem;

	if (ts_hz == 0u)
		return 0u;

	secs = ns / 1000000000ULL;
	rem = ns % 1000000000ULL;
	return secs * (uint64_t)ts_hz + (rem * (uint64_t)ts_hz) / 1000000000ULL;
}

/* Sets a mode descriptor to the unset hardware state. */
static inline void
ghci_model_mode_unset(GhciDisplayModeDesc *m)
{
	memset(m, 0, sizeof(*m));
	m->struct_bytes = (uint32_t)sizeof(*m);
	m->mode_id = GHCI_DISP_MODE_ID_ARBITRARY;
}

/* Evaluates mode descriptor validity according to the specification rules. */
static inline uint32_t
ghci_model_validate_mode(const GhciDisplayModeDesc *m)
{
	uint32_t i;

	if (m->struct_bytes != (uint32_t)sizeof(*m))
		return GHCI_DISP_MODE_STATUS_INVALID_DESC;
	if ((m->flags & ~(GHCI_DISP_MODE_FLAG_HSYNC_POS |
			  GHCI_DISP_MODE_FLAG_VSYNC_POS)) != 0u)
		return GHCI_DISP_MODE_STATUS_INVALID_DESC;
	for (i = 0u; i < 6u; i++) {
		if (m->reserved[i] != 0u)
			return GHCI_DISP_MODE_STATUS_INVALID_DESC;
	}
	if (m->pixel_clock_khz == 0u)
		return GHCI_DISP_MODE_STATUS_INVALID_DESC;
	if (m->hactive == 0u || m->hactive > m->hsync_start ||
	    m->hsync_start >= m->hsync_end || m->hsync_end > m->htotal)
		return GHCI_DISP_MODE_STATUS_INVALID_DESC;
	if (m->vactive == 0u || m->vactive > m->vsync_start ||
	    m->vsync_start >= m->vsync_end || m->vsync_end > m->vtotal)
		return GHCI_DISP_MODE_STATUS_INVALID_DESC;

	return GHCI_DISP_MODE_STATUS_OK;
}

/* Returns the queue index for display d under the current queue sharing mode. */
static inline uint32_t
ghci_model_q_idx(const struct ghci_dsq_model *m, uint32_t d)
{
	return m->cfg.shared_queues ? 0u : d;
}

/* Appends an item to a FIFO queue; caller must check room first. */
static inline void
ghci_model_q_push(struct ghci_model_q *q, const struct ghci_model_cmd *cmd)
{
	uint8_t tail;

	tail = (uint8_t)((q->head + q->count) % GHCI_MODEL_DSQ_MAX);
	q->items[tail] = *cmd;
	q->count++;
}

/* Removes and returns the head item of a non-empty FIFO queue. */
static inline struct ghci_model_cmd
ghci_model_q_pop(struct ghci_model_q *q)
{
	struct ghci_model_cmd cmd;

	cmd = q->items[q->head];
	q->head = (uint8_t)((q->head + 1u) % GHCI_MODEL_DSQ_MAX);
	q->count--;
	return cmd;
}

/* Peeks at the head item of a non-empty FIFO queue. */
static inline const struct ghci_model_cmd *
ghci_model_q_peek(const struct ghci_model_q *q)
{
	return &q->items[q->head];
}

/* Initializes the hardware model with the provided configuration. */
static inline void
ghci_model_init(struct ghci_dsq_model *m, const struct ghci_dsq_cfg *cfg)
{
	uint32_t d;

	m->cfg = *cfg;
	if (m->cfg.num_dcs == 0u || m->cfg.num_dcs > GHCI_MODEL_MAX_DCS)
		m->cfg.num_dcs = 1u;
	if (m->cfg.depth_ctrl == 0u || m->cfg.depth_ctrl > GHCI_MODEL_DSQ_MAX)
		m->cfg.depth_ctrl = GHCI_MODEL_DSQ_MAX;
	if (m->cfg.depth_prim == 0u || m->cfg.depth_prim > GHCI_MODEL_DSQ_MAX)
		m->cfg.depth_prim = GHCI_MODEL_DSQ_MAX;
	if (m->cfg.depth_curs == 0u || m->cfg.depth_curs > GHCI_MODEL_DSQ_MAX)
		m->cfg.depth_curs = GHCI_MODEL_DSQ_MAX;

	m->now_ns = 0u;
	m->running = true;
	m->faulted = false;
	m->halted = false;
	m->axi_stuck = false;
	m->ring_paused = false;
	m->dirty = true;
	m->fault_on_decode_countdown = 0u;
	m->blocked_ctrl = 0u;
	m->blocked_prim = 0u;
	m->blocked_curs = 0u;
	m->rptr = 0u;
	m->wptr = 0u;
	m->ring_busy_until_ns = 0u;
	m->fence_mem = 0u;
	m->next_seq_id = 0u;
	m->dsq_overflow_stalls = 0u;
	m->total_resets = 0u;
	m->total_failed_resets = 0u;

	for (d = 0u; d < GHCI_MODEL_MAX_DCS; d++) {
		m->q_ctrl[d].head = 0u;
		m->q_ctrl[d].count = 0u;
		m->q_ctrl[d].cap = m->cfg.depth_ctrl;
		m->q_prim[d].head = 0u;
		m->q_prim[d].count = 0u;
		m->q_prim[d].cap = m->cfg.depth_prim;
		m->q_curs[d].head = 0u;
		m->q_curs[d].count = 0u;
		m->q_curs[d].cap = m->cfg.depth_curs;
		m->total_flips_taken[d] = 0u;
		m->total_reset_sets[d] = 0u;
		memset(&m->dc[d], 0, sizeof(m->dc[d]));
		m->dc[d].connected = true;
		m->dc[d].frame_ns = GHCI_MODEL_FRAME_NS_DEF;
		m->dc[d].ev_next_seq = 1u;
		ghci_model_mode_unset(&m->dc[d].active_mode);
	}
}

/* Writes one event record to a display's event ring if enabled. */
static inline void
ghci_model_emit_event(struct ghci_dsq_model *m, uint32_t d,
		      uint32_t event_type, uint32_t frame_count,
		      uint64_t ts, uint32_t payload)
{
	struct ghci_model_dc *dc;
	uint32_t bit;
	uint64_t seq;
	uint32_t slot;

	dc = &m->dc[d];
	if (!dc->ev_enabled || dc->ev_ring == NULL || dc->ev_cap == 0u)
		return;
	if (m->faulted || m->halted)
		return;

	bit = 0u;
	if (event_type == GHCI_DISP_EVENT_VSYNC)
		bit = GHCI_DISP_EVENT_MASK_VSYNC;
	else if (event_type == GHCI_DISP_EVENT_HOTPLUG)
		bit = GHCI_DISP_EVENT_MASK_HOTPLUG;
	else if (event_type == GHCI_DISP_EVENT_UNDERFLOW)
		bit = GHCI_DISP_EVENT_MASK_UNDERFLOW;
	else if (event_type == GHCI_DISP_EVENT_DISP_ERROR)
		bit = GHCI_DISP_EVENT_MASK_DISP_ERROR;

	if ((dc->ev_mask & bit) == 0u)
		return;

	/* Simulated event-ring DMA write failure disables the ring per spec. */
	if (dc->fail_next_ev_write) {
		dc->fail_next_ev_write = false;
		dc->ev_enabled = false;
		dc->ev_write_error = true;
		return;
	}

	seq = dc->ev_next_seq++;
	slot = (uint32_t)((seq - dc->ev_setup_base) & ((uint64_t)dc->ev_cap - 1ULL));
	dc->ev_ring[slot].timestamp = ts;
	dc->ev_ring[slot].event_type = event_type;
	dc->ev_ring[slot].display_id = d;
	dc->ev_ring[slot].frame_count = frame_count;
	dc->ev_ring[slot].payload = payload;
	dc->ev_ring[slot].seq = seq;
	dc->last_event_seq = seq;
}

/* Writes a flip record to host memory or simulates a dropped record write. */
static inline void
ghci_model_write_flip_rec(struct ghci_dsq_model *m, uint32_t d,
			  GhciFlipRecord *dst, const GhciFlipRecord *val,
			  bool drop)
{
	if (dst == NULL)
		return;

	if (drop) {
		ghci_model_emit_event(m, d, GHCI_DISP_EVENT_DISP_ERROR,
				      m->dc[d].frame_count,
				      ghci_model_ns_to_ticks(m->cfg.ts_hz,
							     m->now_ns),
				      GHCI_DISP_ERR_FLIP_RECORD_WRITE);
		return;
	}

	dst->frame_count = val->frame_count;
	dst->timestamp_lo = val->timestamp_lo;
	dst->timestamp_hi = val->timestamp_hi;
	dst->value = val->value;
}

/* Writes a 64-bit Control completion word or simulates a dropped comp write. */
static inline void
ghci_model_write_comp(struct ghci_dsq_model *m, uint32_t d,
		      uint64_t *comp_ptr, uint64_t word, bool allow_drop)
{
	if (comp_ptr == NULL)
		return;

	if (allow_drop && m->dc[d].drop_next_comp) {
		m->dc[d].drop_next_comp = false;
		ghci_model_emit_event(m, d, GHCI_DISP_EVENT_DISP_ERROR,
				      m->dc[d].frame_count,
				      ghci_model_ns_to_ticks(m->cfg.ts_hz,
							     m->now_ns),
				      GHCI_DISP_ERR_COMP_WRITE);
		return;
	}

	*comp_ptr = word;
}

/* Returns the free entry count in the primary command ring. */
static inline uint32_t
ghci_model_ring_free(const struct ghci_dsq_model *m)
{
	uint32_t used;

	used = m->wptr - m->rptr;
	if (used >= GHCI_MODEL_RING_CAP)
		return 0u;
	return GHCI_MODEL_RING_CAP - used;
}

/* Submits an array of n packets atomically into the primary command ring. */
static inline int
ghci_model_ring_submit(struct ghci_dsq_model *m,
		       const struct ghci_model_cmd *cmds, uint32_t n)
{
	uint32_t i;

	if (m->axi_stuck)
		return -1;
	if (!m->running || m->faulted)
		return -2;
	if (ghci_model_ring_free(m) < n)
		return -3;

	for (i = 0u; i < n; i++) {
		m->ring[m->wptr % GHCI_MODEL_RING_CAP] = cmds[i];
		m->wptr++;
	}

	m->dirty = true;
	return 0;
}

/* Reports whether display d has an active or deferred flip/cursor op before seq_id. */
static inline bool
ghci_model_dc_has_prior_non_ctrl(const struct ghci_dsq_model *m, uint32_t d,
				 uint64_t ctrl_seq)
{
	const struct ghci_model_dc *dc;
	uint32_t qi;
	uint8_t i;
	int pl;

	dc = &m->dc[d];

	for (pl = 0; pl < 2; pl++) {
		if (dc->has_latched[pl] && dc->latched[pl].seq_id < ctrl_seq)
			return true;
		if (dc->has_def_rec[pl] && dc->def_rec_seq_id[pl] < ctrl_seq)
			return true;
	}

	qi = ghci_model_q_idx(m, d);
	for (i = 0u; i < m->q_prim[qi].count; i++) {
		const struct ghci_model_cmd *c;

		c = &m->q_prim[qi].items[(m->q_prim[qi].head + i) %
					 GHCI_MODEL_DSQ_MAX];
		if (c->dc == d && c->seq_id < ctrl_seq)
			return true;
	}

	for (i = 0u; i < m->q_curs[qi].count; i++) {
		const struct ghci_model_cmd *c;

		c = &m->q_curs[qi].items[(m->q_curs[qi].head + i) %
					 GHCI_MODEL_DSQ_MAX];
		if (c->dc == d && c->seq_id < ctrl_seq)
			return true;
	}

	return false;
}

/* Reports whether any prior Control command blocks a non-Control command seq_id. */
static inline bool
ghci_model_has_prior_ctrl(const struct ghci_dsq_model *m, uint32_t d,
			  uint64_t cmd_seq)
{
	uint32_t qi;
	uint32_t i;

	if (m->cfg.single_busy_flag) {
		for (i = 0u; i < m->cfg.num_dcs; i++) {
			if (m->dc[i].ctrl_active &&
			    m->dc[i].ctrl_cmd.seq_id < cmd_seq)
				return true;
			if (m->dc[i].i2c_active &&
			    m->dc[i].i2c_cmd.seq_id < cmd_seq)
				return true;
		}
	} else {
		if (m->dc[d].ctrl_active && m->dc[d].ctrl_cmd.seq_id < cmd_seq)
			return true;
		if (m->dc[d].i2c_active && m->dc[d].i2c_cmd.seq_id < cmd_seq)
			return true;
	}

	qi = ghci_model_q_idx(m, d);
	for (i = 0u; i < m->q_ctrl[qi].count; i++) {
		const struct ghci_model_cmd *c;

		c = &m->q_ctrl[qi].items[(m->q_ctrl[qi].head + i) %
					 GHCI_MODEL_DSQ_MAX];
		if ((m->cfg.single_busy_flag || c->dc == d) &&
		    c->seq_id < cmd_seq)
			return true;
	}

	return false;
}

/* Reports whether any Control/I2C execution unit is busy blocking display d. */
static inline bool
ghci_model_ctrl_unit_busy(const struct ghci_dsq_model *m, uint32_t d)
{
	uint32_t i;

	if (m->cfg.single_busy_flag) {
		for (i = 0u; i < m->cfg.num_dcs; i++) {
			if (m->dc[i].ctrl_active || m->dc[i].i2c_active)
				return true;
		}
		return false;
	}

	return m->dc[d].ctrl_active || m->dc[d].i2c_active;
}

/* Reports whether a plane execution unit is busy blocking display d. */
static inline bool
ghci_model_plane_unit_busy(const struct ghci_dsq_model *m, uint32_t d, int pl)
{
	uint32_t i;

	if (m->cfg.single_busy_flag) {
		for (i = 0u; i < m->cfg.num_dcs; i++) {
			if (m->dc[i].has_latched[pl] || m->dc[i].has_def_rec[pl])
				return true;
		}
		return false;
	}

	return m->dc[d].has_latched[pl] || m->dc[d].has_def_rec[pl];
}

/* Populates a GhciDisplayState snapshot from live hardware display state. */
static inline void
ghci_model_fill_state(const struct ghci_dsq_model *m, uint32_t d,
		      GhciDisplayState *st)
{
	const struct ghci_model_dc *dc;
	uint16_t sflags;

	dc = &m->dc[d];
	memset(st, 0, sizeof(*st));
	st->struct_bytes = GHCI_DISP_STATE_BASE_BYTES;

	sflags = 0u;
	if (dc->enable)
		sflags |= GHCI_DISP_STATE_ENABLE | GHCI_DISP_STATE_SCANOUT_ACTIVE;
	if (dc->test_pattern)
		sflags |= GHCI_DISP_STATE_TEST_PATTERN;
	if (dc->cursor_visible)
		sflags |= GHCI_DISP_STATE_CURSOR_VISIBLE;
	if (dc->connected)
		sflags |= GHCI_DISP_STATE_CONNECTED;
	if (dc->underflow)
		sflags |= GHCI_DISP_STATE_UNDERFLOW;
	if (dc->has_latched[0])
		sflags |= GHCI_DISP_STATE_PRIMARY_FLIP_PENDING;
	if (dc->has_latched[1])
		sflags |= GHCI_DISP_STATE_CURSOR_FLIP_PENDING;
	if (dc->has_def_rec[0] || dc->has_def_rec[1])
		sflags |= GHCI_DISP_STATE_FLIP_RECORD_PENDING;
	if (dc->has_image)
		sflags |= GHCI_DISP_STATE_HAS_IMAGE;
	if (dc->has_cursor_image)
		sflags |= GHCI_DISP_STATE_HAS_CURSOR_IMAGE;

	st->state_flags = sflags;
	st->display_id = d;
	st->scanout_format = dc->scanout_format;
	st->dc_id = (uint8_t)d;
	st->event_status = 0u;
	if (dc->ev_enabled)
		st->event_status |= GHCI_DISP_EVENT_RING_ENABLED;
	if (dc->ev_write_error)
		st->event_status |= GHCI_DISP_EVENT_STATUS_WRITE_ERROR;
	st->frame_count = dc->frame_count;
	st->last_flip_cookie_primary = dc->last_flip_cookie[0];
	st->last_flip_cookie_cursor = dc->last_flip_cookie[1];
	st->active_fb_base = dc->has_image ? dc->active_fb_base : 0u;
	st->active_fb_stride_bytes = dc->has_image ? dc->active_fb_stride : 0u;
	st->cursor_pos = ((uint32_t)(uint16_t)dc->cursor_x) |
			 (((uint32_t)(uint16_t)dc->cursor_y) << 16);
	st->last_event_seq = dc->last_event_seq;
	st->snapshot_timestamp = ghci_model_ns_to_ticks(m->cfg.ts_hz,
							m->now_ns);
	st->active_mode = dc->active_mode;
	if (dc->mode_valid && m->cfg.rewrite_mode_id)
		st->active_mode.mode_id = (d == 0u) ? 0u : 1u;
}

/* Takes or refuses one flip command on display d. */
static inline void
ghci_model_take_flip(struct ghci_dsq_model *m, uint32_t d,
		     const struct ghci_model_cmd *cmd, uint32_t rec_frame,
		     uint64_t rec_ts, bool defer_for_order)
{
	struct ghci_model_dc *dc;
	GhciFlipRecord rec;
	bool drop;
	int pl;

	dc = &m->dc[d];
	pl = (cmd->plane != 0u) ? 1 : 0;

	memset(&rec, 0, sizeof(rec));
	rec.frame_count = rec_frame;
	rec.timestamp_lo = (uint32_t)(rec_ts & 0xFFFFFFFFULL);
	rec.timestamp_hi = (uint32_t)(rec_ts >> 32);

	if (cmd->protected_page && !m->cfg.cap_disp_protected) {
		rec.value = cmd->cookie | GHCI_FLIP_RECORD_CANCELLED;
		dc->last_flip_cookie[pl] = rec.value;
		ghci_model_emit_event(m, d, GHCI_DISP_EVENT_DISP_ERROR,
				      dc->frame_count, rec_ts,
				      GHCI_DISP_ERR_PROTECTED_SCANOUT);
	} else {
		if (pl == 0) {
			if (dc->enable && dc->has_image &&
			    m->cfg.retire_until_next_vsync) {
				dc->has_retire_fb = true;
				dc->retire_fb_base = dc->active_fb_base;
			}
			dc->has_image = true;
			dc->active_fb_base = cmd->base;
			dc->active_fb_stride = cmd->stride;
			dc->scanout_format = cmd->format;
		} else {
			dc->has_cursor_image = true;
			dc->active_cursor_base = cmd->base;
		}
		rec.value = cmd->cookie;
		dc->last_flip_cookie[pl] = cmd->cookie;
		m->total_flips_taken[d]++;
	}

	drop = dc->drop_next_flip_rec;
	if (drop)
		dc->drop_next_flip_rec = false;

	if (m->faulted || m->halted || defer_for_order) {
		dc->has_def_rec[pl] = true;
		dc->def_rec_ptr[pl] = cmd->rec_ptr;
		dc->def_rec_val[pl] = rec;
		dc->def_rec_seq_id[pl] = cmd->seq_id;
		dc->def_rec_at_ns[pl] = defer_for_order ?
					(m->now_ns + GHCI_MODEL_SPLIT_DELAY_NS) :
					m->now_ns;
		dc->def_rec_drop[pl] = drop;
	} else {
		ghci_model_write_flip_rec(m, d, cmd->rec_ptr, &rec, drop);
	}
}

/* Finishes the active non-I2C Control command on display d. */
static inline void
ghci_model_finish_ctrl(struct ghci_dsq_model *m, uint32_t d)
{
	struct ghci_model_dc *dc;
	struct ghci_model_cmd cmd;
	uint64_t comp_word;

	dc = &m->dc[d];
	cmd = dc->ctrl_cmd;
	dc->ctrl_active = false;
	dc->cursor_reloading = false;

	switch (cmd.kind) {
	case GHCI_MCMD_DISP_SET: {
		bool do_reset;
		bool do_enable;
		uint32_t status;

		do_reset = (cmd.flags & GHCI_DISP_SET_FLAG_RESET) != 0u;
		do_enable = (cmd.flags & GHCI_DISP_SET_FLAG_ENABLE) != 0u;
		status = GHCI_DISP_COMP_STATUS_OK;

		if (do_reset) {
			if (dc->has_def_vsync &&
			    !m->cfg.stale_vsync_after_reset_set) {
				dc->has_def_vsync = false;
				ghci_model_emit_event(m, d,
						      GHCI_DISP_EVENT_VSYNC,
						      dc->def_vsync_frame,
						      dc->def_vsync_ts, 0u);
			}
			dc->enable = false;
			dc->test_pattern = false;
			dc->frame_count = 0u;
			dc->cursor_visible = false;
			dc->has_image = false;
			dc->active_fb_base = 0u;
			dc->active_fb_stride = 0u;
			dc->has_retire_fb = false;
			dc->retire_fb_base = 0u;
			dc->has_cursor_image = false;
			dc->active_cursor_base = 0u;
			dc->mode_valid = false;
			ghci_model_mode_unset(&dc->active_mode);
			dc->frame_ns = GHCI_MODEL_FRAME_NS_DEF;
			m->total_reset_sets[d]++;
			if (do_enable)
				status = GHCI_DISP_COMP_STATUS_INVALID_STATE;
		} else if (do_enable) {
			if (!dc->mode_valid) {
				status = GHCI_DISP_COMP_STATUS_INVALID_STATE;
			} else {
				if (!dc->enable) {
					dc->enable = true;
					dc->underflow = false;
					dc->next_vsync_ns = m->now_ns +
							    dc->frame_ns;
				}
				dc->test_pattern =
					(cmd.flags &
					 GHCI_DISP_SET_FLAG_TEST_PATTERN) != 0u;
			}
		} else {
			/* ENABLE = 0 stops scanout but preserves image addresses. */
			dc->enable = false;
			dc->has_retire_fb = false;
			dc->retire_fb_base = 0u;
		}

		comp_word = (cmd.comp_val & GHCI_DISP_COMP_VAL_MASK) |
			    ((uint64_t)status << GHCI_DISP_COMP_STATUS_SHIFT);
		ghci_model_write_comp(m, d, cmd.comp_ptr, comp_word, true);
		break;
	}

	case GHCI_MCMD_DISP_SET_MODE: {
		GhciDisplayModeDesc *md;
		bool check_only;
		uint32_t mstatus;
		uint32_t cstatus;

		md = (GhciDisplayModeDesc *)cmd.payload_ptr;
		check_only = (cmd.flags & GHCI_DISP_SET_MODE_FLAG_CHECK_ONLY) != 0u;
		cstatus = GHCI_DISP_COMP_STATUS_OK;

		if (md == NULL) {
			mstatus = GHCI_DISP_MODE_STATUS_INVALID_DESC;
		} else if (!check_only && dc->enable) {
			mstatus = GHCI_DISP_MODE_STATUS_ENABLED;
			cstatus = GHCI_DISP_COMP_STATUS_INVALID_STATE;
		} else if (dc->reject_mode_status != 0u) {
			mstatus = dc->reject_mode_status;
			dc->reject_mode_status = 0u;
		} else {
			mstatus = ghci_model_validate_mode(md);
		}

		if (md != NULL) {
			if (dc->drop_next_output) {
				dc->drop_next_output = false;
				ghci_model_emit_event(m, d,
						      GHCI_DISP_EVENT_DISP_ERROR,
						      dc->frame_count,
						      ghci_model_ns_to_ticks(
							      m->cfg.ts_hz,
							      m->now_ns),
						      GHCI_DISP_ERR_OUTPUT_WRITE);
			} else {
				md->status = mstatus;
				if (mstatus == GHCI_DISP_MODE_STATUS_OK) {
					md->actual_pclk_khz = md->pixel_clock_khz;
					md->mode_id = m->cfg.rewrite_mode_id ?
						      ((d == 0u) ? 0u : 1u) :
						      GHCI_DISP_MODE_ID_ARBITRARY;
				}
			}

			if (!check_only && mstatus == GHCI_DISP_MODE_STATUS_OK) {
				dc->mode_valid = true;
				dc->active_mode = *md;
				dc->active_mode.status = GHCI_DISP_MODE_STATUS_OK;
				dc->frame_ns = ghci_model_mode_frame_ns(md);
			}
		}

		comp_word = (cmd.comp_val & GHCI_DISP_COMP_VAL_MASK) |
			    ((uint64_t)cstatus << GHCI_DISP_COMP_STATUS_SHIFT);
		ghci_model_write_comp(m, d, cmd.comp_ptr, comp_word, true);
		break;
	}

	case GHCI_MCMD_QUERY_STATE: {
		GhciDisplayState *st;

		st = (GhciDisplayState *)cmd.payload_ptr;
		if (st != NULL) {
			if (dc->drop_next_output) {
				dc->drop_next_output = false;
				ghci_model_emit_event(m, d,
						      GHCI_DISP_EVENT_DISP_ERROR,
						      dc->frame_count,
						      ghci_model_ns_to_ticks(
							      m->cfg.ts_hz,
							      m->now_ns),
						      GHCI_DISP_ERR_OUTPUT_WRITE);
			} else {
				ghci_model_fill_state(m, d, st);
			}
		}
		comp_word = cmd.comp_val & GHCI_DISP_COMP_VAL_MASK;
		ghci_model_write_comp(m, d, cmd.comp_ptr, comp_word, true);
		break;
	}

	case GHCI_MCMD_EVENT_SETUP: {
		uint64_t setup_seq;

		setup_seq = dc->ev_next_seq;
		dc->ev_write_error = false;
		if (cmd.ev_enable) {
			dc->ev_enabled = true;
			dc->ev_ring = cmd.ev_ring;
			dc->ev_cap = cmd.ev_cap;
			dc->ev_mask = cmd.ev_mask;
			dc->ev_setup_base = setup_seq;
		} else {
			dc->ev_enabled = false;
			dc->ev_ring = NULL;
			dc->ev_cap = 0u;
			dc->ev_mask = 0u;
		}
		comp_word = setup_seq & GHCI_DISP_COMP_VAL_MASK;
		ghci_model_write_comp(m, d, cmd.comp_ptr, comp_word, true);
		break;
	}

	default:
		break;
	}
}

/* Finishes an active I2C transfer (writing its real result after STOP). */
static inline void
ghci_model_finish_i2c(struct ghci_dsq_model *m, uint32_t d)
{
	struct ghci_model_dc *dc;
	struct ghci_model_cmd cmd;
	GhciDisplayI2cBufHeader *hdr;
	uint64_t comp_word;

	dc = &m->dc[d];
	if (m->faulted || m->halted) {
		dc->i2c_deferred_write = true;
		return;
	}

	cmd = dc->i2c_cmd;
	dc->i2c_active = false;
	dc->i2c_deferred_write = false;

	hdr = (GhciDisplayI2cBufHeader *)cmd.payload_ptr;
	if (hdr != NULL) {
		hdr->status = cmd.i2c_status;
		hdr->bytes_done = (cmd.i2c_status == GHCI_DISP_I2C_STATUS_OK) ?
				  cmd.xfer_bytes : 0u;
	}

	comp_word = cmd.comp_val & GHCI_DISP_COMP_VAL_MASK;
	ghci_model_write_comp(m, d, cmd.comp_ptr, comp_word, true);
}

/* Cancels a single queued or aborted display command during CTRL.RESET. */
static inline void
ghci_model_cancel_cmd(struct ghci_dsq_model *m, const struct ghci_model_cmd *cmd)
{
	struct ghci_model_dc *dc;
	uint64_t comp_word;

	dc = &m->dc[cmd->dc];

	switch (cmd->kind) {
	case GHCI_MCMD_FLIP: {
		GhciFlipRecord rec;
		int pl;
		uint64_t ts;

		pl = (cmd->plane != 0u) ? 1 : 0;
		ts = ghci_model_ns_to_ticks(m->cfg.ts_hz, m->now_ns);
		rec.value = cmd->cookie | GHCI_FLIP_RECORD_CANCELLED;
		rec.frame_count = dc->frame_count;
		rec.timestamp_lo = (uint32_t)(ts & 0xFFFFFFFFULL);
		rec.timestamp_hi = (uint32_t)(ts >> 32);
		dc->last_flip_cookie[pl] = rec.value;
		ghci_model_write_flip_rec(m, cmd->dc, cmd->rec_ptr, &rec, false);
		break;
	}

	case GHCI_MCMD_DISP_SET_MODE: {
		GhciDisplayModeDesc *md;

		md = (GhciDisplayModeDesc *)cmd->payload_ptr;
		if (md != NULL)
			md->status = GHCI_DISP_MODE_STATUS_CANCELLED;
		comp_word = (cmd->comp_val & GHCI_DISP_COMP_VAL_MASK) |
			    GHCI_DISP_COMP_CANCEL_BIT;
		ghci_model_write_comp(m, cmd->dc, cmd->comp_ptr, comp_word, false);
		break;
	}

	case GHCI_MCMD_I2C_XFER: {
		GhciDisplayI2cBufHeader *hdr;

		hdr = (GhciDisplayI2cBufHeader *)cmd->payload_ptr;
		if (hdr != NULL) {
			hdr->status = GHCI_DISP_I2C_STATUS_CANCELLED;
			hdr->bytes_done = 0u;
		}
		comp_word = (cmd->comp_val & GHCI_DISP_COMP_VAL_MASK) |
			    GHCI_DISP_COMP_CANCEL_BIT;
		ghci_model_write_comp(m, cmd->dc, cmd->comp_ptr, comp_word, false);
		break;
	}

	case GHCI_MCMD_EVENT_SETUP:
		ghci_model_write_comp(m, cmd->dc, cmd->comp_ptr,
				      GHCI_DISP_COMP_CANCEL_BIT, false);
		break;

	case GHCI_MCMD_DISP_SET:
	case GHCI_MCMD_QUERY_STATE:
		comp_word = (cmd->comp_val & GHCI_DISP_COMP_VAL_MASK) |
			    GHCI_DISP_COMP_CANCEL_BIT;
		ghci_model_write_comp(m, cmd->dc, cmd->comp_ptr, comp_word, false);
		break;

	default:
		break;
	}
}

/* Executes CTRL.RESET = 1. Returns false if AXI_STUCK prevents reset completion. */
static inline bool
ghci_model_ctrl_reset(struct ghci_dsq_model *m, bool lose_display_state)
{
	uint32_t d;
	uint32_t qi;
	uint32_t qnum;

	m->total_resets++;

	/* Cursor reload stuck on AXI prevents CTRL.RESET from completing. */
	for (d = 0u; d < m->cfg.num_dcs; d++) {
		if (m->dc[d].stuck_kind == GHCI_MODEL_STUCK_CURSOR_AXI &&
		    m->dc[d].cursor_reloading) {
			m->axi_stuck = true;
			m->running = false;
			m->total_failed_resets++;
			return false;
		}
	}

	/* Discard undecoded ring commands without writing completions. */
	m->rptr = 0u;
	m->wptr = 0u;
	m->ring_busy_until_ns = 0u;
	m->ring_paused = false;
	m->blocked_ctrl = 0u;
	m->blocked_prim = 0u;
	m->blocked_curs = 0u;

	/* Cancel all unstarted commands queued in DSQs before reset finishes. */
	qnum = m->cfg.shared_queues ? 1u : m->cfg.num_dcs;
	for (qi = 0u; qi < qnum; qi++) {
		while (m->q_ctrl[qi].count > 0u) {
			struct ghci_model_cmd c;

			c = ghci_model_q_pop(&m->q_ctrl[qi]);
			ghci_model_cancel_cmd(m, &c);
		}
		while (m->q_prim[qi].count > 0u) {
			struct ghci_model_cmd c;

			c = ghci_model_q_pop(&m->q_prim[qi]);
			ghci_model_cancel_cmd(m, &c);
		}
		while (m->q_curs[qi].count > 0u) {
			struct ghci_model_cmd c;

			c = ghci_model_q_pop(&m->q_curs[qi]);
			ghci_model_cancel_cmd(m, &c);
		}
	}

	/* Abort active non-I2C Control commands; leave active I2C running. */
	for (d = 0u; d < m->cfg.num_dcs; d++) {
		struct ghci_model_dc *dc;

		dc = &m->dc[d];
		if (dc->ctrl_active) {
			struct ghci_model_cmd c;

			c = dc->ctrl_cmd;
			dc->ctrl_active = false;
			dc->cursor_reloading = false;
			if (c.kind == GHCI_MCMD_DISP_SET_MODE &&
			    (c.flags & GHCI_DISP_SET_MODE_FLAG_CHECK_ONLY) == 0u) {
				dc->mode_valid = false;
				ghci_model_mode_unset(&dc->active_mode);
			}
			ghci_model_cancel_cmd(m, &c);
		}

		/* Event ring is disabled and sequence resets to 1 on CTRL.RESET. */
		dc->ev_enabled = false;
		dc->ev_write_error = false;
		dc->ev_ring = NULL;
		dc->ev_cap = 0u;
		dc->ev_mask = 0u;
		dc->ev_next_seq = 1u;
		dc->has_def_vsync = false;
		dc->has_stale_vsync = false;

		if (lose_display_state) {
			dc->enable = false;
			dc->mode_valid = false;
			ghci_model_mode_unset(&dc->active_mode);
			dc->has_image = false;
			dc->active_fb_base = 0u;
			dc->has_retire_fb = false;
			dc->retire_fb_base = 0u;
			dc->has_cursor_image = false;
			dc->active_cursor_base = 0u;
			dc->cursor_visible = false;
			dc->has_latched[0] = false;
			dc->has_latched[1] = false;
			dc->has_def_rec[0] = false;
			dc->has_def_rec[1] = false;
			dc->frame_count = 0u;
		}
	}

	m->faulted = false;
	m->halted = false;
	m->axi_stuck = false;
	m->running = true;
	m->dirty = true;
	return true;
}

/* Triggers a simulated GPU fault (freezes decode and DSQ memory writes). */
static inline void
ghci_model_trigger_fault(struct ghci_dsq_model *m)
{
	m->faulted = true;
	m->dirty = true;
}

/* Stops or resumes VSYNC generation for display d. */
static inline void
ghci_model_set_vsync_stopped(struct ghci_dsq_model *m, uint32_t d, bool stopped)
{
	struct ghci_model_dc *dc;

	if (d >= m->cfg.num_dcs)
		return;
	dc = &m->dc[d];
	if (dc->vsync_stopped && !stopped && dc->enable)
		dc->next_vsync_ns = m->now_ns + dc->frame_ns;
	dc->vsync_stopped = stopped;
	m->dirty = true;
}

/* Sets or clears a stuck display controller condition on display d. */
static inline void
ghci_model_set_stuck(struct ghci_dsq_model *m, uint32_t d,
		     enum ghci_model_stuck kind)
{
	struct ghci_model_dc *dc;

	if (d >= m->cfg.num_dcs)
		return;
	dc = &m->dc[d];
	if (dc->stuck_kind != GHCI_MODEL_STUCK_NONE &&
	    kind == GHCI_MODEL_STUCK_NONE && dc->enable)
		dc->next_vsync_ns = m->now_ns + dc->frame_ns;
	dc->stuck_kind = kind;
	m->dirty = true;
}

/* Advances hardware state to target_ns, processing all events due at <= target_ns. */
static inline void
ghci_model_tick(struct ghci_dsq_model *m, uint64_t target_ns)
{
	uint32_t guard;

	if (target_ns > m->now_ns) {
		m->now_ns = target_ns;
		m->dirty = true;
	}
	if (!m->dirty)
		return;
	m->dirty = false;

	for (guard = 0u; guard < 128u; guard++) {
		bool progress;
		uint32_t d;
		uint32_t qi;
		uint32_t qnum;

		progress = false;

		/* 1-4. Service deferred writebacks, I2C, Control, and VSYNC per DC. */
		for (d = 0u; d < m->cfg.num_dcs; d++) {
			struct ghci_model_dc *dc;

			dc = &m->dc[d];

			if (!m->faulted && !m->halted) {
				if (dc->has_def_rec[0] &&
				    dc->def_rec_at_ns[0] <= m->now_ns) {
					dc->has_def_rec[0] = false;
					ghci_model_write_flip_rec(
						m, d, dc->def_rec_ptr[0],
						&dc->def_rec_val[0],
						dc->def_rec_drop[0]);
					progress = true;
				}
				if (dc->has_def_rec[1] &&
				    dc->def_rec_at_ns[1] <= m->now_ns) {
					dc->has_def_rec[1] = false;
					ghci_model_write_flip_rec(
						m, d, dc->def_rec_ptr[1],
						&dc->def_rec_val[1],
						dc->def_rec_drop[1]);
					progress = true;
				}
				if (dc->has_def_vsync &&
				    dc->def_vsync_at_ns <= m->now_ns) {
					dc->has_def_vsync = false;
					ghci_model_emit_event(
						m, d, GHCI_DISP_EVENT_VSYNC,
						dc->def_vsync_frame,
						dc->def_vsync_ts, 0u);
					progress = true;
				}
				if (dc->has_stale_vsync &&
				    dc->stale_vsync_at_ns <= m->now_ns) {
					dc->has_stale_vsync = false;
					ghci_model_emit_event(
						m, d, GHCI_DISP_EVENT_VSYNC,
						dc->stale_vsync_frame,
						dc->stale_vsync_ts, 0u);
					progress = true;
				}
			}

			if (dc->i2c_active) {
				if (dc->i2c_deferred_write && !m->faulted &&
				    !m->halted) {
					ghci_model_finish_i2c(m, d);
					progress = true;
				} else if (!dc->i2c_deferred_write &&
					   dc->i2c_cmd.done_at_ns <= m->now_ns) {
					ghci_model_finish_i2c(m, d);
					if (!dc->i2c_active)
						progress = true;
				}
			}

			if (dc->ctrl_active && !m->faulted && !m->halted) {
				if (!(dc->cursor_reloading &&
				      dc->stuck_kind ==
				      GHCI_MODEL_STUCK_CURSOR_AXI) &&
				    dc->ctrl_cmd.done_at_ns <= m->now_ns) {
					ghci_model_finish_ctrl(m, d);
					progress = true;
				}
			}

			if (dc->enable && !dc->vsync_stopped &&
			    dc->stuck_kind == GHCI_MODEL_STUCK_NONE) {
				uint32_t ev_frame;
				uint32_t rec_frame;
				uint64_t base_ts;
				uint64_t rec_ts;
				bool ev_first;
				bool took_any;
				int pl;

				if (dc->next_vsync_ns == 0u)
					dc->next_vsync_ns = m->now_ns +
							    dc->frame_ns;
				if (dc->next_vsync_ns <= m->now_ns) {
					dc->next_vsync_ns += dc->frame_ns;
					if (dc->next_vsync_ns <= m->now_ns) {
						uint64_t missed;

						missed = (m->now_ns -
							  dc->next_vsync_ns) /
							 dc->frame_ns;
						dc->frame_count +=
							(uint32_t)(missed + 1ULL);
						dc->next_vsync_ns +=
							(missed + 1ULL) *
							dc->frame_ns;
					}

					/* Previous frame's retired image is no longer read. */
					dc->has_retire_fb = false;
					dc->retire_fb_base = 0u;

					if (m->cfg.record_frame_plus_one) {
						ev_frame = dc->frame_count;
						dc->frame_count++;
						rec_frame = dc->frame_count;
					} else {
						dc->frame_count++;
						ev_frame = dc->frame_count;
						rec_frame = dc->frame_count;
					}

					base_ts = ghci_model_ns_to_ticks(
						m->cfg.ts_hz, m->now_ns);
					rec_ts = base_ts +
						 (uint64_t)m->cfg.ts_jitter_ticks;

					if (m->cfg.ev_order ==
					    GHCI_MODEL_ORD_EV_FIRST) {
						ev_first = true;
					} else if (m->cfg.ev_order ==
						   GHCI_MODEL_ORD_REC_FIRST) {
						ev_first = false;
					} else {
						ev_first = dc->ord_flip;
						dc->ord_flip = !dc->ord_flip;
					}

					took_any = false;
					for (pl = 0; pl < 2; pl++) {
						if (dc->has_latched[pl]) {
							struct ghci_model_cmd fcmd;

							fcmd = dc->latched[pl];
							dc->has_latched[pl] =
								false;
							ghci_model_take_flip(
								m, d, &fcmd,
								rec_frame,
								rec_ts,
								ev_first);
							took_any = true;
						}
					}

					if (!m->faulted && !m->halted) {
						bool in_reset_set;

						in_reset_set =
							dc->ctrl_active &&
							dc->ctrl_cmd.kind ==
							GHCI_MCMD_DISP_SET &&
							(dc->ctrl_cmd.flags &
							 GHCI_DISP_SET_FLAG_RESET) !=
							0u;

						if (in_reset_set &&
						    m->cfg.stale_vsync_after_reset_set) {
							dc->has_stale_vsync =
								true;
							dc->stale_vsync_frame =
								ev_frame;
							dc->stale_vsync_ts =
								base_ts;
							dc->stale_vsync_at_ns =
								dc->ctrl_cmd.done_at_ns +
								GHCI_MODEL_STALE_DELAY_NS;
						} else if (!ev_first &&
							   took_any) {
							dc->has_def_vsync = true;
							dc->def_vsync_frame =
								ev_frame;
							dc->def_vsync_ts =
								base_ts;
							dc->def_vsync_at_ns =
								m->now_ns +
								GHCI_MODEL_SPLIT_DELAY_NS;
						} else {
							ghci_model_emit_event(
								m, d,
								GHCI_DISP_EVENT_VSYNC,
								ev_frame,
								base_ts, 0u);
						}
					}

					progress = true;
				}
			}
		}

		/* 5. Dispatch ready commands from DSQs to display execution units. */
		if (!m->faulted && !m->halted) {
			qnum = m->cfg.shared_queues ? 1u : m->cfg.num_dcs;

			/* Primary plane queue. */
			for (qi = 0u; qi < qnum; qi++) {
				const struct ghci_model_cmd *head;
				struct ghci_model_cmd cmd;

				if (m->q_prim[qi].count == 0u)
					continue;
				head = ghci_model_q_peek(&m->q_prim[qi]);
				if (ghci_model_has_prior_ctrl(m, head->dc,
							      head->seq_id))
					continue;
				if (ghci_model_plane_unit_busy(m, head->dc, 0))
					continue;

				cmd = ghci_model_q_pop(&m->q_prim[qi]);
				if (!m->dc[cmd.dc].enable) {
					uint64_t ts;

					ts = ghci_model_ns_to_ticks(m->cfg.ts_hz,
								    m->now_ns);
					ghci_model_take_flip(
						m, cmd.dc, &cmd,
						m->dc[cmd.dc].frame_count,
						ts, false);
				} else {
					m->dc[cmd.dc].has_latched[0] = true;
					m->dc[cmd.dc].latched[0] = cmd;
				}
				progress = true;
			}

			/* Cursor plane queue. */
			for (qi = 0u; qi < qnum; qi++) {
				const struct ghci_model_cmd *head;
				struct ghci_model_cmd cmd;

				if (m->q_curs[qi].count == 0u)
					continue;
				head = ghci_model_q_peek(&m->q_curs[qi]);
				if (ghci_model_has_prior_ctrl(m, head->dc,
							      head->seq_id))
					continue;
				if (ghci_model_plane_unit_busy(m, head->dc, 1))
					continue;

				cmd = ghci_model_q_pop(&m->q_curs[qi]);
				if (cmd.kind == GHCI_MCMD_SET_CURSOR) {
					m->dc[cmd.dc].cursor_x = cmd.cur_x;
					m->dc[cmd.dc].cursor_y = cmd.cur_y;
					m->dc[cmd.dc].cursor_visible =
						cmd.cur_show;
				} else if (!m->dc[cmd.dc].enable) {
					uint64_t ts;

					ts = ghci_model_ns_to_ticks(m->cfg.ts_hz,
								    m->now_ns);
					ghci_model_take_flip(
						m, cmd.dc, &cmd,
						m->dc[cmd.dc].frame_count,
						ts, false);
				} else {
					m->dc[cmd.dc].has_latched[1] = true;
					m->dc[cmd.dc].latched[1] = cmd;
				}
				progress = true;
			}

			/* Control queue. */
			for (qi = 0u; qi < qnum; qi++) {
				const struct ghci_model_cmd *head;
				struct ghci_model_cmd cmd;
				struct ghci_model_dc *dc;

				if (m->q_ctrl[qi].count == 0u)
					continue;
				head = ghci_model_q_peek(&m->q_ctrl[qi]);
				if (ghci_model_ctrl_unit_busy(m, head->dc))
					continue;
				if (ghci_model_dc_has_prior_non_ctrl(
					    m, head->dc, head->seq_id))
					continue;

				cmd = ghci_model_q_pop(&m->q_ctrl[qi]);
				dc = &m->dc[cmd.dc];
				if (cmd.kind == GHCI_MCMD_I2C_XFER) {
					dc->i2c_active = true;
					dc->i2c_deferred_write = false;
					cmd.done_at_ns = m->now_ns +
							 cmd.duration_ns;
					dc->i2c_cmd = cmd;
				} else {
					dc->ctrl_active = true;
					cmd.done_at_ns = m->now_ns +
							 m->cfg.ctrl_exec_ns;
					dc->ctrl_cmd = cmd;
					if (cmd.kind == GHCI_MCMD_DISP_SET &&
					    (cmd.flags &
					     GHCI_DISP_SET_FLAG_ENABLE) != 0u &&
					    (cmd.flags &
					     GHCI_DISP_SET_FLAG_RESET) == 0u &&
					    dc->mode_valid && !dc->enable &&
					    dc->has_cursor_image &&
					    m->cfg.cursor_reload_on_enable) {
						dc->cursor_reloading = true;
					}
				}
				progress = true;
			}
		}

		/* 6. Decode packets from the primary ring into DSQs or fence. */
		while (m->rptr != m->wptr && m->running && !m->faulted &&
		       !m->halted && !m->ring_paused &&
		       m->now_ns >= m->ring_busy_until_ns) {
			struct ghci_model_cmd cmd;
			uint32_t dqi;

			if (m->fault_on_decode_countdown > 0u) {
				m->fault_on_decode_countdown--;
				if (m->fault_on_decode_countdown == 0u) {
					m->faulted = true;
					break;
				}
			}

			cmd = m->ring[m->rptr % GHCI_MODEL_RING_CAP];
			dqi = ghci_model_q_idx(m, cmd.dc);

			if (cmd.kind == GHCI_MCMD_NOP) {
				m->rptr++;
				progress = true;
			} else if (cmd.kind == GHCI_MCMD_CLIENT_JOB) {
				m->ring_busy_until_ns = m->now_ns +
							cmd.duration_ns;
				m->rptr++;
				progress = true;
				break;
			} else if (cmd.kind == GHCI_MCMD_FENCE) {
				m->fence_mem = cmd.fence_val;
				m->rptr++;
				progress = true;
			} else if (cmd.kind == GHCI_MCMD_FLIP &&
				   cmd.plane == 0u) {
				if ((uint32_t)m->q_prim[dqi].count +
				    (uint32_t)m->blocked_prim >=
				    (uint32_t)m->q_prim[dqi].cap) {
					m->dsq_overflow_stalls++;
					break;
				}
				cmd.seq_id = ++m->next_seq_id;
				ghci_model_q_push(&m->q_prim[dqi], &cmd);
				m->rptr++;
				progress = true;
			} else if ((cmd.kind == GHCI_MCMD_FLIP &&
				    cmd.plane != 0u) ||
				   cmd.kind == GHCI_MCMD_SET_CURSOR) {
				if ((uint32_t)m->q_curs[dqi].count +
				    (uint32_t)m->blocked_curs >=
				    (uint32_t)m->q_curs[dqi].cap) {
					m->dsq_overflow_stalls++;
					break;
				}
				cmd.seq_id = ++m->next_seq_id;
				ghci_model_q_push(&m->q_curs[dqi], &cmd);
				m->rptr++;
				progress = true;
			} else {
				if ((uint32_t)m->q_ctrl[dqi].count +
				    (uint32_t)m->blocked_ctrl >=
				    (uint32_t)m->q_ctrl[dqi].cap) {
					m->dsq_overflow_stalls++;
					break;
				}
				cmd.seq_id = ++m->next_seq_id;
				ghci_model_q_push(&m->q_ctrl[dqi], &cmd);
				m->rptr++;
				progress = true;
			}
		}

		if (!progress)
			break;
	}
}

/* Helper returning the earlier non-zero timestamp. */
static inline uint64_t
ghci_model_min_ts(uint64_t best, uint64_t cand)
{
	if (cand == 0u)
		return best;
	if (best == 0u || cand < best)
		return cand;
	return best;
}

/* Returns the next scheduled hardware event timestamp, or 0 if idle. */
static inline uint64_t
ghci_model_next_event_ns(const struct ghci_dsq_model *m)
{
	uint64_t best;
	uint32_t d;

	best = 0u;

	if (m->rptr != m->wptr && m->running && !m->faulted && !m->halted &&
	    !m->ring_paused) {
		uint64_t t;

		t = (m->ring_busy_until_ns > m->now_ns) ?
		    m->ring_busy_until_ns : m->now_ns;
		best = ghci_model_min_ts(best, t);
	}

	for (d = 0u; d < m->cfg.num_dcs; d++) {
		const struct ghci_model_dc *dc;
		int pl;

		dc = &m->dc[d];

		if (dc->i2c_active && !dc->i2c_deferred_write)
			best = ghci_model_min_ts(best, dc->i2c_cmd.done_at_ns);

		if (!m->faulted && !m->halted) {
			if (dc->i2c_active && dc->i2c_deferred_write)
				best = ghci_model_min_ts(best, m->now_ns);
			if (dc->ctrl_active &&
			    !(dc->cursor_reloading &&
			      dc->stuck_kind == GHCI_MODEL_STUCK_CURSOR_AXI))
				best = ghci_model_min_ts(best,
							 dc->ctrl_cmd.done_at_ns);
			for (pl = 0; pl < 2; pl++) {
				if (dc->has_def_rec[pl])
					best = ghci_model_min_ts(
						best, dc->def_rec_at_ns[pl]);
			}
			if (dc->has_def_vsync)
				best = ghci_model_min_ts(best,
							 dc->def_vsync_at_ns);
			if (dc->has_stale_vsync)
				best = ghci_model_min_ts(best,
							 dc->stale_vsync_at_ns);
		}

		if (dc->enable && !dc->vsync_stopped &&
		    dc->stuck_kind == GHCI_MODEL_STUCK_NONE &&
		    dc->next_vsync_ns != 0u) {
			best = ghci_model_min_ts(best, dc->next_vsync_ns);
		}
	}

	return best;
}

/* Adds a unique non-zero address to addrs[0..*count-1]. */
static inline void
ghci_model_add_addr(uint64_t *addrs, uint32_t max_addrs, uint32_t *count,
		    uint64_t pa)
{
	uint32_t i;

	if (pa == 0u || *count >= max_addrs)
		return;
	for (i = 0u; i < *count; i++) {
		if (addrs[i] == pa)
			return;
	}
	addrs[(*count)++] = pa;
}

/*
 * Collects every image physical address that display d currently reads or may
 * still read in the future (active primary, retiring primary until next VSYNC,
 * remembered cursor address for ENABLE 0->1 reload, latched flips, queued DSQ
 * flips, and ring flips).
 */
static inline uint32_t
ghci_model_readable_images(const struct ghci_dsq_model *m, uint32_t d,
			   uint64_t *addrs, uint32_t max_addrs)
{
	const struct ghci_model_dc *dc;
	uint32_t count;
	uint32_t qi;
	uint32_t i;

	count = 0u;
	if (d >= m->cfg.num_dcs)
		return 0u;

	dc = &m->dc[d];

	if (dc->has_image && dc->active_fb_base != 0u && count < max_addrs)
		addrs[count++] = dc->active_fb_base;
	if (dc->has_retire_fb)
		ghci_model_add_addr(addrs, max_addrs, &count,
				    dc->retire_fb_base);
	if (dc->has_cursor_image)
		ghci_model_add_addr(addrs, max_addrs, &count,
				    dc->active_cursor_base);
	if (dc->has_latched[0])
		ghci_model_add_addr(addrs, max_addrs, &count,
				    dc->latched[0].base);
	if (dc->has_latched[1])
		ghci_model_add_addr(addrs, max_addrs, &count,
				    dc->latched[1].base);

	qi = ghci_model_q_idx(m, d);
	if (m->q_prim[qi].count > 0u) {
		for (i = 0u; i < m->q_prim[qi].count; i++) {
			const struct ghci_model_cmd *c;

			c = &m->q_prim[qi].items[(m->q_prim[qi].head + i) %
						 GHCI_MODEL_DSQ_MAX];
			if (c->dc == d)
				ghci_model_add_addr(addrs, max_addrs, &count,
						    c->base);
		}
	}
	if (m->q_curs[qi].count > 0u) {
		for (i = 0u; i < m->q_curs[qi].count; i++) {
			const struct ghci_model_cmd *c;

			c = &m->q_curs[qi].items[(m->q_curs[qi].head + i) %
						 GHCI_MODEL_DSQ_MAX];
			if (c->dc == d && c->kind == GHCI_MCMD_FLIP)
				ghci_model_add_addr(addrs, max_addrs, &count,
						    c->base);
		}
	}

	if (m->rptr != m->wptr) {
		for (i = m->rptr; i != m->wptr; i++) {
			const struct ghci_model_cmd *c;

			c = &m->ring[i % GHCI_MODEL_RING_CAP];
			if (c->dc == d && c->kind == GHCI_MCMD_FLIP)
				ghci_model_add_addr(addrs, max_addrs, &count,
						    c->base);
		}
	}

	return count;
}

/*
 * Reports whether hardware still holds an unwritten Control/I2C command
 * targeting display d's completion slot slot_idx (in ring, DSQ, or active).
 */
static inline bool
ghci_model_slot_dma_live(const struct ghci_dsq_model *m, uint32_t d,
			 int slot_idx)
{
	const struct ghci_model_dc *dc;
	uint32_t qi;
	uint32_t i;

	dc = &m->dc[d];
	if (dc->ctrl_active && dc->ctrl_cmd.slot_idx == slot_idx)
		return true;
	if (dc->i2c_active && dc->i2c_cmd.slot_idx == slot_idx)
		return true;

	qi = ghci_model_q_idx(m, d);
	for (i = 0u; i < m->q_ctrl[qi].count; i++) {
		const struct ghci_model_cmd *c;

		c = &m->q_ctrl[qi].items[(m->q_ctrl[qi].head + i) %
					 GHCI_MODEL_DSQ_MAX];
		if (c->dc == d && c->slot_idx == slot_idx)
			return true;
	}

	for (i = m->rptr; i != m->wptr; i++) {
		const struct ghci_model_cmd *c;

		c = &m->ring[i % GHCI_MODEL_RING_CAP];
		if (c->dc == d && c->slot_idx == slot_idx)
			return true;
	}

	return false;
}

/* Returns the current Control, Primary, and Cursor DSQ depths in hardware. */
static inline void
ghci_model_dsq_occupancy(const struct ghci_dsq_model *m, uint32_t *ctrl_out,
			 uint32_t *prim_out, uint32_t *curs_out)
{
	uint32_t qi;
	uint32_t qnum;
	uint32_t c_cnt;
	uint32_t p_cnt;
	uint32_t k_cnt;

	qnum = m->cfg.shared_queues ? 1u : m->cfg.num_dcs;
	c_cnt = m->blocked_ctrl;
	p_cnt = m->blocked_prim;
	k_cnt = m->blocked_curs;

	for (qi = 0u; qi < qnum; qi++) {
		c_cnt += m->q_ctrl[qi].count;
		p_cnt += m->q_prim[qi].count;
		k_cnt += m->q_curs[qi].count;
	}

	*ctrl_out = c_cnt;
	*prim_out = p_cnt;
	*curs_out = k_cnt;
}

#endif /* GHCI_DSQ_MODEL_H */
