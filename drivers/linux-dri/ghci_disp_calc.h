/* SPDX-License-Identifier: Zlib */
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_disp_calc.h: display calculations that have no state: the mode rules,
 * the event ring positions, the scanout range check, the mapping of I2C
 * messages to one CMD_DISP_I2C_XFER, and the ring stall watch.
 *
 * The file is compiled both into the kernel module and into the user space
 * tests. The functions take no lock, read no clock, allocate nothing and
 * never sleep. Every input may come from user space or from the device, so
 * no function may overflow, divide by zero or read outside its arguments.
 *
 * Section numbers are those of spec/ghci-v003.md.
 */

#ifndef GHCI_DISP_CALC_H
#define GHCI_DISP_CALC_H

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/types.h>
#else
#include <errno.h>
#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#endif

#ifndef GHCI_REGS_H
#include "ghci_regs.h"
#endif

#ifndef GHCI_CMD_H
#include "ghci_cmd.h"
#endif

/* ---- Portable overflow helpers ---- */

/* Adds two 64-bit unsigned integers and reports whether the sum overflowed. */
static inline bool ghci_u64_add_ovf(uint64_t a, uint64_t b, uint64_t *out)
{
	if (a > (~(uint64_t)0) - b)
		return true;

	*out = a + b;
	return false;
}

/* Multiplies two 64-bit unsigned integers and reports whether the product overflowed. */
static inline bool ghci_u64_mul_ovf(uint64_t a, uint64_t b, uint64_t *out)
{
	if (b != 0u && a > (~(uint64_t)0) / b)
		return true;

	*out = a * b;
	return false;
}

/* ---- Modes (13.2) ---- */

/*
 * The capability words the mode rules use, copied as the device wrote them.
 * A field that is 0 (a clock, or one half of limits_h or limits_v) means that
 * the device gave no limit; a minimum blanking of 0 is a minimum of 0.
 */
struct ghci_disp_caps {
	uint32_t pclk_min_khz;		/* word 21 */
	uint32_t pclk_max_khz;		/* word 22 */
	uint32_t pclk_info;		/* word 23: GHCI_DISP_INFO_* */
	uint32_t limits_h;		/* word 24: [15:0] hactive, [31:16] htotal */
	uint32_t limits_v;		/* word 25: [15:0] vactive, [31:16] vtotal */
	uint32_t min_h_blank;		/* word 28: [7:0] hfp, [15:8] hsync, [23:16] hbp */
	uint32_t min_v_blank;		/* word 29: the same for the lines */
};

/* Checks descriptor size, reserved fields, and monotonic timing ordering. */
static inline bool ghci_mode_desc_ok(const GhciDisplayModeDesc *desc)
{
	uint32_t allowed_flags;
	uint32_t i;

	if (desc == NULL)
		return false;

	if (desc->struct_bytes != (uint32_t)sizeof(*desc))
		return false;

	allowed_flags = GHCI_DISP_MODE_FLAG_HSYNC_POS |
			GHCI_DISP_MODE_FLAG_VSYNC_POS;
	if ((desc->flags & ~allowed_flags) != 0u)
		return false;

	/* Every reserved word in the descriptor must be zero. */
	for (i = 0u; i < 6u; i++) {
		if (desc->reserved[i] != 0u)
			return false;
	}

	if (desc->pixel_clock_khz == 0u)
		return false;

	if (desc->hactive == 0u ||
	    desc->hactive > desc->hsync_start ||
	    desc->hsync_start >= desc->hsync_end ||
	    desc->hsync_end > desc->htotal)
		return false;

	if (desc->vactive == 0u ||
	    desc->vactive > desc->vsync_start ||
	    desc->vsync_start >= desc->vsync_end ||
	    desc->vsync_end > desc->vtotal)
		return false;

	return true;
}

/* Checks active/total upper limits and minimum blanking intervals for one axis. */
static inline bool ghci_mode_axis_ok(uint16_t active, uint16_t sync_start,
				     uint16_t sync_end, uint16_t total,
				     uint32_t limits, uint32_t min_blank)
{
	uint32_t max_active;
	uint32_t max_total;
	uint32_t fp;
	uint32_t sync;
	uint32_t bp;

	max_active = GHCI_DISP_LIMIT_ACTIVE(limits);
	max_total = GHCI_DISP_LIMIT_TOTAL(limits);

	if (max_active != 0u && (uint32_t)active > max_active)
		return false;

	/* Ordering is already verified by ghci_mode_desc_ok, so differences do not underflow. */
	fp = (uint32_t)sync_start - (uint32_t)active;
	sync = (uint32_t)sync_end - (uint32_t)sync_start;
	bp = (uint32_t)total - (uint32_t)sync_end;

	if (fp < GHCI_DISP_BLANK_FP(min_blank))
		return false;
	if (sync < GHCI_DISP_BLANK_SYNC(min_blank))
		return false;
	if (bp < GHCI_DISP_BLANK_BP(min_blank))
		return false;
	if (max_total != 0u && (uint32_t)total > max_total)
		return false;

	return true;
}

/*
 * Whether two descriptors are the same timing: pixel_clock_khz, the eight
 * fields hactive..vtotal, and flags. mode_id, status, actual_pclk_khz,
 * struct_bytes and reserved[] do not take part, because the device rewrites
 * mode_id when it reports the active mode.
 */
static inline bool ghci_mode_same(const GhciDisplayModeDesc *a,
				  const GhciDisplayModeDesc *b)
{
	if (a == NULL || b == NULL)
		return false;

	if (a->pixel_clock_khz != b->pixel_clock_khz)
		return false;
	if (a->hactive != b->hactive || a->hsync_start != b->hsync_start ||
	    a->hsync_end != b->hsync_end || a->htotal != b->htotal)
		return false;
	if (a->vactive != b->vactive || a->vsync_start != b->vsync_start ||
	    a->vsync_end != b->vsync_end || a->vtotal != b->vtotal)
		return false;
	if (a->flags != b->flags)
		return false;

	return true;
}

/* The SET_MODE commands of one modeset: a CHECK_ONLY, then up to three. */
#define GHCI_MODE_TRIES	4u
/* Sentinel placed in desc.status before SET_MODE to detect unwritten descriptors. */
#define GHCI_DISP_MODE_STATUS_UNWRITTEN	0xffffffffu

/*
 * Whether SET_MODE number try (from 0) must be followed by another one.
 *
 * A device may answer the first SET_MODE after a flip record or an event
 * record without reading the descriptor, from what the SET_MODE before it
 * left. Any completed control command ends that state. So the first one is
 * a CHECK_ONLY whose answer does not count, and a refusal is asked again,
 * as only modes that ghci_mode_check accepts get here. status is the
 * descriptor's.
 */
static inline bool ghci_mode_ask_again(uint32_t try, uint32_t status)
{
	if (try + 1u >= GHCI_MODE_TRIES)
		return false;
	if (status == GHCI_DISP_MODE_STATUS_CANCELLED ||
	    status == GHCI_DISP_MODE_STATUS_ENABLED)
		return false;
	if (try == 0u)
		return true;

	return status != GHCI_DISP_MODE_STATUS_OK;
}

/*
 * Records that the device refused mode in *last. Returns true if this is
 * news: the same mode refused again must not send another hotplug event,
 * because the answer to that event is the same modeset once more.
 */
static inline bool ghci_mode_refused(GhciDisplayModeDesc *last,
				     const GhciDisplayModeDesc *mode)
{
	if (ghci_mode_same(last, mode))
		return false;

	*last = *mode;
	return true;
}

/*
 * Applies the table "Mode Validation Rules" of 13.2, row by row in its order,
 * and returns the status the device would write for this descriptor:
 * GHCI_DISP_MODE_STATUS_OK, _UNSUPPORTED or _INVALID_DESC (the status of the
 * first row that fails). struct_bytes, the timing, flags and reserved[] are
 * read; status, actual_pclk_khz and mode_id are outputs of the device and are
 * ignored. Without GHCI_DISP_INFO_ARBITRARY_PCLK the timing must be equal
 * (ghci_mode_same) to one of the num_fixed entries of fixed[]; fixed may be
 * NULL when num_fixed is 0. hsync_end == htotal and vsync_end == vtotal are
 * allowed.
 */
static inline uint32_t ghci_mode_check(const struct ghci_disp_caps *caps,
				       const GhciDisplayModeDesc *desc,
				       const GhciDisplayModeDesc *fixed,
				       uint32_t num_fixed)
{
	uint32_t i;

	if (!ghci_mode_desc_ok(desc))
		return GHCI_DISP_MODE_STATUS_INVALID_DESC;

	if (caps == NULL)
		return GHCI_DISP_MODE_STATUS_UNSUPPORTED;

	if (!ghci_mode_axis_ok(desc->hactive, desc->hsync_start,
			       desc->hsync_end, desc->htotal,
			       caps->limits_h, caps->min_h_blank))
		return GHCI_DISP_MODE_STATUS_UNSUPPORTED;

	if (!ghci_mode_axis_ok(desc->vactive, desc->vsync_start,
			       desc->vsync_end, desc->vtotal,
			       caps->limits_v, caps->min_v_blank))
		return GHCI_DISP_MODE_STATUS_UNSUPPORTED;

	if ((caps->pclk_info & GHCI_DISP_INFO_ARBITRARY_PCLK) != 0u) {
		if (caps->pclk_min_khz != 0u &&
		    desc->pixel_clock_khz < caps->pclk_min_khz)
			return GHCI_DISP_MODE_STATUS_UNSUPPORTED;
		if (caps->pclk_max_khz != 0u &&
		    desc->pixel_clock_khz > caps->pclk_max_khz)
			return GHCI_DISP_MODE_STATUS_UNSUPPORTED;

		return GHCI_DISP_MODE_STATUS_OK;
	}

	if (fixed == NULL)
		return GHCI_DISP_MODE_STATUS_UNSUPPORTED;

	/* Matches against the fixed mode table reported by the device. */
	for (i = 0u; i < num_fixed; i++) {
		if (ghci_mode_same(&fixed[i], desc))
			return GHCI_DISP_MODE_STATUS_OK;
	}

	return GHCI_DISP_MODE_STATUS_UNSUPPORTED;
}

/*
 * The refresh rate in mHz, rounded down: pixel_clock_khz * 10^6 / (htotal *
 * vtotal). 0 when either total is 0. In the kernel use div64_u64().
 */
static inline uint64_t ghci_mode_refresh_mhz(const GhciDisplayModeDesc *desc)
{
	uint64_t num;
	uint64_t pixels;

	if (desc == NULL || desc->htotal == 0u || desc->vtotal == 0u)
		return 0u;

	num = (uint64_t)desc->pixel_clock_khz * 1000000ULL;
	pixels = (uint64_t)desc->htotal * (uint64_t)desc->vtotal;

#ifdef __KERNEL__
	return div64_u64(num, pixels);
#else
	return num / pixels;
#endif
}

/*
 * Finds the fixed mode a requested timing may be replaced by: the same
 * hactive and vactive, and a refresh rate that differs by 1 % of the fixed
 * mode's rate or less. Of several, the closest rate, then the lowest index.
 * The polarity is not compared. A refresh rate of 0 on either side never
 * matches. Returns the index, or -1.
 */
static inline int ghci_mode_match_fixed(const GhciDisplayModeDesc *fixed,
					uint32_t num_fixed,
					const GhciDisplayModeDesc *desc)
{
	uint64_t req_mhz;
	uint64_t best_diff;
	int best_idx;
	uint32_t i;

	if (fixed == NULL || desc == NULL || num_fixed == 0u)
		return -1;

	req_mhz = ghci_mode_refresh_mhz(desc);
	if (req_mhz == 0u)
		return -1;

	best_idx = -1;
	best_diff = 0u;

	/* Scans fixed modes for matching dimensions within 1% refresh tolerance. */
	for (i = 0u; i < num_fixed; i++) {
		uint64_t fix_mhz;
		uint64_t diff;
		uint64_t tol;

		if (i > (uint32_t)INT_MAX)
			break;
		if (fixed[i].hactive != desc->hactive ||
		    fixed[i].vactive != desc->vactive)
			continue;

		fix_mhz = ghci_mode_refresh_mhz(&fixed[i]);
		if (fix_mhz == 0u)
			continue;

		if (req_mhz >= fix_mhz)
			diff = req_mhz - fix_mhz;
		else
			diff = fix_mhz - req_mhz;

		/* Exact integer check for diff * 100 <= fix_mhz without overflow. */
#ifdef __KERNEL__
		tol = div_u64(fix_mhz, 100u);
#else
		tol = fix_mhz / 100ULL;
#endif
		if (diff > tol)
			continue;

		if (best_idx < 0 || diff < best_diff) {
			best_idx = (int)i;
			best_diff = diff;
		}
	}

	return best_idx;
}

/* ---- Event ring (7.3, CMD_DISP_EVENT_SETUP) ---- */

/*
 * The slot of the record seq in a ring that was set up when the next seq was
 * base. cap is a power of 2, 2 or more. seq >= base.
 */
static inline uint32_t ghci_evring_slot(uint64_t seq, uint64_t base,
					uint32_t cap)
{
	if (cap == 0u)
		return 0u;

	return (uint32_t)((seq - base) & ((uint64_t)cap - 1ULL));
}

enum ghci_evring_look {
	GHCI_EVRING_EMPTY,	/* the record is not written yet */
	GHCI_EVRING_READY,	/* this is the record */
	GHCI_EVRING_LOST,	/* the ring went round: use ghci_evring_resync */
};

/*
 * Tells from the seq read in the slot of the record "next" what the slot
 * holds. The caller reads seq, then the rest of the record, then seq again,
 * and calls this for both; READY both times means that the copy is whole.
 */
static inline enum ghci_evring_look ghci_evring_look(uint64_t seen,
						     uint64_t next)
{
	if (seen == next)
		return GHCI_EVRING_READY;
	if (seen > next)
		return GHCI_EVRING_LOST;

	return GHCI_EVRING_EMPTY;
}

/*
 * After LOST: the seq to wait for next, which is one more than the largest
 * seq in the ring. seqs[] holds the seq of all cap slots. Never returns less
 * than next + 1. The records in between are given up, so the caller must
 * treat the connection state as unknown.
 */
static inline uint64_t ghci_evring_resync(const uint64_t *seqs, uint32_t cap,
					  uint64_t next)
{
	uint64_t largest;
	uint32_t i;

	largest = next;

	/* Finds the newest sequence number present in any slot. */
	if (seqs != NULL) {
		for (i = 0u; i < cap; i++) {
			if (seqs[i] > largest)
				largest = seqs[i];
		}
	}

	if (largest == (~(uint64_t)0))
		return (~(uint64_t)0);

	return largest + 1ULL;
}

/* ---- Scanout range (7.3 CMD_FLIP, 13.2) ---- */

#define GHCI_SCAN_ALIGN		64u
#define GHCI_CURSOR_SIZE	64u	/* pixels, both ways */
#define GHCI_CURSOR_PITCH	256u

struct ghci_scan_req {
	uint64_t base;			/* device address of the object */
	uint64_t size;			/* its bytes */
	uint32_t pa_bits;		/* 1..64 */
	uint32_t offset, pitch;		/* of the framebuffer, bytes */
	uint32_t cpp;			/* bytes per pixel, 2 or 4 */
	uint32_t x, y;			/* first pixel shown */
	uint32_t width, height;		/* pixels shown */
};

/*
 * Checks that the device can scan this rectangle out and writes the address
 * of the first pixel to *start. The rules: width, height, cpp and pitch are
 * not 0; pitch is a multiple of 64 and not less than (x + width) * cpp; the
 * start is a multiple of 64; the last byte of the last line, rounded up to
 * 64, is inside [base, base + size) and below 2^pa_bits. Returns 0, or
 * -EINVAL with *start untouched. All sums are made in 64 bits and checked
 * for overflow.
 */
static inline int ghci_scan_check(const struct ghci_scan_req *req,
				  uint64_t *start)
{
	uint64_t line_bytes;
	uint64_t offset_x;
	uint64_t offset_y;
	uint64_t first;
	uint64_t rows;
	uint64_t row_tail;
	uint64_t last;

	if (req == NULL || start == NULL)
		return -EINVAL;

	if (req->width == 0u || req->height == 0u ||
	    req->cpp == 0u || req->pitch == 0u || req->size == 0u)
		return -EINVAL;

	if (req->pa_bits == 0u || req->pa_bits > 64u)
		return -EINVAL;

	if ((req->pitch % GHCI_SCAN_ALIGN) != 0u)
		return -EINVAL;

	/* Bytes from the start of a line to the right edge of the rectangle. */
	if (ghci_u64_mul_ovf((uint64_t)req->x + (uint64_t)req->width,
			     (uint64_t)req->cpp, &line_bytes))
		return -EINVAL;
	if (line_bytes > (uint64_t)req->pitch)
		return -EINVAL;

	/* Products of two 32-bit unsigned integers always fit in 64 bits. */
	offset_x = (uint64_t)req->x * (uint64_t)req->cpp;
	offset_y = (uint64_t)req->y * (uint64_t)req->pitch;

	if (ghci_u64_add_ovf(req->base, (uint64_t)req->offset, &first))
		return -EINVAL;
	if (ghci_u64_add_ovf(first, offset_y, &first))
		return -EINVAL;
	if (ghci_u64_add_ovf(first, offset_x, &first))
		return -EINVAL;
	if ((first % GHCI_SCAN_ALIGN) != 0u)
		return -EINVAL;

	/*
	 * Computes the address of the last byte of the last line, rounded up
	 * to the end of its 64-byte block. Working with the last byte allows a
	 * surface ending at the top of the 64-bit address space.
	 */
	rows = (uint64_t)(req->height - 1u) * (uint64_t)req->pitch;
	row_tail = (uint64_t)req->width * (uint64_t)req->cpp - 1ULL;

	if (ghci_u64_add_ovf(first, rows, &last))
		return -EINVAL;
	if (ghci_u64_add_ovf(last, row_tail, &last))
		return -EINVAL;
	last |= (uint64_t)(GHCI_SCAN_ALIGN - 1u);

	if (last - req->base >= req->size)
		return -EINVAL;
	if (req->pa_bits < 64u && (last >> req->pa_bits) != 0u)
		return -EINVAL;

	*start = first;
	return 0;
}

/* ---- I2C (7.3, CMD_DISP_I2C_XFER) ---- */

#define GHCI_I2C_SEGMENT_ADDR	0x30u
#define GHCI_I2C_MAX_BYTES	256u

/* What the plan needs to know of one message of the I2C core. */
struct ghci_i2c_msg {
	uint16_t addr;
	bool read;
	bool plain;			/* no flag but the read flag is set */
	uint16_t len;
	const uint8_t *buf;		/* read only for the writes of 1 byte */
};

struct ghci_i2c_cmd {
	uint32_t flags;			/* GHCI_DISP_I2C_FLAG_* */
	uint32_t addr_cfg;		/* dword 2 of the packet */
	uint32_t len;			/* 1..256 */
	uint32_t data;			/* index of the message with the payload */
};

/* Checks whether a single I2C message can be represented by the controller. */
static inline bool ghci_i2c_msg_ok(const struct ghci_i2c_msg *msg)
{
	if (!msg->plain)
		return false;
	if (msg->addr > 0x7fu)
		return false;
	if (msg->len < 1u || msg->len > GHCI_I2C_MAX_BYTES)
		return false;

	return true;
}

/* Checks whether a message is a one-byte write suitable as segment or offset. */
static inline bool ghci_i2c_is_byte_write(const struct ghci_i2c_msg *msg)
{
	if (msg->read)
		return false;
	if (msg->len != 1u)
		return false;
	if (msg->buf == NULL)
		return false;

	return true;
}

/*
 * Turns the n messages into one command with the same sequence on the bus.
 * These forms exist (W is a write, R a read, "seg" a 1 byte write to 0x30,
 * "off" a 1 byte write to the address of the message after it):
 *
 *   R                 no flag
 *   W                 WRITE (the bytes go out as they are; the register
 *                     offset, if there is one, is the first byte)
 *   off R             HAS_OFFSET
 *   seg R             HAS_SEG
 *   seg W             HAS_SEG | WRITE
 *   seg off R         HAS_SEG | HAS_OFFSET
 *
 * A message must be plain, have a 7 bit address and 1..256 bytes. Fields of
 * addr_cfg whose flag is clear are 0. Returns 0, or -EOPNOTSUPP for every
 * other sequence, with *out untouched. n <= 0 gives -EOPNOTSUPP.
 */
static inline int ghci_i2c_plan(const struct ghci_i2c_msg *msgs, int n,
				struct ghci_i2c_cmd *out)
{
	struct ghci_i2c_cmd cmd;
	int i;

	if (msgs == NULL || out == NULL || n <= 0 || n > 3)
		return -EOPNOTSUPP;

	/* Verifies every message satisfies the controller's basic limits. */
	for (i = 0; i < n; i++) {
		if (!ghci_i2c_msg_ok(&msgs[i]))
			return -EOPNOTSUPP;
	}

	cmd.flags = 0u;
	cmd.addr_cfg = 0u;
	cmd.len = 0u;
	cmd.data = 0u;

	if (n == 1) {
		if (!msgs[0].read)
			cmd.flags = GHCI_DISP_I2C_FLAG_WRITE;
		cmd.addr_cfg = (uint32_t)msgs[0].addr;
		cmd.len = (uint32_t)msgs[0].len;
		cmd.data = 0u;
		*out = cmd;
		return 0;
	}

	if (n == 2) {
		if (!ghci_i2c_is_byte_write(&msgs[0]))
			return -EOPNOTSUPP;

		if (msgs[0].addr == GHCI_I2C_SEGMENT_ADDR) {
			cmd.flags = GHCI_DISP_I2C_FLAG_HAS_SEG;
			if (!msgs[1].read)
				cmd.flags |= GHCI_DISP_I2C_FLAG_WRITE;
			cmd.addr_cfg = (uint32_t)msgs[1].addr |
				       ((uint32_t)msgs[0].buf[0] << 16);
			cmd.len = (uint32_t)msgs[1].len;
			cmd.data = 1u;
			*out = cmd;
			return 0;
		}

		if (msgs[1].read && msgs[0].addr == msgs[1].addr) {
			cmd.flags = GHCI_DISP_I2C_FLAG_HAS_OFFSET;
			cmd.addr_cfg = (uint32_t)msgs[1].addr |
				       ((uint32_t)msgs[0].buf[0] << 8);
			cmd.len = (uint32_t)msgs[1].len;
			cmd.data = 1u;
			*out = cmd;
			return 0;
		}

		return -EOPNOTSUPP;
	}

	/* Three messages must be segment write, offset write, and read. */
	if (!ghci_i2c_is_byte_write(&msgs[0]) ||
	    msgs[0].addr != GHCI_I2C_SEGMENT_ADDR)
		return -EOPNOTSUPP;
	if (!ghci_i2c_is_byte_write(&msgs[1]) ||
	    msgs[1].addr != msgs[2].addr)
		return -EOPNOTSUPP;
	if (!msgs[2].read)
		return -EOPNOTSUPP;

	cmd.flags = GHCI_DISP_I2C_FLAG_HAS_SEG | GHCI_DISP_I2C_FLAG_HAS_OFFSET;
	cmd.addr_cfg = (uint32_t)msgs[2].addr |
		       ((uint32_t)msgs[1].buf[0] << 8) |
		       ((uint32_t)msgs[0].buf[0] << 16);
	cmd.len = (uint32_t)msgs[2].len;
	cmd.data = 2u;
	*out = cmd;
	return 0;
}

/* ---- Ring stall watch ---- */

/* All 0 at first. */
struct ghci_stall {
	bool armed;
	uint32_t rptr;
	uint64_t fence;
	uint64_t since;			/* ns, when either last moved */
};

/*
 * Watches a command that is still in the ring. While waiting is true, any
 * change of the read pointer or of the completed fence counts as progress,
 * so a long queue of other work in front of the command is never a stall.
 * Returns true when neither has moved for limit ns. waiting false disarms;
 * the first call with waiting true only arms.
 */
static inline bool ghci_stall_step(struct ghci_stall *s, bool waiting,
				   uint32_t rptr, uint64_t fence, uint64_t now,
				   uint64_t limit)
{
	if (s == NULL)
		return false;

	if (!waiting) {
		s->armed = false;
		return false;
	}

	if (!s->armed) {
		s->armed = true;
		s->rptr = rptr;
		s->fence = fence;
		s->since = now;
		return false;
	}

	if (rptr != s->rptr || fence != s->fence) {
		s->rptr = rptr;
		s->fence = fence;
		s->since = now;
		return false;
	}

	if (now < s->since)
		return false;

	return (now - s->since) >= limit;
}

#endif /* GHCI_DISP_CALC_H */
