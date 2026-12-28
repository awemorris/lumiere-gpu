/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * uop.c: direct hardware µop FIFO builder and unit-idle wait (GHCI_ONLY=1).
 *
 * Consecutive STATE writes share one SET_REG packet; any other µop closes
 * the open SET_REG packet first so register writes and kicks stay in exact
 * program order.
 */

#include "fw.h"
#include "hw.h"
#include "ghci_packets.h"
#include "atg1_regs.h"

/* The (index, value) pairs of one SET_REG packet. */
#define UOP_SET_PAIRS 60u

static uint32_t uop_left;
static uint32_t emit_words[1u + 2u * UOP_SET_PAIRS];
static uint32_t emit_count;
static uint32_t emit_pairs;
static uint32_t emit_tag;
static int emit_failed;
static int emit_self;
static uint32_t wait_units_seq;

static void uop_emit(uint32_t word);
static void emit_close(void);

static void
uop_send(
	const uint32_t *words,
	uint32_t count)
{
	uint32_t index;

	for (index = 0; index < count; index++)
		uop_emit(words[index]);
}

void
fw_uop_reset(void)
{
	uop_left = 0;
	emit_count = 0;
	emit_pairs = 0;
	emit_failed = 0;
	emit_self = 0;
	wait_units_seq = 0;
}

void
fw_emit_set_self(
	int self)
{
	emit_self = self;
}

void
fw_emit_begin_hw(
	uint32_t hw_tag)
{
	emit_tag = hw_tag & 0xFFu;
	emit_count = 0;
	emit_pairs = 0;
	emit_failed = 0;
	emit_self = 0;
}

int
fw_emit_end(void)
{
	emit_close();
	return emit_failed ? -1 : 0;
}

void
fw_emit_set(
	uint32_t index,
	uint32_t value)
{
	if (emit_count != 0 && (emit_pairs == 0 || emit_pairs == UOP_SET_PAIRS))
		emit_close();

	if (emit_count == 0) {
		emit_words[0] = 0;
		emit_count = 1;
	}

	emit_words[emit_count++] = index;
	emit_words[emit_count++] = value;
	emit_pairs++;
}

void
fw_emit_op(
	uint32_t op,
	uint32_t flags,
	const uint32_t *payload,
	uint32_t count)
{
	uint32_t index;

	emit_close();
	if (count > FW_EMIT_PAYLOAD) {
		emit_failed = 1;
		return;
	}

	emit_words[0] = GHCI_PKT_N(GHCI_PKT_CLASS_STD, op, emit_tag, flags, count);
	for (index = 0; index < count; index++)
		emit_words[1u + index] = payload[index];
	emit_count = 1u + count;
	emit_close();
}

/*
 * Emits a raw GHCI CMD_FENCE (0x33) with HOST_FLUSH only (L2 flush, no mem write).
 */
void
fw_emit_ghci_fence_l2(void)
{
	emit_close();
	if (emit_self)
		hw_write(HW_UOP_SELF, 1u);
	hw_write(HW_UOP, 0x00000633u);
	hw_write(HW_UOP, 0u);
	hw_write(HW_UOP, 0u);
	hw_write(HW_UOP, 0u);
	hw_write(HW_UOP, 0u);
	hw_write(HW_UOP_LAST, 4u);
}

/*
 * Emits a raw GHCI CMD_WRITE_MEM (0x3C) with stage=TOP (0) and WRITE_64 (flag bit 2)
 * for an atomic 64-bit physical address write via atg_cp_fence (exact 8B req_be, no RMW).
 */
void
fw_emit_ghci_write_mem64(
	uint64_t pa,
	uint32_t lo,
	uint32_t hi)
{
	emit_close();
	if (emit_self)
		hw_write(HW_UOP_SELF, 1u);
	hw_write(HW_UOP, 0x0004053Cu);
	hw_write(HW_UOP, (uint32_t)pa);
	hw_write(HW_UOP, (uint32_t)(pa >> 32));
	hw_write(HW_UOP, lo);
	hw_write(HW_UOP_LAST, hi);
}

/*
 * Waits until all earlier µops have completed across all execution units by
 * emitting WAIT_IDLE followed by a sentinel SET_REG on the debug mark (a STATE
 * word no unit takes) and polling HW_STATE_DATA until the sequencer commits it.
 */
int
fw_wait_units(void)
{
	uint32_t v = ++wait_units_seq;

	fw_emit_begin_hw(0u);
	fw_emit_op(GHCI_OP_WAIT_IDLE, 0u, NULL, 0u);
	fw_emit_set(GHCI_S_DBG_MARK, v);
	(void)fw_emit_end();
	do {
		hw_write(HW_STATE_IDX, GHCI_S_DBG_MARK);
	} while (hw_read(HW_STATE_DATA) != v);
	return 0;
}

static void
uop_emit(
	uint32_t word)
{
	if (uop_left == 0) {
		uop_left = word & 0xFFu;
	} else {
		uop_left--;
	}

	if (uop_left == 0) {
		hw_write(HW_UOP_LAST, word);
	} else {
		hw_write(HW_UOP, word);
	}
}

static void
emit_close(void)
{
	if (emit_count == 0)
		return;

	if (emit_pairs != 0)
		emit_words[0] = GHCI_PKT_N(GHCI_PKT_CLASS_STD, GHCI_OP_SET_REG, emit_tag, 0, 2u * emit_pairs);

	if (emit_self)
		hw_write(HW_UOP_SELF, 1u);
	uop_send(emit_words, emit_count);

	emit_count = 0;
	emit_pairs = 0;
}
