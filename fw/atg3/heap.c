/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * heap.c: open-session registry (GHCI 1.0/1.1).
 *
 * Tracks client sessions opened via CMD_SESSION_OPEN (session IDs
 * 0x0001..0xFFFE).  Kernel session 0x0000 is always implicitly open.
 */

#include "fw.h"

struct fw_session_slot {
	uint32_t tag;
	uint8_t open;
};

static struct fw_session_slot session_slots[FW_SESSIONS];

static struct fw_session_slot *
session_find(
	uint32_t tag)
{
	uint32_t i;

	for (i = 0; i < FW_SESSIONS; i++) {
		if (session_slots[i].open && session_slots[i].tag == tag)
			return &session_slots[i];
	}
	return NULL;
}

void
fw_heap_init(void)
{
	memset(session_slots, 0, sizeof(session_slots));
}

int
fw_session_open(
	uint32_t tag,
	uint64_t limit)
{
	uint32_t i;

	(void)limit;
	if (session_find(tag) != NULL)
		return -1;
	for (i = 0; i < FW_SESSIONS; i++) {
		if (!session_slots[i].open) {
			session_slots[i].tag = tag;
			session_slots[i].open = 1u;
			return 0;
		}
	}
	return -2;
}

int
fw_session_is_open(
	uint32_t tag)
{
	if (tag == 0u)
		return 1;
	return session_find(tag) != NULL;
}

void
fw_session_close(
	uint32_t tag)
{
	struct fw_session_slot *s = session_find(tag);

	if (s != NULL)
		s->open = 0u;
}

int
fw_session_any(void)
{
	uint32_t i;

	for (i = 0; i < FW_SESSIONS; i++) {
		if (session_slots[i].open)
			return 1;
	}
	return 0;
}
