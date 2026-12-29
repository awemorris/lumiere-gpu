/* SPDX-License-Identifier: Zlib */
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Userspace unit tests of a modeset on a display with one fixed mode, as the
 * XCKU5P boards have it: 640x480 at 25000 kHz, no sense line, no DDC. The
 * model of the display compares the descriptor as the hardware does, and
 * skips the read of it when a flip or event record was written just before.
 */

#include <stdio.h>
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

/* The first 28 bytes the display takes: size, clock, timing, flags. */
static const uint32_t board_desc[7] = {
	64u, 25000u,
	(656u << 16) | 640u, (800u << 16) | 752u,
	(490u << 16) | 480u, (525u << 16) | 492u,
	0u,
};

struct sim_disp {
	bool stale;			/* a record was the last thing written */
	bool inv, ok;			/* the last comparison; 0 after reset */
	bool mode_set;
	bool never;			/* refuses every mode */
	unsigned int commands;
};

static void
sim_set_mode(struct sim_disp *d, GhciDisplayModeDesc *desc, bool check_only)
{
	uint32_t dw[16];

	memcpy(dw, desc, sizeof(dw));
	if (!d->stale) {
		d->inv = dw[0] != 64u || (dw[6] & ~3u) != 0u || dw[1] == 0u;
		d->ok = !d->never && memcmp(dw, board_desc, sizeof(board_desc)) == 0;
	}
	d->stale = false;
	d->commands++;
	if (d->inv)
		desc->status = GHCI_DISP_MODE_STATUS_INVALID_DESC;
	else if (!d->ok)
		desc->status = GHCI_DISP_MODE_STATUS_UNSUPPORTED;
	else
		desc->status = GHCI_DISP_MODE_STATUS_OK;
	if (desc->status == GHCI_DISP_MODE_STATUS_OK && !check_only)
		d->mode_set = true;
}

/* The commands of one modeset, as ghci_dc_seq_mode() sends them. */
static uint32_t
modeset(struct sim_disp *d, const GhciDisplayModeDesc *want)
{
	GhciDisplayModeDesc desc;
	uint32_t try;

	for (try = 0u;; try++) {
		desc = *want;
		sim_set_mode(d, &desc, try == 0u);
		if (!ghci_mode_ask_again(try, desc.status))
			return desc.status;
	}
}

static GhciDisplayModeDesc
board_mode(void)
{
	GhciDisplayModeDesc m;

	memset(&m, 0, sizeof(m));
	m.struct_bytes = 64u;
	m.pixel_clock_khz = 25000u;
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

static void
test_descriptor(void)
{
	GhciDisplayModeDesc m, dmt;
	int idx;

	m = board_mode();
	CHECK(memcmp(&m, board_desc, sizeof(board_desc)) == 0,
	      "the 28 bytes are those the display compares");
	CHECK(ghci_mode_desc_ok(&m), "the board's mode is valid");

	/* The usual 25175 kHz mode is taken as the fixed one, not as it is. */
	dmt = m;
	dmt.pixel_clock_khz = 25175u;
	idx = ghci_mode_match_fixed(&m, 1u, &dmt);
	CHECK(idx == 0, "25175 kHz matches the fixed mode");
}

static void
test_modeset(void)
{
	struct sim_disp d;
	GhciDisplayModeDesc m;

	m = board_mode();

	/* The first modeset ever, right after the record of the flip. */
	memset(&d, 0, sizeof(d));
	d.stale = true;
	CHECK(modeset(&d, &m) == GHCI_DISP_MODE_STATUS_OK && d.mode_set,
	      "SET_MODE after a flip record sets the mode");
	CHECK(d.commands == 2u, "a check and one SET_MODE");

	/* An answer left by a good mode is not taken for a bad one. */
	d.stale = true;
	m.hsync_start = 657u;
	CHECK(modeset(&d, &m) == GHCI_DISP_MODE_STATUS_UNSUPPORTED,
	      "a wrong timing is refused after a good mode");
}

static void
test_refused_once(void)
{
	struct sim_disp d;
	GhciDisplayModeDesc m, last;
	unsigned int modesets, notices;
	bool event;

	/* Each hotplug event makes the console set the same mode again. */
	memset(&d, 0, sizeof(d));
	memset(&last, 0, sizeof(last));
	d.never = true;
	m = board_mode();
	notices = 0u;
	event = true;
	for (modesets = 0u; event && modesets < 100u; modesets++) {
		d.stale = true;
		event = modeset(&d, &m) != GHCI_DISP_MODE_STATUS_OK &&
			ghci_mode_refused(&last, &m);
		if (event)
			notices++;
	}
	CHECK(notices == 1u && modesets == 2u,
	      "a refused mode is told once and not set for ever");
	CHECK(d.commands <= 2u * GHCI_MODE_TRIES, "the tries are bounded");

	m.pixel_clock_khz = 25200u;
	CHECK(ghci_mode_refused(&last, &m), "another refused mode is news");
}

int
main(void)
{
	test_descriptor();
	test_modeset();
	test_refused_once();

	if (failures != 0) {
		fprintf(stderr, "test_ghci_disp_mode: %d FAILURE(S) out of %d checks\n",
			failures, checks_run);
		return 1;
	}

	printf("test_ghci_disp_mode: ALL PASSED (%d checks)\n", checks_run);
	return 0;
}
