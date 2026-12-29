/* SPDX-License-Identifier: Zlib */
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Userspace unit tests for the stateless display calculations in
 * ghci_disp_calc.h.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ghci_disp_calc.h"

/* Total count of failed assertions across all test functions. */
static int failures;

/* Total count of assertions executed. */
static int checks_run;

#define CHECK(cond, msg) do { \
	checks_run++; \
	if (!(cond)) { \
		fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg)); \
		failures++; \
	} \
} while (0)

/* Simple portable 128-bit unsigned integer for exact independent arithmetic. */
struct u128 {
	uint64_t hi;
	uint64_t lo;
};

/* Deterministic PRNG state for randomized tests. */
struct rng_state {
	uint64_t s;
};

static uint64_t rng_next(struct rng_state *r);
static struct u128 u128_from(uint64_t v);
static struct u128 u128_add(struct u128 a, struct u128 b);
static struct u128 u128_mul64(uint64_t a, uint64_t b);
static int u128_cmp(struct u128 a, struct u128 b);
static GhciDisplayModeDesc make_vga_mode(void);
static struct ghci_disp_caps make_arb_caps(void);
static void test_mode_check_valid(void);
static void test_mode_check_boundaries(void);
static void test_mode_check_order(void);
static void test_mode_check_ignored_outputs(void);
static void test_mode_same(void);
static void test_mode_refresh(void);
static void test_mode_match_fixed(void);
static void test_evring(void);
static void test_scan_check(void);
static void test_i2c_plan(void);
static void test_stall_step(void);
static void test_random_fuzz(void);

/* Advances xorshift64* PRNG with a fixed seed. */
static uint64_t
rng_next(
	struct rng_state *r)
{
	uint64_t x;

	x = r->s;
	x ^= x >> 12;
	x ^= x << 25;
	x ^= x >> 27;
	r->s = x;
	return x * 0x2545F4914F6CDD1DULL;
}

/* Creates a 128-bit integer from a 64-bit value. */
static struct u128
u128_from(
	uint64_t v)
{
	struct u128 r;

	r.hi = 0u;
	r.lo = v;
	return r;
}

/* Adds two 128-bit unsigned integers without overflow assumptions. */
static struct u128
u128_add(
	struct u128 a,
	struct u128 b)
{
	struct u128 r;

	r.lo = a.lo + b.lo;
	r.hi = a.hi + b.hi;
	if (r.lo < a.lo)
		r.hi++;

	return r;
}

/* Multiplies two 64-bit unsigned integers into an exact 128-bit product. */
static struct u128
u128_mul64(
	uint64_t a,
	uint64_t b)
{
	uint64_t a_lo;
	uint64_t a_hi;
	uint64_t b_lo;
	uint64_t b_hi;
	uint64_t p0;
	uint64_t p1;
	uint64_t p2;
	uint64_t p3;
	uint64_t mid;
	struct u128 r;

	a_lo = a & 0xFFFFFFFFULL;
	a_hi = a >> 32;
	b_lo = b & 0xFFFFFFFFULL;
	b_hi = b >> 32;

	p0 = a_lo * b_lo;
	p1 = a_lo * b_hi;
	p2 = a_hi * b_lo;
	p3 = a_hi * b_hi;

	mid = (p0 >> 32) + (p1 & 0xFFFFFFFFULL) + (p2 & 0xFFFFFFFFULL);
	r.lo = (p0 & 0xFFFFFFFFULL) | (mid << 32);
	r.hi = p3 + (p1 >> 32) + (p2 >> 32) + (mid >> 32);
	return r;
}

/* Compares two 128-bit unsigned integers (-1, 0, +1). */
static int
u128_cmp(
	struct u128 a,
	struct u128 b)
{
	if (a.hi < b.hi)
		return -1;
	if (a.hi > b.hi)
		return 1;
	if (a.lo < b.lo)
		return -1;
	if (a.lo > b.lo)
		return 1;

	return 0;
}

/* Builds a canonical 640x480@60Hz descriptor matching the reference timing. */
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
	m.flags = 0u;
	m.mode_id = GHCI_DISP_MODE_ID_ARBITRARY;
	return m;
}

/* Builds capability words supporting arbitrary pixel clocks up to 4K60. */
static struct ghci_disp_caps
make_arb_caps(void)
{
	struct ghci_disp_caps c;

	memset(&c, 0, sizeof(c));
	c.pclk_min_khz = 20000u;
	c.pclk_max_khz = 600000u;
	c.pclk_info = GHCI_DISP_INFO_ARBITRARY_PCLK;
	c.limits_h = (4400u << 16) | 3840u;
	c.limits_v = (2250u << 16) | 2160u;
	c.min_h_blank = (48u << 16) | (32u << 8) | 16u;
	c.min_v_blank = (10u << 16) | (2u << 8) | 3u;
	return c;
}

/* Verifies a valid 640x480 mode passes both arbitrary and fixed mode checks. */
static void
test_mode_check_valid(void)
{
	struct ghci_disp_caps caps;
	GhciDisplayModeDesc m;
	GhciDisplayModeDesc fixed[1];

	m = make_vga_mode();
	caps = make_arb_caps();

	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) == GHCI_DISP_MODE_STATUS_OK,
	      "valid 640x480 mode with arbitrary pclk");

	caps.pclk_info = 0u;
	caps.pclk_min_khz = 0u;
	caps.pclk_max_khz = 0u;
	fixed[0] = m;
	fixed[0].mode_id = 0u;
	CHECK(ghci_mode_check(&caps, &m, fixed, 1u) == GHCI_DISP_MODE_STATUS_OK,
	      "valid 640x480 mode in fixed mode table");

	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_UNSUPPORTED,
	      "fixed mode table empty rejects mode");
}

/* Verifies exact boundary values and off-by-one failures for every validation row. */
static void
test_mode_check_boundaries(void)
{
	struct ghci_disp_caps caps;
	GhciDisplayModeDesc base;
	GhciDisplayModeDesc m;
	uint32_t i;

	base = make_vga_mode();
	caps = make_arb_caps();

	/* Row 1: struct_bytes, flags, reserved[0..5]. */
	m = base;
	m.struct_bytes = 63u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_INVALID_DESC, "struct_bytes too small");
	m.struct_bytes = 65u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_INVALID_DESC, "struct_bytes too large");

	m = base;
	m.flags = GHCI_DISP_MODE_FLAG_HSYNC_POS | GHCI_DISP_MODE_FLAG_VSYNC_POS;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) == GHCI_DISP_MODE_STATUS_OK,
	      "both sync polarity flags allowed");
	m.flags |= (1u << 2);
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_INVALID_DESC, "reserved flag bit rejected");

	/* Each reserved word must be checked individually. */
	for (i = 0u; i < 6u; i++) {
		m = base;
		m.reserved[i] = 1u;
		CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
		      GHCI_DISP_MODE_STATUS_INVALID_DESC,
		      "non-zero reserved word rejected");
	}

	/* Row 2: pixel_clock_khz > 0 and monotonic horizontal/vertical ordering. */
	m = base;
	m.pixel_clock_khz = 0u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_INVALID_DESC, "zero pixel clock rejected");

	m = base;
	m.hactive = 0u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_INVALID_DESC, "zero hactive rejected");

	m = base;
	m.hsync_start = m.hactive - 1u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_INVALID_DESC, "hsync_start < hactive rejected");

	m = base;
	m.hsync_end = m.hsync_start;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_INVALID_DESC, "hsync_end == hsync_start rejected");

	m = base;
	m.htotal = m.hsync_end - 1u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_INVALID_DESC, "htotal < hsync_end rejected");

	m = base;
	m.vactive = 0u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_INVALID_DESC, "zero vactive rejected");

	m = base;
	m.vsync_start = m.vactive - 1u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_INVALID_DESC, "vsync_start < vactive rejected");

	m = base;
	m.vsync_end = m.vsync_start;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_INVALID_DESC, "vsync_end == vsync_start rejected");

	m = base;
	m.vtotal = m.vsync_end - 1u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_INVALID_DESC, "vtotal < vsync_end rejected");

	/* Equalities hactive == hsync_start, hsync_end == htotal, and vertical equivalents. */
	caps.min_h_blank = (0u << 16) | (1u << 8) | 0u;
	caps.min_v_blank = (0u << 16) | (1u << 8) | 0u;
	m = base;
	m.hsync_start = m.hactive;
	m.hsync_end = m.hactive + 1u;
	m.htotal = m.hsync_end;
	m.vsync_start = m.vactive;
	m.vsync_end = m.vactive + 1u;
	m.vtotal = m.vsync_end;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) == GHCI_DISP_MODE_STATUS_OK,
	      "zero front and back porch allowed when minimums are zero");

	/* Row 3: horizontal limits and minimum blanking. */
	caps = make_arb_caps();
	caps.limits_h = (800u << 16) | 640u;
	m = base;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) == GHCI_DISP_MODE_STATUS_OK,
	      "hactive and htotal at exact limit");

	caps.limits_h = (800u << 16) | 639u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_UNSUPPORTED, "hactive exceeds max_hactive");

	caps.limits_h = (799u << 16) | 640u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_UNSUPPORTED, "htotal exceeds max_htotal");

	caps = make_arb_caps();
	caps.min_h_blank = (48u << 16) | (96u << 8) | 16u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) == GHCI_DISP_MODE_STATUS_OK,
	      "exact horizontal blanking minimums pass");

	caps.min_h_blank = (48u << 16) | (96u << 8) | 17u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_UNSUPPORTED, "hfp below minimum fails");

	caps.min_h_blank = (48u << 16) | (97u << 8) | 16u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_UNSUPPORTED, "hsync below minimum fails");

	caps.min_h_blank = (49u << 16) | (96u << 8) | 16u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_UNSUPPORTED, "hbp below minimum fails");

	/* Row 4: vertical limits and minimum blanking. */
	caps = make_arb_caps();
	caps.limits_v = (525u << 16) | 480u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) == GHCI_DISP_MODE_STATUS_OK,
	      "vactive and vtotal at exact limit");

	caps.limits_v = (525u << 16) | 479u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_UNSUPPORTED, "vactive exceeds max_vactive");

	caps.limits_v = (524u << 16) | 480u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_UNSUPPORTED, "vtotal exceeds max_vtotal");

	caps = make_arb_caps();
	caps.min_v_blank = (33u << 16) | (2u << 8) | 10u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) == GHCI_DISP_MODE_STATUS_OK,
	      "exact vertical blanking minimums pass");

	caps.min_v_blank = (33u << 16) | (2u << 8) | 11u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_UNSUPPORTED, "vfp below minimum fails");

	caps.min_v_blank = (33u << 16) | (3u << 8) | 10u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_UNSUPPORTED, "vsync below minimum fails");

	caps.min_v_blank = (34u << 16) | (2u << 8) | 10u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_UNSUPPORTED, "vbp below minimum fails");

	/* Row 5: arbitrary pixel clock range. */
	caps = make_arb_caps();
	caps.pclk_min_khz = 25200u;
	caps.pclk_max_khz = 25200u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) == GHCI_DISP_MODE_STATUS_OK,
	      "pclk at exact min and max");

	caps.pclk_min_khz = 25201u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_UNSUPPORTED, "pclk below min fails");

	caps.pclk_min_khz = 20000u;
	caps.pclk_max_khz = 25199u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_UNSUPPORTED, "pclk above max fails");

	/* Zero limits mean unbounded. */
	caps.pclk_min_khz = 0u;
	caps.pclk_max_khz = 0u;
	caps.limits_h = 0u;
	caps.limits_v = 0u;
	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) == GHCI_DISP_MODE_STATUS_OK,
	      "zero capability limits mean unbounded");
}

/* Verifies earlier validation rows take priority over later rows. */
static void
test_mode_check_order(void)
{
	struct ghci_disp_caps caps;
	GhciDisplayModeDesc m;

	caps = make_arb_caps();
	caps.pclk_min_khz = 50000u;
	m = make_vga_mode();
	m.hsync_end = m.hsync_start;

	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) ==
	      GHCI_DISP_MODE_STATUS_INVALID_DESC,
	      "non-monotonic timing reports INVALID_DESC before pclk UNSUPPORTED");
}

/* Verifies output-only descriptor fields are ignored on input. */
static void
test_mode_check_ignored_outputs(void)
{
	struct ghci_disp_caps caps;
	GhciDisplayModeDesc m;

	caps = make_arb_caps();
	m = make_vga_mode();
	m.status = 99u;
	m.actual_pclk_khz = 0xDEADBEEFu;
	m.mode_id = 0x12345678u;

	CHECK(ghci_mode_check(&caps, &m, NULL, 0u) == GHCI_DISP_MODE_STATUS_OK,
	      "garbage in output-only fields does not affect validation");
}

/* Verifies ghci_mode_same compares the exact 10 timing fields and ignores metadata. */
static void
test_mode_same(void)
{
	GhciDisplayModeDesc a;
	GhciDisplayModeDesc b;

	a = make_vga_mode();
	b = a;

	CHECK(ghci_mode_same(&a, &b), "identical descriptors match");

	b.mode_id = 7u;
	b.status = 2u;
	b.actual_pclk_khz = 12345u;
	b.struct_bytes = 0u;
	b.reserved[3] = 42u;
	CHECK(ghci_mode_same(&a, &b), "metadata fields ignored by ghci_mode_same");

	b = a; b.pixel_clock_khz++;
	CHECK(!ghci_mode_same(&a, &b), "pixel_clock_khz difference detected");
	b = a; b.hactive++;
	CHECK(!ghci_mode_same(&a, &b), "hactive difference detected");
	b = a; b.hsync_start++;
	CHECK(!ghci_mode_same(&a, &b), "hsync_start difference detected");
	b = a; b.hsync_end++;
	CHECK(!ghci_mode_same(&a, &b), "hsync_end difference detected");
	b = a; b.htotal++;
	CHECK(!ghci_mode_same(&a, &b), "htotal difference detected");
	b = a; b.vactive++;
	CHECK(!ghci_mode_same(&a, &b), "vactive difference detected");
	b = a; b.vsync_start++;
	CHECK(!ghci_mode_same(&a, &b), "vsync_start difference detected");
	b = a; b.vsync_end++;
	CHECK(!ghci_mode_same(&a, &b), "vsync_end difference detected");
	b = a; b.vtotal++;
	CHECK(!ghci_mode_same(&a, &b), "vtotal difference detected");
	b = a; b.flags ^= GHCI_DISP_MODE_FLAG_HSYNC_POS;
	CHECK(!ghci_mode_same(&a, &b), "flags difference detected");
}

/* Verifies refresh rate calculation in mHz including rounding and zero totals. */
static void
test_mode_refresh(void)
{
	GhciDisplayModeDesc m;

	m = make_vga_mode();
	CHECK(ghci_mode_refresh_mhz(&m) == 60000ULL,
	      "25200 kHz / (800 * 525) == 60000 mHz");

	m.pixel_clock_khz = 25175u;
	CHECK(ghci_mode_refresh_mhz(&m) == 59940ULL,
	      "25175 kHz / (800 * 525) == 59940 mHz rounded down");

	m.htotal = 0u;
	CHECK(ghci_mode_refresh_mhz(&m) == 0ULL, "htotal 0 yields 0 mHz");

	m = make_vga_mode();
	m.vtotal = 0u;
	CHECK(ghci_mode_refresh_mhz(&m) == 0ULL, "vtotal 0 yields 0 mHz");
}

/* Verifies fixed mode matching within 1% refresh tolerance and tie-breaking. */
static void
test_mode_match_fixed(void)
{
	GhciDisplayModeDesc fixed[3];
	GhciDisplayModeDesc req;

	fixed[0] = make_vga_mode();
	req = make_vga_mode();
	req.pixel_clock_khz = 25175u;
	req.flags = GHCI_DISP_MODE_FLAG_HSYNC_POS;
	CHECK(ghci_mode_match_fixed(fixed, 1u, &req) == 0,
	      "CVT 25175 kHz matches fixed 25200 kHz regardless of polarity");

	req.hactive = 800u;
	CHECK(ghci_mode_match_fixed(fixed, 1u, &req) == -1,
	      "different width does not match");

	/* Construct exact 1% boundary: fixed = 100000 mHz (pclk 100, 1000x1). */
	memset(&fixed[0], 0, sizeof(fixed[0]));
	fixed[0].hactive = 640u;
	fixed[0].vactive = 480u;
	fixed[0].htotal = 1000u;
	fixed[0].vtotal = 1u;
	fixed[0].pixel_clock_khz = 100u;

	req = fixed[0];
	req.pixel_clock_khz = 101u;
	CHECK(ghci_mode_match_fixed(fixed, 1u, &req) == 0,
	      "exact +1% refresh difference matches");

	req.pixel_clock_khz = 99u;
	CHECK(ghci_mode_match_fixed(fixed, 1u, &req) == 0,
	      "exact -1% refresh difference matches");

	/* 1 mHz beyond 1% fails: fixed = 60000 mHz, 1% = 600 mHz, req = 60601 mHz. */
	memset(&fixed[0], 0, sizeof(fixed[0]));
	fixed[0].hactive = 640u;
	fixed[0].vactive = 480u;
	fixed[0].htotal = 1000u;
	fixed[0].vtotal = 1000u;
	fixed[0].pixel_clock_khz = 60000u;

	req = fixed[0];
	req.pixel_clock_khz = 60600u;
	CHECK(ghci_mode_match_fixed(fixed, 1u, &req) == 0,
	      "60600 mHz matches 60000 mHz at exact 1%");
	req.pixel_clock_khz = 60601u;
	CHECK(ghci_mode_match_fixed(fixed, 1u, &req) == -1,
	      "60601 mHz exceeds 1% of 60000 mHz");

	/* Zero total never matches. */
	req = fixed[0];
	req.htotal = 0u;
	CHECK(ghci_mode_match_fixed(fixed, 1u, &req) == -1,
	      "request with zero refresh never matches");

	/* Closest refresh wins among multiple modes of the same size; ties take lowest index. */
	fixed[0] = make_vga_mode();
	fixed[1] = make_vga_mode();
	fixed[1].pixel_clock_khz = 31500u; /* 75 Hz */
	fixed[2] = fixed[1];

	req = make_vga_mode();
	req.pixel_clock_khz = 31400u;
	CHECK(ghci_mode_match_fixed(fixed, 3u, &req) == 1,
	      "closer 75 Hz mode beats 60 Hz and ties break to lowest index");
}

/* Verifies event ring slot indexing, look classification, and resync. */
static void
test_evring(void)
{
	uint64_t seqs[8];

	CHECK(ghci_evring_slot(1u, 1u, 32u) == 0u, "base 1 seq 1 -> slot 0");
	CHECK(ghci_evring_slot(32u, 1u, 32u) == 31u, "base 1 seq 32 -> slot 31");
	CHECK(ghci_evring_slot(33u, 1u, 32u) == 0u, "base 1 seq 33 wraps to slot 0");
	CHECK(ghci_evring_slot(5u, 5u, 32u) == 0u, "base 5 seq 5 -> slot 0");
	CHECK(ghci_evring_slot(37u, 5u, 32u) == 0u, "base 5 seq 37 wraps to slot 0");

	CHECK(ghci_evring_look(0u, 1u) == GHCI_EVRING_EMPTY, "seen < next is EMPTY");
	CHECK(ghci_evring_look(5u, 5u) == GHCI_EVRING_READY, "seen == next is READY");
	CHECK(ghci_evring_look(37u, 5u) == GHCI_EVRING_LOST, "seen > next is LOST");

	/* Wrapped ring: slots hold 101..108 out of order. */
	seqs[0] = 105u;
	seqs[1] = 106u;
	seqs[2] = 107u;
	seqs[3] = 108u;
	seqs[4] = 101u;
	seqs[5] = 102u;
	seqs[6] = 103u;
	seqs[7] = 104u;
	CHECK(ghci_evring_resync(seqs, 8u, 10u) == 109u,
	      "resync returns largest seq in ring plus one");

	memset(seqs, 0, sizeof(seqs));
	CHECK(ghci_evring_resync(seqs, 8u, 10u) == 11u,
	      "all-zero ring resync returns next + 1");

	seqs[0] = UINT64_MAX;
	CHECK(ghci_evring_resync(seqs, 8u, 10u) == UINT64_MAX,
	      "UINT64_MAX saturates without wrapping to zero");
}

/* Verifies scanout rectangle geometry, alignment, overflow, and PA bounds. */
static void
test_scan_check(void)
{
	struct ghci_scan_req req;
	uint64_t start;

	memset(&req, 0, sizeof(req));
	req.base = 0x100000ULL;
	req.size = 640ULL * 480ULL * 4ULL;
	req.pa_bits = 40u;
	req.offset = 0u;
	req.pitch = 2560u;
	req.cpp = 4u;
	req.x = 0u;
	req.y = 0u;
	req.width = 640u;
	req.height = 480u;

	start = 0x5555ULL;
	CHECK(ghci_scan_check(&req, &start) == 0 && start == 0x100000ULL,
	      "exact-size 640x480x4 scanout accepted");

	req.size -= 1ULL;
	start = 0x5555ULL;
	CHECK(ghci_scan_check(&req, &start) == -EINVAL && start == 0x5555ULL,
	      "one byte too small rejected with start untouched");

	req.size = 640ULL * 480ULL * 4ULL;
	req.pitch = 2561u;
	CHECK(ghci_scan_check(&req, &start) == -EINVAL && start == 0x5555ULL,
	      "non-64B-aligned pitch rejected");

	req.pitch = 2496u;
	CHECK(ghci_scan_check(&req, &start) == -EINVAL && start == 0x5555ULL,
	      "pitch narrower than width*cpp rejected");

	req.pitch = 2624u;
	req.size = 2624ULL * 480ULL;
	req.x = 1u;
	CHECK(ghci_scan_check(&req, &start) == -EINVAL && start == 0x5555ULL,
	      "x=1 unaligned start rejected");

	req.x = 16u;
	CHECK(ghci_scan_check(&req, &start) == 0 && start == 0x100040ULL,
	      "x=16 aligned start accepted when pitch has room");

	/* Overflow stress with maximal 32-bit fields. */
	req.base = UINT64_MAX - 0x1000ULL;
	req.size = 0x1000ULL;
	req.pa_bits = 64u;
	req.offset = UINT32_MAX;
	req.pitch = 0xFFFFFFC0u;
	req.cpp = 4u;
	req.x = 16u;
	req.y = UINT32_MAX;
	req.width = 640u;
	req.height = 480u;
	start = 0x7777ULL;
	CHECK(ghci_scan_check(&req, &start) == -EINVAL && start == 0x7777ULL,
	      "maximal fields overflow cleanly without UB");

	/* PA limit boundary at 2^40. */
	memset(&req, 0, sizeof(req));
	req.base = (1ULL << 40) - 64ULL;
	req.size = 64ULL;
	req.pa_bits = 40u;
	req.pitch = 64u;
	req.cpp = 4u;
	req.width = 16u;
	req.height = 1u;
	CHECK(ghci_scan_check(&req, &start) == 0 && start == req.base,
	      "last 64B block ending at 2^pa_bits passes");

	req.base = (1ULL << 40);
	CHECK(ghci_scan_check(&req, &start) == -EINVAL,
	      "block at or above 2^pa_bits rejected");

	/* Top of 64-bit address space with pa_bits == 64. */
	req.base = UINT64_MAX - 63ULL;
	req.size = 64ULL;
	req.pa_bits = 64u;
	CHECK(ghci_scan_check(&req, &start) == 0 && start == req.base,
	      "top 64B block of 64-bit address space passes");
}

/* Verifies all six supported I2C message plans and rejected invalid sequences. */
static void
test_i2c_plan(void)
{
	struct ghci_i2c_msg msgs[4];
	struct ghci_i2c_cmd cmd;
	uint8_t seg;
	uint8_t off;
	uint8_t scdc_w[2];

	seg = 0x01u;
	off = 0x00u;
	scdc_w[0] = 0x20u;
	scdc_w[1] = 0x03u;

	/* Form 1: R. */
	memset(msgs, 0, sizeof(msgs));
	msgs[0].addr = 0x54u;
	msgs[0].read = true;
	msgs[0].plain = true;
	msgs[0].len = 1u;
	CHECK(ghci_i2c_plan(msgs, 1, &cmd) == 0 &&
	      cmd.flags == 0u && cmd.addr_cfg == 0x54u &&
	      cmd.len == 1u && cmd.data == 0u,
	      "plain read planned");

	/* Form 2: W (SCDC write 2 bytes at 0x54). */
	msgs[0].read = false;
	msgs[0].len = 2u;
	msgs[0].buf = scdc_w;
	CHECK(ghci_i2c_plan(msgs, 1, &cmd) == 0 &&
	      cmd.flags == GHCI_DISP_I2C_FLAG_WRITE &&
	      cmd.addr_cfg == 0x54u && cmd.len == 2u && cmd.data == 0u,
	      "SCDC write planned");

	/* Form 3: off R (EDID block 0: write 0x00 @0x50, read 128 @0x50). */
	memset(msgs, 0, sizeof(msgs));
	msgs[0].addr = 0x50u;
	msgs[0].read = false;
	msgs[0].plain = true;
	msgs[0].len = 1u;
	msgs[0].buf = &off;
	msgs[1].addr = 0x50u;
	msgs[1].read = true;
	msgs[1].plain = true;
	msgs[1].len = 128u;
	CHECK(ghci_i2c_plan(msgs, 2, &cmd) == 0 &&
	      cmd.flags == GHCI_DISP_I2C_FLAG_HAS_OFFSET &&
	      cmd.addr_cfg == 0x50u && cmd.len == 128u && cmd.data == 1u,
	      "EDID block 0 offset read planned");

	/* Form 4: seg R. */
	memset(msgs, 0, sizeof(msgs));
	msgs[0].addr = 0x30u;
	msgs[0].read = false;
	msgs[0].plain = true;
	msgs[0].len = 1u;
	msgs[0].buf = &seg;
	msgs[1].addr = 0x50u;
	msgs[1].read = true;
	msgs[1].plain = true;
	msgs[1].len = 128u;
	CHECK(ghci_i2c_plan(msgs, 2, &cmd) == 0 &&
	      cmd.flags == GHCI_DISP_I2C_FLAG_HAS_SEG &&
	      cmd.addr_cfg == (0x50u | (1u << 16)) &&
	      cmd.len == 128u && cmd.data == 1u,
	      "seg read planned");

	/* Form 5: seg W. */
	msgs[1].read = false;
	msgs[1].len = 4u;
	CHECK(ghci_i2c_plan(msgs, 2, &cmd) == 0 &&
	      cmd.flags == (GHCI_DISP_I2C_FLAG_HAS_SEG | GHCI_DISP_I2C_FLAG_WRITE) &&
	      cmd.addr_cfg == (0x50u | (1u << 16)) &&
	      cmd.len == 4u && cmd.data == 1u,
	      "seg write planned");

	/* Form 6: seg off R (EDID block 2). */
	off = 0x80u;
	memset(msgs, 0, sizeof(msgs));
	msgs[0].addr = 0x30u;
	msgs[0].plain = true;
	msgs[0].len = 1u;
	msgs[0].buf = &seg;
	msgs[1].addr = 0x50u;
	msgs[1].plain = true;
	msgs[1].len = 1u;
	msgs[1].buf = &off;
	msgs[2].addr = 0x50u;
	msgs[2].read = true;
	msgs[2].plain = true;
	msgs[2].len = 128u;
	CHECK(ghci_i2c_plan(msgs, 3, &cmd) == 0 &&
	      cmd.flags == (GHCI_DISP_I2C_FLAG_HAS_SEG | GHCI_DISP_I2C_FLAG_HAS_OFFSET) &&
	      cmd.addr_cfg == (0x50u | (0x80u << 8) | (1u << 16)) &&
	      cmd.len == 128u && cmd.data == 2u,
	      "EDID block 2 seg+off read planned");

	/* Rejected sequences leave *out untouched. */
	cmd.flags = 0xAAAAu;
	CHECK(ghci_i2c_plan(msgs, 0, &cmd) == -EOPNOTSUPP && cmd.flags == 0xAAAAu,
	      "n=0 rejected");
	CHECK(ghci_i2c_plan(msgs, 4, &cmd) == -EOPNOTSUPP && cmd.flags == 0xAAAAu,
	      "n=4 rejected");

	msgs[0].len = 0u;
	CHECK(ghci_i2c_plan(msgs, 1, &cmd) == -EOPNOTSUPP, "len 0 rejected");
	msgs[0].len = 257u;
	CHECK(ghci_i2c_plan(msgs, 1, &cmd) == -EOPNOTSUPP, "len 257 rejected");
	msgs[0].len = 1u;
	msgs[0].addr = 0x80u;
	CHECK(ghci_i2c_plan(msgs, 1, &cmd) == -EOPNOTSUPP, "10-bit addr rejected");
	msgs[0].addr = 0x50u;
	msgs[0].plain = false;
	CHECK(ghci_i2c_plan(msgs, 1, &cmd) == -EOPNOTSUPP, "non-plain flag rejected");

	/* Read followed by write rejected. */
	memset(msgs, 0, sizeof(msgs));
	msgs[0].addr = 0x50u; msgs[0].read = true; msgs[0].plain = true; msgs[0].len = 1u;
	msgs[1].addr = 0x50u; msgs[1].read = false; msgs[1].plain = true; msgs[1].len = 1u;
	CHECK(ghci_i2c_plan(msgs, 2, &cmd) == -EOPNOTSUPP, "read then write rejected");

	/* 2-byte offset write rejected. */
	msgs[0].read = false; msgs[0].len = 2u; msgs[0].buf = scdc_w;
	msgs[1].read = true;
	CHECK(ghci_i2c_plan(msgs, 2, &cmd) == -EOPNOTSUPP, "2-byte offset rejected");
}

/* Verifies progress-based ring stall watching with rptr and fence changes. */
static void
test_stall_step(void)
{
	struct ghci_stall st;
	uint64_t limit;
	uint64_t sec;
	uint32_t i;

	memset(&st, 0, sizeof(st));
	limit = 5000000000ULL;
	sec = 1000000000ULL;

	CHECK(!ghci_stall_step(&st, true, 10u, 1u, 1000u, limit),
	      "first waiting call only arms");
	CHECK(!ghci_stall_step(&st, true, 10u, 1u, 1000u + limit - 1u, limit),
	      "1 ns before limit does not stall");
	CHECK(ghci_stall_step(&st, true, 10u, 1u, 1000u + limit, limit),
	      "at exact limit stalls");

	/* RPTR change resets the timer. */
	CHECK(!ghci_stall_step(&st, true, 11u, 1u, 1000u + limit + 10u, limit),
	      "rptr change resets stall timer");
	CHECK(!ghci_stall_step(&st, true, 11u, 1u, 1000u + 2u * limit + 9u, limit),
	      "no stall before new limit after rptr move");
	CHECK(ghci_stall_step(&st, true, 11u, 1u, 1000u + 2u * limit + 10u, limit),
	      "stalls at new limit after rptr move");

	/* Fence change resets the timer. */
	CHECK(!ghci_stall_step(&st, true, 11u, 2u, 2000u + 2u * limit, limit),
	      "fence change resets stall timer");

	/* Disarming and re-arming resets the timer. */
	CHECK(!ghci_stall_step(&st, false, 11u, 2u, 3000u + 2u * limit, limit),
	      "waiting=false disarms");
	CHECK(!ghci_stall_step(&st, true, 11u, 2u, 4000u + 2u * limit, limit),
	      "re-arming starts fresh");

	/* Long queue: fence stuck while rptr moves every second for 100 seconds. */
	memset(&st, 0, sizeof(st));
	for (i = 0u; i < 100u; i++) {
		CHECK(!ghci_stall_step(&st, true, i, 7u, (uint64_t)i * sec, limit),
		      "advancing rptr alone prevents stall over 100 seconds");
	}
}

/* Exercises randomized inputs across all four stateless calculators. */
static void
test_random_fuzz(void)
{
	struct rng_state rng;
	uint32_t i;
	uint32_t scan_passed;
	uint32_t mode_passed;

	rng.s = 0x123456789ABCDEF0ULL;
	scan_passed = 0u;
	mode_passed = 0u;

	/* Fuzz mode_check, mode_match_fixed, scan_check, and i2c_plan. */
	for (i = 0u; i < 1000000u; i++) {
		struct ghci_disp_caps caps;
		GhciDisplayModeDesc desc;
		GhciDisplayModeDesc fixed[2];
		struct ghci_scan_req req;
		struct ghci_i2c_msg msgs[3];
		struct ghci_i2c_cmd cmd;
		uint8_t byte_buf[3];
		uint64_t r0;
		uint64_t r1;
		uint64_t r2;
		uint64_t start;
		uint32_t st;
		int rc;
		int n;

		r0 = rng_next(&rng);
		r1 = rng_next(&rng);
		r2 = rng_next(&rng);

		/* Random mode_check and match_fixed. */
		memset(&caps, 0, sizeof(caps));
		memset(&desc, 0, sizeof(desc));
		caps.pclk_min_khz = (uint32_t)(r0 & 0xFFFFu);
		caps.pclk_max_khz = (uint32_t)((r0 >> 16) & 0xFFFFFu);
		caps.pclk_info = (r0 & (1ULL << 40)) ? GHCI_DISP_INFO_ARBITRARY_PCLK : 0u;
		caps.limits_h = (uint32_t)r1;
		caps.limits_v = (uint32_t)(r1 >> 32);
		caps.min_h_blank = (uint32_t)(r2 & 0xFFFFFFu);
		caps.min_v_blank = (uint32_t)((r2 >> 24) & 0xFFFFFFu);

		desc.struct_bytes = (r2 & (1ULL << 48)) ? 64u : (uint32_t)(r2 >> 56);
		desc.pixel_clock_khz = (uint32_t)(r0 >> 32);
		desc.hactive = (uint16_t)r1;
		desc.hsync_start = (uint16_t)(r1 >> 16);
		desc.hsync_end = (uint16_t)(r1 >> 32);
		desc.htotal = (uint16_t)(r1 >> 48);
		desc.vactive = (uint16_t)r2;
		desc.vsync_start = (uint16_t)(r2 >> 16);
		desc.vsync_end = (uint16_t)(r2 >> 32);
		desc.vtotal = (uint16_t)(r2 >> 48);
		desc.flags = (uint32_t)(r0 & 7u);
		fixed[0] = make_vga_mode();
		fixed[1] = desc;

		st = ghci_mode_check(&caps, &desc, fixed, (uint32_t)(r0 & 3u));
		if (st == GHCI_DISP_MODE_STATUS_OK)
			mode_passed++;
		CHECK(st == GHCI_DISP_MODE_STATUS_OK ||
		      st == GHCI_DISP_MODE_STATUS_UNSUPPORTED ||
		      st == GHCI_DISP_MODE_STATUS_INVALID_DESC,
		      "mode_check returns valid status code");

		rc = ghci_mode_match_fixed(fixed, 2u, &desc);
		CHECK(rc >= -1 && rc < 2, "match_fixed returns valid index");

		/* Random scan_check verified independently with 128-bit math. */
		req.base = r0 & ~63ULL;
		req.size = r1;
		req.pa_bits = (uint32_t)(1u + (r2 % 64u));
		req.offset = (uint32_t)((r2 >> 8) & 0xFFFFu);
		req.pitch = (uint32_t)((r2 >> 24) & 0xFFC0u);
		req.cpp = (r2 & 1u) ? 4u : 2u;
		req.x = (uint32_t)((r2 >> 40) & 0xFFu);
		req.y = (uint32_t)((r2 >> 48) & 0xFFu);
		req.width = (uint32_t)((r1 >> 32) & 0xFFFFu);
		req.height = (uint32_t)((r1 >> 48) & 0xFFFFu);

		/* Occasionally inject extreme values to test overflow guards. */
		if ((i & 0xFFu) == 0u) {
			req.base = r0;
			req.offset = (uint32_t)r1;
			req.pitch = (uint32_t)(r2 & ~63ULL);
			req.y = (uint32_t)(r1 >> 32);
			req.pa_bits = (uint32_t)(r0 & 0x7Fu);
		}

		start = 0x1111ULL;
		rc = ghci_scan_check(&req, &start);
		if (rc == 0) {
			struct u128 s128;
			struct u128 last128;
			struct u128 end128;
			struct u128 lim128;
			struct u128 line128;

			scan_passed++;
			CHECK((start % 64u) == 0u, "accepted start is 64B aligned");
			line128 = u128_mul64((uint64_t)req.x + (uint64_t)req.width,
					     (uint64_t)req.cpp);
			CHECK(u128_cmp(line128, u128_from((uint64_t)req.pitch)) <= 0,
			      "128-bit line width fits in pitch");

			s128 = u128_add(u128_from(req.base), u128_from((uint64_t)req.offset));
			s128 = u128_add(s128, u128_mul64((uint64_t)req.y, (uint64_t)req.pitch));
			s128 = u128_add(s128, u128_mul64((uint64_t)req.x, (uint64_t)req.cpp));
			CHECK(s128.hi == 0u && s128.lo == start,
			      "128-bit start matches returned start");

			last128 = u128_add(s128, u128_mul64((uint64_t)(req.height - 1u),
							    (uint64_t)req.pitch));
			last128 = u128_add(last128,
					   u128_from((uint64_t)req.width * (uint64_t)req.cpp - 1ULL));
			last128.lo |= 63ULL;
			end128 = u128_add(u128_from(req.base), u128_from(req.size));
			CHECK(u128_cmp(last128, end128) < 0,
			      "128-bit last byte inside [base, base+size)");
			if (req.pa_bits < 64u) {
				lim128 = u128_from(1ULL << req.pa_bits);
				CHECK(u128_cmp(last128, lim128) < 0,
				      "128-bit last byte below 2^pa_bits");
			}
		} else {
			CHECK(rc == -EINVAL && start == 0x1111ULL,
			      "failed scan_check leaves start untouched");
		}

		/* Random i2c_plan. */
		byte_buf[0] = (uint8_t)r0;
		byte_buf[1] = (uint8_t)(r0 >> 8);
		byte_buf[2] = (uint8_t)(r0 >> 16);
		n = (int)(r1 % 4u);
		msgs[0].addr = (uint16_t)(r0 & 0xFFu);
		msgs[0].read = (r0 & 0x100u) != 0u;
		msgs[0].plain = (r0 & 0x200u) != 0u;
		msgs[0].len = (uint16_t)((r0 >> 10) & 0x1FFu);
		msgs[0].buf = &byte_buf[0];

		msgs[1].addr = (uint16_t)((r1 >> 8) & 0xFFu);
		msgs[1].read = (r1 & 0x10000u) != 0u;
		msgs[1].plain = (r1 & 0x20000u) != 0u;
		msgs[1].len = (uint16_t)((r1 >> 18) & 0x1FFu);
		msgs[1].buf = &byte_buf[1];

		msgs[2].addr = (uint16_t)((r2 >> 8) & 0xFFu);
		msgs[2].read = (r2 & 0x10000u) != 0u;
		msgs[2].plain = (r2 & 0x20000u) != 0u;
		msgs[2].len = (uint16_t)((r2 >> 18) & 0x1FFu);
		msgs[2].buf = &byte_buf[2];

		rc = ghci_i2c_plan(msgs, n, &cmd);
		CHECK(rc == 0 || rc == -EOPNOTSUPP, "i2c_plan returns 0 or -EOPNOTSUPP");
		if (rc == 0) {
			CHECK(cmd.len >= 1u && cmd.len <= 256u, "planned len in range");
			CHECK(cmd.data < (uint32_t)n, "planned data index in range");
		}
	}

	CHECK(scan_passed > 0u, "random fuzz exercised passing scan_check cases");
	(void)mode_passed;
}

int
main(void)
{
	test_mode_check_valid();
	test_mode_check_boundaries();
	test_mode_check_order();
	test_mode_check_ignored_outputs();
	test_mode_same();
	test_mode_refresh();
	test_mode_match_fixed();
	test_evring();
	test_scan_check();
	test_i2c_plan();
	test_stall_step();
	test_random_fuzz();

	if (failures != 0) {
		fprintf(stderr, "test_ghci_disp_calc: %d FAILURE(S) out of %d checks\n",
			failures, checks_run);
		return 1;
	}

	printf("test_ghci_disp_calc: ALL PASSED (%d checks)\n", checks_run);
	return 0;
}
