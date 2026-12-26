/*
 * Moonphaser SoC v1 — Display-Only GPU Integration Test Software (RV64G + Zicbom)
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include <stdint.h>
#include "ghci_regs.h"

#define SYSREGS_BASE       0x10010000UL
#define SYS_SCRATCH0       (*(volatile uint32_t *)(SYSREGS_BASE + 0x28UL))
#define SYS_SCRATCH1       (*(volatile uint32_t *)(SYSREGS_BASE + 0x2CUL))
#define SYS_MMIO_FAULT     (*(volatile uint32_t *)(SYSREGS_BASE + 0x44UL))
#define SYS_MEMERR_STAT    (*(volatile uint32_t *)(SYSREGS_BASE + 0x48UL))

#define GPU_BAR0_BASE      0x20000000UL
#define GPU_REG(off)       (*(volatile uint32_t *)(GPU_BAR0_BASE + (uint64_t)(off)))

#define FB_BASE_ADDR       0xBFE00000UL
#define FB_WIDTH           640u
#define FB_HEIGHT          480u
#define FB_STRIDE          2560u

#define MODE_DESC_ADDR     0x80020000UL
#define COMP_MODE_ADDR     0x80021000UL
#define FLIP_REC_ADDR      0x80021040UL
#define COMP_SET_ADDR      0x80021080UL
#define COMP_SET_BAD_ADDR  0x800210C0UL
#define RING_BASE_ADDR     0x80030000UL
#define RING_SIZE_BYTES    4096u
#define STRESS_BASE_ADDR   0x80040000UL
#define STRESS_SIZE_BYTES  (128u * 1024u)

/* Mutation flags passed by testbench via SYS_SCRATCH1[3:0] */
#define MUT_OMIT_FLIP      (1u << 0)
#define MUT_OMIT_FLUSH     (1u << 1)
#define MUT_ENABLE_ZERO    (1u << 2)
#define MUT_BAD_COMP_ADDR  (1u << 3)

/* Handshake bits set by testbench in SYS_SCRATCH1[11:8] */
#define TB_GO_STEP5        (1u << 8)
#define TB_GO_STEP6        (1u << 9)
#define TB_GO_STEP7        (1u << 10)
#define TB_GO_FINISH       (1u << 11)

/* Status codes written by CPU to SYS_SCRATCH0 */
#define CPU_ST_DOORBELL    0x10000001u
#define CPU_ST_SETUP_OK    0x10000002u
#define CPU_ST_RESET_DONE  0x10000003u
#define CPU_ST_ROW2_DONE   0x10000004u
#define CPU_ST_STRESS_RUN  0x10000005u
#define CPU_ST_PASS        0x600D0001u
#define CPU_ST_FAIL_BASE   0xBAD00000u

static inline void fence_rw(void)
{
	__asm__ volatile("fence rw, rw" ::: "memory");
}

static inline void cbo_flush_line(uint64_t addr)
{
	__asm__ volatile("cbo.flush 0(%0)" :: "r"(addr) : "memory");
}

static inline void cbo_inval_line(uint64_t addr)
{
	__asm__ volatile("cbo.inval 0(%0)" :: "r"(addr) : "memory");
}

static void flush_range(uint64_t base, uint64_t len)
{
	uint64_t a = base & ~63ULL;
	uint64_t end = base + len;
	while (a < end) {
		cbo_flush_line(a);
		a += 64ULL;
	}
	fence_rw();
}

static void fail_code(uint32_t code)
{
	SYS_SCRATCH0 = CPU_ST_FAIL_BASE | code;
	for (;;)
		;
}

static inline uint32_t pat1_pixel(uint32_t y, uint32_t x)
{
	uint32_t b = (x * 3u + y * 5u + 0x11u) & 0xFFu;
	uint32_t g = (x * 7u + y * 11u + 0x22u) & 0xFFu;
	uint32_t r = (x * 13u + y * 17u + 0x33u) & 0xFFu;
	uint32_t a = (x ^ y ^ 0xA5u) & 0xFFu;
	return (a << 24) | (r << 16) | (g << 8) | b;
}

static inline uint32_t pat2_pixel(uint32_t y, uint32_t x)
{
	uint32_t b = (x * 11u + y * 3u + 0xA1u) & 0xFFu;
	uint32_t g = (x * 5u + y * 13u + 0xB2u) & 0xFFu;
	uint32_t r = (x * 17u + y * 7u + 0xC3u) & 0xFFu;
	uint32_t a = (x ^ y ^ 0x5Au) & 0xFFu;
	return (a << 24) | (r << 16) | (g << 8) | b;
}

static void write_fb_row(uint32_t y, int use_pat2, int do_flush)
{
	volatile uint32_t *row = (volatile uint32_t *)(FB_BASE_ADDR + (uint64_t)y * FB_STRIDE);
	for (uint32_t x = 0; x < FB_WIDTH; x++) {
		row[x] = use_pat2 ? pat2_pixel(y, x) : pat1_pixel(y, x);
	}
	if (do_flush) {
		flush_range(FB_BASE_ADDR + (uint64_t)y * FB_STRIDE, FB_STRIDE);
	}
}

static inline uint32_t ghci_hdr(uint8_t op, uint8_t dwords, uint16_t flags)
{
	return ((uint32_t)flags << 16) | ((uint32_t)dwords << 8) | (uint32_t)op;
}

void disp_main(void)
{
	uint32_t mut = SYS_SCRATCH1 & 0xFu;

	/* ----------------------------------------------------------------
	 * Step 1: Read MAGIC & VERSION, CTRL.RESET -> 0, STATUS.MEM_READY
	 * ---------------------------------------------------------------- */
	uint32_t magic = GPU_REG(GHCI_REG_MAGIC);
	uint32_t ver   = GPU_REG(GHCI_REG_VERSION);
	if (magic != GHCI_MAGIC_VALUE)
		fail_code(1u);
	if (ver != 0x00010000u)
		fail_code(2u);

	GPU_REG(GHCI_REG_CTRL) = GHCI_CTRL_RESET;
	uint32_t t;
	for (t = 0; t < 100000u; t++) {
		if ((GPU_REG(GHCI_REG_CTRL) & GHCI_CTRL_RESET) == 0u)
			break;
	}
	if ((GPU_REG(GHCI_REG_CTRL) & GHCI_CTRL_RESET) != 0u)
		fail_code(3u);

	for (t = 0; t < 100000u; t++) {
		if ((GPU_REG(GHCI_REG_STATUS) & GHCI_STATUS_MEM_READY) != 0u)
			break;
	}
	if ((GPU_REG(GHCI_REG_STATUS) & GHCI_STATUS_MEM_READY) == 0u)
		fail_code(4u);

	/* ----------------------------------------------------------------
	 * Step 2: Cached writes to FB (rows 0..3, 239..240, 478..479) + flush
	 * ---------------------------------------------------------------- */
	int do_flush = ((mut & MUT_OMIT_FLUSH) == 0u);
	static const uint32_t cpu_rows[8] = { 0u, 1u, 2u, 3u, 239u, 240u, 478u, 479u };
	for (uint32_t i = 0; i < 8u; i++) {
		write_fb_row(cpu_rows[i], 0, do_flush);
	}

	/* ----------------------------------------------------------------
	 * Step 3: Build 4 KiB ring: SET_MODE -> FLIP -> DISP_SET(ENABLE)
	 * ---------------------------------------------------------------- */
	volatile uint32_t *mdesc = (volatile uint32_t *)MODE_DESC_ADDR;
	for (uint32_t i = 0; i < 16u; i++)
		mdesc[i] = 0u;
	mdesc[0] = 64u;                           /* struct_bytes */
	mdesc[1] = 25000u;                        /* pixel_clock_khz */
	mdesc[2] = (656u << 16) | 640u;           /* hsync_start | hactive */
	mdesc[3] = (800u << 16) | 752u;           /* htotal | hsync_end */
	mdesc[4] = (490u << 16) | 480u;           /* vsync_start | vactive */
	mdesc[5] = (525u << 16) | 492u;           /* vtotal | vsync_end */
	mdesc[6] = 0u;                            /* flags: negative hsync/vsync */
	mdesc[7] = 0xDEAD0000u;                   /* status (out) */
	mdesc[8] = 0xDEAD0001u;                   /* actual_pclk_khz (out) */
	mdesc[9] = 0xDEAD0002u;                   /* mode_id (out) */
	flush_range(MODE_DESC_ADDR, 64u);

	volatile uint64_t *comp_mode = (volatile uint64_t *)COMP_MODE_ADDR;
	volatile uint64_t *flip_rec  = (volatile uint64_t *)FLIP_REC_ADDR;
	volatile uint64_t *comp_set  = (volatile uint64_t *)COMP_SET_ADDR;
	volatile uint64_t *comp_bad  = (volatile uint64_t *)COMP_SET_BAD_ADDR;
	*comp_mode = 0ULL;
	flip_rec[0] = 0ULL;
	flip_rec[1] = 0ULL;
	*comp_set  = 0ULL;
	*comp_bad  = 0ULL;
	flush_range(COMP_MODE_ADDR, 256u);

	volatile uint32_t *ring = (volatile uint32_t *)RING_BASE_ADDR;
	uint32_t wp = 0u;

	/* 0x52 SET_MODE (8 dwords, completion write flag = 0x0100) */
	ring[wp++] = ghci_hdr(0x52u, 8u, 0x0100u);
	ring[wp++] = 0u;                          /* display_id */
	ring[wp++] = (uint32_t)MODE_DESC_ADDR;    /* desc_pa_lo */
	ring[wp++] = 0u;                          /* desc_pa_hi */
	ring[wp++] = (uint32_t)COMP_MODE_ADDR;    /* comp_pa_lo */
	ring[wp++] = 0u;                          /* comp_pa_hi */
	ring[wp++] = 0x00000052u;                 /* comp_val_lo */
	ring[wp++] = 0u;                          /* comp_val_hi */

	/* 0x51 FLIP (10 dwords, B8G8R8A8_UNORM = 0x28, record enable = 0x08) */
	if ((mut & MUT_OMIT_FLIP) == 0u) {
		ring[wp++] = ghci_hdr(0x51u, 10u, 0x0000u);
		ring[wp++] = 0u;                  /* display_id */
		ring[wp++] = (uint32_t)FB_BASE_ADDR; /* fb_pa_lo */
		ring[wp++] = 0u;                  /* fb_pa_hi */
		ring[wp++] = FB_STRIDE;           /* stride */
		ring[wp++] = 0x28u;               /* format: B8G8R8A8_UNORM (B8G8R8X8) */
		ring[wp++] = 0x08u;               /* flags: rec_en=1, no irq */
		ring[wp++] = 0x00000111u;         /* rec_val */
		ring[wp++] = (uint32_t)FLIP_REC_ADDR; /* rec_pa_lo */
		ring[wp++] = 0u;                  /* rec_pa_hi */
	}

	/* 0x50 DISP_SET (6 dwords, ENABLE = bit 0, completion write = bit 8) */
	uint16_t set_flags = ((mut & MUT_ENABLE_ZERO) != 0u) ? 0x0100u : 0x0101u;
	uint32_t set_comp  = ((mut & MUT_BAD_COMP_ADDR) != 0u)
	                     ? (uint32_t)COMP_SET_BAD_ADDR
	                     : (uint32_t)COMP_SET_ADDR;
	ring[wp++] = ghci_hdr(0x50u, 6u, set_flags);
	ring[wp++] = 0u;                          /* display_id */
	ring[wp++] = set_comp;                    /* comp_pa_lo */
	ring[wp++] = 0u;                          /* comp_pa_hi */
	ring[wp++] = 0x00000050u;                 /* comp_val_lo */
	ring[wp++] = 0u;                          /* comp_val_hi */

	flush_range(RING_BASE_ADDR, RING_SIZE_BYTES);

	GPU_REG(GHCI_REG_RING_BASE_LO) = (uint32_t)RING_BASE_ADDR;
	GPU_REG(GHCI_REG_RING_BASE_HI) = 0u;
	GPU_REG(GHCI_REG_RING_SIZE)    = RING_SIZE_BYTES;
	GPU_REG(GHCI_REG_RING_WPTR)    = 0u;
	GPU_REG(GHCI_REG_IRQ_ENABLE)   = 0u;
	GPU_REG(GHCI_REG_CTRL)         = GHCI_CTRL_RUN;

	for (t = 0; t < 100000u; t++) {
		if ((GPU_REG(GHCI_REG_STATUS) & GHCI_STATUS_RUNNING) != 0u)
			break;
	}
	if ((GPU_REG(GHCI_REG_STATUS) & GHCI_STATUS_RUNNING) == 0u)
		fail_code(5u);

	SYS_SCRATCH0 = CPU_ST_DOORBELL;
	GPU_REG(GHCI_REG_RING_WPTR) = wp;

	/* ----------------------------------------------------------------
	 * Step 4: Poll completion with cbo.inval (bounded), check mode OK
	 * ---------------------------------------------------------------- */
	uint64_t got_comp = 0ULL;
	for (t = 0; t < 50000u; t++) {
		cbo_inval_line(COMP_SET_ADDR);
		fence_rw();
		got_comp = *comp_set;
		if (got_comp != 0ULL)
			break;
	}
	if (got_comp != 0x0000000000000050ULL)
		fail_code(6u);

	cbo_inval_line(MODE_DESC_ADDR);
	fence_rw();
	if (mdesc[7] != 0u)       /* status == OK */
		fail_code(7u);
	if (mdesc[8] != 25000u)   /* actual_pclk_khz */
		fail_code(8u);
	if (mdesc[9] != 0u)       /* mode_id */
		fail_code(9u);

	SYS_SCRATCH0 = CPU_ST_SETUP_OK;

	/* Wait for TB to finish verifying Frame 1 (B1 + B2) before Step 5 */
	while ((SYS_SCRATCH1 & TB_GO_STEP5) == 0u)
		;

	/* ----------------------------------------------------------------
	 * Step 5: CTRL.RESET again, never touch ring regs, fill ring 0xFF
	 * ---------------------------------------------------------------- */
	GPU_REG(GHCI_REG_CTRL) = GHCI_CTRL_RESET;
	for (t = 0; t < 100000u; t++) {
		if ((GPU_REG(GHCI_REG_CTRL) & GHCI_CTRL_RESET) == 0u)
			break;
	}
	if ((GPU_REG(GHCI_REG_CTRL) & GHCI_CTRL_RESET) != 0u)
		fail_code(10u);

	for (uint32_t i = 0; i < (RING_SIZE_BYTES / 4u); i++)
		ring[i] = 0xFFFFFFFFu;
	flush_range(RING_BASE_ADDR, RING_SIZE_BYTES);

	SYS_SCRATCH0 = CPU_ST_RESET_DONE;

	/* Wait for TB to verify B3 (RESET frame + 2 subsequent frames) */
	while ((SYS_SCRATCH1 & TB_GO_STEP6) == 0u)
		;

	/* ----------------------------------------------------------------
	 * Step 6: Rewrite FB row 2 with new pattern + flush
	 * ---------------------------------------------------------------- */
	write_fb_row(2u, 1, 1);
	SYS_SCRATCH0 = CPU_ST_ROW2_DONE;

	/* Wait for TB to verify B4 then start B6 DDR stress */
	while ((SYS_SCRATCH1 & TB_GO_STEP7) == 0u)
		;

	/* ----------------------------------------------------------------
	 * Step 7 (B6): Sustained CPU DDR read/write traffic during scanout
	 * ---------------------------------------------------------------- */
	SYS_SCRATCH0 = CPU_ST_STRESS_RUN;
	volatile uint64_t *stress = (volatile uint64_t *)STRESS_BASE_ADDR;
	uint64_t iter = 0ULL;
	uint64_t acc = 0ULL;
	while ((SYS_SCRATCH1 & TB_GO_FINISH) == 0u) {
		uint32_t idx = (uint32_t)((iter * 8ULL) & ((STRESS_SIZE_BYTES / 8u) - 1u));
		uint64_t val = (iter << 32) ^ 0xA5A55A5A12345678ULL ^ acc;
		stress[idx] = val;
		cbo_flush_line(STRESS_BASE_ADDR + ((uint64_t)idx * 8ULL));
		acc ^= stress[(idx + 512u) & ((STRESS_SIZE_BYTES / 8u) - 1u)];
		iter++;
	}
	fence_rw();

	if (SYS_MEMERR_STAT != 0u)
		fail_code(11u);
	if (SYS_MMIO_FAULT != 0u)
		fail_code(12u);

	SYS_SCRATCH0 = CPU_ST_PASS;
	for (;;)
		;
}
