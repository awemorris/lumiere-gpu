/*
 * Moonphaser SoC v1 — Bare-Metal RV64I mp_sdio Helper (SD Read)
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include <stdint.h>
#include "../sd_helper_proto.h"

/* mp_sdio MMIO register base & offsets */
#define SDIO_BASE         0x10020000ULL
#define SDIO_CTRL         0x00u
#define SDIO_CLKDIV       0x04u
#define SDIO_CMD          0x08u
#define SDIO_ARG          0x0Cu
#define SDIO_BLKSIZE      0x10u
#define SDIO_BLKCNT       0x14u
#define SDIO_STATUS       0x18u
#define SDIO_IRQ_STAT     0x1Cu
#define SDIO_IRQ_EN       0x20u
#define SDIO_RESP0        0x24u
#define SDIO_RESP1        0x28u
#define SDIO_RESP2        0x2Cu
#define SDIO_RESP3        0x30u
#define SDIO_DATA         0x34u
#define SDIO_TIMEOUT      0x38u

/* CTRL bits */
#define CTRL_CLK_EN       (1u << 0)
#define CTRL_BUS_WIDTH_4  (1u << 1)
#define CTRL_SW_RESET     (1u << 2)
#define CTRL_TX_FIFO_CLR  (1u << 3)
#define CTRL_RX_FIFO_CLR  (1u << 4)
#define CTRL_INIT_CLKS    (1u << 5)

/* CMD bits */
#define CMD_RESP_NONE     (0u << 6)
#define CMD_RESP_48       (1u << 6)
#define CMD_RESP_136      (2u << 6)
#define CMD_CHECK_CRC     (1u << 8)
#define CMD_CHECK_BUSY    (1u << 9)
#define CMD_DATA_EN       (1u << 10)
#define CMD_DATA_WRITE    (1u << 11)
#define CMD_START         (1u << 15)

/* STATUS bits */
#define ST_CMD_BUSY       (1u << 0)
#define ST_DAT_BUSY       (1u << 1)
#define ST_CARD_BUSY      (1u << 2)
#define ST_CMD_DONE       (1u << 3)
#define ST_DAT_DONE       (1u << 4)
#define ST_CMD_TIMEOUT    (1u << 5)
#define ST_CMD_CRC_ERR    (1u << 6)
#define ST_DAT_TIMEOUT    (1u << 7)
#define ST_DAT_CRC_ERR    (1u << 8)
#define ST_WR_CRC_NAK     (1u << 9)
#define ST_INIT_BUSY      (1u << 14)

#define ST_CMD_ERR_MASK   (ST_CMD_TIMEOUT | ST_CMD_CRC_ERR)
#define ST_DAT_ERR_MASK   (ST_DAT_TIMEOUT | ST_DAT_CRC_ERR | ST_WR_CRC_NAK)

/* R1 card status error bits (excluding APP_CMD, READY_FOR_DATA, CURRENT_STATE) */
#define R1_ERR_MASK       0xFDF90008u

/* SDIO clock dividers @ 100 MHz periph_clk: f_sd = 100 MHz / (2 * (DIV + 1)) */
#define SDIO_CLKDIV_INIT  124u  /* 400 kHz */
#define SDIO_CLKDIV_RUN   2u    /* 16.7 MHz */

static inline void mmio_w32(uint32_t off, uint32_t val)
{
	*(volatile uint32_t *)(uintptr_t)(SDIO_BASE + (uint64_t)off) = val;
}

static inline uint32_t mmio_r32(uint32_t off)
{
	return *(volatile uint32_t *)(uintptr_t)(SDIO_BASE + (uint64_t)off);
}

/* Zicbom cache maintenance (64-byte cache lines on Sukuna L1D/L2) */
static inline void fence_all(void)
{
	__asm__ volatile ("fence iorw, iorw" ::: "memory");
}

static inline void cbo_inval_line(uintptr_t addr)
{
	__asm__ volatile (".insn i 0x0f, 2, x0, 0(%0)" :: "r"(addr) : "memory");
}

static inline void cbo_flush_line(uintptr_t addr)
{
	__asm__ volatile (".insn i 0x0f, 2, x0, 2(%0)" :: "r"(addr) : "memory");
}

static void dcache_inval_range(uintptr_t addr, uint32_t len)
{
	uintptr_t p = addr & ~(uintptr_t)(SDH_CACHE_LINE_BYTES - 1u);
	uintptr_t end = addr + (uintptr_t)len;
	fence_all();
	while (p < end) {
		cbo_inval_line(p);
		p += SDH_CACHE_LINE_BYTES;
	}
	fence_all();
}

static void dcache_flush_range(uintptr_t addr, uint32_t len)
{
	uintptr_t p = addr & ~(uintptr_t)(SDH_CACHE_LINE_BYTES - 1u);
	uintptr_t end = addr + (uintptr_t)len;
	fence_all();
	while (p < end) {
		cbo_flush_line(p);
		p += SDH_CACHE_LINE_BYTES;
	}
	fence_all();
}

/* Card state */
static uint32_t g_inited;
static uint32_t g_is_sdhc;
static uint32_t g_bus4;
static uint32_t g_rca;
static uint32_t g_csd_ver;
static uint64_t g_capacity;

static void sdio_sw_reset(void)
{
	mmio_w32(SDIO_CTRL, CTRL_SW_RESET);
	while ((mmio_r32(SDIO_CTRL) & CTRL_SW_RESET) != 0u)
		;
	while ((mmio_r32(SDIO_STATUS) & (ST_CMD_BUSY | ST_DAT_BUSY | ST_INIT_BUSY)) != 0u)
		;
}

static uint32_t sdio_ctrl_base(void)
{
	return CTRL_CLK_EN | (g_bus4 ? CTRL_BUS_WIDTH_4 : 0u);
}

static int sdio_send_cmd(uint32_t idx, uint32_t arg, uint32_t flags, uint32_t *st_out)
{
	while ((mmio_r32(SDIO_STATUS) & (ST_CMD_BUSY | ST_DAT_BUSY | ST_INIT_BUSY)) != 0u)
		;
	mmio_w32(SDIO_ARG, arg);
	mmio_w32(SDIO_CMD, (idx & 0x3Fu) | flags | CMD_START);

	uint32_t st;
	do {
		st = mmio_r32(SDIO_STATUS);
	} while ((st & (ST_CMD_BUSY | ST_DAT_BUSY)) != 0u);

	if (st_out)
		*st_out = st;
	if ((st & (ST_CMD_ERR_MASK | ST_DAT_ERR_MASK)) != 0u)
		return -1;
	return 0;
}

static int parse_csd_capacity(uint32_t r3, uint32_t r2, uint32_t r1,
                              uint64_t *cap_out, uint32_t *ver_out)
{
	uint32_t csd_struct = (r3 >> 30) & 3u;
	*ver_out = csd_struct;

	if (csd_struct == 1u) {
		/* CSD v2.0 (SDHC / SDXC): C_SIZE = CSD[69:48] (22 bits) */
		uint64_t c_size = (((uint64_t)(r2 & 0x3Fu)) << 16) | ((r1 >> 16) & 0xFFFFu);
		*cap_out = (c_size + 1ULL) << 10;
		return 0;
	} else if (csd_struct == 0u) {
		/* CSD v1.0 (SDSC): READ_BL_LEN=[83:80], C_SIZE=[73:62], C_SIZE_MULT=[49:47] */
		uint32_t read_bl_len = (r2 >> 16) & 0xFu;
		uint64_t c_size = (((uint64_t)(r2 & 0x3FFu)) << 2) | ((r1 >> 30) & 0x3u);
		uint32_t c_size_mult = (r1 >> 15) & 0x7u;
		if (read_bl_len < 9u || read_bl_len > 11u)
			return -1;
		uint64_t blocknr = (c_size + 1ULL) << (c_size_mult + 2u);
		*cap_out = blocknr << (read_bl_len - 9u);
		return 0;
	} else if (csd_struct == 2u) {
		/* CSD v3.0 (SDUC): C_SIZE = CSD[75:48] (28 bits) */
		uint64_t c_size = (((uint64_t)(r2 & 0xFFFu)) << 16) | ((r1 >> 16) & 0xFFFFu);
		*cap_out = (c_size + 1ULL) << 10;
		return 0;
	}
	return -1;
}

static uint32_t sd_init_card(uint32_t *detail_out)
{
	uint32_t st = 0;
	g_inited = 0;
	g_is_sdhc = 0;
	g_bus4 = 0;
	g_rca = 0;
	g_csd_ver = 0;
	g_capacity = 0;

	sdio_sw_reset();
	mmio_w32(SDIO_CLKDIV, SDIO_CLKDIV_INIT); /* 400 kHz @ 100 MHz */
	mmio_w32(SDIO_TIMEOUT, 10000000u);       /* 600 ms @ 16.7 MHz (SDXC write busy up to 500 ms) */
	mmio_w32(SDIO_BLKSIZE, SDH_SECTOR_BYTES);
	mmio_w32(SDIO_BLKCNT, 1u);
	mmio_w32(SDIO_CTRL, CTRL_CLK_EN | CTRL_TX_FIFO_CLR | CTRL_RX_FIFO_CLR);

	/* 80 initialization clocks */
	mmio_w32(SDIO_CTRL, CTRL_CLK_EN | CTRL_INIT_CLKS);
	while ((mmio_r32(SDIO_STATUS) & ST_INIT_BUSY) != 0u)
		;

	/* CMD0: GO_IDLE_STATE */
	if (sdio_send_cmd(0u, 0u, CMD_RESP_NONE, &st) != 0) {
		*detail_out = (1u << 24) | (st & 0xFFFFu);
		return SDH_ERR_SD_INIT;
	}

	/* CMD8: SEND_IF_COND (2.7-3.6V, check pattern 0xAA) */
	uint32_t sd_v2 = 0u;
	if (sdio_send_cmd(8u, 0x000001AAu, CMD_RESP_48 | CMD_CHECK_CRC, &st) == 0) {
		if ((mmio_r32(SDIO_RESP0) & 0xFFFu) != 0x1AAu) {
			*detail_out = (2u << 24) | (mmio_r32(SDIO_RESP0) & 0xFFFFu);
			return SDH_ERR_SD_INIT;
		}
		sd_v2 = 1u;
	} else if ((st & ST_CMD_TIMEOUT) == 0u) {
		*detail_out = (2u << 24) | (st & 0xFFFFu);
		return SDH_ERR_SD_INIT;
	}

	/* ACMD41: SD_SEND_OP_COND loop */
	uint32_t ocr = 0u;
	uint32_t acmd41_arg = sd_v2 ? 0x40FF8000u : 0x00FF8000u;
	uint32_t tries;
	for (tries = 0; tries < 2000u; tries++) {
		if (sdio_send_cmd(55u, 0u, CMD_RESP_48 | CMD_CHECK_CRC, &st) != 0) {
			*detail_out = (3u << 24) | (st & 0xFFFFu);
			return SDH_ERR_SD_INIT;
		}
		/* R3 has no CRC7 */
		if (sdio_send_cmd(41u, acmd41_arg, CMD_RESP_48, &st) != 0) {
			*detail_out = (4u << 24) | (st & 0xFFFFu);
			return SDH_ERR_SD_INIT;
		}
		ocr = mmio_r32(SDIO_RESP0);
		if ((ocr & (1u << 31)) != 0u)
			break;
	}
	if ((ocr & (1u << 31)) == 0u) {
		*detail_out = (4u << 24) | 0xFFFFu;
		return SDH_ERR_SD_INIT;
	}
	g_is_sdhc = (ocr >> 30) & 1u;

	/* CMD2: ALL_SEND_CID (R2) */
	if (sdio_send_cmd(2u, 0u, CMD_RESP_136 | CMD_CHECK_CRC, &st) != 0) {
		*detail_out = (5u << 24) | (st & 0xFFFFu);
		return SDH_ERR_SD_INIT;
	}

	/* CMD3: SEND_RELATIVE_ADDR (R6) */
	if (sdio_send_cmd(3u, 0u, CMD_RESP_48 | CMD_CHECK_CRC, &st) != 0) {
		*detail_out = (6u << 24) | (st & 0xFFFFu);
		return SDH_ERR_SD_INIT;
	}
	g_rca = (mmio_r32(SDIO_RESP0) >> 16) & 0xFFFFu;

	/* CMD9: SEND_CSD (R2) -> read card capacity */
	if (sdio_send_cmd(9u, g_rca << 16, CMD_RESP_136 | CMD_CHECK_CRC, &st) != 0) {
		*detail_out = (7u << 24) | (st & 0xFFFFu);
		return SDH_ERR_SD_INIT;
	}
	uint32_t r3 = mmio_r32(SDIO_RESP3);
	uint32_t r2 = mmio_r32(SDIO_RESP2);
	uint32_t r1 = mmio_r32(SDIO_RESP1);
	if (parse_csd_capacity(r3, r2, r1, &g_capacity, &g_csd_ver) != 0 || g_capacity == 0ULL) {
		*detail_out = (8u << 24) | g_csd_ver;
		return SDH_ERR_CSD;
	}

	/* CMD7: SELECT_CARD (R1b) */
	if (sdio_send_cmd(7u, g_rca << 16, CMD_RESP_48 | CMD_CHECK_CRC | CMD_CHECK_BUSY, &st) != 0) {
		*detail_out = (9u << 24) | (st & 0xFFFFu);
		return SDH_ERR_SD_INIT;
	}

	/* SDSC requires explicit CMD16(512) */
	if (!g_is_sdhc) {
		if (sdio_send_cmd(16u, SDH_SECTOR_BYTES, CMD_RESP_48 | CMD_CHECK_CRC, &st) != 0) {
			*detail_out = (10u << 24) | (st & 0xFFFFu);
			return SDH_ERR_SD_INIT;
		}
	}

	/* Switch to 4-bit bus width (ACMD6 arg=2) */
	if (sdio_send_cmd(55u, g_rca << 16, CMD_RESP_48 | CMD_CHECK_CRC, &st) == 0 &&
	    sdio_send_cmd(6u, 2u, CMD_RESP_48 | CMD_CHECK_CRC, &st) == 0) {
		g_bus4 = 1u;
		mmio_w32(SDIO_CTRL, sdio_ctrl_base());
	}

	/* Switch to 16.7 MHz data clock (CLKDIV=2 @ 100 MHz) */
	mmio_w32(SDIO_CLKDIV, SDIO_CLKDIV_RUN);
	g_inited = 1u;
	*detail_out = 0u;
	return SDH_OK;
}

static uint32_t check_bounds(uint64_t lba, uint32_t count)
{
	if (!g_inited)
		return SDH_ERR_NOT_INIT;
	if (count == 0u || count > SDH_MAX_CHUNK_SECTORS)
		return SDH_ERR_BAD_ARG;
	/* Overflow-safe OOB check: rejects lba >= cap, count > cap - lba, and wrap-around */
	if (lba >= g_capacity || (uint64_t)count > (g_capacity - lba))
		return SDH_ERR_OOB;
	if (g_is_sdhc) {
		if (lba > 0xFFFFFFFFULL)
			return SDH_ERR_OOB;
	} else {
		if (lba > (0xFFFFFFFFULL >> 9))
			return SDH_ERR_OOB;
	}
	return SDH_OK;
}

static uint32_t sd_read_sectors(uint64_t lba, uint32_t count, uint32_t *dst, uint32_t *detail_out)
{
	uint32_t chk = check_bounds(lba, count);
	if (chk != SDH_OK) {
		*detail_out = 0u;
		return chk;
	}

	mmio_w32(SDIO_CTRL, sdio_ctrl_base() | CTRL_RX_FIFO_CLR);
	mmio_w32(SDIO_BLKSIZE, SDH_SECTOR_BYTES);
	mmio_w32(SDIO_BLKCNT, count);

	uint32_t arg = g_is_sdhc ? (uint32_t)lba : (uint32_t)(lba << 9);
	uint32_t idx = (count == 1u) ? 17u : 18u;
	mmio_w32(SDIO_ARG, arg);
	mmio_w32(SDIO_CMD, idx | CMD_RESP_48 | CMD_CHECK_CRC | CMD_DATA_EN | CMD_START);

	uint32_t total_words = count << 7; /* count * 128 words */
	uint32_t got = 0u;
	uint32_t st = 0u;
	while (got < total_words) {
		st = mmio_r32(SDIO_STATUS);
		uint32_t avail = (st >> 24) & 0xFFu;
		while (avail > 0u && got < total_words) {
			dst[got++] = mmio_r32(SDIO_DATA);
			avail--;
		}
		if ((st & (ST_CMD_ERR_MASK | ST_DAT_ERR_MASK)) != 0u)
			break;
		if ((st & ST_DAT_BUSY) == 0u && (st & ST_DAT_DONE) != 0u && avail == 0u)
			break;
	}

	uint32_t err = 0u;
	if ((st & (ST_CMD_ERR_MASK | ST_DAT_ERR_MASK)) != 0u || got != total_words) {
		/* Abort active multi-block RX immediately so RX FIFO full cannot freeze sd_clk */
		err = (1u << 24) | (st & 0xFFFFu);
		sdio_sw_reset();
		mmio_w32(SDIO_CLKDIV, SDIO_CLKDIV_RUN);
		mmio_w32(SDIO_CTRL, sdio_ctrl_base());
	} else {
		do {
			st = mmio_r32(SDIO_STATUS);
		} while ((st & (ST_CMD_BUSY | ST_DAT_BUSY)) != 0u);

		uint32_t r1 = mmio_r32(SDIO_RESP0);
		if ((st & (ST_CMD_ERR_MASK | ST_DAT_ERR_MASK)) != 0u)
			err = (1u << 24) | (st & 0xFFFFu);
		else if ((r1 & R1_ERR_MASK) != 0u)
			err = (2u << 24) | (r1 & 0xFFFFu);
	}

	if (count > 1u) {
		uint32_t st12 = 0u;
		if (sdio_send_cmd(12u, 0u, CMD_RESP_48 | CMD_CHECK_CRC | CMD_CHECK_BUSY, &st12) != 0) {
			if (err == 0u)
				err = (3u << 24) | (st12 & 0xFFFFu);
		}
	}

	if (err != 0u) {
		*detail_out = err;
		return SDH_ERR_SD_IO;
	}
	*detail_out = 0u;
	return SDH_OK;
}

static int sd_wait_card_ready(uint32_t *detail_out)
{
	uint32_t tries;
	for (tries = 0; tries < 50000u; tries++) {
		uint32_t st = 0u;
		if (sdio_send_cmd(13u, g_rca << 16, CMD_RESP_48 | CMD_CHECK_CRC, &st) != 0) {
			*detail_out = (4u << 24) | (st & 0xFFFFu);
			return -1;
		}
		uint32_t r1 = mmio_r32(SDIO_RESP0);
		if ((r1 & R1_ERR_MASK) != 0u) {
			*detail_out = (5u << 24) | (r1 & 0xFFFFu);
			return -1;
		}
		uint32_t state = (r1 >> 9) & 0xFu;
		if (state == 4u && (r1 & (1u << 8)) != 0u)
			return 0;
	}
	*detail_out = (6u << 24) | 0xFFFFu;
	return -1;
}

static inline uint32_t bmap_is_nonzero(const uint8_t *bmap, uint32_t sec_idx)
{
	return (uint32_t)((bmap[sec_idx >> 3] >> (sec_idx & 7u)) & 1u);
}

static uint32_t sd_write_and_verify(uint64_t lba, uint32_t count,
                                    const uint32_t *packed_src, const uint8_t *bmap,
                                    uint32_t use_bmap,
                                    uint64_t *mismatch_lba_out,
                                    uint32_t *mismatch_off_out,
                                    uint32_t *mismatch_val_out,
                                    uint32_t *detail_out)
{
	uint32_t chk = check_bounds(lba, count);
	if (chk != SDH_OK) {
		*detail_out = 0u;
		return chk;
	}

	/* 1) Write phase: CMD24 (single) or CMD25 (multi) */
	mmio_w32(SDIO_CTRL, sdio_ctrl_base() | CTRL_TX_FIFO_CLR | CTRL_RX_FIFO_CLR);
	mmio_w32(SDIO_BLKSIZE, SDH_SECTOR_BYTES);
	mmio_w32(SDIO_BLKCNT, count);

	uint32_t arg = g_is_sdhc ? (uint32_t)lba : (uint32_t)(lba << 9);
	uint32_t idx = (count == 1u) ? 24u : 25u;
	mmio_w32(SDIO_ARG, arg);
	mmio_w32(SDIO_CMD, idx | CMD_RESP_48 | CMD_CHECK_CRC | CMD_DATA_EN | CMD_DATA_WRITE | CMD_START);

	/* Wait for error-free CMD_DONE before pushing TX data */
	uint32_t st;
	do {
		st = mmio_r32(SDIO_STATUS);
	} while ((st & ST_CMD_DONE) == 0u);

	uint32_t r1 = mmio_r32(SDIO_RESP0);
	if ((st & ST_CMD_ERR_MASK) != 0u || (r1 & R1_ERR_MASK) != 0u) {
		sdio_sw_reset();
		mmio_w32(SDIO_CLKDIV, SDIO_CLKDIV_RUN);
		mmio_w32(SDIO_CTRL, sdio_ctrl_base());
		*detail_out = (1u << 24) | ((st & ST_CMD_ERR_MASK) ? (st & 0xFFFFu) : (r1 & 0xFFFFu));
		return SDH_ERR_SD_IO;
	}

	uint32_t src_sec = 0u;
	uint32_t sec_i;
	uint32_t wr_err = 0u;
	for (sec_i = 0u; sec_i < count && wr_err == 0u; sec_i++) {
		uint32_t is_nz = use_bmap ? bmap_is_nonzero(bmap, sec_i) : 1u;
		const uint32_t *sec_ptr = is_nz ? (packed_src + (src_sec << 7)) : (const uint32_t *)0;
		if (is_nz)
			src_sec++;

		uint32_t w = 0u;
		while (w < 128u) {
			st = mmio_r32(SDIO_STATUS);
			if ((st & ST_DAT_ERR_MASK) != 0u) {
				wr_err = (2u << 24) | (st & 0xFFFFu);
				break;
			}
			uint32_t lvl = (st >> 16) & 0xFFu;
			uint32_t space = (lvl < 128u) ? (128u - lvl) : 0u;
			while (space > 0u && w < 128u) {
				mmio_w32(SDIO_DATA, is_nz ? sec_ptr[w] : 0u);
				w++;
				space--;
			}
		}
	}

	do {
		st = mmio_r32(SDIO_STATUS);
	} while ((st & (ST_CMD_BUSY | ST_DAT_BUSY)) != 0u);

	if (wr_err == 0u && (st & (ST_CMD_ERR_MASK | ST_DAT_ERR_MASK)) != 0u)
		wr_err = (2u << 24) | (st & 0xFFFFu);

	if (count > 1u) {
		uint32_t st12 = 0u;
		if (sdio_send_cmd(12u, 0u, CMD_RESP_48 | CMD_CHECK_CRC | CMD_CHECK_BUSY, &st12) != 0) {
			if (wr_err == 0u)
				wr_err = (3u << 24) | (st12 & 0xFFFFu);
		}
	}
	if (wr_err != 0u) {
		*detail_out = wr_err;
		return SDH_ERR_SD_IO;
	}
	if (sd_wait_card_ready(detail_out) != 0)
		return SDH_ERR_SD_IO;

	/* 2) Readback & compare EVERY written block against expected data/zeros */
	mmio_w32(SDIO_CTRL, sdio_ctrl_base() | CTRL_RX_FIFO_CLR);
	mmio_w32(SDIO_BLKSIZE, SDH_SECTOR_BYTES);
	mmio_w32(SDIO_BLKCNT, count);

	uint32_t rd_idx = (count == 1u) ? 17u : 18u;
	mmio_w32(SDIO_ARG, arg);
	mmio_w32(SDIO_CMD, rd_idx | CMD_RESP_48 | CMD_CHECK_CRC | CMD_DATA_EN | CMD_START);

	uint32_t found_mismatch = 0u;
	uint32_t rd_err = 0u;
	src_sec = 0u;
	for (sec_i = 0u; sec_i < count; sec_i++) {
		uint32_t is_nz = use_bmap ? bmap_is_nonzero(bmap, sec_i) : 1u;
		const uint32_t *sec_ptr = is_nz ? (packed_src + (src_sec << 7)) : (const uint32_t *)0;
		if (is_nz)
			src_sec++;

		uint32_t w = 0u;
		while (w < 128u) {
			st = mmio_r32(SDIO_STATUS);
			uint32_t avail = (st >> 24) & 0xFFu;
			while (avail > 0u && w < 128u) {
				uint32_t got_w = mmio_r32(SDIO_DATA);
				uint32_t exp_w = is_nz ? sec_ptr[w] : 0u;
				if (!found_mismatch && got_w != exp_w) {
					uint32_t b;
					for (b = 0u; b < 4u; b++) {
						uint32_t eb = (exp_w >> (b << 3)) & 0xFFu;
						uint32_t gb = (got_w >> (b << 3)) & 0xFFu;
						if (eb != gb) {
							found_mismatch = 1u;
							*mismatch_lba_out = lba + (uint64_t)sec_i;
							*mismatch_off_out = (w << 2) + b;
							*mismatch_val_out = (eb << 8) | gb;
							break;
						}
					}
				}
				w++;
				avail--;
			}
			if ((st & (ST_CMD_ERR_MASK | ST_DAT_ERR_MASK)) != 0u) {
				rd_err = (7u << 24) | (st & 0xFFFFu);
				break;
			}
			if ((st & ST_DAT_BUSY) == 0u && (st & ST_DAT_DONE) != 0u && avail == 0u)
				break;
		}
		if (rd_err != 0u || w != 128u) {
			if (rd_err == 0u)
				rd_err = (8u << 24) | (st & 0xFFFFu);
			break;
		}
	}

	if (rd_err != 0u) {
		/* Abort active multi-block readback immediately so RX FIFO full cannot freeze sd_clk */
		sdio_sw_reset();
		mmio_w32(SDIO_CLKDIV, SDIO_CLKDIV_RUN);
		mmio_w32(SDIO_CTRL, sdio_ctrl_base());
	} else {
		do {
			st = mmio_r32(SDIO_STATUS);
		} while ((st & (ST_CMD_BUSY | ST_DAT_BUSY)) != 0u);
		if ((st & (ST_CMD_ERR_MASK | ST_DAT_ERR_MASK)) != 0u)
			rd_err = (7u << 24) | (st & 0xFFFFu);
	}

	if (count > 1u) {
		uint32_t st12 = 0u;
		if (sdio_send_cmd(12u, 0u, CMD_RESP_48 | CMD_CHECK_CRC | CMD_CHECK_BUSY, &st12) != 0) {
			if (rd_err == 0u)
				rd_err = (9u << 24) | (st12 & 0xFFFFu);
		}
	}

	if (rd_err != 0u) {
		*detail_out = rd_err;
		return SDH_ERR_SD_IO;
	}
	if (found_mismatch) {
		*detail_out = 0u;
		return SDH_ERR_VERIFY;
	}
	*detail_out = 0u;
	return SDH_OK;
}

void sd_helper_main(void)
{
	volatile sdh_req_t  *req  = (volatile sdh_req_t  *)(uintptr_t)(SDH_CPU_DDR_BASE + SDH_DDR_REQ_OFF);
	volatile sdh_resp_t *resp = (volatile sdh_resp_t *)(uintptr_t)(SDH_CPU_DDR_BASE + SDH_DDR_RESP_OFF);

	/* Announce helper ready in response mailbox and flush to DDR */
	resp->magic    = SDH_READY_MAGIC;
	resp->ack_seq  = 0u;
	resp->status   = SDH_OK;
	resp->detail   = 0u;
	resp->capacity = 0ULL;
	resp->aux_lba  = 0ULL;
	resp->aux_off  = 0u;
	resp->aux_val  = 0u;
	resp->csd_ver  = 0u;
	resp->rca      = 0u;
	resp->crc32    = 0u;
	dcache_flush_range((uintptr_t)resp, sizeof(sdh_resp_t));

	uint32_t last_seq = 0u;
	for (;;) {
		/* Invalidate request cache line so we see fresh JTAG writes in DDR */
		dcache_inval_range((uintptr_t)req, sizeof(sdh_req_t));
		uint32_t seq = req->seq;
		if (seq == last_seq)
			continue;

		uint32_t cmd      = req->cmd;
		uint64_t lba      = req->lba;
		uint32_t count    = req->count;
		uint32_t flags    = req->flags;
		uint32_t data_off = req->data_off;
		uint32_t aux_off  = req->aux_off;
		uint32_t req_crc  = req->crc32;
		uint32_t status   = SDH_ERR_BAD_CMD;
		uint32_t detail   = 0u;
		uint64_t aux_lba  = 0ULL;
		uint32_t aux_b    = 0u;
		uint32_t aux_v    = 0u;
		uint32_t resp_crc = 0u;

		if (cmd == SDH_CMD_INIT) {
			status = sd_init_card(&detail);
			resp->capacity = g_capacity;
			resp->csd_ver  = g_csd_ver;
			resp->rca      = g_rca;
		} else if (cmd == SDH_CMD_READ) {
			/* Validate data_off within safe DDR buffer region */
			if ((data_off & (SDH_CACHE_LINE_BYTES - 1u)) != 0u ||
			    data_off < SDH_DDR_DATA_OFF ||
			    data_off >= 0x3F000000u) {
				status = SDH_ERR_BAD_ARG;
			} else {
				uint32_t *dst = (uint32_t *)(uintptr_t)(SDH_CPU_DDR_BASE + (uint64_t)data_off);
				status = sd_read_sectors(lba, count, dst, &detail);
				if (status == SDH_OK) {
					resp_crc = sdh_crc32_buf((const uint8_t *)dst, count << 9);
					/* Flush all dirty L1/L2 lines to DDR before JTAG reads buffer */
					dcache_flush_range((uintptr_t)dst, count << 9);
				}
			}
		} else if (cmd == SDH_CMD_WRITE_VERIFY) {
			uint32_t use_bmap = (flags & SDH_FLAG_USE_BITMAP) ? 1u : 0u;
			uint32_t chk = check_bounds(lba, count);
			if (chk != SDH_OK) {
				status = chk;
			} else if ((data_off & (SDH_CACHE_LINE_BYTES - 1u)) != 0u ||
			           data_off < SDH_DDR_DATA_OFF || data_off >= 0x3F000000u ||
			           (use_bmap && ((aux_off & (SDH_CACHE_LINE_BYTES - 1u)) != 0u ||
			                         aux_off < SDH_DDR_BMAP_OFF || aux_off >= 0x3F000000u))) {
				status = SDH_ERR_BAD_ARG;
			} else {
				const uint8_t *bmap = (const uint8_t *)(uintptr_t)(SDH_CPU_DDR_BASE + (uint64_t)aux_off);
				const uint32_t *src = (const uint32_t *)(uintptr_t)(SDH_CPU_DDR_BASE + (uint64_t)data_off);
				uint32_t nz_sectors = count;

				if (use_bmap) {
					/* Invalidate bitmap cache line so CPU reads fresh JTAG data */
					dcache_inval_range((uintptr_t)bmap, SDH_BMAP_BYTES);
					nz_sectors = 0u;
					uint32_t i;
					for (i = 0u; i < count; i++) {
						if (bmap_is_nonzero(bmap, i))
							nz_sectors++;
					}
				}
				if (nz_sectors > 0u) {
					/* Invalidate packed non-zero data lines before CPU reads DDR */
					dcache_inval_range((uintptr_t)src, nz_sectors << 9);
				}
				/* Verify end-to-end JTAG CRC32 over (lba, count, flags, bmap, packed) BEFORE writing SD */
				uint32_t calc_crc = sdh_crc32_write_req(lba, count, flags, bmap, use_bmap,
				                                        (const uint8_t *)src, nz_sectors);
				if (calc_crc != req_crc) {
					status = SDH_ERR_CRC;
					detail = calc_crc;
				} else {
					status = sd_write_and_verify(lba, count, src, bmap, use_bmap,
					                             &aux_lba, &aux_b, &aux_v, &detail);
				}
			}
		}

		resp->status  = status;
		resp->detail  = detail;
		resp->aux_lba = aux_lba;
		resp->aux_off = aux_b;
		resp->aux_val = aux_v;
		resp->crc32   = resp_crc;
		/* Ensure all fields are written before publishing ack_seq */
		fence_all();
		resp->ack_seq = seq;
		dcache_flush_range((uintptr_t)resp, sizeof(sdh_resp_t));
		last_seq = seq;
	}
}
