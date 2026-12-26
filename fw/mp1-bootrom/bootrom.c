/*
 * Moonphaser SoC v1 BootROM (RV64I)
 * Copyright (C) 2026 Awe Morris
 * SPDX-License-Identifier: Zlib
 *
 * Boot sequence:
 *   1. Read CLK_FREQ_PERIPH (0x1001_001C; fallback 100 MHz), initialize UART0
 *      (0x1000_0000, 115200 8N1) & print banner.
 *   2. Read SoC SysRegs (0x1001_0000), verify SoC ID ("MPS1"), wait for DDR4 cal_done (bounded).
 *   3. Initialize 4-bit SDIO (0x1002_0000), up to 3 full retries from SW_RESET:
 *      160 init clocks (<= 400 kHz) -> CMD0 -> CMD8 -> CMD55/ACMD41 -> CMD2 ->
 *      CMD3 (RCA) -> CMD7 -> CMD55/ACMD6 (4-bit) -> switch to transfer clock (<= 17 MHz)
 *      & set 200 ms TIMEOUT.
 *   4. Search for a valid "MPBT" (0x5442504D) boot header (with retry on transient SD errors):
 *      - Read LBA 0; if magic == "MPBT" and {start_lba, num_sectors, load_addr, entry_addr}
 *        pass strict DDR4 [0x8000_0000 .. 0xC000_0000) validation, use it.
 *      - Otherwise read LBA 64 (behind a 128-entry GPT); if valid "MPBT", use it.
 *      - Otherwise halt with LED + 1-line UART error:
 *          0xE5 if LBA 0 had a refused "MPBT" header and LBA 64 is invalid,
 *          0xE7 otherwise.
 *   5. Stream num_sectors from start_lba into DDR4, execute fence + fence.i, and jump
 *      to entry_addr (a0 = hartid 0, a1 = 0).
 */

#include <stdint.h>

/* Memory Map Bases */
#define UART0_BASE          0x10000000UL
#define SYSREGS_BASE        0x10010000UL
#define SDIO_BASE           0x10020000UL
#define DDR4_BASE           0x80000000UL
#define DDR4_END            0xC0000000UL

/* UART0 (NS16550A, reg-shift = 2) */
#define UART_RBR_THR        (UART0_BASE + 0x00UL)
#define UART_IER            (UART0_BASE + 0x04UL)
#define UART_FCR            (UART0_BASE + 0x08UL)
#define UART_LCR            (UART0_BASE + 0x0CUL)
#define UART_LSR            (UART0_BASE + 0x14UL)
#define UART_LSR_THRE       (1U << 5)

/* SoC SysRegs */
#define SYS_SOC_ID          (SYSREGS_BASE + 0x00UL)
#define SYS_VERSION         (SYSREGS_BASE + 0x04UL)
#define SYS_STATUS          (SYSREGS_BASE + 0x08UL)
#define SYS_LED_CTRL        (SYSREGS_BASE + 0x0CUL)
#define SYS_CLK_FREQ_PERIPH (SYSREGS_BASE + 0x1CUL)
#define SYS_ST_DDR_CAL      (1U << 0)
#define EXPECTED_SOC_ID     0x4D505331U /* "MPS1" */
#define DDR4_CAL_MAX_POLLS  10000000U

/* Peripheral clock bounds & divider targets
 * UART 115200 baud error <= 3% for ALL periph_hz >= 30,412,800 Hz:
 *   div = (periph_hz + UART_BAUD_16X/2) / UART_BAUD_16X, UART_BAUD_16X = 1,843,200 Hz.
 *   At 30,412,799 Hz: div = 16, error = 921,599 / 29,491,200 = 3.125% (> 3%).
 *   At 30,412,800 Hz (= 16.5 * 1,843,200): div = 17, max error = 0.5 / 17 = 2.941% (<= 3%).
 *   Every periph_hz >= 30,412,800 Hz (up to PERIPH_CLK_MAX) has div >= 17 and error <= 2.941%. */
#define PERIPH_CLK_DEFAULT  100000000U
#define PERIPH_CLK_MIN      10000000U
#define PERIPH_CLK_MAX      1000000000U
#define UART_BAUD_16X       1843200U    /* 16 * 115200 bps */
#define SD_INIT_MAX_2X_HZ   800000U     /* 2 * 400 kHz init clock ceiling */
#define SD_XFER_MAX_2X_HZ   34000000U   /* 2 * 17 MHz transfer clock ceiling */

/* SDIO Controller (mp_sdio) */
#define SD_CTRL             (SDIO_BASE + 0x00UL)
#define SD_CLKDIV           (SDIO_BASE + 0x04UL)
#define SD_CMD              (SDIO_BASE + 0x08UL)
#define SD_ARG              (SDIO_BASE + 0x0CUL)
#define SD_BLKSIZE          (SDIO_BASE + 0x10UL)
#define SD_BLKCNT           (SDIO_BASE + 0x14UL)
#define SD_STATUS           (SDIO_BASE + 0x18UL)
#define SD_IRQ_STAT         (SDIO_BASE + 0x1CUL)
#define SD_RESP0            (SDIO_BASE + 0x24UL)
#define SD_DATA             (SDIO_BASE + 0x34UL)
#define SD_TIMEOUT          (SDIO_BASE + 0x38UL)

#define SD_CTRL_CLK_EN      (1U << 0)
#define SD_CTRL_BUS4        (1U << 1)
#define SD_CTRL_SW_RST      (1U << 2)
#define SD_CTRL_TX_CLR      (1U << 3)
#define SD_CTRL_RX_CLR      (1U << 4)
#define SD_CTRL_INIT_CLKS   (1U << 5)

#define SD_CMD_RESP_NONE    (0U << 6)
#define SD_CMD_RESP_48      (1U << 6)
#define SD_CMD_RESP_136     (2U << 6)
#define SD_CMD_CHK_CRC      (1U << 8)
#define SD_CMD_CHK_BUSY     (1U << 9)
#define SD_CMD_DATA_EN      (1U << 10)
#define SD_CMD_DATA_WR      (1U << 11)
#define SD_CMD_START        (1U << 15)

#define SD_ST_CMD_BUSY      (1U << 0)
#define SD_ST_DAT_BUSY      (1U << 1)
#define SD_ST_CMD_TIMEOUT   (1U << 5)
#define SD_ST_CMD_CRC_ERR   (1U << 6)
#define SD_ST_DAT_TIMEOUT   (1U << 7)
#define SD_ST_DAT_CRC_ERR   (1U << 8)
#define SD_ST_RX_EMPTY      (1U << 12)
#define SD_ST_INIT_BUSY     (1U << 14)

/* R1 card status error bits (SD Spec Table 4-42, bits 31..19 & 16) */
#define SD_R1_ERR_MASK      0xFDF90000U
#define SD_INIT_RETRIES     3U
#define SD_READ_RETRIES     3U

/* Boot header magic "MPBT" (little-endian) */
#define MPBT_MAGIC          0x5442504DU
#define MPBT_MAX_SECTORS    ((uint32_t)((DDR4_END - DDR4_BASE) >> 9))
#define MPBT_FALLBACK_LBA   64U

struct mpbt_header {
	uint32_t magic;
	uint32_t start_lba;
	uint32_t num_sectors;
	uint32_t load_addr_lo;
	uint32_t load_addr_hi;
	uint32_t entry_addr_lo;
	uint32_t entry_addr_hi;
};

static inline void mmio_write32(uint64_t addr, uint32_t val)
{
	*(volatile uint32_t *)addr = val;
}

static inline uint32_t mmio_read32(uint64_t addr)
{
	return *(volatile uint32_t *)addr;
}

/* ------------------------------------------------------------------------ */
/* Integer Division (RV64I, no M extension) & Clock Query                   */
/* ------------------------------------------------------------------------ */
static uint32_t udiv32(uint32_t num, uint32_t den)
{
	uint32_t q = 0U;
	uint64_t r = 0UL;
	int i;

	if (den == 0U)
		return 0U;
	for (i = 31; i >= 0; i--) {
		r = (r << 1) | (uint64_t)((num >> i) & 1U);
		if (r >= (uint64_t)den) {
			r -= (uint64_t)den;
			q |= (1U << i);
		}
	}
	return q;
}

static uint32_t read_periph_clk_hz(void)
{
	uint32_t hz = mmio_read32(SYS_CLK_FREQ_PERIPH);
	if (hz < PERIPH_CLK_MIN || hz > PERIPH_CLK_MAX)
		return PERIPH_CLK_DEFAULT;
	return hz;
}

/* ------------------------------------------------------------------------ */
/* UART0 Helpers                                                            */
/* ------------------------------------------------------------------------ */
static void uart_init(uint32_t periph_hz)
{
	uint32_t div = udiv32(periph_hz + (UART_BAUD_16X >> 1), UART_BAUD_16X);
	if (div == 0U)
		div = 1U;
	mmio_write32(UART_IER, 0x00U);
	mmio_write32(UART_LCR, 0x83U);              /* DLAB = 1, 8N1 */
	mmio_write32(UART_RBR_THR, div & 0xFFU);    /* DLL */
	mmio_write32(UART_IER, (div >> 8) & 0xFFU); /* DLM */
	mmio_write32(UART_LCR, 0x03U);              /* DLAB = 0, 8N1 */
	mmio_write32(UART_FCR, 0x07U);              /* Enable & clear TX/RX FIFOs */
}

static void uart_putc(char c)
{
	while ((mmio_read32(UART_LSR) & UART_LSR_THRE) == 0U)
		;
	mmio_write32(UART_RBR_THR, (uint32_t)(uint8_t)c);
}

static void uart_puts(const char *s)
{
	while (*s != '\0')
		uart_putc(*s++);
}

static void uart_puthex32(uint32_t v)
{
	static const char hex[] = "0123456789ABCDEF";
	int i;
	for (i = 28; i >= 0; i -= 4)
		uart_putc(hex[(v >> i) & 0xFU]);
}

static void boot_halt(uint32_t led_pat)
{
	mmio_write32(SYS_LED_CTRL, 0x100U | (led_pat & 0xFFU));
	for (;;)
		__asm__ volatile ("wfi");
}

void bootrom_trap(uint64_t mcause, uint64_t mepc)
{
	uart_puts("\r\n!TRAP mcause=0x");
	uart_puthex32((uint32_t)(mcause >> 32));
	uart_puthex32((uint32_t)mcause);
	uart_puts(" mepc=0x");
	uart_puthex32((uint32_t)(mepc >> 32));
	uart_puthex32((uint32_t)mepc);
	uart_puts("\r\n");
	boot_halt(0xE1U);
}

/* ------------------------------------------------------------------------ */
/* SDIO Helpers                                                             */
/* ------------------------------------------------------------------------ */
static int sd_cmd(uint32_t cmd_flags, uint32_t arg, uint32_t *resp0, int check_r1)
{
	uint32_t st;
	uint32_t r0;

	while ((mmio_read32(SD_STATUS) & (SD_ST_CMD_BUSY | SD_ST_DAT_BUSY)) != 0U)
		;

	mmio_write32(SD_IRQ_STAT, 0x7U);
	mmio_write32(SD_ARG, arg);
	mmio_write32(SD_CMD, cmd_flags | SD_CMD_START);

	do {
		st = mmio_read32(SD_STATUS);
	} while ((st & SD_ST_CMD_BUSY) != 0U);

	r0 = mmio_read32(SD_RESP0);
	if (resp0 != (uint32_t *)0)
		*resp0 = r0;

	if ((st & (SD_ST_CMD_TIMEOUT | SD_ST_CMD_CRC_ERR)) != 0U)
		return -1;
	if (((cmd_flags & SD_CMD_CHK_BUSY) != 0U) && ((st & SD_ST_DAT_TIMEOUT) != 0U))
		return -2;
	if (check_r1 && ((r0 & SD_R1_ERR_MASK) != 0U))
		return -3;
	return 0;
}

static int sd_read_sector_once(uint32_t lba, int is_sdhc, uint32_t *dst_words)
{
	uint32_t addr = is_sdhc ? lba : (lba << 9);
	uint32_t st;
	uint32_t i;

	mmio_write32(SD_CTRL, (mmio_read32(SD_CTRL) & 0x43U) | SD_CTRL_RX_CLR);
	mmio_write32(SD_BLKSIZE, 512U);
	mmio_write32(SD_BLKCNT, 1U);

	if (sd_cmd(17U | SD_CMD_RESP_48 | SD_CMD_CHK_CRC | SD_CMD_DATA_EN, addr, (uint32_t *)0, 1) != 0)
		return -1;

	/* Drain 128 x 32-bit words = 512 bytes */
	for (i = 0U; i < 128U; i++) {
		for (;;) {
			st = mmio_read32(SD_STATUS);
			if ((st & SD_ST_RX_EMPTY) == 0U)
				break;
			if ((st & (SD_ST_DAT_TIMEOUT | SD_ST_DAT_CRC_ERR)) != 0U)
				return -2;
		}
		dst_words[i] = mmio_read32(SD_DATA);
	}

	do {
		st = mmio_read32(SD_STATUS);
	} while ((st & SD_ST_DAT_BUSY) != 0U);

	if ((st & (SD_ST_DAT_TIMEOUT | SD_ST_DAT_CRC_ERR)) != 0U)
		return -3;
	return 0;
}

static int sd_read_sector(uint32_t lba, int is_sdhc, uint32_t *dst_words)
{
	uint32_t attempt;
	int rc = -1;

	for (attempt = 0U; attempt < SD_READ_RETRIES; attempt++) {
		rc = sd_read_sector_once(lba, is_sdhc, dst_words);
		if (rc == 0)
			return 0;
		/* Wait for card/controller idle and flush RX FIFO before retrying */
		while ((mmio_read32(SD_STATUS) & (SD_ST_CMD_BUSY | SD_ST_DAT_BUSY)) != 0U)
			;
		mmio_write32(SD_CTRL, (mmio_read32(SD_CTRL) & 0x43U) | SD_CTRL_RX_CLR);
	}
	return rc;
}

static int sd_init(int *out_sdhc, uint32_t periph_hz)
{
	uint32_t resp;
	uint32_t rca;
	uint32_t tries;
	uint32_t q_init = udiv32(periph_hz + (SD_INIT_MAX_2X_HZ - 1U), SD_INIT_MAX_2X_HZ);
	uint32_t init_div = (q_init > 0U) ? (q_init - 1U) : 0U;
	uint32_t q_xfer = udiv32(periph_hz + (SD_XFER_MAX_2X_HZ - 1U), SD_XFER_MAX_2X_HZ);
	uint32_t xfer_div = (q_xfer > 0U) ? (q_xfer - 1U) : 0U;
	/* 200 ms data/busy timeout at transfer SD clock (f_sd / 5) */
	uint32_t sd_timeout = udiv32(periph_hz, 10U * (xfer_div + 1U));

	/* Reset SDIO, wait for clean clock stop, set <= 400 kHz init clock */
	mmio_write32(SD_CTRL, SD_CTRL_SW_RST);
	while ((mmio_read32(SD_CTRL) & SD_CTRL_SW_RST) != 0U)
		;
	mmio_write32(SD_CLKDIV, init_div);
	mmio_write32(SD_TIMEOUT, sd_timeout);

	/* Send 160 init clocks (2 x 80) to flush any mid-transfer card response after warm reset */
	for (tries = 0U; tries < 2U; tries++) {
		mmio_write32(SD_CTRL, SD_CTRL_CLK_EN | SD_CTRL_INIT_CLKS);
		while ((mmio_read32(SD_STATUS) & SD_ST_INIT_BUSY) != 0U)
			;
	}

	/* CMD0: GO_IDLE_STATE */
	if (sd_cmd(0U | SD_CMD_RESP_NONE, 0U, (uint32_t *)0, 0) != 0)
		return -1;

	/* CMD8: SEND_IF_COND (VHS=2.7-3.6V, check pattern 0xAA) */
	if (sd_cmd(8U | SD_CMD_RESP_48 | SD_CMD_CHK_CRC, 0x000001AAU, &resp, 0) != 0)
		return -2;
	if ((resp & 0xFFFU) != 0x1AAU)
		return -3;

	/* ACMD41 loop: power-up and query HCS/CCS */
	resp = 0U;
	for (tries = 0U; tries < 2000U; tries++) {
		if (sd_cmd(55U | SD_CMD_RESP_48 | SD_CMD_CHK_CRC, 0U, (uint32_t *)0, 1) != 0)
			return -4;
		if (sd_cmd(41U | SD_CMD_RESP_48, 0x40300000U, &resp, 0) != 0)
			return -5;
		if ((resp & 0x80000000U) != 0U)
			break;
	}
	if ((resp & 0x80000000U) == 0U)
		return -6;
	*out_sdhc = ((resp & 0x40000000U) != 0U) ? 1 : 0;

	/* CMD2: ALL_SEND_CID (136-bit R2) */
	if (sd_cmd(2U | SD_CMD_RESP_136 | SD_CMD_CHK_CRC, 0U, (uint32_t *)0, 0) != 0)
		return -7;

	/* CMD3: SEND_RELATIVE_ADDR (R6) */
	if (sd_cmd(3U | SD_CMD_RESP_48 | SD_CMD_CHK_CRC, 0U, &resp, 0) != 0)
		return -8;
	rca = resp & 0xFFFF0000U;

	/* CMD7: SELECT_CARD (R1b) */
	if (sd_cmd(7U | SD_CMD_RESP_48 | SD_CMD_CHK_CRC | SD_CMD_CHK_BUSY, rca, (uint32_t *)0, 1) != 0)
		return -9;

	/* ACMD6: SET_BUS_WIDTH = 2 (4-bit mode) */
	if (sd_cmd(55U | SD_CMD_RESP_48 | SD_CMD_CHK_CRC, rca, (uint32_t *)0, 1) != 0)
		return -10;
	if (sd_cmd(6U | SD_CMD_RESP_48 | SD_CMD_CHK_CRC, 2U, (uint32_t *)0, 1) != 0)
		return -11;

	/* Switch host to 4-bit bus, transfer clock (<= 17 MHz), 200 ms TIMEOUT */
	mmio_write32(SD_CTRL, SD_CTRL_CLK_EN | SD_CTRL_BUS4);
	mmio_write32(SD_CLKDIV, xfer_div);
	mmio_write32(SD_TIMEOUT, sd_timeout);
	return 0;
}

static int validate_mpbt(uint32_t start_lba, uint32_t num_sectors,
                         uint64_t load_addr, uint64_t entry_addr)
{
	uint64_t load_bytes;
	uint64_t load_end;

	if (num_sectors == 0U || num_sectors > MPBT_MAX_SECTORS)
		return -1;
	if ((uint64_t)start_lba + (uint64_t)num_sectors > 0x100000000ULL)
		return -6;
	if ((load_addr & 3UL) != 0UL || (entry_addr & 3UL) != 0UL)
		return -2;
	if (load_addr < DDR4_BASE || load_addr >= DDR4_END)
		return -3;
	load_bytes = (uint64_t)num_sectors << 9;
	load_end = load_addr + load_bytes;
	if (load_end <= load_addr || load_end > DDR4_END)
		return -4;
	if (entry_addr < load_addr || entry_addr >= load_end)
		return -5;
	return 0;
}

/*
 * Inspect a 512-byte sector for an "MPBT" boot header.
 * Returns:
 *   1  : valid MPBT header (outputs populated)
 *   0  : no MPBT magic
 *  -1  : MPBT magic present, but header fields refused by validation
 */
static int try_parse_mpbt(const uint32_t *buf, uint32_t *out_start_lba,
                          uint32_t *out_num_sectors, uint64_t *out_load_addr,
                          uint64_t *out_entry_addr)
{
	const struct mpbt_header *hdr;
	uint32_t start_lba;
	uint32_t num_sectors;
	uint64_t load_addr;
	uint64_t entry_addr;

	if (buf[0] != MPBT_MAGIC)
		return 0;

	hdr         = (const struct mpbt_header *)buf;
	start_lba   = hdr->start_lba;
	num_sectors = hdr->num_sectors;
	load_addr   = ((uint64_t)hdr->load_addr_hi << 32) | (uint64_t)hdr->load_addr_lo;
	entry_addr  = ((uint64_t)hdr->entry_addr_hi << 32) | (uint64_t)hdr->entry_addr_lo;

	if (validate_mpbt(start_lba, num_sectors, load_addr, entry_addr) != 0)
		return -1;

	*out_start_lba   = start_lba;
	*out_num_sectors = num_sectors;
	*out_load_addr   = load_addr;
	*out_entry_addr  = entry_addr;
	return 1;
}

static uint32_t sector_buf[128];

void bootrom_main(void)
{
	uint32_t periph_hz;
	uint32_t soc_id;
	uint32_t start_lba = 0U;
	uint32_t num_sectors = 0U;
	uint64_t load_addr = 0UL;
	uint64_t entry_addr = 0UL;
	uint32_t hdr_lba = 0U;
	int is_sdhc = 1;
	int lba0_res;
	int lba64_res;
	int rc;
	uint32_t s;
	uint32_t polls;
	void (*entry_fn)(uint64_t, uint64_t);

	periph_hz = read_periph_clk_hz();
	uart_init(periph_hz);
	uart_puts("\r\nMoonphaser SoC v1 BootROM (XCKU5P / Sukuna RV64G + Lumiere GPU)\r\n");

	soc_id = mmio_read32(SYS_SOC_ID);
	uart_puts("SoC ID: 0x");
	uart_puthex32(soc_id);
	if (soc_id != EXPECTED_SOC_ID) {
		uart_puts(" (MISMATCH!)\r\n");
		boot_halt(0xE2U);
	}
	uart_puts("\r\nWaiting for DDR4 calibration...");

	for (polls = 0U; polls < DDR4_CAL_MAX_POLLS; polls++) {
		if ((mmio_read32(SYS_STATUS) & SYS_ST_DDR_CAL) != 0U)
			break;
	}
	if ((mmio_read32(SYS_STATUS) & SYS_ST_DDR_CAL) == 0U) {
		uart_puts(" TIMEOUT!\r\n");
		boot_halt(0xE3U);
	}
	uart_puts(" OK\r\n");

	uart_puts("Init SDIO 4-bit...");
	rc = -1;
	for (s = 0U; s < SD_INIT_RETRIES; s++) {
		rc = sd_init(&is_sdhc, periph_hz);
		if (rc == 0)
			break;
	}
	if (rc != 0) {
		uart_puts(" FAIL rc=0x");
		uart_puthex32((uint32_t)rc);
		uart_puts("\r\n");
		boot_halt(0xE4U);
	}
	uart_puts(is_sdhc ? " SDHC/SDXC OK\r\n" : " SDSC OK\r\n");

	/* Search for a valid "MPBT" boot header: LBA 0 first, then LBA 64 */
	rc = sd_read_sector(0U, is_sdhc, sector_buf);
	if (rc != 0) {
		uart_puts("SD LBA0 read failed!\r\n");
		boot_halt(0xE4U);
	}

	lba0_res = try_parse_mpbt(sector_buf, &start_lba, &num_sectors,
	                          &load_addr, &entry_addr);
	if (lba0_res == 1) {
		hdr_lba = 0U;
	} else {
		rc = sd_read_sector(MPBT_FALLBACK_LBA, is_sdhc, sector_buf);
		if (rc != 0) {
			uart_puts("SD LBA64 read failed!\r\n");
			boot_halt(0xE4U);
		}
		lba64_res = try_parse_mpbt(sector_buf, &start_lba, &num_sectors,
		                           &load_addr, &entry_addr);
		if (lba64_res == 1) {
			hdr_lba = MPBT_FALLBACK_LBA;
		} else if (lba0_res < 0) {
			uart_puts("ERR 0xE5: Invalid MPBT header at LBA 0 and no valid MPBT at LBA 64!\r\n");
			boot_halt(0xE5U);
		} else {
			uart_puts("ERR 0xE7: No valid MPBT header at LBA 0 or LBA 64!\r\n");
			boot_halt(0xE7U);
		}
	}

	uart_puts(hdr_lba == 0U ? "MPBT header found at LBA 0: LBA=0x"
	                        : "MPBT header found at LBA 64: LBA=0x");
	uart_puthex32(start_lba);
	uart_puts(" sectors=0x");
	uart_puthex32(num_sectors);
	uart_puts("\r\n");

	/* Stream sectors into DDR4 */
	for (s = 0U; s < num_sectors; s++) {
		uint32_t *dst = (uint32_t *)(load_addr + ((uint64_t)s << 9));
		rc = sd_read_sector(start_lba + s, is_sdhc, dst);
		if (rc != 0) {
			uart_puts("SD read error at sector 0x");
			uart_puthex32(start_lba + s);
			uart_puts("\r\n");
			boot_halt(0xE6U);
		}
	}

	uart_puts("Booting 0x");
	uart_puthex32((uint32_t)entry_addr);
	uart_puts("...\r\n");

	/* Ensure all DDR4 writes complete and flush instruction cache */
	__asm__ volatile ("fence rw, rw\n\t"
	                  "fence.i\n\t" ::: "memory");

	entry_fn = (void (*)(uint64_t, uint64_t))entry_addr;
	entry_fn(0UL, 0UL);
}
