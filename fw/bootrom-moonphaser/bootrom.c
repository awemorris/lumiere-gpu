/*
 * Moonphaser SoC v1 BootROM (RV64I)
 * Copyright (C) 2026 Awe Morris
 * SPDX-License-Identifier: Zlib
 *
 * Boot sequence:
 *   1. Initialize UART0 (0x1000_0000, 115200 8N1) & print banner.
 *   2. Read SoC SysRegs (0x1001_0000), check SoC ID ("MPS1"), wait for DDR4 cal_done.
 *   3. Initialize 4-bit SDIO (0x1002_0000):
 *      80 init clocks (400 kHz) -> CMD0 -> CMD8 -> CMD55/ACMD41 -> CMD2 ->
 *      CMD3 (RCA) -> CMD7 -> CMD55/ACMD6 (4-bit) -> switch to 25 MHz.
 *   4. Read LBA 0 into OCM buffer:
 *      - If header magic == "MPBT" (0x5442504D), use {start_lba, num_sectors, load_addr, entry_addr}.
 *      - Otherwise default to loading LBA 1..128 (64 KiB) to 0x8000_0000.
 *   5. Execute fence + fence.i and jump to entry_addr (a0 = hartid 0, a1 = 0).
 */

#include <stdint.h>

/* Memory Map Bases */
#define UART0_BASE      0x10000000UL
#define SYSREGS_BASE    0x10010000UL
#define SDIO_BASE       0x10020000UL
#define DDR4_BASE       0x80000000UL

/* UART0 (NS16550A, reg-shift = 2) */
#define UART_RBR_THR    (UART0_BASE + 0x00UL)
#define UART_IER        (UART0_BASE + 0x04UL)
#define UART_FCR        (UART0_BASE + 0x08UL)
#define UART_LCR        (UART0_BASE + 0x0CUL)
#define UART_LSR        (UART0_BASE + 0x14UL)
#define UART_LSR_THRE   (1U << 5)

/* SoC SysRegs */
#define SYS_SOC_ID      (SYSREGS_BASE + 0x00UL)
#define SYS_VERSION     (SYSREGS_BASE + 0x04UL)
#define SYS_STATUS      (SYSREGS_BASE + 0x08UL)
#define SYS_LED_CTRL    (SYSREGS_BASE + 0x0CUL)
#define SYS_ST_DDR_CAL  (1U << 0)

/* SDIO Controller (mp_sdio) */
#define SD_CTRL         (SDIO_BASE + 0x00UL)
#define SD_CLKDIV       (SDIO_BASE + 0x04UL)
#define SD_CMD          (SDIO_BASE + 0x08UL)
#define SD_ARG          (SDIO_BASE + 0x0CUL)
#define SD_BLKSIZE      (SDIO_BASE + 0x10UL)
#define SD_BLKCNT       (SDIO_BASE + 0x14UL)
#define SD_STATUS       (SDIO_BASE + 0x18UL)
#define SD_IRQ_STAT     (SDIO_BASE + 0x1CUL)
#define SD_RESP0        (SDIO_BASE + 0x24UL)
#define SD_DATA         (SDIO_BASE + 0x34UL)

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

/* Boot header magic "MPBT" (little-endian) */
#define MPBT_MAGIC          0x5442504DU
#define DEFAULT_START_LBA   1U
#define DEFAULT_NUM_SECTORS 128U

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
/* UART0 Helpers                                                            */
/* ------------------------------------------------------------------------ */
static void uart_init(void)
{
	mmio_write32(UART_IER, 0x00U);
	mmio_write32(UART_LCR, 0x83U); /* DLAB = 1, 8N1 */
	mmio_write32(UART_RBR_THR, 54U); /* DLL = 54 -> 115740 bps @ 100 MHz */
	mmio_write32(UART_IER, 0U);      /* DLM = 0 */
	mmio_write32(UART_LCR, 0x03U);   /* DLAB = 0, 8N1 */
	mmio_write32(UART_FCR, 0x07U);   /* Enable & clear TX/RX FIFOs */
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

/* ------------------------------------------------------------------------ */
/* SDIO Helpers                                                             */
/* ------------------------------------------------------------------------ */
static int sd_cmd(uint32_t cmd_flags, uint32_t arg, uint32_t *resp0)
{
	uint32_t st;

	while ((mmio_read32(SD_STATUS) & (SD_ST_CMD_BUSY | SD_ST_DAT_BUSY)) != 0U)
		;

	mmio_write32(SD_IRQ_STAT, 0x7U);
	mmio_write32(SD_ARG, arg);
	mmio_write32(SD_CMD, cmd_flags | SD_CMD_START);

	do {
		st = mmio_read32(SD_STATUS);
	} while ((st & SD_ST_CMD_BUSY) != 0U);

	if (resp0 != (uint32_t *)0)
		*resp0 = mmio_read32(SD_RESP0);

	if ((st & (SD_ST_CMD_TIMEOUT | SD_ST_CMD_CRC_ERR)) != 0U)
		return -1;
	return 0;
}

static int sd_read_sector(uint32_t lba, int is_sdhc, uint32_t *dst_words)
{
	uint32_t addr = is_sdhc ? lba : (lba << 9);
	uint32_t st;
	uint32_t i;

	mmio_write32(SD_CTRL, (mmio_read32(SD_CTRL) & 0x3U) | SD_CTRL_RX_CLR);
	mmio_write32(SD_BLKSIZE, 512U);
	mmio_write32(SD_BLKCNT, 1U);

	if (sd_cmd(17U | SD_CMD_RESP_48 | SD_CMD_CHK_CRC | SD_CMD_DATA_EN, addr, (uint32_t *)0) != 0)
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

static int sd_init(int *out_sdhc)
{
	uint32_t resp;
	uint32_t rca;
	uint32_t tries;

	/* Reset SDIO, set 400 kHz init clock (100 MHz / (2 * 125)), send 80 clocks */
	mmio_write32(SD_CTRL, SD_CTRL_SW_RST);
	mmio_write32(SD_CLKDIV, 124U);
	mmio_write32(SD_CTRL, SD_CTRL_CLK_EN | SD_CTRL_INIT_CLKS);
	while ((mmio_read32(SD_STATUS) & SD_ST_INIT_BUSY) != 0U)
		;

	/* CMD0: GO_IDLE_STATE */
	if (sd_cmd(0U | SD_CMD_RESP_NONE, 0U, (uint32_t *)0) != 0)
		return -1;

	/* CMD8: SEND_IF_COND (VHS=2.7-3.6V, check pattern 0xAA) */
	if (sd_cmd(8U | SD_CMD_RESP_48 | SD_CMD_CHK_CRC, 0x000001AAU, &resp) != 0)
		return -2;
	if ((resp & 0xFFFU) != 0x1AAU)
		return -3;

	/* ACMD41 loop: power-up and query HCS/CCS */
	resp = 0U;
	for (tries = 0U; tries < 2000U; tries++) {
		if (sd_cmd(55U | SD_CMD_RESP_48 | SD_CMD_CHK_CRC, 0U, (uint32_t *)0) != 0)
			return -4;
		if (sd_cmd(41U | SD_CMD_RESP_48, 0x40300000U, &resp) != 0)
			return -5;
		if ((resp & 0x80000000U) != 0U)
			break;
	}
	if ((resp & 0x80000000U) == 0U)
		return -6;
	*out_sdhc = ((resp & 0x40000000U) != 0U) ? 1 : 0;

	/* CMD2: ALL_SEND_CID (136-bit R2) */
	if (sd_cmd(2U | SD_CMD_RESP_136 | SD_CMD_CHK_CRC, 0U, (uint32_t *)0) != 0)
		return -7;

	/* CMD3: SEND_RELATIVE_ADDR (R6) */
	if (sd_cmd(3U | SD_CMD_RESP_48 | SD_CMD_CHK_CRC, 0U, &resp) != 0)
		return -8;
	rca = resp & 0xFFFF0000U;

	/* CMD7: SELECT_CARD (R1b) */
	if (sd_cmd(7U | SD_CMD_RESP_48 | SD_CMD_CHK_CRC | SD_CMD_CHK_BUSY, rca, (uint32_t *)0) != 0)
		return -9;

	/* ACMD6: SET_BUS_WIDTH = 2 (4-bit mode) */
	if (sd_cmd(55U | SD_CMD_RESP_48 | SD_CMD_CHK_CRC, rca, (uint32_t *)0) != 0)
		return -10;
	if (sd_cmd(6U | SD_CMD_RESP_48 | SD_CMD_CHK_CRC, 2U, (uint32_t *)0) != 0)
		return -11;

	/* Switch host to 4-bit bus and 25 MHz Default Speed (CLKDIV = 1) */
	mmio_write32(SD_CTRL, SD_CTRL_CLK_EN | SD_CTRL_BUS4);
	mmio_write32(SD_CLKDIV, 1U);
	return 0;
}

static uint32_t sector0_buf[128];

void bootrom_main(void)
{
	uint32_t soc_id;
	uint32_t start_lba;
	uint32_t num_sectors;
	uint64_t load_addr;
	uint64_t entry_addr;
	int is_sdhc = 1;
	int rc;
	uint32_t s;
	void (*entry_fn)(uint64_t, uint64_t);

	uart_init();
	uart_puts("\r\nMoonphaser SoC v1 BootROM (XCKU5P / Sukuna RV64G + Lumiere GPU)\r\n");

	soc_id = mmio_read32(SYS_SOC_ID);
	uart_puts("SoC ID: 0x");
	uart_puthex32(soc_id);
	uart_puts("\r\nWaiting for DDR4 calibration...");

	while ((mmio_read32(SYS_STATUS) & SYS_ST_DDR_CAL) == 0U)
		;
	uart_puts(" OK\r\n");

	uart_puts("Init SDIO 4-bit...");
	rc = sd_init(&is_sdhc);
	if (rc != 0) {
		uart_puts(" FAIL rc=0x");
		uart_puthex32((uint32_t)rc);
		uart_puts("\r\n");
		mmio_write32(SYS_LED_CTRL, 0x1AAU); /* Software error pattern */
		for (;;)
			__asm__ volatile ("wfi");
	}
	uart_puts(is_sdhc ? " SDHC/SDXC OK\r\n" : " SDSC OK\r\n");

	/* Read LBA 0 and check for "MPBT" boot header */
	rc = sd_read_sector(0U, is_sdhc, sector0_buf);
	if (rc != 0) {
		uart_puts("SD LBA0 read failed!\r\n");
		for (;;)
			__asm__ volatile ("wfi");
	}

	if (sector0_buf[0] == MPBT_MAGIC) {
		const struct mpbt_header *hdr = (const struct mpbt_header *)sector0_buf;
		start_lba   = hdr->start_lba;
		num_sectors = hdr->num_sectors;
		load_addr   = ((uint64_t)hdr->load_addr_hi << 32) | (uint64_t)hdr->load_addr_lo;
		entry_addr  = ((uint64_t)hdr->entry_addr_hi << 32) | (uint64_t)hdr->entry_addr_lo;
		uart_puts("MPBT header found: LBA=0x");
		uart_puthex32(start_lba);
		uart_puts(" sectors=0x");
		uart_puthex32(num_sectors);
		uart_puts("\r\n");
	} else {
		start_lba   = DEFAULT_START_LBA;
		num_sectors = DEFAULT_NUM_SECTORS;
		load_addr   = DDR4_BASE;
		entry_addr  = DDR4_BASE;
		uart_puts("No MPBT header; loading default LBA 1..128 (64 KiB) to 0x80000000\r\n");
	}

	/* Stream sectors into DDR4 */
	for (s = 0U; s < num_sectors; s++) {
		uint32_t *dst = (uint32_t *)(load_addr + ((uint64_t)s << 9));
		rc = sd_read_sector(start_lba + s, is_sdhc, dst);
		if (rc != 0) {
			uart_puts("SD read error at sector 0x");
			uart_puthex32(start_lba + s);
			uart_puts("\r\n");
			for (;;)
				__asm__ volatile ("wfi");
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
