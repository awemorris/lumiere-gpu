/*
 * Moonphaser SoC v1 — Host JTAG Debug / DDR4 Loader / UART Bridge Tool
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 *
 * Talks directly to Digilent FT232H (VID 0x0403, PID 0x6014) via libusb-1.0
 * MPSSE bulk transfers, targeting UltraScale+ BSCANE2 USER3 (6-bit IR 0x22).
 *
 * Build: gcc -O2 -Wall -Wextra -Werror -o mp1-jtag mp1-jtag.c -lusb-1.0
 */

#include <errno.h>
#include <libusb-1.0/libusb.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define FTDI_VID            0x0403
#define FTDI_PID_232H       0x6014
#define FTDI_EP_IN          0x81
#define FTDI_EP_OUT         0x02
#define FTDI_USB_TIMEOUT_MS 5000

/* UltraScale+ 6-bit JTAG IR for BSCANE2 JTAG_CHAIN=3 (USER3) */
#define XILINX_IR_LEN       6
#define XILINX_IR_USER3     0x22

/* mp_jtag_debug opcodes & flags */
#define CMD_NOP             0x00
#define CMD_SET_ADDR        0x01
#define CMD_SET_CTRL        0x02
#define CMD_WRITE32         0x03
#define CMD_READ32          0x04
#define CMD_GET_DATA        0x05
#define CMD_UART_POP4       0x06
#define CMD_UART_RX_PUSH    0x07
#define CMD_UART_STAT       0x08
#define CMD_STREAM_WR_ARM   0x10
#define CMD_STREAM_RD_ARM   0x11

#define FLAG_BUSY           (1u << 0)
#define FLAG_DDR_CAL        (1u << 1)
#define FLAG_CPU_HOLD       (1u << 2)
#define FLAG_UART_NE        (1u << 3)
#define FLAG_STREAM_ERR     (1u << 4)
#define FLAG_AXI_ERR        (1u << 5)
#define FLAG_UART_OVF       (1u << 6)
#define FLAG_SIG            (1u << 7)

#define MAGIC_ID            0x4D504A31u /* "MPJ1" */

/* 32 KiB per streaming DR chunk (1024 x 256-bit words; fits in single 64 KiB MPSSE op) */
#define STREAM_CHUNK_BYTES  32768u

typedef struct {
	libusb_context       *ctx;
	libusb_device_handle *dev;
	uint32_t              tck_hz;
} jtag_ctx_t;

static double now_sec(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

static int ftdi_ctrl(jtag_ctx_t *j, uint8_t req, uint16_t val, uint16_t idx)
{
	int rc = libusb_control_transfer(j->dev,
		LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_DEVICE | LIBUSB_ENDPOINT_OUT,
		req, val, idx, NULL, 0, FTDI_USB_TIMEOUT_MS);
	if (rc < 0) {
		fprintf(stderr, "FTDI ctrl req 0x%02x failed: %s\n", req, libusb_error_name(rc));
		return -1;
	}
	return 0;
}

static int ftdi_write_all(jtag_ctx_t *j, const uint8_t *buf, size_t len)
{
	size_t off = 0;
	while (off < len) {
		int xfer = 0;
		int chunk = (len - off > 65536u) ? 65536 : (int)(len - off);
		int rc = libusb_bulk_transfer(j->dev, FTDI_EP_OUT,
			(unsigned char *)(buf + off), chunk, &xfer, FTDI_USB_TIMEOUT_MS);
		if (rc < 0) {
			fprintf(stderr, "FTDI bulk write failed: %s\n", libusb_error_name(rc));
			return -1;
		}
		off += (size_t)xfer;
	}
	return 0;
}

/* FTDI IN packets start with a 2-byte modem status header per 512-byte HS USB packet */
static int ftdi_read_exact(jtag_ctx_t *j, uint8_t *out, size_t len)
{
	uint8_t raw[16384];
	size_t got = 0;
	while (got < len) {
		int xfer = 0;
		int rc = libusb_bulk_transfer(j->dev, FTDI_EP_IN, raw, (int)sizeof(raw),
			&xfer, FTDI_USB_TIMEOUT_MS);
		if (rc < 0) {
			fprintf(stderr, "FTDI bulk read failed: %s\n", libusb_error_name(rc));
			return -1;
		}
		for (int p = 0; p < xfer; p += 512) {
			int pkt_len = (xfer - p < 512) ? (xfer - p) : 512;
			if (pkt_len <= 2)
				continue;
			size_t payload = (size_t)(pkt_len - 2);
			if (got + payload > len)
				payload = len - got;
			memcpy(out + got, raw + p + 2, payload);
			got += payload;
		}
	}
	return 0;
}

static int jtag_open(jtag_ctx_t *j, const char *serial, uint32_t tck_hz)
{
	memset(j, 0, sizeof(*j));
	j->tck_hz = tck_hz;

	if (libusb_init(&j->ctx) < 0) {
		fprintf(stderr, "libusb_init failed\n");
		return -1;
	}

	libusb_device **devs = NULL;
	ssize_t n = libusb_get_device_list(j->ctx, &devs);
	if (n < 0) {
		fprintf(stderr, "libusb_get_device_list failed\n");
		return -1;
	}

	libusb_device *matched_dev = NULL;
	int match_count = 0;
	char found_serials[16][128];

	for (ssize_t i = 0; i < n; i++) {
		struct libusb_device_descriptor desc;
		if (libusb_get_device_descriptor(devs[i], &desc) != 0)
			continue;
		if (desc.idVendor != FTDI_VID || desc.idProduct != FTDI_PID_232H)
			continue;

		libusb_device_handle *h = NULL;
		if (libusb_open(devs[i], &h) != 0)
			continue;

		unsigned char sbuf[128];
		sbuf[0] = '\0';
		if (desc.iSerialNumber != 0) {
			int slen = libusb_get_string_descriptor_ascii(h, desc.iSerialNumber, sbuf, sizeof(sbuf) - 1);
			if (slen > 0)
				sbuf[slen] = '\0';
			else
				sbuf[0] = '\0';
		}

		if (serial && serial[0] != '\0') {
			if (strcmp((const char *)sbuf, serial) == 0) {
				j->dev = h;
				break;
			}
			libusb_close(h);
		} else {
			if (match_count < 16) {
				snprintf(found_serials[match_count], sizeof(found_serials[match_count]),
					"%s", (sbuf[0] != '\0') ? (const char *)sbuf : "<unknown>");
			}
			match_count++;
			if (match_count == 1) {
				matched_dev = devs[i];
				j->dev = h;
			} else {
				libusb_close(h);
			}
		}
	}

	if (!serial || serial[0] == '\0') {
		if (match_count >= 2) {
			if (j->dev) {
				libusb_close(j->dev);
				j->dev = NULL;
			}
			fprintf(stderr, "Multiple FT232H (%04x:%04x) devices found; specify -s <serial>:\n",
				FTDI_VID, FTDI_PID_232H);
			int shown = (match_count < 16) ? match_count : 16;
			for (int k = 0; k < shown; k++)
				fprintf(stderr, "  %s\n", found_serials[k]);
			libusb_free_device_list(devs, 1);
			return -1;
		}
		(void)matched_dev;
	}
	libusb_free_device_list(devs, 1);

	if (!j->dev) {
		fprintf(stderr, "Digilent FT232H (%04x:%04x%s%s) not found or permission denied\n",
			FTDI_VID, FTDI_PID_232H,
			(serial && serial[0] != '\0') ? " serial=" : "",
			(serial && serial[0] != '\0') ? serial : "");
		return -1;
	}

	if (libusb_kernel_driver_active(j->dev, 0) == 1)
		libusb_detach_kernel_driver(j->dev, 0);
	if (libusb_claim_interface(j->dev, 0) != 0) {
		fprintf(stderr, "Failed to claim USB interface 0\n");
		return -1;
	}

	/* Reset SIO, purge RX/TX, set latency 1 ms, enable MPSSE */
	if (ftdi_ctrl(j, 0x00, 0x0000, 1) < 0) return -1;
	if (ftdi_ctrl(j, 0x00, 0x0001, 1) < 0) return -1;
	if (ftdi_ctrl(j, 0x00, 0x0002, 1) < 0) return -1;
	if (ftdi_ctrl(j, 0x09, 0x0001, 1) < 0) return -1; /* latency 1 ms */
	if (ftdi_ctrl(j, 0x0B, 0x0000, 1) < 0) return -1; /* reset bitmode */
	if (ftdi_ctrl(j, 0x0B, 0x0200, 1) < 0) return -1; /* MPSSE mode */
	usleep(10000);

	if (tck_hz > 30000000u) tck_hz = 30000000u;
	if (tck_hz < 100000u)   tck_hz = 100000u;
	uint32_t div = (30000000u / tck_hz);
	if (div > 0) div -= 1u;
	if (div > 0xFFFFu) div = 0xFFFFu;

	/* Configure MPSSE: disable /5 (60 MHz base), disable adaptive & 3-phase,
	 * set TCK divisor, set Digilent FT232H JTAG GPIO layout (SMT2/HS2 compatible) */
	uint8_t init_seq[] = {
		0x8A, /* Disable clock divide-by-5 -> 60 MHz master clock */
		0x97, /* Turn off adaptive clocking */
		0x8D, /* Disable 3-phase data clocking */
		0x86, (uint8_t)(div & 0xFFu), (uint8_t)((div >> 8) & 0xFFu),
		0x80, 0xE8, 0xEB, /* ADBUS: TCK=0, TDI=0, TDO=in, TMS=1, OE=1 */
		0x82, 0x20, 0x3F, /* ACBUS: Digilent JTAG buffer enable */
		0x85              /* Disable loopback */
	};
	if (ftdi_write_all(j, init_seq, sizeof(init_seq)) < 0)
		return -1;

	return 0;
}

static void jtag_close(jtag_ctx_t *j)
{
	if (j->dev) {
		libusb_release_interface(j->dev, 0);
		libusb_close(j->dev);
		j->dev = NULL;
	}
	if (j->ctx) {
		libusb_exit(j->ctx);
		j->ctx = NULL;
	}
}

/* Navigate TAP to RTI and load 6-bit UltraScale+ IR = USER3 (0x22) */
static int jtag_select_user3(jtag_ctx_t *j)
{
	/* 1) 6x TMS=1 -> Test-Logic-Reset, then TMS=0 -> Run-Test/Idle
	 * 2) TMS = 1,1,0,0 -> Shift-IR
	 * 3) Shift 5 bits of IR (0x22 & 0x1F) with TDI, then last bit (bit 5 = 1) with TMS=1 -> Exit1-IR
	 * 4) TMS = 1,0 -> Update-IR -> Run-Test/Idle */
	uint8_t ir = XILINX_IR_USER3;
	uint8_t last_bit = (uint8_t)((ir >> (XILINX_IR_LEN - 1)) & 1u);
	uint8_t seq[] = {
		0x4B, 0x06, 0x3F,                         /* 7 clocks: 1,1,1,1,1,1,0 -> RTI */
		0x4B, 0x03, 0x03,                         /* 4 clocks: 1,1,0,0 -> Shift-IR */
		0x1B, (uint8_t)(XILINX_IR_LEN - 2), ir,   /* 5 bits LSB-first */
		0x4B, 0x00, (uint8_t)(0x01u | (last_bit << 7)), /* 1 bit + TMS=1 -> Exit1-IR */
		0x4B, 0x01, 0x01                          /* 2 clocks: 1,0 -> Update-IR -> RTI */
	};
	return ftdi_write_all(j, seq, sizeof(seq));
}

/* Execute 40-bit Command Mode DR scan (returns captured flags & status_data) */
static int jtag_cmd(jtag_ctx_t *j, uint8_t op, uint32_t arg, uint8_t *flags_out, uint32_t *data_out)
{
	uint8_t tx[5];
	tx[0] = op;
	tx[1] = (uint8_t)(arg & 0xFFu);
	tx[2] = (uint8_t)((arg >> 8) & 0xFFu);
	tx[3] = (uint8_t)((arg >> 16) & 0xFFu);
	tx[4] = (uint8_t)((arg >> 24) & 0xFFu);

	uint8_t last_bit = (uint8_t)((tx[4] >> 7) & 1u);
	uint8_t mpsse[] = {
		0x4B, 0x02, 0x01,                     /* 3 clocks: 1,0,0 -> Select-DR, Capture-DR, Shift-DR */
		0x39, 0x03, 0x00, tx[0], tx[1], tx[2], tx[3], /* Shift 4 bytes (32 bits) in+out */
		0x3B, 0x06, (uint8_t)(tx[4] & 0x7Fu), /* Shift 7 bits in+out */
		0x6B, 0x00, (uint8_t)(0x01u | (last_bit << 7)), /* Last bit + TMS=1 -> Exit1-DR */
		0x4B, 0x03, 0x01,                     /* 4 clocks: 1,0,0,0 -> Update-DR -> 3x RTI */
		0x87                                  /* Send Immediate */
	};
	if (ftdi_write_all(j, mpsse, sizeof(mpsse)) < 0)
		return -1;

	/* Read back: 4 bytes (from 0x39) + 1 byte (7 bits in [7:1] from 0x3B) + 1 byte (1 bit in [7] from 0x6B) */
	uint8_t rx[6];
	if (ftdi_read_exact(j, rx, sizeof(rx)) < 0)
		return -1;

	uint8_t b4 = (uint8_t)((rx[4] >> 1) | (rx[5] & 0x80u));
	if (flags_out) *flags_out = rx[0];
	if (data_out) {
		*data_out = (uint32_t)rx[1]
		          | ((uint32_t)rx[2] << 8)
		          | ((uint32_t)rx[3] << 16)
		          | ((uint32_t)b4 << 24);
	}
	return 0;
}

static int jtag_check_status(jtag_ctx_t *j, uint8_t *flags_out, uint32_t *magic_out)
{
	uint8_t fl = 0;
	uint32_t data = 0;
	/* First NOP selects MAGIC_ID; second NOP captures it cleanly */
	if (jtag_cmd(j, CMD_NOP, 0, &fl, &data) < 0) return -1;
	if (jtag_cmd(j, CMD_NOP, 0, &fl, &data) < 0) return -1;
	if (flags_out) *flags_out = fl;
	if (magic_out) *magic_out = data;
	return 0;
}

static int jtag_wait_idle_and_check(jtag_ctx_t *j, const char *ctx_name)
{
	uint8_t fl = 0;
	uint32_t magic = 0;
	for (int tries = 0; tries < 1000; tries++) {
		if (jtag_check_status(j, &fl, &magic) < 0)
			return -1;
		if ((fl & FLAG_SIG) == 0 || magic != MAGIC_ID) {
			fprintf(stderr, "ERROR [%s]: invalid JTAG link signature (flags=0x%02x magic=0x%08x)\n",
				ctx_name, fl, magic);
			return -1;
		}
		if (fl & FLAG_STREAM_ERR) {
			fprintf(stderr, "ERROR [%s]: STREAM OVERRUN/UNDERRUN detected (flags=0x%02x) — aborting!\n",
				ctx_name, fl);
			return -1;
		}
		if (fl & FLAG_AXI_ERR) {
			fprintf(stderr, "ERROR [%s]: AXI DDR4 error detected (flags=0x%02x) — aborting!\n",
				ctx_name, fl);
			return -1;
		}
		if ((fl & FLAG_BUSY) == 0)
			return 0;
		usleep(100);
	}
	fprintf(stderr, "ERROR [%s]: timed out waiting for JTAG bridge idle\n", ctx_name);
	return -1;
}

/* High-speed streaming write of len bytes (must be 32-byte aligned addr & multiple of 32 bytes) */
static int jtag_stream_write(jtag_ctx_t *j, uint32_t addr, const uint8_t *buf, size_t len)
{
	uint8_t *pkt = malloc(STREAM_CHUNK_BYTES + 64u);
	if (!pkt) {
		fprintf(stderr, "OOM\n");
		return -1;
	}

	uint8_t fl = 0;
	uint32_t data = 0;
	size_t off = 0;
	while (off < len) {
		size_t chunk = (len - off > STREAM_CHUNK_BYTES) ? STREAM_CHUNK_BYTES : (len - off);
		if (jtag_cmd(j, CMD_SET_ADDR, (addr + (uint32_t)off) & 0x3FFFFFFFu, &fl, &data) < 0 ||
		    jtag_cmd(j, CMD_STREAM_WR_ARM, 0, &fl, &data) < 0) {
			free(pkt);
			return -1;
		}

		/* Build single continuous SHIFT-DR MPSSE burst:
		 * (chunk - 1) full bytes via 0x19 + 7 bits via 0x1B + final bit with TMS=1 via 0x4B */
		size_t n_full = chunk - 1u;
		uint8_t last_byte = buf[off + chunk - 1u];
		uint8_t last_bit  = (uint8_t)((last_byte >> 7) & 1u);
		size_t pos = 0;
		pkt[pos++] = 0x4B; pkt[pos++] = 0x02; pkt[pos++] = 0x01; /* -> Shift-DR */
		pkt[pos++] = 0x19;
		pkt[pos++] = (uint8_t)((n_full - 1u) & 0xFFu);
		pkt[pos++] = (uint8_t)(((n_full - 1u) >> 8) & 0xFFu);
		memcpy(pkt + pos, buf + off, n_full);
		pos += n_full;
		pkt[pos++] = 0x1B; pkt[pos++] = 0x06; pkt[pos++] = (uint8_t)(last_byte & 0x7Fu);
		pkt[pos++] = 0x4B; pkt[pos++] = 0x00; pkt[pos++] = (uint8_t)(0x01u | (last_bit << 7));
		pkt[pos++] = 0x4B; pkt[pos++] = 0x03; pkt[pos++] = 0x01; /* Update-DR -> 3x RTI */

		if (ftdi_write_all(j, pkt, pos) < 0) {
			free(pkt);
			return -1;
		}
		if (jtag_wait_idle_and_check(j, "stream_write") < 0) {
			free(pkt);
			return -1;
		}
		off += chunk;
	}

	free(pkt);
	return 0;
}

/* High-speed streaming read of len bytes (must be 32-byte aligned addr & multiple of 32 bytes) */
static int jtag_stream_read(jtag_ctx_t *j, uint32_t addr, uint8_t *buf, size_t len)
{
	uint8_t *rx = malloc(STREAM_CHUNK_BYTES + 16u);
	if (!rx) {
		fprintf(stderr, "OOM\n");
		return -1;
	}

	uint8_t fl = 0;
	uint32_t data = 0;
	size_t off = 0;
	while (off < len) {
		size_t chunk = (len - off > STREAM_CHUNK_BYTES) ? STREAM_CHUNK_BYTES : (len - off);
		if (jtag_cmd(j, CMD_SET_ADDR, (addr + (uint32_t)off) & 0x3FFFFFFFu, &fl, &data) < 0 ||
		    jtag_cmd(j, CMD_STREAM_RD_ARM, 0, &fl, &data) < 0) {
			free(rx);
			return -1;
		}

		/* Give DDR4 prefetch 24 idle TCK cycles (~1.6 us @ 15 MHz), then shift chunk bytes */
		size_t n_full = chunk - 1u;
		uint8_t mpsse[32];
		size_t pos = 0;
		mpsse[pos++] = 0x4B; mpsse[pos++] = 0x06; mpsse[pos++] = 0x00; /* 7 idle TCKs */
		mpsse[pos++] = 0x4B; mpsse[pos++] = 0x06; mpsse[pos++] = 0x00; /* 7 idle TCKs */
		mpsse[pos++] = 0x4B; mpsse[pos++] = 0x06; mpsse[pos++] = 0x00; /* 7 idle TCKs */
		mpsse[pos++] = 0x4B; mpsse[pos++] = 0x02; mpsse[pos++] = 0x01; /* -> Shift-DR */
		mpsse[pos++] = 0x28; /* Clock data bytes IN on +ve edge, LSB first */
		mpsse[pos++] = (uint8_t)((n_full - 1u) & 0xFFu);
		mpsse[pos++] = (uint8_t)(((n_full - 1u) >> 8) & 0xFFu);
		mpsse[pos++] = 0x2A; mpsse[pos++] = 0x06; /* 7 bits IN */
		mpsse[pos++] = 0x6B; mpsse[pos++] = 0x00; mpsse[pos++] = 0x01; /* last bit IN + TMS=1 */
		mpsse[pos++] = 0x4B; mpsse[pos++] = 0x03; mpsse[pos++] = 0x01; /* Update-DR -> RTI */
		mpsse[pos++] = 0x87; /* Send Immediate */

		if (ftdi_write_all(j, mpsse, pos) < 0) {
			free(rx);
			return -1;
		}
		if (ftdi_read_exact(j, rx, n_full + 2u) < 0) {
			free(rx);
			return -1;
		}
		memcpy(buf + off, rx, n_full);
		buf[off + n_full] = (uint8_t)((rx[n_full] >> 1) | (rx[n_full + 1u] & 0x80u));

		if (jtag_wait_idle_and_check(j, "stream_read") < 0) {
			free(rx);
			return -1;
		}
		off += chunk;
	}

	free(rx);
	return 0;
}

/* Validate & normalize a DDR4 byte range (accepts offset 0..1GiB-1 or CPU phys 0x80000000..0xBFFFFFFF).
 * Rejects out-of-range addresses, zero length, and 1 GiB overflow instead of wrapping modulo 1 GiB. */
static int parse_ddr_range(uint64_t addr, uint64_t len, uint32_t *off_out)
{
	const uint64_t DDR_SIZE = 0x40000000ULL; /* 1 GiB */
	const uint64_t CPU_BASE = 0x80000000ULL;
	uint64_t off;

	if (addr < DDR_SIZE) {
		off = addr;
	} else if (addr >= CPU_BASE && addr < CPU_BASE + DDR_SIZE) {
		off = addr - CPU_BASE;
	} else {
		fprintf(stderr, "ERROR: DDR address 0x%llx out of range (valid: 0x0..0x3fffffff or 0x80000000..0xbfffffff)\n",
			(unsigned long long)addr);
		return -1;
	}
	if (len == 0 || len > DDR_SIZE || off > DDR_SIZE - len) {
		fprintf(stderr, "ERROR: DDR range [0x%llx, +0x%llx) exceeds 1 GiB DDR4 window\n",
			(unsigned long long)addr, (unsigned long long)len);
		return -1;
	}
	*off_out = (uint32_t)off;
	return 0;
}

static void usage(const char *prog)
{
	fprintf(stderr,
		"Usage: %s [-s serial] [-f tck_hz] <command> [args...]\n"
		"  Options:\n"
		"    -s <serial>   FTDI USB serial (auto-selects sole 0403:6014 device if omitted)\n"
		"    -f <hz>       JTAG TCK frequency in Hz (default: 15000000, max: 30000000)\n"
		"  Commands:\n"
		"    status                       Read JTAG bridge status & link signature\n"
		"    halt [--boot-rom]            Hold CPU+CDC+XBAR in reset (boot_ddr=1 unless --boot-rom)\n"
		"    run [--boot-rom]             Release CPU from reset\n"
		"    reset-run [--boot-rom]       Pulse halt then run\n"
		"    write <addr> <file> [--verify] Stream-write binary file to DDR4 (optional readback verify)\n"
		"    read <addr> <len> <file>     Stream-read DDR4 bytes to file\n"
		"    poke <addr> <val32>          Single 32-bit DDR4 write\n"
		"    peek <addr>                  Single 32-bit DDR4 read\n"
		"    uart [--follow] [--clear]    Read UART0 TX capture FIFO (4 bytes/scan)\n"
		"    uart-tx <text>               Inject bytes into UART0 RX FIFO\n",
		prog);
}

int main(int argc, char **argv)
{
	const char *serial = NULL;
	uint32_t tck_hz = 15000000u;
	int argi = 1;

	while (argi < argc && argv[argi][0] == '-') {
		if (strcmp(argv[argi], "-s") == 0 && argi + 1 < argc) {
			serial = argv[argi + 1];
			argi += 2;
		} else if (strcmp(argv[argi], "-f") == 0 && argi + 1 < argc) {
			tck_hz = (uint32_t)strtoul(argv[argi + 1], NULL, 0);
			argi += 2;
		} else if (strcmp(argv[argi], "-h") == 0 || strcmp(argv[argi], "--help") == 0) {
			usage(argv[0]);
			return 0;
		} else {
			usage(argv[0]);
			return 2;
		}
	}

	if (argi >= argc) {
		usage(argv[0]);
		return 2;
	}
	const char *cmd = argv[argi++];

	jtag_ctx_t j;
	if (jtag_open(&j, serial, tck_hz) < 0)
		return 1;
	if (jtag_select_user3(&j) < 0) {
		jtag_close(&j);
		return 1;
	}

	int rc = 0;
	uint8_t fl = 0;
	uint32_t data = 0;

	if (strcmp(cmd, "status") == 0) {
		rc = jtag_check_status(&j, &fl, &data);
		if (rc == 0) {
			printf("magic=0x%08x (%s) flags=0x%02x busy=%u ddr_cal=%u cpu_hold=%u uart_ne=%u stream_err=%u axi_err=%u uart_ovf=%u\n",
				data, (data == MAGIC_ID) ? "OK" : "BAD", fl,
				(fl & FLAG_BUSY) ? 1u : 0u,
				(fl & FLAG_DDR_CAL) ? 1u : 0u,
				(fl & FLAG_CPU_HOLD) ? 1u : 0u,
				(fl & FLAG_UART_NE) ? 1u : 0u,
				(fl & FLAG_STREAM_ERR) ? 1u : 0u,
				(fl & FLAG_AXI_ERR) ? 1u : 0u,
				(fl & FLAG_UART_OVF) ? 1u : 0u);
			if ((fl & FLAG_SIG) == 0 || data != MAGIC_ID)
				rc = 1;
		}
	} else if (strcmp(cmd, "halt") == 0 || strcmp(cmd, "run") == 0 || strcmp(cmd, "reset-run") == 0) {
		bool boot_rom = (argi < argc && strcmp(argv[argi], "--boot-rom") == 0);
		uint32_t bddr = boot_rom ? 0u : (1u << 3);
		if (strcmp(cmd, "halt") == 0 || strcmp(cmd, "reset-run") == 0) {
			rc = jtag_cmd(&j, CMD_SET_CTRL, bddr | 0x05u, &fl, &data); /* hold=1, clear errs */
			if (rc == 0) rc = jtag_wait_idle_and_check(&j, "halt");
		}
		if (rc == 0 && (strcmp(cmd, "run") == 0 || strcmp(cmd, "reset-run") == 0)) {
			rc = jtag_cmd(&j, CMD_SET_CTRL, bddr | 0x04u, &fl, &data); /* hold=0, clear errs */
			if (rc == 0) rc = jtag_wait_idle_and_check(&j, "run");
		}
	} else if (strcmp(cmd, "poke") == 0) {
		if (argi + 2 > argc) { usage(argv[0]); rc = 2; goto out; }
		uint64_t raw_addr = strtoull(argv[argi], NULL, 0);
		uint32_t val      = (uint32_t)strtoul(argv[argi + 1], NULL, 0);
		uint32_t addr     = 0;
		if ((raw_addr & 3ULL) != 0 || parse_ddr_range(raw_addr, 4ULL, &addr) < 0) {
			fprintf(stderr, "ERROR: poke address must be 4-byte aligned within 1 GiB DDR4\n");
			rc = 2; goto out;
		}
		if (jtag_cmd(&j, CMD_SET_ADDR, addr, &fl, &data) < 0 ||
		    jtag_cmd(&j, CMD_WRITE32, val, &fl, &data) < 0 ||
		    jtag_wait_idle_and_check(&j, "poke") < 0)
			rc = 1;
	} else if (strcmp(cmd, "peek") == 0) {
		if (argi + 1 > argc) { usage(argv[0]); rc = 2; goto out; }
		uint64_t raw_addr = strtoull(argv[argi], NULL, 0);
		uint32_t addr     = 0;
		if ((raw_addr & 3ULL) != 0 || parse_ddr_range(raw_addr, 4ULL, &addr) < 0) {
			fprintf(stderr, "ERROR: peek address must be 4-byte aligned within 1 GiB DDR4\n");
			rc = 2; goto out;
		}
		if (jtag_cmd(&j, CMD_SET_ADDR, addr, &fl, &data) < 0 ||
		    jtag_cmd(&j, CMD_READ32, 0, &fl, &data) < 0 ||
		    jtag_wait_idle_and_check(&j, "peek") < 0 ||
		    jtag_cmd(&j, CMD_GET_DATA, 0, &fl, &data) < 0 ||
		    jtag_cmd(&j, CMD_GET_DATA, 0, &fl, &data) < 0) {
			rc = 1;
		} else {
			printf("0x%08x\n", data);
		}
	} else if (strcmp(cmd, "write") == 0) {
		if (argi + 2 > argc) { usage(argv[0]); rc = 2; goto out; }
		uint64_t raw_addr = strtoull(argv[argi], NULL, 0);
		const char *path  = argv[argi + 1];
		bool verify       = (argi + 2 < argc && strcmp(argv[argi + 2], "--verify") == 0);
		if ((raw_addr & 31ULL) != 0) {
			fprintf(stderr, "ERROR: write address 0x%llx must be 32-byte aligned\n",
				(unsigned long long)raw_addr);
			rc = 2; goto out;
		}
		FILE *fp = fopen(path, "rb");
		if (!fp) { perror(path); rc = 1; goto out; }
		fseek(fp, 0, SEEK_END);
		long fsz = ftell(fp);
		fseek(fp, 0, SEEK_SET);
		if (fsz <= 0) { fclose(fp); fprintf(stderr, "Empty file\n"); rc = 1; goto out; }
		size_t orig_len = (size_t)fsz;
		size_t pad_len  = (orig_len + 31u) & ~(size_t)31u;
		uint32_t addr   = 0;
		if (parse_ddr_range(raw_addr, (uint64_t)pad_len, &addr) < 0) {
			fclose(fp); rc = 2; goto out;
		}
		uint8_t *buf = calloc(1, pad_len);
		if (!buf || fread(buf, 1, orig_len, fp) != orig_len) {
			fclose(fp); free(buf); fprintf(stderr, "Read failed\n"); rc = 1; goto out;
		}
		fclose(fp);

		double t0 = now_sec();
		rc = jtag_stream_write(&j, addr, buf, pad_len);
		double dt = now_sec() - t0;
		if (rc == 0) {
			printf("Wrote %zu bytes to 0x%08x in %.3f s (%.2f MB/s)\n",
				pad_len, addr, dt, ((double)pad_len / (1024.0 * 1024.0)) / (dt > 1e-6 ? dt : 1e-6));
		}
		if (rc == 0 && verify) {
			uint8_t *rbuf = malloc(pad_len);
			if (!rbuf) { free(buf); rc = 1; goto out; }
			double tv0 = now_sec();
			rc = jtag_stream_read(&j, addr, rbuf, pad_len);
			double dtv = now_sec() - tv0;
			if (rc == 0) {
				for (size_t i = 0; i < pad_len; i++) {
					if (rbuf[i] != buf[i]) {
						fprintf(stderr, "VERIFY FAIL at offset 0x%zx (addr 0x%08x): wrote 0x%02x read 0x%02x\n",
							i, addr + (uint32_t)i, buf[i], rbuf[i]);
						rc = 1;
						break;
					}
				}
				if (rc == 0) {
					printf("Verified %zu bytes OK in %.3f s (%.2f MB/s)\n",
						pad_len, dtv, ((double)pad_len / (1024.0 * 1024.0)) / (dtv > 1e-6 ? dtv : 1e-6));
				}
			}
			free(rbuf);
		}
		free(buf);
	} else if (strcmp(cmd, "read") == 0) {
		if (argi + 3 > argc) { usage(argv[0]); rc = 2; goto out; }
		uint64_t raw_addr = strtoull(argv[argi], NULL, 0);
		uint64_t raw_len  = strtoull(argv[argi + 1], NULL, 0);
		const char *path  = argv[argi + 2];
		if ((raw_addr & 31ULL) != 0 || raw_len == 0 || raw_len > 0x40000000ULL) {
			fprintf(stderr, "ERROR: read address must be 32-byte aligned and 0 < len <= 1 GiB\n");
			rc = 2; goto out;
		}
		size_t len     = (size_t)raw_len;
		size_t pad_len = (len + 31u) & ~(size_t)31u;
		uint32_t addr  = 0;
		if (parse_ddr_range(raw_addr, (uint64_t)pad_len, &addr) < 0) {
			rc = 2; goto out;
		}
		uint8_t *buf = malloc(pad_len);
		if (!buf) { rc = 1; goto out; }
		double t0 = now_sec();
		rc = jtag_stream_read(&j, addr, buf, pad_len);
		double dt = now_sec() - t0;
		if (rc == 0) {
			FILE *fp = fopen(path, "wb");
			if (!fp || fwrite(buf, 1, len, fp) != len) {
				if (fp) fclose(fp);
				perror(path);
				rc = 1;
			} else {
				fclose(fp);
				printf("Read %zu bytes from 0x%08x in %.3f s (%.2f MB/s)\n",
					len, addr, dt, ((double)pad_len / (1024.0 * 1024.0)) / (dt > 1e-6 ? dt : 1e-6));
			}
		}
		free(buf);
	} else if (strcmp(cmd, "uart") == 0) {
		bool follow = false, clear = false;
		for (; argi < argc; argi++) {
			if (strcmp(argv[argi], "--follow") == 0) follow = true;
			if (strcmp(argv[argi], "--clear") == 0)  clear  = true;
		}
		if (clear) {
			if (jtag_check_status(&j, &fl, &data) == 0) {
				uint32_t keep_hold = (fl & FLAG_CPU_HOLD) ? 1u : 0u;
				jtag_cmd(&j, CMD_SET_CTRL, (1u << 3) | (1u << 1) | keep_hold, &fl, &data);
			}
		}
		do {
			if (jtag_cmd(&j, CMD_UART_STAT, 0, &fl, &data) < 0 ||
			    jtag_cmd(&j, CMD_GET_DATA, 0, &fl, &data) < 0) {
				rc = 1;
				break;
			}
			uint32_t avail = data & 0xFFFu;
			while (avail > 0) {
				if (jtag_cmd(&j, CMD_UART_POP4, 0, &fl, &data) < 0 ||
				    jtag_cmd(&j, CMD_GET_DATA, 0, &fl, &data) < 0) {
					rc = 1;
					break;
				}
				/* Print all bytes up to avail AND any trailing non-zero bytes popped after STAT */
				uint32_t nbytes = (avail >= 4u) ? 4u : avail;
				for (uint32_t b = 0; b < 4u; b++) {
					uint8_t ch = (uint8_t)((data >> (b * 8u)) & 0xFFu);
					if (b < nbytes || ch != 0u)
						putchar((int)ch);
				}
				avail -= nbytes;
			}
			fflush(stdout);
			if (follow && rc == 0)
				usleep(10000);
		} while (follow && rc == 0);
	} else if (strcmp(cmd, "uart-tx") == 0) {
		if (argi + 1 > argc) { usage(argv[0]); rc = 2; goto out; }
		const char *s = argv[argi];
		for (size_t i = 0; s[i] != '\0'; i++) {
			if (jtag_cmd(&j, CMD_UART_RX_PUSH, (uint8_t)s[i], &fl, &data) < 0 ||
			    jtag_wait_idle_and_check(&j, "uart-tx") < 0) {
				rc = 1;
				break;
			}
		}
	} else {
		fprintf(stderr, "Unknown command: %s\n", cmd);
		usage(argv[0]);
		rc = 2;
	}

out:
	jtag_close(&j);
	return rc;
}
