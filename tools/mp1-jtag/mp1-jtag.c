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
#include <limits.h>
#ifndef MP1_JTAG_SIM
#include <libusb-1.0/libusb.h>
#endif
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "sd_helper_proto.h"
#include "sd_helper_blob.h"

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
#define CMD_ERR_STAT        0x09
#define CMD_STREAM_WR_ARM   0x10
#define CMD_STREAM_RD_ARM   0x11

#define ERR_CLR_MAGIC       0x434Cu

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

#ifdef MP1_JTAG_SIM
typedef struct {
	int unused;
} jtag_ctx_t;

int  sim_jtag_open(jtag_ctx_t *j, const char *serial, uint32_t tck_hz);
void sim_jtag_close(jtag_ctx_t *j);
int  sim_jtag_select_user3(jtag_ctx_t *j);
int  sim_jtag_cmd(jtag_ctx_t *j, uint8_t op, uint32_t arg, uint8_t *flags_out, uint32_t *data_out);
int  sim_jtag_stream_write(jtag_ctx_t *j, uint32_t addr, const uint8_t *buf, size_t len);
int  sim_jtag_stream_read(jtag_ctx_t *j, uint32_t addr, uint8_t *buf, size_t len);
void sim_jtag_idle_tick(void);

#define jtag_open         sim_jtag_open
#define jtag_close        sim_jtag_close
#define jtag_select_user3 sim_jtag_select_user3
#define jtag_cmd          sim_jtag_cmd
#define jtag_stream_write sim_jtag_stream_write
#define jtag_stream_read  sim_jtag_stream_read

static double now_sec(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}
#else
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
#endif /* !MP1_JTAG_SIM */

static void poll_delay_us(unsigned int us)
{
#ifdef MP1_JTAG_SIM
	(void)us;
	sim_jtag_idle_tick();
#else
	usleep(us);
#endif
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
		poll_delay_us(100);
	}
	fprintf(stderr, "ERROR [%s]: timed out waiting for JTAG bridge idle\n", ctx_name);
	return -1;
}

#ifndef MP1_JTAG_SIM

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
#endif /* !MP1_JTAG_SIM */

static int jtag_poke32(jtag_ctx_t *j, uint32_t addr, uint32_t val)
{
	uint8_t fl = 0;
	uint32_t data = 0;
	if (jtag_cmd(j, CMD_SET_ADDR, addr & 0x3FFFFFFFu, &fl, &data) < 0 ||
	    jtag_cmd(j, CMD_WRITE32, val, &fl, &data) < 0 ||
	    jtag_wait_idle_and_check(j, "poke32") < 0)
		return -1;
	return 0;
}

static int jtag_peek32(jtag_ctx_t *j, uint32_t addr, uint32_t *val_out)
{
	uint8_t fl = 0;
	uint32_t data = 0;
	if (jtag_cmd(j, CMD_SET_ADDR, addr & 0x3FFFFFFFu, &fl, &data) < 0 ||
	    jtag_cmd(j, CMD_READ32, 0, &fl, &data) < 0 ||
	    jtag_wait_idle_and_check(j, "peek32") < 0 ||
	    jtag_cmd(j, CMD_GET_DATA, 0, &fl, &data) < 0 ||
	    jtag_cmd(j, CMD_GET_DATA, 0, &fl, &data) < 0)
		return -1;
	*val_out = data;
	return 0;
}

static int parse_u64_strict(const char *s, uint64_t *out)
{
	if (!s || s[0] == '\0' || s[0] == '-' || s[0] == '+')
		return -1;
	errno = 0;
	char *end = NULL;
	unsigned long long v = strtoull(s, &end, 0);
	if (errno != 0 || end == s || *end != '\0')
		return -1;
	*out = (uint64_t)v;
	return 0;
}

static const char *sdh_status_str(uint32_t st)
{
	switch (st) {
	case SDH_OK:          return "OK";
	case SDH_ERR_BAD_CMD: return "BAD_CMD";
	case SDH_ERR_NOT_INIT:return "NOT_INIT";
	case SDH_ERR_SD_INIT: return "SD_INIT_FAILED";
	case SDH_ERR_CSD:     return "CSD_PARSE_FAILED";
	case SDH_ERR_OOB:     return "OUT_OF_BOUNDS";
	case SDH_ERR_SD_IO:   return "SD_IO_ERROR";
	case SDH_ERR_BAD_ARG: return "BAD_ARG";
	case SDH_ERR_VERIFY:  return "READBACK_MISMATCH";
	case SDH_ERR_CRC:     return "JTAG_CRC32_MISMATCH";
	default:              return "UNKNOWN";
	}
}

static int sdh_cpu_halt(jtag_ctx_t *j)
{
	uint8_t fl = 0;
	uint32_t data = 0;
	if (jtag_cmd(j, CMD_SET_CTRL, (1u << 3) | 0x05u, &fl, &data) < 0 ||
	    jtag_wait_idle_and_check(j, "sdh_halt") < 0)
		return -1;
	return 0;
}

static int sdh_cpu_run(jtag_ctx_t *j)
{
	uint8_t fl = 0;
	uint32_t data = 0;
	if (jtag_cmd(j, CMD_SET_CTRL, (1u << 3) | 0x04u, &fl, &data) < 0 ||
	    jtag_wait_idle_and_check(j, "sdh_run") < 0)
		return -1;
	return 0;
}

static int sdh_verify_code_in_ddr(jtag_ctx_t *j, const char *stage)
{
	size_t blob_len = sizeof(sd_helper_blob);
	size_t pad_len  = (blob_len + 31u) & ~(size_t)31u;
	uint8_t *exp = calloc(1, pad_len);
	uint8_t *got = malloc(pad_len);
	if (!exp || !got) {
		free(exp);
		free(got);
		fprintf(stderr, "OOM\n");
		return -1;
	}
	memcpy(exp, sd_helper_blob, blob_len);
	int rc = jtag_stream_read(j, SDH_DDR_CODE_OFF, got, pad_len);
	if (rc == 0) {
		for (size_t i = 0; i < pad_len; i++) {
			if (got[i] != exp[i]) {
				fprintf(stderr, "ERROR: SDIO helper code readback mismatch (%s) at offset 0x%zx: expected 0x%02x, read 0x%02x\n",
					stage, i, exp[i], got[i]);
				rc = -1;
				break;
			}
		}
	}
	free(exp);
	free(got);
	return rc;
}

static int sdh_exec_cmd(jtag_ctx_t *j, uint32_t *seq_io, const sdh_req_t *req_in, sdh_resp_t *resp_out)
{
	sdh_req_t req = *req_in;
	uint32_t next_seq = *seq_io + 1u;
	req.magic   = SDH_REQ_MAGIC;
	req.req_seq = next_seq;
	req.crc32   = sdh_req_calc_crc(&req);

	if (jtag_stream_write(j, SDH_DDR_REQ_OFF, (const uint8_t *)&req, sizeof(req)) < 0)
		return -1;
	/* Ring separate doorbell cache line LAST so CPU never observes partial request */
	if (jtag_poke32(j, SDH_DDR_DBELL_OFF, next_seq) < 0)
		return -1;
	*seq_io = next_seq;

	int bad_resp_reads = 0;
	for (int tries = 0; tries < 20000; tries++) {
		uint32_t ack = 0;
		/* seq peek is completion doorbell detection ONLY */
		if (jtag_peek32(j, SDH_DDR_RESP_OFF + 4u, &ack) < 0)
			return -2;
		if (ack == next_seq) {
			/* Bounded retry on full 64-byte response read + CRC32 verification */
			bool got_valid = false;
			bool premature_peek = false;
			for (int rtry = 0; rtry < 3; rtry++) {
				sdh_resp_t tmp;
				if (jtag_stream_read(j, SDH_DDR_RESP_OFF, (uint8_t *)&tmp, sizeof(tmp)) < 0)
					continue;
				uint32_t calc_crc = sdh_resp_calc_crc(&tmp);
				if (calc_crc != tmp.crc32)
					continue;
				if (tmp.ack_seq != next_seq) {
					/* Valid response from prior seq/boot: peek32 glitched early */
					premature_peek = true;
					break;
				}
				if (tmp.magic != SDH_RESP_MAGIC)
					continue;
				*resp_out = tmp;
				got_valid = true;
				break;
			}
			if (premature_peek) {
				poll_delay_us(500);
				continue;
			}
			if (!got_valid) {
				bad_resp_reads++;
				if (bad_resp_reads >= 3) {
					fprintf(stderr, "ERROR: SDIO helper response CRC32 invalid after retries (seq=%u cmd=%u)\n",
						next_seq, req.cmd);
					return -2;
				}
				poll_delay_us(500);
				continue;
			}
			/* For non-CRC-error responses, verify all echoed request fields */
			if (resp_out->status != SDH_ERR_CRC) {
				if (resp_out->cmd != req.cmd ||
				    resp_out->lba != req.lba ||
				    resp_out->count != req.count) {
					fprintf(stderr, "ERROR: SDIO helper response field mismatch (req cmd=%u lba=%llu count=%u vs resp cmd=%u lba=%llu count=%u)\n",
						req.cmd, (unsigned long long)req.lba, req.count,
						resp_out->cmd, (unsigned long long)resp_out->lba, resp_out->count);
					return -2;
				}
			}
			return 0;
		}
		poll_delay_us(500);
	}
	fprintf(stderr, "ERROR: timed out waiting for SDIO helper response (seq=%u cmd=%u)\n",
		next_seq, req.cmd);
	return -2;
}

static int sdh_boot_and_init(jtag_ctx_t *j, uint32_t *seq_out, sdh_resp_t *init_resp_out)
{
	if (sdh_cpu_halt(j) < 0)
		return -1;

	/* Load RV64I SDIO helper binary into DDR at 0x0000_0000 (32-byte padded) */
	size_t blob_len = sizeof(sd_helper_blob);
	size_t pad_len = (blob_len + 31u) & ~(size_t)31u;
	uint8_t *code = calloc(1, pad_len);
	if (!code) {
		fprintf(stderr, "OOM\n");
		return -1;
	}
	memcpy(code, sd_helper_blob, blob_len);
	int rc = jtag_stream_write(j, SDH_DDR_CODE_OFF, code, pad_len);
	free(code);
	if (rc < 0)
		return -1;

	/* Readback-verify uploaded helper code byte-for-byte BEFORE releasing CPU */
	if (sdh_verify_code_in_ddr(j, "pre-run") < 0)
		return -1;

	/* Clear request, response, and doorbell mailbox cache lines (192 bytes) */
	uint8_t zeros[192];
	memset(zeros, 0, sizeof(zeros));
	if (jtag_stream_write(j, SDH_DDR_REQ_OFF, zeros, sizeof(zeros)) < 0)
		return -1;

	/* Release CPU (boots from DDR 0x8000_0000 via boot_ddr trampoline) */
	if (sdh_cpu_run(j) < 0)
		return -1;

	/* Wait for CRC-valid helper ready magic */
	bool ready = false;
	for (int tries = 0; tries < 5000; tries++) {
		uint32_t magic = 0;
		if (jtag_peek32(j, SDH_DDR_RESP_OFF, &magic) < 0)
			return -1;
		if (magic == SDH_READY_MAGIC) {
			sdh_resp_t rdy;
			if (jtag_stream_read(j, SDH_DDR_RESP_OFF, (uint8_t *)&rdy, sizeof(rdy)) == 0 &&
			    rdy.magic == SDH_READY_MAGIC &&
			    rdy.ack_seq == 0u &&
			    sdh_resp_calc_crc(&rdy) == rdy.crc32) {
				ready = true;
				break;
			}
		}
		poll_delay_us(500);
	}
	if (!ready) {
		fprintf(stderr, "ERROR: SDIO helper did not become ready in DDR\n");
		return -1;
	}

	/* Initialize SD card and query CSD capacity */
	*seq_out = 0u;
	sdh_req_t req;
	memset(&req, 0, sizeof(req));
	req.cmd = SDH_CMD_INIT;
	if (sdh_exec_cmd(j, seq_out, &req, init_resp_out) < 0)
		return -1;
	if (init_resp_out->status != SDH_OK) {
		fprintf(stderr, "ERROR: SD card init failed: %s (detail=0x%08x)\n",
			sdh_status_str(init_resp_out->status), init_resp_out->detail);
		return -1;
	}

	uint32_t periph_hz   = (uint32_t)(init_resp_out->aux_lba >> 32);
	uint32_t clkdiv_init = (uint32_t)((init_resp_out->aux_lba >> 16) & 0xFFFFu);
	uint32_t clkdiv_run  = (uint32_t)(init_resp_out->aux_lba & 0xFFFFu);
	uint32_t sd_init_hz  = periph_hz / (2u * (clkdiv_init + 1u));
	uint32_t sd_run_hz   = periph_hz / (2u * (clkdiv_run + 1u));
	if (periph_hz < 10000000u || periph_hz > 1000000000u ||
	    sd_init_hz == 0u || sd_init_hz > 400000u ||
	    sd_run_hz == 0u || sd_run_hz > 17000000u) {
		fprintf(stderr, "ERROR: invalid SDIO clock config reported by helper (periph=%u Hz, clkdiv_init=%u, clkdiv_run=%u)\n",
			periph_hz, clkdiv_init, clkdiv_run);
		return -1;
	}
	printf("SD card ready: capacity=%llu sectors (%.1f MiB), CSDv%u, RCA=0x%04x, periph_clk=%u Hz, clkdiv=%u (%.2f MHz)\n",
		(unsigned long long)init_resp_out->capacity,
		(double)init_resp_out->capacity * 512.0 / (1024.0 * 1024.0),
		((init_resp_out->detail >> 16) & 0xFFFFu) + 1u,
		init_resp_out->detail & 0xFFFFu,
		periph_hz, clkdiv_run, (double)sd_run_hz / 1e6);
	return 0;
}

static int cmd_sd_read(jtag_ctx_t *j, int argc, char **argv, int argi)
{
	if (argi + 3 > argc) {
		fprintf(stderr, "Usage: sd-read <lba_sectors> <num_sectors> <file> [--chunk-sectors <n>] [--expect-capacity <sectors>]\n");
		return 2;
	}
	uint64_t lba = 0, sectors = 0;
	if (parse_u64_strict(argv[argi], &lba) < 0 ||
	    parse_u64_strict(argv[argi + 1], &sectors) < 0) {
		fprintf(stderr, "ERROR: sd-read requires valid non-negative integer <lba_sectors> and <num_sectors>\n");
		return 2;
	}
	const char *out_path = argv[argi + 2];
	uint32_t chunk_sectors = SDH_MAX_CHUNK_SECTORS;
	bool has_expect_cap = false;
	uint64_t expect_cap = 0;

	for (int k = argi + 3; k < argc; k++) {
		if (strcmp(argv[k], "--chunk-sectors") == 0 && k + 1 < argc) {
			uint64_t cs = 0;
			if (parse_u64_strict(argv[k + 1], &cs) < 0 || cs == 0 || cs > SDH_MAX_CHUNK_SECTORS) {
				fprintf(stderr, "ERROR: --chunk-sectors must be 1..%u\n", SDH_MAX_CHUNK_SECTORS);
				return 2;
			}
			chunk_sectors = (uint32_t)cs;
			k++;
		} else if (strcmp(argv[k], "--expect-capacity") == 0 && k + 1 < argc) {
			if (parse_u64_strict(argv[k + 1], &expect_cap) < 0 || expect_cap == 0) {
				fprintf(stderr, "ERROR: --expect-capacity must be a positive integer\n");
				return 2;
			}
			has_expect_cap = true;
			k++;
		} else {
			fprintf(stderr, "ERROR: unknown sd-read option: %s\n", argv[k]);
			return 2;
		}
	}

	if (sectors == 0) {
		fprintf(stderr, "ERROR: sd-read <num_sectors> must be > 0\n");
		return 2;
	}
	if (lba > UINT64_MAX - sectors) {
		fprintf(stderr, "ERROR: sd-read LBA + sector count overflows 64-bit integer\n");
		return 2;
	}

	uint32_t seq = 0;
	sdh_resp_t init_resp;
	memset(&init_resp, 0, sizeof(init_resp));
	if (sdh_boot_and_init(j, &seq, &init_resp) < 0) {
		sdh_cpu_halt(j);
		return 1;
	}

	if (has_expect_cap && init_resp.capacity != expect_cap) {
		fprintf(stderr, "ERROR: SD capacity mismatch: card reports %llu sectors, expected %llu sectors (--expect-capacity)\n",
			(unsigned long long)init_resp.capacity, (unsigned long long)expect_cap);
		sdh_cpu_halt(j);
		return 1;
	}

	if (lba >= init_resp.capacity || sectors > init_resp.capacity - lba) {
		fprintf(stderr, "ERROR: sd-read range [lba=%llu, count=%llu) exceeds SD capacity %llu sectors\n",
			(unsigned long long)lba, (unsigned long long)sectors,
			(unsigned long long)init_resp.capacity);
		sdh_cpu_halt(j);
		return 1;
	}

	FILE *fp = fopen(out_path, "wb");
	if (!fp) {
		perror(out_path);
		sdh_cpu_halt(j);
		return 1;
	}

	uint8_t *buf = malloc((size_t)chunk_sectors * SDH_SECTOR_BYTES);
	if (!buf) {
		fclose(fp);
		sdh_cpu_halt(j);
		fprintf(stderr, "OOM\n");
		return 1;
	}

	double t0 = now_sec();
	uint64_t done_sec = 0;
	uint64_t fail_lba = lba;
	int rc = 0;
	while (done_sec < sectors) {
		uint32_t n = (sectors - done_sec > chunk_sectors)
			? chunk_sectors : (uint32_t)(sectors - done_sec);
		sdh_req_t req;
		sdh_resp_t resp;
		memset(&req, 0, sizeof(req));
		memset(&resp, 0, sizeof(resp));
		req.cmd      = SDH_CMD_READ;
		req.lba      = lba + done_sec;
		req.count    = n;
		req.data_off = SDH_DDR_DATA_OFF;
		fail_lba     = req.lba;

		if (sdh_exec_cmd(j, &seq, &req, &resp) < 0) {
			rc = 1;
			break;
		}
		if (resp.status != SDH_OK) {
			fprintf(stderr, "ERROR: sd-read failed at lba=%llu count=%u: %s (detail=0x%08x)\n",
				(unsigned long long)req.lba, n,
				sdh_status_str(resp.status), resp.detail);
			rc = 1;
			break;
		}
		size_t nbytes = (size_t)n * SDH_SECTOR_BYTES;
		if (jtag_stream_read(j, SDH_DDR_DATA_OFF, buf, nbytes) < 0) {
			rc = 1;
			break;
		}
		uint32_t got_crc = sdh_crc32_buf(buf, (uint32_t)nbytes);
		if (got_crc != resp.data_crc32) {
			fprintf(stderr, "ERROR: sd-read JTAG CRC32 mismatch at lba=%llu count=%u (expected 0x%08x, got 0x%08x)\n",
				(unsigned long long)req.lba, n, resp.data_crc32, got_crc);
			rc = 1;
			break;
		}
		if (fwrite(buf, 1, nbytes, fp) != nbytes) {
			perror(out_path);
			rc = 1;
			break;
		}
		done_sec += n;
	}

	double dt = now_sec() - t0;
	free(buf);
	if (rc == 0 && fflush(fp) != 0) {
		perror(out_path);
		fail_lba = lba + ((done_sec > 0) ? (done_sec - 1u) : 0u);
		rc = 1;
	}
	if (fclose(fp) != 0) {
		if (rc == 0) {
			perror(out_path);
			fail_lba = lba + ((done_sec > 0) ? (done_sec - 1u) : 0u);
		}
		rc = 1;
	}
	sdh_cpu_halt(j);
	if (rc != 0)
		(void)sdh_verify_code_in_ddr(j, "post-error");

	if (rc == 0) {
		uint64_t total_bytes = sectors * SDH_SECTOR_BYTES;
		printf("SD read %llu sectors (%llu bytes) from LBA %llu (card capacity=%llu sectors, CSDv%u) in %.3f s (%.2f MB/s)\n",
			(unsigned long long)sectors, (unsigned long long)total_bytes,
			(unsigned long long)lba, (unsigned long long)init_resp.capacity,
			((init_resp.detail >> 16) & 0xFFFFu) + 1u, dt,
			((double)total_bytes / (1024.0 * 1024.0)) / (dt > 1e-6 ? dt : 1e-6));
	} else {
		fprintf(stderr, "ERROR: sd-read incomplete: %llu/%llu sectors completed (failed at LBA %llu)\n",
			(unsigned long long)done_sec, (unsigned long long)sectors,
			(unsigned long long)fail_lba);
	}
	return rc;
}

static bool sector_is_all_zero(const uint8_t *sec)
{
	for (size_t i = 0; i < SDH_SECTOR_BYTES; i++) {
		if (sec[i] != 0u)
			return false;
	}
	return true;
}

typedef struct {
	uint64_t    lba;
	uint64_t    sectors;
	const char *in_path;
	uint32_t    chunk_sectors;
	uint64_t    expect_cap;
} sd_write_args_t;

static int parse_sd_write_args(int argc, char **argv, int argi, sd_write_args_t *out)
{
	memset(out, 0, sizeof(*out));
	if (argi + 3 > argc) {
		fprintf(stderr, "Usage: sd-write <lba_sectors> <num_sectors> <file> --yes-overwrite-sd --expect-capacity <sectors> [--chunk-sectors <n>]\n");
		return 2;
	}
	if (parse_u64_strict(argv[argi], &out->lba) < 0 ||
	    parse_u64_strict(argv[argi + 1], &out->sectors) < 0) {
		fprintf(stderr, "ERROR: sd-write requires valid non-negative integer <lba_sectors> and <num_sectors>\n");
		return 2;
	}
	out->in_path       = argv[argi + 2];
	out->chunk_sectors = SDH_MAX_CHUNK_SECTORS;
	bool confirmed     = false;
	bool has_expect    = false;

	for (int k = argi + 3; k < argc; k++) {
		if (strcmp(argv[k], "--yes-overwrite-sd") == 0) {
			confirmed = true;
		} else if (strcmp(argv[k], "--chunk-sectors") == 0 && k + 1 < argc) {
			uint64_t cs = 0;
			if (parse_u64_strict(argv[k + 1], &cs) < 0 || cs == 0 || cs > SDH_MAX_CHUNK_SECTORS) {
				fprintf(stderr, "ERROR: --chunk-sectors must be 1..%u\n", SDH_MAX_CHUNK_SECTORS);
				return 2;
			}
			out->chunk_sectors = (uint32_t)cs;
			k++;
		} else if (strcmp(argv[k], "--expect-capacity") == 0 && k + 1 < argc) {
			if (parse_u64_strict(argv[k + 1], &out->expect_cap) < 0 || out->expect_cap == 0) {
				fprintf(stderr, "ERROR: --expect-capacity must be a positive integer\n");
				return 2;
			}
			has_expect = true;
			k++;
		} else {
			fprintf(stderr, "ERROR: unknown sd-write option: %s\n", argv[k]);
			return 2;
		}
	}

	if (!confirmed) {
		fprintf(stderr, "ERROR: sd-write refused — explicit --yes-overwrite-sd confirmation flag is required\n");
		return 2;
	}
	if (!has_expect) {
		fprintf(stderr, "ERROR: sd-write refused — --expect-capacity <sectors> is required (first inspect card capacity with 'sd-read', then pass --expect-capacity <sectors>)\n");
		return 2;
	}
	if (out->sectors == 0) {
		fprintf(stderr, "ERROR: sd-write <num_sectors> must be > 0\n");
		return 2;
	}
	if (out->lba > UINT64_MAX - out->sectors) {
		fprintf(stderr, "ERROR: sd-write LBA + sector count overflows 64-bit integer\n");
		return 2;
	}
	if (out->sectors > (UINT64_MAX / SDH_SECTOR_BYTES)) {
		fprintf(stderr, "ERROR: sd-write byte length overflows 64-bit integer\n");
		return 2;
	}
	return 0;
}

static int cmd_sd_write(jtag_ctx_t *j, const sd_write_args_t *args)
{
	uint64_t lba           = args->lba;
	uint64_t sectors       = args->sectors;
	const char *in_path    = args->in_path;
	uint32_t chunk_sectors = args->chunk_sectors;
	uint64_t expect_cap    = args->expect_cap;

	FILE *fp = fopen(in_path, "rb");
	if (!fp) {
		perror(in_path);
		return 1;
	}
	if (fseeko(fp, 0, SEEK_END) != 0) {
		perror(in_path);
		fclose(fp);
		return 1;
	}
	off_t fsz = ftello(fp);
	if (fsz < 0 || (uint64_t)fsz < sectors * SDH_SECTOR_BYTES) {
		fprintf(stderr, "ERROR: input file '%s' (%lld bytes) is smaller than requested %llu sectors (%llu bytes)\n",
			in_path, (long long)fsz, (unsigned long long)sectors,
			(unsigned long long)(sectors * SDH_SECTOR_BYTES));
		fclose(fp);
		return 1;
	}
	if (fseeko(fp, 0, SEEK_SET) != 0) {
		perror(in_path);
		fclose(fp);
		return 1;
	}

	uint32_t seq = 0;
	sdh_resp_t init_resp;
	memset(&init_resp, 0, sizeof(init_resp));
	if (sdh_boot_and_init(j, &seq, &init_resp) < 0) {
		fclose(fp);
		sdh_cpu_halt(j);
		return 1;
	}

	if (init_resp.capacity != expect_cap) {
		fprintf(stderr, "ERROR: SD capacity mismatch: card reports %llu sectors, expected %llu sectors (--expect-capacity)\n",
			(unsigned long long)init_resp.capacity, (unsigned long long)expect_cap);
		fclose(fp);
		sdh_cpu_halt(j);
		return 1;
	}

	if (lba >= init_resp.capacity || sectors > init_resp.capacity - lba) {
		fprintf(stderr, "ERROR: sd-write range [lba=%llu, count=%llu) exceeds SD capacity %llu sectors\n",
			(unsigned long long)lba, (unsigned long long)sectors,
			(unsigned long long)init_resp.capacity);
		fclose(fp);
		sdh_cpu_halt(j);
		return 1;
	}

	uint8_t *raw_buf    = malloc((size_t)chunk_sectors * SDH_SECTOR_BYTES);
	uint8_t *packed_buf = malloc((size_t)chunk_sectors * SDH_SECTOR_BYTES);
	if (!raw_buf || !packed_buf) {
		free(raw_buf);
		free(packed_buf);
		fclose(fp);
		sdh_cpu_halt(j);
		fprintf(stderr, "OOM\n");
		return 1;
	}

	double t0 = now_sec();
	uint64_t done_sec = 0;
	uint64_t fail_lba = lba;
	uint64_t total_nz_sec = 0;
	uint64_t total_zero_sec = 0;
	int rc = 0;

	while (done_sec < sectors) {
		uint32_t n = (sectors - done_sec > chunk_sectors)
			? chunk_sectors : (uint32_t)(sectors - done_sec);
		fail_lba = lba + done_sec;
		size_t nbytes = (size_t)n * SDH_SECTOR_BYTES;
		if (fread(raw_buf, 1, nbytes, fp) != nbytes) {
			fprintf(stderr, "ERROR: short read from '%s'\n", in_path);
			rc = 1;
			break;
		}

		/* Pack only non-zero 512B blocks; all-zero blocks are never sent over JTAG */
		uint8_t bmap[SDH_BMAP_BYTES];
		memset(bmap, 0, sizeof(bmap));
		uint32_t nz = 0;
		for (uint32_t i = 0; i < n; i++) {
			const uint8_t *sec = raw_buf + (size_t)i * SDH_SECTOR_BYTES;
			if (!sector_is_all_zero(sec)) {
				bmap[i >> 3] |= (uint8_t)(1u << (i & 7u));
				memcpy(packed_buf + (size_t)nz * SDH_SECTOR_BYTES, sec, SDH_SECTOR_BYTES);
				nz++;
			}
		}

		if (jtag_stream_write(j, SDH_DDR_BMAP_OFF, bmap, sizeof(bmap)) < 0) {
			rc = 1;
			break;
		}
		if (nz > 0u) {
			if (jtag_stream_write(j, SDH_DDR_DATA_OFF, packed_buf, (size_t)nz * SDH_SECTOR_BYTES) < 0) {
				rc = 1;
				break;
			}
		}

		sdh_req_t req;
		sdh_resp_t resp;
		memset(&req, 0, sizeof(req));
		memset(&resp, 0, sizeof(resp));
		req.cmd         = SDH_CMD_WRITE_VERIFY;
		req.lba         = lba + done_sec;
		req.count       = n;
		req.flags       = SDH_FLAG_USE_BITMAP;
		req.data_off    = SDH_DDR_DATA_OFF;
		req.aux_off     = SDH_DDR_BMAP_OFF;
		req.payload_crc = sdh_crc32_payload(bmap, 1u, packed_buf, nz);

		int exec_rc = sdh_exec_cmd(j, &seq, &req, &resp);
		if (exec_rc < 0) {
			fprintf(stderr, "ERROR: sd-write response unreadable or CRC invalid at lba=%llu count=%u — written range is unknown\n",
				(unsigned long long)req.lba, n);
			rc = 1;
			break;
		}
		if (resp.status == SDH_ERR_VERIFY) {
			fail_lba = resp.aux_lba;
			uint32_t m_off = (resp.aux_off_val >> 16) & 0xFFFFu;
			uint32_t m_exp = (resp.aux_off_val >> 8) & 0xFFu;
			uint32_t m_got = resp.aux_off_val & 0xFFu;
			fprintf(stderr, "ERROR: sd-write readback mismatch at first LBA %llu (byte offset %u: expected 0x%02x, read 0x%02x)\n",
				(unsigned long long)resp.aux_lba, m_off, m_exp, m_got);
			rc = 1;
			break;
		}
		if (resp.status == SDH_ERR_CRC) {
			fprintf(stderr, "ERROR: sd-write JTAG CRC32 mismatch at lba=%llu count=%u (detail=0x%08x) — aborted before SD write\n",
				(unsigned long long)req.lba, n, resp.detail);
			rc = 1;
			break;
		}
		if (resp.status != SDH_OK) {
			fprintf(stderr, "ERROR: sd-write failed at lba=%llu count=%u: %s (detail=0x%08x)\n",
				(unsigned long long)req.lba, n,
				sdh_status_str(resp.status), resp.detail);
			rc = 1;
			break;
		}
		/* Verify full-range readback CRC32 (including all zero-skipped sectors) against host input */
		uint32_t exp_full_crc = sdh_crc32_buf(raw_buf, (uint32_t)nbytes);
		if (resp.data_crc32 != exp_full_crc) {
			fprintf(stderr, "ERROR: sd-write full-range readback CRC32 mismatch at lba=%llu count=%u (expected 0x%08x, helper 0x%08x) — written range is unknown\n",
				(unsigned long long)req.lba, n, exp_full_crc, resp.data_crc32);
			rc = 1;
			break;
		}

		total_nz_sec   += nz;
		total_zero_sec += (n - nz);
		done_sec       += n;
	}

	double dt = now_sec() - t0;
	free(raw_buf);
	free(packed_buf);
	fclose(fp);
	sdh_cpu_halt(j);

	/* Second helper code readback check after sd-write (on both success and error paths) */
	if (sdh_verify_code_in_ddr(j, rc == 0 ? "post-sd-write" : "post-error") < 0) {
		fprintf(stderr, "ERROR: sd-write post-run helper code integrity failed — written range is unknown\n");
		fail_lba = lba;
		rc = 1;
	}

	if (rc == 0) {
		uint64_t total_bytes = sectors * SDH_SECTOR_BYTES;
		printf("SD wrote & verified %llu sectors (%llu bytes) at LBA %llu (sent=%llu non-zero, skipped=%llu all-zero over JTAG; capacity=%llu sectors) in %.3f s (%.2f MB/s)\n",
			(unsigned long long)sectors, (unsigned long long)total_bytes,
			(unsigned long long)lba, (unsigned long long)total_nz_sec,
			(unsigned long long)total_zero_sec, (unsigned long long)init_resp.capacity, dt,
			((double)total_bytes / (1024.0 * 1024.0)) / (dt > 1e-6 ? dt : 1e-6));
	} else {
		fprintf(stderr, "ERROR: sd-write incomplete: %llu/%llu sectors completed (failed at LBA %llu)\n",
			(unsigned long long)done_sec, (unsigned long long)sectors,
			(unsigned long long)fail_lba);
	}
	return rc;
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
		"    errs [--clear | --held]      Read (or clear while held) MMIO_FAULT and MEMERR_* registers\n"
		"    halt [--boot-rom]            Hold CPU+CDC+XBAR in reset (boot_ddr=1 unless --boot-rom)\n"
		"    run [--boot-rom]             Release CPU from reset\n"
		"    reset-run [--boot-rom]       Pulse halt then run\n"
		"    write <addr> <file> [--verify] Stream-write binary file to DDR4 (optional readback verify)\n"
		"    read <addr> <len> <file>     Stream-read DDR4 bytes to file\n"
		"    poke <addr> <val32>          Single 32-bit DDR4 write\n"
		"    peek <addr>                  Single 32-bit DDR4 read\n"
		"    uart [--follow] [--clear]    Read UART0 TX capture FIFO (4 bytes/scan)\n"
		"    uart-tx <text>               Inject bytes into UART0 RX FIFO\n"
		"    sd-read <lba> <sectors> <file> [--chunk-sectors <n>] [--expect-capacity <sec>]\n"
		"                                 Read 512B SD sectors via RV64I SDIO helper\n"
		"    sd-write <lba> <sectors> <file> --yes-overwrite-sd --expect-capacity <sec> [--chunk-sectors <n>]\n"
		"                                 Write 512B SD sectors (zero-skip + full readback verify)\n",
		prog);
}

static int err_scan(jtag_ctx_t *j, uint8_t op, uint32_t arg, uint8_t *fl_out, uint32_t *data_out)
{
	uint8_t fl = 0;
	uint32_t data = 0;
	if (jtag_cmd(j, op, arg, &fl, &data) < 0)
		return -1;
	if ((fl & FLAG_SIG) == 0)
		return -1;
	if (fl_out)   *fl_out   = fl;
	if (data_out) *data_out = data;
	return 0;
}

static int err_wait_busy_clear_nop(jtag_ctx_t *j, int max_tries, uint8_t *fl_out, uint32_t *magic_out)
{
	uint8_t fl = 0;
	uint32_t data = 0;
	if (err_scan(j, CMD_NOP, 0, &fl, &data) < 0)
		return -1;
	for (int i = 0; i < max_tries; i++) {
		if (err_scan(j, CMD_NOP, 0, &fl, &data) < 0)
			return -1;
		if ((fl & FLAG_BUSY) == 0) {
			if (fl_out)    *fl_out    = fl;
			if (magic_out) *magic_out = data;
			return 0;
		}
		poll_delay_us(100);
	}
	return -1;
}

static int err_wait_busy_clear_getdata(jtag_ctx_t *j, int max_tries, uint8_t *fl_out, uint32_t *data_out)
{
	uint8_t fl = 0;
	uint32_t data = 0;
	for (int i = 0; i < max_tries; i++) {
		if (err_scan(j, CMD_GET_DATA, 0, &fl, &data) < 0)
			return -1;
		if ((fl & FLAG_BUSY) == 0) {
			if (fl_out)   *fl_out   = fl;
			if (data_out) *data_out = data;
			return 0;
		}
		poll_delay_us(100);
	}
	return -1;
}

/* Detect ERR_STAT capability without using GET_DATA.
 * Returns: 0=ok (caps_out valid), 4=old/unsupported bitstream, 1=link error. */
static int err_detect_caps(jtag_ctx_t *j, int max_tries, uint32_t *caps_out, uint8_t *fl_out)
{
	uint8_t fl = 0;
	uint32_t magic = 0;
	if (err_wait_busy_clear_nop(j, max_tries, &fl, &magic) < 0 || magic != MAGIC_ID)
		return 1;

	/* Send ERR_STAT(0) once, then repeat ERR_STAT(0) until busy==0 (no GET_DATA) */
	uint32_t w0 = 0;
	if (err_scan(j, CMD_ERR_STAT, 0u, &fl, &w0) < 0)
		return 1;
	bool got = false;
	for (int i = 0; i < max_tries; i++) {
		if (err_scan(j, CMD_ERR_STAT, 0u, &fl, &w0) < 0)
			return 1;
		if ((fl & FLAG_BUSY) == 0) {
			got = true;
			break;
		}
		poll_delay_us(100);
	}
	if (!got)
		return 1;

	/* Check MAGIC_ID BEFORE CAPS[0] (MAGIC_ID has bit 0 == 1) */
	if (w0 == MAGIC_ID)
		return 4;
	if (w0 == 0xFFFFFFFFu || (w0 & 1u) == 0u)
		return 1;
	if ((w0 & 3u) == 1u)
		return 4;

	/* Drain the trailing ERR_STAT(0) request started on the last scan */
	uint32_t dummy = 0;
	if (err_wait_busy_clear_getdata(j, max_tries, &fl, &dummy) < 0 || dummy != w0)
		return 1;

	if (caps_out) *caps_out = w0;
	if (fl_out)   *fl_out   = fl;
	return 0;
}

static int err_read_word(jtag_ctx_t *j, uint32_t word_idx, int max_tries, uint32_t *val_out, uint8_t *fl_out)
{
	uint8_t fl = 0;
	uint32_t data = 0;
	if (err_scan(j, CMD_ERR_STAT, word_idx & 7u, &fl, &data) < 0)
		return -1;
	if (err_wait_busy_clear_getdata(j, max_tries, &fl, &data) < 0)
		return -1;
	if (val_out) *val_out = data;
	if (fl_out)  *fl_out  = fl;
	return 0;
}

static int err_read_mmio_consistent(jtag_ctx_t *j, int max_tries, uint32_t *mmio_out, uint8_t *fl_out)
{
	uint32_t a = 0, b = 0;
	for (int tries = 0; tries < 3; tries++) {
		if (err_read_word(j, 1u, max_tries, &a, fl_out) < 0)
			return -1;
		if (err_read_word(j, 1u, max_tries, &b, fl_out) < 0)
			return -1;
		if (a == b) {
			*mmio_out = a;
			return 0;
		}
	}
	*mmio_out = b;
	return 1; /* unstable */
}

static int err_read_memerr_consistent(jtag_ctx_t *j, int max_tries,
	uint32_t *stat_out, uint32_t *lo_out, uint32_t *hi_out, uint8_t *fl_out)
{
	uint32_t s1 = 0, lo = 0, hi = 0, s2 = 0;
	for (int tries = 0; tries < 3; tries++) {
		if (err_read_word(j, 2u, max_tries, &s1, fl_out) < 0) return -1;
		if (err_read_word(j, 3u, max_tries, &lo, fl_out) < 0) return -1;
		if (err_read_word(j, 4u, max_tries, &hi, fl_out) < 0) return -1;
		if (err_read_word(j, 2u, max_tries, &s2, fl_out) < 0) return -1;
		if ((s1 >> 16) == (s2 >> 16)) {
			*stat_out = s1;
			*lo_out   = lo;
			*hi_out   = hi;
			return 0;
		}
	}
	*stat_out = s2;
	*lo_out   = lo;
	*hi_out   = hi;
	return 1; /* unstable */
}

static void print_mmio_fault_details(FILE *fp, uint32_t mmio)
{
	static const char *const names[9] = {
		"M0:BootROM", "M1:OCM", "M2:UART0", "M3:SysRegs",
		"M4:SDIO", "M5:ETH", "M6:GPU", "M7:PCIe_CSR", "M8:PCIe_ECAM"
	};
	bool first = true;
	for (int i = 0; i < 9; i++) {
		bool wf = ((mmio >> i) & 1u) != 0u;
		bool rf = ((mmio >> (16 + i)) & 1u) != 0u;
		if (wf || rf) {
			fprintf(fp, "%s%s(%s%s%s)", first ? "" : ",",
				names[i], wf ? "W" : "", (wf && rf) ? "/" : "", rf ? "R" : "");
			first = false;
		}
	}
}

static const char *memerr_resp_str(uint32_t resp)
{
	switch (resp) {
	case 2u: return "SLVERR";
	case 3u: return "DECERR";
	default: return "OTHER";
	}
}

/* Bounded pre-read warning before halting a running CPU (never changes exit code) */
static void warn_errs_before_halt(jtag_ctx_t *j)
{
	const int PRE_TRIES = 50;
	uint8_t fl = 0;
	uint32_t caps = 0;
	int drc = err_detect_caps(j, PRE_TRIES, &caps, &fl);
	if (drc != 0)
		return; /* old bitstream or unreachable: proceed silently */

	uint32_t w5 = 0;
	if (err_read_word(j, 5u, PRE_TRIES, &w5, &fl) < 0)
		return;
	uint32_t soc_rst  = w5 & 1u;
	uint32_t cpu_hold = (w5 >> 1) & 1u;
	if (cpu_hold || soc_rst)
		return; /* already held */

	uint32_t mmio = 0, stat = 0, lo = 0, hi = 0;
	int mrc = err_read_mmio_consistent(j, PRE_TRIES, &mmio, &fl);
	int erc = err_read_memerr_consistent(j, PRE_TRIES, &stat, &lo, &hi, &fl);
	if (mrc < 0 || erc < 0)
		return;

	uint32_t caps_end = 0;
	if (err_read_word(j, 0u, PRE_TRIES, &caps_end, &fl) < 0 || caps_end != caps)
		return;

	uint32_t count = stat >> 16;
	uint32_t axi_err    = (fl & FLAG_AXI_ERR)    ? 1u : 0u;
	uint32_t stream_err = (fl & FLAG_STREAM_ERR) ? 1u : 0u;
	uint32_t uart_ovf   = (fl & FLAG_UART_OVF)   ? 1u : 0u;
	if (mmio != 0u || count != 0u || axi_err || stream_err || uart_ovf) {
		fprintf(stderr, "WARNING: errors present before halt: mmio_fault=0x%08x memerr_stat=0x%08x count=%u axi_err=%u stream_err=%u uart_ovf=%u\n",
			mmio, stat, count, axi_err, stream_err, uart_ovf);
	}
}

static int cmd_errs(jtag_ctx_t *j, int argc, char **argv, int argi)
{
	bool opt_clear = false;
	bool opt_held  = false;
	for (int k = argi; k < argc; k++) {
		if (strcmp(argv[k], "--clear") == 0) {
			opt_clear = true;
		} else if (strcmp(argv[k], "--held") == 0) {
			opt_held = true;
		} else {
			fprintf(stderr, "ERROR: unknown errs option: %s\n", argv[k]);
			return 2;
		}
	}
	if (opt_clear && opt_held) {
		fprintf(stderr, "ERROR: --clear and --held are mutually exclusive\n");
		return 2;
	}

	const int MAX_TRIES = 200;
	uint32_t caps = 0;
	uint8_t fl = 0;
	int drc = err_detect_caps(j, MAX_TRIES, &caps, &fl);
	if (drc == 4) {
		fprintf(stderr, "ERROR: bitstream does not support ERR_STAT / MEMERR_*\n");
		return 4;
	}
	if (drc != 0) {
		fprintf(stderr, "ERROR: JTAG link error while probing ERR_STAT\n");
		return 1;
	}

	uint32_t w5 = 0;
	if (err_read_word(j, 5u, MAX_TRIES, &w5, &fl) < 0) {
		fprintf(stderr, "ERROR: JTAG link error reading SoC reset status\n");
		return 1;
	}
	uint32_t soc_rst  = w5 & 1u;
	uint32_t cpu_hold = (w5 >> 1) & 1u;

	if (opt_clear || opt_held) {
		if (!cpu_hold) {
			fprintf(stderr, "ERROR: errs %s requires CPU to be held in reset (run 'halt' first)\n",
				opt_clear ? "--clear" : "--held");
			return 2;
		}
		if (!soc_rst) {
			bool got_rst = false;
			for (int i = 0; i < 1000; i++) {
				if (err_read_word(j, 5u, MAX_TRIES, &w5, &fl) < 0) {
					fprintf(stderr, "ERROR: JTAG link error waiting for SoC reset\n");
					return 1;
				}
				soc_rst  = w5 & 1u;
				cpu_hold = (w5 >> 1) & 1u;
				if (soc_rst) {
					got_rst = true;
					break;
				}
				poll_delay_us(100);
			}
			if (!got_rst) {
				fprintf(stderr, "ERROR: SoC reset did not assert (DDR may be stalled)\n");
				return 1;
			}
		}
	}

	uint32_t mmio = 0, stat = 0, lo = 0, hi = 0;
	bool unstable = false;

	if (opt_clear) {
		/* Read LO/HI before clear (for display if pre-clear VALID=1), then single-shot clear */
		if (err_read_word(j, 3u, MAX_TRIES, &lo, &fl) < 0 ||
		    err_read_word(j, 4u, MAX_TRIES, &hi, &fl) < 0) {
			fprintf(stderr, "ERROR: JTAG link error reading MEMERR address\n");
			return 1;
		}

		/* Single-shot clear: send ERR_STAT(0x434C0002) EXACTLY ONCE */
		uint32_t dummy = 0;
		if (err_scan(j, CMD_ERR_STAT, (ERR_CLR_MAGIC << 16) | 2u, &fl, &dummy) < 0) {
			fprintf(stderr, "ERROR: JTAG link error sending MEMERR clear\n");
			return 1;
		}
		/* Wait busy==0 with NOP, then fetch pre-clear STAT with GET_DATA x2 */
		uint32_t magic = 0;
		if (err_wait_busy_clear_nop(j, MAX_TRIES, &fl, &magic) < 0) {
			fprintf(stderr, "ERROR: JTAG link error waiting after MEMERR clear\n");
			return 1;
		}
		if (err_scan(j, CMD_GET_DATA, 0u, &fl, &dummy) < 0 ||
		    err_scan(j, CMD_GET_DATA, 0u, &fl, &stat) < 0) {
			fprintf(stderr, "ERROR: JTAG link error reading pre-clear MEMERR_STAT\n");
			return 1;
		}
		/* Verify cleared with a plain Word 2 read (no clear magic) */
		uint32_t post_stat = 0;
		if (err_read_word(j, 2u, MAX_TRIES, &post_stat, &fl) < 0) {
			fprintf(stderr, "ERROR: JTAG link error verifying MEMERR clear\n");
			return 1;
		}
		/* Trailing Word 0 consistency check */
		uint32_t caps_end = 0;
		if (err_read_word(j, 0u, MAX_TRIES, &caps_end, &fl) < 0 || caps_end != caps) {
			fprintf(stderr, "ERROR: JTAG link integrity check failed (CAPS mismatch)\n");
			return 1;
		}
		/* Trailing Word 5 consistency check (detect mid-clear reset/hold state change) */
		uint32_t w5_end = 0;
		if (err_read_word(j, 5u, MAX_TRIES, &w5_end, &fl) < 0) {
			fprintf(stderr, "ERROR: JTAG link error re-reading SoC reset status\n");
			return 1;
		}
		if (w5_end != w5) {
			fprintf(stderr, "ERROR: SoC reset/hold state changed during clear (word5 0x%08x -> 0x%08x)\n",
				w5, w5_end);
			return 1;
		}

		uint32_t pre_count  = stat >> 16;
		uint32_t axi_err    = (fl & FLAG_AXI_ERR)    ? 1u : 0u;
		uint32_t stream_err = (fl & FLAG_STREAM_ERR) ? 1u : 0u;
		uint32_t uart_ovf   = (fl & FLAG_UART_OVF)   ? 1u : 0u;

		printf("caps=0x%08x mmio_fault=n/a (cpu held) memerr_stat=0x%08x count=%u cpu_hold=%u soc_rst=%u axi_err=%u stream_err=%u uart_ovf=%u\n",
			caps, stat, pre_count, cpu_hold, soc_rst, axi_err, stream_err, uart_ovf);
		if ((stat & 1u) != 0u) {
			uint64_t addr = ((uint64_t)(hi & 0xFu) << 32) | (uint64_t)(lo & ~0x3Fu);
			printf("  pre-clear memerr: addr=0x%09llx kind=%s resp=%s%s\n",
				(unsigned long long)addr,
				((stat >> 4) & 1u) ? "refill" : "writeback",
				memerr_resp_str((stat >> 8) & 3u),
				(pre_count == 0xFFFFu) ? " (addr approximate: count saturated)" : "");
		}
		if (post_stat != 0u || axi_err || stream_err || uart_ovf)
			return 3;
		return 0;
	}

	/* Normal errs or errs --held */
	if (!soc_rst) {
		int mrc = err_read_mmio_consistent(j, MAX_TRIES, &mmio, &fl);
		if (mrc < 0) {
			fprintf(stderr, "ERROR: JTAG link error reading MMIO_FAULT\n");
			return 1;
		}
		if (mrc > 0)
			unstable = true;
	}
	int erc = err_read_memerr_consistent(j, MAX_TRIES, &stat, &lo, &hi, &fl);
	if (erc < 0) {
		fprintf(stderr, "ERROR: JTAG link error reading MEMERR_*\n");
		return 1;
	}
	if (erc > 0)
		unstable = true;

	/* Trailing Word 0 consistency check */
	uint32_t caps_end = 0;
	if (err_read_word(j, 0u, MAX_TRIES, &caps_end, &fl) < 0 || caps_end != caps) {
		fprintf(stderr, "ERROR: JTAG link integrity check failed (CAPS mismatch)\n");
		return 1;
	}
	/* Trailing Word 5 consistency check (detect peripheral reset or hold-state change mid-read) */
	uint32_t w5_end = 0;
	if (err_read_word(j, 5u, MAX_TRIES, &w5_end, &fl) < 0) {
		fprintf(stderr, "ERROR: JTAG link error re-reading SoC reset status\n");
		return 1;
	}
	if (w5_end != w5) {
		fprintf(stderr, "ERROR: SoC reset/hold state changed during read (word5 0x%08x -> 0x%08x; possible peripheral reset)\n",
			w5, w5_end);
		return 1;
	}

	uint32_t count      = stat >> 16;
	uint32_t axi_err    = (fl & FLAG_AXI_ERR)    ? 1u : 0u;
	uint32_t stream_err = (fl & FLAG_STREAM_ERR) ? 1u : 0u;
	uint32_t uart_ovf   = (fl & FLAG_UART_OVF)   ? 1u : 0u;

	if (soc_rst) {
		printf("caps=0x%08x mmio_fault=n/a (cpu held) memerr_stat=0x%08x count=%u cpu_hold=%u soc_rst=%u axi_err=%u stream_err=%u uart_ovf=%u\n",
			caps, stat, count, cpu_hold, soc_rst, axi_err, stream_err, uart_ovf);
	} else if (cpu_hold) {
		printf("caps=0x%08x mmio_fault=0x%08x (halt pending) memerr_stat=0x%08x count=%u cpu_hold=%u soc_rst=%u axi_err=%u stream_err=%u uart_ovf=%u\n",
			caps, mmio, stat, count, cpu_hold, soc_rst, axi_err, stream_err, uart_ovf);
	} else {
		printf("caps=0x%08x mmio_fault=0x%08x memerr_stat=0x%08x count=%u cpu_hold=%u soc_rst=%u axi_err=%u stream_err=%u uart_ovf=%u\n",
			caps, mmio, stat, count, cpu_hold, soc_rst, axi_err, stream_err, uart_ovf);
	}

	if (unstable)
		printf("  WARNING: registers changed during read (showing last values)\n");

	bool has_memerr = ((stat & 1u) != 0u) || (count > 0u);
	bool has_mmio   = (!soc_rst && mmio != 0u);
	if (has_memerr || has_mmio) {
		printf("  details:");
		if ((stat & 1u) != 0u) {
			uint64_t addr = ((uint64_t)(hi & 0xFu) << 32) | (uint64_t)(lo & ~0x3Fu);
			printf(" memerr_addr=0x%09llx kind=%s resp=%s%s",
				(unsigned long long)addr,
				((stat >> 4) & 1u) ? "refill" : "writeback",
				memerr_resp_str((stat >> 8) & 3u),
				(count == 0xFFFFu) ? " (addr approximate)" : "");
		}
		if (has_mmio) {
			printf(" mmio=");
			print_mmio_fault_details(stdout, mmio);
		}
		printf("\n");
	}

	/* Exit code priority: 1 > 4 > 3 > 5 > 0 */
	if (unstable)
		return 1;
	if (count > 0u || has_mmio || axi_err || stream_err || uart_ovf)
		return 3;
	if (!opt_held && (cpu_hold || soc_rst))
		return 5;
	return 0;
}

static int jtag_set_ctrl_verified(jtag_ctx_t *j, uint32_t ctrl_arg, bool expect_hold, const char *ctx_name)
{
	uint8_t fl = 0;
	uint32_t magic = 0;
	/* Wait busy==0 BEFORE SET_CTRL so SET_CTRL is never silently dropped */
	if (err_wait_busy_clear_nop(j, 1000, &fl, &magic) < 0 || magic != MAGIC_ID) {
		fprintf(stderr, "ERROR [%s]: JTAG bridge busy or link invalid before SET_CTRL\n", ctx_name);
		return -1;
	}
	uint32_t data = 0;
	if (jtag_cmd(j, CMD_SET_CTRL, ctrl_arg, &fl, &data) < 0)
		return -1;
	if (jtag_wait_idle_and_check(j, ctx_name) < 0)
		return -1;
	/* Overwrite TCK-domain req_op_t with a benign read-only op so a subsequent
	 * peripheral reset cannot replay OP_CTRL (e.g. un-halting the CPU). */
	if (jtag_cmd(j, CMD_UART_STAT, 0u, &fl, &data) < 0 ||
	    jtag_wait_idle_and_check(j, ctx_name) < 0)
		return -1;
	/* Verify cpu_hold flag matches desired state */
	if (jtag_check_status(j, &fl, &magic) < 0 || (fl & FLAG_SIG) == 0 || magic != MAGIC_ID) {
		fprintf(stderr, "ERROR [%s]: failed to verify status after SET_CTRL\n", ctx_name);
		return -1;
	}
	bool got_hold = (fl & FLAG_CPU_HOLD) != 0u;
	if (got_hold != expect_hold) {
		fprintf(stderr, "ERROR [%s]: cpu_hold=%u after SET_CTRL (expected %u)\n",
			ctx_name, got_hold ? 1u : 0u, expect_hold ? 1u : 0u);
		return -1;
	}
	return 0;
}

typedef struct {
	bool     has_err_stat;
	uint32_t caps;
	uint32_t w5_before;
	bool     cpu_hold_before;
} reset_guard_t;

static int reset_guard_begin(jtag_ctx_t *j, const char *ctx_name, reset_guard_t *g)
{
	memset(g, 0, sizeof(*g));
	uint8_t fl = 0;
	uint32_t magic = 0;
	const int MAX_TRIES = 200;

	int drc = err_detect_caps(j, MAX_TRIES, &g->caps, &fl);
	if (drc == 1) {
		fprintf(stderr, "ERROR [%s]: JTAG link error or peripheral reset during pre-command probe\n",
			ctx_name);
		return -1;
	}
	if (drc == 0) {
		g->has_err_stat = true;
		if (err_read_word(j, 5u, MAX_TRIES, &g->w5_before, &fl) < 0) {
			fprintf(stderr, "ERROR [%s]: JTAG link error reading SoC reset status\n", ctx_name);
			return -1;
		}
		/* Prime rdata32_p with non-zero CAPS (0x00000003) as a peripheral-reset canary.
		 * Neither OP_WRITE32 nor OP_UART_RX_PUSH modifies rdata32_p, while !rst_n clears it to 0. */
		uint32_t caps_prime = 0;
		if (err_read_word(j, 0u, MAX_TRIES, &caps_prime, &fl) < 0 || caps_prime != g->caps) {
			fprintf(stderr, "ERROR [%s]: peripheral reset or link error while priming reset canary\n",
				ctx_name);
			return -1;
		}
		g->cpu_hold_before = (fl & FLAG_CPU_HOLD) != 0u;
		return 0;
	}

	/* Bitstream without ERR_STAT: still enforce idle pre-check and cpu_hold tracking */
	g->has_err_stat = false;
	if (jtag_wait_idle_and_check(j, ctx_name) < 0)
		return -1;
	if (jtag_check_status(j, &fl, &magic) < 0 || (fl & FLAG_SIG) == 0 || magic != MAGIC_ID) {
		fprintf(stderr, "ERROR [%s]: invalid JTAG link status before command\n", ctx_name);
		return -1;
	}
	g->cpu_hold_before = (fl & FLAG_CPU_HOLD) != 0u;
	return 0;
}

static int reset_guard_check_pre_issue(const reset_guard_t *g, uint8_t fl, uint32_t data,
	const char *ctx_name)
{
	if ((fl & FLAG_SIG) == 0) {
		fprintf(stderr, "ERROR [%s]: invalid JTAG link signature (flags=0x%02x); completion cannot be verified (not retried)\n",
			ctx_name, fl);
		return -1;
	}
	if ((fl & FLAG_BUSY) != 0) {
		fprintf(stderr, "ERROR [%s]: JTAG bridge busy before command issue (flags=0x%02x); completion is uncertain and cannot be verified (not retried)\n",
			ctx_name, fl);
		return -1;
	}
	bool cur_hold = (fl & FLAG_CPU_HOLD) != 0u;
	if (cur_hold != g->cpu_hold_before) {
		fprintf(stderr, "ERROR [%s]: CPU hold state changed before command issue (%u -> %u; possible peripheral reset); completion is uncertain and cannot be verified (not retried)\n",
			ctx_name, g->cpu_hold_before ? 1u : 0u, cur_hold ? 1u : 0u);
		return -1;
	}
	if (g->has_err_stat && data != g->caps) {
		fprintf(stderr, "ERROR [%s]: peripheral reset detected before command issue (canary 0x%08x -> 0x%08x); completion is uncertain and cannot be verified (not retried)\n",
			ctx_name, g->caps, data);
		return -1;
	}
	return 0;
}

static int reset_guard_check_canary_post(jtag_ctx_t *j, const reset_guard_t *g, const char *ctx_name)
{
	uint8_t fl = 0;
	uint32_t data = 0;
	if (g->has_err_stat) {
		if (jtag_cmd(j, CMD_GET_DATA, 0u, &fl, &data) < 0 ||
		    jtag_cmd(j, CMD_GET_DATA, 0u, &fl, &data) < 0)
			return -1;
		if ((fl & FLAG_SIG) == 0) {
			fprintf(stderr, "ERROR [%s]: invalid JTAG link signature after command (flags=0x%02x); completion cannot be verified (not retried)\n",
				ctx_name, fl);
			return -1;
		}
		if (data != g->caps) {
			fprintf(stderr, "ERROR [%s]: peripheral reset overlapped command (canary 0x%08x -> 0x%08x); completion is uncertain and cannot be verified (not retried)\n",
				ctx_name, g->caps, data);
			return -1;
		}
		bool cur_hold = (fl & FLAG_CPU_HOLD) != 0u;
		if (cur_hold != g->cpu_hold_before) {
			fprintf(stderr, "ERROR [%s]: CPU hold state changed during command (%u -> %u; possible peripheral reset); completion is uncertain and cannot be verified (not retried)\n",
				ctx_name, g->cpu_hold_before ? 1u : 0u, cur_hold ? 1u : 0u);
			return -1;
		}
		return 0;
	}

	uint32_t magic = 0;
	if (jtag_check_status(j, &fl, &magic) < 0 || (fl & FLAG_SIG) == 0 || magic != MAGIC_ID) {
		fprintf(stderr, "ERROR [%s]: invalid JTAG link status after command; completion cannot be verified (not retried)\n",
			ctx_name);
		return -1;
	}
	bool cur_hold = (fl & FLAG_CPU_HOLD) != 0u;
	if (cur_hold != g->cpu_hold_before) {
		fprintf(stderr, "ERROR [%s]: CPU hold state changed during command (%u -> %u; possible peripheral reset); completion is uncertain and cannot be verified (not retried)\n",
			ctx_name, g->cpu_hold_before ? 1u : 0u, cur_hold ? 1u : 0u);
		return -1;
	}
	return 0;
}

static int reset_guard_check_w5_post(jtag_ctx_t *j, const reset_guard_t *g, const char *ctx_name)
{
	if (!g->has_err_stat)
		return 0;
	uint8_t fl = 0;
	uint32_t w5_after = 0;
	if (err_read_word(j, 5u, 200, &w5_after, &fl) < 0) {
		fprintf(stderr, "ERROR [%s]: JTAG link error re-reading SoC reset status; completion cannot be verified (not retried)\n",
			ctx_name);
		return -1;
	}
	if (w5_after != g->w5_before) {
		fprintf(stderr, "ERROR [%s]: SoC reset/hold state changed during command (word5 0x%08x -> 0x%08x; possible peripheral reset); completion is uncertain and cannot be verified (not retried)\n",
			ctx_name, g->w5_before, w5_after);
		return -1;
	}
	return 0;
}

static int cmd_poke(jtag_ctx_t *j, uint32_t addr, uint32_t val)
{
	reset_guard_t g;
	if (reset_guard_begin(j, "poke", &g) < 0)
		return 1;

	uint8_t fl = 0;
	uint32_t data = 0;
	if (jtag_cmd(j, CMD_SET_ADDR, addr, &fl, &data) < 0 ||
	    reset_guard_check_pre_issue(&g, fl, data, "poke") < 0)
		return 1;
	if (jtag_cmd(j, CMD_WRITE32, val, &fl, &data) < 0 ||
	    reset_guard_check_pre_issue(&g, fl, data, "poke") < 0)
		return 1;
	if (jtag_wait_idle_and_check(j, "poke") < 0)
		return 1;
	if (reset_guard_check_canary_post(j, &g, "poke") < 0)
		return 1;
	if (reset_guard_check_w5_post(j, &g, "poke") < 0)
		return 1;
	return 0;
}

static int cmd_peek(jtag_ctx_t *j, uint32_t addr, uint32_t *val_out)
{
	reset_guard_t g;
	if (reset_guard_begin(j, "peek", &g) < 0)
		return 1;

	uint8_t fl = 0;
	uint32_t data = 0;
	if (jtag_cmd(j, CMD_SET_ADDR, addr, &fl, &data) < 0 ||
	    reset_guard_check_pre_issue(&g, fl, data, "peek") < 0)
		return 1;
	if (jtag_cmd(j, CMD_READ32, 0u, &fl, &data) < 0 ||
	    reset_guard_check_pre_issue(&g, fl, data, "peek") < 0)
		return 1;
	if (jtag_wait_idle_and_check(j, "peek") < 0)
		return 1;
	if (jtag_cmd(j, CMD_GET_DATA, 0u, &fl, &data) < 0 ||
	    jtag_cmd(j, CMD_GET_DATA, 0u, &fl, &data) < 0)
		return 1;
	if ((fl & FLAG_SIG) == 0) {
		fprintf(stderr, "ERROR [peek]: invalid JTAG link signature reading data (flags=0x%02x)\n", fl);
		return 1;
	}
	bool cur_hold = (fl & FLAG_CPU_HOLD) != 0u;
	if (cur_hold != g.cpu_hold_before) {
		fprintf(stderr, "ERROR [peek]: CPU hold state changed during peek (%u -> %u; possible peripheral reset); read result cannot be verified\n",
			g.cpu_hold_before ? 1u : 0u, cur_hold ? 1u : 0u);
		return 1;
	}
	uint32_t val = data;

	if (reset_guard_check_w5_post(j, &g, "peek") < 0)
		return 1;
	if (g.has_err_stat) {
		uint32_t caps_after = 0;
		if (err_read_word(j, 0u, 200, &caps_after, &fl) < 0 || caps_after != g.caps) {
			fprintf(stderr, "ERROR [peek]: JTAG link integrity check failed (CAPS mismatch)\n");
			return 1;
		}
	}

	/* While CPU is already held (cpu_hold=1), a peripheral reset clears rdata32_p to 0
	 * without changing word5 (0x3). Cross-check a 0x00000000 DDR4 read once (read-only)
	 * and fail on mismatch rather than silently returning the second value. */
	if (val == 0u && (g.cpu_hold_before || (g.has_err_stat && g.w5_before == 3u))) {
		uint32_t val2 = 0;
		if (jtag_cmd(j, CMD_SET_ADDR, addr, &fl, &data) < 0 ||
		    reset_guard_check_pre_issue(&g, fl, data, "peek") < 0 ||
		    jtag_cmd(j, CMD_READ32, 0u, &fl, &data) < 0 ||
		    reset_guard_check_pre_issue(&g, fl, data, "peek") < 0 ||
		    jtag_wait_idle_and_check(j, "peek") < 0 ||
		    jtag_cmd(j, CMD_GET_DATA, 0u, &fl, &data) < 0 ||
		    jtag_cmd(j, CMD_GET_DATA, 0u, &fl, &val2) < 0)
			return 1;
		if ((fl & FLAG_SIG) == 0 || ((fl & FLAG_CPU_HOLD) != 0u) != g.cpu_hold_before) {
			fprintf(stderr, "ERROR [peek]: JTAG link or hold state unstable during zero-read cross-check\n");
			return 1;
		}
		if (reset_guard_check_w5_post(j, &g, "peek") < 0)
			return 1;
		if (val2 != 0u) {
			fprintf(stderr, "ERROR [peek]: read value changed (0x00000000 -> 0x%08x; peripheral reset overlapped peek); read result cannot be verified\n",
				val2);
			return 1;
		}
	}

	*val_out = val;
	return 0;
}

static int cmd_uart_tx(jtag_ctx_t *j, const char *s)
{
	if (s[0] == '\0')
		return 0;

	reset_guard_t g;
	if (reset_guard_begin(j, "uart-tx", &g) < 0)
		return 1;

	uint8_t fl = 0;
	uint32_t data = 0;
	for (size_t i = 0; s[i] != '\0'; i++) {
		if (jtag_cmd(j, CMD_UART_RX_PUSH, (uint8_t)s[i], &fl, &data) < 0 ||
		    reset_guard_check_pre_issue(&g, fl, data, "uart-tx") < 0) {
			fprintf(stderr, "ERROR [uart-tx]: aborted at byte %zu (not retried)\n", i);
			return 1;
		}
		if (jtag_wait_idle_and_check(j, "uart-tx") < 0) {
			fprintf(stderr, "ERROR [uart-tx]: aborted at byte %zu (not retried)\n", i);
			return 1;
		}
		if (reset_guard_check_canary_post(j, &g, "uart-tx") < 0) {
			fprintf(stderr, "ERROR [uart-tx]: aborted at byte %zu (not retried)\n", i);
			return 1;
		}
	}
	if (reset_guard_check_w5_post(j, &g, "uart-tx") < 0)
		return 1;
	return 0;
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

	/* Pre-validate sd-write CLI args (including mandatory --yes-overwrite-sd and --expect-capacity)
	 * BEFORE opening JTAG so missing safety flags send zero traffic over JTAG. */
	sd_write_args_t sd_wr_args;
	memset(&sd_wr_args, 0, sizeof(sd_wr_args));
	if (strcmp(cmd, "sd-write") == 0) {
		int prc = parse_sd_write_args(argc, argv, argi, &sd_wr_args);
		if (prc != 0)
			return prc;
	}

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
	} else if (strcmp(cmd, "errs") == 0) {
		rc = cmd_errs(&j, argc, argv, argi);
	} else if (strcmp(cmd, "halt") == 0 || strcmp(cmd, "run") == 0 || strcmp(cmd, "reset-run") == 0) {
		bool boot_rom = (argi < argc && strcmp(argv[argi], "--boot-rom") == 0);
		uint32_t bddr = boot_rom ? 0u : (1u << 3);
		if (strcmp(cmd, "halt") == 0 || strcmp(cmd, "reset-run") == 0) {
			warn_errs_before_halt(&j);
			if (jtag_set_ctrl_verified(&j, bddr | 0x05u, true, "halt") < 0)
				rc = 1;
		}
		if (rc == 0 && (strcmp(cmd, "run") == 0 || strcmp(cmd, "reset-run") == 0)) {
			if (jtag_set_ctrl_verified(&j, bddr | 0x04u, false, "run") < 0)
				rc = 1;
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
		rc = cmd_poke(&j, addr, val);
	} else if (strcmp(cmd, "peek") == 0) {
		if (argi + 1 > argc) { usage(argv[0]); rc = 2; goto out; }
		uint64_t raw_addr = strtoull(argv[argi], NULL, 0);
		uint32_t addr     = 0;
		if ((raw_addr & 3ULL) != 0 || parse_ddr_range(raw_addr, 4ULL, &addr) < 0) {
			fprintf(stderr, "ERROR: peek address must be 4-byte aligned within 1 GiB DDR4\n");
			rc = 2; goto out;
		}
		uint32_t val = 0;
		rc = cmd_peek(&j, addr, &val);
		if (rc == 0)
			printf("0x%08x\n", val);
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
			if (!fp) {
				perror(path);
				rc = 1;
			} else {
				if (fwrite(buf, 1, len, fp) != len || fflush(fp) != 0) {
					perror(path);
					rc = 1;
				}
				if (fclose(fp) != 0) {
					if (rc == 0) perror(path);
					rc = 1;
				}
				if (rc == 0) {
					printf("Read %zu bytes from 0x%08x in %.3f s (%.2f MB/s)\n",
						len, addr, dt, ((double)pad_len / (1024.0 * 1024.0)) / (dt > 1e-6 ? dt : 1e-6));
				}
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
		rc = cmd_uart_tx(&j, argv[argi]);
	} else if (strcmp(cmd, "sd-read") == 0) {
		rc = cmd_sd_read(&j, argc, argv, argi);
	} else if (strcmp(cmd, "sd-write") == 0) {
		rc = cmd_sd_write(&j, &sd_wr_args);
	} else {
		fprintf(stderr, "Unknown command: %s\n", cmd);
		usage(argv[0]);
		rc = 2;
	}

out:
	jtag_close(&j);
	return rc;
}
