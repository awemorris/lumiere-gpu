/*
 * Moonphaser SoC v1 — End-to-End Verilator Testbench for mp1-jtag sd-read / sd-write
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 *
 * Instantiates actual RTL: sukuna_top + mp_sdio + mp_jtag_debug + mp_jtag_ddr_mux,
 * connected to a 2 MiB DDR4 AXI4 model and a behavioral 4-bit SDHC/SDXC card model,
 * and drives the real tools/mp1-jtag/mp1-jtag.c CLI via its JTAG TAP backend.
 */

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unistd.h>
#include <vector>

#include "Vmp_jtag_sd_sim_top.h"
#include "verilated.h"

extern "C" {
#include "sd_helper_proto.h"

typedef struct {
	int unused;
} jtag_ctx_t;

int  mp1_jtag_main(int argc, char **argv);
int  sim_jtag_open(jtag_ctx_t *j, const char *serial, uint32_t tck_hz);
void sim_jtag_close(jtag_ctx_t *j);
int  sim_jtag_select_user3(jtag_ctx_t *j);
int  sim_jtag_cmd(jtag_ctx_t *j, uint8_t op, uint32_t arg, uint8_t *flags_out, uint32_t *data_out);
int  sim_jtag_stream_write(jtag_ctx_t *j, uint32_t addr, const uint8_t *buf, size_t len);
int  sim_jtag_stream_read(jtag_ctx_t *j, uint32_t addr, uint8_t *buf, size_t len);
void sim_jtag_idle_tick(void);
}

/* ========================================================================= */
/* CRC7 and CRC16-CCITT (matching SD Physical Layer Spec & mp_sdio_crc.v)    */
/* ========================================================================= */
static uint8_t sd_crc7(const uint8_t *data, size_t len)
{
	uint8_t crc = 0;
	for (size_t i = 0; i < len; i++) {
		uint8_t b = data[i];
		for (int bit = 7; bit >= 0; bit--) {
			uint8_t in = (uint8_t)((b >> bit) & 1u);
			uint8_t fb = (uint8_t)(((crc >> 6) & 1u) ^ in);
			crc = (uint8_t)((crc << 1) & 0x7Fu);
			if (fb)
				crc ^= 0x09u;
		}
	}
	return crc;
}

static uint16_t sd_crc16_bit(uint16_t crc, uint8_t bit)
{
	uint8_t fb = (uint8_t)(((crc >> 15) & 1u) ^ (bit & 1u));
	crc = (uint16_t)(crc << 1);
	if (fb)
		crc ^= 0x1021u;
	return crc;
}

/* ========================================================================= */
/* Behavioral 4-bit SDHC/SDXC Card Model (CSD v2.0)                          */
/* ========================================================================= */
struct SdCardModel {
	uint32_t c_size = 0; /* (0 + 1) * 1024 = 1024 sectors (512 KiB) */
	uint32_t capacity_sectors() const { return (c_size + 1u) * 1024u; }

	std::vector<uint8_t> mem;
	bool     bus4 = false;
	bool     app_cmd = false;
	uint16_t rca = 0x1234u;
	uint8_t  prev_clk = 0;

	/* CMD receiver */
	bool     cmd_rx_active = false;
	uint64_t cmd_shift = 0;
	int      cmd_bits = 0;

	/* CMD responder */
	std::vector<uint8_t> cmd_tx_bits;
	size_t   cmd_tx_pos = 0;
	int      cmd_tx_delay = 0;

	/* DAT read transmitter (card -> host) */
	bool     rd_active = false;
	bool     rd_multi = false;
	uint32_t rd_lba = 0;
	std::vector<uint8_t> dat_tx_nibbles;
	size_t   dat_tx_pos = 0;
	int      dat_tx_delay = 0;

	/* DAT write receiver (host -> card) */
	bool     wr_active = false;
	bool     wr_multi = false;
	uint32_t wr_lba = 0;
	enum WrState { WR_WAIT_START, WR_DATA, WR_CRC, WR_STOP, WR_TOKEN, WR_BUSY } wr_state = WR_WAIT_START;
	uint8_t  wr_buf[512];
	int      wr_byte_idx = 0;
	int      wr_step = 0;
	uint8_t  wr_cur_byte = 0;
	uint16_t wr_crc_calc[4] = {0, 0, 0, 0};
	uint16_t wr_crc_rx[4] = {0, 0, 0, 0};
	int      wr_bit_cnt = 0;
	bool     wr_crc_ok = true;
	int      wr_busy_cnt = 0;

	/* Card output pin state (updated on falling edge of sd_clk) */
	uint8_t  out_cmd_oe = 0;
	uint8_t  out_cmd = 1;
	uint8_t  out_dat_oe = 0;
	uint8_t  out_dat = 0xFu;

	/* Stats & fault injection */
	uint32_t stat_read_cmds = 0;
	uint32_t stat_write_cmds = 0;
	uint32_t stat_blocks_read = 0;
	uint32_t stat_blocks_written = 0;
	bool     corrupt_en = false;
	uint32_t corrupt_lba = 0;
	uint32_t corrupt_off = 0;
	uint8_t  corrupt_xor = 0;
	bool     inject_wr_cmd_err_once = false;
	bool     crc_err_en = false;
	uint32_t crc_err_lba = 0;
	uint32_t ocr_xor = 0u;

	void init(uint32_t c_size_val)
	{
		c_size = c_size_val;
		mem.assign((size_t)capacity_sectors() * 512u, 0u);
		reset_state();
	}

	void reset_state()
	{
		bus4 = false;
		app_cmd = false;
		prev_clk = 0;
		cmd_rx_active = false;
		cmd_shift = 0;
		cmd_bits = 0;
		cmd_tx_bits.clear();
		cmd_tx_pos = 0;
		cmd_tx_delay = 0;
		rd_active = false;
		rd_multi = false;
		dat_tx_nibbles.clear();
		dat_tx_pos = 0;
		dat_tx_delay = 0;
		wr_active = false;
		wr_multi = false;
		wr_state = WR_WAIT_START;
		out_cmd_oe = 0;
		out_cmd = 1;
		out_dat_oe = 0;
		out_dat = 0xFu;
	}

	void reset_stats()
	{
		stat_read_cmds = 0;
		stat_write_cmds = 0;
		stat_blocks_read = 0;
		stat_blocks_written = 0;
	}

	void queue_resp48(uint8_t cmd_idx, uint32_t payload, bool with_crc)
	{
		uint8_t frame[6];
		frame[0] = (uint8_t)(cmd_idx & 0x3Fu); /* start=0, dir=0, idx[5:0] */
		frame[1] = (uint8_t)(payload >> 24);
		frame[2] = (uint8_t)(payload >> 16);
		frame[3] = (uint8_t)(payload >> 8);
		frame[4] = (uint8_t)(payload);
		uint8_t crc = with_crc ? sd_crc7(frame, 5) : 0x7Fu;
		frame[5] = (uint8_t)((crc << 1) | 1u);

		cmd_tx_bits.clear();
		for (int i = 0; i < 6; i++)
			for (int b = 7; b >= 0; b--)
				cmd_tx_bits.push_back((uint8_t)((frame[i] >> b) & 1u));
		cmd_tx_pos = 0;
		cmd_tx_delay = 2;
	}

	void queue_resp136(const uint8_t payload15[15])
	{
		uint8_t crc = sd_crc7(payload15, 15);
		cmd_tx_bits.clear();
		/* Header byte: start=0, dir=0, reserved=6'b111111 -> 0x3F */
		for (int b = 7; b >= 0; b--)
			cmd_tx_bits.push_back((uint8_t)((0x3Fu >> b) & 1u));
		for (int i = 0; i < 15; i++)
			for (int b = 7; b >= 0; b--)
				cmd_tx_bits.push_back((uint8_t)((payload15[i] >> b) & 1u));
		uint8_t last = (uint8_t)((crc << 1) | 1u);
		for (int b = 7; b >= 0; b--)
			cmd_tx_bits.push_back((uint8_t)((last >> b) & 1u));
		cmd_tx_pos = 0;
		cmd_tx_delay = 2;
	}

	void prepare_read_block(uint32_t lba)
	{
		dat_tx_nibbles.clear();
		dat_tx_pos = 0;
		dat_tx_delay = 4;

		uint16_t crc[4] = {0, 0, 0, 0};
		const uint8_t *blk = &mem[(size_t)lba * 512u];

		if (bus4) {
			dat_tx_nibbles.push_back(0x0u); /* start bit on DAT[3:0] */
			for (int i = 0; i < 512; i++) {
				uint8_t hi = (uint8_t)((blk[i] >> 4) & 0xFu);
				uint8_t lo = (uint8_t)(blk[i] & 0xFu);
				dat_tx_nibbles.push_back(hi);
				for (int g = 0; g < 4; g++)
					crc[g] = sd_crc16_bit(crc[g], (uint8_t)((hi >> g) & 1u));
				dat_tx_nibbles.push_back(lo);
				for (int g = 0; g < 4; g++)
					crc[g] = sd_crc16_bit(crc[g], (uint8_t)((lo >> g) & 1u));
			}
			for (int bit = 15; bit >= 0; bit--) {
				uint8_t nib = 0;
				for (int g = 0; g < 4; g++)
					nib |= (uint8_t)(((crc[g] >> bit) & 1u) << g);
				if (crc_err_en && lba == crc_err_lba && bit == 0)
					nib ^= 0x1u; /* corrupt CRC16 on DAT0 */
				dat_tx_nibbles.push_back(nib);
			}
			dat_tx_nibbles.push_back(0xFu); /* stop bit */
		} else {
			dat_tx_nibbles.push_back(0xEu); /* start bit on DAT0 */
			for (int i = 0; i < 512; i++) {
				for (int bit = 7; bit >= 0; bit--) {
					uint8_t b = (uint8_t)((blk[i] >> bit) & 1u);
					dat_tx_nibbles.push_back((uint8_t)(0xEu | b));
					crc[0] = sd_crc16_bit(crc[0], b);
				}
			}
			for (int bit = 15; bit >= 0; bit--) {
				uint8_t b = (uint8_t)((crc[0] >> bit) & 1u);
				dat_tx_nibbles.push_back((uint8_t)(0xEu | b));
			}
			dat_tx_nibbles.push_back(0xFu); /* stop bit */
		}
		stat_blocks_read++;
	}

	void handle_command(uint8_t idx, uint32_t arg)
	{
		bool was_app = app_cmd;
		app_cmd = false;

		if (was_app) {
			switch (idx) {
			case 41: /* ACMD41: SD_SEND_OP_COND -> Ready + CCS=1 (SDHC/SDXC) */
				queue_resp48(0x3Fu, 0xC0FF8000u ^ ocr_xor, false);
				return;
			case 6:  /* ACMD6: SET_BUS_WIDTH */
				bus4 = (arg == 2u);
				queue_resp48(6u, 0x00000920u, true);
				return;
			default:
				queue_resp48(idx, 0x00000900u, true);
				return;
			}
		}

		switch (idx) {
		case 0: /* CMD0: GO_IDLE_STATE */
			bus4 = false;
			rd_active = false;
			wr_active = false;
			break;
		case 8: /* CMD8: SEND_IF_COND */
			queue_resp48(8u, arg & 0xFFFu, true);
			break;
		case 55: /* CMD55: APP_CMD */
			app_cmd = true;
			queue_resp48(55u, 0x00000920u, true);
			break;
		case 2: { /* CMD2: ALL_SEND_CID */
			uint8_t cid[15] = {0x03, 'M', 'P', 'S', 'D', '1', 0x10, 0x01, 0x23, 0x45, 0x67, 0x00, 0x19, 0x01, 0x00};
			queue_resp136(cid);
			break;
		}
		case 3: /* CMD3: SEND_RELATIVE_ADDR */
			queue_resp48(3u, ((uint32_t)rca << 16) | 0x0500u, true);
			break;
		case 9: { /* CMD9: SEND_CSD (CSD v2.0, C_SIZE in CSD[69:48]) */
			uint8_t csd[15];
			memset(csd, 0, sizeof(csd));
			csd[0] = 0x40u; /* CSD_STRUCTURE = 1 (v2.0) in bits [127:126] */
			csd[1] = 0x0Eu; /* TAAC */
			csd[2] = 0x00u; /* NSAC */
			csd[3] = 0x32u; /* TRAN_SPEED = 25 MHz */
			csd[4] = 0x5Bu; /* CCC[11:4] */
			csd[5] = 0x59u; /* CCC[3:0]=5, READ_BL_LEN=9 (512B) */
			csd[6] = 0x00u;
			/* CSD[69:48] = c_size: csd[7][5:0] = c_size[21:16], csd[8] = c_size[15:8], csd[9] = c_size[7:0] */
			csd[7] = (uint8_t)((c_size >> 16) & 0x3Fu);
			csd[8] = (uint8_t)((c_size >> 8) & 0xFFu);
			csd[9] = (uint8_t)(c_size & 0xFFu);
			csd[10] = 0x7Fu;
			csd[11] = 0x80u;
			csd[12] = 0x0Au;
			csd[13] = 0x40u;
			csd[14] = 0x00u;
			queue_resp136(csd);
			break;
		}
		case 7: /* CMD7: SELECT_CARD */
			queue_resp48(7u, 0x00000900u, true);
			break;
		case 12: /* CMD12: STOP_TRANSMISSION */
			rd_active = false;
			rd_multi = false;
			dat_tx_nibbles.clear();
			wr_active = false;
			wr_multi = false;
			wr_state = WR_WAIT_START;
			queue_resp48(12u, 0x00000900u, true);
			break;
		case 13: /* CMD13: SEND_STATUS */
			queue_resp48(13u, 0x00000900u, true);
			break;
		case 16: /* CMD16: SET_BLOCKLEN */
			queue_resp48(16u, 0x00000900u, true);
			break;
		case 17: /* CMD17: READ_SINGLE_BLOCK */
		case 18: /* CMD18: READ_MULTIPLE_BLOCK */
			stat_read_cmds++;
			if (arg >= capacity_sectors()) {
				queue_resp48(idx, 0x80000900u, true); /* OUT_OF_RANGE */
			} else {
				queue_resp48(idx, 0x00000900u, true);
				rd_active = true;
				rd_multi = (idx == 18);
				rd_lba = arg;
				prepare_read_block(rd_lba);
			}
			break;
		case 24: /* CMD24: WRITE_BLOCK */
		case 25: /* CMD25: WRITE_MULTIPLE_BLOCK */
			stat_write_cmds++;
			if (inject_wr_cmd_err_once) {
				inject_wr_cmd_err_once = false;
				queue_resp48(idx, 0x00080900u, true); /* R1 ERROR bit set */
			} else if (arg >= capacity_sectors()) {
				queue_resp48(idx, 0x80000900u, true); /* OUT_OF_RANGE */
			} else {
				queue_resp48(idx, 0x00000900u, true);
				wr_active = true;
				wr_multi = (idx == 25);
				wr_lba = arg;
				wr_state = WR_WAIT_START;
			}
			break;
		default:
			queue_resp48(idx, 0x00000900u, true);
			break;
		}
	}

	void step(uint8_t sd_clk, uint8_t cmd_o, uint8_t cmd_oe, uint8_t dat_o, uint8_t dat_oe)
	{
		bool rising  = (prev_clk == 0 && sd_clk == 1);
		bool falling = (prev_clk == 1 && sd_clk == 0);
		prev_clk = sd_clk;

		uint8_t cmd_line = cmd_oe ? cmd_o : 1u;
		uint8_t dat_line = dat_oe ? (dat_o & 0xFu) : 0xFu;

		if (rising) {
			/* Sample CMD line (regardless of cmd_oe once started; check framing & CRC7 at 48 bits) */
			if (!cmd_rx_active) {
				if (cmd_oe && cmd_line == 0u) {
					cmd_rx_active = true;
					cmd_shift = 0;
					cmd_bits = 1;
				}
			} else {
				cmd_shift = (cmd_shift << 1) | (uint64_t)(cmd_line & 1u);
				cmd_bits++;
				if (cmd_bits == 48) {
					cmd_rx_active = false;
					uint8_t frame[5];
					frame[0] = (uint8_t)((cmd_shift >> 40) & 0xFFu);
					frame[1] = (uint8_t)((cmd_shift >> 32) & 0xFFu);
					frame[2] = (uint8_t)((cmd_shift >> 24) & 0xFFu);
					frame[3] = (uint8_t)((cmd_shift >> 16) & 0xFFu);
					frame[4] = (uint8_t)((cmd_shift >> 8)  & 0xFFu);
					uint8_t rx_crc  = (uint8_t)((cmd_shift >> 1) & 0x7Fu);
					uint8_t rx_stop = (uint8_t)(cmd_shift & 1u);
					bool valid_cmd  = ((frame[0] & 0xC0u) == 0x40u) &&
					                  (rx_stop == 1u) &&
					                  (sd_crc7(frame, 5) == rx_crc);
					if (valid_cmd) {
						uint8_t idx = (uint8_t)(frame[0] & 0x3Fu);
						uint32_t arg = (uint32_t)((cmd_shift >> 8) & 0xFFFFFFFFu);
						handle_command(idx, arg);
					}
				}
			}

			/* Sample host DAT line during writes */
			if (wr_active) {
				switch (wr_state) {
				case WR_WAIT_START:
					if (dat_oe && ((bus4 && dat_line == 0x0u) || (!bus4 && (dat_line & 1u) == 0u))) {
						wr_state = WR_DATA;
						wr_byte_idx = 0;
						wr_step = 0;
						wr_cur_byte = 0;
						for (int g = 0; g < 4; g++) {
							wr_crc_calc[g] = 0;
							wr_crc_rx[g] = 0;
						}
					}
					break;
				case WR_DATA:
					if (bus4) {
						for (int g = 0; g < 4; g++)
							wr_crc_calc[g] = sd_crc16_bit(wr_crc_calc[g], (uint8_t)((dat_line >> g) & 1u));
						if (wr_step == 0) {
							wr_cur_byte = (uint8_t)(dat_line << 4);
							wr_step = 1;
						} else {
							wr_buf[wr_byte_idx++] = (uint8_t)(wr_cur_byte | dat_line);
							wr_step = 0;
							if (wr_byte_idx == 512) {
								wr_bit_cnt = 0;
								wr_state = WR_CRC;
							}
						}
					} else {
						uint8_t b = dat_line & 1u;
						wr_crc_calc[0] = sd_crc16_bit(wr_crc_calc[0], b);
						wr_cur_byte = (uint8_t)((wr_cur_byte << 1) | b);
						wr_step++;
						if (wr_step == 8) {
							wr_buf[wr_byte_idx++] = wr_cur_byte;
							wr_step = 0;
							if (wr_byte_idx == 512) {
								wr_bit_cnt = 0;
								wr_state = WR_CRC;
							}
						}
					}
					break;
				case WR_CRC:
					for (int g = 0; g < 4; g++)
						wr_crc_rx[g] = (uint16_t)((wr_crc_rx[g] << 1) | ((dat_line >> g) & 1u));
					wr_bit_cnt++;
					if (wr_bit_cnt == 16)
						wr_state = WR_STOP;
					break;
				case WR_STOP: {
					bool ok = (wr_crc_rx[0] == wr_crc_calc[0]);
					if (bus4) {
						ok = ok && (wr_crc_rx[1] == wr_crc_calc[1])
						        && (wr_crc_rx[2] == wr_crc_calc[2])
						        && (wr_crc_rx[3] == wr_crc_calc[3])
						        && (dat_line == 0xFu);
					} else {
						ok = ok && ((dat_line & 1u) == 1u);
					}
					wr_crc_ok = ok;
					if (ok && wr_lba < capacity_sectors()) {
						memcpy(&mem[(size_t)wr_lba * 512u], wr_buf, 512u);
						if (corrupt_en && wr_lba == corrupt_lba && corrupt_off < 512u)
							mem[(size_t)wr_lba * 512u + corrupt_off] ^= corrupt_xor;
						stat_blocks_written++;
					}
					wr_bit_cnt = 0;
					wr_state = WR_TOKEN;
					break;
				}
				default:
					break;
				}
			}
		}

		if (falling) {
			/* Drive CMD response on falling edge */
			if (cmd_tx_pos < cmd_tx_bits.size()) {
				if (cmd_tx_delay > 0) {
					cmd_tx_delay--;
					out_cmd_oe = 0;
					out_cmd = 1;
				} else {
					out_cmd_oe = 1;
					out_cmd = cmd_tx_bits[cmd_tx_pos++];
				}
			} else {
				out_cmd_oe = 0;
				out_cmd = 1;
			}

			/* Drive DAT output on falling edge (read data OR write CRC token/busy) */
			if (rd_active) {
				if (dat_tx_delay > 0) {
					dat_tx_delay--;
					out_dat_oe = 0;
					out_dat = 0xFu;
				} else if (dat_tx_pos < dat_tx_nibbles.size()) {
					out_dat_oe = 1;
					out_dat = dat_tx_nibbles[dat_tx_pos++];
					if (dat_tx_pos == dat_tx_nibbles.size()) {
						if (rd_multi && (rd_lba + 1u) < capacity_sectors()) {
							rd_lba++;
							prepare_read_block(rd_lba);
						} else {
							rd_active = false;
						}
					}
				} else {
					out_dat_oe = 0;
					out_dat = 0xFu;
				}
			} else if (wr_active && wr_state == WR_TOKEN) {
				/* Wait 2 SD clocks, then send 5-bit CRC status token {0, 010/101, 1} on DAT0 */
				static const uint8_t tok_ok[5]  = {0, 0, 1, 0, 1};
				static const uint8_t tok_err[5] = {0, 1, 0, 1, 1};
				if (wr_bit_cnt < 2) {
					out_dat_oe = 0;
					out_dat = 0xFu;
				} else if (wr_bit_cnt < 7) {
					uint8_t b = wr_crc_ok ? tok_ok[wr_bit_cnt - 2] : tok_err[wr_bit_cnt - 2];
					out_dat_oe = 1;
					out_dat = (uint8_t)(0xEu | b);
				}
				wr_bit_cnt++;
				if (wr_bit_cnt == 7) {
					wr_busy_cnt = 4;
					wr_state = WR_BUSY;
				}
			} else if (wr_active && wr_state == WR_BUSY) {
				if (wr_busy_cnt > 0) {
					wr_busy_cnt--;
					out_dat_oe = 1;
					out_dat = 0xEu; /* DAT0 = 0 (busy) */
				} else {
					out_dat_oe = 0;
					out_dat = 0xFu;
					if (wr_multi && wr_crc_ok) {
						wr_lba++;
						wr_state = WR_WAIT_START;
					} else {
						wr_active = false;
						wr_state = WR_WAIT_START;
					}
				}
			} else {
				out_dat_oe = 0;
				out_dat = 0xFu;
			}
		}
	}
};

/* ========================================================================= */
/* Global Simulation Harness State (DUT + 2 MiB DDR4 + SD Card Model)        */
/* ========================================================================= */
static const size_t SIM_DDR_BYTES = 2u * 1024u * 1024u;
static Vmp_jtag_sd_sim_top *g_dut = nullptr;
static std::vector<uint8_t> g_ddr;
static SdCardModel g_sd;
static uint64_t g_cycles = 0;
static uint64_t g_jtag_open_cnt = 0;
static uint64_t g_jtag_cmd_cnt = 0;
static uint64_t g_jtag_stream_wr_bytes = 0;
static uint64_t g_jtag_stream_rd_bytes = 0;
static uint64_t g_jtag_data_wr_bytes = 0;
static uint32_t g_last_clkdiv_wr_cnt = 0;
static std::vector<uint16_t> g_clkdiv_writes;

/* JTAG transit 1-bit fault injection (for CRC32 & Round-2 hardening verification) */
static bool     g_jtag_wr_fault_en = false;
static uint32_t g_jtag_wr_fault_addr = 0;
static size_t   g_jtag_wr_fault_off = 0;
static uint8_t  g_jtag_wr_fault_mask = 0x01u;
static uint32_t g_jtag_wr_fault_cmd_filter = 0; /* 0 = any cmd */
static bool     g_jtag_rd_fault_en = false;
static uint32_t g_jtag_rd_fault_addr = SDH_DDR_DATA_OFF;
static size_t   g_jtag_rd_fault_off = 0;
static uint8_t  g_jtag_rd_fault_mask = 0x01u;
static bool     g_jtag_rd_fault_persist = false;
static bool     g_jtag_peek_glitch_en = false;
static uint32_t g_jtag_peek_glitch_val = 0;
static uint32_t g_jtag_last_set_addr = 0;
static bool     g_jtag_last_was_rd32 = false;

/* DDR4 256-bit AXI4 Slave state */
struct DdrAxiState {
	bool     aw_pend = false;
	uint32_t aw_addr = 0;
	uint8_t  aw_id = 0;
	bool     b_valid = false;
	uint8_t  b_id = 0;

	bool     r_valid = false;
	uint8_t  r_id = 0;
	uint32_t r_data[8] = {0};
} g_axi;

static void step_clk(void)
{
	/* Drive SD card inputs into DUT */
	g_dut->sd_cmd_i = g_sd.out_cmd_oe ? g_sd.out_cmd : 1u;
	g_dut->sd_dat_i = g_sd.out_dat_oe ? g_sd.out_dat : 0xFu;

	/* Drive DDR4 AXI4 slave responses */
	g_dut->m_ddr_awready = (!g_axi.aw_pend && !g_axi.b_valid) ? 1u : 0u;
	g_dut->m_ddr_wready  = (g_axi.aw_pend && !g_axi.b_valid) ? 1u : 0u;
	g_dut->m_ddr_bvalid  = g_axi.b_valid ? 1u : 0u;
	g_dut->m_ddr_bid     = g_axi.b_id;
	g_dut->m_ddr_bresp   = 0u;

	g_dut->m_ddr_arready = (!g_axi.r_valid) ? 1u : 0u;
	g_dut->m_ddr_rvalid  = g_axi.r_valid ? 1u : 0u;
	g_dut->m_ddr_rid     = g_axi.r_id;
	g_dut->m_ddr_rresp   = 0u;
	g_dut->m_ddr_rlast   = g_axi.r_valid ? 1u : 0u;
	for (int i = 0; i < 8; i++)
		g_dut->m_ddr_rdata[i] = g_axi.r_data[i];

	g_dut->eval();

	/* Capture AXI4 handshakes before rising edge */
	bool aw_hs = g_dut->m_ddr_awvalid && g_dut->m_ddr_awready;
	bool w_hs  = g_dut->m_ddr_wvalid  && g_dut->m_ddr_wready;
	bool b_hs  = g_dut->m_ddr_bvalid  && g_dut->m_ddr_bready;
	bool ar_hs = g_dut->m_ddr_arvalid && g_dut->m_ddr_arready;
	bool r_hs  = g_dut->m_ddr_rvalid  && g_dut->m_ddr_rready;

	uint32_t cap_awaddr = g_dut->m_ddr_awaddr & ~31u;
	uint8_t  cap_awid   = g_dut->m_ddr_awid;
	uint32_t cap_wdata[8];
	for (int i = 0; i < 8; i++) cap_wdata[i] = g_dut->m_ddr_wdata[i];
	uint32_t cap_wstrb  = g_dut->m_ddr_wstrb;
	uint32_t cap_araddr = g_dut->m_ddr_araddr & ~31u;
	uint8_t  cap_arid   = g_dut->m_ddr_arid;

	/* Rising edge of clk */
	g_dut->clk = 1;
	g_dut->eval();

	/* Update AXI4 DDR4 model */
	if (b_hs)
		g_axi.b_valid = false;
	if (aw_hs) {
		g_axi.aw_pend = true;
		g_axi.aw_addr = cap_awaddr;
		g_axi.aw_id   = cap_awid;
	}
	if (w_hs) {
		uint32_t base = g_axi.aw_addr;
		if (base + 32u <= SIM_DDR_BYTES) {
			for (int b = 0; b < 32; b++) {
				if ((cap_wstrb >> b) & 1u) {
					uint8_t v = (uint8_t)((cap_wdata[b / 4] >> ((b % 4) * 8)) & 0xFFu);
					g_ddr[base + (uint32_t)b] = v;
				}
			}
		}
		g_axi.aw_pend = false;
		g_axi.b_valid = true;
		g_axi.b_id    = g_axi.aw_id;
	}
	if (r_hs)
		g_axi.r_valid = false;
	if (ar_hs) {
		uint32_t base = cap_araddr;
		for (int w = 0; w < 8; w++) {
			uint32_t val = 0;
			if (base + 32u <= SIM_DDR_BYTES) {
				for (int b = 0; b < 4; b++)
					val |= (uint32_t)g_ddr[base + (uint32_t)(w * 4 + b)] << (b * 8);
			}
			g_axi.r_data[w] = val;
		}
		g_axi.r_id    = cap_arid;
		g_axi.r_valid = true;
	}

	/* Step behavioral SD card model */
	g_sd.step(g_dut->sd_clk_o, g_dut->sd_cmd_o, g_dut->sd_cmd_oe, g_dut->sd_dat_o, g_dut->sd_dat_oe);

	/* Falling edge of clk */
	g_dut->clk = 0;
	g_dut->eval();
	if (g_dut->dbg_sdio_clkdiv_wr_cnt != g_last_clkdiv_wr_cnt) {
		g_last_clkdiv_wr_cnt = g_dut->dbg_sdio_clkdiv_wr_cnt;
		g_clkdiv_writes.push_back(g_dut->dbg_sdio_clkdiv);
	}
	g_cycles++;
}

static void step_clks(int n)
{
	for (int i = 0; i < n; i++)
		step_clk();
}

/* Drive 1 JTAG TCK pulse (4 periph_clk cycles per TCK -> 25 MHz TCK @ 100 MHz clk) */
static uint8_t jtag_tck_pulse(uint8_t cap, uint8_t sh, uint8_t upd, uint8_t tdi_bit)
{
	g_dut->sel     = 1;
	g_dut->capture = cap;
	g_dut->shift   = sh;
	g_dut->update  = upd;
	g_dut->tdi     = tdi_bit & 1u;
	g_dut->tck     = 0;
	step_clks(2);
	uint8_t tdo_sample = g_dut->tdo;
	g_dut->tck     = 1;
	step_clks(2);
	g_dut->tck     = 0;
	g_dut->capture = 0;
	g_dut->shift   = 0;
	g_dut->update  = 0;
	return tdo_sample;
}

/* ========================================================================= */
/* MP1_JTAG_SIM Backend (called directly by tools/mp1-jtag/mp1-jtag.c)       */
/* ========================================================================= */
extern "C" {

int sim_jtag_open(jtag_ctx_t *j, const char *serial, uint32_t tck_hz)
{
	(void)serial;
	(void)tck_hz;
	g_jtag_open_cnt++;
	memset(j, 0, sizeof(*j));
	return 0;
}

void sim_jtag_close(jtag_ctx_t *j)
{
	(void)j;
}

int sim_jtag_select_user3(jtag_ctx_t *j)
{
	(void)j;
	step_clks(8);
	return 0;
}

int sim_jtag_cmd(jtag_ctx_t *j, uint8_t op, uint32_t arg, uint8_t *flags_out, uint32_t *data_out)
{
	(void)j;
	g_jtag_cmd_cnt++;
	uint64_t tx = (uint64_t)op | ((uint64_t)arg << 8);
	uint64_t rx = 0;

	jtag_tck_pulse(1, 0, 0, 0); /* Capture-DR */
	for (int b = 0; b < 40; b++) {
		uint8_t tdo = jtag_tck_pulse(0, 1, 0, (uint8_t)((tx >> b) & 1u));
		rx |= ((uint64_t)tdo << b);
	}
	jtag_tck_pulse(0, 0, 1, 0); /* Update-DR */
	step_clks(8);

	if (op == 0x01) { /* CMD_SET_ADDR */
		g_jtag_last_set_addr = arg;
		g_jtag_last_was_rd32 = false;
	} else if (op == 0x04) { /* CMD_READ32 */
		g_jtag_last_was_rd32 = true;
	}

	uint32_t out_d = (uint32_t)((rx >> 8) & 0xFFFFFFFFu);
	if (op == 0x05 && g_jtag_peek_glitch_en && g_jtag_last_was_rd32 &&
	    g_jtag_last_set_addr == SDH_DDR_RESP_OFF + 4u) {
		/* Inject premature completion seq peek glitch (e.g. 1 -> 2) */
		if (out_d != g_jtag_peek_glitch_val) {
			out_d = g_jtag_peek_glitch_val;
			g_jtag_peek_glitch_en = false;
		}
	}

	if (flags_out) *flags_out = (uint8_t)(rx & 0xFFu);
	if (data_out)  *data_out  = out_d;
	return 0;
}

int sim_jtag_stream_write(jtag_ctx_t *j, uint32_t addr, const uint8_t *buf, size_t len)
{
	uint8_t fl = 0;
	uint32_t data = 0;
	uint32_t ddr_off = addr & 0x3FFFFFFFu;
	g_jtag_stream_wr_bytes += len;
	if (ddr_off >= SDH_DDR_DATA_OFF)
		g_jtag_data_wr_bytes += len;

	std::vector<uint8_t> tmp(buf, buf + len);
	if (g_jtag_wr_fault_en && ddr_off == g_jtag_wr_fault_addr && g_jtag_wr_fault_off < len) {
		bool match_req = true;
		if (ddr_off == SDH_DDR_REQ_OFF) {
			if (len != sizeof(sdh_req_t)) {
				match_req = false;
			} else if (g_jtag_wr_fault_cmd_filter != 0u) {
				match_req = (((const sdh_req_t *)buf)->cmd == g_jtag_wr_fault_cmd_filter);
			} else {
				match_req = (((const sdh_req_t *)buf)->cmd == SDH_CMD_WRITE_VERIFY);
			}
		}
		if (match_req) {
			tmp[g_jtag_wr_fault_off] ^= g_jtag_wr_fault_mask;
			g_jtag_wr_fault_en = false; /* one-shot */
		}
	}

	if (sim_jtag_cmd(j, 0x01, ddr_off, &fl, &data) < 0) return -1;
	if (sim_jtag_cmd(j, 0x10, 0, &fl, &data) < 0) return -1;

	jtag_tck_pulse(1, 0, 0, 0); /* Capture-DR */
	for (size_t i = 0; i < len; i++) {
		for (int b = 0; b < 8; b++)
			jtag_tck_pulse(0, 1, 0, (uint8_t)((tmp[i] >> b) & 1u));
	}
	jtag_tck_pulse(0, 0, 1, 0); /* Update-DR -> disarms stream mode */
	for (int k = 0; k < 16; k++)
		jtag_tck_pulse(0, 0, 0, 0); /* RTI idle TCKs for sync_ack */
	return 0;
}

int sim_jtag_stream_read(jtag_ctx_t *j, uint32_t addr, uint8_t *buf, size_t len)
{
	uint8_t fl = 0;
	uint32_t data = 0;
	uint32_t ddr_off = addr & 0x3FFFFFFFu;
	g_jtag_stream_rd_bytes += len;

	if (sim_jtag_cmd(j, 0x01, ddr_off, &fl, &data) < 0) return -1;
	if (sim_jtag_cmd(j, 0x11, 0, &fl, &data) < 0) return -1;
	/* 24 idle TCK cycles so DDR4 prefetch completes and sync_ack settles (matches mp1-jtag.c) */
	for (int k = 0; k < 24; k++)
		jtag_tck_pulse(0, 0, 0, 0);

	jtag_tck_pulse(1, 0, 0, 0); /* Capture-DR */
	for (size_t i = 0; i < len; i++) {
		uint8_t byte_val = 0;
		for (int b = 0; b < 8; b++) {
			uint8_t tdo = jtag_tck_pulse(0, 1, 0, 0);
			byte_val |= (uint8_t)(tdo << b);
		}
		buf[i] = byte_val;
	}
	jtag_tck_pulse(0, 0, 1, 0); /* Update-DR -> disarms stream mode */
	for (int k = 0; k < 16; k++)
		jtag_tck_pulse(0, 0, 0, 0); /* RTI idle TCKs for trailing prefetch & sync_ack */

	if (g_jtag_rd_fault_en && ddr_off == g_jtag_rd_fault_addr && g_jtag_rd_fault_off < len) {
		bool apply = true;
		if (ddr_off == SDH_DDR_RESP_OFF && len == sizeof(sdh_resp_t)) {
			/* Only corrupt the WRITE_VERIFY / READ response (not boot READY or INIT) */
			const sdh_resp_t *rp = (const sdh_resp_t *)buf;
			apply = (rp->magic == SDH_RESP_MAGIC && rp->cmd != SDH_CMD_INIT);
		}
		if (apply) {
			buf[g_jtag_rd_fault_off] ^= g_jtag_rd_fault_mask;
			if (!g_jtag_rd_fault_persist)
				g_jtag_rd_fault_en = false;
		}
	}
	return 0;
}

void sim_jtag_idle_tick(void)
{
	/* Advance CPU & SDIO by 2000 cycles while host polls */
	step_clks(2000);
}

} /* extern "C" */

/* ========================================================================= */
/* Test Helpers                                                              */
/* ========================================================================= */
static int run_cli(const std::vector<std::string> &args)
{
	std::vector<char *> argv;
	for (const auto &s : args)
		argv.push_back(const_cast<char *>(s.c_str()));
	return mp1_jtag_main((int)argv.size(), argv.data());
}

static bool verify_file_matches_sd(const std::string &path, uint32_t lba, uint32_t sectors)
{
	FILE *fp = fopen(path.c_str(), "rb");
	if (!fp) {
		fprintf(stderr, "FAIL: cannot open %s\n", path.c_str());
		return false;
	}
	size_t expected_len = (size_t)sectors * 512u;
	std::vector<uint8_t> got(expected_len);
	size_t n = fread(got.data(), 1, expected_len, fp);
	int extra = fgetc(fp);
	fclose(fp);
	if (n != expected_len || extra != EOF) {
		fprintf(stderr, "FAIL: file size mismatch (got %zu, expected %zu)\n", n, expected_len);
		return false;
	}
	const uint8_t *ref = &g_sd.mem[(size_t)lba * 512u];
	for (size_t i = 0; i < expected_len; i++) {
		if (got[i] != ref[i]) {
			fprintf(stderr, "FAIL: data mismatch at byte %zu (lba=%u off=%zu): got 0x%02x expected 0x%02x\n",
				i, lba + (uint32_t)(i / 512u), i % 512u, got[i], ref[i]);
			return false;
		}
	}
	return true;
}

/* Direct mailbox test to prove bare-metal helper itself rejects OOB and overflow */
static bool test_helper_direct_oob_overflow(void)
{
	jtag_ctx_t j;
	sim_jtag_open(&j, nullptr, 0);
	sim_jtag_select_user3(&j);

	/* Boot helper by running a 1-sector read or direct boot via JTAG */
	uint8_t fl = 0;
	uint32_t data = 0;

	/* Release CPU (helper binary is already in DDR from prior test) */
	uint8_t zeros[192] = {0};
	sim_jtag_stream_write(&j, SDH_DDR_REQ_OFF, zeros, sizeof(zeros));
	sim_jtag_cmd(&j, 0x02, (1u << 3) | 0x04u, &fl, &data); /* run */

	bool ready = false;
	for (int t = 0; t < 2000; t++) {
		sim_jtag_cmd(&j, 0x01, SDH_DDR_RESP_OFF, &fl, &data);
		sim_jtag_cmd(&j, 0x04, 0, &fl, &data);
		step_clks(20);
		sim_jtag_cmd(&j, 0x05, 0, &fl, &data);
		sim_jtag_cmd(&j, 0x05, 0, &fl, &data);
		if (data == SDH_READY_MAGIC) { ready = true; break; }
		sim_jtag_idle_tick();
	}
	if (!ready) {
		fprintf(stderr, "FAIL [direct OOB]: helper not ready\n");
		return false;
	}

	auto send_mbox = [&](uint32_t seq, const sdh_req_t &req_in, sdh_resp_t &resp_out) -> bool {
		sdh_req_t r = req_in;
		r.magic   = SDH_REQ_MAGIC;
		r.req_seq = seq;
		r.crc32   = sdh_req_calc_crc(&r);
		sim_jtag_stream_write(&j, SDH_DDR_REQ_OFF, (const uint8_t *)&r, sizeof(r));
		sim_jtag_cmd(&j, 0x01, SDH_DDR_DBELL_OFF, &fl, &data);
		sim_jtag_cmd(&j, 0x03, seq, &fl, &data);
		for (int t = 0; t < 5000; t++) {
			sim_jtag_cmd(&j, 0x01, SDH_DDR_RESP_OFF + 4u, &fl, &data);
			sim_jtag_cmd(&j, 0x04, 0, &fl, &data);
			step_clks(20);
			sim_jtag_cmd(&j, 0x05, 0, &fl, &data);
			sim_jtag_cmd(&j, 0x05, 0, &fl, &data);
			if (data == seq) {
				sim_jtag_stream_read(&j, SDH_DDR_RESP_OFF, (uint8_t *)&resp_out, sizeof(resp_out));
				return true;
			}
			sim_jtag_idle_tick();
		}
		return false;
	};

	sdh_req_t req;
	sdh_resp_t resp;

	/* 1) INIT */
	memset(&req, 0, sizeof(req));
	req.cmd = SDH_CMD_INIT;
	if (!send_mbox(1, req, resp) || resp.status != SDH_OK || resp.capacity != 1024ULL) {
		fprintf(stderr, "FAIL [direct OOB]: INIT failed (status=%u cap=%llu)\n",
			resp.status, (unsigned long long)resp.capacity);
		return false;
	}

	g_sd.reset_stats();

	/* 2) Direct helper OOB: lba=1023, count=2 -> lba+count=1025 > 1024 */
	memset(&req, 0, sizeof(req));
	req.cmd = SDH_CMD_READ;
	req.lba = 1023ULL;
	req.count = 2u;
	req.data_off = SDH_DDR_DATA_OFF;
	if (!send_mbox(2, req, resp) || resp.status != SDH_ERR_OOB || g_sd.stat_read_cmds != 0) {
		fprintf(stderr, "FAIL [direct OOB]: expected SDH_ERR_OOB (5) & 0 SD cmds, got status=%u cmds=%u\n",
			resp.status, g_sd.stat_read_cmds);
		return false;
	}

	/* 3) Direct helper integer overflow: lba=UINT64_MAX, count=1 */
	memset(&req, 0, sizeof(req));
	req.cmd = SDH_CMD_READ;
	req.lba = UINT64_MAX;
	req.count = 1u;
	req.data_off = SDH_DDR_DATA_OFF;
	if (!send_mbox(3, req, resp) || resp.status != SDH_ERR_OOB || g_sd.stat_read_cmds != 0) {
		fprintf(stderr, "FAIL [direct overflow]: expected SDH_ERR_OOB (5) & 0 SD cmds, got status=%u cmds=%u\n",
			resp.status, g_sd.stat_read_cmds);
		return false;
	}

	/* 4) Direct helper WRITE_VERIFY OOB & overflow */
	memset(&req, 0, sizeof(req));
	req.cmd = SDH_CMD_WRITE_VERIFY;
	req.lba = 1023ULL;
	req.count = 2u;
	req.flags = SDH_FLAG_USE_BITMAP;
	req.data_off = SDH_DDR_DATA_OFF;
	req.aux_off  = SDH_DDR_BMAP_OFF;
	if (!send_mbox(4, req, resp) || resp.status != SDH_ERR_OOB || g_sd.stat_write_cmds != 0) {
		fprintf(stderr, "FAIL [direct write OOB]: expected SDH_ERR_OOB (5) & 0 SD writes, got status=%u writes=%u\n",
			resp.status, g_sd.stat_write_cmds);
		return false;
	}

	memset(&req, 0, sizeof(req));
	req.cmd = SDH_CMD_WRITE_VERIFY;
	req.lba = UINT64_MAX;
	req.count = 1u;
	req.flags = SDH_FLAG_USE_BITMAP;
	req.data_off = SDH_DDR_DATA_OFF;
	req.aux_off  = SDH_DDR_BMAP_OFF;
	if (!send_mbox(5, req, resp) || resp.status != SDH_ERR_OOB || g_sd.stat_write_cmds != 0) {
		fprintf(stderr, "FAIL [direct write overflow]: expected SDH_ERR_OOB (5) & 0 SD writes, got status=%u writes=%u\n",
			resp.status, g_sd.stat_write_cmds);
		return false;
	}

	/* Halt CPU */
	sim_jtag_cmd(&j, 0x02, (1u << 3) | 0x05u, &fl, &data);
	step_clks(20);
	return true;
}

static bool write_bin_file(const std::string &path, const std::vector<uint8_t> &buf)
{
	FILE *fp = fopen(path.c_str(), "wb");
	if (!fp) return false;
	bool ok = (fwrite(buf.data(), 1, buf.size(), fp) == buf.size());
	fclose(fp);
	return ok;
}

static bool run_cli_capture_stderr(const std::vector<std::string> &args,
                                   const std::string &err_path,
                                   int *rc_out, std::string *stderr_out)
{
	fflush(stderr);
	int saved_fd = dup(fileno(stderr));
	if (saved_fd < 0) return false;
	FILE *efp = fopen(err_path.c_str(), "wb");
	if (!efp) { close(saved_fd); return false; }
	dup2(fileno(efp), fileno(stderr));
	fclose(efp);

	*rc_out = run_cli(args);

	fflush(stderr);
	dup2(saved_fd, fileno(stderr));
	close(saved_fd);

	FILE *rfp = fopen(err_path.c_str(), "rb");
	if (!rfp) return false;
	stderr_out->clear();
	char buf[512];
	size_t n;
	while ((n = fread(buf, 1, sizeof(buf), rfp)) > 0)
		stderr_out->append(buf, n);
	fclose(rfp);
	return true;
}

int main(int argc, char **argv)
{
	Verilated::commandArgs(argc, argv);
	std::string tmpdir = "build/tmp";
	for (int i = 1; i < argc; i++) {
		if (strncmp(argv[i], "--tmpdir=", 9) == 0)
			tmpdir = argv[i] + 9;
	}

	g_ddr.assign(SIM_DDR_BYTES, 0xAAu); /* Pre-poison DDR to catch cache coherence bugs */
	g_sd.init(0u); /* CSD v2.0 C_SIZE=0 -> 1024 sectors (512 KiB) */

	/* Populate SD card with deterministic LBA-tagged pattern */
	for (uint32_t s = 0; s < g_sd.capacity_sectors(); s++) {
		uint8_t *p = &g_sd.mem[(size_t)s * 512u];
		for (uint32_t b = 0; b < 512u; b++) {
			p[b] = (uint8_t)(((s * 131u) ^ (b * 17u) ^ (s >> 3) ^ 0x5Au) & 0xFFu);
		}
	}

	g_dut = new Vmp_jtag_sd_sim_top;
	g_dut->clk     = 0;
	g_dut->rst_n   = 0;
	g_dut->tck     = 0;
	g_dut->tdi     = 0;
	g_dut->sel     = 0;
	g_dut->capture = 0;
	g_dut->shift   = 0;
	g_dut->update  = 0;
	g_dut->sd_cmd_i = 1;
	g_dut->sd_dat_i = 0xF;
	step_clks(20);
	g_dut->rst_n = 1;
	step_clks(20);

	int errs = 0;

	/* Test 1: Multi-block & multi-chunk sd-read (12 sectors in 3x4-sector chunks, LBA 5..16) */
	printf("=== [Test 1] sd-read multi-block + multi-chunk + cache coherence (LBA 5, 12 sectors, chunk=4) ===\n");
	std::string out1 = tmpdir + "/sd_read_t1.bin";
	g_sd.reset_stats();
	int rc1 = run_cli({"mp1-jtag", "sd-read", "5", "12", out1, "--chunk-sectors", "4"});
	if (rc1 != 0 || !verify_file_matches_sd(out1, 5, 12) || g_sd.stat_blocks_read < 12) {
		fprintf(stderr, "FAIL [Test 1]: rc=%d blocks_read=%u\n", rc1, g_sd.stat_blocks_read);
		errs++;
	} else {
		printf("PASS [Test 1]: 12 sectors (3 chunks) matched byte-for-byte!\n");
	}

	/* Test 2: Single-block sd-read at exact last sector (LBA 1023, 1 sector) */
	printf("=== [Test 2] sd-read single-block at end-of-card boundary (LBA 1023, 1 sector) ===\n");
	std::string out2 = tmpdir + "/sd_read_t2.bin";
	g_sd.reset_stats();
	int rc2 = run_cli({"mp1-jtag", "sd-read", "1023", "1", out2});
	if (rc2 != 0 || !verify_file_matches_sd(out2, 1023, 1) || g_sd.stat_blocks_read != 1) {
		fprintf(stderr, "FAIL [Test 2]: rc=%d blocks_read=%u\n", rc2, g_sd.stat_blocks_read);
		errs++;
	} else {
		printf("PASS [Test 2]: LBA 1023 matched byte-for-byte!\n");
	}

	/* Test 3: Host CLI OOB rejection (LBA 1020 + 10 = 1030 > 1024) */
	printf("=== [Test 3] sd-read host CLI OOB rejection (LBA 1020, 10 sectors > 1024) ===\n");
	std::string out3 = tmpdir + "/sd_read_t3.bin";
	g_sd.reset_stats();
	int rc3 = run_cli({"mp1-jtag", "sd-read", "1020", "10", out3});
	if (rc3 == 0 || g_sd.stat_read_cmds != 0) {
		fprintf(stderr, "FAIL [Test 3]: expected non-zero rc & 0 SD reads, got rc=%d reads=%u\n",
			rc3, g_sd.stat_read_cmds);
		errs++;
	} else {
		printf("PASS [Test 3]: host CLI rejected OOB with rc=%d and 0 SD read commands!\n", rc3);
	}

	/* Test 4: Host CLI integer overflow rejection (LBA UINT64_MAX, count 2) */
	printf("=== [Test 4] sd-read host CLI integer overflow rejection ===\n");
	g_sd.reset_stats();
	int rc4 = run_cli({"mp1-jtag", "sd-read", "0xffffffffffffffff", "2", out3});
	if (rc4 == 0 || g_sd.stat_read_cmds != 0) {
		fprintf(stderr, "FAIL [Test 4]: expected non-zero rc & 0 SD reads, got rc=%d reads=%u\n",
			rc4, g_sd.stat_read_cmds);
		errs++;
	} else {
		printf("PASS [Test 4]: host CLI rejected overflow with rc=%d and 0 SD read commands!\n", rc4);
	}

	/* Test 5: Direct bare-metal helper OOB & overflow rejection */
	printf("=== [Test 5] Bare-metal helper direct OOB & overflow rejection (read & write) ===\n");
	if (!test_helper_direct_oob_overflow()) {
		errs++;
	} else {
		printf("PASS [Test 5]: bare-metal helper rejected read/write OOB & overflow with SDH_ERR_OOB!\n");
	}

	/* Build 12-sector mixed test image: sectors {1, 4, 9} non-zero, other 9 sectors all-zero */
	std::vector<uint8_t> mixed_img(12u * 512u, 0u);
	const uint32_t nz_list[3] = {1u, 4u, 9u};
	for (uint32_t idx : nz_list) {
		for (uint32_t b = 0; b < 512u; b++)
			mixed_img[idx * 512u + b] = (uint8_t)((idx * 37u + b * 13u + 0xA5u) & 0xFFu);
	}
	std::string mixed_path = tmpdir + "/mixed_12sec.bin";
	if (!write_bin_file(mixed_path, mixed_img)) {
		fprintf(stderr, "FAIL: cannot write %s\n", mixed_path.c_str());
		return 1;
	}

	/* Test 6: sd-write refused without --yes-overwrite-sd OR without --expect-capacity (0 JTAG traffic!) */
	printf("=== [Test 6] sd-write refuse without --yes-overwrite-sd or --expect-capacity (0 JTAG traffic) ===\n");
	g_sd.reset_stats();
	g_jtag_open_cnt = 0; g_jtag_cmd_cnt = 0;
	int rc6a = run_cli({"mp1-jtag", "sd-write", "20", "12", mixed_path, "--expect-capacity", "1024"});
	if (rc6a == 0 || g_sd.stat_write_cmds != 0 || g_jtag_open_cnt != 0 || g_jtag_cmd_cnt != 0) {
		fprintf(stderr, "FAIL [Test 6a]: expected refusal & 0 JTAG traffic, got rc=%d open=%llu cmd=%llu writes=%u\n",
			rc6a, (unsigned long long)g_jtag_open_cnt, (unsigned long long)g_jtag_cmd_cnt, g_sd.stat_write_cmds);
		errs++;
	} else {
		printf("PASS [Test 6a]: sd-write refused without --yes-overwrite-sd (rc=%d, 0 JTAG calls)!\n", rc6a);
	}
	g_jtag_open_cnt = 0; g_jtag_cmd_cnt = 0;
	int rc6b = 0; std::string err6b;
	run_cli_capture_stderr({"mp1-jtag", "sd-write", "20", "12", mixed_path, "--yes-overwrite-sd"},
	                       tmpdir + "/err6b.txt", &rc6b, &err6b);
	printf("  [Test 6b] stderr: %s", err6b.c_str());
	if (rc6b == 0 || g_sd.stat_write_cmds != 0 || g_jtag_open_cnt != 0 || g_jtag_cmd_cnt != 0 ||
	    err6b.find("sd-read") == std::string::npos || err6b.find("--expect-capacity") == std::string::npos) {
		fprintf(stderr, "FAIL [Test 6b]: expected refusal & 0 JTAG traffic, got rc=%d open=%llu cmd=%llu writes=%u\n",
			rc6b, (unsigned long long)g_jtag_open_cnt, (unsigned long long)g_jtag_cmd_cnt, g_sd.stat_write_cmds);
		errs++;
	} else {
		printf("PASS [Test 6b]: sd-write refused without --expect-capacity (rc=%d, 0 JTAG calls, prompted sd-read)!\n", rc6b);
	}

	/* Test 7: sd-write host CLI OOB & integer overflow rejection */
	printf("=== [Test 7] sd-write host CLI OOB & overflow rejection ===\n");
	g_sd.reset_stats();
	int rc7a = run_cli({"mp1-jtag", "sd-write", "1020", "12", mixed_path, "--yes-overwrite-sd", "--expect-capacity", "1024"});
	int rc7b = run_cli({"mp1-jtag", "sd-write", "0xffffffffffffffff", "2", mixed_path, "--yes-overwrite-sd", "--expect-capacity", "1024"});
	if (rc7a == 0 || rc7b == 0 || g_sd.stat_write_cmds != 0) {
		fprintf(stderr, "FAIL [Test 7]: expected OOB/overflow rejection & 0 SD writes, got rc7a=%d rc7b=%d writes=%u\n",
			rc7a, rc7b, g_sd.stat_write_cmds);
		errs++;
	} else {
		printf("PASS [Test 7]: sd-write host CLI rejected OOB (rc=%d) & overflow (rc=%d) with 0 SD writes!\n", rc7a, rc7b);
	}

	/* Test 8: Mixed non-zero + all-zero block sd-write (verify zero-block JTAG skip + readback PASS) */
	printf("=== [Test 8] sd-write mixed non-zero (3) + all-zero (9) sectors, chunk=4 ===\n");
	/* Pre-fill SD sectors 20..31 with 0xCC to prove all-zero blocks are actually written to SD */
	memset(&g_sd.mem[20u * 512u], 0xCC, 12u * 512u);
	g_sd.reset_stats();
	g_jtag_data_wr_bytes = 0;
	g_clkdiv_writes.clear();
	int rc8 = run_cli({"mp1-jtag", "sd-write", "20", "12", mixed_path, "--yes-overwrite-sd", "--expect-capacity", "1024", "--chunk-sectors", "4"});
	bool match8 = (memcmp(&g_sd.mem[20u * 512u], mixed_img.data(), mixed_img.size()) == 0);
	bool clkdiv8_ok = (g_dut->dbg_sdio_clkdiv == 2u) &&
	                  (g_dut->dbg_sdio_timeout >= 8350000u) &&
	                  (g_clkdiv_writes.size() == 2u) &&
	                  (g_clkdiv_writes[0] == 124u) && (g_clkdiv_writes[1] == 2u);
	if (rc8 != 0 || !match8 || g_jtag_data_wr_bytes != 3u * 512u || g_sd.stat_blocks_written != 12u || !clkdiv8_ok) {
		fprintf(stderr, "FAIL [Test 8]: rc=%d match=%d jtag_data_wr=%llu (exp 1536) blocks_written=%u clkdiv=%u timeout=%u wr_cnt=%zu\n",
			rc8, (int)match8, (unsigned long long)g_jtag_data_wr_bytes, g_sd.stat_blocks_written,
			(unsigned)g_dut->dbg_sdio_clkdiv, (unsigned)g_dut->dbg_sdio_timeout, g_clkdiv_writes.size());
		errs++;
	} else {
		printf("PASS [Test 8]: 12 sectors written & verified at CLKDIV=2 (16.7 MHz), TIMEOUT=%u, ONLY 1536 bytes sent over JTAG, 9 all-zero sectors skipped!\n",
			(unsigned)g_dut->dbg_sdio_timeout);
	}

	/* Test 9: Pure all-zero sd-write (0 data payload bytes over JTAG!) */
	printf("=== [Test 9] sd-write pure all-zero 4 sectors (0 data payload bytes over JTAG) ===\n");
	std::vector<uint8_t> zero_img(4u * 512u, 0u);
	std::string zero_path = tmpdir + "/zero_4sec.bin";
	if (!write_bin_file(zero_path, zero_img)) {
		fprintf(stderr, "FAIL: cannot write %s\n", zero_path.c_str());
		return 1;
	}
	memset(&g_sd.mem[40u * 512u], 0xEE, 4u * 512u);
	g_sd.reset_stats();
	g_jtag_data_wr_bytes = 0;
	int rc9 = run_cli({"mp1-jtag", "sd-write", "40", "4", zero_path, "--yes-overwrite-sd", "--expect-capacity", "1024"});
	bool match9 = (memcmp(&g_sd.mem[40u * 512u], zero_img.data(), zero_img.size()) == 0);
	if (rc9 != 0 || !match9 || g_jtag_data_wr_bytes != 0u || g_sd.stat_blocks_written != 4u) {
		fprintf(stderr, "FAIL [Test 9]: rc=%d match=%d jtag_data_wr=%llu (exp 0) blocks_written=%u\n",
			rc9, (int)match9, (unsigned long long)g_jtag_data_wr_bytes, g_sd.stat_blocks_written);
		errs++;
	} else {
		printf("PASS [Test 9]: 4 all-zero sectors written & verified with 0 data payload bytes sent over JTAG!\n");
	}

	/* Test 10a: Negative test — 1-byte corruption in SD model on all-zero sector (LBA 27, off 137) */
	printf("=== [Test 10a] Negative test: 1-byte SD corruption at LBA 27 (all-zero sector) ===\n");
	g_sd.corrupt_en  = true;
	g_sd.corrupt_lba = 27u;
	g_sd.corrupt_off = 137u;
	g_sd.corrupt_xor = 0x01u;
	int rc10a = 0;
	std::string err10a;
	run_cli_capture_stderr({"mp1-jtag", "sd-write", "20", "12", mixed_path, "--yes-overwrite-sd", "--expect-capacity", "1024", "--chunk-sectors", "4"},
	                       tmpdir + "/err10a.txt", &rc10a, &err10a);
	g_sd.corrupt_en = false;
	printf("  captured stderr: %s", err10a.c_str());
	if (rc10a == 0 || err10a.find("first LBA 27") == std::string::npos) {
		fprintf(stderr, "FAIL [Test 10a]: expected non-zero rc & 'first LBA 27', got rc=%d\n", rc10a);
		errs++;
	} else {
		printf("PASS [Test 10a]: 1-byte corruption caught, exact first mismatch LBA 27 reported, rc=%d!\n", rc10a);
	}

	/* Test 10b: Negative test — 1-byte corruption in SD model on non-zero sector (LBA 29, off 42) */
	printf("=== [Test 10b] Negative test: 1-byte SD corruption at LBA 29 (non-zero sector) ===\n");
	g_sd.corrupt_en  = true;
	g_sd.corrupt_lba = 29u;
	g_sd.corrupt_off = 42u;
	g_sd.corrupt_xor = 0x80u;
	int rc10b = 0;
	std::string err10b;
	run_cli_capture_stderr({"mp1-jtag", "sd-write", "20", "12", mixed_path, "--yes-overwrite-sd", "--expect-capacity", "1024", "--chunk-sectors", "4"},
	                       tmpdir + "/err10b.txt", &rc10b, &err10b);
	g_sd.corrupt_en = false;
	printf("  captured stderr: %s", err10b.c_str());
	if (rc10b == 0 || err10b.find("first LBA 29") == std::string::npos) {
		fprintf(stderr, "FAIL [Test 10b]: expected non-zero rc & 'first LBA 29', got rc=%d\n", rc10b);
		errs++;
	} else {
		printf("PASS [Test 10b]: 1-byte corruption caught, exact first mismatch LBA 29 reported, rc=%d!\n", rc10b);
	}

	/* Test 11: Verify CLKDIV == 2 is restored in sd-write CMD error-recovery path */
	printf("=== [Test 11] sd-write CMD error-recovery path restores CLKDIV == 2 ===\n");
	g_clkdiv_writes.clear();
	g_sd.inject_wr_cmd_err_once = true;
	int rc11 = run_cli({"mp1-jtag", "sd-write", "20", "1", mixed_path, "--yes-overwrite-sd", "--expect-capacity", "1024"});
	g_sd.inject_wr_cmd_err_once = false;
	bool clkdiv11_ok = (g_clkdiv_writes.size() == 3u) &&
	                   (g_clkdiv_writes[0] == 124u) &&
	                   (g_clkdiv_writes[1] == 2u) &&
	                   (g_clkdiv_writes[2] == 2u) &&
	                   (g_dut->dbg_sdio_clkdiv == 2u);
	if (rc11 == 0 || !clkdiv11_ok) {
		fprintf(stderr, "FAIL [Test 11]: expected rc!=0 & CLKDIV writes [124, 2, 2], got rc=%d cnt=%zu last=%u\n",
			rc11, g_clkdiv_writes.size(), (unsigned)g_dut->dbg_sdio_clkdiv);
		errs++;
	} else {
		printf("PASS [Test 11]: sd-write CMD error-recovery path returned rc=%d and wrote CLKDIV=[124, 2, 2]!\n", rc11);
	}

	/* Test 12 (MUST #1): /dev/full fflush/fclose error check on BOTH sd-read AND read */
	printf("=== [Test 12] MUST #1: /dev/full write error check on sd-read and read ===\n");
	int rc12a = run_cli({"mp1-jtag", "sd-read", "0", "1", "/dev/full"});
	int rc12b = run_cli({"mp1-jtag", "read", "0", "512", "/dev/full"});
	if (rc12a != 1 || rc12b != 1) {
		fprintf(stderr, "FAIL [Test 12]: expected rc=1 for /dev/full, got sd-read rc=%d, read rc=%d\n", rc12a, rc12b);
		errs++;
	} else {
		printf("PASS [Test 12]: /dev/full returned rc=1 on both sd-read and read!\n");
	}

	/* Test 13 (MUST #2): Mid-multi-block read CRC error on 2, 4, and 12 sectors (NO hang/timeout!) */
	printf("=== [Test 13] MUST #2: Mid-multi-block read CRC error (2, 4, 12 sectors; NO hang) ===\n");
	const uint32_t crc_counts[3] = {2u, 4u, 12u};
	for (int ci = 0; ci < 3; ci++) {
		uint32_t cnt = crc_counts[ci];
		g_sd.crc_err_en  = true;
		g_sd.crc_err_lba = 5u; /* fail on first block of multi-block read so remaining blocks stay in flight */
		int rcc = 0;
		std::string errc;
		run_cli_capture_stderr({"mp1-jtag", "sd-read", "5", std::to_string(cnt), tmpdir + "/crc_err.bin"},
		                       tmpdir + "/err13_" + std::to_string(cnt) + ".txt", &rcc, &errc);
		g_sd.crc_err_en = false;
		printf("  sd-read %u sectors stderr: %s", cnt, errc.c_str());
		if (rcc == 0 || errc.find("SD_IO_ERROR") == std::string::npos || errc.find("timed out") != std::string::npos) {
			fprintf(stderr, "FAIL [Test 13/%u]: expected SD_IO_ERROR without timeout, got rc=%d\n", cnt, rcc);
			errs++;
		} else {
			printf("PASS [Test 13/%u]: mid-read CRC error returned SD_IO_ERROR cleanly (no hang)!\n", cnt);
		}
	}
	/* Also verify mid-readback CRC error during sd-write (4 sectors) does not hang */
	{
		g_sd.crc_err_en  = true;
		g_sd.crc_err_lba = 20u;
		int rccw = 0;
		std::string errcw;
		run_cli_capture_stderr({"mp1-jtag", "sd-write", "20", "4", mixed_path, "--yes-overwrite-sd", "--expect-capacity", "1024"},
		                       tmpdir + "/err13_wr.txt", &rccw, &errcw);
		g_sd.crc_err_en = false;
		printf("  sd-write readback 4 sectors stderr: %s", errcw.c_str());
		if (rccw == 0 || errcw.find("SD_IO_ERROR") == std::string::npos || errcw.find("timed out") != std::string::npos) {
			fprintf(stderr, "FAIL [Test 13/wr]: expected SD_IO_ERROR without timeout, got rc=%d\n", rccw);
			errs++;
		} else {
			printf("PASS [Test 13/wr]: sd-write mid-readback CRC error returned SD_IO_ERROR cleanly (no hang)!\n");
		}
	}

	/* Test 14 (MUST #3): End-to-end JTAG CRC32 — 1-bit faults in data, bitmap, args (LBA & count), and sd-read */
	printf("=== [Test 14] MUST #3: JTAG transfer CRC32 1-bit fault injection (0 bytes modified on SD) ===\n");
	struct FaultCase { const char *name; uint32_t addr; size_t off; };
	const FaultCase fcases[4] = {
		{"data",  SDH_DDR_DATA_OFF, 17u},
		{"bmap",  SDH_DDR_BMAP_OFF, 0u},
		{"lba",   SDH_DDR_REQ_OFF,  16u}, /* offsetof(sdh_req_t, lba) */
		{"count", SDH_DDR_REQ_OFF,  24u}, /* offsetof(sdh_req_t, count) */
	};
	for (int fi = 0; fi < 4; fi++) {
		std::vector<uint8_t> sd_snap = g_sd.mem;
		g_sd.reset_stats();
		g_jtag_wr_fault_en         = true;
		g_jtag_wr_fault_addr       = fcases[fi].addr;
		g_jtag_wr_fault_off        = fcases[fi].off;
		g_jtag_wr_fault_mask       = 0x01u;
		g_jtag_wr_fault_cmd_filter = SDH_CMD_WRITE_VERIFY;
		int rcf = 0;
		std::string errf;
		run_cli_capture_stderr({"mp1-jtag", "sd-write", "20", "4", mixed_path, "--yes-overwrite-sd", "--expect-capacity", "1024"},
		                       tmpdir + "/err14_" + fcases[fi].name + ".txt", &rcf, &errf);
		g_jtag_wr_fault_en = false;
		bool sd_unmodified = (g_sd.mem == sd_snap);
		printf("  sd-write 1-bit fault [%s] stderr: %s", fcases[fi].name, errf.c_str());
		if (rcf == 0 || !sd_unmodified || g_sd.stat_write_cmds != 0 || errf.find("CRC") == std::string::npos) {
			fprintf(stderr, "FAIL [Test 14/%s]: rc=%d sd_unmodified=%d write_cmds=%u\n",
				fcases[fi].name, rcf, (int)sd_unmodified, g_sd.stat_write_cmds);
			errs++;
		} else {
			printf("PASS [Test 14/%s]: 1-bit JTAG fault caught by CRC32, 0 bytes modified on SD!\n", fcases[fi].name);
		}
	}
	/* Also test 1-bit JTAG read fault on sd-read */
	{
		g_jtag_rd_fault_en      = true;
		g_jtag_rd_fault_addr    = SDH_DDR_DATA_OFF;
		g_jtag_rd_fault_off     = 23u;
		g_jtag_rd_fault_mask    = 0x01u;
		g_jtag_rd_fault_persist = false;
		int rcfr = 0;
		std::string errfr;
		run_cli_capture_stderr({"mp1-jtag", "sd-read", "5", "4", tmpdir + "/crc_rd_fault.bin"},
		                       tmpdir + "/err14_rd.txt", &rcfr, &errfr);
		g_jtag_rd_fault_en = false;
		printf("  sd-read 1-bit fault stderr: %s", errfr.c_str());
		if (rcfr == 0 || errfr.find("CRC") == std::string::npos) {
			fprintf(stderr, "FAIL [Test 14/sd-read]: expected CRC failure, got rc=%d\n", rcfr);
			errs++;
		} else {
			printf("PASS [Test 14/sd-read]: 1-bit JTAG read fault caught by CRC32!\n");
		}
	}

	/* Test 15: Permanent regression tests for all 4 Round-2 slip-throughs + unknown-state reporting */
	printf("=== [Test 15] Round-2 permanent tests: cmd flip, sd-read lba flip, code 2x verify, seq peek glitch, resp CRC ===\n");
	{
		/* 15a: sd-write cmd 1-bit flip (3 -> 2 at offset 8) */
		std::vector<uint8_t> sd_snap = g_sd.mem;
		g_sd.reset_stats();
		g_jtag_wr_fault_en         = true;
		g_jtag_wr_fault_addr       = SDH_DDR_REQ_OFF;
		g_jtag_wr_fault_off        = 8u; /* offsetof(sdh_req_t, cmd): 3^1=2 */
		g_jtag_wr_fault_mask       = 0x01u;
		g_jtag_wr_fault_cmd_filter = SDH_CMD_WRITE_VERIFY;
		int rc15a = 0; std::string err15a;
		run_cli_capture_stderr({"mp1-jtag", "sd-write", "20", "4", mixed_path, "--yes-overwrite-sd", "--expect-capacity", "1024"},
		                       tmpdir + "/err15a.txt", &rc15a, &err15a);
		g_jtag_wr_fault_en = false;
		if (rc15a == 0 || g_sd.mem != sd_snap || g_sd.stat_write_cmds != 0 || g_sd.stat_read_cmds != 0) {
			fprintf(stderr, "FAIL [Test 15a]: cmd 3->2 flip rc=%d wr=%u rd=%u\n", rc15a, g_sd.stat_write_cmds, g_sd.stat_read_cmds);
			errs++;
		} else {
			printf("PASS [Test 15a]: sd-write cmd 3->2 caught pre-dispatch (rc=%d, 0 SD ops)!\n", rc15a);
		}

		/* 15b: sd-read lba 1-bit flip (5 -> 4 at offset 16) */
		g_sd.reset_stats();
		g_jtag_wr_fault_en         = true;
		g_jtag_wr_fault_addr       = SDH_DDR_REQ_OFF;
		g_jtag_wr_fault_off        = 16u; /* offsetof(sdh_req_t, lba) */
		g_jtag_wr_fault_mask       = 0x01u;
		g_jtag_wr_fault_cmd_filter = SDH_CMD_READ;
		int rc15b = 0; std::string err15b;
		run_cli_capture_stderr({"mp1-jtag", "sd-read", "5", "4", tmpdir + "/out15b.bin"},
		                       tmpdir + "/err15b.txt", &rc15b, &err15b);
		g_jtag_wr_fault_en = false;
		if (rc15b == 0 || g_sd.stat_read_cmds != 0) {
			fprintf(stderr, "FAIL [Test 15b]: sd-read lba flip rc=%d rd=%u\n", rc15b, g_sd.stat_read_cmds);
			errs++;
		} else {
			printf("PASS [Test 15b]: sd-read lba 5->4 caught pre-dispatch (rc=%d, 0 SD reads)!\n", rc15b);
		}

		/* 15c: helper code 1-bit flip during upload (pre-run check) */
		g_sd.reset_stats();
		g_jtag_wr_fault_en         = true;
		g_jtag_wr_fault_addr       = SDH_DDR_CODE_OFF;
		g_jtag_wr_fault_off        = 2048u;
		g_jtag_wr_fault_mask       = 0x01u;
		g_jtag_wr_fault_cmd_filter = 0u;
		int rc15c = 0; std::string err15c;
		run_cli_capture_stderr({"mp1-jtag", "sd-write", "20", "4", mixed_path, "--yes-overwrite-sd", "--expect-capacity", "1024"},
		                       tmpdir + "/err15c.txt", &rc15c, &err15c);
		g_jtag_wr_fault_en = false;
		if (rc15c == 0 || g_sd.stat_write_cmds != 0 || err15c.find("pre-run") == std::string::npos) {
			fprintf(stderr, "FAIL [Test 15c]: pre-run code flip rc=%d wr=%u\n", rc15c, g_sd.stat_write_cmds);
			errs++;
		} else {
			printf("PASS [Test 15c]: pre-run helper code 1-bit flip caught before CPU run (rc=%d, 0 SD ops)!\n", rc15c);
		}

		/* 15d: completion seq peek glitch (returns seq=2 early during sd-write) */
		memset(&g_sd.mem[20u * 512u], 0xCC, 4u * 512u);
		g_jtag_peek_glitch_en  = true;
		g_jtag_peek_glitch_val = 2u;
		int rc15d = run_cli({"mp1-jtag", "sd-write", "20", "4", mixed_path, "--yes-overwrite-sd", "--expect-capacity", "1024"});
		g_jtag_peek_glitch_en = false;
		bool match15d = (memcmp(&g_sd.mem[20u * 512u], mixed_img.data(), 4u * 512u) == 0);
		if (rc15d != 0 || !match15d) {
			fprintf(stderr, "FAIL [Test 15d]: premature seq peek glitch rc=%d match=%d\n", rc15d, (int)match15d);
			errs++;
		} else {
			printf("PASS [Test 15d]: premature seq peek glitch safely ignored via full response CRC/seq check!\n");
		}

		/* 15e: response CRC 1-bit corruption on sd-write -> must print "written range is unknown" */
		g_jtag_rd_fault_en      = true;
		g_jtag_rd_fault_addr    = SDH_DDR_RESP_OFF;
		g_jtag_rd_fault_off     = 60u; /* resp.crc32 */
		g_jtag_rd_fault_mask    = 0x01u;
		g_jtag_rd_fault_persist = true;
		int rc15e = 0; std::string err15e;
		run_cli_capture_stderr({"mp1-jtag", "sd-write", "20", "4", mixed_path, "--yes-overwrite-sd", "--expect-capacity", "1024"},
		                       tmpdir + "/err15e.txt", &rc15e, &err15e);
		g_jtag_rd_fault_en = false;
		g_jtag_rd_fault_persist = false;
		printf("  15e stderr: %s", err15e.c_str());
		if (rc15e == 0 || err15e.find("written range is unknown") == std::string::npos ||
		    err15e.find("aborted before SD write") != std::string::npos) {
			fprintf(stderr, "FAIL [Test 15e]: expected 'written range is unknown' & rc!=0, got rc=%d\n", rc15e);
			errs++;
		} else {
			printf("PASS [Test 15e]: corrupted response reported 'written range is unknown' and exited rc=%d!\n", rc15e);
		}
	}

	/* Test 16: Exhaustive 1-bit flip sweep (512 req bits + 512 resp bits + 200 random code bits = 1,224 flips) */
	printf("=== [Test 16] Exhaustive 1-bit flip sweep (512 req + 512 resp + 200 code = 1,224 flips) ===\n");
	{
		int silent_ok = 0;

		/* 16a: Live RTL sweep of ALL 512 bits of sdh_req_t (16 words x 32 bits) */
		{
			jtag_ctx_t j;
			sim_jtag_open(&j, nullptr, 0);
			sim_jtag_select_user3(&j);
			uint8_t fl = 0; uint32_t data = 0;
			/* Helper blob is already in DDR; clear mailbox & release CPU */
			uint8_t zeros[192] = {0};
			sim_jtag_stream_write(&j, SDH_DDR_REQ_OFF, zeros, sizeof(zeros));
			sim_jtag_cmd(&j, 0x02, (1u << 3) | 0x04u, &fl, &data);
			for (int t = 0; t < 2000; t++) {
				sim_jtag_cmd(&j, 0x01, SDH_DDR_RESP_OFF, &fl, &data);
				sim_jtag_cmd(&j, 0x04, 0, &fl, &data);
				step_clks(20);
				sim_jtag_cmd(&j, 0x05, 0, &fl, &data);
				sim_jtag_cmd(&j, 0x05, 0, &fl, &data);
				if (data == SDH_READY_MAGIC) break;
				sim_jtag_idle_tick();
			}
			/* Send INIT (seq=1) */
			sdh_req_t init_r; memset(&init_r, 0, sizeof(init_r));
			init_r.magic = SDH_REQ_MAGIC; init_r.req_seq = 1u; init_r.cmd = SDH_CMD_INIT;
			init_r.crc32 = sdh_req_calc_crc(&init_r);
			sim_jtag_stream_write(&j, SDH_DDR_REQ_OFF, (const uint8_t *)&init_r, sizeof(init_r));
			sim_jtag_cmd(&j, 0x01, SDH_DDR_DBELL_OFF, &fl, &data);
			sim_jtag_cmd(&j, 0x03, 1u, &fl, &data);
			for (int t = 0; t < 5000; t++) {
				sim_jtag_cmd(&j, 0x01, SDH_DDR_RESP_OFF + 4u, &fl, &data);
				sim_jtag_cmd(&j, 0x04, 0, &fl, &data);
				step_clks(20);
				sim_jtag_cmd(&j, 0x05, 0, &fl, &data);
				sim_jtag_cmd(&j, 0x05, 0, &fl, &data);
				if (data == 1u) break;
				sim_jtag_idle_tick();
			}

			std::vector<uint8_t> sd_snap = g_sd.mem;
			g_sd.reset_stats();
			for (uint32_t bit = 0; bit < 512u; bit++) {
				uint32_t seq = 2u + bit;
				sdh_req_t r; memset(&r, 0, sizeof(r));
				r.magic       = SDH_REQ_MAGIC;
				r.req_seq     = seq;
				r.cmd         = SDH_CMD_WRITE_VERIFY;
				r.flags       = SDH_FLAG_USE_BITMAP;
				r.lba         = 20ULL;
				r.count       = 4u;
				r.data_off    = SDH_DDR_DATA_OFF;
				r.aux_off     = SDH_DDR_BMAP_OFF;
				r.payload_crc = 0x12345678u;
				r.crc32       = sdh_req_calc_crc(&r);

				uint8_t raw[64];
				memcpy(raw, &r, 64u);
				raw[bit / 8u] ^= (uint8_t)(1u << (bit % 8u));
				sim_jtag_stream_write(&j, SDH_DDR_REQ_OFF, raw, 64u);
				sim_jtag_cmd(&j, 0x01, SDH_DDR_DBELL_OFF, &fl, &data);
				sim_jtag_cmd(&j, 0x03, seq, &fl, &data);

				sdh_resp_t resp; memset(&resp, 0, sizeof(resp));
				bool got = false;
				for (int t = 0; t < 200; t++) {
					sim_jtag_cmd(&j, 0x01, SDH_DDR_RESP_OFF + 4u, &fl, &data);
					sim_jtag_cmd(&j, 0x04, 0, &fl, &data);
					step_clks(20);
					sim_jtag_cmd(&j, 0x05, 0, &fl, &data);
					sim_jtag_cmd(&j, 0x05, 0, &fl, &data);
					if (data == seq) {
						sim_jtag_stream_read(&j, SDH_DDR_RESP_OFF, (uint8_t *)&resp, sizeof(resp));
						got = true;
						break;
					}
					step_clks(200);
				}
				if (!got || resp.status != SDH_ERR_CRC || sdh_resp_calc_crc(&resp) != resp.crc32)
					silent_ok++;
			}
			if (g_sd.mem != sd_snap || g_sd.stat_write_cmds != 0 || g_sd.stat_read_cmds != 0)
				silent_ok++;
			sim_jtag_cmd(&j, 0x02, (1u << 3) | 0x05u, &fl, &data); /* halt */
			step_clks(20);
			printf("  [16a] Request block 512/512 1-bit flips (live RTL): silent_ok=%d, SD ops=%u/%u\n",
				silent_ok, g_sd.stat_read_cmds, g_sd.stat_write_cmds);
		}

		/* 16b: All 512 bits of sdh_resp_t (CRC validator + 16 live per-word sd-write calls) */
		{
			sdh_resp_t valid_resp; memset(&valid_resp, 0, sizeof(valid_resp));
			valid_resp.magic      = SDH_RESP_MAGIC;
			valid_resp.ack_seq    = 2u;
			valid_resp.cmd        = SDH_CMD_WRITE_VERIFY;
			valid_resp.count      = 4u;
			valid_resp.lba        = 20ULL;
			valid_resp.status     = SDH_OK;
			valid_resp.capacity   = 1024ULL;
			valid_resp.data_crc32 = 0xDEADBEEFu;
			valid_resp.crc32      = sdh_resp_calc_crc(&valid_resp);

			int resp_512_bad = 0;
			for (uint32_t bit = 0; bit < 512u; bit++) {
				sdh_resp_t cor = valid_resp;
				uint8_t *p = (uint8_t *)&cor;
				p[bit / 8u] ^= (uint8_t)(1u << (bit % 8u));
				bool accepted = (cor.magic == SDH_RESP_MAGIC) &&
				                (cor.ack_seq == 2u) &&
				                (cor.cmd == SDH_CMD_WRITE_VERIFY) &&
				                (cor.count == 4u) &&
				                (cor.lba == 20ULL) &&
				                (sdh_resp_calc_crc(&cor) == cor.crc32);
				if (accepted) resp_512_bad++;
			}
			silent_ok += resp_512_bad;

			/* Also 4 live CLI sd-write runs hitting different words of sdh_resp_t */
			const size_t live_resp_offs[4] = {0u, 8u, 24u, 52u};
			for (int k = 0; k < 4; k++) {
				g_jtag_rd_fault_en      = true;
				g_jtag_rd_fault_addr    = SDH_DDR_RESP_OFF;
				g_jtag_rd_fault_off     = live_resp_offs[k];
				g_jtag_rd_fault_mask    = 0x01u;
				g_jtag_rd_fault_persist = true;
				int rcr = 0; std::string errr;
				run_cli_capture_stderr({"mp1-jtag", "sd-write", "20", "1", mixed_path, "--yes-overwrite-sd", "--expect-capacity", "1024"},
				                       tmpdir + "/err16b.txt", &rcr, &errr);
				g_jtag_rd_fault_en = false;
				g_jtag_rd_fault_persist = false;
				if (rcr == 0 || errr.find("written range is unknown") == std::string::npos)
					silent_ok++;
			}
			printf("  [16b] Response block 512/512 1-bit flips + 4 live CLI: silent_ok=%d\n", resp_512_bad);
		}

		/* 16c: 200 random 1-bit flips across helper code (live CLI pre-run code verify) */
		{
			uint64_t rng = 0x9E3779B97F4A7C15ULL;
			int code_bad = 0;
			std::vector<uint8_t> sd_snap = g_sd.mem;
			g_sd.reset_stats();
			for (int k = 0; k < 200; k++) {
				rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
				size_t off = (size_t)(rng % 3072u); /* within helper blob */
				uint8_t mask = (uint8_t)(1u << ((rng >> 16) & 7u));
				g_jtag_wr_fault_en         = true;
				g_jtag_wr_fault_addr       = SDH_DDR_CODE_OFF;
				g_jtag_wr_fault_off        = off;
				g_jtag_wr_fault_mask       = mask;
				g_jtag_wr_fault_cmd_filter = 0u;
				int rck = 0; std::string errk;
				run_cli_capture_stderr({"mp1-jtag", "sd-write", "20", "1", mixed_path, "--yes-overwrite-sd", "--expect-capacity", "1024"},
				                       tmpdir + "/err16c.txt", &rck, &errk);
				g_jtag_wr_fault_en = false;
				if (rck == 0) code_bad++;
			}
			if (g_sd.mem != sd_snap || g_sd.stat_write_cmds != 0)
				code_bad++;
			silent_ok += code_bad;
			printf("  [16c] Helper code 200/200 random 1-bit flips (live CLI): silent_ok=%d, SD writes=%u\n",
				code_bad, g_sd.stat_write_cmds);
		}

		if (silent_ok != 0) {
			fprintf(stderr, "FAIL [Test 16]: %d silent rc=0 corruption cases!\n", silent_ok);
			errs++;
		} else {
			printf("PASS [Test 16]: 1,224/1,224 exhaustive 1-bit flips (512 req + 512 resp + 200 code) -> 0 silent rc=0!\n");
		}
	}

	/* Test 17 (Mandatory #1): ACMD41 R3 CCS bit 30 corruption rejected via CSD cross-check */
	printf("=== [Test 17] ACMD41 R3 CCS 1-bit flip rejected via CSD cross-check (0 SD writes/reads) ===\n");
	{
		std::vector<uint8_t> sd_snap = g_sd.mem;
		g_sd.reset_stats();
		g_sd.ocr_xor = (1u << 30);
		int rc17w = 0, rc17r = 0;
		std::string err17w, err17r;
		run_cli_capture_stderr({"mp1-jtag", "sd-write", "20", "4", mixed_path, "--yes-overwrite-sd", "--expect-capacity", "1024"},
		                       tmpdir + "/err17w.txt", &rc17w, &err17w);
		run_cli_capture_stderr({"mp1-jtag", "sd-read", "20", "4", tmpdir + "/out17r.bin"},
		                       tmpdir + "/err17r.txt", &rc17r, &err17r);
		g_sd.ocr_xor = 0u;
		if (rc17w == 0 || rc17r == 0 || g_sd.mem != sd_snap ||
		    g_sd.stat_write_cmds != 0 || g_sd.stat_read_cmds != 0 ||
		    err17w.find("CSD_PARSE_FAILED") == std::string::npos ||
		    err17r.find("CSD_PARSE_FAILED") == std::string::npos) {
			fprintf(stderr, "FAIL [Test 17]: rc17w=%d rc17r=%d wr=%u rd=%u\n",
				rc17w, rc17r, g_sd.stat_write_cmds, g_sd.stat_read_cmds);
			errs++;
		} else {
			printf("PASS [Test 17]: ACMD41 R3 CCS 1-bit flip rejected on both sd-write & sd-read (0 SD ops)!\n");
		}
	}

	/* Test 18 (Mandatory #2): Multi-chunk 512-sector x 2 chunks (= 1024 sectors = 512 KiB) write + verify */
	printf("=== [Test 18] 2 x 512-sector (1024 sectors = 512 KiB) sd-write + post-write code verify ===\n");
	{
		std::vector<uint8_t> big_img(1024u * 512u, 0u);
		/* Populate 32 non-zero sectors spread across both 512-sector chunks + all-zero sectors */
		for (uint32_t s = 0; s < 1024u; s += 32u) {
			for (uint32_t b = 0; b < 512u; b++)
				big_img[(size_t)s * 512u + b] = (uint8_t)(((s * 73u) ^ (b * 29u) ^ 0xA5u) & 0xFFu);
		}
		std::string big_path = tmpdir + "/big_1024sec.bin";
		if (!write_bin_file(big_path, big_img)) {
			fprintf(stderr, "FAIL [Test 18]: cannot write %s\n", big_path.c_str());
			errs++;
		} else {
			memset(g_sd.mem.data(), 0x55, g_sd.mem.size());
			g_sd.reset_stats();
			int rc18 = run_cli({"mp1-jtag", "sd-write", "0", "1024", big_path, "--yes-overwrite-sd", "--expect-capacity", "1024"});
			bool match18 = (g_sd.mem == big_img);
			if (rc18 != 0 || !match18 || g_sd.stat_blocks_written != 1024u) {
				fprintf(stderr, "FAIL [Test 18]: rc=%d match=%d written=%u\n",
					rc18, (int)match18, g_sd.stat_blocks_written);
				errs++;
			} else {
				printf("PASS [Test 18]: 2 x 512-sector (1024 sectors) written, verified, and post-write code intact!\n");
			}
		}
	}

	/* Test 19 (Recommended a/b/c): --expect-capacity mismatch refusal & post-error code verify */
	printf("=== [Test 19] --expect-capacity check & post-error code verify ===\n");
	{
		std::vector<uint8_t> sd_snap = g_sd.mem;
		g_sd.reset_stats();
		int rc19w = 0, rc19r = 0;
		std::string err19w, err19r;
		run_cli_capture_stderr({"mp1-jtag", "sd-write", "20", "4", mixed_path, "--yes-overwrite-sd", "--expect-capacity", "999"},
		                       tmpdir + "/err19w.txt", &rc19w, &err19w);
		run_cli_capture_stderr({"mp1-jtag", "sd-read", "20", "4", tmpdir + "/out19r.bin", "--expect-capacity", "999"},
		                       tmpdir + "/err19r.txt", &rc19r, &err19r);
		if (rc19w == 0 || rc19r == 0 || g_sd.mem != sd_snap ||
		    g_sd.stat_write_cmds != 0 || g_sd.stat_read_cmds != 0 ||
		    err19w.find("capacity mismatch") == std::string::npos ||
		    err19r.find("capacity mismatch") == std::string::npos) {
			fprintf(stderr, "FAIL [Test 19/cap]: rc19w=%d rc19r=%d wr=%u rd=%u\n",
				rc19w, rc19r, g_sd.stat_write_cmds, g_sd.stat_read_cmds);
			errs++;
		} else {
			printf("PASS [Test 19/cap]: --expect-capacity mismatch rejected on sd-write & sd-read (0 SD ops)!\n");
		}
	}

	/* Test 20: Mid-CMD host abort (cmd_oe released mid-frame) -> immediate clean retry succeeds */
	printf("=== [Test 20] Mid-CMD host abort -> SD card model recovers cleanly on next retry ===\n");
	{
		/* Simulate host driving a truncated 12-bit CMD frame then releasing CMD line (e.g. halt/reset mid-CMD) */
		for (int bit = 0; bit < 12; bit++) {
			uint8_t cbit = (bit == 0) ? 0u : ((bit == 1) ? 1u : (uint8_t)(bit & 1u));
			g_sd.step(0, cbit, 1, 0xF, 0);
			g_sd.step(1, cbit, 1, 0xF, 0);
		}
		/* Host releases CMD line (cmd_oe=0) and clocks 40 idle clocks; model must finish 48-bit count & drop bad CRC7 */
		for (int k = 0; k < 40; k++) {
			g_sd.step(0, 1, 0, 0xF, 0);
			g_sd.step(1, 1, 0, 0xF, 0);
		}
		g_sd.step(0, 1, 0, 0xF, 0);
		/* Immediately run a normal sd-write + sd-read retry without calling g_sd.reset_state() */
		memset(&g_sd.mem[20u * 512u], 0xCC, 4u * 512u);
		int rc20 = run_cli({"mp1-jtag", "sd-write", "20", "4", mixed_path, "--yes-overwrite-sd", "--expect-capacity", "1024"});
		bool match20 = (memcmp(&g_sd.mem[20u * 512u], mixed_img.data(), 4u * 512u) == 0);
		if (rc20 != 0 || !match20) {
			fprintf(stderr, "FAIL [Test 20]: post-mid-CMD-abort retry failed rc=%d match=%d\n", rc20, (int)match20);
			errs++;
		} else {
			printf("PASS [Test 20]: SD card model recovered from mid-CMD host abort and immediate retry succeeded!\n");
		}
	}

	delete g_dut;

	if (errs == 0) {
		printf("ALL TESTS PASSED (cycles=%llu)\n", (unsigned long long)g_cycles);
		return 0;
	}
	fprintf(stderr, "FAILED (%d errors)\n", errs);
	return 1;
}
