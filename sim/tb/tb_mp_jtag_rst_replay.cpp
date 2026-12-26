/*
 * Moonphaser SoC v1 — Real-RTL Verilator Testbench for mp_jtag_debug
 *                     Peripheral-Reset Replay Prevention & Overlap Sweep
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 *
 * Instantiates real rtl/soc/mp1/jtag/mp_jtag_debug.v (+ am_sync.v) and verifies:
 *   Matrix A: All 11 commands x 2 request parities (even/odd) x 3 reset timings
 *             (after completion, mid-execution/mid-AXI-wait, mid-synchronizer)
 *             x 4 clock modes (TCK stopped + 3 clk/tck ratios).
 *   Matrix B: Reset-release vs new-request overlap sweep across clk offsets
 *             -6 .. +6 x 4 sub-cycle phases x 2 prior parities.
 */

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "Vmp_jtag_debug.h"
#include "verilated.h"

namespace {

constexpr uint8_t CMD_NOP           = 0x00;
constexpr uint8_t CMD_SET_ADDR      = 0x01;
constexpr uint8_t CMD_SET_CTRL      = 0x02;
constexpr uint8_t CMD_WRITE32       = 0x03;
constexpr uint8_t CMD_READ32        = 0x04;
constexpr uint8_t CMD_GET_DATA      = 0x05;
constexpr uint8_t CMD_UART_POP4     = 0x06;
constexpr uint8_t CMD_UART_RX_PUSH  = 0x07;
constexpr uint8_t CMD_UART_STAT     = 0x08;
constexpr uint8_t CMD_ERR_STAT      = 0x09;
constexpr uint8_t CMD_STREAM_WR_ARM = 0x10;
constexpr uint8_t CMD_STREAM_RD_ARM = 0x11;

constexpr uint8_t FLAG_BUSY         = (1u << 0);
constexpr uint8_t FLAG_CPU_HOLD     = (1u << 2);
constexpr uint8_t FLAG_SIG          = (1u << 7);
constexpr uint32_t MAGIC_ID         = 0x4D504A31u;

struct ClockMode {
	const char *name;
	uint64_t    clk_half_ps;
	uint64_t    tck_half_ps;
	bool        stop_tck_during_rst;
};

static const ClockMode kClockModes[] = {
	{"tck_stopped",       5000, 20000, true},
	{"fast_clk_slow_tck", 5000, 23000, false},
	{"near_1_to_1",      10000, 11000, false},
	{"slow_clk_fast_tck",17000,  5000, false},
};

enum TestCmd {
	TC_SET_CTRL_RUN = 0,
	TC_SET_CTRL_HALT,
	TC_WRITE32,
	TC_WRITE256,
	TC_READ32,
	TC_READ256,
	TC_UART_POP4,
	TC_UART_RX_PUSH,
	TC_UART_STAT,
	TC_ERR_STAT_READ,
	TC_ERR_STAT_CLR,
	TC_COUNT
};

static const char *kCmdNames[TC_COUNT] = {
	"SET_CTRL_RUN",
	"SET_CTRL_HALT",
	"WRITE32",
	"WRITE256",
	"READ32",
	"READ256",
	"UART_POP4",
	"UART_RX_PUSH",
	"UART_STAT",
	"ERR_STAT_READ",
	"ERR_STAT_CLR"
};

enum ResetTiming {
	RT_AFTER_DONE = 0,
	RT_MID_EXEC,
	RT_MID_SYNC,
	RT_COUNT
};

static const char *kTimingNames[RT_COUNT] = {
	"after_done",
	"mid_exec",
	"mid_sync"
};

struct Harness {
	Vmp_jtag_debug *dut = nullptr;

	uint64_t now_ps       = 0;
	uint64_t clk_half_ps  = 5000;
	uint64_t tck_half_ps  = 20000;
	uint64_t next_clk_ps  = 5000;
	uint64_t next_tck_ps  = 20000;
	bool     tck_enabled  = true;

	/* Simple 64-line (256-bit) DDR model */
	uint32_t mem[64][8];
	bool     axi_stall    = false;
	bool     wr_aw_seen   = false;
	bool     wr_w_seen    = false;
	uint32_t wr_line      = 0;
	uint32_t wr_data[8];
	uint32_t wr_strb      = 0;
	bool     b_pending    = false;
	bool     r_pending    = false;
	uint32_t rd_line      = 0;

	/* Counters */
	int axi_wr_cnt        = 0;
	int axi_rd_cnt        = 0;
	int uart_push_cnt     = 0;
	uint8_t last_uart_push = 0;

	/* Post-reset strict monitor */
	bool mon_active       = false;
	int  mon_aw_cnt       = 0;
	int  mon_w_cnt        = 0;
	int  mon_ar_cnt       = 0;
	int  mon_uart_push    = 0;
	int  mon_err_clr      = 0;
	int  mon_hold_drop    = 0;

	/* Optional UART snoop injection on first N clk edges after rst_n release */
	int  snoop_inject_rem = 0;
	uint8_t snoop_byte    = 0x41;

	/* Pending TAP drive values applied on next negedge tck */
	uint8_t tap_capture   = 0;
	uint8_t tap_shift     = 0;
	uint8_t tap_update    = 0;
	uint8_t tap_tdi       = 0;

	/* Track req_t parity (number of commands that toggle req_t) */
	int req_toggle_cnt    = 0;

	~Harness() { delete dut; }

	void init(uint64_t c_half, uint64_t t_half) {
		delete dut;
		dut = new Vmp_jtag_debug();

		clk_half_ps = c_half;
		tck_half_ps = t_half;
		now_ps      = 0;
		next_clk_ps = c_half;
		next_tck_ps = t_half;
		tck_enabled = true;

		memset(mem, 0, sizeof(mem));
		memset(wr_data, 0, sizeof(wr_data));
		axi_stall      = false;
		wr_aw_seen     = false;
		wr_w_seen      = false;
		b_pending      = false;
		r_pending      = false;
		axi_wr_cnt     = 0;
		axi_rd_cnt     = 0;
		uart_push_cnt  = 0;
		last_uart_push = 0;
		clear_monitors();
		snoop_inject_rem = 0;
		req_toggle_cnt = 0;

		dut->clk                 = 0;
		dut->rst_n               = 0;
		dut->tck                 = 0;
		dut->tdi                 = 0;
		dut->sel                 = 1;
		dut->capture             = 0;
		dut->shift               = 0;
		dut->update              = 0;
		dut->ddr_cal_done_i      = 1;
		dut->soc_rst_n_i         = 0;
		dut->err_caps_i          = 0x00000003u;
		dut->err_mmio_fault_i    = 0x00000000u;
		dut->err_memerr_stat_i   = 0x00010201u;
		dut->err_memerr_addr_lo_i= 0x80001000u;
		dut->err_memerr_addr_hi_i= 0x00000000u;
		dut->uart_snoop_valid_i  = 0;
		dut->uart_snoop_byte_i   = 0;
		dut->m_ddr_awready       = 1;
		dut->m_ddr_wready        = 1;
		dut->m_ddr_bid           = 0;
		dut->m_ddr_bresp         = 0;
		dut->m_ddr_bvalid        = 0;
		dut->m_ddr_arready       = 1;
		dut->m_ddr_rid           = 0;
		dut->m_ddr_rresp         = 0;
		dut->m_ddr_rlast         = 0;
		dut->m_ddr_rvalid        = 0;
		for (int i = 0; i < 8; i++)
			dut->m_ddr_rdata[i] = 0;
		dut->eval();

		step_clk_cycles(6);
		dut->rst_n = 1;
		dut->eval();
		step_clk_cycles(6);
	}

	void clear_monitors() {
		mon_active    = false;
		mon_aw_cnt    = 0;
		mon_w_cnt     = 0;
		mon_ar_cnt    = 0;
		mon_uart_push = 0;
		mon_err_clr   = 0;
		mon_hold_drop = 0;
	}

	void reset_axi_slave() {
		wr_aw_seen = false;
		wr_w_seen  = false;
		b_pending  = false;
		r_pending  = false;
		dut->m_ddr_bvalid = 0;
		dut->m_ddr_rvalid = 0;
		dut->m_ddr_rlast  = 0;
		dut->m_ddr_awready = 1;
		dut->m_ddr_wready  = 1;
		dut->m_ddr_arready = 1;
	}

	void on_clk_posedge_pre() {
		/* Drive soc_rst_n_i from rst_n and cpu_hold_rst_o */
		dut->soc_rst_n_i = (dut->rst_n && !dut->cpu_hold_rst_o) ? 1 : 0;

		/* Optional UART snoop injection right after rst_n release */
		if (dut->rst_n && snoop_inject_rem > 0) {
			dut->uart_snoop_valid_i = 1;
			dut->uart_snoop_byte_i  = snoop_byte++;
			snoop_inject_rem--;
		} else {
			dut->uart_snoop_valid_i = 0;
		}

		/* Drive AXI slave outputs */
		dut->m_ddr_awready = (!b_pending && !wr_aw_seen) ? 1 : 0;
		dut->m_ddr_wready  = (!b_pending && !wr_w_seen) ? 1 : 0;
		dut->m_ddr_bvalid  = (b_pending && !axi_stall) ? 1 : 0;
		dut->m_ddr_bresp   = 0;
		dut->m_ddr_arready = (!r_pending) ? 1 : 0;
		dut->m_ddr_rvalid  = (r_pending && !axi_stall) ? 1 : 0;
		dut->m_ddr_rlast   = (r_pending && !axi_stall) ? 1 : 0;
		dut->m_ddr_rresp   = 0;
		for (int i = 0; i < 8; i++)
			dut->m_ddr_rdata[i] = mem[rd_line & 63u][i];

		dut->eval();

		if (mon_active && dut->rst_n) {
			if (dut->err_memerr_clr_o) mon_err_clr++;
			if (dut->m_ddr_awvalid)    mon_aw_cnt++;
			if (dut->m_ddr_wvalid)     mon_w_cnt++;
			if (dut->m_ddr_arvalid)    mon_ar_cnt++;
			if (dut->uart_rx_inj_valid_o) mon_uart_push++;
			if (!dut->cpu_hold_rst_o)  mon_hold_drop++;
		}

		/* Sample AXI handshakes before posedge */
		if (!dut->rst_n) {
			wr_aw_seen = false;
			wr_w_seen  = false;
			b_pending  = false;
			r_pending  = false;
		} else {
			if (dut->uart_rx_inj_valid_o) {
				uart_push_cnt++;
				last_uart_push = dut->uart_rx_inj_byte_o;
			}
			if (dut->m_ddr_awvalid && dut->m_ddr_awready) {
				wr_aw_seen = true;
				wr_line    = (dut->m_ddr_awaddr >> 5) & 63u;
				axi_wr_cnt++;
			}
			if (dut->m_ddr_wvalid && dut->m_ddr_wready) {
				wr_w_seen = true;
				wr_strb   = dut->m_ddr_wstrb;
				for (int i = 0; i < 8; i++)
					wr_data[i] = dut->m_ddr_wdata[i];
			}
			if (wr_aw_seen && wr_w_seen) {
				for (int b = 0; b < 32; b++) {
					if (wr_strb & (1u << b)) {
						int w = b / 4;
						int sh = (b % 4) * 8;
						uint32_t byte_val = (wr_data[w] >> sh) & 0xFFu;
						mem[wr_line][w] = (mem[wr_line][w] & ~(0xFFu << sh)) | (byte_val << sh);
					}
				}
				wr_aw_seen = false;
				wr_w_seen  = false;
				b_pending  = true;
			} else if (dut->m_ddr_bvalid && dut->m_ddr_bready) {
				b_pending = false;
			}

			if (dut->m_ddr_arvalid && dut->m_ddr_arready) {
				r_pending = true;
				rd_line   = (dut->m_ddr_araddr >> 5) & 63u;
				axi_rd_cnt++;
			} else if (dut->m_ddr_rvalid && dut->m_ddr_rready) {
				r_pending = false;
			}
		}
	}

	void on_clk_posedge_post() {
		dut->soc_rst_n_i = (dut->rst_n && !dut->cpu_hold_rst_o) ? 1 : 0;
		dut->eval();
		if (mon_active && dut->rst_n) {
			if (dut->m_ddr_awvalid)       mon_aw_cnt++;
			if (dut->m_ddr_wvalid)        mon_w_cnt++;
			if (dut->m_ddr_arvalid)       mon_ar_cnt++;
			if (dut->uart_rx_inj_valid_o) mon_uart_push++;
			if (!dut->cpu_hold_rst_o)     mon_hold_drop++;
		}
	}

	/* Advance to the next clock event (clk or tck) */
	void advance_next_event() {
		bool do_clk = false;
		bool do_tck = false;

		if (!tck_enabled) {
			now_ps = next_clk_ps;
			do_clk = true;
		} else if (next_clk_ps < next_tck_ps) {
			now_ps = next_clk_ps;
			do_clk = true;
		} else if (next_tck_ps < next_clk_ps) {
			now_ps = next_tck_ps;
			do_tck = true;
		} else {
			now_ps = next_clk_ps;
			do_clk = true;
			do_tck = true;
		}

		bool clk_rising = do_clk && (dut->clk == 0);
		if (clk_rising)
			on_clk_posedge_pre();

		if (do_clk) {
			dut->clk ^= 1;
			next_clk_ps += clk_half_ps;
		}
		if (do_tck) {
			if (dut->tck == 0) {
				/* posedge tck */
				dut->tck = 1;
			} else {
				/* negedge tck: update TAP inputs for next posedge */
				dut->tck     = 0;
				dut->capture = tap_capture;
				dut->shift   = tap_shift;
				dut->update  = tap_update;
				dut->tdi     = tap_tdi;
			}
			next_tck_ps += tck_half_ps;
		}
		dut->eval();

		if (clk_rising)
			on_clk_posedge_post();
	}

	void step_clk_cycles(int n) {
		int seen = 0;
		while (seen < n) {
			uint8_t prev_clk = dut->clk;
			advance_next_event();
			if (prev_clk == 0 && dut->clk == 1)
				seen++;
		}
	}

	/* Perform exactly one TCK cycle with given capture/shift/update/tdi.
	 * Returns TDO sampled right before posedge tck. */
	uint8_t tck_pulse(uint8_t cap, uint8_t sh, uint8_t upd, uint8_t tdi_v) {
		tck_enabled = true;
		if (next_tck_ps <= now_ps)
			next_tck_ps = now_ps + tck_half_ps;

		/* If tck is currently high, advance to negedge first */
		while (dut->tck == 1) {
			tap_capture = cap;
			tap_shift   = sh;
			tap_update  = upd;
			tap_tdi     = tdi_v;
			advance_next_event();
		}
		/* Drive TAP inputs while tck==0 */
		dut->capture = cap;
		dut->shift   = sh;
		dut->update  = upd;
		dut->tdi     = tdi_v;
		dut->eval();

		/* Advance until posedge tck */
		uint8_t tdo_val = 0;
		while (dut->tck == 0) {
			tdo_val = dut->tdo & 1u;
			advance_next_event();
		}
		/* Clear TAP controls on following negedge */
		tap_capture = 0;
		tap_shift   = 0;
		tap_update  = 0;
		tap_tdi     = 0;
		while (dut->tck == 1)
			advance_next_event();
		return tdo_val;
	}

	void jtag_cmd(uint8_t op, uint32_t arg, uint8_t *fl_out = nullptr, uint32_t *data_out = nullptr,
	              bool count_toggle = true) {
		uint64_t tx = (uint64_t)op | ((uint64_t)arg << 8);
		uint64_t rx = 0;

		tck_pulse(1, 0, 0, 0);
		for (int b = 0; b < 40; b++) {
			uint8_t tdo = tck_pulse(0, 1, 0, (uint8_t)((tx >> b) & 1u));
			rx |= ((uint64_t)tdo << b);
		}
		tck_pulse(0, 0, 1, 0);

		if (count_toggle &&
		    (op == CMD_SET_CTRL || op == CMD_WRITE32 || op == CMD_READ32 ||
		     op == CMD_UART_POP4 || op == CMD_UART_RX_PUSH || op == CMD_UART_STAT ||
		     op == CMD_ERR_STAT || op == CMD_STREAM_RD_ARM)) {
			req_toggle_cnt++;
		}
		if (fl_out)   *fl_out   = (uint8_t)(rx & 0xFFu);
		if (data_out) *data_out = (uint32_t)((rx >> 8) & 0xFFFFFFFFu);
	}

	bool wait_busy_clear(int max_polls, uint8_t *fl_out = nullptr, uint32_t *data_out = nullptr) {
		for (int i = 0; i < max_polls; i++) {
			uint8_t fl = 0;
			uint32_t d = 0;
			jtag_cmd(CMD_NOP, 0, &fl, &d, false);
			if (fl_out) *fl_out = fl;
			if (data_out) *data_out = d;
			if ((fl & FLAG_BUSY) == 0)
				return true;
			step_clk_cycles(2);
		}
		return false;
	}

	void snoop_bytes(int count, uint8_t start_byte) {
		for (int i = 0; i < count; i++) {
			dut->uart_snoop_valid_i = 1;
			dut->uart_snoop_byte_i  = (uint8_t)(start_byte + i);
			step_clk_cycles(1);
		}
		dut->uart_snoop_valid_i = 0;
		step_clk_cycles(2);
	}

	void issue_write256(uint32_t addr, uint32_t word_pattern, bool disarm_after) {
		jtag_cmd(CMD_SET_ADDR, addr);
		jtag_cmd(CMD_STREAM_WR_ARM, 0);
		tck_pulse(1, 0, 0, 0); /* Capture-DR */
		for (int b = 0; b < 256; b++) {
			uint8_t bit = (uint8_t)((word_pattern >> (b & 31)) & 1u);
			tck_pulse(0, 1, 0, bit);
		}
		req_toggle_cnt++;
		if (disarm_after)
			tck_pulse(0, 0, 1, 0); /* Update-DR disarms stream mode */
	}

	void issue_read256(uint32_t addr, bool disarm_after) {
		jtag_cmd(CMD_SET_ADDR, addr);
		jtag_cmd(CMD_STREAM_RD_ARM, 0);
		if (disarm_after)
			tck_pulse(0, 0, 1, 0); /* Update-DR disarms stream mode */
	}

	void pulse_rst(int low_cycles, bool stop_tck) {
		if (stop_tck) {
			/* Bring tck low and stop it */
			while (dut->tck == 1)
				advance_next_event();
			tck_enabled = false;
		}
		dut->rst_n = 0;
		dut->eval();
		step_clk_cycles(low_cycles);

		clear_monitors();
		mon_active = true;
		dut->rst_n = 1;
		dut->eval();
	}
};

/* ============================================================================
 * Matrix A: 11 commands x 2 parities x 3 reset timings x 4 clock modes
 * ============================================================================ */
static int run_matrix_a()
{
	int errs = 0;
	int cases = 0;

	for (int cm = 0; cm < 4; cm++) {
		const ClockMode &m = kClockModes[cm];
		for (int cmd = 0; cmd < TC_COUNT; cmd++) {
			for (int parity = 0; parity < 2; parity++) {
				for (int rt = 0; rt < RT_COUNT; rt++) {
					cases++;
					Harness h;
					h.init(m.clk_half_ps, m.tck_half_ps);

					/* Pre-populate DDR memory and UART FIFO as needed */
					h.mem[0][0] = 0x11223344u;
					h.mem[1][0] = 0x55667788u;
					if (cmd == TC_UART_POP4 || cmd == TC_UART_STAT)
						h.snoop_bytes(4, 0x30);

					/* For SET_CTRL_HALT, first un-halt so halt actually changes cpu_hold */
					if (cmd == TC_SET_CTRL_HALT) {
						h.jtag_cmd(CMD_SET_CTRL, 0x08u);
						h.wait_busy_clear(32);
					}

					/* Adjust parity so that AFTER target command, (req_toggle_cnt & 1) == parity */
					if (((h.req_toggle_cnt + 1) & 1) != parity) {
						h.jtag_cmd(CMD_UART_STAT, 0u);
						h.wait_busy_clear(32);
					}

					/* Set up stall for MID_EXEC on AXI commands */
					bool is_axi = (cmd == TC_WRITE32 || cmd == TC_WRITE256 ||
					               cmd == TC_READ32  || cmd == TC_READ256);
					if (rt == RT_MID_EXEC && is_axi)
						h.axi_stall = true;

					/* Set address for memory commands */
					if (cmd == TC_WRITE32 || cmd == TC_READ32)
						h.jtag_cmd(CMD_SET_ADDR, 0x00000000u);

					/* Issue the target command; for MID_SYNC, capture right after req_t toggles */
					auto issue_target = [&](bool disarm_stream) {
						switch (cmd) {
						case TC_SET_CTRL_RUN:  h.jtag_cmd(CMD_SET_CTRL, 0x08u); break;
						case TC_SET_CTRL_HALT: h.jtag_cmd(CMD_SET_CTRL, 0x09u); break;
						case TC_WRITE32:       h.jtag_cmd(CMD_WRITE32, 0xA55A1234u); break;
						case TC_WRITE256:      h.issue_write256(0x00000020u, 0xCAFEBABEu, disarm_stream); break;
						case TC_READ32:        h.jtag_cmd(CMD_READ32, 0u); break;
						case TC_READ256:       h.issue_read256(0x00000020u, disarm_stream); break;
						case TC_UART_POP4:     h.jtag_cmd(CMD_UART_POP4, 0u); break;
						case TC_UART_RX_PUSH:  h.jtag_cmd(CMD_UART_RX_PUSH, 0x5Au); break;
						case TC_UART_STAT:     h.jtag_cmd(CMD_UART_STAT, 0u); break;
						case TC_ERR_STAT_READ: h.jtag_cmd(CMD_ERR_STAT, 0x00000000u); break;
						case TC_ERR_STAT_CLR:  h.jtag_cmd(CMD_ERR_STAT, 0x434C0002u); break;
						default: break;
						}
					};

					if (rt == RT_AFTER_DONE) {
						issue_target(true);
						if (!h.wait_busy_clear(64)) {
							fprintf(stderr, "FAIL [MatrixA setup %s/%s/p%d/%s]: busy did not clear before reset\n",
								m.name, kCmdNames[cmd], parity, kTimingNames[rt]);
							errs++;
							continue;
						}
					} else if (rt == RT_MID_EXEC) {
						if (is_axi) {
							issue_target(false);
							/* Wait until AXI slave has accepted AW+W or AR and is holding B/R response */
							int guard = 0;
							while (!h.b_pending && !h.r_pending && guard < 64) {
								h.step_clk_cycles(1);
								guard++;
							}
							if (cmd == TC_WRITE256 || cmd == TC_READ256)
								h.tck_pulse(0, 0, 1, 0); /* disarm stream mode */
						} else {
							/* Issue command, advance 2 clk cycles so FSM is in execution/P_DONE */
							issue_target(true);
							h.step_clk_cycles(2);
						}
					} else {
						/* RT_MID_SYNC: issue command, advance 1 clk cycle so req_t is inside am_sync */
						if (cmd == TC_WRITE256) {
							h.jtag_cmd(CMD_SET_ADDR, 0x00000020u);
							h.jtag_cmd(CMD_STREAM_WR_ARM, 0u);
							h.tck_pulse(1, 0, 0, 0);
							for (int b = 0; b < 256; b++)
								h.tck_pulse(0, 1, 0, (uint8_t)((0xCAFEBABEu >> (b & 31)) & 1u));
							h.req_toggle_cnt++;
							h.step_clk_cycles(1);
						} else {
							issue_target(false);
							h.step_clk_cycles(1);
						}
					}

					/* Change err_caps_i before reset release to detect ERR_STAT_READ replay */
					h.dut->err_caps_i = 0xDEADBEEFu;

					/* For UART_POP4, inject 4 bytes on cycles 1..4 after rst_n release to detect pop replay */
					if (cmd == TC_UART_POP4) {
						h.snoop_inject_rem = 4;
						h.snoop_byte       = 0x61;
					}

					/* Assert peripheral reset and release */
					h.axi_stall = false;
					h.pulse_rst(6, m.stop_tck_during_rst);

					/* Observe 24 clk cycles after reset release */
					h.step_clk_cycles(24);
					h.mon_active = false;

					/* If stream mode wasn't disarmed during MID_SYNC, disarm now after tck resumes */
					if (m.stop_tck_during_rst) {
						h.tck_enabled = true;
						h.next_tck_ps = h.now_ps + h.tck_half_ps;
						/* Advance 2 idle TCK cycles so TCK-domain status synchronizers settle */
						h.tck_pulse(0, 0, 0, 0);
						h.tck_pulse(0, 0, 0, 0);
					}
					if ((cmd == TC_WRITE256 || cmd == TC_READ256) && rt == RT_MID_SYNC) {
						h.tck_pulse(0, 0, 1, 0);
					}

					bool case_fail = false;
					if (h.mon_aw_cnt || h.mon_w_cnt || h.mon_ar_cnt) {
						fprintf(stderr, "FAIL [MatrixA %s/%s/p%d/%s]: post-reset AXI activity aw=%d w=%d ar=%d\n",
							m.name, kCmdNames[cmd], parity, kTimingNames[rt],
							h.mon_aw_cnt, h.mon_w_cnt, h.mon_ar_cnt);
						case_fail = true;
					}
					if (h.mon_uart_push) {
						fprintf(stderr, "FAIL [MatrixA %s/%s/p%d/%s]: post-reset uart_rx_push=%d\n",
							m.name, kCmdNames[cmd], parity, kTimingNames[rt], h.mon_uart_push);
						case_fail = true;
					}
					if (h.mon_err_clr) {
						fprintf(stderr, "FAIL [MatrixA %s/%s/p%d/%s]: post-reset err_memerr_clr_o=%d\n",
							m.name, kCmdNames[cmd], parity, kTimingNames[rt], h.mon_err_clr);
						case_fail = true;
					}
					if (h.mon_hold_drop || h.dut->cpu_hold_rst_o != 1) {
						fprintf(stderr, "FAIL [MatrixA %s/%s/p%d/%s]: cpu_hold dropped (%d times, cur=%d)\n",
							m.name, kCmdNames[cmd], parity, kTimingNames[rt],
							h.mon_hold_drop, (int)h.dut->cpu_hold_rst_o);
						case_fail = true;
					}

					/* Check busy returns to 0 within bounded cycles */
					uint8_t fl = 0;
					uint32_t data = 0;
					if (!h.wait_busy_clear(32, &fl, &data)) {
						fprintf(stderr, "FAIL [MatrixA %s/%s/p%d/%s]: busy stuck high (fl=0x%02x)\n",
							m.name, kCmdNames[cmd], parity, kTimingNames[rt], fl);
						case_fail = true;
					}
					if ((fl & FLAG_CPU_HOLD) == 0) {
						fprintf(stderr, "FAIL [MatrixA %s/%s/p%d/%s]: status FLAG_CPU_HOLD=0 (fl=0x%02x)\n",
							m.name, kCmdNames[cmd], parity, kTimingNames[rt], fl);
						case_fail = true;
					}

					/* For ERR_STAT_READ: verify rdata32_p was NOT overwritten by replay */
					if (cmd == TC_ERR_STAT_READ) {
						h.jtag_cmd(CMD_GET_DATA, 0u, nullptr, nullptr, false);
						h.jtag_cmd(CMD_NOP, 0u, &fl, &data, false);
						if (data != 0x00000000u) {
							fprintf(stderr, "FAIL [MatrixA %s/%s/p%d/%s]: ERR_STAT_READ replayed (rdata=0x%08x expected 0)\n",
								m.name, kCmdNames[cmd], parity, kTimingNames[rt], data);
							case_fail = true;
						}
					}

					/* For UART_POP4: verify all 4 snooped post-reset bytes remain unpopped */
					if (cmd == TC_UART_POP4) {
						h.jtag_cmd(CMD_UART_STAT, 0u);
						h.wait_busy_clear(32);
						h.jtag_cmd(CMD_GET_DATA, 0u, nullptr, nullptr, false);
						h.jtag_cmd(CMD_NOP, 0u, &fl, &data, false);
						if (data != 4u) {
							fprintf(stderr, "FAIL [MatrixA %s/%s/p%d/%s]: UART_POP4 replayed (uart_count=%u expected 4)\n",
								m.name, kCmdNames[cmd], parity, kTimingNames[rt], data);
							case_fail = true;
						}
					}

					/* Verify next issued command executes EXACTLY ONCE with correct result */
					int wr_before = h.axi_wr_cnt;
					int rd_before = h.axi_rd_cnt;
					uint32_t expected_val = 0x13570000u | (uint32_t)cases;
					h.jtag_cmd(CMD_SET_ADDR, 0x00000040u);
					h.jtag_cmd(CMD_WRITE32, expected_val);
					if (!h.wait_busy_clear(32)) {
						fprintf(stderr, "FAIL [MatrixA %s/%s/p%d/%s]: next WRITE32 busy stuck\n",
							m.name, kCmdNames[cmd], parity, kTimingNames[rt]);
						case_fail = true;
					}
					h.jtag_cmd(CMD_SET_ADDR, 0x00000040u);
					h.jtag_cmd(CMD_READ32, 0u);
					if (!h.wait_busy_clear(32)) {
						fprintf(stderr, "FAIL [MatrixA %s/%s/p%d/%s]: next READ32 busy stuck\n",
							m.name, kCmdNames[cmd], parity, kTimingNames[rt]);
						case_fail = true;
					}
					h.jtag_cmd(CMD_GET_DATA, 0u, nullptr, nullptr, false);
					h.jtag_cmd(CMD_NOP, 0u, &fl, &data, false);
					if (h.axi_wr_cnt - wr_before != 1 || h.axi_rd_cnt - rd_before != 1 || data != expected_val) {
						fprintf(stderr, "FAIL [MatrixA %s/%s/p%d/%s]: next cmd exec wr=%d rd=%d data=0x%08x exp=0x%08x\n",
							m.name, kCmdNames[cmd], parity, kTimingNames[rt],
							h.axi_wr_cnt - wr_before, h.axi_rd_cnt - rd_before, data, expected_val);
						case_fail = true;
					}

					if (case_fail) {
						errs++;
						if (errs >= 20) {
							fprintf(stderr, "FAIL [MatrixA]: stopping early after %d failures (%d cases run)\n", errs, cases);
							return errs;
						}
					}
				}
			}
		}
	}

	printf("Matrix A: %d/%d cases passed\n", cases - errs, cases);
	return errs;
}

/* ============================================================================
 * Matrix B: Reset-Release vs New-Request Overlap Sweep (-6..+6 clk x 4 phases)
 * ============================================================================ */
static int run_matrix_b()
{
	int errs = 0;
	int cases = 0;

	const uint64_t clk_half = 5000;   /* 100 MHz (10 ns period) */
	const uint64_t clk_per  = 10000;
	const uint64_t tck_half = 20000;  /* 25 MHz  (40 ns period) */

	/* Track exact 0-exec positions for prior_parity==0 (where req_t actively toggles) */
	std::vector<std::string> zero_exec_positions;
	std::vector<std::string> one_exec_positions;

	for (int prior_parity = 0; prior_parity < 2; prior_parity++) {
		for (int clk_off = -6; clk_off <= 6; clk_off++) {
			for (int phase = 0; phase < 4; phase++) {
				cases++;
				Harness h;
				h.init(clk_half, tck_half);

				/* Prime with a distinguishable previous command (UART_RX_PUSH 0xEE).
				 * For prior_parity==0: 2 commands total (UART_STAT then UART_RX_PUSH) -> req_t=0.
				 * For prior_parity==1: 1 command total (UART_RX_PUSH) -> req_t=1. */
				if (prior_parity == 0) {
					h.jtag_cmd(CMD_UART_STAT, 0u);
					h.wait_busy_clear(32);
				}
				h.jtag_cmd(CMD_UART_RX_PUSH, 0xEEu);
				h.wait_busy_clear(32);

				/* Pre-set address for the new WRITE32 request */
				h.jtag_cmd(CMD_SET_ADDR, 0x00000080u);

				/* Shift the 40-bit WRITE32 command into cmd_sr (Capture + 40x Shift),
				 * stopping BEFORE Update-DR so we can place the Update-DR posedge tck
				 * at the exact target time relative to rst_n release! */
				uint32_t new_val = 0xBEEF0000u | (uint32_t)((clk_off + 16) << 4) | (uint32_t)phase;
				uint64_t tx = (uint64_t)CMD_WRITE32 | ((uint64_t)new_val << 8);
				h.tck_pulse(1, 0, 0, 0);
				for (int b = 0; b < 40; b++)
					h.tck_pulse(0, 1, 0, (uint8_t)((tx >> b) & 1u));

				/* Stop TCK cleanly while we align rst_n release and Update-DR */
				while (h.dut->tck == 1)
					h.advance_next_event();
				h.tck_enabled = false;

				/* Align to a known posedge clk */
				h.step_clk_cycles(2);

				/* Assert rst_n = 0 for 12 clk cycles (enough room for clk_off = -6 .. +6).
				 * Record exact timestamp of rst_n release posedge (edge 1 with rst_n==1). */
				h.dut->rst_n = 0;
				h.dut->eval();

				/* Reset counters right before rst_n window */
				int old_push_before = h.uart_push_cnt;
				int wr_before       = h.axi_wr_cnt;

				/* Compute exact target timestamps:
				 *   rst_release_edge_ps = now_ps + 12 * clk_per  (first posedge clk with rst_n==1)
				 *   rst_n goes 1 at (rst_release_edge_ps - clk_half) (negedge clk before release edge)
				 *   update_tck_ps = rst_release_edge_ps + clk_off * clk_per + phase * (clk_per / 4) */
				uint64_t rst_release_edge_ps = h.now_ps + 12ULL * clk_per;
				uint64_t rst_deassert_ps     = rst_release_edge_ps - clk_half;
				int64_t  delta_ps            = (int64_t)clk_off * (int64_t)clk_per + (int64_t)phase * (int64_t)(clk_per / 4);
				uint64_t update_tck_ps       = (uint64_t)((int64_t)rst_release_edge_ps + delta_ps);
				uint64_t end_window_ps       = rst_release_edge_ps + 24ULL * clk_per;

				bool rst_deasserted = false;
				bool upd_driven     = false;
				bool upd_done       = false;
				int  hold_drops     = 0;

				while (h.now_ps < end_window_ps) {
					uint64_t next_ev = h.next_clk_ps;
					if (!rst_deasserted && rst_deassert_ps < next_ev)
						next_ev = rst_deassert_ps;
					if (!upd_driven && update_tck_ps < next_ev)
						next_ev = update_tck_ps;
					if (upd_driven && !upd_done && (update_tck_ps + tck_half) < next_ev)
						next_ev = update_tck_ps + tck_half;

					h.now_ps = next_ev;

					if (!rst_deasserted && h.now_ps == rst_deassert_ps) {
						h.dut->rst_n = 1;
						h.dut->eval();
						rst_deasserted = true;
					}

					if (!upd_driven && h.now_ps == update_tck_ps) {
						h.dut->update = 1;
						h.dut->eval();
						h.dut->tck = 1;
						h.dut->eval();
						upd_driven = true;
					} else if (upd_driven && !upd_done && h.now_ps == update_tck_ps + tck_half) {
						h.dut->tck    = 0;
						h.dut->update = 0;
						h.dut->eval();
						upd_done = true;
					}

					if (h.now_ps == h.next_clk_ps) {
						bool clk_rising = (h.dut->clk == 0);
						if (clk_rising)
							h.on_clk_posedge_pre();
						h.dut->clk ^= 1;
						h.next_clk_ps += clk_half;
						h.dut->eval();
						if (clk_rising) {
							h.on_clk_posedge_post();
							if (h.dut->rst_n && !h.dut->cpu_hold_rst_o)
								hold_drops++;
						}
					}
				}

				/* Re-enable TCK */
				h.tck_enabled = true;
				h.next_tck_ps = h.now_ps + tck_half;

				int old_replays = h.uart_push_cnt - old_push_before;
				int new_execs   = h.axi_wr_cnt - wr_before;

				if (prior_parity == 0) {
					char buf[32];
					snprintf(buf, sizeof(buf), "%+.2f", (double)delta_ps / (double)clk_per);
					if (new_execs == 0)
						zero_exec_positions.push_back(buf);
					else if (new_execs == 1)
						one_exec_positions.push_back(buf);
				}

				bool case_fail = false;
				if (old_replays != 0) {
					fprintf(stderr, "FAIL [MatrixB p=%d off=%+d ph=%d]: old command replayed %d times\n",
						prior_parity, clk_off, phase, old_replays);
					case_fail = true;
				}
				if (new_execs != 0 && new_execs != 1) {
					fprintf(stderr, "FAIL [MatrixB p=%d off=%+d ph=%d]: new command executed %d times (expected 0 or 1)\n",
						prior_parity, clk_off, phase, new_execs);
					case_fail = true;
				}
				if (hold_drops != 0 || h.dut->cpu_hold_rst_o != 1) {
					fprintf(stderr, "FAIL [MatrixB p=%d off=%+d ph=%d]: cpu_hold dropped (%d)\n",
						prior_parity, clk_off, phase, hold_drops);
					case_fail = true;
				}

				/* Check busy clears within bounded cycles */
				uint8_t fl = 0;
				uint32_t data = 0;
				if (!h.wait_busy_clear(32, &fl, &data)) {
					fprintf(stderr, "FAIL [MatrixB p=%d off=%+d ph=%d]: busy stuck high (fl=0x%02x)\n",
						prior_parity, clk_off, phase, fl);
					case_fail = true;
				}

				/* Subsequent request MUST execute exactly once */
				int sub_wr_before = h.axi_wr_cnt;
				int sub_rd_before = h.axi_rd_cnt;
				uint32_t sub_val  = 0x24680000u | (uint32_t)cases;
				h.jtag_cmd(CMD_SET_ADDR, 0x000000C0u);
				h.jtag_cmd(CMD_WRITE32, sub_val);
				if (!h.wait_busy_clear(32)) {
					fprintf(stderr, "FAIL [MatrixB p=%d off=%+d ph=%d]: subsequent WRITE32 busy stuck\n",
						prior_parity, clk_off, phase);
					case_fail = true;
				}
				h.jtag_cmd(CMD_SET_ADDR, 0x000000C0u);
				h.jtag_cmd(CMD_READ32, 0u);
				if (!h.wait_busy_clear(32)) {
					fprintf(stderr, "FAIL [MatrixB p=%d off=%+d ph=%d]: subsequent READ32 busy stuck\n",
						prior_parity, clk_off, phase);
					case_fail = true;
				}
				h.jtag_cmd(CMD_GET_DATA, 0u, nullptr, nullptr, false);
				h.jtag_cmd(CMD_NOP, 0u, &fl, &data, false);
				if (h.axi_wr_cnt - sub_wr_before != 1 || h.axi_rd_cnt - sub_rd_before != 1 || data != sub_val) {
					fprintf(stderr, "FAIL [MatrixB p=%d off=%+d ph=%d]: subsequent cmd wr=%d rd=%d data=0x%08x exp=0x%08x\n",
						prior_parity, clk_off, phase,
						h.axi_wr_cnt - sub_wr_before, h.axi_rd_cnt - sub_rd_before, data, sub_val);
					case_fail = true;
				}

				if (case_fail) {
					errs++;
					if (errs >= 20) {
						fprintf(stderr, "FAIL [MatrixB]: stopping early after %d failures\n", errs);
						return errs;
					}
				}
			}
		}
	}

	printf("Matrix B: %d/%d cases passed (prior_parity=0: 0-exec count=%zu [%s .. %s], 1-exec count=%zu [%s .. %s])\n",
		cases - errs, cases,
		zero_exec_positions.size(),
		zero_exec_positions.empty() ? "none" : zero_exec_positions.front().c_str(),
		zero_exec_positions.empty() ? "none" : zero_exec_positions.back().c_str(),
		one_exec_positions.size(),
		one_exec_positions.empty() ? "none" : one_exec_positions.front().c_str(),
		one_exec_positions.empty() ? "none" : one_exec_positions.back().c_str());
	return errs;
}

} // namespace

int main(int argc, char **argv)
{
	Verilated::commandArgs(argc, argv);

	int errs_a = run_matrix_a();
	int errs_b = run_matrix_b();
	int total_errs = errs_a + errs_b;

	if (total_errs == 0) {
		printf("PASS tb_mp_jtag_rst_replay: Matrix A (264 cases) + Matrix B (104 cases) all passed\n");
		return 0;
	}
	fprintf(stderr, "FAIL tb_mp_jtag_rst_replay: %d errors (MatrixA=%d, MatrixB=%d)\n",
		total_errs, errs_a, errs_b);
	return 1;
}
