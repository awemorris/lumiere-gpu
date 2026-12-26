/*
 * Moonphaser SoC v1 — Pre-Fix RTL (1e7302d3) Tool Verification Testbench
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 *
 * Links tools/mp1-jtag/mp1-jtag.c (-DMP1_JTAG_SIM -Dmain=mp1_jtag_main) against
 * mp_jtag_debug.v extracted at build time from commit 1e7302d3 (before the
 * peripheral-reset replay fix) to verify that jtag_set_ctrl_verified prevents
 * OP_CTRL(run) replay after peripheral reset for BOTH even and odd prior
 * request parities.
 */

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "Vmp_jtag_debug.h"
#include "verilated.h"

extern "C" {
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

static Vmp_jtag_debug *g_dut = nullptr;

static void step_periph_clk(int cycles = 1)
{
	for (int i = 0; i < cycles; i++) {
		g_dut->clk = 0;
		g_dut->eval();
		g_dut->clk = 1;
		g_dut->eval();
	}
}

static uint8_t jtag_tck_pulse(uint8_t capture, uint8_t shift, uint8_t update, uint8_t tdi)
{
	g_dut->sel     = 1;
	g_dut->capture = capture;
	g_dut->shift   = shift;
	g_dut->update  = update;
	g_dut->tdi     = tdi;
	g_dut->tck     = 0;
	step_periph_clk(2);

	uint8_t tdo_sample = g_dut->tdo & 1u;

	g_dut->tck = 1;
	g_dut->eval();
	step_periph_clk(2);

	g_dut->tck     = 0;
	g_dut->capture = 0;
	g_dut->shift   = 0;
	g_dut->update  = 0;
	step_periph_clk(1);
	return tdo_sample;
}

static void reset_dut()
{
	delete g_dut;
	g_dut = new Vmp_jtag_debug();

	g_dut->clk                = 0;
	g_dut->rst_n              = 0;
	g_dut->tck                = 0;
	g_dut->tdi                = 0;
	g_dut->sel                = 1;
	g_dut->capture            = 0;
	g_dut->shift              = 0;
	g_dut->update             = 0;
	g_dut->ddr_cal_done_i     = 1;
	g_dut->uart_snoop_valid_i = 0;
	g_dut->uart_snoop_byte_i  = 0;
	g_dut->m_ddr_awready      = 1;
	g_dut->m_ddr_wready       = 1;
	g_dut->m_ddr_bid          = 0;
	g_dut->m_ddr_bresp        = 0;
	g_dut->m_ddr_bvalid       = 0;
	g_dut->m_ddr_arready      = 1;
	g_dut->m_ddr_rid          = 0;
	g_dut->m_ddr_rresp        = 0;
	g_dut->m_ddr_rlast        = 0;
	g_dut->m_ddr_rvalid       = 0;

	step_periph_clk(4);
	g_dut->rst_n = 1;
	step_periph_clk(6);
}

static void pulse_periph_reset()
{
	g_dut->rst_n = 0;
	step_periph_clk(4);
	g_dut->rst_n = 1;
	step_periph_clk(8);
}

extern "C" {
int sim_jtag_open(jtag_ctx_t *j, const char *serial, uint32_t tck_hz)
{
	(void)j; (void)serial; (void)tck_hz;
	return 0;
}
void sim_jtag_close(jtag_ctx_t *j) { (void)j; }
int  sim_jtag_select_user3(jtag_ctx_t *j) { (void)j; step_periph_clk(4); return 0; }
void sim_jtag_idle_tick(void) { step_periph_clk(8); }
int  sim_jtag_stream_write(jtag_ctx_t *j, uint32_t addr, const uint8_t *buf, size_t len)
{
	(void)j; (void)addr; (void)buf; (void)len; return 0;
}
int  sim_jtag_stream_read(jtag_ctx_t *j, uint32_t addr, uint8_t *buf, size_t len)
{
	(void)j; (void)addr; memset(buf, 0, len); return 0;
}

int sim_jtag_cmd(jtag_ctx_t *j, uint8_t op, uint32_t arg, uint8_t *flags_out, uint32_t *data_out)
{
	(void)j;
	uint64_t tx = (uint64_t)op | ((uint64_t)arg << 8);
	uint64_t rx = 0;

	jtag_tck_pulse(1, 0, 0, 0);
	for (int b = 0; b < 40; b++) {
		uint8_t tdo = jtag_tck_pulse(0, 1, 0, (uint8_t)((tx >> b) & 1u));
		rx |= ((uint64_t)tdo << b);
	}
	jtag_tck_pulse(0, 0, 1, 0);

	step_periph_clk(8);
	for (int k = 0; k < 4; k++)
		jtag_tck_pulse(0, 0, 0, 0);

	if (flags_out) *flags_out = (uint8_t)(rx & 0xFFu);
	if (data_out)  *data_out  = (uint32_t)((rx >> 8) & 0xFFFFFFFFu);
	return 0;
}
}

static int run_cli(std::vector<const char *> args)
{
	std::vector<char *> argv;
	for (const char *s : args) argv.push_back(const_cast<char *>(s));
	return mp1_jtag_main((int)argv.size(), argv.data());
}

int main(int argc, char **argv)
{
	Verilated::commandArgs(argc, argv);
	int errs = 0;

	/* Test both even (0) and odd (1) prior request counts against 1e7302d3 RTL
	 * for both 'run' and 'reset-run'. If jtag_set_ctrl_verified omits the
	 * benign trailing UART_STAT, OP_CTRL(run) replays after peripheral reset
	 * and drops cpu_hold_rst_o to 0 on at least one command for EVERY parity. */
	const char *cmds[2] = {"run", "reset-run"};

	for (int prior_parity = 0; prior_parity < 2; prior_parity++) {
		for (int ci = 0; ci < 2; ci++) {
			reset_dut();
			if (prior_parity == 1) {
				jtag_ctx_t dummy{};
				sim_jtag_cmd(&dummy, 0x08u /* CMD_UART_STAT */, 0u, nullptr, nullptr);
			}

			int rc = run_cli({"mp1-jtag", cmds[ci]});
			if (rc != 0) {
				fprintf(stderr, "FAIL [1e7302d3 parity=%d cmd=%s]: CLI returned %d\n",
					prior_parity, cmds[ci], rc);
				errs++;
				continue;
			}
			if (g_dut->cpu_hold_rst_o != 0) {
				fprintf(stderr, "FAIL [1e7302d3 parity=%d cmd=%s]: cpu_hold_rst_o=%d after %s (expected 0)\n",
					prior_parity, cmds[ci], (int)g_dut->cpu_hold_rst_o, cmds[ci]);
				errs++;
				continue;
			}

			/* Pulse peripheral reset: cpu_hold_rst_o MUST return to 1 and stay 1 */
			pulse_periph_reset();
			if (g_dut->cpu_hold_rst_o != 1) {
				fprintf(stderr, "FAIL [1e7302d3 parity=%d cmd=%s]: OP_CTRL(run) replayed after peripheral reset (cpu_hold_rst_o=0)\n",
					prior_parity, cmds[ci]);
				errs++;
			}
		}
	}

	delete g_dut;

	if (errs == 0) {
		printf("PASS tb_mp1_jtag_ctrl_old_rtl: 1e7302d3 RTL + mp1-jtag run/reset-run even+odd prior parities keep cpu_hold_rst_o=1 after peripheral reset\n");
		return 0;
	}
	fprintf(stderr, "FAIL tb_mp1_jtag_ctrl_old_rtl: %d errors\n", errs);
	return 1;
}
