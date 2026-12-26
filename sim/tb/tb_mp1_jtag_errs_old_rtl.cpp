/*
 * Moonphaser SoC v1 — Old Bitstream (1e7302d3) errs Compatibility Testbench
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 *
 * Links tools/mp1-jtag/mp1-jtag.c (-DMP1_JTAG_SIM -Dmain=mp1_jtag_main) against
 * real mp_jtag_debug.v extracted at build time from commit 1e7302d3 (before
 * CMD_ERR_STAT was added) and verifies that:
 *   - `mp1-jtag errs`
 *   - `mp1-jtag errs --held`
 *   - `mp1-jtag errs --clear`
 * all report unsupported on stderr and exit with code 4, both on a freshly
 * reset link and after a prior DDR READ32 (leaving non-MAGIC data in rdata32),
 * without issuing any unintended DDR AXI transactions during errs probing.
 */

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unistd.h>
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
static bool g_track_ddr_ops = false;
static int  g_ddr_aw_seen   = 0;
static int  g_ddr_ar_seen   = 0;

/* Minimal behavioral DDR responder so prior READ32 ("peek") completes cleanly */
static bool     g_rd_pend = false;
static uint32_t g_rd_val  = 0x00000003u; /* Deliberately looks like valid CAPS=3! */

static void step_periph_clk(int cycles = 1)
{
	for (int i = 0; i < cycles; i++) {
		g_dut->clk = 0;
		g_dut->eval();

		if (g_dut->rst_n) {
			if (g_dut->m_ddr_awvalid && g_track_ddr_ops)
				g_ddr_aw_seen++;
			if (g_dut->m_ddr_arvalid && g_track_ddr_ops)
				g_ddr_ar_seen++;

			bool ar_fire = (g_dut->m_ddr_arvalid && g_dut->m_ddr_arready);
			if (g_rd_pend) {
				g_dut->m_ddr_rvalid = 1;
				g_dut->m_ddr_rlast  = 1;
				g_dut->m_ddr_rresp  = 0;
				g_dut->m_ddr_rid    = 0;
				for (int w = 0; w < 8; w++)
					g_dut->m_ddr_rdata[w] = g_rd_val;
			} else {
				g_dut->m_ddr_rvalid = 0;
				g_dut->m_ddr_rlast  = 0;
			}
			g_dut->clk = 1;
			g_dut->eval();

			if (g_rd_pend && g_dut->m_ddr_rvalid && g_dut->m_ddr_rready)
				g_rd_pend = false;
			else if (ar_fire)
				g_rd_pend = true;
			continue;
		} else {
			g_rd_pend = false;
			g_dut->m_ddr_rvalid = 0;
			g_dut->m_ddr_rlast  = 0;
		}

		g_dut->clk = 1;
		g_dut->eval();

		if (g_rd_pend && g_dut->m_ddr_rvalid && g_dut->m_ddr_rready)
			g_rd_pend = false;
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
	g_rd_pend = false;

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

static int run_cli_capture_stderr(std::vector<const char *> args, std::string &stderr_out)
{
	stderr_out.clear();
	fflush(stderr);
	int saved_fd = dup(STDERR_FILENO);
	FILE *tmp = tmpfile();
	if (saved_fd < 0 || !tmp) {
		if (saved_fd >= 0) close(saved_fd);
		if (tmp) fclose(tmp);
		return -1;
	}
	dup2(fileno(tmp), STDERR_FILENO);

	std::vector<char *> argv;
	for (const char *s : args) argv.push_back(const_cast<char *>(s));
	int rc = mp1_jtag_main((int)argv.size(), argv.data());

	fflush(stderr);
	dup2(saved_fd, STDERR_FILENO);
	close(saved_fd);

	rewind(tmp);
	char buf[512];
	size_t n;
	while ((n = fread(buf, 1, sizeof(buf), tmp)) > 0)
		stderr_out.append(buf, n);
	fclose(tmp);
	return rc;
}

int main(int argc, char **argv)
{
	Verilated::commandArgs(argc, argv);
	int errs = 0;

	struct Case {
		const char *name;
		bool        prior_peek;
		std::vector<const char *> args;
	};

	const std::vector<Case> cases = {
		{"errs_fresh",        false, {"mp1-jtag", "errs"}},
		{"errs_after_peek",   true,  {"mp1-jtag", "errs"}},
		{"held_fresh",        false, {"mp1-jtag", "errs", "--held"}},
		{"held_after_peek",   true,  {"mp1-jtag", "errs", "--held"}},
		{"clear_fresh",       false, {"mp1-jtag", "errs", "--clear"}},
		{"clear_after_peek",  true,  {"mp1-jtag", "errs", "--clear"}},
	};

	for (const auto &c : cases) {
		reset_dut();
		if (c.prior_peek) {
			/* Prime rdata32_p with 0x00000003 (looks like CAPS=3) via peek */
			std::string dummy_err;
			g_track_ddr_ops = false;
			int prc = run_cli_capture_stderr({"mp1-jtag", "peek", "0x0"}, dummy_err);
			if (prc != 0) {
				fprintf(stderr, "FAIL [%s]: prior peek failed with rc=%d\n", c.name, prc);
				errs++;
				continue;
			}
		}

		g_ddr_aw_seen = 0;
		g_ddr_ar_seen = 0;
		g_track_ddr_ops = true;

		std::string err_txt;
		int rc = run_cli_capture_stderr(c.args, err_txt);
		g_track_ddr_ops = false;

		if (rc != 4) {
			fprintf(stderr, "FAIL [%s]: expected exit 4, got %d (stderr: %s)\n",
				c.name, rc, err_txt.c_str());
			errs++;
		}
		if (err_txt.find("does not support") == std::string::npos) {
			fprintf(stderr, "FAIL [%s]: stderr missing unsupported message (got: %s)\n",
				c.name, err_txt.c_str());
			errs++;
		}
		if (g_ddr_aw_seen != 0 || g_ddr_ar_seen != 0) {
			fprintf(stderr, "FAIL [%s]: unintended DDR traffic during errs on old RTL (aw=%d ar=%d)\n",
				c.name, g_ddr_aw_seen, g_ddr_ar_seen);
			errs++;
		}
	}

	delete g_dut;

	if (errs == 0) {
		printf("PASS tb_mp1_jtag_errs_old_rtl: 1e7302d3 RTL + mp1-jtag errs/--held/--clear (fresh & post-peek) all report unsupported and exit 4\n");
		return 0;
	}
	fprintf(stderr, "FAIL tb_mp1_jtag_errs_old_rtl: %d errors\n", errs);
	return 1;
}
