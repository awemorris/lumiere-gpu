/*
 * Moonphaser SoC v1 — Real-RTL Verilator Testbench for mp1-jtag errs
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 *
 * Instantiates the real rtl/soc/mp1/jtag/mp_jtag_debug.v (with am_sync.v)
 * and links tools/mp1-jtag/mp1-jtag.c (-DMP1_JTAG_SIM -Dmain=mp1_jtag_main)
 * to verify peripheral-reset sweep behavior across every JTAG scan position,
 * plus --held and --clear mid-read state-change detection.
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

/* Simulated error register state driven into mp_jtag_debug */
static uint32_t g_mmio_fault    = 0u;
static uint32_t g_memerr_stat   = 0u;
static uint32_t g_memerr_lo     = 0u;
static uint32_t g_memerr_hi     = 0u;
static bool     g_force_soc_run = false; /* override soc_rst_n_i high for mid-read state-change test */

/* Scan counter and fault-injection controls */
static int  g_scan_idx            = 0;
static int  g_inject_periph_rst   = -1; /* >=0: pulse rst_n low before this scan index */
static bool g_periph_rst_fired    = false;
static int  g_inject_soc_run_scan = -1; /* >=0: force soc_rst_n_i=1 before this scan index */

static void update_dut_inputs()
{
	g_dut->err_caps_i           = 0x00000003u;
	g_dut->err_mmio_fault_i     = g_mmio_fault;
	g_dut->err_memerr_stat_i    = g_memerr_stat;
	g_dut->err_memerr_addr_lo_i = g_memerr_lo;
	g_dut->err_memerr_addr_hi_i = g_memerr_hi;
	if (!g_dut->rst_n) {
		g_dut->soc_rst_n_i = 0;
	} else if (g_force_soc_run) {
		g_dut->soc_rst_n_i = 1;
	} else {
		g_dut->soc_rst_n_i = g_dut->cpu_hold_rst_o ? 0 : 1;
	}
}

static void step_periph_clk(int cycles = 1)
{
	for (int i = 0; i < cycles; i++) {
		update_dut_inputs();
		g_dut->clk = 0;
		g_dut->eval();

		/* Sample combinational err_memerr_clr_o before posedge clk (matches mp_ddr_err_rec) */
		bool clr_memerr = (g_dut->rst_n != 0) && (g_dut->err_memerr_clr_o != 0);

		g_dut->clk = 1;
		g_dut->eval();

		if (!g_dut->rst_n) {
			g_mmio_fault  = 0u;
			g_memerr_stat = 0u;
			g_memerr_lo   = 0u;
			g_memerr_hi   = 0u;
		} else {
			if (!g_dut->soc_rst_n_i)
				g_mmio_fault = 0u;
			if (clr_memerr) {
				g_memerr_stat = 0u;
				g_memerr_lo   = 0u;
				g_memerr_hi   = 0u;
			}
		}
		update_dut_inputs();
		g_dut->eval();
	}
}

static void pulse_periph_reset()
{
	g_dut->rst_n = 0;
	g_mmio_fault  = 0u;
	g_memerr_stat = 0u;
	g_memerr_lo   = 0u;
	g_memerr_hi   = 0u;
	step_periph_clk(4);
	g_dut->rst_n = 1;
	step_periph_clk(6);
}

static void reset_dut()
{
	delete g_dut;
	g_dut = new Vmp_jtag_debug();

	g_dut->clk                 = 0;
	g_dut->rst_n               = 0;
	g_dut->tck                 = 0;
	g_dut->tdi                 = 0;
	g_dut->sel                 = 1;
	g_dut->capture             = 0;
	g_dut->shift               = 0;
	g_dut->update              = 0;
	g_dut->ddr_cal_done_i      = 1;
	g_dut->soc_rst_n_i         = 0;
	g_dut->uart_snoop_valid_i  = 0;
	g_dut->uart_snoop_byte_i   = 0;
	g_dut->m_ddr_awready       = 1;
	g_dut->m_ddr_wready        = 1;
	g_dut->m_ddr_bid           = 0;
	g_dut->m_ddr_bresp         = 0;
	g_dut->m_ddr_bvalid        = 0;
	g_dut->m_ddr_arready       = 1;
	g_dut->m_ddr_rid           = 0;
	g_dut->m_ddr_rresp         = 0;
	g_dut->m_ddr_rlast         = 0;
	g_dut->m_ddr_rvalid        = 0;

	g_mmio_fault          = 0u;
	g_memerr_stat         = 0u;
	g_memerr_lo           = 0u;
	g_memerr_hi           = 0u;
	g_force_soc_run       = false;
	g_scan_idx            = 0;
	g_inject_periph_rst   = -1;
	g_periph_rst_fired    = false;
	g_inject_soc_run_scan = -1;

	step_periph_clk(4);
	g_dut->rst_n = 1;
	step_periph_clk(6);
}

/* Pulse one TCK cycle with several periph_clk ticks per half-period */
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

extern "C" {
int sim_jtag_open(jtag_ctx_t *j, const char *serial, uint32_t tck_hz)
{
	(void)j; (void)serial; (void)tck_hz;
	g_scan_idx = 0;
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
	int cur_scan = g_scan_idx++;

	if (g_inject_periph_rst >= 0 && cur_scan == g_inject_periph_rst) {
		pulse_periph_reset();
		g_periph_rst_fired = true;
	}
	if (g_inject_soc_run_scan >= 0 && cur_scan == g_inject_soc_run_scan) {
		g_force_soc_run = true;
		step_periph_clk(4);
	}

	uint64_t tx = (uint64_t)op | ((uint64_t)arg << 8);
	uint64_t rx = 0;

	jtag_tck_pulse(1, 0, 0, 0); /* Capture-DR */
	for (int b = 0; b < 40; b++) {
		uint8_t tdo = jtag_tck_pulse(0, 1, 0, (uint8_t)((tx >> b) & 1u));
		rx |= ((uint64_t)tdo << b);
	}
	jtag_tck_pulse(0, 0, 1, 0); /* Update-DR */

	/* Advance clocks so periph_clk FSM processes command and sync_ack settles */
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

	/* Baseline: release CPU from reset and verify clean running errs -> exit 0 */
	reset_dut();
	if (run_cli({"mp1-jtag", "run"}) != 0) {
		fprintf(stderr, "FAIL [baseline_run]: mp1-jtag run failed\n");
		return 1;
	}
	int rc_clean = run_cli({"mp1-jtag", "errs"});
	int total_scans = g_scan_idx;
	if (rc_clean != 0) {
		fprintf(stderr, "FAIL [baseline_clean_errs]: rc=%d expected=0 (scans=%d)\n", rc_clean, total_scans);
		errs++;
	}

	/* Sweep 1: MEMERR present while running; inject peripheral reset at EVERY scan position
	 * across BOTH even (0) and odd (1) prior request parities. */
	int memerr_false_pass = 0;
	for (int prior_parity = 0; prior_parity < 2; prior_parity++) {
		for (int s = 0; s <= total_scans + 2; s++) {
			reset_dut();
			if (prior_parity == 1) {
				jtag_ctx_t dummy{};
				sim_jtag_cmd(&dummy, 0x08u /* CMD_UART_STAT */, 0u, nullptr, nullptr);
			}
			if (run_cli({"mp1-jtag", "run"}) != 0) {
				fprintf(stderr, "FAIL [memerr_sweep p=%d scan=%d]: run failed\n", prior_parity, s);
				errs++;
				continue;
			}
			g_memerr_stat = 0x00010201u;
			g_memerr_lo   = 0x80001000u;
			g_memerr_hi   = 0x00000000u;
			step_periph_clk(2);

			g_inject_periph_rst = s;
			g_periph_rst_fired  = false;
			int rc = run_cli({"mp1-jtag", "errs"});
			if (rc == 0) {
				fprintf(stderr, "FAIL [memerr_periph_rst_sweep p=%d scan=%d]: MEMERR disappeared on peripheral reset but errs returned exit 0\n",
					prior_parity, s);
				memerr_false_pass++;
				errs++;
			} else if (!g_periph_rst_fired && rc != 3) {
				fprintf(stderr, "FAIL [memerr_periph_rst_sweep p=%d scan=%d]: reset did not fire, expected rc=3 got rc=%d\n",
					prior_parity, s, rc);
				errs++;
			}
		}
	}

	/* Sweep 2: MMIO_FAULT present while running; inject peripheral reset at EVERY scan position
	 * across BOTH even (0) and odd (1) prior request parities. */
	int mmio_false_pass = 0;
	for (int prior_parity = 0; prior_parity < 2; prior_parity++) {
		for (int s = 0; s <= total_scans + 2; s++) {
			reset_dut();
			if (prior_parity == 1) {
				jtag_ctx_t dummy{};
				sim_jtag_cmd(&dummy, 0x08u /* CMD_UART_STAT */, 0u, nullptr, nullptr);
			}
			if (run_cli({"mp1-jtag", "run"}) != 0) {
				fprintf(stderr, "FAIL [mmio_sweep p=%d scan=%d]: run failed\n", prior_parity, s);
				errs++;
				continue;
			}
			g_mmio_fault = 0x00000080u;
			step_periph_clk(2);

			g_inject_periph_rst = s;
			g_periph_rst_fired  = false;
			int rc = run_cli({"mp1-jtag", "errs"});
			if (rc == 0) {
				fprintf(stderr, "FAIL [mmio_periph_rst_sweep p=%d scan=%d]: MMIO_FAULT disappeared on peripheral reset but errs returned exit 0\n",
					prior_parity, s);
				mmio_false_pass++;
				errs++;
			} else if (!g_periph_rst_fired && rc != 3) {
				fprintf(stderr, "FAIL [mmio_periph_rst_sweep p=%d scan=%d]: reset did not fire, expected rc=3 got rc=%d\n",
					prior_parity, s, rc);
				errs++;
			}
		}
	}

	/* Test 3: errs --held clean, with error, and with mid-read word5 change */
	reset_dut();
	if (run_cli({"mp1-jtag", "errs", "--held"}) != 0) {
		fprintf(stderr, "FAIL [held_clean]: expected rc=0\n");
		errs++;
	}
	int held_scans = g_scan_idx;

	reset_dut();
	g_memerr_stat = 0x00010201u;
	g_memerr_lo   = 0x80002000u;
	if (run_cli({"mp1-jtag", "errs", "--held"}) != 3) {
		fprintf(stderr, "FAIL [held_with_memerr]: expected rc=3\n");
		errs++;
	}

	/* Inject soc_rst_n_i=1 mid-read during errs --held (after initial word 5 read) -> must exit 1 */
	reset_dut();
	g_inject_soc_run_scan = 8;
	int rc_held_chg = run_cli({"mp1-jtag", "errs", "--held"});
	if (rc_held_chg != 1) {
		fprintf(stderr, "FAIL [held_mid_read_w5_change]: expected rc=1 got rc=%d\n", rc_held_chg);
		errs++;
	}

	/* Test 4: errs --clear normal (real err_memerr_clr_o pulse) and mid-read word5 change */
	reset_dut();
	g_memerr_stat = 0x00020313u;
	g_memerr_lo   = 0x80003000u;
	int rc_clr = run_cli({"mp1-jtag", "errs", "--clear"});
	if (rc_clr != 0 || g_memerr_stat != 0u) {
		fprintf(stderr, "FAIL [clear_clean]: rc=%d memerr_stat=0x%08x\n", rc_clr, g_memerr_stat);
		errs++;
	}

	/* Inject soc_rst_n_i=1 mid-read during errs --clear -> must exit 1 */
	reset_dut();
	g_memerr_stat = 0x00010201u;
	g_memerr_lo   = 0x80004000u;
	g_inject_soc_run_scan = 8;
	int rc_clr_chg = run_cli({"mp1-jtag", "errs", "--clear"});
	if (rc_clr_chg != 1) {
		fprintf(stderr, "FAIL [clear_mid_read_w5_change]: expected rc=1 got rc=%d\n", rc_clr_chg);
		errs++;
	}

	delete g_dut;

	if (errs == 0) {
		printf("PASS tb_mp1_jtag_errs_rtl: real mp_jtag_debug peripheral-reset sweep (%d scans x2: MEMERR + MMIO_FAULT, 0 false-pass), --held (%d scans) and --clear mid-read word5 checks passed\n",
			total_scans + 3, held_scans);
		return 0;
	}
	fprintf(stderr, "FAIL tb_mp1_jtag_errs_rtl: %d errors (memerr_false_pass=%d, mmio_false_pass=%d)\n",
		errs, memerr_false_pass, mmio_false_pass);
	return 1;
}
