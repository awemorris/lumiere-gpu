/*
 * Moonphaser SoC v1 — Real-RTL Verilator Testbench for mp1-jtag
 *                     Peripheral-Reset Overlap on poke / peek / uart-tx
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 *
 * Instantiates real rtl/soc/mp1/jtag/mp_jtag_debug.v (+ am_sync.v) and links
 * tools/mp1-jtag/mp1-jtag.c (-DMP1_JTAG_SIM -Dmain=mp1_jtag_main).
 * Sweeps peripheral reset (rst_n) across scan positions and intra-scan timing
 * points for poke, peek, and uart-tx across both CPU states (running / held)
 * and both prior request parities (0 / 1).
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

namespace {

constexpr uint8_t CMD_WRITE32      = 0x03;
constexpr uint8_t CMD_READ32       = 0x04;
constexpr uint8_t CMD_GET_DATA     = 0x05;
constexpr uint8_t CMD_UART_RX_PUSH = 0x07;
constexpr uint8_t CMD_UART_STAT    = 0x08;

enum IntraPoint {
	IP_NONE = 0,
	IP_BEFORE_CAPTURE,
	IP_DURING_SHIFT,
	IP_BEFORE_UPDATE_HOLD, /* rst_n low across UPDATE-DR, released right after */
	IP_MID_SYNC,           /* rst_n pulsed 1 clk after UPDATE-DR */
	IP_MID_EXEC,           /* rst_n pulsed while AXI/FSM is mid-execution */
	IP_AFTER_EXEC_PRE_ACK, /* rst_n pulsed after AXI/UART completes, before TCK sees ack */
	IP_BEFORE_GETDATA,     /* rst_n pulsed right before first CMD_GET_DATA after target */
	IP_COUNT
};

static const char *kIntraNames[IP_COUNT] = {
	"none",
	"before_capture",
	"during_shift",
	"before_update_hold",
	"mid_sync",
	"mid_exec",
	"after_exec_pre_ack",
	"before_getdata"
};

static Vmp_jtag_debug *g_dut = nullptr;

/* Simulated 64-line (256-bit) DDR4 memory model */
static uint32_t g_mem[64][8];
static bool     g_axi_stall   = false;
static bool     g_wr_aw_seen  = false;
static bool     g_wr_w_seen   = false;
static uint32_t g_wr_line     = 0;
static uint32_t g_wr_data[8];
static uint32_t g_wr_strb     = 0;
static bool     g_b_pending   = false;
static bool     g_r_pending   = false;
static uint32_t g_rd_line     = 0;

/* Side-effect counters */
static int                  g_axi_wr_cnt = 0;
static int                  g_axi_rd_cnt = 0;
static std::vector<uint8_t> g_uart_rx_bytes;

/* Fault injection controls */
static int        g_scan_idx            = 0;
static int        g_inject_scan_rst     = -1;
static bool       g_rst_fired           = false;
static uint8_t    g_target_op           = 0xFF;
static int        g_target_occ          = 0; /* 0 = first occurrence of g_target_op */
static int        g_target_seen         = 0;
static IntraPoint g_intra_point         = IP_NONE;
static bool       g_armed_before_getdata = false;

static void update_dut_inputs()
{
	g_dut->err_caps_i           = 0x00000003u;
	g_dut->err_mmio_fault_i     = 0u;
	g_dut->err_memerr_stat_i    = 0u;
	g_dut->err_memerr_addr_lo_i = 0u;
	g_dut->err_memerr_addr_hi_i = 0u;
	g_dut->soc_rst_n_i          = (g_dut->rst_n && !g_dut->cpu_hold_rst_o) ? 1 : 0;

	g_dut->m_ddr_awready = (!g_b_pending && !g_wr_aw_seen) ? 1 : 0;
	g_dut->m_ddr_wready  = (!g_b_pending && !g_wr_w_seen) ? 1 : 0;
	g_dut->m_ddr_bvalid  = (g_b_pending && !g_axi_stall) ? 1 : 0;
	g_dut->m_ddr_bresp   = 0;
	g_dut->m_ddr_arready = (!g_r_pending) ? 1 : 0;
	g_dut->m_ddr_rvalid  = (g_r_pending && !g_axi_stall) ? 1 : 0;
	g_dut->m_ddr_rlast   = (g_r_pending && !g_axi_stall) ? 1 : 0;
	g_dut->m_ddr_rresp   = 0;
	for (int i = 0; i < 8; i++)
		g_dut->m_ddr_rdata[i] = g_mem[g_rd_line & 63u][i];
}

static void step_periph_clk(int cycles = 1)
{
	for (int i = 0; i < cycles; i++) {
		update_dut_inputs();
		g_dut->clk = 0;
		g_dut->eval();

		/* Sample AXI/UART handshakes just before posedge clk */
		bool do_uart_inj = (g_dut->rst_n != 0) && (g_dut->uart_rx_inj_valid_o != 0);
		uint8_t uart_byte = g_dut->uart_rx_inj_byte_o;
		bool aw_hs = (g_dut->rst_n != 0) && g_dut->m_ddr_awvalid && g_dut->m_ddr_awready;
		bool w_hs  = (g_dut->rst_n != 0) && g_dut->m_ddr_wvalid  && g_dut->m_ddr_wready;
		bool b_hs  = (g_dut->rst_n != 0) && g_dut->m_ddr_bvalid  && g_dut->m_ddr_bready;
		bool ar_hs = (g_dut->rst_n != 0) && g_dut->m_ddr_arvalid && g_dut->m_ddr_arready;
		bool r_hs  = (g_dut->rst_n != 0) && g_dut->m_ddr_rvalid  && g_dut->m_ddr_rready;

		uint32_t aw_addr = g_dut->m_ddr_awaddr;
		uint32_t ar_addr = g_dut->m_ddr_araddr;
		uint32_t w_strb  = g_dut->m_ddr_wstrb;
		uint32_t w_data[8];
		for (int k = 0; k < 8; k++)
			w_data[k] = g_dut->m_ddr_wdata[k];

		g_dut->clk = 1;
		g_dut->eval();

		if (!g_dut->rst_n) {
			g_wr_aw_seen = false;
			g_wr_w_seen  = false;
			g_b_pending  = false;
			g_r_pending  = false;
		} else {
			if (do_uart_inj)
				g_uart_rx_bytes.push_back(uart_byte);

			if (aw_hs) {
				g_wr_aw_seen = true;
				g_wr_line    = (aw_addr >> 5) & 63u;
			}
			if (w_hs) {
				g_wr_w_seen = true;
				g_wr_strb   = w_strb;
				for (int k = 0; k < 8; k++)
					g_wr_data[k] = w_data[k];
			}
			if (g_wr_aw_seen && g_wr_w_seen) {
				for (int b = 0; b < 32; b++) {
					if (g_wr_strb & (1u << b)) {
						int w = b / 4;
						int sh = (b % 4) * 8;
						uint32_t bv = (g_wr_data[w] >> sh) & 0xFFu;
						g_mem[g_wr_line][w] = (g_mem[g_wr_line][w] & ~(0xFFu << sh)) | (bv << sh);
					}
				}
				g_axi_wr_cnt++;
				g_wr_aw_seen = false;
				g_wr_w_seen  = false;
				g_b_pending  = true;
			} else if (b_hs) {
				g_b_pending = false;
			}

			if (ar_hs) {
				g_r_pending = true;
				g_rd_line   = (ar_addr >> 5) & 63u;
				g_axi_rd_cnt++;
			} else if (r_hs) {
				g_r_pending = false;
			}
		}

		update_dut_inputs();
		g_dut->eval();
	}
}

static void pulse_periph_reset(int low_cycles = 4, int post_cycles = 6)
{
	g_axi_stall  = false;
	g_dut->rst_n = 0;
	step_periph_clk(low_cycles);
	g_dut->rst_n = 1;
	step_periph_clk(post_cycles);
	g_rst_fired  = true;
}

static void clear_fault_cfg()
{
	g_scan_idx             = 0;
	g_inject_scan_rst      = -1;
	g_rst_fired            = false;
	g_target_op            = 0xFF;
	g_target_occ           = 0;
	g_target_seen          = 0;
	g_intra_point          = IP_NONE;
	g_armed_before_getdata = false;
	g_axi_stall            = false;
}

static void reset_dut()
{
	delete g_dut;
	g_dut = new Vmp_jtag_debug();

	memset(g_mem, 0, sizeof(g_mem));
	memset(g_wr_data, 0, sizeof(g_wr_data));
	g_axi_stall  = false;
	g_wr_aw_seen = false;
	g_wr_w_seen  = false;
	g_b_pending  = false;
	g_r_pending  = false;
	g_axi_wr_cnt = 0;
	g_axi_rd_cnt = 0;
	g_uart_rx_bytes.clear();
	clear_fault_cfg();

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
	g_dut->m_ddr_bid           = 0;
	g_dut->m_ddr_rid           = 0;

	step_periph_clk(4);
	g_dut->rst_n = 1;
	step_periph_clk(6);
}

static uint8_t jtag_tck_pulse(uint8_t capture, uint8_t shift, uint8_t update, uint8_t tdi,
                              int post_clk = 2)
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
	if (post_clk > 0)
		step_periph_clk(post_clk);

	g_dut->tck     = 0;
	g_dut->capture = 0;
	g_dut->shift   = 0;
	g_dut->update  = 0;
	if (post_clk > 0)
		step_periph_clk(1);
	return tdo_sample;
}

} /* namespace */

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

	if (g_inject_scan_rst >= 0 && cur_scan == g_inject_scan_rst)
		pulse_periph_reset();

	if (g_armed_before_getdata && op == CMD_GET_DATA) {
		g_armed_before_getdata = false;
		pulse_periph_reset();
	}

	bool hit_target = false;
	if (g_intra_point != IP_NONE && op == g_target_op) {
		if (g_target_seen == g_target_occ)
			hit_target = true;
		g_target_seen++;
	}

	if (hit_target && g_intra_point == IP_BEFORE_CAPTURE)
		pulse_periph_reset();

	uint64_t tx = (uint64_t)op | ((uint64_t)arg << 8);
	uint64_t rx = 0;

	jtag_tck_pulse(1, 0, 0, 0); /* Capture-DR */
	for (int b = 0; b < 40; b++) {
		if (hit_target && g_intra_point == IP_DURING_SHIFT && b == 20)
			pulse_periph_reset();
		uint8_t tdo = jtag_tck_pulse(0, 1, 0, (uint8_t)((tx >> b) & 1u));
		rx |= ((uint64_t)tdo << b);
	}

	if (hit_target && g_intra_point == IP_BEFORE_UPDATE_HOLD) {
		/* Assert rst_n low before UPDATE-DR, execute UPDATE-DR while rst_n==0,
		 * advance 3 periph_clk so req_p propagates through am_sync, then release rst_n
		 * so rst_sync_q swallows the new req_t cleanly. */
		g_dut->rst_n = 0;
		step_periph_clk(2);
		jtag_tck_pulse(0, 0, 1, 0, 1); /* Update-DR while rst_n==0 */
		step_periph_clk(4);
		g_dut->rst_n = 1;
		step_periph_clk(6);
		g_rst_fired = true;
	} else if (hit_target && g_intra_point == IP_MID_SYNC) {
		/* UPDATE-DR toggles req_t; advance only 1 periph_clk (still inside am_sync)
		 * then pulse peripheral reset. */
		jtag_tck_pulse(0, 0, 1, 0, 0);
		step_periph_clk(1);
		pulse_periph_reset();
	} else if (hit_target && g_intra_point == IP_MID_EXEC) {
		if (op == CMD_WRITE32 || op == CMD_READ32) {
			g_axi_stall = true;
			jtag_tck_pulse(0, 0, 1, 0, 0);
			/* Advance until AXI slave latches AW+W or AR and stalls B/R */
			for (int k = 0; k < 16 && !g_b_pending && !g_r_pending; k++)
				step_periph_clk(1);
			pulse_periph_reset();
		} else {
			/* UART_RX_PUSH: 2 clk cycles into am_sync -> FSM P_IDLE/P_DONE */
			jtag_tck_pulse(0, 0, 1, 0, 0);
			step_periph_clk(2);
			pulse_periph_reset();
		}
	} else if (hit_target && g_intra_point == IP_AFTER_EXEC_PRE_ACK) {
		jtag_tck_pulse(0, 0, 1, 0, 0);
		step_periph_clk(8); /* Command completes in periph_clk, TCK hasn't clocked ack_t yet */
		pulse_periph_reset();
	} else {
		jtag_tck_pulse(0, 0, 1, 0); /* Normal Update-DR */
		if (hit_target && g_intra_point == IP_BEFORE_GETDATA)
			g_armed_before_getdata = true;
	}

	/* Advance clocks so periph_clk FSM processes command and sync_ack settles */
	step_periph_clk(8);
	for (int k = 0; k < 4; k++)
		jtag_tck_pulse(0, 0, 0, 0);

	if (flags_out) *flags_out = (uint8_t)(rx & 0xFFu);
	if (data_out)  *data_out  = (uint32_t)((rx >> 8) & 0xFFFFFFFFu);
	return 0;
}
}

namespace {

static int run_cli_capture(std::vector<const char *> args, std::string *stdout_out = nullptr)
{
	std::vector<char *> argv;
	for (const char *s : args)
		argv.push_back(const_cast<char *>(s));

	int saved_stdout = -1;
	int pipefd[2] = {-1, -1};
	if (stdout_out) {
		stdout_out->clear();
		fflush(stdout);
		if (pipe(pipefd) == 0) {
			saved_stdout = dup(STDOUT_FILENO);
			dup2(pipefd[1], STDOUT_FILENO);
			close(pipefd[1]);
			pipefd[1] = -1;
		}
	}

	int rc = mp1_jtag_main((int)argv.size(), argv.data());

	if (stdout_out && saved_stdout >= 0) {
		fflush(stdout);
		dup2(saved_stdout, STDOUT_FILENO);
		close(saved_stdout);
		char buf[256];
		ssize_t n;
		while ((n = read(pipefd[0], buf, sizeof(buf))) > 0)
			stdout_out->append(buf, (size_t)n);
		close(pipefd[0]);
	}
	return rc;
}

static void setup_state(bool cpu_running, int prior_parity)
{
	reset_dut();
	if (cpu_running) {
		if (run_cli_capture({"mp1-jtag", "run"}) != 0) {
			fprintf(stderr, "FATAL: setup run failed\n");
			exit(2);
		}
	}
	if (prior_parity == 1) {
		jtag_ctx_t dummy{};
		sim_jtag_cmd(&dummy, CMD_UART_STAT, 0u, nullptr, nullptr);
	}
	g_axi_wr_cnt = 0;
	g_axi_rd_cnt = 0;
	g_uart_rx_bytes.clear();
	clear_fault_cfg();
}

} /* namespace */

int main(int argc, char **argv)
{
	Verilated::commandArgs(argc, argv);
	int errs = 0;
	int poke_false_pass = 0;
	int peek_false_pass = 0;
	int uart_false_pass = 0;
	int retry_violations = 0;

	/* ====================================================================
	 * 1. Baseline non-reset tests (both CPU held and CPU running)
	 * ==================================================================== */
	int poke_scans = 0, peek_scans = 0, uart_scans = 0;
	for (int running = 0; running < 2; running++) {
		/* poke */
		setup_state(running != 0, 0);
		g_mem[0][0] = 0x11111111u;
		int rc = run_cli_capture({"mp1-jtag", "poke", "0x0", "0xa5a55a5a"});
		if (running == 0) poke_scans = g_scan_idx;
		if (rc != 0 || g_mem[0][0] != 0xa5a55a5au || g_axi_wr_cnt != 1) {
			fprintf(stderr, "FAIL [baseline poke run=%d]: rc=%d mem=0x%08x wr_cnt=%d\n",
				running, rc, g_mem[0][0], g_axi_wr_cnt);
			errs++;
		}

		/* peek non-zero */
		setup_state(running != 0, 0);
		g_mem[0][1] = 0xdeadbeefu;
		std::string out;
		rc = run_cli_capture({"mp1-jtag", "peek", "0x4"}, &out);
		if (running == 0) peek_scans = g_scan_idx;
		if (rc != 0 || out != "0xdeadbeef\n" || g_axi_rd_cnt != 1) {
			fprintf(stderr, "FAIL [baseline peek_nz run=%d]: rc=%d out='%s' rd_cnt=%d\n",
				running, rc, out.c_str(), g_axi_rd_cnt);
			errs++;
		}

		/* peek zero */
		setup_state(running != 0, 0);
		g_mem[0][2] = 0x00000000u;
		rc = run_cli_capture({"mp1-jtag", "peek", "0x8"}, &out);
		if (rc != 0 || out != "0x00000000\n") {
			fprintf(stderr, "FAIL [baseline peek_zero run=%d]: rc=%d out='%s'\n",
				running, rc, out.c_str());
			errs++;
		}

		/* uart-tx */
		setup_state(running != 0, 0);
		rc = run_cli_capture({"mp1-jtag", "uart-tx", "AB"});
		if (running == 0) uart_scans = g_scan_idx;
		if (rc != 0 || g_uart_rx_bytes.size() != 2 ||
		    g_uart_rx_bytes[0] != 'A' || g_uart_rx_bytes[1] != 'B') {
			fprintf(stderr, "FAIL [baseline uart-tx run=%d]: rc=%d bytes=%zu\n",
				running, rc, g_uart_rx_bytes.size());
			errs++;
		}
	}

	/* ====================================================================
	 * 2. POKE peripheral-reset overlap sweep (scan + intra-scan)
	 * ==================================================================== */
	for (int running = 0; running < 2; running++) {
		for (int parity = 0; parity < 2; parity++) {
			/* Scan-level sweep */
			for (int s = 0; s <= poke_scans + 2; s++) {
				setup_state(running != 0, parity);
				g_mem[0][0]       = 0x11111111u;
				g_inject_scan_rst = s;
				int rc = run_cli_capture({"mp1-jtag", "poke", "0x0", "0xa5a55a5a"});
				if (g_axi_wr_cnt > 1) {
					fprintf(stderr, "FAIL [poke scan=%d run=%d p=%d]: silent retry detected (wr_cnt=%d)\n",
						s, running, parity, g_axi_wr_cnt);
					retry_violations++;
					errs++;
				}
				if (g_mem[0][0] != 0xa5a55a5au && rc == 0) {
					fprintf(stderr, "FAIL [poke scan=%d run=%d p=%d]: dropped poke returned exit 0 (mem=0x%08x wr_cnt=%d)\n",
						s, running, parity, g_mem[0][0], g_axi_wr_cnt);
					poke_false_pass++;
					errs++;
				}
			}
			/* Intra-scan sweep on CMD_WRITE32 */
			for (int ip = 1; ip < IP_COUNT; ip++) {
				if (ip == IP_BEFORE_GETDATA)
					continue;
				setup_state(running != 0, parity);
				g_mem[0][0]   = 0x11111111u;
				g_target_op   = CMD_WRITE32;
				g_target_occ  = 0;
				g_intra_point = static_cast<IntraPoint>(ip);
				int rc = run_cli_capture({"mp1-jtag", "poke", "0x0", "0xa5a55a5a"});
				if (g_axi_wr_cnt > 1) {
					fprintf(stderr, "FAIL [poke intra=%s run=%d p=%d]: silent retry detected (wr_cnt=%d)\n",
						kIntraNames[ip], running, parity, g_axi_wr_cnt);
					retry_violations++;
					errs++;
				}
				if (rc == 0) {
					fprintf(stderr, "FAIL [poke intra=%s run=%d p=%d]: reset-overlapped poke returned exit 0 (mem=0x%08x wr_cnt=%d)\n",
						kIntraNames[ip], running, parity, g_mem[0][0], g_axi_wr_cnt);
					poke_false_pass++;
					errs++;
				}
			}
		}
	}

	/* ====================================================================
	 * 3. PEEK peripheral-reset overlap sweep (scan + intra-scan)
	 * ==================================================================== */
	for (int running = 0; running < 2; running++) {
		for (int parity = 0; parity < 2; parity++) {
			/* Scan-level sweep (target DDR4 word = 0xdeadbeef) */
			for (int s = 0; s <= peek_scans + 2; s++) {
				setup_state(running != 0, parity);
				g_mem[0][1]       = 0xdeadbeefu;
				g_inject_scan_rst = s;
				std::string out;
				int rc = run_cli_capture({"mp1-jtag", "peek", "0x4"}, &out);
				if ((g_axi_rd_cnt == 0 || out != "0xdeadbeef\n") && rc == 0) {
					fprintf(stderr, "FAIL [peek scan=%d run=%d p=%d]: dropped/corrupted peek returned exit 0 (out='%s' rd_cnt=%d)\n",
						s, running, parity, out.c_str(), g_axi_rd_cnt);
					peek_false_pass++;
					errs++;
				}
			}
			/* Intra-scan sweep on CMD_READ32 (target DDR4 word = 0xdeadbeef) */
			for (int ip = 1; ip < IP_COUNT; ip++) {
				setup_state(running != 0, parity);
				g_mem[0][1]   = 0xdeadbeefu;
				g_target_op   = CMD_READ32;
				g_target_occ  = 0;
				g_intra_point = static_cast<IntraPoint>(ip);
				std::string out;
				int rc = run_cli_capture({"mp1-jtag", "peek", "0x4"}, &out);
				if ((g_axi_rd_cnt == 0 || out != "0xdeadbeef\n") && rc == 0) {
					fprintf(stderr, "FAIL [peek intra=%s run=%d p=%d]: dropped/corrupted peek returned exit 0 (out='%s' rd_cnt=%d)\n",
						kIntraNames[ip], running, parity, out.c_str(), g_axi_rd_cnt);
					peek_false_pass++;
					errs++;
				}
			}
			/* When CPU is running, even peek of 0x00000000 must detect reset overlap */
			if (running) {
				for (int ip = 1; ip < IP_COUNT; ip++) {
					setup_state(true, parity);
					g_mem[0][2]   = 0x00000000u;
					g_target_op   = CMD_READ32;
					g_target_occ  = 0;
					g_intra_point = static_cast<IntraPoint>(ip);
					std::string out;
					int rc = run_cli_capture({"mp1-jtag", "peek", "0x8"}, &out);
					if (rc == 0) {
						fprintf(stderr, "FAIL [peek_zero intra=%s run=1 p=%d]: reset-overlapped peek(0) returned exit 0\n",
							kIntraNames[ip], parity);
						peek_false_pass++;
						errs++;
					}
				}
			}
		}
	}

	/* ====================================================================
	 * 4. UART-TX peripheral-reset overlap sweep (scan + intra-scan)
	 * ==================================================================== */
	for (int running = 0; running < 2; running++) {
		for (int parity = 0; parity < 2; parity++) {
			/* Scan-level sweep */
			for (int s = 0; s <= uart_scans + 2; s++) {
				setup_state(running != 0, parity);
				g_inject_scan_rst = s;
				int rc = run_cli_capture({"mp1-jtag", "uart-tx", "AB"});
				if (g_uart_rx_bytes.size() > 2) {
					fprintf(stderr, "FAIL [uart-tx scan=%d run=%d p=%d]: silent retry detected (bytes=%zu)\n",
						s, running, parity, g_uart_rx_bytes.size());
					retry_violations++;
					errs++;
				}
				bool exact = (g_uart_rx_bytes.size() == 2 &&
				              g_uart_rx_bytes[0] == 'A' && g_uart_rx_bytes[1] == 'B');
				if (!exact && rc == 0) {
					fprintf(stderr, "FAIL [uart-tx scan=%d run=%d p=%d]: dropped uart-tx returned exit 0 (bytes=%zu)\n",
						s, running, parity, g_uart_rx_bytes.size());
					uart_false_pass++;
					errs++;
				}
			}
			/* Intra-scan sweep on byte 0 and byte 1 of CMD_UART_RX_PUSH */
			for (int occ = 0; occ < 2; occ++) {
				for (int ip = 1; ip < IP_COUNT; ip++) {
					if (ip == IP_BEFORE_GETDATA)
						continue;
					setup_state(running != 0, parity);
					g_target_op   = CMD_UART_RX_PUSH;
					g_target_occ  = occ;
					g_intra_point = static_cast<IntraPoint>(ip);
					int rc = run_cli_capture({"mp1-jtag", "uart-tx", "AB"});
					if (g_uart_rx_bytes.size() > 2) {
						fprintf(stderr, "FAIL [uart-tx occ=%d intra=%s run=%d p=%d]: silent retry detected (bytes=%zu)\n",
							occ, kIntraNames[ip], running, parity, g_uart_rx_bytes.size());
						retry_violations++;
						errs++;
					}
					if (rc == 0) {
						fprintf(stderr, "FAIL [uart-tx occ=%d intra=%s run=%d p=%d]: reset-overlapped uart-tx returned exit 0 (bytes=%zu)\n",
							occ, kIntraNames[ip], running, parity, g_uart_rx_bytes.size());
						uart_false_pass++;
						errs++;
					}
				}
			}
		}
	}

	/* ====================================================================
	 * 5. Continuous rst_n=0 held low across poke / peek / uart-tx (p=0,1)
	 * ==================================================================== */
	for (int parity = 0; parity < 2; parity++) {
		/* poke while rst_n held low */
		setup_state(false, parity);
		g_mem[0][0]  = 0x11111111u;
		g_dut->rst_n = 0;
		step_periph_clk(4);
		int rc = run_cli_capture({"mp1-jtag", "poke", "0x0", "0xa5a55a5a"});
		if (rc == 0 || g_axi_wr_cnt != 0 || g_mem[0][0] != 0x11111111u) {
			fprintf(stderr, "FAIL [rst_held_low poke p=%d]: rc=%d wr_cnt=%d mem=0x%08x\n",
				parity, rc, g_axi_wr_cnt, g_mem[0][0]);
			poke_false_pass++;
			errs++;
		}

		/* peek while rst_n held low */
		setup_state(false, parity);
		g_mem[0][1]  = 0xdeadbeefu;
		g_dut->rst_n = 0;
		step_periph_clk(4);
		std::string out;
		rc = run_cli_capture({"mp1-jtag", "peek", "0x4"}, &out);
		if (rc == 0 || g_axi_rd_cnt != 0) {
			fprintf(stderr, "FAIL [rst_held_low peek p=%d]: rc=%d rd_cnt=%d out='%s'\n",
				parity, rc, g_axi_rd_cnt, out.c_str());
			peek_false_pass++;
			errs++;
		}

		/* uart-tx while rst_n held low */
		setup_state(false, parity);
		g_dut->rst_n = 0;
		step_periph_clk(4);
		rc = run_cli_capture({"mp1-jtag", "uart-tx", "AB"});
		if (rc == 0 || !g_uart_rx_bytes.empty()) {
			fprintf(stderr, "FAIL [rst_held_low uart-tx p=%d]: rc=%d bytes=%zu\n",
				parity, rc, g_uart_rx_bytes.size());
			uart_false_pass++;
			errs++;
		}
	}

	delete g_dut;

	if (errs == 0) {
		printf("PASS tb_mp1_jtag_reset_overlap: poke (%d scans + intra), peek (%d scans + intra), uart-tx (%d scans + intra) across running/held x parity 0/1: 0 false-pass, 0 retries\n",
			poke_scans + 3, peek_scans + 3, uart_scans + 3);
		return 0;
	}
	fprintf(stderr, "FAIL tb_mp1_jtag_reset_overlap: %d errors (poke_false_pass=%d, peek_false_pass=%d, uart_false_pass=%d, retry_violations=%d)\n",
		errs, poke_false_pass, peek_false_pass, uart_false_pass, retry_violations);
	return 1;
}
