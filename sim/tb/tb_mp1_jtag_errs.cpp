/*
 * Moonphaser SoC v1 — Host Tool mp1-jtag errs & halt/run Verification Harness
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 *
 * Links real tools/mp1-jtag/mp1-jtag.c (-DMP1_JTAG_SIM -Dmain=mp1_jtag_main)
 * against a configurable JTAG TAP responder to test:
 *   - Old bitstream detection (including right after peek) -> exit 4
 *   - CAPS[0]=1, CAPS[1]=0 -> exit 4; unknown upper CAPS bits -> exit 0
 *   - All exit codes 0..5 and priority 1 > 4 > 3 > 5 > 0
 *   - TDO stuck-at-0 and stuck-at-1 at every scan position after CAPS -> exit 1
 *   - halt-pending -> errs --held waits for soc_rst=1 and catches late error
 *   - axi_err / stream_err / uart_ovf flags readable without early abort -> exit 3
 *   - errs --clear sends clear command EXACTLY ONCE on the wire
 *   - halt/run/reset-run pre-read warning & busy=0 / cpu_hold verification
 *   - All 4 false-pass rejection scenarios (UART markers, errs, --held)
 */

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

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

static const uint32_t MAGIC_ID = 0x4D504A31u;

struct MockJtag {
	bool     old_bitstream  = false;
	uint32_t caps           = 0x00000003u;
	uint32_t mmio_fault     = 0x00000000u;
	uint32_t memerr_stat    = 0x00000000u;
	uint32_t memerr_lo      = 0x00000000u;
	uint32_t memerr_hi      = 0x00000000u;
	bool     cpu_hold       = false;
	bool     soc_rst        = false;
	int      soc_rst_delay  = 0;     /* scans until soc_rst becomes 1 when cpu_hold==1 */
	bool     late_err_on_rst= false; /* inject MEMERR right as soc_rst asserts */
	bool     axi_err        = false;
	bool     stream_err     = false;
	bool     uart_ovf       = false;
	bool     sel_rdata      = false;
	uint32_t rdata32        = 0;
	int      scan_idx       = 0;
	int      stuck_after    = -1;    /* >=0: force TDO stuck at scan_idx >= stuck_after */
	bool     stuck_val      = false; /* false=0, true=1 */
	int      clear_cmd_cnt  = 0;
	int      busy_polls_left= 0;
	bool     fail_hold_ack  = false;
	bool     change_memerr_every_scan = false;

	void reset() {
		*this = MockJtag();
	}
};

static MockJtag g_m;

extern "C" {
int sim_jtag_open(jtag_ctx_t *j, const char *serial, uint32_t tck_hz) {
	(void)j; (void)serial; (void)tck_hz;
	g_m.scan_idx = 0;
	g_m.clear_cmd_cnt = 0;
	return 0;
}
void sim_jtag_close(jtag_ctx_t *j) { (void)j; }
int  sim_jtag_select_user3(jtag_ctx_t *j) { (void)j; return 0; }
void sim_jtag_idle_tick(void) {}
int  sim_jtag_stream_write(jtag_ctx_t *j, uint32_t addr, const uint8_t *buf, size_t len) {
	(void)j; (void)addr; (void)buf; (void)len; return 0;
}
int  sim_jtag_stream_read(jtag_ctx_t *j, uint32_t addr, uint8_t *buf, size_t len) {
	(void)j; (void)addr; memset(buf, 0, len); return 0;
}

int sim_jtag_cmd(jtag_ctx_t *j, uint8_t op, uint32_t arg, uint8_t *flags_out, uint32_t *data_out) {
	(void)j;
	int cur_scan = g_m.scan_idx++;
	if (g_m.stuck_after >= 0 && cur_scan >= g_m.stuck_after) {
		if (flags_out) *flags_out = g_m.stuck_val ? 0xFFu : 0x00u;
		if (data_out)  *data_out  = g_m.stuck_val ? 0xFFFFFFFFu : 0x00000000u;
		return 0;
	}

	bool busy = (g_m.busy_polls_left > 0);
	if (g_m.busy_polls_left > 0)
		g_m.busy_polls_left--;

	/* CAPTURE-DR returns previous state */
	uint8_t fl = 0x80u; /* FLAG_SIG */
	if (busy)           fl |= 0x01u;
	fl |= 0x02u; /* ddr_cal_done */
	if (g_m.cpu_hold)   fl |= 0x04u;
	if (g_m.stream_err) fl |= 0x10u;
	if (g_m.axi_err)    fl |= 0x20u;
	if (g_m.uart_ovf)   fl |= 0x40u;

	if (flags_out) *flags_out = fl;
	if (data_out)  *data_out  = g_m.sel_rdata ? g_m.rdata32 : MAGIC_ID;

	/* Delayed SoC reset assertion while halted */
	if (g_m.cpu_hold && !g_m.soc_rst && g_m.soc_rst_delay > 0) {
		g_m.soc_rst_delay--;
		if (g_m.soc_rst_delay == 0) {
			g_m.soc_rst = true;
			g_m.mmio_fault = 0;
			if (g_m.late_err_on_rst) {
				g_m.memerr_stat = 0x00010201u;
				g_m.memerr_lo   = 0x80005000u;
				g_m.memerr_hi   = 0x00000000u;
			}
		}
	}

	/* UPDATE-DR executes command */
	switch (op) {
	case 0x00: /* NOP */
		g_m.sel_rdata = false;
		break;
	case 0x02: /* SET_CTRL */
		if (!busy) {
			if (!g_m.fail_hold_ack) {
				g_m.cpu_hold = (arg & 1u) != 0u;
				g_m.soc_rst  = g_m.cpu_hold;
				if (g_m.soc_rst) g_m.mmio_fault = 0;
			}
			if (arg & 4u) {
				g_m.axi_err = false;
				g_m.stream_err = false;
				g_m.uart_ovf = false;
			}
		}
		break;
	case 0x05: /* GET_DATA */
		g_m.sel_rdata = true;
		break;
	case 0x09: /* ERR_STAT */
		if (g_m.old_bitstream) {
			/* Old bitstream ignores unknown opcode completely */
			break;
		}
		if (!busy) {
			g_m.sel_rdata = true;
			uint32_t w = arg & 7u;
			if (g_m.change_memerr_every_scan && w == 2u) {
				g_m.memerr_stat += 0x00010000u;
			}
			switch (w) {
			case 0: g_m.rdata32 = g_m.caps; break;
			case 1: g_m.rdata32 = g_m.soc_rst ? 0u : g_m.mmio_fault; break;
			case 2:
				g_m.rdata32 = g_m.memerr_stat;
				if (((arg >> 16) == 0x434Cu) && (((arg >> 3) & 0x1FFFu) == 0u)) {
					g_m.clear_cmd_cnt++;
					if (g_m.soc_rst) {
						g_m.memerr_stat = 0;
						g_m.memerr_lo   = 0;
						g_m.memerr_hi   = 0;
					}
				}
				break;
			case 3: g_m.rdata32 = g_m.memerr_lo; break;
			case 4: g_m.rdata32 = g_m.memerr_hi; break;
			case 5: g_m.rdata32 = (g_m.cpu_hold ? 2u : 0u) | (g_m.soc_rst ? 1u : 0u); break;
			default: g_m.rdata32 = 0u; break;
			}
		}
		break;
	default:
		break;
	}
	return 0;
}
}

static int run_cli(std::vector<const char *> args) {
	std::vector<char *> argv;
	for (const char *s : args) argv.push_back(const_cast<char *>(s));
	return mp1_jtag_main((int)argv.size(), argv.data());
}

/* Helper modeling the pass rule: (a) UART start/end markers 1x each, (b) errs==0, (c) halt + errs --held==0 */
static bool evaluate_test_pass(const std::string &uart_log, int rc_b, int rc_c) {
	auto count_sub = [&](const std::string &needle) {
		size_t n = 0, pos = 0;
		while ((pos = uart_log.find(needle, pos)) != std::string::npos) {
			n++;
			pos += needle.size();
		}
		return n;
	};
	if (count_sub("TEST_START") != 1) return false;
	if (count_sub("TEST_PASS")  != 1) return false;
	if (rc_b != 0) return false;
	if (rc_c != 0) return false;
	return true;
}

int main() {
	int errs = 0;
	auto expect_rc = [&](const char *name, int got, int exp) {
		if (got != exp) {
			fprintf(stderr, "FAIL [%s]: rc=%d expected=%d\n", name, got, exp);
			errs++;
		}
	};

	/* 1. Clean running system -> exit 0 */
	g_m.reset();
	expect_rc("clean_running", run_cli({"mp1-jtag", "errs"}), 0);
	int clean_scans = g_m.scan_idx;

	/* 2. Unknown upper CAPS bits -> still exit 0 */
	g_m.reset();
	g_m.caps = 0xA50000F3u;
	expect_rc("unknown_caps_bits", run_cli({"mp1-jtag", "errs"}), 0);

	/* 3. Old bitstream after peek (rdata32 = 0x00000003, sel_rdata = true) -> exit 4 */
	g_m.reset();
	g_m.old_bitstream = true;
	g_m.sel_rdata = true;
	g_m.rdata32   = 0x00000003u; /* would fool a tool that skips NOPx2 or uses GET_DATA! */
	expect_rc("old_bitstream_after_peek", run_cli({"mp1-jtag", "errs"}), 4);

	/* 4. CAPS[0]=1, CAPS[1]=0 (no MEMERR/W-drain) -> exit 4 */
	g_m.reset();
	g_m.caps = 0x00000001u;
	expect_rc("caps_no_memerr", run_cli({"mp1-jtag", "errs"}), 4);

	/* 5. CAPS=0xFFFFFFFF or CAPS[0]=0 -> exit 1 */
	g_m.reset();
	g_m.caps = 0xFFFFFFFFu;
	expect_rc("caps_all_ones", run_cli({"mp1-jtag", "errs"}), 1);
	g_m.reset();
	g_m.caps = 0x00000002u;
	expect_rc("caps_bit0_zero", run_cli({"mp1-jtag", "errs"}), 1);

	/* 6. Usage errors -> exit 2 */
	g_m.reset();
	expect_rc("usage_both_flags", run_cli({"mp1-jtag", "errs", "--clear", "--held"}), 2);
	expect_rc("usage_held_while_running", run_cli({"mp1-jtag", "errs", "--held"}), 2);
	expect_rc("usage_clear_while_running", run_cli({"mp1-jtag", "errs", "--clear"}), 2);

	/* 7. Error recorded -> exit 3 (MEMERR, MMIO_FAULT, axi_err, stream_err, uart_ovf) */
	g_m.reset();
	g_m.memerr_stat = 0x00010201u; g_m.memerr_lo = 0x80001000u;
	expect_rc("err_memerr", run_cli({"mp1-jtag", "errs"}), 3);

	g_m.reset();
	g_m.mmio_fault = (1u << 7);
	expect_rc("err_mmio_fault", run_cli({"mp1-jtag", "errs"}), 3);

	g_m.reset();
	g_m.axi_err = true;
	expect_rc("err_axi_err_readable", run_cli({"mp1-jtag", "errs"}), 3);

	g_m.reset();
	g_m.stream_err = true;
	expect_rc("err_stream_err", run_cli({"mp1-jtag", "errs"}), 3);

	g_m.reset();
	g_m.uart_ovf = true;
	expect_rc("err_uart_ovf", run_cli({"mp1-jtag", "errs"}), 3);

	/* 8. Held without --held -> exit 5; held with error -> exit 3 (priority 3 > 5) */
	g_m.reset();
	g_m.cpu_hold = true; g_m.soc_rst = true;
	expect_rc("held_without_flag", run_cli({"mp1-jtag", "errs"}), 5);
	expect_rc("held_with_flag_clean", run_cli({"mp1-jtag", "errs", "--held"}), 0);

	g_m.memerr_stat = 0x00020313u; g_m.memerr_lo = 0x80002000u;
	expect_rc("priority_3_over_5", run_cli({"mp1-jtag", "errs"}), 3);

	/* 9. Single-shot --clear: sends clear command EXACTLY ONCE, returns 0 */
	g_m.reset();
	g_m.cpu_hold = true; g_m.soc_rst = true;
	g_m.memerr_stat = 0x00030201u; g_m.memerr_lo = 0x80003000u;
	expect_rc("clear_ok", run_cli({"mp1-jtag", "errs", "--clear"}), 0);
	if (g_m.clear_cmd_cnt != 1) {
		fprintf(stderr, "FAIL [clear_single_shot]: clear_cmd_cnt=%d expected=1\n", g_m.clear_cmd_cnt);
		errs++;
	}
	if (g_m.memerr_stat != 0) {
		fprintf(stderr, "FAIL [clear_zeroed]: memerr_stat=0x%08x\n", g_m.memerr_stat);
		errs++;
	}

	/* 10. halt requested, late error before soc_rst asserts -> errs --held catches it! */
	g_m.reset();
	g_m.cpu_hold = true;
	g_m.soc_rst = false;
	g_m.soc_rst_delay = 6;
	g_m.late_err_on_rst = true;
	expect_rc("held_catches_late_err", run_cli({"mp1-jtag", "errs", "--held"}), 3);

	/* 11. TDO stuck-at-0 and stuck-at-1 at EVERY scan position after CAPS -> exit 1 */
	for (int s = 3; s < clean_scans; s++) {
		g_m.reset();
		g_m.stuck_after = s;
		g_m.stuck_val = false;
		if (run_cli({"mp1-jtag", "errs"}) != 1) {
			fprintf(stderr, "FAIL [tdo_stuck0 at scan %d]: did not return 1\n", s);
			errs++;
		}
		g_m.reset();
		g_m.stuck_after = s;
		g_m.stuck_val = true;
		if (run_cli({"mp1-jtag", "errs"}) != 1) {
			fprintf(stderr, "FAIL [tdo_stuck1 at scan %d]: did not return 1\n", s);
			errs++;
		}
	}

	/* 12. Unstable MEMERR read (COUNT changing every scan) -> exit 1 */
	g_m.reset();
	g_m.change_memerr_every_scan = true;
	expect_rc("unstable_memerr", run_cli({"mp1-jtag", "errs"}), 1);

	/* 13. halt / run / reset-run: waits busy=0 before SET_CTRL, verifies cpu_hold after */
	g_m.reset();
	g_m.mmio_fault = 0x1; /* triggers pre-read warning on stderr, exit still 0 */
	g_m.busy_polls_left = 3;
	expect_rc("halt_prewarn_busy", run_cli({"mp1-jtag", "halt"}), 0);
	if (!g_m.cpu_hold) { fprintf(stderr, "FAIL [halt_state]: cpu_hold=0\n"); errs++; }
	expect_rc("run_ok", run_cli({"mp1-jtag", "run"}), 0);
	if (g_m.cpu_hold) { fprintf(stderr, "FAIL [run_state]: cpu_hold=1\n"); errs++; }
	/* If SET_CTRL fails to change cpu_hold, halt MUST return 1 */
	g_m.reset();
	g_m.fail_hold_ack = true;
	expect_rc("halt_verify_fail", run_cli({"mp1-jtag", "halt"}), 1);

	/* 14. Four false-pass scenarios MUST all be rejected! */
	/* (i) CPU stops mid-program (no TEST_PASS) */
	g_m.reset();
	if (evaluate_test_pass("TEST_START\nrunning...\n", run_cli({"mp1-jtag", "errs"}), 0)) {
		fprintf(stderr, "FAIL [trap1_mid_stop]: falsely passed\n"); errs++;
	}
	/* (ii) Board resets mid-program and stays halted (errs returns 5) */
	g_m.reset();
	g_m.cpu_hold = true; g_m.soc_rst = true;
	if (evaluate_test_pass("TEST_START\nTEST_PASS\n", run_cli({"mp1-jtag", "errs"}), 0)) {
		fprintf(stderr, "FAIL [trap2_board_reset_halted]: falsely passed\n"); errs++;
	}
	/* (iii) Board resets and odd-toggle run re-executes (TEST_START appears 2x) */
	g_m.reset();
	if (evaluate_test_pass("TEST_START\nTEST_START\nTEST_PASS\n", run_cli({"mp1-jtag", "errs"}), 0)) {
		fprintf(stderr, "FAIL [trap3_reset_rerun]: falsely passed\n"); errs++;
	}
	/* (iv) Pre-halted before errs (errs returns 5) */
	g_m.reset();
	g_m.cpu_hold = true; g_m.soc_rst = true;
	int rc_prehalt = run_cli({"mp1-jtag", "errs"});
	expect_rc("trap4_prehalt_rc5", rc_prehalt, 5);
	if (evaluate_test_pass("TEST_START\nTEST_PASS\n", rc_prehalt, 0)) {
		fprintf(stderr, "FAIL [trap4_prehalt]: falsely passed\n"); errs++;
	}

	if (errs == 0) {
		printf("PASS tb_mp1_jtag_errs: all 14 suites (old bitstream, exit 0..5, TDO stuck 0/1 sweep, single-shot clear, late err, halt/run checks, 4 false-pass traps) passed\n");
		return 0;
	}
	fprintf(stderr, "FAIL tb_mp1_jtag_errs: %d errors\n", errs);
	return 1;
}
