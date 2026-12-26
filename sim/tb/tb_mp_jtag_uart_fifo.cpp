/*
 * Moonphaser SoC v1 — Real-RTL Verilator Testbench for mp_jtag_debug
 *                     UART TX Capture FIFO Read/Write Race & Parity Suite
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 *
 * Instantiates real rtl/soc/mp1/jtag/mp_jtag_debug.v (+ am_sync.v) and checks:
 *   1. Reproduction sweep: n=0..5 preloaded bytes + UART_POP4 + next-byte
 *      arrival swept across clk offsets 0..199.
 *   2. Wrap-around sweep: same sweep after wrapping past 2048 bytes and across
 *      BRAM address 0 and 12-bit pointer wrap, with distinct non-zero bytes.
 *   3. Continuous random stream: 20 seeds x 10,000 bytes (non-overflowing),
 *      verifying 0 drops/duplicates/corruptions and UART_STAT <= readable.
 *   4. Overflow parity: 2048/2049/2100 bytes without reading, exact overflow
 *      threshold cycle, and simultaneous read+write when full.
 *   5. SET_CTRL FIFO clear race: sweep clear vs byte arrival and UART_POP4,
 *      plus fast-TCK post-clear uart_nonempty check.
 */

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <string>
#include <vector>

#include "Vmp_jtag_debug.h"
#include "verilated.h"

namespace {

constexpr uint8_t CMD_NOP       = 0x00;
constexpr uint8_t CMD_SET_CTRL  = 0x02;
constexpr uint8_t CMD_GET_DATA  = 0x05;
constexpr uint8_t CMD_UART_POP4 = 0x06;
constexpr uint8_t CMD_UART_STAT = 0x08;

constexpr uint8_t FLAG_BUSY     = (1u << 0);
constexpr uint8_t FLAG_UART_NE  = (1u << 3);
constexpr uint8_t FLAG_UART_OVF = (1u << 6);

constexpr uint32_t CTRL_HOLD_BOOT      = (1u << 0) | (1u << 3);
constexpr uint32_t CTRL_CLR_UART       = CTRL_HOLD_BOOT | (1u << 1);
constexpr uint32_t CTRL_CLR_STICKY     = CTRL_HOLD_BOOT | (1u << 2);

struct ScheduledWrite {
	uint64_t cycle;
	uint8_t  byte;
};

struct Harness {
	Vmp_jtag_debug *dut = nullptr;

	uint64_t now_ps      = 0;
	uint64_t clk_half_ps = 5000;   /* 100 MHz periph_clk */
	uint64_t tck_half_ps = 20000;  /* 25 MHz TCK */
	uint64_t next_clk_ps = 5000;
	uint64_t next_tck_ps = 20000;

	uint64_t clk_cycles  = 0;      /* number of posedge clk completed */

	/* Pending single-cycle UART snoop writes scheduled at specific clk_cycles */
	std::deque<ScheduledWrite> sched;
	uint64_t writes_accepted_total = 0;

	/* Optional continuous stream generator callback */
	bool     stream_active    = false;
	uint64_t stream_rng       = 1;
	uint32_t stream_seed      = 1;
	uint32_t stream_sent      = 0;
	uint32_t stream_target    = 0;
	uint32_t stream_gap       = 0;
	uint32_t stream_inflight  = 0;
	std::vector<uint64_t> write_clk_history;
	std::deque<uint8_t>   expected_bytes;

	Harness() {
		dut = new Vmp_jtag_debug;
		reset(5000, 20000);
	}

	~Harness() {
		delete dut;
	}

	static uint32_t xorshift32(uint64_t &st) {
		uint64_t x = st;
		x ^= x << 13;
		x ^= x >> 7;
		x ^= x << 17;
		st = x;
		return static_cast<uint32_t>(x & 0xFFFFFFFFu);
	}

	void reset(uint64_t c_half = 5000, uint64_t t_half = 20000) {
		now_ps      = 0;
		clk_half_ps = c_half;
		tck_half_ps = t_half;
		next_clk_ps = c_half;
		next_tck_ps = t_half;
		clk_cycles  = 0;
		sched.clear();
		writes_accepted_total = 0;
		stream_active = false;
		write_clk_history.clear();
		expected_bytes.clear();

		dut->clk                = 0;
		dut->rst_n              = 0;
		dut->tck                = 0;
		dut->tdi                = 0;
		dut->sel                = 0;
		dut->capture            = 0;
		dut->shift              = 0;
		dut->update             = 0;
		dut->ddr_cal_done_i     = 1;
#ifndef OLD_RTL_PORTS
		dut->soc_rst_n_i        = 1;
		dut->err_caps_i         = 0;
		dut->err_mmio_fault_i   = 0;
		dut->err_memerr_stat_i  = 0;
		dut->err_memerr_addr_lo_i = 0;
		dut->err_memerr_addr_hi_i = 0;
#endif
		dut->uart_snoop_valid_i = 0;
		dut->uart_snoop_byte_i  = 0;
		dut->m_ddr_awready      = 1;
		dut->m_ddr_wready       = 1;
		dut->m_ddr_bid          = 0;
		dut->m_ddr_bresp        = 0;
		dut->m_ddr_bvalid       = 0;
		dut->m_ddr_arready      = 1;
		dut->m_ddr_rid          = 0;
		for (int i = 0; i < 8; i++)
			dut->m_ddr_rdata[i] = 0;
		dut->m_ddr_rresp        = 0;
		dut->m_ddr_rlast        = 0;
		dut->m_ddr_rvalid       = 0;
		dut->eval();

		for (int i = 0; i < 6; i++)
			step_clk_posedge();
		dut->rst_n = 1;
		dut->eval();
		for (int i = 0; i < 6; i++)
			step_clk_posedge();
	}

	void prepare_uart_inputs_for_cycle(uint64_t cyc) {
		dut->uart_snoop_valid_i = 0;
		dut->uart_snoop_byte_i  = 0;

		while (!sched.empty() && sched.front().cycle < cyc)
			sched.pop_front();
		if (!sched.empty() && sched.front().cycle == cyc) {
			dut->uart_snoop_valid_i = 1;
			dut->uart_snoop_byte_i  = sched.front().byte;
			sched.pop_front();
			return;
		}

		if (stream_active && stream_sent < stream_target) {
			if (stream_gap > 0) {
				stream_gap--;
			} else if (stream_inflight < 1800) {
				uint8_t b = static_cast<uint8_t>(
					((stream_sent * 37u + stream_seed * 13u) % 251u) + 1u);
				dut->uart_snoop_valid_i = 1;
				dut->uart_snoop_byte_i  = b;
				expected_bytes.push_back(b);
				write_clk_history.push_back(cyc);
				stream_sent++;
				stream_inflight++;

				uint32_t r = xorshift32(stream_rng);
				uint32_t mode = r & 7u;
				if (mode < 3u)
					stream_gap = 0;                  /* back-to-back */
				else if (mode < 6u)
					stream_gap = (r >> 3) & 7u;      /* 0..7 cycles */
				else
					stream_gap = ((r >> 3) & 31u) + 8u; /* 8..39 cycles */
			}
		}
	}

	/* Advance simulation by one event (either clk edge or tck edge) */
	bool step_event(bool &clk_pos, bool &tck_pos) {
		clk_pos = false;
		tck_pos = false;

		uint64_t target = (next_clk_ps <= next_tck_ps) ? next_clk_ps : next_tck_ps;
		now_ps = target;

		bool do_clk = (now_ps == next_clk_ps);
		bool do_tck = (now_ps == next_tck_ps);

		if (do_clk && dut->clk == 0) {
			prepare_uart_inputs_for_cycle(clk_cycles);
		}

		if (do_clk) {
			dut->clk ^= 1;
			next_clk_ps += clk_half_ps;
			if (dut->clk == 1) {
				clk_pos = true;
				clk_cycles++;
			}
		}
		if (do_tck) {
			dut->tck ^= 1;
			next_tck_ps += tck_half_ps;
			if (dut->tck == 1)
				tck_pos = true;
		}

		dut->eval();

		/* Deassert single-cycle snoop valid on negedge clk */
		if (do_clk && dut->clk == 0) {
			dut->uart_snoop_valid_i = 0;
			dut->uart_snoop_byte_i  = 0;
			dut->eval();
		}
		return true;
	}

	void step_clk_posedge() {
		bool cp = false, tp = false;
		while (!cp)
			step_event(cp, tp);
	}

	void step_tck_posedge() {
		bool cp = false, tp = false;
		while (!tp)
			step_event(cp, tp);
	}

	void wait_clk_cycles(uint64_t n) {
		uint64_t target = clk_cycles + n;
		while (clk_cycles < target)
			step_clk_posedge();
	}

	void push_uart_byte_now(uint8_t b) {
		sched.push_back({clk_cycles, b});
		step_clk_posedge();
	}

	void push_uart_bytes_now(const std::vector<uint8_t> &bytes) {
		uint64_t base = clk_cycles;
		for (size_t i = 0; i < bytes.size(); i++)
			sched.push_back({base + i, bytes[i]});
		wait_clk_cycles(bytes.size());
	}

	/*
	 * Execute a 40-bit JTAG DR transaction:
	 *   Capture-DR -> 40x Shift-DR -> Update-DR.
	 * Returns captured status_flags and status_data.
	 * If update_clk_out != nullptr, stores clk_cycles immediately after
	 * the Update-DR posedge tck (i.e., the cycle index of the NEXT posedge clk).
	 */
	void jtag_xfer_raw(uint8_t op, uint32_t arg,
	                   uint8_t &flags_out, uint32_t &data_out,
	                   uint64_t *update_clk_out = nullptr,
	                   int64_t sched_rel_update = -1,
	                   uint8_t sched_byte = 0) {
		uint64_t tx = static_cast<uint64_t>(op) | (static_cast<uint64_t>(arg) << 8);
		uint64_t rx = 0;

		/* Ensure we are at tck == 0 before driving TAP controls */
		while (dut->tck != 0) {
			bool cp = false, tp = false;
			step_event(cp, tp);
		}

		/* Capture-DR */
		dut->sel     = 1;
		dut->capture = 1;
		dut->shift   = 0;
		dut->update  = 0;
		dut->tdi     = 0;
		dut->eval();
		step_tck_posedge();

		/* Shift-DR (40 bits, LSB-first) */
		for (int i = 0; i < 40; i++) {
			while (dut->tck != 0) {
				bool cp = false, tp = false;
				step_event(cp, tp);
			}
			uint64_t bit_out = static_cast<uint64_t>(dut->tdo & 1u);
			rx |= (bit_out << i);

			dut->capture = 0;
			dut->shift   = 1;
			dut->update  = 0;
			dut->tdi     = static_cast<uint8_t>((tx >> i) & 1u);
			dut->eval();
			step_tck_posedge();
		}

		/* Update-DR */
		while (dut->tck != 0) {
			bool cp = false, tp = false;
			step_event(cp, tp);
		}
		dut->capture = 0;
		dut->shift   = 0;
		dut->update  = 1;
		dut->tdi     = 0;
		dut->eval();

		if (sched_rel_update >= 0) {
			/*
			 * Schedule relative to the clk_cycles value at the Update-DR edge.
			 * Find the clk_cycles right before Update-DR posedge tck completes.
			 */
			uint64_t upd_tck_ps = next_tck_ps;
			uint64_t clk_before_upd = clk_cycles;
			uint64_t sim_next_clk = next_clk_ps;
			uint8_t  sim_clk_val  = dut->clk;
			while (sim_next_clk <= upd_tck_ps) {
				sim_clk_val ^= 1;
				if (sim_clk_val == 1)
					clk_before_upd++;
				sim_next_clk += clk_half_ps;
			}
			sched.push_back({clk_before_upd + static_cast<uint64_t>(sched_rel_update), sched_byte});
		}

		step_tck_posedge();

		if (update_clk_out)
			*update_clk_out = clk_cycles;

		while (dut->tck != 0) {
			bool cp = false, tp = false;
			step_event(cp, tp);
		}
		dut->sel     = 0;
		dut->capture = 0;
		dut->shift   = 0;
		dut->update  = 0;
		dut->tdi     = 0;
		dut->eval();

		flags_out = static_cast<uint8_t>(rx & 0xFFu);
		data_out  = static_cast<uint32_t>((rx >> 8) & 0xFFFFFFFFu);
	}

	/* Poll CAPTURE-DR via CMD_GET_DATA (does not issue a new periph_clk op) */
	uint8_t poll_until_not_busy(uint32_t &data_out, int max_polls = 200) {
		uint8_t fl = 0;
		for (int i = 0; i < max_polls; i++) {
			jtag_xfer_raw(CMD_GET_DATA, 0, fl, data_out);
			if ((fl & FLAG_BUSY) == 0)
				return fl;
		}
		std::fprintf(stderr, "FATAL: JTAG stuck busy (fl=0x%02x)\n", fl);
		std::exit(2);
	}

	uint8_t cmd_sync(uint8_t op, uint32_t arg, uint32_t &data_out,
	                 uint64_t *update_clk_out = nullptr,
	                 int64_t sched_rel_update = -1,
	                 uint8_t sched_byte = 0) {
		uint8_t fl0 = 0;
		uint32_t d0 = 0;
		jtag_xfer_raw(op, arg, fl0, d0, update_clk_out, sched_rel_update, sched_byte);
		return poll_until_not_busy(data_out);
	}

	uint32_t uart_stat(uint8_t *flags_out = nullptr, uint64_t *update_clk_out = nullptr,
	                   int64_t sched_rel_update = -1, uint8_t sched_byte = 0) {
		uint32_t data = 0;
		uint8_t fl = cmd_sync(CMD_UART_STAT, 0, data, update_clk_out,
		                      sched_rel_update, sched_byte);
		if (flags_out)
			*flags_out = fl;
		return data;
	}

	uint32_t uart_pop4(uint8_t *flags_out = nullptr, uint64_t *update_clk_out = nullptr,
	                   int64_t sched_rel_update = -1, uint8_t sched_byte = 0) {
		uint32_t data = 0;
		uint8_t fl = cmd_sync(CMD_UART_POP4, 0, data, update_clk_out,
		                      sched_rel_update, sched_byte);
		if (flags_out)
			*flags_out = fl;
		return data;
	}

	uint8_t set_ctrl(uint32_t arg, uint64_t *update_clk_out = nullptr,
	                 int64_t sched_rel_update = -1, uint8_t sched_byte = 0) {
		uint32_t data = 0;
		return cmd_sync(CMD_SET_CTRL, arg, data, update_clk_out,
		                sched_rel_update, sched_byte);
	}
};

/* Extract non-zero bytes from UART_POP4 word; returns false if a zero precedes a non-zero byte */
static bool unpack_pop4(uint32_t w, std::vector<uint8_t> &out) {
	bool saw_zero = false;
	for (int i = 0; i < 4; i++) {
		uint8_t b = static_cast<uint8_t>((w >> (i * 8)) & 0xFFu);
		if (b == 0) {
			saw_zero = true;
		} else {
			if (saw_zero)
				return false;
			out.push_back(b);
		}
	}
	return true;
}

static uint64_t fnv1a_bytes(const std::vector<uint8_t> &v) {
	uint64_t h = 14695981039346656037ull;
	for (uint8_t b : v) {
		h ^= static_cast<uint64_t>(b);
		h *= 1099511628211ull;
	}
	return h;
}

static uint8_t distinct_byte(uint64_t seq) {
	return static_cast<uint8_t>((seq % 251u) + 1u);
}

/* =========================================================================
 * Test 1: Reproduction Sweep (n = 0..5, arrival cycle 0..199)
 * ========================================================================= */
static int run_test1_repro(bool verbose_fail) {
	int fail_points = 0;
	int total_points = 0;
	uint64_t seq = 1;
	Harness h;

	for (int n = 0; n <= 5; n++) {
		for (int arr = 0; arr <= 199; arr++) {
			total_points++;
			h.reset(5000, 20000);

			std::vector<uint8_t> expected;
			for (int i = 0; i < n; i++)
				expected.push_back(distinct_byte(seq++));
			if (!expected.empty()) {
				h.push_uart_bytes_now(expected);
				h.wait_clk_cycles(3);
			}

			uint8_t b_new = distinct_byte(seq++);
			expected.push_back(b_new);

			std::vector<uint8_t> got;
			uint32_t w0 = h.uart_pop4(nullptr, nullptr, arr, b_new);
			bool ok = unpack_pop4(w0, got);

			/* Ensure scheduled byte has definitely been injected and settled */
			while (!h.sched.empty())
				h.step_clk_posedge();
			h.wait_clk_cycles(4);

			/* Drain remaining bytes */
			for (int iter = 0; iter < 16; iter++) {
				uint32_t w = h.uart_pop4();
				if (w == 0)
					break;
				if (!unpack_pop4(w, got))
					ok = false;
			}
			uint32_t rem = h.uart_stat();
			if (rem != 0)
				ok = false;

			if (!ok || got != expected) {
				fail_points++;
				if (verbose_fail && fail_points <= 12) {
					std::printf("  [T1 fail] n=%d arr=%d: got=%zu exp=%zu",
					            n, arr, got.size(), expected.size());
					if (!got.empty())
						std::printf(" got[last]=0x%02x", got.back());
					std::printf(" exp[last]=0x%02x rem=%u\n", expected.back(), rem);
				}
			}
		}
	}

	std::printf("Test 1 (Repro sweep n=0..5 x arr=0..199): %d/%d failing points\n",
	            fail_points, total_points);
	return fail_points;
}

/* =========================================================================
 * Test 2: Wrap-Around Sweep (past 2048 bytes and across address-0 wrap)
 * ========================================================================= */
static int run_test2_wrap() {
	static const uint32_t kWrapTargets[] = {2048, 4096};
	int fail_points = 0;
	int total_points = 0;
	uint64_t seq = 17;
	Harness h;

	for (uint32_t wrap_target : kWrapTargets) {
		for (int n = 0; n <= 5; n++) {
			h.reset(5000, 20000);

			/*
			 * Advance FIFO pointers so arr=3 (the active P_UART_POP4 window)
			 * lands directly on wrap_target (BRAM address 2047->0 and 12-bit
			 * pointer 4095->0), with every BRAM slot pre-filled with distinct
			 * non-zero values from prior passes.
			 */
			uint32_t start_off = wrap_target - static_cast<uint32_t>(3 * (n + 1));
			uint32_t done = 0;
			while (done < start_off) {
				uint32_t chunk = start_off - done;
				if (chunk > 1024)
					chunk = 1024;
				std::vector<uint8_t> fill(chunk);
				for (uint32_t i = 0; i < chunk; i++)
					fill[i] = distinct_byte(seq++);
				h.push_uart_bytes_now(fill);
				h.wait_clk_cycles(3);
				uint32_t drained = 0;
				while (drained < chunk) {
					uint32_t w = h.uart_pop4();
					std::vector<uint8_t> tmp;
					if (!unpack_pop4(w, tmp) || tmp.empty()) {
						std::fprintf(stderr, "FAIL [T2 prefill]: drain stalled at %u/%u\n",
						             drained, chunk);
						return fail_points + 1;
					}
					drained += static_cast<uint32_t>(tmp.size());
				}
				done += chunk;
			}

			for (int arr = 0; arr <= 199; arr++) {
				total_points++;
				std::vector<uint8_t> expected;
				for (int i = 0; i < n; i++)
					expected.push_back(distinct_byte(seq++));
				if (!expected.empty()) {
					h.push_uart_bytes_now(expected);
					h.wait_clk_cycles(3);
				}

				uint8_t b_new = distinct_byte(seq++);
				expected.push_back(b_new);

				std::vector<uint8_t> got;
				uint32_t w0 = h.uart_pop4(nullptr, nullptr, arr, b_new);
				bool ok = unpack_pop4(w0, got);

				while (!h.sched.empty())
					h.step_clk_posedge();
				h.wait_clk_cycles(4);

				for (int iter = 0; iter < 16; iter++) {
					uint32_t w = h.uart_pop4();
					if (w == 0)
						break;
					if (!unpack_pop4(w, got))
						ok = false;
				}
				uint32_t rem = h.uart_stat();
				if (rem != 0)
					ok = false;

				if (!ok || got != expected) {
					fail_points++;
					if (fail_points <= 12) {
						std::printf("  [T2 fail] wrap=%u n=%d arr=%d: got=%zu exp=%zu\n",
						            wrap_target, n, arr, got.size(), expected.size());
					}
				}
			}
		}
	}

	std::printf("Test 2 (Wrap-around target={2048,4096} x n=0..5 x arr=0..199): %d/%d failing points\n",
	            fail_points, total_points);
	return fail_points;
}

/* =========================================================================
 * Test 3: Continuous Random Stream (20 seeds x 10,000 bytes + UART_STAT bound)
 * ========================================================================= */
static int run_test3_stream() {
	int errors = 0;
	Harness h;

	/*
	 * 3a. Deterministic UART_STAT visibility check:
	 *     A byte written at posedge c is not latched into BRAM read register
	 *     until posedge c+1 (readable starting at posedge c+2).
	 *     OP_UART_STAT executes in P_IDLE at c_stat = c_upd + 2, where c_upd
	 *     is the first posedge clk after Update-DR.
	 *     If a byte is written at c_stat - 1 (= c_upd + 1), readable count
	 *     at c_stat is 0, so UART_STAT must return 0.
	 */
	for (int arr = 0; arr <= 6; arr++) {
		h.reset(5000, 20000);
		uint64_t c_upd = 0;
		uint32_t cnt = h.uart_stat(nullptr, &c_upd, arr, 0x5Au);
		/*
		 * Write was scheduled at c_write = c_upd + arr.
		 * OP_UART_STAT samples uart_count at c_stat = c_upd + 2.
		 * Readable bytes at c_stat is 1 iff c_write <= c_stat - 2 (i.e. arr == 0).
		 */
		uint32_t max_readable = (arr <= 0) ? 1u : 0u;
		if (cnt > max_readable) {
			std::printf("FAIL [T3a UART_STAT visibility]: arr=%d stat_cnt=%u > readable=%u\n",
			            arr, cnt, max_readable);
			errors++;
		}
	}

	/*
	 * 3b. 20 seeds x 10,000 bytes continuous random stream.
	 */
	constexpr int kSeeds = 20;
	constexpr uint32_t kBytesPerSeed = 10000;
	uint64_t total_bytes_checked = 0;
	uint64_t total_stat_checks = 0;

	for (int seed = 1; seed <= kSeeds; seed++) {
		h.reset(5000, 15000);
		h.stream_active   = true;
		h.stream_rng      = 0x9E3779B97F4A7C15ull ^ (static_cast<uint64_t>(seed) * 0xBF58476D1CE4E5B9ull);
		h.stream_seed     = static_cast<uint32_t>(seed);
		h.stream_sent     = 0;
		h.stream_target   = kBytesPerSeed;
		h.stream_gap      = 0;
		h.stream_inflight = 0;
		h.write_clk_history.clear();
		h.expected_bytes.clear();

		uint64_t popped_total = 0;
		uint32_t iter = 0;

		while (popped_total < kBytesPerSeed) {
			iter++;
			if ((iter & 3u) == 0u) {
				/* Check UART_STAT <= readable bytes at c_stat = c_upd + 2 */
				uint8_t fl = 0;
				uint64_t c_upd = 0;
				uint32_t st = h.uart_stat(&fl, &c_upd);
				total_stat_checks++;

				if (fl & FLAG_UART_OVF) {
					std::printf("FAIL [T3b seed=%d]: unexpected UART_OVF\n", seed);
					errors++;
					break;
				}

				/* Count writes that occurred at cycle <= (c_upd + 2) - 2 = c_upd */
				uint64_t readable_writes = 0;
				/* write_clk_history is sorted ascending; scan from popped_total */
				for (size_t idx = popped_total; idx < h.write_clk_history.size(); idx++) {
					if (h.write_clk_history[idx] <= c_upd)
						readable_writes++;
					else
						break;
				}
				if (st > readable_writes) {
					std::printf("FAIL [T3b seed=%d iter=%u]: UART_STAT=%u > readable=%llu\n",
					            seed, iter, st,
					            static_cast<unsigned long long>(readable_writes));
					errors++;
					break;
				}
			}

			uint8_t fl = 0;
			uint32_t w = h.uart_pop4(&fl);
			if (fl & FLAG_UART_OVF) {
				std::printf("FAIL [T3b seed=%d]: unexpected UART_OVF on pop\n", seed);
				errors++;
				break;
			}
			std::vector<uint8_t> got;
			if (!unpack_pop4(w, got)) {
				std::printf("FAIL [T3b seed=%d]: zero-gap in UART_POP4 word=0x%08x\n", seed, w);
				errors++;
				break;
			}
			for (uint8_t b : got) {
				if (h.expected_bytes.empty()) {
					std::printf("FAIL [T3b seed=%d]: extra byte 0x%02x when queue empty\n", seed, b);
					errors++;
					break;
				}
				uint8_t exp = h.expected_bytes.front();
				h.expected_bytes.pop_front();
				h.stream_inflight--;
				if (b != exp) {
					std::printf("FAIL [T3b seed=%d pos=%llu]: got=0x%02x exp=0x%02x\n",
					            seed, static_cast<unsigned long long>(popped_total), b, exp);
					errors++;
					break;
				}
				popped_total++;
				total_bytes_checked++;
			}
			if (errors > 0)
				break;

			if (iter > 200000) {
				std::printf("FAIL [T3b seed=%d]: timeout popped=%llu/%u sent=%u\n",
				            seed, static_cast<unsigned long long>(popped_total),
				            kBytesPerSeed, h.stream_sent);
				errors++;
				break;
			}
		}

		if (errors > 0)
			break;

		/* Verify FIFO is completely empty after draining */
		uint32_t rem = h.uart_stat();
		if (rem != 0 || !h.expected_bytes.empty()) {
			std::printf("FAIL [T3b seed=%d]: post-drain rem=%u exp_q=%zu\n",
			            seed, rem, h.expected_bytes.size());
			errors++;
			break;
		}
	}

	std::printf("Test 3 (Random stream %d seeds x %u bytes, %llu stat checks): %d errors\n",
	            kSeeds, kBytesPerSeed,
	            static_cast<unsigned long long>(total_stat_checks), errors);
	(void)total_bytes_checked;
	return errors;
}

/* =========================================================================
 * Test 4: Overflow Parity (2048/2049/2100 + exact ovf cycle + full rw race)
 * ========================================================================= */
struct OvfSnapshot {
	std::vector<std::string> lines;
};

static OvfSnapshot collect_test4_overflow() {
	OvfSnapshot snap;
	Harness h;
	char buf[256];

	/* 4a. Feed 2048, 2049, 2100 bytes without reading */
	static const uint32_t kCounts[] = {2048, 2049, 2100};
	for (uint32_t n : kCounts) {
		h.reset(5000, 20000);
		std::vector<uint8_t> data(n);
		for (uint32_t i = 0; i < n; i++)
			data[i] = distinct_byte(i);
		h.push_uart_bytes_now(data);
		h.wait_clk_cycles(4);

		uint8_t fl = 0;
		uint32_t st = h.uart_stat(&fl);
		int ovf = (fl & FLAG_UART_OVF) ? 1 : 0;

		std::vector<uint8_t> drained;
		for (int iter = 0; iter < 600; iter++) {
			uint32_t w = h.uart_pop4();
			if (w == 0)
				break;
			if (!unpack_pop4(w, drained)) {
				std::snprintf(buf, sizeof(buf), "4a n=%u ZERO_GAP", n);
				snap.lines.push_back(buf);
				break;
			}
		}
		uint64_t hash = fnv1a_bytes(drained);
		uint8_t first_b = drained.empty() ? 0 : drained.front();
		uint8_t last_b  = drained.empty() ? 0 : drained.back();
		std::snprintf(buf, sizeof(buf),
		              "4a n=%u ovf=%d stat=%u drained=%zu first=0x%02x last=0x%02x hash=%016llx",
		              n, ovf, st, drained.size(), first_b, last_b,
		              static_cast<unsigned long long>(hash));
		snap.lines.push_back(buf);
	}

	/* 4b. Exact overflow assertion threshold (feed k=2046..2051 back-to-back) */
	for (uint32_t k = 2046; k <= 2051; k++) {
		h.reset(5000, 20000);
		std::vector<uint8_t> data(k);
		for (uint32_t i = 0; i < k; i++)
			data[i] = distinct_byte(i);
		h.push_uart_bytes_now(data);
		h.wait_clk_cycles(4);
		uint8_t fl = 0;
		uint32_t st = h.uart_stat(&fl);
		int ovf = (fl & FLAG_UART_OVF) ? 1 : 0;
		std::snprintf(buf, sizeof(buf), "4b k=%u ovf=%d stat=%u", k, ovf, st);
		snap.lines.push_back(buf);
	}

	/* 4c. Simultaneous read+write when full (sweep arr=0..20 around UART_POP4) */
	for (int arr = 0; arr <= 20; arr++) {
		h.reset(5000, 20000);
		std::vector<uint8_t> fill(2048);
		for (uint32_t i = 0; i < 2048; i++)
			fill[i] = distinct_byte(i);
		h.push_uart_bytes_now(fill);
		h.wait_clk_cycles(4);

		uint8_t fl = 0;
		uint32_t w0 = h.uart_pop4(&fl, nullptr, arr, 0xFEu);
		while (!h.sched.empty())
			h.step_clk_posedge();
		h.wait_clk_cycles(4);

		uint8_t fl_st = 0;
		uint32_t st = h.uart_stat(&fl_st);
		int ovf = (fl_st & FLAG_UART_OVF) ? 1 : 0;

		std::vector<uint8_t> drained;
		for (int iter = 0; iter < 600; iter++) {
			uint32_t w = h.uart_pop4();
			if (w == 0)
				break;
			unpack_pop4(w, drained);
		}
		uint64_t hash = fnv1a_bytes(drained);
		std::snprintf(buf, sizeof(buf),
		              "4c arr=%d ovf=%d w0=0x%08x stat=%u rem=%zu hash=%016llx",
		              arr, ovf, w0, st, drained.size(),
		              static_cast<unsigned long long>(hash));
		snap.lines.push_back(buf);
	}

	return snap;
}

static int run_test4_overflow(const std::string &dump_path, const std::string &check_path) {
	OvfSnapshot snap = collect_test4_overflow();
	int errors = 0;

	/* Basic sanity checks on 4a/4b regardless of reference file */
	if (snap.lines.size() < 9) {
		std::printf("FAIL [T4]: incomplete snapshot\n");
		return 1;
	}
	/* Check 4a: n=2048 -> ovf=0, stat=2048; n=2049 -> ovf=1, stat=2048; n=2100 -> ovf=1, stat=2048 */
	if (snap.lines[0].find("ovf=0 stat=2048 drained=2048") == std::string::npos) {
		std::printf("FAIL [T4a 2048]: %s\n", snap.lines[0].c_str());
		errors++;
	}
	if (snap.lines[1].find("ovf=1 stat=2048 drained=2048") == std::string::npos) {
		std::printf("FAIL [T4a 2049]: %s\n", snap.lines[1].c_str());
		errors++;
	}
	if (snap.lines[2].find("ovf=1 stat=2048 drained=2048") == std::string::npos) {
		std::printf("FAIL [T4a 2100]: %s\n", snap.lines[2].c_str());
		errors++;
	}

	if (!dump_path.empty()) {
		std::ofstream ofs(dump_path);
		for (const auto &l : snap.lines)
			ofs << l << "\n";
	}

	if (!check_path.empty()) {
		std::ifstream ifs(check_path);
		if (!ifs.is_open()) {
			std::printf("FAIL [T4]: cannot open reference file %s\n", check_path.c_str());
			return 1;
		}
		std::vector<std::string> ref;
		std::string line;
		while (std::getline(ifs, line)) {
			if (!line.empty())
				ref.push_back(line);
		}
		if (ref.size() != snap.lines.size()) {
			std::printf("FAIL [T4 parity]: line count mismatch (%zu vs ref %zu)\n",
			            snap.lines.size(), ref.size());
			errors++;
		} else {
			for (size_t i = 0; i < ref.size(); i++) {
				if (snap.lines[i] != ref[i]) {
					std::printf("FAIL [T4 parity line %zu]:\n  got: %s\n  ref: %s\n",
					            i, snap.lines[i].c_str(), ref[i].c_str());
					errors++;
				}
			}
		}
	}

	std::printf("Test 4 (Overflow parity 2048/2049/2100 + threshold + full rw race, %zu checks): %d errors\n",
	            snap.lines.size(), errors);
	return errors;
}

/* =========================================================================
 * Test 5: SET_CTRL FIFO Clear Race
 * ========================================================================= */
static int run_test5_clear_race() {
	int errors = 0;
	Harness h;

	/*
	 * 5a. Pre-fill m=1..5 pre-clear bytes (0x10..0x1F), issue SET_CTRL(clear)
	 *     while sweeping arrival of a post-clear byte (0xE5) across arr=0..40,
	 *     then immediately UART_POP4 drain. No pre-clear byte may ever leak.
	 */
	for (int m = 1; m <= 5; m++) {
		for (int arr = 0; arr <= 40; arr++) {
			h.reset(5000, 20000);
			std::vector<uint8_t> pre;
			for (int i = 0; i < m; i++)
				pre.push_back(static_cast<uint8_t>(0x11 + i));
			h.push_uart_bytes_now(pre);
			h.wait_clk_cycles(3);

			uint8_t post_byte = 0xE5;
			h.set_ctrl(CTRL_CLR_UART, nullptr, arr, post_byte);

			while (!h.sched.empty())
				h.step_clk_posedge();
			h.wait_clk_cycles(4);

			std::vector<uint8_t> got;
			for (int iter = 0; iter < 8; iter++) {
				uint32_t w = h.uart_pop4();
				if (w == 0)
					break;
				if (!unpack_pop4(w, got)) {
					std::printf("FAIL [T5a m=%d arr=%d]: zero-gap word=0x%08x\n", m, arr, w);
					errors++;
				}
			}

			/* Allowed results: empty OR [post_byte] */
			bool valid = got.empty() || (got.size() == 1 && got[0] == post_byte);
			if (!valid) {
				std::printf("FAIL [T5a m=%d arr=%d]: leaked/unexpected bytes (count=%zu first=0x%02x)\n",
				            m, arr, got.size(), got.empty() ? 0 : got[0]);
				errors++;
			}
		}
	}

	/*
	 * 5b. Fast-TCK post-clear uart_nonempty check:
	 *     Pre-fill 3 bytes, issue SET_CTRL(clear) with no further UART writes,
	 *     and poll CAPTURE-DR on fast TCK. As soon as FLAG_BUSY drops to 0,
	 *     FLAG_UART_NE must already be 0 (no 1-cycle ghost non-empty window).
	 */
	for (int m = 1; m <= 4; m++) {
		h.reset(15000, 2000); /* fast TCK (250 MHz) vs slower clk (33 MHz) */
		std::vector<uint8_t> pre;
		for (int i = 0; i < m; i++)
			pre.push_back(static_cast<uint8_t>(0xA1 + i));
		h.push_uart_bytes_now(pre);
		h.wait_clk_cycles(3);

		/* Verify FIFO reports non-empty before clear */
		uint32_t dummy = 0;
		uint8_t fl_pre = 0;
		h.jtag_xfer_raw(CMD_GET_DATA, 0, fl_pre, dummy);
		if ((fl_pre & FLAG_UART_NE) == 0) {
			std::printf("FAIL [T5b m=%d]: expected FLAG_UART_NE=1 before clear\n", m);
			errors++;
		}

		/* Issue SET_CTRL(clear) */
		uint8_t fl0 = 0;
		h.jtag_xfer_raw(CMD_SET_CTRL, CTRL_CLR_UART, fl0, dummy);

		/*
		 * Poll CAPTURE-DR directly with minimal 1-bit shift / capture loops?
		 * A 1-cycle CAPTURE-DR + 7-bit Shift-DR reads flags[7:0] in 8 TCK cycles
		 * (~32 ns, ~1 clk cycle). Poll full 8-bit prefix on CAPTURE-DR without
		 * Update-DR so we observe the exact cycle FLAG_BUSY drops!
		 */
		bool saw_done = false;
		for (int poll = 0; poll < 100; poll++) {
			while (h.dut->tck != 0) {
				bool cp = false, tp = false;
				h.step_event(cp, tp);
			}
			h.dut->sel     = 1;
			h.dut->capture = 1;
			h.dut->shift   = 0;
			h.dut->update  = 0;
			h.dut->tdi     = 0;
			h.dut->eval();
			h.step_tck_posedge();

			uint8_t fl = 0;
			for (int b = 0; b < 8; b++) {
				while (h.dut->tck != 0) {
					bool cp = false, tp = false;
					h.step_event(cp, tp);
				}
				fl |= static_cast<uint8_t>((h.dut->tdo & 1u) << b);
				h.dut->capture = 0;
				h.dut->shift   = 1;
				h.dut->eval();
				h.step_tck_posedge();
			}
			while (h.dut->tck != 0) {
				bool cp = false, tp = false;
				h.step_event(cp, tp);
			}
			h.dut->sel   = 0;
			h.dut->shift = 0;
			h.dut->eval();

			if ((fl & FLAG_BUSY) == 0) {
				saw_done = true;
				if (fl & FLAG_UART_NE) {
					std::printf("FAIL [T5b m=%d poll=%d]: ghost FLAG_UART_NE=1 after SET_CTRL(clear) completed (fl=0x%02x)\n",
					            m, poll, fl);
					errors++;
				}
				break;
			}
		}
		if (!saw_done) {
			std::printf("FAIL [T5b m=%d]: SET_CTRL(clear) never finished\n", m);
			errors++;
		}
	}

	std::printf("Test 5 (SET_CTRL FIFO clear race + fast-TCK ghost check): %d errors\n", errors);
	return errors;
}

} /* namespace */

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);

	bool expect_repro_fail = false;
	std::string dump_ovf_path;
	std::string check_ovf_path;

	for (int i = 1; i < argc; i++) {
		if (std::strcmp(argv[i], "--expect-repro-fail") == 0) {
			expect_repro_fail = true;
		} else if (std::strcmp(argv[i], "--dump-ovf") == 0 && i + 1 < argc) {
			dump_ovf_path = argv[++i];
		} else if (std::strcmp(argv[i], "--check-ovf") == 0 && i + 1 < argc) {
			check_ovf_path = argv[++i];
		}
	}

	if (expect_repro_fail) {
		int t1 = run_test1_repro(true);
		int t4 = run_test4_overflow(dump_ovf_path, "");
		if (t1 <= 0) {
			std::printf("FAIL: expected pre-fix RTL to have >0 failing points in Test 1, got %d\n", t1);
			return 1;
		}
		if (t4 != 0) {
			std::printf("FAIL: pre-fix RTL Test 4 baseline failed (%d errors)\n", t4);
			return 1;
		}
		std::printf("PASS (pre-fix baseline verified: Test 1 has %d failing points)\n", t1);
		return 0;
	}

	int e1 = run_test1_repro(true);
	int e2 = run_test2_wrap();
	int e3 = run_test3_stream();
	int e4 = run_test4_overflow(dump_ovf_path, check_ovf_path);
	int e5 = run_test5_clear_race();

	int total = e1 + e2 + e3 + e4 + e5;
	if (total != 0) {
		std::printf("FAIL tb_mp_jtag_uart_fifo: %d total errors (T1=%d T2=%d T3=%d T4=%d T5=%d)\n",
		            total, e1, e2, e3, e4, e5);
		return 1;
	}
	std::printf("PASS tb_mp_jtag_uart_fifo: all 5 suites passed (0 errors)\n");
	return 0;
}
