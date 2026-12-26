/*
 * Moonphaser SoC v1 — DDR Uncached Alias Verilator Harness
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <sys/mman.h>

#include "Vmp_ddr_alias_sim_top.h"
#include "verilated.h"

static const uint64_t DDR_SIZE = 1ULL << 30; /* 1 GiB */
static const uint64_t DDR_PHYS_BASE = 0x0000000080000000ULL;

static const uint32_t OFF_T5_H0  = 0x00200000U;
static const uint32_t OFF_T5_H1  = 0x00300000U;
static const uint32_t T5_H0_SIZE = 4096U;
static const uint32_t T5_H1_SIZE = 16384U;

/* Mailbox command codes */
enum {
	CMD_FILL_LINE_PAT  = 1,
	CMD_CHECK_LINE_MOD = 2,
	CMD_SET_VAL_HI     = 3,
	CMD_WRITE_DDR_U64  = 4,
	CMD_S0_READ_U64    = 5,
	CMD_S2_READ_U64    = 6,
	CMD_S0_WRITE_LINE  = 7,
	CMD_S2_WRITE_U64   = 8,
	CMD_T5_START_SEED  = 9,
	CMD_T5_VERIFY_SEED = 10,
	CMD_T5_STOP_STALLS = 11,
	CMD_READ_DDR_U64   = 12,
	CMD_S0_READ_WIN    = 13,
	CMD_S0_WRITE_WIN   = 14,
	CMD_S2_READ_WIN    = 15,
	CMD_S2_WRITE_WIN   = 16,
	CMD_SET_DDR_SLVERR = 17
};

static uint64_t xorshift64(uint64_t *s) {
	uint64_t x = *s;
	x ^= x << 13;
	x ^= x >> 7;
	x ^= x << 17;
	*s = x;
	return x;
}

static uint8_t *ddr_mem = nullptr;

struct DdrSlave {
	bool     random_stalls = false;
	bool     slverr_en = false;
	uint32_t slverr_off = 0;
	uint64_t rng = 0x123456789ABCDEF0ULL;

	/* Write channel */
	int      wstate = 0; /* 0=IDLE, 1=W, 2=BWAIT, 3=B */
	uint32_t waddr = 0;
	uint8_t  wid = 0;
	uint8_t  wlen = 0;
	uint8_t  wbeat = 0;
	int      bwait = 0;
	bool     awready = true;
	bool     wready = false;
	bool     bvalid = false;
	uint8_t  bresp = 0;

	/* Read channel */
	int      rstate = 0; /* 0=IDLE, 1=R */
	uint32_t raddr = 0;
	uint8_t  rid = 0;
	uint8_t  rlen = 0;
	uint8_t  rbeat = 0;
	int      rwait = 0;
	bool     arready = true;
	bool     rvalid = false;
	bool     rlast = false;
	uint8_t  rresp = 0;
	uint32_t rdata[8] = {0};

	bool     activity = false;

	int rand_delay(int max_d) {
		if (!random_stalls) return 0;
		return (int)(xorshift64(&rng) % (uint64_t)(max_d + 1));
	}
	bool rand_ready() {
		if (!random_stalls) return true;
		return (xorshift64(&rng) & 3ULL) != 0ULL; /* 75% ready */
	}

	void step_before_posedge(Vmp_ddr_alias_sim_top *u) {
		activity = false;

		bool aw_hs = u->ddr_awvalid && awready;
		bool w_hs  = u->ddr_wvalid  && wready;
		bool b_hs  = bvalid && u->ddr_bready;
		bool ar_hs = u->ddr_arvalid && arready;
		bool r_hs  = rvalid && u->ddr_rready;

		if (aw_hs || w_hs || b_hs || ar_hs || r_hs) activity = true;

		/* Write path */
		if (wstate == 0) {
			if (aw_hs) {
				waddr = (uint32_t)(u->ddr_awaddr & 0x3FFFFFFFULL);
				wid   = u->ddr_awid;
				wlen  = u->ddr_awlen;
				wbeat = 0;
				wstate = 1;
				awready = false;
				wready  = rand_ready();
			} else {
				awready = rand_ready();
			}
		} else if (wstate == 1) {
			if (w_hs) {
				uint32_t beat_addr = (waddr & ~31U) + 32U * (uint32_t)wbeat;
				uint32_t strb = u->ddr_wstrb;
				for (int b = 0; b < 32; b++) {
					if ((strb >> b) & 1U) {
						uint32_t word = u->ddr_wdata[b / 4];
						uint8_t  byte = (uint8_t)((word >> (8 * (b % 4))) & 0xFFU);
						ddr_mem[(beat_addr + (uint32_t)b) & (DDR_SIZE - 1U)] = byte;
					}
				}
				wbeat++;
				if (u->ddr_wlast) {
					wready = false;
					bwait  = rand_delay(5);
					bresp  = (slverr_en && ((waddr & ~31U) == (slverr_off & ~31U))) ? 2 : 0;
					if (bwait == 0) {
						bvalid = true;
						wstate = 3;
					} else {
						wstate = 2;
					}
				} else {
					wready = rand_ready();
				}
			} else {
				wready = rand_ready();
			}
		} else if (wstate == 2) {
			if (bwait > 0) bwait--;
			if (bwait == 0) {
				bvalid = true;
				wstate = 3;
			}
		} else if (wstate == 3) {
			if (b_hs) {
				bvalid  = false;
				wstate  = 0;
				awready = rand_ready();
			}
		}

		/* Read path */
		if (rstate == 0) {
			if (ar_hs) {
				raddr = (uint32_t)(u->ddr_araddr & 0x3FFFFFFFULL);
				rid   = u->ddr_arid;
				rlen  = u->ddr_arlen;
				rbeat = 0;
				rwait = rand_delay(5);
				arready = false;
				rstate = 1;
			} else {
				arready = rand_ready();
			}
		} else if (rstate == 1) {
			if (r_hs) {
				rvalid = false;
				rlast  = false;
				if (rbeat > rlen) {
					rstate  = 0;
					arready = rand_ready();
				} else {
					rwait = rand_delay(3);
				}
			}
			if (rstate == 1 && !rvalid) {
				if (rwait > 0) {
					rwait--;
				} else {
					uint32_t beat_addr = (raddr & ~31U) + 32U * (uint32_t)rbeat;
					for (int w = 0; w < 8; w++) {
						uint32_t v = 0;
						for (int b = 0; b < 4; b++) {
							uint32_t a = (beat_addr + (uint32_t)(4 * w + b)) & (DDR_SIZE - 1U);
							v |= (uint32_t)ddr_mem[a] << (8 * b);
						}
						rdata[w] = v;
					}
					rresp  = (slverr_en && ((raddr & ~31U) == (slverr_off & ~31U))) ? 2 : 0;
					rvalid = true;
					rlast  = (rbeat == rlen);
					rbeat++;
				}
			}
		}
	}

	void drive(Vmp_ddr_alias_sim_top *u) {
		u->ddr_awready = awready;
		u->ddr_wready  = wready;
		u->ddr_bid     = wid;
		u->ddr_bresp   = bresp;
		u->ddr_bvalid  = bvalid;
		u->ddr_arready = arready;
		u->ddr_rid     = rid;
		u->ddr_rresp   = rresp;
		u->ddr_rlast   = rlast;
		u->ddr_rvalid  = rvalid;
		for (int w = 0; w < 8; w++) u->ddr_rdata[w] = rdata[w];
	}
};

/* Active S0 / S2 transaction state machine driven by mailbox commands */
struct MasterEngine {
	/* 0=idle, 1=S0_RD_AR, 2=S0_RD_R, 3=S0_WR_AW, 4=S0_WR_W, 5=S0_WR_B,
	 * 6=S2_RD_AR, 7=S2_RD_R, 8=S2_WR_AW, 9=S2_WR_W, 10=S2_WR_B */
	int      state = 0;
	uint64_t addr = 0;
	uint32_t word_idx = 0;
	uint64_t wval = 0;
	uint64_t rval = 0;
	uint8_t  resp = 0;
	bool     done = false;

	void start_s0_read(uint64_t a, uint32_t widx) {
		state = 1; addr = a; word_idx = widx; done = false; resp = 0; rval = 0;
	}
	void start_s0_write(uint64_t a, uint64_t v) {
		state = 3; addr = a; wval = v; done = false; resp = 0;
	}
	void start_s2_read(uint64_t a) {
		state = 6; addr = a; done = false; resp = 0; rval = 0;
	}
	void start_s2_write(uint64_t a, uint64_t v) {
		state = 8; addr = a; wval = v; done = false; resp = 0;
	}

	void drive(Vmp_ddr_alias_sim_top *u) {
		/* Defaults */
		u->s0_awid = 0; u->s0_awaddr = addr; u->s0_awlen = 0; u->s0_awsize = 6;
		u->s0_awburst = 1; u->s0_awcache = 0; u->s0_awprot = 0;
		u->s0_awvalid = (state == 3);
		for (int i = 0; i < 16; i += 2) {
			u->s0_wdata[i]     = (uint32_t)(wval & 0xFFFFFFFFULL);
			u->s0_wdata[i + 1] = (uint32_t)(wval >> 32);
		}
		u->s0_wstrb = 0xFFFFFFFFFFFFFFFFULL;
		u->s0_wlast = 1;
		u->s0_wvalid = (state == 4);
		u->s0_bready = (state == 5);
		u->s0_arid = 0; u->s0_araddr = addr; u->s0_arlen = 0; u->s0_arsize = 6;
		u->s0_arburst = 1; u->s0_arcache = 0; u->s0_arprot = 0;
		u->s0_arvalid = (state == 1);
		u->s0_rready  = (state == 2);

		u->s2_awid = 0; u->s2_awaddr = addr; u->s2_awlen = 0; u->s2_awsize = 3;
		u->s2_awburst = 1; u->s2_awcache = 0; u->s2_awprot = 0;
		u->s2_awvalid = (state == 8);
		u->s2_wdata   = wval;
		u->s2_wstrb   = 0xFF;
		u->s2_wlast   = 1;
		u->s2_wvalid  = (state == 9);
		u->s2_bready  = (state == 10);
		u->s2_arid = 0; u->s2_araddr = addr; u->s2_arlen = 0; u->s2_arsize = 3;
		u->s2_arburst = 1; u->s2_arcache = 0; u->s2_arprot = 0;
		u->s2_arvalid = (state == 6);
		u->s2_rready  = (state == 7);
	}

	void step_before_posedge(Vmp_ddr_alias_sim_top *u) {
		switch (state) {
			case 1: if (u->s0_arready) state = 2; break;
			case 2:
				if (u->s0_rvalid) {
					uint32_t lo = u->s0_rdata[word_idx * 2];
					uint32_t hi = u->s0_rdata[word_idx * 2 + 1];
					rval = ((uint64_t)hi << 32) | (uint64_t)lo;
					resp = u->s0_rresp;
					state = 0; done = true;
				}
				break;
			case 3: if (u->s0_awready) state = 4; break;
			case 4: if (u->s0_wready)  state = 5; break;
			case 5:
				if (u->s0_bvalid) {
					resp = u->s0_bresp;
					state = 0; done = true;
				}
				break;
			case 6: if (u->s2_arready) state = 7; break;
			case 7:
				if (u->s2_rvalid) {
					rval = u->s2_rdata;
					resp = u->s2_rresp;
					state = 0; done = true;
				}
				break;
			case 8: if (u->s2_awready) state = 9; break;
			case 9: if (u->s2_wready)  state = 10; break;
			case 10:
				if (u->s2_bvalid) {
					resp = u->s2_bresp;
					state = 0; done = true;
				}
				break;
			default: break;
		}
	}
};

static uint8_t pat_line[64];

static bool verify_t5_seed(uint32_t seed, uint32_t iters) {
	/* Replay Hart 0 */
	std::vector<uint8_t> g0(T5_H0_SIZE, 0);
	uint64_t rng0 = 0x9E3779B97F4A7C15ULL ^ ((uint64_t)seed * 0xBF58476D1CE4E5B9ULL);
	for (uint32_t i = 0; i < iters; i++) {
		uint64_t r = xorshift64(&rng0);
		uint32_t sz = 1U << (uint32_t)(r & 3U);
		uint32_t off = (uint32_t)((r >> 2) & (T5_H0_SIZE - 1U)) & ~(sz - 1U);
		uint32_t is_wr = (uint32_t)((r >> 16) & 1U);
		if (is_wr) {
			uint64_t val = xorshift64(&rng0);
			for (uint32_t b = 0; b < sz; b++) g0[off + b] = (uint8_t)((val >> (8 * b)) & 0xFFU);
		}
	}
	for (uint32_t i = 0; i < T5_H0_SIZE; i++) {
		if (ddr_mem[OFF_T5_H0 + i] != g0[i]) {
			fprintf(stderr, "FAIL T5 seed=%u Hart0 DDR mismatch at off=0x%x: got=0x%02x exp=0x%02x\n",
			        seed, i, ddr_mem[OFF_T5_H0 + i], g0[i]);
			return false;
		}
	}

	/* Replay Hart 1 */
	std::vector<uint8_t> g1(T5_H1_SIZE, 0);
	uint64_t rng1 = 0xD1B54A32D192ED03ULL ^ ((uint64_t)seed * 0x94D049BB133111EBULL);
	for (uint32_t i = 0; i < iters; i++) {
		uint64_t r = xorshift64(&rng1);
		if ((r & 3U) == 0U) {
			uint32_t op = (uint32_t)((r >> 2) & 3U);
			if (op == 1 || op == 2) (void)xorshift64(&rng1);
		} else {
			uint32_t sz = 1U << (uint32_t)((r >> 2) & 3U);
			uint32_t off = (uint32_t)((r >> 4) & (T5_H1_SIZE - 1U)) & ~(sz - 1U);
			uint32_t is_wr = (uint32_t)((r >> 20) & 1U);
			if (is_wr) {
				uint64_t val = xorshift64(&rng1);
				for (uint32_t b = 0; b < sz; b++) g1[off + b] = (uint8_t)((val >> (8 * b)) & 0xFFU);
			}
		}
	}
	for (uint32_t i = 0; i < T5_H1_SIZE; i++) {
		if (ddr_mem[OFF_T5_H1 + i] != g1[i]) {
			fprintf(stderr, "FAIL T5 seed=%u Hart1 DDR mismatch at off=0x%x: got=0x%02x exp=0x%02x\n",
			        seed, i, ddr_mem[OFF_T5_H1 + i], g1[i]);
			return false;
		}
	}
	return true;
}

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);

	std::string bin_path;
	uint64_t win_base  = 0x1080000000ULL;
	uint32_t test_mask = 0x3EU; /* bits 1..5 */
	uint32_t num_seeds = 10;
	uint32_t iters     = 6000; /* 10 * 2 * 6000 = 120,000 accesses */
	uint64_t max_cycles = 50000000ULL;
	uint64_t wd_limit   = 500000ULL;

	for (int i = 1; i < argc; i++) {
		if (!strncmp(argv[i], "+bin=", 5)) bin_path = argv[i] + 5;
		else if (!strncmp(argv[i], "+win_base=", 10)) win_base = strtoull(argv[i] + 10, nullptr, 0);
		else if (!strncmp(argv[i], "+mask=", 6)) test_mask = (uint32_t)strtoul(argv[i] + 6, nullptr, 0);
		else if (!strncmp(argv[i], "+seeds=", 7)) num_seeds = (uint32_t)strtoul(argv[i] + 7, nullptr, 0);
		else if (!strncmp(argv[i], "+iters=", 7)) iters = (uint32_t)strtoul(argv[i] + 7, nullptr, 0);
		else if (!strncmp(argv[i], "+max=", 5)) max_cycles = strtoull(argv[i] + 5, nullptr, 0);
	}

	if (bin_path.empty()) {
		fprintf(stderr, "ERROR: +bin=<path> required\n");
		return 2;
	}

	ddr_mem = (uint8_t *)mmap(nullptr, DDR_SIZE, PROT_READ | PROT_WRITE,
	                          MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	if (ddr_mem == MAP_FAILED) {
		perror("mmap");
		return 2;
	}

	FILE *f = fopen(bin_path.c_str(), "rb");
	if (!f) {
		fprintf(stderr, "ERROR: cannot open %s\n", bin_path.c_str());
		return 2;
	}
	size_t nread = fread(ddr_mem, 1, 1U << 20, f);
	fclose(f);
	if (nread == 0) {
		fprintf(stderr, "ERROR: empty binary %s\n", bin_path.c_str());
		return 2;
	}

	Vmp_ddr_alias_sim_top *u = new Vmp_ddr_alias_sim_top;
	DdrSlave ddr;
	MasterEngine me;

	/* Mailbox registers */
	uint32_t cmd_arg0 = 0, cmd_arg1 = 0, cmd_arg2 = 0;
	uint32_t cmd_req = 0, cmd_res0 = 0, cmd_res1 = 0, cmd_status = 0;
	uint32_t val_hi_latch = 0;
	uint32_t cur_seed = 0;
	uint32_t hart1_go = 0, hart1_done = 0;
	uint32_t passed_mask = 0;
	bool     test_done = false;
	bool     test_failed = false;
	uint32_t fail_word = 0;

	/* AXI4-Lite mailbox slave state */
	bool mb_aw_held = false, mb_w_held = false;
	uint32_t mb_awaddr_q = 0, mb_wdata_q = 0;
	bool mb_bvalid = false, mb_rvalid = false;
	uint32_t mb_rdata = 0;

	/* Reset */
	u->clk = 0; u->rst_n = 0;
	ddr.drive(u);
	me.drive(u);
	u->mb_awready = 0; u->mb_wready = 0; u->mb_bresp = 0; u->mb_bvalid = 0;
	u->mb_arready = 0; u->mb_rdata = 0; u->mb_rresp = 0; u->mb_rvalid = 0;
	for (int i = 0; i < 10; i++) {
		u->clk = 1; u->eval();
		u->clk = 0; u->eval();
	}
	u->rst_n = 1;

	uint64_t cycles = 0;
	uint64_t idle_cycles = 0;

	printf("INFO: mp_ddr_alias win_base=0x%lx mask=0x%x seeds=%u iters=%u\n",
	       (unsigned long)win_base, test_mask, num_seeds, iters);

	while (!test_done && !test_failed && cycles < max_cycles) {
		/* Drive combinational inputs before posedge */
		ddr.drive(u);
		me.drive(u);
		u->mb_awready = (!mb_aw_held && !mb_bvalid);
		u->mb_wready  = (!mb_w_held  && !mb_bvalid);
		u->mb_bresp   = 0;
		u->mb_bvalid  = mb_bvalid;
		u->mb_arready = !mb_rvalid;
		u->mb_rdata   = mb_rdata;
		u->mb_rresp   = 0;
		u->mb_rvalid  = mb_rvalid;
		u->eval();

		/* Sample before posedge */
		bool mb_act = false;
		bool mb_aw_hs = u->mb_awvalid && u->mb_awready;
		bool mb_w_hs  = u->mb_wvalid  && u->mb_wready;
		bool mb_b_hs  = mb_bvalid     && u->mb_bready;
		bool mb_ar_hs = u->mb_arvalid && u->mb_arready;
		bool mb_r_hs  = mb_rvalid     && u->mb_rready;

		if (mb_aw_hs || mb_w_hs || mb_b_hs || mb_ar_hs || mb_r_hs) mb_act = true;

		if (mb_aw_hs) { mb_aw_held = true; mb_awaddr_q = u->mb_awaddr; }
		if (mb_w_hs)  { mb_w_held  = true; mb_wdata_q  = u->mb_wdata;  }
		if (mb_b_hs)  { mb_bvalid  = false; }
		if (mb_aw_held && mb_w_held && !mb_bvalid) {
			mb_aw_held = false;
			mb_w_held  = false;
			mb_bvalid  = true;
			uint32_t woff = mb_awaddr_q & 0xFFU;
			uint32_t wv   = mb_wdata_q;
			switch (woff) {
				case 0x14: cmd_arg0 = wv; break;
				case 0x18: cmd_arg1 = wv; break;
				case 0x1C: cmd_arg2 = wv; break;
				case 0x20:
					cmd_req = wv;
					cmd_status = 0;
					if (wv == CMD_FILL_LINE_PAT) {
						for (uint32_t i = 0; i < 64; i++) {
							pat_line[i] = (uint8_t)((cmd_arg1 + i * 7U) & 0xFFU);
							ddr_mem[(cmd_arg0 + i) & (DDR_SIZE - 1U)] = pat_line[i];
						}
						cmd_req = 0;
					} else if (wv == CMD_SET_VAL_HI) {
						val_hi_latch = cmd_arg0;
						cmd_req = 0;
					} else if (wv == CMD_CHECK_LINE_MOD) {
						uint32_t sz  = cmd_arg1 >> 16;
						uint32_t off = cmd_arg1 & 0xFFFFU;
						uint64_t val = ((uint64_t)val_hi_latch << 32) | (uint64_t)cmd_arg2;
						uint32_t err = 0;
						for (uint32_t i = 0; i < 64; i++) {
							uint8_t got = ddr_mem[(cmd_arg0 + i) & (DDR_SIZE - 1U)];
							uint8_t exp = (i >= off && i < off + sz)
								? (uint8_t)((val >> (8 * (i - off))) & 0xFFU)
								: pat_line[i];
							if (got != exp) {
								fprintf(stderr, "FAIL T1 DDR byte mismatch: size=%u off=%u byte=%u got=0x%02x exp=0x%02x\n",
								        sz, off, i, got, exp);
								err = 1;
								break;
							}
						}
						cmd_status = err;
						cmd_req = 0;
					} else if (wv == CMD_WRITE_DDR_U64) {
						uint64_t v = ((uint64_t)cmd_arg2 << 32) | (uint64_t)cmd_arg1;
						for (uint32_t b = 0; b < 8; b++) {
							ddr_mem[(cmd_arg0 + b) & (DDR_SIZE - 1U)] = (uint8_t)((v >> (8 * b)) & 0xFFU);
						}
						cmd_req = 0;
					} else if (wv == CMD_S0_READ_U64) {
						me.start_s0_read(DDR_PHYS_BASE + cmd_arg0, cmd_arg1);
					} else if (wv == CMD_S2_READ_U64) {
						me.start_s2_read(DDR_PHYS_BASE + cmd_arg0);
					} else if (wv == CMD_S0_WRITE_LINE) {
						uint64_t v = ((uint64_t)cmd_arg2 << 32) | (uint64_t)cmd_arg1;
						me.start_s0_write(DDR_PHYS_BASE + cmd_arg0, v);
					} else if (wv == CMD_S2_WRITE_U64) {
						uint64_t v = ((uint64_t)cmd_arg2 << 32) | (uint64_t)cmd_arg1;
						me.start_s2_write(DDR_PHYS_BASE + cmd_arg0, v);
					} else if (wv == CMD_T5_START_SEED) {
						cur_seed = cmd_arg0;
						memset(&ddr_mem[OFF_T5_H0], 0, T5_H0_SIZE);
						memset(&ddr_mem[OFF_T5_H1], 0, T5_H1_SIZE);
						ddr.random_stalls = true;
						ddr.rng = 0x55AA55AA12345678ULL ^ ((uint64_t)cur_seed * 0x9E3779B97F4A7C15ULL);
						cmd_req = 0;
					} else if (wv == CMD_T5_VERIFY_SEED) {
						if (!verify_t5_seed(cmd_arg0, iters)) cmd_status = 1;
						else printf("PASS T5 seed=%u (%u accesses)\n", cmd_arg0, iters * 2U);
						cmd_req = 0;
					} else if (wv == CMD_T5_STOP_STALLS) {
						ddr.random_stalls = false;
						cmd_req = 0;
					} else if (wv == CMD_READ_DDR_U64) {
						uint64_t v = 0;
						for (uint32_t b = 0; b < 8; b++) {
							v |= (uint64_t)ddr_mem[(cmd_arg0 + b) & (DDR_SIZE - 1U)] << (8 * b);
						}
						cmd_res0 = (uint32_t)(v & 0xFFFFFFFFULL);
						cmd_res1 = (uint32_t)(v >> 32);
						cmd_req = 0;
					} else if (wv == CMD_S0_READ_WIN) {
						me.start_s0_read(win_base + cmd_arg0, 0);
					} else if (wv == CMD_S0_WRITE_WIN) {
						uint64_t v = ((uint64_t)cmd_arg2 << 32) | (uint64_t)cmd_arg1;
						me.start_s0_write(win_base + cmd_arg0, v);
					} else if (wv == CMD_S2_READ_WIN) {
						me.start_s2_read(win_base + cmd_arg0);
					} else if (wv == CMD_S2_WRITE_WIN) {
						uint64_t v = ((uint64_t)cmd_arg2 << 32) | (uint64_t)cmd_arg1;
						me.start_s2_write(win_base + cmd_arg0, v);
					} else if (wv == CMD_SET_DDR_SLVERR) {
						ddr.slverr_en  = (cmd_arg0 != 0);
						ddr.slverr_off = cmd_arg1;
						cmd_req = 0;
					}
					break;
				case 0x30:
					passed_mask |= (1U << wv);
					printf("PASS TEST %u (cycles=%lu)\n", wv, (unsigned long)cycles);
					break;
				case 0x34:
					test_failed = true;
					fail_word = wv;
					fprintf(stderr, "FAIL TEST %u code=0x%04x (cycles=%lu)\n",
					        wv >> 16, wv & 0xFFFFU, (unsigned long)cycles);
					break;
				case 0x38:
					test_done = true;
					break;
				case 0x3C: hart1_go = wv; break;
				case 0x40: hart1_done = wv; break;
				default: break;
			}
		}

		if (mb_r_hs) mb_rvalid = false;
		if (mb_ar_hs) {
			mb_rvalid = true;
			uint32_t roff = u->mb_araddr & 0xFFU;
			switch (roff) {
				case 0x00: mb_rdata = (uint32_t)(win_base & 0xFFFFFFFFULL); break;
				case 0x04: mb_rdata = (uint32_t)(win_base >> 32); break;
				case 0x08: mb_rdata = test_mask; break;
				case 0x0C: mb_rdata = cur_seed; break;
				case 0x10: mb_rdata = iters; break;
				case 0x14: mb_rdata = cmd_arg0; break;
				case 0x18: mb_rdata = cmd_arg1; break;
				case 0x1C: mb_rdata = cmd_arg2; break;
				case 0x20: mb_rdata = cmd_req; break;
				case 0x24: mb_rdata = cmd_res0; break;
				case 0x28: mb_rdata = cmd_res1; break;
				case 0x2C: mb_rdata = cmd_status; break;
				case 0x3C: mb_rdata = hart1_go; break;
				case 0x40: mb_rdata = hart1_done; break;
				case 0x44: mb_rdata = num_seeds; break;
				default:   mb_rdata = 0; break;
			}
		}

		ddr.step_before_posedge(u);
		me.step_before_posedge(u);
		if (me.done) {
			me.done = false;
			cmd_res0   = (uint32_t)(me.rval & 0xFFFFFFFFULL);
			cmd_res1   = (uint32_t)(me.rval >> 32);
			cmd_status = me.resp;
			cmd_req    = 0;
		}

		/* Rising & falling clock edge */
		u->clk = 1; u->eval();
		u->clk = 0; u->eval();
		cycles++;

		if (ddr.activity || mb_act) idle_cycles = 0;
		else idle_cycles++;

		if (idle_cycles >= wd_limit) {
			fprintf(stderr, "FAIL WATCHDOG: no bus activity for %lu cycles (total=%lu)\n",
			        (unsigned long)idle_cycles, (unsigned long)cycles);
			test_failed = true;
		}
	}

	u->final();
	delete u;
	munmap(ddr_mem, DDR_SIZE);

	if (test_failed) {
		fprintf(stderr, "OVERALL FAIL (fail_word=0x%08x, cycles=%lu)\n",
		        fail_word, (unsigned long)cycles);
		return 1;
	}
	if (!test_done) {
		fprintf(stderr, "FAIL TIMEOUT after %lu cycles\n", (unsigned long)cycles);
		return 3;
	}
	if ((passed_mask & test_mask) != test_mask) {
		fprintf(stderr, "FAIL INCOMPLETE: passed=0x%x expected=0x%x\n", passed_mask, test_mask);
		return 1;
	}
	printf("PASS ALL (mask=0x%x, cycles=%lu)\n", passed_mask, (unsigned long)cycles);
	return 0;
}
