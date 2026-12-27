/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Full-chip Verilator harness for CMD_LOAD_CONST, BLT, and draw ordering:
 *   Scene A:      4 consecutive small triangles with per-draw CMD_LOAD_CONST
 *   Scene B:      4 overlapping triangles with per-draw CMD_LOAD_CONST
 *   Scene C:      4 consecutive compute dispatches with CMD_LOAD_CONST
 *   Scene D:      BLT ordering (fill->draw, draw->BLT copy, BLT->textured draw, BLT+LOAD_CONST+draw)
 *   Scene E:      Single triangle, indexed draw, off-screen clipped triangle
 *   Mode 1:       32 frames (BLT clear -> LOAD_CONST -> draw -> BLT copy) queued without fence wait
 *   Mode 2:       32 frames with per-frame fence wait and full end-of-run snapshot check
 *   Mode 3:       32 frames with direct large-triangle draw -> BLT clear (no copy/barrier/fence)
 *
 * Monitors CP-visible busy (vf_busy_cp || rx_busy_cp || su_busy_cp) whenever
 * independent handshake counters show work in flight.
 *
 * Options:
 *   --slow        DDR4-class AXI latency (rd 24..36 cyc, wr B 16..24 cyc, 50% random ready/valid)
 *   --only=NAME   Run only a single section (A, B, C, D, E, batch32, perfrm32, direct32)
 */

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <vector>

#include "Vatg_top.h"
#include "Vatg_top___024root.h"
#include "verilated.h"
#include "ghci_regs.h"
#include "ghci_cmd.h"

struct Burst {
	uint64_t addr;
	uint8_t len;
	uint8_t beat;
	uint64_t ready_cyc;
};

static constexpr uint32_t MEM_BYTES = 1u << 20;
static constexpr int BEAT_BYTES = 64;
static constexpr int BEAT_WORDS = BEAT_BYTES / 4;
static constexpr uint64_t MAX_CYCLES = 80000000;

static constexpr uint32_t FB_BASE    = 0x00020000u;
static constexpr uint32_t FB_COPY    = 0x00028000u;
static constexpr uint32_t VB_BASE    = 0x00040000u;
static constexpr uint32_t VB2_BASE   = 0x00040100u;
static constexpr uint32_t IB_BASE    = 0x00041000u;
static constexpr uint32_t PSO_GFX    = 0x00042000u;
static constexpr uint32_t PSO_TEX    = 0x00042100u;
static constexpr uint32_t PSO_CS     = 0x00042200u;
static constexpr uint32_t RP_DESC    = 0x00042400u;
static constexpr uint32_t TEX_TBL    = 0x00042800u;
static constexpr uint32_t SAMP_TBL   = 0x00042900u;
static constexpr uint32_t VS_BASE    = 0x00044000u;
static constexpr uint32_t FS_BASE    = 0x00044400u;
static constexpr uint32_t CS_BASE    = 0x00044800u;
static constexpr uint32_t FS_TEX     = 0x00044C00u;
static constexpr uint32_t CS_OUT     = 0x00048000u;
static constexpr uint32_t ASYNC_SRC  = 0x00049000u;
static constexpr uint32_t ASYNC_DST  = 0x0004A000u;
static constexpr uint32_t TEX_DST    = 0x0004B000u;
static constexpr uint32_t FENCE_ADDR = 0x00050000u;
static constexpr uint32_t RING       = 0x00060000u;
static constexpr uint32_t RING_WORDS = 4096u;
static constexpr uint32_t SNAP_BASE  = 0x00080000u;

static constexpr int NFRAMES = 32;

static Vatg_top *top;
static std::vector<uint8_t> mem(MEM_BYTES);
static std::deque<Burst> ar_q, aw_q;
static std::deque<uint64_t> b_q;
static uint64_t cycles = 0;
static unsigned errors = 0;
static uint32_t wp = 0;
static uint32_t fence_seq = 0;
static bool slow_mem = false;
static const char *only_case = nullptr;
static uint32_t lfsr = 0x9E3779B9u;

/* Independent handshake-counted busy-gap monitor */
static int pend_draw = 0, pend_prim = 0, pend_vtx_w = 0, pend_frag_w = 0, pend_cs_w = 0;
static uint64_t busy_chk_cycs = 0, busy_gap_cnt = 0;
static uint64_t tot_draws = 0, tot_prims = 0, tot_vl = 0, tot_fl = 0, tot_cs = 0;
static uint64_t tot_ar = 0, tot_aw = 0;
static bool prev_vf_prim_v = false;

static bool run_sec(const char *name)
{
	return (only_case == nullptr) || (std::strcmp(only_case, name) == 0);
}

static uint32_t next_rnd()
{
	lfsr ^= lfsr << 13;
	lfsr ^= lfsr >> 17;
	lfsr ^= lfsr << 5;
	return lfsr;
}

static uint32_t peek32(uint32_t a)
{
	return mem[a] | (mem[a + 1] << 8) | (mem[a + 2] << 16) | ((uint32_t)mem[a + 3] << 24);
}

static void poke32(uint32_t a, uint32_t v)
{
	for (int i = 0; i < 4; i++)
		mem[a + i] = (uint8_t)(v >> (8 * i));
}

static void ring_word(uint32_t w)
{
	poke32(RING + ((wp & (RING_WORDS - 1u)) << 2), w);
	wp++;
}

/* Pad with 1-word NOPs so no packet crosses the end of the ring buffer. */
static void ring_push(uint32_t w)
{
	static uint32_t left = 0;

	if (left == 0) {
		left = (w >> 8) & 0xFFu;
		while (RING_WORDS - (wp & (RING_WORDS - 1u)) < left)
			ring_word(0x00000100u);
	}
	left--;
	ring_word(w);
}

static void tick()
{
	uint32_t r = slow_mem ? next_rnd() : 0xFFFFFFFFu;
	top->m_awready = slow_mem ? ((r & 1u) != 0u) : 1;
	top->m_arready = slow_mem ? (((r >> 1) & 1u) != 0u) : 1;
	top->m_wready  = !aw_q.empty() && (!slow_mem || (((r >> 2) & 1u) != 0u));
	bool b_mature  = !b_q.empty() && (cycles >= b_q.front());
	top->m_bvalid  = b_mature && (!slow_mem || (((r >> 3) & 1u) != 0u));
	top->m_bresp   = 0;
	bool r_mature  = !ar_q.empty() && (cycles >= ar_q.front().ready_cyc);
	top->m_rvalid  = r_mature && (!slow_mem || (((r >> 4) & 1u) != 0u));
	top->m_rresp   = 0;
	top->m_rlast   = 0;
	for (int k = 0; k < BEAT_WORDS; k++)
		top->m_rdata[k] = 0;
	if (r_mature) {
		const Burst &rb = ar_q.front();
		for (int k = 0; k < BEAT_WORDS; k++)
			top->m_rdata[k] = peek32((rb.addr + rb.beat * BEAT_BYTES + 4 * k) % MEM_BYTES);
		top->m_rlast = (rb.beat == rb.len);
	}
	top->clk = 0;
	top->eval();

	bool aw = top->m_awvalid && top->m_awready;
	bool ar = top->m_arvalid && top->m_arready;
	bool w  = top->m_wvalid  && top->m_wready;
	bool b  = top->m_bvalid  && top->m_bready;
	bool rd = top->m_rvalid  && top->m_rready;
	uint64_t r_lat = slow_mem ? (24u + ((r >> 8) % 13u)) : 0u;
	uint64_t w_lat = slow_mem ? (16u + ((r >> 16) % 9u)) : 0u;
	Burst naw = {top->m_awaddr, top->m_awlen, 0, cycles};
	Burst nar = {top->m_araddr, top->m_arlen, 0, cycles + r_lat};
	uint32_t wdata[BEAT_WORDS];
	for (int k = 0; k < BEAT_WORDS; k++)
		wdata[k] = top->m_wdata[k];
	uint64_t wstrb = top->m_wstrb;

	auto *rp = top->rootp;
	bool rst_hi = (top->rst_n != 0);
	bool draw_kick  = rp->atg_top__DOT__cp__DOT__draw_kick_r;
	bool cs_kick    = rp->atg_top__DOT__cp__DOT__cs_kick_r;
	bool vl_go      = rp->atg_top__DOT__vl_go;
	bool fl_go      = rp->atg_top__DOT__g_rx__DOT__rx__DOT__frag__DOT__r_fl_go;
	bool rx_prim_hs = rp->atg_top__DOT__g_rx__DOT__rx__DOT__prim_c_valid &&
	                  rp->atg_top__DOT__g_rx__DOT__rx__DOT__prim_skid_out_ready;
	bool vf_prim_v  = rp->atg_top__DOT__vf_prim_valid;
	bool vf_prim_hs = vf_prim_v && !prev_vf_prim_v;
	bool su0_wc_end = rp->atg_top__DOT__g_su_legacy_xbar__DOT__g_su__BRA__0__KET____DOT__su__DOT__sch_wc_valid &&
	                  (rp->atg_top__DOT__g_su_legacy_xbar__DOT__g_su__BRA__0__KET____DOT__su__DOT__sch_wc_op == 1);
	uint8_t su0_wc_w = rp->atg_top__DOT__g_su_legacy_xbar__DOT__g_su__BRA__0__KET____DOT__su__DOT__sch_wc_warp;
	uint8_t su0_wc_stg = rp->atg_top__DOT__g_su_legacy_xbar__DOT__g_su__BRA__0__KET____DOT__su__DOT__warp_stage[su0_wc_w & 1u];
	bool vf_busy_cp = rp->atg_top__DOT__vf_busy_r || (rp->atg_top__DOT__vf_kick_hold != 0);
	bool rx_busy_cp = rp->atg_top__DOT__rx_busy_r || (rp->atg_top__DOT__rx_kick_hold != 0);
	bool su_busy_cp = rp->atg_top__DOT__su_busy_r || (rp->atg_top__DOT__su_kick_hold != 0);

	if (rst_hi && (pend_draw > 0 || pend_prim > 0 || pend_vtx_w > 0 || pend_frag_w > 0 || pend_cs_w > 0)) {
		busy_chk_cycs++;
		if (!(vf_busy_cp || rx_busy_cp || su_busy_cp)) {
			if (busy_gap_cnt < 10)
				std::printf("FAIL atg_top_lc_order: BUSY GAP cyc=%llu pend={d=%d p=%d v=%d f=%d c=%d} busy_cp={vf=%d rx=%d su=%d}\n",
					(unsigned long long)cycles, pend_draw, pend_prim, pend_vtx_w, pend_frag_w, pend_cs_w,
					(int)vf_busy_cp, (int)rx_busy_cp, (int)su_busy_cp);
			busy_gap_cnt++;
		}
	}

	top->clk = 1;
	top->eval();
	cycles++;

	if (rst_hi) {
		if (draw_kick) { pend_draw++; tot_draws++; }
		if (rx_prim_hs && pend_draw > 0) pend_draw--;
		if (vf_prim_hs) { pend_prim++; tot_prims++; }
		if (rx_prim_hs && pend_prim > 0) pend_prim--;
		if (vl_go) { pend_vtx_w++; tot_vl++; }
		if (su0_wc_end && su0_wc_stg == 0 && pend_vtx_w > 0) pend_vtx_w--;
		if (fl_go) { pend_frag_w++; tot_fl++; }
		if (su0_wc_end && su0_wc_stg == 1 && pend_frag_w > 0) pend_frag_w--;
		if (cs_kick) { pend_cs_w++; tot_cs++; }
		if (su0_wc_end && su0_wc_stg == 2 && pend_cs_w > 0) pend_cs_w--;
		prev_vf_prim_v = vf_prim_v;
	}

	if (w) {
		Burst &cur = aw_q.front();
		for (int i = 0; i < BEAT_BYTES; i++)
			if ((wstrb >> i) & 1)
				mem[(cur.addr + cur.beat * BEAT_BYTES + i) % MEM_BYTES] =
				    (uint8_t)(wdata[i / 4] >> (8 * (i % 4)));
		if (cur.beat == cur.len) {
			aw_q.pop_front();
			b_q.push_back(cycles + w_lat);
		} else {
			cur.beat++;
		}
	}
	if (aw) { aw_q.push_back(naw); tot_aw++; }
	if (b)  b_q.pop_front();
	if (rd) {
		Burst &cur = ar_q.front();
		if (cur.beat == cur.len) ar_q.pop_front();
		else cur.beat++;
	}
	if (ar) { ar_q.push_back(nar); tot_ar++; }
	if (cycles > MAX_CYCLES) {
		std::printf("FAIL atg_top_lc_order: MAX_CYCLES timeout\n");
		std::exit(1);
	}
}

static void host_write(uint32_t off, uint32_t value)
{
	top->s_awaddr = off; top->s_awid = 1; top->s_awvalid = 1;
	while (true) { top->clk = 0; top->eval(); bool r = top->s_awready; tick(); if (r) break; }
	top->s_awvalid = 0;
	if (off & 4) { top->s_wdata = (uint64_t)value << 32; top->s_wstrb = 0xF0; }
	else         { top->s_wdata = (uint64_t)value;       top->s_wstrb = 0x0F; }
	top->s_wlast = 1; top->s_wvalid = 1;
	while (true) { top->clk = 0; top->eval(); bool r = top->s_wready; tick(); if (r) break; }
	top->s_wvalid = 0; top->s_bready = 1;
	while (true) { top->clk = 0; top->eval(); bool v = top->s_bvalid; tick(); if (v) break; }
	top->s_bready = 0;
}

static uint32_t host_read(uint32_t off)
{
	top->s_araddr = off; top->s_arid = 2; top->s_arlen = 0; top->s_arvalid = 1;
	while (true) { top->clk = 0; top->eval(); bool r = top->s_arready; tick(); if (r) break; }
	top->s_arvalid = 0; top->s_rready = 1;
	uint64_t data = 0;
	while (true) { top->clk = 0; top->eval(); bool v = top->s_rvalid; data = top->s_rdata; tick(); if (v) break; }
	top->s_rready = 0;
	return (off & 4) ? (uint32_t)(data >> 32) : (uint32_t)data;
}

static bool start_cpfw()
{
	if (!(host_read(GHCI_REG_BOOT_CAPS) & GHCI_BOOT_CAP_CPFW)) return true;
	host_write(GHCI_REG_CPFW_CTRL, GHCI_CPFW_CTRL_RUN);
	for (int i = 0; i < 20000; i++) {
		for (int t = 0; t < 64; t++) tick();
		uint32_t st = host_read(GHCI_REG_CPFW_STATUS);
		if ((st & 0xFF09u) == 0x0201u) return true;
		if ((st & GHCI_CPFW_STATUS_FAULT) || (((st >> 8) & 0xFFu) == 0xEEu)) break;
	}
	return false;
}

static void emit_bind_pso(uint32_t va) { ring_push(0x00000320u); ring_push(va); ring_push(0u); }
static void emit_bind_vb(uint32_t va, uint32_t sz, uint32_t stride) {
	ring_push(0x00000621u); ring_push(0x00010000u); ring_push(va); ring_push(0u); ring_push(sz); ring_push(stride);
}
static void emit_bind_ib(uint32_t va) { ring_push(0x00000422u); ring_push(va); ring_push(0u); ring_push(1u); }
static void emit_bind_desc(uint16_t fl, uint32_t va, uint16_t sz16) {
	ring_push(((uint32_t)fl << 16) | 0x0423u); ring_push(va); ring_push(0u); ring_push((uint32_t)sz16 << 16);
}
static void emit_viewport() {
	ring_push(0x00000724u); ring_push(0u); ring_push(0u);
	ring_push(0x42000000u); ring_push(0x42000000u); ring_push(0u); ring_push(0x3F800000u);
}
static void emit_scissor() { ring_push(0x00000525u); ring_push(0u); ring_push(0u); ring_push(32u); ring_push(32u); }
static void emit_begin_rp() {
	ring_push(0x00000A2Bu); ring_push(RP_DESC); ring_push(0u);
	ring_push(0u); ring_push(0x00200020u);
	for (int i = 0; i < 5; i++) ring_push(0u);
}
static void emit_end_rp() { ring_push(0x0000012Cu); }
static void emit_lc6(uint32_t off, uint32_t w0, uint32_t w1, uint32_t w2, uint32_t w3, uint32_t w4, uint32_t w5) {
	ring_push(0x0000092Du); ring_push(off); ring_push(6u);
	ring_push(w0); ring_push(w1); ring_push(w2); ring_push(w3); ring_push(w4); ring_push(w5);
}
static void emit_lc2(uint32_t off, uint32_t w0, uint32_t w1) {
	ring_push(0x0000052Du); ring_push(off); ring_push(2u); ring_push(w0); ring_push(w1);
}
static void emit_draw() { ring_push(0x00000527u); ring_push(3u); ring_push(1u); ring_push(0u); ring_push(0u); }
static void emit_draw_idx() { ring_push(0x00000628u); ring_push(3u); ring_push(1u); ring_push(0u); ring_push(0u); ring_push(0u); }
static void emit_dispatch() { ring_push(0x00000430u); ring_push(1u); ring_push(1u); ring_push(1u); }
static void emit_barrier(uint32_t src, uint32_t dst, uint32_t fl) {
	ring_push(0x00000431u); ring_push(src); ring_push(dst); ring_push(fl);
}
static void emit_fill_buf(uint32_t dst, uint32_t sz, uint32_t pat) {
	ring_push(0x00000543u); ring_push(dst); ring_push(0u); ring_push(sz); ring_push(pat);
}
static void emit_copy_img(uint32_t src, uint32_t ss, uint32_t dst, uint32_t ds, uint32_t wh) {
	ring_push(0x00000B41u); ring_push(src); ring_push(0u); ring_push(dst); ring_push(0u);
	ring_push(ss); ring_push(ds); ring_push(0u); ring_push(0u); ring_push(wh); ring_push(0x20u);
}

static uint64_t emit_fence_and_wait(const char *tag, uint32_t max_it)
{
	fence_seq++;
	ring_push(0x00000633u); ring_push(FENCE_ADDR); ring_push(0u);
	ring_push(fence_seq); ring_push(0u); ring_push(2u);
	uint64_t t0 = cycles;
	host_write(GHCI_REG_RING_WPTR, wp & (RING_WORDS - 1u));
	for (uint32_t i = 0; i < max_it; i++) {
		tick();
		if (peek32(FENCE_ADDR) == fence_seq) {
			uint32_t st = host_read(GHCI_REG_STATUS);
			if (st & GHCI_STATUS_FAULTED) {
				std::printf("FAIL atg_top_lc_order [%s]: FAULTED info=0x%08x addr=0x%08x\n",
					tag, host_read(GHCI_REG_FAULT_INFO), host_read(GHCI_REG_FAULT_ADDR_LO));
				errors++;
			}
			return cycles - t0;
		}
		if ((i & 8191u) == 8191u) {
			uint32_t st = host_read(GHCI_REG_STATUS);
			if (st & GHCI_STATUS_FAULTED) {
				std::printf("FAIL atg_top_lc_order [%s]: FAULTED info=0x%08x addr=0x%08x\n",
					tag, host_read(GHCI_REG_FAULT_INFO), host_read(GHCI_REG_FAULT_ADDR_LO));
				errors++;
				return cycles - t0;
			}
		}
	}
	std::printf("FAIL atg_top_lc_order [%s]: fence %u timeout st=0x%08x\n",
		tag, fence_seq, host_read(GHCI_REG_STATUS));
	errors++;
	return cycles - t0;
}

static void check_pix(uint32_t base, int x, int y, uint32_t exp, const char *label)
{
	uint32_t got = peek32(base + ((y * 32 + x) << 2));
	if (got != exp) {
		std::printf("FAIL atg_top_lc_order [%s]: pix(%d,%d) got=0x%08x exp=0x%08x\n",
			label, x, y, got, exp);
		errors++;
	}
}

static const uint32_t q_dx[4] = {0x00000000u, 0x3F400000u, 0x00000000u, 0x3F400000u};
static const uint32_t q_dy[4] = {0x00000000u, 0x00000000u, 0x3F400000u, 0x3F400000u};
static const int q_px[4]      = {8, 20, 8, 20};
static const int q_py[4]      = {6, 6, 18, 18};

static const uint32_t tri_f[8][3] = {
	{0x3F800000u, 0x00000000u, 0x00000000u},
	{0x00000000u, 0x3F800000u, 0x00000000u},
	{0x00000000u, 0x00000000u, 0x3F800000u},
	{0x3F800000u, 0x3F800000u, 0x00000000u},
	{0x00000000u, 0x3F800000u, 0x3F800000u},
	{0x3F800000u, 0x00000000u, 0x3F800000u},
	{0x3F800000u, 0x3F800000u, 0x3F800000u},
	{0x00000000u, 0x00000000u, 0x00000000u}
};
static const uint32_t tri_exp[8] = {
	0xFF0000FFu, 0xFF00FF00u, 0xFFFF0000u, 0xFF00FFFFu,
	0xFFFFFF00u, 0xFFFF00FFu, 0xFFFFFFFFu, 0xFF000000u
};

static uint32_t clr_for(int f, int mode)
{
	return 0xFF000000u | (((uint32_t)((f * 7 + mode * 31 + 17) & 0x7F) + 0x20u) << 16)
	                   | (((uint32_t)((f * 11 + mode * 19 + 29) & 0x7F) + 0x20u) << 8)
	                   | (((uint32_t)((f * 13 + mode * 23 + 41) & 0x7F) + 0x20u));
}

static void emit_frame(int f, int mode)
{
	int q = f & 3;
	int c = (f + mode * 3) & 7;
	uint32_t clr = clr_for(f, mode);
	emit_fill_buf(FB_BASE, 4096u, clr);
	emit_begin_rp();
	emit_lc6(36, q_dx[q], q_dy[q], tri_f[c][0], tri_f[c][1], tri_f[c][2], 0x3F800000u);
	emit_draw();
	emit_end_rp();
	emit_copy_img(FB_BASE, 128u, SNAP_BASE + (uint32_t)f * 4096u, 128u, 0x00200020u);
}

static void verify_frame(int f, int mode, const char *mtag)
{
	uint32_t base = SNAP_BASE + (uint32_t)f * 4096u;
	int q = f & 3;
	int prev_q = (f + 3) & 3;
	int c = (f + mode * 3) & 7;
	uint32_t exp_clr = clr_for(f, mode);
	uint32_t exp_tri = tri_exp[c];
	uint32_t got_bg   = peek32(base + 0u);
	uint32_t got_tri  = peek32(base + ((q_py[q] * 32 + q_px[q]) << 2));
	uint32_t got_prev = peek32(base + ((q_py[prev_q] * 32 + q_px[prev_q]) << 2));
	if (got_bg != exp_clr) {
		std::printf("FAIL atg_top_lc_order [%s f=%d bg]: got=0x%08x exp=0x%08x\n", mtag, f, got_bg, exp_clr);
		errors++;
	}
	if (got_tri != exp_tri) {
		std::printf("FAIL atg_top_lc_order [%s f=%d tri]: got=0x%08x exp=0x%08x\n", mtag, f, got_tri, exp_tri);
		errors++;
	}
	if (got_prev != exp_clr) {
		std::printf("FAIL atg_top_lc_order [%s f=%d prev_leak]: got=0x%08x exp=0x%08x\n", mtag, f, got_prev, exp_clr);
		errors++;
	}
}

static void emit_direct(int f, bool snap)
{
	int c = f % 7;
	emit_fill_buf(FB_BASE, 4096u, clr_for(f, 2));
	emit_bind_vb(snap ? VB_BASE : VB2_BASE, 48u, 16u);
	emit_begin_rp();
	emit_lc6(36, snap ? q_dx[(f >> 1) & 3] : 0u, snap ? q_dy[(f >> 1) & 3] : 0u,
		tri_f[c][0], tri_f[c][1], tri_f[c][2], 0x3F800000u);
	emit_draw();
	emit_end_rp();
	if (snap)
		emit_copy_img(FB_BASE, 128u, SNAP_BASE + (uint32_t)f * 4096u, 128u, 0x00200020u);
}

static void verify_direct(int f, const char *tag)
{
	uint32_t base = SNAP_BASE + (uint32_t)f * 4096u, clr = clr_for(f, 2), tri = tri_exp[f % 7];
	uint32_t prev = tri_exp[(f - 1) % 7];
	unsigned ntri = 0, nold = 0, nother = 0;
	int q = (f >> 1) & 3;

	for (uint32_t i = 0; i < 1024; i++) {
		uint32_t p = peek32(base + i * 4u);
		if (p == tri) ntri++;
		else if (p == prev) nold++;
		else if (p != clr) nother++;
	}
	if (nold != 0 || nother != 0 || ntri < 16 || ntri > 64 ||
	    peek32(base + ((q_py[q] * 32 + q_px[q]) << 2)) != tri) {
		std::printf("FAIL atg_top_lc_order [%s f=%d]: tri=%u old=%u other=%u\n", tag, f, ntri, nold, nother);
		errors++;
	}
}

int main(int argc, char **argv)
{
	for (int i = 1; i < argc; i++) {
		if (std::strcmp(argv[i], "--slow") == 0) slow_mem = true;
		else if (std::strncmp(argv[i], "--only=", 7) == 0) only_case = argv[i] + 7;
	}

	Verilated::commandArgs(argc, argv);
	top = new Vatg_top;
	top->rst_n = 0; top->mem_ready = 1; top->scl_i = 1; top->sda_i = 1;
	for (int i = 0; i < 8; i++) tick();
	top->rst_n = 1;
	for (int i = 0; i < 16; i++) tick();
	if (!start_cpfw()) { std::printf("FAIL atg_top_lc_order: CPFW init\n"); return 1; }
	std::printf("INFO CPFW ready at cyc=%llu (slow_mem=%d, rd_lat=%s, wr_lat=%s, bp=%s)\n",
		(unsigned long long)cycles, (int)slow_mem,
		slow_mem ? "24..36" : "0", slow_mem ? "16..24" : "0", slow_mem ? "50%" : "0%");

	for (uint32_t i = 0; i < 1024; i++) {
		poke32(FB_BASE + (i << 2), 0xFF202020u);
		poke32(FB_COPY + (i << 2), 0x00000000u);
	}
	for (uint32_t i = 0; i < 64; i++) {
		poke32(ASYNC_SRC + (i << 2), 0xCAFE0000u + i);
		poke32(ASYNC_DST + (i << 2), 0x00000000u);
	}
	for (uint32_t i = 0; i < 256; i++)
		poke32(TEX_DST + (i << 2), 0xFF444444u);

	/* Small triangle VB */
	poke32(VB_BASE + 0,  0xBF400000u); poke32(VB_BASE + 4,  0xBF400000u);
	poke32(VB_BASE + 8,  0x3F000000u); poke32(VB_BASE + 12, 0x3F800000u);
	poke32(VB_BASE + 16, 0xBE800000u); poke32(VB_BASE + 20, 0xBF400000u);
	poke32(VB_BASE + 24, 0x3F000000u); poke32(VB_BASE + 28, 0x3F800000u);
	poke32(VB_BASE + 32, 0xBF000000u); poke32(VB_BASE + 36, 0xBE800000u);
	poke32(VB_BASE + 40, 0x3F000000u); poke32(VB_BASE + 44, 0x3F800000u);
	/* Large triangle VB2 */
	poke32(VB2_BASE + 0,  0xBF800000u); poke32(VB2_BASE + 4,  0xBF800000u);
	poke32(VB2_BASE + 8,  0x3F000000u); poke32(VB2_BASE + 12, 0x3F800000u);
	poke32(VB2_BASE + 16, 0x3F800000u); poke32(VB2_BASE + 20, 0xBF800000u);
	poke32(VB2_BASE + 24, 0x3F000000u); poke32(VB2_BASE + 28, 0x3F800000u);
	poke32(VB2_BASE + 32, 0xBF800000u); poke32(VB2_BASE + 36, 0x3F800000u);
	poke32(VB2_BASE + 40, 0x3F000000u); poke32(VB2_BASE + 44, 0x3F800000u);
	poke32(IB_BASE + 0, 0u); poke32(IB_BASE + 4, 1u); poke32(IB_BASE + 8, 2u);

	/* PSO_GFX, PSO_TEX, PSO_CS */
	poke32(PSO_GFX + 0,  VS_BASE);
	poke32(PSO_GFX + 8,  FS_BASE);
	poke32(PSO_GFX + 32, 0x0000F003u);
	poke32(PSO_GFX + 36, 16u << 6);
	poke32(PSO_GFX + 44, 0x78000000u);
	poke32(PSO_GFX + 52, 0x00002020u);
	poke32(PSO_GFX + 64, 0x0000006Cu);

	poke32(PSO_TEX + 0,  VS_BASE);
	poke32(PSO_TEX + 8,  FS_TEX);
	poke32(PSO_TEX + 32, 0x0000F003u);
	poke32(PSO_TEX + 36, 16u << 6);
	poke32(PSO_TEX + 44, 0x78000000u);
	poke32(PSO_TEX + 52, 0x00002020u);
	poke32(PSO_TEX + 64, 0x0000006Cu);

	poke32(PSO_CS + 16, CS_BASE);
	poke32(PSO_CS + 52, 0x00200000u);
	poke32(PSO_CS + 56, 0x00100401u);

	/* RP_DESC */
	poke32(RP_DESC + 0,   FB_BASE);
	poke32(RP_DESC + 8,   128u);
	poke32(RP_DESC + 12,  0x00000020u);
	poke32(RP_DESC + 160, 0x00200020u);
	poke32(RP_DESC + 164, 0x00010001u);

	/* TEX_TBL & SAMP_TBL */
	poke32(TEX_TBL + 0,  TEX_DST);
	poke32(TEX_TBL + 8,  0x00100010u);
	poke32(TEX_TBL + 12, 0x01200001u);
	poke32(TEX_TBL + 16, 64u);
	poke32(TEX_TBL + 24, 0x00000101u);
	poke32(TEX_TBL + 28, (2u << 0) | (3u << 3) | (4u << 6) | (5u << 9));
	poke32(SAMP_TBL + 0,  0x02000000u);
	poke32(SAMP_TBL + 4,  0x00000202u);
	poke32(SAMP_TBL + 12, 0x00000001u);

	/* Shaders */
	uint32_t vs[] = {0x00000537u, 0x02456403u, 0x02556483u, 0x00800053u, 0x009080d3u,
	                 0x0000402bu, 0x001040abu, 0x0020412bu, 0x003041abu, 0x0000700bu};
	for (size_t i = 0; i < 10; i++) { poke32(VS_BASE + i*8, vs[i]); poke32(VS_BASE + i*8 + 4, 0u); }
	uint32_t fs[] = {0x00000537u, 0x02656203u, 0x02756283u, 0x02856303u, 0x02956383u,
	                 0x1040402bu, 0x105040abu, 0x1060412bu, 0x107041abu, 0xfff00593u, 0x10b042abu, 0x0000700bu};
	for (size_t i = 0; i < 12; i++) { poke32(FS_BASE + i*8, fs[i]); poke32(FS_BASE + i*8 + 4, 0u); }
	uint32_t fst[] = {0x00000537u, 0x02656603u, 0x02756683u, 0x00d6022bu,
	                  0x1040402bu, 0x105040abu, 0x1060412bu, 0x107041abu, 0xfff00593u, 0x10b042abu, 0x0000700bu};
	for (size_t i = 0; i < 11; i++) { poke32(FS_TEX + i*8, fst[i]); poke32(FS_TEX + i*8 + 4, 0u); }
	uint32_t cs[] = {0x00000537u, 0x02456203u, 0x02556283u, 0x0042a023u, 0x0000700bu};
	for (size_t i = 0; i < 5; i++) { poke32(CS_BASE + i*8, cs[i]); poke32(CS_BASE + i*8 + 4, 0u); }

	host_write(GHCI_REG_RING_BASE_LO, RING);
	host_write(GHCI_REG_RING_BASE_HI, 0u);
	host_write(GHCI_REG_RING_SIZE, RING_WORDS * 4u);
	host_write(GHCI_REG_CTRL, GHCI_CTRL_RUN);

	emit_bind_pso(PSO_GFX);
	emit_bind_vb(VB_BASE, 48u, 16u);
	emit_bind_ib(IB_BASE);
	emit_viewport();
	emit_scissor();

	if (run_sec("A")) {
		unsigned e0 = errors;
		emit_begin_rp();
		emit_lc6(36, 0x00000000u, 0x00000000u, 0x3F800000u, 0x00000000u, 0x00000000u, 0x3F800000u); emit_draw();
		emit_lc6(36, 0x3F400000u, 0x00000000u, 0x00000000u, 0x3F800000u, 0x00000000u, 0x3F800000u); emit_draw();
		emit_lc6(36, 0x00000000u, 0x3F400000u, 0x00000000u, 0x00000000u, 0x3F800000u, 0x3F800000u); emit_draw();
		emit_lc6(36, 0x3F400000u, 0x3F400000u, 0x3F800000u, 0x3F800000u, 0x00000000u, 0x3F800000u); emit_draw();
		emit_end_rp();
		uint64_t dt = emit_fence_and_wait("SceneA", 600000u);
		check_pix(FB_BASE,  8,  6, 0xFF0000FFu, "A_tri0_red");
		check_pix(FB_BASE, 20,  6, 0xFF00FF00u, "A_tri1_grn");
		check_pix(FB_BASE,  8, 18, 0xFFFF0000u, "A_tri2_blu");
		check_pix(FB_BASE, 20, 18, 0xFF00FFFFu, "A_tri3_yel");
		check_pix(FB_BASE,  0,  0, 0xFF202020u, "A_bg");
		std::printf("INFO SCENE_A: cycles=%llu errors=%u\n", (unsigned long long)dt, errors - e0);
	}

	if (run_sec("B")) {
		unsigned e0 = errors;
		emit_begin_rp();
		emit_lc6(36, 0x00000000u, 0x00000000u, 0x3F800000u, 0x00000000u, 0x00000000u, 0x3F800000u); emit_draw();
		emit_lc6(36, 0x00000000u, 0x00000000u, 0x00000000u, 0x3F800000u, 0x00000000u, 0x3F800000u); emit_draw();
		emit_lc6(36, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x3F800000u, 0x3F800000u); emit_draw();
		emit_lc6(36, 0x00000000u, 0x00000000u, 0x3F800000u, 0x00000000u, 0x3F800000u, 0x3F800000u); emit_draw();
		emit_end_rp();
		uint64_t dt = emit_fence_and_wait("SceneB", 600000u);
		check_pix(FB_BASE,  8,  6, 0xFFFF00FFu, "B_overlap_mag");
		std::printf("INFO SCENE_B: cycles=%llu errors=%u\n", (unsigned long long)dt, errors - e0);
	}

	if (run_sec("C")) {
		unsigned e0 = errors;
		emit_bind_pso(PSO_CS);
		for (uint32_t i = 0; i < 4; i++) {
			emit_lc2(36, 0xA5A50000u + i, CS_OUT + (i << 2));
			emit_dispatch();
		}
		uint64_t dt = emit_fence_and_wait("SceneC", 600000u);
		for (uint32_t i = 0; i < 4; i++) {
			uint32_t gw = peek32(CS_OUT + (i << 2));
			if (gw != 0xA5A50000u + i) {
				std::printf("FAIL atg_top_lc_order [C_cs]: word %u got=0x%08x exp=0x%08x\n",
					i, gw, 0xA5A50000u + i);
				errors++;
			}
		}
		emit_bind_pso(PSO_GFX);
		std::printf("INFO SCENE_C: cycles=%llu errors=%u\n", (unsigned long long)dt, errors - e0);
	}

	if (run_sec("D")) {
		unsigned e0 = errors;
		emit_fill_buf(FB_BASE, 4096u, 0xFF112233u);
		emit_bind_pso(PSO_GFX);
		emit_begin_rp();
		emit_lc6(36, 0x00000000u, 0x00000000u, 0x00000000u, 0x3F800000u, 0x3F800000u, 0x3F800000u); emit_draw();
		emit_end_rp();
		emit_copy_img(FB_BASE, 128u, FB_COPY, 128u, 0x00200020u);
		emit_begin_rp();
		emit_lc6(36, 0x00000000u, 0x00000000u, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u); emit_draw();
		emit_end_rp();
		emit_fill_buf(TEX_DST, 1024u, 0xFF00C080u);
		emit_barrier(0x80u, 0x10u, 0x0Fu);
		emit_bind_desc(0x0002u, TEX_TBL, 2u);
		emit_bind_desc(0x0006u, SAMP_TBL, 1u);
		emit_bind_pso(PSO_TEX);
		emit_begin_rp();
		emit_lc6(36, 0x3F400000u, 0x00000000u, 0x3F000000u, 0x3F000000u, 0x00000000u, 0x00000000u); emit_draw();
		emit_end_rp();
		emit_copy_img(ASYNC_SRC, 256u, ASYNC_DST, 256u, 0x00010040u);
		emit_lc6(36, 0x3F400000u, 0x3F400000u, 0x3F800000u, 0x3F000000u, 0x00000000u, 0x3F800000u);
		emit_bind_pso(PSO_GFX);
		emit_begin_rp();
		emit_draw();
		emit_end_rp();
		uint64_t dt = emit_fence_and_wait("SceneD", 1000000u);
		check_pix(FB_BASE,  0,  0, 0xFF112233u, "D1_bg_fill");
		check_pix(FB_COPY,  8,  6, 0xFFFFFF00u, "D2_draw_to_blt_cyan");
		check_pix(FB_BASE,  8,  6, 0xFFFFFFFFu, "D2_after_blt_white");
		check_pix(FB_BASE, 20,  6, 0xFF00C080u, "D3_blt_to_tex_draw");
		check_pix(FB_BASE, 20, 18, 0xFF0080FFu, "D4_blt_lc_draw_orange");
		for (uint32_t i = 0; i < 64; i++) {
			uint32_t gw = peek32(ASYNC_DST + (i << 2));
			if (gw != 0xCAFE0000u + i) {
				std::printf("FAIL atg_top_lc_order [D4_blt_copy]: word %u got=0x%08x exp=0x%08x\n",
					i, gw, 0xCAFE0000u + i);
				errors++;
			}
		}
		std::printf("INFO SCENE_D: cycles=%llu errors=%u\n", (unsigned long long)dt, errors - e0);
	}

	if (run_sec("E")) {
		unsigned e0 = errors;
		emit_begin_rp();
		emit_lc6(36, 0x3F400000u, 0x00000000u, 0x3F000000u, 0x00000000u, 0x3F800000u, 0x3F800000u); emit_draw();
		emit_lc6(36, 0x00000000u, 0x3F400000u, 0x3F000000u, 0x3F800000u, 0x00000000u, 0x3F800000u); emit_draw_idx();
		emit_lc6(36, 0x40800000u, 0x40800000u, 0x3F800000u, 0x00000000u, 0x00000000u, 0x3F800000u); emit_draw();
		emit_lc6(36, 0x00000000u, 0x00000000u, 0x00000000u, 0x3F000000u, 0x3F800000u, 0x3F800000u); emit_draw();
		emit_end_rp();
		uint64_t dt = emit_fence_and_wait("SceneE", 600000u);
		check_pix(FB_BASE, 20,  6, 0xFFFF0080u, "E1_single_purp");
		check_pix(FB_BASE,  8, 18, 0xFF00FF80u, "E2_idx_lime");
		check_pix(FB_BASE,  8,  6, 0xFFFF8000u, "E3_after_clip");
		std::printf("INFO SCENE_E: cycles=%llu errors=%u\n", (unsigned long long)dt, errors - e0);
	}

	if (run_sec("batch32")) {
		unsigned e0 = errors;
		emit_bind_vb(VB_BASE, 48u, 16u);
		for (int f = 0; f < NFRAMES; f++)
			emit_frame(f, 0);
		uint64_t dt = emit_fence_and_wait("batch32", 16000000u);
		for (int f = 0; f < NFRAMES; f++)
			verify_frame(f, 0, "batch32");
		std::printf("INFO MODE1_BATCH32: frames=%d cycles=%llu per_frame=%llu errors=%u\n",
			NFRAMES, (unsigned long long)dt, (unsigned long long)(dt / NFRAMES), errors - e0);
	}

	if (run_sec("perfrm32")) {
		unsigned e0 = errors;
		emit_bind_vb(VB_BASE, 48u, 16u);
		uint64_t dt = 0;
		for (int f = 0; f < NFRAMES; f++) {
			emit_frame(f, 1);
			dt += emit_fence_and_wait("perfrm32", 1000000u);
			verify_frame(f, 1, "perfrm32");
		}
		for (int f = 0; f < NFRAMES; f++)
			verify_frame(f, 1, "perfrm32_end");
		std::printf("INFO MODE2_PERFRAME32: frames=%d cycles=%llu per_frame=%llu errors=%u\n",
			NFRAMES, (unsigned long long)dt, (unsigned long long)(dt / NFRAMES), errors - e0);
	}

	if (run_sec("direct32")) {
		unsigned e0 = errors;
		emit_direct(0, false);
		emit_fence_and_wait("large_ref", 1000000u);
		unsigned n = 0;
		for (uint32_t i = 0; i < 1024; i++)
			n += (peek32(FB_BASE + i * 4u) == tri_exp[0]);
		if (n < 400) {
			std::printf("FAIL atg_top_lc_order [large_ref]: %u pixels\n", n);
			errors++;
		}
		for (int f = 0; f < NFRAMES; f++)
			emit_direct(f, (f & 1) != 0);
		uint64_t dt = emit_fence_and_wait("direct32", 16000000u);
		for (int f = 1; f < NFRAMES; f += 2)
			verify_direct(f, "direct32");
		std::printf("INFO MODE3_DIRECT32: frames=%d large_px=%u cycles=%llu errors=%u\n",
			NFRAMES, n, (unsigned long long)dt, errors - e0);
	}

	std::printf("INFO BUSY_GAP_MON: checked_cycs=%llu gaps=%llu draws=%llu prims=%llu vl=%llu fl=%llu cs=%llu ar=%llu aw=%llu pend={d=%d p=%d v=%d f=%d c=%d}\n",
		(unsigned long long)busy_chk_cycs, (unsigned long long)busy_gap_cnt,
		(unsigned long long)tot_draws, (unsigned long long)tot_prims,
		(unsigned long long)tot_vl, (unsigned long long)tot_fl, (unsigned long long)tot_cs,
		(unsigned long long)tot_ar, (unsigned long long)tot_aw,
		pend_draw, pend_prim, pend_vtx_w, pend_frag_w, pend_cs_w);
	if (busy_gap_cnt != 0) errors += (unsigned)busy_gap_cnt;

	if (errors != 0) {
		std::printf("FAIL atg_top_lc_order: %u errors\n", errors);
		return 1;
	}
	std::printf("PASS atg_top_lc_order (total_cycles=%llu slow_mem=%d)\n",
		(unsigned long long)cycles, (int)slow_mem);
	return 0;
}
