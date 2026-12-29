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
 * With --fw the same binary is the test atg_top_fw: the host's side of the CP
 * firmware (spec/ghci-1.1.md).  Its sections:
 *   boot:      BOOT_CAPS and the CPFW registers before and after CPFW_CTRL.RUN
 *   work:      scenes A, C, D and E, then CMD_FILL_BUFFER and CMD_COPY_BUFFER
 *   irq:       CMD_FENCE with the IRQ flag, IRQ_STATUS and its write-1-to-clear
 *   unknown:   a reserved opcode
 *   reset:     CTRL.RESET, the firmware started again, scene A
 *   watchdog:  a command of the firmware while the firmware is not started
 *   load:      CPFW_CTRL.LOAD of an image of zeros, then of the firmware's image
 *              with a changed .data word (the load registers are vendor-defined,
 *              include/atg1_regs.h), and scene C
 *   halt:      CTRL.HALT and its release
 *
 * Options:
 *   --fw          Run atg_top_fw (prints "PASS atg_top_fw.SECTION" per section)
 *   --slow        DDR4-class AXI latency (rd 24..36 cyc, wr B 16..24 cyc, 50% random ready/valid)
 *   --only=NAME   Run only a single section (A, B, C, D, E, batch32, perfrm32, direct32;
 *                 with --fw a section of the list above, boot always runs first)
 */

#include <chrono>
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
#include "atg1_regs.h"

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

/*
 * Areas of --fw.  The image areas are those of the batch scenes' snapshots and
 * beyond, which --fw does not run.
 */
static constexpr uint32_t FC_SRC     = 0x00070000u;	/* fill and copy: the source window */
static constexpr uint32_t FC_DST     = 0x00074000u;	/* and the destination window */
static constexpr uint32_t FC_WIN     = 0x00004000u;
static constexpr uint32_t GATE_AREA  = 0x00078000u;	/* a fill that must not run */
static constexpr uint32_t GATE_BYTES = 0x00000100u;
static constexpr uint32_t IMG_I      = 0x000A0000u;	/* CPFW images */
static constexpr uint32_t IMG_D      = 0x000C0000u;

static constexpr uint32_t FW_IMEM_WORDS = 32768u;
static constexpr uint32_t FW_DMEM_WORDS = 16384u;
static const char FW_IMEM_HEX[] = "fw/atg3/images/atg1-cp-kc705.imem.hex";
static const char FW_DMEM_HEX[] = "fw/atg3/images/atg1-cp-kc705.dmem.hex";
static constexpr uint32_t FW_VERSION_VALUE = 0x00030001u;	/* fw/atg3/README.md */
static constexpr uint32_t FW_DATA_WORD = 0x0DA7A001u;	/* the .data word the firmware shows in MBOX3 */
static constexpr uint32_t FW_STATUS_IDLE = 0x0201u;	/* state IDLE, READY, not STOPPED */

static Vatg_top *top;
static std::vector<uint8_t> mem(MEM_BYTES);
static std::deque<Burst> ar_q, aw_q;
static std::deque<uint64_t> b_q;
static uint64_t cycles = 0;
static unsigned errors = 0;
static uint32_t wp = 0;
static uint32_t fence_seq = 0;
static bool slow_mem = false;
static bool fw_mode = false;
static const char *test_name = "atg_top_lc_order";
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
	/* The bits the CP's sequencer waits on (bit 0 the BLT, then VF, RX, ROP, TU, SU). */
	bool vf_busy_cp = (rp->atg_top__DOT__cp__DOT__seq_busy_r & (1u << 1)) != 0;
	bool rx_busy_cp = (rp->atg_top__DOT__cp__DOT__seq_busy_r & (1u << 2)) != 0;
	bool su_busy_cp = (rp->atg_top__DOT__cp__DOT__seq_busy_r & (1u << 5)) != 0;

	if (rst_hi && (pend_draw > 0 || pend_prim > 0 || pend_vtx_w > 0 || pend_frag_w > 0 || pend_cs_w > 0)) {
		busy_chk_cycs++;
		if (!(vf_busy_cp || rx_busy_cp || su_busy_cp)) {
			if (busy_gap_cnt < 10)
				std::printf("FAIL %s: BUSY GAP cyc=%llu pend={d=%d p=%d v=%d f=%d c=%d} busy_cp={vf=%d rx=%d su=%d}\n",
					test_name, (unsigned long long)cycles, pend_draw, pend_prim, pend_vtx_w, pend_frag_w, pend_cs_w,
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
		std::printf("FAIL %s: MAX_CYCLES timeout\n", test_name);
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

static void emit_fence(uint32_t flags)
{
	fence_seq++;
	ring_push(0x00000633u); ring_push(FENCE_ADDR); ring_push(0u);
	ring_push(fence_seq); ring_push(0u); ring_push(flags);
}

static void doorbell()
{
	host_write(GHCI_REG_RING_WPTR, wp & (RING_WORDS - 1u));
}

static void expect_reg(const char *tag, uint32_t off, uint32_t want, uint32_t mask)
{
	uint32_t got = host_read(off);
	if ((got & mask) != (want & mask)) {
		std::printf("FAIL %s [%s]: reg 0x%03x got=0x%08x exp=0x%08x mask=0x%08x\n",
			test_name, tag, off, got, want, mask);
		errors++;
	}
}

static void wait_fence(const char *tag, uint32_t max_it)
{
	for (uint32_t i = 0; i < max_it; i++) {
		tick();
		if (peek32(FENCE_ADDR) == fence_seq) {
			uint32_t st = host_read(GHCI_REG_STATUS);
			if (st & GHCI_STATUS_FAULTED) {
				std::printf("FAIL %s [%s]: FAULTED info=0x%08x addr=0x%08x\n",
					test_name, tag, host_read(GHCI_REG_FAULT_INFO), host_read(GHCI_REG_FAULT_ADDR_LO));
				errors++;
			}
			/* The CP has taken the whole ring once the last fence is written. */
			if (fw_mode)
				expect_reg(tag, GHCI_REG_RING_RPTR, wp & (RING_WORDS - 1u), 0xFFFFFFFFu);
			return;
		}
		if ((i & 8191u) == 8191u) {
			uint32_t st = host_read(GHCI_REG_STATUS);
			if (st & GHCI_STATUS_FAULTED) {
				std::printf("FAIL %s [%s]: FAULTED info=0x%08x addr=0x%08x\n",
					test_name, tag, host_read(GHCI_REG_FAULT_INFO), host_read(GHCI_REG_FAULT_ADDR_LO));
				errors++;
				return;
			}
		}
	}
	std::printf("FAIL %s [%s]: fence %u timeout st=0x%08x\n",
		test_name, tag, fence_seq, host_read(GHCI_REG_STATUS));
	errors++;
}

static uint64_t emit_fence_and_wait(const char *tag, uint32_t max_it,
	uint32_t flags = GHCI_FENCE_FLAG_MEM_WRITE)
{
	emit_fence(flags);
	uint64_t t0 = cycles;
	doorbell();
	wait_fence(tag, max_it);
	return cycles - t0;
}

static void check_pix(uint32_t base, int x, int y, uint32_t exp, const char *label)
{
	uint32_t got = peek32(base + ((y * 32 + x) << 2));
	if (got != exp) {
		std::printf("FAIL %s [%s]: pix(%d,%d) got=0x%08x exp=0x%08x\n",
			test_name, label, x, y, got, exp);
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

/* The buffers, pipelines, descriptors and shaders of the scenes. */
static void setup_memory()
{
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
}

static void setup_ring()
{
	host_write(GHCI_REG_RING_BASE_LO, RING);
	host_write(GHCI_REG_RING_BASE_HI, 0u);
	host_write(GHCI_REG_RING_SIZE, RING_WORDS * 4u);
	host_write(GHCI_REG_CTRL, GHCI_CTRL_RUN);
}

/* The bindings the scenes share. */
static void emit_state()
{
	emit_bind_pso(PSO_GFX);
	emit_bind_vb(VB_BASE, 48u, 16u);
	emit_bind_ib(IB_BASE);
	emit_viewport();
	emit_scissor();
}

static void scene_a()
{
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

static void scene_c()
{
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
			std::printf("FAIL %s [C_cs]: word %u got=0x%08x exp=0x%08x\n",
				test_name, i, gw, 0xA5A50000u + i);
			errors++;
		}
	}
	emit_bind_pso(PSO_GFX);
	std::printf("INFO SCENE_C: cycles=%llu errors=%u\n", (unsigned long long)dt, errors - e0);
}

static void scene_d()
{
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
			std::printf("FAIL %s [D4_blt_copy]: word %u got=0x%08x exp=0x%08x\n",
				test_name, i, gw, 0xCAFE0000u + i);
			errors++;
		}
	}
	std::printf("INFO SCENE_D: cycles=%llu errors=%u\n", (unsigned long long)dt, errors - e0);
}

static void scene_e()
{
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

/*
 * --fw (atg_top_fw).  The values expected here are those of spec/ghci-1.1.md:
 * BOOT_CAPS (3.2.0), CTRL and STATUS (3.3), IRQ_STATUS (3.4), FAULT_INFO (3.5),
 * the CPFW window (4.3), reset (the states of chapter 5), CMD_FILL_BUFFER and
 * CMD_COPY_BUFFER (7.3) and the watchdog (10).  The load registers, the
 * firmware's version and MBOX3 are the firmware's own (include/atg1_regs.h,
 * fw/atg3/README.md).
 */

static bool wait_reg(const char *tag, uint32_t off, uint32_t want, uint32_t mask, uint64_t max_cycles)
{
	uint64_t end = cycles + max_cycles;
	uint32_t got = host_read(off);

	while ((got & mask) != (want & mask)) {
		if (cycles >= end) {
			std::printf("FAIL %s [%s]: reg 0x%03x stays 0x%08x, waiting for 0x%08x mask 0x%08x\n",
				test_name, tag, off, got, want, mask);
			errors++;
			return false;
		}
		for (int t = 0; t < 64; t++) tick();
		got = host_read(off);
	}
	return true;
}

static uint8_t pattern_byte(uint32_t seed, uint32_t i)
{
	return (uint8_t)(seed + i * 7u + (i >> 8) * 13u);
}

/* Writes a pattern to memory and returns what the region holds. */
static std::vector<uint8_t> put_pattern(uint32_t base, uint32_t bytes, uint32_t seed)
{
	std::vector<uint8_t> v(bytes);

	for (uint32_t i = 0; i < bytes; i++)
		v[i] = mem[base + i] = pattern_byte(seed, i);
	return v;
}

static void check_bytes(const char *tag, uint32_t base, const std::vector<uint8_t> &exp)
{
	uint32_t bad = 0, first = 0;

	for (uint32_t i = 0; i < exp.size(); i++) {
		if (mem[base + i] != exp[i]) {
			if (bad == 0)
				first = i;
			bad++;
		}
	}
	if (bad != 0) {
		std::printf("FAIL %s [%s]: %u bytes differ, first 0x%08x got=0x%02x exp=0x%02x\n",
			test_name, tag, bad, base + first, mem[base + first], exp[first]);
		errors++;
	}
}

/* The fence has not reached memory. */
static void check_no_fence(const char *tag)
{
	if (peek32(FENCE_ADDR) == fence_seq) {
		std::printf("FAIL %s [%s]: fence %u written\n", test_name, tag, fence_seq);
		errors++;
	}
}

static void emit_copy_buf(uint32_t src, uint32_t dst, uint32_t sz)
{
	ring_push(0x00000840u); ring_push(src); ring_push(0u); ring_push(dst); ring_push(0u);
	ring_push(sz); ring_push(0u); ring_push(0u);
}

/* Starts the firmware (4.3): IDLE, its version and the .data word in MBOX3. */
static void fw_start(const char *tag)
{
	host_write(GHCI_REG_CPFW_CTRL, GHCI_CPFW_CTRL_RUN);
	if (!wait_reg(tag, GHCI_REG_CPFW_STATUS, FW_STATUS_IDLE, 0xFF0Bu, 4000000u))
		return;
	expect_reg(tag, GHCI_REG_CPFW_VERSION, FW_VERSION_VALUE, 0xFFFFFFFFu);
	expect_reg(tag, GHCI_CPFW_MBOX(3), FW_DATA_WORD, 0xFFFFFFFFu);
}

/*
 * Runs the ring again.  The fence with HOST_FLUSH comes before the host
 * writes memory that the GPU wrote before a reset (chapter 5, ATG1 erratum).
 */
static void fw_run_ring(const char *tag)
{
	host_write(GHCI_REG_CTRL, GHCI_CTRL_RUN);
	emit_fence_and_wait(tag, 1000000u, GHCI_FENCE_FLAG_MEM_WRITE | GHCI_FENCE_FLAG_HOST_FLUSH);
}

/* CTRL.RESET, the driver's steps after it, and what the reset clears and keeps. */
static void fw_reset(const char *tag)
{
	host_write(GHCI_REG_CTRL, GHCI_CTRL_RESET);
	wait_reg(tag, GHCI_REG_CTRL, 0u, GHCI_CTRL_RESET, 100000u);
	wait_reg(tag, GHCI_REG_STATUS, GHCI_STATUS_MEM_READY, GHCI_STATUS_MEM_READY, 100000u);
	expect_reg(tag, GHCI_REG_CTRL, 0u,
		GHCI_CTRL_RUN | GHCI_CTRL_HALT | GHCI_CTRL_WDT_EN | GHCI_CTRL_IRQ_GLOBAL);
	expect_reg(tag, GHCI_REG_STATUS, 0u,
		GHCI_STATUS_RUNNING | GHCI_STATUS_HALTED | GHCI_STATUS_FAULTED);
	expect_reg(tag, GHCI_REG_FAULT_INFO, 0u, 0xFFFFFFFFu);
	expect_reg(tag, GHCI_REG_IRQ_STATUS, 0u, 0xFFFFFFFFu);
	expect_reg(tag, GHCI_REG_RING_WPTR, 0u, 0xFFFFFFFFu);
	expect_reg(tag, GHCI_REG_RING_RPTR, 0u, 0xFFFFFFFFu);
	expect_reg(tag, GHCI_REG_RING_BASE_LO, RING, 0xFFFFFFFFu);
	expect_reg(tag, GHCI_REG_RING_SIZE, RING_WORDS * 4u, 0xFFFFFFFFu);
	expect_reg(tag, GHCI_REG_CPFW_CTRL, 0u, GHCI_CPFW_CTRL_RUN);
	expect_reg(tag, GHCI_REG_CPFW_STATUS, GHCI_CPFW_STATUS_READY | GHCI_CPFW_STATUS_STOPPED,
		GHCI_CPFW_STATUS_READY | GHCI_CPFW_STATUS_FAULT | GHCI_CPFW_STATUS_STOPPED |
		GHCI_CPFW_STATUS_STATE_MASK);
	expect_reg(tag, GHCI_REG_CPFW_VERSION, 0u, 0xFFFFFFFFu);
	wp = 0;
	host_write(GHCI_REG_RING_WPTR, 0u);
}

static void fw_boot()
{
	const uint32_t caps = GHCI_BOOT_CAP_CP | GHCI_BOOT_CAP_CPFW;

	expect_reg("boot", GHCI_REG_BOOT_CAPS, caps, caps);
	/* 0x00C, the extended capability pointer of earlier drafts, is reserved. */
	expect_reg("boot", GHCI_REG_RESERVED_00C, 0u, 0xFFFFFFFFu);
	expect_reg("boot", GHCI_REG_CPFW_STATUS, GHCI_CPFW_STATUS_READY | GHCI_CPFW_STATUS_STOPPED,
		GHCI_CPFW_STATUS_READY | GHCI_CPFW_STATUS_FAULT | GHCI_CPFW_STATUS_STOPPED);
	fw_start("boot");
}

/* A fill and a copy whose length is not whole words; the bytes around stay. */
static void fw_fill_copy()
{
	const uint32_t off = 0x40u, fill_bytes = 2000u, copy_bytes = 5198u;
	const uint32_t pattern = 0xC0DE1234u;
	std::vector<uint8_t> src = put_pattern(FC_SRC, FC_WIN, 0x11u);
	std::vector<uint8_t> dst = put_pattern(FC_DST, FC_WIN, 0xA7u);

	for (uint32_t i = 0; i < fill_bytes; i++)
		src[off + i] = (uint8_t)(pattern >> (8u * (i & 3u)));
	for (uint32_t i = 0; i < copy_bytes; i++)
		dst[off + i] = src[off + i];

	emit_fill_buf(FC_SRC + off, fill_bytes, pattern);
	emit_barrier(0x20u, 0x20u, 0x01u);	/* BLT before BLT, WAIT_IDLE */
	emit_copy_buf(FC_SRC + off, FC_DST + off, copy_bytes);
	emit_fence_and_wait("fill_copy", 1000000u,
		GHCI_FENCE_FLAG_MEM_WRITE | GHCI_FENCE_FLAG_HOST_FLUSH);
	check_bytes("fill", FC_SRC, src);
	check_bytes("copy", FC_DST, dst);
}

static void fw_work()
{
	scene_a();
	scene_c();
	scene_d();
	scene_e();
	fw_fill_copy();
}

static void fw_irq()
{
	host_write(GHCI_REG_IRQ_STATUS, GHCI_IRQ_FENCE | GHCI_IRQ_FAULT | GHCI_IRQ_WATCHDOG |
		GHCI_IRQ_DISPLAY | GHCI_IRQ_HALTED);
	expect_reg("irq", GHCI_REG_IRQ_STATUS, 0u, GHCI_IRQ_FENCE);
	emit_fence_and_wait("irq", 1000000u, GHCI_FENCE_FLAG_MEM_WRITE | GHCI_FENCE_FLAG_IRQ);
	/* IRQ_FENCE follows the acknowledged fence write (9.1). */
	wait_reg("irq", GHCI_REG_IRQ_STATUS, GHCI_IRQ_FENCE, GHCI_IRQ_FENCE, 10000u);
	host_write(GHCI_REG_IRQ_STATUS, 0u);
	expect_reg("irq", GHCI_REG_IRQ_STATUS, GHCI_IRQ_FENCE, GHCI_IRQ_FENCE);
	host_write(GHCI_REG_IRQ_STATUS, GHCI_IRQ_FENCE);
	expect_reg("irq", GHCI_REG_IRQ_STATUS, 0u, GHCI_IRQ_FENCE);
}

static void fw_unknown()
{
	ring_push(0x00000139u);	/* reserved opcode 0x39, 1 dword */
	emit_fence(GHCI_FENCE_FLAG_MEM_WRITE);
	doorbell();
	wait_reg("unknown", GHCI_REG_STATUS, GHCI_STATUS_FAULTED, GHCI_STATUS_FAULTED, 200000u);
	expect_reg("unknown", GHCI_REG_FAULT_INFO, GHCI_FAULT_KIND_INVALID_OP, 0x0Fu);
	for (int i = 0; i < 20000; i++) tick();
	check_no_fence("unknown");
}

static void fw_reset_scene()
{
	fw_reset("reset");
	fw_start("reset");
	fw_run_ring("reset");
	setup_memory();
	emit_state();
	scene_a();
}

static void fw_watchdog()
{
	std::vector<uint8_t> gate;

	/* The firmware stays stopped: a command it executes waits at RPTR (4.3). */
	fw_reset("watchdog");
	gate = put_pattern(GATE_AREA, GATE_BYTES, 0x3Cu);
	host_write(GHCI_REG_WDT_CYCLES, 3000u);
	host_write(GHCI_REG_CTRL, GHCI_CTRL_RUN | GHCI_CTRL_WDT_EN);
	emit_fill_buf(GATE_AREA, GATE_BYTES, 0xDEADBEEFu);
	doorbell();
	wait_reg("watchdog", GHCI_REG_STATUS, GHCI_STATUS_FAULTED, GHCI_STATUS_FAULTED, 200000u);
	expect_reg("watchdog", GHCI_REG_FAULT_INFO, GHCI_FAULT_KIND_WATCHDOG, 0x0Fu);
	expect_reg("watchdog", GHCI_REG_RING_RPTR, 0u, 0xFFFFFFFFu);
	check_bytes("watchdog", GATE_AREA, gate);

	/* The reset recovers and drops the command. */
	fw_reset("watchdog");
	fw_start("watchdog");
	fw_run_ring("watchdog");
	check_bytes("watchdog", GATE_AREA, gate);
}

static void fw_load_start(uint32_t iwords, uint32_t dwords)
{
	host_write(GHCI_CPFW_IBASE, IMG_I);
	host_write(GHCI_CPFW_IWORDS, iwords);
	host_write(GHCI_CPFW_DBASE, IMG_D);
	host_write(GHCI_CPFW_DWORDS, dwords);
	host_write(GHCI_REG_CPFW_CTRL, GHCI_CPFW_CTRL_LOAD | GHCI_CPFW_CTRL_RUN);
}

/* Reads a $readmemh image of one word per line. */
static bool read_image(const char *path, uint32_t words, std::vector<uint32_t> &img)
{
	FILE *f = std::fopen(path, "r");
	uint32_t n = 0;

	img.assign(words, 0u);
	if (f != nullptr) {
		while (n < words && std::fscanf(f, "%x", &img[n]) == 1)
			n++;
		std::fclose(f);
	}
	if (n != words) {
		std::printf("FAIL %s [load]: %s: %u of %u words\n", test_name, path, n, words);
		errors++;
		return false;
	}
	return true;
}

static void fw_load()
{
	std::vector<uint32_t> imem, dmem;
	uint32_t changed = 0;

	/*
	 * An image of 64 words of zeros: the core faults at PC 0.  A load is taken
	 * with the ring stopped and the core stopped (the driver loads and starts
	 * the firmware with CTRL.RUN clear, 4.3).
	 */
	host_write(GHCI_REG_CTRL, 0u);
	wait_reg("load", GHCI_REG_STATUS, 0u, GHCI_STATUS_RUNNING, 10000u);
	host_write(GHCI_REG_CPFW_CTRL, 0u);
	wait_reg("load", GHCI_REG_CPFW_STATUS, GHCI_CPFW_STATUS_STOPPED, GHCI_CPFW_STATUS_STOPPED, 10000u);
	for (uint32_t i = 0; i < 64; i++)
		poke32(IMG_I + 4u * i, 0u);
	for (uint32_t i = 0; i < 16; i++)
		poke32(IMG_D + 4u * i, 0u);
	fw_load_start(64u, 16u);
	wait_reg("load", GHCI_REG_CPFW_STATUS, GHCI_CPFW_STATUS_READY | GHCI_CPFW_STATUS_FAULT,
		GHCI_CPFW_STATUS_READY | GHCI_CPFW_STATUS_FAULT, 200000u);
	wait_reg("load", GHCI_REG_FAULT_INFO, GHCI_FAULT_KIND_INVALID_OP, 0x0Fu, 10000u);
	expect_reg("load", GHCI_REG_FAULT_ADDR_LO, 0u, 0xFFFFFFFFu);
	fw_reset("load");

	/* The firmware's image from memory, its .data word one higher. */
	if (!read_image(FW_IMEM_HEX, FW_IMEM_WORDS, imem) || !read_image(FW_DMEM_HEX, FW_DMEM_WORDS, dmem))
		return;
	for (uint32_t &w : dmem) {
		if (w == FW_DATA_WORD) {
			w++;
			changed++;
		}
	}
	if (changed == 0) {
		std::printf("FAIL %s [load]: no .data word 0x%08x in %s\n", test_name, FW_DATA_WORD, FW_DMEM_HEX);
		errors++;
		return;
	}
	for (uint32_t i = 0; i < FW_IMEM_WORDS; i++)
		poke32(IMG_I + 4u * i, imem[i]);
	for (uint32_t i = 0; i < FW_DMEM_WORDS; i++)
		poke32(IMG_D + 4u * i, dmem[i]);
	fw_load_start(FW_IMEM_WORDS, FW_DMEM_WORDS);
	if (!wait_reg("load", GHCI_REG_CPFW_STATUS, FW_STATUS_IDLE, 0xFF0Bu, 8000000u))
		return;
	expect_reg("load", GHCI_REG_CPFW_VERSION, FW_VERSION_VALUE, 0xFFFFFFFFu);
	expect_reg("load", GHCI_CPFW_MBOX(3), FW_DATA_WORD + 1u, 0xFFFFFFFFu);

	/* The loaded firmware runs scene C; its results start cleared. */
	fw_run_ring("load");
	setup_memory();
	emit_state();
	for (uint32_t i = 0; i < 4; i++)
		poke32(CS_OUT + (i << 2), 0u);
	scene_c();
}

static void fw_halt()
{
	std::vector<uint8_t> gate = put_pattern(GATE_AREA, GATE_BYTES, 0x5Eu);
	const uint32_t fill = 0x600DF111u;
	uint32_t rptr;

	host_write(GHCI_REG_CTRL, GHCI_CTRL_RUN | GHCI_CTRL_HALT);
	wait_reg("halt", GHCI_REG_STATUS, GHCI_STATUS_HALTED, GHCI_STATUS_HALTED, 200000u);
	expect_reg("halt", GHCI_REG_STATUS, GHCI_STATUS_HALTED,
		GHCI_STATUS_RUNNING | GHCI_STATUS_HALTED | GHCI_STATUS_FAULTED);

	rptr = host_read(GHCI_REG_RING_RPTR);
	emit_fill_buf(GATE_AREA, GATE_BYTES, fill);
	emit_fence(GHCI_FENCE_FLAG_MEM_WRITE | GHCI_FENCE_FLAG_HOST_FLUSH);
	doorbell();
	for (int i = 0; i < 20000; i++) tick();
	check_no_fence("halt");
	check_bytes("halt", GATE_AREA, gate);
	expect_reg("halt", GHCI_REG_RING_RPTR, rptr, 0xFFFFFFFFu);
	expect_reg("halt", GHCI_REG_STATUS, GHCI_STATUS_HALTED, GHCI_STATUS_HALTED);

	host_write(GHCI_REG_CTRL, GHCI_CTRL_RUN);
	wait_fence("halt", 1000000u);
	for (uint32_t i = 0; i < GATE_BYTES; i++)
		gate[i] = (uint8_t)(fill >> (8u * (i & 3u)));
	check_bytes("halt", GATE_AREA, gate);
	expect_reg("halt", GHCI_REG_STATUS, 0u, GHCI_STATUS_HALTED | GHCI_STATUS_FAULTED);
}

/* Runs one section and prints its PASS line. */
static void fw_section(const char *name, void (*section)())
{
	unsigned e0 = errors;
	uint64_t c0 = cycles;
	auto t0 = std::chrono::steady_clock::now();

	section();
	double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
	std::printf("INFO %s.%s: cycles=%llu seconds=%.0f errors=%u\n", test_name, name,
		(unsigned long long)(cycles - c0), sec, errors - e0);
	if (errors == e0)
		std::printf("PASS %s.%s\n", test_name, name);
	else
		std::printf("FAIL %s.%s\n", test_name, name);
	std::fflush(stdout);
}

static void run_fw()
{
	static const struct {
		const char *name;
		void (*section)();
	} sections[] = {
		{"work", fw_work},
		{"irq", fw_irq},
		{"unknown", fw_unknown},
		{"reset", fw_reset_scene},
		{"watchdog", fw_watchdog},
		{"load", fw_load},
		{"halt", fw_halt},
	};

	fw_section("boot", fw_boot);
	setup_memory();
	setup_ring();
	emit_state();
	for (const auto &sec : sections)
		if (run_sec(sec.name))
			fw_section(sec.name, sec.section);
}

/* The busy monitor's result and the test's last line. */
static int finish()
{
	std::printf("INFO BUSY_GAP_MON: checked_cycs=%llu gaps=%llu draws=%llu prims=%llu vl=%llu fl=%llu cs=%llu ar=%llu aw=%llu pend={d=%d p=%d v=%d f=%d c=%d}\n",
		(unsigned long long)busy_chk_cycs, (unsigned long long)busy_gap_cnt,
		(unsigned long long)tot_draws, (unsigned long long)tot_prims,
		(unsigned long long)tot_vl, (unsigned long long)tot_fl, (unsigned long long)tot_cs,
		(unsigned long long)tot_ar, (unsigned long long)tot_aw,
		pend_draw, pend_prim, pend_vtx_w, pend_frag_w, pend_cs_w);
	if (busy_gap_cnt != 0) errors += (unsigned)busy_gap_cnt;

	if (errors != 0) {
		std::printf("FAIL %s: %u errors\n", test_name, errors);
		return 1;
	}
	std::printf("PASS %s (total_cycles=%llu slow_mem=%d)\n",
		test_name, (unsigned long long)cycles, (int)slow_mem);
	return 0;
}

int main(int argc, char **argv)
{
	for (int i = 1; i < argc; i++) {
		if (std::strcmp(argv[i], "--slow") == 0) slow_mem = true;
		else if (std::strcmp(argv[i], "--fw") == 0) { fw_mode = true; test_name = "atg_top_fw"; }
		else if (std::strncmp(argv[i], "--only=", 7) == 0) only_case = argv[i] + 7;
	}

	Verilated::commandArgs(argc, argv);
	top = new Vatg_top;
	top->rst_n = 0; top->mem_ready = 1; top->scl_i = 1; top->sda_i = 1;
	for (int i = 0; i < 8; i++) tick();
	top->rst_n = 1;
	for (int i = 0; i < 16; i++) tick();
	if (fw_mode) {
		run_fw();
		return finish();
	}
	if (!start_cpfw()) { std::printf("FAIL atg_top_lc_order: CPFW init\n"); return 1; }
	std::printf("INFO CPFW ready at cyc=%llu (slow_mem=%d, rd_lat=%s, wr_lat=%s, bp=%s)\n",
		(unsigned long long)cycles, (int)slow_mem,
		slow_mem ? "24..36" : "0", slow_mem ? "16..24" : "0", slow_mem ? "50%" : "0%");

	setup_memory();
	setup_ring();
	emit_state();

	if (run_sec("A"))
		scene_a();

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

	if (run_sec("C"))
		scene_c();

	if (run_sec("D"))
		scene_d();

	if (run_sec("E"))
		scene_e();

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

	return finish();
}
