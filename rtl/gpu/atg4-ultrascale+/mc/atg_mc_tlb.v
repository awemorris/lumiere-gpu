/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_tlb: Unified L1 TLB and non-blocking Miss Queue at the entry of atg_mc.
 *
 * Receives assembled requests from asm_a (a_full, a_head, a_data, a_ap) and
 * forwards translated physical requests to atg_mc_prot (o_valid, o_head,
 * o_data, o_ap, o_take) or synthetic fault responses on translation/permission
 * errors (o_fault_err).
 *
 * Rules (spec/atg4.md §4.2):
 *   - Physical requests (!virt) bypass the L1 TLB and miss queue immediately
 *     and never wait behind virtual requests.
 *   - Virtual requests (virt) look up the unified L1 TLB (SETS x WAYS).
 *     Hits with valid permissions translate in 1 cycle with zero slot cost.
 *     Permission violations on L1 hits are forwarded to the MMU over the
 *     miss channel so the mailbox -> MC fault -> unit error order holds.
 *   - Misses enqueue into the Miss Queue (MQ_DEPTH entries); subsequent hits
 *     to other pages proceed out-of-order, while same-{client, session, vpn}
 *     order is preserved.
 *   - Coalesces concurrent misses to the same {session, vpn} into one MMU
 *     translation request.
 *   - On tlb_flush (all or per-session), invalidates matching L1 TLB entries
 *     and marks in-flight miss requests stale so they re-query after reply.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_tlb #(
	parameter ADDR_W = 40,
	parameter VA_BITS = 32,
	parameter PA_BITS = 40,
	parameter LINE_BYTES = 64,
	parameter LINE_SHIFT = 6,
	parameter VRAM_AW = 40,
	parameter RW = 3,
	parameter SETS = 16,
	parameter WAYS = 4,
	parameter MQ_DEPTH = 8
) (
	input wire clk,
	input wire rst_n,
	input wire flush,

	/* Assembled request from asm_a */
	input wire a_full,
	input wire [LINE_BYTES*8-1:0] a_head,
	input wire [LINE_BYTES*8-1:0] a_data,
	input wire a_ap,
	output wire a_take,

	/* Aperture bounds for physical PA check after translation */
	input wire [ADDR_W-1:0] aperture_base,
	input wire [ADDR_W-1:0] aperture_limit,

	/* Downstream to atg_mc_prot (grant) */
	output wire o_valid,
	output wire [LINE_BYTES*8-1:0] o_head,
	output wire [LINE_BYTES*8-1:0] o_data,
	output wire o_ap,
	output wire o_tlb_fault,
	input wire o_take,

	/* Miss / permission-fault channel to/from MMU (message a) */
	output reg mmu_req_valid,
	output reg [3:0] mmu_req_session,
	output reg [VA_BITS-1:0] mmu_req_va,
	output reg [1:0] mmu_req_type,
	output reg [7:0] mmu_req_client,
	output reg mmu_req_perm_viol,
	input wire mmu_req_ready,
	input wire mmu_rsp_valid,
	input wire [PA_BITS-12-1:0] mmu_rsp_ppn,
	input wire [5:0] mmu_rsp_flags,
	input wire mmu_rsp_coherent,
	input wire mmu_rsp_fault,

	/* TLB flush from MMU (message c) */
	input wire tlb_flush_valid,
	input wire tlb_flush_all,
	input wire [3:0] tlb_flush_session,
	output reg tlb_flush_done,

	output wire tlb_idle
);
	localparam LINE_BITS = LINE_BYTES * 8;
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LAW = VRAM_AW - LINE_SHIFT;
	localparam HW = 20 + RW + LAW + LINE_BYTES + 7;
	localparam EXTHW = HW + 10;
	localparam VPN_W = VA_BITS - 12;
	localparam PPN_W = PA_BITS - 12;
	localparam PG_OFF_BITS = 12 - LINE_SHIFT;
	localparam SET_W = $clog2(SETS);
	localparam WAY_W = $clog2(WAYS);

	/* Extract fields from incoming asm_a header */
	wire        a_write     = a_head[1];
	wire [7:0]  a_client    = a_head[12 +: 8];
	wire [LAW-1:0] a_line_lo = a_head[20 + RW +: LAW];
	wire [VPN_W-1:0] a_vpn  = a_line_lo[PG_OFF_BITS +: VPN_W];
	wire [3:0]  a_session   = a_head[EXTHW +: 4];
	wire [1:0]  a_exec_type = a_head[EXTHW + 4 +: 2];
	wire        a_virt      = a_head[EXTHW + 8];
	wire [SET_W-1:0] a_set  = a_vpn[SET_W-1:0];

	/* L1 TLB storage: SETS x WAYS */
	reg               tlb_v     [0:SETS-1][0:WAYS-1];
	reg [3:0]         tlb_sess  [0:SETS-1][0:WAYS-1];
	reg [VPN_W-1:0]   tlb_vpn   [0:SETS-1][0:WAYS-1];
	reg [PPN_W-1:0]   tlb_ppn   [0:SETS-1][0:WAYS-1];
	reg [5:0]         tlb_flags [0:SETS-1][0:WAYS-1]; /* [0]=V/R, [1]=W, [2]=X */
	reg               tlb_coh   [0:SETS-1][0:WAYS-1];
	reg [WAY_W-1:0]   tlb_repl  [0:SETS-1];

	/* Combinational L1 TLB lookup for incoming virtual request */
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *) wire [WAYS-1:0] l1_way_hit;
`else
	wire [WAYS-1:0]         l1_way_hit;
`endif
	wire [WAYS*PPN_W-1:0]   l1_way_ppn;
	wire [WAYS*6-1:0]       l1_way_flags;
	wire [WAYS-1:0]         l1_way_coh;
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire [WAYS-1:0]         l1_way_perm_ok;
`endif
	genvar gw;
	generate
	for (gw = 0; gw < WAYS; gw = gw + 1) begin : g_l1_lk
`ifdef SYNTH_KINTEX_ULTRASCALE
		if (SETS == 16) begin : g_l1_4x4
			wire [3:0] sess_bank_hit_w;
			wire [3:0] vpn_bank_hit_w;
			genvar gb;
			for (gb = 0; gb < 4; gb = gb + 1) begin : g_bank
				wire [3:0] b_set_w = {gb[1:0], a_set[1:0]};
				assign sess_bank_hit_w[gb] = tlb_v[b_set_w][gw] &&
					(tlb_sess[b_set_w][gw] == a_session);
				assign vpn_bank_hit_w[gb] =
					(tlb_vpn[b_set_w][gw][VPN_W-1:SET_W] == a_vpn[VPN_W-1:SET_W]);
			end
			assign l1_way_hit[gw] = sess_bank_hit_w[a_set[3:2]] && vpn_bank_hit_w[a_set[3:2]];
		end else begin : g_l1_gen
			assign l1_way_hit[gw] = tlb_v[a_set][gw] && (tlb_sess[a_set][gw] == a_session) && (tlb_vpn[a_set][gw] == a_vpn);
		end
		assign l1_way_perm_ok[gw] = tlb_flags[a_set][gw][0] &&
			(!a_write || tlb_flags[a_set][gw][1]) &&
			((a_exec_type != 2'b10) || tlb_flags[a_set][gw][2]);
`else
		assign l1_way_hit[gw] = tlb_v[a_set][gw] && (tlb_sess[a_set][gw] == a_session) && (tlb_vpn[a_set][gw] == a_vpn);
`endif
		assign l1_way_ppn[gw*PPN_W +: PPN_W] = l1_way_hit[gw] ? tlb_ppn[a_set][gw] : {PPN_W{1'b0}};
		assign l1_way_flags[gw*6 +: 6] = l1_way_hit[gw] ? tlb_flags[a_set][gw] : 6'd0;
		assign l1_way_coh[gw] = l1_way_hit[gw] ? tlb_coh[a_set][gw] : 1'b0;
	end
	endgenerate

	wire              l1_hit = |l1_way_hit;
	reg [PPN_W-1:0]   l1_ppn;
	reg [5:0]         l1_flags;
	wire              l1_coh = |l1_way_coh;
	integer lw;
	always @(*) begin
		l1_ppn   = {PPN_W{1'b0}};
		l1_flags = 6'd0;
		for (lw = 0; lw < WAYS; lw = lw + 1) begin
			l1_ppn   = l1_ppn | l1_way_ppn[lw*PPN_W +: PPN_W];
			l1_flags = l1_flags | l1_way_flags[lw*6 +: 6];
		end
	end

`ifdef SYNTH_KINTEX_ULTRASCALE
	wire a_perm_ok = |(l1_way_hit & l1_way_perm_ok);
`else
	wire a_perm_ok = l1_flags[0] &&
		(!a_write || l1_flags[1]) &&
		((a_exec_type != 2'b10) || l1_flags[2]);
`endif

	/* Miss Queue */
	localparam [1:0] MQ_EMPTY = 2'd0, MQ_WAIT = 2'd1, MQ_ASKED = 2'd2, MQ_READY = 2'd3;
	reg [1:0]            mq_st     [0:MQ_DEPTH-1];
	reg [LINE_BITS-1:0]  mq_head   [0:MQ_DEPTH-1];
	reg [LINE_BITS-1:0]  mq_data   [0:MQ_DEPTH-1];
	reg [PPN_W-1:0]      mq_ppn    [0:MQ_DEPTH-1];
	reg                  mq_coh    [0:MQ_DEPTH-1];
	reg                  mq_fault  [0:MQ_DEPTH-1];
	reg                  mq_stale  [0:MQ_DEPTH-1];
	reg                  mq_pviol  [0:MQ_DEPTH-1];
	/* Age matrix for strict FIFO ordering: mq_older[i][j] == 1 means i arrived before j */
	reg [MQ_DEPTH-1:0]   mq_older  [0:MQ_DEPTH-1];
	reg [MQ_DEPTH-1:0]   mq_active_r;
	reg                  tlb_mq_empty_r;
	reg                  mq_ready_v_r;

	/* Per-entry status & key match vectors (avoids unpacked array @* warnings) */
	wire [MQ_DEPTH-1:0] mq_free_vec, mq_same_vec, mq_ready_vec, mq_wait_vec, mq_asked_vec, mq_active_vec;
	wire [MQ_DEPTH-1:0] mq_ready_oldest, mq_wait_oldest;
	genvar gm, gj;
	generate
	for (gm = 0; gm < MQ_DEPTH; gm = gm + 1) begin : g_mq_vec
		wire [MQ_DEPTH-1:0] older_ready_col;
		wire [MQ_DEPTH-1:0] older_wait_col;
		for (gj = 0; gj < MQ_DEPTH; gj = gj + 1) begin : g_mq_age
			assign older_ready_col[gj] = (gj != gm) && mq_ready_vec[gj] && mq_older[gj][gm];
			assign older_wait_col[gj]  = (gj != gm) && mq_wait_vec[gj]  && mq_older[gj][gm];
		end
		assign mq_active_vec[gm] = (mq_st[gm] != MQ_EMPTY);
		assign mq_free_vec[gm]   = (mq_st[gm] == MQ_EMPTY);
		assign mq_ready_vec[gm]  = (mq_st[gm] == MQ_READY);
		assign mq_wait_vec[gm]   = (mq_st[gm] == MQ_WAIT);
		assign mq_asked_vec[gm]  = (mq_st[gm] == MQ_ASKED);
		assign mq_ready_oldest[gm] = mq_ready_vec[gm] && !(|older_ready_col);
		assign mq_wait_oldest[gm]  = mq_wait_vec[gm]  && !(|older_wait_col);
		assign mq_same_vec[gm]   = mq_active_vec[gm] &&
			(mq_head[gm][12 +: 8] == a_client) &&
			(mq_head[gm][EXTHW +: 4] == a_session) &&
			(mq_head[gm][20 + RW + PG_OFF_BITS +: VPN_W] == a_vpn);
	end
	endgenerate

	wire a_same_page_in_mq = |mq_same_vec;
	wire mq_has_free = |mq_free_vec;
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 16 *) wire mq_ready_v = mq_ready_v_r;
`else
	wire mq_ready_v = |mq_ready_vec;
`endif
	wire mq_wait_v = |mq_wait_vec;
	wire mmu_in_flight = |mq_asked_vec;

	reg [$clog2(MQ_DEPTH)-1:0] mq_free_idx;
	reg [$clog2(MQ_DEPTH)-1:0] mq_ready_idx;
	reg [$clog2(MQ_DEPTH)-1:0] mq_wait_idx;
	integer mi;
	always @(*) begin
		mq_free_idx  = {$clog2(MQ_DEPTH){1'b0}};
		mq_ready_idx = {$clog2(MQ_DEPTH){1'b0}};
		mq_wait_idx  = {$clog2(MQ_DEPTH){1'b0}};
		for (mi = MQ_DEPTH - 1; mi >= 0; mi = mi - 1) begin
			if (mq_free_vec[mi])     mq_free_idx  = mi[$clog2(MQ_DEPTH)-1:0];
			if (mq_ready_oldest[mi]) mq_ready_idx = mi[$clog2(MQ_DEPTH)-1:0];
			if (mq_wait_oldest[mi])  mq_wait_idx  = mi[$clog2(MQ_DEPTH)-1:0];
		end
	end

	/* Translate head helper: replace VPN with PPN and set coherent/nocache bit */
	function [LINE_BITS-1:0] patch_head;
		input [LINE_BITS-1:0] h_in;
		input [PPN_W-1:0] ppn_in;
		input coh_in;
		begin
			patch_head = h_in;
			patch_head[20 + RW + PG_OFF_BITS +: PPN_W] = ppn_in;
			patch_head[EXTHW + 6] = h_in[EXTHW + 6] | coh_in;
		end
	endfunction

	wire [LINE_BITS-1:0] a_hit_head = patch_head(a_head, l1_ppn, l1_coh);
	wire [LINE_BITS-1:0] mq_out_head = patch_head(mq_head[mq_ready_idx], mq_ppn[mq_ready_idx], mq_coh[mq_ready_idx]);

	/* Physical aperture check after translation */
	localparam PAD_W = LA_W - LAW;
	wire [LA_W-1:0] a_hit_line = (LA_W > LAW) ? {{PAD_W{1'b0}}, a_hit_head[20 + RW +: LAW]} : a_hit_head[20 + RW +: LA_W];
	wire [LA_W-1:0] mq_out_line = (LA_W > LAW) ? {{PAD_W{1'b0}}, mq_out_head[20 + RW +: LAW]} : mq_out_head[20 + RW +: LA_W];
	wire a_hit_ap, mq_out_ap;
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire [WAYS-1:0] l1_way_ap_ok;
	genvar gw_ap;
	generate
		for (gw_ap = 0; gw_ap < WAYS; gw_ap = gw_ap + 1) begin : g_l1_ap
			wire [LAW-1:0] w_hit_line_lo = {tlb_ppn[a_set][gw_ap], a_line_lo[PG_OFF_BITS-1:0]};
			wire [LA_W-1:0] w_hit_line = (LA_W > LAW) ? {{PAD_W{1'b0}}, w_hit_line_lo} : w_hit_line_lo[LA_W-1:0];
			atg_mc_aper #(.ADDR_W(ADDR_W), .LINE_SHIFT(LINE_SHIFT)) u_aper_hit_w (
				.line(w_hit_line), .base(aperture_base), .limit(aperture_limit), .ok(l1_way_ap_ok[gw_ap])
			);
		end
	endgenerate
	assign a_hit_ap = |(l1_way_hit & l1_way_ap_ok);
	wire unused_a_hit_line = &{1'b0, a_hit_line};
`else
	atg_mc_aper #(.ADDR_W(ADDR_W), .LINE_SHIFT(LINE_SHIFT)) u_aper_hit (
		.line(a_hit_line), .base(aperture_base), .limit(aperture_limit), .ok(a_hit_ap)
	);
`endif
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire [MQ_DEPTH-1:0] mq_ap_ok_v;
	genvar gmq;
	generate
		for (gmq = 0; gmq < MQ_DEPTH; gmq = gmq + 1) begin : g_mq_ap
			wire [LINE_BITS-1:0] mq_h_g = patch_head(mq_head[gmq], mq_ppn[gmq], mq_coh[gmq]);
			wire [LA_W-1:0] mq_l_g = (LA_W > LAW) ? {{PAD_W{1'b0}}, mq_h_g[20 + RW +: LAW]} : mq_h_g[20 + RW +: LA_W];
			atg_mc_aper #(.ADDR_W(ADDR_W), .LINE_SHIFT(LINE_SHIFT)) u_aper_mq_g (
				.line(mq_l_g), .base(aperture_base), .limit(aperture_limit), .ok(mq_ap_ok_v[gmq])
			);
		end
	endgenerate
	assign mq_out_ap = mq_ap_ok_v[mq_ready_idx];
	wire unused_mq_out_line = &{1'b0, mq_out_line};
`else
	atg_mc_aper #(.ADDR_W(ADDR_W), .LINE_SHIFT(LINE_SHIFT)) u_aper_mq (
		.line(mq_out_line), .base(aperture_base), .limit(aperture_limit), .ok(mq_out_ap)
	);
`endif

	/* Arbitration to downstream grant:
	 * 1. Physical request from asm_a (!a_virt) always has priority (never waits behind VA misses).
	 * 2. Ready entry from Miss Queue.
	 * 3. Direct L1 TLB hit from asm_a (if not blocked by same-page order in MQ).
	 */
	wire a_phys_req  = a_full && !a_virt;
	wire a_v_hit_ok  = a_full && a_virt && l1_hit && a_perm_ok && !a_same_page_in_mq && !tlb_flush_valid;
	wire a_v_enqueue = a_full && a_virt && !a_v_hit_ok && mq_has_free;

	assign o_valid     = a_phys_req ? 1'b1 : (mq_ready_v ? 1'b1 : a_v_hit_ok);
	assign o_head      = a_phys_req ? a_head : (mq_ready_v ? mq_out_head : a_hit_head);
	assign o_data      = a_phys_req ? a_data : (mq_ready_v ? mq_data[mq_ready_idx] : a_data);
	assign o_ap        = a_phys_req ? a_ap : (mq_ready_v ? mq_out_ap : a_hit_ap);
	assign o_tlb_fault = (!a_phys_req && mq_ready_v) ? mq_fault[mq_ready_idx] : 1'b0;

	wire take_phys    = a_phys_req && o_take;
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 16 *) wire take_mq = !a_phys_req && mq_ready_v && o_take;
`else
	wire take_mq      = !a_phys_req && mq_ready_v && o_take;
`endif
	wire take_v_hit   = !a_phys_req && !mq_ready_v && a_v_hit_ok && o_take;
	wire take_v_enq   = a_v_enqueue;
	assign a_take     = take_phys || take_v_hit || take_v_enq;

	/* L1 TLB & Miss Queue sequential state */
	reg [$clog2(MQ_DEPTH)-1:0] ask_idx_r;
	integer si, wi;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			for (si = 0; si < SETS; si = si + 1) begin
				tlb_repl[si] <= {WAY_W{1'b0}};
				for (wi = 0; wi < WAYS; wi = wi + 1) begin
					tlb_v[si][wi]     <= 1'b0;
					tlb_sess[si][wi]  <= 4'd0;
					tlb_vpn[si][wi]   <= {VPN_W{1'b0}};
					tlb_ppn[si][wi]   <= {PPN_W{1'b0}};
					tlb_flags[si][wi] <= 6'd0;
					tlb_coh[si][wi]   <= 1'b0;
				end
			end
			for (mi = 0; mi < MQ_DEPTH; mi = mi + 1) begin
				mq_st[mi]    <= MQ_EMPTY;
				mq_head[mi]  <= {LINE_BITS{1'b0}};
				mq_data[mi]  <= {LINE_BITS{1'b0}};
				mq_ppn[mi]   <= {PPN_W{1'b0}};
				mq_coh[mi]   <= 1'b0;
				mq_fault[mi] <= 1'b0;
				mq_stale[mi] <= 1'b0;
				mq_pviol[mi] <= 1'b0;
				mq_older[mi] <= {MQ_DEPTH{1'b0}};
			end
			mmu_req_valid     <= 1'b0;
			mmu_req_session   <= 4'd0;
			mmu_req_va        <= {VA_BITS{1'b0}};
			mmu_req_type      <= 2'd0;
			mmu_req_client    <= 8'd0;
			mmu_req_perm_viol <= 1'b0;
			tlb_flush_done    <= 1'b0;
			ask_idx_r         <= {$clog2(MQ_DEPTH){1'b0}};
			mq_active_r       <= {MQ_DEPTH{1'b0}};
			tlb_mq_empty_r    <= 1'b1;
			mq_ready_v_r      <= 1'b0;
		end else if (flush) begin
			for (mi = 0; mi < MQ_DEPTH; mi = mi + 1) begin
				mq_st[mi]    <= MQ_EMPTY;
				mq_stale[mi] <= 1'b0;
				mq_older[mi] <= {MQ_DEPTH{1'b0}};
			end
			mmu_req_valid  <= 1'b0;
			tlb_flush_done <= 1'b0;
			mq_active_r    <= {MQ_DEPTH{1'b0}};
			tlb_mq_empty_r <= 1'b1;
			mq_ready_v_r   <= 1'b0;
		end else begin
			tlb_flush_done <= 1'b0;

			/* 1. TLB flush handling */
			if (tlb_flush_valid) begin
				for (si = 0; si < SETS; si = si + 1)
					for (wi = 0; wi < WAYS; wi = wi + 1)
						if (tlb_flush_all || (tlb_sess[si][wi] == tlb_flush_session))
							tlb_v[si][wi] <= 1'b0;
				for (mi = 0; mi < MQ_DEPTH; mi = mi + 1)
					if (mq_st[mi] != MQ_EMPTY)
						mq_stale[mi] <= 1'b1;
				tlb_flush_done <= 1'b1;
			end

			/* 2. Drain completed MQ entry */
			for (mi = 0; mi < MQ_DEPTH; mi = mi + 1) begin
				if (!a_phys_req && o_take && mq_ready_oldest[mi]) begin
					mq_st[mi]       <= MQ_EMPTY;
					mq_active_r[mi] <= 1'b0;
				end
			end
			if (take_mq) begin
				mq_ready_v_r <= |(mq_ready_vec & ~mq_ready_oldest);
				mq_older[mq_ready_idx] <= {MQ_DEPTH{1'b0}};
				for (mi = 0; mi < MQ_DEPTH; mi = mi + 1)
					mq_older[mi][mq_ready_idx] <= 1'b0;
			end

			/* 3. Enqueue virtual miss / ordered request */
			if (take_v_enq) begin
				mq_st[mq_free_idx]       <= MQ_WAIT;
				mq_active_r[mq_free_idx] <= 1'b1;
				tlb_mq_empty_r           <= 1'b0;
				mq_head[mq_free_idx]  <= a_head;
				mq_data[mq_free_idx]  <= a_data;
				mq_stale[mq_free_idx] <= 1'b0;
				mq_pviol[mq_free_idx] <= l1_hit && !a_perm_ok;
				mq_older[mq_free_idx] <= {MQ_DEPTH{1'b0}};
				for (mi = 0; mi < MQ_DEPTH; mi = mi + 1)
					mq_older[mi][mq_free_idx] <= mq_active_vec[mi] && !(take_mq && (mi == mq_ready_idx));
			end else if (take_mq) begin
				tlb_mq_empty_r <= ~(|(mq_active_r & ~mq_ready_oldest));
			end

			/* 4. Launch next MQ_WAIT to MMU if channel idle */
			if (mmu_req_valid && mmu_req_ready)
				mmu_req_valid <= 1'b0;
			if (!mmu_req_valid && !mmu_in_flight && mq_wait_v && !tlb_flush_valid) begin
				mmu_req_valid     <= 1'b1;
				mmu_req_session   <= mq_head[mq_wait_idx][EXTHW +: 4];
				mmu_req_va        <= {mq_head[mq_wait_idx][20 + RW + PG_OFF_BITS +: VPN_W], 12'd0};
				mmu_req_type      <= mq_head[mq_wait_idx][EXTHW + 4 +: 2];
				mmu_req_client    <= mq_head[mq_wait_idx][12 +: 8];
				mmu_req_perm_viol <= mq_pviol[mq_wait_idx];
				mq_st[mq_wait_idx] <= MQ_ASKED;
				ask_idx_r         <= mq_wait_idx;
			end

			/* 5. Receive MMU response */
			if (mmu_rsp_valid) begin
				if (mq_st[ask_idx_r] == MQ_ASKED) begin
					if (mq_stale[ask_idx_r]) begin
						/* Flush happened while in flight: re-ask */
						mq_st[ask_idx_r]    <= MQ_WAIT;
						mq_stale[ask_idx_r] <= 1'b0;
					end else begin
						mq_ready_v_r <= 1'b1;
						/* Update L1 TLB on non-fault translation */
						if (!mmu_rsp_fault && !tlb_flush_valid) begin : g_tlb_fill
							reg [SET_W-1:0] fset;
							reg [VPN_W-1:0] fvpn;
							reg [3:0] fsess;
							fset  = mq_head[ask_idx_r][20 + RW + PG_OFF_BITS +: SET_W];
							fvpn  = mq_head[ask_idx_r][20 + RW + PG_OFF_BITS +: VPN_W];
							fsess = mq_head[ask_idx_r][EXTHW +: 4];
							tlb_v[fset][tlb_repl[fset]]     <= 1'b1;
							tlb_sess[fset][tlb_repl[fset]]  <= fsess;
							tlb_vpn[fset][tlb_repl[fset]]   <= fvpn;
							tlb_ppn[fset][tlb_repl[fset]]   <= mmu_rsp_ppn;
							tlb_flags[fset][tlb_repl[fset]] <= mmu_rsp_flags;
							tlb_coh[fset][tlb_repl[fset]]   <= mmu_rsp_coherent;
							case (tlb_repl[fset])
							2'd0: tlb_repl[fset] <= 2'd1;
							2'd1: tlb_repl[fset] <= 2'd2;
							2'd2: tlb_repl[fset] <= 2'd3;
							default: tlb_repl[fset] <= 2'd0;
							endcase
						end
						/* Complete ask_idx_r and any coalesced MQ_WAIT entries for the same {session, vpn} */
						for (mi = 0; mi < MQ_DEPTH; mi = mi + 1) begin
							if ((mi == ask_idx_r) ||
							    ((mq_st[mi] == MQ_WAIT) && !mq_stale[mi] && !mq_pviol[mi] &&
							     (mq_head[mi][EXTHW +: 4] == mq_head[ask_idx_r][EXTHW +: 4]) &&
							     (mq_head[mi][20 + RW + PG_OFF_BITS +: VPN_W] == mq_head[ask_idx_r][20 + RW + PG_OFF_BITS +: VPN_W]))) begin
								mq_st[mi]    <= MQ_READY;
								mq_ppn[mi]   <= mmu_rsp_ppn;
								mq_coh[mi]   <= mmu_rsp_coherent;
								mq_fault[mi] <= mmu_rsp_fault;
							end
						end
					end
				end
			end
		end
	end

	assign tlb_idle = tlb_mq_empty_r && !mmu_req_valid;

	wire unused_ok = &{1'b0, mq_head[0], mq_data[0]};
endmodule

`default_nettype wire
