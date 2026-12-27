/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_pt: the post-transform buffer (PT) of the SU: vertex warps' exp
 * of the position (0x000-0x003) and the varyings (0x010 + k) land in the
 * vertex entry base + lane, RX reads it back word by word; the allocator
 * hands out 32-entry blocks to vertex warps.
 *
 * Storage: NPHYS banks (bank = entry mod NPHYS, so one lane group writes
 * one word into each bank), WPV = 4 + VARY_WORDS words per entry, read
 * data registered with 3-cycle latency (pt_rdata valid 3 cycles after pt_rd:
 * address register -> BRAM synchronous read -> output pipeline register).
 *
 * Allocator: each block counts its entries in use.
 * pt_take (with the warp's slot pt_warp) takes the lowest block whose
 * count is 0 and sets 32; vl_go returns the entries of the lanes outside
 * vl_mask (also for vl_mask 0); pt_free returns one entry.  pt_done[b]:
 * the vertex warp that took block b has ended (its exports are in), so RX
 * may read the block's primitives.  See spec/gpu/su/atg_su_pt.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_pt #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS) (1 for NPHYS 32) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W) */
	parameter PT_ENTRIES = 64,	/* PT vertices: a multiple of 32, at most 256 */
	parameter VARY_WORDS = 16,	/* Varying words per vertex, at most 64 (KC705 64) */
	parameter SHARED_PT = 0		/* 0: local inside SU; 1: Spine PT driven by pt_exp_* */
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	/* Issued instruction (from atg_su_opd; only exp of vertex warps is taken) */
	input wire x_valid,
	input wire [WARP_W-1:0] x_warp,
	input wire [GRP_W-1:0] x_grp,
	input wire [UOP_W-1:0] x_uop,
	input wire [NPHYS*32-1:0] x_b,
	input wire [2*NPHYS-1:0] x_mask,
	input wire [31:0] x_info,
	/* Shared Spine stream input (used when SHARED_PT != 0) */
	input wire pt_exp_valid,
	output wire pt_exp_ready,
	input wire pt_exp_end,
	input wire [2:0] pt_exp_blk,
	input wire [GRP_W-1:0] pt_exp_grp,
	input wire [6:0] pt_exp_word,
	input wire [NPHYS-1:0] pt_exp_mask,
	input wire [NPHYS*32-1:0] pt_exp_data,
	/* PT read port (atg_rx) */
	input wire pt_rd,
	input wire [7:0] pt_idx,
	input wire [6:0] pt_word,
	output wire [31:0] pt_rdata,
	input wire pt_free,
	input wire [7:0] pt_free_idx,
	/* Allocation (atg_su_sched, the VF) */
	output wire pt_ok,
	input wire pt_take,
	input wire [WARP_W-1:0] pt_warp,
	output wire [7:0] pt_base,
	input wire vl_go,
	input wire [31:0] vl_mask,
	output wire [7:0] pt_done,
	/* Warp ends (atg_su_exec) */
	input wire wc_end,
	input wire [WARP_W-1:0] wc_warp,
	/* Session protection: clear the table (the unit idle), one word per cycle */
	input wire scrub,
	output wire scrub_busy
);
`include "atg_su_uop.vh"

	localparam NB = PT_ENTRIES / 32;	/* blocks */
	localparam BW = NB > 1 ? $clog2(NB) : 1;
	localparam WPV = 4 + VARY_WORDS;	/* words per entry */
	localparam ROWS = PT_ENTRIES / NPHYS;	/* entries per bank */
	localparam G = 32 / NPHYS;	/* lane groups per warp (= rows per block per bank) */
	localparam DEPTH = ROWS * WPV;
	localparam AW = $clog2(DEPTH);
	localparam G_W = $clog2(G);	/* G is a power of two: block G + group are disjoint bits */
	localparam PT_IW = $clog2(PT_ENTRIES);
	/* verilator lint_off WIDTHTRUNC */
	localparam [7:0] WPV_V = WPV;
	/* verilator lint_on WIDTHTRUNC */

	/* ---- The exp writes of vertex warps. */
	wire rst_p = !rst_n;
	wire scrub_i = scrub;
	wire vl_go_pt = vl_go;
	wire vl_go_p4 = vl_go;
	wire [31:0] vl_mask_pt = vl_mask;
	wire [31:0] tgt = x_uop[ATG_UOP_IMM +: 32];
	wire is_pos, is_var, is_hdr;
	wire [31:0] wword;
	wire [31:0] wrow;
	wire wr;
	wire [NPHYS-1:0] wr_mask_eff;
	wire [NPHYS*32-1:0] wr_data_eff;
	wire tv_bo_unused;
	/* The block of each vertex warp (set at pt_take in SHARED_PT=0 mode). */
	reg [NWARPS*BW-1:0] wblk;
	reg [NWARPS-1:0] wv;	/* a vertex warp that owns a block */

	generate
		wire sc_on;
		if (SHARED_PT != 0) begin : g_shared_pt_wr
			wire [BW-1:0] s_xblk = pt_exp_blk[BW-1:0];
			assign is_pos = 1'b0;
			assign is_var = 1'b0;
			assign is_hdr = (pt_exp_word == 7'd68) || (pt_exp_word == 7'd69) || (pt_exp_word == 7'd70);
			assign tv_bo_unused = 1'b0;
			assign wword = {25'd0, pt_exp_word};
			assign pt_exp_ready = !(scrub_i || sc_on);
			assign wr = pt_exp_valid && pt_exp_ready && !pt_exp_end;
			assign wrow = ({{(32-BW){1'b0}}, s_xblk} << G_W) | ({{(32-GRP_W){1'b0}}, pt_exp_grp} % G);
			assign wr_mask_eff = pt_exp_mask;
			assign wr_data_eff = pt_exp_data;
		end else begin : g_local_pt_wr
			wire [BW-1:0] xblk = wblk[x_warp*BW +: BW];
			assign pt_exp_ready = 1'b0;
			if (32'h10 + VARY_WORDS <= 32'd128) begin : g_tgt_narrow
				wire tgt_top0 = (tgt[31:7] == 25'd0);
				wire is_pos_lo = (tgt[6:2] == 5'd0);
				wire is_hdr5 = tgt_top0 && (tgt[6:0] == 7'd5);
				wire is_hdr6 = tgt_top0 && (tgt[6:0] == 7'd6);
				wire is_hdr7 = tgt_top0 && (tgt[6:0] == 7'd7);
				wire is_hdr_lo = is_hdr5 || is_hdr6 || is_hdr7;
				wire [6:0] hdr_w7 = is_hdr5 ? 7'd68 : (is_hdr6 ? 7'd69 : 7'd70);
				wire [6:0] tgt_v7;
				am_sub #(.W(7)) u_tgt_v (.a(tgt[6:0]), .b(7'd12), .bi(1'b0), .d(tgt_v7), .bo(tv_bo_unused));
				wire [6:0] wword7 = is_pos_lo ? tgt[6:0] : (is_hdr_lo ? hdr_w7 : tgt_v7);
				assign is_pos = tgt_top0 && is_pos_lo;
				assign is_var = tgt_top0 && (tgt[6:0] >= 7'h10) && ({1'b0, tgt[6:0]} < (8'h10 + VARY_WORDS[7:0]));
				assign is_hdr = is_hdr_lo;
				assign wword = {25'd0, wword7};	/* varying v at word 4 + v; 5/6/7 -> 68/69/70 */
			end else begin : g_tgt_wide
				wire [31:0] tgt_v;
				wire is_hdr5 = (tgt == 32'd5);
				wire is_hdr6 = (tgt == 32'd6);
				wire is_hdr7 = (tgt == 32'd7);
				am_sub #(.W(32)) u_tgt_v (.a(tgt), .b(32'd12), .bi(1'b0), .d(tgt_v), .bo(tv_bo_unused));
				assign is_pos = tgt < 32'd4;
				assign is_var = tgt >= 32'h10 && tgt < 32'h10 + VARY_WORDS;
				assign is_hdr = is_hdr5 || is_hdr6 || is_hdr7;
				assign wword = is_pos ? tgt : is_hdr5 ? 32'd68 : is_hdr6 ? 32'd69 : is_hdr7 ? 32'd70 : tgt_v;
			end
			assign wr = x_valid && x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_EXP && x_info[17:16] == 2'd0 &&
				(is_pos || is_var || is_hdr);
			/* the row (entry / NPHYS) of lane l of this group */
			assign wrow = ({{(32-BW){1'b0}}, xblk} << G_W) | ({{(32-GRP_W){1'b0}}, x_grp} % G);
			assign wr_mask_eff = x_mask[2*NPHYS-1:NPHYS];
			assign wr_data_eff = x_b;
		end
	endgenerate
	wire [31:0] rrow = {24'd0, pt_idx} / NPHYS;

	/*
	 * The word addresses row WPV + word, modulo 2^AW (the bank's):
	 * ROWS = PT_ENTRIES / NPHYS is small (e.g. 8 or 16), so row * WPV is a pure
	 * constant-table lookup of row[$clog2(ROWS)-1:0] (1 LUT level, 0 CARRY4s),
	 * followed by a single am_add with wword / pt_word.
	 */
	localparam RW = ROWS > 1 ? $clog2(ROWS) : 1;
	reg [31:0] wrow_w32, rrow_w32;
	integer ri;
	always @(*) begin
		wrow_w32 = 32'd0;
		rrow_w32 = 32'd0;
		for (ri = 0; ri < ROWS; ri = ri + 1) begin
			if (wrow[RW-1:0] == ri[RW-1:0])
				wrow_w32 = ri * WPV;
			if (rrow[RW-1:0] == ri[RW-1:0])
				rrow_w32 = ri * WPV;
		end
	end
	wire [AW-1:0] wrow_w_aw = wrow_w32[AW-1:0];
	wire [AW-1:0] rrow_w_aw = rrow_w32[AW-1:0];

	wire [AW-1:0] waddr_a;
	wire [AW-1:0] raddr_a;
	wire [31:0] pt_word32 = {25'd0, pt_word};
	wire ra_co_unused;
	/* Pipeline Stage P1 before u_waddr to cut x_warp -> wblk -> wrow_w32 -> u_waddr (24 cmos3 -> <=10). */
	wire [1:0] wr_hdr_sel_c = (wword[6:0] == 7'd68) ? 2'd1 :
	                          (wword[6:0] == 7'd69) ? 2'd2 :
	                          (wword[6:0] == 7'd70) ? 2'd3 : 2'd0;
	reg wr_p1, wr_bram_p1;
	reg [1:0] wr_hdr_sel_p1;
	reg [RW-1:0] wrow_p1;
	reg [AW-1:0] wrow_w_p1;
	reg [AW-1:0] wword_p1;
	reg [NPHYS-1:0] wr_mask_p1;
	reg [NPHYS*32-1:0] wr_data_p1;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			wr_p1         <= 1'b0;
			wr_bram_p1    <= 1'b0;
			wr_hdr_sel_p1 <= 2'd0;
			wrow_p1       <= {RW{1'b0}};
			wrow_w_p1     <= {AW{1'b0}};
			wword_p1      <= {AW{1'b0}};
			wr_mask_p1    <= {NPHYS{1'b0}};
			wr_data_p1    <= {(NPHYS*32){1'b0}};
		end else if (sess_abort) begin
			wr_p1         <= 1'b0;
			wr_bram_p1    <= 1'b0;
			wr_hdr_sel_p1 <= 2'd0;
		end else begin
			wr_p1         <= wr;
			wr_bram_p1    <= wr && (wr_hdr_sel_c == 2'd0);
			wr_hdr_sel_p1 <= wr ? wr_hdr_sel_c : 2'd0;
			wrow_p1       <= wrow[RW-1:0];
			wrow_w_p1     <= wrow_w_aw;
			wword_p1      <= wword[AW-1:0];
			wr_mask_p1    <= wr_mask_eff;
			wr_data_p1    <= wr_data_eff;
		end
	end
	wire wa_co_unused;
	generate
		if (AW > 6) begin : g_wa_csel
			localparam W_LO = 6;
			localparam W_HI = AW - W_LO;
			wire [W_LO-1:0] wa_lo;
			wire wa_lo_co;
			wire [W_HI-1:0] wa_hi_0, wa_hi_1;
			wire wa_co0_unused, wa_co1_unused;
			am_add #(.W(W_LO)) u_waddr_lo (.a(wrow_w_p1[W_LO-1:0]), .b(wword_p1[W_LO-1:0]), .ci(1'b0), .s(wa_lo), .co(wa_lo_co));
			am_add #(.W(W_HI)) u_waddr_hi0 (.a(wrow_w_p1[AW-1:W_LO]), .b(wword_p1[AW-1:W_LO]), .ci(1'b0), .s(wa_hi_0), .co(wa_co0_unused));
			am_add #(.W(W_HI)) u_waddr_hi1 (.a(wrow_w_p1[AW-1:W_LO]), .b(wword_p1[AW-1:W_LO]), .ci(1'b1), .s(wa_hi_1), .co(wa_co1_unused));
			assign waddr_a = {wa_lo_co ? wa_hi_1 : wa_hi_0, wa_lo};
			assign wa_co_unused = &{1'b0, wa_co0_unused, wa_co1_unused};
		end else begin : g_wa_flat
			am_add #(.W(AW)) u_waddr (.a(wrow_w_p1), .b(wword_p1), .ci(1'b0), .s(waddr_a), .co(wa_co_unused));
		end
	endgenerate
	generate
		if (AW > 4) begin : g_ra_csel
			localparam R_LO = AW / 2;
			localparam R_HI = AW - R_LO;
			wire [R_LO-1:0] ra_lo;
			wire ra_lo_co;
			wire [R_HI-1:0] ra_hi_0, ra_hi_1;
			wire ra_co0_unused, ra_co1_unused;
			am_add #(.W(R_LO)) u_raddr_lo  (.a(rrow_w_aw[R_LO-1:0]),  .b(pt_word32[R_LO-1:0]),  .ci(1'b0), .s(ra_lo),   .co(ra_lo_co));
			am_add #(.W(R_HI)) u_raddr_hi0 (.a(rrow_w_aw[AW-1:R_LO]), .b(pt_word32[AW-1:R_LO]), .ci(1'b0), .s(ra_hi_0), .co(ra_co0_unused));
			am_add #(.W(R_HI)) u_raddr_hi1 (.a(rrow_w_aw[AW-1:R_LO]), .b(pt_word32[AW-1:R_LO]), .ci(1'b1), .s(ra_hi_1), .co(ra_co1_unused));
			assign raddr_a = {ra_lo_co ? ra_hi_1 : ra_hi_0, ra_lo};
			assign ra_co_unused = &{1'b0, ra_co0_unused, ra_co1_unused};
		end else begin : g_ra_flat
			am_add #(.W(AW)) u_raddr (.a(rrow_w_aw), .b(pt_word32[AW-1:0]), .ci(1'b0), .s(raddr_a),
				.co(ra_co_unused));
		end
	endgenerate
	wire [31:0] waddr = {{(32-AW){1'b0}}, waddr_a};
	wire [31:0] raddr = {{(32-AW){1'b0}}, raddr_a};
	wire unused_addr = &{1'b0, wword[31:AW], wrow[31:RW], rrow[31:RW], wrow_w32[31:AW], rrow_w32[31:AW], pt_word32[31:AW], WPV_V, wa_co_unused, ra_co_unused};
	wire [31:0] rbank = {24'd0, pt_idx} % NPHYS;
	reg [11:0] pt_rd_r1_rep;
	wire pt_rd_r1_a = pt_rd_r1_rep[8];
	wire pt_rd_r1_b = pt_rd_r1_rep[9];
	wire pt_rd_r1_c = pt_rd_r1_rep[10];
	wire pt_rd_r1_d = pt_rd_r1_rep[11];
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [AW-1:0] raddr_r;
	(* shreg_extract = "no" *) reg [$clog2(NPHYS)-1:0] rb_r1;
	reg [$clog2(NPHYS)-1:0] rb_r2_sl [0:15];
	reg [$clog2(NPHYS)-1:0] rb_r3_sl [0:15];
	wire [NPHYS*32-1:0] rd_q;

	/* The banks' write port: the vertex warps' exp, or the scrub's zeros (registered for 0-LUT BRAM ADDR, Rule 4). */
	wire sc_on_raw;
	wire sc_on_busy, sc_on_ctl_b0, sc_on_ctl_b1, sc_on_ctl_b2, sc_on_ctl_b3, sc_on_ctl_wa;
	wire [AW-1:0] sc_a;
	wire scrub_sc, scrub_ctl_b0, scrub_ctl_b1, scrub_ctl_b2, scrub_ctl_b3, scrub_ctl1, scrub_wd;
`ifdef SYNTH_KINTEX7
	LUT1 #(.INIT(2'b10)) u_ptsc_sc (.I0(scrub_i),   .O(scrub_sc));
	LUT1 #(.INIT(2'b10)) u_ptsc_c0 (.I0(scrub_i),   .O(scrub_ctl_b0));
	LUT1 #(.INIT(2'b10)) u_ptsc_c0b(.I0(scrub_i),   .O(scrub_ctl_b1));
	LUT1 #(.INIT(2'b10)) u_ptsc_c0c(.I0(scrub_i),   .O(scrub_ctl_b2));
	LUT1 #(.INIT(2'b10)) u_ptsc_c0d(.I0(scrub_i),   .O(scrub_ctl_b3));
	LUT1 #(.INIT(2'b10)) u_ptsc_c1 (.I0(scrub_i),   .O(scrub_ctl1));
	LUT1 #(.INIT(2'b10)) u_ptsc_wd (.I0(scrub_i),   .O(scrub_wd));
	LUT1 #(.INIT(2'b10)) u_ptsn_bs (.I0(sc_on_raw), .O(sc_on_busy));
	LUT1 #(.INIT(2'b10)) u_ptsn_c0 (.I0(sc_on_raw), .O(sc_on_ctl_b0));
	LUT1 #(.INIT(2'b10)) u_ptsn_c1 (.I0(sc_on_raw), .O(sc_on_ctl_b1));
	LUT1 #(.INIT(2'b10)) u_ptsn_c2 (.I0(sc_on_raw), .O(sc_on_ctl_b2));
	LUT1 #(.INIT(2'b10)) u_ptsn_c3 (.I0(sc_on_raw), .O(sc_on_ctl_b3));
	LUT1 #(.INIT(2'b10)) u_ptsn_cw (.I0(sc_on_raw), .O(sc_on_ctl_wa));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign scrub_sc = scrub_i;
	assign scrub_ctl_b0 = scrub_i;
	assign scrub_ctl_b1 = scrub_i;
	assign scrub_ctl_b2 = scrub_i;
	assign scrub_ctl_b3 = scrub_i;
	assign scrub_ctl1 = scrub_i;
	assign scrub_wd = scrub_i;
	assign sc_on_busy = sc_on_raw;
	assign sc_on_ctl_b0 = sc_on_raw;
	assign sc_on_ctl_b1 = sc_on_raw;
	assign sc_on_ctl_b2 = sc_on_raw;
	assign sc_on_ctl_b3 = sc_on_raw;
	assign sc_on_ctl_wa = sc_on_raw;
`else
	assign scrub_sc     = scrub_i;
	assign scrub_ctl_b0 = scrub_i;
	assign scrub_ctl_b1 = scrub_i;
	assign scrub_ctl_b2 = scrub_i;
	assign scrub_ctl_b3 = scrub_i;
	assign scrub_ctl1   = scrub_i;
	assign scrub_wd     = scrub_i;
	assign sc_on_busy   = sc_on_raw;
	assign sc_on_ctl_b0 = sc_on_raw;
	assign sc_on_ctl_b1 = sc_on_raw;
	assign sc_on_ctl_b2 = sc_on_raw;
	assign sc_on_ctl_b3 = sc_on_raw;
	assign sc_on_ctl_wa = sc_on_raw;
`endif
	assign sc_on = sc_on_ctl_b0;

	atg_su_scrub #(.DEPTH(DEPTH), .AW(AW)) sc (
		.clk(clk), .rst_n(rst_n), .start(scrub_sc), .on(sc_on_raw), .a(sc_a)
	);

	wire [AW-1:0] sc_a_next;
	wire sc_a_co_unused;
	am_add #(.W(AW)) u_sc_a_next (.a(sc_a), .b({AW{1'b0}}), .ci(1'b1), .s(sc_a_next), .co(sc_a_co_unused));

	assign scrub_busy = sc_on_busy;
	reg [NPHYS-1:0] m_we_b0, m_we_b1, m_we_b2, m_we_b3;
	reg [AW-1:0] m_wa_r;
	wire [NPHYS*32-1:0] m_wd_r;
	wire sc_last_w = ({{(32-AW){1'b0}}, sc_a} == DEPTH - 1);
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			m_we_b0 <= {NPHYS{1'b0}};
			m_we_b1 <= {NPHYS{1'b0}};
			m_we_b2 <= {NPHYS{1'b0}};
			m_we_b3 <= {NPHYS{1'b0}};
		end else begin
			if (scrub_ctl_b0)     m_we_b0 <= {NPHYS{1'b1}};
			else if (sc_on_ctl_b0) m_we_b0 <= sc_last_w ? {NPHYS{1'b0}} : {NPHYS{1'b1}};
			else                   m_we_b0 <= wr_bram_p1 ? wr_mask_p1 : {NPHYS{1'b0}};

			if (scrub_ctl_b1)     m_we_b1 <= {NPHYS{1'b1}};
			else if (sc_on_ctl_b1) m_we_b1 <= sc_last_w ? {NPHYS{1'b0}} : {NPHYS{1'b1}};
			else                   m_we_b1 <= wr_bram_p1 ? wr_mask_p1 : {NPHYS{1'b0}};

			if (scrub_ctl_b2)     m_we_b2 <= {NPHYS{1'b1}};
			else if (sc_on_ctl_b2) m_we_b2 <= sc_last_w ? {NPHYS{1'b0}} : {NPHYS{1'b1}};
			else                   m_we_b2 <= wr_bram_p1 ? wr_mask_p1 : {NPHYS{1'b0}};

			if (scrub_ctl_b3)     m_we_b3 <= {NPHYS{1'b1}};
			else if (sc_on_ctl_b3) m_we_b3 <= sc_last_w ? {NPHYS{1'b0}} : {NPHYS{1'b1}};
			else                   m_we_b3 <= wr_bram_p1 ? wr_mask_p1 : {NPHYS{1'b0}};
		end
	end

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			m_wa_r <= {AW{1'b0}};
		end else if (scrub_ctl1) begin
			m_wa_r <= {AW{1'b0}};
		end else if (sc_on_ctl_wa) begin
			if (!sc_last_w)
				m_wa_r <= sc_a_next;
		end else begin
			m_wa_r <= waddr[AW-1:0];
		end
	end

	genvar b, gbh;
	generate
	for (b = 0; b < NPHYS; b = b + 1) begin : g_bank
		for (gbh = 0; gbh < 4; gbh = gbh + 1) begin : g_wd_byte
			(* shreg_extract = "no" *) reg [7:0] m_wd_b;
			wire wd_zero_b = (scrub_wd || sc_on_raw);
			always @(posedge clk or posedge rst_p) begin
				if (rst_p)
					m_wd_b <= 8'd0;
				else if (wd_zero_b)
					m_wd_b <= 8'd0;
				else
					m_wd_b <= wr_data_p1[b*32 + gbh*8 +: 8];
			end
			assign m_wd_r[b*32 + gbh*8 +: 8] = m_wd_b;
		end
		(* ram_style = "block" *) reg [31:0] m [0:DEPTH-1];
		reg [31:0] rd_q_b;
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg [31:0] rd_q_pipe_b;
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		wire pt_rd_b = pt_rd_r1_rep[(b * 8) / NPHYS];
		always @(posedge clk) begin
			if (m_we_b0[b])
				m[m_wa_r][7:0]   <= m_wd_r[32 * b +: 8];
			if (m_we_b1[b])
				m[m_wa_r][15:8]  <= m_wd_r[32 * b + 8 +: 8];
			if (m_we_b2[b])
				m[m_wa_r][23:16] <= m_wd_r[32 * b + 16 +: 8];
			if (m_we_b3[b])
				m[m_wa_r][31:24] <= m_wd_r[32 * b + 24 +: 8];
			if (pt_rd_b)
				rd_q_b <= m[raddr_r];
			rd_q_pipe_b <= rd_q_b;
		end
		assign rd_q[32 * b +: 32] = rd_q_pipe_b;
	end
	endgenerate

	wire [31:0] pt_rdata_nxt;
	generate
	for (gbh = 0; gbh < 16; gbh = gbh + 1) begin : g_rdata_sl
		wire [NPHYS*2-1:0] rdata_b;
		genvar grbi;
		for (grbi = 0; grbi < NPHYS; grbi = grbi + 1) begin : g_rbi
			assign rdata_b[grbi*2 +: 2] = rd_q[grbi*32 + gbh*2 +: 2];
		end
		assign pt_rdata_nxt[gbh*2 +: 2] = rdata_b[rb_r3_sl[gbh]*2 +: 2];
	end
	endgenerate

	/* Per-bank distributed RAM and valid bits for PT words 68 (LAYER), 69 (VIEWPORT_INDEX), 70 (PRIMITIVE_ID). */
	localparam HDR_BW    = $clog2(NPHYS);
	localparam HDR_AW    = RW + 2;
	localparam HDR_DEPTH = (1 << HDR_AW);
	reg [PT_ENTRIES-1:0] hdr_vld_layer;
	reg [PT_ENTRIES-1:0] hdr_vld_vp;
	reg [PT_ENTRIES-1:0] hdr_vld_prim;
	wire [1:0] rd_hdr_sel_c = (pt_word == 7'd68) ? 2'd1 :
	                          (pt_word == 7'd69) ? 2'd2 :
	                          (pt_word == 7'd70) ? 2'd3 : 2'd0;
	reg [1:0] rd_hdr_sel_r1, rd_hdr_sel_r2, rd_hdr_sel_r3;
	reg [PT_IW-1:0] rd_hdr_idx_r1;
	reg [31:0] rd_hdr_dat_r2, rd_hdr_dat_r3;

	wire [NPHYS*32-1:0] hdr_rd_q;
	wire [HDR_AW-1:0]   hdr_waddr = {wrow_p1, wr_hdr_sel_p1};
	wire [HDR_AW-1:0]   hdr_raddr = {rd_hdr_idx_r1[PT_IW-1:HDR_BW], rd_hdr_sel_r1};
	genvar hb;
	generate
	for (hb = 0; hb < NPHYS; hb = hb + 1) begin : g_hdr_bank
		(* ram_style = "distributed" *) reg [31:0] hdr_ram [0:HDR_DEPTH-1];
		wire hdr_we_b = (wr_hdr_sel_p1 != 2'd0) && wr_mask_p1[hb];
		always @(posedge clk) begin
			if (hdr_we_b)
				hdr_ram[hdr_waddr] <= wr_data_p1[hb*32 +: 32];
		end
		assign hdr_rd_q[hb*32 +: 32] = hdr_ram[hdr_raddr];
	end
	endgenerate
	wire rd_hdr_vld_r1 = (rd_hdr_sel_r1 == 2'd1) ? hdr_vld_layer[rd_hdr_idx_r1] :
	                     (rd_hdr_sel_r1 == 2'd2) ? hdr_vld_vp[rd_hdr_idx_r1] :
	                                               hdr_vld_prim[rd_hdr_idx_r1];
	wire [31:0] rd_hdr_word_r1 = hdr_rd_q[rd_hdr_idx_r1[HDR_BW-1:0]*32 +: 32];

	wire pt_rd_0 = pt_rd;
	wire pt_rd_1 = pt_rd;
	wire pt_rd_2 = pt_rd;
	integer grs;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			pt_rd_r1_rep  <= 12'd0;
			raddr_r       <= {AW{1'b0}};
			rb_r1         <= {$clog2(NPHYS){1'b0}};
			rd_hdr_sel_r1 <= 2'd0;
			rd_hdr_sel_r2 <= 2'd0;
			rd_hdr_sel_r3 <= 2'd0;
			rd_hdr_idx_r1 <= {PT_IW{1'b0}};
			rd_hdr_dat_r2 <= 32'd0;
			rd_hdr_dat_r3 <= 32'd0;
			for (grs = 0; grs < 16; grs = grs + 1) begin
				rb_r2_sl[grs] <= {$clog2(NPHYS){1'b0}};
				rb_r3_sl[grs] <= {$clog2(NPHYS){1'b0}};
			end
		end else begin
			pt_rd_r1_rep <= {12{pt_rd_0}};
			if (pt_rd_1) begin
				raddr_r       <= raddr[AW-1:0];
				rd_hdr_sel_r1 <= rd_hdr_sel_c;
				rd_hdr_idx_r1 <= pt_idx[PT_IW-1:0];
			end
			if (pt_rd_2) rb_r1   <= rbank[$clog2(NPHYS)-1:0];
			if (pt_rd_r1_a) begin
				rd_hdr_sel_r2 <= rd_hdr_sel_r1;
				rd_hdr_dat_r2 <= rd_hdr_vld_r1 ? rd_hdr_word_r1 : 32'd0;
				for (grs = 0; grs < 4; grs = grs + 1)
					rb_r2_sl[grs] <= rb_r1;
			end
			if (pt_rd_r1_b) begin
				for (grs = 4; grs < 8; grs = grs + 1)
					rb_r2_sl[grs] <= rb_r1;
			end
			if (pt_rd_r1_c) begin
				for (grs = 8; grs < 12; grs = grs + 1)
					rb_r2_sl[grs] <= rb_r1;
			end
			if (pt_rd_r1_d) begin
				for (grs = 12; grs < 16; grs = grs + 1)
					rb_r2_sl[grs] <= rb_r1;
			end
			rd_hdr_sel_r3 <= rd_hdr_sel_r2;
			rd_hdr_dat_r3 <= rd_hdr_dat_r2;
			for (grs = 0; grs < 16; grs = grs + 1)
				rb_r3_sl[grs] <= rb_r2_sl[grs];
		end
	end
	assign pt_rdata = (rd_hdr_sel_r3 != 2'd0) ? rd_hdr_dat_r3 : pt_rdata_nxt;

	/* ---- The allocator. */
	reg [NB*6-1:0] cnt;	/* entries in use, 0..32 */
	reg [NB-1:0]   cnt_z_r;
	reg            pt_ok_r;
	reg [NB*WARP_W-1:0] own;	/* the vertex warp that took the block */
	reg [NB-1:0] done;
	reg [BW-1:0] last_blk;	/* the block of the latest grant (for vl_go) */

	reg [BW-1:0] fb;
	integer i;
	always @(*) begin
		fb = {BW{1'b0}};
		for (i = NB - 1; i >= 0; i = i - 1)
			if (cnt_z_r[i])
				fb = i[BW-1:0];
	end
	assign pt_ok = pt_ok_r;
	assign pt_base = {{(3-BW){1'b0}}, fb, 5'd0};
	assign pt_done = {{(8-NB){1'b0}}, done};

	/*
	 * Pipelined popcount of vl_mask:
	 * - On vl_go with vl_mask == 0, cnt[last_blk] becomes 0 immediately.
	 * - On vl_go with vl_mask != 0, two 16-bit popcounts are latched into
	 *   p16_lo_r and p16_hi_r, and on the next cycle u_pop32 sets cnt[last_blk_d1].
	 */
	wire [2:0] p4_lo [0:3];
	wire [2:0] p4_hi [0:3];
	genvar gp4;
	generate
		for (gp4 = 0; gp4 < 4; gp4 = gp4 + 1) begin : g_p4
			atg_su_pt_pop4 u_p4_lo (.x(vl_mask_pt[gp4*4 +: 4]),       .pop(p4_lo[gp4]));
			atg_su_pt_pop4 u_p4_hi (.x(vl_mask_pt[16 + gp4*4 +: 4]),  .pop(p4_hi[gp4]));
		end
	endgenerate

	wire [3:0] p16_lo_s0, p16_lo_s1;
	wire [3:0] p16_hi_s0, p16_hi_s1;
	wire [4:0] p16_lo_comb, p16_hi_comb;

	am_add #(.W(3)) u_p16_lo_add0 (.a(p4_lo[0]), .b(p4_lo[1]), .ci(1'b0), .s(p16_lo_s0[2:0]), .co(p16_lo_s0[3]));
	am_add #(.W(3)) u_p16_lo_add1 (.a(p4_lo[2]), .b(p4_lo[3]), .ci(1'b0), .s(p16_lo_s1[2:0]), .co(p16_lo_s1[3]));
	am_add #(.W(4)) u_p16_lo_add2 (.a(p16_lo_s0), .b(p16_lo_s1), .ci(1'b0), .s(p16_lo_comb[3:0]), .co(p16_lo_comb[4]));

	am_add #(.W(3)) u_p16_hi_add0 (.a(p4_hi[0]), .b(p4_hi[1]), .ci(1'b0), .s(p16_hi_s0[2:0]), .co(p16_hi_s0[3]));
	am_add #(.W(3)) u_p16_hi_add1 (.a(p4_hi[2]), .b(p4_hi[3]), .ci(1'b0), .s(p16_hi_s1[2:0]), .co(p16_hi_s1[3]));
	am_add #(.W(4)) u_p16_hi_add2 (.a(p16_hi_s0), .b(p16_hi_s1), .ci(1'b0), .s(p16_hi_comb[3:0]), .co(p16_hi_comb[4]));

	reg vl_go_d1;
	reg [BW-1:0] last_blk_d1;
	reg [4:0] p16_lo_r, p16_hi_r;
	wire [5:0] pop32_s, pop32_dec;
	wire pop32_co_unused, pop32_dec_co_unused;
	am_add #(.W(6)) u_pop32 (
		.a({1'b0, p16_lo_r}),
		.b({1'b0, p16_hi_r}),
		.ci(1'b0),
		.s(pop32_s),
		.co(pop32_co_unused)
	);
	wire [5:0] pop_csa_s = ~( {1'b0, p16_lo_r} ^ {1'b0, p16_hi_r} );
	wire [5:0] pop_csa_c = {p16_lo_r | p16_hi_r, 1'b0};
	am_add #(.W(6)) u_pop32_dec (
		.a(pop_csa_s),
		.b(pop_csa_c),
		.ci(1'b0),
		.s(pop32_dec),
		.co(pop32_dec_co_unused)
	);
	wire pop32_is1 = ((p16_lo_r == 5'd1) && (p16_hi_r == 5'd0)) ||
		((p16_lo_r == 5'd0) && (p16_hi_r == 5'd1));

	wire [BW-1:0] free_blk = pt_free_idx[5 +: BW];
	wire vl_mask_zero = (vl_mask_pt == 32'd0);

	wire [NB*6-1:0] cnt_dec_blk;
	wire [NB-1:0]   cnt_is1_blk;
	wire [NB-1:0]   cnt_dec_bo_unused;
	genvar gcb;
	generate
		for (gcb = 0; gcb < NB; gcb = gcb + 1) begin : g_cnt_dec
			wire [5:0] cnt_blk_cur = cnt[gcb*6 +: 6];
			am_sub #(.W(6)) u_cnt_blk_dec (
				.a(cnt_blk_cur), .b(6'd1), .bi(1'b0),
				.d(cnt_dec_blk[gcb*6 +: 6]), .bo(cnt_dec_bo_unused[gcb])
			);
			assign cnt_is1_blk[gcb] = (cnt_blk_cur == 6'd1);
		end
	endgenerate

	wire [BW-1:0] end_blk = (SHARED_PT != 0) ? pt_exp_blk[BW-1:0] : wblk[wc_warp*BW +: BW];
	wire end_own = (SHARED_PT != 0) ? (pt_exp_valid && pt_exp_ready && pt_exp_end) :
		(wc_end && wv[wc_warp] && own[end_blk*WARP_W +: WARP_W] == wc_warp);

	reg [NB-1:0] nxt_cnt_z;
	integer cz_i;
	always @(*) begin
		for (cz_i = 0; cz_i < NB; cz_i = cz_i + 1) begin
			if (pt_take && fb == cz_i[BW-1:0])
				nxt_cnt_z[cz_i] = 1'b0;
			else if (vl_go_pt && vl_mask_zero && last_blk == cz_i[BW-1:0])
				nxt_cnt_z[cz_i] = 1'b1;
			else if (vl_go_d1 && last_blk_d1 == cz_i[BW-1:0])
				nxt_cnt_z[cz_i] = (pt_free && free_blk == cz_i[BW-1:0]) ? pop32_is1 : 1'b0;
			else if (pt_free && free_blk == cz_i[BW-1:0])
				nxt_cnt_z[cz_i] = cnt_is1_blk[cz_i];
			else
				nxt_cnt_z[cz_i] = cnt_z_r[cz_i];
		end
	end

	integer cb_i;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			cnt <= {(NB*6){1'b0}};
			cnt_z_r <= {NB{1'b1}};
			pt_ok_r <= 1'b1;
			own <= {(NB*WARP_W){1'b0}};
			done <= {NB{1'b0}};
			last_blk <= {BW{1'b0}};
			last_blk_d1 <= {BW{1'b0}};
			vl_go_d1 <= 1'b0;
			p16_lo_r <= 5'd0;
			p16_hi_r <= 5'd0;
			wblk <= {(NWARPS*BW){1'b0}};
			wv <= {NWARPS{1'b0}};
		end else if (sess_abort) begin
			cnt <= {(NB*6){1'b0}};
			cnt_z_r <= {NB{1'b1}};
			pt_ok_r <= 1'b1;
			own <= {(NB*WARP_W){1'b0}};
			done <= {NB{1'b0}};
			last_blk <= {BW{1'b0}};
			last_blk_d1 <= {BW{1'b0}};
			vl_go_d1 <= 1'b0;
			p16_lo_r <= 5'd0;
			p16_hi_r <= 5'd0;
			wblk <= {(NWARPS*BW){1'b0}};
			wv <= {NWARPS{1'b0}};
		end else begin
			cnt_z_r <= nxt_cnt_z;
			pt_ok_r <= |nxt_cnt_z;
			vl_go_d1 <= vl_go_pt && !vl_mask_zero;
			if (vl_go_p4) begin
				last_blk_d1 <= last_blk;
				p16_lo_r <= p16_lo_comb;
				p16_hi_r <= p16_hi_comb;
			end
			for (cb_i = 0; cb_i < NB; cb_i = cb_i + 1) begin
				if (pt_take && fb == cb_i[BW-1:0])
					cnt[cb_i*6 +: 6] <= 6'd32;
				else if (vl_go_pt && vl_mask_zero && last_blk == cb_i[BW-1:0])
					cnt[cb_i*6 +: 6] <= 6'd0;
				else if (vl_go_d1 && last_blk_d1 == cb_i[BW-1:0])
					cnt[cb_i*6 +: 6] <= (pt_free && free_blk == cb_i[BW-1:0]) ? pop32_dec : pop32_s;
				else if (pt_free && free_blk == cb_i[BW-1:0])
					cnt[cb_i*6 +: 6] <= cnt_dec_blk[cb_i*6 +: 6];
			end
			if (end_own)
				done[end_blk] <= 1'b1;
			if (wc_end && SHARED_PT == 0)
				wv[wc_warp] <= 1'b0;
			if (pt_take) begin
				own[fb*WARP_W +: WARP_W] <= pt_warp;
				done[fb] <= 1'b0;
				last_blk <= fb;
				if (SHARED_PT == 0) begin
					wblk[pt_warp*BW +: BW] <= fb;
					wv[pt_warp] <= 1'b1;
				end
			end
		end
	end

	integer hi;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			hdr_vld_layer <= {PT_ENTRIES{1'b0}};
			hdr_vld_vp    <= {PT_ENTRIES{1'b0}};
			hdr_vld_prim  <= {PT_ENTRIES{1'b0}};
		end else if (scrub_i) begin
			hdr_vld_layer <= {PT_ENTRIES{1'b0}};
			hdr_vld_vp    <= {PT_ENTRIES{1'b0}};
			hdr_vld_prim  <= {PT_ENTRIES{1'b0}};
		end else begin
			for (hi = 0; hi < PT_ENTRIES; hi = hi + 1) begin
				if (pt_take && ((hi / 32) == {{(32-BW){1'b0}}, fb})) begin
					hdr_vld_layer[hi] <= 1'b0;
					hdr_vld_vp[hi]    <= 1'b0;
					hdr_vld_prim[hi]  <= 1'b0;
				end else if ((wr_hdr_sel_p1 != 2'd0) && ((hi / NPHYS) == {{(32-RW){1'b0}}, wrow_p1}) && wr_mask_p1[hi % NPHYS]) begin
					if (wr_hdr_sel_p1 == 2'd1)
						hdr_vld_layer[hi] <= 1'b1;
					else if (wr_hdr_sel_p1 == 2'd2)
						hdr_vld_vp[hi]    <= 1'b1;
					else if (wr_hdr_sel_p1 == 2'd3)
						hdr_vld_prim[hi]  <= 1'b1;
				end
			end
		end
	end

	wire unused_ok = &{1'b0, waddr, raddr, rbank, pt_free_idx, x_valid, x_warp, x_grp, x_b, x_mask, x_info, x_uop,
		pt_exp_valid, pt_exp_end, pt_exp_blk, pt_exp_grp, pt_exp_word, pt_exp_mask, pt_exp_data,
		pt_warp, wc_end, wc_warp, tv_bo_unused, is_pos, is_var, is_hdr, wr_p1,
		sc_a_co_unused, pop32_co_unused, pop32_dec_co_unused, cnt_dec_bo_unused};
endmodule

module atg_su_pt_pop4 (
	input wire [3:0] x,
	output reg [2:0] pop
);
	always @(*) begin
		case (x)
		4'b0000: pop = 3'd0;
		4'b0001, 4'b0010, 4'b0100, 4'b1000: pop = 3'd1;
		4'b0011, 4'b0101, 4'b0110, 4'b1001, 4'b1010, 4'b1100: pop = 3'd2;
		4'b0111, 4'b1011, 4'b1101, 4'b1110: pop = 3'd3;
		default: pop = 3'd4;
		endcase
	end
endmodule

`default_nettype wire
