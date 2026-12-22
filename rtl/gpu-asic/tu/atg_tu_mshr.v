/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_mshr: Miss Status Holding Register (MSHR) for TU L1 texture cache.
 *
 * Tracks up to NENTRIES (4) concurrent in-flight cache line misses.
 * Supports:
 *   - Primary Miss: allocates a new MSHR entry and issues memory request.
 *   - Secondary Miss (Merge): detects line address match across in-flight
 *     entries and merges waiting quads without duplicate memory fetches.
 *   - Hit-Under-Miss: permits cache hits to proceed concurrently while
 *     unrelated misses are in-flight.
 *   - Refill: signals data arrival, releases the MSHR entry, and notifies
 *     waiting quads.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

module atg_tu_mshr #(
	parameter NENTRIES   = 4,
	parameter ADDR_W     = 32,
	parameter LINE_BYTES = 64,
	parameter LINE_SHIFT = 6,
	parameter QUAD_ID_W  = 6
) (
	input wire clk,
	input wire rst_n,

	/* Query interface (check if line is already in-flight) */
	input wire check_valid,
	input wire [ADDR_W-LINE_SHIFT-1:0] check_line_addr,
	output wire check_hit,
	output wire [1:0] check_mshr_idx,

	/* Miss registration / allocation interface */
	input wire alloc_valid,
	output wire alloc_ready,
	input wire [ADDR_W-LINE_SHIFT-1:0] alloc_line_addr,
	input wire [QUAD_ID_W-1:0] alloc_quad_id,
	output wire [1:0] alloc_mshr_idx,
	output wire alloc_merged,

	/* Memory refill response interface */
	input wire refill_valid,
	input wire [1:0] refill_mshr_idx,
	input wire [LINE_BYTES*8-1:0] refill_data,
	input wire refill_error,

	/* Cache update & completion notification */
	output reg mshr_ready_valid,
	output reg [QUAD_ID_W-1:0] mshr_ready_quad_id,
	output reg [(1<<QUAD_ID_W)-1:0] mshr_ready_mask,
	output reg [LINE_BYTES*8-1:0] mshr_ready_data,
	output reg [ADDR_W-LINE_SHIFT-1:0] mshr_ready_line,
	output reg mshr_ready_error,
	output reg [1:0] mshr_ready_idx,

	/* Status */
	output wire [2:0] active_count,
	output wire empty,
	output wire full,
	output wire [NENTRIES-1:0] mshr_vld_vec,
	output wire [NENTRIES*(ADDR_W-LINE_SHIFT)-1:0] mshr_line_vec
);

`ifdef CFG_ENABLE_MSHR
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LB   = LINE_BYTES * 8;
	localparam QMASK_W = 1 << QUAD_ID_W;

	(* keep = "true", dont_touch = "true" *)
	reg [NENTRIES-1:0] entry_vld;
	(* keep = "true", dont_touch = "true" *)
	reg [NENTRIES-1:0] entry_vld_q;
	(* keep = "true", dont_touch = "true" *)
	reg [NENTRIES-1:0] entry_vld_c [0:6];
	(* keep = "true", dont_touch = "true" *)
	reg [NENTRIES-1:0] entry_vld_fp [0:4];
	(* keep = "true", dont_touch = "true" *)
	reg [NENTRIES-1:0] entry_vld_r [0:8];
	(* keep = "true", dont_touch = "true" *)
	reg [NENTRIES-1:0] entry_vld_m [0:21];
	(* keep = "true", dont_touch = "true" *)
	reg [NENTRIES-1:0] entry_vld_l [0:3];
	(* keep = "true", dont_touch = "true" *)
	reg [NENTRIES-1:0] entry_vld_g [0:7];
	(* keep = "true", dont_touch = "true" *)
	reg [LA_W-1:0] entry_line [0:NENTRIES-1];
	(* keep = "true", dont_touch = "true" *)
	reg [1:0] entry_line_hi [0:NENTRIES-1];
	reg [QUAD_ID_W-1:0] entry_qid [0:NENTRIES-1];
	reg [QMASK_W-1:0] entry_qmask [0:NENTRIES-1];

	assign mshr_vld_vec = entry_vld;
	assign mshr_line_vec = {entry_line[3], entry_line[2], entry_line[1], entry_line[0]};

	/* Query check logic (balanced 2-input tree -> <= 10 cmos3) */
	wire [NENTRIES-1:0] c_match;
	genvar gcm, gcb;
	generate
	for (gcm = 0; gcm < NENTRIES; gcm = gcm + 1) begin : g_cmatch
		wire [LA_W-1:0] c_neq = entry_line[gcm] ^ check_line_addr;
		wire [12:0] c_eq2;
		for (gcb = 0; gcb < 13; gcb = gcb + 1) begin : g_ce2
			assign c_eq2[gcb] = ~(c_neq[gcb*2] | c_neq[gcb*2+1]);
		end
		wire [6:0] c_n4;
		for (gcb = 0; gcb < 6; gcb = gcb + 1) begin : g_cn4
			assign c_n4[gcb] = ~(c_eq2[gcb*2] & c_eq2[gcb*2+1]);
		end
		assign c_n4[6] = ~(c_eq2[12] & entry_vld[gcm]);
		wire [3:0] c_o8;
		assign c_o8[0] = ~(c_n4[0] | c_n4[1]);
		assign c_o8[1] = ~(c_n4[2] | c_n4[3]);
		assign c_o8[2] = ~(c_n4[4] | c_n4[5]);
		assign c_o8[3] = ~c_n4[6];
		wire [1:0] c_n16;
		assign c_n16[0] = ~(c_o8[0] & c_o8[1]);
		assign c_n16[1] = ~(c_o8[2] & c_o8[3]);
		assign c_match[gcm] = ~(c_n16[0] | c_n16[1]);
	end
	endgenerate
	wire c_match0 = c_match[0];
	wire c_match1 = c_match[1];
	wire c_match2 = c_match[2];
	wire c_match3 = c_match[3];

	wire c_hit_n01 = ~(c_match0 | c_match1);
	wire c_hit_n23 = ~(c_match2 | c_match3);
	wire c_hit_any = ~(c_hit_n01 & c_hit_n23);
	assign check_hit = ~((~check_valid) | (~c_hit_any));
	assign check_mshr_idx = c_match0 ? 2'd0 :
	                        c_match1 ? 2'd1 :
	                        c_match2 ? 2'd2 : 2'd3;

	/* Balanced 2-input tree for alloc match (<= 11 cmos3 to alloc_ready/next_qmask) */
	wire [LA_W-1:0] neq_b [0:NENTRIES-1];
	wire [1:0] neq_hi_b [0:NENTRIES-1];
	wire [10:0] eq2_sh [0:NENTRIES-1];
	wire [4:0]  n4_sh  [0:NENTRIES-1];
	wire [1:0]  o8_sh  [0:NENTRIES-1];
	wire [NENTRIES-1:0] eq_a [0:7], n4_a [0:7];
	wire [NENTRIES-1:0] o8_top_g [0:7], n16_lo_g [0:7];
	wire [3:0] am_ctrl_cp [0:6];
	genvar gc, gm, gp;
	generate
	for (gm = 0; gm < NENTRIES; gm = gm + 1) begin : g_amatch
		assign neq_b[gm]    = entry_line[gm] ^ alloc_line_addr;
		assign neq_hi_b[gm] = entry_line_hi[gm] ^ alloc_line_addr[25:24];
		for (gp = 0; gp < 11; gp = gp + 1) begin : g_eq2
			assign eq2_sh[gm][gp] = ~(neq_b[gm][gp*2+2] | neq_b[gm][gp*2+3]);
		end
		for (gp = 0; gp < 5; gp = gp + 1) begin : g_n4
			assign n4_sh[gm][gp] = ~(eq2_sh[gm][gp*2] & eq2_sh[gm][gp*2+1]);
		end
		assign o8_sh[gm][0] = ~(n4_sh[gm][0] | n4_sh[gm][1]);
		assign o8_sh[gm][1] = ~(n4_sh[gm][2] | n4_sh[gm][3]);
		for (gc = 0; gc < 8; gc = gc + 1) begin : g_eq_g
			assign eq_a[gc][gm]     = ~(neq_b[gm][0] | neq_b[gm][1]);
			assign n4_a[gc][gm]     = ~(eq_a[gc][gm] & eq2_sh[gm][10]);
			assign o8_top_g[gc][gm] = ~(n4_sh[gm][4] | (~entry_vld_g[gc][gm]));
			assign n16_lo_g[gc][gm] = ~(o8_sh[gm][0] & o8_sh[gm][1]);
		end
	end
	for (gc = 0; gc < 7; gc = gc + 1) begin : g_am_ctrl
		localparam integer GRP = (gc < 4) ? 6 : 7;
		for (gm = 0; gm < NENTRIES; gm = gm + 1) begin : g_ce
			wire b24 = (gc < 4) ? neq_b[gm][24] : neq_hi_b[gm][0];
			wire b25 = (gc < 4) ? neq_b[gm][25] : neq_hi_b[gm][1];
			wire eq2_hi  = ~(b24 | b25);
			wire n4_hi   = ~(eq2_hi & entry_vld_c[gc][gm]);
			wire o8_hi   = ~(n4_a[GRP][gm] | n4_hi);
			wire n16_hi  = ~(o8_top_g[GRP][gm] & o8_hi);
			assign am_ctrl_cp[gc][gm] = ~(n16_lo_g[GRP][gm] | n16_hi);
		end
	end
	endgenerate

	wire a_match0 = am_ctrl_cp[0][0];
	wire a_match1 = am_ctrl_cp[0][1];
	wire a_match2 = am_ctrl_cp[0][2];
	wire a_match3 = am_ctrl_cp[0][3];

	wire [1:0] match_idx = a_match0 ? 2'd0 :
	                       a_match1 ? 2'd1 :
	                       a_match2 ? 2'd2 : 2'd3;

	wire am_m_n01 = ~(a_match0 | a_match1);
	wire am_m_n23 = ~(a_match2 | a_match3);
	assign alloc_merged = ~(am_m_n01 & am_m_n23);

	/* Free entry finding (taking into account refill clearing in current cycle) */
	wire [3:0] refill_mshr_1h = {
		(refill_mshr_idx == 2'd3),
		(refill_mshr_idx == 2'd2),
		(refill_mshr_idx == 2'd1),
		(refill_mshr_idx == 2'd0)
	};
	wire [3:0] refill_is = {4{refill_valid}} & refill_mshr_1h;
	wire free0 = !entry_vld[0] || refill_is[0];
	wire free1 = !entry_vld[1] || refill_is[1];
	wire free2 = !entry_vld[2] || refill_is[2];
	wire free3 = !entry_vld[3] || refill_is[3];

	wire has_free = free0 || free1 || free2 || free3;
	wire [1:0] free_idx = free0 ? 2'd0 :
	                      free1 ? 2'd1 :
	                      free2 ? 2'd2 : 2'd3;

	assign alloc_ready = alloc_merged || has_free;
	assign alloc_mshr_idx = alloc_merged ? match_idx : free_idx;

	/* Active count and status (pure Boolean popcount -> 0 proc_rom) */
	wire [3:0] vld_bits = entry_vld;
	wire [1:0] sum_lo = {vld_bits[0] & vld_bits[1], vld_bits[0] ^ vld_bits[1]};
	wire [1:0] sum_hi = {vld_bits[2] & vld_bits[3], vld_bits[2] ^ vld_bits[3]};
	wire [2:0] cnt = {
		sum_lo[1] & sum_hi[1],
		(sum_lo[1] ^ sum_hi[1]) | (sum_lo[0] & sum_hi[0]),
		sum_lo[0] ^ sum_hi[0]
	};

	assign active_count = cnt;
	assign empty = (vld_bits == 4'b0000);
	assign full  = (vld_bits == 4'b1111);

	/* Balanced 3->8 pre-decoded 1-hot mask of alloc_quad_id (octants g=0..7) */
	wire [7:0] q_hi_1h = {
		alloc_quad_id[5:3] == 3'd7, alloc_quad_id[5:3] == 3'd6,
		alloc_quad_id[5:3] == 3'd5, alloc_quad_id[5:3] == 3'd4,
		alloc_quad_id[5:3] == 3'd3, alloc_quad_id[5:3] == 3'd2,
		alloc_quad_id[5:3] == 3'd1, alloc_quad_id[5:3] == 3'd0
	};
	wire [7:0] q_lo_1h = {
		alloc_quad_id[2:0] == 3'd7, alloc_quad_id[2:0] == 3'd6,
		alloc_quad_id[2:0] == 3'd5, alloc_quad_id[2:0] == 3'd4,
		alloc_quad_id[2:0] == 3'd3, alloc_quad_id[2:0] == 3'd2,
		alloc_quad_id[2:0] == 3'd1, alloc_quad_id[2:0] == 3'd0
	};

	/* 9 refill slices (7-8 bits each -> refill_is FO <= 15, r_m_9 FO <= 16) */
	wire [3:0] r_m_9 [0:8];
	wire [8:0] r_m_hit_9;
	genvar gr;
	generate
	for (gr = 0; gr < 9; gr = gr + 1) begin : g_rm9
		assign r_m_9[gr]     = entry_vld_r[gr] & refill_is;
		assign r_m_hit_9[gr] = |r_m_9[gr];
	end
	endgenerate

	wire [3:0] rq_hit = entry_vld_q & refill_is;
	wire refill_hit_any = |rq_hit;
	/* Free-entry 1-hot gated with alloc_valid: 2 copies (<= 8 loads on alloc_valid + 4 aq_hi_en = 12) */
	wire [3:0] aq_hi_en;
	wire [15:0] nib_en_w;
	wire [QMASK_W-1:0] alloc_en_q;
	genvar go, gb, gl, ge, gs;
	generate
	for (go = 0; go < 4; go = go + 1) begin : g_aq_hi
		assign aq_hi_en[go] = alloc_valid && (alloc_quad_id[5:4] == go[1:0]);
	end
	for (go = 0; go < 16; go = go + 1) begin : g_en_nib
		assign nib_en_w[go] = aq_hi_en[go[3:2]] && (alloc_quad_id[3:2] == go[1:0]);
		for (gb = 0; gb < 4; gb = gb + 1) begin : g_en_q
			assign alloc_en_q[go*4 + gb] = nib_en_w[go] && (alloc_quad_id[1:0] == gb[1:0]);
		end
	end
	endgenerate

	wire [3:0] fr_fp_cp [0:4];
	wire [3:0] fp_w_cp [0:4];
	wire [3:0] fp_v_base = {4{alloc_valid}} & fp_w_cp[0];
	wire [3:0] fp_clr_n [0:4];
	wire [3:0] fp_alloc_g [0:4];
	genvar gf;
	generate
	for (gf = 0; gf < 5; gf = gf + 1) begin : g_fp
		wire [3:0] fr_fp = ~entry_vld_fp[gf] | r_m_9[gf];
		assign fr_fp_cp[gf] = fr_fp;
		assign fp_w_cp[gf] = {
			fr_fp[3] && !fr_fp[2] && !fr_fp[1] && !fr_fp[0],
			fr_fp[2] && !fr_fp[1] && !fr_fp[0],
			fr_fp[1] && !fr_fp[0],
			fr_fp[0]
		};
		/* Fold distinct fr_fp_cp[gf] so ABC cannot merge fp_clr_n/fp_alloc_g across slices,
		 * while alloc_valid only sees 4 loads in fp_v_base + 4 in aq_hi_en = 8! */
		assign fp_clr_n[gf]   = ~(fp_v_base & fr_fp_cp[gf]);
		assign fp_alloc_g[gf] = fp_v_base & fr_fp_cp[gf];
	end
	endgenerate

	/* 22 mask slices (21 x 3 bits + 1 x 1 bit = 64 bits -> max 12 FFs on mrg_any_sl, <= 15 bits per fp_cn) */
	wire [QMASK_W-1:0] next_qmask [0:NENTRIES-1];
	generate
	for (gs = 0; gs < 22; gs = gs + 1) begin : g_m_sl
		localparam integer GRP = (gs < 4) ? 0 : (gs < 8) ? 1 : (gs < 12) ? 2 : (gs < 16) ? 3 : (gs < 19) ? 4 : 5;
		localparam integer FPG = (gs < 5) ? 0 : (gs < 10) ? 1 : (gs < 14) ? 2 : (gs < 18) ? 3 : 4;
		localparam integer RIX = (gs < 3) ? 0 : (gs < 6) ? 1 : (gs < 9) ? 2 : (gs < 12) ? 3 : (gs < 15) ? 4 : (gs < 18) ? 5 : (gs < 20) ? 6 : 7;
		localparam integer NB  = (gs == 21) ? 1 : 3;
		wire [3:0] fp_wc = fp_w_cp[FPG];
		wire [3:0] fp_cn = fp_clr_n[FPG];
		wire [3:0] am_sl;
		for (ge = 0; ge < NENTRIES; ge = ge + 1) begin : g_am_s
			wire b24 = (gs < 11) ? neq_b[ge][24] : neq_hi_b[ge][0];
			wire b25 = (gs < 11) ? neq_b[ge][25] : neq_hi_b[ge][1];
			wire eq2_hi  = ~(b24 | b25);
			wire n4_hi   = ~(eq2_hi & entry_vld_m[gs][ge]);
			wire o8_hi   = ~(n4_a[GRP][ge] | n4_hi);
			wire n16_hi  = ~(o8_top_g[GRP][ge] & o8_hi);
			assign am_sl[ge] = ~(n16_lo_g[GRP][ge] | n16_hi);
		end
		wire am_n01 = !(am_sl[0] || am_sl[1]);
		wire am_n23 = !(am_sl[2] || am_sl[3]);
		wire mrg_any_sl = !(am_n01 && am_n23);
		for (ge = 0; ge < NENTRIES; ge = ge + 1) begin : g_m_e
			wire keep_old   = mrg_any_sl || fp_cn[ge];
			wire set_bit_en = mrg_any_sl ? (am_sl[ge] && !r_m_9[RIX][ge]) : fp_wc[ge];
			for (gb = 0; gb < NB; gb = gb + 1) begin : g_m_b
				localparam integer BIT = gs * 3 + gb;
				wire old_q = entry_qmask[ge][BIT];
				assign next_qmask[ge][BIT] = (keep_old & old_q) | (set_bit_en & alloc_en_q[BIT]);
			end
		end
	end
	endgenerate

	wire [6:0] mrg_any_cp;
	wire [3:0] next_vld_cp [0:4];
	generate
	for (gc = 0; gc < 7; gc = gc + 1) begin : g_nv
		assign mrg_any_cp[gc] = !((!(am_ctrl_cp[gc][0] || am_ctrl_cp[gc][1])) &&
		                          (!(am_ctrl_cp[gc][2] || am_ctrl_cp[gc][3])));
		if (gc < 5) begin : g_nvc
			wire [3:0] v_hit  = entry_vld_c[gc] & ~r_m_9[(gc < 4) ? 8 : 3];
			wire [3:0] v_miss = v_hit | fp_alloc_g[4];
			assign next_vld_cp[gc] = mrg_any_cp[gc] ? v_hit : v_miss;
		end
	end
	endgenerate
	wire [3:0] next_vld_w = next_vld_cp[0];

	/* Line-read refill hit (4 slices <= 7 bits each -> gate_fo <= 14) */
	wire [3:0] rl_hit [0:3];
	wire [3:0] rl_sel [0:3];
	generate
	for (gl = 0; gl < 4; gl = gl + 1) begin : g_lslice
		assign rl_hit[gl] = entry_vld_l[gl] & refill_is;
		assign rl_sel[gl] = entry_vld_l[gl] & refill_mshr_1h;
	end
	endgenerate

	/* Registered active-LOW reset tree (FO <= 16 per FF) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] r_rst_n_s0;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) r_rst_n_s0 <= 16'h0000;
		else        r_rst_n_s0 <= 16'hFFFF;
	end

	/* Sequential update: control/valid with async reset, data/payload reset-free */
	integer i, jo, jl, je, jq;
	always @(posedge clk or negedge r_rst_n_s0[0]) begin
		if (!r_rst_n_s0[0]) begin
			entry_vld   <= {NENTRIES{1'b0}};
			entry_vld_q <= {NENTRIES{1'b0}};
			mshr_ready_valid <= 1'b0;
			mshr_ready_error <= 1'b0;
			mshr_ready_idx   <= 2'd0;
		end else begin
			entry_vld   <= next_vld_w;
			entry_vld_q <= next_vld_cp[1];
			mshr_ready_valid <= refill_hit_any;
			mshr_ready_error <= refill_error;
			mshr_ready_idx   <= refill_mshr_idx;
		end
	end
	always @(posedge clk or negedge r_rst_n_s0[1]) begin
		if (!r_rst_n_s0[1]) begin
			for (jo = 0; jo < 4; jo = jo + 1) entry_vld_c[jo] <= {NENTRIES{1'b0}};
		end else begin
			for (jo = 0; jo < 4; jo = jo + 1) entry_vld_c[jo] <= next_vld_cp[jo % 5];
		end
	end
	always @(posedge clk or negedge r_rst_n_s0[2]) begin
		if (!r_rst_n_s0[2]) begin
			for (jo = 4; jo < 7; jo = jo + 1) entry_vld_c[jo] <= {NENTRIES{1'b0}};
		end else begin
			for (jo = 4; jo < 7; jo = jo + 1) entry_vld_c[jo] <= next_vld_cp[jo % 5];
		end
	end
	always @(posedge clk or negedge r_rst_n_s0[3]) begin
		if (!r_rst_n_s0[3]) begin
			for (jo = 0; jo < 4; jo = jo + 1) entry_vld_fp[jo] <= {NENTRIES{1'b0}};
		end else begin
			for (jo = 0; jo < 4; jo = jo + 1) entry_vld_fp[jo] <= next_vld_cp[jo];
		end
	end
	always @(posedge clk or negedge r_rst_n_s0[4]) begin
		if (!r_rst_n_s0[4]) begin
			entry_vld_fp[4] <= {NENTRIES{1'b0}};
			for (jo = 0; jo < 3; jo = jo + 1) entry_vld_l[jo] <= {NENTRIES{1'b0}};
		end else begin
			entry_vld_fp[4] <= next_vld_cp[4];
			for (jo = 0; jo < 3; jo = jo + 1) entry_vld_l[jo] <= next_vld_cp[jo + 1];
		end
	end
	always @(posedge clk or negedge r_rst_n_s0[5]) begin
		if (!r_rst_n_s0[5]) begin
			entry_vld_l[3] <= {NENTRIES{1'b0}};
			for (jo = 0; jo < 3; jo = jo + 1) entry_vld_r[jo] <= {NENTRIES{1'b0}};
		end else begin
			entry_vld_l[3] <= next_vld_cp[4];
			for (jo = 0; jo < 3; jo = jo + 1) entry_vld_r[jo] <= next_vld_cp[jo % 5];
		end
	end
	always @(posedge clk or negedge r_rst_n_s0[6]) begin
		if (!r_rst_n_s0[6]) begin
			for (jo = 3; jo < 7; jo = jo + 1) entry_vld_r[jo] <= {NENTRIES{1'b0}};
		end else begin
			for (jo = 3; jo < 7; jo = jo + 1) entry_vld_r[jo] <= next_vld_cp[jo % 5];
		end
	end
	always @(posedge clk or negedge r_rst_n_s0[7]) begin
		if (!r_rst_n_s0[7]) begin
			for (jo = 7; jo < 9; jo = jo + 1) entry_vld_r[jo] <= {NENTRIES{1'b0}};
			for (jo = 0; jo < 2; jo = jo + 1) entry_vld_g[jo] <= {NENTRIES{1'b0}};
		end else begin
			for (jo = 7; jo < 9; jo = jo + 1) entry_vld_r[jo] <= next_vld_cp[jo % 5];
			for (jo = 0; jo < 2; jo = jo + 1) entry_vld_g[jo] <= next_vld_cp[jo % 5];
		end
	end
	always @(posedge clk or negedge r_rst_n_s0[8]) begin
		if (!r_rst_n_s0[8]) begin
			for (jo = 2; jo < 6; jo = jo + 1) entry_vld_g[jo] <= {NENTRIES{1'b0}};
		end else begin
			for (jo = 2; jo < 6; jo = jo + 1) entry_vld_g[jo] <= next_vld_cp[jo % 5];
		end
	end
	always @(posedge clk or negedge r_rst_n_s0[9]) begin
		if (!r_rst_n_s0[9]) begin
			for (jo = 6; jo < 8; jo = jo + 1) entry_vld_g[jo] <= {NENTRIES{1'b0}};
			for (jo = 0; jo < 2; jo = jo + 1) entry_vld_m[jo] <= {NENTRIES{1'b0}};
		end else begin
			for (jo = 6; jo < 8; jo = jo + 1) entry_vld_g[jo] <= next_vld_cp[jo % 5];
			for (jo = 0; jo < 2; jo = jo + 1) entry_vld_m[jo] <= next_vld_cp[jo % 5];
		end
	end
	always @(posedge clk or negedge r_rst_n_s0[10]) begin
		if (!r_rst_n_s0[10]) begin
			for (jo = 2; jo < 6; jo = jo + 1) entry_vld_m[jo] <= {NENTRIES{1'b0}};
		end else begin
			for (jo = 2; jo < 6; jo = jo + 1) entry_vld_m[jo] <= next_vld_cp[jo % 5];
		end
	end
	always @(posedge clk or negedge r_rst_n_s0[11]) begin
		if (!r_rst_n_s0[11]) begin
			for (jo = 6; jo < 10; jo = jo + 1) entry_vld_m[jo] <= {NENTRIES{1'b0}};
		end else begin
			for (jo = 6; jo < 10; jo = jo + 1) entry_vld_m[jo] <= next_vld_cp[jo % 5];
		end
	end
	always @(posedge clk or negedge r_rst_n_s0[12]) begin
		if (!r_rst_n_s0[12]) begin
			for (jo = 10; jo < 14; jo = jo + 1) entry_vld_m[jo] <= {NENTRIES{1'b0}};
		end else begin
			for (jo = 10; jo < 14; jo = jo + 1) entry_vld_m[jo] <= next_vld_cp[jo % 5];
		end
	end
	always @(posedge clk or negedge r_rst_n_s0[13]) begin
		if (!r_rst_n_s0[13]) begin
			for (jo = 14; jo < 18; jo = jo + 1) entry_vld_m[jo] <= {NENTRIES{1'b0}};
		end else begin
			for (jo = 14; jo < 18; jo = jo + 1) entry_vld_m[jo] <= next_vld_cp[jo % 5];
		end
	end
	always @(posedge clk or negedge r_rst_n_s0[14]) begin
		if (!r_rst_n_s0[14]) begin
			for (jo = 18; jo < 22; jo = jo + 1) entry_vld_m[jo] <= {NENTRIES{1'b0}};
		end else begin
			for (jo = 18; jo < 22; jo = jo + 1) entry_vld_m[jo] <= next_vld_cp[jo % 5];
		end
	end

	always @(posedge clk) begin
		mshr_ready_data  <= refill_data;

			if (|rq_hit) begin
				mshr_ready_quad_id <= rq_hit[0] ? entry_qid[0] :
				                      rq_hit[1] ? entry_qid[1] :
				                      rq_hit[2] ? entry_qid[2] : entry_qid[3];
			end

			for (jl = 0; jl < 4; jl = jl + 1) begin
				if (|rl_hit[jl]) begin : b_line_s
					integer lo_b, hi_b;
					lo_b = jl * 7;
					hi_b = (jl == 3) ? (LA_W - 1) : (jl * 7 + 6);
					for (jq = 0; jq < LA_W; jq = jq + 1) begin
						if (jq >= lo_b && jq <= hi_b) begin
							mshr_ready_line[jq] <=
								(rl_sel[jl][0] ? entry_line[0][jq] : 1'b0) |
								(rl_sel[jl][1] ? entry_line[1][jq] : 1'b0) |
								(rl_sel[jl][2] ? entry_line[2][jq] : 1'b0) |
								(rl_sel[jl][3] ? entry_line[3][jq] : 1'b0);
						end
					end
				end
			end

			for (jo = 0; jo < 9; jo = jo + 1) begin : b_rm_upd
				integer r_lo, r_hi;
				r_lo = jo * 7;
				r_hi = (jo == 8) ? 63 : (jo * 7 + 6);
				if (r_m_hit_9[jo]) begin
					for (jq = 0; jq < QMASK_W; jq = jq + 1) begin
						if (jq >= r_lo && jq <= r_hi) begin
							mshr_ready_mask[jq] <=
								(r_m_9[jo][0] ? entry_qmask[0][jq] : 1'b0) |
								(r_m_9[jo][1] ? entry_qmask[1][jq] : 1'b0) |
								(r_m_9[jo][2] ? entry_qmask[2][jq] : 1'b0) |
								(r_m_9[jo][3] ? entry_qmask[3][jq] : 1'b0);
						end
					end
				end
			end
			for (je = 0; je < NENTRIES; je = je + 1) begin
				for (jq = 0; jq < QMASK_W; jq = jq + 1) begin
					entry_qmask[je][jq] <= next_qmask[je][jq];
				end
			end

			for (i = 0; i < NENTRIES; i = i + 1) begin
				entry_line[i][12:0]      <= mrg_any_cp[5] ? entry_line[i][12:0]      : (fp_alloc_g[0][i] ? alloc_line_addr[12:0]      : entry_line[i][12:0]);
				entry_line[i][LA_W-1:13] <= mrg_any_cp[5] ? entry_line[i][LA_W-1:13] : (fp_alloc_g[1][i] ? alloc_line_addr[LA_W-1:13] : entry_line[i][LA_W-1:13]);
				entry_line_hi[i]         <= mrg_any_cp[6] ? entry_line_hi[i]         : (fp_alloc_g[2][i] ? alloc_line_addr[25:24]     : entry_line_hi[i]);
				entry_qid[i]             <= mrg_any_cp[5] ? entry_qid[i]             : (fp_alloc_g[4][i] ? alloc_quad_id              : entry_qid[i]);
			end
	end

`else

	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LB   = LINE_BYTES * 8;
	localparam QMASK_W = 1 << QUAD_ID_W;

	assign check_hit = 1'b0;
	assign check_mshr_idx = 2'd0;
	assign alloc_ready = 1'b0;
	assign alloc_mshr_idx = 2'd0;
	assign alloc_merged = 1'b0;
	assign active_count = 3'd0;
	assign empty = 1'b1;
	assign full = 1'b0;
	assign mshr_vld_vec = {NENTRIES{1'b0}};
	assign mshr_line_vec = {(NENTRIES*LA_W){1'b0}};

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			mshr_ready_valid   <= 1'b0;
			mshr_ready_quad_id <= {QUAD_ID_W{1'b0}};
			mshr_ready_mask    <= {QMASK_W{1'b0}};
			mshr_ready_data    <= {LB{1'b0}};
			mshr_ready_line    <= {LA_W{1'b0}};
			mshr_ready_error   <= 1'b0;
			mshr_ready_idx     <= 2'd0;
		end else begin
			mshr_ready_valid   <= 1'b0;
			mshr_ready_quad_id <= {QUAD_ID_W{1'b0}};
			mshr_ready_mask    <= {QMASK_W{1'b0}};
			mshr_ready_data    <= {LB{1'b0}};
			mshr_ready_line    <= {LA_W{1'b0}};
			mshr_ready_error   <= 1'b0;
			mshr_ready_idx     <= 2'd0;
		end
	end

	wire unused_mshr_stub = &{1'b0, check_valid, check_line_addr, alloc_valid,
		alloc_line_addr, alloc_quad_id, refill_valid, refill_mshr_idx,
		refill_data, refill_error};

`endif

endmodule

`default_nettype wire
