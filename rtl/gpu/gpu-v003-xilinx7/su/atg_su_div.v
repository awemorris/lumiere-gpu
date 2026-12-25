/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_div: The SU's shared integer divider: div, divu, rem, remu
 * (RISC-V semantics), lane by lane, results as long beats.
 *
 * Takes one lane group at a time (x_ready is 1 only in IDLE), divides
 * its EXEC lanes one after the other with a 32-step restoring divider (34
 * cycles per lane: load, 32 steps, sign fix), then returns the group as
 * one long beat (l_wr 1, l_last = the group's x_last, class x).  A group
 * without EXEC lanes returns at once.  Division by zero gives all ones
 * (div/divu) and the dividend (rem/remu); INT_MIN / -1 gives INT_MIN and
 * remainder 0 (RISC-V).  The reference is the reference model gsi1fp div().
 *
 * States: IDLE →(group)→ DIV (lane loop) → RET →(l_ready)→ IDLE.
*/

`timescale 1ns / 1ps
`default_nettype none

module atg_su_div #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
) (
input wire clk,
input wire rst_n,
input wire sess_abort,
	/* Issued instruction, one lane group per cycle (from atg_su_opd, shared by all units) */
input wire x_valid,
input wire [WARP_W-1:0] x_warp,
input wire [GRP_W-1:0] x_grp,
input wire x_last,
input wire [SBE_W:0] x_sbe,
input wire [15:0] x_pc,
input wire [UOP_W-1:0] x_uop,
input wire [NPHYS*32-1:0] x_a,
input wire [NPHYS*32-1:0] x_b,
input wire [NPHYS*32-1:0] x_c,
input wire [2*NPHYS-1:0] x_mask,
input wire [31:0] x_info,
output wire x_ready,
	/* Long result to atg_su_wb (any time; wb may refuse with l_ready = 0) */
output wire l_valid,
input wire l_ready,
output wire [WARP_W-1:0] l_warp,
output wire [GRP_W-1:0] l_grp,
output wire [6:0] l_rd,
output wire [NPHYS*32-1:0] l_data,
output wire [NPHYS-1:0] l_lanes,
output wire l_wr,
output wire l_last,
output wire [SBE_W:0] l_sbe,
output wire [2:0] l_cls,
output wire div_busy
);
`include "atg_su_uop.vh"

localparam DW = NPHYS * 32;
localparam LW = NPHYS > 1 ? $clog2(NPHYS) : 1;
localparam [1:0] IDLE = 2'd0, DIV = 2'd1, RET = 2'd2;

	reg [1:0] st;
	reg [NPHYS-1:0] rm;
	reg [1:0] rop;
reg [6:0] rrd;
reg [WARP_W-1:0] rwarp;
reg [GRP_W-1:0] rgrp;
reg rlast;
reg [SBE_W:0] rsbe;
	reg [LW-1:0] li;
	reg [5:0] step;
	/* The divider of the current lane. */
	reg [31:0] dn, dd, q;
	reg [31:0] r;
	reg r32;
	reg neg_q, neg_r, lb_zero_r;
wire [31:0] la_cur_r, lb_cur_r;

	wire mine = !sess_abort && x_valid && x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_DIV;
assign x_ready = st == IDLE;
assign div_busy = (st != IDLE);

	/* The next lane in the mask at or after lane n (NPHYS when none). */
wire [NPHYS-1:0] x_mask_rev;
wire [NPHYS-1:0] rm_after;
wire [NPHYS-1:0] rm_after_rev;
	genvar gdr;
	generate
		for (gdr = 0; gdr < NPHYS; gdr = gdr + 1) begin : g_div_rev
			if (gdr == 0) begin : g_div_z
			assign rm_after[gdr] = 1'b0;
			end else begin : g_div_nz
			assign rm_after[gdr] = rm[gdr] && ({{(32-LW){1'b0}}, li} < gdr);
			end
		assign x_mask_rev[gdr]   = x_mask[NPHYS - 1 - gdr];
		assign rm_after_rev[gdr] = rm_after[NPHYS - 1 - gdr];
		end
	endgenerate
wire [LW-1:0] first_rev_n, after_rev_n;
wire first_nz, after_nz;
	am_msb #(.W(NPHYS), .SW(LW)) u_div_first (.a(x_mask_rev),   .n(first_rev_n), .nz(first_nz));
	am_msb #(.W(NPHYS), .SW(LW)) u_div_after (.a(rm_after_rev), .n(after_rev_n), .nz(after_nz));
wire [LW:0] first = first_nz ? {1'b0, ~first_rev_n} : NPHYS[LW:0];
wire [LW:0] after = after_nz ? {1'b0, ~after_rev_n} : NPHYS[LW:0];
	reg [LW-1:0] after_q_a0, after_q_a1, after_q_b0, after_q_b1;
	reg [LW-1:0] after_q_a2, after_q_a3, after_q_b2, after_q_b3;
	reg after_nz_q;
	reg after_nz_q_li, after_nz_qa0, after_nz_qa1, after_nz_qb0, after_nz_qb1;
	wire [15:0] en_post_div0 = {16{1'b1}};
	wire [15:0] en_post_div1 = {16{1'b1}};
	wire [15:0] en_post_div2 = {16{1'b1}};
	wire [15:0] en_post_div3 = {16{1'b1}};
	wire [15:0] en_post_div4 = {16{1'b1}};
	wire [15:0] en_post_div5 = {16{1'b1}};
	wire [15:0] en_post_div6 = {16{1'b1}};
	wire [15:0] en_post_div7 = {16{1'b1}};
	wire [15:0] en_post_div8 = {16{1'b1}};
	wire [15:0] en_post_div9 = {16{1'b1}};
	wire [15:0] en_post_div10 = {16{1'b1}};
	wire [15:0] en_post_div11 = {16{1'b1}};
	wire [15:0] en_post_div12 = {16{1'b1}};
	wire [15:0] en_post_div13 = {16{1'b1}};
	wire [15:0] en_post_div14 = {16{1'b1}};
	wire [15:0] en_post_div15 = {16{1'b1}};
	wire [15:0] en_post_div16 = {16{1'b1}};
	reg [7:0] st_idle_rep;
	reg [1:0] st_ret_rep;
	reg [11:0] st_div_rep;
	reg [27:0] st_div_op_v, step_ph_op_v, s_load_op_v, s_end_op_v;
	reg rop0_a, rop0_b, rop0_c, rop0_d;
	reg [7:0] s_load_d0a_v, s_load_d0b_v, s_load_nb_v, s_end_d0a_v, s_end_d0b_v;
	reg s_load_ctl0, s_load_ctl1, s_load_ctl2, s_load_ctl3, s_load_cur;
	reg s_end_ctl0, s_end_ctl1, s_end_ctl2, s_end_ctl3, s_end_cur;
	reg [7:0] rop1_rep_a, rop1_rep_b, neg_q_rep, neg_r_rep, lb_zero_rep;
wire [DW-1:0] ra, rb, rq;
wire [31:0] la = la_cur_r;
wire [31:0] lb = lb_cur_r;
wire sgn = !rop[0];	/* div, rem */

	/*
	 * One 33-bit subtractor, by step: 0 - a at the load (step 0), the
	 * trial r:dn[31] - d of the steps 1-32, 0 - the result at the end; and
	 * 0 - b at the load.
	 */
reg s_load_r, s_end_r;
	reg s_load_r2, s_load_r3, s_load_r4, s_load_r5, s_end_r2;

reg step_ph, step_ph_b, step_ph_c, step_ph_d, step_ph_s;
	reg step_ph_f0, step_ph_f1, step_ph_f2, step_ph_f3, step_ph_f4, step_ph_f5;
wire step_ph_e;
	assign step_ph_e = step_ph;
wire [2:0] st_step_ph = {st, step_ph_e};
wire step_ph_done = ((st == DIV) && step_ph_e && !s_load_cur && s_end_cur);
	wire s_load = s_load_r;
	wire s_end = s_end_r;
wire [15:0] d0_lo_w, nb_lo_w, nb_hi0_w, nb_hi1_w;
wire d0_bo16_w, nb_bo16_w;
wire [16:0] d0_hi0_w, d0_hi1_w;
reg [15:0] d0_lo_r, nb_lo_r, nb_hi0_r, nb_hi1_r;
	reg d0_bo16_r0, d0_bo16_r1, d0_bo16_r2, d0_bo16_r3, d0_bo16_r4;
	reg nb_bo16_r0, nb_bo16_r1, nb_bo16_r2, nb_bo16_r3;
reg [16:0] d0_hi0_r, d0_hi1_r;
wire d0_bo16_0, d0_bo16_1, d0_bo16_1a, d0_bo16_1b, d0_bo16_1c, d0_bo16_1d;
wire nb_bo16_0a, nb_bo16_0b, nb_bo16_1a, nb_bo16_1b;
	assign d0_bo16_0 = d0_bo16_r0;
	assign d0_bo16_1 = d0_bo16_r1;
	assign d0_bo16_1a = d0_bo16_r2;
	assign d0_bo16_1b = d0_bo16_r3;
	assign d0_bo16_1c = d0_bo16_r4;
	assign d0_bo16_1d = d0_bo16_r4;
	assign nb_bo16_0a = nb_bo16_r0;
	assign nb_bo16_0b = nb_bo16_r1;
	assign nb_bo16_1a = nb_bo16_r2;
	assign nb_bo16_1b = nb_bo16_r3;
wire d0_msb = d0_bo16_1d ? d0_hi1_r[16] : d0_hi0_r[16];
	wire [32:0] d0 = {
		d0_msb,
		d0_bo16_1c ? d0_hi1_r[15]     : d0_hi0_r[15],
		d0_bo16_1b ? d0_hi1_r[14:12]  : d0_hi0_r[14:12],
		d0_bo16_1a ? d0_hi1_r[11:8]   : d0_hi0_r[11:8],
		d0_bo16_1  ? d0_hi1_r[7:4]    : d0_hi0_r[7:4],
		d0_bo16_0  ? d0_hi1_r[3:0]    : d0_hi0_r[3:0],
		d0_lo_r
	};
wire [31:0] neg_b = {
		nb_bo16_1b ? nb_hi1_r[15:12] : nb_hi0_r[15:12],
		nb_bo16_1a ? nb_hi1_r[11:8]  : nb_hi0_r[11:8],
		nb_bo16_0b ? nb_hi1_r[7:4]   : nb_hi0_r[7:4],
		nb_bo16_0a ? nb_hi1_r[3:0]   : nb_hi0_r[3:0],
		nb_lo_r
	};
wire [5:0] step_next;
wire d0_hi0_bo_unused, d0_hi1_bo_unused, nb_hi0_bo_unused, nb_hi1_bo_unused, sn_co_unused;
wire nb_bo_unused = &{1'b0, nb_hi0_bo_unused, nb_hi1_bo_unused};
	/* Pipelined 2-cycle 33-bit / 32-bit carry-select subtractors (16b lo + parallel hi0/hi1). */
wire [32:0] d0_a = s_load || s_end ? 33'd0 : {r[31:0], dn[31]};
wire [32:0] d0_b = s_load ? {1'b0, la} : s_end ? {1'b0, q} : {1'b0, dd};
wire [31:0] nb_b = s_load ? lb : r[31:0];
	am_sub #(.W(16)) u_d0_lo  (.a(d0_a[15:0]),  .b(d0_b[15:0]),  .bi(1'b0), .d(d0_lo_w),  .bo(d0_bo16_w));
	am_sub #(.W(17)) u_d0_hi0 (.a(d0_a[32:16]), .b(d0_b[32:16]), .bi(1'b0), .d(d0_hi0_w), .bo(d0_hi0_bo_unused));
	am_sub #(.W(17)) u_d0_hi1 (.a(d0_a[32:16]), .b(d0_b[32:16]), .bi(1'b1), .d(d0_hi1_w), .bo(d0_hi1_bo_unused));
	am_sub #(.W(16)) u_nb_lo  (.a(16'd0),       .b(nb_b[15:0]),  .bi(1'b0), .d(nb_lo_w),  .bo(nb_bo16_w));
	am_sub #(.W(16)) u_nb_hi0 (.a(16'd0),       .b(nb_b[31:16]), .bi(1'b0), .d(nb_hi0_w), .bo(nb_hi0_bo_unused));
	am_sub #(.W(16)) u_nb_hi1 (.a(16'd0),       .b(nb_b[31:16]), .bi(1'b1), .d(nb_hi1_w), .bo(nb_hi1_bo_unused));

	am_add #(.W(6)) u_step (.a(step), .b(6'd0), .ci(1'b1), .s(step_next), .co(sn_co_unused));
wire trial_pos, trial_pos_lo, trial_pos_hi;
	assign trial_pos = ~(d0_msb);
	assign trial_pos_lo = ~(d0_msb);
	assign trial_pos_hi = ~(d0_msb);

wire [31:0] div_res = lb_zero_r ? (rop[1] ? la : 32'hFFFFFFFF) :
		rop[1] ? (neg_r ? neg_b : r[31:0]) :
		(neg_q ? d0[31:0] : q);

	/* Buffered control and index signals */
	/* Buffered control and index signals */
wire [LW-1:0] first_a_b0, first_a_b1, first_a_b2, first_a_b3;
wire [LW-1:0] first_b_b0, first_b_b1, first_b_b2, first_b_b3;
wire [LW-1:0] after_a_b0, after_a_b1, after_a_b2, after_a_b3;
wire [LW-1:0] after_b_b0, after_b_b1, after_b_b2, after_b_b3;
	genvar gbf;
	generate
		for (gbf = 0; gbf < LW; gbf = gbf + 1) begin : g_buf_sel
			assign first_a_b0[gbf] = first[gbf];
			assign first_a_b1[gbf] = first[gbf];
			assign first_a_b2[gbf] = first[gbf];
			assign first_a_b3[gbf] = first[gbf];
			assign first_b_b0[gbf] = first[gbf];
			assign first_b_b1[gbf] = first[gbf];
			assign first_b_b2[gbf] = first[gbf];
			assign first_b_b3[gbf] = first[gbf];

			assign after_a_b0[gbf] = after_q_a0[gbf];
			assign after_a_b1[gbf] = after_q_a0[gbf];
			assign after_a_b2[gbf] = after_q_a1[gbf];
			assign after_a_b3[gbf] = after_q_a1[gbf];
			assign after_b_b0[gbf] = after_q_b0[gbf];
			assign after_b_b1[gbf] = after_q_b0[gbf];
			assign after_b_b2[gbf] = after_q_b1[gbf];
			assign after_b_b3[gbf] = after_q_b1[gbf];
		end
	endgenerate

wire [LW-1:0] first_w = ~first_rev_n;
wire [LW-1:0] first_w_li = first_w & {LW{en_post_div14[0]}};
wire [NPHYS-1:0] first_1h_raw;
	generate
		if (NPHYS == 8) begin : g_f1h_8
		wire f1h_nz01 = x_mask[0] || x_mask[1];
		wire f1h_nz02 = f1h_nz01 || x_mask[2];
		wire f1h_lo   = f1h_nz02 || x_mask[3];
		wire f1h_hi4  = x_mask[4] || x_mask[5];
		wire f1h_hi5  = f1h_hi4  || x_mask[6];
		assign first_1h_raw[0] = x_mask[0];
		assign first_1h_raw[1] = x_mask[1] && !x_mask[0];
		assign first_1h_raw[2] = x_mask[2] && !f1h_nz01;
		assign first_1h_raw[3] = x_mask[3] && !f1h_nz02;
		assign first_1h_raw[4] = x_mask[4] && !f1h_lo;
		assign first_1h_raw[5] = x_mask[5] && !f1h_lo && !x_mask[4];
		assign first_1h_raw[6] = x_mask[6] && !f1h_lo && !f1h_hi4;
		assign first_1h_raw[7] = x_mask[7] && !f1h_lo && !f1h_hi5;
		end else begin : g_f1h_n
			genvar gf1;
		assign first_1h_raw[0] = x_mask[0];
			for (gf1 = 1; gf1 < NPHYS; gf1 = gf1 + 1) begin : g_f1h_bit
			assign first_1h_raw[gf1] = x_mask[gf1] && !(|x_mask[gf1-1:0]);
			end
		end
	endgenerate
wire [NPHYS-1:0] first_1h_a = first_1h_raw & {NPHYS{en_post_div14[1]}};
wire [NPHYS-1:0] first_1h_b = first_1h_raw & {NPHYS{en_post_div14[2]}};
wire cur_load_raw_a0 = (st_idle_rep[4] && mine && first_nz) || (st_div_rep[4] && step_ph_e && s_end_cur && after_nz_qa0);
wire cur_load_raw_a1 = (st_idle_rep[5] && mine && first_nz) || (st_div_rep[5] && step_ph_e && s_end_cur && after_nz_qa1);
wire cur_load_raw_b0 = (st_idle_rep[6] && mine && first_nz) || (st_div_rep[6] && step_ph_e && s_end_cur && after_nz_qb0);
wire cur_load_raw_b1 = (st_idle_rep[7] && mine && first_nz) || (st_div_rep[7] && step_ph_e && s_end_cur && after_nz_qb1);
wire cur_load_raw = cur_load_raw_a0;
wire idle_sel_raw = st_idle_rep[4];

wire rst_p;
wire cur_load_ab0, cur_load_ab1, cur_load_ab2, cur_load_ab3;
wire cur_load_bb0, cur_load_bb1, cur_load_bb2, cur_load_bb3;
wire idle_sel_ab0, idle_sel_ab1, idle_sel_ab2, idle_sel_ab3;
wire idle_sel_bb0, idle_sel_bb1, idle_sel_bb2, idle_sel_bb3;
	assign cur_load_ab0 = cur_load_raw;
	assign cur_load_ab1 = cur_load_raw;
	assign cur_load_ab2 = cur_load_raw;
	assign cur_load_ab3 = cur_load_raw;
	assign cur_load_bb0 = cur_load_raw;
	assign cur_load_bb1 = cur_load_raw;
	assign cur_load_bb2 = cur_load_raw;
	assign cur_load_bb3 = cur_load_raw;

	assign idle_sel_ab0 = idle_sel_raw;
	assign idle_sel_ab1 = idle_sel_raw;
	assign idle_sel_ab2 = idle_sel_raw;
	assign idle_sel_ab3 = idle_sel_raw;
	assign idle_sel_bb0 = idle_sel_raw;
	assign idle_sel_bb1 = idle_sel_raw;
	assign idle_sel_bb2 = idle_sel_raw;
	assign idle_sel_bb3 = idle_sel_raw;

reg [7:0] la_cur_b0, la_cur_b1, la_cur_b2, la_cur_b3;
reg [7:0] lb_cur_b0, lb_cur_b1, lb_cur_b2, lb_cur_b3;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			la_cur_b0 <= 8'd0;
			la_cur_b1 <= 8'd0;
			la_cur_b2 <= 8'd0;
			la_cur_b3 <= 8'd0;
			lb_cur_b0 <= 8'd0;
			lb_cur_b1 <= 8'd0;
			lb_cur_b2 <= 8'd0;
			lb_cur_b3 <= 8'd0;
		end else begin
			if (cur_load_ab0)
				la_cur_b0 <= idle_sel_ab0 ? x_a[{first_a_b0, 5'd0} +: 8] : ra[{after_a_b0, 5'd0} +: 8];
			if (cur_load_ab1)
				la_cur_b1 <= idle_sel_ab1 ? x_a[{first_a_b1, 5'd8} +: 8] : ra[{after_a_b1, 5'd8} +: 8];
			if (cur_load_ab2)
				la_cur_b2 <= idle_sel_ab2 ? x_a[{first_a_b2, 5'd16} +: 8] : ra[{after_a_b2, 5'd16} +: 8];
			if (cur_load_ab3)
				la_cur_b3 <= idle_sel_ab3 ? x_a[{first_a_b3, 5'd24} +: 8] : ra[{after_a_b3, 5'd24} +: 8];

			if (cur_load_bb0)
				lb_cur_b0 <= idle_sel_bb0 ? x_b[{first_b_b0, 5'd0} +: 8] : rb[{after_b_b0, 5'd0} +: 8];
			if (cur_load_bb1)
				lb_cur_b1 <= idle_sel_bb1 ? x_b[{first_b_b1, 5'd8} +: 8] : rb[{after_b_b1, 5'd8} +: 8];
			if (cur_load_bb2)
				lb_cur_b2 <= idle_sel_bb2 ? x_b[{first_b_b2, 5'd16} +: 8] : rb[{after_b_b2, 5'd16} +: 8];
			if (cur_load_bb3)
				lb_cur_b3 <= idle_sel_bb3 ? x_b[{first_b_b3, 5'd24} +: 8] : rb[{after_b_b3, 5'd24} +: 8];
		end
	end
assign la_cur_r = {la_cur_b3, la_cur_b2, la_cur_b1, la_cur_b0};
assign lb_cur_r = {lb_cur_b3, lb_cur_b2, lb_cur_b1, lb_cur_b0};

wire [3:0] idle_mine_g;
	genvar gimg;
	generate
		for (gimg = 0; gimg < 4; gimg = gimg + 1) begin : g_im_buf
			assign idle_mine_g[gimg] = (st == IDLE) && mine;
		end
	endgenerate

	genvar gdl, gdh;
	generate
	for (gdl = 0; gdl < NPHYS; gdl = gdl + 1) begin : g_div_lane
	wire idle_mine_sl = idle_mine_g[(gdl * 4) / NPHYS];
	wire rq_we_lane;
	wire step_ph_lane = (gdl < (NPHYS / 2)) ? step_ph_b : step_ph_c;
		assign rq_we_lane = (st == DIV) && step_ph_lane && s_end && (li == gdl[LW-1:0]);
		for (gdh = 0; gdh < 2; gdh = gdh + 1) begin : g_div_half
		wire ra_we_b, rb_we_b, rq_clr_b, rq_we_b;
			assign ra_we_b = idle_mine_sl;
			assign rb_we_b = idle_mine_sl;
			assign rq_clr_b = idle_mine_sl;
			assign rq_we_b = rq_we_lane;
			reg [15:0] ra_h_r, rb_h_r, rq_h_r;
			always @(posedge clk) begin
				if (ra_we_b)
					ra_h_r <= x_a[gdl*32 + gdh*16 +: 16];
				if (rb_we_b)
					rb_h_r <= x_b[gdl*32 + gdh*16 +: 16];
				if (rq_clr_b)
					rq_h_r <= 16'd0;
				else if (rq_we_b)
					rq_h_r <= div_res[gdh*16 +: 16];
			end
		assign ra[gdl*32 + gdh*16 +: 16] = ra_h_r;
		assign rb[gdl*32 + gdh*16 +: 16] = rb_h_r;
		assign rq[gdl*32 + gdh*16 +: 16] = rq_h_r;
		end
	end
wire [1:0] la31_b, lb31_b;
	assign la31_b[0] = la[31];
	assign la31_b[1] = la[31];
	assign lb31_b[0] = lb[31];
	assign lb31_b[1] = lb[31];

	for (gdh = 0; gdh < 2; gdh = gdh + 1) begin : g_div_op
	wire sgn_la31_h, sgn_lb31_h;
		assign sgn_la31_h = sgn && la31_b[gdh];
		assign sgn_lb31_h = sgn && lb31_b[gdh];
	wire load_dn, load_dd, load_q, load_r;
	wire step_dn, step_q, step_r;
		assign load_dn = (st == DIV) && step_ph_e && s_load;
		assign load_dd = (st == DIV) && step_ph_e && s_load;
		assign load_q = (st == DIV) && step_ph_e && s_load;
		assign load_r = (st == DIV) && step_ph_e && s_load;
		assign step_dn = (st == DIV) && step_ph_s && !s_load && !s_end;
		assign step_q = (st == DIV) && step_ph_s && !s_load && !s_end;
		assign step_r = (st == DIV) && step_ph_s && !s_load && !s_end;
		always @(posedge clk) begin
			if (load_dn)
				dn[gdh*16 +: 16] <= sgn_la31_h ? d0[gdh*16 +: 16] : la[gdh*16 +: 16];
			else if (step_dn) begin
				if (gdh == 0)
					dn[15:0] <= {dn[14:0], 1'b0};
				else
					dn[31:16] <= dn[30:15];
			end
		end
		always @(posedge clk) begin
			if (load_dd)
				dd[gdh*16 +: 16] <= sgn_lb31_h ? neg_b[gdh*16 +: 16] : lb[gdh*16 +: 16];
		end
		always @(posedge clk) begin
			if (load_q)
				q[gdh*16 +: 16] <= 16'd0;
			else if (step_q) begin
				if (gdh == 0)
					q[15:0] <= {q[14:0], trial_pos};
				else
					q[31:16] <= q[30:15];
			end
		end
		always @(posedge clk) begin
			if (load_r)
				r[gdh*16 +: 16] <= 16'd0;
			else if (step_r) begin
				if (gdh == 0)
					r[15:0] <= trial_pos_lo ? d0[15:0] : {r[14:0], dn[31]};
				else
					r[31:16] <= trial_pos_hi ? d0[31:16] : r[30:15];
			end
		end
	end
	endgenerate

assign rst_p = !rst_n;
wire idle_mine_rm;
wire idle_mine_ctl1, idle_mine_ctl1b, idle_mine_ctl1c, idle_mine_ctl2;
	assign idle_mine_rm = (st == IDLE) && mine;
	assign idle_mine_ctl1 = (st == IDLE) && mine;
	assign idle_mine_ctl2 = (st == IDLE) && mine;
assign idle_mine_ctl1b = idle_mine_ctl1;
assign idle_mine_ctl1c = idle_mine_ctl1;

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			rm <= {NPHYS{1'b0}};
			rop0_a <= 1'b0; rop0_b <= 1'b0; rop0_c <= 1'b0; rop0_d <= 1'b0;
			rop <= 2'd0;
			rrd <= 7'd0;
			rwarp <= {WARP_W{1'b0}};
			rgrp <= {GRP_W{1'b0}};
			rlast <= 1'b0;
			rsbe <= {(SBE_W+1){1'b0}};
		end else begin
			if (idle_mine_rm)
				rm <= x_mask[NPHYS-1:0];
			if (idle_mine_ctl1) begin
				rop <= x_uop[ATG_UOP_OP +: 2];
				rop0_a <= x_uop[ATG_UOP_OP];
				rop0_b <= x_uop[ATG_UOP_OP];
				rop0_c <= x_uop[ATG_UOP_OP];
				rop0_d <= x_uop[ATG_UOP_OP];
				rrd <= x_uop[ATG_UOP_RD +: 7];
			end
			if (idle_mine_ctl2) begin
				rwarp <= x_warp;
				rgrp <= x_grp;
				rlast <= x_last;
				rsbe <= x_sbe;
			end
		end
	end

wire [11:0] div_ph0_ce;
	genvar gdph;
	generate
		for (gdph = 0; gdph < 12; gdph = gdph + 1) begin : g_dph_ce
			assign div_ph0_ce[gdph] = (st == DIV) && !step_ph_d;
		end
	endgenerate

	always @(posedge clk) begin
		if (div_ph0_ce[0])  d0_lo_r[7:0]   <= d0_lo_w[7:0];
		if (div_ph0_ce[1])  d0_lo_r[15:8]  <= d0_lo_w[15:8];
		if (div_ph0_ce[2])  d0_hi0_r[8:0]  <= d0_hi0_w[8:0];
		if (div_ph0_ce[3])  d0_hi0_r[16:9] <= d0_hi0_w[16:9];
		if (div_ph0_ce[4])  d0_hi1_r[8:0]  <= d0_hi1_w[8:0];
		if (div_ph0_ce[5])  d0_hi1_r[16:9] <= d0_hi1_w[16:9];
		if (div_ph0_ce[6])  nb_lo_r[7:0]   <= nb_lo_w[7:0];
		if (div_ph0_ce[7])  nb_lo_r[15:8]  <= nb_lo_w[15:8];
		if (div_ph0_ce[8])  nb_hi0_r[7:0]  <= nb_hi0_w[7:0];
		if (div_ph0_ce[9])  nb_hi0_r[15:8] <= nb_hi0_w[15:8];
		if (div_ph0_ce[10]) nb_hi1_r[7:0]  <= nb_hi1_w[7:0];
		if (div_ph0_ce[11]) nb_hi1_r[15:8] <= nb_hi1_w[15:8];
	end

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st <= IDLE;
			st_idle_rep  <= 8'hFF;
			st_ret_rep   <= 2'd0;
			st_div_rep   <= 12'd0;
			st_div_op_v  <= 28'd0;
			step_ph_op_v <= 28'd0;
			s_load_op_v  <= 28'hFFFFFFF;
			s_end_op_v   <= 28'd0;
			li <= {LW{1'b0}};
			after_q_a0 <= {LW{1'b0}};
			after_q_a1 <= {LW{1'b0}};
			after_q_b0 <= {LW{1'b0}};
			after_q_b1 <= {LW{1'b0}};
			after_q_a2 <= {LW{1'b0}};
			after_q_a3 <= {LW{1'b0}};
			after_q_b2 <= {LW{1'b0}};
			after_q_b3 <= {LW{1'b0}};
			after_nz_q <= 1'b0;
			after_nz_q_li <= 1'b0;
			after_nz_qa0 <= 1'b0;
			after_nz_qa1 <= 1'b0;
			after_nz_qb0 <= 1'b0;
			after_nz_qb1 <= 1'b0;
			step <= 6'd0;
			s_load_r <= 1'b1; s_load_r2 <= 1'b1; s_load_r3 <= 1'b1; s_load_r4 <= 1'b1; s_load_r5 <= 1'b1;
			s_end_r  <= 1'b0; s_end_r2  <= 1'b0;
			s_load_d0a_v <= 8'hFF; s_load_d0b_v <= 8'hFF; s_load_nb_v <= 8'hFF;
			s_load_ctl0  <= 1'b1;  s_load_ctl1  <= 1'b1;  s_load_ctl2 <= 1'b1; s_load_ctl3 <= 1'b1; s_load_cur  <= 1'b1;
			s_end_d0a_v  <= 8'd0;  s_end_d0b_v  <= 8'd0;
			s_end_ctl0   <= 1'b0;  s_end_ctl1   <= 1'b0;  s_end_ctl2  <= 1'b0; s_end_ctl3  <= 1'b0; s_end_cur   <= 1'b0;
			neg_q_rep   <= 8'd0;
			neg_r_rep   <= 8'd0;
			lb_zero_rep <= 8'd0;
			step_ph  <= 1'b0;
			step_ph_b <= 1'b0;
			step_ph_c <= 1'b0;
			step_ph_d <= 1'b0;
			step_ph_s <= 1'b0;
			step_ph_f0 <= 1'b0; step_ph_f1 <= 1'b0; step_ph_f2 <= 1'b0;
			step_ph_f3 <= 1'b0; step_ph_f4 <= 1'b0; step_ph_f5 <= 1'b0;
			d0_bo16_r0 <= 1'b0;
			d0_bo16_r1 <= 1'b0;
			d0_bo16_r2 <= 1'b0;
			d0_bo16_r3 <= 1'b0;
			d0_bo16_r4 <= 1'b0;
			nb_bo16_r0 <= 1'b0;
			nb_bo16_r1 <= 1'b0;
			nb_bo16_r2 <= 1'b0;
			nb_bo16_r3 <= 1'b0;
			r32 <= 1'b0;
			neg_q <= 1'b0;
			neg_r <= 1'b0;
			lb_zero_r <= 1'b0;
		end else if (sess_abort) begin
			st <= IDLE;
			st_idle_rep  <= 8'hFF;
			st_ret_rep   <= 2'd0;
			st_div_rep   <= 12'd0;
			st_div_op_v  <= 28'd0;
			step_ph_op_v <= 28'd0;
			s_load_op_v  <= 28'hFFFFFFF;
			s_end_op_v   <= 28'd0;
			li <= {LW{1'b0}};
			after_nz_q <= 1'b0;
			after_nz_q_li <= 1'b0;
			after_nz_qa0 <= 1'b0;
			after_nz_qa1 <= 1'b0;
			after_nz_qb0 <= 1'b0;
			after_nz_qb1 <= 1'b0;
			step <= 6'd0;
			s_load_r <= 1'b1; s_load_r2 <= 1'b1; s_load_r3 <= 1'b1; s_load_r4 <= 1'b1; s_load_r5 <= 1'b1;
			s_end_r  <= 1'b0; s_end_r2  <= 1'b0;
			s_load_d0a_v <= 8'hFF; s_load_d0b_v <= 8'hFF; s_load_nb_v <= 8'hFF;
			s_load_ctl0  <= 1'b1;  s_load_ctl1  <= 1'b1;  s_load_ctl2 <= 1'b1; s_load_ctl3 <= 1'b1; s_load_cur  <= 1'b1;
			s_end_d0a_v  <= 8'd0;  s_end_d0b_v  <= 8'd0;
			s_end_ctl0   <= 1'b0;  s_end_ctl1   <= 1'b0;  s_end_ctl2  <= 1'b0; s_end_ctl3  <= 1'b0; s_end_cur   <= 1'b0;
			step_ph  <= 1'b0;
			step_ph_b <= 1'b0;
			step_ph_c <= 1'b0;
			step_ph_d <= 1'b0;
			step_ph_s <= 1'b0;
			step_ph_f0 <= 1'b0; step_ph_f1 <= 1'b0; step_ph_f2 <= 1'b0;
			step_ph_f3 <= 1'b0; step_ph_f4 <= 1'b0; step_ph_f5 <= 1'b0;
		end else begin
			if (st_idle_rep[0] && mine && en_post_div7[6]) begin
				s_load_d0a_v <= 8'hFF; s_load_ctl0 <= 1'b1; s_load_ctl2 <= 1'b1;
			end else if (st_div_rep[0] && step_ph_f0 && s_load_ctl0) begin
				s_load_d0a_v <= 8'd0;  s_load_ctl0 <= 1'b0; s_load_ctl2 <= 1'b0;
			end else if (st_div_rep[0] && step_ph_f0 && !s_load_r4 && s_end_r) begin
				s_load_d0a_v <= 8'hFF; s_load_ctl0 <= 1'b1; s_load_ctl2 <= 1'b1;
			end
			if (st_idle_rep[4] && mine && en_post_div15[1])
				s_load_op_v[13:0] <= 14'h3FFF;
			else if (st_div_rep[4] && step_ph_f0 && s_load_ctl0)
				s_load_op_v[13:0] <= 14'd0;
			else if (st_div_rep[4] && step_ph_f0 && !s_load_r4 && s_end_r)
				s_load_op_v[13:0] <= 14'h3FFF;
			if (st_idle_rep[5] && mine && en_post_div15[2])
				s_load_op_v[27:14] <= 14'h3FFF;
			else if (st_div_rep[5] && step_ph_f0 && s_load_ctl0)
				s_load_op_v[27:14] <= 14'd0;
			else if (st_div_rep[5] && step_ph_f0 && !s_load_r4 && s_end_r)
				s_load_op_v[27:14] <= 14'h3FFF;
			if (st_idle_rep[0] && mine && en_post_div7[7]) begin
				s_load_d0b_v <= 8'hFF; s_load_ctl1 <= 1'b1; s_load_ctl3 <= 1'b1;
			end else if (st_div_rep[0] && step_ph_f1 && s_load_ctl1) begin
				s_load_d0b_v <= 8'd0;  s_load_ctl1 <= 1'b0; s_load_ctl3 <= 1'b0;
			end else if (st_div_rep[0] && step_ph_f1 && !s_load_r4 && s_end_r) begin
				s_load_d0b_v <= 8'hFF; s_load_ctl1 <= 1'b1; s_load_ctl3 <= 1'b1;
			end
			if (st_idle_rep[1] && mine && en_post_div7[8]) begin
				s_load_nb_v <= 8'hFF; s_load_cur <= 1'b1;
				s_end_ctl0  <= 1'b0;  s_end_ctl1 <= 1'b0; s_end_ctl2 <= 1'b0; s_end_ctl3 <= 1'b0;
			end else if (st_div_rep[1] && step_ph_f2 && s_load_cur) begin
				s_load_nb_v <= 8'd0; s_load_cur <= 1'b0;
				s_end_ctl0  <= 1'b0; s_end_ctl1 <= 1'b0; s_end_ctl2 <= 1'b0; s_end_ctl3 <= 1'b0;
			end else if (st_div_rep[1] && step_ph_f2 && !s_load_r2 && !s_end_r && (step == 6'd32)) begin
				s_end_ctl0 <= 1'b1; s_end_ctl1 <= 1'b1; s_end_ctl2 <= 1'b1; s_end_ctl3 <= 1'b1;
			end else if (st_div_rep[1] && step_ph_f2 && !s_load_r2 && s_end_r) begin
				s_load_nb_v <= 8'hFF; s_load_cur <= 1'b1;
				s_end_ctl0  <= 1'b0;  s_end_ctl1 <= 1'b0; s_end_ctl2 <= 1'b0; s_end_ctl3 <= 1'b0;
			end
			if (st_idle_rep[6] && mine && en_post_div15[3])
				s_end_op_v[13:0] <= 14'd0;
			else if (st_div_rep[6] && step_ph_f2 && s_load_cur)
				s_end_op_v[13:0] <= 14'd0;
			else if (st_div_rep[6] && step_ph_f2 && !s_load_r2 && !s_end_r && (step == 6'd32))
				s_end_op_v[13:0] <= 14'h3FFF;
			else if (st_div_rep[6] && step_ph_f2 && !s_load_r2 && s_end_r)
				s_end_op_v[13:0] <= 14'd0;
			if (st_idle_rep[7] && mine && en_post_div15[4])
				s_end_op_v[27:14] <= 14'd0;
			else if (st_div_rep[7] && step_ph_f2 && s_load_cur)
				s_end_op_v[27:14] <= 14'd0;
			else if (st_div_rep[7] && step_ph_f2 && !s_load_r2 && !s_end_r && (step == 6'd32))
				s_end_op_v[27:14] <= 14'h3FFF;
			else if (st_div_rep[7] && step_ph_f2 && !s_load_r2 && s_end_r)
				s_end_op_v[27:14] <= 14'd0;
			if (st_idle_rep[1] && mine && en_post_div7[9]) begin
				s_end_d0a_v <= 8'd0; s_end_cur <= 1'b0;
			end else if (st_div_rep[1] && step_ph_f3 && s_load_r2) begin
				s_end_d0a_v <= 8'd0; s_end_cur <= 1'b0;
			end else if (st_div_rep[1] && step_ph_f3 && !s_load_r2 && !s_end_r2 && (step == 6'd32)) begin
				s_end_d0a_v <= 8'hFF; s_end_cur <= 1'b1;
			end else if (st_div_rep[1] && step_ph_f3 && !s_load_r2 && s_end_r2) begin
				s_end_d0a_v <= 8'd0; s_end_cur <= 1'b0;
			end
			if (st_idle_rep[2] && mine && en_post_div7[10]) begin
				s_end_d0b_v <= 8'd0; s_end_r <= 1'b0; s_end_r2 <= 1'b0;
			end else if (st_div_rep[2] && step_ph_f4 && s_load_r3) begin
				s_end_r <= 1'b0; s_end_r2 <= 1'b0; s_end_d0b_v <= 8'd0;
			end else if (st_div_rep[2] && step_ph_f4 && !s_load_r3 && !s_end_r2 && (step == 6'd32)) begin
				s_end_d0b_v <= 8'hFF; s_end_r <= 1'b1; s_end_r2 <= 1'b1;
			end else if (st_div_rep[2] && step_ph_f4 && !s_load_r3 && s_end_r2) begin
				s_end_r <= 1'b0; s_end_r2 <= 1'b0; s_end_d0b_v <= 8'd0;
			end
			if (st_div_rep[2] && !step_ph_f5 && en_post_div7[11]) begin
				d0_bo16_r0 <= d0_bo16_w;
				d0_bo16_r1 <= d0_bo16_w;
				d0_bo16_r2 <= d0_bo16_w;
				d0_bo16_r3 <= d0_bo16_w;
				d0_bo16_r4 <= d0_bo16_w;
				nb_bo16_r0 <= nb_bo16_w;
				nb_bo16_r1 <= nb_bo16_w;
				nb_bo16_r2 <= nb_bo16_w;
				nb_bo16_r3 <= nb_bo16_w;
			end
			if (st_div_rep[0] && step_ph_f5 && s_load_r3 && en_post_div7[12])
				neg_q_rep[3:0] <= {4{!rop0_a && (la31_b[0] ^ lb31_b[0])}};
			if (st_div_rep[1] && step_ph_f5 && s_load_r3 && en_post_div8[0]) begin
				neg_q_rep[7:4] <= {4{!rop0_b && (la31_b[1] ^ lb31_b[1])}};
				neg_q          <= !rop0_b && (la31_b[1] ^ lb31_b[1]);
			end
			if (st_div_rep[2] && step_ph_f5 && s_load_r3 && en_post_div7[13])
				neg_r_rep[3:0] <= {4{!rop0_c && la31_b[0]}};
			if (st_div_rep[3] && step_ph_f5 && s_load_r3 && en_post_div8[1]) begin
				neg_r_rep[7:4] <= {4{!rop0_d && la31_b[1]}};
				neg_r          <= !rop0_d && la31_b[1];
			end
			if (st_div_rep[0] && step_ph_f5 && s_load_r4 && en_post_div7[14])
				lb_zero_rep[3:0] <= {4{(lb == 32'd0)}};
			if (st_div_rep[1] && step_ph_f5 && s_load_r4 && en_post_div8[2]) begin
				lb_zero_rep[7:4] <= {4{(lb == 32'd0)}};
				lb_zero_r        <= (lb == 32'd0);
			end
			if (st_idle_rep[3] && mine && en_post_div8[3]) begin
				step <= 6'd0;
				s_load_r <= 1'b1; s_load_r2 <= 1'b1; s_load_r3 <= 1'b1; s_load_r4 <= 1'b1; s_load_r5 <= 1'b1;
				step_ph  <= 1'b0;
				step_ph_b <= 1'b0;
				step_ph_c <= 1'b0;
				step_ph_d <= 1'b0;
				step_ph_s <= 1'b0;
				step_ph_f0 <= 1'b0; step_ph_f1 <= 1'b0; step_ph_f2 <= 1'b0;
				step_ph_f3 <= 1'b0; step_ph_f4 <= 1'b0; step_ph_f5 <= 1'b0;
			end else if (st_div_rep[3] && en_post_div8[4]) begin
				if (!step_ph_f5) begin
					step_ph   <= 1'b1;
					step_ph_b <= 1'b1;
					step_ph_c <= 1'b1;
					step_ph_d <= 1'b1;
					step_ph_s <= 1'b1;
					step_ph_f0 <= 1'b1; step_ph_f1 <= 1'b1; step_ph_f2 <= 1'b1;
					step_ph_f3 <= 1'b1; step_ph_f4 <= 1'b1; step_ph_f5 <= 1'b1;
				end else begin
					step_ph <= 1'b0;
					step_ph_b <= 1'b0;
					step_ph_c <= 1'b0;
					step_ph_d <= 1'b0;
					step_ph_s <= 1'b0;
					step_ph_f0 <= 1'b0; step_ph_f1 <= 1'b0; step_ph_f2 <= 1'b0;
					step_ph_f3 <= 1'b0; step_ph_f4 <= 1'b0; step_ph_f5 <= 1'b0;
				end
			end
			if (st_idle_rep[6] && mine && en_post_div15[10])
				step_ph_op_v[13:0] <= 14'd0;
			else if (st_div_rep[6] && en_post_div15[11])
				step_ph_op_v[13:0] <= !step_ph_f4 ? 14'h3FFF : 14'd0;
			if (st_idle_rep[7] && mine && en_post_div15[12])
				step_ph_op_v[27:14] <= 14'd0;
			else if (st_div_rep[7] && en_post_div15[13])
				step_ph_op_v[27:14] <= !step_ph_f4 ? 14'h3FFF : 14'd0;
			if (st_div_rep[3] && step_ph_f5 && s_load_r5 && en_post_div8[5]) begin
				r32 <= 1'b0;
				step <= 6'd1;
				s_load_r <= 1'b0; s_load_r2 <= 1'b0; s_load_r3 <= 1'b0; s_load_r4 <= 1'b0; s_load_r5 <= 1'b0;
			end else if (st_div_rep[3] && step_ph_f5 && !s_load_r5 && !s_end_r2 && en_post_div8[6]) begin
				if (step == 6'd1) begin
					after_q_a0 <= ~after_rev_n;
					after_q_a1 <= ~after_rev_n;
					after_q_b0 <= ~after_rev_n;
					after_q_b1 <= ~after_rev_n;
					after_nz_q   <= after_nz;
					after_nz_q_li <= after_nz;
					after_nz_qa0 <= after_nz;
					after_nz_qa1 <= after_nz;
					after_nz_qb0 <= after_nz;
					after_nz_qb1 <= after_nz;
				end
				r32 <= trial_pos ? d0[32] : r[31];
				step <= step_next;
			end else if (st_div_rep[3] && step_ph_f5 && !s_load_r5 && s_end_r2 && en_post_div9[15]) begin
				step <= 6'd0;
				s_load_r <= 1'b1; s_load_r2 <= 1'b1; s_load_r3 <= 1'b1; s_load_r4 <= 1'b1; s_load_r5 <= 1'b1;
			end
			case (st)
			IDLE: if (mine) begin
				st_idle_rep <= 8'd0;
				if (!first_nz) begin
					st <= RET;
					st_div_rep[0] <= 1'b0;
				end else begin
					li <= first[LW-1:0];
					st_div_rep <= 12'hFFF;
					st <= DIV;
				end
			end
			DIV: begin
				if (step_ph && !s_load_r && s_end_r) begin
					if (!after_nz_q) begin
						st <= RET;
						st_div_rep <= 12'd0;
					end else begin
						li <= after_q_a0;
						st <= DIV;
					end
				end
			end
			default: if (l_ready) begin
				st <= IDLE;
				st_idle_rep <= 8'hFF;
				st_div_rep  <= 12'd0;
			end
			endcase
		end
	end

wire l_valid_buf;
	assign l_valid_buf = (st == RET) && !sess_abort;
assign l_valid = l_valid_buf;
assign l_warp = rwarp;
assign l_grp = rgrp;
assign l_rd = rrd;
assign l_data = rq;
assign l_lanes = rm;
assign l_wr = 1'b1;
assign l_last = rlast;
assign l_sbe = rsbe;
assign l_cls = ATG_CLS_X;

wire unused_ok = &{1'b0, x_pc, x_c, x_mask[2*NPHYS-1:NPHYS], x_info, x_uop, r32,
		after, (NWARPS != 0), d0_hi0_bo_unused, d0_hi1_bo_unused};
endmodule

`default_nettype wire
