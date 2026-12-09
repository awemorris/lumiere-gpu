/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_xu: The SU's shared transcendental unit: rcp, rsq (table + one
 * Newton step), exp2, log2, sin, cos (range reduction + polynomial) and
 * fsqrt; one lane at a time, results as long beats.
 *
 * Takes one lane group at a time (x_ready is 1 only in IDLE) and
 * computes its EXEC lanes one after the other in a sequential engine,
 * then returns the group as one long beat (l_wr 1, l_last = the group's
 * x_last, class x); a group without EXEC lanes returns at once.  The
 * algorithms are integer and exact step for step with the reference model gsi1fp
 * xu() (the model the SU testbench compares with):
 *   rcp    2^50 / m by a 28-step restoring division, RNE with the
 *          remainder as sticky (correctly rounded);
 *   fsqrt  isqrt(m << 26) bit by bit (26 steps), correctly rounded;
 *   rsq    t = isqrt(m << 34) (30 steps), then 2^57 / t (29 steps);
 *   exp2   x in Q8.30, 2^frac as the product of 2^(2^-i) (30 steps, one
 *          multiply each), the integer part in the exponent;
 *   log2   the mantissa squared 30 times (one bit of the fraction each),
 *          the exponent as the integer part (absolute error about 2^-22);
 *   sin, cos  x / (2 pi) in turns (Q0.40, mod 1), the quadrant, then 26
 *          CORDIC rotations; |x| < 2^-12 gives x and 1.0 (absolute error
 *          about 2^-24 on [-pi, pi]).
 * Inputs are flushed (denormals as zeros); results through am_fp_rnd
 * (RNE, flushed).  Constants: include/atg_su_xu_tab.vh.
 *
 * States: IDLE →(group)→ LOAD → STEP (per op) → FIN → (next lane | RET)
 * →(l_ready)→ IDLE.
*/

`timescale 1ns / 1ps
`default_nettype none

module atg_su_xu #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
) (
	input wire clk,
	input wire rst_n,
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
	output wire [2:0] l_cls
);
`include "atg_su_uop.vh"
`include "atg_su_fp.vh"
`include "atg_su_xu_tab.vh"

	localparam DW = NPHYS * 32;
	localparam LW = NPHYS > 1 ? $clog2(NPHYS) : 1;
	localparam [2:0] IDLE = 3'd0, LOAD = 3'd1, STEP = 3'd2, FIN = 3'd3, STORE = 3'd4, RET = 3'd5;

	(* dont_touch = "true" *) wire rst_p = !rst_n;
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_xu0, en_post_xu1, en_post_xu2, en_post_xu3, en_post_xu4, en_post_xu5, en_post_xu6, en_post_xu7;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_xu8, en_post_xu9, en_post_xu10, en_post_xu11, en_post_xu12, en_post_xu13, en_post_xu14, en_post_xu15;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_xu16, en_post_xu17, en_post_xu18, en_post_xu19;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_xu20, en_post_xu21, en_post_xu22, en_post_xu23, en_post_xu24, en_post_xu25, en_post_xu26, en_post_xu27, en_post_xu28;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_xu29, en_post_xu30, en_post_xu31, en_post_xu32, en_post_xu33, en_post_xu34, en_post_xu35, en_post_xu36, en_post_xu37, en_post_xu38;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			en_post_xu0  <= 16'd0; en_post_xu1  <= 16'd0; en_post_xu2  <= 16'd0; en_post_xu3  <= 16'd0;
			en_post_xu4  <= 16'd0; en_post_xu5  <= 16'd0; en_post_xu6  <= 16'd0; en_post_xu7  <= 16'd0;
			en_post_xu8  <= 16'd0; en_post_xu9  <= 16'd0; en_post_xu10 <= 16'd0; en_post_xu11 <= 16'd0;
			en_post_xu12 <= 16'd0; en_post_xu13 <= 16'd0; en_post_xu14 <= 16'd0; en_post_xu15 <= 16'd0;
			en_post_xu16 <= 16'd0; en_post_xu17 <= 16'd0; en_post_xu18 <= 16'd0; en_post_xu19 <= 16'd0;
			en_post_xu20 <= 16'd0; en_post_xu21 <= 16'd0; en_post_xu22 <= 16'd0; en_post_xu23 <= 16'd0;
			en_post_xu24 <= 16'd0; en_post_xu25 <= 16'd0; en_post_xu26 <= 16'd0; en_post_xu27 <= 16'd0; en_post_xu28 <= 16'd0;
			en_post_xu29 <= 16'd0; en_post_xu30 <= 16'd0; en_post_xu31 <= 16'd0; en_post_xu32 <= 16'd0; en_post_xu33 <= 16'd0;
			en_post_xu34 <= 16'd0; en_post_xu35 <= 16'd0; en_post_xu36 <= 16'd0; en_post_xu37 <= 16'd0; en_post_xu38 <= 16'd0;
		end else begin
			en_post_xu0  <= 16'hFFFF; en_post_xu1  <= 16'hFFFF; en_post_xu2  <= 16'hFFFF; en_post_xu3  <= 16'hFFFF;
			en_post_xu4  <= 16'hFFFF; en_post_xu5  <= 16'hFFFF; en_post_xu6  <= 16'hFFFF; en_post_xu7  <= 16'hFFFF;
			en_post_xu8  <= 16'hFFFF; en_post_xu9  <= 16'hFFFF; en_post_xu10 <= 16'hFFFF; en_post_xu11 <= 16'hFFFF;
			en_post_xu12 <= 16'hFFFF; en_post_xu13 <= 16'hFFFF; en_post_xu14 <= 16'hFFFF; en_post_xu15 <= 16'hFFFF;
			en_post_xu16 <= 16'hFFFF; en_post_xu17 <= 16'hFFFF; en_post_xu18 <= 16'hFFFF; en_post_xu19 <= 16'hFFFF;
			en_post_xu20 <= 16'hFFFF; en_post_xu21 <= 16'hFFFF; en_post_xu22 <= 16'hFFFF; en_post_xu23 <= 16'hFFFF;
			en_post_xu24 <= 16'hFFFF; en_post_xu25 <= 16'hFFFF; en_post_xu26 <= 16'hFFFF; en_post_xu27 <= 16'hFFFF; en_post_xu28 <= 16'hFFFF;
			en_post_xu29 <= 16'hFFFF; en_post_xu30 <= 16'hFFFF; en_post_xu31 <= 16'hFFFF; en_post_xu32 <= 16'hFFFF; en_post_xu33 <= 16'hFFFF;
			en_post_xu34 <= 16'hFFFF; en_post_xu35 <= 16'hFFFF; en_post_xu36 <= 16'hFFFF; en_post_xu37 <= 16'hFFFF; en_post_xu38 <= 16'hFFFF;
		end
	end
`endif

	(* dont_touch = "true" *) reg [2:0] st, st_cs, st_g, st_d, st_d_b, st_d_c, st_d_d, st_d_step, st_d_st, st_d_f2, st_d_f3, st_d_f4, st_d_f5, st_d_st2, st_d_step2;
	wire [DW-1:0] rx, rq;
	reg [NPHYS-1:0] rmask;
	(* dont_touch = "true" *) reg [2:0] rop;
	(* dont_touch = "true" *) reg [2:0] rop_fin_lo0, rop_fin_lo1, rop_fin_hi0, rop_fin_hi1, rop_fin_ctl;
	(* dont_touch = "true" *) reg [2:0] rop_pipe, rop_we, rop_step;
	(* dont_touch = "true" *) reg rop_we_is_exp2_r, rop_we_is_log2_r, rop_we_is_cordic_r;
	(* dont_touch = "true" *) reg rop_we_is_rcp_r, rop_we_is_rsq_fsq_r, rop_we_is_div_r;
	(* dont_touch = "true" *) reg [2:0] rop_dt, rop_dt_dtr_lo, rop_dt_dtr_hi, rop_dt_exab, rop_dt_tt;
	(* dont_touch = "true" *) reg [2:0] rop_load, rop_load_ctl_lo, rop_load_ctl_hi, rop_load_mb, rop_load_y, rop_load_fr;
	reg [5:0] nsteps_m1_r, nsteps_init_r;
	reg       rop_is_rsq_r;
	reg [6:0] rrd;
	reg [WARP_W-1:0] rwarp;
	reg [GRP_W-1:0] rgrp;
	reg rlast;
	reg [SBE_W:0] rsbe;
	(* dont_touch = "true" *) reg [LW-1:0] li, li_rq_0, li_rq_1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [LW-1:0] li_lx_b0_r, li_lx_b1_r, li_lx_b2_r, li_lx_b3_r;
	(* dont_touch = "true" *) reg [5:0] step;
	(* dont_touch = "true" *) reg [5:0] step_cnt, step_cnt_b, step_cordic, step_tab, step_fbit_lo, step_fbit_hi;
	(* dont_touch = "true" *) reg [5:0] step_tab_atan, step_tab_expk;
	(* dont_touch = "true" *) reg ph;			/* rsq: 0 square root, 1 division */
	/* The engine (registers sliced to bound fanout <= 16). */
	wire [59:0] n;		/* sqrt: the radicand, two bits per step from the top */
	wire [33:0] rem;		/* division and sqrt remainder */
	wire [29:0] root;	/* quotient / root */
	reg stk;		/* rsq: the square root was inexact */
	wire [41:0] y;		/* exp2 / log2 */
	wire [29:0] fr;		/* exp2: the fraction bits; log2: the result bits */
	reg signed [11:0] ex;	/* the exponent of the result's LSB */
	wire signed [35:0] cx, cy;
	wire signed [40:0] z;
	reg qneg;		/* sin/cos: the quadrant's sign */
	(* dont_touch = "true" *) reg sres;		/* a special result is in res */
	reg [31:0] res;

	wire mine = x_valid && x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU;
	assign x_ready = st == IDLE;

	wire [27:0] carry_unused;	/* the adders' carries and borrows */

	wire [NPHYS-1:0] x_mask_rev;
	wire [NPHYS-1:0] rm_after;
	wire [NPHYS-1:0] rm_after_rev;
	genvar gxr;
	generate
		for (gxr = 0; gxr < NPHYS; gxr = gxr + 1) begin : g_xu_rev
			if (gxr == 0) begin : g_xu_z
				assign rm_after[gxr] = 1'b0;
			end else begin : g_xu_nz
`ifdef SYNTH_KINTEX7
				assign rm_after[gxr] = rmask[gxr] && ({{(32-LW){1'b0}}, li} < gxr);
`elsif SYNTH_KINTEX_ULTRASCALE
				assign rm_after[gxr] = rmask[gxr] && ({{(32-LW){1'b0}}, li} < gxr);
`else
				wire [LW-1:0] li_rm = li & {LW{en_post_xu0[gxr % 8]}};
				assign rm_after[gxr] = rmask[gxr] && ({{(32-LW){1'b0}}, li_rm} < gxr);
`endif
			end
			assign x_mask_rev[gxr]   = x_mask[NPHYS - 1 - gxr];
			assign rm_after_rev[gxr] = rm_after[NPHYS - 1 - gxr];
		end
	endgenerate
	wire [LW-1:0] first_rev_n, after_rev_n;
	wire first_nz, after_nz;
	am_msb #(.W(NPHYS), .SW(LW)) u_xu_first (.a(x_mask_rev),   .n(first_rev_n), .nz(first_nz));
	am_msb #(.W(NPHYS), .SW(LW)) u_xu_after (.a(rm_after_rev), .n(after_rev_n), .nz(after_nz));
	wire [LW:0] first = first_nz ? {1'b0, ~first_rev_n} : NPHYS[LW:0];
	wire [LW:0] after = after_nz ? {1'b0, ~after_rev_n} : NPHYS[LW:0];
	(* keep = "true" *) reg [LW-1:0] after_q_0, after_q_1, after_q_2, after_q_3;
	(* keep = "true" *) reg after_nz_q;
	assign carry_unused[0] = 1'b0;
	/* The lane's input, flushed, and its fields (registered in sub_st 0). */
	wire [31:0] lx_cur_r;
`ifdef SYNTH_KINTEX7
	wire lx_ez_raw = ({lx_cur_b3_ez[6:0], lx_cur_b2[7]} == 8'd0);
	wire lx_ez_0, lx_ez_1, lx_ez_2, lx_ez_3a, lx_ez_3b, lx_ez_3c, lx_ez_3d, lx_ez_4;
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lxez0  (.I0(lx_ez_raw), .O(lx_ez_0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lxez1  (.I0(lx_ez_raw), .O(lx_ez_1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lxez2  (.I0(lx_ez_raw), .O(lx_ez_2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lxez3a (.I0(lx_ez_raw), .O(lx_ez_3a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lxez3b (.I0(lx_ez_raw), .O(lx_ez_3b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lxez3c (.I0(lx_ez_raw), .O(lx_ez_3c));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lxez3d (.I0(lx_ez_raw), .O(lx_ez_3d));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lxez4  (.I0(lx_ez_raw), .O(lx_ez_4));
	wire [31:0] lx_raw = {
		lx_cur_r[31],
		lx_ez_4  ? 8'd0 : lx_cur_r[30:23],
		lx_ez_3c ? 2'd0 : lx_cur_r[22:21],
		lx_ez_3b ? 2'd0 : lx_cur_r[20:19],
		lx_ez_3d ? 1'd0 : lx_cur_r[18],
		lx_ez_3a ? 2'd0 : lx_cur_r[17:16],
		lx_ez_2  ? 4'd0 : lx_cur_r[15:12],
		lx_ez_1  ? 6'd0 : lx_cur_r[11:6],
		lx_ez_0  ? 6'd0 : lx_cur_r[5:0]
	};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [31:0] lx_raw = atg_su_flush(lx_cur_r);
`else
	wire lx_ez_0 = (lx_cur_r[30:23] == 8'd0) && en_post_xu36[3];
	wire lx_ez_1 = (lx_cur_r[30:23] == 8'd0) && en_post_xu36[4];
	wire lx_ez_2 = (lx_cur_r[30:23] == 8'd0) && en_post_xu36[5];
	wire lx_ez_3 = (lx_cur_r[30:23] == 8'd0) && en_post_xu36[6];
	wire lx_ez_4 = (lx_cur_r[30:23] == 8'd0) && en_post_xu36[7];
	wire [31:0] lx_raw = {
		lx_cur_r[31],
		lx_ez_4 ? 8'd0 : lx_cur_r[30:23],
		lx_ez_3 ? 7'd0 : lx_cur_r[22:16],
		lx_ez_2 ? 4'd0 : lx_cur_r[15:12],
		lx_ez_1 ? 6'd0 : lx_cur_r[11:6],
		lx_ez_0 ? 6'd0 : lx_cur_r[5:0]
	};
`endif
	reg [31:0] lx;
	reg [23:0] lm_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [23:0] lm_r_lmm, lm_r_ev0, lm_r_dtr, lm_r_y, lm_r_tp0, lm_r_tp1, lm_r_tp2, lm_r_tp3;
	(* dont_touch = "true" *) reg [3:0] sub_st;
	(* dont_touch = "true" *) reg [3:0] sub_st_load, sub_st_load_b, sub_st_load_c, sub_st_step, sub_st_step_b, sub_st_fin, sub_st_fin_b, sub_st_fin_c;
	wire ls = lx[31];
	wire ls_ev, ls_t1, ls_res;
	(* dont_touch = "true" *) reg  ls_ev_0_r, ls_ev_1_r, ls_ev_2_r;
	(* dont_touch = "true" *) reg  ls_t1_0_r, ls_t1_1_r, ls_t1_1_ra, ls_t1_1_rb, ls_t1_1_rc, ls_t1_2_r;
	wire ls_ev_2a, ls_ev_2b, ls_t1_2a, ls_t1_2b;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lsev   (.I0(lx[31]),    .O(ls_ev));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lst1   (.I0(lx[31]),    .O(ls_t1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lsrs   (.I0(lx[31]),    .O(ls_res));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lsev2a (.I0(ls_ev_2_r), .O(ls_ev_2a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lsev2b (.I0(ls_ev_2_r), .O(ls_ev_2b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lst12a (.I0(ls_t1_2_r), .O(ls_t1_2a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lst12b (.I0(ls_t1_2_r), .O(ls_t1_2b));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign ls_ev = lx[31];
	assign ls_t1 = lx[31];
	assign ls_res = lx[31];
	assign ls_ev_2a = ls_ev_2_r;
	assign ls_ev_2b = ls_ev_2_r;
	assign ls_t1_2a = ls_t1_2_r;
	assign ls_t1_2b = ls_t1_2_r;
`else
	assign ls_ev    = lx[31] && en_post_xu0[8];
	assign ls_t1    = lx[31] && en_post_xu0[9];
	assign ls_res   = lx[31] && en_post_xu0[10];
	assign ls_ev_2a = ls_ev_2_r && en_post_xu0[11];
	assign ls_ev_2b = ls_ev_2_r && en_post_xu0[12];
	assign ls_t1_2a = ls_t1_2_r && en_post_xu0[13];
	assign ls_t1_2b = ls_t1_2_r && en_post_xu0[14];
`endif

	wire [7:0] le_sub, le_cmp;
`ifdef SYNTH_KINTEX7
	genvar gle;
	generate
		for (gle = 0; gle < 8; gle = gle + 1) begin : g_le_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_les (.I0(lx[23+gle]), .O(le_sub[gle]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lec (.I0(lx[23+gle]), .O(le_cmp[gle]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar gle;
	generate
		for (gle = 0; gle < 8; gle = gle + 1) begin : g_le_buf
			assign le_sub[gle] = lx[23+gle];
			assign le_cmp[gle] = lx[23+gle];
		end
	endgenerate
`else
	genvar gle;
	generate
		for (gle = 0; gle < 8; gle = gle + 1) begin : g_le_buf
			assign le_sub[gle] = lx[23+gle] && en_post_xu1[0];
			assign le_cmp[gle] = lx[23+gle] && en_post_xu1[1];
		end
	endgenerate
`endif

	wire [7:0] le = le_sub;
	wire [23:0] lm = lm_r;
	wire [23:0] lm_lmm, lm_ev0, lm_dtr, lm_y;
	genvar glm;
	generate
		for (glm = 0; glm < 24; glm = glm + 1) begin : g_lm_buf
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lml (.I0(lm_r[glm]), .O(lm_lmm[glm]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lme (.I0(lm_r[glm]), .O(lm_ev0[glm]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmd (.I0(lm_r[glm]), .O(lm_dtr[glm]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmy (.I0(lm_r[glm]), .O(lm_y[glm]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign lm_lmm[glm] = lm_r[glm];
			assign lm_ev0[glm] = lm_r[glm];
			assign lm_dtr[glm] = lm_r[glm];
			assign lm_y[glm] = lm_r[glm];
`else
			assign lm_lmm[glm] = lm_r_lmm[glm];
			assign lm_ev0[glm] = lm_r_ev0[glm];
			assign lm_dtr[glm] = lm_r_dtr[glm];
			assign lm_y[glm]   = lm_r_y[glm];
`endif
		end
	endgenerate
	wire lnan = le_cmp == 8'hFF && lx[22:0] != 0;
	wire linf = le_cmp == 8'hFF && lx[22:0] == 0;
	wire lzero = le_cmp == 8'd0;
	reg lnan_r, linf_r, lzero_r, le_ge135_r, le_lt115_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg lnan_r_hi0, lnan_r_lo0, lnan_r_lo1;
	(* keep = "true", equivalent_register_removal = "no" *) reg lzero_r_hi0, lzero_r_lo0, lzero_r_lo1;
	(* keep = "true", equivalent_register_removal = "no" *) reg le_ge135_r_hi0, le_lt115_r_hi0, le_lt115_r_lo0, le_lt115_r_lo1;
	(* keep = "true", equivalent_register_removal = "no" *) reg lnan_r_b1h, lnan_r_b1l, lnan_r_b0h, lnan_r_b0l, lnan_r_go;
	(* keep = "true", equivalent_register_removal = "no" *) reg linf_r_b1h, linf_r_b1l, linf_r_b0h, linf_r_b0l, linf_r_go;
	(* keep = "true", equivalent_register_removal = "no" *) reg lzero_r_b1h, lzero_r_b1l, lzero_r_b0h, lzero_r_b0l, lzero_r_go;
	(* keep = "true", equivalent_register_removal = "no" *) reg le_ge135_r_b1h, le_ge135_r_b1l, le_ge135_r_b0h, le_ge135_r_b0l, le_ge135_r_go;
	(* keep = "true", equivalent_register_removal = "no" *) reg le_lt115_r_b1h, le_lt115_r_b1l, le_lt115_r_b0h, le_lt115_r_b0l, le_lt115_r_go;
	(* keep = "true", equivalent_register_removal = "no" *) reg ls_res_b1h, ls_res_b1l, ls_res_b0h, ls_res_b0l, ls_res_go;
	reg load_go_step_r;
	wire [31:0] load_res_r;
	wire lodd = le[0];	/* e - 150 odd */
	wire lodd_lmm0, lodd_lmm1, lodd_hee;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lod0 (.I0(le[0]), .O(lodd_lmm0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lod1 (.I0(le[0]), .O(lodd_lmm1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lodh (.I0(le[0]), .O(lodd_hee));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign lodd_lmm0 = le[0];
	assign lodd_lmm1 = le[0];
	assign lodd_hee = le[0];
`else
	assign lodd_lmm0 = le[0] && en_post_xu1[6];
	assign lodd_lmm1 = le[0] && en_post_xu1[7];
	assign lodd_hee  = le[0] && en_post_xu1[8];
`endif

	wire [24:0] lmm = {
		lodd_lmm1 ? lm_lmm[23:11]          : {1'b0, lm_lmm[23:12]},
		lodd_lmm0 ? {lm_lmm[10:0], 1'b0}  : lm_lmm[11:0]
	};
	/* ee/2 with ee = e - 150 (- 1 when odd). */
	wire [11:0] hee_d, esh, tsh;
	wire [6:0] ersh;
	wire [7:0] trsh;
	reg signed [11:0] hee_r;
	reg [11:0] esh_r, tsh_r;
	reg [6:0] ersh_r;
	reg [7:0] trsh_r;
	reg [6:0] esh_amt_r;
	reg esh_left_r;
	reg [7:0] tsh_amt_r;
	reg tsh_left_r;
	am_sub #(.W(12)) u_hee (.a({4'd0, le}), .b(12'd150), .bi(lodd_hee), .d(hee_d), .bo(carry_unused[1]));
	wire signed [11:0] hee = $signed(hee_d) >>> 1;
	/* exp2: x in Q8.30 (sh = e - 120 <= 14 here). */
	am_sub #(.W(12)) u_esh (.a({4'd0, le}), .b(12'd120), .bi(1'b0), .d(esh), .bo(carry_unused[2]));
	am_sub #(.W(7)) u_ersh (.a(7'd120), .b(le[6:0]), .bi(1'b0), .d(ersh), .bo(carry_unused[3]));
	wire [38:0] ev0, ev;
	wire [38:0] ev0_r, ev_r;
	atg_su_xu_sh #(.W(39), .SW(7)) u_ev0 (.clk(clk), .rst_n(rst_n), .a({15'd0, lm_ev0}), .amt(esh_amt_r),
		.left(esh_left_r), .arith(1'b0), .y(ev0));
	/* 2-cycle registered 13b+13b+13b carry-select for u_ev so ls/ev0_r -> ev_*_r <= 10 cmos3. */
	wire ls_ev_1a, ls_ev_1b;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lsev1a (.I0(ls_ev_1_r), .O(ls_ev_1a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lsev1b (.I0(ls_ev_1_r), .O(ls_ev_1b));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign ls_ev_1a = ls_ev_1_r;
	assign ls_ev_1b = ls_ev_1_r;
`else
	assign ls_ev_1a = ls_ev_1_r && en_post_xu1[9];
	assign ls_ev_1b = ls_ev_1_r && en_post_xu1[10];
`endif
	wire [38:0] ev0_eff = {
		ls_ev_2b  ? ~ev0_r[38:32] : ev0_r[38:32],
		ls_ev_2a  ? ~ev0_r[31:26] : ev0_r[31:26],
		ls_ev_1b  ? ~ev0_r[25:20] : ev0_r[25:20],
		ls_ev_1a  ? ~ev0_r[19:13] : ev0_r[19:13],
		ls_ev_0_r ? ~ev0_r[12:0]  : ev0_r[12:0]
	};
	wire [12:0] ev_lo, ev_m0, ev_m1, ev_hi0, ev_hi1;
	wire        ev_c13, ev_c26_0, ev_c26_1, ev_co0_unused, ev_co1_unused;
	reg  [12:0] ev_lo_r, ev_m0_r, ev_m1_r, ev_hi0_r, ev_hi1_r;
	reg         ev_c13_r, ev_c26_0_r, ev_c26_1_r;
	am_add #(.W(13)) u_ev_lo  (.a(13'd0), .b(ev0_eff[12:0]),  .ci(ls_ev_0_r), .s(ev_lo),  .co(ev_c13));
	am_add #(.W(13)) u_ev_m0  (.a(13'd0), .b(ev0_eff[25:13]), .ci(1'b0),      .s(ev_m0),  .co(ev_c26_0));
	am_add #(.W(13)) u_ev_m1  (.a(13'd0), .b(ev0_eff[25:13]), .ci(1'b1),      .s(ev_m1),  .co(ev_c26_1));
	am_add #(.W(13)) u_ev_hi0 (.a(13'd0), .b(ev0_eff[38:26]), .ci(1'b0),      .s(ev_hi0), .co(ev_co0_unused));
	am_add #(.W(13)) u_ev_hi1 (.a(13'd0), .b(ev0_eff[38:26]), .ci(1'b1),      .s(ev_hi1), .co(ev_co1_unused));
	wire ev_c13_m, ev_c13_c;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_evc13m (.I0(ev_c13_r), .O(ev_c13_m));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_evc13c (.I0(ev_c13_r), .O(ev_c13_c));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign ev_c13_m = ev_c13_r;
	assign ev_c13_c = ev_c13_r;
`else
	assign ev_c13_m = ev_c13_r && en_post_xu1[11];
	assign ev_c13_c = ev_c13_r && en_post_xu1[12];
	wire ev_c13_m1 = ev_c13_r && en_post_xu38[7];
	wire ev_c13_c1 = ev_c13_r && en_post_xu38[8];
`endif
`ifdef SYNTH_KINTEX7
	wire ev_c26_w = ev_c13_c ? ev_c26_1_r : ev_c26_0_r;
	assign ev = {ev_c26_w ? ev_hi1_r : ev_hi0_r, ev_c13_m ? ev_m1_r : ev_m0_r, ev_lo_r};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire ev_c26_w = ev_c13_c ? ev_c26_1_r : ev_c26_0_r;
	assign ev = {ev_c26_w ? ev_hi1_r : ev_hi0_r, ev_c13_m ? ev_m1_r : ev_m0_r, ev_lo_r};
`else
	wire ev_c26_w0 = ev_c13_c  ? ev_c26_1_r : ev_c26_0_r;
	wire ev_c26_w1 = ev_c13_c1 ? ev_c26_1_r : ev_c26_0_r;
	assign ev = {
		ev_c26_w1 ? ev_hi1_r[12:7] : ev_hi0_r[12:7],
		ev_c26_w0 ? ev_hi1_r[6:0]  : ev_hi0_r[6:0],
		ev_c13_m1 ? ev_m1_r[12:7]  : ev_m0_r[12:7],
		ev_c13_m  ? ev_m1_r[6:0]   : ev_m0_r[6:0],
		ev_lo_r
	};
`endif
	assign carry_unused[6] = &{1'b0, ev_co0_unused, ev_co1_unused};
	/* sin/cos: the turns (split into 4 single-DSP 24x<=17 multiplies). */
	wire [40:0] tp0, tp1, tp2;
	wire [31:0] tp3;
	(* dont_touch = "true" *) reg [40:0] tp0_r, tp1_r, tp2_r;
	(* dont_touch = "true" *) reg [31:0] tp3_r;
	reg [40:0] tp2_rr;
	wire [82:0] tp_s0, tp, tps;
	reg [82:0] tp_s0_r;
	(* dont_touch = "true" *) reg [82:0] tp_r;
	wire [39:0] tps_r;
	am_mul #(.AW(24), .BW(17), .LAT(3)) u_tp0 (.clk(clk), .en(1'b1), .a(lm_r_tp0), .b(XU_INV2PI[16:0]), .p(tp0));
	am_mul #(.AW(24), .BW(17), .LAT(3)) u_tp1 (.clk(clk), .en(1'b1), .a(lm_r_tp1), .b(XU_INV2PI[33:17]), .p(tp1));
	am_mul #(.AW(24), .BW(17), .LAT(3)) u_tp2 (.clk(clk), .en(1'b1), .a(lm_r_tp2), .b(XU_INV2PI[50:34]), .p(tp2));
	am_mul #(.AW(24), .BW(8),  .LAT(3)) u_tp3 (.clk(clk), .en(1'b1), .a(lm_r_tp3), .b(XU_INV2PI[58:51]), .p(tp3));
	am_add #(.W(83)) u_tp_s0 (.a({tp3_r, 10'd0, tp0_r}), .b({25'd0, tp1_r, 17'd0}), .ci(1'b0),
		.s(tp_s0), .co(carry_unused[22]));
	am_add #(.W(83)) u_tp_s1 (.a(tp_s0_r), .b({8'd0, tp2_rr, 34'd0}), .ci(1'b0),
		.s(tp), .co(carry_unused[23]));
	am_sub #(.W(12)) u_tsh (.a({4'd0, le}), .b(12'd171), .bi(1'b0), .d(tsh), .bo(carry_unused[4]));
	am_sub #(.W(8)) u_trsh (.a(8'd171), .b(le), .bi(1'b0), .d(trsh), .bo(carry_unused[5]));
	/* The low 40 bits of tp[39:0] << tsh or tp >> -tsh: one shifter. */
	atg_su_xu_sh #(.W(83), .SW(8)) u_tps (.clk(clk), .rst_n(rst_n), .a(tp_r), .amt(tsh_amt_r), .left(tsh_left_r),
		.arith(1'b0), .y(tps));
	(* keep = "true", dont_touch = "true" *) reg t0_zero_a, t0_zero_b, t0_zero_c;
	wire t0_zero_a0, t0_zero_a1, t0_zero_b0, t0_zero_b1;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_t0za0 (.I0(t0_zero_a), .O(t0_zero_a0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_t0za1 (.I0(t0_zero_a), .O(t0_zero_a1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_t0zb0 (.I0(t0_zero_b), .O(t0_zero_b0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_t0zb1 (.I0(t0_zero_b), .O(t0_zero_b1));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign t0_zero_a0 = t0_zero_a;
	assign t0_zero_a1 = t0_zero_a;
	assign t0_zero_b0 = t0_zero_b;
	assign t0_zero_b1 = t0_zero_b;
`else
	assign t0_zero_a0 = t0_zero_a && en_post_xu1[13];
	assign t0_zero_a1 = t0_zero_a && en_post_xu1[14];
	assign t0_zero_b0 = t0_zero_b && en_post_xu1[15];
	assign t0_zero_b1 = t0_zero_b && en_post_xu2[0];
`endif

	wire [39:0] t0 = {
		t0_zero_c  ? 8'd0 : tps_r[39:32],
		t0_zero_b1 ? 8'd0 : tps_r[31:24],
		t0_zero_b0 ? 8'd0 : tps_r[23:16],
		t0_zero_a1 ? 8'd0 : tps_r[15:8],
		t0_zero_a0 ? 8'd0 : tps_r[7:0]
	};
	wire [39:0] t1, tt;
	wire [39:0] t1_r, tt_r;
	/* 2-cycle registered 8b+8b+8b+8b+8b carry-select for u_t1 so tps_r/ls -> t1_*_r <= 11 cmos3. */
	wire ls_t1_1b;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lst11b (.I0(ls_t1_1_r), .O(ls_t1_1b));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign ls_t1_1b = ls_t1_1_r;
`else
	assign ls_t1_1b = ls_t1_1_rc && en_post_xu2[1];
`endif
	wire [39:0] t0_eff = {
		ls_t1_2b  ? ~t0[39:32] : t0[39:32],
		ls_t1_2a  ? ~t0[31:24] : t0[31:24],
		ls_t1_1b  ? ~t0[23:16] : t0[23:16],
`ifdef SYNTH_KINTEX7
		ls_t1_1_r ? ~t0[15:8]  : t0[15:8],
`elsif SYNTH_KINTEX_ULTRASCALE
		ls_t1_1_r ? ~t0[15:8]  : t0[15:8],
`else
		ls_t1_1_rb ? ~t0[15:12] : t0[15:12],
		ls_t1_1_ra ? ~t0[11:8]  : t0[11:8],
`endif
		ls_t1_0_r ? ~t0[7:0]   : t0[7:0]
	};
	wire [7:0] t1_lo, t1_s8_0, t1_s8_1, t1_s16_0, t1_s16_1, t1_s24_0, t1_s24_1, t1_hi_0, t1_hi_1;
	wire       t1_c8, t1_c16_0, t1_c16_1, t1_c24_0, t1_c24_1, t1_c32_0, t1_c32_1, t1_co0_unused, t1_co1_unused;
	reg  [7:0] t1_lo_r, t1_s8_0_r, t1_s8_1_r, t1_s16_0_r, t1_s16_1_r, t1_s24_0_r, t1_s24_1_r, t1_hi_0_r, t1_hi_1_r;
	reg        t1_c8_r, t1_c16_0_r, t1_c16_1_r, t1_c24_0_r, t1_c24_1_r, t1_c32_0_r, t1_c32_1_r;
	am_add #(.W(8)) u_t1_lo  (.a(8'd0), .b(t0_eff[7:0]),   .ci(ls_t1_0_r), .s(t1_lo),    .co(t1_c8));
	am_add #(.W(8)) u_t1_s80 (.a(8'd0), .b(t0_eff[15:8]),  .ci(1'b0),      .s(t1_s8_0),  .co(t1_c16_0));
	am_add #(.W(8)) u_t1_s81 (.a(8'd0), .b(t0_eff[15:8]),  .ci(1'b1),      .s(t1_s8_1),  .co(t1_c16_1));
	am_add #(.W(8)) u_t1_s10 (.a(8'd0), .b(t0_eff[23:16]), .ci(1'b0),      .s(t1_s16_0), .co(t1_c24_0));
	am_add #(.W(8)) u_t1_s11 (.a(8'd0), .b(t0_eff[23:16]), .ci(1'b1),      .s(t1_s16_1), .co(t1_c24_1));
	am_add #(.W(8)) u_t1_s20 (.a(8'd0), .b(t0_eff[31:24]), .ci(1'b0),      .s(t1_s24_0), .co(t1_c32_0));
	am_add #(.W(8)) u_t1_s21 (.a(8'd0), .b(t0_eff[31:24]), .ci(1'b1),      .s(t1_s24_1), .co(t1_c32_1));
	am_add #(.W(8)) u_t1_hi0 (.a(8'd0), .b(t0_eff[39:32]), .ci(1'b0),      .s(t1_hi_0),  .co(t1_co0_unused));
	am_add #(.W(8)) u_t1_hi1 (.a(8'd0), .b(t0_eff[39:32]), .ci(1'b1),      .s(t1_hi_1),  .co(t1_co1_unused));
	wire t1_c8_m, t1_c8_c;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_t1c8m (.I0(t1_c8_r), .O(t1_c8_m));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_t1c8c (.I0(t1_c8_r), .O(t1_c8_c));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign t1_c8_m = t1_c8_r;
	assign t1_c8_c = t1_c8_r;
`else
	assign t1_c8_m = t1_c8_r && en_post_xu2[2];
	assign t1_c8_c = t1_c8_r && en_post_xu2[3];
`endif
	wire t1_c16_w = t1_c8_c  ? t1_c16_1_r : t1_c16_0_r;
	wire t1_c24_w = t1_c16_w ? t1_c24_1_r : t1_c24_0_r;
	wire t1_c32_w = t1_c24_w ? t1_c32_1_r : t1_c32_0_r;
	assign t1 = {
		t1_c32_w ? t1_hi_1_r  : t1_hi_0_r,
		t1_c24_w ? t1_s24_1_r : t1_s24_0_r,
		t1_c16_w ? t1_s16_1_r : t1_s16_0_r,
		t1_c8_m  ? t1_s8_1_r  : t1_s8_0_r,
		t1_lo_r
	};
	assign carry_unused[7] = &{1'b0, t1_co0_unused, t1_co1_unused};
	wire [1:0] tt_hi;
	am_add #(.W(2)) u_tt (.a(t1_r[39:38]), .b({1'b0, (rop_dt_tt == ATG_XU_COS[2:0])}), .ci(1'b0),
		.s(tt_hi), .co(carry_unused[8]));
	assign tt = {tt_hi, t1_r[37:0]};
	/* The shared multiplier (exp2: y * K, log2: y * y). */
	wire [41:0] mb_r;
`ifdef SYNTH_KINTEX7
	wire [40:0] p00, p01;
	wire [31:0] p02;
	wire [34:0] p10, p11;
	wire [25:0] p12;
	(* dont_touch = "true" *) reg [40:0] p00_r, p01_r;
	(* dont_touch = "true" *) reg [31:0] p02_r;
	(* dont_touch = "true" *) reg [34:0] p10_r, p11_r;
	(* dont_touch = "true" *) reg [25:0] p12_r;
	wire [83:0] psum0, psum1, prod;
	reg [83:0] psum0_r, psum1_r;
	(* dont_touch = "true" *) reg [83:0] prod_r;
	am_mul #(.AW(24), .BW(17), .LAT(3)) u_p00 (.clk(clk), .en(1'b1), .a(y[23:0]),  .b(mb_r[16:0]),  .p(p00));
	am_mul #(.AW(24), .BW(17), .LAT(3)) u_p01 (.clk(clk), .en(1'b1), .a(y[23:0]),  .b(mb_r[33:17]), .p(p01));
	am_mul #(.AW(24), .BW(8),  .LAT(3)) u_p02 (.clk(clk), .en(1'b1), .a(y[23:0]),  .b(mb_r[41:34]), .p(p02));
	am_mul #(.AW(18), .BW(17), .LAT(3)) u_p10 (.clk(clk), .en(1'b1), .a(y[41:24]), .b(mb_r[16:0]),  .p(p10));
	am_mul #(.AW(18), .BW(17), .LAT(3)) u_p11 (.clk(clk), .en(1'b1), .a(y[41:24]), .b(mb_r[33:17]), .p(p11));
	am_mul #(.AW(18), .BW(8),  .LAT(3)) u_p12 (.clk(clk), .en(1'b1), .a(y[41:24]), .b(mb_r[41:34]), .p(p12));
	am_add #(.W(84)) u_ps0 (.a({8'd0, p11_r, p00_r}), .b({p12_r, p01_r, 17'd0}), .ci(1'b0),
		.s(psum0), .co(carry_unused[24]));
	am_add #(.W(84)) u_ps1 (.a({25'd0, p10_r, 24'd0}), .b({18'd0, p02_r, 34'd0}), .ci(1'b0),
		.s(psum1), .co(carry_unused[25]));
	am_add #(.W(84)) u_prod (.a(psum0_r), .b(psum1_r), .ci(1'b0),
		.s(prod), .co(carry_unused[26]));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [40:0] p00, p01;
	wire [31:0] p02;
	wire [34:0] p10, p11;
	wire [25:0] p12;
	(* dont_touch = "true" *) reg [40:0] p00_r, p01_r;
	(* dont_touch = "true" *) reg [31:0] p02_r;
	(* dont_touch = "true" *) reg [34:0] p10_r, p11_r;
	(* dont_touch = "true" *) reg [25:0] p12_r;
	wire [83:0] psum0, psum1, prod;
	reg [83:0] psum0_r, psum1_r;
	(* dont_touch = "true" *) reg [83:0] prod_r;
	am_mul #(.AW(24), .BW(17), .LAT(3)) u_p00 (.clk(clk), .en(1'b1), .a(y[23:0]),  .b(mb_r[16:0]),  .p(p00));
	am_mul #(.AW(24), .BW(17), .LAT(3)) u_p01 (.clk(clk), .en(1'b1), .a(y[23:0]),  .b(mb_r[33:17]), .p(p01));
	am_mul #(.AW(24), .BW(8),  .LAT(3)) u_p02 (.clk(clk), .en(1'b1), .a(y[23:0]),  .b(mb_r[41:34]), .p(p02));
	am_mul #(.AW(18), .BW(17), .LAT(3)) u_p10 (.clk(clk), .en(1'b1), .a(y[41:24]), .b(mb_r[16:0]),  .p(p10));
	am_mul #(.AW(18), .BW(17), .LAT(3)) u_p11 (.clk(clk), .en(1'b1), .a(y[41:24]), .b(mb_r[33:17]), .p(p11));
	am_mul #(.AW(18), .BW(8),  .LAT(3)) u_p12 (.clk(clk), .en(1'b1), .a(y[41:24]), .b(mb_r[41:34]), .p(p12));
	am_add #(.W(84)) u_ps0 (.a({8'd0, p11_r, p00_r}), .b({p12_r, p01_r, 17'd0}), .ci(1'b0),
		.s(psum0), .co(carry_unused[24]));
	am_add #(.W(84)) u_ps1 (.a({25'd0, p10_r, 24'd0}), .b({18'd0, p02_r, 34'd0}), .ci(1'b0),
		.s(psum1), .co(carry_unused[25]));
	am_add #(.W(84)) u_prod (.a(psum0_r), .b(psum1_r), .ci(1'b0),
		.s(prod), .co(carry_unused[26]));
`else
	/* ASIC 18x unsigned 7x14 LAT=3 multipliers -> 8 non-overlapping vectors -> two-level 4:2 CSA (FF FO <= 10, depth <= 10). */
	(* keep = "true", equivalent_register_removal = "no" *) reg [41:0] mb_y0, mb_y1, mb_y2, mb_y3, mb_y4, mb_y5;
	wire [20:0] pm_w [0:5][0:2];
	genvar gy_m, gj_m;
	generate
		for (gy_m = 0; gy_m < 6; gy_m = gy_m + 1) begin : g_xmul_y
			wire [41:0] mb_cur = (gy_m == 0) ? mb_y0 : (gy_m == 1) ? mb_y1 : (gy_m == 2) ? mb_y2 :
			                     (gy_m == 3) ? mb_y3 : (gy_m == 4) ? mb_y4 : mb_y5;
			for (gj_m = 0; gj_m < 3; gj_m = gj_m + 1) begin : g_xmul_j
				localparam integer EP_IDX = gy_m * 3 + gj_m;
				wire ep_y = (EP_IDX < 16) ? en_post_xu34[EP_IDX] : en_post_xu35[EP_IDX - 16];
				wire [6:0] y_mj = y[gy_m*7 +: 7] & {7{ep_y}};
				atg_su_xu_mul7x14 u_m (.clk(clk), .a(y_mj), .b(mb_cur[gj_m*14 +: 14]), .p(pm_w[gy_m][gj_m]));
			end
		end
	endgenerate
	wire [83:0] pv [0:7];
	assign pv[0] = {pm_w[5][2], pm_w[2][2], pm_w[3][0], pm_w[0][0]};
	assign pv[1] = {14'd0, pm_w[3][2], pm_w[4][0], pm_w[1][0], 7'd0};
	assign pv[2] = {7'd0, pm_w[4][2], pm_w[5][0], pm_w[2][0], 14'd0};
	assign pv[3] = {28'd0, pm_w[3][1], pm_w[0][1], 14'd0};
	assign pv[4] = {21'd0, pm_w[4][1], pm_w[1][1], 21'd0};
	assign pv[5] = {14'd0, pm_w[5][1], pm_w[2][1], 28'd0};
	assign pv[6] = {35'd0, pm_w[0][2], 28'd0};
	assign pv[7] = {28'd0, pm_w[1][2], 35'd0};

	wire [83:0] csa_t0 = pv[0] ^ pv[1];
	wire [83:0] csa_u0 = pv[2] ^ pv[3];
	wire [83:0] csa_co0 = (pv[0] & pv[1]) | (csa_t0 & pv[2]);
	wire [83:0] csa_ci0 = {csa_co0[82:0], 1'b0};
	wire [83:0] csa_sp0 = csa_t0 ^ csa_u0;
	wire [83:0] csa_cv0 = (csa_sp0 & csa_ci0) | (~csa_sp0 & pv[3]);
	wire [83:0] csa_s0  = csa_sp0 ^ csa_ci0;
	wire [83:0] csa_c0  = {csa_cv0[82:0], 1'b0};

	wire [83:0] csa_t1 = pv[4] ^ pv[5];
	wire [83:0] csa_u1 = pv[6] ^ pv[7];
	wire [83:0] csa_co1 = (pv[4] & pv[5]) | (csa_t1 & pv[6]);
	wire [83:0] csa_ci1 = {csa_co1[82:0], 1'b0};
	wire [83:0] csa_sp1 = csa_t1 ^ csa_u1;
	wire [83:0] csa_cv1 = (csa_sp1 & csa_ci1) | (~csa_sp1 & pv[7]);
	wire [83:0] csa_s1  = csa_sp1 ^ csa_ci1;
	wire [83:0] csa_c1  = {csa_cv1[82:0], 1'b0};

	wire [83:0] csa_t2 = csa_s0 ^ csa_c0;
	wire [83:0] csa_u2 = csa_s1 ^ csa_c1;
	wire [83:0] csa_co2 = (csa_s0 & csa_c0) | (csa_t2 & csa_s1);
	wire [83:0] csa_ci2 = {csa_co2[82:0], 1'b0};
	wire [83:0] csa_sp2 = csa_t2 ^ csa_u2;
	wire [83:0] csa_cv2 = (csa_sp2 & csa_ci2) | (~csa_sp2 & csa_c1);
	wire [83:0] csa_s_w = csa_sp2 ^ csa_ci2;
	wire [83:0] csa_c_w = {csa_cv2[82:0], 1'b0};

	reg [83:0] csa_s_r, csa_c_r;
	wire [27:0] prod_lo_w, prod_m0_w, prod_m1_w, prod_hi0_w, prod_hi1_w;
	wire        prod_c28_w, prod_c56_0_w, prod_c56_1_w, prod_hi0_co_u, prod_hi1_co_u;
	am_add #(.W(28)) u_prod_lo  (.a(csa_s_r[27:0]),  .b(csa_c_r[27:0]),  .ci(1'b0), .s(prod_lo_w),  .co(prod_c28_w));
	am_add #(.W(28)) u_prod_m0  (.a(csa_s_r[55:28]), .b(csa_c_r[55:28]), .ci(1'b0), .s(prod_m0_w),  .co(prod_c56_0_w));
	am_add #(.W(28)) u_prod_m1  (.a(csa_s_r[55:28]), .b(csa_c_r[55:28]), .ci(1'b1), .s(prod_m1_w),  .co(prod_c56_1_w));
	am_add #(.W(28)) u_prod_hi0 (.a(csa_s_r[83:56]), .b(csa_c_r[83:56]), .ci(1'b0), .s(prod_hi0_w), .co(prod_hi0_co_u));
	am_add #(.W(28)) u_prod_hi1 (.a(csa_s_r[83:56]), .b(csa_c_r[83:56]), .ci(1'b1), .s(prod_hi1_w), .co(prod_hi1_co_u));

	reg [27:0] prod_lo_r, prod_m0_r, prod_m1_r, prod_hi0_r, prod_hi1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg prod_c28_r0, prod_c28_r1, prod_c28_r2, prod_c28_r3, prod_c28_rc;
	reg prod_c56_0_r, prod_c56_1_r;
	wire prod_c56_w = prod_c28_rc ? prod_c56_1_r : prod_c56_0_r;
	wire prod_c56_a = prod_c56_w && en_post_xu28[6];
	wire prod_c56_b = prod_c56_w && en_post_xu28[7];
	wire prod_c56_c = prod_c56_w && en_post_xu28[8];
	wire prod_c56_d = prod_c56_w && en_post_xu28[9];
	wire [83:0] prod = {
		prod_c56_d  ? prod_hi1_r[27:21] : prod_hi0_r[27:21],
		prod_c56_c  ? prod_hi1_r[20:14] : prod_hi0_r[20:14],
		prod_c56_b  ? prod_hi1_r[13:7]  : prod_hi0_r[13:7],
		prod_c56_a  ? prod_hi1_r[6:0]   : prod_hi0_r[6:0],
		prod_c28_r3 ? prod_m1_r[27:21]  : prod_m0_r[27:21],
		prod_c28_r2 ? prod_m1_r[20:14]  : prod_m0_r[20:14],
		prod_c28_r1 ? prod_m1_r[13:7]   : prod_m0_r[13:7],
		prod_c28_r0 ? prod_m1_r[6:0]    : prod_m0_r[6:0],
		prod_lo_r
	};
	(* dont_touch = "true" *) reg [83:0] prod_r;
	assign carry_unused[26:24] = {1'b0, prod_hi0_co_u, prod_hi1_co_u};
`endif
	/* The division step (rcp, rsq phase 1) and the sqrt step. */
	wire [34:0] dtr, strl;
	wire [33:0] srem = {rem[31:0], n[59:58]};
	reg is_rcp_lo_r, is_rcp_m_r, is_rcp_hi_r;
	wire is_rcp_lo0, is_rcp_lo1, is_rcp_m0, is_rcp_m1, is_rcp_hi0, is_rcp_hi1;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ircl0 (.I0(is_rcp_lo_r), .O(is_rcp_lo0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ircl1 (.I0(is_rcp_lo_r), .O(is_rcp_lo1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ircm0 (.I0(is_rcp_m_r),  .O(is_rcp_m0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ircm1 (.I0(is_rcp_m_r),  .O(is_rcp_m1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_irch0 (.I0(is_rcp_hi_r), .O(is_rcp_hi0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_irch1 (.I0(is_rcp_hi_r), .O(is_rcp_hi1));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign is_rcp_lo0 = is_rcp_lo_r;
	assign is_rcp_lo1 = is_rcp_lo_r;
	assign is_rcp_m0 = is_rcp_m_r;
	assign is_rcp_m1 = is_rcp_m_r;
	assign is_rcp_hi0 = is_rcp_hi_r;
	assign is_rcp_hi1 = is_rcp_hi_r;
`else
	assign is_rcp_lo0 = is_rcp_lo_r && en_post_xu2[4];
	assign is_rcp_lo1 = is_rcp_lo_r && en_post_xu2[5];
	assign is_rcp_m0  = is_rcp_m_r  && en_post_xu2[6];
	assign is_rcp_m1  = is_rcp_m_r  && en_post_xu2[7];
	assign is_rcp_hi0 = is_rcp_hi_r && en_post_xu2[8];
	assign is_rcp_hi1 = is_rcp_hi_r && en_post_xu2[9];
`endif

	wire [34:0] dtr_b = {
		is_rcp_hi0 ? 5'd0             : 5'd0,
		is_rcp_hi1 ? 6'd0             : root[29:24],
		is_rcp_m1  ? lm_dtr[23:18]    : root[23:18],
		is_rcp_m0  ? lm_dtr[17:13]    : root[17:13],
		is_rcp_lo1 ? lm_dtr[12:6]     : root[12:6],
		is_rcp_lo0 ? lm_dtr[5:0]      : root[5:0]
	};
	/* 2-cycle registered 13b+11b+11b carry-select for u_dtr so is_rcp/rop -> dtr_*_r <= 10 cmos3. */
	wire [12:0] dtr_lo;
	wire [10:0] dtr_m0, dtr_m1, dtr_hi0, dtr_hi1;
	wire        dtr_b13, dtr_b24_0, dtr_b24_1, dtr_bo0_unused, dtr_bo1_unused;
	reg  [12:0] dtr_lo_r;
	reg  [10:0] dtr_m0_r, dtr_m1_r, dtr_hi0_r, dtr_hi1_r;
	reg         dtr_b13_r, dtr_b24_0_r, dtr_b24_1_r;
	am_sub #(.W(13)) u_dtr_lo  (.a({rem[11:0], 1'b0}), .b(dtr_b[12:0]),  .bi(1'b0), .d(dtr_lo),  .bo(dtr_b13));
	am_sub #(.W(11)) u_dtr_m0  (.a(rem[22:12]),        .b(dtr_b[23:13]), .bi(1'b0), .d(dtr_m0),  .bo(dtr_b24_0));
	am_sub #(.W(11)) u_dtr_m1  (.a(rem[22:12]),        .b(dtr_b[23:13]), .bi(1'b1), .d(dtr_m1),  .bo(dtr_b24_1));
	am_sub #(.W(11)) u_dtr_hi0 (.a(rem[33:23]),        .b(dtr_b[34:24]), .bi(1'b0), .d(dtr_hi0), .bo(dtr_bo0_unused));
	am_sub #(.W(11)) u_dtr_hi1 (.a(rem[33:23]),        .b(dtr_b[34:24]), .bi(1'b1), .d(dtr_hi1), .bo(dtr_bo1_unused));
	wire dtr_b13_m, dtr_b13_c;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dtrb13m (.I0(dtr_b13_r), .O(dtr_b13_m));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dtrb13c (.I0(dtr_b13_r), .O(dtr_b13_c));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign dtr_b13_m = dtr_b13_r;
	assign dtr_b13_c = dtr_b13_r;
`else
	assign dtr_b13_m = dtr_b13_r && en_post_xu2[10];
	assign dtr_b13_c = dtr_b13_r && en_post_xu2[11];
`endif
	wire dtr_b24_w = dtr_b13_c ? dtr_b24_1_r : dtr_b24_0_r;
	assign dtr = {dtr_b24_w ? dtr_hi1_r : dtr_hi0_r, dtr_b13_m ? dtr_m1_r : dtr_m0_r, dtr_lo_r};
	assign carry_unused[9] = &{1'b0, dtr_bo0_unused, dtr_bo1_unused};
	am_sub #(.W(35)) u_strl (.a({1'b0, srem}), .b({3'd0, root, 2'b01}), .bi(1'b0), .d(strl),
		.bo(carry_unused[10]));
	wire [33:0] snext = strl[34] ? srem : strl[33:0];
	/* The step counts, less one. */
	wire [5:0] nsteps_m1 = rop_pipe == ATG_XU_RCP[2:0] ? 6'd27 : rop_pipe == ATG_XU_FSQRT[2:0] ? 6'd25 :
		rop_pipe == ATG_XU_RSQ[2:0] ? (ph_step ? 6'd28 : 6'd29) :
		(rop_pipe == ATG_XU_SIN[2:0] || rop_pipe == ATG_XU_COS[2:0]) ? 6'd25 : 6'd29;
	wire [4:0] step_tab_atn_lo, step_tab_atn_hi;
	wire [4:0] step_tab_exp_lo, step_tab_exp_hi;
	genvar gsta;
	generate
		for (gsta = 0; gsta < 5; gsta = gsta + 1) begin : g_step_tab_buf
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_stalo (.I0(step_tab_atan[gsta]), .O(step_tab_atn_lo[gsta]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_stahi (.I0(step_tab_atan[gsta]), .O(step_tab_atn_hi[gsta]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_stelo (.I0(step_tab_expk[gsta]), .O(step_tab_exp_lo[gsta]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_stehi (.I0(step_tab_expk[gsta]), .O(step_tab_exp_hi[gsta]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign step_tab_atn_lo[gsta] = step_tab_atan[gsta];
			assign step_tab_atn_hi[gsta] = step_tab_atan[gsta];
			assign step_tab_exp_lo[gsta] = step_tab_expk[gsta];
			assign step_tab_exp_hi[gsta] = step_tab_expk[gsta];
`else
			assign step_tab_atn_lo[gsta] = step_tab_atan[gsta] && en_post_xu2[12];
			assign step_tab_atn_hi[gsta] = step_tab_atan[gsta] && en_post_xu2[13];
			assign step_tab_exp_lo[gsta] = step_tab_expk[gsta] && en_post_xu2[14];
			assign step_tab_exp_hi[gsta] = step_tab_expk[gsta] && en_post_xu2[15];
`endif
		end
	endgenerate
	wire [39:0] atn_full_lo = xu_atan(step_tab_atn_lo);
	wire [39:0] atn_full_hi = xu_atan(step_tab_atn_hi);
	wire [39:0] atn = {atn_full_hi[39:20], atn_full_lo[19:0]};
	(* rom_style = "distributed", ram_style = "distributed" *) wire [39:0] atn_r;
	wire [10:0] lue;
	(* dont_touch = "true" *) reg [10:0] lue_r;
	am_sub #(.W(11)) u_lue (.a({3'd0, le}), .b(11'd127), .bi(1'b0), .d(lue), .bo(carry_unused[11]));
	wire [40:0] lv = {lue_r, fr};	/* log2: (e - 127) << 30 | fraction, signed */
	wire [40:0] lva;
	wire [40:0] lva_r;
	/* 2-cycle registered carry-select for u_lva so fr -> lva_lo_r/hi0_r/hi1_r <= 9 cmos3. */
	wire        lv_sub = lv[40];
	wire        lv_sub_lo0, lv_sub_lo1, lv_sub_hi0, lv_sub_hi1;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lvsl0 (.I0(lv_sub), .O(lv_sub_lo0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lvsl1 (.I0(lv_sub), .O(lv_sub_lo1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lvsh0 (.I0(lv_sub), .O(lv_sub_hi0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lvsh1 (.I0(lv_sub), .O(lv_sub_hi1));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign lv_sub_lo0 = lv_sub;
	assign lv_sub_lo1 = lv_sub;
	assign lv_sub_hi0 = lv_sub;
	assign lv_sub_hi1 = lv_sub;
`else
	assign lv_sub_lo0 = lv_sub && en_post_xu3[0];
	assign lv_sub_lo1 = lv_sub && en_post_xu3[1];
	assign lv_sub_hi0 = lv_sub && en_post_xu3[2];
	assign lv_sub_hi1 = lv_sub && en_post_xu3[3];
`endif
	wire [40:0] lv_eff = {
		lv_sub_hi1 ? ~lv[40:31] : lv[40:31],
		lv_sub_hi0 ? ~lv[30:21] : lv[30:21],
		lv_sub_lo1 ? ~lv[20:11] : lv[20:11],
		lv_sub_lo0 ? ~lv[10:0]  : lv[10:0]
	};
	wire [20:0] lva_lo;
	wire [19:0] lva_hi0, lva_hi1;
	wire        lva_c21, lva_co0_unused, lva_co1_unused;
	reg  [20:0] lva_lo_r;
	reg  [19:0] lva_hi0_r, lva_hi1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg         lva_c21_r, lva_c21_r0, lva_c21_r1, lva_c21_r2;
	am_add #(.W(21)) u_lva_lo  (.a(21'd0), .b(lv_eff[20:0]),  .ci(lv_sub), .s(lva_lo),  .co(lva_c21));
	am_add #(.W(20)) u_lva_hi0 (.a(20'd0), .b(lv_eff[40:21]), .ci(1'b0),   .s(lva_hi0), .co(lva_co0_unused));
	am_add #(.W(20)) u_lva_hi1 (.a(20'd0), .b(lv_eff[40:21]), .ci(1'b1),   .s(lva_hi1), .co(lva_co1_unused));
	assign lva = {
		lva_c21_r2 ? lva_hi1_r[19:14] : lva_hi0_r[19:14],
		lva_c21_r1 ? lva_hi1_r[13:7]  : lva_hi0_r[13:7],
		lva_c21_r0 ? lva_hi1_r[6:0]   : lva_hi0_r[6:0],
		lva_lo_r
	};
	assign carry_unused[12] = &{1'b0, lva_co0_unused, lva_co1_unused};
	/* The result of a finished lane (state FIN): an integer v (< 2^41) times 2^e, sign s, to
	 * fp32 (RNE, flushed). */
	reg ns, nst, nz;	/* nz: the result is 0 */
	reg [3:0] fr_q4_r;	/* stage-1 8:1 nibble pre-mux for fr[29 - step] */
	reg fbit_r;		/* stage-2 4:1 registered fr[29 - step] (exp2) */
	reg [40:0] nv;
	reg [11:0] ne;
	reg [5:0] np;
	(* dont_touch = "true" *) reg ns_r, nst_r, nz_r;
	wire [40:0] nv_r;
	(* dont_touch = "true" *) reg [11:0] ne_r;
	(* dont_touch = "true" *) reg [5:0] np_r;
	integer pi;
	reg [9:0] nv_lo0, nv_lo1;
	reg [10:0] nv_hi0;
	reg [9:0] nv_hi1;
	always @(*) begin
		case (rop_fin_lo0)
		ATG_XU_RCP[2:0]:   nv_lo0 = root[9:0];
		ATG_XU_FSQRT[2:0]: nv_lo0 = root[9:0];
		ATG_XU_RSQ[2:0]:   nv_lo0 = n[9:0];
		ATG_XU_EXP2[2:0]:  nv_lo0 = y[9:0];
		ATG_XU_LOG2[2:0]:  nv_lo0 = lva_r[9:0];
		default:           nv_lo0 = cy[9:0];
		endcase
	end
	always @(*) begin
		case (rop_fin_lo1)
		ATG_XU_RCP[2:0]:   nv_lo1 = root[19:10];
		ATG_XU_FSQRT[2:0]: nv_lo1 = root[19:10];
		ATG_XU_RSQ[2:0]:   nv_lo1 = n[19:10];
		ATG_XU_EXP2[2:0]:  nv_lo1 = y[19:10];
		ATG_XU_LOG2[2:0]:  nv_lo1 = lva_r[19:10];
		default:           nv_lo1 = cy[19:10];
		endcase
	end
	always @(*) begin
		case (rop_fin_hi0)
		ATG_XU_RCP[2:0]:   nv_hi0 = {3'd0, root[27:20]};
		ATG_XU_FSQRT[2:0]: nv_hi0 = {5'd0, root[25:20]};
		ATG_XU_RSQ[2:0]:   nv_hi0 = {2'd0, n[28:20]};
		ATG_XU_EXP2[2:0]:  nv_hi0 = y[30:20];
		ATG_XU_LOG2[2:0]:  nv_hi0 = lva_r[30:20];
		default:           nv_hi0 = cy[30:20];
		endcase
	end
	always @(*) begin
		case (rop_fin_hi1)
		ATG_XU_RCP[2:0]:   nv_hi1 = 10'd0;
		ATG_XU_FSQRT[2:0]: nv_hi1 = 10'd0;
		ATG_XU_RSQ[2:0]:   nv_hi1 = 10'd0;
		ATG_XU_EXP2[2:0]:  nv_hi1 = y[40:31];
		ATG_XU_LOG2[2:0]:  nv_hi1 = lva_r[40:31];
		default:           nv_hi1 = {5'd0, cy[35:31]};
		endcase
	end
	wire [40:0] nv_comb = {nv_hi1, nv_hi0, nv_lo1, nv_lo0};
	wire [5:0] np_from_nvr;
	wire [3:0] np_top_idx, np_mid_idx, np_bot_idx;
	wire       np_top_nz, np_mid_nz, np_bot_nz_unused;
	/* 3-way power-of-2 am_msb split replaces W=21+am_add(+20) with zero-gate bit concat. */
	am_msb #(.W(9),  .SW(4)) u_np_msb_top (.a(nv_r[40:32]), .n(np_top_idx), .nz(np_top_nz));
	am_msb #(.W(16), .SW(4)) u_np_msb_mid (.a(nv_r[31:16]), .n(np_mid_idx), .nz(np_mid_nz));
	am_msb #(.W(16), .SW(4)) u_np_msb_bot (.a(nv_r[15:0]),  .n(np_bot_idx), .nz(np_bot_nz_unused));
	assign np_from_nvr = np_top_nz ? {2'b10, np_top_idx} :
		(np_mid_nz ? {2'b01, np_mid_idx} : {2'b00, np_bot_idx});
	wire [5:0] np_comb = np_from_nvr;
	wire unused_np_msb = &{1'b0, np_bot_nz_unused};

	wire [31:0] fr_rev = {
		2'b00, fr[0], fr[1], fr[2], fr[3], fr[4], fr[5], fr[6],
		fr[7], fr[8], fr[9], fr[10], fr[11], fr[12], fr[13], fr[14],
		fr[15], fr[16], fr[17], fr[18], fr[19], fr[20], fr[21], fr[22],
		fr[23], fr[24], fr[25], fr[26], fr[27], fr[28], fr[29]
	};
	reg [3:0] fr_q4_comb;
	always @(*) begin
		case (step_fbit_lo[4:2])
		3'd0: fr_q4_comb = fr_rev[3:0];
		3'd1: fr_q4_comb = fr_rev[7:4];
		3'd2: fr_q4_comb = fr_rev[11:8];
		3'd3: fr_q4_comb = fr_rev[15:12];
		3'd4: fr_q4_comb = fr_rev[19:16];
		3'd5: fr_q4_comb = fr_rev[23:20];
		3'd6: fr_q4_comb = fr_rev[27:24];
		default: fr_q4_comb = fr_rev[31:28];
		endcase
	end

	reg fin_cy_z0_r, fin_cy_z1_r, fin_fr_z_r, fin_rem_nz0_r, fin_rem_nz1_r;
	reg fin_cy_le0_r, fin_lv_z_r, fin_rem_nz_r, fin_rem_or_stk_r;
	always @(*) begin
		nv = nv_comb;
		{ns, nst, nz, ne} = {3'b000, ex};
		case (rop_fin_ctl)
		ATG_XU_RCP[2:0]:   {ns, nst} = {ls_res, fin_rem_nz_r};
		ATG_XU_FSQRT[2:0]: nst = fin_rem_nz_r;
		ATG_XU_RSQ[2:0]:   nst = fin_rem_or_stk_r;
		ATG_XU_EXP2[2:0]:  ;
		ATG_XU_LOG2[2:0]:  {ns, ne, nz} = {lv[40], -12'sd30, fin_lv_z_r};
		default:           {ns, ne, nz} = {qneg, -12'sd34, fin_cy_le0_r};
		endcase
		np = np_comb;
	end
	wire [5:0] nsh;
	reg [5:0] nsh_r;
	wire [40:0] nw;
	wire [40:0] nw_r;
	wire [11:0] ne127, nexp;
	reg [11:0] ne127_r;
	(* dont_touch = "true" *) reg [11:0] nexp_r;
	am_sub #(.W(6)) u_nsh (.a(6'd40), .b(np_r), .bi(1'b0), .d(nsh), .bo(carry_unused[13]));
	atg_su_xu_sh #(.W(41), .SW(6), .DIR(2)) u_nw (.clk(clk), .rst_n(rst_n), .a(nv_r), .amt(nsh_r), .left(1'b1), .arith(1'b0), .y(nw));
	am_add #(.W(12)) u_ne (.a(ne_r), .b(12'd127), .ci(1'b0), .s(ne127), .co(carry_unused[14]));
	am_add #(.W(12)) u_nx (.a(ne127_r), .b({6'd0, np_r}), .ci(1'b0), .s(nexp), .co(carry_unused[15]));

	/* 2-cycle pipelined RNE rounding (Pre=0, Post=0 around CARRY4 in sub_st 5, pure LUTs in sub_st 6) */
	wire [23:0] nr_mp1_d;
	wire [11:0] nr_ep1_d;
	wire nr_ep1_co_unused;
	am_add #(.W(24)) u_nr_mp1 (.a(nw_r[40:17]), .b(24'd0), .ci(1'b1), .s(nr_mp1_d), .co(carry_unused[27]));
	am_add #(.W(12)) u_nr_ep1 (.a(nexp_r),      .b(12'd0), .ci(1'b1), .s(nr_ep1_d), .co(nr_ep1_co_unused));
	wire nr_nst_all_d = (|nw_r[15:0]) || nst_r;
	wire nr_up_d      = nw_r[16] && (nr_nst_all_d || nw_r[17]);
	wire nr_carry_d   = (&nw_r[40:17]) && nr_up_d;

	wire [23:0] nr_mp1_r;
	reg [11:0] nr_ep1_r;
	(* dont_touch = "true" *) reg nr_up_r, nr_carry_r;
	wire [31:0] nr_r;

	wire nr_carry_e, nr_carry_m;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nrce (.I0(nr_carry_r), .O(nr_carry_e));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nrcm (.I0(nr_carry_r), .O(nr_carry_m));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign nr_carry_e = nr_carry_r;
	assign nr_carry_m = nr_carry_r;
`else
	assign nr_carry_e = nr_carry_r && en_post_xu3[4];
	assign nr_carry_m = nr_carry_r && en_post_xu3[5];
`endif

	wire [11:0] nr_e_final = nr_carry_e ? nr_ep1_r : nexp_r;
	(* keep = "true" *) wire nr_udf_lo = nr_e_final[11] || !(|nr_e_final[10:0]);
	(* keep = "true" *) wire nr_udf_hi = nr_e_final[11] || !(|nr_e_final[10:0]);
	(* keep = "true" *) wire nr_ovf_lo = !nr_e_final[11] && ((|nr_e_final[10:8]) || (&nr_e_final[7:0]));
	(* keep = "true" *) wire nr_ovf_hi = !nr_e_final[11] && ((|nr_e_final[10:8]) || (&nr_e_final[7:0]));
	wire nr_up_a, nr_up_b, nr_udf_b, nr_ovf_b, ns_r_hi, ns_r_lo;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nrupa (.I0(nr_up_r),   .O(nr_up_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nrupb (.I0(nr_up_r),   .O(nr_up_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nudfb (.I0(nr_udf_lo), .O(nr_udf_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_novfb (.I0(nr_ovf_lo), .O(nr_ovf_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nsrhi (.I0(ns_r),      .O(ns_r_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nsrlo (.I0(ns_r),      .O(ns_r_lo));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign nr_up_a = nr_up_r;
	assign nr_up_b = nr_up_r;
	assign nr_udf_b = nr_udf_lo;
	assign nr_ovf_b = nr_ovf_lo;
	assign ns_r_hi = ns_r;
	assign ns_r_lo = ns_r;
`else
	assign nr_up_a  = nr_up_r   && en_post_xu3[6];
	assign nr_up_b  = nr_up_r   && en_post_xu3[7];
	wire   nr_up_b1 = nr_up_r   && en_post_xu36[1];
	wire   nr_up_b2 = nr_up_r   && en_post_xu36[2];
	assign nr_udf_b = nr_udf_lo && en_post_xu3[8];
	assign nr_ovf_b = nr_ovf_lo && en_post_xu3[9];
	assign ns_r_hi  = ns_r      && en_post_xu3[10];
	assign ns_r_lo  = ns_r      && en_post_xu3[11];
`endif
`ifdef SYNTH_KINTEX7
	wire [22:0] nr_m_final = {
		nr_carry_m ? 7'd0  : (nr_up_a ? nr_mp1_r[22:16] : nw_r[39:33]),
		nr_carry_m ? 16'd0 : (nr_up_b ? nr_mp1_r[15:0]  : nw_r[32:17])
	};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [22:0] nr_m_final = {
		nr_carry_m ? 7'd0  : (nr_up_a ? nr_mp1_r[22:16] : nw_r[39:33]),
		nr_carry_m ? 16'd0 : (nr_up_b ? nr_mp1_r[15:0]  : nw_r[32:17])
	};
`else
	wire [22:0] nr_m_final = {
		nr_carry_m ? 7'd0 : (nr_up_a  ? nr_mp1_r[22:16] : nw_r[39:33]),
		nr_carry_m ? 5'd0 : (nr_up_b2 ? nr_mp1_r[15:11] : nw_r[32:28]),
		nr_carry_m ? 5'd0 : (nr_up_b1 ? nr_mp1_r[10:6]  : nw_r[27:23]),
		nr_carry_m ? 6'd0 : (nr_up_b  ? nr_mp1_r[5:0]   : nw_r[22:17])
	};
`endif
	wire [31:0] nr = {
		nr_ovf_hi ? {ns_r_hi, 8'hFF, 7'd0} : nr_udf_hi ? {ns_r_hi, 15'd0} : {ns_r_lo, nr_e_final[7:0], nr_m_final[22:16]},
		(nr_ovf_b || nr_udf_b) ? 16'd0 : nr_m_final[15:0]
	};
	wire nz_r_lo, nz_r_hi;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nzrlo (.I0(nz_r), .O(nz_r_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nzrhi (.I0(nz_r), .O(nz_r_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign nz_r_lo = nz_r;
	assign nz_r_hi = nz_r;
`else
	assign nz_r_lo = nz_r && en_post_xu3[12];
	assign nz_r_hi = nz_r && en_post_xu3[13];
`endif

	wire [31:0] fin = {
		nz_r_hi ? 16'd0 : nr_r[31:16],
		nz_r_lo ? 16'd0 : nr_r[15:0]
	};

	/* LOAD: the result's exponent (rcp, rsq, fsqrt, exp2); z of sin/cos. */
	wire [23:0] exab = rop_dt_exab == ATG_XU_RCP[2:0] ? {12'd100, 4'd0, le} :	/* -50 - (e - 150) */
		rop_dt_exab == ATG_XU_RSQ[2:0] ? {-12'sd40, hee_r} : rop_dt_exab == ATG_XU_FSQRT[2:0] ? {hee_r, 12'd13} :
		{{3{ev_r[38]}}, ev_r[38:30], 12'd38};
	reg [23:0] exab_r;
	wire [11:0] ex_l;
	reg [11:0] ex_l_r;
	wire [38:0] zq;
	wire [38:0] zq_r;
	am_sub #(.W(12)) u_ex (.a(exab_r[23:12]), .b(exab_r[11:0]), .bi(1'b0), .d(ex_l), .bo(carry_unused[16]));
	am_sub #(.W(39)) u_zq (.a(39'h4000000000), .b({1'b0, t1_r[37:0]}), .bi(1'b0), .d(zq),
		.bo(carry_unused[17]));

	wire linf_hi, linf_hi_b, linf_hi_c, linf_lo, linf_lo1;
	wire ls_res_hi0, ls_res_lo0, ls_res_lo1;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_linf_hi  (.I0(linf_r), .O(linf_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_linf_hib (.I0(linf_r), .O(linf_hi_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_linf_hic (.I0(linf_r), .O(linf_hi_c));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_linf_lo  (.I0(linf_r), .O(linf_lo));
	assign linf_lo1 = linf_lo;
	assign ls_res_hi0 = ls_res;
	assign ls_res_lo0 = ls_res;
	assign ls_res_lo1 = ls_res;
`elsif SYNTH_KINTEX_ULTRASCALE
	assign linf_hi = linf_r;
	assign linf_hi_b = linf_r;
	assign linf_hi_c = linf_r;
	assign linf_lo = linf_r;
	assign linf_lo1 = linf_r;
	assign ls_res_hi0 = ls_res;
	assign ls_res_lo0 = ls_res;
	assign ls_res_lo1 = ls_res;
`else
	assign linf_hi   = linf_r && en_post_xu3[14];
	assign linf_hi_b = linf_r && en_post_xu3[15];
	assign linf_hi_c = linf_r && en_post_xu3[14];
	assign linf_lo   = linf_r && en_post_xu4[0];
	assign linf_lo1  = linf_r && en_post_xu23[13];
	assign ls_res_hi0 = lx[31] && en_post_xu23[14];
	assign ls_res_lo0 = lx[31] && en_post_xu24[0];
	assign ls_res_lo1 = lx[31] && en_post_xu24[1];
`endif
	/* Precomputed LOAD special condition and result (registered in LOAD sub_st 8) */
	wire [2:0] rop_load_ctl_hi_a, rop_load_ctl_hi_b, rop_load_ctl_hi_c, rop_load_ctl_hi_d, rop_load_ctl_hi_e, rop_load_ctl_hi_f;
`ifdef SYNTH_KINTEX7
	genvar grlch;
	generate
		for (grlch = 0; grlch < 3; grlch = grlch + 1) begin : g_rlch_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rlcha (.I0(rop_load_ctl_hi[grlch]), .O(rop_load_ctl_hi_a[grlch]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rlchb (.I0(rop_load_ctl_hi[grlch]), .O(rop_load_ctl_hi_b[grlch]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rlchc (.I0(rop_load_ctl_hi[grlch]), .O(rop_load_ctl_hi_c[grlch]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rlchd (.I0(rop_load_ctl_hi[grlch]), .O(rop_load_ctl_hi_d[grlch]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rlche (.I0(rop_load_ctl_hi[grlch]), .O(rop_load_ctl_hi_e[grlch]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rlchf (.I0(rop_load_ctl_hi[grlch]), .O(rop_load_ctl_hi_f[grlch]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar grlch;
	generate
		for (grlch = 0; grlch < 3; grlch = grlch + 1) begin : g_rlch_buf
			assign rop_load_ctl_hi_a[grlch] = rop_load_ctl_hi[grlch];
			assign rop_load_ctl_hi_b[grlch] = rop_load_ctl_hi[grlch];
			assign rop_load_ctl_hi_c[grlch] = rop_load_ctl_hi[grlch];
			assign rop_load_ctl_hi_d[grlch] = rop_load_ctl_hi[grlch];
			assign rop_load_ctl_hi_e[grlch] = rop_load_ctl_hi[grlch];
			assign rop_load_ctl_hi_f[grlch] = rop_load_ctl_hi[grlch];
		end
	endgenerate
`else
	assign rop_load_ctl_hi_a = rop_load_ctl_hi & {3{en_post_xu4[1]}};
	assign rop_load_ctl_hi_b = rop_load_ctl_hi & {3{en_post_xu4[2]}};
	assign rop_load_ctl_hi_c = rop_load_ctl_hi & {3{en_post_xu4[2]}};
	assign rop_load_ctl_hi_d = rop_load_ctl_hi & {3{en_post_xu4[2]}};
	assign rop_load_ctl_hi_e = rop_load_ctl_hi & {3{en_post_xu4[2]}};
	assign rop_load_ctl_hi_f = rop_load_ctl_hi & {3{en_post_xu4[2]}};
`endif
	reg ld_rcp_b1, ld_rsq_b1, ld_fsq_b1, ld_exp2_b1, ld_log2_b1, ld_sin_b1;
	reg ld_rcp_b0, ld_rsq_b0, ld_fsq_b0, ld_exp2_b0, ld_log2_b0, ld_sin_b0;
	(* keep = "true", equivalent_register_removal = "no" *) reg ld_rcp_b1h, ld_rsq_b1h, ld_rsqfsq_b1h, ld_exp2_b1h, ld_log2_b1h, ld_sin_b1h, ld_oth_b1h;
	(* keep = "true", equivalent_register_removal = "no" *) reg ld_rcp_b1l, ld_rsq_b1l, ld_rsqfsq_b1l, ld_exp2_b1l, ld_log2_b1l, ld_sin_b1l, ld_oth_b1l;
	(* keep = "true", equivalent_register_removal = "no" *) reg ld_rcp_b0h, ld_rsq_b0h, ld_rsqfsq_b0h, ld_exp2_b0h, ld_log2_b0h, ld_sin_b0h, ld_oth_b0h;
	(* keep = "true", equivalent_register_removal = "no" *) reg ld_rcp_b0l, ld_rsq_b0l, ld_rsqfsq_b0l, ld_exp2_b0l, ld_log2_b0l, ld_sin_b0l, ld_oth_b0l;
	(* keep = "true", equivalent_register_removal = "no" *) reg ld_rcp_go,  ld_rsqfsq_go, ld_exp2_go, ld_log2_go, ld_oth_go;
	reg ld_rcp_l0, ld_rsq_l0, ld_fsq_l0, ld_exp2_l0, ld_log2_l0, ld_sin_l0;
	reg ld_rcp_l1, ld_rsq_l1, ld_fsq_l1, ld_exp2_l1, ld_log2_l1, ld_sin_l1;
	reg load_go_step_w;
	reg [15:0] load_res_w_lo;
	reg [7:0] load_res_w_hi_b0, load_res_w_hi_b1;
`ifdef SYNTH_KINTEX7
	always @(*) begin
		load_go_step_w = 1'b0;
		case (rop_load_ctl_hi_e)
		ATG_XU_RCP[2:0]:
			if (!(lzero_r || linf_hi) && !lnan_r)
				load_go_step_w = 1'b1;
		ATG_XU_RSQ[2:0], ATG_XU_FSQRT[2:0]:
			if (!lzero_r && !(lnan_r || ls_res) && !linf_hi)
				load_go_step_w = 1'b1;
		ATG_XU_EXP2[2:0]:
			if (!lzero_r && !(linf_hi || (!lnan_r && le_ge135_r)) && !lnan_r)
				load_go_step_w = 1'b1;
		ATG_XU_LOG2[2:0]:
			if (!lzero_r && !(lnan_r || ls_res) && !linf_hi)
				load_go_step_w = 1'b1;
		default:
			if (!(lnan_r || linf_hi) && !le_lt115_r)
				load_go_step_w = 1'b1;
		endcase
	end
	always @(*) begin
		load_res_w_hi_b1[3:0] = 4'hF;
		case (rop_load_ctl_hi_d)
		ATG_XU_RCP[2:0]:
			if (lzero_r || linf_hi)
				load_res_w_hi_b1[3:0] = linf_hi ? 4'd0 : 4'hF;
		ATG_XU_RSQ[2:0], ATG_XU_FSQRT[2:0]:
			if (lzero_r)
				load_res_w_hi_b1[3:0] = rop_load_ctl_hi_c == ATG_XU_RSQ[2:0] ? 4'hF : lx[27:24];
			else if (lnan_r || ls_res)
				load_res_w_hi_b1[3:0] = 4'hF;
			else if (linf_hi)
				load_res_w_hi_b1[3:0] = rop_load_ctl_hi_c == ATG_XU_RSQ[2:0] ? 4'd0 : lx[27:24];
		ATG_XU_EXP2[2:0]:
			if (lzero_r)
				load_res_w_hi_b1[3:0] = 4'hF;
			else if (linf_hi || (!lnan_r && le_ge135_r))
				load_res_w_hi_b1[3:0] = ls_res ? 4'd0 : 4'hF;
		ATG_XU_LOG2[2:0]:
			if (lzero_r)
				load_res_w_hi_b1[3:0] = 4'hF;
			else if (lnan_r || ls_res)
				load_res_w_hi_b1[3:0] = 4'hF;
			else if (linf_hi)
				load_res_w_hi_b1[3:0] = lx[27:24];
		default:
			if (lnan_r || linf_hi)
				load_res_w_hi_b1[3:0] = 4'hF;
			else if (le_lt115_r)
				load_res_w_hi_b1[3:0] = rop_load_ctl_hi_d == ATG_XU_SIN[2:0] ? lx[27:24] : 4'hF;
		endcase
	end
	always @(*) begin
		load_res_w_hi_b1[7:4] = 4'h7;
		case (rop_load_ctl_hi_f)
		ATG_XU_RCP[2:0]:
			if (lzero_r || linf_hi_c)
				load_res_w_hi_b1[7:4] = {ls_res, linf_hi_c ? 3'd0 : 3'h7};
		ATG_XU_RSQ[2:0], ATG_XU_FSQRT[2:0]:
			if (lzero_r)
				load_res_w_hi_b1[7:4] = rop_load_ctl_hi_f == ATG_XU_RSQ[2:0] ? {ls_res, 3'h7} : lx[31:28];
			else if (lnan_r || ls_res)
				load_res_w_hi_b1[7:4] = 4'h7;
			else if (linf_hi_c)
				load_res_w_hi_b1[7:4] = rop_load_ctl_hi_f == ATG_XU_RSQ[2:0] ? 4'd0 : lx[31:28];
		ATG_XU_EXP2[2:0]:
			if (lzero_r)
				load_res_w_hi_b1[7:4] = 4'h3;
			else if (linf_hi_c || (!lnan_r && le_ge135_r))
				load_res_w_hi_b1[7:4] = ls_res ? 4'd0 : 4'h7;
		ATG_XU_LOG2[2:0]:
			if (lzero_r)
				load_res_w_hi_b1[7:4] = 4'hF;
			else if (lnan_r || ls_res)
				load_res_w_hi_b1[7:4] = 4'h7;
			else if (linf_hi_c)
				load_res_w_hi_b1[7:4] = lx[31:28];
		default:
			if (lnan_r || linf_hi_c)
				load_res_w_hi_b1[7:4] = 4'h7;
			else if (le_lt115_r)
				load_res_w_hi_b1[7:4] = rop_load_ctl_hi_f == ATG_XU_SIN[2:0] ? lx[31:28] : 4'h3;
		endcase
	end
	always @(*) begin
		load_res_w_hi_b0 = 8'hC0;
		case (rop_load_ctl_hi_b)
		ATG_XU_RCP[2:0]:
			if (lzero_r_hi0 || linf_hi_b)
				load_res_w_hi_b0 = linf_hi_b ? 8'd0 : 8'h80;
		ATG_XU_RSQ[2:0], ATG_XU_FSQRT[2:0]:
			if (lzero_r_hi0)
				load_res_w_hi_b0 = rop_load_ctl_hi_b == ATG_XU_RSQ[2:0] ? 8'h80 : lx[23:16];
			else if (lnan_r_hi0 || ls_res_hi0)
				load_res_w_hi_b0 = 8'hC0;
			else if (linf_hi_b)
				load_res_w_hi_b0 = rop_load_ctl_hi_b == ATG_XU_RSQ[2:0] ? 8'd0 : lx[23:16];
		ATG_XU_EXP2[2:0]:
			if (lzero_r_hi0)
				load_res_w_hi_b0 = 8'h80;
			else if (linf_hi_b || (!lnan_r_hi0 && le_ge135_r_hi0))
				load_res_w_hi_b0 = ls_res_hi0 ? 8'd0 : 8'h80;
		ATG_XU_LOG2[2:0]:
			if (lzero_r_hi0)
				load_res_w_hi_b0 = 8'h80;
			else if (lnan_r_hi0 || ls_res_hi0)
				load_res_w_hi_b0 = 8'hC0;
			else if (linf_hi_b)
				load_res_w_hi_b0 = lx[23:16];
		default:
			if (lnan_r_hi0 || linf_hi_b)
				load_res_w_hi_b0 = 8'hC0;
			else if (le_lt115_r_hi0)
				load_res_w_hi_b0 = rop_load_ctl_hi_b == ATG_XU_SIN[2:0] ? lx[23:16] : 8'h80;
		endcase
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	always @(*) begin
		load_go_step_w = 1'b0;
		load_res_w_hi_b1 = 8'h7F;
		case (rop_load_ctl_hi_b)
		ATG_XU_RCP[2:0]:
			if (lzero_r || linf_hi)
				load_res_w_hi_b1 = {ls_res, linf_hi ? 7'd0 : 7'h7F};
			else if (!lnan_r)
				load_go_step_w = 1'b1;
		ATG_XU_RSQ[2:0], ATG_XU_FSQRT[2:0]:
			if (lzero_r)
				load_res_w_hi_b1 = rop_load_ctl_hi_c == ATG_XU_RSQ[2:0] ? {ls_res, 7'h7F} : lx[31:24];
			else if (lnan_r || ls_res)
				load_res_w_hi_b1 = 8'h7F;
			else if (linf_hi)
				load_res_w_hi_b1 = rop_load_ctl_hi_c == ATG_XU_RSQ[2:0] ? 8'd0 : lx[31:24];
			else
				load_go_step_w = 1'b1;
		ATG_XU_EXP2[2:0]:
			if (lzero_r)
				load_res_w_hi_b1 = 8'h3F;
			else if (linf_hi || (!lnan_r && le_ge135_r))
				load_res_w_hi_b1 = ls_res ? 8'd0 : 8'h7F;
			else if (!lnan_r)
				load_go_step_w = 1'b1;
		ATG_XU_LOG2[2:0]:
			if (lzero_r)
				load_res_w_hi_b1 = 8'hFF;
			else if (lnan_r || ls_res)
				load_res_w_hi_b1 = 8'h7F;
			else if (linf_hi)
				load_res_w_hi_b1 = lx[31:24];
			else
				load_go_step_w = 1'b1;
		default:
			if (lnan_r || linf_hi)
				load_res_w_hi_b1 = 8'h7F;
			else if (le_lt115_r)
				load_res_w_hi_b1 = rop_load_ctl_hi_c == ATG_XU_SIN[2:0] ? lx[31:24] : 8'h3F;
			else
				load_go_step_w = 1'b1;
		endcase
	end
	always @(*) begin
		load_res_w_hi_b0 = 8'hC0;
		case (rop_load_ctl_hi_b)
		ATG_XU_RCP[2:0]:
			if (lzero_r_hi0 || linf_hi_b)
				load_res_w_hi_b0 = linf_hi_b ? 8'd0 : 8'h80;
		ATG_XU_RSQ[2:0], ATG_XU_FSQRT[2:0]:
			if (lzero_r_hi0)
				load_res_w_hi_b0 = rop_load_ctl_hi_b == ATG_XU_RSQ[2:0] ? 8'h80 : lx[23:16];
			else if (lnan_r_hi0 || ls_res_hi0)
				load_res_w_hi_b0 = 8'hC0;
			else if (linf_hi_b)
				load_res_w_hi_b0 = rop_load_ctl_hi_b == ATG_XU_RSQ[2:0] ? 8'd0 : lx[23:16];
		ATG_XU_EXP2[2:0]:
			if (lzero_r_hi0)
				load_res_w_hi_b0 = 8'h80;
			else if (linf_hi_b || (!lnan_r_hi0 && le_ge135_r_hi0))
				load_res_w_hi_b0 = ls_res_hi0 ? 8'd0 : 8'h80;
		ATG_XU_LOG2[2:0]:
			if (lzero_r_hi0)
				load_res_w_hi_b0 = 8'h80;
			else if (lnan_r_hi0 || ls_res_hi0)
				load_res_w_hi_b0 = 8'hC0;
			else if (linf_hi_b)
				load_res_w_hi_b0 = lx[23:16];
		default:
			if (lnan_r_hi0 || linf_hi_b)
				load_res_w_hi_b0 = 8'hC0;
			else if (le_lt115_r_hi0)
				load_res_w_hi_b0 = rop_load_ctl_hi_b == ATG_XU_SIN[2:0] ? lx[23:16] : 8'h80;
		endcase
	end
`else
	wire go_rcp    = ld_rcp_go    && !(lzero_r_go || linf_r_go || lnan_r_go);
	wire go_rsqfsq = ld_rsqfsq_go && !(lzero_r_go || lnan_r_go || ls_res_go || linf_r_go);
	wire go_exp2   = ld_exp2_go   && !(lzero_r_go || linf_r_go || lnan_r_go || le_ge135_r_go);
	wire go_log2   = ld_log2_go   && !(lzero_r_go || lnan_r_go || ls_res_go || linf_r_go);
	wire go_other  = ld_oth_go    && !(lnan_r_go || linf_r_go || le_lt115_r_go);
	always @(*) begin
		load_go_step_w = go_rcp || go_rsqfsq || go_exp2 || go_log2 || go_other;
	end
	wire [3:0] b1h_rcp    = (lzero_r_b1h || linf_r_b1h) ? {ls_res_b1h, (linf_r_b1h ? 3'd0 : 3'h7)} : 4'h7;
	wire [3:0] b1h_rsqfsq = lzero_r_b1h ? (ld_rsq_b1h ? {ls_res_b1h, 3'h7} : lx[31:28]) :
	                        (lnan_r_b1h || ls_res_b1h) ? 4'h7 :
	                        linf_r_b1h ? (ld_rsq_b1h ? 4'd0 : lx[31:28]) : 4'h7;
	wire [3:0] b1h_exp2   = lzero_r_b1h ? 4'h3 :
	                        (linf_r_b1h || (!lnan_r_b1h && le_ge135_r_b1h)) ? (ls_res_b1h ? 4'd0 : 4'h7) : 4'h7;
	wire [3:0] b1h_log2   = lzero_r_b1h ? 4'hF :
	                        (lnan_r_b1h || ls_res_b1h) ? 4'h7 :
	                        linf_r_b1h ? lx[31:28] : 4'h7;
	wire [3:0] b1h_oth    = (lnan_r_b1h || linf_r_b1h) ? 4'h7 :
	                        le_lt115_r_b1h ? (ld_sin_b1h ? lx[31:28] : 4'h3) : 4'h7;

	wire [3:0] b1l_rcp    = (lzero_r_b1l || linf_r_b1l) ? (linf_r_b1l ? 4'h0 : 4'hF) : 4'hF;
	wire [3:0] b1l_rsqfsq = lzero_r_b1l ? (ld_rsq_b1l ? 4'hF : lx[27:24]) :
	                        (lnan_r_b1l || ls_res_b1l) ? 4'hF :
	                        linf_r_b1l ? (ld_rsq_b1l ? 4'd0 : lx[27:24]) : 4'hF;
	wire [3:0] b1l_exp2   = lzero_r_b1l ? 4'hF :
	                        (linf_r_b1l || (!lnan_r_b1l && le_ge135_r_b1l)) ? (ls_res_b1l ? 4'd0 : 4'hF) : 4'hF;
	wire [3:0] b1l_log2   = lzero_r_b1l ? 4'hF :
	                        (lnan_r_b1l || ls_res_b1l) ? 4'hF :
	                        linf_r_b1l ? lx[27:24] : 4'hF;
	wire [3:0] b1l_oth    = (lnan_r_b1l || linf_r_b1l) ? 4'hF :
	                        le_lt115_r_b1l ? (ld_sin_b1l ? lx[27:24] : 4'hF) : 4'hF;

	always @(*) begin
		load_res_w_hi_b1[7:4] =
			({4{ld_rcp_b1h}}    & b1h_rcp)    |
			({4{ld_rsqfsq_b1h}} & b1h_rsqfsq) |
			({4{ld_exp2_b1h}}   & b1h_exp2)   |
			({4{ld_log2_b1h}}   & b1h_log2)   |
			({4{ld_oth_b1h}}    & b1h_oth);
		load_res_w_hi_b1[3:0] =
			({4{ld_rcp_b1l}}    & b1l_rcp)    |
			({4{ld_rsqfsq_b1l}} & b1l_rsqfsq) |
			({4{ld_exp2_b1l}}   & b1l_exp2)   |
			({4{ld_log2_b1l}}   & b1l_log2)   |
			({4{ld_oth_b1l}}    & b1l_oth);
	end

	wire [3:0] b0h_rcp    = (lzero_r_b0h || linf_r_b0h) ? (linf_r_b0h ? 4'd0 : 4'h8) : 4'hC;
	wire [3:0] b0h_rsqfsq = lzero_r_b0h ? (ld_rsq_b0h ? 4'h8 : lx[23:20]) :
	                        (lnan_r_b0h || ls_res_b0h) ? 4'hC :
	                        linf_r_b0h ? (ld_rsq_b0h ? 4'd0 : lx[23:20]) : 4'hC;
	wire [3:0] b0h_exp2   = lzero_r_b0h ? 4'h8 :
	                        (linf_r_b0h || (!lnan_r_b0h && le_ge135_r_b0h)) ? (ls_res_b0h ? 4'd0 : 4'h8) : 4'hC;
	wire [3:0] b0h_log2   = lzero_r_b0h ? 4'h8 :
	                        (lnan_r_b0h || ls_res_b0h) ? 4'hC :
	                        linf_r_b0h ? lx[23:20] : 4'hC;
	wire [3:0] b0h_oth    = (lnan_r_b0h || linf_r_b0h) ? 4'hC :
	                        le_lt115_r_b0h ? (ld_sin_b0h ? lx[23:20] : 4'h8) : 4'hC;

	wire [3:0] b0l_rsqfsq = (lzero_r_b0l || (!lnan_r_b0l && !ls_res_b0l && linf_r_b0l)) ? (!ld_rsq_b0l ? lx[19:16] : 4'd0) : 4'd0;
	wire [3:0] b0l_log2   = (!lzero_r_b0l && !lnan_r_b0l && !ls_res_b0l && linf_r_b0l) ? lx[19:16] : 4'd0;
	wire [3:0] b0l_oth    = (!lnan_r_b0l && !linf_r_b0l && le_lt115_r_b0l && ld_sin_b0l) ? lx[19:16] : 4'd0;
	always @(*) begin
		load_res_w_hi_b0[7:4] =
			({4{ld_rcp_b0h}}    & b0h_rcp)    |
			({4{ld_rsqfsq_b0h}} & b0h_rsqfsq) |
			({4{ld_exp2_b0h}}   & b0h_exp2)   |
			({4{ld_log2_b0h}}   & b0h_log2)   |
			({4{ld_oth_b0h}}    & b0h_oth);
		load_res_w_hi_b0[3:0] =
			({4{ld_rsqfsq_b0l}} & b0l_rsqfsq) |
			({4{ld_log2_b0l}}   & b0l_log2)   |
			({4{ld_oth_b0l}}    & b0l_oth);
	end
`endif
	wire [15:0] load_res_w_hi = {load_res_w_hi_b1, load_res_w_hi_b0};
	reg [7:0] load_res_w_lo_b0, load_res_w_lo_b1;
`ifdef SYNTH_KINTEX7
	always @(*) begin
		load_res_w_lo_b0 = 8'd0;
		case (rop_load_ctl_lo)
		ATG_XU_RCP[2:0]:
			if (lzero_r_lo0 || linf_lo)
				load_res_w_lo_b0 = 8'd0;
		ATG_XU_RSQ[2:0], ATG_XU_FSQRT[2:0]:
			if (lzero_r_lo0)
				load_res_w_lo_b0 = rop_load_ctl_lo == ATG_XU_RSQ[2:0] ? 8'd0 : lx[7:0];
			else if (lnan_r_lo0 || ls_res_lo0)
				load_res_w_lo_b0 = 8'd0;
			else if (linf_lo)
				load_res_w_lo_b0 = rop_load_ctl_lo == ATG_XU_RSQ[2:0] ? 8'd0 : lx[7:0];
		ATG_XU_EXP2[2:0]:
			load_res_w_lo_b0 = 8'd0;
		ATG_XU_LOG2[2:0]:
			load_res_w_lo_b0 = 8'd0;
		default:
			if (lnan_r_lo0 || linf_lo)
				load_res_w_lo_b0 = 8'd0;
			else if (le_lt115_r_lo0)
				load_res_w_lo_b0 = rop_load_ctl_lo == ATG_XU_SIN[2:0] ? lx[7:0] : 8'd0;
		endcase
		load_res_w_lo_b1 = 8'd0;
		case (rop_load_ctl_lo)
		ATG_XU_RCP[2:0]:
			if (lzero_r_lo1 || linf_lo1)
				load_res_w_lo_b1 = 8'd0;
		ATG_XU_RSQ[2:0], ATG_XU_FSQRT[2:0]:
			if (lzero_r_lo1)
				load_res_w_lo_b1 = rop_load_ctl_lo == ATG_XU_RSQ[2:0] ? 8'd0 : lx[15:8];
			else if (lnan_r_lo1 || ls_res_lo1)
				load_res_w_lo_b1 = 8'd0;
			else if (linf_lo1)
				load_res_w_lo_b1 = rop_load_ctl_lo == ATG_XU_RSQ[2:0] ? 8'd0 : lx[15:8];
		ATG_XU_EXP2[2:0]:
			load_res_w_lo_b1 = 8'd0;
		ATG_XU_LOG2[2:0]:
			load_res_w_lo_b1 = 8'd0;
		default:
			if (lnan_r_lo1 || linf_lo1)
				load_res_w_lo_b1 = 8'd0;
			else if (le_lt115_r_lo1)
				load_res_w_lo_b1 = rop_load_ctl_lo == ATG_XU_SIN[2:0] ? lx[15:8] : 8'd0;
		endcase
		load_res_w_lo = {load_res_w_lo_b1, load_res_w_lo_b0};
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	always @(*) begin
		load_res_w_lo_b0 = 8'd0;
		case (rop_load_ctl_lo)
		ATG_XU_RCP[2:0]:
			if (lzero_r_lo0 || linf_lo)
				load_res_w_lo_b0 = 8'd0;
		ATG_XU_RSQ[2:0], ATG_XU_FSQRT[2:0]:
			if (lzero_r_lo0)
				load_res_w_lo_b0 = rop_load_ctl_lo == ATG_XU_RSQ[2:0] ? 8'd0 : lx[7:0];
			else if (lnan_r_lo0 || ls_res_lo0)
				load_res_w_lo_b0 = 8'd0;
			else if (linf_lo)
				load_res_w_lo_b0 = rop_load_ctl_lo == ATG_XU_RSQ[2:0] ? 8'd0 : lx[7:0];
		ATG_XU_EXP2[2:0]:
			load_res_w_lo_b0 = 8'd0;
		ATG_XU_LOG2[2:0]:
			load_res_w_lo_b0 = 8'd0;
		default:
			if (lnan_r_lo0 || linf_lo)
				load_res_w_lo_b0 = 8'd0;
			else if (le_lt115_r_lo0)
				load_res_w_lo_b0 = rop_load_ctl_lo == ATG_XU_SIN[2:0] ? lx[7:0] : 8'd0;
		endcase
		load_res_w_lo_b1 = 8'd0;
		case (rop_load_ctl_lo)
		ATG_XU_RCP[2:0]:
			if (lzero_r_lo1 || linf_lo1)
				load_res_w_lo_b1 = 8'd0;
		ATG_XU_RSQ[2:0], ATG_XU_FSQRT[2:0]:
			if (lzero_r_lo1)
				load_res_w_lo_b1 = rop_load_ctl_lo == ATG_XU_RSQ[2:0] ? 8'd0 : lx[15:8];
			else if (lnan_r_lo1 || ls_res_lo1)
				load_res_w_lo_b1 = 8'd0;
			else if (linf_lo1)
				load_res_w_lo_b1 = rop_load_ctl_lo == ATG_XU_RSQ[2:0] ? 8'd0 : lx[15:8];
		ATG_XU_EXP2[2:0]:
			load_res_w_lo_b1 = 8'd0;
		ATG_XU_LOG2[2:0]:
			load_res_w_lo_b1 = 8'd0;
		default:
			if (lnan_r_lo1 || linf_lo1)
				load_res_w_lo_b1 = 8'd0;
			else if (le_lt115_r_lo1)
				load_res_w_lo_b1 = rop_load_ctl_lo == ATG_XU_SIN[2:0] ? lx[15:8] : 8'd0;
		endcase
		load_res_w_lo = {load_res_w_lo_b1, load_res_w_lo_b0};
	end
`else
	always @(*) begin
		load_res_w_lo_b0 = 8'd0;
		if ((ld_fsq_l0 && (lzero_r_lo0 || (!lnan_r_lo0 && !ls_res_lo0 && linf_lo))) ||
		    (ld_sin_l0 && !lnan_r_lo0 && !linf_lo && le_lt115_r_lo0))
			load_res_w_lo_b0 = lx[7:0];
		load_res_w_lo_b1 = 8'd0;
		if ((ld_fsq_l1 && (lzero_r_lo1 || (!lnan_r_lo1 && !ls_res_lo1 && linf_lo1))) ||
		    (ld_sin_l1 && !lnan_r_lo1 && !linf_lo1 && le_lt115_r_lo1))
			load_res_w_lo_b1 = lx[15:8];
		load_res_w_lo = {load_res_w_lo_b1, load_res_w_lo_b0};
	end
`endif
	wire [31:0] load_res_w = {load_res_w_hi, load_res_w_lo};

	/* STEP: the step count and the CORDIC rotation. */
	(* dont_touch = "true" *) wire [5:0] step1;
	wire [5:0] step1_b;
	am_add #(.W(6)) u_step (.a(step_cnt), .b(6'd0), .ci(1'b1), .s(step1), .co(carry_unused[18]));
`ifdef SYNTH_KINTEX7
	genvar gstp1;
	generate
		for (gstp1 = 0; gstp1 < 6; gstp1 = gstp1 + 1) begin : g_step1_b
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_stp1b (.I0(step1[gstp1]), .O(step1_b[gstp1]));
		end
	endgenerate
`else
	assign step1_b = step1;
`endif
	wire [35:0] cysh, cxsh, cx_n, cy_n;
	wire [35:0] cysh_r, cxsh_r, cx_n_r, cy_n_r;
	wire [40:0] z_n;
	wire [40:0] z_n_r;
	wire [34:0] dtr_r, strl_r;
	wire strl34_snext_0, strl34_snext_1, strl34_snext_2, strl34_snext_stk, strl34_root;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_s34sn0 (.I0(strl_r[34]), .O(strl34_snext_0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_s34sn1 (.I0(strl_r[34]), .O(strl34_snext_1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_s34sn2 (.I0(strl_r[34]), .O(strl34_snext_2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_s34stk (.I0(strl_r[34]), .O(strl34_snext_stk));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_s34rt  (.I0(strl_r[34]), .O(strl34_root));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign strl34_snext_0 = strl_r[34];
	assign strl34_snext_1 = strl_r[34];
	assign strl34_snext_2 = strl_r[34];
	assign strl34_snext_stk = strl_r[34];
	assign strl34_root = strl_r[34];
`else
	assign strl34_snext_0   = strl_r[34] && en_post_xu4[3];
	assign strl34_snext_1   = strl_r[34] && en_post_xu4[4];
	assign strl34_snext_2   = strl_r[34] && en_post_xu4[5];
	assign strl34_snext_stk = strl_r[34] && en_post_xu4[6];
	assign strl34_root      = strl_r[34] && en_post_xu4[7];
`endif

	wire [33:0] snext_r = {
		strl34_snext_2 ? srem[33:22] : strl_r[33:22],
		strl34_snext_1 ? srem[21:11] : strl_r[21:11],
		strl34_snext_0 ? srem[10:0]  : strl_r[10:0]
	};
	wire cx35_sh, cy35_sh;
	wire z40_cx0_a, z40_cx0_b, z40_cx1_a, z40_cx1_b, z40_cx2_a, z40_cx2_b;
	wire z40_cy0_a, z40_cy0_b, z40_cy1_a, z40_cy1_b, z40_cy2_a, z40_cy2_b, z40_z;
	wire z40_z_lo_a, z40_z_lo_b, z40_z_m0_a, z40_z_m0_b, z40_z_m1_a, z40_z_m1_b, z40_z_hi0_a, z40_z_hi0_b, z40_z_hi1_a, z40_z_hi1_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg z_40_lo_ra, z_40_lo_rb, z_40_m0_ra, z_40_m0_rb, z_40_m1_ra, z_40_m1_rb, z_40_hi0_ra, z_40_hi0_rb, z_40_hi1_ra, z_40_hi1_rb;
	(* keep = "true", equivalent_register_removal = "no" *) reg z_40_cx0_ra, z_40_cx0_rb, z_40_cx1_ra, z_40_cx1_rb, z_40_cx2_ra, z_40_cx2_rb;
	(* keep = "true", equivalent_register_removal = "no" *) reg z_40_cy0_ra, z_40_cy0_rb, z_40_cy1_ra, z_40_cy1_rb, z_40_cy2_ra, z_40_cy2_rb;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cx35sh (.I0(cx[35]), .O(cx35_sh));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cy35sh (.I0(cy[35]), .O(cy35_sh));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign cx35_sh = cx[35];
	assign cy35_sh = cy[35];
`else
	assign cx35_sh = cx[35] && en_post_xu4[8];
	assign cy35_sh = cy[35] && en_post_xu4[9];
`endif
	assign z40_cx0_a = !z_40_cx0_ra;
	assign z40_cx0_b = !z_40_cx0_rb;
	assign z40_cx1_a = !z_40_cx1_ra;
	assign z40_cx1_b = !z_40_cx1_rb;
	assign z40_cx2_a = !z_40_cx2_ra;
	assign z40_cx2_b = !z_40_cx2_rb;
	assign z40_cy0_a = z_40_cy0_ra;
	assign z40_cy0_b = z_40_cy0_rb;
	assign z40_cy1_a = z_40_cy1_ra;
	assign z40_cy1_b = z_40_cy1_rb;
	assign z40_cy2_a = z_40_cy2_ra;
	assign z40_cy2_b = z_40_cy2_rb;
	assign z40_z  = !z[40];
	assign z40_z_lo_a  = !z_40_lo_ra;
	assign z40_z_lo_b  = !z_40_lo_rb;
	assign z40_z_m0_a  = !z_40_m0_ra;
	assign z40_z_m0_b  = !z_40_m0_rb;
	assign z40_z_m1_a  = !z_40_m1_ra;
	assign z40_z_m1_b  = !z_40_m1_rb;
	assign z40_z_hi0_a = !z_40_hi0_ra;
	assign z40_z_hi0_b = !z_40_hi0_rb;
	assign z40_z_hi1_a = !z_40_hi1_ra;
	assign z40_z_hi1_b = !z_40_hi1_rb;

	atg_su_xu_sh #(.W(36), .SW(6), .DIR(1)) u_cysh (.clk(clk), .rst_n(rst_n), .a({cy35_sh, cy[34:0]}), .amt(step_cordic), .left(1'b0), .arith(1'b1), .y(cysh));
	atg_su_xu_sh #(.W(36), .SW(6), .DIR(1)) u_cxsh (.clk(clk), .rst_n(rst_n), .a({cx35_sh, cx[34:0]}), .amt(step_cordic), .left(1'b0), .arith(1'b1), .y(cxsh));
	/* 2-cycle registered 12b+12b+12b carry-select for u_cx and u_cy so z[40]/cx -> cxn/cyn <= 10 cmos3. */
	wire [11:0] cxn_lo, cxn_m0, cxn_m1, cxn_hi0, cxn_hi1;
	wire        cxn_c12, cxn_c24_0, cxn_c24_1, cxn_co0_unused, cxn_co1_unused;
	reg  [11:0] cxn_lo_r, cxn_m0_r, cxn_m1_r, cxn_hi0_r, cxn_hi1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg cxn_c12_r, cxn_c12_ra, cxn_c12_rb, cxn_c12_rc;
	reg         cxn_c24_0_r, cxn_c24_1_r;
	wire [11:0] cysh_eff_lo = {z40_cx0_b ? ~cysh_r[11:6]  : cysh_r[11:6],  z40_cx0_a ? ~cysh_r[5:0]   : cysh_r[5:0]};
	wire [11:0] cysh_eff_m  = {z40_cx1_b ? ~cysh_r[23:18] : cysh_r[23:18], z40_cx1_a ? ~cysh_r[17:12] : cysh_r[17:12]};
	wire [11:0] cysh_eff_hi = {z40_cx2_b ? ~cysh_r[35:30] : cysh_r[35:30], z40_cx2_a ? ~cysh_r[29:24] : cysh_r[29:24]};
	am_add #(.W(12)) u_cx_lo  (.a(cx[11:0]),  .b(cysh_eff_lo), .ci(z40_cx0_a), .s(cxn_lo),  .co(cxn_c12));
	am_add #(.W(12)) u_cx_m0  (.a(cx[23:12]), .b(cysh_eff_m),  .ci(1'b0),      .s(cxn_m0),  .co(cxn_c24_0));
	am_add #(.W(12)) u_cx_m1  (.a(cx[23:12]), .b(cysh_eff_m),  .ci(1'b1),      .s(cxn_m1),  .co(cxn_c24_1));
	am_add #(.W(12)) u_cx_hi0 (.a(cx[35:24]), .b(cysh_eff_hi), .ci(1'b0),      .s(cxn_hi0), .co(cxn_co0_unused));
	am_add #(.W(12)) u_cx_hi1 (.a(cx[35:24]), .b(cysh_eff_hi), .ci(1'b1),      .s(cxn_hi1), .co(cxn_co1_unused));
	wire cxn_c24_w = cxn_c12_rc ? cxn_c24_1_r : cxn_c24_0_r;
	assign cx_n = {cxn_c24_w ? cxn_hi1_r : cxn_hi0_r, cxn_c12_rb ? cxn_m1_r[11:6] : cxn_m0_r[11:6], cxn_c12_ra ? cxn_m1_r[5:0] : cxn_m0_r[5:0], cxn_lo_r};
	assign carry_unused[19] = &{1'b0, cxn_co0_unused, cxn_co1_unused};

	wire [11:0] cyn_lo, cyn_m0, cyn_m1, cyn_hi0, cyn_hi1;
	wire        cyn_c12, cyn_c24_0, cyn_c24_1, cyn_co0_unused, cyn_co1_unused;
	reg  [11:0] cyn_lo_r, cyn_m0_r, cyn_m1_r, cyn_hi0_r, cyn_hi1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg cyn_c12_r, cyn_c12_ra, cyn_c12_rb, cyn_c12_rc;
	reg         cyn_c24_0_r, cyn_c24_1_r;
	wire [11:0] cxsh_eff_lo = {z40_cy0_b ? ~cxsh_r[11:6]  : cxsh_r[11:6],  z40_cy0_a ? ~cxsh_r[5:0]   : cxsh_r[5:0]};
	wire [11:0] cxsh_eff_m  = {z40_cy1_b ? ~cxsh_r[23:18] : cxsh_r[23:18], z40_cy1_a ? ~cxsh_r[17:12] : cxsh_r[17:12]};
	wire [11:0] cxsh_eff_hi = {z40_cy2_b ? ~cxsh_r[35:30] : cxsh_r[35:30], z40_cy2_a ? ~cxsh_r[29:24] : cxsh_r[29:24]};
	am_add #(.W(12)) u_cy_lo  (.a(cy[11:0]),  .b(cxsh_eff_lo), .ci(z40_cy0_a), .s(cyn_lo),  .co(cyn_c12));
	am_add #(.W(12)) u_cy_m0  (.a(cy[23:12]), .b(cxsh_eff_m),  .ci(1'b0),      .s(cyn_m0),  .co(cyn_c24_0));
	am_add #(.W(12)) u_cy_m1  (.a(cy[23:12]), .b(cxsh_eff_m),  .ci(1'b1),      .s(cyn_m1),  .co(cyn_c24_1));
	am_add #(.W(12)) u_cy_hi0 (.a(cy[35:24]), .b(cxsh_eff_hi), .ci(1'b0),      .s(cyn_hi0), .co(cyn_co0_unused));
	am_add #(.W(12)) u_cy_hi1 (.a(cy[35:24]), .b(cxsh_eff_hi), .ci(1'b1),      .s(cyn_hi1), .co(cyn_co1_unused));
	wire cyn_c24_w = cyn_c12_rc ? cyn_c24_1_r : cyn_c24_0_r;
	assign cy_n = {cyn_c24_w ? cyn_hi1_r : cyn_hi0_r, cyn_c12_rb ? cyn_m1_r[11:6] : cyn_m0_r[11:6], cyn_c12_ra ? cyn_m1_r[5:0] : cyn_m0_r[5:0], cyn_lo_r};
	assign carry_unused[20] = &{1'b0, cyn_co0_unused, cyn_co1_unused};
	/* 2-cycle registered 14b+14b+13b carry-select for u_z so z -> zn_*_r <= 11 cmos3. */
	wire [13:0] atn_z_eff_lo  = {z40_z_lo_b  ? ~atn_r[13:7]  : atn_r[13:7],  z40_z_lo_a  ? ~atn_r[6:0]   : atn_r[6:0]};
	wire [13:0] atn_z_eff_m0  = {z40_z_m0_b  ? ~atn_r[27:21] : atn_r[27:21], z40_z_m0_a  ? ~atn_r[20:14] : atn_r[20:14]};
	wire [13:0] atn_z_eff_m1  = {z40_z_m1_b  ? ~atn_r[27:21] : atn_r[27:21], z40_z_m1_a  ? ~atn_r[20:14] : atn_r[20:14]};
	wire [12:0] atn_z_eff_hi0 = {z40_z_hi0_b ? ~{1'b0, atn_r[39:35]} : {1'b0, atn_r[39:35]}, z40_z_hi0_a ? ~atn_r[34:28] : atn_r[34:28]};
	wire [12:0] atn_z_eff_hi1 = {z40_z_hi1_b ? ~{1'b0, atn_r[39:35]} : {1'b0, atn_r[39:35]}, z40_z_hi1_a ? ~atn_r[34:28] : atn_r[34:28]};
	wire [13:0] zn_lo, zn_m0, zn_m1;
	wire [12:0] zn_hi0, zn_hi1;
	wire        zn_c14, zn_c28_0, zn_c28_1, zn_co0_unused, zn_co1_unused;
	reg  [13:0] zn_lo_r, zn_m0_r, zn_m1_r;
	reg  [12:0] zn_hi0_r, zn_hi1_r;
	reg         zn_c14_r, zn_c28_0_r, zn_c28_1_r;
	am_add #(.W(14)) u_z_lo  (.a(z[13:0]),  .b(atn_z_eff_lo),  .ci(z40_z_lo_a), .s(zn_lo),  .co(zn_c14));
	am_add #(.W(14)) u_z_m0  (.a(z[27:14]), .b(atn_z_eff_m0),  .ci(1'b0),     .s(zn_m0),  .co(zn_c28_0));
	am_add #(.W(14)) u_z_m1  (.a(z[27:14]), .b(atn_z_eff_m1),  .ci(1'b1),     .s(zn_m1),  .co(zn_c28_1));
	am_add #(.W(13)) u_z_hi0 (.a(z[40:28]), .b(atn_z_eff_hi0), .ci(1'b0),     .s(zn_hi0), .co(zn_co0_unused));
	am_add #(.W(13)) u_z_hi1 (.a(z[40:28]), .b(atn_z_eff_hi1), .ci(1'b1),     .s(zn_hi1), .co(zn_co1_unused));
	wire zn_c14_m, zn_c14_c;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_znc14m (.I0(zn_c14_r), .O(zn_c14_m));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_znc14c (.I0(zn_c14_r), .O(zn_c14_c));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign zn_c14_m = zn_c14_r;
	assign zn_c14_c = zn_c14_r;
`else
	assign zn_c14_m = zn_c14_r && en_post_xu4[10];
	assign zn_c14_c = zn_c14_r && en_post_xu4[11];
	wire zn_c14_m1 = zn_c14_r && en_post_xu38[5];
	wire zn_c14_c1 = zn_c14_r && en_post_xu38[6];
`endif
`ifdef SYNTH_KINTEX7
	wire zn_c28_w = zn_c14_c ? zn_c28_1_r : zn_c28_0_r;
	assign z_n = {zn_c28_w ? zn_hi1_r : zn_hi0_r, zn_c14_m ? zn_m1_r : zn_m0_r, zn_lo_r};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire zn_c28_w = zn_c14_c ? zn_c28_1_r : zn_c28_0_r;
	assign z_n = {zn_c28_w ? zn_hi1_r : zn_hi0_r, zn_c14_m ? zn_m1_r : zn_m0_r, zn_lo_r};
`else
	wire zn_c28_w0 = zn_c14_c  ? zn_c28_1_r : zn_c28_0_r;
	wire zn_c28_w1 = zn_c14_c1 ? zn_c28_1_r : zn_c28_0_r;
	assign z_n = {
		zn_c28_w1 ? zn_hi1_r[12:7] : zn_hi0_r[12:7],
		zn_c28_w0 ? zn_hi1_r[6:0]  : zn_hi0_r[6:0],
		zn_c14_m1 ? zn_m1_r[13:7]  : zn_m0_r[13:7],
		zn_c14_m  ? zn_m1_r[6:0]   : zn_m0_r[6:0],
		zn_lo_r
	};
`endif
	assign carry_unused[21] = &{1'b0, zn_co0_unused, zn_co1_unused};

	wire [3:0] sub_st1, sub_st_load1, sub_st_step1, sub_st_fin1;
	wire sub_st_co_unused, sub_st_l_co_unused, sub_st_s_co_unused, sub_st_f_co_unused;
	am_add #(.W(4)) u_sub_st      (.a(sub_st),      .b(4'd0), .ci(1'b1), .s(sub_st1),      .co(sub_st_co_unused));
	am_add #(.W(4)) u_sub_st_load (.a(sub_st_load), .b(4'd0), .ci(1'b1), .s(sub_st_load1), .co(sub_st_l_co_unused));
	am_add #(.W(4)) u_sub_st_step (.a(sub_st_step), .b(4'd0), .ci(1'b1), .s(sub_st_step1), .co(sub_st_s_co_unused));
	am_add #(.W(4)) u_sub_st_fin  (.a(sub_st_fin),  .b(4'd0), .ci(1'b1), .s(sub_st_fin1),  .co(sub_st_f_co_unused));
	wire idle_mine_b, idle_mine_c;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_idmb (.I0((st_d_b == IDLE) && mine), .O(idle_mine_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_idmc (.I0((st_d_c == IDLE) && mine), .O(idle_mine_c));
`else
	assign idle_mine_b = (st_d_b == IDLE) && mine;
	assign idle_mine_c = (st_d_c == IDLE) && mine;
`endif

	/* Replicated per-lane idle register to bound rx_we/rq_clr fanout <= 32 */
	wire idle_mine_ctl = (st == IDLE) && mine;
	(* keep = "true", dont_touch = "true" *) reg [NPHYS-1:0] st_idle_rep;

	wire g_tps_we  = (st_g == LOAD) && (sub_st_load_b == 4'd8);
	wire g_ev0_we  = (st_g == LOAD) && (sub_st_load_b == 4'd3);
	wire g_ev_we   = (st_g == LOAD) && (sub_st_load_b == 4'd5);
	wire g_t1_we   = (st_g == LOAD) && (sub_st_load_b == 4'd10);
	wire g_ttzq_we = (st_g == LOAD) && (sub_st_load_b == 4'd11);
	wire g_stp0_we = (st_g == STEP) && (sub_st_step == 4'd0);
	wire g_stp1_we = (st_g == STEP) && (sub_st_step == 4'd1);
	wire g_stp2_we = (st_g == STEP) && (sub_st_step == 4'd2);
	wire g_fin2_we = (st_g == FIN)  && (sub_st_fin_b == 4'd2);
	wire g_fin3_we = (st_g == FIN)  && (sub_st_fin_b == 4'd3);
	wire g_fin6_we = (st_g == FIN)  && (sub_st_fin_b == 4'd6);
	wire g_tt_we, g_zq_we, g_stp0_a, g_stp0_b, g_stp2_a, g_stp2_b;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gttw  (.I0(g_ttzq_we), .O(g_tt_we));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gzqw  (.I0(g_ttzq_we), .O(g_zq_we));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gst0a (.I0(g_stp0_we), .O(g_stp0_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gst0b (.I0(g_stp0_we), .O(g_stp0_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gst2a (.I0(g_stp2_we), .O(g_stp2_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gst2b (.I0(g_stp2_we), .O(g_stp2_b));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign g_tt_we = g_ttzq_we;
	assign g_zq_we = g_ttzq_we;
	assign g_stp0_a = g_stp0_we;
	assign g_stp0_b = g_stp0_we;
	assign g_stp2_a = g_stp2_we;
	assign g_stp2_b = g_stp2_we;
`else
	assign g_tt_we  = g_ttzq_we && en_post_xu4[12];
	assign g_zq_we  = g_ttzq_we && en_post_xu4[13];
	assign g_stp0_a = g_stp0_we && en_post_xu4[14];
	assign g_stp0_b = g_stp0_we && en_post_xu4[15];
	assign g_stp2_a = g_stp2_we && en_post_xu5[0];
	assign g_stp2_b = g_stp2_we && en_post_xu5[1];
`endif

	genvar gxl, gxh;
	generate
	for (gxl = 0; gxl < NPHYS; gxl = gxl + 1) begin : g_xu_lane_reg
		wire im_lane = st_idle_rep[gxl] && mine;
		wire rq_we_lane;
		wire [LW-1:0] li_rq_sl = (gxl < (NPHYS / 2)) ? li_rq_0 : li_rq_1;
`ifdef SYNTH_KINTEX7
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rqwln (.I0((st_cs == STORE) && (li_rq_sl == gxl[LW-1:0])), .O(rq_we_lane));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign rq_we_lane = (st_cs == STORE) && (li_rq_sl == gxl[LW-1:0]);
`else
		assign rq_we_lane = (st == STORE) && (li == gxl[LW-1:0]) && en_post_xu5[2 + (gxl % 8)];
`endif
		for (gxh = 0; gxh < 2; gxh = gxh + 1) begin : g_xu_half
			wire rx_we_lo, rx_we_hi, rq_clr_h, rq_we_h;
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rxwel (.I0(im_lane), .O(rx_we_lo));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rxweh (.I0(im_lane), .O(rx_we_hi));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rqclh (.I0(im_lane), .O(rq_clr_h));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rqweh (.I0(rq_we_lane), .O(rq_we_h));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign rx_we_lo = im_lane;
			assign rx_we_hi = im_lane;
			assign rq_clr_h = im_lane;
			assign rq_we_h = rq_we_lane;
`else
			assign rx_we_lo = im_lane    && en_post_xu5[10 + (gxh % 2)];
			assign rx_we_hi = im_lane    && en_post_xu5[12 + (gxh % 2)];
			assign rq_clr_h = im_lane    && en_post_xu5[14 + (gxh % 2)];
			assign rq_we_h  = rq_we_lane && en_post_xu6[0 + (gxh % 2)];
`endif

			(* shreg_extract = "no" *) reg [15:0] rx_sl, rq_sl;
			always @(posedge clk) begin
				if (rx_we_lo)
					rx_sl[7:0] <= x_a[gxl*32 + gxh*16 +: 8];
				if (rx_we_hi)
					rx_sl[15:8] <= x_a[gxl*32 + gxh*16 + 8 +: 8];
`ifdef SYNTH_KINTEX7
				if (rq_clr_h)
					rq_sl <= 16'd0;
				else if (rq_we_h)
					rq_sl <= res[gxh*16 +: 16];
`elsif SYNTH_KINTEX_ULTRASCALE
				if (rq_clr_h)
					rq_sl <= 16'd0;
				else if (rq_we_h)
					rq_sl <= res[gxh*16 +: 16];
`else
				if (rq_clr_h && en_post_xu6[2])
					rq_sl[7:0] <= 8'd0;
				else if (rq_we_h && en_post_xu6[3])
					rq_sl[7:0] <= res[gxh*16 +: 8];
				if (rq_clr_h && en_post_xu6[4])
					rq_sl[15:8] <= 8'd0;
				else if (rq_we_h && en_post_xu6[5])
					rq_sl[15:8] <= res[gxh*16 + 8 +: 8];
`endif
			end
			assign rx[gxl*32 + gxh*16 +: 16] = rx_sl;
			assign rq[gxl*32 + gxh*16 +: 16] = rq_sl;
		end
	end
	for (gxl = 0; gxl < 3; gxl = gxl + 1) begin : g_tps_sl
		localparam TPS_W = (gxl == 2) ? 8 : 16;
		wire tps_we_sl;
`ifdef SYNTH_KINTEX7
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_tpswe (.I0(g_tps_we), .O(tps_we_sl));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign tps_we_sl = g_tps_we;
`else
		assign tps_we_sl = g_tps_we && en_post_xu6[6 + gxl];
`endif

		reg [TPS_W-1:0] tps_sl;
`ifdef SYNTH_KINTEX7
		always @(posedge clk) begin
			if (tps_we_sl)
				tps_sl <= tps[gxl*16 +: TPS_W];
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		always @(posedge clk) begin
			if (tps_we_sl)
				tps_sl <= tps[gxl*16 +: TPS_W];
		end
`else
		if (TPS_W > 8) begin : g_tps_hi
			always @(posedge clk) begin
				if (tps_we_sl && en_post_xu6[9])
					tps_sl[7:0] <= tps[gxl*16 +: 8];
				if (tps_we_sl && en_post_xu6[10])
					tps_sl[TPS_W-1:8] <= tps[gxl*16 + 8 +: (TPS_W-8)];
			end
		end else begin : g_tps_lo
			always @(posedge clk) begin
				if (tps_we_sl)
					tps_sl <= tps[gxl*16 +: TPS_W];
			end
		end
`endif
		assign tps_r[gxl*16 +: TPS_W] = tps_sl;
	end
	for (gxl = 0; gxl < 3; gxl = gxl + 1) begin : g_dtr_sl
		localparam DTR_W = (gxl == 2) ? 3 : 16;
		wire dtr_we_sl, strl_we_sl;
`ifdef SYNTH_KINTEX7
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dtrwe  (.I0(g_stp1_we), .O(dtr_we_sl));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_strlwe (.I0(g_stp0_b),  .O(strl_we_sl));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign dtr_we_sl = g_stp1_we;
		assign strl_we_sl = g_stp0_b;
`else
		assign dtr_we_sl  = g_stp1_we && en_post_xu6[11 + gxl];
		assign strl_we_sl = g_stp0_b  && en_post_xu7[0 + gxl];
`endif

		reg [DTR_W-1:0] dtr_sl, strl_sl;
`ifdef SYNTH_KINTEX7
		always @(posedge clk) begin
			if (dtr_we_sl)
				dtr_sl <= dtr[gxl*16 +: DTR_W];
			if (strl_we_sl)
				strl_sl <= strl[gxl*16 +: DTR_W];
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		always @(posedge clk) begin
			if (dtr_we_sl)
				dtr_sl <= dtr[gxl*16 +: DTR_W];
			if (strl_we_sl)
				strl_sl <= strl[gxl*16 +: DTR_W];
		end
`else
		if (DTR_W > 8) begin : g_dtr_hi
			always @(posedge clk) begin
				if (dtr_we_sl  && en_post_xu6[14]) dtr_sl[7:0]        <= dtr[gxl*16 +: 8];
				if (dtr_we_sl  && en_post_xu6[15]) dtr_sl[DTR_W-1:8]  <= dtr[gxl*16 + 8 +: (DTR_W-8)];
				if (strl_we_sl && en_post_xu7[3])  strl_sl[7:0]       <= strl[gxl*16 +: 8];
				if (strl_we_sl && en_post_xu7[4])  strl_sl[DTR_W-1:8] <= strl[gxl*16 + 8 +: (DTR_W-8)];
			end
		end else begin : g_dtr_lo
			always @(posedge clk) begin
				if (dtr_we_sl)  dtr_sl  <= dtr[gxl*16 +: DTR_W];
				if (strl_we_sl) strl_sl <= strl[gxl*16 +: DTR_W];
			end
		end
`endif
		assign dtr_r[gxl*16 +: DTR_W] = dtr_sl;
		assign strl_r[gxl*16 +: DTR_W] = strl_sl;
	end
	for (gxl = 0; gxl < 3; gxl = gxl + 1) begin : g_xu_wide_sl
		localparam W39 = (gxl == 2) ? 7 : 16;
		localparam W40 = (gxl == 2) ? 8 : 16;
		localparam W41 = (gxl == 2) ? 9 : 16;
		localparam W36 = (gxl == 2) ? 4 : 16;
		wire ev0_we_s, ev_we_s, t1_we_s, tt_we_s, zq_we_s;
		wire cysh_we_s, cxsh_we_s, atn_we_s, cxn_we_s, cyn_we_s, zn_we_s;
		wire lva_we_s, nv_we_s, nw_we_s;
`ifdef SYNTH_KINTEX7
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ev0we  (.I0(g_ev0_we),  .O(ev0_we_s));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_evwe   (.I0(g_ev_we),   .O(ev_we_s));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_t1we   (.I0(g_t1_we),   .O(t1_we_s));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ttwe   (.I0(g_tt_we),   .O(tt_we_s));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_zqwe   (.I0(g_zq_we),   .O(zq_we_s));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cyshwe (.I0(g_stp0_a),  .O(cysh_we_s));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cxshwe (.I0(g_stp0_a),  .O(cxsh_we_s));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_atnwe  (.I0(g_stp0_b),  .O(atn_we_s));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cxnwe  (.I0(g_stp2_a),  .O(cxn_we_s));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cynwe  (.I0(g_stp2_a),  .O(cyn_we_s));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_znwe   (.I0(g_stp2_b),  .O(zn_we_s));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lvawe  (.I0(g_fin2_we), .O(lva_we_s));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nvwe   (.I0(g_fin3_we), .O(nv_we_s));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nwwe   (.I0(g_fin6_we), .O(nw_we_s));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign ev0_we_s = g_ev0_we;
		assign ev_we_s = g_ev_we;
		assign t1_we_s = g_t1_we;
		assign tt_we_s = g_tt_we;
		assign zq_we_s = g_zq_we;
		assign cysh_we_s = g_stp0_a;
		assign cxsh_we_s = g_stp0_a;
		assign atn_we_s = g_stp0_b;
		assign cxn_we_s = g_stp2_a;
		assign cyn_we_s = g_stp2_a;
		assign zn_we_s = g_stp2_b;
		assign lva_we_s = g_fin2_we;
		assign nv_we_s = g_fin3_we;
		assign nw_we_s = g_fin6_we;
`else
		assign ev0_we_s  = g_ev0_we  && en_post_xu7[5];
		assign ev_we_s   = g_ev_we   && en_post_xu7[6];
		assign t1_we_s   = g_t1_we   && en_post_xu7[7];
		assign tt_we_s   = g_tt_we   && en_post_xu7[8];
		assign zq_we_s   = g_zq_we   && en_post_xu7[9];
		assign cysh_we_s = g_stp0_a  && en_post_xu7[10];
		assign cxsh_we_s = g_stp0_a  && en_post_xu7[11];
		assign atn_we_s  = g_stp0_b  && en_post_xu7[12];
		assign cxn_we_s  = g_stp2_a  && en_post_xu7[13];
		assign cyn_we_s  = g_stp2_a  && en_post_xu7[14];
		assign zn_we_s   = g_stp2_b  && en_post_xu7[15];
		assign lva_we_s  = g_fin2_we && en_post_xu8[0];
		assign nv_we_s   = g_fin3_we && en_post_xu8[1];
		assign nw_we_s   = g_fin6_we && en_post_xu8[2];
`endif

		reg [W39-1:0] ev0_sl, ev_sl, zq_sl;
		reg [W40-1:0] t1_sl, tt_sl, atn_sl;
		reg [W36-1:0] cysh_sl, cxsh_sl, cxn_sl, cyn_sl;
		reg [W41-1:0] zn_sl, lva_sl, nv_sl, nw_sl;
`ifdef SYNTH_KINTEX7
		always @(posedge clk) begin
			if (ev0_we_s)  ev0_sl  <= ev0[gxl*16 +: W39];
			if (ev_we_s)   ev_sl   <= ev[gxl*16 +: W39];
			if (t1_we_s)   t1_sl   <= t1[gxl*16 +: W40];
			if (tt_we_s)   tt_sl   <= tt[gxl*16 +: W40];
			if (zq_we_s)   zq_sl   <= zq[gxl*16 +: W39];
			if (cysh_we_s) cysh_sl <= cysh[gxl*16 +: W36];
			if (cxsh_we_s) cxsh_sl <= cxsh[gxl*16 +: W36];
			if (atn_we_s)  atn_sl  <= atn[gxl*16 +: W40];
			if (cxn_we_s)  cxn_sl  <= cx_n[gxl*16 +: W36];
			if (cyn_we_s)  cyn_sl  <= cy_n[gxl*16 +: W36];
			if (zn_we_s)   zn_sl   <= z_n[gxl*16 +: W41];
			if (lva_we_s)  lva_sl  <= lva[gxl*16 +: W41];
			if (nv_we_s)   nv_sl   <= nv[gxl*16 +: W41];
			if (nw_we_s)   nw_sl   <= nw[gxl*16 +: W41];
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		always @(posedge clk) begin
			if (ev0_we_s)  ev0_sl  <= ev0[gxl*16 +: W39];
			if (ev_we_s)   ev_sl   <= ev[gxl*16 +: W39];
			if (t1_we_s)   t1_sl   <= t1[gxl*16 +: W40];
			if (tt_we_s)   tt_sl   <= tt[gxl*16 +: W40];
			if (zq_we_s)   zq_sl   <= zq[gxl*16 +: W39];
			if (cysh_we_s) cysh_sl <= cysh[gxl*16 +: W36];
			if (cxsh_we_s) cxsh_sl <= cxsh[gxl*16 +: W36];
			if (atn_we_s)  atn_sl  <= atn[gxl*16 +: W40];
			if (cxn_we_s)  cxn_sl  <= cx_n[gxl*16 +: W36];
			if (cyn_we_s)  cyn_sl  <= cy_n[gxl*16 +: W36];
			if (zn_we_s)   zn_sl   <= z_n[gxl*16 +: W41];
			if (lva_we_s)  lva_sl  <= lva[gxl*16 +: W41];
			if (nv_we_s)   nv_sl   <= nv[gxl*16 +: W41];
			if (nw_we_s)   nw_sl   <= nw[gxl*16 +: W41];
		end
`else
		if (W39 > 8) begin : g_w39_hi
			always @(posedge clk) begin
				if (ev0_we_s && en_post_xu8[3 + gxl*2])  ev0_sl[7:0]     <= ev0[gxl*16 +: 8];
				if (ev0_we_s && en_post_xu8[4 + gxl*2])  ev0_sl[W39-1:8] <= ev0[gxl*16 + 8 +: (W39-8)];
				if (ev_we_s  && en_post_xu8[9 + gxl*2])  ev_sl[7:0]      <= ev[gxl*16 +: 8];
				if (ev_we_s  && en_post_xu8[10 + gxl*2]) ev_sl[W39-1:8]  <= ev[gxl*16 + 8 +: (W39-8)];
				if (zq_we_s  && en_post_xu9[12 + gxl])   zq_sl[7:0]      <= zq[gxl*16 +: 8];
				if (zq_we_s  && en_post_xu10[6 + gxl])   zq_sl[W39-1:8]  <= zq[gxl*16 + 8 +: (W39-8)];
			end
		end else begin : g_w39_lo
			always @(posedge clk) begin
				if (ev0_we_s && en_post_xu8[4 + gxl*2])  ev0_sl <= ev0[gxl*16 +: W39];
				if (ev_we_s  && en_post_xu8[10 + gxl*2]) ev_sl  <= ev[gxl*16 +: W39];
				if (zq_we_s)                             zq_sl  <= zq[gxl*16 +: W39];
			end
		end
		if (W40 > 8) begin : g_w40_hi
			always @(posedge clk) begin
				if (t1_we_s  && en_post_xu9[0 + gxl*2])  t1_sl[7:0]      <= t1[gxl*16 +: 8];
				if (t1_we_s  && en_post_xu9[1 + gxl*2])  t1_sl[W40-1:8]  <= t1[gxl*16 + 8 +: (W40-8)];
				if (tt_we_s  && en_post_xu9[6 + gxl*2])  tt_sl[7:0]      <= tt[gxl*16 +: 8];
				if (tt_we_s  && en_post_xu9[7 + gxl*2])  tt_sl[W40-1:8]  <= tt[gxl*16 + 8 +: (W40-8)];
				if (atn_we_s && en_post_xu10[0 + gxl*2]) atn_sl[7:0]     <= atn[gxl*16 +: 8];
				if (atn_we_s && en_post_xu10[1 + gxl*2]) atn_sl[W40-1:8] <= atn[gxl*16 + 8 +: (W40-8)];
			end
		end else begin : g_w40_lo
			always @(posedge clk) begin
				if (t1_we_s)  t1_sl  <= t1[gxl*16 +: W40];
				if (tt_we_s)  tt_sl  <= tt[gxl*16 +: W40];
				if (atn_we_s) atn_sl <= atn[gxl*16 +: W40];
			end
		end
		if (W36 > 8) begin : g_w36_hi
			always @(posedge clk) begin
				if (cysh_we_s && en_post_xu10[9 + gxl])  cysh_sl[7:0]     <= cysh[gxl*16 +: 8];
				if (cysh_we_s && en_post_xu10[12 + gxl]) cysh_sl[W36-1:8] <= cysh[gxl*16 + 8 +: (W36-8)];
				if (cxsh_we_s && en_post_xu11[0 + gxl])  cxsh_sl[7:0]     <= cxsh[gxl*16 +: 8];
				if (cxsh_we_s && en_post_xu11[3 + gxl])  cxsh_sl[W36-1:8] <= cxsh[gxl*16 + 8 +: (W36-8)];
				if (cxn_we_s  && en_post_xu11[6 + gxl])  cxn_sl[7:0]      <= cx_n[gxl*16 +: 8];
				if (cxn_we_s  && en_post_xu11[9 + gxl])  cxn_sl[W36-1:8]  <= cx_n[gxl*16 + 8 +: (W36-8)];
				if (cyn_we_s  && en_post_xu11[12 + gxl]) cyn_sl[7:0]      <= cy_n[gxl*16 +: 8];
				if (cyn_we_s  && en_post_xu12[0 + gxl])  cyn_sl[W36-1:8]  <= cy_n[gxl*16 + 8 +: (W36-8)];
			end
		end else begin : g_w36_lo
			always @(posedge clk) begin
				if (cysh_we_s) cysh_sl <= cysh[gxl*16 +: W36];
				if (cxsh_we_s) cxsh_sl <= cxsh[gxl*16 +: W36];
				if (cxn_we_s)  cxn_sl  <= cx_n[gxl*16 +: W36];
				if (cyn_we_s)  cyn_sl  <= cy_n[gxl*16 +: W36];
			end
		end
		if (W41 > 9) begin : g_w41_hi
			always @(posedge clk) begin
				if (zn_we_s  && en_post_xu12[3 + gxl])  zn_sl[7:0]      <= z_n[gxl*16 +: 8];
				if (zn_we_s  && en_post_xu12[6 + gxl])  zn_sl[W41-1:8]  <= z_n[gxl*16 + 8 +: (W41-8)];
				if (lva_we_s && en_post_xu12[9 + gxl])  lva_sl[7:0]     <= lva[gxl*16 +: 8];
				if (lva_we_s && en_post_xu12[12 + gxl]) lva_sl[W41-1:8] <= lva[gxl*16 + 8 +: (W41-8)];
				if (nv_we_s  && en_post_xu13[0 + gxl])  nv_sl[7:0]      <= nv[gxl*16 +: 8];
				if (nv_we_s  && en_post_xu13[3 + gxl])  nv_sl[W41-1:8]  <= nv[gxl*16 + 8 +: (W41-8)];
				if (nw_we_s  && en_post_xu13[6 + gxl])  nw_sl[7:0]      <= nw[gxl*16 +: 8];
				if (nw_we_s  && en_post_xu13[9 + gxl])  nw_sl[W41-1:8]  <= nw[gxl*16 + 8 +: (W41-8)];
			end
		end else begin : g_w41_lo
			always @(posedge clk) begin
				if (zn_we_s)  zn_sl  <= z_n[gxl*16 +: W41];
				if (lva_we_s) lva_sl <= lva[gxl*16 +: W41];
				if (nv_we_s)  nv_sl  <= nv[gxl*16 +: W41];
				if (nw_we_s)  nw_sl  <= nw[gxl*16 +: W41];
			end
		end
`endif
		assign ev0_r[gxl*16 +: W39]  = ev0_sl;
		assign ev_r[gxl*16 +: W39]   = ev_sl;
		assign t1_r[gxl*16 +: W40]   = t1_sl;
		assign tt_r[gxl*16 +: W40]   = tt_sl;
		assign zq_r[gxl*16 +: W39]   = zq_sl;
		assign cysh_r[gxl*16 +: W36] = cysh_sl;
		assign cxsh_r[gxl*16 +: W36] = cxsh_sl;
		assign atn_r[gxl*16 +: W40]  = atn_sl;
		assign cx_n_r[gxl*16 +: W36] = cxn_sl;
		assign cy_n_r[gxl*16 +: W36] = cyn_sl;
		assign z_n_r[gxl*16 +: W41]  = zn_sl;
		assign lva_r[gxl*16 +: W41]  = lva_sl;
		assign nv_r[gxl*16 +: W41]   = nv_sl;
		assign nw_r[gxl*16 +: W41]   = nw_sl;
	end
	for (gxl = 0; gxl < 2; gxl = gxl + 1) begin : g_xu_nr_sl
		localparam W24 = (gxl == 1) ? 8 : 16;
		wire nrmp1_we_s, nrr_we_s;
`ifdef SYNTH_KINTEX7
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nmpwe (.I0((st_g == FIN) && (sub_st_fin_c == 4'd7)), .O(nrmp1_we_s));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nrrwe (.I0((st_g == FIN) && (sub_st_fin_c == 4'd8)), .O(nrr_we_s));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign nrmp1_we_s = (st_g == FIN) && (sub_st_fin_b == 4'd7);
		assign nrr_we_s = (st_g == FIN) && (sub_st_fin_b == 4'd8);
`else
		assign nrmp1_we_s = (st_g == FIN) && (sub_st_fin_b == 4'd7) && en_post_xu13[12 + gxl];
		assign nrr_we_s   = (st_g == FIN) && (sub_st_fin_b == 4'd8) && en_post_xu13[14 + gxl];
`endif

		reg [W24-1:0] nrmp1_sl;
		reg [15:0] nrr_sl;
`ifdef SYNTH_KINTEX7
		always @(posedge clk) begin
			if (nrmp1_we_s) nrmp1_sl <= nr_mp1_d[gxl*16 +: W24];
			if (nrr_we_s)   nrr_sl   <= nr[gxl*16 +: 16];
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		always @(posedge clk) begin
			if (nrmp1_we_s) nrmp1_sl <= nr_mp1_d[gxl*16 +: W24];
			if (nrr_we_s)   nrr_sl   <= nr[gxl*16 +: 16];
		end
`else
		if (W24 > 8) begin : g_nrmp1_hi
			always @(posedge clk) begin
				if (nrmp1_we_s && en_post_xu14[0]) nrmp1_sl[7:0]     <= nr_mp1_d[gxl*16 +: 8];
				if (nrmp1_we_s && en_post_xu14[1]) nrmp1_sl[W24-1:8] <= nr_mp1_d[gxl*16 + 8 +: (W24-8)];
			end
		end else begin : g_nrmp1_lo
			always @(posedge clk) begin
				if (nrmp1_we_s) nrmp1_sl <= nr_mp1_d[gxl*16 +: W24];
			end
		end
		always @(posedge clk) begin
			if (nrr_we_s && en_post_xu14[2 + gxl*2]) nrr_sl[7:0]  <= nr[gxl*16 +: 8];
			if (nrr_we_s && en_post_xu14[3 + gxl*2]) nrr_sl[15:8] <= nr[gxl*16 + 8 +: 8];
		end
`endif
		assign nr_mp1_r[gxl*16 +: W24] = nrmp1_sl;
		assign nr_r[gxl*16 +: 16]      = nrr_sl;
	end
	endgenerate

	wire lx_we_lo, lx_we_hi, lm_we_lo, lm_we_hi;
	wire lm_we_lo0, lm_we_lo1, lm_we_lo2, lm_we_lo3, lm_we_lo4;
	wire [3:0] lm_we_lo_tp, lm_we_hi_tp;
	wire lm_we_hi0, lm_we_hi1, lm_we_hi2, lm_we_hi3, lm_we_hi4;
	wire sh1_we_a, sh1_we_a0, sh1_we_a1, sh1_we_a2, sh1_we_a3, sh1_we_a4, sh1_we_b, sh1_we_eamt, sh1_we_ersh, sh1_we_trsh1, sh1_we_trsh2, sh1_we_tsh_lo, sh1_we_tsh_hi;
	wire load_commit_raw = (st_g == LOAD) && (sub_st_load >= 4'd12);
	wire load_commit_a, load_commit_b;
	wire load_commit_res;
	wire cordic_load_commit, y_we_load, fr_we_load_lo, fr_we_load_hi;
	wire root_we_load_we, root_we_load_lo, root_we_load_hi, rem_we_load, n_we_load_lo, n_we_load_hi;
	wire load_end_lo, load_end_hi, res_we_0, res_we_1, res_we_2, res_we_3;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ldca     (.I0(load_commit_raw), .O(load_commit_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ldcb     (.I0(load_commit_raw), .O(load_commit_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lxwelo   (.I0((st_g == LOAD) && (sub_st_load_b == 4'd1)), .O(lx_we_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lxwehi   (.I0((st_g == LOAD) && (sub_st_load_b == 4'd1)), .O(lx_we_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwelo   (.I0((st_g == LOAD) && (sub_st_load_b == 4'd1)), .O(lm_we_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwehi   (.I0((st_g == LOAD) && (sub_st_load_b == 4'd1)), .O(lm_we_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sh1wea   (.I0((st_g == LOAD) && (sub_st_load_b == 4'd2)), .O(sh1_we_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sh1web   (.I0((st_g == LOAD) && (sub_st_load_b == 4'd2)), .O(sh1_we_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sh1wee   (.I0((st_g == LOAD) && (sub_st_load_b == 4'd2)), .O(sh1_we_eamt));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sh1wer   (.I0((st_g == LOAD) && (sub_st_load_b == 4'd2)), .O(sh1_we_ersh));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sh1wt1   (.I0((st_g == LOAD) && (sub_st_load_b == 4'd2)), .O(sh1_we_trsh1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sh1wt2   (.I0((st_g == LOAD) && (sub_st_load_b == 4'd2)), .O(sh1_we_trsh2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sh1wtl   (.I0((st_g == LOAD) && (sub_st_load_b == 4'd2)), .O(sh1_we_tsh_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sh1wth   (.I0((st_g == LOAD) && (sub_st_load_b == 4'd2)), .O(sh1_we_tsh_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ldcmr    (.I0(load_commit_a), .O(load_commit_res));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cldcm    (.I0(load_commit_a), .O(cordic_load_commit));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_yweld    (.I0(load_commit_a), .O(y_we_load));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_frwll    (.I0(load_commit_a), .O(fr_we_load_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_frwlh    (.I0(load_commit_a), .O(fr_we_load_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rtwlw    (.I0(load_commit_b), .O(root_we_load_we));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rtwll    (.I0(load_commit_b), .O(root_we_load_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rtwlh    (.I0(load_commit_b), .O(root_we_load_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rmwld    (.I0(load_commit_b), .O(rem_we_load));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nwll     (.I0(load_commit_b), .O(n_we_load_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nwlh     (.I0(load_commit_b), .O(n_we_load_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ldelo    (.I0(load_commit_res), .O(load_end_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ldehi    (.I0(load_commit_res), .O(load_end_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_reswe0   (.I0((load_end_lo && !load_go_step_r) || (((st_g == FIN) && (sub_st_fin_c >= 4'd9)) && !sres)), .O(res_we_0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_reswe1   (.I0((load_end_lo && !load_go_step_r) || (((st_g == FIN) && (sub_st_fin_c >= 4'd9)) && !sres)), .O(res_we_1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_reswe2   (.I0((load_end_hi && !load_go_step_r) || (((st_g == FIN) && (sub_st_fin_c >= 4'd9)) && !sres)), .O(res_we_2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_reswe3   (.I0((load_end_hi && !load_go_step_r) || (((st_g == FIN) && (sub_st_fin_c >= 4'd9)) && !sres)), .O(res_we_3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwelo0  (.I0((st_g == LOAD) && (sub_st_load_c == 4'd1)), .O(lm_we_lo0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwelo1  (.I0((st_g == LOAD) && (sub_st_load_c == 4'd1)), .O(lm_we_lo1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwelo2  (.I0((st_g == LOAD) && (sub_st_load_c == 4'd1)), .O(lm_we_lo2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwelo3  (.I0((st_g == LOAD) && (sub_st_load_c == 4'd1)), .O(lm_we_lo3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwelo4  (.I0((st_g == LOAD) && (sub_st_load_c == 4'd1)), .O(lm_we_lo4));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwehi0  (.I0((st_g == LOAD) && (sub_st_load_c == 4'd1)), .O(lm_we_hi0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwehi1  (.I0((st_g == LOAD) && (sub_st_load_c == 4'd1)), .O(lm_we_hi1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwehi2  (.I0((st_g == LOAD) && (sub_st_load_c == 4'd1)), .O(lm_we_hi2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwehi3  (.I0((st_g == LOAD) && (sub_st_load_c == 4'd1)), .O(lm_we_hi3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwehi4  (.I0((st_g == LOAD) && (sub_st_load_c == 4'd1)), .O(lm_we_hi4));
	genvar gltp;
	for (gltp = 0; gltp < 4; gltp = gltp + 1) begin : g_lmtp
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwlotp (.I0((st_g == LOAD) && (sub_st_load_b == 4'd1)), .O(lm_we_lo_tp[gltp]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwhitp (.I0((st_g == LOAD) && (sub_st_load_b == 4'd1)), .O(lm_we_hi_tp[gltp]));
	end
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sh1wea0  (.I0((st_g == LOAD) && (sub_st_load_b == 4'd2)), .O(sh1_we_a0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sh1wea1  (.I0((st_g == LOAD) && (sub_st_load_b == 4'd2)), .O(sh1_we_a1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sh1wea2  (.I0((st_g == LOAD) && (sub_st_load_b == 4'd2)), .O(sh1_we_a2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sh1wea3  (.I0((st_g == LOAD) && (sub_st_load_b == 4'd2)), .O(sh1_we_a3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sh1wea4  (.I0((st_g == LOAD) && (sub_st_load_b == 4'd2)), .O(sh1_we_a4));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign load_commit_a = load_commit_raw;
	assign load_commit_b = load_commit_raw;
	assign lx_we_lo = (st_g == LOAD) && (sub_st_load_b == 4'd1);
	assign lx_we_hi = (st_g == LOAD) && (sub_st_load_b == 4'd1);
	assign lm_we_lo = (st_g == LOAD) && (sub_st_load_b == 4'd1);
	assign lm_we_hi = (st_g == LOAD) && (sub_st_load_b == 4'd1);
	assign sh1_we_a = (st_g == LOAD) && (sub_st_load_b == 4'd2);
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwelo0  (.I0((st_g == LOAD) && (sub_st_load_c == 4'd1)), .O(lm_we_lo0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwelo1  (.I0((st_g == LOAD) && (sub_st_load_c == 4'd1)), .O(lm_we_lo1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwelo2  (.I0((st_g == LOAD) && (sub_st_load_c == 4'd1)), .O(lm_we_lo2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwelo3  (.I0((st_g == LOAD) && (sub_st_load_c == 4'd1)), .O(lm_we_lo3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwelo4  (.I0((st_g == LOAD) && (sub_st_load_c == 4'd1)), .O(lm_we_lo4));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwehi0  (.I0((st_g == LOAD) && (sub_st_load_c == 4'd1)), .O(lm_we_hi0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwehi1  (.I0((st_g == LOAD) && (sub_st_load_c == 4'd1)), .O(lm_we_hi1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwehi2  (.I0((st_g == LOAD) && (sub_st_load_c == 4'd1)), .O(lm_we_hi2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwehi3  (.I0((st_g == LOAD) && (sub_st_load_c == 4'd1)), .O(lm_we_hi3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwehi4  (.I0((st_g == LOAD) && (sub_st_load_c == 4'd1)), .O(lm_we_hi4));
	genvar gltp;
	for (gltp = 0; gltp < 4; gltp = gltp + 1) begin : g_lmtp
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwlotp (.I0((st_g == LOAD) && (sub_st_load_b == 4'd1)), .O(lm_we_lo_tp[gltp]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lmwhitp (.I0((st_g == LOAD) && (sub_st_load_b == 4'd1)), .O(lm_we_hi_tp[gltp]));
	end
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sh1wea0  (.I0((st_g == LOAD) && (sub_st_load_b == 4'd2)), .O(sh1_we_a0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sh1wea1  (.I0((st_g == LOAD) && (sub_st_load_b == 4'd2)), .O(sh1_we_a1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sh1wea2  (.I0((st_g == LOAD) && (sub_st_load_b == 4'd2)), .O(sh1_we_a2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sh1wea3  (.I0((st_g == LOAD) && (sub_st_load_b == 4'd2)), .O(sh1_we_a3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sh1wea4  (.I0((st_g == LOAD) && (sub_st_load_b == 4'd2)), .O(sh1_we_a4));
	assign sh1_we_b = (st_g == LOAD) && (sub_st_load_b == 4'd2);
	assign sh1_we_eamt = (st_g == LOAD) && (sub_st_load_b == 4'd2);
	assign sh1_we_ersh = (st_g == LOAD) && (sub_st_load_b == 4'd2);
	assign sh1_we_trsh1 = (st_g == LOAD) && (sub_st_load_b == 4'd2);
	assign sh1_we_trsh2 = (st_g == LOAD) && (sub_st_load_b == 4'd2);
	assign sh1_we_tsh_lo = (st_g == LOAD) && (sub_st_load_b == 4'd2);
	assign sh1_we_tsh_hi = (st_g == LOAD) && (sub_st_load_b == 4'd2);
	assign load_commit_res = load_commit_a;
	assign cordic_load_commit = load_commit_a;
	assign y_we_load = load_commit_a;
	assign fr_we_load_lo = load_commit_a;
	assign fr_we_load_hi = load_commit_a;
	assign root_we_load_we = load_commit_b;
	assign root_we_load_lo = load_commit_b;
	assign root_we_load_hi = load_commit_b;
	assign rem_we_load = load_commit_b;
	assign n_we_load_lo = load_commit_b;
	assign n_we_load_hi = load_commit_b;
	assign load_end_lo = load_commit_res;
	assign load_end_hi = load_commit_res;
	assign res_we_0 = (load_end_lo && !load_go_step_r) || (((st_g == FIN) && (sub_st_fin_b >= 4'd9)) && !sres);
	assign res_we_1 = (load_end_lo && !load_go_step_r) || (((st_g == FIN) && (sub_st_fin_b >= 4'd9)) && !sres);
	assign res_we_2 = (load_end_hi && !load_go_step_r) || (((st_g == FIN) && (sub_st_fin_b >= 4'd9)) && !sres);
	assign res_we_3 = (load_end_hi && !load_go_step_r) || (((st_g == FIN) && (sub_st_fin_b >= 4'd9)) && !sres);
`else
	assign load_commit_a       = load_commit_raw && en_post_xu14[6];
	assign load_commit_b       = load_commit_raw && en_post_xu14[7];
	assign lx_we_lo    = (st_g == LOAD) && (sub_st_load_b == 4'd1) && en_post_xu14[8];
	assign lx_we_hi    = (st_g == LOAD) && (sub_st_load_b == 4'd1) && en_post_xu14[9];
	assign lm_we_lo    = (st_g == LOAD) && (sub_st_load_b == 4'd1) && en_post_xu14[10];
	assign lm_we_lo0   = (st_g == LOAD) && (sub_st_load_b == 4'd1) && en_post_xu29[8];
	assign lm_we_lo1   = (st_g == LOAD) && (sub_st_load_b == 4'd1) && en_post_xu29[9];
	assign lm_we_lo2   = (st_g == LOAD) && (sub_st_load_b == 4'd1) && en_post_xu29[10];
	assign lm_we_lo3   = (st_g == LOAD) && (sub_st_load_b == 4'd1) && en_post_xu29[11];
	assign lm_we_lo4   = (st_g == LOAD) && (sub_st_load_b == 4'd1) && en_post_xu29[12];
	assign lm_we_hi    = (st_g == LOAD) && (sub_st_load_b == 4'd1) && en_post_xu14[11];
	assign lm_we_hi0   = (st_g == LOAD) && (sub_st_load_b == 4'd1) && en_post_xu29[13];
	assign lm_we_hi1   = (st_g == LOAD) && (sub_st_load_b == 4'd1) && en_post_xu29[14];
	assign lm_we_hi2   = (st_g == LOAD) && (sub_st_load_b == 4'd1) && en_post_xu29[15];
	assign lm_we_hi3   = (st_g == LOAD) && (sub_st_load_b == 4'd1) && en_post_xu30[8];
	assign lm_we_hi4   = (st_g == LOAD) && (sub_st_load_b == 4'd1) && en_post_xu30[9];
	assign sh1_we_a    = (st_g == LOAD) && (sub_st_load_b == 4'd2) && en_post_xu14[12];
	assign sh1_we_a0   = (st_g == LOAD) && (sub_st_load_b == 4'd2) && en_post_xu30[10];
	assign sh1_we_a1   = (st_g == LOAD) && (sub_st_load_b == 4'd2) && en_post_xu30[11];
	assign sh1_we_a2   = (st_g == LOAD) && (sub_st_load_b == 4'd2) && en_post_xu30[12];
	assign sh1_we_a3   = (st_g == LOAD) && (sub_st_load_b == 4'd2) && en_post_xu30[13];
	assign sh1_we_a4   = (st_g == LOAD) && (sub_st_load_b == 4'd2) && en_post_xu30[14];
	assign sh1_we_b    = (st_g == LOAD) && (sub_st_load_b == 4'd2) && en_post_xu14[13];
	assign sh1_we_eamt = (st_g == LOAD) && (sub_st_load_b == 4'd2) && en_post_xu14[14];
	assign sh1_we_ersh = (st_g == LOAD) && (sub_st_load_b == 4'd2) && en_post_xu14[15];
	assign sh1_we_trsh1= (st_g == LOAD) && (sub_st_load_b == 4'd2) && en_post_xu15[0];
	assign sh1_we_trsh2= (st_g == LOAD) && (sub_st_load_b == 4'd2) && en_post_xu15[1];
	assign sh1_we_tsh_lo = (st_g == LOAD) && (sub_st_load_b == 4'd2) && en_post_xu15[2];
	assign sh1_we_tsh_hi = (st_g == LOAD) && (sub_st_load_b == 4'd2) && en_post_xu15[3];
	assign load_commit_res     = load_commit_a && en_post_xu15[4];
	assign cordic_load_commit  = load_commit_a && en_post_xu15[5];
	assign y_we_load           = load_commit_a && en_post_xu15[6];
	assign fr_we_load_lo       = load_commit_a && en_post_xu15[7];
	assign fr_we_load_hi       = load_commit_a && en_post_xu15[8];
	assign root_we_load_we     = load_commit_b && en_post_xu15[9];
	assign root_we_load_lo     = load_commit_b && en_post_xu15[10];
	assign root_we_load_hi     = load_commit_b && en_post_xu15[11];
	assign rem_we_load         = load_commit_b && en_post_xu15[12];
	assign n_we_load_lo        = load_commit_b && en_post_xu15[13];
	assign n_we_load_hi        = load_commit_b && en_post_xu15[14];
	assign load_end_lo = load_commit_res && en_post_xu15[15];
	assign load_end_hi = load_commit_res && en_post_xu16[0];
	wire   load_end_0  = load_end_lo;
	wire   load_end_1  = load_commit_res && en_post_xu35[12];
	wire   load_end_2  = load_commit_res && en_post_xu35[13];
	wire   load_end_3  = load_end_hi;
	wire   load_end_4  = load_commit_res && en_post_xu35[14];
	wire   load_end_5  = load_commit_res && en_post_xu35[15];
	wire   load_end_we = load_commit_res && en_post_xu36[0];
	assign res_we_0    = ((load_end_we && !load_go_step_r) || (((st_g == FIN) && (sub_st_fin_b >= 4'd9)) && !sres)) && en_post_xu16[1];
	assign res_we_1    = ((load_end_we && !load_go_step_r) || (((st_g == FIN) && (sub_st_fin_b >= 4'd9)) && !sres)) && en_post_xu16[2];
	assign res_we_2    = ((load_end_we && !load_go_step_r) || (((st_g == FIN) && (sub_st_fin_b >= 4'd9)) && !sres)) && en_post_xu16[3];
	assign res_we_3    = ((load_end_we && !load_go_step_r) || (((st_g == FIN) && (sub_st_fin_b >= 4'd9)) && !sres)) && en_post_xu16[4];
`endif

	wire step_end_b0, step_end_b1, step_end_b2, step_end_b3, step_end_b4, step_end_b5, step_end_b6;
	wire step_last_b0, step_last_b1, step_last_b2, step_load_clr, ce_nexp_r;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb0  (.I0((st_d_step == STEP) && (sub_st_step >= 4'd7)), .O(step_end_b0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb1  (.I0((st_d_step == STEP) && (sub_st_step >= 4'd7)), .O(step_end_b1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb2  (.I0((st_d_step == STEP) && (sub_st_step >= 4'd7)), .O(step_end_b2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb3  (.I0((st_d_step == STEP) && (sub_st_step >= 4'd7)), .O(step_end_b3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb4  (.I0((st_d_step == STEP) && (sub_st_step >= 4'd7)), .O(step_end_b4));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb5  (.I0((st_d_step == STEP) && (sub_st_step >= 4'd7)), .O(step_end_b5));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb6  (.I0((st_d_step == STEP) && (sub_st_step >= 4'd7)), .O(step_end_b6));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slb0  (.I0(step_is_last_r), .O(step_last_b0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slb1  (.I0(step_is_last_r), .O(step_last_b1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slb2  (.I0(step_is_last_r), .O(step_last_b2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slclr (.I0(load_commit_b), .O(step_load_clr));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cenxp (.I0((st_g == FIN) && (sub_st_fin_b == 4'd6)), .O(ce_nexp_r));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign step_end_b0 = (st_g == STEP) && (sub_st_step >= 4'd7);
	assign step_end_b1 = (st_g == STEP) && (sub_st_step >= 4'd7);
	assign step_end_b2 = (st_g == STEP) && (sub_st_step >= 4'd7);
	assign step_end_b3 = (st_g == STEP) && (sub_st_step >= 4'd7);
	assign step_end_b4 = (st_g == STEP) && (sub_st_step >= 4'd7);
	assign step_end_b5 = (st_g == STEP) && (sub_st_step >= 4'd7);
	assign step_end_b6 = (st_g == STEP) && (sub_st_step >= 4'd7);
	assign step_last_b0 = step_is_last_r;
	assign step_last_b1 = step_is_last_r;
	assign step_last_b2 = step_is_last_r;
	assign step_load_clr = load_commit_b;
	assign ce_nexp_r = (st_g == FIN) && (sub_st_fin_b == 4'd6);
`else
	assign step_end_b0   = (st_g == STEP) && (sub_st_step >= 4'd7) && en_post_xu16[5];
	assign step_end_b1   = (st_g == STEP) && (sub_st_step >= 4'd7) && en_post_xu16[6];
	assign step_end_b2   = (st_g == STEP) && (sub_st_step >= 4'd7) && en_post_xu16[7];
	assign step_end_b3   = (st_g == STEP) && (sub_st_step >= 4'd7) && en_post_xu16[8];
	assign step_end_b4   = (st_g == STEP) && (sub_st_step >= 4'd7) && en_post_xu16[5];
	assign step_end_b5   = (st_g == STEP) && (sub_st_step >= 4'd7) && en_post_xu16[6];
	assign step_end_b6   = (st_g == STEP) && (sub_st_step >= 4'd7) && en_post_xu16[7];
	assign step_last_b0  = step_is_last_r && en_post_xu16[9];
	assign step_last_b1  = step_is_last_r && en_post_xu16[10];
	assign step_last_b2  = step_is_last_r && en_post_xu16[11];
	assign step_load_clr = load_commit_b  && en_post_xu16[12];
	assign ce_nexp_r     = (st_g == FIN) && (sub_st_fin_b == 4'd6) && en_post_xu16[13];
`endif

	reg step_is_last_r;
	wire step_end   = step_end_b0;
	wire step_last  = step_end_b0 && step_last_b0;
	wire step_last_ctl = step_end_b1 && step_last_b1;
	wire step_last_ctl_a, step_last_ctl_b;
	wire xu_step_fin_raw = (st_d_step == STEP) && (sub_st_step_b >= 4'd7) && step_last_ctl_b && !(rop_is_rsq_r && !ph_step);
	wire xu_step_fin_0, xu_step_fin_1, xu_step_fin_2;
	wire xu_load_go_raw = (st_d_st2 == LOAD) && (sub_st_load_c >= 4'd12);
	wire xu_load_go_0, xu_load_go_1, xu_load_go_2, xu_load_go_ex;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slctla (.I0(step_last_ctl), .O(step_last_ctl_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slctlb (.I0(step_last_ctl), .O(step_last_ctl_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xsfin0 (.I0(xu_step_fin_raw), .O(xu_step_fin_0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xsfin1 (.I0(xu_step_fin_raw), .O(xu_step_fin_1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xsfin2 (.I0(xu_step_fin_raw), .O(xu_step_fin_2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xldgo0 (.I0(xu_load_go_raw), .O(xu_load_go_0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xldgo1 (.I0(xu_load_go_raw), .O(xu_load_go_1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xldgo2 (.I0(xu_load_go_raw), .O(xu_load_go_2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xldex  (.I0((st_d_step2 == LOAD) && (sub_st_load_b >= 4'd12)), .O(xu_load_go_ex));
`else
	assign step_last_ctl_a = step_last_ctl;
	assign step_last_ctl_b = step_last_ctl;
	assign xu_step_fin_0 = xu_step_fin_raw;
	assign xu_step_fin_1 = xu_step_fin_raw;
	assign xu_step_fin_2 = xu_step_fin_raw;
	assign xu_load_go_0 = xu_load_go_raw;
	assign xu_load_go_1 = xu_load_go_raw;
	assign xu_load_go_2 = xu_load_go_raw;
	assign xu_load_go_ex = (st_d_step2 == LOAD) && (sub_st_load_b >= 4'd12);
`endif
	wire step_last_tab = step_end_b6 && step_last_b2;
	wire fr_q4_ce;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_frq4ce (.I0((st_d_step == STEP) && (sub_st_step == 4'd4)), .O(fr_q4_ce));
`else
	assign fr_q4_ce = (st_d_step == STEP) && (sub_st_step == 4'd4);
`endif
	wire unused_nsteps_m1 = &{1'b0, nsteps_m1};
	wire fin_end    = (st_g == FIN)  && (sub_st_fin >= 4'd8);
	wire load_end   = load_end_lo;

	always @(posedge clk or posedge rst_p) begin
		if (rst_p)
			nexp_r <= 12'd0;
		else if (ce_nexp_r)
			nexp_r <= nexp;
	end
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			step_tab_atan <= 6'd0;
		end else if (step_load_clr) begin
			step_tab_atan <= 6'd0;
		end else if (step_end_b1) begin
			step_tab_atan <= step_last_b1 ? 6'd0 : step1_b;
		end
	end
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			step_tab_expk <= 6'd0;
			step_fbit_lo  <= 6'd0;
			step_fbit_hi  <= 6'd0;
		end else if (step_load_clr) begin
			step_tab_expk <= 6'd0;
			step_fbit_lo  <= 6'd0;
			step_fbit_hi  <= 6'd0;
		end else if (step_end_b2) begin
			step_tab_expk <= step_last_b2 ? 6'd0 : step1_b;
			step_fbit_lo  <= step_last_b2 ? 6'd0 : step1_b;
			step_fbit_hi  <= step_last_b2 ? 6'd0 : step1_b;
		end
	end

	always @(posedge clk) begin
		if (lx_we_lo) lx[15:0]   <= lx_raw[15:0];
		if (lx_we_hi) lx[31:16]  <= lx_raw[31:16];
		if (lm_we_lo0) lm_r[15:0] <= lx_raw[15:0];
		if (lm_we_lo1) lm_r_lmm[15:0] <= lx_raw[15:0];
		if (lm_we_lo2) lm_r_ev0[15:0] <= lx_raw[15:0];
		if (lm_we_lo3) lm_r_dtr[15:0] <= lx_raw[15:0];
		if (lm_we_lo4) lm_r_y[15:0]   <= lx_raw[15:0];
`ifdef SYNTH_KINTEX7
		if (lm_we_lo_tp[0]) lm_r_tp0[15:0] <= lx_raw[15:0];
		if (lm_we_lo_tp[1]) lm_r_tp1[15:0] <= lx_raw[15:0];
		if (lm_we_lo_tp[2]) lm_r_tp2[15:0] <= lx_raw[15:0];
		if (lm_we_lo_tp[3]) lm_r_tp3[15:0] <= lx_raw[15:0];
`elsif SYNTH_KINTEX_ULTRASCALE
		if (lm_we_lo) begin
			lm_r_tp0[15:0] <= lx_raw[15:0]; lm_r_tp1[15:0] <= lx_raw[15:0];
			lm_r_tp2[15:0] <= lx_raw[15:0]; lm_r_tp3[15:0] <= lx_raw[15:0];
		end
`else
		if (st_g == LOAD && sub_st_load_b == 4'd1 && en_post_xu29[0]) lm_r_tp0[15:0] <= lx_raw[15:0];
		if (st_g == LOAD && sub_st_load_b == 4'd1 && en_post_xu29[1]) lm_r_tp1[15:0] <= lx_raw[15:0];
		if (st_g == LOAD && sub_st_load_b == 4'd1 && en_post_xu29[2]) lm_r_tp2[15:0] <= lx_raw[15:0];
		if (st_g == LOAD && sub_st_load_b == 4'd1 && en_post_xu29[3]) lm_r_tp3[15:0] <= lx_raw[15:0];
`endif
		if (lm_we_hi0) lm_r[23:16] <= {1'b1, lx_raw[22:16]};
		if (lm_we_hi1) lm_r_lmm[23:16] <= {1'b1, lx_raw[22:16]};
		if (lm_we_hi2) lm_r_ev0[23:16] <= {1'b1, lx_raw[22:16]};
		if (lm_we_hi3) lm_r_dtr[23:16] <= {1'b1, lx_raw[22:16]};
		if (lm_we_hi4) lm_r_y[23:16]   <= {1'b1, lx_raw[22:16]};
`ifdef SYNTH_KINTEX7
		if (lm_we_hi_tp[0]) lm_r_tp0[23:16] <= {1'b1, lx_raw[22:16]};
		if (lm_we_hi_tp[1]) lm_r_tp1[23:16] <= {1'b1, lx_raw[22:16]};
		if (lm_we_hi_tp[2]) lm_r_tp2[23:16] <= {1'b1, lx_raw[22:16]};
		if (lm_we_hi_tp[3]) lm_r_tp3[23:16] <= {1'b1, lx_raw[22:16]};
`elsif SYNTH_KINTEX_ULTRASCALE
		if (lm_we_hi) begin
			lm_r_tp0[23:16] <= {1'b1, lx_raw[22:16]}; lm_r_tp1[23:16] <= {1'b1, lx_raw[22:16]};
			lm_r_tp2[23:16] <= {1'b1, lx_raw[22:16]}; lm_r_tp3[23:16] <= {1'b1, lx_raw[22:16]};
		end
`else
		if (st_g == LOAD && sub_st_load_b == 4'd1 && en_post_xu29[4]) lm_r_tp0[23:16] <= {1'b1, lx_raw[22:16]};
		if (st_g == LOAD && sub_st_load_b == 4'd1 && en_post_xu29[5]) lm_r_tp1[23:16] <= {1'b1, lx_raw[22:16]};
		if (st_g == LOAD && sub_st_load_b == 4'd1 && en_post_xu29[6]) lm_r_tp2[23:16] <= {1'b1, lx_raw[22:16]};
		if (st_g == LOAD && sub_st_load_b == 4'd1 && en_post_xu29[7]) lm_r_tp3[23:16] <= {1'b1, lx_raw[22:16]};
`endif
		if (sh1_we_a0) begin
			hee_r  <= hee;
		end
		if (sh1_we_a1) begin
			lnan_r <= lnan; lnan_r_hi0 <= lnan; lnan_r_lo0 <= lnan; lnan_r_lo1 <= lnan;
			linf_r <= linf;
			lnan_r_b1h <= lnan; lnan_r_b1l <= lnan; lnan_r_b0h <= lnan; lnan_r_b0l <= lnan; lnan_r_go <= lnan;
			linf_r_b1h <= linf; linf_r_b1l <= linf; linf_r_b0h <= linf; linf_r_b0l <= linf; linf_r_go <= linf;
		end
		if (sh1_we_a2) begin
			lzero_r <= lzero; lzero_r_hi0 <= lzero; lzero_r_lo0 <= lzero; lzero_r_lo1 <= lzero;
			lzero_r_b1h <= lzero; lzero_r_b1l <= lzero; lzero_r_b0h <= lzero; lzero_r_b0l <= lzero; lzero_r_go <= lzero;
			ls_res_b1h <= lx[31]; ls_res_b1l <= lx[31]; ls_res_b0h <= lx[31]; ls_res_b0l <= lx[31]; ls_res_go <= lx[31];
		end
		if (sh1_we_a3) begin
			le_ge135_r <= (le_cmp >= 8'd135); le_ge135_r_hi0 <= (le_cmp >= 8'd135);
			le_ge135_r_b1h <= (le_cmp >= 8'd135); le_ge135_r_b1l <= (le_cmp >= 8'd135); le_ge135_r_b0h <= (le_cmp >= 8'd135); le_ge135_r_b0l <= (le_cmp >= 8'd135); le_ge135_r_go <= (le_cmp >= 8'd135);
		end
		if (sh1_we_a4) begin
			le_lt115_r <= (le_cmp < 8'd115); le_lt115_r_hi0 <= (le_cmp < 8'd115); le_lt115_r_lo0 <= (le_cmp < 8'd115); le_lt115_r_lo1 <= (le_cmp < 8'd115);
			le_lt115_r_b1h <= (le_cmp < 8'd115);  le_lt115_r_b1l <= (le_cmp < 8'd115);  le_lt115_r_b0h <= (le_cmp < 8'd115);  le_lt115_r_b0l <= (le_cmp < 8'd115);  le_lt115_r_go <= (le_cmp < 8'd115);
		end
		if (sh1_we_b) esh_r  <= esh;
		if (sh1_we_eamt) begin
			esh_amt_r  <= esh[11] ? ersh : {3'd0, esh[3:0]};
			esh_left_r <= !esh[11];
		end
		if (sh1_we_ersh) ersh_r <= ersh;
		if (sh1_we_trsh1) trsh_r[3:0] <= trsh[3:0];
		if (sh1_we_trsh2) trsh_r[7:4] <= trsh[7:4];
		if (sh1_we_tsh_lo) tsh_r[5:0]  <= tsh[5:0];
		if (sh1_we_tsh_hi) begin
			tsh_r[11:6] <= tsh[11:6];
			tsh_amt_r   <= tsh[11] ? trsh : {2'd0, tsh[5:0]};
			tsh_left_r  <= !tsh[11];
		end
`ifdef SYNTH_KINTEX7
		if (res_we_0) res[7:0]   <= load_end_lo ? load_res_r[7:0]   : fin[7:0];
		if (res_we_1) res[15:8]  <= load_end_lo ? load_res_r[15:8]  : fin[15:8];
		if (res_we_2) res[23:16] <= load_end_hi ? load_res_r[23:16] : fin[23:16];
		if (res_we_3) res[31:24] <= load_end_hi ? load_res_r[31:24] : fin[31:24];
`elsif SYNTH_KINTEX_ULTRASCALE
		if (res_we_0) res[7:0]   <= load_end_lo ? load_res_r[7:0]   : fin[7:0];
		if (res_we_1) res[15:8]  <= load_end_lo ? load_res_r[15:8]  : fin[15:8];
		if (res_we_2) res[23:16] <= load_end_hi ? load_res_r[23:16] : fin[23:16];
		if (res_we_3) res[31:24] <= load_end_hi ? load_res_r[31:24] : fin[31:24];
`else
		if (res_we_0) res[7:0]   <= {load_end_1 ? load_res_r[7:6]   : fin[7:6],   load_end_0 ? load_res_r[5:0]   : fin[5:0]};
		if (res_we_1) res[15:8]  <= {load_end_2 ? load_res_r[15:12] : fin[15:12], load_end_1 ? load_res_r[11:8]  : fin[11:8]};
		if (res_we_2) res[23:16] <= {load_end_4 ? load_res_r[23:22] : fin[23:22], load_end_3 ? load_res_r[21:16] : fin[21:16]};
		if (res_we_3) res[31:24] <= {load_end_5 ? load_res_r[31:28] : fin[31:28], load_end_4 ? load_res_r[27:24] : fin[27:24]};
`endif
	end

	/* Sliced/buffered datapath registers */
	wire [LW-1:0] first_x_b0, first_x_b1, first_x_b2, first_x_b3;
	wire [LW-1:0] after_x_b0, after_x_b1, after_x_b2, after_x_b3;
	genvar gxb;
	generate
		for (gxb = 0; gxb < LW; gxb = gxb + 1) begin : g_buf_x_sel
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fxb0 (.I0(first[gxb]),     .O(first_x_b0[gxb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fxb1 (.I0(first[gxb]),     .O(first_x_b1[gxb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fxb2 (.I0(first[gxb]),     .O(first_x_b2[gxb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fxb3 (.I0(first[gxb]),     .O(first_x_b3[gxb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_axb0 (.I0(after_q_0[gxb]), .O(after_x_b0[gxb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_axb1 (.I0(after_q_1[gxb]), .O(after_x_b1[gxb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_axb2 (.I0(after_q_2[gxb]), .O(after_x_b2[gxb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_axb3 (.I0(after_q_3[gxb]), .O(after_x_b3[gxb]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign first_x_b0[gxb] = first[gxb];
			assign first_x_b1[gxb] = first[gxb];
			assign first_x_b2[gxb] = first[gxb];
			assign first_x_b3[gxb] = first[gxb];
			assign after_x_b0[gxb] = after_q_0[gxb];
			assign after_x_b1[gxb] = after_q_1[gxb];
			assign after_x_b2[gxb] = after_q_2[gxb];
			assign after_x_b3[gxb] = after_q_3[gxb];
`else
			assign first_x_b0[gxb] = first[gxb]     && en_post_xu25[11];
			assign first_x_b1[gxb] = first[gxb]     && en_post_xu25[12];
			assign first_x_b2[gxb] = first[gxb]     && en_post_xu25[13];
			assign first_x_b3[gxb] = first[gxb]     && en_post_xu25[14];
			assign after_x_b0[gxb] = after_q_0[gxb] && en_post_xu26[0];
			assign after_x_b1[gxb] = after_q_1[gxb] && en_post_xu26[1];
			assign after_x_b2[gxb] = after_q_2[gxb] && en_post_xu26[2];
			assign after_x_b3[gxb] = after_q_3[gxb] && en_post_xu26[3];
`endif
		end
	endgenerate

	wire cur_lx_load_raw = (st == LOAD) && (sub_st_load == 4'd0);
	wire [LW-1:0] li_lx_0, li_lx_1, li_lx_2, li_lx_3;
`ifdef SYNTH_KINTEX7
	genvar glx;
	generate
		for (glx = 0; glx < LW; glx = glx + 1) begin : g_buf_lilx
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lilx0 (.I0(li[glx]), .O(li_lx_0[glx]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lilx1 (.I0(li[glx]), .O(li_lx_1[glx]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lilx2 (.I0(li[glx]), .O(li_lx_2[glx]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lilx3 (.I0(li[glx]), .O(li_lx_3[glx]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar glx;
	generate
		for (glx = 0; glx < LW; glx = glx + 1) begin : g_buf_lilx
			assign li_lx_0[glx] = li[glx];
			assign li_lx_1[glx] = li[glx];
			assign li_lx_2[glx] = li[glx];
			assign li_lx_3[glx] = li[glx];
		end
	endgenerate
`else
	wire [LW-1:0] li_lx_0a = li_lx_b0_r & {LW{en_post_xu30[0]}};
	wire [LW-1:0] li_lx_0b = li_lx_b0_r & {LW{en_post_xu30[1]}};
	wire [LW-1:0] li_lx_0c = li_lx_b0_r & {LW{en_post_xu30[2]}};
	wire [LW-1:0] li_lx_0d = li_lx_b0_r & {LW{en_post_xu30[3]}};
	wire [LW-1:0] li_lx_1a = li_lx_b1_r & {LW{en_post_xu30[4]}};
	wire [LW-1:0] li_lx_1b = li_lx_b1_r & {LW{en_post_xu30[5]}};
	wire [LW-1:0] li_lx_1c = li_lx_b1_r & {LW{en_post_xu30[6]}};
	wire [LW-1:0] li_lx_1d = li_lx_b1_r & {LW{en_post_xu30[7]}};
	wire [LW-1:0] li_lx_2a = li_lx_b2_r & {LW{en_post_xu31[0]}};
	wire [LW-1:0] li_lx_2b = li_lx_b2_r & {LW{en_post_xu31[1]}};
	wire [LW-1:0] li_lx_2c = li_lx_b2_r & {LW{en_post_xu31[2]}};
	wire [LW-1:0] li_lx_2d = li_lx_b2_r & {LW{en_post_xu31[3]}};
	wire [LW-1:0] li_lx_3a = li_lx_b3_r & {LW{en_post_xu31[4]}};
	wire [LW-1:0] li_lx_3b = li_lx_b3_r & {LW{en_post_xu31[5]}};
	wire [LW-1:0] li_lx_3c = li_lx_b3_r & {LW{en_post_xu31[6]}};
	wire [LW-1:0] li_lx_3d = li_lx_b3_r & {LW{en_post_xu31[7]}};
	assign li_lx_0 = li_lx_b0_r; assign li_lx_1 = li_lx_b1_r;
	assign li_lx_2 = li_lx_b2_r; assign li_lx_3 = li_lx_b3_r;
`endif

	wire cur_lx_lo, cur_lx_hi;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_clxlo (.I0((st_cs == LOAD) && (sub_st_load_c == 4'd0)), .O(cur_lx_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_clxhi (.I0((st_g  == LOAD) && (sub_st_load   == 4'd0)), .O(cur_lx_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign cur_lx_lo = (st_cs == LOAD) && (sub_st_load_b == 4'd0);
	assign cur_lx_hi = (st_g  == LOAD) && (sub_st_load   == 4'd0);
`else
	assign cur_lx_lo = (st_cs == LOAD) && (sub_st_load_b == 4'd0) && en_post_xu26[8];
	assign cur_lx_hi = (st_g  == LOAD) && (sub_st_load   == 4'd0) && en_post_xu26[9];
`endif


	reg [7:0] lx_cur_b0, lx_cur_b1, lx_cur_b2, lx_cur_b3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] lx_cur_b3_ez;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			lx_cur_b0 <= 8'd0;
			lx_cur_b1 <= 8'd0;
			lx_cur_b2 <= 8'd0;
			lx_cur_b3 <= 8'd0;
			lx_cur_b3_ez <= 8'd0;
		end else begin
`ifdef SYNTH_KINTEX7
			if (cur_lx_lo) begin
				lx_cur_b0 <= rx[{li_lx_0, 5'd0} +: 8];
				lx_cur_b1 <= rx[{li_lx_1, 5'd8} +: 8];
			end
			if (cur_lx_hi) begin
				lx_cur_b2 <= rx[{li_lx_2, 5'd16} +: 8];
				lx_cur_b3 <= rx[{li_lx_3, 5'd24} +: 8];
				lx_cur_b3_ez <= rx[{li_lx_3, 5'd24} +: 8];
			end
`elsif SYNTH_KINTEX_ULTRASCALE
			if (cur_lx_lo) begin
				lx_cur_b0 <= rx[{li_lx_0, 5'd0} +: 8];
				lx_cur_b1 <= rx[{li_lx_1, 5'd8} +: 8];
			end
			if (cur_lx_hi) begin
				lx_cur_b2 <= rx[{li_lx_2, 5'd16} +: 8];
				lx_cur_b3 <= rx[{li_lx_3, 5'd24} +: 8];
			end
`else
			if (cur_lx_lo) begin
				lx_cur_b0[1:0] <= rx[{li_lx_0a, 5'd0} +: 2];
				lx_cur_b0[3:2] <= rx[{li_lx_0b, 5'd2} +: 2];
				lx_cur_b0[5:4] <= rx[{li_lx_0c, 5'd4} +: 2];
				lx_cur_b0[7:6] <= rx[{li_lx_0d, 5'd6} +: 2];
				lx_cur_b1[1:0] <= rx[{li_lx_1a, 5'd8} +: 2];
				lx_cur_b1[3:2] <= rx[{li_lx_1b, 5'd10} +: 2];
				lx_cur_b1[5:4] <= rx[{li_lx_1c, 5'd12} +: 2];
				lx_cur_b1[7:6] <= rx[{li_lx_1d, 5'd14} +: 2];
			end
			if (cur_lx_hi) begin
				lx_cur_b2[1:0] <= rx[{li_lx_2a, 5'd16} +: 2];
				lx_cur_b2[3:2] <= rx[{li_lx_2b, 5'd18} +: 2];
				lx_cur_b2[5:4] <= rx[{li_lx_2c, 5'd20} +: 2];
				lx_cur_b2[7:6] <= rx[{li_lx_2d, 5'd22} +: 2];
				lx_cur_b3[1:0] <= rx[{li_lx_3a, 5'd24} +: 2];
				lx_cur_b3[3:2] <= rx[{li_lx_3b, 5'd26} +: 2];
				lx_cur_b3[5:4] <= rx[{li_lx_3c, 5'd28} +: 2];
				lx_cur_b3[7:6] <= rx[{li_lx_3d, 5'd30} +: 2];
			end
`endif
		end
	end
	assign lx_cur_r = {lx_cur_b3, lx_cur_b2, lx_cur_b1, lx_cur_b0};

	wire load_res_we_lo, load_res_we_hi;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ldrwl (.I0((st_cs == LOAD) && (sub_st_load_c == 4'd10)), .O(load_res_we_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ldrwh (.I0((st_g  == LOAD) && (sub_st_load   == 4'd10)), .O(load_res_we_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign load_res_we_lo = (st_cs == LOAD) && (sub_st_load_b == 4'd10);
	assign load_res_we_hi = (st_g  == LOAD) && (sub_st_load   == 4'd10);
`else
	assign load_res_we_lo = (st_cs == LOAD) && (sub_st_load_b == 4'd10) && en_post_xu26[10];
	assign load_res_we_hi = (st_g  == LOAD) && (sub_st_load   == 4'd10) && en_post_xu26[11];
`endif


	reg [15:0] load_res_lo, load_res_hi;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			load_res_lo <= 16'd0;
			load_res_hi <= 16'd0;
		end else begin
			if (load_res_we_lo) load_res_lo <= load_res_w[15:0];
			if (load_res_we_hi) load_res_hi <= load_res_w[31:16];
		end
	end
	assign load_res_r = {load_res_hi, load_res_lo};

	wire prod_r_81_a0, prod_r_81_a1, prod_r_81_a2;
	wire prod_r_81_b, prod_r_81_c;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pr81a0 (.I0(prod_r[81]), .O(prod_r_81_a0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pr81a1 (.I0(prod_r[81]), .O(prod_r_81_a1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pr81a2 (.I0(prod_r[81]), .O(prod_r_81_a2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pr81b  (.I0(prod_r[81]), .O(prod_r_81_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pr81c  (.I0(prod_r[81]), .O(prod_r_81_c));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign prod_r_81_a0 = prod_r[81];
	assign prod_r_81_a1 = prod_r[81];
	assign prod_r_81_a2 = prod_r[81];
	assign prod_r_81_b = prod_r[81];
	assign prod_r_81_c = prod_r[81];
`else
	assign prod_r_81_a0 = prod_r[81] && en_post_xu17[0];
	assign prod_r_81_a1 = prod_r[81] && en_post_xu17[1];
	assign prod_r_81_a2 = prod_r[81] && en_post_xu17[2];
	assign prod_r_81_b  = prod_r[81] && en_post_xu17[3];
	assign prod_r_81_c  = prod_r[81] && en_post_xu17[4];
`endif


	wire ph_rem, ph_root, ph_step;
	wire ph_n_s0, ph_n_s1, ph_n_s2, ph_n_s3;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_phrem  (.I0(ph), .O(ph_rem));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_phrt   (.I0(ph), .O(ph_root));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_phst   (.I0(ph), .O(ph_step));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_phns0  (.I0(ph), .O(ph_n_s0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_phns1  (.I0(ph), .O(ph_n_s1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_phns2  (.I0(ph), .O(ph_n_s2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_phns3  (.I0(ph), .O(ph_n_s3));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign ph_rem = ph;
	assign ph_root = ph;
	assign ph_step = ph;
	assign ph_n_s0 = ph;
	assign ph_n_s1 = ph;
	assign ph_n_s2 = ph;
	assign ph_n_s3 = ph;
`else
	assign ph_rem   = ph && en_post_xu17[5];
	assign ph_root  = ph && en_post_xu17[6];
	assign ph_step  = ph && en_post_xu17[7];
	assign ph_n_s0  = ph && en_post_xu17[8];
	assign ph_n_s1  = ph && en_post_xu17[9];
	assign ph_n_s2  = ph && en_post_xu17[10];
	assign ph_n_s3  = ph && en_post_xu17[11];
`endif


	/* CORDIC cx, cy, z */
	wire cordic_we_cx_lo, cordic_we_cx_hi;
	wire cordic_we_cy_lo, cordic_we_cy_hi;
	wire cordic_we_z_lo, cordic_we_z_mid, cordic_we_z_hi, cordic_we_z_hi0, cordic_we_z_hi1, cordic_we_z_hi2;
	wire is_load_cx_lo, is_load_cx_hi;
	wire is_load_cy_lo, is_load_cy_hi;
	wire is_load_z_lo, is_load_z_mid, is_load_z_hi;
	wire cordic_step_commit = step_end_b5 && rop_we_is_cordic_r;
	wire cordic_we_raw = cordic_load_commit || cordic_step_commit;

`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cdwexl (.I0(cordic_we_raw), .O(cordic_we_cx_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cdwexh (.I0(cordic_we_raw), .O(cordic_we_cx_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cdweyl (.I0(cordic_we_raw), .O(cordic_we_cy_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cdweyh (.I0(cordic_we_raw), .O(cordic_we_cy_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cdwezl (.I0(cordic_we_raw), .O(cordic_we_z_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cdwezm (.I0(cordic_we_raw), .O(cordic_we_z_mid));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cdwezh (.I0(cordic_we_raw), .O(cordic_we_z_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ildcxl (.I0(cordic_load_commit), .O(is_load_cx_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ildcxh (.I0(cordic_load_commit), .O(is_load_cx_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ildcyl (.I0(cordic_load_commit), .O(is_load_cy_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ildcyh (.I0(cordic_load_commit), .O(is_load_cy_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ildzl  (.I0(cordic_load_commit), .O(is_load_z_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ildzm  (.I0(cordic_load_commit), .O(is_load_z_mid));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ildzh  (.I0(cordic_load_commit), .O(is_load_z_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign cordic_we_cx_lo = cordic_we_raw;
	assign cordic_we_cx_hi = cordic_we_raw;
	assign cordic_we_cy_lo = cordic_we_raw;
	assign cordic_we_cy_hi = cordic_we_raw;
	assign cordic_we_z_lo = cordic_we_raw;
	assign cordic_we_z_mid = cordic_we_raw;
	assign cordic_we_z_hi = cordic_we_raw;
	assign cordic_we_z_hi0 = cordic_we_raw;
	assign cordic_we_z_hi1 = cordic_we_raw;
	assign cordic_we_z_hi2 = cordic_we_raw;
	assign is_load_cx_lo = cordic_load_commit;
	assign is_load_cx_hi = cordic_load_commit;
	assign is_load_cy_lo = cordic_load_commit;
	assign is_load_cy_hi = cordic_load_commit;
	assign is_load_z_lo = cordic_load_commit;
	assign is_load_z_mid = cordic_load_commit;
	assign is_load_z_hi = cordic_load_commit;
`else
	assign cordic_we_cx_lo = cordic_we_raw && en_post_xu17[12];
	assign cordic_we_cx_hi = cordic_we_raw && en_post_xu17[13];
	assign cordic_we_cy_lo = cordic_we_raw && en_post_xu17[14];
	assign cordic_we_cy_hi = cordic_we_raw && en_post_xu17[15];
	assign cordic_we_z_lo  = cordic_we_raw && en_post_xu18[0];
	assign cordic_we_z_mid = cordic_we_raw && en_post_xu18[1];
	assign cordic_we_z_hi  = cordic_we_raw && en_post_xu18[2];
	assign cordic_we_z_hi0 = cordic_we_raw && en_post_xu31[15];
	assign cordic_we_z_hi1 = cordic_we_raw && en_post_xu33[6];
	assign cordic_we_z_hi2 = cordic_we_raw && en_post_xu33[7];
	assign is_load_cx_lo = cordic_load_commit && en_post_xu18[3];
	assign is_load_cx_hi = cordic_load_commit && en_post_xu18[4];
	assign is_load_cy_lo = cordic_load_commit && en_post_xu18[5];
	assign is_load_cy_hi = cordic_load_commit && en_post_xu18[6];
	assign is_load_z_lo  = cordic_load_commit && en_post_xu18[7];
	assign is_load_z_mid = cordic_load_commit && en_post_xu18[8];
	assign is_load_z_hi  = cordic_load_commit && en_post_xu18[9];
	wire is_load_z_lo1  = cordic_load_commit && en_post_xu38[3];
	wire is_load_z_mid1 = cordic_load_commit && en_post_xu38[4];
`endif

`ifdef SYNTH_KINTEX7
	wire tt38_lo, tt38_hi;
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_tt38l (.I0(tt_r[38]), .O(tt38_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_tt38h (.I0(tt_r[38]), .O(tt38_hi));
	wire [40:0] z_init = {
		tt38_hi ? {2'b0, zq_r[38:20]} : {3'b0, tt_r[37:20]},
		tt38_lo ? zq_r[19:0]          : tt_r[19:0]
	};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire tt38_lo, tt38_hi;
	assign tt38_lo = tt_r[38];
	assign tt38_hi = tt_r[38];
	wire [40:0] z_init = {
		tt38_hi ? {2'b0, zq_r[38:20]} : {3'b0, tt_r[37:20]},
		tt38_lo ? zq_r[19:0]          : tt_r[19:0]
	};
`else
	wire tt38_0 = tt_r[38] && en_post_xu18[10];
	wire tt38_1 = tt_r[38] && en_post_xu18[11];
	wire tt38_2 = tt_r[38] && en_post_xu35[2];
	wire tt38_3 = tt_r[38] && en_post_xu35[3];
	wire tt38_4 = tt_r[38] && en_post_xu35[4];
	wire tt38_5 = tt_r[38] && en_post_xu35[5];
	wire [40:0] z_init = {
		2'b0,
		tt38_5 ? zq_r[38]    : 1'b0,
		tt38_5 ? zq_r[37:34] : tt_r[37:34],
		tt38_4 ? zq_r[33:27] : tt_r[33:27],
		tt38_3 ? zq_r[26:20] : tt_r[26:20],
		tt38_2 ? zq_r[19:14] : tt_r[19:14],
		tt38_1 ? zq_r[13:7]  : tt_r[13:7],
		tt38_0 ? zq_r[6:0]   : tt_r[6:0]
	};
`endif
	reg [17:0] cx_lo, cx_hi, cy_lo, cy_hi;
	reg [13:0] z_lo, z_mid;
	reg [12:0] z_hi;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			cx_lo <= 18'd0;
			cx_hi <= 18'd0;
			cy_lo <= 18'd0;
			cy_hi <= 18'd0;
			z_lo  <= 14'd0;
			z_mid <= 14'd0;
			z_hi  <= 13'd0;
			z_40_lo_ra  <= 1'b0; z_40_lo_rb  <= 1'b0;
			z_40_m0_ra  <= 1'b0; z_40_m0_rb  <= 1'b0;
			z_40_m1_ra  <= 1'b0; z_40_m1_rb  <= 1'b0;
			z_40_hi0_ra <= 1'b0; z_40_hi0_rb <= 1'b0;
			z_40_hi1_ra <= 1'b0; z_40_hi1_rb <= 1'b0;
			z_40_cx0_ra <= 1'b0; z_40_cx0_rb <= 1'b0;
			z_40_cx1_ra <= 1'b0; z_40_cx1_rb <= 1'b0;
			z_40_cx2_ra <= 1'b0; z_40_cx2_rb <= 1'b0;
			z_40_cy0_ra <= 1'b0; z_40_cy0_rb <= 1'b0;
			z_40_cy1_ra <= 1'b0; z_40_cy1_rb <= 1'b0;
			z_40_cy2_ra <= 1'b0; z_40_cy2_rb <= 1'b0;
		end else begin
			if (cordic_we_cx_lo)
				cx_lo <= is_load_cx_lo ? XU_CG[17:0] : cx_n_r[17:0];
			if (cordic_we_cx_hi)
				cx_hi <= is_load_cx_hi ? {1'b0, XU_CG[34:18]} : cx_n_r[35:18];
			if (cordic_we_cy_lo)
				cy_lo <= is_load_cy_lo ? 18'd0 : cy_n_r[17:0];
			if (cordic_we_cy_hi)
				cy_hi <= is_load_cy_hi ? 18'd0 : cy_n_r[35:18];
			if (cordic_we_z_lo) begin
`ifdef SYNTH_KINTEX7
				z_lo  <= is_load_z_lo ? z_init[13:0] : z_n_r[13:0];
`elsif SYNTH_KINTEX_ULTRASCALE
				z_lo  <= is_load_z_lo ? z_init[13:0] : z_n_r[13:0];
`else
				z_lo[6:0]  <= is_load_z_lo  ? z_init[6:0]  : z_n_r[6:0];
				z_lo[13:7] <= is_load_z_lo1 ? z_init[13:7] : z_n_r[13:7];
`endif
			end
			if (cordic_we_z_mid) begin
`ifdef SYNTH_KINTEX7
				z_mid <= is_load_z_mid ? z_init[27:14] : z_n_r[27:14];
`elsif SYNTH_KINTEX_ULTRASCALE
				z_mid <= is_load_z_mid ? z_init[27:14] : z_n_r[27:14];
`else
				z_mid[6:0]  <= is_load_z_mid  ? z_init[20:14] : z_n_r[20:14];
				z_mid[13:7] <= is_load_z_mid1 ? z_init[27:21] : z_n_r[27:21];
`endif
			end
			if (cordic_we_z_hi0)
				z_hi        <= is_load_z_hi ? z_init[40:28] : z_n_r[40:28];
			if (cordic_we_z_hi1) begin
				z_40_lo_ra  <= is_load_z_hi ? z_init[40]    : z_n_r[40];
				z_40_lo_rb  <= is_load_z_hi ? z_init[40]    : z_n_r[40];
				z_40_m0_ra  <= is_load_z_hi ? z_init[40]    : z_n_r[40];
				z_40_m0_rb  <= is_load_z_hi ? z_init[40]    : z_n_r[40];
				z_40_m1_ra  <= is_load_z_hi ? z_init[40]    : z_n_r[40];
				z_40_m1_rb  <= is_load_z_hi ? z_init[40]    : z_n_r[40];
				z_40_hi0_ra <= is_load_z_hi ? z_init[40]    : z_n_r[40];
				z_40_hi0_rb <= is_load_z_hi ? z_init[40]    : z_n_r[40];
				z_40_hi1_ra <= is_load_z_hi ? z_init[40]    : z_n_r[40];
				z_40_hi1_rb <= is_load_z_hi ? z_init[40]    : z_n_r[40];
				z_40_cx0_ra <= is_load_z_hi ? z_init[40]    : z_n_r[40];
				z_40_cx0_rb <= is_load_z_hi ? z_init[40]    : z_n_r[40];
			end
			if (cordic_we_z_hi2) begin
				z_40_cx1_ra <= is_load_z_hi ? z_init[40]    : z_n_r[40];
				z_40_cx1_rb <= is_load_z_hi ? z_init[40]    : z_n_r[40];
				z_40_cx2_ra <= is_load_z_hi ? z_init[40]    : z_n_r[40];
				z_40_cx2_rb <= is_load_z_hi ? z_init[40]    : z_n_r[40];
				z_40_cy0_ra <= is_load_z_hi ? z_init[40]    : z_n_r[40];
				z_40_cy0_rb <= is_load_z_hi ? z_init[40]    : z_n_r[40];
				z_40_cy1_ra <= is_load_z_hi ? z_init[40]    : z_n_r[40];
				z_40_cy1_rb <= is_load_z_hi ? z_init[40]    : z_n_r[40];
				z_40_cy2_ra <= is_load_z_hi ? z_init[40]    : z_n_r[40];
				z_40_cy2_rb <= is_load_z_hi ? z_init[40]    : z_n_r[40];
			end
		end
	end
	assign cx = {cx_hi, cx_lo};
	assign cy = {cy_hi, cy_lo};
	assign z  = {z_hi, z_mid, z_lo};

	/* Multiplier buffer mb_r */
	wire mb_we_lo, mb_we_mid, mb_we_hi;
	wire is_exp2_lo0, is_exp2_lo1;
	wire is_exp2_mid0, is_exp2_mid1;
	wire is_exp2_hi0, is_exp2_hi1;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_mbwelo (.I0((st == STEP) && (sub_st_step == 4'd0)), .O(mb_we_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_mbwem  (.I0((st == STEP) && (sub_st_step == 4'd0)), .O(mb_we_mid));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_mbwehi (.I0((st == STEP) && (sub_st_step == 4'd0)), .O(mb_we_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ie2l0  (.I0(rop_load_mb == ATG_XU_EXP2[2:0]), .O(is_exp2_lo0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ie2l1  (.I0(rop_load_mb == ATG_XU_EXP2[2:0]), .O(is_exp2_lo1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ie2m0  (.I0(rop_load_mb == ATG_XU_EXP2[2:0]), .O(is_exp2_mid0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ie2m1  (.I0(rop_load_mb == ATG_XU_EXP2[2:0]), .O(is_exp2_mid1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ie2h0  (.I0(rop_load_mb == ATG_XU_EXP2[2:0]), .O(is_exp2_hi0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ie2h1  (.I0(rop_load_mb == ATG_XU_EXP2[2:0]), .O(is_exp2_hi1));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign mb_we_lo = (st == STEP) && (sub_st_step == 4'd0);
	assign mb_we_mid = (st == STEP) && (sub_st_step == 4'd0);
	assign mb_we_hi = (st == STEP) && (sub_st_step == 4'd0);
	assign is_exp2_lo0 = rop_load_mb == ATG_XU_EXP2[2:0];
	assign is_exp2_lo1 = rop_load_mb == ATG_XU_EXP2[2:0];
	assign is_exp2_mid0 = rop_load_mb == ATG_XU_EXP2[2:0];
	assign is_exp2_mid1 = rop_load_mb == ATG_XU_EXP2[2:0];
	assign is_exp2_hi0 = rop_load_mb == ATG_XU_EXP2[2:0];
	assign is_exp2_hi1 = rop_load_mb == ATG_XU_EXP2[2:0];
`else
	assign mb_we_lo     = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu18[12];
	assign mb_we_mid    = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu18[13];
	assign mb_we_hi     = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu18[14];
	wire   mb_we_lo_0   = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu32[0];
	wire   mb_we_lo_1   = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu32[1];
	wire   mb_we_lo_2   = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu32[2];
	wire   mb_we_lo_3   = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu32[3];
	wire   mb_we_lo_4   = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu32[4];
	wire   mb_we_lo_5   = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu32[5];
	wire   mb_we_mid_0  = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu32[6];
	wire   mb_we_mid_1  = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu32[7];
	wire   mb_we_mid_2  = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu32[8];
	wire   mb_we_mid_3  = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu32[9];
	wire   mb_we_mid_4  = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu32[10];
	wire   mb_we_mid_5  = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu32[11];
	wire   mb_we_hi_0   = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu33[0];
	wire   mb_we_hi_1   = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu33[1];
	wire   mb_we_hi_2   = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu33[2];
	wire   mb_we_hi_3   = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu33[3];
	wire   mb_we_hi_4   = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu33[4];
	wire   mb_we_hi_5   = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu33[5];
	assign is_exp2_lo0  = (rop_load_mb == ATG_XU_EXP2[2:0]) && en_post_xu18[15];
	assign is_exp2_lo1  = (rop_load_mb == ATG_XU_EXP2[2:0]) && en_post_xu19[0];
	assign is_exp2_mid0 = (rop_load_mb == ATG_XU_EXP2[2:0]) && en_post_xu19[1];
	assign is_exp2_mid1 = (rop_load_mb == ATG_XU_EXP2[2:0]) && en_post_xu19[2];
	assign is_exp2_hi0  = (rop_load_mb == ATG_XU_EXP2[2:0]) && en_post_xu19[3];
	assign is_exp2_hi1  = (rop_load_mb == ATG_XU_EXP2[2:0]) && en_post_xu19[4];
`endif


	wire [39:0] expk_full_lo = xu_expk(step_tab_exp_lo);
	wire [39:0] expk_full_hi = xu_expk(step_tab_exp_hi);
	wire [41:0] expk_val = {2'd0, expk_full_hi[39:20], expk_full_lo[19:0]};
	reg [13:0] mb_r_lo, mb_r_mid, mb_r_hi;
`ifdef SYNTH_KINTEX7
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			mb_r_lo  <= 14'd0;
			mb_r_mid <= 14'd0;
			mb_r_hi  <= 14'd0;
		end else begin
			if (mb_we_lo)  mb_r_lo  <= {is_exp2_lo1  ? expk_val[13:7]  : y[13:7],  is_exp2_lo0  ? expk_val[6:0]  : y[6:0]};
			if (mb_we_mid) mb_r_mid <= {is_exp2_mid1 ? expk_val[27:21] : y[27:21], is_exp2_mid0 ? expk_val[20:14] : y[20:14]};
			if (mb_we_hi)  mb_r_hi  <= {is_exp2_hi1  ? expk_val[41:35] : y[41:35], is_exp2_hi0  ? expk_val[34:28] : y[34:28]};
		end
	end
	assign mb_r = {mb_r_hi, mb_r_mid, mb_r_lo};
`elsif SYNTH_KINTEX_ULTRASCALE
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			mb_r_lo  <= 14'd0;
			mb_r_mid <= 14'd0;
			mb_r_hi  <= 14'd0;
		end else begin
			if (mb_we_lo)  mb_r_lo  <= {is_exp2_lo1  ? expk_val[13:7]  : y[13:7],  is_exp2_lo0  ? expk_val[6:0]  : y[6:0]};
			if (mb_we_mid) mb_r_mid <= {is_exp2_mid1 ? expk_val[27:21] : y[27:21], is_exp2_mid0 ? expk_val[20:14] : y[20:14]};
			if (mb_we_hi)  mb_r_hi  <= {is_exp2_hi1  ? expk_val[41:35] : y[41:35], is_exp2_hi0  ? expk_val[34:28] : y[34:28]};
		end
	end
	assign mb_r = {mb_r_hi, mb_r_mid, mb_r_lo};
`else
	wire [13:0] mb_next_lo  = {is_exp2_lo1  ? expk_val[13:7]  : y[13:7],  is_exp2_lo0  ? expk_val[6:0]  : y[6:0]};
	wire [13:0] mb_next_mid = {is_exp2_mid1 ? expk_val[27:21] : y[27:21], is_exp2_mid0 ? expk_val[20:14] : y[20:14]};
	wire [13:0] mb_next_hi  = {is_exp2_hi1  ? expk_val[41:35] : y[41:35], is_exp2_hi0  ? expk_val[34:28] : y[34:28]};
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			mb_r_lo  <= 14'd0; mb_r_mid <= 14'd0; mb_r_hi <= 14'd0;
			mb_y0 <= 42'd0; mb_y1 <= 42'd0; mb_y2 <= 42'd0;
			mb_y3 <= 42'd0; mb_y4 <= 42'd0; mb_y5 <= 42'd0;
		end else begin
			if (mb_we_lo)   mb_r_lo        <= mb_next_lo;
			if (mb_we_lo_0) mb_y0[13:0]    <= mb_next_lo;
			if (mb_we_lo_1) mb_y1[13:0]    <= mb_next_lo;
			if (mb_we_lo_2) mb_y2[13:0]    <= mb_next_lo;
			if (mb_we_lo_3) mb_y3[13:0]    <= mb_next_lo;
			if (mb_we_lo_4) mb_y4[13:0]    <= mb_next_lo;
			if (mb_we_lo_5) mb_y5[13:0]    <= mb_next_lo;
			if (mb_we_mid)   mb_r_mid      <= mb_next_mid;
			if (mb_we_mid_0) mb_y0[27:14]  <= mb_next_mid;
			if (mb_we_mid_1) mb_y1[27:14]  <= mb_next_mid;
			if (mb_we_mid_2) mb_y2[27:14]  <= mb_next_mid;
			if (mb_we_mid_3) mb_y3[27:14]  <= mb_next_mid;
			if (mb_we_mid_4) mb_y4[27:14]  <= mb_next_mid;
			if (mb_we_mid_5) mb_y5[27:14]  <= mb_next_mid;
			if (mb_we_hi)   mb_r_hi        <= mb_next_hi;
			if (mb_we_hi_0) mb_y0[41:28]   <= mb_next_hi;
			if (mb_we_hi_1) mb_y1[41:28]   <= mb_next_hi;
			if (mb_we_hi_2) mb_y2[41:28]   <= mb_next_hi;
			if (mb_we_hi_3) mb_y3[41:28]   <= mb_next_hi;
			if (mb_we_hi_4) mb_y4[41:28]   <= mb_next_hi;
			if (mb_we_hi_5) mb_y5[41:28]   <= mb_next_hi;
		end
	end
	assign mb_r = {mb_r_hi, mb_r_mid, mb_r_lo};
`endif

	/* Accumulator y */
	wire y_we_exp  = step_end_b4 && rop_we_is_exp2_r && fbit_r;
	wire y_we_log  = step_end_b4 && rop_we_is_log2_r;
	wire y_we_raw  = y_we_load || y_we_exp || y_we_log;

	wire y_we_lo, y_we_mid, y_we_hi;
	wire y_we_load_lo, y_we_load_mid, y_we_load_hi;
	wire y_we_exp_lo, y_we_exp_mid, y_we_exp_hi;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ywelo   (.I0(y_we_raw),  .O(y_we_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ywemid  (.I0(y_we_raw),  .O(y_we_mid));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ywehi   (.I0(y_we_raw),  .O(y_we_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ywldl   (.I0(y_we_load), .O(y_we_load_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ywldm   (.I0(y_we_load), .O(y_we_load_mid));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ywldh   (.I0(y_we_load), .O(y_we_load_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ywexl   (.I0(y_we_exp),  .O(y_we_exp_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ywexm   (.I0(y_we_exp),  .O(y_we_exp_mid));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ywexh   (.I0(y_we_exp),  .O(y_we_exp_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign y_we_lo = y_we_raw;
	assign y_we_mid = y_we_raw;
	assign y_we_hi = y_we_raw;
	assign y_we_load_lo = y_we_load;
	assign y_we_load_mid = y_we_load;
	assign y_we_load_hi = y_we_load;
	assign y_we_exp_lo = y_we_exp;
	assign y_we_exp_mid = y_we_exp;
	assign y_we_exp_hi = y_we_exp;
`else
	assign y_we_lo       = y_we_raw  && en_post_xu19[5];
	assign y_we_mid      = y_we_raw  && en_post_xu19[6];
	assign y_we_hi       = y_we_raw  && en_post_xu19[7];
	assign y_we_load_lo  = y_we_load && en_post_xu19[8];
	assign y_we_load_mid = y_we_load && en_post_xu19[9];
	assign y_we_load_hi  = y_we_load && en_post_xu19[10];
	assign y_we_exp_lo   = y_we_exp  && en_post_xu19[11];
	assign y_we_exp_mid  = y_we_exp  && en_post_xu19[12];
	assign y_we_exp_hi   = y_we_exp  && en_post_xu19[13];
`endif


	wire is_exp2_y_lo, is_exp2_y_hi;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ie2yl (.I0(rop_load_y == ATG_XU_EXP2[2:0]), .O(is_exp2_y_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ie2yh (.I0(rop_load_y == ATG_XU_EXP2[2:0]), .O(is_exp2_y_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign is_exp2_y_lo = rop_load_y == ATG_XU_EXP2[2:0];
	assign is_exp2_y_hi = rop_load_y == ATG_XU_EXP2[2:0];
`else
	assign is_exp2_y_lo = (rop_load_y == ATG_XU_EXP2[2:0]) && en_post_xu19[14];
	assign is_exp2_y_hi = (rop_load_y == ATG_XU_EXP2[2:0]) && en_post_xu19[15];
`endif

	wire [41:0] y_load_val = {
		is_exp2_y_hi ? 21'h20000 : {1'b0, lm_y[23:4]},
		is_exp2_y_lo ? 21'd0     : {lm_y[3:0], 17'd0}
	};
`ifdef SYNTH_KINTEX7
	wire [13:0] y_next_lo = y_we_load_lo ? y_load_val[13:0] :
	                        y_we_exp_lo  ? prod_r[51:38] :
	                        (prod_r_81_a0 ? prod_r[54:41] : prod_r[53:40]);
	wire [13:0] y_next_mid = y_we_load_mid ? y_load_val[27:14] :
	                         y_we_exp_mid  ? prod_r[65:52] :
	                         (prod_r_81_a1 ? prod_r[68:55] : prod_r[67:54]);
	wire [13:0] y_next_hi = y_we_load_hi ? y_load_val[41:28] :
	                        y_we_exp_hi  ? {2'd0, prod_r[77:66]} :
	                        (prod_r_81_a2 ? {1'b0, prod_r[81:69]} : prod_r[81:68]);
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [13:0] y_next_lo = y_we_load_lo ? y_load_val[13:0] :
	                        y_we_exp_lo  ? prod_r[51:38] :
	                        (prod_r_81_a0 ? prod_r[54:41] : prod_r[53:40]);
	wire [13:0] y_next_mid = y_we_load_mid ? y_load_val[27:14] :
	                         y_we_exp_mid  ? prod_r[65:52] :
	                         (prod_r_81_a1 ? prod_r[68:55] : prod_r[67:54]);
	wire [13:0] y_next_hi = y_we_load_hi ? y_load_val[41:28] :
	                        y_we_exp_hi  ? {2'd0, prod_r[77:66]} :
	                        (prod_r_81_a2 ? {1'b0, prod_r[81:69]} : prod_r[81:68]);
`else
	wire y_wld_lo1  = y_we_load && en_post_xu36[12];
	wire y_wld_mid1 = y_we_load && en_post_xu36[13];
	wire y_wld_hi1  = y_we_load && en_post_xu37[8];
	wire y_wex_lo1  = y_we_exp  && en_post_xu37[10];
	wire y_wex_mid1 = y_we_exp  && en_post_xu37[11];
	wire y_wex_hi1  = y_we_exp  && en_post_xu37[12];
	wire p81_a01    = prod_r[81] && en_post_xu38[0];
	wire p81_a11    = prod_r[81] && en_post_xu38[1];
	wire p81_a21    = prod_r[81] && en_post_xu38[2];
	wire [13:0] y_next_lo = {
		y_wld_lo1  ? y_load_val[13:7] : y_wex_lo1  ? prod_r[51:45] : (p81_a01     ? prod_r[54:48] : prod_r[53:47]),
		y_we_load_lo ? y_load_val[6:0] : y_we_exp_lo ? prod_r[44:38] : (prod_r_81_a0 ? prod_r[47:41] : prod_r[46:40])
	};
	wire [13:0] y_next_mid = {
		y_wld_mid1 ? y_load_val[27:21] : y_wex_mid1 ? prod_r[65:59] : (p81_a11     ? prod_r[68:62] : prod_r[67:61]),
		y_we_load_mid ? y_load_val[20:14] : y_we_exp_mid ? prod_r[58:52] : (prod_r_81_a1 ? prod_r[61:55] : prod_r[60:54])
	};
	wire [13:0] y_next_hi = {
		y_wld_hi1  ? y_load_val[41:35] : y_wex_hi1  ? {2'd0, prod_r[77:73]} : (p81_a21     ? {1'b0, prod_r[81:76]} : prod_r[81:75]),
		y_we_load_hi ? y_load_val[34:28] : y_we_exp_hi ? prod_r[72:66] : (prod_r_81_a2 ? prod_r[75:69] : prod_r[74:68])
	};
`endif

	reg [13:0] y_lo, y_mid, y_hi;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			y_lo  <= 14'd0;
			y_mid <= 14'd0;
			y_hi  <= 14'd0;
		end else begin
			if (y_we_lo)  y_lo  <= y_next_lo;
			if (y_we_mid) y_mid <= y_next_mid;
			if (y_we_hi)  y_hi  <= y_next_hi;
		end
	end
	assign y = {y_hi, y_mid, y_lo};

	/* Fraction register fr */
	wire fr_we_step = step_end_b3 && rop_we_is_log2_r;
	wire fr_we_raw = fr_we_load_lo || fr_we_step;

	wire fr_we_lo, fr_we_hi;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_frwel (.I0(fr_we_raw), .O(fr_we_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_frweh (.I0(fr_we_raw), .O(fr_we_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign fr_we_lo = fr_we_raw;
	assign fr_we_hi = fr_we_raw;
`else
	assign fr_we_lo = fr_we_raw && en_post_xu20[0];
	assign fr_we_hi = fr_we_raw && en_post_xu20[1];
`endif


	wire is_exp2_fr_lo, is_exp2_fr_hi;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ie2fl (.I0(rop_load_fr == ATG_XU_EXP2[2:0]), .O(is_exp2_fr_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ie2fh (.I0(rop_load_fr == ATG_XU_EXP2[2:0]), .O(is_exp2_fr_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign is_exp2_fr_lo = rop_load_fr == ATG_XU_EXP2[2:0];
	assign is_exp2_fr_hi = rop_load_fr == ATG_XU_EXP2[2:0];
`else
	assign is_exp2_fr_lo = (rop_load_fr == ATG_XU_EXP2[2:0]) && en_post_xu20[2];
	assign is_exp2_fr_hi = (rop_load_fr == ATG_XU_EXP2[2:0]) && en_post_xu20[3];
`endif

	wire [29:0] fr_load_val = {
		is_exp2_fr_hi ? ev_r[29:15] : 15'd0,
		is_exp2_fr_lo ? ev_r[14:0]  : 15'd0
	};
`ifdef SYNTH_KINTEX7
	wire [14:0] fr_next_lo = fr_we_load_lo ? fr_load_val[14:0]  : {fr_lo[13:0], prod_r_81_b};
	wire [14:0] fr_next_hi = fr_we_load_hi ? fr_load_val[29:15] : {fr_hi[13:0], fr_lo[14]};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [14:0] fr_next_lo = fr_we_load_lo ? fr_load_val[14:0]  : {fr_lo[13:0], prod_r_81_b};
	wire [14:0] fr_next_hi = fr_we_load_hi ? fr_load_val[29:15] : {fr_hi[13:0], fr_lo[14]};
`else
	wire fr_wl_lo1 = load_commit_a && en_post_xu36[8];
	wire fr_wl_lo2 = load_commit_a && en_post_xu36[9];
	wire fr_wl_hi1 = load_commit_a && en_post_xu36[10];
	wire fr_wl_hi2 = load_commit_a && en_post_xu36[11];
	wire [14:0] fr_next_lo = {
		fr_wl_lo2     ? fr_load_val[14:10] : fr_lo[13:9],
		fr_wl_lo1     ? fr_load_val[9:5]   : fr_lo[8:4],
		fr_we_load_lo ? fr_load_val[4:0]   : {fr_lo[3:0], prod_r_81_b}
	};
	wire [14:0] fr_next_hi = {
		fr_wl_hi2     ? fr_load_val[29:25] : fr_hi[13:9],
		fr_wl_hi1     ? fr_load_val[24:20] : fr_hi[8:4],
		fr_we_load_hi ? fr_load_val[19:15] : {fr_hi[3:0], fr_lo[14]}
	};
`endif
	reg [14:0] fr_lo, fr_hi;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			fr_lo <= 15'd0;
			fr_hi <= 15'd0;
		end else begin
			if (fr_we_lo) fr_lo <= fr_next_lo;
			if (fr_we_hi) fr_hi <= fr_next_hi;
		end
	end
	assign fr = {fr_hi, fr_lo};

	/* Sqrt/div root */
	wire root_we_step = step_end_b3 && (rop_we_is_rcp_r || (rop_we_is_rsq_fsq_r && !ph_root));
	wire root_we_raw = root_we_load_we || root_we_step;

	wire root_we_lo, root_we_hi;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rtwel (.I0(root_we_raw), .O(root_we_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rtweh (.I0(root_we_raw), .O(root_we_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign root_we_lo = root_we_raw;
	assign root_we_hi = root_we_raw;
`else
	assign root_we_lo = root_we_raw && en_post_xu20[4];
	assign root_we_hi = root_we_raw && en_post_xu20[5];
`endif


	wire dtr34_rem_s0, dtr34_rem_s1, dtr34_rem_s2, dtr34_root;
	wire dtr34_n;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_d34s0 (.I0(dtr_r[34]), .O(dtr34_rem_s0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_d34s1 (.I0(dtr_r[34]), .O(dtr34_rem_s1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_d34s2 (.I0(dtr_r[34]), .O(dtr34_rem_s2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_d34rt (.I0(dtr_r[34]), .O(dtr34_root));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_d34n  (.I0(dtr_r[34]), .O(dtr34_n));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign dtr34_rem_s0 = dtr_r[34];
	assign dtr34_rem_s1 = dtr_r[34];
	assign dtr34_rem_s2 = dtr_r[34];
	assign dtr34_root = dtr_r[34];
	assign dtr34_n = dtr_r[34];
`else
	assign dtr34_rem_s0 = dtr_r[34] && en_post_xu20[6];
	assign dtr34_rem_s1 = dtr_r[34] && en_post_xu20[7];
	assign dtr34_rem_s2 = dtr_r[34] && en_post_xu20[8];
	assign dtr34_root   = dtr_r[34] && en_post_xu20[9];
	assign dtr34_n      = dtr_r[34] && en_post_xu20[10];
`endif


	wire [14:0] root_next_lo = root_we_load_lo ? 15'd0 : {root[13:0], (rop_step == ATG_XU_RCP[2:0]) ? !dtr34_root : !strl34_root};
	wire [14:0] root_next_hi = root_we_load_hi ? 15'd0 : root[28:14];
	wire [29:0] root_next = {root_next_hi, root_next_lo};
	reg [14:0] root_lo, root_hi;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			root_lo <= 15'd0;
			root_hi <= 15'd0;
		end else begin
			if (root_we_lo) root_lo <= root_next[14:0];
			if (root_we_hi) root_hi <= root_next[29:15];
		end
	end
	assign root = {root_hi, root_lo};

	/* Remainder rem */
	wire rem_we_step = step_end_b3 && rop_we_is_div_r;
	wire rem_we_last = step_last && rop_is_rsq_r && !ph_rem;
	wire rem_we_last_lo, rem_we_last_hi, rem_we_last_raw;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rmwll  (.I0(rem_we_last), .O(rem_we_last_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rmwlh  (.I0(rem_we_last), .O(rem_we_last_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rmwlr  (.I0(rem_we_last), .O(rem_we_last_raw));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign rem_we_last_lo = rem_we_last;
	assign rem_we_last_hi = rem_we_last;
	assign rem_we_last_raw = rem_we_last;
`else
	assign rem_we_last_lo  = rem_we_last && en_post_xu20[11];
	assign rem_we_last_hi  = rem_we_last && en_post_xu20[12];
	assign rem_we_last_raw = rem_we_last && en_post_xu20[13];
`endif

	wire rem_we_raw = rem_we_load || rem_we_step || rem_we_last_raw;

	wire rem_we_s0, rem_we_s1, rem_we_s2;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rmws0 (.I0(rem_we_raw), .O(rem_we_s0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rmws1 (.I0(rem_we_raw), .O(rem_we_s1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rmws2 (.I0(rem_we_raw), .O(rem_we_s2));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign rem_we_s0 = rem_we_raw;
	assign rem_we_s1 = rem_we_raw;
	assign rem_we_s2 = rem_we_raw;
`else
	assign rem_we_s0 = rem_we_raw && en_post_xu20[14];
	assign rem_we_s1 = rem_we_raw && en_post_xu20[15];
	assign rem_we_s2 = rem_we_raw && en_post_xu21[0];
`endif


	wire rem_step_cond = (rop_step == ATG_XU_RCP[2:0]) || ph_rem;
`ifdef SYNTH_KINTEX7
	wire dtr34_rem_lo, dtr34_rem_hi;
	wire rem_cond_lo, rem_cond_hi;
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_d34rl (.I0(dtr_r[34]),    .O(dtr34_rem_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_d34rh (.I0(dtr_r[34]),    .O(dtr34_rem_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rmcl  (.I0(rem_step_cond), .O(rem_cond_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rmch  (.I0(rem_step_cond), .O(rem_cond_hi));
	wire [16:0] rem_step_lo = rem_cond_lo ? (!dtr34_rem_lo ? dtr_r[16:0] : {rem[15:0], 1'b0}) : snext_r[16:0];
	wire [16:0] rem_step_hi = rem_cond_hi ? (!dtr34_rem_hi ? dtr_r[33:17] : rem[32:16]) : snext_r[33:17];
	wire [33:0] rem_step_val = {rem_step_hi, rem_step_lo};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire dtr34_rem_lo, dtr34_rem_hi;
	wire rem_cond_lo, rem_cond_hi;
	assign dtr34_rem_lo = dtr_r[34];
	assign dtr34_rem_hi = dtr_r[34];
	assign rem_cond_lo = rem_step_cond;
	assign rem_cond_hi = rem_step_cond;
	wire [16:0] rem_step_lo = rem_cond_lo ? (!dtr34_rem_lo ? dtr_r[16:0] : {rem[15:0], 1'b0}) : snext_r[16:0];
	wire [16:0] rem_step_hi = rem_cond_hi ? (!dtr34_rem_hi ? dtr_r[33:17] : rem[32:16]) : snext_r[33:17];
	wire [33:0] rem_step_val = {rem_step_hi, rem_step_lo};
`else
	wire dtr34_rem_0 = dtr_r[34]     && en_post_xu21[1];
	wire dtr34_rem_1 = dtr_r[34]     && en_post_xu21[2];
	wire dtr34_rem_2 = dtr_r[34]     && en_post_xu35[6];
	wire dtr34_rem_3 = dtr_r[34]     && en_post_xu35[7];
	wire dtr34_rem_4 = dtr_r[34]     && en_post_xu35[8];
	wire rem_cond_0  = rem_step_cond && en_post_xu21[3];
	wire rem_cond_1  = rem_step_cond && en_post_xu21[4];
	wire rem_cond_2  = rem_step_cond && en_post_xu35[9];
	wire rem_cond_3  = rem_step_cond && en_post_xu35[10];
	wire rem_cond_4  = rem_step_cond && en_post_xu35[11];
	wire [6:0] rem_step_0 = rem_cond_0 ? (!dtr34_rem_0 ? dtr_r[6:0]   : {rem[5:0], 1'b0}) : snext_r[6:0];
	wire [6:0] rem_step_1 = rem_cond_1 ? (!dtr34_rem_1 ? dtr_r[13:7]  : rem[12:6])        : snext_r[13:7];
	wire [6:0] rem_step_2 = rem_cond_2 ? (!dtr34_rem_2 ? dtr_r[20:14] : rem[19:13])       : snext_r[20:14];
	wire [6:0] rem_step_3 = rem_cond_3 ? (!dtr34_rem_3 ? dtr_r[27:21] : rem[26:20])       : snext_r[27:21];
	wire [5:0] rem_step_4 = rem_cond_4 ? (!dtr34_rem_4 ? dtr_r[33:28] : rem[32:27])       : snext_r[33:28];
	wire [33:0] rem_step_val = {rem_step_4, rem_step_3, rem_step_2, rem_step_1, rem_step_0};
	wire [16:0] rem_step_lo  = rem_step_val[16:0];
	wire [16:0] rem_step_hi  = rem_step_val[33:17];
`endif
	wire rem_we_load_lo, rem_we_load_hi;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rmwldl (.I0(rem_we_load), .O(rem_we_load_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rmwldh (.I0(rem_we_load), .O(rem_we_load_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign rem_we_load_lo = rem_we_load;
	assign rem_we_load_hi = rem_we_load;
`else
	assign rem_we_load_lo = rem_we_load && en_post_xu21[5];
	assign rem_we_load_hi = rem_we_load && en_post_xu21[6];
`endif

	wire [16:0] rem_next_lo = rem_we_load_lo ? ((rop_step == ATG_XU_RCP[2:0]) ? 17'h00000 : 17'd0) :
	                          rem_we_last_lo ? 17'h00000 : rem_step_lo;
	wire [16:0] rem_next_hi = rem_we_load_hi ? ((rop_step == ATG_XU_RCP[2:0]) ? 17'h00020 : 17'd0) :
	                          rem_we_last_hi ? 17'h00800 : rem_step_hi;
	wire [33:0] rem_next = {rem_next_hi, rem_next_lo};

	reg [11:0] rem_s0, rem_s1;
	reg [9:0]  rem_s2;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			rem_s0 <= 12'd0;
			rem_s1 <= 12'd0;
			rem_s2 <= 10'd0;
		end else begin
			if (rem_we_s0) rem_s0 <= rem_next[11:0];
			if (rem_we_s1) rem_s1 <= rem_next[23:12];
			if (rem_we_s2) rem_s2 <= rem_next[33:24];
		end
	end
	assign rem = {rem_s2, rem_s1, rem_s0};

	/* Radicand n */
	wire n_we_step = step_end_b3 && rop_we_is_rsq_fsq_r;
	wire n_we_last = step_last && rop_is_rsq_r && !ph_n_s0;
	wire n_we_last_we, n_we_last_lo0, n_we_last_lo1, n_we_last_hi0, n_we_last_hi1;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nwlw  (.I0(n_we_last), .O(n_we_last_we));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nwll0 (.I0(n_we_last), .O(n_we_last_lo0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nwll1 (.I0(n_we_last), .O(n_we_last_lo1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nwlh0 (.I0(n_we_last), .O(n_we_last_hi0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nwlh1 (.I0(n_we_last), .O(n_we_last_hi1));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign n_we_last_we = n_we_last;
	assign n_we_last_lo0 = n_we_last;
	assign n_we_last_lo1 = n_we_last;
	assign n_we_last_hi0 = n_we_last;
	assign n_we_last_hi1 = n_we_last;
`else
	assign n_we_last_we  = n_we_last && en_post_xu21[7];
	assign n_we_last_lo0 = n_we_last && en_post_xu21[8];
	assign n_we_last_lo1 = n_we_last && en_post_xu21[9];
	assign n_we_last_hi0 = n_we_last && en_post_xu21[10];
	assign n_we_last_hi1 = n_we_last && en_post_xu21[11];
`endif

	wire n_we_raw_lo = n_we_load_lo || n_we_step || n_we_last_we;
	wire n_we_raw_hi = n_we_load_hi || n_we_step || n_we_last_we;

	wire n_we_s0, n_we_s1, n_we_s2, n_we_s3;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nws0 (.I0(n_we_raw_lo), .O(n_we_s0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nws1 (.I0(n_we_raw_lo), .O(n_we_s1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nws2 (.I0(n_we_raw_hi), .O(n_we_s2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nws3 (.I0(n_we_raw_hi), .O(n_we_s3));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign n_we_s0 = n_we_raw_lo;
	assign n_we_s1 = n_we_raw_lo;
	assign n_we_s2 = n_we_raw_hi;
	assign n_we_s3 = n_we_raw_hi;
`else
	assign n_we_s0 = n_we_raw_lo && en_post_xu21[12];
	assign n_we_s1 = n_we_raw_lo && en_post_xu21[13];
	assign n_we_s2 = n_we_raw_hi && en_post_xu21[14];
	assign n_we_s3 = n_we_raw_hi && en_post_xu21[15];
`endif


`ifdef SYNTH_KINTEX7
	wire [59:0] n_step_val = {
		ph_n_s3 ? n[59:45] : n[57:43],
		ph_n_s2 ? n[44:30] : n[42:28],
		ph_n_s1 ? {n[29], n[27:14]} : n[27:13],
		ph_n_s0 ? {n[13:0], !dtr34_n} : {n[12:0], 2'b00}
	};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [59:0] n_step_val = {
		ph_n_s3 ? n[59:45] : n[57:43],
		ph_n_s2 ? n[44:30] : n[42:28],
		ph_n_s1 ? {n[29], n[27:14]} : n[27:13],
		ph_n_s0 ? {n[13:0], !dtr34_n} : {n[12:0], 2'b00}
	};
`else
	wire ph_n_0b = ph && en_post_xu37[0];
	wire ph_n_0c = ph && en_post_xu37[1];
	wire ph_n_1b = ph && en_post_xu37[2];
	wire ph_n_1c = ph && en_post_xu37[3];
	wire ph_n_2b = ph && en_post_xu37[4];
	wire ph_n_2c = ph && en_post_xu37[5];
	wire ph_n_3b = ph && en_post_xu37[6];
	wire ph_n_3c = ph && en_post_xu37[7];
	wire [59:0] n_step_val = {
		ph_n_3c ? n[59:55] : n[57:53],
		ph_n_3b ? n[54:50] : n[52:48],
		ph_n_s3 ? n[49:45] : n[47:43],
		ph_n_2c ? n[44:40] : n[42:38],
		ph_n_2b ? n[39:35] : n[37:33],
		ph_n_s2 ? n[34:30] : n[32:28],
		ph_n_1c ? {n[29], n[27:24]} : n[27:23],
		ph_n_1b ? n[23:19] : n[22:18],
		ph_n_s1 ? n[18:14] : n[17:13],
		ph_n_0c ? n[13:9]  : n[12:8],
		ph_n_0b ? n[8:4]   : n[7:3],
		ph_n_s0 ? {n[3:0], !dtr34_n} : {n[2:0], 2'b00}
	};
`endif
	wire [59:0] n_load_val = {1'b0, lmm, 34'd0};
	wire n_we_load_lo0, n_we_load_lo1;
	wire n_we_load_hi0a, n_we_load_hi0b, n_we_load_hi1a, n_we_load_hi1b;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nwld0  (.I0(n_we_load_lo), .O(n_we_load_lo0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nwld1  (.I0(n_we_load_lo), .O(n_we_load_lo1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nwld2a (.I0(n_we_load_hi), .O(n_we_load_hi0a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nwld2b (.I0(n_we_load_hi), .O(n_we_load_hi0b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nwld3a (.I0(n_we_load_hi), .O(n_we_load_hi1a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nwld3b (.I0(n_we_load_hi), .O(n_we_load_hi1b));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign n_we_load_lo0 = n_we_load_lo;
	assign n_we_load_lo1 = n_we_load_lo;
	assign n_we_load_hi0a = n_we_load_hi;
	assign n_we_load_hi0b = n_we_load_hi;
	assign n_we_load_hi1a = n_we_load_hi;
	assign n_we_load_hi1b = n_we_load_hi;
`else
	assign n_we_load_lo0  = n_we_load_lo && en_post_xu22[0];
	assign n_we_load_lo1  = n_we_load_lo && en_post_xu22[1];
	assign n_we_load_hi0a = n_we_load_hi && en_post_xu22[2];
	assign n_we_load_hi0b = n_we_load_hi && en_post_xu22[3];
	assign n_we_load_hi1a = n_we_load_hi && en_post_xu22[4];
	assign n_we_load_hi1b = n_we_load_hi && en_post_xu22[5];
`endif

	wire [29:0] n_next_lo = {
		n_we_load_lo1 ? n_load_val[29:15] : n_we_last_lo1 ? 15'd0 : n_step_val[29:15],
		n_we_load_lo0 ? n_load_val[14:0]  : n_we_last_lo0 ? 15'd0 : n_step_val[14:0]
	};
	wire [29:0] n_next_hi = {
		n_we_load_hi1b ? n_load_val[59:52] : n_we_last_hi1 ? n[59:52] : n_step_val[59:52],
		n_we_load_hi1a ? n_load_val[51:45] : n_we_last_hi1 ? n[51:45] : n_step_val[51:45],
		n_we_load_hi0b ? n_load_val[44:37] : n_we_last_hi0 ? n[44:37] : n_step_val[44:37],
		n_we_load_hi0a ? n_load_val[36:30] : n_we_last_hi0 ? n[36:30] : n_step_val[36:30]
	};
	wire [59:0] n_next = {n_next_hi, n_next_lo};

	reg [14:0] n_s0, n_s1, n_s2, n_s3;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			n_s0 <= 15'd0;
			n_s1 <= 15'd0;
			n_s2 <= 15'd0;
			n_s3 <= 15'd0;
		end else begin
			if (n_we_s0) n_s0 <= n_next[14:0];
			if (n_we_s1) n_s1 <= n_next[29:15];
			if (n_we_s2) n_s2 <= n_next[44:30];
			if (n_we_s3) n_s3 <= n_next[59:45];
		end
	end
	assign n = {n_s3, n_s2, n_s1, n_s0};

	wire idle_mine_rmask;
	wire idle_mine_rop_0, idle_mine_rop_1, idle_mine_rop_2a, idle_mine_rop_2a0, idle_mine_rop_2a1, idle_mine_rop_2a2, idle_mine_rop_2a3, idle_mine_rop_2a4, idle_mine_rop_2b;
	wire idle_mine_rrd;
	wire idle_mine_warp_grp;
	wire idle_mine_ctl_b = (st_cs == IDLE) && mine;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_imrm  (.I0(idle_mine_ctl),   .O(idle_mine_rmask));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_imr0  (.I0(idle_mine_ctl),   .O(idle_mine_rop_0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_imr1  (.I0(idle_mine_ctl),   .O(idle_mine_rop_1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_imr2a  (.I0(idle_mine_ctl_b), .O(idle_mine_rop_2a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_imr2a0 (.I0(idle_mine_ctl_b), .O(idle_mine_rop_2a0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_imr2a1 (.I0(idle_mine_ctl_b), .O(idle_mine_rop_2a1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_imr2a2 (.I0(idle_mine_ctl_b), .O(idle_mine_rop_2a2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_imr2a3 (.I0(idle_mine_ctl_b), .O(idle_mine_rop_2a3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_imr2a4 (.I0(idle_mine_ctl_b), .O(idle_mine_rop_2a4));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_imr2b (.I0(idle_mine_ctl_b), .O(idle_mine_rop_2b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_imrd  (.I0(idle_mine_ctl_b), .O(idle_mine_rrd));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_imwg  (.I0(idle_mine_ctl_b), .O(idle_mine_warp_grp));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign idle_mine_rmask = idle_mine_ctl;
	assign idle_mine_rop_0 = idle_mine_ctl;
	assign idle_mine_rop_1 = idle_mine_ctl;
	assign idle_mine_rop_2a = idle_mine_ctl_b;
	assign idle_mine_rop_2a0 = idle_mine_ctl_b; assign idle_mine_rop_2a1 = idle_mine_ctl_b;
	assign idle_mine_rop_2a2 = idle_mine_ctl_b; assign idle_mine_rop_2a3 = idle_mine_ctl_b; assign idle_mine_rop_2a4 = idle_mine_ctl_b;
	assign idle_mine_rop_2b = idle_mine_ctl_b;
	assign idle_mine_rrd = idle_mine_ctl_b;
	assign idle_mine_warp_grp = idle_mine_ctl_b;
`else
	assign idle_mine_rmask    = idle_mine_ctl   && en_post_xu22[6];
	assign idle_mine_rop_0    = idle_mine_ctl   && en_post_xu22[7];
	assign idle_mine_rop_1    = idle_mine_ctl   && en_post_xu22[8];
	assign idle_mine_rop_2a   = idle_mine_ctl_b && en_post_xu22[9];
	assign idle_mine_rop_2a0  = idle_mine_ctl_b && en_post_xu30[15];
	assign idle_mine_rop_2a1  = idle_mine_ctl_b && en_post_xu31[8];
	assign idle_mine_rop_2a2  = idle_mine_ctl_b && en_post_xu31[9];
	assign idle_mine_rop_2a3  = idle_mine_ctl_b && en_post_xu31[10];
	assign idle_mine_rop_2a4  = idle_mine_ctl_b && en_post_xu31[11];
	assign idle_mine_rop_2b   = idle_mine_ctl_b && en_post_xu22[10];
	assign idle_mine_rrd      = idle_mine_ctl_b && en_post_xu22[11];
	assign idle_mine_warp_grp = idle_mine_ctl_b && en_post_xu22[12];
`endif
	wire [2:0] x_op_0, x_op_1;
	wire [2:0] x_op_1b, x_op_1c, x_op_1d;
`ifdef SYNTH_KINTEX7
	genvar gxop;
	generate
		for (gxop = 0; gxop < 3; gxop = gxop + 1) begin : g_xopb
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xop0 (.I0(x_uop[ATG_UOP_OP + gxop]), .O(x_op_0[gxop]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xop1 (.I0(x_uop[ATG_UOP_OP + gxop]), .O(x_op_1[gxop]));
		end
	endgenerate
	assign x_op_1b = x_op_1;
	assign x_op_1c = x_op_1;
	assign x_op_1d = x_op_1;
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar gxop;
	generate
		for (gxop = 0; gxop < 3; gxop = gxop + 1) begin : g_xopb
			assign x_op_0[gxop] = x_uop[ATG_UOP_OP + gxop];
			assign x_op_1[gxop] = x_uop[ATG_UOP_OP + gxop];
		end
	endgenerate
	assign x_op_1b = x_op_1;
	assign x_op_1c = x_op_1;
	assign x_op_1d = x_op_1;
`else
	genvar gxop;
	generate
		for (gxop = 0; gxop < 3; gxop = gxop + 1) begin : g_xopb
			assign x_op_0[gxop]  = x_uop[ATG_UOP_OP + gxop] && en_post_xu22[13];
			assign x_op_1[gxop]  = x_uop[ATG_UOP_OP + gxop] && en_post_xu22[14];
			assign x_op_1b[gxop] = x_uop[ATG_UOP_OP + gxop] && en_post_xu36[14];
			assign x_op_1c[gxop] = x_uop[ATG_UOP_OP + gxop] && en_post_xu36[15];
			assign x_op_1d[gxop] = x_uop[ATG_UOP_OP + gxop] && en_post_xu38[9];
		end
	endgenerate
`endif


	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			rmask <= {NPHYS{1'b0}};
			rop <= 3'd0;
			rop_fin_lo0 <= 3'd0;
			rop_fin_lo1 <= 3'd0;
			rop_fin_hi0 <= 3'd0;
			rop_fin_hi1 <= 3'd0;
			rop_fin_ctl <= 3'd0;
			rop_pipe <= 3'd0;
			rop_dt <= 3'd0;
			rop_dt_dtr_lo <= 3'd0;
			rop_dt_dtr_hi <= 3'd0;
			rop_dt_exab <= 3'd0;
			rop_dt_tt <= 3'd0;
			rop_load <= 3'd0;
			rop_load_ctl_lo <= 3'd0;
			rop_load_ctl_hi <= 3'd0;
			ld_rcp_b1  <= 1'b0; ld_rsq_b1  <= 1'b0; ld_fsq_b1  <= 1'b0; ld_exp2_b1 <= 1'b0; ld_log2_b1 <= 1'b0; ld_sin_b1  <= 1'b0;
			ld_rcp_b0  <= 1'b0; ld_rsq_b0  <= 1'b0; ld_fsq_b0  <= 1'b0; ld_exp2_b0 <= 1'b0; ld_log2_b0 <= 1'b0; ld_sin_b0  <= 1'b0;
			ld_rcp_b1h <= 1'b0; ld_rsq_b1h <= 1'b0; ld_rsqfsq_b1h <= 1'b0; ld_exp2_b1h <= 1'b0; ld_log2_b1h <= 1'b0; ld_sin_b1h <= 1'b0; ld_oth_b1h <= 1'b0;
			ld_rcp_b1l <= 1'b0; ld_rsq_b1l <= 1'b0; ld_rsqfsq_b1l <= 1'b0; ld_exp2_b1l <= 1'b0; ld_log2_b1l <= 1'b0; ld_sin_b1l <= 1'b0; ld_oth_b1l <= 1'b0;
			ld_rcp_b0h <= 1'b0; ld_rsq_b0h <= 1'b0; ld_rsqfsq_b0h <= 1'b0; ld_exp2_b0h <= 1'b0; ld_log2_b0h <= 1'b0; ld_sin_b0h <= 1'b0; ld_oth_b0h <= 1'b0;
			ld_rcp_b0l <= 1'b0; ld_rsq_b0l <= 1'b0; ld_rsqfsq_b0l <= 1'b0; ld_exp2_b0l <= 1'b0; ld_log2_b0l <= 1'b0; ld_sin_b0l <= 1'b0; ld_oth_b0l <= 1'b0;
			ld_rcp_go  <= 1'b0; ld_rsqfsq_go <= 1'b0; ld_exp2_go <= 1'b0; ld_log2_go <= 1'b0; ld_oth_go <= 1'b0;
			ld_rcp_l0  <= 1'b0; ld_rsq_l0  <= 1'b0; ld_fsq_l0  <= 1'b0; ld_exp2_l0 <= 1'b0; ld_log2_l0 <= 1'b0; ld_sin_l0  <= 1'b0;
			ld_rcp_l1  <= 1'b0; ld_rsq_l1  <= 1'b0; ld_fsq_l1  <= 1'b0; ld_exp2_l1 <= 1'b0; ld_log2_l1 <= 1'b0; ld_sin_l1  <= 1'b0;
			rop_load_mb <= 3'd0;
			rop_load_y <= 3'd0;
			rop_load_fr <= 3'd0;
			rop_we <= 3'd0;
			rop_we_is_exp2_r    <= 1'b0;
			rop_we_is_log2_r    <= 1'b0;
			rop_we_is_cordic_r  <= 1'b0;
			rop_we_is_rcp_r     <= 1'b0;
			rop_we_is_rsq_fsq_r <= 1'b0;
			rop_we_is_div_r     <= 1'b0;
			rop_step <= 3'd0;
			nsteps_init_r <= 6'd29;
			rop_is_rsq_r <= 1'b0;
			is_rcp_lo_r <= 1'b0;
			is_rcp_m_r  <= 1'b0;
			is_rcp_hi_r <= 1'b0;
			rrd <= 7'd0;
			rwarp <= {WARP_W{1'b0}};
			rgrp <= {GRP_W{1'b0}};
			rlast <= 1'b0;
			rsbe <= {(SBE_W+1){1'b0}};
		end else begin
			if (idle_mine_rmask)
				rmask <= x_mask[NPHYS-1:0];
			if (idle_mine_rop_0) begin
				rop <= x_op_0;
				rop_fin_lo0 <= x_op_0;
				rop_fin_lo1 <= x_op_0;
				rop_fin_hi0 <= x_op_0;
				rop_fin_hi1 <= x_op_0;
				rop_fin_ctl <= x_op_0;
				is_rcp_lo_r <= (x_op_0 == ATG_XU_RCP[2:0]);
				is_rcp_m_r  <= (x_op_0 == ATG_XU_RCP[2:0]);
				is_rcp_hi_r <= (x_op_0 == ATG_XU_RCP[2:0]);
			end
			if (idle_mine_rop_1) begin
				rop_pipe <= x_op_0;
				rop_dt <= x_op_0;
				rop_dt_dtr_lo <= x_op_0;
				rop_dt_dtr_hi <= x_op_0;
				rop_dt_exab <= x_op_0;
				rop_dt_tt <= x_op_0;
			end
			if (idle_mine_rop_2a0) begin
				rop_load <= x_op_1d;
				rop_load_ctl_lo <= x_op_1d;
				rop_load_ctl_hi <= x_op_1d;
			end
			if (idle_mine_rop_2a1) begin
				ld_rcp_b1  <= (x_op_1 == ATG_XU_RCP[2:0]);
				ld_rsq_b1  <= (x_op_1 == ATG_XU_RSQ[2:0]);
				ld_fsq_b1  <= (x_op_1 == ATG_XU_FSQRT[2:0]);
				ld_exp2_b1 <= (x_op_1 == ATG_XU_EXP2[2:0]);
				ld_log2_b1 <= (x_op_1 == ATG_XU_LOG2[2:0]);
				ld_sin_b1  <= (x_op_1 == ATG_XU_SIN[2:0]);
				ld_rcp_b0  <= (x_op_1 == ATG_XU_RCP[2:0]);
				ld_rsq_b0  <= (x_op_1 == ATG_XU_RSQ[2:0]);
				ld_fsq_b0  <= (x_op_1 == ATG_XU_FSQRT[2:0]);
				ld_exp2_b0 <= (x_op_1 == ATG_XU_EXP2[2:0]);
				ld_log2_b0 <= (x_op_1 == ATG_XU_LOG2[2:0]);
				ld_sin_b0  <= (x_op_1 == ATG_XU_SIN[2:0]);
			end
			if (idle_mine_rop_2a2) begin
				ld_rcp_b1h    <= (x_op_1 == ATG_XU_RCP[2:0]);
				ld_rsq_b1h    <= (x_op_1 == ATG_XU_RSQ[2:0]);
				ld_rsqfsq_b1h <= (x_op_1 == ATG_XU_RSQ[2:0]) || (x_op_1 == ATG_XU_FSQRT[2:0]);
				ld_exp2_b1h   <= (x_op_1 == ATG_XU_EXP2[2:0]);
				ld_log2_b1h   <= (x_op_1 == ATG_XU_LOG2[2:0]);
				ld_sin_b1h    <= (x_op_1 == ATG_XU_SIN[2:0]);
				ld_oth_b1h    <= !((x_op_1 == ATG_XU_RCP[2:0]) || (x_op_1 == ATG_XU_RSQ[2:0]) || (x_op_1 == ATG_XU_FSQRT[2:0]) || (x_op_1 == ATG_XU_EXP2[2:0]) || (x_op_1 == ATG_XU_LOG2[2:0]));
				ld_rcp_b1l    <= (x_op_1 == ATG_XU_RCP[2:0]);
				ld_rsq_b1l    <= (x_op_1 == ATG_XU_RSQ[2:0]);
				ld_rsqfsq_b1l <= (x_op_1 == ATG_XU_RSQ[2:0]) || (x_op_1 == ATG_XU_FSQRT[2:0]);
				ld_exp2_b1l   <= (x_op_1 == ATG_XU_EXP2[2:0]);
				ld_log2_b1l   <= (x_op_1 == ATG_XU_LOG2[2:0]);
				ld_sin_b1l    <= (x_op_1 == ATG_XU_SIN[2:0]);
				ld_oth_b1l    <= !((x_op_1 == ATG_XU_RCP[2:0]) || (x_op_1 == ATG_XU_RSQ[2:0]) || (x_op_1 == ATG_XU_FSQRT[2:0]) || (x_op_1 == ATG_XU_EXP2[2:0]) || (x_op_1 == ATG_XU_LOG2[2:0]));
			end
			if (idle_mine_rop_2a3) begin
				ld_rcp_b0h    <= (x_op_1b == ATG_XU_RCP[2:0]);
				ld_rsq_b0h    <= (x_op_1b == ATG_XU_RSQ[2:0]);
				ld_rsqfsq_b0h <= (x_op_1b == ATG_XU_RSQ[2:0]) || (x_op_1b == ATG_XU_FSQRT[2:0]);
				ld_exp2_b0h   <= (x_op_1b == ATG_XU_EXP2[2:0]);
				ld_log2_b0h   <= (x_op_1b == ATG_XU_LOG2[2:0]);
				ld_sin_b0h    <= (x_op_1b == ATG_XU_SIN[2:0]);
				ld_oth_b0h    <= !((x_op_1b == ATG_XU_RCP[2:0]) || (x_op_1b == ATG_XU_RSQ[2:0]) || (x_op_1b == ATG_XU_FSQRT[2:0]) || (x_op_1b == ATG_XU_EXP2[2:0]) || (x_op_1b == ATG_XU_LOG2[2:0]));
				ld_rcp_b0l    <= (x_op_1b == ATG_XU_RCP[2:0]);
				ld_rsq_b0l    <= (x_op_1b == ATG_XU_RSQ[2:0]);
				ld_rsqfsq_b0l <= (x_op_1b == ATG_XU_RSQ[2:0]) || (x_op_1b == ATG_XU_FSQRT[2:0]);
				ld_exp2_b0l   <= (x_op_1b == ATG_XU_EXP2[2:0]);
				ld_log2_b0l   <= (x_op_1b == ATG_XU_LOG2[2:0]);
				ld_sin_b0l    <= (x_op_1b == ATG_XU_SIN[2:0]);
				ld_oth_b0l    <= !((x_op_1b == ATG_XU_RCP[2:0]) || (x_op_1b == ATG_XU_RSQ[2:0]) || (x_op_1b == ATG_XU_FSQRT[2:0]) || (x_op_1b == ATG_XU_EXP2[2:0]) || (x_op_1b == ATG_XU_LOG2[2:0]));
			end
			if (idle_mine_rop_2a4) begin
				ld_rcp_go     <= (x_op_1b == ATG_XU_RCP[2:0]);
				ld_rsqfsq_go  <= (x_op_1b == ATG_XU_RSQ[2:0]) || (x_op_1b == ATG_XU_FSQRT[2:0]);
				ld_exp2_go    <= (x_op_1b == ATG_XU_EXP2[2:0]);
				ld_log2_go    <= (x_op_1b == ATG_XU_LOG2[2:0]);
				ld_oth_go     <= !((x_op_1b == ATG_XU_RCP[2:0]) || (x_op_1b == ATG_XU_RSQ[2:0]) || (x_op_1b == ATG_XU_FSQRT[2:0]) || (x_op_1b == ATG_XU_EXP2[2:0]) || (x_op_1b == ATG_XU_LOG2[2:0]));
				ld_rcp_l0  <= (x_op_1b == ATG_XU_RCP[2:0]);
				ld_rsq_l0  <= (x_op_1b == ATG_XU_RSQ[2:0]);
				ld_fsq_l0  <= (x_op_1b == ATG_XU_FSQRT[2:0]);
				ld_exp2_l0 <= (x_op_1b == ATG_XU_EXP2[2:0]);
				ld_log2_l0 <= (x_op_1b == ATG_XU_LOG2[2:0]);
				ld_sin_l0  <= (x_op_1b == ATG_XU_SIN[2:0]);
				ld_rcp_l1  <= (x_op_1b == ATG_XU_RCP[2:0]);
				ld_rsq_l1  <= (x_op_1b == ATG_XU_RSQ[2:0]);
				ld_fsq_l1  <= (x_op_1b == ATG_XU_FSQRT[2:0]);
				ld_exp2_l1 <= (x_op_1b == ATG_XU_EXP2[2:0]);
				ld_log2_l1 <= (x_op_1b == ATG_XU_LOG2[2:0]);
				ld_sin_l1  <= (x_op_1b == ATG_XU_SIN[2:0]);
			end
			if (idle_mine_rop_2a) begin
				rop_load_mb <= x_op_1c;
				rop_load_y <= x_op_1c;
				rop_load_fr <= x_op_1c;
				rop_we <= x_op_1c;
			end
			if (idle_mine_rop_2b) begin
				rop_we_is_exp2_r    <= (x_op_1c == ATG_XU_EXP2[2:0]);
				rop_we_is_log2_r    <= (x_op_1c == ATG_XU_LOG2[2:0]);
				rop_we_is_cordic_r  <= (x_op_1c == ATG_XU_SIN[2:0]) || (x_op_1c == ATG_XU_COS[2:0]);
				rop_we_is_rcp_r     <= (x_op_1c == ATG_XU_RCP[2:0]);
				rop_we_is_rsq_fsq_r <= (x_op_1c == ATG_XU_RSQ[2:0]) || (x_op_1c == ATG_XU_FSQRT[2:0]);
				rop_we_is_div_r     <= (x_op_1c == ATG_XU_RCP[2:0]) || (x_op_1c == ATG_XU_RSQ[2:0]) || (x_op_1c == ATG_XU_FSQRT[2:0]);
				rop_step <= x_op_1c;
				rop_is_rsq_r <= (x_op_1c == ATG_XU_RSQ[2:0]);
				nsteps_init_r <= (x_op_1c == ATG_XU_RCP[2:0]) ? 6'd27 :
					(x_op_1c == ATG_XU_FSQRT[2:0] ||
					 x_op_1c == ATG_XU_SIN[2:0] ||
					 x_op_1c == ATG_XU_COS[2:0]) ? 6'd25 : 6'd29;
			end
			if (idle_mine_rrd) begin
				rrd <= x_uop[ATG_UOP_RD +: 7];
			end
			if (idle_mine_warp_grp) begin
				rwarp <= x_warp;
				rgrp <= x_grp;
				rlast <= x_last;
				rsbe <= x_sbe;
			end
		end
	end

	wire lue_we;
	wire ce_ev_ls, ce_ev_c0, ce_ev_c1, ce_ev_c2, ce_ev_c3, ce_ev_c4;
	wire ce_t1_ls, ce_t1_c0, ce_t1_c1, ce_t1_c2, ce_t1_c3, ce_t1_c4, ce_t1_c5, ce_t1_c6, ce_t1_c7, ce_t1_c8;
	wire ce_dtr_c0, ce_dtr_c1, ce_dtr_c2, ce_dtr_c3, ce_dtr_c4;
	wire ce_zn_c0, ce_zn_c1, ce_zn_c2, ce_zn_c3, ce_zn_c4;
	wire ce_cxn_c0, ce_cxn_c1, ce_cxn_c2, ce_cxn_c3, ce_cxn_c4;
	wire ce_cyn_c0, ce_cyn_c1, ce_cyn_c2, ce_cyn_c3, ce_cyn_c4;
	wire ce_lva_lo0, ce_lva_lo1, ce_lva_hi0, ce_lva_hi1, ce_lva_c21;
	wire st_step1 = (st_cs == STEP) && (sub_st_step == 4'd1);
	wire st_fin1  = (st_cs == FIN)  && (sub_st_fin == 4'd1);
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_luewe (.I0((st_cs == FIN) && (sub_st_fin == 4'd0)), .O(lue_we));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ceevl (.I0((st_cs == LOAD) && (sub_st_load_c == 4'd2)), .O(ce_ev_ls));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ceev0 (.I0((st_cs == LOAD) && (sub_st_load_c == 4'd4)), .O(ce_ev_c0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ceev1 (.I0((st_cs == LOAD) && (sub_st_load_c == 4'd4)), .O(ce_ev_c1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ceev2 (.I0((st_cs == LOAD) && (sub_st_load_c == 4'd4)), .O(ce_ev_c2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ceev3 (.I0((st_cs == LOAD) && (sub_st_load_c == 4'd4)), .O(ce_ev_c3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ceev4 (.I0((st_cs == LOAD) && (sub_st_load_c == 4'd4)), .O(ce_ev_c4));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cet1l (.I0((st_cs == LOAD) && (sub_st_load_c == 4'd8)), .O(ce_t1_ls));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cet10 (.I0((st_cs == LOAD) && (sub_st_load_c == 4'd9)), .O(ce_t1_c0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cet11 (.I0((st_cs == LOAD) && (sub_st_load_c == 4'd9)), .O(ce_t1_c1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cet12 (.I0((st_cs == LOAD) && (sub_st_load_c == 4'd9)), .O(ce_t1_c2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cet13 (.I0((st_cs == LOAD) && (sub_st_load_c == 4'd9)), .O(ce_t1_c3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cet14 (.I0((st_cs == LOAD) && (sub_st_load_c == 4'd9)), .O(ce_t1_c4));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cet15 (.I0((st_cs == LOAD) && (sub_st_load_c == 4'd9)), .O(ce_t1_c5));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cet16 (.I0((st_cs == LOAD) && (sub_st_load_c == 4'd9)), .O(ce_t1_c6));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cet17 (.I0((st_cs == LOAD) && (sub_st_load_c == 4'd9)), .O(ce_t1_c7));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cet18 (.I0((st_cs == LOAD) && (sub_st_load_c == 4'd9)), .O(ce_t1_c8));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cedt0 (.I0((st_cs == STEP) && (sub_st_step == 4'd0)), .O(ce_dtr_c0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cedt1 (.I0((st_cs == STEP) && (sub_st_step == 4'd0)), .O(ce_dtr_c1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cedt2 (.I0((st_cs == STEP) && (sub_st_step == 4'd0)), .O(ce_dtr_c2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cedt3 (.I0((st_cs == STEP) && (sub_st_step == 4'd0)), .O(ce_dtr_c3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cedt4 (.I0((st_cs == STEP) && (sub_st_step == 4'd0)), .O(ce_dtr_c4));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cezn0 (.I0(st_step1), .O(ce_zn_c0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cezn1 (.I0(st_step1), .O(ce_zn_c1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cezn2 (.I0(st_step1), .O(ce_zn_c2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cezn3 (.I0(st_step1), .O(ce_zn_c3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cezn4 (.I0(st_step1), .O(ce_zn_c4));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cecx0 (.I0(st_step1), .O(ce_cxn_c0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cecx1 (.I0(st_step1), .O(ce_cxn_c1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cecx2 (.I0(st_step1), .O(ce_cxn_c2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cecx3 (.I0(st_step1), .O(ce_cxn_c3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cecx4 (.I0(st_step1), .O(ce_cxn_c4));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cecy0 (.I0(st_step1), .O(ce_cyn_c0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cecy1 (.I0(st_step1), .O(ce_cyn_c1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cecy2 (.I0(st_step1), .O(ce_cyn_c2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cecy3 (.I0(st_step1), .O(ce_cyn_c3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cecy4 (.I0(st_step1), .O(ce_cyn_c4));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_celv0 (.I0(st_fin1),  .O(ce_lva_lo0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_celv1 (.I0(st_fin1),  .O(ce_lva_lo1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_celv2 (.I0(st_fin1),  .O(ce_lva_hi0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_celv3 (.I0(st_fin1),  .O(ce_lva_hi1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_celvc (.I0(st_fin1),  .O(ce_lva_c21));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign lue_we = (st_cs == FIN) && (sub_st_fin == 4'd0);
	assign ce_ev_ls = (st_cs == LOAD) && (sub_st_load_b == 4'd2);
	assign ce_ev_c0 = (st_cs == LOAD) && (sub_st_load_b == 4'd4);
	assign ce_ev_c1 = (st_cs == LOAD) && (sub_st_load_b == 4'd4);
	assign ce_ev_c2 = (st_cs == LOAD) && (sub_st_load_b == 4'd4);
	assign ce_ev_c3 = (st_cs == LOAD) && (sub_st_load_b == 4'd4);
	assign ce_ev_c4 = (st_cs == LOAD) && (sub_st_load_b == 4'd4);
	assign ce_t1_ls = (st_cs == LOAD) && (sub_st_load_b == 4'd8);
	assign ce_t1_c0 = (st_cs == LOAD) && (sub_st_load_b == 4'd9);
	assign ce_t1_c1 = (st_cs == LOAD) && (sub_st_load_b == 4'd9);
	assign ce_t1_c2 = (st_cs == LOAD) && (sub_st_load_b == 4'd9);
	assign ce_t1_c3 = (st_cs == LOAD) && (sub_st_load_b == 4'd9);
	assign ce_t1_c4 = (st_cs == LOAD) && (sub_st_load_b == 4'd9);
	assign ce_t1_c5 = (st_cs == LOAD) && (sub_st_load_b == 4'd9);
	assign ce_t1_c6 = (st_cs == LOAD) && (sub_st_load_b == 4'd9);
	assign ce_t1_c7 = (st_cs == LOAD) && (sub_st_load_b == 4'd9);
	assign ce_t1_c8 = (st_cs == LOAD) && (sub_st_load_b == 4'd9);
	assign ce_dtr_c0 = (st_cs == STEP) && (sub_st_step == 4'd0);
	assign ce_dtr_c1 = (st_cs == STEP) && (sub_st_step == 4'd0);
	assign ce_dtr_c2 = (st_cs == STEP) && (sub_st_step == 4'd0);
	assign ce_dtr_c3 = (st_cs == STEP) && (sub_st_step == 4'd0);
	assign ce_dtr_c4 = (st_cs == STEP) && (sub_st_step == 4'd0);
	assign ce_zn_c0 = st_step1;
	assign ce_zn_c1 = st_step1;
	assign ce_zn_c2 = st_step1;
	assign ce_zn_c3 = st_step1;
	assign ce_zn_c4 = st_step1;
	assign ce_cxn_c0 = st_step1;
	assign ce_cxn_c1 = st_step1;
	assign ce_cxn_c2 = st_step1;
	assign ce_cxn_c3 = st_step1;
	assign ce_cxn_c4 = st_step1;
	assign ce_cyn_c0 = st_step1;
	assign ce_cyn_c1 = st_step1;
	assign ce_cyn_c2 = st_step1;
	assign ce_cyn_c3 = st_step1;
	assign ce_cyn_c4 = st_step1;
	assign ce_lva_lo0 = st_fin1;
	assign ce_lva_lo1 = st_fin1;
	assign ce_lva_hi0 = st_fin1;
	assign ce_lva_hi1 = st_fin1;
	assign ce_lva_c21 = st_fin1;
`else
	assign lue_we     = (st == FIN)  && (sub_st_fin == 4'd0)  && en_post_xu22[15];
	assign ce_ev_ls   = (st == LOAD) && (sub_st_load_c == 4'd2) && en_post_xu23[0];
	assign ce_ev_c0   = (st == LOAD) && (sub_st_load_c == 4'd4) && en_post_xu23[1];
	assign ce_ev_c1   = (st == LOAD) && (sub_st_load_c == 4'd4) && en_post_xu23[2];
	assign ce_ev_c2   = (st == LOAD) && (sub_st_load_c == 4'd4) && en_post_xu23[3];
	assign ce_ev_c3   = (st == LOAD) && (sub_st_load_c == 4'd4) && en_post_xu23[4];
	assign ce_ev_c4   = (st == LOAD) && (sub_st_load_c == 4'd4) && en_post_xu23[5];
	assign ce_t1_ls   = (st == LOAD) && (sub_st_load_c == 4'd8) && en_post_xu23[6];
	assign ce_t1_c0   = (st == LOAD) && (sub_st_load_c == 4'd9) && en_post_xu23[7];
	assign ce_t1_c1   = (st == LOAD) && (sub_st_load_c == 4'd9) && en_post_xu23[8];
	assign ce_t1_c2   = (st == LOAD) && (sub_st_load_c == 4'd9) && en_post_xu23[9];
	assign ce_t1_c3   = (st == LOAD) && (sub_st_load_c == 4'd9) && en_post_xu23[10];
	assign ce_t1_c4   = (st == LOAD) && (sub_st_load_c == 4'd9) && en_post_xu23[11];
	assign ce_t1_c5   = (st == LOAD) && (sub_st_load_c == 4'd9) && en_post_xu23[12];
	assign ce_t1_c6   = (st == LOAD) && (sub_st_load_c == 4'd9) && en_post_xu23[13];
	assign ce_t1_c7   = (st == LOAD) && (sub_st_load_c == 4'd9) && en_post_xu23[14];
	assign ce_t1_c8   = (st == LOAD) && (sub_st_load_c == 4'd9) && en_post_xu23[15];
	assign ce_dtr_c0  = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu24[0];
	assign ce_dtr_c1  = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu24[1];
	assign ce_dtr_c2  = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu24[2];
	assign ce_dtr_c3  = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu24[3];
	assign ce_dtr_c4  = (st == STEP) && (sub_st_step == 4'd0) && en_post_xu24[4];
	assign ce_zn_c0   = st_step1 && en_post_xu24[5];
	assign ce_zn_c1   = st_step1 && en_post_xu24[6];
	assign ce_zn_c2   = st_step1 && en_post_xu24[7];
	assign ce_zn_c3   = st_step1 && en_post_xu24[8];
	assign ce_zn_c4   = st_step1 && en_post_xu24[9];
	assign ce_cxn_c0  = st_step1 && en_post_xu24[10];
	assign ce_cxn_c1  = st_step1 && en_post_xu24[11];
	assign ce_cxn_c2  = st_step1 && en_post_xu24[12];
	assign ce_cxn_c3  = st_step1 && en_post_xu24[13];
	assign ce_cxn_c4  = st_step1 && en_post_xu24[14];
	assign ce_cyn_c0  = st_step1 && en_post_xu24[15];
	assign ce_cyn_c1  = st_step1 && en_post_xu25[0];
	assign ce_cyn_c2  = st_step1 && en_post_xu25[1];
	assign ce_cyn_c3  = st_step1 && en_post_xu25[2];
	assign ce_cyn_c4  = st_step1 && en_post_xu25[3];
	assign ce_lva_lo0 = st_fin1  && en_post_xu25[4];
	assign ce_lva_lo1 = st_fin1  && en_post_xu25[5];
	assign ce_lva_hi0 = st_fin1  && en_post_xu25[6];
	assign ce_lva_hi1 = st_fin1  && en_post_xu25[7];
	assign ce_lva_c21 = st_fin1  && en_post_xu25[8];
`endif


	wire tsh_ge40 = !tsh_r[11] && ((|tsh_r[10:6]) || (tsh_r[5] && (tsh_r[4] || tsh_r[3])));
	always @(posedge clk) begin
		if (ce_ev_ls) begin
			ls_ev_0_r <= ls_ev;
			ls_ev_1_r <= ls_ev;
			ls_ev_2_r <= ls_ev;
		end
		if (ce_ev_c0) begin
			ev_lo_r  <= ev_lo;
			ev_c13_r <= ev_c13;
			ev_c26_0_r <= ev_c26_0;
			ev_c26_1_r <= ev_c26_1;
		end
		if (ce_ev_c1) ev_m0_r  <= ev_m0;
		if (ce_ev_c2) ev_m1_r  <= ev_m1;
		if (ce_ev_c3) ev_hi0_r <= ev_hi0;
		if (ce_ev_c4) ev_hi1_r <= ev_hi1;
		if (ce_t1_ls) begin
			ls_t1_0_r  <= ls_t1;
			ls_t1_1_r  <= ls_t1;
			ls_t1_1_ra <= ls_t1;
			ls_t1_1_rb <= ls_t1;
			ls_t1_1_rc <= ls_t1;
			ls_t1_2_r  <= ls_t1;
		end
		if (ce_t1_c0) begin
			t1_lo_r    <= t1_lo;
			t1_c8_r    <= t1_c8;
			t1_c16_0_r <= t1_c16_0;
			t1_c16_1_r <= t1_c16_1;
			t1_c24_0_r <= t1_c24_0;
			t1_c24_1_r <= t1_c24_1;
			t1_c32_0_r <= t1_c32_0;
			t1_c32_1_r <= t1_c32_1;
		end
		if (ce_t1_c1) t1_s8_0_r  <= t1_s8_0;
		if (ce_t1_c2) t1_s8_1_r  <= t1_s8_1;
		if (ce_t1_c3) t1_s16_0_r <= t1_s16_0;
		if (ce_t1_c4) t1_s16_1_r <= t1_s16_1;
		if (ce_t1_c5) t1_s24_0_r <= t1_s24_0;
		if (ce_t1_c6) t1_s24_1_r <= t1_s24_1;
		if (ce_t1_c7) t1_hi_0_r  <= t1_hi_0;
		if (ce_t1_c8) t1_hi_1_r  <= t1_hi_1;
		if (ce_dtr_c0) begin
			dtr_lo_r    <= dtr_lo;
			dtr_b13_r   <= dtr_b13;
			dtr_b24_0_r <= dtr_b24_0;
			dtr_b24_1_r <= dtr_b24_1;
		end
		if (ce_dtr_c1) dtr_m0_r  <= dtr_m0;
		if (ce_dtr_c2) dtr_m1_r  <= dtr_m1;
		if (ce_dtr_c3) dtr_hi0_r <= dtr_hi0;
		if (ce_dtr_c4) dtr_hi1_r <= dtr_hi1;
		if (ce_zn_c0) begin
			zn_lo_r    <= zn_lo;
			zn_c14_r   <= zn_c14;
			zn_c28_0_r <= zn_c28_0;
			zn_c28_1_r <= zn_c28_1;
		end
		if (ce_zn_c1) zn_m0_r  <= zn_m0;
		if (ce_zn_c2) zn_m1_r  <= zn_m1;
		if (ce_zn_c3) zn_hi0_r <= zn_hi0;
		if (ce_zn_c4) zn_hi1_r <= zn_hi1;
		if (ce_cxn_c0) begin
			cxn_lo_r    <= cxn_lo;
			cxn_c12_r   <= cxn_c12; cxn_c12_ra <= cxn_c12; cxn_c12_rb <= cxn_c12; cxn_c12_rc <= cxn_c12;
			cxn_c24_0_r <= cxn_c24_0;
			cxn_c24_1_r <= cxn_c24_1;
		end
		if (ce_cxn_c1) cxn_m0_r  <= cxn_m0;
		if (ce_cxn_c2) cxn_m1_r  <= cxn_m1;
		if (ce_cxn_c3) cxn_hi0_r <= cxn_hi0;
		if (ce_cxn_c4) cxn_hi1_r <= cxn_hi1;
		if (ce_cyn_c0) begin
			cyn_lo_r    <= cyn_lo;
			cyn_c12_r   <= cyn_c12; cyn_c12_ra <= cyn_c12; cyn_c12_rb <= cyn_c12; cyn_c12_rc <= cyn_c12;
			cyn_c24_0_r <= cyn_c24_0;
			cyn_c24_1_r <= cyn_c24_1;
		end
		if (ce_cyn_c1) cyn_m0_r  <= cyn_m0;
		if (ce_cyn_c2) cyn_m1_r  <= cyn_m1;
		if (ce_cyn_c3) cyn_hi0_r <= cyn_hi0;
		if (ce_cyn_c4) cyn_hi1_r <= cyn_hi1;
		if (ce_lva_lo0) lva_lo_r[10:0]  <= lva_lo[10:0];
		if (ce_lva_lo1) lva_lo_r[20:11] <= lva_lo[20:11];
		if (ce_lva_c21) begin
			lva_c21_r <= lva_c21; lva_c21_r0 <= lva_c21; lva_c21_r1 <= lva_c21; lva_c21_r2 <= lva_c21;
		end
		if (ce_lva_hi0) lva_hi0_r       <= lva_hi0;
		if (ce_lva_hi1) lva_hi1_r       <= lva_hi1;
	end

	wire l_ready_a, l_ready_b;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lrdya (.I0(l_ready), .O(l_ready_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lrdyb (.I0(l_ready), .O(l_ready_b));
`else
	assign l_ready_a = l_ready;
	assign l_ready_b = l_ready;
`endif
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st <= IDLE;
			st_cs <= IDLE;
			st_g <= IDLE;
			st_d <= IDLE;
			st_d_b <= IDLE;
			st_d_c <= IDLE;
			st_d_d <= IDLE;
			st_d_step <= IDLE;
			st_d_st <= IDLE;
			st_d_f2 <= IDLE;
			st_d_f3 <= IDLE;
			st_d_f4 <= IDLE;
			st_d_f5 <= IDLE;
			st_d_st2 <= IDLE;
			st_d_step2 <= IDLE;
			nsteps_m1_r <= 6'd29;
			st_idle_rep <= {NPHYS{1'b1}};
			sub_st <= 4'd0;
			sub_st_load <= 4'd0;
			sub_st_load_b <= 4'd0;
			sub_st_load_c <= 4'd0;
			sub_st_step <= 4'd0;
			sub_st_step_b <= 4'd0;
			sub_st_fin <= 4'd0;
			sub_st_fin_b <= 4'd0;
			sub_st_fin_c <= 4'd0;
			li <= {LW{1'b0}};
			li_rq_0 <= {LW{1'b0}};
			li_rq_1 <= {LW{1'b0}};
			li_lx_b0_r <= {LW{1'b0}};
			li_lx_b1_r <= {LW{1'b0}};
			li_lx_b2_r <= {LW{1'b0}};
			li_lx_b3_r <= {LW{1'b0}};
			after_q_0 <= {LW{1'b0}};
			after_q_1 <= {LW{1'b0}};
			after_q_2 <= {LW{1'b0}};
			after_q_3 <= {LW{1'b0}};
			after_nz_q <= 1'b0;
			t0_zero_a <= 1'b0;
			t0_zero_b <= 1'b0;
			t0_zero_c <= 1'b0;
			step <= 6'd0;
			step_cordic <= 6'd0;
			step_tab <= 6'd0;
			ph <= 1'b0;
			load_go_step_r <= 1'b0;
			fr_q4_r <= 4'd0;
			fbit_r <= 1'b0;
			stk <= 1'b0;
			sres <= 1'b0;
			ex <= 12'sd0;
			exab_r <= 24'd0;
			ex_l_r <= 12'sd0;
			step_is_last_r <= 1'b0;
			qneg <= 1'b0;
			tp0_r <= 41'd0;
			tp1_r <= 41'd0;
			tp2_r <= 41'd0;
			tp3_r <= 32'd0;
			tp2_rr <= 41'd0;
			tp_s0_r <= 83'd0;
			tp_r <= 83'd0;
`ifdef SYNTH_KINTEX7
			p00_r <= 41'd0;
			p01_r <= 41'd0;
			p02_r <= 32'd0;
			p10_r <= 35'd0;
			p11_r <= 35'd0;
			p12_r <= 26'd0;
			psum0_r <= 84'd0;
			psum1_r <= 84'd0;
`elsif SYNTH_KINTEX_ULTRASCALE
			p00_r <= 41'd0;
			p01_r <= 41'd0;
			p02_r <= 32'd0;
			p10_r <= 35'd0;
			p11_r <= 35'd0;
			p12_r <= 26'd0;
			psum0_r <= 84'd0;
			psum1_r <= 84'd0;
`else
			csa_s_r <= 84'd0;
			csa_c_r <= 84'd0;
			prod_lo_r <= 28'd0;
			prod_m0_r <= 28'd0;
			prod_m1_r <= 28'd0;
			prod_hi0_r <= 28'd0;
			prod_hi1_r <= 28'd0;
			prod_c28_r0 <= 1'b0;
			prod_c28_r1 <= 1'b0;
			prod_c28_r2 <= 1'b0;
			prod_c28_r3 <= 1'b0;
			prod_c28_rc <= 1'b0;
			prod_c56_0_r <= 1'b0;
			prod_c56_1_r <= 1'b0;
`endif
			prod_r <= 84'd0;
			lue_r <= 11'd0;
			ns_r <= 1'b0;
			nst_r <= 1'b0;
			nz_r <= 1'b0;
			ne_r <= 12'd0;
			np_r <= 6'd0;
			nsh_r <= 6'd0;
			ne127_r <= 12'd0;
			fin_cy_z0_r <= 1'b0;
			fin_cy_z1_r <= 1'b0;
			fin_fr_z_r <= 1'b0;
			fin_rem_nz0_r <= 1'b0;
			fin_rem_nz1_r <= 1'b0;
			fin_cy_le0_r <= 1'b0;
			fin_lv_z_r <= 1'b0;
			fin_rem_nz_r <= 1'b0;
			fin_rem_or_stk_r <= 1'b0;
			nr_ep1_r <= 12'd0;
			nr_up_r <= 1'b0;
			nr_carry_r <= 1'b0;
		end else begin
			tp0_r <= tp0;
			tp1_r <= tp1;
			tp2_r <= tp2;
			tp3_r <= tp3;
			tp2_rr <= tp2_r;
			tp_s0_r <= tp_s0;
			tp_r <= tp;
`ifdef SYNTH_KINTEX7
			p00_r <= p00;
			p01_r <= p01;
			p02_r <= p02;
			p10_r <= p10;
			p11_r <= p11;
			p12_r <= p12;
			psum0_r <= psum0;
			psum1_r <= psum1;
`elsif SYNTH_KINTEX_ULTRASCALE
			p00_r <= p00;
			p01_r <= p01;
			p02_r <= p02;
			p10_r <= p10;
			p11_r <= p11;
			p12_r <= p12;
			psum0_r <= psum0;
			psum1_r <= psum1;
`else
			csa_s_r <= csa_s_w;
			csa_c_r <= csa_c_w;
			prod_lo_r <= prod_lo_w;
			prod_m0_r <= prod_m0_w;
			prod_m1_r <= prod_m1_w;
			prod_hi0_r <= prod_hi0_w;
			prod_hi1_r <= prod_hi1_w;
			prod_c28_r0 <= prod_c28_w;
			prod_c28_r1 <= prod_c28_w;
			prod_c28_r2 <= prod_c28_w;
			prod_c28_r3 <= prod_c28_w;
			prod_c28_rc <= prod_c28_w;
			prod_c56_0_r <= prod_c56_0_w;
			prod_c56_1_r <= prod_c56_1_w;
`endif
			prod_r <= prod;
			if (fr_q4_ce)
				fr_q4_r <= fr_q4_comb;
			if (st_d_b == STEP) begin
				if (step_end_b3) begin
					sub_st       <= 4'd0;
					sub_st_fin   <= 4'd0;
					sub_st_fin_b <= 4'd0;
					sub_st_fin_c <= 4'd0;
				end else begin
					sub_st       <= sub_st1;
					sub_st_fin   <= sub_st_fin1;
					sub_st_fin_b <= sub_st_fin1;
					sub_st_fin_c <= sub_st_fin1;
				end
			end
			if (st_d_step == STEP && step_end_b2) begin
				step_cordic <= step_last ? 6'd0 : step1;
				step_tab    <= step_last_tab ? 6'd0 : step1;
			end
			if (idle_mine_b) begin
				sub_st_load <= 4'd0;
				sub_st_load_b <= 4'd0;
				sub_st_load_c <= 4'd0;
				sub_st_fin <= 4'd0;
				sub_st_fin_b <= 4'd0;
				sub_st_fin_c <= 4'd0;
			end
			if (idle_mine_c && (first != NPHYS[LW:0])) begin
				li <= first_x_b0[LW-1:0];
				li_rq_0 <= first_x_b1[LW-1:0];
				li_rq_1 <= first_x_b2[LW-1:0];
				li_lx_b0_r <= first_x_b0[LW-1:0];
				li_lx_b1_r <= first_x_b1[LW-1:0];
				li_lx_b2_r <= first_x_b2[LW-1:0];
				li_lx_b3_r <= first_x_b3[LW-1:0];
			end
			if (st_d == IDLE) begin
			if (mine) begin
				st_idle_rep <= {NPHYS{1'b0}};
				sub_st <= 4'd0;
				sub_st_step <= 4'd0;
				sub_st_step_b <= 4'd0;
				if (first == NPHYS[LW:0]) begin
					st <= RET;
					st_cs <= RET;
					st_g <= RET;
					st_d <= RET;
					st_d_b <= RET;
					st_d_c <= RET;
					st_d_d <= RET;
					st_d_step <= RET;
					st_d_st <= RET;
					st_d_f2 <= RET;
					st_d_f3 <= RET;
					st_d_f4 <= RET;
					st_d_f5 <= RET;
					st_d_st2 <= RET;
					st_d_step2 <= RET;
				end else begin
					st <= LOAD;
					st_cs <= LOAD;
					st_g <= LOAD;
					st_d <= LOAD;
					st_d_b <= LOAD;
					st_d_c <= LOAD;
					st_d_d <= LOAD;
					st_d_step <= LOAD;
					st_d_st <= LOAD;
					st_d_f2 <= LOAD;
					st_d_f3 <= LOAD;
					st_d_f4 <= LOAD;
					st_d_f5 <= LOAD;
					st_d_st2 <= LOAD;
					st_d_step2 <= LOAD;
				end
			end
			end else if (st_d_b == LOAD) begin
				sub_st <= sub_st1;
				sub_st_load <= sub_st_load1;
				sub_st_load_b <= sub_st_load1;
				sub_st_load_c <= sub_st_load1;
				sub_st_step <= sub_st_step1;
				sub_st_fin <= sub_st_fin1;
				sub_st_fin_b <= sub_st_fin1;
				sub_st_fin_c <= sub_st_fin1;
				case (sub_st_load)
				4'd0, 4'd1, 4'd3, 4'd4, 4'd5, 4'd6, 4'd7, 4'd8: ;
				4'd2: begin
					after_nz_q <= after_nz;
					after_q_0 <= ~after_rev_n;
					after_q_1 <= ~after_rev_n;
					after_q_2 <= ~after_rev_n;
					after_q_3 <= ~after_rev_n;
				end
				4'd9: begin
					ex_l_r <= ex_l;
				end
				4'd10: ;
				4'd11: begin
					load_go_step_r <= load_go_step_w;
				end
				default: begin
					sub_st <= 4'd0;
					sub_st_load <= 4'd0;
					sub_st_step <= 4'd0;
					sub_st_step_b <= 4'd0;
					sub_st_fin <= 4'd0;
					step <= 6'd0;
					step_is_last_r <= 1'b0;
					ph <= 1'b0;
				end
				endcase
				if (sub_st_load_c == 4'd8) begin
					exab_r <= exab;
					t0_zero_a <= tsh_ge40;
					t0_zero_b <= tsh_ge40;
					t0_zero_c <= tsh_ge40;
				end
			end else if (st_d_c == STEP) begin
				sub_st_step <= sub_st_step1;
				sub_st_step_b <= sub_st_step1;
				step_is_last_r <= (step_cnt_b == nsteps_m1_r);
				case (sub_st_step)
				4'd0, 4'd1, 4'd2, 4'd3, 4'd4, 4'd6: ;
				4'd5: fbit_r <= fr_q4_r[step_fbit_lo[1:0]];
				default: begin
					sub_st_step <= 4'd0;
					step          <= step_last ? 6'd0 : step1;
					if (step_last_ctl_a && rop_is_rsq_r && !ph_step) begin
						/* 2^57 / t: t = the root (30 bits). */
						ph <= 1'b1;
						nsteps_m1_r <= 6'd28;
						stk <= strl34_snext_stk ? (srem != 34'd0) : (strl_r[33:0] != 34'd0);
					end
				end
				endcase
			end else if (st_d_d == FIN) begin
				sub_st <= sub_st1;
				sub_st_fin <= sub_st_fin1;
				sub_st_fin_b <= sub_st_fin1;
				sub_st_fin_c <= sub_st_fin1;
				if (sub_st_fin >= 4'd9) begin
					sub_st <= 4'd0;
					sub_st_load <= 4'd0;
					sub_st_step <= 4'd0;
					sub_st_step_b <= 4'd0;
					sub_st_fin <= 4'd0;
				end
			end else if (st_d_st == STORE) begin
				/* The result of FIN is in res: store it, next lane. */
				sub_st <= 4'd0;
				sub_st_load <= 4'd0;
				sub_st_load_b <= 4'd0;
				sub_st_load_c <= 4'd0;
				sub_st_step <= 4'd0;
				sub_st_step_b <= 4'd0;
				sub_st_fin <= 4'd0;
				sub_st_fin_b <= 4'd0;
				sub_st_fin_c <= 4'd0;
				if (!after_nz_q) begin
					st <= RET;
					st_cs <= RET;
					st_g <= RET;
					st_d <= RET;
					st_d_b <= RET;
				end else begin
					li <= after_q_0;
					li_rq_0 <= after_q_0;
					li_rq_1 <= after_q_0;
					st <= LOAD;
					st_cs <= LOAD;
					st_g <= LOAD;
					st_d <= LOAD;
					st_d_b <= LOAD;
				end
			end else begin
				if (l_ready_a) begin
					st <= IDLE;
					st_cs <= IDLE;
					st_g <= IDLE;
				end
				if (l_ready_b) begin
					st_d <= IDLE;
					st_d_b <= IDLE;
					st_d_c <= IDLE;
					st_d_d <= IDLE;
					st_d_step <= IDLE;
					st_d_st <= IDLE;
					st_d_f2 <= IDLE;
					st_d_f3 <= IDLE;
					st_d_f4 <= IDLE;
					st_d_f5 <= IDLE;
					st_d_st2 <= IDLE;
					st_d_step2 <= IDLE;
					st_idle_rep <= {NPHYS{1'b1}};
				end
			end
			if (st_d_st2 == STORE) begin
				st_d_c <= after_nz_q ? LOAD : RET;
				st_d_d <= after_nz_q ? LOAD : RET;
				st_d_step <= after_nz_q ? LOAD : RET;
				st_d_st <= after_nz_q ? LOAD : RET;
				st_d_f2 <= after_nz_q ? LOAD : RET;
			end
			if (st_d_step2 == STORE) begin
				st_d_f3 <= after_nz_q ? LOAD : RET;
				st_d_f4 <= after_nz_q ? LOAD : RET;
				st_d_f5 <= after_nz_q ? LOAD : RET;
				st_d_st2 <= after_nz_q ? LOAD : RET;
				st_d_step2 <= after_nz_q ? LOAD : RET;
			end
			if (xu_step_fin_0) begin
				st <= FIN;
				st_cs <= FIN;
				st_g <= FIN;
				st_d <= FIN;
				st_d_b <= FIN;
			end
			if (xu_step_fin_1) begin
				st_d_c <= FIN;
				st_d_d <= FIN;
				st_d_step <= FIN;
				st_d_st <= FIN;
				st_d_f2 <= FIN;
			end
			if (xu_step_fin_2) begin
				st_d_f3 <= FIN;
				st_d_f4 <= FIN;
				st_d_f5 <= FIN;
				st_d_st2 <= FIN;
				st_d_step2 <= FIN;
			end
			if ((st_d_step == STEP) && (sub_st_step_b >= 4'd7))
				sub_st_step_b <= 4'd0;
			if (st_d_f2 == FIN) begin
				case (sub_st_fin_c)
				4'd0: begin
					if (lue_we) lue_r <= lue;
					fin_cy_z0_r <= (cy[17:0] == 18'd0);
					fin_cy_z1_r <= (cy[34:18] == 17'd0);
					fin_fr_z_r <= (fr == 30'd0);
					fin_rem_nz0_r <= (rem[16:0] != 17'd0);
					fin_rem_nz1_r <= (rem[33:17] != 17'd0);
				end
				4'd1: begin
					fin_cy_le0_r <= cy[35] || (fin_cy_z0_r && fin_cy_z1_r);
					fin_lv_z_r <= fin_fr_z_r && (lue_r == 11'd0);
					fin_rem_nz_r <= fin_rem_nz0_r || fin_rem_nz1_r;
					fin_rem_or_stk_r <= fin_rem_nz0_r || fin_rem_nz1_r || stk;
				end
				default: ;
				endcase
			end
			if (st_d_f4 == FIN) begin
				case (sub_st_fin_c)
				4'd3: begin
					ns_r <= ns;
					nst_r <= nst;
					nz_r <= nz;
					ne_r <= ne;
				end
				4'd4: np_r <= np;
				4'd5: begin
					nsh_r <= nsh;
					ne127_r <= ne127;
				end
				default: ;
				endcase
			end
			if ((st_d_f5 == FIN) && (sub_st_fin_b >= 4'd9)) begin
				sub_st_load_b <= 4'd0;
				sub_st_load_c <= 4'd0;
				sub_st_fin_b <= 4'd0;
				sub_st_fin_c <= 4'd0;
			end
			if ((st_d_f5 == FIN) && (sub_st_fin_c == 4'd7)) begin
				nr_ep1_r <= nr_ep1_d;
				nr_up_r <= nr_up_d;
				nr_carry_r <= nr_carry_d;
			end
			if ((st_d_f3 == FIN) && (sub_st_fin_b >= 4'd9)) begin
				st_cs <= STORE;
				st_g <= STORE;
				st_d_b <= STORE;
				st_d_c <= STORE;
				st_d_d <= STORE;
			end
			if (xu_load_go_ex) begin
				sub_st_load_b <= 4'd0;
				sub_st_load_c <= 4'd0;
				sub_st_fin_b <= 4'd0;
				sub_st_fin_c <= 4'd0;
				ex <= ex_l_r;
				qneg <= tt_r[39];
			end
			if (xu_load_go_0) begin
				nsteps_m1_r <= nsteps_init_r;
				stk <= 1'b0;
				sres <= !load_go_step_r;
				st <= load_go_step_r ? STEP : FIN;
				st_d <= load_go_step_r ? STEP : FIN;
				st_cs <= load_go_step_r ? STEP : FIN;
				st_g <= load_go_step_r ? STEP : FIN;
				st_d_b <= load_go_step_r ? STEP : FIN;
			end
			if (xu_load_go_1) begin
				step_cordic <= 6'd0;
				step_tab <= 6'd0;
				st_d_c <= load_go_step_r ? STEP : FIN;
				st_d_d <= load_go_step_r ? STEP : FIN;
				st_d_step <= load_go_step_r ? STEP : FIN;
				st_d_st <= load_go_step_r ? STEP : FIN;
				st_d_f2 <= load_go_step_r ? STEP : FIN;
			end
			if (xu_load_go_2) begin
				st_d_f3 <= load_go_step_r ? STEP : FIN;
				st_d_f4 <= load_go_step_r ? STEP : FIN;
				st_d_f5 <= load_go_step_r ? STEP : FIN;
				st_d_st2 <= load_go_step_r ? STEP : FIN;
				st_d_step2 <= load_go_step_r ? STEP : FIN;
			end
			if ((st_d_f5 == FIN) && (sub_st_fin >= 4'd9)) begin
				st <= STORE;
				st_d <= STORE;
				st_d_step <= STORE;
				st_d_st <= STORE;
				st_d_f2 <= STORE;
				st_d_f3 <= STORE;
			end
			if ((st_d_f4 == FIN) && (sub_st_fin >= 4'd9)) begin
				st_d_f4 <= STORE;
				st_d_f5 <= STORE;
				st_d_st2 <= STORE;
				st_d_step2 <= STORE;
			end
		end
	end

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			step_cnt <= 6'd0;
		end else begin
			case (st_d_step)
			LOAD: case (sub_st_load_b)
				4'd0, 4'd1, 4'd2, 4'd3, 4'd4, 4'd5, 4'd6, 4'd7, 4'd8, 4'd9, 4'd10, 4'd11: ;
				default: step_cnt <= 6'd0;
			endcase
			STEP: case (sub_st_step)
				4'd0, 4'd1, 4'd2, 4'd3, 4'd4, 4'd5, 4'd6: ;
				default: step_cnt <= step_last ? 6'd0 : step1;
			endcase
			default: ;
			endcase
		end
	end
	(* dont_touch = "true" *) wire step_b_clr = (st_d_step == LOAD) && (sub_st_load_b >= 4'd12);
	(* dont_touch = "true" *) wire step_b_inc = (st_d_step == STEP) && (sub_st_step >= 4'd7);
	always @(posedge clk or posedge rst_p) begin
		if (rst_p)
			step_cnt_b <= 6'd0;
		else if (step_b_clr)
			step_cnt_b <= 6'd0;
		else if (step_b_inc)
			step_cnt_b <= step_last ? 6'd0 : step1;
	end

	wire l_valid_buf;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lvbuf (.I0(st == RET), .O(l_valid_buf));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign l_valid_buf = st == RET;
`else
	assign l_valid_buf = (st == RET) && en_post_xu25[9];
`endif

	assign l_valid = l_valid_buf;
	assign l_warp = rwarp;
	assign l_grp = rgrp;
	assign l_rd = rrd;
	assign l_data = rq;
	assign l_lanes = rmask;
	assign l_wr = 1'b1;
	assign l_last = rlast;
	assign l_sbe = rsbe;
	assign l_cls = ATG_CLS_X;

`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
	wire unused_xu_asic = &{1'b0, lm_we_lo, lm_we_hi, sh1_we_a, cordic_we_z_hi, ls_t1_1_r,
		en_post_xu27, en_post_xu28[5:0], en_post_xu32[15:12], en_post_xu33[15:8],
		en_post_xu37[15:13], en_post_xu37[9], en_post_xu38[15:10]};
`endif
	wire unused_ok = &{1'b0, x_pc, x_b, x_c, x_mask[2*NPHYS-1:NPHYS], x_info, x_uop,
		snext, prod_r, tp_r[82:40], tps[82:40], y[41], esh_r[10:4], carry_unused[27],
		sub_st_co_unused, step_end, nr_ep1_co_unused, nr_mp1_r[23], nw_r[40], nw_r[15:0],
		unused_np_msb, step_fbit_hi, step_fbit_lo[5], after, (NWARPS != 0)};
endmodule

module atg_su_xu_sh #(
	parameter W = 32,
	parameter SW = 5,
	parameter DIR = 0
) (
	input wire clk,
	input wire rst_n,
	input wire [W-1:0] a,
	input wire [SW-1:0] amt,
	input wire left,
	input wire arith,
	output wire [W-1:0] y
);
	/* verilator lint_off UNUSEDSIGNAL */
	wire unused_sh_clk_rst = clk & rst_n;
	/* verilator lint_on UNUSEDSIGNAL */
`ifdef SYNTH_KINTEX7
	localparam integer NGRP = (W + 7) / 8;
	wire fill_raw = ((DIR == 1) ? arith : (!left && arith)) ? a[W-1] : 1'b0;
	/* verilator lint_off UNOPTFLAT */
	wire [W-1:0] stg [0:SW];
	/* verilator lint_on UNOPTFLAT */
	assign stg[0] = a;
	genvar k, g, b;
	generate
		for (k = 0; k < SW; k = k + 1) begin : g_st
			localparam integer ST = (k == 0) ? 1 : (k == 1) ? 2 : (k == 2) ? 4 : (k == 3) ? 8 :
				(k == 4) ? 16 : (k == 5) ? 32 : (k == 6) ? 64 : 128;
			wire left_stg, fill_stg;
			if (DIR == 0) begin : g_lstg
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lstg (.I0(left), .O(left_stg));
			end else begin : g_nlstg
				assign left_stg = 1'b0;
			end
			if (DIR != 2) begin : g_fstg
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fstg (.I0(fill_raw), .O(fill_stg));
			end else begin : g_nfstg
				assign fill_stg = 1'b0;
			end
			for (g = 0; g < NGRP; g = g + 1) begin : g_grp
				localparam integer LO = g * 8;
				localparam integer HI = ((LO + 8) < W) ? (LO + 8) : W;
				wire amt_g, left_g, fill_g;
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_amg (.I0(amt[k]), .O(amt_g));
				if (DIR == 0) begin : g_lg
					(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lfg (.I0(left_stg), .O(left_g));
				end else begin : g_nlg
					assign left_g = 1'b0;
				end
				if (DIR != 2) begin : g_fg
					(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_flg (.I0(fill_stg), .O(fill_g));
				end else begin : g_nfg
					assign fill_g = 1'b0;
				end
				for (b = LO; b < HI; b = b + 1) begin : g_bit
					wire lval, rval;
					if (DIR != 1) begin : g_l
						if (b >= ST) begin : g_in
							assign lval = stg[k][b - ST];
						end else begin : g_out
							assign lval = 1'b0;
						end
					end else begin : g_nl
						assign lval = 1'b0;
					end
					if (DIR != 2) begin : g_r
						if ((b + ST) < W) begin : g_in
							assign rval = stg[k][b + ST];
						end else begin : g_out
							assign rval = fill_g;
						end
					end else begin : g_nr
						assign rval = 1'b0;
					end
					if (DIR == 1) begin : g_o1
						assign stg[k + 1][b] = amt_g ? rval : stg[k][b];
					end else if (DIR == 2) begin : g_o2
						assign stg[k + 1][b] = amt_g ? lval : stg[k][b];
					end else begin : g_o0
						assign stg[k + 1][b] = amt_g ? (left_g ? lval : rval) : stg[k][b];
					end
				end
			end
		end
	endgenerate
	assign y = stg[SW];
`elsif SYNTH_KINTEX_ULTRASCALE
	localparam integer NGRP = (W + 7) / 8;
	wire fill_raw = ((DIR == 1) ? arith : (!left && arith)) ? a[W-1] : 1'b0;
	/* verilator lint_off UNOPTFLAT */
	wire [W-1:0] stg [0:SW];
	/* verilator lint_on UNOPTFLAT */
	assign stg[0] = a;
	genvar k, g, b;
	generate
		for (k = 0; k < SW; k = k + 1) begin : g_st
			localparam integer ST = (k == 0) ? 1 : (k == 1) ? 2 : (k == 2) ? 4 : (k == 3) ? 8 :
				(k == 4) ? 16 : (k == 5) ? 32 : (k == 6) ? 64 : 128;
			wire left_stg, fill_stg;
			if (DIR == 0) begin : g_lstg
				assign left_stg = left;
			end else begin : g_nlstg
				assign left_stg = 1'b0;
			end
			if (DIR != 2) begin : g_fstg
				assign fill_stg = fill_raw;
			end else begin : g_nfstg
				assign fill_stg = 1'b0;
			end
			for (g = 0; g < NGRP; g = g + 1) begin : g_grp
				localparam integer LO = g * 8;
				localparam integer HI = ((LO + 8) < W) ? (LO + 8) : W;
				wire amt_g, left_g, fill_g;
				assign amt_g = amt[k];
				if (DIR == 0) begin : g_lg
					assign left_g = left_stg;
				end else begin : g_nlg
					assign left_g = 1'b0;
				end
				if (DIR != 2) begin : g_fg
					assign fill_g = fill_stg;
				end else begin : g_nfg
					assign fill_g = 1'b0;
				end
				for (b = LO; b < HI; b = b + 1) begin : g_bit
					wire lval, rval;
					if (DIR != 1) begin : g_l
						if (b >= ST) begin : g_in
							assign lval = stg[k][b - ST];
						end else begin : g_out
							assign lval = 1'b0;
						end
					end else begin : g_nl
						assign lval = 1'b0;
					end
					if (DIR != 2) begin : g_r
						if ((b + ST) < W) begin : g_in
							assign rval = stg[k][b + ST];
						end else begin : g_out
							assign rval = fill_g;
						end
					end else begin : g_nr
						assign rval = 1'b0;
					end
					if (DIR == 1) begin : g_o1
						assign stg[k + 1][b] = amt_g ? rval : stg[k][b];
					end else if (DIR == 2) begin : g_o2
						assign stg[k + 1][b] = amt_g ? lval : stg[k][b];
					end else begin : g_o0
						assign stg[k + 1][b] = amt_g ? (left_g ? lval : rval) : stg[k][b];
					end
				end
			end
		end
	endgenerate
	assign y = stg[SW];
`else
	/* ASIC <= 12 cmos3 radix-8 tree barrel shifter, <= 8 loads per control signal. */
	localparam integer NGRP = (W + 7) / 8;
	localparam integer SW_P = (SW >= 9) ? SW : 9;
	wire rst_p = !rst_n;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NGRP-1:0] en_sh0, en_sh1, en_sh2;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			en_sh0 <= {NGRP{1'b0}};
			en_sh1 <= {NGRP{1'b0}};
			en_sh2 <= {NGRP{1'b0}};
		end else begin
			en_sh0 <= {NGRP{1'b1}};
			en_sh1 <= {NGRP{1'b1}};
			en_sh2 <= {NGRP{1'b1}};
		end
	end
	wire [SW_P-1:0] amt_p = {{(SW_P - SW){1'b0}}, amt};
	wire fill_raw = ((DIR == 1) ? arith : (!left && arith)) ? a[W-1] : 1'b0;
	wire [W-1:0] r1, l1;
	genvar gg, gb, gj;
	generate
		if (DIR != 2) begin : g_rsh_asic
			wire [W-1:0] r0;
			for (gg = 0; gg < NGRP; gg = gg + 1) begin : g_rg0
				localparam integer LO = gg * 8;
				localparam integer HI = ((LO + 8) < W) ? (LO + 8) : W;
				wire a0 = amt_p[0] && en_sh0[gg];
				wire a1 = amt_p[1] && en_sh0[gg];
				wire a2 = amt_p[2] && en_sh0[gg];
				wire fg0 = fill_raw && en_sh0[gg];
				wire [7:0] s0;
				assign s0[0] = ~a2 & ~a1 & ~a0;
				assign s0[1] = ~a2 & ~a1 &  a0;
				assign s0[2] = ~a2 &  a1 & ~a0;
				assign s0[3] = ~a2 &  a1 &  a0;
				assign s0[4] =  a2 & ~a1 & ~a0;
				assign s0[5] =  a2 & ~a1 &  a0;
				assign s0[6] =  a2 &  a1 & ~a0;
				assign s0[7] =  a2 &  a1 &  a0;
				for (gb = LO; gb < HI; gb = gb + 1) begin : g_rb0
					wire [7:0] cand0;
					for (gj = 0; gj < 8; gj = gj + 1) begin : g_rc0
						if ((gb + gj) < W) begin : g_in
							assign cand0[gj] = s0[gj] & a[gb + gj];
						end else begin : g_fl
							assign cand0[gj] = s0[gj] & fg0;
						end
					end
					assign r0[gb] = |cand0;
				end

				wire b0 = amt_p[3] && en_sh1[gg];
				wire b1 = amt_p[4] && en_sh1[gg];
				wire b2 = amt_p[5] && en_sh1[gg];
				wire fg1 = fill_raw && en_sh1[gg];
				wire [7:0] s1;
				assign s1[0] = ~b2 & ~b1 & ~b0;
				assign s1[1] = ~b2 & ~b1 &  b0;
				assign s1[2] = ~b2 &  b1 & ~b0;
				assign s1[3] = ~b2 &  b1 &  b0;
				assign s1[4] =  b2 & ~b1 & ~b0;
				assign s1[5] =  b2 & ~b1 &  b0;
				assign s1[6] =  b2 &  b1 & ~b0;
				assign s1[7] =  b2 &  b1 &  b0;
				for (gb = LO; gb < HI; gb = gb + 1) begin : g_rb1
					wire [7:0] cand1;
					for (gj = 0; gj < 8; gj = gj + 1) begin : g_rc1
						if ((gb + gj * 8) < W) begin : g_in
							assign cand1[gj] = s1[gj] & r0[gb + gj * 8];
						end else begin : g_fl
							assign cand1[gj] = s1[gj] & fg1;
						end
					end
					assign r1[gb] = |cand1;
				end
			end
		end else begin : g_rsh_zero
			assign r1 = {W{1'b0}};
		end

		if (DIR != 1) begin : g_lsh_asic
			wire [W-1:0] l0;
			for (gg = 0; gg < NGRP; gg = gg + 1) begin : g_lg0
				localparam integer LO = gg * 8;
				localparam integer HI = ((LO + 8) < W) ? (LO + 8) : W;
				wire a0 = amt_p[0] && en_sh0[gg];
				wire a1 = amt_p[1] && en_sh0[gg];
				wire a2 = amt_p[2] && en_sh0[gg];
				wire [7:0] s0;
				assign s0[0] = ~a2 & ~a1 & ~a0;
				assign s0[1] = ~a2 & ~a1 &  a0;
				assign s0[2] = ~a2 &  a1 & ~a0;
				assign s0[3] = ~a2 &  a1 &  a0;
				assign s0[4] =  a2 & ~a1 & ~a0;
				assign s0[5] =  a2 & ~a1 &  a0;
				assign s0[6] =  a2 &  a1 & ~a0;
				assign s0[7] =  a2 &  a1 &  a0;
				for (gb = LO; gb < HI; gb = gb + 1) begin : g_lb0
					wire [7:0] cand0;
					for (gj = 0; gj < 8; gj = gj + 1) begin : g_lc0
						if (gb >= gj) begin : g_in
							assign cand0[gj] = s0[gj] & a[gb - gj];
						end else begin : g_z
							assign cand0[gj] = 1'b0;
						end
					end
					assign l0[gb] = |cand0;
				end

				wire b0 = amt_p[3] && en_sh1[gg];
				wire b1 = amt_p[4] && en_sh1[gg];
				wire b2 = amt_p[5] && en_sh1[gg];
				wire [7:0] s1;
				assign s1[0] = ~b2 & ~b1 & ~b0;
				assign s1[1] = ~b2 & ~b1 &  b0;
				assign s1[2] = ~b2 &  b1 & ~b0;
				assign s1[3] = ~b2 &  b1 &  b0;
				assign s1[4] =  b2 & ~b1 & ~b0;
				assign s1[5] =  b2 & ~b1 &  b0;
				assign s1[6] =  b2 &  b1 & ~b0;
				assign s1[7] =  b2 &  b1 &  b0;
				for (gb = LO; gb < HI; gb = gb + 1) begin : g_lb1
					wire [7:0] cand1;
					for (gj = 0; gj < 8; gj = gj + 1) begin : g_lc1
						if (gb >= gj * 8) begin : g_in
							assign cand1[gj] = s1[gj] & l0[gb - gj * 8];
						end else begin : g_z
							assign cand1[gj] = 1'b0;
						end
					end
					assign l1[gb] = |cand1;
				end
			end
		end else begin : g_lsh_zero
			assign l1 = {W{1'b0}};
		end

		for (gg = 0; gg < NGRP; gg = gg + 1) begin : g_out_asic
			localparam integer LO = gg * 8;
			localparam integer HI = ((LO + 8) < W) ? (LO + 8) : W;
			wire hi_sat = (SW > 7) ? (|amt_p[SW_P-1:7]) : 1'b0;
			wire c6 = (SW > 6) ? amt_p[6] : 1'b0;
			wire fg2 = fill_raw && en_sh2[gg];
			if (DIR == 1) begin : g_o1
				wire s_r0  = !hi_sat && !c6 && en_sh2[gg];
				wire s_r64 = !hi_sat &&  c6 && en_sh2[gg];
				wire s_sat =  hi_sat && en_sh2[gg];
				for (gb = LO; gb < HI; gb = gb + 1) begin : g_ob1
					if (gb + 64 < W) begin : g_in64
						assign y[gb] = (s_r0 & r1[gb]) | (s_r64 & r1[gb + 64]) | (s_sat & fg2);
					end else begin : g_fl64
						assign y[gb] = (s_r0 & r1[gb]) | ((s_r64 | s_sat) & fg2);
					end
				end
			end else if (DIR == 2) begin : g_o2
				wire s_l0  = !hi_sat && !c6 && en_sh2[gg];
				wire s_l64 = !hi_sat &&  c6 && en_sh2[gg];
				for (gb = LO; gb < HI; gb = gb + 1) begin : g_ob2
					if (gb >= 64) begin : g_in64
						assign y[gb] = (s_l0 & l1[gb]) | (s_l64 & l1[gb - 64]);
					end else begin : g_z64
						assign y[gb] = s_l0 & l1[gb];
					end
				end
			end else begin : g_o0
				wire lg = left && en_sh2[gg];
				wire rg = !left && en_sh2[gg];
				wire s_l0  = lg && !hi_sat && !c6;
				wire s_l64 = lg && !hi_sat &&  c6;
				wire s_r0  = rg && !hi_sat && !c6;
				wire s_r64 = rg && !hi_sat &&  c6;
				wire s_rs  = rg &&  hi_sat;
				for (gb = LO; gb < HI; gb = gb + 1) begin : g_ob0
					wire lt = (gb >= 64)    ? ((s_l0 & l1[gb]) | (s_l64 & l1[gb - 64])) : (s_l0 & l1[gb]);
					wire rt = (gb + 64 < W) ? ((s_r0 & r1[gb]) | (s_r64 & r1[gb + 64]) | (s_rs & fg2)) : ((s_r0 & r1[gb]) | ((s_r64 | s_rs) & fg2));
					assign y[gb] = lt | rt;
				end
			end
		end
	endgenerate
	/* verilator lint_off UNUSEDSIGNAL */
	wire unused_sh_asic = &{1'b0, amt_p, unused_sh_clk_rst};
	/* verilator lint_on UNUSEDSIGNAL */
`endif
endmodule

module atg_su_xu_mul7x14 (
	input wire        clk,
	input wire [6:0]  a,
	input wire [13:0] b,
	output wire [20:0] p
);
	wire [20:0] pp [0:6];
	genvar gr;
	generate
		for (gr = 0; gr < 7; gr = gr + 1) begin : g_pp
			wire [13:0] m = {14{a[gr]}} & b;
			if (gr == 0) begin : g_z0
				assign pp[gr] = {7'd0, m};
			end else if (gr == 6) begin : g_z6
				assign pp[gr] = {1'd0, m, 6'd0};
			end else begin : g_mid
				assign pp[gr] = {{(7-gr){1'b0}}, m, {gr{1'b0}}};
			end
		end
	endgenerate

	wire [20:0] s1a = pp[0] ^ pp[1] ^ pp[2];
	wire [20:0] c1a = {((pp[0][19:0] & pp[1][19:0]) | (pp[0][19:0] & pp[2][19:0]) | (pp[1][19:0] & pp[2][19:0])), 1'b0};
	wire [20:0] s1b = pp[3] ^ pp[4] ^ pp[5];
	wire [20:0] c1b = {((pp[3][19:0] & pp[4][19:0]) | (pp[3][19:0] & pp[5][19:0]) | (pp[4][19:0] & pp[5][19:0])), 1'b0};

	(* shreg_extract = "no" *) reg [20:0] st1_r0, st1_r1, st1_r2, st1_r3, st1_r4;
	always @(posedge clk) begin
		st1_r0 <= s1a;
		st1_r1 <= c1a;
		st1_r2 <= s1b;
		st1_r3 <= c1b;
		st1_r4 <= pp[6];
	end

	wire [20:0] c2t  = st1_r0 ^ st1_r1;
	wire [20:0] c2u  = st1_r2 ^ st1_r3;
	wire [20:0] c2co = (st1_r0 & st1_r1) | (c2t & st1_r2);
	wire [20:0] c2ci = {c2co[19:0], 1'b0};
	wire [20:0] c2sp = c2t ^ c2u;
	wire [20:0] c2cv = (c2sp & c2ci) | (~c2sp & st1_r3);
	wire [20:0] s2a  = c2sp ^ c2ci;
	wire [20:0] c2a  = {c2cv[19:0], 1'b0};
	wire [20:0] s2w  = s2a ^ c2a ^ st1_r4;
	wire [20:0] c2w  = {((s2a[19:0] & c2a[19:0]) | (s2a[19:0] & st1_r4[19:0]) | (c2a[19:0] & st1_r4[19:0])), 1'b0};

	(* shreg_extract = "no" *) reg [20:0] st2_s, st2_c;
	always @(posedge clk) begin
		st2_s <= s2w;
		st2_c <= c2w;
	end

	wire [20:0] p_w;
	wire p_co_u;
	am_add #(.W(21)) u_fadd (.a(st2_s), .b(st2_c), .ci(1'b0), .s(p_w), .co(p_co_u));

	(* shreg_extract = "no" *) reg [20:0] st3_p;
	always @(posedge clk)
		st3_p <= p_w;

	assign p = st3_p;
	wire unused_m7x14 = &{1'b0, p_co_u};
endmodule

`default_nettype wire
