/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_xu: The SU's shared transcendental unit: rcp, rsq, exp2, log2,
 * sin, cos and fsqrt; one lane at a time, results as long beats.
 *
 * Takes one lane group at a time (x_ready is 1 only in IDLE) and
 * computes its EXEC lanes one after the other in a sequential engine,
 * then returns the group as one long beat (l_wr 1, l_last = the group's
 * x_last, class x); a group without EXEC lanes returns at once.  The
 * algorithms are integer and exact step for step with the reference model
 * gsi1fp xu() (the model the SU testbench compares with):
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
 * Inputs are flushed (denormals as zeros); results are normalized and
 * rounded in FIN (RNE, flushed).  Constants: include/atg_su_xu_tab.vh.
 *
 * States: IDLE -> (group) -> LOAD (13 cyc) -> STEP (8 cyc/iter, per op) ->
 * FIN (10 cyc) -> STORE (1 cyc) -> (next lane | RET) -> (l_ready) -> IDLE.
 * Mutually exclusive phases share three 25x17 pipelined multipliers, one
 * 67-bit multiply accumulator, one two-stage right shifter (steps of 16
 * bits, a register, then 0 to 15 bits), and one registered 41-bit
 * adder-subtractor.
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
	output wire xu_busy,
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

	wire rst_p = !rst_n;

	/* Control and metadata registers */
	reg [2:0]        st;
	reg [3:0]        sub_st;
	reg [NPHYS-1:0]  rmask;
	reg [2:0]        rop;
	reg              rop_is_rcp_r;
	reg              rop_is_rsq_r;
	reg              rop_is_rsq_fsq_r;
	reg              rop_is_div_r;
	reg              rop_is_exp2_r;
	reg              rop_is_log2_r;
	reg              rop_is_cordic_r;
	reg [5:0]        nsteps_m1_r, nsteps_init_r;
	reg [6:0]        rrd;
	reg [WARP_W-1:0] rwarp;
	reg [GRP_W-1:0]  rgrp;
	reg              rlast;
	reg [SBE_W:0]    rsbe;
	reg [LW-1:0]     li;
	reg [LW-1:0]     after_q;
	reg              after_nz_q;
	reg [5:0]        step;
	reg              step_is_last_r;
	reg              ph;
	reg              stk;
	reg              sres;
	reg              qneg;
	reg              load_go_step_r;
	reg              t0_zero;

	/* Lane storage and iterative engine registers */
	reg [DW-1:0]      rx, rq;
	reg [31:0]        lx_cur_r;
	reg [31:0]        lx;
	reg [23:0]        lm_r;
	reg [31:0]        load_res_r;
	reg [31:0]        res;
	reg [59:0]        n;
	reg [33:0]        rem;
	reg [29:0]        root;
	reg [41:0]        y;
	reg [29:0]        fr;
	reg signed [11:0] ex;
	reg signed [35:0] cx, cy;
	reg signed [40:0] z;
	reg [41:0]        mb_r;

	/* Shared datapath pipeline registers */
	reg [83:0] acc;
	reg [32:0] m0_hold;
	reg [40:0] sh_r;
	reg [55:0] sh_c_r;
	reg [3:0]  sh_f_r;
	reg        sh_pre_en_r, sh_pre_ev0_r, sh_pre_tps_r, sh_pre_nw_r;
	reg        sh_pre_is_right_r;
	reg [1:0]  sh_rsrc_r, sh_lsrc_r;
	reg [2:0]  sh_camt_non_nw_r;
	reg [3:0]  sh_f_non_nw_r;
	reg        sh_en_r, sh_en_40_r, sh_en_39_r, sh_en_38_36_r;
	reg [40:0] as_a_r, as_b_r;
	reg        as_sub_r;
	reg [40:0] as_res_r;	/* Holds ev_r (exp2), t1_r (sin/cos), or lva_r (log2) */
	reg [39:0] tt_r;
	reg [34:0] strl_r, dtr_r;

	/* LOAD / STEP / FIN scalar pipeline registers */
	reg        lnan_r, linf_r, lzero_r, le_ge135_r, le_lt115_r;
	reg signed [11:0] hee_r;
	reg [11:0] tsh_r;
	reg [7:0]  tsh_amt_r;
	reg        tsh_left_r;
	reg [23:0] exab_r;
	reg [11:0] ex_l_r;
	reg [3:0]  fr_q4_r;
	reg        fbit_r;
	reg [10:0] lue_r;
	reg        fin_cy_z0_r, fin_cy_z1_r, fin_fr_z_r, fin_rem_nz0_r, fin_rem_nz1_r;
	reg        fin_cy_le0_r, fin_lv_z_r, fin_rem_nz_r, fin_rem_or_stk_r;
	reg        ns_r, nst_r, nz_r;
	reg [40:0] nv_r;
	reg [11:0] ne_r;
	reg [5:0]  np_r;
	reg [11:0] ne127_r;
	reg [11:0] nexp_r;
	reg [23:0] nr_mp1_r;
	reg [11:0] nr_ep1_r;
	reg        nr_up_r, nr_carry_r;
	reg [31:0] nr_r;

	wire mine = !sess_abort && x_valid && (x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU);
	assign x_ready = (st == IDLE);
	assign xu_busy = (st != IDLE);

	/* Lane mask priority search */
	wire [NPHYS-1:0] x_mask_rev;
	wire [NPHYS-1:0] rm_after;
	wire [NPHYS-1:0] rm_after_rev;
	genvar gxr;
	generate
		for (gxr = 0; gxr < NPHYS; gxr = gxr + 1) begin : g_xu_rev
			if (gxr == 0) begin : g_xu_z
				assign rm_after[gxr] = 1'b0;
			end else begin : g_xu_nz
				assign rm_after[gxr] = rmask[gxr] && ({{(32-LW){1'b0}}, li} < gxr);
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

	/* Current lane input fields */
	wire [31:0] lx_raw = atg_su_flush(lx_cur_r);
	wire        ls     = lx[31];
	wire [7:0]  le     = lx[30:23];
	wire        lodd   = le[0];
	wire        lnan   = (le == 8'hFF) && (lx[22:0] != 23'd0);
	wire        linf   = (le == 8'hFF) && (lx[22:0] == 23'd0);
	wire        lzero  = (le == 8'd0);
	wire [24:0] lmm    = lodd ? {lm_r, 1'b0} : {1'b0, lm_r};

	/* Small scalar adders/subtractors */
	wire [7:0]  le_pre = lx_cur_r[30:23];
	wire [15:0] co_u;
	wire [11:0] hee_d, esh, tsh;
	wire [6:0]  ersh;
	wire [7:0]  trsh;
	am_sub #(.W(12)) u_hee  (.a({4'd0, le}),     .b(12'd150), .bi(lodd), .d(hee_d), .bo(co_u[0]));
	wire signed [11:0] hee = $signed(hee_d) >>> 1;
	am_sub #(.W(12)) u_esh  (.a({4'd0, le_pre}), .b(12'd120), .bi(1'b0), .d(esh),   .bo(co_u[1]));
	am_sub #(.W(7))  u_ersh (.a(7'd120),         .b(le_pre[6:0]), .bi(1'b0), .d(ersh), .bo(co_u[2]));
	am_sub #(.W(12)) u_tsh  (.a({4'd0, le}),     .b(12'd171), .bi(1'b0), .d(tsh),   .bo(co_u[3]));
	am_sub #(.W(8))  u_trsh (.a(8'd171),         .b(le),      .bi(1'b0), .d(trsh),  .bo(co_u[4]));

	wire [1:0] tt_hi;
	am_add #(.W(2)) u_tt (.a(as_res_r[39:38]), .b({1'b0, (rop == ATG_XU_COS[2:0])}), .ci(1'b0),
		.s(tt_hi), .co(co_u[5]));
	wire [39:0] tt = {tt_hi, as_res_r[37:0]};

	wire [23:0] exab = (rop == ATG_XU_RCP[2:0])   ? {12'd100, 4'd0, le} :
	                   (rop == ATG_XU_RSQ[2:0])   ? {-12'sd40, hee_r} :
	                   (rop == ATG_XU_FSQRT[2:0]) ? {hee_r, 12'd13} :
	                   {{3{as_res_r[38]}}, as_res_r[38:30], 12'd38};
	wire [11:0] ex_l;
	am_sub #(.W(12)) u_ex (.a(exab_r[23:12]), .b(exab_r[11:0]), .bi(1'b0), .d(ex_l), .bo(co_u[6]));

	wire [5:0] step1;
	am_add #(.W(6)) u_step (.a(step), .b(6'd0), .ci(1'b1), .s(step1), .co(co_u[7]));
	wire [3:0] sub_st1;
	am_add #(.W(4)) u_sub_st (.a(sub_st), .b(4'd0), .ci(1'b1), .s(sub_st1), .co(co_u[8]));

	wire [10:0] lue;
	am_sub #(.W(11)) u_lue (.a({3'd0, le}), .b(11'd127), .bi(1'b0), .d(lue), .bo(co_u[9]));
	wire [40:0] lv = {lue_r, fr};

	wire [5:0]  nsh;
	wire [11:0] ne127, nexp;
	am_sub #(.W(6))  u_nsh (.a(6'd40),   .b(np_r),        .bi(1'b0), .d(nsh),   .bo(co_u[10]));
	am_add #(.W(12)) u_ne  (.a(ne_r),    .b(12'd127),     .ci(1'b0), .s(ne127), .co(co_u[11]));
	am_add #(.W(12)) u_nx  (.a(ne127_r), .b({6'd0, np_r}),.ci(1'b0), .s(nexp),  .co(co_u[12]));

	wire [23:0] nr_mp1_d;
	wire [11:0] nr_ep1_d;
	am_add #(.W(24)) u_nr_mp1 (.a(sh_r[40:17]), .b(24'd0), .ci(1'b1), .s(nr_mp1_d), .co(co_u[13]));
	am_add #(.W(12)) u_nr_ep1 (.a(nexp_r),      .b(12'd0), .ci(1'b1), .s(nr_ep1_d), .co(co_u[14]));

	/* Shared 3-DSP multiplier array (LOAD: 24x59 in 2 issues, STEP: 42x42 in 2 issues) */
	wire        mul_in_load = (st == LOAD);
	wire        mul_in_ph1  = mul_in_load ? sub_st[0] : sub_st[1];
	wire [24:0] m0_a = mul_in_load ? {1'b0, lm_r} : y[24:0];
	wire [24:0] m1_a = mul_in_load ? {1'b0, lm_r} : {8'd0, y[41:25]};
	wire [24:0] m2_a = mul_in_load ? {1'b0, lm_r} : (mul_in_ph1 ? {8'd0, y[41:25]} : y[24:0]);
	wire [16:0] m0_b = mul_in_load ? (mul_in_ph1 ? XU_INV2PI[50:34] : XU_INV2PI[16:0]) :
	                                 (mul_in_ph1 ? {9'd0, mb_r[41:34]} : mb_r[16:0]);
	wire [16:0] m1_b = mul_in_load ? {9'd0, XU_INV2PI[58:51]} :
	                                 (mul_in_ph1 ? mb_r[16:0] : mb_r[33:17]);
	wire [16:0] m2_b = mul_in_load ? XU_INV2PI[33:17] :
	                                 (mul_in_ph1 ? {9'd0, mb_r[41:34]} : mb_r[33:17]);

	wire [41:0] m0_p, m1_p, m2_p;
	am_mul_us #(.AW(25), .BW(17), .LAT(3)) u_m0 (.clk(clk), .en(1'b1), .a(m0_a), .b(m0_b), .p(m0_p));
	am_mul_us #(.AW(25), .BW(17), .LAT(3)) u_m1 (.clk(clk), .en(1'b1), .a(m1_a), .b(m1_b), .p(m1_p));
	am_mul_us #(.AW(25), .BW(17), .LAT(3)) u_m2 (.clk(clk), .en(1'b1), .a(m2_a), .b(m2_b), .p(m2_p));

	wire        macc_l0 = (st == LOAD) && (sub_st == 4'd5);
	wire        macc_l1 = (st == LOAD) && (sub_st == 4'd6);
	wire        macc_s0 = (st == STEP) && (sub_st == 4'd4);
	wire        macc_s1 = (st == STEP) && (sub_st == 4'd5);
	wire        macc_s2 = (st == STEP) && (sub_st == 4'd6);

	wire [66:0] macc_a = macc_l0 ? {1'b0, m1_p[31:0], 10'd0, m0_p[40:17]} :
	                     macc_s0 ? {8'd0, m1_p[33:0], m0_p[41:17]} :
	                               acc[83:17];
	wire [66:0] macc_b = (macc_l0 || macc_s0) ? {25'd0, m2_p[41:0]} :
	                     macc_l1              ? {9'd0, m0_p[40:0], 17'd0} :
	                     macc_s1              ? {m2_p[24:0], m1_p[33:0], 8'd0} :
	                                            {17'd0, m0_hold[32:0], 17'd0};
	wire [66:0] macc_sum;
	am_add #(.W(67)) u_macc (.a(macc_a), .b(macc_b), .ci(1'b0), .s(macc_sum), .co(co_u[15]));

	/*
	 * Shared two-stage right shifter: camt steps of 16 bits, then f bits.
	 * A left shift of a by n is the right shift of {a, 47'd0} by 47 - n;
	 * 47 - n is {2 - n[5:4], ~n[3:0]}.  camt 6 gives zero (the amount is
	 * past the operand).  The sh_t2_* cycle registers the amount.
	 */
	wire        sh_t2_ev0  = (st == LOAD) && (sub_st == 4'd1);
	wire        sh_t2_tps  = (st == LOAD) && (sub_st == 4'd6);
	wire        sh_t2_cysh = (load_commit && load_go_step_r) || (step_end && (!step_last || (rop_is_rsq_r && !ph)));
	wire        sh_t2_cxsh = (st == STEP) && (sub_st == 4'd0);
	wire        sh_t2_nw   = (st == FIN)  && (sub_st == 4'd4);
	wire        sh_t2_any  = sh_t2_ev0 || sh_t2_tps || sh_t2_cysh || sh_t2_cxsh || sh_t2_nw;

	wire        ev0_is_right = esh[11];
	wire [2:0]  ev0_camt     = !esh[11] ? 3'd2 : ((|ersh[6:5]) ? 3'd6 : {2'b00, ersh[4]});
	wire [3:0]  ev0_f        = !esh[11] ? ~esh[3:0] : ersh[3:0];

	wire        tps_is_right = !tsh_left_r;
	wire [2:0]  tps_lcamt    = (tsh_amt_r[5:4] == 2'd0) ? 3'd2 :
	                           (tsh_amt_r[5:4] == 2'd1) ? 3'd1 :
	                           (tsh_amt_r[5:4] == 2'd2) ? 3'd0 : 3'd6;
	wire [2:0]  tps_rcamt    = (tsh_amt_r[7] || (tsh_amt_r[6] && tsh_amt_r[5])) ? 3'd6 : tsh_amt_r[6:4];
	wire [2:0]  tps_camt     = tsh_left_r ? tps_lcamt : tps_rcamt;
	wire [3:0]  tps_f        = tsh_left_r ? ~tsh_amt_r[3:0] : tsh_amt_r[3:0];

	wire [5:0]  cysh_step    = ((st == STEP) && !step_is_last_r) ? step1 : 6'd0;
	wire [2:0]  cysh_camt    = {1'b0, cysh_step[5:4]};
	wire [3:0]  cysh_f       = cysh_step[3:0];
	wire [2:0]  cxsh_camt    = {1'b0, step[5:4]};
	wire [3:0]  cxsh_f       = step[3:0];

	wire [2:0]  nw_camt      = (nsh[5:4] == 2'd0) ? 3'd2 :
	                           (nsh[5:4] == 2'd1) ? 3'd1 :
	                           (nsh[5:4] == 2'd2) ? 3'd0 : 3'd6;
	wire [2:0]  sh_camt      = sh_pre_nw_r ? nw_camt : sh_camt_non_nw_r;
	wire [3:0]  sh_f_next    = sh_pre_nw_r ? ~nsh[3:0] : sh_f_non_nw_r;

	wire [87:0] sh_cin;
	wire [23:0] sh_cr_lo24   = (sh_rsrc_r == 2'd0) ? acc[23:0] :
	                           (sh_rsrc_r == 2'd1) ? cy[23:0]  :
	                           (sh_rsrc_r == 2'd2) ? cx[23:0]  : lm_r;
	assign sh_cin[23:0]      = sh_pre_is_right_r ? sh_cr_lo24 : 24'd0;
	assign sh_cin[35:24]     = (sh_rsrc_r == 2'd0) ? acc[35:24] :
	                           (sh_rsrc_r == 2'd1) ? cy[35:24]  :
	                           (sh_rsrc_r == 2'd2) ? cx[35:24]  : 12'd0;
	assign sh_cin[46:36]     = (sh_rsrc_r == 2'd0) ? acc[46:36]   :
	                           (sh_rsrc_r == 2'd1) ? {11{cy[35]}} :
	                           (sh_rsrc_r == 2'd2) ? {11{cx[35]}} : 11'd0;
	wire [40:0] sh_cl_hi     = (sh_lsrc_r == 2'd0) ? {17'd0, lm_r}     :
	                           (sh_lsrc_r == 2'd1) ? {1'b0, acc[39:0]} : nv_r;
	wire [35:0] sh_cr_hi     = (sh_rsrc_r == 2'd0) ? acc[82:47]        :
	                           (sh_rsrc_r == 2'd1) ? {36{cy[35]}}      :
	                           (sh_rsrc_r == 2'd2) ? {36{cx[35]}}      : 36'd0;
	assign sh_cin[82:47]     = sh_pre_is_right_r ? sh_cr_hi : sh_cl_hi[35:0];
	assign sh_cin[87:83]     = sh_pre_is_right_r ? 5'd0     : sh_cl_hi[40:36];

	wire [55:0] sh_c_next;
	genvar g_shc;
	generate
		for (g_shc = 0; g_shc < 56; g_shc = g_shc + 1) begin : g_sh_c
			if (g_shc >= 40) begin : g_c_hi16
				assign sh_c_next[g_shc] =
					(sh_camt == 3'd0) ? sh_cin[g_shc]      :
					(sh_camt == 3'd1) ? sh_cin[g_shc + 16] :
					(sh_camt == 3'd2) ? sh_cin[g_shc + 32] : 1'b0;
			end else begin : g_c_lo40
				wire lo4 =
					(sh_camt[1:0] == 2'd0) ? sh_cin[g_shc]      :
					(sh_camt[1:0] == 2'd1) ? sh_cin[g_shc + 16] :
					(sh_camt[1:0] == 2'd2) ? sh_cin[g_shc + 32] :
					                         sh_cin[g_shc + 48];
				if (g_shc < 8) begin : g_c_lo8
					wire hi2 = sh_camt[1] ? 1'b0 :
					           sh_camt[0] ? sh_cin[g_shc + 80] : sh_cin[g_shc + 64];
					assign sh_c_next[g_shc] = sh_camt[2] ? hi2 : lo4;
				end else if (g_shc < 24) begin : g_c_mid16
					assign sh_c_next[g_shc] = sh_camt[2] ? ((!sh_camt[1] && !sh_camt[0]) ? sh_cin[g_shc + 64] : 1'b0) : lo4;
				end else begin : g_c_hi24
					assign sh_c_next[g_shc] = !sh_camt[2] && lo4;
				end
			end
		end
	endgenerate

	/* Fine right shift by 0..15 in two 4:1 LUT stages */
	wire [43:0] sh_m;
	genvar g_shm;
	generate
		for (g_shm = 0; g_shm < 44; g_shm = g_shm + 1) begin : g_sh_m
			assign sh_m[g_shm] =
				(sh_f_r[3:2] == 2'd0) ? sh_c_r[g_shm]      :
				(sh_f_r[3:2] == 2'd1) ? sh_c_r[g_shm + 4]  :
				(sh_f_r[3:2] == 2'd2) ? sh_c_r[g_shm + 8]  :
				                        sh_c_r[g_shm + 12];
		end
	endgenerate

	wire [40:0] sh_y;
	genvar g_shy;
	generate
		for (g_shy = 0; g_shy < 41; g_shy = g_shy + 1) begin : g_sh_y
			assign sh_y[g_shy] =
				(sh_f_r[1:0] == 2'd0) ? sh_m[g_shy]     :
				(sh_f_r[1:0] == 2'd1) ? sh_m[g_shy + 1] :
				(sh_f_r[1:0] == 2'd2) ? sh_m[g_shy + 2] :
				                        sh_m[g_shy + 3];
		end
	endgenerate

	/* Shared registered 41-bit adder-subtractor */
	wire [40:0] as_s;
	wire        as_co_u;
	am_addsub #(.W(41)) u_as (
		.a(as_a_r), .b(as_b_r), .sub(as_sub_r), .s(as_s), .co(as_co_u)
	);

	/* Table lookups */
	wire [39:0] atn_val  = xu_atan(step[4:0]);
	wire [39:0] expk_val = xu_expk(step[4:0]);

	/* Division and sqrt trial operands */
	wire [33:0] srem  = {rem[31:0], n[59:58]};
	wire [34:0] dtr_b = rop_is_rcp_r ? {11'd0, lm_r} : {5'd0, root};
	wire [33:0] snext_r = strl_r[34] ? srem : strl_r[33:0];

	/* LOAD special-case classification */
	reg        load_go_step_w;
	reg [31:0] load_res_w;
	always @(*) begin
		load_go_step_w = 1'b0;
		load_res_w = 32'h7FC00000;
		case (rop)
		ATG_XU_RCP[2:0]:
			if (lzero_r || linf_r)
				load_res_w = {ls, linf_r ? 31'd0 : 31'h7F800000};
			else if (!lnan_r)
				load_go_step_w = 1'b1;
		ATG_XU_RSQ[2:0], ATG_XU_FSQRT[2:0]:
			if (lzero_r)
				load_res_w = (rop == ATG_XU_RSQ[2:0]) ? {ls, 31'h7F800000} : lx;
			else if (lnan_r || ls)
				load_res_w = 32'h7FC00000;
			else if (linf_r)
				load_res_w = (rop == ATG_XU_RSQ[2:0]) ? 32'd0 : lx;
			else
				load_go_step_w = 1'b1;
		ATG_XU_EXP2[2:0]:
			if (lzero_r)
				load_res_w = 32'h3F800000;
			else if (linf_r || (!lnan_r && le_ge135_r))
				load_res_w = ls ? 32'd0 : 32'h7F800000;
			else if (!lnan_r)
				load_go_step_w = 1'b1;
		ATG_XU_LOG2[2:0]:
			if (lzero_r)
				load_res_w = 32'hFF800000;
			else if (lnan_r || ls)
				load_res_w = 32'h7FC00000;
			else if (linf_r)
				load_res_w = {lx[31:16], 16'd0};
			else
				load_go_step_w = 1'b1;
		default:
			if (lnan_r || linf_r)
				load_res_w = 32'h7FC00000;
			else if (le_lt115_r)
				load_res_w = (rop == ATG_XU_SIN[2:0]) ? lx : 32'h3F800000;
			else
				load_go_step_w = 1'b1;
		endcase
	end

	wire tsh_ge40 = !tsh_r[11] && ((|tsh_r[10:6]) || (tsh_r[5] && (tsh_r[4] || tsh_r[3])));

	/* exp2 fraction bit pre-mux */
	wire [31:0] fr_rev = {
		2'b00, fr[0], fr[1], fr[2], fr[3], fr[4], fr[5], fr[6],
		fr[7], fr[8], fr[9], fr[10], fr[11], fr[12], fr[13], fr[14],
		fr[15], fr[16], fr[17], fr[18], fr[19], fr[20], fr[21], fr[22],
		fr[23], fr[24], fr[25], fr[26], fr[27], fr[28], fr[29]
	};
	reg [3:0] fr_q4_comb;
	always @(*) begin
		case (step[4:2])
		3'd0:    fr_q4_comb = fr_rev[3:0];
		3'd1:    fr_q4_comb = fr_rev[7:4];
		3'd2:    fr_q4_comb = fr_rev[11:8];
		3'd3:    fr_q4_comb = fr_rev[15:12];
		3'd4:    fr_q4_comb = fr_rev[19:16];
		3'd5:    fr_q4_comb = fr_rev[23:20];
		3'd6:    fr_q4_comb = fr_rev[27:24];
		default: fr_q4_comb = fr_rev[31:28];
		endcase
	end

	/* FIN: result normalization and RNE rounding */
	reg [40:0] nv_comb;
	reg        ns_comb, nst_comb, nz_comb;
	reg [11:0] ne_comb;
	always @(*) begin
		{ns_comb, nst_comb, nz_comb, ne_comb} = {3'b000, ex};
		case (rop)
		ATG_XU_RCP[2:0]: begin
			nv_comb = {13'd0, root[27:0]};
			{ns_comb, nst_comb} = {ls, fin_rem_nz_r};
		end
		ATG_XU_FSQRT[2:0]: begin
			nv_comb = {15'd0, root[25:0]};
			nst_comb = fin_rem_nz_r;
		end
		ATG_XU_RSQ[2:0]: begin
			nv_comb = {12'd0, n[28:0]};
			nst_comb = fin_rem_or_stk_r;
		end
		ATG_XU_EXP2[2:0]: begin
			nv_comb = y[40:0];
		end
		ATG_XU_LOG2[2:0]: begin
			nv_comb = as_res_r;
			{ns_comb, ne_comb, nz_comb} = {lv[40], -12'sd30, fin_lv_z_r};
		end
		default: begin
			nv_comb = {5'd0, cy[35:0]};
			{ns_comb, ne_comb, nz_comb} = {qneg, -12'sd34, fin_cy_le0_r};
		end
		endcase
	end

	wire [3:0] np_top_idx, np_mid_idx, np_bot_idx;
	wire       np_top_nz, np_mid_nz, np_bot_nz_u;
	am_msb #(.W(9),  .SW(4)) u_np_msb_top (.a(nv_r[40:32]), .n(np_top_idx), .nz(np_top_nz));
	am_msb #(.W(16), .SW(4)) u_np_msb_mid (.a(nv_r[31:16]), .n(np_mid_idx), .nz(np_mid_nz));
	am_msb #(.W(16), .SW(4)) u_np_msb_bot (.a(nv_r[15:0]),  .n(np_bot_idx), .nz(np_bot_nz_u));
	wire [5:0] np_comb = np_top_nz ? {2'b10, np_top_idx} :
	                     np_mid_nz ? {2'b01, np_mid_idx} :
	                                 {2'b00, np_bot_idx};

	wire        nr_nst_all_d = (|sh_r[15:0]) || nst_r;
	wire        nr_up_d      = sh_r[16] && (nr_nst_all_d || sh_r[17]);
	wire        nr_carry_d   = (&sh_r[40:17]) && nr_up_d;
	wire [11:0] nr_e_final   = nr_carry_r ? nr_ep1_r : nexp_r;
	wire        nr_udf       = nr_e_final[11] || !(|nr_e_final[10:0]);
	wire        nr_ovf       = !nr_e_final[11] && ((|nr_e_final[10:8]) || (&nr_e_final[7:0]));
	wire [22:0] nr_m_final   = nr_carry_r ? 23'd0 : (nr_up_r ? nr_mp1_r[22:0] : sh_r[39:17]);
	wire [31:0] nr           = nr_ovf ? {ns_r, 8'hFF, 23'd0} :
	                           nr_udf ? {ns_r, 31'd0} :
	                                    {ns_r, nr_e_final[7:0], nr_m_final};
	wire [31:0] fin          = nz_r ? 32'd0 : nr_r;

	/* Shared datapath and non-reset data registers */
	wire load_commit = (st == LOAD) && (sub_st >= 4'd12);
	wire step_end    = (st == STEP) && (sub_st >= 4'd7);
	wire step_last   = step_end && step_is_last_r;
	wire fin_commit  = (st == FIN)  && (sub_st >= 4'd9);

	wire [40:0] z_init = tt_r[38] ? {2'b00, as_s[38:0]} : {3'b000, tt_r[37:0]};
	wire [2:0]  x_op   = x_uop[ATG_UOP_OP +: 3];

	/* Data registers without async reset */
	always @(posedge clk) begin
		if ((st == IDLE) && mine) begin
			rx <= x_a;
			rq <= {DW{1'b0}};
		end else if (st == STORE) begin
			rq[{li, 5'd0} +: 32] <= res;
		end

		if ((st == LOAD) && (sub_st == 4'd0))
			lx_cur_r <= rx[{li, 5'd0} +: 32];
		if ((st == LOAD) && (sub_st == 4'd1)) begin
			lx   <= lx_raw;
			lm_r <= {1'b1, lx_raw[22:0]};
		end
		if ((st == LOAD) && (sub_st == 4'd2)) begin
			hee_r      <= hee;
			lnan_r     <= lnan;
			linf_r     <= linf;
			lzero_r    <= lzero;
			le_ge135_r <= (le >= 8'd135);
			le_lt115_r <= (le < 8'd115);
			tsh_r      <= tsh;
			tsh_amt_r  <= tsh[11] ? trsh : {2'd0, tsh[5:0]};
			tsh_left_r <= !tsh[11];
		end
		if ((st == LOAD) && (sub_st == 4'd8))
			exab_r <= exab;
		if ((st == LOAD) && (sub_st == 4'd9))
			ex_l_r <= ex_l;
		if ((st == LOAD) && (sub_st == 4'd10))
			load_res_r <= load_res_w;
		if ((st == LOAD) && (sub_st == 4'd11))
			tt_r <= tt;

		/* Shared multiplier accumulator */
		if (macc_l0 || macc_s0)
			acc <= {macc_sum, m0_p[16:0]};
		else if (macc_l1 || macc_s1 || macc_s2)
			acc[83:17] <= macc_sum;
		if (macc_s1)
			m0_hold <= m0_p[32:0];

		/* Shared barrel shifter pre-control, coarse stage, and output latch */
		if (sh_t2_ev0) begin
			sh_pre_is_right_r <= ev0_is_right;
			sh_rsrc_r         <= 2'd3;
			sh_lsrc_r         <= 2'd0;
			sh_camt_non_nw_r  <= ev0_camt;
			sh_f_non_nw_r     <= ev0_f;
		end else if (sh_t2_tps) begin
			sh_pre_is_right_r <= tps_is_right;
			sh_rsrc_r         <= tps_is_right ? 2'd0 : 2'd3;
			sh_lsrc_r         <= 2'd1;
			sh_camt_non_nw_r  <= tps_camt;
			sh_f_non_nw_r     <= tps_f;
		end else if (sh_t2_cysh) begin
			sh_pre_is_right_r <= 1'b1;
			sh_rsrc_r         <= 2'd1;
			sh_lsrc_r         <= 2'd0;
			sh_camt_non_nw_r  <= cysh_camt;
			sh_f_non_nw_r     <= cysh_f;
		end else if (sh_t2_cxsh) begin
			sh_pre_is_right_r <= 1'b1;
			sh_rsrc_r         <= 2'd2;
			sh_lsrc_r         <= 2'd0;
			sh_camt_non_nw_r  <= cxsh_camt;
			sh_f_non_nw_r     <= cxsh_f;
		end else if (sh_t2_nw) begin
			sh_pre_is_right_r <= 1'b0;
			sh_rsrc_r         <= 2'd3;
			sh_lsrc_r         <= 2'd2;
		end

		if (sh_pre_en_r) begin
			sh_c_r        <= sh_c_next;
			sh_f_r        <= sh_f_next;
			sh_en_40_r    <= sh_pre_nw_r;
			sh_en_39_r    <= sh_pre_nw_r || sh_pre_tps_r;
			sh_en_38_36_r <= sh_pre_nw_r || sh_pre_tps_r || sh_pre_ev0_r;
		end

		if (sh_en_r) begin
			sh_r[35:0]  <= sh_y[35:0];
			sh_r[38:36] <= sh_en_38_36_r ? sh_y[38:36] : 3'd0;
			sh_r[39]    <= sh_en_39_r    ? sh_y[39]    : 1'b0;
			sh_r[40]    <= sh_en_40_r    ? sh_y[40]    : 1'b0;
		end

		/* Shared 41-bit adder-subtractor input latch */
		if ((st == LOAD) && (sub_st == 4'd4)) begin
			as_a_r   <= 41'd0;
			as_b_r   <= {2'd0, sh_r[38:0]};
			as_sub_r <= ls;
		end else if ((st == LOAD) && (sub_st == 4'd9)) begin
			as_a_r   <= 41'd0;
			as_b_r   <= {1'b0, t0_zero ? 40'd0 : sh_r[39:0]};
			as_sub_r <= ls;
		end else if ((st == LOAD) && (sub_st == 4'd11)) begin
			as_a_r   <= 41'h4000000000;
			as_b_r   <= {3'd0, as_res_r[37:0]};
			as_sub_r <= 1'b1;
		end else if ((st == STEP) && (sub_st == 4'd0)) begin
			as_a_r   <= {7'd0, srem};
			as_b_r   <= {9'd0, root, 2'b01};
			as_sub_r <= 1'b1;
		end else if ((st == STEP) && (sub_st == 4'd1)) begin
			as_a_r   <= {6'd0, rem, 1'b0};
			as_b_r   <= {6'd0, dtr_b};
			as_sub_r <= 1'b1;
		end else if ((st == STEP) && (sub_st == 4'd2)) begin
			as_a_r   <= {5'd0, cx};
			as_b_r   <= {5'd0, sh_r[35:0]};
			as_sub_r <= !z[40];
		end else if ((st == STEP) && (sub_st == 4'd3)) begin
			as_a_r   <= {5'd0, cy};
			as_b_r   <= {5'd0, sh_r[35:0]};
			as_sub_r <= z[40];
		end else if ((st == STEP) && (sub_st == 4'd4)) begin
			as_a_r   <= z;
			as_b_r   <= {1'b0, atn_val};
			as_sub_r <= !z[40];
		end else if ((st == FIN) && (sub_st == 4'd1)) begin
			as_a_r   <= 41'd0;
			as_b_r   <= lv;
			as_sub_r <= lv[40];
		end

		/* Shared adder-subtractor result latches */
		if ((st == LOAD) && (sub_st == 4'd5) && rop_is_exp2_r)
			as_res_r <= {2'd0, as_s[38:0]};
		else if ((st == LOAD) && (sub_st == 4'd10) && rop_is_cordic_r)
			as_res_r <= {1'b0, as_s[39:0]};
		else if ((st == FIN) && (sub_st == 4'd2) && rop_is_log2_r)
			as_res_r <= as_s;

		if ((st == STEP) && (sub_st == 4'd1))
			strl_r <= as_s[34:0];
		if ((st == STEP) && (sub_st == 4'd2))
			dtr_r <= as_s[34:0];

		if ((st == STEP) && (sub_st == 4'd0))
			mb_r <= rop_is_exp2_r ? {2'd0, expk_val} : y;

		if ((st == FIN) && (sub_st == 4'd0))
			lue_r <= lue;
		if ((st == FIN) && (sub_st == 4'd3))
			nv_r <= nv_comb;
		if ((st == FIN) && (sub_st == 4'd4))
			np_r <= np_comb;
		if ((st == FIN) && (sub_st == 4'd5))
			ne127_r <= ne127;
		if ((st == FIN) && (sub_st == 4'd6))
			nexp_r <= nexp;
		if ((st == FIN) && (sub_st == 4'd7)) begin
			nr_mp1_r   <= nr_mp1_d;
			nr_ep1_r   <= nr_ep1_d;
			nr_up_r    <= nr_up_d;
			nr_carry_r <= nr_carry_d;
		end
		if ((st == FIN) && (sub_st == 4'd8))
			nr_r <= nr;

		if ((load_commit && !load_go_step_r) || (fin_commit && !sres))
			res <= load_commit ? load_res_r : fin;
	end

	/* Control and iterative state registers with async reset */
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st               <= IDLE;
			sub_st           <= 4'd0;
			sh_pre_en_r      <= 1'b0;
			sh_pre_ev0_r     <= 1'b0;
			sh_pre_tps_r     <= 1'b0;
			sh_pre_nw_r      <= 1'b0;
			sh_en_r          <= 1'b0;
			rmask            <= {NPHYS{1'b0}};
			rop              <= 3'd0;
			rop_is_rcp_r     <= 1'b0;
			rop_is_rsq_r     <= 1'b0;
			rop_is_rsq_fsq_r <= 1'b0;
			rop_is_div_r     <= 1'b0;
			rop_is_exp2_r    <= 1'b0;
			rop_is_log2_r    <= 1'b0;
			rop_is_cordic_r  <= 1'b0;
			nsteps_m1_r      <= 6'd29;
			nsteps_init_r    <= 6'd29;
			rrd              <= 7'd0;
			rwarp            <= {WARP_W{1'b0}};
			rgrp             <= {GRP_W{1'b0}};
			rlast            <= 1'b0;
			rsbe             <= {(SBE_W+1){1'b0}};
			li               <= {LW{1'b0}};
			after_q          <= {LW{1'b0}};
			after_nz_q       <= 1'b0;
			step             <= 6'd0;
			step_is_last_r   <= 1'b0;
			ph               <= 1'b0;
			stk              <= 1'b0;
			sres             <= 1'b0;
			qneg             <= 1'b0;
			load_go_step_r   <= 1'b0;
			t0_zero          <= 1'b0;
			ex               <= 12'sd0;
			cx               <= 36'sd0;
			cy               <= 36'sd0;
			z                <= 41'sd0;
			y                <= 42'd0;
			fr               <= 30'd0;
			root             <= 30'd0;
			rem              <= 34'd0;
			n                <= 60'd0;
			fr_q4_r          <= 4'd0;
			fbit_r           <= 1'b0;
			fin_cy_z0_r      <= 1'b0;
			fin_cy_z1_r      <= 1'b0;
			fin_fr_z_r       <= 1'b0;
			fin_rem_nz0_r    <= 1'b0;
			fin_rem_nz1_r    <= 1'b0;
			fin_cy_le0_r     <= 1'b0;
			fin_lv_z_r       <= 1'b0;
			fin_rem_nz_r     <= 1'b0;
			fin_rem_or_stk_r <= 1'b0;
			ns_r             <= 1'b0;
			nst_r            <= 1'b0;
			nz_r             <= 1'b0;
			ne_r             <= 12'd0;
		end else if (sess_abort) begin
			st             <= IDLE;
			sub_st         <= 4'd0;
			sh_pre_en_r    <= 1'b0;
			sh_pre_ev0_r   <= 1'b0;
			sh_pre_tps_r   <= 1'b0;
			sh_pre_nw_r    <= 1'b0;
			sh_en_r        <= 1'b0;
			after_nz_q     <= 1'b0;
			step           <= 6'd0;
			ph             <= 1'b0;
			load_go_step_r <= 1'b0;
			step_is_last_r <= 1'b0;
			stk            <= 1'b0;
			sres           <= 1'b0;
		end else begin
			sh_pre_en_r  <= sh_t2_any;
			sh_pre_ev0_r <= sh_t2_ev0;
			sh_pre_tps_r <= sh_t2_tps;
			sh_pre_nw_r  <= sh_t2_nw;
			sh_en_r      <= sh_pre_en_r;
			case (st)
			IDLE: if (mine) begin
				sub_st           <= 4'd0;
				rmask            <= x_mask[NPHYS-1:0];
				rop              <= x_op;
				rop_is_rcp_r     <= (x_op == ATG_XU_RCP[2:0]);
				rop_is_rsq_r     <= (x_op == ATG_XU_RSQ[2:0]);
				rop_is_rsq_fsq_r <= (x_op == ATG_XU_RSQ[2:0]) || (x_op == ATG_XU_FSQRT[2:0]);
				rop_is_div_r     <= (x_op == ATG_XU_RCP[2:0]) || (x_op == ATG_XU_RSQ[2:0]) || (x_op == ATG_XU_FSQRT[2:0]);
				rop_is_exp2_r    <= (x_op == ATG_XU_EXP2[2:0]);
				rop_is_log2_r    <= (x_op == ATG_XU_LOG2[2:0]);
				rop_is_cordic_r  <= (x_op == ATG_XU_SIN[2:0]) || (x_op == ATG_XU_COS[2:0]);
				nsteps_init_r    <= (x_op == ATG_XU_RCP[2:0]) ? 6'd27 :
					((x_op == ATG_XU_FSQRT[2:0]) || (x_op == ATG_XU_SIN[2:0]) || (x_op == ATG_XU_COS[2:0])) ? 6'd25 : 6'd29;
				rrd              <= x_uop[ATG_UOP_RD +: 7];
				rwarp            <= x_warp;
				rgrp             <= x_grp;
				rlast            <= x_last;
				rsbe             <= x_sbe;
				if (first == NPHYS[LW:0]) begin
					st <= RET;
				end else begin
					li <= first[LW-1:0];
					st <= LOAD;
				end
			end
			LOAD: begin
				sub_st <= sub_st1;
				case (sub_st)
				4'd2: begin
					after_nz_q <= after_nz;
					after_q    <= ~after_rev_n;
				end
				4'd8: begin
					t0_zero <= tsh_ge40;
				end
				4'd11: begin
					load_go_step_r <= load_go_step_w;
				end
				4'd12, 4'd13, 4'd14, 4'd15: begin
					sub_st         <= 4'd0;
					step           <= 6'd0;
					step_is_last_r <= 1'b0;
					ph             <= 1'b0;
					nsteps_m1_r    <= nsteps_init_r;
					stk            <= 1'b0;
					sres           <= !load_go_step_r;
					st             <= load_go_step_r ? STEP : FIN;
					ex             <= ex_l_r;
					qneg           <= tt_r[39];
					cx             <= {1'b0, XU_CG[34:0]};
					cy             <= 36'sd0;
					z              <= z_init;
					y              <= rop_is_exp2_r ? {21'h20000, 21'd0} : {1'b0, lm_r, 17'd0};
					fr             <= rop_is_exp2_r ? as_res_r[29:0] : 30'd0;
					root           <= 30'd0;
					rem            <= rop_is_rcp_r ? {17'h00020, 17'h00000} : 34'd0;
					n              <= {1'b0, lmm, 34'd0};
				end
				default: ;
				endcase
			end
			STEP: begin
				sub_st         <= sub_st1;
				step_is_last_r <= (step == nsteps_m1_r);
				case (sub_st)
				4'd3: begin
					if (rop_is_cordic_r)
						cx <= as_s[35:0];
				end
				4'd4: begin
					if (rop_is_cordic_r)
						cy <= as_s[35:0];
					fr_q4_r <= fr_q4_comb;
				end
				4'd5: begin
					if (rop_is_cordic_r)
						z <= as_s;
					fbit_r <= fr_q4_r[step[1:0]];
				end
				4'd7, 4'd8, 4'd9, 4'd10, 4'd11, 4'd12, 4'd13, 4'd14, 4'd15: begin
					sub_st <= 4'd0;
					step   <= step_last ? 6'd0 : step1;
					if (rop_is_exp2_r && fbit_r)
						y <= {2'd0, acc[77:38]};
					else if (rop_is_log2_r)
						y <= acc[81] ? {1'b0, acc[81:41]} : acc[81:40];
					if (rop_is_log2_r)
						fr <= {fr[28:0], acc[81]};
					if (rop_is_rcp_r || (rop_is_rsq_fsq_r && !ph))
						root <= {root[28:0], rop_is_rcp_r ? !dtr_r[34] : !strl_r[34]};
					if (step_last && rop_is_rsq_r && !ph) begin
						rem <= {17'h00800, 17'h00000};
						n   <= {n[59:30], 30'd0};
						ph  <= 1'b1;
						nsteps_m1_r <= 6'd28;
						stk <= strl_r[34] ? (srem != 34'd0) : (strl_r[33:0] != 34'd0);
					end else begin
						if (rop_is_div_r)
							rem <= (rop_is_rcp_r || ph) ? (!dtr_r[34] ? dtr_r[33:0] : {rem[32:0], 1'b0}) : snext_r;
						if (rop_is_rsq_fsq_r)
							n <= ph ? {n[59:30], n[29], n[27:0], !dtr_r[34]} : {n[57:0], 2'b00};
						if (step_last)
							st <= FIN;
					end
				end
				default: ;
				endcase
			end
			FIN: begin
				sub_st <= sub_st1;
				case (sub_st)
				4'd0: begin
					fin_cy_z0_r   <= (cy[17:0] == 18'd0);
					fin_cy_z1_r   <= (cy[34:18] == 17'd0);
					fin_fr_z_r    <= (fr == 30'd0);
					fin_rem_nz0_r <= (rem[16:0] != 17'd0);
					fin_rem_nz1_r <= (rem[33:17] != 17'd0);
				end
				4'd1: begin
					fin_cy_le0_r     <= cy[35] || (fin_cy_z0_r && fin_cy_z1_r);
					fin_lv_z_r       <= fin_fr_z_r && (lue_r == 11'd0);
					fin_rem_nz_r     <= fin_rem_nz0_r || fin_rem_nz1_r;
					fin_rem_or_stk_r <= fin_rem_nz0_r || fin_rem_nz1_r || stk;
				end
				4'd3: begin
					ns_r  <= ns_comb;
					nst_r <= nst_comb;
					nz_r  <= nz_comb;
					ne_r  <= ne_comb;
				end
				4'd9, 4'd10, 4'd11, 4'd12, 4'd13, 4'd14, 4'd15: begin
					sub_st <= 4'd0;
					st     <= STORE;
				end
				default: ;
				endcase
			end
			STORE: begin
				sub_st <= 4'd0;
				if (!after_nz_q) begin
					st <= RET;
				end else begin
					li <= after_q;
					st <= LOAD;
				end
			end
			default: if (l_ready) begin
				st <= IDLE;
			end
			endcase
		end
	end

	assign l_valid = !sess_abort && (st == RET);
	assign l_warp  = rwarp;
	assign l_grp   = rgrp;
	assign l_rd    = rrd;
	assign l_data  = rq;
	assign l_lanes = rmask;
	assign l_wr    = 1'b1;
	assign l_last  = rlast;
	assign l_sbe   = rsbe;
	assign l_cls   = ATG_CLS_X;

	wire unused_ok = &{1'b0, x_pc, x_b, x_c, x_mask[2*NPHYS-1:NPHYS], x_info, x_uop,
		co_u, as_co_u, acc[83:82], y[41], esh[10:4],
		nr_mp1_r[23], np_bot_nz_u, m0_p[41], m1_p[41:34], m2_p[41], (NWARPS != 0)};
endmodule

`default_nettype wire
