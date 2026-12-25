/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_fp_div: fp32 divider a / b, 1 quotient bit per cycle.
 * RNE, denormals flushed, canonical NaN 0x7FC00000.
 * Two-stage pipelined post-normalization/rounding for >= 200 MHz.
 * See spec/library/fp/am_fp_div.md.
 */

`timescale 1ns / 1ps
`default_nettype none

(* keep_hierarchy = "yes" *)
module am_fp_div (
	input wire clk,
	input wire rst_n,
	input wire i_start,
	input wire [31:0] i_a,
	input wire [31:0] i_b,
	output wire busy,
	output reg o_done,
	output reg [31:0] o_r
);
	wire rst_sync = !rst_n;

	wire [7:0] ea = i_a[30:23];
	wire [7:0] eb = i_b[30:23];
	wire ea_ff_lo = &ea[5:0];
	wire ea_z_lo  = (ea[5:0] == 6'd0);
	wire eb_ff_lo = &eb[5:0];
	wire eb_z_lo  = (eb[5:0] == 6'd0);
	wire za = (ea[7:6] == 2'b00) && ea_z_lo;
	wire zb = (eb[7:6] == 2'b00) && eb_z_lo;
	wire ea_ff = (ea[7:6] == 2'b11) && ea_ff_lo;
	wire eb_ff = (eb[7:6] == 2'b11) && eb_ff_lo;
	wire sp_a = za || ea_ff;
	wire sp_b = zb || eb_ff;

	wire ma_nz_0 = (i_a[5:0]   != 6'd0);
	wire ma_nz_1 = (i_a[11:6]  != 6'd0);
	wire ma_nz_2 = (i_a[17:12] != 6'd0);
	wire ma_nz_3 = (i_a[22:18] != 5'd0);
	(* keep = "true" *) wire ma_nz = ma_nz_0 || ma_nz_1 || ma_nz_2 || ma_nz_3;

	wire mb_nz_0 = (i_b[5:0]   != 6'd0);
	wire mb_nz_1 = (i_b[11:6]  != 6'd0);
	wire mb_nz_2 = (i_b[17:12] != 6'd0);
	wire mb_nz_3 = (i_b[22:18] != 5'd0);
	(* keep = "true" *) wire mb_nz = mb_nz_0 || mb_nz_1 || mb_nz_2 || mb_nz_3;

	wire s = i_a[31] ^ i_b[31];
	wire [23:0] ma = {1'b1, i_a[22:0]};
	wire [23:0] mb = {1'b1, i_b[22:0]};

	(* keep = "true" *) reg prep_ctrl_a, prep_ctrl_a0, prep_ctrl_a1, prep_ctrl_b, prep_ctrl_b0, prep_ctrl_b1, prep_ctrl_c, prep_ctrl_c2, prep_ctrl_c2b, prep_ctrl_p, prep_ctrl_p1;
	(* keep = "true" *) reg run_ctrl_a, run_ctrl_b, run_ctrl_c, run_q0a, run_q0b, run_q1a, run_q1b, run_r0a, run_r0b, run_r1a, run_r1b;
	reg r_last;
	(* keep = "true" *) reg round_s1_ctrl, round_s1_r, round_s1_a0, round_s1_a1, round_s1_b0, round_s1_b1, round_s1_c, round_s1_c2;
	(* keep = "true" *) reg round_s2_ctrl, round_s2_ctrl1, round_s2_clr, round_s2_clr2, round_s2_clr2b, round_s2_a0, round_s2_a1, round_s2_b0, round_s2_b1;
	reg sgn;
	(* keep = "true" *) reg r_sp_any, r_sp_any_r0, r_sp_any_r1, r_sp_any_out, r_sp_any_out1, r_sp_any_out2, r_sp_any_out2b, r_sp_nan, r_sp_exp_ff;
	(* keep = "true" *) reg r_ma_lt_mb_a, r_ma_lt_mb_b;
	(* keep = "true" *) reg r_last0, r_last1, r_last1_run;
	(* keep = "true" *) reg r_idle_ctrl, r_idle_p0, r_idle_p1, r_idle_c0, r_idle_c1, r_idle_c2;
	(* keep = "true" *) reg r_idle_m0a, r_idle_m0b, r_idle_m1a, r_idle_m1b;
	(* keep = "true" *) reg r_idle_d0a, r_idle_d0b, r_idle_d1a, r_idle_d1b;
	(* keep = "true" *) reg r_idle_d2a, r_idle_d2b, r_idle_d3a, r_idle_d3b;
	(* keep = "true" *) reg r_idle_d0c, r_idle_d0d, r_idle_d1c, r_idle_d1d;
	(* keep = "true" *) reg r_idle_d2c, r_idle_d2d, r_idle_d3c, r_idle_d3d;
	(* keep = "true" *) reg r_idle_ea, r_idle_eb;
	(* extract_reset = "no" *) reg [9:0] r_eab;
	(* extract_reset = "no" *) reg [23:0] r_ma;
	(* keep = "true" *) reg r_round_up_a0, r_round_up_a1, r_round_up_ac0, r_round_up_ac1, r_round_up_be0, r_round_up_be1, r_round_up_bm;
	(* extract_reset = "no" *) reg [24:0] r_m0_inc;
	(* keep = "true" *) reg r_m0_inc_c_e0, r_m0_inc_c_e1, r_m0_inc_c_a0, r_m0_inc_c_a1, r_m0_inc_c_b;
	(* extract_reset = "no" *) reg [7:0] r_ef_0, r_ef_1;
	(* keep = "true" *) reg r_mz_0_a, r_mz_0_b;
	(* keep = "true" *) reg r_mz_1_a, r_mz_1_b;
	reg [4:0] cnt;
	reg [9:0] e;
	(* extract_reset = "no" *) reg [23:0] d_lo, d_lo_b, d_hi, d_hi_b;
	(* extract_reset = "no" *) reg [25:0] rem;
	(* extract_reset = "no" *) reg [24:0] q_reg;

	assign busy = prep_ctrl_a || run_ctrl_a || round_s1_ctrl || round_s2_ctrl;

	/* 26-bit remainder subtractors (split borrow-out load <= 14 per copy) */
	wire [25:0] rem_d_lo, rem_d_lo_b, rem_d_hi, rem_d_hi_b;
	wire rd_bo_lo, rd_bo_lo_b, rd_bo_hi, rd_bo_hi_b;
	am_sub #(.W(26)) u_rem_d_lo   (.a(rem), .b({2'b00, d_lo}),   .bi(1'b0), .d(rem_d_lo),   .bo(rd_bo_lo));
	am_sub #(.W(26)) u_rem_d_lo_b (.a(rem), .b({2'b00, d_lo_b}), .bi(1'b0), .d(rem_d_lo_b), .bo(rd_bo_lo_b));
	am_sub #(.W(26)) u_rem_d_hi   (.a(rem), .b({2'b00, d_hi}),   .bi(1'b0), .d(rem_d_hi),   .bo(rd_bo_hi));
	am_sub #(.W(26)) u_rem_d_hi_b (.a(rem), .b({2'b00, d_hi_b}), .bi(1'b0), .d(rem_d_hi_b), .bo(rd_bo_hi_b));

	wire [24:0] rem_next_shift;
	assign rem_next_shift[5:0]   = rd_bo_lo   ? rem[5:0]   : rem_d_lo[5:0];
	assign rem_next_shift[12:6]  = rd_bo_lo_b ? rem[12:6]  : rem_d_lo_b[12:6];
	assign rem_next_shift[18:13] = rd_bo_hi   ? rem[18:13] : rem_d_hi[18:13];
	assign rem_next_shift[24:19] = rd_bo_hi_b ? rem[24:19] : rem_d_hi_b[24:19];

	/* ma < mb via am_sub borrow-out */
	wire [22:0] ma_mb_unused;
	wire ma_lt_mb_raw;
	am_sub #(.W(23)) u_ma_lt_mb (.a(i_a[22:0]), .b(i_b[22:0]), .bi(1'b0), .d(ma_mb_unused), .bo(ma_lt_mb_raw));

	/* Exponent difference */
	wire [9:0] eab, e_n;
	wire [4:0] cnt_m1;
	wire eab_bo_unused, en_co_unused, cm_bo_unused;
	am_sub #(.W(10)) u_eab (.a({2'b00, ea}), .b({2'b00, eb}), .bi(1'b0), .d(eab), .bo(eab_bo_unused));
	am_add #(.W(10)) u_e_n (.a(r_eab), .b(10'd126), .ci(!r_ma_lt_mb_a), .s(e_n), .co(en_co_unused));
	am_sub #(.W(5)) u_cnt (.a(cnt), .b(5'd0), .bi(1'b1), .d(cnt_m1), .bo(cm_bo_unused));

	wire [24:0] q_n = {q_reg[23:0], !rd_bo_hi_b};

	(* keep = "true" *) wire [12:0] rem_init_lo = r_ma_lt_mb_a ? {r_ma[11:0], 1'b0} : r_ma[12:0];
	(* keep = "true" *) wire [24:13] rem_init_hi = r_ma_lt_mb_b ? r_ma[23:12] : {1'b0, r_ma[23:13]};

	/* round_s1 stage */
	wire [24:0] m0_inc_w;
	wire [9:0] e_p1_w;
	wire m0_co_unused, ep1_co_unused;
	am_add #(.W(25)) u_m0 (.a({1'b0, q_reg[24:1]}), .b(25'd1), .ci(1'b0), .s(m0_inc_w), .co(m0_co_unused));
	am_add #(.W(10)) u_ef (.a(e), .b(10'd1), .ci(1'b0), .s(e_p1_w), .co(ep1_co_unused));

	wire round_up_w = q_reg[0] && (q_reg[1] || (rem[25:1] != 25'd0));
	(* keep = "true" *) wire ovf_0_w = !e[9] && (e[8] || (&e[7:0]));
	(* keep = "true" *) wire udf_0_w = e[9] || (e[8:0] == 9'd0);
	(* keep = "true" *) wire ovf_1_w = !e[9] && (e[8] || (&e[7:1]));
	(* keep = "true" *) wire udf_1_w = e[9] && (e != 10'h3FF);

	wire [7:0] ef_0_w = ovf_0_w ? 8'hFF : (udf_0_w ? 8'h00 : e[7:0]);
	wire [7:0] ef_1_w = ovf_1_w ? 8'hFF : (udf_1_w ? 8'h00 : e_p1_w[7:0]);
	wire mz_0_w = ovf_0_w || udf_0_w;
	wire mz_1_w = ovf_1_w || udf_1_w;

	wire unused_m = &{1'b0, rem_d_lo[25:6], rem_d_lo_b[25:13], rem_d_lo_b[5:0],
		rem_d_hi[25:19], rem_d_hi[12:0], rem_d_hi_b[25], rem_d_hi_b[18:0],
		rd_bo_lo_b, rd_bo_hi, rd_bo_lo, e_p1_w[9:8],
		ma_mb_unused, eab_bo_unused, en_co_unused, cm_bo_unused, m0_co_unused, ep1_co_unused};

	(* keep = "true" *) wire sp_nan = (ea_ff && (ma_nz || eb_ff)) || (eb_ff && mb_nz) || (za && zb);
	(* keep = "true" *) wire sp_exp_ff = ea_ff || zb || (eb_ff && mb_nz);
	wire sp_any = sp_a || sp_b;
	(* keep = "true" *) wire start_ok_a = i_start && r_idle_ctrl;
	(* keep = "true" *) wire start_ok_p0 = i_start && r_idle_p0;
	(* keep = "true" *) wire start_ok_p1 = i_start && r_idle_p1;
	(* keep = "true" *) wire start_ok_c0 = i_start && r_idle_c0;
	(* keep = "true" *) wire start_ok_c1 = i_start && r_idle_c1;
	(* keep = "true" *) wire start_ok_c2 = i_start && r_idle_c2;

	(* keep = "true" *) wire start_d0a = i_start && r_idle_d0a;
	(* keep = "true" *) wire start_d0b = i_start && r_idle_d0b;
	(* keep = "true" *) wire start_d1a = i_start && r_idle_d1a;
	(* keep = "true" *) wire start_d1b = i_start && r_idle_d1b;
	(* keep = "true" *) wire start_d2a = i_start && r_idle_d2a;
	(* keep = "true" *) wire start_d2b = i_start && r_idle_d2b;
	(* keep = "true" *) wire start_d3a = i_start && r_idle_d3a;
	(* keep = "true" *) wire start_d3b = i_start && r_idle_d3b;
	(* keep = "true" *) wire start_d0c = i_start && r_idle_d0c;
	(* keep = "true" *) wire start_d0d = i_start && r_idle_d0d;
	(* keep = "true" *) wire start_d1c = i_start && r_idle_d1c;
	(* keep = "true" *) wire start_d1d = i_start && r_idle_d1d;
	(* keep = "true" *) wire start_d2c = i_start && r_idle_d2c;
	(* keep = "true" *) wire start_d2d = i_start && r_idle_d2d;
	(* keep = "true" *) wire start_d3c = i_start && r_idle_d3c;
	(* keep = "true" *) wire start_d3d = i_start && r_idle_d3d;
	(* keep = "true" *) wire start_m0a = i_start && r_idle_m0a;
	(* keep = "true" *) wire start_m0b = i_start && r_idle_m0b;
	(* keep = "true" *) wire start_m1a = i_start && r_idle_m1a;
	(* keep = "true" *) wire start_m1b = i_start && r_idle_m1b;
	(* keep = "true" *) wire start_eab_a = i_start && r_idle_ea;
	(* keep = "true" *) wire start_eab_b = i_start && r_idle_eb;

	(* keep = "true" *) wire prep_sp_a0 = prep_ctrl_a0 && r_sp_any_out;
	(* keep = "true" *) wire prep_sp_a1 = prep_ctrl_a1 && r_sp_any_out;
	(* keep = "true" *) wire prep_sp_b0 = prep_ctrl_b0 && r_sp_any_out;
	(* keep = "true" *) wire prep_sp_b1 = prep_ctrl_b1 && r_sp_any_out;
	(* keep = "true" *) wire idle_set0  = (prep_ctrl_c && r_sp_any_out) || round_s2_clr;
	(* keep = "true" *) wire idle_set1  = (prep_ctrl_p && r_sp_any_out) || round_s2_ctrl;
	(* keep = "true" *) wire idle_set1b = (prep_ctrl_p1 && r_sp_any_out1) || round_s2_ctrl1;
	(* keep = "true" *) wire idle_set2  = (prep_ctrl_c2 && r_sp_any_out2) || round_s2_clr2;
	(* keep = "true" *) wire idle_set2b = (prep_ctrl_c2b && r_sp_any_out2b) || round_s2_clr2b;

	(* keep = "true" *) wire ce_q0a = run_q0a || prep_ctrl_a0;
	(* keep = "true" *) wire ce_q0b = run_q0b || prep_ctrl_a1;
	(* keep = "true" *) wire ce_q1a = run_q1a || prep_ctrl_b0;
	(* keep = "true" *) wire ce_q1b = run_q1b || prep_ctrl_b1;
	(* keep = "true" *) wire ce_r0a = run_r0a || prep_ctrl_a0;
	(* keep = "true" *) wire ce_r0b = run_r0b || prep_ctrl_a1;
	(* keep = "true" *) wire ce_r1a = run_r1a || prep_ctrl_b0;
	(* keep = "true" *) wire ce_r1b = run_r1b || prep_ctrl_b1;

	wire [31:0] sp_or_val = {!r_sp_nan && sgn, {8{r_sp_exp_ff}}, r_sp_nan, 22'd0};

	/* round_s2 stage */
	(* keep = "true" *) wire use_e1_0 = r_round_up_be0 && r_m0_inc_c_e0;
	(* keep = "true" *) wire use_e1_1 = r_round_up_be1 && r_m0_inc_c_e1;
	wire [7:0] s2_e = {use_e1_1 ? r_ef_1[7:4] : r_ef_0[7:4], use_e1_0 ? r_ef_1[3:0] : r_ef_0[3:0]};
	(* keep = "true" *) wire mz_s2_a0 = (r_round_up_ac0 && r_m0_inc_c_a0) ? r_mz_1_a : r_mz_0_a;
	(* keep = "true" *) wire mz_s2_a1 = (r_round_up_ac1 && r_m0_inc_c_a1) ? r_mz_1_a : r_mz_0_a;
	(* keep = "true" *) wire mz_s2_b = (r_round_up_bm && r_m0_inc_c_b) ? r_mz_1_b : r_mz_0_b;
	wire [22:0] s2_m;
	assign s2_m[7:0]   = mz_s2_a0 ? 8'd0 : (r_round_up_a0 ? r_m0_inc[7:0]   : q_reg[8:1]);
	assign s2_m[15:8]  = mz_s2_a1 ? 8'd0 : (r_round_up_a1 ? r_m0_inc[15:8]  : q_reg[16:9]);
	assign s2_m[22:16] = mz_s2_b  ? 7'd0 : (r_round_up_bm ? r_m0_inc[22:16] : q_reg[23:17]);
	wire [31:0] s2_or_val = {sgn, s2_e, s2_m};

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			o_done <= 1'b0;
			r_idle_ctrl <= 1'b1;
			r_idle_p0 <= 1'b1;
			r_idle_p1 <= 1'b1;
			r_idle_c0 <= 1'b1;
			r_idle_c1 <= 1'b1;
			r_idle_c2 <= 1'b1;
			r_idle_m0a <= 1'b1;
			r_idle_m0b <= 1'b1;
			r_idle_m1a <= 1'b1;
			r_idle_m1b <= 1'b1;
			r_idle_d0a <= 1'b1;
			r_idle_d0b <= 1'b1;
			r_idle_d1a <= 1'b1;
			r_idle_d1b <= 1'b1;
			r_idle_d2a <= 1'b1;
			r_idle_d2b <= 1'b1;
			r_idle_d3a <= 1'b1;
			r_idle_d3b <= 1'b1;
			r_idle_d0c <= 1'b1;
			r_idle_d0d <= 1'b1;
			r_idle_d1c <= 1'b1;
			r_idle_d1d <= 1'b1;
			r_idle_d2c <= 1'b1;
			r_idle_d2d <= 1'b1;
			r_idle_d3c <= 1'b1;
			r_idle_d3d <= 1'b1;
			r_idle_ea  <= 1'b1;
			r_idle_eb  <= 1'b1;
			prep_ctrl_a <= 1'b0;
			prep_ctrl_a0 <= 1'b0;
			prep_ctrl_a1 <= 1'b0;
			prep_ctrl_b <= 1'b0;
			prep_ctrl_b0 <= 1'b0;
			prep_ctrl_b1 <= 1'b0;
			prep_ctrl_c <= 1'b0;
			prep_ctrl_c2 <= 1'b0;
			prep_ctrl_c2b <= 1'b0;
			prep_ctrl_p <= 1'b0;
			prep_ctrl_p1 <= 1'b0;
			run_ctrl_a <= 1'b0;
			run_ctrl_b <= 1'b0;
			run_ctrl_c <= 1'b0;
			run_q0a <= 1'b0;
			run_q0b <= 1'b0;
			run_q1a <= 1'b0;
			run_q1b <= 1'b0;
			run_r0a <= 1'b0;
			run_r0b <= 1'b0;
			run_r1a <= 1'b0;
			run_r1b <= 1'b0;
			r_last0 <= 1'b0;
			r_last1 <= 1'b0;
			r_last1_run <= 1'b0;
			round_s1_ctrl <= 1'b0;
			round_s1_r <= 1'b0;
			round_s1_a0 <= 1'b0;
			round_s1_a1 <= 1'b0;
			round_s1_b0 <= 1'b0;
			round_s1_b1 <= 1'b0;
			round_s1_c <= 1'b0;
			round_s1_c2 <= 1'b0;
			round_s2_ctrl <= 1'b0;
			round_s2_ctrl1 <= 1'b0;
			round_s2_clr <= 1'b0;
			round_s2_clr2 <= 1'b0;
			round_s2_clr2b <= 1'b0;
			round_s2_a0 <= 1'b0;
			round_s2_a1 <= 1'b0;
			round_s2_b0 <= 1'b0;
			round_s2_b1 <= 1'b0;
		end else begin
			o_done <= (prep_ctrl_b && r_sp_any_out) || round_s2_ctrl;

			if (start_ok_c0) begin
				r_idle_ctrl <= 1'b0;
				r_idle_p0 <= 1'b0;
				r_idle_p1 <= 1'b0;
				r_idle_c0 <= 1'b0;
				r_idle_c1 <= 1'b0;
				r_idle_c2 <= 1'b0;
				r_idle_m0a <= 1'b0;
			end else if (idle_set0) begin
				r_idle_ctrl <= 1'b1;
				r_idle_p0 <= 1'b1;
				r_idle_p1 <= 1'b1;
				r_idle_c0 <= 1'b1;
				r_idle_c1 <= 1'b1;
				r_idle_c2 <= 1'b1;
				r_idle_m0a <= 1'b1;
			end

			if (start_ok_c1) begin
				r_idle_m0b <= 1'b0;
				r_idle_m1a <= 1'b0;
				r_idle_m1b <= 1'b0;
				r_idle_d0a <= 1'b0;
				r_idle_d0b <= 1'b0;
				r_idle_d1a <= 1'b0;
			end else if (idle_set1) begin
				r_idle_m0b <= 1'b1;
				r_idle_m1a <= 1'b1;
				r_idle_m1b <= 1'b1;
				r_idle_d0a <= 1'b1;
				r_idle_d0b <= 1'b1;
				r_idle_d1a <= 1'b1;
			end

			if (start_ok_c1) begin
				r_idle_d0c <= 1'b0;
				r_idle_d0d <= 1'b0;
				r_idle_d1c <= 1'b0;
			end else if (idle_set1b) begin
				r_idle_d0c <= 1'b1;
				r_idle_d0d <= 1'b1;
				r_idle_d1c <= 1'b1;
			end

			if (start_ok_c2) begin
				r_idle_d1b <= 1'b0;
				r_idle_d2a <= 1'b0;
				r_idle_d2b <= 1'b0;
				r_idle_d3a <= 1'b0;
				r_idle_d3b <= 1'b0;
				r_idle_ea  <= 1'b0;
				r_idle_eb  <= 1'b0;
			end else if (idle_set2) begin
				r_idle_d1b <= 1'b1;
				r_idle_d2a <= 1'b1;
				r_idle_d2b <= 1'b1;
				r_idle_d3a <= 1'b1;
				r_idle_d3b <= 1'b1;
				r_idle_ea  <= 1'b1;
				r_idle_eb  <= 1'b1;
			end

			if (start_ok_c2) begin
				r_idle_d1d <= 1'b0;
				r_idle_d2c <= 1'b0;
				r_idle_d2d <= 1'b0;
				r_idle_d3c <= 1'b0;
				r_idle_d3d <= 1'b0;
			end else if (idle_set2b) begin
				r_idle_d1d <= 1'b1;
				r_idle_d2c <= 1'b1;
				r_idle_d2d <= 1'b1;
				r_idle_d3c <= 1'b1;
				r_idle_d3d <= 1'b1;
			end

			if (start_ok_p0) begin
				prep_ctrl_a <= 1'b1;
				prep_ctrl_a0 <= 1'b1;
				prep_ctrl_a1 <= 1'b1;
				prep_ctrl_b <= 1'b1;
			end else if (prep_ctrl_p) begin
				prep_ctrl_a <= 1'b0;
				prep_ctrl_a0 <= 1'b0;
				prep_ctrl_a1 <= 1'b0;
				prep_ctrl_b <= 1'b0;
			end

			if (start_ok_p1) begin
				prep_ctrl_b0 <= 1'b1;
				prep_ctrl_b1 <= 1'b1;
				prep_ctrl_c <= 1'b1;
				prep_ctrl_c2 <= 1'b1;
				prep_ctrl_c2b <= 1'b1;
				prep_ctrl_p <= 1'b1;
				prep_ctrl_p1 <= 1'b1;
			end else if (prep_ctrl_a) begin
				prep_ctrl_b0 <= 1'b0;
				prep_ctrl_b1 <= 1'b0;
				prep_ctrl_c <= 1'b0;
				prep_ctrl_c2 <= 1'b0;
				prep_ctrl_c2b <= 1'b0;
				prep_ctrl_p <= 1'b0;
				prep_ctrl_p1 <= 1'b0;
			end

			if (prep_ctrl_a && !r_sp_any_r0) begin
				run_ctrl_a <= 1'b1;
				run_ctrl_b <= 1'b1;
				run_ctrl_c <= 1'b1;
				run_q0a <= 1'b1;
				run_q0b <= 1'b1;
			end else if (run_ctrl_c && r_last0) begin
				run_ctrl_a <= 1'b0;
				run_ctrl_b <= 1'b0;
				run_ctrl_c <= 1'b0;
				run_q0a <= 1'b0;
				run_q0b <= 1'b0;
			end

			if (prep_ctrl_b && !r_sp_any_r1) begin
				run_q1a <= 1'b1;
				run_q1b <= 1'b1;
				run_r0a <= 1'b1;
				run_r0b <= 1'b1;
				run_r1a <= 1'b1;
				run_r1b <= 1'b1;
			end else if (run_ctrl_b && r_last1_run) begin
				run_q1a <= 1'b0;
				run_q1b <= 1'b0;
				run_r0a <= 1'b0;
				run_r0b <= 1'b0;
				run_r1a <= 1'b0;
				run_r1b <= 1'b0;
			end

			if (prep_ctrl_b) begin
				r_last0 <= 1'b0;
				r_last1 <= 1'b0;
				r_last1_run <= 1'b0;
			end else if (run_ctrl_c) begin
				r_last0 <= (cnt == 5'd1);
				r_last1 <= (cnt == 5'd1);
				r_last1_run <= (cnt == 5'd1);
			end

			if (run_ctrl_b && r_last1) begin
				round_s1_ctrl <= 1'b1;
				round_s1_r <= 1'b1;
				round_s1_a0 <= 1'b1;
				round_s1_a1 <= 1'b1;
				round_s1_b0 <= 1'b1;
				round_s1_b1 <= 1'b1;
				round_s1_c <= 1'b1;
				round_s1_c2 <= 1'b1;
			end else if (round_s1_ctrl) begin
				round_s1_ctrl <= 1'b0;
				round_s1_r <= 1'b0;
				round_s1_a0 <= 1'b0;
				round_s1_a1 <= 1'b0;
				round_s1_b0 <= 1'b0;
				round_s1_b1 <= 1'b0;
				round_s1_c <= 1'b0;
				round_s1_c2 <= 1'b0;
			end

			if (round_s1_r) begin
				round_s2_ctrl <= 1'b1;
				round_s2_ctrl1 <= 1'b1;
				round_s2_clr <= 1'b1;
				round_s2_clr2 <= 1'b1;
				round_s2_clr2b <= 1'b1;
				round_s2_a0 <= 1'b1;
				round_s2_a1 <= 1'b1;
				round_s2_b0 <= 1'b1;
				round_s2_b1 <= 1'b1;
			end else if (round_s2_clr) begin
				round_s2_ctrl <= 1'b0;
				round_s2_ctrl1 <= 1'b0;
				round_s2_clr <= 1'b0;
				round_s2_clr2 <= 1'b0;
				round_s2_clr2b <= 1'b0;
				round_s2_a0 <= 1'b0;
				round_s2_a1 <= 1'b0;
				round_s2_b0 <= 1'b0;
				round_s2_b1 <= 1'b0;
			end
		end
	end

	always @(posedge clk) begin
		if (start_ok_a) begin
			sgn <= s;
			r_sp_any <= sp_any;
			r_sp_any_r0 <= sp_any;
			r_sp_any_r1 <= sp_any;
			r_sp_any_out <= sp_any;
			r_sp_any_out1 <= sp_any;
			r_sp_any_out2 <= sp_any;
			r_sp_any_out2b <= sp_any;
			r_sp_nan <= sp_nan;
			r_sp_exp_ff <= sp_exp_ff;
			r_ma_lt_mb_a <= ma_lt_mb_raw;
			r_ma_lt_mb_b <= ma_lt_mb_raw;
		end

		if (round_s1_ctrl) begin
			r_round_up_a0 <= round_up_w;
			r_round_up_a1 <= round_up_w;
			r_round_up_ac0 <= round_up_w;
			r_round_up_ac1 <= round_up_w;
			r_round_up_be0 <= round_up_w;
			r_round_up_be1 <= round_up_w;
			r_round_up_bm <= round_up_w;
			r_mz_0_a <= mz_0_w;
			r_mz_0_b <= mz_0_w;
			r_mz_1_a <= mz_1_w;
			r_mz_1_b <= mz_1_w;
		end

		if (start_eab_a)
			r_eab[4:0] <= eab[4:0];
		if (start_eab_b)
			r_eab[9:5] <= eab[9:5];
		if (prep_ctrl_c) begin
			e <= e_n;
			cnt <= 5'd24;
		end else if (run_ctrl_c) begin
			cnt <= cnt_m1;
		end

		if (start_m0a)
			r_ma[5:0] <= ma[5:0];
		if (start_m0b)
			r_ma[11:6] <= ma[11:6];
		if (start_m1a)
			r_ma[17:12] <= ma[17:12];
		if (start_m1b)
			r_ma[23:18] <= ma[23:18];

		if (start_d0a)
			d_lo[5:0] <= mb[5:0];
		if (start_d0b)
			d_lo[11:6] <= mb[11:6];
		if (start_d1a)
			d_lo[17:12] <= mb[17:12];
		if (start_d1b)
			d_lo[23:18] <= mb[23:18];
		if (start_d0c)
			d_lo_b[5:0] <= mb[5:0];
		if (start_d0d)
			d_lo_b[11:6] <= mb[11:6];
		if (start_d1c)
			d_lo_b[17:12] <= mb[17:12];
		if (start_d1d)
			d_lo_b[23:18] <= mb[23:18];
		if (start_d2a)
			d_hi[5:0] <= mb[5:0];
		if (start_d2b)
			d_hi[11:6] <= mb[11:6];
		if (start_d3a)
			d_hi[17:12] <= mb[17:12];
		if (start_d3b)
			d_hi[23:18] <= mb[23:18];
		if (start_d2c)
			d_hi_b[5:0] <= mb[5:0];
		if (start_d2d)
			d_hi_b[11:6] <= mb[11:6];
		if (start_d3c)
			d_hi_b[17:12] <= mb[17:12];
		if (start_d3d)
			d_hi_b[23:18] <= mb[23:18];

		if (ce_q0a)
			q_reg[5:0] <= !run_q0a ? 6'd0 : q_n[5:0];
		if (ce_q0b)
			q_reg[12:6] <= !run_q0b ? 7'd0 : q_n[12:6];
		if (ce_q1a)
			q_reg[18:13] <= !run_q1a ? 6'd0 : q_n[18:13];
		if (ce_q1b)
			q_reg[24:19] <= !run_q1b ? 6'd0 : q_n[24:19];

		if (ce_r0a)
			rem[5:0] <= !run_r0a ? rem_init_lo[5:0] : {rem_next_shift[4:0], 1'b0};
		if (ce_r0b)
			rem[12:6] <= !run_r0b ? rem_init_lo[12:6] : rem_next_shift[11:5];
		if (ce_r1a)
			rem[18:13] <= !run_r1a ? rem_init_hi[18:13] : rem_next_shift[17:12];
		if (ce_r1b)
			rem[25:19] <= !run_r1b ? {1'b0, rem_init_hi[24:19]} : rem_next_shift[24:18];

		if (round_s1_a0)
			r_m0_inc[7:0] <= m0_inc_w[7:0];
		if (round_s1_a1)
			r_m0_inc[15:8] <= m0_inc_w[15:8];
		if (round_s1_b0)
			r_m0_inc[20:16] <= m0_inc_w[20:16];
		if (round_s1_b1)
			r_m0_inc[24:21] <= m0_inc_w[24:21];
		if (round_s1_c2) begin
			r_m0_inc_c_e0 <= m0_inc_w[24];
			r_m0_inc_c_e1 <= m0_inc_w[24];
			r_m0_inc_c_a0 <= m0_inc_w[24];
			r_m0_inc_c_a1 <= m0_inc_w[24];
			r_m0_inc_c_b  <= m0_inc_w[24];
		end
		if (round_s1_c) begin
			r_ef_0 <= ef_0_w;
			r_ef_1 <= ef_1_w;
		end

		if (prep_sp_a0)
			o_r[7:0] <= sp_or_val[7:0];
		else if (round_s2_a0)
			o_r[7:0] <= s2_or_val[7:0];

		if (prep_sp_a1)
			o_r[15:8] <= sp_or_val[15:8];
		else if (round_s2_a1)
			o_r[15:8] <= s2_or_val[15:8];

		if (prep_sp_b0)
			o_r[23:16] <= sp_or_val[23:16];
		else if (round_s2_b0)
			o_r[23:16] <= s2_or_val[23:16];

		if (prep_sp_b1)
			o_r[31:24] <= sp_or_val[31:24];
		else if (round_s2_b1)
			o_r[31:24] <= s2_or_val[31:24];
	end
endmodule

`default_nettype wire
