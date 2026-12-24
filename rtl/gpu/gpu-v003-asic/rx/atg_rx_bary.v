/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_bary: High-Performance Parallel Plane Evaluator & Barycentric Engine.
 *
 * Evaluates the four linear planes (Z, 1/W, B0/W, B1/W) across all 4 quad lanes
 * in parallel with pipelined arithmetic, eliminating the ~200 cycle serial bottleneck.
 * Features 4 parallel fp-div units and dedicated 4-lane 2-stage fp multiply/add pipelines.
 *
 * Fully compliant with Verilog-2005; zero raw arithmetic operators.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx_bary (
	input wire clk,
	input wire rst_n,
	input wire i_start,
	input wire i_dz,
	input wire i_ms2,
	input wire [383:0] i_pl,	/* (z, 1/w, b0/w, b1/w) x (A, B, C) */
	input wire [15:0] i_qx,
	input wire [15:0] i_qy,
	input wire [15:0] i_bx0,
	input wire [15:0] i_by0,
	input wire [11:0] i_osel,
	output wire busy,
	output reg o_done,
	output wire [127:0] o_b0,
	output wire [127:0] o_b1,
	output wire [127:0] o_b2,
	output wire [127:0] o_z,
	output wire [127:0] o_ds
);
	localparam [2:0] S_IDLE = 3'd0, S_PREP1 = 3'd1, S_PREP2 = 3'd2,
		S_PL = 3'd3, S_DIV = 3'd4, S_BC = 3'd5, S_DZ = 3'd6, S_PREP0 = 3'd7;
	localparam [31:0] ONE = 32'h3F800000;

	(* keep = "true", equivalent_register_removal = "no" *) reg [11:0]  bary_rst_n_l1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [111:0] bary_rst_n_l2;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			bary_rst_n_l1 <= 12'd0;
		else
			bary_rst_n_l1 <= 12'hFFF;
	end
	genvar gr_b;
	generate
		for (gr_b = 0; gr_b < 7; gr_b = gr_b + 1) begin : g_bary_rst_l2
			always @(posedge clk or negedge bary_rst_n_l1[5 + gr_b]) begin
				if (!bary_rst_n_l1[5 + gr_b])
					bary_rst_n_l2[16*gr_b +: 16] <= 16'd0;
				else
					bary_rst_n_l2[16*gr_b +: 16] <= 16'hFFFF;
			end
		end
	endgenerate
	(* max_fanout = 16 *) reg [2:0] st;
	(* max_fanout = 16 *) reg [5:0] c;
	wire [5:0] c1;
	wire c1_co_unused;
	am_add #(.W(6)) u_c1 (.a(c), .b(6'd0), .ci(1'b1), .s(c1), .co(c1_co_unused));
	(* keep = "true", dont_touch = "true" *) reg [47:0] st_g;
	(* keep = "true", dont_touch = "true" *) reg [95:0] c_g;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_div_start;
	(* keep = "true", dont_touch = "true" *) reg [23:0] r_st_idle_pl;
	(* keep = "true", dont_touch = "true" *) reg [15:0] r_st_idle_coord;
	(* keep = "true", dont_touch = "true" *) reg [11:0] r_st_prep0, r_st_prep1;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_st_prep0_rep;
	(* keep = "true", dont_touch = "true" *) reg [7:0] r_st_prep1_b;
	(* keep = "true", dont_touch = "true" *) reg [15:0] r_st_prep2_c5;
	(* keep = "true", dont_touch = "true" *) reg [31:0] r_is_pl_fmb, r_pl_c0_fmb, r_dz_c0_fmb;
	(* keep = "true", dont_touch = "true" *) reg [31:0] r_is_bc_fma, r_is_bc_fmb, r_is_bc_fa1, r_is_bc_fa2b;
	(* keep = "true", dont_touch = "true" *) reg [31:0] r_c0_fma_a, r_c0_fma_b;
	(* keep = "true", dont_touch = "true" *) reg [31:0] r_c1_a_lo, r_c1_a_hi, r_c2_a;
	(* keep = "true", dont_touch = "true" *) reg [31:0] r_c1_b_lo, r_c1_b_hi, r_c2_b;
	(* keep = "true", dont_touch = "true" *) reg [31:0] r_fa2b_c0, r_fa2b_c1, r_fa2b_c2;
	(* keep = "true", dont_touch = "true" *) reg [31:0] r_we_t1, r_we_rw, r_we_b0, r_we_b1, r_we_b2, r_we_ds;
	(* keep = "true", dont_touch = "true" *) reg [127:0] r_we_v;
	(* keep = "true", dont_touch = "true" *) reg [127:0] r_we_fa2b_b;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_is_bc_sub_1, r_is_bc_sub_2;

	/* Registered inputs to isolate RX/Frag logic from Bary arithmetic */
	(* extract_reset = "no" *) reg [383:0] r_pl;
	(* extract_reset = "no" *) reg [15:0] r_qx_l [0:3];
	(* extract_reset = "no" *) reg [15:0] r_qy_l [0:3];
	(* extract_reset = "no" *) reg [15:0] r_bx0_l [0:3];
	(* extract_reset = "no" *) reg [15:0] r_by0_l [0:3];
	reg [11:0] r_osel;

	/* Stage 0->1: Lane coordinates (i, j) in eighths with offset */
	(* extract_reset = "no" *) reg [16:0] r_di [0:3];
	(* extract_reset = "no" *) reg [16:0] r_dj [0:3];
	(* extract_reset = "no" *) reg signed [4:0] r_ox8 [0:3];
	(* extract_reset = "no" *) reg signed [4:0] r_oy8 [0:3];
	(* extract_reset = "no" *) reg [20:0] r_i8 [0:3];
	(* extract_reset = "no" *) reg [20:0] r_j8 [0:3];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [20:0] r_i8_b [0:3];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [20:0] r_j8_b [0:3];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0]  r_i8_sgn_c, r_j8_sgn_c;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [2:0]  r_ox8_s_rep [0:3];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [2:0]  r_oy8_s_rep [0:3];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [4:0]  r_ox8_s_hi0 [0:3];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [4:0]  r_ox8_s_hi1 [0:3];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [4:0]  r_oy8_s_hi0 [0:3];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [4:0]  r_oy8_s_hi1 [0:3];
	wire [16:0] di_comb [0:3];
	wire [16:0] dj_comb [0:3];
	wire [20:0] i8_comb [0:3];
	wire [20:0] j8_comb [0:3];
	wire [23:0] ij_carry_unused;

	/* Stage 2: Converted to fp32 via 5-stage pipeline */
	(* extract_reset = "no" *) reg [31:0] r_fi [0:3];
	(* extract_reset = "no" *) reg [31:0] r_fj [0:3];
	wire [31:0] fi_comb [0:3];
	wire [31:0] fj_comb [0:3];

	wire pl_we_root = (st == S_IDLE) && (i_start || i_dz);
	wire [1:0] pl_we_mid;
	assign pl_we_mid = {2{pl_we_root}};
	wire idle_start_root = (st == S_IDLE) && i_start;
	wire prep0_root      = (st == S_PREP0);
	wire prep1_root      = (st == S_PREP1);
	wire prep2_root      = (st == S_PREP2) && (c == 6'd5);
	wire [1:0] prep2_mid;
	assign prep2_mid = {2{prep2_root}};

	genvar gl, gs, gh, gp;
	generate
	for (gs = 0; gs < 24; gs = gs + 1) begin : g_pl_reg
		always @(posedge clk) begin
			if (r_st_idle_pl[gs])
				r_pl[16 * gs +: 16] <= i_pl[16 * gs +: 16];
		end
	end

	for (gl = 0; gl < 4; gl = gl + 1) begin : g_coord
		always @(posedge clk) begin
			if (r_st_idle_coord[gl*4 + 0]) r_qx_l[gl]  <= i_qx;
			if (r_st_idle_coord[gl*4 + 1]) r_qy_l[gl]  <= i_qy;
			if (r_st_idle_coord[gl*4 + 2]) r_bx0_l[gl] <= i_bx0;
			if (r_st_idle_coord[gl*4 + 3]) r_by0_l[gl] <= i_by0;
		end

		wire [2:0] os = (gl == 3) ? r_osel[11:9] : (gl == 2) ? r_osel[8:6] :
			(gl == 1) ? r_osel[5:3] : r_osel[2:0];
		reg signed [4:0] ox8, oy8;
		always @(*) begin
			case (os)
			3'd1: begin
				ox8 = gl[0] ? 5'sd7  : -5'sd1;
				oy8 = gl[1] ? 5'sd5  : -5'sd3;
			end
			3'd2: begin
				ox8 = gl[0] ? 5'sd11 : 5'sd3;
				oy8 = gl[1] ? 5'sd7  : -5'sd1;
			end
			3'd3: begin
				ox8 = gl[0] ? 5'sd5  : -5'sd3;
				oy8 = gl[1] ? 5'sd9  : 5'sd1;
			end
			3'd4: begin
				ox8 = gl[0] ? 5'sd9  : 5'sd1;
				oy8 = gl[1] ? 5'sd11 : 5'sd3;
			end
			3'd5: begin
				ox8 = gl[0] ? 5'sd10 : 5'sd2;
				oy8 = gl[1] ? 5'sd10 : 5'sd2;
			end
			3'd6: begin
				ox8 = gl[0] ? 5'sd6  : -5'sd2;
				oy8 = gl[1] ? 5'sd6  : -5'sd2;
			end
			default: begin
				ox8 = gl[0] ? 5'sd8  : 5'sd0;
				oy8 = gl[1] ? 5'sd8  : 5'sd0;
			end
			endcase
		end

		wire [7:0] di_lo_w, dj_lo_w;
		wire [7:0] di_hi0_w, di_hi1_w, dj_hi0_w, dj_hi1_w;
		wire di_b8, dj_b8, di_bu0, di_bu1, dj_bu0, dj_bu1;
		am_sub #(.W(8)) u_di_lo  (.a(r_qx_l[gl][7:0]),  .b(r_bx0_l[gl][7:0]),  .bi(1'b0), .d(di_lo_w),  .bo(di_b8));
		am_sub #(.W(8)) u_di_hi0 (.a(r_qx_l[gl][15:8]), .b(r_bx0_l[gl][15:8]), .bi(1'b0), .d(di_hi0_w), .bo(di_bu0));
		am_sub #(.W(8)) u_di_hi1 (.a(r_qx_l[gl][15:8]), .b(r_bx0_l[gl][15:8]), .bi(1'b1), .d(di_hi1_w), .bo(di_bu1));
		am_sub #(.W(8)) u_dj_lo  (.a(r_qy_l[gl][7:0]),  .b(r_by0_l[gl][7:0]),  .bi(1'b0), .d(dj_lo_w),  .bo(dj_b8));
		am_sub #(.W(8)) u_dj_hi0 (.a(r_qy_l[gl][15:8]), .b(r_by0_l[gl][15:8]), .bi(1'b0), .d(dj_hi0_w), .bo(dj_bu0));
		am_sub #(.W(8)) u_dj_hi1 (.a(r_qy_l[gl][15:8]), .b(r_by0_l[gl][15:8]), .bi(1'b1), .d(dj_hi1_w), .bo(dj_bu1));
		assign di_comb[gl] = {di_b8 ? di_bu1 : di_bu0, di_b8 ? di_hi1_w : di_hi0_w, di_lo_w};
		assign dj_comb[gl] = {dj_b8 ? dj_bu1 : dj_bu0, dj_b8 ? dj_hi1_w : dj_hi0_w, dj_lo_w};
		assign ij_carry_unused[6 * gl + 0] = di_bu0 & di_bu1;
		assign ij_carry_unused[6 * gl + 1] = dj_bu0 & dj_bu1;
		assign ij_carry_unused[6 * gl + 2] = 1'b0;
		assign ij_carry_unused[6 * gl + 3] = 1'b0;
		wire [7:0]  i8_lo, j8_lo;
		wire [4:0]  i8_m0, i8_m1, i8_t0, i8_t1, j8_m0, j8_m1, j8_t0, j8_t1;
		wire        i8_c11, i8_c16_0, i8_c16_1, i8_cu0, i8_cu1;
		wire        j8_c11, j8_c16_0, j8_c16_1, j8_cu0, j8_cu1;
		am_add #(.W(8)) u_i8_lo (.a(r_di[gl][7:0]),                   .b({{6{r_ox8_s_rep[gl][0]}}, r_ox8[gl][4:3]}),                                      .ci(1'b0), .s(i8_lo), .co(i8_c11));
		am_add #(.W(5)) u_i8_m0 (.a(r_di[gl][12:8]),                  .b({{3{r_ox8_s_hi0[gl][1]}}, {2{r_ox8_s_hi0[gl][0]}}}),                               .ci(1'b0), .s(i8_m0), .co(i8_c16_0));
		am_add #(.W(5)) u_i8_m1 (.a(r_di[gl][12:8]),                  .b({{3{r_ox8_s_hi1[gl][1]}}, {2{r_ox8_s_hi1[gl][0]}}}),                               .ci(1'b1), .s(i8_m1), .co(i8_c16_1));
		am_add #(.W(5)) u_i8_t0 (.a({r_di[gl][16], r_di[gl][16:13]}), .b({{2{r_ox8_s_hi0[gl][4]}}, {2{r_ox8_s_hi0[gl][3]}}, r_ox8_s_hi0[gl][2]}),          .ci(1'b0), .s(i8_t0), .co(i8_cu0));
		am_add #(.W(5)) u_i8_t1 (.a({r_di[gl][16], r_di[gl][16:13]}), .b({{2{r_ox8_s_hi1[gl][4]}}, {2{r_ox8_s_hi1[gl][3]}}, r_ox8_s_hi1[gl][2]}),          .ci(1'b1), .s(i8_t1), .co(i8_cu1));
		am_add #(.W(8)) u_j8_lo (.a(r_dj[gl][7:0]),                   .b({{6{r_oy8_s_rep[gl][0]}}, r_oy8[gl][4:3]}),                                      .ci(1'b0), .s(j8_lo), .co(j8_c11));
		am_add #(.W(5)) u_j8_m0 (.a(r_dj[gl][12:8]),                  .b({{3{r_oy8_s_hi0[gl][1]}}, {2{r_oy8_s_hi0[gl][0]}}}),                               .ci(1'b0), .s(j8_m0), .co(j8_c16_0));
		am_add #(.W(5)) u_j8_m1 (.a(r_dj[gl][12:8]),                  .b({{3{r_oy8_s_hi1[gl][1]}}, {2{r_oy8_s_hi1[gl][0]}}}),                               .ci(1'b1), .s(j8_m1), .co(j8_c16_1));
		am_add #(.W(5)) u_j8_t0 (.a({r_dj[gl][16], r_dj[gl][16:13]}), .b({{2{r_oy8_s_hi0[gl][4]}}, {2{r_oy8_s_hi0[gl][3]}}, r_oy8_s_hi0[gl][2]}),          .ci(1'b0), .s(j8_t0), .co(j8_cu0));
		am_add #(.W(5)) u_j8_t1 (.a({r_dj[gl][16], r_dj[gl][16:13]}), .b({{2{r_oy8_s_hi1[gl][4]}}, {2{r_oy8_s_hi1[gl][3]}}, r_oy8_s_hi1[gl][2]}),          .ci(1'b1), .s(j8_t1), .co(j8_cu1));
		wire i8_c16 = i8_c16_0 | (i8_c16_1 & i8_c11);
		wire j8_c16 = j8_c16_0 | (j8_c16_1 & j8_c11);
		assign i8_comb[gl] = {i8_c16 ? i8_t1 : i8_t0, i8_c11 ? i8_m1 : i8_m0, i8_lo, r_ox8[gl][2:0]};
		assign j8_comb[gl] = {j8_c16 ? j8_t1 : j8_t0, j8_c11 ? j8_m1 : j8_m0, j8_lo, r_oy8[gl][2:0]};
		assign ij_carry_unused[6 * gl + 4] = i8_cu0 & i8_cu1;
		assign ij_carry_unused[6 * gl + 5] = j8_cu0 & j8_cu1;

		atg_rx_fix2f_pipe_split #(.W(21), .F(3), .SIGNED(1)) u_fi (.clk(clk), .rst_n(bary_rst_n_l2[0 + gl]), .i_v(r_i8[gl]), .i_v_b(r_i8_b[gl]), .i_sign_c(r_i8_sgn_c[gl]), .o_f(fi_comb[gl]));
		atg_rx_fix2f_pipe_split #(.W(21), .F(3), .SIGNED(1)) u_fj (.clk(clk), .rst_n(bary_rst_n_l2[4 + gl]), .i_v(r_j8[gl]), .i_v_b(r_j8_b[gl]), .i_sign_c(r_j8_sgn_c[gl]), .o_f(fj_comb[gl]));

		wire we_di_lo, we_dj_lo, we_didj_hi;
		wire we_i8_lo, we_j8_lo, we_i8j8_hi;
		wire we_fi_lo, we_fi_hi, we_fj_lo, we_fj_hi;
		wire we_i8_lo_b = r_st_prep1_b[2 * gl + 0];
		wire we_j8_lo_b = r_st_prep1_b[2 * gl + 1];
		wire we_oxy_rep = r_st_prep0_rep[gl];
		assign we_di_lo   = r_st_prep0[3 * gl + 0];
		assign we_dj_lo   = r_st_prep0[3 * gl + 1];
		assign we_didj_hi = r_st_prep0[3 * gl + 2];
		assign we_i8_lo   = r_st_prep1[3 * gl + 0];
		assign we_j8_lo   = r_st_prep1[3 * gl + 1];
		assign we_i8j8_hi = r_st_prep1[3 * gl + 2];
		assign we_fi_lo   = r_st_prep2_c5[4 * gl + 0];
		assign we_fi_hi   = r_st_prep2_c5[4 * gl + 1];
		assign we_fj_lo   = r_st_prep2_c5[4 * gl + 2];
		assign we_fj_hi   = r_st_prep2_c5[4 * gl + 3];

		always @(posedge clk) begin
			if (we_di_lo) r_di[gl][15:0] <= di_comb[gl][15:0];
			if (we_dj_lo) r_dj[gl][15:0] <= dj_comb[gl][15:0];
			if (we_didj_hi) begin
				r_di[gl][16] <= di_comb[gl][16];
				r_dj[gl][16] <= dj_comb[gl][16];
				r_ox8[gl]    <= ox8;
				r_oy8[gl]    <= oy8;
			end
			if (we_oxy_rep) begin
				r_ox8_s_rep[gl] <= {3{ox8[4]}};
				r_oy8_s_rep[gl] <= {3{oy8[4]}};
				r_ox8_s_hi0[gl] <= {5{ox8[4]}};
				r_ox8_s_hi1[gl] <= {5{ox8[4]}};
				r_oy8_s_hi0[gl] <= {5{oy8[4]}};
				r_oy8_s_hi1[gl] <= {5{oy8[4]}};
			end
			if (we_i8_lo) r_i8[gl][15:0] <= i8_comb[gl][15:0];
			if (we_j8_lo) r_j8[gl][15:0] <= j8_comb[gl][15:0];
			if (we_i8j8_hi) begin
				r_i8[gl][20:16] <= i8_comb[gl][20:16];
				r_j8[gl][20:16] <= j8_comb[gl][20:16];
				r_i8_sgn_c[gl]  <= i8_comb[gl][20];
				r_j8_sgn_c[gl]  <= j8_comb[gl][20];
			end
			if (we_i8_lo_b) r_i8_b[gl][15:0]  <= i8_comb[gl][15:0];
			if (we_j8_lo_b) r_j8_b[gl][15:0]  <= j8_comb[gl][15:0];
			if (we_i8j8_hi) r_i8_b[gl][20:16] <= i8_comb[gl][20:16];
			if (we_i8j8_hi) r_j8_b[gl][20:16] <= j8_comb[gl][20:16];
			if (we_fi_lo) r_fi[gl][15:0]  <= fi_comb[gl][15:0];
			if (we_fi_hi) r_fi[gl][31:16] <= fi_comb[gl][31:16];
			if (we_fj_lo) r_fj[gl][15:0]  <= fj_comb[gl][15:0];
			if (we_fj_hi) r_fj[gl][31:16] <= fj_comb[gl][31:16];
		end
	end
	endgenerate

	/* Sample offsets for i_dz as fp32 */
	function [31:0] sdx;
		input [1:0] s;
		sdx = (s == 2'd0) ? 32'hBE000000 : (s == 2'd1) ? 32'h3EC00000 :
			(s == 2'd2) ? 32'hBEC00000 : 32'h3E000000;
	endfunction
	function [31:0] sdy;
		input [1:0] s;
		sdy = (s == 2'd0) ? 32'hBEC00000 : (s == 2'd1) ? 32'hBE000000 :
			(s == 2'd2) ? 32'h3E000000 : 32'h3EC00000;
	endfunction

	/* Storage registers */
	(* extract_reset = "no" *) reg [31:0] v [0:3][0:3];	/* plane [0..3], lane [0..3] */
	(* extract_reset = "no" *) reg [31:0] rw [0:3];		/* reciprocal of 1/w */
	(* extract_reset = "no" *) reg [31:0] b0 [0:3];
	(* extract_reset = "no" *) reg [31:0] b1 [0:3];
	(* extract_reset = "no" *) reg [31:0] b2 [0:3];
	(* extract_reset = "no" *) reg [31:0] ds [0:3];
	(* extract_reset = "no" *) reg [31:0] r_t1_curr [0:3];
	(* extract_reset = "no" *) reg [31:0] r_fa2_b [0:3];

	/* 4-Lane Parallel FP Dividers */
	reg div_start;
	wire [3:0] fd_busy, fd_done;
	wire [3:0] fd_done_v [0:3];
	wire [31:0] fd_r [0:3];

	/* Plane coefficients */
	wire [31:0] pl_a [0:3];
	wire [31:0] pl_b [0:3];
	wire [31:0] pl_c [0:3];
	generate
	for (gl = 0; gl < 4; gl = gl + 1) begin : g_pl_coeff
		assign pl_a[gl] = r_pl[32 * (3 * gl + 0) +: 32];
		assign pl_b[gl] = r_pl[32 * (3 * gl + 1) +: 32];
		assign pl_c[gl] = r_pl[32 * (3 * gl + 2) +: 32];
	end
	endgenerate

	(* extract_reset = "no" *) reg [31:0] r_fm_a_0 [0:3], r_fm_a_1 [0:3], r_fm_a_2 [0:3], r_fm_a_3 [0:3], r_fm_a_4 [0:3], r_fm_a_5 [0:3];
	(* extract_reset = "no" *) reg [31:0] r_fm_b_0 [0:3], r_fm_b_1 [0:3], r_fm_b_2 [0:3], r_fm_b_3 [0:3], r_fm_b_4 [0:3], r_fm_b_5 [0:3];
	(* extract_reset = "no" *) reg [31:0] r_fa1_a_0 [0:3], r_fa1_a_1 [0:3], r_fa1_a_2 [0:3], r_fa1_a_3 [0:3],
	                                      r_fa1_a_4 [0:3], r_fa1_a_5 [0:3], r_fa1_a_6 [0:3], r_fa1_a_7 [0:3],
	                                      r_fa1_a_8 [0:3], r_fa1_a_9 [0:3], r_fa1_a_10 [0:3], r_fa1_a_11 [0:3];
	(* extract_reset = "no" *) reg [31:0] r_fa1_b_0 [0:3], r_fa1_b_1 [0:3], r_fa1_b_2 [0:3], r_fa1_b_3 [0:3],
	                                      r_fa1_b_4 [0:3], r_fa1_b_5 [0:3], r_fa1_b_6 [0:3], r_fa1_b_7 [0:3],
	                                      r_fa1_b_8 [0:3], r_fa1_b_9 [0:3], r_fa1_b_10 [0:3], r_fa1_b_11 [0:3];
	(* extract_reset = "no" *) reg [31:0] r_fa2_a_0 [0:3], r_fa2_a_1 [0:3], r_fa2_a_2 [0:3], r_fa2_a_3 [0:3],
	                                      r_fa2_a_4 [0:3], r_fa2_a_5 [0:3], r_fa2_a_6 [0:3], r_fa2_a_7 [0:3],
	                                      r_fa2_a_8 [0:3], r_fa2_a_9 [0:3], r_fa2_a_10 [0:3], r_fa2_a_11 [0:3];
	(* extract_reset = "no" *) reg [31:0] r_fa2_b_0 [0:3], r_fa2_b_1 [0:3], r_fa2_b_2 [0:3], r_fa2_b_3 [0:3],
	                                      r_fa2_b_4 [0:3], r_fa2_b_5 [0:3], r_fa2_b_6 [0:3], r_fa2_b_7 [0:3],
	                                      r_fa2_b_8 [0:3], r_fa2_b_9 [0:3], r_fa2_b_10 [0:3], r_fa2_b_11 [0:3];
	reg [7:0] r_fa1_sub_v [0:3];
	reg [7:0] r_fa2_sub_v [0:3];
	(* extract_reset = "no" *) reg [31:0] r_fm_a [0:3];
	(* extract_reset = "no" *) reg [31:0] r_fm_b [0:3];
	reg [3:0] r_fm_v;
	wire fm_o [0:3];
	wire [31:0] fm_r [0:3];

	(* extract_reset = "no" *) reg [31:0] r_fa1_a [0:3];
	(* extract_reset = "no" *) reg [31:0] r_fa1_b [0:3];
	reg [3:0] r_fa1_sub;
	reg [3:0] r_fa1_v;
	wire fa1_o [0:3];
	wire [31:0] fa1_r [0:3];

	(* extract_reset = "no" *) reg [31:0] r_fa2_a [0:3];
	reg [3:0] r_fa2_sub;
	reg [3:0] r_fa2_v;
	wire fa2_o [0:3];
	wire [31:0] fa2_r [0:3];

	/* Pre-computed multiplier & adder inputs (registered 1 cycle ahead for 0-LUT input to fmul/fadd) */
	wire fm_v_nxt =
		(st == S_PL && c < 6'd8) ||
		(st == S_BC && c < 6'd2) ||
		(st == S_DZ && c < 6'd2);
	wire fa1_v_nxt =
		(st == S_PL && (c == 6'd6 || c == 6'd8 || c == 6'd10 || c == 6'd12)) ||
		(st == S_BC && c == 6'd5) ||
		(st == S_DZ && c == 6'd6);
	wire fa2_v_nxt =
		(st == S_PL && (c == 6'd11 || c == 6'd13 || c == 6'd15 || c == 6'd17)) ||
		(st == S_BC && c == 6'd10);
	wire is_bc_raw = (st == S_BC);
	wire [1:0] is_bc_mid;
	assign is_bc_mid = {2{is_bc_raw}};

	generate
	for (gl = 0; gl < 4; gl = gl + 1) begin : g_fp_units
		wire [31:0] sdx_c = i_ms2 ? (gl[0] ? 32'hBE800000 : 32'h3E800000) : sdx(gl[1:0]);
		wire [31:0] sdy_c = i_ms2 ? (gl[0] ? 32'hBE800000 : 32'h3E800000) : sdy(gl[1:0]);
`ifdef MUT_DZ_SIGN
		wire [31:0] ds_nxt = {~fa1_r[gl][31], fa1_r[gl][30:0]};
`else
		wire [31:0] ds_nxt = fa1_r[gl];
`endif

		wire is_bc_l = is_bc_mid[gl / 2];

		for (gh = 0; gh < 8; gh = gh + 1) begin : g_half
			wire [3:0] cur_pl_a_s = r_c2_a[8 * gl + gh] ?
				(r_c1_a_hi[8 * gl + gh] ? pl_a[3][4 * gh +: 4] : pl_a[2][4 * gh +: 4]) :
				(r_c1_a_lo[8 * gl + gh] ? pl_a[1][4 * gh +: 4] : pl_a[0][4 * gh +: 4]);
			wire [3:0] cur_pl_b_s = r_c2_b[8 * gl + gh] ?
				(r_c1_b_hi[8 * gl + gh] ? pl_b[3][4 * gh +: 4] : pl_b[2][4 * gh +: 4]) :
				(r_c1_b_lo[8 * gl + gh] ? pl_b[1][4 * gh +: 4] : pl_b[0][4 * gh +: 4]);
			wire [3:0] fm_a_s = r_is_bc_fma[8 * gl + gh] ?
				(r_c0_fma_a[8 * gl + gh] ? v[3][gl][4 * gh +: 4] : v[2][gl][4 * gh +: 4]) :
				(r_c0_fma_b[8 * gl + gh] ? cur_pl_b_s : cur_pl_a_s);
			wire [3:0] fm_b_s = r_is_pl_fmb[8 * gl + gh] ?
				(r_pl_c0_fmb[8 * gl + gh] ? r_fj[gl][4 * gh +: 4] : r_fi[gl][4 * gh +: 4]) :
				(r_is_bc_fmb[8 * gl + gh] ? fd_r[gl][4 * gh +: 4] :
					(r_dz_c0_fmb[8 * gl + gh] ? sdy_c[4 * gh +: 4] : sdx_c[4 * gh +: 4]));
			wire [3:0] fa1_a_s = r_is_bc_fa1[8 * gl + gh] ? ONE[4 * gh +: 4] : r_t1_curr[gl][4 * gh +: 4];
			wire [3:0] fa2b_plc_s = r_fa2b_c0[8 * gl + gh] ? pl_c[0][4 * gh +: 4] :
				r_fa2b_c1[8 * gl + gh] ? pl_c[1][4 * gh +: 4] :
				r_fa2b_c2[8 * gl + gh] ? pl_c[2][4 * gh +: 4] : pl_c[3][4 * gh +: 4];
			wire [3:0] fa2b_nxt_s = r_is_bc_fa2b[8 * gl + gh] ? b1[gl][4 * gh +: 4] : fa2b_plc_s;
			wire [3:0] we_fa2b_s = r_we_fa2b_b[32 * gl + 4 * gh +: 4];

			always @(posedge clk) begin
				r_fm_a_0[gl][4 * gh +: 4] <= fm_a_s;
				r_fm_a_1[gl][4 * gh +: 4] <= fm_a_s;
				r_fm_a_2[gl][4 * gh +: 4] <= fm_a_s;
				r_fm_a_3[gl][4 * gh +: 4] <= fm_a_s;
				r_fm_a_4[gl][4 * gh +: 4] <= fm_a_s;
				r_fm_a_5[gl][4 * gh +: 4] <= fm_a_s;
				r_fm_b_0[gl][4 * gh +: 4] <= fm_b_s;
				r_fm_b_1[gl][4 * gh +: 4] <= fm_b_s;
				r_fm_b_2[gl][4 * gh +: 4] <= fm_b_s;
				r_fm_b_3[gl][4 * gh +: 4] <= fm_b_s;
				r_fm_b_4[gl][4 * gh +: 4] <= fm_b_s;
				r_fm_b_5[gl][4 * gh +: 4] <= fm_b_s;
				r_fa1_a_0[gl][4 * gh +: 4] <= fa1_a_s;
				r_fa1_a_1[gl][4 * gh +: 4] <= fa1_a_s;
				r_fa1_a_2[gl][4 * gh +: 4] <= fa1_a_s;
				r_fa1_a_3[gl][4 * gh +: 4] <= fa1_a_s;
				r_fa1_a_4[gl][4 * gh +: 4] <= fa1_a_s;
				r_fa1_a_5[gl][4 * gh +: 4] <= fa1_a_s;
				r_fa1_a_6[gl][4 * gh +: 4] <= fa1_a_s;
				r_fa1_a_7[gl][4 * gh +: 4] <= fa1_a_s;
				r_fa1_a_8[gl][4 * gh +: 4] <= fa1_a_s;
				r_fa1_a_9[gl][4 * gh +: 4] <= fa1_a_s;
				r_fa1_a_10[gl][4 * gh +: 4] <= fa1_a_s;
				r_fa1_a_11[gl][4 * gh +: 4] <= fa1_a_s;
				r_fa1_b_0[gl][4 * gh +: 4] <= fm_r[gl][4 * gh +: 4];
				r_fa1_b_1[gl][4 * gh +: 4] <= fm_r[gl][4 * gh +: 4];
				r_fa1_b_2[gl][4 * gh +: 4] <= fm_r[gl][4 * gh +: 4];
				r_fa1_b_3[gl][4 * gh +: 4] <= fm_r[gl][4 * gh +: 4];
				r_fa1_b_4[gl][4 * gh +: 4] <= fm_r[gl][4 * gh +: 4];
				r_fa1_b_5[gl][4 * gh +: 4] <= fm_r[gl][4 * gh +: 4];
				r_fa1_b_6[gl][4 * gh +: 4] <= fm_r[gl][4 * gh +: 4];
				r_fa1_b_7[gl][4 * gh +: 4] <= fm_r[gl][4 * gh +: 4];
				r_fa1_b_8[gl][4 * gh +: 4] <= fm_r[gl][4 * gh +: 4];
				r_fa1_b_9[gl][4 * gh +: 4] <= fm_r[gl][4 * gh +: 4];
				r_fa1_b_10[gl][4 * gh +: 4] <= fm_r[gl][4 * gh +: 4];
				r_fa1_b_11[gl][4 * gh +: 4] <= fm_r[gl][4 * gh +: 4];
				r_fa2_a_0[gl][4 * gh +: 4] <= fa1_r[gl][4 * gh +: 4];
				r_fa2_a_1[gl][4 * gh +: 4] <= fa1_r[gl][4 * gh +: 4];
				r_fa2_a_2[gl][4 * gh +: 4] <= fa1_r[gl][4 * gh +: 4];
				r_fa2_a_3[gl][4 * gh +: 4] <= fa1_r[gl][4 * gh +: 4];
				r_fa2_a_4[gl][4 * gh +: 4] <= fa1_r[gl][4 * gh +: 4];
				r_fa2_a_5[gl][4 * gh +: 4] <= fa1_r[gl][4 * gh +: 4];
				r_fa2_a_6[gl][4 * gh +: 4] <= fa1_r[gl][4 * gh +: 4];
				r_fa2_a_7[gl][4 * gh +: 4] <= fa1_r[gl][4 * gh +: 4];
				r_fa2_a_8[gl][4 * gh +: 4] <= fa1_r[gl][4 * gh +: 4];
				r_fa2_a_9[gl][4 * gh +: 4] <= fa1_r[gl][4 * gh +: 4];
				r_fa2_a_10[gl][4 * gh +: 4] <= fa1_r[gl][4 * gh +: 4];
				r_fa2_a_11[gl][4 * gh +: 4] <= fa1_r[gl][4 * gh +: 4];
				if (we_fa2b_s[0]) r_fa2_b_0[gl][4 * gh +: 4] <= fa2b_nxt_s;
				if (we_fa2b_s[1]) r_fa2_b_1[gl][4 * gh +: 4] <= fa2b_nxt_s;
				if (we_fa2b_s[2]) r_fa2_b_2[gl][4 * gh +: 4] <= fa2b_nxt_s;
				if (we_fa2b_s[3]) r_fa2_b_3[gl][4 * gh +: 4] <= fa2b_nxt_s;
				if (we_fa2b_s[0]) r_fa2_b_4[gl][4 * gh +: 4] <= fa2b_nxt_s;
				if (we_fa2b_s[1]) r_fa2_b_5[gl][4 * gh +: 4] <= fa2b_nxt_s;
				if (we_fa2b_s[2]) r_fa2_b_6[gl][4 * gh +: 4] <= fa2b_nxt_s;
				if (we_fa2b_s[3]) r_fa2_b_7[gl][4 * gh +: 4] <= fa2b_nxt_s;
				if (we_fa2b_s[0]) r_fa2_b_8[gl][4 * gh +: 4] <= fa2b_nxt_s;
				if (we_fa2b_s[1]) r_fa2_b_9[gl][4 * gh +: 4] <= fa2b_nxt_s;
				if (we_fa2b_s[2]) r_fa2_b_10[gl][4 * gh +: 4] <= fa2b_nxt_s;
				if (we_fa2b_s[3]) r_fa2_b_11[gl][4 * gh +: 4] <= fa2b_nxt_s;
				if (r_we_t1[8 * gl + gh]) r_t1_curr[gl][4 * gh +: 4] <= fm_r[gl][4 * gh +: 4];
				if (r_we_rw[8 * gl + gh]) rw[gl][4 * gh +: 4]        <= fd_r[gl][4 * gh +: 4];
				if (r_we_b0[8 * gl + gh]) b0[gl][4 * gh +: 4]        <= fm_r[gl][4 * gh +: 4];
				if (r_we_b1[8 * gl + gh]) b1[gl][4 * gh +: 4]        <= fm_r[gl][4 * gh +: 4];
				if (r_we_b2[8 * gl + gh]) b2[gl][4 * gh +: 4]        <= fa2_r[gl][4 * gh +: 4];
				if (r_we_ds[8 * gl + gh]) ds[gl][4 * gh +: 4]        <= ds_nxt[4 * gh +: 4];
			end

			for (gp = 0; gp < 4; gp = gp + 1) begin : g_v_plane
				always @(posedge clk) begin
					if (r_we_v[32 * gp + 8 * gl + gh])
						v[gp][gl][4 * gh +: 4] <= fa2_r[gl][4 * gh +: 4];
				end
			end
		end

		always @(posedge clk or negedge bary_rst_n_l2[8]) begin
			if (!bary_rst_n_l2[8]) begin
				r_fm_v[gl]    <= 1'b0;
				r_fa1_v[gl]   <= 1'b0;
				r_fa1_sub[gl] <= 1'b0;
				r_fa2_v[gl]   <= 1'b0;
			end else begin
				r_fm_v[gl]    <= fm_v_nxt;
				r_fa1_v[gl]   <= fa1_v_nxt;
				r_fa1_sub[gl] <= is_bc_raw;
				r_fa2_v[gl]   <= fa2_v_nxt;
			end
		end
		always @(posedge clk or negedge bary_rst_n_l2[9 + gl]) begin
			if (!bary_rst_n_l2[9 + gl]) begin
				r_fa2_sub[gl] <= 1'b0;
				r_fa1_sub_v[gl] <= 8'd0;
			end else begin
				r_fa2_sub[gl] <= is_bc_raw;
				r_fa1_sub_v[gl] <= {8{r_is_bc_sub_1[gl]}};
			end
		end
		always @(posedge clk or negedge bary_rst_n_l2[13 + gl]) begin
			if (!bary_rst_n_l2[13 + gl])
				r_fa2_sub_v[gl] <= 8'd0;
			else
				r_fa2_sub_v[gl] <= {8{r_is_bc_sub_2[gl]}};
		end

		atg_rx_fmul_asic #(.LAT(4)) u_fmul (
			.clk(clk), .rst_n(bary_rst_n_l2[17 + gl]), .i_valid(r_fm_v[gl]),
			.i_a0(r_fm_a_0[gl]), .i_a1(r_fm_a_1[gl]), .i_a2(r_fm_a_2[gl]),
			.i_a3(r_fm_a_3[gl]), .i_a4(r_fm_a_4[gl]), .i_a5(r_fm_a_5[gl]),
			.i_b0(r_fm_b_0[gl]), .i_b1(r_fm_b_1[gl]), .i_b2(r_fm_b_2[gl]),
			.i_b3(r_fm_b_3[gl]), .i_b4(r_fm_b_4[gl]), .i_b5(r_fm_b_5[gl]),
			.o_valid(fm_o[gl]), .o_r(fm_r[gl])
		);

		atg_rx_fadd_asic #(.LAT(4)) u_fadd1 (
			.clk(clk), .rst_n(bary_rst_n_l2[21 + gl]), .i_valid(r_fa1_v[gl]),
			.i_a0(r_fa1_a_0[gl]), .i_a1(r_fa1_a_1[gl]), .i_a2(r_fa1_a_2[gl]), .i_a3(r_fa1_a_3[gl]),
			.i_a4(r_fa1_a_4[gl]), .i_a5(r_fa1_a_5[gl]), .i_a6(r_fa1_a_6[gl]), .i_a7(r_fa1_a_7[gl]),
			.i_a8(r_fa1_a_8[gl]), .i_a9(r_fa1_a_9[gl]), .i_a10(r_fa1_a_10[gl]), .i_a11(r_fa1_a_11[gl]),
			.i_b0(r_fa1_b_0[gl]), .i_b1(r_fa1_b_1[gl]), .i_b2(r_fa1_b_2[gl]), .i_b3(r_fa1_b_3[gl]),
			.i_b4(r_fa1_b_4[gl]), .i_b5(r_fa1_b_5[gl]), .i_b6(r_fa1_b_6[gl]), .i_b7(r_fa1_b_7[gl]),
			.i_b8(r_fa1_b_8[gl]), .i_b9(r_fa1_b_9[gl]), .i_b10(r_fa1_b_10[gl]), .i_b11(r_fa1_b_11[gl]),
			.i_sub_v(r_fa1_sub_v[gl]), .o_valid(fa1_o[gl]), .o_r(fa1_r[gl])
		);

		atg_rx_fadd_asic #(.LAT(4)) u_fadd2 (
			.clk(clk), .rst_n(bary_rst_n_l2[25 + gl]), .i_valid(r_fa2_v[gl]),
			.i_a0(r_fa2_a_0[gl]), .i_a1(r_fa2_a_1[gl]), .i_a2(r_fa2_a_2[gl]), .i_a3(r_fa2_a_3[gl]),
			.i_a4(r_fa2_a_4[gl]), .i_a5(r_fa2_a_5[gl]), .i_a6(r_fa2_a_6[gl]), .i_a7(r_fa2_a_7[gl]),
			.i_a8(r_fa2_a_8[gl]), .i_a9(r_fa2_a_9[gl]), .i_a10(r_fa2_a_10[gl]), .i_a11(r_fa2_a_11[gl]),
			.i_b0(r_fa2_b_0[gl]), .i_b1(r_fa2_b_1[gl]), .i_b2(r_fa2_b_2[gl]), .i_b3(r_fa2_b_3[gl]),
			.i_b4(r_fa2_b_4[gl]), .i_b5(r_fa2_b_5[gl]), .i_b6(r_fa2_b_6[gl]), .i_b7(r_fa2_b_7[gl]),
			.i_b8(r_fa2_b_8[gl]), .i_b9(r_fa2_b_9[gl]), .i_b10(r_fa2_b_10[gl]), .i_b11(r_fa2_b_11[gl]),
			.i_sub_v(r_fa2_sub_v[gl]), .o_valid(fa2_o[gl]), .o_r(fa2_r[gl])
		);
	end
	endgenerate

	generate
	for (gl = 0; gl < 4; gl = gl + 1) begin : g_fdiv
		atg_rx_fdiv_asic u_fdiv (
			.clk(clk), .rst_n(bary_rst_n_l2[29 + gl]),
			.i_start(r_div_start[gl]), .i_a(ONE), .i_b(v[1][gl]),
			.busy(fd_busy[gl]), .o_done(fd_done[gl]), .o_done_v(fd_done_v[gl]), .o_r(fd_r[gl])
		);
	end
	endgenerate

	/* Outputs */
	generate
	for (gl = 0; gl < 4; gl = gl + 1) begin : g_out
		assign o_b0[32 * gl +: 32] = b0[gl];
		assign o_b1[32 * gl +: 32] = b1[gl];
		assign o_b2[32 * gl +: 32] = b2[gl];
		assign o_z[32 * gl +: 32] = v[0][gl];
		assign o_ds[32 * gl +: 32] = ds[gl];
	end
	endgenerate

	assign busy = (st != S_IDLE);

	wire c_clr = (st == S_IDLE) || (st == S_PREP1) || (st == S_DIV) ||
		((st == S_PREP2) && (c == 6'd5)) ||
		((st == S_PL)    && (c == 6'd22)) ||
		((st == S_BC)    && (c == 6'd15)) ||
		((st == S_DZ)    && (c == 6'd11));

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			o_done <= 1'b0;
			st <= S_IDLE;
		end else begin
			o_done <= 1'b0;
			case (st)
			S_IDLE: begin
				if (i_start) begin
					st <= S_PREP0;
				end else if (i_dz) begin
					st <= S_DZ;
				end
			end

			S_PREP0: begin
				st <= S_PREP1;
			end

			S_PREP1: begin
				st <= S_PREP2;
			end

			S_PREP2: begin
				if (c == 6'd5) begin
					st <= S_PL;
				end
			end

			S_PL: begin
				if (c == 6'd22) begin
					st <= S_DIV;
				end
			end

			S_DIV: begin
				/* 4 Parallel Dividers running */
				if (fd_done[0]) begin
					st <= S_BC;
				end
			end

			S_BC: begin
				if (c == 6'd15) begin
					o_done <= 1'b1;
					st <= S_IDLE;
				end
			end

			S_DZ: begin
				if (c == 6'd11) begin
					o_done <= 1'b1;
					st <= S_IDLE;
				end
			end

			default:
				st <= S_IDLE;
			endcase
		end
	end

	always @(posedge clk or negedge bary_rst_n_l2[33]) begin
		if (!bary_rst_n_l2[33]) begin
			c <= 6'd0;
			div_start <= 1'b0;
			r_div_start <= 4'd0;
		end else begin
			div_start <= 1'b0;
			r_div_start <= 4'd0;
			c <= c_clr ? 6'd0 : c1;
			if (st == S_PL && c == 6'd22) begin
				div_start <= 1'b1;
				r_div_start <= 4'hF;
			end
		end
	end

	always @(posedge clk or negedge bary_rst_n_l2[34]) begin
		if (!bary_rst_n_l2[34])
			r_osel <= 12'd0;
		else if ((st == S_IDLE) && i_start)
			r_osel <= i_osel;
	end

	function [8:0] bary_nxt_fn;
		input [2:0] s_in;
		input [5:0] c_in;
		input start_in, dz_in, fdd_in;
		reg [2:0] ns;
		reg [5:0] nc;
		reg [5:0] cp1;
		begin
			cp1 = {
				c_in[5] ^ (&c_in[4:0]),
				c_in[4] ^ (&c_in[3:0]),
				c_in[3] ^ (&c_in[2:0]),
				c_in[2] ^ (&c_in[1:0]),
				c_in[1] ^ c_in[0],
				~c_in[0]
			};
			ns = s_in;
			nc = c_in;
			case (s_in)
			S_IDLE: begin
				nc = 6'd0;
				if (start_in) ns = S_PREP0;
				else if (dz_in) ns = S_DZ;
			end
			S_PREP0: ns = S_PREP1;
			S_PREP1: begin nc = 6'd0; ns = S_PREP2; end
			S_PREP2: if (c_in == 6'd5) begin nc = 6'd0; ns = S_PL; end else nc = cp1;
			S_PL: if (c_in == 6'd22) begin nc = 6'd0; ns = S_DIV; end else nc = cp1;
			S_DIV: if (fdd_in) begin nc = 6'd0; ns = S_BC; end
			S_BC: if (c_in == 6'd15) begin nc = cp1; ns = S_IDLE; end else nc = cp1;
			S_DZ: if (c_in == 6'd11) begin nc = cp1; ns = S_IDLE; end else nc = cp1;
			default: ns = S_IDLE;
			endcase
			bary_nxt_fn = {ns, nc};
		end
	endfunction

	wire [2:0] st_gn [0:15];
	wire [5:0] c_gn  [0:15];
	genvar gbi;
	generate
	for (gbi = 0; gbi < 16; gbi = gbi + 1) begin : g_bary_fsm_sl
		wire [2:0] st_cur = st_g[3 * gbi +: 3];
		wire [2:0] st_seed = st_g[3 * (gbi % 3) +: 3];
		wire [8:0] nx_sl = (gbi >= 3 && st_cur == S_IDLE && st_seed == S_PREP0) ?
			{S_PREP1, 6'd0} :
			((gbi >= 3 && st_cur == S_IDLE && st_seed == S_DZ) ?
			{S_DZ, 6'd1} :
			bary_nxt_fn(
				st_cur,
				c_g[6 * gbi +: 6],
				(gbi < 3) ? i_start : 1'b0,
				(gbi < 3) ? i_dz : 1'b0,
				fd_done_v[gbi / 4][gbi % 4]
			));
		assign st_gn[gbi] = nx_sl[8:6];
		assign c_gn[gbi]  = nx_sl[5:0];
	end
	endgenerate

	always @(posedge clk or negedge bary_rst_n_l1[0]) begin
		if (!bary_rst_n_l1[0]) begin
			st_g[8:0] <= {3{S_IDLE}};
			r_st_prep0_rep <= 4'd0;
		end else begin
			st_g[2:0] <= st_gn[0];
			st_g[5:3] <= st_gn[1];
			st_g[8:6] <= st_gn[2];
			r_st_prep0_rep <= {4{st_gn[2] == S_PREP0}};
		end
	end
	wire [47:0] st_gn_flat = {
		st_gn[15], st_gn[14], st_gn[13], st_gn[12],
		st_gn[11], st_gn[10], st_gn[9],  st_gn[8],
		st_gn[7],  st_gn[6],  st_gn[5],  st_gn[4],
		st_gn[3],  st_gn[2],  st_gn[1],  st_gn[0]
	};
	genvar gr_f;
	generate
		for (gr_f = 0; gr_f < 3; gr_f = gr_f + 1) begin : g_rst_stg
			always @(posedge clk or negedge bary_rst_n_l2[35 + gr_f]) begin
				if (!bary_rst_n_l2[35 + gr_f])
					st_g[9 + 13*gr_f +: 13] <= 13'd0;
				else
					st_g[9 + 13*gr_f +: 13] <= st_gn_flat[9 + 13*gr_f +: 13];
			end
		end
		for (gr_f = 0; gr_f < 8; gr_f = gr_f + 1) begin : g_rst_cg
			always @(posedge clk or negedge bary_rst_n_l2[39 + gr_f]) begin
				if (!bary_rst_n_l2[39 + gr_f])
					c_g[12*gr_f +: 12] <= 12'd0;
				else begin
					c_g[12*gr_f + 0 +: 6] <= c_gn[2*gr_f + 0];
					c_g[12*gr_f + 6 +: 6] <= c_gn[2*gr_f + 1];
				end
			end
		end
	endgenerate

	always @(posedge clk or negedge bary_rst_n_l1[1]) begin
		if (!bary_rst_n_l1[1]) r_st_idle_pl[15:0] <= 16'hFFFF;
		else begin
			r_st_idle_pl[11:0]  <= {12{st_gn[0] == S_IDLE}};
			r_st_idle_pl[15:12] <= {4{st_gn[1] == S_IDLE}};
		end
	end
	always @(posedge clk or negedge bary_rst_n_l1[2]) begin
		if (!bary_rst_n_l1[2]) begin
			r_st_idle_pl[23:16] <= 8'hFF;
			r_st_prep0[7:0]     <= 8'd0;
		end else begin
			r_st_idle_pl[23:16] <= {8{st_gn[1] == S_IDLE}};
			r_st_prep0[5:0]     <= {6{st_gn[0] == S_PREP0}};
			r_st_prep0[7:6]     <= {2{st_gn[1] == S_PREP0}};
		end
	end
	always @(posedge clk or negedge bary_rst_n_l1[3]) begin
		if (!bary_rst_n_l1[3]) r_st_idle_coord <= 16'hFFFF;
		else r_st_idle_coord <= {16{st_gn[2] == S_IDLE}};
	end
	always @(posedge clk or negedge bary_rst_n_l1[4]) begin
		if (!bary_rst_n_l1[4]) r_st_prep0[11:8] <= 4'd0;
		else r_st_prep0[11:8] <= {4{st_gn[1] == S_PREP0}};
	end
	always @(posedge clk or negedge bary_rst_n_l2[47]) begin
		if (!bary_rst_n_l2[47]) r_st_prep1 <= 12'd0;
		else r_st_prep1 <= {12{st_gn[5] == S_PREP1}};
	end
	always @(posedge clk or negedge bary_rst_n_l2[48]) begin
		if (!bary_rst_n_l2[48]) begin
			r_st_prep1_b <= 8'd0;
			r_is_bc_sub_1 <= 4'd0;
			r_is_bc_sub_2 <= 4'd0;
		end else begin
			r_st_prep1_b <= {8{st_gn[4] == S_PREP1}};
			r_is_bc_sub_1 <= {4{(st_g[3*8+:3] == S_DIV && fd_done_v[2][0]) || (st_g[3*8+:3] == S_BC && c_g[6*8+:6] != 6'd15)}};
			r_is_bc_sub_2 <= {4{(st_g[3*9+:3] == S_DIV && fd_done_v[2][1]) || (st_g[3*9+:3] == S_BC && c_g[6*9+:6] != 6'd15)}};
		end
	end
	always @(posedge clk or negedge bary_rst_n_l2[49]) begin
		if (!bary_rst_n_l2[49]) r_st_prep2_c5 <= 16'd0;
		else begin
			r_st_prep2_c5[7:0]  <= {8{(st_g[3*6+:3] == S_PREP2) && (c_g[6*6+:6] == 6'd4)}};
			r_st_prep2_c5[15:8] <= {8{(st_g[3*7+:3] == S_PREP2) && (c_g[6*7+:6] == 6'd4)}};
		end
	end

	generate
		for (gr_f = 0; gr_f < 4; gr_f = gr_f + 1) begin : g_rst_ctl
			always @(posedge clk or negedge bary_rst_n_l2[50 + gr_f]) begin
				if (!bary_rst_n_l2[50 + gr_f]) begin
					r_is_pl_fmb[8*gr_f +: 8] <= 8'd0;
					r_pl_c0_fmb[8*gr_f +: 8] <= 8'd0;
				end else begin
					r_is_pl_fmb[8*gr_f +: 8] <= {8{(st_g[3*(4*gr_f+2)+:3] == S_PREP2 && c_g[6*(4*gr_f+2)+:6] == 6'd5) || (st_g[3*(4*gr_f+2)+:3] == S_PL && c_g[6*(4*gr_f+2)+:6] != 6'd22)}};
					r_pl_c0_fmb[8*gr_f +: 8] <= {8{st_g[3*(4*gr_f+2)+:3] == S_PL && c_g[6*(4*gr_f+2)+:6] != 6'd22 && !c_g[6*(4*gr_f+2)]}};
				end
			end
			always @(posedge clk or negedge bary_rst_n_l2[54 + gr_f]) begin
				if (!bary_rst_n_l2[54 + gr_f]) begin
					r_dz_c0_fmb[8*gr_f +: 8] <= 8'd0;
					r_is_bc_fma[8*gr_f +: 8] <= 8'd0;
				end else begin
					r_dz_c0_fmb[8*gr_f +: 8] <= {8{(st_g[3*(4*gr_f+3)+:3] == S_DZ && c_g[6*(4*gr_f+3)+:6] != 6'd11 && !c_g[6*(4*gr_f+3)]) || (st_g[3*(4*gr_f+3)+:3] == S_IDLE && st_g[3*((4*gr_f+3)%3)+:3] == S_DZ)}};
					r_is_bc_fma[8*gr_f +: 8] <= {8{(st_g[3*(4*gr_f+0)+:3] == S_DIV && fd_done_v[(4*gr_f+0)/4][(4*gr_f+0)%4]) || (st_g[3*(4*gr_f+0)+:3] == S_BC && c_g[6*(4*gr_f+0)+:6] != 6'd15)}};
				end
			end
			always @(posedge clk or negedge bary_rst_n_l2[58 + gr_f]) begin
				if (!bary_rst_n_l2[58 + gr_f]) begin
					r_is_bc_fmb[8*gr_f +: 8] <= 8'd0;
					r_is_bc_fa1[8*gr_f +: 8] <= 8'd0;
				end else begin
					r_is_bc_fmb[8*gr_f +: 8] <= {8{(st_g[3*(4*gr_f+1)+:3] == S_DIV && fd_done_v[(4*gr_f+1)/4][(4*gr_f+1)%4]) || (st_g[3*(4*gr_f+1)+:3] == S_BC && c_g[6*(4*gr_f+1)+:6] != 6'd15)}};
					r_is_bc_fa1[8*gr_f +: 8] <= {8{(st_g[3*(4*gr_f+2)+:3] == S_DIV && fd_done_v[(4*gr_f+2)/4][(4*gr_f+2)%4]) || (st_g[3*(4*gr_f+2)+:3] == S_BC && c_g[6*(4*gr_f+2)+:6] != 6'd15)}};
				end
			end
			always @(posedge clk or negedge bary_rst_n_l2[62 + gr_f]) begin
				if (!bary_rst_n_l2[62 + gr_f]) begin
					r_is_bc_fa2b[8*gr_f +: 8] <= 8'd0;
					r_c0_fma_a[8*gr_f +: 8]   <= 8'd0;
				end else begin
					r_is_bc_fa2b[8*gr_f +: 8] <= {8{(st_g[3*(4*gr_f+3)+:3] == S_DIV && fd_done_v[(4*gr_f+3)/4][(4*gr_f+3)%4]) || (st_g[3*(4*gr_f+3)+:3] == S_BC && c_g[6*(4*gr_f+3)+:6] != 6'd15)}};
					r_c0_fma_a[8*gr_f +: 8]   <= {8{c_gn[4*gr_f+0][0]}};
				end
			end
			always @(posedge clk or negedge bary_rst_n_l2[66 + gr_f]) begin
				if (!bary_rst_n_l2[66 + gr_f]) begin
					r_c0_fma_b[8*gr_f +: 8] <= 8'd0;
					r_c1_a_lo[8*gr_f +: 8]  <= 8'd0;
				end else begin
					r_c0_fma_b[8*gr_f +: 8] <= {8{c_gn[4*gr_f+1][0]}};
					r_c1_a_lo[8*gr_f +: 8]  <= {8{c_gn[4*gr_f+0][1]}};
				end
			end
			always @(posedge clk or negedge bary_rst_n_l2[70 + gr_f]) begin
				if (!bary_rst_n_l2[70 + gr_f]) begin
					r_c1_a_hi[8*gr_f +: 8] <= 8'd0;
					r_c2_a[8*gr_f +: 8]    <= 8'd0;
				end else begin
					r_c1_a_hi[8*gr_f +: 8] <= {8{c_gn[4*gr_f+1][1]}};
					r_c2_a[8*gr_f +: 8]    <= {8{c_gn[4*gr_f+0][2]}};
				end
			end
			always @(posedge clk or negedge bary_rst_n_l2[74 + gr_f]) begin
				if (!bary_rst_n_l2[74 + gr_f]) begin
					r_c1_b_lo[8*gr_f +: 8] <= 8'd0;
					r_c1_b_hi[8*gr_f +: 8] <= 8'd0;
				end else begin
					r_c1_b_lo[8*gr_f +: 8] <= {8{c_gn[4*gr_f+2][1]}};
					r_c1_b_hi[8*gr_f +: 8] <= {8{c_gn[4*gr_f+3][1]}};
				end
			end
			always @(posedge clk or negedge bary_rst_n_l2[78 + gr_f]) begin
				if (!bary_rst_n_l2[78 + gr_f]) begin
					r_c2_b[8*gr_f +: 8]    <= 8'd0;
					r_fa2b_c0[8*gr_f +: 8] <= 8'd0;
				end else begin
					r_c2_b[8*gr_f +: 8]    <= {8{c_gn[4*gr_f+1][2]}};
					r_fa2b_c0[8*gr_f +: 8] <= {8{c_g[6*(4*gr_f+1)+:6] == 6'd10}};
				end
			end
			always @(posedge clk or negedge bary_rst_n_l2[82 + gr_f]) begin
				if (!bary_rst_n_l2[82 + gr_f]) begin
					r_fa2b_c1[8*gr_f +: 8] <= 8'd0;
					r_fa2b_c2[8*gr_f +: 8] <= 8'd0;
				end else begin
					r_fa2b_c1[8*gr_f +: 8] <= {8{c_g[6*(4*gr_f+2)+:6] == 6'd12}};
					r_fa2b_c2[8*gr_f +: 8] <= {8{c_g[6*(4*gr_f+3)+:6] == 6'd14}};
				end
			end
			always @(posedge clk or negedge bary_rst_n_l2[86 + gr_f]) begin
				if (!bary_rst_n_l2[86 + gr_f]) begin
					r_we_t1[8*gr_f +: 8] <= 8'd0;
					r_we_rw[8*gr_f +: 8] <= 8'd0;
				end else begin
					r_we_t1[8*gr_f +: 8] <= {8{((st_g[3*(4*gr_f+0)+:3] == S_PL) && (c_g[6*(4*gr_f+0)+:6] == 6'd4 || c_g[6*(4*gr_f+0)+:6] == 6'd6 || c_g[6*(4*gr_f+0)+:6] == 6'd8 || c_g[6*(4*gr_f+0)+:6] == 6'd10)) || (st_g[3*(4*gr_f+0)+:3] == S_DZ && c_g[6*(4*gr_f+0)+:6] == 6'd4)}};
					r_we_rw[8*gr_f +: 8] <= 8'd0;
				end
			end
			always @(posedge clk or negedge bary_rst_n_l2[90 + gr_f]) begin
				if (!bary_rst_n_l2[90 + gr_f]) begin
					r_we_b0[8*gr_f +: 8] <= 8'd0;
					r_we_b1[8*gr_f +: 8] <= 8'd0;
				end else begin
					r_we_b0[8*gr_f +: 8] <= {8{(st_g[3*(4*gr_f+2)+:3] == S_BC) && (c_g[6*(4*gr_f+2)+:6] == 6'd4)}};
					r_we_b1[8*gr_f +: 8] <= {8{(st_g[3*(4*gr_f+2)+:3] == S_BC) && (c_g[6*(4*gr_f+2)+:6] == 6'd5)}};
				end
			end
			always @(posedge clk or negedge bary_rst_n_l2[94 + gr_f]) begin
				if (!bary_rst_n_l2[94 + gr_f]) begin
					r_we_b2[8*gr_f +: 8] <= 8'd0;
					r_we_ds[8*gr_f +: 8] <= 8'd0;
				end else begin
					r_we_b2[8*gr_f +: 8] <= {8{(st_g[3*(4*gr_f+3)+:3] == S_BC) && (c_g[6*(4*gr_f+3)+:6] == 6'd14)}};
					r_we_ds[8*gr_f +: 8] <= {8{(st_g[3*(4*gr_f+3)+:3] == S_DZ) && (c_g[6*(4*gr_f+3)+:6] == 6'd10)}};
				end
			end
			for (gp = 0; gp < 4; gp = gp + 1) begin : g_rst_v
				always @(posedge clk or negedge bary_rst_n_l2[96 + 2*gr_f + (gp/2)]) begin
					if (!bary_rst_n_l2[96 + 2*gr_f + (gp/2)])
						r_we_v[32*gp + 8*gr_f +: 8] <= 8'd0;
					else
						r_we_v[32*gp + 8*gr_f +: 8] <= {8{(st_g[3*(4*gr_f+gp)+:3] == S_PL) && ({26'd0, c_g[6*(4*gr_f+gp)+:6]} == (32'd15 + 2*gp))}};
				end
				always @(posedge clk or negedge bary_rst_n_l2[104 + 2*gr_f + (gp/2)]) begin
					if (!bary_rst_n_l2[104 + 2*gr_f + (gp/2)])
						r_we_fa2b_b[32*gr_f + 8*gp +: 8] <= 8'd0;
					else
						r_we_fa2b_b[32*gr_f + 8*gp +: 8] <= {8{((st_g[3*(4*gr_f+gp)+:3] == S_PL) && (c_g[6*(4*gr_f+gp)+:6] == 6'd10 || c_g[6*(4*gr_f+gp)+:6] == 6'd12 || c_g[6*(4*gr_f+gp)+:6] == 6'd14 || c_g[6*(4*gr_f+gp)+:6] == 6'd16)) || (st_g[3*(4*gr_f+gp)+:3] == S_BC && c_g[6*(4*gr_f+gp)+:6] == 6'd8)}};
				end
			end
		end
	endgenerate
	wire unused_bary_rst = bary_rst_n_l2[38];

	wire unused_ok = &{1'b0,
		c1_co_unused, ij_carry_unused,
		fm_o[0], fm_o[1], fm_o[2], fm_o[3],
		fa1_o[0], fa1_o[1], fa1_o[2], fa1_o[3],
		fa2_o[0], fa2_o[1], fa2_o[2], fa2_o[3],
		fd_busy[0], fd_busy[1], fd_busy[2], fd_busy[3],
		fd_done[1], fd_done[2], fd_done[3]
	};
endmodule

`default_nettype wire
