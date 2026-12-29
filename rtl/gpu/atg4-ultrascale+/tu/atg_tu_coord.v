/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_coord: the normalized coordinate with 24 fraction bits before
 * the texel coordinate: repeat floor(u × 2^24) mod 2^24, mirrored repeat
 * mod 2^25, clamp to edge and border floor(u × 2^24) clamped to
 * [−16, 17] × 2^24 (the former function tu_coord of
 * include/atg_tu_fn.vh; the reference model tumodel coord_t).
 *
 * Latency:
 * - LAT = 0: combinational
 * - LAT = 1: 1 cycle pipeline register between shift and add/clamp
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_coord #(
	parameter LAT = 0
) (
	input wire clk,
	input wire rst_n,
	input wire en,
	input wire [31:0] f,
	input wire [1:0] mode,
	output wire signed [29:0] c
);
	atg_tu_coord_u #(.LAT(LAT)) u_core (
		.clk(clk), .rst_n(rst_n), .en(en),
		.f(f), .mode(mode), .unn(1'b0), .c(c)
	);
endmodule

/*
 * atg_tu_coord_u: normalized (unn = 0, floor(u * 2^24)) or unnormalized
 * (unn = 1, floor(u * 2^8) clamped to [-2^28, 2^28]) coordinate conversion.
 */
module atg_tu_coord_u #(
	parameter LAT = 0
) (
	input wire clk,
	input wire rst_n,
	input wire en,
	input wire [31:0] f,
	input wire [1:0] mode,
	input wire unn,
	output wire signed [29:0] c
);
	/* Stage 0: k = e - bias (126 norm, 142 unnorm) */
	wire [9:0] bias_s0 = unn ? 10'd142 : 10'd126;
	wire [9:0] k_s0, nk_s0;
	wire [1:0] carry_unused_0;
	am_sub #(.W(10)) u_k (.a({2'b00, f[30:23]}), .b(bias_s0), .bi(1'b0), .d(k_s0),
		.bo(carry_unused_0[0]));
	am_sub #(.W(10)) u_nk (.a(bias_s0), .b({2'b00, f[30:23]}), .bi(1'b0), .d(nk_s0), .bo(carry_unused_0[1]));

	/* Stage 0A -> Stage 0B Pipeline Registers (when LAT >= 2, reset-free datapath) */
	(* extract_reset = "no" *) reg [4:0]  r0_k;
	(* extract_reset = "no" *) reg        r0_k_neg;
	(* extract_reset = "no" *) reg [4:0]  r0_nk_r, r0_nk_st;
	(* extract_reset = "no" *) reg [31:0] r0_f;
	(* extract_reset = "no" *) reg [1:0]  r0_k_hi;
	(* extract_reset = "no" *) reg [1:0]  r0_kl, r0_kr;
	(* extract_reset = "no" *) reg        r0_kr_st;
	reg [1:0]  r0_mode;
	reg        r0_unn;
	/* Direct 8-bit exponent bounds (norm: [126,150]/[103,125], unnorm: [142,146]/[119,141]) */
	wire [7:0] e_s0 = f[30:23];
	wire kl_norm_s0 = (e_s0[7:1] == 7'b0111111) || (e_s0[7:4] == 4'b1000) ||
	                  ((e_s0[7:3] == 5'b10010) && (e_s0[2:0] != 3'd7));
	wire kr_norm_s0 = (e_s0 == 8'd103) || (e_s0[7:3] == 5'b01101) || (e_s0[7:3] == 5'b01110) ||
	                  ((e_s0[7:3] == 5'b01111) && (e_s0[2:0] <= 3'd5));
	wire kl_unn_s0  = (e_s0[7:1] == 7'b1000111) || ((e_s0[7:2] == 6'b100100) && (e_s0[1:0] != 2'd3));
	wire kr_unn_s0  = (e_s0 == 8'd119) || (e_s0[7:3] == 5'b01111) || (e_s0[7:3] == 5'b10000) ||
	                  ((e_s0[7:3] == 5'b10001) && (e_s0[2:1] != 2'b11));
	wire kl_s0 = unn ? kl_unn_s0 : kl_norm_s0;
	wire kr_s0 = unn ? kr_unn_s0 : kr_norm_s0;
	/* Stage-0 k[4:3] decode from exponent e_s0[7,4:1] (5 inputs = 1 LUT each) */
	wire k_hi_0_s0 = !e_s0[7] || (!e_s0[4] && !e_s0[3] && (!e_s0[2] || !e_s0[1]));
	wire k_hi_1_s0 = e_s0[7] && !e_s0[4] && ((e_s0[3:1] == 3'b011) || (e_s0[3:2] == 2'b10) || (e_s0[3:1] == 3'b110));
	wire k_hi_2_s0 = e_s0[7] && ((e_s0[4:1] == 4'b0111) || (e_s0[4:2] == 3'b100) || (e_s0[4:1] == 4'b1010));
	wire [1:0] k_hi_w = unn ? 2'd0 : {!k_hi_0_s0 && !k_hi_1_s0, k_hi_1_s0 || (!k_hi_0_s0 && !k_hi_2_s0)};
	always @(posedge clk) begin
		if (en) begin
			r0_k     <= k_s0[4:0];
			r0_k_neg <= k_s0[9];
			r0_nk_r  <= nk_s0[4:0];
			r0_nk_st <= nk_s0[4:0];
			r0_kl    <= {2{kl_s0}};
			r0_kr    <= {2{kr_s0}};
			r0_kr_st <= kr_s0;
			r0_f     <= f;
			r0_k_hi  <= k_hi_w;
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r0_mode <= 2'd0;
			r0_unn  <= 1'b0;
		end else if (en) begin
			r0_mode <= mode;
			r0_unn  <= unn;
		end
	end

	wire [4:0]  k_lo   = (LAT >= 2) ? r0_k     : k_s0[4:0];
	wire        k_neg  = (LAT >= 2) ? r0_k_neg : k_s0[9];
	wire [4:0]  nk_r   = (LAT >= 2) ? r0_nk_r  : nk_s0[4:0];
	wire [4:0]  nk_st  = (LAT >= 2) ? r0_nk_st : nk_s0[4:0];
	wire [31:0] f_s    = (LAT >= 2) ? r0_f     : f;
	wire [1:0]  mode_s = (LAT >= 2) ? r0_mode  : mode;
	wire        unn_s  = (LAT >= 2) ? r0_unn   : unn;

	wire [1:0] kl_v  = (LAT >= 2) ? r0_kl    : {2{kl_s0}};
	wire [1:0] kr_v  = (LAT >= 2) ? r0_kr    : {2{kr_s0}};
	wire       kr_st = (LAT >= 2) ? r0_kr_st : kr_s0;
	wire [14:0] sh3_lo_15;
	wire [14:0] qs_l_lo_15 = (k_lo[4:3] == 2'd0) ? sh3_lo_15 :
	                         (k_lo[4:3] == 2'd1) ? {sh3_lo_15[6:0], 8'd0} : 15'd0;
	wire [13:0] qs_l_hi0, qs_l_hi1;
	wire [23:0] qs_r24;
	am_shift #(.W(15), .SW(3)) u_qs_l_lo (.a(f_s[14:0]), .amt(k_lo[2:0]), .left(1'b1),
		.arith(1'b0), .y(sh3_lo_15));
	wire [1:0] k_hi_s0 = (LAT >= 2) ? r0_k_hi : k_hi_w;
	wire [20:0] qs_hi_p;
	assign qs_hi_p[5:0]   = (k_hi_s0 == 2'd0) ? f_s[13:8] :
	                        (k_hi_s0 == 2'd1) ? f_s[5:0]  : 6'd0;
	assign qs_hi_p[10:6]  = (k_hi_s0 == 2'd0) ? f_s[18:14] :
	                        (k_hi_s0 == 2'd1) ? f_s[10:6] :
	                        (k_hi_s0 == 2'd2) ? {f_s[2:0], 2'd0} : 5'd0;
	assign qs_hi_p[15:11] = (k_hi_s0 == 2'd0) ? {1'b1, f_s[22:19]} :
	                        (k_hi_s0 == 2'd1) ? f_s[15:11] :
	                        (k_hi_s0 == 2'd2) ? f_s[7:3] : 5'd0;
	assign qs_hi_p[20:16] = (k_hi_s0 == 2'd0) ? 5'd0 :
	                        (k_hi_s0 == 2'd1) ? f_s[20:16] :
	                        (k_hi_s0 == 2'd2) ? f_s[12:8] : f_s[4:0];
	am_shift #(.W(14), .SW(3)) u_qs_l_hi0 (.a(qs_hi_p[13:0]), .amt(k_lo[2:0]), .left(1'b1),
		.arith(1'b0), .y(qs_l_hi0));
	am_shift #(.W(14), .SW(3)) u_qs_l_hi1 (.a(qs_hi_p[20:7]), .amt(k_lo[2:0]), .left(1'b1),
		.arith(1'b0), .y(qs_l_hi1));
	am_shift #(.W(24), .SW(5)) u_qs_r (.a({1'b1, f_s[22:0]}), .amt(nk_r), .left(1'b0),
		.arith(1'b0), .y(qs_r24));
	wire [28:0] qs_l = {qs_l_hi1[13:7], qs_l_hi0[13:7], qs_l_lo_15};
	wire [28:0] qs_r = {5'd0, qs_r24};
	/* Nibble-parallel sticky computation */
	wire [23:0] f_s_pad = {1'b0, f_s[22:0]};
	wire [5:0] nib_gt;
	assign nib_gt[0] = (nk_st[4] || nk_st[3] || nk_st[2]);
	assign nib_gt[1] = (nk_st[4] || nk_st[3]);
	assign nib_gt[2] = (nk_st[4] || (nk_st[3:2] == 2'd3));
	assign nib_gt[3] = nk_st[4];
	assign nib_gt[4] = (nk_st[4:2] == 3'd5);
	assign nib_gt[5] = 1'b0;
	wire [5:0] st_nib;
	genvar gc_st;
	generate
	for (gc_st = 0; gc_st < 6; gc_st = gc_st + 1) begin : g_st_nib
		wire [3:0] nib = f_s_pad[gc_st*4 +: 4];
		wire nib_all  = |nib;
		wire nib_part = (nk_st[1:0] == 2'd1) ? nib[0] :
		                (nk_st[1:0] == 2'd2) ? (|nib[1:0]) :
		                (nk_st[1:0] == 2'd3) ? (|nib[2:0]) : 1'b0;
		assign st_nib[gc_st] = (nib_gt[gc_st] && nib_all) || ((nk_st[4:2] == gc_st[2:0]) && nib_part);
	end
	endgenerate
	wire st = (k_neg && !kr_st) || (kr_st && (|st_nib));
	wire [14:0] q_lo = kl_v[0] ? qs_l[14:0]  : kr_v[0] ? qs_r[14:0]  : 15'd0;
	wire [13:0] q_hi = kl_v[1] ? qs_l[28:15] : kr_v[1] ? qs_r[28:15] : 14'd0;
	wire [28:0] q = {q_hi, q_lo};
	wire nan_0 = (f_s[30:23] == 8'hFF && f_s[22:0] != 23'd0);
	wire k_ge25_0 = (!k_neg && !kl_v[0]);

	/* Stage 1 Pipeline Registers (LAT >= 1) */
	reg [14:0] r_q_lo;
	reg [13:0] r_q_hi;
	reg r_st;
	reg r_sign;
	reg [7:0] r_exp;
	reg r_nan;
	reg r_k_ge25;
	reg [1:0] r_mode;
	reg r_unn;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_q_lo    <= 15'd0;
			r_q_hi    <= 14'd0;
			r_st      <= 1'b0;
			r_sign    <= 1'b0;
			r_exp     <= 8'd0;
			r_nan     <= 1'b0;
			r_k_ge25  <= 1'b0;
			r_mode    <= 2'd0;
			r_unn     <= 1'b0;
		end else if (en) begin
			r_q_lo    <= q_lo;
			r_q_hi    <= q_hi;
			r_st      <= st;
			r_sign    <= f_s[31];
			r_exp     <= f_s[30:23];
			r_nan     <= nan_0;
			r_k_ge25  <= k_ge25_0;
			r_mode    <= mode_s;
			r_unn     <= unn_s;
		end
	end

	wire [28:0] s_q      = (LAT >= 1) ? {r_q_hi, r_q_lo} : q;
	wire        s_st     = (LAT >= 1) ? r_st      : st;
	wire        s_sign   = (LAT >= 1) ? r_sign    : f_s[31];
	wire [7:0]  s_exp    = (LAT >= 1) ? r_exp     : f_s[30:23];
	wire        s_nan    = (LAT >= 1) ? r_nan     : nan_0;
	wire        s_k_ge25 = (LAT >= 1) ? r_k_ge25  : k_ge25_0;
	wire [1:0]  s_mode   = (LAT >= 1) ? r_mode    : mode_s;
	wire        s_unn    = (LAT >= 1) ? r_unn     : unn_s;

	/* Stage 2: two's complement negation via carry chain, selected by s_sign */
	wire [29:0] tv_neg;
	wire tv_neg_co_unused;
	am_add #(.W(30)) u_tv_neg (.a({1'b1, ~s_q}), .b(30'd0), .ci(!s_st), .s(tv_neg), .co(tv_neg_co_unused));
	wire [29:0] tv_s1 = s_sign ? tv_neg : {1'b0, s_q};

	/* Check tv_s1[15:0] != 0 directly from s_q[15:0] without waiting for tv_s1 carry chain */
	wire tv_lo16_nz_w = (s_sign && s_st) ? !(&s_q[15:0]) : (s_q[15:0] != 16'd0);

	/* Stage 2A -> Stage 2B Pipeline Registers (when LAT >= 2) */
	reg [29:0] r2_tv;
	reg        r2_tv_lo16_nz;
	reg        r2_unn;
	reg        r2_zero_nan, r2_wrap_zero, r2_exp_ge_clamp, r2_sign;
	reg [1:0]  r2_mode;
	wire s_zero_nan      = (s_exp == 8'd0 || s_nan);
	wire s_wrap_zero     = (s_exp == 8'hFF || s_k_ge25);
	wire s_exp_ge_clamp  = s_unn ?
		(s_exp[7] && (s_exp[6:5] != 2'd0 || (s_exp[4] && (s_exp[3:2] != 2'd0 || s_exp[1:0] == 2'b11)))) :
		(s_exp[7] && (s_exp[6:2] != 5'd0 || s_exp[1:0] == 2'b11));
	wire [1:0] s_mode_eff = s_unn ? 2'b10 : s_mode;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r2_tv           <= 30'd0;
			r2_tv_lo16_nz   <= 1'b0;
			r2_unn          <= 1'b0;
			r2_zero_nan     <= 1'b0;
			r2_wrap_zero    <= 1'b0;
			r2_exp_ge_clamp <= 1'b0;
			r2_sign         <= 1'b0;
			r2_mode         <= 2'd0;
		end else if (en) begin
			r2_tv           <= tv_s1;
			r2_tv_lo16_nz   <= tv_lo16_nz_w;
			r2_unn          <= s_unn;
			r2_zero_nan     <= s_zero_nan;
			r2_wrap_zero    <= s_wrap_zero;
			r2_exp_ge_clamp <= s_exp_ge_clamp;
			r2_sign         <= s_sign;
			r2_mode         <= s_mode_eff;
		end
	end

	wire [29:0] tv    = (LAT >= 2) ? r2_tv  : tv_s1;
	wire        f_unn = (LAT >= 2) ? r2_unn : s_unn;

	wire [24:0] t = tv[24:0];
	wire signed [29:0] tvs = tv;
	wire tv_lo24_nz = (LAT >= 2) ? (r2_tv_lo16_nz || (tvs[23:16] != 8'd0)) : (tvs[23:0] != 24'd0);
	wire tv_lt_min = tvs[29] && !tvs[28];
	wire tv_gt_max = !tvs[29] && (tvs[28] && tvs[27:24] != 4'd0 && (tvs[27:24] != 4'd1 || tv_lo24_nz));
	wire zn   = (LAT >= 2) ? r2_zero_nan     : s_zero_nan;
	wire wz   = (LAT >= 2) ? r2_wrap_zero    : s_wrap_zero;
	wire e1   = (LAT >= 2) ? r2_exp_ge_clamp : s_exp_ge_clamp;
	wire sg   = (LAT >= 2) ? r2_sign         : s_sign;
	wire [1:0] fm = (LAT >= 2) ? r2_mode     : s_mode_eff;
	wire [29:0] c_min = -30'sd268435456;
	wire [29:0] c_max = {5'b01000, !f_unn, 24'd0};
	wire [29:0] c_wrap = {5'd0, fm[0] ? t[24] : 1'b0, t[23:0]};

	wire c_clamp_min = e1 ?  sg : tv_lt_min;
	wire c_clamp_max = e1 ? !sg : tv_gt_max;
	assign c = zn ? 30'sd0 :
	           fm[1] ? (c_clamp_min ? c_min : c_clamp_max ? c_max : tvs) :
	           wz ? 30'sd0 : c_wrap;

	wire unused_lat0 = (LAT == 0) ? &{1'b0, clk, rst_n, en} : 1'b0;
	wire unused_ok = &{1'b0, carry_unused_0, tv_neg_co_unused, unused_lat0, k_s0[8:5], nk_s0[9:5], qs_l_hi0[6:0], qs_l_hi1[6:0]};
endmodule

`default_nettype wire
