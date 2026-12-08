/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_layer: Vulkan's layer clamp(RNE(f), 0, cnt − 1); NaN, zeros,
 * denormals and negative values give 0 (the former function tu_layer of
 * include/atg_tu_fn.vh; the reference model tumodel rne_layer).  Combinational.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_layer #(
	parameter LAT = 0
) (
	input wire clk,
	input wire rst_n,
	input wire en,
	input wire [31:0] f,
	input wire [15:0] cnt,
	output wire [15:0] l
);
	wire rst_inv = !rst_n;

	/* k = 150 - e: for 1 <= k <= 24, 1.f >> k, the remainder and half the step */
	wire [8:0] k_s0;
	wire [23:0] qs;
	wire [24:0] tv;
	wire [15:0] c1;
	wire [2:0] carry_unused;
	am_sub #(.W(9)) u_k (.a(9'd150), .b({1'b0, f[30:23]}), .bi(1'b0), .d(k_s0), .bo(carry_unused[0]));
	wire kin_s0 = !k_s0[8] && k_s0 >= 9'd1 && k_s0 <= 9'd24;

	/* Stage 0A -> Stage 0B Pipeline Registers (when LAT >= 3) */
	(* keep = "true", dont_touch = "true" *) reg [8:0]  r0_k, r0_k_qs_hi, r0_k_rb_a, r0_k_rb_b, r0_k_sb_a, r0_k_sb_b;
	(* keep = "true", dont_touch = "true" *) reg        r0_kin_q_lo, r0_kin_q_hi, r0_kin_rb_a, r0_kin_rb_b, r0_kin_sb_a, r0_kin_sb_b;
	reg [31:0] r0_f;
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			r0_k        <= 9'd0;
			r0_k_qs_hi  <= 9'd0;
			r0_k_rb_a   <= 9'd0;
			r0_k_rb_b   <= 9'd0;
			r0_k_sb_a   <= 9'd0;
			r0_k_sb_b   <= 9'd0;
			r0_kin_q_lo <= 1'b0;
			r0_kin_q_hi <= 1'b0;
			r0_kin_rb_a <= 1'b0;
			r0_kin_rb_b <= 1'b0;
			r0_kin_sb_a <= 1'b0;
			r0_kin_sb_b <= 1'b0;
			r0_f        <= 32'd0;
		end else if (en) begin
			r0_k        <= k_s0;
			r0_k_qs_hi  <= k_s0;
			r0_k_rb_a   <= k_s0;
			r0_k_rb_b   <= k_s0;
			r0_k_sb_a   <= k_s0;
			r0_k_sb_b   <= k_s0;
			r0_kin_q_lo <= kin_s0;
			r0_kin_q_hi <= kin_s0;
			r0_kin_rb_a <= kin_s0;
			r0_kin_rb_b <= kin_s0;
			r0_kin_sb_a <= kin_s0;
			r0_kin_sb_b <= kin_s0;
			r0_f        <= f;
		end
	end

	wire [8:0]  k        = (LAT >= 3) ? r0_k        : k_s0;
	wire [8:0]  k_qs_hi  = (LAT >= 3) ? r0_k_qs_hi  : k_s0;
	wire [8:0]  k_rb_a   = (LAT >= 3) ? r0_k_rb_a   : k_s0;
	wire [8:0]  k_rb_b   = (LAT >= 3) ? r0_k_rb_b   : k_s0;
	wire [8:0]  k_sb_a   = (LAT >= 3) ? r0_k_sb_a   : k_s0;
	wire [8:0]  k_sb_b   = (LAT >= 3) ? r0_k_sb_b   : k_s0;
	wire        kin_q_lo = (LAT >= 3) ? r0_kin_q_lo : kin_s0;
	wire        kin_q_hi = (LAT >= 3) ? r0_kin_q_hi : kin_s0;
	wire        kin_rb_a = (LAT >= 3) ? r0_kin_rb_a : kin_s0;
	wire        kin_rb_b = (LAT >= 3) ? r0_kin_rb_b : kin_s0;
	wire        kin_sb_a = (LAT >= 3) ? r0_kin_sb_a : kin_s0;
	wire        kin_sb_b = (LAT >= 3) ? r0_kin_sb_b : kin_s0;
	wire [31:0] f_s      = (LAT >= 3) ? r0_f        : f;

	wire [4:0] k_lo, k_hi, kq_lo, kq_hi;
	wire k_mid0, k_mid1;
`ifdef SYNTH_KINTEX7
	genvar g_kl;
	generate
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_klm0 (.O(k_mid0), .I0(k[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_klm1 (.O(k_mid1), .I0(k[1]));
	for (g_kl = 0; g_kl < 5; g_kl = g_kl + 1) begin : g_kl_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_kllo (.O(k_lo[g_kl]),  .I0(k[g_kl]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_klhi (.O(k_hi[g_kl]),  .I0(k[g_kl]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_kqlo (.O(kq_lo[g_kl]), .I0(k_qs_hi[g_kl]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_kqhi (.O(kq_hi[g_kl]), .I0(k_qs_hi[g_kl]));
	end
	endgenerate
`else
	assign k_lo = k[4:0]; assign k_hi = k[4:0];
	assign k_mid0 = k[0]; assign k_mid1 = k[1];
	assign kq_lo = k_qs_hi[4:0]; assign kq_hi = k_qs_hi[4:0];
`endif
	wire [23:0] l_ar = {1'b1, f_s[22:0]};
	wire [23:0] la_s0, la_s1, la_s2, la_s3;
	assign la_s0[11:0]  = k_lo[0] ? l_ar[12:1]           : l_ar[11:0];
	assign la_s0[17:12] = k_mid0  ? l_ar[18:13]          : l_ar[17:12];
	assign la_s0[23:18] = k_hi[0] ? {1'b0, l_ar[23:19]}  : l_ar[23:18];
	assign la_s1[11:0]  = k_lo[1] ? la_s0[13:2]          : la_s0[11:0];
	assign la_s1[17:12] = k_mid1  ? la_s0[19:14]         : la_s0[17:12];
	assign la_s1[23:18] = k_hi[1] ? {2'b0, la_s0[23:20]} : la_s0[23:18];
	assign la_s2[11:0]  = k_lo[2] ? la_s1[15:4]          : la_s1[11:0];
	assign la_s2[23:12] = k_hi[2] ? {4'b0, la_s1[23:16]} : la_s1[23:12];
	assign la_s3[11:0]  = k_lo[3] ? la_s2[19:8]          : la_s2[11:0];
	assign la_s3[23:12] = k_hi[3] ? {8'b0, la_s2[23:20]} : la_s2[23:12];
	wire [11:0] qs_lo_12 = k_lo[4] ? {4'b0, la_s3[23:16]} : la_s3[11:0];
	wire [23:12] lb_s0, lb_s1, lb_s2, lb_s3;
	assign lb_s0[17:12] = kq_lo[0] ? l_ar[18:13]          : l_ar[17:12];
	assign lb_s0[23:18] = kq_hi[0] ? {1'b0, l_ar[23:19]}  : l_ar[23:18];
	assign lb_s1[17:12] = kq_lo[1] ? lb_s0[19:14]         : lb_s0[17:12];
	assign lb_s1[23:18] = kq_hi[1] ? {2'b0, lb_s0[23:20]} : lb_s0[23:18];
	assign lb_s2[17:12] = kq_lo[2] ? lb_s1[21:16]         : lb_s1[17:12];
	assign lb_s2[23:18] = kq_hi[2] ? {4'b0, lb_s1[23:22]} : lb_s1[23:18];
	assign lb_s3[17:12] = kq_lo[3] ? {2'b0, lb_s2[23:20]} : lb_s2[17:12];
	assign lb_s3[23:18] = kq_hi[3] ? 6'd0                 : lb_s2[23:18];
	wire [23:12] qs_hi_12 = {kq_hi[4] ? 6'd0 : lb_s3[23:18], kq_lo[4] ? 6'd0 : lb_s3[17:12]};
	assign qs = {qs_hi_12, qs_lo_12};
	wire unused_k4_hi = k_hi[4];
	wire [11:0] q_lo = kin_q_lo ? qs[11:0]  : 12'd0;
	wire [11:0] q_hi = kin_q_hi ? qs[23:12] : 12'd0;
	wire [23:0] q = {q_hi, q_lo};
	reg round_lo, round_hi;
	always @(*) begin
		if (!kin_rb_a) begin
			round_lo = 1'b0;
		end else begin
			case (k_rb_a[4:0])
			5'd1:  round_lo = f_s[0];
			5'd2:  round_lo = f_s[1];
			5'd3:  round_lo = f_s[2];
			5'd4:  round_lo = f_s[3];
			5'd5:  round_lo = f_s[4];
			5'd6:  round_lo = f_s[5];
			5'd7:  round_lo = f_s[6];
			5'd8:  round_lo = f_s[7];
			5'd9:  round_lo = f_s[8];
			5'd10: round_lo = f_s[9];
			5'd11: round_lo = f_s[10];
			5'd12: round_lo = f_s[11];
			default: round_lo = 1'b0;
			endcase
		end
		if (!kin_rb_b) begin
			round_hi = 1'b0;
		end else begin
			case (k_rb_b[4:0])
			5'd13: round_hi = f_s[12];
			5'd14: round_hi = f_s[13];
			5'd15: round_hi = f_s[14];
			5'd16: round_hi = f_s[15];
			5'd17: round_hi = f_s[16];
			5'd18: round_hi = f_s[17];
			5'd19: round_hi = f_s[18];
			5'd20: round_hi = f_s[19];
			5'd21: round_hi = f_s[20];
			5'd22: round_hi = f_s[21];
			5'd23: round_hi = f_s[22];
			5'd24: round_hi = 1'b1;
			default: round_hi = 1'b0;
			endcase
		end
	end
	wire round_bit = round_lo | round_hi;
	wire unused_k_rb = &{1'b0, k_rb_a[8:5], k_rb_b[8:5]};

	/* Kogge-Stone log-depth prefix-OR (depth 5 OR2 levels) + split mux for sticky_bit */
	wire [22:0] st_p1, st_p2, st_p3, st_p4, st_pref;
	genvar gst;
	generate
	for (gst = 0; gst < 23; gst = gst + 1) begin : g_stpref
		assign st_p1[gst]   = (gst >= 1)  ? (f_s[gst]   | f_s[gst - 1])  : f_s[gst];
		assign st_p2[gst]   = (gst >= 2)  ? (st_p1[gst] | st_p1[gst - 2]) : st_p1[gst];
		assign st_p3[gst]   = (gst >= 4)  ? (st_p2[gst] | st_p2[gst - 4]) : st_p2[gst];
		assign st_p4[gst]   = (gst >= 8)  ? (st_p3[gst] | st_p3[gst - 8]) : st_p3[gst];
		assign st_pref[gst] = (gst >= 16) ? (st_p4[gst] | st_p4[gst - 16]) : st_p4[gst];
	end
	endgenerate

	reg sticky_lo, sticky_hi;
	always @(*) begin
		if (!kin_sb_a) begin
			sticky_lo = 1'b0;
		end else begin
			case (k_sb_a[4:0])
			5'd2:  sticky_lo = st_pref[0];
			5'd3:  sticky_lo = st_pref[1];
			5'd4:  sticky_lo = st_pref[2];
			5'd5:  sticky_lo = st_pref[3];
			5'd6:  sticky_lo = st_pref[4];
			5'd7:  sticky_lo = st_pref[5];
			5'd8:  sticky_lo = st_pref[6];
			5'd9:  sticky_lo = st_pref[7];
			5'd10: sticky_lo = st_pref[8];
			5'd11: sticky_lo = st_pref[9];
			5'd12: sticky_lo = st_pref[10];
			5'd13: sticky_lo = st_pref[11];
			default: sticky_lo = 1'b0;
			endcase
		end
		if (!kin_sb_b) begin
			sticky_hi = 1'b0;
		end else begin
			case (k_sb_b[4:0])
			5'd14: sticky_hi = st_pref[12];
			5'd15: sticky_hi = st_pref[13];
			5'd16: sticky_hi = st_pref[14];
			5'd17: sticky_hi = st_pref[15];
			5'd18: sticky_hi = st_pref[16];
			5'd19: sticky_hi = st_pref[17];
			5'd20: sticky_hi = st_pref[18];
			5'd21: sticky_hi = st_pref[19];
			5'd22: sticky_hi = st_pref[20];
			5'd23: sticky_hi = st_pref[21];
			5'd24: sticky_hi = st_pref[22];
			default: sticky_hi = 1'b0;
			endcase
		end
	end
	wire sticky_bit = sticky_lo | sticky_hi;
	wire unused_k_sb = &{1'b0, k_sb_a[8:5], k_sb_b[8:5]};

	/* Pipeline register when LAT >= 1 */
	reg [23:0] r_q;
	reg        r_round_bit, r_sticky_bit;
	reg [8:0]  r_k;
	reg [15:0] r_cnt;
	reg [31:0] r_f;

	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			r_q          <= 24'd0;
			r_round_bit  <= 1'b0;
			r_sticky_bit <= 1'b0;
			r_k          <= 9'd0;
			r_cnt        <= 16'd0;
			r_f          <= 32'd0;
		end else if (en) begin
			r_q          <= q;
			r_round_bit  <= round_bit;
			r_sticky_bit <= sticky_bit;
			r_k          <= k;
			r_cnt        <= cnt;
			r_f          <= f_s;
		end
	end

	wire [23:0] s1_q          = (LAT >= 1) ? r_q          : q;
	wire        s1_round_bit  = (LAT >= 1) ? r_round_bit  : round_bit;
	wire        s1_sticky_bit = (LAT >= 1) ? r_sticky_bit : sticky_bit;
	wire [8:0]  s1_k          = (LAT >= 1) ? r_k          : k;
	wire [15:0] s1_cnt        = (LAT >= 1) ? r_cnt        : cnt;
	wire [31:0] s1_f          = (LAT >= 1) ? r_f          : f_s;

	wire rnd = s1_round_bit && (s1_sticky_bit || s1_q[0]);
	am_add #(.W(25)) u_tv (.a({1'b0, s1_q}), .b(25'd0), .ci(rnd), .s(tv),
		.co(carry_unused[1]));
	am_sub #(.W(16)) u_c1 (.a(s1_cnt), .b(16'd0), .bi(1'b1), .d(c1), .bo(carry_unused[2]));

	/* Stage 1 -> Stage 2 Pipeline Registers (when LAT >= 2) */
	reg [24:0] r2_tv;
	reg [15:0] r2_c1;
	reg [15:0] r2_cnt;
	reg        r2_zero_neg;
	reg        r2_k_ovf;
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			r2_tv       <= 25'd0;
			r2_c1       <= 16'd0;
			r2_cnt      <= 16'd0;
			r2_zero_neg <= 1'b0;
			r2_k_ovf    <= 1'b0;
		end else if (en) begin
			r2_tv       <= tv;
			r2_c1       <= c1;
			r2_cnt      <= s1_cnt;
			r2_zero_neg <= (s1_f[30:23] == 8'd0 || (s1_f[30:23] == 8'hFF && s1_f[22:0] != 23'd0) || s1_f[31]);
			r2_k_ovf    <= (s1_k[8] || s1_k == 9'd0);
		end
	end

	wire [24:0] s2_tv       = (LAT >= 2) ? r2_tv       : tv;
	wire [15:0] s2_c1       = (LAT >= 2) ? r2_c1       : c1;
	wire [15:0] s2_cnt      = (LAT >= 2) ? r2_cnt      : s1_cnt;
	wire        s2_zero_neg = (LAT >= 2) ? r2_zero_neg : (s1_f[30:23] == 8'd0 || (s1_f[30:23] == 8'hFF && s1_f[22:0] != 23'd0) || s1_f[31]);
	wire        s2_k_ovf    = (LAT >= 2) ? r2_k_ovf    : (s1_k[8] || s1_k == 9'd0);

	wire [15:0] cmp_d_unused;
	wire        cmp_bo;
	am_sub #(.W(16)) u_cmp (.a(s2_tv[15:0]), .b(s2_cnt), .bi(1'b0), .d(cmp_d_unused), .bo(cmp_bo));
	wire tv_ge_cnt = (s2_tv[24:16] != 9'd0) || !cmp_bo;

	/* Stage 2 -> Stage 3 Pipeline Registers (when LAT >= 3, replicated select bits for fanout <= 8) */
	(* max_fanout = 16 *) reg [15:0] r3_tv;
	(* max_fanout = 16 *) reg [15:0] r3_c1;
	(* keep = "true", dont_touch = "true" *) reg [1:0] r3_zero_neg;
	(* keep = "true", dont_touch = "true" *) reg [1:0] r3_ovf;
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			r3_tv       <= 16'd0;
			r3_c1       <= 16'd0;
			r3_zero_neg <= 2'd0;
			r3_ovf      <= 2'd0;
		end else if (en) begin
			r3_tv       <= s2_tv[15:0];
			r3_c1       <= s2_c1;
			r3_zero_neg <= {2{s2_zero_neg}};
			r3_ovf      <= {2{s2_k_ovf || tv_ge_cnt}};
		end
	end

	wire [15:0] s3_tv          = (LAT >= 3) ? r3_tv       : s2_tv[15:0];
	wire [15:0] s3_c1          = (LAT >= 3) ? r3_c1       : s2_c1;
	wire [1:0]  s3_zero_neg    = (LAT >= 3) ? r3_zero_neg : {2{s2_zero_neg}};
	wire [1:0]  s3_ovf         = (LAT >= 3) ? r3_ovf      : {2{s2_k_ovf || tv_ge_cnt}};

	assign l[7:0]  = s3_zero_neg[0] ? 8'd0 : s3_ovf[0] ? s3_c1[7:0]  : s3_tv[7:0];
	assign l[15:8] = s3_zero_neg[1] ? 8'd0 : s3_ovf[1] ? s3_c1[15:8] : s3_tv[15:8];

	wire unused_lat0 = (LAT == 0) ? &{1'b0, clk, rst_n, en} : 1'b0;
	wire unused_ok = &{1'b0, unused_lat0, unused_k4_hi, cmp_d_unused};
endmodule

`default_nettype wire
