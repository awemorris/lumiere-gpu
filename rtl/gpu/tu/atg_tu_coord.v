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
	wire [2:0]  en_g;
	wire [24:0] en_b;
	wire [15:6] en_b_hi;
	wire [7:0]  rst_n_b;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ceg0 (.O(en_g[0]), .I0(en));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ceg1 (.O(en_g[1]), .I0(en));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ceg2 (.O(en_g[2]), .I0(en));
	genvar gc_eb;
	generate
	for (gc_eb = 0; gc_eb < 25; gc_eb = gc_eb + 1) begin : g_coord_eb
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ceb (.O(en_b[gc_eb]), .I0(en_g[gc_eb >= 13]));
	end
	for (gc_eb = 6; gc_eb < 16; gc_eb = gc_eb + 1) begin : g_coord_ebh
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_cebh (.O(en_b_hi[gc_eb]), .I0(en_g[2]));
	end
	for (gc_eb = 0; gc_eb < 8; gc_eb = gc_eb + 1) begin : g_coord_rb
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_crb (.O(rst_n_b[gc_eb]), .I0(rst_n));
	end
	endgenerate
`else
	assign en_g    = {3{en}};
	assign en_b    = {25{en}};
	assign en_b_hi = {10{en}};
	assign rst_n_b = {8{rst_n}};
`endif
	/* Stage 0: k = e - 126: 1.f << k (0 <= k < 25) or >> -k with the sticky (-24 < k < 0) */
	wire [30:23] f_ek_b, f_ed_b;
	wire f_ek_nk23;
`ifdef SYNTH_KINTEX7
	genvar gc_fe;
	generate
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_feknk (.O(f_ek_nk23), .I0(f[23]));
	for (gc_fe = 23; gc_fe < 31; gc_fe = gc_fe + 1) begin : g_fe
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fek (.O(f_ek_b[gc_fe]), .I0(f[gc_fe]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fed (.O(f_ed_b[gc_fe]), .I0(f[gc_fe]));
	end
	endgenerate
`else
	assign f_ek_b = f[30:23];
	assign f_ed_b = f[30:23];
	assign f_ek_nk23 = f[23];
`endif
	wire [9:0] k_s0, nk_s0;
	wire [1:0] carry_unused_0;
	am_sub #(.W(10)) u_k (.a({2'b00, f_ek_b}), .b(10'd126), .bi(1'b0), .d(k_s0),
		.bo(carry_unused_0[0]));
	am_sub #(.W(10)) u_nk (.a(10'd126), .b({2'b00, f_ek_b[30:24], f_ek_nk23}), .bi(1'b0), .d(nk_s0), .bo(carry_unused_0[1]));

	/* Stage 0A -> Stage 0B Pipeline Registers (when LAT >= 2, reset-free datapath) */
	(* keep = "true", equivalent_register_removal = "no", extract_reset = "no" *) reg [9:0]  r0_k_a, r0_k_b0, r0_k_b1, r0_k_c, r0_k_d;
	(* keep = "true", equivalent_register_removal = "no", extract_reset = "no" *) reg [9:0]  r0_nk_a, r0_nk_b, r0_nk_c;
	(* keep = "true", equivalent_register_removal = "no", extract_reset = "no" *) reg [31:0] r0_f_l0, r0_f_l1, r0_f_r0, r0_f_r1, r0_f_s;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [1:0] r0_k_hi_lo0, r0_k_hi_lo1, r0_k_hi_hi0, r0_k_hi_hi1;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0] r0_kl_r, r0_kr_r;
	(* extract_reset = "no" *) reg r0_kr_st;
	reg [1:0]  r0_mode;
	/* Direct 8-bit exponent bounds (e in [126,150] for kl, [103,125] for kr) in parallel with u_k/u_nk */
	wire [7:0] e_s0 = f_ed_b;
	wire kl_s0 = (e_s0[7:1] == 7'b0111111) || (e_s0[7:4] == 4'b1000) ||
	             ((e_s0[7:3] == 5'b10010) && (e_s0[2:0] != 3'd7));
	wire kr_s0 = (e_s0 == 8'd103) || (e_s0[7:3] == 5'b01101) || (e_s0[7:3] == 5'b01110) ||
	             ((e_s0[7:3] == 5'b01111) && (e_s0[2:0] <= 3'd5));
	/* Stage-0 k[4:3] decode from exponent e_s0[7,4:1] (5 inputs = 1 LUT each) */
	wire k_hi_0_s0 = !e_s0[7] || (!e_s0[4] && !e_s0[3] && (!e_s0[2] || !e_s0[1]));
	wire k_hi_1_s0 = e_s0[7] && !e_s0[4] && ((e_s0[3:1] == 3'b011) || (e_s0[3:2] == 2'b10) || (e_s0[3:1] == 3'b110));
	wire k_hi_2_s0 = e_s0[7] && ((e_s0[4:1] == 4'b0111) || (e_s0[4:2] == 3'b100) || (e_s0[4:1] == 4'b1010));
	wire [1:0] k_hi_w = {!k_hi_0_s0 && !k_hi_1_s0, k_hi_1_s0 || (!k_hi_0_s0 && !k_hi_2_s0)};
	always @(posedge clk) begin
		if (en_b[0]) begin r0_k_a <= k_s0; r0_k_b0[4:0] <= k_s0[4:0]; end
		if (en_b[1]) begin r0_k_b0[9:5] <= k_s0[9:5]; r0_k_b1 <= k_s0; end
		if (en_b[2]) begin r0_k_c <= k_s0; r0_k_d[4:0] <= k_s0[4:0]; end
		if (en_b[3]) begin r0_k_d[9:5] <= k_s0[9:5]; r0_nk_a <= nk_s0; end
		if (en_b[4]) begin r0_nk_b <= nk_s0; r0_nk_c[4:0] <= nk_s0[4:0]; end
		if (en_b[5]) begin r0_nk_c[9:5] <= nk_s0[9:5]; r0_kl_r <= {4{kl_s0}}; r0_kr_r <= {4{kr_s0}}; r0_kr_st <= kr_s0; end
		if (en_b[6])     r0_f_l0[7:0]   <= f[7:0];
		if (en_b_hi[6])  r0_f_l0[15:8]  <= f[15:8];
		if (en_b[7])     r0_f_l0[23:16] <= f[23:16];
		if (en_b_hi[7])  r0_f_l0[31:24] <= f[31:24];
		if (en_b[8])     r0_f_l1[7:0]   <= f[7:0];
		if (en_b_hi[8])  r0_f_l1[15:8]  <= f[15:8];
		if (en_b[9])     r0_f_l1[23:16] <= f[23:16];
		if (en_b_hi[9])  r0_f_l1[31:24] <= f[31:24];
		if (en_b[10])    r0_f_r0[7:0]   <= f[7:0];
		if (en_b_hi[10]) r0_f_r0[15:8]  <= f[15:8];
		if (en_b[11])    r0_f_r0[23:16] <= f[23:16];
		if (en_b_hi[11]) r0_f_r0[31:24] <= f[31:24];
		if (en_b[12])    r0_f_r1[7:0]   <= f[7:0];
		if (en_b_hi[12]) r0_f_r1[15:8]  <= f[15:8];
		if (en_b[13])    r0_f_r1[23:16] <= f[23:16];
		if (en_b_hi[13]) r0_f_r1[31:24] <= f[31:24];
		if (en_b[14])    r0_f_s[7:0]    <= f[7:0];
		if (en_b_hi[14]) r0_f_s[15:8]   <= f[15:8];
		if (en_b[15])    r0_f_s[23:16]  <= f[23:16];
		if (en_b_hi[15]) r0_f_s[31:24]  <= f[31:24];
		if (en_b[16]) begin r0_k_hi_lo0 <= k_hi_w; r0_k_hi_lo1 <= k_hi_w; r0_k_hi_hi0 <= k_hi_w; r0_k_hi_hi1 <= k_hi_w; end
	end
	always @(posedge clk or negedge rst_n_b[5]) begin
		if (!rst_n_b[5])
			r0_mode <= 2'd0;
		else if (en_b[16])
			r0_mode <= mode;
	end

	wire [9:0]  k_a    = (LAT >= 2) ? r0_k_a  : k_s0;
	wire [9:0]  k_b0   = (LAT >= 2) ? r0_k_b0 : k_s0;
	wire [9:0]  k_b1   = (LAT >= 2) ? r0_k_b1 : k_s0;
	wire [9:0]  k      = (LAT >= 2) ? r0_k_c  : k_s0;
	wire [9:0]  k_hi   = (LAT >= 2) ? r0_k_d  : k_s0;
	wire [9:0]  nk_a   = (LAT >= 2) ? r0_nk_a : nk_s0;
	wire [9:0]  nk_b   = (LAT >= 2) ? r0_nk_b : nk_s0;
	wire [9:0]  nk     = (LAT >= 2) ? r0_nk_c : nk_s0;
	wire [31:0] f_s_l0 = (LAT >= 2) ? r0_f_l0 : f;
	wire [31:0] f_s_l1 = (LAT >= 2) ? r0_f_l1 : f;
	wire [31:0] f_s_r0 = (LAT >= 2) ? r0_f_r0 : f;
	wire [31:0] f_s_r1 = (LAT >= 2) ? r0_f_r1 : f;
	wire [31:0] f_s    = (LAT >= 2) ? r0_f_s  : f;
	wire [1:0]  mode_s = (LAT >= 2) ? r0_mode : mode;

	wire [3:0] kl_v = (LAT >= 2) ? r0_kl_r : {4{kl_s0}};
	wire [3:0] kr_v = (LAT >= 2) ? r0_kr_r : {4{kr_s0}};
	wire kr_st = (LAT >= 2) ? r0_kr_st : kr_s0;
	wire [14:0] sh3_lo_15;
	wire [14:0] qs_l_lo_15 = (k_a[4:3] == 2'd0) ? sh3_lo_15 :
	                         (k_a[4:3] == 2'd1) ? {sh3_lo_15[6:0], 8'd0} : 15'd0;
	wire [13:0] qs_l_hi0, qs_l_hi1;
	wire [28:0] qs_r_lo, qs_r_hi;
	wire [2:0] k_a_lo, k_a_hi, k_b0_lo, k_b0_hi, k_b1_lo, k_b1_hi;
	wire [4:0] nk_a_lo, nk_a_mid, nk_b_lo, nk_b_hi;
	wire [3:0] nk_a_hi, nk_a_top;
`ifdef SYNTH_KINTEX7
	genvar g_kb;
	generate
	for (g_kb = 0; g_kb < 3; g_kb = g_kb + 1) begin : g_k_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_kalo  (.O(k_a_lo[g_kb]),  .I0(k_a[g_kb]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_kahi  (.O(k_a_hi[g_kb]),  .I0(k_a[g_kb]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_kb0lo (.O(k_b0_lo[g_kb]), .I0(k_b0[g_kb]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_kb0hi (.O(k_b0_hi[g_kb]), .I0(k_b0[g_kb]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_kb1lo (.O(k_b1_lo[g_kb]), .I0(k_b1[g_kb]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_kb1hi (.O(k_b1_hi[g_kb]), .I0(k_b1[g_kb]));
	end
	for (g_kb = 0; g_kb < 5; g_kb = g_kb + 1) begin : g_nka_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_nkalo (.O(nk_a_lo[g_kb]),  .I0(nk_a[g_kb]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_nkamid (.O(nk_a_mid[g_kb]), .I0(nk_a[g_kb]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_nkblo (.O(nk_b_lo[g_kb]),  .I0(nk_b[g_kb]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_nkbhi (.O(nk_b_hi[g_kb]),  .I0(nk_b[g_kb]));
		if (g_kb < 4) begin : g_hi
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_nkahi  (.O(nk_a_hi[g_kb]),  .I0(nk_a[g_kb]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_nkatop (.O(nk_a_top[g_kb]), .I0(nk_a[g_kb]));
		end
	end
	endgenerate
`else
	assign k_a_lo  = k_a[2:0];  assign k_a_hi  = k_a[2:0];
	assign k_b0_lo = k_b0[2:0]; assign k_b0_hi = k_b0[2:0];
	assign k_b1_lo = k_b1[2:0]; assign k_b1_hi = k_b1[2:0];
	assign nk_a_lo = nk_a[4:0]; assign nk_a_mid = nk_a[4:0]; assign nk_a_hi = nk_a[3:0]; assign nk_a_top = nk_a[3:0];
	assign nk_b_lo = nk_b[4:0]; assign nk_b_hi = nk_b[4:0];
`endif
	wire [14:0] sh3_lo_s1, sh3_lo_s2;
	assign sh3_lo_s1[7:0]  = k_a_lo[0] ? {f_s_l0[6:0], 1'b0} : f_s_l0[7:0];
	assign sh3_lo_s1[14:8] = k_a_hi[0] ? f_s_l0[13:7]        : f_s_l0[14:8];
	assign sh3_lo_s2[7:0]  = k_a_lo[1] ? {sh3_lo_s1[5:0], 2'b0} : sh3_lo_s1[7:0];
	assign sh3_lo_s2[14:8] = k_a_hi[1] ? sh3_lo_s1[12:6]        : sh3_lo_s1[14:8];
	assign sh3_lo_15[7:0]  = k_a_lo[2] ? {sh3_lo_s2[3:0], 4'b0} : sh3_lo_s2[7:0];
	assign sh3_lo_15[14:8] = k_a_hi[2] ? sh3_lo_s2[10:4]        : sh3_lo_s2[14:8];
	wire [1:0] k_hi_s0_lo0 = (LAT >= 2) ? r0_k_hi_lo0 : k_hi_w;
	wire [1:0] k_hi_s0_lo1 = (LAT >= 2) ? r0_k_hi_lo1 : k_hi_w;
	wire [1:0] k_hi_s0_hi0 = (LAT >= 2) ? r0_k_hi_hi0 : k_hi_w;
	wire [1:0] k_hi_s0_hi1 = (LAT >= 2) ? r0_k_hi_hi1 : k_hi_w;
	wire [20:0] qs_hi_p;
	assign qs_hi_p[5:0] = (k_hi_s0_lo0 == 2'd0) ? f_s_l1[13:8] :
	                      (k_hi_s0_lo0 == 2'd1) ? f_s_l1[5:0]  :
	                      (k_hi_s0_lo0 == 2'd2) ? 6'd0 : 6'd0;
	assign qs_hi_p[10:6] = (k_hi_s0_lo1 == 2'd0) ? f_s_l1[18:14] :
	                       (k_hi_s0_lo1 == 2'd1) ? f_s_l1[10:6] :
	                       (k_hi_s0_lo1 == 2'd2) ? {f_s_l1[2:0], 2'd0} : 5'd0;
	assign qs_hi_p[15:11] = (k_hi_s0_hi0 == 2'd0) ? {5'd0} :
	                        (k_hi_s0_hi0 == 2'd1) ? f_s_l1[15:11] :
	                        (k_hi_s0_hi0 == 2'd2) ? f_s_l1[7:3] : {f_s_l1[4:0]};
	assign qs_hi_p[20:16] = (k_hi_s0_hi1 == 2'd0) ? {1'b1, f_s_l1[22:19]} :
	                        (k_hi_s0_hi1 == 2'd1) ? f_s_l1[20:16] :
	                        (k_hi_s0_hi1 == 2'd2) ? f_s_l1[12:8] : 5'd0;
	wire [13:0] h0_s1, h0_s2, h1_s1, h1_s2;
	assign h0_s1[6:0]     = k_b0_lo[0] ? {qs_hi_p[5:0], 1'b0} : qs_hi_p[6:0];
	assign h0_s1[13:7]    = k_b0_hi[0] ? qs_hi_p[12:6]        : qs_hi_p[13:7];
	assign h0_s2[6:0]     = k_b0_lo[1] ? {h0_s1[4:0], 2'b0}   : h0_s1[6:0];
	assign h0_s2[13:7]    = k_b0_hi[1] ? h0_s1[11:5]          : h0_s1[13:7];
	assign qs_l_hi0[6:0]  = 7'd0;
	assign qs_l_hi0[13:7] = k_b0_hi[2] ? h0_s2[9:3]           : h0_s2[13:7];
	assign h1_s1[6:0]     = k_b1_lo[0] ? {qs_hi_p[12:7], 1'b0} : qs_hi_p[13:7];
	assign h1_s1[13:7]    = k_b1_hi[0] ? qs_hi_p[19:13]        : qs_hi_p[20:14];
	assign h1_s2[6:0]     = k_b1_lo[1] ? {h1_s1[4:0], 2'b0}    : h1_s1[6:0];
	assign h1_s2[13:7]    = k_b1_hi[1] ? h1_s1[11:5]           : h1_s1[13:7];
	assign qs_l_hi1[6:0]  = 7'd0;
	assign qs_l_hi1[13:7] = k_b1_hi[2] ? h1_s2[9:3]            : h1_s2[13:7];
	wire [28:0] r_ar = {5'd0, 1'b1, f_s_r0[22:0]};
	wire [28:0] r_s0, r_s1, r_s2, r_s3;
	assign r_s0[7:0]   = nk_a_lo[0]  ? r_ar[8:1]           : r_ar[7:0];
	assign r_s0[14:8]  = nk_a_mid[0] ? r_ar[15:9]          : r_ar[14:8];
	assign r_s0[21:15] = nk_a_hi[0]  ? r_ar[22:16]         : r_ar[21:15];
	assign r_s0[28:22] = nk_a_top[0] ? {1'b0, r_ar[28:23]} : r_ar[28:22];
	assign r_s1[7:0]   = nk_a_lo[1]  ? r_s0[9:2]           : r_s0[7:0];
	assign r_s1[14:8]  = nk_a_mid[1] ? r_s0[16:10]         : r_s0[14:8];
	assign r_s1[21:15] = nk_a_hi[1]  ? r_s0[23:17]         : r_s0[21:15];
	assign r_s1[28:22] = nk_a_top[1] ? {2'b0, r_s0[28:24]} : r_s0[28:22];
	assign r_s2[7:0]   = nk_a_lo[2]  ? r_s1[11:4]          : r_s1[7:0];
	assign r_s2[14:8]  = nk_a_mid[2] ? r_s1[18:12]         : r_s1[14:8];
	assign r_s2[21:15] = nk_a_hi[2]  ? r_s1[25:19]         : r_s1[21:15];
	assign r_s2[28:22] = nk_a_top[2] ? {4'b0, r_s1[28:26]} : r_s1[28:22];
	assign r_s3[7:0]   = nk_a_lo[3]  ? r_s2[15:8]          : r_s2[7:0];
	assign r_s3[14:8]  = nk_a_mid[3] ? r_s2[22:16]         : r_s2[14:8];
	assign r_s3[21:15] = nk_a_hi[3]  ? {1'b0, r_s2[28:23]} : r_s2[21:15];
	assign r_s3[28:22] = nk_a_top[3] ? 7'd0                : r_s2[28:22];
	assign qs_r_lo[7:0]   = nk_a_lo[4]  ? r_s3[23:16] : r_s3[7:0];
	assign qs_r_lo[11:8]  = nk_a_mid[4] ? r_s3[27:24] : r_s3[11:8];
	assign qs_r_lo[28:12] = 17'd0;
	wire [28:12] r_br = {5'd0, 1'b1, f_s_r1[22:12]};
	wire [28:12] rb_s0, rb_s1, rb_s2;
	wire [23:12] rb_s3;
	assign rb_s0[17:12] = nk_b_lo[0] ? r_br[18:13]          : r_br[17:12];
	assign rb_s0[28:18] = nk_b_hi[0] ? {1'b0, r_br[28:19]} : r_br[28:18];
	assign rb_s1[17:12] = nk_b_lo[1] ? rb_s0[19:14]         : rb_s0[17:12];
	assign rb_s1[28:18] = nk_b_hi[1] ? {2'b0, rb_s0[28:20]} : rb_s0[28:18];
	assign rb_s2[17:12] = nk_b_lo[2] ? rb_s1[21:16]         : rb_s1[17:12];
	assign rb_s2[28:18] = nk_b_hi[2] ? {4'b0, rb_s1[28:22]} : rb_s1[28:18];
	assign rb_s3[17:12] = nk_b_lo[3] ? rb_s2[25:20]         : rb_s2[17:12];
	assign rb_s3[23:18] = nk_b_hi[3] ? {3'b0, rb_s2[28:26]} : rb_s2[23:18];
	assign qs_r_hi[11:0]  = 12'd0;
	assign qs_r_hi[17:12] = nk_b_lo[4] ? 6'd0 : rb_s3[17:12];
	assign qs_r_hi[23:18] = nk_b_hi[4] ? 6'd0 : rb_s3[23:18];
	assign qs_r_hi[28:24] = 5'd0;
	wire unused_f_sr1_lo = &{1'b0, f_s_r1[11:0]};
	wire [28:0] qs_l = {qs_l_hi1[13:7], qs_l_hi0[13:7], qs_l_lo_15};
	wire unused_qs_l = &{1'b0, f_s_l0[22:15], f_s_l1[31:23], qs_l_hi0[6:0], qs_l_hi1[6:0], k_hi[9:0], k_b0[9:3], k_b1[9:3]};
	wire [28:0] qs_r = {5'd0, qs_r_hi[23:12], qs_r_lo[11:0]};
	/* Nibble-parallel sticky computation replacing 23-step sequential OR loop */
	wire [23:0] f_s_pad = {1'b0, f_s[22:0]};
	wire [5:0] nib_gt;
	assign nib_gt[0] = (nk[4] || nk[3] || nk[2]);
	assign nib_gt[1] = (nk[4] || nk[3]);
	assign nib_gt[2] = (nk[4] || (nk[3:2] == 2'd3));
	assign nib_gt[3] = nk[4];
	assign nib_gt[4] = (nk[4:2] == 3'd5);
	assign nib_gt[5] = 1'b0;
	wire [5:0] st_nib;
	genvar gc_st;
	generate
	for (gc_st = 0; gc_st < 6; gc_st = gc_st + 1) begin : g_st_nib
		wire [3:0] nib = f_s_pad[gc_st*4 +: 4];
		wire nib_all  = |nib;
		wire nib_part = (nk[1:0] == 2'd1) ? nib[0] :
		                (nk[1:0] == 2'd2) ? (|nib[1:0]) :
		                (nk[1:0] == 2'd3) ? (|nib[2:0]) : 1'b0;
		assign st_nib[gc_st] = (nib_gt[gc_st] && nib_all) || ((nk[4:2] == gc_st[2:0]) && nib_part);
	end
	endgenerate
	wire st = (k[9] && !kr_st) || (kr_st && (|st_nib));
	wire [14:0] q_lo = {
		kl_v[1] ? qs_l[14:8] : kr_v[1] ? qs_r[14:8] : 7'd0,
		kl_v[0] ? qs_l[7:0]  : kr_v[0] ? qs_r[7:0]  : 8'd0
	};
	wire [13:0] q_hi = {
		kl_v[3] ? qs_l[28:22] : kr_v[3] ? qs_r[28:22] : 7'd0,
		kl_v[2] ? qs_l[21:15] : kr_v[2] ? qs_r[21:15] : 7'd0
	};
	wire [28:0] q = {q_hi, q_lo};
	wire nan_0 = (f_s[30:23] == 8'hFF && f_s[22:0] != 23'd0);
	wire k_ge25_0 = (!k[9] && !kl_v[1]);

	/* Stage 1 Pipeline Registers (LAT >= 1) */
	reg [14:0] r_q_lo;
	reg [13:0] r_q_hi;
	reg r_st;
	(* keep = "true", dont_touch = "true" *) reg [5:0] r_sign_r;
	reg [7:0] r_exp;
	reg r_nan;
	reg r_k_ge25;
	reg [1:0] r_mode;

	always @(posedge clk or negedge rst_n_b[0]) begin
		if (!rst_n_b[0]) begin
			r_q_lo    <= 15'd0;
			r_st      <= 1'b0;
		end else if (en_b[17]) begin
			r_q_lo    <= q_lo;
			r_st      <= st;
		end
	end
	always @(posedge clk or negedge rst_n_b[1]) begin
		if (!rst_n_b[1]) begin
			r_q_hi    <= 14'd0;
			r_nan     <= 1'b0;
			r_k_ge25  <= 1'b0;
		end else if (en_b[18]) begin
			r_q_hi    <= q_hi;
			r_nan     <= nan_0;
			r_k_ge25  <= k_ge25_0;
		end
	end
	always @(posedge clk or negedge rst_n_b[2]) begin
		if (!rst_n_b[2]) begin
			r_sign_r  <= 6'd0;
			r_exp     <= 8'd0;
			r_mode    <= 2'd0;
		end else if (en_b[19]) begin
			r_sign_r  <= {6{f_s[31]}};
			r_exp     <= f_s[30:23];
			r_mode    <= mode_s;
		end
	end

	wire [28:0] s_q      = (LAT >= 1) ? {r_q_hi, r_q_lo} : q;
	wire        s_st     = (LAT >= 1) ? r_st      : st;
	wire [5:0]  s_sign_v = (LAT >= 1) ? r_sign_r  : {6{f_s[31]}};
	wire s_sign_lo = s_sign_v[5];
	wire [7:0]  s_exp    = (LAT >= 1) ? r_exp     : f_s[30:23];
	wire        s_nan    = (LAT >= 1) ? r_nan     : nan_0;
	wire        s_k_ge25 = (LAT >= 1) ? r_k_ge25  : k_ge25_0;
	wire [1:0]  s_mode   = (LAT >= 1) ? r_mode    : mode_s;

	/* Stage 2: compute ~s_q + !s_st in parallel with s_q, select by s_sign (<= 10 cmos3) */
	wire [29:0] tv_s1;
	wire carry_unused_1 = 1'b0;
	wire [31:0] tv_inv_pad = {2'b00, 1'b1, ~s_q};
	wire        tv_ci      = !s_st;
	wire [7:0]  tv_nib_all1;
	wire [7:0]  tv_lo3_all1;
	wire [7:0]  tv_cin;
	genvar gtv;
	generate
	for (gtv = 0; gtv < 8; gtv = gtv + 1) begin : g_tv_all1
		assign tv_nib_all1[gtv] = &tv_inv_pad[gtv*4 +: 4];
		assign tv_lo3_all1[gtv] = &tv_inv_pad[gtv*4 +: 3];
	end
	endgenerate
	wire tv_p8_0    = tv_nib_all1[1] && tv_nib_all1[0];
	wire tv_p8_1    = tv_nib_all1[3] && tv_nib_all1[2];
	wire tv_p8_2    = tv_nib_all1[5] && tv_nib_all1[4];
	wire tv_lo_all1 = tv_p8_0 && tv_p8_1;
	assign tv_cin[0] = tv_ci;
	assign tv_cin[1] = tv_ci && tv_nib_all1[0];
	assign tv_cin[2] = tv_ci && tv_p8_0;
	assign tv_cin[3] = tv_ci && (tv_p8_0 && tv_nib_all1[2]);
	assign tv_cin[4] = tv_ci && tv_lo_all1;
	assign tv_cin[5] = tv_ci && (tv_lo_all1 && tv_nib_all1[4]);
	assign tv_cin[6] = tv_ci && (tv_lo_all1 && tv_p8_2);
	assign tv_cin[7] = tv_ci && (tv_lo_all1 && (tv_p8_2 && tv_nib_all1[6]));
	wire [31:0] tv_s_pad;
	generate
	for (gtv = 0; gtv < 8; gtv = gtv + 1) begin : g_tv_sum
		wire [3:0] tn = tv_inv_pad[gtv*4 +: 4];
		wire tc = tv_cin[gtv];
		assign tv_s_pad[gtv*4 + 0] = tn[0] ^ tc;
		assign tv_s_pad[gtv*4 + 1] = tn[1] ^ (tc && tn[0]);
		assign tv_s_pad[gtv*4 + 2] = tn[2] ^ (tc && tn[1] && tn[0]);
		assign tv_s_pad[gtv*4 + 3] = tn[3] ^ (tc && tv_lo3_all1[gtv]);
	end
	endgenerate
	assign tv_s1[5:0]   = s_sign_v[0] ? tv_s_pad[5:0]   : s_q[5:0];
	assign tv_s1[11:6]  = s_sign_v[1] ? tv_s_pad[11:6]  : s_q[11:6];
	assign tv_s1[17:12] = s_sign_v[2] ? tv_s_pad[17:12] : s_q[17:12];
	assign tv_s1[23:18] = s_sign_v[3] ? tv_s_pad[23:18] : s_q[23:18];
	assign tv_s1[29:24] = s_sign_v[4] ? tv_s_pad[29:24] : {1'b0, s_q[28:24]};
	wire unused_tv_pad = &{1'b0, tv_s_pad[31:30], tv_nib_all1[7]};

	/* Check tv_s1[15:0] != 0 directly from s_q[15:0] without waiting for tv_s1 carry chain */
	wire tv_lo16_nz_w = (s_sign_lo && s_st) ? !(&s_q[15:0]) : (s_q[15:0] != 16'd0);

	/* Stage 2A -> Stage 2B Pipeline Registers (when LAT >= 2) */
	reg [29:0] r2_tv;
	reg        r2_tv_lo16_nz;
	reg        r2_sign, r2_nan, r2_k_ge25;
	reg [7:0]  r2_exp;
	(* keep = "true", dont_touch = "true" *) reg [4:0] r2_zero_nan_r, r2_wrap_zero_r, r2_exp_ge131_r, r2_sign_r;
	(* keep = "true", dont_touch = "true" *) reg [1:0] r2_mode_r [0:4];
	wire s_zero_nan  = (s_exp == 8'd0 || s_nan);
	wire s_wrap_zero = (s_exp == 8'hFF || s_k_ge25);
	wire s_exp_ge131 = s_exp[7] && (s_exp[6:2] != 5'd0 || s_exp[1:0] == 2'b11);
	integer j_c;
	always @(posedge clk or negedge rst_n_b[3]) begin
		if (!rst_n_b[3]) begin
			r2_tv[14:0]    <= 15'd0;
		end else if (en_b[20]) begin
			r2_tv[14:0]    <= tv_s1[14:0];
		end
	end
	always @(posedge clk or negedge rst_n_b[4]) begin
		if (!rst_n_b[4]) begin
			r2_tv[29:15]   <= 15'd0;
		end else if (en_b[21]) begin
			r2_tv[29:15]   <= tv_s1[29:15];
		end
	end
	always @(posedge clk or negedge rst_n_b[5]) begin
		if (!rst_n_b[5]) begin
			r2_tv_lo16_nz  <= 1'b0;
			r2_sign        <= 1'b0;
			r2_nan         <= 1'b0;
			r2_k_ge25      <= 1'b0;
			r2_exp         <= 8'd0;
		end else if (en_b[22]) begin
			r2_tv_lo16_nz  <= tv_lo16_nz_w;
			r2_sign        <= s_sign_lo;
			r2_nan         <= s_nan;
			r2_k_ge25      <= s_k_ge25;
			r2_exp         <= s_exp;
		end
	end
	always @(posedge clk or negedge rst_n_b[6]) begin
		if (!rst_n_b[6]) begin
			r2_zero_nan_r  <= 5'd0;
			r2_wrap_zero_r <= 5'd0;
			r2_exp_ge131_r <= 5'd0;
		end else if (en_b[23]) begin
			r2_zero_nan_r  <= {5{s_zero_nan}};
			r2_wrap_zero_r <= {5{s_wrap_zero}};
			r2_exp_ge131_r <= {5{s_exp_ge131}};
		end
	end
	always @(posedge clk or negedge rst_n_b[7]) begin
		if (!rst_n_b[7]) begin
			r2_sign_r      <= 5'd0;
			for (j_c = 0; j_c < 5; j_c = j_c + 1)
				r2_mode_r[j_c] <= 2'd0;
		end else if (en_b[24]) begin
			r2_sign_r      <= {5{s_sign_lo}};
			for (j_c = 0; j_c < 5; j_c = j_c + 1)
				r2_mode_r[j_c] <= s_mode;
		end
	end

	wire [29:0] tv       = (LAT >= 2) ? r2_tv     : tv_s1;
	wire        f_sign   = (LAT >= 2) ? r2_sign   : s_sign_lo;
	wire        f_nan    = (LAT >= 2) ? r2_nan    : s_nan;
	wire        f_k_ge25 = (LAT >= 2) ? r2_k_ge25 : s_k_ge25;
	wire [7:0]  f_exp    = (LAT >= 2) ? r2_exp    : s_exp;

	wire [24:0] t = tv[24:0];
	wire signed [29:0] tvs = tv;
	wire tv_lo24_nz = (LAT >= 2) ? (r2_tv_lo16_nz || (tvs[23:16] != 8'd0)) : (tvs[23:0] != 24'd0);
	wire tv_lt_min = tvs[29] && !tvs[28];
	wire tv_gt_max = !tvs[29] && (tvs[28] && tvs[27:24] != 4'd0 && (tvs[27:24] != 4'd1 || tv_lo24_nz));
	wire [4:0] zn_v = (LAT >= 2) ? r2_zero_nan_r  : {5{(f_exp == 8'd0 || f_nan)}};
	wire [4:0] wz_v = (LAT >= 2) ? r2_wrap_zero_r : {5{(f_exp == 8'hFF || f_k_ge25)}};
	wire [4:0] e1_v = (LAT >= 2) ? r2_exp_ge131_r : {5{(f_exp[7] && (f_exp[6:2] != 5'd0 || f_exp[1:0] == 2'b11))}};
	wire [4:0] sg_v = (LAT >= 2) ? r2_sign_r      : {5{f_sign}};
	wire [29:0] c_min = -30'sd268435456;
	wire [29:0] c_max =  30'sd285212672;
	wire [1:0] fm0 = (LAT >= 2) ? r2_mode_r[0] : s_mode;
	wire [1:0] fm1 = (LAT >= 2) ? r2_mode_r[1] : s_mode;
	wire [1:0] fm2 = (LAT >= 2) ? r2_mode_r[2] : s_mode;
	wire [1:0] fm3 = (LAT >= 2) ? r2_mode_r[3] : s_mode;
	wire [1:0] fm4 = (LAT >= 2) ? r2_mode_r[4] : s_mode;
	wire [29:0] c_wrap = {5'd0, fm4[0] ? t[24] : 1'b0, t[23:0]};

	(* keep = "true", dont_touch = "true" *) wire [4:0] c_clamp_min = {
		e1_v[4] ? sg_v[4] : tv_lt_min, e1_v[3] ? sg_v[3] : tv_lt_min,
		e1_v[2] ? sg_v[2] : tv_lt_min, e1_v[1] ? sg_v[1] : tv_lt_min,
		e1_v[0] ? sg_v[0] : tv_lt_min
	};
	(* keep = "true", dont_touch = "true" *) wire [4:0] c_clamp_max = {
		e1_v[4] ? !sg_v[4] : tv_gt_max, e1_v[3] ? !sg_v[3] : tv_gt_max,
		e1_v[2] ? !sg_v[2] : tv_gt_max, e1_v[1] ? !sg_v[1] : tv_gt_max,
		e1_v[0] ? !sg_v[0] : tv_gt_max
	};
	(* keep = "true", dont_touch = "true" *) wire [3:0] c_clamp_any = {
		c_clamp_min[3] || c_clamp_max[3],
		c_clamp_min[2] || c_clamp_max[2],
		c_clamp_min[1] || c_clamp_max[1],
		c_clamp_min[0] || c_clamp_max[0]
	};
	assign c[5:0]   = zn_v[0] ? 6'd0 : fm0[1] ? (c_clamp_any[0] ? 6'd0 : tvs[5:0])   : wz_v[0] ? 6'd0 : c_wrap[5:0];
	assign c[11:6]  = zn_v[1] ? 6'd0 : fm1[1] ? (c_clamp_any[1] ? 6'd0 : tvs[11:6])  : wz_v[1] ? 6'd0 : c_wrap[11:6];
	assign c[17:12] = zn_v[2] ? 6'd0 : fm2[1] ? (c_clamp_any[2] ? 6'd0 : tvs[17:12]) : wz_v[2] ? 6'd0 : c_wrap[17:12];
	assign c[23:18] = zn_v[3] ? 6'd0 : fm3[1] ? (c_clamp_any[3] ? 6'd0 : tvs[23:18]) : wz_v[3] ? 6'd0 : c_wrap[23:18];
	assign c[29:24] = zn_v[4] ? 6'd0 : fm4[1] ? (c_clamp_min[4] ? c_min[29:24] : c_clamp_max[4] ? c_max[29:24] : tvs[29:24]) : wz_v[4] ? 6'd0 : c_wrap[29:24];
	wire unused_coord_s = &{1'b0, fm0[0], fm1[0], fm2[0], fm3[0], c_min[23:0], c_max[23:0]};
	/* c[29:0] already assigned above */

	wire unused_lat0 = (LAT == 0) ? &{1'b0, clk, rst_n, en, f_s_l0[31:23], f_s_l1[31:23], f_s_r0[31:23], f_s_r1[31:23]} :
	                                &{1'b0, f_s_l0[31:23], f_s_l1[31:23], f_s_r0[31:23], f_s_r1[31:23]};
	wire unused_ok = &{1'b0, carry_unused_0, carry_unused_1, unused_lat0, unused_coord_s, k_a[9:5], k_b0[9:5], k_b1[9:5], nk_a[9:5], nk_b[9:5], unused_qs_l, unused_f_sr1_lo, qs_r_lo[28:12], qs_r_hi[28:24], qs_r_hi[11:0]};
endmodule

`default_nettype wire
