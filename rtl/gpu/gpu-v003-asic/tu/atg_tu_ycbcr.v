/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_ycbcr: Pipelined Y'CbCr -> RGB color space conversion
 * (GHCI 1.1 CAP_SAMPLER_YCBCR, BT.709 / BT.601 / BT.2020, ITU_FULL / ITU_NARROW).
 *
 * ASIC 5nm 1.5 GHz implementation (fixed 16-cycle latency, s0..s15 -> o_rgba):
 *   Stage 0:     Input capture (0 feedthrough, low PI fanout)
 *   Stage 1:     FP32 -> Q1.12 via 4-bit exponent LUT + am_shift (DIR=1)
 *   Stage 2:     Range offset subtract via 3x 16-bit am_sub
 *   Stage 3-5:   ITU narrow range scaling (*4769, *4663) via 5-row CSA + split 28b add (0 muls!)
 *   Stage 6:     Range select + matrix coefficient decode (replicated <= 8b sub-mul inputs)
 *   Stages 7-9:  Matrix products via 4-way split <= 8x8 am_mul (LAT=3, PW<=16, depth<=9, FO<=11)
 *   Stage 10:    23-bit 4:2 CSA partial-product reduction (constant sign-ext bias -> FO <= 10!)
 *   Stage 11:    23-bit am_add final matrix products [29:12]
 *   Stage 12:    R add, G sub1, B add via 18-bit am_add / am_sub
 *   Stage 13:    G sub2 via 18-bit am_sub
 *   Stage 14:    Balanced-tree 1-hot priority + zero/one flags (replicated oh_m/oh_e FFs)
 *   Stage 15:    12-way OR-mux Q1.12 -> FP32 + replicated do_conv mux -> o_rgba
 *
 * Zero bare arithmetic, <= 12 cmos3 depth, fanout <= 16, zero feedthrough.
 *
 * i_model: 0=RGB_IDENTITY, 1=YCBCR_IDENTITY, 2=BT709, 3=BT601, 4=BT2020.
 * i_range: 0=ITU_FULL, 1=ITU_NARROW.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_ycbcr (
	input  wire         clk,
	input  wire         i_en,
	input  wire [2:0]   i_model,
	input  wire         i_range,
	input  wire [127:0] i_rgba,     /* {A, Cb, Y, Cr} FP32 */
	(* extract_reset = "no" *) output reg [127:0] o_rgba /* {A, B, G, R} FP32 (16-cycle latency) */
);
	/* 4-bit exponent low nibble -> right shift amount (126 - e) for e in 115..126 */
	function [3:0] exp_sh_m1;
		input [3:0] elo;
		begin
			case (elo)
			4'd14:   exp_sh_m1 = 4'd0;
			4'd13:   exp_sh_m1 = 4'd1;
			4'd12:   exp_sh_m1 = 4'd2;
			4'd11:   exp_sh_m1 = 4'd3;
			4'd10:   exp_sh_m1 = 4'd4;
			4'd9:    exp_sh_m1 = 4'd5;
			4'd8:    exp_sh_m1 = 4'd6;
			4'd7:    exp_sh_m1 = 4'd7;
			4'd6:    exp_sh_m1 = 4'd8;
			4'd5:    exp_sh_m1 = 4'd9;
			4'd4:    exp_sh_m1 = 4'd10;
			default: exp_sh_m1 = 4'd11;
			endcase
		end
	endfunction

	/* Balanced-tree 1-hot MSB priority encoder for 12-bit Q1.12 (FO <= 6, depth <= 5) */
	function [11:0] q12_onehot;
		input [11:0] v;
		reg hi_nz, mid_nz, top8_nz;
		begin
			hi_nz   = |v[11:8];
			mid_nz  = |v[7:4];
			top8_nz = hi_nz || mid_nz;
			q12_onehot[11] = v[11];
			q12_onehot[10] = !v[11] && v[10];
			q12_onehot[9]  = !(v[11] || v[10]) && v[9];
			q12_onehot[8]  = !(v[11] || v[10] || v[9]) && v[8];
			q12_onehot[7]  = !hi_nz && v[7];
			q12_onehot[6]  = !hi_nz && !v[7] && v[6];
			q12_onehot[5]  = !hi_nz && !(v[7] || v[6]) && v[5];
			q12_onehot[4]  = !hi_nz && !(v[7] || v[6] || v[5]) && v[4];
			q12_onehot[3]  = !top8_nz && v[3];
			q12_onehot[2]  = !top8_nz && !v[3] && v[2];
			q12_onehot[1]  = !top8_nz && !(v[3] || v[2]) && v[1];
			q12_onehot[0]  = !top8_nz && !(v[3] || v[2] || v[1]) && v[0];
		end
	endfunction

	/* 12-way OR-mux Q1.12 -> FP32 from pre-registered 1-hot vectors (depth <= 8, FO <= 11) */
	function [31:0] oh12_to_fp32;
		input [10:0] v_lo;
		input [11:1] oh_m;
		input [11:0] oh_e;
		input        is_zero;
		input        is_one;
		input        mask_mant;
		reg [10:0] sh;
		reg [7:0]  exp_v;
		reg [7:0]  exp_out;
		reg [10:0] mant_out;
		begin
			sh = ({11{oh_m[11]}} & v_lo[10:0]) |
			     ({11{oh_m[10]}} & {v_lo[9:0], 1'd0}) |
			     ({11{oh_m[9]}}  & {v_lo[8:0], 2'd0}) |
			     ({11{oh_m[8]}}  & {v_lo[7:0], 3'd0}) |
			     ({11{oh_m[7]}}  & {v_lo[6:0], 4'd0}) |
			     ({11{oh_m[6]}}  & {v_lo[5:0], 5'd0}) |
			     ({11{oh_m[5]}}  & {v_lo[4:0], 6'd0}) |
			     ({11{oh_m[4]}}  & {v_lo[3:0], 7'd0}) |
			     ({11{oh_m[3]}}  & {v_lo[2:0], 8'd0}) |
			     ({11{oh_m[2]}}  & {v_lo[1:0], 9'd0}) |
			     ({11{oh_m[1]}}  & {v_lo[0],  10'd0});

			exp_v = ({8{oh_e[11]}} & 8'd126) |
			        ({8{oh_e[10]}} & 8'd125) |
			        ({8{oh_e[9]}}  & 8'd124) |
			        ({8{oh_e[8]}}  & 8'd123) |
			        ({8{oh_e[7]}}  & 8'd122) |
			        ({8{oh_e[6]}}  & 8'd121) |
			        ({8{oh_e[5]}}  & 8'd120) |
			        ({8{oh_e[4]}}  & 8'd119) |
			        ({8{oh_e[3]}}  & 8'd118) |
			        ({8{oh_e[2]}}  & 8'd117) |
			        ({8{oh_e[1]}}  & 8'd116) |
			        ({8{oh_e[0]}}  & 8'd115);

			exp_out  = is_zero ? 8'h00 : is_one ? 8'h7F : exp_v;
			mant_out = mask_mant ? 11'd0 : sh;
			oh12_to_fp32 = {1'b0, exp_out, mant_out, 12'd0};
		end
	endfunction

	/* --------------------------------------------------------------------- */
	/* Stage 0: Input capture + exponent decode + coarse shift (depth <= 7)  */
	/* --------------------------------------------------------------------- */
	wire [11:0] in_sh_coarse [0:2];
	wire [1:0]  in_sh_lo     [0:2];
	wire [2:0]  in_mask_q, in_ge_one;
	genvar gi;
	generate
	for (gi = 0; gi < 3; gi = gi + 1) begin : g_fp2q_s0
		wire [31:0] f        = i_rgba[gi*32 +: 32];
		wire [7:0]  e        = f[30:23];
		wire        e_lt_115 = !e[7] && ((e[6:4] != 3'b111) || ((e[3:2] == 2'b00) && (e[1:0] != 2'b11)));
		wire        e_ge_127 = e[7] || (&e[6:0]);
		wire        neg_sm   = f[31] || e_lt_115;
		wire        ge_one   = !f[31] && e_ge_127;
		wire [3:0]  sh_amt   = exp_sh_m1(e[3:0]);
		wire [11:0] m12      = {1'b1, f[22:12]};
		/* Coarse shift by 0, 4, or 8 bits (depth <= 3, FO on sh_amt[3:2] <= 12) */
		assign in_sh_coarse[gi] = sh_amt[3] ? {8'd0, m12[11:8]} :
		                          sh_amt[2] ? {4'd0, m12[11:4]} : m12;
		assign in_sh_lo[gi]     = sh_amt[1:0];
		assign in_mask_q[gi]    = neg_sm || ge_one;
		assign in_ge_one[gi]    = !neg_sm && ge_one;
		wire unused_f_lo = &{1'b0, f[11:0]};
	end
	endgenerate

	(* extract_reset = "no" *) reg         s0_do_conv;
	(* extract_reset = "no" *) reg [2:0]   s0_model;
	(* extract_reset = "no" *) reg         s0_range;
	(* extract_reset = "no" *) reg [127:0] s0_rgba;
	(* extract_reset = "no" *) reg [11:0]  s0_sh_c [0:2];
	(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [1:0] s0_sh_lo_a [0:2], s0_sh_lo_b [0:2], s0_sh_lo_c [0:2];
	(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [1:0] s0_mask_q [0:2];
	(* extract_reset = "no" *) reg [2:0]   s0_ge_one;
	integer g0;
	always @(posedge clk) begin
		s0_do_conv <= i_en && ((i_model == 3'd2) || (i_model == 3'd3) || (i_model == 3'd4));
		s0_model   <= i_model;
		s0_range   <= i_range;
		s0_rgba    <= i_rgba;
		for (g0 = 0; g0 < 3; g0 = g0 + 1) begin
			s0_sh_c[g0]    <= in_sh_coarse[g0];
			s0_sh_lo_a[g0] <= in_sh_lo[g0];
			s0_sh_lo_b[g0] <= in_sh_lo[g0];
			s0_sh_lo_c[g0] <= in_sh_lo[g0];
			s0_mask_q[g0]  <= {2{in_mask_q[g0]}};
		end
		s0_ge_one  <= in_ge_one;
	end

	/* --------------------------------------------------------------------- */
	/* Stage 1: Fine 2-bit right shift (0..3) + clamp mask (depth <= 6)      */
	/* --------------------------------------------------------------------- */
	wire [12:0] s0_q12 [0:2];
	genvar gc;
	generate
	for (gc = 0; gc < 3; gc = gc + 1) begin : g_fp2q
		wire [11:0] mc = s0_sh_c[gc];
		wire [11:0] sh0 = mc;
		wire [11:0] sh1 = {1'd0, mc[11:1]};
		wire [11:0] sh2 = {2'd0, mc[11:2]};
		wire [11:0] sh3 = {3'd0, mc[11:3]};
		wire [11:0] sh_q;
		wire [1:0]  la = s0_sh_lo_a[gc];
		wire [1:0]  lb = s0_sh_lo_b[gc];
		wire [1:0]  lc = s0_sh_lo_c[gc];
		assign sh_q[3:0]  = la[1] ? (la[0] ? sh3[3:0]  : sh2[3:0])  : (la[0] ? sh1[3:0]  : sh0[3:0]);
		assign sh_q[7:4]  = lb[1] ? (lb[0] ? sh3[7:4]  : sh2[7:4])  : (lb[0] ? sh1[7:4]  : sh0[7:4]);
		assign sh_q[11:8] = lc[1] ? (lc[0] ? sh3[11:8] : sh2[11:8]) : (lc[0] ? sh1[11:8] : sh0[11:8]);
		assign s0_q12[gc] = {
			s0_ge_one[gc],
			s0_mask_q[gc][1] ? 6'd0 : sh_q[11:6],
			s0_mask_q[gc][0] ? 6'd0 : sh_q[5:0]
		};
	end
	endgenerate

	(* extract_reset = "no" *) reg [12:0] s1_cr_q, s1_y_q, s1_cb_q;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [3:0] s1_range_y;
	always @(posedge clk) begin
		s1_cr_q    <= s0_q12[0];
		s1_y_q     <= s0_q12[1];
		s1_cb_q    <= s0_q12[2];
		s1_range_y <= {4{s0_range}};
	end

	/* --------------------------------------------------------------------- */
	/* Stage 2: Range offset subtract (3x 16-bit am_sub, pre-gated b -> d<=10)*/
	/* --------------------------------------------------------------------- */
	wire [15:0] y_sub_w, cb_sub_w, cr_sub_w;
	wire [2:0]  sub_bo_u;
	wire [15:0] y_off_b = {7'd0, s1_range_y[0], 7'd0, s1_range_y[0]}; /* 257 if narrow else 0 */
	am_sub #(.W(16)) u_sub_y  (.a({3'd0, s1_y_q}),  .b(y_off_b),  .bi(1'b0), .d(y_sub_w),  .bo(sub_bo_u[0]));
	am_sub #(.W(16)) u_sub_cb (.a({3'd0, s1_cb_q}), .b(16'd2056), .bi(1'b0), .d(cb_sub_w), .bo(sub_bo_u[1]));
	am_sub #(.W(16)) u_sub_cr (.a({3'd0, s1_cr_q}), .b(16'd2056), .bi(1'b0), .d(cr_sub_w), .bo(sub_bo_u[2]));

	/* Replicated Stage 2 FFs for 5-row constant CSA (FO <= 8 on every bit, incl. sign!) */
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [15:0] s2_y_a, s2_y_b, s2_cb_a, s2_cb_b, s2_cr_a, s2_cr_b;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [9:0]  s2_y_sg, s2_cb_sg, s2_cr_sg;
	always @(posedge clk) begin
		s2_y_a   <= y_sub_w;   s2_y_b   <= y_sub_w;   s2_y_sg  <= {10{y_sub_w[15]}};
		s2_cb_a  <= cb_sub_w;  s2_cb_b  <= cb_sub_w;  s2_cb_sg <= {10{cb_sub_w[15]}};
		s2_cr_a  <= cr_sub_w;  s2_cr_b  <= cr_sub_w;  s2_cr_sg <= {10{cr_sub_w[15]}};
	end

	/* --------------------------------------------------------------------- */
	/* Stages 3-5: Constant narrow-range scaling (0 multipliers!)            */
	/*   *4769 = (x<<12)+(x<<9)+(x<<7)+(x<<5)+x                              */
	/*   *4663 = (x<<12)+(x<<9)+((x<<6)|8)+((~x<<3)|1)+(~x)                  */
	/* --------------------------------------------------------------------- */
	wire [15:0] s5_sc_out [0:2];
	wire [2:0]  sc_co_u;
	generate
	for (gc = 0; gc < 3; gc = gc + 1) begin : g_const_sc
		wire [15:0] xa = (gc == 0) ? s2_y_a  : (gc == 1) ? s2_cb_a  : s2_cr_a;
		wire [15:0] xb = (gc == 0) ? s2_y_b  : (gc == 1) ? s2_cb_b  : s2_cr_b;
		wire [9:0]  sg = (gc == 0) ? s2_y_sg : (gc == 1) ? s2_cb_sg : s2_cr_sg;

		wire [27:0] r0, r1, r2, r3, r4;
		if (gc == 0) begin : g_k4769
			assign r0 = {xa, 12'd0};
			assign r1 = {{3{sg[0]}}, xa, 9'd0};
			assign r2 = {{2{sg[1]}}, {3{sg[2]}}, xb, 7'd0};
			assign r3 = {{3{sg[3]}}, {4{sg[4]}}, xb, 5'd0};
			assign r4 = {{4{sg[5]}}, {4{sg[6]}}, {4{sg[7]}}, xb};
			wire unused_sg_hi = &{1'b0, sg[9:8]};
		end else begin : g_k4663
			assign r0 = {xa, 12'd0};
			assign r1 = {{3{sg[0]}}, xa, 9'd0};
			assign r2 = {{3{sg[1]}}, {3{sg[2]}}, xa, 6'b001000};
			assign r3 = {{3{~sg[3]}}, {3{~sg[4]}}, {3{~sg[5]}}, ~xb, 3'b001};
			assign r4 = {{4{~sg[6]}}, {4{~sg[7]}}, {2{~sg[8]}}, {2{~sg[9]}}, ~xb};
		end

		/* Stage 3: Pure 4:2 compressor on (r0, r1, r2, r3) + pass r4 (depth <= 8) */
		wire [27:0] ta   = r0 ^ r1;
		wire [27:0] ua   = r2 ^ r3;
		wire [27:0] coa  = (r0 & r1) | (ta & r2);
		wire [27:0] cina = {coa[26:0], 1'b0};
		wire [27:0] spa  = ta ^ ua;
		wire [27:0] ca_v = (spa & cina) | (~spa & r3);

		(* extract_reset = "no" *) reg [27:0] r3_s4, r3_c4, r3_r4;
		always @(posedge clk) begin
			r3_s4 <= spa ^ cina;
			r3_c4 <= {ca_v[26:0], 1'b0};
			r3_r4 <= r4;
		end

		/* Stage 4: Pure 3:2 CSA on (r3_s4, r3_c4, r3_r4) (depth <= 5) */
		wire [27:0] cs_s = r3_s4 ^ r3_c4 ^ r3_r4;
		wire [27:0] cs_c_raw = (r3_s4 & r3_c4) | (r3_s4 & r3_r4) | (r3_c4 & r3_r4);

		(* extract_reset = "no" *) reg [27:0] r4_s, r4_c;
		always @(posedge clk) begin
			r4_s <= cs_s;
			r4_c <= {cs_c_raw[26:0], 1'b0};
		end

		/* Stage 5: Carry-select 27-bit add (W=16 lo + W=11 hi0/hi1, constant ci -> depth <= 11) */
		wire [15:0] sc_lo_s;
		wire        sc_lo_co;
		wire [10:0] sc_h0_s, sc_h1_s;
		wire        sc_h0_co, sc_h1_co;
		am_add #(.W(16)) u_sc_lo (.a(r4_s[16:1]),  .b(r4_c[16:1]),  .ci(1'b0), .s(sc_lo_s), .co(sc_lo_co));
		am_add #(.W(11)) u_sc_h0 (.a(r4_s[27:17]), .b(r4_c[27:17]), .ci(1'b0), .s(sc_h0_s), .co(sc_h0_co));
		am_add #(.W(11)) u_sc_h1 (.a(r4_s[27:17]), .b(r4_c[27:17]), .ci(1'b1), .s(sc_h1_s), .co(sc_h1_co));

		(* extract_reset = "no" *) reg [4:0]  r5_lo_top;
		(* extract_reset = "no" *) reg [10:0] r5_h0, r5_h1;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [2:0] r5_co;
		always @(posedge clk) begin
			r5_lo_top <= sc_lo_s[15:11];
			r5_h0     <= sc_h0_s;
			r5_h1     <= sc_h1_s;
			r5_co     <= {3{sc_lo_co}};
		end
		/* Stage 6 carry-select mux (depth = 2, before 2:1 range mux -> total depth = 4!) */
		assign s5_sc_out[gc] = {
			r5_co[2] ? r5_h1[10:8] : r5_h0[10:8],
			r5_co[1] ? r5_h1[7:4]  : r5_h0[7:4],
			r5_co[0] ? r5_h1[3:0]  : r5_h0[3:0],
			r5_lo_top
		};
		assign sc_co_u[gc]   = &{1'b0, coa[27], ca_v[27], cs_c_raw[27], r4_s[0], r4_c[0], sc_lo_s[10:0], sc_h0_co, sc_h1_co};
	end
	endgenerate

	/* Parallel bypass delay for s2_*_sub (3 cycles -> s5) */
	(* extract_reset = "no" *) reg [15:0] s3_y_sub, s4_y_sub, s5_y_sub;
	(* extract_reset = "no" *) reg [15:0] s3_cb_sub, s4_cb_sub, s5_cb_sub;
	(* extract_reset = "no" *) reg [15:0] s3_cr_sub, s4_cr_sub, s5_cr_sub;
	always @(posedge clk) begin
		s3_y_sub  <= s2_y_a;  s4_y_sub  <= s3_y_sub;  s5_y_sub  <= s4_y_sub;
		s3_cb_sub <= s2_cb_a; s4_cb_sub <= s3_cb_sub; s5_cb_sub <= s4_cb_sub;
		s3_cr_sub <= s2_cr_a; s4_cr_sub <= s3_cr_sub; s5_cr_sub <= s4_cr_sub;
	end

	/* Control & passthrough RGBA delay pipe (s1..s14) */
	(* extract_reset = "no" *) reg [5:1]   p_range;
	(* extract_reset = "no" *) reg [2:0]   p_model [1:4];
	(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [2:0] s5_model_0, s5_model_1, s5_model_2, s5_model_3;
	(* extract_reset = "no" *) reg [12:1]  p_do_conv;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [1:0] p_do_conv13;
	(* extract_reset = "no" *) reg [127:0] p_rgba [1:14];
	(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [11:0] s5_range_r;
	integer k;
	always @(posedge clk) begin
		p_range[1]   <= s0_range;
		p_model[1]   <= s0_model;
		p_do_conv[1] <= s0_do_conv;
		p_rgba[1]    <= s0_rgba;
		for (k = 2; k <= 5; k = k + 1)
			p_range[k] <= p_range[k-1];
		for (k = 2; k <= 4; k = k + 1)
			p_model[k] <= p_model[k-1];
		s5_model_0 <= p_model[4];
		s5_model_1 <= p_model[4];
		s5_model_2 <= p_model[4];
		s5_model_3 <= p_model[4];
		s5_range_r <= {12{p_range[4]}};
		for (k = 2; k <= 12; k = k + 1)
			p_do_conv[k] <= p_do_conv[k-1];
		p_do_conv13 <= {2{p_do_conv[12]}};
		for (k = 2; k <= 14; k = k + 1)
			p_rgba[k] <= p_rgba[k-1];
	end

	/* --------------------------------------------------------------------- */
	/* Stage 6: Range select + ITU matrix coeff decode (replicated <= 8b FFs)*/
	/* --------------------------------------------------------------------- */
	/* All matrix coefficients are non-negative 13-bit unsigned (0..7706) */
	reg [12:0] k_rr_c, k_gb_c, k_gr_c, k_bb_c;
	always @(*) begin
		case (s5_model_0)
		3'd2:    k_rr_c = 13'd6450;
		3'd3:    k_rr_c = 13'd5743;
		3'd4:    k_rr_c = 13'd6040;
		default: k_rr_c = 13'd0;
		endcase
		case (s5_model_1)
		3'd2:    k_gb_c = 13'd767;
		3'd3:    k_gb_c = 13'd1410;
		3'd4:    k_gb_c = 13'd674;
		default: k_gb_c = 13'd0;
		endcase
		case (s5_model_2)
		3'd2:    k_gr_c = 13'd1917;
		3'd3:    k_gr_c = 13'd2925;
		3'd4:    k_gr_c = 13'd2340;
		default: k_gr_c = 13'd0;
		endcase
		case (s5_model_3)
		3'd2:    k_bb_c = 13'd7601;
		3'd3:    k_bb_c = 13'd7258;
		3'd4:    k_bb_c = 13'd7706;
		default: k_bb_c = 13'd0;
		endcase
	end

	wire [15:0] s5_y_n_w = {
		s5_range_r[3]  ? s5_sc_out[0][15:12] : s5_y_sub[15:12],
		s5_range_r[2]  ? s5_sc_out[0][11:8]  : s5_y_sub[11:8],
		s5_range_r[1]  ? s5_sc_out[0][7:4]   : s5_y_sub[7:4],
		s5_range_r[0]  ? s5_sc_out[0][3:0]   : s5_y_sub[3:0]
	};
	wire [15:0] s5_cb_n_w = {
		s5_range_r[7]  ? s5_sc_out[1][15:12] : s5_cb_sub[15:12],
		s5_range_r[6]  ? s5_sc_out[1][11:8]  : s5_cb_sub[11:8],
		s5_range_r[5]  ? s5_sc_out[1][7:4]   : s5_cb_sub[7:4],
		s5_range_r[4]  ? s5_sc_out[1][3:0]   : s5_cb_sub[3:0]
	};
	wire [15:0] s5_cr_n_w = {
		s5_range_r[11] ? s5_sc_out[2][15:12] : s5_cr_sub[15:12],
		s5_range_r[10] ? s5_sc_out[2][11:8]  : s5_cr_sub[11:8],
		s5_range_r[9]  ? s5_sc_out[2][7:4]   : s5_cr_sub[7:4],
		s5_range_r[8]  ? s5_sc_out[2][3:0]   : s5_cr_sub[3:0]
	};

	(* extract_reset = "no" *) reg [15:0] s6_y_n;
	always @(posedge clk)
		s6_y_n <= s5_y_n_w;

	/* --------------------------------------------------------------------- */
	/* Stages 6-11: 4 exact 16s x 13u Baugh-Wooley CSA multipliers (0 am_mul)*/
	/*   Stage 6: capture replicated x_a/x_b (FO<=7) and k_lo/k_hi (FO=8)    */
	/*   Stage 7: 13 PPs + 14 -> 8 rows via 3x 4:2 compressors (depth <= 9)  */
	/*   Stage 8:  8 -> 4 rows via 2x 4:2 compressors (depth <= 7)           */
	/*   Stage 9:  4 -> 2 rows via 1x 4:2 compressor  (depth <= 7)           */
	/*   Stage 10: Carry-select 27-bit add (W=14 lo + W=13 hi0/hi1, d <= 11) */
	/*   Stage 11: Carry-select 2:1 mux -> signed [27:12] (depth = 2)        */
	/* --------------------------------------------------------------------- */
	wire [15:0] s11_p_mat [0:3];
	wire [3:0]  mat_co_u;
	generate
	for (gc = 0; gc < 4; gc = gc + 1) begin : g_mat_mul
		wire [15:0] x_in = (gc == 0 || gc == 2) ? s5_cr_n_w : s5_cb_n_w;
		wire [12:0] k_in = (gc == 0) ? k_rr_c : (gc == 1) ? k_gb_c :
		                   (gc == 2) ? k_gr_c : k_bb_c;

		/* Stage 6: Replicated operand FFs (max 8 loads per bit guaranteed!) */
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [15:0] r6_xa, r6_xb;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [12:0] r6_klo, r6_khi;
		always @(posedge clk) begin
			r6_xa  <= x_in;
			r6_xb  <= x_in;
			r6_klo <= k_in;
			r6_khi <= k_in;
		end

		/* Stage 7: 13x 16-bit Baugh-Wooley PPs + constant bias -> 14 -> 8 rows (depth <= 9) */
		wire [15:0] pp_w [0:12];
		genvar gr;
		for (gr = 0; gr < 7; gr = gr + 1) begin : g_pp_lo
			assign pp_w[gr][7:0]  = {8{r6_klo[gr]}} & r6_xa[7:0];
			assign pp_w[gr][14:8] = {7{r6_khi[gr]}} & r6_xa[14:8];
			assign pp_w[gr][15]   = ~(r6_khi[gr] & r6_xa[15]);
		end
		for (gr = 7; gr < 13; gr = gr + 1) begin : g_pp_hi
			assign pp_w[gr][7:0]  = {8{r6_klo[gr]}} & r6_xb[7:0];
			assign pp_w[gr][14:8] = {7{r6_khi[gr]}} & r6_xb[14:8];
			assign pp_w[gr][15]   = ~(r6_khi[gr] & r6_xb[15]);
		end

		wire [28:0] row14 [0:13];
		for (gr = 0; gr < 13; gr = gr + 1) begin : g_exp_pp
			if (gr == 0) begin : g_sh0
				assign row14[gr] = {13'd0, pp_w[gr]};
			end else begin : g_shn
				assign row14[gr] = {{(13 - gr){1'b0}}, pp_w[gr], {gr{1'b0}}};
			end
		end
		assign row14[13] = 29'h1000_8000;

		wire [28:0] l7_w [0:7];
		wire [2:0]  l7_co_u, l7_c_u;
		for (gr = 0; gr < 3; gr = gr + 1) begin : g_csa7
			wire [28:0] a0 = row14[gr*4 + 0];
			wire [28:0] a1 = row14[gr*4 + 1];
			wire [28:0] a2 = row14[gr*4 + 2];
			wire [28:0] a3 = row14[gr*4 + 3];
			wire [28:0] t  = a0 ^ a1;
			wire [28:0] u  = a2 ^ a3;
			wire [28:0] co = (a0 & a1) | (t & a2);
			wire [28:0] ci = {co[27:0], 1'b0};
			wire [28:0] sp = t ^ u;
			wire [28:0] cv = (sp & ci) | (~sp & a3);
			assign l7_w[gr*2 + 0] = sp ^ ci;
			assign l7_w[gr*2 + 1] = {cv[27:0], 1'b0};
			assign l7_co_u[gr]    = co[28];
			assign l7_c_u[gr]     = cv[28];
		end
		assign l7_w[6] = row14[12];
		assign l7_w[7] = row14[13];

		(* extract_reset = "no" *) reg [28:0] r7_row [0:7];
		integer pj;
		always @(posedge clk) begin
			for (pj = 0; pj < 8; pj = pj + 1)
				r7_row[pj] <= l7_w[pj];
		end

		/* Stage 8: 8 rows -> 4 rows via 2x 4:2 compressors (depth <= 7) */
		wire [28:0] l8_w [0:3];
		wire [1:0]  l8_co_u, l8_c_u;
		for (gr = 0; gr < 2; gr = gr + 1) begin : g_csa8
			wire [28:0] a0 = r7_row[gr*4 + 0];
			wire [28:0] a1 = r7_row[gr*4 + 1];
			wire [28:0] a2 = r7_row[gr*4 + 2];
			wire [28:0] a3 = r7_row[gr*4 + 3];
			wire [28:0] t  = a0 ^ a1;
			wire [28:0] u  = a2 ^ a3;
			wire [28:0] co = (a0 & a1) | (t & a2);
			wire [28:0] ci = {co[27:0], 1'b0};
			wire [28:0] sp = t ^ u;
			wire [28:0] cv = (sp & ci) | (~sp & a3);
			assign l8_w[gr*2 + 0] = sp ^ ci;
			assign l8_w[gr*2 + 1] = {cv[27:0], 1'b0};
			assign l8_co_u[gr]    = co[28];
			assign l8_c_u[gr]     = cv[28];
		end

		(* extract_reset = "no" *) reg [28:0] r8_row [0:3];
		always @(posedge clk) begin
			for (pj = 0; pj < 4; pj = pj + 1)
				r8_row[pj] <= l8_w[pj];
		end

		/* Stage 9: 4 rows -> 2 rows via 1x 4:2 compressor (depth <= 7) */
		wire [28:0] t9  = r8_row[0] ^ r8_row[1];
		wire [28:0] u9  = r8_row[2] ^ r8_row[3];
		wire [28:0] co9 = (r8_row[0] & r8_row[1]) | (t9 & r8_row[2]);
		wire [28:0] ci9 = {co9[27:0], 1'b0};
		wire [28:0] sp9 = t9 ^ u9;
		wire [28:0] c9  = (sp9 & ci9) | (~sp9 & r8_row[3]);

		(* extract_reset = "no" *) reg [28:0] r9_s, r9_c;
		always @(posedge clk) begin
			r9_s <= sp9 ^ ci9;
			r9_c <= {c9[27:0], 1'b0};
		end

		/* Stage 10: Carry-select 27-bit add on [27:1] (W=14 lo + W=13 hi0/hi1, constant ci -> depth <= 11) */
		wire [13:0] m_lo_s;
		wire        m_lo_co;
		wire [12:0] m_h0_s, m_h1_s;
		wire        m_h0_co, m_h1_co;
		am_add #(.W(14)) u_m_lo (.a(r9_s[14:1]),  .b(r9_c[14:1]),  .ci(1'b0), .s(m_lo_s), .co(m_lo_co));
		am_add #(.W(13)) u_m_h0 (.a(r9_s[27:15]), .b(r9_c[27:15]), .ci(1'b0), .s(m_h0_s), .co(m_h0_co));
		am_add #(.W(13)) u_m_h1 (.a(r9_s[27:15]), .b(r9_c[27:15]), .ci(1'b1), .s(m_h1_s), .co(m_h1_co));

		(* extract_reset = "no" *) reg [2:0]  r10_lo_top;
		(* extract_reset = "no" *) reg [12:0] r10_h0, r10_h1;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [3:0] r10_co;
		always @(posedge clk) begin
			r10_lo_top <= m_lo_s[13:11];
			r10_h0     <= m_h0_s;
			r10_h1     <= m_h1_s;
			r10_co     <= {4{m_lo_co}};
		end

		/* Stage 11: Carry-select 2:1 mux -> signed [27:12] (depth = 2!) */
		(* extract_reset = "no" *) reg [15:0] r11_p;
		always @(posedge clk) begin
			r11_p[2:0]   <= r10_lo_top;
			r11_p[5:3]   <= r10_co[0] ? r10_h1[2:0]  : r10_h0[2:0];
			r11_p[8:6]   <= r10_co[1] ? r10_h1[5:3]  : r10_h0[5:3];
			r11_p[11:9]  <= r10_co[2] ? r10_h1[8:6]  : r10_h0[8:6];
			r11_p[15:12] <= r10_co[3] ? r10_h1[12:9] : r10_h0[12:9];
		end

		assign s11_p_mat[gc] = r11_p;
		assign mat_co_u[gc]  = &{1'b0, l7_co_u, l7_c_u, l8_co_u, l8_c_u, co9[28], c9[28], r9_s[28], r9_c[28], r9_s[0], r9_c[0], m_lo_s[10:0], m_h0_co, m_h1_co};
	end
	endgenerate

	/* Align s6_y_n -> s11_y_n_r/g/b (5 cycles: s7..s11) */
	(* extract_reset = "no" *) reg [15:0] s7_y_n, s8_y_n, s9_y_n, s10_y_n;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [15:0] s11_y_n_r, s11_y_n_g, s11_y_n_b;
	always @(posedge clk) begin
		s7_y_n    <= s6_y_n;
		s8_y_n    <= s7_y_n;
		s9_y_n    <= s8_y_n;
		s10_y_n   <= s9_y_n;
		s11_y_n_r <= s10_y_n;
		s11_y_n_g <= s10_y_n;
		s11_y_n_b <= s10_y_n;
	end

	/* --------------------------------------------------------------------- */
	/* Stage 12: Matrix add/sub step 1 (16-bit am_add / am_sub, LG=4 -> d<=10)*/
	/* --------------------------------------------------------------------- */
	wire [15:0] r_fix_w, g_tmp_w, b_fix_w;
	wire [2:0]  m1_co_u;
	am_add #(.W(16)) u_add_r  (.a(s11_y_n_r), .b(s11_p_mat[0]), .ci(1'b0), .s(r_fix_w), .co(m1_co_u[0]));
	am_sub #(.W(16)) u_sub_g1 (.a(s11_y_n_g), .b(s11_p_mat[1]), .bi(1'b0), .d(g_tmp_w), .bo(m1_co_u[1]));
	am_add #(.W(16)) u_add_b  (.a(s11_y_n_b), .b(s11_p_mat[3]), .ci(1'b0), .s(b_fix_w), .co(m1_co_u[2]));

	(* extract_reset = "no" *) reg [15:0] s12_r_fix, s12_g_tmp, s12_p_gr, s12_b_fix;
	always @(posedge clk) begin
		s12_r_fix <= r_fix_w;
		s12_g_tmp <= g_tmp_w;
		s12_p_gr  <= s11_p_mat[2];
		s12_b_fix <= b_fix_w;
	end

	/* --------------------------------------------------------------------- */
	/* Stage 13: Matrix G sub step 2 (16-bit am_sub, LG=4 -> d<=10)          */
	/* --------------------------------------------------------------------- */
	wire [15:0] g_fix_w;
	wire        g2_bo_u;
	am_sub #(.W(16)) u_sub_g2 (.a(s12_g_tmp), .b(s12_p_gr), .bi(1'b0), .d(g_fix_w), .bo(g2_bo_u));

	(* extract_reset = "no" *) reg [15:0] s13_r_fix, s13_g_fix, s13_b_fix;
	always @(posedge clk) begin
		s13_r_fix <= s12_r_fix;
		s13_g_fix <= g_fix_w;
		s13_b_fix <= s12_b_fix;
	end

	/* --------------------------------------------------------------------- */
	/* Stage 14: Balanced-tree 1-hot priority + clamp flags (depth <= 5)     */
	/* --------------------------------------------------------------------- */
	wire [11:0] s13_r_oh = q12_onehot(s13_r_fix[11:0]);
	wire [11:0] s13_g_oh = q12_onehot(s13_g_fix[11:0]);
	wire [11:0] s13_b_oh = q12_onehot(s13_b_fix[11:0]);
	(* extract_reset = "no" *) reg [10:0] s14_r_vlo, s14_g_vlo, s14_b_vlo;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [11:1] s14_r_ohm, s14_g_ohm, s14_b_ohm;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [11:0] s14_r_ohe, s14_g_ohe, s14_b_ohe;
	(* extract_reset = "no" *) reg [2:0]  s14_is_zero, s14_is_one, s14_mask_mant;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [23:0] s14_do_conv;
	always @(posedge clk) begin
		s14_r_vlo <= s13_r_fix[10:0];
		s14_g_vlo <= s13_g_fix[10:0];
		s14_b_vlo <= s13_b_fix[10:0];
		s14_r_ohm <= s13_r_oh[11:1]; s14_r_ohe <= s13_r_oh;
		s14_g_ohm <= s13_g_oh[11:1]; s14_g_ohe <= s13_g_oh;
		s14_b_ohm <= s13_b_oh[11:1]; s14_b_ohe <= s13_b_oh;
		s14_is_zero[0]   <= s13_r_fix[15] || (!(|s13_r_fix[14:0]));
		s14_is_zero[1]   <= s13_g_fix[15] || (!(|s13_g_fix[14:0]));
		s14_is_zero[2]   <= s13_b_fix[15] || (!(|s13_b_fix[14:0]));
		s14_is_one[0]    <= !s13_r_fix[15] && (|s13_r_fix[14:12]);
		s14_is_one[1]    <= !s13_g_fix[15] && (|s13_g_fix[14:12]);
		s14_is_one[2]    <= !s13_b_fix[15] && (|s13_b_fix[14:12]);
		s14_mask_mant[0] <= s13_r_fix[15] || (|s13_r_fix[14:12]);
		s14_mask_mant[1] <= s13_g_fix[15] || (|s13_g_fix[14:12]);
		s14_mask_mant[2] <= s13_b_fix[15] || (|s13_b_fix[14:12]);
		s14_do_conv      <= {{12{p_do_conv13[1]}}, {12{p_do_conv13[0]}}};
	end

	/* --------------------------------------------------------------------- */
	/* Stage 15 (Output): 12-way OR-mux Q1.12 -> FP32 + replicated do_conv   */
	/* --------------------------------------------------------------------- */
	wire [31:0] s14_r_fp = oh12_to_fp32(s14_r_vlo, s14_r_ohm, s14_r_ohe, s14_is_zero[0], s14_is_one[0], s14_mask_mant[0]);
	wire [31:0] s14_g_fp = oh12_to_fp32(s14_g_vlo, s14_g_ohm, s14_g_ohe, s14_is_zero[1], s14_is_one[1], s14_mask_mant[1]);
	wire [31:0] s14_b_fp = oh12_to_fp32(s14_b_vlo, s14_b_ohm, s14_b_ohe, s14_is_zero[2], s14_is_one[2], s14_mask_mant[2]);
	wire [95:0] s14_rgb_fp = {s14_b_fp, s14_g_fp, s14_r_fp};

	integer bo;
	always @(posedge clk) begin
		o_rgba[127:96] <= p_rgba[14][127:96];
		for (bo = 0; bo < 24; bo = bo + 1)
			o_rgba[bo*4 +: 4] <= s14_do_conv[bo] ? s14_rgb_fp[bo*4 +: 4] : p_rgba[14][bo*4 +: 4];
	end

	wire unused_ycc_ok = &{1'b0, p_range[5], s1_range_y[3:1], sub_bo_u, sc_co_u, mat_co_u, m1_co_u, g2_bo_u};
endmodule

`default_nettype wire
