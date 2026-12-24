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
 * ASIC 5nm 1.5 GHz implementation:
 *   Fixed 13-cycle latency (s0..s12 -> o_rgba):
 *     Stage 0:     Input capture (0 feedthrough, low PI fanout)
 *     Stage 1:     FP32 -> Q1.12 via 4-bit exponent LUT + am_shift (DIR=1)
 *     Stage 2:     Range offset subtract via 3x 16-bit am_sub
 *     Stages 3-5:  ITU narrow range scaling via 3x signed 16x14 am_mul (LAT=3)
 *     Stage 6:     Range select + matrix coefficient decode
 *     Stages 7-9:  Matrix products via 4x signed 16x15 am_mul (LAT=3)
 *     Stage 10:    R add, G sub1, B add via 18-bit am_add / am_sub
 *     Stage 11:    G sub2 via 18-bit am_sub
 *     Stage 12:    Clamp + parallel 1-hot Q1.12 -> FP32 + do_conv mux -> o_rgba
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
	(* extract_reset = "no" *) output reg [127:0] o_rgba /* {A, B, G, R} FP32 */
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

	/* Parallel 1-hot signed Q4.12 -> clamped IEEE-754 FP32 [0.0, 1.0] (zero bare arith) */
	function [31:0] fix18_to_fp32;
		input [17:0] v;
		reg [11:0] oh;
		reg [10:0] sh;
		reg [7:0]  exp_v;
		reg        is_zero;
		reg        is_one;
		reg        mask_mant;
		reg [7:0]  exp_out;
		reg [10:0] mant_out;
		begin
			oh[11] = v[11];
			oh[10] = !v[11] && v[10];
			oh[9]  = !(|v[11:10]) && v[9];
			oh[8]  = !(|v[11:9])  && v[8];
			oh[7]  = !(|v[11:8])  && v[7];
			oh[6]  = !(|v[11:7])  && v[6];
			oh[5]  = !(|v[11:6])  && v[5];
			oh[4]  = !(|v[11:5])  && v[4];
			oh[3]  = !(|v[11:4])  && v[3];
			oh[2]  = !(|v[11:3])  && v[2];
			oh[1]  = !(|v[11:2])  && v[1];
			oh[0]  = !(|v[11:1])  && v[0];

			sh = ({11{oh[11]}} & v[10:0]) |
			     ({11{oh[10]}} & {v[9:0], 1'd0}) |
			     ({11{oh[9]}}  & {v[8:0], 2'd0}) |
			     ({11{oh[8]}}  & {v[7:0], 3'd0}) |
			     ({11{oh[7]}}  & {v[6:0], 4'd0}) |
			     ({11{oh[6]}}  & {v[5:0], 5'd0}) |
			     ({11{oh[5]}}  & {v[4:0], 6'd0}) |
			     ({11{oh[4]}}  & {v[3:0], 7'd0}) |
			     ({11{oh[3]}}  & {v[2:0], 8'd0}) |
			     ({11{oh[2]}}  & {v[1:0], 9'd0}) |
			     ({11{oh[1]}}  & {v[0],  10'd0});

			exp_v = ({8{oh[11]}} & 8'd126) |
			        ({8{oh[10]}} & 8'd125) |
			        ({8{oh[9]}}  & 8'd124) |
			        ({8{oh[8]}}  & 8'd123) |
			        ({8{oh[7]}}  & 8'd122) |
			        ({8{oh[6]}}  & 8'd121) |
			        ({8{oh[5]}}  & 8'd120) |
			        ({8{oh[4]}}  & 8'd119) |
			        ({8{oh[3]}}  & 8'd118) |
			        ({8{oh[2]}}  & 8'd117) |
			        ({8{oh[1]}}  & 8'd116) |
			        ({8{oh[0]}}  & 8'd115);

			is_zero   = v[17] || (!(|v[16:0]));
			is_one    = !v[17] && (|v[16:12]);
			mask_mant = v[17] || (|v[16:12]);

			exp_out  = is_zero ? 8'h00 : is_one ? 8'h7F : exp_v;
			mant_out = mask_mant ? 11'd0 : sh;
			fix18_to_fp32 = {1'b0, exp_out, mant_out, 12'd0};
		end
	endfunction

	/* --------------------------------------------------------------------- */
	/* Stage 0: Input capture (0 feedthrough)                                */
	/* --------------------------------------------------------------------- */
	(* extract_reset = "no" *) reg         s0_do_conv;
	(* extract_reset = "no" *) reg [2:0]   s0_model;
	(* extract_reset = "no" *) reg         s0_range;
	(* extract_reset = "no" *) reg [127:0] s0_rgba;
	always @(posedge clk) begin
		s0_do_conv <= i_en && ((i_model == 3'd2) || (i_model == 3'd3) || (i_model == 3'd4));
		s0_model   <= i_model;
		s0_range   <= i_range;
		s0_rgba    <= i_rgba;
	end

	/* --------------------------------------------------------------------- */
	/* Stage 1: FP32 -> Q1.12 via exponent decode + am_shift (DIR=1)         */
	/* --------------------------------------------------------------------- */
	wire [12:0] s0_q12 [0:2];
	genvar gc;
	generate
	for (gc = 0; gc < 3; gc = gc + 1) begin : g_fp2q
		wire [31:0] f   = s0_rgba[gc*32 +: 32];
		wire [7:0]  e   = f[30:23];
		wire        e_lt_115 = !e[7] && ((e[6:4] != 3'b111) || ((e[3:2] == 2'b00) && (e[1:0] != 2'b11)));
		wire        e_ge_127 = e[7] || (&e[6:0]);
		wire        neg_sm   = f[31] || e_lt_115;
		wire        ge_one   = !f[31] && e_ge_127;
		wire [3:0]  sh_amt   = exp_sh_m1(e[3:0]);
		wire [11:0] sh_q;
		am_shift #(.W(12), .SW(4), .DIR(1)) u_rsh (
			.a({1'b1, f[22:12]}), .amt(sh_amt), .left(1'b0), .arith(1'b0), .y(sh_q)
		);
		assign s0_q12[gc] = neg_sm ? 13'd0 : ge_one ? 13'd4096 : {1'b0, sh_q};
		wire unused_f_lo = &{1'b0, f[11:0]};
	end
	endgenerate

	(* extract_reset = "no" *) reg [12:0] s1_cr_q, s1_y_q, s1_cb_q;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [1:0] s1_range_y;
	always @(posedge clk) begin
		s1_cr_q    <= s0_q12[0];
		s1_y_q     <= s0_q12[1];
		s1_cb_q    <= s0_q12[2];
		s1_range_y <= {2{s0_range}};
	end

	/* --------------------------------------------------------------------- */
	/* Stage 2: Range offset subtract (3x 16-bit am_sub)                     */
	/* --------------------------------------------------------------------- */
	wire [15:0] y_sub_nar, cb_sub_w, cr_sub_w;
	wire [2:0]  sub_bo_u;
	am_sub #(.W(16)) u_sub_y  (.a({3'd0, s1_y_q}),  .b(16'd257),  .bi(1'b0), .d(y_sub_nar), .bo(sub_bo_u[0]));
	am_sub #(.W(16)) u_sub_cb (.a({3'd0, s1_cb_q}), .b(16'd2056), .bi(1'b0), .d(cb_sub_w),  .bo(sub_bo_u[1]));
	am_sub #(.W(16)) u_sub_cr (.a({3'd0, s1_cr_q}), .b(16'd2056), .bi(1'b0), .d(cr_sub_w),  .bo(sub_bo_u[2]));

	(* extract_reset = "no" *) reg [15:0] s2_y_sub, s2_cb_sub, s2_cr_sub;
	always @(posedge clk) begin
		s2_y_sub[7:0]  <= s1_range_y[0] ? y_sub_nar[7:0]  : s1_y_q[7:0];
		s2_y_sub[15:8] <= s1_range_y[1] ? y_sub_nar[15:8] : {3'd0, s1_y_q[12:8]};
		s2_cb_sub      <= cb_sub_w;
		s2_cr_sub      <= cr_sub_w;
	end

	/* --------------------------------------------------------------------- */
	/* Stages 3-5: Narrow-range scaling (3x signed 16x14 am_mul, LAT=3)      */
	/* --------------------------------------------------------------------- */
	wire [29:0] s5_y_sc_p, s5_cb_sc_p, s5_cr_sc_p;
	am_mul #(.AW(16), .BW(14), .SIGNED(1), .LAT(3)) u_mul_y_sc (
		.clk(clk), .en(1'b1), .a(s2_y_sub),  .b(14'd4769), .p(s5_y_sc_p)
	);
	am_mul #(.AW(16), .BW(14), .SIGNED(1), .LAT(3)) u_mul_cb_sc (
		.clk(clk), .en(1'b1), .a(s2_cb_sub), .b(14'd4663), .p(s5_cb_sc_p)
	);
	am_mul #(.AW(16), .BW(14), .SIGNED(1), .LAT(3)) u_mul_cr_sc (
		.clk(clk), .en(1'b1), .a(s2_cr_sub), .b(14'd4663), .p(s5_cr_sc_p)
	);

	/* Parallel bypass delay for s2_*_sub (3 cycles -> s5) */
	(* extract_reset = "no" *) reg [15:0] s3_y_sub, s4_y_sub, s5_y_sub;
	(* extract_reset = "no" *) reg [15:0] s3_cb_sub, s4_cb_sub, s5_cb_sub;
	(* extract_reset = "no" *) reg [15:0] s3_cr_sub, s4_cr_sub, s5_cr_sub;
	always @(posedge clk) begin
		s3_y_sub  <= s2_y_sub;  s4_y_sub  <= s3_y_sub;  s5_y_sub  <= s4_y_sub;
		s3_cb_sub <= s2_cb_sub; s4_cb_sub <= s3_cb_sub; s5_cb_sub <= s4_cb_sub;
		s3_cr_sub <= s2_cr_sub; s4_cr_sub <= s3_cr_sub; s5_cr_sub <= s4_cr_sub;
	end

	/* Control & passthrough RGBA delay pipe (s1..s11) */
	(* extract_reset = "no" *) reg [1:5]   p_range;
	(* extract_reset = "no" *) reg [2:0]   p_model [1:5];
	(* extract_reset = "no" *) reg [1:10]  p_do_conv;
	(* extract_reset = "no" *) reg [127:0] p_rgba [1:11];
	(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [5:0] s5_range_r;
	integer k;
	always @(posedge clk) begin
		p_range[1]   <= s0_range;
		p_model[1]   <= s0_model;
		p_do_conv[1] <= s0_do_conv;
		p_rgba[1]    <= s0_rgba;
		for (k = 2; k <= 5; k = k + 1) begin
			p_range[k] <= p_range[k-1];
			p_model[k] <= p_model[k-1];
		end
		s5_range_r <= {6{p_range[4]}};
		for (k = 2; k <= 10; k = k + 1)
			p_do_conv[k] <= p_do_conv[k-1];
		for (k = 2; k <= 11; k = k + 1)
			p_rgba[k] <= p_rgba[k-1];
	end

	/* --------------------------------------------------------------------- */
	/* Stage 6: Range select + ITU matrix coefficient decode                 */
	/* --------------------------------------------------------------------- */
	reg [14:0] k_rr_c, k_gb_c, k_gr_c, k_bb_c;
	always @(*) begin
		case (p_model[5])
		3'd2: begin /* BT.709 */
			k_rr_c = 15'd6450; k_gb_c = 15'd767;  k_gr_c = 15'd1917; k_bb_c = 15'd7601;
		end
		3'd3: begin /* BT.601 */
			k_rr_c = 15'd5743; k_gb_c = 15'd1410; k_gr_c = 15'd2925; k_bb_c = 15'd7258;
		end
		3'd4: begin /* BT.2020 */
			k_rr_c = 15'd6040; k_gb_c = 15'd674;  k_gr_c = 15'd2340; k_bb_c = 15'd7706;
		end
		default: begin
			k_rr_c = 15'd0;    k_gb_c = 15'd0;    k_gr_c = 15'd0;    k_bb_c = 15'd0;
		end
		endcase
	end

	wire [15:0] s5_y_n_w = {
		s5_range_r[1] ? s5_y_sc_p[27:20]  : s5_y_sub[15:8],
		s5_range_r[0] ? s5_y_sc_p[19:12]  : s5_y_sub[7:0]
	};
	wire [15:0] s5_cb_n_w = {
		s5_range_r[3] ? s5_cb_sc_p[27:20] : s5_cb_sub[15:8],
		s5_range_r[2] ? s5_cb_sc_p[19:12] : s5_cb_sub[7:0]
	};
	wire [15:0] s5_cr_n_w = {
		s5_range_r[5] ? s5_cr_sc_p[27:20] : s5_cr_sub[15:8],
		s5_range_r[4] ? s5_cr_sc_p[19:12] : s5_cr_sub[7:0]
	};

	(* extract_reset = "no" *) reg [15:0] s6_y_n;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [15:0] s6_cb_n_gb, s6_cb_n_bb, s6_cr_n_rr, s6_cr_n_gr;
	(* extract_reset = "no" *) reg [14:0] s6_k_rr, s6_k_gb, s6_k_gr, s6_k_bb;
	always @(posedge clk) begin
		s6_y_n     <= s5_y_n_w;
		s6_cb_n_gb <= s5_cb_n_w;
		s6_cb_n_bb <= s5_cb_n_w;
		s6_cr_n_rr <= s5_cr_n_w;
		s6_cr_n_gr <= s5_cr_n_w;
		s6_k_rr    <= k_rr_c;
		s6_k_gb    <= k_gb_c;
		s6_k_gr    <= k_gr_c;
		s6_k_bb    <= k_bb_c;
	end

	/* --------------------------------------------------------------------- */
	/* Stages 7-9: Matrix multiplies (4x signed 16x15 am_mul, LAT=3)         */
	/* --------------------------------------------------------------------- */
	wire [30:0] s9_p_rr, s9_p_gb, s9_p_gr, s9_p_bb;
	am_mul #(.AW(16), .BW(15), .SIGNED(1), .LAT(3)) u_mul_rr (
		.clk(clk), .en(1'b1), .a(s6_cr_n_rr), .b(s6_k_rr), .p(s9_p_rr)
	);
	am_mul #(.AW(16), .BW(15), .SIGNED(1), .LAT(3)) u_mul_gb (
		.clk(clk), .en(1'b1), .a(s6_cb_n_gb), .b(s6_k_gb), .p(s9_p_gb)
	);
	am_mul #(.AW(16), .BW(15), .SIGNED(1), .LAT(3)) u_mul_gr (
		.clk(clk), .en(1'b1), .a(s6_cr_n_gr), .b(s6_k_gr), .p(s9_p_gr)
	);
	am_mul #(.AW(16), .BW(15), .SIGNED(1), .LAT(3)) u_mul_bb (
		.clk(clk), .en(1'b1), .a(s6_cb_n_bb), .b(s6_k_bb), .p(s9_p_bb)
	);

	(* extract_reset = "no" *) reg [15:0] s7_y_n, s8_y_n;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
	reg [15:0] s9_y_n_r, s9_y_n_g, s9_y_n_b;
	always @(posedge clk) begin
		s7_y_n   <= s6_y_n;
		s8_y_n   <= s7_y_n;
		s9_y_n_r <= s8_y_n;
		s9_y_n_g <= s8_y_n;
		s9_y_n_b <= s8_y_n;
	end

	/* --------------------------------------------------------------------- */
	/* Stage 10: Matrix add/sub step 1 (18-bit am_add / am_sub)              */
	/* --------------------------------------------------------------------- */
	wire [17:0] r_fix_w, g_tmp_w, b_fix_w;
	wire [2:0]  m1_co_u;
	am_add #(.W(18)) u_add_r  (.a({{2{s9_y_n_r[15]}}, s9_y_n_r}), .b(s9_p_rr[29:12]), .ci(1'b0), .s(r_fix_w), .co(m1_co_u[0]));
	am_sub #(.W(18)) u_sub_g1 (.a({{2{s9_y_n_g[15]}}, s9_y_n_g}), .b(s9_p_gb[29:12]), .bi(1'b0), .d(g_tmp_w), .bo(m1_co_u[1]));
	am_add #(.W(18)) u_add_b  (.a({{2{s9_y_n_b[15]}}, s9_y_n_b}), .b(s9_p_bb[29:12]), .ci(1'b0), .s(b_fix_w), .co(m1_co_u[2]));

	(* extract_reset = "no" *) reg [17:0] s10_r_fix, s10_g_tmp, s10_p_gr, s10_b_fix;
	always @(posedge clk) begin
		s10_r_fix <= r_fix_w;
		s10_g_tmp <= g_tmp_w;
		s10_p_gr  <= s9_p_gr[29:12];
		s10_b_fix <= b_fix_w;
	end

	/* --------------------------------------------------------------------- */
	/* Stage 11: Matrix G sub step 2 (18-bit am_sub)                         */
	/* --------------------------------------------------------------------- */
	wire [17:0] g_fix_w;
	wire        g2_bo_u;
	am_sub #(.W(18)) u_sub_g2 (.a(s10_g_tmp), .b(s10_p_gr), .bi(1'b0), .d(g_fix_w), .bo(g2_bo_u));

	(* extract_reset = "no" *) reg [17:0] s11_r_fix, s11_g_fix, s11_b_fix;
	(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [11:0] s11_do_conv;
	always @(posedge clk) begin
		s11_r_fix   <= s10_r_fix;
		s11_g_fix   <= g_fix_w;
		s11_b_fix   <= s10_b_fix;
		s11_do_conv <= {12{p_do_conv[10]}};
	end

	/* --------------------------------------------------------------------- */
	/* Stage 12 (Output): Clamp + Q1.12 -> FP32 + replicated do_conv mux     */
	/* --------------------------------------------------------------------- */
	wire [31:0] s11_r_fp = fix18_to_fp32(s11_r_fix);
	wire [31:0] s11_g_fp = fix18_to_fp32(s11_g_fix);
	wire [31:0] s11_b_fp = fix18_to_fp32(s11_b_fix);
	wire [95:0] s11_rgb_fp = {s11_b_fp, s11_g_fp, s11_r_fp};

	integer bo;
	always @(posedge clk) begin
		o_rgba[127:96] <= p_rgba[11][127:96];
		for (bo = 0; bo < 12; bo = bo + 1)
			o_rgba[bo*8 +: 8] <= s11_do_conv[bo] ? s11_rgb_fp[bo*8 +: 8] : p_rgba[11][bo*8 +: 8];
	end

	wire unused_ycc_ok = &{1'b0, p_range[5], sub_bo_u, m1_co_u, g2_bo_u,
		s5_y_sc_p[29:28], s5_y_sc_p[11:0], s5_cb_sc_p[29:28], s5_cb_sc_p[11:0],
		s5_cr_sc_p[29:28], s5_cr_sc_p[11:0], s9_p_rr[30], s9_p_rr[11:0],
		s9_p_gb[30], s9_p_gb[11:0], s9_p_gr[30], s9_p_gr[11:0],
		s9_p_bb[30], s9_p_bb[11:0]};
endmodule

`default_nettype wire
