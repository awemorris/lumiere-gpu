/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_ycbcr: Parameter-gated Y'CbCr -> RGB color space conversion hook
 * (GHCI 1.1 CAP_SAMPLER_YCBCR, BT.709 / BT.601 / BT.2020, ITU_FULL / ITU_NARROW).
 *
 * Combinational: accepts {A, Cb(B), Y'(G), Cr(R)} as 4x IEEE-754 FP32 in
 * [0.0, 1.0], converts using Q2.12 fixed-point ITU-R matrices, clamps RGB
 * to [0.0, 1.0], and returns {A, B, G, R} as 4x IEEE-754 FP32.
 *
 * i_model: 0=RGB_IDENTITY, 1=YCBCR_IDENTITY, 2=BT709, 3=BT601, 4=BT2020.
 * i_range: 0=ITU_FULL, 1=ITU_NARROW.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_ycbcr (
	input  wire         i_en,
	input  wire [2:0]   i_model,
	input  wire         i_range,
	input  wire [127:0] i_rgba,     /* {A, Cb, Y, Cr} FP32 */
	output wire [127:0] o_rgba      /* {A, B,  G, R}  FP32 */
);
	/* Convert FP32 in [0.0, 1.0] to unsigned Q1.12 (0..4096) */
	function [12:0] fp32_to_q12;
		input [31:0] f;
		reg [7:0]  e;
		reg [23:0] m;
		reg [7:0]  sh;
		reg [23:0] shifted;
		begin
			e = f[30:23];
			m = {1'b1, f[22:0]};
			if (f[31] || (e < 8'd115)) begin
				fp32_to_q12 = 13'd0;
			end else if (e >= 8'd127) begin
				fp32_to_q12 = 13'd4096;
			end else begin
				sh = 8'd127 - e;
				shifted = m >> sh;
				fp32_to_q12 = {1'b0, shifted[22:11]};
			end
		end
	endfunction

	/* Convert unsigned Q1.12 (0..4096) to IEEE-754 FP32 */
	function [31:0] q12_to_fp32;
		input [12:0] q;
		reg [3:0]  lz;
		reg [11:0] sh;
		reg [7:0]  exp_v;
		begin
			if (q == 13'd0) begin
				q12_to_fp32 = 32'h00000000;
			end else if (q >= 13'd4096) begin
				q12_to_fp32 = 32'h3F800000;
			end else begin
				if      (q[11]) lz = 4'd0;
				else if (q[10]) lz = 4'd1;
				else if (q[9])  lz = 4'd2;
				else if (q[8])  lz = 4'd3;
				else if (q[7])  lz = 4'd4;
				else if (q[6])  lz = 4'd5;
				else if (q[5])  lz = 4'd6;
				else if (q[4])  lz = 4'd7;
				else if (q[3])  lz = 4'd8;
				else if (q[2])  lz = 4'd9;
				else if (q[1])  lz = 4'd10;
				else            lz = 4'd11;
				sh = q[11:0] << lz;
				exp_v = 8'd126 - {4'd0, lz};
				q12_to_fp32 = {1'b0, exp_v, sh[10:0], 12'd0};
			end
		end
	endfunction

	/* Clamp signed Q4.12 to unsigned Q1.12 [0..4096] */
	function [12:0] clamp_q12;
		input signed [17:0] v;
		begin
			if (v < 18'sd0)
				clamp_q12 = 13'd0;
			else if (v > 18'sd4096)
				clamp_q12 = 13'd4096;
			else
				clamp_q12 = v[12:0];
		end
	endfunction

	wire [12:0] cr_q = fp32_to_q12(i_rgba[31:0]);
	wire [12:0] y_q  = fp32_to_q12(i_rgba[63:32]);
	wire [12:0] cb_q = fp32_to_q12(i_rgba[95:64]);

	/* Range expansion: ITU_NARROW (16/255, 255/219, 128/255, 255/224) vs ITU_FULL */
	wire signed [15:0] y_sub  = i_range ? ($signed({3'd0, y_q})  - 16'sd257)  : $signed({3'd0, y_q});
	wire signed [15:0] cb_sub = $signed({3'd0, cb_q}) - 16'sd2056;
	wire signed [15:0] cr_sub = $signed({3'd0, cr_q}) - 16'sd2056;

	wire signed [29:0] y_sc_p  = y_sub  * 14'sd4769;
	wire signed [29:0] cb_sc_p = cb_sub * 14'sd4663;
	wire signed [29:0] cr_sc_p = cr_sub * 14'sd4663;

	wire signed [15:0] y_n  = i_range ? y_sc_p[27:12]  : y_sub;
	wire signed [15:0] cb_n = i_range ? cb_sc_p[27:12] : cb_sub;
	wire signed [15:0] cr_n = i_range ? cr_sc_p[27:12] : cr_sub;

	/* Matrix coefficients in Q2.12 (1.0 = 4096) */
	reg signed [14:0] k_rr, k_gb, k_gr, k_bb;
	always @(*) begin
		case (i_model)
		3'd2: begin /* BT.709 */
			k_rr = 15'sd6450; k_gb = 15'sd767;  k_gr = 15'sd1917; k_bb = 15'sd7601;
		end
		3'd3: begin /* BT.601 */
			k_rr = 15'sd5743; k_gb = 15'sd1410; k_gr = 15'sd2925; k_bb = 15'sd7258;
		end
		3'd4: begin /* BT.2020 */
			k_rr = 15'sd6040; k_gb = 15'sd674;  k_gr = 15'sd2340; k_bb = 15'sd7706;
		end
		default: begin
			k_rr = 15'sd0;    k_gb = 15'sd0;    k_gr = 15'sd0;    k_bb = 15'sd0;
		end
		endcase
	end

	wire signed [30:0] p_rr = cr_n * k_rr;
	wire signed [30:0] p_gb = cb_n * k_gb;
	wire signed [30:0] p_gr = cr_n * k_gr;
	wire signed [30:0] p_bb = cb_n * k_bb;

	wire signed [17:0] r_fix = {{2{y_n[15]}}, y_n} + p_rr[29:12];
	wire signed [17:0] g_fix = {{2{y_n[15]}}, y_n} - p_gb[29:12] - p_gr[29:12];
	wire signed [17:0] b_fix = {{2{y_n[15]}}, y_n} + p_bb[29:12];

	wire [31:0] r_fp = q12_to_fp32(clamp_q12(r_fix));
	wire [31:0] g_fp = q12_to_fp32(clamp_q12(g_fix));
	wire [31:0] b_fp = q12_to_fp32(clamp_q12(b_fix));

	wire do_conv = i_en && (i_model >= 3'd2) && (i_model <= 3'd4);
	assign o_rgba = do_conv ? {i_rgba[127:96], b_fp, g_fp, r_fp} : i_rgba;

	wire unused_ycc_ok = &{1'b0, y_sc_p[29:28], y_sc_p[11:0], cb_sc_p[29:28], cb_sc_p[11:0],
		cr_sc_p[29:28], cr_sc_p[11:0], p_rr[30], p_rr[11:0], p_gb[30], p_gb[11:0],
		p_gr[30], p_gr[11:0], p_bb[30], p_bb[11:0]};
endmodule

`default_nettype wire
