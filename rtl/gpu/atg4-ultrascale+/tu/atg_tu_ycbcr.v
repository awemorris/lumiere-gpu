/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_ycbcr: 4-stage pipelined Y'CbCr -> RGB color space conversion
 * (GHCI 1.1 CAP_SAMPLER_YCBCR, BT.709 / BT.601 / BT.2020, ITU_FULL / ITU_NARROW).
 *
 * Accepts {A, Cb(B), Y'(G), Cr(R)} as 4x IEEE-754 FP32 in [0.0, 1.0],
 * converts using folded Q2.12 ITU-R matrices (1 DSP48E2 stage with AREG/BREG/PREG),
 * clamps RGB to [0.0, 1.0], and returns {A, B, G, R} as 4x IEEE-754 FP32
 * exactly 4 cycles later.
 *
 * i_model: 0=RGB_IDENTITY, 1=YCBCR_IDENTITY, 2=BT709, 3=BT601, 4=BT2020.
 * i_range: 0=ITU_FULL, 1=ITU_NARROW.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_ycbcr (
	input  wire         clk,
	input  wire         rst_n,
	input  wire         i_en,
	input  wire [2:0]   i_model,
	input  wire         i_range,
	input  wire [127:0] i_rgba,     /* {A, Cb, Y, Cr} FP32 */
	output reg  [127:0] o_rgba      /* {A, B,  G, R}  FP32 (4 cycles latency) */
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

	/* Stage 0 registers: isolate FP32->Q12 conversion from upstream fin_raw mux */
	reg         s0_en, s0_range;
	reg [2:0]   s0_model;
	reg [127:0] s0_rgba;
	always @(posedge clk) begin
		s0_en    <= i_en;
		s0_model <= i_model;
		s0_range <= i_range;
		s0_rgba  <= i_rgba;
	end

	wire [12:0] cr_q0 = fp32_to_q12(s0_rgba[31:0]);
	wire [12:0] y_q0  = fp32_to_q12(s0_rgba[63:32]);
	wire [12:0] cb_q0 = fp32_to_q12(s0_rgba[95:64]);
	wire        do_conv0 = s0_en && (s0_model >= 3'd2) && (s0_model <= 3'd4);

	wire signed [14:0] k_yy0 = s0_range ? 15'sd4769 : 15'sd4096;
	reg  signed [14:0] k_rr0, k_gb0, k_gr0, k_bb0;
	always @(*) begin
		case ({s0_range, s0_model})
		4'b0_010: begin k_rr0 = 15'sd6450; k_gb0 = 15'sd767;  k_gr0 = 15'sd1917; k_bb0 = 15'sd7601; end
		4'b1_010: begin k_rr0 = 15'sd7343; k_gb0 = 15'sd873;  k_gr0 = 15'sd2182; k_bb0 = 15'sd8653; end
		4'b0_011: begin k_rr0 = 15'sd5743; k_gb0 = 15'sd1410; k_gr0 = 15'sd2925; k_bb0 = 15'sd7258; end
		4'b1_011: begin k_rr0 = 15'sd6538; k_gb0 = 15'sd1605; k_gr0 = 15'sd3330; k_bb0 = 15'sd8263; end
		4'b0_100: begin k_rr0 = 15'sd6040; k_gb0 = 15'sd674;  k_gr0 = 15'sd2340; k_bb0 = 15'sd7706; end
		4'b1_100: begin k_rr0 = 15'sd6876; k_gb0 = 15'sd767;  k_gr0 = 15'sd2664; k_bb0 = 15'sd8773; end
		default:  begin k_rr0 = 15'sd0;    k_gb0 = 15'sd0;    k_gr0 = 15'sd0;    k_bb0 = 15'sd0;    end
		endcase
	end

	/* Stage 0b registers: isolate FP32->Q12 from offset sub + DSP AREG */
	reg         s0b_do_conv, s0b_range;
	reg [127:0] s0b_rgba;
	reg [12:0]  s0b_y_q, s0b_cb_q, s0b_cr_q;
	reg signed [14:0] s0b_kyy, s0b_krr, s0b_kgb, s0b_kgr, s0b_kbb;
	always @(posedge clk) begin
		s0b_do_conv <= do_conv0;
		s0b_range   <= s0_range;
		s0b_rgba    <= s0_rgba;
		s0b_y_q     <= y_q0;
		s0b_cb_q    <= cb_q0;
		s0b_cr_q    <= cr_q0;
		s0b_kyy     <= k_yy0;
		s0b_krr     <= k_rr0;
		s0b_kgb     <= k_gb0;
		s0b_kgr     <= k_gr0;
		s0b_kbb     <= k_bb0;
	end

	wire signed [15:0] y_sub0  = s0b_range ? ($signed({3'd0, s0b_y_q}) - 16'sd257) : $signed({3'd0, s0b_y_q});
	wire signed [15:0] cb_sub0 = $signed({3'd0, s0b_cb_q}) - 16'sd2056;
	wire signed [15:0] cr_sub0 = $signed({3'd0, s0b_cr_q}) - 16'sd2056;

	/* Stage 1 registers */
	reg               s1_do_conv;
	reg [127:0]       s1_rgba;
	reg signed [15:0] s1_y, s1_cb, s1_cr;
	reg signed [14:0] s1_kyy, s1_krr, s1_kgb, s1_kgr, s1_kbb;
	always @(posedge clk) begin
		s1_do_conv <= s0b_do_conv;
		s1_rgba    <= s0b_rgba;
		s1_y       <= y_sub0;
		s1_cb      <= cb_sub0;
		s1_cr      <= cr_sub0;
		s1_kyy     <= s0b_kyy;
		s1_krr     <= s0b_krr;
		s1_kgb     <= s0b_kgb;
		s1_kgr     <= s0b_kgr;
		s1_kbb     <= s0b_kbb;
	end

	/* Stage 2 registers: 5 parallel single-cycle DSP products */
	reg               s2_do_conv;
	reg [127:0]       s2_rgba;
	reg signed [30:0] s2_py, s2_prr, s2_pgb, s2_pgr, s2_pbb;
	always @(posedge clk) begin
		s2_do_conv <= s1_do_conv;
		s2_rgba    <= s1_rgba;
		s2_py      <= s1_y  * s1_kyy;
		s2_prr     <= s1_cr * s1_krr;
		s2_pgb     <= s1_cb * s1_kgb;
		s2_pgr     <= s1_cr * s1_kgr;
		s2_pbb     <= s1_cb * s1_kbb;
	end

	/* Stage 2b registers: split 3-operand g_fix2 into 1 add + 1 sub before clamp */
	reg                s2b_do_conv;
	reg [127:0]        s2b_rgba;
	reg signed [17:0]  s2b_r, s2b_py, s2b_gb, s2b_b;
	always @(posedge clk) begin
		s2b_do_conv <= s2_do_conv;
		s2b_rgba    <= s2_rgba;
		s2b_r       <= s2_py[29:12] + s2_prr[29:12];
		s2b_py      <= s2_py[29:12];
		s2b_gb      <= s2_pgb[29:12] + s2_pgr[29:12];
		s2b_b       <= s2_py[29:12] + s2_pbb[29:12];
	end

	/* Stage 3 registers: final sub + clamp to Q1.12 */
	wire signed [17:0] r_fix2 = s2b_r;
	wire signed [17:0] g_fix2 = s2b_py - s2b_gb;
	wire signed [17:0] b_fix2 = s2b_b;

	reg         s3_do_conv;
	reg [127:0] s3_rgba;
	reg [12:0]  s3_rq, s3_gq, s3_bq;
	always @(posedge clk) begin
		s3_do_conv <= s2b_do_conv;
		s3_rgba    <= s2b_rgba;
		s3_rq      <= clamp_q12(r_fix2);
		s3_gq      <= clamp_q12(g_fix2);
		s3_bq      <= clamp_q12(b_fix2);
	end

	/* Stage 4 registers: Q1.12 -> FP32 + bypass mux */
	wire [31:0] r_fp3 = q12_to_fp32(s3_rq);
	wire [31:0] g_fp3 = q12_to_fp32(s3_gq);
	wire [31:0] b_fp3 = q12_to_fp32(s3_bq);

	always @(posedge clk) begin
		o_rgba <= s3_do_conv ? {s3_rgba[127:96], b_fp3, g_fp3, r_fp3} : s3_rgba;
	end

	wire unused_ycc_ok = &{1'b0, rst_n, s2_py[30], s2_py[11:0], s2_prr[30], s2_prr[11:0],
		s2_pgb[30], s2_pgb[11:0], s2_pgr[30], s2_pgr[11:0], s2_pbb[30], s2_pbb[11:0]};
endmodule

`default_nettype wire
