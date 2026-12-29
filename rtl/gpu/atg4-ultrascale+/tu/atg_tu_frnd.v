/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_frnd: one channel of atg_tu_filter's conversion to fp32 (P12 →
 * P18): the integer p of the source i_sel (0 the sum A: A × 0x0101010101
 * = (A × 257) × 65537 + A × 2^32; 1 the LOD query's magnitude; 2 gather of
 * a D24 texel and 4 a D24 texel: c × (2^48 + 2^24 + 1); 3 gather of a
 * byte b: b × 0x0101010101 × 2^32; 5 RGB565's G: c × sum(2^6i, i < 13);
 * 6 its R or B: c × sum(2^5i, i < 16)), as p × 2^(n + eb − 127) rounded to
 * nearest even, n the msb position, eb 55 (the query 119, 5: 49, 6: 47);
 * 0 for p = 0.
 *
 * Pipelined, no stall: i_rr in cycle 12, i_sel in 13, the other sources
 * in 14; P13-P14 the adders, P15 the leading zeros, P16 p << lz, P17 the
 * rounding; o_rn in cycle 18 (a register).
 * See spec/gpu/tu/atg_tu_filter.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_frnd #(
	parameter NEAREST = 0,
	parameter ONE_TAP = 0,
	parameter CH_IDX  = -1
) (
	input wire clk,
	input wire rst_n,
	input wire [39:0] i_rr,
	input wire [2:0] i_sel,
	input wire [15:0] i_fx,
	input wire [23:0] i_g24,
	input wire [7:0] i_gb,
	input wire [23:0] i_d24,
	input wire [5:0] i_c6,
	input wire [4:0] i_c5,
	output reg [31:0] o_rn
);
	`include "atg_rop_unorm8.vh"

	function [31:0] tu_unorm6_fp32;
		input [5:0] c;
		begin
			case (c)
			6'd0: tu_unorm6_fp32 = 32'h00000000;
			6'd1: tu_unorm6_fp32 = 32'h3c820821;
			6'd2: tu_unorm6_fp32 = 32'h3d020821;
			6'd3: tu_unorm6_fp32 = 32'h3d430c31;
			6'd4: tu_unorm6_fp32 = 32'h3d820821;
			6'd5: tu_unorm6_fp32 = 32'h3da28a29;
			6'd6: tu_unorm6_fp32 = 32'h3dc30c31;
			6'd7: tu_unorm6_fp32 = 32'h3de38e39;
			6'd8: tu_unorm6_fp32 = 32'h3e020821;
			6'd9: tu_unorm6_fp32 = 32'h3e124925;
			6'd10: tu_unorm6_fp32 = 32'h3e228a29;
			6'd11: tu_unorm6_fp32 = 32'h3e32cb2d;
			6'd12: tu_unorm6_fp32 = 32'h3e430c31;
			6'd13: tu_unorm6_fp32 = 32'h3e534d35;
			6'd14: tu_unorm6_fp32 = 32'h3e638e39;
			6'd15: tu_unorm6_fp32 = 32'h3e73cf3d;
			6'd16: tu_unorm6_fp32 = 32'h3e820821;
			6'd17: tu_unorm6_fp32 = 32'h3e8a28a3;
			6'd18: tu_unorm6_fp32 = 32'h3e924925;
			6'd19: tu_unorm6_fp32 = 32'h3e9a69a7;
			6'd20: tu_unorm6_fp32 = 32'h3ea28a29;
			6'd21: tu_unorm6_fp32 = 32'h3eaaaaab;
			6'd22: tu_unorm6_fp32 = 32'h3eb2cb2d;
			6'd23: tu_unorm6_fp32 = 32'h3ebaebaf;
			6'd24: tu_unorm6_fp32 = 32'h3ec30c31;
			6'd25: tu_unorm6_fp32 = 32'h3ecb2cb3;
			6'd26: tu_unorm6_fp32 = 32'h3ed34d35;
			6'd27: tu_unorm6_fp32 = 32'h3edb6db7;
			6'd28: tu_unorm6_fp32 = 32'h3ee38e39;
			6'd29: tu_unorm6_fp32 = 32'h3eebaebb;
			6'd30: tu_unorm6_fp32 = 32'h3ef3cf3d;
			6'd31: tu_unorm6_fp32 = 32'h3efbefbf;
			6'd32: tu_unorm6_fp32 = 32'h3f020821;
			6'd33: tu_unorm6_fp32 = 32'h3f061862;
			6'd34: tu_unorm6_fp32 = 32'h3f0a28a3;
			6'd35: tu_unorm6_fp32 = 32'h3f0e38e4;
			6'd36: tu_unorm6_fp32 = 32'h3f124925;
			6'd37: tu_unorm6_fp32 = 32'h3f165966;
			6'd38: tu_unorm6_fp32 = 32'h3f1a69a7;
			6'd39: tu_unorm6_fp32 = 32'h3f1e79e8;
			6'd40: tu_unorm6_fp32 = 32'h3f228a29;
			6'd41: tu_unorm6_fp32 = 32'h3f269a6a;
			6'd42: tu_unorm6_fp32 = 32'h3f2aaaab;
			6'd43: tu_unorm6_fp32 = 32'h3f2ebaec;
			6'd44: tu_unorm6_fp32 = 32'h3f32cb2d;
			6'd45: tu_unorm6_fp32 = 32'h3f36db6e;
			6'd46: tu_unorm6_fp32 = 32'h3f3aebaf;
			6'd47: tu_unorm6_fp32 = 32'h3f3efbf0;
			6'd48: tu_unorm6_fp32 = 32'h3f430c31;
			6'd49: tu_unorm6_fp32 = 32'h3f471c72;
			6'd50: tu_unorm6_fp32 = 32'h3f4b2cb3;
			6'd51: tu_unorm6_fp32 = 32'h3f4f3cf4;
			6'd52: tu_unorm6_fp32 = 32'h3f534d35;
			6'd53: tu_unorm6_fp32 = 32'h3f575d76;
			6'd54: tu_unorm6_fp32 = 32'h3f5b6db7;
			6'd55: tu_unorm6_fp32 = 32'h3f5f7df8;
			6'd56: tu_unorm6_fp32 = 32'h3f638e39;
			6'd57: tu_unorm6_fp32 = 32'h3f679e7a;
			6'd58: tu_unorm6_fp32 = 32'h3f6baebb;
			6'd59: tu_unorm6_fp32 = 32'h3f6fbefc;
			6'd60: tu_unorm6_fp32 = 32'h3f73cf3d;
			6'd61: tu_unorm6_fp32 = 32'h3f77df7e;
			6'd62: tu_unorm6_fp32 = 32'h3f7befbf;
			6'd63: tu_unorm6_fp32 = 32'h3f800000;
			default: tu_unorm6_fp32 = 32'd0;
			endcase
		end
	endfunction

	function [31:0] tu_unorm5_fp32;
		input [4:0] c;
		begin
			case (c)
			5'd0: tu_unorm5_fp32 = 32'h00000000;
			5'd1: tu_unorm5_fp32 = 32'h3d042108;
			5'd2: tu_unorm5_fp32 = 32'h3d842108;
			5'd3: tu_unorm5_fp32 = 32'h3dc6318c;
			5'd4: tu_unorm5_fp32 = 32'h3e042108;
			5'd5: tu_unorm5_fp32 = 32'h3e25294a;
			5'd6: tu_unorm5_fp32 = 32'h3e46318c;
			5'd7: tu_unorm5_fp32 = 32'h3e6739ce;
			5'd8: tu_unorm5_fp32 = 32'h3e842108;
			5'd9: tu_unorm5_fp32 = 32'h3e94a529;
			5'd10: tu_unorm5_fp32 = 32'h3ea5294a;
			5'd11: tu_unorm5_fp32 = 32'h3eb5ad6b;
			5'd12: tu_unorm5_fp32 = 32'h3ec6318c;
			5'd13: tu_unorm5_fp32 = 32'h3ed6b5ad;
			5'd14: tu_unorm5_fp32 = 32'h3ee739ce;
			5'd15: tu_unorm5_fp32 = 32'h3ef7bdef;
			5'd16: tu_unorm5_fp32 = 32'h3f042108;
			5'd17: tu_unorm5_fp32 = 32'h3f0c6319;
			5'd18: tu_unorm5_fp32 = 32'h3f14a529;
			5'd19: tu_unorm5_fp32 = 32'h3f1ce73a;
			5'd20: tu_unorm5_fp32 = 32'h3f25294a;
			5'd21: tu_unorm5_fp32 = 32'h3f2d6b5b;
			5'd22: tu_unorm5_fp32 = 32'h3f35ad6b;
			5'd23: tu_unorm5_fp32 = 32'h3f3def7c;
			5'd24: tu_unorm5_fp32 = 32'h3f46318c;
			5'd25: tu_unorm5_fp32 = 32'h3f4e739d;
			5'd26: tu_unorm5_fp32 = 32'h3f56b5ad;
			5'd27: tu_unorm5_fp32 = 32'h3f5ef7be;
			5'd28: tu_unorm5_fp32 = 32'h3f6739ce;
			5'd29: tu_unorm5_fp32 = 32'h3f6f7bdf;
			5'd30: tu_unorm5_fp32 = 32'h3f77bdef;
			5'd31: tu_unorm5_fp32 = 32'h3f800000;
			default: tu_unorm5_fp32 = 32'd0;
			endcase
		end
	endfunction

	wire [31:0] rn_next;

	generate
	if (NEAREST != 0 && ONE_TAP != 0) begin : g_rom_fast
		/* Nearest one-tap path: block ROM for UNORM8/RGB565 plus narrow normalizers for fx/D24 */
		localparam HAS_FX  = (CH_IDX < 0 || CH_IDX == 0 || CH_IDX == 1) ? 1 : 0;
		localparam HAS_D24 = (CH_IDX < 0 || CH_IDX == 0) ? 1 : 0;
		localparam HAS_C6  = (CH_IDX < 0 || CH_IDX == 1) ? 1 : 0;
		localparam HAS_C5  = (CH_IDX < 0 || CH_IDX == 0 || CH_IDX == 2) ? 1 : 0;

		reg [7:0] rr13, rr14;
		reg [2:0] sel14, sel15, sel16, sel17;
		always @(posedge clk) begin
			rr13  <= i_rr[39:32];
			rr14  <= rr13;
			sel14 <= i_sel;
			sel15 <= sel14;
			sel16 <= sel15;
			sel17 <= sel16;
		end

		reg [31:0] rom_q15, rom_q16, rom_q17;
		if (HAS_C6 != 0 || HAS_C5 != 0) begin : g_rom_512
			(* rom_style = "block" *) reg [31:0] rom_tbl [0:511];
			integer ri;
			initial begin
				for (ri = 0; ri < 256; ri = ri + 1)
					rom_tbl[ri] = atg_rop_unorm8(ri[7:0]);
				for (ri = 0; ri < 64; ri = ri + 1)
					rom_tbl[256 + ri] = tu_unorm6_fp32(ri[5:0]);
				for (ri = 0; ri < 32; ri = ri + 1)
					rom_tbl[320 + ri] = tu_unorm5_fp32(ri[4:0]);
				for (ri = 352; ri < 512; ri = ri + 1)
					rom_tbl[ri] = 32'd0;
			end
			wire [8:0] rom_addr =
				(HAS_C6 != 0 && sel14 == 3'd5) ? {3'b100, i_c6} :
				(HAS_C5 != 0 && sel14 == 3'd6) ? {4'b1010, i_c5} :
				{1'b0, rr14};
			always @(posedge clk) begin
				rom_q15 <= rom_tbl[rom_addr];
				rom_q16 <= rom_q15;
				rom_q17 <= rom_q16;
			end
		end else begin : g_rom_256
			(* rom_style = "block" *) reg [31:0] rom_tbl [0:255];
			integer ri;
			initial begin
				for (ri = 0; ri < 256; ri = ri + 1)
					rom_tbl[ri] = atg_rop_unorm8(ri[7:0]);
			end
			always @(posedge clk) begin
				rom_q15 <= rom_tbl[rr14];
				rom_q16 <= rom_q15;
				rom_q17 <= rom_q16;
			end
		end

		wire [31:0] fx_rn17_w;
		if (HAS_FX != 0) begin : g_fx
			reg [15:0] fx15, fx16;
			reg [3:0]  fx_lz16;
			reg        fx_z16;
			wire [3:0] fx_nib_nz = {|fx15[15:12], |fx15[11:8], |fx15[7:4], |fx15[3:0]};
			wire [3:0] fx_nib_sel = fx_nib_nz[3] ? fx15[15:12] : fx_nib_nz[2] ? fx15[11:8] :
			                        fx_nib_nz[1] ? fx15[7:4]   : fx15[3:0];
			wire [1:0] fx_lz_hi = fx_nib_nz[3] ? 2'd0 : fx_nib_nz[2] ? 2'd1 : fx_nib_nz[1] ? 2'd2 : 2'd3;
			wire [1:0] fx_lz_lo = fx_nib_sel[3] ? 2'd0 : fx_nib_sel[2] ? 2'd1 : fx_nib_sel[1] ? 2'd2 : 2'd3;
			wire [3:0] fx_lz_w  = {fx_lz_hi, fx_lz_lo};
			wire       fx_z_w   = !(|fx_nib_nz);
			wire [15:0] fx_sh_w;
			wire [7:0]  fx_exp_w;
			wire        fx_exp_bo;
			am_shift #(.W(16), .SW(4)) u_fx_sh (.a(fx16), .amt(fx_lz16), .left(1'b1), .arith(1'b0), .y(fx_sh_w));
			am_sub #(.W(8)) u_fx_exp (.a(8'd134), .b({4'd0, fx_lz16}), .bi(1'b0), .d(fx_exp_w), .bo(fx_exp_bo));
			reg [31:0] fx_rn17;
			always @(posedge clk) begin
				fx15    <= i_fx;
				fx16    <= fx15;
				fx_lz16 <= fx_lz_w;
				fx_z16  <= fx_z_w;
				fx_rn17 <= fx_z16 ? 32'd0 : {1'b0, fx_exp_w, fx_sh_w[14:0], 8'd0};
			end
			assign fx_rn17_w = fx_rn17;
			wire unused_fx = &{1'b0, fx_sh_w[15], fx_exp_bo};
		end else begin : g_no_fx
			assign fx_rn17_w = 32'd0;
		end

		wire [31:0] d24_rn17_w;
		if (HAS_D24 != 0) begin : g_d24
			reg [23:0] d24_15, d24_16, d24_sh17;
			reg [4:0]  d24_lz16;
			reg        d24_z16, d24_z17;
			reg [7:0]  d24_e0_17;
			wire [5:0] d_nz = {|d24_15[23:20], |d24_15[19:16], |d24_15[15:12],
			                   |d24_15[11:8],  |d24_15[7:4],   |d24_15[3:0]};
			wire [2:0] d_hi = d_nz[5] ? 3'd0 : d_nz[4] ? 3'd1 : d_nz[3] ? 3'd2 :
			                  d_nz[2] ? 3'd3 : d_nz[1] ? 3'd4 : 3'd5;
			wire [3:0] d_nb = d_nz[5] ? d24_15[23:20] : d_nz[4] ? d24_15[19:16] :
			                  d_nz[3] ? d24_15[15:12] : d_nz[2] ? d24_15[11:8]  :
			                  d_nz[1] ? d24_15[7:4]   : d24_15[3:0];
			wire [1:0] d_lo = d_nb[3] ? 2'd0 : d_nb[2] ? 2'd1 : d_nb[1] ? 2'd2 : 2'd3;
			wire [4:0] d24_lz_w = {d_hi, d_lo};
			wire       d24_z_w  = !(|d_nz);
			wire [23:0] d24_sh_w;
			wire [7:0]  d24_e0_w;
			wire        d24_e0_bo;
			am_shift #(.W(24), .SW(5)) u_d24_sh (.a(d24_16), .amt(d24_lz16), .left(1'b1), .arith(1'b0), .y(d24_sh_w));
			am_sub #(.W(8)) u_d24_e0 (.a(8'd126), .b({3'd0, d24_lz16}), .bi(1'b0), .d(d24_e0_w), .bo(d24_e0_bo));
			always @(posedge clk) begin
				d24_15    <= i_d24;
				d24_16    <= d24_15;
				d24_lz16  <= d24_lz_w;
				d24_z16   <= d24_z_w;
				d24_sh17  <= d24_sh_w;
				d24_e0_17 <= d24_e0_w;
				d24_z17   <= d24_z16;
			end
			wire [24:0] d24_m_w;
			wire        d24_m_co;
			am_add #(.W(25)) u_d24_rnd (.a({1'b0, d24_sh17}), .b(25'd0), .ci(1'b1), .s(d24_m_w), .co(d24_m_co));
			assign d24_rn17_w = d24_z17 ? 32'd0 :
			                    d24_m_w[24] ? 32'h3F800000 : {1'b0, d24_e0_17, d24_m_w[22:0]};
			wire unused_d24 = &{1'b0, d24_e0_bo, d24_m_co, d24_m_w[23]};
		end else begin : g_no_d24
			assign d24_rn17_w = 32'd0;
		end

		assign rn_next = (HAS_D24 != 0 && sel17 == 3'd4) ? d24_rn17_w :
		                 (HAS_FX  != 0 && sel17 == 3'd1) ? fx_rn17_w : rom_q17;

		wire unused_rom = &{1'b0, rst_n, i_rr[31:0], i_fx, i_g24, i_gb, i_d24, i_c6, i_c5};
	end else begin : g_full
		wire [4:0] p_nc;

		wire [48:0] x;
		wire [64:0] y;
		wire [40:0] p_hi41;
		reg [64:0] y14;
		wire [80:0] p = {8'd0, p_hi41, y14[31:0]};
		reg [48:0] x13;
		reg [39:0] rr13, rr14;
		reg [2:0] sel_s0, sel_s1, sel_s2, sel_s3, sel_s4, sel_s5, sel_s6, sel_s7, sel_s8, sel_s9, sel_nc;

		am_add #(.W(49)) u_x (.a({9'd0, i_rr}), .b({1'b0, i_rr, 8'd0}), .ci(1'b0), .s(x),
			.co(p_nc[0]));
		am_add #(.W(65)) u_y (.a({16'd0, x13}), .b({x13, 16'd0}), .ci(1'b0), .s(y), .co(p_nc[1]));
		am_add #(.W(41)) u_p (.a({8'd0, y14[64:32]}), .b({1'b0, rr14}), .ci(1'b0), .s(p_hi41),
			.co(p_nc[2]));

		always @(posedge clk) begin
			x13 <= x;
			rr13 <= i_rr;
			y14 <= y;
			rr14 <= rr13;
			sel_s0 <= i_sel;
			sel_s1 <= i_sel;
			sel_s2 <= i_sel;
			sel_s3 <= i_sel;
			sel_s4 <= i_sel;
			sel_s5 <= i_sel;
			sel_s6 <= i_sel;
			sel_s7 <= i_sel;
			sel_s8 <= i_sel;
			sel_s9 <= i_sel;
			sel_nc <= i_sel;
		end

		/* P14: the integer */
		wire [80:0] np_fx  = {65'd0, i_fx};
		wire [80:0] np_g24 = {9'd0, i_g24, i_g24, i_g24};
		wire [80:0] np_gb  = {9'd0, {5{i_gb}}, 32'd0};
		wire [80:0] np_d24 = {9'd0, i_d24, i_d24, i_d24};
		wire [80:0] np_c6  = {3'd0, {13{i_c6}}};
		wire [80:0] np_c5  = {1'd0, {16{i_c5}}};

		function [7:0] mux8;
			input [2:0] s;
			input [7:0] p_s, fx_s, g24_s, gb_s, d24_s, c6_s, c5_s;
			case (s)
			3'd1: mux8 = fx_s;
			3'd2: mux8 = g24_s;
			3'd3: mux8 = gb_s;
			3'd4: mux8 = d24_s;
			3'd5: mux8 = c6_s;
			3'd6: mux8 = c5_s;
			default: mux8 = p_s;
			endcase
		endfunction

		reg [80:0] np;
		reg [1:0] ncode;
		always @(*) begin
			ncode = sel_nc == 3'd1 ? 2'd1 : sel_nc == 3'd5 ? 2'd2 : sel_nc == 3'd6 ? 2'd3 : 2'd0;
			np[7:0]   = mux8(sel_s0, p[7:0],   np_fx[7:0],   np_g24[7:0],   np_gb[7:0],   np_d24[7:0],   np_c6[7:0],   np_c5[7:0]);
			np[15:8]  = mux8(sel_s1, p[15:8],  np_fx[15:8],  np_g24[15:8],  np_gb[15:8],  np_d24[15:8],  np_c6[15:8],  np_c5[15:8]);
			np[23:16] = mux8(sel_s2, p[23:16], np_fx[23:16], np_g24[23:16], np_gb[23:16], np_d24[23:16], np_c6[23:16], np_c5[23:16]);
			np[31:24] = mux8(sel_s3, p[31:24], np_fx[31:24], np_g24[31:24], np_gb[31:24], np_d24[31:24], np_c6[31:24], np_c5[31:24]);
			np[39:32] = mux8(sel_s4, p[39:32], np_fx[39:32], np_g24[39:32], np_gb[39:32], np_d24[39:32], np_c6[39:32], np_c5[39:32]);
			np[47:40] = mux8(sel_s5, p[47:40], np_fx[47:40], np_g24[47:40], np_gb[47:40], np_d24[47:40], np_c6[47:40], np_c5[47:40]);
			np[55:48] = mux8(sel_s6, p[55:48], np_fx[55:48], np_g24[55:48], np_gb[55:48], np_d24[55:48], np_c6[55:48], np_c5[55:48]);
			np[63:56] = mux8(sel_s7, p[63:56], np_fx[63:56], np_g24[63:56], np_gb[63:56], np_d24[63:56], np_c6[63:56], np_c5[63:56]);
			np[71:64] = mux8(sel_s8, p[71:64], np_fx[71:64], np_g24[71:64], np_gb[71:64], np_d24[71:64], np_c6[71:64], np_c5[71:64]);
			case (sel_s9)
			3'd1: np[80:72] = np_fx[80:72];
			3'd2: np[80:72] = np_g24[80:72];
			3'd3: np[80:72] = np_gb[80:72];
			3'd4: np[80:72] = np_d24[80:72];
			3'd5: np[80:72] = np_c6[80:72];
			3'd6: np[80:72] = np_c5[80:72];
			default: np[80:72] = p[80:72];
			endcase
		end

		(* extract_reset = "no", shreg_extract = "no" *) reg [80:0] np15, np16;
		reg [1:0] nc15, nc16;
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg [6:0] lz16;
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg [6:0] lz16_st_lo, lz16_st_hi;
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg [3:0] lz16_hi_b0, lz16_hi_b1, lz16_hi_b2, lz16_hi_b3;
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg [2:0] lz16_lo_s0, lz16_lo_s1, lz16_lo_s2, lz16_lo_s3;
		/* Nibble 13 has no lower nibble to stick to (nib_nz_term is 0..12). */
		(* extract_reset = "no" *) reg [12:0] nib_nz16;
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg z16;
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg [3:0] z17_b;

		wire [83:0] lzv = {np15, 3'b000};
		wire [13:0] c_nz;
		wire [6:0] c_pos [0:13];
		wire [4:0] g_nz;
		wire [6:0] g_pos [0:4];
		genvar gl;
		for (gl = 0; gl < 13; gl = gl + 1) begin : g_lzc6
			wire [5:0] ch = lzv[83 - gl*6 -: 6];
			localparam [6:0] P0 = gl * 6;
			localparam [6:0] P1 = gl * 6 + 1;
			localparam [6:0] P2 = gl * 6 + 2;
			localparam [6:0] P3 = gl * 6 + 3;
			localparam [6:0] P4 = gl * 6 + 4;
			localparam [6:0] P5 = gl * 6 + 5;
			assign c_nz[gl]  = |ch;
			assign c_pos[gl] = ch[5] ? P0 : ch[4] ? P1 : ch[3] ? P2 :
			                   ch[2] ? P3 : ch[1] ? P4 : P5;
		end
		assign c_nz[13]  = |np15[2:0];
		assign c_pos[13] = np15[2] ? 7'd78 : np15[1] ? 7'd79 : np15[0] ? 7'd80 : 7'd0;
		for (gl = 0; gl < 4; gl = gl + 1) begin : g_lzc_grp
			assign g_nz[gl]  = c_nz[gl*3] || c_nz[gl*3 + 1] || c_nz[gl*3 + 2];
			assign g_pos[gl] = c_nz[gl*3] ? c_pos[gl*3] : c_nz[gl*3 + 1] ? c_pos[gl*3 + 1] : c_pos[gl*3 + 2];
		end
		assign g_nz[4]  = c_nz[12] || c_nz[13];
		assign g_pos[4] = c_nz[12] ? c_pos[12] : c_pos[13];
		wire g_nz01 = g_nz[0] || g_nz[1];
		wire g_nz23 = g_nz[2] || g_nz[3];
		wire [6:0] lz_lo01 = g_nz[0] ? g_pos[0] : g_pos[1];
		wire [6:0] lz_lo23 = g_nz[2] ? g_pos[2] : g_pos[3];
		wire [6:0] lz  = g_nz01 ? lz_lo01 : g_nz23 ? lz_lo23 : g_pos[4];
		wire       z15 = !(g_nz01 || g_nz23 || g_nz[4]);

		integer gi_fr;
		always @(posedge clk) begin
			np15 <= np;
			nc15 <= ncode;
			np16 <= np15;
			nc16 <= nc15;
			lz16 <= lz;
			lz16_st_lo <= lz;
			lz16_st_hi <= lz;
			lz16_hi_b0 <= lz[6:3];
			lz16_hi_b1 <= lz[6:3];
			lz16_hi_b2 <= lz[6:3];
			lz16_hi_b3 <= lz[6:3];
			lz16_lo_s0 <= lz[2:0];
			lz16_lo_s1 <= lz[2:0];
			lz16_lo_s2 <= lz[2:0];
			lz16_lo_s3 <= lz[2:0];
			for (gi_fr = 0; gi_fr < 13; gi_fr = gi_fr + 1)
				nib_nz16[gi_fr] <= |np15[gi_fr*4 +: 4];
			z16 <= z15;
		end

		/* eb + 80 and eb + 81 of the code */
		wire [7:0] eb80 = nc16 == 2'd1 ? 8'd199 : nc16 == 2'd2 ? 8'd129 : nc16 == 2'd3 ? 8'd127 :
			8'd135;
		wire [7:0] eb81 = nc16 == 2'd1 ? 8'd200 : nc16 == 2'd2 ? 8'd130 : nc16 == 2'd3 ? 8'd128 :
			8'd136;
		wire [7:0] ne0, ne1;

		/* 2-stage 81->25 bit shifter (zero raw arithmetic, max fanout <= 8, depth <= 10 FO4) */
		function [7:0] sel_b11;
			input [3:0] h;
			input [87:0] p_ext;
			begin
				case (h)
				4'd0:  sel_b11 = p_ext[87:80];
				4'd1:  sel_b11 = p_ext[79:72];
				4'd2:  sel_b11 = p_ext[71:64];
				4'd3:  sel_b11 = p_ext[63:56];
				4'd4:  sel_b11 = p_ext[55:48];
				4'd5:  sel_b11 = p_ext[47:40];
				4'd6:  sel_b11 = p_ext[39:32];
				4'd7:  sel_b11 = p_ext[31:24];
				4'd8:  sel_b11 = p_ext[23:16];
				4'd9:  sel_b11 = p_ext[15:8];
				default: sel_b11 = p_ext[7:0];
				endcase
			end
		endfunction

		/* Padded 88-bit source so B(0)=[80:73]..B(10)={np16[0],7'd0} and B(11..13)=0 */
		wire [111:0] np16_pad = {np16, 31'd0};
		wire [7:0] win_b3 = sel_b11(lz16_hi_b3, np16_pad[111:24]);
		wire [7:0] win_b2 = sel_b11(lz16_hi_b2, np16_pad[103:16]);
		wire [7:0] win_b1 = sel_b11(lz16_hi_b1, np16_pad[95:8]);
		wire [7:0] win_b0 = sel_b11(lz16_hi_b0, np16_pad[87:0]);
		wire [31:0] ny_win = {win_b3, win_b2, win_b1, win_b0};

		function [6:0] sel_sh7;
			input [2:0] l;
			input [13:0] w;
			begin
				case (l)
				3'd0: sel_sh7 = w[13:7];
				3'd1: sel_sh7 = w[12:6];
				3'd2: sel_sh7 = w[11:5];
				3'd3: sel_sh7 = w[10:4];
				3'd4: sel_sh7 = w[9:3];
				3'd5: sel_sh7 = w[8:2];
				3'd6: sel_sh7 = w[7:1];
				default: sel_sh7 = w[6:0];
				endcase
			end
		endfunction

		/* 25 output bits [24:0] split across 4 bit-shift copies (max 7 loads each) */
		wire [24:0] ny_top;
		assign ny_top[24:18] = sel_sh7(lz16_lo_s3, ny_win[31:18]);
		assign ny_top[17:11] = sel_sh7(lz16_lo_s2, ny_win[24:11]);
		assign ny_top[10:4]  = sel_sh7(lz16_lo_s1, ny_win[17:4]);
		wire [6:0] ny_top_lo = sel_sh7(lz16_lo_s0, {ny_win[10:0], 3'd0});
		assign ny_top[3:0]   = ny_top_lo[6:3];

		am_sub #(.W(8)) u_ne0 (.a(eb80), .b({1'b0, lz16}), .bi(1'b0), .d(ne0), .bo(p_nc[3]));
		am_sub #(.W(8)) u_ne1 (.a(eb81), .b({1'b0, lz16}), .bi(1'b0), .d(ne1), .bo(p_nc[4]));

		wire [13:0] b_term, lz_eq;
		wire [12:0] nib_nz_term;
		for (gl = 0; gl < 14; gl = gl + 1) begin : g_nst
			localparam [3:0] GINV = 4'd13 - gl[3:0];
			wire [6:0] lz_s = (gl < 7) ? lz16_st_lo : lz16_st_hi;
			assign b_term[gl] = (lz_s[1:0] == 2'd0) ? (|np16[gl*4 +: 4]) :
			                    (lz_s[1:0] == 2'd1) ? (|np16[gl*4 +: 3]) :
			                    (lz_s[1:0] == 2'd2) ? (|np16[gl*4 +: 2]) : np16[gl*4];
			assign lz_eq[gl]  = !lz_s[6] && (lz_s[5:2] == GINV);
			if (gl < 13) begin : g_nz_t
				assign nib_nz_term[gl] = !lz_s[6] && (lz_s[5:2] < GINV) && nib_nz16[gl];
			end
		end
		wire [4:0] b_grp;
		assign b_grp[0] = (lz_eq[0]  & b_term[0])  | (lz_eq[1]  & b_term[1])  | (lz_eq[2]  & b_term[2]);
		assign b_grp[1] = (lz_eq[3]  & b_term[3])  | (lz_eq[4]  & b_term[4])  | (lz_eq[5]  & b_term[5]);
		assign b_grp[2] = (lz_eq[6]  & b_term[6])  | (lz_eq[7]  & b_term[7])  | (lz_eq[8]  & b_term[8]);
		assign b_grp[3] = (lz_eq[9]  & b_term[9])  | (lz_eq[10] & b_term[10]) | (lz_eq[11] & b_term[11]);
		assign b_grp[4] = (lz_eq[12] & b_term[12]) | (lz_eq[13] & b_term[13]);
		wire [2:0] nz_grp = {|nib_nz_term[12:10], |nib_nz_term[9:5], |nib_nz_term[4:0]};
		wire b_any  = |b_grp;
		wire nz_any = |nz_grp;

`ifndef SYNTH_KINTEX_ULTRASCALE
		(* extract_reset = "no" *)
`endif
		reg [24:0] ny17_b0, ny17_b1, ny17_b2, ny17_b3;	/* bits 80:56 */
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg [3:0] nst17_b;
		reg [7:0] ne0_17, ne1_17;
		always @(posedge clk) begin
			ny17_b0 <= ny_top;
			ny17_b1 <= ny_top;
			ny17_b2 <= ny_top;
			ny17_b3 <= ny_top;
			nst17_b <= {4{b_any || nz_any}};
			z17_b   <= {4{z16}};
			ne0_17  <= ne0;
			ne1_17  <= ne1;
		end

		wire [24:0] m_b0, m_b1, m_b2, m_b3;
		wire [3:0] m_co_unused;
		am_add #(.W(25)) u_m0 (.a({1'b0, ny17_b0[24:1]}), .b(25'd0),
			.ci(ny17_b0[0] && (nst17_b[0] || ny17_b0[1])), .s(m_b0), .co(m_co_unused[0]));
		am_add #(.W(25)) u_m1 (.a({1'b0, ny17_b1[24:1]}), .b(25'd0),
			.ci(ny17_b1[0] && (nst17_b[1] || ny17_b1[1])), .s(m_b1), .co(m_co_unused[1]));
		am_add #(.W(25)) u_m2 (.a({1'b0, ny17_b2[24:1]}), .b(25'd0),
			.ci(ny17_b2[0] && (nst17_b[2] || ny17_b2[1])), .s(m_b2), .co(m_co_unused[2]));
		am_add #(.W(25)) u_m3 (.a({1'b0, ny17_b3[24:1]}), .b(25'd0),
			.ci(ny17_b3[0] && (nst17_b[3] || ny17_b3[1])), .s(m_b3), .co(m_co_unused[3]));

		wire [7:0] rn_b0 = m_b0[24] ? m_b0[8:1]   : m_b0[7:0];
		wire [7:0] rn_b1 = m_b1[24] ? m_b1[16:9]  : m_b1[15:8];
		wire [7:0] rn_b2 = m_b2[24] ? {ne1_17[0], m_b2[23:17]} : {ne0_17[0], m_b2[22:16]};
		wire [7:0] rn_b3 = {1'b0, m_b3[24] ? ne1_17[7:1] : ne0_17[7:1]};

		assign rn_next = {
			z17_b[3] ? 8'd0 : rn_b3,
			z17_b[2] ? 8'd0 : rn_b2,
			z17_b[1] ? 8'd0 : rn_b1,
			z17_b[0] ? 8'd0 : rn_b0
		};

		wire unused_ok = &{1'b0, rst_n, p_nc, m_co_unused,
			ny_top_lo[2:0], m_b0[23:9], m_b1[23:17], m_b1[7:0], m_b2[15:0], m_b3[23:0]};
	end
	endgenerate

	always @(posedge clk)
		o_rn <= rn_next;
endmodule

`default_nettype wire
