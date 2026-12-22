/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_blt_avg: the integer averages of the blitter's RESOLVE (docs/ghci.md
 * sections 8.2 and 8.5), combinational.  The input holds up to four
 * pixels of four samples each, sample s of pixel p at sample slot 4 p + s,
 * one slot per pixel (ps = 2^psl bytes: slot k at bits 8 ps k); the output
 * holds the pixels' averages, pixel p at bits 8 ps p (as many pixels as
 * fit 128 bits; the rest 0):
 *
 *   fmt 0 UNORM8           every byte an unsigned normalized channel
 *                          (pixels of 1, 2 or 4 bytes)
 *   fmt 1 UNORM565         the fields [15:11], [10:5], [4:0]
 *   fmt 6 UNORM2_10_10_10  the fields [31:30], [29:20], [19:10], [9:0]
 *   fmt 7 UNORM1555        the fields [15], [14:10], [9:5], [4:0]
 *   fmt 2 SAMPLE0 (and 3-5, which atg_blt_favg averages)  sample 0
 *
 * A field's average is the sum of the four samples' codes divided by 4,
 * rounded to the nearest code, ties to even.  See spec/gpu/blt/atg_blt_avg.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_blt_avg_s1_r (
	input wire [2:0] fmt0,
	input wire [2:0] fmt1,
	input wire [2:0] fmt2,
	input wire [2:0] fmt3,
	input wire [2:0] psl0,
	input wire [2:0] psl1,
	input wire [2:0] psl2,
	input wire [2:0] psl3,
	input wire [2:0] psl_s0,
	input wire [511:0] in_s,
	output wire [191:0] csa_s_out,
	output wire [191:0] csa_c_out,
	output wire [127:0] s0_only
);
	function [127:0] sample0_fast;
		input [2:0] pl;
		input [511:0] x;
		reg [127:0] o;
		integer b;
		begin
			o = 128'd0;
			case (pl)
			3'd0: o[31:0] = {x[103:96], x[71:64], x[39:32], x[7:0]};
			3'd1: o[63:0] = {x[207:192], x[143:128], x[79:64], x[15:0]};
			3'd2: o = {x[415:384], x[287:256], x[159:128], x[31:0]};
			3'd3: o = {x[319:256], x[63:0]};
			3'd4: o = x[127:0];
			default: begin
				for (b = 0; b < 16; b = b + 1)
					o[8*b +: 8] = x[8*b +: 8];
			end
			endcase
			sample0_fast = o;
		end
	endfunction

	genvar j, sm;
	generate
	for (j = 0; j < 16; j = j + 1) begin : g_avg
		localparam integer PP = j / 4;
		localparam integer CH = j % 4;
		wire [2:0] p_fmt_l = (PP == 0) ? fmt0 : (PP == 1) ? fmt1 : (PP == 2) ? fmt2 : fmt3;
		wire [2:0] p_psl_l = (PP == 0) ? psl0 : (PP == 1) ? psl1 : (PP == 2) ? psl2 : psl3;
		wire [9:0] v [0:3];

		for (sm = 0; sm < 4; sm = sm + 1) begin : g_s
			localparam integer S_SLOT = 4 * PP + sm;
			wire [7:0] in_b = in_s[8 * S_SLOT +: 8];
			wire [15:0] in_h = in_s[16 * S_SLOT +: 16];
			wire [31:0] in_w = in_s[32 * S_SLOT +: 32];
			reg [9:0] v_val;

			always @(*) begin
				case (p_fmt_l)
				3'd0: begin
					case (p_psl_l)
					3'd0: v_val = (CH == 0) ? {2'd0, in_b} : 10'd0;
					3'd1: v_val = (CH == 0) ? {2'd0, in_h[7:0]} : (CH == 1) ? {2'd0, in_h[15:8]} : 10'd0;
					3'd2: v_val = (CH == 0) ? {2'd0, in_w[7:0]} : (CH == 1) ? {2'd0, in_w[15:8]} : (CH == 2) ? {2'd0, in_w[23:16]} : {2'd0, in_w[31:24]};
					default: v_val = 10'd0;
					endcase
				end
				3'd1: begin
					case (CH)
					0: v_val = {5'd0, in_h[4:0]};
					1: v_val = {4'd0, in_h[10:5]};
					2: v_val = {5'd0, in_h[15:11]};
					default: v_val = 10'd0;
					endcase
				end
				3'd6: begin
					case (CH)
					0: v_val = in_w[9:0];
					1: v_val = in_w[19:10];
					2: v_val = in_w[29:20];
					default: v_val = {8'd0, in_w[31:30]};
					endcase
				end
				3'd7: begin
					case (CH)
					0: v_val = {5'd0, in_h[4:0]};
					1: v_val = {5'd0, in_h[9:5]};
					2: v_val = {5'd0, in_h[14:10]};
					default: v_val = {9'd0, in_h[15]};
					endcase
				end
				default: v_val = 10'd0;
				endcase
			end
			assign v[sm] = v_val;
		end

		wire [11:0] w0 = {2'd0, v[0]};
		wire [11:0] w1 = {2'd0, v[1]};
		wire [11:0] w2 = {2'd0, v[2]};
		wire [11:0] w3 = {2'd0, v[3]};
		wire [11:0] csa1_s = w0 ^ w1 ^ w2;
		wire [11:0] csa1_c = {((w0[10:0] & w1[10:0]) | (w1[10:0] & w2[10:0]) | (w0[10:0] & w2[10:0])), 1'b0};
		wire [11:0] csa2_s = csa1_s ^ csa1_c ^ w3;
		wire [11:0] csa2_c = {((csa1_s[10:0] & csa1_c[10:0]) | (csa1_c[10:0] & w3[10:0]) | (csa1_s[10:0] & w3[10:0])), 1'b0};
		assign csa_s_out[j*12 +: 12] = csa2_s;
		assign csa_c_out[j*12 +: 12] = csa2_c;
	end
	endgenerate

	assign s0_only = sample0_fast(psl_s0, in_s);
endmodule

module atg_blt_avg_s1 (
	input wire [2:0] fmt,
	input wire [2:0] psl,
	input wire [511:0] in_s,
	output wire [191:0] csa_s_out,
	output wire [191:0] csa_c_out,
	output wire [127:0] s0_only
);
	atg_blt_avg_s1_r u_s1_r (
		.fmt0(fmt), .fmt1(fmt), .fmt2(fmt), .fmt3(fmt),
		.psl0(psl), .psl1(psl), .psl2(psl), .psl3(psl), .psl_s0(psl),
		.in_s(in_s),
		.csa_s_out(csa_s_out),
		.csa_c_out(csa_c_out),
		.s0_only(s0_only)
	);
endmodule

module atg_blt_avg_s2a (
	input wire [191:0] csa_s_in,
	input wire [191:0] csa_c_in,
	output wire [63:0] sum_lo_out,
	output wire [15:0] c4_s_out,
	output wire [127:0] hi0_out,
	output wire [127:0] hi1_out
);
	genvar j;
	generate
	for (j = 0; j < 16; j = j + 1) begin : g_avga
		wire [11:0] csa2_s = csa_s_in[j*12 +: 12];
		wire [11:0] csa2_c = csa_c_in[j*12 +: 12];
		wire [1:0] hi_co_unused;
		am_add #(.W(4)) a_slo (.a(csa2_s[3:0]),  .b(csa2_c[3:0]),  .ci(1'b0), .s(sum_lo_out[j*4 +: 4]), .co(c4_s_out[j]));
		am_add #(.W(8)) a_hi0 (.a(csa2_s[11:4]), .b(csa2_c[11:4]), .ci(1'b0), .s(hi0_out[j*8 +: 8]),    .co(hi_co_unused[0]));
		am_add #(.W(8)) a_hi1 (.a(csa2_s[11:4]), .b(csa2_c[11:4]), .ci(1'b1), .s(hi1_out[j*8 +: 8]),    .co(hi_co_unused[1]));
		wire unused_ok = &{1'b0, hi_co_unused};
	end
	endgenerate
endmodule

module atg_blt_avg_s2b (
	input wire [2:0] fmt,
	input wire [2:0] psl,
	input wire [63:0] sum_lo_in,
	input wire [15:0] c4_s_in,
	input wire [127:0] hi0_in,
	input wire [127:0] hi1_in,
	output wire [127:0] avg_only
);
	wire [159:0] q;

	genvar j;
	generate
	for (j = 0; j < 16; j = j + 1) begin : g_avgb
		wire [3:0] sum_lo = sum_lo_in[j*4 +: 4];
		wire c4_s = c4_s_in[j];
		wire [7:0] hi0 = hi0_in[j*8 +: 8];
		wire [7:0] hi1 = hi1_in[j*8 +: 8];
		wire       slo_c1_dummy;
		wire [2:0] p4_32;
		am_add #(.W(3)) a_p4_add (.a({1'b0, sum_lo[3:2]}), .b(3'd1), .ci(1'b0), .s(p4_32), .co(slo_c1_dummy));
		wire c4_p4_exact = c4_s | p4_32[2];
`ifdef MUT_RSV_RNE
		wire round_up = sum_lo[1];
`else
		wire round_up = sum_lo[1] && (sum_lo[0] || sum_lo[2]);
`endif
		wire [1:0] q_lo = round_up ? p4_32[1:0] : sum_lo[3:2];
		wire       c4_sel = round_up ? c4_p4_exact : c4_s;
		assign q[10 * j +: 10] = {c4_sel ? hi1 : hi0, q_lo};

		wire unused_ok = &{1'b0, slo_c1_dummy};
	end
	endgenerate

	wire [9:0] q0_0 = q[10 * 0 +: 10];
	wire [9:0] q0_1 = q[10 * 1 +: 10];
	wire [9:0] q0_2 = q[10 * 2 +: 10];
	wire [9:0] q0_3 = q[10 * 3 +: 10];
	wire [9:0] q1_0 = q[10 * 4 +: 10];
	wire [9:0] q1_1 = q[10 * 5 +: 10];
	wire [9:0] q1_2 = q[10 * 6 +: 10];
	wire [9:0] q1_3 = q[10 * 7 +: 10];
	wire [9:0] q2_0 = q[10 * 8 +: 10];
	wire [9:0] q2_1 = q[10 * 9 +: 10];
	wire [9:0] q2_2 = q[10 * 10 +: 10];
	wire [9:0] q2_3 = q[10 * 11 +: 10];
	wire [9:0] q3_0 = q[10 * 12 +: 10];
	wire [9:0] q3_1 = q[10 * 13 +: 10];
	wire [9:0] q3_2 = q[10 * 14 +: 10];
	wire [9:0] q3_3 = q[10 * 15 +: 10];

	wire [127:0] f6_out = {
		q3_3[1:0], q3_2, q3_1, q3_0,
		q2_3[1:0], q2_2, q2_1, q2_0,
		q1_3[1:0], q1_2, q1_1, q1_0,
		q0_3[1:0], q0_2, q0_1, q0_0
	};
	wire [127:0] f1_out = {
		64'd0,
		q3_2[4:0], q3_1[5:0], q3_0[4:0],
		q2_2[4:0], q2_1[5:0], q2_0[4:0],
		q1_2[4:0], q1_1[5:0], q1_0[4:0],
		q0_2[4:0], q0_1[5:0], q0_0[4:0]
	};
	wire [127:0] f7_out = {
		64'd0,
		q3_3[0], q3_2[4:0], q3_1[4:0], q3_0[4:0],
		q2_3[0], q2_2[4:0], q2_1[4:0], q2_0[4:0],
		q1_3[0], q1_2[4:0], q1_1[4:0], q1_0[4:0],
		q0_3[0], q0_2[4:0], q0_1[4:0], q0_0[4:0]
	};
	wire [127:0] f0_p0 = {96'd0, q3_0[7:0], q2_0[7:0], q1_0[7:0], q0_0[7:0]};
	wire [127:0] f0_p1 = {64'd0, q3_1[7:0], q3_0[7:0], q2_1[7:0], q2_0[7:0], q1_1[7:0], q1_0[7:0], q0_1[7:0], q0_0[7:0]};
	wire [127:0] f0_p2 = {
		q3_3[7:0], q3_2[7:0], q3_1[7:0], q3_0[7:0],
		q2_3[7:0], q2_2[7:0], q2_1[7:0], q2_0[7:0],
		q1_3[7:0], q1_2[7:0], q1_1[7:0], q1_0[7:0],
		q0_3[7:0], q0_2[7:0], q0_1[7:0], q0_0[7:0]
	};

	reg [127:0] avg_core;
	always @(*) begin
		case ({fmt, psl[1:0]})
		5'b000_00: avg_core = f0_p0;
		5'b000_01: avg_core = f0_p1;
		5'b000_10,
		5'b000_11: avg_core = f0_p2;
		5'b001_00, 5'b001_01, 5'b001_10, 5'b001_11: avg_core = f1_out;
		5'b110_00, 5'b110_01, 5'b110_10, 5'b110_11: avg_core = f6_out;
		5'b111_00, 5'b111_01, 5'b111_10, 5'b111_11: avg_core = f7_out;
		default: avg_core = 128'd0;
		endcase
	end
	wire unused_psl2 = psl[2];
	assign avg_only = avg_core;
endmodule

module atg_blt_avg_s2 (
	input wire [2:0] fmt,
	input wire [2:0] psl,
	input wire [191:0] csa_s_in,
	input wire [191:0] csa_c_in,
	output wire [127:0] avg_only
);
	wire [63:0] sum_lo_w;
	wire [15:0] c4_s_w;
	wire [127:0] hi0_w, hi1_w;
	atg_blt_avg_s2a u_s2a (
		.csa_s_in(csa_s_in), .csa_c_in(csa_c_in),
		.sum_lo_out(sum_lo_w), .c4_s_out(c4_s_w), .hi0_out(hi0_w), .hi1_out(hi1_w)
	);
	atg_blt_avg_s2b u_s2b (
		.fmt(fmt), .psl(psl),
		.sum_lo_in(sum_lo_w), .c4_s_in(c4_s_w), .hi0_in(hi0_w), .hi1_in(hi1_w),
		.avg_only(avg_only)
	);
endmodule

module atg_blt_avg (
	input wire [2:0] fmt,
	input wire [2:0] psl,	/* log2 of the pixel's bytes */
	input wire [511:0] in_s,
	output reg [127:0] out_p,
	output wire [127:0] avg_only,
	output wire [127:0] s0_only
);
`ifdef SYNTH_ASIC
	/* Per-mode 4:2 CSA + direct CLA prefix adder + flat 1-hot (fmt,psl) mux (<= 13 cmos3). */
	wire psl4 = (psl == 3'd4), psl3 = (psl == 3'd3), psl2 = (psl == 3'd2), psl1 = (psl == 3'd1), psl0 = (psl == 3'd0);
	wire [127:0] s0_w = {
		psl4 ? in_s[127:0] :
		psl3 ? {in_s[319:256], in_s[63:0]} :
		psl2 ? {in_s[415:384], in_s[287:256], in_s[159:128], in_s[31:0]} :
		psl1 ? {64'd0, in_s[207:192], in_s[143:128], in_s[79:64], in_s[15:0]} :
		psl0 ? {96'd0, in_s[103:96], in_s[71:64], in_s[39:32], in_s[7:0]} :
		in_s[127:0]
	};
	assign s0_only = s0_w;

	wire [127:0] f0_p0, f0_p1, f0_p2, f1_out, f6_out, f7_out;
	genvar j;
	generate
		/* fmt=0, psl=0: 4 x 8-bit pixels */
		for (j = 0; j < 4; j = j + 1) begin : g_f0_p0
			wire [9:0] w0 = {2'd0, in_s[32*j + 0  +: 8]};
			wire [9:0] w1 = {2'd0, in_s[32*j + 8  +: 8]};
			wire [9:0] w2 = {2'd0, in_s[32*j + 16 +: 8]};
			wire [9:0] w3 = {2'd0, in_s[32*j + 24 +: 8]};
			wire [9:0] t = w0 ^ w1, u = w2 ^ w3, co = (w0 & w1) | (t & w2), ci = {co[8:0], 1'b0};
			wire [9:0] sp = t ^ u, cv = (sp & ci) | (~sp & w3), s2 = sp ^ ci, c2 = {cv[8:0], 1'b0};
			wire c_add1 = (s2[1] & c2[1]) | ((s2[1] | c2[1]) & s2[0]);
			wire tie    = (s2[1] ^ c2[1]) & ~s2[0];
			wire [7:0] a = s2[9:2], b = c2[9:2], h = a ^ b, g = a & b, p = a | b;
			wire cin2   = c_add1 | (tie & h[0]);
			wire [3:0] g1 = {g[7]|(p[7]&g[6]), g[5]|(p[5]&g[4]), g[3]|(p[3]&g[2]), g[1]|(p[1]&g[0])};
			wire [3:0] p1 = {p[7]&p[6], p[5]&p[4], p[3]&p[2], p[1]&p[0]};
			wire g2_0 = g1[1] | (p1[1] & g1[0]), p2_0 = p1[1] & p1[0];
			wire g2_1 = g1[2] | (p1[2] & g1[1]), p2_1 = p1[2] & p1[1];
			wire [7:1] cy;
			assign cy[1] = g[0]  | (p[0]  & cin2);
			assign cy[2] = g1[0] | (p1[0] & cin2);
			assign cy[3] = g[2]  | (p[2]  & g1[0]) | (p[2] & p1[0] & cin2);
			assign cy[4] = g2_0  | (p2_0  & cin2);
			assign cy[5] = g[4]  | (p[4]  & g2_0)  | (p[4] & p2_0 & cin2);
			assign cy[6] = g1[2] | (p1[2] & g2_0)  | (p1[2] & p2_0 & cin2);
			assign cy[7] = g[6]  | (p[6]  & g2_1)  | (p[6] & p2_1 & g1[0]) | (p[6] & p2_1 & p1[0] & cin2);
			assign f0_p0[8*j]        = ~tie & (h[0] ^ c_add1);
			assign f0_p0[8*j+1 +: 7] = h[7:1] ^ cy;
		end
		assign f0_p0[127:32] = 96'd0;

		/* fmt=0, psl=1: 8 x 8-bit channels */
		for (j = 0; j < 8; j = j + 1) begin : g_f0_p1
			localparam integer PP = j / 2;
			localparam integer CH = j % 2;
			wire [9:0] w0 = {2'd0, in_s[64*PP + 0  + 8*CH +: 8]};
			wire [9:0] w1 = {2'd0, in_s[64*PP + 16 + 8*CH +: 8]};
			wire [9:0] w2 = {2'd0, in_s[64*PP + 32 + 8*CH +: 8]};
			wire [9:0] w3 = {2'd0, in_s[64*PP + 48 + 8*CH +: 8]};
			wire [9:0] t = w0 ^ w1, u = w2 ^ w3, co = (w0 & w1) | (t & w2), ci = {co[8:0], 1'b0};
			wire [9:0] sp = t ^ u, cv = (sp & ci) | (~sp & w3), s2 = sp ^ ci, c2 = {cv[8:0], 1'b0};
			wire c_add1 = (s2[1] & c2[1]) | ((s2[1] | c2[1]) & s2[0]);
			wire tie    = (s2[1] ^ c2[1]) & ~s2[0];
			wire [7:0] a = s2[9:2], b = c2[9:2], h = a ^ b, g = a & b, p = a | b;
			wire cin2   = c_add1 | (tie & h[0]);
			wire [3:0] g1 = {g[7]|(p[7]&g[6]), g[5]|(p[5]&g[4]), g[3]|(p[3]&g[2]), g[1]|(p[1]&g[0])};
			wire [3:0] p1 = {p[7]&p[6], p[5]&p[4], p[3]&p[2], p[1]&p[0]};
			wire g2_0 = g1[1] | (p1[1] & g1[0]), p2_0 = p1[1] & p1[0];
			wire g2_1 = g1[2] | (p1[2] & g1[1]), p2_1 = p1[2] & p1[1];
			wire [7:1] cy;
			assign cy[1] = g[0]  | (p[0]  & cin2);
			assign cy[2] = g1[0] | (p1[0] & cin2);
			assign cy[3] = g[2]  | (p[2]  & g1[0]) | (p[2] & p1[0] & cin2);
			assign cy[4] = g2_0  | (p2_0  & cin2);
			assign cy[5] = g[4]  | (p[4]  & g2_0)  | (p[4] & p2_0 & cin2);
			assign cy[6] = g1[2] | (p1[2] & g2_0)  | (p1[2] & p2_0 & cin2);
			assign cy[7] = g[6]  | (p[6]  & g2_1)  | (p[6] & p2_1 & g1[0]) | (p[6] & p2_1 & p1[0] & cin2);
			assign f0_p1[8*j]        = ~tie & (h[0] ^ c_add1);
			assign f0_p1[8*j+1 +: 7] = h[7:1] ^ cy;
		end
		assign f0_p1[127:64] = 64'd0;

		/* fmt=0, psl=2: 16 x 8-bit channels */
		for (j = 0; j < 16; j = j + 1) begin : g_f0_p2
			localparam integer PP = j / 4;
			localparam integer CH = j % 4;
			wire [9:0] w0 = {2'd0, in_s[128*PP + 0  + 8*CH +: 8]};
			wire [9:0] w1 = {2'd0, in_s[128*PP + 32 + 8*CH +: 8]};
			wire [9:0] w2 = {2'd0, in_s[128*PP + 64 + 8*CH +: 8]};
			wire [9:0] w3 = {2'd0, in_s[128*PP + 96 + 8*CH +: 8]};
			wire [9:0] t = w0 ^ w1, u = w2 ^ w3, co = (w0 & w1) | (t & w2), ci = {co[8:0], 1'b0};
			wire [9:0] sp = t ^ u, cv = (sp & ci) | (~sp & w3), s2 = sp ^ ci, c2 = {cv[8:0], 1'b0};
			wire c_add1 = (s2[1] & c2[1]) | ((s2[1] | c2[1]) & s2[0]);
			wire tie    = (s2[1] ^ c2[1]) & ~s2[0];
			wire [7:0] a = s2[9:2], b = c2[9:2], h = a ^ b, g = a & b, p = a | b;
			wire cin2   = c_add1 | (tie & h[0]);
			wire [3:0] g1 = {g[7]|(p[7]&g[6]), g[5]|(p[5]&g[4]), g[3]|(p[3]&g[2]), g[1]|(p[1]&g[0])};
			wire [3:0] p1 = {p[7]&p[6], p[5]&p[4], p[3]&p[2], p[1]&p[0]};
			wire g2_0 = g1[1] | (p1[1] & g1[0]), p2_0 = p1[1] & p1[0];
			wire g2_1 = g1[2] | (p1[2] & g1[1]), p2_1 = p1[2] & p1[1];
			wire [7:1] cy;
			assign cy[1] = g[0]  | (p[0]  & cin2);
			assign cy[2] = g1[0] | (p1[0] & cin2);
			assign cy[3] = g[2]  | (p[2]  & g1[0]) | (p[2] & p1[0] & cin2);
			assign cy[4] = g2_0  | (p2_0  & cin2);
			assign cy[5] = g[4]  | (p[4]  & g2_0)  | (p[4] & p2_0 & cin2);
			assign cy[6] = g1[2] | (p1[2] & g2_0)  | (p1[2] & p2_0 & cin2);
			assign cy[7] = g[6]  | (p[6]  & g2_1)  | (p[6] & p2_1 & g1[0]) | (p[6] & p2_1 & p1[0] & cin2);
			assign f0_p2[8*j]        = ~tie & (h[0] ^ c_add1);
			assign f0_p2[8*j+1 +: 7] = h[7:1] ^ cy;
		end

		/* fmt=1 (RGB565): 4 pixels x 3 channels (5,6,5) */
		for (j = 0; j < 4; j = j + 1) begin : g_f1
			wire [7:0] a0 = {3'd0, in_s[64*j + 0  +: 5]}, a1 = {3'd0, in_s[64*j + 16 +: 5]}, a2 = {3'd0, in_s[64*j + 32 +: 5]}, a3 = {3'd0, in_s[64*j + 48 +: 5]};
			wire [7:0] at = a0 ^ a1, au = a2 ^ a3, ac = (a0 & a1) | (at & a2), aci = {ac[6:0], 1'b0}, asp = at ^ au;
			wire [7:0] acv = (asp & aci) | (~asp & a3), as2 = asp ^ aci, ac2 = {acv[6:0], 1'b0};
			wire ac_add1 = (as2[1] & ac2[1]) | ((as2[1] | ac2[1]) & as2[0]);
			wire a_tie   = (as2[1] ^ ac2[1]) & ~as2[0];
			wire [4:0] aaa = as2[6:2], aab = ac2[6:2], ah = aaa ^ aab, ag = aaa & aab, ap = aaa | aab;
			wire acin2   = ac_add1 | (a_tie & ah[0]);
			wire [1:0] ag1 = {ag[3]|(ap[3]&ag[2]), ag[1]|(ap[1]&ag[0])};
			wire [1:0] ap1 = {ap[3]&ap[2], ap[1]&ap[0]};
			wire [4:1] acy;
			assign acy[1] = ag[0]  | (ap[0]  & acin2);
			assign acy[2] = ag1[0] | (ap1[0] & acin2);
			assign acy[3] = ag[2]  | (ap[2]  & ag1[0]) | (ap[2] & ap1[0] & acin2);
			assign acy[4] = ag1[1] | (ap1[1] & ag1[0]) | (ap1[1] & ap1[0] & acin2);
			assign f1_out[16*j]        = ~a_tie & (ah[0] ^ ac_add1);
			assign f1_out[16*j+1 +: 4] = ah[4:1] ^ acy;

			wire [7:0] b0 = {2'd0, in_s[64*j + 5  +: 6]}, b1 = {2'd0, in_s[64*j + 21 +: 6]}, b2 = {2'd0, in_s[64*j + 37 +: 6]}, b3 = {2'd0, in_s[64*j + 53 +: 6]};
			wire [7:0] bt = b0 ^ b1, bu = b2 ^ b3, bc = (b0 & b1) | (bt & b2), bci = {bc[6:0], 1'b0}, bsp = bt ^ bu;
			wire [7:0] bcv = (bsp & bci) | (~bsp & b3), bs2 = bsp ^ bci, bc2 = {bcv[6:0], 1'b0};
			wire bc_add1 = (bs2[1] & bc2[1]) | ((bs2[1] | bc2[1]) & bs2[0]);
			wire b_tie   = (bs2[1] ^ bc2[1]) & ~bs2[0];
			wire [5:0] baa = bs2[7:2], bbb = bc2[7:2], bh = baa ^ bbb, bg = baa & bbb, bp = baa | bbb;
			wire bcin2   = bc_add1 | (b_tie & bh[0]);
			wire [2:0] bg1 = {bg[5]|(bp[5]&bg[4]), bg[3]|(bp[3]&bg[2]), bg[1]|(bp[1]&bg[0])};
			wire [2:0] bp1 = {bp[5]&bp[4], bp[3]&bp[2], bp[1]&bp[0]};
			wire bg2_0 = bg1[1] | (bp1[1] & bg1[0]), bp2_0 = bp1[1] & bp1[0];
			wire [5:1] bcy;
			assign bcy[1] = bg[0]  | (bp[0]  & bcin2);
			assign bcy[2] = bg1[0] | (bp1[0] & bcin2);
			assign bcy[3] = bg[2]  | (bp[2]  & bg1[0]) | (bp[2] & bp1[0] & bcin2);
			assign bcy[4] = bg2_0  | (bp2_0  & bcin2);
			assign bcy[5] = bg[4]  | (bp[4]  & bg2_0)  | (bp[4] & bp2_0 & bcin2);
			assign f1_out[16*j+5]      = ~b_tie & (bh[0] ^ bc_add1);
			assign f1_out[16*j+6 +: 5] = bh[5:1] ^ bcy;

			wire [7:0] c0 = {3'd0, in_s[64*j + 11 +: 5]}, c1 = {3'd0, in_s[64*j + 27 +: 5]}, c2_w = {3'd0, in_s[64*j + 43 +: 5]}, c3 = {3'd0, in_s[64*j + 59 +: 5]};
			wire [7:0] ct = c0 ^ c1, cu = c2_w ^ c3, cc = (c0 & c1) | (ct & c2_w), cci = {cc[6:0], 1'b0}, csp = ct ^ cu;
			wire [7:0] ccv = (csp & cci) | (~csp & c3), cs2 = csp ^ cci, cc2 = {ccv[6:0], 1'b0};
			wire cc_add1 = (cs2[1] & cc2[1]) | ((cs2[1] | cc2[1]) & cs2[0]);
			wire c_tie   = (cs2[1] ^ cc2[1]) & ~cs2[0];
			wire [4:0] caa = cs2[6:2], cab = cc2[6:2], ch = caa ^ cab, cg = caa & cab, cp = caa | cab;
			wire ccin2   = cc_add1 | (c_tie & ch[0]);
			wire [1:0] cg1 = {cg[3]|(cp[3]&cg[2]), cg[1]|(cp[1]&cg[0])};
			wire [1:0] cp1 = {cp[3]&cp[2], cp[1]&cp[0]};
			wire [4:1] ccy;
			assign ccy[1] = cg[0]  | (cp[0]  & ccin2);
			assign ccy[2] = cg1[0] | (cp1[0] & ccin2);
			assign ccy[3] = cg[2]  | (cp[2]  & cg1[0]) | (cp[2] & cp1[0] & ccin2);
			assign ccy[4] = cg1[1] | (cp1[1] & cg1[0]) | (cp1[1] & cp1[0] & ccin2);
			assign f1_out[16*j+11]      = ~c_tie & (ch[0] ^ cc_add1);
			assign f1_out[16*j+12 +: 4] = ch[4:1] ^ ccy;
		end
		assign f1_out[127:64] = 64'd0;

		/* fmt=6 (UNORM2_10_10_10): 4 pixels x (10,10,10,2) */
		for (j = 0; j < 16; j = j + 1) begin : g_f6
			localparam integer PP = j / 4;
			localparam integer CH = j % 4;
			if (CH < 3) begin : g_f6_10
				wire [11:0] w0 = {2'd0, in_s[128*PP + 0  + 10*CH +: 10]};
				wire [11:0] w1 = {2'd0, in_s[128*PP + 32 + 10*CH +: 10]};
				wire [11:0] w2 = {2'd0, in_s[128*PP + 64 + 10*CH +: 10]};
				wire [11:0] w3 = {2'd0, in_s[128*PP + 96 + 10*CH +: 10]};
				wire [11:0] t = w0 ^ w1, u = w2 ^ w3, co = (w0 & w1) | (t & w2), ci = {co[10:0], 1'b0};
				wire [11:0] sp = t ^ u, cv = (sp & ci) | (~sp & w3), s2 = sp ^ ci, c2 = {cv[10:0], 1'b0};
				wire cin2 = (s2[1] & c2[1]) | ((s2[1] | c2[1]) & s2[0]) | ((s2[1] ^ c2[1]) & ~s2[0] & (s2[2] ^ c2[2]));
				wire [9:0] a = s2[11:2], b = c2[11:2], h = a ^ b, g = a & b, p = a | b;
				wire [4:0] g1 = {g[9]|(p[9]&g[8]), g[7]|(p[7]&g[6]), g[5]|(p[5]&g[4]), g[3]|(p[3]&g[2]), g[1]|(p[1]&g[0])};
				wire [4:0] p1 = {p[9]&p[8], p[7]&p[6], p[5]&p[4], p[3]&p[2], p[1]&p[0]};
				wire g2_0 = g1[1] | (p1[1] & g1[0]), p2_0 = p1[1] & p1[0];
				wire g2_1 = g1[2] | (p1[2] & g1[1]), p2_1 = p1[2] & p1[1];
				wire g2_2 = g1[3] | (p1[3] & g1[2]), p2_2 = p1[3] & p1[2];
				wire [9:0] cy;
				assign cy[0] = cin2;
				assign cy[1] = g[0]  | (p[0]  & cin2);
				assign cy[2] = g1[0] | (p1[0] & cin2);
				assign cy[3] = g[2]  | (p[2]  & g1[0]) | (p[2] & p1[0] & cin2);
				assign cy[4] = g2_0  | (p2_0  & cin2);
				assign cy[5] = g[4]  | (p[4]  & g2_0)  | (p[4] & p2_0 & cin2);
				assign cy[6] = g1[2] | (p1[2] & g2_0)  | (p1[2] & p2_0 & cin2);
				assign cy[7] = g[6]  | (p[6]  & g2_1)  | (p[6] & p2_1 & g1[0]) | (p[6] & p2_1 & p1[0] & cin2);
				assign cy[8] = g2_2  | (p2_2  & g2_0)  | (p2_2 & p2_0 & cin2);
				assign cy[9] = g[8]  | (p[8]  & g2_2)  | (p[8] & p2_2 & g2_0) | (p[8] & p2_2 & p2_0 & cin2);
				assign f6_out[32*PP + 10*CH +: 10] = h ^ cy;
			end else begin : g_f6_2
				wire [3:0] w0 = {2'd0, in_s[128*PP + 30  +: 2]};
				wire [3:0] w1 = {2'd0, in_s[128*PP + 62  +: 2]};
				wire [3:0] w2 = {2'd0, in_s[128*PP + 94  +: 2]};
				wire [3:0] w3 = {2'd0, in_s[128*PP + 126 +: 2]};
				wire [3:0] t  = w0 ^ w1, u = w2 ^ w3, co = (w0 & w1) | (t & w2), ci = {co[2:0], 1'b0};
				wire [3:0] sp = t ^ u, cv = (sp & ci) | (~sp & w3), s2 = sp ^ ci, c2 = {cv[2:0], 1'b0};
				wire cin2 = (s2[1] & c2[1]) | ((s2[1] | c2[1]) & s2[0]) | ((s2[1] ^ c2[1]) & ~s2[0] & (s2[2] ^ c2[2]));
				wire [1:0] q0, q1; wire qu0, qu1;
				am_add #(.W(2)) a_2_0 (.a(s2[3:2]), .b(c2[3:2]), .ci(1'b0), .s(q0), .co(qu0));
				am_add #(.W(2)) a_2_1 (.a(s2[3:2]), .b(c2[3:2]), .ci(1'b1), .s(q1), .co(qu1));
				assign f6_out[32*PP + 30 +: 2] = cin2 ? q1 : q0;
				wire u_f6_2 = qu0 & qu1;
			end
		end

		/* fmt=7 (UNORM1555): 4 pixels x (5,5,5,1) */
		for (j = 0; j < 16; j = j + 1) begin : g_f7
			localparam integer PP = j / 4;
			localparam integer CH = j % 4;
			if (CH < 3) begin : g_f7_5
				wire [7:0] w0 = {3'd0, in_s[64*PP + 0  + 5*CH +: 5]};
				wire [7:0] w1 = {3'd0, in_s[64*PP + 16 + 5*CH +: 5]};
				wire [7:0] w2 = {3'd0, in_s[64*PP + 32 + 5*CH +: 5]};
				wire [7:0] w3 = {3'd0, in_s[64*PP + 48 + 5*CH +: 5]};
				wire [7:0] t  = w0 ^ w1, u = w2 ^ w3, co = (w0 & w1) | (t & w2), ci = {co[6:0], 1'b0};
				wire [7:0] sp = t ^ u, cv = (sp & ci) | (~sp & w3), s2 = sp ^ ci, c2 = {cv[6:0], 1'b0};
				wire c_add1 = (s2[1] & c2[1]) | ((s2[1] | c2[1]) & s2[0]);
				wire tie    = (s2[1] ^ c2[1]) & ~s2[0];
				wire [4:0] a = s2[6:2], b = c2[6:2], h = a ^ b, g = a & b, p = a | b;
				wire cin2   = c_add1 | (tie & h[0]);
				wire [1:0] g1 = {g[3]|(p[3]&g[2]), g[1]|(p[1]&g[0])};
				wire [1:0] p1 = {p[3]&p[2], p[1]&p[0]};
				wire [4:1] cy;
				assign cy[1] = g[0]  | (p[0]  & cin2);
				assign cy[2] = g1[0] | (p1[0] & cin2);
				assign cy[3] = g[2]  | (p[2]  & g1[0]) | (p[2] & p1[0] & cin2);
				assign cy[4] = g1[1] | (p1[1] & g1[0]) | (p1[1] & p1[0] & cin2);
				assign f7_out[16*PP + 5*CH]        = ~tie & (h[0] ^ c_add1);
				assign f7_out[16*PP + 5*CH+1 +: 4] = h[4:1] ^ cy;
			end else begin : g_f7_1
				wire b0 = in_s[64*PP + 15];
				wire b1 = in_s[64*PP + 31];
				wire b2 = in_s[64*PP + 47];
				wire b3 = in_s[64*PP + 63];
				/* Round ties to even: +2 then >>2, tie 2 rounds to 0, 3/4 round to 1 -> at least 3 bits set */
				assign f7_out[16*PP + 15] = (b3 & ((b2 & (b1 | b0)) | (b1 & b0))) | (b2 & b1 & b0);
			end
		end
		assign f7_out[127:64] = 64'd0;
	endgenerate

	wire fm0 = (fmt == 3'd0), fm1 = (fmt == 3'd1), fm6 = (fmt == 3'd6), fm7 = (fmt == 3'd7);
	wire fms = !(fm0 || fm1 || fm6 || fm7);
	wire m_f0_p0 = fm0 && (psl[1:0] == 2'd0);
	wire m_f0_p1 = fm0 && (psl[1:0] == 2'd1);
	wire m_f0_p2 = fm0 && !((psl[1:0] == 2'd0) || (psl[1:0] == 2'd1));
	/* Balanced 4-stage NAND/NOR mux tree (4 cmos3 for 7-way 1-hot select) */
	wire [127:0] n_0 = ~({128{m_f0_p0}} & f0_p0);
	wire [127:0] n_1 = ~({128{m_f0_p1}} & f0_p1);
	wire [127:0] n_2 = ~({128{m_f0_p2}} & f0_p2);
	wire [127:0] n_3 = ~({128{fm1}}     & f1_out);
	wire [127:0] n_4 = ~({128{fm6}}     & f6_out);
	wire [127:0] n_5 = ~({128{fm7}}     & f7_out);
	wire [127:0] p_s =   ({128{fms}}     & s0_w);
	wire [127:0] p_01 = ~(n_0 & n_1);
	wire [127:0] p_23 = ~(n_2 & n_3);
	wire [127:0] p_45 = ~(n_4 & n_5);
	wire [127:0] q_03 = ~(p_01 | p_23);
	wire [127:0] q_4s = ~(p_45 | p_s);
	assign avg_only = ~q_03 | p_45;
	always @(*) begin
		out_p = ~(q_03 & q_4s);
	end
	wire unused_psl2 = psl[2];
`else
	wire [191:0] csa_s_w, csa_c_w;
	wire [127:0] avg_w, s0_w;

	atg_blt_avg_s1 u_s1 (
		.fmt(fmt),
		.psl(psl),
		.in_s(in_s),
		.csa_s_out(csa_s_w),
		.csa_c_out(csa_c_w),
		.s0_only(s0_w)
	);

	atg_blt_avg_s2 u_s2 (
		.fmt(fmt),
		.psl(psl),
		.csa_s_in(csa_s_w),
		.csa_c_in(csa_c_w),
		.avg_only(avg_w)
	);

	assign avg_only = avg_w;
	assign s0_only = s0_w;

	always @(*) begin
		if (fmt != 3'd0 && fmt != 3'd1 && fmt != 3'd6 && fmt != 3'd7)
			out_p = s0_w;
		else
			out_p = avg_w;
	end
`endif
endmodule

`default_nettype wire
