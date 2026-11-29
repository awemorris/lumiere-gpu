/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_fp_hrnd: round a normalised magnitude m (bit 10 set), guard g,
 * sticky st, sign s and biased exponent e (10-bit signed) to fp16 under
 * rm (0 RNE, 1 RTZ, 2 RDN, 3 RUP, 4 RMM, others RNE); an overflow gives
 * infinity or the largest finite by rm, an underflow zero.
 * Combinational (LAT = 0).
 * See spec/library/fp/am_fp_hrnd.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_fp_hrnd #(
	/* verilator lint_off UNUSEDPARAM */
	parameter LAT = 0
	/* verilator lint_on UNUSEDPARAM */
) (
	input wire s,
	input wire signed [9:0] e,
	input wire [10:0] m,
	input wire g,
	input wire st,
	input wire [2:0] rm,
	output wire [15:0] h
);
	reg up;
	always @(*)
		case (rm)
		3'd1: up = 1'b0;
		3'd2: up = s && (g || st);
		3'd3: up = !s && (g || st);
		3'd4: up = g;
		default: up = g && (st || m[0]);
		endcase
`ifdef SYNTH_ASIC
	wire m_all1 = &m;
	wire m_carry = m_all1 && up;

	wire [2:0] g4;
	wire [3:0] p4;
	wire [10:0] inc_mask;
	assign p4[0] = 1'b1;
	assign g4[0] = &m[3:0];
	assign g4[1] = &m[7:4];
	assign g4[2] = &m[10:8];
	assign p4[1] = g4[0];
	assign p4[2] = g4[1] & g4[0];
	assign p4[3] = g4[2] & g4[1] & g4[0];
	assign inc_mask[3:0] = {&m[2:0], &m[1:0], m[0], 1'b1};
	assign inc_mask[7:4] = {p4[1] & (&m[6:4]), p4[1] & (&m[5:4]), p4[1] & m[4], p4[1]};
	assign inc_mask[10:8] = {p4[2] & (&m[9:8]), p4[2] & m[8], p4[2]};
	wire [10:0] m_p1 = m ^ inc_mask;

	wire [4:0] er_p1;
	wire er_p1_co;
	am_add #(.W(5)) u_er (.a(e[4:0]), .b(5'd1), .ci(1'b0), .s(er_p1), .co(er_p1_co));

	wire ovf_0 = !e[9] && (|e[8:5] || (&e[4:0]));
	wire udf_0 =  e[9] || (e[8:0] == 9'd0);
	wire ovf_1 = !e[9] && (|e[8:5] || (&e[4:1]));
	wire udf_1 =  e[9] && (e != 10'h3FF);
	wire ovf_inf = (rm == 3'd1 || (rm == 3'd2 && !s) || (rm == 3'd3 && s));

	wire ovf = m_carry ? ovf_1 : ovf_0;
	wire udf = m_carry ? udf_1 : udf_0;
	wire [4:0] er = m_carry ? er_p1 : e[4:0];
	wire [9:0] mr = m_carry ? 10'd0 : (up ? m_p1[9:0] : m[9:0]);

	assign h[15]   = s;
	assign h[14:10] = ovf ? (ovf_inf ? 5'h1E : 5'h1F) : udf ? 5'd0 : er;
	assign h[9:0]  = ovf ? {10{ovf_inf}} : udf ? 10'd0 : mr;

	wire unused_ok = &{1'b0, p4[3], m_p1[10], er_p1_co};
`else
	/* the rounded magnitude, the exponent + 1 when it carries */
	wire [11:0] mr0;
	wire signed [9:0] er;
	wire [1:0] carry_unused;
	am_add #(.W(12)) u_mr (.a({1'b0, m}), .b(12'd0), .ci(up), .s(mr0), .co(carry_unused[0]));
	am_add #(.W(10)) u_er (.a(e), .b(10'd0), .ci(mr0[11]), .s(er), .co(carry_unused[1]));
	wire [11:0] mr = mr0[11] ? {1'b0, mr0[11:1]} : mr0;
	assign h = er >= 10'sd31 ? (rm == 3'd1 || (rm == 3'd2 && !s) || (rm == 3'd3 && s) ? {s, 5'h1E, 10'h3FF} :
		{s, 5'h1F, 10'd0}) : er <= 10'sd0 ? {s, 15'd0} : {s, er[4:0], mr[9:0]};

	wire unused_ok = &{1'b0, mr[11:10], carry_unused};
`endif
endmodule

`default_nettype wire
