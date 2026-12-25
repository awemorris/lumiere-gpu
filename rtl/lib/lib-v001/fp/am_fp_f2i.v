/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_fp_f2i: fcvt.w.s / fcvt.wu.s (uns) of the flushed x from its
 * rounded integer n (am_fp_rint, shared with fround in atg_su_fpu):
 * RISC-V saturation, NaN as +inf, negatives to unsigned give 0.
 * Supports LAT = 0 (combinational) and LAT = 1 (pipelined).
 * See spec/library/fp/am_fp_f2i.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_fp_f2i #(
	parameter LAT = 0
) (
	/* verilator lint_off UNUSEDSIGNAL */
	input wire clk,
	input wire rst_n,
	input wire en,
	/* verilator lint_on UNUSEDSIGNAL */
	input wire [31:0] x,
	input wire [24:0] n,
	input wire uns,
	output wire [31:0] r
);
	wire nan = x[30:23] == 8'hFF && x[22:0] != 0;
	wire s = x[31] && !nan;
	wire big = x[30:23] >= 8'd159;

`ifdef SYNTH_ASIC
	/* When 150 <= e < 159, shift left = e - 150 in 0..8 -> sh[3:0] = e[3:0] - 6 */
	wire [3:0] sh4;
	wire carry_unused_sh;
	am_sub #(.W(4)) u_sh4 (.a(x[26:23]), .b(4'd6), .bi(1'b0), .d(sh4), .bo(carry_unused_sh));

	wire [34:0] sig32_pad = {8'd0, 1'b1, x[22:0], 3'b000};
	wire [31:0] mw_lo, mw;
	genvar gf;
	generate
		for (gf = 0; gf < 32; gf = gf + 1) begin : g_mw_lo
			wire b0 = sig32_pad[gf + 3];
			wire b1 = sig32_pad[gf + 2];
			wire b2 = sig32_pad[gf + 1];
			wire b3 = sig32_pad[gf];
			assign mw_lo[gf] = sh4[1] ? (sh4[0] ? b3 : b2) : (sh4[0] ? b1 : b0);
		end
		wire [39:0] mw_lo_pad = {mw_lo, 8'd0};
		for (gf = 0; gf < 32; gf = gf + 1) begin : g_mw_hi
			wire c0 = mw_lo_pad[gf + 8];
			wire c4 = mw_lo_pad[gf + 4];
			wire c8 = mw_lo_pad[gf];
			assign mw[gf] = sh4[3] ? c8 : (sh4[2] ? c4 : c0);
		end
	endgenerate
	wire ge150_a = x[30:23] >= 8'd150;
	wire ge150_b = x[30:23] >= 8'd150;
	wire ge150_c = x[30:23] >= 8'd150;
	wire ge151_d = x[30:23] >= 8'd151;
	wire [31:0] mag = {
		ge151_d ? mw[31:24] : {7'd0, n[24]},
		ge150_c ? mw[23:16] : n[23:16],
		ge150_b ? mw[15:8]  : n[15:8],
		ge150_a ? mw[7:0]   : n[7:0]
	};
`else
	/* e >= 150: the significand shifted left by e - 150 (0..8 when not
	 * big; the low 5 bits of the difference are e[4:0] - 22) */
	wire [4:0] sh;
	wire [31:0] mw;
	wire [0:0] carry_unused_sh;
	am_sub #(.W(5)) u_sh (.a(x[27:23]), .b(5'd22), .bi(1'b0), .d(sh), .bo(carry_unused_sh[0]));
	am_shift #(.W(32), .SW(5), .DIR(2)) u_mw (.a({8'd0, 1'b1, x[22:0]}), .amt(sh), .left(1'b1), .arith(1'b0), .y(mw));
	wire [31:0] mag = x[30:23] >= 8'd150 ? mw : {7'd0, n};
`endif

	generate
	if (LAT == 0) begin : g_lat0
`ifdef SYNTH_ASIC
		/* Parallel prefix two's complement (~mag + 1) with fanout <= 8 per slice */
		wire [7:0] inv_g4;
		wire [8:0] inv_p4;
		wire [31:0] inv_m = ~mag;
		wire [31:0] neg_mask, neg;
		assign inv_p4[0] = 1'b1;
		genvar gi0;
		for (gi0 = 0; gi0 < 8; gi0 = gi0 + 1) begin : g_neg0
			assign inv_g4[gi0] = &inv_m[gi0*4 +: 4];
			assign inv_p4[gi0 + 1] = &inv_g4[gi0:0];
			assign neg_mask[gi0*4 + 0] = inv_p4[gi0];
			assign neg_mask[gi0*4 + 1] = inv_p4[gi0] & inv_m[gi0*4 + 0];
			assign neg_mask[gi0*4 + 2] = inv_p4[gi0] & (&inv_m[gi0*4 + 1 : gi0*4 + 0]);
			assign neg_mask[gi0*4 + 3] = inv_p4[gi0] & (&inv_m[gi0*4 + 2 : gi0*4 + 0]);
		end
		assign neg = inv_m ^ neg_mask;
		wire [31:0] mag_or_neg = s ? neg : mag;
		wire signed_ovf = big || (!s && mag[31]) || (s && mag[31] && (|mag[30:0]));
		wire is_sat = uns ? (s || big) : signed_ovf;
		wire [31:0] sat_v = uns ? (s ? 32'd0 : 32'hFFFFFFFF) : (s ? 32'h80000000 : 32'h7FFFFFFF);
		assign r = is_sat ? sat_v : mag_or_neg;
		wire unused_ok0 = &{1'b0, carry_unused_sh, inv_p4[8]};
`else
		wire [31:0] neg;
		wire [0:0] carry_unused_neg;
		am_sub #(.W(32)) u_neg (.a(32'd0), .b(mag), .bi(1'b0), .d(neg), .bo(carry_unused_neg[0]));
		assign r = uns ? (s ? 32'd0 : big ? 32'hFFFFFFFF : mag) :
			big || (!s && mag[31]) || (s && mag > 32'h80000000) ? (s ? 32'h80000000 : 32'h7FFFFFFF) :
			s ? neg : mag;
		wire unused_ok0 = &{1'b0, carry_unused_sh, carry_unused_neg};
`endif
	end else begin : g_lat1
`ifdef SYNTH_ASIC
		reg [31:0] mag_r;
		(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] s_v, is_sat_v;
		(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] not_s_v;
		(* keep = "true", equivalent_register_removal = "no" *) reg sat31_r;

		wire signed_ovf_w = big || ((x[30:23] == 8'd158) && (!s || (|x[22:0])));
		wire is_sat_w = uns ? (s || big) : signed_ovf_w;

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				mag_r    <= 32'd0;
				s_v      <= 5'd0;
				is_sat_v <= 5'd0;
				not_s_v  <= 4'd0;
				sat31_r  <= 1'b0;
			end else if (en) begin
				mag_r    <= mag;
				s_v      <= {5{s}};
				is_sat_v <= {5{is_sat_w}};
				not_s_v  <= {4{!s}};
				sat31_r  <= uns ^ s;
			end
		end

		/* Parallel prefix ~mag_r + 1 (<= 8 cmos3, low fanout) */
		wire [7:0]  inv_g4;
		wire [8:0]  inv_p4;
		wire [31:0] inv_m = ~mag_r;
		wire [31:0] neg_mask, neg;
		assign inv_p4[0] = 1'b1;
		genvar gi1;
		for (gi1 = 0; gi1 < 8; gi1 = gi1 + 1) begin : g_neg1
			assign inv_g4[gi1] = &inv_m[gi1*4 +: 4];
			assign inv_p4[gi1 + 1] = &inv_g4[gi1:0];
			assign neg_mask[gi1*4 + 0] = inv_p4[gi1];
			assign neg_mask[gi1*4 + 1] = inv_p4[gi1] & inv_m[gi1*4 + 0];
			assign neg_mask[gi1*4 + 2] = inv_p4[gi1] & (&inv_m[gi1*4 + 1 : gi1*4 + 0]);
			assign neg_mask[gi1*4 + 3] = inv_p4[gi1] & (&inv_m[gi1*4 + 2 : gi1*4 + 0]);
		end
		assign neg = inv_m ^ neg_mask;

		wire [31:0] base_r = {
			s_v[4] ? neg[31:25] : mag_r[31:25],
			s_v[3] ? neg[24:18] : mag_r[24:18],
			s_v[2] ? neg[17:12] : mag_r[17:12],
			s_v[1] ? neg[11:6]  : mag_r[11:6],
			s_v[0] ? neg[5:0]   : mag_r[5:0]
		};
		wire [31:0] sat_val = {
			sat31_r, {6{not_s_v[3]}},
			{7{not_s_v[3]}},
			{6{not_s_v[2]}},
			{6{not_s_v[1]}},
			{6{not_s_v[0]}}
		};
		assign r = {
			is_sat_v[4] ? sat_val[31:25] : base_r[31:25],
			is_sat_v[3] ? sat_val[24:18] : base_r[24:18],
			is_sat_v[2] ? sat_val[17:12] : base_r[17:12],
			is_sat_v[1] ? sat_val[11:6]  : base_r[11:6],
			is_sat_v[0] ? sat_val[5:0]   : base_r[5:0]
		};
		wire unused_ok1 = &{1'b0, carry_unused_sh, inv_p4[8]};
`else
		reg [31:0] mag_r;
		reg        s_r;
		reg        big_r;
		reg        uns_r;

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				mag_r <= 32'd0;
				s_r   <= 1'b0;
				big_r <= 1'b0;
				uns_r <= 1'b0;
			end else if (en) begin
				mag_r <= mag;
				s_r   <= s;
				big_r <= big;
				uns_r <= uns;
			end
		end

		wire [31:0] neg;
		wire [0:0] carry_unused_neg;
		am_sub #(.W(32)) u_neg (.a(32'd0), .b(mag_r), .bi(1'b0), .d(neg), .bo(carry_unused_neg[0]));
		assign r = uns_r ? (s_r ? 32'd0 : big_r ? 32'hFFFFFFFF : mag_r) :
			big_r || (!s_r && mag_r[31]) || (s_r && mag_r > 32'h80000000) ? (s_r ? 32'h80000000 : 32'h7FFFFFFF) :
			s_r ? neg : mag_r;
		wire unused_ok1 = &{1'b0, carry_unused_sh, carry_unused_neg};
`endif
	end
	endgenerate
endmodule

`default_nettype wire
