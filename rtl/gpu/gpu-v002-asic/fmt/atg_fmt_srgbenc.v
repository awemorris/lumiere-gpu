/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_fmt_srgbenc: the sRGB encoder of the ROP and the BLT: a linear fp32
 * colour component to the nearest 8-bit sRGB code (the code whose interval
 * of the sRGB EOTF holds it), by an 8-step binary search over the 255
 * thresholds of include/atg_srgb.vh (atg_srgb_thr: the smallest fp32 above
 * EOTF((c + 0.5) / 255)): the code is the count of thresholds <= x.  A
 * positive fp32 orders as its bits, so each step is an integer compare.
 * The step is a one-hot bit (2^7 down to 2^0) and below it the bits
 * under it: lo has no bit under the step, so lo + step - 1 is lo | below
 * and lo + step is lo | step (no adder, docs/style.md "Arithmetic").
 * NaN, negative values and -0 give 0; values >= 1 (and +infinity) 255.
 *
 * i_valid/i_ready: one component, taken in IDLE.  o_valid/o_ready: the
 * code, held until taken: o_valid comes 9 cycles after the accept (eight
 * steps), one component at a time.
 * spec/gpu/fmt/atg_fmt_srgbenc.md; mk/fmtmodel.py (srgb_encode) is the
 * reference.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_fmt_srgbenc (
	input wire clk,
	input wire rst_n,
	input wire i_valid,
	output wire i_ready,
	input wire [31:0] i_x,
	output wire o_valid,
	input wire o_ready,
	output wire [7:0] o_code
);
	`include "atg_srgb.vh"

	localparam [3:0]
		S_IDLE = 4'd0, S_C1 = 4'd1, S_C2 = 4'd2, S_C3 = 4'd3, S_C4 = 4'd4,
		S_C5   = 4'd5, S_C6 = 4'd6, S_C7 = 4'd7, S_C8 = 4'd8, S_OUT = 4'd9;

	function cmp_ge32;
		input [31:0] a;
		input [31:0] b;
		reg [15:0] gt0, eq0;
		reg [7:0] gt1, eq1;
		reg [3:0] gt2, eq2;
		reg [1:0] gt3, eq3;
		integer ci;
		begin
			for (ci = 0; ci < 16; ci = ci + 1) begin
				if (ci == 0) begin
					gt0[0] = (a[1:0] >= b[1:0]);
					eq0[0] = 1'b0;
				end else begin
					gt0[ci] = (a[2*ci +: 2] > b[2*ci +: 2]);
					eq0[ci] = (a[2*ci +: 2] == b[2*ci +: 2]);
				end
			end
			for (ci = 0; ci < 8; ci = ci + 1) begin
				gt1[ci] = gt0[2*ci+1] || (eq0[2*ci+1] && gt0[2*ci]);
				eq1[ci] = eq0[2*ci+1] && eq0[2*ci];
			end
			for (ci = 0; ci < 4; ci = ci + 1) begin
				gt2[ci] = gt1[2*ci+1] || (eq1[2*ci+1] && gt1[2*ci]);
				eq2[ci] = eq1[2*ci+1] && eq1[2*ci];
			end
			for (ci = 0; ci < 2; ci = ci + 1) begin
				gt3[ci] = gt2[2*ci+1] || (eq2[2*ci+1] && gt2[2*ci]);
				eq3[ci] = eq2[2*ci+1] && eq2[2*ci];
			end
			cmp_ge32 = gt3[1] || (eq3[1] && gt3[0]);
		end
	endfunction

	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] state;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] st_idle;
	(* keep = "true", equivalent_register_removal = "no" *) reg [12:0] st_c1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [11:4] st_c1_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] st_c3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] st_c2, st_c4, st_c5;
	(* keep = "true", equivalent_register_removal = "no" *) reg st_out;
	/* Replicated control & datapath FFs to keep FF and gate fanout <= 16 */
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_c2_mid, st_c4_mid, st_c6_mid;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_c2_lo, st_c4_lo, st_c2_hi, st_c4_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_c1_lo, st_c3_lo, st_c5_lo;
	(* keep = "true", equivalent_register_removal = "no" *) reg [30:0] x_pipe_0, x_pipe_1, x_pipe_2, x_pipe_3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] x_clamp_c1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] x_clamp_s0;
	(* keep = "true", equivalent_register_removal = "no" *) reg [11:0] x_clamp_p;
	(* keep = "true", equivalent_register_removal = "no" *) reg [30:0] x_mid_0, x_mid_1, x_mid_2, x_mid_3, x_mid_4, x_mid_5, x_mid_6, x_mid_7;
	(* keep = "true", equivalent_register_removal = "no" *) reg [30:0] x_lo_0, x_lo_1, x_lo_2, x_lo_3, x_lo_4, x_lo_5, x_lo_6, x_lo_7;
	(* keep = "true", equivalent_register_removal = "no" *) reg [30:0] x_hi_0, x_hi_1, x_hi_2, x_hi_3, x_hi_4, x_hi_5, x_hi_6, x_hi_7;
	(* keep = "true", equivalent_register_removal = "no" *) reg [30:0] x_c1_8, x_c1_9;
	(* keep = "true", equivalent_register_removal = "no" *) reg [6:0] b75_cmp_r [0:9];
	reg [7:0] lo;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:1] lo_mid [0:15];
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:3] lo_lo  [0:15];
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:3] lo_hi  [0:15];
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] t_mid_0, t_mid_1, t_mid_2, t_mid_3, t_mid_4, t_mid_5, t_mid_6, t_mid_7;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] t_lo_0, t_lo_1, t_lo_2, t_lo_3, t_lo_4, t_lo_5, t_lo_6, t_lo_7;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] t_hi_0, t_hi_1, t_hi_2, t_hi_3, t_hi_4, t_hi_5, t_hi_6, t_hi_7;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] rm6_q0 [0:15];
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] rm6_q1 [0:15];
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] rm6_q2 [0:15];
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] rm6_q3 [0:15];
	wire [1:0] rm6_d0 [0:15];
	wire [1:0] rm6_d1 [0:15];
	wire [1:0] rm6_d2 [0:15];
	wire [1:0] rm6_d3 [0:15];

	wire [6:0] b75_cmp_w = {
		cmp_ge32({1'b0, i_x[30:0]}, atg_srgb_thr(8'd223)),
		cmp_ge32({1'b0, i_x[30:0]}, atg_srgb_thr(8'd159)),
		cmp_ge32({1'b0, i_x[30:0]}, atg_srgb_thr(8'd95)),
		cmp_ge32({1'b0, i_x[30:0]}, atg_srgb_thr(8'd31)),
		cmp_ge32({1'b0, i_x[30:0]}, atg_srgb_thr(8'd191)),
		cmp_ge32({1'b0, i_x[30:0]}, atg_srgb_thr(8'd63)),
		cmp_ge32({1'b0, i_x[30:0]}, atg_srgb_thr(8'd127))
	};

	function [2:0] calc_b75_from_cmp;
		input [6:0] c;
		reg c127, c063, c191, c031, c095, c159, c223;
		begin
			c127 = c[0]; c063 = c[1]; c191 = c[2];
			c031 = c[3]; c095 = c[4]; c159 = c[5]; c223 = c[6];
			calc_b75_from_cmp = {c127, c127 ? c191 : c063,
				c127 ? (c191 ? c223 : c159) : (c063 ? c095 : c031)};
		end
	endfunction

	wire [2:0] b75_0 = x_clamp_c1[0] ? 3'd0 : calc_b75_from_cmp(b75_cmp_r[0]);
	wire [2:0] b75_1 = x_clamp_c1[0] ? 3'd0 : calc_b75_from_cmp(b75_cmp_r[1]);
	wire [2:0] b75_2 = x_clamp_c1[1] ? 3'd0 : calc_b75_from_cmp(b75_cmp_r[2]);
	wire [2:0] b75_3 = x_clamp_c1[1] ? 3'd0 : calc_b75_from_cmp(b75_cmp_r[3]);
	wire [2:0] b75_4 = x_clamp_c1[2] ? 3'd0 : calc_b75_from_cmp(b75_cmp_r[4]);
	wire [2:0] b75_5 = x_clamp_c1[2] ? 3'd0 : calc_b75_from_cmp(b75_cmp_r[5]);
	wire [2:0] b75_6 = x_clamp_c1[3] ? 3'd0 : calc_b75_from_cmp(b75_cmp_r[6]);
	wire [2:0] b75_7 = x_clamp_c1[3] ? 3'd0 : calc_b75_from_cmp(b75_cmp_r[7]);
	wire [2:0] b75_8 = x_clamp_c1[4] ? 3'd0 : calc_b75_from_cmp(b75_cmp_r[8]);
	wire [2:0] b75_9 = x_clamp_c1[4] ? 3'd0 : calc_b75_from_cmp(b75_cmp_r[9]);

	wire cmp_mid_0 = cmp_ge32({1'b0, x_mid_0}, t_mid_0);
	wire cmp_mid_1 = cmp_ge32({1'b0, x_mid_1}, t_mid_1);
	wire cmp_mid_2 = cmp_ge32({1'b0, x_mid_2}, t_mid_2);
	wire cmp_mid_3 = cmp_ge32({1'b0, x_mid_3}, t_mid_3);
	wire cmp_mid_4 = cmp_ge32({1'b0, x_mid_4}, t_mid_4);
	wire cmp_mid_5 = cmp_ge32({1'b0, x_mid_5}, t_mid_5);
	wire cmp_mid_6 = cmp_ge32({1'b0, x_mid_6}, t_mid_6);
	wire cmp_mid_7 = cmp_ge32({1'b0, x_mid_7}, t_mid_7);
	wire cmp_lo_0  = cmp_ge32({1'b0, x_lo_0},  t_lo_0);
	wire cmp_lo_1  = cmp_ge32({1'b0, x_lo_1},  t_lo_1);
	wire cmp_lo_2  = cmp_ge32({1'b0, x_lo_2},  t_lo_2);
	wire cmp_lo_3  = cmp_ge32({1'b0, x_lo_3},  t_lo_3);
	wire cmp_lo_4  = cmp_ge32({1'b0, x_lo_4},  t_lo_4);
	wire cmp_lo_5  = cmp_ge32({1'b0, x_lo_5},  t_lo_5);
	wire cmp_lo_6  = cmp_ge32({1'b0, x_lo_6},  t_lo_6);
	wire cmp_lo_7  = cmp_ge32({1'b0, x_lo_7},  t_lo_7);
	wire cmp_hi_0  = cmp_ge32({1'b0, x_hi_0},  t_hi_0);
	wire cmp_hi_1  = cmp_ge32({1'b0, x_hi_1},  t_hi_1);
	wire cmp_hi_2  = cmp_ge32({1'b0, x_hi_2},  t_hi_2);
	wire cmp_hi_3  = cmp_ge32({1'b0, x_hi_3},  t_hi_3);
	wire cmp_hi_4  = cmp_ge32({1'b0, x_hi_4},  t_hi_4);
	wire cmp_hi_5  = cmp_ge32({1'b0, x_hi_5},  t_hi_5);
	wire cmp_hi_6  = cmp_ge32({1'b0, x_hi_6},  t_hi_6);
	wire cmp_hi_7  = cmp_ge32({1'b0, x_hi_7},  t_hi_7);

	wire nan = i_x[30:23] == 8'hFF && i_x[22:0] != 23'd0;
	wire x_clamp_w = i_x[31] || nan;
	wire [30:0] xp0_clean = {x_clamp_p[1]  ? 15'd0 : x_pipe_0[30:16], x_clamp_p[0]  ? 16'd0 : x_pipe_0[15:0]};
	wire [30:0] xp1_clean = {x_clamp_p[3]  ? 15'd0 : x_pipe_0[30:16], x_clamp_p[2]  ? 16'd0 : x_pipe_0[15:0]};
	wire [30:0] xp2_clean = {x_clamp_p[5]  ? 15'd0 : x_pipe_1[30:16], x_clamp_p[4]  ? 16'd0 : x_pipe_1[15:0]};
	wire [30:0] xp3_clean = {x_clamp_p[7]  ? 15'd0 : x_pipe_1[30:16], x_clamp_p[6]  ? 16'd0 : x_pipe_1[15:0]};
	wire [30:0] xp4_clean = {x_clamp_p[9]  ? 15'd0 : x_pipe_2[30:16], x_clamp_p[8]  ? 16'd0 : x_pipe_2[15:0]};
	wire [30:0] xp5_clean = {x_clamp_p[11] ? 15'd0 : x_pipe_3[30:16], x_clamp_p[10] ? 16'd0 : x_pipe_3[15:0]};

	assign i_ready = state == S_IDLE;
	assign o_valid = state == S_OUT;
	assign o_code = lo;

	wire [31:0] thr_mid_w;
	wire [31:0] thr_lo_w;
	wire [31:0] thr_hi_w;
	wire [15:0] en_t_mid;
	wire [15:0] en_t_lo, en_t_hi;

	genvar gm;
	generate
	for (gm = 0; gm < 16; gm = gm + 1) begin : g_rom_slices
		wire [31:0] rm2 = atg_srgb_thr({lo_mid[gm][7:5], 5'b01111});
		wire [31:0] rm4 = atg_srgb_thr({lo_mid[gm][7:3], 3'b011});
		wire [31:0] rm6_v0 = atg_srgb_thr({lo_mid[gm][7:3], 3'b000});
		wire [31:0] rm6_v1 = atg_srgb_thr({lo_mid[gm][7:3], 3'b010});
		wire [31:0] rm6_v2 = atg_srgb_thr({lo_mid[gm][7:3], 3'b100});
		wire [31:0] rm6_v3 = atg_srgb_thr({lo_mid[gm][7:3], 3'b110});
		assign rm6_d0[gm] = rm6_v0[2*gm +: 2];
		assign rm6_d1[gm] = rm6_v1[2*gm +: 2];
		assign rm6_d2[gm] = rm6_v2[2*gm +: 2];
		assign rm6_d3[gm] = rm6_v3[2*gm +: 2];
		wire [1:0] rm6_mux = (lo_mid[gm][2:1] == 2'd0) ? rm6_q0[gm] :
		                     (lo_mid[gm][2:1] == 2'd1) ? rm6_q1[gm] :
		                     (lo_mid[gm][2:1] == 2'd2) ? rm6_q2[gm] : rm6_q3[gm];
		assign thr_mid_w[2*gm +: 2] = st_c2_mid[gm] ? rm2[2*gm +: 2] :
		                              st_c4_mid[gm] ? rm4[2*gm +: 2] : rm6_mux;
		assign en_t_mid[gm] = st_c2_mid[gm] || st_c4_mid[gm] || st_c6_mid[gm];

		wire [31:0] rl2 = atg_srgb_thr({lo_lo[gm][7:5], 5'b00111});
		wire [31:0] rl4 = atg_srgb_thr({lo_lo[gm][7:3], 3'b001});
		assign thr_lo_w[2*gm +: 2] = st_c2_lo[gm] ? rl2[2*gm +: 2] : rl4[2*gm +: 2];
		assign en_t_lo[gm] = st_c2_lo[gm] || st_c4_lo[gm];

		wire [31:0] rh2 = atg_srgb_thr({lo_hi[gm][7:5], 5'b10111});
		wire [31:0] rh4 = atg_srgb_thr({lo_hi[gm][7:3], 3'b101});
		assign thr_hi_w[2*gm +: 2] = st_c2_hi[gm] ? rh2[2*gm +: 2] : rh4[2*gm +: 2];
		assign en_t_hi[gm] = st_c2_hi[gm] || st_c4_hi[gm];
	end
	endgenerate

	wire [1:0] b43_0 = {cmp_mid_0, cmp_mid_0 ? cmp_hi_0 : cmp_lo_0};
	wire [1:0] b43_1 = {cmp_mid_1, cmp_mid_1 ? cmp_hi_1 : cmp_lo_1};
	wire [1:0] b43_2 = {cmp_mid_2, cmp_mid_2 ? cmp_hi_2 : cmp_lo_2};
	wire [1:0] b43_3 = {cmp_mid_3, cmp_mid_3 ? cmp_hi_3 : cmp_lo_3};
	wire [1:0] b43_4 = {cmp_mid_4, cmp_mid_4 ? cmp_hi_4 : cmp_lo_4};
	wire [1:0] b43_5 = {cmp_mid_5, cmp_mid_5 ? cmp_hi_5 : cmp_lo_5};
	wire [1:0] b43_6 = {cmp_mid_6, cmp_mid_6 ? cmp_hi_6 : cmp_lo_6};
	wire [1:0] b43_7 = {cmp_mid_7, cmp_mid_7 ? cmp_hi_7 : cmp_lo_7};
	wire [1:0] b21_0 = {cmp_mid_4, cmp_mid_4 ? cmp_hi_4 : cmp_lo_4};
	wire [1:0] b21_1 = {cmp_mid_5, cmp_mid_5 ? cmp_hi_5 : cmp_lo_5};
	wire [1:0] b21_2 = {cmp_mid_6, cmp_mid_6 ? cmp_hi_6 : cmp_lo_6};
	wire [1:0] b21_3 = {cmp_mid_7, cmp_mid_7 ? cmp_hi_7 : cmp_lo_7};
	wire [1:0] b21_4 = {cmp_mid_3, cmp_mid_3 ? cmp_hi_3 : cmp_lo_3};

	integer si;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			state <= S_IDLE;
			st_idle <= 5'h1F;
			st_c1 <= 13'd0; st_c1_b <= 8'd0; st_c2 <= 2'd0; st_c3 <= 4'd0; st_c4 <= 2'd0; st_c5 <= 2'd0; st_out <= 1'b0;
			st_c2_mid <= 16'd0; st_c4_mid <= 16'd0; st_c6_mid <= 16'd0;
			st_c2_lo <= 16'd0; st_c4_lo <= 16'd0; st_c2_hi <= 16'd0; st_c4_hi <= 16'd0;
			st_c1_lo <= 16'd0; st_c3_lo <= 16'd0; st_c5_lo <= 16'd0;
			x_pipe_0 <= 31'd0; x_pipe_1 <= 31'd0; x_pipe_2 <= 31'd0; x_pipe_3 <= 31'd0;
			x_clamp_c1 <= 5'd0; x_clamp_s0 <= 3'd0;
			x_clamp_p <= 12'd0;
			x_mid_0 <= 31'd0; x_mid_1 <= 31'd0; x_mid_2 <= 31'd0; x_mid_3 <= 31'd0;
			x_mid_4 <= 31'd0; x_mid_5 <= 31'd0; x_mid_6 <= 31'd0; x_mid_7 <= 31'd0;
			x_lo_0  <= 31'd0; x_lo_1  <= 31'd0; x_lo_2  <= 31'd0; x_lo_3  <= 31'd0;
			x_lo_4  <= 31'd0; x_lo_5  <= 31'd0; x_lo_6  <= 31'd0; x_lo_7  <= 31'd0;
			x_hi_0  <= 31'd0; x_hi_1  <= 31'd0; x_hi_2  <= 31'd0; x_hi_3  <= 31'd0;
			x_hi_4  <= 31'd0; x_hi_5  <= 31'd0; x_hi_6  <= 31'd0; x_hi_7  <= 31'd0;
			x_c1_8  <= 31'd0; x_c1_9  <= 31'd0;
			for (si = 0; si < 10; si = si + 1)
				b75_cmp_r[si] <= 7'd0;
			lo <= 8'd0;
			for (si = 0; si < 16; si = si + 1) begin
				lo_mid[si] <= 7'd0;
				lo_lo[si]  <= 5'd0;
				lo_hi[si]  <= 5'd0;
			end
			t_mid_0 <= 32'd0; t_mid_1 <= 32'd0; t_mid_2 <= 32'd0; t_mid_3 <= 32'd0;
			t_mid_4 <= 32'd0; t_mid_5 <= 32'd0; t_mid_6 <= 32'd0; t_mid_7 <= 32'd0;
			t_lo_0  <= 32'd0; t_lo_1  <= 32'd0; t_lo_2  <= 32'd0; t_lo_3  <= 32'd0;
			t_lo_4  <= 32'd0; t_lo_5  <= 32'd0; t_lo_6  <= 32'd0; t_lo_7  <= 32'd0;
			t_hi_0  <= 32'd0; t_hi_1  <= 32'd0; t_hi_2  <= 32'd0; t_hi_3  <= 32'd0;
			t_hi_4  <= 32'd0; t_hi_5  <= 32'd0; t_hi_6  <= 32'd0; t_hi_7  <= 32'd0;
			for (si = 0; si < 16; si = si + 1) begin
				rm6_q0[si] <= 2'd0; rm6_q1[si] <= 2'd0;
				rm6_q2[si] <= 2'd0; rm6_q3[si] <= 2'd0;
			end
		end else begin
			st_idle <= 5'd0;
			st_c1 <= 13'd0; st_c1_b <= 8'd0; st_c2 <= 2'd0; st_c3 <= 4'd0; st_c4 <= 2'd0; st_c5 <= 2'd0; st_out <= 1'b0;
			st_c2_mid <= 16'd0; st_c4_mid <= 16'd0; st_c6_mid <= 16'd0;
			st_c2_lo <= 16'd0; st_c4_lo <= 16'd0; st_c2_hi <= 16'd0; st_c4_hi <= 16'd0;
			st_c1_lo <= 16'd0; st_c3_lo <= 16'd0; st_c5_lo <= 16'd0;

			/* Unconditional stage-C1 capture during S_IDLE; frozen in x_pipe on S_C1 */
			x_c1_8 <= i_x[30:0]; x_c1_9 <= i_x[30:0];
			for (si = 0; si < 10; si = si + 1)
				b75_cmp_r[si] <= b75_cmp_w;
			x_clamp_c1 <= {5{x_clamp_w}};
			x_clamp_s0 <= {3{x_clamp_w}};
			if (st_c1[4])   x_pipe_0[7:0]   <= x_c1_9[7:0];
			if (st_c1_b[4]) x_pipe_0[15:8]  <= x_c1_9[15:8];
			if (st_c1[5])   x_pipe_0[23:16] <= x_c1_9[23:16];
			if (st_c1_b[5]) x_pipe_0[30:24] <= x_c1_9[30:24];
			if (st_c1[6])   x_pipe_1[7:0]   <= x_c1_9[7:0];
			if (st_c1_b[6]) x_pipe_1[15:8]  <= x_c1_9[15:8];
			if (st_c1[7])   x_pipe_1[23:16] <= x_c1_9[23:16];
			if (st_c1_b[7]) x_pipe_1[30:24] <= x_c1_9[30:24];
			if (st_c1[8])   x_pipe_2[7:0]   <= x_c1_8[7:0];
			if (st_c1_b[8]) x_pipe_2[15:8]  <= x_c1_8[15:8];
			if (st_c1[9])   x_pipe_2[23:16] <= x_c1_8[23:16];
			if (st_c1_b[9]) x_pipe_2[30:24] <= x_c1_8[30:24];
			if (st_c1[10])   x_pipe_3[7:0]   <= x_c1_8[7:0];
			if (st_c1_b[10]) x_pipe_3[15:8]  <= x_c1_8[15:8];
			if (st_c1[11])   x_pipe_3[23:16] <= x_c1_8[23:16];
			if (st_c1_b[11]) x_pipe_3[30:24] <= x_c1_8[30:24];
			if (st_c1[12]) x_clamp_p <= {4{x_clamp_s0}};

			/* x_pipe freezes on leaving S_IDLE, so x_mid/lo/hi sample cleanly every cycle */
			x_mid_0 <= xp0_clean; x_mid_1 <= xp0_clean; x_mid_2 <= xp0_clean; x_mid_3 <= xp0_clean;
			x_mid_4 <= xp1_clean; x_mid_5 <= xp1_clean; x_mid_6 <= xp1_clean; x_mid_7 <= xp1_clean;
			x_lo_0  <= xp2_clean; x_lo_1  <= xp2_clean; x_lo_2  <= xp2_clean; x_lo_3  <= xp2_clean;
			x_lo_4  <= xp3_clean; x_lo_5  <= xp3_clean; x_lo_6  <= xp3_clean; x_lo_7  <= xp3_clean;
			x_hi_0  <= xp4_clean; x_hi_1  <= xp4_clean; x_hi_2  <= xp4_clean; x_hi_3  <= xp4_clean;
			x_hi_4  <= xp5_clean; x_hi_5  <= xp5_clean; x_hi_6  <= xp5_clean; x_hi_7  <= xp5_clean;

			for (si = 0; si < 16; si = si + 1) begin
				rm6_q0[si] <= rm6_d0[si];
				rm6_q1[si] <= rm6_d1[si];
				rm6_q2[si] <= rm6_d2[si];
				rm6_q3[si] <= rm6_d3[si];
				if (en_t_mid[si]) begin
					t_mid_0[2*si +: 2] <= thr_mid_w[2*si +: 2];
					t_mid_1[2*si +: 2] <= thr_mid_w[2*si +: 2];
					t_mid_2[2*si +: 2] <= thr_mid_w[2*si +: 2];
					t_mid_3[2*si +: 2] <= thr_mid_w[2*si +: 2];
					t_mid_4[2*si +: 2] <= thr_mid_w[2*si +: 2];
					t_mid_5[2*si +: 2] <= thr_mid_w[2*si +: 2];
					t_mid_6[2*si +: 2] <= thr_mid_w[2*si +: 2];
					t_mid_7[2*si +: 2] <= thr_mid_w[2*si +: 2];
				end
				if (en_t_lo[si]) begin
					t_lo_0[2*si +: 2] <= thr_lo_w[2*si +: 2];
					t_lo_1[2*si +: 2] <= thr_lo_w[2*si +: 2];
					t_lo_2[2*si +: 2] <= thr_lo_w[2*si +: 2];
					t_lo_3[2*si +: 2] <= thr_lo_w[2*si +: 2];
					t_lo_4[2*si +: 2] <= thr_lo_w[2*si +: 2];
					t_lo_5[2*si +: 2] <= thr_lo_w[2*si +: 2];
					t_lo_6[2*si +: 2] <= thr_lo_w[2*si +: 2];
					t_lo_7[2*si +: 2] <= thr_lo_w[2*si +: 2];
				end
				if (en_t_hi[si]) begin
					t_hi_0[2*si +: 2] <= thr_hi_w[2*si +: 2];
					t_hi_1[2*si +: 2] <= thr_hi_w[2*si +: 2];
					t_hi_2[2*si +: 2] <= thr_hi_w[2*si +: 2];
					t_hi_3[2*si +: 2] <= thr_hi_w[2*si +: 2];
					t_hi_4[2*si +: 2] <= thr_hi_w[2*si +: 2];
					t_hi_5[2*si +: 2] <= thr_hi_w[2*si +: 2];
					t_hi_6[2*si +: 2] <= thr_hi_w[2*si +: 2];
					t_hi_7[2*si +: 2] <= thr_hi_w[2*si +: 2];
				end
				if (st_c1_lo[si]) begin
					lo_mid[si][7:5] <= (si < 5) ? b75_0 : (si < 10) ? b75_1 : (si < 15) ? b75_2 : b75_3;
					lo_lo[si][7:5]  <= (si < 4) ? b75_3 : (si < 9)  ? b75_4 : (si < 14) ? b75_5 : b75_6;
					lo_hi[si][7:5]  <= (si < 3) ? b75_6 : (si < 8)  ? b75_7 : (si < 13) ? b75_8 : b75_9;
				end
				if (st_c3_lo[si]) begin
					lo_mid[si][4:3] <= (si < 6)  ? b43_0 : (si < 12) ? b43_1 : b43_2;
					lo_lo[si][4:3]  <= (si < 3)  ? b43_2 : (si < 10) ? b43_3 : b43_4;
					lo_hi[si][4:3]  <= (si < 7)  ? b43_5 : (si < 14) ? b43_6 : b43_7;
				end
				if (st_c5_lo[si]) begin
					lo_mid[si][2:1] <= (si < 4) ? b21_0 : (si < 8) ? b21_1 : (si < 12) ? b21_2 : b21_3;
				end
			end

			if (st_idle[0]) begin
				if (i_valid) begin
					st_c1[5:0] <= 6'h3F;
					st_c1_b[5:4] <= 2'h3;
					state <= S_C1;
				end
			end
			if (st_idle[1] && i_valid) begin
				st_c1[12:6] <= 7'h7F;
				st_c1_b[11:6] <= 6'h3F;
			end
			if (st_idle[2]) begin
				if (i_valid) lo <= 8'd0;
				else         st_idle <= 5'h1F;
			end
			if (st_idle[3] && i_valid)  st_c1_lo[7:0]  <= 8'hFF;
			if (st_idle[4] && i_valid)  st_c1_lo[15:8] <= 8'hFF;

			if (st_c1[0]) begin
				lo[7:5] <= b75_9;
				st_c2 <= 2'h3;
				state <= S_C2;
			end
			if (st_c1[1]) st_c2_mid <= 16'hFFFF;
			if (st_c1[2]) st_c2_lo  <= 16'hFFFF;
			if (st_c1[3]) st_c2_hi  <= 16'hFFFF;

			if (st_c2[0]) begin
				st_c3 <= 4'hF;
				state <= S_C3;
			end
			if (st_c2[1]) st_c3_lo <= 16'hFFFF;

			if (st_c3[0]) begin
				lo[4:3] <= b43_7;
				st_c4 <= 2'h3;
				state <= S_C4;
			end
			if (st_c3[1]) st_c4_mid <= 16'hFFFF;
			if (st_c3[2]) st_c4_lo  <= 16'hFFFF;
			if (st_c3[3]) st_c4_hi  <= 16'hFFFF;

			if (st_c4[0]) begin
				st_c5 <= 2'h3;
				state <= S_C5;
			end
			if (st_c4[1]) st_c5_lo <= 16'hFFFF;

			if (st_c5[0]) begin
				lo[2:1] <= b21_4;
				state <= S_C6;
			end
			if (st_c5[1]) st_c6_mid <= 16'hFFFF;

			case (state)
			S_C6: state <= S_C7;
			S_C7: state <= S_C8;
			S_C8: begin
				lo[0] <= cmp_mid_7;
				st_out <= 1'b1;
				state <= S_OUT;
			end
			S_OUT: ;
			default: ;
			endcase
			if (st_out) begin
				if (o_ready) begin
					st_idle <= 5'h1F;
					state <= S_IDLE;
				end else begin
					st_out <= 1'b1;
				end
			end
			if (state != S_IDLE && state != S_C1 && state != S_C2 && state != S_C3 &&
			    state != S_C4 && state != S_C5 && state != S_C6 && state != S_C7 &&
			    state != S_C8 && state != S_OUT) begin
				state <= S_IDLE;
			end
		end
	end
endmodule

`default_nettype wire
