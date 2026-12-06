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
		S_IDLE = 4'd0, S_C1 = 4'd1, S_C1B = 4'd2, S_C2 = 4'd3, S_C3 = 4'd4,
		S_C4   = 4'd5, S_C5 = 4'd6, S_C6  = 4'd7, S_C8 = 4'd8, S_OUT = 4'd9;

	function cmp_ge32;
		input [31:0] a;
		input [31:0] b;
		reg [3:0] gt, eq;
		begin
			gt[3] = a[31:24] > b[31:24]; eq[3] = (a[31:24] == b[31:24]);
			gt[2] = a[23:16] > b[23:16]; eq[2] = (a[23:16] == b[23:16]);
			gt[1] = a[15:8]  > b[15:8];  eq[1] = (a[15:8]  == b[15:8]);
			gt[0] = a[7:0]   >= b[7:0];  eq[0] = 1'b0;
			cmp_ge32 = gt[3] || (eq[3] && (gt[2] || (eq[2] && (gt[1] || (eq[1] && gt[0])))));
		end
	endfunction

`ifdef SYNTH_KINTEX7
	wire iv_a, iv_b;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_iva (.I0(i_valid), .O(iv_a));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ivb (.I0(i_valid), .O(iv_b));
`else
	wire iv_a = i_valid;
	wire iv_b = i_valid;
`endif

	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] state;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] st_idle;
	(* dont_touch = "true", keep = "true", equivalent_register_removal = "no" *) reg [28:0] st_c1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] st_c1b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] st_c3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] st_c2, st_c4, st_c5;
	(* keep = "true", equivalent_register_removal = "no" *) reg st_out;
	/* Replicated control & datapath FFs to keep FF and gate fanout <= 16 */
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_c2_mid, st_c4_mid, st_c6_mid;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_c2_lo, st_c4_lo, st_c2_hi, st_c4_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_c1b_lo_a, st_c1b_lo_b, st_c3_lo, st_c5_lo;
	(* keep = "true", equivalent_register_removal = "no" *) reg [30:0] x_pipe_0, x_pipe_1, x_pipe_2, x_pipe_3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [11:0] x_clamp_c1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] x_clamp_s0;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] x_clamp_p_mid, x_clamp_p_lo, x_clamp_p_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [30:0] x_mid_0, x_mid_1, x_mid_2, x_mid_3, x_mid_4, x_mid_5, x_mid_6, x_mid_7;
	(* keep = "true", equivalent_register_removal = "no" *) reg [30:0] x_lo_0, x_lo_1, x_lo_2, x_lo_3, x_lo_4, x_lo_5, x_lo_6, x_lo_7;
	(* keep = "true", equivalent_register_removal = "no" *) reg [30:0] x_hi_0, x_hi_1, x_hi_2, x_hi_3, x_hi_4, x_hi_5, x_hi_6, x_hi_7;
	(* keep = "true", equivalent_register_removal = "no" *) reg [30:0] x_c1_0, x_c1_1, x_c1_2, x_c1_3, x_c1_4, x_c1_5, x_c1_6, x_c1_7, x_c1_8;
	(* dont_touch = "true", keep = "true", equivalent_register_removal = "no" *) reg [11:0] c127_r, c063_r, c191_r, c031_r, c095_r, c159_r, c223_r;
	reg [7:0] lo;
	(* dont_touch = "true", keep = "true", equivalent_register_removal = "no" *) reg [7:5] lo_mid_2  [0:15];
	(* dont_touch = "true", keep = "true", equivalent_register_removal = "no" *) reg [7:3] lo_mid_4a [0:15];
	(* dont_touch = "true", keep = "true", equivalent_register_removal = "no" *) reg [7:3] lo_mid_4b [0:15];
	(* dont_touch = "true", keep = "true", equivalent_register_removal = "no" *) reg [7:1] lo_mid_6  [0:15];
	(* dont_touch = "true", keep = "true", equivalent_register_removal = "no" *) reg [7:5] lo_lo_2   [0:15];
	(* dont_touch = "true", keep = "true", equivalent_register_removal = "no" *) reg [7:3] lo_lo_4a  [0:15];
	(* dont_touch = "true", keep = "true", equivalent_register_removal = "no" *) reg [7:3] lo_lo_4b  [0:15];
	(* dont_touch = "true", keep = "true", equivalent_register_removal = "no" *) reg [7:5] lo_hi_2   [0:15];
	(* dont_touch = "true", keep = "true", equivalent_register_removal = "no" *) reg [7:3] lo_hi_4a  [0:15];
	(* dont_touch = "true", keep = "true", equivalent_register_removal = "no" *) reg [7:3] lo_hi_4b  [0:15];
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] t_mid_0, t_mid_1, t_mid_2, t_mid_3, t_mid_4, t_mid_5, t_mid_6, t_mid_7;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] t_lo_0, t_lo_1, t_lo_2, t_lo_3, t_lo_4, t_lo_5, t_lo_6, t_lo_7;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] t_hi_0, t_hi_1, t_hi_2, t_hi_3, t_hi_4, t_hi_5, t_hi_6, t_hi_7;

	/* Stage C1: 7 constant comparisons in parallel using am_sub (pre<=1, post=1) */
	wire [30:0] c127_t = atg_srgb_thr(8'd127);
	wire [30:0] c063_t = atg_srgb_thr(8'd63);
	wire [30:0] c191_t = atg_srgb_thr(8'd191);
	wire [30:0] c031_t = atg_srgb_thr(8'd31);
	wire [30:0] c095_t = atg_srgb_thr(8'd95);
	wire [30:0] c159_t = atg_srgb_thr(8'd159);
	wire [30:0] c223_t = atg_srgb_thr(8'd223);
	wire [30:0] c127_d, c063_d, c191_d, c031_d, c095_d, c159_d, c223_d;
	wire c127_b, c063_b, c191_b, c031_b, c095_b, c159_b, c223_b;
	am_sub #(.W(31)) u_c127 (.a(x_c1_0), .b(c127_t), .bi(1'b0), .d(c127_d), .bo(c127_b));
	am_sub #(.W(31)) u_c063 (.a(x_c1_1), .b(c063_t), .bi(1'b0), .d(c063_d), .bo(c063_b));
	am_sub #(.W(31)) u_c191 (.a(x_c1_2), .b(c191_t), .bi(1'b0), .d(c191_d), .bo(c191_b));
	am_sub #(.W(31)) u_c031 (.a(x_c1_3), .b(c031_t), .bi(1'b0), .d(c031_d), .bo(c031_b));
	am_sub #(.W(31)) u_c095 (.a(x_c1_4), .b(c095_t), .bi(1'b0), .d(c095_d), .bo(c095_b));
	am_sub #(.W(31)) u_c159 (.a(x_c1_5), .b(c159_t), .bi(1'b0), .d(c159_d), .bo(c159_b));
	am_sub #(.W(31)) u_c223 (.a(x_c1_6), .b(c223_t), .bi(1'b0), .d(c223_d), .bo(c223_b));
	wire c127_w = !c127_b;
	wire c063_w = !c063_b;
	wire c191_w = !c191_b;
	wire c031_w = !c031_b;
	wire c095_w = !c095_b;
	wire c159_w = !c159_b;
	wire c223_w = !c223_b;

	/* Stage C1B: mux registered comparison results into 3-bit b75 */
	function [2:0] mux_b75;
		input clamp;
		input c127, c063, c191, c031, c095, c159, c223;
		begin
			mux_b75 = clamp ? 3'd0 : {
				c127,
				c127 ? c191 : c063,
				c127 ? (c191 ? c223 : c159) : (c063 ? c095 : c031)
			};
		end
	endfunction

	(* dont_touch = "true", keep = "true" *) wire [2:0] b75_0 = mux_b75(x_clamp_c1[0], c127_r[0], c063_r[0], c191_r[0], c031_r[0], c095_r[0], c159_r[0], c223_r[0]);
	(* dont_touch = "true", keep = "true" *) wire [2:0] b75_1 = mux_b75(x_clamp_c1[1], c127_r[1], c063_r[1], c191_r[1], c031_r[1], c095_r[1], c159_r[1], c223_r[1]);
	(* dont_touch = "true", keep = "true" *) wire [2:0] b75_2 = mux_b75(x_clamp_c1[2], c127_r[2], c063_r[2], c191_r[2], c031_r[2], c095_r[2], c159_r[2], c223_r[2]);
	(* dont_touch = "true", keep = "true" *) wire [2:0] b75_3 = mux_b75(x_clamp_c1[3], c127_r[3], c063_r[3], c191_r[3], c031_r[3], c095_r[3], c159_r[3], c223_r[3]);
	(* dont_touch = "true", keep = "true" *) wire [2:0] b75_4 = mux_b75(x_clamp_c1[4], c127_r[4], c063_r[4], c191_r[4], c031_r[4], c095_r[4], c159_r[4], c223_r[4]);
	(* dont_touch = "true", keep = "true" *) wire [2:0] b75_5 = mux_b75(x_clamp_c1[5], c127_r[5], c063_r[5], c191_r[5], c031_r[5], c095_r[5], c159_r[5], c223_r[5]);
	(* dont_touch = "true", keep = "true" *) wire [2:0] b75_6  = mux_b75(x_clamp_c1[6],  c127_r[6],  c063_r[6],  c191_r[6],  c031_r[6],  c095_r[6],  c159_r[6],  c223_r[6]);
	(* dont_touch = "true", keep = "true" *) wire [2:0] b75_7  = mux_b75(x_clamp_c1[7],  c127_r[7],  c063_r[7],  c191_r[7],  c031_r[7],  c095_r[7],  c159_r[7],  c223_r[7]);
	(* dont_touch = "true", keep = "true" *) wire [2:0] b75_8  = mux_b75(x_clamp_c1[8],  c127_r[8],  c063_r[8],  c191_r[8],  c031_r[8],  c095_r[8],  c159_r[8],  c223_r[8]);
	(* dont_touch = "true", keep = "true" *) wire [2:0] b75_9  = mux_b75(x_clamp_c1[9],  c127_r[9],  c063_r[9],  c191_r[9],  c031_r[9],  c095_r[9],  c159_r[9],  c223_r[9]);
	(* dont_touch = "true", keep = "true" *) wire [2:0] b75_10 = mux_b75(x_clamp_c1[10], c127_r[10], c063_r[10], c191_r[10], c031_r[10], c095_r[10], c159_r[10], c223_r[10]);
	(* dont_touch = "true", keep = "true" *) wire [2:0] b75_11 = mux_b75(x_clamp_c1[11], c127_r[11], c063_r[11], c191_r[11], c031_r[11], c095_r[11], c159_r[11], c223_r[11]);

	/* 31-bit unsigned >= comparators using single-CARRY4 am_sub (pre<=1, post<=1) */
	wire [7:0] bm_a, bm_b, bm_c, bl_ua, bl_ub, bh_ua, bh_ub;
	wire [55:0] cmp_unused_d;
	genvar gc_i;
	generate
	for (gc_i = 0; gc_i < 8; gc_i = gc_i + 1) begin : g_cmp
		wire [30:0] xm_w =
			(gc_i == 0) ? x_mid_0 : (gc_i == 1) ? x_mid_1 : (gc_i == 2) ? x_mid_2 : (gc_i == 3) ? x_mid_3 :
			(gc_i == 4) ? x_mid_4 : (gc_i == 5) ? x_mid_5 : (gc_i == 6) ? x_mid_6 : x_mid_7;
		wire [30:0] tm_w =
			(gc_i == 0) ? t_mid_0[30:0] : (gc_i == 1) ? t_mid_1[30:0] : (gc_i == 2) ? t_mid_2[30:0] : (gc_i == 3) ? t_mid_3[30:0] :
			(gc_i == 4) ? t_mid_4[30:0] : (gc_i == 5) ? t_mid_5[30:0] : (gc_i == 6) ? t_mid_6[30:0] : t_mid_7[30:0];
		wire [30:0] xl_w =
			(gc_i == 0) ? x_lo_0 : (gc_i == 1) ? x_lo_1 : (gc_i == 2) ? x_lo_2 : (gc_i == 3) ? x_lo_3 :
			(gc_i == 4) ? x_lo_4 : (gc_i == 5) ? x_lo_5 : (gc_i == 6) ? x_lo_6 : x_lo_7;
		wire [30:0] tl_w =
			(gc_i == 0) ? t_lo_0[30:0] : (gc_i == 1) ? t_lo_1[30:0] : (gc_i == 2) ? t_lo_2[30:0] : (gc_i == 3) ? t_lo_3[30:0] :
			(gc_i == 4) ? t_lo_4[30:0] : (gc_i == 5) ? t_lo_5[30:0] : (gc_i == 6) ? t_lo_6[30:0] : t_lo_7[30:0];
		wire [30:0] xh_w =
			(gc_i == 0) ? x_hi_0 : (gc_i == 1) ? x_hi_1 : (gc_i == 2) ? x_hi_2 : (gc_i == 3) ? x_hi_3 :
			(gc_i == 4) ? x_hi_4 : (gc_i == 5) ? x_hi_5 : (gc_i == 6) ? x_hi_6 : x_hi_7;
		wire [30:0] th_w =
			(gc_i == 0) ? t_hi_0[30:0] : (gc_i == 1) ? t_hi_1[30:0] : (gc_i == 2) ? t_hi_2[30:0] : (gc_i == 3) ? t_hi_3[30:0] :
			(gc_i == 4) ? t_hi_4[30:0] : (gc_i == 5) ? t_hi_5[30:0] : (gc_i == 6) ? t_hi_6[30:0] : t_hi_7[30:0];
		wire [30:0] dma_u, dmb_u, dmc_u, dla_u, dlb_u, dha_u, dhb_u;
		(* dont_touch = "true" *) am_sub #(.W(31)) u_cma  (.a(xm_w), .b(tm_w), .bi(1'b0), .d(dma_u), .bo(bm_a[gc_i]));
		(* dont_touch = "true" *) am_sub #(.W(31)) u_cmb  (.a(xm_w), .b(tm_w), .bi(1'b0), .d(dmb_u), .bo(bm_b[gc_i]));
		(* dont_touch = "true" *) am_sub #(.W(31)) u_cmc  (.a(xm_w), .b(tm_w), .bi(1'b0), .d(dmc_u), .bo(bm_c[gc_i]));
		(* dont_touch = "true" *) am_sub #(.W(31)) u_cl_a (.a(xl_w), .b(tl_w), .bi(1'b0), .d(dla_u), .bo(bl_ua[gc_i]));
		(* dont_touch = "true" *) am_sub #(.W(31)) u_cl_b (.a(xl_w), .b(tl_w), .bi(1'b0), .d(dlb_u), .bo(bl_ub[gc_i]));
		(* dont_touch = "true" *) am_sub #(.W(31)) u_ch_a (.a(xh_w), .b(th_w), .bi(1'b0), .d(dha_u), .bo(bh_ua[gc_i]));
		(* dont_touch = "true" *) am_sub #(.W(31)) u_ch_b (.a(xh_w), .b(th_w), .bi(1'b0), .d(dhb_u), .bo(bh_ub[gc_i]));
		assign cmp_unused_d[7*gc_i +: 7] = {^dma_u, ^dmb_u, ^dmc_u, ^dla_u, ^dlb_u, ^dha_u, ^dhb_u};
	end
	endgenerate

	wire nan = i_x[30:23] == 8'hFF && i_x[22:0] != 23'd0;
	wire x_clamp_w = i_x[31] || nan;
	wire [30:0] x_mid_c0 = {x_clamp_p_mid[1]  ? 15'd0 : x_pipe_0[30:16], x_clamp_p_mid[0]  ? 16'd0 : x_pipe_0[15:0]};
	wire [30:0] x_mid_c1 = {x_clamp_p_mid[3]  ? 15'd0 : x_pipe_0[30:16], x_clamp_p_mid[2]  ? 16'd0 : x_pipe_0[15:0]};
	wire [30:0] x_mid_c2 = {x_clamp_p_mid[5]  ? 15'd0 : x_pipe_0[30:16], x_clamp_p_mid[4]  ? 16'd0 : x_pipe_0[15:0]};
	wire [30:0] x_mid_c3 = {x_clamp_p_mid[7]  ? 15'd0 : x_pipe_0[30:16], x_clamp_p_mid[6]  ? 16'd0 : x_pipe_0[15:0]};
	wire [30:0] x_mid_c4 = {x_clamp_p_mid[9]  ? 15'd0 : x_pipe_1[30:16], x_clamp_p_mid[8]  ? 16'd0 : x_pipe_1[15:0]};
	wire [30:0] x_mid_c5 = {x_clamp_p_mid[11] ? 15'd0 : x_pipe_1[30:16], x_clamp_p_mid[10] ? 16'd0 : x_pipe_1[15:0]};
	wire [30:0] x_mid_c6 = {x_clamp_p_mid[13] ? 15'd0 : x_pipe_1[30:16], x_clamp_p_mid[12] ? 16'd0 : x_pipe_1[15:0]};
	wire [30:0] x_mid_c7 = {x_clamp_p_mid[15] ? 15'd0 : x_pipe_1[30:16], x_clamp_p_mid[14] ? 16'd0 : x_pipe_1[15:0]};
	wire [30:0] x_lo_c0  = {x_clamp_p_lo[1]   ? 15'd0 : x_pipe_1[30:16], x_clamp_p_lo[0]   ? 16'd0 : x_pipe_1[15:0]};
	wire [30:0] x_lo_c1  = {x_clamp_p_lo[3]   ? 15'd0 : x_pipe_1[30:16], x_clamp_p_lo[2]   ? 16'd0 : x_pipe_1[15:0]};
	wire [30:0] x_lo_c2  = {x_clamp_p_lo[5]   ? 15'd0 : x_pipe_2[30:16], x_clamp_p_lo[4]   ? 16'd0 : x_pipe_2[15:0]};
	wire [30:0] x_lo_c3  = {x_clamp_p_lo[7]   ? 15'd0 : x_pipe_2[30:16], x_clamp_p_lo[6]   ? 16'd0 : x_pipe_2[15:0]};
	wire [30:0] x_lo_c4  = {x_clamp_p_lo[9]   ? 15'd0 : x_pipe_2[30:16], x_clamp_p_lo[8]   ? 16'd0 : x_pipe_2[15:0]};
	wire [30:0] x_lo_c5  = {x_clamp_p_lo[11]  ? 15'd0 : x_pipe_2[30:16], x_clamp_p_lo[10]  ? 16'd0 : x_pipe_2[15:0]};
	wire [30:0] x_lo_c6  = {x_clamp_p_lo[13]  ? 15'd0 : x_pipe_2[30:16], x_clamp_p_lo[12]  ? 16'd0 : x_pipe_2[15:0]};
	wire [30:0] x_lo_c7  = {x_clamp_p_lo[15]  ? 15'd0 : x_pipe_2[30:16], x_clamp_p_lo[14]  ? 16'd0 : x_pipe_2[15:0]};
	wire [30:0] x_hi_c0  = {x_clamp_p_hi[1]   ? 15'd0 : x_pipe_3[30:16], x_clamp_p_hi[0]   ? 16'd0 : x_pipe_3[15:0]};
	wire [30:0] x_hi_c1  = {x_clamp_p_hi[3]   ? 15'd0 : x_pipe_3[30:16], x_clamp_p_hi[2]   ? 16'd0 : x_pipe_3[15:0]};
	wire [30:0] x_hi_c2  = {x_clamp_p_hi[5]   ? 15'd0 : x_pipe_3[30:16], x_clamp_p_hi[4]   ? 16'd0 : x_pipe_3[15:0]};
	wire [30:0] x_hi_c3  = {x_clamp_p_hi[7]   ? 15'd0 : x_pipe_3[30:16], x_clamp_p_hi[6]   ? 16'd0 : x_pipe_3[15:0]};
	wire [30:0] x_hi_c4  = {x_clamp_p_hi[9]   ? 15'd0 : x_pipe_3[30:16], x_clamp_p_hi[8]   ? 16'd0 : x_pipe_3[15:0]};
	wire [30:0] x_hi_c5  = {x_clamp_p_hi[11]  ? 15'd0 : x_pipe_3[30:16], x_clamp_p_hi[10]  ? 16'd0 : x_pipe_3[15:0]};
	wire [30:0] x_hi_c6  = {x_clamp_p_hi[13]  ? 15'd0 : x_pipe_0[30:16], x_clamp_p_hi[12]  ? 16'd0 : x_pipe_0[15:0]};
	wire [30:0] x_hi_c7  = {x_clamp_p_hi[15]  ? 15'd0 : x_pipe_0[30:16], x_clamp_p_hi[14]  ? 16'd0 : x_pipe_0[15:0]};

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
		wire [31:0] rm2  = atg_srgb_thr({lo_mid_2[gm][7:5],  5'b01111});
		wire [31:0] rm4a = atg_srgb_thr({lo_mid_4a[gm][7:3], 3'b011});
		wire [31:0] rm4b = atg_srgb_thr({lo_mid_4b[gm][7:3], 3'b011});
		wire [31:0] rm6  = atg_srgb_thr({lo_mid_6[gm][7:1],  1'b0});
		assign thr_mid_w[2*gm + 0] = st_c2_mid[gm] ? rm2[2*gm + 0] :
		                             st_c4_mid[gm] ? rm4a[2*gm + 0] : rm6[2*gm + 0];
		assign thr_mid_w[2*gm + 1] = st_c2_mid[gm] ? rm2[2*gm + 1] :
		                             st_c4_mid[gm] ? rm4b[2*gm + 1] : rm6[2*gm + 1];
		assign en_t_mid[gm] = st_c2_mid[gm] || st_c4_mid[gm] || st_c6_mid[gm];

		wire [31:0] rl2  = atg_srgb_thr({lo_lo_2[gm][7:5],  5'b00111});
		wire [31:0] rl4a = atg_srgb_thr({lo_lo_4a[gm][7:3], 3'b001});
		wire [31:0] rl4b = atg_srgb_thr({lo_lo_4b[gm][7:3], 3'b001});
		assign thr_lo_w[2*gm + 0] = st_c2_lo[gm] ? rl2[2*gm + 0] : rl4a[2*gm + 0];
		assign thr_lo_w[2*gm + 1] = st_c2_lo[gm] ? rl2[2*gm + 1] : rl4b[2*gm + 1];
		assign en_t_lo[gm] = st_c2_lo[gm] || st_c4_lo[gm];

		wire [31:0] rh2  = atg_srgb_thr({lo_hi_2[gm][7:5],  5'b10111});
		wire [31:0] rh4a = atg_srgb_thr({lo_hi_4a[gm][7:3], 3'b101});
		wire [31:0] rh4b = atg_srgb_thr({lo_hi_4b[gm][7:3], 3'b101});
		assign thr_hi_w[2*gm + 0] = st_c2_hi[gm] ? rh2[2*gm + 0] : rh4a[2*gm + 0];
		assign thr_hi_w[2*gm + 1] = st_c2_hi[gm] ? rh2[2*gm + 1] : rh4b[2*gm + 1];
		assign en_t_hi[gm] = st_c2_hi[gm] || st_c4_hi[gm];
	end
	endgenerate

	wire [1:0] b43_a0 = {!bm_a[0], bm_a[0] ? !bl_ua[0] : !bh_ua[0]};
	wire [1:0] b43_a1 = {!bm_a[1], bm_a[1] ? !bl_ua[1] : !bh_ua[1]};
	wire [1:0] b43_a2 = {!bm_a[2], bm_a[2] ? !bl_ua[2] : !bh_ua[2]};
	wire [1:0] b43_a3 = {!bm_a[3], bm_a[3] ? !bl_ua[3] : !bh_ua[3]};
	wire [1:0] b43_a4 = {!bm_a[4], bm_a[4] ? !bl_ua[4] : !bh_ua[4]};
	wire [1:0] b43_a5 = {!bm_a[5], bm_a[5] ? !bl_ua[5] : !bh_ua[5]};
	wire [1:0] b43_a6 = {!bm_a[6], bm_a[6] ? !bl_ua[6] : !bh_ua[6]};
	wire [1:0] b43_a7 = {!bm_a[7], bm_a[7] ? !bl_ua[7] : !bh_ua[7]};
	wire [1:0] b43_b0 = {!bm_b[0], bm_b[0] ? !bl_ub[0] : !bh_ub[0]};
	wire [1:0] b43_b1 = {!bm_b[1], bm_b[1] ? !bl_ub[1] : !bh_ub[1]};
	wire [1:0] b43_b2 = {!bm_b[2], bm_b[2] ? !bl_ub[2] : !bh_ub[2]};
	wire [1:0] b43_b3 = {!bm_b[3], bm_b[3] ? !bl_ub[3] : !bh_ub[3]};
	wire [30:0] dmb4_u, dlb4_u, dhb4_u;
	wire        bm_b4_b, bl_ub4_b, bh_ub4_b;
	(* dont_touch = "true" *) am_sub #(.W(31)) u_cmb_b4  (.a(x_mid_4), .b(t_mid_4[30:0]), .bi(1'b0), .d(dmb4_u), .bo(bm_b4_b));
	(* dont_touch = "true" *) am_sub #(.W(31)) u_cl_b4   (.a(x_lo_4),  .b(t_lo_4[30:0]),  .bi(1'b0), .d(dlb4_u), .bo(bl_ub4_b));
	(* dont_touch = "true" *) am_sub #(.W(31)) u_ch_b4   (.a(x_hi_4),  .b(t_hi_4[30:0]),  .bi(1'b0), .d(dhb4_u), .bo(bh_ub4_b));
	wire unused_b4_d = &{1'b0, dmb4_u, dlb4_u, dhb4_u};
	wire [1:0] b43_b4_a = {!bm_b[4], bm_b[4] ? !bl_ub[4] : !bh_ub[4]};
	wire [1:0] b43_b4_b = {!bm_b4_b, bm_b4_b ? !bl_ub4_b : !bh_ub4_b};
	wire [1:0] b43_b5 = {!bm_b[5], bm_b[5] ? !bl_ub[5] : !bh_ub[5]};
	wire [1:0] b43_b6 = {!bm_b[6], bm_b[6] ? !bl_ub[6] : !bh_ub[6]};
	wire [1:0] b43_c0 = {!bm_c[0], bm_c[0] ? !bl_ub[0] : !bh_ub[0]};
	wire [1:0] b43_c1 = {!bm_c[1], bm_c[1] ? !bl_ub[1] : !bh_ub[1]};
	wire [1:0] b43_c2 = {!bm_c[2], bm_c[2] ? !bl_ub[2] : !bh_ub[2]};
	wire [1:0] b43_c3 = {!bm_c[3], bm_c[3] ? !bl_ub[3] : !bh_ub[3]};
	wire [1:0] b43_c4 = {!bm_c[4], bm_c[4] ? !bl_ub[4] : !bh_ub[4]};
	wire [1:0] b43_c5 = {!bm_c[5], bm_c[5] ? !bl_ub[5] : !bh_ub[5]};
	wire [1:0] b43_c6 = {!bm_c[6], bm_c[6] ? !bl_ub[6] : !bh_ub[6]};
	wire [1:0] b43_c7 = {!bm_c[7], bm_c[7] ? !bl_ub[7] : !bh_ub[7]};

	/* Control FSM with async reset (<= 10 FFs total so !rst_n fanout <= 16) */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			state <= S_IDLE;
			st_idle <= 5'h1F;
			st_out <= 1'b0;
		end else begin
			st_idle <= 5'd0;
			st_out <= 1'b0;

			if (st_idle[0] && iv_a)
				state <= S_C1;
			if (st_idle[2] && !iv_a)
				st_idle <= 5'h1F;

			if (st_c1[0])
				state <= S_C1B;
			if (st_c1b[0])
				state <= S_C2;
			if (st_c2[0])
				state <= S_C3;
			if (st_c3[0])
				state <= S_C4;
			if (st_c4[0])
				state <= S_C5;
			if (st_c5[0])
				state <= S_C6;

			case (state)
			S_C6: state <= S_C8;
			S_C8: begin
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
			if (state != S_IDLE && state != S_C1 && state != S_C1B && state != S_C2 &&
			    state != S_C3 && state != S_C4 && state != S_C5 && state != S_C6 &&
			    state != S_C8 && state != S_OUT) begin
				state <= S_IDLE;
			end
		end
	end

	/* Datapath & one-hot stage strobes (no async reset; initialized before use) */
	integer si;
	always @(posedge clk) begin
		st_c1 <= 29'd0; st_c1b <= 4'd0; st_c2 <= 2'd0; st_c3 <= 4'd0; st_c4 <= 2'd0; st_c5 <= 2'd0;
		st_c2_mid <= 16'd0; st_c4_mid <= 16'd0; st_c6_mid <= 16'd0;
		st_c2_lo <= 16'd0; st_c4_lo <= 16'd0; st_c2_hi <= 16'd0; st_c4_hi <= 16'd0;
		st_c1b_lo_a <= 16'd0; st_c1b_lo_b <= 16'd0; st_c3_lo <= 16'd0; st_c5_lo <= 16'd0;

		/* Unconditional stage-C1 capture during S_IDLE; frozen in x_pipe on S_C1 */
		x_c1_0 <= i_x[30:0]; x_c1_1 <= i_x[30:0]; x_c1_2 <= i_x[30:0]; x_c1_3 <= i_x[30:0]; x_c1_4 <= i_x[30:0];
		x_c1_5 <= i_x[30:0]; x_c1_6 <= i_x[30:0]; x_c1_7 <= i_x[30:0]; x_c1_8 <= i_x[30:0];
		if (st_idle[0] && iv_a)
			x_clamp_s0 <= {6{x_clamp_w}};
		if (st_c1[1])  c127_r     <= {12{c127_w}};
		if (st_c1[19]) c063_r     <= {12{c063_w}};
		if (st_c1[20]) c191_r     <= {12{c191_w}};
		if (st_c1[21]) c031_r     <= {12{c031_w}};
		if (st_c1[22]) c095_r     <= {12{c095_w}};
		if (st_c1[23]) c159_r     <= {12{c159_w}};
		if (st_c1[24]) c223_r     <= {12{c223_w}};
		if (st_c1[25]) x_clamp_c1 <= {12{x_clamp_s0[0]}};
		if (st_c1[2])  x_pipe_0[10:0]  <= x_c1_7[10:0];
		if (st_c1[3])  x_pipe_0[20:11] <= x_c1_7[20:11];
		if (st_c1[12]) x_pipe_0[30:21] <= x_c1_7[30:21];
		if (st_c1[4])  x_pipe_1[10:0]  <= x_c1_7[10:0];
		if (st_c1[5])  x_pipe_1[20:11] <= x_c1_7[20:11];
		if (st_c1[13]) x_pipe_1[30:21] <= x_c1_7[30:21];
		if (st_c1[6])  x_pipe_2[10:0]  <= x_c1_8[10:0];
		if (st_c1[7])  x_pipe_2[20:11] <= x_c1_8[20:11];
		if (st_c1[14]) x_pipe_2[30:21] <= x_c1_8[30:21];
		if (st_c1[8])  x_pipe_3[10:0]  <= x_c1_8[10:0];
		if (st_c1[9])  x_pipe_3[20:11] <= x_c1_8[20:11];
		if (st_c1[15]) x_pipe_3[30:21] <= x_c1_8[30:21];
		if (st_c1[10]) begin
			x_clamp_p_mid[7:0]  <= {8{x_clamp_s0[1]}};
			x_clamp_p_mid[15:8] <= {8{x_clamp_s0[2]}};
		end
		if (st_c1[17]) begin
			x_clamp_p_lo[7:0]   <= {8{x_clamp_s0[3]}};
			x_clamp_p_lo[15:8]  <= {8{x_clamp_s0[4]}};
		end
		if (st_c1[18]) begin
			x_clamp_p_hi[7:0]   <= {8{x_clamp_s0[5]}};
			x_clamp_p_hi[15:8]  <= {8{x_clamp_s0[5]}};
		end

		/* x_pipe freezes on S_C1, so x_mid/lo/hi sample cleanly on S_C1B */
		x_mid_0 <= x_mid_c0; x_mid_1 <= x_mid_c1; x_mid_2 <= x_mid_c2; x_mid_3 <= x_mid_c3;
		x_mid_4 <= x_mid_c4; x_mid_5 <= x_mid_c5; x_mid_6 <= x_mid_c6; x_mid_7 <= x_mid_c7;
		x_lo_0  <= x_lo_c0;  x_lo_1  <= x_lo_c1;  x_lo_2  <= x_lo_c2;  x_lo_3  <= x_lo_c3;
		x_lo_4  <= x_lo_c4;  x_lo_5  <= x_lo_c5;  x_lo_6  <= x_lo_c6;  x_lo_7  <= x_lo_c7;
		x_hi_0  <= x_hi_c0;  x_hi_1  <= x_hi_c1;  x_hi_2  <= x_hi_c2;  x_hi_3  <= x_hi_c3;
		x_hi_4  <= x_hi_c4;  x_hi_5  <= x_hi_c5;  x_hi_6  <= x_hi_c6;  x_hi_7  <= x_hi_c7;

		for (si = 0; si < 16; si = si + 1) begin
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
			if (st_c1b_lo_a[si]) begin
				lo_mid_2[si][7:5]  <= (si < 8) ? b75_0 : b75_1;
				lo_mid_4a[si][7:5] <= (si < 8) ? b75_0 : b75_1;
				lo_mid_4b[si][7:5] <= (si < 8) ? b75_2 : b75_3;
				lo_mid_6[si][7:5]  <= (si < 8) ? b75_2 : b75_3;
				lo_lo_2[si][7:5]   <= (si < 8) ? b75_4 : b75_5;
			end
			if (st_c1b_lo_b[si]) begin
				lo_lo_4a[si][7:5]  <= (si < 8) ? b75_4 : b75_5;
				lo_lo_4b[si][7:5]  <= (si < 8) ? b75_6 : b75_7;
				lo_hi_2[si][7:5]   <= (si < 8) ? b75_8 : b75_9;
				lo_hi_4a[si][7:5]  <= (si < 8) ? b75_8 : b75_9;
				lo_hi_4b[si][7:5]  <= (si < 8) ? b75_10 : b75_11;
			end
			if (st_c3_lo[si]) begin
				lo_mid_4a[si][4:3] <= (si < 6)  ? b43_a0 : (si < 12) ? b43_a1 : b43_a2;
				lo_mid_4b[si][4:3] <= (si < 6)  ? b43_c0 : (si < 12) ? b43_c1 : b43_c2;
				lo_mid_6[si][4:3]  <= (si < 6)  ? b43_b0 : (si < 12) ? b43_b1 : b43_b2;
				lo_lo_4a[si][4:3]  <= (si < 3)  ? b43_a2 : (si < 10) ? b43_a3 : b43_a4;
				lo_lo_4b[si][4:3]  <= (si < 3)  ? b43_b2 : (si < 10) ? b43_b3 : b43_b4_a;
				lo_hi_4a[si][4:3]  <= (si < 7)  ? b43_c5 : (si < 14) ? b43_c6 : b43_c7;
				lo_hi_4b[si][4:3]  <= (si < 7)  ? b43_a5 : (si < 14) ? b43_a6 : b43_a7;
			end
			if (st_c5_lo[si]) begin
				lo_mid_6[si][2:1] <= (si < 4) ? b43_b4_b : (si < 8) ? b43_b5 : (si < 12) ? b43_b6 : b43_c7;
			end
		end

		if (st_idle[0] && iv_a) st_c1[5:0]   <= 6'h3F;
		if (st_idle[1] && iv_b) st_c1[11:6]  <= 6'h3F;
		if (st_idle[3] && iv_b) st_c1[18:12] <= 7'h7F;
		if (st_idle[4] && iv_b) st_c1[28:19] <= 10'h3FF;
		if (st_c1b[0])     lo[7:5] <= b75_11;
		if (st_c3[0])      lo[4:3] <= b43_c7;
		if (st_c5[0])      lo[2:1] <= b43_b3;
		if (state == S_C8) lo[0]   <= !bm_a[7];

		if (st_c1[0])  st_c1b            <= 4'hF;
		if (st_c1[11]) st_c1b_lo_a[7:0]  <= 8'hFF;
		if (st_c1[26]) st_c1b_lo_a[15:8] <= 8'hFF;
		if (st_c1[27]) st_c1b_lo_b[7:0]  <= 8'hFF;
		if (st_c1[28]) st_c1b_lo_b[15:8] <= 8'hFF;

		if (st_c1b[0]) st_c2     <= 2'h3;
		if (st_c1b[1]) st_c2_mid <= 16'hFFFF;
		if (st_c1b[2]) st_c2_lo  <= 16'hFFFF;
		if (st_c1b[3]) st_c2_hi  <= 16'hFFFF;

		if (st_c2[0]) st_c3    <= 4'hF;
		if (st_c2[1]) st_c3_lo <= 16'hFFFF;

		if (st_c3[0]) st_c4     <= 2'h3;
		if (st_c3[1]) st_c4_mid <= 16'hFFFF;
		if (st_c3[2]) st_c4_lo  <= 16'hFFFF;
		if (st_c3[3]) st_c4_hi  <= 16'hFFFF;

		if (st_c4[0]) st_c5    <= 2'h3;
		if (st_c4[1]) st_c5_lo <= 16'hFFFF;

		if (st_c5[1]) st_c6_mid <= 16'hFFFF;
	end

	wire unused_cmp_d = &{1'b0, cmp_unused_d, c127_d, c063_d, c191_d, c031_d, c095_d, c159_d, c223_d};
endmodule

`default_nettype wire
