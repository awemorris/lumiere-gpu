/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_coarse: Coarse Tile Rasterizer (8x8 pixel tiles).
 *
 * Evaluates the three edge functions across 8x8 pixel tiles within the
 * triangle bounding box. Tests the conservative corner bounds of each tile:
 *   - Trivially Rejected (outside): if for any edge, all corners are further
 *     outside than the maximum MSAA sample offset reach, the entire 8x8 tile
 *     is outside the triangle and skipped in 1 cycle.
 *   - Trivially Accepted (inside): if for all three edges, all corners are
 *     further inside than the maximum MSAA sample offset (e_min > lowm), the
 *     entire 8x8 tile is inside the triangle (tile_trivial = 1).
 *   - Intersecting: boundary tile, evaluated by Fine Rasterizer.
 *
 * Arithmetic operators are prohibited; uses am_add / am_sub library modules.
 */

`timescale 1ns / 1ps
`default_nettype none

`ifndef SYNTH_ASIC
(* keep_hierarchy = "yes" *)
`endif
module atg_rx_coarse (

	input wire clk,
	input wire rst_n,

	/* Setup triangle input */
	input wire tri_valid,
	output wire tri_ready,
	input wire [15:0] bbox_min_x,
	input wire [15:0] bbox_min_y,
	input wire [15:0] bbox_max_x,
	input wire [15:0] bbox_max_y,
	input wire [47:0] e0_a8,
	input wire [47:0] e0_b8,
	input wire [47:0] e0_er,
	input wire [47:0] e1_a8,
	input wire [47:0] e1_b8,
	input wire [47:0] e1_er,
	input wire [47:0] e2_a8,
	input wire [47:0] e2_b8,
	input wire [47:0] e2_er,
	input wire [47:0] lowm0,
	input wire [47:0] lowm1,
	input wire [47:0] lowm2,

	/* Coarse tile output to Fine Rasterizer */
	(* keep = "true", dont_touch = "true" *) output reg tile_valid,
`ifdef SYNTH_ASIC
	(* keep = "true", dont_touch = "true" *) output reg [23:0] tile_valid_b,
	(* keep = "true", dont_touch = "true" *) output reg [4:0]  tile_last_b,
	output wire [9:0] busy_b,
`endif
	input wire tile_ready,
	output reg [15:0] tile_x,
	output reg [15:0] tile_y,
	output wire [47:0] tile_e0,
	output wire [47:0] tile_e1,
	output wire [47:0] tile_e2,
	output reg tile_trivial,
	(* keep = "true", dont_touch = "true" *) output reg tile_last,
	output wire busy
);
	localparam [2:0] S_IDLE = 3'd0, S_INIT = 3'd1, S_WALK = 3'd2, S_EVAL = 3'd3, S_STEP = 3'd4, S_WAIT = 3'd5, S_INIT2 = 3'd6;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) wire coarse_rst_sync;
	LUT1 #(.INIT(2'b01)) u_rst_coarse_inv (.I0(rst_n), .O(coarse_rst_sync));
	(* fsm_encoding = "none" *) reg [2:0] st;
	(* keep = "true", dont_touch = "true" *) reg [2:0] st_c0, st_c1, st_c2, st_c3, st_c4, st_c4_b;
	(* keep = "true", dont_touch = "true" *) wire we_txy_idle_l, we_txy_idle_h;
	LUT1 #(.INIT(2'h2)) u_wtxy_l (.I0((st_c1 == S_IDLE) && tri_valid), .O(we_txy_idle_l));
	LUT1 #(.INIT(2'h2)) u_wtxy_h (.I0((st_c1 == S_IDLE) && tri_valid), .O(we_txy_idle_h));
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *) wire coarse_rst_sync;
	LUT1 #(.INIT(2'b01)) u_rst_coarse_inv (.I0(rst_n), .O(coarse_rst_sync));
	(* fsm_encoding = "none" *) reg [2:0] st;
	(* keep = "true", dont_touch = "true" *) reg [2:0] st_c0, st_c1, st_c2, st_c3, st_c4, st_c4_b;
	(* keep = "true", dont_touch = "true" *) wire we_txy_idle_l, we_txy_idle_h;
	assign we_txy_idle_l = (st_c1 == S_IDLE) && tri_valid;
	assign we_txy_idle_h = (st_c1 == S_IDLE) && tri_valid;
`else
	(* keep = "true", dont_touch = "true" *) wire coarse_rst_sync = !rst_n;
	(* keep = "true", dont_touch = "true" *) reg [15:0] st_idle;
	(* keep = "true", dont_touch = "true" *) reg [9:0]  st_busy_b;
	(* keep = "true", dont_touch = "true" *) reg [11:0] st_init0;
	(* keep = "true", dont_touch = "true" *) reg [17:0] st_init1;
	(* keep = "true", dont_touch = "true" *) reg [11:0] st_init;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  st_init2;
	(* keep = "true", dont_touch = "true" *) reg [5:0]  st_walk;
	(* keep = "true", dont_touch = "true" *) reg [20:0] st_eval;
	(* keep = "true", dont_touch = "true" *) reg [23:0] st_step;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  st_wait;
	(* keep = "true", dont_touch = "true" *) reg [11:0] st_wadv;
	(* keep = "true", dont_touch = "true" *) reg [17:0] bx0_0_rep, by0_0_rep;
	(* keep = "true", dont_touch = "true" *) reg bx0_b0, bx0_b1, by0_b0, by0_b1;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [2:0] r_emax_eo_47;
	(* keep = "true", dont_touch = "true" *) reg [4:0] r_tile_outside_fsm_a, r_last_tile_fsm_a;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_tile_outside_fsm_b;
	(* keep = "true", dont_touch = "true" *) reg [11:0] r_last_tile_fsm_b;
	(* keep = "true", dont_touch = "true" *) reg [23:0] r_row_end_mx_hi;
	(* keep = "true", dont_touch = "true" *) reg r_tx_lt_bx0, r_ty_lt_by0;
	(* keep = "true", dont_touch = "true" *) reg r_row_end_tx_l, r_row_end_tx_h, r_row_end_ty;
	(* keep = "true", dont_touch = "true" *) reg r_tile_outside_tv, r_tile_outside_tv_b, r_tile_outside_tv_c, r_tile_outside_txy;
	(* keep = "true", dont_touch = "true" *) reg r_last_tile_tl, r_last_tile_txy;
	(* keep = "true", dont_touch = "true" *) reg [15:0] tile_x_re;
	(* keep = "true", dont_touch = "true" *) reg r_row_end_tx_rl, r_row_end_tx_rh;
	(* keep = "true", dont_touch = "true" *) reg [8:0]  we_init2_dmax, we_init2_dmin;
	(* keep = "true", dont_touch = "true" *) reg [23:0] we_init2_er, we_init2_ec;
	(* keep = "true", dont_touch = "true" *) reg [9:0]  we_walk_emax;
	(* keep = "true", dont_touch = "true" *) reg [8:0]  we_walk_emin, we_walk_ec, we_walk_er;
	(* keep = "true", dont_touch = "true" *) reg [5:0]  we_walk_lm;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  we_walk_txy;
	(* keep = "true", dont_touch = "true" *) reg [1:0]  st_eval_bx;
	(* keep = "true", dont_touch = "true" *) reg [5:0]  st_step_tv;
	(* keep = "true", dont_touch = "true" *) reg [2:0]  st_wait_tv;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  st_step_txy;
	(* keep = "true", dont_touch = "true" *) reg [2:0]  st_wait_txy;
`endif

	(* extract_reset = "no" *) reg [15:0] bx0, by0, bx1, by1;
	(* extract_reset = "no", equivalent_register_removal = "no" *) reg signed [47:0] a8 [0:2];
	(* extract_reset = "no", equivalent_register_removal = "no" *) reg signed [47:0] b8 [0:2];
	(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [11:0] a8_neg_rep [0:2];
	(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [11:0] b8_neg_rep [0:2];
	(* extract_reset = "no", equivalent_register_removal = "no" *) reg signed [47:0] ab8 [0:2];
	(* extract_reset = "no" *) reg signed [47:0] er [0:2];
	(* extract_reset = "no" *) reg signed [47:0] ec [0:2];
	(* extract_reset = "no" *) reg [47:0] lm [0:2];

	/* Pipeline registers for clean single-stage arithmetic */
	(* extract_reset = "no", max_fanout = 16 *) reg signed [47:0] r_emax [0:2];
	(* extract_reset = "no", max_fanout = 16 *) reg signed [47:0] r_emin [0:2];
	(* extract_reset = "no", max_fanout = 16 *) reg [15:0] r_tx_next, r_ty_next;
	(* extract_reset = "no", max_fanout = 16 *) reg signed [47:0] r_ec_next [0:2];
	(* extract_reset = "no", max_fanout = 16 *) reg signed [47:0] r_er_next [0:2];
	(* max_fanout = 16 *) reg r_row_end;
	(* max_fanout = 16 *) reg r_tile_outside;
	(* max_fanout = 16 *) reg r_is_trivial;
	(* max_fanout = 16 *) reg r_last_tile;

	assign tile_e0 = ec[0];
	assign tile_e1 = ec[1];
	assign tile_e2 = ec[2];

	/* Conservative corner delta offsets: max and min deltas per edge */
	(* extract_reset = "no" *) reg signed [47:0] d_max [0:2];
	(* extract_reset = "no" *) reg signed [47:0] d_min [0:2];

	/* Step deltas: 8 pixels in x (a8 <<< 3), 8 pixels in y (b8 <<< 3) */
	wire signed [47:0] step_x [0:2];
	wire signed [47:0] step_y [0:2];

	genvar ge, gnb;
	generate
	for (ge = 0; ge < 3; ge = ge + 1) begin : g_step
		assign step_x[ge] = a8[ge] <<< 3;
		assign step_y[ge] = b8[ge] <<< 3;
	end
	endgenerate

	/* Tile evaluation & stepping 48-bit adders: 4-bit CLA + speculative 24+24 under ASIC (<= 11 cmos3) */
	wire signed [47:0] e_max [0:2];
	wire signed [47:0] e_min [0:2];
	wire signed [47:0] ec_next [0:2];
	wire signed [47:0] er_next [0:2];
	wire signed [47:0] init_dmax [0:2];
	wire signed [47:0] init_dmin [0:2];
	wire signed [47:0] init_ab8_comb [0:2];
	wire [5:0] eval_carry_unused;
	wire [5:0] step_carry_unused;
	wire [5:0] init_carry_unused;
	wire [2:0] init_ab8_carry_unused;

	wire [47:0] dx_p [0:2];
	wire [47:0] dx_m [0:2];
	wire [47:0] dy_p [0:2];
	wire [47:0] dy_m [0:2];
	generate
	for (ge = 0; ge < 3; ge = ge + 1) begin : g_init_delta_in
		for (gnb = 0; gnb < 12; gnb = gnb + 1) begin : g_dx_4
			assign dx_p[ge][4*gnb +: 4] = a8_neg_rep[ge][gnb] ? 4'd0 : step_x[ge][4*gnb +: 4];
			assign dx_m[ge][4*gnb +: 4] = a8_neg_rep[ge][gnb] ? step_x[ge][4*gnb +: 4] : 4'd0;
			assign dy_p[ge][4*gnb +: 4] = b8_neg_rep[ge][gnb] ? 4'd0 : step_y[ge][4*gnb +: 4];
			assign dy_m[ge][4*gnb +: 4] = b8_neg_rep[ge][gnb] ? step_y[ge][4*gnb +: 4] : 4'd0;
		end
	end
	endgenerate

`ifdef SYNTH_KINTEX7
	generate
	for (ge = 0; ge < 3; ge = ge + 1) begin : g_eval
		am_add #(.W(48)) u_emax (.a(ec[ge]), .b(d_max[ge]), .ci(1'b0), .s(e_max[ge]),
			.co(eval_carry_unused[2 * ge]));
		am_add #(.W(48)) u_emin (.a(ec[ge]), .b(d_min[ge]), .ci(1'b0), .s(e_min[ge]),
			.co(eval_carry_unused[2 * ge + 1]));
		am_add #(.W(48)) u_ec_next (.a(ec[ge]), .b(step_x[ge]), .ci(1'b0), .s(ec_next[ge]),
			.co(step_carry_unused[2 * ge]));
		am_add #(.W(48)) u_er_next (.a(er[ge]), .b(step_y[ge]), .ci(1'b0), .s(er_next[ge]),
			.co(step_carry_unused[2 * ge + 1]));
		am_add #(.W(48)) u_dmax (.a(dx_p[ge]), .b(dy_p[ge]), .ci(1'b0), .s(init_dmax[ge]),
			.co(init_carry_unused[2 * ge]));
		am_add #(.W(48)) u_dmin (.a(dx_m[ge]), .b(dy_m[ge]), .ci(1'b0), .s(init_dmin[ge]),
			.co(init_carry_unused[2 * ge + 1]));
		wire signed [47:0] ge_a = (ge == 0) ? e0_a8 : (ge == 1) ? e1_a8 : e2_a8;
		wire signed [47:0] ge_b = (ge == 0) ? e0_b8 : (ge == 1) ? e1_b8 : e2_b8;
		am_add #(.W(48)) u_ab8 (.a(ge_a), .b(ge_b), .ci(1'b0), .s(init_ab8_comb[ge]),
			.co(init_ab8_carry_unused[ge]));
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	generate
	for (ge = 0; ge < 3; ge = ge + 1) begin : g_eval
		am_add #(.W(48)) u_emax (.a(ec[ge]), .b(d_max[ge]), .ci(1'b0), .s(e_max[ge]),
			.co(eval_carry_unused[2 * ge]));
		am_add #(.W(48)) u_emin (.a(ec[ge]), .b(d_min[ge]), .ci(1'b0), .s(e_min[ge]),
			.co(eval_carry_unused[2 * ge + 1]));
		am_add #(.W(48)) u_ec_next (.a(ec[ge]), .b(step_x[ge]), .ci(1'b0), .s(ec_next[ge]),
			.co(step_carry_unused[2 * ge]));
		am_add #(.W(48)) u_er_next (.a(er[ge]), .b(step_y[ge]), .ci(1'b0), .s(er_next[ge]),
			.co(step_carry_unused[2 * ge + 1]));
		am_add #(.W(48)) u_dmax (.a(dx_p[ge]), .b(dy_p[ge]), .ci(1'b0), .s(init_dmax[ge]),
			.co(init_carry_unused[2 * ge]));
		am_add #(.W(48)) u_dmin (.a(dx_m[ge]), .b(dy_m[ge]), .ci(1'b0), .s(init_dmin[ge]),
			.co(init_carry_unused[2 * ge + 1]));
		wire signed [47:0] ge_a = (ge == 0) ? e0_a8 : (ge == 1) ? e1_a8 : e2_a8;
		wire signed [47:0] ge_b = (ge == 0) ? e0_b8 : (ge == 1) ? e1_b8 : e2_b8;
		am_add #(.W(48)) u_ab8 (.a(ge_a), .b(ge_b), .ci(1'b0), .s(init_ab8_comb[ge]),
			.co(init_ab8_carry_unused[ge]));
	end
	endgenerate
`else
	(* extract_reset = "no" *) reg [47:0] r_dx_p [0:2];
	(* extract_reset = "no" *) reg [47:0] r_dx_m [0:2];
	(* extract_reset = "no" *) reg [47:0] r_dy_p [0:2];
	(* extract_reset = "no" *) reg [47:0] r_dy_m [0:2];
	wire [47:0] cadd_a [0:20];
	wire [47:0] cadd_b [0:20];
	wire [47:0] cadd_s [0:20];
	wire [20:0] cadd_co_un;
	wire [2:0] ab_co_un;
	generate
	for (ge = 0; ge < 3; ge = ge + 1) begin : g_cadd_map
		wire signed [47:0] ge_a = (ge == 0) ? e0_a8 : (ge == 1) ? e1_a8 : e2_a8;
		wire signed [47:0] ge_b = (ge == 0) ? e0_b8 : (ge == 1) ? e1_b8 : e2_b8;
		assign cadd_a[ge]      = ec[ge];     assign cadd_b[ge]      = d_max[ge];  assign e_max[ge]         = cadd_s[ge];
		assign cadd_a[3 + ge]  = ec[ge];     assign cadd_b[3 + ge]  = d_min[ge];  assign e_min[ge]         = cadd_s[3 + ge];
		assign cadd_a[6 + ge]  = ec[ge];     assign cadd_b[6 + ge]  = step_x[ge]; assign ec_next[ge]       = cadd_s[6 + ge];
		assign cadd_a[9 + ge]  = er[ge];     assign cadd_b[9 + ge]  = step_y[ge]; assign er_next[ge]       = cadd_s[9 + ge];
		assign cadd_a[12 + ge] = r_dx_p[ge]; assign cadd_b[12 + ge] = r_dy_p[ge]; assign init_dmax[ge]     = cadd_s[12 + ge];
		assign cadd_a[15 + ge] = r_dx_m[ge]; assign cadd_b[15 + ge] = r_dy_m[ge]; assign init_dmin[ge]     = cadd_s[15 + ge];

		/* init_ab8_comb: 3-bit CLA + 9+9+6 over bits [31:8] (<= 9 cmos3) */
		wire [23:0] ab_a = ge_a[31:8];
		wire [23:0] ab_b = ge_b[31:8];
		wire [23:0] ab_g = ab_a & ab_b;
		wire [23:0] ab_p = ab_a | ab_b;
		wire [7:0]  ab_g3, ab_p3, ab_c0, ab_c1;
		wire [2:0]  ab_s0 [0:7];
		wire [2:0]  ab_s1 [0:7];
		genvar gab;
		for (gab = 0; gab < 8; gab = gab + 1) begin : g_ab3
			wire [2:0] gi = ab_g[3*gab +: 3];
			wire [2:0] pi = ab_p[3*gab +: 3];
			assign ab_p3[gab] = &pi;
			assign ab_g3[gab] = gi[2] | (pi[2] & gi[1]) | (pi[2] & pi[1] & gi[0]);
			am_add #(.W(3)) u_ab_s0 (.a(ab_a[3*gab +: 3]), .b(ab_b[3*gab +: 3]), .ci(1'b0), .s(ab_s0[gab]), .co(ab_c0[gab]));
			am_add #(.W(3)) u_ab_s1 (.a(ab_a[3*gab +: 3]), .b(ab_b[3*gab +: 3]), .ci(1'b1), .s(ab_s1[gab]), .co(ab_c1[gab]));
		end
		wire ab_p9_0 = &ab_p3[2:0];
		wire ab_g9_0 = ab_g3[2] | (ab_p3[2] & ab_g3[1]) | (ab_p3[2] & ab_p3[1] & ab_g3[0]);
		wire ab_p9_1 = &ab_p3[5:3];
		wire ab_g9_1 = ab_g3[5] | (ab_p3[5] & ab_g3[4]) | (ab_p3[5] & ab_p3[4] & ab_g3[3]);
		wire ab_p6_2 = &ab_p3[7:6];
		wire ab_g6_2 = ab_g3[7] | (ab_p3[7] & ab_g3[6]);
		wire [7:0] ab_ci;
		wire ab_c18 = ab_g9_1 | (ab_p9_1 & ab_g9_0);
		assign ab_ci[0] = 1'b0;
		assign ab_ci[1] = ab_g3[0];
		assign ab_ci[2] = ab_g3[1] | (ab_p3[1] & ab_g3[0]);
		assign ab_ci[3] = ab_g9_0;
		assign ab_ci[4] = ab_g3[3] | (ab_p3[3] & ab_g9_0);
		assign ab_ci[5] = ab_g3[4] | (ab_p3[4] & ab_g3[3]) | (ab_p3[4] & ab_p3[3] & ab_g9_0);
		assign ab_ci[6] = ab_c18;
		assign ab_ci[7] = ab_g3[6] | (ab_p3[6] & ab_c18);
		wire [23:0] ab_s24;
		for (gab = 0; gab < 8; gab = gab + 1) begin : g_ab_m
			assign ab_s24[3*gab +: 3] = ab_ci[gab] ? ab_s1[gab] : ab_s0[gab];
		end
		wire ab_c24 = ab_g6_2 | (ab_p6_2 & ab_g9_1) | (ab_p6_2 & ab_p9_1 & ab_g9_0);
		wire ab_hi_b = ge_a[32] ^ ge_b[32] ^ ab_c24;
		assign init_ab8_comb[ge] = {{16{ab_hi_b}}, ab_s24, 8'd0};
		assign ab_co_un[ge] = (&ab_c0) & (&ab_c1);
	end
	for (ge = 0; ge < 18; ge = ge + 1) begin : g_cadd48
		wire [47:0] ca = cadd_a[ge];
		wire [47:0] cb = cadd_b[ge];
		wire [47:0] cg = ca & cb;
		wire [47:0] cp = ca | cb;
		wire [23:0] g2, p2;
		wire [1:0]  s2_0 [0:23];
		wire [1:0]  s2_1 [0:23];
		wire [23:0] u2_0, u2_1;
		genvar gb2;
		for (gb2 = 0; gb2 < 24; gb2 = gb2 + 1) begin : g_b2
			assign p2[gb2] = cp[2*gb2+1] & cp[2*gb2];
			assign g2[gb2] = cg[2*gb2+1] | (cp[2*gb2+1] & cg[2*gb2]);
			am_add #(.W(2)) u_s0 (.a(ca[2*gb2 +: 2]), .b(cb[2*gb2 +: 2]), .ci(1'b0), .s(s2_0[gb2]), .co(u2_0[gb2]));
			am_add #(.W(2)) u_s1 (.a(ca[2*gb2 +: 2]), .b(cb[2*gb2 +: 2]), .ci(1'b1), .s(s2_1[gb2]), .co(u2_1[gb2]));
		end
		wire [7:0] g6, p6;
		for (gb2 = 0; gb2 < 8; gb2 = gb2 + 1) begin : g_b6
			assign p6[gb2] = &p2[3*gb2 +: 3];
			assign g6[gb2] = g2[3*gb2+2] | (p2[3*gb2+2] & g2[3*gb2+1]) | (p2[3*gb2+2] & p2[3*gb2+1] & g2[3*gb2]);
		end
		wire [3:0] g12, p12;
		for (gb2 = 0; gb2 < 4; gb2 = gb2 + 1) begin : g_b12
			assign p12[gb2] = p6[2*gb2+1] & p6[2*gb2];
			assign g12[gb2] = g6[2*gb2+1] | (p6[2*gb2+1] & g6[2*gb2]);
		end
		wire c12 = g12[0];
		wire c24 = g12[1] | (p12[1] & g12[0]);

		/* [11:0] direct from g2/g6 */
		wire [5:0] cb_0_11;
		assign cb_0_11[0] = 1'b0;
		assign cb_0_11[1] = g2[0];
		assign cb_0_11[2] = g2[1] | (p2[1] & g2[0]);
		assign cb_0_11[3] = g6[0];
		assign cb_0_11[4] = g2[3] | (p2[3] & g6[0]);
		assign cb_0_11[5] = g2[4] | (p2[4] & g2[3]) | (p2[4] & p2[3] & g6[0]);
		for (gb2 = 0; gb2 < 6; gb2 = gb2 + 1) begin : g_s0
			assign cadd_s[ge][2*gb2 +: 2] = cb_0_11[gb2] ? s2_1[gb2] : s2_0[gb2];
		end

		/* 6-bit carry-select across [47:12] so every carry drives <= 6 bits (<= 11 cmos3, fo <= 12) */
		wire [8:6] cb_m0, cb_m1;
		assign cb_m0[6]  = 1'b0;
		assign cb_m0[7]  = g2[6];
		assign cb_m0[8]  = g2[7] | (p2[7] & g2[6]);
		assign cb_m1[6]  = 1'b1;
		assign cb_m1[7]  = g2[6] | p2[6];
		assign cb_m1[8]  = g2[7] | (p2[7] & (g2[6] | p2[6]));
		wire [17:12] mid_l0, mid_l1;
		for (gb2 = 6; gb2 < 9; gb2 = gb2 + 1) begin : g_sml
			assign mid_l0[2*gb2 +: 2] = cb_m0[gb2] ? s2_1[gb2] : s2_0[gb2];
			assign mid_l1[2*gb2 +: 2] = cb_m1[gb2] ? s2_1[gb2] : s2_0[gb2];
		end
		assign cadd_s[ge][17:12] = c12 ? mid_l1 : mid_l0;

		wire c18 = g6[2] | (p6[2] & c12);
		wire [11:9] cb_mh0, cb_mh1;
		assign cb_mh0[9]  = 1'b0;
		assign cb_mh0[10] = g2[9];
		assign cb_mh0[11] = g2[10] | (p2[10] & g2[9]);
		assign cb_mh1[9]  = 1'b1;
		assign cb_mh1[10] = g2[9] | p2[9];
		assign cb_mh1[11] = g2[10] | (p2[10] & (g2[9] | p2[9]));
		wire [23:18] mid_h0, mid_h1;
		for (gb2 = 9; gb2 < 12; gb2 = gb2 + 1) begin : g_smh
			assign mid_h0[2*gb2 +: 2] = cb_mh0[gb2] ? s2_1[gb2] : s2_0[gb2];
			assign mid_h1[2*gb2 +: 2] = cb_mh1[gb2] ? s2_1[gb2] : s2_0[gb2];
		end
		assign cadd_s[ge][23:18] = c18 ? mid_h1 : mid_h0;

		wire [14:12] cb_hl0, cb_hl1;
		assign cb_hl0[12] = 1'b0;
		assign cb_hl0[13] = g2[12];
		assign cb_hl0[14] = g2[13] | (p2[13] & g2[12]);
		assign cb_hl1[12] = 1'b1;
		assign cb_hl1[13] = g2[12] | p2[12];
		assign cb_hl1[14] = g2[13] | (p2[13] & (g2[12] | p2[12]));
		wire [29:24] hi_l0, hi_l1;
		for (gb2 = 12; gb2 < 15; gb2 = gb2 + 1) begin : g_shl
			assign hi_l0[2*gb2 +: 2] = cb_hl0[gb2] ? s2_1[gb2] : s2_0[gb2];
			assign hi_l1[2*gb2 +: 2] = cb_hl1[gb2] ? s2_1[gb2] : s2_0[gb2];
		end
		assign cadd_s[ge][29:24] = c24 ? hi_l1 : hi_l0;

		wire c30 = g6[4] | (p6[4] & c24);
		wire [17:15] cb_hh0, cb_hh1;
		assign cb_hh0[15] = 1'b0;
		assign cb_hh0[16] = g2[15];
		assign cb_hh0[17] = g2[16] | (p2[16] & g2[15]);
		assign cb_hh1[15] = 1'b1;
		assign cb_hh1[16] = g2[15] | p2[15];
		assign cb_hh1[17] = g2[16] | (p2[16] & (g2[15] | p2[15]));
		wire [35:30] hi_h0, hi_h1;
		for (gb2 = 15; gb2 < 18; gb2 = gb2 + 1) begin : g_shh
			assign hi_h0[2*gb2 +: 2] = cb_hh0[gb2] ? s2_1[gb2] : s2_0[gb2];
			assign hi_h1[2*gb2 +: 2] = cb_hh1[gb2] ? s2_1[gb2] : s2_0[gb2];
		end
		assign cadd_s[ge][35:30] = c30 ? hi_h1 : hi_h0;

		wire c36 = g12[2] | (p12[2] & c24);
		wire c42_g = g6[6] | (p6[6] & g12[2]);
		wire c42_p = p6[6] & p12[2];
		wire c42   = c42_g | (c42_p & c24);
		wire [20:18] cb_tl0, cb_tl1;
		assign cb_tl0[18] = 1'b0;
		assign cb_tl0[19] = g2[18];
		assign cb_tl0[20] = g2[19] | (p2[19] & g2[18]);
		assign cb_tl1[18] = 1'b1;
		assign cb_tl1[19] = g2[18] | p2[18];
		assign cb_tl1[20] = g2[19] | (p2[19] & (g2[18] | p2[18]));
		wire [41:36] top_l0, top_l1;
		for (gb2 = 18; gb2 < 21; gb2 = gb2 + 1) begin : g_stl
			assign top_l0[2*gb2 +: 2] = cb_tl0[gb2] ? s2_1[gb2] : s2_0[gb2];
			assign top_l1[2*gb2 +: 2] = cb_tl1[gb2] ? s2_1[gb2] : s2_0[gb2];
		end
		assign cadd_s[ge][41:36] = c36 ? top_l1 : top_l0;

		wire [23:21] cb_th0, cb_th1;
		assign cb_th0[21] = 1'b0;
		assign cb_th0[22] = g2[21];
		assign cb_th0[23] = g2[22] | (p2[22] & g2[21]);
		assign cb_th1[21] = 1'b1;
		assign cb_th1[22] = g2[21] | p2[21];
		assign cb_th1[23] = g2[22] | (p2[22] & (g2[21] | p2[21]));
		wire [47:42] top_h0, top_h1;
		for (gb2 = 21; gb2 < 24; gb2 = gb2 + 1) begin : g_sth
			assign top_h0[2*gb2 +: 2] = cb_th0[gb2] ? s2_1[gb2] : s2_0[gb2];
			assign top_h1[2*gb2 +: 2] = cb_th1[gb2] ? s2_1[gb2] : s2_0[gb2];
		end
		assign cadd_s[ge][47:42] = c42 ? top_h1 : top_h0;
		assign cadd_co_un[ge]    = (&u2_0) & (&u2_1) & g12[3] & p12[3];
	end
	endgenerate
	assign eval_carry_unused    = {6{&cadd_co_un}};
	assign cadd_co_un[20:18]    = 3'b000;
	assign step_carry_unused    = 6'd0;
	assign init_carry_unused    = 6'd0;
	assign init_ab8_carry_unused = ab_co_un;
`endif

	/* Any edge where E_max is further outside than lowm reach means all sample points are outside */
	wire [2:0] edge_outside;
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
	wire [2:0] edge_outside_b;
`endif
`endif
	generate
	for (ge = 0; ge < 3; ge = ge + 1) begin : g_edge_out
		wire [47:0] eo_or = r_emax[ge] | lm[ge];
		wire [15:0] eo_and3;
		genvar geo;
		for (geo = 0; geo < 16; geo = geo + 1) begin : g_eo3
`ifdef SYNTH_KINTEX7
			LUT6 #(.INIT(64'hEEE0_EEE0_EEE0_0000)) u_eo3 (
				.I0(r_emax[ge][3*geo + 0]), .I1(lm[ge][3*geo + 0]),
				.I2(r_emax[ge][3*geo + 1]), .I3(lm[ge][3*geo + 1]),
				.I4(r_emax[ge][3*geo + 2]), .I5(lm[ge][3*geo + 2]),
				.O(eo_and3[geo])
			);
`else
			assign eo_and3[geo] = &(r_emax[ge][3*geo +: 3] | lm[ge][3*geo +: 3]);
`endif
		end
		wire eo_6a = &eo_and3[5:0];
		wire eo_6b = &eo_and3[11:6];
		wire eo_4  = &eo_and3[15:12];
		(* keep = "true" *) wire eo_ge = r_emax[ge][47] && !(eo_6a && eo_6b && eo_4);
		assign edge_outside[ge] = eo_ge;
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
		assign edge_outside_b[ge] = r_emax_eo_47[ge] && !(eo_6a && eo_6b && eo_4);
`endif
`endif
	end
	endgenerate
	wire tile_outside   = |edge_outside;
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
	wire tile_outside_b = |edge_outside_b;
`endif
`endif

	/* All edges where E_min > lowm means all sample points in tile are unconditionally inside */
	wire [2:0] inside_bo;
`ifdef SYNTH_KINTEX7
	wire [143:0] inside_d_unused;
	generate
	for (ge = 0; ge < 3; ge = ge + 1) begin : g_inside_cmp
		am_sub #(.W(48)) u_ins (.a(lm[ge]), .b(r_emin[ge]), .bi(1'b0), .d(inside_d_unused[48 * ge +: 48]), .bo(inside_bo[ge]));
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [143:0] inside_d_unused;
	generate
	for (ge = 0; ge < 3; ge = ge + 1) begin : g_inside_cmp
		am_sub #(.W(48)) u_ins (.a(lm[ge]), .b(r_emin[ge]), .bi(1'b0), .d(inside_d_unused[48 * ge +: 48]), .bo(inside_bo[ge]));
	end
	endgenerate
`else
	wire inside_d_unused = 1'b0;
	generate
	for (ge = 0; ge < 3; ge = ge + 1) begin : g_inside_cmp_lut
		wire [47:0] cg = (~lm[ge]) & r_emin[ge];
		wire [47:0] cp = (~lm[ge]) | r_emin[ge];
		wire [23:0] g2, p2;
		genvar g2c;
		for (g2c = 0; g2c < 24; g2c = g2c + 1) begin : g_c2
			assign p2[g2c] = cp[2*g2c+1] & cp[2*g2c];
			assign g2[g2c] = cg[2*g2c+1] | (cp[2*g2c+1] & cg[2*g2c]);
		end
		/* 2 -> 4 -> 8 -> 16 -> 48 balanced binary tree (<= 10 cmos3) */
		wire [11:0] g4, p4;
		for (g2c = 0; g2c < 12; g2c = g2c + 1) begin : g_c4
			assign p4[g2c] = p2[2*g2c+1] & p2[2*g2c];
			assign g4[g2c] = g2[2*g2c+1] | (p2[2*g2c+1] & g2[2*g2c]);
		end
		wire [5:0] g8, p8;
		for (g2c = 0; g2c < 6; g2c = g2c + 1) begin : g_c8
			assign p8[g2c] = p4[2*g2c+1] & p4[2*g2c];
			assign g8[g2c] = g4[2*g2c+1] | (p4[2*g2c+1] & g4[2*g2c]);
		end
		wire [2:0] g16, p16;
		for (g2c = 0; g2c < 3; g2c = g2c + 1) begin : g_c16
			assign p16[g2c] = p8[2*g2c+1] & p8[2*g2c];
			assign g16[g2c] = g8[2*g2c+1] | (p8[2*g2c+1] & g8[2*g2c]);
		end
		wire p32_hi = p16[2] & p16[1];
		wire g32_hi = g16[2] | (p16[2] & g16[1]);
		assign inside_bo[ge] = g32_hi | (p32_hi & g16[0]);
		wire unused_ins_p = p16[0];
	end
	endgenerate
`endif
	wire [2:0] in_ok = {lm[2][47] || inside_bo[2], lm[1][47] || inside_bo[1], lm[0][47] || inside_bo[0]};
	wire all_inside = !r_emin[0][47] && !r_emin[1][47] && !r_emin[2][47] && (&in_ok);

	/* Stepping arithmetic for coordinates */
	wire [15:0] tx_next;
	wire [15:0] ty_next;
	wire [1:0] coord_carry_unused;
	am_add #(.W(16)) u_tx_next (.a(tile_x), .b(16'd8), .ci(1'b0), .s(tx_next), .co(coord_carry_unused[0]));
	am_add #(.W(16)) u_ty_next (.a(tile_y), .b(16'd8), .ci(1'b0), .s(ty_next), .co(coord_carry_unused[1]));
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
	wire [15:0] tx_next_re;
	wire tx_re_co_un;
	am_add #(.W(16)) u_tx_next_re (.a(tile_x_re), .b(16'd8), .ci(1'b0), .s(tx_next_re), .co(tx_re_co_un));
`endif
`endif

	wire row_end_lt, last_tile_lt, tx_lt_bx0, tx_gt_bx1, ty_lt_by0, ty_gt_by1;
	function automatic lt16_u;
		input [15:0] a, b;
		reg [7:0] lt2, eq2;
		reg [3:0] lt4, eq4;
		reg [1:0] lt8, eq8;
		integer k2;
		begin
			for (k2 = 0; k2 < 8; k2 = k2 + 1) begin
				lt2[k2] = (~a[2*k2+1] & b[2*k2+1]) | ((a[2*k2+1] ~^ b[2*k2+1]) & (~a[2*k2] & b[2*k2]));
				eq2[k2] = (a[2*k2 +: 2] == b[2*k2 +: 2]);
			end
			for (k2 = 0; k2 < 4; k2 = k2 + 1) begin
				lt4[k2] = lt2[2*k2+1] | (eq2[2*k2+1] & lt2[2*k2]);
				eq4[k2] = eq2[2*k2+1] & eq2[2*k2];
			end
			lt8[0] = lt4[1] | (eq4[1] & lt4[0]);
			eq8[0] = eq4[1] & eq4[0];
			lt8[1] = lt4[3] | (eq4[3] & lt4[2]);
			eq8[1] = eq4[3] & eq4[2];
			lt16_u = lt8[1] | (eq8[1] & lt8[0]);
		end
	endfunction
`ifdef SYNTH_KINTEX7
	wire [15:0] cmp_d0, cmp_d1, cmp_d2, cmp_d3, cmp_d4, cmp_d5;
	am_sub #(.W(16)) u_re_cmp  (.a(r_tx_next), .b(bx1),       .bi(1'b0), .d(cmp_d0), .bo(row_end_lt));
	am_sub #(.W(16)) u_lt_cmp  (.a(r_ty_next), .b(by1),       .bi(1'b0), .d(cmp_d1), .bo(last_tile_lt));
	am_sub #(.W(16)) u_tbx0    (.a(tile_x),    .b(bx0),       .bi(1'b0), .d(cmp_d2), .bo(tx_lt_bx0));
	am_sub #(.W(16)) u_tbx1    (.a(bx1),       .b(r_tx_next), .bi(1'b0), .d(cmp_d3), .bo(tx_gt_bx1));
	am_sub #(.W(16)) u_tby0    (.a(tile_y),    .b(by0),       .bi(1'b0), .d(cmp_d4), .bo(ty_lt_by0));
	am_sub #(.W(16)) u_tby1    (.a(by1),       .b(r_ty_next), .bi(1'b0), .d(cmp_d5), .bo(ty_gt_by1));
	wire unused_cmp_d = &{1'b0, cmp_d0, cmp_d1, cmp_d2, cmp_d3, cmp_d4, cmp_d5};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [15:0] cmp_d0, cmp_d1, cmp_d2, cmp_d3, cmp_d4, cmp_d5;
	am_sub #(.W(16)) u_re_cmp  (.a(r_tx_next), .b(bx1),       .bi(1'b0), .d(cmp_d0), .bo(row_end_lt));
	am_sub #(.W(16)) u_lt_cmp  (.a(r_ty_next), .b(by1),       .bi(1'b0), .d(cmp_d1), .bo(last_tile_lt));
	am_sub #(.W(16)) u_tbx0    (.a(tile_x),    .b(bx0),       .bi(1'b0), .d(cmp_d2), .bo(tx_lt_bx0));
	am_sub #(.W(16)) u_tbx1    (.a(bx1),       .b(r_tx_next), .bi(1'b0), .d(cmp_d3), .bo(tx_gt_bx1));
	am_sub #(.W(16)) u_tby0    (.a(tile_y),    .b(by0),       .bi(1'b0), .d(cmp_d4), .bo(ty_lt_by0));
	am_sub #(.W(16)) u_tby1    (.a(by1),       .b(r_ty_next), .bi(1'b0), .d(cmp_d5), .bo(ty_gt_by1));
	wire unused_cmp_d = &{1'b0, cmp_d0, cmp_d1, cmp_d2, cmp_d3, cmp_d4, cmp_d5};
`else
	assign row_end_lt   = lt16_u(r_tx_next, bx1);
	assign last_tile_lt = lt16_u(r_ty_next, by1);
	assign tx_lt_bx0    = lt16_u(tile_x,    bx0);
	assign tx_gt_bx1    = lt16_u(bx1,       r_tx_next);
	assign ty_lt_by0    = lt16_u(tile_y,    by0);
	assign ty_gt_by1    = lt16_u(by1,       r_ty_next);
	wire unused_cmp_d = 1'b0;
`endif
	wire row_end = !row_end_lt;
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
	wire last_tile_a = row_end_re[0] && !last_tile_lt;
	wire last_tile_b = row_end_re[1] && !lt16_u(r_ty_next, by1);
`endif
`endif
	wire last_tile   = row_end && !last_tile_lt;

	/* Check if tile is fully within bounding box (no scissor/bbox clipping of corners) */
`ifdef SYNTH_KINTEX7
	wire tile_in_bbox = !tx_lt_bx0 && !tx_gt_bx1 && !ty_lt_by0 && !ty_gt_by1;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire tile_in_bbox = !tx_lt_bx0 && !tx_gt_bx1 && !ty_lt_by0 && !ty_gt_by1;
`else
	wire tile_in_bbox = !r_tx_lt_bx0 && !tx_gt_bx1 && !r_ty_lt_by0 && !ty_gt_by1;
`endif
	wire trivial_fast = !r_emin[0][47] && !r_emin[1][47] && !r_emin[2][47] && tile_in_bbox;
	wire is_trivial = trivial_fast && (&in_ok);

	/* Stepping arithmetic & delta prep handled above via g_cadd48 under !SYNTH_KINTEX7 */

`ifdef SYNTH_KINTEX7
	(* equivalent_register_removal = "no" *) reg [8:0] bx0_0_leaf;
	(* equivalent_register_removal = "no" *) reg [8:0] by0_0_leaf;
	(* keep = "true", dont_touch = "true" *) wire we_bx0_b, we_by0_b;
	LUT1 #(.INIT(2'h2)) u_we_bx0_b (.I0(we_bbox_raw), .O(we_bx0_b));
	LUT1 #(.INIT(2'h2)) u_we_by0_b (.I0(we_bbox_raw), .O(we_by0_b));
	always @(posedge clk) begin
		if (we_bx0_b) bx0_0_leaf <= {9{bbox_min_x[0]}};
		if (we_by0_b) by0_0_leaf <= {9{bbox_min_y[0]}};
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *) wire [8:0] bx0_0_leaf;
	(* keep = "true", dont_touch = "true" *) wire [8:0] by0_0_leaf;
	genvar g_b0;
	generate
		for (g_b0 = 0; g_b0 < 9; g_b0 = g_b0 + 1) begin : g_b0_buf
			assign bx0_0_leaf[g_b0] = bx0[0];
			assign by0_0_leaf[g_b0] = by0[0];
		end
	endgenerate
`endif

	wire signed [47:0] init_e_sub [0:2];
	wire signed [47:0] init_er [0:2];
	wire [2:0] init_er_carry_unused;
	wire [15:0] init_lo_d [0:2];
	wire [2:0]  init_lo_bo;
	wire [15:0] init_m0_w [0:2];
	wire [15:0] init_m1_w [0:2];
	wire [2:0]  init_mbo0_w, init_mbo1_w;
	wire [15:0] init_h0_w [0:2];
	wire [15:0] init_h1_w [0:2];
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
	(* extract_reset = "no" *) reg [47:0] r_init_e_sub [0:2];
	(* extract_reset = "no" *) reg [15:0] r_init_er_lo [0:2];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg r_init_bo16_lo [0:2];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg r_init_bo16_hi [0:2];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg r_init_bo16_c0 [0:2];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg r_init_bo16_c1 [0:2];
	(* extract_reset = "no" *) reg [15:0] r_init_m0    [0:2];
	(* extract_reset = "no" *) reg [15:0] r_init_m1    [0:2];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg r_init_mbo0_lo [0:2];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg r_init_mbo0_hi [0:2];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg r_init_mbo1_lo [0:2];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg r_init_mbo1_hi [0:2];
	(* extract_reset = "no" *) reg [15:0] r_init_h0    [0:2];
	(* extract_reset = "no" *) reg [15:0] r_init_h1    [0:2];
`endif
	generate
	for (ge = 0; ge < 3; ge = ge + 1) begin : g_init_er
`ifdef SYNTH_KINTEX7
		wire [47:0] init_e_sub_comb;
		genvar gsk;
		for (gsk = 0; gsk < 3; gsk = gsk + 1) begin : g_sub_sl
			wire bx0_s = bx0_0_leaf[ge * 3 + gsk];
			wire by0_s = by0_0_leaf[ge * 3 + gsk];
			assign init_e_sub_comb[gsk*16 +: 16] = (bx0_s && by0_s) ? ab8[ge][gsk*16 +: 16] :
			                                       bx0_s ? a8[ge][gsk*16 +: 16] :
			                                       by0_s ? b8[ge][gsk*16 +: 16] : 16'd0;
		end
		assign init_e_sub[ge] = init_e_sub_comb;
		assign init_lo_d[ge] = 16'd0;
		assign init_lo_bo[ge] = 1'b0;
		assign init_m0_w[ge] = 16'd0;
		assign init_m1_w[ge] = 16'd0;
		assign init_mbo0_w[ge] = 1'b0;
		assign init_mbo1_w[ge] = 1'b0;
		assign init_h0_w[ge]   = 16'd0;
		assign init_h1_w[ge]   = 16'd0;
		am_sub #(.W(48)) u_init_er (.a(er[ge]), .b(init_e_sub[ge]), .bi(1'b0), .d(init_er[ge]),
			.bo(init_er_carry_unused[ge]));
`elsif SYNTH_KINTEX_ULTRASCALE
		wire [47:0] init_e_sub_comb;
		genvar gsk;
		for (gsk = 0; gsk < 3; gsk = gsk + 1) begin : g_sub_sl
			wire bx0_s = bx0_0_leaf[ge * 3 + gsk];
			wire by0_s = by0_0_leaf[ge * 3 + gsk];
			assign init_e_sub_comb[gsk*16 +: 16] = (bx0_s && by0_s) ? ab8[ge][gsk*16 +: 16] :
			                                       bx0_s ? a8[ge][gsk*16 +: 16] :
			                                       by0_s ? b8[ge][gsk*16 +: 16] : 16'd0;
		end
		assign init_e_sub[ge] = init_e_sub_comb;
		assign init_lo_d[ge] = 16'd0;
		assign init_lo_bo[ge] = 1'b0;
		assign init_m0_w[ge] = 16'd0;
		assign init_m1_w[ge] = 16'd0;
		assign init_mbo0_w[ge] = 1'b0;
		assign init_mbo1_w[ge] = 1'b0;
		assign init_h0_w[ge]   = 16'd0;
		assign init_h1_w[ge]   = 16'd0;
		am_sub #(.W(48)) u_init_er (.a(er[ge]), .b(init_e_sub[ge]), .bi(1'b0), .d(init_er[ge]),
			.bo(init_er_carry_unused[ge]));
`else
		assign init_e_sub[ge] = r_init_e_sub[ge];
		/* Fast 4+4+4+4 CLA for [15:0] (<= 10 cmos3) */
		wire [15:0] il_a = er[ge][15:0];
		wire [15:0] il_b = init_e_sub[ge][15:0];
		wire [15:0] il_bg = (~il_a) & il_b;
		wire [15:0] il_bp = (~il_a) | il_b;
		wire [7:0] il_g2, il_p2, il_u0, il_u1;
		wire [1:0] il_d0 [0:7];
		wire [1:0] il_d1 [0:7];
		genvar gl2;
		for (gl2 = 0; gl2 < 8; gl2 = gl2 + 1) begin : g_il_2b
			assign il_p2[gl2] = il_bp[2*gl2+1] & il_bp[2*gl2];
			assign il_g2[gl2] = il_bg[2*gl2+1] | (il_bp[2*gl2+1] & il_bg[2*gl2]);
			am_sub #(.W(2)) u_il_d0 (.a(il_a[2*gl2 +: 2]), .b(il_b[2*gl2 +: 2]), .bi(1'b0), .d(il_d0[gl2]), .bo(il_u0[gl2]));
			am_sub #(.W(2)) u_il_d1 (.a(il_a[2*gl2 +: 2]), .b(il_b[2*gl2 +: 2]), .bi(1'b1), .d(il_d1[gl2]), .bo(il_u1[gl2]));
		end
		wire [3:0] il_g4, il_p4;
		for (gl2 = 0; gl2 < 4; gl2 = gl2 + 1) begin : g_il_4b
			assign il_p4[gl2] = il_p2[2*gl2+1] & il_p2[2*gl2];
			assign il_g4[gl2] = il_g2[2*gl2+1] | (il_p2[2*gl2+1] & il_g2[2*gl2]);
		end
		wire il_bo8 = il_g4[1] | (il_p4[1] & il_g4[0]);
		wire [7:0] il_bo;
		assign il_bo[0] = 1'b0;
		assign il_bo[1] = il_g2[0];
		assign il_bo[2] = il_g4[0];
		assign il_bo[3] = il_g2[2] | (il_p2[2] & il_g4[0]);
		assign il_bo[4] = 1'b0;
		assign il_bo[5] = il_g2[4];
		assign il_bo[6] = il_g4[2];
		assign il_bo[7] = il_g2[6] | (il_p2[6] & il_g4[2]);
		wire [7:0] il_lo, il_hi0, il_hi1;
		for (gl2 = 0; gl2 < 4; gl2 = gl2 + 1) begin : g_il_ml
			assign il_lo[2*gl2 +: 2] = il_bo[gl2] ? il_d1[gl2] : il_d0[gl2];
		end
		for (gl2 = 4; gl2 < 8; gl2 = gl2 + 1) begin : g_il_mh
			assign il_hi0[2*(gl2-4) +: 2] = il_bo[gl2] ? il_d1[gl2] : il_d0[gl2];
			wire b1_i = (gl2 == 4) ? 1'b1 : (gl2 == 5) ? (il_g2[4] | il_p2[4]) : (gl2 == 6) ? (il_g4[2] | il_p4[2]) : (il_g2[6] | (il_p2[6] & (il_g4[2] | il_p4[2])));
			assign il_hi1[2*(gl2-4) +: 2] = b1_i ? il_d1[gl2] : il_d0[gl2];
		end
		assign init_lo_d[ge]  = {il_bo8 ? il_hi1 : il_hi0, il_lo};
		assign init_lo_bo[ge] = (il_g4[3] | (il_p4[3] & il_g4[2]) | (il_p4[3] & il_p4[2] & il_bo8)) | (1'b0 & ((&il_u0) & (&il_u1)));

		/* Fast 4+4+4+4 CLA/select for [31:16] with bi=0 and bi=1 (<= 10 cmos3) */
		wire [15:0] im_a = er[ge][31:16];
		wire [15:0] im_b = init_e_sub[ge][31:16];
		wire [15:0] im_bg = (~im_a) & im_b;
		wire [15:0] im_bp = (~im_a) | im_b;
		wire [7:0] im_g2, im_p2, im_u0, im_u1;
		wire [1:0] im_d0 [0:7];
		wire [1:0] im_d1 [0:7];
		genvar gm2;
		for (gm2 = 0; gm2 < 8; gm2 = gm2 + 1) begin : g_im_2b
			assign im_p2[gm2] = im_bp[2*gm2+1] & im_bp[2*gm2];
			assign im_g2[gm2] = im_bg[2*gm2+1] | (im_bp[2*gm2+1] & im_bg[2*gm2]);
			am_sub #(.W(2)) u_im_d0 (.a(im_a[2*gm2 +: 2]), .b(im_b[2*gm2 +: 2]), .bi(1'b0), .d(im_d0[gm2]), .bo(im_u0[gm2]));
			am_sub #(.W(2)) u_im_d1 (.a(im_a[2*gm2 +: 2]), .b(im_b[2*gm2 +: 2]), .bi(1'b1), .d(im_d1[gm2]), .bo(im_u1[gm2]));
		end
		wire [3:0] im_g4, im_p4;
		for (gm2 = 0; gm2 < 4; gm2 = gm2 + 1) begin : g_im_4b
			assign im_p4[gm2] = im_p2[2*gm2+1] & im_p2[2*gm2];
			assign im_g4[gm2] = im_g2[2*gm2+1] | (im_p2[2*gm2+1] & im_g2[2*gm2]);
		end
		wire im_b8_0 = im_g4[1] | (im_p4[1] & im_g4[0]);
		wire im_b8_1 = im_g4[1] | (im_p4[1] & (im_g4[0] | im_p4[0]));
		wire im_g8_1 = im_g4[3] | (im_p4[3] & im_g4[2]);
		wire im_p8_1 = im_p4[3] & im_p4[2];
		wire im_b16_0 = im_g8_1 | (im_p8_1 & im_b8_0);
		wire im_b16_1 = im_b16_0 | (im_p8_1 & im_p4[1] & im_p4[0]);
		wire [7:0] im_bo0, im_bo1;
		assign im_bo0[0] = 1'b0;
		assign im_bo0[1] = im_g2[0];
		assign im_bo0[2] = im_g4[0];
		assign im_bo0[3] = im_g2[2] | (im_p2[2] & im_g4[0]);
		assign im_bo0[4] = 1'b0;
		assign im_bo0[5] = im_g2[4];
		assign im_bo0[6] = im_g4[2];
		assign im_bo0[7] = im_g2[6] | (im_p2[6] & im_g4[2]);
		assign im_bo1[0] = 1'b1;
		assign im_bo1[1] = im_g2[0] | im_p2[0];
		assign im_bo1[2] = im_g4[0] | im_p4[0];
		assign im_bo1[3] = im_g2[2] | (im_p2[2] & (im_g4[0] | im_p4[0]));
		assign im_bo1[4] = 1'b1;
		assign im_bo1[5] = im_g2[4] | im_p2[4];
		assign im_bo1[6] = im_g4[2] | im_p4[2];
		assign im_bo1[7] = im_g2[6] | (im_p2[6] & (im_g4[2] | im_p4[2]));
		wire [7:0] im_lo0, im_lo1, im_hi0, im_hi1;
		for (gm2 = 0; gm2 < 4; gm2 = gm2 + 1) begin : g_im_ml
			assign im_lo0[2*gm2 +: 2] = im_bo0[gm2] ? im_d1[gm2] : im_d0[gm2];
			assign im_lo1[2*gm2 +: 2] = im_bo1[gm2] ? im_d1[gm2] : im_d0[gm2];
		end
		for (gm2 = 4; gm2 < 8; gm2 = gm2 + 1) begin : g_im_mh
			assign im_hi0[2*(gm2-4) +: 2] = im_bo0[gm2] ? im_d1[gm2] : im_d0[gm2];
			assign im_hi1[2*(gm2-4) +: 2] = im_bo1[gm2] ? im_d1[gm2] : im_d0[gm2];
		end
		assign init_m0_w[ge]   = {im_b8_0 ? im_hi1 : im_hi0, im_lo0};
		assign init_m1_w[ge]   = {im_b8_1 ? im_hi1 : im_hi0, im_lo1};
		assign init_mbo0_w[ge] = im_b16_0 | (1'b0 & ((&im_u0) & (&im_u1)));
		assign init_mbo1_w[ge] = im_b16_1;

		/* Compute [47:32] speculative init_h0/h1 in S_INIT in parallel with [31:16] (<= 10 cmos3) */
		wire [15:0] ih_a = er[ge][47:32];
		wire [15:0] ih_b = init_e_sub[ge][47:32];
		wire [15:0] ih_bg = (~ih_a) & ih_b;
		wire [15:0] ih_bp = (~ih_a) | ih_b;
		wire [7:0] ih_g2, ih_p2, ih_u0, ih_u1;
		wire [1:0] ih_d0 [0:7];
		wire [1:0] ih_d1 [0:7];
		genvar gb2;
		for (gb2 = 0; gb2 < 8; gb2 = gb2 + 1) begin : g_ih_2b
			assign ih_p2[gb2] = ih_bp[2*gb2+1] & ih_bp[2*gb2];
			assign ih_g2[gb2] = ih_bg[2*gb2+1] | (ih_bp[2*gb2+1] & ih_bg[2*gb2]);
			am_sub #(.W(2)) u_ih_d0 (.a(ih_a[2*gb2 +: 2]), .b(ih_b[2*gb2 +: 2]), .bi(1'b0), .d(ih_d0[gb2]), .bo(ih_u0[gb2]));
			am_sub #(.W(2)) u_ih_d1 (.a(ih_a[2*gb2 +: 2]), .b(ih_b[2*gb2 +: 2]), .bi(1'b1), .d(ih_d1[gb2]), .bo(ih_u1[gb2]));
		end
		wire [3:0] ih_g4, ih_p4;
		for (gb2 = 0; gb2 < 4; gb2 = gb2 + 1) begin : g_ih_4b
			assign ih_p4[gb2] = ih_p2[2*gb2+1] & ih_p2[2*gb2];
			assign ih_g4[gb2] = ih_g2[2*gb2+1] | (ih_p2[2*gb2+1] & ih_g2[2*gb2]);
		end
		wire [7:0] ih_bo0, ih_bo1;
		wire ih_b8_0 = ih_g4[1] | (ih_p4[1] & ih_g4[0]);
		wire ih_b8_1 = ih_g4[1] | (ih_p4[1] & (ih_g4[0] | ih_p4[0]));
		assign ih_bo0[0] = 1'b0;
		assign ih_bo0[1] = ih_g2[0];
		assign ih_bo0[2] = ih_g4[0];
		assign ih_bo0[3] = ih_g2[2] | (ih_p2[2] & ih_g4[0]);
		assign ih_bo1[0] = 1'b1;
		assign ih_bo1[1] = ih_g2[0] | ih_p2[0];
		assign ih_bo1[2] = ih_g4[0] | ih_p4[0];
		assign ih_bo1[3] = ih_g2[2] | (ih_p2[2] & (ih_g4[0] | ih_p4[0]));

		assign ih_bo0[4] = 1'b0;
		assign ih_bo0[5] = ih_g2[4];
		assign ih_bo0[6] = ih_g4[2];
		assign ih_bo0[7] = ih_g2[6] | (ih_p2[6] & ih_g4[2]);
		assign ih_bo1[4] = 1'b1;
		assign ih_bo1[5] = ih_g2[4] | ih_p2[4];
		assign ih_bo1[6] = ih_g4[2] | ih_p4[2];
		assign ih_bo1[7] = ih_g2[6] | (ih_p2[6] & (ih_g4[2] | ih_p4[2]));

		wire [7:0] ih_lo0, ih_lo1, ih_hi0, ih_hi1;
		for (gb2 = 0; gb2 < 4; gb2 = gb2 + 1) begin : g_ih_mux_lo
			assign ih_lo0[2*gb2 +: 2] = ih_bo0[gb2] ? ih_d1[gb2] : ih_d0[gb2];
			assign ih_lo1[2*gb2 +: 2] = ih_bo1[gb2] ? ih_d1[gb2] : ih_d0[gb2];
		end
		for (gb2 = 4; gb2 < 8; gb2 = gb2 + 1) begin : g_ih_mux_hi
			assign ih_hi0[2*(gb2-4) +: 2] = ih_bo0[gb2] ? ih_d1[gb2] : ih_d0[gb2];
			assign ih_hi1[2*(gb2-4) +: 2] = ih_bo1[gb2] ? ih_d1[gb2] : ih_d0[gb2];
		end
		assign init_h0_w[ge] = {ih_b8_0 ? ih_hi1 : ih_hi0, ih_lo0};
		assign init_h1_w[ge] = {ih_b8_1 ? ih_hi1 : ih_hi0, ih_lo1};

		wire bo32_lo_w = r_init_bo16_c0[ge] ? r_init_mbo1_lo[ge] : r_init_mbo0_lo[ge];
		wire bo32_hi_w = r_init_bo16_c1[ge] ? r_init_mbo1_hi[ge] : r_init_mbo0_hi[ge];
		assign init_er[ge] = {
			bo32_hi_w ? r_init_h1[ge][15:8] : r_init_h0[ge][15:8],
			bo32_lo_w ? r_init_h1[ge][7:0]  : r_init_h0[ge][7:0],
			r_init_bo16_hi[ge] ? r_init_m1[ge][15:8] : r_init_m0[ge][15:8],
			r_init_bo16_lo[ge] ? r_init_m1[ge][7:0]  : r_init_m0[ge][7:0],
			r_init_er_lo[ge]
		};
		assign init_er_carry_unused[ge] = (&ih_u0) & (&ih_u1) & ih_g4[3] & ih_p4[3];
`endif
	end
	endgenerate

	integer k;
`ifdef SYNTH_KINTEX7
	assign tri_ready = (st_c1 == S_IDLE);
	assign busy = (st_c1 != S_IDLE);
`elsif SYNTH_KINTEX_ULTRASCALE
	assign tri_ready = (st_c1 == S_IDLE);
	assign busy = (st_c1 != S_IDLE);
`else
`ifdef SYNTH_ASIC
	assign tri_ready = st_idle[8];
	assign busy = !st_idle[15];
	assign busy_b = st_busy_b | st_init0[11:2];
`else
	assign tri_ready = st_idle[9];
	assign busy = !st_idle[9];
`endif
`endif

`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) wire we_bx0, we_by0, we_bx1, we_by1;
	wire we_bbox_raw = (st_c1 == S_IDLE) && tri_valid;
	LUT1 #(.INIT(2'h2)) u_we_bx0 (.I0(we_bbox_raw), .O(we_bx0));
	LUT1 #(.INIT(2'h2)) u_we_by0 (.I0(we_bbox_raw), .O(we_by0));
	LUT1 #(.INIT(2'h2)) u_we_bx1 (.I0(we_bbox_raw), .O(we_bx1));
	LUT1 #(.INIT(2'h2)) u_we_by1 (.I0(we_bbox_raw), .O(we_by1));
	always @(posedge clk) if (we_bx0) bx0 <= bbox_min_x;
	always @(posedge clk) if (we_by0) by0 <= bbox_min_y;
	always @(posedge clk) if (we_bx1) bx1 <= bbox_max_x;
	always @(posedge clk) if (we_by1) by1 <= bbox_max_y;

	(* keep = "true", dont_touch = "true" *) wire we_tx_next, we_ty_next;
	wire we_txy_raw = (st_c2 == S_WALK);
	LUT1 #(.INIT(2'h2)) u_we_tx (.I0(we_txy_raw), .O(we_tx_next));
	LUT1 #(.INIT(2'h2)) u_we_ty (.I0(we_txy_raw), .O(we_ty_next));
	always @(posedge clk) if (we_tx_next) r_tx_next <= tx_next;
	always @(posedge clk) if (we_ty_next) r_ty_next <= ty_next;

	wire [8:0] we_walk_emax_leaf, we_walk_emin_leaf;
	wire [8:0] we_walk_er_nx_leaf, we_walk_ec_nx_leaf;
	wire [8:0] we_init_dmax_leaf, we_init_dmin_leaf;
	wire [8:0] we_init_er_leaf_lo, we_init_er_leaf_hi, we_init_ec_leaf_lo, we_init_ec_leaf_hi;
	wire [8:0] we_idle_a_leaf, we_idle_a_rep_leaf, we_idle_b_leaf, we_idle_b_rep_leaf, we_idle_ab_leaf;
	wire [8:0] we_idle_er_leaf_lo, we_idle_er_leaf_hi, we_idle_ec_leaf_lo, we_idle_ec_leaf_hi;
	wire [8:0] we_lm_leaf;
	wire [8:0] we_step_er_leaf, we_step_ec_leaf;
	wire [2:0] we_walk_mid, we_init_mid, we_init_mid_b, we_idle_mid, we_idle_mid_b, we_step_mid;
	(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wwm0 (.I0(st_c2 == S_WALK), .O(we_walk_mid[0]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wwm1 (.I0(st_c2 == S_WALK), .O(we_walk_mid[1]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wwm2 (.I0(st_c2 == S_WALK), .O(we_walk_mid[2]));

	(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wim0 (.I0(st_c1 == S_INIT), .O(we_init_mid[0]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wim1 (.I0(st_c1 == S_INIT), .O(we_init_mid[1]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wim2 (.I0(st_c1 == S_INIT), .O(we_init_mid[2]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wimb0 (.I0(st_c1 == S_INIT), .O(we_init_mid_b[0]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wimb1 (.I0(st_c1 == S_INIT), .O(we_init_mid_b[1]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wimb2 (.I0(st_c1 == S_INIT), .O(we_init_mid_b[2]));

	(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wid0 (.I0((st_c3 == S_IDLE) && tri_valid), .O(we_idle_mid[0]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wid1 (.I0((st_c3 == S_IDLE) && tri_valid), .O(we_idle_mid[1]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wid2 (.I0((st_c3 == S_IDLE) && tri_valid), .O(we_idle_mid[2]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_widb0 (.I0((st_c3 == S_IDLE) && tri_valid), .O(we_idle_mid_b[0]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_widb1 (.I0((st_c3 == S_IDLE) && tri_valid), .O(we_idle_mid_b[1]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_widb2 (.I0((st_c3 == S_IDLE) && tri_valid), .O(we_idle_mid_b[2]));

	wire step_advance = ((st_c3 == S_STEP) && r_tile_outside && !r_last_tile) ||
	                    ((st_c3 == S_WAIT) && tile_ready && !r_last_tile);
	(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wsm0 (.I0(step_advance), .O(we_step_mid[0]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wsm1 (.I0(step_advance), .O(we_step_mid[1]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wsm2 (.I0(step_advance), .O(we_step_mid[2]));

	(* dont_touch = "true" *) wire [8:0] r_row_end_b, r_row_end_b2;
	genvar grre;
	generate
		for (grre = 0; grre < 9; grre = grre + 1) begin : g_rre
			LUT1 #(.INIT(2'h2)) u_rre  (.I0(r_row_end), .O(r_row_end_b[grre]));
			LUT1 #(.INIT(2'h2)) u_rre2 (.I0(r_row_end), .O(r_row_end_b2[grre]));
		end
	endgenerate

	genvar gck;
	generate
		for (gck = 0; gck < 9; gck = gck + 1) begin : g_coarse_we_leaf
			localparam integer EK = gck / 3;
			localparam integer SK = gck % 3;
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wwl_emx (.I0(we_walk_mid[EK]), .O(we_walk_emax_leaf[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wwl_emn (.I0(we_walk_mid[EK]), .O(we_walk_emin_leaf[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wwl_ern (.I0(we_walk_mid[EK]), .O(we_walk_er_nx_leaf[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wwl_ecn (.I0(we_walk_mid[EK]), .O(we_walk_ec_nx_leaf[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wil_dmx (.I0(we_init_mid[EK]), .O(we_init_dmax_leaf[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wil_dmn (.I0(we_init_mid[EK]), .O(we_init_dmin_leaf[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wil_er_l(.I0(we_init_mid[EK]), .O(we_init_er_leaf_lo[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wil_er_h(.I0(we_init_mid_b[EK]), .O(we_init_er_leaf_hi[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wil_ec_l(.I0(we_init_mid[EK]), .O(we_init_ec_leaf_lo[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wil_ec_h(.I0(we_init_mid_b[EK]), .O(we_init_ec_leaf_hi[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_w_l_a   (.I0(we_idle_mid[EK]), .O(we_idle_a_leaf[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_w_l_ar  (.I0(we_idle_mid[EK]), .O(we_idle_a_rep_leaf[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_w_l_b   (.I0(we_idle_mid[EK]), .O(we_idle_b_leaf[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_w_l_br  (.I0(we_idle_mid[EK]), .O(we_idle_b_rep_leaf[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_w_l_ab  (.I0(we_idle_mid_b[EK]), .O(we_idle_ab_leaf[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_w_l_er_l(.I0(we_idle_mid_b[EK]), .O(we_idle_er_leaf_lo[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_w_l_er_h(.I0(we_idle_mid_b[EK]), .O(we_idle_er_leaf_hi[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_w_l_ec_l(.I0(we_idle_mid_b[EK]), .O(we_idle_ec_leaf_lo[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_w_l_ec_h(.I0(we_idle_mid_b[EK]), .O(we_idle_ec_leaf_hi[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_w_lm    (.I0(we_idle_mid_b[EK] || we_init_mid_b[EK] || we_walk_mid[EK]), .O(we_lm_leaf[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wsler   (.I0(we_step_mid[EK]), .O(we_step_er_leaf[gck]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_wslec   (.I0(we_step_mid[EK]), .O(we_step_ec_leaf[gck]));

			wire [15:0] in_a8_k = (EK == 0) ? e0_a8[SK*16 +: 16] : (EK == 1) ? e1_a8[SK*16 +: 16] : e2_a8[SK*16 +: 16];
			wire [15:0] in_b8_k = (EK == 0) ? e0_b8[SK*16 +: 16] : (EK == 1) ? e1_b8[SK*16 +: 16] : e2_b8[SK*16 +: 16];
			wire [15:0] in_er_k = (EK == 0) ? e0_er[SK*16 +: 16] : (EK == 1) ? e1_er[SK*16 +: 16] : e2_er[SK*16 +: 16];
			wire [15:0] in_lm_k = (EK == 0) ? lowm0[SK*16 +: 16] : (EK == 1) ? lowm1[SK*16 +: 16] : lowm2[SK*16 +: 16];

			always @(posedge clk) begin
				if (we_idle_a_leaf[gck])
					a8[EK][SK*16 +: 16]  <= in_a8_k;
				if (we_idle_a_rep_leaf[gck] && (SK == 2))
					a8_neg_rep[EK] <= {12{in_a8_k[15]}};
				if (we_idle_b_leaf[gck])
					b8[EK][SK*16 +: 16]  <= in_b8_k;
				if (we_idle_b_rep_leaf[gck] && (SK == 2))
					b8_neg_rep[EK] <= {12{in_b8_k[15]}};
				if (we_idle_ab_leaf[gck])
					ab8[EK][SK*16 +: 16] <= init_ab8_comb[EK][SK*16 +: 16];
			end

			always @(posedge clk) begin
				if (we_init_dmax_leaf[gck])
					d_max[EK][SK*16 +: 16] <= init_dmax[EK][SK*16 +: 16];
				if (we_init_dmin_leaf[gck])
					d_min[EK][SK*16 +: 16] <= init_dmin[EK][SK*16 +: 16];
			end

			always @(posedge clk) begin
				if (we_walk_emax_leaf[gck])
					r_emax[EK][SK*16 +: 16]    <= e_max[EK][SK*16 +: 16];
				if (we_walk_emin_leaf[gck])
					r_emin[EK][SK*16 +: 16]    <= e_min[EK][SK*16 +: 16];
				if (we_walk_ec_nx_leaf[gck])
					r_ec_next[EK][SK*16 +: 16] <= ec_next[EK][SK*16 +: 16];
				if (we_walk_er_nx_leaf[gck])
					r_er_next[EK][SK*16 +: 16] <= er_next[EK][SK*16 +: 16];
			end

			always @(posedge clk) begin
				if (we_lm_leaf[gck]) begin
					lm[EK][SK*16 +: 16] <= in_lm_k;
				end
			end

			always @(posedge clk) begin
				if (we_idle_er_leaf_lo[gck]) begin
					er[EK][SK*16 +: 8] <= in_er_k[7:0];
				end else if (we_init_er_leaf_lo[gck]) begin
					er[EK][SK*16 +: 8] <= init_er[EK][SK*16 +: 8];
				end else if (we_step_er_leaf[gck] && r_row_end_b[gck]) begin
					er[EK][SK*16 +: 8] <= r_er_next[EK][SK*16 +: 8];
				end
				if (we_idle_er_leaf_hi[gck]) begin
					er[EK][SK*16+8 +: 8] <= in_er_k[15:8];
				end else if (we_init_er_leaf_hi[gck]) begin
					er[EK][SK*16+8 +: 8] <= init_er[EK][SK*16+8 +: 8];
				end else if (we_step_er_leaf[gck] && r_row_end_b[gck]) begin
					er[EK][SK*16+8 +: 8] <= r_er_next[EK][SK*16+8 +: 8];
				end
			end

			always @(posedge clk) begin
				if (we_idle_ec_leaf_lo[gck]) begin
					ec[EK][SK*16 +: 8] <= in_er_k[7:0];
				end else if (we_init_ec_leaf_lo[gck]) begin
					ec[EK][SK*16 +: 8] <= init_er[EK][SK*16 +: 8];
				end else if (we_step_ec_leaf[gck]) begin
					ec[EK][SK*16 +: 8] <= r_row_end_b[gck] ? r_er_next[EK][SK*16 +: 8] : r_ec_next[EK][SK*16 +: 8];
				end
				if (we_idle_ec_leaf_hi[gck]) begin
					ec[EK][SK*16+8 +: 8] <= in_er_k[15:8];
				end else if (we_init_ec_leaf_hi[gck]) begin
					ec[EK][SK*16+8 +: 8] <= init_er[EK][SK*16+8 +: 8];
				end else if (we_step_ec_leaf[gck]) begin
					ec[EK][SK*16+8 +: 8] <= r_row_end_b2[gck] ? r_er_next[EK][SK*16+8 +: 8] : r_ec_next[EK][SK*16+8 +: 8];
				end
			end
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *) wire we_bx0, we_by0, we_bx1, we_by1;
	wire we_bbox_raw = (st_c1 == S_IDLE) && tri_valid;
	assign we_bx0 = we_bbox_raw;
	assign we_by0 = we_bbox_raw;
	assign we_bx1 = we_bbox_raw;
	assign we_by1 = we_bbox_raw;
	always @(posedge clk) if (we_bx0) bx0 <= bbox_min_x;
	always @(posedge clk) if (we_by0) by0 <= bbox_min_y;
	always @(posedge clk) if (we_bx1) bx1 <= bbox_max_x;
	always @(posedge clk) if (we_by1) by1 <= bbox_max_y;

	(* keep = "true", dont_touch = "true" *) wire we_tx_next, we_ty_next;
	wire we_txy_raw = (st_c2 == S_WALK);
	assign we_tx_next = we_txy_raw;
	assign we_ty_next = we_txy_raw;
	always @(posedge clk) if (we_tx_next) r_tx_next <= tx_next;
	always @(posedge clk) if (we_ty_next) r_ty_next <= ty_next;

	wire [8:0] we_walk_emax_leaf, we_walk_emin_leaf;
	wire [8:0] we_walk_er_nx_leaf, we_walk_ec_nx_leaf;
	wire [8:0] we_init_dmax_leaf, we_init_dmin_leaf;
	wire [8:0] we_init_er_leaf_lo, we_init_er_leaf_hi, we_init_ec_leaf_lo, we_init_ec_leaf_hi;
	wire [8:0] we_idle_a_leaf, we_idle_a_rep_leaf, we_idle_b_leaf, we_idle_b_rep_leaf, we_idle_ab_leaf;
	wire [8:0] we_idle_er_leaf_lo, we_idle_er_leaf_hi, we_idle_ec_leaf_lo, we_idle_ec_leaf_hi;
	wire [8:0] we_lm_leaf;
	wire [8:0] we_step_er_leaf, we_step_ec_leaf;
	wire [2:0] we_walk_mid, we_init_mid, we_idle_mid, we_idle_mid_b, we_step_mid;
	assign we_walk_mid[0] = st_c2 == S_WALK;
	assign we_walk_mid[1] = st_c2 == S_WALK;
	assign we_walk_mid[2] = st_c2 == S_WALK;

	assign we_init_mid[0] = st_c1 == S_INIT;
	assign we_init_mid[1] = st_c1 == S_INIT;
	assign we_init_mid[2] = st_c1 == S_INIT;

	assign we_idle_mid[0] = (st_c3 == S_IDLE) && tri_valid;
	assign we_idle_mid[1] = (st_c3 == S_IDLE) && tri_valid;
	assign we_idle_mid[2] = (st_c3 == S_IDLE) && tri_valid;

	wire step_advance = ((st_c3 == S_STEP) && r_tile_outside && !r_last_tile) ||
	                    ((st_c3 == S_WAIT) && tile_ready && !r_last_tile);
	assign we_step_mid[0] = step_advance;
	assign we_step_mid[1] = step_advance;
	assign we_step_mid[2] = step_advance;

	(* dont_touch = "true" *) wire [8:0] r_row_end_b, r_row_end_b2;
	genvar grre;
	generate
		for (grre = 0; grre < 9; grre = grre + 1) begin : g_rre
			assign r_row_end_b[grre] = r_row_end;
			assign r_row_end_b2[grre] = r_row_end;
		end
	endgenerate

	genvar gck;
	generate
		for (gck = 0; gck < 9; gck = gck + 1) begin : g_coarse_we_leaf
			localparam integer EK = gck / 3;
			localparam integer SK = gck % 3;
			assign we_walk_emax_leaf[gck] = we_walk_mid[EK];
			assign we_walk_emin_leaf[gck] = we_walk_mid[EK];
			assign we_walk_er_nx_leaf[gck] = we_walk_mid[EK];
			assign we_walk_ec_nx_leaf[gck] = we_walk_mid[EK];
			assign we_init_dmax_leaf[gck] = we_init_mid[EK];
			assign we_init_dmin_leaf[gck] = we_init_mid[EK];
			assign we_init_er_leaf_lo[gck] = we_init_mid[EK];
			assign we_init_er_leaf_hi[gck] = we_init_mid[EK];
			assign we_init_ec_leaf_lo[gck] = we_init_mid[EK];
			assign we_init_ec_leaf_hi[gck] = we_init_mid[EK];
			assign we_idle_a_leaf[gck] = we_idle_mid[EK];
			assign we_idle_a_rep_leaf[gck] = we_idle_mid[EK];
			assign we_idle_b_leaf[gck] = we_idle_mid[EK];
			assign we_idle_b_rep_leaf[gck] = we_idle_mid[EK];
			assign we_idle_ab_leaf[gck] = we_idle_mid[EK];
			assign we_idle_er_leaf_lo[gck] = we_idle_mid[EK];
			assign we_idle_er_leaf_hi[gck] = we_idle_mid[EK];
			assign we_idle_ec_leaf_lo[gck] = we_idle_mid[EK];
			assign we_idle_ec_leaf_hi[gck] = we_idle_mid[EK];
			assign we_lm_leaf[gck] = we_idle_mid[EK] || we_init_mid[EK] || we_walk_mid[EK];
			assign we_step_er_leaf[gck] = we_step_mid[EK];
			assign we_step_ec_leaf[gck] = we_step_mid[EK];

			wire [15:0] in_a8_k = (EK == 0) ? e0_a8[SK*16 +: 16] : (EK == 1) ? e1_a8[SK*16 +: 16] : e2_a8[SK*16 +: 16];
			wire [15:0] in_b8_k = (EK == 0) ? e0_b8[SK*16 +: 16] : (EK == 1) ? e1_b8[SK*16 +: 16] : e2_b8[SK*16 +: 16];
			wire [15:0] in_er_k = (EK == 0) ? e0_er[SK*16 +: 16] : (EK == 1) ? e1_er[SK*16 +: 16] : e2_er[SK*16 +: 16];
			wire [15:0] in_lm_k = (EK == 0) ? lowm0[SK*16 +: 16] : (EK == 1) ? lowm1[SK*16 +: 16] : lowm2[SK*16 +: 16];

			always @(posedge clk) begin
				if (we_idle_a_leaf[gck])
					a8[EK][SK*16 +: 16]  <= in_a8_k;
				if (we_idle_a_rep_leaf[gck] && (SK == 2))
					a8_neg_rep[EK] <= {12{in_a8_k[15]}};
				if (we_idle_b_leaf[gck])
					b8[EK][SK*16 +: 16]  <= in_b8_k;
				if (we_idle_b_rep_leaf[gck] && (SK == 2))
					b8_neg_rep[EK] <= {12{in_b8_k[15]}};
				if (we_idle_ab_leaf[gck])
					ab8[EK][SK*16 +: 16] <= init_ab8_comb[EK][SK*16 +: 16];
			end

			always @(posedge clk) begin
				if (we_init_dmax_leaf[gck])
					d_max[EK][SK*16 +: 16] <= init_dmax[EK][SK*16 +: 16];
				if (we_init_dmin_leaf[gck])
					d_min[EK][SK*16 +: 16] <= init_dmin[EK][SK*16 +: 16];
			end

			always @(posedge clk) begin
				if (we_walk_emax_leaf[gck])
					r_emax[EK][SK*16 +: 16]    <= e_max[EK][SK*16 +: 16];
				if (we_walk_emin_leaf[gck])
					r_emin[EK][SK*16 +: 16]    <= e_min[EK][SK*16 +: 16];
				if (we_walk_ec_nx_leaf[gck])
					r_ec_next[EK][SK*16 +: 16] <= ec_next[EK][SK*16 +: 16];
				if (we_walk_er_nx_leaf[gck])
					r_er_next[EK][SK*16 +: 16] <= er_next[EK][SK*16 +: 16];
			end

			always @(posedge clk) begin
				if (we_lm_leaf[gck]) begin
					lm[EK][SK*16 +: 16] <= in_lm_k;
				end
			end

			always @(posedge clk) begin
				if (we_idle_er_leaf_lo[gck]) begin
					er[EK][SK*16 +: 8] <= in_er_k[7:0];
				end else if (we_init_er_leaf_lo[gck]) begin
					er[EK][SK*16 +: 8] <= init_er[EK][SK*16 +: 8];
				end else if (we_step_er_leaf[gck] && r_row_end_b[gck]) begin
					er[EK][SK*16 +: 8] <= r_er_next[EK][SK*16 +: 8];
				end
				if (we_idle_er_leaf_hi[gck]) begin
					er[EK][SK*16+8 +: 8] <= in_er_k[15:8];
				end else if (we_init_er_leaf_hi[gck]) begin
					er[EK][SK*16+8 +: 8] <= init_er[EK][SK*16+8 +: 8];
				end else if (we_step_er_leaf[gck] && r_row_end_b[gck]) begin
					er[EK][SK*16+8 +: 8] <= r_er_next[EK][SK*16+8 +: 8];
				end
			end

			always @(posedge clk) begin
				if (we_idle_ec_leaf_lo[gck]) begin
					ec[EK][SK*16 +: 8] <= in_er_k[7:0];
				end else if (we_init_ec_leaf_lo[gck]) begin
					ec[EK][SK*16 +: 8] <= init_er[EK][SK*16 +: 8];
				end else if (we_step_ec_leaf[gck]) begin
					ec[EK][SK*16 +: 8] <= r_row_end_b[gck] ? r_er_next[EK][SK*16 +: 8] : r_ec_next[EK][SK*16 +: 8];
				end
				if (we_idle_ec_leaf_hi[gck]) begin
					ec[EK][SK*16+8 +: 8] <= in_er_k[15:8];
				end else if (we_init_ec_leaf_hi[gck]) begin
					ec[EK][SK*16+8 +: 8] <= init_er[EK][SK*16+8 +: 8];
				end else if (we_step_ec_leaf[gck]) begin
					ec[EK][SK*16+8 +: 8] <= r_row_end_b2[gck] ? r_er_next[EK][SK*16+8 +: 8] : r_ec_next[EK][SK*16+8 +: 8];
				end
			end
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	/* already handled in SYNTH_KINTEX_ULTRASCALE branch above */
`else
	(* keep = "true", dont_touch = "true" *) reg [15:0] bx1_re [0:5];
	(* keep = "true", dont_touch = "true" *) reg [15:0] r_tx_next_re [0:5];
	(* keep = "true", dont_touch = "true" *) reg [2:0] we_tx_re_0, we_tx_re_1;
	(* keep = "true", dont_touch = "true" *) reg [23:0] r_row_end_er_sl, r_row_end_ec_sl, r_row_end_mx_sl;
	(* keep = "true", dont_touch = "true" *) reg [11:0] r_tile_outside_e, r_last_tile_e;
	wire [5:0] row_end_re;
	genvar gre;
	generate
		for (gre = 0; gre < 6; gre = gre + 1) begin : g_re_re
			assign row_end_re[gre] = lt16_u(r_tx_next_re[gre], bx1_re[gre]) ? 1'b0 : 1'b1;
		end
	endgenerate

	wire f_bx_ok_w = lt16_u(bbox_min_x, bbox_max_x) && lt16_u(bbox_min_y, bbox_max_y);

	function automatic [11:0] idle_grp15_fn;
		input integer idx;
		integer a, b, rem, done;
		begin
			if (idx < 105) begin
				rem = idx;
				a = 0;
				done = 0;
				for (b = 0; b < 14; b = b + 1) begin
					if (done == 0) begin
						if (rem >= (14 - b)) begin
							rem = rem - (14 - b);
							a = b + 1;
						end else begin
							done = 1;
						end
					end
				end
				b = a + 1 + rem;
				idle_grp15_fn = {a[3:0], b[3:0], 4'd15};
			end else begin
				a = idx - 105;
				idle_grp15_fn = {a[3:0], 4'd15, 4'd15};
			end
		end
	endfunction

	wire [110:0] we_id;
	genvar gid, g16, g24, gcs;
	generate
		for (gid = 0; gid < 111; gid = gid + 1) begin : g_we_id
			localparam [11:0] ID_SEL = idle_grp15_fn(gid);
			assign we_id[gid] = st_idle[ID_SEL[11:8]] && st_idle[ID_SEL[7:4]];
		end

		/* 16-bit slice enables for single-if arrays (a8, b8, ab8, lm: 9 slices each) */
		for (g16 = 0; g16 < 9; g16 = g16 + 1) begin : g_as16
			localparam integer E16 = g16 / 3;
			localparam integer S16 = g16 % 3;
			wire [15:0] in_a8_w = (E16 == 0) ? e0_a8[S16*16 +: 16] : (E16 == 1) ? e1_a8[S16*16 +: 16] : e2_a8[S16*16 +: 16];
			wire [15:0] in_b8_w = (E16 == 0) ? e0_b8[S16*16 +: 16] : (E16 == 1) ? e1_b8[S16*16 +: 16] : e2_b8[S16*16 +: 16];
			wire [15:0] in_lm_w = (E16 == 0) ? lowm0[S16*16 +: 16] : (E16 == 1) ? lowm1[S16*16 +: 16] : lowm2[S16*16 +: 16];
			wire we_ilm_w = we_id[27 + g16] || we_walk_lm[g16 * 6 / 9];
			wire bx0_s0 = bx0_0_rep[E16 * 6 + 2 * S16];
			wire by0_s0 = by0_0_rep[E16 * 6 + 2 * S16];
			wire bx0_s1 = bx0_0_rep[E16 * 6 + 2 * S16 + 1];
			wire by0_s1 = by0_0_rep[E16 * 6 + 2 * S16 + 1];
			wire [7:0] ies_w0 = ({8{bx0_s0 & by0_s0}} & ab8[E16][S16*16 +: 8]) |
				({8{bx0_s0 & ~by0_s0}} & a8[E16][S16*16 +: 8]) |
				({8{~bx0_s0 & by0_s0}} & b8[E16][S16*16 +: 8]);
			wire [7:0] ies_w1 = ({8{bx0_s1 & by0_s1}} & ab8[E16][S16*16+8 +: 8]) |
				({8{bx0_s1 & ~by0_s1}} & a8[E16][S16*16+8 +: 8]) |
				({8{~bx0_s1 & by0_s1}} & b8[E16][S16*16+8 +: 8]);
			always @(posedge clk) begin
				if (we_id[g16])      a8[E16][S16*16 +: 16]  <= in_a8_w;
				if (we_id[9 + g16])  b8[E16][S16*16 +: 16]  <= in_b8_w;
				if (we_id[18 + g16]) ab8[E16][S16*16 +: 16] <= init_ab8_comb[E16][S16*16 +: 16];
				if (we_ilm_w)        lm[E16][S16*16 +: 16]  <= in_lm_w;
				if (st_init1[g16])     r_init_e_sub[E16][S16*16 +: 8]   <= ies_w0;
				if (st_init1[9 + g16]) r_init_e_sub[E16][S16*16+8 +: 8] <= ies_w1;
				r_dx_p[E16][S16*16 +: 16] <= dx_p[E16][S16*16 +: 16];
				r_dx_m[E16][S16*16 +: 16] <= dx_m[E16][S16*16 +: 16];
				r_dy_p[E16][S16*16 +: 16] <= dy_p[E16][S16*16 +: 16];
				r_dy_m[E16][S16*16 +: 16] <= dy_m[E16][S16*16 +: 16];
				if (we_init2_dmax[g16]) d_max[E16][S16*16 +: 16] <= init_dmax[E16][S16*16 +: 16];
				if (we_init2_dmin[g16]) d_min[E16][S16*16 +: 16] <= init_dmin[E16][S16*16 +: 16];
				if (we_walk_emax[g16])
					r_emax[E16][S16*16 +: 16] <= e_max[E16][S16*16 +: 16];
				if (we_walk_emin[g16]) r_emin[E16][S16*16 +: 16]    <= e_min[E16][S16*16 +: 16];
				if (we_walk_ec[g16])   r_ec_next[E16][S16*16 +: 16] <= ec_next[E16][S16*16 +: 16];
				if (we_walk_er[g16])   r_er_next[E16][S16*16 +: 16] <= er_next[E16][S16*16 +: 16];
			end
		end

		/* 6-bit slice enables for multi-branch er, ec (24 independent slices -> <= 13 loads/gate) */
		for (g24 = 0; g24 < 24; g24 = g24 + 1) begin : g_as24
			localparam integer E24 = g24 / 8;
			localparam integer S24 = g24 % 8;
			wire [5:0] in_er_w = (E24 == 0) ? e0_er[S24*6 +: 6] : (E24 == 1) ? e1_er[S24*6 +: 6] : e2_er[S24*6 +: 6];
			wire step_out_w = st_step[g24] && !r_last_tile_e[g24 / 2] && r_tile_outside_e[g24 / 2];
			wire wait_out_w = st_wadv[g24 / 2] && !r_last_tile_e[g24 / 2];
			wire we_step_er_w = (step_out_w || wait_out_w) && r_row_end_er_sl[g24];
			wire we_step_ec_w = step_out_w || wait_out_w;
			wire we_er_id_w = we_id[36 + (g24 / 2) + (((g24 % 2) != 0) ? 49 : 0)];
			wire we_ec_id_w = we_id[48 + (g24 / 2) + (((g24 % 2) != 0) ? 49 : 0)];
			always @(posedge clk) begin
				if (we_er_id_w)
					er[E24][S24*6 +: 6] <= in_er_w;
				else if (we_init2_er[g24])
					er[E24][S24*6 +: 6] <= init_er[E24][S24*6 +: 6];
				else if (we_step_er_w)
					er[E24][S24*6 +: 6] <= r_er_next[E24][S24*6 +: 6];

				if (we_ec_id_w)
					ec[E24][S24*6 +: 6] <= in_er_w;
				else if (we_init2_ec[g24])
					ec[E24][S24*6 +: 6] <= init_er[E24][S24*6 +: 6];
				else if (we_step_ec_w)
					ec[E24][S24*6 +: 6] <= (((g24 % 2) != 0) ? r_row_end_mx_hi[g24] : r_row_end_mx_sl[g24]) ? r_er_next[E24][S24*6 +: 6] : r_ec_next[E24][S24*6 +: 6];
			end
		end

		for (gcs = 0; gcs < 3; gcs = gcs + 1) begin : g_asic_neg
			wire [11:0] a8s_in = (gcs == 0) ? {12{e0_a8[47]}} : (gcs == 1) ? {12{e1_a8[47]}} : {12{e2_a8[47]}};
			wire [11:0] b8s_in = (gcs == 0) ? {12{e0_b8[47]}} : (gcs == 1) ? {12{e1_b8[47]}} : {12{e2_b8[47]}};
			wire emax47_in = (gcs == 0) ? e_max[0][47] : (gcs == 1) ? e_max[1][47] : e_max[2][47];
			always @(posedge clk) begin
				if (we_walk_emax[9]) r_emax_eo_47[gcs] <= emax47_in;
				if (we_id[73 + gcs]) a8_neg_rep[gcs] <= a8s_in;
				if (we_id[76 + gcs]) b8_neg_rep[gcs] <= b8s_in;
				r_init_er_lo[gcs] <= init_lo_d[gcs];
				r_init_m0[gcs]    <= init_m0_w[gcs];
				r_init_m1[gcs]    <= init_m1_w[gcs];
				r_init_h0[gcs]    <= init_h0_w[gcs];
				r_init_h1[gcs]    <= init_h1_w[gcs];
				r_init_bo16_lo[gcs] <= init_lo_bo[gcs];
				r_init_bo16_hi[gcs] <= init_lo_bo[gcs];
				r_init_bo16_c0[gcs] <= init_lo_bo[gcs];
				r_init_bo16_c1[gcs] <= init_lo_bo[gcs];
				r_init_mbo0_lo[gcs] <= init_mbo0_w[gcs];
				r_init_mbo0_hi[gcs] <= init_mbo0_w[gcs];
				r_init_mbo1_lo[gcs] <= init_mbo1_w[gcs];
				r_init_mbo1_hi[gcs] <= init_mbo1_w[gcs];
			end
		end
	endgenerate

	always @(posedge clk) begin
		if (we_id[60]) bx0 <= bbox_min_x;
		if (we_id[61]) by0 <= bbox_min_y;
		if (we_id[62]) bx1 <= bbox_max_x;
		if (we_id[63]) by1 <= bbox_max_y;
		for (k = 0; k < 6; k = k + 1) begin
			if (we_id[64 + k]) bx1_re[k] <= bbox_max_x;
		end
		if (we_id[70])  bx0_b0 <= bbox_min_x[0];
		if (we_id[71])  bx0_b1 <= bbox_min_x[0];
		if (we_id[72])  by0_b0 <= bbox_min_y[0];
		if (we_id[109]) by0_b1 <= bbox_min_y[0];
		if (st_init0[8])  bx0_0_rep[5:0]   <= {6{bx0[0]}};
		if (st_init0[9])  by0_0_rep[5:0]   <= {6{by0[0]}};
		if (st_init0[10]) begin
			bx0_0_rep[11:6]  <= {6{bx0_b0}};
			bx0_0_rep[17:12] <= {6{bx0_b1}};
		end
		if (st_init0[11]) begin
			by0_0_rep[11:6]  <= {6{by0_b0}};
			by0_0_rep[17:12] <= {6{by0_b1}};
		end

		for (k = 0; k < 3; k = k + 1) begin
			if (we_tx_re_0[k]) begin
				r_tx_next_re[2*k][7:0]     <= tx_next_re[7:0];
				r_tx_next_re[2*k + 1][7:0] <= tx_next_re[7:0];
			end
			if (we_tx_re_1[k]) begin
				r_tx_next_re[2*k][15:8]     <= tx_next_re[15:8];
				r_tx_next_re[2*k + 1][15:8] <= tx_next_re[15:8];
			end
		end

		if (we_walk_txy[0]) r_tx_next[7:0]  <= tx_next[7:0];
		if (we_walk_txy[1]) r_tx_next[15:8] <= tx_next[15:8];
		if (we_walk_txy[2]) r_ty_next[7:0]  <= ty_next[7:0];
		if (we_walk_txy[3]) r_ty_next[15:8] <= ty_next[15:8];
	end
`endif

`ifdef SYNTH_KINTEX7
	reg [2:0] next_st;
	always @(*) begin
		next_st = st;
		case (st)
		S_IDLE: begin
			if (tri_valid) begin
				if (lt16_u(bbox_min_x, bbox_max_x) && lt16_u(bbox_min_y, bbox_max_y))
					next_st = S_INIT;
				else
					next_st = S_IDLE;
			end
		end
		S_INIT:  next_st = S_INIT2;
		S_INIT2: next_st = S_WALK;
		S_WALK: next_st = S_EVAL;
		S_EVAL: next_st = S_STEP;
		S_STEP: begin
			if (r_tile_outside) begin
				if (r_last_tile) next_st = S_IDLE;
				else next_st = S_WALK;
			end else begin
				next_st = S_WAIT;
			end
		end
		S_WAIT: begin
			if (tile_ready) begin
				if (r_last_tile) next_st = S_IDLE;
				else next_st = S_WALK;
			end
		end
		default: next_st = S_IDLE;
		endcase
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	reg [2:0] next_st;
	always @(*) begin
		next_st = st;
		case (st)
		S_IDLE: begin
			if (tri_valid) begin
				if (lt16_u(bbox_min_x, bbox_max_x) && lt16_u(bbox_min_y, bbox_max_y))
					next_st = S_INIT;
				else
					next_st = S_IDLE;
			end
		end
		S_INIT:  next_st = S_INIT2;
		S_INIT2: next_st = S_WALK;
		S_WALK: next_st = S_EVAL;
		S_EVAL: next_st = S_STEP;
		S_STEP: begin
			if (r_tile_outside) begin
				if (r_last_tile) next_st = S_IDLE;
				else next_st = S_WALK;
			end else begin
				next_st = S_WAIT;
			end
		end
		S_WAIT: begin
			if (tile_ready) begin
				if (r_last_tile) next_st = S_IDLE;
				else next_st = S_WALK;
			end
		end
		default: next_st = S_IDLE;
		endcase
	end
`endif

	always @(posedge clk or posedge coarse_rst_sync) begin
		if (coarse_rst_sync) begin
`ifdef SYNTH_KINTEX7
			st <= S_IDLE;
			st_c0 <= S_IDLE;
			st_c4 <= S_IDLE;
			st_c4_b <= S_IDLE;
			st_c1 <= S_IDLE;
			st_c2 <= S_IDLE;
			st_c3 <= S_IDLE;
`elsif SYNTH_KINTEX_ULTRASCALE
			st <= S_IDLE;
			st_c0 <= S_IDLE;
			st_c4 <= S_IDLE;
			st_c4_b <= S_IDLE;
			st_c1 <= S_IDLE;
			st_c2 <= S_IDLE;
			st_c3 <= S_IDLE;
`else
			st_idle <= 16'hFFFF;
			st_busy_b <= 10'd0;
			st_init0 <= 12'd0; st_init1 <= 18'd0;
			st_init <= 12'd0; st_init2 <= 4'd0; st_walk <= 6'd0; st_eval <= 21'd0; st_step <= 24'd0; st_wait <= 4'd0; st_wadv <= 12'd0;
			st_eval_bx <= 2'd0; st_step_tv <= 6'd0; st_wait_tv <= 3'd0; st_step_txy <= 4'd0; st_wait_txy <= 3'd0;
			we_tx_re_0 <= 3'd0; we_tx_re_1 <= 3'd0;
			we_init2_dmax <= 9'd0; we_init2_dmin <= 9'd0; we_init2_er <= 24'd0; we_init2_ec <= 24'd0;
			we_walk_emax <= 10'd0; we_walk_emin <= 9'd0; we_walk_ec <= 9'd0; we_walk_er <= 9'd0;
			we_walk_lm <= 6'd0; we_walk_txy <= 4'd0;
`endif
		end else begin
`ifdef SYNTH_KINTEX7
			st <= next_st;
			st_c0 <= next_st;
			st_c4 <= next_st;
			st_c4_b <= next_st;
			st_c1 <= next_st;
			st_c2 <= next_st;
			st_c3 <= next_st;
`elsif SYNTH_KINTEX_ULTRASCALE
			st <= next_st;
			st_c0 <= next_st;
			st_c4 <= next_st;
			st_c4_b <= next_st;
			st_c1 <= next_st;
			st_c2 <= next_st;
			st_c3 <= next_st;
`else
			for (k = 0; k < 16; k = k + 1) begin
				st_idle[k] <= (st_idle[k] && !(tri_valid && f_bx_ok_w)) ||
				              (st_step[k % 12] && r_tile_outside_fsm_a[k % 5] && r_last_tile_fsm_a[k % 5]) ||
				              (st_wadv[k % 12] && r_last_tile_fsm_b[k % 12]);
			end
			for (k = 0; k < 10; k = k + 1) begin
				st_busy_b[k] <= st_init0[2 + k] ||
				                (st_busy_b[k] && !(st_step[12 + k] && r_tile_outside_fsm_b[k % 4] && r_last_tile_fsm_b[6 + (k % 6)]) &&
				                                 !(st_wadv[k] && r_last_tile_fsm_b[6 + (k % 6)]));
			end
			for (k = 0; k < 12; k = k + 1) begin
				st_init0[k] <= st_idle[k] && tri_valid && f_bx_ok_w;
				st_init[k]  <= st_init1[k];
			end
			for (k = 0; k < 18; k = k + 1)
				st_init1[k] <= st_init0[k % 12];
			for (k = 0; k < 4; k = k + 1)
				st_init2[k] <= st_init[k];
			for (k = 0; k < 6; k = k + 1)
				st_walk[k] <= st_init2[k % 4] ||
				              (st_step[k] && r_tile_outside_fsm_a[k % 5] && !r_last_tile_fsm_a[k % 5]) ||
				              (st_wadv[k] && !r_last_tile_fsm_b[k]);
			for (k = 0; k < 21; k = k + 1)
				st_eval[k] <= st_walk[k % 6];
			for (k = 0; k < 24; k = k + 1)
				st_step[k] <= st_eval[k % 12];
			for (k = 0; k < 12; k = k + 1)
				st_wadv[k] <= st_wait[k / 6] && tile_ready;
			st_wait[0]  <= (st_step[0] && !r_tile_outside_fsm_a[0]) || (st_wait[0] && !tile_ready);
			st_wait[1]  <= (st_step[1] && !r_tile_outside_fsm_a[1]) || (st_wait[1] && !tile_ready);
			st_wait[2]  <= (st_step[2] && !r_tile_outside_fsm_a[2]) || (st_wait[2] && !tile_ready);
			st_wait[3]  <= (st_step[3] && !r_tile_outside_fsm_a[3]) || (st_wait[3] && !tile_ready);
			st_eval_bx  <= {2{st_walk[4]}};
			st_step_tv  <= {6{st_eval[0]}};
			st_wait_tv  <= 3'd0;
			st_step_txy <= {4{st_eval[1]}};
			st_wait_txy <= 3'd0;

			for (k = 0; k < 9; k = k + 1) begin
				we_init2_dmax[k] <= st_init[k % 2];
				we_init2_dmin[k] <= st_init[2 + (k % 2)];
				we_walk_emax[k]  <= st_init2[0] || (st_step[0] && r_tile_outside_fsm_a[0] && !r_last_tile_fsm_a[0]) || (st_wadv[6] && !r_last_tile_fsm_b[6]);
				we_walk_emin[k]  <= st_init2[1] || (st_step[1] && r_tile_outside_fsm_a[1] && !r_last_tile_fsm_a[1]) || (st_wadv[7] && !r_last_tile_fsm_b[7]);
				we_walk_ec[k]    <= st_init2[2] || (st_step[2] && r_tile_outside_fsm_a[2] && !r_last_tile_fsm_a[2]) || (st_wadv[8] && !r_last_tile_fsm_b[8]);
				we_walk_er[k]    <= st_init2[3] || (st_step[3] && r_tile_outside_fsm_a[3] && !r_last_tile_fsm_a[3]) || (st_wadv[9] && !r_last_tile_fsm_b[9]);
			end
			we_walk_emax[9] <= st_init2[0] || (st_step[0] && r_tile_outside_fsm_a[0] && !r_last_tile_fsm_a[0]) || (st_wadv[6] && !r_last_tile_fsm_b[6]);
			for (k = 0; k < 24; k = k + 1) begin
				we_init2_er[k] <= st_init[4 + (k / 12)];
				we_init2_ec[k] <= st_init[6 + (k / 12)];
			end
			for (k = 0; k < 3; k = k + 1) begin
				we_tx_re_0[k] <= st_init2[0] || (st_step[4] && r_tile_outside_fsm_a[4] && !r_last_tile_fsm_a[4]) || (st_wadv[3] && !r_last_tile_fsm_b[10]);
				we_tx_re_1[k] <= st_init2[1] || (st_step[5] && r_tile_outside_fsm_a[4] && !r_last_tile_fsm_a[4]) || (st_wadv[4] && !r_last_tile_fsm_b[11]);
			end
			for (k = 0; k < 4; k = k + 1)
				we_walk_txy[k] <= st_init2[2] || (st_step[6] && r_tile_outside_fsm_a[4] && !r_last_tile_fsm_a[4]) || (st_wadv[5] && !r_last_tile_fsm_b[10]);
			for (k = 0; k < 6; k = k + 1)
				we_walk_lm[k]  <= st_init2[3] || (st_step[7] && r_tile_outside_fsm_a[4] && !r_last_tile_fsm_a[4]) || (st_wadv[10] && !r_last_tile_fsm_b[11]);
`endif
		end
	end

`ifdef SYNTH_KINTEX7
	reg [2:0] r_in_ok_k7;
	reg r_triv_fast_k7;
	always @(posedge clk or posedge coarse_rst_sync) begin
		if (coarse_rst_sync) begin
			r_in_ok_k7 <= 3'd0;
			r_triv_fast_k7 <= 1'b0;
		end else if (st_c2 == S_EVAL) begin
			r_in_ok_k7 <= in_ok;
			r_triv_fast_k7 <= trivial_fast;
		end
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	reg [2:0] r_in_ok_k7;
	reg r_triv_fast_k7;
	always @(posedge clk or posedge coarse_rst_sync) begin
		if (coarse_rst_sync) begin
			r_in_ok_k7 <= 3'd0;
			r_triv_fast_k7 <= 1'b0;
		end else if (st_c2 == S_EVAL) begin
			r_in_ok_k7 <= in_ok;
			r_triv_fast_k7 <= trivial_fast;
		end
	end
`endif
	always @(posedge clk or posedge coarse_rst_sync) begin
		if (coarse_rst_sync) begin
			tile_valid <= 1'b0;
`ifdef SYNTH_ASIC
			tile_valid_b <= 24'd0;
			tile_last_b  <= 5'd0;
`endif
			tile_last <= 1'b0;
			tile_trivial <= 1'b0;
			r_row_end <= 1'b0;
			r_tile_outside <= 1'b0;
			r_is_trivial <= 1'b0;
			r_last_tile <= 1'b0;
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
			r_tx_lt_bx0 <= 1'b0; r_ty_lt_by0 <= 1'b0;
			r_row_end_tx_l <= 1'b0; r_row_end_tx_h <= 1'b0; r_row_end_tx_rl <= 1'b0; r_row_end_tx_rh <= 1'b0; r_row_end_ty <= 1'b0;
			r_row_end_er_sl <= 24'd0; r_row_end_ec_sl <= 24'd0; r_row_end_mx_sl <= 24'd0; r_row_end_mx_hi <= 24'd0;
			r_tile_outside_fsm_a <= 5'd0; r_tile_outside_fsm_b <= 4'd0; r_tile_outside_tv <= 1'b0; r_tile_outside_tv_b <= 1'b0; r_tile_outside_tv_c <= 1'b0; r_tile_outside_txy <= 1'b0;
			r_tile_outside_e <= 12'd0;
			r_last_tile_fsm_a <= 5'd0; r_last_tile_fsm_b <= 12'd0; r_last_tile_tl <= 1'b0; r_last_tile_txy <= 1'b0;
			r_last_tile_e <= 12'd0;
`endif
		end else begin
`ifdef SYNTH_KINTEX7
			if (st_c4_b == S_IDLE) begin
				tile_valid <= 1'b0;
				tile_last <= 1'b0;
			end
			if (st_c4 == S_IDLE) begin
				if (tri_valid) begin
					if (we_txy_idle_l) tile_x <= {bbox_min_x[15:1], 1'b0};
					if (we_txy_idle_h) tile_y <= {bbox_min_y[15:1], 1'b0};
				end
			end else if (st_c2 == S_EVAL) begin
				r_tile_outside <= tile_outside;
				r_last_tile <= last_tile;
				r_row_end <= row_end;
			end else if (st_c3 == S_STEP) begin
				if (r_tile_outside) begin
					if (!r_last_tile) begin
						if (r_row_end) begin
							tile_x <= {bx0[15:1], 1'b0};
							tile_y <= r_ty_next;
						end else begin
							tile_x <= r_tx_next;
						end
					end
				end else begin
					tile_valid <= 1'b1;
					tile_trivial <= r_triv_fast_k7 && (&r_in_ok_k7);
					tile_last <= r_last_tile;
				end
			end else if (st_c3 == S_WAIT) begin
				if (tile_ready) begin
					tile_valid <= 1'b0;
					if (r_last_tile) begin
						tile_last <= 1'b0;
					end else begin
						if (r_row_end) begin
							tile_x <= {bx0[15:1], 1'b0};
							tile_y <= r_ty_next;
						end else begin
							tile_x <= r_tx_next;
						end
					end
				end
			end
`elsif SYNTH_KINTEX_ULTRASCALE
			if (st_c4_b == S_IDLE) begin
				tile_valid <= 1'b0;
				tile_last <= 1'b0;
			end
			if (st_c4 == S_IDLE) begin
				if (tri_valid) begin
					if (we_txy_idle_l) tile_x <= {bbox_min_x[15:1], 1'b0};
					if (we_txy_idle_h) tile_y <= {bbox_min_y[15:1], 1'b0};
				end
			end else if (st_c2 == S_EVAL) begin
				r_tile_outside <= tile_outside;
				r_last_tile <= last_tile;
				r_row_end <= row_end;
			end else if (st_c3 == S_STEP) begin
				if (r_tile_outside) begin
					if (!r_last_tile) begin
						if (r_row_end) begin
							tile_x <= {bx0[15:1], 1'b0};
							tile_y <= r_ty_next;
						end else begin
							tile_x <= r_tx_next;
						end
					end
				end else begin
					tile_valid <= 1'b1;
					tile_trivial <= r_triv_fast_k7 && (&r_in_ok_k7);
					tile_last <= r_last_tile;
				end
			end else if (st_c3 == S_WAIT) begin
				if (tile_ready) begin
					tile_valid <= 1'b0;
					if (r_last_tile) begin
						tile_last <= 1'b0;
					end else begin
						if (r_row_end) begin
							tile_x <= {bx0[15:1], 1'b0};
							tile_y <= r_ty_next;
						end else begin
							tile_x <= r_tx_next;
						end
					end
				end
			end
`else
			if (st_idle[14]) begin
				tile_valid <= 1'b0;
				tile_last  <= 1'b0;
			end else if (st_step_tv[0]) begin
				if (!r_tile_outside_tv) begin
					tile_valid   <= 1'b1;
					tile_trivial <= r_is_trivial;
					tile_last    <= r_last_tile_tl;
				end
			end else if (st_wait[0]) begin
				if (tile_ready) begin
					tile_valid <= 1'b0;
					if (r_last_tile_tl)
						tile_last <= 1'b0;
				end
			end
`ifdef SYNTH_ASIC
			if (st_idle[13]) begin
				tile_valid_b[7:0] <= 8'd0;
			end else if (st_step_tv[1] && !r_tile_outside_tv) begin
				tile_valid_b[7:0] <= 8'hFF;
			end else if (st_wait[1] && tile_ready) begin
				tile_valid_b[7:0] <= 8'd0;
			end
			if (st_idle[14]) begin
				tile_valid_b[15:8] <= 8'd0;
			end else if (st_step_tv[2] && !r_tile_outside_tv_b) begin
				tile_valid_b[15:8] <= 8'hFF;
			end else if (st_wait[2] && tile_ready) begin
				tile_valid_b[15:8] <= 8'd0;
			end
			if (st_idle[15]) begin
				tile_valid_b[18:16] <= 3'd0;
				tile_last_b[2:0]    <= 3'd0;
			end else if (st_step_tv[3] && !r_tile_outside_tv_b) begin
				tile_valid_b[18:16] <= 3'b111;
				tile_last_b[2:0]    <= {3{r_last_tile_tl}};
			end else if (st_wait[3] && tile_ready) begin
				tile_valid_b[18:16] <= 3'd0;
				if (r_last_tile_tl)
					tile_last_b[2:0] <= 3'd0;
			end
			if (st_idle[12]) begin
				tile_valid_b[23:19] <= 5'd0;
			end else if (st_step_tv[5] && !r_tile_outside_tv_c) begin
				tile_valid_b[23:19] <= 5'h1F;
			end else if (st_wait[2] && tile_ready) begin
				tile_valid_b[23:19] <= 5'd0;
			end
			if (st_idle[15]) begin
				tile_last_b[4:3] <= 2'd0;
			end else if (st_step_tv[5] && !r_tile_outside_tv_c) begin
				tile_last_b[4:3] <= {2{r_last_tile_tl}};
			end else if (st_wait[0] && tile_ready && r_last_tile_tl) begin
				tile_last_b[4:3] <= 2'd0;
			end
`endif

			if (we_id[79]) tile_x[7:0]     <= {bbox_min_x[7:1], 1'b0};
			if (we_id[80]) tile_x[15:8]    <= bbox_min_x[15:8];
			if (we_id[81]) tile_x_re[7:0]  <= {bbox_min_x[7:1], 1'b0};
			if (we_id[82]) tile_x_re[15:8] <= bbox_min_x[15:8];
			if (we_id[83]) tile_y[7:0]     <= {bbox_min_y[7:1], 1'b0};
			if (we_id[84]) tile_y[15:8]    <= bbox_min_y[15:8];
			if (st_eval_bx[0]) begin
				r_tx_lt_bx0 <= tx_lt_bx0;
				r_ty_lt_by0 <= ty_lt_by0;
			end
			if (st_eval[2]) begin
				r_tile_outside_txy <= tile_outside;
				r_last_tile_txy    <= last_tile;
				r_row_end_tx_l     <= row_end;
				r_row_end_tx_h     <= row_end;
				r_row_end_tx_rl    <= row_end;
				r_row_end_tx_rh    <= row_end;
				r_row_end_ty       <= row_end;
			end
			if (st_eval[3]) begin
				r_tile_outside       <= tile_outside_b;
				r_tile_outside_fsm_a <= {5{tile_outside_b}};
				r_tile_outside_tv    <= tile_outside_b;
				r_tile_outside_tv_b  <= tile_outside_b;
				r_tile_outside_tv_c  <= tile_outside_b;
				r_is_trivial         <= is_trivial;
			end
			if (st_eval[4]) begin
				r_tile_outside_fsm_b   <= {4{tile_outside_b}};
				r_last_tile_fsm_b[5:0] <= {6{last_tile_a}};
			end
			if (st_eval[5])
				r_last_tile_fsm_b[11:6] <= {6{last_tile_a}};
			if (st_eval[6])
				r_tile_outside_e        <= {12{tile_outside}};
			if (st_eval[7])
				r_last_tile_e           <= {12{last_tile_b}};
			if (st_eval[13])
				r_row_end               <= row_end;
			if (st_eval[12]) begin
				r_last_tile       <= last_tile;
				r_last_tile_fsm_a <= {5{last_tile}};
			end
			if (st_eval[20])
				r_last_tile_tl    <= last_tile;
			for (k = 0; k < 4; k = k + 1) begin
				if (st_eval[8 + k]) begin
					r_row_end_er_sl[6*k +: 6] <= {row_end_re[5], row_end_re[4], row_end_re[3], row_end_re[2], row_end_re[1], row_end_re[0]};
					r_row_end_ec_sl[6*k +: 6] <= {row_end_re[5], row_end_re[4], row_end_re[3], row_end_re[2], row_end_re[1], row_end_re[0]};
				end
				if (st_eval[16 + k]) begin
					r_row_end_mx_sl[6*k +: 6] <= {row_end_re[5], row_end_re[4], row_end_re[3], row_end_re[2], row_end_re[1], row_end_re[0]};
					r_row_end_mx_hi[6*k +: 6] <= {row_end_re[5], row_end_re[4], row_end_re[3], row_end_re[2], row_end_re[1], row_end_re[0]};
				end
			end

			if ((st_step_txy[0] && r_tile_outside_txy && !r_last_tile_txy) ||
			    (st_wadv[10] && !r_last_tile_txy))
				tile_x[7:0] <= r_row_end_tx_l ? {bx0[7:1], 1'b0} : r_tx_next[7:0];
			if ((st_step_txy[1] && r_tile_outside_txy && !r_last_tile_txy) ||
			    (st_wadv[11] && !r_last_tile_txy))
				tile_x[11:8] <= r_row_end_tx_h ? bx0[11:8] : r_tx_next[11:8];
			if ((st_step_txy[3] && r_tile_outside_txy && !r_last_tile_txy) ||
			    (st_wadv[1] && !r_last_tile_txy))
				tile_x[15:12] <= r_row_end_tx_h ? bx0[15:12] : r_tx_next[15:12];
			if ((st_step_txy[2] && r_tile_outside_txy && !r_last_tile_txy) ||
			    (st_wadv[3] && !r_last_tile_txy))
				tile_x_re[7:0] <= r_row_end_tx_rl ? {bx0[7:1], 1'b0} : r_tx_next_re[0][7:0];
			if ((st_step_txy[2] && r_tile_outside_txy && !r_last_tile_txy) ||
			    (st_wadv[4] && !r_last_tile_txy))
				tile_x_re[15:8] <= r_row_end_tx_rh ? bx0[15:8] : r_tx_next_re[0][15:8];
			if ((st_step_tv[1] && r_tile_outside_txy && !r_last_tile_txy && r_row_end_ty) ||
			    (st_wadv[8] && !r_last_tile_txy && r_row_end_ty))
				tile_y[7:0] <= r_ty_next[7:0];
			if ((st_step_tv[2] && r_tile_outside_txy && !r_last_tile_txy && r_row_end_ty) ||
			    (st_wadv[9] && !r_last_tile_txy && r_row_end_ty))
				tile_y[11:8] <= r_ty_next[11:8];
			if ((st_step_tv[3] && r_tile_outside_txy && !r_last_tile_txy && r_row_end_ty) ||
			    (st_wadv[2] && !r_last_tile_txy && r_row_end_ty))
				tile_y[15:12] <= r_ty_next[15:12];
`endif
		end
	end

	wire unused_ok = &{1'b0, eval_carry_unused, coord_carry_unused,
		step_carry_unused, init_carry_unused, init_ab8_carry_unused, init_er_carry_unused,
		inside_d_unused};
endmodule

`default_nettype wire
