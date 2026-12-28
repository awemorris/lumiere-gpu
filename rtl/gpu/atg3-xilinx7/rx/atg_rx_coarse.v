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

output reg tile_valid,
input wire tile_ready,
output reg [15:0] tile_x,
output reg [15:0] tile_y,
output wire [47:0] tile_e0,
output wire [47:0] tile_e1,
output wire [47:0] tile_e2,
output reg tile_trivial,

output reg tile_last,
output wire busy
);
localparam [2:0] S_IDLE = 3'd0, S_INIT = 3'd1, S_WALK = 3'd2, S_EVAL = 3'd3, S_STEP = 3'd4, S_WAIT = 3'd5, S_INIT2 = 3'd6;
	wire coarse_rst_sync;
assign coarse_rst_sync = ~(rst_n);
	reg [2:0] st;
	reg [2:0] st_c0, st_c1, st_c2, st_c3;
	wire we_txy_idle_l, we_txy_idle_h;
assign we_txy_idle_l = (st_c1 == S_IDLE) && tri_valid;
assign we_txy_idle_h = (st_c1 == S_IDLE) && tri_valid;

	reg [15:0] bx0, by0, bx1, by1;
	reg signed [47:0] a8 [0:2];
	reg signed [47:0] b8 [0:2];

reg [11:0] a8_neg_rep [0:2];

reg [11:0] b8_neg_rep [0:2];
	reg signed [47:0] ab8 [0:2];
	reg signed [47:0] er [0:2];
	reg signed [47:0] ec [0:2];
	reg [47:0] lm [0:2];

	/* Pipeline registers for clean single-stage arithmetic */
	reg signed [47:0] r_emax [0:2];
	reg signed [47:0] r_emin [0:2];
	reg [15:0] r_tx_next, r_ty_next;
	reg signed [47:0] r_ec_next [0:2];
	reg signed [47:0] r_er_next [0:2];
	reg r_row_end;
	reg r_tile_outside;
	reg r_is_trivial;
	reg r_last_tile;

assign tile_e0 = ec[0];
assign tile_e1 = ec[1];
assign tile_e2 = ec[2];

	/* Conservative corner delta offsets: max and min deltas per edge */
	reg signed [47:0] d_max [0:2];
	reg signed [47:0] d_min [0:2];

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

	/* Any edge where E_max is further outside than lowm reach means all sample points are outside */
wire [2:0] edge_outside;
	generate
	for (ge = 0; ge < 3; ge = ge + 1) begin : g_edge_out
	wire [47:0] eo_or = r_emax[ge] | lm[ge];
	wire [15:0] eo_and3;
		genvar geo;
		for (geo = 0; geo < 16; geo = geo + 1) begin : g_eo3
		assign eo_and3[geo] = &eo_or[3*geo +: 3];
		end
	wire [4:0] eo_and9;
		for (geo = 0; geo < 5; geo = geo + 1) begin : g_eo9
		assign eo_and9[geo] = &eo_and3[3*geo +: 3];
		end
	wire eo_27 = &eo_and9[2:0];
	wire eo_21 = eo_and9[4] & eo_and9[3] & eo_and3[15];
	assign edge_outside[ge]   = r_emax[ge][47]   && !(eo_27 && eo_21);
	end
	endgenerate
wire tile_outside   = |edge_outside;

	/* All edges where E_min > lowm means all sample points in tile are unconditionally inside */
wire [2:0] inside_bo;
wire [143:0] inside_d_unused;
	generate
	for (ge = 0; ge < 3; ge = ge + 1) begin : g_inside_cmp
		am_sub #(.W(48)) u_ins (.a(lm[ge]), .b(r_emin[ge]), .bi(1'b0), .d(inside_d_unused[48 * ge +: 48]), .bo(inside_bo[ge]));
	end
	endgenerate
wire [2:0] in_ok = {lm[2][47] || inside_bo[2], lm[1][47] || inside_bo[1], lm[0][47] || inside_bo[0]};
wire all_inside = !r_emin[0][47] && !r_emin[1][47] && !r_emin[2][47] && (&in_ok);

	/* Stepping arithmetic for coordinates */
wire [15:0] tx_next;
wire [15:0] ty_next;
wire [1:0] coord_carry_unused;
	am_add #(.W(16)) u_tx_next (.a(tile_x), .b(16'd8), .ci(1'b0), .s(tx_next), .co(coord_carry_unused[0]));
	am_add #(.W(16)) u_ty_next (.a(tile_y), .b(16'd8), .ci(1'b0), .s(ty_next), .co(coord_carry_unused[1]));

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
wire [15:0] cmp_d0, cmp_d1, cmp_d2, cmp_d3, cmp_d4, cmp_d5;
	am_sub #(.W(16)) u_re_cmp  (.a(r_tx_next), .b(bx1),       .bi(1'b0), .d(cmp_d0), .bo(row_end_lt));
	am_sub #(.W(16)) u_lt_cmp  (.a(r_ty_next), .b(by1),       .bi(1'b0), .d(cmp_d1), .bo(last_tile_lt));
	am_sub #(.W(16)) u_tbx0    (.a(tile_x),    .b(bx0),       .bi(1'b0), .d(cmp_d2), .bo(tx_lt_bx0));
	am_sub #(.W(16)) u_tbx1    (.a(bx1),       .b(r_tx_next), .bi(1'b0), .d(cmp_d3), .bo(tx_gt_bx1));
	am_sub #(.W(16)) u_tby0    (.a(tile_y),    .b(by0),       .bi(1'b0), .d(cmp_d4), .bo(ty_lt_by0));
	am_sub #(.W(16)) u_tby1    (.a(by1),       .b(r_ty_next), .bi(1'b0), .d(cmp_d5), .bo(ty_gt_by1));
wire unused_cmp_d = &{1'b0, cmp_d0, cmp_d1, cmp_d2, cmp_d3, cmp_d4, cmp_d5};
wire row_end = !row_end_lt;
wire last_tile   = row_end && !last_tile_lt;

	/* Check if tile is fully within bounding box (no scissor/bbox clipping of corners) */
wire tile_in_bbox = !tx_lt_bx0 && !tx_gt_bx1 && !ty_lt_by0 && !ty_gt_by1;
wire trivial_fast = !r_emin[0][47] && !r_emin[1][47] && !r_emin[2][47] && tile_in_bbox;
wire is_trivial = trivial_fast && (&in_ok);

	/* Stepping arithmetic & delta prep handled above via g_cadd48 under !SYNTH_KINTEX7 */

	wire [8:0] bx0_0_leaf;
	wire [8:0] by0_0_leaf;
	genvar g_b0;
	generate
		for (g_b0 = 0; g_b0 < 9; g_b0 = g_b0 + 1) begin : g_b0_buf
		assign bx0_0_leaf[g_b0] = bx0[0];
		assign by0_0_leaf[g_b0] = by0[0];
		end
	endgenerate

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
	generate
	for (ge = 0; ge < 3; ge = ge + 1) begin : g_init_er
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
	end
	endgenerate

	integer k;
assign tri_ready = (st_c1 == S_IDLE);
assign busy = (st_c1 != S_IDLE);

	wire we_bx0, we_by0, we_bx1, we_by1;
wire we_bbox_raw = (st_c1 == S_IDLE) && tri_valid;
assign we_bx0 = we_bbox_raw;
assign we_by0 = we_bbox_raw;
assign we_bx1 = we_bbox_raw;
assign we_by1 = we_bbox_raw;
	always @(posedge clk) if (we_bx0) bx0 <= bbox_min_x;
	always @(posedge clk) if (we_by0) by0 <= bbox_min_y;
	always @(posedge clk) if (we_bx1) bx1 <= bbox_max_x;
	always @(posedge clk) if (we_by1) by1 <= bbox_max_y;

	wire we_tx_next, we_ty_next;
wire we_txy_raw = (st_c2 == S_WALK);
assign we_tx_next = we_txy_raw;
assign we_ty_next = we_txy_raw;
	always @(posedge clk) if (we_tx_next) r_tx_next <= tx_next;
	always @(posedge clk) if (we_ty_next) r_ty_next <= ty_next;

wire [8:0] we_walk_emax_leaf, we_walk_emin_leaf;
wire [8:0] we_walk_er_nx_leaf, we_walk_ec_nx_leaf;
wire [8:0] we_init_dmax_leaf, we_init_dmin_leaf;
wire [8:0] we_init_er_leaf, we_init_ec_leaf;
wire [8:0] we_idle_a_leaf, we_idle_b_leaf, we_idle_ab_leaf;
wire [8:0] we_idle_er_leaf, we_idle_ec_leaf;
wire [8:0] we_lm_leaf;
wire [8:0] we_step_er_leaf, we_step_ec_leaf;
wire [2:0] we_walk_mid, we_init_mid, we_idle_mid, we_step_mid;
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

	wire [8:0] r_row_end_b;
	genvar grre;
	generate
		for (grre = 0; grre < 9; grre = grre + 1) begin : g_rre
		assign r_row_end_b[grre] = r_row_end;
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
			assign we_init_er_leaf[gck] = we_init_mid[EK];
			assign we_init_ec_leaf[gck] = we_init_mid[EK];
			assign we_idle_a_leaf[gck] = we_idle_mid[EK];
			assign we_idle_b_leaf[gck] = we_idle_mid[EK];
			assign we_idle_ab_leaf[gck] = we_idle_mid[EK];
			assign we_idle_er_leaf[gck] = we_idle_mid[EK];
			assign we_idle_ec_leaf[gck] = we_idle_mid[EK];
			assign we_lm_leaf[gck] = we_idle_mid[EK] || we_init_mid[EK] || we_walk_mid[EK];
			assign we_step_er_leaf[gck] = we_step_mid[EK];
			assign we_step_ec_leaf[gck] = we_step_mid[EK];

		wire [15:0] in_a8_k = (EK == 0) ? e0_a8[SK*16 +: 16] : (EK == 1) ? e1_a8[SK*16 +: 16] : e2_a8[SK*16 +: 16];
		wire [15:0] in_b8_k = (EK == 0) ? e0_b8[SK*16 +: 16] : (EK == 1) ? e1_b8[SK*16 +: 16] : e2_b8[SK*16 +: 16];
		wire [15:0] in_er_k = (EK == 0) ? e0_er[SK*16 +: 16] : (EK == 1) ? e1_er[SK*16 +: 16] : e2_er[SK*16 +: 16];
		wire [15:0] in_lm_k = (EK == 0) ? lowm0[SK*16 +: 16] : (EK == 1) ? lowm1[SK*16 +: 16] : lowm2[SK*16 +: 16];

			always @(posedge clk) begin
				if (we_idle_a_leaf[gck]) begin
					a8[EK][SK*16 +: 16]  <= in_a8_k;
					if (SK == 2)
						a8_neg_rep[EK] <= {12{in_a8_k[15]}};
				end
				if (we_idle_b_leaf[gck]) begin
					b8[EK][SK*16 +: 16]  <= in_b8_k;
					if (SK == 2)
						b8_neg_rep[EK] <= {12{in_b8_k[15]}};
				end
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
				if (we_idle_er_leaf[gck]) begin
					er[EK][SK*16 +: 16] <= in_er_k;
				end else if (we_init_er_leaf[gck]) begin
					er[EK][SK*16 +: 16] <= init_er[EK][SK*16 +: 16];
				end else if (we_step_er_leaf[gck] && r_row_end_b[gck]) begin
					er[EK][SK*16 +: 16] <= r_er_next[EK][SK*16 +: 16];
				end
			end

			always @(posedge clk) begin
				if (we_idle_ec_leaf[gck]) begin
					ec[EK][SK*16 +: 16] <= in_er_k;
				end else if (we_init_ec_leaf[gck]) begin
					ec[EK][SK*16 +: 16] <= init_er[EK][SK*16 +: 16];
				end else if (we_step_ec_leaf[gck]) begin
					ec[EK][SK*16 +: 16] <= r_row_end_b[gck] ? r_er_next[EK][SK*16 +: 16] : r_ec_next[EK][SK*16 +: 16];
				end
			end
		end
	endgenerate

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

	always @(posedge clk or posedge coarse_rst_sync) begin
		if (coarse_rst_sync) begin
			st <= S_IDLE;
			st_c0 <= S_IDLE;
			st_c1 <= S_IDLE;
			st_c2 <= S_IDLE;
			st_c3 <= S_IDLE;
		end else begin
			st <= next_st;
			st_c0 <= next_st;
			st_c1 <= next_st;
			st_c2 <= next_st;
			st_c3 <= next_st;
		end
	end

	always @(posedge clk or posedge coarse_rst_sync) begin
		if (coarse_rst_sync) begin
			tile_valid <= 1'b0;
			tile_last <= 1'b0;
			tile_trivial <= 1'b0;
			r_row_end <= 1'b0;
			r_tile_outside <= 1'b0;
			r_is_trivial <= 1'b0;
			r_last_tile <= 1'b0;
			tile_x <= 16'd0;
			tile_y <= 16'd0;
		end else begin
			if (st_c0 == S_IDLE) begin
				tile_valid <= 1'b0;
				tile_last <= 1'b0;
				if (tri_valid) begin
					if (we_txy_idle_l) tile_x <= {bbox_min_x[15:1], 1'b0};
					if (we_txy_idle_h) tile_y <= {bbox_min_y[15:1], 1'b0};
				end
			end else if (st_c2 == S_EVAL) begin
				r_tile_outside <= tile_outside;
				r_is_trivial <= is_trivial;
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
					tile_trivial <= r_is_trivial;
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
		end
	end

wire unused_ok = &{1'b0, eval_carry_unused, coord_carry_unused,
		step_carry_unused, init_carry_unused, init_ab8_carry_unused, init_er_carry_unused,
		inside_d_unused};
endmodule

`default_nettype wire
