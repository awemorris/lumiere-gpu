/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_cube_edge: Cube map boundary (Face Edge) texel coordinate remapping
 * for seamless filtering.
 *
 * Remaps out-of-bound texel coordinates across the 12 edges of a cube map
 * to the corresponding adjacent face and rotated coordinates.
 *
 * Faces:
 * 0: +X, 1: -X, 2: +Y, 3: -Y, 4: +Z, 5: -Z
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

module atg_tu_cube_edge #(
	parameter LAT = 0,
	parameter ENABLE_3D_CUBE = 1
) (
	input  wire               clk,
	input  wire               rst_n,
	input  wire               en,
	input  wire [2:0]         face_in,      /* 0:+X, 1:-X, 2:+Y, 3:-Y, 4:+Z, 5:-Z */
	input  wire signed [16:0] u_in,
	input  wire signed [16:0] v_in,         /* Texel coordinates (signed, bit 16 is sign) */
	input  wire [15:0]        size,         /* Face size (n) */

	output wire [2:0]         face_out,     /* Transformed face index */
	output wire [15:0]        u_out,
	output wire [15:0]        v_out         /* Transformed texel coordinates */
);

	generate
	if (ENABLE_3D_CUBE) begin : g_cube_edge

	reg [2:0]  face_out_r;
	reg [15:0] u_out_r;
	reg [15:0] v_out_r;

	assign face_out = face_out_r;
	assign u_out    = u_out_r;
	assign v_out    = v_out_r;

	/* Out-of-bounds detection */
	wire [15:0] u_cmp_d, v_cmp_d, n1, n1u, n1v;
	wire u_cmp_bo, v_cmp_bo;
	wire [2:0] sub_bo_unused;

	am_sub #(.W(16)) u_cmp_u (.a(u_in[15:0]), .b(size), .bi(1'b0), .d(u_cmp_d), .bo(u_cmp_bo));
	am_sub #(.W(16)) u_cmp_v (.a(v_in[15:0]), .b(size), .bi(1'b0), .d(v_cmp_d), .bo(v_cmp_bo));
	am_sub #(.W(16)) u_sub_n1 (.a(size), .b(16'd0), .bi(1'b1), .d(n1), .bo(sub_bo_unused[0]));
	am_sub #(.W(16)) u_sub_n1u (.a(size), .b(u_in[15:0]), .bi(1'b1), .d(n1u), .bo(sub_bo_unused[1]));
	am_sub #(.W(16)) u_sub_n1v (.a(size), .b(v_in[15:0]), .bi(1'b1), .d(n1v), .bo(sub_bo_unused[2]));

	wire oi_lo_s0 = u_in[16];
	wire oj_lo_s0 = v_in[16];
	wire oi_hi_s0 = !u_in[16] && !u_cmp_bo;
	wire oj_hi_s0 = !v_in[16] && !v_cmp_bo;
	wire oi_s0 = oi_lo_s0 || oi_hi_s0;
	wire oj_s0 = oj_lo_s0 || oj_hi_s0;
	wire [1:0] e_s0 = oi_s0 ? {1'b0, oi_hi_s0} : {1'b1, oj_hi_s0};

	reg [2:0] g_s0;
	reg [1:0] xi_s0, xj_s0;
	always @(*) begin
		case ({face_in, e_s0})
		5'b000_00: {g_s0, xi_s0, xj_s0} = {3'd4, 2'd1, 2'd2};
		5'b000_01: {g_s0, xi_s0, xj_s0} = {3'd5, 2'd0, 2'd2};
		5'b000_10: {g_s0, xi_s0, xj_s0} = {3'd2, 2'd1, 2'd3};
		5'b000_11: {g_s0, xi_s0, xj_s0} = {3'd3, 2'd1, 2'd2};

		5'b001_00: {g_s0, xi_s0, xj_s0} = {3'd5, 2'd1, 2'd2};
		5'b001_01: {g_s0, xi_s0, xj_s0} = {3'd4, 2'd0, 2'd2};
		5'b001_10: {g_s0, xi_s0, xj_s0} = {3'd2, 2'd0, 2'd2};
		5'b001_11: {g_s0, xi_s0, xj_s0} = {3'd3, 2'd0, 2'd3};

		5'b010_00: {g_s0, xi_s0, xj_s0} = {3'd1, 2'd2, 2'd0};
		5'b010_01: {g_s0, xi_s0, xj_s0} = {3'd0, 2'd3, 2'd0};
		5'b010_10: {g_s0, xi_s0, xj_s0} = {3'd5, 2'd3, 2'd0};
		5'b010_11: {g_s0, xi_s0, xj_s0} = {3'd4, 2'd2, 2'd0};

		5'b011_00: {g_s0, xi_s0, xj_s0} = {3'd1, 2'd3, 2'd1};
		5'b011_01: {g_s0, xi_s0, xj_s0} = {3'd0, 2'd2, 2'd1};
		5'b011_10: {g_s0, xi_s0, xj_s0} = {3'd4, 2'd2, 2'd1};
		5'b011_11: {g_s0, xi_s0, xj_s0} = {3'd5, 2'd3, 2'd1};

		5'b100_00: {g_s0, xi_s0, xj_s0} = {3'd1, 2'd1, 2'd2};
		5'b100_01: {g_s0, xi_s0, xj_s0} = {3'd0, 2'd0, 2'd2};
		5'b100_10: {g_s0, xi_s0, xj_s0} = {3'd2, 2'd2, 2'd1};
		5'b100_11: {g_s0, xi_s0, xj_s0} = {3'd3, 2'd2, 2'd0};

		5'b101_00: {g_s0, xi_s0, xj_s0} = {3'd0, 2'd1, 2'd2};
		5'b101_01: {g_s0, xi_s0, xj_s0} = {3'd1, 2'd0, 2'd2};
		5'b101_10: {g_s0, xi_s0, xj_s0} = {3'd2, 2'd3, 2'd0};
		default:   {g_s0, xi_s0, xj_s0} = {3'd3, 2'd3, 2'd1};
		endcase
	end

	wire both_oob_s0 = oi_s0 && oj_s0;
	wire in_bnd_s0   = !oi_s0 && !oj_s0;
	wire one_oob_s0  = oi_s0 ^ oj_s0;

`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *) wire sel_u_n1  = (both_oob_s0 && !oi_lo_s0) || (one_oob_s0 && (xi_s0 == 2'd1));
	(* max_fanout = 8 *) wire sel_u_u   = in_bnd_s0 || (one_oob_s0 && (xi_s0 == 2'd2) && !oi_s0);
	(* max_fanout = 8 *) wire sel_u_v   = (one_oob_s0 && (xi_s0 == 2'd2) && oi_s0);
	(* max_fanout = 8 *) wire sel_u_n1u = (one_oob_s0 && (xi_s0 == 2'd3) && !oi_s0);
	(* max_fanout = 8 *) wire sel_u_n1v = (one_oob_s0 && (xi_s0 == 2'd3) && oi_s0);

	(* max_fanout = 8 *) wire sel_v_n1  = (both_oob_s0 && !oj_lo_s0) || (one_oob_s0 && (xj_s0 == 2'd1));
	(* max_fanout = 8 *) wire sel_v_u   = (one_oob_s0 && (xj_s0 == 2'd2) && !oi_s0);
	(* max_fanout = 8 *) wire sel_v_v   = in_bnd_s0 || (one_oob_s0 && (xj_s0 == 2'd2) && oi_s0);
	(* max_fanout = 8 *) wire sel_v_n1u = (one_oob_s0 && (xj_s0 == 2'd3) && !oi_s0);
	(* max_fanout = 8 *) wire sel_v_n1v = (one_oob_s0 && (xj_s0 == 2'd3) && oi_s0);
`else
	wire sel_u_n1  = (both_oob_s0 && !oi_lo_s0) || (one_oob_s0 && (xi_s0 == 2'd1));
	wire sel_u_u   = in_bnd_s0 || (one_oob_s0 && (xi_s0 == 2'd2) && !oi_s0);
	wire sel_u_v   = (one_oob_s0 && (xi_s0 == 2'd2) && oi_s0);
	wire sel_u_n1u = (one_oob_s0 && (xi_s0 == 2'd3) && !oi_s0);
	wire sel_u_n1v = (one_oob_s0 && (xi_s0 == 2'd3) && oi_s0);

	wire sel_v_n1  = (both_oob_s0 && !oj_lo_s0) || (one_oob_s0 && (xj_s0 == 2'd1));
	wire sel_v_u   = (one_oob_s0 && (xj_s0 == 2'd2) && !oi_s0);
	wire sel_v_v   = in_bnd_s0 || (one_oob_s0 && (xj_s0 == 2'd2) && oi_s0);
	wire sel_v_n1u = (one_oob_s0 && (xj_s0 == 2'd3) && !oi_s0);
	wire sel_v_n1v = (one_oob_s0 && (xj_s0 == 2'd3) && oi_s0);
`endif

	wire [2:0]  comb_face = one_oob_s0 ? g_s0 : face_in;
	wire [15:0] comb_u = (sel_u_n1  ? n1         : 16'd0) |
	                     (sel_u_u   ? u_in[15:0] : 16'd0) |
	                     (sel_u_v   ? v_in[15:0] : 16'd0) |
	                     (sel_u_n1u ? n1u        : 16'd0) |
	                     (sel_u_n1v ? n1v        : 16'd0);
	wire [15:0] comb_v = (sel_v_n1  ? n1         : 16'd0) |
	                     (sel_v_u   ? u_in[15:0] : 16'd0) |
	                     (sel_v_v   ? v_in[15:0] : 16'd0) |
	                     (sel_v_n1u ? n1u        : 16'd0) |
	                     (sel_v_n1v ? n1v        : 16'd0);

	reg [2:0]  r_face_out;
	reg [15:0] r_u_out, r_v_out;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_face_out <= 3'd0;
			r_u_out    <= 16'd0;
			r_v_out    <= 16'd0;
		end else if (en) begin
			r_face_out <= comb_face;
			r_u_out    <= comb_u;
			r_v_out    <= comb_v;
		end
	end

	always @(*) begin
		face_out_r = (LAT >= 1) ? r_face_out : comb_face;
		u_out_r    = (LAT >= 1) ? r_u_out    : comb_u;
		v_out_r    = (LAT >= 1) ? r_v_out    : comb_v;
	end

	wire unused_lat0 = (LAT == 0) ? &{1'b0, clk, en, r_face_out, r_u_out, r_v_out} : 1'b0;
	wire unused_ok = &{1'b0, sub_bo_unused, u_cmp_d, v_cmp_d, unused_lat0};

	end else begin : g_stub

		assign face_out = face_in;
		assign u_out    = u_in[15:0];
		assign v_out    = v_in[15:0];

		wire unused_cube_edge_stub = &{1'b0, clk, rst_n, en, u_in[16], v_in[16], size};

	end
	endgenerate

endmodule

`default_nettype wire
