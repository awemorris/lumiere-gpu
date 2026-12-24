/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_cube_edge: Cube map boundary (Face Edge) texel coordinate remapping
 * for seamless filtering (Phase 005 / ws002-p005).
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
	wire oi_hi_s0 = !u_in[16] && !u_cmp_bo;
	wire oj_lo_s0 = v_in[16];
	wire oj_hi_s0 = !v_in[16] && !v_cmp_bo;
	wire oi_s0 = oi_lo_s0 || oi_hi_s0;
	wire oj_s0 = oj_lo_s0 || oj_hi_s0;
	wire [1:0] e_s0 = oi_s0 ? {1'b0, oi_hi_s0} : {1'b1, oj_hi_s0};

	/* Explicit parallel LUT by face_in + 4:1 mux by e_s0 (avoids $mem ROM inference) */
	reg [6:0] lut_e0, lut_e1, lut_e2, lut_e3;
	always @(*) begin
		case (face_in)
		3'd0: begin
			lut_e0 = {3'd4, 2'd1, 2'd2};
			lut_e1 = {3'd5, 2'd0, 2'd2};
			lut_e2 = {3'd2, 2'd1, 2'd3};
			lut_e3 = {3'd3, 2'd1, 2'd2};
		end
		3'd1: begin
			lut_e0 = {3'd5, 2'd1, 2'd2};
			lut_e1 = {3'd4, 2'd0, 2'd2};
			lut_e2 = {3'd2, 2'd0, 2'd2};
			lut_e3 = {3'd3, 2'd0, 2'd3};
		end
		3'd2: begin
			lut_e0 = {3'd1, 2'd2, 2'd0};
			lut_e1 = {3'd0, 2'd3, 2'd0};
			lut_e2 = {3'd5, 2'd3, 2'd0};
			lut_e3 = {3'd4, 2'd2, 2'd0};
		end
		3'd3: begin
			lut_e0 = {3'd1, 2'd3, 2'd1};
			lut_e1 = {3'd0, 2'd2, 2'd1};
			lut_e2 = {3'd4, 2'd2, 2'd1};
			lut_e3 = {3'd5, 2'd3, 2'd1};
		end
		3'd4: begin
			lut_e0 = {3'd1, 2'd1, 2'd2};
			lut_e1 = {3'd0, 2'd0, 2'd2};
			lut_e2 = {3'd2, 2'd2, 2'd1};
			lut_e3 = {3'd3, 2'd2, 2'd0};
		end
		default: begin
			lut_e0 = {3'd0, 2'd1, 2'd2};
			lut_e1 = {3'd1, 2'd0, 2'd2};
			lut_e2 = {3'd2, 2'd3, 2'd0};
			lut_e3 = {3'd3, 2'd3, 2'd1};
		end
		endcase
	end
	wire [6:0] lut_sel = (e_s0 == 2'd0) ? lut_e0 : (e_s0 == 2'd1) ? lut_e1 : (e_s0 == 2'd2) ? lut_e2 : lut_e3;
	wire [2:0] g_s0  = lut_sel[6:4];
	wire [1:0] xi_s0 = lut_sel[3:2];
	wire [1:0] xj_s0 = lut_sel[1:0];

	wire [15:0] a_s0   = oi_s0 ? v_in[15:0] : u_in[15:0];
	wire [15:0] n1a_s0 = oi_s0 ? n1v        : n1u;
	wire [15:0] ci_s0  = oi_lo_s0 ? 16'd0 : n1;
	wire [15:0] cj_s0  = oj_lo_s0 ? 16'd0 : n1;
	wire [15:0] ri_s0  = (xi_s0 == 2'd0) ? 16'd0 : (xi_s0 == 2'd1) ? n1 : (xi_s0 == 2'd2) ? a_s0 : n1a_s0;
	wire [15:0] rj_s0  = (xj_s0 == 2'd0) ? 16'd0 : (xj_s0 == 2'd1) ? n1 : (xj_s0 == 2'd2) ? a_s0 : n1a_s0;
	wire [2:0]  comb_face = (oi_s0 && oj_s0) ? face_in : (!oi_s0 && !oj_s0) ? face_in : g_s0;
	wire [15:0] comb_u    = (oi_s0 && oj_s0) ? ci_s0   : (!oi_s0 && !oj_s0) ? u_in[15:0] : ri_s0;
	wire [15:0] comb_v    = (oi_s0 && oj_s0) ? cj_s0   : (!oi_s0 && !oj_s0) ? v_in[15:0] : rj_s0;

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
