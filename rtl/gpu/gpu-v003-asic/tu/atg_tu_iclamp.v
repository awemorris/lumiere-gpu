/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_iclamp: a signed integer clamped into [0, n − 1] (the former
 * function iclamp of atg_tu_foot).  Combinational.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_iclamp #(
	parameter LAT = 0
) (
	input wire clk,
	input wire rst_n,
	input wire en,
	input wire signed [32:0] v,
	input wire [15:0] n,
	output wire [15:0] c,
	output wire oob
);
	wire [15:0] n1;
	wire [15:0] cmp_d_unused;
	wire n1_bo_unused, cmp_bo;
	am_sub #(.W(16)) u_n1 (.a(n), .b(16'd0), .bi(1'b1), .d(n1), .bo(n1_bo_unused));
	am_sub #(.W(16)) u_cmp (.a(v[15:0]), .b(n), .bi(1'b0), .d(cmp_d_unused), .bo(cmp_bo));
	wire v_lt0_s0 = v[32];
	wire v_hi_nz_s0 = (v[31:16] != 16'd0);

	(* dont_touch = "true" *)
	wire rst_inv = !rst_n;

	(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [2:0] r_lt0, r_v_hi_nz, r_cmp_bo;
	(* extract_reset = "no" *) reg [15:0] r_n1, r_v;
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			r_lt0     <= 3'd0;
			r_v_hi_nz <= 3'd0;
			r_cmp_bo  <= 3'd0;
			r_n1      <= 16'd0;
			r_v       <= 16'd0;
		end else if (en) begin
			r_lt0     <= {3{v_lt0_s0}};
			r_v_hi_nz <= {3{v_hi_nz_s0}};
			r_cmp_bo  <= {3{cmp_bo}};
			r_n1      <= n1;
			r_v       <= v[15:0];
		end
	end

	wire [2:0]  s_lt0     = (LAT >= 1) ? r_lt0     : {3{v_lt0_s0}};
	wire [2:0]  s_v_hi_nz = (LAT >= 1) ? r_v_hi_nz : {3{v_hi_nz_s0}};
	wire [2:0]  s_cmp_bo  = (LAT >= 1) ? r_cmp_bo  : {3{cmp_bo}};
	wire        s_ge_n_lo = !s_lt0[0] && (s_v_hi_nz[0] || !s_cmp_bo[0]);
	wire        s_ge_n_hi = !s_lt0[1] && (s_v_hi_nz[1] || !s_cmp_bo[1]);
	wire        s_ge_n_ob = !s_lt0[2] && (s_v_hi_nz[2] || !s_cmp_bo[2]);
	wire [15:0] s_n1      = (LAT >= 1) ? r_n1      : n1;
	wire [15:0] s_v       = (LAT >= 1) ? r_v       : v[15:0];

	assign c[7:0]  = s_lt0[0] ? 8'd0 : s_ge_n_lo ? s_n1[7:0]  : s_v[7:0];
	assign c[15:8] = s_lt0[1] ? 8'd0 : s_ge_n_hi ? s_n1[15:8] : s_v[15:8];
	assign oob     = s_lt0[2] || s_ge_n_ob;

	wire unused_lat0 = (LAT == 0) ? &{1'b0, clk, en} : 1'b0;
	wire unused_ok = &{1'b0, unused_lat0, cmp_d_unused};
endmodule

`default_nettype wire
