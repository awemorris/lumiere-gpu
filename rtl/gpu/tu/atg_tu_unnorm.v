/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_unnorm: an unnormalized coordinate, floor(u × 256) clamped to
 * [−2^28, 2^28] (the former function tu_unnorm of include/atg_tu_fn.vh;
 * the reference model tumodel unnorm_c).
 *
 * Latency:
 * - LAT = 0: combinational
 * - LAT = 1: 1 cycle pipeline register in internal atg_tu_fx32
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_unnorm #(
	parameter LAT = 0
) (
	input wire clk,
	input wire rst_n,
	input wire en,
	input wire [31:0] f,
	output wire signed [29:0] c
);
	wire [31:0] tx_s0;
	atg_tu_fx32 #(.LAT(LAT >= 2 ? 2 : LAT)) u_tx (.clk(clk), .rst_n(rst_n), .en(en), .f(f), .sh(5'd8), .q(tx_s0));

	reg [31:0] r_tx;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_tx <= 32'd0;
		end else if (en) begin
			r_tx <= tx_s0;
		end
	end
	wire [31:0] tx = (LAT >= 2) ? r_tx : tx_s0;
	wire tx_lt_min_w = tx[31] && (tx[30:28] != 3'b111);
	(* keep = "true" *) wire gt_nz0 = |tx[5:0];
	(* keep = "true" *) wire gt_nz1 = |tx[11:6];
	(* keep = "true" *) wire gt_nz2 = |tx[17:12];
	(* keep = "true" *) wire gt_nz3 = |tx[23:18];
	(* keep = "true" *) wire gt_nz4 = |tx[27:24];
	(* keep = "true" *) wire gt_nz_all = gt_nz0 | gt_nz1 | gt_nz2 | gt_nz3 | gt_nz4;
	(* keep = "true" *) wire tx_gt_max_w = !tx[31] && (tx[30:28] != 3'b000 && (tx[30:28] != 3'b001 || gt_nz_all));
	wire [3:0] tx_lt_min = {4{tx_lt_min_w}};
	wire [3:0] tx_gt_max = {4{tx_gt_max_w}};
	wire [29:0] c_min = -30'sd268435456;
	wire [29:0] c_max =  30'sd268435456;
	assign c[7:0]   = tx_lt_min[0] ? c_min[7:0]   : tx_gt_max[0] ? c_max[7:0]   : tx[7:0];
	assign c[15:8]  = tx_lt_min[1] ? c_min[15:8]  : tx_gt_max[1] ? c_max[15:8]  : tx[15:8];
	assign c[23:16] = tx_lt_min[2] ? c_min[23:16] : tx_gt_max[2] ? c_max[23:16] : tx[23:16];
	assign c[29:24] = tx_lt_min[3] ? c_min[29:24] : tx_gt_max[3] ? c_max[29:24] : tx[29:24];

	wire unused_lat0 = (LAT == 0) ? &{1'b0, clk, rst_n, en} : 1'b0;
	wire unused_ok = &{1'b0, unused_lat0, tx[31:30]};
endmodule

`default_nettype wire
