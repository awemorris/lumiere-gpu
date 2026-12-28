/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop_skid / atg_rop_skid_rep: clean register slice / skid buffer wrappers
 * for Xilinx 7-Series using am_skid (RST_DATA=0 for minimal control sets).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rop_skid #(
	parameter W = 32
) (
	input wire clk,
	input wire rst_n,

	input wire in_valid,
	output wire in_ready,
	input wire [W-1:0] in_data,

	output wire out_valid,
	input wire out_ready,
	output wire [W-1:0] out_data
);
	am_skid #(.W(W), .RST_DATA(0)) u_skid (
		.clk(clk),
		.rst_n(rst_n),
		.in_valid(in_valid),
		.in_ready(in_ready),
		.in_data(in_data),
		.out_valid(out_valid),
		.out_ready(out_ready),
		.out_data(out_data)
	);
endmodule

module atg_rop_skid_rep #(
	parameter W = 563,
	parameter R_W = 10
) (
	input wire clk,
	input wire rst_n,

	input wire in_valid,
	output wire in_ready,
	input wire [W-1:0] in_data,

	output wire out_valid,
	input wire [R_W-1:0] out_ready_vec,
	output wire [W-1:0] out_data
);
	am_skid #(.W(W), .RST_DATA(0)) u_skid (
		.clk(clk),
		.rst_n(rst_n),
		.in_valid(in_valid),
		.in_ready(in_ready),
		.in_data(in_data),
		.out_valid(out_valid),
		.out_ready(out_ready_vec[0]),
		.out_data(out_data)
	);
	wire unused_rdy = &{1'b0, out_ready_vec[R_W-1:1]};
endmodule

`default_nettype wire
