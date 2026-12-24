/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_fmul: fp32 multiplier for RX pipeline (LAT = 0 or 4).
 * Wraps rtl/library-xilinx7/fp/am_fp_mul directly (2x DSP48E1 cascade on 7-Series).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx_fmul #(
	parameter LAT = 4
) (
	input wire clk,
	input wire rst_n,
	input wire i_valid,
	input wire [31:0] i_a,
	input wire [31:0] i_b,
	output wire o_valid,
	output wire [31:0] o_r
);
	am_fp_mul #(.LAT(LAT)) u_fmul (
		.clk(clk),
		.rst_n(rst_n),
		.i_valid(i_valid),
		.i_a(i_a),
		.i_b(i_b),
		.o_valid(o_valid),
		.o_r(o_r)
	);
endmodule

`default_nettype wire
