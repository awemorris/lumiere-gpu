/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_fadd: fp32 adder / subtractor for RX pipeline (LAT = 0 or 4).
 * Wraps rtl/library-xilinx7/fp/am_fp_add directly for Xilinx 7-Series LUT6/CARRY4.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx_fadd #(
	parameter LAT = 4
) (
	input wire clk,
	input wire rst_n,
	input wire i_valid,
	input wire [31:0] i_a,
	input wire [31:0] i_b,
	input wire i_sub,
	output wire o_valid,
	output wire [31:0] o_r
);
	am_fp_add #(.LAT(LAT)) u_fadd (
		.clk(clk),
		.rst_n(rst_n),
		.i_valid(i_valid),
		.i_a(i_a),
		.i_b(i_b),
		.i_sub(i_sub),
		.o_valid(o_valid),
		.o_r(o_r)
	);
endmodule

`default_nettype wire
