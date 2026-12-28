/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_sub (DesignWare wrapper): W-bit subtractor with borrow in and out,
 * d = a - b - bi, bo = 1 when a < b + bi. Wraps Synopsys DW01_sub.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_sub #(
	parameter W = 32,
	/* verilator lint_off UNUSEDPARAM */
	parameter USE_DSP = 0
	/* verilator lint_on UNUSEDPARAM */
) (
	input wire [W-1:0] a,
	input wire [W-1:0] b,
	input wire bi,
	output wire [W-1:0] d,
	output wire bo
);
	DW01_sub #(
		.width(W)
	) u_dw_sub (
		.A(a),
		.B(b),
		.CI(bi),
		.DIFF(d),
		.CO(bo)
	);
endmodule

`default_nettype wire
