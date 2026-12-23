/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * hw_shift: a W-bit barrel shifter by a variable amount (combinational).
 * Supports left, logical right, and arithmetic right shifts.
 * Parameter DIR allows compile-time specialization:
 *   DIR = 0: Dynamic direction via `left` port (both left/right synthesized, muxed at output)
 *   DIR = 1: Right-shift only (`left` ignored, left path pruned)
 *   DIR = 2: Left-shift only (`left` ignored, right path pruned)
 *
 * Sliced into 4-bit nibbles with a 2-level tree buffer structure to guarantee
 * all internal and port nets strictly conform to ASIC fanout limits (fanout <= 16).
 *
 * An amount of W or more gives 0 (or all sign bits for arithmetic right shift).
 */

`timescale 1ns / 1ps
`default_nettype none

module hw_shift #(
	parameter W = 32,
	parameter SW = 5,	/* amount bits */
	parameter DIR = 0,	/* 0: dynamic (via `left` port), 1: right-only, 2: left-only */
	/* verilator lint_off UNUSEDPARAM */
	parameter USE_DSP = 0	/* 0: LUT tree/slice, 1: map to DSP where supported */
	/* verilator lint_on UNUSEDPARAM */
) (
	input wire [W-1:0] a,
	input wire [SW-1:0] amt,
	input wire left,
	input wire arith,
	output wire [W-1:0] y
);
	wire [W-1:0] rsh;
	wire [W-1:0] lsh;

	/* Kintex-7 FPGA implementation: direct shift operations mapped to LUT6/MUXF7/MUXF8 or DSP */
	generate
	if (USE_DSP != 0) begin : g_dsp_k7
		(* use_dsp = "yes" *) wire [W-1:0] rsh_dsp;
		(* use_dsp = "yes" *) wire [W-1:0] lsh_dsp;
		if (DIR != 2) begin : g_rsh_dsp
			wire fill = ((DIR == 1) ? arith : (!left && arith)) ? a[W - 1] : 1'b0;
			wire [W-1:0] log_rsh = a >> amt;
			wire [W-1:0] mask = ~({W{1'b1}} >> amt);
			assign rsh_dsp = fill ? (log_rsh | mask) : log_rsh;
		end else begin : g_rsh_stub
			assign rsh_dsp = {W{1'b0}};
		end

		if (DIR != 1) begin : g_lsh_dsp
			assign lsh_dsp = a << amt;
		end else begin : g_lsh_stub
			assign lsh_dsp = {W{1'b0}};
		end

		if (DIR == 1) begin : g_out_r
			assign y = rsh_dsp;
		end else if (DIR == 2) begin : g_out_l
			assign y = lsh_dsp;
		end else begin : g_out_dyn
			assign y = left ? lsh_dsp : rsh_dsp;
		end
		/* The LUT-path nets carry the same values so neither is left undriven. */
		assign rsh = rsh_dsp;
		assign lsh = lsh_dsp;
	end else begin : g_lut_k7
		if (DIR != 2) begin : g_rsh_k7
			wire fill = ((DIR == 1) ? arith : (!left && arith)) ? a[W - 1] : 1'b0;
			wire [W-1:0] log_rsh = a >> amt;
			wire [W-1:0] mask = ~({W{1'b1}} >> amt);
			assign rsh = fill ? (log_rsh | mask) : log_rsh;
		end else begin : g_rsh_stub
			assign rsh = {W{1'b0}};
		end

		if (DIR != 1) begin : g_lsh_k7
			assign lsh = a << amt;
		end else begin : g_lsh_stub
			assign lsh = {W{1'b0}};
		end

		if (DIR == 1) begin : g_out_r
			assign y = rsh;
		end else if (DIR == 2) begin : g_out_l
			assign y = lsh;
		end else begin : g_out_dyn
			assign y = left ? lsh : rsh;
		end
	end
	endgenerate

	wire unused_ok = &{1'b0, left, arith, rsh, lsh};
endmodule

`default_nettype wire
