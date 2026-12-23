/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * hw_sub_dsp: W-bit subtractor using DSP resources.
 *
 * Under SYNTH_KINTEX7 / SYNTH_ZYNQ_ULTRASCALE:
 *   Mapped directly to DSP slice (DSP48E1 / DSP48E2) using use_dsp = "yes".
 * Under other platforms (ASIC / generic simulation):
 *   Identical behavior to hw_sub (standard behavioral subtraction).
 */

`timescale 1ns / 1ps
`default_nettype none


module hw_sub_dsp #(
	parameter W = 32
) (
	input wire [W-1:0] a,
	input wire [W-1:0] b,
	input wire bi,
	output wire [W-1:0] d,
	output wire bo
);
	hw_sub #(.W(W)) u_sub_asic (.a(a), .b(b), .bi(bi), .d(d), .bo(bo));
endmodule

`default_nettype wire
