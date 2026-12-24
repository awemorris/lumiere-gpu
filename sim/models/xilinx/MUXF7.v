/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * MUXF7: simulation model for Xilinx 7-series F7 mux.
 */

`timescale 1ns / 1ps
`default_nettype none

module MUXF7 (
	output wire O,
	input wire I0,
	input wire I1,
	input wire S
);
	assign O = S ? I1 : I0;
endmodule

`default_nettype wire
