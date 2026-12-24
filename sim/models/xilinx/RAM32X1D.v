/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * RAM32X1D: simulation model for Xilinx 7-series 32x1 dual-port distributed RAM.
 */

`timescale 1ns / 1ps
`default_nettype none

module RAM32X1D #(
	parameter [31:0] INIT = 32'h00000000
) (
	output wire DPO,
	output wire SPO,
	input wire A0,
	input wire A1,
	input wire A2,
	input wire A3,
	input wire A4,
	input wire D,
	input wire DPRA0,
	input wire DPRA1,
	input wire DPRA2,
	input wire DPRA3,
	input wire DPRA4,
	input wire WCLK,
	input wire WE
);
	reg [31:0] mem;
	initial mem = INIT;

	wire [4:0] wa = {A4, A3, A2, A1, A0};
	wire [4:0] ra = {DPRA4, DPRA3, DPRA2, DPRA1, DPRA0};

	always @(posedge WCLK) begin
		if (WE)
			mem[wa] <= D;
	end

	assign SPO = mem[wa];
	assign DPO = mem[ra];
endmodule

`default_nettype wire
