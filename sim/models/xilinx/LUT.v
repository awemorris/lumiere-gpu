/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * LUT1..LUT6: X-accurate simulation models for Xilinx 7-series lookup tables.
 * Uses hierarchical Shannon-expansion 2:1 muxes matching Xilinx UNISIM
 * semantics so don't-care or unselected inputs carrying X do not poison O.
 */

`timescale 1ns / 1ps
`default_nettype none

module LUT1 #(
	parameter [1:0] INIT = 2'h0
) (
	input wire I0,
	output wire O
);
	assign O = I0 ? INIT[1] : INIT[0];
endmodule

module LUT2 #(
	parameter [3:0] INIT = 4'h0
) (
	input wire I0, I1,
	output wire O
);
	wire m0 = I0 ? INIT[1] : INIT[0];
	wire m1 = I0 ? INIT[3] : INIT[2];
	assign O = I1 ? m1 : m0;
endmodule

module LUT3 #(
	parameter [7:0] INIT = 8'h0
) (
	input wire I0, I1, I2,
	output wire O
);
	wire [3:0] l1;
	wire [1:0] l2;
	genvar i;
	generate
		for (i = 0; i < 4; i = i + 1) begin : g1
			assign l1[i] = I0 ? INIT[2*i+1] : INIT[2*i];
		end
		for (i = 0; i < 2; i = i + 1) begin : g2
			assign l2[i] = I1 ? l1[2*i+1] : l1[2*i];
		end
	endgenerate
	assign O = I2 ? l2[1] : l2[0];
endmodule

module LUT4 #(
	parameter [15:0] INIT = 16'h0
) (
	input wire I0, I1, I2, I3,
	output wire O
);
	wire [7:0] l1;
	wire [3:0] l2;
	wire [1:0] l3;
	genvar i;
	generate
		for (i = 0; i < 8; i = i + 1) begin : g1
			assign l1[i] = I0 ? INIT[2*i+1] : INIT[2*i];
		end
		for (i = 0; i < 4; i = i + 1) begin : g2
			assign l2[i] = I1 ? l1[2*i+1] : l1[2*i];
		end
		for (i = 0; i < 2; i = i + 1) begin : g3
			assign l3[i] = I2 ? l2[2*i+1] : l2[2*i];
		end
	endgenerate
	assign O = I3 ? l3[1] : l3[0];
endmodule

module LUT5 #(
	parameter [31:0] INIT = 32'h0
) (
	input wire I0, I1, I2, I3, I4,
	output wire O
);
	wire [15:0] l1;
	wire [7:0] l2;
	wire [3:0] l3;
	wire [1:0] l4;
	genvar i;
	generate
		for (i = 0; i < 16; i = i + 1) begin : g1
			assign l1[i] = I0 ? INIT[2*i+1] : INIT[2*i];
		end
		for (i = 0; i < 8; i = i + 1) begin : g2
			assign l2[i] = I1 ? l1[2*i+1] : l1[2*i];
		end
		for (i = 0; i < 4; i = i + 1) begin : g3
			assign l3[i] = I2 ? l2[2*i+1] : l2[2*i];
		end
		for (i = 0; i < 2; i = i + 1) begin : g4
			assign l4[i] = I3 ? l3[2*i+1] : l3[2*i];
		end
	endgenerate
	assign O = I4 ? l4[1] : l4[0];
endmodule

module LUT6 #(
	parameter [63:0] INIT = 64'h0
) (
	input wire I0, I1, I2, I3, I4, I5,
	output wire O
);
	wire [31:0] l1;
	wire [15:0] l2;
	wire [7:0] l3;
	wire [3:0] l4;
	wire [1:0] l5;
	genvar i;
	generate
		for (i = 0; i < 32; i = i + 1) begin : g1
			assign l1[i] = I0 ? INIT[2*i+1] : INIT[2*i];
		end
		for (i = 0; i < 16; i = i + 1) begin : g2
			assign l2[i] = I1 ? l1[2*i+1] : l1[2*i];
		end
		for (i = 0; i < 8; i = i + 1) begin : g3
			assign l3[i] = I2 ? l2[2*i+1] : l2[2*i];
		end
		for (i = 0; i < 4; i = i + 1) begin : g4
			assign l4[i] = I3 ? l3[2*i+1] : l3[2*i];
		end
		for (i = 0; i < 2; i = i + 1) begin : g5
			assign l5[i] = I4 ? l4[2*i+1] : l4[2*i];
		end
	endgenerate
	assign O = I5 ? l5[1] : l5[0];
endmodule

`default_nettype wire
