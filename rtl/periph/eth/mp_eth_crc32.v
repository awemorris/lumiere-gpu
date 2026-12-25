/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_eth_crc32: Combinational 8-bit parallel IEEE 802.3 Ethernet CRC-32 step.
 *   Polynomial (reflected): 0xEDB88320 (normal 0x04C11DB7)
 *   Init value            : 0xFFFFFFFF
 *   Wire FCS bytes        : fcs = ~crc, transmitted LSB-first: fcs[7:0]..fcs[31:24]
 *   Valid RX residue      : 0xDEBB20E3 (after feeding payload + 4 FCS bytes)
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_eth_crc32 (
	input  wire [31:0] crc_i,
	input  wire [7:0]  data_i,
	output reg  [31:0] crc_o
);
	integer i;
	reg [31:0] c;

	always @(*) begin
		c = crc_i ^ {24'd0, data_i};
		for (i = 0; i < 8; i = i + 1) begin
			if (c[0])
				c = {1'b0, c[31:1]} ^ 32'hEDB8_8320;
			else
				c = {1'b0, c[31:1]};
		end
		crc_o = c;
	end
endmodule

`default_nettype wire
