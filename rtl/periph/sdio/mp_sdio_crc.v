/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_sdio_crc.v: Hardware SDIO CRC7 (CMD channel) and CRC16-CCITT (DAT lanes).
 *   - mp_sdio_crc7 : G(x) = x^7 + x^3 + 1
 *   - mp_sdio_crc16: G(x) = x^16 + x^12 + x^5 + 1
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_sdio_crc7 (
	input  wire       clk,
	input  wire       rst_n,
	input  wire       clr_i,
	input  wire       en_i,
	input  wire       bit_i,
	output reg  [6:0] crc_o,
	output wire [6:0] crc_next_o
);
	wire inv = bit_i ^ crc_o[6];
	assign crc_next_o = {crc_o[5], crc_o[4], crc_o[3], crc_o[2] ^ inv, crc_o[1], crc_o[0], inv};

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			crc_o <= 7'd0;
		end else if (clr_i) begin
			crc_o <= 7'd0;
		end else if (en_i) begin
			crc_o <= crc_next_o;
		end
	end
endmodule

module mp_sdio_crc16 (
	input  wire        clk,
	input  wire        rst_n,
	input  wire        clr_i,
	input  wire        en_i,
	input  wire        bit_i,
	output reg  [15:0] crc_o,
	output wire [15:0] crc_next_o
);
	wire inv = bit_i ^ crc_o[15];
	assign crc_next_o = {
		crc_o[14:12],
		crc_o[11] ^ inv,
		crc_o[10:5],
		crc_o[4] ^ inv,
		crc_o[3:0],
		inv
	};

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			crc_o <= 16'd0;
		end else if (clr_i) begin
			crc_o <= 16'd0;
		end else if (en_i) begin
			crc_o <= crc_next_o;
		end
	end
endmodule

`default_nettype wire
