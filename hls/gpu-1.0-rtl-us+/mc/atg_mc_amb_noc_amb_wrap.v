/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_amb_noc_amb_wrap: Lumiere AMB Target Port <-> XLS chan<AmbReq> in / chan<AmbRsp> out Bridge.
 *   - Packs AmbReq (325b MSB-first) into XLS _amb_req_r
 *   - Unpacks XLS _amb_rsp_s (266b MSB-first) into AMB Target response (no ready)
 *   - Supports LINE_BYTES=32 (native) and LINE_BYTES=64 (half-line adapter)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_amb_noc_amb_wrap #(
	parameter integer LINE_BYTES = 32,
	parameter integer LINE_SHIFT = 5
) (
	/* Lumiere Standard AMB Target Port (rsp has NO ready!) */
	input  wire                        amb_req_valid,
	output wire                        amb_req_ready,
	input  wire                        amb_req_write,
	input  wire [32-LINE_SHIFT-1:0]    amb_req_line,
	input  wire [LINE_BYTES-1:0]       amb_req_be,
	input  wire [LINE_BYTES*8-1:0]     amb_req_wdata,
	input  wire [7:0]                  amb_req_tag,
	input  wire                        amb_req_chk,
	output wire                        amb_rsp_valid,
	output wire                        amb_rsp_write,
	output wire [7:0]                  amb_rsp_tag,
	output wire [LINE_BYTES*8-1:0]     amb_rsp_rdata,
	output wire                        amb_rsp_error,
	/* XLS Core Streaming Channels */
	output wire [324:0]                xls_amb_req_dat,
	output wire                        xls_amb_req_vld,
	input  wire                        xls_amb_req_rdy,
	input  wire [265:0]                xls_amb_rsp_dat,
	input  wire                        xls_amb_rsp_vld,
	output wire                        xls_amb_rsp_rdy
);
	/* 1. Request packing: AmbReq (325b) MSB-first */
	wire [26:0]  xls_line;
	wire [31:0]  xls_be;
	wire [255:0] xls_wdata;

	generate
		if (LINE_BYTES == 64) begin : g_64b
			assign xls_line      = {amb_req_line, 1'b0};
			assign xls_be        = amb_req_be[31:0];
			assign xls_wdata     = amb_req_wdata[255:0];
			assign amb_rsp_rdata = {256'd0, xls_amb_rsp_dat[256:1]};
			wire unused_64b = &{1'b0, amb_req_be[63:32], amb_req_wdata[511:256]};
		end else begin : g_32b
			assign xls_line      = amb_req_line;
			assign xls_be        = amb_req_be;
			assign xls_wdata     = amb_req_wdata;
			assign amb_rsp_rdata = xls_amb_rsp_dat[256:1];
		end
	endgenerate

	assign xls_amb_req_dat = {amb_req_write, xls_line, xls_be, xls_wdata, amb_req_tag, amb_req_chk};
	assign xls_amb_req_vld = amb_req_valid;
	assign amb_req_ready   = xls_amb_req_rdy;

	/* 2. Response unpacking: AmbRsp (266b) MSB-first */
	assign amb_rsp_valid   = xls_amb_rsp_vld;
	assign amb_rsp_write   = xls_amb_rsp_dat[265];
	assign amb_rsp_tag     = xls_amb_rsp_dat[264:257];
	assign amb_rsp_error   = xls_amb_rsp_dat[0];
	assign xls_amb_rsp_rdy = 1'b1;
endmodule

`default_nettype wire
