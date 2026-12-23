/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_amb_noc: Top wrapper combining XLS-generated atg_mc_amb_noc_core with
 * atg_mc_amb_noc_amb_wrap (Lumiere standard AMB target port).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_amb_noc #(
	parameter integer LINE_BYTES = 32,
	parameter integer LINE_SHIFT = 5
) (
	input  wire                        clk,
	input  wire                        rst_n,
	/* Lumiere Standard AMB Target Port */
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
	output wire                        amb_rsp_error
);
	wire [324:0] xls_amb_req_dat;
	wire         xls_amb_req_vld;
	wire         xls_amb_req_rdy;
	wire [265:0] xls_amb_rsp_dat;
	wire         xls_amb_rsp_vld;
	wire         xls_amb_rsp_rdy;

	atg_mc_amb_noc_core u_core (
		.clk(clk),
		.rst_n(rst_n),
		._amb_req_r(xls_amb_req_dat),
		._amb_req_r_vld(xls_amb_req_vld),
		._amb_req_r_rdy(xls_amb_req_rdy),
		._amb_rsp_s(xls_amb_rsp_dat),
		._amb_rsp_s_vld(xls_amb_rsp_vld),
		._amb_rsp_s_rdy(xls_amb_rsp_rdy)
	);

	atg_mc_amb_noc_amb_wrap #(
		.LINE_BYTES(LINE_BYTES),
		.LINE_SHIFT(LINE_SHIFT)
	) u_amb_wrap (
		.amb_req_valid(amb_req_valid),
		.amb_req_ready(amb_req_ready),
		.amb_req_write(amb_req_write),
		.amb_req_line(amb_req_line),
		.amb_req_be(amb_req_be),
		.amb_req_wdata(amb_req_wdata),
		.amb_req_tag(amb_req_tag),
		.amb_req_chk(amb_req_chk),
		.amb_rsp_valid(amb_rsp_valid),
		.amb_rsp_write(amb_rsp_write),
		.amb_rsp_tag(amb_rsp_tag),
		.amb_rsp_rdata(amb_rsp_rdata),
		.amb_rsp_error(amb_rsp_error),
		.xls_amb_req_dat(xls_amb_req_dat),
		.xls_amb_req_vld(xls_amb_req_vld),
		.xls_amb_req_rdy(xls_amb_req_rdy),
		.xls_amb_rsp_dat(xls_amb_rsp_dat),
		.xls_amb_rsp_vld(xls_amb_rsp_vld),
		.xls_amb_rsp_rdy(xls_amb_rsp_rdy)
	);
endmodule

`default_nettype wire
