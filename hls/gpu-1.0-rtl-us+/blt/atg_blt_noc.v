/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_blt_noc: Top wrapper combining XLS-generated atg_blt_noc_core with
 * atg_blt_noc_amb_wrap (Lumiere standard AMB client port).
 * Boundary class: Class E (valid/ready on cmd/rsp + AMB client port).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_blt_noc #(
	parameter integer LINE_BYTES       = 64,
	parameter integer LINE_SHIFT       = 6,
	parameter integer OUTSTANDING_LOG2 = 4
) (
	input  wire                        clk,
	input  wire                        rst_n,
	/* Command / Response streaming ports */
	input  wire [631:0]                cmd_dat,
	input  wire                        cmd_vld,
	output wire                        cmd_rdy,
	output wire [321:0]                rsp_dat,
	output wire                        rsp_vld,
	input  wire                        rsp_rdy,
	/* Lumiere Standard AMB Client Port */
	output wire                        amb_req_valid,
	input  wire                        amb_req_ready,
	output wire                        amb_req_write,
	output wire [32-LINE_SHIFT-1:0]    amb_req_line,
	output wire [LINE_BYTES-1:0]       amb_req_be,
	output wire [LINE_BYTES*8-1:0]     amb_req_wdata,
	output wire [7:0]                  amb_req_tag,
	output wire                        amb_req_chk,
	input  wire                        amb_rsp_valid,
	input  wire                        amb_rsp_write,
	input  wire [7:0]                  amb_rsp_tag,
	input  wire [LINE_BYTES*8-1:0]     amb_rsp_rdata,
	input  wire                        amb_rsp_error
);
	wire [324:0] xls_amb_req_dat;
	wire         xls_amb_req_vld;
	wire         xls_amb_req_rdy;
	wire [265:0] xls_amb_rsp_dat;
	wire         xls_amb_rsp_vld;
	wire         xls_amb_rsp_rdy;

	atg_blt_noc_core u_core (
		.clk(clk),
		.rst_n(rst_n),
		._cmd_r(cmd_dat),
		._cmd_r_vld(cmd_vld),
		._cmd_r_rdy(cmd_rdy),
		._rsp_s(rsp_dat),
		._rsp_s_vld(rsp_vld),
		._rsp_s_rdy(rsp_rdy),
		._amb_req_s(xls_amb_req_dat),
		._amb_req_s_vld(xls_amb_req_vld),
		._amb_req_s_rdy(xls_amb_req_rdy),
		._amb_rsp_r(xls_amb_rsp_dat),
		._amb_rsp_r_vld(xls_amb_rsp_vld),
		._amb_rsp_r_rdy(xls_amb_rsp_rdy)
	);

	atg_blt_noc_amb_wrap #(
		.LINE_BYTES(LINE_BYTES),
		.LINE_SHIFT(LINE_SHIFT),
		.OUTSTANDING_LOG2(OUTSTANDING_LOG2)
	) u_amb_wrap (
		.clk(clk),
		.rst_n(rst_n),
		.xls_amb_req_dat(xls_amb_req_dat),
		.xls_amb_req_vld(xls_amb_req_vld),
		.xls_amb_req_rdy(xls_amb_req_rdy),
		.xls_amb_rsp_dat(xls_amb_rsp_dat),
		.xls_amb_rsp_vld(xls_amb_rsp_vld),
		.xls_amb_rsp_rdy(xls_amb_rsp_rdy),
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
		.amb_rsp_error(amb_rsp_error)
	);
endmodule

`default_nettype wire
