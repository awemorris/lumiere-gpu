/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_blt: 2D Blitter top wrapper (Stage 2 Base RTL, Verilog-2005, arith-lint = 0).
 *   - Instantiates atg_blt_core + atg_amb_wrap
 *   - Exposes unpacked Class E valid/ready control/kick/abort/status ports
 *   - Exposes Lumiere 64B AMB client port (amb_req_*, amb_rsp_* without rsp_ready)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_blt #(
	parameter integer LINE_BYTES       = 64,
	parameter integer LINE_SHIFT       = 6,
	parameter integer PA_BITS          = 40,
	parameter integer OUTSTANDING_LOG2 = 3
) (
	input  wire                          clk,
	input  wire                          rst_n,
	/* StatePipe control channel (Class E) */
	input  wire                          ctrl_valid,
	output wire                          ctrl_ready,
	input  wire                          ctrl_we,
	input  wire [9:0]                    ctrl_idx,
	input  wire [31:0]                   ctrl_wdata,
	input  wire [7:0]                    ctrl_ctrl,
	input  wire                          ctrl_core_rst_n,
	/* BltKick command channel (Class E) */
	input  wire                          kick_valid,
	output wire                          kick_ready,
	input  wire [2:0]                    kick_op,
	input  wire [31:0]                   kick_dst_addr,
	input  wire [31:0]                   kick_src_addr,
	input  wire [15:0]                   kick_dst_pitch,
	input  wire [15:0]                   kick_src_pitch,
	input  wire [15:0]                   kick_width,
	input  wire [15:0]                   kick_height,
	input  wire [127:0]                  kick_color,
	input  wire [7:0]                    kick_fmt,
	/* Abort channel (Class E) */
	input  wire                          abort_valid,
	output wire                          abort_ready,
	input  wire                          abort_flag,
	/* BltStatus output channel (Class E) */
	output wire                          status_valid,
	input  wire                          status_ready,
	output wire                          status_busy,
	output wire                          status_done,
	output wire                          status_error,
	/* Lumiere 64B AMB Client Port (amb_rsp has NO ready) */
	output wire                          amb_req_valid,
	input  wire                          amb_req_ready,
	output wire                          amb_req_write,
	output wire [PA_BITS-LINE_SHIFT-1:0] amb_req_line,
	output wire [LINE_BYTES-1:0]         amb_req_be,
	output wire [LINE_BYTES*8-1:0]       amb_req_wdata,
	output wire [7:0]                    amb_req_tag,
	output wire                          amb_req_nocache,
	input  wire                          amb_rsp_valid,
	input  wire                          amb_rsp_write,
	input  wire [7:0]                    amb_rsp_tag,
	input  wire [LINE_BYTES*8-1:0]       amb_rsp_rdata,
	input  wire                          amb_rsp_error,
	input  wire                          amb_rsp_nocache
);

	/* MSB-first boundary struct pack/unpack */
	wire [51:0] ctrl_packed = {
		ctrl_we,
		ctrl_idx,
		ctrl_wdata,
		ctrl_ctrl,
		ctrl_core_rst_n
	};

	wire [266:0] kick_packed = {
		kick_op,
		kick_dst_addr,
		kick_src_addr,
		kick_dst_pitch,
		kick_src_pitch,
		kick_width,
		kick_height,
		kick_color,
		kick_fmt
	};

	wire   [2:0] status_packed;
	assign status_busy  = status_packed[2];
	assign status_done  = status_packed[1];
	assign status_error = status_packed[0];

	wire [619:0] xls_amb_req_dat;
	wire         xls_amb_req_vld;
	wire         xls_amb_req_rdy;
	wire [522:0] xls_amb_rsp_dat;
	wire         xls_amb_rsp_vld;
	wire         xls_amb_rsp_rdy;

	atg_blt_core u_core (
		.clk            (clk),
		.rst_n          (rst_n),
		._ctrl_r        (ctrl_packed),
		._ctrl_r_vld    (ctrl_valid),
		._ctrl_r_rdy    (ctrl_ready),
		._kick_r        (kick_packed),
		._kick_r_vld    (kick_valid),
		._kick_r_rdy    (kick_ready),
		._abort_r       (abort_flag),
		._abort_r_vld   (abort_valid),
		._abort_r_rdy   (abort_ready),
		._amb_req_s     (xls_amb_req_dat),
		._amb_req_s_vld (xls_amb_req_vld),
		._amb_req_s_rdy (xls_amb_req_rdy),
		._amb_rsp_r     (xls_amb_rsp_dat),
		._amb_rsp_r_vld (xls_amb_rsp_vld),
		._amb_rsp_r_rdy (xls_amb_rsp_rdy),
		._status_s      (status_packed),
		._status_s_vld  (status_valid),
		._status_s_rdy  (status_ready)
	);

	atg_amb_wrap #(
		.LINE_BYTES       (LINE_BYTES),
		.LINE_SHIFT       (LINE_SHIFT),
		.PA_BITS          (PA_BITS),
		.OUTSTANDING_LOG2 (OUTSTANDING_LOG2)
	) u_amb_wrap (
		.clk             (clk),
		.rst_n           (rst_n),
		.xls_amb_req_dat (xls_amb_req_dat),
		.xls_amb_req_vld (xls_amb_req_vld),
		.xls_amb_req_rdy (xls_amb_req_rdy),
		.xls_amb_rsp_dat (xls_amb_rsp_dat),
		.xls_amb_rsp_vld (xls_amb_rsp_vld),
		.xls_amb_rsp_rdy (xls_amb_rsp_rdy),
		.amb_req_valid   (amb_req_valid),
		.amb_req_ready   (amb_req_ready),
		.amb_req_write   (amb_req_write),
		.amb_req_line    (amb_req_line),
		.amb_req_be      (amb_req_be),
		.amb_req_wdata   (amb_req_wdata),
		.amb_req_tag     (amb_req_tag),
		.amb_req_nocache (amb_req_nocache),
		.amb_rsp_valid   (amb_rsp_valid),
		.amb_rsp_write   (amb_rsp_write),
		.amb_rsp_tag     (amb_rsp_tag),
		.amb_rsp_rdata   (amb_rsp_rdata),
		.amb_rsp_error   (amb_rsp_error),
		.amb_rsp_nocache (amb_rsp_nocache)
	);

endmodule

`default_nettype wire
