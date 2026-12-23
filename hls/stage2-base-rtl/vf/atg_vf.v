/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_vf: Vertex Fetcher top-level wrapper (Stage 2 Base RTL).
 *   - Instantiates atg_vf_core + atg_amb_wrap (64B AMB client port)
 *   - Interface Contract: Class E (valid/ready on all channels;
 *     no-backpressure amb_rsp_valid absorbed by hw_fifo + credit guard)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_vf #(
	parameter integer LINE_BYTES       = 64,
	parameter integer LINE_SHIFT       = 6,
	parameter integer PA_BITS          = 40,
	parameter integer OUTSTANDING_LOG2 = 3
) (
	input  wire                          clk,
	input  wire                          rst_n,
	/* CP -> VF State/Reset Pipe (Class E, 52b StatePipe) */
	input  wire [51:0]                   ctrl_r,
	input  wire                          ctrl_r_vld,
	output wire                          ctrl_r_rdy,
	/* CP -> VF Draw Kick (Class E, 165b DrawKick) */
	input  wire [164:0]                  kick_r,
	input  wire                          kick_r_vld,
	output wire                          kick_r_rdy,
	/* CP -> VF Session Abort (Class E, 1b) */
	input  wire                          abort_r,
	input  wire                          abort_r_vld,
	output wire                          abort_r_rdy,
	/* Lumiere 64B AMB Client Port (rsp has NO ready) */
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
	input  wire                          amb_rsp_nocache,
	/* VF -> SU Vertex Load (Class E, 43b VertexLoad) */
	output wire [42:0]                   vl_s,
	output wire                          vl_s_vld,
	input  wire                          vl_s_rdy,
	/* VF -> RX Primitive Command (Class E, 27b PrimCmd) */
	output wire [26:0]                   prim_s,
	output wire                          prim_s_vld,
	input  wire                          prim_s_rdy,
	/* VF -> CP Busy Status (Class E, 1b) */
	output wire                          busy_s,
	output wire                          busy_s_vld,
	input  wire                          busy_s_rdy
);
	wire [619:0] core_amb_req_dat;
	wire         core_amb_req_vld;
	wire         core_amb_req_rdy;
	wire [522:0] core_amb_rsp_dat;
	wire         core_amb_rsp_vld;
	wire         core_amb_rsp_rdy;

	atg_vf_core u_core (
		.clk            (clk),
		.rst_n          (rst_n),
		._ctrl_r        (ctrl_r),
		._ctrl_r_vld    (ctrl_r_vld),
		._ctrl_r_rdy    (ctrl_r_rdy),
		._kick_r        (kick_r),
		._kick_r_vld    (kick_r_vld),
		._kick_r_rdy    (kick_r_rdy),
		._abort_r       (abort_r),
		._abort_r_vld   (abort_r_vld),
		._abort_r_rdy   (abort_r_rdy),
		._amb_req_s     (core_amb_req_dat),
		._amb_req_s_vld (core_amb_req_vld),
		._amb_req_s_rdy (core_amb_req_rdy),
		._amb_rsp_r     (core_amb_rsp_dat),
		._amb_rsp_r_vld (core_amb_rsp_vld),
		._amb_rsp_r_rdy (core_amb_rsp_rdy),
		._vl_s          (vl_s),
		._vl_s_vld      (vl_s_vld),
		._vl_s_rdy      (vl_s_rdy),
		._prim_s        (prim_s),
		._prim_s_vld    (prim_s_vld),
		._prim_s_rdy    (prim_s_rdy),
		._busy_s        (busy_s),
		._busy_s_vld    (busy_s_vld),
		._busy_s_rdy    (busy_s_rdy)
	);

	atg_amb_wrap #(
		.LINE_BYTES       (LINE_BYTES),
		.LINE_SHIFT       (LINE_SHIFT),
		.PA_BITS          (PA_BITS),
		.OUTSTANDING_LOG2 (OUTSTANDING_LOG2)
	) u_amb_wrap (
		.clk             (clk),
		.rst_n           (rst_n),
		.xls_amb_req_dat (core_amb_req_dat),
		.xls_amb_req_vld (core_amb_req_vld),
		.xls_amb_req_rdy (core_amb_req_rdy),
		.xls_amb_rsp_dat (core_amb_rsp_dat),
		.xls_amb_rsp_vld (core_amb_rsp_vld),
		.xls_amb_rsp_rdy (core_amb_rsp_rdy),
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
