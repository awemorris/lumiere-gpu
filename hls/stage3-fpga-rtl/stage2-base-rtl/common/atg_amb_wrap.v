/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_amb_wrap: XLS chan<AmbReq> (620b) / chan<AmbRsp> (523b) <-> Lumiere 64B AMB Client Bridge.
 *   - Interface Contract: Class E (valid/ready on XLS side; no-backpressure rsp_valid on AMB side)
 *   - Protects no-backpressure RTL amb_rsp_valid via hw_fifo + hw_add/hw_sub credit counter
 *   - LINE_BYTES = 64, PA_BITS = 40 (34-bit line), MAX_OUTSTANDING = 8 (OUTSTANDING_LOG2 = 3)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_amb_wrap #(
	parameter integer LINE_BYTES       = 64,
	parameter integer LINE_SHIFT       = 6,
	parameter integer PA_BITS          = 40,
	parameter integer OUTSTANDING_LOG2 = 3
) (
	input  wire                        clk,
	input  wire                        rst_n,
	/* XLS Core Streaming Channels (620b AmbReq, 523b AmbRsp) */
	input  wire [619:0]                xls_amb_req_dat,
	input  wire                        xls_amb_req_vld,
	output wire                        xls_amb_req_rdy,
	output wire [522:0]                xls_amb_rsp_dat,
	output wire                        xls_amb_rsp_vld,
	input  wire                        xls_amb_rsp_rdy,
	/* Lumiere Standard 64B AMB Client Port (rsp has NO ready!) */
	output wire                        amb_req_valid,
	input  wire                        amb_req_ready,
	output wire                        amb_req_write,
	output wire [PA_BITS-LINE_SHIFT-1:0] amb_req_line,
	output wire [LINE_BYTES-1:0]       amb_req_be,
	output wire [LINE_BYTES*8-1:0]     amb_req_wdata,
	output wire [7:0]                  amb_req_tag,
	output wire                        amb_req_nocache,
	input  wire                        amb_rsp_valid,
	input  wire                        amb_rsp_write,
	input  wire [7:0]                  amb_rsp_tag,
	input  wire [LINE_BYTES*8-1:0]     amb_rsp_rdata,
	input  wire                        amb_rsp_error,
	input  wire                        amb_rsp_nocache
);
	localparam [OUTSTANDING_LOG2:0] MAX_OUTSTANDING = (1 << OUTSTANDING_LOG2);
	localparam integer CNT_W = OUTSTANDING_LOG2 + 1;

	/* 1. XLS AmbReq (620b) MSB-first struct unpack */
	wire         xls_write   = xls_amb_req_dat[619];
	wire [33:0]  xls_line    = xls_amb_req_dat[618:585];
	wire [63:0]  xls_be      = xls_amb_req_dat[584:521];
	wire [511:0] xls_wdata   = xls_amb_req_dat[520:9];
	wire [7:0]   xls_tag     = xls_amb_req_dat[8:1];
	wire         xls_nocache = xls_amb_req_dat[0];

	/* 2. Credit guard (using hw_add / hw_sub — NO bare +/-) */
	reg  [OUTSTANDING_LOG2:0] inflight_cnt;
	wire [OUTSTANDING_LOG2:0] inc_cnt;
	wire [OUTSTANDING_LOG2:0] dec_cnt;
	wire unused_inc_co;
	wire unused_dec_bo;

	hw_add #(.W(CNT_W)) u_cnt_inc (
		.a(inflight_cnt),
		.b({{OUTSTANDING_LOG2{1'b0}}, 1'b1}),
		.ci(1'b0),
		.s(inc_cnt),
		.co(unused_inc_co)
	);

	hw_sub #(.W(CNT_W)) u_cnt_dec (
		.a(inflight_cnt),
		.b({{OUTSTANDING_LOG2{1'b0}}, 1'b1}),
		.bi(1'b0),
		.d(dec_cnt),
		.bo(unused_dec_bo)
	);

	wire credit_ok       = (inflight_cnt != MAX_OUTSTANDING);
	assign amb_req_valid   = xls_amb_req_vld && credit_ok;
	assign xls_amb_req_rdy = amb_req_ready && credit_ok;
	assign amb_req_write   = xls_write;
	assign amb_req_line    = xls_line[PA_BITS-LINE_SHIFT-1:0];
	assign amb_req_be      = xls_be;
	assign amb_req_wdata   = xls_wdata;
	assign amb_req_tag     = xls_tag;
	assign amb_req_nocache = xls_nocache;

	wire do_issue = amb_req_valid && amb_req_ready;
	wire do_pop   = xls_amb_rsp_vld && xls_amb_rsp_rdy;

	always @(posedge clk) begin
		if (!rst_n) begin
			inflight_cnt <= {CNT_W{1'b0}};
		end else if (do_issue && !do_pop) begin
			inflight_cnt <= inc_cnt;
		end else if (!do_issue && do_pop) begin
			inflight_cnt <= dec_cnt;
		end
	end

	/* 3. No-backpressure response absorption FIFO (523b AmbRsp) */
	wire [522:0] rsp_packed = {
		amb_rsp_write,
		amb_rsp_tag,
		amb_rsp_rdata,
		amb_rsp_error,
		amb_rsp_nocache
	};
	wire unused_fifo_in_rdy;
	wire [OUTSTANDING_LOG2:0] unused_fifo_cnt;

	hw_fifo #(
		.W(523),
		.DEPTH_LOG2(OUTSTANDING_LOG2)
	) u_rsp_fifo (
		.clk(clk),
		.rst_n(rst_n),
		.in_valid(amb_rsp_valid),
		.in_ready(unused_fifo_in_rdy),
		.in_data(rsp_packed),
		.out_valid(xls_amb_rsp_vld),
		.out_ready(xls_amb_rsp_rdy),
		.out_data(xls_amb_rsp_dat),
		.count(unused_fifo_cnt)
	);

	wire unused_ok = &{1'b0, unused_inc_co, unused_dec_bo, unused_fifo_in_rdy, unused_fifo_cnt};
endmodule

`default_nettype wire
