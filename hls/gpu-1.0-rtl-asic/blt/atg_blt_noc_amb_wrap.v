/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_blt_noc_amb_wrap: Stage 3 ASIC AMBA NoC wrapper for atg_blt_noc_core.
 *   - Unpacks XLS MSB-first struct / LSB-first array packing
 *   - Protects no-backpressure RTL rsp_valid via am_fifo + credit counter
 *   - Registers AMB response inputs before u_rsp_fifo (MemIn>2 = 0)
 *   - 2-stage async-assert / sync-deassert reset tree (RstInD/EN = 0)
 *   - Supports LINE_BYTES=32 (native) and LINE_BYTES=64 (half-line adapter)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_blt_noc_amb_wrap #(
	parameter integer LINE_BYTES       = 64,
	parameter integer LINE_SHIFT       = 6,
	parameter integer OUTSTANDING_LOG2 = 4
) (
	input  wire                        clk,
	input  wire                        rst_n,
	/* XLS Core Streaming Channels */
	input  wire [324:0]                xls_amb_req_dat,
	input  wire                        xls_amb_req_vld,
	output wire                        xls_amb_req_rdy,
	output wire [265:0]                xls_amb_rsp_dat,
	output wire                        xls_amb_rsp_vld,
	input  wire                        xls_amb_rsp_rdy,
	/* Lumiere Standard AMB Client Port (rsp has NO ready!) */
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
	localparam [OUTSTANDING_LOG2:0] MAX_OUTSTANDING = (1 << OUTSTANDING_LOG2);

	/* 2-stage reset tree */
	reg wrap_rst_s0_q;
	reg wrap_rst_s1_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			wrap_rst_s0_q <= 1'b0;
			wrap_rst_s1_q <= 1'b0;
		end else begin
			wrap_rst_s0_q <= 1'b1;
			wrap_rst_s1_q <= wrap_rst_s0_q;
		end
	end

	/* 1. XLS AmbReq (325b) exact bit unpack */
	wire         xls_write = xls_amb_req_dat[324];
	wire [26:0]  xls_line  = xls_amb_req_dat[323:297];
	wire [31:0]  xls_be    = xls_amb_req_dat[296:265];
	wire [255:0] xls_wdata = xls_amb_req_dat[264:9];
	wire [7:0]   xls_tag   = xls_amb_req_dat[8:1];
	wire         xls_chk   = xls_amb_req_dat[0];

	/* 2. Credit guard (using am_add/am_sub — NO bare +/-) */
	reg  [OUTSTANDING_LOG2:0] inflight_cnt;
	wire [OUTSTANDING_LOG2:0] inc_cnt;
	wire [OUTSTANDING_LOG2:0] dec_cnt;
	wire inc_co;
	wire dec_bo;

	am_add #(.W(OUTSTANDING_LOG2 + 1)) u_cnt_inc (
		.a(inflight_cnt),
		.b({{OUTSTANDING_LOG2{1'b0}}, 1'b1}),
		.ci(1'b0),
		.s(inc_cnt),
		.co(inc_co)
	);
	am_sub #(.W(OUTSTANDING_LOG2 + 1)) u_cnt_dec (
		.a(inflight_cnt),
		.b({{OUTSTANDING_LOG2{1'b0}}, 1'b1}),
		.bi(1'b0),
		.d(dec_cnt),
		.bo(dec_bo)
	);

	wire credit_ok = (inflight_cnt < MAX_OUTSTANDING);
	assign amb_req_valid   = xls_amb_req_vld && credit_ok;
	assign xls_amb_req_rdy = amb_req_ready && credit_ok;
	assign amb_req_write   = xls_write;
	assign amb_req_tag     = xls_tag;
	assign amb_req_chk     = xls_chk;

	wire req_fire = amb_req_valid && amb_req_ready;
	wire rsp_pop  = xls_amb_rsp_vld && xls_amb_rsp_rdy;

	always @(posedge clk or negedge wrap_rst_s1_q) begin
		if (!wrap_rst_s1_q) begin
			inflight_cnt <= {(OUTSTANDING_LOG2 + 1){1'b0}};
		end else begin
			if (req_fire && !rsp_pop)
				inflight_cnt <= inc_cnt;
			else if (!req_fire && rsp_pop)
				inflight_cnt <= dec_cnt;
		end
	end

	/* 3. LINE_BYTES adaptation (32B native vs 64B half-line) + input FF stage before FIFO */
	wire [255:0] rsp_rdata_256;
	generate
		if (LINE_BYTES == 64) begin : g_64b
			reg [255:0] half_sel_tbl;
			wire        req_half = xls_line[0];
			wire        rsp_half = half_sel_tbl[amb_rsp_tag];

			assign amb_req_line  = xls_line[26:1];
			assign amb_req_be    = req_half ? {xls_be, 32'd0} : {32'd0, xls_be};
			assign amb_req_wdata = req_half ? {xls_wdata, 256'd0} : {256'd0, xls_wdata};
			assign rsp_rdata_256 = rsp_half ? amb_rsp_rdata[511:256] : amb_rsp_rdata[255:0];

			always @(posedge clk) begin
				if (req_fire) begin
					half_sel_tbl[xls_tag] <= req_half;
				end
			end
		end else begin : g_32b
			assign amb_req_line  = xls_line[32-LINE_SHIFT-1:0];
			assign amb_req_be    = xls_be;
			assign amb_req_wdata = xls_wdata;
			assign rsp_rdata_256 = amb_rsp_rdata[255:0];
		end
	endgenerate

	reg         rsp_in_vld_q;
	reg [265:0] rsp_in_dat_q;
	always @(posedge clk or negedge wrap_rst_s1_q) begin
		if (!wrap_rst_s1_q) begin
			rsp_in_vld_q <= 1'b0;
		end else begin
			rsp_in_vld_q <= amb_rsp_valid;
		end
	end
	always @(posedge clk) begin
		if (amb_rsp_valid) begin
			rsp_in_dat_q <= {amb_rsp_write, amb_rsp_tag, rsp_rdata_256, amb_rsp_error};
		end
	end

	/* 4. No-backpressure response absorption FIFO (driven directly from FFs -> MemIn>2 = 0) */
	wire fifo_in_ready;
	wire [OUTSTANDING_LOG2:0] fifo_count;

	am_fifo #(
		.W(266),
		.DEPTH_LOG2(OUTSTANDING_LOG2)
	) u_rsp_fifo (
		.clk(clk),
		.rst_n(wrap_rst_s1_q),
		.in_valid(rsp_in_vld_q),
		.in_ready(fifo_in_ready),
		.in_data(rsp_in_dat_q),
		.out_valid(xls_amb_rsp_vld),
		.out_ready(xls_amb_rsp_rdy),
		.out_data(xls_amb_rsp_dat),
		.count(fifo_count)
	);

	wire unused_ok = &{1'b0, inc_co, dec_bo, fifo_in_ready, fifo_count};
endmodule

`default_nettype wire
