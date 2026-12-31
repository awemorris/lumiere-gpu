/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_noc_arb: 2-to-1 AMB arbiter for joining a GPC's FPC and STG onto one
 * Top Level Fabric port (spec/atg4.md §8.1).
 *
 * Encodes the requester index in tag[TAG_W-1] on outgoing requests and routes
 * responses back to the matching requester.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_noc_arb #(
	parameter LA_W = 27,
	parameter LINE_BYTES = 32,
	parameter LINE_BITS = LINE_BYTES * 8,
	parameter TAG_W = 8
) (
	input  wire clk,
	input  wire rst_n,

	/* Requester 0 (e.g., FPC) */
	input  wire r0_req_valid,
	output wire r0_req_ready,
	input  wire r0_req_write,
	input  wire [LA_W-1:0] r0_req_line,
	input  wire [LINE_BYTES-1:0] r0_req_be,
	input  wire [LINE_BITS-1:0] r0_req_wdata,
	input  wire [TAG_W-1:0] r0_req_tag,
	output reg  r0_rsp_valid,
	output reg  r0_rsp_write,
	output reg  [TAG_W-1:0] r0_rsp_tag,
	output reg  [LINE_BITS-1:0] r0_rsp_rdata,
	output reg  r0_rsp_error,

	/* Requester 1 (e.g., STG) */
	input  wire r1_req_valid,
	output wire r1_req_ready,
	input  wire r1_req_write,
	input  wire [LA_W-1:0] r1_req_line,
	input  wire [LINE_BYTES-1:0] r1_req_be,
	input  wire [LINE_BITS-1:0] r1_req_wdata,
	input  wire [TAG_W-1:0] r1_req_tag,
	output reg  r1_rsp_valid,
	output reg  r1_rsp_write,
	output reg  [TAG_W-1:0] r1_rsp_tag,
	output reg  [LINE_BITS-1:0] r1_rsp_rdata,
	output reg  r1_rsp_error,

	/* Combined port to Top Level Fabric */
	output wire m_req_valid,
	input  wire m_req_ready,
	output wire m_req_write,
	output wire [LA_W-1:0] m_req_line,
	output wire [LINE_BYTES-1:0] m_req_be,
	output wire [LINE_BITS-1:0] m_req_wdata,
	output wire [TAG_W-1:0] m_req_tag,
	input  wire m_rsp_valid,
	input  wire m_rsp_write,
	input  wire [TAG_W-1:0] m_rsp_tag,
	input  wire [LINE_BITS-1:0] m_rsp_rdata,
	input  wire m_rsp_error
);
	reg rr_r;
	wire pick1 = r1_req_valid && (!r0_req_valid || rr_r);

	assign m_req_valid = r0_req_valid || r1_req_valid;
	assign m_req_write = pick1 ? r1_req_write : r0_req_write;
	assign m_req_line  = pick1 ? r1_req_line  : r0_req_line;
	assign m_req_be    = pick1 ? r1_req_be    : r0_req_be;
	assign m_req_wdata = pick1 ? r1_req_wdata : r0_req_wdata;
	assign m_req_tag   = pick1 ? {1'b1, r1_req_tag[TAG_W-2:0]} : {1'b0, r0_req_tag[TAG_W-2:0]};

	assign r0_req_ready = m_req_ready && !pick1;
	assign r1_req_ready = m_req_ready &&  pick1;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rr_r         <= 1'b0;
			r0_rsp_valid <= 1'b0;
			r0_rsp_write <= 1'b0;
			r0_rsp_tag   <= {TAG_W{1'b0}};
			r0_rsp_rdata <= {LINE_BITS{1'b0}};
			r0_rsp_error <= 1'b0;
			r1_rsp_valid <= 1'b0;
			r1_rsp_write <= 1'b0;
			r1_rsp_tag   <= {TAG_W{1'b0}};
			r1_rsp_rdata <= {LINE_BITS{1'b0}};
			r1_rsp_error <= 1'b0;
		end else begin
			if (m_req_valid && m_req_ready)
				rr_r <= !pick1;

			r0_rsp_valid <= m_rsp_valid && !m_rsp_tag[TAG_W-1];
			r0_rsp_write <= m_rsp_write;
			r0_rsp_tag   <= {1'b0, m_rsp_tag[TAG_W-2:0]};
			r0_rsp_rdata <= m_rsp_rdata;
			r0_rsp_error <= m_rsp_error;

			r1_rsp_valid <= m_rsp_valid &&  m_rsp_tag[TAG_W-1];
			r1_rsp_write <= m_rsp_write;
			r1_rsp_tag   <= {1'b0, m_rsp_tag[TAG_W-2:0]};
			r1_rsp_rdata <= m_rsp_rdata;
			r1_rsp_error <= m_rsp_error;
		end
	end

	wire unused_ok = &{1'b0, r0_req_tag[TAG_W-1], r1_req_tag[TAG_W-1]};
endmodule

`default_nettype wire
