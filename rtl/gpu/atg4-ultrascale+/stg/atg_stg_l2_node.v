/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_stg_l2_node: STG Fabric Node at the L2 end of the STG chain (spec/atg4.md §8.10).
 *
 * Connects Lane 5 (L2 requests), Lane 6 (L2 responses), Lane 7 (control),
 * and Lane 8 (status) to the shared atg_stg_l2 cache.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_stg_l2_node #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 64,
	parameter LINE_SHIFT = 6,
	parameter TAG_W = 12
) (
	input wire clk,
	input wire rst_n,

	/* Lane 5 in (from last STC node) */
	input wire l5_valid,
	output wire l5_ready,
	input wire l5_write,
	input wire l5_insn,
	input wire l5_atom,
	input wire [ADDR_W-LINE_SHIFT-1:0] l5_line,
	input wire [LINE_BYTES-1:0] l5_be,
	input wire [LINE_BYTES*8-1:0] l5_wdata,
	input wire [TAG_W-1:0] l5_tag,

	/* Lane 6 out (to last STC node, no ready) */
	output reg l6_valid,
	output reg l6_write,
	output reg [TAG_W-1:0] l6_tag,
	output reg [LINE_BYTES*8-1:0] l6_rdata,
	output reg l6_error,

	/* Lane 7 in (control from last STC node) */
	input wire l7_sess_abort,
	input wire [3:0] l7_inv,
	input wire l7_scrub,
	input wire l7_inval_l2,

	/* Lane 8 out (status to last STC node) */
	output reg l8_busy,
	output reg l8_abort_empty,

	/* To/from atg_stg_l2 */
	output wire l2_s_req_valid,
	input wire l2_s_req_ready,
	output wire l2_s_req_write,
	output wire l2_s_req_insn,
	output wire l2_s_req_atom,
	output wire [ADDR_W-LINE_SHIFT-1:0] l2_s_req_line,
	output wire [LINE_BYTES-1:0] l2_s_req_be,
	output wire [LINE_BYTES*8-1:0] l2_s_req_wdata,
	output wire [TAG_W-1:0] l2_s_req_tag,

	input wire l2_s_rsp_valid,
	input wire l2_s_rsp_write,
	input wire [TAG_W-1:0] l2_s_rsp_tag,
	input wire [LINE_BYTES*8-1:0] l2_s_rsp_rdata,
	input wire l2_s_rsp_error,

	output wire l2_inval_all,
	input wire l2_idle
);
	localparam LINE_BITS = LINE_BYTES * 8;

	assign l2_s_req_valid = l5_valid;
	assign l5_ready       = l2_s_req_ready;
	assign l2_s_req_write = l5_write;
	assign l2_s_req_insn  = l5_insn;
	assign l2_s_req_atom  = l5_atom;
	assign l2_s_req_line  = l5_line;
	assign l2_s_req_be    = l5_be;
	assign l2_s_req_wdata = l5_wdata;
	assign l2_s_req_tag   = l5_tag;

	/* L2 invalidation on INVAL_L2, scrub, or session abort (per spec §8.2) */
	assign l2_inval_all = l7_inval_l2 || l7_scrub || l7_sess_abort;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			l6_valid       <= 1'b0;
			l6_write       <= 1'b0;
			l6_tag         <= {TAG_W{1'b0}};
			l6_rdata       <= {LINE_BITS{1'b0}};
			l6_error       <= 1'b0;
			l8_busy        <= 1'b0;
			l8_abort_empty <= 1'b1;
		end else begin
			l6_valid       <= l2_s_rsp_valid;
			l6_write       <= l2_s_rsp_write;
			l6_tag         <= l2_s_rsp_tag;
			l6_rdata       <= l2_s_rsp_rdata;
			l6_error       <= l2_s_rsp_error;
			l8_busy        <= !l2_idle || l2_s_rsp_valid;
			l8_abort_empty <= l2_idle && !l6_valid;
		end
	end

	wire unused_ok = &{1'b0, l7_inv};
endmodule

`default_nettype wire
