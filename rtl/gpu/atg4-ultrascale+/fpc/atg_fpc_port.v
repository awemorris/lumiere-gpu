/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_fpc_port: The one memory port of the FPC: gives the port to the VF
 * (v_*) and the ROP (r_*) in turn, one request at a time, and hands each
 * response back.  Bit 6 of the tag, which both leave 0, is 1 on the ROP's
 * requests outside.  The VF never writes: be and wdata are the ROP's.
 * An accepted request always goes out, also during an abort.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_fpc_port #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 64,
	parameter LINE_SHIFT = 6,
	parameter SW = 16	/* width of the side signals */
) (
	input wire clk,
	input wire rst_n,
	output wire busy,	/* a request waits in here */
	input wire v_req_valid,
	output wire v_req_ready,
	input wire [ADDR_W-LINE_SHIFT-1:0] v_req_line,
	input wire [7:0] v_req_tag,
	input wire [SW-1:0] v_req_side,
	output wire v_rsp_valid,
	input wire r_req_valid,
	output wire r_req_ready,
	input wire r_req_write,
	input wire [ADDR_W-LINE_SHIFT-1:0] r_req_line,
	input wire [LINE_BYTES-1:0] r_req_be,
	input wire [LINE_BYTES*8-1:0] r_req_wdata,
	input wire [7:0] r_req_tag,
	input wire [SW-1:0] r_req_side,
	output wire r_rsp_valid,
	output wire [7:0] rsp_tag,	/* to both, bit 6 cleared */
	output wire m_req_valid,
	input wire m_req_ready,
	output wire m_req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] m_req_line,
	output wire [LINE_BYTES-1:0] m_req_be,
	output wire [LINE_BYTES*8-1:0] m_req_wdata,
	output wire [7:0] m_req_tag,
	output wire [SW-1:0] m_req_side,
	input wire m_rsp_valid,
	input wire [7:0] m_rsp_tag
);
	localparam LA = ADDR_W - LINE_SHIFT;
	localparam W = 1 + LA + LINE_BYTES + LINE_BYTES*8 + 8 + SW;

	/* The one taken last, so that the other one goes next when both ask. */
	reg last_r;
	wire pick_r = r_req_valid && (!v_req_valid || !last_r);
	wire in_valid = v_req_valid || r_req_valid;
	wire in_ready;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			last_r <= 1'b0;
		else if (in_valid && in_ready)
			last_r <= pick_r;
	end

	assign v_req_ready = in_ready && !pick_r;
	assign r_req_ready = in_ready && pick_r;

	wire in_write = pick_r && r_req_write;
	wire [LA-1:0] in_line = pick_r ? r_req_line : v_req_line;
	wire [7:0] tag_sel = pick_r ? r_req_tag : v_req_tag;
	wire [7:0] in_tag = {tag_sel[7], pick_r, tag_sel[5:0]};
	wire [SW-1:0] in_side = pick_r ? r_req_side : v_req_side;

	atg_ex_rt_skid #(.WIDTH(W), .SL_S(7)) u_out (
		.clk(clk), .rst_n(rst_n), .flush(1'b0),
		.in_valid(in_valid), .in_ready(in_ready),
		.in_data({in_write, in_line, r_req_be, r_req_wdata, in_tag, in_side}),
		.out_valid(m_req_valid), .out_ready(m_req_ready),
		.out_data({m_req_write, m_req_line, m_req_be, m_req_wdata, m_req_tag, m_req_side})
	);

	assign v_rsp_valid = m_rsp_valid && !m_rsp_tag[6];
	assign r_rsp_valid = m_rsp_valid && m_rsp_tag[6];
	assign rsp_tag = {m_rsp_tag[7], 1'b0, m_rsp_tag[5:0]};
	assign busy = m_req_valid;

`ifndef SYNTHESIS
	always @(posedge clk) begin
		if (rst_n && ((v_req_valid && v_req_ready && v_req_tag[6]) ||
		    (r_req_valid && r_req_ready && r_req_tag[6]))) begin
			$display("ERROR [atg_fpc_port]: tag bit 6 set on a request");
			$fatal(1);
		end
	end
`endif
endmodule

`default_nettype wire
