/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_atreq: Puts the SU's atomic operations on the memory port of its
 * data cache.  An atomic goes out as one write with tag bit 7 set: byte
 * enables of the word, operand a in wdata[31:0], b in [63:32], the
 * operation in [67:64], the word's place in the line in [71:68]; the rest of
 * wdata is the data cache's and means nothing.  Its one response carries the
 * old value in rdata[31:0].  The data cache's own requests (tag bit 7 clear)
 * go first.
 *
 * One atomic is outstanding at most: at_ready is 0 until its response.  A
 * request shown to the memory is shown until it is taken, also when the
 * data cache asks meanwhile.  An atomic running when sess_abort is seen
 * still goes out; its response is dropped.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_atreq #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 64,
	parameter LINE_SHIFT = 6
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	output wire busy,	/* an atomic waits or runs */
	/* The data cache */
	input wire d_req_valid,
	output wire d_req_ready,
	input wire d_req_write,
	input wire [ADDR_W-LINE_SHIFT-1:0] d_req_line,
	input wire [LINE_BYTES-1:0] d_req_be,
	input wire [LINE_BYTES*8-1:0] d_req_wdata,
	input wire [7:0] d_req_tag,
	output wire d_rsp_valid,
	/* The SU's atomics */
	input wire at_valid,
	output wire at_ready,
	input wire [3:0] at_op,
	input wire [ADDR_W-3:0] at_addr,
	input wire [31:0] at_a,
	input wire [31:0] at_b,
	input wire [1:0] at_stage,
	output wire at_rsp_valid,
	output wire [31:0] at_old,
	output wire at_error,
	/* The memory port */
	output wire m_req_valid,
	input wire m_req_ready,
	output wire m_req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] m_req_line,
	output wire [LINE_BYTES-1:0] m_req_be,
	output wire [LINE_BYTES*8-1:0] m_req_wdata,
	output wire [7:0] m_req_tag,
	output wire m_req_atom,
	input wire m_rsp_valid,
	input wire [7:0] m_rsp_tag,
	input wire [31:0] m_rsp_old,	/* rdata[31:0] */
	input wire m_rsp_error
);
	localparam WPL = LINE_BYTES / 4;
	localparam WW = LINE_SHIFT - 2;

	reg have;	/* taken from the LSU, not yet sent */
	reg wait_rsp;	/* sent, waiting for the response */
	reg drop;	/* aborted: its response is not passed on */
	reg at_hold;	/* shown to the memory and not taken */
	reg [3:0] op;
	reg [ADDR_W-3:0] addr;
	reg [31:0] a, b;
	reg [1:0] stage;
	reg [LINE_BYTES-1:0] be;

	wire take = at_valid && at_ready;
	wire sel_at = have && (!d_req_valid || at_hold);
	wire sent = sel_at && m_req_ready;
	wire rsp_at = m_rsp_valid && m_rsp_tag[7];

	assign at_ready = !have && !wait_rsp;
	assign busy = have || wait_rsp;

	/* The byte enables of the taken word. */
	reg [LINE_BYTES-1:0] be_dec;
	integer i;
	always @(*) begin
		for (i = 0; i < WPL; i = i + 1)
			be_dec[i*4 +: 4] = (at_addr[WW-1:0] == i) ? 4'hF : 4'h0;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			have <= 1'b0;
			wait_rsp <= 1'b0;
			drop <= 1'b0;
			at_hold <= 1'b0;
		end else begin
			if (take)
				have <= 1'b1;
			else if (sent)
				have <= 1'b0;
			if (sent)
				wait_rsp <= 1'b1;
			else if (rsp_at)
				wait_rsp <= 1'b0;
			if (rsp_at)
				drop <= 1'b0;
			else if (sess_abort && (have || wait_rsp))
				drop <= 1'b1;
			at_hold <= sel_at && !m_req_ready;
		end
	end

	always @(posedge clk) begin
		if (take) begin
			op <= at_op;
			addr <= at_addr;
			a <= at_a;
			b <= at_b;
			stage <= at_stage;
			be <= be_dec;
		end
	end

	wire [3:0] widx = addr[WW-1:0];

	assign m_req_valid = sel_at || d_req_valid;
	assign d_req_ready = m_req_ready && !sel_at;
	assign m_req_write = sel_at || d_req_write;
	assign m_req_line = sel_at ? addr[ADDR_W-3:WW] : d_req_line;
	assign m_req_be = sel_at ? be : d_req_be;
	assign m_req_tag = sel_at ? {1'b1, 5'd0, stage} : d_req_tag;
	assign m_req_atom = sel_at;
	assign m_req_wdata[71:0] = sel_at ? {widx, op, b, a} : d_req_wdata[71:0];
	assign m_req_wdata[LINE_BYTES*8-1:72] = d_req_wdata[LINE_BYTES*8-1:72];

	assign d_rsp_valid = m_rsp_valid && !m_rsp_tag[7];
	assign at_rsp_valid = rsp_at && !drop && !sess_abort;
	assign at_old = m_rsp_old;
	assign at_error = m_rsp_error;

`ifndef SYNTHESIS
	always @(posedge clk) begin
		if (rst_n && d_req_valid && d_req_ready && d_req_tag[7]) begin
			$display("FATAL atg_su_atreq: a data cache request with tag bit 7");
			$fatal(1);
		end
	end
`endif
endmodule

`default_nettype wire
