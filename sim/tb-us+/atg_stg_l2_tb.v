/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_stg_l2_tb;
	reg clk = 1'b0;
	always #5 clk = ~clk;

	localparam ADDR_W = 32;
	localparam LINE_BYTES = 32;
	localparam LINE_SHIFT = 5;
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LINE_BITS = LINE_BYTES * 8;

	reg rst_n;
	reg s_req_valid, s_req_write, s_req_insn;
	wire s_req_ready;
	reg [LA_W-1:0] s_req_line;
	reg [LINE_BYTES-1:0] s_req_be;
	reg [LINE_BITS-1:0] s_req_wdata;
	reg [7:0] s_req_tag;

	wire s_rsp_valid, s_rsp_write, s_rsp_error;
	wire [7:0] s_rsp_tag;
	wire [LINE_BITS-1:0] s_rsp_rdata;

	wire m_req_valid, m_req_write;
	reg m_req_ready;
	wire [LA_W-1:0] m_req_line;
	wire [LINE_BYTES-1:0] m_req_be;
	wire [LINE_BITS-1:0] m_req_wdata;
	wire [7:0] m_req_tag;

	reg m_rsp_valid, m_rsp_write, m_rsp_error, m_rsp_nocache;
	reg [7:0] m_rsp_tag;
	reg [LINE_BITS-1:0] m_rsp_rdata;

	reg mc_inv_valid;
	reg [LA_W-1:0] mc_inv_line;
	reg inval_all;
	wire l2_idle;

	atg_stg_l2 #(
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.SETS(16), .WAYS(4), .MAX_FILLS(8), .MAX_STORES(8), .TAG_W(8)
	) dut (
		.clk(clk), .rst_n(rst_n),
		.s_req_valid(s_req_valid), .s_req_ready(s_req_ready),
		.s_req_write(s_req_write), .s_req_insn(s_req_insn),
		.s_req_line(s_req_line), .s_req_be(s_req_be),
		.s_req_wdata(s_req_wdata), .s_req_tag(s_req_tag),
		.s_rsp_valid(s_rsp_valid), .s_rsp_write(s_rsp_write),
		.s_rsp_tag(s_rsp_tag), .s_rsp_rdata(s_rsp_rdata), .s_rsp_error(s_rsp_error),
		.m_req_valid(m_req_valid), .m_req_ready(m_req_ready),
		.m_req_write(m_req_write), .m_req_line(m_req_line),
		.m_req_be(m_req_be), .m_req_wdata(m_req_wdata), .m_req_tag(m_req_tag),
		.m_rsp_valid(m_rsp_valid), .m_rsp_write(m_rsp_write),
		.m_rsp_tag(m_rsp_tag), .m_rsp_rdata(m_rsp_rdata),
		.m_rsp_error(m_rsp_error), .m_rsp_nocache(m_rsp_nocache),
		.mc_inv_valid(mc_inv_valid), .mc_inv_line(mc_inv_line),
		.inval_all(inval_all), .l2_idle(l2_idle)
	);

	integer errors = 0;

	task check;
		input cond;
		input [8*64-1:0] msg;
		begin
			if (!cond) begin
				$display("FAIL: %0s (time=%0t)", msg, $time);
				errors = errors + 1;
			end
		end
	endtask

	task tick;
		begin
			@(posedge clk);
			#1;
		end
	endtask

	reg [7:0] saved_mtag;

	initial begin
		rst_n = 1'b0;
		s_req_valid = 1'b0;
		s_req_write = 1'b0;
		s_req_insn = 1'b0;
		s_req_line = {LA_W{1'b0}};
		s_req_be = {LINE_BYTES{1'b0}};
		s_req_wdata = {LINE_BITS{1'b0}};
		s_req_tag = 8'd0;
		m_req_ready = 1'b1;
		m_rsp_valid = 1'b0;
		m_rsp_write = 1'b0;
		m_rsp_tag = 8'd0;
		m_rsp_rdata = {LINE_BITS{1'b0}};
		m_rsp_error = 1'b0;
		m_rsp_nocache = 1'b0;
		mc_inv_valid = 1'b0;
		mc_inv_line = {LA_W{1'b0}};
		inval_all = 1'b0;

		tick;
		tick;
		rst_n = 1'b1;
		tick;
		check(l2_idle === 1'b1, "initial l2_idle");

		/* 1. Data read miss -> MC fill -> Data read hit */
		s_req_valid = 1'b1;
		s_req_write = 1'b0;
		s_req_insn = 1'b0;
		s_req_line = 27'h000100;
		s_req_tag = 8'h11;
		tick;
		s_req_valid = 1'b0;
		check(m_req_valid === 1'b1 && m_req_line == 27'h000100, "data miss forwarded to MC");
		saved_mtag = m_req_tag;
		tick;
		m_rsp_valid = 1'b1;
		m_rsp_write = 1'b0;
		m_rsp_tag = saved_mtag;
		m_rsp_rdata = {8{32'hCAFE0001}};
		m_rsp_error = 1'b0;
		m_rsp_nocache = 1'b0;
		tick;
		m_rsp_valid = 1'b0;
		check(s_rsp_valid === 1'b1 && s_rsp_tag == 8'h11 && s_rsp_rdata[31:0] == 32'hCAFE0001,
			"data miss response returned");
		tick;
		check(l2_idle === 1'b1, "l2_idle after fill");

		/* Data read hit (no MC request) */
		s_req_valid = 1'b1;
		s_req_write = 1'b0;
		s_req_insn = 1'b0;
		s_req_line = 27'h000100;
		s_req_tag = 8'h12;
		tick;
		s_req_valid = 1'b0;
		check(s_rsp_valid === 1'b1 && s_rsp_tag == 8'h12 && m_req_valid === 1'b0,
			"data read hits in 1 cycle");

		/* 2. Insn fetch to same line (missing mark_insn) -> misses to MC -> sets mark_insn */
		s_req_valid = 1'b1;
		s_req_write = 1'b0;
		s_req_insn = 1'b1;
		s_req_line = 27'h000100;
		s_req_tag = 8'h21;
		tick;
		s_req_valid = 1'b0;
		check(m_req_valid === 1'b1 && m_req_line == 27'h000100,
			"insn fetch without insn mark misses to MC");
		saved_mtag = m_req_tag;
		tick;
		m_rsp_valid = 1'b1;
		m_rsp_write = 1'b0;
		m_rsp_tag = saved_mtag;
		m_rsp_rdata = {8{32'hCAFE0001}};
		tick;
		m_rsp_valid = 1'b0;
		check(s_rsp_valid === 1'b1 && s_rsp_tag == 8'h21, "insn fill response returned");
		tick;

		/* Both insn and data hit now */
		s_req_valid = 1'b1;
		s_req_insn = 1'b1;
		s_req_tag = 8'h22;
		tick;
		s_req_valid = 1'b0;
		check(s_rsp_valid === 1'b1 && s_rsp_tag == 8'h22 && m_req_valid === 1'b0,
			"insn fetch hits after mark_insn set");

		/* 3. Store write-through drops line and forwards to MC */
		s_req_valid = 1'b1;
		s_req_write = 1'b1;
		s_req_insn = 1'b0;
		s_req_line = 27'h000100;
		s_req_be = {LINE_BYTES{1'b1}};
		s_req_wdata = {8{32'hDEAD0002}};
		s_req_tag = 8'h31;
		tick;
		s_req_valid = 1'b0;
		check(m_req_valid === 1'b1 && m_req_write === 1'b1, "store forwarded to MC");
		saved_mtag = m_req_tag;
		tick;
		m_rsp_valid = 1'b1;
		m_rsp_write = 1'b1;
		m_rsp_tag = saved_mtag;
		tick;
		m_rsp_valid = 1'b0;
		m_rsp_write = 1'b0;
		check(s_rsp_valid === 1'b1 && s_rsp_write === 1'b1 && s_rsp_tag == 8'h31,
			"store response returned");
		tick;

		/* Read after store must miss */
		s_req_valid = 1'b1;
		s_req_write = 1'b0;
		s_req_insn = 1'b0;
		s_req_line = 27'h000100;
		s_req_tag = 8'h32;
		tick;
		s_req_valid = 1'b0;
		check(m_req_valid === 1'b1, "read after store misses (line was dropped)");
		saved_mtag = m_req_tag;
		tick;

		/* 4. MC write-invalidate spoils in-flight fill */
		mc_inv_valid = 1'b1;
		mc_inv_line = 27'h000100;
		tick;
		mc_inv_valid = 1'b0;
		m_rsp_valid = 1'b1;
		m_rsp_write = 1'b0;
		m_rsp_tag = saved_mtag;
		m_rsp_rdata = {8{32'hBAD00000}};
		tick;
		m_rsp_valid = 1'b0;
		check(s_rsp_valid === 1'b1 && s_rsp_tag == 8'h32, "spoiled fill still answers original read");
		tick;

		/* Next read must miss because spoiled fill was not kept */
		s_req_valid = 1'b1;
		s_req_line = 27'h000100;
		s_req_tag = 8'h41;
		tick;
		s_req_valid = 1'b0;
		check(m_req_valid === 1'b1, "spoiled fill was not kept in L2");
		saved_mtag = m_req_tag;
		tick;

		/* 5. COHERENT (m_rsp_nocache) is not kept in L2 */
		m_rsp_valid = 1'b1;
		m_rsp_tag = saved_mtag;
		m_rsp_nocache = 1'b1;
		m_rsp_rdata = {8{32'hC0110000}};
		tick;
		m_rsp_valid = 1'b0;
		m_rsp_nocache = 1'b0;
		check(s_rsp_valid === 1'b1 && s_rsp_tag == 8'h41, "coherent response returned");
		tick;
		s_req_valid = 1'b1;
		s_req_tag = 8'h42;
		tick;
		s_req_valid = 1'b0;
		check(m_req_valid === 1'b1, "coherent line not kept in L2");
		saved_mtag = m_req_tag;
		tick;
		m_rsp_valid = 1'b1;
		m_rsp_tag = saved_mtag;
		m_rsp_rdata = {8{32'h11223344}};
		tick;
		m_rsp_valid = 1'b0;
		tick;

		/* 6. inval_all clears L2 in 1 cycle */
		inval_all = 1'b1;
		tick;
		inval_all = 1'b0;
		s_req_valid = 1'b1;
		s_req_tag = 8'h51;
		tick;
		s_req_valid = 1'b0;
		check(m_req_valid === 1'b1, "inval_all cleared line in 1 cycle");
		saved_mtag = m_req_tag;
		tick;
		m_rsp_valid = 1'b1;
		m_rsp_tag = saved_mtag;
		tick;
		m_rsp_valid = 1'b0;
		tick;

		if (errors == 0)
			$display("PASS atg_stg_l2");
		else
			$display("FAIL atg_stg_l2 (%0d errors)", errors);
		$finish;
	end
endmodule

`default_nettype wire
