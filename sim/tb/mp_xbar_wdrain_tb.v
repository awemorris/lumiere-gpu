/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 * sim-sources: rtl/soc/mp1/axi/mp_soc_xbar.v
 */

`timescale 1ns / 1ps

module mp_xbar_wdrain_tb;
	reg clk = 0;
	always #5 clk = ~clk;
	reg rst_n = 0;

	/* S0 (GPU 512b) */
	reg          s0_awid = 0, s0_awvalid = 0, s0_wlast = 0, s0_wvalid = 0;
	reg  [35:0]  s0_awaddr = 0;
	reg  [7:0]   s0_awlen = 0;
	wire         s0_awready, s0_wready, s0_bid, s0_bvalid;
	wire [1:0]   s0_bresp;

	/* S1 (CPU 128b) */
	reg  [7:0]   s1_awid = 0, s1_awlen = 0;
	reg  [35:0]  s1_awaddr = 0;
	reg          s1_awvalid = 0, s1_wlast = 0, s1_wvalid = 0;
	wire         s1_awready, s1_wready, s1_bvalid;
	wire [7:0]   s1_bid;
	wire [1:0]   s1_bresp;

	/* S2 (ETH 64b) */
	reg  [3:0]   s2_awid = 0;
	reg  [7:0]   s2_awlen = 0;
	reg  [35:0]  s2_awaddr = 0;
	reg          s2_awvalid = 0, s2_wlast = 0, s2_wvalid = 0;
	wire         s2_awready, s2_wready, s2_bvalid;
	wire [3:0]   s2_bid;
	wire [1:0]   s2_bresp;

	/* DDR4 Master */
	wire [3:0]   m_awid;
	wire [29:0]  m_awaddr;
	wire [7:0]   m_awlen;
	wire         m_awvalid, m_wlast, m_wvalid, m_bready;
	wire [255:0] m_wdata;
	wire [31:0]  m_wstrb;
	reg          m_bvalid = 0;
	reg  [3:0]   m_bid = 0;

	/* verilator lint_off PINMISSING */
	mp_mem_xbar_256 #(.A_W(36), .W_BEAT_TIMEOUT(16'd12), .HAS_SLAVE_RST_IN(1)) dut (
		.clk(clk), .rst_n(rst_n),
		.s0_in_rst_i(1'b0), .s2_in_rst_i(1'b0), .s3_in_rst_i(1'b0),
		.s0_awid(s0_awid), .s0_awaddr(s0_awaddr), .s0_awlen(s0_awlen), .s0_awsize(3'd6),
		.s0_awburst(2'b01), .s0_awcache(4'd0), .s0_awprot(3'd0), .s0_awvalid(s0_awvalid), .s0_awready(s0_awready),
		.s0_wdata(512'hCAFE_BABE), .s0_wstrb(64'hFFFF_FFFF_FFFF_FFFF), .s0_wlast(s0_wlast),
		.s0_wvalid(s0_wvalid), .s0_wready(s0_wready), .s0_bid(s0_bid), .s0_bresp(s0_bresp),
		.s0_bvalid(s0_bvalid), .s0_bready(1'b1),
		.s0_arid(1'b0), .s0_araddr(36'd0), .s0_arlen(8'd0), .s0_arsize(3'd6),
		.s0_arburst(2'b01), .s0_arcache(4'd0), .s0_arprot(3'd0), .s0_arvalid(1'b0), .s0_rready(1'b1),

		.s1_awid(s1_awid), .s1_awaddr(s1_awaddr), .s1_awlen(s1_awlen), .s1_awsize(3'd4),
		.s1_awburst(2'b01), .s1_awcache(4'd0), .s1_awprot(3'd0), .s1_awvalid(s1_awvalid), .s1_awready(s1_awready),
		.s1_wdata(128'h1122_3344_5566_7788), .s1_wstrb(16'hFFFF), .s1_wlast(s1_wlast),
		.s1_wvalid(s1_wvalid), .s1_wready(s1_wready), .s1_bid(s1_bid), .s1_bresp(s1_bresp),
		.s1_bvalid(s1_bvalid), .s1_bready(1'b1),
		.s1_arid(8'd0), .s1_araddr(36'd0), .s1_arlen(8'd0), .s1_arsize(3'd4),
		.s1_arburst(2'b01), .s1_arcache(4'd0), .s1_arprot(3'd0), .s1_arvalid(1'b0), .s1_rready(1'b1),

		.s2_awid(s2_awid), .s2_awaddr(s2_awaddr), .s2_awlen(s2_awlen), .s2_awsize(3'd3),
		.s2_awburst(2'b01), .s2_awcache(4'd0), .s2_awprot(3'd0), .s2_awvalid(s2_awvalid), .s2_awready(s2_awready),
		.s2_wdata(64'hDEAD_C0DE), .s2_wstrb(8'hFF), .s2_wlast(s2_wlast),
		.s2_wvalid(s2_wvalid), .s2_wready(s2_wready), .s2_bid(s2_bid), .s2_bresp(s2_bresp),
		.s2_bvalid(s2_bvalid), .s2_bready(1'b1),
		.s2_arid(4'd0), .s2_araddr(36'd0), .s2_arlen(8'd0), .s2_arsize(3'd3),
		.s2_arburst(2'b01), .s2_arcache(4'd0), .s2_arprot(3'd0), .s2_arvalid(1'b0), .s2_rready(1'b1),

		.s3_awid(4'd0), .s3_awaddr(36'd0), .s3_awlen(8'd0), .s3_awsize(3'd4),
		.s3_awburst(2'b01), .s3_awcache(4'd0), .s3_awprot(3'd0), .s3_awvalid(1'b0),
		.s3_wdata(128'd0), .s3_wstrb(16'd0), .s3_wlast(1'b0), .s3_wvalid(1'b0), .s3_bready(1'b1),
		.s3_arid(4'd0), .s3_araddr(36'd0), .s3_arlen(8'd0), .s3_arsize(3'd4),
		.s3_arburst(2'b01), .s3_arcache(4'd0), .s3_arprot(3'd0), .s3_arvalid(1'b0), .s3_rready(1'b1),

		.m_awid(m_awid), .m_awaddr(m_awaddr), .m_awlen(m_awlen),
		.m_awvalid(m_awvalid), .m_awready(1'b1),
		.m_wdata(m_wdata), .m_wstrb(m_wstrb), .m_wlast(m_wlast),
		.m_wvalid(m_wvalid), .m_wready(1'b1),
		.m_bid(m_bid), .m_bresp(2'b00), .m_bvalid(m_bvalid), .m_bready(m_bready),
		.m_arready(1'b1), .m_rid(4'd0), .m_rdata(256'd0), .m_rresp(2'b00), .m_rlast(1'b0), .m_rvalid(1'b0)
	);
	/* verilator lint_on PINMISSING */

	/* Simple DDR4 slave: accepts AW/W, returns B on WLAST */
	integer ddr_aw_cnt = 0;
	reg [3:0] ddr_id_q = 0;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			m_bvalid   <= 0;
			ddr_aw_cnt <= 0;
			ddr_id_q   <= 0;
		end else begin
			if (m_awvalid) begin
				ddr_aw_cnt <= ddr_aw_cnt + 1;
				ddr_id_q   <= m_awid;
			end
			if (m_bvalid && m_bready)
				m_bvalid <= 0;
			if (m_wvalid && m_wlast) begin
				m_bid    <= ddr_id_q;
				m_bvalid <= 1;
			end
		end
	end

	/* Capture B responses on each port */
	integer s0_b_cnt = 0, s1_b_cnt = 0, s2_b_cnt = 0;
	reg       s0_last_bid = 0;
	reg [1:0] s0_last_bresp = 0;
	reg [7:0] s1_last_bid = 0;
	reg [1:0] s1_last_bresp = 0;
	reg [3:0] s2_last_bid = 0;
	reg [1:0] s2_last_bresp = 0;

	always @(posedge clk) begin
		if (rst_n) begin
			if (s0_bvalid) begin s0_b_cnt <= s0_b_cnt + 1; s0_last_bid <= s0_bid; s0_last_bresp <= s0_bresp; end
			if (s1_bvalid) begin s1_b_cnt <= s1_b_cnt + 1; s1_last_bid <= s1_bid; s1_last_bresp <= s1_bresp; end
			if (s2_bvalid) begin s2_b_cnt <= s2_b_cnt + 1; s2_last_bid <= s2_bid; s2_last_bresp <= s2_bresp; end
		end
	end

	integer errs = 0;
	integer wd, b;

	initial begin
		rst_n = 0;
		repeat (4) @(posedge clk);
		rst_n = 1;
		repeat (2) @(posedge clk);

		/* === Case 1: S1 DDR4 write timeout (MW_NARROW) === */
		@(negedge clk);
		s1_awid    = 8'hA1;
		s1_awaddr  = 36'h0_8000_0000;
		s1_awlen   = 8'd3; /* 4 beats */
		s1_awvalid = 1;
		@(posedge clk);
		while (!s1_awready) @(posedge clk);
		@(negedge clk);
		s1_awvalid = 0;
		/* Send beat 0 only */
		s1_wvalid = 1;
		s1_wlast  = 0;
		@(posedge clk);
		while (!s1_wready) @(posedge clk);
		@(negedge clk);
		s1_wvalid = 0;

		/* Stall S1 past W_BEAT_TIMEOUT (12 cycles) */
		repeat (25) @(posedge clk);

		/* Verify S1 AW is gated while draining, and S2 can still complete a normal DDR write */
		@(negedge clk);
		s1_awvalid = 1;
		s2_awid    = 4'h2;
		s2_awaddr  = 36'h0_8000_0100;
		s2_awlen   = 8'd0;
		s2_awvalid = 1;
		@(posedge clk);
		if (s1_awready) begin
			$display("FAIL Case1: s1_awready asserted while S1 W drain pending");
			errs = errs + 1;
		end
		wd = 0;
		while (!s2_awready && wd < 30) begin @(posedge clk); wd = wd + 1; end
		@(negedge clk);
		s1_awvalid = 0;
		s2_awvalid = 0;
		s2_wvalid  = 1;
		s2_wlast   = 1;
		wd = 0;
		@(posedge clk);
		while (!s2_wready && wd < 30) begin @(posedge clk); wd = wd + 1; end
		@(negedge clk);
		s2_wvalid = 0;
		s2_wlast  = 0;
		wd = 0;
		while (s2_b_cnt < 1 && wd < 40) begin @(posedge clk); wd = wd + 1; end
		if (s2_b_cnt != 1 || s2_last_bresp !== 2'b00 || s2_last_bid !== 4'h2) begin
			$display("FAIL Case1: S2 blocked during S1 drain (s2_b_cnt=%0d resp=%b)", s2_b_cnt, s2_last_bresp);
			errs = errs + 1;
		end

		/* Now S1 resumes and sends remaining 3 beats (1, 2, 3) */
		for (b = 1; b <= 3; b = b + 1) begin
			@(negedge clk);
			s1_wvalid = 1;
			s1_wlast  = (b == 3);
			wd = 0;
			@(posedge clk);
			while (!s1_wready && wd < 30) begin @(posedge clk); wd = wd + 1; end
			if (!s1_wready) begin
				$display("FAIL Case1: S1 remaining beat %0d not drained (s1_wready=0)", b);
				errs = errs + 1;
			end
		end
		@(negedge clk);
		s1_wvalid = 0;
		s1_wlast  = 0;

		/* Verify S1 receives synthetic SLVERR B response with ID 8'hA1 */
		wd = 0;
		while (s1_b_cnt < 1 && wd < 30) begin @(posedge clk); wd = wd + 1; end
		if (s1_b_cnt != 1 || s1_last_bresp !== 2'b10 || s1_last_bid !== 8'hA1) begin
			$display("FAIL Case1: S1 missing/wrong synthetic B (cnt=%0d resp=%b id=%h)",
			         s1_b_cnt, s1_last_bresp, s1_last_bid);
			errs = errs + 1;
		end

		/* === Case 2: S2 out-of-range write timeout (MW_DECERR_W) === */
		@(negedge clk);
		s2_awid    = 4'hB;
		s2_awaddr  = 36'h0_1000_0000; /* Outside DDR4 -> MW_DECERR_W */
		s2_awlen   = 8'd2; /* 3 beats */
		s2_awvalid = 1;
		wd = 0;
		@(posedge clk);
		while (!s2_awready && wd < 30) begin @(posedge clk); wd = wd + 1; end
		@(negedge clk);
		s2_awvalid = 0;
		/* Send beat 0 only, then stall */
		s2_wvalid = 1;
		s2_wlast  = 0;
		wd = 0;
		@(posedge clk);
		while (!s2_wready && wd < 30) begin @(posedge clk); wd = wd + 1; end
		@(negedge clk);
		s2_wvalid = 0;

		/* Stall S2 past W_BEAT_TIMEOUT */
		repeat (25) @(posedge clk);

		/* S2 resumes and sends remaining 2 beats (1, 2) */
		for (b = 1; b <= 2; b = b + 1) begin
			@(negedge clk);
			s2_wvalid = 1;
			s2_wlast  = (b == 2);
			wd = 0;
			@(posedge clk);
			while (!s2_wready && wd < 30) begin @(posedge clk); wd = wd + 1; end
			if (!s2_wready) begin
				$display("FAIL Case2: S2 DECERR remaining beat %0d not drained", b);
				errs = errs + 1;
			end
		end
		@(negedge clk);
		s2_wvalid = 0;
		s2_wlast  = 0;

		/* Verify S2 receives synthetic SLVERR B response with ID 4'hB */
		wd = 0;
		while (s2_b_cnt < 2 && wd < 30) begin @(posedge clk); wd = wd + 1; end
		if (s2_b_cnt != 2 || s2_last_bresp !== 2'b10 || s2_last_bid !== 4'hB) begin
			$display("FAIL Case2: S2 DECERR timeout missing/wrong synthetic B (cnt=%0d resp=%b id=%h)",
			         s2_b_cnt, s2_last_bresp, s2_last_bid);
			errs = errs + 1;
		end

		/* === Case 3: S0 GPU write timeout (MW_S0_LO) === */
		@(negedge clk);
		s0_awid    = 1'b1;
		s0_awaddr  = 36'h0_8000_0200;
		s0_awlen   = 8'd1; /* 2 beats */
		s0_awvalid = 1;
		wd = 0;
		@(posedge clk);
		while (!s0_awready && wd < 30) begin @(posedge clk); wd = wd + 1; end
		@(negedge clk);
		s0_awvalid = 0;

		/* Stall S0 before beat 0 past W_BEAT_TIMEOUT */
		repeat (25) @(posedge clk);

		/* S0 resumes and sends beats 0, 1 */
		for (b = 0; b <= 1; b = b + 1) begin
			@(negedge clk);
			s0_wvalid = 1;
			s0_wlast  = (b == 1);
			wd = 0;
			@(posedge clk);
			while (!s0_wready && wd < 30) begin @(posedge clk); wd = wd + 1; end
			if (!s0_wready) begin
				$display("FAIL Case3: S0 remaining beat %0d not drained", b);
				errs = errs + 1;
			end
		end
		@(negedge clk);
		s0_wvalid = 0;
		s0_wlast  = 0;

		wd = 0;
		while (s0_b_cnt < 1 && wd < 30) begin @(posedge clk); wd = wd + 1; end
		if (s0_b_cnt != 1 || s0_last_bresp !== 2'b10 || s0_last_bid !== 1'b1) begin
			$display("FAIL Case3: S0 missing/wrong synthetic B (cnt=%0d resp=%b id=%b)",
			         s0_b_cnt, s0_last_bresp, s0_last_bid);
			errs = errs + 1;
		end

		/* === Case 4: S1 normal DDR4 write after drain completes with OKAY === */
		@(negedge clk);
		s1_awid    = 8'hA2;
		s1_awaddr  = 36'h0_8000_0300;
		s1_awlen   = 8'd0;
		s1_awvalid = 1;
		wd = 0;
		@(posedge clk);
		while (!s1_awready && wd < 30) begin @(posedge clk); wd = wd + 1; end
		@(negedge clk);
		s1_awvalid = 0;
		s1_wvalid  = 1;
		s1_wlast   = 1;
		wd = 0;
		@(posedge clk);
		while (!s1_wready && wd < 30) begin @(posedge clk); wd = wd + 1; end
		@(negedge clk);
		s1_wvalid = 0;
		s1_wlast  = 0;
		wd = 0;
		while (s1_b_cnt < 2 && wd < 30) begin @(posedge clk); wd = wd + 1; end
		if (s1_b_cnt != 2 || s1_last_bresp !== 2'b00 || s1_last_bid !== 8'hA2) begin
			$display("FAIL Case4: S1 post-drain normal write failed (cnt=%0d resp=%b id=%h)",
			         s1_b_cnt, s1_last_bresp, s1_last_bid);
			errs = errs + 1;
		end

		if (errs == 0)
			$display("PASS mp_xbar_wdrain");
		else
			$display("FAIL mp_xbar_wdrain (%0d errors)", errs);
		$finish;
	end
endmodule
