/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 * sim-sources: rtl/soc/mp1/axi/mp_soc_xbar.v
 */

`timescale 1ns / 1ps

module mp_xbar_wtimeout_tb;
	reg clk = 0;
	always #5 clk = ~clk;
	reg rst_n = 0;

	reg  [7:0]   s1_awid = 8'h5A;
	reg  [35:0]  s1_awaddr = 36'h0_8000_0000;
	reg  [7:0]   s1_awlen = 8'd3; /* 4 x 128b beats = 2 x 256b DDR beats */
	reg          s1_awvalid = 0;
	wire         s1_awready;
	reg  [127:0] s1_wdata = 0;
	reg  [15:0]  s1_wstrb = 16'hFFFF;
	reg          s1_wlast = 0;
	reg          s1_wvalid = 0;
	wire         s1_wready;
	wire [7:0]   s1_bid;
	wire [1:0]   s1_bresp;
	wire         s1_bvalid;
	reg          s1_bready = 1;

	wire [3:0]   m_awid;
	wire [29:0]  m_awaddr;
	wire [7:0]   m_awlen;
	wire [2:0]   m_awsize;
	wire [1:0]   m_awburst;
	wire [3:0]   m_awcache;
	wire [2:0]   m_awprot;
	wire         m_awvalid;
	reg          m_awready = 1;
	wire [255:0] m_wdata;
	wire [31:0]  m_wstrb;
	wire         m_wlast;
	wire         m_wvalid;
	reg          m_wready = 0;
	reg  [3:0]   m_bid = 0;
	reg  [1:0]   m_bresp = 2'b00;
	reg          m_bvalid = 0;
	wire         m_bready;

	wire [3:0] m_arid; wire [29:0] m_araddr; wire [7:0] m_arlen;
	wire [2:0] m_arsize; wire [1:0] m_arburst; wire [3:0] m_arcache; wire [2:0] m_arprot;
	wire m_arvalid; wire m_rready;
	wire s0_awready, s0_wready, s0_bid, s0_bvalid, s0_arready, s0_rid, s0_rlast, s0_rvalid;
	wire [1:0] s0_bresp, s0_rresp; wire [511:0] s0_rdata;
	wire s1_arready, s1_rlast, s1_rvalid; wire [7:0] s1_rid; wire [127:0] s1_rdata; wire [1:0] s1_rresp;
	wire s2_awready, s2_wready, s2_bvalid, s2_arready, s2_rlast, s2_rvalid;
	wire [3:0] s2_bid, s2_rid; wire [1:0] s2_bresp, s2_rresp; wire [63:0] s2_rdata;
	wire s3_awready, s3_wready, s3_bvalid, s3_arready, s3_rlast, s3_rvalid;
	wire [3:0] s3_bid, s3_rid; wire [1:0] s3_bresp, s3_rresp; wire [127:0] s3_rdata;

	mp_mem_xbar_256 #(.A_W(36), .W_BEAT_TIMEOUT(16'd16), .HAS_SLAVE_RST_IN(1)) dut (
		.clk(clk), .rst_n(rst_n),
		.s0_in_rst_i(1'b0), .s2_in_rst_i(1'b0), .s3_in_rst_i(1'b0),
		.s0_awid(1'b0), .s0_awaddr(36'd0), .s0_awlen(8'd0), .s0_awsize(3'd6), .s0_awburst(2'd1),
		.s0_awcache(4'd0), .s0_awprot(3'd0), .s0_awvalid(1'b0), .s0_awready(s0_awready),
		.s0_wdata(512'd0), .s0_wstrb(64'd0), .s0_wlast(1'b0), .s0_wvalid(1'b0), .s0_wready(s0_wready),
		.s0_bid(s0_bid), .s0_bresp(s0_bresp), .s0_bvalid(s0_bvalid), .s0_bready(1'b1),
		.s0_arid(1'b0), .s0_araddr(36'd0), .s0_arlen(8'd0), .s0_arsize(3'd6), .s0_arburst(2'd1),
		.s0_arcache(4'd0), .s0_arprot(3'd0), .s0_arvalid(1'b0), .s0_arready(s0_arready),
		.s0_rid(s0_rid), .s0_rdata(s0_rdata), .s0_rresp(s0_rresp), .s0_rlast(s0_rlast), .s0_rvalid(s0_rvalid), .s0_rready(1'b1),

		.s1_awid(s1_awid), .s1_awaddr(s1_awaddr), .s1_awlen(s1_awlen), .s1_awsize(3'd4), .s1_awburst(2'd1),
		.s1_awcache(4'd0), .s1_awprot(3'd0), .s1_awvalid(s1_awvalid), .s1_awready(s1_awready),
		.s1_wdata(s1_wdata), .s1_wstrb(s1_wstrb), .s1_wlast(s1_wlast), .s1_wvalid(s1_wvalid), .s1_wready(s1_wready),
		.s1_bid(s1_bid), .s1_bresp(s1_bresp), .s1_bvalid(s1_bvalid), .s1_bready(s1_bready),
		.s1_arid(8'd0), .s1_araddr(36'd0), .s1_arlen(8'd0), .s1_arsize(3'd4), .s1_arburst(2'd1),
		.s1_arcache(4'd0), .s1_arprot(3'd0), .s1_arvalid(1'b0), .s1_arready(s1_arready),
		.s1_rid(s1_rid), .s1_rdata(s1_rdata), .s1_rresp(s1_rresp), .s1_rlast(s1_rlast), .s1_rvalid(s1_rvalid), .s1_rready(1'b1),

		.s2_awid(4'd0), .s2_awaddr(36'd0), .s2_awlen(8'd0), .s2_awsize(3'd3), .s2_awburst(2'd1),
		.s2_awcache(4'd0), .s2_awprot(3'd0), .s2_awvalid(1'b0), .s2_awready(s2_awready),
		.s2_wdata(64'd0), .s2_wstrb(8'd0), .s2_wlast(1'b0), .s2_wvalid(1'b0), .s2_wready(s2_wready),
		.s2_bid(s2_bid), .s2_bresp(s2_bresp), .s2_bvalid(s2_bvalid), .s2_bready(1'b1),
		.s2_arid(4'd0), .s2_araddr(36'd0), .s2_arlen(8'd0), .s2_arsize(3'd3), .s2_arburst(2'd1),
		.s2_arcache(4'd0), .s2_arprot(3'd0), .s2_arvalid(1'b0), .s2_arready(s2_arready),
		.s2_rid(s2_rid), .s2_rdata(s2_rdata), .s2_rresp(s2_rresp), .s2_rlast(s2_rlast), .s2_rvalid(s2_rvalid), .s2_rready(1'b1),

		.s3_awid(4'd0), .s3_awaddr(36'd0), .s3_awlen(8'd0), .s3_awsize(3'd4), .s3_awburst(2'd1),
		.s3_awcache(4'd0), .s3_awprot(3'd0), .s3_awvalid(1'b0), .s3_awready(s3_awready),
		.s3_wdata(128'd0), .s3_wstrb(16'd0), .s3_wlast(1'b0), .s3_wvalid(1'b0), .s3_wready(s3_wready),
		.s3_bid(s3_bid), .s3_bresp(s3_bresp), .s3_bvalid(s3_bvalid), .s3_bready(1'b1),
		.s3_arid(4'd0), .s3_araddr(36'd0), .s3_arlen(8'd0), .s3_arsize(3'd4), .s3_arburst(2'd1),
		.s3_arcache(4'd0), .s3_arprot(3'd0), .s3_arvalid(1'b0), .s3_arready(s3_arready),
		.s3_rid(s3_rid), .s3_rdata(s3_rdata), .s3_rresp(s3_rresp), .s3_rlast(s3_rlast), .s3_rvalid(s3_rvalid), .s3_rready(1'b1),

		.m_awid(m_awid), .m_awaddr(m_awaddr), .m_awlen(m_awlen), .m_awsize(m_awsize), .m_awburst(m_awburst),
		.m_awcache(m_awcache), .m_awprot(m_awprot), .m_awvalid(m_awvalid), .m_awready(m_awready),
		.m_wdata(m_wdata), .m_wstrb(m_wstrb), .m_wlast(m_wlast), .m_wvalid(m_wvalid), .m_wready(m_wready),
		.m_bid(m_bid), .m_bresp(m_bresp), .m_bvalid(m_bvalid), .m_bready(m_bready),
		.m_arid(m_arid), .m_araddr(m_araddr), .m_arlen(m_arlen), .m_arsize(m_arsize), .m_arburst(m_arburst),
		.m_arcache(m_arcache), .m_arprot(m_arprot), .m_arvalid(m_arvalid), .m_arready(1'b1),
		.m_rid(4'd0), .m_rdata(256'd0), .m_rresp(2'b00), .m_rlast(1'b0), .m_rvalid(1'b0), .m_rready(m_rready)
	);

	integer i, b_seen, ddr_w_beats, bad_strb_beats, s1_beats_sent;
	reg     pend_b;

	/* Sample handshakes cleanly on posedge clk */
	always @(posedge clk) begin
		if (!rst_n) begin
			b_seen         <= 0;
			ddr_w_beats    <= 0;
			bad_strb_beats <= 0;
			s1_beats_sent  <= 0;
			pend_b         <= 0;
		end else begin
			if (s1_wvalid && s1_wready)
				s1_beats_sent <= s1_beats_sent + 1;
			if (m_wvalid && m_wready) begin
				ddr_w_beats <= ddr_w_beats + 1;
				if (m_wstrb != 32'hFFFF_FFFF)
					bad_strb_beats <= bad_strb_beats + 1;
				if (m_wlast)
					pend_b <= 1'b1;
			end
			if (m_bvalid && m_bready)
				pend_b <= 1'b0;
			if (s1_bvalid && s1_bready)
				b_seen <= b_seen + 1;
		end
	end

	/* Drive slave B response cleanly on negedge clk */
	always @(negedge clk) begin
		if (!rst_n) begin
			m_bvalid = 1'b0;
			m_bid    = 4'd0;
			m_bresp  = 2'b00;
		end else begin
			m_bvalid = pend_b;
			m_bid    = m_awid;
			m_bresp  = 2'b00;
		end
	end

	initial begin
		repeat (4) @(negedge clk);
		rst_n = 1;
		repeat (2) @(negedge clk);

		/* Issue 4-beat 128-bit write (2 x 256-bit DDR beats) */
		s1_awvalid = 1;
		@(posedge clk);
		while (!s1_awready) @(posedge clk);
		@(negedge clk);
		s1_awvalid = 0;

		/* Present all 4 W beats while MIG stalls m_wready=0 for 24 cycles (>16) */
		s1_wvalid = 1;
		s1_wdata  = 128'hAAAA_AAAA_AAAA_AAAA_AAAA_AAAA_AAAA_AAAA;
		s1_wstrb  = 16'hFFFF;
		s1_wlast  = 0;
		m_wready  = 0;

		/* Wait until first 2 x 128-bit beats are packed into m_wvalid */
		while (s1_beats_sent < 2) begin
			@(negedge clk);
			if (s1_beats_sent == 1)
				s1_wdata = 128'hBBBB_BBBB_BBBB_BBBB_BBBB_BBBB_BBBB_BBBB;
		end
		@(negedge clk);
		s1_wdata = 128'hCCCC_CCCC_CCCC_CCCC_CCCC_CCCC_CCCC_CCCC;

		/* MIG stalls m_wready=0 for 24 cycles while master holds s1_wvalid=1 */
		repeat (24) @(negedge clk);
		m_wready = 1;

		/* Feed remaining 2 beats and wait for B response */
		for (i = 0; i < 40; i = i + 1) begin
			@(negedge clk);
			if (s1_beats_sent == 3) begin
				s1_wdata = 128'hDDDD_DDDD_DDDD_DDDD_DDDD_DDDD_DDDD_DDDD;
				s1_wlast = 1;
			end else if (s1_beats_sent >= 4) begin
				s1_wvalid = 0;
				s1_wlast  = 0;
			end
		end

		if (b_seen != 1 || ddr_w_beats != 2 || bad_strb_beats != 0) begin
			$display("FAIL mp_xbar_wtimeout_tb: b_seen=%0d (exp 1), ddr_w_beats=%0d (exp 2), bad_strb_beats=%0d (exp 0)",
			         b_seen, ddr_w_beats, bad_strb_beats);
			$fatal(1);
		end
		$display("PASS mp_xbar_wtimeout_tb: MIG backpressure > W_BEAT_TIMEOUT completed cleanly (b_seen=%0d, ddr_w_beats=%0d)",
		         b_seen, ddr_w_beats);
		$finish;
	end

	initial begin
		#200000;
		$display("FAIL mp_xbar_wtimeout_tb: WATCHDOG TIMEOUT");
		$fatal(1);
	end
endmodule
