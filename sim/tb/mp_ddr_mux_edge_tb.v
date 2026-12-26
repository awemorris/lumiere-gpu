/*
 * Moonphaser SoC v1 — mp_jtag_ddr_mux Edge-Case Torture Testbench
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 * sim-sources: rtl/soc/mp1/jtag/mp_jtag_ddr_mux.v
 *
 * Verifies:
 *   1. W-stall timeout does NOT fire while s0_wvalid==1 && m_wready==0 (100-cycle WREADY stall)
 *   2. Early run (soc_rst_req_i deasserted before DDR drain finishes) still latches & asserts
 *      soc_rst_n_o == 0 for >= 4 cycles before releasing back to 1
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_ddr_mux_edge_tb;
	reg clk;
	reg rst_n;
	initial clk = 1'b0;
	always #5 clk <= ~clk;

	reg          soc_rst_req;
	wire         soc_rst_n;

	/* S0 */
	reg  [29:0]  s0_awaddr, s0_araddr;
	reg  [7:0]   s0_awlen, s0_arlen;
	reg          s0_awvalid, s0_wvalid, s0_wlast, s0_bready, s0_arvalid, s0_rready;
	reg  [255:0] s0_wdata;
	reg  [31:0]  s0_wstrb;
	wire         s0_awready, s0_wready, s0_bvalid, s0_arready, s0_rvalid, s0_rlast;
	wire [3:0]   s0_bid, s0_rid;
	wire [1:0]   s0_bresp, s0_rresp;
	wire [255:0] s0_rdata;

	/* M (MIG) */
	wire [3:0]   m_awid, m_arid;
	wire [29:0]  m_awaddr, m_araddr;
	wire [7:0]   m_awlen, m_arlen;
	wire [2:0]   m_awsize, m_arsize, m_awprot, m_arprot;
	wire [1:0]   m_awburst, m_arburst;
	wire [3:0]   m_awcache, m_arcache;
	wire         m_awvalid, m_wlast, m_wvalid, m_bready, m_arvalid, m_rready;
	wire [255:0] m_wdata;
	wire [31:0]  m_wstrb;
	reg          m_awready, m_wready, m_bvalid, m_arready, m_rvalid, m_rlast;
	reg  [255:0] m_rdata;

	wire         s1_awready, s1_wready, s1_bvalid, s1_arready, s1_rvalid, s1_rlast;
	wire [3:0]   s1_bid, s1_rid;
	wire [1:0]   s1_bresp, s1_rresp;
	wire [255:0] s1_rdata;

	mp_jtag_ddr_mux u_dut (
		.clk(clk), .rst_n(rst_n),
		.soc_rst_req_i(soc_rst_req), .soc_rst_n_o(soc_rst_n),
		.s0_awid(4'd0), .s0_awaddr(s0_awaddr), .s0_awlen(s0_awlen),
		.s0_awsize(3'b101), .s0_awburst(2'b01), .s0_awcache(4'd0), .s0_awprot(3'd0),
		.s0_awvalid(s0_awvalid), .s0_awready(s0_awready),
		.s0_wdata(s0_wdata), .s0_wstrb(s0_wstrb), .s0_wlast(s0_wlast),
		.s0_wvalid(s0_wvalid), .s0_wready(s0_wready),
		.s0_bid(s0_bid), .s0_bresp(s0_bresp), .s0_bvalid(s0_bvalid), .s0_bready(s0_bready),
		.s0_arid(4'd0), .s0_araddr(s0_araddr), .s0_arlen(s0_arlen),
		.s0_arsize(3'b101), .s0_arburst(2'b01), .s0_arcache(4'd0), .s0_arprot(3'd0),
		.s0_arvalid(s0_arvalid), .s0_arready(s0_arready),
		.s0_rid(s0_rid), .s0_rdata(s0_rdata), .s0_rresp(s0_rresp),
		.s0_rlast(s0_rlast), .s0_rvalid(s0_rvalid), .s0_rready(s0_rready),
		.s1_awid(4'd0), .s1_awaddr(30'd0), .s1_awlen(8'd0),
		.s1_awsize(3'b101), .s1_awburst(2'b01), .s1_awcache(4'd0), .s1_awprot(3'd0),
		.s1_awvalid(1'b0), .s1_awready(s1_awready),
		.s1_wdata(256'd0), .s1_wstrb(32'd0), .s1_wlast(1'b0),
		.s1_wvalid(1'b0), .s1_wready(s1_wready),
		.s1_bid(s1_bid), .s1_bresp(s1_bresp), .s1_bvalid(s1_bvalid), .s1_bready(1'b0),
		.s1_arid(4'd0), .s1_araddr(30'd0), .s1_arlen(8'd0),
		.s1_arsize(3'b101), .s1_arburst(2'b01), .s1_arcache(4'd0), .s1_arprot(3'd0),
		.s1_arvalid(1'b0), .s1_arready(s1_arready),
		.s1_rid(s1_rid), .s1_rdata(s1_rdata), .s1_rresp(s1_rresp),
		.s1_rlast(s1_rlast), .s1_rvalid(s1_rvalid), .s1_rready(1'b0),
		.m_awid(m_awid), .m_awaddr(m_awaddr), .m_awlen(m_awlen),
		.m_awsize(m_awsize), .m_awburst(m_awburst), .m_awcache(m_awcache), .m_awprot(m_awprot),
		.m_awvalid(m_awvalid), .m_awready(m_awready),
		.m_wdata(m_wdata), .m_wstrb(m_wstrb), .m_wlast(m_wlast),
		.m_wvalid(m_wvalid), .m_wready(m_wready),
		.m_bid(4'd0), .m_bresp(2'b00), .m_bvalid(m_bvalid), .m_bready(m_bready),
		.m_arid(m_arid), .m_araddr(m_araddr), .m_arlen(m_arlen),
		.m_arsize(m_arsize), .m_arburst(m_arburst), .m_arcache(m_arcache), .m_arprot(m_arprot),
		.m_arvalid(m_arvalid), .m_arready(m_arready),
		.m_rid(4'd0), .m_rdata(m_rdata), .m_rresp(2'b00),
		.m_rlast(m_rlast), .m_rvalid(m_rvalid), .m_rready(m_rready)
	);

	wire _unused_ok = &{1'b0, s0_bid, s0_bresp, s0_bvalid, s0_rid, s0_rdata, s0_rresp, s0_rlast, s0_rvalid,
	                    s1_awready, s1_wready, s1_bvalid, s1_arready, s1_rvalid, s1_rlast,
	                    s1_bid, s1_rid, s1_bresp, s1_rresp, s1_rdata,
	                    m_awid, m_awaddr, m_awlen, m_awsize, m_awburst, m_awcache, m_awprot, m_awvalid,
	                    m_arid, m_araddr, m_arlen, m_arsize, m_arburst, m_arcache, m_arprot, m_arvalid,
	                    m_wdata[255:32]};

	integer err_cnt, beat, cyc, rst_low_cycles;

	initial begin
		err_cnt     = 0;
		rst_n       = 1'b0;
		soc_rst_req = 1'b0;
		s0_awaddr   = 30'd0; s0_awlen = 8'd0; s0_awvalid = 1'b0;
		s0_wdata    = 256'd0; s0_wstrb = 32'd0; s0_wlast = 1'b0; s0_wvalid = 1'b0; s0_bready = 1'b1;
		s0_araddr   = 30'd0; s0_arlen = 8'd0; s0_arvalid = 1'b0; s0_rready = 1'b1;
		m_awready   = 1'b1; m_wready = 1'b0; m_bvalid = 1'b0;
		m_arready   = 1'b1; m_rvalid = 1'b0; m_rlast = 1'b0; m_rdata = 256'd0;

		repeat (5) @(posedge clk);
		rst_n = 1'b1;
		repeat (5) @(posedge clk);

		/* ================================================================
		 * Test 1: 1/100 WREADY stall (>64 cycles) while s0_wvalid==1
		 * ================================================================ */
		@(negedge clk);
		s0_awaddr  = 30'h0000_0100;
		s0_awlen   = 8'd3; /* 4 beats */
		s0_awvalid = 1'b1;
		@(posedge clk);
		while (!s0_awready) @(posedge clk);
		@(negedge clk);
		s0_awvalid = 1'b0;

		/* Drive beat 0..3 with s0_wvalid=1, assert halt on beat 0, stall m_wready 100 cycles/beat */
		for (beat = 0; beat < 4; beat = beat + 1) begin
			@(negedge clk);
			s0_wdata  = {8{16'hAA00, beat[15:0]}};
			s0_wstrb  = 32'hFFFF_FFFF;
			s0_wlast  = (beat == 3);
			s0_wvalid = 1'b1;
			if (beat == 0)
				soc_rst_req = 1'b1;

			/* Stall MIG WREADY for 100 cycles (> 64!) */
			m_wready = 1'b0;
			for (cyc = 0; cyc < 100; cyc = cyc + 1) begin
				@(posedge clk);
				if (m_wvalid !== 1'b1 || m_wstrb !== 32'hFFFF_FFFF || m_wdata[31:0] !== {16'hAA00, beat[15:0]}) begin
					$display("FAIL [T1 beat %0d cyc %0d]: dropped/padded valid W beat! wvalid=%b wstrb=0x%08x wdata=0x%08x",
					         beat, cyc, m_wvalid, m_wstrb, m_wdata[31:0]);
					err_cnt = err_cnt + 1;
					cyc = 100;
				end
			end
			/* Pulse WREADY for 1 cycle */
			@(negedge clk);
			m_wready = 1'b1;
			@(posedge clk);
			if (!s0_wready || m_wstrb !== 32'hFFFF_FFFF || m_wlast !== (beat == 3)) begin
				$display("FAIL [T1 beat %0d accept]: s0_wready=%b wstrb=0x%08x wlast=%b",
				         beat, s0_wready, m_wstrb, m_wlast);
				err_cnt = err_cnt + 1;
			end
			@(negedge clk);
			m_wready  = 1'b0;
			s0_wvalid = 1'b0;
		end
		/* Complete B */
		@(negedge clk);
		m_bvalid = 1'b1;
		@(posedge clk);
		while (!m_bready) @(posedge clk);
		@(negedge clk);
		m_bvalid = 1'b0;
		repeat (4) @(posedge clk);
		if (soc_rst_n !== 1'b0) begin
			$display("FAIL [T1 post-drain]: soc_rst_n=%b (expected 0)", soc_rst_n);
			err_cnt = err_cnt + 1;
		end

		/* Release reset for Test 2 */
		@(negedge clk);
		soc_rst_req = 1'b0;
		repeat (8) @(posedge clk);
		if (soc_rst_n !== 1'b1) begin
			$display("FAIL [T2 setup]: soc_rst_n=%b (expected 1)", soc_rst_n);
			err_cnt = err_cnt + 1;
		end

		/* ================================================================
		 * Test 2: Early run arriving BEFORE DDR read drain completes
		 * ================================================================ */
		@(negedge clk);
		s0_araddr  = 30'h0000_0200;
		s0_arlen   = 8'd1; /* 2 beats */
		s0_arvalid = 1'b1;
		@(posedge clk);
		while (!s0_arready) @(posedge clk);
		@(negedge clk);
		s0_arvalid = 1'b0;

		/* Pulse halt for 3 cycles then immediately deassert (early run!) while R is still pending */
		@(negedge clk);
		soc_rst_req = 1'b1;
		repeat (3) @(posedge clk);
		@(negedge clk);
		soc_rst_req = 1'b0; /* Early run before R beats arrive! */
		repeat (10) @(posedge clk);

		/* Now MIG returns the 2 R beats */
		@(negedge clk);
		m_rvalid = 1'b1; m_rlast = 1'b0;
		@(posedge clk);
		while (!m_rready) @(posedge clk);
		@(negedge clk);
		m_rlast = 1'b1;
		@(posedge clk);
		while (!m_rready) @(posedge clk);
		@(negedge clk);
		m_rvalid = 1'b0; m_rlast = 1'b0;

		/* Verify soc_rst_n STILL asserts 0 (for >= 4 cycles) and then returns to 1! */
		rst_low_cycles = 0;
		for (cyc = 0; cyc < 20; cyc = cyc + 1) begin
			@(posedge clk);
			if (soc_rst_n === 1'b0)
				rst_low_cycles = rst_low_cycles + 1;
		end
		if (rst_low_cycles < 4) begin
			$display("FAIL [T2 early run]: soc_rst_n only low for %0d cycles (expected >= 4)", rst_low_cycles);
			err_cnt = err_cnt + 1;
		end
		if (soc_rst_n !== 1'b1) begin
			$display("FAIL [T2 final release]: soc_rst_n=%b (expected 1)", soc_rst_n);
			err_cnt = err_cnt + 1;
		end

		if (err_cnt == 0)
			$display("PASS mp_ddr_mux_edge_tb: (1/100 WREADY stall + early-run latched reset, rst_low_cycles=%0d)", rst_low_cycles);
		else
			$fatal(1, "FAIL: mp_ddr_mux_edge_tb (%0d errors)", err_cnt);

		$finish;
	end
endmodule

`default_nettype wire
