/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 * sim-sources: rtl/soc/mp1/axi/mp_soc_xbar.v
 */

`timescale 1ns / 1ps

module mp_cpu_split_pcie_err_tb;
	reg clk = 0;
	always #5 clk = ~clk;
	reg rst_n = 0;

	/* DUT 0: PCIE_ERR_SLVERR = 0 */
	reg          pcie_rst0 = 0;
	reg  [7:0]   c0_awid = 0, c0_arid = 0;
	reg  [35:0]  c0_awaddr = 0, c0_araddr = 0;
	reg  [7:0]   c0_awlen = 0, c0_arlen = 0;
	reg          c0_awvalid = 0, c0_wvalid = 0, c0_wlast = 0, c0_arvalid = 0;
	reg  [127:0] c0_wdata = 0;
	reg  [15:0]  c0_wstrb = 16'hFFFF;
	wire         c0_awready, c0_wready, c0_bvalid, c0_arready, c0_rlast, c0_rvalid;
	wire [7:0]   c0_bid, c0_rid;
	wire [1:0]   c0_bresp, c0_rresp;
	wire [127:0] c0_rdata;

	wire         p0_awvalid, p0_wvalid, p0_wlast, p0_bready, p0_arvalid, p0_rready;
	reg          p0_awready = 0, p0_wready = 0, p0_bvalid = 0, p0_arready = 0, p0_rvalid = 0, p0_rlast = 0;
	reg  [7:0]   p0_bid = 0, p0_rid = 0;
	reg  [127:0] p0_rdata = 0;

	/* DUT 1: PCIE_ERR_SLVERR = 1 */
	reg          pcie_rst1 = 0;
	reg  [7:0]   c1_awid = 0, c1_arid = 0;
	reg  [35:0]  c1_awaddr = 0, c1_araddr = 0;
	reg  [7:0]   c1_awlen = 0, c1_arlen = 0;
	reg          c1_awvalid = 0, c1_wvalid = 0, c1_wlast = 0, c1_arvalid = 0;
	reg  [127:0] c1_wdata = 0;
	reg  [15:0]  c1_wstrb = 16'hFFFF;
	wire         c1_awready, c1_wready, c1_bvalid, c1_arready, c1_rlast, c1_rvalid;
	wire [7:0]   c1_bid, c1_rid;
	wire [1:0]   c1_bresp, c1_rresp;
	wire [127:0] c1_rdata;

	wire         p1_awvalid, p1_wvalid, p1_wlast, p1_bready, p1_arvalid, p1_rready;
	reg          p1_awready = 0, p1_wready = 0, p1_bvalid = 0, p1_arready = 0, p1_rvalid = 0, p1_rlast = 0;

	/* verilator lint_off PINMISSING */
	mp_soc_xbar #(
		.A_W             (36),
		.HAS_SLAVE_RST_IN(1),
		.ENABLE_PCIERP   (1),
		.PCIE_ERR_SLVERR (0)
	) dut_okay (
		.clk(clk), .rst_n(rst_n),
		.gpu_in_rst_i(1'b0), .sdio_in_rst_i(1'b0), .eth_in_rst_i(1'b0), .pcie_in_rst_i(pcie_rst0),
		.s_cpu_awid(c0_awid), .s_cpu_awaddr(c0_awaddr), .s_cpu_awlen(c0_awlen),
		.s_cpu_awsize(3'd4), .s_cpu_awburst(2'b01), .s_cpu_awcache(4'd0), .s_cpu_awprot(3'd0),
		.s_cpu_awvalid(c0_awvalid), .s_cpu_awready(c0_awready),
		.s_cpu_wdata(c0_wdata), .s_cpu_wstrb(c0_wstrb), .s_cpu_wlast(c0_wlast),
		.s_cpu_wvalid(c0_wvalid), .s_cpu_wready(c0_wready),
		.s_cpu_bid(c0_bid), .s_cpu_bresp(c0_bresp), .s_cpu_bvalid(c0_bvalid), .s_cpu_bready(1'b1),
		.s_cpu_arid(c0_arid), .s_cpu_araddr(c0_araddr), .s_cpu_arlen(c0_arlen),
		.s_cpu_arsize(3'd4), .s_cpu_arburst(2'b01), .s_cpu_arcache(4'd0), .s_cpu_arprot(3'd0),
		.s_cpu_arvalid(c0_arvalid), .s_cpu_arready(c0_arready),
		.s_cpu_rid(c0_rid), .s_cpu_rdata(c0_rdata), .s_cpu_rresp(c0_rresp),
		.s_cpu_rlast(c0_rlast), .s_cpu_rvalid(c0_rvalid), .s_cpu_rready(1'b1),
		.s_gpu_awid(1'b0), .s_gpu_awaddr(36'd0), .s_gpu_awlen(8'd0), .s_gpu_awsize(3'd6),
		.s_gpu_awburst(2'b01), .s_gpu_awcache(4'd0), .s_gpu_awprot(3'd0), .s_gpu_awvalid(1'b0),
		.s_gpu_wdata(512'd0), .s_gpu_wstrb(64'd0), .s_gpu_wlast(1'b0), .s_gpu_wvalid(1'b0), .s_gpu_bready(1'b1),
		.s_gpu_arid(1'b0), .s_gpu_araddr(36'd0), .s_gpu_arlen(8'd0), .s_gpu_arsize(3'd6),
		.s_gpu_arburst(2'b01), .s_gpu_arcache(4'd0), .s_gpu_arprot(3'd0), .s_gpu_arvalid(1'b0), .s_gpu_rready(1'b1),
		.s_eth_awid(4'd0), .s_eth_awaddr(36'd0), .s_eth_awlen(8'd0), .s_eth_awsize(3'd3),
		.s_eth_awburst(2'b01), .s_eth_awcache(4'd0), .s_eth_awprot(3'd0), .s_eth_awvalid(1'b0),
		.s_eth_wdata(64'd0), .s_eth_wstrb(8'd0), .s_eth_wlast(1'b0), .s_eth_wvalid(1'b0), .s_eth_bready(1'b1),
		.s_eth_arid(4'd0), .s_eth_araddr(36'd0), .s_eth_arlen(8'd0), .s_eth_arsize(3'd3),
		.s_eth_arburst(2'b01), .s_eth_arcache(4'd0), .s_eth_arprot(3'd0), .s_eth_arvalid(1'b0), .s_eth_rready(1'b1),
		.s_pcie_awid(4'd0), .s_pcie_awaddr(36'd0), .s_pcie_awlen(8'd0), .s_pcie_awsize(3'd4),
		.s_pcie_awburst(2'b01), .s_pcie_awcache(4'd0), .s_pcie_awprot(3'd0), .s_pcie_awvalid(1'b0),
		.s_pcie_wdata(128'd0), .s_pcie_wstrb(16'd0), .s_pcie_wlast(1'b0), .s_pcie_wvalid(1'b0), .s_pcie_bready(1'b1),
		.s_pcie_arid(4'd0), .s_pcie_araddr(36'd0), .s_pcie_arlen(8'd0), .s_pcie_arsize(3'd4),
		.s_pcie_arburst(2'b01), .s_pcie_arcache(4'd0), .s_pcie_arprot(3'd0), .s_pcie_arvalid(1'b0), .s_pcie_rready(1'b1),
		.m_ddr_awready(1'b0), .m_ddr_wready(1'b0), .m_ddr_bid(4'd0), .m_ddr_bresp(2'b00), .m_ddr_bvalid(1'b0),
		.m_ddr_arready(1'b0), .m_ddr_rid(4'd0), .m_ddr_rdata(256'd0), .m_ddr_rresp(2'b00), .m_ddr_rlast(1'b0), .m_ddr_rvalid(1'b0),
		.m0_awready(1'b0), .m0_wready(1'b0), .m0_bresp(2'b00), .m0_bvalid(1'b0), .m0_arready(1'b0), .m0_rdata(32'd0), .m0_rresp(2'b00), .m0_rvalid(1'b0),
		.m1_awready(1'b0), .m1_wready(1'b0), .m1_bresp(2'b00), .m1_bvalid(1'b0), .m1_arready(1'b0), .m1_rdata(32'd0), .m1_rresp(2'b00), .m1_rvalid(1'b0),
		.m2_awready(1'b0), .m2_wready(1'b0), .m2_bresp(2'b00), .m2_bvalid(1'b0), .m2_arready(1'b0), .m2_rdata(32'd0), .m2_rresp(2'b00), .m2_rvalid(1'b0),
		.m3_awready(1'b0), .m3_wready(1'b0), .m3_bresp(2'b00), .m3_bvalid(1'b0), .m3_arready(1'b0), .m3_rdata(32'd0), .m3_rresp(2'b00), .m3_rvalid(1'b0),
		.m4_awready(1'b0), .m4_wready(1'b0), .m4_bresp(2'b00), .m4_bvalid(1'b0), .m4_arready(1'b0), .m4_rdata(32'd0), .m4_rresp(2'b00), .m4_rvalid(1'b0),
		.m5_awready(1'b0), .m5_wready(1'b0), .m5_bresp(2'b00), .m5_bvalid(1'b0), .m5_arready(1'b0), .m5_rdata(32'd0), .m5_rresp(2'b00), .m5_rvalid(1'b0),
		.m_gpu_awready(1'b0), .m_gpu_wready(1'b0), .m_gpu_bid(4'd0), .m_gpu_bresp(2'b00), .m_gpu_bvalid(1'b0),
		.m_gpu_arready(1'b0), .m_gpu_rid(4'd0), .m_gpu_rdata(64'd0), .m_gpu_rresp(2'b00), .m_gpu_rlast(1'b0), .m_gpu_rvalid(1'b0),
		.m7_awready(1'b0), .m7_wready(1'b0), .m7_bresp(2'b00), .m7_bvalid(1'b0), .m7_arready(1'b0), .m7_rdata(32'd0), .m7_rresp(2'b00), .m7_rvalid(1'b0),
		.m8_awready(1'b0), .m8_wready(1'b0), .m8_bresp(2'b00), .m8_bvalid(1'b0), .m8_arready(1'b0), .m8_rdata(32'd0), .m8_rresp(2'b00), .m8_rvalid(1'b0),
		.m_pcie_mmio_awvalid(p0_awvalid), .m_pcie_mmio_awready(p0_awready),
		.m_pcie_mmio_wvalid(p0_wvalid), .m_pcie_mmio_wlast(p0_wlast), .m_pcie_mmio_wready(p0_wready),
		.m_pcie_mmio_bid(p0_bid), .m_pcie_mmio_bresp(2'b00), .m_pcie_mmio_bvalid(p0_bvalid), .m_pcie_mmio_bready(p0_bready),
		.m_pcie_mmio_arvalid(p0_arvalid), .m_pcie_mmio_arready(p0_arready),
		.m_pcie_mmio_rid(p0_rid), .m_pcie_mmio_rdata(p0_rdata), .m_pcie_mmio_rresp(2'b00),
		.m_pcie_mmio_rlast(p0_rlast), .m_pcie_mmio_rvalid(p0_rvalid), .m_pcie_mmio_rready(p0_rready)
	);

	mp_soc_xbar #(
		.A_W             (36),
		.HAS_SLAVE_RST_IN(1),
		.ENABLE_PCIERP   (1),
		.PCIE_ERR_SLVERR (1)
	) dut_slverr (
		.clk(clk), .rst_n(rst_n),
		.gpu_in_rst_i(1'b0), .sdio_in_rst_i(1'b0), .eth_in_rst_i(1'b0), .pcie_in_rst_i(pcie_rst1),
		.s_cpu_awid(c1_awid), .s_cpu_awaddr(c1_awaddr), .s_cpu_awlen(c1_awlen),
		.s_cpu_awsize(3'd4), .s_cpu_awburst(2'b01), .s_cpu_awcache(4'd0), .s_cpu_awprot(3'd0),
		.s_cpu_awvalid(c1_awvalid), .s_cpu_awready(c1_awready),
		.s_cpu_wdata(c1_wdata), .s_cpu_wstrb(c1_wstrb), .s_cpu_wlast(c1_wlast),
		.s_cpu_wvalid(c1_wvalid), .s_cpu_wready(c1_wready),
		.s_cpu_bid(c1_bid), .s_cpu_bresp(c1_bresp), .s_cpu_bvalid(c1_bvalid), .s_cpu_bready(1'b1),
		.s_cpu_arid(c1_arid), .s_cpu_araddr(c1_araddr), .s_cpu_arlen(c1_arlen),
		.s_cpu_arsize(3'd4), .s_cpu_arburst(2'b01), .s_cpu_arcache(4'd0), .s_cpu_arprot(3'd0),
		.s_cpu_arvalid(c1_arvalid), .s_cpu_arready(c1_arready),
		.s_cpu_rid(c1_rid), .s_cpu_rdata(c1_rdata), .s_cpu_rresp(c1_rresp),
		.s_cpu_rlast(c1_rlast), .s_cpu_rvalid(c1_rvalid), .s_cpu_rready(1'b1),
		.s_gpu_awid(1'b0), .s_gpu_awaddr(36'd0), .s_gpu_awlen(8'd0), .s_gpu_awsize(3'd6),
		.s_gpu_awburst(2'b01), .s_gpu_awcache(4'd0), .s_gpu_awprot(3'd0), .s_gpu_awvalid(1'b0),
		.s_gpu_wdata(512'd0), .s_gpu_wstrb(64'd0), .s_gpu_wlast(1'b0), .s_gpu_wvalid(1'b0), .s_gpu_bready(1'b1),
		.s_gpu_arid(1'b0), .s_gpu_araddr(36'd0), .s_gpu_arlen(8'd0), .s_gpu_arsize(3'd6),
		.s_gpu_arburst(2'b01), .s_gpu_arcache(4'd0), .s_gpu_arprot(3'd0), .s_gpu_arvalid(1'b0), .s_gpu_rready(1'b1),
		.s_eth_awid(4'd0), .s_eth_awaddr(36'd0), .s_eth_awlen(8'd0), .s_eth_awsize(3'd3),
		.s_eth_awburst(2'b01), .s_eth_awcache(4'd0), .s_eth_awprot(3'd0), .s_eth_awvalid(1'b0),
		.s_eth_wdata(64'd0), .s_eth_wstrb(8'd0), .s_eth_wlast(1'b0), .s_eth_wvalid(1'b0), .s_eth_bready(1'b1),
		.s_eth_arid(4'd0), .s_eth_araddr(36'd0), .s_eth_arlen(8'd0), .s_eth_arsize(3'd3),
		.s_eth_arburst(2'b01), .s_eth_arcache(4'd0), .s_eth_arprot(3'd0), .s_eth_arvalid(1'b0), .s_eth_rready(1'b1),
		.s_pcie_awid(4'd0), .s_pcie_awaddr(36'd0), .s_pcie_awlen(8'd0), .s_pcie_awsize(3'd4),
		.s_pcie_awburst(2'b01), .s_pcie_awcache(4'd0), .s_pcie_awprot(3'd0), .s_pcie_awvalid(1'b0),
		.s_pcie_wdata(128'd0), .s_pcie_wstrb(16'd0), .s_pcie_wlast(1'b0), .s_pcie_wvalid(1'b0), .s_pcie_bready(1'b1),
		.s_pcie_arid(4'd0), .s_pcie_araddr(36'd0), .s_pcie_arlen(8'd0), .s_pcie_arsize(3'd4),
		.s_pcie_arburst(2'b01), .s_pcie_arcache(4'd0), .s_pcie_arprot(3'd0), .s_pcie_arvalid(1'b0), .s_pcie_rready(1'b1),
		.m_ddr_awready(1'b0), .m_ddr_wready(1'b0), .m_ddr_bid(4'd0), .m_ddr_bresp(2'b00), .m_ddr_bvalid(1'b0),
		.m_ddr_arready(1'b0), .m_ddr_rid(4'd0), .m_ddr_rdata(256'd0), .m_ddr_rresp(2'b00), .m_ddr_rlast(1'b0), .m_ddr_rvalid(1'b0),
		.m0_awready(1'b0), .m0_wready(1'b0), .m0_bresp(2'b00), .m0_bvalid(1'b0), .m0_arready(1'b0), .m0_rdata(32'd0), .m0_rresp(2'b00), .m0_rvalid(1'b0),
		.m1_awready(1'b0), .m1_wready(1'b0), .m1_bresp(2'b00), .m1_bvalid(1'b0), .m1_arready(1'b0), .m1_rdata(32'd0), .m1_rresp(2'b00), .m1_rvalid(1'b0),
		.m2_awready(1'b0), .m2_wready(1'b0), .m2_bresp(2'b00), .m2_bvalid(1'b0), .m2_arready(1'b0), .m2_rdata(32'd0), .m2_rresp(2'b00), .m2_rvalid(1'b0),
		.m3_awready(1'b0), .m3_wready(1'b0), .m3_bresp(2'b00), .m3_bvalid(1'b0), .m3_arready(1'b0), .m3_rdata(32'd0), .m3_rresp(2'b00), .m3_rvalid(1'b0),
		.m4_awready(1'b0), .m4_wready(1'b0), .m4_bresp(2'b00), .m4_bvalid(1'b0), .m4_arready(1'b0), .m4_rdata(32'd0), .m4_rresp(2'b00), .m4_rvalid(1'b0),
		.m5_awready(1'b0), .m5_wready(1'b0), .m5_bresp(2'b00), .m5_bvalid(1'b0), .m5_arready(1'b0), .m5_rdata(32'd0), .m5_rresp(2'b00), .m5_rvalid(1'b0),
		.m_gpu_awready(1'b0), .m_gpu_wready(1'b0), .m_gpu_bid(4'd0), .m_gpu_bresp(2'b00), .m_gpu_bvalid(1'b0),
		.m_gpu_arready(1'b0), .m_gpu_rid(4'd0), .m_gpu_rdata(64'd0), .m_gpu_rresp(2'b00), .m_gpu_rlast(1'b0), .m_gpu_rvalid(1'b0),
		.m7_awready(1'b0), .m7_wready(1'b0), .m7_bresp(2'b00), .m7_bvalid(1'b0), .m7_arready(1'b0), .m7_rdata(32'd0), .m7_rresp(2'b00), .m7_rvalid(1'b0),
		.m8_awready(1'b0), .m8_wready(1'b0), .m8_bresp(2'b00), .m8_bvalid(1'b0), .m8_arready(1'b0), .m8_rdata(32'd0), .m8_rresp(2'b00), .m8_rvalid(1'b0),
		.m_pcie_mmio_awvalid(p1_awvalid), .m_pcie_mmio_awready(p1_awready),
		.m_pcie_mmio_wvalid(p1_wvalid), .m_pcie_mmio_wlast(p1_wlast), .m_pcie_mmio_wready(p1_wready),
		.m_pcie_mmio_bid(8'd0), .m_pcie_mmio_bresp(2'b00), .m_pcie_mmio_bvalid(p1_bvalid), .m_pcie_mmio_bready(p1_bready),
		.m_pcie_mmio_arvalid(p1_arvalid), .m_pcie_mmio_arready(p1_arready),
		.m_pcie_mmio_rid(8'd0), .m_pcie_mmio_rdata(128'd0), .m_pcie_mmio_rresp(2'b00),
		.m_pcie_mmio_rlast(p1_rlast), .m_pcie_mmio_rvalid(p1_rvalid), .m_pcie_mmio_rready(p1_rready)
	);
	/* verilator lint_on PINMISSING */

	integer errs = 0;

	task check_rd0;
		input [35:0]  addr;
		input [7:0]   len;
		input [7:0]   id;
		input [1:0]   exp_resp;
		input [127:0] exp_data;
		integer beats, wd;
		begin
			@(negedge clk);
			c0_araddr  = addr;
			c0_arlen   = len;
			c0_arid    = id;
			c0_arvalid = 1'b1;
			wd = 0;
			@(posedge clk);
			while (!c0_arready && wd < 200) begin @(posedge clk); wd = wd + 1; end
			@(negedge clk);
			c0_arvalid = 1'b0;
			beats = 0;
			wd = 0;
			while (beats <= {24'd0, len} && wd < 200) begin
				@(posedge clk);
				wd = wd + 1;
				if (c0_rvalid) begin
					if (c0_rresp !== exp_resp || c0_rdata !== exp_data || c0_rid !== id ||
					    c0_rlast !== (beats == {24'd0, len})) begin
						$display("FAIL dut0 rd addr=%h beat=%0d rresp=%b (exp %b) rdata=%h (exp %h) rlast=%b",
						         addr, beats, c0_rresp, exp_resp, c0_rdata, exp_data, c0_rlast);
						errs = errs + 1;
					end
					beats = beats + 1;
				end
			end
			if (beats != {24'd0, len} + 32'd1) begin
				$display("FAIL dut0 rd addr=%h timeout beats=%0d", addr, beats);
				errs = errs + 1;
			end
		end
	endtask

	task check_wr0;
		input [35:0] addr;
		input [7:0]  len;
		input [7:0]  id;
		input [1:0]  exp_resp;
		integer b, wd;
		begin
			@(negedge clk);
			c0_awaddr  = addr;
			c0_awlen   = len;
			c0_awid    = id;
			c0_awvalid = 1'b1;
			wd = 0;
			@(posedge clk);
			while (!c0_awready && wd < 200) begin @(posedge clk); wd = wd + 1; end
			@(negedge clk);
			c0_awvalid = 1'b0;
			for (b = 0; b <= {24'd0, len}; b = b + 1) begin
				c0_wdata  = {4{32'h1234_0000 + b}};
				c0_wlast  = (b == {24'd0, len});
				c0_wvalid = 1'b1;
				wd = 0;
				@(posedge clk);
				while (!c0_wready && wd < 200) begin @(posedge clk); wd = wd + 1; end
				@(negedge clk);
			end
			c0_wvalid = 1'b0;
			c0_wlast  = 1'b0;
			wd = 0;
			while (!c0_bvalid && wd < 200) begin @(posedge clk); wd = wd + 1; end
			if (!c0_bvalid || c0_bresp !== exp_resp || c0_bid !== id) begin
				$display("FAIL dut0 wr addr=%h bvalid=%b bresp=%b (exp %b) bid=%h",
				         addr, c0_bvalid, c0_bresp, exp_resp, c0_bid);
				errs = errs + 1;
			end
		end
	endtask

	task check_rd1;
		input [35:0]  addr;
		input [7:0]   len;
		input [7:0]   id;
		input [1:0]   exp_resp;
		input [127:0] exp_data;
		integer beats, wd;
		begin
			@(negedge clk);
			c1_araddr  = addr;
			c1_arlen   = len;
			c1_arid    = id;
			c1_arvalid = 1'b1;
			wd = 0;
			@(posedge clk);
			while (!c1_arready && wd < 200) begin @(posedge clk); wd = wd + 1; end
			@(negedge clk);
			c1_arvalid = 1'b0;
			beats = 0;
			wd = 0;
			while (beats <= {24'd0, len} && wd < 200) begin
				@(posedge clk);
				wd = wd + 1;
				if (c1_rvalid) begin
					if (c1_rresp !== exp_resp || c1_rdata !== exp_data || c1_rid !== id ||
					    c1_rlast !== (beats == {24'd0, len})) begin
						$display("FAIL dut1 rd addr=%h beat=%0d rresp=%b (exp %b) rdata=%h (exp %h)",
						         addr, beats, c1_rresp, exp_resp, c1_rdata, exp_data);
						errs = errs + 1;
					end
					beats = beats + 1;
				end
			end
			if (beats != {24'd0, len} + 32'd1) begin
				$display("FAIL dut1 rd addr=%h timeout beats=%0d", addr, beats);
				errs = errs + 1;
			end
		end
	endtask

	task check_wr1;
		input [35:0] addr;
		input [7:0]  len;
		input [7:0]  id;
		input [1:0]  exp_resp;
		integer b, wd;
		begin
			@(negedge clk);
			c1_awaddr  = addr;
			c1_awlen   = len;
			c1_awid    = id;
			c1_awvalid = 1'b1;
			wd = 0;
			@(posedge clk);
			while (!c1_awready && wd < 200) begin @(posedge clk); wd = wd + 1; end
			@(negedge clk);
			c1_awvalid = 1'b0;
			for (b = 0; b <= {24'd0, len}; b = b + 1) begin
				c1_wdata  = {4{32'h5678_0000 + b}};
				c1_wlast  = (b == {24'd0, len});
				c1_wvalid = 1'b1;
				wd = 0;
				@(posedge clk);
				while (!c1_wready && wd < 200) begin @(posedge clk); wd = wd + 1; end
				@(negedge clk);
			end
			c1_wvalid = 1'b0;
			c1_wlast  = 1'b0;
			wd = 0;
			while (!c1_bvalid && wd < 200) begin @(posedge clk); wd = wd + 1; end
			if (!c1_bvalid || c1_bresp !== exp_resp || c1_bid !== id) begin
				$display("FAIL dut1 wr addr=%h bvalid=%b bresp=%b (exp %b) bid=%h",
				         addr, c1_bvalid, c1_bresp, exp_resp, c1_bid);
				errs = errs + 1;
			end
		end
	endtask

	integer wd_m;
	initial begin
		rst_n = 0;
		repeat (4) @(posedge clk);
		rst_n = 1;
		repeat (2) @(posedge clk);

		/* 1. PCIE_ERR_SLVERR=0 with pcie_in_rst=1: MMIO32 & MMIO64 reads/writes */
		pcie_rst0 = 1'b1;
		@(posedge clk);
		check_rd0(36'h0_4000_0000, 8'd0, 8'h11, 2'b00, {4{32'hFFFF_FFFF}});
		check_rd0(36'h0_4000_0100, 8'd3, 8'h12, 2'b00, {4{32'hFFFF_FFFF}});
		check_rd0(36'h4_0000_0000, 8'd1, 8'h13, 2'b00, {4{32'hFFFF_FFFF}});
		check_wr0(36'h0_4000_0010, 8'd1, 8'h21, 2'b00);
		check_wr0(36'h4_0000_0020, 8'd0, 8'h22, 2'b00);

		/* 2. PCIE_ERR_SLVERR=0 mid-flight reset in WS_PCIE_B */
		pcie_rst0  = 1'b0;
		p0_awready = 1'b1;
		p0_wready  = 1'b1;
		p0_bvalid  = 1'b0;
		repeat (5) @(posedge clk);
		@(negedge clk);
		c0_awaddr  = 36'h0_4000_0040;
		c0_awlen   = 8'd0;
		c0_awid    = 8'h33;
		c0_awvalid = 1'b1;
		@(posedge clk);
		while (!c0_awready) @(posedge clk);
		@(negedge clk);
		c0_awvalid = 1'b0;
		c0_wdata   = 128'hAAAA_BBBB_CCCC_DDDD;
		c0_wlast   = 1'b1;
		c0_wvalid  = 1'b1;
		@(posedge clk);
		while (!c0_wready) @(posedge clk);
		@(negedge clk);
		c0_wvalid  = 1'b0;
		c0_wlast   = 1'b0;
		/* Now in WS_PCIE_B waiting for p0_bvalid; assert pcie_rst0 */
		repeat (2) @(posedge clk);
		pcie_rst0 = 1'b1;
		wd_m = 0;
		while (!c0_bvalid && wd_m < 50) begin @(posedge clk); wd_m = wd_m + 1; end
		if (!c0_bvalid || c0_bresp !== 2'b00 || c0_bid !== 8'h33) begin
			$display("FAIL dut0 mid-flight WS_PCIE_B bvalid=%b bresp=%b bid=%h", c0_bvalid, c0_bresp, c0_bid);
			errs = errs + 1;
		end
		repeat (2) @(posedge clk);

		/* 3. PCIE_ERR_SLVERR=0 mid-flight reset in RS_PCIE_R after 1st beat */
		pcie_rst0  = 1'b0;
		p0_arready = 1'b1;
		p0_rvalid  = 1'b0;
		repeat (5) @(posedge clk);
		@(negedge clk);
		c0_araddr  = 36'h0_4000_0080;
		c0_arlen   = 8'd1; /* 2 beats */
		c0_arid    = 8'h44;
		c0_arvalid = 1'b1;
		@(posedge clk);
		while (!c0_arready) @(posedge clk);
		@(negedge clk);
		c0_arvalid = 1'b0;
		/* Wait for p0_arvalid handshake */
		wd_m = 0;
		while (!p0_arvalid && wd_m < 20) begin @(posedge clk); wd_m = wd_m + 1; end
		@(posedge clk);
		/* Return beat 0 cleanly */
		@(negedge clk);
		p0_rid    = 8'h44;
		p0_rdata  = 128'h1111_2222_3333_4444_5555_6666_7777_8888;
		p0_rlast  = 1'b0;
		p0_rvalid = 1'b1;
		@(posedge clk);
		@(negedge clk);
		p0_rvalid = 1'b0;
		/* Assert pcie_rst0 before beat 1 */
		pcie_rst0 = 1'b1;
		wd_m = 0;
		while (!(c0_rvalid && c0_rlast) && wd_m < 50) begin @(posedge clk); wd_m = wd_m + 1; end
		if (!c0_rvalid || !c0_rlast || c0_rresp !== 2'b00 || c0_rdata !== {4{32'hFFFF_FFFF}} || c0_rid !== 8'h44) begin
			$display("FAIL dut0 mid-flight RS_PCIE_R rvalid=%b rlast=%b rresp=%b rdata=%h",
			         c0_rvalid, c0_rlast, c0_rresp, c0_rdata);
			errs = errs + 1;
		end
		repeat (2) @(posedge clk);

		/* 4. PCIE_ERR_SLVERR=1 with pcie_in_rst=1: SLVERR + DEAD_BEEF */
		pcie_rst1 = 1'b1;
		@(posedge clk);
		check_rd1(36'h0_4000_0000, 8'd1, 8'h51, 2'b10, {4{32'hDEAD_BEEF}});
		check_wr1(36'h0_4000_0010, 8'd1, 8'h52, 2'b10);

		/* 5. PCIE_ERR_SLVERR=1 mid-flight reset in WS_PCIE_B */
		pcie_rst1  = 1'b0;
		p1_awready = 1'b1;
		p1_wready  = 1'b1;
		p1_bvalid  = 1'b0;
		repeat (5) @(posedge clk);
		@(negedge clk);
		c1_awaddr  = 36'h4_0000_0040;
		c1_awlen   = 8'd0;
		c1_awid    = 8'h63;
		c1_awvalid = 1'b1;
		@(posedge clk);
		while (!c1_awready) @(posedge clk);
		@(negedge clk);
		c1_awvalid = 1'b0;
		c1_wdata   = 128'hCAFE_BABE;
		c1_wlast   = 1'b1;
		c1_wvalid  = 1'b1;
		@(posedge clk);
		while (!c1_wready) @(posedge clk);
		@(negedge clk);
		c1_wvalid  = 1'b0;
		c1_wlast   = 1'b0;
		repeat (2) @(posedge clk);
		pcie_rst1 = 1'b1;
		wd_m = 0;
		while (!c1_bvalid && wd_m < 50) begin @(posedge clk); wd_m = wd_m + 1; end
		if (!c1_bvalid || c1_bresp !== 2'b10 || c1_bid !== 8'h63) begin
			$display("FAIL dut1 mid-flight WS_PCIE_B bvalid=%b bresp=%b bid=%h", c1_bvalid, c1_bresp, c1_bid);
			errs = errs + 1;
		end

		if (errs == 0)
			$display("PASS mp_cpu_split_pcie_err");
		else
			$display("FAIL mp_cpu_split_pcie_err (%0d errors)", errs);
		$finish;
	end
endmodule
