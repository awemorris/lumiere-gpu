/*
 * Moonphaser SoC v1 — mp_soc_xbar Uncached DDR Alias Unit Testbench
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 *
 * sim-sources: rtl/soc/mp1/axi/mp_soc_xbar.v
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_ddr_alias_xbar_tb;
	reg clk = 1'b0;
	always #5 clk = ~clk;

	reg rst_n = 1'b0;

	/* CPU 128-bit AXI4 master */
	reg  [7:0]   c_awid    = 8'd0;
	reg  [35:0]  c_awaddr  = 36'd0;
	reg  [7:0]   c_awlen   = 8'd0;
	reg  [2:0]   c_awsize  = 3'd3;
	reg  [1:0]   c_awburst = 2'b01;
	reg  [3:0]   c_awcache = 4'b0000;
	reg  [2:0]   c_awprot  = 3'd0;
	reg          c_awvalid = 1'b0;
	wire         c_awready;
	reg  [127:0] c_wdata   = 128'd0;
	reg  [15:0]  c_wstrb   = 16'd0;
	reg          c_wlast   = 1'b0;
	reg          c_wvalid  = 1'b0;
	wire         c_wready;
	wire [7:0]   c_bid;
	wire [1:0]   c_bresp;
	wire         c_bvalid;
	reg          c_bready  = 1'b0;

	reg  [7:0]   c_arid    = 8'd0;
	reg  [35:0]  c_araddr  = 36'd0;
	reg  [7:0]   c_arlen   = 8'd0;
	reg  [2:0]   c_arsize  = 3'd3;
	reg  [1:0]   c_arburst = 2'b01;
	reg  [3:0]   c_arcache = 4'b0000;
	reg  [2:0]   c_arprot  = 3'd0;
	reg          c_arvalid = 1'b0;
	wire         c_arready;
	wire [7:0]   c_rid;
	wire [127:0] c_rdata;
	wire [1:0]   c_rresp;
	wire         c_rlast;
	wire         c_rvalid;
	reg          c_rready  = 1'b0;

	/* DDR 256-bit slave */
	wire [3:0]   d_awid;
	wire [29:0]  d_awaddr;
	wire [7:0]   d_awlen;
	wire [2:0]   d_awsize;
	wire [1:0]   d_awburst;
	wire [3:0]   d_awcache;
	wire [2:0]   d_awprot;
	wire         d_awvalid;
	reg          d_awready = 1'b1;
	wire [255:0] d_wdata;
	wire [31:0]  d_wstrb;
	wire         d_wlast;
	wire         d_wvalid;
	reg          d_wready  = 1'b1;
	reg  [3:0]   d_bid     = 4'd0;
	reg  [1:0]   d_bresp   = 2'b00;
	reg          d_bvalid  = 1'b0;
	wire         d_bready;

	wire [3:0]   d_arid;
	wire [29:0]  d_araddr;
	wire [7:0]   d_arlen;
	wire [2:0]   d_arsize;
	wire [1:0]   d_arburst;
	wire [3:0]   d_arcache;
	wire [2:0]   d_arprot;
	wire         d_arvalid;
	reg          d_arready = 1'b1;
	reg  [3:0]   d_rid     = 4'd0;
	reg  [255:0] d_rdata   = 256'd0;
	reg  [1:0]   d_rresp   = 2'b00;
	reg          d_rlast   = 1'b0;
	reg          d_rvalid  = 1'b0;
	wire         d_rready;

	mp_soc_xbar #(
		.A_W             (36),
		.ENABLE_PCIERP   (0),
		.HAS_SLAVE_RST_IN(0)
	) dut (
		.clk          (clk),          .rst_n        (rst_n),
		.gpu_in_rst_i (1'b0),         .sdio_in_rst_i(1'b0),
		.eth_in_rst_i (1'b0),         .pcie_in_rst_i(1'b0),

		.s_cpu_awid   (c_awid),       .s_cpu_awaddr (c_awaddr),    .s_cpu_awlen  (c_awlen),
		.s_cpu_awsize (c_awsize),     .s_cpu_awburst(c_awburst),   .s_cpu_awcache(c_awcache),
		.s_cpu_awprot (c_awprot),     .s_cpu_awvalid(c_awvalid),   .s_cpu_awready(c_awready),
		.s_cpu_wdata  (c_wdata),      .s_cpu_wstrb  (c_wstrb),     .s_cpu_wlast  (c_wlast),
		.s_cpu_wvalid (c_wvalid),     .s_cpu_wready (c_wready),    .s_cpu_bid    (c_bid),
		.s_cpu_bresp  (c_bresp),      .s_cpu_bvalid (c_bvalid),    .s_cpu_bready (c_bready),
		.s_cpu_arid   (c_arid),       .s_cpu_araddr (c_araddr),    .s_cpu_arlen  (c_arlen),
		.s_cpu_arsize (c_arsize),     .s_cpu_arburst(c_arburst),   .s_cpu_arcache(c_arcache),
		.s_cpu_arprot (c_arprot),     .s_cpu_arvalid(c_arvalid),   .s_cpu_arready(c_arready),
		.s_cpu_rid    (c_rid),        .s_cpu_rdata  (c_rdata),     .s_cpu_rresp  (c_rresp),
		.s_cpu_rlast  (c_rlast),      .s_cpu_rvalid (c_rvalid),    .s_cpu_rready (c_rready),

		.s_gpu_awid(1'b0), .s_gpu_awaddr(36'd0), .s_gpu_awlen(8'd0), .s_gpu_awsize(3'd6),
		.s_gpu_awburst(2'b01), .s_gpu_awcache(4'd0), .s_gpu_awprot(3'd0), .s_gpu_awvalid(1'b0),
		.s_gpu_awready(), .s_gpu_wdata(512'd0), .s_gpu_wstrb(64'd0), .s_gpu_wlast(1'b0),
		.s_gpu_wvalid(1'b0), .s_gpu_wready(), .s_gpu_bid(), .s_gpu_bresp(), .s_gpu_bvalid(),
		.s_gpu_bready(1'b1), .s_gpu_arid(1'b0), .s_gpu_araddr(36'd0), .s_gpu_arlen(8'd0),
		.s_gpu_arsize(3'd6), .s_gpu_arburst(2'b01), .s_gpu_arcache(4'd0), .s_gpu_arprot(3'd0),
		.s_gpu_arvalid(1'b0), .s_gpu_arready(), .s_gpu_rid(), .s_gpu_rdata(), .s_gpu_rresp(),
		.s_gpu_rlast(), .s_gpu_rvalid(), .s_gpu_rready(1'b1),

		.s_eth_awid(4'd0), .s_eth_awaddr(36'd0), .s_eth_awlen(8'd0), .s_eth_awsize(3'd3),
		.s_eth_awburst(2'b01), .s_eth_awcache(4'd0), .s_eth_awprot(3'd0), .s_eth_awvalid(1'b0),
		.s_eth_awready(), .s_eth_wdata(64'd0), .s_eth_wstrb(8'd0), .s_eth_wlast(1'b0),
		.s_eth_wvalid(1'b0), .s_eth_wready(), .s_eth_bid(), .s_eth_bresp(), .s_eth_bvalid(),
		.s_eth_bready(1'b1), .s_eth_arid(4'd0), .s_eth_araddr(36'd0), .s_eth_arlen(8'd0),
		.s_eth_arsize(3'd3), .s_eth_arburst(2'b01), .s_eth_arcache(4'd0), .s_eth_arprot(3'd0),
		.s_eth_arvalid(1'b0), .s_eth_arready(), .s_eth_rid(), .s_eth_rdata(), .s_eth_rresp(),
		.s_eth_rlast(), .s_eth_rvalid(), .s_eth_rready(1'b1),

		.s_pcie_awid(4'd0), .s_pcie_awaddr(36'd0), .s_pcie_awlen(8'd0), .s_pcie_awsize(3'd4),
		.s_pcie_awburst(2'b01), .s_pcie_awcache(4'd0), .s_pcie_awprot(3'd0), .s_pcie_awvalid(1'b0),
		.s_pcie_awready(), .s_pcie_wdata(128'd0), .s_pcie_wstrb(16'd0), .s_pcie_wlast(1'b0),
		.s_pcie_wvalid(1'b0), .s_pcie_wready(), .s_pcie_bid(), .s_pcie_bresp(), .s_pcie_bvalid(),
		.s_pcie_bready(1'b1), .s_pcie_arid(4'd0), .s_pcie_araddr(36'd0), .s_pcie_arlen(8'd0),
		.s_pcie_arsize(3'd4), .s_pcie_arburst(2'b01), .s_pcie_arcache(4'd0), .s_pcie_arprot(3'd0),
		.s_pcie_arvalid(1'b0), .s_pcie_arready(), .s_pcie_rid(), .s_pcie_rdata(), .s_pcie_rresp(),
		.s_pcie_rlast(), .s_pcie_rvalid(), .s_pcie_rready(1'b1),

		.m_ddr_awid   (d_awid),       .m_ddr_awaddr (d_awaddr),    .m_ddr_awlen  (d_awlen),
		.m_ddr_awsize (d_awsize),     .m_ddr_awburst(d_awburst),   .m_ddr_awcache(d_awcache),
		.m_ddr_awprot (d_awprot),     .m_ddr_awvalid(d_awvalid),   .m_ddr_awready(d_awready),
		.m_ddr_wdata  (d_wdata),      .m_ddr_wstrb  (d_wstrb),     .m_ddr_wlast  (d_wlast),
		.m_ddr_wvalid (d_wvalid),     .m_ddr_wready (d_wready),    .m_ddr_bid    (d_bid),
		.m_ddr_bresp  (d_bresp),      .m_ddr_bvalid (d_bvalid),    .m_ddr_bready (d_bready),
		.m_ddr_arid   (d_arid),       .m_ddr_araddr (d_araddr),    .m_ddr_arlen  (d_arlen),
		.m_ddr_arsize (d_arsize),     .m_ddr_arburst(d_arburst),   .m_ddr_arcache(d_arcache),
		.m_ddr_arprot (d_arprot),     .m_ddr_arvalid(d_arvalid),   .m_ddr_arready(d_arready),
		.m_ddr_rid    (d_rid),        .m_ddr_rdata  (d_rdata),     .m_ddr_rresp  (d_rresp),
		.m_ddr_rlast  (d_rlast),      .m_ddr_rvalid (d_rvalid),    .m_ddr_rready (d_rready),

		.m0_awaddr(), .m0_awprot(), .m0_awvalid(), .m0_awready(1'b1), .m0_wdata(), .m0_wstrb(), .m0_wvalid(), .m0_wready(1'b1),
		.m0_bresp(2'b11), .m0_bvalid(1'b0), .m0_bready(), .m0_araddr(), .m0_arprot(), .m0_arvalid(), .m0_arready(1'b1),
		.m0_rdata(32'd0), .m0_rresp(2'b11), .m0_rvalid(1'b0), .m0_rready(),
		.m1_awaddr(), .m1_awprot(), .m1_awvalid(), .m1_awready(1'b1), .m1_wdata(), .m1_wstrb(), .m1_wvalid(), .m1_wready(1'b1),
		.m1_bresp(2'b11), .m1_bvalid(1'b0), .m1_bready(), .m1_araddr(), .m1_arprot(), .m1_arvalid(), .m1_arready(1'b1),
		.m1_rdata(32'd0), .m1_rresp(2'b11), .m1_rvalid(1'b0), .m1_rready(),
		.m2_awaddr(), .m2_awprot(), .m2_awvalid(), .m2_awready(1'b1), .m2_wdata(), .m2_wstrb(), .m2_wvalid(), .m2_wready(1'b1),
		.m2_bresp(2'b11), .m2_bvalid(1'b0), .m2_bready(), .m2_araddr(), .m2_arprot(), .m2_arvalid(), .m2_arready(1'b1),
		.m2_rdata(32'd0), .m2_rresp(2'b11), .m2_rvalid(1'b0), .m2_rready(),
		.m3_awaddr(), .m3_awprot(), .m3_awvalid(), .m3_awready(1'b1), .m3_wdata(), .m3_wstrb(), .m3_wvalid(), .m3_wready(1'b1),
		.m3_bresp(2'b11), .m3_bvalid(1'b0), .m3_bready(), .m3_araddr(), .m3_arprot(), .m3_arvalid(), .m3_arready(1'b1),
		.m3_rdata(32'd0), .m3_rresp(2'b11), .m3_rvalid(1'b0), .m3_rready(),
		.m4_awaddr(), .m4_awprot(), .m4_awvalid(), .m4_awready(1'b1), .m4_wdata(), .m4_wstrb(), .m4_wvalid(), .m4_wready(1'b1),
		.m4_bresp(2'b11), .m4_bvalid(1'b0), .m4_bready(), .m4_araddr(), .m4_arprot(), .m4_arvalid(), .m4_arready(1'b1),
		.m4_rdata(32'd0), .m4_rresp(2'b11), .m4_rvalid(1'b0), .m4_rready(),
		.m5_awaddr(), .m5_awprot(), .m5_awvalid(), .m5_awready(1'b1), .m5_wdata(), .m5_wstrb(), .m5_wvalid(), .m5_wready(1'b1),
		.m5_bresp(2'b11), .m5_bvalid(1'b0), .m5_bready(), .m5_araddr(), .m5_arprot(), .m5_arvalid(), .m5_arready(1'b1),
		.m5_rdata(32'd0), .m5_rresp(2'b11), .m5_rvalid(1'b0), .m5_rready(),
		.m_gpu_awaddr(), .m_gpu_awid(), .m_gpu_awvalid(), .m_gpu_awready(1'b1), .m_gpu_wdata(), .m_gpu_wstrb(), .m_gpu_wlast(),
		.m_gpu_wvalid(), .m_gpu_wready(1'b1), .m_gpu_bid(4'd0), .m_gpu_bresp(2'b11), .m_gpu_bvalid(1'b0), .m_gpu_bready(),
		.m_gpu_araddr(), .m_gpu_arid(), .m_gpu_arlen(), .m_gpu_arvalid(), .m_gpu_arready(1'b1), .m_gpu_rdata(64'd0),
		.m_gpu_rid(4'd0), .m_gpu_rresp(2'b11), .m_gpu_rlast(1'b0), .m_gpu_rvalid(1'b0), .m_gpu_rready(),
		.m7_awaddr(), .m7_awprot(), .m7_awvalid(), .m7_awready(1'b1), .m7_wdata(), .m7_wstrb(), .m7_wvalid(), .m7_wready(1'b1),
		.m7_bresp(2'b11), .m7_bvalid(1'b0), .m7_bready(), .m7_araddr(), .m7_arprot(), .m7_arvalid(), .m7_arready(1'b1),
		.m7_rdata(32'd0), .m7_rresp(2'b11), .m7_rvalid(1'b0), .m7_rready(),
		.m8_awaddr(), .m8_awprot(), .m8_awvalid(), .m8_awready(1'b1), .m8_wdata(), .m8_wstrb(), .m8_wvalid(), .m8_wready(1'b1),
		.m8_bresp(2'b11), .m8_bvalid(1'b0), .m8_bready(), .m8_araddr(), .m8_arprot(), .m8_arvalid(), .m8_arready(1'b1),
		.m8_rdata(32'd0), .m8_rresp(2'b11), .m8_rvalid(1'b0), .m8_rready(),
		.m_pcie_mmio_awid(), .m_pcie_mmio_awaddr(), .m_pcie_mmio_awlen(), .m_pcie_mmio_awsize(),
		.m_pcie_mmio_awburst(), .m_pcie_mmio_awcache(), .m_pcie_mmio_awprot(), .m_pcie_mmio_awvalid(),
		.m_pcie_mmio_awready(1'b1), .m_pcie_mmio_wdata(), .m_pcie_mmio_wstrb(), .m_pcie_mmio_wlast(),
		.m_pcie_mmio_wvalid(), .m_pcie_mmio_wready(1'b1), .m_pcie_mmio_bid(8'd0), .m_pcie_mmio_bresp(2'b11),
		.m_pcie_mmio_bvalid(1'b0), .m_pcie_mmio_bready(), .m_pcie_mmio_arid(), .m_pcie_mmio_araddr(),
		.m_pcie_mmio_arlen(), .m_pcie_mmio_arsize(), .m_pcie_mmio_arburst(), .m_pcie_mmio_arcache(),
		.m_pcie_mmio_arprot(), .m_pcie_mmio_arvalid(), .m_pcie_mmio_arready(1'b1), .m_pcie_mmio_rid(8'd0),
		.m_pcie_mmio_rdata(128'd0), .m_pcie_mmio_rresp(2'b11), .m_pcie_mmio_rlast(1'b0),
		.m_pcie_mmio_rvalid(1'b0), .m_pcie_mmio_rready(),
		.mmio_w_fault_o(), .mmio_r_fault_o(), .w_drain_cap_o()
	);

	/* Simple DDR responder + hit monitor */
	integer ddr_aw_cnt = 0;
	integer ddr_ar_cnt = 0;
	reg [29:0] last_ddr_awaddr = 30'd0;
	reg [29:0] last_ddr_araddr = 30'd0;
	reg [1:0]  inj_bresp = 2'b00;
	reg [1:0]  inj_rresp = 2'b00;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			d_bvalid <= 1'b0;
			d_rvalid <= 1'b0;
		end else begin
			if (d_awvalid && d_awready) begin
				ddr_aw_cnt      <= ddr_aw_cnt + 1;
				last_ddr_awaddr <= d_awaddr;
				d_bid           <= d_awid;
			end
			if (d_wvalid && d_wready && d_wlast) begin
				d_bresp  <= inj_bresp;
				d_bvalid <= 1'b1;
			end else if (d_bvalid && d_bready) begin
				d_bvalid <= 1'b0;
			end
			if (d_arvalid && d_arready) begin
				ddr_ar_cnt      <= ddr_ar_cnt + 1;
				last_ddr_araddr <= d_araddr;
				d_rid           <= d_arid;
				d_rdata         <= {4{64'hCAFE_BABE_1234_5678}};
				d_rresp         <= inj_rresp;
				d_rlast         <= 1'b1;
				d_rvalid        <= 1'b1;
			end else if (d_rvalid && d_rready) begin
				d_rvalid <= 1'b0;
			end
		end
	end

	integer errs = 0;

	task do_wr;
		input [35:0] addr;
		input [3:0]  cache;
		input [7:0]  len;
		input [2:0]  size;
		input [1:0]  exp_resp;
		input integer exp_ddr_delta;
		integer b, before_cnt, to;
		begin
			before_cnt = ddr_aw_cnt;
			@(negedge clk);
			c_awid    = 8'h5A;
			c_awaddr  = addr;
			c_awlen   = len;
			c_awsize  = size;
			c_awburst = 2'b01;
			c_awcache = cache;
			c_awprot  = 3'd0;
			c_awvalid = 1'b1;
			to = 0;
			while (!(c_awvalid && c_awready)) begin
				@(posedge clk); to = to + 1;
				if (to > 200) begin $display("FAIL: AW timeout addr=%h", addr); errs = errs + 1; disable do_wr; end
			end
			@(posedge clk);
			@(negedge clk);
			c_awvalid = 1'b0;

			for (b = 0; b <= len; b = b + 1) begin
				c_wdata  = {4{32'hA5A5_0000 + b[31:0]}};
				c_wstrb  = 16'h00FF;
				c_wlast  = (b == len);
				c_wvalid = 1'b1;
				to = 0;
				while (!c_wready) begin
					@(posedge clk); to = to + 1;
					if (to > 200) begin $display("FAIL: W timeout addr=%h beat=%0d", addr, b); errs = errs + 1; disable do_wr; end
				end
				@(posedge clk);
				@(negedge clk);
			end
			c_wvalid = 1'b0;
			c_wlast  = 1'b0;
			c_bready = 1'b1;
			to = 0;
			while (!c_bvalid) begin
				@(posedge clk); to = to + 1;
				if (to > 200) begin $display("FAIL: B timeout addr=%h", addr); errs = errs + 1; disable do_wr; end
			end
			if (c_bresp !== exp_resp) begin
				$display("FAIL WR addr=%h cache=%b len=%0d: bresp=%b exp=%b", addr, cache, len, c_bresp, exp_resp);
				errs = errs + 1;
			end
			if ((ddr_aw_cnt - before_cnt) !== exp_ddr_delta) begin
				$display("FAIL WR addr=%h cache=%b: ddr_aw_delta=%0d exp=%0d", addr, cache, ddr_aw_cnt - before_cnt, exp_ddr_delta);
				errs = errs + 1;
			end
			@(posedge clk);
			@(negedge clk);
			c_bready = 1'b0;
		end
	endtask

	task do_rd;
		input [35:0] addr;
		input [3:0]  cache;
		input [7:0]  len;
		input [2:0]  size;
		input [1:0]  exp_resp;
		input integer exp_ddr_delta;
		integer b, before_cnt, to;
		begin
			before_cnt = ddr_ar_cnt;
			@(negedge clk);
			c_arid    = 8'h3C;
			c_araddr  = addr;
			c_arlen   = len;
			c_arsize  = size;
			c_arburst = 2'b01;
			c_arcache = cache;
			c_arprot  = 3'd0;
			c_arvalid = 1'b1;
			to = 0;
			while (!c_arready) begin
				@(posedge clk); to = to + 1;
				if (to > 200) begin $display("FAIL: AR timeout addr=%h", addr); errs = errs + 1; disable do_rd; end
			end
			@(posedge clk);
			@(negedge clk);
			c_arvalid = 1'b0;
			c_rready  = 1'b1;
			for (b = 0; b <= len; b = b + 1) begin
				to = 0;
				while (!c_rvalid) begin
					@(posedge clk); to = to + 1;
					if (to > 200) begin $display("FAIL: R timeout addr=%h beat=%0d", addr, b); errs = errs + 1; disable do_rd; end
				end
				if (c_rresp !== exp_resp) begin
					$display("FAIL RD addr=%h cache=%b beat=%0d: rresp=%b exp=%b", addr, cache, b, c_rresp, exp_resp);
					errs = errs + 1;
				end
				if (c_rlast !== (b == len)) begin
					$display("FAIL RD addr=%h beat=%0d: rlast=%b exp=%b", addr, b, c_rlast, (b == len));
					errs = errs + 1;
				end
				@(posedge clk);
			end
			@(negedge clk);
			c_rready = 1'b0;
			if ((ddr_ar_cnt - before_cnt) !== exp_ddr_delta) begin
				$display("FAIL RD addr=%h cache=%b: ddr_ar_delta=%0d exp=%0d", addr, cache, ddr_ar_cnt - before_cnt, exp_ddr_delta);
				errs = errs + 1;
			end
		end
	endtask

	initial begin
		rst_n = 1'b0;
		repeat (6) @(posedge clk);
		rst_n = 1'b1;
		repeat (4) @(posedge clk);

		/* 1. Alias window with AxCACHE == 4'b0000 -> reaches DDR with [29:0] preserved */
		do_wr(36'h8_4012_3400, 4'b0000, 8'd0, 3'd3, 2'b00, 1);
		if (last_ddr_awaddr !== 30'h0012_3400) begin
			$display("FAIL: awaddr rewrite got=%h exp=00123400", last_ddr_awaddr);
			errs = errs + 1;
		end
		do_rd(36'h8_4012_3400, 4'b0000, 8'd0, 3'd3, 2'b00, 1);
		if (last_ddr_araddr !== 30'h0012_3400) begin
			$display("FAIL: araddr rewrite got=%h exp=00123400", last_ddr_araddr);
			errs = errs + 1;
		end

		/* 2. Alias window with AxCACHE != 4'b0000 -> DECERR (all beats, no DDR hit, no stall) */
		do_wr(36'h8_4012_3400, 4'b0011, 8'd0, 3'd3, 2'b11, 0);
		do_wr(36'h8_4012_3400, 4'b0011, 8'd3, 3'd4, 2'b11, 0);
		do_wr(36'h8_4012_3400, 4'b1111, 8'd0, 3'd2, 2'b11, 0);
		do_rd(36'h8_4012_3400, 4'b0011, 8'd0, 3'd3, 2'b11, 0);
		do_rd(36'h8_4012_3400, 4'b0011, 8'd3, 3'd4, 2'b11, 0);
		do_rd(36'h8_4012_3400, 4'b0001, 8'd0, 3'd2, 2'b11, 0);

		/* 3. All 6 single-bit-flipped neighbors of [35:30]==6'b10_0001 -> DECERR */
		do_wr(36'h0_4000_0000, 4'b0000, 8'd0, 3'd3, 2'b11, 0); /* 6'b00_0001 */
		do_wr(36'hC_4000_0000, 4'b0000, 8'd0, 3'd3, 2'b11, 0); /* 6'b11_0001 */
		do_wr(36'hA_4000_0000, 4'b0000, 8'd0, 3'd3, 2'b11, 0); /* 6'b10_1001 */
		do_wr(36'h9_4000_0000, 4'b0000, 8'd0, 3'd3, 2'b11, 0); /* 6'b10_0101 */
		do_wr(36'h8_C000_0000, 4'b0000, 8'd0, 3'd3, 2'b11, 0); /* 6'b10_0011 */
		do_wr(36'h8_0000_0000, 4'b0000, 8'd0, 3'd3, 2'b11, 0); /* 6'b10_0000 */
		do_rd(36'h0_4000_0000, 4'b0000, 8'd0, 3'd3, 2'b11, 0);
		do_rd(36'hC_4000_0000, 4'b0000, 8'd0, 3'd3, 2'b11, 0);
		do_rd(36'hA_4000_0000, 4'b0000, 8'd0, 3'd3, 2'b11, 0);
		do_rd(36'h9_4000_0000, 4'b0000, 8'd0, 3'd3, 2'b11, 0);
		do_rd(36'h8_C000_0000, 4'b0000, 8'd0, 3'd3, 2'b11, 0);
		do_rd(36'h8_0000_0000, 4'b0000, 8'd0, 3'd3, 2'b11, 0);

		/* 4. DDR SLVERR & DECERR propagation on alias window */
		inj_bresp = 2'b10; inj_rresp = 2'b10;
		do_wr(36'h8_7FFF_FFF8, 4'b0000, 8'd0, 3'd3, 2'b10, 1);
		do_rd(36'h8_7FFF_FFF8, 4'b0000, 8'd0, 3'd3, 2'b10, 1);
		inj_bresp = 2'b11; inj_rresp = 2'b11;
		do_wr(36'h8_4000_0000, 4'b0000, 8'd0, 3'd3, 2'b11, 1);
		do_rd(36'h8_4000_0000, 4'b0000, 8'd0, 3'd3, 2'b11, 1);

		if (errs == 0)
			$display("PASS mp_ddr_alias_xbar_tb");
		else
			$display("FAIL mp_ddr_alias_xbar_tb errs=%0d", errs);
		$finish;
	end
endmodule

`default_nettype wire
