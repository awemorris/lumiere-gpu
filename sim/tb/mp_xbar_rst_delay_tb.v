/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 * sim-sources: rtl/soc/mp1/axi/mp_soc_xbar.v
 */

`timescale 1ns / 1ps

module mp_xbar_rst_delay_tb;
	reg clk = 0;
	always #5 clk = ~clk;
	reg rst_n = 0;

	reg          gpu_rst_i  = 1'b1;
	reg          pcie_rst_i = 1'b1;

	reg  [7:0]   c_arid = 8'd0;
	reg  [35:0]  c_araddr = 36'd0;
	reg          c_arvalid = 1'b0;
	wire         c_arready, c_rlast, c_rvalid;
	wire [7:0]   c_rid;
	wire [127:0] c_rdata;
	wire [1:0]   c_rresp;

	wire         m_gpu_arvalid, m_gpu_rready;
	reg          m_gpu_rvalid = 1'b0;
	wire         m_pcie_arvalid, m_pcie_rready;
	reg          m_pcie_rvalid = 1'b0;

	/* verilator lint_off PINMISSING */
	mp_soc_xbar #(
		.A_W             (36),
		.HAS_SLAVE_RST_IN(1),
		.ENABLE_PCIERP   (1),
		.PCIE_ERR_SLVERR (0)
	) dut (
		.clk(clk), .rst_n(rst_n),
		.gpu_in_rst_i(gpu_rst_i), .sdio_in_rst_i(1'b0), .eth_in_rst_i(1'b0), .pcie_in_rst_i(pcie_rst_i),
		.s_cpu_awid(8'd0), .s_cpu_awaddr(36'd0), .s_cpu_awlen(8'd0),
		.s_cpu_awsize(3'd2), .s_cpu_awburst(2'b01), .s_cpu_awcache(4'd0), .s_cpu_awprot(3'd0),
		.s_cpu_awvalid(1'b0), .s_cpu_wdata(128'd0), .s_cpu_wstrb(16'd0), .s_cpu_wlast(1'b0),
		.s_cpu_wvalid(1'b0), .s_cpu_bready(1'b1),
		.s_cpu_arid(c_arid), .s_cpu_araddr(c_araddr), .s_cpu_arlen(8'd0),
		.s_cpu_arsize(3'd2), .s_cpu_arburst(2'b01), .s_cpu_arcache(4'd0), .s_cpu_arprot(3'd0),
		.s_cpu_arvalid(c_arvalid), .s_cpu_arready(c_arready),
		.s_cpu_rid(c_rid), .s_cpu_rdata(c_rdata), .s_cpu_rresp(c_rresp),
		.s_cpu_rlast(c_rlast), .s_cpu_rvalid(c_rvalid), .s_cpu_rready(1'b1),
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
		.m_gpu_awready(1'b1), .m_gpu_wready(1'b1), .m_gpu_bid(4'd0), .m_gpu_bresp(2'b00), .m_gpu_bvalid(1'b0),
		.m_gpu_arvalid(m_gpu_arvalid), .m_gpu_arready(1'b1), .m_gpu_rid(4'd0),
		.m_gpu_rdata(64'hCAFE_0000_1234_5678), .m_gpu_rresp(2'b00), .m_gpu_rlast(1'b1),
		.m_gpu_rvalid(m_gpu_rvalid), .m_gpu_rready(m_gpu_rready),
		.m7_awready(1'b0), .m7_wready(1'b0), .m7_bresp(2'b00), .m7_bvalid(1'b0), .m7_arready(1'b0), .m7_rdata(32'd0), .m7_rresp(2'b00), .m7_rvalid(1'b0),
		.m8_awready(1'b0), .m8_wready(1'b0), .m8_bresp(2'b00), .m8_bvalid(1'b0), .m8_arready(1'b0), .m8_rdata(32'd0), .m8_rresp(2'b00), .m8_rvalid(1'b0),
		.m_pcie_mmio_awready(1'b1), .m_pcie_mmio_wready(1'b1), .m_pcie_mmio_bid(8'd0), .m_pcie_mmio_bresp(2'b00), .m_pcie_mmio_bvalid(1'b0),
		.m_pcie_mmio_arvalid(m_pcie_arvalid), .m_pcie_mmio_arready(1'b1), .m_pcie_mmio_rid(8'h22),
		.m_pcie_mmio_rdata(128'hA5A5_5A5A_1122_3344_5566_7788_99AA_BBCC), .m_pcie_mmio_rresp(2'b00),
		.m_pcie_mmio_rlast(1'b1), .m_pcie_mmio_rvalid(m_pcie_rvalid), .m_pcie_mmio_rready(m_pcie_rready)
	);
	/* verilator lint_on PINMISSING */

	/* Simple 1-cycle slave responders for GPU BAR0 and PCIe MMIO */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			m_gpu_rvalid  <= 1'b0;
			m_pcie_rvalid <= 1'b0;
		end else begin
			if (m_gpu_arvalid) m_gpu_rvalid <= 1'b1;
			else if (m_gpu_rvalid && m_gpu_rready) m_gpu_rvalid <= 1'b0;

			if (m_pcie_arvalid) m_pcie_rvalid <= 1'b1;
			else if (m_pcie_rvalid && m_pcie_rready) m_pcie_rvalid <= 1'b0;
		end
	end

	integer errs = 0;
	integer gpu_seen, pcie_seen;

	always @(posedge clk) begin
		if (!rst_n) begin
			gpu_seen  <= 0;
			pcie_seen <= 0;
		end else begin
			if (m_gpu_arvalid)  gpu_seen  <= gpu_seen + 1;
			if (m_pcie_arvalid) pcie_seen <= pcie_seen + 1;
		end
	end

	task do_rd;
		input  [35:0]  addr;
		input  [7:0]   id;
		output [1:0]   resp;
		output [127:0] data;
		integer wd;
		begin
			@(negedge clk);
			c_araddr  = addr;
			c_arid    = id;
			c_arvalid = 1'b1;
			wd = 0;
			@(posedge clk);
			while (!c_arready && wd < 50) begin @(posedge clk); wd = wd + 1; end
			@(negedge clk);
			c_arvalid = 1'b0;
			wd = 0;
			while (!c_rvalid && wd < 50) begin @(posedge clk); wd = wd + 1; end
			resp = c_rresp;
			data = c_rdata;
		end
	endtask

	reg [1:0]   got_resp;
	reg [127:0] got_data;

	initial begin
		rst_n = 0;
		gpu_rst_i = 1'b1;
		pcie_rst_i = 1'b1;
		repeat (4) @(posedge clk);
		rst_n = 1;
		repeat (2) @(posedge clk);

		/* 1. Release pcie_rst_i, immediately issue PCIe MMIO read: must still be gated */
		@(negedge clk);
		pcie_rst_i = 1'b0;
		do_rd(36'h0_4000_0000, 8'h22, got_resp, got_data);
		if (pcie_seen != 0 || got_resp !== 2'b00 || got_data !== {4{32'hFFFF_FFFF}}) begin
			$display("FAIL pcie immediate-after-release pcie_seen=%0d resp=%b data=%h", pcie_seen, got_resp, got_data);
			errs = errs + 1;
		end

		/* 2. Wait for 4-cycle delay to complete, then PCIe MMIO read must reach slave */
		repeat (5) @(posedge clk);
		do_rd(36'h0_4000_0000, 8'h22, got_resp, got_data);
		if (pcie_seen != 1 || got_resp !== 2'b00 || got_data !== 128'hA5A5_5A5A_1122_3344_5566_7788_99AA_BBCC) begin
			$display("FAIL pcie after-delay pcie_seen=%0d resp=%b data=%h", pcie_seen, got_resp, got_data);
			errs = errs + 1;
		end

		/* 3. Re-assert pcie_rst_i: gating must be immediate (0 cycles) */
		@(negedge clk);
		pcie_rst_i = 1'b1;
		do_rd(36'h0_4000_0000, 8'h22, got_resp, got_data);
		if (pcie_seen != 1 || got_resp !== 2'b00 || got_data !== {4{32'hFFFF_FFFF}}) begin
			$display("FAIL pcie immediate-reassert pcie_seen=%0d resp=%b data=%h", pcie_seen, got_resp, got_data);
			errs = errs + 1;
		end

		/* 4. Release gpu_rst_i, immediately issue GPU BAR0 read: must still be gated (SLVERR) */
		@(negedge clk);
		gpu_rst_i = 1'b0;
		do_rd(36'h0_2000_0000, 8'h11, got_resp, got_data);
		if (gpu_seen != 0 || got_resp !== 2'b10) begin
			$display("FAIL gpu immediate-after-release gpu_seen=%0d resp=%b", gpu_seen, got_resp);
			errs = errs + 1;
		end

		/* 5. Wait for 4-cycle delay to complete, then GPU BAR0 read must reach slave */
		repeat (5) @(posedge clk);
		do_rd(36'h0_2000_0000, 8'h11, got_resp, got_data);
		if (gpu_seen != 1 || got_resp !== 2'b00 || got_data[31:0] !== 32'h1234_5678) begin
			$display("FAIL gpu after-delay gpu_seen=%0d resp=%b data=%h", gpu_seen, got_resp, got_data[31:0]);
			errs = errs + 1;
		end

		if (errs == 0)
			$display("PASS mp_xbar_rst_delay");
		else
			$display("FAIL mp_xbar_rst_delay (%0d errors)", errs);
		$finish;
	end
endmodule
