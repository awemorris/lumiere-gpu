/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 * sim-sources: rtl/soc/mp1/axi/mp_soc_xbar.v
 */

`timescale 1ns / 1ps

module mp_mmio_demux_pcie_err_tb;
	reg clk = 0;
	always #5 clk = ~clk;
	reg rst_n = 0;

	/* DUT 0: PCIE_ERR_SLVERR = 0 (OKAY + 32'hFFFF_FFFF on M7/M8 rst/timeout) */
	reg  [8:0]  srst0 = 9'd0;
	reg  [35:0] s0_awaddr = 36'd0, s0_araddr = 36'd0;
	reg         s0_awvalid = 0, s0_wvalid = 0, s0_arvalid = 0;
	reg  [31:0] s0_wdata = 32'd0;
	reg  [3:0]  s0_wstrb = 4'hF;
	wire        s0_awready, s0_wready, s0_bvalid, s0_arready, s0_rvalid;
	wire [1:0]  s0_bresp, s0_rresp;
	wire [31:0] s0_rdata;

	/* DUT 1: PCIE_ERR_SLVERR = 1 (SLVERR + 32'hDEAD_BEEF on M7/M8 rst/timeout) */
	reg  [8:0]  srst1 = 9'd0;
	reg  [35:0] s1_awaddr = 36'd0, s1_araddr = 36'd0;
	reg         s1_awvalid = 0, s1_wvalid = 0, s1_arvalid = 0;
	reg  [31:0] s1_wdata = 32'd0;
	reg  [3:0]  s1_wstrb = 4'hF;
	wire        s1_awready, s1_wready, s1_bvalid, s1_arready, s1_rvalid;
	wire [1:0]  s1_bresp, s1_rresp;
	wire [31:0] s1_rdata;

	/* M7/M8 slave handshake controls:
	 *   M7: never accepts AW/W/AR (FWD timeout)
	 *   M8: accepts AW/W/AR; returns B/R only when m8_resp_en=1 */
	reg m8_accept  = 1'b1;
	reg m8_resp_en = 1'b0;

	/* Unused slave outputs */
	wire [14:0] d0_m0_aw, d0_m0_ar, d0_m1_aw, d0_m1_ar;
	wire [11:0] d0_m2_aw, d0_m2_ar;
	wire [15:0] d0_m3_aw, d0_m3_ar, d0_m4_aw, d0_m4_ar, d0_m5_aw, d0_m5_ar, d0_m7_aw, d0_m7_ar;
	wire [19:0] d0_m6_aw, d0_m6_ar;
	wire [27:0] d0_m8_aw, d0_m8_ar;
	wire [2:0]  d0_p0, d0_p1, d0_p2, d0_p3, d0_p4, d0_p5, d0_p6, d0_p7, d0_p8;
	wire [2:0]  d0_rp0, d0_rp1, d0_rp2, d0_rp3, d0_rp4, d0_rp5, d0_rp6, d0_rp7, d0_rp8;
	wire [31:0] d0_w0, d0_w1, d0_w2, d0_w3, d0_w4, d0_w5, d0_w6, d0_w7, d0_w8;
	wire [3:0]  d0_ws0, d0_ws1, d0_ws2, d0_ws3, d0_ws4, d0_ws5, d0_ws6, d0_ws7, d0_ws8;
	wire        d0_awv0, d0_awv1, d0_awv2, d0_awv3, d0_awv4, d0_awv5, d0_awv6, d0_awv7, d0_awv8;
	wire        d0_wv0, d0_wv1, d0_wv2, d0_wv3, d0_wv4, d0_wv5, d0_wv6, d0_wv7, d0_wv8;
	wire        d0_br0, d0_br1, d0_br2, d0_br3, d0_br4, d0_br5, d0_br6, d0_br7, d0_br8;
	wire        d0_arv0, d0_arv1, d0_arv2, d0_arv3, d0_arv4, d0_arv5, d0_arv6, d0_arv7, d0_arv8;
	wire        d0_rr0, d0_rr1, d0_rr2, d0_rr3, d0_rr4, d0_rr5, d0_rr6, d0_rr7, d0_rr8;

	mp_mmio_demux #(
		.A_W              (36),
		.MMIO_TIMEOUT     (22'd16),
		.PCIE_MMIO_TIMEOUT(22'd24),
		.HAS_SLAVE_RST_IN (1),
		.ENABLE_PCIERP    (1),
		.PCIE_ERR_SLVERR  (0)
	) dut_okay (
		.clk(clk), .rst_n(rst_n),
		.slave_in_rst_i(srst0),
		.s_awaddr(s0_awaddr), .s_awprot(3'd0), .s_awvalid(s0_awvalid), .s_awready(s0_awready),
		.s_wdata(s0_wdata), .s_wstrb(s0_wstrb), .s_wvalid(s0_wvalid), .s_wready(s0_wready),
		.s_bresp(s0_bresp), .s_bvalid(s0_bvalid), .s_bready(1'b1),
		.s_araddr(s0_araddr), .s_arprot(3'd0), .s_arvalid(s0_arvalid), .s_arready(s0_arready),
		.s_rdata(s0_rdata), .s_rresp(s0_rresp), .s_rvalid(s0_rvalid), .s_rready(1'b1),

		.m0_awaddr(d0_m0_aw), .m0_awprot(d0_p0), .m0_awvalid(d0_awv0), .m0_awready(1'b0),
		.m0_wdata(d0_w0), .m0_wstrb(d0_ws0), .m0_wvalid(d0_wv0), .m0_wready(1'b0),
		.m0_bresp(2'b00), .m0_bvalid(1'b0), .m0_bready(d0_br0),
		.m0_araddr(d0_m0_ar), .m0_arprot(d0_rp0), .m0_arvalid(d0_arv0), .m0_arready(1'b0),
		.m0_rdata(32'd0), .m0_rresp(2'b00), .m0_rvalid(1'b0), .m0_rready(d0_rr0),

		.m1_awaddr(d0_m1_aw), .m1_awprot(d0_p1), .m1_awvalid(d0_awv1), .m1_awready(1'b0),
		.m1_wdata(d0_w1), .m1_wstrb(d0_ws1), .m1_wvalid(d0_wv1), .m1_wready(1'b0),
		.m1_bresp(2'b00), .m1_bvalid(1'b0), .m1_bready(d0_br1),
		.m1_araddr(d0_m1_ar), .m1_arprot(d0_rp1), .m1_arvalid(d0_arv1), .m1_arready(1'b0),
		.m1_rdata(32'd0), .m1_rresp(2'b00), .m1_rvalid(1'b0), .m1_rready(d0_rr1),

		.m2_awaddr(d0_m2_aw), .m2_awprot(d0_p2), .m2_awvalid(d0_awv2), .m2_awready(1'b0),
		.m2_wdata(d0_w2), .m2_wstrb(d0_ws2), .m2_wvalid(d0_wv2), .m2_wready(1'b0),
		.m2_bresp(2'b00), .m2_bvalid(1'b0), .m2_bready(d0_br2),
		.m2_araddr(d0_m2_ar), .m2_arprot(d0_rp2), .m2_arvalid(d0_arv2), .m2_arready(1'b0),
		.m2_rdata(32'd0), .m2_rresp(2'b00), .m2_rvalid(1'b0), .m2_rready(d0_rr2),

		.m3_awaddr(d0_m3_aw), .m3_awprot(d0_p3), .m3_awvalid(d0_awv3), .m3_awready(1'b0),
		.m3_wdata(d0_w3), .m3_wstrb(d0_ws3), .m3_wvalid(d0_wv3), .m3_wready(1'b0),
		.m3_bresp(2'b00), .m3_bvalid(1'b0), .m3_bready(d0_br3),
		.m3_araddr(d0_m3_ar), .m3_arprot(d0_rp3), .m3_arvalid(d0_arv3), .m3_arready(1'b0),
		.m3_rdata(32'd0), .m3_rresp(2'b00), .m3_rvalid(1'b0), .m3_rready(d0_rr3),

		.m4_awaddr(d0_m4_aw), .m4_awprot(d0_p4), .m4_awvalid(d0_awv4), .m4_awready(1'b0),
		.m4_wdata(d0_w4), .m4_wstrb(d0_ws4), .m4_wvalid(d0_wv4), .m4_wready(1'b0),
		.m4_bresp(2'b00), .m4_bvalid(1'b0), .m4_bready(d0_br4),
		.m4_araddr(d0_m4_ar), .m4_arprot(d0_rp4), .m4_arvalid(d0_arv4), .m4_arready(1'b0),
		.m4_rdata(32'd0), .m4_rresp(2'b00), .m4_rvalid(1'b0), .m4_rready(d0_rr4),

		.m5_awaddr(d0_m5_aw), .m5_awprot(d0_p5), .m5_awvalid(d0_awv5), .m5_awready(1'b0),
		.m5_wdata(d0_w5), .m5_wstrb(d0_ws5), .m5_wvalid(d0_wv5), .m5_wready(1'b0),
		.m5_bresp(2'b00), .m5_bvalid(1'b0), .m5_bready(d0_br5),
		.m5_araddr(d0_m5_ar), .m5_arprot(d0_rp5), .m5_arvalid(d0_arv5), .m5_arready(1'b0),
		.m5_rdata(32'd0), .m5_rresp(2'b00), .m5_rvalid(1'b0), .m5_rready(d0_rr5),

		.m6_awaddr(d0_m6_aw), .m6_awprot(d0_p6), .m6_awvalid(d0_awv6), .m6_awready(1'b0),
		.m6_wdata(d0_w6), .m6_wstrb(d0_ws6), .m6_wvalid(d0_wv6), .m6_wready(1'b0),
		.m6_bresp(2'b00), .m6_bvalid(1'b0), .m6_bready(d0_br6),
		.m6_araddr(d0_m6_ar), .m6_arprot(d0_rp6), .m6_arvalid(d0_arv6), .m6_arready(1'b0),
		.m6_rdata(32'd0), .m6_rresp(2'b00), .m6_rvalid(1'b0), .m6_rready(d0_rr6),

		.m7_awaddr(d0_m7_aw), .m7_awprot(d0_p7), .m7_awvalid(d0_awv7), .m7_awready(1'b0),
		.m7_wdata(d0_w7), .m7_wstrb(d0_ws7), .m7_wvalid(d0_wv7), .m7_wready(1'b0),
		.m7_bresp(2'b00), .m7_bvalid(1'b0), .m7_bready(d0_br7),
		.m7_araddr(d0_m7_ar), .m7_arprot(d0_rp7), .m7_arvalid(d0_arv7), .m7_arready(1'b0),
		.m7_rdata(32'd0), .m7_rresp(2'b00), .m7_rvalid(1'b0), .m7_rready(d0_rr7),

		.m8_awaddr(d0_m8_aw), .m8_awprot(d0_p8), .m8_awvalid(d0_awv8), .m8_awready(m8_accept),
		.m8_wdata(d0_w8), .m8_wstrb(d0_ws8), .m8_wvalid(d0_wv8), .m8_wready(m8_accept),
		.m8_bresp(2'b00), .m8_bvalid(m8_resp_en), .m8_bready(d0_br8),
		.m8_araddr(d0_m8_ar), .m8_arprot(d0_rp8), .m8_arvalid(d0_arv8), .m8_arready(m8_accept),
		.m8_rdata(32'hCAFE_BABE), .m8_rresp(2'b00), .m8_rvalid(m8_resp_en), .m8_rready(d0_rr8)
	);

	wire [14:0] d1_m0_aw, d1_m0_ar, d1_m1_aw, d1_m1_ar;
	wire [11:0] d1_m2_aw, d1_m2_ar;
	wire [15:0] d1_m3_aw, d1_m3_ar, d1_m4_aw, d1_m4_ar, d1_m5_aw, d1_m5_ar, d1_m7_aw, d1_m7_ar;
	wire [19:0] d1_m6_aw, d1_m6_ar;
	wire [27:0] d1_m8_aw, d1_m8_ar;
	wire [2:0]  d1_p0, d1_p1, d1_p2, d1_p3, d1_p4, d1_p5, d1_p6, d1_p7, d1_p8;
	wire [2:0]  d1_rp0, d1_rp1, d1_rp2, d1_rp3, d1_rp4, d1_rp5, d1_rp6, d1_rp7, d1_rp8;
	wire [31:0] d1_w0, d1_w1, d1_w2, d1_w3, d1_w4, d1_w5, d1_w6, d1_w7, d1_w8;
	wire [3:0]  d1_ws0, d1_ws1, d1_ws2, d1_ws3, d1_ws4, d1_ws5, d1_ws6, d1_ws7, d1_ws8;
	wire        d1_awv0, d1_awv1, d1_awv2, d1_awv3, d1_awv4, d1_awv5, d1_awv6, d1_awv7, d1_awv8;
	wire        d1_wv0, d1_wv1, d1_wv2, d1_wv3, d1_wv4, d1_wv5, d1_wv6, d1_wv7, d1_wv8;
	wire        d1_br0, d1_br1, d1_br2, d1_br3, d1_br4, d1_br5, d1_br6, d1_br7, d1_br8;
	wire        d1_arv0, d1_arv1, d1_arv2, d1_arv3, d1_arv4, d1_arv5, d1_arv6, d1_arv7, d1_arv8;
	wire        d1_rr0, d1_rr1, d1_rr2, d1_rr3, d1_rr4, d1_rr5, d1_rr6, d1_rr7, d1_rr8;

	mp_mmio_demux #(
		.A_W              (36),
		.MMIO_TIMEOUT     (22'd16),
		.PCIE_MMIO_TIMEOUT(22'd24),
		.HAS_SLAVE_RST_IN (1),
		.ENABLE_PCIERP    (1),
		.PCIE_ERR_SLVERR  (1)
	) dut_slverr (
		.clk(clk), .rst_n(rst_n),
		.slave_in_rst_i(srst1),
		.s_awaddr(s1_awaddr), .s_awprot(3'd0), .s_awvalid(s1_awvalid), .s_awready(s1_awready),
		.s_wdata(s1_wdata), .s_wstrb(s1_wstrb), .s_wvalid(s1_wvalid), .s_wready(s1_wready),
		.s_bresp(s1_bresp), .s_bvalid(s1_bvalid), .s_bready(1'b1),
		.s_araddr(s1_araddr), .s_arprot(3'd0), .s_arvalid(s1_arvalid), .s_arready(s1_arready),
		.s_rdata(s1_rdata), .s_rresp(s1_rresp), .s_rvalid(s1_rvalid), .s_rready(1'b1),

		.m0_awaddr(d1_m0_aw), .m0_awprot(d1_p0), .m0_awvalid(d1_awv0), .m0_awready(1'b0),
		.m0_wdata(d1_w0), .m0_wstrb(d1_ws0), .m0_wvalid(d1_wv0), .m0_wready(1'b0),
		.m0_bresp(2'b00), .m0_bvalid(1'b0), .m0_bready(d1_br0),
		.m0_araddr(d1_m0_ar), .m0_arprot(d1_rp0), .m0_arvalid(d1_arv0), .m0_arready(1'b0),
		.m0_rdata(32'd0), .m0_rresp(2'b00), .m0_rvalid(1'b0), .m0_rready(d1_rr0),

		.m1_awaddr(d1_m1_aw), .m1_awprot(d1_p1), .m1_awvalid(d1_awv1), .m1_awready(1'b0),
		.m1_wdata(d1_w1), .m1_wstrb(d1_ws1), .m1_wvalid(d1_wv1), .m1_wready(1'b0),
		.m1_bresp(2'b00), .m1_bvalid(1'b0), .m1_bready(d1_br1),
		.m1_araddr(d1_m1_ar), .m1_arprot(d1_rp1), .m1_arvalid(d1_arv1), .m1_arready(1'b0),
		.m1_rdata(32'd0), .m1_rresp(2'b00), .m1_rvalid(1'b0), .m1_rready(d1_rr1),

		.m2_awaddr(d1_m2_aw), .m2_awprot(d1_p2), .m2_awvalid(d1_awv2), .m2_awready(1'b0),
		.m2_wdata(d1_w2), .m2_wstrb(d1_ws2), .m2_wvalid(d1_wv2), .m2_wready(1'b0),
		.m2_bresp(2'b00), .m2_bvalid(1'b0), .m2_bready(d1_br2),
		.m2_araddr(d1_m2_ar), .m2_arprot(d1_rp2), .m2_arvalid(d1_arv2), .m2_arready(1'b0),
		.m2_rdata(32'd0), .m2_rresp(2'b00), .m2_rvalid(1'b0), .m2_rready(d1_rr2),

		.m3_awaddr(d1_m3_aw), .m3_awprot(d1_p3), .m3_awvalid(d1_awv3), .m3_awready(1'b0),
		.m3_wdata(d1_w3), .m3_wstrb(d1_ws3), .m3_wvalid(d1_wv3), .m3_wready(1'b0),
		.m3_bresp(2'b00), .m3_bvalid(1'b0), .m3_bready(d1_br3),
		.m3_araddr(d1_m3_ar), .m3_arprot(d1_rp3), .m3_arvalid(d1_arv3), .m3_arready(1'b0),
		.m3_rdata(32'd0), .m3_rresp(2'b00), .m3_rvalid(1'b0), .m3_rready(d1_rr3),

		.m4_awaddr(d1_m4_aw), .m4_awprot(d1_p4), .m4_awvalid(d1_awv4), .m4_awready(1'b0),
		.m4_wdata(d1_w4), .m4_wstrb(d1_ws4), .m4_wvalid(d1_wv4), .m4_wready(1'b0),
		.m4_bresp(2'b00), .m4_bvalid(1'b0), .m4_bready(d1_br4),
		.m4_araddr(d1_m4_ar), .m4_arprot(d1_rp4), .m4_arvalid(d1_arv4), .m4_arready(1'b0),
		.m4_rdata(32'd0), .m4_rresp(2'b00), .m4_rvalid(1'b0), .m4_rready(d1_rr4),

		.m5_awaddr(d1_m5_aw), .m5_awprot(d1_p5), .m5_awvalid(d1_awv5), .m5_awready(1'b0),
		.m5_wdata(d1_w5), .m5_wstrb(d1_ws5), .m5_wvalid(d1_wv5), .m5_wready(1'b0),
		.m5_bresp(2'b00), .m5_bvalid(1'b0), .m5_bready(d1_br5),
		.m5_araddr(d1_m5_ar), .m5_arprot(d1_rp5), .m5_arvalid(d1_arv5), .m5_arready(1'b0),
		.m5_rdata(32'd0), .m5_rresp(2'b00), .m5_rvalid(1'b0), .m5_rready(d1_rr5),

		.m6_awaddr(d1_m6_aw), .m6_awprot(d1_p6), .m6_awvalid(d1_awv6), .m6_awready(1'b0),
		.m6_wdata(d1_w6), .m6_wstrb(d1_ws6), .m6_wvalid(d1_wv6), .m6_wready(1'b0),
		.m6_bresp(2'b00), .m6_bvalid(1'b0), .m6_bready(d1_br6),
		.m6_araddr(d1_m6_ar), .m6_arprot(d1_rp6), .m6_arvalid(d1_arv6), .m6_arready(1'b0),
		.m6_rdata(32'd0), .m6_rresp(2'b00), .m6_rvalid(1'b0), .m6_rready(d1_rr6),

		.m7_awaddr(d1_m7_aw), .m7_awprot(d1_p7), .m7_awvalid(d1_awv7), .m7_awready(1'b0),
		.m7_wdata(d1_w7), .m7_wstrb(d1_ws7), .m7_wvalid(d1_wv7), .m7_wready(1'b0),
		.m7_bresp(2'b00), .m7_bvalid(1'b0), .m7_bready(d1_br7),
		.m7_araddr(d1_m7_ar), .m7_arprot(d1_rp7), .m7_arvalid(d1_arv7), .m7_arready(1'b0),
		.m7_rdata(32'd0), .m7_rresp(2'b00), .m7_rvalid(1'b0), .m7_rready(d1_rr7),

		.m8_awaddr(d1_m8_aw), .m8_awprot(d1_p8), .m8_awvalid(d1_awv8), .m8_awready(m8_accept),
		.m8_wdata(d1_w8), .m8_wstrb(d1_ws8), .m8_wvalid(d1_wv8), .m8_wready(m8_accept),
		.m8_bresp(2'b00), .m8_bvalid(m8_resp_en), .m8_bready(d1_br8),
		.m8_araddr(d1_m8_ar), .m8_arprot(d1_rp8), .m8_arvalid(d1_arv8), .m8_arready(m8_accept),
		.m8_rdata(32'hCAFE_BABE), .m8_rresp(2'b00), .m8_rvalid(m8_resp_en), .m8_rready(d1_rr8)
	);

	integer errs = 0;

	task do_rd0(input [35:0] addr, output [31:0] rdata, output [1:0] rresp, output integer cyc);
		begin
			cyc = 0;
			@(negedge clk);
			s0_araddr  = addr;
			s0_arvalid = 1'b1;
			@(posedge clk);
			while (!s0_arready) @(posedge clk);
			@(negedge clk);
			s0_arvalid = 1'b0;
			@(posedge clk);
			cyc = cyc + 1;
			while (!s0_rvalid) begin
				@(posedge clk);
				cyc = cyc + 1;
			end
			rdata = s0_rdata;
			rresp = s0_rresp;
			@(negedge clk);
		end
	endtask

	task do_wr0(input [35:0] addr, input [31:0] wdata, output [1:0] bresp, output integer cyc);
		begin
			cyc = 0;
			@(negedge clk);
			s0_awaddr  = addr;
			s0_awvalid = 1'b1;
			s0_wdata   = wdata;
			s0_wvalid  = 1'b1;
			@(posedge clk);
			while (!(s0_awready && s0_wready)) @(posedge clk);
			@(negedge clk);
			s0_awvalid = 1'b0;
			s0_wvalid  = 1'b0;
			@(posedge clk);
			cyc = cyc + 1;
			while (!s0_bvalid) begin
				@(posedge clk);
				cyc = cyc + 1;
			end
			bresp = s0_bresp;
			@(negedge clk);
		end
	endtask

	task do_rd1(input [35:0] addr, output [31:0] rdata, output [1:0] rresp, output integer cyc);
		begin
			cyc = 0;
			@(negedge clk);
			s1_araddr  = addr;
			s1_arvalid = 1'b1;
			@(posedge clk);
			while (!s1_arready) @(posedge clk);
			@(negedge clk);
			s1_arvalid = 1'b0;
			@(posedge clk);
			cyc = cyc + 1;
			while (!s1_rvalid) begin
				@(posedge clk);
				cyc = cyc + 1;
			end
			rdata = s1_rdata;
			rresp = s1_rresp;
			@(negedge clk);
		end
	endtask

	task do_wr1(input [35:0] addr, input [31:0] wdata, output [1:0] bresp, output integer cyc);
		begin
			cyc = 0;
			@(negedge clk);
			s1_awaddr  = addr;
			s1_awvalid = 1'b1;
			s1_wdata   = wdata;
			s1_wvalid  = 1'b1;
			@(posedge clk);
			while (!(s1_awready && s1_wready)) @(posedge clk);
			@(negedge clk);
			s1_awvalid = 1'b0;
			s1_wvalid  = 1'b0;
			@(posedge clk);
			cyc = cyc + 1;
			while (!s1_bvalid) begin
				@(posedge clk);
				cyc = cyc + 1;
			end
			bresp = s1_bresp;
			@(negedge clk);
		end
	endtask

	reg [31:0] rd;
	reg [1:0]  rr, br;
	integer    cy;

	initial begin
		repeat (4) @(negedge clk);
		rst_n = 1;
		repeat (2) @(negedge clk);

		/* 1. slave_in_rst on M7 & M8 */
		srst0 = 9'b1_1000_0000; /* M8, M7 in reset */
		srst1 = 9'b1_1000_0000;
		@(negedge clk);

		/* dut_okay: M7/M8 in reset -> OKAY + 0xFFFF_FFFF */
		do_rd0(36'h0_1005_0000, rd, rr, cy);
		if (rr !== 2'b00 || rd !== 32'hFFFF_FFFF) begin
			$display("FAIL okay M7 rst rd: rresp=%b rdata=%h", rr, rd);
			errs = errs + 1;
		end
		do_wr0(36'h0_1005_0008, 32'h1234_5678, br, cy);
		if (br !== 2'b00) begin
			$display("FAIL okay M7 rst wr: bresp=%b", br);
			errs = errs + 1;
		end
		do_rd0(36'h0_3000_0000, rd, rr, cy);
		if (rr !== 2'b00 || rd !== 32'hFFFF_FFFF) begin
			$display("FAIL okay M8 rst rd: rresp=%b rdata=%h", rr, rd);
			errs = errs + 1;
		end
		do_wr0(36'h0_3000_0004, 32'h1234_5678, br, cy);
		if (br !== 2'b00) begin
			$display("FAIL okay M8 rst wr: bresp=%b", br);
			errs = errs + 1;
		end

		/* dut_slverr: M7/M8 in reset -> SLVERR + 0xDEAD_BEEF */
		do_rd1(36'h0_1005_0000, rd, rr, cy);
		if (rr !== 2'b10 || rd !== 32'hDEAD_BEEF) begin
			$display("FAIL slverr M7 rst rd: rresp=%b rdata=%h", rr, rd);
			errs = errs + 1;
		end
		do_wr1(36'h0_1005_0008, 32'h1234_5678, br, cy);
		if (br !== 2'b10) begin
			$display("FAIL slverr M7 rst wr: bresp=%b", br);
			errs = errs + 1;
		end
		do_rd1(36'h0_3000_0000, rd, rr, cy);
		if (rr !== 2'b10 || rd !== 32'hDEAD_BEEF) begin
			$display("FAIL slverr M8 rst rd: rresp=%b rdata=%h", rr, rd);
			errs = errs + 1;
		end
		do_wr1(36'h0_3000_0004, 32'h1234_5678, br, cy);
		if (br !== 2'b10) begin
			$display("FAIL slverr M8 rst wr: bresp=%b", br);
			errs = errs + 1;
		end

		/* 2. Release reset -> test FWD timeout (M7), WAIT timeout (M8), and sticky fault until reset */
		srst0      = 9'd0;
		srst1      = 9'd0;
		m8_resp_en = 1'b0;
		@(negedge clk);

		/* First timeout on M7 takes >= 24 cycles; subsequent write & read return immediately (sticky fault) */
		do_rd0(36'h0_1005_0000, rd, rr, cy);
		if (rr !== 2'b00 || rd !== 32'hFFFF_FFFF || cy < 24) begin
			$display("FAIL okay M7 to rd: rresp=%b rdata=%h cy=%0d", rr, rd, cy);
			errs = errs + 1;
		end
		do_wr0(36'h0_1005_0008, 32'h1234_5678, br, cy);
		if (br !== 2'b00 || cy > 2) begin
			$display("FAIL okay M7 sticky wr: bresp=%b cy=%0d (exp <=2)", br, cy);
			errs = errs + 1;
		end
		do_rd0(36'h0_1005_0000, rd, rr, cy);
		if (rr !== 2'b00 || rd !== 32'hFFFF_FFFF || cy > 2) begin
			$display("FAIL okay M7 sticky rd: rresp=%b rdata=%h cy=%0d (exp <=2)", rr, rd, cy);
			errs = errs + 1;
		end

		/* First timeout on M8 takes >= 24 cycles; subsequent write & read return immediately (sticky fault) */
		do_rd0(36'h0_3000_0000, rd, rr, cy);
		if (rr !== 2'b00 || rd !== 32'hFFFF_FFFF || cy < 24) begin
			$display("FAIL okay M8 to rd: rresp=%b rdata=%h cy=%0d", rr, rd, cy);
			errs = errs + 1;
		end
		do_wr0(36'h0_3000_0004, 32'h1234_5678, br, cy);
		if (br !== 2'b00 || cy > 2) begin
			$display("FAIL okay M8 sticky wr: bresp=%b cy=%0d (exp <=2)", br, cy);
			errs = errs + 1;
		end
		/* Even if M8 becomes responsive again, sticky fault stays latched until slave_in_rst */
		m8_resp_en = 1'b1;
		@(negedge clk);
		do_rd0(36'h0_3000_0000, rd, rr, cy);
		if (rr !== 2'b00 || rd !== 32'hFFFF_FFFF || cy > 2) begin
			$display("FAIL okay M8 sticky latched rd: rresp=%b rdata=%h cy=%0d", rr, rd, cy);
			errs = errs + 1;
		end
		/* Pulse M8 reset -> sticky fault clears and M8 responds normally */
		srst0 = 9'b1_0000_0000;
		repeat (2) @(negedge clk);
		srst0 = 9'd0;
		@(negedge clk);
		do_rd0(36'h0_3000_0000, rd, rr, cy);
		if (rr !== 2'b00 || rd !== 32'hCAFE_BABE) begin
			$display("FAIL okay M8 post-rst recovery: rresp=%b rdata=%h (exp CAFE_BABE)", rr, rd);
			errs = errs + 1;
		end
		m8_resp_en = 1'b0;
		@(negedge clk);

		/* dut_slverr: M7/M8 timeout + sticky fault */
		do_rd1(36'h0_1005_0000, rd, rr, cy);
		if (rr !== 2'b10 || rd !== 32'hDEAD_BEEF || cy < 24) begin
			$display("FAIL slverr M7 to rd: rresp=%b rdata=%h cy=%0d", rr, rd, cy);
			errs = errs + 1;
		end
		do_wr1(36'h0_1005_0008, 32'h1234_5678, br, cy);
		if (br !== 2'b10 || cy > 2) begin
			$display("FAIL slverr M7 sticky wr: bresp=%b cy=%0d (exp <=2)", br, cy);
			errs = errs + 1;
		end
		do_rd1(36'h0_3000_0000, rd, rr, cy);
		if (rr !== 2'b10 || rd !== 32'hDEAD_BEEF || cy < 24) begin
			$display("FAIL slverr M8 to rd: rresp=%b rdata=%h cy=%0d", rr, rd, cy);
			errs = errs + 1;
		end
		do_wr1(36'h0_3000_0004, 32'h1234_5678, br, cy);
		if (br !== 2'b10 || cy > 2) begin
			$display("FAIL slverr M8 sticky wr: bresp=%b cy=%0d (exp <=2)", br, cy);
			errs = errs + 1;
		end

		/* 3. Non-PCIe slave M5 (ETH) still returns SLVERR + 0xDEAD_BEEF even when PCIE_ERR_SLVERR=0 */
		srst0 = 9'b0_0010_0000; /* M5 in reset */
		@(negedge clk);
		do_rd0(36'h0_1004_0000, rd, rr, cy);
		if (rr !== 2'b10 || rd !== 32'hDEAD_BEEF) begin
			$display("FAIL okay M5 rst rd: rresp=%b rdata=%h", rr, rd);
			errs = errs + 1;
		end
		do_wr0(36'h0_1004_0000, 32'h0, br, cy);
		if (br !== 2'b10) begin
			$display("FAIL okay M5 rst wr: bresp=%b", br);
			errs = errs + 1;
		end
		srst0 = 9'd0;
		@(negedge clk);
		do_rd0(36'h0_1004_0000, rd, rr, cy);
		if (rr !== 2'b10 || rd !== 32'hDEAD_BEEF) begin
			$display("FAIL okay M5 to rd: rresp=%b rdata=%h", rr, rd);
			errs = errs + 1;
		end

		/* 4. Unmapped NULL guard still returns DECERR */
		do_rd0(36'h0_0000_0000, rd, rr, cy);
		if (rr !== 2'b11 || rd !== 32'hDEAD_BEEF) begin
			$display("FAIL okay NULL rd: rresp=%b rdata=%h", rr, rd);
			errs = errs + 1;
		end

		if (errs != 0) begin
			$display("FAIL mp_mmio_demux_pcie_err_tb: %0d errors", errs);
			$fatal(1);
		end
		$display("PASS mp_mmio_demux_pcie_err_tb: PCIE_ERR_SLVERR=0 (OKAY+FFFF_FFFF) and =1 (SLVERR) verified");
		$finish;
	end

	initial begin
		#500000;
		$display("FAIL mp_mmio_demux_pcie_err_tb: WATCHDOG TIMEOUT");
		$fatal(1);
	end
endmodule
