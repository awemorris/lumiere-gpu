/*
 * Moonphaser SoC v1 — DDR Uncached Alias Testbench Top Wrapper
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_ddr_alias_sim_top #(
	parameter [0:0] TRUNC_HIGH_TO_UNMAPPED = 1'b0
) (
	input  wire         clk,
	input  wire         rst_n,

	/* S0: GPU 512-bit AXI4 test master */
	input  wire         s0_awid,
	input  wire [35:0]  s0_awaddr,
	input  wire [7:0]   s0_awlen,
	input  wire [2:0]   s0_awsize,
	input  wire [1:0]   s0_awburst,
	input  wire [3:0]   s0_awcache,
	input  wire [2:0]   s0_awprot,
	input  wire         s0_awvalid,
	output wire         s0_awready,
	input  wire [511:0] s0_wdata,
	input  wire [63:0]  s0_wstrb,
	input  wire         s0_wlast,
	input  wire         s0_wvalid,
	output wire         s0_wready,
	output wire         s0_bid,
	output wire [1:0]   s0_bresp,
	output wire         s0_bvalid,
	input  wire         s0_bready,
	input  wire         s0_arid,
	input  wire [35:0]  s0_araddr,
	input  wire [7:0]   s0_arlen,
	input  wire [2:0]   s0_arsize,
	input  wire [1:0]   s0_arburst,
	input  wire [3:0]   s0_arcache,
	input  wire [2:0]   s0_arprot,
	input  wire         s0_arvalid,
	output wire         s0_arready,
	output wire         s0_rid,
	output wire [511:0] s0_rdata,
	output wire [1:0]   s0_rresp,
	output wire         s0_rlast,
	output wire         s0_rvalid,
	input  wire         s0_rready,

	/* S2: Ethernet 64-bit AXI4 test master */
	input  wire [3:0]   s2_awid,
	input  wire [35:0]  s2_awaddr,
	input  wire [7:0]   s2_awlen,
	input  wire [2:0]   s2_awsize,
	input  wire [1:0]   s2_awburst,
	input  wire [3:0]   s2_awcache,
	input  wire [2:0]   s2_awprot,
	input  wire         s2_awvalid,
	output wire         s2_awready,
	input  wire [63:0]  s2_wdata,
	input  wire [7:0]   s2_wstrb,
	input  wire         s2_wlast,
	input  wire         s2_wvalid,
	output wire         s2_wready,
	output wire [3:0]   s2_bid,
	output wire [1:0]   s2_bresp,
	output wire         s2_bvalid,
	input  wire         s2_bready,
	input  wire [3:0]   s2_arid,
	input  wire [35:0]  s2_araddr,
	input  wire [7:0]   s2_arlen,
	input  wire [2:0]   s2_arsize,
	input  wire [1:0]   s2_arburst,
	input  wire [3:0]   s2_arcache,
	input  wire [2:0]   s2_arprot,
	input  wire         s2_arvalid,
	output wire         s2_arready,
	output wire [3:0]   s2_rid,
	output wire [63:0]  s2_rdata,
	output wire [1:0]   s2_rresp,
	output wire         s2_rlast,
	output wire         s2_rvalid,
	input  wire         s2_rready,

	/* DDR4 256-bit AXI4 slave interface */
	output wire [3:0]   ddr_awid,
	output wire [29:0]  ddr_awaddr,
	output wire [7:0]   ddr_awlen,
	output wire [2:0]   ddr_awsize,
	output wire [1:0]   ddr_awburst,
	output wire [3:0]   ddr_awcache,
	output wire [2:0]   ddr_awprot,
	output wire         ddr_awvalid,
	input  wire         ddr_awready,
	output wire [255:0] ddr_wdata,
	output wire [31:0]  ddr_wstrb,
	output wire         ddr_wlast,
	output wire         ddr_wvalid,
	input  wire         ddr_wready,
	input  wire [3:0]   ddr_bid,
	input  wire [1:0]   ddr_bresp,
	input  wire         ddr_bvalid,
	output wire         ddr_bready,
	output wire [3:0]   ddr_arid,
	output wire [29:0]  ddr_araddr,
	output wire [7:0]   ddr_arlen,
	output wire [2:0]   ddr_arsize,
	output wire [1:0]   ddr_arburst,
	output wire [3:0]   ddr_arcache,
	output wire [2:0]   ddr_arprot,
	output wire         ddr_arvalid,
	input  wire         ddr_arready,
	input  wire [3:0]   ddr_rid,
	input  wire [255:0] ddr_rdata,
	input  wire [1:0]   ddr_rresp,
	input  wire         ddr_rlast,
	input  wire         ddr_rvalid,
	output wire         ddr_rready,

	/* M2: Mailbox / Test Control 32-bit AXI4-Lite slave (0x1000_0000) */
	output wire [11:0]  mb_awaddr,
	output wire [2:0]   mb_awprot,
	output wire         mb_awvalid,
	input  wire         mb_awready,
	output wire [31:0]  mb_wdata,
	output wire [3:0]   mb_wstrb,
	output wire         mb_wvalid,
	input  wire         mb_wready,
	input  wire [1:0]   mb_bresp,
	input  wire         mb_bvalid,
	output wire         mb_bready,
	output wire [11:0]  mb_araddr,
	output wire [2:0]   mb_arprot,
	output wire         mb_arvalid,
	input  wire         mb_arready,
	input  wire [31:0]  mb_rdata,
	input  wire [1:0]   mb_rresp,
	input  wire         mb_rvalid,
	output wire         mb_rready
);

	/* Sukuna RV64G CPU (2 harts, L1/L2) */
	wire         cpu_awvalid, cpu_awready, cpu_wvalid, cpu_wready, cpu_wlast;
	wire         cpu_bvalid, cpu_bready, cpu_arvalid, cpu_arready, cpu_rvalid, cpu_rready, cpu_rlast;
	wire [63:0]  cpu_awaddr, cpu_araddr;
	wire [7:0]   cpu_awid, cpu_bid, cpu_arid, cpu_rid;
	wire [7:0]   cpu_awlen, cpu_arlen;
	wire [2:0]   cpu_awsize, cpu_arsize, cpu_awprot, cpu_arprot;
	wire [1:0]   cpu_awburst, cpu_arburst, cpu_bresp, cpu_rresp;
	wire         cpu_awlock, cpu_arlock;
	wire [3:0]   cpu_awcache, cpu_arcache, cpu_awqos, cpu_arqos;
	wire [127:0] cpu_wdata, cpu_rdata;
	wire [15:0]  cpu_wstrb;

	sukuna_top #(
		.NUM_SOURCES(32),
		.RESET_PC   (64'h0000_0000_8000_0000)
	) u_cpu (
		.clk_i        (clk),
		.rst_ni       (rst_n),
		.enable_i     (1'b1),
		.ext_irq_i    (32'd0),
		.m_axi_awvalid(cpu_awvalid), .m_axi_awready(cpu_awready), .m_axi_awaddr (cpu_awaddr),
		.m_axi_awid   (cpu_awid),    .m_axi_awlen  (cpu_awlen),   .m_axi_awsize (cpu_awsize),
		.m_axi_awburst(cpu_awburst), .m_axi_awlock (cpu_awlock),  .m_axi_awcache(cpu_awcache),
		.m_axi_awprot (cpu_awprot),  .m_axi_awqos  (cpu_awqos),
		.m_axi_wvalid (cpu_wvalid),  .m_axi_wready (cpu_wready),  .m_axi_wdata  (cpu_wdata),
		.m_axi_wstrb  (cpu_wstrb),   .m_axi_wlast  (cpu_wlast),
		.m_axi_bvalid (cpu_bvalid),  .m_axi_bready (cpu_bready),  .m_axi_bid    (cpu_bid),
		.m_axi_bresp  (cpu_bresp),
		.m_axi_arvalid(cpu_arvalid), .m_axi_arready(cpu_arready), .m_axi_araddr (cpu_araddr),
		.m_axi_arid   (cpu_arid),    .m_axi_arlen  (cpu_arlen),   .m_axi_arsize (cpu_arsize),
		.m_axi_arburst(cpu_arburst), .m_axi_arlock (cpu_arlock),  .m_axi_arcache(cpu_arcache),
		.m_axi_arprot (cpu_arprot),  .m_axi_arqos  (cpu_arqos),
		.m_axi_rvalid (cpu_rvalid),  .m_axi_rready (cpu_rready),  .m_axi_rid    (cpu_rid),
		.m_axi_rdata  (cpu_rdata),   .m_axi_rresp  (cpu_rresp),   .m_axi_rlast  (cpu_rlast)
	);

	wire [35:0] cpu_awaddr_36 = (TRUNC_HIGH_TO_UNMAPPED && (|cpu_awaddr[63:36]))
		? {6'b11_1111, cpu_awaddr[29:0]} : cpu_awaddr[35:0];
	wire [35:0] cpu_araddr_36 = (TRUNC_HIGH_TO_UNMAPPED && (|cpu_araddr[63:36]))
		? {6'b11_1111, cpu_araddr[29:0]} : cpu_araddr[35:0];

	/* M3: SysRegs */
	wire [15:0] m3_awaddr, m3_araddr;
	wire [2:0]  m3_awprot, m3_arprot;
	wire        m3_awvalid, m3_awready, m3_wvalid, m3_wready, m3_bvalid, m3_bready;
	wire        m3_arvalid, m3_arready, m3_rvalid, m3_rready;
	wire [31:0] m3_wdata, m3_rdata;
	wire [3:0]  m3_wstrb;
	wire [1:0]  m3_bresp, m3_rresp;

	wire [8:0]  mmio_w_fault, mmio_r_fault;
	wire        w_drain_cap;

	mp_soc_xbar #(
		.A_W             (36),
		.ENABLE_PCIERP   (0),
		.HAS_SLAVE_RST_IN(0)
	) u_xbar (
		.clk          (clk),          .rst_n        (rst_n),
		.gpu_in_rst_i (1'b0),         .sdio_in_rst_i(1'b0),
		.eth_in_rst_i (1'b0),         .pcie_in_rst_i(1'b0),

		.s_cpu_awid   (cpu_awid),     .s_cpu_awaddr (cpu_awaddr_36), .s_cpu_awlen  (cpu_awlen),
		.s_cpu_awsize (cpu_awsize),   .s_cpu_awburst(cpu_awburst),   .s_cpu_awcache(cpu_awcache),
		.s_cpu_awprot (cpu_awprot),   .s_cpu_awvalid(cpu_awvalid),   .s_cpu_awready(cpu_awready),
		.s_cpu_wdata  (cpu_wdata),    .s_cpu_wstrb  (cpu_wstrb),     .s_cpu_wlast  (cpu_wlast),
		.s_cpu_wvalid (cpu_wvalid),   .s_cpu_wready (cpu_wready),    .s_cpu_bid    (cpu_bid),
		.s_cpu_bresp  (cpu_bresp),    .s_cpu_bvalid (cpu_bvalid),    .s_cpu_bready (cpu_bready),
		.s_cpu_arid   (cpu_arid),     .s_cpu_araddr (cpu_araddr_36), .s_cpu_arlen  (cpu_arlen),
		.s_cpu_arsize (cpu_arsize),   .s_cpu_arburst(cpu_arburst),   .s_cpu_arcache(cpu_arcache),
		.s_cpu_arprot (cpu_arprot),   .s_cpu_arvalid(cpu_arvalid),   .s_cpu_arready(cpu_arready),
		.s_cpu_rid    (cpu_rid),      .s_cpu_rdata  (cpu_rdata),     .s_cpu_rresp  (cpu_rresp),
		.s_cpu_rlast  (cpu_rlast),    .s_cpu_rvalid (cpu_rvalid),    .s_cpu_rready (cpu_rready),

		.s_gpu_awid   (s0_awid),      .s_gpu_awaddr (s0_awaddr),     .s_gpu_awlen  (s0_awlen),
		.s_gpu_awsize (s0_awsize),    .s_gpu_awburst(s0_awburst),    .s_gpu_awcache(s0_awcache),
		.s_gpu_awprot (s0_awprot),    .s_gpu_awvalid(s0_awvalid),    .s_gpu_awready(s0_awready),
		.s_gpu_wdata  (s0_wdata),     .s_gpu_wstrb  (s0_wstrb),      .s_gpu_wlast  (s0_wlast),
		.s_gpu_wvalid (s0_wvalid),    .s_gpu_wready (s0_wready),     .s_gpu_bid    (s0_bid),
		.s_gpu_bresp  (s0_bresp),     .s_gpu_bvalid (s0_bvalid),     .s_gpu_bready (s0_bready),
		.s_gpu_arid   (s0_arid),      .s_gpu_araddr (s0_araddr),     .s_gpu_arlen  (s0_arlen),
		.s_gpu_arsize (s0_arsize),    .s_gpu_arburst(s0_arburst),    .s_gpu_arcache(s0_arcache),
		.s_gpu_arprot (s0_arprot),    .s_gpu_arvalid(s0_arvalid),    .s_gpu_arready(s0_arready),
		.s_gpu_rid    (s0_rid),       .s_gpu_rdata  (s0_rdata),      .s_gpu_rresp  (s0_rresp),
		.s_gpu_rlast  (s0_rlast),     .s_gpu_rvalid (s0_rvalid),     .s_gpu_rready (s0_rready),

		.s_eth_awid   (s2_awid),      .s_eth_awaddr (s2_awaddr),     .s_eth_awlen  (s2_awlen),
		.s_eth_awsize (s2_awsize),    .s_eth_awburst(s2_awburst),    .s_eth_awcache(s2_awcache),
		.s_eth_awprot (s2_awprot),    .s_eth_awvalid(s2_awvalid),    .s_eth_awready(s2_awready),
		.s_eth_wdata  (s2_wdata),     .s_eth_wstrb  (s2_wstrb),      .s_eth_wlast  (s2_wlast),
		.s_eth_wvalid (s2_wvalid),    .s_eth_wready (s2_wready),     .s_eth_bid    (s2_bid),
		.s_eth_bresp  (s2_bresp),     .s_eth_bvalid (s2_bvalid),     .s_eth_bready (s2_bready),
		.s_eth_arid   (s2_arid),      .s_eth_araddr (s2_araddr),     .s_eth_arlen  (s2_arlen),
		.s_eth_arsize (s2_arsize),    .s_eth_arburst(s2_arburst),    .s_eth_arcache(s2_arcache),
		.s_eth_arprot (s2_arprot),    .s_eth_arvalid(s2_arvalid),    .s_eth_arready(s2_arready),
		.s_eth_rid    (s2_rid),       .s_eth_rdata  (s2_rdata),      .s_eth_rresp  (s2_rresp),
		.s_eth_rlast  (s2_rlast),     .s_eth_rvalid (s2_rvalid),     .s_eth_rready (s2_rready),

		.s_pcie_awid  (4'd0),         .s_pcie_awaddr(36'd0),         .s_pcie_awlen (8'd0),
		.s_pcie_awsize(3'd4),         .s_pcie_awburst(2'b01),        .s_pcie_awcache(4'd0),
		.s_pcie_awprot(3'd0),         .s_pcie_awvalid(1'b0),         .s_pcie_awready(),
		.s_pcie_wdata (128'd0),       .s_pcie_wstrb (16'd0),         .s_pcie_wlast (1'b0),
		.s_pcie_wvalid(1'b0),         .s_pcie_wready(),              .s_pcie_bid   (),
		.s_pcie_bresp (),             .s_pcie_bvalid(),              .s_pcie_bready(1'b1),
		.s_pcie_arid  (4'd0),         .s_pcie_araddr(36'd0),         .s_pcie_arlen (8'd0),
		.s_pcie_arsize(3'd4),         .s_pcie_arburst(2'b01),        .s_pcie_arcache(4'd0),
		.s_pcie_arprot(3'd0),         .s_pcie_arvalid(1'b0),         .s_pcie_arready(),
		.s_pcie_rid   (),             .s_pcie_rdata (),              .s_pcie_rresp (),
		.s_pcie_rlast (),             .s_pcie_rvalid(),              .s_pcie_rready(1'b1),

		.m_ddr_awid   (ddr_awid),     .m_ddr_awaddr (ddr_awaddr),    .m_ddr_awlen  (ddr_awlen),
		.m_ddr_awsize (ddr_awsize),   .m_ddr_awburst(ddr_awburst),   .m_ddr_awcache(ddr_awcache),
		.m_ddr_awprot (ddr_awprot),   .m_ddr_awvalid(ddr_awvalid),   .m_ddr_awready(ddr_awready),
		.m_ddr_wdata  (ddr_wdata),    .m_ddr_wstrb  (ddr_wstrb),     .m_ddr_wlast  (ddr_wlast),
		.m_ddr_wvalid (ddr_wvalid),   .m_ddr_wready (ddr_wready),    .m_ddr_bid    (ddr_bid),
		.m_ddr_bresp  (ddr_bresp),    .m_ddr_bvalid (ddr_bvalid),    .m_ddr_bready (ddr_bready),
		.m_ddr_arid   (ddr_arid),     .m_ddr_araddr (ddr_araddr),    .m_ddr_arlen  (ddr_arlen),
		.m_ddr_arsize (ddr_arsize),   .m_ddr_arburst(ddr_arburst),   .m_ddr_arcache(ddr_arcache),
		.m_ddr_arprot (ddr_arprot),   .m_ddr_arvalid(ddr_arvalid),   .m_ddr_arready(ddr_arready),
		.m_ddr_rid    (ddr_rid),      .m_ddr_rdata  (ddr_rdata),     .m_ddr_rresp  (ddr_rresp),
		.m_ddr_rlast  (ddr_rlast),    .m_ddr_rvalid (ddr_rvalid),    .m_ddr_rready (ddr_rready),

		/* M0: BootROM (unused) */
		.m0_awaddr(), .m0_awprot(), .m0_awvalid(), .m0_awready(1'b1),
		.m0_wdata (), .m0_wstrb (), .m0_wvalid (), .m0_wready (1'b1),
		.m0_bresp (2'b11), .m0_bvalid(1'b0), .m0_bready(),
		.m0_araddr(), .m0_arprot(), .m0_arvalid(), .m0_arready(1'b1),
		.m0_rdata (32'd0), .m0_rresp (2'b11), .m0_rvalid(1'b0), .m0_rready(),

		/* M1: OCM (unused) */
		.m1_awaddr(), .m1_awprot(), .m1_awvalid(), .m1_awready(1'b1),
		.m1_wdata (), .m1_wstrb (), .m1_wvalid (), .m1_wready (1'b1),
		.m1_bresp (2'b11), .m1_bvalid(1'b0), .m1_bready(),
		.m1_araddr(), .m1_arprot(), .m1_arvalid(), .m1_arready(1'b1),
		.m1_rdata (32'd0), .m1_rresp (2'b11), .m1_rvalid(1'b0), .m1_rready(),

		/* M2: Mailbox / Test Control */
		.m2_awaddr(mb_awaddr), .m2_awprot(mb_awprot), .m2_awvalid(mb_awvalid), .m2_awready(mb_awready),
		.m2_wdata (mb_wdata),  .m2_wstrb (mb_wstrb),  .m2_wvalid (mb_wvalid),  .m2_wready (mb_wready),
		.m2_bresp (mb_bresp),  .m2_bvalid(mb_bvalid), .m2_bready (mb_bready),
		.m2_araddr(mb_araddr), .m2_arprot(mb_arprot), .m2_arvalid(mb_arvalid), .m2_arready(mb_arready),
		.m2_rdata (mb_rdata),  .m2_rresp (mb_rresp),  .m2_rvalid (mb_rvalid),  .m2_rready (mb_rready),

		/* M3: SysRegs */
		.m3_awaddr(m3_awaddr), .m3_awprot(m3_awprot), .m3_awvalid(m3_awvalid), .m3_awready(m3_awready),
		.m3_wdata (m3_wdata),  .m3_wstrb (m3_wstrb),  .m3_wvalid (m3_wvalid),  .m3_wready (m3_wready),
		.m3_bresp (m3_bresp),  .m3_bvalid(m3_bvalid), .m3_bready (m3_bready),
		.m3_araddr(m3_araddr), .m3_arprot(m3_arprot), .m3_arvalid(m3_arvalid), .m3_arready(m3_arready),
		.m3_rdata (m3_rdata),  .m3_rresp (m3_rresp),  .m3_rvalid (m3_rvalid),  .m3_rready (m3_rready),

		/* M4..M8, GPU BAR0, PCIe MMIO (unused) */
		.m4_awaddr(), .m4_awprot(), .m4_awvalid(), .m4_awready(1'b1),
		.m4_wdata (), .m4_wstrb (), .m4_wvalid (), .m4_wready (1'b1),
		.m4_bresp (2'b11), .m4_bvalid(1'b0), .m4_bready(),
		.m4_araddr(), .m4_arprot(), .m4_arvalid(), .m4_arready(1'b1),
		.m4_rdata (32'd0), .m4_rresp (2'b11), .m4_rvalid(1'b0), .m4_rready(),

		.m5_awaddr(), .m5_awprot(), .m5_awvalid(), .m5_awready(1'b1),
		.m5_wdata (), .m5_wstrb (), .m5_wvalid (), .m5_wready (1'b1),
		.m5_bresp (2'b11), .m5_bvalid(1'b0), .m5_bready(),
		.m5_araddr(), .m5_arprot(), .m5_arvalid(), .m5_arready(1'b1),
		.m5_rdata (32'd0), .m5_rresp (2'b11), .m5_rvalid(1'b0), .m5_rready(),

		.m_gpu_awaddr(), .m_gpu_awid(), .m_gpu_awvalid(), .m_gpu_awready(1'b1),
		.m_gpu_wdata (), .m_gpu_wstrb(), .m_gpu_wlast(), .m_gpu_wvalid(), .m_gpu_wready(1'b1),
		.m_gpu_bid(4'd0), .m_gpu_bresp(2'b11), .m_gpu_bvalid(1'b0), .m_gpu_bready(),
		.m_gpu_araddr(), .m_gpu_arid(), .m_gpu_arlen(), .m_gpu_arvalid(), .m_gpu_arready(1'b1),
		.m_gpu_rdata(64'd0), .m_gpu_rid(4'd0), .m_gpu_rresp(2'b11), .m_gpu_rlast(1'b0), .m_gpu_rvalid(1'b0), .m_gpu_rready(),

		.m7_awaddr(), .m7_awprot(), .m7_awvalid(), .m7_awready(1'b1),
		.m7_wdata (), .m7_wstrb (), .m7_wvalid (), .m7_wready (1'b1),
		.m7_bresp (2'b11), .m7_bvalid(1'b0), .m7_bready(),
		.m7_araddr(), .m7_arprot(), .m7_arvalid(), .m7_arready(1'b1),
		.m7_rdata (32'd0), .m7_rresp (2'b11), .m7_rvalid(1'b0), .m7_rready(),

		.m8_awaddr(), .m8_awprot(), .m8_awvalid(), .m8_awready(1'b1),
		.m8_wdata (), .m8_wstrb (), .m8_wvalid (), .m8_wready (1'b1),
		.m8_bresp (2'b11), .m8_bvalid(1'b0), .m8_bready(),
		.m8_araddr(), .m8_arprot(), .m8_arvalid(), .m8_arready(1'b1),
		.m8_rdata (32'd0), .m8_rresp (2'b11), .m8_rvalid(1'b0), .m8_rready(),

		.m_pcie_mmio_awid(), .m_pcie_mmio_awaddr(), .m_pcie_mmio_awlen(), .m_pcie_mmio_awsize(),
		.m_pcie_mmio_awburst(), .m_pcie_mmio_awcache(), .m_pcie_mmio_awprot(), .m_pcie_mmio_awvalid(),
		.m_pcie_mmio_awready(1'b1), .m_pcie_mmio_wdata(), .m_pcie_mmio_wstrb(), .m_pcie_mmio_wlast(),
		.m_pcie_mmio_wvalid(), .m_pcie_mmio_wready(1'b1), .m_pcie_mmio_bid(8'd0), .m_pcie_mmio_bresp(2'b11),
		.m_pcie_mmio_bvalid(1'b0), .m_pcie_mmio_bready(), .m_pcie_mmio_arid(), .m_pcie_mmio_araddr(),
		.m_pcie_mmio_arlen(), .m_pcie_mmio_arsize(), .m_pcie_mmio_arburst(), .m_pcie_mmio_arcache(),
		.m_pcie_mmio_arprot(), .m_pcie_mmio_arvalid(), .m_pcie_mmio_arready(1'b1), .m_pcie_mmio_rid(8'd0),
		.m_pcie_mmio_rdata(128'd0), .m_pcie_mmio_rresp(2'b11), .m_pcie_mmio_rlast(1'b0),
		.m_pcie_mmio_rvalid(1'b0), .m_pcie_mmio_rready(),

		.mmio_w_fault_o(mmio_w_fault),
		.mmio_r_fault_o(mmio_r_fault),
		.w_drain_cap_o (w_drain_cap)
	);

	mp_sysregs u_sysregs (
		.clk                    (clk),
		.rst_n                  (rst_n),
		.bus_rst_n              (rst_n),
		.s_axi_awaddr           (m3_awaddr),
		.s_axi_awprot           (m3_awprot),
		.s_axi_awvalid          (m3_awvalid),
		.s_axi_awready          (m3_awready),
		.s_axi_wdata            (m3_wdata),
		.s_axi_wstrb            (m3_wstrb),
		.s_axi_wvalid           (m3_wvalid),
		.s_axi_wready           (m3_wready),
		.s_axi_bresp            (m3_bresp),
		.s_axi_bvalid           (m3_bvalid),
		.s_axi_bready           (m3_bready),
		.s_axi_araddr           (m3_araddr),
		.s_axi_arprot           (m3_arprot),
		.s_axi_arvalid          (m3_arvalid),
		.s_axi_arready          (m3_arready),
		.s_axi_rdata            (m3_rdata),
		.s_axi_rresp            (m3_rresp),
		.s_axi_rvalid           (m3_rvalid),
		.s_axi_rready           (m3_rready),
		.ddr4_cal_done_i        (1'b1),
		.mmcm_locked_i          (1'b1),
		.gpu_irq_i              (1'b0),
		.sdio_irq_i             (1'b0),
		.eth_irq_i              (1'b0),
		.uart_irq_i             (1'b0),
		.pcie_lnk_up_i          (1'b0),
		.pcie_irq_i             (1'b0),
		.led_o                  (),
		.fan_pwm_o              (),
		.gpu_sw_rst_no          (),
		.sdio_sw_rst_no         (),
		.eth_sw_rst_no          (),
		.pcie_sw_rst_no         (),
		.xbar_w_drain_cap_i     (w_drain_cap),
		.mmio_w_fault_i         (mmio_w_fault),
		.mmio_r_fault_i         (mmio_r_fault),
		.memerr_stat_i          (32'd0),
		.memerr_addr_lo_i       (32'd0),
		.memerr_addr_hi_i       (32'd0),
		.memerr_cpu_clr_valid_o (),
		.memerr_cpu_clr_more_o  (),
		.caps_o                 (),
		.mmio_fault_o           ()
	);

endmodule

`default_nettype wire
