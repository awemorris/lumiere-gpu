/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * moonphaser_mig: DDR4 1 GiB UMA wrapper around atg_xcku5p_ddr4
 * (2x MT40A256M16GE-075E, 32-bit, 2666 MT/s, 256-bit AXI4 @ 333.33 MHz ui_clk,
 * 30-bit address space).
 *
 * Bridges 256-bit AXI4 from `clk` (`periph_clk` = 100 MHz) via am_axi4_cdc +
 * am_axi_pipe into `atg_xcku5p_ddr4` (`ui_clk`).
 */

`timescale 1ns / 1ps
`default_nettype none

module moonphaser_mig (
	input  wire         clk,
	input  wire         rst_n,
	input  wire         gpu_clk,
	input  wire         gpu_rst_n,
	input  wire         ref_ibuf,
	input  wire         sys_rst_n,
	output wire         mem_ready_o,
	output wire         mem_ready_gpu_o,

	/* 256-bit AXI4 Slave (clk domain, 30-bit byte address) */
	input  wire [3:0]   s_awid,
	input  wire [29:0]  s_awaddr,
	input  wire [7:0]   s_awlen,
	input  wire [2:0]   s_awsize,
	input  wire [1:0]   s_awburst,
	input  wire [3:0]   s_awcache,
	input  wire [2:0]   s_awprot,
	input  wire         s_awvalid,
	output wire         s_awready,
	input  wire [255:0] s_wdata,
	input  wire [31:0]  s_wstrb,
	input  wire         s_wlast,
	input  wire         s_wvalid,
	output wire         s_wready,
	output wire [3:0]   s_bid,
	output wire [1:0]   s_bresp,
	output wire         s_bvalid,
	input  wire         s_bready,
	input  wire [3:0]   s_arid,
	input  wire [29:0]  s_araddr,
	input  wire [7:0]   s_arlen,
	input  wire [2:0]   s_arsize,
	input  wire [1:0]   s_arburst,
	input  wire [3:0]   s_arcache,
	input  wire [2:0]   s_arprot,
	input  wire         s_arvalid,
	output wire         s_arready,
	output wire [3:0]   s_rid,
	output wire [255:0] s_rdata,
	output wire [1:0]   s_rresp,
	output wire         s_rlast,
	output wire         s_rvalid,
	input  wire         s_rready,

	/* DDR4 SDRAM Pins (HamGeek XCKU5P Banks 64 & 65) */
	inout  wire [31:0]  ddr4_dq,
	inout  wire [3:0]   ddr4_dqs_p,
	inout  wire [3:0]   ddr4_dqs_n,
	inout  wire [3:0]   ddr4_dm_n,
	output wire [16:0]  ddr4_addr,
	output wire [1:0]   ddr4_ba,
	output wire [0:0]   ddr4_bg,
	output wire         ddr4_act_n,
	output wire         ddr4_reset_n,
	output wire [0:0]   ddr4_ck_p,
	output wire [0:0]   ddr4_ck_n,
	output wire [0:0]   ddr4_cke,
	output wire [0:0]   ddr4_cs_n,
	output wire [0:0]   ddr4_odt
);
	wire ui_clk, ui_rst, calib;
	reg aresetn = 1'b0;

	always @(posedge ui_clk)
		aresetn <= !ui_rst;

	am_sync sync_ready_sys (.clk(clk),     .rst_n(rst_n),     .d(calib), .q(mem_ready_o));
	am_sync sync_ready_gpu (.clk(gpu_clk), .rst_n(gpu_rst_n), .d(calib), .q(mem_ready_gpu_o));

	/* CDC: clk -> ui_clk (256-bit AXI4) */
	wire [3:0]   u_awid, u_bid, u_arid, u_rid;
	wire [29:0]  u_awaddr, u_araddr;
	wire [7:0]   u_awlen, u_arlen;
	wire [2:0]   u_awsize, u_arsize, u_awprot, u_arprot;
	wire [1:0]   u_awburst, u_arburst, u_bresp, u_rresp;
	wire [3:0]   u_awcache, u_arcache;
	wire         u_awvalid, u_awready, u_wlast, u_wvalid, u_wready, u_bvalid, u_bready;
	wire         u_arvalid, u_arready, u_rlast, u_rvalid, u_rready;
	wire [255:0] u_wdata, u_rdata;
	wire [31:0]  u_wstrb;

	am_axi4_cdc #(
		.A_W(30), .D_W(256), .ID_W(4), .DEPTH_LOG2(4), .USE_BRAM(0)
	) u_cdc (
		.s_clk(clk), .s_rst_n(rst_n),
		.s_awid(s_awid), .s_awaddr(s_awaddr), .s_awlen(s_awlen),
		.s_awsize(s_awsize), .s_awburst(s_awburst), .s_awcache(s_awcache), .s_awprot(s_awprot),
		.s_awvalid(s_awvalid), .s_awready(s_awready),
		.s_wdata(s_wdata), .s_wstrb(s_wstrb), .s_wlast(s_wlast),
		.s_wvalid(s_wvalid), .s_wready(s_wready),
		.s_bid(s_bid), .s_bresp(s_bresp), .s_bvalid(s_bvalid), .s_bready(s_bready),
		.s_arid(s_arid), .s_araddr(s_araddr), .s_arlen(s_arlen),
		.s_arsize(s_arsize), .s_arburst(s_arburst), .s_arcache(s_arcache), .s_arprot(s_arprot),
		.s_arvalid(s_arvalid), .s_arready(s_arready),
		.s_rid(s_rid), .s_rdata(s_rdata), .s_rresp(s_rresp),
		.s_rlast(s_rlast), .s_rvalid(s_rvalid), .s_rready(s_rready),
		.m_clk(ui_clk), .m_rst_n(aresetn),
		.m_awid(u_awid), .m_awaddr(u_awaddr), .m_awlen(u_awlen),
		.m_awsize(u_awsize), .m_awburst(u_awburst), .m_awcache(u_awcache), .m_awprot(u_awprot),
		.m_awvalid(u_awvalid), .m_awready(u_awready),
		.m_wdata(u_wdata), .m_wstrb(u_wstrb), .m_wlast(u_wlast),
		.m_wvalid(u_wvalid), .m_wready(u_wready),
		.m_bid(u_bid), .m_bresp(u_bresp), .m_bvalid(u_bvalid), .m_bready(u_bready),
		.m_arid(u_arid), .m_araddr(u_araddr), .m_arlen(u_arlen),
		.m_arsize(u_arsize), .m_arburst(u_arburst), .m_arcache(u_arcache), .m_arprot(u_arprot),
		.m_arvalid(u_arvalid), .m_arready(u_arready),
		.m_rid(u_rid), .m_rdata(u_rdata), .m_rresp(u_rresp),
		.m_rlast(u_rlast), .m_rvalid(u_rvalid), .m_rready(u_rready)
	);

	/* Full-channel register slice in ui_clk before DDR4 MIG */
	wire [3:0]   d_awid, d_bid, d_arid, d_rid;
	wire [29:0]  d_awaddr, d_araddr;
	wire [7:0]   d_awlen, d_arlen;
	wire [2:0]   d_awsize, d_arsize, d_awprot, d_arprot;
	wire [1:0]   d_awburst, d_arburst, d_bresp, d_rresp;
	wire [3:0]   d_awcache, d_arcache;
	wire         d_awvalid, d_awready, d_wlast, d_wvalid, d_wready, d_bvalid, d_bready;
	wire         d_arvalid, d_arready, d_rlast, d_rvalid, d_rready;
	wire [255:0] d_wdata, d_rdata;
	wire [31:0]  d_wstrb;

	am_axi_pipe #(
		.A_W(30), .D_W(256), .ID_W(4),
		.PIPE_AW(1), .PIPE_W(1), .PIPE_B(1), .PIPE_AR(1), .PIPE_R(1)
	) u_ddr4_pipe (
		.clk(ui_clk), .rst_n(aresetn),
		.s_awid(u_awid), .s_awaddr(u_awaddr), .s_awlen(u_awlen),
		.s_awsize(u_awsize), .s_awburst(u_awburst), .s_awcache(u_awcache), .s_awprot(u_awprot),
		.s_awvalid(u_awvalid), .s_awready(u_awready),
		.s_wdata(u_wdata), .s_wstrb(u_wstrb), .s_wlast(u_wlast),
		.s_wvalid(u_wvalid), .s_wready(u_wready),
		.s_bid(u_bid), .s_bresp(u_bresp), .s_bvalid(u_bvalid), .s_bready(u_bready),
		.s_arid(u_arid), .s_araddr(u_araddr), .s_arlen(u_arlen),
		.s_arsize(u_arsize), .s_arburst(u_arburst), .s_arcache(u_arcache), .s_arprot(u_arprot),
		.s_arvalid(u_arvalid), .s_arready(u_arready),
		.s_rid(u_rid), .s_rdata(u_rdata), .s_rresp(u_rresp),
		.s_rlast(u_rlast), .s_rvalid(u_rvalid), .s_rready(u_rready),
		.m_awid(d_awid), .m_awaddr(d_awaddr), .m_awlen(d_awlen),
		.m_awsize(d_awsize), .m_awburst(d_awburst), .m_awcache(d_awcache), .m_awprot(d_awprot),
		.m_awvalid(d_awvalid), .m_awready(d_awready),
		.m_wdata(d_wdata), .m_wstrb(d_wstrb), .m_wlast(d_wlast),
		.m_wvalid(d_wvalid), .m_wready(d_wready),
		.m_bid(d_bid), .m_bresp(d_bresp), .m_bvalid(d_bvalid), .m_bready(d_bready),
		.m_arid(d_arid), .m_araddr(d_araddr), .m_arlen(d_arlen),
		.m_arsize(d_arsize), .m_arburst(d_arburst), .m_arcache(d_arcache), .m_arprot(d_arprot),
		.m_arvalid(d_arvalid), .m_arready(d_arready),
		.m_rid(d_rid), .m_rdata(d_rdata), .m_rresp(d_rresp),
		.m_rlast(d_rlast), .m_rvalid(d_rvalid), .m_rready(d_rready)
	);

	atg_xcku5p_ddr4 u_ddr4 (
		.sys_rst                (!sys_rst_n),
		.c0_sys_clk_i           (ref_ibuf),
		.c0_init_calib_complete (calib),
		.c0_ddr4_ui_clk         (ui_clk),
		.c0_ddr4_ui_clk_sync_rst(ui_rst),
		.c0_ddr4_aresetn        (aresetn),
		.c0_ddr4_dq             (ddr4_dq),
		.c0_ddr4_dqs_c          (ddr4_dqs_n),
		.c0_ddr4_dqs_t          (ddr4_dqs_p),
		.c0_ddr4_dm_dbi_n       (ddr4_dm_n),
		.c0_ddr4_adr            (ddr4_addr),
		.c0_ddr4_ba             (ddr4_ba),
		.c0_ddr4_bg             (ddr4_bg),
		.c0_ddr4_act_n          (ddr4_act_n),
		.c0_ddr4_reset_n        (ddr4_reset_n),
		.c0_ddr4_ck_c           (ddr4_ck_n),
		.c0_ddr4_ck_t           (ddr4_ck_p),
		.c0_ddr4_cke            (ddr4_cke),
		.c0_ddr4_cs_n           (ddr4_cs_n),
		.c0_ddr4_odt            (ddr4_odt),
		.c0_ddr4_s_axi_awid     (d_awid),
		.c0_ddr4_s_axi_awaddr   (d_awaddr),
		.c0_ddr4_s_axi_awlen    (d_awlen),
		.c0_ddr4_s_axi_awsize   (d_awsize),
		.c0_ddr4_s_axi_awburst  (d_awburst),
		.c0_ddr4_s_axi_awlock   (1'b0),
		.c0_ddr4_s_axi_awcache  (d_awcache),
		.c0_ddr4_s_axi_awprot   (d_awprot),
		.c0_ddr4_s_axi_awqos    (4'd0),
		.c0_ddr4_s_axi_awvalid  (d_awvalid),
		.c0_ddr4_s_axi_awready  (d_awready),
		.c0_ddr4_s_axi_wdata    (d_wdata),
		.c0_ddr4_s_axi_wstrb    (d_wstrb),
		.c0_ddr4_s_axi_wlast    (d_wlast),
		.c0_ddr4_s_axi_wvalid   (d_wvalid),
		.c0_ddr4_s_axi_wready   (d_wready),
		.c0_ddr4_s_axi_bready   (d_bready),
		.c0_ddr4_s_axi_bid      (d_bid),
		.c0_ddr4_s_axi_bresp    (d_bresp),
		.c0_ddr4_s_axi_bvalid   (d_bvalid),
		.c0_ddr4_s_axi_arid     (d_arid),
		.c0_ddr4_s_axi_araddr   (d_araddr),
		.c0_ddr4_s_axi_arlen    (d_arlen),
		.c0_ddr4_s_axi_arsize   (d_arsize),
		.c0_ddr4_s_axi_arburst  (d_arburst),
		.c0_ddr4_s_axi_arlock   (1'b0),
		.c0_ddr4_s_axi_arcache  (d_arcache),
		.c0_ddr4_s_axi_arprot   (d_arprot),
		.c0_ddr4_s_axi_arqos    (4'd0),
		.c0_ddr4_s_axi_arvalid  (d_arvalid),
		.c0_ddr4_s_axi_arready  (d_arready),
		.c0_ddr4_s_axi_rready   (d_rready),
		.c0_ddr4_s_axi_rid      (d_rid),
		.c0_ddr4_s_axi_rdata    (d_rdata),
		.c0_ddr4_s_axi_rresp    (d_rresp),
		.c0_ddr4_s_axi_rlast    (d_rlast),
		.c0_ddr4_s_axi_rvalid   (d_rvalid),
		.dbg_clk                (),
		.dbg_bus                ()
	);
endmodule

`default_nettype wire
