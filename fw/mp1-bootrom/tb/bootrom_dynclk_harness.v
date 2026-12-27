/*
 * Moonphaser SoC v1 BootROM Dynamic-Clock Real-RTL Verification Harness
 * Copyright (C) 2026 Awe Morris
 * SPDX-License-Identifier: Zlib
 *
 * Instantiates real sukuna_top (RV64G), mp_uart16550, and mp_sdio RTL so
 * the Verilator testbench can measure physical uart_tx_o bit timing and
 * sd_clk_o init/transfer clock periods directly on the wires.
 */

`timescale 1ns / 1ps
`default_nettype none

module bootrom_dynclk_harness #(
	parameter [63:0] RESET_PC = 64'h0000_0000_0001_0000
) (
	input  wire         clk_i,
	input  wire         rst_ni,
	input  wire         enable_i,

	/* Sukuna AXI4 Master (bridged in C++ to BootROM, OCM, SysRegs, DDR4, UART, SDIO) */
	output wire         m_axi_awvalid,
	input  wire         m_axi_awready,
	output wire [39:0]  m_axi_awaddr,
	output wire [3:0]   m_axi_awid,
	output wire [7:0]   m_axi_awlen,
	output wire [2:0]   m_axi_awsize,
	output wire [1:0]   m_axi_awburst,
	output wire         m_axi_awlock,
	output wire [3:0]   m_axi_awcache,
	output wire [2:0]   m_axi_awprot,
	output wire [3:0]   m_axi_awqos,

	output wire         m_axi_wvalid,
	input  wire         m_axi_wready,
	output wire [127:0] m_axi_wdata,
	output wire [15:0]  m_axi_wstrb,
	output wire         m_axi_wlast,

	input  wire         m_axi_bvalid,
	output wire         m_axi_bready,
	input  wire [3:0]   m_axi_bid,
	input  wire [1:0]   m_axi_bresp,

	output wire         m_axi_arvalid,
	input  wire         m_axi_arready,
	output wire [39:0]  m_axi_araddr,
	output wire [3:0]   m_axi_arid,
	output wire [7:0]   m_axi_arlen,
	output wire [2:0]   m_axi_arsize,
	output wire [1:0]   m_axi_arburst,
	output wire         m_axi_arlock,
	output wire [3:0]   m_axi_arcache,
	output wire [2:0]   m_axi_arprot,
	output wire [3:0]   m_axi_arqos,

	input  wire         m_axi_rvalid,
	output wire         m_axi_rready,
	input  wire [3:0]   m_axi_rid,
	input  wire [127:0] m_axi_rdata,
	input  wire [1:0]   m_axi_rresp,
	input  wire         m_axi_rlast,

	/* Real mp_uart16550 AXI4-Lite Slave & Physical Pins */
	input  wire [11:0]  uart_awaddr,
	input  wire         uart_awvalid,
	output wire         uart_awready,
	input  wire [31:0]  uart_wdata,
	input  wire [3:0]   uart_wstrb,
	input  wire         uart_wvalid,
	output wire         uart_wready,
	output wire [1:0]   uart_bresp,
	output wire         uart_bvalid,
	input  wire         uart_bready,
	input  wire [11:0]  uart_araddr,
	input  wire         uart_arvalid,
	output wire         uart_arready,
	output wire [31:0]  uart_rdata,
	output wire [1:0]   uart_rresp,
	output wire         uart_rvalid,
	input  wire         uart_rready,
	output wire         uart_tx_o,
	input  wire         uart_rx_i,
	output wire         uart_irq_o,

	/* Real mp_sdio AXI4-Lite Slave & Physical Pins */
	input  wire [15:0]  sdio_awaddr,
	input  wire         sdio_awvalid,
	output wire         sdio_awready,
	input  wire [31:0]  sdio_wdata,
	input  wire [3:0]   sdio_wstrb,
	input  wire         sdio_wvalid,
	output wire         sdio_wready,
	output wire [1:0]   sdio_bresp,
	output wire         sdio_bvalid,
	input  wire         sdio_bready,
	input  wire [15:0]  sdio_araddr,
	input  wire         sdio_arvalid,
	output wire         sdio_arready,
	output wire [31:0]  sdio_rdata,
	output wire [1:0]   sdio_rresp,
	output wire         sdio_rvalid,
	input  wire         sdio_rready,
	output wire         sd_clk_o,
	input  wire         sd_cmd_i,
	output wire         sd_cmd_o,
	output wire         sd_cmd_oe,
	input  wire [3:0]   sd_dat_i,
	output wire [3:0]   sd_dat_o,
	output wire         sd_dat_oe,
	output wire         sdio_irq_o
);

	sukuna_top #(
		.RESET_PC(RESET_PC)
	) u_cpu (
		.clk_i         (clk_i),
		.rst_ni        (rst_ni),
		.enable_i      (enable_i),
		.ext_irq_i     (32'd0),
		.m_axi_awvalid (m_axi_awvalid),
		.m_axi_awready (m_axi_awready),
		.m_axi_awaddr  (m_axi_awaddr),
		.m_axi_awid    (m_axi_awid),
		.m_axi_awlen   (m_axi_awlen),
		.m_axi_awsize  (m_axi_awsize),
		.m_axi_awburst (m_axi_awburst),
		.m_axi_awlock  (m_axi_awlock),
		.m_axi_awcache (m_axi_awcache),
		.m_axi_awprot  (m_axi_awprot),
		.m_axi_awqos   (m_axi_awqos),
		.m_axi_wvalid  (m_axi_wvalid),
		.m_axi_wready  (m_axi_wready),
		.m_axi_wdata   (m_axi_wdata),
		.m_axi_wstrb   (m_axi_wstrb),
		.m_axi_wlast   (m_axi_wlast),
		.m_axi_bvalid  (m_axi_bvalid),
		.m_axi_bready  (m_axi_bready),
		.m_axi_bid     (m_axi_bid),
		.m_axi_bresp   (m_axi_bresp),
		.m_axi_arvalid (m_axi_arvalid),
		.m_axi_arready (m_axi_arready),
		.m_axi_araddr  (m_axi_araddr),
		.m_axi_arid    (m_axi_arid),
		.m_axi_arlen   (m_axi_arlen),
		.m_axi_arsize  (m_axi_arsize),
		.m_axi_arburst (m_axi_arburst),
		.m_axi_arlock  (m_axi_arlock),
		.m_axi_arcache (m_axi_arcache),
		.m_axi_arprot  (m_axi_arprot),
		.m_axi_arqos   (m_axi_arqos),
		.m_axi_rvalid  (m_axi_rvalid),
		.m_axi_rready  (m_axi_rready),
		.m_axi_rid     (m_axi_rid),
		.m_axi_rdata   (m_axi_rdata),
		.m_axi_rresp   (m_axi_rresp),
		.m_axi_rlast   (m_axi_rlast)
	);

	mp_uart16550 u_uart (
		.clk            (clk_i),
		.rst_n          (rst_ni),
		.bus_rst_n      (rst_ni),
		.s_axi_awaddr   (uart_awaddr),
		.s_axi_awprot   (3'd0),
		.s_axi_awvalid  (uart_awvalid),
		.s_axi_awready  (uart_awready),
		.s_axi_wdata    (uart_wdata),
		.s_axi_wstrb    (uart_wstrb),
		.s_axi_wvalid   (uart_wvalid),
		.s_axi_wready   (uart_wready),
		.s_axi_bresp    (uart_bresp),
		.s_axi_bvalid   (uart_bvalid),
		.s_axi_bready   (uart_bready),
		.s_axi_araddr   (uart_araddr),
		.s_axi_arprot   (3'd0),
		.s_axi_arvalid  (uart_arvalid),
		.s_axi_arready  (uart_arready),
		.s_axi_rdata    (uart_rdata),
		.s_axi_rresp    (uart_rresp),
		.s_axi_rvalid   (uart_rvalid),
		.s_axi_rready   (uart_rready),
		.uart_tx_o      (uart_tx_o),
		.uart_rx_i      (uart_rx_i),
		.irq_o          (uart_irq_o),
		.rx_inj_valid_i (1'b0),
		.rx_inj_data_i  (8'd0)
	);

	mp_sdio u_sdio (
		.clk           (clk_i),
		.rst_n         (rst_ni),
		.s_axi_awaddr  (sdio_awaddr),
		.s_axi_awprot  (3'd0),
		.s_axi_awvalid (sdio_awvalid),
		.s_axi_awready (sdio_awready),
		.s_axi_wdata   (sdio_wdata),
		.s_axi_wstrb   (sdio_wstrb),
		.s_axi_wvalid  (sdio_wvalid),
		.s_axi_wready  (sdio_wready),
		.s_axi_bresp   (sdio_bresp),
		.s_axi_bvalid  (sdio_bvalid),
		.s_axi_bready  (sdio_bready),
		.s_axi_araddr  (sdio_araddr),
		.s_axi_arprot  (3'd0),
		.s_axi_arvalid (sdio_arvalid),
		.s_axi_arready (sdio_arready),
		.s_axi_rdata   (sdio_rdata),
		.s_axi_rresp   (sdio_rresp),
		.s_axi_rvalid  (sdio_rvalid),
		.s_axi_rready  (sdio_rready),
		.sd_clk_o      (sd_clk_o),
		.sd_cmd_i      (sd_cmd_i),
		.sd_cmd_o      (sd_cmd_o),
		.sd_cmd_oe     (sd_cmd_oe),
		.sd_dat_i      (sd_dat_i),
		.sd_dat_o      (sd_dat_o),
		.sd_dat_oe     (sd_dat_oe),
		.irq_o         (sdio_irq_o)
	);

endmodule

`default_nettype wire
