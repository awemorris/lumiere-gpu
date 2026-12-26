/*
 * Moonphaser SoC v1 — UltraScale+ JTAG Debug Wrapper (BSCANE2 USER3)
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * moonphaser_jtag_dbg:
 *   Instantiates BSCANE2 #(.JTAG_CHAIN(3)) (USER3, IR 0x22) + BUFG + mp_jtag_debug.
 *   Only instantiated when ENABLE_JTAG_DEBUG == 1 at moonphaser_xcku5p_top.
 */

`timescale 1ns / 1ps
`default_nettype none

module moonphaser_jtag_dbg #(
	parameter UART_FIFO_LOG2 = 11
) (
	input  wire         clk,
	input  wire         rst_n,

	input  wire         ddr_cal_done_i,
	input  wire         soc_rst_n_i,
	output wire         cpu_hold_rst_o,
	output wire         boot_ddr_o,

	input  wire [31:0]  err_caps_i,
	input  wire [31:0]  err_mmio_fault_i,
	input  wire [31:0]  err_memerr_stat_i,
	input  wire [31:0]  err_memerr_addr_lo_i,
	input  wire [31:0]  err_memerr_addr_hi_i,
	output wire         err_memerr_clr_o,

	input  wire         uart_snoop_valid_i,
	input  wire [7:0]   uart_snoop_byte_i,
	output wire         uart_rx_inj_valid_o,
	output wire [7:0]   uart_rx_inj_byte_o,

	output wire [3:0]   m_ddr_awid,
	output wire [29:0]  m_ddr_awaddr,
	output wire [7:0]   m_ddr_awlen,
	output wire [2:0]   m_ddr_awsize,
	output wire [1:0]   m_ddr_awburst,
	output wire [3:0]   m_ddr_awcache,
	output wire [2:0]   m_ddr_awprot,
	output wire         m_ddr_awvalid,
	input  wire         m_ddr_awready,
	output wire [255:0] m_ddr_wdata,
	output wire [31:0]  m_ddr_wstrb,
	output wire         m_ddr_wlast,
	output wire         m_ddr_wvalid,
	input  wire         m_ddr_wready,
	input  wire [3:0]   m_ddr_bid,
	input  wire [1:0]   m_ddr_bresp,
	input  wire         m_ddr_bvalid,
	output wire         m_ddr_bready,

	output wire [3:0]   m_ddr_arid,
	output wire [29:0]  m_ddr_araddr,
	output wire [7:0]   m_ddr_arlen,
	output wire [2:0]   m_ddr_arsize,
	output wire [1:0]   m_ddr_arburst,
	output wire [3:0]   m_ddr_arcache,
	output wire [2:0]   m_ddr_arprot,
	output wire         m_ddr_arvalid,
	input  wire         m_ddr_arready,
	input  wire [3:0]   m_ddr_rid,
	input  wire [255:0] m_ddr_rdata,
	input  wire [1:0]   m_ddr_rresp,
	input  wire         m_ddr_rlast,
	input  wire         m_ddr_rvalid,
	output wire         m_ddr_rready
);
	wire tck_raw, tck, tdi, tdo, sel, capture, shift, update;

	BSCANE2 #(.JTAG_CHAIN(3)) bscan_dbg (
		.CAPTURE(capture), .DRCK(), .RESET(), .RUNTEST(), .SEL(sel), .SHIFT(shift),
		.TCK(tck_raw), .TDI(tdi), .TMS(), .UPDATE(update), .TDO(tdo)
	);

	BUFG tck_dbg_bufg (.I(tck_raw), .O(tck));

	mp_jtag_debug #(.UART_FIFO_LOG2(UART_FIFO_LOG2)) u_core (
		.clk               (clk),
		.rst_n             (rst_n),
		.tck               (tck),
		.tdi               (tdi),
		.tdo               (tdo),
		.sel               (sel),
		.capture           (capture),
		.shift             (shift),
		.update            (update),
		.ddr_cal_done_i      (ddr_cal_done_i),
		.soc_rst_n_i         (soc_rst_n_i),
		.cpu_hold_rst_o      (cpu_hold_rst_o),
		.boot_ddr_o          (boot_ddr_o),
		.err_caps_i          (err_caps_i),
		.err_mmio_fault_i    (err_mmio_fault_i),
		.err_memerr_stat_i   (err_memerr_stat_i),
		.err_memerr_addr_lo_i(err_memerr_addr_lo_i),
		.err_memerr_addr_hi_i(err_memerr_addr_hi_i),
		.err_memerr_clr_o    (err_memerr_clr_o),
		.uart_snoop_valid_i (uart_snoop_valid_i),
		.uart_snoop_byte_i  (uart_snoop_byte_i),
		.uart_rx_inj_valid_o(uart_rx_inj_valid_o),
		.uart_rx_inj_byte_o (uart_rx_inj_byte_o),
		.m_ddr_awid        (m_ddr_awid),
		.m_ddr_awaddr      (m_ddr_awaddr),
		.m_ddr_awlen       (m_ddr_awlen),
		.m_ddr_awsize      (m_ddr_awsize),
		.m_ddr_awburst     (m_ddr_awburst),
		.m_ddr_awcache     (m_ddr_awcache),
		.m_ddr_awprot      (m_ddr_awprot),
		.m_ddr_awvalid     (m_ddr_awvalid),
		.m_ddr_awready     (m_ddr_awready),
		.m_ddr_wdata       (m_ddr_wdata),
		.m_ddr_wstrb       (m_ddr_wstrb),
		.m_ddr_wlast       (m_ddr_wlast),
		.m_ddr_wvalid      (m_ddr_wvalid),
		.m_ddr_wready      (m_ddr_wready),
		.m_ddr_bid         (m_ddr_bid),
		.m_ddr_bresp       (m_ddr_bresp),
		.m_ddr_bvalid      (m_ddr_bvalid),
		.m_ddr_bready      (m_ddr_bready),
		.m_ddr_arid        (m_ddr_arid),
		.m_ddr_araddr      (m_ddr_araddr),
		.m_ddr_arlen       (m_ddr_arlen),
		.m_ddr_arsize      (m_ddr_arsize),
		.m_ddr_arburst     (m_ddr_arburst),
		.m_ddr_arcache     (m_ddr_arcache),
		.m_ddr_arprot      (m_ddr_arprot),
		.m_ddr_arvalid     (m_ddr_arvalid),
		.m_ddr_arready     (m_ddr_arready),
		.m_ddr_rid         (m_ddr_rid),
		.m_ddr_rdata       (m_ddr_rdata),
		.m_ddr_rresp       (m_ddr_rresp),
		.m_ddr_rlast       (m_ddr_rlast),
		.m_ddr_rvalid      (m_ddr_rvalid),
		.m_ddr_rready      (m_ddr_rready)
	);
endmodule

`default_nettype wire
