/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc: Memory Controller & Ring Interconnect top wrapper
 *         (Stage 2 Base RTL, Verilog-2005, arith-lint = 0).
 *   - Instantiates atg_mc_core
 *   - Interface Contract: Class E (valid/ready on all channels)
 *   - Exposes unpacked ctrl_*, dc_req/rsp, cp_req/rsp, ring_req, unit_rsp,
 *     axi_req/rsp, and mc_idle ports
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc (
	input  wire         clk,
	input  wire         rst_n,
	/* McCtrl control channel (Class E) */
	input  wire         ctrl_valid,
	output wire         ctrl_ready,
	input  wire         ctrl_quiesce,
	input  wire         ctrl_flush,
	input  wire         ctrl_dc_urgent,
	input  wire         ctrl_dc_panic,
	/* Display Controller (ROOT_CLIENT) AMB request/response (Class E) */
	input  wire         dc_req_valid,
	output wire         dc_req_ready,
	input  wire         dc_req_write,
	input  wire [33:0]  dc_req_line,
	input  wire [63:0]  dc_req_be,
	input  wire [511:0] dc_req_wdata,
	input  wire [7:0]   dc_req_tag,
	input  wire         dc_req_nocache,
	output wire         dc_rsp_valid,
	input  wire         dc_rsp_ready,
	output wire         dc_rsp_write,
	output wire [7:0]   dc_rsp_tag,
	output wire [511:0] dc_rsp_rdata,
	output wire         dc_rsp_error,
	output wire         dc_rsp_nocache,
	/* Command Processor AMB request/response (Class E) */
	input  wire         cp_req_valid,
	output wire         cp_req_ready,
	input  wire         cp_req_write,
	input  wire [33:0]  cp_req_line,
	input  wire [63:0]  cp_req_be,
	input  wire [511:0] cp_req_wdata,
	input  wire [7:0]   cp_req_tag,
	input  wire         cp_req_nocache,
	output wire         cp_rsp_valid,
	input  wire         cp_rsp_ready,
	output wire         cp_rsp_write,
	output wire [7:0]   cp_rsp_tag,
	output wire [511:0] cp_rsp_rdata,
	output wire         cp_rsp_error,
	output wire         cp_rsp_nocache,
	/* Ring clients request/response (Class E) */
	input  wire         ring_req_valid,
	output wire         ring_req_ready,
	input  wire [3:0]   ring_req_client_id,
	input  wire         ring_req_write,
	input  wire [33:0]  ring_req_line,
	input  wire [63:0]  ring_req_be,
	input  wire [511:0] ring_req_wdata,
	input  wire [7:0]   ring_req_tag,
	input  wire         ring_req_nocache,
	output wire         unit_rsp_valid,
	input  wire         unit_rsp_ready,
	output wire [3:0]   unit_rsp_client_id,
	output wire         unit_rsp_write,
	output wire [7:0]   unit_rsp_tag,
	output wire [511:0] unit_rsp_rdata,
	output wire         unit_rsp_error,
	output wire         unit_rsp_nocache,
	/* AXI4 Master request/response (Class E) */
	output wire         axi_req_valid,
	input  wire         axi_req_ready,
	output wire         axi_req_id,
	output wire         axi_req_write,
	output wire [63:0]  axi_req_addr,
	output wire [63:0]  axi_req_wstrb,
	output wire [511:0] axi_req_wdata,
	output wire [3:0]   axi_req_client_id,
	output wire [7:0]   axi_req_tag,
	output wire         axi_req_nocache,
	input  wire         axi_rsp_valid,
	output wire         axi_rsp_ready,
	input  wire         axi_rsp_id,
	input  wire         axi_rsp_write,
	input  wire [511:0] axi_rsp_rdata,
	input  wire         axi_rsp_error,
	input  wire [3:0]   axi_rsp_client_id,
	input  wire [7:0]   axi_rsp_tag,
	input  wire         axi_rsp_nocache,
	/* MC idle status output (Class E) */
	output wire         mc_idle_valid,
	input  wire         mc_idle_ready,
	output wire         mc_idle
);

	/* MSB-first boundary struct pack */
	wire [3:0] ctrl_packed = {
		ctrl_quiesce,
		ctrl_flush,
		ctrl_dc_urgent,
		ctrl_dc_panic
	};

	wire [619:0] dc_req_packed = {
		dc_req_write,
		dc_req_line,
		dc_req_be,
		dc_req_wdata,
		dc_req_tag,
		dc_req_nocache
	};

	wire [619:0] cp_req_packed = {
		cp_req_write,
		cp_req_line,
		cp_req_be,
		cp_req_wdata,
		cp_req_tag,
		cp_req_nocache
	};

	wire [623:0] ring_req_packed = {
		ring_req_client_id,
		ring_req_write,
		ring_req_line,
		ring_req_be,
		ring_req_wdata,
		ring_req_tag,
		ring_req_nocache
	};

	wire [527:0] axi_rsp_packed = {
		axi_rsp_id,
		axi_rsp_write,
		axi_rsp_rdata,
		axi_rsp_error,
		axi_rsp_client_id,
		axi_rsp_tag,
		axi_rsp_nocache
	};

	wire [522:0] dc_rsp_packed;
	wire [522:0] cp_rsp_packed;
	wire [526:0] unit_rsp_packed;
	wire [654:0] axi_req_packed;

	atg_mc_core u_core (
		.clk            (clk),
		.rst_n          (rst_n),
		.ctrl_r         (ctrl_packed),
		.ctrl_r_vld     (ctrl_valid),
		.ctrl_r_rdy     (ctrl_ready),
		.dc_req_r       (dc_req_packed),
		.dc_req_r_vld   (dc_req_valid),
		.dc_req_r_rdy   (dc_req_ready),
		.dc_rsp_s       (dc_rsp_packed),
		.dc_rsp_s_vld   (dc_rsp_valid),
		.dc_rsp_s_rdy   (dc_rsp_ready),
		.cp_req_r       (cp_req_packed),
		.cp_req_r_vld   (cp_req_valid),
		.cp_req_r_rdy   (cp_req_ready),
		.cp_rsp_s       (cp_rsp_packed),
		.cp_rsp_s_vld   (cp_rsp_valid),
		.cp_rsp_s_rdy   (cp_rsp_ready),
		.ring_req_r     (ring_req_packed),
		.ring_req_r_vld (ring_req_valid),
		.ring_req_r_rdy (ring_req_ready),
		.unit_rsp_s     (unit_rsp_packed),
		.unit_rsp_s_vld (unit_rsp_valid),
		.unit_rsp_s_rdy (unit_rsp_ready),
		.axi_req_s      (axi_req_packed),
		.axi_req_s_vld  (axi_req_valid),
		.axi_req_s_rdy  (axi_req_ready),
		.axi_rsp_r      (axi_rsp_packed),
		.axi_rsp_r_vld  (axi_rsp_valid),
		.axi_rsp_r_rdy  (axi_rsp_ready),
		.mc_idle_s      (mc_idle),
		.mc_idle_s_vld  (mc_idle_valid),
		.mc_idle_s_rdy  (mc_idle_ready)
	);

	/* MSB-first boundary struct unpack */
	assign dc_rsp_write       = dc_rsp_packed[522];
	assign dc_rsp_tag         = dc_rsp_packed[521:514];
	assign dc_rsp_rdata       = dc_rsp_packed[513:2];
	assign dc_rsp_error       = dc_rsp_packed[1];
	assign dc_rsp_nocache     = dc_rsp_packed[0];

	assign cp_rsp_write       = cp_rsp_packed[522];
	assign cp_rsp_tag         = cp_rsp_packed[521:514];
	assign cp_rsp_rdata       = cp_rsp_packed[513:2];
	assign cp_rsp_error       = cp_rsp_packed[1];
	assign cp_rsp_nocache     = cp_rsp_packed[0];

	assign unit_rsp_client_id = unit_rsp_packed[526:523];
	assign unit_rsp_write     = unit_rsp_packed[522];
	assign unit_rsp_tag       = unit_rsp_packed[521:514];
	assign unit_rsp_rdata     = unit_rsp_packed[513:2];
	assign unit_rsp_error     = unit_rsp_packed[1];
	assign unit_rsp_nocache   = unit_rsp_packed[0];

	assign axi_req_id         = axi_req_packed[654];
	assign axi_req_write      = axi_req_packed[653];
	assign axi_req_addr       = axi_req_packed[652:589];
	assign axi_req_wstrb      = axi_req_packed[588:525];
	assign axi_req_wdata      = axi_req_packed[524:13];
	assign axi_req_client_id  = axi_req_packed[12:9];
	assign axi_req_tag        = axi_req_packed[8:1];
	assign axi_req_nocache    = axi_req_packed[0];

endmodule
`default_nettype wire
