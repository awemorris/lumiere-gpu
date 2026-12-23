/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_amb_noc_core: Stage 3 ASIC-optimized MC AMBA NoC responder & arbiter.
 *   - Class E (valid/ready elastic boundary) via am_skid (Feedthrough = 0)
 *   - 2-stage async-assert / sync-deassert reset tree (core_rst_s0_q -> core_rst_s1_q)
 *   - Reset-free datapath registers (RstInD/EN = 0)
 *   - cmos3 <= 12 (13 FO4)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_amb_noc_core (
	input  wire         clk,
	input  wire         rst_n,
	input  wire [324:0] _amb_req_r,
	input  wire         _amb_req_r_vld,
	input  wire         _amb_rsp_s_rdy,
	output wire         _amb_req_r_rdy,
	output wire [265:0] _amb_rsp_s,
	output wire         _amb_rsp_s_vld
);
	/* 2-stage reset tree */
	reg core_rst_s0_q;
	reg core_rst_s1_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			core_rst_s0_q <= 1'b0;
			core_rst_s1_q <= 1'b0;
		end else begin
			core_rst_s0_q <= 1'b1;
			core_rst_s1_q <= core_rst_s0_q;
		end
	end

	/* Input & Output elastic skid buffers (Feedthrough = 0) */
	wire         in_valid;
	wire         in_ready;
	wire         in_skid_rdy;
	wire [324:0] in_data;

	am_skid #(.W(325), .RST_DATA(0)) u_in_skid (
		.clk(clk), .rst_n(core_rst_s1_q),
		.in_valid(_amb_req_r_vld), .in_ready(in_skid_rdy), .in_data(_amb_req_r),
		.out_valid(in_valid), .out_ready(in_ready), .out_data(in_data)
	);
	assign _amb_req_r_rdy = in_skid_rdy & core_rst_s1_q;

	reg          out_valid_q;
	wire         out_ready;
	reg  [265:0] out_data_q;

	am_skid #(.W(266), .RST_DATA(0)) u_out_skid (
		.clk(clk), .rst_n(core_rst_s1_q),
		.in_valid(out_valid_q), .in_ready(out_ready), .in_data(out_data_q),
		.out_valid(_amb_rsp_s_vld), .out_ready(_amb_rsp_s_rdy), .out_data(_amb_rsp_s)
	);

	/* Unpack AmbReq (325b): {write[324], line[323:297], be[296:265], wdata[264:9], tag[8:1], chk[0]} */
	wire         req_write = in_data[324];
	wire [26:0]  req_line  = in_data[323:297];
	wire [255:0] req_wdata = in_data[264:9];
	wire [7:0]   req_tag   = in_data[8:1];

	/* Aperture check: [0x0000_0000, 0x1000_0000) -> line[26:23] == 4'd0 (addr = {line, 5'd0}) */
	wire in_aper = (req_line[26:23] == 4'd0);

	/* Single-cycle pipeline stage */
	wire fire_in = in_valid && in_ready;
	assign in_ready = !out_valid_q || out_ready;

	always @(posedge clk or negedge core_rst_s1_q) begin
		if (!core_rst_s1_q) begin
			out_valid_q <= 1'b0;
		end else begin
			if (fire_in) begin
				out_valid_q <= 1'b1;
			end else if (out_ready) begin
				out_valid_q <= 1'b0;
			end
		end
	end

	/* Reset-free datapath registers */
	always @(posedge clk) begin
		if (fire_in) begin
			out_data_q <= {
				req_write,
				req_tag,
				req_write ? req_wdata : 256'd0,
				!in_aper
			};
		end
	end

	wire unused_ok = &{1'b0, in_data[296:265], in_data[0], req_line[22:0]};
endmodule

`default_nettype wire
