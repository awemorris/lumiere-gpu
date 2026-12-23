/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_fabric_amb_mux_core: Stage 3 ASIC-optimized 2-to-1 AMBA NoC Mux.
 *   - Class E (valid/ready elastic boundary) via am_skid (Feedthrough = 0)
 *   - 2-stage async-assert / sync-deassert reset tree (core_rst_s0_q -> core_rst_s1_q)
 *   - Reset-free datapath registers (RstInD/EN = 0)
 *   - cmos3 <= 12 (13 FO4)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_fabric_amb_mux_core (
	input  wire         clk,
	input  wire         rst_n,
	input  wire [324:0] _c0_req_r,
	input  wire         _c0_req_r_vld,
	input  wire [324:0] _c1_req_r,
	input  wire         _c1_req_r_vld,
	input  wire         _up_req_s_rdy,
	input  wire [265:0] _up_rsp_r,
	input  wire         _up_rsp_r_vld,
	input  wire         _c0_rsp_s_rdy,
	input  wire         _c1_rsp_s_rdy,
	output wire         _c0_req_r_rdy,
	output wire         _c1_req_r_rdy,
	output wire [324:0] _up_req_s,
	output wire         _up_req_s_vld,
	output wire         _up_rsp_r_rdy,
	output wire [265:0] _c0_rsp_s,
	output wire         _c0_rsp_s_vld,
	output wire [265:0] _c1_rsp_s,
	output wire         _c1_rsp_s_vld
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
	wire         c0_vld, c0_rdy, c0_skid_rdy;
	wire [324:0] c0_dat;
	am_skid #(.W(325), .RST_DATA(0)) u_c0_req_skid (
		.clk(clk), .rst_n(core_rst_s1_q),
		.in_valid(_c0_req_r_vld), .in_ready(c0_skid_rdy), .in_data(_c0_req_r),
		.out_valid(c0_vld), .out_ready(c0_rdy), .out_data(c0_dat)
	);
	assign _c0_req_r_rdy = c0_skid_rdy & core_rst_s1_q;

	wire         c1_vld, c1_rdy, c1_skid_rdy;
	wire [324:0] c1_dat;
	am_skid #(.W(325), .RST_DATA(0)) u_c1_req_skid (
		.clk(clk), .rst_n(core_rst_s1_q),
		.in_valid(_c1_req_r_vld), .in_ready(c1_skid_rdy), .in_data(_c1_req_r),
		.out_valid(c1_vld), .out_ready(c1_rdy), .out_data(c1_dat)
	);
	assign _c1_req_r_rdy = c1_skid_rdy & core_rst_s1_q;

	wire         up_rsp_vld, up_rsp_rdy, up_rsp_skid_rdy;
	wire [265:0] up_rsp_dat;
	am_skid #(.W(266), .RST_DATA(0)) u_up_rsp_skid (
		.clk(clk), .rst_n(core_rst_s1_q),
		.in_valid(_up_rsp_r_vld), .in_ready(up_rsp_skid_rdy), .in_data(_up_rsp_r),
		.out_valid(up_rsp_vld), .out_ready(up_rsp_rdy), .out_data(up_rsp_dat)
	);
	assign _up_rsp_r_rdy = up_rsp_skid_rdy & core_rst_s1_q;

	reg          up_req_vld_q;
	wire         up_req_rdy;
	reg  [324:0] up_req_dat_q;
	am_skid #(.W(325), .RST_DATA(0)) u_up_req_skid (
		.clk(clk), .rst_n(core_rst_s1_q),
		.in_valid(up_req_vld_q), .in_ready(up_req_rdy), .in_data(up_req_dat_q),
		.out_valid(_up_req_s_vld), .out_ready(_up_req_s_rdy), .out_data(_up_req_s)
	);

	reg          c0_rsp_vld_q, c1_rsp_vld_q;
	wire         c0_rsp_rdy, c1_rsp_rdy;
	reg  [265:0] c0_rsp_dat_q, c1_rsp_dat_q;
	am_skid #(.W(266), .RST_DATA(0)) u_c0_rsp_skid (
		.clk(clk), .rst_n(core_rst_s1_q),
		.in_valid(c0_rsp_vld_q), .in_ready(c0_rsp_rdy), .in_data(c0_rsp_dat_q),
		.out_valid(_c0_rsp_s_vld), .out_ready(_c0_rsp_s_rdy), .out_data(_c0_rsp_s)
	);
	am_skid #(.W(266), .RST_DATA(0)) u_c1_rsp_skid (
		.clk(clk), .rst_n(core_rst_s1_q),
		.in_valid(c1_rsp_vld_q), .in_ready(c1_rsp_rdy), .in_data(c1_rsp_dat_q),
		.out_valid(_c1_rsp_s_vld), .out_ready(_c1_rsp_s_rdy), .out_data(_c1_rsp_s)
	);

	/* Request path: fixed priority c0 > c1 */
	wire req_can_send = !up_req_vld_q || up_req_rdy;
	wire take_c0      = c0_vld && req_can_send;
	wire take_c1      = !c0_vld && c1_vld && req_can_send;
	assign c0_rdy     = take_c0;
	assign c1_rdy     = take_c1;

	wire [324:0] win_req = take_c0 ? c0_dat : c1_dat;
	wire         win_cid = take_c0 ? 1'b0 : 1'b1;
	wire [324:0] out_req_tagged = {win_req[324:9], win_cid, win_req[7:1], win_req[0]};

	/* Response path: route by tag[7] (bit 264 of AmbRsp: {write[265], tag[264:257], rdata[256:1], error[0]}) */
	wire         rsp_cid      = up_rsp_dat[264];
	wire [265:0] rsp_untagged = {up_rsp_dat[265], 1'b0, up_rsp_dat[263:0]};
	wire         rsp_can_c0   = !c0_rsp_vld_q || c0_rsp_rdy;
	wire         rsp_can_c1   = !c1_rsp_vld_q || c1_rsp_rdy;
	wire         fire_rsp_c0  = up_rsp_vld && (rsp_cid == 1'b0) && rsp_can_c0;
	wire         fire_rsp_c1  = up_rsp_vld && (rsp_cid == 1'b1) && rsp_can_c1;
	assign up_rsp_rdy         = (rsp_cid == 1'b0) ? rsp_can_c0 : rsp_can_c1;

	always @(posedge clk or negedge core_rst_s1_q) begin
		if (!core_rst_s1_q) begin
			up_req_vld_q <= 1'b0;
			c0_rsp_vld_q <= 1'b0;
			c1_rsp_vld_q <= 1'b0;
		end else begin
			if (take_c0 || take_c1)
				up_req_vld_q <= 1'b1;
			else if (up_req_rdy)
				up_req_vld_q <= 1'b0;

			if (fire_rsp_c0)
				c0_rsp_vld_q <= 1'b1;
			else if (c0_rsp_rdy)
				c0_rsp_vld_q <= 1'b0;

			if (fire_rsp_c1)
				c1_rsp_vld_q <= 1'b1;
			else if (c1_rsp_rdy)
				c1_rsp_vld_q <= 1'b0;
		end
	end

	/* Reset-free datapath registers */
	always @(posedge clk) begin
		if (take_c0 || take_c1)
			up_req_dat_q <= out_req_tagged;
		if (fire_rsp_c0)
			c0_rsp_dat_q <= rsp_untagged;
		if (fire_rsp_c1)
			c1_rsp_dat_q <= rsp_untagged;
	end

	wire unused_ok = &{1'b0, win_req[8]};
endmodule

`default_nettype wire
