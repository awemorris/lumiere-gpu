/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * bank65_probe: the smallest design that puts the XCKU5P board's LVDS HDMI0
 * outputs and 1.2 V standards of the DDR4 into Bank 65 together, to see in
 * minutes which Vivado checks the pair raises (bank65_probe.tcl).  Not for
 * the board: the bitstream is never written to a device.
 */

`timescale 1ns / 1ps
`default_nettype none

module bank65_probe (
	input wire sys_clk,
	input wire cpu_reset,
	input wire ddr4_clk_p,
	input wire ddr4_clk_n,
	output wire [1:0] ddr4_addr,
	output wire [2:0] hdmi_tmds_p,
	output wire [2:0] hdmi_tmds_n,
	output wire hdmi_tmds_clk_p,
	output wire hdmi_tmds_clk_n
);
	wire clk, refc;
	reg [3:0] cnt = 4'd0;
	reg [1:0] rcnt = 2'd0;

	BUFG sys_bufg (.I(sys_clk), .O(clk));
	IBUFDS ref_buf (.I(ddr4_clk_p), .IB(ddr4_clk_n), .O(refc));

	always @(posedge clk)
		cnt <= cpu_reset ? 4'd0 : cnt + 4'd1;
	always @(posedge refc)
		rcnt <= rcnt + 2'd1;
	assign ddr4_addr = rcnt;

	genvar g;
	generate
		for (g = 0; g < 4; g = g + 1) begin : g_tx
			wire q;
			ODDRE1 #(.SRVAL(1'b0)) oddr (.Q(q), .C(clk), .D1(cnt[g]), .D2(!cnt[g]), .SR(1'b0));
			if (g < 3) begin : g_d
				OBUFDS obuf (.I(q), .O(hdmi_tmds_p[g]), .OB(hdmi_tmds_n[g]));
			end else begin : g_c
				OBUFDS obuf (.I(q), .O(hdmi_tmds_clk_p), .OB(hdmi_tmds_clk_n));
			end
		end
	endgenerate
endmodule

`default_nettype wire
