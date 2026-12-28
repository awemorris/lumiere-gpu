/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop_skid: fanout-buffered register slice / skid buffer for ROP.
 * Compliant with ASIC 5nm 1.5 GHz / Kintex-7 fanout <= 16 limits.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rop_skid #(
	parameter W = 32
) (
	input wire clk,
	input wire rst_n,

	input wire in_valid,
	output wire in_ready,
	input wire [W-1:0] in_data,

	output wire out_valid,
	input wire out_ready,
	output wire [W-1:0] out_data
);
	am_skid #(.W(W), .RST_DATA(0)) u_asic_skid (
		.clk(clk),
		.rst_n(rst_n),
		.in_valid(in_valid),
		.in_ready(in_ready),
		.in_data(in_data),
		.out_valid(out_valid),
		.out_ready(out_ready),
		.out_data(out_data)
	);

endmodule

module atg_rop_skid_rep #(
	parameter W = 563,
	parameter R_W = 10
) (
	input wire clk,
	input wire rst_n,

	input wire in_valid,
	output reg in_ready,
	input wire [W-1:0] in_data,

	output reg out_valid,
	input wire [R_W-1:0] out_ready_vec,
	output wire [W-1:0] out_data
);
	localparam SLICE_W = (R_W >= 10) ? (R_W - 1) : R_W;
	localparam CTRL_R  = R_W - 1;
	reg skid_valid;
	localparam NUM_SLICES = (W + 15) / 16;

	reg [W-1:0] r_out_data;
	reg [W-1:0] r_skid_data;
	assign out_data = r_out_data;

	wire [R_W-1:0] in_valid_g;
	localparam integer SL_W_A = 7;
	localparam integer GRP_SZ_A = 6;
	localparam integer NUM_SL_A = (W + SL_W_A - 1) / SL_W_A;
	localparam integer N_GRP_A = (NUM_SL_A + GRP_SZ_A - 1) / GRP_SZ_A;
	(* keep = "true", dont_touch = "true" *) reg [NUM_SL_A-1:0] skid_valid_sl;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP_A-1:0] skid_valid_g, out_valid_g, in_ready_g;
	genvar gr, si;
	generate
		for (gr = 0; gr < R_W; gr = gr + 1) begin : g_iv
			assign in_valid_g[gr] = in_valid;
		end
	endgenerate

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			in_ready   <= 1'b1;
			out_valid  <= 1'b0;
			skid_valid <= 1'b0;
		end else begin
			if (skid_valid) begin
				if (out_ready_vec[CTRL_R]) begin
					out_valid  <= 1'b1;
					skid_valid <= 1'b0;
					in_ready   <= 1'b1;
				end
			end else begin
				if (out_ready_vec[CTRL_R] || !out_valid) begin
					out_valid <= in_valid_g[CTRL_R];
				end else if (in_valid_g[CTRL_R] && in_ready) begin
					skid_valid <= 1'b1;
					in_ready   <= 1'b0;
				end
			end
		end
	end

	generate
		for (gr = 0; gr < N_GRP_A; gr = gr + 1) begin : g_ctrl_a
			localparam integer R_G = gr % R_W;
			wire g_in_rdy_w   = in_valid_g[R_G] && in_ready_g[gr];
			wire g_pass_ok_w  = out_ready_vec[R_G] || !out_valid_g[gr];
			wire g_clr_skid_w = skid_valid_g[gr] && out_ready_vec[R_G];
			wire g_set_skid_w = !skid_valid_g[gr] && !g_pass_ok_w && g_in_rdy_w;
			wire g_skid_nxt_w = !out_ready_vec[R_G] && (skid_valid_g[gr] || (out_valid_g[gr] && g_in_rdy_w));
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					skid_valid_g[gr] <= 1'b0;
					out_valid_g[gr]  <= 1'b0;
					in_ready_g[gr]   <= 1'b1;
				end else begin
					skid_valid_g[gr] <= g_skid_nxt_w;
					in_ready_g[gr]   <= !g_skid_nxt_w;
					if (skid_valid_g[gr] ? out_ready_vec[R_G] : g_pass_ok_w)
						out_valid_g[gr] <= skid_valid_g[gr] ? 1'b1 : in_valid_g[R_G];
				end
			end
		end

		for (si = 0; si < NUM_SL_A; si = si + 1) begin : g_slice
			localparam LO = si * SL_W_A;
			localparam HI = (si == NUM_SL_A - 1) ? (W - 1) : (si * SL_W_A + SL_W_A - 1);
			localparam integer G_IDX = si / GRP_SZ_A;
			wire g_clr_w  = g_ctrl_a[G_IDX].g_clr_skid_w;
			wire g_set_w  = g_ctrl_a[G_IDX].g_set_skid_w;
			wire g_inr_w  = g_ctrl_a[G_IDX].g_in_rdy_w;
			wire g_pass_w = g_ctrl_a[G_IDX].g_pass_ok_w;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					skid_valid_sl[si] <= 1'b0;
				else if (g_clr_w)
					skid_valid_sl[si] <= 1'b0;
				else if (g_set_w)
					skid_valid_sl[si] <= 1'b1;
			end
			wire ld_out_b  = (g_clr_w && skid_valid_sl[si]) || (!skid_valid_sl[si] && g_inr_w && g_pass_w);
			wire ld_skid_b = g_inr_w && !skid_valid_sl[si];
			always @(posedge clk) begin
				if (ld_skid_b)
					r_skid_data[HI:LO] <= in_data[HI:LO];
				if (ld_out_b)
					r_out_data[HI:LO] <= skid_valid_sl[si] ? r_skid_data[HI:LO] : in_data[HI:LO];
			end
		end

	endgenerate

endmodule

`default_nettype wire
