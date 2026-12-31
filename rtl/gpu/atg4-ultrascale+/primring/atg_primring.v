/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_primring: 256-bit beat-based primitive network connecting NGPC GPCs
 * (spec/atg4.md §8.6, §8.7).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_primring #(
	parameter NGPC = 2,
	parameter GPC_W = (NGPC <= 2) ? 1 : ((NGPC <= 4) ? 2 : 3),
	parameter BEAT_W = 256,
	parameter MSG_W = 2792
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,

	/* Per-GPC TX */
	input wire [NGPC-1:0] tx_valid,
	output wire [NGPC-1:0] tx_ready,
	input wire [NGPC*NGPC-1:0] tx_dst_mask,
	input wire [NGPC*MSG_W-1:0] tx_msg,

	/* Per-GPC RX */
	output wire [NGPC-1:0] rx_valid,
	output wire [NGPC*GPC_W-1:0] rx_src,
	output wire [NGPC*MSG_W-1:0] rx_msg,

	/* Per-GPC slot-return */
	input wire [NGPC-1:0] lret_valid,
	output wire [NGPC-1:0] lret_ready,
	input wire [NGPC*GPC_W-1:0] lret_dst,
	output wire [NGPC-1:0] tx_ret_valid,
	output wire [NGPC*GPC_W-1:0] tx_ret_dst
);
	wire [NGPC-1:0] r_valid, r_ready, r_last;
	wire [GPC_W-1:0] r_src [0:NGPC-1];
	wire [NGPC-1:0] r_dst_mask [0:NGPC-1];
	wire [BEAT_W-1:0] r_data [0:NGPC-1];

	wire [NGPC-1:0] rr_valid;
	wire [GPC_W-1:0] rr_src [0:NGPC-1];
	wire [GPC_W-1:0] rr_dst [0:NGPC-1];

	genvar gg;
	generate
	for (gg = 0; gg < NGPC; gg = gg + 1) begin : g_node
		localparam integer PREV = (gg == 0) ? (NGPC - 1) : (gg - 1);

		wire tx_b_valid, tx_b_ready, tx_b_last;
		wire [BEAT_W-1:0] tx_b_data;
		reg [NGPC-1:0] tx_b_mask_r;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				tx_b_mask_r <= {NGPC{1'b0}};
			else if (sess_abort)
				tx_b_mask_r <= {NGPC{1'b0}};
			else if (tx_valid[gg] && tx_ready[gg])
				tx_b_mask_r <= tx_dst_mask[gg*NGPC +: NGPC];
		end

		wire rx_b_valid, rx_b_ready, rx_b_last;
		wire [GPC_W-1:0] rx_b_src;
		wire [BEAT_W-1:0] rx_b_data;
		reg [GPC_W-1:0] rx_b_src_r;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				rx_b_src_r <= {GPC_W{1'b0}};
			else if (rx_b_valid && rx_b_last)
				rx_b_src_r <= rx_b_src;
		end
		assign rx_src[gg*GPC_W +: GPC_W] = rx_b_src_r;

		atg_primring_stop #(
			.MSG_W(MSG_W), .BEAT_W(BEAT_W)
		) u_stop (
			.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort),
			.tx_in_valid(tx_valid[gg]),
			.tx_in_ready(tx_ready[gg]),
			.tx_in_msg(tx_msg[gg*MSG_W +: MSG_W]),
			.tx_beat_valid(tx_b_valid),
			.tx_beat_ready(tx_b_ready),
			.tx_beat_data(tx_b_data),
			.tx_beat_last(tx_b_last),
			.rx_beat_valid(rx_b_valid),
			.rx_beat_ready(rx_b_ready),
			.rx_beat_data(rx_b_data),
			.rx_beat_last(rx_b_last),
			.rx_out_valid(rx_valid[gg]),
			.rx_out_ready(1'b1),
			.rx_out_msg(rx_msg[gg*MSG_W +: MSG_W])
		);

		atg_primring_node #(
			.NGPC(NGPC), .GPC_W(GPC_W), .GPC_ID(gg[GPC_W-1:0]), .BEAT_W(BEAT_W)
		) u_node (
			.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort),
			.tx_valid(tx_b_valid),
			.tx_ready(tx_b_ready),
			.tx_dst_mask(tx_b_mask_r),
			.tx_data(tx_b_data),
			.tx_last(tx_b_last),
			.rx_valid(rx_b_valid),
			.rx_src(rx_b_src),
			.rx_data(rx_b_data),
			.rx_last(rx_b_last),
			.lret_valid(lret_valid[gg]),
			.lret_ready(lret_ready[gg]),
			.lret_dst(lret_dst[gg*GPC_W +: GPC_W]),
			.tx_ret_valid(tx_ret_valid[gg]),
			.tx_ret_dst(tx_ret_dst[gg*GPC_W +: GPC_W]),
			.rin_valid(r_valid[PREV]),
			.rin_ready(r_ready[PREV]),
			.rin_src(r_src[PREV]),
			.rin_dst_mask(r_dst_mask[PREV]),
			.rin_data(r_data[PREV]),
			.rin_last(r_last[PREV]),
			.rout_valid(r_valid[gg]),
			.rout_ready(r_ready[gg]),
			.rout_src(r_src[gg]),
			.rout_dst_mask(r_dst_mask[gg]),
			.rout_data(r_data[gg]),
			.rout_last(r_last[gg]),
			.rret_in_valid(rr_valid[PREV]),
			.rret_in_src(rr_src[PREV]),
			.rret_in_dst(rr_dst[PREV]),
			.rret_out_valid(rr_valid[gg]),
			.rret_out_src(rr_src[gg]),
			.rret_out_dst(rr_dst[gg])
		);

		wire unused_rx_br = rx_b_ready;
	end
	endgenerate
endmodule

`default_nettype wire
