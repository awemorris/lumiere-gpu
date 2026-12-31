/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_primring: Primitive network connecting NGPC GPCs (spec/atg4.md §8.6).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_primring #(
	parameter NGPC = 2,
	parameter GPC_W = (NGPC <= 2) ? 1 : ((NGPC <= 4) ? 2 : 3),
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
	wire [NGPC-1:0] r_valid;
	wire [GPC_W-1:0] r_src [0:NGPC-1];
	wire [NGPC-1:0] r_dst_mask [0:NGPC-1];
	wire [MSG_W-1:0] r_msg [0:NGPC-1];

	wire [NGPC-1:0] rr_valid;
	wire [GPC_W-1:0] rr_src [0:NGPC-1];
	wire [GPC_W-1:0] rr_dst [0:NGPC-1];

	genvar gg;
	generate
	for (gg = 0; gg < NGPC; gg = gg + 1) begin : g_node
		localparam integer PREV = (gg == 0) ? (NGPC - 1) : (gg - 1);
		atg_primring_node #(
			.NGPC(NGPC), .GPC_W(GPC_W), .GPC_ID(gg[GPC_W-1:0]), .MSG_W(MSG_W)
		) u_node (
			.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort),
			.tx_valid(tx_valid[gg]),
			.tx_ready(tx_ready[gg]),
			.tx_dst_mask(tx_dst_mask[gg*NGPC +: NGPC]),
			.tx_msg(tx_msg[gg*MSG_W +: MSG_W]),
			.rx_valid(rx_valid[gg]),
			.rx_src(rx_src[gg*GPC_W +: GPC_W]),
			.rx_msg(rx_msg[gg*MSG_W +: MSG_W]),
			.lret_valid(lret_valid[gg]),
			.lret_ready(lret_ready[gg]),
			.lret_dst(lret_dst[gg*GPC_W +: GPC_W]),
			.tx_ret_valid(tx_ret_valid[gg]),
			.tx_ret_dst(tx_ret_dst[gg*GPC_W +: GPC_W]),
			.rin_valid(r_valid[PREV]),
			.rin_src(r_src[PREV]),
			.rin_dst_mask(r_dst_mask[PREV]),
			.rin_msg(r_msg[PREV]),
			.rout_valid(r_valid[gg]),
			.rout_src(r_src[gg]),
			.rout_dst_mask(r_dst_mask[gg]),
			.rout_msg(r_msg[gg]),
			.rret_in_valid(rr_valid[PREV]),
			.rret_in_src(rr_src[PREV]),
			.rret_in_dst(rr_dst[PREV]),
			.rret_out_valid(rr_valid[gg]),
			.rret_out_src(rr_src[gg]),
			.rret_out_dst(rr_dst[gg])
		);
	end
	endgenerate
endmodule

`default_nettype wire
