/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_prim_send: Type C primitive sender (spec/atg4.md §8.5, §8.6, §8.7).
 *
 * Packs setup triangles from atg_rx_setup into primring messages, computes the
 * 64x64 tile destination mask via atg_rx_tile_mask, manages per-destination
 * slot credits, and emits an end_mark to all GPCs at the end of each run.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_prim_send #(
	parameter NGPC = 2,
	parameter GPC_W = (NGPC <= 2) ? 1 : ((NGPC <= 4) ? 2 : 3),
	parameter SLOTS_PER_SRC = 8,
	parameter MSG_W = 866
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,

	/* From atg_rx_setup */
	input wire sp_valid,
	output wire sp_ready,
	input wire [767:0] sp_tri,
	input wire [31:0] sp_prim_id,
	input wire [31:0] sp_layer,
	input wire [31:0] sp_vp_idx,
	input wire sp_last,

	/* Run end mark from atg_rx_front (after setup drains) */
	input wire end_valid,
	output wire end_ready,

	/* To atg_primring */
	output wire tx_valid,
	input wire tx_ready,
	output wire [NGPC-1:0] tx_dst_mask,
	output wire [MSG_W-1:0] tx_msg,

	/* Slot returns from atg_primring */
	input wire tx_ret_valid,
	input wire [GPC_W-1:0] tx_ret_dst,

	output wire busy
);
	localparam CRED_W = 5;
	reg [CRED_W-1:0] credit [0:NGPC-1];
	wire [NGPC-1:0] cred_ok;
	wire [CRED_W-1:0] cred_nxt [0:NGPC-1];
	wire [NGPC-1:0] cred_co;

	/* Tile bounding box from sp_tri[351:288] = {by1, bx1, by0, bx0} (exclusive max) */
	wire [15:0] bx0 = sp_tri[303:288];
	wire [15:0] by0 = sp_tri[319:304];
	wire [15:0] bx1 = sp_tri[335:320];
	wire [15:0] by1 = sp_tri[351:336];
	wire [15:0] bx1_m1, by1_m1;
	wire bx_bo, by_bo;
	am_sub #(.W(16)) u_bx1_m1 (.a(bx1), .b(16'd1), .bi(1'b0), .d(bx1_m1), .bo(bx_bo));
	am_sub #(.W(16)) u_by1_m1 (.a(by1), .b(16'd1), .bi(1'b0), .d(by1_m1), .bo(by_bo));

	wire bbox_empty = (bx1 <= bx0) || (by1 <= by0);
	wire [11:0] min_tx = {2'b00, bx0[15:6]};
	wire [11:0] min_ty = {2'b00, by0[15:6]};
	wire [11:0] max_tx = bbox_empty ? min_tx : {2'b00, bx1_m1[15:6]};
	wire [11:0] max_ty = bbox_empty ? min_ty : {2'b00, by1_m1[15:6]};

	wire [NGPC-1:0] tile_dst_mask;
	atg_rx_tile_mask #(.NGPC(NGPC)) u_tmask (
		.min_tx(min_tx), .min_ty(min_ty),
		.max_tx(max_tx), .max_ty(max_ty),
		.dst_mask(tile_dst_mask)
	);

	wire all_cred_ok = &cred_ok;
	wire send_end  = end_valid && all_cred_ok;
	wire drop_prim = !end_valid && sp_valid && (bbox_empty || (tile_dst_mask == {NGPC{1'b0}}));
	wire send_prim = !end_valid && sp_valid && !bbox_empty && (tile_dst_mask != {NGPC{1'b0}}) && all_cred_ok;

	assign tx_valid    = (send_end || send_prim) && !sess_abort;
	assign tx_dst_mask = send_end ? {NGPC{1'b1}} : tile_dst_mask;
	assign tx_msg      = send_end ?
		{1'b1, {(MSG_W-1){1'b0}}} :
		{1'b0, sp_last, sp_vp_idx, sp_layer, sp_prim_id, sp_tri};
	assign end_ready   = all_cred_ok && tx_ready && !sess_abort;
	assign sp_ready    = !end_valid && (drop_prim || (all_cred_ok && tx_ready)) && !sess_abort;
	assign busy        = sp_valid || end_valid;

	wire tx_fire = tx_valid && tx_ready;

	genvar gd;
	generate
	for (gd = 0; gd < NGPC; gd = gd + 1) begin : g_cred
		wire dec_w = tx_fire && tx_dst_mask[gd];
		wire inc_w = tx_ret_valid && (tx_ret_dst == gd[GPC_W-1:0]);
		reg [CRED_W-1:0] delta_w;
		always @(*) begin
			case ({dec_w, inc_w})
			2'b10:   delta_w = {CRED_W{1'b1}};              /* -1 */
			2'b01:   delta_w = {{(CRED_W-1){1'b0}}, 1'b1};  /* +1 */
			default: delta_w = {CRED_W{1'b0}};
			endcase
		end
		am_add #(.W(CRED_W)) u_cred_add (
			.a(credit[gd]), .b(delta_w), .ci(1'b0),
			.s(cred_nxt[gd]), .co(cred_co[gd])
		);
		assign cred_ok[gd] = (credit[gd] != {CRED_W{1'b0}});
	end
	endgenerate

	integer i;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			for (i = 0; i < NGPC; i = i + 1)
				credit[i] <= SLOTS_PER_SRC[CRED_W-1:0];
		end else if (sess_abort) begin
			for (i = 0; i < NGPC; i = i + 1)
				credit[i] <= SLOTS_PER_SRC[CRED_W-1:0];
		end else begin
			for (i = 0; i < NGPC; i = i + 1)
				credit[i] <= cred_nxt[i];
		end
	end

	wire unused_ok = &{1'b0, bx_bo, by_bo, bx1_m1[5:0], by1_m1[5:0], bx0[5:0], by0[5:0], cred_co};
endmodule

`default_nettype wire
