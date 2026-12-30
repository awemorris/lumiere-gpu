/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_prim_send: Type C primitive sender (spec/atg4.md §8.6, §8.7).
 *
 * Packs clipped triangles from atg_rx_front into primring messages, manages
 * per-destination slot credits, and emits an end_mark to all GPCs at the
 * end of each run.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_prim_send #(
	parameter NGPC = 2,
	parameter GPC_W = (NGPC <= 2) ? 1 : ((NGPC <= 4) ? 2 : 3),
	parameter SLOTS_PER_SRC = 8,
	parameter MSG_W = 808
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,

	/* From atg_rx_front */
	input wire run_start,
	input wire front_busy,
	input wire cl_valid,
	output wire cl_ready,
	input wire [701:0] cl_tri,
	input wire [31:0] cl_prim_id,
	input wire [31:0] cl_layer,
	input wire [31:0] cl_vp_idx,
	input wire [3:0] cl_sel_vp,
	input wire [3:0] cl_sel_sc,
	input wire cl_last,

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

	reg run_active_r;
	reg end_pend_r;

	wire all_cred_ok = &cred_ok;
	wire send_end  = end_pend_r && all_cred_ok;
	wire send_prim = !end_pend_r && cl_valid && all_cred_ok;

	assign tx_valid    = (send_end || send_prim) && !sess_abort;
	assign tx_dst_mask = {NGPC{1'b1}};
	assign tx_msg      = send_end ?
		{1'b1, {(MSG_W-1){1'b0}}} :
		{1'b0, cl_last, cl_sel_sc, cl_sel_vp, cl_vp_idx, cl_layer, cl_prim_id, cl_tri};
	assign cl_ready    = !end_pend_r && all_cred_ok && tx_ready && !sess_abort;
	assign busy        = run_active_r || end_pend_r || cl_valid;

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
			run_active_r <= 1'b0;
			end_pend_r   <= 1'b0;
		end else if (sess_abort) begin
			for (i = 0; i < NGPC; i = i + 1)
				credit[i] <= SLOTS_PER_SRC[CRED_W-1:0];
			run_active_r <= 1'b0;
			end_pend_r   <= 1'b0;
		end else begin
			for (i = 0; i < NGPC; i = i + 1)
				credit[i] <= cred_nxt[i];

			if (run_start)
				run_active_r <= 1'b1;
			else if (run_active_r && !front_busy && !cl_valid)
				run_active_r <= 1'b0;

			if (send_end && tx_ready)
				end_pend_r <= 1'b0;
			else if (run_active_r && !front_busy && !cl_valid && !end_pend_r)
				end_pend_r <= 1'b1;
		end
	end
endmodule

`default_nettype wire
