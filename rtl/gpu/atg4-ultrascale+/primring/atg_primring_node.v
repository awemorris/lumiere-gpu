/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_primring_node: One node of the Type C primitive ring (spec/atg4.md §8.6).
 *
 * Carries primitive/end-mark messages from source GPCs to destination GPCs
 * (with multicast dst_mask) and slot-return credits back to the source GPC.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_primring_node #(
	parameter NGPC = 2,
	parameter GPC_W = (NGPC <= 2) ? 1 : ((NGPC <= 4) ? 2 : 3),
	parameter [GPC_W-1:0] GPC_ID = 0,
	parameter MSG_W = 2792
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,

	/* Local TX (from atg_prim_send) */
	input wire tx_valid,
	output wire tx_ready,
	input wire [NGPC-1:0] tx_dst_mask,
	input wire [MSG_W-1:0] tx_msg,

	/* Local RX (to atg_prim_slots) */
	output reg rx_valid,
	output reg [GPC_W-1:0] rx_src,
	output reg [MSG_W-1:0] rx_msg,

	/* Local slot-return from atg_prim_slots -> ring */
	input wire lret_valid,
	output wire lret_ready,
	input wire [GPC_W-1:0] lret_dst,

	/* Local slot-return from ring -> atg_prim_send */
	output reg tx_ret_valid,
	output reg [GPC_W-1:0] tx_ret_dst,

	/* Ring forward channel (in -> out) */
	input wire rin_valid,
	input wire [GPC_W-1:0] rin_src,
	input wire [NGPC-1:0] rin_dst_mask,
	input wire [MSG_W-1:0] rin_msg,
	output reg rout_valid,
	output reg [GPC_W-1:0] rout_src,
	output reg [NGPC-1:0] rout_dst_mask,
	output reg [MSG_W-1:0] rout_msg,

	/* Ring return channel (in -> out) */
	input wire rret_in_valid,
	input wire [GPC_W-1:0] rret_in_src,
	input wire [GPC_W-1:0] rret_in_dst,
	output reg rret_out_valid,
	output reg [GPC_W-1:0] rret_out_src,
	output reg [GPC_W-1:0] rret_out_dst
);
	localparam [NGPC-1:0] SELF_MASK = ({{(NGPC-1){1'b0}}, 1'b1} << GPC_ID);
	wire rin_for_me = rin_valid && rin_dst_mask[GPC_ID];
	wire [NGPC-1:0] rin_rem_mask = rin_dst_mask & ~SELF_MASK;
	wire rin_fwd = rin_valid && (|rin_rem_mask);

	wire [NGPC-1:0] tx_rem_mask = tx_dst_mask & ~SELF_MASK;
	wire tx_for_me = tx_valid && tx_dst_mask[GPC_ID];
	wire tx_fwd = tx_valid && (|tx_rem_mask);

	/* Forward ring priority over local injection (prevents ring deadlock and self-drop) */
	assign tx_ready = !rin_fwd && !(rin_for_me && tx_dst_mask[GPC_ID]);

	/* Return channel: ring return has priority over local return */
	wire rret_for_me = rret_in_valid && (rret_in_dst == GPC_ID);
	wire rret_fwd = rret_in_valid && !rret_for_me;
	assign lret_ready = !rret_fwd && !(rret_for_me && (lret_dst == GPC_ID));

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rx_valid       <= 1'b0;
			rx_src         <= {GPC_W{1'b0}};
			rx_msg         <= {MSG_W{1'b0}};
			rout_valid     <= 1'b0;
			rout_src       <= {GPC_W{1'b0}};
			rout_dst_mask  <= {NGPC{1'b0}};
			rout_msg       <= {MSG_W{1'b0}};
			tx_ret_valid   <= 1'b0;
			tx_ret_dst     <= {GPC_W{1'b0}};
			rret_out_valid <= 1'b0;
			rret_out_src   <= {GPC_W{1'b0}};
			rret_out_dst   <= {GPC_W{1'b0}};
		end else if (sess_abort) begin
			rx_valid       <= 1'b0;
			rout_valid     <= 1'b0;
			tx_ret_valid   <= 1'b0;
			rret_out_valid <= 1'b0;
		end else begin
			/* Local RX: ring delivery or local loopback */
			if (rin_for_me) begin
				rx_valid <= 1'b1;
				rx_src   <= rin_src;
				rx_msg   <= rin_msg;
			end else if (tx_for_me && tx_ready) begin
				rx_valid <= 1'b1;
				rx_src   <= GPC_ID;
				rx_msg   <= tx_msg;
			end else begin
				rx_valid <= 1'b0;
			end

			/* Ring forward out */
			if (rin_fwd) begin
				rout_valid    <= 1'b1;
				rout_src      <= rin_src;
				rout_dst_mask <= rin_rem_mask;
				rout_msg      <= rin_msg;
			end else if (tx_fwd) begin
				rout_valid    <= 1'b1;
				rout_src      <= GPC_ID;
				rout_dst_mask <= tx_rem_mask;
				rout_msg      <= tx_msg;
			end else begin
				rout_valid    <= 1'b0;
			end

			/* Local slot-return notification */
			if (rret_for_me) begin
				tx_ret_valid <= 1'b1;
				tx_ret_dst   <= rret_in_src;
			end else if (lret_valid && lret_ready && (lret_dst == GPC_ID)) begin
				tx_ret_valid <= 1'b1;
				tx_ret_dst   <= GPC_ID;
			end else begin
				tx_ret_valid <= 1'b0;
			end

			/* Ring return out */
			if (rret_fwd) begin
				rret_out_valid <= 1'b1;
				rret_out_src   <= rret_in_src;
				rret_out_dst   <= rret_in_dst;
			end else if (lret_valid && lret_ready && (lret_dst != GPC_ID)) begin
				rret_out_valid <= 1'b1;
				rret_out_src   <= GPC_ID;
				rret_out_dst   <= lret_dst;
			end else begin
				rret_out_valid <= 1'b0;
			end
		end
	end
endmodule

`default_nettype wire
