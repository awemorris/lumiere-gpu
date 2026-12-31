/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_primring_node: One 256-bit beat-level stop on the primitive network
 * ring (spec/atg4.md §8.6, §8.7).
 *
 * - Locks packet ownership (rin_in_pkt vs tx_in_pkt) until the last beat so
 *   local and ring beats never interleave mid-message.
 * - Uses a 1-beat registered skid buffer on rin so rin_ready is purely
 *   registered (no combinational loop around the ring).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_primring_node #(
	parameter NGPC = 2,
	parameter GPC_W = (NGPC <= 2) ? 1 : ((NGPC <= 4) ? 2 : 3),
	parameter [GPC_W-1:0] GPC_ID = {GPC_W{1'b0}},
	parameter BEAT_W = 256
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,

	/* Local TX beats in */
	input wire tx_valid,
	output wire tx_ready,
	input wire [NGPC-1:0] tx_dst_mask,
	input wire [BEAT_W-1:0] tx_data,
	input wire tx_last,

	/* Local RX beats out */
	output reg rx_valid,
	output reg [GPC_W-1:0] rx_src,
	output reg [BEAT_W-1:0] rx_data,
	output reg rx_last,

	/* Local slot-return in -> TX credit return out */
	input wire lret_valid,
	output wire lret_ready,
	input wire [GPC_W-1:0] lret_dst,
	output reg tx_ret_valid,
	output reg [GPC_W-1:0] tx_ret_dst,

	/* Ring data channel (in -> out) */
	input wire rin_valid,
	output wire rin_ready,
	input wire [GPC_W-1:0] rin_src,
	input wire [NGPC-1:0] rin_dst_mask,
	input wire [BEAT_W-1:0] rin_data,
	input wire rin_last,
	output reg rout_valid,
	input wire rout_ready,
	output reg [GPC_W-1:0] rout_src,
	output reg [NGPC-1:0] rout_dst_mask,
	output reg [BEAT_W-1:0] rout_data,
	output reg rout_last,

	/* Ring return channel (in -> out) */
	input wire rret_in_valid,
	input wire [GPC_W-1:0] rret_in_src,
	input wire [GPC_W-1:0] rret_in_dst,
	output reg rret_out_valid,
	output reg [GPC_W-1:0] rret_out_src,
	output reg [GPC_W-1:0] rret_out_dst
);
	localparam [NGPC-1:0] SELF_MASK = ({{(NGPC-1){1'b0}}, 1'b1} << GPC_ID);

	/* 1-beat skid for rin so rin_ready is purely registered */
	reg rin_skid_v, rin_skid_last;
	reg [GPC_W-1:0] rin_skid_src;
	reg [NGPC-1:0] rin_skid_mask;
	reg [BEAT_W-1:0] rin_skid_data;

	reg tx_in_pkt, rin_in_pkt;

	wire r_eff_valid = rin_skid_v || rin_valid;
	wire [GPC_W-1:0] r_eff_src   = rin_skid_v ? rin_skid_src  : rin_src;
	wire [NGPC-1:0]  r_eff_mask  = rin_skid_v ? rin_skid_mask : rin_dst_mask;
	wire [BEAT_W-1:0] r_eff_data = rin_skid_v ? rin_skid_data : rin_data;
	wire             r_eff_last  = rin_skid_v ? rin_skid_last : rin_last;

	wire rin_for_me = r_eff_valid && r_eff_mask[GPC_ID];
	wire [NGPC-1:0] rin_rem_mask = r_eff_mask & ~SELF_MASK;
	wire rin_fwd = r_eff_valid && (|rin_rem_mask);

	wire [NGPC-1:0] tx_rem_mask = tx_dst_mask & ~SELF_MASK;
	wire tx_for_me = tx_valid && tx_dst_mask[GPC_ID];
	wire tx_fwd = tx_valid && (|tx_rem_mask);

	wire rout_can_take = !rout_valid || rout_ready;

	/* Purely registered rin_ready (breaks ring combinational loop) */
	assign rin_ready = !rin_skid_v && !tx_in_pkt;

	/* Local TX: lock until tx_last once beat 0 starts; otherwise yield to ring */
	assign tx_ready = rout_can_take && (tx_in_pkt || (!rin_in_pkt && !rin_fwd && !(rin_for_me && tx_dst_mask[GPC_ID])));

	wire rin_take = r_eff_valid && !tx_in_pkt && (!rin_fwd || rout_can_take);
	wire tx_take  = tx_valid && tx_ready;

	/* Return channel: ring return has priority over local return */
	wire rret_for_me = rret_in_valid && (rret_in_dst == GPC_ID);
	wire rret_fwd = rret_in_valid && !rret_for_me;
	assign lret_ready = !rret_fwd && !(rret_for_me && (lret_dst == GPC_ID));

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rin_skid_v     <= 1'b0;
			rin_skid_src   <= {GPC_W{1'b0}};
			rin_skid_mask  <= {NGPC{1'b0}};
			rin_skid_data  <= {BEAT_W{1'b0}};
			rin_skid_last  <= 1'b0;
			tx_in_pkt      <= 1'b0;
			rin_in_pkt     <= 1'b0;
			rx_valid       <= 1'b0;
			rx_src         <= {GPC_W{1'b0}};
			rx_data        <= {BEAT_W{1'b0}};
			rx_last        <= 1'b0;
			rout_valid     <= 1'b0;
			rout_src       <= {GPC_W{1'b0}};
			rout_dst_mask  <= {NGPC{1'b0}};
			rout_data      <= {BEAT_W{1'b0}};
			rout_last      <= 1'b0;
			tx_ret_valid   <= 1'b0;
			tx_ret_dst     <= {GPC_W{1'b0}};
			rret_out_valid <= 1'b0;
			rret_out_src   <= {GPC_W{1'b0}};
			rret_out_dst   <= {GPC_W{1'b0}};
		end else if (sess_abort) begin
			rin_skid_v     <= 1'b0;
			tx_in_pkt      <= 1'b0;
			rin_in_pkt     <= 1'b0;
			rx_valid       <= 1'b0;
			rout_valid     <= 1'b0;
			tx_ret_valid   <= 1'b0;
			rret_out_valid <= 1'b0;
		end else begin
			/* Packet lock tracking */
			if (tx_take)
				tx_in_pkt <= !tx_last;
			if (rin_take)
				rin_in_pkt <= !r_eff_last;

			/* Ring skid capture/drain */
			if (rin_skid_v) begin
				if (rin_take)
					rin_skid_v <= 1'b0;
			end else if (rin_valid && rin_ready && !rin_take) begin
				rin_skid_v    <= 1'b1;
				rin_skid_src  <= rin_src;
				rin_skid_mask <= rin_dst_mask;
				rin_skid_data <= rin_data;
				rin_skid_last <= rin_last;
			end

			/* Local RX: ring delivery or local loopback */
			if (rin_take && rin_for_me) begin
				rx_valid <= 1'b1;
				rx_src   <= r_eff_src;
				rx_data  <= r_eff_data;
				rx_last  <= r_eff_last;
			end else if (tx_take && tx_for_me) begin
				rx_valid <= 1'b1;
				rx_src   <= GPC_ID;
				rx_data  <= tx_data;
				rx_last  <= tx_last;
			end else begin
				rx_valid <= 1'b0;
			end

			/* Ring forward out */
			if (rout_can_take) begin
				if (rin_take && rin_fwd) begin
					rout_valid    <= 1'b1;
					rout_src      <= r_eff_src;
					rout_dst_mask <= rin_rem_mask;
					rout_data     <= r_eff_data;
					rout_last     <= r_eff_last;
				end else if (tx_take && tx_fwd) begin
					rout_valid    <= 1'b1;
					rout_src      <= GPC_ID;
					rout_dst_mask <= tx_rem_mask;
					rout_data     <= tx_data;
					rout_last     <= tx_last;
				end else begin
					rout_valid    <= 1'b0;
				end
			end

			/* Local TX credit return */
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
