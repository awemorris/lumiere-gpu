/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_primring_node: Register-insertion 256-bit beat stop on the primitive
 * network ring (spec/atg4.md §8.6, §8.7).
 *
 * - Ring never stalls (no rin_ready / rout_ready backpressure).
 * - Incoming ring beats are buffered in a 16-beat FIFO whenever local TX is
 *   mid-packet (tx_in_pkt) or the FIFO is already non-empty.
 * - Local TX starts beat 0 only when the ring FIFO is empty, no ring packet is
 *   mid-flight (rin_in_pkt == 0), and no new ring beat arrives in the same cycle.
 *   Once started, tx_in_pkt holds tx_ready=1 until tx_last so ring/local beats
 *   never interleave on rout or rx.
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

	/* Ring data channel (in -> out, never stalls) */
	input wire rin_valid,
	input wire [GPC_W-1:0] rin_src,
	input wire [NGPC-1:0] rin_dst_mask,
	input wire [BEAT_W-1:0] rin_data,
	input wire rin_last,
	output reg rout_valid,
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
	/* FIFO_DEPTH must be >= max beats per message (currently 11 for VARY_WORDS=16); increase if VARY_WORDS grows. */
	localparam FIFO_DEPTH = 16;
	localparam FW = 4;
	localparam FCW = FW + 1;

	/* 16-beat register-insertion ring FIFO */
	reg [GPC_W-1:0]  f_src  [0:FIFO_DEPTH-1];
	reg [NGPC-1:0]   f_mask [0:FIFO_DEPTH-1];
	reg [BEAT_W-1:0] f_data [0:FIFO_DEPTH-1];
	reg              f_last [0:FIFO_DEPTH-1];
	reg [FW-1:0]     f_wp, f_rp;
	reg [FW:0]       f_cnt;

	wire [FW-1:0] f_wp_p1, f_rp_p1;
	wire wp_co, rp_co, cnt_co;
	am_add #(.W(FW)) u_fwp (.a(f_wp), .b({{(FW-1){1'b0}}, 1'b1}), .ci(1'b0), .s(f_wp_p1), .co(wp_co));
	am_add #(.W(FW)) u_frp (.a(f_rp), .b({{(FW-1){1'b0}}, 1'b1}), .ci(1'b0), .s(f_rp_p1), .co(rp_co));

	wire fifo_empty = (f_cnt == {FCW{1'b0}});

	reg tx_in_pkt, rin_in_pkt;

	/* Effective ring beat: from FIFO if non-empty, else bypass from rin */
	wire r_eff_valid = !fifo_empty || rin_valid;
	wire [GPC_W-1:0]  r_eff_src  = !fifo_empty ? f_src[f_rp]  : rin_src;
	wire [NGPC-1:0]   r_eff_mask = !fifo_empty ? f_mask[f_rp] : rin_dst_mask;
	wire [BEAT_W-1:0] r_eff_data = !fifo_empty ? f_data[f_rp] : rin_data;
	wire              r_eff_last = !fifo_empty ? f_last[f_rp] : rin_last;

	wire rin_for_me = r_eff_valid && r_eff_mask[GPC_ID];
	wire [NGPC-1:0] rin_rem_mask = r_eff_mask & ~SELF_MASK;
	wire rin_fwd = r_eff_valid && (|rin_rem_mask);

	wire [NGPC-1:0] tx_rem_mask = tx_dst_mask & ~SELF_MASK;
	wire tx_for_me = tx_valid && tx_dst_mask[GPC_ID];
	wire tx_fwd = tx_valid && (|tx_rem_mask);

	/* Local TX: lock until tx_last once beat 0 starts; start only when FIFO empty, not rin_in_pkt, and no rin_valid */
	assign tx_ready = tx_in_pkt || (fifo_empty && !rin_in_pkt && !rin_valid);

	wire rin_take  = r_eff_valid && !tx_in_pkt;
	wire tx_take   = tx_valid && tx_ready;
	wire fifo_push = rin_valid && (!fifo_empty || tx_in_pkt);
	wire fifo_pop  = !fifo_empty && !tx_in_pkt;

	reg [FW:0] f_delta;
	wire [FW:0] f_cnt_nxt;
	always @(*) begin
		case ({fifo_push, fifo_pop})
		2'b10:   f_delta = {{FW{1'b0}}, 1'b1};
		2'b01:   f_delta = {FCW{1'b1}};
		default: f_delta = {FCW{1'b0}};
		endcase
	end
	am_add #(.W(FCW)) u_fcnt (.a(f_cnt), .b(f_delta), .ci(1'b0), .s(f_cnt_nxt), .co(cnt_co));

	/* Return channel: ring return has priority over local return */
	wire rret_for_me = rret_in_valid && (rret_in_dst == GPC_ID);
	wire rret_fwd = rret_in_valid && !rret_for_me;
	assign lret_ready = !rret_fwd && !(rret_for_me && (lret_dst == GPC_ID));

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			f_wp           <= {FW{1'b0}};
			f_rp           <= {FW{1'b0}};
			f_cnt          <= {FCW{1'b0}};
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
			f_wp           <= {FW{1'b0}};
			f_rp           <= {FW{1'b0}};
			f_cnt          <= {FCW{1'b0}};
			tx_in_pkt      <= 1'b0;
			rin_in_pkt     <= 1'b0;
			rx_valid       <= 1'b0;
			rout_valid     <= 1'b0;
			tx_ret_valid   <= 1'b0;
			rret_out_valid <= 1'b0;
		end else begin
			f_cnt <= f_cnt_nxt;

			if (fifo_push) begin
				f_src[f_wp]  <= rin_src;
				f_mask[f_wp] <= rin_dst_mask;
				f_data[f_wp] <= rin_data;
				f_last[f_wp] <= rin_last;
				f_wp <= f_wp_p1;
			end
			if (fifo_pop)
				f_rp <= f_rp_p1;

			/* Packet lock tracking */
			if (tx_take)
				tx_in_pkt <= !tx_last;
			if (rin_take)
				rin_in_pkt <= !r_eff_last;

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

	wire unused_ok = &{1'b0, wp_co, rp_co, cnt_co};
endmodule

`default_nettype wire
