/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_primring_stop: 256-bit ring beat splitter/reassembler (spec/atg4.md §8.7).
 *
 * Splits an MSG_W-bit primitive message into 256-bit beats on the TX side
 * (1 beat at beat 0 with last=1 for end_mark where MSG_W-1 == 1; NBEATS beats
 * for a triangle) and reassembles 256-bit beats back into MSG_W-bit messages
 * on the RX side (a 1-beat packet at beat 0 with last=1 reconstructs end_mark
 * {1'b1, {(MSG_W-1){1'b0}}}).
 *
 * Note (future §8.6 variable-length messages): once varying words are packed
 * into primitive messages, TX/RX beat counts will vary per draw's varying_count
 * instead of fixed NBEATS.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_primring_stop #(
	parameter MSG_W = 2792,
	parameter BEAT_W = 256,
	parameter NBEATS = (MSG_W + BEAT_W - 1) / BEAT_W
) (
	input  wire clk,
	input  wire rst_n,
	input  wire sess_abort,

	/* Wide TX in -> 256-bit beat out */
	input  wire tx_in_valid,
	output wire tx_in_ready,
	input  wire [MSG_W-1:0] tx_in_msg,

	output wire tx_beat_valid,
	input  wire tx_beat_ready,
	output wire [BEAT_W-1:0] tx_beat_data,
	output wire tx_beat_last,

	/* 256-bit beat in -> Wide RX out */
	input  wire rx_beat_valid,
	output wire rx_beat_ready,
	input  wire [BEAT_W-1:0] rx_beat_data,
	input  wire rx_beat_last,

	output reg  rx_out_valid,
	input  wire rx_out_ready,
	output reg  [MSG_W-1:0] rx_out_msg
);
	localparam BW = (NBEATS <= 2) ? 1 : ((NBEATS <= 4) ? 2 : 3);
	localparam [BW-1:0] LAST_BEAT = NBEATS - 1;
	localparam PAD_W = NBEATS * BEAT_W;

	/* ---- TX splitter ---- */
	reg tx_busy_r;
	reg [BW-1:0] tx_idx_r;
	reg [PAD_W-1:0] tx_buf_r;
	reg tx_is_end_r;

	wire [BW-1:0] tx_idx_p1;
	wire tx_co;
	am_add #(.W(BW)) u_tx_inc (.a(tx_idx_r), .b({BW{1'b0}}), .ci(1'b1), .s(tx_idx_p1), .co(tx_co));

	assign tx_in_ready   = !tx_busy_r && !sess_abort;
	assign tx_beat_valid = tx_busy_r && !sess_abort;
	assign tx_beat_data  = tx_buf_r[tx_idx_r * BEAT_W +: BEAT_W];
	assign tx_beat_last  = tx_is_end_r || (tx_idx_r == LAST_BEAT);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			tx_busy_r   <= 1'b0;
			tx_idx_r    <= {BW{1'b0}};
			tx_buf_r    <= {PAD_W{1'b0}};
			tx_is_end_r <= 1'b0;
		end else if (sess_abort) begin
			tx_busy_r   <= 1'b0;
			tx_idx_r    <= {BW{1'b0}};
			tx_is_end_r <= 1'b0;
		end else begin
			if (!tx_busy_r && tx_in_valid) begin
				tx_busy_r   <= 1'b1;
				tx_idx_r    <= {BW{1'b0}};
				tx_buf_r    <= {{(PAD_W-MSG_W){1'b0}}, tx_in_msg};
				tx_is_end_r <= tx_in_msg[MSG_W-1];
			end else if (tx_busy_r && tx_beat_ready) begin
				if (tx_beat_last) begin
					tx_busy_r   <= 1'b0;
					tx_idx_r    <= {BW{1'b0}};
					tx_is_end_r <= 1'b0;
				end else begin
					tx_idx_r <= tx_idx_p1;
				end
			end
		end
	end

	/* ---- RX reassembler ---- */
	reg [BW-1:0] rx_idx_r;
	reg [PAD_W-1:0] rx_buf_r;
	wire [BW-1:0] rx_idx_p1;
	wire rx_co;
	am_add #(.W(BW)) u_rx_inc (.a(rx_idx_r), .b({BW{1'b0}}), .ci(1'b1), .s(rx_idx_p1), .co(rx_co));

	assign rx_beat_ready = (!rx_out_valid || rx_out_ready) && !sess_abort;

	integer b;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rx_out_valid <= 1'b0;
			rx_out_msg   <= {MSG_W{1'b0}};
			rx_idx_r     <= {BW{1'b0}};
			rx_buf_r     <= {PAD_W{1'b0}};
		end else if (sess_abort) begin
			rx_out_valid <= 1'b0;
			rx_idx_r     <= {BW{1'b0}};
		end else begin
			if (rx_out_valid && rx_out_ready)
				rx_out_valid <= 1'b0;

			if (rx_beat_valid && rx_beat_ready) begin
				for (b = 0; b < NBEATS; b = b + 1)
					if (rx_idx_r == b[BW-1:0])
						rx_buf_r[b * BEAT_W +: BEAT_W] <= rx_beat_data;
				if (rx_beat_last) begin
					rx_idx_r     <= {BW{1'b0}};
					rx_out_valid <= 1'b1;
					if (rx_idx_r == {BW{1'b0}}) begin
						/* 1-beat packet at beat 0 is an end_mark */
						rx_out_msg <= {1'b1, {(MSG_W-1){1'b0}}};
					end else begin
						rx_out_msg <= rx_buf_r[MSG_W-1:0];
						if (rx_idx_r == LAST_BEAT)
							rx_out_msg[MSG_W-1:(NBEATS-1)*BEAT_W] <= rx_beat_data[MSG_W-1-(NBEATS-1)*BEAT_W:0];
					end
				end else begin
					rx_idx_r <= rx_idx_p1;
				end
			end
		end
	end

	wire unused_ok = &{1'b0, tx_co, rx_co};
endmodule

`default_nettype wire
