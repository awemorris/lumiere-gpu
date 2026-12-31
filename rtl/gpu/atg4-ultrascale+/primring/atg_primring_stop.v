/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_primring_stop: 256-bit ring beat splitter/reassembler (spec/atg4.md §8.6, §8.7).
 *
 * Splits an MSG_W-bit primitive message into variable-length 256-bit beats
 * from MSB down so the header ({end_mark, has_pt, vary_cnt[4:0]}) is in beat 0:
 *   - end_mark (msg[MSG_W-1] == 1): 1 beat (last at beat 0)
 *   - has_pt == 0 (DRAW_RAW): 4 beats (last at beat 3)
 *   - has_pt == 1, vary_cnt == 0..16: 6..11 beats (last determined by vary_cnt)
 * Reassembles 256-bit beats back into MSG_W-bit messages on the RX side.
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
	localparam BW = (NBEATS <= 2) ? 1 : ((NBEATS <= 4) ? 2 : ((NBEATS <= 8) ? 3 : 4));
	localparam PAD_W = NBEATS * BEAT_W;
	localparam [BW-1:0] LAST_MAX = NBEATS - 1;

	function [BW-1:0] calc_last_beat;
		input is_end;
		input has_pt;
		input [4:0] vc;
		begin
			if (is_end)
				calc_last_beat = {BW{1'b0}};
			else if (!has_pt)
				calc_last_beat = 4'd3;
			else if (vc == 5'd0)
				calc_last_beat = 4'd5;
			else if (vc <= 5'd2)
				calc_last_beat = 4'd6;
			else if (vc <= 5'd5)
				calc_last_beat = 4'd7;
			else if (vc <= 5'd8)
				calc_last_beat = 4'd8;
			else if (vc <= 5'd10)
				calc_last_beat = 4'd9;
			else if (vc <= 5'd13)
				calc_last_beat = 4'd10;
			else
				calc_last_beat = LAST_MAX;
		end
	endfunction

	/* ---- TX splitter ---- */
	reg tx_busy_r;
	reg [BW-1:0] tx_idx_r;
	reg [BW-1:0] tx_last_idx_r;
	reg [PAD_W-1:0] tx_buf_r;

	wire [BW-1:0] tx_idx_p1;
	wire tx_co;
	am_add #(.W(BW)) u_tx_inc (.a(tx_idx_r), .b({BW{1'b0}}), .ci(1'b1), .s(tx_idx_p1), .co(tx_co));

	reg [BEAT_W-1:0] tx_beat_mux;
	integer tb;
	always @(*) begin
		tx_beat_mux = {BEAT_W{1'b0}};
		for (tb = 0; tb < NBEATS; tb = tb + 1)
			if (tx_idx_r == tb[BW-1:0])
				tx_beat_mux = tx_buf_r[PAD_W - 1 - tb * BEAT_W -: BEAT_W];
	end

	assign tx_in_ready   = !tx_busy_r && !sess_abort;
	assign tx_beat_valid = tx_busy_r && !sess_abort;
	assign tx_beat_data  = tx_beat_mux;
	assign tx_beat_last  = (tx_idx_r == tx_last_idx_r);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			tx_busy_r     <= 1'b0;
			tx_idx_r      <= {BW{1'b0}};
			tx_last_idx_r <= {BW{1'b0}};
			tx_buf_r      <= {PAD_W{1'b0}};
		end else if (sess_abort) begin
			tx_busy_r     <= 1'b0;
			tx_idx_r      <= {BW{1'b0}};
			tx_last_idx_r <= {BW{1'b0}};
		end else begin
			if (!tx_busy_r && tx_in_valid) begin
				tx_busy_r     <= 1'b1;
				tx_idx_r      <= {BW{1'b0}};
				tx_last_idx_r <= calc_last_beat(tx_in_msg[MSG_W-1], tx_in_msg[MSG_W-2], tx_in_msg[MSG_W-3 -: 5]);
				tx_buf_r      <= {tx_in_msg, {(PAD_W-MSG_W){1'b0}}};
			end else if (tx_busy_r && tx_beat_ready) begin
				if (tx_beat_last) begin
					tx_busy_r <= 1'b0;
					tx_idx_r  <= {BW{1'b0}};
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

	reg [PAD_W-1:0] rx_next_buf;
	integer rb;
	always @(*) begin
		rx_next_buf = rx_buf_r;
		for (rb = 0; rb < NBEATS; rb = rb + 1)
			if (rx_idx_r == rb[BW-1:0])
				rx_next_buf[PAD_W - 1 - rb * BEAT_W -: BEAT_W] = rx_beat_data;
	end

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
				rx_buf_r <= rx_next_buf;
				if (rx_beat_last) begin
					rx_idx_r     <= {BW{1'b0}};
					rx_out_valid <= 1'b1;
					if (rx_idx_r == {BW{1'b0}})
						rx_out_msg <= {1'b1, {(MSG_W-1){1'b0}}};
					else
						rx_out_msg <= rx_next_buf[PAD_W-1 -: MSG_W];
				end else begin
					rx_idx_r <= rx_idx_p1;
				end
			end
		end
	end

	wire unused_ok = &{1'b0, tx_co, rx_co};
endmodule

`default_nettype wire
