/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_tile: Tile-to-GPC ownership mapping (spec/atg4.md §8.5).
 *
 * Maps a 16x16-pixel tile coordinate (tx, ty) to its owning GPC_ID using
 * power-of-two interleaved tile hashing so neighboring tiles distribute
 * evenly across NGPC GPCs.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx_tile #(
	parameter NGPC = 2,
	parameter GPC_W = (NGPC <= 2) ? 1 : ((NGPC <= 4) ? 2 : 3),
	parameter [GPC_W-1:0] GPC_ID = {GPC_W{1'b0}}
) (
	input  wire [11:0] tx,
	input  wire [11:0] ty,
	output wire [GPC_W-1:0] owner,
	output wire is_mine
);
	generate
	if (NGPC <= 1) begin : g_n1
		assign owner = {GPC_W{1'b0}};
		wire unused_1 = &{1'b0, tx, ty};
	end else if (NGPC == 2) begin : g_n2
		assign owner = tx[0] ^ ty[0];
		wire unused_2 = &{1'b0, tx[11:1], ty[11:1]};
	end else if (NGPC == 4) begin : g_n4
		assign owner = {ty[0], tx[0]};
		wire unused_4 = &{1'b0, tx[11:1], ty[11:1]};
	end else if (NGPC == 8) begin : g_n8
		assign owner = {ty[1], tx[1], tx[0] ^ ty[0]};
		wire unused_8 = &{1'b0, tx[11:2], ty[11:2]};
	end else begin : g_n16
		assign owner = {ty[1:0], tx[1:0]};
		wire unused_16 = &{1'b0, tx[11:2], ty[11:2]};
	end
	endgenerate

	assign is_mine = (owner == GPC_ID);
endmodule

`default_nettype wire
