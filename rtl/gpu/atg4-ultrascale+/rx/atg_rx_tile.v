/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_tile: Tile-to-GPC ownership mapping (spec/atg4.md §8.5).
 *
 * Maps a 64x64-pixel tile coordinate (u=tx, v=ty) to its owning GPC_ID for
 * NGPC in {1, 2, 4, 8}:
 *   NGPC=1: 0
 *   NGPC=2: u[0]^v[0]
 *   NGPC=4: {v[0]^u[1], u[0]^v[1]}
 *   NGPC=8: {v[0]^u[2], v[1]^u[1], u[0]^v[2]}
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
	if (NGPC == 1) begin : g_n1
		assign owner = {GPC_W{1'b0}};
		wire unused_1 = &{1'b0, tx, ty};
	end else if (NGPC == 2) begin : g_n2
		assign owner = tx[0] ^ ty[0];
		wire unused_2 = &{1'b0, tx[11:1], ty[11:1]};
	end else if (NGPC == 4) begin : g_n4
		assign owner = {ty[0] ^ tx[1], tx[0] ^ ty[1]};
		wire unused_4 = &{1'b0, tx[11:2], ty[11:2]};
	end else if (NGPC == 8) begin : g_n8
		assign owner = {ty[0] ^ tx[2], ty[1] ^ tx[1], tx[0] ^ ty[2]};
		wire unused_8 = &{1'b0, tx[11:3], ty[11:3]};
	end else begin : g_bad_ngpc
		/* spec/atg4.md §8.5 defines tile ownership only for NGPC in {1,2,4,8}. */
		initial begin
			$display("ERROR: atg_rx_tile unsupported NGPC=%0d (must be 1, 2, 4, or 8)", NGPC);
			$finish;
		end
		assign owner = {GPC_W{1'b0}};
		wire unused_bad = &{1'b0, tx, ty};
	end
	endgenerate

	assign is_mine = (owner == GPC_ID);
endmodule

`default_nettype wire
