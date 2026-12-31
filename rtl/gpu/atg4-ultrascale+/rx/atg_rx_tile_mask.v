/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_tile_mask: Bounding-box to GPC destination mask (spec/atg4.md §8.5).
 *
 * Exact for bounding boxes up to 2x2 tiles (64x64-pixel tiles) by ORing the
 * owner GPCs of the up to 4 covered tiles via atg_rx_tile; all-1s when the box
 * spans >= 3 tiles in X or Y (max - min >= 2).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx_tile_mask #(
	parameter NGPC = 2
) (
	input  wire [11:0] min_tx,
	input  wire [11:0] min_ty,
	input  wire [11:0] max_tx,
	input  wire [11:0] max_ty,
	output wire [NGPC-1:0] dst_mask
);
	localparam GPC_W = (NGPC <= 2) ? 1 : ((NGPC <= 4) ? 2 : 3);

	wire [11:0] dx, dy;
	wire dx_bo, dy_bo;
	am_sub #(.W(12)) u_dx (.a(max_tx), .b(min_tx), .bi(1'b0), .d(dx), .bo(dx_bo));
	am_sub #(.W(12)) u_dy (.a(max_ty), .b(min_ty), .bi(1'b0), .d(dy), .bo(dy_bo));

	wire span_ge2 = (dx >= 12'd2) || (dy >= 12'd2);

	wire [GPC_W-1:0] own00, own10, own01, own11;
	wire unused_m0, unused_m1, unused_m2, unused_m3;
	atg_rx_tile #(.NGPC(NGPC), .GPC_W(GPC_W)) u_t00 (.tx(min_tx), .ty(min_ty), .owner(own00), .is_mine(unused_m0));
	atg_rx_tile #(.NGPC(NGPC), .GPC_W(GPC_W)) u_t10 (.tx(max_tx), .ty(min_ty), .owner(own10), .is_mine(unused_m1));
	atg_rx_tile #(.NGPC(NGPC), .GPC_W(GPC_W)) u_t01 (.tx(min_tx), .ty(max_ty), .owner(own01), .is_mine(unused_m2));
	atg_rx_tile #(.NGPC(NGPC), .GPC_W(GPC_W)) u_t11 (.tx(max_tx), .ty(max_ty), .owner(own11), .is_mine(unused_m3));

	genvar gg;
	generate
	for (gg = 0; gg < NGPC; gg = gg + 1) begin : g_mask
		wire hit = (own00 == gg[GPC_W-1:0]) || (own10 == gg[GPC_W-1:0]) ||
		           (own01 == gg[GPC_W-1:0]) || (own11 == gg[GPC_W-1:0]);
		assign dst_mask[gg] = span_ge2 || hit;
	end
	endgenerate

	wire unused_ok = &{1'b0, dx_bo, dy_bo, unused_m0, unused_m1, unused_m2, unused_m3};
endmodule

`default_nettype wire
