/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_tile_mask: Bounding-box to GPC destination mask (spec/atg4.md §8.5).
 *
 * Computes the NGPC-bit destination mask of GPCs whose tiles intersect the
 * screen-space tile bounding box [min_tx..max_tx] x [min_ty..max_ty].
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
	function [3:0] oh4;
		input [1:0] idx;
		begin
			case (idx)
			2'd0: oh4 = 4'b0001;
			2'd1: oh4 = 4'b0010;
			2'd2: oh4 = 4'b0100;
			default: oh4 = 4'b1000;
			endcase
		end
	endfunction

	wire span_x_ge1 = (max_tx != min_tx);
	wire span_y_ge1 = (max_ty != min_ty);
	wire span_x_ge2 = (max_tx[11:1] != min_tx[11:1]);
	wire span_y_ge2 = (max_ty[11:1] != min_ty[11:1]);
	wire span_x_ge4 = (max_tx[11:2] != min_tx[11:2]);
	wire span_y_ge4 = (max_ty[11:2] != min_ty[11:2]);

	wire [3:0] x_mask4 = span_x_ge4 ? 4'b1111 :
		(oh4(min_tx[1:0]) | oh4(max_tx[1:0]) |
		 (span_x_ge2 ? 4'b0010 : 4'b0000));
	wire [3:0] y_mask4 = span_y_ge4 ? 4'b1111 :
		(oh4(min_ty[1:0]) | oh4(max_ty[1:0]) |
		 (span_y_ge2 ? 4'b0010 : 4'b0000));

	generate
	if (NGPC <= 1) begin : g_n1
		assign dst_mask = 1'b1;
		wire unused_1 = &{1'b0, span_x_ge1, span_y_ge1, x_mask4, y_mask4};
	end else if (NGPC == 2) begin : g_n2
		assign dst_mask = (span_x_ge1 || span_y_ge1) ? 2'b11 :
			((min_tx[0] ^ min_ty[0]) ? 2'b10 : 2'b01);
		wire unused_2 = &{1'b0, x_mask4, y_mask4};
	end else if (NGPC == 4) begin : g_n4
		assign dst_mask[0] = (!span_x_ge1 && !span_y_ge1) ? (!min_ty[0] && !min_tx[0]) :
			((span_x_ge1 || !min_tx[0]) && (span_y_ge1 || !min_ty[0]));
		assign dst_mask[1] = (!span_x_ge1 && !span_y_ge1) ? (!min_ty[0] &&  min_tx[0]) :
			((span_x_ge1 ||  min_tx[0]) && (span_y_ge1 || !min_ty[0]));
		assign dst_mask[2] = (!span_x_ge1 && !span_y_ge1) ? ( min_ty[0] && !min_tx[0]) :
			((span_x_ge1 || !min_tx[0]) && (span_y_ge1 ||  min_ty[0]));
		assign dst_mask[3] = (!span_x_ge1 && !span_y_ge1) ? ( min_ty[0] &&  min_tx[0]) :
			((span_x_ge1 ||  min_tx[0]) && (span_y_ge1 ||  min_ty[0]));
		wire unused_4 = &{1'b0, x_mask4, y_mask4};
	end else if (NGPC == 8) begin : g_n8
		reg [7:0] m8;
		integer gx, gy;
		always @(*) begin
			if (!span_x_ge1 && !span_y_ge1) begin
				m8 = 8'd0;
				m8[{min_ty[1], min_tx[1], min_tx[0] ^ min_ty[0]}] = 1'b1;
			end else begin
				for (gy = 0; gy < 2; gy = gy + 1)
					for (gx = 0; gx < 2; gx = gx + 1) begin
						m8[{gy[0], gx[0], 1'b0}] =
							(y_mask4[gy*2] || y_mask4[gy*2+1]) && (x_mask4[gx*2] || x_mask4[gx*2+1]);
						m8[{gy[0], gx[0], 1'b1}] =
							(y_mask4[gy*2] || y_mask4[gy*2+1]) && (x_mask4[gx*2] || x_mask4[gx*2+1]);
					end
			end
		end
		assign dst_mask = m8;
	end else begin : g_n16
		genvar gx, gy;
		for (gy = 0; gy < 4; gy = gy + 1) begin : g_y
			for (gx = 0; gx < 4; gx = gx + 1) begin : g_x
				localparam IDX = gy * 4 + gx;
				if (IDX < NGPC) begin : g_bit
					assign dst_mask[IDX] = x_mask4[gx] && y_mask4[gy];
				end
			end
		end
		wire unused_16 = &{1'b0, span_x_ge1, span_y_ge1};
	end
	endgenerate
endmodule

`default_nettype wire
