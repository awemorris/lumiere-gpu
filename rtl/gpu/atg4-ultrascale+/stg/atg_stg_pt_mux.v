/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_stg_pt_mux: STG PT export stream funnel (spec/atg4.md §8.10).
 *
 * Forwards the shared-spine Lane 3 PT export stream from the STG node chain
 * to the FPC's PT write port with a 1-deep register slice.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_stg_pt_mux #(
	parameter GRP_W = 2,
	parameter NPHYS = 4,
	parameter PT_DATA_W = NPHYS * 32
) (
	input  wire clk,
	input  wire rst_n,

	input  wire in_valid,
	output wire in_ready,
	input  wire in_end,
	input  wire [2:0] in_blk,
	input  wire [GRP_W-1:0] in_grp,
	input  wire [6:0] in_word,
	input  wire [NPHYS-1:0] in_mask,
	input  wire [PT_DATA_W-1:0] in_data,

	output reg  out_valid,
	input  wire out_ready,
	output reg  out_end,
	output reg  [2:0] out_blk,
	output reg  [GRP_W-1:0] out_grp,
	output reg  [6:0] out_word,
	output reg  [NPHYS-1:0] out_mask,
	output reg  [PT_DATA_W-1:0] out_data
);
	assign in_ready = !out_valid || out_ready;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			out_valid <= 1'b0;
			out_end   <= 1'b0;
			out_blk   <= 3'd0;
			out_grp   <= {GRP_W{1'b0}};
			out_word  <= 7'd0;
			out_mask  <= {NPHYS{1'b0}};
			out_data  <= {PT_DATA_W{1'b0}};
		end else if (in_ready) begin
			out_valid <= in_valid;
			if (in_valid) begin
				out_end  <= in_end;
				out_blk  <= in_blk;
				out_grp  <= in_grp;
				out_word <= in_word;
				out_mask <= in_mask;
				out_data <= in_data;
			end
		end
	end
endmodule

`default_nettype wire
