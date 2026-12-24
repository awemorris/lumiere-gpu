/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * hw_skid_usp: A full registered skid buffer (register slice) providing zero-bubble
 * 100% throughput while completely isolating both forward (valid/data) and
 * reverse (ready) paths using flip-flops.
 *
 * Both in_ready and out_valid/out_data are driven directly from registers,
 * breaking all combinational paths between upstream and downstream interfaces.
 * Internal 2-entry capacity ensures that when downstream deasserts out_ready,
 * in-flight data accepted via in_ready is captured into the skid register without loss.
 */

`timescale 1ns / 1ps
`default_nettype none

module hw_skid_usp #(
	parameter W = 32,
	parameter WIDTH = W,
	parameter RST_DATA = 0,
	parameter SYNC_RST = 0
) (
	input wire clk,
	input wire rst_n,

	input wire in_valid,
	output reg in_ready,
	input wire [WIDTH-1:0] in_data,

	output reg out_valid,
	input wire out_ready,
	output reg [WIDTH-1:0] out_data
);
	reg [WIDTH-1:0] skid_data;
	reg skid_valid;

	wire load_out  = skid_valid ? out_ready : (in_valid && (out_ready || !out_valid));
	wire load_skid = !skid_valid && !(out_ready || !out_valid) && in_valid && in_ready;
	wire [WIDTH-1:0] next_out = skid_valid ? skid_data : in_data;

	generate
		if (RST_DATA != 0) begin : g_rst_data
			if (SYNC_RST != 0) begin : g_sync
				always @(posedge clk) begin
					if (!rst_n) begin
						out_data  <= {WIDTH{1'b0}};
						skid_data <= {WIDTH{1'b0}};
					end else begin
						if (load_out)
							out_data <= next_out;
						if (load_skid)
							skid_data <= in_data;
					end
				end
			end else begin : g_async
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						out_data  <= {WIDTH{1'b0}};
						skid_data <= {WIDTH{1'b0}};
					end else begin
						if (load_out)
							out_data <= next_out;
						if (load_skid)
							skid_data <= in_data;
					end
				end
			end
		end else begin : g_norst_data
			always @(posedge clk) begin
				if (load_out)
					out_data <= next_out;
				if (load_skid)
					skid_data <= in_data;
			end
		end

		if (SYNC_RST != 0) begin : g_ctrl_sync
			always @(posedge clk) begin
				if (!rst_n) begin
					in_ready   <= 1'b1;
					out_valid  <= 1'b0;
					skid_valid <= 1'b0;
				end else begin
					if (skid_valid) begin
						if (out_ready) begin
							out_valid  <= 1'b1;
							skid_valid <= 1'b0;
							in_ready   <= 1'b1;
						end
					end else begin
						if (out_ready || !out_valid) begin
							out_valid <= in_valid;
						end else if (in_valid && in_ready) begin
							skid_valid <= 1'b1;
							in_ready   <= 1'b0;
						end
					end
				end
			end
		end else begin : g_ctrl_async
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					in_ready   <= 1'b1;
					out_valid  <= 1'b0;
					skid_valid <= 1'b0;
				end else begin
					if (skid_valid) begin
						if (out_ready) begin
							out_valid  <= 1'b1;
							skid_valid <= 1'b0;
							in_ready   <= 1'b1;
						end
					end else begin
						if (out_ready || !out_valid) begin
							out_valid <= in_valid;
						end else if (in_valid && in_ready) begin
							skid_valid <= 1'b1;
							in_ready   <= 1'b0;
						end
					end
				end
			end
		end
	endgenerate

endmodule

`default_nettype wire
