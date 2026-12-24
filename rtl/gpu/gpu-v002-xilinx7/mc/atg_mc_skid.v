/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_skid: Zero-cycle synchronous-flush 2-entry skid buffer for Xilinx 7-Series.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_skid #(
	parameter WIDTH    = 32,
	parameter RST_DATA = 0
) (
input  wire             clk,
input  wire             rst_n,
input  wire             flush,
input  wire             in_valid,
output wire             in_ready,
output wire             in_ready_b,
output wire             in_ready_c,
input  wire [WIDTH-1:0] in_data,
output wire             out_valid,
output wire             out_valid_b,
input  wire             out_ready,
output wire [WIDTH-1:0] out_data
);
reg             in_ready_r;
reg             out_valid_r;
reg             skid_valid_r;
reg [WIDTH-1:0] out_data_r;
reg [WIDTH-1:0] skid_data_r;

assign in_ready    = in_ready_r;
assign in_ready_b  = in_ready_r;
assign in_ready_c  = in_ready_r;
assign out_valid   = out_valid_r;
assign out_valid_b = out_valid_r;
assign out_data    = out_data_r;

wire load_out  = skid_valid_r ? out_ready : (in_valid && (out_ready || !out_valid_r));
wire load_skid = in_valid && in_ready_r;
wire [WIDTH-1:0] next_out = skid_valid_r ? skid_data_r : in_data;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			in_ready_r   <= 1'b1;
			out_valid_r  <= 1'b0;
			skid_valid_r <= 1'b0;
		end else if (flush) begin
			in_ready_r   <= 1'b1;
			out_valid_r  <= 1'b0;
			skid_valid_r <= 1'b0;
		end else begin
			if (skid_valid_r) begin
				if (out_ready) begin
					out_valid_r  <= 1'b1;
					skid_valid_r <= 1'b0;
					in_ready_r   <= 1'b1;
				end
			end else begin
				if (out_ready || !out_valid_r) begin
					out_valid_r <= in_valid;
				end else if (in_valid && in_ready_r) begin
					skid_valid_r <= 1'b1;
					in_ready_r   <= 1'b0;
				end
			end
		end
	end

	generate
		if (RST_DATA != 0) begin : g_rst_data
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					out_data_r  <= {WIDTH{1'b0}};
					skid_data_r <= {WIDTH{1'b0}};
				end else begin
					if (load_out)
						out_data_r <= next_out;
					if (load_skid)
						skid_data_r <= in_data;
				end
			end
		end else begin : g_norst_data
			always @(posedge clk) begin
				if (load_out)
					out_data_r <= next_out;
				if (load_skid)
					skid_data_r <= in_data;
			end
		end
	endgenerate
endmodule

`default_nettype wire
