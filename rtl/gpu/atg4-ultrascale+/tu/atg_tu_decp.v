/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_decp: Unified texture block decompression pipeline.
 *
 * Integrates desktop Block Compression (BC1..BC7) via atg_tu_bc and
 * mobile ETC2/EAC decompression into a single unified decompression stage.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

module atg_tu_decp #(
	parameter ENABLE_BC = 1,
	parameter ENABLE_BC6H = 0,
	parameter ENABLE_BC7 = 0,
	parameter PIPE_2STAGE = 0
) (
	input  wire         clk,
	input  wire         rst_n,

	/* Request interface */
	input  wire         in_valid,
	output wire         in_ready,
	input  wire         is_bc,       /* 1: BC1..BC7, 0: ETC2/EAC or uncompressed */
	input  wire [3:0]   fmt,         /* Format identifier */
	input  wire [127:0] in_block,
	input  wire [3:0]   sub_texel,

	/* Decompressed result */
	output wire         out_valid,
	input  wire         out_ready,
	output wire [31:0]  out_rgba,
	output wire [63:0]  out_fp16
);

	/* BC1..BC7 Decoder Instance */
	wire bc_in_valid = in_valid && is_bc;
	wire bc_in_ready;
	wire bc_out_valid;
	wire [31:0] bc_out_rgba;
	wire [63:0] bc_out_fp16;

	generate
	if (ENABLE_BC != 0) begin : g_bc
		atg_tu_bc #(
			.ENABLE_BC(ENABLE_BC),
			.ENABLE_BC6H(ENABLE_BC6H),
			.ENABLE_BC7(ENABLE_BC7),
			.PIPE_2STAGE(PIPE_2STAGE)
		) u_bc (
			.clk(clk),
			.rst_n(rst_n),
			.in_valid(bc_in_valid),
			.in_ready(bc_in_ready),
			.fmt_bc(fmt),
			.in_block(in_block),
			.sub_texel(sub_texel),
			.out_valid(bc_out_valid),
			.out_ready(out_ready),
			.out_rgba(bc_out_rgba),
			.out_fp16(bc_out_fp16)
		);
	end else begin : g_stub
		reg stub_valid;

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				stub_valid <= 1'b0;
			end else begin
				if (out_ready || !stub_valid) begin
					stub_valid <= bc_in_valid;
				end
			end
		end

		assign bc_in_ready  = out_ready || !stub_valid;
		assign bc_out_valid = stub_valid;
		assign bc_out_rgba  = 32'd0;
		assign bc_out_fp16  = 64'd0;
		wire unused_decp_stub = &{1'b0, fmt, sub_texel, in_block[127:32]};
	end
	endgenerate

	/* Pass-through register for non-BC formats */
	reg non_bc_valid;
	reg [31:0] non_bc_rgba;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [4:0] is_bc_q;
	wire non_bc_en = out_ready || !non_bc_valid;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			non_bc_valid <= 1'b0;
			non_bc_rgba  <= 32'd0;
			is_bc_q      <= 5'b11111;
		end else begin
			if (non_bc_en) begin
				non_bc_valid <= in_valid && !is_bc;
				non_bc_rgba  <= in_block[31:0];
			end
			if (in_valid && in_ready) begin
				is_bc_q <= {5{is_bc}};
			end
		end
	end

	assign in_ready  = is_bc ? bc_in_ready : non_bc_en;
	assign out_valid = is_bc_q[4] ? bc_out_valid : non_bc_valid;
	assign out_rgba[7:0]   = is_bc_q[0] ? bc_out_rgba[7:0]   : non_bc_rgba[7:0];
	assign out_rgba[15:8]  = is_bc_q[1] ? bc_out_rgba[15:8]  : non_bc_rgba[15:8];
	assign out_rgba[23:16] = is_bc_q[2] ? bc_out_rgba[23:16] : non_bc_rgba[23:16];
	assign out_rgba[31:24] = is_bc_q[3] ? bc_out_rgba[31:24] : non_bc_rgba[31:24];
	assign out_fp16  = bc_out_fp16;

endmodule

`default_nettype wire
