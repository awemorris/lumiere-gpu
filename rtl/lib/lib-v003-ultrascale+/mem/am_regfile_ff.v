/*
 * Amaterrace GPU / Sukuna MPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_regfile_ff: Multi-port Flip-Flop Register File (3W2R, asynchronous read).
 *
 * Explicitly mapped to flip-flops ((* ram_style = "registers" *)) with async
 * active-low reset (rst_n).
 *
 * Features:
 *   - 3 synchronous write ports with deterministic priority: we2 > we1 > we0.
 *   - 2 combinational read ports (raddr_a/rdata_a, raddr_b/rdata_b).
 *   - ZERO_REG0 = 1: address 0 is hardwired to zero (reads always return 0,
 *     writes to address 0 are ignored).
 *   - FWD_WRITE = 1: same-cycle write-to-read bypass with matching priority
 *     (we2 > we1 > we0 > mem).
 */

`timescale 1ns / 1ps
`default_nettype none

module am_regfile_ff #(
	parameter W                 = 64,
	parameter AW                = 5,
	parameter DEPTH             = (1 << AW),
	parameter ZERO_REG0         = 1,
	parameter FWD_WRITE         = 0,
	parameter [W-1:0] RESET_VAL = {W{1'b0}}
) (
	input  wire          clk,
	input  wire          rst_n,
	/* Write Port 0 (lowest priority) */
	input  wire          we0,
	input  wire [AW-1:0] waddr0,
	input  wire [W-1:0]  wdata0,
	/* Write Port 1 (middle priority) */
	input  wire          we1,
	input  wire [AW-1:0] waddr1,
	input  wire [W-1:0]  wdata1,
	/* Write Port 2 (highest priority) */
	input  wire          we2,
	input  wire [AW-1:0] waddr2,
	input  wire [W-1:0]  wdata2,
	/* Read Port A (combinational) */
	input  wire [AW-1:0] raddr_a,
	output wire [W-1:0]  rdata_a,
	/* Read Port B (combinational) */
	input  wire [AW-1:0] raddr_b,
	output wire [W-1:0]  rdata_b
);
	(* ram_style = "registers" *)
	/* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
	reg [W-1:0] mem [0:DEPTH-1];

	integer i;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			for (i = 0; i < DEPTH; i = i + 1) begin
				if (ZERO_REG0 != 0 && i == 0)
					mem[i] <= {W{1'b0}};
				else
					mem[i] <= RESET_VAL;
			end
		end else begin
			if (we0 && (ZERO_REG0 == 0 || waddr0 != {AW{1'b0}}))
				mem[waddr0] <= wdata0;
			if (we1 && (ZERO_REG0 == 0 || waddr1 != {AW{1'b0}}))
				mem[waddr1] <= wdata1;
			if (we2 && (ZERO_REG0 == 0 || waddr2 != {AW{1'b0}}))
				mem[waddr2] <= wdata2;
		end
	end

	wire [W-1:0] raw_a;
	wire [W-1:0] raw_b;
	generate
	if (FWD_WRITE != 0) begin : g_fwd
		assign raw_a = (we2 && (waddr2 == raddr_a)) ? wdata2 :
		               (we1 && (waddr1 == raddr_a)) ? wdata1 :
		               (we0 && (waddr0 == raddr_a)) ? wdata0 :
		                                              mem[raddr_a];
		assign raw_b = (we2 && (waddr2 == raddr_b)) ? wdata2 :
		               (we1 && (waddr1 == raddr_b)) ? wdata1 :
		               (we0 && (waddr0 == raddr_b)) ? wdata0 :
		                                              mem[raddr_b];
	end else begin : g_nofwd
		assign raw_a = mem[raddr_a];
		assign raw_b = mem[raddr_b];
	end

	if (ZERO_REG0 != 0) begin : g_z0
		assign rdata_a = (raddr_a == {AW{1'b0}}) ? {W{1'b0}} : raw_a;
		assign rdata_b = (raddr_b == {AW{1'b0}}) ? {W{1'b0}} : raw_b;
	end else begin : g_noz0
		assign rdata_a = raw_a;
		assign rdata_b = raw_b;
	end
	endgenerate
endmodule

`default_nettype wire
