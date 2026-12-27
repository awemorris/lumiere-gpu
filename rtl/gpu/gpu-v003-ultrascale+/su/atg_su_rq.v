/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_rq: Operand 63 and sactl are reserved: every output is 0.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_rq #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter UOP_W = 113	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
) (
	input wire clk,
	input wire rst_n,
	/* SU side */
	input wire pop,
	output wire [NPHYS*32-1:0] pop_data,
	input wire push,
	input wire [NPHYS*32-1:0] push_data,
	output wire empty,
	output wire full,
	input wire ctl_valid,
	input wire [31:0] ctl_data
);
	/* spec/gpu/su/atg_su_rq.md */
	assign pop_data = {(NPHYS*32){1'b0}};
	assign empty = 1'd0;
	assign full = 1'd0;

	/* The stub reads none of its inputs. */
	wire unused_ok = &{1'b0,
		clk, rst_n, pop, push, push_data, ctl_valid, ctl_data, (UOP_W != 0)};
endmodule

`default_nettype wire
