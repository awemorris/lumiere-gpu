/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_fp_add (DesignWare wrapper): fp32 adder / subtractor with configurable
 * latency (LAT = 0 or 4). Wraps Synopsys DW_fp_addsub (ieee_compliance = 0).
 */

`timescale 1ns / 1ps
`default_nettype none

module am_fp_add #(
	parameter LAT = 4
) (
	input wire clk,
	input wire rst_n,
	input wire i_valid,
	input wire [31:0] i_a,
	input wire [31:0] i_b,
	input wire i_sub,
	output wire o_valid,
	output wire [31:0] o_r
);
	wire [31:0] dw_z;
	wire [7:0] dw_status;

	DW_fp_addsub #(
		.sig_width(23),
		.exp_width(8),
		.ieee_compliance(0)
	) u_dw_fp_addsub (
		.a(i_a),
		.b(i_b),
		.rnd(3'b000),
		.op(i_sub),
		.z(dw_z),
		.status(dw_status)
	);

	wire is_nan = (dw_z[30:23] == 8'hFF) && (dw_z[22:0] != 23'd0);
	wire [31:0] res_comb = is_nan ? 32'h7FC00000 : dw_z;
	wire unused_status = &{1'b0, dw_status};

	generate
	if (LAT == 0) begin : g_lat0
		wire unused_clk_rst = &{1'b0, clk, rst_n};
		assign o_valid = i_valid;
		assign o_r = res_comb;
	end else begin : g_latn
		reg [LAT-1:0] v_pipe;
		reg [31:0] r_pipe [0:LAT-1];
		integer i;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				v_pipe <= {LAT{1'b0}};
				for (i = 0; i < LAT; i = i + 1)
					r_pipe[i] <= 32'd0;
			end else begin
				v_pipe[0] <= i_valid;
				r_pipe[0] <= res_comb;
				for (i = 1; i < LAT; i = i + 1) begin
					v_pipe[i] <= v_pipe[i - 1];
					r_pipe[i] <= r_pipe[i - 1];
				end
			end
		end
		assign o_valid = v_pipe[LAT - 1];
		assign o_r = r_pipe[LAT - 1];
	end
	endgenerate
endmodule

`default_nettype wire
