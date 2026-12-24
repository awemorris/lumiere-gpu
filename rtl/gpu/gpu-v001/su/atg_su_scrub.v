/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_scrub: the address counter of a shader unit memory's scrub
 * (session protection, spec/gpu/su/atg_su_scrub.md): start for one cycle
 * makes on 1 for DEPTH cycles with a = 0, 1, ..., DEPTH - 1, one address
 * per cycle; the memory writes 0 at a through its own write port while
 * on.  A start while on starts again from 0.  rst_n stops it.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_scrub #(
	parameter DEPTH = 16,
	parameter AW = 4	/* clog2(DEPTH), at least 1 */
) (
	input wire clk,
	input wire rst_n,
	input wire start,
	output reg on,
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* dont_touch = "true" *)
`endif
	output reg [AW-1:0] a
);
	wire [AW-1:0] a_next;
	wire a_co_unused;
	am_add #(.W(AW)) u_a (.a(a), .b({AW{1'b0}}), .ci(1'b1), .s(a_next), .co(a_co_unused));

`ifndef SYNTH_KINTEX_ULTRASCALE
	(* dont_touch = "true" *)
`endif
	reg on_int;
	reg a_last_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] en_post_sc;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* dont_touch = "true" *)
`endif
	wire rst_p = !rst_n;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			en_post_sc <= 4'd0;
		else
			en_post_sc <= 4'hF;
	end
	wire start_on  = start && en_post_sc[0];
	wire start_ctl = start && en_post_sc[1];
	wire start_alo = start && en_post_sc[2];
	wire start_ahi = start && en_post_sc[3];
	localparam integer A_LO = (AW > 4) ? (AW / 2) : AW;
	/* The high half's slice, kept in range when there is no high half. */
	localparam integer A_HI_LSB = (AW > A_LO) ? A_LO : 0;
	localparam integer A_HI_W = (AW > A_LO) ? (AW - A_LO) : 1;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			on <= 1'b0;
			on_int <= 1'b0;
			a <= {AW{1'b0}};
			a_last_r <= (DEPTH <= 1);
		end else begin
			if (start_on) begin
				on <= 1'b1;
				on_int <= 1'b1;
			end else if (on_int && a_last_r) begin
				on <= 1'b0;
				on_int <= 1'b0;
			end
			if (start_ctl)
				a_last_r <= (DEPTH <= 1);
			else if (on_int && !a_last_r)
				a_last_r <= ({{(32-AW){1'b0}}, a} == DEPTH - 2);
			if (start_alo)
				a[A_LO-1:0] <= {A_LO{1'b0}};
			else if (on_int && !a_last_r)
				a[A_LO-1:0] <= a_next[A_LO-1:0];
			if (AW > A_LO) begin
				if (start_ahi)
					a[A_HI_LSB +: A_HI_W] <= {A_HI_W{1'b0}};
				else if (on_int && !a_last_r)
					a[A_HI_LSB +: A_HI_W] <= a_next[A_HI_LSB +: A_HI_W];
			end
		end
	end
	wire unused_sc_ok = &{1'b0, a_co_unused};
endmodule

`default_nettype wire
