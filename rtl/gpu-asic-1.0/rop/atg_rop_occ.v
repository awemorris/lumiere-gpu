/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop_occ: the occlusion counter: counts the samples that pass every
 * per-sample test while ROP_CTRL[0] is 1; the command processor's QUERY
 * micro-op reads and clears it.
 *
 * count <= (clear ? 0 : count) + (inc_valid && ROP_CTRL[0] ? inc_n : 0):
 * a clear and an increment in the same cycle leave the increment.  40
 * bits, wrapping.  ROP_CTRL[0] takes effect on its STATE write.  See
 * spec/gpu/rop/atg_rop_occ.md.
 */

`timescale 1ns / 1ps
`default_nettype none

(* keep_hierarchy = "yes" *)
module atg_rop_occ (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire inc_valid,
	input wire [4:0] inc_n,
	input wire clear,
	output wire [39:0] count
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"

	reg on;	/* ROP_CTRL[0] */
	reg [7:0] count_lo0_r;
	reg [7:0] count_lo1_r;
	reg [7:0] count_mid0_r;
	reg [7:0] count_mid1_r;
	reg [7:0] count_hi_r;
	assign count = {count_hi_r, count_mid1_r, count_mid0_r, count_lo1_r, count_lo0_r};

	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] rst_n_rep;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rst_n_rep <= 4'b0000;
		else
			rst_n_rep <= 4'b1111;
	end

	wire [2:0] clear_buf = {3{clear}};

	wire inc_en = inc_valid && on;

	/* the count (from 0 after a clear) + this beat's samples */
	wire [39:0] count_next;
	/* Parallel carry-select incrementer directly on count[39:0], clear mux at output (<= 10 cmos3) */
	wire [4:0] cnt_lo5_raw;
	wire raw_c5_unused;
	am_add #(.W(5)) u_cnt_lo5_r (.a(count[4:0]), .b(inc_n), .ci(1'b0), .s(cnt_lo5_raw), .co(raw_c5_unused));
	/* Shallow 5-bit carry-out for raw_c5 (<= 6 cmos3) */
	wire [4:0] g_lo5 = count[4:0] & inc_n;
	wire [4:0] p_lo5 = count[4:0] | inc_n;
	wire c3_lo5 = g_lo5[2] | (p_lo5[2] & g_lo5[1]) | (p_lo5[2] & p_lo5[1] & g_lo5[0]);
	wire raw_c5 = g_lo5[4] | (p_lo5[4] & g_lo5[3]) | (p_lo5[4] & p_lo5[3] & c3_lo5);
	wire p10_5  = (&count[10:5]);
	wire p15_11 = (&count[15:11]);
	wire p15_5  = p10_5 && p15_11;
	wire p23_16 = (&count[19:16]) && (&count[23:20]);
	wire p31_24 = (&count[27:24]) && (&count[31:28]);
	wire c11_en = inc_en && p10_5;
	wire c16_en = inc_en && p15_5;
	wire c24_en = inc_en && p15_5 && p23_16;
	wire c32_en = inc_en && p15_5 && p23_16 && p31_24;
	wire cnt_c5  = raw_c5 && inc_en;
	wire cnt_c11 = raw_c5 && c11_en;
	wire cnt_c16 = raw_c5 && c16_en;
	wire cnt_c24 = raw_c5 && c24_en;
	wire cnt_c32 = raw_c5 && c32_en;
	wire [5:0]  cnt_10_5_p1;
	wire [4:0]  cnt_15_11_p1;
	wire [7:0]  cnt_23_16_p1;
	wire [7:0]  cnt_31_24_p1;
	wire [7:0]  cnt_39_32_p1;
	wire co10_u, co15_u, co23_u, co31_u, co39_u;
	am_add #(.W(6))  u_cnt_p1_a0 (.a(count[10:5]),  .b(6'd0),  .ci(1'b1), .s(cnt_10_5_p1),  .co(co10_u));
	am_add #(.W(5))  u_cnt_p1_a1 (.a(count[15:11]), .b(5'd0),  .ci(1'b1), .s(cnt_15_11_p1), .co(co15_u));
	am_add #(.W(8))  u_cnt_p1_b0 (.a(count[23:16]), .b(8'd0),  .ci(1'b1), .s(cnt_23_16_p1), .co(co23_u));
	am_add #(.W(8))  u_cnt_p1_b1 (.a(count[31:24]), .b(8'd0),  .ci(1'b1), .s(cnt_31_24_p1), .co(co31_u));
	am_add #(.W(8))  u_cnt_p1_c  (.a(count[39:32]), .b(8'd0),  .ci(1'b1), .s(cnt_39_32_p1), .co(co39_u));
	assign count_next[4:0]   = clear_buf[0] ? (inc_en ? inc_n : 5'd0) : (inc_en ? cnt_lo5_raw : count[4:0]);
	assign count_next[10:5]  = clear_buf[0] ? 6'd0  : (cnt_c5  ? cnt_10_5_p1  : count[10:5]);
	assign count_next[15:11] = clear_buf[0] ? 5'd0  : (cnt_c11 ? cnt_15_11_p1 : count[15:11]);
	assign count_next[23:16] = clear_buf[1] ? 8'd0  : (cnt_c16 ? cnt_23_16_p1 : count[23:16]);
	assign count_next[31:24] = clear_buf[1] ? 8'd0  : (cnt_c24 ? cnt_31_24_p1 : count[31:24]);
	assign count_next[39:32] = clear_buf[2] ? 8'd0  : (cnt_c32 ? cnt_39_32_p1 : count[39:32]);
	wire unused_co_all = co10_u & co15_u & co23_u & co31_u & co39_u;

	always @(posedge clk or negedge rst_n_rep[0]) begin
		if (!rst_n_rep[0]) begin
			on <= 1'b0;
			count_lo0_r <= 8'd0;
		end else begin
			if (st_we && st_idx == GHCI_S_ROP_CTRL)
				on <= st_wdata[0];
			count_lo0_r <= count_next[7:0];
		end
	end

	always @(posedge clk or negedge rst_n_rep[1]) begin
		if (!rst_n_rep[1]) begin
			count_lo1_r <= 8'd0;
		end else begin
			count_lo1_r <= count_next[15:8];
		end
	end

	always @(posedge clk or negedge rst_n_rep[2]) begin
		if (!rst_n_rep[2]) begin
			count_mid0_r <= 8'd0;
		end else begin
			count_mid0_r <= count_next[23:16];
		end
	end

	always @(posedge clk or negedge rst_n_rep[3]) begin
		if (!rst_n_rep[3]) begin
			count_mid1_r <= 8'd0;
			count_hi_r   <= 8'd0;
		end else begin
			count_mid1_r <= count_next[31:24];
			count_hi_r   <= count_next[39:32];
		end
	end

	wire unused_ok = &{1'b0, st_wdata[31:1]};
endmodule

`default_nettype wire
