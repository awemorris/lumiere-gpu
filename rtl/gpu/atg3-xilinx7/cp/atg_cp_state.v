/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_state: the state register file STATE[0..767] (0x000-0x2FF;
 * 0x200-0x2FF the vertex stage's texture slots, CAPS[30]): written through
 * the host alias and the sequencer's µops, broadcast to the blocks (st_*),
 * read back by the host and by the CP's CPU.
 *
 * The RAM is held twice (two copies with the same writes): copy A answers
 * the host alias, copy B the CPU port and the replay.  A host write is
 * taken only when open and not to the BLT range (0x000-0x01F) while the
 * BLT is busy; otherwise it is dropped and lock_fault pulses.  A µop write
 * is always taken and wins over a host write in the same cycle (which is
 * then refused with lock_fault).
 *
 * Replay (the RESET order, design §2.6: STATE survives RESET, the blocks'
 * copies do not): a replay pulse broadcasts STATE[0..767] on st_* again,
 * one word per cycle, from the second cycle after the pulse; replay_busy
 * is 1 for 769 cycles from the cycle after the pulse.  Indices are 10
 * bits; the callers send none above 0x2FF (a read there answers an
 * undefined word).  During a replay
 * the CPU port's answer is undefined (the CPU is held in RESETTING).  The
 * RAM itself is never reset.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp_state #(
	parameter HAS_WE_REP = 0,
	parameter HAS_REPLAY_REP = 0,
	/* 0: copy A (the host alias read port) is not built and alias_rdata is
	 * zero.  Only the non-ASIC variants honour it. */
	parameter HAS_ALIAS_RD = 1
) (
input wire clk,
input wire rst_n,
	/* Host alias (from atg_cp_regs) */
input wire alias_we,
input wire [9:0] alias_idx,
input wire [31:0] alias_wdata,
input wire [9:0] alias_ridx,
output wire [31:0] alias_rdata,
	/* SET_REG and µop payloads (from atg_cp_seq) */
input wire uop_we,
input wire [11:0] uop_we_rep,
input wire [9:0] uop_idx,
input wire [31:0] uop_wdata,
	/* Locks (from atg_cp_ctl and the blocks) */
input wire open,
input wire blt_busy,
output wire lock_fault,
	/* Broadcast to the blocks */
output wire st_we,
output wire [9:0] st_idx,
output wire [31:0] st_wdata,
	/* CPU read port (atg_cpu window) */
input wire [9:0] cpu_ridx,
output wire [31:0] cpu_rdata,
	/* Replay after RESET (from atg_cp_ctl) */
input wire replay,
input wire [2:0] replay_rep,
output wire replay_busy
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"
reg [31:0] mem_b [0:767];
reg [31:0] b_q;

	integer init_i;
	initial begin
		for (init_i = 0; init_i < 768; init_i = init_i + 1)
			mem_b[init_i] = 32'd0;
	end

	/* GHCI_S_VF == 9'h020: alias_idx < {1'b0, GHCI_S_VF} <=> alias_idx[9:5] == 5'd0. */
wire alias_lt_vf = (alias_idx[9:5] == 5'd0);
wire host_locked = !open || (alias_lt_vf && blt_busy);
wire host_take = alias_we && !host_locked && !uop_we;
assign lock_fault = alias_we && (!open || uop_we || (alias_lt_vf && blt_busy));
wire unused_uwe_port = &{1'b0, uop_we_rep, replay_rep};

wire [4:0] uop_we_b;
	assign uop_we_b[0] = uop_we;
	assign uop_we_b[1] = uop_we;
	assign uop_we_b[2] = uop_we;
	assign uop_we_b[3] = uop_we;
	assign uop_we_b[4] = uop_we;
wire w = uop_we_b[0] || host_take;
	wire [9:0] widx = uop_we_b[0] ? uop_idx : alias_idx;
	wire [31:0] wdata = {
		uop_we_b[4] ? uop_wdata[31:24] : alias_wdata[31:24],
		uop_we_b[3] ? uop_wdata[23:16] : alias_wdata[23:16],
		uop_we_b[2] ? uop_wdata[15:8]  : alias_wdata[15:8],
		uop_we_b[1] ? uop_wdata[7:0]   : alias_wdata[7:0]
	};

	/* The replay: rp_rd reads word rp_idx, the next cycle broadcasts it. */
reg rp_rd;
reg rp_out;
reg [9:0] rp_idx;
wire [9:0] rp_idx_n;	/* rp_idx + 1 */
wire rp_co;

	am_add #(.W(10)) rp_add (.a(rp_idx), .b(10'd0), .ci(1'b1), .s(rp_idx_n), .co(rp_co));
reg [9:0] rp_oidx;
reg rp_out_d1, rp_out_d2;
reg [9:0] rp_oidx_d1, rp_oidx_d2;

	wire state_rst_high;
	assign state_rst_high = ~(rst_n);
wire [1:0] rp_rd_b;
	assign rp_rd_b[0] = rp_rd;
	assign rp_rd_b[1] = rp_rd;

	always @(posedge clk or posedge state_rst_high) begin
		if (state_rst_high) begin
			rp_rd <= 1'b0;
			rp_out <= 1'b0;
			rp_out_d1 <= 1'b0;
			rp_out_d2 <= 1'b0;
			rp_idx <= 10'd0;
			rp_oidx <= 10'd0;
			rp_oidx_d1 <= 10'd0;
			rp_oidx_d2 <= 10'd0;
		end else begin
			rp_out <= rp_rd;
			rp_out_d1 <= rp_out;
			rp_out_d2 <= rp_out_d1;
			rp_oidx <= rp_idx;
			rp_oidx_d1 <= rp_oidx;
			rp_oidx_d2 <= rp_oidx_d1;
			if (replay) begin
				rp_rd <= 1'b1;
				rp_idx <= 10'd0;
			end else if (rp_rd_b[0]) begin
				if (rp_idx == 10'h2FF)
					rp_rd <= 1'b0;
				rp_idx <= rp_idx_n;
			end
		end
	end

	reg [9:0] b_ridx_r;
	reg [9:0] widx_r;
	reg [31:0] wdata_r;
	reg w_r;
	reg [31:0] b_q_pipe;
wire [2:0] w_b;
	assign w_b[0] = w;
	assign w_b[1] = w;
	assign w_b[2] = w;

	always @(posedge clk or posedge state_rst_high) begin
		if (state_rst_high) begin
			b_ridx_r     <= 10'd0;
			w_r          <= 1'b0;
			widx_r       <= 10'd0;
			wdata_r      <= 32'd0;
		end else begin
			b_ridx_r <= rp_rd_b[1] ? rp_idx : cpu_ridx;
			w_r <= w;
			widx_r <= widx;
			wdata_r <= wdata;
		end
	end

	always @(posedge clk) begin
		if (w_r)
			mem_b[widx_r] <= wdata_r;
		b_q <= mem_b[b_ridx_r];
	end

	always @(posedge clk or posedge state_rst_high) begin
		if (state_rst_high)
			b_q_pipe <= 32'd0;
		else
			b_q_pipe <= b_q;
	end

assign cpu_rdata = b_q_pipe;
assign replay_busy = rp_rd || rp_out || rp_out_d1 || rp_out_d2;
assign st_we = w || rp_out_d2;
assign st_idx = w_b[0] ? widx : rp_oidx_d2;
assign st_wdata = {
		w_b[2] ? wdata[31:16] : b_q_pipe[31:16],
		w_b[1] ? wdata[15:0]  : b_q_pipe[15:0]
	};
	/* Copy A: the host alias read port (latency 3: index, RAM, output). */
	generate if (HAS_ALIAS_RD) begin : g_alias_rd
		reg [9:0] alias_ridx_r;
		reg [31:0] a_q_pipe;
	reg [31:0] a_q;
	reg [31:0] mem_a [0:767];
		integer init_a;
		initial begin
			for (init_a = 0; init_a < 768; init_a = init_a + 1)
				mem_a[init_a] = 32'd0;
		end

		always @(posedge clk or posedge state_rst_high) begin
			if (state_rst_high)
				alias_ridx_r <= 10'd0;
			else
				alias_ridx_r <= alias_ridx;
		end

		always @(posedge clk) begin
			if (w_r)
				mem_a[widx_r] <= wdata_r;
			a_q <= mem_a[alias_ridx_r];
		end

		always @(posedge clk or posedge state_rst_high) begin
			if (state_rst_high)
				a_q_pipe <= 32'd0;
			else
				a_q_pipe <= a_q;
		end

	assign alias_rdata = a_q_pipe;
	end else begin : g_no_alias_rd
	assign alias_rdata = 32'd0;
	end endgenerate
wire unused_rp = &{1'b0, rp_co};
endmodule

`default_nettype wire
