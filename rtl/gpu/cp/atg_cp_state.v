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
`ifdef SYNTH_ASIC
	/* 5nm ASIC: 4-bit nibble-banked SRAMs (ABITS+WIDTH = 10+4 = 14 <= 16) with 2-cycle read latency. */
	reg [3:0] mem_a_n0 [0:767];
	reg [3:0] mem_a_n1 [0:767];
	reg [3:0] mem_a_n2 [0:767];
	reg [3:0] mem_a_n3 [0:767];
	reg [3:0] mem_a_n4 [0:767];
	reg [3:0] mem_a_n5 [0:767];
	reg [3:0] mem_a_n6 [0:767];
	reg [3:0] mem_a_n7 [0:767];
	reg [3:0] mem_b_n0 [0:767];
	reg [3:0] mem_b_n1 [0:767];
	reg [3:0] mem_b_n2 [0:767];
	reg [3:0] mem_b_n3 [0:767];
	reg [3:0] mem_b_n4 [0:767];
	reg [3:0] mem_b_n5 [0:767];
	reg [3:0] mem_b_n6 [0:767];
	reg [3:0] mem_b_n7 [0:767];
	reg [31:0] a_q;
	reg [31:0] b_q;

	integer init_i;
	initial begin
		for (init_i = 0; init_i < 768; init_i = init_i + 1) begin
			mem_a_n0[init_i] = 4'd0; mem_a_n1[init_i] = 4'd0;
			mem_a_n2[init_i] = 4'd0; mem_a_n3[init_i] = 4'd0;
			mem_a_n4[init_i] = 4'd0; mem_a_n5[init_i] = 4'd0;
			mem_a_n6[init_i] = 4'd0; mem_a_n7[init_i] = 4'd0;
			mem_b_n0[init_i] = 4'd0; mem_b_n1[init_i] = 4'd0;
			mem_b_n2[init_i] = 4'd0; mem_b_n3[init_i] = 4'd0;
			mem_b_n4[init_i] = 4'd0; mem_b_n5[init_i] = 4'd0;
			mem_b_n6[init_i] = 4'd0; mem_b_n7[init_i] = 4'd0;
		end
	end
`else
	reg [31:0] mem_b [0:767];
	reg [31:0] b_q;

	integer init_i;
	initial begin
		for (init_i = 0; init_i < 768; init_i = init_i + 1)
			mem_b[init_i] = 32'd0;
	end
`endif

	/* GHCI_S_VF == 9'h020: alias_idx < {1'b0, GHCI_S_VF} <=> alias_idx[9:5] == 5'd0. */
	wire alias_lt_vf = (alias_idx[9:5] == 5'd0);
	wire host_locked = !open || (alias_lt_vf && blt_busy);
`ifdef SYNTH_ASIC
	wire [11:0] uwe_b   = (HAS_WE_REP != 0) ? uop_we_rep : {12{uop_we}};
	wire [11:0] htake_b = {12{alias_we && !host_locked}} & ~uwe_b;
	wire [2:0]  rp_in_b = (HAS_REPLAY_REP != 0) ? replay_rep : {3{replay}};
	wire host_take      = htake_b[0];
	assign lock_fault   = alias_we && (!open || uwe_b[2] || (alias_lt_vf && blt_busy));
	wire unused_uwe_port = &{1'b0, uop_we, uop_we_rep, replay, replay_rep};
`else
	wire host_take = alias_we && !host_locked && !uop_we;
	assign lock_fault = alias_we && (!open || uop_we || (alias_lt_vf && blt_busy));
	wire unused_uwe_port = &{1'b0, uop_we_rep, replay_rep};
`endif

`ifdef SYNTH_KINTEX7
	wire [4:0] uop_we_b;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_uwb0 (.I0(uop_we), .O(uop_we_b[0]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_uwb1 (.I0(uop_we), .O(uop_we_b[1]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_uwb2 (.I0(uop_we), .O(uop_we_b[2]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_uwb3 (.I0(uop_we), .O(uop_we_b[3]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_uwb4 (.I0(uop_we), .O(uop_we_b[4]));
	wire w = uop_we_b[0] || host_take;
	(* keep = "true" *) wire [9:0] widx = uop_we_b[0] ? uop_idx : alias_idx;
	(* keep = "true" *) wire [31:0] wdata = {
		uop_we_b[4] ? uop_wdata[31:24] : alias_wdata[31:24],
		uop_we_b[3] ? uop_wdata[23:16] : alias_wdata[23:16],
		uop_we_b[2] ? uop_wdata[15:8]  : alias_wdata[15:8],
		uop_we_b[1] ? uop_wdata[7:0]   : alias_wdata[7:0]
	};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [4:0] uop_we_b;
	assign uop_we_b[0] = uop_we;
	assign uop_we_b[1] = uop_we;
	assign uop_we_b[2] = uop_we;
	assign uop_we_b[3] = uop_we;
	assign uop_we_b[4] = uop_we;
	wire w = uop_we_b[0] || host_take;
	(* keep = "true" *) wire [9:0] widx = uop_we_b[0] ? uop_idx : alias_idx;
	(* keep = "true" *) wire [31:0] wdata = {
		uop_we_b[4] ? uop_wdata[31:24] : alias_wdata[31:24],
		uop_we_b[3] ? uop_wdata[23:16] : alias_wdata[23:16],
		uop_we_b[2] ? uop_wdata[15:8]  : alias_wdata[15:8],
		uop_we_b[1] ? uop_wdata[7:0]   : alias_wdata[7:0]
	};
`else
	wire w = uop_we || host_take;
	wire [9:0] widx = uop_we ? uop_idx : alias_idx;
	wire [31:0] wdata = uop_we ? uop_wdata : alias_wdata;
`endif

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

`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) wire state_rst_high;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h1)) u_st_rst (.I0(rst_n), .O(state_rst_high));
	wire [1:0] rp_rd_b;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_rpr0 (.I0(rp_rd), .O(rp_rd_b[0]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_rpr1 (.I0(rp_rd), .O(rp_rd_b[1]));
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true" *) wire state_rst_high;
	assign state_rst_high = |(((2'h1) >> (rst_n)) & 1'b1);
	wire [1:0] rp_rd_b;
	assign rp_rd_b[0] = rp_rd;
	assign rp_rd_b[1] = rp_rd;
`endif

`ifdef SYNTH_KINTEX7
	always @(posedge clk or posedge state_rst_high) begin
		if (state_rst_high) begin
`elsif SYNTH_KINTEX_ULTRASCALE
	always @(posedge clk or posedge state_rst_high) begin
		if (state_rst_high) begin
`else
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
`endif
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
`ifdef SYNTH_ASIC
			if (rp_in_b[0]) begin
`else
			if (replay) begin
`endif
				rp_rd <= 1'b1;
				rp_idx <= 10'd0;
`ifdef SYNTH_KINTEX7
			end else if (rp_rd_b[0]) begin
`elsif SYNTH_KINTEX_ULTRASCALE
			end else if (rp_rd_b[0]) begin
`else
			end else if (rp_rd) begin
`endif
				if (rp_idx == 10'h2FF)
					rp_rd <= 1'b0;
				rp_idx <= rp_idx_n;
			end
		end
	end

`ifdef SYNTH_ASIC
	assign replay_busy = rp_rd || rp_out || rp_out2;
	(* keep = "true" *) wire state_rst_asic = !rst_n;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] rp_rd_lo_rep, rp_rd_hi_rep;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] rp_rd_nx_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [11:0] u_w_a_r, u_w_b_r, h_w_a_r, h_w_b_r;
	reg [9:0] u_widx_a_r, u_widx_b_r, h_widx_a_r, h_widx_b_r;
	reg [31:0] u_wdata_r, h_wdata_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] a_byp_u_b, a_byp_h_b, b_byp_u_b, b_byp_h_b;
	reg [31:0] a_byp_ud, a_byp_hd, b_byp_ud, b_byp_hd;
	reg rp_out2;
	reg [9:0] rp_oidx2;
	reg [31:0] a_q_pipe, b_q_pipe;
	wire [9:0] b_ridx_b0 = {rp_rd_hi_rep[0] ? rp_idx[9:5] : cpu_ridx[9:5], rp_rd_lo_rep[0] ? rp_idx[4:0] : cpu_ridx[4:0]};
	wire [9:0] b_ridx_b1 = {rp_rd_hi_rep[1] ? rp_idx[9:5] : cpu_ridx[9:5], rp_rd_lo_rep[1] ? rp_idx[4:0] : cpu_ridx[4:0]};
	wire [9:0] b_ridx_b2 = {rp_rd_hi_rep[2] ? rp_idx[9:5] : cpu_ridx[9:5], rp_rd_lo_rep[2] ? rp_idx[4:0] : cpu_ridx[4:0]};
	wire [9:0] b_ridx_b3 = {rp_rd_hi_rep[3] ? rp_idx[9:5] : cpu_ridx[9:5], rp_rd_lo_rep[3] ? rp_idx[4:0] : cpu_ridx[4:0]};
	wire [9:0] b_ridx_b4 = {rp_rd_hi_rep[4] ? rp_idx[9:5] : cpu_ridx[9:5], rp_rd_lo_rep[4] ? rp_idx[4:0] : cpu_ridx[4:0]};
	wire [9:0] b_ridx_b5 = {rp_rd_hi_rep[5] ? rp_idx[9:5] : cpu_ridx[9:5], rp_rd_lo_rep[5] ? rp_idx[4:0] : cpu_ridx[4:0]};
	wire [9:0] b_ridx_b6 = {rp_rd_hi_rep[6] ? rp_idx[9:5] : cpu_ridx[9:5], rp_rd_lo_rep[6] ? rp_idx[4:0] : cpu_ridx[4:0]};
	wire [9:0] b_ridx_b7 = {rp_rd_hi_rep[7] ? rp_idx[9:5] : cpu_ridx[9:5], rp_rd_lo_rep[7] ? rp_idx[4:0] : cpu_ridx[4:0]};
	wire [9:0] b_ridx_nx_u = {rp_rd_nx_b[1] ? rp_idx[9:4] : cpu_ridx[9:4], rp_rd_nx_b[0] ? rp_idx[3:0] : cpu_ridx[3:0]};
	wire [9:0] b_ridx_nx_h = {rp_rd_nx_b[3] ? rp_idx[9:4] : cpu_ridx[9:4], rp_rd_nx_b[2] ? rp_idx[3:0] : cpu_ridx[3:0]};

	always @(posedge clk or posedge state_rst_asic) begin
		if (state_rst_asic) begin
			rp_rd_lo_rep <= 8'd0;
			rp_rd_hi_rep <= 8'd0;
			rp_rd_nx_b <= 4'd0;
			u_w_a_r <= 12'd0;
			u_w_b_r <= 12'd0;
			h_w_a_r <= 12'd0;
			h_w_b_r <= 12'd0;
			u_widx_a_r <= 10'd0;
			u_widx_b_r <= 10'd0;
			h_widx_a_r <= 10'd0;
			h_widx_b_r <= 10'd0;
			u_wdata_r <= 32'd0;
			h_wdata_r <= 32'd0;
			a_byp_u_b <= 4'd0;
			a_byp_h_b <= 4'd0;
			b_byp_u_b <= 4'd0;
			b_byp_h_b <= 4'd0;
			a_byp_ud <= 32'd0;
			a_byp_hd <= 32'd0;
			b_byp_ud <= 32'd0;
			b_byp_hd <= 32'd0;
			rp_out2 <= 1'b0;
			rp_oidx2 <= 10'd0;
		end else begin
			u_w_a_r <= {12{uwe_b[0]}};
			u_w_b_r <= {12{uwe_b[1]}};
			h_w_a_r <= {12{htake_b[0]}};
			h_w_b_r <= {12{htake_b[1]}};
			u_widx_a_r <= uop_idx;
			u_widx_b_r <= uop_idx;
			h_widx_a_r <= alias_idx;
			h_widx_b_r <= alias_idx;
			u_wdata_r <= uop_wdata;
			h_wdata_r <= alias_wdata;
			a_byp_u_b[0] <= u_w_a_r[8]  && (alias_ridx == u_widx_a_r);
			a_byp_u_b[1] <= u_w_a_r[9]  && (alias_ridx == u_widx_a_r);
			a_byp_u_b[2] <= u_w_a_r[10] && (alias_ridx == u_widx_a_r);
			a_byp_u_b[3] <= u_w_a_r[11] && (alias_ridx == u_widx_a_r);
			a_byp_h_b[0] <= h_w_a_r[8]  && (alias_ridx == h_widx_a_r);
			a_byp_h_b[1] <= h_w_a_r[9]  && (alias_ridx == h_widx_a_r);
			a_byp_h_b[2] <= h_w_a_r[10] && (alias_ridx == h_widx_a_r);
			a_byp_h_b[3] <= h_w_a_r[11] && (alias_ridx == h_widx_a_r);
			b_byp_u_b[0] <= u_w_b_r[8]  && (b_ridx_nx_u == u_widx_b_r);
			b_byp_u_b[1] <= u_w_b_r[9]  && (b_ridx_nx_u == u_widx_b_r);
			b_byp_u_b[2] <= u_w_b_r[10] && (b_ridx_nx_u == u_widx_b_r);
			b_byp_u_b[3] <= u_w_b_r[11] && (b_ridx_nx_u == u_widx_b_r);
			b_byp_h_b[0] <= h_w_b_r[8]  && (b_ridx_nx_h == h_widx_b_r);
			b_byp_h_b[1] <= h_w_b_r[9]  && (b_ridx_nx_h == h_widx_b_r);
			b_byp_h_b[2] <= h_w_b_r[10] && (b_ridx_nx_h == h_widx_b_r);
			b_byp_h_b[3] <= h_w_b_r[11] && (b_ridx_nx_h == h_widx_b_r);
			a_byp_ud <= u_wdata_r;
			a_byp_hd <= h_wdata_r;
			b_byp_ud <= u_wdata_r;
			b_byp_hd <= h_wdata_r;
			rp_out2 <= rp_out;
			rp_oidx2 <= rp_oidx;
			if (rp_in_b[1]) begin
				rp_rd_lo_rep <= 8'hFF;
				rp_rd_nx_b <= 4'hF;
			end else if (rp_rd && rp_idx == 10'h2FF) begin
				rp_rd_lo_rep <= 8'd0;
				rp_rd_nx_b <= 4'd0;
			end
			if (rp_in_b[2]) begin
				rp_rd_hi_rep <= 8'hFF;
			end else if (rp_rd && rp_idx == 10'h2FF) begin
				rp_rd_hi_rep <= 8'd0;
			end
		end
	end

	always @(posedge clk) begin
		a_q <= {mem_a_n7[alias_ridx], mem_a_n6[alias_ridx], mem_a_n5[alias_ridx], mem_a_n4[alias_ridx],
			mem_a_n3[alias_ridx], mem_a_n2[alias_ridx], mem_a_n1[alias_ridx], mem_a_n0[alias_ridx]};
		b_q <= {mem_b_n7[b_ridx_b7], mem_b_n6[b_ridx_b6], mem_b_n5[b_ridx_b5], mem_b_n4[b_ridx_b4],
			mem_b_n3[b_ridx_b3], mem_b_n2[b_ridx_b2], mem_b_n1[b_ridx_b1], mem_b_n0[b_ridx_b0]};
		if (u_w_a_r[0] || h_w_a_r[0]) mem_a_n0[u_w_a_r[0] ? u_widx_a_r : h_widx_a_r] <= u_w_a_r[0] ? u_wdata_r[3:0]   : h_wdata_r[3:0];
		if (u_w_a_r[1] || h_w_a_r[1]) mem_a_n1[u_w_a_r[1] ? u_widx_a_r : h_widx_a_r] <= u_w_a_r[1] ? u_wdata_r[7:4]   : h_wdata_r[7:4];
		if (u_w_a_r[2] || h_w_a_r[2]) mem_a_n2[u_w_a_r[2] ? u_widx_a_r : h_widx_a_r] <= u_w_a_r[2] ? u_wdata_r[11:8]  : h_wdata_r[11:8];
		if (u_w_a_r[3] || h_w_a_r[3]) mem_a_n3[u_w_a_r[3] ? u_widx_a_r : h_widx_a_r] <= u_w_a_r[3] ? u_wdata_r[15:12] : h_wdata_r[15:12];
		if (u_w_a_r[4] || h_w_a_r[4]) mem_a_n4[u_w_a_r[4] ? u_widx_a_r : h_widx_a_r] <= u_w_a_r[4] ? u_wdata_r[19:16] : h_wdata_r[19:16];
		if (u_w_a_r[5] || h_w_a_r[5]) mem_a_n5[u_w_a_r[5] ? u_widx_a_r : h_widx_a_r] <= u_w_a_r[5] ? u_wdata_r[23:20] : h_wdata_r[23:20];
		if (u_w_a_r[6] || h_w_a_r[6]) mem_a_n6[u_w_a_r[6] ? u_widx_a_r : h_widx_a_r] <= u_w_a_r[6] ? u_wdata_r[27:24] : h_wdata_r[27:24];
		if (u_w_a_r[7] || h_w_a_r[7]) mem_a_n7[u_w_a_r[7] ? u_widx_a_r : h_widx_a_r] <= u_w_a_r[7] ? u_wdata_r[31:28] : h_wdata_r[31:28];
		if (u_w_b_r[0] || h_w_b_r[0]) mem_b_n0[u_w_b_r[0] ? u_widx_b_r : h_widx_b_r] <= u_w_b_r[0] ? u_wdata_r[3:0]   : h_wdata_r[3:0];
		if (u_w_b_r[1] || h_w_b_r[1]) mem_b_n1[u_w_b_r[1] ? u_widx_b_r : h_widx_b_r] <= u_w_b_r[1] ? u_wdata_r[7:4]   : h_wdata_r[7:4];
		if (u_w_b_r[2] || h_w_b_r[2]) mem_b_n2[u_w_b_r[2] ? u_widx_b_r : h_widx_b_r] <= u_w_b_r[2] ? u_wdata_r[11:8]  : h_wdata_r[11:8];
		if (u_w_b_r[3] || h_w_b_r[3]) mem_b_n3[u_w_b_r[3] ? u_widx_b_r : h_widx_b_r] <= u_w_b_r[3] ? u_wdata_r[15:12] : h_wdata_r[15:12];
		if (u_w_b_r[4] || h_w_b_r[4]) mem_b_n4[u_w_b_r[4] ? u_widx_b_r : h_widx_b_r] <= u_w_b_r[4] ? u_wdata_r[19:16] : h_wdata_r[19:16];
		if (u_w_b_r[5] || h_w_b_r[5]) mem_b_n5[u_w_b_r[5] ? u_widx_b_r : h_widx_b_r] <= u_w_b_r[5] ? u_wdata_r[23:20] : h_wdata_r[23:20];
		if (u_w_b_r[6] || h_w_b_r[6]) mem_b_n6[u_w_b_r[6] ? u_widx_b_r : h_widx_b_r] <= u_w_b_r[6] ? u_wdata_r[27:24] : h_wdata_r[27:24];
		if (u_w_b_r[7] || h_w_b_r[7]) mem_b_n7[u_w_b_r[7] ? u_widx_b_r : h_widx_b_r] <= u_w_b_r[7] ? u_wdata_r[31:28] : h_wdata_r[31:28];
		a_q_pipe[7:0]   <= a_byp_u_b[0] ? a_byp_ud[7:0]   : (a_byp_h_b[0] ? a_byp_hd[7:0]   : a_q[7:0]);
		a_q_pipe[15:8]  <= a_byp_u_b[1] ? a_byp_ud[15:8]  : (a_byp_h_b[1] ? a_byp_hd[15:8]  : a_q[15:8]);
		a_q_pipe[23:16] <= a_byp_u_b[2] ? a_byp_ud[23:16] : (a_byp_h_b[2] ? a_byp_hd[23:16] : a_q[23:16]);
		a_q_pipe[31:24] <= a_byp_u_b[3] ? a_byp_ud[31:24] : (a_byp_h_b[3] ? a_byp_hd[31:24] : a_q[31:24]);
		b_q_pipe[7:0]   <= b_byp_u_b[0] ? b_byp_ud[7:0]   : (b_byp_h_b[0] ? b_byp_hd[7:0]   : b_q[7:0]);
		b_q_pipe[15:8]  <= b_byp_u_b[1] ? b_byp_ud[15:8]  : (b_byp_h_b[1] ? b_byp_hd[15:8]  : b_q[15:8]);
		b_q_pipe[23:16] <= b_byp_u_b[2] ? b_byp_ud[23:16] : (b_byp_h_b[2] ? b_byp_hd[23:16] : b_q[23:16]);
		b_q_pipe[31:24] <= b_byp_u_b[3] ? b_byp_ud[31:24] : (b_byp_h_b[3] ? b_byp_hd[31:24] : b_q[31:24]);
	end

	assign alias_rdata = a_q_pipe;
	assign cpu_rdata = b_q_pipe;
	assign st_we = uwe_b[3] || htake_b[3] || rp_out2;
	assign st_idx = {
		uwe_b[4] ? uop_idx[9:5] : (htake_b[4] ? alias_idx[9:5] : rp_oidx2[9:5]),
		uwe_b[3] ? uop_idx[4:0] : (htake_b[3] ? alias_idx[4:0] : rp_oidx2[4:0])
	};
	assign st_wdata = {
		uwe_b[10] ? uop_wdata[31:28] : (htake_b[10] ? alias_wdata[31:28] : b_q_pipe[31:28]),
		uwe_b[9]  ? uop_wdata[27:24] : (htake_b[9]  ? alias_wdata[27:24] : b_q_pipe[27:24]),
		uwe_b[8]  ? uop_wdata[23:18] : (htake_b[8]  ? alias_wdata[23:18] : b_q_pipe[23:18]),
		uwe_b[7]  ? uop_wdata[17:12] : (htake_b[7]  ? alias_wdata[17:12] : b_q_pipe[17:12]),
		uwe_b[6]  ? uop_wdata[11:6]  : (htake_b[6]  ? alias_wdata[11:6]  : b_q_pipe[11:6]),
		uwe_b[5]  ? uop_wdata[5:0]   : (htake_b[5]  ? alias_wdata[5:0]   : b_q_pipe[5:0])
	};
`elsif SYNTH_KINTEX7
	(* dont_touch = "true" *) reg [9:0] b_ridx_r;
	(* dont_touch = "true" *) reg [9:0] widx_r;
	(* dont_touch = "true" *) reg [31:0] wdata_r;
	(* dont_touch = "true" *) reg w_r;
	(* dont_touch = "true" *) reg [31:0] b_q_pipe;
	wire [2:0] w_b;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wb0 (.I0(w), .O(w_b[0]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wb1 (.I0(w), .O(w_b[1]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wb2 (.I0(w), .O(w_b[2]));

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
		(* dont_touch = "true" *) reg [9:0] alias_ridx_r;
		(* dont_touch = "true" *) reg [31:0] a_q_pipe;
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
`elsif SYNTH_KINTEX_ULTRASCALE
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
`else
	assign replay_busy = rp_rd || rp_out;
	always @(posedge clk) begin
		if (w)
			mem_b[widx] <= wdata;
		b_q <= mem_b[rp_rd ? rp_idx : cpu_ridx];
	end

	/* Copy A: the host alias read port (latency 1). */
	generate if (HAS_ALIAS_RD) begin : g_alias_rd
		reg [31:0] a_q;
		reg [31:0] mem_a [0:767];
		integer init_a;
		initial begin
			for (init_a = 0; init_a < 768; init_a = init_a + 1)
				mem_a[init_a] = 32'd0;
		end

		always @(posedge clk) begin
			if (w)
				mem_a[widx] <= wdata;
			a_q <= mem_a[alias_ridx];
		end

		assign alias_rdata = a_q;
	end else begin : g_no_alias_rd
		assign alias_rdata = 32'd0;
	end endgenerate

	assign cpu_rdata = b_q;
	assign st_we = w || rp_out;
	assign st_idx = w ? widx : rp_oidx;
	assign st_wdata = w ? wdata : b_q;
`endif
	wire unused_rp = &{1'b0, rp_co};
endmodule

`default_nettype wire
