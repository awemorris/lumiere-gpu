/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop_cache: 4-Way Set-Associative L1 Tile Cache for ROP.
 *
 * Parameters:
 *   LINE_BYTES: 64 bytes (1 AMB burst line).
 *   WAYS: 4 ways.
 *   SETS_LOG2: 5 (32 sets -> 32 * 4 * 64B = 8 KiB capacity).
 *
 * Features:
 *   - RAMB36E1 block RAM inference for 64B data lines with per-byte write enable.
 *   - Parallel 4-way tag comparison and 1-cycle hit latency.
 *   - Tree-PLRU pseudo-LRU replacement policy.
 *   - Write-back policy with dirty bit tracking.
 *   - Line eviction and memory refill via AMB client interface.
 *   - Flush control to drain all dirty lines to memory.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

module atg_rop_cache #(
	parameter LINE_BYTES = 64,
	parameter WAYS       = 4,
	parameter SETS_LOG2  = 5    /* 32 sets * 4 ways * 64B = 8 KiB */
) (
	input  wire        clk,
	input  wire        rst_n,

	/* ROP pipeline read/write port */
	input  wire        req_valid,
	output wire        req_ready,
	input  wire        req_write,
	input  wire [31:0] req_addr,
	input  wire [LINE_BYTES-1:0]   req_be,
	input  wire [LINE_BYTES*8-1:0] req_wdata,
	output reg         rsp_valid,
	output reg  [LINE_BYTES*8-1:0] rsp_rdata,

	/* External AMB / L2 bus port */
	output reg         mem_req_valid,
	input  wire        mem_req_ready,
	output reg         mem_req_write,
	output reg  [32-((LINE_BYTES==64)?6:5)-1:0] mem_req_line,
	output reg  [LINE_BYTES*8-1:0] mem_req_wdata,
	input  wire        mem_rsp_valid,
	input  wire [LINE_BYTES*8-1:0] mem_rsp_rdata,

	/* Optional Flush & Status */
	input  wire        flush,
	output wire        busy
);
	localparam LINE_SHIFT = (LINE_BYTES == 64) ? 6 : 5;
	localparam NUM_SETS   = 1 << SETS_LOG2;
	localparam TAG_W      = 32 - SETS_LOG2 - LINE_SHIFT;
	localparam LA_W       = 32 - LINE_SHIFT;
	localparam TOTAL_LINES = WAYS * NUM_SETS;

`ifdef SYNTH_ASIC
	/*
	 * ASIC 13-FO4 / Fanout <= 16 / SRAM latency = 2 implementation:
	 *   - Tag and data storage use 2-cycle-read synchronous SRAM banks
	 *     (am_ram_block + output pipeline register = 2 cycles read latency).
	 *   - Per-byte data SRAM banks avoid read-modify-write hazards.
	 *   - Registered FSM stages and replicated address/control FFs keep
	 *     logic depth <= 13 cmos3 and all fanouts <= 16.
	 */
	localparam integer NB_GRP = (LINE_BYTES + 7) / 8;
	localparam integer DATA_W_BITS = LINE_BYTES * 8;
	localparam integer ND_GRP = LINE_BYTES * 2;
	localparam integer NBE_GRP = (LINE_BYTES + 15) / 16;

	reg [WAYS-1:0] valid [0:NUM_SETS-1];
	reg [WAYS-1:0] dirty [0:NUM_SETS-1];
	reg [2:0]      plru  [0:NUM_SETS-1];
`ifdef CFG_ROP_FAST_CLEAR
	reg [WAYS-1:0] fast_cleared [0:NUM_SETS-1];
`endif

	/* Replicated address & control FFs (<= 8 SRAM banks per copy, <= 7 bits per tag bank) */
	(* keep = "true", dont_touch = "true" *) reg [SETS_LOG2+1:0] sram_raddr_rep [0:NB_GRP-1];
	(* keep = "true", dont_touch = "true" *) reg [SETS_LOG2+1:0] sram_waddr_rep [0:NB_GRP-1];
	(* keep = "true", dont_touch = "true" *) reg [LINE_BYTES-1:0]   sram_we_r;
	(* keep = "true", dont_touch = "true" *) reg [LINE_BYTES*8-1:0] sram_wdata_r;
	wire [LINE_BYTES*8-1:0] sram_rd_q1;
	reg  [LINE_BYTES*8-1:0] sram_rd_q2;

	localparam integer TW_0 = 7;
	localparam integer TW_1 = 7;
	localparam integer TW_2 = (TAG_W > 14) ? (TAG_W - 14) : 1;
	(* keep = "true", dont_touch = "true" *) reg [SETS_LOG2-1:0] tag_raddr_rep [0:WAYS*3-1];
	(* keep = "true", dont_touch = "true" *) reg [SETS_LOG2-1:0] tag_waddr_rep [0:WAYS*3-1];
	(* keep = "true", dont_touch = "true" *) reg [WAYS*3-1:0]    tag_we_r;
	(* keep = "true", dont_touch = "true" *) reg [TAG_W-1:0]     tag_wdata_r;
	wire [TAG_W-1:0] tag_rd_q1 [0:WAYS-1];
	reg  [TAG_W-1:0] tag_rd_q2 [0:WAYS-1];

	genvar gb, gw;
	generate
	for (gb = 0; gb < LINE_BYTES; gb = gb + 1) begin : g_dbank
		am_ram_block #(
			.W(8),
			.ADDR_W(SETS_LOG2 + 2)
		) u_dbank (
			.clk(clk),
			.ena(1'b1),
			.wea(sram_we_r[gb]),
			.addra(sram_waddr_rep[gb / 8]),
			.dina(sram_wdata_r[8 * gb +: 8]),
			.enb(1'b1),
			.addrb(sram_raddr_rep[gb / 8]),
			.doutb(sram_rd_q1[8 * gb +: 8])
		);
	end
	for (gw = 0; gw < WAYS; gw = gw + 1) begin : g_tbank
		am_ram_block #(.W(TW_0), .ADDR_W(SETS_LOG2)) u_tb0 (
			.clk(clk), .ena(1'b1), .wea(tag_we_r[3*gw + 0]),
			.addra(tag_waddr_rep[3*gw + 0]), .dina(tag_wdata_r[TW_0-1:0]),
			.enb(1'b1), .addrb(tag_raddr_rep[3*gw + 0]), .doutb(tag_rd_q1[gw][TW_0-1:0])
		);
		am_ram_block #(.W(TW_1), .ADDR_W(SETS_LOG2)) u_tb1 (
			.clk(clk), .ena(1'b1), .wea(tag_we_r[3*gw + 1]),
			.addra(tag_waddr_rep[3*gw + 1]), .dina(tag_wdata_r[TW_0+TW_1-1:TW_0]),
			.enb(1'b1), .addrb(tag_raddr_rep[3*gw + 1]), .doutb(tag_rd_q1[gw][TW_0+TW_1-1:TW_0])
		);
		am_ram_block #(.W(TW_2), .ADDR_W(SETS_LOG2)) u_tb2 (
			.clk(clk), .ena(1'b1), .wea(tag_we_r[3*gw + 2]),
			.addra(tag_waddr_rep[3*gw + 2]), .dina(tag_wdata_r[TAG_W-1:TW_0+TW_1]),
			.enb(1'b1), .addrb(tag_raddr_rep[3*gw + 2]), .doutb(tag_rd_q1[gw][TAG_W-1:TW_0+TW_1])
		);
	end
	endgenerate

	always @(posedge clk) begin
		sram_rd_q2 <= sram_rd_q1;
		tag_rd_q2[0] <= tag_rd_q1[0];
		tag_rd_q2[1] <= tag_rd_q1[1];
		tag_rd_q2[2] <= tag_rd_q1[2];
		tag_rd_q2[3] <= tag_rd_q1[3];
	end

	/* Tree-PLRU victim selection & update */
	function [1:0] get_victim;
		input [WAYS-1:0] v_val;
		input [2:0] p;
		begin
			if (!v_val[0])      get_victim = 2'd0;
			else if (!v_val[1]) get_victim = 2'd1;
			else if (!v_val[2]) get_victim = 2'd2;
			else if (!v_val[3]) get_victim = 2'd3;
			else if (!p[0])     get_victim = (!p[1]) ? 2'd0 : 2'd1;
			else                get_victim = (!p[2]) ? 2'd2 : 2'd3;
		end
	endfunction

	function [2:0] update_plru;
		input [2:0] p;
		input [1:0] acc_way;
		begin
			case (acc_way)
			2'd0: update_plru = {p[2], 1'b1, 1'b1};
			2'd1: update_plru = {p[2], 1'b0, 1'b1};
			2'd2: update_plru = {1'b1, p[1], 1'b0};
			2'd3: update_plru = {1'b0, p[1], 1'b0};
			default: update_plru = p;
			endcase
		end
	endfunction

	localparam [4:0]
		S_IDLE         = 5'd0,
		S_TAG_W1       = 5'd1,
		S_TAG_W2       = 5'd2,
		S_CMP          = 5'd3,
		S_ACT          = 5'd4,
		S_DATA_W1      = 5'd5,
		S_DATA_W2      = 5'd6,
		S_DATA_OUT     = 5'd7,
		S_WR_WAIT      = 5'd8,
		S_EV_W1        = 5'd9,
		S_EV_W2        = 5'd10,
		S_EV_OUT       = 5'd11,
		S_EVICT        = 5'd12,
		S_REFILL_REQ   = 5'd13,
		S_TAG_W0       = 5'd14,
		S_FLUSH_BASE   = 5'd15,
		S_REFILL_WAIT  = 5'd16,
		S_REFILL_LATCH = 5'd17;

	/* Free-running 1-cycle input capture registers (port_fo <= 2 on data/addr inputs) */
	(* keep = "true", dont_touch = "true" *) reg [31:0]             req_addr_d1;
	(* keep = "true", dont_touch = "true" *) reg [1:0]              req_write_d1_m;
	(* keep = "true", dont_touch = "true" *) reg [7:0]              req_write_d1_dp;
	(* keep = "true", dont_touch = "true" *) reg [LINE_BYTES-1:0]   req_be_d1;
	(* keep = "true", dont_touch = "true" *) reg [LINE_BYTES*8-1:0] req_wdata_d1;
	(* keep = "true", dont_touch = "true" *) reg [LINE_BYTES*8-1:0] mem_rsp_rdata_d1;
	(* keep = "true", dont_touch = "true" *) reg [SETS_LOG2-1:0]    req_set_d1_t;
	(* keep = "true", dont_touch = "true" *) reg [SETS_LOG2-1:0]    req_set_d1_s [0:3];
	(* keep = "true", dont_touch = "true" *) reg [SETS_LOG2-1:0]    req_set_d1_m [0:1];
	(* keep = "true", dont_touch = "true" *) reg [7:0]              mem_rsp_valid_d1;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			mem_rsp_valid_d1 <= 8'd0;
		else
			mem_rsp_valid_d1 <= {8{mem_rsp_valid}};
	end
	always @(posedge clk) begin
		req_addr_d1      <= req_addr;
		req_write_d1_m   <= {2{req_write}};
		req_write_d1_dp  <= {8{req_write}};
		req_be_d1        <= req_be;
		req_wdata_d1     <= req_wdata;
		mem_rsp_rdata_d1 <= mem_rsp_rdata;
		req_set_d1_t     <= req_addr[LINE_SHIFT+SETS_LOG2-1 : LINE_SHIFT];
		req_set_d1_s[0]  <= req_addr[LINE_SHIFT+SETS_LOG2-1 : LINE_SHIFT];
		req_set_d1_s[1]  <= req_addr[LINE_SHIFT+SETS_LOG2-1 : LINE_SHIFT];
		req_set_d1_s[2]  <= req_addr[LINE_SHIFT+SETS_LOG2-1 : LINE_SHIFT];
		req_set_d1_s[3]  <= req_addr[LINE_SHIFT+SETS_LOG2-1 : LINE_SHIFT];
		req_set_d1_m[0]  <= req_addr[LINE_SHIFT+SETS_LOG2-1 : LINE_SHIFT];
		req_set_d1_m[1]  <= req_addr[LINE_SHIFT+SETS_LOG2-1 : LINE_SHIFT];
	end

	(* keep = "true", dont_touch = "true" *) reg [NUM_SETS-1:0] cur_set_oh_r, cur_set_oh_mux_r;
	(* keep = "true", dont_touch = "true" *) reg [NUM_SETS-1:0] flush_set_oh_r, flush_set_oh_mux_r;

	(* keep = "true", dont_touch = "true" *) reg [31:0] cur_req_addr;
	(* keep = "true", dont_touch = "true" *) reg [LINE_BYTES-1:0]   cur_req_be;
	(* keep = "true", dont_touch = "true" *) reg [LINE_BYTES*8-1:0] cur_req_wdata;
	(* keep = "true", dont_touch = "true" *) reg [TAG_W-1:0] cmp_victim_tag;
	(* keep = "true", dont_touch = "true" *) reg is_idle_r;

	wire [TAG_W-1:0]      cur_tag  = cur_req_addr[31 : LINE_SHIFT+SETS_LOG2];
	wire [LINE_SHIFT-1:0] byte_off = req_addr[LINE_SHIFT-1:0];

	/* Balanced 4-to-1 tree OR reduction for valid/dirty/plru reads (<= 7 cmos3) */
	wire [WAYS-1:0] v_set_or [0:NUM_SETS-1];
	wire [WAYS-1:0] d_set_or [0:NUM_SETS-1];
	wire [2:0]      p_set_or [0:NUM_SETS-1];
	wire [WAYS-1:0] fv_set_or [0:NUM_SETS-1];
	wire [WAYS-1:0] fd_set_or [0:NUM_SETS-1];
	genvar gs;
	generate
	for (gs = 0; gs < NUM_SETS; gs = gs + 1) begin : g_set_oh_mux
		assign v_set_or[gs]  = cur_set_oh_mux_r[gs]   ? valid[gs] : {WAYS{1'b0}};
		assign d_set_or[gs]  = cur_set_oh_mux_r[gs]   ? dirty[gs] : {WAYS{1'b0}};
		assign p_set_or[gs]  = cur_set_oh_mux_r[gs]   ? plru[gs]  : 3'd0;
		assign fv_set_or[gs] = flush_set_oh_mux_r[gs] ? valid[gs] : {WAYS{1'b0}};
		assign fd_set_or[gs] = flush_set_oh_mux_r[gs] ? dirty[gs] : {WAYS{1'b0}};
	end
	localparam integer NG4 = NUM_SETS / 4;
	wire [WAYS-1:0] v_l1 [0:NG4-1], d_l1 [0:NG4-1], fv_l1 [0:NG4-1], fd_l1 [0:NG4-1];
	wire [2:0]      p_l1 [0:NG4-1];
	for (gs = 0; gs < NG4; gs = gs + 1) begin : g_or_l1
		assign v_l1[gs]  = v_set_or[4*gs]  | v_set_or[4*gs+1]  | v_set_or[4*gs+2]  | v_set_or[4*gs+3];
		assign d_l1[gs]  = d_set_or[4*gs]  | d_set_or[4*gs+1]  | d_set_or[4*gs+2]  | d_set_or[4*gs+3];
		assign p_l1[gs]  = p_set_or[4*gs]  | p_set_or[4*gs+1]  | p_set_or[4*gs+2]  | p_set_or[4*gs+3];
		assign fv_l1[gs] = fv_set_or[4*gs] | fv_set_or[4*gs+1] | fv_set_or[4*gs+2] | fv_set_or[4*gs+3];
		assign fd_l1[gs] = fd_set_or[4*gs] | fd_set_or[4*gs+1] | fd_set_or[4*gs+2] | fd_set_or[4*gs+3];
	end
	wire [WAYS-1:0] v_l2_0 = v_l1[0] | v_l1[1] | v_l1[2] | v_l1[3];
	wire [WAYS-1:0] v_l2_1 = (NG4 > 4) ? (v_l1[4] | v_l1[5] | v_l1[6] | v_l1[7]) : {WAYS{1'b0}};
	wire [WAYS-1:0] d_l2_0 = d_l1[0] | d_l1[1] | d_l1[2] | d_l1[3];
	wire [WAYS-1:0] d_l2_1 = (NG4 > 4) ? (d_l1[4] | d_l1[5] | d_l1[6] | d_l1[7]) : {WAYS{1'b0}};
	wire [2:0]      p_l2_0 = p_l1[0] | p_l1[1] | p_l1[2] | p_l1[3];
	wire [2:0]      p_l2_1 = (NG4 > 4) ? (p_l1[4] | p_l1[5] | p_l1[6] | p_l1[7]) : 3'd0;
	wire [WAYS-1:0] fv_l2_0 = fv_l1[0] | fv_l1[1] | fv_l1[2] | fv_l1[3];
	wire [WAYS-1:0] fv_l2_1 = (NG4 > 4) ? (fv_l1[4] | fv_l1[5] | fv_l1[6] | fv_l1[7]) : {WAYS{1'b0}};
	wire [WAYS-1:0] fd_l2_0 = fd_l1[0] | fd_l1[1] | fd_l1[2] | fd_l1[3];
	wire [WAYS-1:0] fd_l2_1 = (NG4 > 4) ? (fd_l1[4] | fd_l1[5] | fd_l1[6] | fd_l1[7]) : {WAYS{1'b0}};
	endgenerate
	wire [WAYS-1:0] v_set_mux  = v_l2_0  | v_l2_1;
	wire [WAYS-1:0] d_set_mux  = d_l2_0  | d_l2_1;
	wire [2:0]      p_set_mux  = p_l2_0  | p_l2_1;
	wire [WAYS-1:0] fv_set_mux = fv_l2_0 | fv_l2_1;
	wire [WAYS-1:0] fd_set_mux = fd_l2_0 | fd_l2_1;

	/* Shallow 21-bit tag equality in S_CMP (<= 8 cmos3) */
	wire [WAYS-1:0] tag_eq_all;
	generate
	for (gw = 0; gw < WAYS; gw = gw + 1) begin : g_cmp
		wire [20:0] td = {{(21-TAG_W){1'b0}}, tag_rd_q2[gw] ^ cur_tag};
		wire [6:0] e3;
		genvar g3;
		for (g3 = 0; g3 < 7; g3 = g3 + 1) begin : g_e3
			assign e3[g3] = !(td[3*g3] | td[3*g3+1] | td[3*g3+2]);
		end
		assign tag_eq_all[gw] = (&e3[3:0]) & (&e3[6:4]);
	end
	endgenerate

	/* Handshake */
	assign req_ready = is_idle_r && !flush;
	assign busy = !is_idle_r || flush;

	/* 4 minimal master FSMs: ONLY these 4 cones read flush, req_valid, mem_req_ready, mem_rsp_valid (port_fo <= 15) */
	wire [3:0] nxt_tag_w0_m, nxt_tag_w0_set_m, nxt_tag_w0_idle_m, nxt_tag_w0_idle2_m, nxt_tag_w0_dp_m, nxt_tag_w0_dp2_m;
	wire [3:0] nxt_act_hit_wr_m, nxt_act_hit_wr_dp_m, nxt_act_hit_wr_hi_m, nxt_act_hit_wr_hi2_m, nxt_act_rd_hit_m, nxt_act_evict_m;
	wire [3:0] nxt_dout_m, nxt_dout_b_m, nxt_evout_m, nxt_evout_b_m, nxt_refreq_m, nxt_refill_m, nxt_refill_dp_m;
	wire [3:0] nxt_flush_init_m, nxt_flush_rd_m, nxt_flush_adv_m, nxt_flush_clr_m;
	wire [3:0] nxt_act_hit_m, nxt_tag_w2_m;
	(* keep = "true", dont_touch = "true" *) reg [4:0] st_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg [4:0] st_m_b [0:3];
	(* keep = "true", dont_touch = "true" *) reg [4:0] st_dp_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg [4:0] st_dp_b_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg [4:0] st_s_m;
	(* keep = "true", dont_touch = "true" *) reg       is_tag_w0_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg       is_tag_w2_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg       is_idle_dp_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg       is_cmp_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg       is_data_w2_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg       cur_req_write_hi_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg       flush_mode_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg       flush_mode_b_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg [1:0] flush_sub_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg [1:0] flush_sub_b_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg       fv_fd_dirty_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg       flush_is_last_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg       mem_req_valid_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg       mem_req_valid_dp_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg       cmp_hit_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg       cmp_dirty_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg       cur_req_write_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg       cur_req_write_dp_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg [WAYS-1:0] cur_v_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg [WAYS-1:0] cur_d_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg [2:0]      cur_p_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg [1:0]      cmp_hit_way_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg [1:0]      cmp_victim_way_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg [SETS_LOG2-1:0] cur_set_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg [SETS_LOG2-1:0] flush_set_m [0:3];
	(* keep = "true", dont_touch = "true" *) reg [1:0]           flush_way_m [0:3];

	genvar gm_c;
	generate
	for (gm_c = 0; gm_c < 4; gm_c = gm_c + 1) begin : g_ctrl_m
		wire [WAYS-1:0] wm_m = cur_v_m[gm_c] & tag_eq_all;
		wire hit_w_m       = |wm_m;
		wire [1:0] hway_m  = wm_m[0] ? 2'd0 : wm_m[1] ? 2'd1 : wm_m[2] ? 2'd2 : 2'd3;
		wire [1:0] vway_m  =
			!cur_v_m[gm_c][0] ? 2'd0 : !cur_v_m[gm_c][1] ? 2'd1 : !cur_v_m[gm_c][2] ? 2'd2 : !cur_v_m[gm_c][3] ? 2'd3 :
			!cur_p_m[gm_c][0] ? (!cur_p_m[gm_c][1] ? 2'd0 : 2'd1) : (!cur_p_m[gm_c][2] ? 2'd2 : 2'd3);
		wire vdirty_m      =
			(&cur_v_m[gm_c]) && (!cur_p_m[gm_c][0] ? (!cur_p_m[gm_c][1] ? cur_d_m[gm_c][0] : cur_d_m[gm_c][1]) : (!cur_p_m[gm_c][2] ? cur_d_m[gm_c][2] : cur_d_m[gm_c][3]));
		wire fv_fd_w_m     = fv_set_mux[flush_way_m[gm_c]] && fd_set_mux[flush_way_m[gm_c]];

		wire [SETS_LOG2-1:0] nfs_c;
		wire [1:0]           nfw_c;
		wire                 fsc_c, fwc_c;
		am_add #(.W(SETS_LOG2)) u_fset_c (.a(flush_set_m[gm_c]), .b({{(SETS_LOG2-1){1'b0}}, 1'b1}), .ci(1'b0), .s(nfs_c), .co(fsc_c));
		am_add #(.W(2))         u_fway_c (.a(flush_way_m[gm_c]), .b(2'd1),                           .ci(1'b0), .s(nfw_c), .co(fwc_c));
		wire flush_is_last_w_m = (nfw_c == 2'd3) && (&flush_set_m[gm_c]);
		wire unused_fc_m = &{1'b0, fsc_c, fwc_c};

		assign nxt_tag_w0_m[gm_c]        = (st_m_b[gm_c] == S_IDLE) && req_valid;
		assign nxt_tag_w0_set_m[gm_c]    = (st_dp_b_m[gm_c] == S_IDLE) && req_valid;
		assign nxt_tag_w0_idle_m[gm_c]   = is_idle_dp_m[gm_c];
		assign nxt_tag_w0_idle2_m[gm_c]  = (st_dp_b_m[gm_c] == S_IDLE);
		assign nxt_tag_w0_dp_m[gm_c]     = (st_dp_m[gm_c] == S_IDLE);
		assign nxt_tag_w0_dp2_m[gm_c]    = is_idle_dp_m[gm_c];
		assign nxt_tag_w2_m[gm_c]        = (st_dp_b_m[gm_c] == S_TAG_W1);
		assign nxt_act_hit_m[gm_c]       = is_cmp_m[gm_c] && hit_w_m;
		assign nxt_act_hit_wr_m[gm_c]    = is_cmp_m[gm_c] && hit_w_m && cur_req_write_m[gm_c];
		assign nxt_act_hit_wr_dp_m[gm_c] = (st_dp_b_m[gm_c] == S_CMP) && hit_w_m && cur_req_write_dp_m[gm_c];
		assign nxt_act_hit_wr_hi_m[gm_c] = is_cmp_m[gm_c] && hit_w_m && cur_req_write_hi_m[gm_c];
		assign nxt_act_hit_wr_hi2_m[gm_c]= (st_dp_b_m[gm_c] == S_CMP) && hit_w_m && cur_req_write_hi_m[gm_c];
		assign nxt_act_rd_hit_m[gm_c]    = is_cmp_m[gm_c] && hit_w_m && !cur_req_write_m[gm_c];
		assign nxt_act_evict_m[gm_c]     = is_cmp_m[gm_c] && !hit_w_m && vdirty_m;
		assign nxt_dout_m[gm_c]          = (st_dp_b_m[gm_c] == S_DATA_W2);
		assign nxt_dout_b_m[gm_c]        = is_data_w2_m[gm_c];
		assign nxt_evout_m[gm_c]         = (st_m_b[gm_c] == S_EV_W2) || ((st_dp_b_m[gm_c] == S_FLUSH_BASE) && (flush_sub_b_m[gm_c] == 2'd3));
		assign nxt_evout_b_m[gm_c]       = (st_dp_b_m[gm_c] == S_EV_W2) || ((st_dp_b_m[gm_c] == S_FLUSH_BASE) && (flush_sub_b_m[gm_c] == 2'd3));
		assign nxt_refreq_m[gm_c]        = ((st_m_b[gm_c] == S_ACT) && !cmp_hit_m[gm_c] && !cmp_dirty_m[gm_c]) ||
		                                   ((st_m_b[gm_c] == S_EVICT) && mem_req_valid_m[gm_c] && mem_req_ready && !flush_mode_b_m[gm_c]);
		assign nxt_refill_m[gm_c]        = (st_m_b[gm_c] == S_REFILL_WAIT) && mem_rsp_valid_d1[gm_c];
		assign nxt_refill_dp_m[gm_c]     = (st_dp_b_m[gm_c] == S_REFILL_WAIT) && mem_rsp_valid_d1[4 + gm_c];
		assign nxt_flush_init_m[gm_c] = (st_dp_b_m[gm_c] == S_FLUSH_BASE) && (flush_sub_b_m[gm_c] == 2'd0);
		assign nxt_flush_rd_m[gm_c]   = (st_dp_b_m[gm_c] == S_FLUSH_BASE) && (flush_sub_b_m[gm_c] == 2'd1) && fv_fd_dirty_m[gm_c];
		assign nxt_flush_adv_m[gm_c]  = ((st_m_b[gm_c] == S_EVICT) && mem_req_valid_m[gm_c] && mem_req_ready && flush_mode_b_m[gm_c]) ||
		                                ((st_dp_b_m[gm_c] == S_FLUSH_BASE) && (flush_sub_b_m[gm_c] == 2'd1) && !fv_fd_dirty_m[gm_c]);
		assign nxt_flush_clr_m[gm_c]  = (st_m_b[gm_c] == S_EVICT) && mem_req_valid_m[gm_c] && mem_req_ready && flush_mode_b_m[gm_c];

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				st_m[gm_c]               <= S_IDLE;
				is_tag_w0_m[gm_c]        <= 1'b0;
				is_tag_w2_m[gm_c]        <= 1'b0;
				is_cmp_m[gm_c]           <= 1'b0;
				is_data_w2_m[gm_c]       <= 1'b0;
				mem_req_valid_m[gm_c]    <= 1'b0;
			end else begin
				is_tag_w0_m[gm_c] <= 1'b0;
				is_tag_w2_m[gm_c] <= 1'b0;
				case (st_m[gm_c])
				S_IDLE: begin
					if (flush) begin
						st_m[gm_c] <= S_FLUSH_BASE;
					end else if (req_valid) begin
						st_m[gm_c]        <= S_TAG_W0;
						is_tag_w0_m[gm_c] <= 1'b1;
					end
				end
				S_TAG_W0: st_m[gm_c] <= S_TAG_W1;
				S_TAG_W1: begin st_m[gm_c] <= S_TAG_W2; is_tag_w2_m[gm_c] <= 1'b1; end
				S_TAG_W2: begin
					st_m[gm_c]     <= S_CMP;
					is_cmp_m[gm_c] <= 1'b1;
				end
				S_CMP: begin
					st_m[gm_c]     <= S_ACT;
					is_cmp_m[gm_c] <= 1'b0;
				end
				S_ACT: begin
					if (cmp_hit_m[gm_c])
						st_m[gm_c] <= cur_req_write_m[gm_c] ? S_WR_WAIT : S_DATA_W1;
					else if (cmp_dirty_m[gm_c])
						st_m[gm_c] <= S_EV_W1;
					else
						st_m[gm_c] <= S_REFILL_REQ;
				end
				S_DATA_W1:      begin st_m[gm_c] <= S_DATA_W2; is_data_w2_m[gm_c] <= 1'b1; end
				S_DATA_W2:      begin st_m[gm_c] <= S_DATA_OUT; is_data_w2_m[gm_c] <= 1'b0; end
				S_DATA_OUT:     st_m[gm_c] <= S_IDLE;
				S_WR_WAIT:      st_m[gm_c] <= S_IDLE;
				S_EV_W1:        st_m[gm_c] <= S_EV_W2;
				S_EV_W2:        st_m[gm_c] <= S_EV_OUT;
				S_EV_OUT: begin
					mem_req_valid_m[gm_c] <= 1'b1;
					st_m[gm_c]            <= S_EVICT;
				end
				S_EVICT: begin
					if (mem_req_valid_m[gm_c] && mem_req_ready) begin
						mem_req_valid_m[gm_c] <= 1'b0;
						if (flush_mode_m[gm_c])
							st_m[gm_c] <= flush_is_last_m[gm_c] ? S_IDLE : S_FLUSH_BASE;
						else
							st_m[gm_c] <= S_REFILL_REQ;
					end
				end
				S_REFILL_REQ: begin
					mem_req_valid_m[gm_c] <= 1'b1;
					if (mem_req_valid_m[gm_c] && mem_req_ready) begin
						mem_req_valid_m[gm_c] <= 1'b0;
						st_m[gm_c]            <= S_REFILL_WAIT;
					end
				end
				S_REFILL_WAIT: begin
					if (mem_rsp_valid_d1[gm_c])
						st_m[gm_c] <= S_REFILL_LATCH;
				end
				S_REFILL_LATCH: st_m[gm_c] <= S_WR_WAIT;
				S_FLUSH_BASE: begin
					if ((flush_sub_m[gm_c] == 2'd1) && !fv_fd_dirty_m[gm_c] && flush_is_last_m[gm_c])
						st_m[gm_c] <= S_IDLE;
					else if (flush_sub_m[gm_c] == 2'd3)
						st_m[gm_c] <= S_EV_OUT;
				end
				default: st_m[gm_c] <= S_IDLE;
				endcase
			end
		end

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				st_m_b[gm_c]             <= S_IDLE;
				flush_mode_m[gm_c]       <= 1'b0;
				flush_mode_b_m[gm_c]     <= 1'b0;
				flush_sub_m[gm_c]        <= 2'd0;
				flush_sub_b_m[gm_c]      <= 2'd0;
				fv_fd_dirty_m[gm_c]      <= 1'b0;
				flush_is_last_m[gm_c]    <= 1'b0;
				cmp_hit_m[gm_c]          <= 1'b0;
				cmp_dirty_m[gm_c]        <= 1'b0;
				cur_req_write_m[gm_c]    <= 1'b0;
				cur_v_m[gm_c]            <= {WAYS{1'b0}};
				cur_d_m[gm_c]            <= {WAYS{1'b0}};
				cur_p_m[gm_c]            <= 3'd0;
				cmp_hit_way_m[gm_c]      <= 2'd0;
				cmp_victim_way_m[gm_c]   <= 2'd0;
				cur_set_m[gm_c]          <= {SETS_LOG2{1'b0}};
				flush_set_m[gm_c]        <= {SETS_LOG2{1'b0}};
				flush_way_m[gm_c]        <= 2'd0;
			end else begin
				if (is_tag_w0_m[gm_c]) begin
					cur_req_write_m[gm_c] <= req_write_d1_m[gm_c / 2];
					cur_set_m[gm_c]       <= req_set_d1_m[gm_c / 2];
				end
				if (is_tag_w2_m[gm_c]) begin
					cur_v_m[gm_c] <= v_set_mux;
					cur_d_m[gm_c] <= d_set_mux;
					cur_p_m[gm_c] <= p_set_mux;
				end
				if (is_cmp_m[gm_c]) begin
					cmp_hit_m[gm_c]        <= hit_w_m;
					cmp_dirty_m[gm_c]      <= vdirty_m;
					cmp_hit_way_m[gm_c]    <= hway_m;
					cmp_victim_way_m[gm_c] <= vway_m;
				end
				case (st_m_b[gm_c])
				S_IDLE: begin
					if (flush) begin
						st_m_b[gm_c]          <= S_FLUSH_BASE;
					end else if (req_valid) begin
						st_m_b[gm_c]          <= S_TAG_W0;
					end
				end
				S_TAG_W0: st_m_b[gm_c] <= S_TAG_W1;
				S_TAG_W1: st_m_b[gm_c] <= S_TAG_W2;
				S_TAG_W2: st_m_b[gm_c] <= S_CMP;
				S_CMP:    st_m_b[gm_c] <= S_ACT;
				S_ACT: begin
					if (cmp_hit_m[gm_c])
						st_m_b[gm_c] <= cur_req_write_m[gm_c] ? S_WR_WAIT : S_DATA_W1;
					else if (cmp_dirty_m[gm_c])
						st_m_b[gm_c] <= S_EV_W1;
					else
						st_m_b[gm_c] <= S_REFILL_REQ;
				end
				S_DATA_W1:  st_m_b[gm_c] <= S_DATA_W2;
				S_DATA_W2:  st_m_b[gm_c] <= S_DATA_OUT;
				S_DATA_OUT: st_m_b[gm_c] <= S_IDLE;
				S_WR_WAIT:  st_m_b[gm_c] <= S_IDLE;
				S_EV_W1:    st_m_b[gm_c] <= S_EV_W2;
				S_EV_W2:    st_m_b[gm_c] <= S_EV_OUT;
				S_EV_OUT:   st_m_b[gm_c] <= S_EVICT;
				S_EVICT: begin
					if (mem_req_valid_m[gm_c] && mem_req_ready) begin
						if (flush_mode_m[gm_c]) begin
							flush_way_m[gm_c]     <= nfw_c;
							flush_is_last_m[gm_c] <= flush_is_last_w_m;
							if (nfw_c == 2'd0)
								flush_set_m[gm_c] <= nfs_c;
							if (flush_is_last_m[gm_c]) begin
								flush_mode_m[gm_c]    <= 1'b0;
								flush_mode_b_m[gm_c]  <= 1'b0;
								flush_sub_m[gm_c]     <= 2'd0;
								flush_sub_b_m[gm_c]   <= 2'd0;
								flush_set_m[gm_c]     <= {SETS_LOG2{1'b0}};
								flush_way_m[gm_c]     <= 2'd0;
								flush_is_last_m[gm_c] <= 1'b0;
								st_m_b[gm_c]          <= S_IDLE;
							end else begin
								flush_sub_m[gm_c]   <= 2'd0;
								flush_sub_b_m[gm_c] <= 2'd0;
								st_m_b[gm_c]        <= S_FLUSH_BASE;
							end
						end else begin
							st_m_b[gm_c] <= S_REFILL_REQ;
						end
					end
				end
				S_REFILL_REQ: begin
					if (mem_req_valid_m[gm_c] && mem_req_ready)
						st_m_b[gm_c] <= S_REFILL_WAIT;
				end
				S_REFILL_WAIT: begin
					if (mem_rsp_valid_d1[gm_c])
						st_m_b[gm_c] <= S_REFILL_LATCH;
				end
				S_REFILL_LATCH: st_m_b[gm_c] <= S_WR_WAIT;
				S_FLUSH_BASE: begin
					if (flush_sub_m[gm_c] == 2'd0) begin
						flush_mode_m[gm_c]   <= 1'b1;
						flush_mode_b_m[gm_c] <= 1'b1;
						fv_fd_dirty_m[gm_c]  <= fv_fd_w_m;
						flush_sub_m[gm_c]    <= 2'd1;
						flush_sub_b_m[gm_c]  <= 2'd1;
					end else if (flush_sub_m[gm_c] == 2'd1) begin
						if (fv_fd_dirty_m[gm_c]) begin
							flush_sub_m[gm_c]   <= 2'd2;
							flush_sub_b_m[gm_c] <= 2'd2;
						end else begin
							flush_way_m[gm_c]     <= nfw_c;
							flush_is_last_m[gm_c] <= flush_is_last_w_m;
							if (nfw_c == 2'd0)
								flush_set_m[gm_c] <= nfs_c;
							if (flush_is_last_m[gm_c]) begin
								flush_mode_m[gm_c]    <= 1'b0;
								flush_mode_b_m[gm_c]  <= 1'b0;
								flush_sub_m[gm_c]     <= 2'd0;
								flush_sub_b_m[gm_c]   <= 2'd0;
								flush_set_m[gm_c]     <= {SETS_LOG2{1'b0}};
								flush_way_m[gm_c]     <= 2'd0;
								flush_is_last_m[gm_c] <= 1'b0;
								st_m_b[gm_c]          <= S_IDLE;
							end else begin
								flush_sub_m[gm_c]   <= 2'd0;
								flush_sub_b_m[gm_c] <= 2'd0;
							end
						end
					end else if (flush_sub_m[gm_c] == 2'd2) begin
						flush_sub_m[gm_c]   <= 2'd3;
						flush_sub_b_m[gm_c] <= 2'd3;
					end else begin
						st_m_b[gm_c] <= S_EV_OUT;
					end
				end
				default: st_m_b[gm_c] <= S_IDLE;
				endcase
			end
		end

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				st_dp_m[gm_c]            <= S_IDLE;
				st_dp_b_m[gm_c]          <= S_IDLE;
				is_idle_dp_m[gm_c]       <= 1'b1;
				mem_req_valid_dp_m[gm_c] <= 1'b0;
				cur_req_write_dp_m[gm_c] <= 1'b0;
				cur_req_write_hi_m[gm_c] <= 1'b0;
			end else begin
				case (st_dp_m[gm_c])
				S_IDLE: begin
					if (flush) begin
						st_dp_m[gm_c]      <= S_FLUSH_BASE;
						st_dp_b_m[gm_c]    <= S_FLUSH_BASE;
						is_idle_dp_m[gm_c] <= 1'b0;
					end else if (req_valid) begin
						st_dp_m[gm_c]      <= S_TAG_W0;
						st_dp_b_m[gm_c]    <= S_TAG_W0;
						is_idle_dp_m[gm_c] <= 1'b0;
					end
				end
				S_TAG_W0: begin
					cur_req_write_dp_m[gm_c] <= req_write_d1_m[gm_c / 2];
					cur_req_write_hi_m[gm_c] <= req_write_d1_m[gm_c / 2];
					st_dp_m[gm_c]            <= S_TAG_W1;
					st_dp_b_m[gm_c]          <= S_TAG_W1;
				end
				S_TAG_W1: begin st_dp_m[gm_c] <= S_TAG_W2; st_dp_b_m[gm_c] <= S_TAG_W2; end
				S_TAG_W2: begin st_dp_m[gm_c] <= S_CMP; st_dp_b_m[gm_c] <= S_CMP; end
				S_CMP:    begin st_dp_m[gm_c] <= S_ACT; st_dp_b_m[gm_c] <= S_ACT; end
				S_ACT: begin
					if (cmp_hit_m[gm_c]) begin
						st_dp_m[gm_c]   <= cur_req_write_dp_m[gm_c] ? S_WR_WAIT : S_DATA_W1;
						st_dp_b_m[gm_c] <= cur_req_write_dp_m[gm_c] ? S_WR_WAIT : S_DATA_W1;
					end else if (cmp_dirty_m[gm_c]) begin
						st_dp_m[gm_c]   <= S_EV_W1;
						st_dp_b_m[gm_c] <= S_EV_W1;
					end else begin
						st_dp_m[gm_c]   <= S_REFILL_REQ;
						st_dp_b_m[gm_c] <= S_REFILL_REQ;
					end
				end
				S_DATA_W1:  begin st_dp_m[gm_c] <= S_DATA_W2; st_dp_b_m[gm_c] <= S_DATA_W2; end
				S_DATA_W2:  begin st_dp_m[gm_c] <= S_DATA_OUT; st_dp_b_m[gm_c] <= S_DATA_OUT; end
				S_DATA_OUT: begin st_dp_m[gm_c] <= S_IDLE; st_dp_b_m[gm_c] <= S_IDLE; is_idle_dp_m[gm_c] <= 1'b1; end
				S_WR_WAIT:  begin st_dp_m[gm_c] <= S_IDLE; st_dp_b_m[gm_c] <= S_IDLE; is_idle_dp_m[gm_c] <= 1'b1; end
				S_EV_W1:    begin st_dp_m[gm_c] <= S_EV_W2; st_dp_b_m[gm_c] <= S_EV_W2; end
				S_EV_W2:    begin st_dp_m[gm_c] <= S_EV_OUT; st_dp_b_m[gm_c] <= S_EV_OUT; end
				S_EV_OUT:   begin mem_req_valid_dp_m[gm_c] <= 1'b1; st_dp_m[gm_c] <= S_EVICT; st_dp_b_m[gm_c] <= S_EVICT; end
				S_EVICT: begin
					if (mem_req_valid_dp_m[gm_c] && mem_req_ready) begin
						mem_req_valid_dp_m[gm_c] <= 1'b0;
						if (flush_mode_m[gm_c]) begin
							if (flush_is_last_m[gm_c]) begin
								st_dp_m[gm_c]      <= S_IDLE;
								st_dp_b_m[gm_c]    <= S_IDLE;
								is_idle_dp_m[gm_c] <= 1'b1;
							end else begin
								st_dp_m[gm_c]   <= S_FLUSH_BASE;
								st_dp_b_m[gm_c] <= S_FLUSH_BASE;
							end
						end else begin
							st_dp_m[gm_c]   <= S_REFILL_REQ;
							st_dp_b_m[gm_c] <= S_REFILL_REQ;
						end
					end
				end
				S_REFILL_REQ: begin
					mem_req_valid_dp_m[gm_c] <= 1'b1;
					if (mem_req_valid_dp_m[gm_c] && mem_req_ready) begin
						mem_req_valid_dp_m[gm_c] <= 1'b0;
						st_dp_m[gm_c]            <= S_REFILL_WAIT;
						st_dp_b_m[gm_c]          <= S_REFILL_WAIT;
					end
				end
				S_REFILL_WAIT: begin
					if (mem_rsp_valid_d1[4 + gm_c]) begin
						st_dp_m[gm_c]   <= S_REFILL_LATCH;
						st_dp_b_m[gm_c] <= S_REFILL_LATCH;
					end
				end
				S_REFILL_LATCH: begin st_dp_m[gm_c] <= S_WR_WAIT; st_dp_b_m[gm_c] <= S_WR_WAIT; end
				S_FLUSH_BASE: begin
					if (flush_sub_b_m[gm_c] == 2'd1) begin
						if (!fv_fd_dirty_m[gm_c] && flush_is_last_m[gm_c]) begin
							st_dp_m[gm_c]      <= S_IDLE;
							st_dp_b_m[gm_c]    <= S_IDLE;
							is_idle_dp_m[gm_c] <= 1'b1;
						end
					end else if (flush_sub_b_m[gm_c] == 2'd3) begin
						st_dp_m[gm_c]   <= S_EV_OUT;
						st_dp_b_m[gm_c] <= S_EV_OUT;
					end
				end
				default: begin st_dp_m[gm_c] <= S_IDLE; st_dp_b_m[gm_c] <= S_IDLE; is_idle_dp_m[gm_c] <= 1'b1; end
				endcase
			end
		end
	end
	endgenerate

	/* Partitioned datapath slices (16 slices x 32 bits, 4 byte-enables per slice: ff_fo <= 8, gate_fo <= 15) */
	genvar gs_d;
	generate
	for (gs_d = 0; gs_d < 16; gs_d = gs_d + 1) begin : g_dp_slice
		localparam integer MC = gs_d / 4;
		integer dg;
		(* keep = "true", dont_touch = "true" *) reg [3:0] dp_cap_g, dp_dout_g, dp_evout_g;
		(* keep = "true", dont_touch = "true" *) reg [3:0] dp_act_wr_lo_g, dp_act_wr_hi_g, dp_refill_g, dp_wr_g;
		(* keep = "true", dont_touch = "true" *) reg       dp_be_g, dp_we_act_g, dp_we_ref_g;
		(* keep = "true", dont_touch = "true" *) reg [31:0] mem_rsp_rdata_d2;

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				dp_cap_g       <= 4'd0;
				dp_dout_g      <= 4'd0;
				dp_evout_g     <= 4'd0;
				dp_act_wr_lo_g <= 4'd0;
				dp_act_wr_hi_g <= 4'd0;
				dp_we_act_g    <= 1'b0;
				dp_refill_g    <= 4'd0;
				dp_we_ref_g    <= 1'b0;
				dp_wr_g        <= 4'd0;
				dp_be_g        <= 1'b0;
				sram_we_r[4*gs_d +: 4] <= 4'd0;
			end else begin
				dp_cap_g       <= {4{((gs_d % 2) == 0) ? nxt_tag_w0_dp_m[MC] : nxt_tag_w0_dp2_m[MC]}};
				dp_be_g        <= nxt_tag_w0_dp2_m[MC];
				dp_dout_g      <= {4{((gs_d % 2) == 0) ? nxt_dout_m[MC] : nxt_dout_b_m[MC]}};
				dp_evout_g     <= {4{((gs_d % 2) == 0) ? nxt_evout_m[MC] : nxt_evout_b_m[MC]}};
				dp_act_wr_lo_g <= {4{((gs_d % 2) == 0) ? nxt_act_hit_wr_m[MC] : nxt_act_hit_wr_dp_m[MC]}};
				dp_act_wr_hi_g <= {4{((gs_d % 2) == 0) ? nxt_act_hit_wr_hi_m[MC] : nxt_act_hit_wr_hi2_m[MC]}};
				dp_we_act_g    <= nxt_act_hit_wr_m[MC];
				dp_refill_g    <= {4{((gs_d % 2) == 0) ? nxt_refill_dp_m[MC] : nxt_refill_m[MC]}};
				dp_we_ref_g    <= nxt_refill_dp_m[MC];
				if (((gs_d % 4) == 0) ? nxt_tag_w0_m[MC] : ((gs_d % 4) == 1) ? nxt_tag_w0_set_m[MC] : ((gs_d % 4) == 2) ? nxt_tag_w0_idle_m[MC] : nxt_tag_w0_idle2_m[MC])
					dp_wr_g <= {4{req_write_d1_dp[MC]}};
				sram_we_r[4*gs_d +: 4] <= 4'd0;
				for (dg = 0; dg < 4; dg = dg + 1) begin
					if (dp_we_act_g)
						sram_we_r[4*gs_d + dg] <= cur_req_be[4*gs_d + dg];
					if (dp_we_ref_g)
						sram_we_r[4*gs_d + dg] <= 1'b1;
				end
			end
		end

		always @(posedge clk) begin
			mem_rsp_rdata_d2 <= mem_rsp_rdata_d1[32*gs_d +: 32];
			if (dp_be_g)
				cur_req_be[4*gs_d +: 4] <= req_be_d1[4*gs_d +: 4];
			for (dg = 0; dg < 4; dg = dg + 1) begin
				if (dp_cap_g[dg])
					cur_req_wdata[8*(4*gs_d + dg) +: 8] <= req_wdata_d1[8*(4*gs_d + dg) +: 8];
				if (dp_dout_g[dg])
					rsp_rdata[8*(4*gs_d + dg) +: 8] <= sram_rd_q2[8*(4*gs_d + dg) +: 8];
				if (dp_refill_g[dg] && !dp_wr_g[dg])
					rsp_rdata[8*(4*gs_d + dg) +: 8] <= mem_rsp_rdata_d2[8*dg +: 8];
				if (dp_evout_g[dg])
					mem_req_wdata[8*(4*gs_d + dg) +: 8] <= sram_rd_q2[8*(4*gs_d + dg) +: 8];
				if (dp_act_wr_lo_g[dg])
					sram_wdata_r[8*(4*gs_d + dg) +: 4] <= cur_req_wdata[8*(4*gs_d + dg) +: 4];
				else if (dp_refill_g[dg])
					sram_wdata_r[8*(4*gs_d + dg) +: 4] <= (dp_wr_g[dg] && cur_req_be[4*gs_d + dg]) ?
						cur_req_wdata[8*(4*gs_d + dg) +: 4] : mem_rsp_rdata_d2[8*dg +: 4];
				if (dp_act_wr_hi_g[dg])
					sram_wdata_r[8*(4*gs_d + dg) + 4 +: 4] <= cur_req_wdata[8*(4*gs_d + dg) + 4 +: 4];
				else if (dp_refill_g[dg])
					sram_wdata_r[8*(4*gs_d + dg) + 4 +: 4] <= (dp_wr_g[dg] && cur_req_be[4*gs_d + dg]) ?
						cur_req_wdata[8*(4*gs_d + dg) + 4 +: 4] : mem_rsp_rdata_d2[8*dg + 4 +: 4];
			end
		end
	end
	endgenerate

	/* Independent per-2-set slices (16 slices, <= 8 FFs per leaf pulse, <= 12 cmos3) */
	genvar gh_s;
	generate
	for (gh_s = 0; gh_s < NUM_SETS / 2; gh_s = gh_s + 1) begin : g_set_slice
		localparam integer MS = gh_s / 4;
		integer si;
		(* keep = "true", dont_touch = "true" *) reg sg_cap_r, sg_act_wr_r, sg_flush_init_r, sg_flush_adv_r, sg_flush_clr_r;
		(* keep = "true", dont_touch = "true" *) reg sg_act_hit_p_r, sg_act_hit_d_r, sg_act_hit_f_r;
		(* keep = "true", dont_touch = "true" *) reg sg_refill_v_r, sg_refill_d_r, sg_refill_p_r, sg_refill_f_r;

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				sg_cap_r        <= 1'b0;
				sg_act_hit_p_r  <= 1'b0;
				sg_act_hit_d_r  <= 1'b0;
				sg_act_hit_f_r  <= 1'b0;
				sg_act_wr_r     <= 1'b0;
				sg_refill_v_r   <= 1'b0;
				sg_refill_d_r   <= 1'b0;
				sg_refill_p_r   <= 1'b0;
				sg_refill_f_r   <= 1'b0;
				sg_flush_init_r <= 1'b0;
				sg_flush_adv_r  <= 1'b0;
				sg_flush_clr_r  <= 1'b0;
				cur_set_oh_r[2*gh_s +: 2]       <= 2'd0;
				cur_set_oh_mux_r[2*gh_s +: 2]   <= 2'd0;
				flush_set_oh_r[2*gh_s +: 2]     <= (gh_s == 0) ? 2'b01 : 2'b00;
				flush_set_oh_mux_r[2*gh_s +: 2] <= (gh_s == 0) ? 2'b01 : 2'b00;
				for (si = 0; si < 2; si = si + 1) begin
					valid[2*gh_s + si] <= {WAYS{1'b0}};
					dirty[2*gh_s + si] <= {WAYS{1'b0}};
					plru[2*gh_s + si]  <= 3'd0;
`ifdef CFG_ROP_FAST_CLEAR
					fast_cleared[2*gh_s + si] <= {WAYS{1'b0}};
`endif
				end
			end else begin
				sg_cap_r        <= nxt_tag_w0_set_m[MS];
				sg_act_hit_p_r  <= nxt_act_hit_m[MS];
				sg_act_hit_d_r  <= nxt_act_hit_m[MS];
				sg_act_hit_f_r  <= nxt_act_hit_m[MS];
				sg_act_wr_r     <= nxt_act_hit_wr_dp_m[MS];
				sg_refill_v_r   <= (st_dp_b_m[MS] == S_REFILL_LATCH);
				sg_refill_d_r   <= (st_dp_b_m[MS] == S_REFILL_LATCH);
				sg_refill_p_r   <= (st_dp_m[MS] == S_REFILL_LATCH);
				sg_refill_f_r   <= (st_m[MS] == S_REFILL_LATCH);
				sg_flush_init_r <= nxt_flush_init_m[MS];
				sg_flush_adv_r  <= nxt_flush_adv_m[MS];
				sg_flush_clr_r  <= nxt_flush_clr_m[MS];

				if (sg_cap_r) begin
					for (si = 0; si < 2; si = si + 1) begin
						cur_set_oh_r[2*gh_s + si]     <= (req_set_d1_s[gh_s / 4] == (2*gh_s + si));
						cur_set_oh_mux_r[2*gh_s + si] <= (req_set_d1_s[gh_s / 4] == (2*gh_s + si));
					end
				end

				if (sg_flush_init_r) begin
					flush_set_oh_r[2*gh_s +: 2]     <= (gh_s == 0) ? 2'b01 : 2'b00;
					flush_set_oh_mux_r[2*gh_s +: 2] <= (gh_s == 0) ? 2'b01 : 2'b00;
				end else if (sg_flush_adv_r && (flush_way_m[MS] == 2'd3)) begin
					for (si = 0; si < 2; si = si + 1) begin
						flush_set_oh_r[2*gh_s + si]     <= (g_ctrl_m[MS].nfs_c == (2*gh_s + si));
						flush_set_oh_mux_r[2*gh_s + si] <= (g_ctrl_m[MS].nfs_c == (2*gh_s + si));
					end
				end

				for (si = 0; si < 2; si = si + 1) begin
					if (sg_act_hit_p_r && cur_set_oh_r[2*gh_s + si])
						plru[2*gh_s + si] <= update_plru(cur_p_m[MS], cmp_hit_way_m[MS]);
					if (sg_refill_p_r && cur_set_oh_r[2*gh_s + si])
						plru[2*gh_s + si] <= update_plru(cur_p_m[MS], cmp_victim_way_m[MS]);

					if (sg_refill_v_r && cur_set_oh_r[2*gh_s + si])
						valid[2*gh_s + si][cmp_victim_way_m[MS]] <= 1'b1;

					if (sg_act_hit_d_r && sg_act_wr_r && cur_set_oh_r[2*gh_s + si])
						dirty[2*gh_s + si][cmp_hit_way_m[MS]] <= 1'b1;
					if (sg_refill_d_r && cur_set_oh_r[2*gh_s + si])
						dirty[2*gh_s + si][cmp_victim_way_m[MS]] <= cur_req_write_m[MS];
					if (sg_flush_clr_r && flush_set_oh_r[2*gh_s + si])
						dirty[2*gh_s + si][flush_way_m[MS]] <= 1'b0;

`ifdef CFG_ROP_FAST_CLEAR
					if (sg_act_hit_f_r && sg_act_wr_r && cur_set_oh_r[2*gh_s + si])
						fast_cleared[2*gh_s + si][cmp_hit_way_m[MS]] <= 1'b0;
					if (sg_refill_f_r && cur_set_oh_r[2*gh_s + si])
						fast_cleared[2*gh_s + si][cmp_victim_way_m[MS]] <= 1'b0;
`endif
				end
			end
		end
	end
	endgenerate

	/* Independent per-byte-group Data SRAM address slices (8 slices, fo <= 7 bits per pulse FF) */
	genvar gk;
	generate
	for (gk = 0; gk < NB_GRP; gk = gk + 1) begin : g_sa_slice
		localparam integer MK = gk % 4;
		(* keep = "true", dont_touch = "true" *) reg sa_act_wr_r, sa_act_rd_r, sa_act_ev_r, sa_refill_r, sa_flush_rd_r;

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				sa_act_wr_r   <= 1'b0;
				sa_act_rd_r   <= 1'b0;
				sa_act_ev_r   <= 1'b0;
				sa_refill_r   <= 1'b0;
				sa_flush_rd_r <= 1'b0;
				sram_waddr_rep[gk] <= {(SETS_LOG2+2){1'b0}};
				sram_raddr_rep[gk] <= {(SETS_LOG2+2){1'b0}};
			end else begin
				sa_act_wr_r   <= nxt_act_hit_wr_m[MK];
				sa_act_rd_r   <= nxt_act_rd_hit_m[MK];
				sa_act_ev_r   <= nxt_act_evict_m[MK];
				sa_refill_r   <= nxt_refill_m[MK];
				sa_flush_rd_r <= nxt_flush_rd_m[MK];

				if (sa_act_wr_r)
					sram_waddr_rep[gk] <= {cur_set_m[MK], cmp_hit_way_m[MK]};
				else if (sa_refill_r)
					sram_waddr_rep[gk] <= {cur_set_m[MK], cmp_victim_way_m[MK]};

				if (sa_act_rd_r)
					sram_raddr_rep[gk] <= {cur_set_m[MK], cmp_hit_way_m[MK]};
				else if (sa_act_ev_r)
					sram_raddr_rep[gk] <= {cur_set_m[MK], cmp_victim_way_m[MK]};
				else if (sa_flush_rd_r)
					sram_raddr_rep[gk] <= {flush_set_m[MK], flush_way_m[MK]};
			end
		end
	end
	endgenerate

	/* Independent per-tag-bank Tag SRAM address/WE slices (12 slices, <= 5 bits per pulse FF) */
	genvar gt;
	generate
	for (gt = 0; gt < WAYS * 3; gt = gt + 1) begin : g_tag_slice
		localparam integer TW_WAY = gt / 3;
		localparam integer MT     = gt % 4;
		(* keep = "true", dont_touch = "true" *) reg tw_cap_r, tw_refill_r, tw_flush_rd_r;

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				tw_cap_r          <= 1'b0;
				tw_refill_r       <= 1'b0;
				tw_flush_rd_r     <= 1'b0;
				tag_we_r[gt]      <= 1'b0;
				tag_raddr_rep[gt] <= {SETS_LOG2{1'b0}};
				tag_waddr_rep[gt] <= {SETS_LOG2{1'b0}};
			end else begin
				tw_cap_r      <= nxt_tag_w0_m[MT];
				tw_refill_r   <= nxt_refill_m[MT];
				tw_flush_rd_r <= nxt_flush_rd_m[MT];
				tag_we_r[gt]  <= 1'b0;

				if (tw_cap_r)
					tag_raddr_rep[gt] <= req_set_d1_t;
				else if (tw_flush_rd_r)
					tag_raddr_rep[gt] <= flush_set_m[MT];

				if (tw_refill_r) begin
					tag_waddr_rep[gt] <= cur_set_m[MT];
					tag_we_r[gt]      <= (cmp_victim_way_m[MT] == TW_WAY[1:0]);
				end
			end
		end
	end
	endgenerate

	/* Independent 7-8 bit meta slices (4 slices: cur_req_addr, cmp_victim_tag, tag_wdata_r, mem_req_line) */
	genvar gm;
	generate
	for (gm = 0; gm < 4; gm = gm + 1) begin : g_meta_slice
		localparam integer MM = gm;
		(* keep = "true", dont_touch = "true" *) reg m_cap_r, m_ev_r, m_refreq_r, m_evout_r, m_refill_r;

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				m_cap_r    <= 1'b0;
				m_ev_r     <= 1'b0;
				m_refreq_r <= 1'b0;
				m_evout_r  <= 1'b0;
				m_refill_r <= 1'b0;
			end else begin
				m_cap_r    <= nxt_tag_w0_m[MM];
				m_ev_r     <= nxt_act_evict_m[MM];
				m_refreq_r <= nxt_refreq_m[MM];
				m_evout_r  <= nxt_evout_b_m[MM];
				m_refill_r <= nxt_refill_m[MM];
			end
		end

		always @(posedge clk) begin
			if (m_cap_r)
				cur_req_addr[8*gm +: 8] <= req_addr_d1[8*gm +: 8];
		end
		if (gm < 3) begin : g_meta_tag3
			always @(posedge clk) begin
				if (m_ev_r)
					cmp_victim_tag[7*gm +: 7] <= tag_rd_q2[cmp_victim_way_m[MM]][7*gm +: 7];
				if (m_refill_r)
					tag_wdata_r[7*gm +: 7] <= cur_tag[7*gm +: 7];
			end
		end
		if (gm == 0) begin : g_mrl0
			always @(posedge clk) begin
				if (m_refreq_r) begin
					mem_req_line[6:0] <= cur_req_addr[LINE_SHIFT +: 7];
				end else if (m_evout_r) begin
					mem_req_line[4:0] <= flush_mode_b_m[MM] ? flush_set_m[MM] : cur_set_m[MM];
					mem_req_line[6:5] <= flush_mode_b_m[MM] ? tag_rd_q2[flush_way_m[MM]][1:0] : cmp_victim_tag[1:0];
				end
			end
		end else if (gm == 1) begin : g_mrl1
			always @(posedge clk) begin
				if (m_refreq_r)
					mem_req_line[13:7] <= cur_req_addr[LINE_SHIFT+7 +: 7];
				else if (m_evout_r)
					mem_req_line[13:7] <= flush_mode_b_m[MM] ? tag_rd_q2[flush_way_m[MM]][8:2] : cmp_victim_tag[8:2];
			end
		end else if (gm == 2) begin : g_mrl2
			always @(posedge clk) begin
				if (m_refreq_r)
					mem_req_line[20:14] <= cur_req_addr[LINE_SHIFT+14 +: 7];
				else if (m_evout_r)
					mem_req_line[20:14] <= flush_mode_b_m[MM] ? tag_rd_q2[flush_way_m[MM]][15:9] : cmp_victim_tag[15:9];
			end
		end else begin : g_mrl3
			always @(posedge clk) begin
				if (m_refreq_r)
					mem_req_line[LA_W-1:21] <= cur_req_addr[31:LINE_SHIFT+21];
				else if (m_evout_r)
					mem_req_line[LA_W-1:21] <= flush_mode_b_m[MM] ? tag_rd_q2[flush_way_m[MM]][TAG_W-1:16] : cmp_victim_tag[TAG_W-1:16];
			end
		end
	end
	endgenerate

	/* Scalar handshake & response control driven by dedicated scalar state copy st_s_m */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			is_idle_r     <= 1'b1;
			rsp_valid     <= 1'b0;
			mem_req_valid <= 1'b0;
			mem_req_write <= 1'b0;
			st_s_m        <= S_IDLE;
		end else begin
			rsp_valid <= 1'b0;
			case (st_s_m)
			S_IDLE: begin
				if (flush) begin
					is_idle_r <= 1'b0;
					st_s_m    <= S_FLUSH_BASE;
				end else if (req_valid) begin
					is_idle_r <= 1'b0;
					st_s_m    <= S_TAG_W0;
				end
			end
			S_TAG_W0: st_s_m <= S_TAG_W1;
			S_TAG_W1: st_s_m <= S_TAG_W2;
			S_TAG_W2: st_s_m <= S_CMP;
			S_CMP:    st_s_m <= S_ACT;
			S_ACT: begin
				if (cmp_hit_m[0] && cur_req_write_m[0]) begin
					rsp_valid <= 1'b1;
					st_s_m    <= S_WR_WAIT;
				end else if (cmp_hit_m[0]) begin
					st_s_m    <= S_DATA_W1;
				end else if (cmp_dirty_m[0]) begin
					st_s_m    <= S_EV_W1;
				end else begin
					st_s_m    <= S_REFILL_REQ;
				end
			end
			S_DATA_W1: st_s_m <= S_DATA_W2;
			S_DATA_W2: st_s_m <= S_DATA_OUT;
			S_DATA_OUT: begin
				rsp_valid <= 1'b1;
				is_idle_r <= 1'b1;
				st_s_m    <= S_IDLE;
			end
			S_WR_WAIT: begin
				is_idle_r <= 1'b1;
				st_s_m    <= S_IDLE;
			end
			S_EV_W1: st_s_m <= S_EV_W2;
			S_EV_W2: st_s_m <= S_EV_OUT;
			S_EV_OUT: begin
				mem_req_valid <= 1'b1;
				mem_req_write <= 1'b1;
				st_s_m        <= S_EVICT;
			end
			S_EVICT: begin
				if (mem_req_valid && mem_req_ready) begin
					mem_req_valid <= 1'b0;
					if (flush_mode_m[0] && flush_is_last_m[0]) begin
						is_idle_r <= 1'b1;
						st_s_m    <= S_IDLE;
					end else if (flush_mode_m[0]) begin
						st_s_m    <= S_FLUSH_BASE;
					end else begin
						st_s_m    <= S_REFILL_REQ;
					end
				end
			end
			S_REFILL_REQ: begin
				mem_req_valid <= 1'b1;
				mem_req_write <= 1'b0;
				if (mem_req_valid && mem_req_ready) begin
					mem_req_valid <= 1'b0;
					st_s_m        <= S_REFILL_WAIT;
				end
			end
			S_REFILL_WAIT: begin
				if (mem_rsp_valid_d1[0] && (st_m[0] == S_REFILL_WAIT)) begin
					st_s_m <= S_REFILL_LATCH;
				end
			end
			S_REFILL_LATCH: begin
				rsp_valid <= 1'b1;
				st_s_m    <= S_WR_WAIT;
			end
			S_FLUSH_BASE: begin
				if (flush_sub_m[0] == 2'd1) begin
					if (fv_fd_dirty_m[0]) begin
						/* waits for sub 2 -> 3 -> EV_OUT */
					end else if (flush_is_last_m[0]) begin
						is_idle_r <= 1'b1;
						st_s_m    <= S_IDLE;
					end
				end else if (flush_sub_m[0] == 2'd3) begin
					st_s_m <= S_EV_OUT;
				end
			end
			default: begin
				is_idle_r <= 1'b1;
				st_s_m    <= S_IDLE;
			end
			endcase
		end
	end

`ifdef CFG_ROP_FAST_CLEAR
	wire tile_is_fast_cleared = cmp_hit_m[0] && fast_cleared[cur_set_m[0]][cmp_hit_way_m[0]];
	wire unused_ok = &{1'b0, byte_off, cur_req_addr[LINE_SHIFT-1:0], tile_is_fast_cleared};
`else
	wire unused_ok = &{1'b0, byte_off, cur_req_addr[LINE_SHIFT-1:0]};
`endif
`else
	/* Address decomposition */
	wire [LINE_SHIFT-1:0] byte_off = req_addr[LINE_SHIFT-1:0];
	wire [SETS_LOG2-1:0] set_idx  = req_addr[LINE_SHIFT+SETS_LOG2-1 : LINE_SHIFT];
	wire [TAG_W-1:0]     addr_tag = req_addr[31 : LINE_SHIFT+SETS_LOG2];

	/* Tag, Valid, Dirty, and Tree-PLRU storage */
	reg [WAYS-1:0]  valid [0:NUM_SETS-1];
	reg [WAYS-1:0]  dirty [0:NUM_SETS-1];
	reg [TAG_W-1:0] tag   [0:NUM_SETS-1][0:WAYS-1];
	reg [2:0]       plru  [0:NUM_SETS-1];
`ifdef CFG_ROP_FAST_CLEAR
	/* Hardware Fast Clear metadata tracking RAM: tracks cleared status per line/tile */
	(* ram_style = "distributed" *)
	reg [WAYS-1:0] fast_cleared [0:NUM_SETS-1];
`endif

	/* Block RAM Data Storage (8 KiB total = 128 lines * 64 bytes) */
	(* ram_style = "block" *)
	reg [LINE_BYTES*8-1:0] data_mem [0:TOTAL_LINES-1];

	/* Hit Detection */
	wire [WAYS-1:0] way_match;
	genvar gw;
	generate
	for (gw = 0; gw < WAYS; gw = gw + 1) begin : g_match
		assign way_match[gw] = valid[set_idx][gw] && (tag[set_idx][gw] == addr_tag);
	end
	endgenerate

	wire hit = |way_match;
	reg [1:0] hit_way;
	always @(*) begin
		if (way_match[0])      hit_way = 2'd0;
		else if (way_match[1]) hit_way = 2'd1;
		else if (way_match[2]) hit_way = 2'd2;
		else                   hit_way = 2'd3;
	end

	/* Tree-PLRU victim selection */
	function [1:0] get_victim;
		input [WAYS-1:0] v_val;
		input [2:0] p;
		begin
			if (!v_val[0])      get_victim = 2'd0;
			else if (!v_val[1]) get_victim = 2'd1;
			else if (!v_val[2]) get_victim = 2'd2;
			else if (!v_val[3]) get_victim = 2'd3;
			else if (!p[0]) begin
				get_victim = (!p[1]) ? 2'd0 : 2'd1;
			end else begin
				get_victim = (!p[2]) ? 2'd2 : 2'd3;
			end
		end
	endfunction

	/* Tree-PLRU state update */
	function [2:0] update_plru;
		input [2:0] p;
		input [1:0] acc_way;
		begin
			case (acc_way)
			2'd0: update_plru = {p[2], 1'b1, 1'b1};
			2'd1: update_plru = {p[2], 1'b0, 1'b1};
			2'd2: update_plru = {1'b1, p[1], 1'b0};
			2'd3: update_plru = {1'b0, p[1], 1'b0};
			default: update_plru = p;
			endcase
		end
	endfunction

	/* FSM States */
	localparam [2:0]
		S_IDLE        = 3'd0,
		S_EVICT       = 3'd1,
		S_REFILL_REQ  = 3'd2,
		S_REFILL_WAIT = 3'd3,
		S_FLUSH_CHECK = 3'd4,
		S_FLUSH_WRITE = 3'd5;

	reg [2:0] st;

	/* Registered Request Buffers for Miss/Refill */
	reg        cur_req_write;
	reg [31:0] cur_req_addr;
	reg [LINE_BYTES-1:0] cur_req_be;
	reg [LINE_BYTES*8-1:0] cur_req_wdata;
	reg [1:0]  cur_victim_way;

	wire [SETS_LOG2-1:0] cur_set = cur_req_addr[LINE_SHIFT+SETS_LOG2-1 : LINE_SHIFT];
	wire [TAG_W-1:0]     cur_tag = cur_req_addr[31 : LINE_SHIFT+SETS_LOG2];

	/* Flush scan state */
	reg [SETS_LOG2-1:0] flush_set;
	reg [1:0]           flush_way;
	wire [SETS_LOG2-1:0] next_flush_set;
	wire [1:0]           next_flush_way;
	wire flush_set_co, flush_way_co;

	am_add #(.W(SETS_LOG2)) u_fset (.a(flush_set), .b({{(SETS_LOG2-1){1'b0}}, 1'b1}), .ci(1'b0),
		.s(next_flush_set), .co(flush_set_co));
	am_add #(.W(2)) u_fway (.a(flush_way), .b(2'd1), .ci(1'b0),
		.s(next_flush_way), .co(flush_way_co));

	/* Handshake */
	assign req_ready = (st == S_IDLE) && (!flush) && (hit || !req_valid);
	assign busy = (st != S_IDLE) || flush;

	/* Helper for byte-masked write */
	/* verilator lint_off BLKSEQ */
	function [LINE_BYTES*8-1:0] apply_be;
		input [LINE_BYTES*8-1:0] orig_line;
		input [LINE_BYTES*8-1:0] new_data;
		input [LINE_BYTES-1:0]   be;
		integer b;
		reg [LINE_BYTES*8-1:0] res;
		begin
			res = orig_line;
			for (b = 0; b < LINE_BYTES; b = b + 1) begin
				if (be[b])
					res[8*b +: 8] = new_data[8*b +: 8];
			end
			apply_be = res;
		end
	endfunction
	/* verilator lint_on BLKSEQ */

	integer i;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st <= S_IDLE;
			rsp_valid <= 1'b0;
			rsp_rdata <= {(LINE_BYTES*8){1'b0}};
			mem_req_valid <= 1'b0;
			mem_req_write <= 1'b0;
			mem_req_line <= {LA_W{1'b0}};
			mem_req_wdata <= {(LINE_BYTES*8){1'b0}};
			flush_set <= {SETS_LOG2{1'b0}};
			flush_way <= 2'd0;
			cur_req_write <= 1'b0;
			cur_req_addr <= 32'd0;
			cur_req_be <= {LINE_BYTES{1'b0}};
			cur_req_wdata <= {(LINE_BYTES*8){1'b0}};
			cur_victim_way <= 2'd0;
			for (i = 0; i < NUM_SETS; i = i + 1) begin
				valid[i] <= {WAYS{1'b0}};
				dirty[i] <= {WAYS{1'b0}};
				plru[i]  <= 3'd0;
`ifdef CFG_ROP_FAST_CLEAR
				fast_cleared[i] <= {WAYS{1'b0}};
`endif
			end
		end else begin
			rsp_valid <= 1'b0;

			case (st)
			S_IDLE: begin
				if (flush) begin
					flush_set <= {SETS_LOG2{1'b0}};
					flush_way <= 2'd0;
					st <= S_FLUSH_CHECK;
				end else if (req_valid) begin
					if (hit) begin
						/* 1-cycle Cache Hit */
						plru[set_idx] <= update_plru(plru[set_idx], hit_way);
						if (req_write) begin
							data_mem[{set_idx, hit_way}] <= apply_be(data_mem[{set_idx, hit_way}], req_wdata, req_be);
							dirty[set_idx][hit_way] <= 1'b1;
`ifdef CFG_ROP_FAST_CLEAR
							fast_cleared[set_idx][hit_way] <= 1'b0;
`endif
							rsp_valid <= 1'b1;
						end else begin
							rsp_valid <= 1'b1;
							rsp_rdata <= data_mem[{set_idx, hit_way}];
						end
					end else begin
						/* Cache Miss: initiate eviction / refill */
						cur_req_write <= req_write;
						cur_req_addr  <= req_addr;
						cur_req_be    <= req_be;
						cur_req_wdata <= req_wdata;
						cur_victim_way <= get_victim(valid[set_idx], plru[set_idx]);

						if (valid[set_idx][get_victim(valid[set_idx], plru[set_idx])] &&
						    dirty[set_idx][get_victim(valid[set_idx], plru[set_idx])]) begin
							st <= S_EVICT;
						end else begin
							st <= S_REFILL_REQ;
						end
					end
				end
			end

			S_EVICT: begin
				/* Write back victim line to memory */
				mem_req_valid <= 1'b1;
				mem_req_write <= 1'b1;
				mem_req_line  <= {tag[cur_set][cur_victim_way], cur_set};
				mem_req_wdata <= data_mem[{cur_set, cur_victim_way}];

				if (mem_req_valid && mem_req_ready) begin
					mem_req_valid <= 1'b0;
					st <= S_REFILL_REQ;
				end
			end

			S_REFILL_REQ: begin
				/* Request new line from memory */
				mem_req_valid <= 1'b1;
				mem_req_write <= 1'b0;
				mem_req_line  <= cur_req_addr[31:LINE_SHIFT];

				if (mem_req_valid && mem_req_ready) begin
					mem_req_valid <= 1'b0;
					st <= S_REFILL_WAIT;
				end
			end

			S_REFILL_WAIT: begin
				if (mem_rsp_valid) begin
					/* Refill complete: install line into cache */
					valid[cur_set][cur_victim_way] <= 1'b1;
					tag[cur_set][cur_victim_way]   <= cur_tag;
					plru[cur_set] <= update_plru(plru[cur_set], cur_victim_way);
`ifdef CFG_ROP_FAST_CLEAR
					fast_cleared[cur_set][cur_victim_way] <= 1'b0;
`endif

					if (cur_req_write) begin
						data_mem[{cur_set, cur_victim_way}] <= apply_be(mem_rsp_rdata, cur_req_wdata, cur_req_be);
						dirty[cur_set][cur_victim_way] <= 1'b1;
						rsp_valid <= 1'b1;
					end else begin
						data_mem[{cur_set, cur_victim_way}] <= mem_rsp_rdata;
						dirty[cur_set][cur_victim_way] <= 1'b0;
						rsp_valid <= 1'b1;
						rsp_rdata <= mem_rsp_rdata;
					end
					st <= S_IDLE;
				end
			end

			S_FLUSH_CHECK: begin
				if (valid[flush_set][flush_way] && dirty[flush_set][flush_way]) begin
					st <= S_FLUSH_WRITE;
				end else begin
					/* Advance flush pointer */
					flush_way <= next_flush_way;
					if (next_flush_way == 2'd0) begin
						flush_set <= next_flush_set;
						if (next_flush_set == {SETS_LOG2{1'b0}}) begin
							st <= S_IDLE;
						end
					end
				end
			end

			S_FLUSH_WRITE: begin
				mem_req_valid <= 1'b1;
				mem_req_write <= 1'b1;
				mem_req_line  <= {tag[flush_set][flush_way], flush_set};
				mem_req_wdata <= data_mem[{flush_set, flush_way}];

				if (mem_req_valid && mem_req_ready) begin
					mem_req_valid <= 1'b0;
					dirty[flush_set][flush_way] <= 1'b0;
					/* Advance */
					flush_way <= next_flush_way;
					if (next_flush_way == 2'd0) begin
						flush_set <= next_flush_set;
						if (next_flush_set == {SETS_LOG2{1'b0}}) begin
							st <= S_IDLE;
						end else begin
							st <= S_FLUSH_CHECK;
						end
					end else begin
						st <= S_FLUSH_CHECK;
					end
				end
			end

			default: st <= S_IDLE;
			endcase
		end
	end

`ifdef CFG_ROP_FAST_CLEAR
	wire tile_is_fast_cleared = hit && fast_cleared[set_idx][hit_way];
	wire unused_ok = &{1'b0, flush_set_co, flush_way_co, byte_off, cur_req_addr[LINE_SHIFT-1:0], tile_is_fast_cleared};
`else
	wire unused_ok = &{1'b0, flush_set_co, flush_way_co, byte_off, cur_req_addr[LINE_SHIFT-1:0]};
`endif
`endif
endmodule

`default_nettype wire
