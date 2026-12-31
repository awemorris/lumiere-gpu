/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_prim_slots: Type C destination slot buffers (spec/atg4.md §8.6, §8.7).
 *
 * Holds SLOTS_PER_SRC slots per source GPC, enforces run-order round-robin
 * across sources gated by local VF run count, provides a 3-cycle registered
 * read port (slot_rd/slot_id/slot_vtx/slot_word -> slot_rdata_w) for
 * atg_rx_frag, and returns slot credits only after slot_free arrives.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_prim_slots #(
	parameter NGPC = 2,
	parameter GPC_W = (NGPC <= 2) ? 1 : ((NGPC <= 4) ? 2 : 3),
	parameter SLOTS_PER_SRC = 8,
	parameter DEPTH_W = (SLOTS_PER_SRC <= 4) ? 2 : ((SLOTS_PER_SRC <= 8) ? 3 : 4),
	parameter SLOT_W = GPC_W + DEPTH_W,
	parameter MSG_W = 2792
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,

	/* Local VF run count pulse (one pulse per draw/raw run seen by this GPC) */
	input wire vf_run_inc,

	/* From atg_primring */
	input wire rx_valid,
	input wire [GPC_W-1:0] rx_src,
	input wire [MSG_W-1:0] rx_msg,

	/* Slot return to atg_primring */
	output reg lret_valid,
	input wire lret_ready,
	output reg [GPC_W-1:0] lret_dst,

	/* To atg_rx_back (setup triangles) */
	output wire sp_valid,
	input wire sp_ready,
	output wire [767:0] sp_tri,
	output wire [31:0] sp_prim_id,
	output wire [31:0] sp_layer,
	output wire [31:0] sp_vp_idx,
	output wire sp_last,
	output wire [SLOT_W-1:0] sp_slot_id,

	/* Slot read & free from atg_rx_back */
	input wire slot_rd,
	input wire [SLOT_W-1:0] slot_id,
	input wire [1:0] slot_vtx,
	input wire [6:0] slot_word,
	output reg [127:0] slot_rdata_w,
	input wire slot_free,
	input wire [SLOT_W-1:0] slot_free_id,

	output wire busy
);
	localparam CNT_W = DEPTH_W + 1;
	localparam [GPC_W-1:0] LAST_SRC = NGPC - 1;

	reg [MSG_W-1:0] mem [0:NGPC*SLOTS_PER_SRC-1];
	reg [DEPTH_W-1:0] wp [0:NGPC-1];
	reg [DEPTH_W-1:0] rp [0:NGPC-1];
	reg [CNT_W-1:0] cnt [0:NGPC-1];	/* unread + in-use slots */
	reg [CNT_W-1:0] qcnt [0:NGPC-1];	/* unread slots in FIFO */
	wire [NGPC-1:0] not_empty;
	wire [CNT_W-1:0] cnt_nxt [0:NGPC-1];
	wire [CNT_W-1:0] qcnt_nxt [0:NGPC-1];
	wire [NGPC-1:0] cnt_co, qcnt_co;
	wire [DEPTH_W-1:0] wp_nxt [0:NGPC-1];
	wire [DEPTH_W-1:0] rp_nxt [0:NGPC-1];
	wire [NGPC-1:0] wp_co, rp_co;

	reg [GPC_W-1:0] round_src;
	reg [7:0] vf_run_cnt;
	wire [7:0] vf_run_nxt;
	wire vf_run_co;

	wire [MSG_W-1:0] head_msg = mem[{round_src, rp[round_src]}];
	wire head_end_mark = head_msg[MSG_W-1];
	wire head_valid = not_empty[round_src] && (vf_run_cnt != 8'd0) && !lret_valid && !sess_abort;

	wire pop_end  = head_valid && head_end_mark;
	wire pop_prim = head_valid && !head_end_mark && sp_ready;
	wire pop_any  = pop_end || pop_prim;

	assign sp_valid   = head_valid && !head_end_mark;
	assign sp_slot_id = {round_src, rp[round_src]};
	assign {sp_last, sp_vp_idx, sp_layer, sp_prim_id, sp_tri} = head_msg[MSG_W-8:1920];
	assign busy = (vf_run_cnt != 8'd0) || (|cnt) || lret_valid;

	/* 3-cycle slot read port matching PT read latency */
	reg [127:0] rd_s1, rd_s2;
	wire [MSG_W-1:0] rd_msg = mem[slot_id];
	wire [383:0] rd_pos  = rd_msg[1919:1536];
	wire [1535:0] rd_vary = rd_msg[1535:0];
	wire [6:0] vary_word;
	wire vw_bo;
	am_sub #(.W(7)) u_vw_sub (.a(slot_word), .b(7'd4), .bi(1'b0), .d(vary_word), .bo(vw_bo));
	wire [127:0] rd_data_c = (slot_word < 7'd4) ?
		rd_pos[{slot_vtx, 7'd0} +: 128] :
		rd_vary[{slot_vtx, vary_word[3:2], 7'd0} +: 128];
	always @(posedge clk) begin
		if (slot_rd)
			rd_s1 <= rd_data_c;
		rd_s2 <= rd_s1;
		slot_rdata_w <= rd_s2;
	end

	/* VF run counter */
	reg [7:0] vf_delta;
	always @(*) begin
		case ({vf_run_inc, pop_end})
		2'b10:   vf_delta = 8'd1;
		2'b01:   vf_delta = 8'hFF;
		default: vf_delta = 8'd0;
		endcase
	end
	am_add #(.W(8)) u_vfr_add (
		.a(vf_run_cnt), .b(vf_delta), .ci(1'b0),
		.s(vf_run_nxt), .co(vf_run_co)
	);

	wire [GPC_W-1:0] round_src_nxt;
	wire round_src_co;
	am_add #(.W(GPC_W)) u_rsrc_add (
		.a(round_src), .b({{(GPC_W-1){1'b0}}, 1'b1}), .ci(1'b0),
		.s(round_src_nxt), .co(round_src_co)
	);

	wire [GPC_W-1:0] free_src = slot_free_id[SLOT_W-1:DEPTH_W];

	genvar gs;
	generate
	for (gs = 0; gs < NGPC; gs = gs + 1) begin : g_slot
		wire push_s = rx_valid && (rx_src == gs[GPC_W-1:0]);
		wire pop_q  = pop_any && (round_src == gs[GPC_W-1:0]);
		wire rel_s  = (pop_end && (round_src == gs[GPC_W-1:0])) || (slot_free && (free_src == gs[GPC_W-1:0]));
		reg [CNT_W-1:0] c_delta, q_delta;
		always @(*) begin
			case ({push_s, rel_s})
			2'b10:   c_delta = {{(CNT_W-1){1'b0}}, 1'b1};
			2'b01:   c_delta = {CNT_W{1'b1}};
			default: c_delta = {CNT_W{1'b0}};
			endcase
			case ({push_s, pop_q})
			2'b10:   q_delta = {{(CNT_W-1){1'b0}}, 1'b1};
			2'b01:   q_delta = {CNT_W{1'b1}};
			default: q_delta = {CNT_W{1'b0}};
			endcase
		end
		am_add #(.W(CNT_W)) u_cnt_add (
			.a(cnt[gs]), .b(c_delta), .ci(1'b0),
			.s(cnt_nxt[gs]), .co(cnt_co[gs])
		);
		am_add #(.W(CNT_W)) u_qcnt_add (
			.a(qcnt[gs]), .b(q_delta), .ci(1'b0),
			.s(qcnt_nxt[gs]), .co(qcnt_co[gs])
		);
		am_add #(.W(DEPTH_W)) u_wp_add (
			.a(wp[gs]), .b({{(DEPTH_W-1){1'b0}}, 1'b1}), .ci(1'b0),
			.s(wp_nxt[gs]), .co(wp_co[gs])
		);
		am_add #(.W(DEPTH_W)) u_rp_add (
			.a(rp[gs]), .b({{(DEPTH_W-1){1'b0}}, 1'b1}), .ci(1'b0),
			.s(rp_nxt[gs]), .co(rp_co[gs])
		);
		assign not_empty[gs] = (qcnt[gs] != {CNT_W{1'b0}});
	end
	endgenerate

	integer i;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			for (i = 0; i < NGPC; i = i + 1) begin
				wp[i]   <= {DEPTH_W{1'b0}};
				rp[i]   <= {DEPTH_W{1'b0}};
				cnt[i]  <= {CNT_W{1'b0}};
				qcnt[i] <= {CNT_W{1'b0}};
			end
			round_src  <= {GPC_W{1'b0}};
			vf_run_cnt <= 8'd0;
			lret_valid <= 1'b0;
			lret_dst   <= {GPC_W{1'b0}};
		end else if (sess_abort) begin
			for (i = 0; i < NGPC; i = i + 1) begin
				wp[i]   <= {DEPTH_W{1'b0}};
				rp[i]   <= {DEPTH_W{1'b0}};
				cnt[i]  <= {CNT_W{1'b0}};
				qcnt[i] <= {CNT_W{1'b0}};
			end
			round_src  <= {GPC_W{1'b0}};
			vf_run_cnt <= 8'd0;
			lret_valid <= 1'b0;
		end else begin
			for (i = 0; i < NGPC; i = i + 1) begin
				cnt[i]  <= cnt_nxt[i];
				qcnt[i] <= qcnt_nxt[i];
			end
			vf_run_cnt <= vf_run_nxt;

			if (rx_valid) begin
				mem[{rx_src, wp[rx_src]}] <= rx_msg;
				wp[rx_src] <= wp_nxt[rx_src];
			end

			if (pop_any)
				rp[round_src] <= rp_nxt[round_src];

			if (pop_end)
				round_src <= (round_src == LAST_SRC) ? {GPC_W{1'b0}} : round_src_nxt;

			if (lret_valid && lret_ready)
				lret_valid <= 1'b0;
			if (pop_end) begin
				lret_valid <= 1'b1;
				lret_dst   <= round_src;
			end else if (slot_free) begin
				lret_valid <= 1'b1;
				lret_dst   <= free_src;
			end
		end
	end

	wire unused_ok = &{1'b0, vf_run_co, round_src_co, cnt_co, qcnt_co, wp_co, rp_co,
		slot_free_id[DEPTH_W-1:0], slot_word[6:4], rd_msg[MSG_W-1:1920]};
endmodule

`default_nettype wire
