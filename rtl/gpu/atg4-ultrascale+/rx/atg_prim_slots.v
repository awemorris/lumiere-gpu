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
 * across sources gated by local VF run count, and returns slot credits.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_prim_slots #(
	parameter NGPC = 2,
	parameter GPC_W = (NGPC <= 2) ? 1 : ((NGPC <= 4) ? 2 : 3),
	parameter SLOTS_PER_SRC = 8,
	parameter MSG_W = 808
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

	/* To atg_rx_back */
	output wire cl_valid,
	input wire cl_ready,
	output wire [701:0] cl_tri,
	output wire [31:0] cl_prim_id,
	output wire [31:0] cl_layer,
	output wire [31:0] cl_vp_idx,
	output wire [3:0] cl_sel_vp,
	output wire [3:0] cl_sel_sc,
	output wire cl_last,

	output wire busy
);
	localparam DEPTH_W = (SLOTS_PER_SRC <= 4) ? 2 : ((SLOTS_PER_SRC <= 8) ? 3 : 4);
	localparam CNT_W = DEPTH_W + 1;
	localparam [GPC_W-1:0] LAST_SRC = NGPC - 1;

	reg [MSG_W-1:0] mem [0:NGPC*SLOTS_PER_SRC-1];
	reg [DEPTH_W-1:0] wp [0:NGPC-1];
	reg [DEPTH_W-1:0] rp [0:NGPC-1];
	reg [CNT_W-1:0] cnt [0:NGPC-1];
	wire [NGPC-1:0] not_empty;
	wire [CNT_W-1:0] cnt_nxt [0:NGPC-1];
	wire [NGPC-1:0] cnt_co;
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
	wire pop_prim = head_valid && !head_end_mark && cl_ready;
	wire pop_any  = pop_end || pop_prim;

	assign cl_valid = head_valid && !head_end_mark;
	assign {cl_last, cl_sel_sc, cl_sel_vp, cl_vp_idx, cl_layer, cl_prim_id, cl_tri} = head_msg[MSG_W-2:0];
	assign busy = (vf_run_cnt != 8'd0) || (|not_empty) || lret_valid;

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

	genvar gs;
	generate
	for (gs = 0; gs < NGPC; gs = gs + 1) begin : g_slot
		wire push_s = rx_valid && (rx_src == gs[GPC_W-1:0]);
		wire pop_s  = pop_any && (round_src == gs[GPC_W-1:0]);
		reg [CNT_W-1:0] c_delta;
		always @(*) begin
			case ({push_s, pop_s})
			2'b10:   c_delta = {{(CNT_W-1){1'b0}}, 1'b1};
			2'b01:   c_delta = {CNT_W{1'b1}};
			default: c_delta = {CNT_W{1'b0}};
			endcase
		end
		am_add #(.W(CNT_W)) u_cnt_add (
			.a(cnt[gs]), .b(c_delta), .ci(1'b0),
			.s(cnt_nxt[gs]), .co(cnt_co[gs])
		);
		am_add #(.W(DEPTH_W)) u_wp_add (
			.a(wp[gs]), .b({{(DEPTH_W-1){1'b0}}, 1'b1}), .ci(1'b0),
			.s(wp_nxt[gs]), .co(wp_co[gs])
		);
		am_add #(.W(DEPTH_W)) u_rp_add (
			.a(rp[gs]), .b({{(DEPTH_W-1){1'b0}}, 1'b1}), .ci(1'b0),
			.s(rp_nxt[gs]), .co(rp_co[gs])
		);
		assign not_empty[gs] = (cnt[gs] != {CNT_W{1'b0}});
	end
	endgenerate

	integer i;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			for (i = 0; i < NGPC; i = i + 1) begin
				wp[i]  <= {DEPTH_W{1'b0}};
				rp[i]  <= {DEPTH_W{1'b0}};
				cnt[i] <= {CNT_W{1'b0}};
			end
			round_src  <= {GPC_W{1'b0}};
			vf_run_cnt <= 8'd0;
			lret_valid <= 1'b0;
			lret_dst   <= {GPC_W{1'b0}};
		end else if (sess_abort) begin
			for (i = 0; i < NGPC; i = i + 1) begin
				wp[i]  <= {DEPTH_W{1'b0}};
				rp[i]  <= {DEPTH_W{1'b0}};
				cnt[i] <= {CNT_W{1'b0}};
			end
			round_src  <= {GPC_W{1'b0}};
			vf_run_cnt <= 8'd0;
			lret_valid <= 1'b0;
		end else begin
			vf_run_cnt <= vf_run_nxt;
			for (i = 0; i < NGPC; i = i + 1)
				cnt[i] <= cnt_nxt[i];

			if (rx_valid) begin
				mem[{rx_src, wp[rx_src]}] <= rx_msg;
				wp[rx_src] <= wp_nxt[rx_src];
			end

			if (pop_any)
				rp[round_src] <= rp_nxt[round_src];

			if (pop_end)
				round_src <= (round_src == LAST_SRC) ? {GPC_W{1'b0}} : round_src_nxt;

			if (pop_any) begin
				lret_valid <= 1'b1;
				lret_dst   <= round_src;
			end else if (lret_valid && lret_ready) begin
				lret_valid <= 1'b0;
			end
		end
	end
endmodule

`default_nettype wire
