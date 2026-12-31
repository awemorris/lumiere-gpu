/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_r_cpt: Remote CP Terminator inside one GPC (spec/atg4.md §8.9).
 *
 * Decodes incoming control messages to local FPC/STG control wires and
 * emits status and fault messages back to atg_g_cpt.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_r_cpt #(
	parameter CTRL_W = 212
) (
	input wire clk,
	input wire rst_n,

	/* From atg_g_cpt */
	input wire ctrl_valid,
	input wire [CTRL_W-1:0] ctrl_msg,
	input wire [7:0] ctrl_seq,

	/* Local control wires to FPC + STG */
	output reg st_we,
	output reg [9:0] st_idx,
	output reg [31:0] st_wdata,
	output reg draw_kick,
	output reg raw_kick,
	output reg cs_kick,
	output reg cs_mesh,
	output reg lc_kick,
	output reg [3:0] inv,
	output reg scrub,
	output reg inval_l2,
	output reg occ_clear,
	output reg desc_bind_valid,
	output reg desc_bind_cs,
	output reg [2:0] desc_bind_kind,
	output reg [3:0] desc_bind_set,
	output reg [63:0] desc_bind_va,
	output reg [15:0] desc_bind_size,
	output reg desc_inval,
	output reg sess_abort,
	output reg flush_hint,

	/* Local status from FPC + STG */
	input wire vf_busy,
	input wire rx_busy,
	input wire rop_busy,
	input wire su_busy,
	input wire scrub_busy,
	input wire [39:0] occ_count,

	/* Local fault from STG */
	input wire l_fault_valid,
	input wire [2:0] l_fault_unit,
	input wire [3:0] l_fault_kind,
	input wire [31:0] l_fault_addr,
	input wire [2:0] l_fault_stage,
	input wire l_fault_wr,

	/* Status & fault messages to atg_g_cpt */
	output reg sts_valid,
	output reg [7:0] sts_seq,
	output reg sts_vf_busy,
	output reg sts_rx_busy,
	output reg sts_rop_busy,
	output reg sts_su_busy,
	input wire dist_cs_act,
	output reg [15:0] chunk_gx,
	output reg [15:0] chunk_gy,
	output reg [15:0] chunk_gz,
	output reg [15:0] chunk_cnt,
	output reg [7:0] sts_chunk_rx,
	output reg [7:0] sts_chunk_done,
	output reg sts_scrub_busy,
	output reg [39:0] sts_occ,

	output reg flt_valid,
	output reg [2:0] flt_unit,
	output reg [3:0] flt_kind,
	output reg [31:0] flt_addr,
	output reg [2:0] flt_stage,
	output reg flt_wr
);
`include "atg_cpt_msg.vh"
	generate
	if (CTRL_W != CPT_MSG_W) begin : g_ctrl_w_err
		illegal_ctrl_w_mismatch u_ctrl_w_err ();
	end
	endgenerate

	reg [7:0] seq_r;
	reg prev_vf, prev_rx, prev_rop, prev_su, prev_scrub;
	reg [39:0] prev_occ;
	reg [7:0] prev_chunk_rx, prev_chunk_done;

	/* 2-entry workgroup chunk FIFO */
	reg [64:0] chunk_q [0:1];
	reg [1:0]  chunk_q_cnt;
	reg        chunk_q_rd, chunk_q_wr;
	reg [7:0]  chunk_rx_cnt, chunk_done_cnt;
	wire [7:0] chunk_rx_p1, chunk_done_p1;
	wire       crx_co_unused, cdone_co_unused;
	am_add #(.W(8)) u_crx_p1   (.a(chunk_rx_cnt),   .b(8'd1), .ci(1'b0), .s(chunk_rx_p1),   .co(crx_co_unused));
	am_add #(.W(8)) u_cdone_p1 (.a(chunk_done_cnt), .b(8'd1), .ci(1'b0), .s(chunk_done_p1), .co(cdone_co_unused));

	wire       chunk_push = ctrl_valid && ctrl_msg[CPT_BIT_IS_CHUNK] && !ctrl_msg[CPT_BIT_SESS_ABORT] && (chunk_q_cnt != 2'd2);
	wire       chunk_pop  = !(ctrl_valid && !ctrl_msg[CPT_BIT_IS_CHUNK]) && !dist_cs_act && !cs_kick && (chunk_q_cnt != 2'd0);
	wire       eff_su_busy = su_busy || (chunk_q_cnt != 2'd0) || cs_kick;

	wire sts_chg = (seq_r != sts_seq) ||
		(vf_busy != prev_vf) || (rx_busy != prev_rx) ||
		(rop_busy != prev_rop) || (eff_su_busy != prev_su) ||
		(scrub_busy != prev_scrub) || (occ_count != prev_occ) ||
		(chunk_rx_cnt != prev_chunk_rx) || (chunk_done_cnt != prev_chunk_done);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st_we           <= 1'b0;
			st_idx          <= 10'd0;
			st_wdata        <= 32'd0;
			draw_kick       <= 1'b0;
			raw_kick        <= 1'b0;
			cs_kick         <= 1'b0;
			cs_mesh         <= 1'b0;
			lc_kick         <= 1'b0;
			inv             <= 4'd0;
			scrub           <= 1'b0;
			inval_l2        <= 1'b0;
			occ_clear       <= 1'b0;
			desc_bind_valid <= 1'b0;
			desc_bind_cs    <= 1'b0;
			desc_bind_kind  <= 3'd0;
			desc_bind_set   <= 4'd0;
			desc_bind_va    <= 64'd0;
			desc_bind_size  <= 16'd0;
			desc_inval      <= 1'b0;
			sess_abort      <= 1'b0;
			flush_hint      <= 1'b0;
			seq_r           <= 8'd0;
			sts_valid       <= 1'b0;
			sts_seq         <= 8'd0;
			sts_vf_busy     <= 1'b0;
			sts_rx_busy     <= 1'b0;
			sts_rop_busy    <= 1'b0;
			sts_su_busy     <= 1'b0;
			sts_chunk_rx    <= 8'd0;
			sts_chunk_done  <= 8'd0;
			sts_scrub_busy  <= 1'b0;
			sts_occ         <= 40'd0;
			chunk_gx        <= 16'd0;
			chunk_gy        <= 16'd0;
			chunk_gz        <= 16'd0;
			chunk_cnt       <= 16'd0;
			chunk_q[0]      <= 65'd0;
			chunk_q[1]      <= 65'd0;
			chunk_q_cnt     <= 2'd0;
			chunk_q_rd      <= 1'b0;
			chunk_q_wr      <= 1'b0;
			chunk_rx_cnt    <= 8'd0;
			chunk_done_cnt  <= 8'd0;
			prev_chunk_rx   <= 8'd0;
			prev_chunk_done <= 8'd0;
			prev_vf         <= 1'b0;
			prev_rx         <= 1'b0;
			prev_rop        <= 1'b0;
			prev_su         <= 1'b0;
			prev_scrub      <= 1'b0;
			prev_occ        <= 40'd0;
			flt_valid       <= 1'b0;
			flt_unit        <= 3'd0;
			flt_kind        <= 4'd0;
			flt_addr        <= 32'd0;
			flt_stage       <= 3'd0;
			flt_wr          <= 1'b0;
		end else begin
			if (ctrl_valid && !ctrl_msg[CPT_BIT_IS_CHUNK]) begin
				{
					flush_hint, sess_abort, desc_inval, desc_bind_size, desc_bind_va,
					desc_bind_set, desc_bind_kind, desc_bind_cs, desc_bind_valid,
					occ_clear, inval_l2, scrub, inv, lc_kick, cs_mesh, cs_kick,
					raw_kick, draw_kick, st_wdata, st_idx, st_we
				} <= ctrl_msg[CPT_BASE_W-1:0];
				seq_r <= ctrl_seq;
				if (ctrl_msg[CPT_BIT_SESS_ABORT]) begin
					chunk_q_cnt    <= 2'd0;
					chunk_q_rd     <= 1'b0;
					chunk_q_wr     <= 1'b0;
					chunk_rx_cnt   <= 8'd0;
					chunk_done_cnt <= 8'd0;
				end
			end else begin
				st_we           <= 1'b0;
				draw_kick       <= 1'b0;
				raw_kick        <= 1'b0;
				cs_kick         <= 1'b0;
				cs_mesh         <= 1'b0;
				lc_kick         <= 1'b0;
				inv             <= 4'd0;
				scrub           <= 1'b0;
				inval_l2        <= 1'b0;
				occ_clear       <= 1'b0;
				desc_bind_valid <= 1'b0;
				desc_inval      <= 1'b0;
				if (chunk_push) begin
					chunk_q[chunk_q_wr] <= {ctrl_msg[CPT_BIT_CS_MESH], ctrl_msg[CPT_CHUNK_LSB +: CPT_CHUNK_W]};
					chunk_q_wr   <= ~chunk_q_wr;
					chunk_rx_cnt <= chunk_rx_p1;
				end
				if (chunk_pop) begin
					cs_kick        <= 1'b1;
					cs_mesh        <= chunk_q[chunk_q_rd][64];
					chunk_gx       <= chunk_q[chunk_q_rd][63:48];
					chunk_gy       <= chunk_q[chunk_q_rd][47:32];
					chunk_gz       <= chunk_q[chunk_q_rd][31:16];
					chunk_cnt      <= chunk_q[chunk_q_rd][15:0];
					chunk_q_rd     <= ~chunk_q_rd;
					chunk_done_cnt <= chunk_done_p1;
				end
				if (chunk_push && !chunk_pop)
					chunk_q_cnt <= (chunk_q_cnt == 2'd0) ? 2'd1 : 2'd2;
				else if (!chunk_push && chunk_pop)
					chunk_q_cnt <= (chunk_q_cnt == 2'd2) ? 2'd1 : 2'd0;
			end

			if (sts_chg) begin
				sts_valid       <= 1'b1;
				sts_seq         <= seq_r;
				sts_vf_busy     <= vf_busy;
				sts_rx_busy     <= rx_busy;
				sts_rop_busy    <= rop_busy;
				sts_su_busy     <= eff_su_busy;
				sts_chunk_rx    <= chunk_rx_cnt;
				sts_chunk_done  <= chunk_done_cnt;
				sts_scrub_busy  <= scrub_busy;
				sts_occ         <= occ_count;
				prev_vf         <= vf_busy;
				prev_rx         <= rx_busy;
				prev_rop        <= rop_busy;
				prev_su         <= eff_su_busy;
				prev_scrub      <= scrub_busy;
				prev_occ        <= occ_count;
				prev_chunk_rx   <= chunk_rx_cnt;
				prev_chunk_done <= chunk_done_cnt;
			end else begin
				sts_valid <= 1'b0;
			end

			flt_valid <= l_fault_valid;
			flt_unit  <= l_fault_unit;
			flt_kind  <= l_fault_kind;
			flt_addr  <= l_fault_addr;
			flt_stage <= l_fault_stage;
			flt_wr    <= l_fault_wr;
		end
	end
endmodule

`default_nettype wire
