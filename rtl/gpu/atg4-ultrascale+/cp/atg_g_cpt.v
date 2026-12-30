/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_g_cpt: Global CP Terminator for Type C (spec/atg4.md §8.9).
 *
 * Translates CP control wires into ordered control messages to NGPC GPCs,
 * aggregates status/busy/occlusion/fault messages back to CP, and asserts
 * cpt_stall when >= 64 messages are unacknowledged.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_g_cpt #(
	parameter NGPC = 2,
	parameter CTRL_W = 148
) (
	input wire clk,
	input wire rst_n,

	/* CP control wires */
	input wire st_we,
	input wire [9:0] st_idx,
	input wire [31:0] st_wdata,
	input wire draw_kick,
	input wire raw_kick,
	input wire cs_kick,
	input wire cs_mesh,
	input wire lc_kick,
	input wire [3:0] inv,
	input wire scrub,
	input wire inval_l2,
	input wire occ_clear,
	input wire desc_bind_valid,
	input wire desc_bind_cs,
	input wire [2:0] desc_bind_kind,
	input wire [3:0] desc_bind_set,
	input wire [63:0] desc_bind_va,
	input wire [15:0] desc_bind_size,
	input wire desc_inval,
	input wire sess_abort,
	input wire flush_hint,

	/* Aggregated status back to CP */
	output wire vf_busy,
	output wire rx_busy,
	output wire rop_busy,
	output wire su_busy,
	output wire scrub_busy,
	output wire [39:0] occ_count,
	output wire cpt_stall,

	/* Fault back to CP */
	output reg fault_valid,
	output reg [2:0] fault_unit,
	output reg [3:0] fault_kind,
	output reg [31:0] fault_addr,
	output reg [2:0] fault_stage,
	output reg fault_wr,

	/* Message ports to NGPC R-CPTs */
	output reg [NGPC-1:0] g_ctrl_valid,
	output reg [NGPC*CTRL_W-1:0] g_ctrl_msg,
	output reg [NGPC*8-1:0] g_ctrl_seq,

	/* Status & fault messages from NGPC R-CPTs */
	input wire [NGPC-1:0] g_sts_valid,
	input wire [NGPC*8-1:0] g_sts_seq,
	input wire [NGPC-1:0] g_sts_vf_busy,
	input wire [NGPC-1:0] g_sts_rx_busy,
	input wire [NGPC-1:0] g_sts_rop_busy,
	input wire [NGPC-1:0] g_sts_su_busy,
	input wire [NGPC-1:0] g_sts_scrub_busy,
	input wire [NGPC*40-1:0] g_sts_occ,

	input wire [NGPC-1:0] g_flt_valid,
	input wire [NGPC*3-1:0] g_flt_unit,
	input wire [NGPC*4-1:0] g_flt_kind,
	input wire [NGPC*32-1:0] g_flt_addr,
	input wire [NGPC*3-1:0] g_flt_stage,
	input wire [NGPC-1:0] g_flt_wr
);
	localparam integer TOTAL_CTRL_W = NGPC * CTRL_W;
	localparam integer TOTAL_SEQ_W  = NGPC * 8;
	reg [7:0] seq_tx;
	reg [7:0] seq_seen [0:NGPC-1];
	reg [NGPC-1:0] r_vf_busy, r_rx_busy, r_rop_busy, r_su_busy, r_scrub_busy;
	reg [39:0] r_occ [0:NGPC-1];
	reg [7:0] last_kick_seq;
	reg kick_pending;

	reg prev_abort, prev_flush;
	wire ctrl_evt = st_we || draw_kick || raw_kick || cs_kick || cs_mesh ||
		lc_kick || (|inv) || scrub || inval_l2 || occ_clear ||
		desc_bind_valid || desc_inval ||
		(sess_abort != prev_abort) || (flush_hint != prev_flush);
	wire is_kick_evt = draw_kick || raw_kick || cs_kick || cs_mesh ||
		lc_kick || (|inv) || scrub || inval_l2 || desc_inval;

	wire [7:0] seq_tx_nxt;
	wire seq_tx_co;
	am_add #(.W(8)) u_seq_add (
		.a(seq_tx), .b(8'd1), .ci(1'b0), .s(seq_tx_nxt), .co(seq_tx_co)
	);

	/* Track in-flight message count per GPC */
	wire [NGPC-1:0] inflight_64;
	wire [NGPC-1:0] kick_unseen;
	genvar gg;
	generate
	for (gg = 0; gg < NGPC; gg = gg + 1) begin : g_gpc_track
		wire [7:0] diff_w;
		wire diff_bo;
		am_sub #(.W(8)) u_diff (
			.a(seq_tx), .b(seq_seen[gg]), .bi(1'b0), .d(diff_w), .bo(diff_bo)
		);
		assign inflight_64[gg] = (diff_w >= 8'd64);

		wire [7:0] kdiff_w;
		wire kdiff_bo;
		am_sub #(.W(8)) u_kdiff (
			.a(seq_seen[gg]), .b(last_kick_seq), .bi(1'b0), .d(kdiff_w), .bo(kdiff_bo)
		);
		assign kick_unseen[gg] = (kdiff_w[7] == 1'b1);
	end
	endgenerate

	assign cpt_stall = |inflight_64;

	wire all_seen_kick = !(|kick_unseen);
	wire kick_hold = kick_pending && !all_seen_kick;

	assign vf_busy    = (|r_vf_busy) || kick_hold;
	assign rx_busy    = (|r_rx_busy) || kick_hold;
	assign rop_busy   = (|r_rop_busy) || kick_hold;
	assign su_busy    = (|r_su_busy) || kick_hold;
	assign scrub_busy = (|r_scrub_busy) || kick_hold;

	/* Sum occlusion counters */
	wire [39:0] occ_sum [0:NGPC];
	wire [NGPC-1:0] occ_co;
	assign occ_sum[0] = 40'd0;
	generate
	for (gg = 0; gg < NGPC; gg = gg + 1) begin : g_occ_sum
		am_add #(.W(40)) u_occ_add (
			.a(occ_sum[gg]), .b(r_occ[gg]), .ci(1'b0),
			.s(occ_sum[gg+1]), .co(occ_co[gg])
		);
	end
	endgenerate
	assign occ_count = occ_sum[NGPC];

	wire [CTRL_W-1:0] cur_msg = {
		flush_hint, sess_abort, desc_inval, desc_bind_size, desc_bind_va,
		desc_bind_set, desc_bind_kind, desc_bind_cs, desc_bind_valid,
		occ_clear, inval_l2, scrub, inv, lc_kick, cs_mesh, cs_kick,
		raw_kick, draw_kick, st_wdata, st_idx, st_we
	};

	integer i;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			seq_tx        <= 8'd0;
			last_kick_seq <= 8'd0;
			kick_pending  <= 1'b0;
			prev_abort    <= 1'b0;
			prev_flush    <= 1'b0;
			g_ctrl_valid  <= {NGPC{1'b0}};
			g_ctrl_msg    <= {TOTAL_CTRL_W{1'b0}};
			g_ctrl_seq    <= {TOTAL_SEQ_W{1'b0}};
			r_vf_busy     <= {NGPC{1'b0}};
			r_rx_busy     <= {NGPC{1'b0}};
			r_rop_busy    <= {NGPC{1'b0}};
			r_su_busy     <= {NGPC{1'b0}};
			r_scrub_busy  <= {NGPC{1'b0}};
			for (i = 0; i < NGPC; i = i + 1) begin
				seq_seen[i] <= 8'd0;
				r_occ[i]    <= 40'd0;
			end
			fault_valid <= 1'b0;
			fault_unit  <= 3'd0;
			fault_kind  <= 4'd0;
			fault_addr  <= 32'd0;
			fault_stage <= 3'd0;
			fault_wr    <= 1'b0;
		end else begin
			prev_abort <= sess_abort;
			prev_flush <= flush_hint;

			if (ctrl_evt) begin
				seq_tx       <= seq_tx_nxt;
				g_ctrl_valid <= {NGPC{1'b1}};
				for (i = 0; i < NGPC; i = i + 1) begin
					g_ctrl_msg[i*CTRL_W +: CTRL_W] <= cur_msg;
					g_ctrl_seq[i*8 +: 8]           <= seq_tx_nxt;
				end
				if (is_kick_evt) begin
					last_kick_seq <= seq_tx_nxt;
					kick_pending  <= 1'b1;
				end
			end else begin
				g_ctrl_valid <= {NGPC{1'b0}};
				if (kick_pending && all_seen_kick)
					kick_pending <= 1'b0;
			end

			for (i = 0; i < NGPC; i = i + 1) begin
				if (g_sts_valid[i]) begin
					seq_seen[i]     <= g_sts_seq[i*8 +: 8];
					r_vf_busy[i]    <= g_sts_vf_busy[i];
					r_rx_busy[i]    <= g_sts_rx_busy[i];
					r_rop_busy[i]   <= g_sts_rop_busy[i];
					r_su_busy[i]    <= g_sts_su_busy[i];
					r_scrub_busy[i] <= g_sts_scrub_busy[i];
					r_occ[i]        <= g_sts_occ[i*40 +: 40];
				end
			end

			fault_valid <= 1'b0;
			for (i = 0; i < NGPC; i = i + 1) begin
				if (g_flt_valid[i]) begin
					fault_valid <= 1'b1;
					fault_unit  <= g_flt_unit[i*3 +: 3];
					fault_kind  <= g_flt_kind[i*4 +: 4];
					fault_addr  <= g_flt_addr[i*32 +: 32];
					fault_stage <= g_flt_stage[i*3 +: 3];
					fault_wr    <= g_flt_wr[i];
				end
			end
		end
	end
endmodule

`default_nettype wire
