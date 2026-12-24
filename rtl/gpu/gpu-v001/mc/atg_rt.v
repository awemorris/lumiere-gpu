/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rt: a 2-way router of the MC's client tree (spec/gpu/mc/atg_rt.md).
 * Two child ports and one parent port, each a request channel (towards
 * the MC) and a response channel (towards the clients).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rt #(
	parameter FW = 256,
	parameter RFW = 266,
	parameter RBIT = 10
) (
	input wire clk,
	input wire rst_n,
	input wire flush,

	input wire c0_req_valid,
	output wire c0_req_ready,
	input wire [FW-1:0] c0_req_data,
	input wire c0_req_last,
	input wire c1_req_valid,
	output wire c1_req_ready,
	input wire [FW-1:0] c1_req_data,
	input wire c1_req_last,
	output wire p_req_valid,
	input wire p_req_ready,
	output wire [FW-1:0] p_req_data,
	output wire p_req_last,

	input wire p_rsp_valid,
	output wire p_rsp_ready,
	input wire [RFW-1:0] p_rsp_data,
	output wire c0_rsp_valid,
	input wire c0_rsp_ready,
	output wire [RFW-1:0] c0_rsp_data,
	output wire c1_rsp_valid,
	input wire c1_rsp_ready,
	output wire [RFW-1:0] c1_rsp_data,

	output wire rsp_idle
);
	/* Scalar control/probe FFs (preserved for atg_rt_tb hierarchy probes) */
	reg q_valid;
	reg [FW-1:0] q_data;
	reg q_last;
	reg lock;
	reg owner;
	reg last_won;

	wire both = c0_req_valid && c1_req_valid;
	wire pick_free = both ? (c0_req_data[0] != c1_req_data[0] ? c1_req_data[0] : !last_won) :
		c1_req_valid;
	wire pick = lock ? owner : pick_free;
	wire pick_valid = pick ? c1_req_valid : c0_req_valid;
	wire load = !q_valid || p_req_ready;
	wire take = load && pick_valid;

	assign c0_req_ready = load && !pick;
	assign c1_req_ready = load && pick;
	assign p_req_valid = q_valid;
	assign p_req_data = q_data;
	assign p_req_last = q_last;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			q_valid <= 1'b0;
			q_last <= 1'b0;
			lock <= 1'b0;
			owner <= 1'b0;
			last_won <= 1'b1;
		end else if (flush) begin
			q_valid <= 1'b0;
			q_last <= 1'b0;
			lock <= 1'b0;
			owner <= 1'b0;
			last_won <= 1'b1;
		end else begin
			if (load)
				q_valid <= pick_valid;
			if (take) begin
				q_last <= pick ? c1_req_last : c0_req_last;
				if (!lock)
					last_won <= pick;
				lock <= !(pick ? c1_req_last : c0_req_last);
				owner <= pick;
			end
		end
	end

	/* Flush distribution tree (PORT_IN flush FO <= 9, per-unit FF FO <= 10) */
	localparam integer N_GL = 6;
	localparam integer SUB_PER_G = 4;
	localparam integer N_RROW = 4;
	localparam integer N_RCOL = 6;

`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [5:0]        flush_q0;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_GL-1:0]   flush_q1_req_g, flush_q1_req_sa, flush_q1_req_sb;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_RROW-1:0] flush_q1_rsp_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_RCOL-1:0] flush_q1_rsp_c;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			flush_q0        <= 6'd0;
			flush_q1_req_g  <= {N_GL{1'b0}};
			flush_q1_req_sa <= {N_GL{1'b0}};
			flush_q1_req_sb <= {N_GL{1'b0}};
			flush_q1_rsp_r  <= {N_RROW{1'b0}};
			flush_q1_rsp_c  <= {N_RCOL{1'b0}};
		end else begin
			flush_q0        <= {6{flush}};
			flush_q1_req_g  <= {{3{flush_q0[1]}}, {3{flush_q0[0]}}};
			flush_q1_req_sa <= {{3{flush_q0[2]}}, {3{flush_q0[3]}}};
			flush_q1_req_sb <= {{3{flush_q0[4]}}, {3{flush_q0[5]}}};
			flush_q1_rsp_r  <= {N_RROW{flush_q0[0]}};
			flush_q1_rsp_c  <= {N_RCOL{flush_q0[1]}};
		end
	end

	/* Request datapath: 6 groups x 4 sub-blocks x <=12 bits (<= 6 bits/mux, 2-level kept load tree -> all FO <= 15) */
	localparam integer GRP_W_Q = (FW + N_GL - 1) / N_GL;
	localparam integer SUB_W_Q = (GRP_W_Q + SUB_PER_G - 1) / SUB_PER_G;
	localparam integer SL_W_Q  = (SUB_W_Q + 1) / 2;
	genvar gg, gh, gs;
	generate
		for (gg = 0; gg < N_GL; gg = gg + 1) begin : g_req_grp
			localparam integer GB0 = gg * GRP_W_Q;
			localparam integer G_END = ((gg + 1) * GRP_W_Q < FW) ? ((gg + 1) * GRP_W_Q) : FW;
`ifndef SYNTH_KINTEX_ULTRASCALE
			(* keep = "true", dont_touch = "true" *)
`endif
			reg qv_g, lock_g, owner_g, last_won_g;
			wire both_g       = c0_req_valid && c1_req_valid;
			wire pick_free_g  = both_g ? (c0_req_data[0] != c1_req_data[0] ? c1_req_data[0] : !last_won_g) :
				c1_req_valid;
			wire pick_g       = lock_g ? owner_g : pick_free_g;
			wire pick_valid_g = lock_g ? (owner_g ? c1_req_valid : c0_req_valid) : (c0_req_valid || c1_req_valid);
			wire load_g       = !qv_g || p_req_ready;
			wire take_g       = load_g && pick_valid_g;
			wire pick_last_g  = pick_g ? c1_req_last : c0_req_last;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					qv_g       <= 1'b0;
					lock_g     <= 1'b0;
					owner_g    <= 1'b0;
					last_won_g <= 1'b1;
				end else if (flush_q1_req_g[gg]) begin
					qv_g       <= 1'b0;
					lock_g     <= 1'b0;
					owner_g    <= 1'b0;
					last_won_g <= 1'b1;
				end else begin
					if (load_g)
						qv_g <= pick_valid_g;
					if (take_g) begin
						if (!lock_g)
							last_won_g <= pick_g;
						lock_g  <= !pick_last_g;
						owner_g <= pick_g;
					end
				end
			end

			for (gh = 0; gh < SUB_PER_G; gh = gh + 1) begin : g_req_sub
				localparam integer HB0 = GB0 + gh * SUB_W_Q;
				localparam integer H_END = (HB0 + SUB_W_Q < G_END) ? (HB0 + SUB_W_Q) : G_END;
				if (HB0 < H_END) begin : g_hact
`ifndef SYNTH_KINTEX_ULTRASCALE
					(* keep = "true", dont_touch = "true" *)
`endif
					reg qv_sub;
					wire fl_sub   = (gh < 2) ? flush_q1_req_sa[gg] : flush_q1_req_sb[gg];
					wire load_sub = load_g || !qv_sub;
					wire take_sub = load_sub && pick_valid_g;
					always @(posedge clk or negedge rst_n) begin
						if (!rst_n)
							qv_sub <= 1'b0;
						else if (fl_sub)
							qv_sub <= 1'b0;
						else if (load_g)
							qv_sub <= pick_valid_g;
					end
					for (gs = 0; gs < 2; gs = gs + 1) begin : g_req_sl
						localparam integer B0 = HB0 + gs * SL_W_Q;
						localparam integer BW = (B0 + SL_W_Q <= H_END) ? SL_W_Q : ((B0 < H_END) ? (H_END - B0) : 0);
						if (BW > 0) begin : g_qact
`ifndef SYNTH_KINTEX_ULTRASCALE
							(* keep = "true", dont_touch = "true" *)
`endif
							reg lock_s, owner_s;
							wire pick_s = lock_s ? owner_s : pick_free_g;
							always @(posedge clk or negedge rst_n) begin
								if (!rst_n) begin
									lock_s  <= 1'b0;
									owner_s <= 1'b0;
								end else if (fl_sub) begin
									lock_s  <= 1'b0;
									owner_s <= 1'b0;
								end else if (take_sub) begin
									lock_s  <= !pick_last_g;
									owner_s <= pick_g;
								end
							end
							always @(posedge clk) begin
								if (take_sub)
									q_data[B0 +: BW] <= pick_s ? c1_req_data[B0 +: BW] : c0_req_data[B0 +: BW];
							end
						end
					end
				end
			end
		end
	endgenerate

	/* Response stage (8 groups x 5 slices, SL_W <= 7 -> all FFs/gates/ports <= 15) */
	reg r_valid;
	reg [RFW-1:0] r_data;
	wire r_dst = r_data[RBIT];
	wire r_out = r_dst ? c1_rsp_ready : c0_rsp_ready;

	assign p_rsp_ready  = !r_valid || r_out;
	assign c0_rsp_valid = r_valid && !r_dst;
	assign c1_rsp_valid = r_valid && r_dst;
	assign c0_rsp_data  = r_data;
	assign c1_rsp_data  = r_data;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_valid <= 1'b0;
		end else if (flush) begin
			r_valid <= 1'b0;
		end else if (p_rsp_ready) begin
			r_valid <= p_rsp_valid;
		end
	end

	/* Response stage: 4x6 matrix -> <= 12 FFs/ports/gates */
	localparam integer SL_W_R = (RFW + (N_RROW * N_RCOL) - 1) / (N_RROW * N_RCOL);
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_RROW-1:0] rv_r, rdst_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_RCOL-1:0] rv_c, rdst_c;
	wire [N_RROW-1:0] r_ld_row;
	wire [N_RCOL-1:0] r_rdy_col;

	genvar gr, gc;
	generate
		for (gr = 0; gr < N_RROW; gr = gr + 1) begin : g_rsp_r
			wire r_out_r = rdst_r[gr] ? c1_rsp_ready : c0_rsp_ready;
			wire r_rdy_r = !rv_r[gr] || r_out_r;
			assign r_ld_row[gr] = r_rdy_r && p_rsp_valid;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					rv_r[gr]   <= 1'b0;
					rdst_r[gr] <= 1'b0;
				end else if (flush_q1_rsp_r[gr]) begin
					rv_r[gr]   <= 1'b0;
					rdst_r[gr] <= 1'b0;
				end else if (r_rdy_r) begin
					rv_r[gr] <= p_rsp_valid;
					if (p_rsp_valid)
						rdst_r[gr] <= p_rsp_data[RBIT];
				end
			end
		end
		for (gc = 0; gc < N_RCOL; gc = gc + 1) begin : g_rsp_c
			wire r_out_c = rdst_c[gc] ? c1_rsp_ready : c0_rsp_ready;
			assign r_rdy_col[gc] = !rv_c[gc] || r_out_c;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					rv_c[gc]   <= 1'b0;
					rdst_c[gc] <= 1'b0;
				end else if (flush_q1_rsp_c[gc]) begin
					rv_c[gc]   <= 1'b0;
					rdst_c[gc] <= 1'b0;
				end else if (r_rdy_col[gc]) begin
					rv_c[gc] <= p_rsp_valid;
					if (p_rsp_valid)
						rdst_c[gc] <= p_rsp_data[RBIT];
				end
			end
		end
		for (gr = 0; gr < N_RROW; gr = gr + 1) begin : g_rsp_mx_r
			for (gc = 0; gc < N_RCOL; gc = gc + 1) begin : g_rsp_mx_c
				localparam integer R_IDX = gr * N_RCOL + gc;
				localparam integer R0 = R_IDX * SL_W_R;
				localparam integer RBW = (R0 + SL_W_R <= RFW) ? SL_W_R : ((R0 < RFW) ? (RFW - R0) : 0);
				if (RBW > 0) begin : g_ract
					wire r_ld_ab = r_ld_row[gr] && r_rdy_col[gc];
					always @(posedge clk) begin
						if (r_ld_ab)
							r_data[R0 +: RBW] <= p_rsp_data[R0 +: RBW];
					end
				end
			end
		end
	endgenerate

	assign rsp_idle = !r_valid;
endmodule

`default_nettype wire
