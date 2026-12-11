/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rt4: 4-way pipelined NoC router with strict flop-to-flop boundaries.
 *
 * Aggregates a 2x2 quad or 4-port cluster in 1 router stage.
 * Uses 2 route bits at p_rsp_data[RBIT +: 2] (children 0..3).
 * Strict priority (header bit 0) beats non-priority requests; fair round-robin
 * rotates from (last_won + 1) mod 4. Multi-flit packets lock until last flit.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rt4 #(
	parameter FW = 512,
	parameter RFW = 534,
	parameter RBIT = 10,
	parameter RSP_BP = 1
) (
	input wire clk,
	input wire rst_n,
	input wire flush,

	/* Child request ports */
	input wire c0_req_valid,
	output wire c0_req_ready,
	input wire [FW-1:0] c0_req_data,
	input wire c0_req_last,

	input wire c1_req_valid,
	output wire c1_req_ready,
	input wire [FW-1:0] c1_req_data,
	input wire c1_req_last,

	input wire c2_req_valid,
	output wire c2_req_ready,
	input wire [FW-1:0] c2_req_data,
	input wire c2_req_last,

	input wire c3_req_valid,
	output wire c3_req_ready,
	input wire [FW-1:0] c3_req_data,
	input wire c3_req_last,

	/* Parent request port */
	output wire p_req_valid,
	input wire p_req_ready,
	output wire [FW-1:0] p_req_data,
	output wire p_req_last,

	/* Parent response port */
	input wire p_rsp_valid,
	output wire p_rsp_ready,
	input wire [RFW-1:0] p_rsp_data,

	/* Child response ports */
	output wire c0_rsp_valid,
	input wire c0_rsp_ready,
	output wire [RFW-1:0] c0_rsp_data,

	output wire c1_rsp_valid,
	input wire c1_rsp_ready,
	output wire [RFW-1:0] c1_rsp_data,

	output wire c2_rsp_valid,
	input wire c2_rsp_ready,
	output wire [RFW-1:0] c2_rsp_data,

	output wire c3_rsp_valid,
	input wire c3_rsp_ready,
	output wire [RFW-1:0] c3_rsp_data,

	output wire rsp_idle
);
	localparam integer N_LANES = 7;
	localparam integer LW = (FW + N_LANES - 1) / N_LANES;
	localparam integer N_MID = 2;
	localparam integer SL_PER_MID = 6;
	localparam integer N_LEAVES = N_MID * SL_PER_MID;
	localparam integer N_RLANES = 7;
	localparam integer RLW = (RFW + N_RLANES - 1) / N_RLANES;

	/* Flush distribution tree (PORT_IN flush FO = 12, per-skid FF FO <= 7) */
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [11:0]         flush_q0;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_LANES-1:0]  fl_c0_q, fl_c1_q, fl_c2_q, fl_c3_q, fl_out_q, fl_mid_l, fl_leaf_l;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_RLANES-1:0] fl_pr_q, fl_cr0_q, fl_cr1_q, fl_cr2_q, fl_cr3_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			flush_q0  <= 12'd0;
			fl_c0_q   <= {N_LANES{1'b0}};
			fl_c1_q   <= {N_LANES{1'b0}};
			fl_c2_q   <= {N_LANES{1'b0}};
			fl_c3_q   <= {N_LANES{1'b0}};
			fl_out_q  <= {N_LANES{1'b0}};
			fl_mid_l  <= {N_LANES{1'b0}};
			fl_leaf_l <= {N_LANES{1'b0}};
			fl_pr_q   <= {N_RLANES{1'b0}};
			fl_cr0_q  <= {N_RLANES{1'b0}};
			fl_cr1_q  <= {N_RLANES{1'b0}};
			fl_cr2_q  <= {N_RLANES{1'b0}};
			fl_cr3_q  <= {N_RLANES{1'b0}};
		end else begin
			flush_q0  <= {12{flush}};
			fl_c0_q   <= {N_LANES{flush_q0[0]}};
			fl_c1_q   <= {N_LANES{flush_q0[1]}};
			fl_c2_q   <= {N_LANES{flush_q0[2]}};
			fl_c3_q   <= {N_LANES{flush_q0[3]}};
			fl_out_q  <= {N_LANES{flush_q0[4]}};
			fl_pr_q   <= {N_RLANES{flush_q0[5]}};
			fl_cr0_q  <= {N_RLANES{flush_q0[6]}};
			fl_cr1_q  <= {N_RLANES{flush_q0[7]}};
			fl_cr2_q  <= {N_RLANES{flush_q0[8]}};
			fl_cr3_q  <= {N_RLANES{flush_q0[9]}};
			fl_mid_l  <= {N_LANES{flush_q0[10]}};
			fl_leaf_l <= {N_LANES{flush_q0[11]}};
		end
	end

	wire [N_LANES-1:0] c0_l_rdy, c1_l_rdy, c2_l_rdy, c3_l_rdy, p_req_l_v, p_req_l_last;
	assign c0_req_ready = c0_l_rdy[0];
	assign c1_req_ready = c1_l_rdy[0];
	assign c2_req_ready = c2_l_rdy[0];
	assign c3_req_ready = c3_l_rdy[0];
	assign p_req_valid  = p_req_l_v[0];
	assign p_req_last   = p_req_l_last[0];

	genvar gl, gm, gs;
	generate
		for (gl = 0; gl < N_LANES; gl = gl + 1) begin : g_req_lane
			localparam integer B0 = gl * LW;
			localparam integer BW = (B0 + LW <= FW) ? LW : ((B0 < FW) ? (FW - B0) : 1);
			localparam integer SL_W_L = (BW + N_LEAVES - 1) / N_LEAVES;
			localparam integer SK_W = BW + 2;

			wire [3:0] sk_v_l, sk_vb_l, sk_r_l, sk_last_l, p_l;
			wire [BW-1:0] sk_d0_l, sk_d1_l, sk_d2_l, sk_d3_l;

			atg_mc_skid #(.WIDTH(SK_W), .RST_DATA(0)) u_c0_skid (
				.clk(clk), .rst_n(rst_n), .flush(fl_c0_q[gl]),
				.in_valid(c0_req_valid), .in_ready(c0_l_rdy[gl]), .in_ready_b(), .in_ready_c(),
				.in_data({c0_req_last, c0_req_data[0], c0_req_data[B0 +: BW]}),
				.out_valid(sk_v_l[0]), .out_valid_b(sk_vb_l[0]), .out_ready(sk_r_l[0]),
				.out_data({sk_last_l[0], p_l[0], sk_d0_l})
			);
			atg_mc_skid #(.WIDTH(SK_W), .RST_DATA(0)) u_c1_skid (
				.clk(clk), .rst_n(rst_n), .flush(fl_c1_q[gl]),
				.in_valid(c1_req_valid), .in_ready(c1_l_rdy[gl]), .in_ready_b(), .in_ready_c(),
				.in_data({c1_req_last, c1_req_data[0], c1_req_data[B0 +: BW]}),
				.out_valid(sk_v_l[1]), .out_valid_b(sk_vb_l[1]), .out_ready(sk_r_l[1]),
				.out_data({sk_last_l[1], p_l[1], sk_d1_l})
			);
			atg_mc_skid #(.WIDTH(SK_W), .RST_DATA(0)) u_c2_skid (
				.clk(clk), .rst_n(rst_n), .flush(fl_c2_q[gl]),
				.in_valid(c2_req_valid), .in_ready(c2_l_rdy[gl]), .in_ready_b(), .in_ready_c(),
				.in_data({c2_req_last, c2_req_data[0], c2_req_data[B0 +: BW]}),
				.out_valid(sk_v_l[2]), .out_valid_b(sk_vb_l[2]), .out_ready(sk_r_l[2]),
				.out_data({sk_last_l[2], p_l[2], sk_d2_l})
			);
			atg_mc_skid #(.WIDTH(SK_W), .RST_DATA(0)) u_c3_skid (
				.clk(clk), .rst_n(rst_n), .flush(fl_c3_q[gl]),
				.in_valid(c3_req_valid), .in_ready(c3_l_rdy[gl]), .in_ready_b(), .in_ready_c(),
				.in_data({c3_req_last, c3_req_data[0], c3_req_data[B0 +: BW]}),
				.out_valid(sk_v_l[3]), .out_valid_b(sk_vb_l[3]), .out_ready(sk_r_l[3]),
				.out_data({sk_last_l[3], p_l[3], sk_d3_l})
			);

			wire out_in_rdy_l, out_in_rdy_b, out_in_rdy_c;
			wire [N_MID-1:0] pick_valid_gm, pick_last_gm;
			wire [BW-1:0] mux_data_l;

			for (gm = 0; gm < N_MID; gm = gm + 1) begin : g_mid
`ifndef SYNTH_KINTEX_ULTRASCALE
				(* keep = "true", dont_touch = "true" *)
`endif
				reg [1:0] flush_mid, flush_leaf;
`ifndef SYNTH_KINTEX_ULTRASCALE
				(* keep = "true", dont_touch = "true" *)
`endif
				reg lock_m, lock_oh_m, lock_m_rr, lock_m_la, lock_m_lb, lock_m_lc;
`ifndef SYNTH_KINTEX_ULTRASCALE
				(* keep = "true", dont_touch = "true" *)
`endif
				reg [3:0] owner_oh_m, owner_oh_mb;
`ifndef SYNTH_KINTEX_ULTRASCALE
				(* keep = "true", dont_touch = "true" *)
`endif
				reg rr_gt_01_q, rr_gt_02_q, rr_gt_03_q;
`ifndef SYNTH_KINTEX_ULTRASCALE
				(* keep = "true", dont_touch = "true" *)
`endif
				reg rr_gt_10_q, rr_gt_12_q, rr_gt_13_q;
`ifndef SYNTH_KINTEX_ULTRASCALE
				(* keep = "true", dont_touch = "true" *)
`endif
				reg rr_gt_20_q, rr_gt_21_q, rr_gt_23_q;
`ifndef SYNTH_KINTEX_ULTRASCALE
				(* keep = "true", dont_touch = "true" *)
`endif
				reg rr_gt_30_q, rr_gt_31_q, rr_gt_32_q;
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						flush_mid  <= 2'd0;
						flush_leaf <= 2'd0;
					end else begin
						flush_mid  <= {2{fl_mid_l[gl]}};
						flush_leaf <= {2{fl_leaf_l[gl]}};
					end
				end

				wire [3:0] sv_m = (gm == 0) ? sk_v_l : sk_vb_l;
				wire rdy_m      = (gm == 0) ? out_in_rdy_b : out_in_rdy_c;

				/* Direct pairwise priority+RR comparator + 1-hot leaf mux (<= 13 CMOS3 depth, <= 14 FF/gate FO) */
				wire nb_01 = !sv_m[0] || (rr_gt_01_q ? (p_l[1] && !p_l[0]) : (p_l[1] || !p_l[0]));
				wire nb_02 = !sv_m[0] || (rr_gt_02_q ? (p_l[2] && !p_l[0]) : (p_l[2] || !p_l[0]));
				wire nb_03 = !sv_m[0] || (rr_gt_03_q ? (p_l[3] && !p_l[0]) : (p_l[3] || !p_l[0]));
				wire nb_10 = !sv_m[1] || (rr_gt_10_q ? (p_l[0] && !p_l[1]) : (p_l[0] || !p_l[1]));
				wire nb_12 = !sv_m[1] || (rr_gt_12_q ? (p_l[2] && !p_l[1]) : (p_l[2] || !p_l[1]));
				wire nb_13 = !sv_m[1] || (rr_gt_13_q ? (p_l[3] && !p_l[1]) : (p_l[3] || !p_l[1]));
				wire nb_20 = !sv_m[2] || (rr_gt_20_q ? (p_l[0] && !p_l[2]) : (p_l[0] || !p_l[2]));
				wire nb_21 = !sv_m[2] || (rr_gt_21_q ? (p_l[1] && !p_l[2]) : (p_l[1] || !p_l[2]));
				wire nb_23 = !sv_m[2] || (rr_gt_23_q ? (p_l[3] && !p_l[2]) : (p_l[3] || !p_l[2]));
				wire nb_30 = !sv_m[3] || (rr_gt_30_q ? (p_l[0] && !p_l[3]) : (p_l[0] || !p_l[3]));
				wire nb_31 = !sv_m[3] || (rr_gt_31_q ? (p_l[1] && !p_l[3]) : (p_l[1] || !p_l[3]));
				wire nb_32 = !sv_m[3] || (rr_gt_32_q ? (p_l[2] && !p_l[3]) : (p_l[2] || !p_l[3]));

				wire [3:0] win_new_m = {
					sv_m[3] && nb_03 && nb_13 && nb_23,
					sv_m[2] && nb_02 && nb_12 && nb_32,
					sv_m[1] && nb_01 && nb_21 && nb_31,
					sv_m[0] && nb_10 && nb_20 && nb_30
				};
				wire [3:0] pick_oh_m  = lock_oh_m ? owner_oh_m  : win_new_m;
				wire [3:0] pick_oh_mb = lock_m_la ? owner_oh_mb : win_new_m;
				wire pick_v_m  = |((lock_m    ? owner_oh_m  : 4'b1111) & sv_m);
				wire pick_v_rr = |((lock_m_rr ? owner_oh_mb : 4'b1111) & sv_m);
				wire pick_v_la = |((lock_m_la ? owner_oh_mb : 4'b1111) & sv_m);
				wire pick_v_lb = |((lock_m_lb ? owner_oh_mb : 4'b1111) & sv_m);
				wire pick_v_lc = |((lock_m_lc ? owner_oh_mb : 4'b1111) & sv_m);
				wire new_l_m   = |(win_new_m & sk_last_l);
				wire own_l_m   = |(owner_oh_m & sk_last_l);
				wire pick_l_m  = lock_m ? own_l_m : new_l_m;
				wire fire_m    = pick_v_m  && rdy_m;
				wire fire_rr   = pick_v_rr && rdy_m;
				wire fire_la   = pick_v_la && rdy_m;
				wire fire_lb   = pick_v_lb && rdy_m;
				wire fire_lc   = pick_v_lc && rdy_m;
				wire next_lock_m = (!lock_m && fire_m) ? !new_l_m : (lock_m && !(fire_m && own_l_m));

				assign pick_valid_gm[gm] = pick_v_m;
				assign pick_last_gm[gm]  = pick_l_m;
				if (gm == 0) begin : g_ctl_out
					wire rdy_unl = !lock_oh_m && out_in_rdy_l;
					wire rdy_lck =  lock_oh_m && out_in_rdy_l;
					assign sk_r_l[0] = (rdy_lck && owner_oh_m[0]) || (rdy_unl && sv_m[0] && nb_10 && nb_20 && nb_30);
					assign sk_r_l[1] = (rdy_lck && owner_oh_m[1]) || (rdy_unl && sv_m[1] && nb_01 && nb_21 && nb_31);
					assign sk_r_l[2] = (rdy_lck && owner_oh_m[2]) || (rdy_unl && sv_m[2] && nb_02 && nb_12 && nb_32);
					assign sk_r_l[3] = (rdy_lck && owner_oh_m[3]) || (rdy_unl && sv_m[3] && nb_03 && nb_13 && nb_23);
				end

				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						lock_m      <= 1'b0;
						lock_oh_m   <= 1'b0;
						lock_m_rr   <= 1'b0;
						lock_m_la   <= 1'b0;
						lock_m_lb   <= 1'b0;
						lock_m_lc   <= 1'b0;
						owner_oh_m  <= 4'b0001;
						owner_oh_mb <= 4'b0001;
					end else if (flush_mid[0]) begin
						lock_m      <= 1'b0;
						lock_oh_m   <= 1'b0;
						lock_m_rr   <= 1'b0;
						lock_m_la   <= 1'b0;
						lock_m_lb   <= 1'b0;
						lock_m_lc   <= 1'b0;
						owner_oh_m  <= 4'b0001;
						owner_oh_mb <= 4'b0001;
					end else begin
						lock_m    <= next_lock_m;
						lock_oh_m <= next_lock_m;
						lock_m_rr <= next_lock_m;
						lock_m_la <= next_lock_m;
						lock_m_lb <= next_lock_m;
						lock_m_lc <= next_lock_m;
						if (fire_m && !lock_m) begin
							owner_oh_m  <= win_new_m;
							owner_oh_mb <= win_new_m;
						end
					end
				end

				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						rr_gt_01_q <= 1'b1; rr_gt_02_q <= 1'b1; rr_gt_03_q <= 1'b1;
						rr_gt_10_q <= 1'b0; rr_gt_12_q <= 1'b1; rr_gt_13_q <= 1'b1;
						rr_gt_20_q <= 1'b0; rr_gt_21_q <= 1'b0; rr_gt_23_q <= 1'b1;
						rr_gt_30_q <= 1'b0; rr_gt_31_q <= 1'b0; rr_gt_32_q <= 1'b0;
					end else if (flush_mid[1]) begin
						rr_gt_01_q <= 1'b1; rr_gt_02_q <= 1'b1; rr_gt_03_q <= 1'b1;
						rr_gt_10_q <= 1'b0; rr_gt_12_q <= 1'b1; rr_gt_13_q <= 1'b1;
						rr_gt_20_q <= 1'b0; rr_gt_21_q <= 1'b0; rr_gt_23_q <= 1'b1;
						rr_gt_30_q <= 1'b0; rr_gt_31_q <= 1'b0; rr_gt_32_q <= 1'b0;
					end else if (fire_rr && !lock_m_rr) begin
						rr_gt_01_q <= !pick_oh_m[0];
						rr_gt_02_q <= pick_oh_m[2] || pick_oh_m[3];
						rr_gt_03_q <= pick_oh_m[3];
						rr_gt_10_q <= pick_oh_m[0];
						rr_gt_12_q <= !pick_oh_m[1];
						rr_gt_13_q <= pick_oh_m[0] || pick_oh_m[3];
						rr_gt_20_q <= pick_oh_m[0] || pick_oh_m[1];
						rr_gt_21_q <= pick_oh_m[1];
						rr_gt_23_q <= !pick_oh_m[2];
						rr_gt_30_q <= !pick_oh_m[3];
						rr_gt_31_q <= pick_oh_m[1] || pick_oh_m[2];
						rr_gt_32_q <= pick_oh_m[2];
					end
				end

				for (gs = 0; gs < SL_PER_MID; gs = gs + 1) begin : g_leaf
					localparam integer S_IDX = gm * SL_PER_MID + gs;
					localparam integer SB0 = S_IDX * SL_W_L;
					localparam integer SBW = (SB0 + SL_W_L <= BW) ? SL_W_L : ((SB0 < BW) ? (BW - SB0) : 0);
					if (SBW > 0) begin : g_sact
`ifndef SYNTH_KINTEX_ULTRASCALE
						(* keep = "true", dont_touch = "true" *)
`endif
						reg lock_s;
`ifndef SYNTH_KINTEX_ULTRASCALE
						(* keep = "true", dont_touch = "true" *)
`endif
						reg [3:0] owner_oh_s;
						wire [3:0] pick_oh_s = lock_s ? owner_oh_s : win_new_m;
						wire fire_l   = (gs < 2) ? fire_la : ((gs < 4) ? fire_lb : fire_lc);
						wire fl_l     = flush_leaf[gs >= 3];
						wire own_l_s  = |(owner_oh_s & sk_last_l);
						wire next_lock_s = (!lock_s && fire_l) ? !new_l_m : (lock_s && !(fire_l && own_l_s));
						always @(posedge clk or negedge rst_n) begin
							if (!rst_n) begin
								lock_s     <= 1'b0;
								owner_oh_s <= 4'b0001;
							end else if (fl_l) begin
								lock_s     <= 1'b0;
								owner_oh_s <= 4'b0001;
							end else begin
								lock_s <= next_lock_s;
								if (fire_l && !lock_s)
									owner_oh_s <= win_new_m;
							end
						end
						assign mux_data_l[SB0 +: SBW] =
							({SBW{pick_oh_s[0]}} & sk_d0_l[SB0 +: SBW]) |
							({SBW{pick_oh_s[1]}} & sk_d1_l[SB0 +: SBW]) |
							({SBW{pick_oh_s[2]}} & sk_d2_l[SB0 +: SBW]) |
							({SBW{pick_oh_s[3]}} & sk_d3_l[SB0 +: SBW]);
					end
				end
			end

			atg_mc_skid #(.WIDTH(BW + 1), .RST_DATA(0)) u_out_skid (
				.clk(clk), .rst_n(rst_n), .flush(fl_out_q[gl]),
				.in_valid(pick_valid_gm[0]), .in_ready(out_in_rdy_l), .in_ready_b(out_in_rdy_b), .in_ready_c(out_in_rdy_c),
				.in_data({pick_last_gm[0], mux_data_l}),
				.out_valid(p_req_l_v[gl]), .out_valid_b(), .out_ready(p_req_ready),
				.out_data({p_req_l_last[gl], p_req_data[B0 +: BW]})
			);
			wire unused_lane = &{1'b0, pick_valid_gm[N_MID-1:1], pick_last_gm[N_MID-1:1]};
		end
	endgenerate

	wire [N_RLANES-1:0] p_rsp_l_rdy, pr_l_v, c0_rsp_l_v, c1_rsp_l_v, c2_rsp_l_v, c3_rsp_l_v;
	assign p_rsp_ready  = p_rsp_l_rdy[0];
	assign c0_rsp_valid = c0_rsp_l_v[0];
	assign c1_rsp_valid = c1_rsp_l_v[0];
	assign c2_rsp_valid = c2_rsp_l_v[0];
	assign c3_rsp_valid = c3_rsp_l_v[0];

	generate
		for (gl = 0; gl < N_RLANES; gl = gl + 1) begin : g_rsp_lane
			localparam integer R0 = gl * RLW;
			localparam integer RBW = (R0 + RLW <= RFW) ? RLW : ((R0 < RFW) ? (RFW - R0) : 1);
			if (RSP_BP != 0) begin : g_rsp_skid
				wire pr_r_l, cr_in_r0_l, cr_in_r1_l, cr_in_r2_l, cr_in_r3_l;
				wire [1:0] dst_l;
				wire [RBW-1:0] pr_d_l;

				atg_mc_skid #(.WIDTH(RBW + 2), .RST_DATA(0)) u_prsp_skid (
					.clk(clk), .rst_n(rst_n), .flush(fl_pr_q[gl]),
					.in_valid(p_rsp_valid), .in_ready(p_rsp_l_rdy[gl]), .in_ready_b(), .in_ready_c(),
					.in_data({p_rsp_data[RBIT +: 2], p_rsp_data[R0 +: RBW]}),
					.out_valid(pr_l_v[gl]), .out_valid_b(), .out_ready(pr_r_l),
					.out_data({dst_l, pr_d_l})
				);
				assign pr_r_l = (dst_l == 2'd0) ? cr_in_r0_l :
				               ((dst_l == 2'd1) ? cr_in_r1_l : ((dst_l == 2'd2) ? cr_in_r2_l : cr_in_r3_l));

				atg_mc_skid #(.WIDTH(RBW), .RST_DATA(0)) u_crsp0_skid (
					.clk(clk), .rst_n(rst_n), .flush(fl_cr0_q[gl]),
					.in_valid(pr_l_v[gl] && (dst_l == 2'd0)), .in_ready(cr_in_r0_l), .in_ready_b(), .in_ready_c(),
					.in_data(pr_d_l),
					.out_valid(c0_rsp_l_v[gl]), .out_valid_b(), .out_ready(c0_rsp_ready),
					.out_data(c0_rsp_data[R0 +: RBW])
				);
				atg_mc_skid #(.WIDTH(RBW), .RST_DATA(0)) u_crsp1_skid (
					.clk(clk), .rst_n(rst_n), .flush(fl_cr1_q[gl]),
					.in_valid(pr_l_v[gl] && (dst_l == 2'd1)), .in_ready(cr_in_r1_l), .in_ready_b(), .in_ready_c(),
					.in_data(pr_d_l),
					.out_valid(c1_rsp_l_v[gl]), .out_valid_b(), .out_ready(c1_rsp_ready),
					.out_data(c1_rsp_data[R0 +: RBW])
				);
				atg_mc_skid #(.WIDTH(RBW), .RST_DATA(0)) u_crsp2_skid (
					.clk(clk), .rst_n(rst_n), .flush(fl_cr2_q[gl]),
					.in_valid(pr_l_v[gl] && (dst_l == 2'd2)), .in_ready(cr_in_r2_l), .in_ready_b(), .in_ready_c(),
					.in_data(pr_d_l),
					.out_valid(c2_rsp_l_v[gl]), .out_valid_b(), .out_ready(c2_rsp_ready),
					.out_data(c2_rsp_data[R0 +: RBW])
				);
				atg_mc_skid #(.WIDTH(RBW), .RST_DATA(0)) u_crsp3_skid (
					.clk(clk), .rst_n(rst_n), .flush(fl_cr3_q[gl]),
					.in_valid(pr_l_v[gl] && (dst_l == 2'd3)), .in_ready(cr_in_r3_l), .in_ready_b(), .in_ready_c(),
					.in_data(pr_d_l),
					.out_valid(c3_rsp_l_v[gl]), .out_valid_b(), .out_ready(c3_rsp_ready),
					.out_data(c3_rsp_data[R0 +: RBW])
				);
			end else begin : g_rsp_nobp
				reg           pr_l_v_q, c0_rv_q, c1_rv_q, c2_rv_q, c3_rv_q;
				reg [1:0]     dst_l_q;
				reg [RBW-1:0] pr_d_l_q, c0_rd_q, c1_rd_q, c2_rd_q, c3_rd_q;
				assign p_rsp_l_rdy[gl]        = 1'b1;
				assign pr_l_v[gl]             = pr_l_v_q;
				assign c0_rsp_l_v[gl]         = c0_rv_q;
				assign c1_rsp_l_v[gl]         = c1_rv_q;
				assign c2_rsp_l_v[gl]         = c2_rv_q;
				assign c3_rsp_l_v[gl]         = c3_rv_q;
				assign c0_rsp_data[R0 +: RBW] = c0_rd_q;
				assign c1_rsp_data[R0 +: RBW] = c1_rd_q;
				assign c2_rsp_data[R0 +: RBW] = c2_rd_q;
				assign c3_rsp_data[R0 +: RBW] = c3_rd_q;
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						pr_l_v_q <= 1'b0;
						dst_l_q  <= 2'd0;
						c0_rv_q  <= 1'b0;
						c1_rv_q  <= 1'b0;
						c2_rv_q  <= 1'b0;
						c3_rv_q  <= 1'b0;
					end else begin
						pr_l_v_q <= fl_pr_q[gl] ? 1'b0 : p_rsp_valid;
						dst_l_q  <= p_rsp_data[RBIT +: 2];
						c0_rv_q  <= !fl_cr0_q[gl] && pr_l_v_q && (dst_l_q == 2'd0);
						c1_rv_q  <= !fl_cr1_q[gl] && pr_l_v_q && (dst_l_q == 2'd1);
						c2_rv_q  <= !fl_cr2_q[gl] && pr_l_v_q && (dst_l_q == 2'd2);
						c3_rv_q  <= !fl_cr3_q[gl] && pr_l_v_q && (dst_l_q == 2'd3);
					end
				end
				always @(posedge clk) begin
					pr_d_l_q <= p_rsp_data[R0 +: RBW];
					c0_rd_q  <= pr_d_l_q;
					c1_rd_q  <= pr_d_l_q;
					c2_rd_q  <= pr_d_l_q;
					c3_rd_q  <= pr_d_l_q;
				end
				wire unused_nobp = &{1'b0, c0_rsp_ready, c1_rsp_ready, c2_rsp_ready, c3_rsp_ready};
			end
		end
	endgenerate

	assign rsp_idle = !pr_l_v[0] && !c0_rsp_l_v[0] && !c1_rsp_l_v[0] && !c2_rsp_l_v[0] && !c3_rsp_l_v[0];
	wire unused_rt4 = &{1'b0, c0_l_rdy, c1_l_rdy, c2_l_rdy, c3_l_rdy, p_req_l_v, p_req_l_last,
		p_rsp_l_rdy, pr_l_v, c0_rsp_l_v, c1_rsp_l_v, c2_rsp_l_v, c3_rsp_l_v};
endmodule

`default_nettype wire
