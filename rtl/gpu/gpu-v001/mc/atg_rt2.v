/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rt2: 2-way pipelined NoC router with strict flop-to-flop boundaries.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rt2 #(
	parameter FW = 512,
	parameter RFW = 534,
	parameter RBIT = 10,
	parameter RSP_BP = 1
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
	localparam integer N_LANES = 7;
	localparam integer LW = (FW + N_LANES - 1) / N_LANES;
	localparam integer N_MID = 4;
	localparam integer SL_PER_MID = 4;
	localparam integer N_LEAVES = N_MID * SL_PER_MID;
	localparam integer N_RLANES = 7;
	localparam integer RLW = (RFW + N_RLANES - 1) / N_RLANES;

	/* Flush distribution tree (PORT_IN flush FO = 10, per-skid/group FF FO <= 16) */
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [9:0]          flush_q0;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_LANES-1:0]  fl_c0_q, fl_c1_q, fl_out_q;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_RLANES-1:0] fl_pr_q, fl_cr0_q, fl_cr1_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			flush_q0 <= 10'd0;
			fl_c0_q  <= {N_LANES{1'b0}};
			fl_c1_q  <= {N_LANES{1'b0}};
			fl_out_q <= {N_LANES{1'b0}};
			fl_pr_q  <= {N_RLANES{1'b0}};
			fl_cr0_q <= {N_RLANES{1'b0}};
			fl_cr1_q <= {N_RLANES{1'b0}};
		end else begin
			flush_q0 <= {10{flush}};
			fl_c0_q  <= {N_LANES{flush_q0[0]}};
			fl_c1_q  <= {N_LANES{flush_q0[1]}};
			fl_out_q <= {N_LANES{flush_q0[2]}};
			fl_pr_q  <= {N_RLANES{flush_q0[3]}};
			fl_cr0_q <= {N_RLANES{flush_q0[4]}};
			fl_cr1_q <= {N_RLANES{flush_q0[5]}};
		end
	end

	wire [N_LANES-1:0] c0_l_rdy, c1_l_rdy, p_req_l_v, p_req_l_last;
	assign c0_req_ready = c0_l_rdy[0];
	assign c1_req_ready = c1_l_rdy[0];
	assign p_req_valid  = p_req_l_v[0];
	assign p_req_last   = p_req_l_last[0];

	genvar gl, gm, gs;
	generate
		for (gl = 0; gl < N_LANES; gl = gl + 1) begin : g_req_lane
			localparam integer B0 = gl * LW;
			localparam integer BW = (B0 + LW <= FW) ? LW : ((B0 < FW) ? (FW - B0) : 1);
			localparam integer SL_W_L = (BW + N_LEAVES - 1) / N_LEAVES;
			localparam integer SK_W = BW + 2;

			wire [1:0] sk_v_l, sk_r_l, sk_last_l;
			wire p0_l, p1_l;
			wire [BW-1:0] sk_d0_l, sk_d1_l;

			atg_mc_skid #(.WIDTH(SK_W), .RST_DATA(0)) u_c0_skid (
				.clk(clk), .rst_n(rst_n), .flush(fl_c0_q[gl]),
				.in_valid(c0_req_valid), .in_ready(c0_l_rdy[gl]), .in_ready_b(), .in_ready_c(),
				.in_data({c0_req_last, c0_req_data[0], c0_req_data[B0 +: BW]}),
				.out_valid(sk_v_l[0]), .out_valid_b(), .out_ready(sk_r_l[0]),
				.out_data({sk_last_l[0], p0_l, sk_d0_l})
			);
			atg_mc_skid #(.WIDTH(SK_W), .RST_DATA(0)) u_c1_skid (
				.clk(clk), .rst_n(rst_n), .flush(fl_c1_q[gl]),
				.in_valid(c1_req_valid), .in_ready(c1_l_rdy[gl]), .in_ready_b(), .in_ready_c(),
				.in_data({c1_req_last, c1_req_data[0], c1_req_data[B0 +: BW]}),
				.out_valid(sk_v_l[1]), .out_valid_b(), .out_ready(sk_r_l[1]),
				.out_data({sk_last_l[1], p1_l, sk_d1_l})
			);

			wire out_in_rdy_l;
			wire [N_MID-1:0] pick_valid_gm, pick_last_gm;
			wire [BW-1:0] mux_data_l;

			for (gm = 0; gm < N_MID; gm = gm + 1) begin : g_mid
`ifndef SYNTH_KINTEX_ULTRASCALE
				(* keep = "true", dont_touch = "true" *)
`endif
				reg flush_mid, flush_leaf;
`ifndef SYNTH_KINTEX_ULTRASCALE
				(* keep = "true", dont_touch = "true" *)
`endif
				reg lock_m, owner_m, last_won_m;
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						flush_mid  <= 1'b0;
						flush_leaf <= 1'b0;
					end else begin
						flush_mid  <= flush_q0[(gl < 4) ? 6 : 7];
						flush_leaf <= flush_q0[(gl < 4) ? 8 : 9];
					end
				end

				wire both_m      = sk_v_l[0] && sk_v_l[1];
				wire pick_free_m = both_m ? ((p0_l != p1_l) ? p1_l : !last_won_m) : sk_v_l[1];
				wire pick_m      = lock_m ? owner_m : pick_free_m;
				wire pick_v_m    = lock_m ? (owner_m ? sk_v_l[1] : sk_v_l[0]) : (sk_v_l[0] || sk_v_l[1]);
				wire pick_l_m    = pick_m ? sk_last_l[1] : sk_last_l[0];
				wire fire_m      = pick_v_m && out_in_rdy_l;
				assign pick_valid_gm[gm] = pick_v_m;
				assign pick_last_gm[gm]  = pick_l_m;
				if (gm == 0) begin : g_ctl_out
					assign sk_r_l[0] = out_in_rdy_l && !pick_m;
					assign sk_r_l[1] = out_in_rdy_l && pick_m;
				end

				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						lock_m     <= 1'b0;
						owner_m    <= 1'b0;
						last_won_m <= 1'b1;
					end else if (flush_mid) begin
						lock_m     <= 1'b0;
						owner_m    <= 1'b0;
						last_won_m <= 1'b1;
					end else if (fire_m) begin
						if (!lock_m)
							last_won_m <= pick_m;
						if (pick_l_m) begin
							lock_m <= 1'b0;
						end else begin
							lock_m  <= 1'b1;
							owner_m <= pick_m;
						end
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
						reg lock_s, owner_s;
						wire pick_s = lock_s ? owner_s : pick_m;
						always @(posedge clk or negedge rst_n) begin
							if (!rst_n) begin
								lock_s  <= 1'b0;
								owner_s <= 1'b0;
							end else if (flush_leaf) begin
								lock_s  <= 1'b0;
								owner_s <= 1'b0;
							end else if (fire_m) begin
								if (pick_l_m) begin
									lock_s <= 1'b0;
								end else begin
									lock_s  <= 1'b1;
									owner_s <= pick_m;
								end
							end
						end
						assign mux_data_l[SB0 +: SBW] = pick_s ? sk_d1_l[SB0 +: SBW] : sk_d0_l[SB0 +: SBW];
					end
				end
			end

			atg_mc_skid #(.WIDTH(BW + 1), .RST_DATA(0)) u_out_skid (
				.clk(clk), .rst_n(rst_n), .flush(fl_out_q[gl]),
				.in_valid(pick_valid_gm[0]), .in_ready(out_in_rdy_l), .in_ready_b(), .in_ready_c(),
				.in_data({pick_last_gm[0], mux_data_l}),
				.out_valid(p_req_l_v[gl]), .out_valid_b(), .out_ready(p_req_ready),
				.out_data({p_req_l_last[gl], p_req_data[B0 +: BW]})
			);
			wire unused_lane = &{1'b0, pick_valid_gm[N_MID-1:1], pick_last_gm[N_MID-1:1]};
		end
	endgenerate

	wire [N_RLANES-1:0] p_rsp_l_rdy, pr_l_v, c0_rsp_l_v, c1_rsp_l_v;
	assign p_rsp_ready  = p_rsp_l_rdy[0];
	assign c0_rsp_valid = c0_rsp_l_v[0];
	assign c1_rsp_valid = c1_rsp_l_v[0];

	generate
		for (gl = 0; gl < N_RLANES; gl = gl + 1) begin : g_rsp_lane
			localparam integer R0 = gl * RLW;
			localparam integer RBW = (R0 + RLW <= RFW) ? RLW : ((R0 < RFW) ? (RFW - R0) : 1);
			if (RSP_BP != 0) begin : g_rsp_skid
				wire pr_r_l, dst_l, cr_in_r0_l, cr_in_r1_l;
				wire [RBW-1:0] pr_d_l;

				atg_mc_skid #(.WIDTH(RBW + 1), .RST_DATA(0)) u_prsp_skid (
					.clk(clk), .rst_n(rst_n), .flush(fl_pr_q[gl]),
					.in_valid(p_rsp_valid), .in_ready(p_rsp_l_rdy[gl]), .in_ready_b(), .in_ready_c(),
					.in_data({p_rsp_data[RBIT], p_rsp_data[R0 +: RBW]}),
					.out_valid(pr_l_v[gl]), .out_valid_b(), .out_ready(pr_r_l),
					.out_data({dst_l, pr_d_l})
				);
				assign pr_r_l = dst_l ? cr_in_r1_l : cr_in_r0_l;

				atg_mc_skid #(.WIDTH(RBW), .RST_DATA(0)) u_crsp0_skid (
					.clk(clk), .rst_n(rst_n), .flush(fl_cr0_q[gl]),
					.in_valid(pr_l_v[gl] && !dst_l), .in_ready(cr_in_r0_l), .in_ready_b(), .in_ready_c(),
					.in_data(pr_d_l),
					.out_valid(c0_rsp_l_v[gl]), .out_valid_b(), .out_ready(c0_rsp_ready),
					.out_data(c0_rsp_data[R0 +: RBW])
				);
				atg_mc_skid #(.WIDTH(RBW), .RST_DATA(0)) u_crsp1_skid (
					.clk(clk), .rst_n(rst_n), .flush(fl_cr1_q[gl]),
					.in_valid(pr_l_v[gl] && dst_l), .in_ready(cr_in_r1_l), .in_ready_b(), .in_ready_c(),
					.in_data(pr_d_l),
					.out_valid(c1_rsp_l_v[gl]), .out_valid_b(), .out_ready(c1_rsp_ready),
					.out_data(c1_rsp_data[R0 +: RBW])
				);
			end else begin : g_rsp_nobp
				reg           pr_l_v_q, dst_l_q, c0_rv_q, c1_rv_q;
				reg [RBW-1:0] pr_d_l_q, c0_rd_q, c1_rd_q;
				assign p_rsp_l_rdy[gl]         = 1'b1;
				assign pr_l_v[gl]              = pr_l_v_q;
				assign c0_rsp_l_v[gl]          = c0_rv_q;
				assign c1_rsp_l_v[gl]          = c1_rv_q;
				assign c0_rsp_data[R0 +: RBW]  = c0_rd_q;
				assign c1_rsp_data[R0 +: RBW]  = c1_rd_q;
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						pr_l_v_q <= 1'b0;
						dst_l_q  <= 1'b0;
						c0_rv_q  <= 1'b0;
						c1_rv_q  <= 1'b0;
					end else begin
						pr_l_v_q <= fl_pr_q[gl] ? 1'b0 : p_rsp_valid;
						dst_l_q  <= p_rsp_data[RBIT];
						c0_rv_q  <= !fl_cr0_q[gl] && pr_l_v_q && !dst_l_q;
						c1_rv_q  <= !fl_cr1_q[gl] && pr_l_v_q &&  dst_l_q;
					end
				end
				always @(posedge clk) begin
					pr_d_l_q <= p_rsp_data[R0 +: RBW];
					c0_rd_q  <= pr_d_l_q;
					c1_rd_q  <= pr_d_l_q;
				end
				wire unused_nobp = &{1'b0, c0_rsp_ready, c1_rsp_ready};
			end
		end
	endgenerate

	assign rsp_idle = !pr_l_v[0] && !c0_rsp_l_v[0] && !c1_rsp_l_v[0];
	wire unused_rt2 = &{1'b0, c0_l_rdy, c1_l_rdy, p_req_l_v, p_req_l_last,
		p_rsp_l_rdy, pr_l_v, c0_rsp_l_v, c1_rsp_l_v};
endmodule

`default_nettype wire
