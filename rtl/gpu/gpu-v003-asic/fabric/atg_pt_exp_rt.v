/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_pt_exp_rt: K-way pipelined stream router for shared Spine PT exports.
 *
 * Multiplexes single-beat PT export writes and serialized vertex warp-end
 * (wc_end) markers from K SUs/subtrees toward the single shared Spine
 * atg_su_pt instance (Option I, docs/noc_and_mmu_architecture.md §6.1).
 * Uses strict flop-to-flop am_skid boundaries on every child and parent port.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_pt_exp_rt #(
	parameter K = 4,
	parameter W = 277
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,

	input wire [K-1:0] c_valid,
	output wire [K-1:0] c_ready,
	input wire [K*W-1:0] c_data,

	output wire p_valid,
	input wire p_ready,
	output wire [W-1:0] p_data
);
	localparam KW = (K > 2) ? 2 : 1;

	(* keep = "true", equivalent_register_removal = "no" *) reg [K+2:0] rst_n_b;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rst_n_b <= {(K+3){1'b0}};
		else
			rst_n_b <= {(K+3){1'b1}};
	end

	wire [K-1:0] sk_v, sk_r;
	wire [K*W-1:0] sk_d_flat;

	genvar gk;
	generate
		for (gk = 0; gk < K; gk = gk + 1) begin : g_sk
			atg_ex_rt_skid #(.WIDTH(W), .SL_S(7)) u_sk (
				.clk(clk), .rst_n(rst_n_b[gk]), .flush(sess_abort),
				.in_valid(c_valid[gk]), .in_ready(c_ready[gk]),
				.in_data(c_data[gk*W +: W]),
				.out_valid(sk_v[gk]), .out_ready(sk_r[gk]),
				.out_data(sk_d_flat[gk*W +: W])
			);
		end
	endgenerate

	/* 2-stage registered grant fanout tree (<= 11 cmos3, fo <= 16) */
	reg [K-1:0] rr_ge_r;
	wire [K-1:0] cand_hi = sk_v & rr_ge_r;
	wire [K-1:0] win_lo_1h, win_hi_1h;
	assign win_lo_1h[0] = sk_v[0];
	assign win_hi_1h[0] = cand_hi[0];
	generate
		for (gk = 1; gk < K; gk = gk + 1) begin : g_pt_pe
			assign win_lo_1h[gk] = sk_v[gk]     && !(|sk_v[gk-1:0]);
			assign win_hi_1h[gk] = cand_hi[gk]  && !(|cand_hi[gk-1:0]);
		end
	endgenerate
	wire         any_cand      = |sk_v;
	wire         any_hi        = |cand_hi;
	wire [K-1:0] next_grant_oh = any_hi ? win_hi_1h : win_lo_1h;

	reg          g1_v_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] g1_v_rep;
	reg          grant_v_r;
	reg [K-1:0]  g1_oh_r, grant_oh_r;

	wire [K-1:0] cur_rr_ge;
	assign cur_rr_ge[0] = grant_oh_r[K - 1];
	generate
		for (gk = 1; gk < K; gk = gk + 1) begin : g_pt_nrr
			assign cur_rr_ge[gk] = grant_oh_r[K - 1] || (|grant_oh_r[gk-1:0]);
		end
	endgenerate

	wire pick_valid = grant_v_r && (|(grant_oh_r & sk_v));
	wire out_in_ready;
	wire fire = pick_valid && out_in_ready;

	generate
		for (gk = 0; gk < K; gk = gk + 1) begin : g_rdy
			assign sk_r[gk] = out_in_ready && grant_v_r && grant_oh_r[gk];
		end
	endgenerate

	localparam integer SL_W = 12;
	localparam integer N_SL = (W + SL_W - 1) / SL_W;
	localparam integer N_TOP = (N_SL + 11) / 12;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_TOP*K-1:0] g1_oh_top;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_SL*K-1:0] grant_oh_rep;
	wire [W-1:0] mux_data;
	genvar gs;
	generate
		for (gs = 0; gs < N_SL; gs = gs + 1) begin : g_mux
			localparam integer B0 = gs * SL_W;
			localparam integer BW = (B0 + SL_W <= W) ? SL_W : (W - B0);
			wire [K-1:0] sel_oh_sl = grant_oh_rep[gs*K +: K];
			reg [BW-1:0] sl_v;
			integer mi;
			always @(*) begin
				sl_v = {BW{1'b0}};
				for (mi = 0; mi < K; mi = mi + 1)
					if (sel_oh_sl[mi])
						sl_v = sl_v | sk_d_flat[mi*W + B0 +: BW];
			end
			assign mux_data[B0 +: BW] = sl_v;
		end
	endgenerate

	integer gmr, gsr;
	always @(posedge clk) begin
		for (gsr = 0; gsr < N_SL; gsr = gsr + 1)
			grant_oh_rep[gsr*K +: K] <= g1_oh_top[(gsr / 12)*K +: K];
		for (gmr = 0; gmr < N_TOP; gmr = gmr + 1)
			if (!g1_v_rep[gmr % 4])
				g1_oh_top[gmr*K +: K] <= next_grant_oh;
	end

	always @(posedge clk or negedge rst_n_b[K]) begin
		if (!rst_n_b[K]) begin
			g1_v_r   <= 1'b0;
			g1_v_rep <= 4'd0;
			g1_oh_r  <= {K{1'b0}};
		end else if (sess_abort) begin
			g1_v_r   <= 1'b0;
			g1_v_rep <= 4'd0;
			g1_oh_r  <= {K{1'b0}};
		end else begin
			if (!g1_v_r) begin
				g1_v_r   <= any_cand;
				g1_v_rep <= {4{any_cand}};
				g1_oh_r  <= next_grant_oh;
			end else if (grant_v_r && fire) begin
				g1_v_r   <= 1'b0;
				g1_v_rep <= 4'd0;
			end
		end
	end

	always @(posedge clk or negedge rst_n_b[K+1]) begin
		if (!rst_n_b[K+1]) begin
			grant_v_r  <= 1'b0;
			grant_oh_r <= {K{1'b0}};
			rr_ge_r    <= {K{1'b1}};
		end else if (sess_abort) begin
			grant_v_r  <= 1'b0;
			grant_oh_r <= {K{1'b0}};
			rr_ge_r    <= {K{1'b1}};
		end else begin
			grant_oh_r <= g1_oh_r;
			if (g1_v_r && !grant_v_r) begin
				grant_v_r <= 1'b1;
			end else if (grant_v_r && fire) begin
				grant_v_r <= 1'b0;
				rr_ge_r   <= cur_rr_ge;
			end
		end
	end
	wire unused_kw = (KW != 0);

	atg_ex_rt_skid #(.WIDTH(W), .SL_S(7)) u_out_sk (
		.clk(clk), .rst_n(rst_n_b[K+2]), .flush(sess_abort),
		.in_valid(pick_valid), .in_ready(out_in_ready),
		.in_data(mux_data),
		.out_valid(p_valid), .out_ready(p_ready),
		.out_data(p_data)
	);
endmodule

`default_nettype wire
