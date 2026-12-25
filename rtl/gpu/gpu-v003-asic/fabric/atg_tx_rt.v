/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tx_rt: K-way pipelined router connecting SUs to the shared spine TU.
 *
 * Multi-flit texture requests lock per child until tx_last passes.
 * Injects child index [KW-1:0] into p_tx_tag[TBIT +: KW] (at most 7 bits total
 * across all stages for 128 SUs -> leaves low tag bits [8:0] untouched).
 * Return flits (tr_*) are routed back via p_tr_tag[TBIT +: KW] through
 * flop-to-flop am_skid boundaries on both request and response paths.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tx_rt #(
	parameter K = 4,
	parameter TBIT = 14
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,

	/* Child SU texture ports (packed, child 0 in low bits) */
	input wire [K-1:0] c_tx_valid,
	output wire [K-1:0] c_tx_ready,
	input wire [K*8-1:0] c_tx_op,
	input wire [K*16-1:0] c_tx_slot,
	input wire [K*16-1:0] c_tx_samp_slot,
	input wire [K-1:0] c_tx_vs,
	input wire [K-1:0] c_tx_cs,
	input wire [K*4-1:0] c_tx_mask,
	input wire [K*640-1:0] c_tx_coord,
	input wire [K*12-1:0] c_tx_off,
	input wire [K*16-1:0] c_tx_tag,
	input wire [K-1:0] c_tx_last,

	output wire [K-1:0] c_tr_valid,
	input wire [K-1:0] c_tr_ready,
	output wire [K*16-1:0] c_tr_tag,
	output wire [K*512-1:0] c_tr_data,
	output wire [K-1:0] c_tr_last,

	/* Parent port toward Spine TU */
	output wire p_tx_valid,
	input wire p_tx_ready,
	output wire [7:0] p_tx_op,
	output wire [15:0] p_tx_slot,
	output wire [15:0] p_tx_samp_slot,
	output wire p_tx_vs,
	output wire p_tx_cs,
	output wire [3:0] p_tx_mask,
	output wire [639:0] p_tx_coord,
	output wire [11:0] p_tx_off,
	output wire [15:0] p_tx_tag,
	output wire p_tx_last,

	input wire p_tr_valid,
	output wire p_tr_ready,
	input wire [15:0] p_tr_tag,
	input wire [511:0] p_tr_data,
	input wire p_tr_last
);
	localparam KW    = (K > 2) ? 2 : 1;
	localparam TX_W  = 8 + 16 + 16 + 1 + 1 + 4 + 640 + 12 + 16 + 1; /* 715 bits */
	localparam TR_W  = 16 + 512 + 1;                          /* 529 bits */

	localparam integer SL_W = 4;
	localparam integer N_SL = (TX_W + SL_W - 1) / SL_W; /* 179 slices of <= 4b */
	localparam integer N_TOP = (N_SL + 11) / 12;         /* 15 top copies */

	/* Reset fanout tree (FO <= 16) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [2*K+4:0] rst_n_b;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rst_n_b <= {(2*K+5){1'b0}};
		else
			rst_n_b <= {(2*K+5){1'b1}};
	end

	wire [K-1:0]       sk_v, sk_r, sk_last;
	wire [K*TX_W-1:0]  sk_d_flat;

	genvar gk;
	generate
		for (gk = 0; gk < K; gk = gk + 1) begin : g_tx_sk
			wire [15:0] raw_tag = c_tx_tag[gk*16 +: 16];
			wire [15:0] stamped_tag;
			if (TBIT == 15) begin : g_topbit
				assign stamped_tag = {gk[0], raw_tag[14:0]};
			end else if (TBIT + KW == 16) begin : g_hi
				assign stamped_tag = {gk[KW-1:0], raw_tag[TBIT-1:0]};
			end else begin : g_mid
				assign stamped_tag = {raw_tag[15:TBIT+KW], gk[KW-1:0], raw_tag[TBIT-1:0]};
			end
			wire [TX_W-1:0] in_vec = {
				c_tx_op[gk*8 +: 8],
				c_tx_slot[gk*16 +: 16],
				c_tx_samp_slot[gk*16 +: 16],
				c_tx_vs[gk],
				c_tx_cs[gk],
				c_tx_mask[gk*4 +: 4],
				c_tx_coord[gk*640 +: 640],
				c_tx_off[gk*12 +: 12],
				stamped_tag,
				c_tx_last[gk]
			};
			atg_ex_rt_skid #(.WIDTH(TX_W), .SL_S(7)) u_tx_sk (
				.clk(clk), .rst_n(rst_n_b[gk]), .flush(sess_abort),
				.in_valid(c_tx_valid[gk]), .in_ready(c_tx_ready[gk]),
				.in_data(in_vec),
				.out_valid(sk_v[gk]), .out_ready(sk_r[gk]),
				.out_data(sk_d_flat[gk*TX_W +: TX_W])
			);
			assign sk_last[gk] = sk_d_flat[gk*TX_W];
		end
	endgenerate

	reg          g1_v_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] g1_v_rep;
	reg          grant_v_r;
	reg [K-1:0]  g1_oh_r, grant_oh_r;
	reg [K-1:0]  rr_ge_r;

	wire [K-1:0] cand_hi = sk_v & rr_ge_r;
	wire [K-1:0] next_grant_oh;
	wire         any_cand = |sk_v;
	generate
		if (K == 4) begin : g_tx_rr4
			assign next_grant_oh[0] = sk_v[0] && (rr_ge_r[0] || (!cand_hi[1] && !cand_hi[2] && !cand_hi[3]));
			assign next_grant_oh[1] = sk_v[1] && ((rr_ge_r[1] && !cand_hi[0]) || (!sk_v[0] && !cand_hi[2] && !cand_hi[3]));
			assign next_grant_oh[2] = sk_v[2] && ((rr_ge_r[2] && !cand_hi[0] && !cand_hi[1]) || (!sk_v[0] && !sk_v[1] && !cand_hi[3]));
			assign next_grant_oh[3] = sk_v[3] && (rr_ge_r[3] ? (!cand_hi[0] && !cand_hi[1] && !cand_hi[2]) : (!sk_v[0] && !sk_v[1] && !sk_v[2]));
		end else begin : g_tx_rrk
			wire [K-1:0] win_lo_1h, win_hi_1h;
			assign win_lo_1h[0] = sk_v[0];
			assign win_hi_1h[0] = cand_hi[0];
			for (gk = 1; gk < K; gk = gk + 1) begin : g_tx_pe
				assign win_lo_1h[gk] = sk_v[gk]    && !(|sk_v[gk-1:0]);
				assign win_hi_1h[gk] = cand_hi[gk] && !(|cand_hi[gk-1:0]);
			end
			assign next_grant_oh = (|cand_hi) ? win_hi_1h : win_lo_1h;
		end
	endgenerate

	wire [K-1:0] cur_rr_ge;
	assign cur_rr_ge[0] = grant_oh_r[K - 1];
	generate
		for (gk = 1; gk < K; gk = gk + 1) begin : g_tx_nrr
			assign cur_rr_ge[gk] = grant_oh_r[K - 1] || (|grant_oh_r[gk-1:0]);
		end
	endgenerate

	wire pick_valid = grant_v_r && (|(grant_oh_r & sk_v));
	wire pick_last  = |(grant_oh_r & sk_last);
	wire out_in_ready;
	wire fire = pick_valid && out_in_ready;

	generate
		for (gk = 0; gk < K; gk = gk + 1) begin : g_tx_rdy
			assign sk_r[gk] = out_in_ready && grant_v_r && grant_oh_r[gk];
		end
	endgenerate

	(* keep = "true", equivalent_register_removal = "no" *) reg [N_TOP*K-1:0] g1_oh_top;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_SL*K-1:0]  grant_oh_rep;
	wire [TX_W-1:0] mux_tx;
	genvar gsl;
	generate
		for (gsl = 0; gsl < N_SL; gsl = gsl + 1) begin : g_tx_mux
			localparam integer B0 = gsl * SL_W;
			localparam integer BW = (B0 + SL_W <= TX_W) ? SL_W : (TX_W - B0);
			wire [K-1:0] sel_oh_sl = grant_oh_rep[gsl*K +: K];
			reg [BW-1:0] sl_v;
			integer mi;
			always @(*) begin
				sl_v = {BW{1'b0}};
				for (mi = 0; mi < K; mi = mi + 1)
					if (sel_oh_sl[mi])
						sl_v = sl_v | sk_d_flat[mi*TX_W + B0 +: BW];
			end
			assign mux_tx[B0 +: BW] = sl_v;
		end
	endgenerate

	integer gm_r, gs_r;
	always @(posedge clk) begin
		for (gs_r = 0; gs_r < N_SL; gs_r = gs_r + 1)
			grant_oh_rep[gs_r*K +: K] <= g1_oh_top[(gs_r / 12)*K +: K];
		for (gm_r = 0; gm_r < N_TOP; gm_r = gm_r + 1)
			if (!g1_v_rep[gm_r % 16])
				g1_oh_top[gm_r*K +: K] <= next_grant_oh;
	end

	always @(posedge clk or negedge rst_n_b[2*K+2]) begin
		if (!rst_n_b[2*K+2]) begin
			g1_v_r  <= 1'b0;
			g1_oh_r <= {K{1'b0}};
		end else if (sess_abort) begin
			g1_v_r  <= 1'b0;
			g1_oh_r <= {K{1'b0}};
		end else begin
			if (!g1_v_r) begin
				g1_v_r  <= any_cand;
				g1_oh_r <= next_grant_oh;
			end else if (grant_v_r && fire && pick_last) begin
				g1_v_r  <= 1'b0;
			end
		end
	end

	(* keep = "true", equivalent_register_removal = "no" *) reg g1_v_rep_ctl_lo, g1_v_rep_ctl_hi;
	always @(posedge clk or negedge rst_n_b[2*K+2]) begin
		if (!rst_n_b[2*K+2]) begin
			g1_v_rep_ctl_lo <= 1'b0;
			g1_v_rep_ctl_hi <= 1'b0;
		end else if (sess_abort) begin
			g1_v_rep_ctl_lo <= 1'b0;
			g1_v_rep_ctl_hi <= 1'b0;
		end else begin
			if (!g1_v_rep_ctl_lo)
				g1_v_rep_ctl_lo <= any_cand;
			else if (grant_v_r && fire && pick_last)
				g1_v_rep_ctl_lo <= 1'b0;
			if (!g1_v_rep_ctl_hi)
				g1_v_rep_ctl_hi <= any_cand;
			else if (grant_v_r && fire && pick_last)
				g1_v_rep_ctl_hi <= 1'b0;
		end
	end

	always @(posedge clk or negedge rst_n_b[2*K+4]) begin
		if (!rst_n_b[2*K+4]) begin
			g1_v_rep <= 16'd0;
		end else if (sess_abort) begin
			g1_v_rep <= 16'd0;
		end else begin
			if (!g1_v_rep_ctl_lo)
				g1_v_rep[7:0] <= {8{any_cand}};
			else if (grant_v_r && fire && pick_last)
				g1_v_rep[7:0] <= 8'd0;
			if (!g1_v_rep_ctl_hi)
				g1_v_rep[15:8] <= {8{any_cand}};
			else if (grant_v_r && fire && pick_last)
				g1_v_rep[15:8] <= 8'd0;
		end
	end

	always @(posedge clk or negedge rst_n_b[2*K+3]) begin
		if (!rst_n_b[2*K+3]) begin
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
			end else if (grant_v_r && fire && pick_last) begin
				grant_v_r <= 1'b0;
				rr_ge_r   <= cur_rr_ge;
			end
		end
	end

	atg_ex_rt_skid #(.WIDTH(TX_W), .SL_S(7)) u_tx_out_sk (
		.clk(clk), .rst_n(rst_n_b[2*K]), .flush(sess_abort),
		.in_valid(pick_valid), .in_ready(out_in_ready),
		.in_data(mux_tx),
		.out_valid(p_tx_valid), .out_ready(p_tx_ready),
		.out_data({p_tx_op, p_tx_slot, p_tx_samp_slot, p_tx_vs, p_tx_cs, p_tx_mask,
		           p_tx_coord, p_tx_off, p_tx_tag, p_tx_last})
	);

	/* Return channel (TU -> SU) */
	wire pr_v, pr_r;
	wire [TR_W-1:0] pr_d;

	atg_ex_rt_skid #(.WIDTH(TR_W), .SL_S(10)) u_tr_in_sk (
		.clk(clk), .rst_n(rst_n_b[2*K+1]), .flush(sess_abort),
		.in_valid(p_tr_valid), .in_ready(p_tr_ready),
		.in_data({p_tr_tag, p_tr_data, p_tr_last}),
		.out_valid(pr_v), .out_ready(pr_r),
		.out_data(pr_d)
	);

	wire [15:0] tr_tag_dec = pr_d[TR_W-1 -: 16];
	wire [KW-1:0] dst = tr_tag_dec[TBIT +: KW];
	wire [K-1:0] cr_in_r;
	assign pr_r = cr_in_r[dst];

	generate
		for (gk = 0; gk < K; gk = gk + 1) begin : g_tr_sk
			wire [TR_W-1:0] c_out;
			atg_ex_rt_skid #(.WIDTH(TR_W), .SL_S(10)) u_tr_out_sk (
				.clk(clk), .rst_n(rst_n_b[K+gk]), .flush(sess_abort),
				.in_valid(pr_v && (dst == gk[KW-1:0])), .in_ready(cr_in_r[gk]),
				.in_data(pr_d),
				.out_valid(c_tr_valid[gk]), .out_ready(c_tr_ready[gk]),
				.out_data(c_out)
			);
			assign c_tr_tag[gk*16 +: 16]    = c_out[TR_W-1 -: 16];
			assign c_tr_data[gk*512 +: 512] = c_out[512:1];
			assign c_tr_last[gk]            = c_out[0];
		end
	endgenerate

	wire unused_ok = &{1'b0, tr_tag_dec};
endmodule

/* Fanout-bounded skid exposing per-slice out_valid_sl / in_ready_sl (fo <= 15). */
module atg_tx_rt_skid #(
	parameter WIDTH = 690,
	parameter SL_W  = 12
) (
	input wire clk,
	input wire rst_n,
	input wire flush,
	input wire in_valid,
	output wire in_ready,
	input wire [WIDTH-1:0] in_data,
	output wire out_valid,
	input wire out_ready,
	output wire [WIDTH-1:0] out_data,
	output wire [(WIDTH+SL_W-1)/SL_W - 1 : 0] out_valid_sl,
	output wire [(WIDTH+SL_W-1)/SL_W - 1 : 0] in_ready_sl
);
	localparam integer SKID_SL = (WIDTH + SL_W - 1) / SL_W;
	localparam integer Q_SZ    = 5;
	localparam integer N_QUAD  = (SKID_SL + Q_SZ - 1) / Q_SZ;
	localparam integer TOP_SZ  = 4;
	localparam integer N_TOP   = (N_QUAD + TOP_SZ - 1) / TOP_SZ;

	(* keep = "true", equivalent_register_removal = "no" *) reg [N_TOP-1:0]   rst_t;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_QUAD-1:0]  rst_q;
	(* keep = "true", equivalent_register_removal = "no" *) reg [SKID_SL-1:0] rst_sl;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_TOP-1:0]   skid_valid_t, out_valid_t, in_ready_t;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_QUAD-1:0]  skid_valid_q, out_valid_q, in_ready_q;
	(* keep = "true", equivalent_register_removal = "no" *) reg [SKID_SL-1:0] skid_valid_sl_r, skid_valid_sl_b, out_valid_sl_r, in_ready_sl_r;
	(* shreg_extract = "no" *) reg [WIDTH-1:0] out_d_r, skid_d_r;

	wire [N_TOP-1:0]   t_skid_rdy, t_pass_ok, t_in_rdy;
	wire [N_QUAD-1:0]  q_skid_rdy, q_pass_ok, q_in_rdy;
	(* keep = "true" *) wire [N_TOP-1:0]  t_flush;
	(* keep = "true" *) wire [N_QUAD-1:0] q_flush;
	wire [SKID_SL-1:0] s_skid_rdy, s_pass_ok, s_in_rdy;
	wire [SKID_SL-1:0] load_out_v, load_skid_v;

	genvar gt, gq, gs;
	generate
		for (gt = 0; gt < N_TOP; gt = gt + 1) begin : g_top
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					rst_t[gt] <= 1'b0;
				else
					rst_t[gt] <= 1'b1;
			end
			assign t_flush[gt]    = flush;
			assign t_skid_rdy[gt] = skid_valid_t[gt] && out_ready;
			assign t_pass_ok[gt]  = out_ready || !out_valid_t[gt];
			assign t_in_rdy[gt]   = in_valid && in_ready_t[gt];
			always @(posedge clk or negedge rst_t[gt]) begin
				if (!rst_t[gt]) begin
					skid_valid_t[gt] <= 1'b0;
					out_valid_t[gt]  <= 1'b0;
					in_ready_t[gt]   <= 1'b1;
				end else if (t_flush[gt]) begin
					skid_valid_t[gt] <= 1'b0;
					out_valid_t[gt]  <= 1'b0;
					in_ready_t[gt]   <= 1'b1;
				end else begin
					if (t_skid_rdy[gt]) begin
						out_valid_t[gt]  <= 1'b1;
						skid_valid_t[gt] <= 1'b0;
						in_ready_t[gt]   <= 1'b1;
					end else if (!skid_valid_t[gt] && t_pass_ok[gt]) begin
						out_valid_t[gt] <= in_valid;
					end else if (!skid_valid_t[gt] && t_in_rdy[gt]) begin
						skid_valid_t[gt] <= 1'b1;
						in_ready_t[gt]   <= 1'b0;
					end
				end
			end
		end
		for (gq = 0; gq < N_QUAD; gq = gq + 1) begin : g_quad
			localparam integer TIDX = gq / TOP_SZ;
			always @(posedge clk or negedge rst_t[TIDX]) begin
				if (!rst_t[TIDX])
					rst_q[gq] <= 1'b0;
				else
					rst_q[gq] <= 1'b1;
			end
			assign q_flush[gq]    = t_flush[TIDX];
			assign q_skid_rdy[gq] = t_skid_rdy[TIDX] && skid_valid_q[gq];
			assign q_pass_ok[gq]  = t_pass_ok[TIDX] || !out_valid_q[gq];
			assign q_in_rdy[gq]   = t_in_rdy[TIDX] && in_ready_q[gq];
			always @(posedge clk or negedge rst_q[gq]) begin
				if (!rst_q[gq]) begin
					skid_valid_q[gq] <= 1'b0;
					out_valid_q[gq]  <= 1'b0;
					in_ready_q[gq]   <= 1'b1;
				end else if (q_flush[gq]) begin
					skid_valid_q[gq] <= 1'b0;
					out_valid_q[gq]  <= 1'b0;
					in_ready_q[gq]   <= 1'b1;
				end else begin
					if (q_skid_rdy[gq]) begin
						out_valid_q[gq]  <= 1'b1;
						skid_valid_q[gq] <= 1'b0;
						in_ready_q[gq]   <= 1'b1;
					end else if (!skid_valid_q[gq] && q_pass_ok[gq]) begin
						out_valid_q[gq] <= t_in_rdy[TIDX];
					end else if (!skid_valid_q[gq] && q_in_rdy[gq]) begin
						skid_valid_q[gq] <= 1'b1;
						in_ready_q[gq]   <= 1'b0;
					end
				end
			end
		end
		for (gs = 0; gs < SKID_SL; gs = gs + 1) begin : g_sl
			localparam integer B0   = gs * SL_W;
			localparam integer BW   = (B0 + SL_W <= WIDTH) ? SL_W : (WIDTH - B0);
			localparam integer QIDX = gs / Q_SZ;
			assign s_skid_rdy[gs] = q_skid_rdy[QIDX] && skid_valid_sl_r[gs];
			assign s_pass_ok[gs]  = q_pass_ok[QIDX] || !out_valid_sl_r[gs];
			assign s_in_rdy[gs]   = q_in_rdy[QIDX] && in_ready_sl_r[gs];
			assign load_out_v[gs] = s_skid_rdy[gs] || (!skid_valid_sl_r[gs] && s_in_rdy[gs] && s_pass_ok[gs]);
			assign load_skid_v[gs] = s_in_rdy[gs] && !s_skid_rdy[gs] && !s_pass_ok[gs];
			if (BW <= 6) begin : g_sl_sm
				always @(posedge clk) begin
					if (load_out_v[gs])
						out_d_r[B0 +: BW] <= skid_valid_sl_r[gs] ? skid_d_r[B0 +: BW] : in_data[B0 +: BW];
					if (load_skid_v[gs])
						skid_d_r[B0 +: BW] <= in_data[B0 +: BW];
				end
			end else begin : g_sl_sp
				always @(posedge clk) begin
					if (load_out_v[gs]) begin
						out_d_r[B0 +: 6]      <= skid_valid_sl_r[gs] ? skid_d_r[B0 +: 6]      : in_data[B0 +: 6];
						out_d_r[B0+6 +: BW-6] <= skid_valid_sl_b[gs] ? skid_d_r[B0+6 +: BW-6] : in_data[B0+6 +: BW-6];
					end
					if (load_skid_v[gs])
						skid_d_r[B0 +: BW] <= in_data[B0 +: BW];
				end
			end
			always @(posedge clk or negedge rst_q[QIDX]) begin
				if (!rst_q[QIDX])
					rst_sl[gs] <= 1'b0;
				else
					rst_sl[gs] <= 1'b1;
			end
			always @(posedge clk or negedge rst_sl[gs]) begin
				if (!rst_sl[gs]) begin
					skid_valid_sl_r[gs] <= 1'b0;
					skid_valid_sl_b[gs] <= 1'b0;
					out_valid_sl_r[gs]  <= 1'b0;
					in_ready_sl_r[gs]   <= 1'b1;
				end else if (q_flush[QIDX]) begin
					skid_valid_sl_r[gs] <= 1'b0;
					skid_valid_sl_b[gs] <= 1'b0;
					out_valid_sl_r[gs]  <= 1'b0;
					in_ready_sl_r[gs]   <= 1'b1;
				end else begin
					if (s_skid_rdy[gs]) begin
						out_valid_sl_r[gs]  <= 1'b1;
						skid_valid_sl_r[gs] <= 1'b0;
						skid_valid_sl_b[gs] <= 1'b0;
						in_ready_sl_r[gs]   <= 1'b1;
					end else if (!skid_valid_sl_r[gs] && s_pass_ok[gs]) begin
						out_valid_sl_r[gs] <= q_in_rdy[QIDX];
					end else if (load_skid_v[gs]) begin
						skid_valid_sl_r[gs] <= 1'b1;
						skid_valid_sl_b[gs] <= 1'b1;
						in_ready_sl_r[gs]   <= 1'b0;
					end
				end
			end
		end
	endgenerate
	assign out_valid    = out_valid_t[0];
	assign in_ready     = in_ready_t[0];
	assign out_data     = out_d_r;
	assign out_valid_sl = out_valid_sl_r;
	assign in_ready_sl  = in_ready_sl_r;
endmodule

`default_nettype wire
