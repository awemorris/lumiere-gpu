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
 * flop-to-flop am_skid_usp boundaries on both request and response paths.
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

	localparam integer SL_W = 12;
	localparam integer N_SL = (TX_W + SL_W - 1) / SL_W; /* 58 slices of <= 12b */

	wire [N_SL*K-1:0]  sk_v_sl;
	wire [K-1:0]       sk_r;
	wire [K*TX_W-1:0]  sk_d_flat;

	genvar gk, gsl;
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
			wire [N_SL-1:0] out_v_sl_k;
			wire [N_SL-1:0] in_r_sl_unused;
			wire            out_v_unused;
			atg_tx_rt_skid #(.WIDTH(TX_W), .SL_W(SL_W)) u_tx_sk (
				.clk(clk), .rst_n(rst_n), .flush(sess_abort),
				.in_valid(c_tx_valid[gk]), .in_ready(c_tx_ready[gk]),
				.in_data(in_vec),
				.out_valid(out_v_unused), .out_ready(sk_r[gk]),
				.out_data(sk_d_flat[gk*TX_W +: TX_W]),
				.out_valid_sl(out_v_sl_k),
				.in_ready_sl(in_r_sl_unused)
			);
			for (gsl = 0; gsl < N_SL; gsl = gsl + 1) begin : g_skv_map
				assign sk_v_sl[gsl*K + gk] = out_v_sl_k[gsl];
			end
		end
	endgenerate

	wire [N_SL-1:0] out_in_ready_sl;
	wire [K-1:0]    sk_v0 = sk_v_sl[0 +: K];
	wire            pick_valid = |sk_v0;
	reg  [K-1:0]    rr_ge_r;
	wire [K-1:0]    sk_v_hi = sk_v0 & rr_ge_r;
	wire [K-1:0]    win_lo_1h, win_hi_1h;
	assign win_lo_1h[0] = sk_v0[0];
	assign win_hi_1h[0] = sk_v_hi[0];
	generate
		for (gk = 1; gk < K; gk = gk + 1) begin : g_tx_pe
			assign win_lo_1h[gk] = sk_v0[gk] && !(|sk_v0[gk-1:0]);
			assign win_hi_1h[gk] = sk_v_hi[gk] && !(|sk_v_hi[gk-1:0]);
		end
	endgenerate
	wire [K-1:0] pick_oh = (|sk_v_hi) ? win_hi_1h : win_lo_1h;
	wire [K-1:0] next_rr_ge;
	assign next_rr_ge[0] = pick_oh[K - 1];
	generate
		for (gk = 1; gk < K; gk = gk + 1) begin : g_tx_nrr
			assign next_rr_ge[gk] = pick_oh[K - 1] || (|pick_oh[gk-1:0]);
		end
	endgenerate

	wire out_in_ready;
	wire fire = pick_valid && out_in_ready;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rr_ge_r <= {K{1'b1}};
		else if (sess_abort)
			rr_ge_r <= {K{1'b1}};
		else if (fire)
			rr_ge_r <= next_rr_ge;
	end

	generate
		for (gk = 0; gk < K; gk = gk + 1) begin : g_tx_rdy
			assign sk_r[gk] = out_in_ready && pick_oh[gk];
		end
	endgenerate

	wire [TX_W-1:0] mux_tx;
	genvar gmk;
	generate
		for (gsl = 0; gsl < N_SL; gsl = gsl + 1) begin : g_tx_mux
			localparam integer B0 = gsl * SL_W;
			localparam integer BW = (B0 + SL_W <= TX_W) ? SL_W : (TX_W - B0);
			wire [K-1:0] sv_s    = sk_v_sl[gsl*K +: K];
			wire         fire_s  = (|sv_s) && out_in_ready_sl[gsl];
			reg [K-1:0] rr_ge_s;
			wire [K-1:0] sv_hi_s = sv_s & rr_ge_s;
			wire [K-1:0] wl_s, wh_s;
			assign wl_s[0] = sv_s[0];
			assign wh_s[0] = sv_hi_s[0];
			for (gmk = 1; gmk < K; gmk = gmk + 1) begin : g_m1_pe
				assign wl_s[gmk] = sv_s[gmk]    && !(|sv_s[gmk-1:0]);
				assign wh_s[gmk] = sv_hi_s[gmk] && !(|sv_hi_s[gmk-1:0]);
			end
			wire [K-1:0] sel_oh_sl = (|sv_hi_s) ? wh_s : wl_s;
			wire [K-1:0] nrr_s;
			assign nrr_s[0] = sel_oh_sl[K - 1];
			for (gmk = 1; gmk < K; gmk = gmk + 1) begin : g_m1_nrr
				assign nrr_s[gmk] = sel_oh_sl[K - 1] || (|sel_oh_sl[gmk-1:0]);
			end
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					rr_ge_s <= {K{1'b1}};
				else if (sess_abort)
					rr_ge_s <= {K{1'b1}};
				else if (fire_s)
					rr_ge_s <= nrr_s;
			end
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

	wire [N_SL-1:0] out_v_out_unused;
	atg_tx_rt_skid #(.WIDTH(TX_W), .SL_W(SL_W)) u_tx_out_sk (
		.clk(clk), .rst_n(rst_n), .flush(sess_abort),
		.in_valid(pick_valid), .in_ready(out_in_ready),
		.in_data(mux_tx),
		.out_valid(p_tx_valid), .out_ready(p_tx_ready),
		.out_data({p_tx_op, p_tx_slot, p_tx_samp_slot, p_tx_vs, p_tx_cs, p_tx_mask,
		           p_tx_coord, p_tx_off, p_tx_tag, p_tx_last}),
		.out_valid_sl(out_v_out_unused),
		.in_ready_sl(out_in_ready_sl)
	);

	/* Return channel (TU -> SU) */
	wire pr_v, pr_r;
	wire [TR_W-1:0] pr_d;

	atg_ex_rt_skid #(.WIDTH(TR_W), .SL_S(10)) u_tr_in_sk (
		.clk(clk), .rst_n(rst_n), .flush(sess_abort),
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
				.clk(clk), .rst_n(rst_n), .flush(sess_abort),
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

	wire unused_ok = &{1'b0, tr_tag_dec, out_v_out_unused};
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

	reg [N_TOP-1:0]   skid_valid_t, out_valid_t, in_ready_t;
	reg [N_QUAD-1:0]  skid_valid_q, out_valid_q, in_ready_q;
	reg [SKID_SL-1:0] skid_valid_sl_r, skid_valid_sl_b, out_valid_sl_r, in_ready_sl_r;
	(* shreg_extract = "no" *) reg [WIDTH-1:0] out_d_r, skid_d_r;

	wire [N_TOP-1:0]   t_skid_rdy, t_pass_ok, t_in_rdy, t_flush;
	wire [N_QUAD-1:0]  q_skid_rdy, q_pass_ok, q_in_rdy, q_flush;
	wire [SKID_SL-1:0] s_skid_rdy, s_pass_ok, s_in_rdy, s_flush;
	wire [SKID_SL-1:0] load_out_v, load_skid_v;

	genvar gt, gq, gs;
	generate
		for (gt = 0; gt < N_TOP; gt = gt + 1) begin : g_top
			assign t_skid_rdy[gt] = skid_valid_t[gt] && out_ready;
			assign t_pass_ok[gt]  = out_ready || !out_valid_t[gt];
			assign t_in_rdy[gt]   = in_valid && in_ready_t[gt];
			assign t_flush[gt]    = flush;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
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
			assign q_skid_rdy[gq] = t_skid_rdy[TIDX] && skid_valid_q[gq];
			assign q_pass_ok[gq]  = t_pass_ok[TIDX] || !out_valid_q[gq];
			assign q_in_rdy[gq]   = t_in_rdy[TIDX] && in_ready_q[gq];
			assign q_flush[gq]    = t_flush[TIDX];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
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
			assign s_flush[gs]    = q_flush[QIDX];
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
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					skid_valid_sl_r[gs] <= 1'b0;
					skid_valid_sl_b[gs] <= 1'b0;
					out_valid_sl_r[gs]  <= 1'b0;
					in_ready_sl_r[gs]   <= 1'b1;
				end else if (s_flush[gs]) begin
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
