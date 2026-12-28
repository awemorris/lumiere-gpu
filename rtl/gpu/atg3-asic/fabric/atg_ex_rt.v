/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_ex_rt: K-way pipelined fragment export router (SU -> ROP).
 *
 * Bridges K child fragment export buses (ex_*) up to one parent port toward
 * spine atg_rop with strict flop-to-flop am_skid boundaries.
 * Arbitrates with ex_seq == ex_next priority (prevents head-of-line stalling
 * across multiple SUs) and fair round-robin fallback, locking each multi-beat
 * quad export packet until ex_last passes.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_ex_rt #(
	parameter K = 4
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,

	/* Child SU export ports (packed, child 0 in low bits) */
	input wire [K-1:0] c_ex_valid,
	output wire [K-1:0] c_ex_ready,
	input wire [K*16-1:0] c_ex_seq,
	input wire [K*32-1:0] c_ex_xy,
	input wire [K*4-1:0] c_ex_mask,
	input wire [K*512-1:0] c_ex_color,
	input wire [K*512-1:0] c_ex_color1,
	input wire [K-1:0] c_ex_has_src1,
	input wire [K*128-1:0] c_ex_depth,
	input wire [K-1:0] c_ex_last,
	input wire [K*167-1:0] c_ex_aux,
	output reg [15:0] c_ex_next,

	/* Parent port toward Spine ROP */
	output wire p_ex_valid,
	input wire p_ex_ready,
	output wire [15:0] p_ex_seq,
	output wire [31:0] p_ex_xy,
	output wire [3:0] p_ex_mask,
	output wire [511:0] p_ex_color,
	output wire [511:0] p_ex_color1,
	output wire p_ex_has_src1,
	output wire [127:0] p_ex_depth,
	output wire p_ex_last,
	output wire [166:0] p_ex_aux,
	input wire [15:0] p_ex_next
);
	localparam KW   = (K > 2) ? 2 : 1;
	localparam EX_W = 16 + 32 + 4 + 512 + 512 + 1 + 128 + 167 + 1; /* 1373 bits */

	/* Reset fanout tree (FO <= 16) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [K+4:0] rst_n_b;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rst_n_b <= {(K+5){1'b0}};
		else
			rst_n_b <= {(K+5){1'b1}};
	end

	wire [K-1:0] sk_v, sk_r;
	wire [K*EX_W-1:0] sk_d_flat;
	wire [K-1:0] sk_match_next;
	wire [K-1:0] sk_last;

	genvar gk;
	generate
		for (gk = 0; gk < K; gk = gk + 1) begin : g_ex_sk
			wire [EX_W-1:0] in_vec = {
				c_ex_seq[gk*16 +: 16],
				c_ex_xy[gk*32 +: 32],
				c_ex_mask[gk*4 +: 4],
				c_ex_color[gk*512 +: 512],
				c_ex_color1[gk*512 +: 512],
				c_ex_has_src1[gk],
				c_ex_depth[gk*128 +: 128],
				c_ex_aux[gk*167 +: 167],
				c_ex_last[gk]
			};
			atg_ex_rt_skid #(.WIDTH(EX_W), .SL_S(10)) u_ex_sk (
				.clk(clk), .rst_n(rst_n_b[gk]), .flush(sess_abort),
				.in_valid(c_ex_valid[gk]), .in_ready(c_ex_ready[gk]),
				.in_data(in_vec),
				.out_valid(sk_v[gk]), .out_ready(sk_r[gk]),
				.out_data(sk_d_flat[gk*EX_W +: EX_W])
			);
			/* 16-bit equality as 3-input NOR/NAND tree (6 cmos3) */
			wire [15:0] sk_seq = sk_d_flat[gk*EX_W + EX_W - 1 -: 16];
			wire [15:0] seq_diff = sk_seq ^ c_ex_next;
			wire [5:0]  eq_g3;
			assign eq_g3[0] = ~(|seq_diff[2:0]);
			assign eq_g3[1] = ~(|seq_diff[5:3]);
			assign eq_g3[2] = ~(|seq_diff[8:6]);
			assign eq_g3[3] = ~(|seq_diff[11:9]);
			assign eq_g3[4] = ~(|seq_diff[14:12]);
			assign eq_g3[5] = !(seq_diff[15] || !sk_v[gk]);
			wire eq_nand_a = !(&eq_g3[2:0]);
			wire eq_nand_b = !(&eq_g3[5:3]);
			assign sk_match_next[gk] = !(eq_nand_a || eq_nand_b);
			assign sk_last[gk]       = sk_d_flat[gk*EX_W];
		end
	endgenerate

	/* 2-stage registered grant fanout tree:
	 * Stage G1 latches winner into N_TOP=10 copies of g1_oh_top (<= 11 sinks);
	 * Stage G2 unconditionally pipelines g1_oh_top into N_SL=114 copies of grant_oh_rep
	 * (<= 12 sinks per g1 copy, <= 12 mux bits per grant_oh_rep slice). */
	wire [K-1:0] cand = sk_match_next;
	reg          g1_v_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] g1_v_rep_lo;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] g1_v_rep_hi;
	wire [11:0]  g1_v_rep = {g1_v_rep_hi, g1_v_rep_lo};
	reg          grant_v_r;
	reg [K-1:0]  grant_oh_r;
	reg [K-1:0]  rr_ge_r;

	wire [K-1:0] cand_hi = cand & rr_ge_r;
	wire [K-1:0] next_grant_oh;
	wire         any_cand = |cand;
	generate
		if (K == 4) begin : g_ex_rr4
			/* Precompute pairwise priority purely from registered rr_ge_r (early),
			 * then evaluate each winner in 3 cmos3 levels past cand. */
			wire p10 = rr_ge_r[1] && !rr_ge_r[0];
			wire p20 = rr_ge_r[2] && !rr_ge_r[0];
			wire p30 = rr_ge_r[3] && !rr_ge_r[0];
			wire nb10 = !(cand[1] && p10);
			wire nb20 = !(cand[2] && p20);
			wire nb30 = !(cand[3] && p30);
			assign next_grant_oh[0] = !(!(cand[0] && nb10) || !(nb20 && nb30));

			wire p01 = rr_ge_r[0] || !rr_ge_r[1];
			wire p21 = rr_ge_r[2] && !rr_ge_r[1];
			wire p31 = rr_ge_r[3] && !rr_ge_r[1];
			wire nb01 = !(cand[0] && p01);
			wire nb21 = !(cand[2] && p21);
			wire nb31 = !(cand[3] && p31);
			assign next_grant_oh[1] = !(!(cand[1] && nb01) || !(nb21 && nb31));

			wire p02 = rr_ge_r[0] || !rr_ge_r[2];
			wire p12 = rr_ge_r[1] || !rr_ge_r[2];
			wire p32 = rr_ge_r[3] && !rr_ge_r[2];
			wire nb02 = !(cand[0] && p02);
			wire nb12 = !(cand[1] && p12);
			wire nb32 = !(cand[3] && p32);
			assign next_grant_oh[2] = !(!(cand[2] && nb02) || !(nb12 && nb32));

			wire p03 = rr_ge_r[0] || !rr_ge_r[3];
			wire p13 = rr_ge_r[1] || !rr_ge_r[3];
			wire p23 = rr_ge_r[2] || !rr_ge_r[3];
			wire nb03 = !(cand[0] && p03);
			wire nb13 = !(cand[1] && p13);
			wire nb23 = !(cand[2] && p23);
			assign next_grant_oh[3] = !(!(cand[3] && nb03) || !(nb13 && nb23));
			wire unused_cand_hi = &{1'b0, cand_hi};
		end else begin : g_ex_rrk
			wire [K-1:0] win_lo_1h, win_hi_1h;
			assign win_lo_1h[0] = cand[0];
			assign win_hi_1h[0] = cand_hi[0];
			for (gk = 1; gk < K; gk = gk + 1) begin : g_ex_pe
				assign win_lo_1h[gk] = cand[gk] && !(|cand[gk-1:0]);
				assign win_hi_1h[gk] = cand_hi[gk] && !(|cand_hi[gk-1:0]);
			end
			wire any_hi = |cand_hi;
			assign next_grant_oh = any_hi ? win_hi_1h : win_lo_1h;
		end
	endgenerate

	wire [K-1:0] cur_rr_ge;
	assign cur_rr_ge[0] = grant_oh_r[K - 1];
	generate
		for (gk = 1; gk < K; gk = gk + 1) begin : g_ex_nrr
			assign cur_rr_ge[gk] = grant_oh_r[K - 1] || (|grant_oh_r[gk-1:0]);
		end
	endgenerate

	wire pick_valid = grant_v_r && (|(grant_oh_r & sk_v));
	wire pick_last  = |(grant_oh_r & sk_last);

	wire out_in_ready;
	wire fire = pick_valid && out_in_ready;

	generate
		for (gk = 0; gk < K; gk = gk + 1) begin : g_ex_rdy
			assign sk_r[gk] = out_in_ready && grant_v_r && grant_oh_r[gk];
		end
	endgenerate

	localparam integer SL_W = 11;
	localparam integer N_SL = (EX_W + SL_W - 1) / SL_W;
	localparam integer N_TOP = (N_SL + 10) / 11;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_TOP*K-1:0] g1_oh_top;
	reg [K-1:0] g1_oh_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_SL*K-1:0] grant_oh_rep;
	wire [EX_W-1:0] mux_ex;
	genvar gs;
	generate
		for (gs = 0; gs < N_SL; gs = gs + 1) begin : g_ex_mux
			localparam integer B0 = gs * SL_W;
			localparam integer BW = (B0 + SL_W <= EX_W) ? SL_W : (EX_W - B0);
			wire [K-1:0] sel_oh_sl = grant_oh_rep[gs*K +: K];
			reg [BW-1:0] sl_v;
			integer mi;
			always @(*) begin
				sl_v = {BW{1'b0}};
				for (mi = 0; mi < K; mi = mi + 1)
					if (sel_oh_sl[mi])
						sl_v = sl_v | sk_d_flat[mi*EX_W + B0 +: BW];
			end
			assign mux_ex[B0 +: BW] = sl_v;
		end
	endgenerate

	integer gm_r, gs_r;
	always @(posedge clk) begin
		for (gs_r = 0; gs_r < N_SL; gs_r = gs_r + 1)
			grant_oh_rep[gs_r*K +: K] <= g1_oh_top[(gs_r / 11)*K +: K];
		for (gm_r = 0; gm_r < N_TOP; gm_r = gm_r + 1)
			if (!g1_v_rep[gm_r])
				g1_oh_top[gm_r*K +: K] <= next_grant_oh;
	end

	always @(posedge clk or negedge rst_n_b[K]) begin
		if (!rst_n_b[K]) begin
			c_ex_next <= 16'd0;
		end else if (sess_abort) begin
			c_ex_next <= 16'd0;
		end else begin
			c_ex_next <= p_ex_next;
		end
	end

	(* keep = "true", equivalent_register_removal = "no" *) reg g1_v_r_b, g1_v_rep_ctl_lo, g1_v_rep_ctl_hi;
	always @(posedge clk or negedge rst_n_b[K+1]) begin
		if (!rst_n_b[K+1]) begin
			g1_v_r          <= 1'b0;
			g1_v_r_b        <= 1'b0;
			g1_v_rep_ctl_lo <= 1'b0;
			g1_v_rep_lo     <= 6'd0;
			g1_oh_r         <= {K{1'b0}};
		end else if (sess_abort) begin
			g1_v_r          <= 1'b0;
			g1_v_r_b        <= 1'b0;
			g1_v_rep_ctl_lo <= 1'b0;
			g1_v_rep_lo     <= 6'd0;
			g1_oh_r         <= {K{1'b0}};
		end else begin
			if (!g1_v_r) begin
				g1_v_r   <= any_cand;
				g1_v_r_b <= any_cand;
				g1_oh_r  <= next_grant_oh;
			end else if (grant_v_r && fire && pick_last) begin
				g1_v_r   <= 1'b0;
				g1_v_r_b <= 1'b0;
			end
			if (!g1_v_rep_ctl_lo) begin
				g1_v_rep_ctl_lo <= any_cand;
				g1_v_rep_lo     <= {6{any_cand}};
			end else if (grant_v_r && fire && pick_last) begin
				g1_v_rep_ctl_lo <= 1'b0;
				g1_v_rep_lo     <= 6'd0;
			end
		end
	end

	always @(posedge clk or negedge rst_n_b[K+4]) begin
		if (!rst_n_b[K+4]) begin
			g1_v_rep_ctl_hi <= 1'b0;
			g1_v_rep_hi     <= 6'd0;
		end else if (sess_abort) begin
			g1_v_rep_ctl_hi <= 1'b0;
			g1_v_rep_hi     <= 6'd0;
		end else begin
			if (!g1_v_rep_ctl_hi) begin
				g1_v_rep_ctl_hi <= any_cand;
				g1_v_rep_hi     <= {6{any_cand}};
			end else if (grant_v_r && fire && pick_last) begin
				g1_v_rep_ctl_hi <= 1'b0;
				g1_v_rep_hi     <= 6'd0;
			end
		end
	end

	wire clr_rr = pick_valid && out_in_ready && pick_last;
	always @(posedge clk or negedge rst_n_b[K+2]) begin
		if (!rst_n_b[K+2]) begin
			grant_v_r  <= 1'b0;
			grant_oh_r <= {K{1'b0}};
			rr_ge_r    <= {K{1'b1}};
		end else if (sess_abort) begin
			grant_v_r  <= 1'b0;
			grant_oh_r <= {K{1'b0}};
			rr_ge_r    <= {K{1'b1}};
		end else begin
			grant_oh_r <= g1_oh_r;
			if (g1_v_r_b && !grant_v_r) begin
				grant_v_r <= 1'b1;
			end else if (grant_v_r && fire && pick_last) begin
				grant_v_r <= 1'b0;
			end
			if (clr_rr)
				rr_ge_r <= cur_rr_ge;
		end
	end

	atg_ex_rt_skid #(.WIDTH(EX_W), .SL_S(7)) u_ex_out_sk (
		.clk(clk), .rst_n(rst_n_b[K+3]), .flush(sess_abort),
		.in_valid(pick_valid), .in_ready(out_in_ready),
		.in_data(mux_ex),
		.out_valid(p_ex_valid), .out_ready(p_ex_ready),
		.out_data({p_ex_seq, p_ex_xy, p_ex_mask, p_ex_color, p_ex_color1,
		           p_ex_has_src1, p_ex_depth, p_ex_aux, p_ex_last})
	);
	wire unused_ex_kw = (KW != 0);
endmodule

/* Fanout-bounded wide skid slice (SL_S <= 10 keeps Vivado FO <= 20). */
module atg_ex_rt_skid #(
	parameter WIDTH = 32,
	parameter SL_S = 7
) (
	input wire clk,
	input wire rst_n,
	input wire flush,
	input wire in_valid,
	(* keep = "true" *) output wire in_ready,
	input wire [WIDTH-1:0] in_data,
	(* keep = "true" *) output wire out_valid,
	input wire out_ready,
	output wire [WIDTH-1:0] out_data
);
	generate
	if (WIDTH <= 32) begin : g_am_skid
		localparam integer N_SL_N = (WIDTH + 7) / 8;
		(* keep = "true", equivalent_register_removal = "no" *) reg [N_SL_N-1:0] skid_valid_sl, out_valid_sl, in_ready_sl;
		(* shreg_extract = "no" *) reg [WIDTH-1:0] out_d_r, skid_d_r;
		genvar gn;
		for (gn = 0; gn < N_SL_N; gn = gn + 1) begin : g_nsl
			localparam integer B0 = gn * 8;
			localparam integer BW = (B0 + 8 <= WIDTH) ? 8 : (WIDTH - B0);
			wire skid_rdy  = skid_valid_sl[gn] && out_ready;
			wire pass_ok   = out_ready || !out_valid_sl[gn];
			wire in_fire   = in_valid && in_ready_sl[gn];
			wire load_out  = !flush && (skid_rdy || (!skid_valid_sl[gn] && in_fire && pass_ok));
			wire load_skid = !flush && (!skid_valid_sl[gn] && in_fire && !pass_ok);
			always @(posedge clk) begin
				if (load_out)
					out_d_r[B0 +: BW] <= skid_valid_sl[gn] ? skid_d_r[B0 +: BW] : in_data[B0 +: BW];
				if (load_skid)
					skid_d_r[B0 +: BW] <= in_data[B0 +: BW];
			end
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					skid_valid_sl[gn] <= 1'b0;
					out_valid_sl[gn]  <= 1'b0;
					in_ready_sl[gn]   <= 1'b1;
				end else if (flush) begin
					skid_valid_sl[gn] <= 1'b0;
					out_valid_sl[gn]  <= 1'b0;
					in_ready_sl[gn]   <= 1'b1;
				end else begin
					if (skid_rdy) begin
						out_valid_sl[gn]  <= 1'b1;
						skid_valid_sl[gn] <= 1'b0;
						in_ready_sl[gn]   <= 1'b1;
					end else if (!skid_valid_sl[gn] && pass_ok) begin
						out_valid_sl[gn] <= in_valid;
					end else if (!skid_valid_sl[gn] && in_fire) begin
						skid_valid_sl[gn] <= 1'b1;
						in_ready_sl[gn]   <= 1'b0;
					end
				end
			end
		end
		assign out_valid = out_valid_sl[0];
		assign in_ready  = in_ready_sl[0];
		assign out_data  = out_d_r;
	end else begin : g_wide_skid
		localparam integer SL_W   = 6;
		localparam integer FULL_SL = WIDTH / SL_W;
		localparam integer REM_W   = WIDTH % SL_W;
		localparam integer SKID_SL = FULL_SL + ((REM_W > 0) ? 1 : 0);
		localparam integer GRP_SZ  = 2;
		localparam integer N_GRP   = (SKID_SL + GRP_SZ - 1) / GRP_SZ;
		localparam integer Q_SZ    = 4;
		localparam integer N_QUAD  = (N_GRP + Q_SZ - 1) / Q_SZ;
		localparam integer TOP_SZ  = 5;
		localparam integer N_TOP   = (N_QUAD + TOP_SZ - 1) / TOP_SZ;

		/* verilator lint_off MULTIDRIVEN */
		(* keep = "true", equivalent_register_removal = "no" *) reg [N_TOP-1:0]   rst_t;
		(* keep = "true", equivalent_register_removal = "no" *) reg [N_QUAD-1:0]  rst_q;
		(* keep = "true", equivalent_register_removal = "no" *) reg [N_GRP-1:0]   rst_g;
		(* keep = "true", equivalent_register_removal = "no" *) reg [N_TOP-1:0]   skid_valid_t, out_valid_t, in_ready_t;
		(* keep = "true", equivalent_register_removal = "no" *) reg [N_QUAD-1:0]  skid_valid_q, out_valid_q, in_ready_q;
		(* keep = "true", equivalent_register_removal = "no" *) reg [N_GRP-1:0]   skid_valid_g, out_valid_g, in_ready_g;
		(* keep = "true", equivalent_register_removal = "no" *) reg [SKID_SL-1:0] skid_valid_sl, in_ready_sl;
		/* verilator lint_on MULTIDRIVEN */
		(* shreg_extract = "no" *) reg [WIDTH-1:0] out_d_r, skid_d_r;

		wire [N_TOP-1:0]  t_skid_rdy, t_pass_ok, t_in_rdy;
		wire [N_QUAD-1:0] q_skid_rdy, q_pass_ok, q_in_rdy;
		wire [N_GRP-1:0]  g_skid_rdy, g_pass_ok, g_in_rdy, g_set_skid, g_clr_skid;
		(* keep = "true" *) wire [N_TOP-1:0]  t_flush;
		(* keep = "true" *) wire [N_QUAD-1:0] q_flush;
		(* keep = "true" *) wire [N_GRP-1:0]  g_flush;
		wire [SKID_SL-1:0] load_out_v, load_skid_v;

		genvar gt, gq, gg, gs;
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
		for (gg = 0; gg < N_GRP; gg = gg + 1) begin : g_grp
			localparam integer QIDX = gg / Q_SZ;
			always @(posedge clk or negedge rst_q[QIDX]) begin
				if (!rst_q[QIDX])
					rst_g[gg] <= 1'b0;
				else
					rst_g[gg] <= 1'b1;
			end
			assign g_flush[gg]    = q_flush[QIDX];
			assign g_skid_rdy[gg] = q_skid_rdy[QIDX] && skid_valid_g[gg];
			assign g_pass_ok[gg]  = q_pass_ok[QIDX] || !out_valid_g[gg];
			assign g_in_rdy[gg]   = q_in_rdy[QIDX] && in_ready_g[gg];
			assign g_set_skid[gg] = !g_flush[gg] && !skid_valid_g[gg] && !g_pass_ok[gg] && g_in_rdy[gg];
			assign g_clr_skid[gg] = g_skid_rdy[gg] || g_flush[gg];
			always @(posedge clk or negedge rst_g[gg]) begin
				if (!rst_g[gg]) begin
					skid_valid_g[gg] <= 1'b0;
					out_valid_g[gg]  <= 1'b0;
					in_ready_g[gg]   <= 1'b1;
				end else if (g_flush[gg]) begin
					skid_valid_g[gg] <= 1'b0;
					out_valid_g[gg]  <= 1'b0;
					in_ready_g[gg]   <= 1'b1;
				end else begin
					if (g_skid_rdy[gg]) begin
						out_valid_g[gg]  <= 1'b1;
						skid_valid_g[gg] <= 1'b0;
						in_ready_g[gg]   <= 1'b1;
					end else if (!skid_valid_g[gg] && g_pass_ok[gg]) begin
						out_valid_g[gg] <= q_in_rdy[QIDX];
					end else if (g_set_skid[gg]) begin
						skid_valid_g[gg] <= 1'b1;
						in_ready_g[gg]   <= 1'b0;
					end
				end
			end
		end
		for (gs = 0; gs < SKID_SL; gs = gs + 1) begin : g_sl
			localparam integer B0   = gs * SL_W;
			localparam integer BW   = (B0 + SL_W <= WIDTH) ? SL_W : (WIDTH - B0);
			localparam integer GIDX = gs / GRP_SZ;
			assign load_out_v[gs]  = (g_skid_rdy[GIDX] && skid_valid_sl[gs]) ||
				(!skid_valid_sl[gs] && g_in_rdy[GIDX] && g_pass_ok[GIDX]);
			assign load_skid_v[gs] = g_in_rdy[GIDX] && in_ready_sl[gs];
			always @(posedge clk) begin
				if (load_out_v[gs])
					out_d_r[B0 +: BW] <= skid_valid_sl[gs] ? skid_d_r[B0 +: BW] : in_data[B0 +: BW];
				if (load_skid_v[gs])
					skid_d_r[B0 +: BW] <= in_data[B0 +: BW];
			end
			always @(posedge clk or negedge rst_g[GIDX]) begin
				if (!rst_g[GIDX]) begin
					skid_valid_sl[gs] <= 1'b0;
					in_ready_sl[gs]   <= 1'b1;
				end else begin
					if (g_clr_skid[GIDX]) begin
						skid_valid_sl[gs] <= 1'b0;
						in_ready_sl[gs]   <= 1'b1;
					end else if (g_set_skid[GIDX]) begin
						skid_valid_sl[gs] <= 1'b1;
						in_ready_sl[gs]   <= 1'b0;
					end
				end
			end
		end
		assign out_valid = out_valid_t[0];
		assign in_ready  = in_ready_t[0];
		assign out_data  = out_d_r;
	end
	endgenerate
	wire unused_sl_s = (SL_S != 0);
endmodule

`default_nettype wire
