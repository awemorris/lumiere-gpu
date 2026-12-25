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
 * spine atg_rop with strict flop-to-flop am_skid_usp boundaries.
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
				.clk(clk), .rst_n(rst_n), .flush(sess_abort),
				.in_valid(c_ex_valid[gk]), .in_ready(c_ex_ready[gk]),
				.in_data(in_vec),
				.out_valid(sk_v[gk]), .out_ready(sk_r[gk]),
				.out_data(sk_d_flat[gk*EX_W +: EX_W])
			);
			/* 16-bit equality as 4x 4-bit AND-reduced groups (<= 6 cmos3) */
			wire [15:0] sk_seq = sk_d_flat[gk*EX_W + EX_W - 1 -: 16];
			wire [3:0] eq_nib;
			assign eq_nib[0] = (sk_seq[3:0]   == c_ex_next[3:0]);
			assign eq_nib[1] = (sk_seq[7:4]   == c_ex_next[7:4]);
			assign eq_nib[2] = (sk_seq[11:8]  == c_ex_next[11:8]);
			assign eq_nib[3] = (sk_seq[15:12] == c_ex_next[15:12]);
			assign sk_match_next[gk] = sk_v[gk] && (&eq_nib);
			assign sk_last[gk]       = sk_d_flat[gk*EX_W];
		end
	endgenerate

	/* 2-stage registered grant fanout tree:
	 * Stage G1 latches winner into N_TOP=10 copies of g1_oh_top (<= 11 sinks);
	 * Stage G2 unconditionally pipelines g1_oh_top into N_SL=114 copies of grant_oh_rep
	 * (<= 12 sinks per g1 copy, <= 12 mux bits per grant_oh_rep slice). */
	wire [K-1:0] cand = sk_match_next;
	reg          g1_v_r;
	reg [3:0] g1_v_rep;
	reg          grant_v_r;
	reg [K-1:0]  grant_oh_r;
	reg [K-1:0]  rr_ge_r;

	wire [K-1:0] cand_hi = cand & rr_ge_r;
	wire [K-1:0] win_lo_1h, win_hi_1h;
	assign win_lo_1h[0] = cand[0];
	assign win_hi_1h[0] = cand_hi[0];
	generate
		for (gk = 1; gk < K; gk = gk + 1) begin : g_ex_pe
			assign win_lo_1h[gk] = cand[gk] && !(|cand[gk-1:0]);
			assign win_hi_1h[gk] = cand_hi[gk] && !(|cand_hi[gk-1:0]);
		end
	endgenerate
	wire         any_cand      = |cand;
	wire         any_hi        = |cand_hi;
	wire [K-1:0] next_grant_oh = any_hi ? win_hi_1h : win_lo_1h;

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

	localparam integer SL_W = 12;
	localparam integer N_SL = (EX_W + SL_W - 1) / SL_W;
	localparam integer N_TOP = (N_SL + 11) / 12;
	reg [N_TOP*K-1:0] g1_oh_top;
	reg [K-1:0] g1_oh_r;
	reg [N_SL*K-1:0] grant_oh_rep;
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
			grant_oh_rep[gs_r*K +: K] <= g1_oh_top[(gs_r / 12)*K +: K];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			g1_v_r     <= 1'b0;
			g1_v_rep   <= 4'd0;
			g1_oh_r    <= {K{1'b0}};
			g1_oh_top  <= {(N_TOP*K){1'b0}};
			grant_v_r  <= 1'b0;
			grant_oh_r <= {K{1'b0}};
			rr_ge_r    <= {K{1'b1}};
			c_ex_next  <= 16'd0;
		end else if (sess_abort) begin
			g1_v_r     <= 1'b0;
			g1_v_rep   <= 4'd0;
			g1_oh_r    <= {K{1'b0}};
			g1_oh_top  <= {(N_TOP*K){1'b0}};
			grant_v_r  <= 1'b0;
			grant_oh_r <= {K{1'b0}};
			rr_ge_r    <= {K{1'b1}};
			c_ex_next  <= 16'd0;
		end else begin
			c_ex_next  <= p_ex_next;
			grant_oh_r <= g1_oh_r;
			if (!g1_v_r) begin
				g1_v_r   <= any_cand;
				g1_v_rep <= {4{any_cand}};
				g1_oh_r  <= next_grant_oh;
				for (gm_r = 0; gm_r < N_TOP; gm_r = gm_r + 1)
					if (!g1_v_rep[gm_r % 4])
						g1_oh_top[gm_r*K +: K] <= next_grant_oh;
				grant_v_r <= 1'b0;
			end else if (!grant_v_r) begin
				grant_v_r <= 1'b1;
			end else if (fire && pick_last) begin
				g1_v_r    <= 1'b0;
				g1_v_rep  <= 4'd0;
				grant_v_r <= 1'b0;
				rr_ge_r   <= cur_rr_ge;
			end
		end
	end

	atg_ex_rt_skid #(.WIDTH(EX_W), .SL_S(7)) u_ex_out_sk (
		.clk(clk), .rst_n(rst_n), .flush(sess_abort),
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
	 output wire in_ready,
	input wire [WIDTH-1:0] in_data,
	 output wire out_valid,
	input wire out_ready,
	output wire [WIDTH-1:0] out_data
);
`ifdef SYNTH_ASIC
	generate
	if (WIDTH <= 840) begin : g_am_skid
		reg in_ready_r, out_valid_r, skid_valid_r;
		(* shreg_extract = "no" *) reg [WIDTH-1:0] out_d_r, skid_d_r;
		wire load_out  = skid_valid_r ? out_ready : (in_valid && (out_ready || !out_valid_r));
		wire load_skid = !skid_valid_r && !(out_ready || !out_valid_r) && in_valid && in_ready_r;
		always @(posedge clk) begin
			if (load_out)
				out_d_r <= skid_valid_r ? skid_d_r : in_data;
			if (load_skid)
				skid_d_r <= in_data;
		end
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				in_ready_r   <= 1'b1;
				out_valid_r  <= 1'b0;
				skid_valid_r <= 1'b0;
			end else if (flush) begin
				in_ready_r   <= 1'b1;
				out_valid_r  <= 1'b0;
				skid_valid_r <= 1'b0;
			end else if (skid_valid_r) begin
				if (out_ready) begin
					out_valid_r  <= 1'b1;
					skid_valid_r <= 1'b0;
					in_ready_r   <= 1'b1;
				end
			end else if (out_ready || !out_valid_r) begin
				out_valid_r <= in_valid;
			end else if (in_valid && in_ready_r) begin
				skid_valid_r <= 1'b1;
				in_ready_r   <= 1'b0;
			end
		end
		assign in_ready  = in_ready_r;
		assign out_valid = out_valid_r;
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

		reg [N_TOP-1:0]   skid_valid_t, out_valid_t, in_ready_t;
		reg [N_QUAD-1:0]  skid_valid_q, out_valid_q, in_ready_q;
		reg [N_GRP-1:0]   skid_valid_g, out_valid_g, in_ready_g;
		reg [SKID_SL-1:0] skid_valid_sl, in_ready_sl;
		(* shreg_extract = "no" *) reg [WIDTH-1:0] out_d_r, skid_d_r;

		wire [N_TOP-1:0]  t_skid_rdy, t_pass_ok, t_in_rdy, t_flush;
		wire [N_QUAD-1:0] q_skid_rdy, q_pass_ok, q_in_rdy, q_flush;
		wire [N_GRP-1:0]  g_skid_rdy, g_pass_ok, g_in_rdy, g_set_skid, g_clr_skid, g_flush;
		wire [SKID_SL-1:0] load_out_v, load_skid_v, sl_flush;

		genvar gt, gq, gg, gs;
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
		for (gg = 0; gg < N_GRP; gg = gg + 1) begin : g_grp
			localparam integer QIDX = gg / Q_SZ;
			assign g_skid_rdy[gg] = q_skid_rdy[QIDX] && skid_valid_g[gg];
			assign g_pass_ok[gg]  = q_pass_ok[QIDX] || !out_valid_g[gg];
			assign g_in_rdy[gg]   = q_in_rdy[QIDX] && in_ready_g[gg];
			assign g_set_skid[gg] = !skid_valid_g[gg] && !g_pass_ok[gg] && g_in_rdy[gg];
			assign g_clr_skid[gg] = g_skid_rdy[gg];
			assign g_flush[gg]    = q_flush[QIDX];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					skid_valid_g[gg] <= 1'b0;
					out_valid_g[gg]  <= 1'b0;
					in_ready_g[gg]   <= 1'b1;
				end else if (g_flush[gg]) begin
					skid_valid_g[gg] <= 1'b0;
					out_valid_g[gg]  <= 1'b0;
					in_ready_g[gg]   <= 1'b1;
				end else begin
					if (g_clr_skid[gg]) begin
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
			assign sl_flush[gs]    = g_flush[GIDX];
			always @(posedge clk) begin
				if (load_out_v[gs])
					out_d_r[B0 +: BW] <= skid_valid_sl[gs] ? skid_d_r[B0 +: BW] : in_data[B0 +: BW];
				if (load_skid_v[gs])
					skid_d_r[B0 +: BW] <= in_data[B0 +: BW];
			end
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					skid_valid_sl[gs] <= 1'b0;
					in_ready_sl[gs]   <= 1'b1;
				end else if (sl_flush[gs]) begin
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
`else
	reg in_ready_r, out_valid_r;
	assign in_ready  = in_ready_r;
	assign out_valid = out_valid_r;
	localparam N_SL = (WIDTH + SL_S - 1) / SL_S;
	localparam N_G1 = (N_SL + 11) / 12;
	localparam N_G0 = (N_G1 + 11) / 12;
	wire [N_G0-1:0] ordy_g0, ival_g0, fl_g0;
	wire [N_G1-1:0] ordy_g1, ival_g1, fl_g1;
	wire [N_SL-1:0] out_ready_g;
	wire [N_SL-1:0] in_valid_g;
	wire [N_SL-1:0] flush_g;
	wire rst_p = !rst_n;

	genvar gg0, gg1, gs;
	generate
		for (gg0 = 0; gg0 < N_G0; gg0 = gg0 + 1) begin : g_sk_g0
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_g0_rdy (.I0(out_ready), .O(ordy_g0[gg0]));
			LUT1 #(.INIT(2'b10)) u_g0_val (.I0(in_valid),  .O(ival_g0[gg0]));
			LUT1 #(.INIT(2'b10)) u_g0_fl  (.I0(flush),     .O(fl_g0[gg0]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign ordy_g0[gg0] = out_ready;
			assign ival_g0[gg0] = in_valid;
			assign fl_g0[gg0]   = flush;
`else
			assign ordy_g0[gg0] = out_ready;
			assign ival_g0[gg0] = in_valid;
			assign fl_g0[gg0]   = flush;
`endif
		end
		for (gg1 = 0; gg1 < N_G1; gg1 = gg1 + 1) begin : g_sk_g1
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_g1_rdy (.I0(ordy_g0[gg1 / 12]), .O(ordy_g1[gg1]));
			LUT1 #(.INIT(2'b10)) u_g1_val (.I0(ival_g0[gg1 / 12]), .O(ival_g1[gg1]));
			LUT1 #(.INIT(2'b10)) u_g1_fl  (.I0(fl_g0[gg1 / 12]),   .O(fl_g1[gg1]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign ordy_g1[gg1] = ordy_g0[gg1 / 12];
			assign ival_g1[gg1] = ival_g0[gg1 / 12];
			assign fl_g1[gg1]   = fl_g0[gg1 / 12];
`else
			assign ordy_g1[gg1] = ordy_g0[gg1 / 12];
			assign ival_g1[gg1] = ival_g0[gg1 / 12];
			assign fl_g1[gg1]   = fl_g0[gg1 / 12];
`endif
		end
		for (gs = 0; gs < N_SL; gs = gs + 1) begin : g_sk_sl
			localparam SL_B = gs * SL_S;
			localparam SL_W = (SL_B + SL_S <= WIDTH) ? SL_S : (WIDTH - SL_B);
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_b_ordy (.I0(ordy_g1[gs / 12]), .O(out_ready_g[gs]));
			LUT1 #(.INIT(2'b10)) u_b_ival (.I0(ival_g1[gs / 12]), .O(in_valid_g[gs]));
			LUT1 #(.INIT(2'b10)) u_b_fl   (.I0(fl_g1[gs / 12]),   .O(flush_g[gs]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign out_ready_g[gs] = ordy_g1[gs / 12];
			assign in_valid_g[gs] = ival_g1[gs / 12];
			assign flush_g[gs]    = fl_g1[gs / 12];
`else
			assign out_ready_g[gs] = ordy_g1[gs / 12];
			assign in_valid_g[gs]  = ival_g1[gs / 12];
			assign flush_g[gs]     = fl_g1[gs / 12];
`endif
			(* shreg_extract = "no" *) reg [SL_W-1:0] out_d_sl;
			(* shreg_extract = "no" *) reg [SL_W-1:0] skid_d_sl;
			reg out_v_sl, skid_v_sl, in_r_sl;
			wire load_out_s  = skid_v_sl ? out_ready_g[gs] : (in_valid_g[gs] && (out_ready_g[gs] || !out_v_sl));
			wire skid_load_s = in_valid_g[gs] && in_r_sl;
			wire [SL_W-1:0] next_out_s = skid_v_sl ? skid_d_sl : in_data[SL_B +: SL_W];

			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					out_v_sl  <= 1'b0;
					skid_v_sl <= 1'b0;
					in_r_sl   <= 1'b1;
				end else if (flush_g[gs]) begin
					out_v_sl  <= 1'b0;
					skid_v_sl <= 1'b0;
					in_r_sl   <= 1'b1;
				end else begin
					if (skid_v_sl) begin
						if (out_ready_g[gs]) begin
							skid_v_sl <= 1'b0;
							in_r_sl   <= 1'b1;
						end
					end else if (in_valid_g[gs] && out_v_sl && !out_ready_g[gs]) begin
						skid_v_sl <= 1'b1;
						in_r_sl   <= 1'b0;
					end else if (in_valid_g[gs] && !out_v_sl) begin
						out_v_sl <= 1'b1;
					end else if (out_ready_g[gs] && !in_valid_g[gs]) begin
						out_v_sl <= 1'b0;
					end
				end
			end
			always @(posedge clk) begin
				if (load_out_s)
					out_d_sl <= next_out_s;
				if (skid_load_s)
					skid_d_sl <= in_data[SL_B +: SL_W];
			end
			assign out_data[SL_B +: SL_W] = out_d_sl;
		end
	endgenerate

	reg skid_valid_r;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			out_valid_r  <= 1'b0;
			skid_valid_r <= 1'b0;
			in_ready_r   <= 1'b1;
		end else if (flush) begin
			out_valid_r  <= 1'b0;
			skid_valid_r <= 1'b0;
			in_ready_r   <= 1'b1;
		end else if (skid_valid_r) begin
			if (out_ready) begin
				skid_valid_r <= 1'b0;
				in_ready_r   <= 1'b1;
			end
		end else if (in_valid && out_valid_r && !out_ready) begin
			skid_valid_r <= 1'b1;
			in_ready_r   <= 1'b0;
		end else if (in_valid && !out_valid_r) begin
			out_valid_r <= 1'b1;
		end else if (out_ready && !in_valid) begin
			out_valid_r <= 1'b0;
		end
	end
`endif
endmodule

`default_nettype wire
