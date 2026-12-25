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
			assign ordy_g0[gg0] = out_ready;
			assign ival_g0[gg0] = in_valid;
			assign fl_g0[gg0]   = flush;
		end
		for (gg1 = 0; gg1 < N_G1; gg1 = gg1 + 1) begin : g_sk_g1
			assign ordy_g1[gg1] = ordy_g0[gg1 / 12];
			assign ival_g1[gg1] = ival_g0[gg1 / 12];
			assign fl_g1[gg1]   = fl_g0[gg1 / 12];
		end
		for (gs = 0; gs < N_SL; gs = gs + 1) begin : g_sk_sl
		localparam SL_B = gs * SL_S;
		localparam SL_W = (SL_B + SL_S <= WIDTH) ? SL_S : (WIDTH - SL_B);
			assign out_ready_g[gs] = ordy_g1[gs / 12];
			assign in_valid_g[gs] = ival_g1[gs / 12];
			assign flush_g[gs]    = fl_g1[gs / 12];
			reg [SL_W-1:0] out_d_sl;
			reg [SL_W-1:0] skid_d_sl;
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
endmodule

`default_nettype wire
