/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_afifo_bram: An asynchronous BRAM-inferable FIFO with FWFT (First-Word
 * Fall-Through) output using an integrated skid buffer (am_skid).
 *
 * Infers dual-port block RAM (RAMB18E1 / RAMB36E1) with synchronous reads.
 * The 1-cycle BRAM read latency is completely hidden by the read-side
 * skid buffer, providing zero-bubble 100% sustained throughput and
 * 0-cycle fall-through presentation on the read interface.
 *
 * Watermark output r_count is available in the r_clk domain.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_afifo_bram #(
	parameter W = 32,
	parameter DEPTH_LOG2 = 11
) (
	// Write domain (w_clk)
	input wire w_clk,
	input wire w_rst_n,
	input wire w_valid,
	output wire w_ready,
	input wire [W-1:0] w_data,

	// Read domain (r_clk)
	input wire r_clk,
	input wire r_rst_n,
	output wire r_valid,
	input wire r_ready,
	output wire [W-1:0] r_data,

	// Watermark count (r_clk domain)
	output wire [DEPTH_LOG2:0] r_count
);
	localparam P = DEPTH_LOG2 + 1;

`ifdef SYNTH_ASIC
	localparam integer SL_W    = 5;
	localparam integer N_BANK  = (W + SL_W - 1) / SL_W;
	localparam integer GRP_SZ  = 1;
	localparam integer N_GRP   = (N_BANK + GRP_SZ - 1) / GRP_SZ;
	localparam integer Q_SZ    = 1;
	localparam integer N_QUAD  = (N_GRP + Q_SZ - 1) / Q_SZ;
	localparam integer MID_SZ  = 4;
	localparam integer N_MID   = (N_QUAD + MID_SZ - 1) / MID_SZ;
	localparam integer TOP_SZ  = 5;
	localparam integer N_TOP   = (N_MID + TOP_SZ - 1) / TOP_SZ;
	localparam integer BIN_LO  = (DEPTH_LOG2 > 6) ? 6 : DEPTH_LOG2;

	// -------------------------------------------------------------
	// Write side (w_clk domain) - 1-bit registered w_ready tree
	// -------------------------------------------------------------
	reg [P-1:0] w_bin, w_bin_p1;
	reg [P-1:0] w_gray, w_gray_p1;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] w_rgray1;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] w_rgray2;
	reg w_ready_r;
	(* keep = "true", dont_touch = "true" *) reg w_rdy_b0, w_rdy_b1, w_rdy_g0, w_rdy_g1;

	assign w_ready = w_ready_r;
	wire w_push_ctl = w_valid && w_ready_r;
	wire w_push_b0  = w_valid && w_rdy_b0;
	wire w_push_b1  = w_valid && w_rdy_b1;
	wire w_push_g0  = w_valid && w_rdy_g0;
	wire w_push_g1  = w_valid && w_rdy_g1;

	wire [P-1:0] w_bin_p2;
	wire unused_w_co;
	am_add #(.W(P)) u_w_bin (
		.a(w_bin_p1), .b({P{1'b0}}), .ci(1'b1), .s(w_bin_p2), .co(unused_w_co)
	);
	wire [P-1:0] w_gray_p2 = w_bin_p2 ^ (w_bin_p2 >> 1);
	wire [P-1:0] fg_nxt     = {~w_rgray1[P-1:P-2], w_rgray1[P-3:0]};
	wire         w_rdy_0    = (w_gray    != fg_nxt);
	wire         w_rdy_1    = (w_gray_p1 != fg_nxt);
	wire         w_ready_nxt = w_push_ctl ? w_rdy_1 : w_rdy_0;

	// -------------------------------------------------------------
	// Read side (r_clk domain) - 1-bit registered r_has_data tree
	// -------------------------------------------------------------
	reg [P-1:0] r_bin, r_bin_p1;
	reg [P-1:0] r_gray, r_gray_p1;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] r_wgray1;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] r_wgray2;
	reg r_has_data_r;
	(* keep = "true", dont_touch = "true" *) reg r_hd_b0, r_hd_b1, r_hd_g0, r_hd_g1, r_hd_rv, r_hd_br, r_hd_gr_lo, r_hd_gr_hi;

	wire [W-1:0] ram_rdata;
	reg          ram_rvalid;
	wire         skid_in_ready;
	reg  [1:0]   occ_r;
	(* keep = "true", dont_touch = "true" *) reg pre_fs_r, pre_fs_br, pre_fs_gr_lo, pre_fs_gr_hi;

	wire fs_bypass   = !r_valid || r_ready;
	wire fetch_space = pre_fs_r || r_ready;
	wire ram_ren_ctl = r_has_data_r && fetch_space;
	wire ram_ren_b0  = r_hd_b0 && fetch_space;
	wire ram_ren_b1  = r_hd_b1 && fetch_space;
	wire ram_ren_g0  = r_hd_g0 && fetch_space;
	wire ram_ren_g1  = r_hd_g1 && fetch_space;
	wire ram_ren_rv  = r_hd_rv && fetch_space;
	wire ram_ren_br    = r_hd_br    && (pre_fs_br    || r_ready);
	wire ram_ren_gr_lo = r_hd_gr_lo && (pre_fs_gr_lo || r_ready);
	wire ram_ren_gr_hi = r_hd_gr_hi && (pre_fs_gr_hi || r_ready);
	wire r_out_fire  = r_valid && r_ready;
	wire [1:0] occ_nxt = (ram_ren_ctl && !r_out_fire) ? ((occ_r == 2'd0) ? 2'd1 : (occ_r == 2'd1) ? 2'd2 : 2'd3) :
	                     (!ram_ren_ctl && r_out_fire) ? ((occ_r == 2'd3) ? 2'd2 : (occ_r == 2'd2) ? 2'd1 : 2'd0) : occ_r;

	wire [P-1:0] r_bin_p2;
	wire unused_r_co;
	am_add #(.W(P)) u_r_bin (
		.a(r_bin_p1), .b({P{1'b0}}), .ci(1'b1), .s(r_bin_p2), .co(unused_r_co)
	);
	wire [P-1:0] r_gray_p2  = r_bin_p2 ^ (r_bin_p2 >> 1);
	wire         r_hd_0     = (r_gray    != r_wgray1);
	wire         r_hd_1     = (r_gray_p1 != r_wgray1);
	wire         r_hd_nxt   = ram_ren_ctl ? r_hd_1 : r_hd_0;
	wire unused_gr_br_hd = &{1'b0, r_hd_gr_lo, r_hd_gr_hi, pre_fs_gr_lo, pre_fs_gr_hi, ram_ren_gr_lo, ram_ren_gr_hi};

	always @(posedge w_clk) begin
		if (!w_rst_n) begin
			w_bin     <= {P{1'b0}};
			w_bin_p1  <= {{(P-1){1'b0}}, 1'b1};
			w_gray    <= {P{1'b0}};
			w_gray_p1 <= {{(P-1){1'b0}}, 1'b1};
			w_rgray1  <= {P{1'b0}};
			w_rgray2  <= {P{1'b0}};
			w_ready_r <= 1'b1;
			w_rdy_b0  <= 1'b1;
			w_rdy_b1  <= 1'b1;
			w_rdy_g0  <= 1'b1;
			w_rdy_g1  <= 1'b1;
		end else begin
			if (w_push_b0) w_bin     <= w_bin_p1;
			if (w_push_b1) w_bin_p1  <= w_bin_p2;
			if (w_push_g0) w_gray    <= w_gray_p1;
			if (w_push_g1) w_gray_p1 <= w_gray_p2;
			w_rgray1  <= r_gray;
			w_rgray2  <= w_rgray1;
			w_ready_r <= w_ready_nxt;
			w_rdy_b0  <= w_ready_nxt;
			w_rdy_b1  <= w_ready_nxt;
			w_rdy_g0  <= w_ready_nxt;
			w_rdy_g1  <= w_ready_nxt;
		end
	end

	always @(posedge r_clk) begin
		if (!r_rst_n) begin
			r_bin        <= {P{1'b0}};
			r_bin_p1     <= {{(P-1){1'b0}}, 1'b1};
			r_gray       <= {P{1'b0}};
			r_gray_p1    <= {{(P-1){1'b0}}, 1'b1};
			r_wgray1     <= {P{1'b0}};
			r_wgray2     <= {P{1'b0}};
			r_has_data_r <= 1'b0;
			r_hd_b0      <= 1'b0;
			r_hd_b1      <= 1'b0;
			r_hd_g0      <= 1'b0;
			r_hd_g1      <= 1'b0;
			r_hd_rv      <= 1'b0;
			r_hd_br      <= 1'b0;
			r_hd_gr_lo   <= 1'b0;
			r_hd_gr_hi   <= 1'b0;
			ram_rvalid   <= 1'b0;
			occ_r        <= 2'd0;
			pre_fs_r     <= 1'b1;
			pre_fs_br    <= 1'b1;
			pre_fs_gr_lo <= 1'b1;
			pre_fs_gr_hi <= 1'b1;
		end else begin
			if (ram_ren_b0) r_bin     <= r_bin_p1;
			if (ram_ren_b1) r_bin_p1  <= r_bin_p2;
			if (ram_ren_g0) r_gray    <= r_gray_p1;
			if (ram_ren_g1) r_gray_p1 <= r_gray_p2;
			r_wgray1     <= w_gray;
			r_wgray2     <= r_wgray1;
			r_has_data_r <= r_hd_nxt;
			r_hd_b0      <= r_hd_nxt;
			r_hd_b1      <= r_hd_nxt;
			r_hd_g0      <= r_hd_nxt;
			r_hd_g1      <= r_hd_nxt;
			r_hd_rv      <= r_hd_nxt;
			r_hd_br      <= r_hd_nxt;
			r_hd_gr_lo   <= r_hd_nxt;
			r_hd_gr_hi   <= r_hd_nxt;
			ram_rvalid   <= ram_ren_rv;
			occ_r        <= occ_nxt;
			pre_fs_r     <= !occ_nxt[1];
			pre_fs_br    <= !occ_nxt[1];
			pre_fs_gr_lo <= !occ_nxt[1];
			pre_fs_gr_hi <= !occ_nxt[1];
		end
	end

	// Tree-replicated 1-bit ready/valid and local pointers (branching <= 4, fanout <= 16)
	(* keep = "true", dont_touch = "true" *) reg [N_TOP-1:0] w_rdy_t, w_rdy_tg, w_rdy_tp, w_rdy_tb;
	(* keep = "true", dont_touch = "true" *) reg [N_TOP-1:0] r_hd_t, r_hd_tg, r_hd_tp, r_hd_tb, pre_fs_t;
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] w_gray_t     [0:N_TOP-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] w_gray_p1_t  [0:N_TOP-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] w_bin_p1_t   [0:N_TOP-1];
	(* ASYNC_REG = "TRUE", keep = "true", dont_touch = "true" *) reg [P-1:0] w_rgray1_t [0:N_TOP-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] r_gray_t     [0:N_TOP-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] r_gray_p1_t  [0:N_TOP-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] r_bin_p1_t   [0:N_TOP-1];
	(* ASYNC_REG = "TRUE", keep = "true", dont_touch = "true" *) reg [P-1:0] r_wgray1_t [0:N_TOP-1];
	(* keep = "true", dont_touch = "true" *) reg [N_MID-1:0] w_rdy_m;
	(* keep = "true", dont_touch = "true" *) reg [N_MID-1:0] r_hd_m;

	(* keep = "true", dont_touch = "true" *) reg [P-1:0] w_gray_q     [0:N_QUAD-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] w_gray_p1_q  [0:N_QUAD-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] w_bin_p1_q   [0:N_QUAD-1];
	(* ASYNC_REG = "TRUE", keep = "true", dont_touch = "true" *) reg [P-1:0] w_rgray1_q [0:N_QUAD-1];
	(* keep = "true", dont_touch = "true" *) reg [N_QUAD-1:0] w_rdy_qg, w_rdy_qp, w_rdy_qb, w_rdy_qm, w_rdy_qq;

	(* keep = "true", dont_touch = "true" *) reg [P-1:0] r_gray_q     [0:N_QUAD-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] r_gray_p1_q  [0:N_QUAD-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] r_bin_p1_q   [0:N_QUAD-1];
	(* ASYNC_REG = "TRUE", keep = "true", dont_touch = "true" *) reg [P-1:0] r_wgray1_q [0:N_QUAD-1];
	(* keep = "true", dont_touch = "true" *) reg [N_QUAD-1:0] r_hd_qg, r_hd_qp, r_hd_qb, r_hd_qm, r_hd_qq;

	(* keep = "true", dont_touch = "true" *) reg [DEPTH_LOG2-1:0] w_bin_g  [0:N_GRP-1];
	(* keep = "true", dont_touch = "true" *) reg [DEPTH_LOG2-1:0] r_bin_g  [0:N_GRP-1];
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0] w_rdy_g, w_rdy_gblo, w_rdy_gbhi;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0] r_hd_g,  r_hd_gblo,  r_hd_gbhi;

	wire [N_TOP-1:0]  t_w_push, t_ram_ren;
	wire [N_TOP-1:0]  t_w_ready_nxt, t_r_hd_nxt;
	wire [N_MID-1:0]  m_w_push, m_ram_ren;
	wire [N_QUAD-1:0] q_w_push_g, q_w_push_q, q_ram_ren_g, q_ram_ren_q;
	wire [N_QUAD-1:0] q_w_ready_nxt, q_r_hd_nxt;
	wire [P-1:0]      w_bin_p2_t [0:N_TOP-1];
	wire [P-1:0]      w_gray_p2_t [0:N_TOP-1];
	wire [P-1:0]      r_bin_p2_t [0:N_TOP-1];
	wire [P-1:0]      r_gray_p2_t [0:N_TOP-1];
	wire [P-1:0]      w_bin_p2_q [0:N_QUAD-1];
	wire [P-1:0]      w_gray_p2_q [0:N_QUAD-1];
	wire [P-1:0]      r_bin_p2_q [0:N_QUAD-1];
	wire [P-1:0]      r_gray_p2_q [0:N_QUAD-1];
	wire [N_GRP-1:0]  g_w_push, g_ram_ren;

	genvar gt, gm, gq, gg, gb;
	generate
		for (gt = 0; gt < N_TOP; gt = gt + 1) begin : g_top
			wire unused_wt_co, unused_rt_co;
			am_add #(.W(P)) u_wt_bin (
				.a(w_bin_p1_t[gt]), .b({P{1'b0}}), .ci(1'b1), .s(w_bin_p2_t[gt]), .co(unused_wt_co)
			);
			am_add #(.W(P)) u_rt_bin (
				.a(r_bin_p1_t[gt]), .b({P{1'b0}}), .ci(1'b1), .s(r_bin_p2_t[gt]), .co(unused_rt_co)
			);
			assign w_gray_p2_t[gt] = w_bin_p2_t[gt] ^ (w_bin_p2_t[gt] >> 1);
			assign r_gray_p2_t[gt] = r_bin_p2_t[gt] ^ (r_bin_p2_t[gt] >> 1);
			wire t_fs = pre_fs_t[gt] || r_ready;
			assign t_w_push[gt]  = w_valid && w_rdy_t[gt];
			assign t_ram_ren[gt] = r_hd_t[gt] && t_fs;
			wire t_w_push_g = w_valid && w_rdy_tg[gt];
			wire t_w_push_p = w_valid && w_rdy_tp[gt];
			wire t_w_push_b = w_valid && w_rdy_tb[gt];
			wire t_ram_ren_g = r_hd_tg[gt] && t_fs;
			wire t_ram_ren_p = r_hd_tp[gt] && t_fs;
			wire t_ram_ren_b = r_hd_tb[gt] && t_fs;
			wire [P-1:0] t_fg_nxt = {~w_rgray1_t[gt][P-1:P-2], w_rgray1_t[gt][P-3:0]};
			wire t_w_rdy_0 = (w_gray_t[gt]    != t_fg_nxt);
			wire t_w_rdy_1 = (w_gray_p1_t[gt] != t_fg_nxt);
			assign t_w_ready_nxt[gt] = t_w_push_g ? t_w_rdy_1 : t_w_rdy_0;
			wire t_r_hd_0 = (r_gray_t[gt]    != r_wgray1_t[gt]);
			wire t_r_hd_1 = (r_gray_p1_t[gt] != r_wgray1_t[gt]);
			assign t_r_hd_nxt[gt] = t_ram_ren_g ? t_r_hd_1 : t_r_hd_0;
			always @(posedge w_clk) begin
				if (!w_rst_n) begin
					w_gray_t[gt]    <= {P{1'b0}};
					w_rgray1_t[gt]  <= {P{1'b0}};
					w_gray_p1_t[gt] <= {{(P-1){1'b0}}, 1'b1};
					w_bin_p1_t[gt]  <= {{(P-1){1'b0}}, 1'b1};
					w_rdy_t[gt]     <= 1'b1;
					w_rdy_tg[gt]    <= 1'b1;
					w_rdy_tp[gt]    <= 1'b1;
					w_rdy_tb[gt]    <= 1'b1;
				end else begin
					if (t_w_push_g) w_gray_t[gt]    <= w_gray_p1_t[gt];
					if (t_w_push_p) w_gray_p1_t[gt] <= w_gray_p2_t[gt];
					if (t_w_push_b) w_bin_p1_t[gt]  <= w_bin_p2_t[gt];
					w_rgray1_t[gt] <= r_gray_t[gt];
					w_rdy_t[gt]    <= t_w_ready_nxt[gt];
					w_rdy_tg[gt]   <= t_w_ready_nxt[gt];
					w_rdy_tp[gt]   <= t_w_ready_nxt[gt];
					w_rdy_tb[gt]   <= t_w_ready_nxt[gt];
				end
			end
			always @(posedge r_clk) begin
				if (!r_rst_n) begin
					r_gray_t[gt]    <= {P{1'b0}};
					r_wgray1_t[gt]  <= {P{1'b0}};
					r_gray_p1_t[gt] <= {{(P-1){1'b0}}, 1'b1};
					r_bin_p1_t[gt]  <= {{(P-1){1'b0}}, 1'b1};
					r_hd_t[gt]      <= 1'b0;
					r_hd_tg[gt]     <= 1'b0;
					r_hd_tp[gt]     <= 1'b0;
					r_hd_tb[gt]     <= 1'b0;
					pre_fs_t[gt]    <= 1'b1;
				end else begin
					if (t_ram_ren_g) r_gray_t[gt]    <= r_gray_p1_t[gt];
					if (t_ram_ren_p) r_gray_p1_t[gt] <= r_gray_p2_t[gt];
					if (t_ram_ren_b) r_bin_p1_t[gt]  <= r_bin_p2_t[gt];
					r_wgray1_t[gt] <= w_gray_t[gt];
					r_hd_t[gt]     <= t_r_hd_nxt[gt];
					r_hd_tg[gt]    <= t_r_hd_nxt[gt];
					r_hd_tp[gt]    <= t_r_hd_nxt[gt];
					r_hd_tb[gt]    <= t_r_hd_nxt[gt];
					pre_fs_t[gt]   <= !occ_nxt[1];
				end
			end
		end

		for (gm = 0; gm < N_MID; gm = gm + 1) begin : g_mid
			localparam integer TIDX = gm / TOP_SZ;
			assign m_w_push[gm]  = t_w_push[TIDX]  && w_rdy_m[gm];
			assign m_ram_ren[gm] = t_ram_ren[TIDX] && r_hd_m[gm];
			always @(posedge w_clk) begin
				if (!w_rst_n) w_rdy_m[gm] <= 1'b1;
				else          w_rdy_m[gm] <= t_w_ready_nxt[TIDX];
			end
			always @(posedge r_clk) begin
				if (!r_rst_n) r_hd_m[gm] <= 1'b0;
				else          r_hd_m[gm] <= t_r_hd_nxt[TIDX];
			end
		end

		for (gq = 0; gq < N_QUAD; gq = gq + 1) begin : g_quad
			localparam integer MIDX = gq / MID_SZ;
			wire unused_wq_co, unused_rq_co;
			am_add #(.W(P)) u_wq_bin (
				.a(w_bin_p1_q[gq]), .b({P{1'b0}}), .ci(1'b1), .s(w_bin_p2_q[gq]), .co(unused_wq_co)
			);
			am_add #(.W(P)) u_rq_bin (
				.a(r_bin_p1_q[gq]), .b({P{1'b0}}), .ci(1'b1), .s(r_bin_p2_q[gq]), .co(unused_rq_co)
			);
			assign w_gray_p2_q[gq] = w_bin_p2_q[gq] ^ (w_bin_p2_q[gq] >> 1);
			assign r_gray_p2_q[gq] = r_bin_p2_q[gq] ^ (r_bin_p2_q[gq] >> 1);
			assign q_w_push_g[gq]  = m_w_push[MIDX]  && w_rdy_qg[gq];
			assign q_w_push_q[gq]  = m_w_push[MIDX]  && w_rdy_qq[gq];
			assign q_ram_ren_g[gq] = m_ram_ren[MIDX] && r_hd_qg[gq];
			assign q_ram_ren_q[gq] = m_ram_ren[MIDX] && r_hd_qq[gq];
			wire q_w_push_p  = m_w_push[MIDX]  && w_rdy_qp[gq];
			wire q_w_push_b  = m_w_push[MIDX]  && w_rdy_qb[gq];
			wire q_w_push_m  = m_w_push[MIDX]  && w_rdy_qm[gq];
			wire q_ram_ren_p = m_ram_ren[MIDX] && r_hd_qp[gq];
			wire q_ram_ren_b = m_ram_ren[MIDX] && r_hd_qb[gq];
			wire q_ram_ren_m = m_ram_ren[MIDX] && r_hd_qm[gq];
			wire [P-1:0] q_fg_nxt = {~w_rgray1_q[gq][P-1:P-2], w_rgray1_q[gq][P-3:0]};
			wire q_w_rdy_0 = (w_gray_q[gq]    != q_fg_nxt);
			wire q_w_rdy_1 = (w_gray_p1_q[gq] != q_fg_nxt);
			assign q_w_ready_nxt[gq] = q_w_push_m ? q_w_rdy_1 : q_w_rdy_0;
			wire q_r_hd_0 = (r_gray_q[gq]    != r_wgray1_q[gq]);
			wire q_r_hd_1 = (r_gray_p1_q[gq] != r_wgray1_q[gq]);
			assign q_r_hd_nxt[gq] = q_ram_ren_m ? q_r_hd_1 : q_r_hd_0;
			always @(posedge w_clk) begin
				if (!w_rst_n) begin
					w_gray_q[gq]    <= {P{1'b0}};
					w_rgray1_q[gq]  <= {P{1'b0}};
					w_gray_p1_q[gq] <= {{(P-1){1'b0}}, 1'b1};
					w_bin_p1_q[gq]  <= {{(P-1){1'b0}}, 1'b1};
					w_rdy_qg[gq]    <= 1'b1;
					w_rdy_qp[gq]    <= 1'b1;
					w_rdy_qb[gq]    <= 1'b1;
					w_rdy_qm[gq]    <= 1'b1;
					w_rdy_qq[gq]    <= 1'b1;
				end else begin
					if (q_w_push_g[gq]) w_gray_q[gq]    <= w_gray_p1_q[gq];
					if (q_w_push_p)     w_gray_p1_q[gq] <= w_gray_p2_q[gq];
					if (q_w_push_b)     w_bin_p1_q[gq]  <= w_bin_p2_q[gq];
					w_rgray1_q[gq] <= r_gray_q[gq];
					w_rdy_qg[gq]   <= q_w_ready_nxt[gq];
					w_rdy_qp[gq]   <= q_w_ready_nxt[gq];
					w_rdy_qb[gq]   <= q_w_ready_nxt[gq];
					w_rdy_qm[gq]   <= q_w_ready_nxt[gq];
					w_rdy_qq[gq]   <= q_w_ready_nxt[gq];
				end
			end
			always @(posedge r_clk) begin
				if (!r_rst_n) begin
					r_gray_q[gq]    <= {P{1'b0}};
					r_wgray1_q[gq]  <= {P{1'b0}};
					r_gray_p1_q[gq] <= {{(P-1){1'b0}}, 1'b1};
					r_bin_p1_q[gq]  <= {{(P-1){1'b0}}, 1'b1};
					r_hd_qg[gq]     <= 1'b0;
					r_hd_qp[gq]     <= 1'b0;
					r_hd_qb[gq]     <= 1'b0;
					r_hd_qm[gq]     <= 1'b0;
					r_hd_qq[gq]     <= 1'b0;
				end else begin
					if (q_ram_ren_g[gq]) r_gray_q[gq]    <= r_gray_p1_q[gq];
					if (q_ram_ren_p)     r_gray_p1_q[gq] <= r_gray_p2_q[gq];
					if (q_ram_ren_b)     r_bin_p1_q[gq]  <= r_bin_p2_q[gq];
					r_wgray1_q[gq] <= w_gray_q[gq];
					r_hd_qg[gq]    <= q_r_hd_nxt[gq];
					r_hd_qp[gq]    <= q_r_hd_nxt[gq];
					r_hd_qb[gq]    <= q_r_hd_nxt[gq];
					r_hd_qm[gq]    <= q_r_hd_nxt[gq];
					r_hd_qq[gq]    <= q_r_hd_nxt[gq];
				end
			end
		end

		for (gg = 0; gg < N_GRP; gg = gg + 1) begin : g_grp
			localparam integer QIDX = gg / Q_SZ;
			assign g_w_push[gg]  = q_w_push_q[QIDX]  && w_rdy_g[gg];
			assign g_ram_ren[gg] = q_ram_ren_q[QIDX] && r_hd_g[gg];
			wire g_w_push_blo  = q_w_push_q[QIDX]  && w_rdy_gblo[gg];
			wire g_w_push_bhi  = q_w_push_q[QIDX]  && w_rdy_gbhi[gg];
			wire g_ram_ren_blo = q_ram_ren_q[QIDX] && r_hd_gblo[gg];
			wire g_ram_ren_bhi = q_ram_ren_q[QIDX] && r_hd_gbhi[gg];
			always @(posedge w_clk) begin
				if (!w_rst_n) begin
					w_bin_g[gg][BIN_LO-1:0] <= {BIN_LO{1'b0}};
					w_rdy_g[gg]    <= 1'b1;
					w_rdy_gblo[gg] <= 1'b1;
					w_rdy_gbhi[gg] <= 1'b1;
				end else begin
					if (g_w_push_blo)
						w_bin_g[gg][BIN_LO-1:0] <= w_bin_p1_q[QIDX][BIN_LO-1:0];
					w_rdy_g[gg]    <= q_w_ready_nxt[QIDX];
					w_rdy_gblo[gg] <= q_w_ready_nxt[QIDX];
					w_rdy_gbhi[gg] <= q_w_ready_nxt[QIDX];
				end
			end
			always @(posedge r_clk) begin
				if (!r_rst_n) begin
					r_bin_g[gg][BIN_LO-1:0] <= {BIN_LO{1'b0}};
					r_hd_g[gg]    <= 1'b0;
					r_hd_gblo[gg] <= 1'b0;
					r_hd_gbhi[gg] <= 1'b0;
				end else begin
					if (g_ram_ren_blo)
						r_bin_g[gg][BIN_LO-1:0] <= r_bin_p1_q[QIDX][BIN_LO-1:0];
					r_hd_g[gg]    <= q_r_hd_nxt[QIDX];
					r_hd_gblo[gg] <= q_r_hd_nxt[QIDX];
					r_hd_gbhi[gg] <= q_r_hd_nxt[QIDX];
				end
			end
			if (DEPTH_LOG2 > BIN_LO) begin : g_bin_hi
				always @(posedge w_clk) begin
					if (!w_rst_n)
						w_bin_g[gg][DEPTH_LOG2-1:BIN_LO] <= {(DEPTH_LOG2 - BIN_LO){1'b0}};
					else if (g_w_push_bhi)
						w_bin_g[gg][DEPTH_LOG2-1:BIN_LO] <= w_bin_p1_q[QIDX][DEPTH_LOG2-1:BIN_LO];
				end
				always @(posedge r_clk) begin
					if (!r_rst_n)
						r_bin_g[gg][DEPTH_LOG2-1:BIN_LO] <= {(DEPTH_LOG2 - BIN_LO){1'b0}};
					else if (g_ram_ren_bhi)
						r_bin_g[gg][DEPTH_LOG2-1:BIN_LO] <= r_bin_p1_q[QIDX][DEPTH_LOG2-1:BIN_LO];
				end
			end else begin : g_bin_hi_un
				wire unused_bhi = g_w_push_bhi & g_ram_ren_bhi;
			end
		end

		for (gb = 0; gb < N_BANK; gb = gb + 1) begin : g_bank
			localparam integer GIDX = gb / GRP_SZ;
			localparam integer LO = gb * SL_W;
			localparam integer HI = ((gb + 1) * SL_W > W) ? (W - 1) : ((gb + 1) * SL_W - 1);
			localparam integer SW = HI - LO + 1;
			(* ram_style = "block" *) reg [SW-1:0] mem_b [0:(1 << DEPTH_LOG2) - 1];
			reg [SW-1:0] rdata_b;
			always @(posedge w_clk) begin
				if (g_w_push[GIDX])
					mem_b[w_bin_g[GIDX]] <= w_data[LO +: SW];
			end
			always @(posedge r_clk) begin
				if (g_ram_ren[GIDX])
					rdata_b <= mem_b[r_bin_g[GIDX]];
			end
			assign ram_rdata[LO +: SW] = rdata_b;
		end
	endgenerate

	// -------------------------------------------------------------
	// FWFT Skid Buffer Instance
	// -------------------------------------------------------------
	am_skid #(
		.WIDTH(W)
	) u_skid (
		.clk(r_clk),
		.rst_n(r_rst_n),
		.in_valid(ram_rvalid),
		.in_ready(skid_in_ready),
		.in_data(ram_rdata),
		.out_valid(r_valid),
		.out_ready(r_ready),
		.out_data(r_data)
	);

	// -------------------------------------------------------------
	// Watermark calculation (r_clk domain, registered G2B + registered BRAM diff + 3:2 buf_count)
	// -------------------------------------------------------------
	wire [P-1:0] w_bin_in_rclk;
	assign w_bin_in_rclk[P-1] = r_wgray2[P-1];
	genvar gi;
	generate
		for (gi = 0; gi < P - 1; gi = gi + 1) begin : g2b
			assign w_bin_in_rclk[gi] = ^r_wgray2[P-1:gi];
		end
	endgenerate

	reg [P-1:0] r_wbin_sync;
	reg [P-1:0] r_bram_cnt;
	(* keep = "true", dont_touch = "true" *) reg r_hd_br_hi, pre_fs_br_hi;
	wire ram_ren_br_hi = r_hd_br_hi && (pre_fs_br_hi || r_ready);
	wire [P-1:0] r_bram_diff_0, r_bram_diff_1;
	wire [1:0] unused_bram_bo;
	am_sub #(.W(P)) u_bram_diff0 (
		.a(r_wbin_sync), .b(r_bin),    .bi(1'b0), .d(r_bram_diff_0), .bo(unused_bram_bo[0])
	);
	am_sub #(.W(P)) u_bram_diff1 (
		.a(r_wbin_sync), .b(r_bin_p1), .bi(1'b0), .d(r_bram_diff_1), .bo(unused_bram_bo[1])
	);
	wire [P-1:0] r_bram_diff_next = {
		ram_ren_br_hi ? r_bram_diff_1[P-1:P/2] : r_bram_diff_0[P-1:P/2],
		ram_ren_br    ? r_bram_diff_1[P/2-1:0] : r_bram_diff_0[P/2-1:0]
	};
	always @(posedge r_clk) begin
		if (!r_rst_n) begin
			r_wbin_sync  <= {P{1'b0}};
			r_bram_cnt   <= {P{1'b0}};
			r_hd_br_hi   <= 1'b0;
			pre_fs_br_hi <= 1'b1;
		end else begin
			r_wbin_sync  <= w_bin_in_rclk;
			r_bram_cnt   <= r_bram_diff_next;
			r_hd_br_hi   <= r_hd_nxt;
			pre_fs_br_hi <= !occ_nxt[1];
		end
	end

	wire skid_full = !skid_in_ready;
	wire [1:0] buf_count = {
		(r_valid & skid_full) | (r_valid & ram_rvalid) | (skid_full & ram_rvalid),
		r_valid ^ skid_full ^ ram_rvalid
	};

	wire [P-1:0] total_count;
	wire unused_tot_co;
	am_add #(.W(P)) u_tot_count (
		.a(r_bram_cnt), .b({{(P-2){1'b0}}, buf_count}), .ci(1'b0), .s(total_count), .co(unused_tot_co)
	);

	assign r_count = total_count;
`else
	// Dual-port Block RAM inferable memory array
	(* ram_style = "block" *) reg [W-1:0] mem [0:(1 << DEPTH_LOG2) - 1];

	// -------------------------------------------------------------
	// Write side (w_clk domain)
	// -------------------------------------------------------------
	reg [P-1:0] w_bin;
	reg [P-1:0] w_gray;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] w_rgray1;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] w_rgray2;

	wire w_push = w_valid && w_ready;
	wire [P-1:0] w_bin_next;
	wire unused_w_co;
	am_add #(.W(P)) u_w_bin (
		.a(w_bin), .b({P{1'b0}}), .ci(w_push), .s(w_bin_next), .co(unused_w_co)
	);
	wire [P-1:0] w_gray_next = w_bin_next ^ (w_bin_next >> 1);

	// Full condition: write Gray equals read Gray with top 2 bits inverted
	wire [P-1:0] full_gray = {~w_rgray2[P-1:P-2], w_rgray2[P-3:0]};
	assign w_ready = (w_gray != full_gray);

	always @(posedge w_clk) begin
		if (w_push)
			mem[w_bin[DEPTH_LOG2-1:0]] <= w_data;
	end

	always @(posedge w_clk) begin
		if (!w_rst_n) begin
			w_bin    <= {P{1'b0}};
			w_gray   <= {P{1'b0}};
			w_rgray1 <= {P{1'b0}};
			w_rgray2 <= {P{1'b0}};
		end else begin
			w_bin    <= w_bin_next;
			w_gray   <= w_gray_next;
			w_rgray1 <= r_gray;
			w_rgray2 <= w_rgray1;
		end
	end

	// -------------------------------------------------------------
	// Read side (r_clk domain) - BRAM Synchronous Read
	// -------------------------------------------------------------
	reg [P-1:0] r_bin;
	reg [P-1:0] r_gray;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] r_wgray1;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] r_wgray2;

	// BRAM synchronous read registers
	reg [W-1:0] ram_rdata;
	reg         ram_rvalid;

	// Skid buffer interface signals
	wire skid_in_ready;

	// Skid buffer space tracking:
	// A new BRAM read can be launched if:
	// 1) Skid buffer is empty (!r_valid), OR
	// 2) Downstream is consuming an entry this cycle (r_ready), OR
	// 3) Skid buffer has room (skid_in_ready) AND no data is currently in-flight (!ram_rvalid).
	wire fetch_space = !r_valid || r_ready || (skid_in_ready && !ram_rvalid);
	wire bram_has_data = (r_gray != r_wgray2);
	wire ram_ren = bram_has_data && fetch_space;

	wire [P-1:0] r_bin_next;
	wire unused_r_co;
	am_add #(.W(P)) u_r_bin (
		.a(r_bin), .b({P{1'b0}}), .ci(ram_ren), .s(r_bin_next), .co(unused_r_co)
	);
	wire [P-1:0] r_gray_next = r_bin_next ^ (r_bin_next >> 1);

	// Synchronous BRAM read data register
	always @(posedge r_clk) begin
		if (ram_ren)
			ram_rdata <= mem[r_bin[DEPTH_LOG2-1:0]];
	end

	// Valid tracker for synchronous BRAM read
	always @(posedge r_clk) begin
		if (!r_rst_n)
			ram_rvalid <= 1'b0;
		else
			ram_rvalid <= ram_ren;
	end

	always @(posedge r_clk) begin
		if (!r_rst_n) begin
			r_bin    <= {P{1'b0}};
			r_gray   <= {P{1'b0}};
			r_wgray1 <= {P{1'b0}};
			r_wgray2 <= {P{1'b0}};
		end else begin
			r_bin    <= r_bin_next;
			r_gray   <= r_gray_next;
			r_wgray1 <= w_gray;
			r_wgray2 <= r_wgray1;
		end
	end

	// -------------------------------------------------------------
	// FWFT Skid Buffer Instance
	// -------------------------------------------------------------
	am_skid #(
		.WIDTH(W)
	) u_skid (
		.clk(r_clk),
		.rst_n(r_rst_n),
		.in_valid(ram_rvalid),
		.in_ready(skid_in_ready),
		.in_data(ram_rdata),
		.out_valid(r_valid),
		.out_ready(r_ready),
		.out_data(r_data)
	);

	// -------------------------------------------------------------
	// Watermark calculation (r_clk domain)
	// -------------------------------------------------------------
	// Convert synchronized write Gray pointer to binary
	wire [P-1:0] w_bin_in_rclk;
	assign w_bin_in_rclk[P-1] = r_wgray2[P-1];
	genvar gi;
	generate
		for (gi = 0; gi < P - 1; gi = gi + 1) begin : g2b
			assign w_bin_in_rclk[gi] = ^r_wgray2[P-1:gi];
		end
	endgenerate

	// Entries in BRAM: (w_bin_in_rclk - r_bin)
	wire [P-1:0] bram_count;
	wire unused_bram_bo;
	am_sub #(.W(P)) u_bram_count (
		.a(w_bin_in_rclk), .b(r_bin), .bi(1'b0), .d(bram_count), .bo(unused_bram_bo)
	);

	// Entries in skid buffer: 0, 1, or 2
	wire [1:0] skid_entries = {!skid_in_ready, (r_valid ^ !skid_in_ready)};

	// Total entries in buffer and read pipeline (skid_entries + ram_rvalid)
	wire [1:0] buf_count;
	wire unused_buf_co;
	am_add #(.W(2)) u_buf_count (
		.a(skid_entries), .b(2'b00), .ci(ram_rvalid), .s(buf_count), .co(unused_buf_co)
	);

	// Total FIFO watermark: bram_count + buf_count
	wire [P-1:0] total_count;
	wire unused_tot_co;
	am_add #(.W(P)) u_tot_count (
		.a(bram_count), .b({{(P-2){1'b0}}, buf_count}), .ci(1'b0), .s(total_count), .co(unused_tot_co)
	);

	assign r_count = total_count;
`endif

endmodule

`default_nettype wire
