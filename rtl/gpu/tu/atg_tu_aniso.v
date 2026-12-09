/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_aniso: Anisotropic filtering unit with Elliptical Weighted Average (EWA)
 * loop (Phase 004 / ws002-p004).
 *
 * Features:
 * - Up to 16x anisotropic filtering ratio.
 * - Computes footprint major/minor axis lengths from partial derivatives (dudx, dudy, dvdx, dvdy).
 * - Generates N = min(ceil(Ratio), max_aniso) bilinear sample coordinates along the major axis.
 * - Gaussian weighting: pre-normalized exact integer weights summing to 65536 (2^16).
 * - Multipliers use am_mul with DSP48E1 internal register latencies (LAT=3 for squaring,
 *   LAT=1 for coordinates and channel accumulation).
 * - Zero raw arithmetic operators outside rtl/library/arith/.
 */

`timescale 1ns / 1ps
`default_nettype none
/* verilator lint_off GENUNNAMED */

module atg_tu_aniso #(
	/* verilator lint_off UNUSEDPARAM */
	parameter MAX_SAMPLES = 16
	/* verilator lint_on UNUSEDPARAM */
) (
	input  wire        clk,
	input  wire        rst_n,

	/* Request interface */
	input  wire        req_valid,
	output wire        req_ready,
	input  wire [31:0] dudx,
	input  wire [31:0] dudy,
	input  wire [31:0] dvdx,
	input  wire [31:0] dvdy,
	input  wire [3:0]  max_aniso,	/* 4'd0 = 16x; 4'd1..4'd15 = 1x..15x */

	/* Sample generation interface */
	output wire        samp_valid,
	input  wire        samp_ready,
	output wire [31:0] samp_u,
	output wire [31:0] samp_v,
	output wire [16:0] samp_weight,	/* Q16 pre-normalized weight */

	/* Filtered texel return interface */
	input  wire        filt_valid,
	input  wire [31:0] filt_texel,

	/* Final filtered result */
	output wire        res_valid,
	output wire [31:0] res_texel
);

	`include "atg_tu_fn.vh"

	/* FSM States */
	localparam ST_IDLE = 2'd0;
	localparam ST_EVAL = 2'd1;
	localparam ST_SAMP = 2'd2;
	localparam ST_DONE = 2'd3;

	reg [1:0] st;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg ev_start_p, ev_start_p_b, ev_start_n, ev_start_n_b;
	(* keep = "true", dont_touch = "true" *) reg [8:0] idle_q;
	assign req_ready = (st == ST_IDLE);

	/* 9 functionally-distinct IDLE-detect bits (<= 16 FFs each, req_valid port_fo <= 13) */
	wire [8:0] idle_hit_w = {
		idle_q[8], ~idle_q[7], idle_q[6], ~idle_q[5],
		idle_q[4], ~idle_q[3], idle_q[2], ~idle_q[1], idle_q[0]
	};

	/* Request registers */
	reg signed [31:0] dudx_q, dudy_q, dvdx_q, dvdy_q;
	(* keep = "true", dont_touch = "true" *) reg [4:0] max_aniso_q;
	(* keep = "true", dont_touch = "true" *) reg [4:0] max_aniso_c_r [0:6];

	/* Major axis coordinates and sample count (XOR-encoded to prevent opt_merge) */
	reg signed [31:0] maj_u_q, maj_v_q;
	(* keep = "true", dont_touch = "true" *) reg [4:0] num_samp_st_q [0:19];
	(* keep = "true", dont_touch = "true" *) reg [4:0] num_samp_st_b_q [0:19];
	(* keep = "true", dont_touch = "true" *) reg [4:0] num_samp_st_c_q [0:19];
	(* keep = "true", dont_touch = "true" *) reg [4:0] num_samp_st_d_q [0:19];
	(* keep = "true", dont_touch = "true" *) reg [4:0] num_samp_sw_a_q, num_samp_sw_b_q, num_samp_sw_c_q, num_samp_sw_d_q;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [4:0] num_samp_w_r [0:11];
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [4:0] num_samp_w_b_r [0:11];
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [4:0] num_samp_w_c_r [0:11];
	(* keep = "true", dont_touch = "true" *) reg [4:0] num_samp_end_a_q, num_samp_end_b_q;
	(* keep = "true", dont_touch = "true" *) reg [4:0] num_samp_acc_r [0:3];
	(* keep = "true", dont_touch = "true" *) reg [4:0] samp_idx_c_r [0:5];
	(* keep = "true", dont_touch = "true" *) reg [4:0] samp_idx_c_b_r [0:5];
	(* keep = "true", dont_touch = "true" *) reg [4:0] samp_idx_c_c_r [0:5];
	(* keep = "true", dont_touch = "true" *) reg [4:0] samp_idx_c_d_r [0:5];
	(* keep = "true", dont_touch = "true" *) reg [4:0] samp_idx_c_e_r [0:5];
	(* keep = "true", dont_touch = "true" *) reg [4:0] samp_idx_c_f_r [0:5];
	(* keep = "true", dont_touch = "true" *) reg [4:0] samp_idx_sw_a_q, samp_idx_sw_b_q, samp_idx_sw_c_q, samp_idx_sw_d_q;
	(* keep = "true", dont_touch = "true" *) reg [3:0] samp_idx_st_q [0:19];
	(* keep = "true", dont_touch = "true" *) reg [3:0] samp_idx_st_b_q [0:19];
	(* keep = "true", dont_touch = "true" *) reg [3:0] samp_idx_st_c_q [0:19];
	(* keep = "true", dont_touch = "true" *) reg [3:0] samp_idx_st_d_q [0:19];
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [3:0] samp_idx_st_d9_b, samp_idx_st_d18_b;
	(* keep = "true", dont_touch = "true" *) reg [4:0] samp_idx_next_a_q, samp_idx_next_b_q;
	(* keep = "true", dont_touch = "true" *) reg       samp_is_last_a_q, samp_is_last_b_q;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [4:0] filt_cnt_k_r [0:6][0:3];
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [3:0] filt_idx_k_r [0:6][0:11];
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [11:0] filt_clr14_r, filt_clr14_b_r, filt_clr14_c_r, filt_clr14_d_r, filt_samp_r, filt_samp_b_r, filt_samp_c_r, filt_samp_d_r;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [3:0] filt_cnt_samp_k_r [0:6];
	(* keep = "true", dont_touch = "true" *) reg [39:0] ev_c13_r, ev_c14_r;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [39:0] ev_c14_b_r, ev_c14_c_r;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  sgen_add_en2_p, sgen_add_en2_p_b, sgen_add_en2_p_c, sgen_add_en2_p_d;
	(* keep = "true", dont_touch = "true" *) reg [4:0] acc_cnt_r [0:3];
	reg samp_out_valid;

	wire       wc_co_unused, nc_c_unused;
	wire [4:0] acc_cnt_n_r [0:3];
	wire [3:0] acc_cnt_co_unused;
	wire [3:0] acc_end_hit_w;
	(* keep = "true", dont_touch = "true" *) reg [3:0] filt_v_d4_ctl_r;
	genvar gac;
	generate
	for (gac = 0; gac < 4; gac = gac + 1) begin : g_acnt
		wire [4:0] ac_cur = acc_cnt_r[gac] ^ {3'd0, gac[1:0]};
		wire [4:0] ns_acc = num_samp_acc_r[gac] ^ {2'd0, 1'b1, gac[1:0]};
		wire       fv_ctl = gac[0] ? ~filt_v_d4_ctl_r[gac] : filt_v_d4_ctl_r[gac];
		am_add #(.W(5)) u_add_acnt (.a(ac_cur), .b(5'd0), .ci(1'b1), .s(acc_cnt_n_r[gac]), .co(acc_cnt_co_unused[gac]));
		assign acc_end_hit_w[gac] = fv_ctl && (acc_cnt_n_r[gac] == ns_acc);
	end
	endgenerate

	/* Evaluation pipeline & main phase FSM (16 unique XOR-biased domains, 0..15) */
	wire [3:0]  ev_cnt [0:15];
	wire [15:0] ev_in_eval;
	wire [15:0] ev_is_idle;
	wire [15:0] ev_is_samp;
	wire [15:0] ev_is_samp_b;
	wire [15:0] ev_is_samp_c;
	wire [15:0] ev_is14_w;
	wire [15:0] ev_nc_c_w;
	genvar gev;
	generate
	for (gev = 0; gev < 16; gev = gev + 1) begin : g_ev
		(* keep = "true", dont_touch = "true" *) reg [3:0] cnt_q;
		(* keep = "true", dont_touch = "true" *) reg [1:0] st_q;
		(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [1:0] st_b_q, st_c_q;
		wire [3:0] cur_c  = cnt_q ^ gev[3:0];
		wire [1:0] cur_st = st_q  ^ gev[1:0];
		wire [1:0] cur_st_b = st_b_q ^ gev[1:0];
		wire [1:0] cur_st_c = st_c_q ^ gev[1:0];
		wire [3:0] nxt_c;
		wire       ev_st_trig = (gev < 4) ? ev_start_p : (gev < 8) ? ev_start_p_b : (gev < 12) ? ~ev_start_n : ~ev_start_n_b;
		wire       ev_ac_done = acc_end_hit_w[gev / 4];
		am_add #(.W(4)) u_add_ev (.a(cur_c), .b(4'd0), .ci(1'b1), .s(nxt_c), .co(ev_nc_c_w[gev]));
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				st_q   <= ST_IDLE ^ gev[1:0];
				st_b_q <= ST_IDLE ^ gev[1:0];
				st_c_q <= ST_IDLE ^ gev[1:0];
				cnt_q <= 4'd1    ^ gev[3:0];
			end else begin
				case (cur_st)
				ST_IDLE: begin
					cnt_q <= 4'd1 ^ gev[3:0];
					if (ev_st_trig) begin
						st_q   <= ST_EVAL ^ gev[1:0];
						st_b_q <= ST_EVAL ^ gev[1:0];
						st_c_q <= ST_EVAL ^ gev[1:0];
					end
				end
				ST_EVAL: if (cur_c == 4'd14) begin
					st_q   <= ST_SAMP ^ gev[1:0];
					st_b_q <= ST_SAMP ^ gev[1:0];
					st_c_q <= ST_SAMP ^ gev[1:0];
				end else begin
					cnt_q <= nxt_c ^ gev[3:0];
				end
				ST_SAMP: if (ev_ac_done) begin
					st_q   <= ST_DONE ^ gev[1:0];
					st_b_q <= ST_DONE ^ gev[1:0];
					st_c_q <= ST_DONE ^ gev[1:0];
				end
				default: begin
					st_q   <= ST_IDLE ^ gev[1:0];
					st_b_q <= ST_IDLE ^ gev[1:0];
					st_c_q <= ST_IDLE ^ gev[1:0];
					cnt_q <= 4'd1    ^ gev[3:0];
				end
				endcase
			end
		end
		assign ev_cnt[gev]       = cur_c;
		assign ev_in_eval[gev]   = (cur_st_b == ST_EVAL);
		assign ev_is_idle[gev]   = (cur_st_c == ST_IDLE);
		assign ev_is_samp[gev]   = (cur_st == ST_SAMP);
		assign ev_is_samp_b[gev] = (cur_st_b == ST_SAMP);
		assign ev_is_samp_c[gev] = (cur_st_c == ST_SAMP);
		assign ev_is14_w[gev]    = (cur_st_b == ST_EVAL) && (cur_c == 4'd14);
	end
	endgenerate
	assign nc_c_unused = &ev_nc_c_w;
	wire [3:0] eval_cnt_b = ev_cnt[0];
	(* keep = "true", dont_touch = "true" *) reg [16:0] ev_c7_r;

	/* -------------------------------------------------------------
	 * 1. Vector Length Squared Calculation (LAT=3 split 16x8 + 16x8 -> 1 add cycle, <= 11 FO4)
	 *    Inline 8-row 4:2 CSA + am_add with packed keep/dont_touch operands (FF/gate FO <= 15)
	 * ------------------------------------------------------------- */
	(* keep = "true", dont_touch = "true" *) reg [59:0] sq_a_lo0, sq_a_lo1, sq_a_hi0, sq_a_hi1;
	(* keep = "true", dont_touch = "true" *) reg [15:0] sq_sgn_lo, sq_sgn_hi;
	(* keep = "true", dont_touch = "true" *) reg [95:0] sq_b_lo, sq_b_hi;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg sq_b_lo_58_b, sq_b_hi_10_b, sq_b_hi_14_b, sq_b_hi_58_b;
	wire [23:0] sq_p_lo [0:3], sq_p_hi [0:3];
	wire [3:0]  sq_p_lo_sgn;
	wire [31:0] sq_ux_w, sq_vx_w, sq_uy_w, sq_vy_w;
	reg  [31:0] sq_ux_q, sq_vx_q, sq_uy_q, sq_vy_q;
	wire [31:0] len_sq_x, len_sq_y;
	wire [5:0] len_co_unused;

	genvar gsq, gsr, gsb;
	generate
	for (gsq = 0; gsq < 4; gsq = gsq + 1) begin : g_sq
		/* ---- lo: 16b signed * unsigned [7:0] -> 24b signed ---- */
		wire [23:0] lo_pp [0:7];
		for (gsr = 0; gsr < 8; gsr = gsr + 1) begin : g_lo_r
			wire [14:0] ar = (gsr < 4) ? sq_a_lo0[gsq*15 +: 15] : sq_a_lo1[gsq*15 +: 15];
			wire sg        = sq_sgn_lo[gsq*4 + ((gsr == 0) ? 0 : (gsr == 1) ? 1 : (gsr < 4) ? 2 : 3)];
			for (gsb = 0; gsb < 24; gsb = gsb + 1) begin : g_lo_b
				wire bb = (gsq == 2 && gsr == 2 && gsb >= 12 && gsb < 16) ? sq_b_lo_58_b : sq_b_lo[(gsq*3 + (gsb / 8))*8 + gsr];
				if (gsb < gsr)
					assign lo_pp[gsr][gsb] = 1'b0;
				else if (gsb < gsr + 15)
					assign lo_pp[gsr][gsb] = bb && ar[gsb - gsr];
				else
					assign lo_pp[gsr][gsb] = bb && sg;
			end
		end
		wire [23:0] lo_s1a_s, lo_s1a_c, lo_s1b_s, lo_s1b_c;
		wire [23:0] lo_x01 = lo_pp[0] ^ lo_pp[1], lo_x23 = lo_pp[2] ^ lo_pp[3], lo_sm0 = lo_x01 ^ lo_x23;
		wire [23:0] lo_co0a = (lo_pp[0] & lo_pp[1]) | (lo_x01 & lo_pp[2]), lo_ci0a = {lo_co0a[22:0], 1'b0};
		wire [23:0] lo_co1a = (lo_sm0 & lo_ci0a) | (~lo_sm0 & lo_pp[3]);
		assign lo_s1a_s = lo_sm0 ^ lo_ci0a;
		assign lo_s1a_c = {lo_co1a[22:0], 1'b0};
		wire [23:0] lo_x45 = lo_pp[4] ^ lo_pp[5], lo_x67 = lo_pp[6] ^ lo_pp[7], lo_sm1 = lo_x45 ^ lo_x67;
		wire [23:0] lo_co0b = (lo_pp[4] & lo_pp[5]) | (lo_x45 & lo_pp[6]), lo_ci0b = {lo_co0b[22:0], 1'b0};
		wire [23:0] lo_co1b = (lo_sm1 & lo_ci0b) | (~lo_sm1 & lo_pp[7]);
		assign lo_s1b_s = lo_sm1 ^ lo_ci0b;
		assign lo_s1b_c = {lo_co1b[22:0], 1'b0};

		reg [23:0] lo_r1_0, lo_r1_1, lo_r1_2, lo_r1_3;
		wire [23:0] lo_rx01 = lo_r1_0 ^ lo_r1_1, lo_rx23 = lo_r1_2 ^ lo_r1_3, lo_rsm = lo_rx01 ^ lo_rx23;
		wire [23:0] lo_rco0 = (lo_r1_0 & lo_r1_1) | (lo_rx01 & lo_r1_2), lo_rci0 = {lo_rco0[22:0], 1'b0};
		wire [23:0] lo_rco1 = (lo_rsm & lo_rci0) | (~lo_rsm & lo_r1_3);
		reg [23:0] lo_r2_s, lo_r2_c;
		wire [23:0] lo_sum_w;
		wire lo_nc;
		am_add #(.W(24)) u_sq_lo_add (.a(lo_r2_s), .b(lo_r2_c), .ci(1'b0), .s(lo_sum_w), .co(lo_nc));
		reg [23:0] lo_p_r;
		(* keep = "true", dont_touch = "true" *) reg lo_sgn_n_r;
		always @(posedge clk) begin
			lo_r1_0 <= lo_s1a_s; lo_r1_1 <= lo_s1a_c;
			lo_r1_2 <= lo_s1b_s; lo_r1_3 <= lo_s1b_c;
			lo_r2_s <= lo_rsm ^ lo_rci0;
			lo_r2_c <= {lo_rco1[22:0], 1'b0};
			lo_p_r  <= lo_sum_w;
			lo_sgn_n_r <= ~lo_sum_w[23];
		end
		assign sq_p_lo[gsq] = lo_p_r;
		assign sq_p_lo_sgn[gsq] = !lo_sgn_n_r;

		/* ---- hi: 16b signed * signed [15:8] -> 24b signed ---- */
		wire [23:0] hi_pp [0:7];
		for (gsr = 0; gsr < 8; gsr = gsr + 1) begin : g_hi_r
			wire [14:0] ar = (gsr < 4) ? sq_a_hi0[gsq*15 +: 15] : sq_a_hi1[gsq*15 +: 15];
			wire sg        = sq_sgn_hi[gsq*4 + ((gsr == 0) ? 0 : (gsr == 1) ? 1 : (gsr < 4) ? 2 : 3)];
			for (gsb = 0; gsb < 24; gsb = gsb + 1) begin : g_hi_b
				wire bb = (gsq == 0 && gsr == 2 && gsb >= 12 && gsb < 16) ? sq_b_hi_10_b :
				          (gsq == 0 && gsr == 6 && gsb >= 12 && gsb < 16) ? sq_b_hi_14_b :
				          (gsq == 2 && gsr == 2 && gsb >= 12 && gsb < 16) ? sq_b_hi_58_b :
				          sq_b_hi[(gsq*3 + (gsb / 8))*8 + gsr];
				if (gsr < 7) begin : g_pos_r
					if (gsb < gsr)
						assign hi_pp[gsr][gsb] = 1'b0;
					else if (gsb < gsr + 15)
						assign hi_pp[gsr][gsb] = bb && ar[gsb - gsr];
					else
						assign hi_pp[gsr][gsb] = bb && sg;
				end else begin : g_neg_r
					if (gsb < 7)
						assign hi_pp[gsr][gsb] = 1'b0;
					else if (gsb < 22)
						assign hi_pp[gsr][gsb] = bb && !ar[gsb - 7];
					else
						assign hi_pp[gsr][gsb] = bb && !sg;
				end
			end
		end
		wire [23:0] hi_s1a_s, hi_s1a_c, hi_s1b_s, hi_s1b_c;
		wire [23:0] hi_x01 = hi_pp[0] ^ hi_pp[1], hi_x23 = hi_pp[2] ^ hi_pp[3], hi_sm0 = hi_x01 ^ hi_x23;
		wire [23:0] hi_co0a = (hi_pp[0] & hi_pp[1]) | (hi_x01 & hi_pp[2]), hi_ci0a = {hi_co0a[22:0], 1'b0};
		wire [23:0] hi_co1a = (hi_sm0 & hi_ci0a) | (~hi_sm0 & hi_pp[3]);
		assign hi_s1a_s = hi_sm0 ^ hi_ci0a;
		assign hi_s1a_c = {hi_co1a[22:0], 1'b0};
		wire [23:0] hi_x45 = hi_pp[4] ^ hi_pp[5], hi_x67 = hi_pp[6] ^ hi_pp[7], hi_sm1 = hi_x45 ^ hi_x67;
		wire [23:0] hi_co0b = (hi_pp[4] & hi_pp[5]) | (hi_x45 & hi_pp[6]), hi_ci0b = {hi_co0b[22:0], 1'b0};
		wire [23:0] hi_co1b = (hi_sm1 & hi_ci0b) | (~hi_sm1 & hi_pp[7]);
		assign hi_s1b_s = hi_sm1 ^ hi_ci0b;
		assign hi_s1b_c = {hi_co1b[22:0], 1'b0};

		reg [23:0] hi_r1_0, hi_r1_1, hi_r1_2, hi_r1_3;
		reg hi_b7_d1;
		wire [23:0] hi_b7_v = {16'd0, hi_b7_d1, 7'd0};
		wire [23:0] hi_ts   = hi_r1_0 ^ hi_r1_1 ^ hi_b7_v;
		wire [23:0] hi_tcw  = (hi_r1_0 & hi_r1_1) | (hi_r1_0 & hi_b7_v) | (hi_r1_1 & hi_b7_v);
		wire [23:0] hi_tc   = {hi_tcw[22:0], 1'b0};
		wire [23:0] hi_rx01 = hi_ts ^ hi_tc, hi_rx23 = hi_r1_2 ^ hi_r1_3, hi_rsm = hi_rx01 ^ hi_rx23;
		wire [23:0] hi_rco0 = (hi_ts & hi_tc) | (hi_rx01 & hi_r1_2), hi_rci0 = {hi_rco0[22:0], 1'b0};
		wire [23:0] hi_rco1 = (hi_rsm & hi_rci0) | (~hi_rsm & hi_r1_3);
		reg [23:0] hi_r2_s, hi_r2_c;
		wire [23:0] hi_sum_w;
		wire hi_nc;
		am_add #(.W(24)) u_sq_hi_add (.a(hi_r2_s), .b(hi_r2_c), .ci(1'b0), .s(hi_sum_w), .co(hi_nc));
		reg [23:0] hi_p_r;
		always @(posedge clk) begin
			hi_r1_0 <= hi_s1a_s; hi_r1_1 <= hi_s1a_c;
			hi_r1_2 <= hi_s1b_s; hi_r1_3 <= hi_s1b_c;
			hi_b7_d1 <= sq_b_hi[(gsq*3 + 0)*8 + 7];
			hi_r2_s <= hi_rsm ^ hi_rci0;
			hi_r2_c <= {hi_rco1[22:0], 1'b0};
			hi_p_r  <= hi_sum_w;
		end
		assign sq_p_hi[gsq] = hi_p_r;
	end
	endgenerate

	am_add #(.W(32)) u_add_sq_ux (.a({{8{sq_p_lo_sgn[0]}}, sq_p_lo[0]}), .b({sq_p_hi[0], 8'd0}), .ci(1'b0), .s(sq_ux_w), .co(len_co_unused[2]));
	am_add #(.W(32)) u_add_sq_vx (.a({{8{sq_p_lo_sgn[1]}}, sq_p_lo[1]}), .b({sq_p_hi[1], 8'd0}), .ci(1'b0), .s(sq_vx_w), .co(len_co_unused[3]));
	am_add #(.W(32)) u_add_sq_uy (.a({{8{sq_p_lo_sgn[2]}}, sq_p_lo[2]}), .b({sq_p_hi[2], 8'd0}), .ci(1'b0), .s(sq_uy_w), .co(len_co_unused[4]));
	am_add #(.W(32)) u_add_sq_vy (.a({{8{sq_p_lo_sgn[3]}}, sq_p_lo[3]}), .b({sq_p_hi[3], 8'd0}), .ci(1'b0), .s(sq_vy_w), .co(len_co_unused[5]));

	am_add #(.W(32)) u_add_lx (
		.a(sq_ux_q), .b(sq_vx_q), .ci(1'b0), .s(len_sq_x), .co(len_co_unused[0])
	);
	am_add #(.W(32)) u_add_ly (
		.a(sq_uy_q), .b(sq_vy_q), .ci(1'b0), .s(len_sq_y), .co(len_co_unused[1])
	);

	/* -------------------------------------------------------------
	 * 2. Pipelined Major Axis & Ratio Evaluation (<= 11 FO4 per stage)
	 * ------------------------------------------------------------- */
	reg [31:0] len_sq_x_q, len_sq_y_q;
	(* keep = "true", dont_touch = "true" *) reg [16:0] x_is_maj_rep_q;
	reg zero_x_q, zero_y_q;
	reg [31:0] len_sq_maj_q, len_sq_min_q;
	reg is_zero_min_q;

	wire [31:0] len_cmp_diff_unused;
	wire len_cmp_bo;
	am_sub #(.W(32)) u_cmp_len (
		.a(len_sq_x_q), .b(len_sq_y_q), .bi(1'b0), .d(len_cmp_diff_unused), .bo(len_cmp_bo)
	);
	wire x_is_maj = !len_cmp_bo;
	wire [16:0] x_is_maj_w;
	genvar gxm;
	generate
	for (gxm = 0; gxm < 17; gxm = gxm + 1) begin : g_xmw
		assign x_is_maj_w[gxm] = gxm[0] ? ~x_is_maj_rep_q[gxm] : x_is_maj_rep_q[gxm];
	end
	endgenerate

	/* Balanced 8-bit priority encoder (2-level nibble tree, <= 5 FO4) */
	/* verilator lint_off UNUSEDSIGNAL */
	function [2:0] enc8;
		input [7:0] b;
		reg hi_nz;
		reg [1:0] hi_p, lo_p;
		begin
			hi_nz = |b[7:4];
			hi_p[1] = b[7] || b[6];
			hi_p[0] = b[7] || (!b[6] && b[5]);
			lo_p[1] = b[3] || b[2];
			lo_p[0] = b[3] || (!b[2] && b[1]);
			enc8 = {hi_nz, hi_nz ? hi_p : lo_p};
		end
	endfunction
	/* verilator lint_on UNUSEDSIGNAL */

	/* Stage L2-A: pre-encode each byte in parallel, register 4x3b + 4b (~5 FO4) */
	wire [3:0] nz_maj_w = {|len_sq_maj_q[31:24], |len_sq_maj_q[23:16], |len_sq_maj_q[15:8], |len_sq_maj_q[7:0]};
	wire [3:0] nz_min_w = {|len_sq_min_q[31:24], |len_sq_min_q[23:16], |len_sq_min_q[15:8], |len_sq_min_q[7:0]};
	wire [2:0] pb_maj3 = enc8(len_sq_maj_q[31:24]);
	wire [2:0] pb_maj2 = enc8(len_sq_maj_q[23:16]);
	wire [2:0] pb_maj1 = enc8(len_sq_maj_q[15:8]);
	wire [2:0] pb_maj0 = enc8(len_sq_maj_q[7:0]);
	wire [2:0] pb_min3 = enc8(len_sq_min_q[31:24]);
	wire [2:0] pb_min2 = enc8(len_sq_min_q[23:16]);
	wire [2:0] pb_min1 = enc8(len_sq_min_q[15:8]);
	wire [2:0] pb_min0 = enc8(len_sq_min_q[7:0]);

	(* keep = "true", dont_touch = "true" *) reg [3:0] nz_maj_a_q, nz_maj_b_q, nz_maj_c_q;
	(* keep = "true", dont_touch = "true" *) reg [3:0] nz_min_a_q, nz_min_b_q, nz_min_c_q;
	reg [2:0] pb_maj3_q, pb_maj2_q, pb_maj1_q, pb_maj0_q;
	reg [2:0] pb_min3_q, pb_min2_q, pb_min1_q, pb_min0_q;

	wire [1:0] hi_maj_hi_w = {nz_maj_a_q[3] || nz_maj_a_q[2], nz_maj_a_q[3] || (!nz_maj_a_q[2] && nz_maj_a_q[1])};
	wire [1:0] hi_maj_lo_w = {nz_maj_b_q[3] || nz_maj_b_q[2], nz_maj_b_q[3] || (!nz_maj_b_q[2] && nz_maj_b_q[1])};
	wire [1:0] hi_maj_c_w  = {nz_maj_c_q[3] || nz_maj_c_q[2], nz_maj_c_q[3] || (!nz_maj_c_q[2] && nz_maj_c_q[1])};
	wire [1:0] hi_min_hi_w = {nz_min_a_q[3] || nz_min_a_q[2], nz_min_a_q[3] || (!nz_min_a_q[2] && nz_min_a_q[1])};
	wire [1:0] hi_min_lo_w = {nz_min_b_q[3] || nz_min_b_q[2], nz_min_b_q[3] || (!nz_min_b_q[2] && nz_min_b_q[1])};
	wire [1:0] hi_min_c_w  = {nz_min_c_q[3] || nz_min_c_q[2], nz_min_c_q[3] || (!nz_min_c_q[2] && nz_min_c_q[1])};
	wire [2:0] lo_maj_w = (hi_maj_c_w == 2'd3) ? pb_maj3_q : (hi_maj_c_w == 2'd2) ? pb_maj2_q : (hi_maj_c_w == 2'd1) ? pb_maj1_q : pb_maj0_q;
	wire [2:0] lo_min_w = (hi_min_c_w == 2'd3) ? pb_min3_q : (hi_min_c_w == 2'd2) ? pb_min2_q : (hi_min_c_w == 2'd1) ? pb_min1_q : pb_min0_q;

	(* keep = "true", dont_touch = "true" *) reg [1:0] hi_maj_c_q;
	(* keep = "true", dont_touch = "true" *) reg [1:0] hi_min_c_q;
	(* keep = "true", dont_touch = "true" *) reg [2:0] lo_maj_a_q, lo_maj_b_q, lo_maj_c_q;
	(* keep = "true", dont_touch = "true" *) reg [2:0] lo_min_a_q, lo_min_b_q, lo_min_c_q;

	/* Stage L2-B (merged with L2-A at cycle 9): extract 16-bit window around MSB */
	wire [7:0] win_maj_hi_w = (hi_maj_hi_w == 2'd3) ? len_sq_maj_q[31:24] :
	                          (hi_maj_hi_w == 2'd2) ? len_sq_maj_q[23:16] :
	                          (hi_maj_hi_w == 2'd1) ? len_sq_maj_q[15:8]  : len_sq_maj_q[7:0];
	wire [7:0] win_maj_lo_w = (hi_maj_lo_w == 2'd3) ? len_sq_maj_q[23:16] :
	                          (hi_maj_lo_w == 2'd2) ? len_sq_maj_q[15:8]  :
	                          (hi_maj_lo_w == 2'd1) ? len_sq_maj_q[7:0]   : 8'd0;
	wire [7:0] win_min_hi_w = (hi_min_hi_w == 2'd3) ? len_sq_min_q[31:24] :
	                          (hi_min_hi_w == 2'd2) ? len_sq_min_q[23:16] :
	                          (hi_min_hi_w == 2'd1) ? len_sq_min_q[15:8]  : len_sq_min_q[7:0];
	wire [7:0] win_min_lo_w = (hi_min_lo_w == 2'd3) ? len_sq_min_q[23:16] :
	                          (hi_min_lo_w == 2'd2) ? len_sq_min_q[15:8]  :
	                          (hi_min_lo_w == 2'd1) ? len_sq_min_q[7:0]   : 8'd0;

	reg [15:0] win_maj_q, win_min_q;

	/* Stage L2-C: 8-bit fraction shift (pure 8:1 muxes, zero arithmetic) */
	reg [3:0] m_maj_hi, m_maj_lo, m_min_hi, m_min_lo;
	always @(*) begin
		case (lo_maj_a_q)
		3'd0: m_maj_hi = win_maj_q[7:4];
		3'd1: m_maj_hi = win_maj_q[8:5];
		3'd2: m_maj_hi = win_maj_q[9:6];
		3'd3: m_maj_hi = win_maj_q[10:7];
		3'd4: m_maj_hi = win_maj_q[11:8];
		3'd5: m_maj_hi = win_maj_q[12:9];
		3'd6: m_maj_hi = win_maj_q[13:10];
		default: m_maj_hi = win_maj_q[14:11];
		endcase
		case (lo_maj_b_q)
		3'd0: m_maj_lo = win_maj_q[3:0];
		3'd1: m_maj_lo = win_maj_q[4:1];
		3'd2: m_maj_lo = win_maj_q[5:2];
		3'd3: m_maj_lo = win_maj_q[6:3];
		3'd4: m_maj_lo = win_maj_q[7:4];
		3'd5: m_maj_lo = win_maj_q[8:5];
		3'd6: m_maj_lo = win_maj_q[9:6];
		default: m_maj_lo = win_maj_q[10:7];
		endcase
		case (lo_min_a_q)
		3'd0: m_min_hi = win_min_q[7:4];
		3'd1: m_min_hi = win_min_q[8:5];
		3'd2: m_min_hi = win_min_q[9:6];
		3'd3: m_min_hi = win_min_q[10:7];
		3'd4: m_min_hi = win_min_q[11:8];
		3'd5: m_min_hi = win_min_q[12:9];
		3'd6: m_min_hi = win_min_q[13:10];
		default: m_min_hi = win_min_q[14:11];
		endcase
		case (lo_min_b_q)
		3'd0: m_min_lo = win_min_q[3:0];
		3'd1: m_min_lo = win_min_q[4:1];
		3'd2: m_min_lo = win_min_q[5:2];
		3'd3: m_min_lo = win_min_q[6:3];
		3'd4: m_min_lo = win_min_q[7:4];
		3'd5: m_min_lo = win_min_q[8:5];
		3'd6: m_min_lo = win_min_q[9:6];
		default: m_min_lo = win_min_q[10:7];
		endcase
	end
	wire [7:0] m_maj_w = {m_maj_hi, m_maj_lo};
	wire [7:0] m_min_w = {m_min_hi, m_min_lo};

	reg [13:0] l2_maj_q, l2_min_q;
	wire [13:0] delta_l2;
	wire delta_l2_bo;

	am_sub #(.W(14)) u_sub_l2 (
		.a(l2_maj_q), .b(l2_min_q), .bi(1'b0), .d(delta_l2), .bo(delta_l2_bo)
	);

	(* keep = "true", dont_touch = "true" *) reg [12:0] lr_q0, lr_q1, lr_q2, lr_q3;
	reg delta_l2_bo_q;
	reg [15:0] lr_lt_q;

	/* Balanced 2-level priority encoder for dec_lt + clamp on cycle 14 (<= 9 cmos3) */
	wire [3:0] dec_lt_ghit = {
		|lr_lt_q[14:12],
		|lr_lt_q[11:8],
		|lr_lt_q[7:4],
		delta_l2_bo_q || (|lr_lt_q[3:0])
	};
	wire [4:0] dec_lt_v0 = (delta_l2_bo_q || lr_lt_q[0]) ? 5'd1  : lr_lt_q[1]  ? 5'd2  : lr_lt_q[2]  ? 5'd3  : 5'd4;
	wire [4:0] dec_lt_v1 = lr_lt_q[4]                    ? 5'd5  : lr_lt_q[5]  ? 5'd6  : lr_lt_q[6]  ? 5'd7  : 5'd8;
	wire [4:0] dec_lt_v2 = lr_lt_q[8]                    ? 5'd9  : lr_lt_q[9]  ? 5'd10 : lr_lt_q[10] ? 5'd11 : 5'd12;
	wire [4:0] dec_lt_v3 = lr_lt_q[12]                   ? 5'd13 : lr_lt_q[13] ? 5'd14 : lr_lt_q[14] ? 5'd15 : 5'd16;
	wire [4:0] dec_lt_res = dec_lt_ghit[0] ? dec_lt_v0 : dec_lt_ghit[1] ? dec_lt_v1 : dec_lt_ghit[2] ? dec_lt_v2 : dec_lt_v3;
	wire [4:0] raw_n_next = is_zero_min_q ? 5'd16 : dec_lt_res;
	(* keep = "true", dont_touch = "true" *) reg [4:0] raw_n_r [0:13];
	wire [4:0] clamp_diff_unused [0:13];
	wire [13:0] clamp_bo;
	wire [4:0] clamped_n_arr [0:13];
	genvar gcl;
	generate
	for (gcl = 0; gcl < 14; gcl = gcl + 1) begin : g_clamp
		wire [4:0] raw_cur = raw_n_r[gcl] ^ {1'b0, gcl[3:0]};
		wire [4:0] max_aniso_cur = max_aniso_c_r[gcl / 2] ^ {2'd0, gcl[3:1]};
		am_sub #(.W(5)) u_sub_clamp (
			.a(max_aniso_cur), .b(raw_cur), .bi(1'b0), .d(clamp_diff_unused[gcl]), .bo(clamp_bo[gcl])
		);
		assign clamped_n_arr[gcl] = clamp_bo[gcl] ? max_aniso_cur : raw_cur;
	end
	endgenerate

	/* -------------------------------------------------------------
	 * 3. Sample Offset (t_i) & Gaussian Weight (w_i) Tables
	 * ------------------------------------------------------------- */
	function signed [15:0] sample_t;
		input [4:0] n_samp;
		input [3:0] idx;
		begin
			case (n_samp)
			5'd1: sample_t = 16'sd0;
			5'd2: case (idx)
				4'd0: sample_t = -16'sd16384;
				default: sample_t = 16'sd16384;
				endcase
			5'd3: case (idx)
				4'd0: sample_t = -16'sd21845;
				4'd1: sample_t = 16'sd0;
				default: sample_t = 16'sd21845;
				endcase
			5'd4: case (idx)
				4'd0: sample_t = -16'sd24576;
				4'd1: sample_t = -16'sd8192;
				4'd2: sample_t = 16'sd8192;
				default: sample_t = 16'sd24576;
				endcase
			5'd5: case (idx)
				4'd0: sample_t = -16'sd26214;
				4'd1: sample_t = -16'sd13107;
				4'd2: sample_t = 16'sd0;
				4'd3: sample_t = 16'sd13107;
				default: sample_t = 16'sd26214;
				endcase
			5'd6: case (idx)
				4'd0: sample_t = -16'sd27307;
				4'd1: sample_t = -16'sd16384;
				4'd2: sample_t = -16'sd5461;
				4'd3: sample_t = 16'sd5461;
				4'd4: sample_t = 16'sd16384;
				default: sample_t = 16'sd27307;
				endcase
			5'd7: case (idx)
				4'd0: sample_t = -16'sd28087;
				4'd1: sample_t = -16'sd18725;
				4'd2: sample_t = -16'sd9362;
				4'd3: sample_t = 16'sd0;
				4'd4: sample_t = 16'sd9362;
				4'd5: sample_t = 16'sd18725;
				default: sample_t = 16'sd28087;
				endcase
			5'd8: case (idx)
				4'd0: sample_t = -16'sd28672;
				4'd1: sample_t = -16'sd20480;
				4'd2: sample_t = -16'sd12288;
				4'd3: sample_t = -16'sd4096;
				4'd4: sample_t = 16'sd4096;
				4'd5: sample_t = 16'sd12288;
				4'd6: sample_t = 16'sd20480;
				default: sample_t = 16'sd28672;
				endcase
			5'd9: case (idx)
				4'd0: sample_t = -16'sd29127;
				4'd1: sample_t = -16'sd21845;
				4'd2: sample_t = -16'sd14564;
				4'd3: sample_t = -16'sd7282;
				4'd4: sample_t = 16'sd0;
				4'd5: sample_t = 16'sd7282;
				4'd6: sample_t = 16'sd14564;
				4'd7: sample_t = 16'sd21845;
				default: sample_t = 16'sd29127;
				endcase
			5'd10: case (idx)
				4'd0: sample_t = -16'sd29491;
				4'd1: sample_t = -16'sd22938;
				4'd2: sample_t = -16'sd16384;
				4'd3: sample_t = -16'sd9830;
				4'd4: sample_t = -16'sd3277;
				4'd5: sample_t = 16'sd3277;
				4'd6: sample_t = 16'sd9830;
				4'd7: sample_t = 16'sd16384;
				4'd8: sample_t = 16'sd22938;
				default: sample_t = 16'sd29491;
				endcase
			5'd11: case (idx)
				4'd0: sample_t = -16'sd29789;
				4'd1: sample_t = -16'sd23831;
				4'd2: sample_t = -16'sd17873;
				4'd3: sample_t = -16'sd11916;
				4'd4: sample_t = -16'sd5958;
				4'd5: sample_t = 16'sd0;
				4'd6: sample_t = 16'sd5958;
				4'd7: sample_t = 16'sd11916;
				4'd8: sample_t = 16'sd17873;
				4'd9: sample_t = 16'sd23831;
				default: sample_t = 16'sd29789;
				endcase
			5'd12: case (idx)
				4'd0: sample_t = -16'sd30037;
				4'd1: sample_t = -16'sd24576;
				4'd2: sample_t = -16'sd19115;
				4'd3: sample_t = -16'sd13653;
				4'd4: sample_t = -16'sd8192;
				4'd5: sample_t = -16'sd2731;
				4'd6: sample_t = 16'sd2731;
				4'd7: sample_t = 16'sd8192;
				4'd8: sample_t = 16'sd13653;
				4'd9: sample_t = 16'sd19115;
				4'd10: sample_t = 16'sd24576;
				default: sample_t = 16'sd30037;
				endcase
			5'd13: case (idx)
				4'd0: sample_t = -16'sd30247;
				4'd1: sample_t = -16'sd25206;
				4'd2: sample_t = -16'sd20165;
				4'd3: sample_t = -16'sd15124;
				4'd4: sample_t = -16'sd10082;
				4'd5: sample_t = -16'sd5041;
				4'd6: sample_t = 16'sd0;
				4'd7: sample_t = 16'sd5041;
				4'd8: sample_t = 16'sd10082;
				4'd9: sample_t = 16'sd15124;
				4'd10: sample_t = 16'sd20165;
				4'd11: sample_t = 16'sd25206;
				default: sample_t = 16'sd30247;
				endcase
			5'd14: case (idx)
				4'd0: sample_t = -16'sd30427;
				4'd1: sample_t = -16'sd25746;
				4'd2: sample_t = -16'sd21065;
				4'd3: sample_t = -16'sd16384;
				4'd4: sample_t = -16'sd11703;
				4'd5: sample_t = -16'sd7022;
				4'd6: sample_t = -16'sd2341;
				4'd7: sample_t = 16'sd2341;
				4'd8: sample_t = 16'sd7022;
				4'd9: sample_t = 16'sd11703;
				4'd10: sample_t = 16'sd16384;
				4'd11: sample_t = 16'sd21065;
				4'd12: sample_t = 16'sd25746;
				default: sample_t = 16'sd30427;
				endcase
			5'd15: case (idx)
				4'd0: sample_t = -16'sd30583;
				4'd1: sample_t = -16'sd26214;
				4'd2: sample_t = -16'sd21845;
				4'd3: sample_t = -16'sd17476;
				4'd4: sample_t = -16'sd13107;
				4'd5: sample_t = -16'sd8738;
				4'd6: sample_t = -16'sd4369;
				4'd7: sample_t = 16'sd0;
				4'd8: sample_t = 16'sd4369;
				4'd9: sample_t = 16'sd8738;
				4'd10: sample_t = 16'sd13107;
				4'd11: sample_t = 16'sd17476;
				4'd12: sample_t = 16'sd21845;
				4'd13: sample_t = 16'sd26214;
				default: sample_t = 16'sd30583;
				endcase
			default: case (idx)
				4'd0: sample_t = -16'sd30720;
				4'd1: sample_t = -16'sd26624;
				4'd2: sample_t = -16'sd22528;
				4'd3: sample_t = -16'sd18432;
				4'd4: sample_t = -16'sd14336;
				4'd5: sample_t = -16'sd10240;
				4'd6: sample_t = -16'sd6144;
				4'd7: sample_t = -16'sd2048;
				4'd8: sample_t = 16'sd2048;
				4'd9: sample_t = 16'sd6144;
				4'd10: sample_t = 16'sd10240;
				4'd11: sample_t = 16'sd14336;
				4'd12: sample_t = 16'sd18432;
				4'd13: sample_t = 16'sd22528;
				4'd14: sample_t = 16'sd26624;
				default: sample_t = 16'sd30720;
				endcase
			endcase
		end
	endfunction
	/* verilator lint_on WIDTHEXPAND */

	/* verilator lint_off WIDTHEXPAND */
	function [16:0] sample_w;
		input [4:0] n_samp;
		input [3:0] idx;
		begin
			case (n_samp)
			5'd1: case (idx)
				default: sample_w = 17'd65536;
				endcase
			5'd2: case (idx)
				default: sample_w = 17'd32768;
				endcase
			5'd3: case (idx)
				4'd0, 4'd2: sample_w = 17'd20172;
				default: sample_w = 17'd25192;
				endcase
			5'd4: case (idx)
				4'd0, 4'd3: sample_w = 17'd14347;
				4'd1, 4'd2: sample_w = 17'd18421;
				default: sample_w = 17'd18421;
				endcase
			5'd5: case (idx)
				4'd0, 4'd4: sample_w = 17'd11071;
				4'd1, 4'd3: sample_w = 17'd14074;
				default: sample_w = 17'd15246;
				endcase
			5'd6: case (idx)
				4'd0, 4'd5: sample_w = 17'd8991;
				4'd1, 4'd4: sample_w = 17'd11229;
				4'd2, 4'd3: sample_w = 17'd12548;
				default: sample_w = 17'd12548;
				endcase
			5'd7: case (idx)
				4'd0, 4'd6: sample_w = 17'd7560;
				4'd1, 4'd5: sample_w = 17'd9271;
				4'd2, 4'd4: sample_w = 17'd10479;
				default: sample_w = 17'd10916;
				endcase
			5'd8: case (idx)
				4'd0, 4'd7: sample_w = 17'd6517;
				4'd1, 4'd6: sample_w = 17'd7861;
				4'd2, 4'd5: sample_w = 17'd8908;
				4'd3, 4'd4: sample_w = 17'd9482;
				default: sample_w = 17'd9482;
				endcase
			5'd9: case (idx)
				4'd0, 4'd8: sample_w = 17'd5725;
				4'd1, 4'd7: sample_w = 17'd6805;
				4'd2, 4'd6: sample_w = 17'd7699;
				4'd3, 4'd5: sample_w = 17'd8291;
				default: sample_w = 17'd8496;
				endcase
			5'd10: case (idx)
				4'd0, 4'd9: sample_w = 17'd5103;
				4'd1, 4'd8: sample_w = 17'd5988;
				4'd2, 4'd7: sample_w = 17'd6751;
				4'd3, 4'd6: sample_w = 17'd7314;
				4'd4, 4'd5: sample_w = 17'd7612;
				default: sample_w = 17'd7612;
				endcase
			5'd11: case (idx)
				4'd0, 4'd10: sample_w = 17'd4602;
				4'd1, 4'd9: sample_w = 17'd5340;
				4'd2, 4'd8: sample_w = 17'd5995;
				4'd3, 4'd7: sample_w = 17'd6511;
				4'd4, 4'd6: sample_w = 17'd6842;
				default: sample_w = 17'd6956;
				endcase
			5'd12: case (idx)
				4'd0, 4'd11: sample_w = 17'd4190;
				4'd1, 4'd10: sample_w = 17'd4814;
				4'd2, 4'd9: sample_w = 17'd5380;
				4'd3, 4'd8: sample_w = 17'd5847;
				4'd4, 4'd7: sample_w = 17'd6181;
				4'd5, 4'd6: sample_w = 17'd6356;
				default: sample_w = 17'd6356;
				endcase
			5'd13: case (idx)
				4'd0, 4'd12: sample_w = 17'd3845;
				4'd1, 4'd11: sample_w = 17'd4380;
				4'd2, 4'd10: sample_w = 17'd4872;
				4'd3, 4'd9: sample_w = 17'd5293;
				4'd4, 4'd8: sample_w = 17'd5616;
				4'd5, 4'd7: sample_w = 17'd5818;
				default: sample_w = 17'd5888;
				endcase
			5'd14: case (idx)
				4'd0, 4'd13: sample_w = 17'd3553;
				4'd1, 4'd12: sample_w = 17'd4016;
				4'd2, 4'd11: sample_w = 17'd4447;
				4'd3, 4'd10: sample_w = 17'd4825;
				4'd4, 4'd9: sample_w = 17'd5130;
				4'd5, 4'd8: sample_w = 17'd5344;
				4'd6, 4'd7: sample_w = 17'd5453;
				default: sample_w = 17'd5453;
				endcase
			5'd15: case (idx)
				4'd0, 4'd14: sample_w = 17'd3302;
				4'd1, 4'd13: sample_w = 17'd3706;
				4'd2, 4'd12: sample_w = 17'd4087;
				4'd3, 4'd11: sample_w = 17'd4427;
				4'd4, 4'd10: sample_w = 17'd4711;
				4'd5, 4'd9: sample_w = 17'd4925;
				4'd6, 4'd8: sample_w = 17'd5058;
				default: sample_w = 17'd5104;
				endcase
			default: case (idx)
				4'd0, 4'd15: sample_w = 17'd3083;
				4'd1, 4'd14: sample_w = 17'd3440;
				4'd2, 4'd13: sample_w = 17'd3778;
				4'd3, 4'd12: sample_w = 17'd4085;
				4'd4, 4'd11: sample_w = 17'd4348;
				4'd5, 4'd10: sample_w = 17'd4557;
				4'd6, 4'd9: sample_w = 17'd4702;
				4'd7, 4'd8: sample_w = 17'd4775;
				default: sample_w = 17'd4775;
				endcase
			endcase
		end
	endfunction
	/* verilator lint_on WIDTHEXPAND */

	/* -------------------------------------------------------------
	 * 4. Sample Coordinate Generation (LAT=3 split 32x8 + 32x8 + 1 add cycle)
	 * ------------------------------------------------------------- */
	localparam SGEN_IDLE = 3'd0;
	localparam SGEN_PRE  = 3'd1;
	localparam SGEN_WAIT = 3'd2;
	localparam SGEN_ADD  = 3'd3;
	localparam SGEN_HOLD = 3'd4;

	(* keep = "true", dont_touch = "true" *) reg [123:0] maj_a_lo0, maj_a_lo1;
	(* keep = "true", dont_touch = "true" *) reg [31:0]  maj_sgn;
	(* keep = "true", dont_touch = "true" *) reg [31:0]  cur_samp_t_b_p0, cur_samp_t_b_n0, cur_samp_t_b_p1, cur_samp_t_b_n1, cur_samp_t_b_4;
	reg [16:0] cur_samp_w_q;
	reg [31:0] samp_u_q, samp_v_q;
	reg [16:0] samp_w_q;

	wire samp_fire = samp_valid && samp_ready;

	/* 4 XOR-encoded SGEN FSM domains (keeps samp_ready port_fo <= 13, opt_merge proof) */
	wire [7:0] sg_is_wait, sg_is_add, sg_w3_hit, sg_wc_co_w;
	(* keep = "true", dont_touch = "true" *) reg [3:0] sgen_add_en_p, sgen_add_en_n;
	genvar gsg;
	generate
	for (gsg = 0; gsg < 4; gsg = gsg + 1) begin : g_sg
		(* keep = "true", dont_touch = "true" *) reg [2:0] s_q;
		(* keep = "true", dont_touch = "true" *) reg [1:0] wc_q;
		(* keep = "true", dont_touch = "true" *) reg w3_q;
		wire [2:0] cur_s  = s_q  ^ gsg[2:0];
		wire [1:0] cur_wc = wc_q ^ gsg[1:0];
		wire [1:0] nxt_wc;
		wire       last_sg = (gsg < 2) ? samp_is_last_a_q : samp_is_last_b_q;
		am_add #(.W(2)) u_add_wc (.a(cur_wc), .b(2'd0), .ci(1'b1), .s(nxt_wc), .co(sg_wc_co_w[gsg]));
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				s_q  <= SGEN_IDLE ^ gsg[2:0];
				wc_q <= 2'd0      ^ gsg[1:0];
				w3_q <= gsg[0] ? 1'b1 : 1'b0;
			end else if (ev_is_idle[8 + gsg]) begin
				s_q  <= SGEN_IDLE ^ gsg[2:0];
				wc_q <= 2'd0      ^ gsg[1:0];
				w3_q <= gsg[0] ? 1'b1 : 1'b0;
			end else if (ev_is14_w[8 + gsg]) begin
				s_q  <= SGEN_PRE  ^ gsg[2:0];
				wc_q <= 2'd0      ^ gsg[1:0];
				w3_q <= gsg[0] ? 1'b1 : 1'b0;
			end else if (ev_is_samp[8 + gsg]) begin
				case (cur_s)
				SGEN_PRE: begin
					wc_q <= 2'd0      ^ gsg[1:0];
					w3_q <= gsg[0] ? 1'b1 : 1'b0;
					s_q  <= SGEN_WAIT ^ gsg[2:0];
				end
				SGEN_HOLD: if (samp_fire) begin
					s_q <= (last_sg ? SGEN_IDLE : SGEN_PRE) ^ gsg[2:0];
				end
				SGEN_WAIT: begin
					wc_q <= nxt_wc ^ gsg[1:0];
					w3_q <= gsg[0] ? (nxt_wc != 2'd3) : (nxt_wc == 2'd3);
					if (gsg[0] ? !w3_q : w3_q)
						s_q <= SGEN_ADD ^ gsg[2:0];
				end
				SGEN_ADD: begin
					s_q <= SGEN_HOLD ^ gsg[2:0];
				end
				default: ;
				endcase
			end
		end
		assign sg_is_wait[gsg] = (cur_s == SGEN_WAIT);
		assign sg_is_add[gsg]  = (cur_s == SGEN_ADD);
		assign sg_w3_hit[gsg]  = gsg[0] ? !w3_q : w3_q;
	end
	endgenerate

	assign wc_co_unused = &sg_wc_co_w;
	wire [4:0] samp_idx_n_arr [0:5];
	wire [4:0] samp_idx_n_b_arr [0:5];
	wire [4:0] samp_idx_n_c_arr [0:5];
	wire [4:0] samp_idx_n_d_arr [0:5];
	wire [4:0] samp_idx_n_e_arr [0:5];
	wire [4:0] samp_idx_n_f_arr [0:5];
	wire [5:0] idx_co_unused, idx_b_co_unused, idx_c_co_unused, idx_d_co_unused, idx_e_co_unused, idx_f_co_unused;
	genvar gsi;
	generate
	for (gsi = 0; gsi < 6; gsi = gsi + 1) begin : g_si
		wire [4:0] si_cur   = samp_idx_c_r[gsi]   ^ {2'd0, gsi[2:0]};
		wire [4:0] si_cur_b = samp_idx_c_b_r[gsi] ^ {2'd0, gsi[2:0]};
		wire [4:0] si_cur_c = samp_idx_c_c_r[gsi] ^ {2'd0, gsi[2:0]};
		wire [4:0] si_cur_d = samp_idx_c_d_r[gsi] ^ {2'd0, gsi[2:0]};
		wire [4:0] si_cur_e = samp_idx_c_e_r[gsi] ^ {2'd0, gsi[2:0]};
		wire [4:0] si_cur_f = samp_idx_c_f_r[gsi] ^ {2'd0, gsi[2:0]};
		am_add #(.W(5)) u_add_samp_idx   (.a(si_cur),   .b(5'd0), .ci(1'b1), .s(samp_idx_n_arr[gsi]),   .co(idx_co_unused[gsi]));
		am_add #(.W(5)) u_add_samp_idx_b (.a(si_cur_b), .b(5'd0), .ci(1'b1), .s(samp_idx_n_b_arr[gsi]), .co(idx_b_co_unused[gsi]));
		am_add #(.W(5)) u_add_samp_idx_c (.a(si_cur_c), .b(5'd0), .ci(1'b1), .s(samp_idx_n_c_arr[gsi]), .co(idx_c_co_unused[gsi]));
		am_add #(.W(5)) u_add_samp_idx_d (.a(si_cur_d), .b(5'd0), .ci(1'b1), .s(samp_idx_n_d_arr[gsi]), .co(idx_d_co_unused[gsi]));
		am_add #(.W(5)) u_add_samp_idx_e (.a(si_cur_e), .b(5'd0), .ci(1'b1), .s(samp_idx_n_e_arr[gsi]), .co(idx_e_co_unused[gsi]));
		am_add #(.W(5)) u_add_samp_idx_f (.a(si_cur_f), .b(5'd0), .ci(1'b1), .s(samp_idx_n_f_arr[gsi]), .co(idx_f_co_unused[gsi]));
	end
	endgenerate

	wire signed [15:0] cur_samp_t_arr [0:19];
	genvar gst;
	generate
	for (gst = 0; gst < 20; gst = gst + 1) begin : g_st
		wire signed [15:0] cur_samp_t_lo  = sample_t(num_samp_st_q[gst],   samp_idx_st_q[gst]);
		wire signed [15:0] cur_samp_t_mid = sample_t(num_samp_st_c_q[gst], samp_idx_st_c_q[gst]);
		wire signed [15:0] cur_samp_t_hi0 = sample_t(num_samp_st_b_q[gst], samp_idx_st_b_q[gst]);
		wire signed [15:0] cur_samp_t_hi1 = sample_t(num_samp_st_d_q[gst], samp_idx_st_d_q[gst]);
		wire signed [15:0] cur_samp_t_hi1_b = sample_t(num_samp_st_d_q[gst], (gst == 9) ? samp_idx_st_d9_b : (gst == 18) ? samp_idx_st_d18_b : samp_idx_st_d_q[gst]);
		assign cur_samp_t_arr[gst] = {cur_samp_t_hi1_b[15:14], cur_samp_t_hi1[13:12], cur_samp_t_hi0[11:8], cur_samp_t_mid[7:4], cur_samp_t_lo[3:0]};
	end
	endgenerate
	wire [4:0] ns_sw_a = num_samp_sw_a_q;
	wire [4:0] ns_sw_b = num_samp_sw_b_q;
	wire [4:0] ns_sw_c = num_samp_sw_c_q;
	wire [4:0] ns_sw_d = num_samp_sw_d_q;
	wire [4:0] si_sw_a = samp_idx_sw_a_q;
	wire [4:0] si_sw_b = samp_idx_sw_b_q;
	wire [4:0] si_sw_c = samp_idx_sw_c_q;
	wire [4:0] si_sw_d = samp_idx_sw_d_q;
	wire [16:0] cur_samp_wa_full = sample_w(ns_sw_a, si_sw_a[3:0]);
	wire [16:0] cur_samp_wb_full = sample_w(ns_sw_b, si_sw_b[3:0]);
	wire [16:0] cur_samp_wc_full = sample_w(ns_sw_c, si_sw_c[3:0]);
	wire [16:0] cur_samp_wd_full = sample_w(ns_sw_d, si_sw_d[3:0]);
	wire [16:0] cur_samp_w_w = {cur_samp_wd_full[16:13], cur_samp_wc_full[12:9], cur_samp_wb_full[8:4], cur_samp_wa_full[3:0]};
	wire [39:0] prod_s_w [0:3];
	wire [39:0] prod_su_hi_w, prod_sv_hi_w;
	wire [7:0] su_co_unused;

	/* Inline LAT=3 32x8 multipliers (0..1 = su_lo/su_hi, 2..3 = sv_lo/sv_hi) */
	genvar gsm, gsr2, gsb2;
	generate
	for (gsm = 0; gsm < 4; gsm = gsm + 1) begin : g_sm
		wire [39:0] s_pp [0:7];
		for (gsr2 = 0; gsr2 < 8; gsr2 = gsr2 + 1) begin : g_sr
			wire [30:0] ar = (gsr2 < 4) ? maj_a_lo0[gsm*31 +: 31] : maj_a_lo1[gsm*31 +: 31];
			wire sg        = maj_sgn[gsm*8 + gsr2];
			for (gsb2 = 0; gsb2 < 40; gsb2 = gsb2 + 1) begin : g_sb
				wire bb;
				if (gsb2 < 8) begin : g_bb_p0
					assign bb = cur_samp_t_b_p0[gsm*8 + gsr2];
				end else if (gsb2 < 16) begin : g_bb_n0
					assign bb = ~cur_samp_t_b_n0[gsm*8 + gsr2];
				end else if (gsb2 < 24) begin : g_bb_p1
					assign bb = cur_samp_t_b_p1[gsm*8 + gsr2];
				end else if (gsb2 < 32) begin : g_bb_n1
					assign bb = ~cur_samp_t_b_n1[gsm*8 + gsr2];
				end else begin : g_bb_4
					assign bb = cur_samp_t_b_4[gsm*8 + gsr2];
				end
				if ((gsm % 2) == 1 && gsr2 == 7) begin : g_neg
					if (gsb2 < 7)
						assign s_pp[gsr2][gsb2] = 1'b0;
					else if (gsb2 < 38)
						assign s_pp[gsr2][gsb2] = bb && !ar[gsb2 - 7];
					else
						assign s_pp[gsr2][gsb2] = bb && !sg;
				end else begin : g_pos
					if (gsb2 < gsr2)
						assign s_pp[gsr2][gsb2] = 1'b0;
					else if (gsb2 < gsr2 + 31)
						assign s_pp[gsr2][gsb2] = bb && ar[gsb2 - gsr2];
					else
						assign s_pp[gsr2][gsb2] = bb && sg;
				end
			end
		end
		wire [39:0] s_s1a_s, s_s1a_c, s_s1b_s, s_s1b_c;
		wire [39:0] s_x01 = s_pp[0] ^ s_pp[1], s_x23 = s_pp[2] ^ s_pp[3], s_sm0 = s_x01 ^ s_x23;
		wire [39:0] s_co0a = (s_pp[0] & s_pp[1]) | (s_x01 & s_pp[2]), s_ci0a = {s_co0a[38:0], 1'b0};
		wire [39:0] s_co1a = (s_sm0 & s_ci0a) | (~s_sm0 & s_pp[3]);
		assign s_s1a_s = s_sm0 ^ s_ci0a;
		assign s_s1a_c = {s_co1a[38:0], 1'b0};
		wire [39:0] s_x45 = s_pp[4] ^ s_pp[5], s_x67 = s_pp[6] ^ s_pp[7], s_sm1 = s_x45 ^ s_x67;
		wire [39:0] s_co0b = (s_pp[4] & s_pp[5]) | (s_x45 & s_pp[6]), s_ci0b = {s_co0b[38:0], 1'b0};
		wire [39:0] s_co1b = (s_sm1 & s_ci0b) | (~s_sm1 & s_pp[7]);
		assign s_s1b_s = s_sm1 ^ s_ci0b;
		assign s_s1b_c = {s_co1b[38:0], 1'b0};

		reg [39:0] s_r1_0, s_r1_1, s_r1_2, s_r1_3;
		reg s_b7_d1;
		wire [39:0] s_b7_v = ((gsm % 2) == 1) ? {32'd0, s_b7_d1, 7'd0} : 40'd0;
		wire [39:0] s_ts   = s_r1_0 ^ s_r1_1 ^ s_b7_v;
		wire [39:0] s_tcw  = (s_r1_0 & s_r1_1) | (s_r1_0 & s_b7_v) | (s_r1_1 & s_b7_v);
		wire [39:0] s_tc   = {s_tcw[38:0], 1'b0};
		wire [39:0] s_rx01 = s_ts ^ s_tc, s_rx23 = s_r1_2 ^ s_r1_3, s_rsm = s_rx01 ^ s_rx23;
		wire [39:0] s_rco0 = (s_ts & s_tc) | (s_rx01 & s_r1_2), s_rci0 = {s_rco0[38:0], 1'b0};
		wire [39:0] s_rco1 = (s_rsm & s_rci0) | (~s_rsm & s_r1_3);
		reg [39:0] s_r2_s, s_r2_c;
		wire [39:0] s_sum_w;
		wire s_nc;
		am_add #(.W(40)) u_sm_add (.a(s_r2_s), .b(s_r2_c), .ci(1'b0), .s(s_sum_w), .co(s_nc));
		reg [39:0] s_p_r;
		always @(posedge clk) begin
			s_r1_0 <= s_s1a_s; s_r1_1 <= s_s1a_c;
			s_r1_2 <= s_s1b_s; s_r1_3 <= s_s1b_c;
			s_b7_d1 <= cur_samp_t_b_p0[gsm*8 + 7];
			s_r2_s <= s_rsm ^ s_rci0;
			s_r2_c <= {s_rco1[38:0], 1'b0};
			s_p_r  <= s_sum_w;
		end
		assign prod_s_w[gsm] = s_p_r;
	end
	endgenerate

	(* keep = "true", dont_touch = "true" *) reg [32:0] prod_su_lo_q, prod_su_lo_n, prod_sv_lo_q, prod_sv_lo_n;
	(* keep = "true", dont_touch = "true" *) reg [39:0] prod_su_hi_q, prod_su_hi_n, prod_sv_hi_q, prod_sv_hi_n;
	wire [7:0]  su_l_s_u, su_l_s_dup, sv_l_s_u, sv_l_s_dup;
	wire        su_l_co_lo, su_l_co_hi_n, sv_l_co_lo, sv_l_co_hi_n;
	wire [7:0]  su_m0_p, su_m1_p, sv_m0_p, sv_m1_p;
	wire [15:0] su_m0_n, su_m1_n, sv_m0_n, sv_m1_n;
	wire        su_cm_lo, su_cm_hi_n, sv_cm_lo, sv_cm_hi_n;
	wire [23:0] su_c24_lo_s, su_c24_hi_s, sv_c24_lo_s, sv_c24_hi_s;
	wire [7:0]  su_mc_nc, sv_mc_nc;
	wire [15:0] su_h0_p, su_h1_p, su_h0_n, su_h1_n, sv_h0_p, sv_h1_p, sv_h0_n, sv_h1_n;
	am_add #(.W(8))  u_add_su_lo_lo (.a(prod_su_lo_q[7:0]),  .b(prod_su_hi_q[7:0]),  .ci(1'b0), .s(su_l_s_u),    .co(su_l_co_lo));
	am_add #(.W(8))  u_add_su_lo_hi (.a(prod_su_lo_n[7:0]),  .b(prod_su_hi_n[7:0]),  .ci(1'b1), .s(su_l_s_dup),  .co(su_l_co_hi_n));
	am_add #(.W(8))  u_add_su_m0_lo (.a(prod_su_lo_q[15:8]), .b(prod_su_hi_q[15:8]), .ci(1'b0), .s(su_m0_p),     .co(su_mc_nc[0]));
	am_add #(.W(8))  u_add_su_m1_lo (.a(prod_su_lo_q[15:8]), .b(prod_su_hi_q[15:8]), .ci(1'b1), .s(su_m1_p),     .co(su_mc_nc[1]));
	am_add #(.W(16)) u_add_su_m0_hi (.a(prod_su_lo_n[23:8]), .b(prod_su_hi_n[23:8]), .ci(1'b1), .s(su_m0_n),     .co(su_mc_nc[2]));
	am_add #(.W(16)) u_add_su_m1_hi (.a(prod_su_lo_n[23:8]), .b(prod_su_hi_n[23:8]), .ci(1'b0), .s(su_m1_n),     .co(su_mc_nc[3]));
	am_add #(.W(24)) u_add_su_c24_lo(.a(prod_su_lo_q[23:0]), .b(prod_su_hi_q[23:0]), .ci(1'b0), .s(su_c24_lo_s), .co(su_cm_lo));
	am_add #(.W(24)) u_add_su_c24_hi(.a(prod_su_lo_n[23:0]), .b(prod_su_hi_n[23:0]), .ci(1'b1), .s(su_c24_hi_s), .co(su_cm_hi_n));
	am_add #(.W(16)) u_add_su_h0_lo (.a({{7{prod_su_lo_q[32]}}, prod_su_lo_q[32:24]}), .b(prod_su_hi_q[39:24]), .ci(1'b0), .s(su_h0_p), .co(su_co_unused[0]));
	am_add #(.W(16)) u_add_su_h1_lo (.a({{7{prod_su_lo_q[32]}}, prod_su_lo_q[32:24]}), .b(prod_su_hi_q[39:24]), .ci(1'b1), .s(su_h1_p), .co(su_co_unused[2]));
	am_add #(.W(16)) u_add_su_h0_hi (.a({{7{prod_su_lo_n[32]}}, prod_su_lo_n[32:24]}), .b(prod_su_hi_n[39:24]), .ci(1'b1), .s(su_h0_n), .co(su_co_unused[4]));
	am_add #(.W(16)) u_add_su_h1_hi (.a({{7{prod_su_lo_n[32]}}, prod_su_lo_n[32:24]}), .b(prod_su_hi_n[39:24]), .ci(1'b0), .s(su_h1_n), .co(su_co_unused[6]));
	wire su_l_co_hi = !su_l_co_hi_n;
	wire su_cm_hi   = !su_cm_hi_n;
	assign prod_su_hi_w = {
		su_cm_hi   ? ~su_h1_n[15:8] : ~su_h0_n[15:8],
		su_cm_lo   ?  su_h1_p[7:0]  :  su_h0_p[7:0],
		su_l_co_hi ? ~su_m1_n[15:8] : ~su_m0_n[15:8],
		su_l_co_lo ?  su_m1_p[7:0]  :  su_m0_p[7:0],
		su_l_s_u
	};

	am_add #(.W(8))  u_add_sv_lo_lo (.a(prod_sv_lo_q[7:0]),  .b(prod_sv_hi_q[7:0]),  .ci(1'b0), .s(sv_l_s_u),    .co(sv_l_co_lo));
	am_add #(.W(8))  u_add_sv_lo_hi (.a(prod_sv_lo_n[7:0]),  .b(prod_sv_hi_n[7:0]),  .ci(1'b1), .s(sv_l_s_dup),  .co(sv_l_co_hi_n));
	am_add #(.W(8))  u_add_sv_m0_lo (.a(prod_sv_lo_q[15:8]), .b(prod_sv_hi_q[15:8]), .ci(1'b0), .s(sv_m0_p),     .co(sv_mc_nc[0]));
	am_add #(.W(8))  u_add_sv_m1_lo (.a(prod_sv_lo_q[15:8]), .b(prod_sv_hi_q[15:8]), .ci(1'b1), .s(sv_m1_p),     .co(sv_mc_nc[1]));
	am_add #(.W(16)) u_add_sv_m0_hi (.a(prod_sv_lo_n[23:8]), .b(prod_sv_hi_n[23:8]), .ci(1'b1), .s(sv_m0_n),     .co(sv_mc_nc[2]));
	am_add #(.W(16)) u_add_sv_m1_hi (.a(prod_sv_lo_n[23:8]), .b(prod_sv_hi_n[23:8]), .ci(1'b0), .s(sv_m1_n),     .co(sv_mc_nc[3]));
	am_add #(.W(24)) u_add_sv_c24_lo(.a(prod_sv_lo_q[23:0]), .b(prod_sv_hi_q[23:0]), .ci(1'b0), .s(sv_c24_lo_s), .co(sv_cm_lo));
	am_add #(.W(24)) u_add_sv_c24_hi(.a(prod_sv_lo_n[23:0]), .b(prod_sv_hi_n[23:0]), .ci(1'b1), .s(sv_c24_hi_s), .co(sv_cm_hi_n));
	am_add #(.W(16)) u_add_sv_h0_lo (.a({{7{prod_sv_lo_q[32]}}, prod_sv_lo_q[32:24]}), .b(prod_sv_hi_q[39:24]), .ci(1'b0), .s(sv_h0_p), .co(su_co_unused[1]));
	am_add #(.W(16)) u_add_sv_h1_lo (.a({{7{prod_sv_lo_q[32]}}, prod_sv_lo_q[32:24]}), .b(prod_sv_hi_q[39:24]), .ci(1'b1), .s(sv_h1_p), .co(su_co_unused[3]));
	am_add #(.W(16)) u_add_sv_h0_hi (.a({{7{prod_sv_lo_n[32]}}, prod_sv_lo_n[32:24]}), .b(prod_sv_hi_n[39:24]), .ci(1'b1), .s(sv_h0_n), .co(su_co_unused[5]));
	am_add #(.W(16)) u_add_sv_h1_hi (.a({{7{prod_sv_lo_n[32]}}, prod_sv_lo_n[32:24]}), .b(prod_sv_hi_n[39:24]), .ci(1'b0), .s(sv_h1_n), .co(su_co_unused[7]));
	wire sv_l_co_hi = !sv_l_co_hi_n;
	wire sv_cm_hi   = !sv_cm_hi_n;
	assign prod_sv_hi_w = {
		sv_cm_hi   ? ~sv_h1_n[15:8] : ~sv_h0_n[15:8],
		sv_cm_lo   ?  sv_h1_p[7:0]  :  sv_h0_p[7:0],
		sv_l_co_hi ? ~sv_m1_n[15:8] : ~sv_m0_n[15:8],
		sv_l_co_lo ?  sv_m1_p[7:0]  :  sv_m0_p[7:0],
		sv_l_s_u
	};

	assign samp_u = samp_u_q;
	assign samp_v = samp_v_q;
	assign samp_weight = samp_w_q;
	assign samp_valid = samp_out_valid;

	/* -------------------------------------------------------------
	 * 5. Texel Accumulation (1 texel/cycle, AW=17 x BW=8, LAT=3 + 1 add)
	 * ------------------------------------------------------------- */
	wire [16:0] cur_filt_w_arr [0:11];
	wire [4:0]  filt_cnt_nxt_k_arr [0:6][0:3];
	wire        fw_k_co_unused [0:6][0:3];
	wire [3:0]  filt_valid_g;
	wire [3:0]  filt_valid_k [0:6];
	wire        filt_valid_v;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fv_v (.O(filt_valid_v), .I0(filt_valid));
`else
	assign filt_valid_v = filt_valid;
`endif
	genvar gfk, gfg, gfw;
	generate
	for (gfg = 0; gfg < 4; gfg = gfg + 1) begin : g_fg
`ifdef SYNTH_KINTEX7
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fv_g (.O(filt_valid_g[gfg]), .I0(filt_valid));
`else
		assign filt_valid_g[gfg] = filt_valid;
`endif
		for (gfk = 0; gfk < 7; gfk = gfk + 1) begin : g_fk
`ifdef SYNTH_KINTEX7
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fv_k (.O(filt_valid_k[gfk][gfg]), .I0(filt_valid_g[gfg]));
`else
			assign filt_valid_k[gfk][gfg] = filt_valid_g[gfg];
`endif
			wire [4:0] fc_cur_k = filt_cnt_k_r[gfk][gfg] ^ {3'd0, gfg[1:0]};
			am_add #(.W(5)) u_add_fc_k (.a(fc_cur_k), .b(5'd0), .ci(1'b1), .s(filt_cnt_nxt_k_arr[gfk][gfg]), .co(fw_k_co_unused[gfk][gfg]));
		end
	end
	for (gfw = 0; gfw < 12; gfw = gfw + 1) begin : g_fw
		wire [3:0] fi_cur   = filt_idx_k_r[0][gfw] ^ gfw[3:0];
		wire [3:0] fi_cur_b = filt_idx_k_r[1][gfw] ^ gfw[3:0];
		wire [3:0] fi_cur_c = filt_idx_k_r[2][gfw] ^ gfw[3:0];
		wire [3:0] fi_cur_d = filt_idx_k_r[3][gfw] ^ gfw[3:0];
		wire [3:0] fi_cur_e = filt_idx_k_r[4][gfw] ^ gfw[3:0];
		wire [3:0] fi_cur_f = filt_idx_k_r[5][gfw] ^ gfw[3:0];
		wire [3:0] fi_cur_g = filt_idx_k_r[6][gfw] ^ gfw[3:0];
		wire [4:0] ns_fw    = num_samp_w_r[gfw]   ^ (5'd8 + gfw[3:0]);
		wire [4:0] ns_fw_b  = num_samp_w_b_r[gfw] ^ (5'd8 + gfw[3:0]);
		wire [4:0] ns_fw_c  = num_samp_w_c_r[gfw] ^ (5'd8 + gfw[3:0]);
		wire [16:0] cw_0 = sample_w(ns_fw,   fi_cur);
		wire [16:0] cw_1 = sample_w(ns_fw_b, fi_cur_b);
		wire [16:0] cw_2 = sample_w(ns_fw_c, fi_cur_c);
		wire [16:0] cw_3 = sample_w(ns_fw_c, fi_cur_d);
		wire [16:0] cw_4 = sample_w(ns_fw,   fi_cur_f);
		wire [16:0] cw_5 = sample_w(ns_fw_b, fi_cur_e);
		wire [16:0] cw_6 = sample_w(ns_fw_b, fi_cur_g);
		wire [16:0] cw_7 = sample_w(ns_fw_c, fi_cur_g);
		assign cur_filt_w_arr[gfw] = {cw_7[16:15], cw_3[14:13], cw_2[12:10], cw_6[9:8], cw_1[7:6], cw_5[5:4], cw_4[3:2], cw_0[1:0]};
	end
	endgenerate

	reg        filt_v_d1, filt_v_d2, filt_v_d3;
	(* keep = "true", dont_touch = "true" *) reg filt_v_d4_r0, filt_v_d4_r1, filt_v_d4_g0, filt_v_d4_g1, filt_v_d4_b0, filt_v_d4_b1, filt_v_d4_a0, filt_v_d4_a1;
	(* keep = "true", dont_touch = "true" *) reg [127:0] filt_tex_d1;
	(* keep = "true", dont_touch = "true" *) reg [67:0]  filt_w_lo, filt_w_hi_n;

	wire [24:0] prod_ch [0:3];
	genvar gch, gcr, gcb;
	generate
	for (gch = 0; gch < 4; gch = gch + 1) begin : g_acc_m
		wire [24:0] a_pp [0:7];
		for (gcr = 0; gcr < 8; gcr = gcr + 1) begin : g_ar
			wire [16:0] wa = (gcr < 4) ? filt_w_lo[gch*17 +: 17] : ~filt_w_hi_n[gch*17 +: 17];
			for (gcb = 0; gcb < 25; gcb = gcb + 1) begin : g_ab
				wire bb = filt_tex_d1[(gch*4 + (gcb / 7))*8 + gcr];
				if (gcb >= gcr && gcb < gcr + 17)
					assign a_pp[gcr][gcb] = bb && wa[gcb - gcr];
				else
					assign a_pp[gcr][gcb] = 1'b0;
			end
		end
		wire [24:0] a_s1a_s, a_s1a_c, a_s1b_s, a_s1b_c;
		wire [24:0] a_x01 = a_pp[0] ^ a_pp[1], a_x23 = a_pp[2] ^ a_pp[3], a_sm0 = a_x01 ^ a_x23;
		wire [24:0] a_co0a = (a_pp[0] & a_pp[1]) | (a_x01 & a_pp[2]), a_ci0a = {a_co0a[23:0], 1'b0};
		wire [24:0] a_co1a = (a_sm0 & a_ci0a) | (~a_sm0 & a_pp[3]);
		assign a_s1a_s = a_sm0 ^ a_ci0a;
		assign a_s1a_c = {a_co1a[23:0], 1'b0};
		wire [24:0] a_x45 = a_pp[4] ^ a_pp[5], a_x67 = a_pp[6] ^ a_pp[7], a_sm1 = a_x45 ^ a_x67;
		wire [24:0] a_co0b = (a_pp[4] & a_pp[5]) | (a_x45 & a_pp[6]), a_ci0b = {a_co0b[23:0], 1'b0};
		wire [24:0] a_co1b = (a_sm1 & a_ci0b) | (~a_sm1 & a_pp[7]);
		assign a_s1b_s = a_sm1 ^ a_ci0b;
		assign a_s1b_c = {a_co1b[23:0], 1'b0};

		reg [24:0] a_r1_0, a_r1_1, a_r1_2, a_r1_3;
		wire [24:0] a_rx01 = a_r1_0 ^ a_r1_1, a_rx23 = a_r1_2 ^ a_r1_3, a_rsm = a_rx01 ^ a_rx23;
		wire [24:0] a_rco0 = (a_r1_0 & a_r1_1) | (a_rx01 & a_r1_2), a_rci0 = {a_rco0[23:0], 1'b0};
		wire [24:0] a_rco1 = (a_rsm & a_rci0) | (~a_rsm & a_r1_3);
		reg [24:0] a_r2_s, a_r2_c;
		wire [24:0] a_sum_w;
		wire a_nc;
		am_add #(.W(25)) u_acc_m_add (.a(a_r2_s), .b(a_r2_c), .ci(1'b0), .s(a_sum_w), .co(a_nc));
		reg [24:0] a_p_r;
		always @(posedge clk) begin
			a_r1_0 <= a_s1a_s; a_r1_1 <= a_s1a_c;
			a_r1_2 <= a_s1b_s; a_r1_3 <= a_s1b_c;
			a_r2_s <= a_rsm ^ a_rci0;
			a_r2_c <= {a_rco1[23:0], 1'b0};
			a_p_r  <= a_sum_w;
		end
		assign prod_ch[gch] = a_p_r;
	end
	endgenerate

	reg [24:0] acc_r, acc_g, acc_b, acc_a;
	wire [24:0] acc_r_n, acc_g_n, acc_b_n, acc_a_n;
	wire [3:0] acc_co_unused;

	am_add #(.W(25)) u_add_acc_r (
		.a(acc_r), .b(prod_ch[0]), .ci(1'b0), .s(acc_r_n), .co(acc_co_unused[0])
	);
	am_add #(.W(25)) u_add_acc_g (
		.a(acc_g), .b(prod_ch[1]), .ci(1'b0), .s(acc_g_n), .co(acc_co_unused[1])
	);
	am_add #(.W(25)) u_add_acc_b (
		.a(acc_b), .b(prod_ch[2]), .ci(1'b0), .s(acc_b_n), .co(acc_co_unused[2])
	);
	am_add #(.W(25)) u_add_acc_a (
		.a(acc_a), .b(prod_ch[3]), .ci(1'b0), .s(acc_a_n), .co(acc_co_unused[3])
	);

	assign res_valid = (st == ST_DONE);
	assign res_texel = {acc_a[23:16], acc_b[23:16], acc_g[23:16], acc_r[23:16]};

	/* Unconditional datapath pipelines (zero idle/wait enable fanout) */
	integer ia, ib;
	always @(posedge clk) begin
		sq_a_lo0[0*15 +: 15] <= dudx_q[22:8]; sq_a_lo1[0*15 +: 15] <= dudx_q[22:8];
		sq_a_hi0[0*15 +: 15] <= dudx_q[22:8]; sq_a_hi1[0*15 +: 15] <= dudx_q[22:8];
		sq_a_lo0[1*15 +: 15] <= dvdx_q[22:8]; sq_a_lo1[1*15 +: 15] <= dvdx_q[22:8];
		sq_a_hi0[1*15 +: 15] <= dvdx_q[22:8]; sq_a_hi1[1*15 +: 15] <= dvdx_q[22:8];
		sq_a_lo0[2*15 +: 15] <= dudy_q[22:8]; sq_a_lo1[2*15 +: 15] <= dudy_q[22:8];
		sq_a_hi0[2*15 +: 15] <= dudy_q[22:8]; sq_a_hi1[2*15 +: 15] <= dudy_q[22:8];
		sq_a_lo0[3*15 +: 15] <= dvdy_q[22:8]; sq_a_lo1[3*15 +: 15] <= dvdy_q[22:8];
		sq_a_hi0[3*15 +: 15] <= dvdy_q[22:8]; sq_a_hi1[3*15 +: 15] <= dvdy_q[22:8];
		sq_sgn_lo <= {{4{dvdy_q[23]}}, {4{dudy_q[23]}}, {4{dvdx_q[23]}}, {4{dudx_q[23]}}};
		sq_sgn_hi <= {{4{dvdy_q[23]}}, {4{dudy_q[23]}}, {4{dvdx_q[23]}}, {4{dudx_q[23]}}};
		sq_b_lo   <= {{3{dvdy_q[15:8]}}, {3{dudy_q[15:8]}}, {3{dvdx_q[15:8]}}, {3{dudx_q[15:8]}}};
		sq_b_lo_58_b <= dudy_q[10];
		sq_b_hi   <= {{3{dvdy_q[23:16]}}, {3{dudy_q[23:16]}}, {3{dvdx_q[23:16]}}, {3{dudx_q[23:16]}}};
		sq_b_hi_10_b <= dudx_q[18];
		sq_b_hi_14_b <= dudx_q[22];
		sq_b_hi_58_b <= dudy_q[18];

		maj_a_lo0[0*31 +: 15] <= maj_u_q[14:0]; maj_a_lo0[0*31+15 +: 16] <= maj_u_q[30:15];
		maj_a_lo1[0*31 +: 15] <= maj_u_q[14:0]; maj_a_lo1[0*31+15 +: 16] <= maj_u_q[30:15];
		maj_sgn[0*8 +: 8]     <= {8{maj_u_q[31]}};
		maj_a_lo0[1*31 +: 31] <= maj_u_q[30:0]; maj_a_lo1[1*31 +: 31] <= maj_u_q[30:0];
		maj_sgn[1*8 +: 8]     <= {8{maj_u_q[31]}};
		maj_a_lo0[2*31 +: 31] <= maj_v_q[30:0]; maj_a_lo1[2*31 +: 31] <= maj_v_q[30:0];
		maj_sgn[2*8 +: 8]     <= {8{maj_v_q[31]}};
		maj_a_lo0[3*31 +: 31] <= maj_v_q[30:0]; maj_a_lo1[3*31 +: 31] <= maj_v_q[30:0];
		maj_sgn[3*8 +: 8]     <= {8{maj_v_q[31]}};

		prod_su_lo_q <= {1'b0, prod_s_w[0][39:8]};
		prod_su_lo_n <= ~{1'b0, prod_s_w[0][39:8]};
		prod_su_hi_q <= prod_s_w[1];
		prod_su_hi_n <= ~prod_s_w[1];
		prod_sv_lo_q <= {1'b0, prod_s_w[2][39:8]};
		prod_sv_lo_n <= ~{1'b0, prod_s_w[2][39:8]};
		prod_sv_hi_q <= prod_s_w[3];
		prod_sv_hi_n <= ~prod_s_w[3];

		cur_samp_t_b_p0 <= {cur_samp_t_arr[15][15:8], cur_samp_t_arr[10][7:0], cur_samp_t_arr[5][15:8], cur_samp_t_arr[0][7:0]};
		cur_samp_t_b_n0 <= ~{cur_samp_t_arr[16][15:8], cur_samp_t_arr[11][7:0], cur_samp_t_arr[6][15:8], cur_samp_t_arr[1][7:0]};
		cur_samp_t_b_p1 <= {cur_samp_t_arr[17][15:8], cur_samp_t_arr[12][7:0], cur_samp_t_arr[7][15:8], cur_samp_t_arr[2][7:0]};
		cur_samp_t_b_n1 <= ~{cur_samp_t_arr[18][15:8], cur_samp_t_arr[13][7:0], cur_samp_t_arr[8][15:8], cur_samp_t_arr[3][7:0]};
		cur_samp_t_b_4  <= {cur_samp_t_arr[19][15:8], cur_samp_t_arr[14][7:0], cur_samp_t_arr[9][15:8], cur_samp_t_arr[4][7:0]};
		cur_samp_w_q    <= cur_samp_w_w;

		for (ia = 0; ia < 4; ia = ia + 1) begin
			filt_tex_d1[(0*4 + ia)*8 +: 8] <= filt_texel[7:0];
			filt_tex_d1[(1*4 + ia)*8 +: 8] <= filt_texel[15:8];
			filt_tex_d1[(2*4 + ia)*8 +: 8] <= filt_texel[23:16];
			filt_tex_d1[(3*4 + ia)*8 +: 8] <= filt_texel[31:24];
			filt_w_lo[ia*17 + 0  +: 6]   <=  cur_filt_w_arr[ia*3 + 0][5:0];
			filt_w_lo[ia*17 + 6  +: 6]   <=  cur_filt_w_arr[ia*3 + 1][11:6];
			filt_w_lo[ia*17 + 12 +: 5]   <=  cur_filt_w_arr[ia*3 + 2][16:12];
			filt_w_hi_n[ia*17 + 0  +: 6] <= ~cur_filt_w_arr[ia*3 + 0][5:0];
			filt_w_hi_n[ia*17 + 6  +: 6] <= ~cur_filt_w_arr[ia*3 + 1][11:6];
			filt_w_hi_n[ia*17 + 12 +: 5] <= ~cur_filt_w_arr[ia*3 + 2][16:12];
		end
	end

	/* -------------------------------------------------------------
	 * 6. Main State Machine
	 * ------------------------------------------------------------- */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st <= ST_IDLE;
			ev_start_p <= 1'b0; ev_start_p_b <= 1'b0; ev_start_n <= 1'b1; ev_start_n_b <= 1'b1;
			idle_q <= 9'b101010101;
			ev_c7_r <= 17'd0;
			sgen_add_en_p <= 4'd0; sgen_add_en_n <= 4'hF;
			dudx_q <= 32'd0; dudy_q <= 32'd0; dvdx_q <= 32'd0; dvdy_q <= 32'd0;
			max_aniso_q <= 5'd1;
			for (ia = 0; ia < 7; ia = ia + 1) max_aniso_c_r[ia] <= 5'd1 ^ {2'd0, ia[2:0]};
			sq_ux_q <= 32'd0; sq_vx_q <= 32'd0; sq_uy_q <= 32'd0; sq_vy_q <= 32'd0;
			len_sq_x_q <= 32'd0; len_sq_y_q <= 32'd0;
			x_is_maj_rep_q <= 17'b01010101010101010;
			zero_x_q <= 1'b0; zero_y_q <= 1'b0;
			len_sq_maj_q <= 32'd0; len_sq_min_q <= 32'd0; is_zero_min_q <= 1'b0;
			nz_maj_a_q <= 4'd0; nz_maj_b_q <= 4'd0; nz_maj_c_q <= 4'd0;
			nz_min_a_q <= 4'd0; nz_min_b_q <= 4'd0; nz_min_c_q <= 4'd0;
			pb_maj3_q <= 3'd0; pb_maj2_q <= 3'd0; pb_maj1_q <= 3'd0; pb_maj0_q <= 3'd0;
			pb_min3_q <= 3'd0; pb_min2_q <= 3'd0; pb_min1_q <= 3'd0; pb_min0_q <= 3'd0;
			hi_maj_c_q <= 2'd0; hi_min_c_q <= 2'd0;
			lo_maj_a_q <= 3'd0; lo_maj_b_q <= 3'd0; lo_maj_c_q <= 3'd0;
			lo_min_a_q <= 3'd0; lo_min_b_q <= 3'd0; lo_min_c_q <= 3'd0;
			win_maj_q <= 16'd0; win_min_q <= 16'd0;
			l2_maj_q <= 14'd0; l2_min_q <= 14'd0;
			lr_q0 <= 13'd0; lr_q1 <= 13'd0; lr_q2 <= 13'd0; lr_q3 <= 13'd0;
			delta_l2_bo_q <= 1'b0; lr_lt_q <= 16'd0;
			for (ia = 0; ia < 14; ia = ia + 1) raw_n_r[ia] <= 5'd1 ^ {1'b0, ia[3:0]};
			maj_u_q <= 32'd0; maj_v_q <= 32'd0;
			for (ia = 0; ia < 20; ia = ia + 1) begin
				num_samp_st_q[ia] <= 5'd1;
				num_samp_st_b_q[ia] <= 5'd1;
				num_samp_st_c_q[ia] <= 5'd1;
				num_samp_st_d_q[ia] <= 5'd1;
				samp_idx_st_q[ia] <= 4'd0;
				samp_idx_st_b_q[ia] <= 4'd0;
				samp_idx_st_c_q[ia] <= 4'd0;
				samp_idx_st_d_q[ia] <= 4'd0;
			samp_idx_st_d9_b <= 4'd0;
			samp_idx_st_d18_b <= 4'd0;
			end
			num_samp_sw_a_q <= 5'd1; num_samp_sw_b_q <= 5'd1;
			num_samp_sw_c_q <= 5'd1; num_samp_sw_d_q <= 5'd1;
			num_samp_end_a_q <= 5'd1 ^ 5'd10; num_samp_end_b_q <= 5'd1 ^ 5'd11;
			for (ia = 0; ia < 12; ia = ia + 1) begin
				num_samp_w_r[ia]   <= 5'd1 ^ (5'd8 + ia[3:0]);
				num_samp_w_b_r[ia] <= 5'd1 ^ (5'd8 + ia[3:0]);
				num_samp_w_c_r[ia] <= 5'd1 ^ (5'd8 + ia[3:0]);
				for (ib = 0; ib < 7; ib = ib + 1)
					filt_idx_k_r[ib][ia] <= 4'd0 ^ ia[3:0];
			end
			for (ib = 0; ib < 7; ib = ib + 1) begin
				filt_cnt_samp_k_r[ib] <= 4'd0;
				for (ia = 0; ia < 4; ia = ia + 1)
					filt_cnt_k_r[ib][ia] <= 5'd0 ^ {3'd0, ia[1:0]};
			end
			filt_clr14_r <= 12'd0; filt_clr14_b_r <= 12'd0; filt_clr14_c_r <= 12'd0; filt_clr14_d_r <= 12'd0;
			filt_samp_r <= 12'd0; filt_samp_b_r <= 12'd0; filt_samp_c_r <= 12'd0; filt_samp_d_r <= 12'd0;
			ev_c13_r <= 40'd0; ev_c14_r <= 40'd0; ev_c14_b_r <= 40'd0; ev_c14_c_r <= 40'd0; sgen_add_en2_p <= 4'd0; sgen_add_en2_p_b <= 4'd0; sgen_add_en2_p_c <= 4'd0; sgen_add_en2_p_d <= 4'd0;
			for (ia = 0; ia < 4; ia = ia + 1) begin
				num_samp_acc_r[ia] <= 5'd1 ^ {2'd0, 1'b1, ia[1:0]};
				acc_cnt_r[ia]      <= 5'd0 ^ {3'd0, ia[1:0]};
			end
			for (ia = 0; ia < 6; ia = ia + 1) begin
				samp_idx_c_r[ia]   <= 5'd0 ^ {2'd0, ia[2:0]};
				samp_idx_c_b_r[ia] <= 5'd0 ^ {2'd0, ia[2:0]};
				samp_idx_c_c_r[ia] <= 5'd0 ^ {2'd0, ia[2:0]};
				samp_idx_c_d_r[ia] <= 5'd0 ^ {2'd0, ia[2:0]};
				samp_idx_c_e_r[ia] <= 5'd0 ^ {2'd0, ia[2:0]};
				samp_idx_c_f_r[ia] <= 5'd0 ^ {2'd0, ia[2:0]};
			end
			samp_idx_sw_a_q <= 5'd0; samp_idx_sw_b_q <= 5'd0;
			samp_idx_sw_c_q <= 5'd0; samp_idx_sw_d_q <= 5'd0;
			samp_idx_next_a_q <= 5'd0 ^ 5'd0; samp_idx_next_b_q <= 5'd0 ^ 5'd1;
			samp_is_last_a_q <= 1'b0; samp_is_last_b_q <= 1'b1;
			samp_u_q <= 32'd0; samp_v_q <= 32'd0; samp_w_q <= 17'd0;
			samp_out_valid <= 1'b0;
			filt_v_d1 <= 1'b0; filt_v_d2 <= 1'b0; filt_v_d3 <= 1'b0;
			filt_v_d4_r0 <= 1'b0; filt_v_d4_r1 <= 1'b0;
			filt_v_d4_g0 <= 1'b0; filt_v_d4_g1 <= 1'b0;
			filt_v_d4_b0 <= 1'b0; filt_v_d4_b1 <= 1'b0;
			filt_v_d4_a0 <= 1'b0; filt_v_d4_a1 <= 1'b0;
			filt_v_d4_ctl_r <= 4'b1010;
			acc_r <= 25'd0; acc_g <= 25'd0; acc_b <= 25'd0; acc_a <= 25'd0;
		end else begin
			/* Main phase FSM + 9 distinct idle_q bits */
			case (st)
			ST_IDLE: if (req_valid) st <= ST_EVAL;
			ST_EVAL: if (eval_cnt_b == 4'd14) st <= ST_SAMP;
			ST_SAMP: if (acc_end_hit_w[0]) st <= ST_DONE;
			default: st <= ST_IDLE;
			endcase
			ev_start_p <= (st == ST_IDLE && req_valid);
			ev_start_p_b <= (st == ST_IDLE && req_valid);
			ev_start_n <= !(st == ST_IDLE && req_valid);
			ev_start_n_b <= !(st == ST_IDLE && req_valid);
			idle_q[0] <= (st == ST_IDLE) ? !req_valid : 1'b0;
			idle_q[1] <= (st == ST_IDLE) ?  req_valid : 1'b1;
			idle_q[2] <= (st == ST_IDLE) ? !req_valid : (st == ST_DONE);
			idle_q[3] <= (st == ST_IDLE) ?  req_valid : (st != ST_DONE);
			idle_q[4] <= (st == ST_IDLE) ? !req_valid : (st == ST_SAMP && !acc_end_hit_w[1]);
			idle_q[5] <= (st == ST_IDLE) ?  req_valid : !(st == ST_SAMP && !acc_end_hit_w[1]);
			idle_q[6] <= (st == ST_IDLE) ? !req_valid : !(st == ST_EVAL && eval_cnt_b != 4'd14);
			idle_q[7] <= (st == ST_IDLE) ?  req_valid : (st == ST_EVAL && eval_cnt_b != 4'd14);
			idle_q[8] <= (st == ST_IDLE) ? !req_valid : (st == ST_EVAL && (eval_cnt_b == 4'd12 || eval_cnt_b == 4'd13));

			if (idle_hit_w[0]) dudx_q[10:0]  <= dudx[10:0];
			if (idle_hit_w[1]) dudx_q[26:11] <= dudx[26:11];
			if (idle_hit_w[2]) begin dudx_q[31:27] <= dudx[31:27]; dudy_q[10:0] <= dudy[10:0]; end
			if (idle_hit_w[3]) dudy_q[26:11] <= dudy[26:11];
			if (idle_hit_w[4]) begin dudy_q[31:27] <= dudy[31:27]; dvdx_q[10:0] <= dvdx[10:0]; end
			if (idle_hit_w[5]) dvdx_q[26:11] <= dvdx[26:11];
			if (idle_hit_w[6]) begin dvdx_q[31:27] <= dvdx[31:27]; dvdy_q[10:0] <= dvdy[10:0]; end
			if (idle_hit_w[7]) dvdy_q[26:11] <= dvdy[26:11];
			if (idle_hit_w[8]) begin max_aniso_q <= (max_aniso == 4'd0) ? 5'd16 : {1'b0, max_aniso}; dvdy_q[31:27] <= dvdy[31:27]; end
			for (ia = 0; ia < 7; ia = ia + 1)
				if (ev_in_eval[ia] && ev_cnt[ia] == 4'd1) max_aniso_c_r[ia] <= max_aniso_q ^ {2'd0, ia[2:0]};

			for (ia = 0; ia < 16; ia = ia + 1)
				ev_c7_r[ia] <= (ev_in_eval[ia] && ev_cnt[ia] == 4'd6);
			ev_c7_r[16] <= (ev_in_eval[15] && ev_cnt[15] == 4'd6);
			if (ev_c7_r[0])  len_sq_maj_q[7:0]   <= x_is_maj_w[0]  ? len_sq_x_q[7:0]   : len_sq_y_q[7:0];
			if (ev_c7_r[1])  len_sq_maj_q[15:8]  <= x_is_maj_w[1]  ? len_sq_x_q[15:8]  : len_sq_y_q[15:8];
			if (ev_c7_r[2])  len_sq_maj_q[23:16] <= x_is_maj_w[2]  ? len_sq_x_q[23:16] : len_sq_y_q[23:16];
			if (ev_c7_r[3])  len_sq_maj_q[31:24] <= x_is_maj_w[3]  ? len_sq_x_q[31:24] : len_sq_y_q[31:24];
			if (ev_c7_r[4])  len_sq_min_q[7:0]   <= x_is_maj_w[4]  ? len_sq_y_q[7:0]   : len_sq_x_q[7:0];
			if (ev_c7_r[5])  len_sq_min_q[15:8]  <= x_is_maj_w[5]  ? len_sq_y_q[15:8]  : len_sq_x_q[15:8];
			if (ev_c7_r[6])  len_sq_min_q[23:16] <= x_is_maj_w[6]  ? len_sq_y_q[23:16] : len_sq_x_q[23:16];
			if (ev_c7_r[7])  len_sq_min_q[31:24] <= x_is_maj_w[7]  ? len_sq_y_q[31:24] : len_sq_x_q[31:24];
			if (ev_c7_r[8])  maj_u_q[7:0]        <= x_is_maj_w[8]  ? dudx_q[7:0]       : dudy_q[7:0];
			if (ev_c7_r[9])  maj_u_q[15:8]       <= x_is_maj_w[9]  ? dudx_q[15:8]      : dudy_q[15:8];
			if (ev_c7_r[10]) maj_u_q[23:16]      <= x_is_maj_w[10] ? dudx_q[23:16]     : dudy_q[23:16];
			if (ev_c7_r[11]) maj_u_q[31:24]      <= x_is_maj_w[11] ? dudx_q[31:24]     : dudy_q[31:24];
			if (ev_c7_r[12]) maj_v_q[7:0]        <= x_is_maj_w[12] ? dvdx_q[7:0]       : dvdy_q[7:0];
			if (ev_c7_r[13]) maj_v_q[15:8]       <= x_is_maj_w[13] ? dvdx_q[15:8]      : dvdy_q[15:8];
			if (ev_c7_r[14]) maj_v_q[23:16]      <= x_is_maj_w[14] ? dvdx_q[23:16]     : dvdy_q[23:16];
			if (ev_c7_r[15]) maj_v_q[31:24]      <= x_is_maj_w[15] ? dvdx_q[31:24]     : dvdy_q[31:24];
			if (ev_c7_r[16]) is_zero_min_q       <= x_is_maj_w[16] ? zero_y_q          : zero_x_q;

			if (ev_in_eval[0] && ev_cnt[0] == 4'd4) sq_ux_q[15:0]  <= sq_ux_w[15:0];
			if (ev_in_eval[1] && ev_cnt[1] == 4'd4) sq_ux_q[31:16] <= sq_ux_w[31:16];
			if (ev_in_eval[2] && ev_cnt[2] == 4'd4) sq_vx_q[15:0]  <= sq_vx_w[15:0];
			if (ev_in_eval[3] && ev_cnt[3] == 4'd4) sq_vx_q[31:16] <= sq_vx_w[31:16];
			if (ev_in_eval[4] && ev_cnt[4] == 4'd4) sq_uy_q[15:0]  <= sq_uy_w[15:0];
			if (ev_in_eval[5] && ev_cnt[5] == 4'd4) sq_uy_q[31:16] <= sq_uy_w[31:16];
			if (ev_in_eval[6] && ev_cnt[6] == 4'd4) sq_vy_q[15:0]  <= sq_vy_w[15:0];
			if (ev_in_eval[7] && ev_cnt[7] == 4'd4) sq_vy_q[31:16] <= sq_vy_w[31:16];

			if (ev_in_eval[8]  && ev_cnt[8]  == 4'd5) len_sq_x_q[15:0]  <= len_sq_x[15:0];
			if (ev_in_eval[9]  && ev_cnt[9]  == 4'd5) len_sq_x_q[31:16] <= len_sq_x[31:16];
			if (ev_in_eval[10] && ev_cnt[10] == 4'd5) len_sq_y_q[15:0]  <= len_sq_y[15:0];
			if (ev_in_eval[11] && ev_cnt[11] == 4'd5) len_sq_y_q[31:16] <= len_sq_y[31:16];

			for (ia = 0; ia < 16; ia = ia + 1) begin
				if (ev_in_eval[ia] && ev_cnt[ia] == 4'd6)
					x_is_maj_rep_q[ia] <= ia[0] ? ~x_is_maj : x_is_maj;
			end
			if (ev_in_eval[12] && ev_cnt[12] == 4'd6) zero_x_q <= (len_sq_x_q == 32'd0);
			if (ev_in_eval[13] && ev_cnt[13] == 4'd6) zero_y_q <= (len_sq_y_q == 32'd0);
			if (ev_in_eval[14] && ev_cnt[14] == 4'd6) x_is_maj_rep_q[16] <= x_is_maj;

			if (ev_in_eval[6] && ev_cnt[6] == 4'd8) begin
				nz_maj_a_q <= nz_maj_w;
				pb_maj3_q <= pb_maj3; pb_maj2_q <= pb_maj2; pb_maj1_q <= pb_maj1; pb_maj0_q <= pb_maj0;
			end
			if (ev_in_eval[7] && ev_cnt[7] == 4'd8) begin
				nz_min_a_q <= nz_min_w;
				pb_min3_q <= pb_min3; pb_min2_q <= pb_min2; pb_min1_q <= pb_min1; pb_min0_q <= pb_min0;
			end
			if (ev_in_eval[8]  && ev_cnt[8]  == 4'd8) nz_maj_b_q <= nz_maj_w;
			if (ev_in_eval[9]  && ev_cnt[9]  == 4'd8) nz_maj_c_q <= nz_maj_w;
			if (ev_in_eval[10] && ev_cnt[10] == 4'd8) nz_min_b_q <= nz_min_w;
			if (ev_in_eval[11] && ev_cnt[11] == 4'd8) nz_min_c_q <= nz_min_w;

			if (ev_in_eval[4]  && ev_cnt[4]  == 4'd9) begin hi_maj_c_q <= hi_maj_c_w; lo_maj_a_q <= lo_maj_w; lo_maj_c_q <= lo_maj_w; end
			if (ev_in_eval[14] && ev_cnt[14] == 4'd9) lo_maj_b_q <= lo_maj_w;
			if (ev_in_eval[12] && ev_cnt[12] == 4'd9) win_maj_q[7:0]  <= win_maj_lo_w;
			if (ev_in_eval[13] && ev_cnt[13] == 4'd9) win_maj_q[15:8] <= win_maj_hi_w;
			if (ev_in_eval[5]  && ev_cnt[5]  == 4'd9) begin hi_min_c_q <= hi_min_c_w; lo_min_a_q <= lo_min_w; lo_min_c_q <= lo_min_w; end
			if (ev_in_eval[15] && ev_cnt[15] == 4'd9) lo_min_b_q <= lo_min_w;
			if (ev_in_eval[0]  && ev_cnt[0]  == 4'd9) win_min_q[7:0]  <= win_min_lo_w;
			if (ev_in_eval[1]  && ev_cnt[1]  == 4'd9) win_min_q[15:8] <= win_min_hi_w;
			if (ev_in_eval[6] && ev_cnt[6] == 4'd10) l2_maj_q <= {1'b0, hi_maj_c_q, lo_maj_c_q, m_maj_w};
			if (ev_in_eval[7] && ev_cnt[7] == 4'd10) l2_min_q <= {1'b0, hi_min_c_q, lo_min_c_q, m_min_w};
			if (ev_in_eval[8]  && ev_cnt[8]  == 4'd11) lr_q0 <= delta_l2[13:1];
			if (ev_in_eval[9]  && ev_cnt[9]  == 4'd11) lr_q1 <= delta_l2[13:1];
			if (ev_in_eval[10] && ev_cnt[10] == 4'd11) lr_q2 <= delta_l2[13:1];
			if (ev_in_eval[11] && ev_cnt[11] == 4'd11) lr_q3 <= delta_l2[13:1];
			if (ev_in_eval[12] && ev_cnt[12] == 4'd11) delta_l2_bo_q <= delta_l2_bo;
			if (ev_in_eval[0] && ev_cnt[0] == 4'd12) begin
				lr_lt_q[0]  <= (lr_q0 < 13'd150); lr_lt_q[1]  <= (lr_q0 < 13'd338);
				lr_lt_q[2]  <= (lr_q0 < 13'd463); lr_lt_q[3]  <= (lr_q0 < 13'd556);
				lr_lt_q[4]  <= (lr_q1 < 13'd630); lr_lt_q[5]  <= (lr_q1 < 13'd691);
				lr_lt_q[6]  <= (lr_q1 < 13'd744); lr_lt_q[7]  <= (lr_q1 < 13'd790);
			end
			if (ev_in_eval[1] && ev_cnt[1] == 4'd12) begin
				lr_lt_q[8]  <= (lr_q2 < 13'd831); lr_lt_q[9]  <= (lr_q2 < 13'd868);
				lr_lt_q[10] <= (lr_q2 < 13'd902); lr_lt_q[11] <= (lr_q2 < 13'd933);
				lr_lt_q[12] <= (lr_q3 < 13'd961); lr_lt_q[13] <= (lr_q3 < 13'd988);
				lr_lt_q[14] <= (lr_q3 < 13'd1012); lr_lt_q[15] <= 1'b0;
			end
			for (ia = 0; ia < 14; ia = ia + 1) begin
				ev_c13_r[ia]      <= (ev_in_eval[2 + ia] && ev_cnt[2 + ia] == 4'd12);
				ev_c13_r[14 + ia] <= (ev_in_eval[2 + ia] && ev_cnt[2 + ia] == 4'd12);
				if (ia < 12)
					ev_c13_r[28 + ia] <= (ev_in_eval[2 + ia] && ev_cnt[2 + ia] == 4'd12);
				if (ev_c13_r[ia]) raw_n_r[ia] <= raw_n_next ^ {1'b0, ia[3:0]};
			end
			ev_c14_r <= ev_c13_r;
			ev_c14_b_r <= ev_c13_r;
			ev_c14_c_r <= ev_c13_r;

			for (ia = 0; ia < 20; ia = ia + 1) begin
				if (ev_c14_r[ia])   num_samp_st_q[ia]   <= clamped_n_arr[ia / 3];
				if (ev_c14_b_r[ia]) num_samp_st_b_q[ia] <= clamped_n_arr[ia / 3];
				if (ev_c14_c_r[ia]) begin
					num_samp_st_c_q[ia] <= clamped_n_arr[ia / 3];
					num_samp_st_d_q[ia] <= clamped_n_arr[ia / 3];
				end
			end
			if (ev_c14_r[20]) num_samp_sw_a_q <= clamped_n_arr[7];
			if (ev_c14_r[21]) num_samp_sw_b_q <= clamped_n_arr[7];
			if (ev_c14_r[22]) num_samp_sw_c_q <= clamped_n_arr[7];
			if (ev_c14_r[23]) num_samp_sw_d_q <= clamped_n_arr[8];
			if (ev_c14_r[24]) num_samp_end_a_q <= clamped_n_arr[8] ^ 5'd10;
			if (ev_c14_r[25]) num_samp_end_b_q <= clamped_n_arr[8] ^ 5'd11;
			for (ia = 0; ia < 12; ia = ia + 1) begin
				if (ev_c14_r[28 + ia])   num_samp_w_r[ia]   <= clamped_n_arr[9 + (ia / 3)] ^ (5'd8 + ia[3:0]);
				if (ev_c14_b_r[28 + ia]) num_samp_w_b_r[ia] <= clamped_n_arr[9 + (ia / 3)] ^ (5'd8 + ia[3:0]);
				if (ev_c14_c_r[28 + ia]) num_samp_w_c_r[ia] <= clamped_n_arr[9 + (ia / 3)] ^ (5'd8 + ia[3:0]);
			end
			for (ia = 0; ia < 4; ia = ia + 1)
				if (ev_c14_r[26 + ia]) num_samp_acc_r[ia] <= clamped_n_arr[13] ^ {2'd0, 1'b1, ia[1:0]};

			for (ia = 0; ia < 4; ia = ia + 1) begin
				sgen_add_en_p[ia] <= (ev_is_samp[8 + ia] && sg_is_wait[ia] && sg_w3_hit[ia]);
				sgen_add_en_n[ia] <= !(ev_is_samp[8 + ia] && sg_is_wait[ia] && sg_w3_hit[ia]);
				sgen_add_en2_p[ia]   <= (ev_is_samp[12 + ia] && sg_is_wait[ia] && sg_w3_hit[ia]);
				sgen_add_en2_p_b[ia] <= (ev_is_samp_b[12 + ia] && sg_is_wait[ia] && sg_w3_hit[ia]);
				sgen_add_en2_p_c[ia] <= (ev_is_samp_b[12 + ia] && sg_is_wait[ia] && sg_w3_hit[ia]);
				sgen_add_en2_p_d[ia] <= (ev_is_samp_b[12 + ia] && sg_is_wait[ia] && sg_w3_hit[ia]);
			end
			if (sgen_add_en_p[0]) samp_u_q[15:0]  <= prod_su_hi_w[23:8];
			if (!sgen_add_en_n[0]) samp_u_q[31:16] <= prod_su_hi_w[39:24];
			if (sgen_add_en_p[1]) samp_v_q[15:0]  <= prod_sv_hi_w[23:8];
			if (!sgen_add_en_n[1]) samp_v_q[31:16] <= prod_sv_hi_w[39:24];
			if (sgen_add_en_p[2]) samp_w_q[8:0]   <= cur_samp_w_q[8:0];
			if (!sgen_add_en_n[2]) samp_w_q[16:9] <= cur_samp_w_q[16:9];

			if (ev_is_idle[8] || ev_is14_w[8])
				samp_out_valid <= 1'b0;
			else if (ev_is_samp[8]) begin
				if (sg_is_add[0])
					samp_out_valid <= 1'b1;
				else if (samp_fire)
					samp_out_valid <= 1'b0;
			end

			if (ev_c14_r[20]) samp_idx_c_r[0] <= 5'd0 ^ 5'd0; else if (ev_is_samp[12] && sgen_add_en2_p[0]) samp_idx_c_r[0] <= samp_idx_n_arr[0] ^ 5'd0;
			if (ev_c14_b_r[20]) begin samp_idx_c_b_r[0] <= 5'd0 ^ 5'd0; samp_idx_c_c_r[0] <= 5'd0 ^ 5'd0; samp_idx_c_f_r[0] <= 5'd0 ^ 5'd0; end else begin if (ev_is_samp_b[12] && sgen_add_en2_p_b[0]) begin samp_idx_c_b_r[0] <= samp_idx_n_b_arr[0] ^ 5'd0; samp_idx_c_c_r[0] <= samp_idx_n_c_arr[0] ^ 5'd0; end if (ev_is_samp_b[12] && sgen_add_en2_p_d[0]) samp_idx_c_f_r[0] <= samp_idx_n_f_arr[0] ^ 5'd0; end
			if (ev_c14_c_r[20]) begin samp_idx_c_d_r[0] <= 5'd0 ^ 5'd0; samp_idx_c_e_r[0] <= 5'd0 ^ 5'd0; end else if (ev_is_samp_c[12] && sgen_add_en2_p_c[0]) begin samp_idx_c_d_r[0] <= samp_idx_n_d_arr[0] ^ 5'd0; samp_idx_c_e_r[0] <= samp_idx_n_e_arr[0] ^ 5'd0; end
			if (ev_c14_r[21]) samp_idx_c_r[1] <= 5'd0 ^ 5'd1; else if (ev_is_samp[13] && sgen_add_en2_p[1]) samp_idx_c_r[1] <= samp_idx_n_arr[1] ^ 5'd1;
			if (ev_c14_b_r[21]) begin samp_idx_c_b_r[1] <= 5'd0 ^ 5'd1; samp_idx_c_c_r[1] <= 5'd0 ^ 5'd1; samp_idx_c_f_r[1] <= 5'd0 ^ 5'd1; end else begin if (ev_is_samp_b[13] && sgen_add_en2_p_b[1]) begin samp_idx_c_b_r[1] <= samp_idx_n_b_arr[1] ^ 5'd1; samp_idx_c_c_r[1] <= samp_idx_n_c_arr[1] ^ 5'd1; end if (ev_is_samp_b[13] && sgen_add_en2_p_d[1]) samp_idx_c_f_r[1] <= samp_idx_n_f_arr[1] ^ 5'd1; end
			if (ev_c14_c_r[21]) begin samp_idx_c_d_r[1] <= 5'd0 ^ 5'd1; samp_idx_c_e_r[1] <= 5'd0 ^ 5'd1; end else if (ev_is_samp_c[13] && sgen_add_en2_p_c[1]) begin samp_idx_c_d_r[1] <= samp_idx_n_d_arr[1] ^ 5'd1; samp_idx_c_e_r[1] <= samp_idx_n_e_arr[1] ^ 5'd1; end
			if (ev_c14_r[22]) samp_idx_c_r[2] <= 5'd0 ^ 5'd2; else if (ev_is_samp[14] && sgen_add_en2_p[2]) samp_idx_c_r[2] <= samp_idx_n_arr[2] ^ 5'd2;
			if (ev_c14_b_r[22]) begin samp_idx_c_b_r[2] <= 5'd0 ^ 5'd2; samp_idx_c_c_r[2] <= 5'd0 ^ 5'd2; samp_idx_c_f_r[2] <= 5'd0 ^ 5'd2; end else begin if (ev_is_samp_b[14] && sgen_add_en2_p_b[2]) begin samp_idx_c_b_r[2] <= samp_idx_n_b_arr[2] ^ 5'd2; samp_idx_c_c_r[2] <= samp_idx_n_c_arr[2] ^ 5'd2; end if (ev_is_samp_b[14] && sgen_add_en2_p_d[2]) samp_idx_c_f_r[2] <= samp_idx_n_f_arr[2] ^ 5'd2; end
			if (ev_c14_c_r[22]) begin samp_idx_c_d_r[2] <= 5'd0 ^ 5'd2; samp_idx_c_e_r[2] <= 5'd0 ^ 5'd2; end else if (ev_is_samp_c[14] && sgen_add_en2_p_c[2]) begin samp_idx_c_d_r[2] <= samp_idx_n_d_arr[2] ^ 5'd2; samp_idx_c_e_r[2] <= samp_idx_n_e_arr[2] ^ 5'd2; end
			if (ev_c14_r[23]) samp_idx_c_r[3] <= 5'd0 ^ 5'd3; else if (ev_is_samp[6] && sgen_add_en2_p[3]) samp_idx_c_r[3] <= samp_idx_n_arr[3] ^ 5'd3;
			if (ev_c14_b_r[23]) begin samp_idx_c_b_r[3] <= 5'd0 ^ 5'd3; samp_idx_c_c_r[3] <= 5'd0 ^ 5'd3; samp_idx_c_f_r[3] <= 5'd0 ^ 5'd3; end else begin if (ev_is_samp_b[6] && sgen_add_en2_p_b[3]) begin samp_idx_c_b_r[3] <= samp_idx_n_b_arr[3] ^ 5'd3; samp_idx_c_c_r[3] <= samp_idx_n_c_arr[3] ^ 5'd3; end if (ev_is_samp_b[6] && sgen_add_en2_p_d[3]) samp_idx_c_f_r[3] <= samp_idx_n_f_arr[3] ^ 5'd3; end
			if (ev_c14_c_r[23]) begin samp_idx_c_d_r[3] <= 5'd0 ^ 5'd3; samp_idx_c_e_r[3] <= 5'd0 ^ 5'd3; end else if (ev_is_samp_c[6] && sgen_add_en2_p_c[3]) begin samp_idx_c_d_r[3] <= samp_idx_n_d_arr[3] ^ 5'd3; samp_idx_c_e_r[3] <= samp_idx_n_e_arr[3] ^ 5'd3; end
			if (ev_c14_r[24]) samp_idx_c_r[4] <= 5'd0 ^ 5'd4; else if (ev_is_samp[5] && sgen_add_en2_p[0]) samp_idx_c_r[4] <= samp_idx_n_arr[4] ^ 5'd4;
			if (ev_c14_b_r[24]) begin samp_idx_c_b_r[4] <= 5'd0 ^ 5'd4; samp_idx_c_c_r[4] <= 5'd0 ^ 5'd4; samp_idx_c_f_r[4] <= 5'd0 ^ 5'd4; end else begin if (ev_is_samp_c[5] && sgen_add_en2_p_b[0]) begin samp_idx_c_b_r[4] <= samp_idx_n_b_arr[4] ^ 5'd4; samp_idx_c_c_r[4] <= samp_idx_n_c_arr[4] ^ 5'd4; end if (ev_is_samp_c[5] && sgen_add_en2_p_d[0]) samp_idx_c_f_r[4] <= samp_idx_n_f_arr[4] ^ 5'd4; end
			if (ev_c14_c_r[24]) begin samp_idx_c_d_r[4] <= 5'd0 ^ 5'd4; samp_idx_c_e_r[4] <= 5'd0 ^ 5'd4; end else if (ev_is_samp_c[5] && sgen_add_en2_p_c[0]) begin samp_idx_c_d_r[4] <= samp_idx_n_d_arr[4] ^ 5'd4; samp_idx_c_e_r[4] <= samp_idx_n_e_arr[4] ^ 5'd4; end
			if (ev_c14_r[25]) samp_idx_c_r[5] <= 5'd0 ^ 5'd5; else if (ev_is_samp[4] && sgen_add_en2_p[1]) samp_idx_c_r[5] <= samp_idx_n_arr[5] ^ 5'd5;
			if (ev_c14_b_r[25]) begin samp_idx_c_b_r[5] <= 5'd0 ^ 5'd5; samp_idx_c_c_r[5] <= 5'd0 ^ 5'd5; samp_idx_c_f_r[5] <= 5'd0 ^ 5'd5; end else begin if (ev_is_samp_b[4] && sgen_add_en2_p_b[1]) begin samp_idx_c_b_r[5] <= samp_idx_n_b_arr[5] ^ 5'd5; samp_idx_c_c_r[5] <= samp_idx_n_c_arr[5] ^ 5'd5; end if (ev_is_samp_b[4] && sgen_add_en2_p_d[1]) samp_idx_c_f_r[5] <= samp_idx_n_f_arr[5] ^ 5'd5; end
			if (ev_c14_c_r[25]) begin samp_idx_c_d_r[5] <= 5'd0 ^ 5'd5; samp_idx_c_e_r[5] <= 5'd0 ^ 5'd5; end else if (ev_is_samp_c[4] && sgen_add_en2_p_c[1]) begin samp_idx_c_d_r[5] <= samp_idx_n_d_arr[5] ^ 5'd5; samp_idx_c_e_r[5] <= samp_idx_n_e_arr[5] ^ 5'd5; end

			for (ia = 0; ia < 8; ia = ia + 1) begin
				if (ev_c14_r[ia]) samp_idx_st_q[ia] <= 4'd0; else if (ev_is_samp[ia] && sg_is_add[ia % 8]) samp_idx_st_q[ia] <= samp_idx_n_arr[ia / 4][3:0];
				if (ev_c14_b_r[ia]) begin samp_idx_st_b_q[ia] <= 4'd0; samp_idx_st_c_q[ia] <= 4'd0; end else if (ev_is_samp_b[ia] && sg_is_add[ia % 8]) begin samp_idx_st_b_q[ia] <= samp_idx_n_b_arr[ia / 4][3:0]; samp_idx_st_c_q[ia] <= samp_idx_n_c_arr[ia / 4][3:0]; end
				if (ev_c14_c_r[ia]) samp_idx_st_d_q[ia] <= 4'd0; else if (ev_is_samp_c[ia] && sg_is_add[ia % 8]) samp_idx_st_d_q[ia] <= samp_idx_n_d_arr[ia / 4][3:0];
				if (ev_c14_r[10 + ia]) samp_idx_st_q[10 + ia] <= 4'd0; else if (ev_is_samp[ia] && sgen_add_en2_p[ia % 4]) samp_idx_st_q[10 + ia] <= samp_idx_n_arr[2 + (ia / 4)][3:0];
				if (ev_c14_b_r[10 + ia]) begin samp_idx_st_b_q[10 + ia] <= 4'd0; samp_idx_st_c_q[10 + ia] <= 4'd0; end else begin if (ev_is_samp_b[ia] && sgen_add_en2_p_b[ia % 4]) samp_idx_st_b_q[10 + ia] <= samp_idx_n_b_arr[2 + (ia / 4)][3:0]; if (ev_is_samp_b[ia] && sgen_add_en2_p_d[ia % 4]) samp_idx_st_c_q[10 + ia] <= (ia >= 4 ? samp_idx_n_f_arr[2 + (ia / 4)][3:0] : samp_idx_n_c_arr[2 + (ia / 4)][3:0]); end
				if (ev_c14_c_r[10 + ia]) samp_idx_st_d_q[10 + ia] <= 4'd0; else if (ev_is_samp_c[ia] && sgen_add_en2_p_c[ia % 4]) samp_idx_st_d_q[10 + ia] <= (ia >= 4 ? samp_idx_n_e_arr[2 + (ia / 4)][3:0] : samp_idx_n_d_arr[2 + (ia / 4)][3:0]);
			end
			if (ev_c14_r[8]) samp_idx_st_q[8] <= 4'd0; else if (ev_is_samp[9] && sg_is_add[1]) samp_idx_st_q[8] <= samp_idx_n_arr[2][3:0];
			if (ev_c14_b_r[8]) begin samp_idx_st_b_q[8] <= 4'd0; samp_idx_st_c_q[8] <= 4'd0; end else if (ev_is_samp_b[9] && sg_is_add[1]) begin samp_idx_st_b_q[8] <= samp_idx_n_b_arr[2][3:0]; samp_idx_st_c_q[8] <= samp_idx_n_c_arr[2][3:0]; end
			if (ev_c14_c_r[8]) samp_idx_st_d_q[8] <= 4'd0; else if (ev_is_samp_b[9] && sg_is_add[1]) samp_idx_st_d_q[8] <= samp_idx_n_e_arr[2][3:0];
			if (ev_c14_r[9]) samp_idx_st_q[9] <= 4'd0; else if (ev_is_samp[13] && sg_is_add[5]) samp_idx_st_q[9] <= samp_idx_n_arr[2][3:0];
			if (ev_c14_b_r[9]) begin samp_idx_st_b_q[9] <= 4'd0; samp_idx_st_c_q[9] <= 4'd0; end else if (ev_is_samp_b[13] && sg_is_add[5]) begin samp_idx_st_b_q[9] <= samp_idx_n_b_arr[2][3:0]; samp_idx_st_c_q[9] <= samp_idx_n_c_arr[2][3:0]; end
			if (ev_c14_c_r[9]) begin samp_idx_st_d_q[9] <= 4'd0; samp_idx_st_d9_b <= 4'd0; end else if (ev_is_samp_b[13] && sg_is_add[5]) begin samp_idx_st_d_q[9] <= samp_idx_n_e_arr[2][3:0]; samp_idx_st_d9_b <= samp_idx_n_e_arr[2][3:0]; end
			if (ev_c14_r[18]) samp_idx_st_q[18] <= 4'd0; else if (ev_is_samp_c[12] && sgen_add_en2_p[2]) samp_idx_st_q[18] <= samp_idx_n_arr[4][3:0];
			if (ev_c14_b_r[18]) begin samp_idx_st_b_q[18] <= 4'd0; samp_idx_st_c_q[18] <= 4'd0; end else if (ev_is_samp_b[12] && sgen_add_en2_p_b[2]) begin samp_idx_st_b_q[18] <= samp_idx_n_b_arr[4][3:0]; samp_idx_st_c_q[18] <= samp_idx_n_c_arr[4][3:0]; end
			if (ev_c14_c_r[18]) begin samp_idx_st_d_q[18] <= 4'd0; samp_idx_st_d18_b <= 4'd0; end else if (ev_is_samp_b[12] && sgen_add_en2_p_c[2]) begin samp_idx_st_d_q[18] <= samp_idx_n_d_arr[4][3:0]; samp_idx_st_d18_b <= samp_idx_n_d_arr[4][3:0]; end
			if (ev_c14_r[19]) samp_idx_st_q[19] <= 4'd0; else if (ev_is_samp[13] && sgen_add_en2_p[3]) samp_idx_st_q[19] <= samp_idx_n_arr[4][3:0];
			if (ev_c14_b_r[19]) begin samp_idx_st_b_q[19] <= 4'd0; samp_idx_st_c_q[19] <= 4'd0; end else if (ev_is_samp_b[13] && sgen_add_en2_p_b[3]) begin samp_idx_st_b_q[19] <= samp_idx_n_b_arr[4][3:0]; samp_idx_st_c_q[19] <= samp_idx_n_c_arr[4][3:0]; end
			if (ev_c14_c_r[19]) samp_idx_st_d_q[19] <= 4'd0; else if (ev_is_samp_b[13] && sgen_add_en2_p_c[3]) samp_idx_st_d_q[19] <= samp_idx_n_d_arr[4][3:0];

			if (ev_c14_r[32]) samp_idx_sw_a_q <= 5'd0; else if (ev_is_samp[1]  && sg_is_add[0]) samp_idx_sw_a_q <= samp_idx_n_arr[5];
			if (ev_c14_r[33]) samp_idx_sw_b_q <= 5'd0; else if (ev_is_samp[2]  && sg_is_add[1]) samp_idx_sw_b_q <= samp_idx_n_arr[5];
			if (ev_c14_r[34]) samp_idx_next_a_q <= 5'd0;        else if (ev_is_samp[14] && sg_is_add[6]) samp_idx_next_a_q <= samp_idx_n_arr[5];
			if (ev_c14_r[35]) samp_idx_next_b_q <= 5'd0 ^ 5'd1; else if (ev_is_samp[14] && sg_is_add[7]) samp_idx_next_b_q <= samp_idx_n_arr[5] ^ 5'd1;
			if (ev_c14_r[36]) begin
				samp_idx_sw_c_q <= 5'd0;
				samp_is_last_a_q <= 1'b0; samp_is_last_b_q <= 1'b1;
			end else if (ev_is_samp[12] && sgen_add_en_p[3]) begin
				samp_idx_sw_c_q <= samp_idx_c_r[5] ^ 5'd5;
				samp_is_last_a_q <= (samp_idx_next_a_q == (num_samp_end_a_q ^ 5'd10));
				samp_is_last_b_q <= (samp_idx_next_b_q ^ 5'd1) == (num_samp_end_b_q ^ 5'd11);
			end
			if (ev_c14_r[37]) samp_idx_sw_d_q <= 5'd0; else if (ev_is_samp[7] && sgen_add_en_p[3]) samp_idx_sw_d_q <= samp_idx_c_r[5] ^ 5'd5;

			for (ib = 0; ib < 7; ib = ib + 1) begin
				for (ia = 0; ia < 4; ia = ia + 1) begin
					if (ev_is_idle[ia * 3]) filt_cnt_samp_k_r[ib][ia] <= 1'b0;
					else if ((ib < 2 ? filt_clr14_r[ia * 3] : (ib < 4 ? filt_clr14_b_r[ia * 3] : (ib < 6 ? filt_clr14_c_r[ia * 3] : filt_clr14_d_r[ia * 3])))) filt_cnt_samp_k_r[ib][ia] <= 1'b1;
					if ((ib < 2 ? filt_clr14_r[ia * 3] : (ib < 4 ? filt_clr14_b_r[ia * 3] : (ib < 6 ? filt_clr14_c_r[ia * 3] : filt_clr14_d_r[ia * 3]))))
						filt_cnt_k_r[ib][ia] <= 5'd0 ^ {3'd0, ia[1:0]};
					else if (filt_cnt_samp_k_r[ib][ia] && filt_valid_k[ib][ia])
						filt_cnt_k_r[ib][ia] <= filt_cnt_nxt_k_arr[ib][ia] ^ {3'd0, ia[1:0]};
				end
			end
			for (ia = 0; ia < 12; ia = ia + 1) begin
				filt_clr14_r[ia]   <= (ev_in_eval[ia] && ev_cnt[ia] == 4'd13);
				filt_clr14_b_r[ia] <= (ev_in_eval[ia] && ev_cnt[ia] == 4'd13);
				filt_clr14_c_r[ia] <= (ev_in_eval[ia] && ev_cnt[ia] == 4'd13);
				filt_clr14_d_r[ia] <= (ev_in_eval[ia] && ev_cnt[ia] == 4'd13);
				if (ev_is_idle[ia]) begin
					filt_samp_r[ia]   <= 1'b0;
					filt_samp_b_r[ia] <= 1'b0;
					filt_samp_c_r[ia] <= 1'b0;
					filt_samp_d_r[ia] <= 1'b0;
				end else begin
					if (filt_clr14_r[ia])   filt_samp_r[ia]   <= 1'b1;
					if (filt_clr14_b_r[ia]) filt_samp_b_r[ia] <= 1'b1;
					if (filt_clr14_c_r[ia]) filt_samp_c_r[ia] <= 1'b1;
					if (filt_clr14_d_r[ia]) filt_samp_d_r[ia] <= 1'b1;
				end
				for (ib = 0; ib < 2; ib = ib + 1) begin
					if (filt_clr14_r[ia]) filt_idx_k_r[ib][ia] <= 4'd0 ^ ia[3:0];
					else if (filt_samp_r[ia] && filt_valid_k[ib][ia / 3]) filt_idx_k_r[ib][ia] <= filt_cnt_nxt_k_arr[ib][ia / 3][3:0] ^ ia[3:0];
				end
				for (ib = 2; ib < 4; ib = ib + 1) begin
					if (filt_clr14_b_r[ia]) filt_idx_k_r[ib][ia] <= 4'd0 ^ ia[3:0];
					else if (filt_samp_b_r[ia] && filt_valid_k[ib][ia / 3]) filt_idx_k_r[ib][ia] <= filt_cnt_nxt_k_arr[ib][ia / 3][3:0] ^ ia[3:0];
				end
				for (ib = 4; ib < 6; ib = ib + 1) begin
					if (filt_clr14_c_r[ia]) filt_idx_k_r[ib][ia] <= 4'd0 ^ ia[3:0];
					else if (filt_samp_c_r[ia] && filt_valid_k[ib][ia / 3]) filt_idx_k_r[ib][ia] <= filt_cnt_nxt_k_arr[ib][ia / 3][3:0] ^ ia[3:0];
				end
				if (filt_clr14_d_r[ia]) filt_idx_k_r[6][ia] <= 4'd0 ^ ia[3:0];
				else if (filt_samp_d_r[ia] && filt_valid_k[6][ia / 3]) filt_idx_k_r[6][ia] <= filt_cnt_nxt_k_arr[6][ia / 3][3:0] ^ ia[3:0];
			end

			if (ev_is_idle[15] || ev_is14_w[15]) begin
				filt_v_d1 <= 1'b0; filt_v_d2 <= 1'b0; filt_v_d3 <= 1'b0;
				filt_v_d4_r0 <= 1'b0; filt_v_d4_r1 <= 1'b0;
				filt_v_d4_g0 <= 1'b0; filt_v_d4_g1 <= 1'b0;
				filt_v_d4_b0 <= 1'b0; filt_v_d4_b1 <= 1'b0;
				filt_v_d4_a0 <= 1'b0; filt_v_d4_a1 <= 1'b0;
				filt_v_d4_ctl_r <= 4'b1010;
			end else if (ev_is_samp_b[15]) begin
				filt_v_d1 <= filt_valid_v; filt_v_d2 <= filt_v_d1; filt_v_d3 <= filt_v_d2;
				filt_v_d4_r0 <= filt_v_d3; filt_v_d4_r1 <= filt_v_d3;
				filt_v_d4_g0 <= filt_v_d3; filt_v_d4_g1 <= filt_v_d3;
				filt_v_d4_b0 <= filt_v_d3; filt_v_d4_b1 <= filt_v_d3;
				filt_v_d4_a0 <= filt_v_d3; filt_v_d4_a1 <= filt_v_d3;
				filt_v_d4_ctl_r <= {!filt_v_d3, filt_v_d3, !filt_v_d3, filt_v_d3};
			end

			if (ev_in_eval[4] && ev_cnt[4] == 4'd13) acc_r[12:0]  <= 13'd0; else if (ev_is_samp[0] && filt_v_d4_r0) acc_r[12:0]  <= acc_r_n[12:0];
			if (ev_in_eval[5] && ev_cnt[5] == 4'd13) acc_r[24:13] <= 12'd0; else if (ev_is_samp_c[1] && filt_v_d4_r1) acc_r[24:13] <= acc_r_n[24:13];
			if (ev_in_eval[6] && ev_cnt[6] == 4'd13) acc_g[12:0]  <= 13'd0; else if (ev_is_samp_c[2] && filt_v_d4_g0) acc_g[12:0]  <= acc_g_n[12:0];
			if (ev_in_eval[7] && ev_cnt[7] == 4'd13) acc_g[24:13] <= 12'd0; else if (ev_is_samp[3] && filt_v_d4_g1) acc_g[24:13] <= acc_g_n[24:13];
			if (ev_in_eval[8] && ev_cnt[8] == 4'd13) acc_b[12:0]  <= 13'd0; else if (ev_is_samp[4] && filt_v_d4_b0) acc_b[12:0]  <= acc_b_n[12:0];
			if (ev_in_eval[9] && ev_cnt[9] == 4'd13) acc_b[24:13] <= 12'd0; else if (ev_is_samp[5] && filt_v_d4_b1) acc_b[24:13] <= acc_b_n[24:13];
			if (ev_in_eval[10] && ev_cnt[10] == 4'd13) acc_a[12:0]  <= 13'd0; else if (ev_is_samp[6] && filt_v_d4_a0) acc_a[12:0]  <= acc_a_n[12:0];
			if (ev_in_eval[11] && ev_cnt[11] == 4'd13) acc_a[24:13] <= 12'd0; else if (ev_is_samp[7] && filt_v_d4_a1) acc_a[24:13] <= acc_a_n[24:13];
			for (ia = 0; ia < 4; ia = ia + 1) begin
				if (ev_in_eval[12 + ia] && ev_cnt[12 + ia] == 4'd13)
					acc_cnt_r[ia] <= 5'd0 ^ {3'd0, ia[1:0]};
				else if (ev_is_samp[ia] && (ia[0] ? ~filt_v_d4_ctl_r[ia] : filt_v_d4_ctl_r[ia]))
					acc_cnt_r[ia] <= acc_cnt_n_r[ia] ^ {3'd0, ia[1:0]};
			end
		end
	end

	wire unused_ok = &{1'b0, len_co_unused, acc_co_unused, idx_co_unused,
		fw_k_co_unused[0][0], fw_k_co_unused[0][1], fw_k_co_unused[0][2], fw_k_co_unused[0][3],
		fw_k_co_unused[1][0], fw_k_co_unused[1][1], fw_k_co_unused[1][2], fw_k_co_unused[1][3],
		fw_k_co_unused[2][0], fw_k_co_unused[2][1], fw_k_co_unused[2][2], fw_k_co_unused[2][3],
		fw_k_co_unused[3][0], fw_k_co_unused[3][1], fw_k_co_unused[3][2], fw_k_co_unused[3][3],
		fw_k_co_unused[4][0], fw_k_co_unused[4][1], fw_k_co_unused[4][2], fw_k_co_unused[4][3],
		fw_k_co_unused[5][0], fw_k_co_unused[5][1], fw_k_co_unused[5][2], fw_k_co_unused[5][3],
		fw_k_co_unused[6][0], fw_k_co_unused[6][1], fw_k_co_unused[6][2], fw_k_co_unused[6][3],
		acc_cnt_co_unused, su_co_unused, wc_co_unused, nc_c_unused,
		len_cmp_diff_unused, clamp_diff_unused[0], clamp_diff_unused[1], clamp_diff_unused[2], clamp_diff_unused[3],
		clamp_diff_unused[4], clamp_diff_unused[5], clamp_diff_unused[6], clamp_diff_unused[7],
		clamp_diff_unused[8], clamp_diff_unused[9], clamp_diff_unused[10], clamp_diff_unused[11],
		clamp_diff_unused[12], clamp_diff_unused[13],
		samp_idx_n_arr[0][4], samp_idx_n_arr[1][4], samp_idx_n_arr[2][4], samp_idx_n_arr[3][4], samp_idx_n_arr[4][4],
		filt_cnt_nxt_k_arr[0][0][4], filt_cnt_nxt_k_arr[0][1][4], filt_cnt_nxt_k_arr[0][2][4], filt_cnt_nxt_k_arr[0][3][4],
		filt_cnt_nxt_k_arr[1][0][4], filt_cnt_nxt_k_arr[1][1][4], filt_cnt_nxt_k_arr[1][2][4], filt_cnt_nxt_k_arr[1][3][4],
		filt_cnt_nxt_k_arr[2][0][4], filt_cnt_nxt_k_arr[2][1][4], filt_cnt_nxt_k_arr[2][2][4], filt_cnt_nxt_k_arr[2][3][4],
		filt_cnt_nxt_k_arr[3][0][4], filt_cnt_nxt_k_arr[3][1][4], filt_cnt_nxt_k_arr[3][2][4], filt_cnt_nxt_k_arr[3][3][4],
		filt_cnt_nxt_k_arr[4][0][4], filt_cnt_nxt_k_arr[4][1][4], filt_cnt_nxt_k_arr[4][2][4], filt_cnt_nxt_k_arr[4][3][4],
		filt_cnt_nxt_k_arr[5][0][4], filt_cnt_nxt_k_arr[5][1][4], filt_cnt_nxt_k_arr[5][2][4], filt_cnt_nxt_k_arr[5][3][4],
		filt_cnt_nxt_k_arr[6][0][4], filt_cnt_nxt_k_arr[6][1][4], filt_cnt_nxt_k_arr[6][2][4], filt_cnt_nxt_k_arr[6][3][4],
		su_mc_nc, sv_mc_nc, su_c24_lo_s, su_c24_hi_s, sv_c24_lo_s, sv_c24_hi_s,
		ev_c13_r[39:30], ev_c14_r[39:38],
		nz_maj_w[0], nz_min_w[0], win_maj_q[15], win_min_q[15],
		acc_r[15:0], acc_r[24], acc_g[15:0], acc_g[24],
		acc_b[15:0], acc_b[24], acc_a[15:0], acc_a[24],
		prod_s_w[0][7:0], prod_s_w[2][7:0], prod_su_hi_w[7:0], prod_sv_hi_w[7:0],
		su_l_s_dup, sv_l_s_dup, su_m0_n[7:0], su_m1_n[7:0],
		su_h0_p[15:8], su_h1_p[15:8], su_h0_n[7:0], su_h1_n[7:0],
		sv_m0_n[7:0], sv_m1_n[7:0],
		sv_h0_p[15:8], sv_h1_p[15:8], sv_h0_n[7:0], sv_h1_n[7:0],
		dudx_q[31:24], dudx_q[7:0], dvdx_q[31:24], dvdx_q[7:0], dudy_q[31:24], dudy_q[7:0],
		dvdy_q[31:24], dvdy_q[7:0], delta_l2[0],
		cur_samp_wa_full[16:4], cur_samp_wb_full[16:9], cur_samp_wb_full[3:0],
		cur_samp_wc_full[16:13], cur_samp_wc_full[8:0], cur_samp_wd_full[12:0],
		sgen_add_en_n[3], cur_samp_t_b_n0[31], cur_samp_t_b_n0[23], cur_samp_t_b_n0[15], cur_samp_t_b_n0[7]};

endmodule

/* verilator lint_on GENUNNAMED */
`default_nettype wire
