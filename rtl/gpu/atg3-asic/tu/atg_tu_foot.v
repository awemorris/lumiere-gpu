/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_foot: one lane's footprint (stage B of atg_tu_addr,
 * the reference model tumodel lane_addr is the reference, bit for bit).
 *
 * Latency:
 * - LAT = 0: combinational
 * - LAT = 1: 1 cycle pipeline register
 * - LAT = 3: 3 cycle pipeline registers (Stage 0A, Stage 0B, Stage 1A)
 * - LAT = 4: 4 cycle pipeline registers:
 *            Stage 0A: texel coordinates & offsets (i0, j0, i1, j1, ki, zd, xd, yd)
 *            Stage 0B: wrap, cube face mapping & footprint slots
 *            Stage 1A: multipliers (u_kp, u_fs, u_m)
 *            Stage 1B: tile offsets (u_s1, u_sh, to) and base adders (u_a1)
 *            Stage 2:  final address adders (u_a2, u_a)
 *
 * ONE_TAP: one texel a lane (no bilinear, no gather; texels of at most 4
 * bytes): only slot 0 is computed, and slots 1-3 are copies of it (the
 * cache looks up slot 0 alone then; a copy keeps any other lookup on the
 * texel's own line).  The latency is LAT as with four slots.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_foot #(
	parameter LAT = 2,
	parameter ENABLE_BILINEAR = 1,
	parameter ENABLE_3D_CUBE = 1,
	parameter ENABLE_BC = 1,
	parameter ENABLE_ETC2 = 1,
	parameter ENABLE_MSAA = 1,
	parameter ONE_TAP = 0,
	parameter ENABLE_TEXEL_BUFFER = 0,
	parameter ENABLE_ASTC = 0,
	parameter ENABLE_SAMPLER_YCBCR = 0
) (
	input wire clk,
	input wire rst_n,
	input wire en,
	input wire [1:0] op,	/* 0 texl, 1 texb, 2 texf, 3 texsz */
	input wire gather,
	input wire cube,
	input wire is3d,
	input wire tiled,
	input wire lin,
	input wire ms,
	input wire ms2,
	input wire [1:0] smp,	/* multisample: the sample (texf) */
	input wire [2:0] psl,	/* log2 of the texel's bytes */
	input wire [1:0] ra,	/* log2 of a row's texel multiple (TEX_ROW) */
	input wire row64,	/* ROW_ALIGN_64B */
	input wire tbuf,	/* TEXEL_BUFFER */
	input wire is1d,	/* 1D: the second coordinate and offset are ignored */
	input wire texf_ext_oob,/* external texf OOB (lod/layer/tbuf count) */
	input wire [3:0] bw,	/* block width (4 for BC/ETC2, 4..12 ASTC, 2 for YCbCr422) */
	input wire [3:0] bh,	/* block height */
	input wire blk,		/* compressed blocks */
	input wire row,		/* 8-byte texels, 16-byte blocks: pass's row */
	input wire col,		/* 16-byte blocks: pass's column */
	input wire [1:0] gwi,	/* gather: the word of the texel */
	input wire p0,		/* 3D linear: pass's second slice */
	input wire [31:0] x,	/* coordinates for texf (signed 32-bit integer) */
	input wire [31:0] y,
	input wire [31:0] z,
	input wire [11:0] off,	/* texel offsets (signed 4-bit integer): {dw, dv, du} */
	input wire signed [30:0] cu,	/* normalized (8 fraction bits, floor) or unnorm */
	input wire signed [30:0] cv,
	input wire signed [30:0] cw,
	input wire [15:0] wl,	/* the level's size (at least 1) */
	input wire [15:0] hl,
	input wire [15:0] dl,
	input wire [2:0] mu,	/* address modes (ghci_regs.vh) */
	input wire [2:0] mv,
	input wire [2:0] mw,
	input wire [2:0] face,	/* cube: the lane's face (0-5) */
	input wire [31:0] stride,	/* layer stride (cube: face stride) */
	input wire [31:0] lbase,	/* the level's base address in bytes */
	input wire [31:0] plane,	/* a 3D level's plane in bytes */
	output wire [127:0] addr,	/* four slots of 32 bits */
	output wire [3:0] bord,	/* border texels */
	output wire [15:0] fuv,	/* {fv, fu} */
	output wire [7:0] fw,
	output wire [3:0] tbuf_off_hi,
	output wire tbuf_cy
);

	wire rst_inv = !rst_n;
	localparam NT = (ONE_TAP != 0) ? 1 : 4;	/* the slots computed */

	wire off_u_s_lo = off[3];
	wire off_u_s_hi = off[3];
	wire off_v_s_lo = off[7];
	wire off_v_s_hi = off[7];
	wire off_w_s_lo = off[11];
	wire off_w_s_hi = off[11];
	wire signed [23:0] du_w = {{12{off_u_s_hi}}, {8{off_u_s_lo}}, off[3:0]};
	wire signed [23:0] dv_w = {{12{off_v_s_hi}}, {8{off_v_s_lo}}, off[7:4]};
	wire signed [23:0] dw_w = {{12{off_w_s_hi}}, {8{off_w_s_lo}}, off[11:8]};
	wire texf = op == 2'd2;
	/* The slice. */
	wire dlin = (ENABLE_3D_CUBE) ? (is3d && lin && !gather) : 1'b0;
	wire [13:0] carry_unused;	/* the adders' carries */
	wire signed [23:0] ki;
	wire signed [32:0] zd, xd, yd;

	wire [4:0] dw_m1_5, du_m1_5, dv_m1_5;
	generate
	if (ENABLE_3D_CUBE) begin : g_dw_m1
		am_sub #(.W(5)) u_dw_m1 (.a({off[11], off[11:8]}), .b(5'd1), .bi(1'b0), .d(dw_m1_5), .bo(carry_unused[0]));
	end else begin : g_no_dw_m1
		assign dw_m1_5 = 5'd0;
		assign carry_unused[0] = 1'b0;
	end
	endgenerate
	am_sub #(.W(5)) u_du_m1 (.a({off[3],  off[3:0]}),  .b(5'd1), .bi(1'b0), .d(du_m1_5), .bo(carry_unused[3]));
	am_sub #(.W(5)) u_dv_m1 (.a({off[7],  off[7:4]}),  .b(5'd1), .bi(1'b0), .d(dv_m1_5), .bo(carry_unused[4]));
	wire du_m1_s_lo = du_m1_5[4];
	wire du_m1_s_hi = du_m1_5[4];
	wire dv_m1_s_lo = dv_m1_5[4];
	wire dv_m1_s_hi = dv_m1_5[4];
	wire dw_m1_s_lo = dw_m1_5[4];
	wire dw_m1_s_hi = dw_m1_5[4];
	wire signed [23:0] du_m1_w = {{12{du_m1_s_hi}}, {7{du_m1_s_lo}}, du_m1_5};
	wire signed [23:0] dv_m1_w = {{12{dv_m1_s_hi}}, {7{dv_m1_s_lo}}, dv_m1_5};
	wire signed [23:0] dw_m1_w = {{12{dw_m1_s_hi}}, {7{dw_m1_s_lo}}, dw_m1_5};

	/* Pre-register steady texel offsets when LAT >= 2 so Stage 0A adders see <= 1 Pre-LUT */
	(* keep = "true", equivalent_register_removal = "no" *) reg signed [23:0] r_du, r_dv, r_dw;
	(* keep = "true", equivalent_register_removal = "no" *) reg signed [23:0] r_du_m1, r_dv_m1, r_dw_m1;
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			r_du    <= 24'sd0;
			r_dv    <= 24'sd0;
			r_dw    <= 24'sd0;
			r_du_m1 <= 24'sd0;
			r_dv_m1 <= 24'sd0;
			r_dw_m1 <= 24'sd0;
		end else if (en) begin
			r_du    <= du_w;
			r_dv    <= dv_w;
			r_dw    <= dw_w;
			r_du_m1 <= du_m1_w;
			r_dv_m1 <= dv_m1_w;
			r_dw_m1 <= dw_m1_w;
		end
	end

	wire signed [23:0] du    = (LAT >= 2) ? r_du    : du_w;
	wire signed [23:0] dv    = (LAT >= 2) ? r_dv    : dv_w;
	wire signed [23:0] dw    = (LAT >= 2) ? r_dw    : dw_w;
	wire signed [23:0] du_m1 = (LAT >= 2) ? r_du_m1 : du_m1_w;
	wire signed [23:0] dv_m1 = (LAT >= 2) ? r_dv_m1 : dv_m1_w;
	wire signed [23:0] dw_m1 = (LAT >= 2) ? r_dw_m1 : dw_m1_w;

	wire dw_sel_lo = (dlin && !cw[7]);
	wire dw_sel_hi = (dlin && !cw[7]);
	wire signed [23:0] dw_adj = {dw_sel_hi ? dw_m1[23:12] : dw[23:12], dw_sel_lo ? dw_m1[11:0] : dw[11:0]};

	wire signed [23:0] cw_int = {cw[30], cw[30:8]};
	wire [7:0] s0_fw = dlin ? {cw[7] ^ 1'b1, cw[6:0]} : 8'd0;

	/* The footprint coordinates. */
	wire signed [23:0] cu_int = {cu[30], cu[30:8]};
	wire signed [23:0] cv_int = {cv[30], cv[30:8]};

	(* dont_touch = "true" *)
	wire lin_u = lin;
	(* dont_touch = "true" *)
	wire lin_v = lin;
	wire du_sel_lo = (lin_u && !cu[7]);
	wire du_sel_hi = (lin_u && !cu[7]);
	wire dv_sel_lo = (lin_v && !cv[7]);
	wire dv_sel_hi = (lin_v && !cv[7]);
	wire signed [23:0] du_adj = {du_sel_hi ? du_m1[23:12] : du[23:12], du_sel_lo ? du_m1[11:0] : du[11:0]};
	wire signed [23:0] dv_adj = {dv_sel_hi ? dv_m1[23:12] : dv[23:12], dv_sel_lo ? dv_m1[11:0] : dv[11:0]};

	wire [7:0] cu2_lo = {cu[7] ^ lin, cu[6:0]};
	wire [7:0] cv2_lo = {cv[7] ^ lin, cv[6:0]};
	wire [15:0] s0_fuv = {cv2_lo, cu2_lo};

	/* Pre-adder pipeline registers (when LAT >= 5, capturing in LA2D so Stage 0A adders see <= 1 Pre-LUT) */
	reg signed [23:0] r_pre_cw_int, r_pre_cu_int_i0, r_pre_cu_int_i1, r_pre_cv_int_j0, r_pre_cv_int_j1;
	reg signed [23:0] r_pre_dw, r_pre_dw_m1, r_pre_du, r_pre_du_m1, r_pre_dv, r_pre_dv_m1;
	reg               r_pre_ki_ci;
	(* keep = "true", dont_touch = "true" *)
	reg [3:0] r_pre_du_m1_sel, r_pre_dv_m1_sel, r_pre_dw_m1_sel;
	reg               r_pre_i1_ci, r_pre_j1_ci;
	(* shreg_extract = "no" *) reg [15:0] r_pre_fuv;
	reg [7:0]         r_pre_fw;
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			r_pre_cw_int    <= 24'sd0;
			r_pre_cu_int_i0 <= 24'sd0;
			r_pre_cu_int_i1 <= 24'sd0;
			r_pre_cv_int_j0 <= 24'sd0;
			r_pre_cv_int_j1 <= 24'sd0;
			r_pre_dw        <= 24'sd0;
			r_pre_dw_m1     <= 24'sd0;
			r_pre_du        <= 24'sd0;
			r_pre_du_m1     <= 24'sd0;
			r_pre_dv        <= 24'sd0;
			r_pre_dv_m1     <= 24'sd0;
			r_pre_ki_ci     <= 1'b0;
			r_pre_du_m1_sel <= 4'd0;
			r_pre_dv_m1_sel <= 4'd0;
			r_pre_dw_m1_sel <= 4'd0;
			r_pre_i1_ci     <= 1'b0;
			r_pre_j1_ci     <= 1'b0;
			r_pre_fuv       <= 16'd0;
			r_pre_fw        <= 8'd0;
		end else if (en) begin
			r_pre_cw_int    <= cw_int;
			r_pre_cu_int_i0 <= cu_int;
			r_pre_cu_int_i1 <= cu_int;
			r_pre_cv_int_j0 <= cv_int;
			r_pre_cv_int_j1 <= cv_int;
			r_pre_dw        <= dw;
			r_pre_dw_m1     <= dw_m1;
			r_pre_du        <= du;
			r_pre_du_m1     <= du_m1;
			r_pre_dv        <= dv;
			r_pre_dv_m1     <= dv_m1;
			r_pre_ki_ci     <= dlin && p0;
			r_pre_du_m1_sel <= {4{lin && !cu[7]}};
			r_pre_dv_m1_sel <= {4{lin && !cv[7]}};
			r_pre_dw_m1_sel <= {4{dlin && !cw[7]}};
			r_pre_i1_ci     <= lin && cu[7];
			r_pre_j1_ci     <= lin && cv[7];
			r_pre_fuv       <= {cv[7] ^ lin, cv[6:0], cu[7] ^ lin, cu[6:0]};
			r_pre_fw        <= s0_fw;
		end
	end

	wire signed [23:0] pre_du_adj_w = {
		r_pre_du_m1_sel[3] ? r_pre_du_m1[23:18] : r_pre_du[23:18],
		r_pre_du_m1_sel[2] ? r_pre_du_m1[17:12] : r_pre_du[17:12],
		r_pre_du_m1_sel[1] ? r_pre_du_m1[11:6]  : r_pre_du[11:6],
		r_pre_du_m1_sel[0] ? r_pre_du_m1[5:0]   : r_pre_du[5:0]
	};
	wire signed [23:0] pre_dv_adj_w = {
		r_pre_dv_m1_sel[3] ? r_pre_dv_m1[23:18] : r_pre_dv[23:18],
		r_pre_dv_m1_sel[2] ? r_pre_dv_m1[17:12] : r_pre_dv[17:12],
		r_pre_dv_m1_sel[1] ? r_pre_dv_m1[11:6]  : r_pre_dv[11:6],
		r_pre_dv_m1_sel[0] ? r_pre_dv_m1[5:0]   : r_pre_dv[5:0]
	};
	wire signed [23:0] pre_dw_adj_w = {
		r_pre_dw_m1_sel[3] ? r_pre_dw_m1[23:18] : r_pre_dw[23:18],
		r_pre_dw_m1_sel[2] ? r_pre_dw_m1[17:12] : r_pre_dw[17:12],
		r_pre_dw_m1_sel[1] ? r_pre_dw_m1[11:6]  : r_pre_dw[11:6],
		r_pre_dw_m1_sel[0] ? r_pre_dw_m1[5:0]   : r_pre_dw[5:0]
	};

	wire signed [23:0] a_cw_int    = (LAT >= 5) ? r_pre_cw_int    : cw_int;
	wire signed [23:0] a_cu_int_i0 = (LAT >= 5) ? r_pre_cu_int_i0 : cu_int;
	wire signed [23:0] a_cu_int_i1 = (LAT >= 5) ? r_pre_cu_int_i1 : cu_int;
	wire signed [23:0] a_cv_int_j0 = (LAT >= 5) ? r_pre_cv_int_j0 : cv_int;
	wire signed [23:0] a_cv_int_j1 = (LAT >= 5) ? r_pre_cv_int_j1 : cv_int;
	wire signed [23:0] a_dw_adj    = (LAT >= 5) ? pre_dw_adj_w    : dw_adj;
	wire signed [23:0] a_du_adj    = (LAT >= 5) ? pre_du_adj_w    : du_adj;
	wire signed [23:0] a_dv_adj    = (LAT >= 5) ? pre_dv_adj_w    : dv_adj;
	wire               a_ki_ci     = (LAT >= 5) ? r_pre_ki_ci     : (dlin && p0);
	wire               a_i1_ci     = (LAT >= 5) ? r_pre_i1_ci     : (lin && cu[7]);
	wire               a_j1_ci     = (LAT >= 5) ? r_pre_j1_ci     : (lin && cv[7]);
	wire [15:0]        a_fuv       = (LAT >= 5) ? r_pre_fuv       : s0_fuv;
	wire [7:0]         a_fw        = (LAT >= 5) ? r_pre_fw        : s0_fw;
	/* The second column and row add the offsets of the same stage as the
	 * first's (u_i0, u_j0 take r_pre_du/dv's through pre_du/dv_adj_w). */
	wire signed [23:0] a_du        = (LAT >= 5) ? r_pre_du        : du;
	wire signed [23:0] a_dv        = (LAT >= 5) ? r_pre_dv        : dv;

	generate
	if (ENABLE_3D_CUBE) begin : g_ki_zd
		am_add #(.W(24)) u_ki (.a(a_cw_int), .b(a_dw_adj), .ci(a_ki_ci), .s(ki),
			.co(carry_unused[1]));
		wire dw_s_ext = dw[23];
		am_add #(.W(33)) u_zd (.a({z[31], z}), .b({{9{dw_s_ext}}, dw}), .ci(1'b0), .s(zd),
			.co(carry_unused[2]));
	end else begin : g_no_ki_zd
		assign ki = 24'sd0;
		assign zd = 33'sd0;
		assign carry_unused[1] = 1'b0;
		assign carry_unused[2] = 1'b0;
	end
	endgenerate

	wire signed [23:0] i0, j0, i1, j1;
	am_add #(.W(24)) u_i0 (.a(a_cu_int_i0), .b(a_du_adj), .ci(1'b0), .s(i0),
		.co(carry_unused[5]));
	am_add #(.W(24)) u_j0 (.a(a_cv_int_j0), .b(a_dv_adj), .ci(1'b0), .s(j0),
		.co(carry_unused[6]));
	generate
	if (ONE_TAP != 0) begin : g_one_ij
		/* The second column and row are not used. */
		assign i1 = i0;
		assign j1 = j0;
		assign carry_unused[7] = 1'b0;
		assign carry_unused[8] = 1'b0;
		wire unused_ij1 = &{1'b0, a_cu_int_i1, a_cv_int_j1, a_i1_ci, a_j1_ci, a_du, a_dv};
	end else begin : g_ij1
		am_add #(.W(24)) u_i1 (.a(a_cu_int_i1), .b(a_du), .ci(a_i1_ci), .s(i1),
			.co(carry_unused[7]));
		am_add #(.W(24)) u_j1 (.a(a_cv_int_j1), .b(a_dv), .ci(a_j1_ci), .s(j1),
			.co(carry_unused[8]));
	end
	endgenerate

	wire du_s_ext = du[23];
	wire dv_s_ext = dv[23];
	am_add #(.W(33)) u_xd (.a({x[31], x}), .b({{9{du_s_ext}}, du}), .ci(1'b0), .s(xd),
		.co(carry_unused[9]));
	am_add #(.W(33)) u_yd (.a({y[31], y}), .b({{9{dv_s_ext}}, dv}), .ci(1'b0), .s(yd),
		.co(carry_unused[10]));

	/* A 1D image is one texel high and has no v: the row index stays 0
	 * with no border (clamp to edge) and the v weight is 0. */
	wire [2:0]  mv_eff   = is1d ? 3'd2 : mv;
	wire [15:0] fuv_keep = {{8{!is1d}}, 8'hFF};

	/* ========================================================================= */
	/* Stage 0A -> Stage 0B Pipeline Registers (when LAT >= 2)                   */
	/* ========================================================================= */
	(* max_fanout = 16 *) reg signed [23:0] rA_i0_wi, rA_i0_c00, rA_i0_c01, rA_i0_ci;
	(* max_fanout = 16 *) reg signed [23:0] rA_i1_wi, rA_i1_c10, rA_i1_c11;
	(* max_fanout = 16 *) reg signed [23:0] rA_j0_wj, rA_j0_c00, rA_j0_c10, rA_j0_cj;
	(* max_fanout = 16 *) reg signed [23:0] rA_j1_wj, rA_j1_c01, rA_j1_c11;
	reg signed [23:0] rA_ki;
	reg signed [32:0] rA_zd, rA_xd, rA_yd;
	(* shreg_extract = "no", extract_reset = "no" *) reg [15:0] rA_fuv;
	reg [7:0]  rA_fw;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] rA_wl_wi0, rA_wl_wi1, rA_wl_fi, rA_wl_c00, rA_wl_c10, rA_wl_c01, rA_wl_c11, rA_wl_ci, rA_wl_cj;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] rA_wl_misc;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] rA_hl_wj0, rA_hl_wj1, rA_hl_fj;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] rA_dl_kw, rA_dl_kf;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0]  rA_mu_0, rA_mu_1, rA_mv_0, rA_mv_1, rA_mw;
	reg [2:0]  rA_face_0, rA_face_1, rA_face_2, rA_face_3, rA_face;
	reg [31:0] rA_stride, rA_lbase, rA_plane;
	reg [1:0]  rA_op;
	reg        rA_gather, rA_cube, rA_is3d, rA_tiled, rA_lin, rA_ms, rA_ms2;
	reg [1:0]  rA_smp;
	reg [2:0]  rA_psl;
	(* keep = "true", dont_touch = "true" *) reg [2:0] rA_psl_tb0, rA_psl_tb1, rA_psl_tb2;
	reg [1:0]  rA_ra;
	reg        rA_row64, rA_tbuf, rA_is1d, rA_texf_ext_oob;
	reg [3:0]  rA_bw, rA_bh;
	reg        rA_blk, rA_row, rA_col;
	reg [1:0]  rA_gwi;

	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			rA_i0_wi <= 24'sd0; rA_i0_c00 <= 24'sd0; rA_i0_c01 <= 24'sd0; rA_i0_ci <= 24'sd0;
			rA_i1_wi <= 24'sd0; rA_i1_c10 <= 24'sd0; rA_i1_c11 <= 24'sd0;
			rA_j0_wj <= 24'sd0; rA_j0_c00 <= 24'sd0; rA_j0_c10 <= 24'sd0; rA_j0_cj <= 24'sd0;
			rA_j1_wj <= 24'sd0; rA_j1_c01 <= 24'sd0; rA_j1_c11 <= 24'sd0;
			rA_ki <= 24'sd0;
			rA_zd <= 33'sd0; rA_xd <= 33'sd0; rA_yd <= 33'sd0;
			rA_fuv <= 16'd0; rA_fw <= 8'd0;
			rA_wl_wi0 <= 16'd0; rA_wl_wi1 <= 16'd0; rA_wl_fi <= 16'd0;
			rA_wl_c00 <= 16'd0; rA_wl_c10 <= 16'd0; rA_wl_c01 <= 16'd0; rA_wl_c11 <= 16'd0;
			rA_wl_ci <= 16'd0; rA_wl_cj <= 16'd0; rA_wl_misc <= 16'd0;
			rA_hl_wj0 <= 16'd0; rA_hl_wj1 <= 16'd0; rA_hl_fj <= 16'd0;
			rA_dl_kw <= 16'd0; rA_dl_kf <= 16'd0;
			rA_mu_0 <= 3'd0; rA_mu_1 <= 3'd0; rA_mv_0 <= 3'd0; rA_mv_1 <= 3'd0; rA_mw <= 3'd0;
			rA_face_0 <= 3'd0; rA_face_1 <= 3'd0; rA_face_2 <= 3'd0; rA_face_3 <= 3'd0; rA_face <= 3'd0;
			rA_stride <= 32'd0; rA_lbase <= 32'd0; rA_plane <= 32'd0;
			rA_op <= 2'd0; rA_gather <= 1'b0; rA_cube <= 1'b0; rA_is3d <= 1'b0;
			rA_tiled <= 1'b0; rA_lin <= 1'b0; rA_ms <= 1'b0; rA_ms2 <= 1'b0;
			rA_smp <= 2'd0; rA_psl <= 3'd0; rA_psl_tb0 <= 3'd0; rA_psl_tb1 <= 3'd0; rA_psl_tb2 <= 3'd0;
			rA_ra <= 2'd0;
			rA_row64 <= 1'b0; rA_tbuf <= 1'b0; rA_is1d <= 1'b0; rA_texf_ext_oob <= 1'b0;
			rA_bw <= 4'd1; rA_bh <= 4'd1;
			rA_blk <= 1'b0; rA_row <= 1'b0; rA_col <= 1'b0; rA_gwi <= 2'd0;
		end else if (en) begin
			rA_i0_wi <= i0; rA_i0_c00 <= i0; rA_i0_c01 <= i0; rA_i0_ci <= i0;
			rA_i1_wi <= i1; rA_i1_c10 <= i1; rA_i1_c11 <= i1;
			rA_j0_wj <= j0; rA_j0_c00 <= j0; rA_j0_c10 <= j0; rA_j0_cj <= j0;
			rA_j1_wj <= j1; rA_j1_c01 <= j1; rA_j1_c11 <= j1;
			rA_ki <= ki;
			rA_zd <= zd; rA_xd <= xd; rA_yd <= yd;
			rA_fuv <= a_fuv & fuv_keep; rA_fw <= a_fw;
			rA_wl_wi0 <= wl; rA_wl_wi1 <= wl; rA_wl_fi <= wl;
			rA_wl_c00 <= wl; rA_wl_c10 <= wl; rA_wl_c01 <= wl; rA_wl_c11 <= wl;
			rA_wl_ci <= wl; rA_wl_cj <= wl; rA_wl_misc <= wl;
			rA_hl_wj0 <= hl; rA_hl_wj1 <= hl; rA_hl_fj <= hl;
			rA_dl_kw <= dl; rA_dl_kf <= dl;
			rA_mu_0 <= mu; rA_mu_1 <= mu; rA_mv_0 <= mv_eff; rA_mv_1 <= mv_eff; rA_mw <= mw;
			rA_face_0 <= face; rA_face_1 <= face; rA_face_2 <= face; rA_face_3 <= face; rA_face <= face;
			rA_stride <= stride; rA_lbase <= lbase; rA_plane <= plane;
			rA_op <= op; rA_gather <= gather; rA_cube <= cube; rA_is3d <= is3d;
			rA_tiled <= tiled; rA_lin <= lin; rA_ms <= ms; rA_ms2 <= ms2;
			rA_smp <= smp; rA_psl <= psl; rA_psl_tb0 <= psl; rA_psl_tb1 <= psl; rA_psl_tb2 <= psl;
			rA_ra <= ra;
			rA_row64 <= row64; rA_tbuf <= tbuf; rA_is1d <= is1d; rA_texf_ext_oob <= texf_ext_oob;
			rA_bw <= bw; rA_bh <= bh;
			rA_blk <= blk; rA_row <= row; rA_col <= col; rA_gwi <= gwi;
		end
	end

	wire signed [23:0] inB_i0_wi  = (LAT >= 2) ? rA_i0_wi  : i0;
	wire signed [23:0] inB_i0_c00 = (LAT >= 2) ? rA_i0_c00 : i0;
	wire signed [23:0] inB_i0_c01 = (LAT >= 2) ? rA_i0_c01 : i0;
	wire signed [23:0] inB_i0_ci  = (LAT >= 2) ? rA_i0_ci  : i0;
	wire signed [23:0] inB_i1_wi  = (LAT >= 2) ? rA_i1_wi  : i1;
	wire signed [23:0] inB_i1_c10 = (LAT >= 2) ? rA_i1_c10 : i1;
	wire signed [23:0] inB_i1_c11 = (LAT >= 2) ? rA_i1_c11 : i1;
	wire signed [23:0] inB_j0_wj  = (LAT >= 2) ? rA_j0_wj  : j0;
	wire signed [23:0] inB_j0_c00 = (LAT >= 2) ? rA_j0_c00 : j0;
	wire signed [23:0] inB_j0_c10 = (LAT >= 2) ? rA_j0_c10 : j0;
	wire signed [23:0] inB_j0_cj  = (LAT >= 2) ? rA_j0_cj  : j0;
	wire signed [23:0] inB_j1_wj  = (LAT >= 2) ? rA_j1_wj  : j1;
	wire signed [23:0] inB_j1_c01 = (LAT >= 2) ? rA_j1_c01 : j1;
	wire signed [23:0] inB_j1_c11 = (LAT >= 2) ? rA_j1_c11 : j1;
	wire signed [23:0] inB_ki     = (LAT >= 2) ? rA_ki     : ki;
	wire signed [32:0] inB_zd     = (LAT >= 2) ? rA_zd     : zd;
	wire signed [32:0] inB_xd     = (LAT >= 2) ? rA_xd     : xd;
	wire signed [32:0] inB_yd     = (LAT >= 2) ? rA_yd     : yd;
	wire [15:0] inB_fuv           = (LAT >= 2) ? rA_fuv    : s0_fuv & fuv_keep;
	wire [7:0]  inB_fw            = (LAT >= 2) ? rA_fw     : s0_fw;
	wire [15:0] inB_wl_wi0        = (LAT >= 2) ? rA_wl_wi0 : wl;
	wire [15:0] inB_wl_wi1        = (LAT >= 2) ? rA_wl_wi1 : wl;
	wire [15:0] inB_wl_fi         = (LAT >= 2) ? rA_wl_fi  : wl;
	wire [15:0] inB_wl_c00        = (LAT >= 2) ? rA_wl_c00 : wl;
	wire [15:0] inB_wl_c10        = (LAT >= 2) ? rA_wl_c10 : wl;
	wire [15:0] inB_wl_c01        = (LAT >= 2) ? rA_wl_c01 : wl;
	wire [15:0] inB_wl_c11        = (LAT >= 2) ? rA_wl_c11 : wl;
	wire [15:0] inB_wl_ci         = (LAT >= 2) ? rA_wl_ci  : wl;
	wire [15:0] inB_wl_cj         = (LAT >= 2) ? rA_wl_cj  : wl;
	wire [15:0] inB_wl            = (LAT >= 2) ? rA_wl_misc : wl;
	wire [15:0] inB_hl_wj0        = (LAT >= 2) ? rA_hl_wj0 : hl;
	wire [15:0] inB_hl_wj1        = (LAT >= 2) ? rA_hl_wj1 : hl;
	wire [15:0] inB_hl_fj         = (LAT >= 2) ? rA_hl_fj  : hl;
	wire [15:0] inB_dl_kw         = (LAT >= 2) ? rA_dl_kw  : dl;
	wire [15:0] inB_dl_kf         = (LAT >= 2) ? rA_dl_kf  : dl;
	wire [2:0]  inB_mu_0          = (LAT >= 2) ? rA_mu_0   : mu;
	wire [2:0]  inB_mu_1          = (LAT >= 2) ? rA_mu_1   : mu;
	wire [2:0]  inB_mv_0          = (LAT >= 2) ? rA_mv_0   : mv_eff;
	wire [2:0]  inB_mv_1          = (LAT >= 2) ? rA_mv_1   : mv_eff;
	wire [2:0]  inB_mw            = (LAT >= 2) ? rA_mw     : mw;
	wire [2:0]  inB_face_0        = (LAT >= 2) ? rA_face_0 : face;
	wire [2:0]  inB_face_1        = (LAT >= 2) ? rA_face_1 : face;
	wire [2:0]  inB_face_2        = (LAT >= 2) ? rA_face_2 : face;
	wire [2:0]  inB_face_3        = (LAT >= 2) ? rA_face_3 : face;
	wire [2:0]  inB_face          = (LAT >= 2) ? rA_face   : face;
	wire [31:0] inB_stride        = (LAT >= 2) ? rA_stride : stride;
	wire [31:0] inB_lbase         = (LAT >= 2) ? rA_lbase  : lbase;
	wire [31:0] inB_plane         = (LAT >= 2) ? rA_plane  : plane;
	wire [1:0]  inB_op            = (LAT >= 2) ? rA_op     : op;
	wire        inB_gather        = (LAT >= 2) ? rA_gather : gather;
	wire        inB_cube          = (LAT >= 2) ? rA_cube   : cube;
	wire        inB_is3d          = (LAT >= 2) ? rA_is3d   : is3d;
	wire        inB_tiled         = (LAT >= 2) ? rA_tiled  : tiled;
	wire        inB_lin           = (LAT >= 2) ? rA_lin    : lin;
	wire        inB_ms            = (LAT >= 2) ? rA_ms     : ms;
	wire        inB_ms2           = (LAT >= 2) ? rA_ms2    : ms2;
	wire [1:0]  inB_smp           = (LAT >= 2) ? rA_smp    : smp;
	wire [2:0]  inB_psl           = (LAT >= 2) ? rA_psl    : psl;
	wire [2:0]  inB_psl_tb0       = (LAT >= 2) ? rA_psl_tb0 : psl;
	wire [2:0]  inB_psl_tb1       = (LAT >= 2) ? rA_psl_tb1 : psl;
	wire [2:0]  inB_psl_tb2       = (LAT >= 2) ? rA_psl_tb2 : psl;
	wire [1:0]  inB_ra            = (LAT >= 2) ? rA_ra     : ra;
	wire        inB_row64         = (LAT >= 2) ? rA_row64  : row64;
	wire        inB_tbuf          = (LAT >= 2) ? rA_tbuf   : tbuf;
	wire        inB_is1d          = (LAT >= 2) ? rA_is1d   : is1d;
	wire        inB_texf_ext_oob  = (LAT >= 2) ? rA_texf_ext_oob : texf_ext_oob;
	wire [3:0]  inB_bw            = (LAT >= 2) ? rA_bw     : bw;
	wire [3:0]  inB_bh            = (LAT >= 2) ? rA_bh     : bh;
	wire        inB_blk           = (LAT >= 2) ? rA_blk    : blk;
	wire        inB_row           = (LAT >= 2) ? rA_row    : row;
	wire        inB_col           = (LAT >= 2) ? rA_col    : col;
	wire [1:0]  inB_gwi           = (LAT >= 2) ? rA_gwi    : gwi;

	/* ========================================================================= */
	/* Stage 0B: Wrap, cube face mapping & footprint evaluation                  */
	/* ========================================================================= */
	localparam W_LAT = (LAT >= 5) ? 1 : 0;

	wire [16:0] kw;
	wire [15:0] kf;
	wire        kf_oob;
	generate
	if (ENABLE_3D_CUBE) begin : g_kw_kf
		atg_tu_wrap   #(.LAT(W_LAT)) u_kw (.clk(clk), .rst_n(rst_n), .en(en), .i(inB_ki), .n(inB_dl_kw), .mode(inB_mw), .w(kw));
		atg_tu_iclamp #(.LAT(W_LAT)) u_kf (.clk(clk), .rst_n(rst_n), .en(en), .v(inB_zd), .n(inB_dl_kf), .c(kf), .oob(kf_oob));
	end else begin : g_no_kw_kf
		assign kw = 17'd0;
		assign kf = 16'd0;
		assign kf_oob = 1'b0;
	end
	endgenerate

	wire [16:0] wi0, wi1, wj0, wj1;
	atg_tu_wrap #(.LAT(W_LAT)) u_wi0 (.clk(clk), .rst_n(rst_n), .en(en), .i(inB_i0_wi), .n(inB_wl_wi0), .mode(inB_mu_0), .w(wi0));
	atg_tu_wrap #(.LAT(W_LAT)) u_wj0 (.clk(clk), .rst_n(rst_n), .en(en), .i(inB_j0_wj), .n(inB_hl_wj0), .mode(inB_mv_0), .w(wj0));
	generate
	if (ONE_TAP != 0) begin : g_one_w1
		assign wi1 = wi0;
		assign wj1 = wj0;
		wire unused_w1 = &{1'b0, inB_i1_wi, inB_wl_wi1, inB_mu_1, inB_j1_wj, inB_hl_wj1, inB_mv_1};
	end else begin : g_w1
		atg_tu_wrap #(.LAT(W_LAT)) u_wi1 (.clk(clk), .rst_n(rst_n), .en(en), .i(inB_i1_wi), .n(inB_wl_wi1), .mode(inB_mu_1), .w(wi1));
		atg_tu_wrap #(.LAT(W_LAT)) u_wj1 (.clk(clk), .rst_n(rst_n), .en(en), .i(inB_j1_wj), .n(inB_hl_wj1), .mode(inB_mv_1), .w(wj1));
	end
	endgenerate

	wire [15:0] fi, fj;
	wire        fi_oob, fj_oob;
	atg_tu_iclamp #(.LAT(W_LAT)) u_fi (.clk(clk), .rst_n(rst_n), .en(en), .v(inB_xd), .n(inB_wl_fi), .c(fi), .oob(fi_oob));
	atg_tu_iclamp #(.LAT(W_LAT)) u_fj (.clk(clk), .rst_n(rst_n), .en(en), .v(inB_yd), .n(inB_hl_fj), .c(fj), .oob(fj_oob));

	/* Zero-bare-shift texel buffer byte offset (inB_psl in 0..4, sliced 12b x 3 -> FO <= 12) */
	wire [35:0] tbuf_sh0 = {4'd0, inB_xd[31:0]};
	wire [35:0] tbuf_sh1 = {3'd0, inB_xd[31:0], 1'd0};
	wire [35:0] tbuf_sh2 = {2'd0, inB_xd[31:0], 2'd0};
	wire [35:0] tbuf_sh3 = {1'd0, inB_xd[31:0], 3'd0};
	wire [35:0] tbuf_sh4 = {inB_xd[31:0], 4'd0};
	wire [35:0] tbuf_off_s0;
	generate
	if (ENABLE_TEXEL_BUFFER != 0) begin : g_tbuf_off
		assign tbuf_off_s0[11:0]  = (inB_psl_tb0 == 3'd1) ? tbuf_sh1[11:0]  :
		                            (inB_psl_tb0 == 3'd2) ? tbuf_sh2[11:0]  :
		                            (inB_psl_tb0 == 3'd3) ? tbuf_sh3[11:0]  :
		                            (inB_psl_tb0 == 3'd4) ? tbuf_sh4[11:0]  : tbuf_sh0[11:0];
		assign tbuf_off_s0[23:12] = (inB_psl_tb1 == 3'd1) ? tbuf_sh1[23:12] :
		                            (inB_psl_tb1 == 3'd2) ? tbuf_sh2[23:12] :
		                            (inB_psl_tb1 == 3'd3) ? tbuf_sh3[23:12] :
		                            (inB_psl_tb1 == 3'd4) ? tbuf_sh4[23:12] : tbuf_sh0[23:12];
		assign tbuf_off_s0[35:24] = (inB_psl_tb2 == 3'd1) ? tbuf_sh1[35:24] :
		                            (inB_psl_tb2 == 3'd2) ? tbuf_sh2[35:24] :
		                            (inB_psl_tb2 == 3'd3) ? tbuf_sh3[35:24] :
		                            (inB_psl_tb2 == 3'd4) ? tbuf_sh4[35:24] : tbuf_sh0[35:24];
	end else begin : g_no_tbuf_off
		assign tbuf_off_s0 = 36'd0;
		wire unused_tbuf_sh = &{1'b0, tbuf_sh0, tbuf_sh1, tbuf_sh2, tbuf_sh3, tbuf_sh4, inB_psl_tb0, inB_psl_tb1, inB_psl_tb2};
	end
	endgenerate

`ifdef MUT_TU_MSROW
	wire [15:0] wms_s0 = {inB_wl[13:0], 2'b00};
`else
	wire [12:0] wl2;
	wire [15:0] wms_s0;
	generate
	if (ENABLE_MSAA) begin : g_msaa
		am_add #(.W(13)) u_wl2 (.a(inB_wl[13:1]), .b(13'd0), .ci(inB_wl[0]), .s(wl2), .co(carry_unused[11]));
		assign wms_s0 = inB_ms2 ? {1'b0, wl2, 2'b00} : {wl2, 3'b000};
	end else begin : g_no_msaa
		assign wl2 = 13'd0;
		assign wms_s0 = 16'd0;
		assign carry_unused[11] = 1'b0;
	end
	endgenerate
`endif

	reg [2:0] inB_ra_64;
	always @(*) begin
		case (inB_psl)
		3'd0:    inB_ra_64 = 3'd6;
		3'd1:    inB_ra_64 = 3'd5;
		3'd2:    inB_ra_64 = 3'd4;
		3'd3:    inB_ra_64 = 3'd3;
		3'd4:    inB_ra_64 = 3'd2;
		3'd5:    inB_ra_64 = 3'd1;
		default: inB_ra_64 = 3'd0;
		endcase
	end
	wire [2:0] inB_ra_eff = inB_row64 ? inB_ra_64 : {1'b0, inB_ra};
	wire [16:0] rm = (inB_ra_eff == 3'd0) ? 17'd0 :
	                 (inB_ra_eff == 3'd1) ? 17'd1 :
	                 (inB_ra_eff == 3'd2) ? 17'd3 :
	                 (inB_ra_eff == 3'd3) ? 17'd7 :
	                 (inB_ra_eff == 3'd4) ? 17'd15 :
	                 (inB_ra_eff == 3'd5) ? 17'd31 : 17'd63;
	wire [16:0] wrm;
	am_add #(.W(17)) u_wrm (.a({1'b0, inB_wl}), .b(rm), .ci(1'b0), .s(wrm), .co(carry_unused[12]));
`ifdef MUT_TU_PITCH
	wire [16:0] wr_s0 = {1'b0, inB_wl} | (rm & 17'd0);
	wire unused_wrm = &{1'b0, wrm};
`else
	wire [16:0] wr_s0 = wrm & ~rm;
`endif

	wire [34:0] c00l, c10, c01, c11;
	wire [15:0] ci0, cj0;
	wire        ci0_oob_unused, cj0_oob_unused;
	generate
	if (ENABLE_3D_CUBE) begin : g_cube_texel
		atg_tu_cube_texel #(.LAT(W_LAT), .ENABLE_3D_CUBE(ENABLE_3D_CUBE)) u_c00 (.clk(clk), .rst_n(rst_n), .en(en), .tface(inB_face_0), .i(inB_i0_c00), .j(inB_j0_c00), .n(inB_wl_c00), .t(c00l));
		atg_tu_cube_texel #(.LAT(W_LAT), .ENABLE_3D_CUBE(ENABLE_3D_CUBE)) u_c10 (.clk(clk), .rst_n(rst_n), .en(en), .tface(inB_face_1), .i(inB_i1_c10), .j(inB_j0_c10), .n(inB_wl_c10), .t(c10));
		atg_tu_cube_texel #(.LAT(W_LAT), .ENABLE_3D_CUBE(ENABLE_3D_CUBE)) u_c01 (.clk(clk), .rst_n(rst_n), .en(en), .tface(inB_face_2), .i(inB_i0_c01), .j(inB_j1_c01), .n(inB_wl_c01), .t(c01));
		atg_tu_cube_texel #(.LAT(W_LAT), .ENABLE_3D_CUBE(ENABLE_3D_CUBE)) u_c11 (.clk(clk), .rst_n(rst_n), .en(en), .tface(inB_face_3), .i(inB_i1_c11), .j(inB_j1_c11), .n(inB_wl_c11), .t(c11));
		atg_tu_iclamp #(.LAT(W_LAT)) u_ci0 (.clk(clk), .rst_n(rst_n), .en(en), .v({{9{inB_i0_ci[23]}}, inB_i0_ci}), .n(inB_wl_ci), .c(ci0), .oob(ci0_oob_unused));
		atg_tu_iclamp #(.LAT(W_LAT)) u_cj0 (.clk(clk), .rst_n(rst_n), .en(en), .v({{9{inB_j0_cj[23]}}, inB_j0_cj}), .n(inB_wl_cj), .c(cj0), .oob(cj0_oob_unused));
	end else begin : g_no_cube_texel
		assign c00l = 35'd0;
		assign c10  = 35'd0;
		assign c01  = 35'd0;
		assign c11  = 35'd0;
		assign ci0  = 16'd0;
		assign cj0  = 16'd0;
		assign ci0_oob_unused = 1'b0;
		assign cj0_oob_unused = 1'b0;
	end
	endgenerate

	/* Stage 0B1 -> Stage 0B2 Pipeline Registers (when LAT >= 5, matching W_LAT = 1) */
	reg [15:0] rB1_wms;
	reg [16:0] rB1_wr;
	reg [15:0] rB1_fuv;
	reg [7:0]  rB1_fw;
	reg [2:0]  rB1_face;
	(* shreg_extract = "no", srl_style = "register", max_fanout = 12 *) reg [31:0] rB1_stride, rB1_lbase, rB1_plane;
	(* keep = "true", dont_touch = "true" *)
	reg [1:0] rB1_op_texf, rB1_op_msf;
	(* keep = "true", dont_touch = "true" *)
	reg [1:0] rB1_cube_rep, rB1_lin_rep, rB1_blk_rep, rB1_gath_rep;
	(* keep = "true", dont_touch = "true" *)
	reg [2:0] rB1_psl_rep [0:1];
	reg [1:0]  rB1_op;
	reg        rB1_gather, rB1_cube, rB1_is3d, rB1_tiled, rB1_lin, rB1_ms, rB1_ms2;
	reg [1:0]  rB1_smp;
	reg [2:0]  rB1_psl;
	reg        rB1_blk, rB1_row, rB1_col;
	reg [1:0]  rB1_gwi;
	reg        rB1_tbuf, rB1_is1d, rB1_texf_ext_oob;
	reg [3:0]  rB1_bw, rB1_bh;
	reg [35:0] rB1_tbuf_off;
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			rB1_wms    <= 16'd0;
			rB1_wr     <= 17'd0;
			rB1_fuv    <= 16'd0;
			rB1_fw     <= 8'd0;
			rB1_face   <= 3'd0;
			rB1_stride <= 32'd0;
			rB1_lbase  <= 32'd0;
			rB1_plane  <= 32'd0;
			rB1_op_texf  <= 2'd0;
			rB1_op_msf   <= 2'd0;
			rB1_cube_rep <= 2'd0;
			rB1_lin_rep  <= 2'd0;
			rB1_blk_rep  <= 2'd0;
			rB1_gath_rep <= 2'd0;
			rB1_psl_rep[0] <= 3'd0;
			rB1_psl_rep[1] <= 3'd0;
			rB1_op     <= 2'd0;
			rB1_gather <= 1'b0;
			rB1_cube   <= 1'b0;
			rB1_is3d   <= 1'b0;
			rB1_tiled  <= 1'b0;
			rB1_lin    <= 1'b0;
			rB1_ms     <= 1'b0;
			rB1_ms2    <= 1'b0;
			rB1_smp    <= 2'd0;
			rB1_psl    <= 3'd0;
			rB1_blk    <= 1'b0;
			rB1_row    <= 1'b0;
			rB1_col    <= 1'b0;
			rB1_gwi    <= 2'd0;
			rB1_tbuf   <= 1'b0;
			rB1_is1d   <= 1'b0;
			rB1_texf_ext_oob <= 1'b0;
			rB1_bw     <= 4'd1;
			rB1_bh     <= 4'd1;
			rB1_tbuf_off <= 36'd0;
		end else if (en) begin
			rB1_wms    <= wms_s0;
			rB1_wr     <= wr_s0;
			rB1_fuv    <= inB_fuv;
			rB1_fw     <= inB_fw;
			rB1_face   <= inB_face;
			rB1_stride <= inB_stride;
			rB1_lbase  <= inB_lbase;
			rB1_plane  <= inB_plane;
			rB1_op_texf  <= {2{inB_op == 2'd2}};
			rB1_op_msf   <= {2{inB_ms && (inB_op == 2'd2)}};
			rB1_cube_rep <= {2{inB_cube}};
			rB1_lin_rep  <= {2{inB_lin}};
			rB1_blk_rep  <= {2{inB_blk}};
			rB1_gath_rep <= {2{inB_gather}};
			rB1_psl_rep[0] <= inB_psl;
			rB1_psl_rep[1] <= inB_psl;
			rB1_op     <= inB_op;
			rB1_gather <= inB_gather;
			rB1_cube   <= inB_cube;
			rB1_is3d   <= inB_is3d;
			rB1_tiled  <= inB_tiled;
			rB1_lin    <= inB_lin;
			rB1_ms     <= inB_ms;
			rB1_ms2    <= inB_ms2;
			rB1_smp    <= inB_smp;
			rB1_psl    <= inB_psl;
			rB1_blk    <= inB_blk;
			rB1_row    <= inB_row;
			rB1_col    <= inB_col;
			rB1_gwi    <= inB_gwi;
			rB1_tbuf   <= inB_tbuf;
			rB1_is1d   <= inB_is1d;
			rB1_texf_ext_oob <= inB_texf_ext_oob;
			rB1_bw     <= inB_bw;
			rB1_bh     <= inB_bh;
			rB1_tbuf_off <= tbuf_off_s0;
		end
	end

	wire [15:0] b1_wms    = (LAT >= 5) ? rB1_wms    : wms_s0;
	wire [16:0] b1_wr     = (LAT >= 5) ? rB1_wr     : wr_s0;
	wire [15:0] b1_fuv    = (LAT >= 5) ? rB1_fuv    : inB_fuv;
	wire [7:0]  b1_fw     = (LAT >= 5) ? rB1_fw     : inB_fw;
	wire [2:0]  b1_face   = (LAT >= 5) ? rB1_face   : inB_face;
	wire [31:0] b1_stride = (LAT >= 5) ? rB1_stride : inB_stride;
	wire [31:0] b1_lbase  = (LAT >= 5) ? rB1_lbase  : inB_lbase;
	wire [31:0] b1_plane  = (LAT >= 5) ? rB1_plane  : inB_plane;
	wire [1:0]  b1_op     = (LAT >= 5) ? rB1_op     : inB_op;
	wire        b1_gather = (LAT >= 5) ? rB1_gather : inB_gather;
	wire        b1_cube   = (LAT >= 5) ? rB1_cube   : inB_cube;
	wire        b1_is3d   = (LAT >= 5) ? rB1_is3d   : inB_is3d;
	wire        b1_tiled  = (LAT >= 5) ? rB1_tiled  : inB_tiled;
	wire        b1_lin    = (LAT >= 5) ? rB1_lin    : inB_lin;
	wire        b1_ms     = (LAT >= 5) ? rB1_ms     : inB_ms;
	wire        b1_ms2    = (LAT >= 5) ? rB1_ms2    : inB_ms2;
	wire [1:0]  b1_smp    = (LAT >= 5) ? rB1_smp    : inB_smp;
	wire [2:0]  b1_psl    = (LAT >= 5) ? rB1_psl    : inB_psl;
	wire        b1_blk    = (LAT >= 5) ? rB1_blk    : inB_blk;
	wire        b1_row    = (LAT >= 5) ? rB1_row    : inB_row;
	wire        b1_col    = (LAT >= 5) ? rB1_col    : inB_col;
	wire [1:0]  b1_gwi    = (LAT >= 5) ? rB1_gwi    : inB_gwi;
	wire        b1_tbuf   = (LAT >= 5) ? rB1_tbuf   : inB_tbuf;
	wire        b1_is1d   = (LAT >= 5) ? rB1_is1d   : inB_is1d;
	wire        b1_texf_ext_oob = (LAT >= 5) ? rB1_texf_ext_oob : inB_texf_ext_oob;
	wire [3:0]  b1_bw     = (LAT >= 5) ? rB1_bw     : inB_bw;
	wire [3:0]  b1_bh     = (LAT >= 5) ? rB1_bh     : inB_bh;
	wire [35:0] b1_tbuf_off = (LAT >= 5) ? rB1_tbuf_off : tbuf_off_s0;
	wire        b1_texf_oob = b1_tbuf ? b1_texf_ext_oob :
	                          (b1_texf_ext_oob || fi_oob || (!b1_is1d && fj_oob) || (b1_is3d && kf_oob));

	wire [1:0] b1_texf_s  = (LAT >= 5) ? rB1_op_texf  : {2{b1_op == 2'd2}};
	wire [1:0] b1_msf_s   = (LAT >= 5) ? rB1_op_msf   : {2{b1_ms && (b1_op == 2'd2)}};
	wire [1:0] b1_cube_s  = (LAT >= 5) ? rB1_cube_rep : {2{b1_cube}};
	wire [1:0] b1_lin_s   = (LAT >= 5) ? rB1_lin_rep  : {2{b1_lin}};
	wire [1:0] b1_blk_s   = (LAT >= 5) ? rB1_blk_rep  : {2{b1_blk}};
	wire [1:0] b1_gath_s  = (LAT >= 5) ? rB1_gath_rep : {2{b1_gather}};
	wire [2:0] b1_psl0    = (LAT >= 5) ? rB1_psl_rep[0] : b1_psl;
	wire [2:0] b1_psl1    = (LAT >= 5) ? rB1_psl_rep[1] : b1_psl;
	wire [1:0] b1_ft0 [0:3];
	wire [1:0] b1_pt0 [0:3];
	genvar gfb1;
	generate
	for (gfb1 = 0; gfb1 < NT; gfb1 = gfb1 + 1) begin : g_b1_ft
		localparam [1:0] TB1 = gfb1;
		wire g_loc = (gfb1 < 2) ? b1_gath_s[0] : b1_gath_s[1];
		wire b_loc = (gfb1 < 2) ? b1_blk_s[0]  : b1_blk_s[1];
		wire [2:0] p_loc = (gfb1 < 2) ? b1_psl0 : b1_psl1;
`ifdef MUT_TU_ROW
		assign b1_ft0[gfb1] = (g_loc && !b_loc) || p_loc <= 3'd2 ? TB1 : p_loc == 3'd3 ? {1'b0, TB1[1]} : {1'b0, b1_col};
`else
		assign b1_ft0[gfb1] = (g_loc && !b_loc) || p_loc <= 3'd2 ? TB1 : p_loc == 3'd3 ? {b1_row, TB1[1]} : {b1_row, b1_col};
`endif
		assign b1_pt0[gfb1] = g_loc && !b_loc ? b1_gwi : p_loc == 3'd3 ? {1'b0, TB1[0]} : p_loc == 3'd4 ? TB1 : 2'd0;
	end
	for (gfb1 = NT; gfb1 < 4; gfb1 = gfb1 + 1) begin : g_b1_ft_off
		assign b1_ft0[gfb1] = 2'd0;
		assign b1_pt0[gfb1] = 2'd0;
	end
	endgenerate

	/* Stage 0B2 -> Stage 0B3 Pipeline Registers (when LAT >= 5, registering pure-LUT outputs of wrap/iclamp/cube_edge) */
	reg [16:0] rB2_kw, rB2_wi0, rB2_wi1, rB2_wj0, rB2_wj1;
	reg [15:0] rB2_kf, rB2_fi, rB2_fj, rB2_ci0, rB2_cj0;
	reg [34:0] rB2_c00l, rB2_c10, rB2_c01, rB2_c11;
	reg [15:0] rB2_wms;
	reg [16:0] rB2_wr;
	reg [15:0] rB2_fuv;
	reg [7:0]  rB2_fw;
	reg [2:0]  rB2_face;
	(* shreg_extract = "no", srl_style = "register", max_fanout = 12 *) reg [31:0] rB2_stride, rB2_lbase, rB2_plane;
	reg [1:0]  rB2_op;
	(* max_fanout = 16 *) reg        rB2_gather, rB2_cube, rB2_lin, rB2_ms, rB2_ms2;
	(* keep = "true", dont_touch = "true" *)
	reg [1:0] rB2_is3d;
	(* keep = "true", dont_touch = "true" *)
	reg [3:0] rB2_msf_wr_s;
	(* keep = "true", dont_touch = "true" *)
	reg [1:0] rB2_msf_tw;
	(* keep = "true", dont_touch = "true" *)
	reg [3:0] rB2_tb_bm_s;
	(* keep = "true", dont_touch = "true" *)
	reg       rB2_tiled_bm, rB2_blk_bm, rB2_blk_r1;
	(* keep = "true", dont_touch = "true" *)
	reg [7:0] rB2_tiled_tj, rB2_blk_tj;
	reg [1:0]  rB2_smp;
	reg [2:0]  rB2_psl;
	reg        rB2_row, rB2_col;
	reg [1:0]  rB2_gwi;
	reg        rB2_tbuf, rB2_texf_oob;
	(* keep = "true", dont_touch = "true" *) reg [1:0] rB2_ycbcr422;
	reg [3:0]  rB2_bw, rB2_bh;
	reg [15:0] rB2_wr_tw;
	reg [3:0]  rB2_bw_tw;
	reg [35:0] rB2_tbuf_off;
	(* keep = "true", dont_touch = "true" *)
	reg [2:0]  rB2_texf_s0;
	(* keep = "true", dont_touch = "true" *)
	reg [1:0]  rB2_texf_i [0:3], rB2_texf_j [0:3], rB2_texf_f [0:3];
	(* keep = "true", dont_touch = "true" *)
	reg [1:0]  rB2_msf_i [0:3];
	(* keep = "true", dont_touch = "true" *)
	reg [1:0]  rB2_cube_i [0:3], rB2_cube_j [0:3], rB2_cube_f [0:3];
	(* keep = "true", dont_touch = "true" *)
	reg [1:0]  rB2_lin_c00_i [0:3], rB2_lin_c00_j [0:3];
	(* keep = "true", dont_touch = "true" *)
	reg        rB2_lin_f [0:3];
	(* keep = "true", dont_touch = "true" *)
	reg [1:0]  rB2_ft0_ct_i_lo [0:3], rB2_ft0_ct_i_hi [0:3], rB2_ft0_ct_j_lo [0:3], rB2_ft0_ct_j_hi [0:3], rB2_ft0_f [0:3], rB2_pt0 [0:3];
	(* keep = "true", dont_touch = "true" *)
	reg [3:0]  rB2_ft0_ti [0:3];
	integer kb2;
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			rB2_kw     <= 17'd0;
			rB2_wi0    <= 17'd0;
			rB2_wi1    <= 17'd0;
			rB2_wj0    <= 17'd0;
			rB2_wj1    <= 17'd0;
			rB2_kf     <= 16'd0;
			rB2_fi     <= 16'd0;
			rB2_fj     <= 16'd0;
			rB2_ci0    <= 16'd0;
			rB2_cj0    <= 16'd0;
			rB2_c00l   <= 35'd0;
			rB2_c10    <= 35'd0;
			rB2_c01    <= 35'd0;
			rB2_c11    <= 35'd0;
			rB2_wms    <= 16'd0;
			rB2_wr     <= 17'd0;
			rB2_fuv    <= 16'd0;
			rB2_fw     <= 8'd0;
			rB2_face   <= 3'd0;
			rB2_stride <= 32'd0;
			rB2_lbase  <= 32'd0;
			rB2_plane  <= 32'd0;
			rB2_op     <= 2'd0;
			rB2_gather <= 1'b0;
			rB2_cube     <= 1'b0;
			rB2_is3d     <= 2'd0;
			rB2_tiled_bm <= 1'b0;
			rB2_tb_bm_s  <= 4'd0;
			rB2_tiled_tj <= 8'd0;
			rB2_lin      <= 1'b0;
			rB2_ms       <= 1'b0;
			rB2_ms2      <= 1'b0;
			rB2_msf_wr_s <= 4'd0;
			rB2_msf_tw   <= 2'd0;
			rB2_texf_s0  <= 3'd0;
			rB2_smp      <= 2'd0;
			rB2_psl      <= 3'd0;
			rB2_blk_bm   <= 1'b0;
			rB2_blk_r1   <= 1'b0;
			rB2_blk_tj   <= 8'd0;
			rB2_row      <= 1'b0;
			rB2_col      <= 1'b0;
			rB2_gwi    <= 2'd0;
			rB2_tbuf   <= 1'b0;
			rB2_texf_oob <= 1'b0;
			rB2_ycbcr422 <= 2'd0;
			rB2_bw     <= 4'd1;
			rB2_bh     <= 4'd1;
			rB2_wr_tw  <= 16'd0;
			rB2_bw_tw  <= 4'd4;
			rB2_tbuf_off <= 36'd0;
			for (kb2 = 0; kb2 < NT; kb2 = kb2 + 1) begin
				rB2_texf_i[kb2]      <= 2'd0;
				rB2_texf_j[kb2]      <= 2'd0;
				rB2_texf_f[kb2]      <= 2'd0;
				rB2_msf_i[kb2]       <= 2'd0;
				rB2_cube_i[kb2]      <= 2'd0;
				rB2_cube_j[kb2]      <= 2'd0;
				rB2_cube_f[kb2]      <= 2'd0;
				rB2_lin_c00_i[kb2]   <= 2'd0;
				rB2_lin_c00_j[kb2]   <= 2'd0;
				rB2_lin_f[kb2]       <= 1'b0;
				rB2_ft0_ct_i_lo[kb2] <= 2'd0;
				rB2_ft0_ct_i_hi[kb2] <= 2'd0;
				rB2_ft0_ct_j_lo[kb2] <= 2'd0;
				rB2_ft0_ct_j_hi[kb2] <= 2'd0;
				rB2_ft0_ti[kb2]      <= 4'd0;
				rB2_ft0_f[kb2]       <= 2'd0;
				rB2_pt0[kb2]         <= 2'd0;
			end
		end else if (en) begin
			rB2_kw     <= kw;
			rB2_wi0    <= wi0;
			rB2_wi1    <= wi1;
			rB2_wj0    <= wj0;
			rB2_wj1    <= wj1;
			rB2_kf     <= kf;
			rB2_fi     <= fi;
			rB2_fj     <= fj;
			rB2_ci0    <= ci0;
			rB2_cj0    <= cj0;
			rB2_c00l   <= c00l;
			rB2_c10    <= c10;
			rB2_c01    <= c01;
			rB2_c11    <= c11;
			rB2_wms    <= b1_wms;
			rB2_wr     <= b1_wr;
			rB2_fuv    <= b1_fuv;
			rB2_fw     <= b1_fw;
			rB2_face   <= b1_face;
			rB2_stride <= b1_stride;
			rB2_lbase  <= b1_lbase;
			rB2_plane  <= b1_plane;
			rB2_op     <= b1_op;
			rB2_gather <= b1_gather;
			rB2_cube     <= b1_cube;
			rB2_is3d     <= {2{b1_is3d}};
			rB2_tiled_bm <= b1_tiled;
			rB2_tb_bm_s  <= {4{b1_tiled || b1_blk}};
			rB2_tiled_tj <= {8{b1_tiled}};
			rB2_lin      <= b1_lin;
			rB2_ms       <= b1_ms;
			rB2_ms2      <= b1_ms2;
			rB2_msf_wr_s <= {4{b1_msf_s[0]}};
			rB2_msf_tw   <= {2{b1_msf_s[1]}};
			rB2_texf_s0  <= {3{b1_texf_s[1]}};
			rB2_smp      <= b1_smp;
			rB2_psl      <= b1_psl;
			rB2_blk_bm   <= b1_blk;
			rB2_blk_r1   <= b1_blk;
			rB2_blk_tj   <= {8{b1_blk}};
			rB2_row      <= b1_row;
			rB2_col      <= b1_col;
			rB2_gwi    <= b1_gwi;
			rB2_tbuf   <= b1_tbuf;
			rB2_texf_oob <= b1_texf_oob;
			rB2_ycbcr422 <= {2{(ENABLE_SAMPLER_YCBCR != 0) && !b1_blk && (b1_bw == 4'd2)}};
			rB2_bw     <= b1_bw;
			rB2_bh     <= b1_bh;
			rB2_wr_tw  <= b1_msf_s[0] ? b1_wms : b1_wr[15:0];
			rB2_bw_tw  <= b1_blk ? b1_bw : 4'd4;
			rB2_tbuf_off <= b1_tbuf_off;
			for (kb2 = 0; kb2 < NT; kb2 = kb2 + 1) begin
				rB2_texf_i[kb2]      <= {2{(kb2 < 2) ? b1_texf_s[0] : b1_texf_s[1]}};
				rB2_texf_j[kb2]      <= {2{(kb2 < 2) ? b1_texf_s[0] : b1_texf_s[1]}};
				rB2_texf_f[kb2]      <= {2{(kb2 < 2) ? b1_texf_s[0] : b1_texf_s[1]}};
				rB2_msf_i[kb2]       <= {2{(kb2 < 2) ? b1_msf_s[0]  : b1_msf_s[1]}};
				rB2_cube_i[kb2]      <= {2{(kb2 < 2) ? b1_cube_s[0] : b1_cube_s[1]}};
				rB2_cube_j[kb2]      <= {2{(kb2 < 2) ? b1_cube_s[0] : b1_cube_s[1]}};
				rB2_cube_f[kb2]      <= {2{(kb2 < 2) ? b1_cube_s[0] : b1_cube_s[1]}};
				rB2_lin_c00_i[kb2]   <= {2{(kb2 < 2) ? b1_lin_s[0]  : b1_lin_s[1]}};
				rB2_lin_c00_j[kb2]   <= {2{(kb2 < 2) ? b1_lin_s[0]  : b1_lin_s[1]}};
				rB2_lin_f[kb2]       <= (kb2 < 2) ? b1_lin_s[0]  : b1_lin_s[1];
				rB2_ft0_ct_i_lo[kb2] <= ((kb2 < 2) ? b1_lin_s[0] : b1_lin_s[1]) ? b1_ft0[kb2] : 2'd0;
				rB2_ft0_ct_i_hi[kb2] <= ((kb2 < 2) ? b1_lin_s[0] : b1_lin_s[1]) ? b1_ft0[kb2] : 2'd0;
				rB2_ft0_ct_j_lo[kb2] <= ((kb2 < 2) ? b1_lin_s[0] : b1_lin_s[1]) ? b1_ft0[kb2] : 2'd0;
				rB2_ft0_ct_j_hi[kb2] <= ((kb2 < 2) ? b1_lin_s[0] : b1_lin_s[1]) ? b1_ft0[kb2] : 2'd0;
				rB2_ft0_ti[kb2]      <= {b1_ft0[kb2], b1_ft0[kb2]};
				rB2_ft0_f[kb2]       <= b1_ft0[kb2];
				rB2_pt0[kb2]         <= b1_pt0[kb2];
			end
		end
	end

	wire [16:0] sB_kw     = (LAT >= 5) ? rB2_kw     : kw;
	wire [16:0] sB_wi0    = (LAT >= 5) ? rB2_wi0    : wi0;
	wire [16:0] sB_wi1    = (LAT >= 5) ? rB2_wi1    : wi1;
	wire [16:0] sB_wj0    = (LAT >= 5) ? rB2_wj0    : wj0;
	wire [16:0] sB_wj1    = (LAT >= 5) ? rB2_wj1    : wj1;
	wire [15:0] sB_kf     = (LAT >= 5) ? rB2_kf     : kf;
	wire [15:0] sB_fi     = (LAT >= 5) ? rB2_fi     : fi;
	wire [15:0] sB_fj     = (LAT >= 5) ? rB2_fj     : fj;
	wire [15:0] sB_ci0    = (LAT >= 5) ? rB2_ci0    : ci0;
	wire [15:0] sB_cj0    = (LAT >= 5) ? rB2_cj0    : cj0;
	wire [34:0] sB_c00l   = (LAT >= 5) ? rB2_c00l   : c00l;
	wire [34:0] sB_c10    = (LAT >= 5) ? rB2_c10    : c10;
	wire [34:0] sB_c01    = (LAT >= 5) ? rB2_c01    : c01;
	wire [34:0] sB_c11    = (LAT >= 5) ? rB2_c11    : c11;
	wire [15:0] sB_wms    = (LAT >= 5) ? rB2_wms    : b1_wms;
	wire [16:0] sB_wr     = (LAT >= 5) ? rB2_wr     : b1_wr;
	wire [15:0] sB_fuv    = (LAT >= 5) ? rB2_fuv    : b1_fuv;
	wire [7:0]  sB_fw     = (LAT >= 5) ? rB2_fw     : b1_fw;
	wire [2:0]  sB_face   = (LAT >= 5) ? rB2_face   : b1_face;
	wire [31:0] sB_stride = (LAT >= 5) ? rB2_stride : b1_stride;
	wire [31:0] sB_lbase  = (LAT >= 5) ? rB2_lbase  : b1_lbase;
	wire [31:0] sB_plane  = (LAT >= 5) ? rB2_plane  : b1_plane;
	wire [1:0]  sB_op     = (LAT >= 5) ? rB2_op     : b1_op;
	wire        sB_gather = (LAT >= 5) ? rB2_gather : b1_gather;
	wire        sB_cube   = (LAT >= 5) ? rB2_cube   : b1_cube;
	wire [1:0]  sB_is3d_s = (LAT >= 5) ? rB2_is3d   : {2{b1_is3d}};
	wire        sB_tiled  = (LAT >= 5) ? rB2_tiled_bm : b1_tiled;
	wire        sB_lin    = (LAT >= 5) ? rB2_lin      : b1_lin;
	wire        sB_ms     = (LAT >= 5) ? rB2_ms       : b1_ms;
	wire        sB_ms2    = (LAT >= 5) ? rB2_ms2      : b1_ms2;
	wire [1:0]  sB_smp    = (LAT >= 5) ? rB2_smp      : b1_smp;
	wire [2:0]  sB_psl    = (LAT >= 5) ? rB2_psl      : b1_psl;
	wire        sB_blk    = (LAT >= 5) ? rB2_blk_bm   : b1_blk;
	wire        sB_blk_r1 = (LAT >= 5) ? rB2_blk_r1   : b1_blk;
	wire        sB_row    = (LAT >= 5) ? rB2_row    : b1_row;
	wire        sB_col    = (LAT >= 5) ? rB2_col    : b1_col;
	wire [1:0]  sB_gwi    = (LAT >= 5) ? rB2_gwi    : b1_gwi;
	wire        sB_tbuf   = (LAT >= 5) ? rB2_tbuf   : b1_tbuf;
	wire        sB_texf_oob = (LAT >= 5) ? rB2_texf_oob : b1_texf_oob;
	wire [1:0]  sB_ycbcr422_s = (LAT >= 5) ? rB2_ycbcr422 : {2{(ENABLE_SAMPLER_YCBCR != 0) && !b1_blk && (b1_bw == 4'd2)}};
	wire [3:0]  sB_bw     = (LAT >= 5) ? rB2_bw     : b1_bw;
	wire [3:0]  sB_bh     = (LAT >= 5) ? rB2_bh     : b1_bh;
	wire [35:0] sB_tbuf_off = (LAT >= 5) ? rB2_tbuf_off : b1_tbuf_off;

	wire sB_texf = sB_op == 2'd2;
	wire [2:0] sB_texf_s   = (LAT >= 5) ? rB2_texf_s0  : {3{sB_op == 2'd2}};
	wire [3:0] sB_msf_wr_s = (LAT >= 5) ? rB2_msf_wr_s : {4{sB_ms && sB_texf}};
	wire [1:0] sB_msf_tw_s = (LAT >= 5) ? rB2_msf_tw   : {2{sB_ms && sB_texf}};
	wire [15:0] s0_k = {
		!sB_is3d_s[1] ? 8'd0 : sB_texf_s[1] ? sB_kf[15:8] : sB_kw[15:8],
		!sB_is3d_s[0] ? 8'd0 : sB_texf_s[0] ? sB_kf[7:0]  : sB_kw[7:0]
	};
	wire s0_bk = sB_is3d_s[1] && !sB_texf_s[2] && sB_kw[16];
	wire [15:0] fim = sB_ms2 ? {sB_fi[14:0], sB_smp[0]} : {sB_fi[13:0], sB_smp};

	wire [15:0] ti_s0 [0:3];
	wire [15:0] tj_s0 [0:3];
	wire [15:0] tj_m_s0 [0:3];
	wire [2:0]  tf_s0 [0:3];
	wire [1:0]  part_s0 [0:3];
	wire        tb_s0 [0:3];
	wire [3:0]  s0_tb_s = (LAT >= 5) ? rB2_tb_bm_s : {4{sB_tiled || sB_blk}};

	genvar gt0;
	generate
	for (gt0 = 0; gt0 < NT; gt0 = gt0 + 1) begin : g_slot0
		localparam [1:0] T0 = gt0;
`ifdef MUT_TU_ROW
		wire [1:0] ft0_raw = (sB_gather && !sB_blk) || sB_psl <= 3'd2 ? T0 : sB_psl == 3'd3 ? {1'b0, T0[1]} : {1'b0, sB_col};
`else
		wire [1:0] ft0_raw = (sB_gather && !sB_blk) || sB_psl <= 3'd2 ? T0 : sB_psl == 3'd3 ? {sB_row, T0[1]} : {sB_row, sB_col};
`endif
		wire [1:0] pt0_raw = sB_gather && !sB_blk ? sB_gwi : sB_psl == 3'd3 ? {1'b0, T0[0]} : sB_psl == 3'd4 ? T0 : 2'd0;
		wire [1:0] texf_i    = (LAT >= 5) ? rB2_texf_i[gt0]    : {2{sB_op == 2'd2}};
		wire [1:0] texf_j    = (LAT >= 5) ? rB2_texf_j[gt0]    : {2{sB_op == 2'd2}};
		wire       texf_f    = (LAT >= 5) ? rB2_texf_f[gt0][0] : (sB_op == 2'd2);
		wire [1:0] msf_i     = (LAT >= 5) ? rB2_msf_i[gt0]     : {2{sB_ms && (sB_op == 2'd2)}};
		wire [1:0] cube_i    = (LAT >= 5) ? rB2_cube_i[gt0]    : {2{sB_cube}};
		wire [1:0] cube_j    = (LAT >= 5) ? rB2_cube_j[gt0]    : {2{sB_cube}};
		wire       cube_f    = (LAT >= 5) ? rB2_cube_f[gt0][0] : sB_cube;
		wire [1:0] lin_c00_i = (LAT >= 5) ? rB2_lin_c00_i[gt0] : {2{sB_lin}};
		wire [1:0] lin_c00_j = (LAT >= 5) ? rB2_lin_c00_j[gt0] : {2{sB_lin}};
		wire lin_f     = (LAT >= 5) ? rB2_lin_f[gt0]     : sB_lin;
		wire [1:0] ft0_ct_i_lo = (LAT >= 5) ? rB2_ft0_ct_i_lo[gt0] : (sB_lin ? ft0_raw : 2'd0);
		wire [1:0] ft0_ct_i_hi = (LAT >= 5) ? rB2_ft0_ct_i_hi[gt0] : (sB_lin ? ft0_raw : 2'd0);
		wire [1:0] ft0_ct_j_lo = (LAT >= 5) ? rB2_ft0_ct_j_lo[gt0] : (sB_lin ? ft0_raw : 2'd0);
		wire [1:0] ft0_ct_j_hi = (LAT >= 5) ? rB2_ft0_ct_j_hi[gt0] : (sB_lin ? ft0_raw : 2'd0);
		wire [1:0] ft0_ti_lo = (LAT >= 5) ? rB2_ft0_ti[gt0][1:0] : ft0_raw;
		wire [1:0] ft0_ti_hi = (LAT >= 5) ? rB2_ft0_ti[gt0][3:2] : ft0_raw;
		wire [1:0] ft0_f    = (LAT >= 5) ? rB2_ft0_f[gt0]    : ft0_raw;
		wire [1:0] pt0      = (LAT >= 5) ? rB2_pt0[gt0]      : pt0_raw;

		wire [7:0] c00_i_lo = lin_c00_i[0] ? sB_c00l[23:16] : sB_ci0[7:0];
		wire [7:0] c00_i_hi = lin_c00_i[1] ? sB_c00l[31:24] : sB_ci0[15:8];
		wire [7:0] c00_j_lo = lin_c00_j[0] ? sB_c00l[7:0]   : sB_cj0[7:0];
		wire [7:0] c00_j_hi = lin_c00_j[1] ? sB_c00l[15:8]  : sB_cj0[15:8];
		wire [2:0] c00_f = lin_f ? sB_c00l[34:32] : sB_face;
		wire [7:0] ct0_i_lo = ft0_ct_i_lo == 2'd0 ? c00_i_lo : ft0_ct_i_lo == 2'd1 ? sB_c10[23:16] : ft0_ct_i_lo == 2'd2 ? sB_c01[23:16] : sB_c11[23:16];
		wire [7:0] ct0_i_hi = ft0_ct_i_hi == 2'd0 ? c00_i_hi : ft0_ct_i_hi == 2'd1 ? sB_c10[31:24] : ft0_ct_i_hi == 2'd2 ? sB_c01[31:24] : sB_c11[31:24];
		wire [7:0] ct0_j_lo = ft0_ct_j_lo == 2'd0 ? c00_j_lo : ft0_ct_j_lo == 2'd1 ? sB_c10[7:0]   : ft0_ct_j_lo == 2'd2 ? sB_c01[7:0]   : sB_c11[7:0];
		wire [7:0] ct0_j_hi = ft0_ct_j_hi == 2'd0 ? c00_j_hi : ft0_ct_j_hi == 2'd1 ? sB_c10[15:8]  : ft0_ct_j_hi == 2'd2 ? sB_c01[15:8]  : sB_c11[15:8];
		wire [2:0] ct0_f = (!lin_f || ft0_f == 2'd0) ? c00_f : ft0_f == 2'd1 ? sB_c10[34:32] : ft0_f == 2'd2 ? sB_c01[34:32] : sB_c11[34:32];
		wire s0_tb_tj_lo = ((LAT >= 5) ? rB2_tiled_tj[gt0*2]     : b1_tiled) || ((LAT >= 5) ? rB2_blk_tj[gt0*2]     : b1_blk);
		wire s0_tb_tj_hi = ((LAT >= 5) ? rB2_tiled_tj[gt0*2 + 1] : b1_tiled) || ((LAT >= 5) ? rB2_blk_tj[gt0*2 + 1] : b1_blk);
		assign ti_s0[gt0][7:0]  = texf_i[0] ? (msf_i[0] ? fim[7:0]  : sB_fi[7:0])  : cube_i[0] ? ct0_i_lo : (ft0_ti_lo[0] ? sB_wi1[7:0]  : sB_wi0[7:0]);
		assign ti_s0[gt0][15:8] = texf_i[1] ? (msf_i[1] ? fim[15:8] : sB_fi[15:8]) : cube_i[1] ? ct0_i_hi : (ft0_ti_hi[0] ? sB_wi1[15:8] : sB_wi0[15:8]);
		assign tj_s0[gt0][7:0]  = texf_j[0] ? sB_fj[7:0]  : cube_j[0] ? ct0_j_lo : (ft0_ti_lo[1] ? sB_wj1[7:0]  : sB_wj0[7:0]);
		assign tj_s0[gt0][15:8] = texf_j[1] ? sB_fj[15:8] : cube_j[1] ? ct0_j_hi : (ft0_ti_hi[1] ? sB_wj1[15:8] : sB_wj0[15:8]);
		wire [15:0] tj_m_blk4 = {s0_tb_tj_hi ? {2'b00, tj_s0[gt0][15:10]} : tj_s0[gt0][15:8],
		                         s0_tb_tj_lo ? tj_s0[gt0][9:2]            : tj_s0[gt0][7:0]};
		if (ENABLE_ASTC != 0 && LAT < 5) begin : g_tj_div_comb
			wire [15:0] tj_div_c;
			wire [3:0]  tj_rem_cu;
			atg_tu_blkdiv #(.CEIL(0), .PIPELINED(0), .USE_EN(0)) u_tjd_c (
				.clk(1'b0), .rst_n(1'b1), .en(1'b1), .v(tj_s0[gt0]), .b(sB_bh), .q(tj_div_c), .r(tj_rem_cu)
			);
			assign tj_m_s0[gt0] = sB_blk ? tj_div_c : tj_m_blk4;
			wire unused_tj_rc = &{1'b0, tj_rem_cu};
		end else begin : g_tj_div_pipe
			assign tj_m_s0[gt0] = tj_m_blk4;
		end
		assign tf_s0[gt0]   = (texf_f || !cube_f) ? 3'd0 : ct0_f;
		assign part_s0[gt0] = pt0;
		assign tb_s0[gt0]   = texf_f ? sB_texf_oob : cube_f ? 1'b0 : ((ft0_f[0] ? sB_wi1[16] : sB_wi0[16]) | (ft0_f[1] ? sB_wj1[16] : sB_wj0[16]) | s0_bk);
	end
	for (gt0 = NT; gt0 < 4; gt0 = gt0 + 1) begin : g_slot0_off
		assign ti_s0[gt0]   = 16'd0;
		assign tj_s0[gt0]   = 16'd0;
		assign tj_m_s0[gt0] = 16'd0;
		assign tf_s0[gt0]   = 3'd0;
		assign part_s0[gt0] = 2'd0;
		assign tb_s0[gt0]   = 1'b0;
	end
	endgenerate

	wire [16:0] s0_wr = {
		sB_msf_wr_s[3] ? {1'b0, sB_wms[15:12]} : sB_wr[16:12],
		sB_msf_wr_s[2] ? sB_wms[11:8]          : sB_wr[11:8],
		sB_msf_wr_s[1] ? sB_wms[7:4]           : sB_wr[7:4],
		sB_msf_wr_s[0] ? sB_wms[3:0]           : sB_wr[3:0]
	};
	wire [15:0] s0_wr_tw = {sB_msf_tw_s[1] ? sB_wms[15:8] : sB_wr[15:8], sB_msf_tw_s[0] ? sB_wms[7:0] : sB_wr[7:0]};
	wire [15:0] s0_tw_4;
	wire carry_tw_unused;
	am_add #(.W(16)) u_tw (.a({2'b00, s0_wr_tw[15:2]}), .b(16'd0), .ci(s0_wr_tw[1:0] != 2'd0), .s(s0_tw_4),
		.co(carry_tw_unused));
	wire [15:0] s0_tw;
	generate
	if (ENABLE_ASTC != 0 && LAT < 5) begin : g_tw_comb
		wire [15:0] tw_c;
		wire [3:0]  tw_rc;
		atg_tu_blkdiv #(.CEIL(1), .PIPELINED(0), .USE_EN(0)) u_tw_c (
			.clk(1'b0), .rst_n(1'b1), .en(1'b1), .v(s0_wr_tw), .b(sB_bw), .q(tw_c), .r(tw_rc)
		);
		assign s0_tw = sB_blk ? tw_c : s0_tw_4;
		wire unused_tw_rc = &{1'b0, tw_rc};
	end else begin : g_tw_pipe
		assign s0_tw = s0_tw_4;
	end
	endgenerate
	wire [16:0] s0_wr_half;
	wire        wr_half_co_u;
	am_add #(.W(17)) u_wr_half (.a({1'b0, s0_wr[16:1]}), .b({16'd0, s0_wr[0]}), .ci(1'b0), .s(s0_wr_half), .co(wr_half_co_u));
	wire [16:0] s0_wr_lin = (ENABLE_SAMPLER_YCBCR != 0) ? {
		sB_ycbcr422_s[1] ? s0_wr_half[16:9] : s0_wr[16:9],
		sB_ycbcr422_s[0] ? s0_wr_half[8:0]  : s0_wr[8:0]
	} : s0_wr;
	wire [16:0] s0_bm = {
		s0_tb_s[3] ? {1'b0, s0_tw[15:12]} : s0_wr_lin[16:12],
		s0_tb_s[2] ? s0_tw[11:8]          : s0_wr_lin[11:8],
		s0_tb_s[1] ? s0_tw[7:4]           : s0_wr_lin[7:4],
		s0_tb_s[0] ? s0_tw[3:0]           : s0_wr_lin[3:0]
	};

	/* ========================================================================= */
	/* Stage 0B -> Stage 1 Pipeline Registers (LAT >= 1)                         */
	/* ========================================================================= */
	reg [15:0] r0_k;
	(* shreg_extract = "no", srl_style = "register", max_fanout = 12 *) reg [31:0] r0_lbase;
	(* shreg_extract = "no", srl_style = "register", max_fanout = 12 *) reg [31:0] r0_plane;
	(* shreg_extract = "no", srl_style = "register", max_fanout = 12 *) reg [31:0] r0_stride;
	reg [16:0] r0_wr;
	reg [15:0] r0_tw;
	reg [16:0] r0_bm;
	reg [15:0] r0_fuv;
	reg [7:0]  r0_fw;
	reg        r0_tiled;
	reg [2:0]  r0_psl;
	(* max_fanout = 16 *) reg        r0_blk;
	reg        r0_cube;
	reg        r0_texf;
	reg        r0_tbuf;
	reg        r0_ycbcr422;
	reg [3:0]  r0_bw, r0_bh;
	reg [35:0] r0_tbuf_off;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r0_bw_ti [0:3];
	(* keep = "true", dont_touch = "true" *) reg [3:0] r0_bh_tj [0:3];

	reg [15:0] r0_ti [0:3];
	reg [15:0] r0_tj [0:3];
	reg [15:0] r0_tj_m [0:3];
	reg [2:0]  r0_tf [0:3];
	reg [1:0]  r0_part [0:3];
	reg        r0_tb [0:3];

	integer ki0;
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			r0_k      <= 16'd0;
			r0_lbase  <= 32'd0;
			r0_plane  <= 32'd0;
			r0_stride <= 32'd0;
			r0_wr     <= 17'd0;
			r0_tw     <= 16'd0;
			r0_bm     <= 17'd0;
			r0_fuv    <= 16'd0;
			r0_fw     <= 8'd0;
			r0_tiled  <= 1'b0;
			r0_psl    <= 3'd0;
			r0_blk    <= 1'b0;
			r0_cube   <= 1'b0;
			r0_texf   <= 1'b0;
			r0_tbuf   <= 1'b0;
			r0_ycbcr422 <= 1'b0;
			r0_bw     <= 4'd1;
			r0_bh     <= 4'd1;
			r0_tbuf_off <= 36'd0;
			for (ki0 = 0; ki0 < NT; ki0 = ki0 + 1) begin
				r0_ti[ki0]    <= 16'd0;
				r0_tj[ki0]    <= 16'd0;
				r0_tj_m[ki0]  <= 16'd0;
				r0_tf[ki0]    <= 3'd0;
				r0_part[ki0]  <= 2'd0;
				r0_tb[ki0]    <= 1'b0;
				r0_bw_ti[ki0] <= 4'd1;
				r0_bh_tj[ki0] <= 4'd1;
			end
		end else if (en) begin
			r0_k      <= s0_k;
			r0_lbase  <= sB_lbase;
			r0_plane  <= sB_plane;
			r0_stride <= sB_stride;
			r0_wr     <= s0_wr_lin;
			r0_tw     <= s0_tw;
			r0_bm     <= s0_bm;
			r0_fuv    <= sB_fuv;
			r0_fw     <= sB_fw;
			r0_tiled  <= sB_tiled;
			r0_psl    <= sB_psl;
			r0_blk    <= sB_blk_r1;
			r0_cube   <= sB_cube;
			r0_texf   <= sB_texf;
			r0_tbuf   <= sB_tbuf;
			r0_ycbcr422 <= sB_ycbcr422_s[0];
			r0_bw     <= sB_bw;
			r0_bh     <= sB_bh;
			r0_tbuf_off <= sB_tbuf_off;
			for (ki0 = 0; ki0 < NT; ki0 = ki0 + 1) begin
				r0_ti[ki0]    <= ti_s0[ki0];
				r0_tj[ki0]    <= tj_s0[ki0];
				r0_tj_m[ki0]  <= tj_m_s0[ki0];
				r0_tf[ki0]    <= tf_s0[ki0];
				r0_part[ki0]  <= part_s0[ki0];
				r0_tb[ki0]    <= tb_s0[ki0];
				r0_bw_ti[ki0] <= sB_blk_r1 ? sB_bw : sB_tiled ? 4'd4 : sB_ycbcr422_s[0] ? 4'd2 : 4'd1;
				r0_bh_tj[ki0] <= sB_blk_r1 ? sB_bh : sB_tiled ? 4'd4 : 4'd1;
			end
		end
	end

	/* ========================================================================= */
	/* Stage 0D: 4-cycle ASTC block div/mod bank (ENABLE_ASTC != 0 && LAT >= 5)  */
	/*   Runs u_bdiv_tw (from rB2 -> rD[2] -> rD3_bm FF!) and per-slot           */
	/*   u_bdiv_ti / u_bdiv_tj (from r0 -> rD[3]) in parallel (+4 cycles).       */
	/* ========================================================================= */
	wire [15:0] s1_k;
	wire [31:0] s1_lbase, s1_plane, s1_stride;
	wire [16:0] s1_bm;
	wire [15:0] s1_fuv;
	wire [7:0]  s1_fw;
	wire        s1_tiled, s1_blk, s1_cube, s1_texf, s1_tbuf, s1_ycbcr422;
	wire [2:0]  s1_psl;
	wire [3:0]  s1_bw, s1_bh;
	wire [35:0] s1_tbuf_off;
	wire [15:0] s1_ti_arr [0:3], s1_tj_arr [0:3], s1_tj_m_arr [0:3];
	wire [15:0] s1_ti_div_arr [0:3];
	wire [3:0]  s1_ti_mod_arr [0:3], s1_tj_mod_arr [0:3];
	wire [2:0]  s1_tf_arr [0:3];
	wire [1:0]  s1_part_arr [0:3];
	wire        s1_tb_arr [0:3];

	genvar gbd;
	generate
	if (ENABLE_ASTC != 0 && LAT >= 5) begin : g_astc_pipe
		wire [15:0] d3_tw;
		wire [3:0]  d3_tw_rem_u;
		atg_tu_blkdiv #(.CEIL(1), .PIPELINED(1), .USE_EN(1)) u_bdiv_tw (
			.clk(clk), .rst_n(rst_n), .en(en), .v(rB2_wr_tw), .b(rB2_bw_tw), .q(d3_tw), .r(d3_tw_rem_u)
		);
		for (gbd = 0; gbd < NT; gbd = gbd + 1) begin : g_bdiv_slot
			atg_tu_blkdiv #(.CEIL(0), .PIPELINED(1), .USE_EN(1)) u_bdiv_ti (
				.clk(clk), .rst_n(rst_n), .en(en), .v(r0_ti[gbd]), .b(r0_bw_ti[gbd]),
				.q(s1_ti_div_arr[gbd]), .r(s1_ti_mod_arr[gbd])
			);
			atg_tu_blkdiv #(.CEIL(0), .PIPELINED(1), .USE_EN(1)) u_bdiv_tj (
				.clk(clk), .rst_n(rst_n), .en(en), .v(r0_tj[gbd]), .b(r0_bh_tj[gbd]),
				.q(s1_tj_m_arr[gbd]), .r(s1_tj_mod_arr[gbd])
			);
		end
		for (gbd = NT; gbd < 4; gbd = gbd + 1) begin : g_bdiv_slot_off
			assign s1_ti_div_arr[gbd] = 16'd0;
			assign s1_ti_mod_arr[gbd] = 4'd0;
			assign s1_tj_m_arr[gbd]   = 16'd0;
			assign s1_tj_mod_arr[gbd] = 4'd0;
		end

		(* extract_reset = "no" *) reg [15:0] rD_k [0:3];
		(* extract_reset = "no" *) reg [31:0] rD_lbase [0:3], rD_plane [0:3], rD_stride [0:3];
		(* extract_reset = "no" *) reg [16:0] rD_wr [0:2];
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [3:0] rD_tb_bm [0:2];
		(* extract_reset = "no" *) reg [16:0] rD3_bm;
		(* extract_reset = "no" *) reg [15:0] rD_fuv [0:3];
		(* extract_reset = "no" *) reg [7:0]  rD_fw [0:3];
		(* extract_reset = "no" *) reg [3:0]  rD_tiled, rD_blk, rD_cube, rD_texf, rD_tbuf, rD_ycbcr422;
		(* extract_reset = "no" *) reg [2:0]  rD_psl [0:3];
		(* extract_reset = "no" *) reg [3:0]  rD_bw [0:3], rD_bh [0:3];
		(* extract_reset = "no" *) reg [35:0] rD_tbuf_off [0:3];
		(* extract_reset = "no" *) reg [15:0] rD_ti [0:3][0:3];
		(* extract_reset = "no" *) reg [15:0] rD_tj [0:3][0:3];
		(* extract_reset = "no" *) reg [2:0]  rD_tf [0:3][0:3];
		(* extract_reset = "no" *) reg [1:0]  rD_part [0:3][0:3];
		(* extract_reset = "no" *) reg [3:0]  rD_tb [0:3];
		integer kd, ks;
		always @(posedge clk) begin
			if (en) begin
				rD_k[0]        <= r0_k;        rD_lbase[0]  <= r0_lbase;
				rD_plane[0]    <= r0_plane;    rD_stride[0] <= r0_stride;
				rD_wr[0]       <= r0_wr;       rD_tb_bm[0]  <= {4{r0_tiled || r0_blk}};
				rD_fuv[0]      <= r0_fuv;      rD_fw[0]     <= r0_fw;
				rD_tiled[0]    <= r0_tiled;    rD_blk[0]    <= r0_blk;
				rD_cube[0]     <= r0_cube;     rD_texf[0]   <= r0_texf;
				rD_tbuf[0]     <= r0_tbuf;     rD_ycbcr422[0] <= r0_ycbcr422;
				rD_psl[0]      <= r0_psl;      rD_bw[0]     <= r0_bw;      rD_bh[0] <= r0_bh;
				rD_tbuf_off[0] <= r0_tbuf_off;
				for (ks = 0; ks < NT; ks = ks + 1) begin
					rD_ti[0][ks]   <= r0_ti[ks];
					rD_tj[0][ks]   <= r0_tj[ks];
					rD_tf[0][ks]   <= r0_tf[ks];
					rD_part[0][ks] <= r0_part[ks];
					rD_tb[0][ks]   <= r0_tb[ks];
				end
				for (kd = 1; kd < 3; kd = kd + 1) begin
					rD_wr[kd]    <= rD_wr[kd-1];
					rD_tb_bm[kd] <= rD_tb_bm[kd-1];
				end
				rD3_bm[3:0]   <= rD_tb_bm[2][0] ? d3_tw[3:0]          : rD_wr[2][3:0];
				rD3_bm[7:4]   <= rD_tb_bm[2][1] ? d3_tw[7:4]          : rD_wr[2][7:4];
				rD3_bm[11:8]  <= rD_tb_bm[2][2] ? d3_tw[11:8]         : rD_wr[2][11:8];
				rD3_bm[16:12] <= rD_tb_bm[2][3] ? {1'b0, d3_tw[15:12]}: rD_wr[2][16:12];
				for (kd = 1; kd < 4; kd = kd + 1) begin
					rD_k[kd]        <= rD_k[kd-1];        rD_lbase[kd]  <= rD_lbase[kd-1];
					rD_plane[kd]    <= rD_plane[kd-1];    rD_stride[kd] <= rD_stride[kd-1];
					rD_fuv[kd]      <= rD_fuv[kd-1];      rD_fw[kd]     <= rD_fw[kd-1];
					rD_tiled[kd]    <= rD_tiled[kd-1];    rD_blk[kd]    <= rD_blk[kd-1];
					rD_cube[kd]     <= rD_cube[kd-1];     rD_texf[kd]   <= rD_texf[kd-1];
					rD_tbuf[kd]     <= rD_tbuf[kd-1];     rD_ycbcr422[kd] <= rD_ycbcr422[kd-1];
					rD_psl[kd]      <= rD_psl[kd-1];      rD_bw[kd]     <= rD_bw[kd-1]; rD_bh[kd] <= rD_bh[kd-1];
					rD_tbuf_off[kd] <= rD_tbuf_off[kd-1];
					for (ks = 0; ks < NT; ks = ks + 1) begin
						rD_ti[kd][ks]   <= rD_ti[kd-1][ks];
						rD_tj[kd][ks]   <= rD_tj[kd-1][ks];
						rD_tf[kd][ks]   <= rD_tf[kd-1][ks];
						rD_part[kd][ks] <= rD_part[kd-1][ks];
						rD_tb[kd][ks]   <= rD_tb[kd-1][ks];
					end
				end
			end
		end

		assign s1_k        = rD_k[3];
		assign s1_lbase    = rD_lbase[3];
		assign s1_plane    = rD_plane[3];
		assign s1_stride   = rD_stride[3];
		assign s1_bm       = rD3_bm;
		assign s1_fuv      = rD_fuv[3];
		assign s1_fw       = rD_fw[3];
		assign s1_tiled    = rD_tiled[3];
		assign s1_psl      = rD_psl[3];
		assign s1_blk      = rD_blk[3];
		assign s1_cube     = rD_cube[3];
		assign s1_texf     = rD_texf[3];
		assign s1_tbuf     = rD_tbuf[3];
		assign s1_ycbcr422 = rD_ycbcr422[3];
		assign s1_bw       = rD_bw[3];
		assign s1_bh       = rD_bh[3];
		assign s1_tbuf_off = rD_tbuf_off[3];
		for (gbd = 0; gbd < NT; gbd = gbd + 1) begin : g_rd_out
			assign s1_ti_arr[gbd]   = rD_ti[3][gbd];
			assign s1_tj_arr[gbd]   = rD_tj[3][gbd];
			assign s1_tf_arr[gbd]   = rD_tf[3][gbd];
			assign s1_part_arr[gbd] = rD_part[3][gbd];
			assign s1_tb_arr[gbd]   = rD_tb[3][gbd];
		end
		for (gbd = NT; gbd < 4; gbd = gbd + 1) begin : g_rd_out_off
			assign s1_ti_arr[gbd]   = 16'd0;
			assign s1_tj_arr[gbd]   = 16'd0;
			assign s1_tf_arr[gbd]   = 3'd0;
			assign s1_part_arr[gbd] = 2'd0;
			assign s1_tb_arr[gbd]   = 1'b0;
		end
		wire unused_d3_tw_r = &{1'b0, d3_tw_rem_u, r0_tw, r0_bm, r0_tj_m[0], r0_tj_m[1], r0_tj_m[2], r0_tj_m[3]};
	end else begin : g_no_astc_pipe
		assign s1_k        = (LAT >= 1) ? r0_k        : s0_k;
		assign s1_lbase    = (LAT >= 1) ? r0_lbase    : sB_lbase;
		assign s1_plane    = (LAT >= 1) ? r0_plane    : sB_plane;
		assign s1_stride   = (LAT >= 1) ? r0_stride   : sB_stride;
		assign s1_bm       = (LAT >= 1) ? r0_bm       : s0_bm;
		assign s1_fuv      = (LAT >= 1) ? r0_fuv      : sB_fuv;
		assign s1_fw       = (LAT >= 1) ? r0_fw       : sB_fw;
		assign s1_tiled    = (LAT >= 1) ? r0_tiled    : sB_tiled;
		assign s1_psl      = (LAT >= 1) ? r0_psl      : sB_psl;
		assign s1_blk      = (LAT >= 1) ? r0_blk      : sB_blk;
		assign s1_cube     = (LAT >= 1) ? r0_cube     : sB_cube;
		assign s1_texf     = (LAT >= 1) ? r0_texf     : sB_texf;
		assign s1_tbuf     = (LAT >= 1) ? r0_tbuf     : sB_tbuf;
		assign s1_ycbcr422 = (LAT >= 1) ? r0_ycbcr422 : sB_ycbcr422_s[0];
		assign s1_bw       = (LAT >= 1) ? r0_bw       : sB_bw;
		assign s1_bh       = (LAT >= 1) ? r0_bh       : sB_bh;
		assign s1_tbuf_off = (LAT >= 1) ? r0_tbuf_off : sB_tbuf_off;
		for (gbd = 0; gbd < 4; gbd = gbd + 1) begin : g_no_rd_out
			assign s1_ti_arr[gbd]     = (LAT >= 1) ? r0_ti[gbd]   : ti_s0[gbd];
			assign s1_tj_arr[gbd]     = (LAT >= 1) ? r0_tj[gbd]   : tj_s0[gbd];
			assign s1_tj_m_arr[gbd]   = (LAT >= 1) ? r0_tj_m[gbd] : tj_m_s0[gbd];
			assign s1_ti_div_arr[gbd] = 16'd0;
			assign s1_ti_mod_arr[gbd] = 4'd0;
			assign s1_tj_mod_arr[gbd] = 4'd0;
			assign s1_tf_arr[gbd]     = (LAT >= 1) ? r0_tf[gbd]   : tf_s0[gbd];
			assign s1_part_arr[gbd]   = (LAT >= 1) ? r0_part[gbd] : part_s0[gbd];
			assign s1_tb_arr[gbd]     = (LAT >= 1) ? r0_tb[gbd]   : tb_s0[gbd];
		end
		wire unused_b2_tw = &{1'b0, rB2_wr_tw, rB2_bw_tw, r0_wr, r0_tw,
			r0_bw_ti[0], r0_bw_ti[1], r0_bw_ti[2], r0_bw_ti[3],
			r0_bh_tj[0], r0_bh_tj[1], r0_bh_tj[2], r0_bh_tj[3]};
	end
	endgenerate

	/* ========================================================================= */
	/* Stage 1: Address calculation & multipliers                                */
	/* ========================================================================= */

	/* Stage 1A: Multipliers */
	wire [47:0] kp;
	localparam KP_LAT = (LAT >= 5) ? 3 : (LAT >= 3) ? 2 : 0;
	wire kp_clk = (LAT >= 3) ? clk : 1'b0;
	generate
	if (ENABLE_3D_CUBE) begin : g_kp
		am_mul #(.AW(32), .BW(16), .LAT(KP_LAT)) u_kp (.clk(kp_clk), .en(en), .a(s1_plane), .b(s1_k), .p(kp));
	end else begin : g_no_kp
		assign kp = 48'd0;
	end
	endgenerate

	wire [34:0] fs_comb [0:3];
	wire [32:0] m_comb [0:3];
	localparam M_LAT = (LAT >= 5) ? 3 : (LAT >= 3) ? 2 : 0;
	wire m_clk = (LAT >= 3) ? clk : 1'b0;
	genvar gt1;
	generate
	if (ENABLE_3D_CUBE) begin : g_s1a_cube
		for (gt1 = 0; gt1 < NT; gt1 = gt1 + 1) begin : g_s1a
			wire [15:0] s1_tj_mw = s1_tj_m_arr[gt1];
			wire [2:0]  s1_tf_w  = s1_tf_arr[gt1];
			am_mul #(.AW(32), .BW(3), .LAT(M_LAT)) u_fs (.clk(m_clk), .en(en), .a(s1_stride), .b(s1_tf_w), .p(fs_comb[gt1]));
			am_mul #(.AW(16), .BW(17), .LAT(M_LAT)) u_m (.clk(m_clk), .en(en), .a(s1_tj_mw),
				.b(s1_bm), .p(m_comb[gt1]));
		end
		for (gt1 = NT; gt1 < 4; gt1 = gt1 + 1) begin : g_s1a_off
			assign fs_comb[gt1] = 35'd0;
			assign m_comb[gt1] = 33'd0;
		end
	end else if (ONE_TAP != 0) begin : g_s1a_one
		/* One slot: the row of slot 0 alone. */
		assign fs_comb[0] = 35'd0;
		assign fs_comb[1] = 35'd0;
		assign fs_comb[2] = 35'd0;
		assign fs_comb[3] = 35'd0;
		wire [15:0] s1_tj_mrow0 = s1_tj_m_arr[0];
		am_mul #(.AW(16), .BW(17), .LAT(M_LAT)) u_m0 (.clk(m_clk), .en(en), .a(s1_tj_mrow0),
			.b(s1_bm), .p(m_comb[0]));
		assign m_comb[1] = 33'd0;
		assign m_comb[2] = 33'd0;
		assign m_comb[3] = 33'd0;
	end else begin : g_s1a_2d
		assign fs_comb[0] = 35'd0;
		assign fs_comb[1] = 35'd0;
		assign fs_comb[2] = 35'd0;
		assign fs_comb[3] = 35'd0;
		wire [15:0] s1_tj_mrow0 = s1_tj_m_arr[0];
		wire [15:0] s1_tj_mrow1 = s1_tj_m_arr[2];
		wire [32:0] m_comb_row0, m_comb_row1;
		am_mul #(.AW(16), .BW(17), .LAT(M_LAT)) u_m0 (.clk(m_clk), .en(en), .a(s1_tj_mrow0),
			.b(s1_bm), .p(m_comb_row0));
		am_mul #(.AW(16), .BW(17), .LAT(M_LAT)) u_m1 (.clk(m_clk), .en(en), .a(s1_tj_mrow1),
			.b(s1_bm), .p(m_comb_row1));
		assign m_comb[0] = m_comb_row0;
		assign m_comb[1] = m_comb_row0;
		assign m_comb[2] = m_comb_row1;
		assign m_comb[3] = m_comb_row1;
	end
	endgenerate

	/* Stage 1A -> Stage 1B Pipeline Registers (when LAT >= 3) */
	(* shreg_extract = "no", srl_style = "register", max_fanout = 12 *) reg [31:0] r1_lbase, r1b_lbase, r1c_lbase;
	(* shreg_extract = "no", srl_style = "register", max_fanout = 12 *) reg [15:0] r1_ti [0:3], r1b_ti [0:3], r1c_ti [0:3], r1c_ti_off [0:3];
	(* shreg_extract = "no", srl_style = "register", max_fanout = 12 *) reg [15:0] r1_ti_div [0:3], r1b_ti_div [0:3];
	(* shreg_extract = "no", srl_style = "register", max_fanout = 12 *) reg [3:0]  r1_ti_mod [0:3], r1b_ti_mod [0:3], r1c_ti_mod [0:3];
	(* shreg_extract = "no", srl_style = "register", max_fanout = 12 *) reg [3:0]  r1_tj_mod [0:3], r1b_tj_mod [0:3], r1c_tj_mod [0:3];
	(* shreg_extract = "no", srl_style = "register", max_fanout = 12 *) reg [15:0] r1_tj [0:3], r1b_tj [0:3], r1c_tj [0:3];
	(* shreg_extract = "no", srl_style = "register", max_fanout = 12 *) reg [1:0]  r1_part [0:3], r1b_part [0:3], r1c_part [0:3];
	(* shreg_extract = "no", srl_style = "register", max_fanout = 12 *) reg        r1_tb [0:3], r1b_tb [0:3], r1c_tb [0:3];
	reg        r1_tiled;
	(* keep = "true", dont_touch = "true" *)
	reg [1:0]  r1b_tiled;
	reg        r1_blk;
	(* keep = "true", dont_touch = "true" *)
	reg [1:0]  r1b_blk;
	(* keep = "true", dont_touch = "true" *)
	reg [15:0] r1c_tiled_s, r1c_blk_s;
	(* keep = "true", dont_touch = "true" *)
	reg [1:0]  r1c_tiled_d, r1c_blk_d;
	(* keep = "true", dont_touch = "true" *)
	reg [3:0]  r1_tb_s0;
	(* keep = "true", dont_touch = "true" *)
	reg [7:0]  r1b_tb_s0;
	(* keep = "true", dont_touch = "true" *)
	reg [3:0]  r1b_ycc_s;
	reg        r1_cube, r1b_cube, r1c_cube;
	reg        r1_texf, r1b_texf, r1c_texf;
	reg        r1_tbuf, r1b_tbuf, r1c_tbuf;
	reg        r1_ycbcr422, r1b_ycbcr422, r1c_ycbcr422;
	reg [3:0]  r1_bw, r1b_bw, r1c_bw;
	reg [3:0]  r1_bh, r1b_bh, r1c_bh;
	reg [35:0] r1_tbuf_off, r1b_tbuf_off, r1c_tbuf_off;
	reg [2:0]  r1_psl, r1b_psl, r1c_psl;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] r1_fuv, r1b_fuv, r1c_fuv;
	reg [7:0]  r1_fw, r1b_fw, r1c_fw;

	wire [15:0] r1c_ti_off_next [0:3];
	genvar g_r1c;
	generate
	for (g_r1c = 0; g_r1c < NT; g_r1c = g_r1c + 1) begin : g_r1c_ti_off
		if (ENABLE_ASTC != 0 && LAT >= 5) begin : g_r1c_astc
			assign r1c_ti_off_next[g_r1c] = r1b_ti_div[g_r1c];
		end else begin : g_r1c_std
			wire [15:0] ti_def_off = {
				r1b_tb_s0[4 + g_r1c] ? {2'b00, r1b_ti[g_r1c][15:10]} : r1b_ti[g_r1c][15:8],
				r1b_tb_s0[g_r1c]     ? r1b_ti[g_r1c][9:2]           : r1b_ti[g_r1c][7:0]
			};
			assign r1c_ti_off_next[g_r1c] =
				(ENABLE_SAMPLER_YCBCR != 0 && r1b_ycc_s[g_r1c]) ? {1'b0, r1b_ti[g_r1c][15:1]} : ti_def_off;
		end
	end
	for (g_r1c = NT; g_r1c < 4; g_r1c = g_r1c + 1) begin : g_r1c_ti_off_z
		assign r1c_ti_off_next[g_r1c] = 16'd0;
	end
	endgenerate

	integer ki1;
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			r1_lbase  <= 32'd0; r1b_lbase <= 32'd0; r1c_lbase <= 32'd0;
			r1_tiled  <= 1'b0;  r1b_tiled <= 2'd0;  r1c_tiled_s <= 16'd0; r1c_tiled_d <= 2'd0;
			r1_blk    <= 1'b0;  r1b_blk   <= 2'd0;  r1c_blk_s   <= 16'd0; r1c_blk_d   <= 2'd0;
			r1_tb_s0  <= 4'd0;  r1b_tb_s0 <= 8'd0;  r1b_ycc_s   <= 4'd0;
			r1_cube   <= 1'b0;  r1b_cube  <= 1'b0;  r1c_cube  <= 1'b0;
			r1_texf   <= 1'b0;  r1b_texf  <= 1'b0;  r1c_texf  <= 1'b0;
			r1_tbuf   <= 1'b0;  r1b_tbuf  <= 1'b0;  r1c_tbuf  <= 1'b0;
			r1_ycbcr422 <= 1'b0; r1b_ycbcr422 <= 1'b0; r1c_ycbcr422 <= 1'b0;
			r1_bw     <= 4'd1;  r1b_bw    <= 4'd1;  r1c_bw    <= 4'd1;
			r1_bh     <= 4'd1;  r1b_bh    <= 4'd1;  r1c_bh    <= 4'd1;
			r1_tbuf_off <= 36'd0; r1b_tbuf_off <= 36'd0; r1c_tbuf_off <= 36'd0;
			r1_psl    <= 3'd0;  r1b_psl   <= 3'd0;  r1c_psl   <= 3'd0;
			r1_fuv    <= 16'd0; r1b_fuv   <= 16'd0; r1c_fuv   <= 16'd0;
			r1_fw     <= 8'd0;  r1b_fw    <= 8'd0;  r1c_fw    <= 8'd0;
			for (ki1 = 0; ki1 < NT; ki1 = ki1 + 1) begin
				r1_ti[ki1]     <= 16'd0; r1b_ti[ki1]     <= 16'd0; r1c_ti[ki1]   <= 16'd0; r1c_ti_off[ki1] <= 16'd0;
				r1_ti_div[ki1] <= 16'd0; r1b_ti_div[ki1] <= 16'd0;
				r1_ti_mod[ki1] <= 4'd0;  r1b_ti_mod[ki1] <= 4'd0;  r1c_ti_mod[ki1] <= 4'd0;
				r1_tj_mod[ki1] <= 4'd0;  r1b_tj_mod[ki1] <= 4'd0;  r1c_tj_mod[ki1] <= 4'd0;
				r1_tj[ki1]     <= 16'd0; r1b_tj[ki1]     <= 16'd0; r1c_tj[ki1]   <= 16'd0;
				r1_part[ki1]   <= 2'd0;  r1b_part[ki1]   <= 2'd0;  r1c_part[ki1] <= 2'd0;
				r1_tb[ki1]     <= 1'b0;  r1b_tb[ki1]     <= 1'b0;  r1c_tb[ki1]   <= 1'b0;
			end
		end else if (en) begin
			r1_lbase  <= s1_lbase;  r1b_lbase <= r1_lbase;  r1c_lbase <= r1b_lbase;
			r1_tiled  <= s1_tiled;  r1b_tiled <= {2{r1_tiled}};  r1c_tiled_s <= {16{r1b_tiled[0]}}; r1c_tiled_d <= {2{r1b_tiled[1]}};
			r1_blk    <= s1_blk;    r1b_blk   <= {2{r1_blk}};    r1c_blk_s   <= {16{r1b_blk[0]}};   r1c_blk_d   <= {2{r1b_blk[1]}};
			r1_tb_s0  <= {4{s1_tiled || s1_blk}}; r1b_tb_s0 <= {r1_tb_s0, r1_tb_s0};
			r1b_ycc_s <= {4{r1_ycbcr422}};
			r1_cube   <= s1_cube;   r1b_cube  <= r1_cube;   r1c_cube  <= r1b_cube;
			r1_texf   <= s1_texf;   r1b_texf  <= r1_texf;   r1c_texf  <= r1b_texf;
			r1_tbuf   <= s1_tbuf;   r1b_tbuf  <= r1_tbuf;   r1c_tbuf  <= r1b_tbuf;
			r1_ycbcr422 <= s1_ycbcr422; r1b_ycbcr422 <= r1_ycbcr422; r1c_ycbcr422 <= r1b_ycbcr422;
			r1_bw     <= s1_bw;     r1b_bw    <= r1_bw;     r1c_bw    <= r1b_bw;
			r1_bh     <= s1_bh;     r1b_bh    <= r1_bh;     r1c_bh    <= r1b_bh;
			r1_tbuf_off <= s1_tbuf_off; r1b_tbuf_off <= r1_tbuf_off; r1c_tbuf_off <= r1b_tbuf_off;
			r1_psl    <= s1_psl;    r1b_psl   <= r1_psl;    r1c_psl   <= r1b_psl;
			r1_fuv    <= s1_fuv;    r1b_fuv   <= r1_fuv;    r1c_fuv   <= r1b_fuv;
			r1_fw     <= s1_fw;     r1b_fw    <= r1_fw;     r1c_fw    <= r1b_fw;
			for (ki1 = 0; ki1 < NT; ki1 = ki1 + 1) begin
				r1_ti[ki1]      <= s1_ti_arr[ki1];
				r1b_ti[ki1]     <= r1_ti[ki1];
				r1c_ti[ki1]     <= r1b_ti[ki1];
				r1_ti_div[ki1]  <= s1_ti_div_arr[ki1];
				r1b_ti_div[ki1] <= r1_ti_div[ki1];
				r1c_ti_off[ki1] <= r1c_ti_off_next[ki1];
				r1_ti_mod[ki1]  <= s1_ti_mod_arr[ki1];
				r1b_ti_mod[ki1] <= r1_ti_mod[ki1];
				r1c_ti_mod[ki1] <= r1b_ti_mod[ki1];
				r1_tj_mod[ki1]  <= s1_tj_mod_arr[ki1];
				r1b_tj_mod[ki1] <= r1_tj_mod[ki1];
				r1c_tj_mod[ki1] <= r1b_tj_mod[ki1];
				r1_tj[ki1]      <= s1_tj_arr[ki1];
				r1b_tj[ki1]     <= r1_tj[ki1];
				r1c_tj[ki1]     <= r1b_tj[ki1];
				r1_part[ki1]    <= s1_part_arr[ki1];
				r1b_part[ki1]   <= r1_part[ki1];
				r1c_part[ki1]   <= r1b_part[ki1];
				r1_tb[ki1]      <= s1_tb_arr[ki1];
				r1b_tb[ki1]     <= r1_tb[ki1];
				r1c_tb[ki1]     <= r1b_tb[ki1];
			end
		end
	end

	wire [31:0] s1b_kp    = kp[31:0];
	wire [31:0] s1b_lbase = (LAT >= 5) ? r1c_lbase : (LAT >= 3) ? r1b_lbase : s1_lbase;
	wire [31:0] s1b_lbk_comb;
	generate
	if (ENABLE_3D_CUBE) begin : g_lbk
		am_add #(.W(32)) u_lbk (.a(s1b_lbase), .b(s1b_kp), .ci(1'b0), .s(s1b_lbk_comb), .co(carry_unused[13]));
	end else begin : g_no_lbk
		assign s1b_lbk_comb = s1b_lbase;
		assign carry_unused[13] = 1'b0;
	end
	endgenerate
	wire        s1b_tiled = (LAT >= 5) ? r1c_tiled_d[0] : (LAT >= 3) ? r1b_tiled[0] : s1_tiled;
	wire        s1b_blk   = (LAT >= 5) ? r1c_blk_d[0]   : (LAT >= 3) ? r1b_blk[0]   : s1_blk;
	wire        s1b_tiled_cf = (LAT >= 5) ? r1c_tiled_d[1] : (LAT >= 3) ? r1b_tiled[1] : s1_tiled;
	wire        s1b_blk_cf   = (LAT >= 5) ? r1c_blk_d[1]   : (LAT >= 3) ? r1b_blk[1]   : s1_blk;
	wire        s1b_cube  = (LAT >= 5) ? r1c_cube  : (LAT >= 3) ? r1b_cube  : s1_cube;
	wire        s1b_texf  = (LAT >= 5) ? r1c_texf  : (LAT >= 3) ? r1b_texf  : s1_texf;
	wire        s1b_tbuf  = (LAT >= 5) ? r1c_tbuf  : (LAT >= 3) ? r1b_tbuf  : s1_tbuf;
	wire        s1b_ycbcr422 = (LAT >= 5) ? r1c_ycbcr422 : (LAT >= 3) ? r1b_ycbcr422 : s1_ycbcr422;
	wire [3:0]  s1b_bw    = (LAT >= 5) ? r1c_bw    : (LAT >= 3) ? r1b_bw    : s1_bw;
	wire [3:0]  s1b_bh    = (LAT >= 5) ? r1c_bh    : (LAT >= 3) ? r1b_bh    : s1_bh;
	wire [35:0] s1b_tbuf_off = (LAT >= 5) ? r1c_tbuf_off : (LAT >= 3) ? r1b_tbuf_off : s1_tbuf_off;
	wire [2:0]  s1b_psl   = (LAT >= 5) ? r1c_psl   : (LAT >= 3) ? r1b_psl   : s1_psl;
	wire [15:0] s1b_fuv   = (LAT >= 5) ? r1c_fuv   : (LAT >= 3) ? r1b_fuv   : s1_fuv;
	wire [7:0]  s1b_fw    = (LAT >= 5) ? r1c_fw    : (LAT >= 3) ? r1b_fw    : s1_fw;

	/* Stage 1B: Offset & Base Adders */
	wire [31:0] s1_comb [0:3];
	wire [3:0]  cu_t1;
	genvar gt_s1;
	generate
	for (gt_s1 = 0; gt_s1 < NT; gt_s1 = gt_s1 + 1) begin : g_slot_1b_s1
		wire [31:0] m_in  = m_comb[gt_s1][31:0];
		wire [15:0] ti_in = (LAT >= 5) ? r1c_ti[gt_s1] : (LAT >= 3) ? r1b_ti[gt_s1] : s1_ti_arr[gt_s1];
		(* keep = "true" *) wire tb_in_lo = ((LAT >= 5) ? r1c_tiled_s[gt_s1*2]     : (LAT >= 3) ? r1b_tiled[0] : s1_tiled) ||
		                                 ((LAT >= 5) ? r1c_blk_s[gt_s1*2]       : (LAT >= 3) ? r1b_blk[0]   : s1_blk);
		(* keep = "true" *) wire tb_in_hi = ((LAT >= 5) ? r1c_tiled_s[gt_s1*2 + 1] : (LAT >= 3) ? r1b_tiled[1] : s1_tiled) ||
		                                 ((LAT >= 5) ? r1c_blk_s[gt_s1*2 + 1]   : (LAT >= 3) ? r1b_blk[1]   : s1_blk);
		wire [15:0] ti_off_non5;
		if (ENABLE_ASTC != 0 && LAT < 5) begin : g_ti_div_c
			wire [15:0] ti_dc;
			wire [3:0]  ti_rc;
			atg_tu_blkdiv #(.CEIL(0), .PIPELINED(0), .USE_EN(0)) u_tid_c (
				.clk(1'b0), .rst_n(1'b1), .en(1'b1), .v(ti_in), .b(s1b_bw), .q(ti_dc), .r(ti_rc)
			);
			assign ti_off_non5 = s1b_blk ? ti_dc :
			                     (ENABLE_SAMPLER_YCBCR != 0 && s1b_ycbcr422) ? {1'b0, ti_in[15:1]} :
			                     {tb_in_hi ? {2'b00, ti_in[15:10]} : ti_in[15:8], tb_in_lo ? ti_in[9:2] : ti_in[7:0]};
			wire unused_ti_rc = &{1'b0, ti_rc};
		end else begin : g_ti_div_n
			assign ti_off_non5 = (ENABLE_SAMPLER_YCBCR != 0 && !s1b_blk && s1b_ycbcr422) ? {1'b0, ti_in[15:1]} :
			                     {tb_in_hi ? {2'b00, ti_in[15:10]} : ti_in[15:8], tb_in_lo ? ti_in[9:2] : ti_in[7:0]};
		end
		wire [31:0] ti_off_w = (LAT >= 5) ? {16'd0, r1c_ti_off[gt_s1]} : {16'd0, ti_off_non5};
		am_add #(.W(32)) u_s1 (.a(m_in), .b(ti_off_w), .ci(1'b0), .s(s1_comb[gt_s1]),
			.co(cu_t1[gt_s1]));
	end
	for (gt_s1 = NT; gt_s1 < 4; gt_s1 = gt_s1 + 1) begin : g_slot_1b_s1_off
		assign s1_comb[gt_s1] = 32'd0;
		assign cu_t1[gt_s1] = 1'b0;
	end
	endgenerate

	/* Stage 1C -> Stage 1D Pipeline Registers (when LAT >= 5, separating u_lbk/u_s1 from u_a1/u_sh) */
	(* shreg_extract = "no", srl_style = "register", max_fanout = 12 *) reg [31:0] r1d_lbk;
	(* shreg_extract = "no", srl_style = "register", max_fanout = 12 *) reg [31:0] r1d_s1 [0:3];
	(* shreg_extract = "no", srl_style = "register", max_fanout = 12 *) reg [31:0] r1d_fs [0:3];
	(* shreg_extract = "no", srl_style = "register", max_fanout = 12 *) reg [15:0] r1d_ti [0:3], r1d_tj [0:3];
	(* shreg_extract = "no", srl_style = "register", max_fanout = 12 *) reg [3:0]  r1d_ti_mod [0:3], r1d_tj_mod [0:3];
	(* shreg_extract = "no", srl_style = "register", max_fanout = 12 *) reg [1:0]  r1d_part [0:3];
	(* shreg_extract = "no", srl_style = "register", max_fanout = 12 *) reg        r1d_tb [0:3];
	(* keep = "true", dont_touch = "true" *)
	reg [15:0] r1d_tiled_s, r1d_blk_s, r1d_psl_is1_s, r1d_cf_s, r1d_tbuf_s;
	(* keep = "true", dont_touch = "true" *)
	reg        r1d_blk_r2;
	reg        r1d_cube, r1d_texf, r1d_tbuf, r1d_ycbcr422;
	reg [3:0]  r1d_bw, r1d_bh;
	reg [35:0] r1d_tbuf_off;
	(* max_fanout = 16 *) reg [2:0]  r1d_psl [0:3];
	reg [15:0] r1d_fuv;
	reg [7:0]  r1d_fw;
	integer ki1d;
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			r1d_lbk       <= 32'd0;
			r1d_tiled_s   <= 16'd0;
			r1d_blk_s     <= 16'd0;
			r1d_psl_is1_s <= 16'd0;
			r1d_cf_s      <= 16'd0;
			r1d_tbuf_s    <= 16'd0;
			r1d_blk_r2    <= 1'b0;
			r1d_cube      <= 1'b0;
			r1d_texf      <= 1'b0;
			r1d_tbuf      <= 1'b0;
			r1d_ycbcr422  <= 1'b0;
			r1d_bw        <= 4'd1;
			r1d_bh        <= 4'd1;
			r1d_tbuf_off  <= 36'd0;
			r1d_fuv       <= 16'd0;
			r1d_fw        <= 8'd0;
			for (ki1d = 0; ki1d < NT; ki1d = ki1d + 1) begin
				r1d_psl[ki1d]    <= 3'd0;
				r1d_s1[ki1d]     <= 32'd0;
				r1d_fs[ki1d]     <= 32'd0;
				r1d_ti[ki1d]     <= 16'd0;
				r1d_tj[ki1d]     <= 16'd0;
				r1d_ti_mod[ki1d] <= 4'd0;
				r1d_tj_mod[ki1d] <= 4'd0;
				r1d_part[ki1d]   <= 2'd0;
				r1d_tb[ki1d]     <= 1'b0;
			end
		end else if (en) begin
			r1d_lbk       <= s1b_lbk_comb;
			r1d_tiled_s   <= {16{s1b_tiled_cf}};
			r1d_blk_s     <= {16{s1b_blk_cf}};
			r1d_psl_is1_s <= {16{s1b_psl == 3'd1}};
			r1d_cf_s      <= {16{s1b_cube && !s1b_texf}};
			r1d_tbuf_s    <= {16{s1b_tbuf}};
			r1d_blk_r2    <= s1b_blk;
			r1d_cube      <= s1b_cube;
			r1d_texf      <= s1b_texf;
			r1d_tbuf      <= s1b_tbuf;
			r1d_ycbcr422  <= s1b_ycbcr422;
			r1d_bw        <= s1b_bw;
			r1d_bh        <= s1b_bh;
			r1d_tbuf_off  <= s1b_tbuf_off;
			r1d_fuv       <= s1b_fuv;
			r1d_fw        <= s1b_fw;
			for (ki1d = 0; ki1d < NT; ki1d = ki1d + 1) begin
				r1d_psl[ki1d]    <= s1b_psl;
				r1d_s1[ki1d]     <= s1_comb[ki1d];
				r1d_fs[ki1d]     <= fs_comb[ki1d][31:0];
				r1d_ti[ki1d]     <= (LAT >= 5) ? r1c_ti[ki1d]     : (LAT >= 3) ? r1b_ti[ki1d]     : s1_ti_arr[ki1d];
				r1d_tj[ki1d]     <= (LAT >= 5) ? r1c_tj[ki1d]     : (LAT >= 3) ? r1b_tj[ki1d]     : s1_tj_arr[ki1d];
				r1d_ti_mod[ki1d] <= (LAT >= 5) ? r1c_ti_mod[ki1d] : (LAT >= 3) ? r1b_ti_mod[ki1d] : s1_ti_mod_arr[ki1d];
				r1d_tj_mod[ki1d] <= (LAT >= 5) ? r1c_tj_mod[ki1d] : (LAT >= 3) ? r1b_tj_mod[ki1d] : s1_tj_mod_arr[ki1d];
				r1d_part[ki1d]   <= (LAT >= 5) ? r1c_part[ki1d]   : (LAT >= 3) ? r1b_part[ki1d]   : s1_part_arr[ki1d];
				r1d_tb[ki1d]     <= (LAT >= 5) ? r1c_tb[ki1d]     : (LAT >= 3) ? r1b_tb[ki1d]     : s1_tb_arr[ki1d];
			end
		end
	end

	wire [31:0] s1d_lbk   = (LAT >= 5) ? r1d_lbk   : s1b_lbk_comb;
	wire        s1d_cube  = (LAT >= 5) ? r1d_cube  : s1b_cube;
	wire        s1d_texf  = (LAT >= 5) ? r1d_texf  : s1b_texf;
	wire        s1d_tbuf  = (LAT >= 5) ? r1d_tbuf  : s1b_tbuf;
	wire        s1d_ycbcr422 = (LAT >= 5) ? r1d_ycbcr422 : s1b_ycbcr422;
	wire        s1d_blk   = (LAT >= 5) ? r1d_blk_r2 : s1b_blk;
	wire [3:0]  s1d_bw    = (LAT >= 5) ? r1d_bw    : s1b_bw;
	wire [3:0]  s1d_bh    = (LAT >= 5) ? r1d_bh    : s1b_bh;
	wire [35:0] s1d_tbuf_off = (LAT >= 5) ? r1d_tbuf_off : s1b_tbuf_off;
	wire [15:0] s1d_fuv   = (LAT >= 5) ? r1d_fuv   : s1b_fuv;
	wire [7:0]  s1d_fw    = (LAT >= 5) ? r1d_fw    : s1b_fw;

	wire [31:0] to_comb [0:3];
	wire [31:0] a1_comb [0:3];
	wire [3:0]  unused_sh, unused_a1_co;
	genvar gt;
	generate
	for (gt = 0; gt < NT; gt = gt + 1) begin : g_slot_1b
		wire [31:0] s1 = (LAT >= 5) ? r1d_s1[gt] : s1_comb[gt];
		wire [31:0] fs = (LAT >= 5) ? r1d_fs[gt] : fs_comb[gt][31:0];
		wire [15:0] ti = (LAT >= 5) ? r1d_ti[gt] : (LAT >= 3) ? r1b_ti[gt] : s1_ti_arr[gt];
		wire [15:0] tj = (LAT >= 5) ? r1d_tj[gt] : (LAT >= 3) ? r1b_tj[gt] : s1_tj_arr[gt];
		wire [2:0]  psl_slot = (LAT >= 5) ? r1d_psl[gt] : s1b_psl;
		wire [2:0] psl_sh_lo = psl_slot;
		wire [2:0] psl_sh_hi = psl_slot;
		wire [3:0] psl_is1_b = (LAT >= 5) ? r1d_psl_is1_s[gt*4 +: 4] : {4{psl_slot == 3'd1}};
		wire [3:0] blk_b     = (LAT >= 5) ? r1d_blk_s[gt*4 +: 4]     : {4{s1b_blk}};
		wire [3:0] tiled_b   = (LAT >= 5) ? r1d_tiled_s[gt*4 +: 4]   : {4{s1b_tiled}};
		wire [3:0] cf_b      = (LAT >= 5) ? r1d_cf_s[gt*4 +: 4]      : {4{s1d_cube && !s1d_texf}};
		wire [3:0] tbuf_b    = (LAT >= 5) ? r1d_tbuf_s[gt*4 +: 4]    : {4{s1d_tbuf}};

		wire [31:0] sh_lo_w, sh_hi_w;
		am_shift #(.W(32), .SW(3)) u_sh_lo (.a(s1), .amt(psl_sh_lo), .left(1'b1), .arith(1'b0), .y(sh_lo_w));
		am_shift #(.W(32), .SW(3)) u_sh_hi (.a(s1), .amt(psl_sh_hi), .left(1'b1), .arith(1'b0), .y(sh_hi_w));
		assign unused_sh[gt] = &{1'b0, sh_lo_w[31:16], sh_hi_w[15:0]};
		wire [31:0] t_p1 = {s1[26:0], tj[1:0], ti[1:0], 1'b0};
		wire [31:0] t_p2 = {s1[25:0], tj[1:0], ti[1:0], 2'b00};
		wire [31:0] to_norm_w;
		assign to_norm_w[7:0]   = blk_b[0] ? sh_lo_w[7:0]   : tiled_b[0] ? (psl_is1_b[0] ? t_p1[7:0]   : t_p2[7:0])   : sh_lo_w[7:0];
		assign to_norm_w[15:8]  = blk_b[1] ? sh_lo_w[15:8]  : tiled_b[1] ? (psl_is1_b[1] ? t_p1[15:8]  : t_p2[15:8])  : sh_lo_w[15:8];
		assign to_norm_w[23:16] = blk_b[2] ? sh_hi_w[23:16] : tiled_b[2] ? (psl_is1_b[2] ? t_p1[23:16] : t_p2[23:16]) : sh_hi_w[23:16];
		assign to_norm_w[31:24] = blk_b[3] ? sh_hi_w[31:24] : tiled_b[3] ? (psl_is1_b[3] ? t_p1[31:24] : t_p2[31:24]) : sh_hi_w[31:24];
		if (ENABLE_TEXEL_BUFFER != 0) begin : g_to_tbuf
			assign to_comb[gt][7:0]   = tbuf_b[0] ? s1d_tbuf_off[7:0]   : to_norm_w[7:0];
			assign to_comb[gt][15:8]  = tbuf_b[1] ? s1d_tbuf_off[15:8]  : to_norm_w[15:8];
			assign to_comb[gt][23:16] = tbuf_b[2] ? s1d_tbuf_off[23:16] : to_norm_w[23:16];
			assign to_comb[gt][31:24] = tbuf_b[3] ? s1d_tbuf_off[31:24] : to_norm_w[31:24];
		end else begin : g_to_norm
			assign to_comb[gt] = to_norm_w;
			wire unused_tb_b = &{1'b0, tbuf_b};
		end

		if (ENABLE_3D_CUBE) begin : g_a1
			am_add #(.W(32)) u_a1 (.a(s1d_lbk), .b({
				cf_b[3] ? fs[31:24] : 8'd0,
				cf_b[2] ? fs[23:16] : 8'd0,
				cf_b[1] ? fs[15:8]  : 8'd0,
				cf_b[0] ? fs[7:0]   : 8'd0
			}), .ci(1'b0),
				.s(a1_comb[gt]), .co(unused_a1_co[gt]));
		end else begin : g_no_a1
			assign a1_comb[gt] = s1d_lbk;
			assign unused_a1_co[gt] = 1'b0;
		end
	end
	for (gt = NT; gt < 4; gt = gt + 1) begin : g_slot_1b_off
		assign to_comb[gt] = 32'd0;
		assign a1_comb[gt] = 32'd0;
		assign unused_sh[gt] = 1'b0;
		assign unused_a1_co[gt] = 1'b0;
	end
	endgenerate

	/* Stage 1B -> Stage 2 Pipeline Registers (when LAT >= 4) */
	reg [31:0] r2_to [0:3];
	reg [31:0] r2_a1 [0:3];
	reg [1:0]  r2_part [0:3];
	reg [3:0]  r2_ti [0:3];
	reg [3:0]  r2_tj [0:3];
	reg        r2_tb [0:3];
	reg        r2_blk, r2_tbuf, r2_ycbcr422;
	reg [3:0]  r2_tbuf_off_hi;
	reg [15:0] r2_fuv;
	reg [7:0]  r2_fw;

	wire [3:0] r2_ti_next [0:3];
	wire [3:0] r2_tj_next [0:3];
	genvar g_r2m;
	generate
	for (g_r2m = 0; g_r2m < NT; g_r2m = g_r2m + 1) begin : g_r2_mod
		if (ENABLE_ASTC != 0 && LAT >= 5) begin : g_r2m_astc
			assign r2_ti_next[g_r2m] = r1d_ti_mod[g_r2m];
			assign r2_tj_next[g_r2m] = r1d_tj_mod[g_r2m];
		end else if (ENABLE_ASTC != 0) begin : g_r2m_comb
			wire [15:0] ti_src = (LAT >= 3) ? r1b_ti[g_r2m] : s1_ti_arr[g_r2m];
			wire [15:0] tj_src = (LAT >= 3) ? r1b_tj[g_r2m] : s1_tj_arr[g_r2m];
			wire [15:0] qi_u, qj_u;
			wire [3:0]  mi_c, mj_c;
			atg_tu_blkdiv #(.CEIL(0), .PIPELINED(0), .USE_EN(0)) u_mi_c (
				.clk(1'b0), .rst_n(1'b1), .en(1'b1), .v(ti_src), .b(s1d_bw), .q(qi_u), .r(mi_c)
			);
			atg_tu_blkdiv #(.CEIL(0), .PIPELINED(0), .USE_EN(0)) u_mj_c (
				.clk(1'b0), .rst_n(1'b1), .en(1'b1), .v(tj_src), .b(s1d_bh), .q(qj_u), .r(mj_c)
			);
			assign r2_ti_next[g_r2m] = s1d_blk ? mi_c : {2'd0, ti_src[1:0]};
			assign r2_tj_next[g_r2m] = s1d_blk ? mj_c : {2'd0, tj_src[1:0]};
			wire unused_qij = &{1'b0, qi_u, qj_u};
		end else begin : g_r2m_std
			wire [15:0] ti_src = (LAT >= 5) ? r1d_ti[g_r2m] : (LAT >= 3) ? r1b_ti[g_r2m] : s1_ti_arr[g_r2m];
			wire [15:0] tj_src = (LAT >= 5) ? r1d_tj[g_r2m] : (LAT >= 3) ? r1b_tj[g_r2m] : s1_tj_arr[g_r2m];
			assign r2_ti_next[g_r2m] = {2'd0, ti_src[1:0]};
			assign r2_tj_next[g_r2m] = {2'd0, tj_src[1:0]};
		end
	end
	for (g_r2m = NT; g_r2m < 4; g_r2m = g_r2m + 1) begin : g_r2_mod_z
		assign r2_ti_next[g_r2m] = 4'd0;
		assign r2_tj_next[g_r2m] = 4'd0;
	end
	endgenerate

	integer ki2;
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			r2_blk <= 1'b0;
			r2_tbuf <= 1'b0;
			r2_ycbcr422 <= 1'b0;
			r2_tbuf_off_hi <= 4'd0;
			r2_fuv <= 16'd0;
			r2_fw  <= 8'd0;
			for (ki2 = 0; ki2 < NT; ki2 = ki2 + 1) begin
				r2_to[ki2]   <= 32'd0;
				r2_a1[ki2]   <= 32'd0;
				r2_part[ki2] <= 2'd0;
				r2_ti[ki2]   <= 4'd0;
				r2_tj[ki2]   <= 4'd0;
				r2_tb[ki2]   <= 1'b0;
			end
		end else if (en) begin
			r2_blk <= s1d_blk;
			r2_tbuf <= s1d_tbuf;
			r2_ycbcr422 <= s1d_ycbcr422;
			r2_tbuf_off_hi <= s1d_tbuf_off[35:32];
			r2_fuv <= s1d_fuv;
			r2_fw  <= s1d_fw;
			for (ki2 = 0; ki2 < NT; ki2 = ki2 + 1) begin
				r2_to[ki2]   <= to_comb[ki2];
				r2_a1[ki2]   <= a1_comb[ki2];
				r2_part[ki2] <= (LAT >= 5) ? r1d_part[ki2] : (LAT >= 3) ? r1b_part[ki2] : s1_part_arr[ki2];
				r2_ti[ki2]   <= r2_ti_next[ki2];
				r2_tj[ki2]   <= r2_tj_next[ki2];
				r2_tb[ki2]   <= (LAT >= 5) ? r1d_tb[ki2] : (LAT >= 3) ? r1b_tb[ki2] : s1_tb_arr[ki2];
			end
		end
	end

	wire        s2_blk         = (LAT >= 4) ? r2_blk         : s1d_blk;
	wire        s2_tbuf        = (LAT >= 4) ? r2_tbuf        : s1d_tbuf;
	wire        s2_ycbcr422    = (LAT >= 4) ? r2_ycbcr422    : s1d_ycbcr422;
	wire [3:0]  s2_tbuf_off_hi = (LAT >= 4) ? r2_tbuf_off_hi : s1d_tbuf_off[35:32];
	wire [15:0] s2_fuv         = (LAT >= 4) ? r2_fuv         : s1d_fuv;
	wire [7:0]  s2_fw          = (LAT >= 4) ? r2_fw          : s1d_fw;

	/* Stage 2: Final Address Adders */
	wire [31:0] a2_comb [0:3];
	wire [3:0]  part_off_comb [0:3];
	wire [3:0]  cu_t2_0;
	genvar gt2a;
	generate
	for (gt2a = 0; gt2a < NT; gt2a = gt2a + 1) begin : g_slot_2a
		wire [31:0] to   = (LAT >= 4) ? r2_to[gt2a]   : to_comb[gt2a];
		wire [31:0] a1   = (LAT >= 4) ? r2_a1[gt2a]   : a1_comb[gt2a];
		wire [1:0]  part = (LAT >= 4) ? r2_part[gt2a] : (LAT >= 3) ? r1_part[gt2a] : s1_part_arr[gt2a];
		wire [3:0]  ti4  = (LAT >= 4) ? r2_ti[gt2a]   : r2_ti_next[gt2a];
		wire [3:0]  tj4  = (LAT >= 4) ? r2_tj[gt2a]   : r2_tj_next[gt2a];
		am_add #(.W(32)) u_a2 (.a(a1), .b(to), .ci(1'b0), .s(a2_comb[gt2a]), .co(cu_t2_0[gt2a]));
		if (ENABLE_BC != 0 || ENABLE_ETC2 != 0 || ENABLE_ASTC != 0) begin : g_part_blk
			wire [1:0] po_lo = (s2_blk && part == 2'd0) ? ti4[1:0] :
			                   (s2_blk && part == 2'd1) ? tj4[1:0] :
			                   (ENABLE_ASTC != 0 && s2_blk && part == 2'd2) ? ti4[3:2] :
			                   (ENABLE_ASTC != 0 && s2_blk && part == 2'd3) ? tj4[3:2] :
			                   (ENABLE_SAMPLER_YCBCR != 0 && !s2_blk && s2_ycbcr422) ? {1'b0, ti4[0]} : 2'd0;
			assign part_off_comb[gt2a] = {part, po_lo};
		end else begin : g_no_part_blk
			assign part_off_comb[gt2a] = {part, (ENABLE_SAMPLER_YCBCR != 0 && s2_ycbcr422) ? {1'b0, ti4[0]} : 2'd0};
		end
	end
	for (gt2a = NT; gt2a < 4; gt2a = gt2a + 1) begin : g_slot_2a_off
		assign a2_comb[gt2a] = 32'd0;
		assign part_off_comb[gt2a] = 4'd0;
		assign cu_t2_0[gt2a] = 1'b0;
	end
	endgenerate

	/* Stage 2A -> Stage 2B Pipeline Registers (when LAT >= 5, separating u_a2 and u_a) */
	reg [31:0] r2b_a2 [0:3];
	reg [3:0]  r2b_part_off [0:3];
	reg        r2b_tb [0:3];
	reg [15:0] r2b_fuv;
	reg [7:0]  r2b_fw;
	reg [3:0]  r2b_tbuf_hi;
	reg        r2b_tbuf_cy;
	integer ki2b;
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			r2b_fuv <= 16'd0;
			r2b_fw  <= 8'd0;
			r2b_tbuf_hi <= 4'd0;
			r2b_tbuf_cy <= 1'b0;
			for (ki2b = 0; ki2b < NT; ki2b = ki2b + 1) begin
				r2b_a2[ki2b]       <= 32'd0;
				r2b_part_off[ki2b] <= 4'd0;
				r2b_tb[ki2b]       <= 1'b0;
			end
		end else if (en) begin
			r2b_fuv <= s2_fuv;
			r2b_fw  <= s2_fw;
			r2b_tbuf_hi <= (ENABLE_TEXEL_BUFFER != 0 && s2_tbuf) ? s2_tbuf_off_hi : 4'd0;
			r2b_tbuf_cy <= (ENABLE_TEXEL_BUFFER != 0 && s2_tbuf) ? cu_t2_0[0]     : 1'b0;
			for (ki2b = 0; ki2b < NT; ki2b = ki2b + 1) begin
				r2b_a2[ki2b]       <= a2_comb[ki2b];
				r2b_part_off[ki2b] <= part_off_comb[ki2b];
				r2b_tb[ki2b]       <= (LAT >= 4) ? r2_tb[ki2b] : (LAT >= 3) ? r1_tb[ki2b] : s1_tb_arr[ki2b];
			end
		end
	end

	wire [127:0] a;
	wire [3:0] bd;
	wire [3:0] cu_t2_1;
	genvar gt2;
	generate
	for (gt2 = 0; gt2 < NT; gt2 = gt2 + 1) begin : g_slot_2
		wire [31:0] a2_in  = (LAT >= 5) ? r2b_a2[gt2]       : a2_comb[gt2];
		wire [3:0]  po_in  = (LAT >= 5) ? r2b_part_off[gt2] : part_off_comb[gt2];
		wire        tb_in2 = (LAT >= 5) ? r2b_tb[gt2]       : (LAT >= 4) ? r2_tb[gt2] : (LAT >= 3) ? r1_tb[gt2] : s1_tb_arr[gt2];
		/* 4-bit add + 28-bit parallel-prefix incrementer (cmos3 <= 11 instead of 20) */
		wire co_lo;
		am_add #(.W(4)) u_a_lo (.a(a2_in[3:0]), .b(po_in), .ci(1'b0), .s(a[gt2*32 +: 4]), .co(co_lo));
		wire [6:0] g_all;
		genvar gn;
		for (gn = 0; gn < 7; gn = gn + 1) begin : g_nib_all
			assign g_all[gn] = &a2_in[4 + gn*4 +: 4];
		end
		wire g01 = g_all[0] & g_all[1];
		wire g23 = g_all[2] & g_all[3];
		wire g45 = g_all[4] & g_all[5];
		wire c_g01 = co_lo & g01;
		wire [6:0] c_nib;
		assign c_nib[0] = co_lo;
		assign c_nib[1] = co_lo & g_all[0];
		assign c_nib[2] = c_g01;
		assign c_nib[3] = c_g01 & g_all[2];
		assign c_nib[4] = c_g01 & g23;
		assign c_nib[5] = c_g01 & (g23 & g_all[4]);
		assign c_nib[6] = (c_g01 & g23) & g45;
		assign cu_t2_1[gt2] = c_nib[6] & g_all[6];
		for (gn = 0; gn < 7; gn = gn + 1) begin : g_nib_inc
			localparam integer NB = 4 + gn * 4;
			wire a0 = a2_in[NB + 0];
			wire a1 = a2_in[NB + 1];
			wire a2 = a2_in[NB + 2];
			wire a3 = a2_in[NB + 3];
			wire p01 = a0 & a1;
			wire p012 = p01 & a2;
			assign a[gt2*32 + NB + 0] = a0 ^ c_nib[gn];
			assign a[gt2*32 + NB + 1] = a1 ^ (c_nib[gn] & a0);
			assign a[gt2*32 + NB + 2] = a2 ^ (c_nib[gn] & p01);
			assign a[gt2*32 + NB + 3] = a3 ^ (c_nib[gn] & p012);
		end
		assign bd[gt2] = tb_in2;
	end
	for (gt2 = NT; gt2 < 4; gt2 = gt2 + 1) begin : g_slot_2_off
		assign a[gt2*32 +: 32] = 32'd0;
		assign bd[gt2] = 1'b0;
		assign cu_t2_1[gt2] = 1'b0;
	end
	endgenerate
	/* ONE_TAP: slots 1-3 are copies of slot 0. */
	assign addr = (ONE_TAP != 0) ? {4{a[31:0]}} : a;
	assign bord = (ONE_TAP != 0) ? {4{bd[0]}} : bd;
	assign fuv = ENABLE_BILINEAR ? ((LAT >= 5) ? r2b_fuv : s2_fuv) : 16'd0;
	assign fw  = ENABLE_3D_CUBE  ? ((LAT >= 5) ? r2b_fw  : s2_fw)  : 8'd0;
	assign tbuf_off_hi = (ENABLE_TEXEL_BUFFER != 0) ? ((LAT >= 5) ? r2b_tbuf_hi : (s2_tbuf ? s2_tbuf_off_hi : 4'd0)) : 4'd0;
	assign tbuf_cy     = (ENABLE_TEXEL_BUFFER != 0) ? ((LAT >= 5) ? r2b_tbuf_cy : (s2_tbuf ? cu_t2_0[0] : 1'b0)) : 1'b0;

	wire unused_lat0 = (LAT == 0) ? &{1'b0, clk, rst_n, en} : 1'b0;
	wire unused_ok = &{1'b0, kp[47:32], inB_wl[15:14], sB_fi[15:14], cu_t1, cu_t2_0, cu_t2_1, carry_tw_unused, unused_lat0, unused_sh, unused_a1_co, texf,
		ci0_oob_unused, cj0_oob_unused, wr_half_co_u, s0_wr_half, s1d_bw, s1d_bh, r1b_ycc_s,
		s1_ti_div_arr[0], s1_ti_div_arr[1], s1_ti_div_arr[2], s1_ti_div_arr[3],
		s1_ti_mod_arr[0], s1_ti_mod_arr[1], s1_ti_mod_arr[2], s1_ti_mod_arr[3],
		s1_tj_mod_arr[0], s1_tj_mod_arr[1], s1_tj_mod_arr[2], s1_tj_mod_arr[3],
		r1b_ti_div[0], r1b_ti_div[1], r1b_ti_div[2], r1b_ti_div[3],
		r1d_ti_mod[0], r1d_ti_mod[1], r1d_ti_mod[2], r1d_ti_mod[3],
		r1d_tj_mod[0], r1d_tj_mod[1], r1d_tj_mod[2], r1d_tj_mod[3],
		fs_comb[0][34:32], fs_comb[1][34:32], fs_comb[2][34:32], fs_comb[3][34:32],
		m_comb[0][32], m_comb[1][32], m_comb[2][32], m_comb[3][32]};
endmodule

`default_nettype wire
