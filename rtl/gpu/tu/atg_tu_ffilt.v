/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_ffilt: the TU's fp32 filter path (docs/ghci.md section 8.5):
 * the formats of TEX_FORMAT that atg_tu_filter does not take (tc_ctl[20]
 * = 1).  the reference model tumodel (FFilter) is the reference, bit for bit; the
 * texel layout, borders, blocks, weights, bypass, gather and swizzle are
 * in spec/gpu/tu/atg_tu_ffilt.md section 4.
 *
 * Takes one pass of a quad (tc_*) in IDLE; holds tr_* until taken (order
 * is kept); a pass with tc_ctl[4] (more to follow) returns nothing and
 * keeps the sums.  idle: no quad in the unit (0 between the passes of a
 * quad; atg_tu hands a pass of the other path only when idle).
 *
 * A pass's steps (one component of a lane's texel: a term A = fma(w, x,
 * A), a bypassed component or a gathered texel) are issued one a cycle in
 * the order texel, lane, component (LOAD makes the pass's work, a mask of
 * {texel, lane}) into atg_tu_ffront, which gives the value and the weight
 * 13 cycles later (PV): a bypassed or gathered value is written to its
 * accumulator there, a term goes into am_fp_fma, which reads the
 * accumulator 3 cycles later and writes it 10 cycles later.  The terms of
 * one accumulator keep the reference's order (texels, then passes); a
 * term is issued only 8 or more cycles after the last term of its
 * accumulator (the issue waits otherwise).  The next pass is taken while
 * the last one's steps are in the pipeline; after a quad's last pass the
 * unit waits until it is empty (DRAIN), then FIN takes the lanes one a
 * cycle (the components the format has, (0, 0, 0, 1) for the others, the
 * swizzle; lanes outside tc_mask 0).
 *
 * States: IDLE →(tc)→ LOAD → RUN → DRAIN → FIN (lanes 0-3) → OUT
 * →(tr_ready)→ IDLE; a pass with more to follow goes from RUN back to
 * IDLE.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_ffilt (
	input wire clk,
	input wire rst_n,
	/* From atg_tu_cache */
	input wire tc_valid,
	output wire tc_ready,
	input wire [511:0] tc_texels,
	input wire [15:0] tc_bord,
	input wire [31:0] tc_lo,
	input wire [127:0] tc_wts,
	input wire [15:0] tc_tag,
	input wire [3:0] tc_mask,
	input wire [49:0] tc_ctl,
	input wire [127:0] i_bcol_custom,
	input wire tc_last,
	output wire idle,
	/* Return to the SU */
	output wire tr_valid,
	input wire tr_ready,
	(* extract_reset = "no" *) output reg [15:0] tr_tag,
	(* extract_reset = "no" *) output reg [511:0] tr_data,
	(* extract_reset = "no" *) output reg tr_last
);
	`include "ghci_regs.vh"
	`include "atg_fmt_info.vh"
	localparam [2:0] IDLE = 3'd0, OUT = 3'd1, LOAD2 = 3'd2, RUN = 3'd3,
		LOAD1 = 3'd4, DRAIN = 3'd5, FIN = 3'd6, LOAD = 3'd7;
	/* A step's kind */
	localparam [1:0] OP_FMA = 2'd0, OP_BYP = 2'd1, OP_GATH = 2'd2;
	wire [3:0] u_inc_nc;	/* the carries not used */
	wire [2:0] u_kf_inc_nc;
	wire u_inc_d_nc, u_inc_e_nc, u_kf_inc_d_nc;
	(* dont_touch = "true" *) wire rst_inv = !rst_n;
	wire tr_ready_b0, tr_ready_b1, tr_ready_b2;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_trr_b0 (.O(tr_ready_b0), .I0(tr_ready));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_trr_b1 (.O(tr_ready_b1), .I0(tr_ready));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_trr_b2 (.O(tr_ready_b2), .I0(tr_ready));
`else
	assign tr_ready_b0 = tr_ready;
	assign tr_ready_b1 = tr_ready;
	assign tr_ready_b2 = tr_ready;
`endif
	integer i, m;

	/* The component that swizzle code 3-6 (R, G, B, A) takes, by its bits
	 * 1:0. */
	function [1:0] zsrc;
		input [1:0] s;
		case (s)
		2'd3: zsrc = 2'd0;
		2'd0: zsrc = 2'd1;
		2'd1: zsrc = 2'd2;
		default: zsrc = 2'd3;
		endcase
	endfunction

	(* keep = "true", dont_touch = "true" *) reg [2:0] st, st_c_r, st_c_haz_r, st_c_haz_b_r, st_c_cfg_r, st_c_b_r, st_rem_r, st_kf_r, st_kf_c_r, st_kf_c_b_r, st_kf_b_r, st_finp_r, st_fwe_r, st_out_r;
	(* keep = "true", dont_touch = "true" *) reg [11:0] st_kfr_r;
	(* keep = "true", dont_touch = "true" *) reg [35:0] st_iss_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [11:0] st_iss_is_run_r;
	(* keep = "true", dont_touch = "true" *) reg [80:0] st_cur_r;
	(* keep = "true", dont_touch = "true" *) reg [47:0] st_drain_r;
	(* keep = "true", dont_touch = "true" *) reg [11:0] st_ld_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] st_ld_is_run_r;
	(* keep = "true", dont_touch = "true" *) reg [10:0] st_fin_p_r;
	(* keep = "true", dont_touch = "true" *) reg [11:0] rem_empty_iss_r;
	(* keep = "true", dont_touch = "true" *) reg [15:0] rem_empty_cur_r, rol_cur_r;
	(* keep = "true", dont_touch = "true" *) reg [7:0]  rem_empty_ld_r, rol_ld_r;
	(* keep = "true", dont_touch = "true" *) reg        rem_empty_dr_r, rem_empty_dr_a2_r, rem_empty_dr_b_r, rem_empty_dr_c_r, rol_dr_r;
	(* extract_reset = "no", max_fanout = 16 *) reg [511:0] tx;
	(* extract_reset = "no", max_fanout = 16 *) reg [15:0] bd;
	(* extract_reset = "no", max_fanout = 16 *) reg [31:0] lo;
	(* extract_reset = "no", max_fanout = 16 *) reg [127:0] wts;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0] mask_wk_0, mask_wk_1, mask_wk_2, mask_wk_3, mask_fin_a_r, mask_fin_b_r;
	(* extract_reset = "no", max_fanout = 16 *) reg [49:0] ctl;
	(* extract_reset = "no", max_fanout = 16 *) reg [511:0] acc;	/* lane-major, 4 components a lane */

	/* ---- The pass (from ctl) ---- */
	wire bil = ctl[0], more = ctl[4], gath = ctl[13], split = ctl[21], row = ctl[22];
	wire quad = ctl[49], col = ctl[48];
	wire [1:0] comp = ctl[15:14];
	wire [7:0] vkf = ctl[34:27];
	wire sten = ctl[35];
	wire [11:0] swz = ctl[47:36];
	wire [67:0] inf = atg_fmt_info(vkf);
	wire [2:0] ncomp_l = sten ? 3'd1 : inf[0] ? inf[8:6] : 3'd0;
	wire isint_l = sten || inf[11:9] == ATG_FMT_UINT || inf[11:9] == ATG_FMT_SINT;
	/* Gather: the swizzle of component comp, the component it takes and
	 * the texel's word that holds it (tu_gwi of include/atg_tu_fmt.vh). */
	reg [2:0] gsw_l;
	wire [1:0] gsrc_l = gsw_l >= 3'd3 && gsw_l <= 3'd6 ? zsrc(gsw_l[1:0]) : comp;
	always @(*) begin
		case (comp)
		2'd0: gsw_l = swz[2:0];
		2'd1: gsw_l = swz[5:3];
		2'd2: gsw_l = swz[8:6];
		default: gsw_l = swz[11:9];
		endcase
	end
	wire [3:0] ifmt_l = vkf[3:0];	/* atg_tu_etc's format: GhciFormat[3:0] (0x90..0x99 -> 0..9) */

	/* The quad's constants, registered in LOAD (the same in every pass). */
	(* extract_reset = "no", max_fanout = 16 *) reg [67:0] inf_q;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [2:0] ncomp_wk_r, ncomp_a_r, ncomp_b_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [2:0] ncomp_bv_r [0:3];
	(* extract_reset = "no", max_fanout = 16 *) reg [2:0] gsw;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [2:0] gsw_lo_q, gsw_mi_q, gsw_hi_q, gsw_tp_q;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [1:0] ncm1, ncm1_b, ncm1_c, ncm1_d, ncm1_e, ncm1_f, ncm1_g, ncm1_h;
	(* extract_reset = "no", max_fanout = 16 *) reg [1:0] gwi, gsrc, bcls;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [1:0] bcls_bv_r [0:3];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg gath_b_r, gath_b2_r;
	(* extract_reset = "no" *) reg [127:0] r_bcol_custom, r_bcol_custom_q;
	(* extract_reset = "no", max_fanout = 16 *) reg [31:0] one;
	(* extract_reset = "no", max_fanout = 16 *) reg blk, stq, gathq;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg gathq_wk_lo_r, gathq_wk_lo_b_r, gathq_wk_hi_r, gathq_wk_hi_b_r, gathq_op_r, gathq_op_b_r, gathq_op_c_r, gathq_op_d_r, gathq_op_e_r, gathq_op_f_r, gathq_op_g_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg gathq_cs_r, gathq_aid_r, gathq_aid2_r, gathq_aid2_b_r, gathq_aid2_c_r, gathq_lastc_r, gathq_lastc_b_r, gathq_lastc_c_r, gathq_lastc_d_r, gathq_lastc_e_r, gathq_lastc_f_r, gathq_lastc_g_r, gathq_hist_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg more_main_r, more_main_b_r, more_main_c_r, more_main_d_r, more_main_e_r, more_cur_r, more_cur_b_r, more_cur_c_r, more_cur_d_r, more_ld_r, more_dr_r, more_dr_b_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] gathq_fin_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [95:0] swz_fin_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [47:0] ncomp_fin_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [63:0] mask_fin_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [31:0] kf_fin_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0]  kf_1h_r [0:31];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg ctl_clr_p, ctl_clr_n;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] wg_r, b8_r, b16_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [31:0] gwi_r;
	(* extract_reset = "no", max_fanout = 16 *) reg [11:0] swzq;
	(* extract_reset = "no", max_fanout = 16 *) reg [3:0] ifmt;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0] byp_q, byp_q_b_r, byp_q_c_r, byp_q_d_r, byp_q_e_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0] not_gath_nbyp_0_r, not_gath_nbyp_1_r, not_gath_nbyp_4_r, not_gath_nbyp_ha_r, not_gath_nbyp_hb_r, not_gath_nbyp_hc_r;
	(* extract_reset = "no", max_fanout = 16 *) reg [15:0] pr_q, nz_q;

	/* Gather word index computed in LOAD1 from registered inf_q, gsw, gsrc */
	reg [6:0] gpos_q;
	always @(*) begin
		case (gsrc)
		2'd0: gpos_q = inf_q[22:16];
		2'd1: gpos_q = inf_q[35:29];
		2'd2: gpos_q = inf_q[48:42];
		default: gpos_q = inf_q[61:55];
		endcase
	end
	wire [1:0] gwi_q = gsw == 3'd1 || gsw == 3'd2 || {1'b0, gsrc} >= inf_q[8:6] ? 2'd0 :
		gpos_q[6:5];

	/* The footprint texel of the pass's texel t. */
	function [1:0] ft_f;
		input [1:0] t;
		input q, sp, r, cl;
`ifdef MUT_FFILT_ROW
		ft_f = q ? {1'b0, cl} : sp ? {1'b0, t[0]} : t;	/* row read as the first */
`else
		ft_f = q ? {r, cl} : sp ? {r, t[0]} : t;
`endif
	endfunction

	/* ---- LOAD & LOAD1: the pass's work, wk[{t, k}]: a gathered texel, a
	 * bypassed lane's texel 0, or a term with a weight above 0 ---- */
	reg [3:0] byp_l;
	reg [15:0] pr_l, nz_l, wk, wk_1, wk_2, wk_3;
	reg [1:0] tt, kk, ftt;
	reg [7:0] fu, fv, fl, fw;
	always @(*) begin
		for (i = 0; i < 4; i = i + 1)
			byp_l[i] = !more && !ctl[5] && !gath &&
				(!bil || (wts[i*32 +: 8] == 8'd0 && wts[i*32 + 8 +: 8] == 8'd0));
		for (i = 0; i < 16; i = i + 1) begin
			tt = i[3:2];
			kk = i[1:0];
			fu = wts[i[1:0]*32 +: 8];
			fv = wts[i[1:0]*32 + 8 +: 8];
			fl = wts[i[1:0]*32 + 16 +: 8];
			fw = wts[i[1:0]*32 + 24 +: 8];
			pr_l[i] = quad ? tt == 2'd0 : split ? !tt[1] : bil || gath || tt == 2'd0;
			ftt = ft_f(tt, quad, split, row, col);
			nz_l[i] = pr_l[i] && (!bil || !ftt[0] || fu != 8'd0) && (!bil || !ftt[1] || fv != 8'd0) &&
				!(ctl[17] && fw == 8'd0) && !(ctl[18] && fl == 8'd0);
			wk[i]   = mask_wk_0[kk] && (((i < 8) ? gathq_wk_lo_r : gathq_wk_hi_r) ? pr_q[i] : byp_q[kk] ? tt == 2'd0 && ncomp_wk_r != 3'd0 :
				nz_q[i] && ncomp_wk_r != 3'd0);
			wk_1[i] = mask_wk_1[kk] && (((i < 8) ? gathq_wk_lo_r : gathq_wk_hi_r) ? pr_q[i] : byp_q[kk] ? tt == 2'd0 && ncomp_a_r != 3'd0 :
				nz_q[i] && ncomp_a_r != 3'd0);
			wk_2[i] = mask_wk_2[kk] && (((i < 8) ? gathq_wk_lo_b_r : gathq_wk_hi_b_r) ? pr_q[i] : byp_q_b_r[kk] ? tt == 2'd0 && ncomp_b_r != 3'd0 :
				nz_q[i] && ncomp_b_r != 3'd0);
			wk_3[i] = mask_wk_3[kk] && (((i < 8) ? gathq_wk_lo_b_r : gathq_wk_hi_b_r) ? pr_q[i] : byp_q_b_r[kk] ? tt == 2'd0 && ncomp_b_r != 3'd0 :
				nz_q[i] && ncomp_b_r != 3'd0);
		end
	end

	/* ---- RUN: the issue ---- */
	function [3:0] prio16;
		input [15:0] r;
		reg [3:0] c0;
		reg [1:0] h, l0, l1, l2, l3, l01, l23;
		begin
			c0[0] = (r[3:0]   != 4'd0);
			c0[1] = (r[7:4]   != 4'd0);
			c0[2] = (r[11:8]  != 4'd0);
			c0[3] = (r[15:12] != 4'd0);
			h[1] = !c0[0] && !c0[1];
			h[0] = !c0[0] && (c0[1] || !c0[2]);
			l0 = r[0]  ? 2'd0 : r[1]  ? 2'd1 : r[2]  ? 2'd2 : 2'd3;
			l1 = r[4]  ? 2'd0 : r[5]  ? 2'd1 : r[6]  ? 2'd2 : 2'd3;
			l2 = r[8]  ? 2'd0 : r[9]  ? 2'd1 : r[10] ? 2'd2 : 2'd3;
			l3 = r[12] ? 2'd0 : r[13] ? 2'd1 : r[14] ? 2'd2 : 2'd3;
			l01 = c0[0] ? l0 : l1;
			l23 = c0[2] ? l2 : l3;
			prio16 = {h, (c0[0] || c0[1]) ? l01 : l23};
		end
	endfunction

	function [15:0] first_onehot16;
		input [15:0] r;
		reg [3:0] c0;
		reg [15:0] nf;
		integer g;
		reg [3:0] nb;
		begin
			for (g = 0; g < 4; g = g + 1) begin
				nb = r[g*4 +: 4];
				c0[g] = (nb != 4'd0);
				nf[g*4 + 0] = nb[0];
				nf[g*4 + 1] = !nb[0] && nb[1];
				nf[g*4 + 2] = !nb[0] && !nb[1] && nb[2];
				nf[g*4 + 3] = !nb[0] && !nb[1] && !nb[2] && nb[3];
			end
			first_onehot16[3:0]   = nf[3:0];
			first_onehot16[7:4]   = c0[0] ? 4'd0 : nf[7:4];
			first_onehot16[11:8]  = (c0[0] || c0[1]) ? 4'd0 : nf[11:8];
			first_onehot16[15:12] = (c0[0] || c0[1] || c0[2]) ? 4'd0 : nf[15:12];
		end
	endfunction

	function is_one_left16;
		input [15:0] r;
		reg [3:0] c0, c2;
		integer g;
		reg [3:0] nb;
		begin
			for (g = 0; g < 4; g = g + 1) begin
				nb = r[g*4 +: 4];
				c0[g] = (nb != 4'd0);
				c2[g] = (nb != 4'd0) && (nb != 4'b0001) && (nb != 4'b0010) &&
				        (nb != 4'b0100) && (nb != 4'b1000);
			end
			is_one_left16 = (c2 == 4'b0000) &&
				(c0 == 4'b0001 || c0 == 4'b0010 || c0 == 4'b0100 || c0 == 4'b1000);
		end
	endfunction

	(* extract_reset = "no", max_fanout = 16 *) reg [15:0] rem;	/* the {texel, lane} still to issue */
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] rem_b_n, rem_c_x, rem_d_n, rem_e_x;
	(* max_fanout = 16 *) reg rem_empty;
	(* keep = "true", dont_touch = "true" *) reg rem_empty_kfr_r;
	(* extract_reset = "no", max_fanout = 16 *) reg [1:0] c, c_haz_r, c_haz_b_r, c_haz_c_r, c_haz_d_r, c_haz2_r, c_b, c_c, c_d, c_e, c_f, c_g, c_h;	/* the component of the current {texel, lane} */
	(* extract_reset = "no", max_fanout = 16 *) reg [3:0] cur;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [1:0] cur_aid_r, cur_haz_r, cur_haz_b_r, cur_haz_c_r, cur_haz_d_r, cur_haz_e_r, cur_haz_fb_r, cur_haz_fb2_r, cur_haz_fb3_r, cur_haz_d_q_r, cur_haz_d4_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [1:0] cur_haz_q_lo_r, cur_haz_q_hi_r, cur_haz_qb_lo_r, cur_haz_qb_hi_r, cur_haz_qfb_lo_r, cur_haz_qfb_hi_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg haz_mode_0_r, haz_mode_1_r, haz_mode_2_r, haz_mode_3_r, haz_mode_3b_r, haz_mode_4_r, haz_mode_5_r, haz_mode_6_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg hist_fma_mode_a_r, hist_fma_mode_b_r, hist_fma_mode_c_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] cur_it_slw_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] cur_it_aux0_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [1:0] cur_it_aux;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [63:0] cur_ik_tx_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] cur_ik_wt_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [1:0] cur_ik_aux, cur_ik_bd_r, cur_ik_lo0_r, cur_ik_lo1_r;
	(* extract_reset = "no", max_fanout = 16 *) reg [15:0] cur1;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg rem_one_left, rem_one_left_b, rem_one_left_c;
	wire [1:0] it = cur[3:2], ik = cur_haz_e_r;
	wire [1:0] iop = gathq_op_r ? OP_GATH : byp_q[cur_haz_b_r] ? OP_BYP : OP_FMA;
	wire [1:0] ift = ft_f(it, quad, split, row, col);
	/* gather: word texel 2, 3, 1, 0 of the lane (texel t's place) */
	wire [1:0] gpos = ift == 2'd2 ? 2'd0 : ift == 2'd3 ? 2'd1 : ift == 2'd1 ? 2'd2 : 2'd3;
	wire [3:0] aid         = gathq_aid_r ? {cur_aid_r, gpos} : {cur_aid_r, c};
	wire [3:0] aid_hist    = {cur[1:0], c_b};
	wire lastc   = gathq_lastc_r   || c == ncm1;
	wire lastc_b = gathq_lastc_b_r || c_b == ncm1_b;
	wire lastc_c = gathq_lastc_b_r || c_c == ncm1_c;
	wire lastc_f = gathq_lastc_e_r || c_f == ncm1_f;
	wire lastc_g = gathq_lastc_f_r || c_g == ncm1_g;
	wire lastc_cur_lo   = gathq_lastc_c_r || c_d == ncm1_d;
	wire lastc_cur_hi   = gathq_lastc_d_r || c_e == ncm1_e;
	wire lastc_cur_hi_b = gathq_lastc_g_r || c_h == ncm1_h;
	/* The terms of the last 7 cycles: one on the same accumulator waits.
	 * Pre-computed 0..6 cycles ago (haz_0to6_*_q) removes combinational hist[3:0] compare from issue_v/cur_ce_s! */
	(* max_fanout = 16 *) reg [29:0] hist;	/* 6 x {term, aid}, the latest in [4:0] */
	(* keep = "true", dont_touch = "true" *) reg [5:0] hist_b_r;
	(* keep = "true", dont_touch = "true" *) reg [15:0] haz_0to6_q, haz_0to6_b_q, haz_0to6_fb_q;
	wire [3:0] haz_0to6_c = {
		haz_0to6_q[{cur_haz_c_r, 2'd3}],
		haz_0to6_q[{cur_haz_c_r, 2'd2}],
		haz_0to6_q[{cur_haz_r, 2'd1}],
		haz_0to6_q[{cur_haz_r, 2'd0}]
	};
	wire [3:0] haz_0to6_d = {
		haz_0to6_b_q[{cur_haz_d_q_r, 2'd3}],
		haz_0to6_b_q[{cur_haz_d_q_r, 2'd2}],
		haz_0to6_b_q[{cur_haz_d_q_r, 2'd1}],
		haz_0to6_b_q[{cur_haz_d_q_r, 2'd0}]
	};
	wire [3:0] haz_0to6_d2 = {
		haz_0to6_fb_q[{cur_haz_fb_r, 2'd3}],
		haz_0to6_fb_q[{cur_haz_fb_r, 2'd2}],
		haz_0to6_fb_q[{cur_haz_fb_r, 2'd1}],
		haz_0to6_fb_q[{cur_haz_fb_r, 2'd0}]
	};
	wire [3:0] haz_0to6_d3 = {
		haz_0to6_q[{cur_haz_fb2_r, 2'd3}],
		haz_0to6_q[{cur_haz_fb2_r, 2'd2}],
		haz_0to6_q[{cur_haz_fb2_r, 2'd1}],
		haz_0to6_q[{cur_haz_fb2_r, 2'd0}]
	};
	wire [3:0] haz_0to6_d4 = {
		haz_0to6_b_q[{cur_haz_d4_r, 2'd3}],
		haz_0to6_b_q[{cur_haz_d4_r, 2'd2}],
		haz_0to6_b_q[{cur_haz_d4_r, 2'd1}],
		haz_0to6_b_q[{cur_haz_d4_r, 2'd0}]
	};
	wire haz   = haz_0to6_q[{cur_haz_r, c_haz_r}];
	wire haz_0d = haz_0to6_q[{cur_haz_r, c_haz_d_r}];
	wire haz_1 = haz_0to6_q[{cur_haz_r, c_haz_b_r}];
	wire haz_2 = haz_0to6_q[{cur_haz_r, c_haz_c_r}];
	wire haz_b  = haz_0to6_b_q[{cur_haz_d_q_r, c_d}];
	wire haz_b2 = haz_0to6_d2[c_e];
	wire haz_b3 = haz_0to6_d3[c_h];
	wire haz_b4 = haz_0to6_d4[c_f];
	wire haz_fb = haz_0to6_fb_q[{cur_haz_fb3_r, c_haz2_r}];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0] byp_q_f_r, byp_q_g_r;
	wire haz_fma_0  = haz_mode_0_r  && haz;
	wire haz_fma_0d = haz_mode_0_r  && haz_0d;
	wire haz_fma_0b = haz_mode_0_r  && haz_2;
	wire haz_fma_1  = haz_mode_1_r  && haz_1;
	wire haz_fma_2  = haz_mode_2_r  && haz_b;
	wire haz_fma_3  = haz_mode_3_r  && haz_b2;
	wire haz_fma_3b = haz_mode_3b_r && haz_b3;
	wire haz_fma_4  = haz_mode_4_r  && haz_b4;
	wire haz_fma_5  = haz_mode_5_r  && haz_b4;
	wire haz_fma_6  = haz_mode_6_r  && haz_b4;
	wire not_haz_0  = !haz_fma_0;
	wire not_haz_0d = !haz_fma_0d;
	wire not_haz_0b = !haz_fma_0b;
	wire not_haz_1  = !haz_fma_1;
	wire not_haz_2 = !haz_fma_2;
	wire not_haz_3 = !haz_fma_3;
	wire not_haz_4 = !haz_fma_4;
	wire hist_go_a0  = (st_iss_r[0*3 +: 3] == RUN)  && !rem_empty_iss_r[0]  && hist_fma_mode_a_r;
	wire hist_go_a1  = (st_iss_r[1*3 +: 3] == RUN)  && !rem_empty_iss_r[1]  && hist_fma_mode_a_r;
	wire hist_go_b0  = (st_iss_r[2*3 +: 3] == RUN)  && !rem_empty_iss_r[2]  && hist_fma_mode_b_r;
	wire hist_go_b1  = (st_iss_r[3*3 +: 3] == RUN)  && !rem_empty_iss_r[3]  && hist_fma_mode_b_r;
	wire hist_go_fb0 = (st_iss_r[4*3 +: 3] == RUN)  && !rem_empty_iss_r[4]  && hist_fma_mode_c_r;
	wire hist_go_fb1 = (st_iss_r[5*3 +: 3] == RUN)  && !rem_empty_iss_r[5]  && hist_fma_mode_c_r;
	wire hist_go_h   = (st_iss_r[10*3 +: 3] == RUN) && !rem_empty_iss_r[10] && hist_fma_mode_c_r;
	wire haz_push_hist = hist_go_h && !haz_fb;
	(* keep = "true" *) wire [2:0] iss_exit_pre;
	genvar giss_e;
	generate
	for (giss_e = 0; giss_e < 3; giss_e = giss_e + 1) begin : g_iss_e
		assign iss_exit_pre[giss_e] = (st_iss_r[(3 + giss_e)*3 +: 3] == RUN) && !rem_empty_iss_r[3 + giss_e] && rem_one_left_b && lastc_b;
	end
	endgenerate
	wire [12:0] issue_v;
	genvar giss;
	generate
	for (giss = 0; giss < 13; giss = giss + 1) begin : g_iss
		assign issue_v[giss] = st_iss_is_run_r[(giss == 12 ? 11 : giss)] && !rem_empty_iss_r[(giss == 12 ? 11 : giss)] && ((giss < 2) ? not_haz_0d : (giss == 2) ? not_haz_0 : (giss < 6) ? not_haz_0b : not_haz_1);
	end
	endgenerate
	(* keep = "true", max_fanout = 16 *) wire issue = issue_v[0];
	(* keep = "true" *) wire [15:0] rem_n = rem & ~cur1;
	wire [15:0] rem_b_cur = ~rem_b_n;
	wire [15:0] rem_c_cur = rem_c_x ^ 16'h5555;
	wire [15:0] rem_d_cur = ~rem_d_n;
	wire [15:0] rem_e_cur = rem_e_x ^ 16'h5555;
	wire [15:0] rem_b_n_nxt = rem_b_cur & ~cur1;
	wire [15:0] rem_c_n_nxt = rem_c_cur & ~cur1;
	wire [15:0] rem_d_n_nxt = rem_d_cur & ~cur1;
	wire [15:0] rem_e_n_nxt = rem_e_cur & ~cur1;
	wire [1:0] c_inc, c_b_inc, c_c_inc, c_d_inc, c_e_inc, c_f_inc, c_g_inc, c_h_inc, kf_inc, kf_inc_b, kf_inc_b2, kf_inc_c, kf_inc_d;
	wire u_c_f_nc, u_c_g_nc, u_c_h_nc, u_kf_inc_b2_nc;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [1:0] kf, kf_b, kf_c;	/* FIN's lane */
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [1:0] kf_fin_c, kf_fin_c_b, kf_fin_c_c, kf_fin_c_d, kf_fin_d, kf_fin_d_b, kf_fin_d_c, kf_fin_d_d, kf_fin_d_e, kf_fin_d_f, kf_fin_e, kf_fin_f, kf_fin_f_b, kf_fin_g, kf_fin_g_b, kf_fin_h;
	(* extract_reset = "no", max_fanout = 16 *) reg [127:0] acc_kf_q;

	/* Separate c + 1 (RUN) and kf + 1 (FIN) adders so st/kf never mix into c. */
	am_add #(.W(2)) u_c_inc    (.a(c),   .b(2'd0), .ci(1'b1), .s(c_inc),    .co(u_inc_nc[0]));
	am_add #(.W(2)) u_c_b_inc  (.a(c_b), .b(2'd0), .ci(1'b1), .s(c_b_inc),  .co(u_inc_nc[2]));
	am_add #(.W(2)) u_c_c_inc  (.a(c_c), .b(2'd0), .ci(1'b1), .s(c_c_inc),  .co(u_inc_nc[3]));
	am_add #(.W(2)) u_c_d_inc  (.a(c_d), .b(2'd0), .ci(1'b1), .s(c_d_inc),  .co(u_inc_d_nc));
	am_add #(.W(2)) u_c_e_inc  (.a(c_e), .b(2'd0), .ci(1'b1), .s(c_e_inc),  .co(u_inc_e_nc));
	am_add #(.W(2)) u_c_f_inc  (.a(c_f), .b(2'd0), .ci(1'b1), .s(c_f_inc),  .co(u_c_f_nc));
	am_add #(.W(2)) u_c_g_inc  (.a(c_g), .b(2'd0), .ci(1'b1), .s(c_g_inc),  .co(u_c_g_nc));
	am_add #(.W(2)) u_c_h_inc  (.a(c_h), .b(2'd0), .ci(1'b1), .s(c_h_inc),  .co(u_c_h_nc));
	am_add #(.W(2)) u_kf_inc   (.a(kf), .b(2'd0), .ci(1'b1), .s(kf_inc),   .co(u_kf_inc_nc[0]));
	am_add #(.W(2)) u_kf_inc_b  (.a(kf_fin_d_e), .b(2'd0), .ci(1'b1), .s(kf_inc_b),  .co(u_kf_inc_nc[1]));
	am_add #(.W(2)) u_kf_inc_b2 (.a(kf_fin_d_f), .b(2'd0), .ci(1'b1), .s(kf_inc_b2), .co(u_kf_inc_b2_nc));
	am_add #(.W(2)) u_kf_inc_c (.a(kf_fin_c), .b(2'd0), .ci(1'b1), .s(kf_inc_c), .co(u_kf_inc_nc[2]));
	am_add #(.W(2)) u_kf_inc_d (.a(kf_fin_g), .b(2'd0), .ci(1'b1), .s(kf_inc_d), .co(u_kf_inc_d_nc));

	/* ---- P1-PV: the step's value and weight (atg_tu_ffront) ---- */
	wire vldv_pre, vldv, f_busy0;
	wire [3:0] wrv_pre_w;
	wire [15:0] f_busy0_v;
	wire [7:0]  f_busy0_v2;
	wire [11:0] meta_pre, metav;
	wire [31:0] upv, wfv;

	(* keep = "true" *) wire [127:0] front_sl;
	(* keep = "true" *) wire [31:0] front_wl;
	genvar gi;
	generate
	for (gi = 0; gi < 32; gi = gi + 1) begin : g_ik_tx
		assign front_sl[gi*4 +: 4] = tx[{cur_ik_tx_r[gi*2 +: 2], gi[4:2], gi[1:0], 2'd0} +: 4];
	end
	for (gi = 0; gi < 8; gi = gi + 1) begin : g_ik_wt
		assign front_wl[gi*4 +: 4] = wts[{cur_ik_wt_r[gi*2 +: 2], gi[2], gi[1:0], 2'd0} +: 4];
	end
	endgenerate

`ifndef SYNTH_ASIC
	(* keep_hierarchy = "yes" *)
`endif
	atg_tu_ffront front (
		.clk(clk), .rst_n(rst_n), .i_vld(issue), .i_op(iop), .i_cs(gathq_cs_r ? gsrc : c),
		.i_aid(aid), .i_t_slw(cur_it_slw_r), .i_t_aux0(cur_it_aux0_r), .i_t_aux(cur_it_aux),
		.i_sl(front_sl), .i_bd(bd[cur_ik_bd_r*4 +: 4]),
		.i_lo({lo[{cur_ik_lo1_r, 3'd4} +: 4], lo[{cur_ik_lo0_r, 3'd0} +: 4]}), .i_ft(ift), .i_wl(front_wl), .i_bil(bil),
		.i_p17(ctl[17]), .i_p18(ctl[18]), .i_wg(wg_r), .i_gwi(gwi_r), .i_b8(b8_r), .i_b16(b16_r),
		.i_ifmt(ifmt), .i_blk(blk), .i_inf(inf_q), .i_sten(stq),
		.o_vld_pre(vldv_pre), .o_wrv_pre(wrv_pre_w), .o_vld(vldv), .o_meta_pre(meta_pre), .o_meta(metav),
		.o_up(upv), .o_wf(wfv), .o_busy(f_busy0), .o_busy_v(f_busy0_v), .o_busy_v2(f_busy0_v2)
	);

	wire [1:0] csv_pre_a, csv_pre_b, csv_pre_c, csv_pre_d;
`ifdef SYNTH_KINTEX7
	genvar gcsv;
	generate
	for (gcsv = 0; gcsv < 2; gcsv = gcsv + 1) begin : g_csv_pre
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_csv_a (.O(csv_pre_a[gcsv]), .I0(meta_pre[8 + gcsv]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_csv_b (.O(csv_pre_b[gcsv]), .I0(meta_pre[8 + gcsv]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_csv_c (.O(csv_pre_c[gcsv]), .I0(meta_pre[8 + gcsv]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_csv_d (.O(csv_pre_d[gcsv]), .I0(meta_pre[8 + gcsv]));
	end
	endgenerate
`else
	assign csv_pre_a = meta_pre[9:8];
	assign csv_pre_b = meta_pre[9:8];
	assign csv_pre_c = meta_pre[9:8];
	assign csv_pre_d = meta_pre[9:8];
`endif
	wire tbv_pre = meta_pre[3], esv_pre = meta_pre[2], ersv_pre = meta_pre[1], egsv_pre = meta_pre[0];
	wire [3:0] bval_pre_use_v;
	genvar gbv;
	generate
	for (gbv = 0; gbv < 4; gbv = gbv + 1) begin : g_bv_use
		wire [1:0] csv_bv = (gbv < 2) ? csv_pre_a : csv_pre_b;
		assign bval_pre_use_v[gbv] = ({1'b0, csv_bv} < ncomp_bv_r[gbv]) ?
			(bcls_bv_r[gbv] == 2'd2 || (bcls_bv_r[gbv] == 2'd1 && csv_bv == 2'd3)) : (csv_bv == 2'd3);
	end
	endgenerate
	(* extract_reset = "no", keep = "true", equivalent_register_removal = "no" *) reg val_tb_0_q, val_tb_1_q, val_tb_2_q, val_tb_3_q;
	(* extract_reset = "no", keep = "true", equivalent_register_removal = "no" *) reg wval_tb_0_q, wval_tb_1_q, wval_tb_2_q, wval_tb_3_q;
	(* extract_reset = "no", keep = "true" *) reg [31:0] val_bval_q, wval_bval_q;
	(* extract_reset = "no", keep = "true" *) reg val_ev_sgn_en_q, val_ev_sgn_q, wval_ev_sgn_en_q, wval_ev_sgn_q;
	always @(posedge clk) begin
		val_tb_0_q <= tbv_pre;   wval_tb_0_q <= tbv_pre;
		val_tb_1_q <= tbv_pre;   wval_tb_1_q <= tbv_pre;
		val_tb_2_q <= tbv_pre;   wval_tb_2_q <= tbv_pre;
		val_tb_3_q <= tbv_pre;   wval_tb_3_q <= tbv_pre;
		val_bval_q[15:0]   <= (bcls_bv_r[0] == 2'd3) ? r_bcol_custom_q[csv_pre_a * 32 +: 16] : (bval_pre_use_v[0] ? one[15:0]  : 16'd0);
		val_bval_q[31:16]  <= (bcls_bv_r[1] == 2'd3) ? r_bcol_custom_q[csv_pre_b * 32 + 16 +: 16] : (bval_pre_use_v[1] ? one[31:16] : 16'd0);
		wval_bval_q[15:0]  <= (bcls_bv_r[2] == 2'd3) ? r_bcol_custom_q[csv_pre_c * 32 +: 16] : (bval_pre_use_v[2] ? one[15:0]  : 16'd0);
		wval_bval_q[31:16] <= (bcls_bv_r[3] == 2'd3) ? r_bcol_custom_q[csv_pre_d * 32 + 16 +: 16] : (bval_pre_use_v[3] ? one[31:16] : 16'd0);
		val_ev_sgn_en_q  <= blk && !tbv_pre && (csv_pre_a == 2'd0 || csv_pre_a == 2'd1);
		wval_ev_sgn_en_q <= blk && !tbv_pre && (csv_pre_b == 2'd0 || csv_pre_b == 2'd1);
		val_ev_sgn_q     <= (csv_pre_c == 2'd0) ? (esv_pre && ersv_pre) : (esv_pre && egsv_pre);
		wval_ev_sgn_q    <= (csv_pre_d == 2'd0) ? (esv_pre && ersv_pre) : (esv_pre && egsv_pre);
	end

	wire [1:0] opv = metav[11:10];
	wire [3:0] aidv = metav[7:4];

	/* ---- PV: the value; a bypass or gather writes it, a term goes on ---- */
	wire [31:0] val = {
		val_ev_sgn_en_q ? val_ev_sgn_q : (val_tb_3_q ? val_bval_q[31] : upv[31]),
		val_tb_3_q ? val_bval_q[30:24] : upv[30:24],
		val_tb_2_q ? val_bval_q[23:16] : upv[23:16],
		val_tb_1_q ? val_bval_q[15:8]  : upv[15:8],
		val_tb_0_q ? val_bval_q[7:0]   : upv[7:0]
	};
	wire [31:0] val_w = {
		wval_ev_sgn_en_q ? wval_ev_sgn_q : (wval_tb_3_q ? wval_bval_q[31] : upv[31]),
		wval_tb_3_q ? wval_bval_q[30:24] : upv[30:24],
		wval_tb_2_q ? wval_bval_q[23:16] : upv[23:16],
		wval_tb_1_q ? wval_bval_q[15:8]  : upv[15:8],
		wval_tb_0_q ? wval_bval_q[7:0]   : upv[7:0]
	};
	wire [31:0] gval = {
		gsw_tp_q == 3'd1 ? 8'd0 : gsw_tp_q == 3'd2 ? one[31:24] : val_w[31:24],
		gsw_hi_q == 3'd1 ? 8'd0 : gsw_hi_q == 3'd2 ? one[23:16] : val_w[23:16],
		gsw_mi_q == 3'd1 ? 8'd0 : gsw_mi_q == 3'd2 ? one[15:8]  : val_w[15:8],
		gsw_lo_q == 3'd1 ? 8'd0 : gsw_lo_q == 3'd2 ? one[7:0]   : val_w[7:0]
	};
	wire wrv = vldv && opv != OP_FMA;

	wire f_cvld, f_rvld, f_busy;
	wire [3:0] f_ctag, f_rtag;
	wire [15:0] f_busy_v;
	wire [7:0]  f_busy_v2;
	wire [31:0] f_r;
	(* extract_reset = "no", shreg_extract = "no" *) reg [3:0] fma_tag_d1;
	(* keep = "true", dont_touch = "true", extract_reset = "no", shreg_extract = "no" *) reg [3:0] fma_tag_d2_p, fma_tag_d2_n;
	(* keep = "true", dont_touch = "true", extract_reset = "no", shreg_extract = "no" *) reg [3:0] fma_tag_d3 [0:31];
	(* extract_reset = "no", shreg_extract = "no" *) reg [8:1] fma_vld_pipe;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0] fma_vld_8_pre;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] fma_vld_8r;
	(* extract_reset = "no", shreg_extract = "no" *) reg [3:0] fma_tag_pipe [1:8];
	(* keep = "true", dont_touch = "true", extract_reset = "no", shreg_extract = "no" *) reg [15:0] fma_tag_8_pre;
	(* keep = "true", dont_touch = "true", extract_reset = "no", shreg_extract = "no" *) reg [63:0] fma_tag_8r, fma_tag_8r_n;
	wire fma_in_vld = vldv && (opv == OP_FMA);
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			fma_vld_pipe  <= 8'd0;
			fma_vld_8_pre <= 4'b1010;
			fma_vld_8r    <= 16'hF0F0;
		end else begin
			fma_vld_pipe  <= {fma_vld_pipe[7:1], fma_in_vld};
			fma_vld_8_pre <= {!fma_vld_pipe[7], fma_vld_pipe[7], !fma_vld_pipe[7], fma_vld_pipe[7]};
			fma_vld_8r    <= {{4{fma_vld_8_pre[3]}}, {4{fma_vld_8_pre[2]}}, {4{fma_vld_8_pre[1]}}, {4{fma_vld_8_pre[0]}}};
		end
	end
	always @(posedge clk) begin
		fma_tag_d1   <= aidv;
		fma_tag_d2_p <= fma_tag_d1;
		fma_tag_d2_n <= ~fma_tag_d1;
		for (i = 0; i < 32; i = i + 1)
			fma_tag_d3[i] <= i[0] ? fma_tag_d2_n : fma_tag_d2_p;
		fma_tag_pipe[1] <= aidv;
		for (i = 2; i <= 8; i = i + 1)
			fma_tag_pipe[i] <= fma_tag_pipe[i - 1];
		fma_tag_8_pre <= {4{fma_tag_pipe[7]}};
		for (i = 0; i < 16; i = i + 1) begin
			fma_tag_8r[i*4 +: 4]   <= fma_tag_8_pre[(i / 4)*4 +: 4];
			fma_tag_8r_n[i*4 +: 4] <= ~fma_tag_8_pre[(i / 4)*4 +: 4];
		end
	end
	wire [31:0] fma_c_val;
	generate
	for (gi = 0; gi < 32; gi = gi + 1) begin : g_fma_cval
		wire [3:0] tag_d3_w = gi[0] ? ~fma_tag_d3[gi] : fma_tag_d3[gi];
		assign fma_c_val[gi] = acc[{tag_d3_w, gi[4:0]}];
	end
	endgenerate

`ifndef SYNTH_ASIC
	(* keep_hierarchy = "yes" *)
`endif
	atg_tu_fma #(.TW(4)) fma (
		.clk(clk), .rst_n(rst_n), .i_vld(fma_in_vld), .i_tag(aidv),
		.i_a(wfv), .i_b(val), .c_vld(f_cvld), .c_tag(f_ctag), .c_val(fma_c_val),
		.rm(3'd0), .noc(1'b0),
		.r_vld(f_rvld), .r_tag(f_rtag), .r_val(f_r), .o_busy(f_busy), .o_busy_v(f_busy_v), .o_busy_v2(f_busy_v2)
	);

	/* busy: a step in the pipeline (replicated). */
	wire [15:0] busy_v  = f_busy0_v  | f_busy_v;
	wire [7:0]  busy_v2 = f_busy0_v2 | f_busy_v2;
	wire busy = busy_v[0];
	wire busy_v0_b, busy_v0_c, busy_v0_d, busy_v0_e;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bv0_b (.O(busy_v0_b), .I0(busy_v[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bv0_c (.O(busy_v0_c), .I0(busy_v[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bv0_d (.O(busy_v0_d), .I0(busy_v[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bv0_e (.O(busy_v0_e), .I0(busy_v[0]));
`else
	assign busy_v0_b = busy_v[0];
	assign busy_v0_c = busy_v[0];
	assign busy_v0_d = busy_v[0];
	assign busy_v0_e = busy_v[0];
`endif

	/* The result of lane kf (FIN takes the lanes one a cycle, using pre-fetched acc_kf_q). */
	reg [127:0] fin_raw;
	always @(*) begin
		for (m = 0; m < 4; m = m + 1) begin
			fin_raw[m*32 +: 8]       = (m[2:0] < ncomp_fin_r[(m*4 + 0)*3 +: 3]) ? acc_kf_q[m*32 +: 8]       : (m == 3 ? one[7:0]  : 8'd0);
			fin_raw[m*32 + 8 +: 8]   = (m[2:0] < ncomp_fin_r[(m*4 + 1)*3 +: 3]) ? acc_kf_q[m*32 + 8 +: 8]  : (m == 3 ? one[15:8]  : 8'd0);
			fin_raw[m*32 + 16 +: 8]  = (m[2:0] < ncomp_fin_r[(m*4 + 2)*3 +: 3]) ? acc_kf_q[m*32 + 16 +: 8] : (m == 3 ? one[23:16] : 8'd0);
			fin_raw[m*32 + 24 +: 8]  = (m[2:0] < ncomp_fin_r[(m*4 + 3)*3 +: 3]) ? acc_kf_q[m*32 + 24 +: 8] : (m == 3 ? one[31:24] : 8'd0);
		end
	end
	(* keep = "true" *) wire [127:0] fin = fin_raw;

	reg [127:0] fin_swz_raw;
	reg [127:0] fin_q_raw;
	reg [2:0] sc_0l, sc_0h, sc_1l, sc_1h, sc_2l, sc_2h, sc_3l, sc_3h;
	always @(*) begin
		for (m = 0; m < 4; m = m + 1) begin
			sc_0l = swz_fin_r[(m*8 + 0)*3 +: 3]; sc_0h = swz_fin_r[(m*8 + 1)*3 +: 3];
			sc_1l = swz_fin_r[(m*8 + 2)*3 +: 3]; sc_1h = swz_fin_r[(m*8 + 3)*3 +: 3];
			sc_2l = swz_fin_r[(m*8 + 4)*3 +: 3]; sc_2h = swz_fin_r[(m*8 + 5)*3 +: 3];
			sc_3l = swz_fin_r[(m*8 + 6)*3 +: 3]; sc_3h = swz_fin_r[(m*8 + 7)*3 +: 3];
			fin_swz_raw[m*32 + 0  +: 4] = sc_0l == 3'd1 ? 4'd0 : sc_0l == 3'd2 ? one[3:0]   : (sc_0l >= 3'd3 && sc_0l <= 3'd6) ? fin[{zsrc(sc_0l[1:0]), 5'd0}  +: 4] : fin[m*32 + 0  +: 4];
			fin_swz_raw[m*32 + 4  +: 4] = sc_0h == 3'd1 ? 4'd0 : sc_0h == 3'd2 ? one[7:4]   : (sc_0h >= 3'd3 && sc_0h <= 3'd6) ? fin[{zsrc(sc_0h[1:0]), 5'd4}  +: 4] : fin[m*32 + 4  +: 4];
			fin_swz_raw[m*32 + 8  +: 4] = sc_1l == 3'd1 ? 4'd0 : sc_1l == 3'd2 ? one[11:8]  : (sc_1l >= 3'd3 && sc_1l <= 3'd6) ? fin[{zsrc(sc_1l[1:0]), 5'd8}  +: 4] : fin[m*32 + 8  +: 4];
			fin_swz_raw[m*32 + 12 +: 4] = sc_1h == 3'd1 ? 4'd0 : sc_1h == 3'd2 ? one[15:12] : (sc_1h >= 3'd3 && sc_1h <= 3'd6) ? fin[{zsrc(sc_1h[1:0]), 5'd12} +: 4] : fin[m*32 + 12 +: 4];
			fin_swz_raw[m*32 + 16 +: 4] = sc_2l == 3'd1 ? 4'd0 : sc_2l == 3'd2 ? one[19:16] : (sc_2l >= 3'd3 && sc_2l <= 3'd6) ? fin[{zsrc(sc_2l[1:0]), 5'd16} +: 4] : fin[m*32 + 16 +: 4];
			fin_swz_raw[m*32 + 20 +: 4] = sc_2h == 3'd1 ? 4'd0 : sc_2h == 3'd2 ? one[23:20] : (sc_2h >= 3'd3 && sc_2h <= 3'd6) ? fin[{zsrc(sc_2h[1:0]), 5'd20} +: 4] : fin[m*32 + 20 +: 4];
			fin_swz_raw[m*32 + 24 +: 4] = sc_3l == 3'd1 ? 4'd0 : sc_3l == 3'd2 ? one[27:24] : (sc_3l >= 3'd3 && sc_3l <= 3'd6) ? fin[{zsrc(sc_3l[1:0]), 5'd24} +: 4] : fin[m*32 + 24 +: 4];
			fin_swz_raw[m*32 + 28 +: 4] = sc_3h == 3'd1 ? 4'd0 : sc_3h == 3'd2 ? one[31:28] : (sc_3h >= 3'd3 && sc_3h <= 3'd6) ? fin[{zsrc(sc_3h[1:0]), 5'd28} +: 4] : fin[m*32 + 28 +: 4];
		end
	end
	(* keep = "true" *) wire [127:0] fin_swz = fin_swz_raw;
	always @(*) begin
		for (i = 0; i < 16; i = i + 1) begin
			fin_q_raw[i*8 +: 8] = !mask_fin_r[{i[3:0], kf_fin_r[i*2 +: 2]}] ? 8'd0 :
				gathq_fin_r[i] ? acc_kf_q[i*8 +: 8] : fin_swz[i*8 +: 8];
		end
	end
	(* keep = "true" *) wire [127:0] fin_q = fin_q_raw;

	reg mid;	/* a pass with more to follow taken, its last not yet */

	/* ld: st is IDLE (its own register, replicated: it enables the pass's
	 * fields, about 800 registers) */
	(* max_fanout = 16 *) reg ld;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg ld_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [63:0] ld_s;
	wire [7:0] ld_n_g;
	genvar gld;
	generate
	for (gld = 0; gld < 8; gld = gld + 1) begin : g_ld_n
		wire [2:0] st_ld_s = st_ld_r[(gld / 2)*3 +: 3];
		wire lastc_ld_s = gathq_lastc_e_r || (c_f == ncm1_f);
		wire pre_ld_done = (st_ld_s == RUN) && !rem_empty_ld_r[gld] && rol_ld_r[gld] && lastc_ld_s;
		assign ld_n_g[gld] = (st_ld_s == IDLE) ? (ld_b && !tc_valid) :
			(st_ld_s == RUN && (rem_empty_ld_r[gld] || (pre_ld_done && !haz_fma_4))) ? more_ld_r :
			(st_ld_s == OUT) ? tr_ready_b2 : ld_b;
	end
	endgenerate
	wire ld_n = ld_n_g[0];

	assign tc_ready = ld;
	assign tr_valid = st_out_r == OUT;
	assign idle = ld_b && !mid;

	/* The pass's fields, taken in every cycle of IDLE (the enables do not
	 * wait for tc_valid). */
	always @(posedge clk) begin
		for (i = 0; i < 32; i = i + 1)
			if (ld_s[i])
				tx[i*16 +: 16] <= tc_texels[i*16 +: 16];
		for (i = 0; i < 8; i = i + 1)
			if (ld_s[32 + i])
				wts[i*16 +: 16] <= tc_wts[i*16 +: 16];
		if (ld_s[40])
			bd <= tc_bord;
		if (ld_s[41])
			lo[15:0] <= tc_lo[15:0];
		if (ld_s[42])
			lo[31:16] <= tc_lo[31:16];
		if (ld_s[44]) begin
			ctl_clr_p <= !tc_ctl[5];
			ctl_clr_n <= tc_ctl[5];
		end
		if (ld_s[47])
			gath_b_r <= tc_ctl[13];
		for (i = 0; i < 16; i = i + 1)
			if (ld_s[43 + i])
				ctl[i*3 +: 3] <= tc_ctl[i*3 +: 3];
		if (ld_s[59])
			ctl[49:48] <= tc_ctl[49:48];
		if (ld_s[60]) begin
			mask_wk_0 <= tc_mask;
			mask_wk_1 <= tc_mask;
			mask_wk_2 <= tc_mask;
			tr_last   <= tc_last;
		end
		if (ld_s[63]) begin
			mask_wk_3    <= tc_mask;
			mask_fin_a_r <= tc_mask;
			mask_fin_b_r <= tc_mask;
		end
		if (ld_s[61])
			tr_tag[7:0] <= tc_tag[7:0];
		if (ld_s[62])
			tr_tag[15:8] <= tc_tag[15:8];
	end

	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [7:0] op_gath_wrv_lo_r, op_gath_wrv_hi_r;
	always @(posedge clk) begin
		op_gath_wrv_lo_r <= {8{meta_pre[11:10] == OP_GATH}};
		op_gath_wrv_hi_r <= {8{meta_pre[11:10] == OP_GATH}};
	end
	(* keep = "true" *) wire [31:0] wrv_val_lo, wrv_val_hi;
	genvar gw;
	generate
	for (gw = 0; gw < 8; gw = gw + 1) begin : g_wrv
		assign wrv_val_lo[gw*4 +: 4] = op_gath_wrv_lo_r[gw] ? gval[gw*4 +: 4] : val_w[gw*4 +: 4];
		assign wrv_val_hi[gw*4 +: 4] = op_gath_wrv_hi_r[gw] ? gval[gw*4 +: 4] : val_w[gw*4 +: 4];
	end
	endgenerate
	(* keep = "true", dont_touch = "true" *) reg [15:0] acc_clr_p0, acc_clr_n0, acc_clr_p1, acc_clr_n1;
	(* keep = "true", dont_touch = "true" *) reg [15:0] acc_wrv_p0, acc_wrv_n0, acc_wrv_p1, acc_wrv_n1;
	(* keep = "true", dont_touch = "true" *) reg [15:0] acc_fma_p0l, acc_fma_p0h, acc_fma_n0l, acc_fma_n0h;
	(* keep = "true", dont_touch = "true" *) reg [15:0] acc_fma_p1l, acc_fma_p1h, acc_fma_n1l, acc_fma_n1h;
	(* keep = "true", dont_touch = "true" *) reg [7:0] fin_we_p0, fin_we_n1, fin_we_p2, fin_we_n3;
	(* keep = "true", dont_touch = "true" *) reg [17:0] load_ce_r;
	(* keep = "true", dont_touch = "true" *) reg [91:0] load1_ce_r;
	(* keep = "true", dont_touch = "true" *) reg [15:0] fin_ce_r, fin_ce_kf_r, kfl_ce_r;
	wire wrv_pre = vldv_pre && (meta_pre[11:10] != OP_FMA);
	wire [3:0] aid_pre = meta_pre[7:4];
	(* keep = "true" *) wire [3:0] aid_dec_lo = {aid_pre[1:0] == 2'd3, aid_pre[1:0] == 2'd2, aid_pre[1:0] == 2'd1, aid_pre[1:0] == 2'd0};
	(* keep = "true" *) wire [3:0] aid_dec_hi = {aid_pre[3:2] == 2'd3, aid_pre[3:2] == 2'd2, aid_pre[3:2] == 2'd1, aid_pre[3:2] == 2'd0};
	wire fma_vld_9 = fma_vld_pipe[8];
	wire [3:0] fma_tag_9 = fma_tag_pipe[8];
	wire [15:0] drain_ce_g;
	(* keep = "true" *) wire [15:0] acc_kf_ce, kf1h_ce;
	genvar ga;
	generate
	for (ga = 0; ga < 16; ga = ga + 1) begin : g_drain_ce
		assign drain_ce_g[ga] = (st_drain_r[ga*3 +: 3] == DRAIN) && !busy_v[8 + (ga / 4)];
		assign acc_kf_ce[ga]  = drain_ce_g[ga] || fin_ce_r[ga];
		assign kf1h_ce[ga]    = drain_ce_g[ga] || fin_ce_kf_r[ga];
	end
	endgenerate
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			acc_clr_p0 <= 16'd0; acc_clr_n0 <= 16'hFFFF; acc_clr_p1 <= 16'd0; acc_clr_n1 <= 16'hFFFF;
			acc_wrv_p0 <= 16'd0; acc_wrv_n0 <= 16'hFFFF; acc_wrv_p1 <= 16'd0; acc_wrv_n1 <= 16'hFFFF;
			acc_fma_p0l <= 16'd0; acc_fma_p0h <= 16'd0; acc_fma_n0l <= 16'hFFFF; acc_fma_n0h <= 16'hFFFF;
			acc_fma_p1l <= 16'd0; acc_fma_p1h <= 16'd0; acc_fma_n1l <= 16'hFFFF; acc_fma_n1h <= 16'hFFFF;
			fin_we_p0 <= 8'd0; fin_we_n1 <= 8'hFF; fin_we_p2 <= 8'd0; fin_we_n3 <= 8'hFF;
			load_ce_r   <= 18'h3FFC0;
			load1_ce_r  <= {46{2'b10}};
			fin_ce_r    <= 16'd0;
			fin_ce_kf_r <= 16'd0;
			kfl_ce_r    <= 16'd0;
		end else begin
			load_ce_r[5:0]  <= (st == IDLE && tc_valid) ? 6'h3F : 6'd0;
			load_ce_r[17:6] <= (st == IDLE && tc_valid) ? 12'd0 : 12'hFFF;
			for (i = 0; i < 92; i = i + 1)
				load1_ce_r[i] <= (i[0] ? load_ce_r[7 + (i / 10)] : ~load_ce_r[7 + (i / 10)]);
			for (i = 0; i < 16; i = i + 1)
				kfl_ce_r[i] <= ((30 + i / 2) % 2) != 0 ? !load1_ce_r[30 + (i / 2)] : load1_ce_r[30 + (i / 2)];
			acc_clr_p0[7:0]   <= {8{load1_ce_r[30]  && ctl_clr_p}};
			acc_clr_p0[15:8]  <= {8{!load1_ce_r[31] && ctl_clr_p}};
			acc_clr_n0[7:0]   <= {8{!load1_ce_r[32] || ctl_clr_n}};
			acc_clr_n0[15:8]  <= {8{load1_ce_r[33]  || ctl_clr_n}};
			acc_clr_p1[7:0]   <= {8{load1_ce_r[34]  && !ctl[5]}};
			acc_clr_p1[15:8]  <= {8{!load1_ce_r[35] && !ctl[5]}};
			acc_clr_n1[7:0]   <= {8{!load1_ce_r[36] || ctl[5]}};
			acc_clr_n1[15:8]  <= {8{load1_ce_r[37]  || ctl[5]}};
			for (i = 0; i < 16; i = i + 1) begin
				acc_wrv_p0[i] <= wrv_pre_w[0] && aid_dec_hi[i / 4] && aid_dec_lo[i % 4];
				acc_wrv_n0[i] <= wrv_pre_w[1] || !(aid_dec_hi[i / 4] && aid_dec_lo[i % 4]);
				acc_wrv_p1[i] <= wrv_pre_w[2] && aid_dec_hi[i / 4] && aid_dec_lo[i % 4];
				acc_wrv_n1[i] <= wrv_pre_w[3] || !(aid_dec_hi[i / 4] && aid_dec_lo[i % 4]);
				acc_fma_p0l[i] <= fma_vld_8r[0 + (i / 8)]  && (fma_tag_8r[(0 + (i / 4))*4 +: 4]   == i[3:0]);
				acc_fma_p0h[i] <= fma_vld_8r[2 + (i / 8)]  && (fma_tag_8r[(4 + (i / 4))*4 +: 4]   == i[3:0]);
				acc_fma_n0l[i] <= fma_vld_8r[4 + (i / 8)]  || (fma_tag_8r_n[(0 + (i / 4))*4 +: 4] != (~i[3:0]));
				acc_fma_n0h[i] <= fma_vld_8r[6 + (i / 8)]  || (fma_tag_8r_n[(4 + (i / 4))*4 +: 4] != (~i[3:0]));
				acc_fma_p1l[i] <= fma_vld_8r[8 + (i / 8)]  && (fma_tag_8r[(8 + (i / 4))*4 +: 4]   == i[3:0]);
				acc_fma_p1h[i] <= fma_vld_8r[10 + (i / 8)] && (fma_tag_8r[(12 + (i / 4))*4 +: 4]  == i[3:0]);
				acc_fma_n1l[i] <= fma_vld_8r[12 + (i / 8)] || (fma_tag_8r_n[(8 + (i / 4))*4 +: 4] != (~i[3:0]));
				acc_fma_n1h[i] <= fma_vld_8r[14 + (i / 8)] || (fma_tag_8r_n[(12 + (i / 4))*4 +: 4] != (~i[3:0]));
			end
			fin_we_p0 <= (st_fwe_r == DRAIN && !busy_v2[0])      ? 8'hFF : 8'h00;
			fin_we_n1 <= (st_fin_p_r[8] && kf == 2'd0)           ? 8'h00 : 8'hFF;
			fin_we_p2 <= (st_fin_p_r[9] && kf_fin_c_d == 2'd1)     ? 8'hFF : 8'h00;
			fin_we_n3 <= (st_fin_p_r[10] && kf_fin_d == 2'd2)    ? 8'h00 : 8'hFF;
			if (st_drain_r[0*3 +: 3] == DRAIN && !busy_v2[1])
				fin_ce_r[7:0] <= 8'hFF;
			else if (!st_fin_p_r[0] || (st_fin_p_r[0] && kf == 2'd3))
				fin_ce_r[7:0] <= 8'd0;
			if (st_drain_r[1*3 +: 3] == DRAIN && !busy_v2[2])
				fin_ce_r[15:8] <= 8'hFF;
			else if (!st_fin_p_r[1] || (st_fin_p_r[1] && kf_fin_c_d == 2'd3))
				fin_ce_r[15:8] <= 8'd0;
			if (st_drain_r[2*3 +: 3] == DRAIN && !busy_v[14])
				fin_ce_kf_r[7:0] <= 8'hFF;
			else if (!st_fin_p_r[2] || (st_fin_p_r[2] && kf_fin_e == 2'd3))
				fin_ce_kf_r[7:0] <= 8'd0;
			if (st_drain_r[3*3 +: 3] == DRAIN && !busy_v[15])
				fin_ce_kf_r[15:8] <= 8'hFF;
			else if (!st_fin_p_r[3] || (st_fin_p_r[3] && kf_fin_f == 2'd3))
				fin_ce_kf_r[15:8] <= 8'd0;
		end
	end

	wire [3:0] rem_ld_a = { !load1_ce_r[41], load1_ce_r[40], !load1_ce_r[39], load1_ce_r[38] };
	wire [3:0] rem_ld_b = { !load1_ce_r[45], load1_ce_r[44], !load1_ce_r[43], load1_ce_r[42] };
	wire [3:0] rem_ld_c = { !load1_ce_r[49], load1_ce_r[48], !load1_ce_r[47], load1_ce_r[46] };
	wire [3:0] rem_ld_d = { !load1_ce_r[53], load1_ce_r[52], !load1_ce_r[51], load1_ce_r[50] };
	wire [3:0] rem_ld_e = { !load1_ce_r[57], load1_ce_r[56], !load1_ce_r[55], load1_ce_r[54] };
	reg st_rem_is_run_r;
`ifdef SYNTH_KINTEX7
	wire rem_run_pre   = st_rem_is_run_r && !rem_empty_dr_r && !rol_dr_r && lastc_c && st_iss_is_run_r[2] && !rem_empty_iss_r[2];
	wire rem_run_b_pre = st_ld_is_run_r[0] && !rem_empty_ld_r[5] && !rol_ld_r[5] && lastc_c && st_iss_is_run_r[6] && !rem_empty_iss_r[6];
	wire rem_run_c_pre = st_ld_is_run_r[1] && !rem_empty_ld_r[4] && !rol_ld_r[4] && lastc_c && st_iss_is_run_r[6] && !rem_empty_iss_r[6];
	wire rem_run_d_pre = st_ld_is_run_r[2] && !rem_empty_ld_r[6] && !rol_ld_r[6] && lastc_c && st_iss_is_run_r[6] && !rem_empty_iss_r[6];
	wire rem_run_e_pre = st_ld_is_run_r[3] && !rem_empty_ld_r[7] && !rol_ld_r[7] && lastc_c && st_iss_is_run_r[6] && !rem_empty_iss_r[6];
	(* dont_touch = "true" *) wire [3:0] rem_ce_a, rem_ce_b, rem_ce_c, rem_ce_d, rem_ce_e;
	genvar grem_a;
	generate
	for (grem_a = 0; grem_a < 4; grem_a = grem_a + 1) begin : g_rem_cea
		(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(16'hAAEA)) u_rca (.I0(rem_ld_a[grem_a]), .I1(rem_run_pre),   .I2(haz_mode_0_r), .I3(haz), .O(rem_ce_a[grem_a]));
		(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(16'hAAEA)) u_rcb (.I0(rem_ld_b[grem_a]), .I1(rem_run_b_pre), .I2(haz_mode_1_r), .I3(haz), .O(rem_ce_b[grem_a]));
		(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(16'hAAEA)) u_rcc (.I0(rem_ld_c[grem_a]), .I1(rem_run_c_pre), .I2(haz_mode_1_r), .I3(haz), .O(rem_ce_c[grem_a]));
		(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(16'hAAEA)) u_rcd (.I0(rem_ld_d[grem_a]), .I1(rem_run_d_pre), .I2(haz_mode_1_r), .I3(haz_2), .O(rem_ce_d[grem_a]));
		(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(16'hAAEA)) u_rce (.I0(rem_ld_e[grem_a]), .I1(rem_run_e_pre), .I2(haz_mode_1_r), .I3(haz_2), .O(rem_ce_e[grem_a]));
	end
	endgenerate
`else
	wire rem_run_en = st_rem_is_run_r && !rem_empty_dr_r && issue_v[2] && !rol_dr_r && lastc_c;
	wire rem_run_b  = st_ld_is_run_r[0] && !rem_empty_ld_r[5] && issue_v[6] && !rol_ld_r[5] && lastc_c;
	wire rem_run_c  = st_ld_is_run_r[1] && !rem_empty_ld_r[4] && issue_v[6] && !rol_ld_r[4] && lastc_c;
	wire rem_run_d  = st_ld_is_run_r[2] && !rem_empty_ld_r[6] && issue_v[6] && !rol_ld_r[6] && lastc_c;
	wire rem_run_e  = st_ld_is_run_r[3] && !rem_empty_ld_r[7] && issue_v[6] && !rol_ld_r[7] && lastc_c;
	(* dont_touch = "true" *) wire [3:0] rem_ce_a = rem_ld_a | {4{rem_run_en}};
	(* dont_touch = "true" *) wire [3:0] rem_ce_b = rem_ld_b | {4{rem_run_b}};
	(* dont_touch = "true" *) wire [3:0] rem_ce_c = rem_ld_c | {4{rem_run_c}};
	(* dont_touch = "true" *) wire [3:0] rem_ce_d = rem_ld_d | {4{rem_run_d}};
	(* dont_touch = "true" *) wire [3:0] rem_ce_e = rem_ld_e | {4{rem_run_e}};
`endif
	wire [25:0] cur_ce_s;
	wire [3:0] cur_ik_tx_ce;
	genvar gcur;
	generate
	for (gcur = 0; gcur < 26; gcur = gcur + 1) begin : g_cur_ce
		wire [2:0] st_c = st_cur_r[gcur*3 +: 3];
		wire lastc_cur = (gcur < 10) ? lastc_cur_lo : lastc_cur_hi;
		localparam [3:0] CUR_IDX = (gcur >= 22) ? (gcur[3:0] + 4'd6) : gcur[3:0];
		wire re_cur = rem_empty_cur_r[CUR_IDX];
		wire rl_cur = rol_cur_r[CUR_IDX];
		wire pre_ce_c = (st_c == RUN) && !re_cur && !rl_cur && lastc_cur;
		assign cur_ce_s[gcur] = (st_c == LOAD2) || (pre_ce_c && ((gcur < 10) ? !haz_fma_2 : (gcur < 18) ? !haz_fma_3 : !haz_fma_3b));
	end
	for (gcur = 0; gcur < 4; gcur = gcur + 1) begin : g_cur_tx_ce
		assign cur_ik_tx_ce[gcur] = cur_ce_s[6 + gcur];
	end
	endgenerate
	wire [15:0] rem_nxt, rem_nxt_b, rem_nxt_c, rem_nxt_d, rem_nxt_e;
	generate
	for (ga = 0; ga < 4; ga = ga + 1) begin : g_rem_nxt
		assign rem_nxt[ga*4 +: 4]   = rem_ld_a[ga] ? wk[ga*4 +: 4] : rem_n[ga*4 +: 4];
		assign rem_nxt_b[ga*4 +: 4] = rem_ld_b[ga] ? wk[ga*4 +: 4] : rem_b_n_nxt[ga*4 +: 4];
		assign rem_nxt_c[ga*4 +: 4] = rem_ld_c[ga] ? wk[ga*4 +: 4] : rem_c_n_nxt[ga*4 +: 4];
		assign rem_nxt_d[ga*4 +: 4] = rem_ld_d[ga] ? wk[ga*4 +: 4] : rem_d_n_nxt[ga*4 +: 4];
		assign rem_nxt_e[ga*4 +: 4] = rem_ld_e[ga] ? wk[ga*4 +: 4] : rem_e_n_nxt[ga*4 +: 4];
	end
	endgenerate
`ifdef SYNTH_KINTEX7
	(* keep = "true" *) wire [15:0] rem_in_main = rem & (~cur1 | {16{st_cur_r[16*3 +: 3] == LOAD2}});
	(* keep = "true" *) wire [15:0] rem_in_slw  = rem & (~cur1 | {16{st_cur_r[17*3 +: 3] == LOAD2}});
	(* keep = "true" *) wire [15:0] rem_in_wt   = rem & (~cur1 | {16{st_cur_r[18*3 +: 3] == LOAD2}});
	wire [3:0]  cur_nxt     = prio16(rem_in_main);
	wire [3:0]  cur_nxt_slw = prio16(rem_in_slw);
	wire [3:0]  cur_nxt_wt  = prio16(rem_in_wt);
`else
`ifdef SYNTH_KINTEX7
	wire st_cur_53_b;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_sc53b (.O(st_cur_53_b), .I0(st_cur_r[17*3 + 2]));
	wire [2:0] st_cur_slw_b = {st_cur_53_b, st_cur_r[17*3 +: 2]};
`else
	wire [2:0] st_cur_slw_b = st_cur_r[17*3 +: 3];
`endif
	wire [3:0]  cur_nxt     = (st_cur_r[16*3 +: 3] == LOAD2) ? prio16(rem)       : prio16(rem_n);
	wire [3:0]  cur_nxt_slw = (st_cur_slw_b == LOAD2)        ? prio16(rem)       : prio16(rem_n);
	wire [3:0]  cur_nxt_wt  = (st_cur_r[18*3 +: 3] == LOAD2) ? prio16(rem)       : prio16(rem_n);
`endif
	wire [3:0]  cur_nxt_b   = (st_cur_r[26*3 +: 3] == LOAD2) ? prio16(rem_b_cur) : prio16(rem_b_n_nxt);
	wire [3:0]  cur_nxt_c   = (st_cur_r[10*3 +: 3] == LOAD2) ? prio16(rem_c_cur) : prio16(rem_c_n_nxt);
	wire [3:0]  cur_nxt_d   = (st_cur_r[8*3 +: 3] == LOAD2)  ? prio16(rem_d_cur) : prio16(rem_d_n_nxt);
	wire [3:0]  cur_nxt_e   = (st_cur_r[9*3 +: 3] == LOAD2)  ? prio16(rem_e_cur) : prio16(rem_e_n_nxt);
	wire [15:0] cur1_oh_w0 = (st_cur_r[19*3 +: 3] == LOAD2) ? first_onehot16(rem) : first_onehot16(rem_n);
	wire [15:0] cur1_oh_w1 = (st_cur_r[20*3 +: 3] == LOAD2) ? first_onehot16(rem) : first_onehot16(rem_n);
	(* keep = "true" *) wire [15:0] rem_in_cur1_2 = rem & (~cur1 | {16{st_cur_r[21*3 +: 3] == LOAD2}});
	wire [15:0] cur1_oh_w2 = first_onehot16(rem_in_cur1_2);
	wire [7:0]  cur1_nxt_lo    = cur1_oh_w0[7:0];
	wire [3:0]  cur1_nxt_hi_lo = cur1_oh_w1[11:8];
	wire [3:0]  cur1_nxt_hi_hi = cur1_oh_w2[15:12];
	wire        rol_nxt     = (st_cur_r[16*3 +: 3] == LOAD2) ? is_one_left16(rem) : is_one_left16(rem_n);
	wire        rol_nxt_b   = (st_cur_r[14*3 +: 3] == LOAD2) ? is_one_left16(rem_b_cur) : is_one_left16(rem_b_n_nxt);
	wire        rol_nxt_c   = (st_cur_r[15*3 +: 3] == LOAD2) ? is_one_left16(rem_c_cur) : is_one_left16(rem_c_n_nxt);
	wire        rol_nxt_d   = (st_cur_r[13*3 +: 3] == LOAD2) ? is_one_left16(rem_d_cur) : is_one_left16(rem_d_n_nxt);

	/* 16 independent FIN 1-hot updaters (8 FFs per enable, initialized to 4'b0001 in LOAD2) */
	genvar gkf;
	generate
	for (gkf = 0; gkf < 16; gkf = gkf + 1) begin : g_kf1h
		wire l_hit = kfl_ce_r[gkf];
		always @(posedge clk or posedge rst_inv) begin
			if (rst_inv) begin
				kf_1h_r[gkf*2 + 0] <= 4'b0001;
				kf_1h_r[gkf*2 + 1] <= 4'b0001;
			end else if (l_hit) begin
				kf_1h_r[gkf*2 + 0] <= 4'b0001;
				kf_1h_r[gkf*2 + 1] <= 4'b0001;
			end else if (kf1h_ce[gkf]) begin
				kf_1h_r[gkf*2 + 0] <= {kf_1h_r[gkf*2 + 0][2:0], kf_1h_r[gkf*2 + 0][3]};
				kf_1h_r[gkf*2 + 1] <= {kf_1h_r[gkf*2 + 1][2:0], kf_1h_r[gkf*2 + 1][3]};
			end
		end
	end
	endgenerate

	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			st <= IDLE;
			st_c_r <= IDLE;
			st_c_haz_r <= IDLE; st_c_haz_b_r <= IDLE;
			st_c_cfg_r <= IDLE;
			st_c_b_r <= IDLE;
			st_rem_r <= IDLE;
			st_rem_is_run_r <= 1'b0;
			st_kf_r <= IDLE;
			st_kf_c_r <= IDLE; st_kf_c_b_r <= IDLE;
			st_kf_b_r <= IDLE;
			st_finp_r <= IDLE;
			st_kfr_r <= {4{IDLE}};
			st_fwe_r <= IDLE;
			st_out_r <= IDLE;
			st_iss_r <= {12{IDLE}};
			st_iss_is_run_r <= 12'd0;
			st_cur_r <= {27{IDLE}};
			st_ld_r  <= {4{IDLE}};
			st_ld_is_run_r <= 4'd0;
			st_drain_r <= {16{IDLE}};
			st_fin_p_r <= 11'd0;
			ld <= 1'b1; ld_b <= 1'b1;
			ld_s <= {64{1'b1}};
			mid <= 1'b0;
			hist <= 30'd0;
			hist_b_r <= 6'd0;
			haz_0to6_q <= 16'd0;
			haz_0to6_b_q <= 16'd0;
			haz_0to6_fb_q <= 16'd0;
			rem_empty <= 1'b1;
			rem_empty_kfr_r <= 1'b1;
			rem_empty_iss_r <= 12'hFFF;
			rem_empty_cur_r <= 16'hFFFF;
			rem_empty_ld_r  <= 8'hFF;
			rem_empty_dr_r   <= 1'b1;
			rem_empty_dr_a2_r <= 1'b1; rem_empty_dr_b_r <= 1'b1;
			rem_empty_dr_c_r <= 1'b1;
			rol_cur_r <= 16'd0;
			rol_ld_r  <= 8'd0;
			rol_dr_r  <= 1'b0;
			c <= 2'd0; c_b <= 2'd0; c_c <= 2'd0; c_d <= 2'd0; c_e <= 2'd0; c_f <= 2'd0; c_g <= 2'd0; c_h <= 2'd0;
			kf <= 2'd0;
			kf_b <= 2'd0;
			kf_c <= 2'd0;
			kf_fin_c <= 2'd0;
			kf_fin_c_b <= 2'd0;
			kf_fin_c_c <= 2'd0;
			kf_fin_c_d <= 2'd0;
			kf_fin_d <= 2'd0;
			kf_fin_d_b <= 2'd0;
			kf_fin_d_c <= 2'd0;
			kf_fin_d_d <= 2'd0;
			kf_fin_d_e <= 2'd0;
			kf_fin_d_f <= 2'd0;
			kf_fin_e <= 2'd0;
			kf_fin_f <= 2'd0;
			kf_fin_f_b <= 2'd0;
			kf_fin_g <= 2'd0; kf_fin_g_b <= 2'd0;
			kf_fin_h <= 2'd0;
			kf_fin_r <= 32'd0;
		end else begin
			ld <= ld_n; ld_b <= ld_n;
			for (i = 0; i < 64; i = i + 1)
				ld_s[i] <= ld_n_g[i / 8];
			if (load_ce_r[0])
				mid <= ctl[4];
			hist <= {hist[24:0], haz_push_hist, aid_hist};
			hist_b_r <= {hist_b_r[4:0], haz_push_hist};
			for (i = 0; i < 8; i = i + 1) begin
				haz_0to6_q[i] <= (hist_go_a0 && (cur_haz_q_lo_r == i[3:2]) && (c_b == i[1:0]) && !haz_0to6_q[i]) ||
				                 (hist_b_r[0] && hist[3:0]   == i[3:0]) ||
				                 (hist_b_r[1] && hist[8:5]   == i[3:0]) ||
				                 (hist_b_r[2] && hist[13:10] == i[3:0]) ||
				                 (hist_b_r[3] && hist[18:15] == i[3:0]) ||
				                 (hist_b_r[4] && hist[23:20] == i[3:0]) ||
				                 (hist_b_r[5] && hist[28:25] == i[3:0]);
				haz_0to6_b_q[i] <= (hist_go_b0 && (cur_haz_qb_lo_r == i[3:2]) && (c_f == i[1:0]) && !haz_0to6_b_q[i]) ||
				                   (hist_b_r[0] && hist[3:0]   == i[3:0]) ||
				                   (hist_b_r[1] && hist[8:5]   == i[3:0]) ||
				                   (hist_b_r[2] && hist[13:10] == i[3:0]) ||
				                   (hist_b_r[3] && hist[18:15] == i[3:0]) ||
				                   (hist_b_r[4] && hist[23:20] == i[3:0]) ||
				                   (hist_b_r[5] && hist[28:25] == i[3:0]);
				haz_0to6_fb_q[i] <= (hist_go_fb0 && (cur_haz_qfb_lo_r == i[3:2]) && (c_g == i[1:0]) && !haz_0to6_fb_q[i]) ||
				                    (hist_b_r[0] && hist[3:0]   == i[3:0]) ||
				                    (hist_b_r[1] && hist[8:5]   == i[3:0]) ||
				                    (hist_b_r[2] && hist[13:10] == i[3:0]) ||
				                    (hist_b_r[3] && hist[18:15] == i[3:0]) ||
				                    (hist_b_r[4] && hist[23:20] == i[3:0]) ||
				                    (hist_b_r[5] && hist[28:25] == i[3:0]);
			end
			for (i = 8; i < 16; i = i + 1) begin
				haz_0to6_q[i] <= (hist_go_a1 && (cur_haz_q_hi_r == i[3:2]) && (c_b == i[1:0]) && !haz_0to6_q[i]) ||
				                 (hist[4]  && hist[3:0]   == i[3:0]) ||
				                 (hist[9]  && hist[8:5]   == i[3:0]) ||
				                 (hist[14] && hist[13:10] == i[3:0]) ||
				                 (hist[19] && hist[18:15] == i[3:0]) ||
				                 (hist[24] && hist[23:20] == i[3:0]) ||
				                 (hist[29] && hist[28:25] == i[3:0]);
				haz_0to6_b_q[i] <= (hist_go_b1 && (cur_haz_qb_hi_r == i[3:2]) && (c_f == i[1:0]) && !haz_0to6_b_q[i]) ||
				                   (hist[4]  && hist[3:0]   == i[3:0]) ||
				                   (hist[9]  && hist[8:5]   == i[3:0]) ||
				                   (hist[14] && hist[13:10] == i[3:0]) ||
				                   (hist[19] && hist[18:15] == i[3:0]) ||
				                   (hist[24] && hist[23:20] == i[3:0]) ||
				                   (hist[29] && hist[28:25] == i[3:0]);
				haz_0to6_fb_q[i] <= (hist_go_fb1 && (cur_haz_qfb_hi_r == i[3:2]) && (c_g == i[1:0]) && !haz_0to6_fb_q[i]) ||
				                    (hist[4]  && hist[3:0]   == i[3:0]) ||
				                    (hist[9]  && hist[8:5]   == i[3:0]) ||
				                    (hist[14] && hist[13:10] == i[3:0]) ||
				                    (hist[19] && hist[18:15] == i[3:0]) ||
				                    (hist[24] && hist[23:20] == i[3:0]) ||
				                    (hist[29] && hist[28:25] == i[3:0]);
			end
			if (cur_ce_s[14]) rol_cur_r[7:0]  <= {8{rol_nxt_b}};
			if (cur_ce_s[15]) rol_cur_r[15:8] <= {8{rol_nxt_c}};
			if (cur_ce_s[13]) rol_ld_r        <= {8{rol_nxt_d}};
			if (cur_ce_s[12]) rol_dr_r        <= rol_nxt_c;
`ifdef SYNTH_KINTEX7
			begin : p_st_k7
				reg st_run_exit_pre, st_run_0, st_run_2, st_nonrun_0, st_nonrun_2;
				st_run_exit_pre = st_iss_is_run_r[1] && !rem_empty_iss_r[1] && rem_one_left && lastc;
				st_run_0 = (st == RUN) && !more_main_r && (rem_empty || (st_run_exit_pre && !(haz_mode_0_r && haz)));
				st_run_2 = (st == RUN) && !(more_main_r && (rem_empty || (st_run_exit_pre && !(haz_mode_0_r && haz))));
				st_nonrun_0 = (st == IDLE && tc_valid) || (st == LOAD1) || ((st == DRAIN) && !busy_v[0]) || ((st == FIN) && (kf == 2'd3)) || ((st == OUT) && !tr_ready_b0);
				st_nonrun_2 = (st == LOAD2) || (st == DRAIN) || (st == FIN) || ((st == OUT) && !tr_ready_b0);
				st[0] <= st_nonrun_0 || st_run_0;
				st[1] <= (st == LOAD) || (st == LOAD1) || ((st == DRAIN) && !busy_v[0]) || (st == FIN) || ((st == OUT) && !tr_ready_b0);
				st[2] <= st_nonrun_2 || st_run_2;
			end
`else
			case (st)
			IDLE: if (tc_valid) st <= LOAD;
			LOAD:  st <= LOAD1;
			LOAD1: st <= LOAD2;
			LOAD2: st <= RUN;
			RUN:   if (rem_empty || (issue_v[1] && rem_one_left && lastc)) st <= more_main_r ? IDLE : DRAIN;
			DRAIN: if (!busy_v[0]) st <= FIN;
			FIN:   if (kf == 2'd3) st <= OUT;
			default: if (tr_ready_b0) st <= IDLE;
			endcase
`endif
			case (st_c_r)
			IDLE:  if (load1_ce_r[58]) st_c_r <= LOAD2;
			LOAD2: begin c <= 2'd0; c_b <= 2'd0; st_c_r <= RUN; end
			RUN:   begin
			       if (rem_empty || (issue_v[2] && rem_one_left && lastc)) st_c_r <= more_main_b_r ? IDLE : DRAIN;
			       if (!rem_empty && issue_v[2]) begin c <= lastc ? 2'd0 : c_inc; c_b <= lastc_b ? 2'd0 : c_b_inc; end
			       end
			DRAIN: if (!busy_v0_b) st_c_r <= FIN;
			FIN:   if (kf_fin_c_b == 2'd3) st_c_r <= IDLE;
			default: st_c_r <= IDLE;
			endcase
			case (st_c_haz_r)
			IDLE:  if (load1_ce_r[58]) st_c_haz_r <= LOAD2;
			LOAD2: begin c_haz_r <= 2'd0; c_haz_b_r <= 2'd0; c_haz_c_r <= 2'd0; c_haz_d_r <= 2'd0; st_c_haz_r <= RUN; end
			RUN:   begin
			       if (rem_empty || (issue_v[3] && rem_one_left && lastc)) st_c_haz_r <= more_main_b_r ? IDLE : DRAIN;
			       if (!rem_empty && issue_v[3]) begin c_haz_r <= lastc ? 2'd0 : c_inc; c_haz_b_r <= lastc ? 2'd0 : c_inc; c_haz_c_r <= lastc ? 2'd0 : c_inc; c_haz_d_r <= lastc ? 2'd0 : c_inc; end
			       end
			DRAIN: if (!busy_v0_b) st_c_haz_r <= FIN;
			FIN:   if (kf_fin_c_b == 2'd3) st_c_haz_r <= IDLE;
			default: st_c_haz_r <= IDLE;
			endcase
			case (st_c_haz_b_r)
			IDLE:  if (load1_ce_r[58]) st_c_haz_b_r <= LOAD2;
			LOAD2: begin c_haz2_r <= 2'd0; st_c_haz_b_r <= RUN; end
			RUN:   begin
			       if (rem_empty || (issue_v[3] && rem_one_left && lastc)) st_c_haz_b_r <= more_main_b_r ? IDLE : DRAIN;
			       if (!rem_empty && issue_v[3]) c_haz2_r <= lastc ? 2'd0 : c_inc;
			       end
			DRAIN: if (!busy_v0_b) st_c_haz_b_r <= FIN;
			FIN:   if (kf_fin_c_b == 2'd3) st_c_haz_b_r <= IDLE;
			default: st_c_haz_b_r <= IDLE;
			endcase
			case (st_c_cfg_r)
			IDLE:  if (load1_ce_r[58]) st_c_cfg_r <= LOAD2;
			LOAD2: begin c_c <= 2'd0; c_f <= 2'd0; c_g <= 2'd0; st_c_cfg_r <= RUN; end
			RUN:   begin
			       if (rem_empty || (issue_v[4] && rem_one_left && lastc)) st_c_cfg_r <= more_main_b_r ? IDLE : DRAIN;
			       if (!rem_empty && issue_v[4]) begin c_c <= lastc_c ? 2'd0 : c_c_inc; c_f <= lastc_f ? 2'd0 : c_f_inc; c_g <= lastc_g ? 2'd0 : c_g_inc; end
			       end
			DRAIN: if (!busy_v[3]) st_c_cfg_r <= FIN;
			FIN:   if (kf_fin_c_b == 2'd3) st_c_cfg_r <= IDLE;
			default: st_c_cfg_r <= IDLE;
			endcase
			case (st_c_b_r)
			IDLE:  if (!load1_ce_r[77]) st_c_b_r <= LOAD2;
			LOAD2: begin c_d <= 2'd0; c_e <= 2'd0; c_h <= 2'd0; st_c_b_r <= RUN; end
			RUN:   begin
			       if (rem_empty || (issue_v[12] && rem_one_left_b && lastc_cur_lo)) st_c_b_r <= more_cur_b_r ? IDLE : DRAIN;
			       if (!rem_empty && issue_v[10]) c_d <= lastc_cur_lo   ? 2'd0 : c_d_inc;
			       if (!rem_empty && issue_v[11]) c_e <= lastc_cur_hi   ? 2'd0 : c_e_inc;
			       if (!rem_empty && issue_v[12]) c_h <= lastc_cur_hi_b ? 2'd0 : c_h_inc;
			       end
			DRAIN: if (!busy_v[1]) st_c_b_r <= FIN;
			FIN:   if (kf_fin_d_b == 2'd3) st_c_b_r <= IDLE;
			default: st_c_b_r <= IDLE;
			endcase
			case (st_rem_r)
			IDLE:  if (load1_ce_r[58]) begin rem_empty <= (wk == 16'd0); rem_empty_kfr_r <= (wk == 16'd0); st_rem_r <= LOAD2; end
			LOAD2: begin st_rem_r <= RUN; st_rem_is_run_r <= 1'b1; end
			RUN:   if (rem_empty || (issue_v[1] && rem_one_left && lastc)) begin st_rem_r <= more_main_b_r ? IDLE : DRAIN; st_rem_is_run_r <= 1'b0; end
			       else if (issue_v[2] && lastc) begin rem_empty <= 1'b0; rem_empty_kfr_r <= 1'b0; end
			DRAIN: if (!busy_v0_d) st_rem_r <= FIN;
			FIN:   if (kf_fin_d_b == 2'd3) st_rem_r <= IDLE;
			default: st_rem_r <= IDLE;
			endcase
			case (st_kf_r)
			IDLE:  if (load1_ce_r[58]) st_kf_r <= LOAD2;
			LOAD2: st_kf_r <= RUN;
			RUN:   if (rem_empty || (issue_v[2] && rem_one_left && lastc)) st_kf_r <= more_main_b_r ? IDLE : DRAIN;
			DRAIN: if (!busy_v0_b) begin kf <= 2'd0; kf_b <= 2'd0; kf_c <= 2'd0; st_kf_r <= FIN; end
			FIN:   begin kf <= kf_inc; kf_b <= kf_inc; kf_c <= kf_inc; if (kf == 2'd3) st_kf_r <= IDLE; end
			default: st_kf_r <= IDLE;
			endcase
			case (st_kf_c_r)
			IDLE:  if (load1_ce_r[58]) st_kf_c_r <= LOAD2;
			LOAD2: st_kf_c_r <= RUN;
			RUN:   if (rem_empty || (issue_v[2] && rem_one_left && lastc)) st_kf_c_r <= more_main_b_r ? IDLE : DRAIN;
			DRAIN: if (!busy_v0_d) begin kf_fin_c <= 2'd0; kf_fin_c_b <= 2'd0; kf_fin_c_c <= 2'd0; kf_fin_c_d <= 2'd0; st_kf_c_r <= FIN; end
			FIN:   begin kf_fin_c <= kf_inc_c; kf_fin_c_b <= kf_inc_c; kf_fin_c_c <= kf_inc_c; kf_fin_c_d <= kf_inc_c; if (kf_fin_c == 2'd3) st_kf_c_r <= IDLE; end
			default: st_kf_c_r <= IDLE;
			endcase
			case (st_kf_c_b_r)
			IDLE:  if (load1_ce_r[58]) st_kf_c_b_r <= LOAD2;
			LOAD2: st_kf_c_b_r <= RUN;
			RUN:   if (rem_empty || (issue_v[2] && rem_one_left && lastc)) st_kf_c_b_r <= more_main_b_r ? IDLE : DRAIN;
			DRAIN: if (!busy_v0_e) begin kf_fin_d <= 2'd0; kf_fin_d_b <= 2'd0; kf_fin_d_c <= 2'd0; kf_fin_d_d <= 2'd0; kf_fin_d_e <= 2'd0; kf_fin_d_f <= 2'd0; st_kf_c_b_r <= FIN; end
			FIN:   begin kf_fin_d <= kf_inc_b; kf_fin_d_b <= kf_inc_b; kf_fin_d_c <= kf_inc_b; kf_fin_d_d <= kf_inc_b2; kf_fin_d_e <= kf_inc_b2; kf_fin_d_f <= kf_inc_b2; if (kf_fin_c == 2'd3) st_kf_c_b_r <= IDLE; end
			default: st_kf_c_b_r <= IDLE;
			endcase
			case (st_kf_b_r)
			IDLE:  if (!load1_ce_r[77]) st_kf_b_r <= LOAD2;
			LOAD2: st_kf_b_r <= RUN;
			RUN:   if (rem_empty || (issue_v[12] && rem_one_left_b && lastc_cur_hi)) st_kf_b_r <= more_cur_b_r ? IDLE : DRAIN;
			DRAIN: if (!busy_v[1]) begin kf_fin_e <= 2'd0; kf_fin_f <= 2'd0; kf_fin_f_b <= 2'd0; kf_fin_g <= 2'd0; kf_fin_g_b <= 2'd0; kf_fin_h <= 2'd0; st_kf_b_r <= FIN; end
			FIN:   begin kf_fin_e <= kf_inc_b2; kf_fin_f <= kf_inc_c; kf_fin_f_b <= kf_inc_c; kf_fin_g <= kf_inc_d; kf_fin_g_b <= kf_inc_d; kf_fin_h <= kf_inc_d; if (kf_fin_e == 2'd3) st_kf_b_r <= IDLE; end
			default: st_kf_b_r <= IDLE;
			endcase
			case (st_finp_r)
			IDLE:  if (!load1_ce_r[59]) st_finp_r <= LOAD2;
			LOAD2: st_finp_r <= RUN;
			RUN:   if (rem_empty || (issue_v[2] && rem_one_left && lastc)) st_finp_r <= more_main_c_r ? IDLE : DRAIN;
			DRAIN: if (!busy_v0_c) begin st_finp_r <= FIN; st_fin_p_r <= 11'h7FF; end
			FIN:   if (kf_c == 2'd3) begin st_finp_r <= IDLE; st_fin_p_r <= 11'd0; end
			default: st_finp_r <= IDLE;
			endcase
			for (i = 0; i < 4; i = i + 1) begin
				case (st_kfr_r[i*3 +: 3])
				IDLE:  if ((i < 2) ? !load1_ce_r[59] : load1_ce_r[74]) st_kfr_r[i*3 +: 3] <= LOAD2;
				LOAD2: st_kfr_r[i*3 +: 3] <= RUN;
				RUN:   if (rem_empty_kfr_r || (issue_v[2] && rem_one_left_c && lastc_g)) st_kfr_r[i*3 +: 3] <= more_main_c_r ? IDLE : DRAIN;
				DRAIN: if (!(i == 0 ? busy_v[1] : i == 1 ? busy_v[6] : i == 2 ? busy_v[7] : busy_v[2])) st_kfr_r[i*3 +: 3] <= FIN;
				FIN:   if ((i < 2 ? kf_fin_c_b : kf_fin_d_c) == 2'd3) st_kfr_r[i*3 +: 3] <= IDLE;
				default: st_kfr_r[i*3 +: 3] <= IDLE;
				endcase
			end
			case (st_fwe_r)
			IDLE:  if (!load1_ce_r[59]) st_fwe_r <= LOAD2;
			LOAD2: st_fwe_r <= RUN;
			RUN:   if (rem_empty || (issue_v[2] && rem_one_left && lastc)) st_fwe_r <= more_main_c_r ? IDLE : DRAIN;
			DRAIN: if (!busy_v[2]) st_fwe_r <= FIN;
			FIN:   if (kf_fin_d_d == 2'd3) st_fwe_r <= IDLE;
			default: st_fwe_r <= IDLE;
			endcase
			case (st_out_r)
			IDLE:  if (load1_ce_r[58]) st_out_r <= LOAD2;
			LOAD2: st_out_r <= RUN;
			RUN:   if (rem_empty || (issue_v[2] && rem_one_left && lastc)) st_out_r <= more_main_c_r ? IDLE : DRAIN;
			DRAIN: if (!busy_v0_c) st_out_r <= FIN;
			FIN:   if (kf_b == 2'd3) st_out_r <= OUT;
			default: if (tr_ready_b0) st_out_r <= IDLE;
			endcase
			for (i = 0; i < 12; i = i + 1) begin
				case (st_iss_r[i*3 +: 3])
				IDLE:  if (((60 + i / 4) % 2) != 0 ? !load1_ce_r[60 + (i / 4)] : load1_ce_r[60 + (i / 4)]) begin rem_empty_iss_r[i] <= (wk_1 == 16'd0); st_iss_r[i*3 +: 3] <= LOAD2; end
				LOAD2: begin st_iss_r[i*3 +: 3] <= RUN; st_iss_is_run_r[i] <= 1'b1; end
				RUN:   if (rem_empty_iss_r[i] || (iss_exit_pre[i / 4] && !(i < 2 ? haz_fma_0d : (i < 3 ? haz_fma_0 : (i < 6 ? haz_fma_0b : haz_fma_1))))) begin st_iss_r[i*3 +: 3] <= (i < 6 ? more_main_e_r : more_main_d_r) ? IDLE : DRAIN; st_iss_is_run_r[i] <= 1'b0; end
				       else if ((st_iss_r[(3 + (i / 4))*3 +: 3] == RUN) && !rem_empty_iss_r[3 + (i / 4)] && lastc_b && !(i < 2 ? haz_fma_0d : (i < 3 ? haz_fma_0 : (i < 6 ? haz_fma_0b : haz_fma_1)))) rem_empty_iss_r[i] <= 1'b0;
				DRAIN: if (!(i < 6 ? busy_v2[7] : busy_v[2])) st_iss_r[i*3 +: 3] <= FIN;
				FIN:   if ((i < 6 ? kf_fin_c_c : kf_fin_d_d) == 2'd3) st_iss_r[i*3 +: 3] <= IDLE;
				default: st_iss_r[i*3 +: 3] <= IDLE;
				endcase
			end
			if (st_kfr_r[0*3 +: 3] == DRAIN && !busy_v2[3]) kf_fin_r[7:0]   <= 8'd0;
			else if (st_fin_p_r[4]) kf_fin_r[7:0]   <= {4{kf_inc_b}};
			if (st_kfr_r[1*3 +: 3] == DRAIN && !busy_v2[4]) kf_fin_r[15:8]  <= 8'd0;
			else if (st_fin_p_r[5]) kf_fin_r[15:8]  <= {4{kf_inc_b}};
			if (st_kfr_r[2*3 +: 3] == DRAIN && !busy_v2[5]) kf_fin_r[23:16] <= 8'd0;
			else if (st_fin_p_r[6]) kf_fin_r[23:16] <= {4{kf_inc_c}};
			if (st_kfr_r[3*3 +: 3] == DRAIN && !busy_v2[6]) kf_fin_r[31:24] <= 8'd0;
			else if (st_fin_p_r[7]) kf_fin_r[31:24] <= {4{kf_inc_d}};

			for (i = 0; i < 27; i = i + 1) begin
				case (st_cur_r[i*3 +: 3])
				IDLE:  if ((i == 26) ? !load1_ce_r[65] : (i >= 22) ? load1_ce_r[78] : (i >= 20) ? load1_ce_r[74] : (((63 + i / 4) % 2) != 0 ? !load1_ce_r[63 + (i / 4)] : load1_ce_r[63 + (i / 4)])) begin if (i < 16) rem_empty_cur_r[i] <= (wk_2 == 16'd0); st_cur_r[i*3 +: 3] <= LOAD2; end
				LOAD2: st_cur_r[i*3 +: 3] <= RUN;
				RUN:   if (rem_empty_cur_r[(i < 16) ? i : (i == 26) ? 11 : (i >= 22) ? (i - 10) : (i >= 16 ? i - 16 : 0)] || ((st_iss_r[(i < 10 ? 8 : 9)*3 +: 3] == RUN) && !rem_empty_iss_r[i < 10 ? 8 : 9] && rol_cur_r[(i < 16) ? i : (i == 26) ? 11 : (i >= 22) ? (i - 10) : (i >= 16 ? i - 16 : 0)] && ((i < 10) ? lastc_cur_lo : lastc_cur_hi_b) && !(i < 10 ? haz_fma_5 : haz_fma_6))) st_cur_r[i*3 +: 3] <= ((i < 10) ? more_cur_r : (i < 16) ? more_cur_b_r : (i < 22) ? more_cur_c_r : more_cur_d_r) ? IDLE : DRAIN; else if (i < 16 && (st_iss_r[(i < 10 ? 8 : 9)*3 +: 3] == RUN) && !rem_empty_iss_r[i < 10 ? 8 : 9] && ((i < 10) ? lastc_cur_lo : lastc_cur_hi_b) && !(i < 10 ? haz_fma_5 : haz_fma_6)) rem_empty_cur_r[i] <= 1'b0;
				DRAIN: if (!(i < 6 ? busy_v[4] : i < 12 ? busy_v[5] : i < 17 ? busy_v[14] : i < 22 ? busy_v[15] : busy_v2[0])) st_cur_r[i*3 +: 3] <= FIN;
				FIN:   if ((i < 10 ? kf_fin_e : (i < 18 ? kf_fin_f : kf_fin_f_b)) == 2'd3) st_cur_r[i*3 +: 3] <= IDLE;
				default: st_cur_r[i*3 +: 3] <= IDLE;
				endcase
			end
			for (i = 0; i < 4; i = i + 1) begin
				case (st_ld_r[i*3 +: 3])
				IDLE:  if (!load1_ce_r[69]) st_ld_r[i*3 +: 3] <= LOAD2;
				LOAD2: begin st_ld_r[i*3 +: 3] <= RUN; st_ld_is_run_r[i] <= 1'b1; end
				RUN:   if (rem_empty_ld_r[i*2] || (issue_v[7] && rol_ld_r[i*2] && lastc_c)) begin st_ld_r[i*3 +: 3] <= more_ld_r ? IDLE : DRAIN; st_ld_is_run_r[i] <= 1'b0; end
				DRAIN: if (!busy_v[3]) st_ld_r[i*3 +: 3] <= FIN;
				FIN:   if ((i < 2 ? kf_b : kf_fin_c_b) == 2'd3) st_ld_r[i*3 +: 3] <= OUT;
				default: if (tr_ready_b1) st_ld_r[i*3 +: 3] <= IDLE;
				endcase
			end
			for (i = 0; i < 8; i = i + 1) begin
				if (((68 + i / 4) % 2) != 0 ? !load1_ce_r[68 + (i / 4)] : load1_ce_r[68 + (i / 4)])
					rem_empty_ld_r[i] <= (wk_3 == 16'd0);
				else if ((st_ld_r[(i / 2)*3 +: 3] == RUN) && !rem_empty_ld_r[i] && issue_v[7] && lastc_c)
					rem_empty_ld_r[i] <= 1'b0;
			end
			for (i = 0; i < 16; i = i + 1) begin
				case (st_drain_r[i*3 +: 3])
				IDLE:  if (((70 + i / 4) % 2) != 0 ? !load1_ce_r[70 + (i / 4)] : load1_ce_r[70 + (i / 4)]) begin if (i == 0) begin rem_empty_dr_r <= (wk == 16'd0); rem_empty_dr_a2_r <= (wk == 16'd0); rem_empty_dr_b_r <= (wk == 16'd0); rem_empty_dr_c_r <= (wk == 16'd0); end st_drain_r[i*3 +: 3] <= LOAD2; end
				LOAD2: st_drain_r[i*3 +: 3] <= RUN;
				RUN:   if (((i < 4) ? rem_empty_dr_r : (i < 8) ? rem_empty_dr_a2_r : (i < 12) ? rem_empty_dr_b_r : rem_empty_dr_c_r) || (issue_v[10 + (i / 8)] && rol_dr_r && ((i < 4) ? lastc_cur_lo : (i < 8) ? lastc_cur_lo : (i < 12) ? lastc_cur_hi : lastc_cur_hi_b))) st_drain_r[i*3 +: 3] <= ((i < 8) ? more_dr_r : more_dr_b_r) ? IDLE : DRAIN; else if (i == 0 && issue_v[11] && lastc_cur_lo) begin rem_empty_dr_r <= 1'b0; rem_empty_dr_a2_r <= 1'b0; rem_empty_dr_b_r <= 1'b0; rem_empty_dr_c_r <= 1'b0; end
				DRAIN: if (!(i < 4 ? busy_v[6] : i < 8 ? busy_v[7] : i < 12 ? busy_v[12] : busy_v[13])) st_drain_r[i*3 +: 3] <= FIN;
				FIN:   if ((i < 4 ? kf_fin_g : i < 8 ? kf_fin_g_b : kf_fin_h) == 2'd3) st_drain_r[i*3 +: 3] <= IDLE;
				default: st_drain_r[i*3 +: 3] <= IDLE;
				endcase
			end
		end
	end

	/* Non-reset datapath updates */
	always @(posedge clk) begin
		for (i = 0; i < 4; i = i + 1) begin
			if (rem_ce_a[i]) rem[i*4 +: 4]     <= rem_nxt[i*4 +: 4];
			if (rem_ce_b[i]) rem_b_n[i*4 +: 4] <= ~rem_nxt_b[i*4 +: 4];
			if (rem_ce_c[i]) rem_c_x[i*4 +: 4] <= rem_nxt_c[i*4 +: 4] ^ 4'h5;
			if (rem_ce_d[i]) rem_d_n[i*4 +: 4] <= ~rem_nxt_d[i*4 +: 4];
			if (rem_ce_e[i]) rem_e_x[i*4 +: 4] <= rem_nxt_e[i*4 +: 4] ^ 4'h5;
		end
		if (cur_ce_s[0]) cur1[3:0]   <= cur1_nxt_lo[3:0];
		if (cur_ce_s[1]) cur1[7:4]   <= cur1_nxt_lo[7:4];
		if (cur_ce_s[2]) cur1[11:8]  <= cur1_nxt_hi_lo;
		if (cur_ce_s[3]) cur1[15:12] <= cur1_nxt_hi_hi;
		if (cur_ce_s[0]) begin
			cur <= cur_nxt;
			rem_one_left   <= rol_nxt;
			haz_mode_0_r   <= not_gath_nbyp_0_r[cur_nxt[1:0]];
		end
		if (cur_ce_s[1]) begin
			rem_one_left_c <= rol_nxt_b;
			cur_aid_r      <= cur_nxt[1:0];
			cur_haz_r      <= cur_nxt[1:0];
			cur_haz_b_r    <= cur_nxt[1:0];
			rem_one_left_b <= rol_nxt_b;
			haz_mode_1_r   <= not_gath_nbyp_1_r[cur_nxt[1:0]];
		end
		if (cur_ce_s[10]) cur_it_slw_r[7:0]   <= {4{cur_nxt_slw[3:2]}};
		if (cur_ce_s[11]) cur_it_slw_r[15:8]  <= {4{cur_nxt_slw[3:2]}};
		if (cur_ce_s[12]) cur_it_aux0_r[7:0]  <= {8{cur_nxt_b[2]}};
		if (cur_ce_s[13]) cur_it_aux0_r[15:8] <= {8{cur_nxt_c[2]}};
		if (cur_ce_s[14]) begin cur_haz_q_lo_r   <= cur_nxt_d[1:0]; cur_haz_q_hi_r   <= cur_nxt_d[1:0]; end
		if (cur_ce_s[15]) begin cur_haz_qb_lo_r  <= cur_nxt_e[1:0]; cur_haz_qb_hi_r  <= cur_nxt_e[1:0]; end
		if (cur_ce_s[2]) begin
			cur_haz_c_r  <= cur_nxt[1:0];
			cur_haz_d_r  <= cur_nxt_b[1:0];
			cur_haz_e_r  <= cur_nxt_c[1:0];
			cur_it_aux   <= cur_nxt_slw[3:2];
			cur_ik_aux   <= cur_nxt_d[1:0];
			cur_ik_bd_r  <= cur_nxt_d[1:0];
		end
		if (cur_ce_s[3]) begin
			cur_ik_lo0_r      <= cur_nxt_b[1:0];
			cur_ik_lo1_r      <= cur_nxt_c[1:0];
		end
		if (cur_ce_s[22]) begin
			cur_haz_qfb_lo_r <= cur_nxt_e[1:0];
			cur_haz_qfb_hi_r <= cur_nxt_e[1:0];
			cur_haz_fb_r     <= cur_nxt[1:0];
			cur_haz_fb2_r    <= cur_nxt[1:0];
			cur_haz_fb3_r    <= cur_nxt[1:0];
			cur_haz_d_q_r    <= cur_nxt_b[1:0];
			cur_haz_d4_r     <= cur_nxt_b[1:0];
		end
		if (cur_ce_s[23]) begin
			haz_mode_2_r  <= !gathq_op_c_r && !byp_q_c_r[cur_nxt_b[1:0]];
			haz_mode_3_r  <= !gathq_op_d_r && !byp_q_d_r[cur_nxt_b[1:0]];
			haz_mode_3b_r <= !gathq_op_d_r && !byp_q_d_r[cur_nxt_b[1:0]];
			haz_mode_4_r  <= not_gath_nbyp_4_r[cur_nxt_c[1:0]];
		end
		if (cur_ce_s[24]) begin
			haz_mode_5_r <= !gathq_op_f_r && !byp_q_f_r[cur_nxt_b[1:0]];
			haz_mode_6_r <= !gathq_op_g_r && !byp_q_g_r[cur_nxt_b[1:0]];
		end
		if (cur_ce_s[25]) begin
			hist_fma_mode_a_r <= not_gath_nbyp_ha_r[cur_nxt_c[1:0]];
			hist_fma_mode_b_r <= not_gath_nbyp_hb_r[cur_nxt_c[1:0]];
			hist_fma_mode_c_r <= not_gath_nbyp_hc_r[cur_nxt_c[1:0]];
		end
		if (cur_ce_s[4])  cur_ik_wt_r[7:0]  <= {4{cur_nxt_wt[1:0]}};
		if (cur_ce_s[18]) cur_ik_wt_r[15:8] <= {4{cur_nxt_wt[1:0]}};
		if (cur_ik_tx_ce[0]) cur_ik_tx_r[0*16 +: 16] <= {8{cur_nxt_b[1:0]}};
		if (cur_ik_tx_ce[1]) cur_ik_tx_r[1*16 +: 16] <= {8{cur_nxt_c[1:0]}};
		if (cur_ik_tx_ce[2]) cur_ik_tx_r[2*16 +: 16] <= {8{cur_nxt_d[1:0]}};
		if (cur_ik_tx_ce[3]) cur_ik_tx_r[3*16 +: 16] <= {8{cur_nxt_e[1:0]}};
		for (i = 0; i < 16; i = i + 1) begin
			if (acc_kf_ce[i])
				acc_kf_q[i*8 +: 8] <= {
					({4{kf_1h_r[i*2 + 1][0]}} & acc[0*128 + i*8 + 4 +: 4]) |
					({4{kf_1h_r[i*2 + 1][1]}} & acc[1*128 + i*8 + 4 +: 4]) |
					({4{kf_1h_r[i*2 + 1][2]}} & acc[2*128 + i*8 + 4 +: 4]) |
					({4{kf_1h_r[i*2 + 1][3]}} & acc[3*128 + i*8 + 4 +: 4]),
					({4{kf_1h_r[i*2 + 0][0]}} & acc[0*128 + i*8 + 0 +: 4]) |
					({4{kf_1h_r[i*2 + 0][1]}} & acc[1*128 + i*8 + 0 +: 4]) |
					({4{kf_1h_r[i*2 + 0][2]}} & acc[2*128 + i*8 + 0 +: 4]) |
					({4{kf_1h_r[i*2 + 0][3]}} & acc[3*128 + i*8 + 0 +: 4])
				};
		end
		for (m = 0; m < 8; m = m + 1) begin
			if (fin_we_p0[m])  tr_data[0*128 + m*16 +: 16] <= fin_q[m*16 +: 16];
			if (!fin_we_n1[m]) tr_data[1*128 + m*16 +: 16] <= fin_q[m*16 +: 16];
			if (fin_we_p2[m])  tr_data[2*128 + m*16 +: 16] <= fin_q[m*16 +: 16];
			if (!fin_we_n3[m]) tr_data[3*128 + m*16 +: 16] <= fin_q[m*16 +: 16];
		end
		/* the accumulators: clear in LOAD1, bypass or gather (PV), term (am_fp_fma), 4b-nibble for FMA (FO<=8) */
		for (i = 0; i < 8; i = i + 1) begin
			if (acc_clr_p0[i])   acc[i*32 + 0  +: 8] <= 8'h00;
			if (!acc_clr_n0[i])  acc[i*32 + 8  +: 8] <= 8'h00;
			if (acc_clr_p1[i])   acc[i*32 + 16 +: 8] <= 8'h00;
			if (!acc_clr_n1[i])  acc[i*32 + 24 +: 8] <= 8'h80;
			if (acc_wrv_p0[i])   acc[i*32 + 0  +: 8] <= wrv_val_lo[7:0];
			if (!acc_wrv_n0[i])  acc[i*32 + 8  +: 8] <= wrv_val_lo[15:8];
			if (acc_wrv_p1[i])   acc[i*32 + 16 +: 8] <= wrv_val_lo[23:16];
			if (!acc_wrv_n1[i])  acc[i*32 + 24 +: 8] <= wrv_val_lo[31:24];
		end
		for (i = 8; i < 16; i = i + 1) begin
			if (acc_clr_p0[i])   acc[i*32 + 0  +: 8] <= 8'h00;
			if (!acc_clr_n0[i])  acc[i*32 + 8  +: 8] <= 8'h00;
			if (acc_clr_p1[i])   acc[i*32 + 16 +: 8] <= 8'h00;
			if (!acc_clr_n1[i])  acc[i*32 + 24 +: 8] <= 8'h80;
			if (acc_wrv_p0[i])   acc[i*32 + 0  +: 8] <= wrv_val_hi[7:0];
			if (!acc_wrv_n0[i])  acc[i*32 + 8  +: 8] <= wrv_val_hi[15:8];
			if (acc_wrv_p1[i])   acc[i*32 + 16 +: 8] <= wrv_val_hi[23:16];
			if (!acc_wrv_n1[i])  acc[i*32 + 24 +: 8] <= wrv_val_hi[31:24];
		end
		for (i = 0; i < 16; i = i + 1) begin
			if (acc_fma_p0l[i])  acc[i*32 + 0  +: 4] <= f_r[3:0];
			if (acc_fma_p0h[i])  acc[i*32 + 4  +: 4] <= f_r[7:4];
			if (!acc_fma_n0l[i]) acc[i*32 + 8  +: 4] <= f_r[11:8];
			if (!acc_fma_n0h[i]) acc[i*32 + 12 +: 4] <= f_r[15:12];
			if (acc_fma_p1l[i])  acc[i*32 + 16 +: 4] <= f_r[19:16];
			if (acc_fma_p1h[i])  acc[i*32 + 20 +: 4] <= f_r[23:20];
			if (!acc_fma_n1l[i]) acc[i*32 + 24 +: 4] <= f_r[27:24];
			if (!acc_fma_n1h[i]) acc[i*32 + 28 +: 4] <= f_r[31:28];
		end
	end

`ifdef SYNTH_KINTEX7
	wire [7:0] lce17_bc;
	genvar gbc;
	generate
	for (gbc = 0; gbc < 8; gbc = gbc + 1) begin : g_lce17_bc
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_bcce (.I0(load_ce_r[17]), .O(lce17_bc[gbc]));
	end
	endgenerate
`else
	wire [7:0] lce17_bc = {8{!load_ce_r[17]}};
`endif
	/* The quad's constants (LOAD and LOAD1). */
	always @(posedge clk) begin
		if (load_ce_r[0]) begin
			inf_q[8:6]   <= inf[8:6];
			inf_q[14]    <= inf[14];
			inf_q[22:16] <= inf[22:16];
			nz_q[15:14]  <= nz_l[15:14];
		end
		if (load_ce_r[1]) begin
			inf_q[35:29] <= inf[35:29];
			inf_q[48:42] <= inf[48:42];
		end
		if (load_ce_r[2]) begin
			inf_q[61:55] <= inf[61:55];
			inf_q[5:1]   <= inf[5:1];
			nz_q[13:12]  <= nz_l[13:12];
		end
		if (load_ce_r[3]) begin
			case (ncomp_l)
			3'd2: begin ncm1 <= 2'd1; ncm1_b <= 2'd1; ncm1_c <= 2'd1; end
			3'd3: begin ncm1 <= 2'd2; ncm1_b <= 2'd2; ncm1_c <= 2'd2; end
			3'd4: begin ncm1 <= 2'd3; ncm1_b <= 2'd3; ncm1_c <= 2'd3; end
			default: begin ncm1 <= 2'd0; ncm1_b <= 2'd0; ncm1_c <= 2'd0; end
			endcase
			gathq <= gath; gathq_wk_lo_r <= gath; gathq_wk_lo_b_r <= gath; gathq_wk_hi_r <= gath; gathq_wk_hi_b_r <= gath;
		end
		if (!load_ce_r[16]) byp_q <= byp_l;
		if (!load_ce_r[15]) begin
			byp_q_c_r <= byp_l; byp_q_d_r <= byp_l;
		end
		if (load1_ce_r[79]) begin
			case (ncomp_a_r)
			3'd2: begin ncm1_f <= 2'd1; ncm1_g <= 2'd1; end
			3'd3: begin ncm1_f <= 2'd2; ncm1_g <= 2'd2; end
			3'd4: begin ncm1_f <= 2'd3; ncm1_g <= 2'd3; end
			default: begin ncm1_f <= 2'd0; ncm1_g <= 2'd0; end
			endcase
			case (ncomp_b_r)
			3'd2: begin ncm1_d <= 2'd1; ncm1_e <= 2'd1; ncm1_h <= 2'd1; end
			3'd3: begin ncm1_d <= 2'd2; ncm1_e <= 2'd2; ncm1_h <= 2'd2; end
			3'd4: begin ncm1_d <= 2'd3; ncm1_e <= 2'd3; ncm1_h <= 2'd3; end
			default: begin ncm1_d <= 2'd0; ncm1_e <= 2'd0; ncm1_h <= 2'd0; end
			endcase
		end
		if (load1_ce_r[76]) begin
			byp_q_e_r <= byp_l;
			byp_q_f_r <= byp_l;
			not_gath_nbyp_0_r  <= ~byp_l & {4{!gath_b_r}};
			not_gath_nbyp_1_r  <= ~byp_l & {4{!gath_b_r}};
		end
		if (load1_ce_r[90]) begin
			not_gath_nbyp_4_r  <= ~byp_l & {4{!gath_b_r}};
			not_gath_nbyp_ha_r <= ~byp_l & {4{!gath_b2_r}};
			not_gath_nbyp_hb_r <= ~byp_l & {4{!gath_b2_r}};
		end
		if (!load1_ce_r[81]) begin
			byp_q_g_r <= byp_l;
			not_gath_nbyp_hc_r <= ~byp_l & {4{!gath_b2_r}};
		end
		if (load_ce_r[4]) begin
			ncomp_wk_r <= ncomp_l; ncomp_a_r <= ncomp_l; ncomp_b_r <= ncomp_l;
			gsw <= gsw_l;
			gsrc <= gsrc_l;
		end
		if (!load_ce_r[12]) begin ncomp_bv_r[0] <= ncomp_l; ncomp_bv_r[1] <= ncomp_l; end
		if (!load_ce_r[13]) begin ncomp_bv_r[2] <= ncomp_l; ncomp_bv_r[3] <= ncomp_l; end
		if (load_ce_r[5]) begin
			pr_q[11:0] <= pr_l[11:0];
			byp_q_b_r  <= byp_l;
		end
		if (!load_ce_r[6]) begin
			pr_q[15:12] <= pr_l[15:12];
			nz_q[11:0]  <= nz_l[11:0];
		end
		if (!load_ce_r[17]) gath_b2_r <= gath;
		begin : p_bc_wr
			integer ibc;
			for (ibc = 0; ibc < 8; ibc = ibc + 1)
				if (lce17_bc[ibc]) r_bcol_custom[16*ibc +: 16] <= i_bcol_custom[16*ibc +: 16];
		end

		if (load1_ce_r[0])  begin inf_q[0] <= inf[0]; inf_q[13:9] <= inf[13:9]; inf_q[15] <= inf[15]; inf_q[28:23] <= inf[28:23]; end
		if (!load1_ce_r[1]) begin inf_q[41:36] <= inf[41:36]; inf_q[54:49] <= inf[54:49]; end
		if (load1_ce_r[2])  begin inf_q[67:62] <= inf[67:62]; blk <= inf[14]; stq <= sten; bcls <= ctl[7:6]; ifmt <= ifmt_l; end
		if (!load1_ce_r[75]) begin bcls_bv_r[0] <= ctl[7:6]; bcls_bv_r[1] <= ctl[7:6]; bcls_bv_r[2] <= ctl[7:6]; bcls_bv_r[3] <= ctl[7:6]; end
		if (load1_ce_r[82])  r_bcol_custom_q[15:0]   <= r_bcol_custom[15:0];
		if (!load1_ce_r[83]) r_bcol_custom_q[31:16]  <= r_bcol_custom[31:16];
		if (load1_ce_r[84])  r_bcol_custom_q[47:32]  <= r_bcol_custom[47:32];
		if (!load1_ce_r[85]) r_bcol_custom_q[63:48]  <= r_bcol_custom[63:48];
		if (load1_ce_r[86])  r_bcol_custom_q[79:64]  <= r_bcol_custom[79:64];
		if (!load1_ce_r[87]) r_bcol_custom_q[95:80]  <= r_bcol_custom[95:80];
		if (load1_ce_r[88])  r_bcol_custom_q[111:96] <= r_bcol_custom[111:96];
		if (!load1_ce_r[89]) r_bcol_custom_q[127:112] <= r_bcol_custom[127:112];
		if (!load1_ce_r[3]) begin one[15:0] <= isint_l ? 16'd1 : 16'h0000; end
		if (load1_ce_r[4])  begin one[31:16] <= isint_l ? 16'd0 : 16'h3F80; end
		if (!load1_ce_r[5]) begin gsw_lo_q <= gsw_l; gsw_mi_q <= gsw_l; gsw_hi_q <= gsw_l; gsw_tp_q <= gsw_l; end
		if (load1_ce_r[6])   begin gathq_op_r <= gath_b_r; gathq_op_b_r <= gath_b_r; gathq_op_c_r <= gath_b_r; gathq_op_d_r <= gath_b_r; gathq_op_e_r <= gath_b_r; gathq_op_f_r <= gath_b_r; gathq_op_g_r <= gath_b_r; gathq_cs_r <= gath_b_r; gathq_aid_r <= gath_b_r; gathq_aid2_r <= gath_b_r; end
		if (load1_ce_r[80])  begin gathq_aid2_b_r <= gath_b2_r; gathq_aid2_c_r <= gath_b2_r; gathq_lastc_r <= gath_b2_r; gathq_lastc_b_r <= gath_b2_r; gathq_lastc_c_r <= gath_b2_r; gathq_lastc_d_r <= gath_b2_r; gathq_lastc_e_r <= gath_b2_r; gathq_lastc_f_r <= gath_b2_r; gathq_lastc_g_r <= gath_b2_r; gathq_hist_r <= gath_b2_r; end
		if (!load1_ce_r[7]) begin more_main_r <= more; more_main_b_r <= more; more_main_c_r <= more; more_main_d_r <= more; more_main_e_r <= more; more_cur_r <= more; more_cur_b_r <= more; more_cur_c_r <= more; more_cur_d_r <= more; more_ld_r <= more; more_dr_r <= more; more_dr_b_r <= more; swzq <= swz; end

		if (load1_ce_r[8])  b8_r  <= {16{inf_q[5:1] == 5'd8}};
		if (!load1_ce_r[9]) b16_r <= {16{inf_q[5:1] == 5'd16}};
		if (load1_ce_r[10]) wg_r  <= {16{gath && !inf_q[14]}};
		if (!load1_ce_r[11]) gwi_r[15:0]  <= {8{gwi_q}};
		if (load1_ce_r[12]) gwi_r[31:16] <= {8{gwi_q}};
		if (!load1_ce_r[13]) gathq_fin_r <= {16{gathq}};
		if (load1_ce_r[14])  swz_fin_r[11:0]  <= {4{swz[2:0]}};
		if (!load1_ce_r[15]) swz_fin_r[23:12] <= {4{swz[2:0]}};
		if (load1_ce_r[16])  swz_fin_r[35:24] <= {4{swz[5:3]}};
		if (!load1_ce_r[17]) swz_fin_r[47:36] <= {4{swz[5:3]}};
		if (load1_ce_r[18])  swz_fin_r[59:48] <= {4{swz[8:6]}};
		if (!load1_ce_r[19]) swz_fin_r[71:60] <= {4{swz[8:6]}};
		if (load1_ce_r[20])  swz_fin_r[83:72] <= {4{swz[11:9]}};
		if (!load1_ce_r[21]) swz_fin_r[95:84] <= {4{swz[11:9]}};
		if (load1_ce_r[22])  ncomp_fin_r[11:0]  <= {4{ncomp_a_r}};
		if (!load1_ce_r[23]) ncomp_fin_r[23:12] <= {4{ncomp_a_r}};
		if (load1_ce_r[24])  ncomp_fin_r[35:24] <= {4{ncomp_b_r}};
		if (!load1_ce_r[25]) ncomp_fin_r[47:36] <= {4{ncomp_b_r}};
		if (load1_ce_r[26])  mask_fin_r[15:0]   <= {4{mask_fin_a_r}};
		if (!load1_ce_r[27]) mask_fin_r[31:16]  <= {4{mask_fin_a_r}};
		if (load1_ce_r[28])  mask_fin_r[47:32]  <= {4{mask_fin_b_r}};
		if (!load1_ce_r[29]) mask_fin_r[63:48]  <= {4{mask_fin_b_r}};
	end

	wire unused_ok = &{1'b0, u_inc_nc, u_c_f_nc, u_c_g_nc, u_c_h_nc, u_kf_inc_nc, gpos_q[4:0], ctl[33:23], ctl[16],
		ctl[20:19], ctl[12:8], ctl[3:1], vkf[7:4], f_cvld, f_ctag, f_rvld, f_rtag,
		fma_vld_9, fma_tag_9, wrv, wrv_pre, aid_pre, load_ce_r[6],
		cur_nxt_b[3], cur_nxt_c[3], cur_nxt_d[3:2], cur_nxt_e[3:2],
		meta_pre[9:8], meta_pre[3:0], metav[9:8], metav[3:0], swzq};
endmodule

`default_nettype wire
