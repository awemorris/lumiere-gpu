/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_tex: The SU side of texturing: forms TU requests from
 * texl/texb/texf/texsz (per quad, with the derivative lanes), and returns
 * the TU's texels as long beats (rd..rd+3).
 *
 * The send half (here): a lane group of a texture instruction is taken in
 * IDLE (x_ready, while the return half has room for its record); its
 * record (warp, group, rd, scoreboard entry, last, texsz, which quads were
 * sent, the EXEC lanes) goes to atg_su_tex_ret at once, then its quads
 * (lanes 4q..4q+3 of the group) go to the TU one per cycle, those with no
 * live (side-effect) lane skipped.  A quad's coordinates are lane by lane
 * {third, Dref, rs2, rs1+1, rs1} (u, v, lod/bias/level, the reference of a
 * .c form, the third coordinate of a .3 form (rs1+2), else 0; texsz: rs1 =
 * the level in word 0), its tx_op the uop's TEX op bits 6:0 (the operation
 * and its modifiers), tx_off the uop's imm[11:0] (the texel offsets), its
 * mask the EXEC lanes (helper and killed lanes included; a texf without .x
 * sends the live lanes only, unless GHCI_MINOR is 0; a lane that is not
 * sent gets 0), its tag {0,
 * warp, quad number in the warp, rd}, tx_last on the last sent quad of the
 * instruction's last group.  A .c or .3 form's group comes twice
 * (atg_su_opd): the first pass is kept and the second (TEX op bit 7)
 * brings rs1+2 on x_a and rs1+3 on x_c: .3 the third coordinate and Dref
 * (.3.c), .c alone Dref (x_a); the record is pushed then.  The return half
 * (atg_su_tex_ret) gathers the returned quads, in request order, into
 * lane groups and writes rd..rd+3 (texsz: rd).
 *
 * States: IDLE →(group with a quad)→ SEND (quad q, NPHYS/4 of them)
 * →(last quad taken)→ IDLE; IDLE →(the first pass of a .c or .3 group)→ DREF
 * →(its second pass)→ SEND or IDLE.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_tex #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
	parameter ENABLE_NON_UNIFORM_TEX_IDX = 0,	/* 1: iterate divergent per-lane .idx (tex_slot, samp_slot) per quad */
	parameter GHCI_MINOR = 1	/* GHCI minor version; 0 has no texf.x (no CAP_LOAD_EXEC) */
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	output wire tex_busy,
	/* Issued instruction, one lane group per cycle (from atg_su_opd, shared by all units) */
	input wire x_valid,
	input wire [WARP_W-1:0] x_warp,
	input wire [GRP_W-1:0] x_grp,
	input wire x_last,
	input wire [SBE_W:0] x_sbe,
	input wire [15:0] x_pc,
	input wire [UOP_W-1:0] x_uop,
	input wire [NPHYS*32-1:0] x_a,
	input wire [NPHYS*32-1:0] x_b,
	input wire [NPHYS*32-1:0] x_c,
	input wire [2*NPHYS-1:0] x_mask,
	input wire [31:0] x_info,
	output wire x_ready,
	/* Long result to atg_su_wb (any time; wb may refuse with l_ready = 0) */
	output wire l_valid,
	input wire l_ready,
	output wire [WARP_W-1:0] l_warp,
	output wire [GRP_W-1:0] l_grp,
	output wire [6:0] l_rd,
	output wire [NPHYS*32-1:0] l_data,
	output wire [NPHYS-1:0] l_lanes,
	output wire l_wr,
	output wire l_last,
	output wire [SBE_W:0] l_sbe,
	output wire [2:0] l_cls,
	/* To the TU (atg_tu) */
	output wire tx_valid,
	input wire tx_ready,
	output reg [7:0] tx_op,
	output wire [15:0] tx_slot,
	output wire [15:0] tx_samp_slot,
	output reg tx_vs,	/* a vertex warp's request (the vertex stage's slots) */
	output reg tx_cs,	/* a compute warp's request (compute bind point) */
	output wire [3:0] tx_mask,
	output wire [639:0] tx_coord,
	output reg [11:0] tx_off,
	output wire [15:0] tx_tag,
	output wire tx_last,
	input wire tr_valid,
	output wire tr_ready,
	input wire [15:0] tr_tag,
	input wire [511:0] tr_data,
	input wire tr_last
);
`include "atg_su_uop.vh"

	localparam NQ = NPHYS / 4;	/* quads in a lane group */
	localparam QW = NQ > 1 ? $clog2(NQ) : 1;
	localparam QS = $clog2(NQ);	/* the quad number's bits in a group (0 for NPHYS 4) */
	localparam [1:0] IDLE = 2'd0, SEND = 2'd1, DREF = 2'd2, RMODE = 2'd3;

	wire rst_p = !rst_n;

	(* fsm_encoding = "none" *) reg [1:0] st;
	(* dont_touch = "true" *)
	reg [1:0] st_b;
	(* dont_touch = "true" *)
	reg [1:0] st_c;
	(* dont_touch = "true" *)
	reg [1:0] st_d;
	(* keep = "true", dont_touch = "true" *)
	reg [4*NQ-1:0] st_idle_ql;
	(* keep = "true", dont_touch = "true" *)
	reg [4*NQ-1:0] st_dref_ql;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_tex0, en_post_tex1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [39:0] en_post_tex_lo, en_post_tex_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_tex_sa, en_post_tex_nu0, en_post_tex_nu1;
	(* keep = "true", equivalent_register_removal = "no" *) reg sess_abort_tx_r;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			en_post_tex0    <= 16'd0;
			en_post_tex1    <= 16'd0;
			en_post_tex_lo  <= 40'd0;
			en_post_tex_hi  <= 40'd0;
			en_post_tex_sa  <= 16'd0;
			en_post_tex_nu0 <= 16'd0;
			en_post_tex_nu1 <= 16'd0;
			sess_abort_tx_r <= 1'b0;
		end else begin
			en_post_tex0    <= 16'hFFFF;
			en_post_tex1    <= 16'hFFFF;
			en_post_tex_lo  <= 40'hFFFFFFFFFF;
			en_post_tex_hi  <= 40'hFFFFFFFFFF;
			en_post_tex_sa  <= 16'hFFFF;
			en_post_tex_nu0 <= 16'hFFFF;
			en_post_tex_nu1 <= 16'hFFFF;
			sess_abort_tx_r <= sess_abort;
		end
	end
	wire sa_tex_ctl  = sess_abort && en_post_tex_sa[0];
	wire sa_tex_qrep = sess_abort && en_post_tex_sa[1];
	wire sa_tex_st   = sess_abort && en_post_tex_sa[2];
	wire sa_tex_ql0  = sess_abort && en_post_tex_sa[3];
	wire sa_tex_ql1  = sess_abort && en_post_tex_sa[4];
	wire sa_tex_nu   = sess_abort && en_post_tex_sa[5];
	wire sa_tex_ret  = sess_abort && en_post_tex_sa[6];
	(* keep = "true", equivalent_register_removal = "no" *) reg [QW-1:0] q_rep_grp [0:7];
	reg [QW-1:0] q, lastq;
	(* keep = "true", equivalent_register_removal = "no" *) reg [QW-1:0] q_ctrl;
	reg [NPHYS-1:0] lanes;
	reg [WARP_W-1:0] warp;
	reg [GRP_W-1:0] grp;
	reg [6:0] rd;
	reg last;
	reg [15:0] tx_slot_r, tx_samp_slot_r;
	reg [5:0] inflight_q_cnt;
	reg nu_mode;
	reg nu_nosamp;
	reg [3:0] nu_done;

	wire mine = !sa_tex_ctl && x_valid && x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_TEX;
	wire cform = x_uop[ATG_UOP_OP + ATG_TEX_CFORM];
	wire three = x_uop[ATG_UOP_THREE];	/* a .3 form (atg_su_dec) */
	wire wide = cform || three;	/* two operand passes */
	wire is_texf = x_uop[ATG_UOP_OP +: 2] == 2'd2;
	wire is_texsz = x_uop[ATG_UOP_OP +: 2] == 2'd3;
	wire texf_live = (GHCI_MINOR != 0) && is_texf && !x_uop[ATG_UOP_OP + ATG_TEX_FETCHX];	/* texf without .x */
	wire rmode = x_uop[ATG_UOP_SUB + 4];	/* w1[21] Register mode (.idx) */
	wire rmode_pass = rmode && !is_texsz;
	wire [NPHYS-1:0] exec = x_mask[NPHYS-1:0];
	wire [NPHYS-1:0] side = x_mask[2*NPHYS-1:NPHYS] & exec;
	wire rq_ready;
	wire sb_ready;
	wire ret_busy;

	/* First active live (side) lane's low 16 bits for uniform Register-mode .idx.
	 * Flat 1-hot priority mux (<= 8 cmos3, zero cascade across exec/side, zero UNOPTFLAT). */
	wire has_side = |side;
	wire [NPHYS-1:0] rm_prio_src = has_side ? side : exec;
	wire [NPHYS-1:0] rm_oh;
	genvar grm_l;
	generate
		for (grm_l = 0; grm_l < NPHYS; grm_l = grm_l + 1) begin : g_rm_oh
			if (grm_l == 0) begin : g_l0
				assign rm_oh[0] = rm_prio_src[0];
			end else begin : g_ln
				assign rm_oh[grm_l] = rm_prio_src[grm_l] & ~(|rm_prio_src[grm_l-1:0]);
			end
		end
	endgenerate
	wire rm_any_active = |rm_prio_src;
	reg [15:0] rm_xa, rm_xb;
	integer rli;
	always @(*) begin
		rm_xa = rm_any_active ? 16'd0 : x_a[15:0];
		rm_xb = rm_any_active ? 16'd0 : x_b[15:0];
		for (rli = 0; rli < NPHYS; rli = rli + 1) begin
			rm_xa = rm_xa | ({16{rm_oh[rli]}} & x_a[rli*32 +: 16]);
			rm_xb = rm_xb | ({16{rm_oh[rli]}} & x_b[rli*32 +: 16]);
		end
	end

	/* Helper & killed lane fault suppression (§5.12):
	 * - Skip any quad with no live (side = EXEC & COV & ~KILL) lanes.
	 * - A texf without .x takes the side lanes, so its helper/killed lanes never fetch or fault.
	 * - texf.x, texsz, texl, texb, texg and texqlod keep the EXEC lanes of live quads.
	 * - With GHCI_MINOR 0 there is no texf.x, and texf keeps them too. */
	reg [NQ-1:0] qm;
	reg [QW-1:0] ql;
	reg [NPHYS-1:0] send_lanes;
	integer i;
	always @(*) begin
		ql = {QW{1'b0}};
		send_lanes = {NPHYS{1'b0}};
		for (i = 0; i < NQ; i = i + 1) begin
			qm[i] = side[4*i +: 4] != 4'd0;
			if (qm[i]) begin
				ql = i[QW-1:0];
				send_lanes[4*i +: 4] = texf_live ? side[4*i +: 4] : exec[4*i +: 4];
			end
		end
	end
	wire take = mine && x_ready;
	wire take_idle = (st == IDLE) && rq_ready && mine;
	wire take_dref = (st_c == DREF) && rq_ready && mine;
	wire take_rmode = (st_c == RMODE) && rq_ready && mine;
	wire [19:0] rq_rdy_mine_g;
	wire [3:0]  rq_rdy_mine_p = {4{rq_ready && mine}} & en_post_tex1[3:0];
	genvar grm;
	generate
		for (grm = 0; grm < 20; grm = grm + 1) begin : g_rq_rdy_mine
			assign rq_rdy_mine_g[grm] = rq_rdy_mine_p[grm / 5] && en_post_tex_lo[(grm * 2) % 40];
		end
	endgenerate
	wire take_dref_b, take_dref_c;
	assign take_dref_b = take_dref;
	assign take_dref_c = take_dref;
	/* The record goes to the return half with the group's last pass. */
	wire push = !sa_tex_ctl && take && (rmode_pass ? (st_c == RMODE) : (st_c == DREF || !wide));

	assign x_ready = (st_c == IDLE || st_c == DREF || st_c == RMODE) && rq_ready;
	wire [3:0] qmask = lanes[q*4 +: 4];

	/* Non-uniform texture/sampler indexing per quad (when ENABLE_NON_UNIFORM_TEX_IDX != 0).
	 * Precompute 6 pairwise lane equalities per quad on capture (<= 7 cmos3) so SEND
	 * computes nu_sub_mask in <= 5 cmos3 with zero extra latency. */
	wire [3:0] nu_rem = qmask & ~nu_done;
	wire [1:0] nu_fl = nu_rem[0] ? 2'd0 : nu_rem[1] ? 2'd1 : nu_rem[2] ? 2'd2 : 2'd3;
	wire [15:0] nu_cur_slot, nu_cur_samp;
	wire [3:0] nu_sub_mask;
	wire nu_active = (ENABLE_NON_UNIFORM_TEX_IDX != 0) && nu_mode;
	wire nu_act_ctl = nu_active && en_post_tex_nu0[0];
	wire nu_act_sl0 = nu_active && en_post_tex_nu0[1];
	wire nu_act_sl1 = nu_active && en_post_tex_nu0[2];
	wire nu_act_sm0 = nu_active && en_post_tex_nu0[3];
	wire nu_act_sm1 = nu_active && en_post_tex_nu0[4];
	wire nu_ns_sm0  = nu_nosamp && en_post_tex_nu0[5];
	wire nu_ns_sm1  = nu_nosamp && en_post_tex_nu0[6];
	wire [3:0] eff_tx_mask = nu_act_ctl ? nu_sub_mask : qmask;
	wire eff_sub_last = nu_act_ctl ? ((nu_rem & ~nu_sub_mask) == 4'd0) : 1'b1;
	wire q_empty = (qmask == 4'd0);
	assign tx_valid = !sess_abort_tx_r && (st_d == SEND) && !q_empty && sb_ready;
	assign tx_mask = eff_tx_mask;
	assign tx_slot[7:0]       = nu_act_sl0 ? nu_cur_slot[7:0]  : tx_slot_r[7:0];
	assign tx_slot[15:8]      = nu_act_sl1 ? nu_cur_slot[15:8] : tx_slot_r[15:8];
	assign tx_samp_slot[7:0]  = nu_act_sm0 ? (nu_ns_sm0 ? 8'd0 : nu_cur_samp[7:0])  : tx_samp_slot_r[7:0];
	assign tx_samp_slot[15:8] = nu_act_sm1 ? (nu_ns_sm1 ? 8'd0 : nu_cur_samp[15:8]) : tx_samp_slot_r[15:8];

	generate
		if (ENABLE_NON_UNIFORM_TEX_IDX != 0) begin : g_nu_idx
			wire [NPHYS*16-1:0] nu_slot_bus, nu_samp_bus;
			wire [NQ*6-1:0] nu_peq_bus;
			wire nu_idle_cap = take_idle && rmode && is_texsz;
			wire nu_rmode_cap = take_rmode;
			genvar gnu_l, gnu_q;
			for (gnu_l = 0; gnu_l < NPHYS; gnu_l = gnu_l + 1) begin : g_nu_lane
				wire idle_we_lo  = nu_idle_cap  && en_post_tex_nu0[8 + (gnu_l & 7)];
				wire idle_we_hi  = nu_idle_cap  && en_post_tex_nu1[gnu_l & 7];
				wire rmode_we_lo = nu_rmode_cap && en_post_tex_nu1[8 + (gnu_l & 7)];
				wire rmode_we_hi = nu_rmode_cap && en_post_tex_sa[8 + (gnu_l & 7)];
				(* shreg_extract = "no" *) reg [7:0] sl_lo_r, sl_hi_r, sm_lo_r, sm_hi_r;
				always @(posedge clk) begin
					if (idle_we_lo) begin
						sl_lo_r <= x_b[gnu_l*32 +: 8];
						sm_lo_r <= 8'd0;
					end else if (rmode_we_lo) begin
						sl_lo_r <= x_a[gnu_l*32 +: 8];
						sm_lo_r <= x_b[gnu_l*32 +: 8];
					end
					if (idle_we_hi) begin
						sl_hi_r <= x_b[gnu_l*32 + 8 +: 8];
						sm_hi_r <= 8'd0;
					end else if (rmode_we_hi) begin
						sl_hi_r <= x_a[gnu_l*32 + 8 +: 8];
						sm_hi_r <= x_b[gnu_l*32 + 8 +: 8];
					end
				end
				assign nu_slot_bus[gnu_l*16 +: 16] = {sl_hi_r, sl_lo_r};
				assign nu_samp_bus[gnu_l*16 +: 16] = {sm_hi_r, sm_lo_r};
			end
			for (gnu_q = 0; gnu_q < NQ; gnu_q = gnu_q + 1) begin : g_nu_peq
				localparam integer QB = gnu_q * 4;
				wire [15:0] s0_i = x_b[(QB+0)*32 +: 16];
				wire [15:0] s1_i = x_b[(QB+1)*32 +: 16];
				wire [15:0] s2_i = x_b[(QB+2)*32 +: 16];
				wire [15:0] s3_i = x_b[(QB+3)*32 +: 16];
				wire [15:0] a0_r = x_a[(QB+0)*32 +: 16];
				wire [15:0] a1_r = x_a[(QB+1)*32 +: 16];
				wire [15:0] a2_r = x_a[(QB+2)*32 +: 16];
				wire [15:0] a3_r = x_a[(QB+3)*32 +: 16];
				wire [5:0] eq_idle = {
					(s2_i == s3_i), (s1_i == s3_i), (s1_i == s2_i),
					(s0_i == s3_i), (s0_i == s2_i), (s0_i == s1_i)
				};
				wire [5:0] eq_rmode = {
					(a2_r == a3_r) && (nu_nosamp || (s2_i == s3_i)),
					(a1_r == a3_r) && (nu_nosamp || (s1_i == s3_i)),
					(a1_r == a2_r) && (nu_nosamp || (s1_i == s2_i)),
					(a0_r == a3_r) && (nu_nosamp || (s0_i == s3_i)),
					(a0_r == a2_r) && (nu_nosamp || (s0_i == s2_i)),
					(a0_r == a1_r) && (nu_nosamp || (s0_i == s1_i))
				};
				reg [5:0] peq_r;
				always @(posedge clk or posedge rst_p) begin
					if (rst_p)
						peq_r <= 6'd0;
					else if (nu_idle_cap)
						peq_r <= eq_idle;
					else if (nu_rmode_cap)
						peq_r <= eq_rmode;
				end
				assign nu_peq_bus[gnu_q*6 +: 6] = peq_r;
			end
			reg [5:0] cur_peq;
			integer gpq;
			always @(*) begin
				cur_peq = 6'd0;
				for (gpq = 0; gpq < NQ; gpq = gpq + 1)
					if (q_ctrl == gpq[QW-1:0])
						cur_peq = nu_peq_bus[gpq*6 +: 6];
			end
			assign nu_sub_mask =
				nu_rem[0] ? {nu_rem[3] && cur_peq[2], nu_rem[2] && cur_peq[1], nu_rem[1] && cur_peq[0], 1'b1} :
				nu_rem[1] ? {nu_rem[3] && cur_peq[4], nu_rem[2] && cur_peq[3], 1'b1, 1'b0} :
				nu_rem[2] ? {nu_rem[3] && cur_peq[5], 1'b1, 1'b0, 1'b0} :
				            {nu_rem[3], 3'b000};
			wire [1:0] nu_fl_s0 = nu_fl & {2{en_post_tex0[0]}};
			wire [1:0] nu_fl_s1 = nu_fl & {2{en_post_tex0[1]}};
			wire [1:0] nu_fl_m0 = nu_fl & {2{en_post_tex0[2]}};
			wire [1:0] nu_fl_m1 = nu_fl & {2{en_post_tex0[3]}};
			wire [7:0] nqs_lo [0:3];
			wire [7:0] nqs_hi [0:3];
			wire [7:0] nqm_lo [0:3];
			wire [7:0] nqm_hi [0:3];
			genvar gnql;
			for (gnql = 0; gnql < 4; gnql = gnql + 1) begin : g_nu_qmux
				wire [QW-1:0] q_sl0 = q_rep_grp[gnql]     & {QW{en_post_tex0[4]}};
				wire [QW-1:0] q_sl1 = q_rep_grp[gnql]     & {QW{en_post_tex0[5]}};
				wire [QW-1:0] q_sm0 = q_rep_grp[4 + gnql] & {QW{en_post_tex0[6]}};
				wire [QW-1:0] q_sm1 = q_rep_grp[4 + gnql] & {QW{en_post_tex0[7]}};
				reg [7:0] r_sl0, r_sl1, r_sm0, r_sm1;
				integer nqi;
				always @(*) begin
					r_sl0 = nu_slot_bus[gnql*16 +: 8];
					r_sl1 = nu_slot_bus[gnql*16 + 8 +: 8];
					r_sm0 = nu_samp_bus[gnql*16 +: 8];
					r_sm1 = nu_samp_bus[gnql*16 + 8 +: 8];
					for (nqi = 1; nqi < NQ; nqi = nqi + 1) begin
						if (q_sl0 == nqi[QW-1:0]) r_sl0 = nu_slot_bus[(nqi*4 + gnql)*16 +: 8];
						if (q_sl1 == nqi[QW-1:0]) r_sl1 = nu_slot_bus[(nqi*4 + gnql)*16 + 8 +: 8];
						if (q_sm0 == nqi[QW-1:0]) r_sm0 = nu_samp_bus[(nqi*4 + gnql)*16 +: 8];
						if (q_sm1 == nqi[QW-1:0]) r_sm1 = nu_samp_bus[(nqi*4 + gnql)*16 + 8 +: 8];
					end
				end
				assign nqs_lo[gnql] = r_sl0;
				assign nqs_hi[gnql] = r_sl1;
				assign nqm_lo[gnql] = r_sm0;
				assign nqm_hi[gnql] = r_sm1;
			end
			assign nu_cur_slot[7:0]  = nqs_lo[nu_fl_s0];
			assign nu_cur_slot[15:8] = nqs_hi[nu_fl_s1];
			assign nu_cur_samp[7:0]  = nqm_lo[nu_fl_m0];
			assign nu_cur_samp[15:8] = nqm_hi[nu_fl_m1];
		end else begin : g_no_nu_idx
			assign nu_sub_mask = 4'd0;
			assign nu_cur_slot = 16'd0;
			assign nu_cur_samp = 16'd0;
		end
	endgenerate

	/* Quad q's coordinates (640 bits = 4 lanes in quad × 10 16-bit half-words per lane),
	 * stored in per-slice registers so each CE/mux net drives at most 16 bits. */
	wire [639:0] q_crd;
	genvar gq_l, ghw, gqi;
	generate
	for (gq_l = 0; gq_l < 4; gq_l = gq_l + 1) begin : g_qlane
		wire [QW-1:0] q_lane_0, q_lane_1;
		wire ti_l, td_l, th_l, cf_l;
		assign q_lane_0 = {QW{1'b0}};
		assign q_lane_1 = {QW{1'b0}};
		assign ti_l = take_idle;
		assign td_l = take_dref;
		assign th_l = three && en_post_tex0[12 + gq_l];
		assign cf_l = cform && en_post_tex0[8 + gq_l];
		for (ghw = 0; ghw < 10; ghw = ghw + 1) begin : g_qhw
			localparam SL_IDX = gq_l * 10 + ghw;
			localparam H_BIT = (ghw % 2) * 16;
			localparam W_IDX = ghw / 2;
			wire [QW-1:0] q_sl_lo, q_sl_hi;
			wire [NQ-1:0] ti_s, td_s, th_s, cf_s;
			assign q_sl_lo = q_rep_grp[SL_IDX / 5] & {QW{en_post_tex_lo[SL_IDX]}};
			assign q_sl_hi = q_rep_grp[SL_IDX / 5] & {QW{en_post_tex_hi[SL_IDX]}};
			genvar gq_a;
			for (gq_a = 0; gq_a < NQ; gq_a = gq_a + 1) begin : g_q_asic_buf
				assign ti_s[gq_a] = st_idle_ql[gq_a * 4 + gq_l] && rq_rdy_mine_g[SL_IDX / 2] && en_post_tex_lo[SL_IDX];
				assign td_s[gq_a] = st_dref_ql[gq_a * 4 + gq_l] && rq_rdy_mine_g[SL_IDX / 2] && en_post_tex_hi[SL_IDX];
				assign th_s[gq_a] = th_l && en_post_tex_lo[(ghw * 4 + gq_a) % 40];
				assign cf_s[gq_a] = cf_l && en_post_tex_hi[(ghw * 4 + gq_a) % 40];
			end
			wire [NQ*16-1:0] crd_sl;

			for (gqi = 0; gqi < NQ; gqi = gqi + 1) begin : g_qinst
				localparam L_IDX = gqi * 4 + gq_l;
				(* shreg_extract = "no" *) reg [15:0] crd_inst_r;
				wire [15:0] xa_h = x_a[L_IDX*32 + H_BIT +: 16];
				wire [15:0] xb_h = x_b[L_IDX*32 + H_BIT +: 16];
				wire [15:0] xc_h = x_c[L_IDX*32 + H_BIT +: 16];
				wire [15:0] idle_d = (W_IDX == 0) ? xa_h :
				                     (W_IDX == 1) ? xc_h :
				                     (W_IDX == 2) ? xb_h : 16'd0;
				wire th_b0 = th_s[gqi] && en_post_tex_lo[(SL_IDX + gqi * 10 + 1) % 40];
				wire th_b1 = th_s[gqi] && en_post_tex_hi[(SL_IDX + gqi * 10 + 1) % 40];
				wire [7:0] dref_lo = (W_IDX == 3) ? (th_b0 ? (cf_s[gqi] ? xc_h[7:0]  : 8'd0) : xa_h[7:0]) :
				                     (W_IDX == 4) ? (th_b0 ? xa_h[7:0]  : 8'd0) : crd_inst_r[7:0];
				wire [7:0] dref_hi = (W_IDX == 3) ? (th_b1 ? (cf_s[gqi] ? xc_h[15:8] : 8'd0) : xa_h[15:8]) :
				                     (W_IDX == 4) ? (th_b1 ? xa_h[15:8] : 8'd0) : crd_inst_r[15:8];
				wire [15:0] dref_d = {dref_hi, dref_lo};
				always @(posedge clk) begin
					if (ti_s[gqi])
						crd_inst_r <= idle_d;
					else if (td_s[gqi] && (W_IDX >= 3))
						crd_inst_r <= dref_d;
				end
				assign crd_sl[gqi*16 +: 16] = crd_inst_r;
			end

			reg [7:0] q_crd_lo, q_crd_hi;
			integer qsi;
			always @(*) begin
				q_crd_lo = crd_sl[0 +: 8];
				q_crd_hi = crd_sl[8 +: 8];
				for (qsi = 1; qsi < NQ; qsi = qsi + 1) begin
					if (q_sl_lo == qsi[QW-1:0])
						q_crd_lo = crd_sl[qsi*16 +: 8];
					if (q_sl_hi == qsi[QW-1:0])
						q_crd_hi = crd_sl[qsi*16 + 8 +: 8];
				end
			end
			assign q_crd[SL_IDX*16 +: 16] = {q_crd_hi, q_crd_lo};
		end
	end
	endgenerate
	assign tx_coord = q_crd;
	wire [31:0] qn = ({{(32 - GRP_W){1'b0}}, grp} << QS) |
		(NQ > 1 ? {{(32 - QW){1'b0}}, q} : 32'd0);
	wire [QW-1:0] q_next;
	wire qn_co_unused;
	am_add #(.W(QW)) u_q (.a(q_ctrl), .b({QW{1'b0}}), .ci(1'b1), .s(q_next), .co(qn_co_unused));
	wire [2:0] qnum = qn[2:0];
	wire [5:0] wpad = {{(6 - WARP_W){1'b0}}, warp};
	assign tx_tag = {3'd0, wpad[2:0], qnum, rd};
	assign tx_last = last && (q == lastq) && eff_sub_last;

	/* Track outstanding TU quad transactions for clean sess_abort drain (am_add/am_sub). */
	wire tx_fire = tx_valid && tx_ready;
	wire tr_fire = tr_valid && tr_ready;
	wire [5:0] ifq_p1, ifq_m1;
	wire ifq_co_u, ifq_bo_u;
	am_add #(.W(6)) u_ifq_p1 (.a(inflight_q_cnt), .b(6'd1), .ci(1'b0), .s(ifq_p1), .co(ifq_co_u));
	am_sub #(.W(6)) u_ifq_m1 (.a(inflight_q_cnt), .b(6'd1), .bi(1'b0), .d(ifq_m1), .bo(ifq_bo_u));
	always @(posedge clk or posedge rst_p) begin
		if (rst_p)
			inflight_q_cnt <= 6'd0;
		else if (tx_fire && !tr_fire)
			inflight_q_cnt <= ifq_p1;
		else if (!tx_fire && tr_fire && (inflight_q_cnt != 6'd0))
			inflight_q_cnt <= ifq_m1;
	end
	assign tex_busy = (inflight_q_cnt != 6'd0) || (!sess_abort_tx_r && ((st != IDLE) || ret_busy));

	(* dont_touch = "true" *)
	wire take_idle_a = take_idle && en_post_tex1[10];
	(* dont_touch = "true" *)
	wire take_idle_b = take_idle && en_post_tex1[11];
	(* dont_touch = "true" *)
	wire take_idle_c = take_idle && en_post_tex1[12];

	wire take_idle_b0 = (st_b == IDLE) && take_idle && en_post_tex1[4];
	wire take_idle_b1 = (st_b == IDLE) && take_idle && en_post_tex1[5];
	wire take_idle_c0 = (st_c == IDLE) && take_idle && en_post_tex1[6];
	wire take_idle_c1a = (st_c == IDLE) && take_idle && en_post_tex1[7];
	wire take_idle_c1b = (st_c == IDLE) && take_idle && en_post_tex1[13];
	wire take_dref_c0 = (st_c == DREF) && take_dref_c && en_post_tex1[8];
	wire take_dref_c1a = (st_c == DREF) && take_dref_c && en_post_tex1[9];
	wire take_dref_c1b = (st_c == DREF) && take_dref_c && en_post_tex1[12];
	wire send_done_q  = q_empty || (tx_valid && tx_ready && eff_sub_last);
	wire send_last_clr_a = (st_c == SEND) && send_done_q && (q == lastq) && en_post_tex1[14];
	wire send_last_clr_b = (st_c == SEND) && send_done_q && (q == lastq) && en_post_tex1[15];
	wire send_adv_0   = (st_b == SEND) && send_done_q && en_post_tex1[10];
	wire send_adv_1   = (st_b == SEND) && send_done_q && en_post_tex1[11];

	integer kqr;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			for (kqr = 0; kqr < 8; kqr = kqr + 1)
				q_rep_grp[kqr] <= {QW{1'b0}};
		end else if (sa_tex_qrep) begin
			for (kqr = 0; kqr < 8; kqr = kqr + 1)
				q_rep_grp[kqr] <= {QW{1'b0}};
		end else begin
			if (take_idle_b0) begin
				for (kqr = 0; kqr < 4; kqr = kqr + 1)
					q_rep_grp[kqr] <= {QW{1'b0}};
			end
			if (take_idle_b1) begin
				for (kqr = 4; kqr < 8; kqr = kqr + 1)
					q_rep_grp[kqr] <= {QW{1'b0}};
			end
			if (send_adv_0) begin
				for (kqr = 0; kqr < 4; kqr = kqr + 1)
					q_rep_grp[kqr] <= q_next;
			end
			if (send_adv_1) begin
				for (kqr = 4; kqr < 8; kqr = kqr + 1)
					q_rep_grp[kqr] <= q_next;
			end
		end
	end

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st_idle_ql[2*NQ-1:0] <= {(2*NQ){1'b1}};
			st_dref_ql[2*NQ-1:0] <= {(2*NQ){1'b0}};
		end else if (sa_tex_ql0) begin
			st_idle_ql[2*NQ-1:0] <= {(2*NQ){1'b1}};
			st_dref_ql[2*NQ-1:0] <= {(2*NQ){1'b0}};
		end else begin
			if (take_idle_c1a) begin
				if (wide) begin
					st_idle_ql[2*NQ-1:0] <= {(2*NQ){1'b0}};
					st_dref_ql[2*NQ-1:0] <= {(2*NQ){1'b1}};
				end else if (rmode_pass || qm != {NQ{1'b0}}) begin
					st_idle_ql[2*NQ-1:0] <= {(2*NQ){1'b0}};
				end
			end
			if (take_dref_c1a) begin
				st_dref_ql[2*NQ-1:0] <= {(2*NQ){1'b0}};
				if (!rmode_pass && qm == {NQ{1'b0}})
					st_idle_ql[2*NQ-1:0] <= {(2*NQ){1'b1}};
			end
			if (take_rmode && (qm == {NQ{1'b0}}))
				st_idle_ql[2*NQ-1:0] <= {(2*NQ){1'b1}};
			if (send_last_clr_a)
				st_idle_ql[2*NQ-1:0] <= {(2*NQ){1'b1}};
		end
	end

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st_idle_ql[4*NQ-1:2*NQ] <= {(2*NQ){1'b1}};
			st_dref_ql[4*NQ-1:2*NQ] <= {(2*NQ){1'b0}};
		end else if (sa_tex_ql1) begin
			st_idle_ql[4*NQ-1:2*NQ] <= {(2*NQ){1'b1}};
			st_dref_ql[4*NQ-1:2*NQ] <= {(2*NQ){1'b0}};
		end else begin
			if (take_idle_c1b) begin
				if (wide) begin
					st_idle_ql[4*NQ-1:2*NQ] <= {(2*NQ){1'b0}};
					st_dref_ql[4*NQ-1:2*NQ] <= {(2*NQ){1'b1}};
				end else if (rmode_pass || qm != {NQ{1'b0}}) begin
					st_idle_ql[4*NQ-1:2*NQ] <= {(2*NQ){1'b0}};
				end
			end
			if (take_dref_c1b) begin
				st_dref_ql[4*NQ-1:2*NQ] <= {(2*NQ){1'b0}};
				if (!rmode_pass && qm == {NQ{1'b0}})
					st_idle_ql[4*NQ-1:2*NQ] <= {(2*NQ){1'b1}};
			end
			if (take_rmode && (qm == {NQ{1'b0}}))
				st_idle_ql[4*NQ-1:2*NQ] <= {(2*NQ){1'b1}};
			if (send_last_clr_b)
				st_idle_ql[4*NQ-1:2*NQ] <= {(2*NQ){1'b1}};
		end
	end

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			nu_mode   <= 1'b0;
			nu_nosamp <= 1'b0;
			nu_done   <= 4'd0;
		end else if (sa_tex_nu) begin
			nu_mode   <= 1'b0;
			nu_nosamp <= 1'b0;
			nu_done   <= 4'd0;
		end else begin
			if (take_idle_b) begin
				nu_mode   <= (ENABLE_NON_UNIFORM_TEX_IDX != 0) && rmode;
				nu_nosamp <= is_texf || is_texsz;
				nu_done   <= 4'd0;
			end
			if (send_adv_0)
				nu_done <= 4'd0;
			else if ((st_b == SEND) && tx_valid && tx_ready && nu_act_ctl)
				nu_done <= nu_done | nu_sub_mask;
			if ((st_b == RMODE) && take_rmode)
				nu_done <= 4'd0;
		end
	end

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st <= IDLE;
			st_b <= IDLE;
			st_c <= IDLE;
			st_d <= IDLE;
			lanes <= {NPHYS{1'b0}};
			last <= 1'b0;
			q <= {QW{1'b0}};
			q_ctrl <= {QW{1'b0}};
			lastq <= {QW{1'b0}};
			warp <= {WARP_W{1'b0}};
			grp <= {GRP_W{1'b0}};
			rd <= 7'd0;
			tx_vs <= 1'b0;
			tx_cs <= 1'b0;
			tx_op <= 8'd0;
			tx_slot_r <= 16'd0;
			tx_samp_slot_r <= 16'd0;
			tx_off <= 12'd0;
		end else if (sa_tex_st) begin
			st <= IDLE;
			st_b <= IDLE;
			st_c <= IDLE;
			st_d <= IDLE;
			lanes <= {NPHYS{1'b0}};
			last <= 1'b0;
			q <= {QW{1'b0}};
			q_ctrl <= {QW{1'b0}};
			lastq <= {QW{1'b0}};
		end else begin
			if (take_idle_a) begin
				warp <= x_warp;
				grp <= x_grp;
				rd <= x_uop[ATG_UOP_RD +: 7];
				tx_vs <= x_info[17:16] == 2'd0;
				tx_cs <= x_info[17:16] == 2'd2;
			end
			if (take_idle_b) begin
				tx_op <= {1'b0, x_uop[ATG_UOP_OP +: 7]};
				if (!rmode) begin
					tx_slot_r <= {10'd0, x_uop[ATG_UOP_TEX_HI +: 2], x_uop[ATG_UOP_SUB +: 4]};
					tx_samp_slot_r <= {10'd0, x_uop[ATG_UOP_SAMP_SLOT +: 6]};
				end else if (is_texsz) begin
					tx_slot_r <= rm_xb;
					tx_samp_slot_r <= 16'd0;
				end
			end
			if (take_idle_c) begin
				tx_off <= x_uop[ATG_UOP_IMM +: 12];
			end
			if (take_idle_b0) begin
				last <= x_last;
				q <= {QW{1'b0}};
				q_ctrl <= {QW{1'b0}};
			end
			if (take_idle_b1) begin
				lastq <= ql;
			end
			if (send_adv_0) begin
				q <= q_next;
				q_ctrl <= q_next;
			end
			case (st_b)
			IDLE: if (take_idle) begin
				if (wide) begin
					st <= DREF;
					st_b <= DREF;
					st_c <= DREF;
					st_d <= DREF;
				end else if (rmode_pass) begin
					st <= RMODE;
					st_b <= RMODE;
					st_c <= RMODE;
					st_d <= RMODE;
				end else if (qm != {NQ{1'b0}}) begin
					st <= SEND;
					st_b <= SEND;
					st_c <= SEND;
					st_d <= SEND;
				end
			end
			DREF: if (take_dref_b) begin
				last <= x_last;
				lastq <= ql;
				if (rmode_pass) begin
					st <= RMODE;
					st_b <= RMODE;
					st_c <= RMODE;
					st_d <= RMODE;
				end else if (qm != {NQ{1'b0}}) begin
					st <= SEND;
					st_b <= SEND;
					st_c <= SEND;
					st_d <= SEND;
				end else begin
					st <= IDLE;
					st_b <= IDLE;
					st_c <= IDLE;
					st_d <= IDLE;
				end
			end
			RMODE: if (take_rmode) begin
				tx_slot_r <= rm_xa;
				tx_samp_slot_r <= rm_xb;
				last <= x_last;
				lastq <= ql;
				if (qm != {NQ{1'b0}}) begin
					st <= SEND;
					st_b <= SEND;
					st_c <= SEND;
					st_d <= SEND;
				end else begin
					st <= IDLE;
					st_b <= IDLE;
					st_c <= IDLE;
					st_d <= IDLE;
				end
			end
			SEND: if (send_done_q) begin
				if (q == lastq) begin
					st <= IDLE;
					st_b <= IDLE;
					st_c <= IDLE;
					st_d <= IDLE;
				end
			end
			default: begin
				st <= IDLE;
				st_b <= IDLE;
				st_c <= IDLE;
				st_d <= IDLE;
			end
			endcase
			if (take_idle_c0)
				lanes <= send_lanes;
			if (take_dref_c0)
				lanes <= send_lanes;
			if (take_rmode)
				lanes <= send_lanes;
		end
	end

	atg_su_tex_ret #(
		.NPHYS(NPHYS), .WARP_W(WARP_W), .GRP_W(GRP_W), .SBE_W(SBE_W),
		.ENABLE_NON_UNIFORM_TEX_IDX(ENABLE_NON_UNIFORM_TEX_IDX)
	) ret (
		.clk(clk), .rst_n(rst_n), .sess_abort(sa_tex_ret), .ret_busy(ret_busy),
		.rq_valid(push), .rq_ready(rq_ready), .rq_warp(x_warp), .rq_grp(x_grp),
		.rq_rd(x_uop[ATG_UOP_RD +: 7]), .rq_sbe(x_sbe), .rq_last(x_last),
		.rq_sz(x_uop[ATG_UOP_OP +: 2] == 2'd3), .rq_qmask(qm), .rq_vlanes(send_lanes), .rq_lanes(exec),
		.sb_valid(tx_fire), .sb_ready(sb_ready), .sb_mask(eff_tx_mask), .sb_last(eff_sub_last),
		.tr_valid(tr_valid), .tr_ready(tr_ready), .tr_data(tr_data),
		.l_valid(l_valid), .l_ready(l_ready), .l_warp(l_warp), .l_grp(l_grp), .l_rd(l_rd),
		.l_data(l_data), .l_lanes(l_lanes), .l_wr(l_wr), .l_last(l_last), .l_sbe(l_sbe),
		.l_cls(l_cls)
	);

	wire unused_ok = &{1'b0, x_pc, x_info[31:18], x_info[15:0], x_uop, tr_tag, tr_last, wpad[5:3], qn[31:3],
		(NWARPS != 0), nu_fl, nu_cur_slot, nu_cur_samp, nu_sub_mask, nu_done,
		ifq_co_u, ifq_bo_u, en_post_tex_sa[15:7], en_post_tex_nu0[15:7], en_post_tex_nu1};
endmodule

`default_nettype wire
