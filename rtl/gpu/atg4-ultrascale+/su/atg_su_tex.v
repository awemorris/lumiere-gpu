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
 * tx_slot_oob tells the TU which slots are 16 or more, so that the TU does
 * not compare the 16-bit numbers itself.  An immediate slot gives it with the
 * instruction's load; a slot read from a register (.idx) gives it the cycle
 * after, and tx_valid waits that cycle.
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
	(* MAX_FANOUT = 16 *) output wire [15:0] tx_slot,
	(* MAX_FANOUT = 16 *) output wire [15:0] tx_samp_slot,
	output wire [1:0] tx_slot_oob,	/* tx_samp_slot[15:4] != 0, tx_slot[15:4] != 0 */
	output reg tx_vs,	/* a vertex warp's request (the vertex stage's slots) */
	(* MAX_FANOUT = 16 *) output reg tx_cs,	/* a compute warp's request (compute bind point) */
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
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [1:0] st_b;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [1:0] st_c;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [1:0] st_d;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [4*NQ-1:0] st_idle_ql;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [4*NQ-1:0] st_dref_ql;
	reg [QW-1:0] q_rep_grp [0:7];
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *)
`endif
	reg [QW-1:0] q;
	reg [QW-1:0] lastq;
	reg [QW-1:0] q_ctrl;
	reg [NPHYS-1:0] lanes;
	reg [WARP_W-1:0] warp;
	reg [GRP_W-1:0] grp;
	reg [6:0] rd;
	reg last;
	reg [15:0] tx_slot_r, tx_samp_slot_r;
	reg [1:0] oob_r;	/* {sampler, texture}: the registered slot is 16 or more */
	reg oob_pend;	/* the slots came from a register: oob_r is loaded next cycle */
	reg [5:0] inflight_q_cnt;
	reg nu_mode;
	reg nu_nosamp;
	reg [3:0] nu_done;
	reg [NPHYS*16-1:0] nu_slot_r;
	reg [NPHYS*16-1:0] nu_samp_r;

	wire mine = !sess_abort && x_valid && x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_TEX;
	wire cform = x_uop[ATG_UOP_OP + ATG_TEX_CFORM];
	wire three = x_uop[ATG_UOP_THREE];	/* a .3 form (atg_su_dec) */
	wire wide = cform || three;	/* two operand passes */
	wire is_texf = x_uop[ATG_UOP_OP +: 2] == 2'd2;
	wire is_texsz = x_uop[ATG_UOP_OP +: 2] == 2'd3;
	wire texf_live = (GHCI_MINOR != 0) && is_texf && !x_uop[ATG_UOP_OP + ATG_TEX_FETCHX];	/* texf without .x */
	wire rmode = x_uop[ATG_UOP_SUB + 4];	/* w1[21] Register mode (.idx) */
	wire rmode_pass = rmode && !is_texsz;
	wire [NPHYS-1:0] exec = x_mask[NPHYS-1:0];
	wire [NPHYS-1:0] side = x_mask[2*NPHYS-1:NPHYS];
	wire rq_ready;
	wire sb_ready;
	wire ret_busy;

	/* First active live (side) lane's low 16 bits for uniform Register-mode .idx */
	reg [15:0] rm_xa, rm_xb;
	integer rli;
	always @(*) begin
		rm_xa = x_a[15:0];
		rm_xb = x_b[15:0];
		for (rli = NPHYS - 1; rli >= 0; rli = rli - 1) begin
			if (exec[rli]) begin
				rm_xa = x_a[rli*32 +: 16];
				rm_xb = x_b[rli*32 +: 16];
			end
		end
		for (rli = NPHYS - 1; rli >= 0; rli = rli - 1) begin
			if (side[rli]) begin
				rm_xa = x_a[rli*32 +: 16];
				rm_xb = x_b[rli*32 +: 16];
			end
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
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 16 *)
`endif
	wire take_idle = (st == IDLE) && rq_ready && mine;
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 16 *)
`endif
	wire take_dref = (st_c == DREF) && rq_ready && mine;
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 16 *)
`endif
	wire take_rmode = (st_c == RMODE) && rq_ready && mine;
	wire [19:0] rq_rdy_mine_g;
	wire [3:0]  rq_rdy_mine_p = {4{rq_ready && mine}};
	genvar grm;
	generate
		for (grm = 0; grm < 20; grm = grm + 1) begin : g_rq_rdy_mine
			assign rq_rdy_mine_g[grm] = rq_rdy_mine_p[grm / 5];
		end
	endgenerate
	wire take_dref_b, take_dref_c;
`ifdef SYNTH_KINTEX7
	LUT1 #(.INIT(2'b10)) u_tdrb (.I0(take_dref), .O(take_dref_b));
	LUT1 #(.INIT(2'b10)) u_tdrc (.I0(take_dref), .O(take_dref_c));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign take_dref_b = take_dref;
	assign take_dref_c = take_dref;
`else
	assign take_dref_b = take_dref;
	assign take_dref_c = take_dref;
`endif
	/* The record goes to the return half with the group's last pass. */
	wire push = !sess_abort && take && (rmode_pass ? (st_c == RMODE) : (st_c == DREF || !wide));

	assign x_ready = (st_c == IDLE || st_c == DREF || st_c == RMODE) && rq_ready;
	wire [3:0] qmask = lanes[q*4 +: 4];

	/* Non-uniform texture/sampler indexing per quad (when ENABLE_NON_UNIFORM_TEX_IDX != 0). */
	wire [3:0] nu_rem = qmask & ~nu_done;
	wire [1:0] nu_fl = nu_rem[0] ? 2'd0 : nu_rem[1] ? 2'd1 : nu_rem[2] ? 2'd2 : 2'd3;
	reg [15:0] nu_q_slot [0:3];
	reg [15:0] nu_q_samp [0:3];
	integer nqi, nql;
	always @(*) begin
		for (nql = 0; nql < 4; nql = nql + 1) begin
			nu_q_slot[nql] = nu_slot_r[nql*16 +: 16];
			nu_q_samp[nql] = nu_samp_r[nql*16 +: 16];
			for (nqi = 1; nqi < NQ; nqi = nqi + 1) begin
				if (q == nqi[QW-1:0]) begin
					nu_q_slot[nql] = nu_slot_r[(nqi*4 + nql)*16 +: 16];
					nu_q_samp[nql] = nu_samp_r[(nqi*4 + nql)*16 +: 16];
				end
			end
		end
	end
	wire [15:0] nu_cur_slot = nu_q_slot[nu_fl];
	wire [15:0] nu_cur_samp = nu_q_samp[nu_fl];
	wire [3:0] nu_sub_mask;
	genvar gnl, gnj;
	generate
		for (gnl = 0; gnl < 4; gnl = gnl + 1) begin : g_nu_sm
`ifdef SYNTH_KINTEX_ULTRASCALE
			wire [3:0] nu_eq_vec;
			for (gnj = 0; gnj < 4; gnj = gnj + 1) begin : g_nu_eq
				if (gnj == gnl) begin : g_self
					assign nu_eq_vec[gnj] = 1'b1;
				end else begin : g_pair
					assign nu_eq_vec[gnj] = (nu_q_slot[gnl] == nu_q_slot[gnj]) &&
						(nu_nosamp || (nu_q_samp[gnl] == nu_q_samp[gnj]));
				end
			end
			assign nu_sub_mask[gnl] = nu_rem[gnl] && nu_eq_vec[nu_fl];
`else
			assign nu_sub_mask[gnl] = nu_rem[gnl] && (nu_q_slot[gnl] == nu_cur_slot) &&
				(nu_nosamp || (nu_q_samp[gnl] == nu_cur_samp));
`endif
		end
	endgenerate
	wire nu_active   = (ENABLE_NON_UNIFORM_TEX_IDX != 0) && nu_mode;
	wire [3:0] eff_tx_mask = nu_active ? nu_sub_mask : qmask;
	wire eff_sub_last = nu_active ? ((nu_rem & ~nu_sub_mask) == 4'd0) : 1'b1;
	wire q_empty = (qmask == 4'd0);
	assign tx_valid = !sess_abort && (st_d == SEND) && !q_empty && sb_ready && !oob_pend;
	assign tx_mask = eff_tx_mask;
	assign tx_slot = nu_active ? nu_cur_slot : tx_slot_r;
	assign tx_samp_slot = nu_active ? (nu_nosamp ? 16'd0 : nu_cur_samp) : tx_samp_slot_r;
	assign tx_slot_oob = nu_active ? {!nu_nosamp && (|nu_cur_samp[15:4]), |nu_cur_slot[15:4]} : oob_r;

	/* Quad q's coordinates (640 bits = 4 lanes in quad × 10 16-bit half-words per lane),
	 * stored in per-slice registers so each CE/mux net drives at most 16 bits. */
	wire [639:0] q_crd;
	genvar gq_l, ghw, gqi;
	generate
	for (gq_l = 0; gq_l < 4; gq_l = gq_l + 1) begin : g_qlane
		wire [QW-1:0] q_lane_0, q_lane_1;
`ifdef SYNTH_KINTEX_ULTRASCALE
		(* max_fanout = 16 *)
`endif
		wire ti_l;
		wire td_l, th_l, cf_l;
`ifdef SYNTH_KINTEX7
		genvar gqw_l;
		for (gqw_l = 0; gqw_l < QW; gqw_l = gqw_l + 1) begin : g_q_l_buf
			LUT1 #(.INIT(2'b10)) u_buf_ql0 (.I0(q[gqw_l]), .O(q_lane_0[gqw_l]));
			LUT1 #(.INIT(2'b10)) u_buf_ql1 (.I0(q[gqw_l]), .O(q_lane_1[gqw_l]));
		end
		LUT1 #(.INIT(2'b10)) u_buf_til (.I0(take_idle), .O(ti_l));
		LUT1 #(.INIT(2'b10)) u_buf_tdl (.I0(take_dref), .O(td_l));
		LUT1 #(.INIT(2'b10)) u_buf_thl (.I0(three), .O(th_l));
		LUT1 #(.INIT(2'b10)) u_buf_cfl (.I0(cform), .O(cf_l));
`elsif SYNTH_KINTEX_ULTRASCALE
		genvar gqw_l;
		for (gqw_l = 0; gqw_l < QW; gqw_l = gqw_l + 1) begin : g_q_l_buf
			assign q_lane_0[gqw_l] = q[gqw_l];
			assign q_lane_1[gqw_l] = q[gqw_l];
		end
		LUT1 #(.INIT(2'b10)) u_buf_til (.I0(take_idle), .O(ti_l));
		assign td_l = take_dref;
		assign th_l = three;
		assign cf_l = cform;
`else
		assign q_lane_0 = {QW{1'b0}};
		assign q_lane_1 = {QW{1'b0}};
		assign ti_l = take_idle;
		assign td_l = take_dref;
		assign th_l = three;
		assign cf_l = cform;
`endif
		for (ghw = 0; ghw < 10; ghw = ghw + 1) begin : g_qhw
			localparam SL_IDX = gq_l * 10 + ghw;
			localparam H_BIT = (ghw % 2) * 16;
			localparam W_IDX = ghw / 2;
			wire [QW-1:0] q_sl_lo, q_sl_hi;
			wire [NQ-1:0] ti_s, td_s, th_s, cf_s;
`ifdef SYNTH_KINTEX7
			genvar gqw_s;
			for (gqw_s = 0; gqw_s < QW; gqw_s = gqw_s + 1) begin : g_q_s_buf
				wire q_in = (ghw < 5) ? q_lane_0[gqw_s] : q_lane_1[gqw_s];
				LUT1 #(.INIT(2'b10)) u_buf_qlo (.I0(q_in), .O(q_sl_lo[gqw_s]));
				LUT1 #(.INIT(2'b10)) u_buf_qhi (.I0(q_in), .O(q_sl_hi[gqw_s]));
			end
			genvar gq_b;
			for (gq_b = 0; gq_b < NQ; gq_b = gq_b + 1) begin : g_q_ctl_buf
				LUT1 #(.INIT(2'b10)) u_buf_tis (.I0(ti_l), .O(ti_s[gq_b]));
				LUT1 #(.INIT(2'b10)) u_buf_tds (.I0(td_l), .O(td_s[gq_b]));
				LUT1 #(.INIT(2'b10)) u_buf_ths (.I0(th_l), .O(th_s[gq_b]));
				LUT1 #(.INIT(2'b10)) u_buf_cfs (.I0(cf_l), .O(cf_s[gq_b]));
			end
`elsif SYNTH_KINTEX_ULTRASCALE
			genvar gqw_s;
			for (gqw_s = 0; gqw_s < QW; gqw_s = gqw_s + 1) begin : g_q_s_buf
				wire q_in = (ghw < 5) ? q_lane_0[gqw_s] : q_lane_1[gqw_s];
				assign q_sl_lo[gqw_s] = q_in;
				assign q_sl_hi[gqw_s] = q_in;
			end
			genvar gq_b;
			for (gq_b = 0; gq_b < NQ; gq_b = gq_b + 1) begin : g_q_ctl_buf
				assign ti_s[gq_b] = ti_l;
				assign td_s[gq_b] = td_l;
				assign th_s[gq_b] = th_l;
				assign cf_s[gq_b] = cf_l;
			end
`else
			assign q_sl_lo = q_rep_grp[SL_IDX / 5];
			assign q_sl_hi = q_rep_grp[SL_IDX / 5];
			genvar gq_a;
			for (gq_a = 0; gq_a < NQ; gq_a = gq_a + 1) begin : g_q_asic_buf
				assign ti_s[gq_a] = st_idle_ql[gq_a * 4 + gq_l] && rq_rdy_mine_g[SL_IDX / 2];
				assign td_s[gq_a] = st_dref_ql[gq_a * 4 + gq_l] && rq_rdy_mine_g[SL_IDX / 2];
				assign th_s[gq_a] = th_l;
				assign cf_s[gq_a] = cf_l;
			end
`endif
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
				wire th_b0 = th_s[gqi];
				wire th_b1 = th_s[gqi];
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

	/* Track outstanding TU quad transactions for clean sess_abort drain. */
	wire tx_fire = tx_valid && tx_ready;
	wire tr_fire = tr_valid && tr_ready;
	reg  inflight_q_nz_r;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			inflight_q_cnt  <= 6'd0;
			inflight_q_nz_r <= 1'b0;
		end else if (tx_fire && !tr_fire) begin
			inflight_q_cnt  <= inflight_q_cnt + 6'd1;
			inflight_q_nz_r <= 1'b1;
		end else if (!tx_fire && tr_fire && (inflight_q_cnt != 6'd0)) begin
			inflight_q_cnt  <= inflight_q_cnt - 6'd1;
			inflight_q_nz_r <= (inflight_q_cnt > 6'd1);
		end
	end
	assign tex_busy = inflight_q_nz_r || (!sess_abort && ((st != IDLE) || ret_busy));

`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire take_idle_a_raw = !rst_p && take_idle;
	(* max_fanout = 16 *) wire take_idle_a;
	LUT1 #(.INIT(2'b10)) u_buf_tia (.I0(take_idle_a_raw), .O(take_idle_a));
	(* max_fanout = 16 *)
	wire take_idle_b = !rst_p && take_idle;
	wire take_idle_c_raw = !rst_p && take_idle;
	(* max_fanout = 16 *) wire take_idle_c;
	LUT1 #(.INIT(2'b10)) u_buf_tic (.I0(take_idle_c_raw), .O(take_idle_c));
`else
	wire take_idle_a = !rst_p && take_idle;
	wire take_idle_b = !rst_p && take_idle;
	wire take_idle_c = !rst_p && take_idle;
`endif

`ifdef SYNTH_KINTEX7
	wire take_idle_b0 = take_idle;
	wire take_idle_b1 = take_idle;
	wire take_idle_c0 = take_idle;
	wire take_idle_c1a = take_idle;
	wire take_idle_c1b = take_idle;
	wire take_dref_c0 = take_dref_c;
	wire take_dref_c1a = take_dref_c;
	wire take_dref_c1b = take_dref_c;
	wire send_last_clr_a = (st_c == SEND) && (q_empty || (tx_valid && tx_ready && eff_sub_last)) && (q == lastq);
	wire send_last_clr_b = (st_c == SEND) && (q_empty || (tx_valid && tx_ready && eff_sub_last)) && (q == lastq);
	wire send_adv_0 = (st_b == SEND) && (q_empty || (tx_valid && tx_ready && eff_sub_last));
	wire send_adv_1 = (st_b == SEND) && (q_empty || (tx_valid && tx_ready && eff_sub_last));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire take_idle_b0 = take_idle;
	wire take_idle_b1 = take_idle;
	wire take_idle_c0 = take_idle;
	wire take_idle_c1a = take_idle;
	wire take_idle_c1b = take_idle;
	wire take_dref_c0 = take_dref_c;
	wire take_dref_c1a = take_dref_c;
	wire take_dref_c1b = take_dref_c;
	wire send_last_clr_a = (st_c == SEND) && (q_empty || (tx_valid && tx_ready && eff_sub_last)) && (q == lastq);
	wire send_last_clr_b = (st_c == SEND) && (q_empty || (tx_valid && tx_ready && eff_sub_last)) && (q == lastq);
	wire send_adv_0 = (st_b == SEND) && (q_empty || (tx_valid && tx_ready && eff_sub_last));
	wire send_adv_1 = (st_b == SEND) && (q_empty || (tx_valid && tx_ready && eff_sub_last));
`else
	wire take_idle_b0 = (st_b == IDLE) && take_idle;
	wire take_idle_b1 = (st_b == IDLE) && take_idle;
	wire take_idle_c0 = (st_c == IDLE) && take_idle;
	wire take_idle_c1a = (st_c == IDLE) && take_idle;
	wire take_idle_c1b = (st_c == IDLE) && take_idle;
	wire take_dref_c0 = (st_c == DREF) && take_dref_c;
	wire take_dref_c1a = (st_c == DREF) && take_dref_c;
	wire take_dref_c1b = (st_c == DREF) && take_dref_c;
	wire send_last_clr_a = (st_c == SEND) && (q_empty || (tx_valid && tx_ready && eff_sub_last)) && (q == lastq);
	wire send_last_clr_b = (st_c == SEND) && (q_empty || (tx_valid && tx_ready && eff_sub_last)) && (q == lastq);
	wire send_adv_0   = (st_b == SEND) && (q_empty || (tx_valid && tx_ready && eff_sub_last));
	wire send_adv_1   = (st_b == SEND) && (q_empty || (tx_valid && tx_ready && eff_sub_last));
`endif

	integer kqr, knu;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			for (kqr = 0; kqr < 8; kqr = kqr + 1)
				q_rep_grp[kqr] <= {QW{1'b0}};
			st <= IDLE;
			st_b <= IDLE;
			st_c <= IDLE;
			st_d <= IDLE;
			st_idle_ql <= {(4*NQ){1'b1}};
			st_dref_ql <= {(4*NQ){1'b0}};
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
			oob_r <= 2'd0;
			oob_pend <= 1'b0;
			tx_off <= 12'd0;
			nu_mode <= 1'b0;
			nu_nosamp <= 1'b0;
			nu_done <= 4'd0;
			nu_slot_r <= {(NPHYS*16){1'b0}};
			nu_samp_r <= {(NPHYS*16){1'b0}};
		end else if (sess_abort) begin
			for (kqr = 0; kqr < 8; kqr = kqr + 1)
				q_rep_grp[kqr] <= {QW{1'b0}};
			st <= IDLE;
			st_b <= IDLE;
			st_c <= IDLE;
			st_d <= IDLE;
			st_idle_ql <= {(4*NQ){1'b1}};
			st_dref_ql <= {(4*NQ){1'b0}};
			lanes <= {NPHYS{1'b0}};
			last <= 1'b0;
			q <= {QW{1'b0}};
			q_ctrl <= {QW{1'b0}};
			lastq <= {QW{1'b0}};
			nu_mode <= 1'b0;
			nu_nosamp <= 1'b0;
			nu_done <= 4'd0;
			oob_pend <= 1'b0;
		end else begin
			/* Before the state machine: a load below sets oob_pend again. */
			if (oob_pend) begin
				oob_r <= {|tx_samp_slot_r[15:4], |tx_slot_r[15:4]};
				oob_pend <= 1'b0;
			end
			if (take_idle_a) begin
				warp <= x_warp;
				grp <= x_grp;
				rd <= x_uop[ATG_UOP_RD +: 7];
				tx_vs <= x_info[17:16] == 2'd0;
				tx_cs <= x_info[17:16] == 2'd2;
			end
			if (take_idle_b) begin
				tx_op <= {1'b0, x_uop[ATG_UOP_OP +: 7]};
				nu_mode <= (ENABLE_NON_UNIFORM_TEX_IDX != 0) && rmode;
				nu_nosamp <= is_texf || is_texsz;
				nu_done <= 4'd0;
				if (!rmode) begin
					tx_slot_r <= {10'd0, x_uop[ATG_UOP_TEX_HI +: 2], x_uop[ATG_UOP_SUB +: 4]};
					tx_samp_slot_r <= {10'd0, x_uop[ATG_UOP_SAMP_SLOT +: 6]};
					oob_r <= {|x_uop[ATG_UOP_SAMP_SLOT + 4 +: 2], |x_uop[ATG_UOP_TEX_HI +: 2]};
					oob_pend <= 1'b0;
				end else if (is_texsz) begin
					tx_slot_r <= rm_xb;
					tx_samp_slot_r <= 16'd0;
					oob_pend <= 1'b1;
				end
			end
			if ((st == IDLE) && rmode && is_texsz && (ENABLE_NON_UNIFORM_TEX_IDX != 0)) begin
				for (knu = 0; knu < NPHYS; knu = knu + 1) begin
					nu_slot_r[knu*16 +: 16] <= x_b[knu*32 +: 16];
					nu_samp_r[knu*16 +: 16] <= 16'd0;
				end
			end
			if (take_idle_c) begin
				tx_off <= x_uop[ATG_UOP_IMM +: 12];
			end
			if (take_idle_b0) begin
				last <= x_last;
				q <= {QW{1'b0}};
				q_ctrl <= {QW{1'b0}};
				for (kqr = 0; kqr < 4; kqr = kqr + 1)
					q_rep_grp[kqr] <= {QW{1'b0}};
			end
			if (take_idle_b1) begin
				for (kqr = 4; kqr < 8; kqr = kqr + 1)
					q_rep_grp[kqr] <= {QW{1'b0}};
				lastq <= ql;
			end
			if (send_adv_0) begin
				q <= q_next;
				q_ctrl <= q_next;
				nu_done <= 4'd0;
				for (kqr = 0; kqr < 4; kqr = kqr + 1)
					q_rep_grp[kqr] <= q_next;
			end else if ((st_b == SEND) && tx_valid && tx_ready && nu_active) begin
				nu_done <= nu_done | nu_sub_mask;
			end
			if (send_adv_1) begin
				for (kqr = 4; kqr < 8; kqr = kqr + 1)
					q_rep_grp[kqr] <= q_next;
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
				end else begin
					st <= IDLE;
					st_b <= IDLE;
					st_c <= IDLE;
					st_d <= IDLE;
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
				oob_pend <= 1'b1;
				if (ENABLE_NON_UNIFORM_TEX_IDX != 0) begin
					for (knu = 0; knu < NPHYS; knu = knu + 1) begin
						nu_slot_r[knu*16 +: 16] <= x_a[knu*32 +: 16];
						nu_samp_r[knu*16 +: 16] <= x_b[knu*32 +: 16];
					end
				end
				nu_done <= 4'd0;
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
			SEND: if (q_empty || (tx_valid && tx_ready && eff_sub_last)) begin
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
			if (take_idle_c1a) begin
				if (wide) begin
					st_idle_ql[2*NQ-1:0] <= {(2*NQ){1'b0}};
					st_dref_ql[2*NQ-1:0] <= {(2*NQ){1'b1}};
				end else if (rmode_pass || qm != {NQ{1'b0}}) begin
					st_idle_ql[2*NQ-1:0] <= {(2*NQ){1'b0}};
				end
			end
			if (take_idle_c1b) begin
				if (wide) begin
					st_idle_ql[4*NQ-1:2*NQ] <= {(2*NQ){1'b0}};
					st_dref_ql[4*NQ-1:2*NQ] <= {(2*NQ){1'b1}};
				end else if (rmode_pass || qm != {NQ{1'b0}}) begin
					st_idle_ql[4*NQ-1:2*NQ] <= {(2*NQ){1'b0}};
				end
			end
			if (take_dref_c0)
				lanes <= send_lanes;
			if (take_dref_c1a) begin
				st_dref_ql[2*NQ-1:0] <= {(2*NQ){1'b0}};
				if (!rmode_pass && qm == {NQ{1'b0}})
					st_idle_ql[2*NQ-1:0] <= {(2*NQ){1'b1}};
			end
			if (take_dref_c1b) begin
				st_dref_ql[4*NQ-1:2*NQ] <= {(2*NQ){1'b0}};
				if (!rmode_pass && qm == {NQ{1'b0}})
					st_idle_ql[4*NQ-1:2*NQ] <= {(2*NQ){1'b1}};
			end
			if (take_rmode) begin
				lanes <= send_lanes;
				if (qm == {NQ{1'b0}})
					st_idle_ql <= {(4*NQ){1'b1}};
			end
			if (send_last_clr_a)
				st_idle_ql[2*NQ-1:0] <= {(2*NQ){1'b1}};
			if (send_last_clr_b)
				st_idle_ql[4*NQ-1:2*NQ] <= {(2*NQ){1'b1}};
		end
	end

	atg_su_tex_ret #(
		.NPHYS(NPHYS), .WARP_W(WARP_W), .GRP_W(GRP_W), .SBE_W(SBE_W),
		.ENABLE_NON_UNIFORM_TEX_IDX(ENABLE_NON_UNIFORM_TEX_IDX)
	) ret (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort), .ret_busy(ret_busy),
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
		(NWARPS != 0), nu_cur_slot, nu_cur_samp, nu_sub_mask, nu_done};
endmodule

`default_nettype wire
