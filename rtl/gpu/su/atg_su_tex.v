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
 * EXEC lane skipped.  A quad's coordinates are lane by lane {third, Dref,
 * rs2, rs1+1, rs1} (u, v, lod/bias/level, the reference of a .c form, the
 * third coordinate of a .3 form (rs1+2), else 0; texsz: rs1 = the level in
 * word 0), its tx_op the uop's TEX op bits 6:0 (the operation and its
 * modifiers), tx_off the uop's imm[11:0] (the texel offsets), its mask the
 * EXEC lanes (helper lanes included), its tag {0, warp, quad number in the
 * warp, rd}, tx_last on the last sent quad of the instruction's last
 * group.  A .c or .3 form's group comes twice (atg_su_opd): the first pass
 * is kept and the second (TEX op bit 7) brings rs1+2 on x_a and rs1+3 on
 * x_c: .3 the third coordinate and Dref (.3.c), .c alone Dref (x_a); the
 * record is pushed then.  The return half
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
	parameter UOP_W = 113	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
) (
	input wire clk,
	input wire rst_n,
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
	output reg [15:0] tx_slot,
	output reg [15:0] tx_samp_slot,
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
	(* dont_touch = "true" *) reg [1:0] st_b;
	(* dont_touch = "true" *) reg [1:0] st_c;
	(* dont_touch = "true" *) reg [1:0] st_d;
	(* keep = "true", dont_touch = "true" *) reg [4*NQ-1:0] st_idle_ql;
	(* keep = "true", dont_touch = "true" *) reg [4*NQ-1:0] st_dref_ql;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_tex0, en_post_tex1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [39:0] en_post_tex_lo, en_post_tex_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [QW-1:0] q_rep_grp [0:7];
	reg [QW-1:0] q, lastq;
	(* keep = "true", equivalent_register_removal = "no" *) reg [QW-1:0] q_ctrl;
	reg [NPHYS-1:0] lanes;
	reg [WARP_W-1:0] warp;
	reg [GRP_W-1:0] grp;
	reg [6:0] rd;
	reg last;

	wire mine = x_valid && x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_TEX;
	wire cform = x_uop[ATG_UOP_OP + ATG_TEX_CFORM];
	wire three = x_uop[ATG_UOP_THREE];	/* a .3 form (atg_su_dec) */
	wire wide = cform || three;	/* two operand passes */
	wire is_texsz = x_uop[ATG_UOP_OP +: 2] == 2'd3;
	wire rmode_a, rmode_b, rmode_c;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rmda (.I0(x_uop[ATG_UOP_SUB + 4]), .O(rmode_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rmdb (.I0(x_uop[ATG_UOP_SUB + 4]), .O(rmode_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rmdc (.I0(x_uop[ATG_UOP_SUB + 4]), .O(rmode_c));
`else
	assign rmode_a = x_uop[ATG_UOP_SUB + 4];
	assign rmode_b = x_uop[ATG_UOP_SUB + 4];
	assign rmode_c = x_uop[ATG_UOP_SUB + 4];
`endif
	wire rmode = rmode_a;	/* w1[21] Register mode (.idx) */
	wire rmode_pass = rmode && !is_texsz;
	wire [NPHYS-1:0] exec, exec_hi, exec_rm, exec_rm_hi, exec_qm, exec_ln, exec_rq;
`ifdef SYNTH_KINTEX7
	genvar gexb;
	generate
		for (gexb = 0; gexb < NPHYS; gexb = gexb + 1) begin : g_ex_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_exa   (.I0(x_mask[gexb]), .O(exec[gexb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_exh   (.I0(x_mask[gexb]), .O(exec_hi[gexb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_exrm  (.I0(x_mask[gexb]), .O(exec_rm[gexb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_exrmh (.I0(x_mask[gexb]), .O(exec_rm_hi[gexb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_exqm  (.I0(x_mask[gexb]), .O(exec_qm[gexb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_exln  (.I0(x_mask[gexb]), .O(exec_ln[gexb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_exb   (.I0(x_mask[gexb]), .O(exec_rq[gexb]));
		end
	endgenerate
`else
	assign exec = x_mask[NPHYS-1:0];
	assign exec_hi = x_mask[NPHYS-1:0];
	assign exec_rm = x_mask[NPHYS-1:0];
	assign exec_rm_hi = x_mask[NPHYS-1:0];
	assign exec_qm = x_mask[NPHYS-1:0];
	assign exec_ln = x_mask[NPHYS-1:0];
	assign exec_rq = x_mask[NPHYS-1:0];
`endif
	wire rq_ready;

	/* First active EXEC lane's low 16 bits for uniform Register-mode .idx */
	reg [15:0] rm_xa, rm_xb;
	integer rli;
	always @(*) begin
		rm_xa[7:0] = x_a[7:0];
		for (rli = NPHYS - 1; rli >= 0; rli = rli - 1) begin
			if (exec[rli])
				rm_xa[7:0] = x_a[rli*32 +: 8];
		end
	end
	integer rlih;
	always @(*) begin
		rm_xa[15:8] = x_a[15:8];
		for (rlih = NPHYS - 1; rlih >= 0; rlih = rlih - 1) begin
			if (exec_hi[rlih])
				rm_xa[15:8] = x_a[rlih*32 + 8 +: 8];
		end
	end
	integer rlib;
	always @(*) begin
		rm_xb[7:0] = x_b[7:0];
		for (rlib = NPHYS - 1; rlib >= 0; rlib = rlib - 1) begin
			if (exec_rm[rlib])
				rm_xb[7:0] = x_b[rlib*32 +: 8];
		end
	end
	integer rlibh;
	always @(*) begin
		rm_xb[15:8] = x_b[15:8];
		for (rlibh = NPHYS - 1; rlibh >= 0; rlibh = rlibh - 1) begin
			if (exec_rm_hi[rlibh])
				rm_xb[15:8] = x_b[rlibh*32 + 8 +: 8];
		end
	end

	/* Which quads of the group have EXEC lanes, and the last of them. */
	reg [NQ-1:0] qm;
	reg [QW-1:0] ql;
	integer i;
	always @(*) begin
		ql = {QW{1'b0}};
		for (i = 0; i < NQ; i = i + 1) begin
			qm[i] = exec_qm[4*i +: 4] != 4'd0;
			if (qm[i])
				ql = i[QW-1:0];
		end
	end
	wire rq_rdy_idle, rq_rdy_dref, rq_rdy_rmode, rq_rdy_x;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rqri (.I0(rq_ready), .O(rq_rdy_idle));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rqrd (.I0(rq_ready), .O(rq_rdy_dref));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rqrm (.I0(rq_ready), .O(rq_rdy_rmode));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rqrx (.I0(rq_ready), .O(rq_rdy_x));
`else
	assign rq_rdy_idle  = rq_ready;
	assign rq_rdy_dref  = rq_ready;
	assign rq_rdy_rmode = rq_ready;
	assign rq_rdy_x     = rq_ready;
`endif
	wire take = mine && x_ready;
	wire take_idle = (st == IDLE) && rq_rdy_idle && mine;
	wire take_dref = (st_c == DREF) && rq_rdy_dref && mine;
	wire take_rmode = (st_c == RMODE) && rq_rdy_rmode && mine;
	wire [19:0] rq_rdy_mine_g;
	wire [3:0]  rq_rdy_mine_p = {4{rq_rdy_x && mine}} & en_post_tex1[3:0];
	genvar grm;
	generate
		for (grm = 0; grm < 20; grm = grm + 1) begin : g_rq_rdy_mine
			assign rq_rdy_mine_g[grm] = rq_rdy_mine_p[grm / 5] && en_post_tex_lo[(grm * 2) % 40];
		end
	endgenerate
	wire take_dref_b, take_dref_c;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_tdrb (.I0(take_dref), .O(take_dref_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_tdrc (.I0(take_dref), .O(take_dref_c));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign take_dref_b = take_dref;
	assign take_dref_c = take_dref;
`else
	assign take_dref_b = take_dref;
	assign take_dref_c = take_dref;
`endif
	/* The record goes to the return half with the group's last pass. */
	wire push = take && (rmode_pass ? (st_c == RMODE) : (st_c == DREF || !wide));

	assign x_ready = (st_c == IDLE || st_c == DREF || st_c == RMODE) && rq_rdy_x;
	wire [3:0] qmask = lanes[q*4 +: 4];
	assign tx_valid = st_d == SEND && qmask != 4'd0;
	assign tx_mask = qmask;

	/* Quad q's coordinates (640 bits = 4 lanes in quad × 10 16-bit half-words per lane),
	 * stored in per-slice registers so each CE/mux net drives at most 16 bits. */
	wire [639:0] q_crd;
	genvar gq_l, ghw, gqi;
	generate
	for (gq_l = 0; gq_l < 4; gq_l = gq_l + 1) begin : g_qlane
		wire [QW-1:0] q_lane_0, q_lane_1;
		wire ti_l, td_l, th_l, cf_l;
`ifdef SYNTH_KINTEX7
		genvar gqw_l;
		for (gqw_l = 0; gqw_l < QW; gqw_l = gqw_l + 1) begin : g_q_l_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ql0 (.I0(q[gqw_l]), .O(q_lane_0[gqw_l]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ql1 (.I0(q[gqw_l]), .O(q_lane_1[gqw_l]));
		end
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_til (.I0(take_idle), .O(ti_l));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_tdl (.I0(take_dref), .O(td_l));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_thl (.I0(three), .O(th_l));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_cfl (.I0(cform), .O(cf_l));
`elsif SYNTH_KINTEX_ULTRASCALE
		genvar gqw_l;
		for (gqw_l = 0; gqw_l < QW; gqw_l = gqw_l + 1) begin : g_q_l_buf
			assign q_lane_0[gqw_l] = q[gqw_l];
			assign q_lane_1[gqw_l] = q[gqw_l];
		end
		assign ti_l = take_idle;
		assign td_l = take_dref;
		assign th_l = three;
		assign cf_l = cform;
`else
		assign q_lane_0 = {QW{1'b0}};
		assign q_lane_1 = {QW{1'b0}};
		assign ti_l = take_idle;
		assign td_l = take_dref;
		assign th_l = three && en_post_tex0[12 + gq_l];
		assign cf_l = cform && en_post_tex0[8 + gq_l];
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
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_qlo (.I0(q_in), .O(q_sl_lo[gqw_s]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_qhi (.I0(q_in), .O(q_sl_hi[gqw_s]));
			end
			genvar gq_b;
			for (gq_b = 0; gq_b < NQ; gq_b = gq_b + 1) begin : g_q_ctl_buf
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_tis (.I0(ti_l), .O(ti_s[gq_b]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_tds (.I0(td_l), .O(td_s[gq_b]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ths (.I0(th_l), .O(th_s[gq_b]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_cfs (.I0(cf_l), .O(cf_s[gq_b]));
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
			assign q_sl_lo = q_rep_grp[SL_IDX / 5] & {QW{en_post_tex_lo[SL_IDX]}};
			assign q_sl_hi = q_rep_grp[SL_IDX / 5] & {QW{en_post_tex_hi[SL_IDX]}};
			genvar gq_a;
			for (gq_a = 0; gq_a < NQ; gq_a = gq_a + 1) begin : g_q_asic_buf
				assign ti_s[gq_a] = st_idle_ql[gq_a * 4 + gq_l] && rq_rdy_mine_g[SL_IDX / 2] && en_post_tex_lo[SL_IDX];
				assign td_s[gq_a] = st_dref_ql[gq_a * 4 + gq_l] && rq_rdy_mine_g[SL_IDX / 2] && en_post_tex_hi[SL_IDX];
				assign th_s[gq_a] = th_l && en_post_tex_lo[(ghw * 4 + gq_a) % 40];
				assign cf_s[gq_a] = cf_l && en_post_tex_hi[(ghw * 4 + gq_a) % 40];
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
	assign tx_last = last && q == lastq;

	wire take_idle_a;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_tia (.I0(take_idle), .O(take_idle_a));
`else
	assign take_idle_a = !rst_p && take_idle;
`endif
	(* dont_touch = "true" *) wire take_idle_c = !rst_p && take_idle;

	wire take_idle_b_op, take_idle_b_sl_lo, take_idle_b_sl_hi, take_idle_b_sm;
	wire take_rmode_sl_lo, take_rmode_sl_hi, take_rmode_sm, take_rmode_ctl;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_tib_op   (.I0(take_idle),  .O(take_idle_b_op));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_tib_sllo (.I0(take_idle),  .O(take_idle_b_sl_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_tib_slhi (.I0(take_idle),  .O(take_idle_b_sl_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_tib_sm   (.I0(take_idle),  .O(take_idle_b_sm));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_trm_sllo (.I0(take_rmode), .O(take_rmode_sl_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_trm_slhi (.I0(take_rmode), .O(take_rmode_sl_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_trm_sm   (.I0(take_rmode), .O(take_rmode_sm));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_trm_ctl  (.I0(take_rmode), .O(take_rmode_ctl));
	wire take_idle_b0, take_idle_b1, take_idle_c0, take_idle_c1a, take_idle_c1b;
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_tib0  (.I0(take_idle), .O(take_idle_b0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_tib1  (.I0(take_idle), .O(take_idle_b1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_tic0  (.I0(take_idle), .O(take_idle_c0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_tic1a (.I0(take_idle), .O(take_idle_c1a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_tic1b (.I0(take_idle), .O(take_idle_c1b));
	wire take_dref_c0 = take_dref_c;
	wire take_dref_c1a = take_dref_c;
	wire take_dref_c1b = take_dref_c;
	wire send_last_clr_a = (st_c == SEND) && (!tx_valid || tx_ready) && (q == lastq);
	wire send_last_clr_b = (st_c == SEND) && (!tx_valid || tx_ready) && (q == lastq);
	wire send_adv_0 = (st_d == SEND) && (!tx_valid || tx_ready);
	wire send_adv_1 = (st_d == SEND) && (!tx_valid || tx_ready);
`elsif SYNTH_KINTEX_ULTRASCALE
	assign take_idle_b_op    = take_idle;
	assign take_idle_b_sl_lo = take_idle;
	assign take_idle_b_sl_hi = take_idle;
	assign take_idle_b_sm    = take_idle;
	assign take_rmode_sl_lo  = take_rmode;
	assign take_rmode_sl_hi  = take_rmode;
	assign take_rmode_sm     = take_rmode;
	assign take_rmode_ctl    = take_rmode;
	wire take_idle_b0 = take_idle;
	wire take_idle_b1 = take_idle;
	wire take_idle_c0 = take_idle;
	wire take_idle_c1a = take_idle;
	wire take_idle_c1b = take_idle;
	wire take_dref_c0 = take_dref_c;
	wire take_dref_c1a = take_dref_c;
	wire take_dref_c1b = take_dref_c;
	wire send_last_clr_a = (st_c == SEND) && (!tx_valid || tx_ready) && (q == lastq);
	wire send_last_clr_b = (st_c == SEND) && (!tx_valid || tx_ready) && (q == lastq);
	wire send_adv_0 = (st_d == SEND) && (!tx_valid || tx_ready);
	wire send_adv_1 = (st_d == SEND) && (!tx_valid || tx_ready);
`else
	assign take_idle_b_op    = (st_b == IDLE) && take_idle && en_post_tex1[4];
	assign take_idle_b_sl_lo = (st_b == IDLE) && take_idle && en_post_tex1[4];
	assign take_idle_b_sl_hi = (st_b == IDLE) && take_idle && en_post_tex1[4];
	assign take_idle_b_sm    = (st_b == IDLE) && take_idle && en_post_tex1[4];
	assign take_rmode_sl_lo  = take_rmode;
	assign take_rmode_sl_hi  = take_rmode;
	assign take_rmode_sm     = take_rmode;
	assign take_rmode_ctl    = take_rmode;
	wire take_idle_b0 = (st_b == IDLE) && take_idle && en_post_tex1[4];
	wire take_idle_b1 = (st_b == IDLE) && take_idle && en_post_tex1[5];
	wire take_idle_c0 = (st_c == IDLE) && take_idle && en_post_tex1[6];
	wire take_idle_c1a = (st_c == IDLE) && take_idle && en_post_tex1[7];
	wire take_idle_c1b = (st_c == IDLE) && take_idle && en_post_tex1[13];
	wire take_dref_c0 = (st_c == DREF) && take_dref_c && en_post_tex1[8];
	wire take_dref_c1a = (st_c == DREF) && take_dref_c && en_post_tex1[9];
	wire take_dref_c1b = (st_c == DREF) && take_dref_c && en_post_tex1[12];
	wire send_last_clr_a = (st_c == SEND) && (!tx_valid || tx_ready) && (q == lastq) && en_post_tex1[14];
	wire send_last_clr_b = (st_c == SEND) && (!tx_valid || tx_ready) && (q == lastq) && en_post_tex1[15];
	wire send_adv_0   = (st_d == SEND) && (!tx_valid || tx_ready) && en_post_tex1[10];
	wire send_adv_1   = (st_d == SEND) && (!tx_valid || tx_ready) && en_post_tex1[11];
`endif

	integer kqr;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			en_post_tex0 <= 16'd0;
			en_post_tex1 <= 16'd0;
			en_post_tex_lo <= 40'd0;
			en_post_tex_hi <= 40'd0;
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
			tx_slot <= 16'd0;
			tx_samp_slot <= 16'd0;
			tx_off <= 12'd0;
		end else begin
			en_post_tex0 <= 16'hFFFF;
			en_post_tex1 <= 16'hFFFF;
			en_post_tex_lo <= 40'hFFFFFFFFFF;
			en_post_tex_hi <= 40'hFFFFFFFFFF;
			if (take_idle_a) begin
				warp <= x_warp;
				grp <= x_grp;
				rd <= x_uop[ATG_UOP_RD +: 7];
				tx_vs <= x_info[17:16] == 2'd0;
				tx_cs <= x_info[17:16] == 2'd2;
			end
			if (take_idle_b_op)
				tx_op <= {1'b0, x_uop[ATG_UOP_OP +: 7]};
			if (take_idle_b_sl_lo) begin
				if (!rmode_b)
					tx_slot[7:0] <= {2'd0, x_uop[ATG_UOP_TEX_HI +: 2], x_uop[ATG_UOP_SUB +: 4]};
				else if (is_texsz)
					tx_slot[7:0] <= rm_xb[7:0];
			end
			if (take_idle_b_sl_hi) begin
				if (!rmode_b)
					tx_slot[15:8] <= 8'd0;
				else if (is_texsz)
					tx_slot[15:8] <= rm_xb[15:8];
			end
			if (take_idle_b_sm) begin
				if (!rmode_c)
					tx_samp_slot <= {10'd0, x_uop[ATG_UOP_SAMP_SLOT +: 6]};
				else if (is_texsz)
					tx_samp_slot <= 16'd0;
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
				for (kqr = 0; kqr < 4; kqr = kqr + 1)
					q_rep_grp[kqr] <= q_next;
			end
			if (send_adv_1) begin
				for (kqr = 4; kqr < 8; kqr = kqr + 1)
					q_rep_grp[kqr] <= q_next;
			end
			if (take_rmode_sl_lo)
				tx_slot[7:0] <= rm_xa[7:0];
			if (take_rmode_sl_hi)
				tx_slot[15:8] <= rm_xa[15:8];
			if (take_rmode_sm)
				tx_samp_slot <= rm_xb;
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
			RMODE: if (take_rmode_ctl) begin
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
			SEND: if (!tx_valid || tx_ready) begin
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
				lanes <= exec_ln;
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
				lanes <= exec_ln;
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
				lanes <= exec_ln;
				if (qm == {NQ{1'b0}})
					st_idle_ql <= {(4*NQ){1'b1}};
			end
			if (send_last_clr_a)
				st_idle_ql[2*NQ-1:0] <= {(2*NQ){1'b1}};
			if (send_last_clr_b)
				st_idle_ql[4*NQ-1:2*NQ] <= {(2*NQ){1'b1}};
		end
	end

	atg_su_tex_ret #(.NPHYS(NPHYS), .WARP_W(WARP_W), .GRP_W(GRP_W), .SBE_W(SBE_W)) ret (
		.clk(clk), .rst_n(rst_n),
		.rq_valid(push), .rq_ready(rq_ready), .rq_warp(x_warp), .rq_grp(x_grp),
		.rq_rd(x_uop[ATG_UOP_RD +: 7]), .rq_sbe(x_sbe), .rq_last(x_last),
		.rq_sz(x_uop[ATG_UOP_OP +: 2] == 2'd3), .rq_qmask(qm), .rq_lanes(exec_rq),
		.tr_valid(tr_valid), .tr_ready(tr_ready), .tr_data(tr_data),
		.l_valid(l_valid), .l_ready(l_ready), .l_warp(l_warp), .l_grp(l_grp), .l_rd(l_rd),
		.l_data(l_data), .l_lanes(l_lanes), .l_wr(l_wr), .l_last(l_last), .l_sbe(l_sbe),
		.l_cls(l_cls)
	);

	wire unused_ok = &{1'b0, x_pc, x_mask[2*NPHYS-1:NPHYS], x_info[31:18], x_info[15:0], x_uop, tr_tag, tr_last, wpad[5:3], qn[31:3],
		(NWARPS != 0)};
endmodule

`default_nettype wire
