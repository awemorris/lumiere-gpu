/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_lds: Shared memory (LDS): lds/sts/atom (the shared form, atom sub[4])
 * per lane, LDS_BYTES of block RAM per SU (4 KiB by default, 16 KiB KC705),
 * word addressed; returns as long beats.
 *
 * One lane group at a time (x_ready is 1 only in IDLE).  The word
 * address of lane l is ((rs1 + imm) >> 2) mod LDS_BYTES/4 (atom: rs1, no
 * immediate).  The lanes go through the RAM's one port one per cycle
 * (lane 0 first; for sts a later lane wins on the same word): lds reads
 * the EXEC lanes (the read data is registered, one more cycle at the
 * end), sts writes the side-effect lanes; atom takes two cycles per
 * side-effect lane, the read and then the write of the new value
 * (docs/ghci.md section 12.5: sub[3:0] the operation, rs2 the operand, rs3
 * cmpxchg's compare value), so each lane's read-modify-write is whole
 * before the next lane's read: lanes on the same word act in lane order,
 * and as the unit takes one group at a time, every atom is indivisible
 * with respect to every other LDS access.  Then one beat: lds l_wr 1 with
 * the EXEC lanes, atom l_wr = the uop's WRD with the side-effect lanes
 * (the old values), sts l_wr 0; l_last = x_last, class m.  A group without
 * lanes returns at once.
 *
 * States: IDLE →(group)→ ACCESS (NPHYS cycles, atom 2 NPHYS) → DRAIN →
 * BEAT →(l_ready)→ IDLE.  scrub (session protection, the unit idle) writes
 * 0 to every word through the RAM's write port, one per cycle, while
 * scrub_busy.
*/

`timescale 1ns / 1ps
`default_nettype none

module atg_su_lds #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
	parameter LDS_BYTES = 4096,	/* Size in bytes */
	parameter ENABLE_STORAGE_8BIT = 0,	/* 1: ldsb/ldsbu/stsb byte accesses */
	parameter ENABLE_STORAGE_16BIT = 0,	/* 1: ldsh/ldshu/stsh halfword accesses */
	parameter ENABLE_INT64_ATOMIC = 0	/* 1: 64-bit shared atomics (atoms64) */
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	output wire lds_busy,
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
	/* Session protection: clear the contents */
	input wire scrub,
	output wire scrub_busy,
	/* Port B: Mesh Read Port */
	input wire mesh_rd_en,
	input wire [$clog2(LDS_BYTES/4)-1:0] mesh_rd_addr,
	output wire [31:0] mesh_rd_data
);
`include "atg_su_uop.vh"

	localparam DW = NPHYS * 32;
	localparam NW = LDS_BYTES / 4;
	localparam AW = $clog2(NW);
	localparam LW = NPHYS > 1 ? $clog2(NPHYS) : 1;
	localparam [2:0] IDLE = 3'd0, ACCESS = 3'd1, DRAIN1 = 3'd2, DRAIN2 = 3'd3,
		DRAIN3 = 3'd4, BEAT = 3'd5, BEAT2 = 3'd6;
	localparam [7:0] ATG_LDS_ATOMD64 = 8'd3;

	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] rst_s0_n;
	(* keep = "true", equivalent_register_removal = "no" *) reg [63:0] rst_s1_p;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_lds_sa0, en_post_lds_sa1;
	(* keep = "true", equivalent_register_removal = "no" *) reg sess_abort_l_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rst_s0_n        <= 8'd0;
			en_post_lds_sa0 <= 16'd0;
			en_post_lds_sa1 <= 16'd0;
			sess_abort_l_r  <= 1'b0;
		end else begin
			rst_s0_n        <= 8'hFF;
			en_post_lds_sa0 <= 16'hFFFF;
			en_post_lds_sa1 <= 16'hFFFF;
			sess_abort_l_r  <= sess_abort;
		end
	end
	wire [3:0] sa_lds_l1 = {4{sess_abort}} & en_post_lds_sa0[3:0];
	wire sa_lds_ctl = sa_lds_l1[0] && en_post_lds_sa0[4];
	wire sa_lds_ia  = sa_lds_l1[0] && en_post_lds_sa0[5];
	wire sa_lds_stm = sa_lds_l1[0] && en_post_lds_sa0[6];
	wire sa_lds_we  = sa_lds_l1[0] && en_post_lds_sa0[7];
	wire sa_lds_ln  = sa_lds_l1[1] && en_post_lds_sa0[8];
	wire sa_lds_st  = sa_lds_l1[1] && en_post_lds_sa0[9];
	wire sa_lds_pv  = sa_lds_l1[1] && en_post_lds_sa0[10];
	wire [3:0] sa_lds_id = {4{sa_lds_l1[2]}} & en_post_lds_sa1[3:0];
	wire [3:0] sa_lds_ic = {4{sa_lds_l1[2]}} & en_post_lds_sa1[7:4];
	wire [3:0] sa_lds_ir = {4{sa_lds_l1[3]}} & en_post_lds_sa1[11:8];
	genvar gr_l0, gr_l1;
	generate
		for (gr_l0 = 0; gr_l0 < 8; gr_l0 = gr_l0 + 1) begin : g_rst_s1
			for (gr_l1 = 0; gr_l1 < 8; gr_l1 = gr_l1 + 1) begin : g_rst_b
				always @(posedge clk or negedge rst_s0_n[gr_l0]) begin
					if (!rst_s0_n[gr_l0]) rst_s1_p[gr_l0*8 + gr_l1] <= 1'b1;
					else                  rst_s1_p[gr_l0*8 + gr_l1] <= 1'b0;
				end
			end
		end
	endgenerate
	wire scrub_sc, scrub_we, scrub_ctl;
	assign scrub_sc  = scrub;
	assign scrub_we  = scrub && en_post_lds6[12];
	assign scrub_ctl = scrub && en_post_lds6[13];
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_lds0, en_post_lds1, en_post_lds2, en_post_lds3, en_post_lds4, en_post_lds5, en_post_lds6;
	wire scrub_li = scrub && en_post_lds6[14];
	wire scrub_wd = scrub && en_post_lds6[15];
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_lds7, en_post_lds8, en_post_lds9;
	always @(posedge clk or posedge rst_s1_p[7]) begin if (rst_s1_p[7]) en_post_lds7 <= 16'd0; else en_post_lds7 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[8]) begin if (rst_s1_p[8]) en_post_lds8 <= 16'd0; else en_post_lds8 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[9]) begin if (rst_s1_p[9]) en_post_lds9 <= 16'd0; else en_post_lds9 <= 16'hFFFF; end
	(* max_fanout = 12 *) reg [2:0] st;
	(* max_fanout = 12 *) reg ram_we_r;
	(* max_fanout = 12 *) wire mine;
	wire sc_on, sc_on2, sc_on3;
	wire lds_take_raw = !scrub_ctl && !sc_on && (st == IDLE) && mine && !ram_we_r;
	wire lds_take_g0  = !scrub_ctl && !sc_on && (st == IDLE) && mine && !ram_we_r && en_post_lds0[10];
	wire lds_take_g1  = !scrub_ctl && !sc_on && (st == IDLE) && mine && !ram_we_r && en_post_lds0[11];
	wire lds_take_li0 = !scrub_ctl && !sc_on && (st == IDLE) && mine && !ram_we_r && en_post_lds8[0];
	wire lds_take_li1 = !scrub_ctl && !sc_on && (st == IDLE) && mine && !ram_we_r && en_post_lds8[1];
	wire lds_idle_chk_0 = (st == IDLE) && mine && !ram_we_r && en_post_lds0[12];
	wire lds_idle_chk_1 = (st == IDLE) && mine && !ram_we_r && en_post_lds0[13];
	wire lds_idle_chk_2 = (st == IDLE) && mine && !ram_we_r && en_post_lds0[14];
	wire lds_idle_chk_3 = (st == IDLE) && mine && !ram_we_r && en_post_lds0[15];
	(* keep = "true", equivalent_register_removal = "no" *) reg [NPHYS-1:0] st_idle_m, st_beat_m, ram_we_m;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NPHYS-1:0] lds_idle_a;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NPHYS*4-1:0] lds_idle_d, lds_idle_c, lds_idle_r;
	always @(posedge clk or posedge rst_s1_p[0]) begin if (rst_s1_p[0]) en_post_lds0 <= 16'd0; else en_post_lds0 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[1]) begin if (rst_s1_p[1]) en_post_lds1 <= 16'd0; else en_post_lds1 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[2]) begin if (rst_s1_p[2]) en_post_lds2 <= 16'd0; else en_post_lds2 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[3]) begin if (rst_s1_p[3]) en_post_lds3 <= 16'd0; else en_post_lds3 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[4]) begin if (rst_s1_p[4]) en_post_lds4 <= 16'd0; else en_post_lds4 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[5]) begin if (rst_s1_p[5]) en_post_lds5 <= 16'd0; else en_post_lds5 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[6]) begin if (rst_s1_p[6]) en_post_lds6 <= 16'd0; else en_post_lds6 <= 16'hFFFF; end
	wire [NPHYS*AW-1:0] radr;
	wire [NPHYS*2-1:0] rbo;
	wire [DW-1:0] rdat, rcmp, res;
	(* max_fanout = 12 *) reg [NPHYS-1:0] lanes;
	(* shreg_extract = "no" *) reg [15:0] atom_b_lo, atom_b_hi, atom_c_lo, atom_c_hi;
	wire [31:0] atom_b = {atom_b_hi, atom_b_lo};
	wire [31:0] atom_c = {atom_c_hi, atom_c_lo};
	(* max_fanout = 12 *) reg rsts, ratom, rwrd, ratomd64;
	reg r_is_b, r_is_h, r_is_uns;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NPHYS-1:0] r_do_b_lo_r, r_do_b_hi_r, r_do_h_lo_r, r_do_h_hi_r, r_do_uns_lo_r, r_do_uns_hi_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] r_is_b_wd_r, r_is_h_wd_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg ratom_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] ratom_v;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] st_acc_v;
	(* max_fanout = 12 *) reg [2:0] aph;
	(* max_fanout = 12 *) reg [3:0] rsub;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] rsub_w0, rsub_w1, rsub_w2, rsub_w3, rsub_a0, rsub_a1, rsub_a2, rsub_a3, rsub_s0, rsub_s1, rsub_s2, rsub_s3, rsub_s4, rsub_s5, rsub_s6, rsub_s7;
	reg [6:0] rrd;
	reg [WARP_W-1:0] rwarp;
	reg [GRP_W-1:0] rgrp;
	reg rlast;
	reg [SBE_W:0] rsbe;
	(* shreg_extract = "no", max_fanout = 12 *) reg [LW-1:0] li, pli_1, pli_2, pli_3;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [LW-1:0] li_radr, li_lane, li_lane1, li_lane2, li_lane3, li_lane4, li_atom;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [LW-1:0] li_rdat_s0, li_rdat_s1, li_rdat_s2, li_rdat_s3, li_rdat_s4, li_rdat_s5, li_rdat_s6, li_rdat_s7;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [LW-1:0] li_rdat_s8, li_rdat_s9, li_rdat_s10, li_rdat_s11, li_rdat_s12, li_rdat_s13, li_rdat_s14, li_rdat_s15;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [LW-1:0] li_rcmp_s0, li_rcmp_s1, li_rcmp_s2, li_rcmp_s3, li_rcmp_s4, li_rcmp_s5, li_rcmp_s6, li_rcmp_s7;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [LW-1:0] li_rcmp_s8, li_rcmp_s9, li_rcmp_s10, li_rcmp_s11, li_rcmp_s12, li_rcmp_s13, li_rcmp_s14, li_rcmp_s15;
	reg [NPHYS-1:0] li_radr_oh;
	(* dont_touch = "true" *)
	reg [NPHYS-1:0] li_radr_oh_hi;
	reg sc_done_r, sc_done_addr_r;
	reg [31:0] asum_r, w_other_r;
	(* shreg_extract = "no", max_fanout = 12 *) reg pval_1, pval_2, pval_3;
	reg [AW-1:0] ram_addr_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] ram_we_b;
	wire [31:0] ram_wd_r;
	wire [31:0] q;
	(* dont_touch = "true" *)
	reg [31:0] q_pipe;

	assign mine = !sa_lds_ctl && x_valid && x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_LDS;
	(* max_fanout = 12 *) wire is_sts = x_uop[ATG_UOP_OP +: 8] == ATG_LDS_STS;
	wire is_atomd64 = (ENABLE_INT64_ATOMIC != 0) && (x_uop[ATG_UOP_OP +: 8] == ATG_LDS_ATOMD64);
	(* max_fanout = 12 *) wire is_atom = (x_uop[ATG_UOP_OP +: 8] == ATG_LDS_ATOM) || is_atomd64;
	wire [2:0] sub3_in = x_uop[ATG_UOP_SUB +: 3];
	wire is_b_in = (ENABLE_STORAGE_8BIT != 0) && !is_atom &&
		(is_sts ? (sub3_in == 3'd1) : ((sub3_in == 3'd1) || (sub3_in == 3'd2)));
	wire is_h_in = (ENABLE_STORAGE_16BIT != 0) && !is_atom &&
		(is_sts ? (sub3_in == 3'd2) : ((sub3_in == 3'd3) || (sub3_in == 3'd4)));
	wire is_uns_in = !is_sts && ((sub3_in == 3'd2) || (sub3_in == 3'd4));
	wire use_xmask_hi_a = (is_sts || is_atom) && en_post_lds5[8];
	wire [NPHYS-1:0] xl = use_xmask_hi_a ? x_mask[2*NPHYS-1:NPHYS] : x_mask[NPHYS-1:0];
	wire xl_zero = (is_sts || is_atom) ? (x_mask[2*NPHYS-1:NPHYS] == {NPHYS{1'b0}}) : (x_mask[NPHYS-1:0] == {NPHYS{1'b0}});
	(* max_fanout = 12 *) wire [31:0] imm = is_atom ? 32'd0 : x_uop[ATG_UOP_IMM +: 32];
	/* Lane li's word address (parallel 4-lane group tree using pre-decoded 1-hot li_radr_oh). */
	localparam integer NG_ADR = (NPHYS >= 32) ? 8 : (NPHYS >= 16) ? 4 : (NPHYS >= 8) ? 2 : 1;
	wire [NG_ADR*AW-1:0] a_grp;
	genvar gg_a, gl_a;
	generate
		for (gg_a = 0; gg_a < NG_ADR; gg_a = gg_a + 1) begin : g_adr_grp
			wire [3:0] gm;
			for (gl_a = 0; gl_a < 4; gl_a = gl_a + 1) begin : g_adr_ln
				localparam integer LI_A = gg_a * 4 + gl_a;
				assign gm[gl_a] = (LI_A < NPHYS) && ((NG_ADR > 1 && gg_a < (NG_ADR/2)) ? li_radr_oh[LI_A] : li_radr_oh_hi[LI_A]);
			end
			assign a_grp[gg_a*AW +: AW] =
				(gm[0] ? radr[((gg_a*4 + 0) < NPHYS ? (gg_a*4 + 0) : 0)*AW +: AW] : {AW{1'b0}}) |
				(gm[1] ? radr[((gg_a*4 + 1) < NPHYS ? (gg_a*4 + 1) : 0)*AW +: AW] : {AW{1'b0}}) |
				(gm[2] ? radr[((gg_a*4 + 2) < NPHYS ? (gg_a*4 + 2) : 0)*AW +: AW] : {AW{1'b0}}) |
				(gm[3] ? radr[((gg_a*4 + 3) < NPHYS ? (gg_a*4 + 3) : 0)*AW +: AW] : {AW{1'b0}});
		end
	endgenerate
	reg [AW-1:0] a_mux;
	integer ga;
	always @(*) begin
		a_mux = {AW{1'b0}};
		for (ga = 0; ga < NG_ADR; ga = ga + 1)
			a_mux = a_mux | a_grp[ga*AW +: AW];
	end
	(* max_fanout = 12 *) wire [AW-1:0] a = a_mux;
	(* max_fanout = 12 *) wire lane_on   = lanes[li_lane];
	wire lane_on_b = lanes[li_lane1];
	wire lane_on_d = lanes[li_lane2];
	wire lane_on_c = lanes[li_lane3];
	wire lane_on_e = lanes[li_lane4];
	wire [1:0] cur_bo = rbo[li_lane*2 +: 2];
	wire [3:0] cur_bo_oh = (cur_bo == 2'd0) ? 4'b0001 :
	                       (cur_bo == 2'd1) ? 4'b0010 :
	                       (cur_bo == 2'd2) ? 4'b0100 : 4'b1000;
	wire [3:0] sts_be =
		r_is_b ? cur_bo_oh :
		r_is_h ? (cur_bo[1] ? 4'b1100 : 4'b0011) :
		4'hF;
	/* An atom lane's read-modify-write uses q_pipe (dedicated fabric register after BRAM q). */
	wire [31:0] cur_rdat = {
		rdat[{li_rdat_s15, 5'd30} +: 2], rdat[{li_rdat_s14, 5'd28} +: 2],
		rdat[{li_rdat_s13, 5'd26} +: 2], rdat[{li_rdat_s12, 5'd24} +: 2],
		rdat[{li_rdat_s11, 5'd22} +: 2], rdat[{li_rdat_s10, 5'd20} +: 2],
		rdat[{li_rdat_s9,  5'd18} +: 2], rdat[{li_rdat_s8,  5'd16} +: 2],
		rdat[{li_rdat_s7,  5'd14} +: 2], rdat[{li_rdat_s6,  5'd12} +: 2],
		rdat[{li_rdat_s5,  5'd10} +: 2], rdat[{li_rdat_s4,  5'd8}  +: 2],
		rdat[{li_rdat_s3,  5'd6}  +: 2], rdat[{li_rdat_s2,  5'd4}  +: 2],
		rdat[{li_rdat_s1,  5'd2}  +: 2], rdat[{li_rdat_s0,  5'd0}  +: 2]
	};
	wire [31:0] cur_rcmp = {
		rcmp[{li_rcmp_s15, 5'd30} +: 2], rcmp[{li_rcmp_s14, 5'd28} +: 2],
		rcmp[{li_rcmp_s13, 5'd26} +: 2], rcmp[{li_rcmp_s12, 5'd24} +: 2],
		rcmp[{li_rcmp_s11, 5'd22} +: 2], rcmp[{li_rcmp_s10, 5'd20} +: 2],
		rcmp[{li_rcmp_s9,  5'd18} +: 2], rcmp[{li_rcmp_s8,  5'd16} +: 2],
		rcmp[{li_rcmp_s7,  5'd14} +: 2], rcmp[{li_rcmp_s6,  5'd12} +: 2],
		rcmp[{li_rcmp_s5,  5'd10} +: 2], rcmp[{li_rcmp_s4,  5'd8}  +: 2],
		rcmp[{li_rcmp_s3,  5'd6}  +: 2], rcmp[{li_rcmp_s2,  5'd4}  +: 2],
		rcmp[{li_rcmp_s1,  5'd2}  +: 2], rcmp[{li_rcmp_s0,  5'd0}  +: 2]
	};
	wire [15:0] asum_lo_s, asum_hi_s;
	wire        asum_lo_co, asum_hi_co_unused;
	(* dont_touch = "true" *)
	reg  [15:0] asum_lo_r;
	(* dont_touch = "true" *)
	reg         asum_cy_r;
	(* keep = "true", equivalent_register_removal = "no" *)
	reg  [7:0]  atom_is_sub_r;
	wire [31:0] atom_b_as = {
		atom_is_sub_r[7] ? ~atom_b[31:28] : atom_b[31:28],
		atom_is_sub_r[6] ? ~atom_b[27:24] : atom_b[27:24],
		atom_is_sub_r[5] ? ~atom_b[23:20] : atom_b[23:20],
		atom_is_sub_r[4] ? ~atom_b[19:16] : atom_b[19:16],
		atom_is_sub_r[3] ? ~atom_b[15:12] : atom_b[15:12],
		atom_is_sub_r[2] ? ~atom_b[11:8]  : atom_b[11:8],
		atom_is_sub_r[1] ? ~atom_b[7:4]   : atom_b[7:4],
		atom_is_sub_r[0] ? ~atom_b[3:0]   : atom_b[3:0]
	};
	wire asum_hi0_co, ah1_0_co_u, ah1_1_co_u;
	wire [7:0] asum_hi1_0, asum_hi1_1;
	am_add #(.W(16)) u_asum_lo (.a(q_pipe[15:0]),  .b(atom_b_as[15:0]),  .ci(atom_is_sub_r[0]), .s(asum_lo_s), .co(asum_lo_co));
	am_add #(.W(8))  u_asum_hi0   (.a(q_pipe[23:16]), .b(atom_b_as[23:16]), .ci(asum_cy_r), .s(asum_hi_s[7:0]), .co(asum_hi0_co));
	am_add #(.W(8))  u_asum_hi1_0 (.a(q_pipe[31:24]), .b(atom_b_as[31:24]), .ci(1'b0),      .s(asum_hi1_0),     .co(ah1_0_co_u));
	am_add #(.W(8))  u_asum_hi1_1 (.a(q_pipe[31:24]), .b(atom_b_as[31:24]), .ci(1'b1),      .s(asum_hi1_1),     .co(ah1_1_co_u));
	assign asum_hi_s[15:8] = asum_hi0_co ? asum_hi1_1 : asum_hi1_0;
	wire [31:0] asum = {asum_hi_s, asum_lo_r};

	/* Atomic comparisons (fanout = 2 each into the two 16-bit write-data slices). */
`ifdef MUT_LDS_ATOM_NOCMP
	wire [31:0] atom_cmp_rhs = atom_b;
`else
	wire [31:0] atom_cmp_rhs = atom_c;
`endif
	/* Parallel 4-byte unsigned/signed compare registered at aph==3, reduced at aph==4 (<= 9 cmos3). */
	wire [3:0] cmp_eq_b, cmp_lt_b;
	genvar gcb;
	generate
		for (gcb = 0; gcb < 4; gcb = gcb + 1) begin : g_atom_cmp_b
			assign cmp_eq_b[gcb] = (q_pipe[gcb*8 +: 8] == atom_b[gcb*8 +: 8]);
			assign cmp_lt_b[gcb] = (q_pipe[gcb*8 +: 8] <  atom_b[gcb*8 +: 8]);
		end
	endgenerate
	reg [3:0] cmp_eq_b_r, cmp_lt_b_r;
	reg       cmp_eq_r, cmp_sign_xor_r, cmp_old31_r;
	reg       rsub_is_sgt_r, rsub_is_slt_r, rsub_is_ugt_r, rsub_is_ult_r, rsub_is_cas_r, rsub_is_const1_r;
	wire cmp_ab_eq = &cmp_eq_b_r;
	wire cmp_ult_t3 = cmp_lt_b_r[3];
	wire cmp_ult_t2 = cmp_eq_b_r[3] && cmp_lt_b_r[2];
	wire cmp_ult_t1 = cmp_eq_b_r[3] && cmp_eq_b_r[2] && cmp_lt_b_r[1];
	wire cmp_ult_t0 = cmp_eq_b_r[3] && cmp_eq_b_r[2] && cmp_eq_b_r[1] && cmp_lt_b_r[0];
	wire cmp_ult = cmp_ult_t3 || cmp_ult_t2 || cmp_ult_t1 || cmp_ult_t0;
	wire cmp_want_ult   = rsub_is_ult_r || (rsub_is_slt_r && !cmp_sign_xor_r);
	wire cmp_want_ugt   = rsub_is_ugt_r || (rsub_is_sgt_r && !cmp_sign_xor_r);
	wire cmp_want_c1    = rsub_is_const1_r || (rsub_is_cas_r && !cmp_eq_r) ||
		(cmp_sign_xor_r && ((rsub_is_sgt_r && !cmp_old31_r) || (rsub_is_slt_r && cmp_old31_r)));
	wire use_old_flat   = cmp_want_c1 || (cmp_want_ult && cmp_ult) || (cmp_want_ugt && !cmp_ult && !cmp_ab_eq);
	wire cmp_eq  = cmp_eq_r;
	wire cmp_eq_w = (q_pipe == atom_cmp_rhs);
	wire unused_cmp_diff = 1'b0;

`ifdef MUT_LDS_ATOM_RAW
	wire atom_active = 1'b0;
`else
	wire atom_active   = ratom_v[0] && lane_on;
	wire atom_active_b = ratom_v[1] && lane_on_b;
	wire atom_active_d = ratom_v[2] && lane_on_d;
	wire atom_active_c = ratom_v[3] && lane_on_c;
	wire atom_active_e = ratom_v[4] && lane_on_e;
	wire atom_active_f = atom_active_e && en_post_lds5[15];
`endif
	assign x_ready = st == IDLE && !ram_we_r && !rst_s1_p[63] && en_post_lds7[5];

	/* Session protection scrub counter. */
	wire [AW-1:0] sc_a, sc_a2_unused, sc_a3_unused;

	atg_su_scrub #(.DEPTH(NW), .AW(AW)) sc (
		.clk(clk), .rst_n(rst_s0_n[5]), .start(scrub_sc), .on(sc_on), .a(sc_a)
	);
	atg_su_scrub #(.DEPTH(NW), .AW(AW)) sc2 (
		.clk(clk), .rst_n(rst_s0_n[6]), .start(scrub && en_post_lds7[0]), .on(sc_on2), .a(sc_a2_unused)
	);
	atg_su_scrub #(.DEPTH(NW), .AW(AW)) sc3 (
		.clk(clk), .rst_n(rst_s0_n[7]), .start(scrub && en_post_lds7[1]), .on(sc_on3), .a(sc_a3_unused)
	);

	wire [AW+1:0] imm_raw = x_uop[ATG_UOP_IMM +: AW+2];
	wire [AW+1:0] imm_hi  = imm_raw & {en_post_lds0[AW+1:0]};
	(* dont_touch = "true" *)
	wire lds_atom_base_lo = !scrub_ctl && !sc_on && (st == ACCESS) && ratom && (aph == 3'd3) && en_post_lds9[8];
	(* dont_touch = "true" *)
	wire lds_atom_base_hi = !scrub_ctl && !sc_on && (st == ACCESS) && ratom && (aph == 3'd3) && en_post_lds9[9];
	wire [NPHYS*AW-1:0] xadr;
	genvar l, glh;
	generate
		for (l = 0; l < NPHYS; l = l + 1) begin : g_adr
			wire [AW+1:0] imm_l;
			assign imm_l = (l < (NPHYS / 2)) ? imm_raw : imm_hi;
			wire [7:0] ba_lo_w, ba_hi0_w, ba_hi1_w;
			wire ba_co8_w, ba_co_hi0_unused, ba_co_hi1_unused;
			am_add #(.W(8)) u_ba_lo  (.a(x_a[l*32 +: 8]),  .b(imm_l[7:0]),   .ci(1'b0), .s(ba_lo_w),  .co(ba_co8_w));
			am_add #(.W(AW-6)) u_ba_hi0 (.a(x_a[l*32 + 8 +: AW-6]), .b(imm_l[AW+1:8]), .ci(1'b0), .s(ba_hi0_w[AW-7:0]), .co(ba_co_hi0_unused));
			am_add #(.W(AW-6)) u_ba_hi1 (.a(x_a[l*32 + 8 +: AW-6]), .b(imm_l[AW+1:8]), .ci(1'b1), .s(ba_hi1_w[AW-7:0]), .co(ba_co_hi1_unused));
			wire [AW+1:0] ba = {ba_co8_w ? ba_hi1_w[AW-7:0] : ba_hi0_w[AW-7:0], ba_lo_w};
			assign xadr[l*AW +: AW] = is_atom ? x_a[l*32 + 2 +: AW] : ba[AW+1:2];

			wire lds_take_l = lds_idle_a[l];
			(* shreg_extract = "no" *) reg [AW-1:0] radr_l_r;
			(* shreg_extract = "no" *) reg [1:0] rbo_l_r;
			always @(posedge clk)
				if (lds_take_l) begin
					radr_l_r <= xadr[l*AW +: AW];
					rbo_l_r  <= ba[1:0];
				end
			assign radr[l*AW +: AW] = radr_l_r;
			assign rbo[l*2 +: 2]    = rbo_l_r;

			wire [7:0] q_b8 = (rbo_l_r == 2'd0) ? q_pipe[7:0] :
			                  (rbo_l_r == 2'd1) ? q_pipe[15:8] :
			                  (rbo_l_r == 2'd2) ? q_pipe[23:16] : q_pipe[31:24];
			wire [15:0] q_h16 = rbo_l_r[1] ? q_pipe[31:16] : q_pipe[15:0];
			wire q_b8_s  = r_do_uns_lo_r[l] ? 1'b0 : q_b8[7];
			wire q_h16_s = r_do_uns_hi_r[l] ? 1'b0 : q_h16[15];
			wire [31:0] q_ext_l;
			assign q_ext_l[7:0]   = r_do_b_lo_r[l] ? q_b8        : r_do_h_lo_r[l] ? q_h16[7:0]    : q_pipe[7:0];
			assign q_ext_l[15:8]  = r_do_b_lo_r[l] ? {8{q_b8_s}} : r_do_h_lo_r[l] ? q_h16[15:8]   : q_pipe[15:8];
			assign q_ext_l[23:16] = r_do_b_hi_r[l] ? {8{q_b8_s}} : r_do_h_hi_r[l] ? {8{q_h16_s}}  : q_pipe[23:16];
			assign q_ext_l[31:24] = r_do_b_hi_r[l] ? {8{q_b8_s}} : r_do_h_hi_r[l] ? {8{q_h16_s}}  : q_pipe[31:24];

			for (glh = 0; glh < 4; glh = glh + 1) begin : g_lds_byte
				wire lds_take_dat = lds_idle_d[l*4 + glh];
				wire lds_take_cmp = lds_idle_c[l*4 + glh];
				wire lds_take_res = lds_idle_r[l*4 + glh];
				wire lds_atom_we_b = (((l < (NPHYS / 2)) ? lds_atom_base_lo : lds_atom_base_hi) && en_post_lds2[4 + glh]) && lanes[l] && (li == l[LW-1:0]);
				wire lds_rd_we_b   = (pval_3 && ((l < (NPHYS / 2)) ? en_post_lds2[glh] : en_post_lds9[glh])) && (pli_3 == l[LW-1:0]);
				wire lds_q_we_b = lds_rd_we_b || lds_atom_we_b;
				(* shreg_extract = "no" *) reg [7:0] rdat_b_r, rcmp_b_r, res_b_r;
				always @(posedge clk) begin
					if (lds_take_dat)
						rdat_b_r <= x_b[l*32 + glh*8 +: 8];
					if (lds_take_cmp)
						rcmp_b_r <= x_c[l*32 + glh*8 +: 8];
					if (lds_take_res)
						res_b_r <= 8'd0;
					else if (lds_q_we_b)
						res_b_r <= q_ext_l[glh*8 +: 8];
				end
				assign rdat[l*32 + glh*8 +: 8] = rdat_b_r;
				assign rcmp[l*32 + glh*8 +: 8] = rcmp_b_r;
				assign res[l*32 + glh*8 +: 8]  = res_b_r;
			end
		end

		for (glh = 0; glh < 4; glh = glh + 1) begin : g_wd_byte
			wire [3:0] rsub_wb = (glh == 0) ? rsub_w0 : (glh == 1) ? rsub_w1 : (glh == 2) ? rsub_w2 : rsub_w3;
			wire [3:0] rsub_ab = (glh == 0) ? rsub_a0 : (glh == 1) ? rsub_a1 : (glh == 2) ? rsub_a2 : rsub_a3;
			wire use_old_b = use_old_flat && en_post_lds3[glh];
			wire [7:0] old_b = q_pipe[glh*8 +: 8];
			wire [7:0] b_b   = atom_b[glh*8 +: 8];
			wire [7:0] w_other_b =
				(rsub_wb == 4'd0) ? (old_b & b_b) :
				(rsub_wb == 4'd1) ? (old_b | b_b) :
				(rsub_wb == 4'd2) ? (old_b ^ b_b) :
				(use_old_b ? old_b : b_b);
			wire is_addsub_b  = (rsub_ab == 4'd4) || (rsub_ab == 4'd5);
			wire wd_zero_b    = (scrub_wd || sc_on2) && en_post_lds3[4 + glh];
			wire wd_atom_b    = st_acc_v[0] && atom_active_b && (aph == 3'd5) && en_post_lds3[4 + glh];
			wire wd_sts_b     = st_acc_v[0] && !atom_active_b && !ratom_b && rsts && lane_on_b && en_post_lds3[8 + glh];
			wire wr_atom_en_0 = st_acc_v[1] && atom_active_b && (aph == 3'd4) && en_post_lds3[12 + glh];
			wire wr_atom_en_1 = st_acc_v[1] && atom_active_b && (aph == 3'd4) && en_post_lds2[8 + glh];
			wire [7:0] w_atom_b = is_addsub_b ? asum_r[glh*8 +: 8] : w_other_r[glh*8 +: 8];
			wire [7:0] sts_wd_b = r_is_b_wd_r[glh] ? cur_rdat[7:0] :
				r_is_h_wd_r[glh] ? (glh[0] ? cur_rdat[15:8] : cur_rdat[7:0]) :
				cur_rdat[glh*8 +: 8];
			(* shreg_extract = "no", dont_touch = "true" *)
			reg [7:0] ram_wd_b_r;
			always @(posedge clk or posedge rst_s1_p[10 + (glh / 2)]) begin
				if (rst_s1_p[10 + (glh / 2)])
					ram_wd_b_r <= 8'd0;
				else if (wd_zero_b)
					ram_wd_b_r <= 8'd0;
				else if (wd_atom_b)
					ram_wd_b_r <= w_atom_b;
				else if (wd_sts_b)
					ram_wd_b_r <= sts_wd_b;
			end
			assign ram_wd_r[glh*8 +: 8] = ram_wd_b_r;
			always @(posedge clk) begin
				if (wr_atom_en_0)
					asum_r[glh*8 +: 8]    <= asum[glh*8 +: 8];
				if (wr_atom_en_1)
					w_other_r[glh*8 +: 8] <= w_other_b;
			end
		end
	endgenerate

	/* The next lane. */
	wire [LW-1:0] li_next, li_next_b;
	wire li_co_unused;
	am_add #(.W(LW)) u_li (.a(li), .b({LW{1'b0}}), .ci(1'b1), .s(li_next), .co(li_co_unused));
	assign li_next_b = li_next;
	wire [LW-1:0] li_next_s [0:7];
	genvar glns;
	generate
		for (glns = 0; glns < 8; glns = glns + 1) begin : g_li_nxt_s
			assign li_next_s[glns] = li_next & {LW{en_post_lds5[glns]}};
		end
	endgenerate
	wire lds_acc_step_dat0 = !scrub_li && !sc_on2 && st_acc_v[0] && (!atom_active_d || (aph == 3'd6));
	wire lds_acc_step_dat1 = !scrub_li && !sc_on2 && st_acc_v[1] && (!atom_active_d || (aph == 3'd6));
	wire lds_acc_step_cmp0 = !scrub_li && !sc_on2 && st_acc_v[2] && (!atom_active_c || (aph == 3'd6));
	wire lds_acc_step_cmp1 = !scrub_li && !sc_on2 && st_acc_v[3] && (!atom_active_c || (aph == 3'd6));
	wire lds_acc_step_raw0 = !scrub_li && !sc_on3 && st_acc_v[0] && (!atom_active_e || (aph == 3'd6)) && en_post_lds8[2];
	wire lds_acc_step_raw1 = !scrub_li && !sc_on3 && st_acc_v[0] && (!atom_active_e || (aph == 3'd6)) && en_post_lds8[3];
	wire lds_li_ok_oh      = !scrub_li && !sc_on2 && en_post_lds8[5];
	wire lds_li_ok_g0      = !scrub_li && !sc_on2 && en_post_lds8[6];
	wire lds_li_ok_g1      = !scrub_li && !sc_on2 && en_post_lds8[7];
	wire lds_li_ok_tk      = !scrub_li && !sc_on2 && en_post_lds8[8];
	wire lds_li_ok_bt      = !scrub_li && !sc_on2 && en_post_lds8[9];
	wire lds_wd_ok_tk      = !scrub_wd && !sc_on3 && en_post_lds8[10];
	wire lds_wd_ok_bt      = !scrub_wd && !sc_on3 && en_post_lds8[11];
	wire lds_beat_fin      = (((st == BEAT) && !(ratomd64 && rwrd)) || (st == BEAT2)) && l_ready;
	wire lds_bt_a_en       = lds_beat_fin && en_post_lds8[12];
	wire lds_bt_b_en       = lds_beat_fin && en_post_lds8[13];
	wire lds_li_clr_oh0   = lds_li_ok_oh && lds_idle_chk_0 && en_post_lds5[10];
	wire lds_li_clr_oh1   = lds_li_ok_oh && lds_idle_chk_1 && en_post_lds5[11];
	wire lds_li_inc_oh0   = lds_acc_step_raw1 && en_post_lds5[12];
	wire lds_li_inc_oh1   = lds_acc_step_raw1 && en_post_lds5[13];

	always @(posedge clk or posedge rst_s1_p[12]) begin
		if (rst_s1_p[12]) begin
			li_radr_oh    <= {{(NPHYS-1){1'b0}}, 1'b1};
			li_radr_oh_hi <= {{(NPHYS-1){1'b0}}, 1'b1};
		end else begin
			if (lds_li_clr_oh0)
				li_radr_oh <= {{(NPHYS-1){1'b0}}, 1'b1};
			else if (lds_li_inc_oh0)
				li_radr_oh <= {li_radr_oh[NPHYS-2:0], 1'b0};
			if (lds_li_clr_oh1)
				li_radr_oh_hi <= {{(NPHYS-1){1'b0}}, 1'b1};
			else if (lds_li_inc_oh1)
				li_radr_oh_hi <= {li_radr_oh_hi[NPHYS-2:0], 1'b0};
		end
	end

	wire [7:0] lds_li_clr_g, lds_li_inc_g;
	genvar glig;
	generate
		for (glig = 0; glig < 8; glig = glig + 1) begin : g_li_en
			assign lds_li_clr_g[glig] = ((glig < 4) ? lds_li_ok_g0 : lds_li_ok_g1) && lds_idle_chk_2 && en_post_lds4[glig];
			assign lds_li_inc_g[glig] = ((glig < 2) ? lds_acc_step_dat0 : (glig < 4) ? lds_acc_step_dat1 : (glig < 6) ? lds_acc_step_cmp0 : lds_acc_step_cmp1) && en_post_lds4[8 + glig];
		end
	endgenerate
	always @(posedge clk or posedge rst_s1_p[13]) begin
		if (rst_s1_p[13]) begin li_rdat_s0 <= {LW{1'b0}}; li_rdat_s1 <= {LW{1'b0}}; li_rdat_s2 <= {LW{1'b0}}; li_rdat_s3 <= {LW{1'b0}}; end
		else if (lds_li_clr_g[0]) begin li_rdat_s0 <= {LW{1'b0}}; li_rdat_s1 <= {LW{1'b0}}; li_rdat_s2 <= {LW{1'b0}}; li_rdat_s3 <= {LW{1'b0}}; end
		else if (lds_li_inc_g[0]) begin li_rdat_s0 <= li_next_s[0]; li_rdat_s1 <= li_next_s[0]; li_rdat_s2 <= li_next_s[0]; li_rdat_s3 <= li_next_s[0]; end
	end
	always @(posedge clk or posedge rst_s1_p[14]) begin
		if (rst_s1_p[14]) begin li_rdat_s4 <= {LW{1'b0}}; li_rdat_s5 <= {LW{1'b0}}; li_rdat_s6 <= {LW{1'b0}}; li_rdat_s7 <= {LW{1'b0}}; end
		else if (lds_li_clr_g[1]) begin li_rdat_s4 <= {LW{1'b0}}; li_rdat_s5 <= {LW{1'b0}}; li_rdat_s6 <= {LW{1'b0}}; li_rdat_s7 <= {LW{1'b0}}; end
		else if (lds_li_inc_g[1]) begin li_rdat_s4 <= li_next_s[1]; li_rdat_s5 <= li_next_s[1]; li_rdat_s6 <= li_next_s[1]; li_rdat_s7 <= li_next_s[1]; end
	end
	always @(posedge clk or posedge rst_s1_p[15]) begin
		if (rst_s1_p[15]) begin li_rdat_s8 <= {LW{1'b0}}; li_rdat_s9 <= {LW{1'b0}}; li_rdat_s10 <= {LW{1'b0}}; li_rdat_s11 <= {LW{1'b0}}; end
		else if (lds_li_clr_g[2]) begin li_rdat_s8 <= {LW{1'b0}}; li_rdat_s9 <= {LW{1'b0}}; li_rdat_s10 <= {LW{1'b0}}; li_rdat_s11 <= {LW{1'b0}}; end
		else if (lds_li_inc_g[2]) begin li_rdat_s8 <= li_next_s[2]; li_rdat_s9 <= li_next_s[2]; li_rdat_s10 <= li_next_s[2]; li_rdat_s11 <= li_next_s[2]; end
	end
	always @(posedge clk or posedge rst_s1_p[16]) begin
		if (rst_s1_p[16]) begin li_rdat_s12 <= {LW{1'b0}}; li_rdat_s13 <= {LW{1'b0}}; li_rdat_s14 <= {LW{1'b0}}; li_rdat_s15 <= {LW{1'b0}}; end
		else if (lds_li_clr_g[3]) begin li_rdat_s12 <= {LW{1'b0}}; li_rdat_s13 <= {LW{1'b0}}; li_rdat_s14 <= {LW{1'b0}}; li_rdat_s15 <= {LW{1'b0}}; end
		else if (lds_li_inc_g[3]) begin li_rdat_s12 <= li_next_s[3]; li_rdat_s13 <= li_next_s[3]; li_rdat_s14 <= li_next_s[3]; li_rdat_s15 <= li_next_s[3]; end
	end
	always @(posedge clk or posedge rst_s1_p[17]) begin
		if (rst_s1_p[17]) begin li_rcmp_s0 <= {LW{1'b0}}; li_rcmp_s1 <= {LW{1'b0}}; li_rcmp_s2 <= {LW{1'b0}}; li_rcmp_s3 <= {LW{1'b0}}; end
		else if (lds_li_clr_g[4]) begin li_rcmp_s0 <= {LW{1'b0}}; li_rcmp_s1 <= {LW{1'b0}}; li_rcmp_s2 <= {LW{1'b0}}; li_rcmp_s3 <= {LW{1'b0}}; end
		else if (lds_li_inc_g[4]) begin li_rcmp_s0 <= li_next_s[4]; li_rcmp_s1 <= li_next_s[4]; li_rcmp_s2 <= li_next_s[4]; li_rcmp_s3 <= li_next_s[4]; end
	end
	always @(posedge clk or posedge rst_s1_p[18]) begin
		if (rst_s1_p[18]) begin li_rcmp_s4 <= {LW{1'b0}}; li_rcmp_s5 <= {LW{1'b0}}; li_rcmp_s6 <= {LW{1'b0}}; li_rcmp_s7 <= {LW{1'b0}}; end
		else if (lds_li_clr_g[5]) begin li_rcmp_s4 <= {LW{1'b0}}; li_rcmp_s5 <= {LW{1'b0}}; li_rcmp_s6 <= {LW{1'b0}}; li_rcmp_s7 <= {LW{1'b0}}; end
		else if (lds_li_inc_g[5]) begin li_rcmp_s4 <= li_next_s[5]; li_rcmp_s5 <= li_next_s[5]; li_rcmp_s6 <= li_next_s[5]; li_rcmp_s7 <= li_next_s[5]; end
	end
	always @(posedge clk or posedge rst_s1_p[19]) begin
		if (rst_s1_p[19]) begin li_rcmp_s8 <= {LW{1'b0}}; li_rcmp_s9 <= {LW{1'b0}}; li_rcmp_s10 <= {LW{1'b0}}; li_rcmp_s11 <= {LW{1'b0}}; end
		else if (lds_li_clr_g[6]) begin li_rcmp_s8 <= {LW{1'b0}}; li_rcmp_s9 <= {LW{1'b0}}; li_rcmp_s10 <= {LW{1'b0}}; li_rcmp_s11 <= {LW{1'b0}}; end
		else if (lds_li_inc_g[6]) begin li_rcmp_s8 <= li_next_s[6]; li_rcmp_s9 <= li_next_s[6]; li_rcmp_s10 <= li_next_s[6]; li_rcmp_s11 <= li_next_s[6]; end
	end
	always @(posedge clk or posedge rst_s1_p[20]) begin
		if (rst_s1_p[20]) begin li_rcmp_s12 <= {LW{1'b0}}; li_rcmp_s13 <= {LW{1'b0}}; li_rcmp_s14 <= {LW{1'b0}}; li_rcmp_s15 <= {LW{1'b0}}; end
		else if (lds_li_clr_g[7]) begin li_rcmp_s12 <= {LW{1'b0}}; li_rcmp_s13 <= {LW{1'b0}}; li_rcmp_s14 <= {LW{1'b0}}; li_rcmp_s15 <= {LW{1'b0}}; end
		else if (lds_li_inc_g[7]) begin li_rcmp_s12 <= li_next_s[7]; li_rcmp_s13 <= li_next_s[7]; li_rcmp_s14 <= li_next_s[7]; li_rcmp_s15 <= li_next_s[7]; end
	end

	wire [AW-1:0] sc_a_next;
	wire sc_a_co_unused;
	am_add #(.W(AW)) u_sc_a_next (.a(sc_a), .b({AW{1'b0}}), .ci(1'b1), .s(sc_a_next), .co(sc_a_co_unused));

	assign scrub_busy = sc_on;

	wire lds_idle_ce_a0, lds_idle_ce_rsts, lds_idle_ce_a0b, lds_idle_ce_a1_0, lds_idle_ce_a1_1, lds_idle_ce_a1_2, lds_idle_ce_b0, lds_idle_ce_b1;
	wire atom_bc_ce_raw = !scrub_ctl && !sc_on && st_acc_v[2] && atom_active_b && (aph == 3'd0);
	wire atom_bc_ce_0 = atom_bc_ce_raw && en_post_lds1[0];
	wire atom_bc_ce_1 = atom_bc_ce_raw && en_post_lds1[1];
	wire atom_bc_ce_2 = atom_bc_ce_raw && en_post_lds1[2];
	wire atom_bc_ce_3 = atom_bc_ce_raw && en_post_lds1[3];
	wire atom_bc_ce_4 = atom_bc_ce_raw && en_post_lds1[4];
	wire atom_bc_ce_5 = atom_bc_ce_raw && en_post_lds1[5];
	wire atom_bc_ce_6 = atom_bc_ce_raw && en_post_lds1[6];
	wire atom_bc_ce_7 = atom_bc_ce_raw && en_post_lds1[7];
	assign lds_idle_ce_a0   = lds_take_raw && en_post_lds1[8];
	assign lds_idle_ce_rsts = lds_take_raw && en_post_lds1[14];
	assign lds_idle_ce_a0b  = lds_take_raw && en_post_lds5[14];
	assign lds_idle_ce_a1_0 = lds_take_raw && en_post_lds1[9];
	assign lds_idle_ce_a1_1 = lds_take_raw && en_post_lds1[12];
	wire lds_idle_ce_a1_3   = lds_take_raw && en_post_lds9[11];
	assign lds_idle_ce_a1_2 = lds_take_raw && en_post_lds1[13];
	assign lds_idle_ce_b0   = lds_take_raw && en_post_lds1[10];
	assign lds_idle_ce_b1   = lds_take_raw && en_post_lds1[11];
	wire rsub_s_raw = st_acc_v[0] && (aph == 3'd0);
	wire rsub_s_en0 = rsub_s_raw && en_post_lds6[3];
	wire rsub_s_en1 = rsub_s_raw && en_post_lds7[0];
	wire rsub_s_en2 = rsub_s_raw && en_post_lds7[1];
	wire rsub_s_en3 = rsub_s_raw && en_post_lds5[9];
	wire ram_addr_lds_en = st_acc_v[2] && ((atom_active_f && ((aph == 3'd0) || (aph == 3'd5))) || (!atom_active_f && !ratom));
	wire ram_addr_lds_lo = !scrub_we && !sc_on && ram_addr_lds_en && en_post_lds6[12];
	wire ram_addr_lds_hi = !scrub_we && !sc_on && ram_addr_lds_en && en_post_lds6[13];
	wire ram_addr_sc_lo  = sc_on && !sc_done_addr_r && en_post_lds6[14];
	wire ram_addr_sc_hi  = sc_on && !sc_done_addr_r && en_post_lds6[15];
	wire lds_we_lds = st_acc_v[1] && ((atom_active_f && (aph == 3'd5)) || (!atom_active_f && !ratom && rsts && lane_on));
	wire lds_we_all = scrub_wd || (!scrub_wd && sc_on3 && !sc_done_r && en_post_lds8[14]) || (!scrub_wd && !sc_on3 && lds_we_lds && en_post_lds8[15]);
	wire lds_we_b = lds_we_all && en_post_lds0[8];
	wire lds_we_m = lds_we_all && en_post_lds0[9];
	wire [NPHYS-1:0] lds_take_ln_a, lds_take_ln_b, lds_take_ln_c, lds_beat_ln_a, lds_beat_ln_b, lds_beat_ln_c;
	genvar glt;
	generate
		for (glt = 0; glt < NPHYS; glt = glt + 1) begin : g_lds_tk_ln
			wire tk_raw_a = lds_li_ok_tk && st_idle_m[glt] && mine && !ram_we_m[glt];
			wire tk_raw_b = lds_wd_ok_tk && st_idle_m[glt] && mine && !ram_we_m[glt];
			wire bt_raw_a = lds_li_ok_bt && st_beat_m[glt] && lds_bt_a_en;
			wire bt_raw_b = lds_wd_ok_bt && st_beat_m[glt] && lds_bt_b_en;
			assign lds_take_ln_a[glt] = tk_raw_a && en_post_lds6[4 + (glt % 4)];
			assign lds_take_ln_b[glt] = tk_raw_b && en_post_lds6[8 + (glt % 4)];
			assign lds_take_ln_c[glt] = tk_raw_b && en_post_lds7[4 + (glt % 4)];
			assign lds_beat_ln_a[glt] = bt_raw_a && en_post_lds7[8 + (glt % 4)];
			assign lds_beat_ln_b[glt] = bt_raw_b && en_post_lds7[12 + (glt % 4)];
			assign lds_beat_ln_c[glt] = bt_raw_b && en_post_lds7[4 + (glt % 4)];
		end
	endgenerate

	wire atom_aph3_raw = !scrub_ctl && !sc_on && st_acc_v[3] && atom_active_b && (aph == 3'd3);
	wire atom_aph3_a0  = atom_aph3_raw && en_post_lds6[0];
	wire atom_aph3_a1  = atom_aph3_raw && en_post_lds6[1];
	wire atom_aph3_c   = atom_aph3_raw && en_post_lds6[2];
	always @(posedge clk) begin
		if (atom_aph3_a0)
			asum_lo_r[7:0] <= asum_lo_s[7:0];
		if (atom_aph3_a1) begin
			asum_lo_r[15:8] <= asum_lo_s[15:8];
			asum_cy_r       <= asum_lo_co;
		end
		if (atom_aph3_c) begin
			cmp_eq_b_r     <= cmp_eq_b;
			cmp_lt_b_r     <= cmp_lt_b;
			cmp_eq_r       <= cmp_eq_w;
			cmp_sign_xor_r <= (q_pipe[31] != atom_b[31]);
			cmp_old31_r    <= q_pipe[31];
		end
	end

	integer kln;
	always @(posedge clk or posedge rst_s1_p[21]) begin
		if (rst_s1_p[21]) lds_idle_a <= {NPHYS{1'b1}};
		else if (sa_lds_ia) lds_idle_a <= {NPHYS{1'b1}};
		else begin
			for (kln = 0; kln < NPHYS; kln = kln + 1) begin
				if (lds_take_ln_a[kln])      lds_idle_a[kln] <= 1'b0;
				else if (lds_beat_ln_a[kln]) lds_idle_a[kln] <= 1'b1;
			end
		end
	end
	genvar g_li;
	generate
		for (g_li = 0; g_li < NPHYS; g_li = g_li + 4) begin : g_lds_idle_v
			integer kli;
			always @(posedge clk or posedge rst_s1_p[22 + (g_li / 4)]) begin
				if (rst_s1_p[22 + (g_li / 4)]) lds_idle_d[g_li*4 +: 16] <= 16'hFFFF;
				else if (sa_lds_id[(g_li / 4) & 3]) lds_idle_d[g_li*4 +: 16] <= 16'hFFFF;
				else begin
					for (kli = 0; kli < 4; kli = kli + 1) begin
						if (lds_take_ln_a[g_li + kli])      lds_idle_d[(g_li + kli)*4 +: 4] <= 4'd0;
						else if (lds_beat_ln_a[g_li + kli]) lds_idle_d[(g_li + kli)*4 +: 4] <= 4'hF;
					end
				end
			end
			always @(posedge clk or posedge rst_s1_p[24 + (g_li / 4)]) begin
				if (rst_s1_p[24 + (g_li / 4)]) lds_idle_c[g_li*4 +: 16] <= 16'hFFFF;
				else if (sa_lds_ic[(g_li / 4) & 3]) lds_idle_c[g_li*4 +: 16] <= 16'hFFFF;
				else begin
					for (kli = 0; kli < 4; kli = kli + 1) begin
						if (lds_take_ln_b[g_li + kli])      lds_idle_c[(g_li + kli)*4 +: 4] <= 4'd0;
						else if (lds_beat_ln_b[g_li + kli]) lds_idle_c[(g_li + kli)*4 +: 4] <= 4'hF;
					end
				end
			end
			always @(posedge clk or posedge rst_s1_p[26 + (g_li / 4)]) begin
				if (rst_s1_p[26 + (g_li / 4)]) lds_idle_r[g_li*4 +: 16] <= 16'hFFFF;
				else if (sa_lds_ir[(g_li / 4) & 3]) lds_idle_r[g_li*4 +: 16] <= 16'hFFFF;
				else begin
					for (kli = 0; kli < 4; kli = kli + 1) begin
						if (lds_take_ln_c[g_li + kli])      lds_idle_r[(g_li + kli)*4 +: 4] <= 4'd0;
						else if (lds_beat_ln_c[g_li + kli]) lds_idle_r[(g_li + kli)*4 +: 4] <= 4'hF;
					end
				end
			end
		end
	endgenerate

	always @(posedge clk or posedge rst_s1_p[28]) begin
		if (rst_s1_p[28]) begin
			st_idle_m <= {NPHYS{1'b1}};
			st_beat_m <= {NPHYS{1'b0}};
		end else if (sa_lds_stm) begin
			st_idle_m <= {NPHYS{1'b1}};
			st_beat_m <= {NPHYS{1'b0}};
		end else begin
			if (lds_li_ok_oh && lds_idle_chk_3 && en_post_lds7[3])
				st_idle_m <= {NPHYS{1'b0}};
			else if (!scrub_li && !sc_on2 && en_post_lds7[3] && lds_beat_fin)
				st_idle_m <= {NPHYS{1'b1}};
			if (lds_li_ok_bt && lds_idle_chk_3 && en_post_lds8[4])
				st_beat_m <= {NPHYS{xl_zero}};
			else if (!scrub_li && !sc_on2 && en_post_lds8[4] && (st == DRAIN3))
				st_beat_m <= {NPHYS{1'b1}};
			else if (!scrub_li && !sc_on2 && en_post_lds8[4] && lds_beat_fin)
				st_beat_m <= {NPHYS{1'b0}};
		end
	end

	always @(posedge clk or posedge rst_s1_p[29]) begin
		if (rst_s1_p[29]) begin
			ram_we_m       <= {NPHYS{1'b0}};
			ram_we_r       <= 1'b0;
			ram_we_b       <= 4'd0;
			sc_done_r      <= 1'b0;
			sc_done_addr_r <= 1'b0;
		end else if (sa_lds_we) begin
			ram_we_m       <= {NPHYS{1'b0}};
			ram_we_r       <= 1'b0;
			ram_we_b       <= 4'd0;
			sc_done_r      <= !scrub_we && sc_on && ({{(32-AW){1'b0}}, sc_a_next} == NW - 1);
			sc_done_addr_r <= !scrub_we && sc_on && ({{(32-AW){1'b0}}, sc_a_next} == NW - 1);
		end else begin
			ram_we_r       <= lds_we_b;
			ram_we_b       <= lds_we_b ? ((scrub_wd || sc_on3 || ratom) ? 4'hF : sts_be) : 4'd0;
			ram_we_m       <= lds_we_m ? {NPHYS{1'b1}} : {NPHYS{1'b0}};
			sc_done_r      <= !scrub_we && sc_on && ({{(32-AW){1'b0}}, sc_a_next} == NW - 1);
			sc_done_addr_r <= !scrub_we && sc_on && ({{(32-AW){1'b0}}, sc_a_next} == NW - 1);
		end
	end

	always @(posedge clk or posedge rst_s1_p[30]) begin
		if (rst_s1_p[30]) begin
			li <= {LW{1'b0}}; li_radr <= {LW{1'b0}}; li_lane <= {LW{1'b0}}; li_lane1 <= {LW{1'b0}};
		end else if (lds_take_li0) begin
			li <= {LW{1'b0}}; li_radr <= {LW{1'b0}}; li_lane <= {LW{1'b0}}; li_lane1 <= {LW{1'b0}};
		end else if (lds_acc_step_raw0) begin
			li <= li_next; li_radr <= li_next; li_lane <= li_next; li_lane1 <= li_next;
		end
	end

	always @(posedge clk or posedge rst_s1_p[31]) begin
		if (rst_s1_p[31]) begin
			li_lane2 <= {LW{1'b0}}; li_lane3 <= {LW{1'b0}}; li_lane4 <= {LW{1'b0}}; li_atom <= {LW{1'b0}};
		end else if (lds_take_li1) begin
			li_lane2 <= {LW{1'b0}}; li_lane3 <= {LW{1'b0}}; li_lane4 <= {LW{1'b0}}; li_atom <= {LW{1'b0}};
		end else if (lds_acc_step_dat0) begin
			li_lane2 <= li_next; li_lane3 <= li_next; li_lane4 <= li_next; li_atom <= li_next;
		end
	end

	always @(posedge clk or posedge rst_s1_p[32]) begin
		if (rst_s1_p[32]) begin
			ram_addr_r <= {AW{1'b0}};
		end else begin
			if (scrub_we)           ram_addr_r[4:0] <= 5'd0;
			else if (ram_addr_sc_lo)  ram_addr_r[4:0] <= sc_a_next[4:0];
			else if (ram_addr_lds_lo) ram_addr_r[4:0] <= a[4:0];
			if (scrub_we)           ram_addr_r[AW-1:5] <= {(AW-5){1'b0}};
			else if (ram_addr_sc_hi)  ram_addr_r[AW-1:5] <= sc_a_next[AW-1:5];
			else if (ram_addr_lds_hi) ram_addr_r[AW-1:5] <= a[AW-1:5];
		end
	end

	always @(posedge clk or posedge rst_s1_p[33]) begin
		if (rst_s1_p[33]) begin
			lanes    <= {NPHYS{1'b0}};
			rsts     <= 1'b0;
			rwrd     <= 1'b0;
			ratom    <= 1'b0;
			ratomd64 <= 1'b0;
			ratom_b  <= 1'b0;
			r_is_b   <= 1'b0;
			r_is_h   <= 1'b0;
			r_is_uns <= 1'b0;
			st_acc_v <= 4'd0;
		end else if (sa_lds_ln) begin
			lanes    <= {NPHYS{1'b0}};
			st_acc_v <= 4'd0;
		end else begin
			if (lds_idle_ce_a0) lanes <= xl;
			if (lds_idle_ce_rsts) begin
				rsts     <= is_sts;
				rwrd     <= x_uop[ATG_UOP_WRD];
				r_is_b   <= is_b_in;
				r_is_h   <= is_h_in;
				r_is_uns <= is_uns_in;
			end
			if (lds_idle_ce_a0b) begin
				ratom    <= is_atom;
				ratomd64 <= is_atomd64;
				ratom_b  <= is_atom;
			end
			if (!scrub_we && !sc_on && en_post_lds7[2]) begin
				if (st == IDLE && mine && !ram_we_r && en_post_lds7[4])
					st_acc_v <= {4{!xl_zero}};
				else if (st == ACCESS && !(atom_active && en_post_lds9[10] && (aph < 3'd6)) && ({{(32-LW){1'b0}}, li_atom} == NPHYS - 1))
					st_acc_v <= 4'd0;
			end
		end
	end

	wire lds_ce_bh0 = lds_take_raw && en_post_lds_sa0[11];
	wire lds_ce_bh1 = lds_take_raw && en_post_lds_sa0[12];
	wire lds_ce_bh2 = lds_take_raw && en_post_lds_sa0[13];
	always @(posedge clk or posedge rst_s1_p[42]) begin
		if (rst_s1_p[42]) begin
			r_do_b_lo_r <= {NPHYS{1'b0}};
			r_do_b_hi_r <= {NPHYS{1'b0}};
		end else if (lds_ce_bh0) begin
			r_do_b_lo_r <= {NPHYS{is_b_in}};
			r_do_b_hi_r <= {NPHYS{is_b_in}};
		end
	end
	always @(posedge clk or posedge rst_s1_p[43]) begin
		if (rst_s1_p[43]) begin
			r_do_h_lo_r <= {NPHYS{1'b0}};
			r_do_h_hi_r <= {NPHYS{1'b0}};
		end else if (lds_ce_bh1) begin
			r_do_h_lo_r <= {NPHYS{is_h_in}};
			r_do_h_hi_r <= {NPHYS{is_h_in}};
		end
	end
	always @(posedge clk or posedge rst_s1_p[44]) begin
		if (rst_s1_p[44]) begin
			r_do_uns_lo_r <= {NPHYS{1'b0}};
			r_do_uns_hi_r <= {NPHYS{1'b0}};
			r_is_b_wd_r   <= 4'd0;
			r_is_h_wd_r   <= 4'd0;
		end else if (lds_ce_bh2) begin
			r_do_uns_lo_r <= {NPHYS{is_uns_in}};
			r_do_uns_hi_r <= {NPHYS{is_uns_in}};
			r_is_b_wd_r   <= {4{is_b_in}};
			r_is_h_wd_r   <= {4{is_h_in}};
		end
	end

	always @(posedge clk or posedge rst_s1_p[34]) begin
		if (rst_s1_p[34]) begin
			ratom_v <= 5'd0;
			rsub <= 4'd0;
			rsub_is_sgt_r <= 1'b0; rsub_is_slt_r <= 1'b0; rsub_is_ugt_r <= 1'b0;
			rsub_is_ult_r <= 1'b0; rsub_is_cas_r <= 1'b0; rsub_is_const1_r <= 1'b0;
		end else begin
			if (lds_idle_ce_a0b) ratom_v <= {5{is_atom}};
			if (lds_idle_ce_a1_0) begin
				rsub <= x_uop[ATG_UOP_SUB +: 4];
				rsub_is_sgt_r    <= (x_uop[ATG_UOP_SUB +: 4] == 4'd6);
				rsub_is_slt_r    <= (x_uop[ATG_UOP_SUB +: 4] == 4'd7);
				rsub_is_ugt_r    <= (x_uop[ATG_UOP_SUB +: 4] == 4'd8);
				rsub_is_ult_r    <= (x_uop[ATG_UOP_SUB +: 4] == 4'd9);
				rsub_is_cas_r    <= (x_uop[ATG_UOP_SUB +: 4] == 4'd10);
				rsub_is_const1_r <= x_uop[ATG_UOP_SUB + 3] &&
					(x_uop[ATG_UOP_SUB + 2] || (x_uop[ATG_UOP_SUB + 1] && x_uop[ATG_UOP_SUB + 0]));
			end
		end
	end

	always @(posedge clk or posedge rst_s1_p[35]) begin
		if (rst_s1_p[35]) begin
			rsub_w0 <= 4'd0; rsub_w1 <= 4'd0; rsub_w2 <= 4'd0; rsub_w3 <= 4'd0;
		end else begin
			if (lds_idle_ce_a1_1) begin rsub_w0 <= x_uop[ATG_UOP_SUB +: 4]; rsub_w1 <= x_uop[ATG_UOP_SUB +: 4]; end
			if (lds_idle_ce_a1_3) begin rsub_w2 <= x_uop[ATG_UOP_SUB +: 4]; rsub_w3 <= x_uop[ATG_UOP_SUB +: 4]; end
		end
	end

	always @(posedge clk or posedge rst_s1_p[36]) begin
		if (rst_s1_p[36]) begin
			rsub_a0 <= 4'd0; rsub_a1 <= 4'd0; rsub_a2 <= 4'd0; rsub_a3 <= 4'd0;
		end else if (lds_idle_ce_a1_2) begin
			rsub_a0 <= x_uop[ATG_UOP_SUB +: 4]; rsub_a1 <= x_uop[ATG_UOP_SUB +: 4];
			rsub_a2 <= x_uop[ATG_UOP_SUB +: 4]; rsub_a3 <= x_uop[ATG_UOP_SUB +: 4];
		end
	end

	always @(posedge clk or posedge rst_s1_p[37]) begin
		if (rst_s1_p[37]) begin
			rsub_s0 <= 4'd0; rsub_s1 <= 4'd0; rsub_s2 <= 4'd0; rsub_s3 <= 4'd0;
		end else begin
			if (rsub_s_en0) begin rsub_s0 <= rsub; rsub_s1 <= rsub; end
			if (rsub_s_en1) begin rsub_s2 <= rsub; rsub_s3 <= rsub; end
		end
	end

	always @(posedge clk or posedge rst_s1_p[38]) begin
		if (rst_s1_p[38]) begin
			rsub_s4 <= 4'd0; rsub_s5 <= 4'd0; rsub_s6 <= 4'd0; rsub_s7 <= 4'd0;
		end else begin
			if (rsub_s_en2) begin rsub_s4 <= rsub; rsub_s5 <= rsub; end
			if (rsub_s_en3) begin rsub_s6 <= rsub; rsub_s7 <= rsub; end
		end
	end

	always @(posedge clk or posedge rst_s1_p[39]) begin
		if (rst_s1_p[39]) begin
			atom_is_sub_r <= 8'd0;
			rrd <= 7'd0;
		end else begin
			if (rsub_s_en0) atom_is_sub_r[1:0] <= {2{rsub == 4'd5}};
			if (rsub_s_en1) atom_is_sub_r[3:2] <= {2{rsub == 4'd5}};
			if (rsub_s_en2) atom_is_sub_r[5:4] <= {2{rsub == 4'd5}};
			if (rsub_s_en3) atom_is_sub_r[7:6] <= {2{rsub == 4'd5}};
			if (lds_idle_ce_b0) rrd <= x_uop[ATG_UOP_RD +: 7];
		end
	end

	always @(posedge clk or posedge rst_s1_p[40]) begin
		if (rst_s1_p[40]) begin
			rwarp <= {WARP_W{1'b0}};
			rgrp  <= {GRP_W{1'b0}};
			rlast <= 1'b0;
			rsbe  <= {(SBE_W+1){1'b0}};
			st    <= IDLE;
			aph   <= 3'd0;
		end else if (sa_lds_st) begin
			st  <= IDLE;
			aph <= 3'd0;
		end else begin
			if (lds_idle_ce_b1) begin
				rwarp <= x_warp;
				rgrp  <= x_grp;
				rlast <= x_last;
				rsbe  <= x_sbe;
			end
			if (!scrub_we && !sc_on && en_post_lds7[2]) begin
				case (st)
				IDLE: if (mine && !ram_we_r && en_post_lds7[4]) begin
					aph <= 3'd0;
					st  <= xl_zero ? BEAT : ACCESS;
				end
				ACCESS: if (atom_active && en_post_lds9[10]) begin
					case (aph)
					3'd0: aph <= 3'd1;
					3'd1: aph <= 3'd2;
					3'd2: aph <= 3'd3;
					3'd3: aph <= 3'd4;
					3'd4: aph <= 3'd5;
					3'd5: aph <= 3'd6;
					default: begin
						aph <= 3'd0;
						if ({{(32-LW){1'b0}}, li_atom} == NPHYS - 1)
							st <= DRAIN1;
					end
					endcase
				end else begin
					aph <= 3'd0;
					if ({{(32-LW){1'b0}}, li_atom} == NPHYS - 1)
						st <= DRAIN1;
				end
				DRAIN1: st <= DRAIN2;
				DRAIN2: st <= DRAIN3;
				DRAIN3: st <= BEAT;
				BEAT: if (l_ready) begin
					if (ratomd64 && rwrd)
						st <= BEAT2;
					else
						st <= IDLE;
				end
				default: if (l_ready) st <= IDLE;
				endcase
			end
		end
	end

	always @(posedge clk or posedge rst_s1_p[41]) begin
		if (rst_s1_p[41]) begin
			pli_1  <= {LW{1'b0}}; pli_2 <= {LW{1'b0}}; pli_3 <= {LW{1'b0}};
			pval_1 <= 1'b0; pval_2 <= 1'b0; pval_3 <= 1'b0;
		end else if (sa_lds_pv) begin
			pval_1 <= 1'b0; pval_2 <= 1'b0; pval_3 <= 1'b0;
		end else begin
			pval_1 <= 1'b0;
			pval_2 <= pval_1;
			pval_3 <= pval_2;
			pli_2  <= pli_1;
			pli_3  <= pli_2;
			if (!scrub_we && !sc_on && en_post_lds7[2] && st == ACCESS && !(atom_active && en_post_lds9[10])) begin
				pval_1 <= lane_on && !rsts && !ratom;
				pli_1  <= li;
			end
		end
	end

	/* Datapath atomic operands: free-running without reset */
	always @(posedge clk) begin
		if (atom_bc_ce_0) atom_b_lo[7:0]  <= cur_rdat[7:0];
		if (atom_bc_ce_1) atom_b_lo[15:8] <= cur_rdat[15:8];
		if (atom_bc_ce_2) atom_b_hi[7:0]  <= cur_rdat[23:16];
		if (atom_bc_ce_3) atom_b_hi[15:8] <= cur_rdat[31:24];
		if (atom_bc_ce_4) atom_c_lo[7:0]  <= cur_rcmp[7:0];
		if (atom_bc_ce_5) atom_c_lo[15:8] <= cur_rcmp[15:8];
		if (atom_bc_ce_6) atom_c_hi[7:0]  <= cur_rcmp[23:16];
		if (atom_bc_ce_7) atom_c_hi[15:8] <= cur_rcmp[31:24];
	end

	/* Port A & Port B: 1W2R via mirrored byte-enable am_ram_block SRAM macros
	 * (MemIn == 0, MemRd == 0, UnmapMem == 0, latency = 2 via q_pipe / mesh_rd_data_r). */
	wire [31:0] mesh_rd_q;
	genvar g_rb;
	generate
		for (g_rb = 0; g_rb < 4; g_rb = g_rb + 1) begin : g_lds_sram
			am_ram_block #(.W(8), .ADDR_W(AW), .DEPTH(NW)) u_lds_ram (
				.clk(clk),
				.ena(1'b1), .wea(ram_we_b[g_rb]), .addra(ram_addr_r), .dina(ram_wd_r[g_rb*8 +: 8]),
				.enb(1'b1), .addrb(ram_addr_r), .doutb(q[g_rb*8 +: 8])
			);
			am_ram_block #(.W(8), .ADDR_W(AW), .DEPTH(NW)) u_mesh_ram (
				.clk(clk),
				.ena(1'b1), .wea(ram_we_b[g_rb]), .addra(ram_addr_r), .dina(ram_wd_r[g_rb*8 +: 8]),
				.enb(mesh_rd_en), .addrb(mesh_rd_addr), .doutb(mesh_rd_q[g_rb*8 +: 8])
			);
		end
	endgenerate
	always @(posedge clk) begin
		q_pipe <= q;
	end

	(* dont_touch = "true" *)
	reg [31:0] mesh_rd_data_r;
	always @(posedge clk) begin
		mesh_rd_data_r <= mesh_rd_q;
	end
	assign mesh_rd_data = mesh_rd_data_r;

	wire [6:0] rrd_p1;
	wire rrd_p1_co_unused;
	am_add #(.W(7)) u_rrd_p1 (.a(rrd), .b(7'd1), .ci(1'b0), .s(rrd_p1), .co(rrd_p1_co_unused));

	assign lds_busy = (st != IDLE);
	assign l_valid = !sess_abort_l_r && ((st == BEAT) || (st == BEAT2));
	assign l_warp = rwarp;
	assign l_grp = rgrp;
	assign l_rd = (st == BEAT2) ? rrd_p1 : rrd;
	assign l_data = (st == BEAT2) ? {DW{1'b0}} : res;
	assign l_lanes = lanes;
	assign l_wr = ratom_b ? rwrd : !rsts;
	assign l_last = (st == BEAT2) ? rlast : ((ratomd64 && rwrd) ? 1'b0 : rlast);
	assign l_sbe = rsbe;
	assign l_cls = ATG_CLS_M;

	wire unused_ok = &{1'b0, x_pc, x_info, x_uop, imm, x_a, rsub, sc_a_co_unused, sc_a2_unused, sc_a3_unused,
		rrd_p1_co_unused, r_is_b, r_is_h, r_is_uns, ratomd64,
		en_post_lds_sa0[15:14], en_post_lds_sa1[15:12], en_post_lds7, en_post_lds9, (NWARPS != 0)};
endmodule

`default_nettype wire
