/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_lsu: Global memory: lw/sw/atom of NPHYS lanes per group through
 * the coalescer (lanes merged into line requests), the SU's D$
 * (atg_su_dcache) and the MC's atomic unit; fence's acquire invalidate.
 *
 * One lane group at a time (x_ready is 1 only in IDLE):
 *   lw   the side-effect lanes' byte addresses rs1 + imm (word aligned: bits
 *        1:0 are ignored) are coalesced: the line of the first pending lane is
 *        read from the D$, every pending lane in that line takes its word,
 *        until no lane is pending; then one beat (l_wr 1, EXEC lanes; a
 *        helper or killed lane gets 0).  lw.x and ld.64.x (the uop's sub[0])
 *        take the EXEC lanes instead, helper and killed lanes included;
 *   sw   the side-effect lanes are coalesced the same way into line writes
 *        with byte enables (when two lanes write one word the higher lane
 *        wins); each write's response is waited for; then a beat without
 *        data (l_wr 0), so cm falls after the stores are done (design
 *        §3.1.1); sw.x (the uop's sub[0], a store to the warp's scratch
 *        memory) takes the EXEC lanes instead, helper and killed lanes
 *        included;
 *   atom one at_* operation per side-effect lane, in lane order (at_op =
 *        the uop's sub: and or xor xchg add sub smax smin umax umin
 *        cmpxchg), the D$ invalidated first (dc_inv); the old values are
 *        the beat's data when rd is written (l_wr = WRD);
 *   fence (class a, no beat) pulses dc_inv when imm[2] (acquire) is set;
 *        atg_su_sb has waited for cm = 0 before issuing it.
 * A group without lanes returns its beat at once.  dc_rsp_error and
 * at_error give 0 to the lanes concerned (the MC raised the fault).  Every
 * beat carries the group's x_last as l_last, class m and x_sbe.  Requests
 * are in order, so a warp's sw is complete before its next lw is read.
 *
 * States: IDLE →(group)→ LINE (request the next line) →(dc_req_ready)→
 * WAIT →(dc_rsp)→ LINE | BEAT; IDLE →(atom)→ AREQ →(at_ready)→ AWAIT
 * →(at_rsp)→ AREQ | BEAT; BEAT →(l_ready)→ IDLE.
*/

`timescale 1ns / 1ps
`default_nettype none

module atg_su_lsu #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter ENABLE_STORAGE_8BIT = 0,	/* 1: lb/lbu/sb byte accesses */
	parameter ENABLE_STORAGE_16BIT = 0,	/* 1: lh/lhu/sh halfword accesses */
	parameter ENABLE_INT64_ATOMIC = 0,	/* 1: 64-bit global atomics (atom64) */
	parameter ENABLE_VULKAN_MEMORY_MODEL = 0,	/* 1: VMM fence vis / .acq L1D invalidate */
	parameter GHCI_MINOR = 1	/* GHCI minor version; 0 has no lw.x and ld.64.x (no CAP_LOAD_EXEC) */
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	output wire lsu_busy,
	/* Issued instruction, one lane group per cycle (from atg_su_opd, shared by all units) */
	input wire x_valid,
	input wire [WARP_W-1:0] x_warp,
	input wire [NWARPS*2-1:0] warp_stage,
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
	/* AMB client port (design §4.1) */
	output wire dc_req_valid,
	input wire dc_req_ready,
	output wire dc_req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] dc_req_line,
	output wire [LINE_BYTES-1:0] dc_req_be,
	output wire [LINE_BYTES*8-1:0] dc_req_wdata,
	output wire [7:0] dc_req_tag,
	input wire dc_rsp_valid,
	input wire dc_rsp_write,
	input wire [7:0] dc_rsp_tag,
	input wire [LINE_BYTES*8-1:0] dc_rsp_rdata,
	input wire dc_rsp_error,
	/* Atomic port (to atg_mc_atom) */
	output wire at_valid,
	output wire [1:0] at_stage,
	input wire at_ready,
	output wire [3:0] at_op,
	output wire [ADDR_W-3:0] at_addr,
	output wire [31:0] at_a,
	output wire [31:0] at_b,
	input wire at_rsp_valid,
	input wire [31:0] at_old,
	input wire at_error,
	output wire dc_inv,
	/* GHCI 1.0 LSU fault reporting (unaligned PERM_FAULT, VA range PAGE_FAULT) */
	output wire lsu_fault,
	output wire [7:0] lsu_fault_kind,
	output wire [63:0] lsu_fault_addr,
	output wire lsu_fault_wr,
	output wire [WARP_W-1:0] lsu_fault_warp
);
`include "atg_su_uop.vh"

	localparam DW = NPHYS * 32;
	localparam LB = LINE_BYTES * 8;
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam WPL = LINE_BYTES / 4;
	localparam WW = WPL > 1 ? $clog2(WPL) : 1;
	localparam LW = NPHYS > 1 ? $clog2(NPHYS) : 1;
	localparam [4:0] IDLE = 5'd0, LINE = 5'd1, WAIT = 5'd2, AREQ = 5'd3, AWAIT = 5'd4,
		BEAT = 5'd5, LINE_HIT = 5'd6, LINE_DAT = 5'd7, PREP = 5'd8, WAIT_MUX = 5'd9, LINE_DAT2 = 5'd10,
		LINE_DAT1 = 5'd11, PASS2 = 5'd12, BEAT2 = 5'd13, PREP2 = 5'd14, PREP3 = 5'd15, PREP4 = 5'd16;
	localparam [7:0] ATG_LSU_ATOMD64 = 8'd8;
	localparam [7:0] ATG_LSU_ATOMD64_A64 = 8'd9;

	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] rst_s0_n;
	(* keep = "true", equivalent_register_removal = "no" *) reg [127:0] rst_s1_p;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_lsu_sa0, en_post_lsu_sa1, en_post_lsu_sa2, en_post_lsu_sa3, en_post_lsu_sa4;
	(* keep = "true", equivalent_register_removal = "no" *) reg sess_abort_out_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rst_s0_n         <= 16'd0;
			en_post_lsu_sa0  <= 16'd0;
			en_post_lsu_sa1  <= 16'd0;
			en_post_lsu_sa2  <= 16'd0;
			en_post_lsu_sa3  <= 16'd0;
			en_post_lsu_sa4  <= 16'd0;
			sess_abort_out_r <= 1'b0;
		end else begin
			rst_s0_n         <= 16'hFFFF;
			en_post_lsu_sa0  <= 16'hFFFF;
			en_post_lsu_sa1  <= 16'hFFFF;
			en_post_lsu_sa2  <= 16'hFFFF;
			en_post_lsu_sa3  <= 16'hFFFF;
			en_post_lsu_sa4  <= 16'hFFFF;
			sess_abort_out_r <= sess_abort;
		end
	end
	wire [3:0] sa_lsu_l1 = {4{sess_abort}} & en_post_lsu_sa0[3:0];
	wire sa_lsu_ctl = sa_lsu_l1[0] && en_post_lsu_sa0[4];
	wire [7:0] sa_lsu_pend = {8{sa_lsu_l1[0]}} & en_post_lsu_sa0[12:5];
	wire sa_lsu_st0 = sa_lsu_l1[1] && en_post_lsu_sa0[13];
	wire sa_lsu_st1 = sa_lsu_l1[1] && en_post_lsu_sa0[14];
	wire sa_lsu_st2 = sa_lsu_l1[1] && en_post_lsu_sa0[15];
	wire sa_lsu_st3 = sa_lsu_l1[1] && en_post_lsu_sa1[0];
	wire [3:0] sa_lsu_ll_grp0 = {4{sa_lsu_l1[2]}} & en_post_lsu_sa1[4:1];
	wire [3:0] sa_lsu_ll_grp1 = {4{sa_lsu_l1[3]}} & en_post_lsu_sa1[8:5];
	wire unused_sa_lsu_ll_legacy = &{1'b0, sa_lsu_ll_grp0, sa_lsu_ll_grp1};
	genvar gr_l0, gr_l1;
	generate
		for (gr_l0 = 0; gr_l0 < 16; gr_l0 = gr_l0 + 1) begin : g_rst_s1
			for (gr_l1 = 0; gr_l1 < 8; gr_l1 = gr_l1 + 1) begin : g_rst_b
				always @(posedge clk or negedge rst_s0_n[gr_l0]) begin
					if (!rst_s0_n[gr_l0]) rst_s1_p[gr_l0*8 + gr_l1] <= 1'b1;
					else                  rst_s1_p[gr_l0*8 + gr_l1] <= 1'b0;
				end
			end
		end
	endgenerate
	wire [NPHYS*4-1:0] radr_hi_bad;
	wire [63:0] va_hi_mask = (ADDR_W >= 64) ? 64'd0 : ({64{1'b1}} << ADDR_W);
	(* max_fanout = 12 *) reg [4:0] st;
	wire [3:0] unit;
	(* max_fanout = 12 *) wire [7:0] op;
	wire take_lsu_raw = !sa_lsu_ctl && x_valid && (unit == ATG_UNIT_LSU) && (st == IDLE) && (op != ATG_LSU_FENCE);
	wire [3:0] take_lsu_q;
	wire prep_lsu_raw = (st == PREP);
	wire prep_lsu_h0, prep_lsu_h1;
	wire [3:0] op_ctl_b, op_ctl_c;
	assign take_lsu_q = {4{take_lsu_raw}};
	assign prep_lsu_h0 = prep_lsu_raw;
	assign prep_lsu_h1 = prep_lsu_raw;
	assign op_ctl_b    = x_uop[ATG_UOP_OP + 4 +: 4];
	assign op_ctl_c    = x_uop[ATG_UOP_OP + 4 +: 4];
	(* keep = "true", dont_touch = "true" *)
	reg [NPHYS-1:0] idle_r, prep_r, prep2_r, prep3_r;
	reg [NPHYS-1:0] co_16_r, co_32_r;
	reg [1:0] cur_stage_r;
	reg at_valid_r;
	(* dont_touch = "true" *)
	reg [ADDR_W-3:0] at_addr_r;
	(* dont_touch = "true" *)
	reg [31:0] at_a_r, at_b_r;
	wire [ADDR_W-3:0] at_ad_w;
	wire [31:0] at_a_w, at_b_w;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] rimm_l [0:NPHYS-1];
	wire [DW-1:0] radr, rdat, rcmp, res, radr_hi, rdat_hi, x_adr_hi;
	reg rld64, rsd64, ra64, ratom64, ratomd64;
	reg [2:0] rm_r;
	reg [NPHYS-1:0] side_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NPHYS-1:0] r_is_b_rd_lo, r_is_b_rd_hi, r_is_h_rd_lo, r_is_h_rd_hi, r_is_uns_rd_lo, r_is_uns_rd_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [LB/16-1:0] r_is_b_wd0, r_is_b_wd1, r_is_h_wd0, r_is_h_wd1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [WPL-1:0] r_is_b_be, r_is_h_be;
	reg lsu_fault_r, lsu_fault_pulse_r, lsu_fault_wr_r;
	reg [7:0] lsu_fault_kind_r;
	reg [63:0] lsu_fault_addr_r;
	reg [WARP_W-1:0] lsu_fault_warp_r;
	(* dont_touch = "true" *)
	reg [NPHYS-1:0] pend, pend_a, pend_b, pend_be;
	(* keep = "true" *) reg [NPHYS-1:0] pend_clr, pend_at_ad, pend_at_a, pend_at_b;
	(* dont_touch = "true" *)
	reg [NPHYS-1:0] lhit, lhit_a, lhit_b, lhit_be;
	(* max_fanout = 12 *) reg [NPHYS-1:0] lanes, cur;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NPHYS-1:0] cur_p0, cur_p1, cur_ll0, cur_ll1, cur_ll2, cur_ll3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] st_idle_rep, st_wait_rep, st_areq_rep;
	(* max_fanout = 12 *) reg rwr, rst_w, ratom;
	(* max_fanout = 12 *) reg [3:0] rsub;
	reg [6:0] rrd;
	reg [WARP_W-1:0] rwarp;
	reg [GRP_W-1:0] rgrp;
	reg rlast;
	reg [SBE_W:0] rsbe;
	localparam LA_LO = LA_W / 2;
	localparam LA_HI = LA_W - LA_LO;
	(* shreg_extract = "no", max_fanout = 12 *) reg [LA_LO-1:0] cline_lo;
	(* shreg_extract = "no", max_fanout = 12 *) reg [LA_HI-1:0] cline_hi;
	(* dont_touch = "true" *)
	reg [LA_LO-1:0] dc_line_lo_r;
	(* dont_touch = "true" *)
	reg [LA_HI-1:0] dc_line_hi_r;
	wire [LA_W-1:0] cline = {cline_hi, cline_lo};
	wire [LA_W-1:0] dc_line_r = {dc_line_hi_r, dc_line_lo_r};
	wire [LINE_BYTES-1:0] cbe;
	wire [LB-1:0] cwd;
	wire [LB-1:0] cbe_unused_r;
	reg [LB-1:0] dc_rdata_r;
	reg dc_err_r;
	wire dc_rdata_we_raw = (st == WAIT) && dc_rsp_valid;
	wire [3:0] dc_rdata_we_g;
	wire [2*WPL-1:0] dc_rdata_we;
	wire dc_rsp_hit_ctl;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_lsu0, en_post_lsu1, en_post_lsu2, en_post_lsu3, en_post_lsu4, en_post_lsu5, en_post_lsu6, en_post_lsu7, en_post_lsu8, en_post_lsu9, en_post_lsu10, en_post_lsu11, en_post_lsu12, en_post_lsu13, en_post_lsu14, en_post_lsu15, en_post_lsu16, en_post_lsu17, en_post_lsu18, en_post_lsu19, en_post_lsu20, en_post_lsu21, en_post_lsu22, en_post_lsu23, en_post_lsu24, en_post_lsu25, en_post_lsu26, en_post_lsu27, en_post_lsu28, en_post_lsu29, en_post_lsu30, en_post_lsu31, en_post_lsu32, en_post_lsu33, en_post_lsu34, en_post_lsu35, en_post_lsu36, en_post_lsu37, en_post_lsu38, en_post_lsu39, en_post_lsu40, en_post_lsu41, en_post_lsu42;
	genvar grdw, grdg;
	generate
		for (grdg = 0; grdg < 4; grdg = grdg + 1) begin : g_dcrd_g
			assign dc_rdata_we_g[grdg] = dc_rdata_we_raw && en_post_lsu1[grdg];
		end
		for (grdw = 0; grdw < 2 * WPL; grdw = grdw + 1) begin : g_dcrd_we
			assign dc_rdata_we[grdw] = dc_rdata_we_g[(grdw * 4) / (2 * WPL)] && en_post_lsu0[grdw % 16];
		end
	endgenerate
	assign dc_rsp_hit_ctl = dc_rdata_we_raw && en_post_lsu1[4];
	integer grd;
	always @(posedge clk) begin
		for (grd = 0; grd < 2 * WPL; grd = grd + 1)
			if (dc_rdata_we[grd])
				dc_rdata_r[grd*16 +: 16] <= dc_rsp_rdata[grd*16 +: 16];
	end
	(* max_fanout = 12 *) reg [LW-1:0] ali;
	reg inv_q;

	assign unit = x_uop[ATG_UOP_UNIT +: 4];
	assign op = x_uop[ATG_UOP_OP +: 8];
	wire mine = !sa_lsu_ctl && x_valid && unit == ATG_UNIT_LSU;
	wire is_lw_op     = (op == ATG_LSU_LW) || (op == ATG_LSU_LD64);
	wire is_sw_op     = (op == ATG_LSU_SW) || (op == ATG_LSU_SD64);
	wire is_atomd64_op = (ENABLE_INT64_ATOMIC != 0) && ((op == ATG_LSU_ATOMD64) || (op == ATG_LSU_ATOMD64_A64));
	wire is_atom_op   = (op == ATG_LSU_ATOM) || (op == ATG_LSU_ATOM64) || is_atomd64_op;
	wire is_a64_op    = (ADDR_W > 32) && ((op == ATG_LSU_ATOM64) || (op == ATG_LSU_ATOMD64_A64) || ((is_lw_op || is_sw_op) && (x_uop[ATG_UOP_SUB +: 2] == 2'd2)));
	wire needs_pass2  = ((op == ATG_LSU_SD64) && is_a64_op) || (((op == ATG_LSU_ATOM64) || (op == ATG_LSU_ATOMD64_A64)) && (x_uop[ATG_UOP_SUB +: 4] == 4'd10));
	wire [2:0] rm_in  = x_uop[ATG_UOP_RM +: 3];
	wire is_b_in      = (ENABLE_STORAGE_8BIT != 0) && ((op == ATG_LSU_LW) || (op == ATG_LSU_SW)) && (rm_in[1:0] == 2'd0);
	wire is_h_in      = (ENABLE_STORAGE_16BIT != 0) && ((op == ATG_LSU_LW) || (op == ATG_LSU_SW)) && (rm_in[1:0] == 2'd1);
	wire is_uns_in    = rm_in[2];
	wire is_b_op      = (ENABLE_STORAGE_8BIT != 0) && !rld64 && !rsd64 && !ratom && (rm_r[1:0] == 2'd0);
	wire is_h_op      = (ENABLE_STORAGE_16BIT != 0) && !rld64 && !rsd64 && !ratom && (rm_r[1:0] == 2'd1);
	wire is_uns_op    = rm_r[2];
	wire take;
	wire [3:0] st_ldat_g, st_ldat1_g, st_ldat2_g;
	wire dc_rsp_valid_pend, dc_rsp_valid_pend_0, dc_rsp_valid_pend_1, dc_rsp_valid_pend_2, dc_rsp_valid_pend_3, dc_rsp_valid_pend_4, dc_rsp_valid_pend_5, dc_rsp_valid_pend_6, dc_rsp_valid_pend_7;
	wire st_idle_take_0, st_idle_take_1, st_idle_take_2, st_idle_take_3, st_idle_take_4, st_idle_take_5, st_idle_take_6, st_idle_take_7;
	wire areq_clr_0, areq_clr_1, areq_clr_2, areq_clr_3, areq_clr_4, areq_clr_5, areq_clr_6, areq_clr_7;
	wire idle_is_atom_0, idle_is_atom_1;
	wire [3:0] st_ldat1_g2 = {4{st == LINE_DAT1}} & en_post_lsu22[11:8];
	wire [3:0] st_ldat2_g2 = {4{st == LINE_DAT2}} & en_post_lsu38[15:12];
	wire [7:0] st_idle_take_g = {8{st == IDLE && take}} & en_post_lsu21[7:0];
	wire [7:0] st_idle_rimm_g = {8{st_idle_rep[2] && take}} & en_post_lsu38[11:4];
	localparam integer N_LL_GRP = (LA_W + 3) / 4;
	wire [N_LL_GRP-1:0] tk_ll_grp, tk_llc_grp, dc_ll_grp, dc_llc_grp, aq_ll_grp, aq_llc_grp;
	wire       dc_err_ce_g_en = (st == WAIT) && dc_rdata_we_raw;
	wire [3:0] dc_err_ce_g = {4{dc_err_ce_g_en}} & en_post_lsu22[3:0];
	wire [3:0] dc_err_in_g = {4{dc_rsp_error}} & en_post_lsu22[7:4];
	wire       dc_rw_ll    = st_wait_rep[0] && dc_rsp_valid;
	wire       dc_rw_llc   = st_wait_rep[1] && dc_rsp_valid;
	wire [3:0] dc_rvp_g    = {4{dc_rdata_we_raw}} & en_post_lsu22[15:12];
	wire [1:0] areq_clr_g  = {2{(st == AREQ && at_valid_r && at_ready)}} & en_post_lsu25[15:14];
	wire       areq_clr_ll_raw  = st_areq_rep[0] && at_valid_r && at_ready;
	wire       areq_clr_llc_raw = st_areq_rep[1] && at_valid_r && at_ready;
	genvar glg;
	generate
		for (glg = 0; glg < N_LL_GRP; glg = glg + 1) begin : g_ll_grp
			assign tk_ll_grp[glg]  = st_idle_rep[0] && take && en_post_lsu37[glg % 7];
			assign tk_llc_grp[glg] = st_idle_rep[1] && take && en_post_lsu39[glg % 7];
			assign dc_ll_grp[glg]  = dc_rw_ll  && en_post_lsu37[7 + (glg % 7)];
			assign dc_llc_grp[glg] = dc_rw_llc && en_post_lsu39[7 + (glg % 7)];
			assign aq_ll_grp[glg]  = areq_clr_ll_raw  && en_post_lsu40[glg % 7];
			assign aq_llc_grp[glg] = areq_clr_llc_raw && en_post_lsu40[7 + (glg % 7)];
		end
	endgenerate
	assign st_ldat_g           = {4{st == LINE_DAT}}  & en_post_lsu20[3:0];
	assign st_ldat1_g          = {4{st == LINE_DAT1}} & en_post_lsu20[7:4];
	assign st_ldat2_g          = {4{st == LINE_DAT2}} & en_post_lsu20[11:8];
	assign take                = mine && st == IDLE && op != ATG_LSU_FENCE;
	assign dc_rsp_valid_pend   = dc_rdata_we_raw && en_post_lsu1[5];
	assign dc_rsp_valid_pend_0 = dc_rvp_g[0] && en_post_lsu1[5];
	assign dc_rsp_valid_pend_1 = dc_rvp_g[0] && en_post_lsu1[6];
	assign dc_rsp_valid_pend_2 = dc_rvp_g[1] && en_post_lsu1[7];
	assign dc_rsp_valid_pend_3 = dc_rvp_g[1] && en_post_lsu1[8];
	assign dc_rsp_valid_pend_4 = dc_rvp_g[2] && en_post_lsu1[9];
	assign dc_rsp_valid_pend_5 = dc_rvp_g[2] && en_post_lsu1[10];
	assign dc_rsp_valid_pend_6 = dc_rvp_g[3] && en_post_lsu1[11];
	assign dc_rsp_valid_pend_7 = dc_rvp_g[3] && en_post_lsu26[14];
	assign st_idle_take_0      = st_idle_take_g[0] && en_post_lsu4[0];
	assign st_idle_take_1      = st_idle_take_g[0] && en_post_lsu4[1];
	assign st_idle_take_2      = st_idle_take_g[4] && en_post_lsu4[2];
	assign st_idle_take_3      = st_idle_take_g[4] && en_post_lsu4[3];
	assign st_idle_take_4      = st_idle_take_g[5] && en_post_lsu4[4];
	assign st_idle_take_5      = st_idle_take_g[5] && en_post_lsu4[5];
	assign st_idle_take_6      = st_idle_take_g[6] && en_post_lsu4[14];
	assign st_idle_take_7      = st_idle_take_g[6] && en_post_lsu4[15];
	assign areq_clr_0          = areq_clr_g[0] && en_post_lsu4[6];
	assign areq_clr_1          = areq_clr_g[0] && en_post_lsu4[7];
	assign areq_clr_2          = areq_clr_g[0] && en_post_lsu4[8];
	assign areq_clr_3          = areq_clr_g[0] && en_post_lsu4[9];
	assign areq_clr_4          = areq_clr_g[1] && en_post_lsu4[10];
	assign areq_clr_5          = areq_clr_g[1] && en_post_lsu4[11];
	assign areq_clr_6          = areq_clr_g[1] && en_post_lsu26[15];
	assign areq_clr_7          = areq_clr_g[1] && en_post_lsu27[14];
	assign idle_is_atom_0      = is_atom_op && en_post_lsu4[12];
	assign idle_is_atom_1      = is_atom_op && en_post_lsu4[13];
	(* max_fanout = 12 *) wire [31:0] imm = x_uop[ATG_UOP_IMM +: 32];
	/* Helper & killed lanes (§5.12):
	 * - wb_mask (lanes): EXEC for lw/ld.64 and sw.x, side_mask otherwise.
	 * - amask (MC/D$ pending requests): EXEC for lw.x, ld.64.x and sw.x (the
	 *   uop's sub[0]), side_mask for all other loads, stores and atomics, so a
	 *   helper or killed lane of a plain load makes no access, cannot fault and
	 *   receives 0.  With GHCI_MINOR 0 a plain load has no .x form, and every
	 *   lane in EXEC makes it like a live lane. */
	wire use_exec_wb_raw  = (({op_ctl_b, op[3:0]} == ATG_LSU_LW) || ({op_ctl_b, op[3:0]} == ATG_LSU_LD64)) ||
	                        (({op_ctl_b, op[3:0]} == ATG_LSU_SW) && x_uop[ATG_UOP_SUB]);
	wire use_exec_req_raw = ((({op_ctl_b, op[3:0]} == ATG_LSU_SW) || ({op_ctl_b, op[3:0]} == ATG_LSU_LW) ||
	                         ({op_ctl_b, op[3:0]} == ATG_LSU_LD64)) && x_uop[ATG_UOP_SUB]) ||
	                        ((GHCI_MINOR == 0) && (({op_ctl_b, op[3:0]} == ATG_LSU_LW) ||
	                                               ({op_ctl_b, op[3:0]} == ATG_LSU_LD64)));
	wire [3:0] use_exec_g = {4{use_exec_req_raw}} & en_post_lsu38[3:0];
	wire [NPHYS-1:0] wb_mask = use_exec_wb_raw ? x_mask[NPHYS-1:0] : x_mask[2*NPHYS-1:NPHYS];
	(* keep = "true" *) wire [NPHYS-1:0] amask;
	localparam integer N_AM_S = (NPHYS + 1) / 2;
	genvar gam;
	generate
		for (gam = 0; gam < N_AM_S; gam = gam + 1) begin : g_am_s
			localparam integer B_LO = gam * 2;
			localparam integer W_AM = (B_LO + 2 <= NPHYS) ? 2 : (NPHYS - B_LO);
			assign amask[B_LO +: W_AM] = use_exec_g[gam & 3] ? x_mask[B_LO +: W_AM] : x_mask[NPHYS + B_LO +: W_AM];
		end
	endgenerate
	wire [NPHYS-1:0] amask_pa0 = amask & {NPHYS{en_post_lsu33[0]}};
	wire [NPHYS-1:0] amask_pa1 = amask & {NPHYS{en_post_lsu33[1]}};
	wire [NPHYS-1:0] amask_pb0 = amask & {NPHYS{en_post_lsu33[2]}};
	wire [NPHYS-1:0] amask_pb1 = amask & {NPHYS{en_post_lsu33[3]}};
	wire [NPHYS-1:0] amask_l   = amask & {NPHYS{en_post_lsu33[4]}};
	wire [NPHYS-1:0] amask_ll0 = amask & {NPHYS{en_post_lsu33[5]}};
	wire [NPHYS-1:0] amask_ll1 = amask & {NPHYS{en_post_lsu33[6]}};
	wire [NPHYS-1:0] amask_ll2 = amask & {NPHYS{en_post_lsu33[7]}};
	wire [NPHYS-1:0] amask_ll3 = amask & {NPHYS{en_post_lsu33[8]}};
	wire [NPHYS-1:0] amask_llc0 = amask & {NPHYS{en_post_lsu33[9]}};
	wire [NPHYS-1:0] amask_llc1 = amask & {NPHYS{en_post_lsu33[10]}};
	wire [NPHYS-1:0] amask_llc2 = amask & {NPHYS{en_post_lsu33[11]}};
	wire [NPHYS-1:0] amask_llc3 = amask & {NPHYS{en_post_lsu33[12]}};
	assign x_ready = ((st == IDLE) || (st == PASS2)) && !rst_s1_p[127];

	/* The first pending lane and the lanes in its line. */
	wire [NPHYS-1:0] pend_rev, pend_clr_rev;
	genvar gpr;
	generate
		for (gpr = 0; gpr < NPHYS; gpr = gpr + 1) begin : g_pend_rev
			assign pend_rev[gpr]     = pend[NPHYS - 1 - gpr];
			assign pend_clr_rev[gpr] = pend_clr[NPHYS - 1 - gpr];
		end
	endgenerate
	wire [LW-1:0] pend_rev_n, pend_clr_rev_n;
	wire pend_nz, pend_clr_nz;
	am_msb #(.W(NPHYS), .SW(LW)) u_lsu_lead     (.a(pend_rev),     .n(pend_rev_n),     .nz(pend_nz));
	am_msb #(.W(NPHYS), .SW(LW)) u_lsu_lead_clr (.a(pend_clr_rev), .n(pend_clr_rev_n), .nz(pend_clr_nz));
	(* max_fanout = 12 *) wire [LW:0] lead     = pend_nz     ? {1'b0, ~pend_rev_n}     : NPHYS[LW:0];
	(* max_fanout = 12 *) wire [LW:0] lead_clr = pend_clr_nz ? {1'b0, ~pend_clr_rev_n} : NPHYS[LW:0];
	wire [NPHYS-1:0] inl = pend & lhit;
	wire [NPHYS-1:0] line_eq;
	wire [NPHYS*64-1:0] radr64;
	genvar ge, gpl;
	generate
		for (ge = 0; ge < NPHYS; ge = ge + 1) begin : g_radr64
			assign radr64[ge*64 +: 64] = {radr_hi[ge*32 +: 32], radr[ge*32 +: 32]};
		end
	endgenerate
	localparam integer LL_Q0 = LA_W / 4;
	localparam integer LL_Q1 = LA_W / 4;
	localparam integer LL_Q2 = LA_W / 4;
	localparam integer LL_Q3 = LA_W - (LL_Q0 + LL_Q1 + LL_Q2);
	localparam integer N_LL = LA_W;
	wire [LA_W-1:0] lline;
	wire [N_LL_GRP-1:0] sa_lsu_ll_grp;
	genvar glg_sa;
	generate
		for (glg_sa = 0; glg_sa < N_LL_GRP; glg_sa = glg_sa + 1) begin : g_ll_sa_grp
			assign sa_lsu_ll_grp[glg_sa] = sa_lsu_l1[(glg_sa < 6) ? 2 : 3] && en_post_lsu_sa1[1 + (glg_sa % 8)];
		end
	endgenerate
	wire [N_LL-1:0] unused_ll_nz_vec;
	genvar gll;
	generate
		for (gll = 0; gll < N_LL; gll = gll + 1) begin : g_ll_sl
			reg [NPHYS-1:0] pend_ll_r, pend_ll_clr_r;
			wire [NPHYS-1:0] pend_ll_rev;
			wire [LW-1:0] pend_ll_n_w;
			wire pend_ll_nz_w;
			wire tk_ll   = tk_ll_grp[gll / 4]  && ((gll < 16) ? en_post_lsu6[gll % 16]      : en_post_lsu34[gll % 16]);
			wire dc_ll   = dc_ll_grp[gll / 4]  && ((gll < 16) ? en_post_lsu7[gll % 16]      : en_post_lsu35[gll % 16]);
			wire aq_ll   = aq_ll_grp[gll / 4]  && ((gll < 16) ? en_post_lsu8[gll % 16]      : en_post_lsu36[gll % 16]);
			wire tk_llc  = tk_llc_grp[gll / 4] && ((gll < 16) ? en_post_lsu28[gll % 16]     : en_post_lsu25[gll % 16]);
			wire dc_llc  = dc_llc_grp[gll / 4] && ((gll < 16) ? en_post_lsu29[gll % 16]     : en_post_lsu26[gll % 16]);
			wire aq_llc  = aq_llc_grp[gll / 4] && ((gll < 16) ? en_post_lsu27[gll % 16]     : en_post_lsu23[gll % 16]);
			wire [NPHYS-1:0] am_ll_s  = (gll < 7) ? amask_ll0  : (gll < 14) ? amask_ll1  : (gll < 21) ? amask_ll2  : amask_ll3;
			wire [NPHYS-1:0] am_llc_s = (gll < 7) ? amask_llc0 : (gll < 14) ? amask_llc1 : (gll < 21) ? amask_llc2 : amask_llc3;
			wire [NPHYS-1:0] cur_ll_s = (gll < 7) ? cur_ll0 : (gll < 14) ? cur_ll1 : (gll < 21) ? cur_ll2 : cur_ll3;
			wire sa_ll_g  = sa_lsu_ll_grp[gll / 4];
			wire sa_ll_a  = sa_ll_g && ((gll < 16) ? en_post_lsu_sa2[gll & 15] : en_post_lsu_sa3[gll & 15]);
			wire sa_ll_b  = sa_ll_g && ((gll < 16) ? en_post_lsu_sa3[gll & 15] : en_post_lsu_sa4[gll & 15]);
			always @(posedge clk or posedge rst_s1_p[gll]) begin
				if (rst_s1_p[gll]) begin
					pend_ll_r <= {NPHYS{1'b0}};
				end else if (sa_ll_a) begin
					pend_ll_r <= {NPHYS{1'b0}};
				end else begin
					if (tk_ll)
						pend_ll_r <= am_ll_s;
					else if (dc_ll)
						pend_ll_r <= pend_ll_r & ~cur_ll_s;
					else if (aq_ll)
						pend_ll_r <= pend_ll_r & ~prio_1h_clr(pend_ll_clr_r);
				end
			end
			always @(posedge clk or posedge rst_s1_p[gll]) begin
				if (rst_s1_p[gll]) begin
					pend_ll_clr_r <= {NPHYS{1'b0}};
				end else if (sa_ll_b) begin
					pend_ll_clr_r <= {NPHYS{1'b0}};
				end else begin
					if (tk_llc)
						pend_ll_clr_r <= am_llc_s;
					else if (dc_llc)
						pend_ll_clr_r <= pend_ll_clr_r & ~cur_ll_s;
					else if (aq_llc)
						pend_ll_clr_r <= pend_ll_clr_r & ~prio_1h_clr(pend_ll_clr_r);
				end
			end
			for (gpl = 0; gpl < NPHYS; gpl = gpl + 1) begin : g_rev_sl
				assign pend_ll_rev[gpl] = pend_ll_r[NPHYS - 1 - gpl];
			end
			am_msb #(.W(NPHYS), .SW(LW)) u_lsu_ll_sl (.a(pend_ll_rev), .n(pend_ll_n_w), .nz(pend_ll_nz_w));
			wire [LW-1:0] lead_ll_s = ~pend_ll_n_w;
			assign lline[gll] = radr64[lead_ll_s*64 + LINE_SHIFT + gll];
			assign unused_ll_nz_vec[gll] = pend_ll_nz_w;
		end
	endgenerate
	wire unused_ll_nz = &{1'b0, unused_ll_nz_vec};

	/* The next atomic lane. */
	wire [LW:0] anext = lead;

	/* The lanes' addresses: registered radr + rimm in PREP (avoids opd+adder in IDLE). */
	localparam N_LEQ = (LA_W + 2) / 3;
	wire [DW-1:0] x_adr;
	wire [NPHYS*WW-1:0] rwo_wr_a_bus, rwo_wr_b_bus, rwo_wr_be_bus;
	wire [NPHYS*2-1:0] rbo_wr_bus;

	wire at_err_l [0:NPHYS-1];
	genvar gop_l;
	generate
	for (gop_l = 0; gop_l < NPHYS; gop_l = gop_l + 1) begin : g_buf_opl
		assign at_err_l[gop_l] = at_error && en_post_lsu26[gop_l & 15];
	end
	endgenerate

	genvar la, gh, gleq, gl;
	generate
		for (la = 0; la < NPHYS; la = la + 1) begin : g_adr
			wire at_we_la_lo = (st == AWAIT) && at_rsp_valid && (ali == la[LW-1:0]) && en_post_lsu23[la & 15];
			wire at_we_la_hi = (st == AWAIT) && at_rsp_valid && (ali == la[LW-1:0]) && en_post_lsu23[(8 + la) & 15];
			wire co_lo;
			wire rimm_ce_g    = st_idle_rimm_g[la & 7];
			wire rimm_ce_b0   = rimm_ce_g && en_post_lsu9[la & 15];
			wire rimm_ce_b1   = rimm_ce_g && en_post_lsu9[(8 + la) & 15];
			wire rimm_ce_b2   = rimm_ce_g && en_post_lsu10[la & 15];
			wire rimm_ce_b3   = rimm_ce_g && en_post_lsu10[(8 + la) & 15];
			wire rimm_atom_g  = (la < (NPHYS / 2)) ? idle_is_atom_0 : idle_is_atom_1;
			wire rimm_atom_lo = rimm_atom_g && en_post_lsu11[la & 15];
			wire rimm_atom_hi = rimm_atom_g && en_post_lsu11[(8 + la) & 15];
			always @(posedge clk or posedge rst_s1_p[28 + la*2]) begin
				if (rst_s1_p[28 + la*2]) begin
					rimm_l[la][15:0] <= 16'd0;
				end else begin
					if (rimm_ce_b0) rimm_l[la][7:0]   <= rimm_atom_lo ? 8'd0 : imm[7:0];
					if (rimm_ce_b1) rimm_l[la][15:8]  <= rimm_atom_lo ? 8'd0 : imm[15:8];
				end
			end
			always @(posedge clk or posedge rst_s1_p[28 + la*2 + 1]) begin
				if (rst_s1_p[28 + la*2 + 1]) begin
					rimm_l[la][31:16] <= 16'd0;
				end else begin
					if (rimm_ce_b2) rimm_l[la][23:16] <= rimm_atom_hi ? 8'd0 : imm[23:16];
					if (rimm_ce_b3) rimm_l[la][31:24] <= rimm_atom_hi ? 8'd0 : imm[31:24];
				end
			end
			wire [15:0] x_adr_lo_w, x_adr_hi32_w, x_adr_64_lo_w;
			wire co_16_w, co_32_w, co_48_w;
			am_add #(.W(16)) u_adr_lo (.a(radr[la*32 +: 16]), .b(rimm_l[la][15:0]),
				.ci(1'b0), .s(x_adr_lo_w), .co(co_16_w));
			am_add #(.W(16)) u_adr_hi (.a(radr[la*32 + 16 +: 16]), .b(rimm_l[la][31:16]),
				.ci(co_16_r[la]), .s(x_adr_hi32_w), .co(co_32_w));
			wire rimm_sign = rimm_l[la][31];
			wire [7:0] x_adr_64_b0_w, x_adr_64_b1_0_w, x_adr_64_b1_1_w;
			wire co_40_w, co_48_0_w, co_48_1_w;
			am_add #(.W(8)) u_adr_hi64_b0  (.a(rcmp[la*32 +: 8]),     .b({8{rimm_sign}}), .ci(co_32_r[la]), .s(x_adr_64_b0_w),   .co(co_40_w));
			am_add #(.W(8)) u_adr_hi64_b10 (.a(rcmp[la*32 + 8 +: 8]), .b({8{rimm_sign}}), .ci(1'b0),        .s(x_adr_64_b1_0_w), .co(co_48_0_w));
			am_add #(.W(8)) u_adr_hi64_b11 (.a(rcmp[la*32 + 8 +: 8]), .b({8{rimm_sign}}), .ci(1'b1),        .s(x_adr_64_b1_1_w), .co(co_48_1_w));
			assign x_adr_64_lo_w = {co_40_w ? x_adr_64_b1_1_w : x_adr_64_b1_0_w, x_adr_64_b0_w};
			assign co_48_w       = co_40_w ? co_48_1_w : co_48_0_w;
			wire x_adr_64_top_nz = (rcmp[la*32 + 16 +: 16] != {16{rimm_sign}}) || (co_48_w != rimm_sign);
			assign x_adr[la*32 +: 32] = {x_adr_hi32_w, x_adr_lo_w};
			assign x_adr_hi[la*32 +: 32] = {{16{x_adr_64_top_nz}}, x_adr_64_lo_w};
			always @(posedge clk or posedge rst_s1_p[44 + (la / 4)]) begin
				if (rst_s1_p[44 + (la / 4)]) begin
					co_16_r[la] <= 1'b0;
					co_32_r[la] <= 1'b0;
				end else begin
					if (prep_r[la])  co_16_r[la] <= co_16_w;
					if (prep2_r[la]) co_32_r[la] <= co_32_w;
				end
			end
			(* keep = "true" *) wire [N_LEQ-1:0] leq_g;
			for (gleq = 0; gleq < N_LEQ; gleq = gleq + 1) begin : g_leq
				localparam LB_B = gleq * 3;
				localparam LW_C = (LB_B + 3 <= LA_W) ? 3 : (LA_W - LB_B);
				assign leq_g[gleq] = (radr64[la*64 + LINE_SHIFT + LB_B +: LW_C] == cline[LB_B +: LW_C]);
			end
			(* keep = "true" *) wire leq_lo = &leq_g[N_LEQ/2-1:0];
			(* keep = "true" *) wire leq_hi = &leq_g[N_LEQ-1:N_LEQ/2];
			assign line_eq[la] = leq_lo && leq_hi;

			wire take_lsu_h = take_lsu_q[(la * 4) / NPHYS];
			wire prep_lsu_h = (la < NPHYS/2) ? prep_lsu_h0 : prep_lsu_h1;
			wire prep_wo, prep_adr_h, prep2_adr_h, prep3_adr_h, take_byte_l;
			assign take_byte_l = idle_r[la];
			assign prep_wo     = prep_r[la];
			assign prep_adr_h  = prep_r[la];
			assign prep2_adr_h = prep2_r[la];
			assign prep3_adr_h = prep3_r[la];
			(* dont_touch = "true" *)
			reg [WW-1:0] rwo_rd_0, rwo_rd_1, rwo_rd_2, rwo_rd_3, rwo_wr_a, rwo_wr_b, rwo_wr_be;
			(* dont_touch = "true" *)
			reg [1:0] rbo_rd, rbo_wr;
			wire prep_wo_0 = prep_wo && en_post_lsu1[12];
			wire prep_wo_1 = prep_wo && en_post_lsu1[13];
			always @(posedge clk) begin
				if (prep_wo_0) begin
					rwo_rd_0  <= x_adr[la*32 + 2 +: WW];
					rwo_rd_1  <= x_adr[la*32 + 2 +: WW];
					rwo_rd_2  <= x_adr[la*32 + 2 +: WW];
					rwo_rd_3  <= x_adr[la*32 + 2 +: WW];
					rbo_rd    <= x_adr[la*32 +: 2];
				end
				if (prep_wo_1) begin
					rwo_wr_a  <= x_adr[la*32 + 2 +: WW];
					rwo_wr_b  <= x_adr[la*32 + 2 +: WW];
					rwo_wr_be <= x_adr[la*32 + 2 +: WW];
					rbo_wr    <= x_adr[la*32 +: 2];
				end
			end
			assign rwo_wr_a_bus[la*WW +: WW]  = rwo_wr_a;
			assign rwo_wr_b_bus[la*WW +: WW]  = rwo_wr_b;
			assign rwo_wr_be_bus[la*WW +: WW] = rwo_wr_be;
			assign rbo_wr_bus[la*2 +: 2]      = rbo_wr;

			wire [31:0] rsel_word;
			wire [7:0] rsel_b8 = (rbo_rd == 2'd0) ? rsel_word[7:0] :
			                     (rbo_rd == 2'd1) ? rsel_word[15:8] :
			                     (rbo_rd == 2'd2) ? rsel_word[23:16] : rsel_word[31:24];
			wire [15:0] rsel_h16 = rbo_rd[1] ? rsel_word[31:16] : rsel_word[15:0];
			wire rsel_b8_s  = r_is_uns_rd_lo[la] ? 1'b0 : rsel_b8[7];
			wire rsel_h16_s = r_is_uns_rd_hi[la] ? 1'b0 : rsel_h16[15];
			wire [31:0] rsel_ext;
			assign rsel_ext[7:0]   = r_is_b_rd_lo[la] ? rsel_b8         : r_is_h_rd_lo[la] ? rsel_h16[7:0]   : rsel_word[7:0];
			assign rsel_ext[15:8]  = r_is_b_rd_lo[la] ? {8{rsel_b8_s}}  : r_is_h_rd_lo[la] ? rsel_h16[15:8]  : rsel_word[15:8];
			assign rsel_ext[23:16] = r_is_b_rd_hi[la] ? {8{rsel_b8_s}}  : r_is_h_rd_hi[la] ? {8{rsel_h16_s}} : rsel_word[23:16];
			assign rsel_ext[31:24] = r_is_b_rd_hi[la] ? {8{rsel_b8_s}}  : r_is_h_rd_hi[la] ? {8{rsel_h16_s}} : rsel_word[31:24];

			wire at_err_la0, at_err_la1;
			assign at_err_la0 = at_err_l[la] && en_post_lsu27[la & 15];
			assign at_err_la1 = at_err_l[la] && en_post_lsu27[8 + (la & 7)];

			for (gh = 0; gh < 4; gh = gh + 1) begin : g_lsu_half
				wire [WW-1:0] rwo_rd_h = (gh == 0) ? rwo_rd_0 :
				                         (gh == 1) ? rwo_rd_1 :
				                         (gh == 2) ? rwo_rd_2 : rwo_rd_3;
				reg [7:0] rsel_h, rsel_hi_h;
				integer rwi;
				always @(*) begin
					rsel_h = dc_rdata_r[gh*8 +: 8];
					rsel_hi_h = dc_rdata_r[32 + gh*8 +: 8];
					for (rwi = 1; rwi < WPL; rwi = rwi + 1)
						if (rwo_rd_h == rwi[WW-1:0]) begin
							rsel_h = dc_rdata_r[rwi*32 + gh*8 +: 8];
							rsel_hi_h = dc_rdata_r[(rwi | 1)*32 + gh*8 +: 8];
						end
				end
				assign rsel_word[gh*8 +: 8] = rsel_h;
				wire [7:0] rsel_h_ext = rsel_ext[gh*8 +: 8];
				(* shreg_extract = "no" *) reg [7:0] radr_h, rdat_h, rcmp_h, res_h, radr_hi_h, rdat_hi_h;
				reg radr_hi_bad_h;
				wire dc_we_h_raw = (st == WAIT_MUX) && cur[la];
				wire dc_we_h, dc_err_h;
				wire at_we_h_lo = ((gh < 2) ? at_we_la_lo : at_we_la_hi) && en_post_lsu24[(la & 7) * 2 + (gh % 2)];
				wire at_we_h_hi = ((gh < 2) ? at_we_la_lo : at_we_la_hi) && en_post_lsu41[(la & 7) * 2 + (gh % 2)];
				wire at_err_h   = ((gh < 2) ? at_err_la0  : at_err_la1)  && en_post_lsu29[10 + gh];
				wire take_radr_h, take_rdat_h, take_rcmp_h, take_res_h, prep_adr_s;
				(* shreg_extract = "no", keep = "true" *) reg dc_err_lh_r;
				wire dc_err_ce_lh = dc_err_ce_g[(la / 2) & 3] && en_post_lsu5[8 + (la % 4)*2 + (gh / 2)];
				wire dc_err_in_lh = dc_err_in_g[(la / 2) & 3] && en_post_lsu5[la & 15];
				always @(posedge clk or posedge rst_s1_p[46 + (la / 4)]) begin
					if (rst_s1_p[46 + (la / 4)])
						dc_err_lh_r <= 1'b0;
					else if (dc_err_ce_lh)
						dc_err_lh_r <= dc_err_in_lh;
				end
				wire take_byte_g   = take_byte_l && en_post_lsu1[14 + (gh / 2)];
				wire prep_adr_g    = ((gh < 2) ? prep_adr_h : prep2_adr_h) && en_post_lsu3[14 + (gh / 2)];
				wire prep_adr64_g  = prep3_adr_h && en_post_lsu4[14 + (gh / 2)];
				wire take_radr_h_lo = take_byte_g && en_post_lsu2[gh * 2 + 0];
				wire take_radr_h_hi = take_byte_g && en_post_lsu42[gh * 2 + 0];
				assign take_rdat_h    = take_byte_g && en_post_lsu2[gh * 2 + 1];
				assign take_rcmp_h    = take_byte_g && en_post_lsu2[8 + gh * 2 + 0];
				wire take_res_h_lo  = take_byte_g && en_post_lsu2[8 + gh * 2 + 1];
				wire take_res_h_hi  = take_byte_g && en_post_lsu42[gh * 2 + 1];
				wire prep_adr_s_lo  = prep_adr_g  && en_post_lsu3[4 + gh];
				wire prep_adr_s_hi  = prep_adr_g  && en_post_lsu42[8 + gh];
				wire dc_we_h_lo     = dc_we_h_raw && en_post_lsu3[8 + gh];
				wire dc_we_h_hi     = dc_we_h_raw && en_post_lsu42[12 + gh];
				assign take_radr_h = take_radr_h_lo;
				assign take_res_h  = take_res_h_lo;
				assign prep_adr_s  = prep_adr64_g && en_post_lsu4[8 + gh];
				assign dc_we_h     = dc_we_h_lo;
				assign dc_err_h    = dc_err_lh_r;
				always @(posedge clk) begin
					if (take_radr_h_lo)
						radr_h[3:0] <= x_a[la*32 + gh*8 +: 4];
					else if (prep_adr_s_lo)
						radr_h[3:0] <= x_adr[la*32 + gh*8 +: 4];
					if (take_radr_h_hi)
						radr_h[7:4] <= x_a[la*32 + gh*8 + 4 +: 4];
					else if (prep_adr_s_hi)
						radr_h[7:4] <= x_adr[la*32 + gh*8 + 4 +: 4];
					if (take_rdat_h)
						rdat_h <= x_b[la*32 + gh*8 +: 8];
					if (take_rcmp_h) begin
						rcmp_h <= x_c[la*32 + gh*8 +: 8];
						rdat_hi_h <= (op == ATG_LSU_SD64 && !is_a64_op) ? x_c[la*32 + gh*8 +: 8] : 8'd0;
					end else if ((st == PASS2) && x_valid) begin
						rdat_hi_h <= x_a[la*32 + gh*8 +: 8];
					end else if (dc_we_h && rld64) begin
						rdat_hi_h <= dc_err_h ? 8'd0 : rsel_hi_h;
					end
					if (take_radr_h) begin
						radr_hi_h <= 8'd0;
						radr_hi_bad_h <= 1'b0;
					end else if (prep_adr_s) begin
						radr_hi_h <= ra64 ? x_adr_hi[la*32 + gh*8 +: 8] : 8'd0;
						radr_hi_bad_h <= (ADDR_W < 64 && ADDR_W >= 32) ? (ra64 && ((x_adr_hi[la*32 + gh*8 +: 8] & va_hi_mask[32 + gh*8 +: 8]) != 8'd0)) : 1'b0;
					end
					if (take_res_h_lo) begin
						res_h[3:0] <= 4'd0;
					end else if (dc_we_h_lo) begin
						res_h[3:0] <= dc_err_h ? 4'd0 : rsel_h_ext[3:0];
					end else if (at_we_h_lo) begin
						res_h[3:0] <= at_err_h ? 4'd0 : at_old[gh*8 +: 4];
					end
					if (take_res_h_hi) begin
						res_h[7:4] <= 4'd0;
					end else if (dc_we_h_hi) begin
						res_h[7:4] <= dc_err_h ? 4'd0 : rsel_h_ext[7:4];
					end else if (at_we_h_hi) begin
						res_h[7:4] <= at_err_h ? 4'd0 : at_old[gh*8 + 4 +: 4];
					end
				end
				assign radr[la*32 + gh*8 +: 8] = radr_h;
				assign rdat[la*32 + gh*8 +: 8] = rdat_h;
				assign rcmp[la*32 + gh*8 +: 8] = rcmp_h;
				assign res[la*32 + gh*8 +: 8]  = res_h;
				assign radr_hi[la*32 + gh*8 +: 8] = radr_hi_h;
				assign radr_hi_bad[la*4 + gh] = radr_hi_bad_h;
				assign rdat_hi[la*32 + gh*8 +: 8] = rdat_hi_h;
			end
		end
		for (la = 0; la < LB / 16; la = la + 1) begin : g_cwd_sl
			localparam W_IDX = la / 2;
			localparam H_IDX = la % 2;
			localparam [1:0] B0_IDX = (H_IDX == 0) ? 2'd0 : 2'd2;
			localparam [1:0] B1_IDX = (H_IDX == 0) ? 2'd1 : 2'd3;
			wire [DW-1:0] wdat_w = (rsd64 && ((W_IDX % 2) != 0)) ? rdat_hi : rdat;
			wire is_b_sl0 = r_is_b_wd0[la];
			wire is_h_sl0 = r_is_h_wd0[la];
			wire is_b_sl1 = r_is_b_wd1[la];
			wire is_h_sl1 = r_is_h_wd1[la];
			wire [NPHYS-1:0] hit_raw_0, hit_raw_1;
			for (gl = 0; gl < NPHYS; gl = gl + 1) begin : g_sl_hit
				wire [WW-1:0] wo_g = (H_IDX == 0) ? rwo_wr_a_bus[gl*WW +: WW] : rwo_wr_b_bus[gl*WW +: WW];
				wire [1:0] bo_g = rbo_wr_bus[gl*2 +: 2];
				wire lh_g = (H_IDX == 0) ? lhit_a[gl] : lhit_b[gl];
				wire pd_g = (H_IDX == 0) ? pend_a[gl] : pend_b[gl];
				wire w_hit_g = pd_g && lh_g && (rsd64 ? (wo_g[WW-1:1] == W_IDX[WW-1:1]) : (wo_g == W_IDX[WW-1:0]));
				assign hit_raw_0[gl] = w_hit_g && (is_b_sl0 ? (bo_g == B0_IDX) : is_h_sl0 ? (bo_g[1] == B0_IDX[1]) : 1'b1);
				assign hit_raw_1[gl] = w_hit_g && (is_b_sl1 ? (bo_g == B1_IDX) : is_h_sl1 ? (bo_g[1] == B1_IDX[1]) : 1'b1);
			end
			(* shreg_extract = "no", dont_touch = "true" *)
			reg [NPHYS-1:0] sl_hit_0_r, sl_hit_1_r;
			wire sl_hit_we_0, sl_hit_we_1;
			assign sl_hit_we_0 = st_ldat_g[(la / 4) % 4] && en_post_lsu12[la % 16];
			assign sl_hit_we_1 = st_ldat_g[(la / 4) % 4] && en_post_lsu13[la % 16];
			always @(posedge clk) begin
				if (sl_hit_we_0)
					sl_hit_0_r <= hit_raw_0;
				if (sl_hit_we_1)
					sl_hit_1_r <= hit_raw_1;
			end
			localparam integer NG_CWD = (NPHYS >= 4) ? (NPHYS / 4) : 1;
			wire [NG_CWD-1:0] grp_any_0, grp_any_1;
			wire [NG_CWD-1:0] grp_win_0, grp_win_1;
			wire [NG_CWD*8-1:0] grp_dat_0, grp_dat_1;
			genvar ggc;
			for (ggc = 0; ggc < NG_CWD; ggc = ggc + 1) begin : g_cwd_grp
				if (NPHYS >= 4) begin : g_4
					localparam integer B = ggc * 4;
					wire [3:0] h_vec0 = sl_hit_0_r[B +: 4];
					wire [3:0] h_vec1 = sl_hit_1_r[B +: 4];
					wire [3:0] oh_0 = {
						h_vec0[3],
						!h_vec0[3] && h_vec0[2],
						!h_vec0[3] && !h_vec0[2] && h_vec0[1],
						!h_vec0[3] && !h_vec0[2] && !h_vec0[1]
					};
					wire [3:0] oh_1 = {
						h_vec1[3],
						!h_vec1[3] && h_vec1[2],
						!h_vec1[3] && !h_vec1[2] && h_vec1[1],
						!h_vec1[3] && !h_vec1[2] && !h_vec1[1]
					};
					wire [7:0] wd0_l3 = (is_b_sl0 || is_h_sl0) ? rdat[(B+3)*32 +: 8] : wdat_w[(B+3)*32 + H_IDX*16 +: 8];
					wire [7:0] wd0_l2 = (is_b_sl0 || is_h_sl0) ? rdat[(B+2)*32 +: 8] : wdat_w[(B+2)*32 + H_IDX*16 +: 8];
					wire [7:0] wd0_l1 = (is_b_sl0 || is_h_sl0) ? rdat[(B+1)*32 +: 8] : wdat_w[(B+1)*32 + H_IDX*16 +: 8];
					wire [7:0] wd0_l0 = (is_b_sl0 || is_h_sl0) ? rdat[(B+0)*32 +: 8] : wdat_w[(B+0)*32 + H_IDX*16 +: 8];
					wire [7:0] wd1_l3 = is_b_sl1 ? rdat[(B+3)*32 +: 8] : is_h_sl1 ? rdat[(B+3)*32 + 8 +: 8] : wdat_w[(B+3)*32 + H_IDX*16 + 8 +: 8];
					wire [7:0] wd1_l2 = is_b_sl1 ? rdat[(B+2)*32 +: 8] : is_h_sl1 ? rdat[(B+2)*32 + 8 +: 8] : wdat_w[(B+2)*32 + H_IDX*16 + 8 +: 8];
					wire [7:0] wd1_l1 = is_b_sl1 ? rdat[(B+1)*32 +: 8] : is_h_sl1 ? rdat[(B+1)*32 + 8 +: 8] : wdat_w[(B+1)*32 + H_IDX*16 + 8 +: 8];
					wire [7:0] wd1_l0 = is_b_sl1 ? rdat[(B+0)*32 +: 8] : is_h_sl1 ? rdat[(B+0)*32 + 8 +: 8] : wdat_w[(B+0)*32 + H_IDX*16 + 8 +: 8];
					assign grp_any_0[ggc] = |h_vec0;
					assign grp_any_1[ggc] = |h_vec1;
					assign grp_dat_0[ggc*8 +: 8] =
						(oh_0[3] ? wd0_l3 : 8'd0) |
						(oh_0[2] ? wd0_l2 : 8'd0) |
						(oh_0[1] ? wd0_l1 : 8'd0) |
						(oh_0[0] ? wd0_l0 : 8'd0);
					assign grp_dat_1[ggc*8 +: 8] =
						(oh_1[3] ? wd1_l3 : 8'd0) |
						(oh_1[2] ? wd1_l2 : 8'd0) |
						(oh_1[1] ? wd1_l1 : 8'd0) |
						(oh_1[0] ? wd1_l0 : 8'd0);
				end else begin : g_lt4
					reg [7:0] d0, d1;
					integer il;
					always @(*) begin
						d0 = 8'd0;
						d1 = 8'd0;
						for (il = 0; il < NPHYS; il = il + 1) begin
							if (sl_hit_0_r[il]) d0 = (is_b_sl0 || is_h_sl0) ? rdat[il*32 +: 8] : wdat_w[il*32 + H_IDX*16 +: 8];
							if (sl_hit_1_r[il]) d1 = is_b_sl1 ? rdat[il*32 +: 8] : is_h_sl1 ? rdat[il*32 + 8 +: 8] : wdat_w[il*32 + H_IDX*16 + 8 +: 8];
						end
					end
					assign grp_any_0[0] = |sl_hit_0_r;
					assign grp_any_1[0] = |sl_hit_1_r;
					assign grp_dat_0[7:0] = d0;
					assign grp_dat_1[7:0] = d1;
				end
				if (ggc == NG_CWD - 1) begin : g_top
					assign grp_win_0[ggc] = grp_any_0[ggc];
					assign grp_win_1[ggc] = grp_any_1[ggc];
				end else begin : g_lo
					assign grp_win_0[ggc] = grp_any_0[ggc] && !(|grp_any_0[NG_CWD-1:ggc+1]);
					assign grp_win_1[ggc] = grp_any_1[ggc] && !(|grp_any_1[NG_CWD-1:ggc+1]);
				end
			end
			(* shreg_extract = "no", dont_touch = "true" *)
			reg [NG_CWD-1:0]   grp_win_0_r, grp_win_1_r;
			(* shreg_extract = "no", dont_touch = "true" *)
			reg [NG_CWD*8-1:0] grp_dat_0_r, grp_dat_1_r;
			wire cwd_dat_we_0a, cwd_dat_we_0b, cwd_dat_we_1a, cwd_dat_we_1b;
			assign cwd_dat_we_0a = st_ldat1_g[(la / 4) % 4]  && en_post_lsu14[la % 16];
			assign cwd_dat_we_0b = st_ldat1_g[(la / 4) % 4]  && en_post_lsu15[la % 16];
			assign cwd_dat_we_1a = st_ldat1_g2[(la / 4) % 4] && en_post_lsu16[la % 16];
			assign cwd_dat_we_1b = st_ldat1_g2[(la / 4) % 4] && en_post_lsu17[la % 16];
			always @(posedge clk) begin
				if (cwd_dat_we_0a) begin
					grp_win_0_r <= grp_win_0;
					grp_dat_0_r[NG_CWD*4-1:0] <= grp_dat_0[NG_CWD*4-1:0];
				end
				if (cwd_dat_we_0b)
					grp_dat_0_r[NG_CWD*8-1:NG_CWD*4] <= grp_dat_0[NG_CWD*8-1:NG_CWD*4];
				if (cwd_dat_we_1a) begin
					grp_win_1_r <= grp_win_1;
					grp_dat_1_r[NG_CWD*4-1:0] <= grp_dat_1[NG_CWD*4-1:0];
				end
				if (cwd_dat_we_1b)
					grp_dat_1_r[NG_CWD*8-1:NG_CWD*4] <= grp_dat_1[NG_CWD*8-1:NG_CWD*4];
			end
			reg [7:0] lwd_sl_0, lwd_sl_1;
			integer sl_l;
			always @(*) begin
				lwd_sl_0 = 8'd0;
				lwd_sl_1 = 8'd0;
				for (sl_l = 0; sl_l < NG_CWD; sl_l = sl_l + 1) begin
					if (grp_win_0_r[sl_l])
						lwd_sl_0 = lwd_sl_0 | grp_dat_0_r[sl_l*8 +: 8];
					if (grp_win_1_r[sl_l])
						lwd_sl_1 = lwd_sl_1 | grp_dat_1_r[sl_l*8 +: 8];
				end
			end
			wire [15:0] lwd_sl = {lwd_sl_1, lwd_sl_0};
			(* shreg_extract = "no", dont_touch = "true" *)
			reg [15:0] cwd_sl;
			wire cwd_we_sl;
			assign cwd_we_sl = st_ldat2_g[(la / 4) % 4] && en_post_lsu18[la % 16];
			always @(posedge clk)
				if (cwd_we_sl)
					cwd_sl <= lwd_sl;
			assign cwd[la*16 +: 16] = cwd_sl;
		end
		for (la = 0; la < LINE_BYTES / 16; la = la + 1) begin : g_cbe_sl
			wire [15:0] lbe_sl;
			for (gh = 0; gh < 4; gh = gh + 1) begin : g_cbe_w
				localparam W_IDX = la * 4 + gh;
				(* dont_touch = "true" *)
				wire [NPHYS-1:0] be_hit;
				wire [NPHYS-1:0] be_hit_b0, be_hit_b1, be_hit_b2, be_hit_b3;
				wire is_b_bew = r_is_b_be[W_IDX];
				wire is_h_bew = r_is_h_be[W_IDX];
				for (gl = 0; gl < NPHYS; gl = gl + 1) begin : g_be_l
					wire [1:0] bo_be = rbo_wr_bus[gl*2 +: 2];
					assign be_hit[gl] = pend_be[gl] && lhit_be[gl] && (rsd64 ? (rwo_wr_be_bus[gl*WW + 1 +: (WW > 1 ? WW-1 : 1)] == W_IDX[WW-1:1]) : (rwo_wr_be_bus[gl*WW +: WW] == W_IDX[WW-1:0]));
					assign be_hit_b0[gl] = be_hit[gl] && (is_b_bew ? (bo_be == 2'd0) : is_h_bew ? !bo_be[1] : 1'b1);
					assign be_hit_b1[gl] = be_hit[gl] && (is_b_bew ? (bo_be == 2'd1) : is_h_bew ? !bo_be[1] : 1'b1);
					assign be_hit_b2[gl] = be_hit[gl] && (is_b_bew ? (bo_be == 2'd2) : is_h_bew ?  bo_be[1] : 1'b1);
					assign be_hit_b3[gl] = be_hit[gl] && (is_b_bew ? (bo_be == 2'd3) : is_h_bew ?  bo_be[1] : 1'b1);
				end
				assign lbe_sl[gh*4 +: 4] = {|be_hit_b3, |be_hit_b2, |be_hit_b1, |be_hit_b0};
			end
			(* shreg_extract = "no", dont_touch = "true" *)
			reg [15:0] lbe_sl_r;
			(* shreg_extract = "no", dont_touch = "true" *)
			reg [15:0] cbe_sl;
			wire lbe_we_sl, cbe_we_sl, rwr_sl;
			assign lbe_we_sl = st_ldat_g[la & 3]  && en_post_lsu19[la];
			assign cbe_we_sl = st_ldat2_g[la & 3] && en_post_lsu19[2 + la];
			assign rwr_sl    = rwr && en_post_lsu19[4 + la];
			always @(posedge clk) begin
				if (lbe_we_sl)
					lbe_sl_r <= lbe_sl;
				if (cbe_we_sl)
					cbe_sl <= lbe_sl_r;
			end
			assign cbe[la*16 +: 16] = cbe_sl;
			assign dc_req_be[la*16 +: 16] = rwr_sl ? cbe_sl : 16'd0;
		end
	endgenerate

	wire at_cap_ce_raw = ((st == PREP4) && (lanes != {NPHYS{1'b0}}) && ratom) || (st == AWAIT);
	wire at_ad_ce_lo, at_ad_ce_hi, at_a_ce_lo, at_a_ce_hi, at_b_ce_b0, at_b_ce_b1, at_b_ce_b2, at_b_ce_b3;
	assign at_ad_ce_lo = at_cap_ce_raw && en_post_lsu0[8];
	assign at_ad_ce_hi = at_cap_ce_raw && en_post_lsu0[9];
	assign at_a_ce_lo  = at_cap_ce_raw && en_post_lsu0[10];
	assign at_a_ce_hi  = at_cap_ce_raw && en_post_lsu0[11];
	assign at_b_ce_b0  = at_cap_ce_raw && en_post_lsu0[12];
	assign at_b_ce_b1  = at_cap_ce_raw && en_post_lsu0[13];
	assign at_b_ce_b2  = at_cap_ce_raw && en_post_lsu0[14];
	assign at_b_ce_b3  = at_cap_ce_raw && en_post_lsu0[15];

	wire lsu_idle_ce_raw = st_idle_take_g[7];
	wire lsu_idle_ce_a, lsu_idle_ce_b, lsu_idle_ce_imm0a, lsu_idle_ce_imm0b, lsu_idle_ce_imm1a, lsu_idle_ce_imm1b;
	assign lsu_idle_ce_a     = lsu_idle_ce_raw && en_post_lsu19[6];
	assign lsu_idle_ce_b     = lsu_idle_ce_raw && en_post_lsu19[7];
	assign lsu_idle_ce_imm0a = lsu_idle_ce_raw && en_post_lsu19[0];
	assign lsu_idle_ce_imm0b = lsu_idle_ce_raw && en_post_lsu19[1];
	assign lsu_idle_ce_imm1a = lsu_idle_ce_raw && en_post_lsu19[2];
	assign lsu_idle_ce_imm1b = lsu_idle_ce_raw && en_post_lsu19[3];
	wire line_ce_raw = (st == LINE) && (lead != NPHYS[LW:0]);
	wire line_ce_0, line_ce_1, line_ce_2, line_ce_3, line_ce_0a, line_ce_3a;
	assign line_ce_0  = line_ce_raw && en_post_lsu19[8];
	assign line_ce_0a = line_ce_raw && en_post_lsu19[4];
	assign line_ce_1  = line_ce_raw && en_post_lsu19[9];
	assign line_ce_2  = line_ce_raw && en_post_lsu19[10];
	assign line_ce_3  = line_ce_raw && en_post_lsu19[11];
	assign line_ce_3a = line_ce_raw && en_post_lsu19[5];
	wire line_hit_ce = (st == LINE_HIT);
	wire line_hit_ce_0, line_hit_ce_1;
	assign line_hit_ce_0 = line_hit_ce && en_post_lsu19[12];
	assign line_hit_ce_1 = line_hit_ce && en_post_lsu19[13];

	function [NPHYS-1:0] prio_1h_clr;
		input [NPHYS-1:0] p;
		integer pk;
		begin
			prio_1h_clr[0] = p[0];
			for (pk = 1; pk < NPHYS; pk = pk + 1)
				prio_1h_clr[pk] = p[pk] && !( |(p & ((1 << pk) - 1)) );
		end
	endfunction

	always @(posedge clk or posedge rst_s1_p[48]) begin
		if (rst_s1_p[48])            pend <= {NPHYS{1'b0}};
		else if (sa_lsu_pend[0])     pend <= {NPHYS{1'b0}};
		else if (st_idle_take_0)     pend <= amask_pa0;
		else if (dc_rsp_valid_pend_0) pend <= pend & ~cur_p0;
		else if (areq_clr_0)         pend <= pend & ~prio_1h_clr(pend);
	end
	always @(posedge clk or posedge rst_s1_p[48]) begin
		if (rst_s1_p[48])            pend_a <= {NPHYS{1'b0}};
		else if (sa_lsu_pend[1])     pend_a <= {NPHYS{1'b0}};
		else if (st_idle_take_1)     pend_a <= amask_pa0;
		else if (dc_rsp_valid_pend_1) pend_a <= pend_a & ~cur_p0;
		else if (areq_clr_1)         pend_a <= pend_a & ~prio_1h_clr(pend_a);
	end
	always @(posedge clk or posedge rst_s1_p[49]) begin
		if (rst_s1_p[49])            pend_b <= {NPHYS{1'b0}};
		else if (sa_lsu_pend[2])     pend_b <= {NPHYS{1'b0}};
		else if (st_idle_take_2)     pend_b <= amask_pa1;
		else if (dc_rsp_valid_pend_2) pend_b <= pend_b & ~cur_p0;
		else if (areq_clr_2)         pend_b <= pend_b & ~prio_1h_clr(pend_b);
	end
	always @(posedge clk or posedge rst_s1_p[49]) begin
		if (rst_s1_p[49])            pend_be <= {NPHYS{1'b0}};
		else if (sa_lsu_pend[3])     pend_be <= {NPHYS{1'b0}};
		else if (st_idle_take_3)     pend_be <= amask_pa1;
		else if (dc_rsp_valid_pend_3) pend_be <= pend_be & ~cur_p0;
		else if (areq_clr_3)         pend_be <= pend_be & ~prio_1h_clr(pend_be);
	end
	always @(posedge clk or posedge rst_s1_p[50]) begin
		if (rst_s1_p[50])            pend_clr <= {NPHYS{1'b0}};
		else if (sa_lsu_pend[4])     pend_clr <= {NPHYS{1'b0}};
		else if (st_idle_take_4)     pend_clr <= amask_pb0;
		else if (dc_rsp_valid_pend_4) pend_clr <= pend_clr & ~cur_p1;
		else if (areq_clr_4)         pend_clr <= pend_clr & ~prio_1h_clr(pend_clr);
	end
	always @(posedge clk or posedge rst_s1_p[50]) begin
		if (rst_s1_p[50])            pend_at_ad <= {NPHYS{1'b0}};
		else if (sa_lsu_pend[5])     pend_at_ad <= {NPHYS{1'b0}};
		else if (st_idle_take_5)     pend_at_ad <= amask_pb0;
		else if (dc_rsp_valid_pend_5) pend_at_ad <= pend_at_ad & ~cur_p1;
		else if (areq_clr_5)         pend_at_ad <= pend_at_ad & ~prio_1h_clr(pend_at_ad);
	end
	always @(posedge clk or posedge rst_s1_p[51]) begin
		if (rst_s1_p[51])            pend_at_a <= {NPHYS{1'b0}};
		else if (sa_lsu_pend[6])     pend_at_a <= {NPHYS{1'b0}};
		else if (st_idle_take_6)     pend_at_a <= amask_pb1;
		else if (dc_rsp_valid_pend_6) pend_at_a <= pend_at_a & ~cur_p1;
		else if (areq_clr_6)         pend_at_a <= pend_at_a & ~prio_1h_clr(pend_at_a);
	end
	always @(posedge clk or posedge rst_s1_p[51]) begin
		if (rst_s1_p[51])            pend_at_b <= {NPHYS{1'b0}};
		else if (sa_lsu_pend[7])     pend_at_b <= {NPHYS{1'b0}};
		else if (st_idle_take_7)     pend_at_b <= amask_pb1;
		else if (dc_rsp_valid_pend_7) pend_at_b <= pend_at_b & ~cur_p1;
		else if (areq_clr_7)         pend_at_b <= pend_at_b & ~prio_1h_clr(pend_at_b);
	end


	/* Alignment & VA range fault check in PREP4, of the lanes that make the
	 * access (side_r, the registered amask). */
	wire [NPHYS-1:0] prep_align_bad, prep_range_bad, prep_bad;
	genvar gfl;
	generate
		for (gfl = 0; gfl < NPHYS; gfl = gfl + 1) begin : g_prep_flt
			wire flt_lane_en = lanes[gfl] && side_r[gfl];
			wire align_bad_l = is_b_op ? 1'b0 :
			                   is_h_op ? radr[gfl*32] :
			                   (rld64 || rsd64 || ratomd64) ? (radr[gfl*32 +: 3] != 3'd0) :
			                                                  (radr[gfl*32 +: 2] != 2'd0);
			assign prep_align_bad[gfl] = flt_lane_en && align_bad_l;
			assign prep_range_bad[gfl] = (ADDR_W >= 64) ? 1'b0 :
			                             (ADDR_W >= 32) ? (flt_lane_en && ra64 && (|radr_hi_bad[gfl*4 +: 4])) :
			                                              (flt_lane_en && ra64 && (({radr_hi[gfl*32 +: 32], radr[gfl*32 +: 32]} & va_hi_mask) != 64'd0));
			assign prep_bad[gfl]       = prep_align_bad[gfl] || prep_range_bad[gfl];
		end
	endgenerate
	wire prep_lo_any = |prep_bad[3:0];
	wire [3:0] prep_lo_oh = {
		~prep_bad[2] & ~prep_bad[1] & ~prep_bad[0] & prep_bad[3],
		~prep_bad[1] & ~prep_bad[0] & prep_bad[2],
		~prep_bad[0] & prep_bad[1],
		prep_bad[0]
	};
	wire prep_lo_align = |(prep_lo_oh & prep_align_bad[3:0]);
	wire [63:0] prep_lo_addr =
		({64{prep_lo_oh[0]}} & {ra64 ? radr_hi[0*32 +: 32] : 32'd0, radr[0*32 +: 32]}) |
		({64{prep_lo_oh[1]}} & {ra64 ? radr_hi[1*32 +: 32] : 32'd0, radr[1*32 +: 32]}) |
		({64{prep_lo_oh[2]}} & {ra64 ? radr_hi[2*32 +: 32] : 32'd0, radr[2*32 +: 32]}) |
		({64{prep_lo_oh[3]}} & {ra64 ? radr_hi[3*32 +: 32] : 32'd0, radr[3*32 +: 32]});
	wire prep_hi_any, prep_hi_align;
	wire [63:0] prep_hi_addr;
	generate
		if (NPHYS > 4) begin : g_prep_hi
			assign prep_hi_any = |prep_bad[NPHYS-1:4];
			wire [3:0] prep_hi_oh = {
				~prep_bad[6] & ~prep_bad[5] & ~prep_bad[4] & prep_bad[7],
				~prep_bad[5] & ~prep_bad[4] & prep_bad[6],
				~prep_bad[4] & prep_bad[5],
				prep_bad[4]
			};
			assign prep_hi_align = |(prep_hi_oh & prep_align_bad[NPHYS-1:4]);
			assign prep_hi_addr =
				({64{prep_hi_oh[0]}} & {ra64 ? radr_hi[4*32 +: 32] : 32'd0, radr[4*32 +: 32]}) |
				({64{prep_hi_oh[1]}} & {ra64 ? radr_hi[5*32 +: 32] : 32'd0, radr[5*32 +: 32]}) |
				({64{prep_hi_oh[2]}} & {ra64 ? radr_hi[6*32 +: 32] : 32'd0, radr[6*32 +: 32]}) |
				({64{prep_hi_oh[3]}} & {ra64 ? radr_hi[7*32 +: 32] : 32'd0, radr[7*32 +: 32]});
		end else begin : g_prep_nohi
			assign prep_hi_any = 1'b0;
			assign prep_hi_align = 1'b0;
			assign prep_hi_addr = 64'd0;
		end
	endgenerate
	wire prep_any_fault = prep_lo_any || prep_hi_any;
	wire [7:0] prep_fault_kind = (prep_lo_any ? prep_lo_align : prep_hi_align) ? 8'd10 : 8'd9;
	wire [63:0] prep_fault_addr = prep_lo_any ? prep_lo_addr : prep_hi_addr;

	always @(posedge clk or posedge rst_s1_p[52]) begin if (rst_s1_p[52]) en_post_lsu0  <= 16'hFFFF; else en_post_lsu0  <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[53]) begin if (rst_s1_p[53]) en_post_lsu1  <= 16'hFFFF; else en_post_lsu1  <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[54]) begin if (rst_s1_p[54]) en_post_lsu2  <= 16'hFFFF; else en_post_lsu2  <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[55]) begin if (rst_s1_p[55]) en_post_lsu3  <= 16'hFFFF; else en_post_lsu3  <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[56]) begin if (rst_s1_p[56]) en_post_lsu4  <= 16'hFFFF; else en_post_lsu4  <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[57]) begin if (rst_s1_p[57]) en_post_lsu5  <= 16'hFFFF; else en_post_lsu5  <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[58]) begin if (rst_s1_p[58]) en_post_lsu6  <= 16'hFFFF; else en_post_lsu6  <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[59]) begin if (rst_s1_p[59]) en_post_lsu7  <= 16'hFFFF; else en_post_lsu7  <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[60]) begin if (rst_s1_p[60]) en_post_lsu8  <= 16'hFFFF; else en_post_lsu8  <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[61]) begin if (rst_s1_p[61]) en_post_lsu9  <= 16'hFFFF; else en_post_lsu9  <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[62]) begin if (rst_s1_p[62]) en_post_lsu10 <= 16'hFFFF; else en_post_lsu10 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[63]) begin if (rst_s1_p[63]) en_post_lsu11 <= 16'hFFFF; else en_post_lsu11 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[64]) begin if (rst_s1_p[64]) en_post_lsu12 <= 16'hFFFF; else en_post_lsu12 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[65]) begin if (rst_s1_p[65]) en_post_lsu13 <= 16'hFFFF; else en_post_lsu13 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[66]) begin if (rst_s1_p[66]) en_post_lsu14 <= 16'hFFFF; else en_post_lsu14 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[67]) begin if (rst_s1_p[67]) en_post_lsu15 <= 16'hFFFF; else en_post_lsu15 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[68]) begin if (rst_s1_p[68]) en_post_lsu16 <= 16'hFFFF; else en_post_lsu16 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[69]) begin if (rst_s1_p[69]) en_post_lsu17 <= 16'hFFFF; else en_post_lsu17 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[70]) begin if (rst_s1_p[70]) en_post_lsu18 <= 16'hFFFF; else en_post_lsu18 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[71]) begin if (rst_s1_p[71]) en_post_lsu19 <= 16'hFFFF; else en_post_lsu19 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[72]) begin if (rst_s1_p[72]) en_post_lsu20 <= 16'hFFFF; else en_post_lsu20 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[73]) begin if (rst_s1_p[73]) en_post_lsu21 <= 16'hFFFF; else en_post_lsu21 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[74]) begin if (rst_s1_p[74]) en_post_lsu22 <= 16'hFFFF; else en_post_lsu22 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[75]) begin if (rst_s1_p[75]) en_post_lsu23 <= 16'hFFFF; else en_post_lsu23 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[76]) begin if (rst_s1_p[76]) en_post_lsu24 <= 16'hFFFF; else en_post_lsu24 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[77]) begin if (rst_s1_p[77]) en_post_lsu25 <= 16'hFFFF; else en_post_lsu25 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[78]) begin if (rst_s1_p[78]) en_post_lsu26 <= 16'hFFFF; else en_post_lsu26 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[79]) begin if (rst_s1_p[79]) en_post_lsu27 <= 16'hFFFF; else en_post_lsu27 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[80]) begin if (rst_s1_p[80]) en_post_lsu28 <= 16'hFFFF; else en_post_lsu28 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[81]) begin if (rst_s1_p[81]) en_post_lsu29 <= 16'hFFFF; else en_post_lsu29 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[82]) begin if (rst_s1_p[82]) en_post_lsu30 <= 16'hFFFF; else en_post_lsu30 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[83]) begin if (rst_s1_p[83]) en_post_lsu31 <= 16'hFFFF; else en_post_lsu31 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[84]) begin if (rst_s1_p[84]) en_post_lsu32 <= 16'hFFFF; else en_post_lsu32 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[85]) begin if (rst_s1_p[85]) en_post_lsu33 <= 16'hFFFF; else en_post_lsu33 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[86]) begin if (rst_s1_p[86]) en_post_lsu34 <= 16'hFFFF; else en_post_lsu34 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[87]) begin if (rst_s1_p[87]) en_post_lsu35 <= 16'hFFFF; else en_post_lsu35 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[88]) begin if (rst_s1_p[88]) en_post_lsu36 <= 16'hFFFF; else en_post_lsu36 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[89]) begin if (rst_s1_p[89]) en_post_lsu37 <= 16'hFFFF; else en_post_lsu37 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[90]) begin if (rst_s1_p[90]) en_post_lsu38 <= 16'hFFFF; else en_post_lsu38 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[91]) begin if (rst_s1_p[91]) en_post_lsu39 <= 16'hFFFF; else en_post_lsu39 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[92]) begin if (rst_s1_p[92]) en_post_lsu40 <= 16'hFFFF; else en_post_lsu40 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[93]) begin if (rst_s1_p[93]) en_post_lsu41 <= 16'hFFFF; else en_post_lsu41 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[94]) begin if (rst_s1_p[94]) en_post_lsu42 <= 16'hFFFF; else en_post_lsu42 <= 16'hFFFF; end

	wire prep4_fault_en = (st == PREP4) && (lanes != {NPHYS{1'b0}}) && prep_any_fault;
	genvar gf_a;
	generate
		for (gf_a = 0; gf_a < 4; gf_a = gf_a + 1) begin : g_flt_addr
			always @(posedge clk or posedge rst_s1_p[95 + gf_a]) begin
				if (rst_s1_p[95 + gf_a]) lsu_fault_addr_r[gf_a*16 +: 16] <= 16'd0;
				else if (prep4_fault_en) lsu_fault_addr_r[gf_a*16 +: 16] <= prep_fault_addr[gf_a*16 +: 16];
			end
		end
	endgenerate

	genvar g_aa;
	generate
		for (g_aa = 0; g_aa < ADDR_W - 2; g_aa = g_aa + 16) begin : g_at_ad
			localparam integer AA_W = ((g_aa + 16) <= (ADDR_W - 2)) ? 16 : ((ADDR_W - 2) - g_aa);
			always @(posedge clk or posedge rst_s1_p[99 + (g_aa / 16)]) begin
				if (rst_s1_p[99 + (g_aa / 16)]) at_addr_r[g_aa +: AA_W] <= {AA_W{1'b0}};
				else if ((g_aa == 0) ? at_ad_ce_lo : at_ad_ce_hi) at_addr_r[g_aa +: AA_W] <= at_ad_w[g_aa +: AA_W];
			end
		end
	endgenerate

	always @(posedge clk or posedge rst_s1_p[102]) begin if (rst_s1_p[102]) at_a_r[15:0]  <= 16'd0; else if (at_a_ce_lo) at_a_r[15:0]  <= at_a_w[15:0]; end
	always @(posedge clk or posedge rst_s1_p[103]) begin if (rst_s1_p[103]) at_a_r[31:16] <= 16'd0; else if (at_a_ce_hi) at_a_r[31:16] <= at_a_w[31:16]; end

	always @(posedge clk or posedge rst_s1_p[104]) begin
		if (rst_s1_p[104]) at_b_r[15:0] <= 16'd0;
		else begin
			if (at_b_ce_b0) at_b_r[7:0]  <= at_b_w[7:0];
			if (at_b_ce_b1) at_b_r[15:8] <= at_b_w[15:8];
		end
	end
	always @(posedge clk or posedge rst_s1_p[105]) begin
		if (rst_s1_p[105]) at_b_r[31:16] <= 16'd0;
		else begin
			if (at_b_ce_b2) at_b_r[23:16] <= at_b_w[23:16];
			if (at_b_ce_b3) at_b_r[31:24] <= at_b_w[31:24];
		end
	end

	genvar g_cl;
	generate
		for (g_cl = 0; g_cl < LA_LO; g_cl = g_cl + 16) begin : g_cline_lo
			localparam integer CL_W = ((g_cl + 16) <= LA_LO) ? 16 : (LA_LO - g_cl);
			always @(posedge clk or posedge rst_s1_p[106 + (g_cl / 16)]) begin
				if (rst_s1_p[106 + (g_cl / 16)]) cline_lo[g_cl +: CL_W] <= {CL_W{1'b0}};
				else if (line_ce_0) cline_lo[g_cl +: CL_W] <= lline[g_cl +: CL_W];
			end
			always @(posedge clk or posedge rst_s1_p[110 + (g_cl / 16)]) begin
				if (rst_s1_p[110 + (g_cl / 16)]) dc_line_lo_r[g_cl +: CL_W] <= {CL_W{1'b0}};
				else if (line_ce_2) dc_line_lo_r[g_cl +: CL_W] <= lline[g_cl +: CL_W];
			end
		end
		for (g_cl = 0; g_cl < LA_HI; g_cl = g_cl + 16) begin : g_cline_hi
			localparam integer CH_W = ((g_cl + 16) <= LA_HI) ? 16 : (LA_HI - g_cl);
			always @(posedge clk or posedge rst_s1_p[108 + (g_cl / 16)]) begin
				if (rst_s1_p[108 + (g_cl / 16)]) cline_hi[g_cl +: CH_W] <= {CH_W{1'b0}};
				else if (line_ce_1) cline_hi[g_cl +: CH_W] <= lline[LA_LO + g_cl +: CH_W];
			end
			always @(posedge clk or posedge rst_s1_p[112 + (g_cl / 16)]) begin
				if (rst_s1_p[112 + (g_cl / 16)]) dc_line_hi_r[g_cl +: CH_W] <= {CH_W{1'b0}};
				else if (line_ce_3) dc_line_hi_r[g_cl +: CH_W] <= lline[LA_LO + g_cl +: CH_W];
			end
		end
	endgenerate

	always @(posedge clk or posedge rst_s1_p[114]) begin
		if (rst_s1_p[114]) begin lhit <= {NPHYS{1'b0}}; lhit_a <= {NPHYS{1'b0}}; end
		else if (line_hit_ce_0) begin lhit <= line_eq; lhit_a <= line_eq; end
	end
	always @(posedge clk or posedge rst_s1_p[115]) begin
		if (rst_s1_p[115]) begin lhit_b <= {NPHYS{1'b0}}; lhit_be <= {NPHYS{1'b0}}; end
		else if (line_hit_ce_1) begin lhit_b <= line_eq; lhit_be <= line_eq; end
	end

	always @(posedge clk or posedge rst_s1_p[116]) begin
		if (rst_s1_p[116]) begin cur <= {NPHYS{1'b0}}; cur_p0 <= {NPHYS{1'b0}}; end
		else begin
			if (st == LINE_DAT2 && en_post_lsu40[14]) cur <= inl;
			if (st_ldat2_g2[0]) cur_p0 <= inl;
		end
	end
	always @(posedge clk or posedge rst_s1_p[117]) begin
		if (rst_s1_p[117]) begin cur_p1 <= {NPHYS{1'b0}}; cur_ll0 <= {NPHYS{1'b0}}; end
		else begin
			if (st_ldat2_g2[1]) cur_p1  <= inl;
			if (st_ldat2_g2[2]) cur_ll0 <= inl;
		end
	end
	always @(posedge clk or posedge rst_s1_p[118]) begin
		if (rst_s1_p[118]) begin cur_ll1 <= {NPHYS{1'b0}}; cur_ll2 <= {NPHYS{1'b0}}; end
		else begin
			if (st_ldat2_g2[3]) cur_ll1 <= inl;
			if (st_ldat2_g[2])  cur_ll2 <= inl;
		end
	end
	always @(posedge clk or posedge rst_s1_p[119]) begin
		if (rst_s1_p[119]) cur_ll3 <= {NPHYS{1'b0}};
		else if (st_ldat2_g[3]) cur_ll3 <= inl;
	end

	reg req_taken;
	wire sa_abort_to_idle = !((st == WAIT) && (req_taken || (dc_req_valid && dc_req_ready))) &&
	                        !(st == AWAIT) &&
	                        !((st == AREQ) && at_valid && at_ready);
	wire sa_abort_to_idle_fin = ((st == WAIT) && (req_taken || (dc_req_valid && dc_req_ready)) && dc_rsp_valid) ||
	                            ((st == AWAIT) && at_rsp_valid) ||
	                            sa_abort_to_idle;
	wire beat_has_2nd = (rld64 || (ratomd64 && rst_w)) && !lsu_fault_r;

	always @(posedge clk or posedge rst_s1_p[121]) begin
		if (rst_s1_p[121]) begin
			st_idle_rep <= 4'hF;
			st_wait_rep <= 4'd0;
			st_areq_rep <= 4'd0;
			rwr         <= 1'b0;
			ratom       <= 1'b0;
			ratom64     <= 1'b0;
			ratomd64    <= 1'b0;
			rld64       <= 1'b0;
			rm_r        <= 3'd2;
		end else if (sa_lsu_st0) begin
			if (sa_abort_to_idle_fin) begin
				st_idle_rep <= 4'hF;
				st_wait_rep <= 4'd0;
				st_areq_rep <= 4'd0;
			end
		end else begin
			if (lsu_idle_ce_a) begin
				rwr      <= is_sw_op;
				ratom    <= is_atom_op;
				ratom64  <= (op == ATG_LSU_ATOM64) || (op == ATG_LSU_ATOMD64_A64);
				ratomd64 <= is_atomd64_op;
				rld64    <= (op == ATG_LSU_LD64);
				rm_r     <= x_uop[ATG_UOP_RM +: 3];
			end
			case (st)
			IDLE: if (take) st_idle_rep <= 4'd0;
			PASS2, PREP, PREP2, PREP3, LINE, LINE_HIT, LINE_DAT, LINE_DAT1, WAIT_MUX: ;
			PREP4: if (lanes != {NPHYS{1'b0}} && !prep_any_fault && ratom) st_areq_rep <= 4'hF;
			LINE_DAT2: st_wait_rep <= 4'hF;
			WAIT: if (dc_rsp_hit_ctl) st_wait_rep <= 4'd0;
			AREQ: if (!at_valid_r || at_ready) st_areq_rep <= 4'd0;
			AWAIT: if (at_rsp_valid) st_areq_rep <= 4'hF;
			BEAT: if (l_ready && !beat_has_2nd) st_idle_rep <= 4'hF;
			BEAT2: if (l_ready) st_idle_rep <= 4'hF;
			default: st_idle_rep <= 4'hF;
			endcase
		end
	end

	wire lsu_bh_ce0 = lsu_idle_ce_raw && en_post_lsu_sa1[9];
	wire lsu_bh_ce1 = lsu_idle_ce_raw && en_post_lsu_sa1[10];
	wire lsu_bh_ce2 = lsu_idle_ce_raw && en_post_lsu_sa1[11];
	wire lsu_bh_ce3 = lsu_idle_ce_raw && en_post_lsu_sa1[12];
	wire lsu_bh_ce4 = lsu_idle_ce_raw && en_post_lsu_sa1[13];
	wire lsu_bh_ce5 = lsu_idle_ce_raw && en_post_lsu_sa1[14];
	wire lsu_bh_ce6 = lsu_idle_ce_raw && en_post_lsu_sa1[15];
	always @(posedge clk or posedge rst_s1_p[121]) begin
		if (rst_s1_p[121]) begin
			r_is_b_rd_lo   <= {NPHYS{1'b0}};
			r_is_b_rd_hi   <= {NPHYS{1'b0}};
			r_is_h_rd_lo   <= {NPHYS{1'b0}};
			r_is_h_rd_hi   <= {NPHYS{1'b0}};
			r_is_uns_rd_lo <= {NPHYS{1'b0}};
			r_is_uns_rd_hi <= {NPHYS{1'b0}};
			r_is_b_wd0     <= {(LB/16){1'b0}};
			r_is_b_wd1     <= {(LB/16){1'b0}};
			r_is_h_wd0     <= {(LB/16){1'b0}};
			r_is_h_wd1     <= {(LB/16){1'b0}};
			r_is_b_be      <= {WPL{1'b0}};
			r_is_h_be      <= {WPL{1'b0}};
		end else begin
			if (lsu_bh_ce0) begin r_is_b_rd_lo <= {NPHYS{is_b_in}}; r_is_b_rd_hi <= {NPHYS{is_b_in}}; end
			if (lsu_bh_ce1) begin r_is_h_rd_lo <= {NPHYS{is_h_in}}; r_is_h_rd_hi <= {NPHYS{is_h_in}}; end
			if (lsu_bh_ce2) begin r_is_uns_rd_lo <= {NPHYS{is_uns_in}}; r_is_uns_rd_hi <= {NPHYS{is_uns_in}}; end
			if (lsu_bh_ce3) r_is_b_wd0 <= {(LB/16){is_b_in}};
			if (lsu_bh_ce4) r_is_b_wd1 <= {(LB/16){is_b_in}};
			if (lsu_bh_ce5) r_is_h_wd0 <= {(LB/16){is_h_in}};
			if (lsu_bh_ce6) begin
				r_is_h_wd1 <= {(LB/16){is_h_in}};
				r_is_b_be  <= {WPL{is_b_in}};
				r_is_h_be  <= {WPL{is_h_in}};
			end
		end
	end

	always @(posedge clk or posedge rst_s1_p[122]) begin
		if (rst_s1_p[122]) begin
			idle_r <= {NPHYS{1'b1}};
			prep_r <= {NPHYS{1'b0}};
		end else if (sa_lsu_st1) begin
			prep_r <= {NPHYS{1'b0}};
			if (sa_abort_to_idle_fin)
				idle_r <= {NPHYS{1'b1}};
		end else begin
			case (st)
			IDLE: if (take) begin
				idle_r <= {NPHYS{1'b0}};
				if (!needs_pass2) prep_r <= {NPHYS{1'b1}};
			end
			PASS2: if (x_valid) prep_r <= {NPHYS{1'b1}};
			PREP: prep_r <= {NPHYS{1'b0}};
			PREP2, PREP3, PREP4, LINE, LINE_HIT, LINE_DAT, LINE_DAT1, LINE_DAT2, WAIT, WAIT_MUX, AREQ, AWAIT: ;
			BEAT: if (l_ready && !beat_has_2nd) idle_r <= {NPHYS{1'b1}};
			BEAT2: if (l_ready) idle_r <= {NPHYS{1'b1}};
			default: idle_r <= {NPHYS{1'b1}};
			endcase
		end
	end

	always @(posedge clk or posedge rst_s1_p[123]) begin
		if (rst_s1_p[123]) begin
			prep2_r <= {NPHYS{1'b0}};
			prep3_r <= {NPHYS{1'b0}};
		end else if (sa_lsu_st2) begin
			prep2_r <= {NPHYS{1'b0}};
			prep3_r <= {NPHYS{1'b0}};
		end else begin
			case (st)
			PREP:  prep2_r <= {NPHYS{1'b1}};
			PREP2: begin prep2_r <= {NPHYS{1'b0}}; prep3_r <= {NPHYS{1'b1}}; end
			PREP3: prep3_r <= {NPHYS{1'b0}};
			default: ;
			endcase
		end
	end

	always @(posedge clk or posedge rst_s1_p[124]) begin
		if (rst_s1_p[124]) begin
			rsd64  <= 1'b0;
			ra64   <= 1'b0;
			rst_w  <= 1'b0;
			rsub   <= 4'd0;
			lanes  <= {NPHYS{1'b0}};
			side_r <= {NPHYS{1'b0}};
		end else if (lsu_idle_ce_a) begin
			rsd64  <= (op == ATG_LSU_SD64);
			ra64   <= is_a64_op;
			rst_w  <= is_lw_op || (is_atom_op && x_uop[ATG_UOP_WRD]);
			rsub   <= x_uop[ATG_UOP_SUB +: 4];
			lanes  <= wb_mask;
			side_r <= amask;
		end
	end

	always @(posedge clk or posedge rst_s1_p[125]) begin
		if (rst_s1_p[125]) begin
			rrd   <= 7'd0;
			rwarp <= {WARP_W{1'b0}};
			rgrp  <= {GRP_W{1'b0}};
			rsbe  <= {(SBE_W+1){1'b0}};
		end else begin
			if (lsu_idle_ce_b) begin
				rrd   <= x_uop[ATG_UOP_RD +: 7];
				rwarp <= x_warp;
				rgrp  <= x_grp;
				rsbe  <= x_sbe;
			end
			if (st == PASS2 && x_valid)
				rsbe <= x_sbe;
		end
	end

	always @(posedge clk or posedge rst_s1_p[126]) begin
		if (rst_s1_p[126]) begin
			lsu_fault_kind_r <= 8'd0;
			lsu_fault_warp_r <= {WARP_W{1'b0}};
			req_taken        <= 1'b0;
			cur_stage_r      <= 2'd0;
		end else begin
			if (prep4_fault_en) begin
				lsu_fault_kind_r <= prep_fault_kind;
				lsu_fault_warp_r <= rwarp;
			end
			if (st != WAIT)
				req_taken <= 1'b0;
			else if (dc_req_valid && dc_req_ready)
				req_taken <= 1'b1;
			cur_stage_r <= warp_stage[rwarp * 2 +: 2];
		end
	end

	always @(posedge clk or posedge rst_s1_p[120]) begin
		if (rst_s1_p[120]) begin
			lsu_fault_r       <= 1'b0;
			lsu_fault_pulse_r <= 1'b0;
			lsu_fault_wr_r    <= 1'b0;
			st                <= IDLE;
			at_valid_r        <= 1'b0;
			inv_q             <= 1'b0;
			ali               <= {LW{1'b0}};
			rlast             <= 1'b0;
			dc_err_r          <= 1'b0;
		end else if (sa_lsu_st3) begin
			lsu_fault_pulse_r <= 1'b0;
			inv_q             <= 1'b0;
			at_valid_r        <= 1'b0;
			if ((st == WAIT) && (req_taken || (dc_req_valid && dc_req_ready))) begin
				if (dc_rsp_valid)
					st <= IDLE;
			end else if (st == AWAIT) begin
				if (at_rsp_valid)
					st <= IDLE;
			end else if ((st == AREQ) && at_valid && at_ready) begin
				st <= AWAIT;
			end else begin
				st <= IDLE;
			end
		end else begin
			if (lsu_idle_ce_a)
				lsu_fault_r <= 1'b0;
			if (lsu_idle_ce_b)
				rlast <= x_last;
			inv_q <= (mine && st == IDLE && op == ATG_LSU_FENCE && (imm[2] || ((ENABLE_VULKAN_MEMORY_MODEL != 0) && imm[6]))) ||
			         (take && (amask_l != {NPHYS{1'b0}}) && (is_atom_op || ((ENABLE_VULKAN_MEMORY_MODEL != 0) && is_lw_op && (x_uop[ATG_UOP_SUB + 2 +: 2] == 2'd1))));
			lsu_fault_pulse_r <= 1'b0;
			case (st)
			IDLE: if (take) begin
				if (needs_pass2)
					st <= PASS2;
				else
					st <= PREP;
			end
			PASS2: if (x_valid) begin
				rlast <= x_last;
				st <= PREP;
			end
			PREP:  st <= PREP2;
			PREP2: st <= PREP3;
			PREP3: st <= PREP4;
			PREP4: begin
				if (lanes == {NPHYS{1'b0}})
					st <= BEAT;
				else if (prep_any_fault) begin
					lsu_fault_r       <= 1'b1;
					lsu_fault_pulse_r <= 1'b1;
					lsu_fault_wr_r    <= rwr || ratom;
					st                <= BEAT;
				end else if (ratom) begin
					st         <= AREQ;
					at_valid_r <= pend_nz;
				end else
					st <= LINE;
			end
			LINE: begin
				if (lead == NPHYS[LW:0])
					st <= BEAT;
				else
					st <= LINE_HIT;
			end
			LINE_HIT:  st <= LINE_DAT;
			LINE_DAT:  st <= LINE_DAT1;
			LINE_DAT1: st <= LINE_DAT2;
			LINE_DAT2: st <= WAIT;
			WAIT: if (dc_rsp_hit_ctl) begin
				dc_err_r <= dc_rsp_error;
				st       <= WAIT_MUX;
			end
			WAIT_MUX: st <= LINE;
			AREQ: if (!at_valid_r) begin
				st <= BEAT;
			end else begin
				ali <= lead[LW-1:0];
				if (at_ready) begin
					st         <= AWAIT;
					at_valid_r <= 1'b0;
				end
			end
			AWAIT: if (at_rsp_valid) begin
				st         <= AREQ;
				at_valid_r <= pend_nz;
			end
			BEAT: if (l_ready) begin
				if (beat_has_2nd)
					st <= BEAT2;
				else
					st <= IDLE;
			end
			BEAT2: if (l_ready) st <= IDLE;
			default: st <= IDLE;
			endcase
		end
	end

	/* The D$ request is valid in WAIT until taken (cline holds). */
	assign dc_req_valid = !sess_abort_out_r && (st == WAIT) && !req_taken;
	assign lsu_busy = (st != IDLE);
	assign dc_req_write = rwr;
	assign dc_req_line = dc_line_r;
	assign dc_req_wdata = cwd;
	assign dc_req_tag = {6'd0, cur_stage_r};
	assign at_stage = cur_stage_r;
	assign dc_inv = inv_q;

	/* 4-lane group tree for atomic request address and operands (FO <= 32, depth ~11 cmos3) */
	localparam integer NG_AT = (NPHYS >= 4) ? (NPHYS / 4) : 1;
	wire [NG_AT-1:0] at_any_ad, at_any_a, at_any_b;
	wire [NG_AT-1:0] at_win_ad, at_win_a, at_win_b;
	localparam integer ATOM_AW = ADDR_W - 2;
	wire [NG_AT*ATOM_AW-1:0] at_gdat_ad;
	wire [NG_AT*32-1:0] at_gdat_a, at_gdat_b;
	genvar gat;
	generate
		for (gat = 0; gat < NG_AT; gat = gat + 1) begin : g_at_grp
			localparam integer B = gat * 4;
			wire [3:0] pad_0, pad_1, pad_2, pad_3, pa_0, pa_1, pa_2, pa_3, pb_0, pb_1, pb_2, pb_3;
			genvar gpb;
			for (gpb = 0; gpb < 4; gpb = gpb + 1) begin : g_pbuf
				assign pad_0[gpb] = pend_at_ad[B + gpb] && en_post_lsu30[(gat * 4 + 0) & 15];
				assign pad_1[gpb] = pend_at_ad[B + gpb] && en_post_lsu30[(gat * 4 + 1) & 15];
				assign pad_2[gpb] = pend_at_ad[B + gpb] && en_post_lsu30[(gat * 4 + 2) & 15];
				assign pad_3[gpb] = pend_at_ad[B + gpb] && en_post_lsu30[(gat * 4 + 3) & 15];
				assign pa_0[gpb]  = pend_at_a[B + gpb]  && en_post_lsu30[(8 + gat * 4 + 0) & 15];
				assign pa_1[gpb]  = pend_at_a[B + gpb]  && en_post_lsu30[(8 + gat * 4 + 1) & 15];
				assign pa_2[gpb]  = pend_at_a[B + gpb]  && en_post_lsu30[(8 + gat * 4 + 2) & 15];
				assign pa_3[gpb]  = pend_at_a[B + gpb]  && en_post_lsu30[(8 + gat * 4 + 3) & 15];
				assign pb_0[gpb]  = pend_at_b[B + gpb]  && en_post_lsu31[(gat * 4 + 0) & 15];
				assign pb_1[gpb]  = pend_at_b[B + gpb]  && en_post_lsu31[(gat * 4 + 1) & 15];
				assign pb_2[gpb]  = pend_at_b[B + gpb]  && en_post_lsu31[(gat * 4 + 2) & 15];
				assign pb_3[gpb]  = pend_at_b[B + gpb]  && en_post_lsu31[(gat * 4 + 3) & 15];
			end
			assign at_any_ad[gat] = |(pend_at_ad[B +: 4] & {4{en_post_lsu31[(8 + gat) & 15]}});
			assign at_any_a[gat]  = |(pend_at_a[B +: 4]  & {4{en_post_lsu31[(10 + gat) & 15]}});
			assign at_any_b[gat]  = |(pend_at_b[B +: 4]  & {4{en_post_lsu31[(12 + gat) & 15]}});
			assign at_gdat_ad[gat*ATOM_AW +: 8] =
				pad_0[0] ? radr[(B+0)*32 + 2 +: 8] : pad_0[1] ? radr[(B+1)*32 + 2 +: 8] :
				pad_0[2] ? radr[(B+2)*32 + 2 +: 8] : pad_0[3] ? radr[(B+3)*32 + 2 +: 8] : 8'd0;
			assign at_gdat_ad[gat*ATOM_AW + 8 +: 7] =
				pad_1[0] ? radr[(B+0)*32 + 10 +: 7] : pad_1[1] ? radr[(B+1)*32 + 10 +: 7] :
				pad_1[2] ? radr[(B+2)*32 + 10 +: 7] : pad_1[3] ? radr[(B+3)*32 + 10 +: 7] : 7'd0;
			assign at_gdat_ad[gat*ATOM_AW + 15 +: 8] =
				pad_2[0] ? radr[(B+0)*32 + 17 +: 8] : pad_2[1] ? radr[(B+1)*32 + 17 +: 8] :
				pad_2[2] ? radr[(B+2)*32 + 17 +: 8] : pad_2[3] ? radr[(B+3)*32 + 17 +: 8] : 8'd0;
			localparam integer AT_HI_W = (ADDR_W >= 32) ? 7 : (ATOM_AW - 23);
			assign at_gdat_ad[gat*ATOM_AW + 23 +: AT_HI_W] =
				pad_3[0] ? radr[(B+0)*32 + 25 +: AT_HI_W] : pad_3[1] ? radr[(B+1)*32 + 25 +: AT_HI_W] :
				pad_3[2] ? radr[(B+2)*32 + 25 +: AT_HI_W] : pad_3[3] ? radr[(B+3)*32 + 25 +: AT_HI_W] : {AT_HI_W{1'b0}};
			if (ADDR_W > 32) begin : g_at_ad_hi
				assign at_gdat_ad[gat*ATOM_AW + 30 +: (ADDR_W-32)] =
					pad_3[0] ? radr_hi[(B+0)*32 +: (ADDR_W-32)] :
					pad_3[1] ? radr_hi[(B+1)*32 +: (ADDR_W-32)] :
					pad_3[2] ? radr_hi[(B+2)*32 +: (ADDR_W-32)] :
					pad_3[3] ? radr_hi[(B+3)*32 +: (ADDR_W-32)] : {(ADDR_W-32){1'b0}};
			end
			assign at_gdat_a[gat*32 +: 8] =
				pa_0[0] ? rdat[(B+0)*32 +: 8] : pa_0[1] ? rdat[(B+1)*32 +: 8] :
				pa_0[2] ? rdat[(B+2)*32 +: 8] : pa_0[3] ? rdat[(B+3)*32 +: 8] : 8'd0;
			assign at_gdat_a[gat*32 + 8 +: 8] =
				pa_1[0] ? rdat[(B+0)*32 + 8 +: 8] : pa_1[1] ? rdat[(B+1)*32 + 8 +: 8] :
				pa_1[2] ? rdat[(B+2)*32 + 8 +: 8] : pa_1[3] ? rdat[(B+3)*32 + 8 +: 8] : 8'd0;
			assign at_gdat_a[gat*32 + 16 +: 8] =
				pa_2[0] ? rdat[(B+0)*32 + 16 +: 8] : pa_2[1] ? rdat[(B+1)*32 + 16 +: 8] :
				pa_2[2] ? rdat[(B+2)*32 + 16 +: 8] : pa_2[3] ? rdat[(B+3)*32 + 16 +: 8] : 8'd0;
			assign at_gdat_a[gat*32 + 24 +: 8] =
				pa_3[0] ? rdat[(B+0)*32 + 24 +: 8] : pa_3[1] ? rdat[(B+1)*32 + 24 +: 8] :
				pa_3[2] ? rdat[(B+2)*32 + 24 +: 8] : pa_3[3] ? rdat[(B+3)*32 + 24 +: 8] : 8'd0;
			wire [DW-1:0] rcmp_at = ratom64 ? rdat_hi : rcmp;
			assign at_gdat_b[gat*32 +: 8] =
				pb_0[0] ? rcmp_at[(B+0)*32 +: 8] : pb_0[1] ? rcmp_at[(B+1)*32 +: 8] :
				pb_0[2] ? rcmp_at[(B+2)*32 +: 8] : pb_0[3] ? rcmp_at[(B+3)*32 +: 8] : 8'd0;
			assign at_gdat_b[gat*32 + 8 +: 8] =
				pb_1[0] ? rcmp_at[(B+0)*32 + 8 +: 8] : pb_1[1] ? rcmp_at[(B+1)*32 + 8 +: 8] :
				pb_1[2] ? rcmp_at[(B+2)*32 + 8 +: 8] : pb_1[3] ? rcmp_at[(B+3)*32 + 8 +: 8] : 8'd0;
			assign at_gdat_b[gat*32 + 16 +: 8] =
				pb_2[0] ? rcmp_at[(B+0)*32 + 16 +: 8] : pb_2[1] ? rcmp_at[(B+1)*32 + 16 +: 8] :
				pb_2[2] ? rcmp_at[(B+2)*32 + 16 +: 8] : pb_2[3] ? rcmp_at[(B+3)*32 + 16 +: 8] : 8'd0;
			assign at_gdat_b[gat*32 + 24 +: 8] =
				pb_3[0] ? rcmp_at[(B+0)*32 + 24 +: 8] : pb_3[1] ? rcmp_at[(B+1)*32 + 24 +: 8] :
				pb_3[2] ? rcmp_at[(B+2)*32 + 24 +: 8] : pb_3[3] ? rcmp_at[(B+3)*32 + 24 +: 8] : 8'd0;
			if (gat == 0) begin : g_at_first
				assign at_win_ad[gat] = at_any_ad[0];
				assign at_win_a[gat]  = at_any_a[0];
				assign at_win_b[gat]  = at_any_b[0];
			end else begin : g_at_rest
				assign at_win_ad[gat] = at_any_ad[gat] && !(|at_any_ad[gat-1:0]);
				assign at_win_a[gat]  = at_any_a[gat]  && !(|at_any_a[gat-1:0]);
				assign at_win_b[gat]  = at_any_b[gat]  && !(|at_any_b[gat-1:0]);
			end
		end
	endgenerate
	wire [NG_AT-1:0] at_win_a_lo, at_win_a_hi, at_win_b_lo, at_win_b_hi;
	wire [NG_AT-1:0] at_win_ad_b0, at_win_ad_b1, at_win_ad_b2, at_win_ad_b3;
	wire [NG_AT-1:0] at_win_a_b0, at_win_a_b1, at_win_a_b2, at_win_a_b3;
	wire [NG_AT-1:0] at_win_b_b0, at_win_b_b1, at_win_b_b2, at_win_b_b3;
	genvar gatw;
	generate
		for (gatw = 0; gatw < NG_AT; gatw = gatw + 1) begin : g_at_win_buf
			assign at_win_ad_b0[gatw] = at_win_ad[gatw] && en_post_lsu32[0];
			assign at_win_ad_b1[gatw] = at_win_ad[gatw] && en_post_lsu32[1];
			assign at_win_ad_b2[gatw] = at_win_ad[gatw] && en_post_lsu32[2];
			assign at_win_ad_b3[gatw] = at_win_ad[gatw] && en_post_lsu32[3];
			assign at_win_a_b0[gatw]  = at_win_a[gatw]  && en_post_lsu32[4];
			assign at_win_a_b1[gatw]  = at_win_a[gatw]  && en_post_lsu32[5];
			assign at_win_a_b2[gatw]  = at_win_a[gatw]  && en_post_lsu32[6];
			assign at_win_a_b3[gatw]  = at_win_a[gatw]  && en_post_lsu32[7];
			assign at_win_b_b0[gatw]  = at_win_b[gatw]  && en_post_lsu32[8];
			assign at_win_b_b1[gatw]  = at_win_b[gatw]  && en_post_lsu32[9];
			assign at_win_b_b2[gatw]  = at_win_b[gatw]  && en_post_lsu32[10];
			assign at_win_b_b3[gatw]  = at_win_b[gatw]  && en_post_lsu32[11];
		end
	endgenerate
	assign at_win_a_lo = at_win_a;
	assign at_win_a_hi = at_win_a;
	assign at_win_b_lo = at_win_b;
	assign at_win_b_hi = at_win_b;
	reg [ATOM_AW-1:0] at_ad_comb;
	reg [31:0] at_a_comb, at_b_comb;
	integer iat;
	always @(*) begin
		at_ad_comb = {ATOM_AW{1'b0}};
		at_a_comb  = 32'd0;
		at_b_comb  = 32'd0;
		for (iat = 0; iat < NG_AT; iat = iat + 1) begin
			if (at_win_ad_b0[iat]) at_ad_comb[7:0]   = at_ad_comb[7:0]   | at_gdat_ad[iat*ATOM_AW +: 8];
			if (at_win_ad_b1[iat]) at_ad_comb[14:8]  = at_ad_comb[14:8]  | at_gdat_ad[iat*ATOM_AW + 8 +: 7];
			if (at_win_ad_b2[iat]) at_ad_comb[22:15] = at_ad_comb[22:15] | at_gdat_ad[iat*ATOM_AW + 15 +: 8];
			if (at_win_ad_b3[iat]) at_ad_comb[ATOM_AW-1:23] = at_ad_comb[ATOM_AW-1:23] | at_gdat_ad[iat*ATOM_AW + 23 +: (ATOM_AW-23)];
			if (at_win_a_b0[iat])  at_a_comb[7:0]    = at_a_comb[7:0]    | at_gdat_a[iat*32 +: 8];
			if (at_win_a_b1[iat])  at_a_comb[15:8]   = at_a_comb[15:8]   | at_gdat_a[iat*32 + 8 +: 8];
			if (at_win_a_b2[iat])  at_a_comb[23:16]  = at_a_comb[23:16]  | at_gdat_a[iat*32 + 16 +: 8];
			if (at_win_a_b3[iat])  at_a_comb[31:24]  = at_a_comb[31:24]  | at_gdat_a[iat*32 + 24 +: 8];
			if (at_win_b_b0[iat])  at_b_comb[7:0]    = at_b_comb[7:0]    | at_gdat_b[iat*32 +: 8];
			if (at_win_b_b1[iat])  at_b_comb[15:8]   = at_b_comb[15:8]   | at_gdat_b[iat*32 + 8 +: 8];
			if (at_win_b_b2[iat])  at_b_comb[23:16]  = at_b_comb[23:16]  | at_gdat_b[iat*32 + 16 +: 8];
			if (at_win_b_b3[iat])  at_b_comb[31:24]  = at_b_comb[31:24]  | at_gdat_b[iat*32 + 24 +: 8];
		end
	end
	assign at_ad_w = at_ad_comb;
	assign at_a_w  = at_a_comb;
	assign at_b_w  = at_b_comb;
	assign at_valid = !sess_abort_out_r && at_valid_r;
	assign at_op = rsub;
	assign at_addr = at_addr_r;
	assign at_a = at_a_r;
	assign at_b = at_b_r;

	wire [6:0] rrd_p1;
	wire rrd_co_unused;
	am_add #(.W(7)) u_rrd_p1 (.a(rrd), .b(7'd1), .ci(1'b0), .s(rrd_p1), .co(rrd_co_unused));

	assign l_valid = !sess_abort_out_r && ((st == BEAT) || (st == BEAT2));
	assign l_warp = rwarp;
	assign l_grp = rgrp;
	assign l_rd = (st == BEAT2) ? rrd_p1 : rrd;
	assign l_data = (st == BEAT2) ? rdat_hi : res;
	assign l_lanes = lanes;
	assign l_wr = rst_w && !lsu_fault_r;
	assign l_last = (st == BEAT2) ? rlast : (beat_has_2nd ? 1'b0 : rlast);
	assign l_sbe = rsbe;
	assign l_cls = ATG_CLS_M;

	assign lsu_fault = !sess_abort_out_r && lsu_fault_pulse_r;
	assign lsu_fault_kind = lsu_fault_kind_r;
	assign lsu_fault_addr = lsu_fault_addr_r;
	assign lsu_fault_wr = lsu_fault_wr_r;
	assign lsu_fault_warp = lsu_fault_warp_r;

	wire unused_ok = &{1'b0, x_pc, x_info, x_uop, imm, dc_rsp_write, dc_rsp_tag, ratom,
		unused_ll_nz, lead_clr[LW], (NWARPS != 0), rm_r, ratomd64, is_uns_op,
		en_post_lsu_sa4, sa_lsu_ll_grp1};
endmodule

`default_nettype wire
