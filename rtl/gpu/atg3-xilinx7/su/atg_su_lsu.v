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
localparam [3:0] IDLE = 4'd0, LINE = 4'd1, WAIT = 4'd2, AREQ = 4'd3, AWAIT = 4'd4,
		BEAT = 4'd5, LINE_HIT = 4'd6, LINE_DAT = 4'd7, PREP = 4'd8, WAIT_MUX = 4'd9, LINE_DAT2 = 4'd10,
		LINE_DAT1 = 4'd11, PASS2 = 4'd12, BEAT2 = 4'd13, PREP2 = 4'd14;
	localparam [7:0] ATG_LSU_ATOMD64 = 8'd8;
	localparam [7:0] ATG_LSU_ATOMD64_A64 = 8'd9;

wire rst_p = !rst_n;
	reg [3:0] st;
wire [3:0] unit;
	wire [7:0] op;
	wire take_lsu_raw = !sess_abort && x_valid && (unit == ATG_UNIT_LSU) && (st == IDLE) && (op != ATG_LSU_FENCE);
wire [3:0] take_lsu_q;
wire prep_lsu_raw = (st == PREP);
wire prep_lsu_h0, prep_lsu_h1;
wire [3:0] op_ctl_b, op_ctl_c;
	genvar gtl;
	generate
		for (gtl = 0; gtl < 4; gtl = gtl + 1) begin : g_tk_q
			assign take_lsu_q[gtl] = take_lsu_raw;
		end
	endgenerate
	assign prep_lsu_h0 = prep_lsu_raw;
	assign prep_lsu_h1 = prep_lsu_raw;
	for (gtl = 0; gtl < 4; gtl = gtl + 1) begin : g_op_b
		assign op_ctl_b[gtl] = x_uop[ATG_UOP_OP + 4 + gtl];
		assign op_ctl_c[gtl] = x_uop[ATG_UOP_OP + 4 + gtl];
	end

reg [NPHYS-1:0] idle_r, prep_r;
reg at_valid_r;

reg [ADDR_W-3:0] at_addr_r;

reg [31:0] at_a_r, at_b_r;
wire [ADDR_W-3:0] at_ad_w;
wire [31:0] at_a_w, at_b_w;
	reg [31:0] rimm;
wire [DW-1:0] radr, rdat, rcmp, res, radr_hi, rdat_hi, x_adr_hi;
	reg rld64, rsd64, ra64, ratom64, ratomd64;
	reg [2:0] rm_r;
	reg [NPHYS-1:0] side_r;
reg lsu_fault_r, lsu_fault_pulse_r, lsu_fault_wr_r;
reg [7:0] lsu_fault_kind_r;
reg [63:0] lsu_fault_addr_r;
reg [WARP_W-1:0] lsu_fault_warp_r;

reg [NPHYS-1:0] pend, pend_a, pend_b, pend_be;
	reg [NPHYS-1:0] pend_clr, pend_at_ad, pend_at_a, pend_at_b;
	reg [NPHYS-1:0] pend_ll0, pend_ll1, pend_ll2, pend_ll3;

reg [NPHYS-1:0] lhit, lhit_a, lhit_b, lhit_be;
	reg [NPHYS-1:0] lanes, cur;
	reg [NPHYS-1:0] cur_p0, cur_p1, cur_ll0, cur_ll1, cur_ll2, cur_ll3;
	reg [3:0] st_idle_rep, st_wait_rep, st_areq_rep;
	reg rwr, rst_w, ratom;
	reg [3:0] rsub;
reg [6:0] rrd;
reg [WARP_W-1:0] rwarp;
reg [GRP_W-1:0] rgrp;
reg rlast;
reg [SBE_W:0] rsbe;
localparam LA_LO = LA_W / 2;
localparam LA_HI = LA_W - LA_LO;
	reg [LA_LO-1:0] cline_lo;
	reg [LA_HI-1:0] cline_hi;

reg [LA_LO-1:0] dc_line_lo_r;

reg [LA_HI-1:0] dc_line_hi_r;
wire [LA_W-1:0] cline = {cline_hi, cline_lo};
wire [LA_W-1:0] dc_line_r = {dc_line_hi_r, dc_line_lo_r};
wire [LINE_BYTES-1:0] cbe;
wire [LB-1:0] cwd;
wire [LB-1:0] cbe_unused_r;
reg [LB-1:0] dc_rdata_r;
reg dc_err_r;
localparam integer NG_ERR = (NPHYS >= 4) ? (NPHYS / 4) : 1;
	reg [NG_ERR-1:0] dc_err_g_r;
wire dc_rdata_we_raw = (st == WAIT) && dc_rsp_valid;
wire [3:0] dc_rdata_we_g;
wire [2*WPL-1:0] dc_rdata_we;
wire dc_rsp_hit_ctl;
	genvar grdw, grdg;
	generate
		for (grdg = 0; grdg < 4; grdg = grdg + 1) begin : g_dcrd_g
			assign dc_rdata_we_g[grdg] = dc_rdata_we_raw;
		end
		for (grdw = 0; grdw < 2 * WPL; grdw = grdw + 1) begin : g_dcrd_we
			assign dc_rdata_we[grdw] = dc_rdata_we_g[(grdw * 4) / (2 * WPL)];
		end
	endgenerate
	assign dc_rsp_hit_ctl = dc_rdata_we_raw;
	integer grd;
	always @(posedge clk) begin
		for (grd = 0; grd < 2 * WPL; grd = grd + 1)
			if (dc_rdata_we[grd])
				dc_rdata_r[grd*16 +: 16] <= dc_rsp_rdata[grd*16 +: 16];
	end
	reg [LW-1:0] ali;
reg inv_q;

assign unit = x_uop[ATG_UOP_UNIT +: 4];
assign op = x_uop[ATG_UOP_OP +: 8];
	wire mine = !sess_abort && x_valid && unit == ATG_UNIT_LSU;
	wire is_lw_op     = (op == ATG_LSU_LW) || (op == ATG_LSU_LD64);
	wire is_sw_op     = (op == ATG_LSU_SW) || (op == ATG_LSU_SD64);
	wire is_atomd64_op = (ENABLE_INT64_ATOMIC != 0) && ((op == ATG_LSU_ATOMD64) || (op == ATG_LSU_ATOMD64_A64));
	wire is_atom_op   = (op == ATG_LSU_ATOM) || (op == ATG_LSU_ATOM64) || is_atomd64_op;
	wire is_a64_op    = (ADDR_W > 32) && ((op == ATG_LSU_ATOM64) || (op == ATG_LSU_ATOMD64_A64) || ((is_lw_op || is_sw_op) && (x_uop[ATG_UOP_SUB +: 2] == 2'd2)));
	wire needs_pass2  = ((op == ATG_LSU_SD64) && is_a64_op) || (((op == ATG_LSU_ATOM64) || (op == ATG_LSU_ATOMD64_A64)) && (x_uop[ATG_UOP_SUB +: 4] == 4'd10));
	wire is_b_op      = (ENABLE_STORAGE_8BIT != 0) && !rld64 && !rsd64 && !ratom && (rm_r[1:0] == 2'd0);
	wire is_h_op      = (ENABLE_STORAGE_16BIT != 0) && !rld64 && !rsd64 && !ratom && (rm_r[1:0] == 2'd1);
	wire is_uns_op    = rm_r[2];
wire take;
wire [3:0] st_ldat_g, st_ldat1_g, st_ldat2_g;
wire dc_rsp_valid_pend, dc_rsp_valid_pend_0, dc_rsp_valid_pend_1, dc_rsp_valid_pend_2, dc_rsp_valid_pend_3, dc_rsp_valid_pend_4, dc_rsp_valid_pend_5, dc_rsp_valid_pend_6, dc_rsp_valid_pend_7;
wire st_idle_take_0, st_idle_take_1, st_idle_take_2, st_idle_take_3, st_idle_take_4, st_idle_take_5, st_idle_take_6, st_idle_take_7;
wire areq_clr_0, areq_clr_1, areq_clr_2, areq_clr_3, areq_clr_4, areq_clr_5, areq_clr_6, areq_clr_7;
wire idle_is_atom_0, idle_is_atom_1;
	genvar gldg;
	generate
		for (gldg = 0; gldg < 4; gldg = gldg + 1) begin : g_st_ldat_g
			assign st_ldat_g[gldg] = st == LINE_DAT;
			assign st_ldat1_g[gldg] = st == LINE_DAT1;
			assign st_ldat2_g[gldg] = st == LINE_DAT2;
		end
	endgenerate
	assign take = take_lsu_raw;
	assign dc_rsp_valid_pend = dc_rdata_we_raw;
	assign dc_rsp_valid_pend_0 = dc_rsp_valid_pend;
	assign dc_rsp_valid_pend_1 = dc_rsp_valid_pend;
	assign dc_rsp_valid_pend_2 = dc_rsp_valid_pend;
	assign dc_rsp_valid_pend_3 = dc_rsp_valid_pend;
	assign dc_rsp_valid_pend_4 = dc_rsp_valid_pend;
	assign dc_rsp_valid_pend_5 = dc_rsp_valid_pend;
	assign st_idle_take_0 = st == IDLE && take;
	assign st_idle_take_1 = st == IDLE && take;
	assign st_idle_take_2 = st == IDLE && take;
	assign st_idle_take_3 = st == IDLE && take;
	assign st_idle_take_4 = st == IDLE && take;
	assign st_idle_take_5 = st == IDLE && take;
	assign areq_clr_0 = st == AREQ && at_valid_r && at_ready;
	assign areq_clr_1 = st == AREQ && at_valid_r && at_ready;
	assign areq_clr_2 = st == AREQ && at_valid_r && at_ready;
	assign areq_clr_3 = st == AREQ && at_valid_r && at_ready;
	assign areq_clr_4 = st == AREQ && at_valid_r && at_ready;
	assign areq_clr_5 = st == AREQ && at_valid_r && at_ready;
	assign idle_is_atom_0 = is_atom_op;
	assign idle_is_atom_1 = is_atom_op;
	wire [31:0] imm = x_uop[ATG_UOP_IMM +: 32];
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
	wire [NPHYS-1:0] wb_mask = use_exec_wb_raw ? x_mask[NPHYS-1:0] : x_mask[2*NPHYS-1:NPHYS];
	wire use_exec = use_exec_req_raw;
wire [NPHYS-1:0] amask = use_exec ? x_mask[NPHYS-1:0] : x_mask[2*NPHYS-1:NPHYS];
assign x_ready = (st == IDLE) || (st == PASS2);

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
	wire [LW:0] lead     = pend_nz     ? {1'b0, ~pend_rev_n}     : NPHYS[LW:0];
	wire [LW:0] lead_clr = pend_clr_nz ? {1'b0, ~pend_clr_rev_n} : NPHYS[LW:0];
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
wire [NPHYS-1:0] pend_ll0_rev, pend_ll1_rev, pend_ll2_rev, pend_ll3_rev;
	generate
		for (gpl = 0; gpl < NPHYS; gpl = gpl + 1) begin : g_pend_ll_rev
		assign pend_ll0_rev[gpl] = pend_ll0[NPHYS - 1 - gpl];
		assign pend_ll1_rev[gpl] = pend_ll1[NPHYS - 1 - gpl];
		assign pend_ll2_rev[gpl] = pend_ll2[NPHYS - 1 - gpl];
		assign pend_ll3_rev[gpl] = pend_ll3[NPHYS - 1 - gpl];
		end
	endgenerate
wire [LW-1:0] pend_ll0_n, pend_ll1_n, pend_ll2_n, pend_ll3_n;
wire pend_ll0_nz, pend_ll1_nz, pend_ll2_nz, pend_ll3_nz;
	am_msb #(.W(NPHYS), .SW(LW)) u_lsu_ll0 (.a(pend_ll0_rev), .n(pend_ll0_n), .nz(pend_ll0_nz));
	am_msb #(.W(NPHYS), .SW(LW)) u_lsu_ll1 (.a(pend_ll1_rev), .n(pend_ll1_n), .nz(pend_ll1_nz));
	am_msb #(.W(NPHYS), .SW(LW)) u_lsu_ll2 (.a(pend_ll2_rev), .n(pend_ll2_n), .nz(pend_ll2_nz));
	am_msb #(.W(NPHYS), .SW(LW)) u_lsu_ll3 (.a(pend_ll3_rev), .n(pend_ll3_n), .nz(pend_ll3_nz));
wire [LW-1:0] lead_ll0 = ~pend_ll0_n;
wire [LW-1:0] lead_ll1 = ~pend_ll1_n;
wire [LW-1:0] lead_ll2 = ~pend_ll2_n;
wire [LW-1:0] lead_ll3 = ~pend_ll3_n;
wire [LA_W-1:0] lline = {
		radr64[lead_ll3*64 + LINE_SHIFT + LL_Q0 + LL_Q1 + LL_Q2 +: LL_Q3],
		radr64[lead_ll2*64 + LINE_SHIFT + LL_Q0 + LL_Q1         +: LL_Q2],
		radr64[lead_ll1*64 + LINE_SHIFT + LL_Q0                 +: LL_Q1],
		radr64[lead_ll0*64 + LINE_SHIFT                         +: LL_Q0]
	};
wire unused_ll_nz = &{1'b0, pend_ll0_nz, pend_ll1_nz, pend_ll2_nz, pend_ll3_nz};

	/* The next atomic lane. */
wire [LW:0] anext = lead;

	/* The lanes' addresses: registered radr + rimm in PREP (avoids opd+adder in IDLE). */
localparam N_LEQ = (LA_W + 2) / 3;
wire [DW-1:0] x_adr;
wire [63:0] va_hi_mask = (ADDR_W >= 64) ? 64'd0 : ({64{1'b1}} << ADDR_W);
wire [NPHYS-1:0] x_range_bad;
wire [NPHYS*WW-1:0] rwo_wr_a_bus, rwo_wr_b_bus, rwo_wr_be_bus;
	wire [NPHYS*2-1:0] rbo_wr_bus;

wire at_err_l [0:NPHYS-1];
	genvar gop_l;
	generate
	for (gop_l = 0; gop_l < NPHYS; gop_l = gop_l + 1) begin : g_buf_opl
		assign at_err_l[gop_l] = at_error;
	end
	endgenerate

	genvar la, gh, gleq, gl;
	generate
		for (la = 0; la < NPHYS; la = la + 1) begin : g_adr
		wire co_lo;
			am_add #(.W(32)) u_adr (.a(radr[la*32 +: 32]), .b(rimm),
				.ci(1'b0), .s(x_adr[la*32 +: 32]), .co(co_lo));
		wire rimm_sign = rimm[31];
		wire [31:0] x_adr_hi0, x_adr_hi1;
		wire co_hi0_unused, co_hi1_unused;
			am_add #(.W(32)) u_adr_hi0 (.a(rcmp[la*32 +: 32]), .b({32{rimm_sign}}),
				.ci(1'b0), .s(x_adr_hi0), .co(co_hi0_unused));
			am_add #(.W(32)) u_adr_hi1 (.a(rcmp[la*32 +: 32]), .b({32{rimm_sign}}),
				.ci(1'b1), .s(x_adr_hi1), .co(co_hi1_unused));
		assign x_adr_hi[la*32 +: 32] = co_lo ? x_adr_hi1 : x_adr_hi0;
		wire hi0_oob = ((x_adr_hi0 & va_hi_mask[63:32]) != 32'd0);
		wire hi1_oob = ((x_adr_hi1 & va_hi_mask[63:32]) != 32'd0);
		wire lo_oob  = ((x_adr[la*32 +: 32] & va_hi_mask[31:0]) != 32'd0);
		assign x_range_bad[la] = lo_oob || (co_lo ? hi1_oob : hi0_oob);
		wire co_hi_unused = co_hi0_unused | co_hi1_unused;
			wire [N_LEQ-1:0] leq_g;
			for (gleq = 0; gleq < N_LEQ; gleq = gleq + 1) begin : g_leq
			localparam LB_B = gleq * 3;
			localparam LW_C = (LB_B + 3 <= LA_W) ? 3 : (LA_W - LB_B);
			assign leq_g[gleq] = (radr64[la*64 + LINE_SHIFT + LB_B +: LW_C] == cline[LB_B +: LW_C]);
			end
			wire leq_lo = &leq_g[N_LEQ/2-1:0];
			wire leq_hi = &leq_g[N_LEQ-1:N_LEQ/2];
		assign line_eq[la] = leq_lo && leq_hi;

		wire take_lsu_h = take_lsu_q[(la * 4) / NPHYS];
		wire prep_lsu_h = (la < NPHYS/2) ? prep_lsu_h0 : prep_lsu_h1;
		wire prep_wo, prep_adr_h, take_byte_l;
			assign take_byte_l = take_lsu_h;
			assign prep_wo = prep_lsu_h;
			assign prep_adr_h = prep_lsu_h;

		reg [WW-1:0] rwo_rd_0, rwo_rd_1, rwo_rd_2, rwo_rd_3, rwo_wr_a, rwo_wr_b, rwo_wr_be;
			reg [1:0] rbo_rd, rbo_wr;
		wire prep_wo_0 = prep_wo;
		wire prep_wo_1 = prep_wo;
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
			wire [31:0] rsel_ext =
				is_b_op ? (is_uns_op ? {24'd0, rsel_b8}  : {{24{rsel_b8[7]}},   rsel_b8}) :
				is_h_op ? (is_uns_op ? {16'd0, rsel_h16} : {{16{rsel_h16[15]}}, rsel_h16}) :
				rsel_word;

		wire at_err_la0, at_err_la1;
			assign at_err_la0 = at_err_l[la];
			assign at_err_la1 = at_err_l[la];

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
				reg [7:0] radr_h, rdat_h, rcmp_h, res_h, radr_hi_h, rdat_hi_h;
			wire dc_we_h_raw = (st == WAIT_MUX) && cur[la];
			wire dc_we_h, dc_err_h;
			wire dc_err_src = dc_err_g_r[la / 4];
			wire at_we_h = (st == AWAIT) && at_rsp_valid && (ali == la[LW-1:0]);
			wire at_err_h = (gh < 2) ? at_err_la0 : at_err_la1;
			wire take_radr_h, take_rdat_h, take_rcmp_h, take_res_h, prep_adr_s;
			wire take_rd_h, take_cr_h;
				assign take_rd_h = take_byte_l;
				assign take_cr_h = take_byte_l;
				assign dc_we_h = dc_we_h_raw;
				assign dc_err_h = dc_err_src;
			assign take_radr_h = take_rd_h;
			assign take_rdat_h = take_rd_h;
			assign take_rcmp_h = take_cr_h;
			assign take_res_h  = take_cr_h;
			assign prep_adr_s  = prep_adr_h;
				always @(posedge clk) begin
					if (take_radr_h)
						radr_h <= x_a[la*32 + gh*8 +: 8];
					else if (prep_adr_s)
						radr_h <= x_adr[la*32 + gh*8 +: 8];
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
					if (take_radr_h)
						radr_hi_h <= 8'd0;
					else if (prep_adr_s)
						radr_hi_h <= ra64 ? x_adr_hi[la*32 + gh*8 +: 8] : 8'd0;
					if (take_res_h) begin
						res_h <= 8'd0;
					end else if (dc_we_h) begin
						res_h <= dc_err_h ? 8'd0 : rsel_h_ext;
					end else if (at_we_h) begin
						res_h <= at_err_h ? 8'd0 : at_old[gh*8 +: 8];
					end
				end
			assign radr[la*32 + gh*8 +: 8] = radr_h;
			assign rdat[la*32 + gh*8 +: 8] = rdat_h;
			assign rcmp[la*32 + gh*8 +: 8] = rcmp_h;
			assign res[la*32 + gh*8 +: 8]  = res_h;
			assign radr_hi[la*32 + gh*8 +: 8] = radr_hi_h;
			assign rdat_hi[la*32 + gh*8 +: 8] = rdat_hi_h;
			end
		end
		for (la = 0; la < LB / 16; la = la + 1) begin : g_cwd_sl
		localparam W_IDX = la / 2;
		localparam H_IDX = la % 2;
			localparam [1:0] B0_IDX = (H_IDX == 0) ? 2'd0 : 2'd2;
			localparam [1:0] B1_IDX = (H_IDX == 0) ? 2'd1 : 2'd3;
		wire [DW-1:0] wdat_w = (rsd64 && ((W_IDX % 2) != 0)) ? rdat_hi : rdat;
			wire [NPHYS-1:0] hit_raw_0, hit_raw_1;
			for (gl = 0; gl < NPHYS; gl = gl + 1) begin : g_sl_hit
			wire [WW-1:0] wo_g = (H_IDX == 0) ? rwo_wr_a_bus[gl*WW +: WW] : rwo_wr_b_bus[gl*WW +: WW];
				wire [1:0] bo_g = rbo_wr_bus[gl*2 +: 2];
			wire lh_g = (H_IDX == 0) ? lhit_a[gl] : lhit_b[gl];
			wire pd_g = (H_IDX == 0) ? pend_a[gl] : pend_b[gl];
				wire w_hit_g = pd_g && lh_g && (rsd64 ? (wo_g[WW-1:1] == W_IDX[WW-1:1]) : (wo_g == W_IDX[WW-1:0]));
				assign hit_raw_0[gl] = w_hit_g && (is_b_op ? (bo_g == B0_IDX) : is_h_op ? (bo_g[1] == B0_IDX[1]) : 1'b1);
				assign hit_raw_1[gl] = w_hit_g && (is_b_op ? (bo_g == B1_IDX) : is_h_op ? (bo_g[1] == B1_IDX[1]) : 1'b1);
			end

		reg [NPHYS-1:0] sl_hit_0_r, sl_hit_1_r;
		wire sl_hit_we_0, sl_hit_we_1;
			assign sl_hit_we_0 = st_ldat_g[la / 8];
			assign sl_hit_we_1 = st_ldat_g[la / 8];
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
					wire [7:0] wd0_l3 = (is_b_op || is_h_op) ? rdat[(B+3)*32 +: 8] : wdat_w[(B+3)*32 + H_IDX*16 +: 8];
					wire [7:0] wd0_l2 = (is_b_op || is_h_op) ? rdat[(B+2)*32 +: 8] : wdat_w[(B+2)*32 + H_IDX*16 +: 8];
					wire [7:0] wd0_l1 = (is_b_op || is_h_op) ? rdat[(B+1)*32 +: 8] : wdat_w[(B+1)*32 + H_IDX*16 +: 8];
					wire [7:0] wd0_l0 = (is_b_op || is_h_op) ? rdat[(B+0)*32 +: 8] : wdat_w[(B+0)*32 + H_IDX*16 +: 8];
					wire [7:0] wd1_l3 = is_b_op ? rdat[(B+3)*32 +: 8] : is_h_op ? rdat[(B+3)*32 + 8 +: 8] : wdat_w[(B+3)*32 + H_IDX*16 + 8 +: 8];
					wire [7:0] wd1_l2 = is_b_op ? rdat[(B+2)*32 +: 8] : is_h_op ? rdat[(B+2)*32 + 8 +: 8] : wdat_w[(B+2)*32 + H_IDX*16 + 8 +: 8];
					wire [7:0] wd1_l1 = is_b_op ? rdat[(B+1)*32 +: 8] : is_h_op ? rdat[(B+1)*32 + 8 +: 8] : wdat_w[(B+1)*32 + H_IDX*16 + 8 +: 8];
					wire [7:0] wd1_l0 = is_b_op ? rdat[(B+0)*32 +: 8] : is_h_op ? rdat[(B+0)*32 + 8 +: 8] : wdat_w[(B+0)*32 + H_IDX*16 + 8 +: 8];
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
							if (sl_hit_0_r[il]) d0 = (is_b_op || is_h_op) ? rdat[il*32 +: 8] : wdat_w[il*32 + H_IDX*16 +: 8];
							if (sl_hit_1_r[il]) d1 = is_b_op ? rdat[il*32 +: 8] : is_h_op ? rdat[il*32 + 8 +: 8] : wdat_w[il*32 + H_IDX*16 + 8 +: 8];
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

		reg [NG_CWD-1:0]   grp_win_0_r, grp_win_1_r;

		reg [NG_CWD*8-1:0] grp_dat_0_r, grp_dat_1_r;
		wire cwd_dat_we_0a, cwd_dat_we_0b, cwd_dat_we_1a, cwd_dat_we_1b;
		wire cwd_dat_we_0, cwd_dat_we_1;
			assign cwd_dat_we_0 = st_ldat1_g[la / 8];
			assign cwd_dat_we_1 = st_ldat1_g[la / 8];
		assign cwd_dat_we_0a = cwd_dat_we_0;
		assign cwd_dat_we_0b = cwd_dat_we_0;
		assign cwd_dat_we_1a = cwd_dat_we_1;
		assign cwd_dat_we_1b = cwd_dat_we_1;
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

		reg [15:0] cwd_sl;
		wire cwd_we_sl;
			assign cwd_we_sl = st_ldat2_g[la / 8];
			always @(posedge clk)
				if (cwd_we_sl)
					cwd_sl <= lwd_sl;
		assign cwd[la*16 +: 16] = cwd_sl;
		end
		for (la = 0; la < LINE_BYTES / 16; la = la + 1) begin : g_cbe_sl
		wire [15:0] lbe_sl;
			for (gh = 0; gh < 4; gh = gh + 1) begin : g_cbe_w
			localparam W_IDX = la * 4 + gh;

			wire [NPHYS-1:0] be_hit;
				wire [NPHYS-1:0] be_hit_b0, be_hit_b1, be_hit_b2, be_hit_b3;
				for (gl = 0; gl < NPHYS; gl = gl + 1) begin : g_be_l
					wire [1:0] bo_be = rbo_wr_bus[gl*2 +: 2];
				assign be_hit[gl] = pend_be[gl] && lhit_be[gl] && (rsd64 ? (rwo_wr_be_bus[gl*WW + 1 +: (WW > 1 ? WW-1 : 1)] == W_IDX[WW-1:1]) : (rwo_wr_be_bus[gl*WW +: WW] == W_IDX[WW-1:0]));
					assign be_hit_b0[gl] = be_hit[gl] && (is_b_op ? (bo_be == 2'd0) : is_h_op ? !bo_be[1] : 1'b1);
					assign be_hit_b1[gl] = be_hit[gl] && (is_b_op ? (bo_be == 2'd1) : is_h_op ? !bo_be[1] : 1'b1);
					assign be_hit_b2[gl] = be_hit[gl] && (is_b_op ? (bo_be == 2'd2) : is_h_op ?  bo_be[1] : 1'b1);
					assign be_hit_b3[gl] = be_hit[gl] && (is_b_op ? (bo_be == 2'd3) : is_h_op ?  bo_be[1] : 1'b1);
				end

				assign lbe_sl[gh*4 +: 4] = {|be_hit_b3, |be_hit_b2, |be_hit_b1, |be_hit_b0};
			end

		reg [15:0] lbe_sl_r;

		reg [15:0] cbe_sl;
		wire lbe_we_sl, cbe_we_sl, rwr_sl;
			assign lbe_we_sl = st_ldat_g[la & 3];
			assign cbe_we_sl = st_ldat2_g[la & 3];
			assign rwr_sl = rwr;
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

wire at_cap_ce_raw = ((st == PREP) && (lanes != {NPHYS{1'b0}}) && ratom) || (st == AWAIT);
wire at_ad_ce_lo, at_ad_ce_hi, at_a_ce_lo, at_a_ce_hi, at_b_ce_b0, at_b_ce_b1, at_b_ce_b2, at_b_ce_b3;
	assign at_ad_ce_lo = at_cap_ce_raw;
	assign at_ad_ce_hi = at_cap_ce_raw;
	assign at_a_ce_lo = at_cap_ce_raw;
	assign at_a_ce_hi = at_cap_ce_raw;
	assign at_b_ce_b0 = at_cap_ce_raw;
	assign at_b_ce_b1 = at_cap_ce_raw;
	assign at_b_ce_b2 = at_cap_ce_raw;
	assign at_b_ce_b3 = at_cap_ce_raw;

wire lsu_idle_ce_raw = !rst_p && (st == IDLE && take);
wire lsu_idle_ce_a, lsu_idle_ce_b, lsu_idle_ce_imm0a, lsu_idle_ce_imm0b, lsu_idle_ce_imm1a, lsu_idle_ce_imm1b;
	assign lsu_idle_ce_a = lsu_idle_ce_raw;
	assign lsu_idle_ce_b = lsu_idle_ce_raw;
	assign lsu_idle_ce_imm0a = lsu_idle_ce_raw;
	assign lsu_idle_ce_imm0b = lsu_idle_ce_raw;
	assign lsu_idle_ce_imm1a = lsu_idle_ce_raw;
	assign lsu_idle_ce_imm1b = lsu_idle_ce_raw;
wire line_ce_raw = !rst_p && (st == LINE) && (lead != NPHYS[LW:0]);
wire line_ce_0, line_ce_1, line_ce_2, line_ce_3, line_ce_0a, line_ce_3a;
	assign line_ce_0 = line_ce_raw;
	assign line_ce_0a = line_ce_raw;
	assign line_ce_1 = line_ce_raw;
	assign line_ce_2 = line_ce_raw;
	assign line_ce_3 = line_ce_raw;
	assign line_ce_3a = line_ce_raw;
wire line_hit_ce = !rst_p && (st == LINE_HIT);
wire line_hit_ce_0, line_hit_ce_1;
	assign line_hit_ce_0 = line_hit_ce;
	assign line_hit_ce_1 = line_hit_ce;

	function [NPHYS-1:0] prio_1h_clr;
	input [NPHYS-1:0] p;
		integer pk;
		begin
			prio_1h_clr[0] = p[0];
			for (pk = 1; pk < NPHYS; pk = pk + 1)
				prio_1h_clr[pk] = p[pk] && !( |(p & ((1 << pk) - 1)) );
		end
	endfunction

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			pend       <= {NPHYS{1'b0}};
			pend_a     <= {NPHYS{1'b0}};
		end else if (sess_abort) begin
			pend       <= {NPHYS{1'b0}};
			pend_a     <= {NPHYS{1'b0}};
		end else if (st_idle_take_0) begin
			pend       <= amask;
			pend_a     <= amask;
		end else if (dc_rsp_valid_pend_0) begin
			pend       <= pend & ~cur;
			pend_a     <= pend_a & ~cur;
		end else if (areq_clr_0) begin
			pend       <= pend   & ~prio_1h_clr(pend);
			pend_a     <= pend_a & ~prio_1h_clr(pend_a);
		end
	end

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			pend_b     <= {NPHYS{1'b0}};
			pend_be    <= {NPHYS{1'b0}};
		end else if (sess_abort) begin
			pend_b     <= {NPHYS{1'b0}};
			pend_be    <= {NPHYS{1'b0}};
		end else if (st_idle_take_4) begin
			pend_b     <= amask;
			pend_be    <= amask;
		end else if (dc_rsp_valid_pend_4) begin
			pend_b     <= pend_b & ~cur;
			pend_be    <= pend_be & ~cur;
		end else if (areq_clr_4) begin
			pend_b     <= pend_b  & ~prio_1h_clr(pend_b);
			pend_be    <= pend_be & ~prio_1h_clr(pend_be);
		end
	end

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			pend_clr   <= {NPHYS{1'b0}};
			pend_at_ad <= {NPHYS{1'b0}};
		end else if (sess_abort) begin
			pend_clr   <= {NPHYS{1'b0}};
			pend_at_ad <= {NPHYS{1'b0}};
		end else if (st_idle_take_1) begin
			pend_clr   <= amask;
			pend_at_ad <= amask;
		end else if (dc_rsp_valid_pend_1) begin
			pend_clr   <= pend_clr & ~cur;
			pend_at_ad <= pend_at_ad & ~cur;
		end else if (areq_clr_1) begin
			pend_clr   <= pend_clr   & ~prio_1h_clr(pend_clr);
			pend_at_ad <= pend_at_ad & ~prio_1h_clr(pend_at_ad);
		end
	end

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			pend_at_a  <= {NPHYS{1'b0}};
			pend_at_b  <= {NPHYS{1'b0}};
		end else if (sess_abort) begin
			pend_at_a  <= {NPHYS{1'b0}};
			pend_at_b  <= {NPHYS{1'b0}};
		end else if (st_idle_take_5) begin
			pend_at_a  <= amask;
			pend_at_b  <= amask;
		end else if (dc_rsp_valid_pend_5) begin
			pend_at_a  <= pend_at_a & ~cur;
			pend_at_b  <= pend_at_b & ~cur;
		end else if (areq_clr_5) begin
			pend_at_a  <= pend_at_a & ~prio_1h_clr(pend_at_a);
			pend_at_b  <= pend_at_b & ~prio_1h_clr(pend_at_b);
		end
	end

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			pend_ll0 <= {NPHYS{1'b0}};
			pend_ll1 <= {NPHYS{1'b0}};
		end else if (sess_abort) begin
			pend_ll0 <= {NPHYS{1'b0}};
			pend_ll1 <= {NPHYS{1'b0}};
		end else if (st_idle_take_2) begin
			pend_ll0 <= amask;
			pend_ll1 <= amask;
		end else if (dc_rsp_valid_pend_2) begin
			pend_ll0 <= pend_ll0 & ~cur;
			pend_ll1 <= pend_ll1 & ~cur;
		end else if (areq_clr_2) begin
			pend_ll0 <= pend_ll0 & ~prio_1h_clr(pend_ll0);
			pend_ll1 <= pend_ll1 & ~prio_1h_clr(pend_ll1);
		end
	end

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			pend_ll2 <= {NPHYS{1'b0}};
			pend_ll3 <= {NPHYS{1'b0}};
		end else if (sess_abort) begin
			pend_ll2 <= {NPHYS{1'b0}};
			pend_ll3 <= {NPHYS{1'b0}};
		end else if (st_idle_take_3) begin
			pend_ll2 <= amask;
			pend_ll3 <= amask;
		end else if (dc_rsp_valid_pend_3) begin
			pend_ll2 <= pend_ll2 & ~cur;
			pend_ll3 <= pend_ll3 & ~cur;
		end else if (areq_clr_3) begin
			pend_ll2 <= pend_ll2 & ~prio_1h_clr(pend_ll2);
			pend_ll3 <= pend_ll3 & ~prio_1h_clr(pend_ll3);
		end
	end

	/* Alignment & VA range fault check in PREP, of the lanes that make the
	 * access (side_r, the registered amask). */
reg [NPHYS-1:0] prep_align_bad, prep_range_bad;
reg prep_any_fault;
reg [7:0] prep_fault_kind;
reg [63:0] prep_fault_addr;
	integer fl_i;
wire [DW-1:0] chk_adr_lo = x_adr;
wire [DW-1:0] chk_adr_hi = x_adr_hi;
	always @(*) begin
		prep_align_bad = {NPHYS{1'b0}};
		prep_range_bad = {NPHYS{1'b0}};
		prep_any_fault = 1'b0;
		prep_fault_kind = 8'd0;
		prep_fault_addr = 64'd0;
		for (fl_i = NPHYS - 1; fl_i >= 0; fl_i = fl_i - 1) begin
			if (lanes[fl_i] && side_r[fl_i]) begin
				prep_align_bad[fl_i] =
					is_b_op ? 1'b0 :
					is_h_op ? chk_adr_lo[fl_i*32] :
					(rld64 || rsd64 || ratomd64) ? (chk_adr_lo[fl_i*32 +: 3] != 3'd0) :
					(chk_adr_lo[fl_i*32 +: 2] != 2'd0);
				prep_range_bad[fl_i] = ra64 && x_range_bad[fl_i];
				if (prep_align_bad[fl_i] || prep_range_bad[fl_i]) begin
					prep_any_fault = 1'b1;
					prep_fault_kind = prep_align_bad[fl_i] ? 8'd10 : 8'd9;
					prep_fault_addr = {ra64 ? chk_adr_hi[fl_i*32 +: 32] : 32'd0, chk_adr_lo[fl_i*32 +: 32]};
				end
			end
		end
	end

	/* Forward declaration of req_taken for sess_abort WAIT drain. */
	reg req_taken;

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			rld64 <= 1'b0;
			rsd64 <= 1'b0;
			ra64 <= 1'b0;
			ratom64 <= 1'b0;
			ratomd64 <= 1'b0;
			rm_r <= 3'd2;
			side_r <= {NPHYS{1'b0}};
			lsu_fault_r <= 1'b0;
			lsu_fault_pulse_r <= 1'b0;
			lsu_fault_wr_r <= 1'b0;
			lsu_fault_kind_r <= 8'd0;
			lsu_fault_addr_r <= 64'd0;
			lsu_fault_warp_r <= {WARP_W{1'b0}};
			rimm <= 32'd0;
			dc_err_g_r <= {NG_ERR{1'b0}};
			st <= IDLE;
			st_idle_rep <= 4'hF;
			st_wait_rep <= 4'd0;
			st_areq_rep <= 4'd0;
			idle_r <= {NPHYS{1'b1}};
			prep_r <= {NPHYS{1'b0}};
			at_valid_r <= 1'b0;
			at_addr_r <= {(ADDR_W-2){1'b0}};
			at_a_r <= 32'd0;
			at_b_r <= 32'd0;
			inv_q <= 1'b0;
			ali <= {LW{1'b0}};
			rwr <= 1'b0;
			ratom <= 1'b0;
			rst_w <= 1'b0;
			rsub <= 4'd0;
			lanes <= {NPHYS{1'b0}};
			rrd <= 7'd0;
			rwarp <= {WARP_W{1'b0}};
			rgrp <= {GRP_W{1'b0}};
			rlast <= 1'b0;
			rsbe <= {(SBE_W+1){1'b0}};
			cline_lo <= {LA_LO{1'b0}};
			cline_hi <= {LA_HI{1'b0}};
			dc_line_lo_r <= {LA_LO{1'b0}};
			dc_line_hi_r <= {LA_HI{1'b0}};
			lhit <= {NPHYS{1'b0}};
			lhit_a <= {NPHYS{1'b0}};
			lhit_b <= {NPHYS{1'b0}};
			lhit_be <= {NPHYS{1'b0}};
			cur <= {NPHYS{1'b0}};
			cur_p0 <= {NPHYS{1'b0}};
			cur_p1 <= {NPHYS{1'b0}};
			cur_ll0 <= {NPHYS{1'b0}};
			cur_ll1 <= {NPHYS{1'b0}};
			cur_ll2 <= {NPHYS{1'b0}};
			cur_ll3 <= {NPHYS{1'b0}};
			dc_err_r <= 1'b0;
		end else if (sess_abort) begin
			lsu_fault_pulse_r <= 1'b0;
			inv_q <= 1'b0;
			at_valid_r <= 1'b0;
			prep_r <= {NPHYS{1'b0}};
			if ((st == WAIT) && req_taken) begin
				if (dc_rsp_valid) begin
					st          <= IDLE;
			st_idle_rep <= 4'hF;
			st_wait_rep <= 4'd0;
			st_areq_rep <= 4'd0;
					idle_r      <= {NPHYS{1'b1}};
		end
			end else if (st == AWAIT) begin
				if (at_rsp_valid) begin
					st          <= IDLE;
					st_idle_rep <= 4'hF;
					st_wait_rep <= 4'd0;
					st_areq_rep <= 4'd0;
					idle_r      <= {NPHYS{1'b1}};
	end
			end else begin
				st          <= IDLE;
					st_idle_rep <= 4'hF;
					st_wait_rep <= 4'd0;
					st_areq_rep <= 4'd0;
				idle_r      <= {NPHYS{1'b1}};
		end
		end else begin
			if (lsu_idle_ce_imm0a)
				rimm[7:0] <= idle_is_atom_0 ? 8'd0 : imm[7:0];
			if (lsu_idle_ce_imm0b)
				rimm[15:8] <= idle_is_atom_0 ? 8'd0 : imm[15:8];
			if (lsu_idle_ce_imm1a)
				rimm[23:16] <= idle_is_atom_1 ? 8'd0 : imm[23:16];
			if (lsu_idle_ce_imm1b)
				rimm[31:24] <= idle_is_atom_1 ? 8'd0 : imm[31:24];
			if (lsu_idle_ce_a) begin
				rwr <= is_sw_op;
				ratom <= is_atom_op;
				ratom64 <= (op == ATG_LSU_ATOM64) || (op == ATG_LSU_ATOMD64_A64);
				ratomd64 <= is_atomd64_op;
				rm_r <= x_uop[ATG_UOP_RM +: 3];
				side_r <= amask;
				rld64 <= (op == ATG_LSU_LD64);
				rsd64 <= (op == ATG_LSU_SD64);
				ra64 <= is_a64_op;
				lsu_fault_r <= 1'b0;
				rst_w <= is_lw_op || (is_atom_op && x_uop[ATG_UOP_WRD]);
				rsub <= x_uop[ATG_UOP_SUB +: 4];
				lanes <= wb_mask;
			end
			if (lsu_idle_ce_b) begin
				rrd <= x_uop[ATG_UOP_RD +: 7];
				rwarp <= x_warp;
				rgrp <= x_grp;
				rlast <= x_last;
				rsbe <= x_sbe;
			end
			if (line_ce_0) cline_lo     <= lline[LA_LO-1:0];
			if (line_ce_1) cline_hi     <= lline[LA_W-1:LA_LO];
			if (line_ce_2) dc_line_lo_r <= lline[LA_LO-1:0];
			if (line_ce_3) dc_line_hi_r <= lline[LA_W-1:LA_LO];
			if (line_hit_ce_0) begin
				lhit   <= line_eq;
				lhit_a <= line_eq;
			end
			if (line_hit_ce_1) begin
				lhit_b  <= line_eq;
				lhit_be <= line_eq;
			end

			inv_q <= (mine && st == IDLE && op == ATG_LSU_FENCE && (imm[2] || ((ENABLE_VULKAN_MEMORY_MODEL != 0) && imm[6]))) ||
			         (take && (amask != {NPHYS{1'b0}}) && (is_atom_op || ((ENABLE_VULKAN_MEMORY_MODEL != 0) && is_lw_op && (x_uop[ATG_UOP_SUB + 2 +: 2] == 2'd1))));
			if (at_ad_ce_lo) at_addr_r[14:0]        <= at_ad_w[14:0];
			if (at_ad_ce_hi) at_addr_r[ADDR_W-3:15] <= at_ad_w[ADDR_W-3:15];
			if (at_a_ce_lo)  at_a_r[15:0]     <= at_a_w[15:0];
			if (at_a_ce_hi)  at_a_r[31:16]    <= at_a_w[31:16];
			if (at_b_ce_b0)  at_b_r[7:0]      <= at_b_w[7:0];
			if (at_b_ce_b1)  at_b_r[15:8]     <= at_b_w[15:8];
			if (at_b_ce_b2)  at_b_r[23:16]    <= at_b_w[23:16];
			if (at_b_ce_b3)  at_b_r[31:24]    <= at_b_w[31:24];
			lsu_fault_pulse_r <= 1'b0;
			case (st)
			IDLE: if (take) begin
				idle_r <= {NPHYS{1'b0}};
				if (needs_pass2) begin
					st <= PASS2;
				end else begin
					prep_r <= {NPHYS{1'b1}};
					st <= PREP;
				end
				st_idle_rep <= 4'd0;
			end
			PASS2: if (x_valid) begin
				prep_r <= {NPHYS{1'b1}};
				rlast <= x_last;
				rsbe <= x_sbe;
				st <= PREP;
			end
			PREP: begin
				prep_r <= {NPHYS{1'b0}};
				if (lanes == {NPHYS{1'b0}})
					st <= BEAT;
				else if (prep_any_fault) begin
					lsu_fault_r <= 1'b1;
					lsu_fault_pulse_r <= 1'b1;
					lsu_fault_kind_r <= prep_fault_kind;
					lsu_fault_addr_r <= prep_fault_addr;
					lsu_fault_wr_r <= rwr || ratom;
					lsu_fault_warp_r <= rwarp;
					st <= BEAT;
				end else if (ratom) begin
					st          <= AREQ;
					st_areq_rep <= 4'hF;
					at_valid_r  <= pend_nz;
				end else
					st <= LINE;
			end
			LINE: begin
				if (lead == NPHYS[LW:0])
					st <= BEAT;
				else
					st <= LINE_HIT;
			end
			LINE_HIT: begin
				st <= LINE_DAT;
			end
			LINE_DAT: begin
				st <= LINE_DAT1;
			end
			LINE_DAT1: begin
				st <= LINE_DAT2;
			end
			LINE_DAT2: begin
				cur <= inl;
				cur_p0 <= inl;
				cur_p1 <= inl;
				cur_ll0 <= inl;
				cur_ll1 <= inl;
				st          <= WAIT;
				st_wait_rep <= 4'hF;
			end
			WAIT: if (dc_rsp_hit_ctl) begin
				dc_err_r   <= dc_rsp_error;
				dc_err_g_r <= {NG_ERR{dc_rsp_error}};
				st          <= WAIT_MUX;
				st_wait_rep <= 4'd0;
			end
			WAIT_MUX: begin
				st <= LINE;
			end
			AREQ: if (!at_valid_r) begin
				st          <= BEAT;
				st_areq_rep <= 4'd0;
			end else begin
				ali <= lead[LW-1:0];
				if (at_ready) begin
					st          <= AWAIT;
					st_areq_rep <= 4'd0;
					at_valid_r  <= 1'b0;
				end
			end
			AWAIT: begin
				if (at_rsp_valid) begin
					st          <= AREQ;
					st_areq_rep <= 4'hF;
					at_valid_r  <= pend_nz;
				end
			end
			BEAT: if (l_ready) begin
				if ((rld64 || (ratomd64 && rst_w)) && !lsu_fault_r) begin
					st <= BEAT2;
				end else begin
					st          <= IDLE;
					st_idle_rep <= 4'hF;
					idle_r      <= {NPHYS{1'b1}};
				end
			end
			BEAT2: if (l_ready) begin
				st          <= IDLE;
				st_idle_rep <= 4'hF;
				idle_r      <= {NPHYS{1'b1}};
			end
			default: begin
				st          <= IDLE;
				st_idle_rep <= 4'hF;
				idle_r      <= {NPHYS{1'b1}};
			end
			endcase
		end
	end

	/* The D$ request is valid in WAIT until taken (cline holds). */
	always @(posedge clk or posedge rst_p)
		if (rst_p)
			req_taken <= 1'b0;
		else if (st != WAIT)
			req_taken <= 1'b0;
		else if (dc_req_valid && dc_req_ready)
			req_taken <= 1'b1;
wire [1:0] cur_stage = warp_stage[rwarp * 2 +: 2];
	assign dc_req_valid = !sess_abort && (st == WAIT) && !req_taken;
	assign lsu_busy = (st != IDLE);
assign dc_req_write = rwr;
assign dc_req_line = dc_line_r;
assign dc_req_wdata = cwd;
assign dc_req_tag = {6'd0, cur_stage};
assign at_stage = cur_stage;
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
				assign pad_0[gpb] = pend_at_ad[B + gpb];
				assign pad_1[gpb] = pend_at_ad[B + gpb];
				assign pad_2[gpb] = pend_at_ad[B + gpb];
				assign pad_3[gpb] = pend_at_ad[B + gpb];
				assign pa_0[gpb] = pend_at_a[B + gpb];
				assign pa_1[gpb] = pend_at_a[B + gpb];
				assign pa_2[gpb] = pend_at_a[B + gpb];
				assign pa_3[gpb] = pend_at_a[B + gpb];
				assign pb_0[gpb] = pend_at_b[B + gpb];
				assign pb_1[gpb] = pend_at_b[B + gpb];
				assign pb_2[gpb] = pend_at_b[B + gpb];
				assign pb_3[gpb] = pend_at_b[B + gpb];
			end
		assign at_any_ad[gat] = |pad_0;
		assign at_any_a[gat]  = |pa_0;
		assign at_any_b[gat]  = |pb_0;
		wire [DW-1:0] at_radr = (st == PREP) ? x_adr : radr;
		assign at_gdat_ad[gat*ATOM_AW +: 8] =
				pad_0[0] ? at_radr[(B+0)*32 + 2 +: 8] : pad_0[1] ? at_radr[(B+1)*32 + 2 +: 8] :
				pad_0[2] ? at_radr[(B+2)*32 + 2 +: 8] : pad_0[3] ? at_radr[(B+3)*32 + 2 +: 8] : 8'd0;
		assign at_gdat_ad[gat*ATOM_AW + 8 +: 7] =
				pad_1[0] ? at_radr[(B+0)*32 + 10 +: 7] : pad_1[1] ? at_radr[(B+1)*32 + 10 +: 7] :
				pad_1[2] ? at_radr[(B+2)*32 + 10 +: 7] : pad_1[3] ? at_radr[(B+3)*32 + 10 +: 7] : 7'd0;
		assign at_gdat_ad[gat*ATOM_AW + 15 +: 8] =
				pad_2[0] ? at_radr[(B+0)*32 + 17 +: 8] : pad_2[1] ? at_radr[(B+1)*32 + 17 +: 8] :
				pad_2[2] ? at_radr[(B+2)*32 + 17 +: 8] : pad_2[3] ? at_radr[(B+3)*32 + 17 +: 8] : 8'd0;
		localparam integer AT_HI_W = (ADDR_W >= 32) ? 7 : (ATOM_AW - 23);
		assign at_gdat_ad[gat*ATOM_AW + 23 +: AT_HI_W] =
				pad_3[0] ? at_radr[(B+0)*32 + 25 +: AT_HI_W] : pad_3[1] ? at_radr[(B+1)*32 + 25 +: AT_HI_W] :
				pad_3[2] ? at_radr[(B+2)*32 + 25 +: AT_HI_W] : pad_3[3] ? at_radr[(B+3)*32 + 25 +: AT_HI_W] : {AT_HI_W{1'b0}};
			if (ADDR_W > 32) begin : g_at_ad_hi
			wire [DW-1:0] at_radr_hi = (st == PREP) ? (ra64 ? x_adr_hi : {DW{1'b0}}) : radr_hi;
			assign at_gdat_ad[gat*ATOM_AW + 30 +: (ADDR_W-32)] =
					pad_3[0] ? at_radr_hi[(B+0)*32 +: (ADDR_W-32)] :
					pad_3[1] ? at_radr_hi[(B+1)*32 +: (ADDR_W-32)] :
					pad_3[2] ? at_radr_hi[(B+2)*32 +: (ADDR_W-32)] :
					pad_3[3] ? at_radr_hi[(B+3)*32 +: (ADDR_W-32)] : {(ADDR_W-32){1'b0}};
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
	genvar gatw;
	generate
		for (gatw = 0; gatw < NG_AT; gatw = gatw + 1) begin : g_at_win_buf
			assign at_win_a_lo[gatw] = at_win_a[gatw];
			assign at_win_a_hi[gatw] = at_win_a[gatw];
			assign at_win_b_lo[gatw] = at_win_b[gatw];
			assign at_win_b_hi[gatw] = at_win_b[gatw];
		end
	endgenerate
reg [ATOM_AW-1:0] at_ad_comb;
reg [31:0] at_a_comb, at_b_comb;
	integer iat;
	always @(*) begin
		at_ad_comb = {ATOM_AW{1'b0}};
		at_a_comb  = 32'd0;
		at_b_comb  = 32'd0;
		for (iat = 0; iat < NG_AT; iat = iat + 1) begin
			if (at_win_ad[iat])   at_ad_comb        = at_ad_comb        | at_gdat_ad[iat*ATOM_AW +: ATOM_AW];
			if (at_win_a_lo[iat]) at_a_comb[15:0]   = at_a_comb[15:0]   | at_gdat_a[iat*32 +: 16];
			if (at_win_a_hi[iat]) at_a_comb[31:16]  = at_a_comb[31:16]  | at_gdat_a[iat*32 + 16 +: 16];
			if (at_win_b_lo[iat]) at_b_comb[15:0]   = at_b_comb[15:0]   | at_gdat_b[iat*32 +: 16];
			if (at_win_b_hi[iat]) at_b_comb[31:16]  = at_b_comb[31:16]  | at_gdat_b[iat*32 + 16 +: 16];
		end
	end
assign at_ad_w = at_ad_comb;
assign at_a_w  = at_a_comb;
assign at_b_w  = at_b_comb;
	assign at_valid = !sess_abort && at_valid_r;
assign at_op = rsub;
assign at_addr = at_addr_r;
assign at_a = at_a_r;
assign at_b = at_b_r;

wire [6:0] rrd_p1;
wire rrd_co_unused;
	am_add #(.W(7)) u_rrd_p1 (.a(rrd), .b(7'd1), .ci(1'b0), .s(rrd_p1), .co(rrd_co_unused));

	assign l_valid = !sess_abort && ((st == BEAT) || (st == BEAT2));
assign l_warp = rwarp;
assign l_grp = rgrp;
assign l_rd = (st == BEAT2) ? rrd_p1 : rrd;
assign l_data = (st == BEAT2) ? rdat_hi : res;
assign l_lanes = lanes;
assign l_wr = rst_w && !lsu_fault_r;
	assign l_last = (st == BEAT2) ? rlast : (((rld64 || (ratomd64 && rst_w)) && !lsu_fault_r) ? 1'b0 : rlast);
assign l_sbe = rsbe;
assign l_cls = ATG_CLS_M;

	assign lsu_fault = !sess_abort && lsu_fault_pulse_r;
assign lsu_fault_kind = lsu_fault_kind_r;
assign lsu_fault_addr = lsu_fault_addr_r;
assign lsu_fault_wr = lsu_fault_wr_r;
assign lsu_fault_warp = lsu_fault_warp_r;

wire unused_ok = &{1'b0, x_pc, x_info, x_uop, imm, dc_rsp_write, dc_rsp_tag, ratom,
		unused_ll_nz, lead_clr[LW], (NWARPS != 0), rm_r, ratomd64};
endmodule

`default_nettype wire
