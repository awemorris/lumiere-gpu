`ifdef SYNTH_ASIC
/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_fpu: The fp32 unit of the SU, NPHYS lanes: fadd/fsub/fmul/fmadd
 * family (FMA on DSPs), fmin/fmax, fsgnj, fround, fcvt, feq/flt/fle/fne
 * (Boolean), fract, sat; also the integer mul* (DSP). Short pipeline.
 *
 * Takes every group of a uop whose unit is FPU (x_ready is 1 but in the
 * busy cycle of PK_SHARED, below) and
 * presents its result on s_* exactly SHORT_LAT cycles after x_valid, in
 * order, like atg_su_alu.  IEEE binary32 with the rules of design §3.1:
 * one rounding under the uop's rm (0 RNE, 1 RTZ, 2 RDN, 3 RUP, 4 RMM,
 * 7 = RNE), denormals flushed on input and output, canonical NaN
 * 0x7FC00000.  fadd/fsub/fmul and the fmadd family share one fused
 * datapath (am_fp_fma_p in atg_su_fpu_op, one per lane); fract = x - floor(x)
 * through the same datapath (RNE); compares write Boolean (all ones/0);
 * the sat bit clamps float results to [0, 1].  mul* are the integer
 * multiplies of RISC-V M.  The reference is the reference model gsi1fp.
 *
 * PK_SHARED (with PACKED): this unit also takes the packed unit's fp16
 * operations (fadd2/fsub2/fmul2/ffma2/fmin2/fmax2/fcmp*2, atg_su_pk does
 * the others) and does them on its fp32 datapath, a half a cycle: the low
 * halves in the cycle it takes the group, the high halves (from operands
 * kept then) in the next, in which x_ready is 0 (atg_su_pk's x_ready is 0
 * in that cycle too, and no FPU or PK group is taken).  The result is the
 * same, SHORT_LAT cycles after x_valid: the operands to fp32 (exact,
 * flushed, am_fp_h2f), fma rounded to odd (rm 5, 6 for RDN's zero
 * sign; am_fp_rnd), the result to fp16 under rm with am_fp_hrnd
 * (one rounding of the exact result), min, max and the compares exact;
 * then hsel and sat as in atg_su_pk.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_fpu #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
	parameter SHORT_LAT = 6,	/* Cycles from x_valid to the short result (one fixed pipeline for classes a and f, design §3.1.1) */
	parameter PACKED = 0,	/* Packed fp16 arithmetic present (atg_su_pk) */
	parameter PK_SHARED = 0	/* With PACKED: the fp16 arithmetic on this unit's fp32 datapath, a half a cycle (above) */
) (
	input wire clk,
	input wire rst_n,
	input wire en,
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
	/* Short result to atg_su_wb (exactly SHORT_LAT cycles after x_valid) */
	output wire s_valid,
	output wire [7:0] s_valid_rep,
	output wire [WARP_W-1:0] s_warp,
	output wire [GRP_W-1:0] s_grp,
	output wire [6:0] s_rd,
	output wire [NPHYS*32-1:0] s_data,
	output wire [NPHYS-1:0] s_lanes,

	/* Forwarding buses (to atg_su_opd) */
	output wire fwd_ex4_valid,
	output wire [WARP_W-1:0] fwd_ex4_warp,
	output wire [GRP_W-1:0] fwd_ex4_grp,
	output wire [6:0] fwd_ex4_rd,
	output wire [NPHYS*32-1:0] fwd_ex4_data,
	output wire [NPHYS-1:0] fwd_ex4_lanes,

	output wire fwd_ex5_valid,
	output wire [WARP_W-1:0] fwd_ex5_warp,
	output wire [GRP_W-1:0] fwd_ex5_grp,
	output wire [6:0] fwd_ex5_rd,
	output wire [NPHYS*32-1:0] fwd_ex5_data,
	output wire [NPHYS-1:0] fwd_ex5_lanes
);
`include "atg_su_uop.vh"
`include "atg_su_fp.vh"
`include "atg_su_fp16.vh"

	localparam DW = NPHYS * 32;

	localparam SH = PK_SHARED != 0 && PACKED != 0;
	localparam SH_CORE_LAT = (SHORT_LAT >= 8) ? 6 : 4;
	localparam SH_REG_RES  = SH && (SHORT_LAT >= 9);
	localparam SH_PIPE_LAT = SH ? (SH_CORE_LAT + (SH_REG_RES ? 3 : 2)) : 6;

	wire rst_p = !rst_n;

	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_fp0, en_post_fp1, en_post_fp2, en_post_fp3, en_post_fp4, en_post_fp5, en_post_fp6;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			en_post_fp0 <= 16'd0;
			en_post_fp1 <= 16'd0;
			en_post_fp2 <= 16'd0;
			en_post_fp3 <= 16'd0;
			en_post_fp4 <= 16'd0;
			en_post_fp5 <= 16'd0;
			en_post_fp6 <= 16'd0;
		end else begin
			en_post_fp0 <= 16'hFFFF;
			en_post_fp1 <= 16'hFFFF;
			en_post_fp2 <= 16'hFFFF;
			en_post_fp3 <= 16'hFFFF;
			en_post_fp4 <= 16'hFFFF;
			en_post_fp5 <= 16'hFFFF;
			en_post_fp6 <= 16'hFFFF;
		end
	end

	/* busy: the cycle of the high halves of a packed group (PK_SHARED). */
	(* keep = "true", equivalent_register_removal = "no" *) reg busy, busy_ctl;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NPHYS-1:0]   busy_op_l, busy_ka, busy_kb, busy_kc;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NPHYS*4-1:0] busy_a_l, busy_b_l, busy_c_l;
	(* max_fanout = 12 *) wire mine = x_valid && x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU && x_uop[ATG_UOP_WRD] && !busy;
	(* max_fanout = 12 *) wire [4:0] op = x_uop[ATG_UOP_OP +: 5];
	(* max_fanout = 12 *) wire [2:0] rm = x_uop[ATG_UOP_RM +: 3];
	(* max_fanout = 12 *) wire sat = x_uop[ATG_UOP_MOD + 6];
	/* A packed fp16 operation taken (PK_SHARED). */
	(* max_fanout = 12 *) wire [3:0] pop = x_uop[ATG_UOP_OP +: 4];
	wire [3:0] pop_k = pop & {4{en_post_fp6[0]}};
	wire [2:0] rm_k  = rm  & {3{en_post_fp6[1]}};
	wire [1:0] hs_k  = x_uop[ATG_UOP_HSEL +: 2] & {2{en_post_fp6[2]}};
	wire       sat_k = sat && en_post_fp6[3];
	wire pk_fp = pop <= ATG_PK_FMAX2[3:0] || (pop >= ATG_PK_FCMPLT2[3:0] && pop <= ATG_PK_FCMPNE2[3:0]);
	wire [7:0] pk_fp_grp;
	genvar gpk;
	generate
		for (gpk = 0; gpk < 8; gpk = gpk + 1) begin : g_pk_fp_grp
			assign pk_fp_grp[gpk] = pk_fp && en_post_fp0[gpk];
		end
	endgenerate
	(* max_fanout = 12 *) wire mine_pk = SH && x_valid && x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK && x_uop[ATG_UOP_WRD] &&
		pk_fp && !busy_ctl;
	wire mine_pk_sp = mine_pk && en_post_fp5[8];
	wire mine_pk_bz = mine_pk && en_post_fp5[9];
	wire mine_pk_ka = mine_pk && en_post_fp5[10];
	wire mine_pk_kb = mine_pk && en_post_fp5[11];
	wire mine_pk_kc = mine_pk && en_post_fp5[12];
	wire mine_pk_al = mine_pk && en_post_fp5[13];
	wire mine_pk_ah = mine_pk && en_post_fp4[13];
	wire mine_pk_bl = mine_pk && en_post_fp5[14];
	wire mine_pk_bh = mine_pk && en_post_fp4[14];
	wire mine_pk_cl = mine_pk && en_post_fp5[15];
	wire mine_pk_ch = mine_pk && en_post_fp4[15];
	(* max_fanout = 12 *) wire [1:0] hsel = x_uop[ATG_UOP_HSEL +: 2];
	/* The high halves' operation and operands, kept for the busy cycle. */
	(* max_fanout = 12 *) reg [3:0] k_op;
	(* max_fanout = 12 *) reg [2:0] k_rm;
	(* max_fanout = 12 *) reg [1:0] k_hs;
	(* max_fanout = 12 *) reg k_sat;
	reg [NPHYS*16-1:0] k_a, k_b, k_c;


	/* A packed fp16 operation o (atg_su_pk's half): the FPU operation that
	 * does it on the fp32 operands (fcmpge2: le with them swapped). */
	function [4:0] pkop;
		input [3:0] o;
		case (o)
		ATG_PK_FADD2[3:0]: pkop = ATG_FPU_FADD[4:0];
		ATG_PK_FSUB2[3:0]: pkop = ATG_FPU_FSUB[4:0];
		ATG_PK_FMUL2[3:0]: pkop = ATG_FPU_FMUL[4:0];
		ATG_PK_FFMA2[3:0]: pkop = ATG_FPU_FMADD[4:0];
		ATG_PK_FMIN2[3:0]: pkop = ATG_FPU_FMIN[4:0];
		ATG_PK_FMAX2[3:0]: pkop = ATG_FPU_FMAX[4:0];
		ATG_PK_FCMPLT2[3:0]: pkop = ATG_FPU_FLT[4:0];
		ATG_PK_FCMPGE2[3:0]: pkop = ATG_FPU_FLE[4:0];
		ATG_PK_FCMPEQ2[3:0]: pkop = ATG_FPU_FEQ[4:0];
		default: pkop = ATG_FPU_FNE[4:0];
		endcase
	endfunction

	/* The lanes: this unit's operation, a packed group's low halves (the
	 * high ones from rs1 for hsel 10), or in the busy cycle the kept high
	 * halves (those of rs1 for hsel 01); each lane's one multiplier. */
	wire [DW-1:0] fpu_res;
	wire [DW-1:0] s_data_lat6;
	genvar gl;
	generate
	for (gl = 0; gl < NPHYS; gl = gl + 1) begin : g_lane
		wire [31:0] res;
		if (SH) begin : g_core_sh
			/* the packed halves (kept ones in the busy cycle), to fp32 */
			wire b_op_l = busy_op_l[gl];
			wire b_a0 = busy_a_l[gl*4 + 0]; wire b_a1 = busy_a_l[gl*4 + 1];
			wire b_b0 = busy_b_l[gl*4 + 0]; wire b_b1 = busy_b_l[gl*4 + 1];
			wire b_c0 = busy_c_l[gl*4 + 0]; wire b_c1 = busy_c_l[gl*4 + 1];
			wire [4:0] op_sh_l = op & {5{en_post_fp4[gl % 8]}};
			wire [2:0] rm_sh_l = rm & {3{en_post_fp4[8 + (gl % 8)]}};
			wire sat_sh_l = sat && en_post_fp5[gl % 8];
			wire [3:0] pop_sh_l = op_sh_l[3:0];
			wire [3:0] po = b_op_l ? k_op : pop_sh_l;
			wire bsw_lo = (hsel == 2'd3) && en_post_fp0[gl % 8];
			wire bsw_hi = (hsel == 2'd3) && en_post_fp0[8 + (gl % 8)];
			wire [7:0] bsw_lo_b = bsw_lo ? x_b[gl*32 + 16 +: 8] : x_b[gl*32 +: 8];
			wire [7:0] bsw_hi_b = bsw_hi ? x_b[gl*32 + 24 +: 8] : x_b[gl*32 + 8 +: 8];
			wire [15:0] ha = {b_a1 ? k_a[gl*16 + 8 +: 8] : x_a[gl*32 + 8 +: 8], b_a0 ? k_a[gl*16 +: 8] : x_a[gl*32 +: 8]};
			wire [15:0] hb = {b_b1 ? k_b[gl*16 + 8 +: 8] : bsw_hi_b, b_b0 ? k_b[gl*16 +: 8] : bsw_lo_b};
			wire [15:0] hc = {b_c1 ? k_c[gl*16 + 8 +: 8] : x_c[gl*32 + 8 +: 8], b_c0 ? k_c[gl*16 +: 8] : x_c[gl*32 +: 8]};
			wire [31:0] fa, fb, fc;
			wire is_ge_a0 = (po == ATG_PK_FCMPGE2[3:0]) && en_post_fp0[8 + (gl % 8)];
			wire is_ge_a1 = (po == ATG_PK_FCMPGE2[3:0]) && en_post_fp1[gl % 8];
			wire is_ge_a2 = (po == ATG_PK_FCMPGE2[3:0]) && en_post_fp1[8 + (gl % 8)];
			wire is_ge_a3 = (po == ATG_PK_FCMPGE2[3:0]) && en_post_fp2[gl % 8];
			wire is_ge_b0 = (po == ATG_PK_FCMPGE2[3:0]) && en_post_fp2[8 + (gl % 8)];
			wire is_ge_b1 = (po == ATG_PK_FCMPGE2[3:0]) && en_post_fp3[gl % 8];
			wire is_ge_b2 = (po == ATG_PK_FCMPGE2[3:0]) && en_post_fp3[8 + (gl % 8)];
			wire is_ge_b3 = (po == ATG_PK_FCMPGE2[3:0]) && en_post_fp0[gl % 8];
			am_fp_h2f #(.DENORM(0), .LAT(0)) u_ha (.h({
				is_ge_a3 ? hb[15:12] : ha[15:12],
				is_ge_a2 ? hb[11:8]  : ha[11:8],
				is_ge_a1 ? hb[7:4]   : ha[7:4],
				is_ge_a0 ? hb[3:0]   : ha[3:0]
			}), .f(fa));
			am_fp_h2f #(.DENORM(0), .LAT(0)) u_hb (.h({
				is_ge_b3 ? ha[15:12] : hb[15:12],
				is_ge_b2 ? ha[11:8]  : hb[11:8],
				is_ge_b1 ? ha[7:4]   : hb[7:4],
				is_ge_b0 ? ha[3:0]   : hb[3:0]
			}), .f(fb));
			am_fp_h2f #(.DENORM(0), .LAT(0)) u_hc (.h(hc), .f(fc));
			wire mpk_l   = SH && x_valid && (x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && x_uop[ATG_UOP_WRD] &&
				pk_fp_grp[gl % 8] && !b_op_l;
			wire pk_op_l = b_op_l || mpk_l;
			wire [3:0] pk_la = {
				busy_a_l[gl*4 + 3] || mpk_l,
				busy_a_l[gl*4 + 2] || mpk_l,
				busy_a_l[gl*4 + 1] || mpk_l,
				busy_a_l[gl*4 + 0] || mpk_l
			};
			wire [3:0] pk_lb = {
				busy_b_l[gl*4 + 3] || mpk_l,
				busy_b_l[gl*4 + 2] || mpk_l,
				busy_b_l[gl*4 + 1] || mpk_l,
				busy_b_l[gl*4 + 0] || mpk_l
			};
			wire [3:0] pk_lc = {
				busy_c_l[gl*4 + 3] || mpk_l,
				busy_c_l[gl*4 + 2] || mpk_l,
				busy_c_l[gl*4 + 1] || mpk_l,
				busy_c_l[gl*4 + 0] || mpk_l
			};
			wire [4:0] lo = pk_op_l ? pkop(po) : op_sh_l;
			wire [31:0] la = {
				pk_la[3] ? fa[31:24] : x_a[gl*32 + 24 +: 8],
				pk_la[2] ? fa[23:16] : x_a[gl*32 + 16 +: 8],
				pk_la[1] ? fa[15:8]  : x_a[gl*32 + 8  +: 8],
				pk_la[0] ? fa[7:0]   : x_a[gl*32      +: 8]
			};
			wire [31:0] lb = {
				pk_lb[3] ? fb[31:24] : x_b[gl*32 + 24 +: 8],
				pk_lb[2] ? fb[23:16] : x_b[gl*32 + 16 +: 8],
				pk_lb[1] ? fb[15:8]  : x_b[gl*32 + 8  +: 8],
				pk_lb[0] ? fb[7:0]   : x_b[gl*32      +: 8]
			};
			wire [31:0] lc = {
				pk_lc[3] ? fc[31:24] : x_c[gl*32 + 24 +: 8],
				pk_lc[2] ? fc[23:16] : x_c[gl*32 + 16 +: 8],
				pk_lc[1] ? fc[15:8]  : x_c[gl*32 + 8  +: 8],
				pk_lc[0] ? fc[7:0]   : x_c[gl*32      +: 8]
			};
			wire [2:0] lr = pk_op_l ? ((b_op_l ? k_rm : rm_sh_l) == 3'd2 ? 3'd6 : 3'd5) : rm_sh_l;
			am_fpu_core #(.LAT(SH_CORE_LAT)) u_core (
				.clk(clk),
				.rst_n(rst_n),
				.en(en),
				.op(lo),
				.rm(lr),
				.sat(!pk_op_l && sat_sh_l),
				.a(la),
				.b(lb),
				.c(lc),
				.res(res)
			);
		end else begin : g_core_nosh
`ifdef __ICARUS__
			wire [4:0]  sim_op  = mine ? op : 5'd0;
			wire [2:0]  sim_rm  = mine ? rm : 3'd0;
			wire        sim_sat = mine && sat;
			wire [31:0] sim_a   = mine ? x_a[gl*32 +: 32] : 32'd0;
			wire [31:0] sim_b   = mine ? x_b[gl*32 +: 32] : 32'd0;
			wire [31:0] sim_c   = mine ? x_c[gl*32 +: 32] : 32'd0;
`else
			wire [4:0] op_l;
			wire [2:0] rm_l;
			wire       sat_l;
`ifdef SYNTH_KINTEX7
			genvar gbop;
			for (gbop = 0; gbop < 5; gbop = gbop + 1) begin : g_buf_op
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_op (.I0(op[gbop]), .O(op_l[gbop]));
			end
			for (gbop = 0; gbop < 3; gbop = gbop + 1) begin : g_buf_rm
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rm (.I0(rm[gbop]), .O(rm_l[gbop]));
			end
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_sat (.I0(sat), .O(sat_l));
`elsif SYNTH_KINTEX_ULTRASCALE
			genvar gbop;
			for (gbop = 0; gbop < 5; gbop = gbop + 1) begin : g_buf_op
				assign op_l[gbop] = op[gbop];
			end
			for (gbop = 0; gbop < 3; gbop = gbop + 1) begin : g_buf_rm
				assign rm_l[gbop] = rm[gbop];
			end
			assign sat_l = sat;
`else
			assign op_l  = op & {5{en_post_fp4[gl % 8]}};
			assign rm_l  = rm & {3{en_post_fp4[8 + (gl % 8)]}};
			assign sat_l = sat && en_post_fp5[gl % 8];
`endif
			wire [4:0]  sim_op  = op_l;
			wire [2:0]  sim_rm  = rm_l;
			wire        sim_sat = sat_l;
			wire [31:0] sim_a   = x_a[gl*32 +: 32];
			wire [31:0] sim_b   = x_b[gl*32 +: 32];
			wire [31:0] sim_c   = x_c[gl*32 +: 32];
`endif
			am_fpu_core #(.LAT(SHORT_LAT > 6 ? 6 : SHORT_LAT)) u_core (
				.clk(clk),
				.rst_n(rst_n),
				.en(en),
				.op(sim_op),
				.rm(sim_rm),
				.sat(sim_sat),
				.a(sim_a),
				.b(sim_b),
				.c(sim_c),
				.res(res)
			);
		end
		assign fpu_res[gl*32 +: 32] = res;
	end
	endgenerate

	/* Pipeline control registers for Stages 1 to 6 (or 9 for SH with LAT>=9) */
	(* shreg_extract = "no", max_fanout = 12 *) reg s1_valid, s2_valid, s3_valid, s4_valid, s5_valid, s6_valid, s7_valid, s8_valid, s9_valid;
	(* shreg_extract = "no", keep = "true" *) reg [7:0] s6_valid_rep, s8_valid_rep, s9_valid_rep;
	(* shreg_extract = "no", max_fanout = 12 *) reg [WARP_W-1:0] s1_warp, s2_warp, s3_warp, s4_warp, s5_warp, s6_warp, s7_warp, s8_warp, s9_warp;
	(* shreg_extract = "no", max_fanout = 12 *) reg [GRP_W-1:0]  s1_grp,  s2_grp,  s3_grp,  s4_grp,  s5_grp,  s6_grp,  s7_grp,  s8_grp,  s9_grp;
	(* shreg_extract = "no", max_fanout = 12 *) reg [6:0]        s1_rd,   s2_rd,   s3_rd,   s4_rd,   s5_rd,   s6_rd,   s7_rd,   s8_rd,   s9_rd;
	(* shreg_extract = "no", max_fanout = 12 *) reg [NPHYS-1:0]  s1_mask, s2_mask, s3_mask, s4_mask, s5_mask, s6_lanes, s7_mask, s8_lanes, s9_lanes;

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			s1_valid <= 1'b0; s2_valid <= 1'b0; s3_valid <= 1'b0; s4_valid <= 1'b0;
			s5_valid <= 1'b0; s6_valid <= 1'b0; s7_valid <= 1'b0; s8_valid <= 1'b0; s9_valid <= 1'b0;
			s6_valid_rep <= 8'd0; s8_valid_rep <= 8'd0; s9_valid_rep <= 8'd0;
			s1_warp  <= 0;    s2_warp  <= 0;    s3_warp  <= 0;    s4_warp  <= 0;
			s5_warp  <= 0;    s6_warp  <= 0;    s7_warp  <= 0;    s8_warp  <= 0;    s9_warp  <= 0;
			s1_grp   <= 0;    s2_grp   <= 0;    s3_grp   <= 0;    s4_grp   <= 0;
			s5_grp   <= 0;    s6_grp   <= 0;    s7_grp   <= 0;    s8_grp   <= 0;    s9_grp   <= 0;
			s1_rd    <= 0;    s2_rd    <= 0;    s3_rd    <= 0;    s4_rd    <= 0;
			s5_rd    <= 0;    s6_rd    <= 0;    s7_rd    <= 0;    s8_rd    <= 0;    s9_rd    <= 0;
			s1_mask  <= 0;    s2_mask  <= 0;    s3_mask  <= 0;    s4_mask  <= 0;
			s5_mask  <= 0;    s6_lanes <= 0;    s7_mask  <= 0;    s8_lanes <= 0;    s9_lanes <= 0;
		end else if (en) begin
			s1_valid <= mine || mine_pk;
			s1_warp  <= x_warp;
			s1_grp   <= x_grp;
			s1_rd    <= x_uop[ATG_UOP_RD +: 7];
			s1_mask  <= x_mask[NPHYS-1:0];

			s2_valid <= s1_valid; s2_warp <= s1_warp; s2_grp <= s1_grp; s2_rd <= s1_rd; s2_mask  <= s1_mask;
			s3_valid <= s2_valid; s3_warp <= s2_warp; s3_grp <= s2_grp; s3_rd <= s2_rd; s3_mask  <= s2_mask;
			s4_valid <= s3_valid; s4_warp <= s3_warp; s4_grp <= s3_grp; s4_rd <= s3_rd; s4_mask  <= s3_mask;
			s5_valid <= s4_valid; s5_warp <= s4_warp; s5_grp <= s4_grp; s5_rd <= s4_rd; s5_mask  <= s4_mask;
			s6_valid <= s5_valid; s6_warp <= s5_warp; s6_grp <= s5_grp; s6_rd <= s5_rd; s6_lanes <= s5_mask;
			s6_valid_rep <= {8{s5_valid}};
			s7_valid <= s6_valid; s7_warp <= s6_warp; s7_grp <= s6_grp; s7_rd <= s6_rd; s7_mask  <= s6_lanes;
			s8_valid <= s7_valid; s8_warp <= s7_warp; s8_grp <= s7_grp; s8_rd <= s7_rd; s8_lanes <= s7_mask;
			s8_valid_rep <= {8{s7_valid}};
			s9_valid <= s8_valid; s9_warp <= s8_warp; s9_grp <= s8_grp; s9_rd <= s8_rd; s9_lanes <= s8_lanes;
			s9_valid_rep <= {8{s8_valid}};
		end
	end

	generate
	if (SH) begin : g_sh_pipe
		localparam integer SP = SH_CORE_LAT;
		localparam integer R_STAGE = SH_REG_RES ? 1 : 0;
		(* shreg_extract = "no", max_fanout = 12 *) reg                 sp_pk    [1:SP+2+R_STAGE];
		(* dont_touch = "true", equivalent_register_removal = "no" *) reg     sp_pk_mid_a, sp_pk_mid_b, sp_pk_mid_c, sp_pk_end_a, sp_pk_end_b;
		(* shreg_extract = "no", max_fanout = 12 *) reg [1:0]           sp_hsel  [1:SP+R_STAGE];
		(* shreg_extract = "no", max_fanout = 12 *) reg                 sp_sat   [1:SP+R_STAGE];
		(* shreg_extract = "no", max_fanout = 12 *) reg [3:0]           sp_pop   [1:SP+R_STAGE];
		(* shreg_extract = "no", max_fanout = 12 *) reg [2:0]           sp_rm    [1:SP+R_STAGE];
		(* shreg_extract = "no" *)                  reg [NPHYS*16-1:0]  sp_xa    [1:SP+R_STAGE];
		(* shreg_extract = "no", max_fanout = 12 *) reg                 sp_busy  [1:SP+R_STAGE];
		(* shreg_extract = "no", max_fanout = 12 *) reg [3:0]           sp_k_op  [1:SP+1+R_STAGE];
		(* shreg_extract = "no", max_fanout = 12 *) reg [2:0]           sp_k_rm  [1:SP+1+R_STAGE];
		(* shreg_extract = "no", max_fanout = 12 *) reg [1:0]           sp_k_hs  [1:SP+1+R_STAGE];
		(* shreg_extract = "no", max_fanout = 12 *) reg                 sp_k_sat [1:SP+1+R_STAGE];
		(* shreg_extract = "no" *)                  reg [NPHYS*16-1:0]  sp_k_a   [1:SP+1+R_STAGE];
		(* shreg_extract = "no", max_fanout = 12 *) reg [NPHYS*4-1:0] sp_pk_mid, sp_pk_end;
		(* shreg_extract = "no", max_fanout = 12 *) reg [NPHYS*2-1:0] sp_hsel2_r, sp_khs1_r;
		(* shreg_extract = "no", max_fanout = 12 *) reg [NPHYS*3-1:0] sp_pko_hr;
		(* shreg_extract = "no", max_fanout = 12 *) reg [NPHYS*4-1:0] sp_pko_cmp, sp_pko_nsat;
		(* shreg_extract = "no" *) reg [DW-1:0] fpu_res_r;
		(* shreg_extract = "no" *) reg [DW-1:0] sp_mid_data;
		(* shreg_extract = "no", max_fanout = 12 *) reg [DW-1:0] sp_end_data;

		wire [DW-1:0] res_pko_src = SH_REG_RES ? fpu_res_r : fpu_res;
		wire [NPHYS*16-1:0] pko_comb;
		genvar g4;
		for (g4 = 0; g4 < NPHYS; g4 = g4 + 1) begin : g_pko
			wire [31:0] res4 = res_pko_src[g4*32 +: 32];
			wire [15:0] f2h4, f2h4_sat;
`ifdef SYNTH_ASIC
			/* Fast 1-cycle FP32->FP16 + [0,1] clamp (<= 9 cmos3): E - 112 in [1..30] is {E[7], E[3:0]}. */
			wire        p4_s  = res4[31];
			wire [7:0]  p4_e  = res4[30:23];
			wire [10:0] p4_m  = {1'b1, res4[22:13]};
			wire        p4_g  = res4[12];
			wire        p4_st = |res4[11:0];
			wire [2:0]  p4_rm = sp_pko_hr[g4*3 +: 3];
			wire p4_up = (p4_rm == 3'd1) ? 1'b0 :
			             (p4_rm == 3'd2) ? (p4_s && (p4_g || p4_st)) :
			             (p4_rm == 3'd3) ? (!p4_s && (p4_g || p4_st)) :
			             (p4_rm == 3'd4) ? p4_g : (p4_g && (p4_st || p4_m[0]));
			wire p4_m_carry = (&p4_m) && p4_up;
			wire [3:0] p4_g4 = {1'b0, &p4_m[10:8], &p4_m[7:4], &p4_m[3:0]};
			wire [2:0] p4_p4 = {p4_g4[1] & p4_g4[0], p4_g4[0], 1'b1};
			wire [9:0] p4_inc_m = {
				p4_p4[2] & p4_m[8], p4_p4[2],
				p4_p4[1] & (&p4_m[6:4]), p4_p4[1] & (&p4_m[5:4]), p4_p4[1] & p4_m[4], p4_p4[1],
				&p4_m[2:0], &p4_m[1:0], p4_m[0], 1'b1
			};
			wire [9:0] p4_mp1 = p4_m[9:0] ^ p4_inc_m;
			wire [4:0] p4_e0  = {p4_e[7], p4_e[3:0]};
			wire [4:0] p4_ep1 = p4_e0 + 5'd1;
			wire p4_e_lt70  = !p4_e[7] && !(p4_e[6] & p4_e[5] & p4_e[4]);
			wire p4_e_eq70  = (p4_e == 8'h70);
			wire p4_udf_0   = p4_e_lt70 || p4_e_eq70;
			wire p4_udf_1   = p4_e_lt70;
			wire p4_ovf_0   = p4_e[7] && ((|p4_e[6:4]) || (&p4_e[3:0]));
			wire p4_ovf_1   = p4_e[7] && ((|p4_e[6:4]) || (&p4_e[3:1]));
			wire p4_ovf_inf = (p4_rm == 3'd1) || (p4_rm == 3'd2 && !p4_s) || (p4_rm == 3'd3 && p4_s);
			wire p4_is_ff   = (p4_e == 8'hFF);
			wire p4_is_nan  = p4_is_ff && (|res4[22:0]);
			wire p4_is_z    = (p4_e == 8'd0);
			wire p4_ovf     = p4_m_carry ? p4_ovf_1 : p4_ovf_0;
			wire p4_udf     = p4_m_carry ? p4_udf_1 : p4_udf_0;
			wire [4:0] p4_er = p4_m_carry ? p4_ep1 : p4_e0;
			wire [9:0] p4_mr = p4_m_carry ? 10'd0 : (p4_up ? p4_mp1 : p4_m[9:0]);
			wire p4_res_nan  = p4_is_nan;
			wire p4_res_inf  = (p4_is_ff && !p4_is_nan) || (!p4_is_ff && p4_ovf && !p4_ovf_inf);
			wire p4_res_max  = !p4_is_ff && p4_ovf && p4_ovf_inf;
			wire p4_res_zero = !p4_is_ff && (p4_is_z || p4_udf);
			assign f2h4 = p4_res_nan  ? 16'h7E00 :
			              p4_res_inf  ? {p4_s, 5'h1F, 10'd0} :
			              p4_res_max  ? {p4_s, 5'h1E, 10'h3FF} :
			              p4_res_zero ? {p4_s, 15'd0} : {p4_s, p4_er, p4_mr};
			wire p4_gt1_norm = p4_er[4] || (&p4_er[3:0] && (|p4_mr));
			wire p4_gt1_pre  = p4_res_inf || p4_res_max || (!p4_res_zero && p4_gt1_norm);
			wire [15:0] p4_sat_v = (p4_s || p4_res_nan) ? 16'd0 : (p4_gt1_pre ? 16'h3C00 : f2h4);
			assign f2h4_sat = {
				sp_pko_nsat[g4*4 + 3] ? p4_sat_v[15:12] : f2h4[15:12],
				sp_pko_nsat[g4*4 + 2] ? p4_sat_v[11:8]  : f2h4[11:8],
				sp_pko_nsat[g4*4 + 1] ? p4_sat_v[7:4]   : f2h4[7:4],
				sp_pko_nsat[g4*4 + 0] ? p4_sat_v[3:0]   : f2h4[3:0]
			};
			wire he4_bo = 1'b0;
`else
			wire [9:0] he4;
			wire he4_bo;
			wire [15:0] hn4;
			am_sub #(.W(10)) u_he (.a({2'd0, res4[30:23]}), .b(10'd112), .bi(1'b0), .d(he4), .bo(he4_bo));
			am_fp_hrnd #(.LAT(0)) u_hn (.s(res4[31]), .e(he4), .m({1'b1, res4[22:13]}), .g(res4[12]), .st(|res4[11:0]),
				.rm(sp_pko_hr[g4*3 +: 3]), .h(hn4));
			assign f2h4 = res4[30:23] == 8'hFF ? (res4[22:0] != 0 ? 16'h7E00 : {res4[31], 5'h1F, 10'd0}) :
				res4[30:23] == 8'd0 ? {res4[31], 15'd0} : hn4;
			wire f2h4_zero = f2h4[15] || (f2h4[14:10] == 5'h1F && f2h4[9:0] != 10'd0);
			assign f2h4_sat = {
				sp_pko_nsat[g4*4 + 3] ? (f2h4_zero ? 4'd0 : ((f2h4[14:0] > 15'h3C00) ? 4'h3 : f2h4[15:12])) : f2h4[15:12],
				sp_pko_nsat[g4*4 + 2] ? (f2h4_zero ? 4'd0 : ((f2h4[14:0] > 15'h3C00) ? 4'hC : f2h4[11:8]))  : f2h4[11:8],
				sp_pko_nsat[g4*4 + 1] ? (f2h4_zero ? 4'd0 : ((f2h4[14:0] > 15'h3C00) ? 4'h0 : f2h4[7:4]))   : f2h4[7:4],
				sp_pko_nsat[g4*4 + 0] ? (f2h4_zero ? 4'd0 : ((f2h4[14:0] > 15'h3C00) ? 4'h0 : f2h4[3:0]))   : f2h4[3:0]
			};
`endif
			wire [15:0] pko4 = {
				sp_pko_cmp[g4*4 + 3] ? res4[15:12] : f2h4_sat[15:12],
				sp_pko_cmp[g4*4 + 2] ? res4[11:8]  : f2h4_sat[11:8],
				sp_pko_cmp[g4*4 + 1] ? res4[7:4]   : f2h4_sat[7:4],
				sp_pko_cmp[g4*4 + 0] ? res4[3:0]   : f2h4_sat[3:0]
			};
			assign pko_comb[g4*16 +: 16] = pko4;
			wire unused_he4 = &{1'b0, he4_bo, sp_busy[SP+R_STAGE], sp_pk[SP+2+R_STAGE], sp_hsel[SP+R_STAGE], sp_k_hs[SP+1+R_STAGE], sp_k_op[SP+1+R_STAGE], sp_k_rm[SP+1+R_STAGE], sp_k_sat[SP+1+R_STAGE], sp_pop[SP+R_STAGE], sp_rm[SP+R_STAGE], sp_sat[SP+R_STAGE]};
		end

		wire [3:0] pko_op_next   = sp_pk_mid_c ? sp_pop[SP-1+R_STAGE] : sp_k_op[SP+R_STAGE];
		wire [2:0] pko_rm_next   = sp_pk_mid_c ? sp_rm[SP-1+R_STAGE]  : sp_k_rm[SP+R_STAGE];
		wire       pko_sat_next  = sp_pk_mid_c ? sp_sat[SP-1+R_STAGE] : sp_k_sat[SP+R_STAGE];
		wire       pko_cmp_next  = (pko_op_next >= ATG_PK_FCMPLT2[3:0]);
		wire       pko_nsat_next = pko_sat_next && !pko_cmp_next;

		integer p, ks, i5;
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				for (ks = 1; ks <= SP+2+R_STAGE; ks = ks + 1) sp_pk[ks] <= 1'b0;
				sp_pk_mid_a <= 1'b0; sp_pk_mid_b <= 1'b0; sp_pk_mid_c <= 1'b0;
				sp_pk_end_a <= 1'b0; sp_pk_end_b <= 1'b0;
				for (ks = 1; ks <= SP+R_STAGE; ks = ks + 1) begin
					sp_hsel[ks] <= 2'd0; sp_sat[ks] <= 1'b0; sp_pop[ks] <= 4'd0;
					sp_rm[ks] <= 3'd0; sp_xa[ks] <= {(NPHYS*16){1'b0}}; sp_busy[ks] <= 1'b0;
				end
				for (ks = 1; ks <= SP+1+R_STAGE; ks = ks + 1) begin
					sp_k_op[ks] <= 4'd0; sp_k_rm[ks] <= 3'd0; sp_k_hs[ks] <= 2'd0;
					sp_k_sat[ks] <= 1'b0; sp_k_a[ks] <= {(NPHYS*16){1'b0}};
				end
				sp_pk_mid   <= {(NPHYS*4){1'b0}};
				sp_pk_end   <= {(NPHYS*4){1'b0}};
				sp_hsel2_r  <= {(NPHYS*2){1'b0}};
				sp_khs1_r   <= {(NPHYS*2){1'b0}};
				sp_pko_hr   <= {(NPHYS*3){1'b0}};
				sp_pko_cmp  <= {(NPHYS*4){1'b0}};
				sp_pko_nsat <= {(NPHYS*4){1'b0}};
				fpu_res_r   <= {DW{1'b0}};
				sp_mid_data <= {DW{1'b0}};
				sp_end_data <= {DW{1'b0}};
			end else if (en) begin
				sp_pk[1]    <= mine_pk_sp;
				sp_hsel[1]  <= hs_k;
				sp_sat[1]   <= sat_k;
				sp_pop[1]   <= pop_k;
				sp_rm[1]    <= rm_k;
				for (p = 0; p < NPHYS; p = p + 1)
					sp_xa[1][p*16 +: 16] <= x_a[p*32 +: 16];
				sp_busy[1]  <= busy;
				sp_k_op[1]  <= pop_k;
				sp_k_rm[1]  <= rm_k;
				sp_k_hs[1]  <= hs_k;
				sp_k_sat[1] <= sat_k;
				for (p = 0; p < NPHYS; p = p + 1)
					sp_k_a[1][p*16 +: 16] <= x_a[p*32 + 16 +: 16];

				for (ks = 2; ks <= SP+R_STAGE; ks = ks + 1) begin
					sp_pk[ks]   <= sp_pk[ks-1];
					sp_hsel[ks] <= sp_hsel[ks-1];
					sp_sat[ks]  <= sp_sat[ks-1];
					sp_pop[ks]  <= sp_pop[ks-1];
					sp_rm[ks]   <= sp_rm[ks-1];
					sp_xa[ks]   <= sp_xa[ks-1];
					sp_busy[ks] <= sp_busy[ks-1];
				end
				for (ks = 2; ks <= SP+1+R_STAGE; ks = ks + 1) begin
					sp_k_op[ks]  <= sp_k_op[ks-1];
					sp_k_rm[ks]  <= sp_k_rm[ks-1];
					sp_k_hs[ks]  <= sp_k_hs[ks-1];
					sp_k_sat[ks] <= sp_k_sat[ks-1];
					sp_k_a[ks]   <= sp_k_a[ks-1];
				end
				sp_pk[SP+1+R_STAGE] <= sp_pk[SP+R_STAGE];
				sp_pk[SP+2+R_STAGE] <= sp_pk[SP+1+R_STAGE];

				sp_pk_mid_a <= sp_pk[SP-2+R_STAGE];
				sp_pk_mid_b <= sp_pk[SP-2+R_STAGE];
				sp_pk_mid_c <= sp_pk[SP-2+R_STAGE];
				sp_pk_end_a <= sp_pk[SP-1+R_STAGE];
				sp_pk_end_b <= sp_pk[SP-1+R_STAGE];

				sp_pk_mid[NPHYS*2-1:0]         <= {(NPHYS*2){sp_pk_mid_a}};
				sp_pk_mid[NPHYS*4-1:NPHYS*2]   <= {(NPHYS*2){sp_pk_mid_b}};
				sp_pk_end[NPHYS*2-1:0]         <= {(NPHYS*2){sp_pk_end_a}};
				sp_pk_end[NPHYS*4-1:NPHYS*2]   <= {(NPHYS*2){sp_pk_end_b}};
				sp_hsel2_r  <= {(NPHYS*2){(sp_hsel[SP-1+R_STAGE] == 2'd2)}};
				sp_khs1_r   <= {(NPHYS*2){(sp_k_hs[SP+R_STAGE] == 2'd1)}};
				sp_pko_hr   <= {NPHYS{pko_rm_next}};
				sp_pko_cmp  <= {(NPHYS*4){pko_cmp_next}};
				sp_pko_nsat <= {(NPHYS*4){pko_nsat_next}};
				fpu_res_r   <= fpu_res;

				for (i5 = 0; i5 < NPHYS; i5 = i5 + 1) begin
					sp_mid_data[i5*32 + 0  +: 8] <= sp_pk_mid[i5*4 + 0] ? (sp_hsel2_r[i5*2 + 0] ? sp_xa[SP+R_STAGE][i5*16 + 0 +: 8] : pko_comb[i5*16 + 0 +: 8]) : res_pko_src[i5*32 + 0  +: 8];
					sp_mid_data[i5*32 + 8  +: 8] <= sp_pk_mid[i5*4 + 1] ? (sp_hsel2_r[i5*2 + 1] ? sp_xa[SP+R_STAGE][i5*16 + 8 +: 8] : pko_comb[i5*16 + 8 +: 8]) : res_pko_src[i5*32 + 8  +: 8];
					sp_mid_data[i5*32 + 16 +: 8] <= sp_pk_mid[i5*4 + 2] ? 8'd0 : res_pko_src[i5*32 + 16 +: 8];
					sp_mid_data[i5*32 + 24 +: 8] <= sp_pk_mid[i5*4 + 3] ? 8'd0 : res_pko_src[i5*32 + 24 +: 8];
				end

				for (i5 = 0; i5 < NPHYS; i5 = i5 + 1) begin
					sp_end_data[i5*32 + 0  +: 8] <= sp_mid_data[i5*32 + 0 +: 8];
					sp_end_data[i5*32 + 8  +: 8] <= sp_mid_data[i5*32 + 8 +: 8];
					sp_end_data[i5*32 + 16 +: 8] <= sp_pk_end[i5*4 + 2] ? (sp_khs1_r[i5*2 + 0] ? sp_k_a[SP+1+R_STAGE][i5*16 + 0 +: 8] : pko_comb[i5*16 + 0 +: 8]) : sp_mid_data[i5*32 + 16 +: 8];
					sp_end_data[i5*32 + 24 +: 8] <= sp_pk_end[i5*4 + 3] ? (sp_khs1_r[i5*2 + 1] ? sp_k_a[SP+1+R_STAGE][i5*16 + 8 +: 8] : pko_comb[i5*16 + 8 +: 8]) : sp_mid_data[i5*32 + 24 +: 8];
				end
			end
		end

		assign s_data_lat6 = sp_end_data;
	end else begin : g_nosh_pipe
		assign s_data_lat6 = fpu_res;
	end
	endgenerate

	integer q;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			busy      <= 1'b0;
			busy_ctl  <= 1'b0;
			busy_op_l <= {NPHYS{1'b0}};
			busy_ka   <= {NPHYS{1'b0}};
			busy_kb   <= {NPHYS{1'b0}};
			busy_kc   <= {NPHYS{1'b0}};
			busy_a_l  <= {(NPHYS*4){1'b0}};
			busy_b_l  <= {(NPHYS*4){1'b0}};
			busy_c_l  <= {(NPHYS*4){1'b0}};
			k_op  <= 4'd0;
			k_rm  <= 3'd0;
			k_hs  <= 2'd0;
			k_sat <= 1'b0;
			k_a   <= {(NPHYS*16){1'b0}};
			k_b   <= {(NPHYS*16){1'b0}};
			k_c   <= {(NPHYS*16){1'b0}};
		end else begin
			if (en) begin
				busy      <= mine_pk_bz;
				busy_ctl  <= mine_pk_bz;
				busy_op_l <= {NPHYS{mine_pk_bz}};
				busy_ka   <= {NPHYS{mine_pk_ka}};
				busy_kb   <= {NPHYS{mine_pk_kb}};
				busy_kc   <= {NPHYS{mine_pk_kc}};
				busy_a_l[NPHYS*2-1:0]            <= {(NPHYS*2){mine_pk_al}};
				busy_a_l[NPHYS*4-1:NPHYS*2]      <= {(NPHYS*2){mine_pk_ah}};
				busy_b_l[NPHYS*2-1:0]            <= {(NPHYS*2){mine_pk_bl}};
				busy_b_l[NPHYS*4-1:NPHYS*2]      <= {(NPHYS*2){mine_pk_bh}};
				busy_c_l[NPHYS*2-1:0]            <= {(NPHYS*2){mine_pk_cl}};
				busy_c_l[NPHYS*4-1:NPHYS*2]      <= {(NPHYS*2){mine_pk_ch}};
			end
			if (mine_pk && en && en_post_fp1[0]) begin
				k_op  <= pop_k;
				k_rm  <= rm_k;
				k_hs  <= hs_k;
				k_sat <= sat_k;
			end
			for (q = 0; q < NPHYS; q = q + 1) begin
				if (SH && x_valid && (x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && x_uop[ATG_UOP_WRD] && pk_fp_grp[q % 8] && !busy_ka[q] && en) begin
					if (en_post_fp1[8 + (q % 8)])
						k_a[q*16 + 0 +: 8] <= x_a[q*32 + 16 +: 8];
					if (en_post_fp2[q % 8])
						k_a[q*16 + 8 +: 8] <= x_a[q*32 + 24 +: 8];
				end
				if (SH && x_valid && (x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && x_uop[ATG_UOP_WRD] && pk_fp_grp[q % 8] && !busy_kb[q] && en) begin
					if (en_post_fp2[8 + (q % 8)])
						k_b[q*16 + 0 +: 8] <= (hsel == 2'd3) ? x_b[q*32 + 0 +: 8] : x_b[q*32 + 16 +: 8];
					if (en_post_fp3[q % 8])
						k_b[q*16 + 8 +: 8] <= (hsel == 2'd3) ? x_b[q*32 + 8 +: 8] : x_b[q*32 + 24 +: 8];
				end
				if (SH && x_valid && (x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && x_uop[ATG_UOP_WRD] && pk_fp_grp[q % 8] && !busy_kc[q] && en) begin
					if (en_post_fp3[8 + (q % 8)])
						k_c[q*16 + 0 +: 8] <= x_c[q*32 + 16 +: 8];
					if (en_post_fp1[1 + (q % 7)])
						k_c[q*16 + 8 +: 8] <= x_c[q*32 + 24 +: 8];
				end
			end
		end
	end

	/* Optional Stage 7 output register when SHORT_LAT > 6 */
	wire [DW-1:0] s_data_pre = s_data_lat6;
	wire          base_valid     = (SH_PIPE_LAT == 9) ? s9_valid     : (SH_PIPE_LAT == 8) ? s8_valid     : s6_valid;
	wire [7:0]    base_valid_rep = (SH_PIPE_LAT == 9) ? s9_valid_rep : (SH_PIPE_LAT == 8) ? s8_valid_rep : s6_valid_rep;
	wire [WARP_W-1:0] base_warp  = (SH_PIPE_LAT == 9) ? s9_warp      : (SH_PIPE_LAT == 8) ? s8_warp      : s6_warp;
	wire [GRP_W-1:0]  base_grp   = (SH_PIPE_LAT == 9) ? s9_grp       : (SH_PIPE_LAT == 8) ? s8_grp       : s6_grp;
	wire [6:0]        base_rd    = (SH_PIPE_LAT == 9) ? s9_rd        : (SH_PIPE_LAT == 8) ? s8_rd        : s6_rd;
	wire [NPHYS-1:0]  base_lanes = (SH_PIPE_LAT == 9) ? s9_lanes     : (SH_PIPE_LAT == 8) ? s8_lanes     : s6_lanes;
	generate
	if (SHORT_LAT > SH_PIPE_LAT) begin : g_lat7_out
		localparam integer EXTRA = SHORT_LAT - SH_PIPE_LAT;
		(* shreg_extract = "no" *) reg [EXTRA-1:0]      ex_valid;
		(* shreg_extract = "no", keep = "true" *) reg [7:0] ex_valid_rep [0:EXTRA-1];
		(* shreg_extract = "no" *) reg [WARP_W-1:0]     ex_warp  [0:EXTRA-1];
		(* shreg_extract = "no" *) reg [GRP_W-1:0]      ex_grp   [0:EXTRA-1];
		(* shreg_extract = "no" *) reg [6:0]            ex_rd    [0:EXTRA-1];
		(* shreg_extract = "no" *) reg [NPHYS-1:0]      ex_lanes [0:EXTRA-1];
		(* shreg_extract = "no" *) reg [DW-1:0]         ex_data  [0:EXTRA-1];
		integer ke;
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				ex_valid <= {EXTRA{1'b0}};
				for (ke = 0; ke < EXTRA; ke = ke + 1) begin
					ex_valid_rep[ke] <= 8'd0;
					ex_warp[ke]      <= {WARP_W{1'b0}};
					ex_grp[ke]       <= {GRP_W{1'b0}};
					ex_rd[ke]        <= 7'd0;
					ex_lanes[ke]     <= {NPHYS{1'b0}};
				end
			end else if (en) begin
				ex_valid[0]     <= base_valid;
				ex_valid_rep[0] <= base_valid_rep;
				ex_warp[0]      <= base_warp;
				ex_grp[0]       <= base_grp;
				ex_rd[0]        <= base_rd;
				ex_lanes[0]     <= base_lanes;
				for (ke = 1; ke < EXTRA; ke = ke + 1) begin
					ex_valid[ke]     <= ex_valid[ke-1];
					ex_valid_rep[ke] <= {8{ex_valid[ke-1]}};
					ex_warp[ke]      <= ex_warp[ke-1];
					ex_grp[ke]       <= ex_grp[ke-1];
					ex_rd[ke]        <= ex_rd[ke-1];
					ex_lanes[ke]     <= ex_lanes[ke-1];
				end
			end
		end
		always @(posedge clk) begin
			if (en) begin
				ex_data[0] <= s_data_pre;
				for (ke = 1; ke < EXTRA; ke = ke + 1)
					ex_data[ke] <= ex_data[ke-1];
			end
		end
		assign s_valid     = ex_valid[EXTRA-1];
		assign s_valid_rep = ex_valid_rep[EXTRA-1];
		assign s_warp      = ex_warp[EXTRA-1];
		assign s_grp       = ex_grp[EXTRA-1];
		assign s_rd        = ex_rd[EXTRA-1];
		assign s_lanes     = ex_lanes[EXTRA-1];
		assign s_data      = ex_data[EXTRA-1];
		wire unused_s6_vrep = &{1'b0, s6_valid_rep, s8_valid_rep, s8_valid, s8_warp, s8_grp, s8_rd, s8_lanes,
			s9_valid_rep, s9_valid, s9_warp, s9_grp, s9_rd, s9_lanes};
	end else begin : g_lat6_out
		assign s_valid     = base_valid;
		assign s_valid_rep = base_valid_rep;
		assign s_warp      = base_warp;
		assign s_grp       = base_grp;
		assign s_rd        = base_rd;
		assign s_lanes     = base_lanes;
		assign s_data      = s_data_pre;
		wire unused_s6_vrep = &{1'b0, s6_valid_rep, s8_valid_rep, s8_valid, s8_warp, s8_grp, s8_rd, s8_lanes,
			s9_valid_rep, s9_valid, s9_warp, s9_grp, s9_rd, s9_lanes};
	end
	endgenerate

	assign x_ready = !busy;

	assign fwd_ex4_valid = 1'b0;
	assign fwd_ex4_warp  = {WARP_W{1'b0}};
	assign fwd_ex4_grp   = {GRP_W{1'b0}};
	assign fwd_ex4_rd    = 7'd0;
	assign fwd_ex4_data  = {DW{1'b0}};
	assign fwd_ex4_lanes = {NPHYS{1'b0}};

	assign fwd_ex5_valid = 1'b0;
	assign fwd_ex5_warp  = {WARP_W{1'b0}};
	assign fwd_ex5_grp   = {GRP_W{1'b0}};
	assign fwd_ex5_rd    = 7'd0;
	assign fwd_ex5_data  = {DW{1'b0}};
	assign fwd_ex5_lanes = {NPHYS{1'b0}};

	wire unused_s5 = &{1'b0, s5_valid, s5_warp, s5_grp, s5_rd, s5_mask};
	wire unused_ok = &{1'b0, x_last, x_sbe, x_pc, x_mask[2*NPHYS-1:NPHYS], x_info, x_uop,
		k_op, k_rm, k_hs, k_sat, k_a, k_b, k_c, hsel, (SHORT_LAT != 0), (NWARPS != 0), unused_s5};
endmodule

`default_nettype wire
`else
/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_fpu: The fp32 unit of the SU, NPHYS lanes: fadd/fsub/fmul/fmadd
 * family (FMA on DSPs), fmin/fmax, fsgnj, fround, fcvt, feq/flt/fle/fne
 * (Boolean), fract, sat; also the integer mul* (DSP). Short pipeline.
 *
 * Takes every group of a uop whose unit is FPU (x_ready is 1 but in the
 * busy cycle of PK_SHARED, below) and
 * presents its result on s_* exactly SHORT_LAT cycles after x_valid, in
 * order, like atg_su_alu.  IEEE binary32 with the rules of design §3.1:
 * one rounding under the uop's rm (0 RNE, 1 RTZ, 2 RDN, 3 RUP, 4 RMM,
 * 7 = RNE), denormals flushed on input and output, canonical NaN
 * 0x7FC00000.  fadd/fsub/fmul and the fmadd family share one fused
 * datapath (am_fp_fma_p in atg_su_fpu_op, one per lane); fract = x - floor(x)
 * through the same datapath (RNE); compares write Boolean (all ones/0);
 * the sat bit clamps float results to [0, 1].  mul* are the integer
 * multiplies of RISC-V M.  The reference is the reference model gsi1fp.
 *
 * PK_SHARED (with PACKED): this unit also takes the packed unit's fp16
 * operations (fadd2/fsub2/fmul2/ffma2/fmin2/fmax2/fcmp*2, atg_su_pk does
 * the others) and does them on its fp32 datapath, a half a cycle: the low
 * halves in the cycle it takes the group, the high halves (from operands
 * kept then) in the next, in which x_ready is 0 (atg_su_pk's x_ready is 0
 * in that cycle too, and no FPU or PK group is taken).  The result is the
 * same, SHORT_LAT cycles after x_valid: the operands to fp32 (exact,
 * flushed, am_fp_h2f), fma rounded to odd (rm 5, 6 for RDN's zero
 * sign; am_fp_rnd), the result to fp16 under rm with am_fp_hrnd
 * (one rounding of the exact result), min, max and the compares exact;
 * then hsel and sat as in atg_su_pk.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_fpu #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
	parameter SHORT_LAT = 6,	/* Cycles from x_valid to the short result (one fixed pipeline for classes a and f, design §3.1.1) */
	parameter PACKED = 0,	/* Packed fp16 arithmetic present (atg_su_pk) */
	parameter PK_SHARED = 0	/* With PACKED: the fp16 arithmetic on this unit's fp32 datapath, a half a cycle (above) */
) (
	input wire clk,
	input wire rst_n,
	input wire en,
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
	/* Short result to atg_su_wb (exactly SHORT_LAT cycles after x_valid) */
	output wire s_valid,
	output wire [7:0] s_valid_rep,
	output wire [WARP_W-1:0] s_warp,
	output wire [GRP_W-1:0] s_grp,
	output wire [6:0] s_rd,
	output wire [NPHYS*32-1:0] s_data,
	output wire [NPHYS-1:0] s_lanes,

	/* Forwarding buses (to atg_su_opd) */
	output wire fwd_ex4_valid,
	output wire [WARP_W-1:0] fwd_ex4_warp,
	output wire [GRP_W-1:0] fwd_ex4_grp,
	output wire [6:0] fwd_ex4_rd,
	output wire [NPHYS*32-1:0] fwd_ex4_data,
	output wire [NPHYS-1:0] fwd_ex4_lanes,

	output wire fwd_ex5_valid,
	output wire [WARP_W-1:0] fwd_ex5_warp,
	output wire [GRP_W-1:0] fwd_ex5_grp,
	output wire [6:0] fwd_ex5_rd,
	output wire [NPHYS*32-1:0] fwd_ex5_data,
	output wire [NPHYS-1:0] fwd_ex5_lanes
);
`include "atg_su_uop.vh"
`include "atg_su_fp.vh"
`include "atg_su_fp16.vh"

	localparam DW = NPHYS * 32;

	localparam SH = PK_SHARED != 0 && PACKED != 0;

	wire rst_p = !rst_n;

	/* busy: the cycle of the high halves of a packed group (PK_SHARED). */
	(* max_fanout = 12 *) reg busy;
	(* max_fanout = 12 *) wire mine = x_valid && x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU && x_uop[ATG_UOP_WRD] && !busy;
	(* max_fanout = 12 *) wire [4:0] op = x_uop[ATG_UOP_OP +: 5];
	(* max_fanout = 12 *) wire [2:0] rm = x_uop[ATG_UOP_RM +: 3];
	(* max_fanout = 12 *) wire sat = x_uop[ATG_UOP_MOD + 6];
	/* A packed fp16 operation taken (PK_SHARED). */
	(* max_fanout = 12 *) wire [3:0] pop = x_uop[ATG_UOP_OP +: 4];
	wire pk_fp = pop <= ATG_PK_FMAX2[3:0] || (pop >= ATG_PK_FCMPLT2[3:0] && pop <= ATG_PK_FCMPNE2[3:0]);
	(* max_fanout = 12 *) wire mine_pk = SH && x_valid && x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK && x_uop[ATG_UOP_WRD] &&
		pk_fp && !busy;
	(* max_fanout = 12 *) wire [1:0] hsel = x_uop[ATG_UOP_HSEL +: 2];
	/* The high halves' operation and operands, kept for the busy cycle. */
	(* max_fanout = 12 *) reg [3:0] k_op;
	(* max_fanout = 12 *) reg [2:0] k_rm;
	(* max_fanout = 12 *) reg [1:0] k_hs;
	(* max_fanout = 12 *) reg k_sat;
	reg [NPHYS*16-1:0] k_a, k_b, k_c;


	/* A packed fp16 operation o (atg_su_pk's half): the FPU operation that
	 * does it on the fp32 operands (fcmpge2: le with them swapped). */
	function [4:0] pkop;
		input [3:0] o;
		case (o)
		ATG_PK_FADD2[3:0]: pkop = ATG_FPU_FADD[4:0];
		ATG_PK_FSUB2[3:0]: pkop = ATG_FPU_FSUB[4:0];
		ATG_PK_FMUL2[3:0]: pkop = ATG_FPU_FMUL[4:0];
		ATG_PK_FFMA2[3:0]: pkop = ATG_FPU_FMADD[4:0];
		ATG_PK_FMIN2[3:0]: pkop = ATG_FPU_FMIN[4:0];
		ATG_PK_FMAX2[3:0]: pkop = ATG_FPU_FMAX[4:0];
		ATG_PK_FCMPLT2[3:0]: pkop = ATG_FPU_FLT[4:0];
		ATG_PK_FCMPGE2[3:0]: pkop = ATG_FPU_FLE[4:0];
		ATG_PK_FCMPEQ2[3:0]: pkop = ATG_FPU_FEQ[4:0];
		default: pkop = ATG_FPU_FNE[4:0];
		endcase
	endfunction

	/* The lanes: this unit's operation, a packed group's low halves (the
	 * high ones from rs1 for hsel 10), or in the busy cycle the kept high
	 * halves (those of rs1 for hsel 01); each lane's one multiplier. */
	wire [DW-1:0] fpu_res;
	wire [DW-1:0] s_data_lat6;
	genvar gl;
	generate
	for (gl = 0; gl < NPHYS; gl = gl + 1) begin : g_lane
		wire [31:0] res;
		if (SH) begin : g_core_sh
			/* the packed halves (kept ones in the busy cycle), to fp32 */
			wire [3:0] po = busy ? k_op : pop;
			wire [15:0] bsw = hsel == 2'd3 ? x_b[gl*32 + 16 +: 16] : x_b[gl*32 +: 16];
			wire [15:0] ha = busy ? k_a[gl*16 +: 16] : x_a[gl*32 +: 16];
			wire [15:0] hb = busy ? k_b[gl*16 +: 16] : bsw;
			wire [15:0] hc = busy ? k_c[gl*16 +: 16] : x_c[gl*32 +: 16];
			wire [31:0] fa, fb, fc;
			am_fp_h2f #(.DENORM(0), .LAT(0)) u_ha (.h(po == ATG_PK_FCMPGE2[3:0] ? hb : ha), .f(fa));
			am_fp_h2f #(.DENORM(0), .LAT(0)) u_hb (.h(po == ATG_PK_FCMPGE2[3:0] ? ha : hb), .f(fb));
			am_fp_h2f #(.DENORM(0), .LAT(0)) u_hc (.h(hc), .f(fc));
			wire pk = busy || mine_pk;
			wire [4:0] lo = pk ? pkop(po) : op;
			wire [31:0] la = pk ? fa : x_a[gl*32 +: 32];
			wire [31:0] lb = pk ? fb : x_b[gl*32 +: 32];
			wire [31:0] lc = pk ? fc : x_c[gl*32 +: 32];
			wire [2:0] lr = pk ? ((busy ? k_rm : rm) == 3'd2 ? 3'd6 : 3'd5) : rm;
			am_fpu_core #(.LAT(4)) u_core (
				.clk(clk),
				.rst_n(rst_n),
				.en(en),
				.op(lo),
				.rm(lr),
				.sat(!pk && sat),
				.a(la),
				.b(lb),
				.c(lc),
				.res(res)
			);
		end else begin : g_core_nosh
`ifdef __ICARUS__
			wire [4:0]  sim_op  = mine ? op : 5'd0;
			wire [2:0]  sim_rm  = mine ? rm : 3'd0;
			wire        sim_sat = mine && sat;
			wire [31:0] sim_a   = mine ? x_a[gl*32 +: 32] : 32'd0;
			wire [31:0] sim_b   = mine ? x_b[gl*32 +: 32] : 32'd0;
			wire [31:0] sim_c   = mine ? x_c[gl*32 +: 32] : 32'd0;
`else
			wire [4:0] op_l;
			wire [2:0] rm_l;
			wire       sat_l;
`ifdef SYNTH_KINTEX7
			genvar gbop;
			for (gbop = 0; gbop < 5; gbop = gbop + 1) begin : g_buf_op
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_op (.I0(op[gbop]), .O(op_l[gbop]));
			end
			for (gbop = 0; gbop < 3; gbop = gbop + 1) begin : g_buf_rm
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rm (.I0(rm[gbop]), .O(rm_l[gbop]));
			end
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_sat (.I0(sat), .O(sat_l));
`elsif SYNTH_KINTEX_ULTRASCALE
			genvar gbop;
			for (gbop = 0; gbop < 5; gbop = gbop + 1) begin : g_buf_op
				assign op_l[gbop] = op[gbop];
			end
			for (gbop = 0; gbop < 3; gbop = gbop + 1) begin : g_buf_rm
				assign rm_l[gbop] = rm[gbop];
			end
			assign sat_l = sat;
`else
			assign op_l  = op;
			assign rm_l  = rm;
			assign sat_l = sat;
`endif
			wire [4:0]  sim_op  = op_l;
			wire [2:0]  sim_rm  = rm_l;
			wire        sim_sat = sat_l;
			wire [31:0] sim_a   = x_a[gl*32 +: 32];
			wire [31:0] sim_b   = x_b[gl*32 +: 32];
			wire [31:0] sim_c   = x_c[gl*32 +: 32];
`endif
			am_fpu_core #(.LAT(SHORT_LAT > 6 ? 6 : SHORT_LAT)) u_core (
				.clk(clk),
				.rst_n(rst_n),
				.en(en),
				.op(sim_op),
				.rm(sim_rm),
				.sat(sim_sat),
				.a(sim_a),
				.b(sim_b),
				.c(sim_c),
				.res(res)
			);
		end
		assign fpu_res[gl*32 +: 32] = res;
	end
	endgenerate

	/* Pipeline control registers for Stages 1 to 6 */
	(* shreg_extract = "no", max_fanout = 12 *) reg s1_valid, s2_valid, s3_valid, s4_valid, s5_valid, s6_valid;
	(* shreg_extract = "no", keep = "true" *) reg [7:0] s6_valid_rep;
	(* shreg_extract = "no", max_fanout = 12 *) reg [WARP_W-1:0] s1_warp, s2_warp, s3_warp, s4_warp, s5_warp, s6_warp;
	(* shreg_extract = "no", max_fanout = 12 *) reg [GRP_W-1:0]  s1_grp,  s2_grp,  s3_grp,  s4_grp,  s5_grp,  s6_grp;
	(* shreg_extract = "no", max_fanout = 12 *) reg [6:0]        s1_rd,   s2_rd,   s3_rd,   s4_rd,   s5_rd,   s6_rd;
	(* shreg_extract = "no", max_fanout = 12 *) reg [NPHYS-1:0]  s1_mask, s2_mask, s3_mask, s4_mask, s5_mask, s6_lanes;

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			s1_valid <= 1'b0; s2_valid <= 1'b0; s3_valid <= 1'b0; s4_valid <= 1'b0; s5_valid <= 1'b0; s6_valid <= 1'b0;
			s6_valid_rep <= 8'd0;
			s1_warp  <= 0;    s2_warp  <= 0;    s3_warp  <= 0;    s4_warp  <= 0;    s5_warp  <= 0;    s6_warp  <= 0;
			s1_grp   <= 0;    s2_grp   <= 0;    s3_grp   <= 0;    s4_grp   <= 0;    s5_grp   <= 0;    s6_grp   <= 0;
			s1_rd    <= 0;    s2_rd    <= 0;    s3_rd    <= 0;    s4_rd    <= 0;    s5_rd    <= 0;    s6_rd    <= 0;
			s1_mask  <= 0;    s2_mask  <= 0;    s3_mask  <= 0;    s4_mask  <= 0;    s5_mask  <= 0;    s6_lanes <= 0;
		end else if (en) begin
			s1_valid <= mine || mine_pk;
			s1_warp  <= x_warp;
			s1_grp   <= x_grp;
			s1_rd    <= x_uop[ATG_UOP_RD +: 7];
			s1_mask  <= x_mask[NPHYS-1:0];

			s2_valid <= s1_valid; s2_warp <= s1_warp; s2_grp <= s1_grp; s2_rd <= s1_rd; s2_mask  <= s1_mask;
			s3_valid <= s2_valid; s3_warp <= s2_warp; s3_grp <= s2_grp; s3_rd <= s2_rd; s3_mask  <= s2_mask;
			s4_valid <= s3_valid; s4_warp <= s3_warp; s4_grp <= s3_grp; s4_rd <= s3_rd; s4_mask  <= s3_mask;
			s5_valid <= s4_valid; s5_warp <= s4_warp; s5_grp <= s4_grp; s5_rd <= s4_rd; s5_mask  <= s4_mask;
			s6_valid <= s5_valid; s6_warp <= s5_warp; s6_grp <= s5_grp; s6_rd <= s5_rd; s6_lanes <= s5_mask;
			s6_valid_rep <= {8{s5_valid}};
		end
	end

	generate
	if (SH) begin : g_sh_pipe
		(* shreg_extract = "no", max_fanout = 12 *) reg s1_pk, s2_pk, s3_pk, s4_pk, s5_pk, s6_pk;
		(* shreg_extract = "no", max_fanout = 12 *) reg [1:0] s1_hsel, s2_hsel, s3_hsel, s4_hsel;
		(* shreg_extract = "no", max_fanout = 12 *) reg s1_sat, s2_sat, s3_sat, s4_sat;
		(* shreg_extract = "no", max_fanout = 12 *) reg [3:0] s1_pop, s2_pop, s3_pop, s4_pop;
		(* shreg_extract = "no", max_fanout = 12 *) reg [2:0] s1_rm, s2_rm, s3_rm, s4_rm;
		(* shreg_extract = "no" *) reg [NPHYS*16-1:0] s1_xa, s2_xa, s3_xa, s4_xa;
		(* shreg_extract = "no", max_fanout = 12 *) reg s1_busy, s2_busy, s3_busy, s4_busy;
		(* shreg_extract = "no", max_fanout = 12 *) reg [3:0] s1_k_op, s2_k_op, s3_k_op, s4_k_op, s5_k_op;
		(* shreg_extract = "no", max_fanout = 12 *) reg [2:0] s1_k_rm, s2_k_rm, s3_k_rm, s4_k_rm, s5_k_rm;
		(* shreg_extract = "no", max_fanout = 12 *) reg [1:0] s1_k_hs, s2_k_hs, s3_k_hs, s4_k_hs, s5_k_hs;
		(* shreg_extract = "no", max_fanout = 12 *) reg s1_k_sat, s2_k_sat, s3_k_sat, s4_k_sat, s5_k_sat;
		(* shreg_extract = "no" *) reg [NPHYS*16-1:0] s1_k_a, s2_k_a, s3_k_a, s4_k_a, s5_k_a;
		(* shreg_extract = "no" *) reg [DW-1:0] s5_data;
		(* shreg_extract = "no", max_fanout = 12 *) reg [DW-1:0] s6_data;

		wire [NPHYS*16-1:0] pko_comb;
		genvar g4;
		for (g4 = 0; g4 < NPHYS; g4 = g4 + 1) begin : g_pko
			wire [31:0] res4 = fpu_res[g4*32 +: 32];
			wire [3:0] po4 = s5_pk ? s5_k_op : s4_pop;
			wire [2:0] hr4 = s5_pk ? s5_k_rm : s4_rm;
			wire sat4 = s5_pk ? s5_k_sat : s4_sat;
			wire [9:0] he4;
			wire he4_bo;
			wire [15:0] hn4;
			am_sub #(.W(10)) u_he (.a({2'd0, res4[30:23]}), .b(10'd112), .bi(1'b0), .d(he4), .bo(he4_bo));
			am_fp_hrnd #(.LAT(0)) u_hn (.s(res4[31]), .e(he4), .m({1'b1, res4[22:13]}), .g(res4[12]), .st(|res4[11:0]),
				.rm(hr4), .h(hn4));
			wire [15:0] f2h4 = res4[30:23] == 8'hFF ? (res4[22:0] != 0 ? 16'h7E00 : {res4[31], 5'h1F, 10'd0}) :
				res4[30:23] == 8'd0 ? {res4[31], 15'd0} : hn4;
			wire [15:0] ph4 = po4 >= ATG_PK_FCMPLT2[3:0] ? res4[15:0] : f2h4;
			wire [15:0] pko4 = sat4 && po4 < ATG_PK_FCMPLT2[3:0] ? atg_su_hsat(ph4) : ph4;
			assign pko_comb[g4*16 +: 16] = pko4;
			wire unused_he4 = &{1'b0, he4_bo, s1_busy, s2_busy, s3_busy, s4_busy, s6_pk};
		end

		integer p, i5;
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				s1_pk    <= 0; s2_pk    <= 0; s3_pk    <= 0; s4_pk    <= 0; s5_pk    <= 0; s6_pk <= 0;
				s1_hsel  <= 0; s2_hsel  <= 0; s3_hsel  <= 0; s4_hsel  <= 0;
				s1_sat   <= 0; s2_sat   <= 0; s3_sat   <= 0; s4_sat   <= 0;
				s1_pop   <= 0; s2_pop   <= 0; s3_pop   <= 0; s4_pop   <= 0;
				s1_rm    <= 0; s2_rm    <= 0; s3_rm    <= 0; s4_rm    <= 0;
				s1_xa    <= 0; s2_xa    <= 0; s3_xa    <= 0; s4_xa    <= 0;
				s1_busy  <= 0; s2_busy  <= 0; s3_busy  <= 0; s4_busy  <= 0;
				s1_k_op  <= 0; s2_k_op  <= 0; s3_k_op  <= 0; s4_k_op  <= 0; s5_k_op  <= 0;
				s1_k_rm  <= 0; s2_k_rm  <= 0; s3_k_rm  <= 0; s4_k_rm  <= 0; s5_k_rm  <= 0;
				s1_k_hs  <= 0; s2_k_hs  <= 0; s3_k_hs  <= 0; s4_k_hs  <= 0; s5_k_hs  <= 0;
				s1_k_sat <= 0; s2_k_sat <= 0; s3_k_sat <= 0; s4_k_sat <= 0; s5_k_sat <= 0;
				s1_k_a   <= 0; s2_k_a   <= 0; s3_k_a   <= 0; s4_k_a   <= 0; s5_k_a   <= 0;
				s5_data  <= 0; s6_data  <= 0;
			end else if (en) begin
				s1_pk    <= mine_pk;
				s1_hsel  <= hsel;
				s1_sat   <= sat;
				s1_pop   <= pop;
				s1_rm    <= rm;
				for (p = 0; p < NPHYS; p = p + 1)
					s1_xa[p*16 +: 16] <= x_a[p*32 +: 16];
				s1_busy  <= busy;
				s1_k_op  <= pop;
				s1_k_rm  <= rm;
				s1_k_hs  <= hsel;
				s1_k_sat <= sat;
				for (p = 0; p < NPHYS; p = p + 1)
					s1_k_a[p*16 +: 16] <= x_a[p*32 + 16 +: 16];

				s2_pk   <= s1_pk;   s2_hsel <= s1_hsel; s2_sat <= s1_sat;
				s2_pop  <= s1_pop;  s2_rm   <= s1_rm;   s2_xa  <= s1_xa;   s2_busy  <= s1_busy;
				s2_k_op <= s1_k_op; s2_k_rm <= s1_k_rm; s2_k_hs <= s1_k_hs; s2_k_sat <= s1_k_sat;
				s2_k_a  <= s1_k_a;

				s3_pk   <= s2_pk;   s3_hsel <= s2_hsel; s3_sat <= s2_sat;
				s3_pop  <= s2_pop;  s3_rm   <= s2_rm;   s3_xa  <= s2_xa;   s3_busy  <= s2_busy;
				s3_k_op <= s2_k_op; s3_k_rm <= s2_k_rm; s3_k_hs <= s2_k_hs; s3_k_sat <= s2_k_sat;
				s3_k_a  <= s2_k_a;

				s4_pk   <= s3_pk;   s4_hsel <= s3_hsel; s4_sat <= s3_sat;
				s4_pop  <= s3_pop;  s4_rm   <= s3_rm;   s4_xa  <= s3_xa;   s4_busy  <= s3_busy;
				s4_k_op <= s3_k_op; s4_k_rm <= s3_k_rm; s4_k_hs <= s3_k_hs; s4_k_sat <= s3_k_sat;
				s4_k_a  <= s3_k_a;

				s5_pk    <= s4_pk;
				s5_k_op  <= s4_k_op;
				s5_k_rm  <= s4_k_rm;
				s5_k_sat <= s4_k_sat;
				s5_k_hs  <= s4_k_hs;
				s5_k_a   <= s4_k_a;
				for (i5 = 0; i5 < NPHYS; i5 = i5 + 1) begin
					s5_data[i5*32 +: 32] <= s4_pk ?
						{16'd0, (s4_hsel == 2'd2) ? s4_xa[i5*16 +: 16] : pko_comb[i5*16 +: 16]} :
						fpu_res[i5*32 +: 32];
				end

				s6_pk <= s5_pk;
				for (i5 = 0; i5 < NPHYS; i5 = i5 + 1) begin
					if (s5_pk) begin
						s6_data[i5*32 +: 16]      <= s5_data[i5*32 +: 16];
						s6_data[i5*32 + 16 +: 16] <= (s5_k_hs == 2'd1) ?
							s5_k_a[i5*16 +: 16] : pko_comb[i5*16 +: 16];
					end else begin
						s6_data[i5*32 +: 32] <= s5_data[i5*32 +: 32];
					end
				end
			end
		end

		assign s_data_lat6 = s6_data;
	end else begin : g_nosh_pipe
		assign s_data_lat6 = fpu_res;
	end
	endgenerate

	integer q;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			busy <= 1'b0;
			k_op <= 4'd0;
			k_rm <= 3'd0;
			k_hs <= 2'd0;
			k_sat <= 1'b0;
			k_a <= {(NPHYS*16){1'b0}};
			k_b <= {(NPHYS*16){1'b0}};
			k_c <= {(NPHYS*16){1'b0}};
		end else begin
			if (en)
				busy <= mine_pk;
			if (mine_pk && en) begin
				k_op <= pop;
				k_rm <= rm;
				k_hs <= hsel;
				k_sat <= sat;
				for (q = 0; q < NPHYS; q = q + 1) begin
					k_a[q*16 +: 16] <= x_a[q*32 + 16 +: 16];
					k_b[q*16 +: 16] <= hsel == 2'd3 ? x_b[q*32 +: 16] : x_b[q*32 + 16 +: 16];
					k_c[q*16 +: 16] <= x_c[q*32 + 16 +: 16];
				end
			end
		end
	end

	/* Optional Stage 7 output register when SHORT_LAT > 6 */
	wire [DW-1:0] s_data_pre = s_data_lat6;
	generate
	if (SHORT_LAT > 6) begin : g_lat7_out
		localparam integer EXTRA = SHORT_LAT - 6;
		(* shreg_extract = "no" *) reg [EXTRA-1:0]      ex_valid;
		(* shreg_extract = "no", keep = "true" *) reg [7:0] ex_valid_rep [0:EXTRA-1];
		(* shreg_extract = "no" *) reg [WARP_W-1:0]     ex_warp  [0:EXTRA-1];
		(* shreg_extract = "no" *) reg [GRP_W-1:0]      ex_grp   [0:EXTRA-1];
		(* shreg_extract = "no" *) reg [6:0]            ex_rd    [0:EXTRA-1];
		(* shreg_extract = "no" *) reg [NPHYS-1:0]      ex_lanes [0:EXTRA-1];
		(* shreg_extract = "no" *) reg [DW-1:0]         ex_data  [0:EXTRA-1];
		integer ke;
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				ex_valid <= {EXTRA{1'b0}};
				for (ke = 0; ke < EXTRA; ke = ke + 1) begin
					ex_valid_rep[ke] <= 8'd0;
					ex_warp[ke]      <= {WARP_W{1'b0}};
					ex_grp[ke]       <= {GRP_W{1'b0}};
					ex_rd[ke]        <= 7'd0;
					ex_lanes[ke]     <= {NPHYS{1'b0}};
				end
			end else if (en) begin
				ex_valid[0]     <= s6_valid;
				ex_valid_rep[0] <= {8{s6_valid}};
				ex_warp[0]      <= s6_warp;
				ex_grp[0]       <= s6_grp;
				ex_rd[0]        <= s6_rd;
				ex_lanes[0]     <= s6_lanes;
				for (ke = 1; ke < EXTRA; ke = ke + 1) begin
					ex_valid[ke]     <= ex_valid[ke-1];
					ex_valid_rep[ke] <= {8{ex_valid[ke-1]}};
					ex_warp[ke]      <= ex_warp[ke-1];
					ex_grp[ke]       <= ex_grp[ke-1];
					ex_rd[ke]        <= ex_rd[ke-1];
					ex_lanes[ke]     <= ex_lanes[ke-1];
				end
			end
		end
		always @(posedge clk) begin
			if (en) begin
				ex_data[0] <= s_data_pre;
				for (ke = 1; ke < EXTRA; ke = ke + 1)
					ex_data[ke] <= ex_data[ke-1];
			end
		end
		assign s_valid     = ex_valid[EXTRA-1];
		assign s_valid_rep = ex_valid_rep[EXTRA-1];
		assign s_warp      = ex_warp[EXTRA-1];
		assign s_grp       = ex_grp[EXTRA-1];
		assign s_rd        = ex_rd[EXTRA-1];
		assign s_lanes     = ex_lanes[EXTRA-1];
		assign s_data      = ex_data[EXTRA-1];
		wire unused_s6_vrep = &{1'b0, s6_valid_rep};
	end else begin : g_lat6_out
		assign s_valid     = s6_valid;
		assign s_valid_rep = s6_valid_rep;
		assign s_warp      = s6_warp;
		assign s_grp       = s6_grp;
		assign s_rd        = s6_rd;
		assign s_lanes     = s6_lanes;
		assign s_data      = s_data_pre;
	end
	endgenerate

	assign x_ready = !busy;

	assign fwd_ex4_valid = 1'b0;
	assign fwd_ex4_warp  = {WARP_W{1'b0}};
	assign fwd_ex4_grp   = {GRP_W{1'b0}};
	assign fwd_ex4_rd    = 7'd0;
	assign fwd_ex4_data  = {DW{1'b0}};
	assign fwd_ex4_lanes = {NPHYS{1'b0}};

	assign fwd_ex5_valid = 1'b0;
	assign fwd_ex5_warp  = {WARP_W{1'b0}};
	assign fwd_ex5_grp   = {GRP_W{1'b0}};
	assign fwd_ex5_rd    = 7'd0;
	assign fwd_ex5_data  = {DW{1'b0}};
	assign fwd_ex5_lanes = {NPHYS{1'b0}};

	wire unused_s5 = &{1'b0, s5_valid, s5_warp, s5_grp, s5_rd, s5_mask};
	wire unused_ok = &{1'b0, x_last, x_sbe, x_pc, x_mask[2*NPHYS-1:NPHYS], x_info, x_uop,
		k_op, k_rm, k_hs, k_sat, k_a, k_b, k_c, hsel, (SHORT_LAT != 0), (NWARPS != 0), unused_s5};
endmodule

`default_nettype wire
`endif
