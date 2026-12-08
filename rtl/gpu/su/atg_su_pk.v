/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_pk: The 16-bit packed unit:
 * fadd2/fsub2/fmul2/ffma2/fmin2/fmax2/fcmp2, iadd2/isub2/imul2, swaph, and
 * the always-present packh/unpackh. Short pipeline (SHORT_LAT = 6 stages).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_pk #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
	parameter PACKED = 0,	/* Packed arithmetic present (0: only packh/unpackh/swaph) */
	parameter SHORT_LAT = 6,	/* Cycles from x_valid to the short result (one fixed pipeline for classes a and f, design §3.1.1) */
	parameter PK_SHARED = 0	/* With PACKED: the fp16 operations on atg_su_fpu (above) */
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
	/* Short result to atg_su_wb (exactly SHORT_LAT cycles after x_valid) */
	output wire s_valid,
	output wire [7:0] s_valid_rep,
	output wire [WARP_W-1:0] s_warp,
	output wire [GRP_W-1:0] s_grp,
	output wire [6:0] s_rd,
	output wire [NPHYS*32-1:0] s_data,
	output wire [NPHYS-1:0] s_lanes
);
`include "atg_su_uop.vh"

	localparam DW = NPHYS * 32;
	localparam CW = 1 + WARP_W + GRP_W + 7 + NPHYS;
	localparam SH = PK_SHARED != 0 && PACKED != 0;

	wire rst_p = !rst_n;

	wire [3:0] op = x_uop[ATG_UOP_OP +: 4];
	/* PK_SHARED: an fp16 operation goes to atg_su_fpu; busy is the cycle
	 * after it is taken (as atg_su_fpu's). */
	wire pk_fp = op <= ATG_PK_FMAX2[3:0] || (op >= ATG_PK_FCMPLT2[3:0] && op <= ATG_PK_FCMPNE2[3:0]);
	reg busy;
	wire grp = x_valid && x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK && x_uop[ATG_UOP_WRD] && !busy;
	wire mine = grp && !(SH && pk_fp);
`ifdef SYNTH_KINTEX7
	always @(posedge clk or posedge rst_p)
		if (rst_p)
			busy <= 1'b0;
		else
			busy <= SH && grp && pk_fp;
`elsif SYNTH_KINTEX_ULTRASCALE
	always @(posedge clk or posedge rst_p)
		if (rst_p)
			busy <= 1'b0;
		else
			busy <= SH && grp && pk_fp;
`else
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_pk0, en_post_pk1, en_post_pk2, en_post_pk3, en_post_pk4, en_post_pk5, en_post_pk6, en_post_pk7, en_post_pk8, en_post_pk9, en_post_pk10, en_post_pk11, en_post_pk12;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			busy <= 1'b0;
			en_post_pk0 <= 16'd0;
			en_post_pk1 <= 16'd0;
			en_post_pk2 <= 16'd0;
			en_post_pk3 <= 16'd0;
			en_post_pk4 <= 16'd0;
			en_post_pk5 <= 16'd0;
			en_post_pk6 <= 16'd0;
			en_post_pk7 <= 16'd0;
			en_post_pk8 <= 16'd0;
			en_post_pk9 <= 16'd0;
			en_post_pk10 <= 16'd0;
			en_post_pk11 <= 16'd0;
			en_post_pk12 <= 16'd0;
		end else begin
			busy <= SH && grp && pk_fp;
			en_post_pk0 <= 16'hFFFF;
			en_post_pk1 <= 16'hFFFF;
			en_post_pk2 <= 16'hFFFF;
			en_post_pk3 <= 16'hFFFF;
			en_post_pk4 <= 16'hFFFF;
			en_post_pk5 <= 16'hFFFF;
			en_post_pk6 <= 16'hFFFF;
			en_post_pk7 <= 16'hFFFF;
			en_post_pk8 <= 16'hFFFF;
			en_post_pk9 <= 16'hFFFF;
			en_post_pk10 <= 16'hFFFF;
			en_post_pk11 <= 16'hFFFF;
			en_post_pk12 <= 16'hFFFF;
		end
	end
`endif
	wire [2:0] rm = x_uop[ATG_UOP_RM +: 3];
	wire [1:0] hsel = x_uop[ATG_UOP_HSEL +: 2];
	wire sub = x_uop[ATG_UOP_SUB];
	wire sat = x_uop[ATG_UOP_MOD + 6];

	wire is_unpack = (op == ATG_PK_UNPACKH[3:0]);
	wire is_swaph  = (op == ATG_PK_SWAPH[3:0]);
	wire is_packh  = (op == ATG_PK_PACKH[3:0]);
	wire ovr_lo = is_unpack || is_swaph || (!is_packh && (PACKED == 0 || hsel == 2'd2));
	wire ovr_hi = is_unpack || is_swaph || (!is_packh && (PACKED == 0 || hsel == 2'd1));
	wire hsel_swap = (hsel == 2'd3);

	wire [3:0] op_q0, op_q1;
	wire [2:0] rm_q0, rm_q1;
	wire sat_q0, sat_q1, mine_q0, mine_q1;
	wire ovr_lo_q0, ovr_lo_q1, ovr_hi_q0, ovr_hi_q1;
	wire hsel_sw_q0, hsel_sw_q1;
`ifdef SYNTH_KINTEX7
	genvar gqb;
	generate
		for (gqb = 0; gqb < 4; gqb = gqb + 1) begin : g_q_op
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bq_op0 (.I0(op[gqb]), .O(op_q0[gqb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bq_op1 (.I0(op[gqb]), .O(op_q1[gqb]));
		end
		for (gqb = 0; gqb < 3; gqb = gqb + 1) begin : g_q_rm
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bq_rm0 (.I0(rm[gqb]), .O(rm_q0[gqb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bq_rm1 (.I0(rm[gqb]), .O(rm_q1[gqb]));
		end
	endgenerate
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bq_sat0 (.I0(sat), .O(sat_q0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bq_sat1 (.I0(sat), .O(sat_q1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bq_min0 (.I0(mine), .O(mine_q0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bq_min1 (.I0(mine), .O(mine_q1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bq_ovl0 (.I0(ovr_lo), .O(ovr_lo_q0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bq_ovl1 (.I0(ovr_lo), .O(ovr_lo_q1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bq_ovh0 (.I0(ovr_hi), .O(ovr_hi_q0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bq_ovh1 (.I0(ovr_hi), .O(ovr_hi_q1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bq_hsw0 (.I0(hsel_swap), .O(hsel_sw_q0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bq_hsw1 (.I0(hsel_swap), .O(hsel_sw_q1));
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar gqb;
	generate
		for (gqb = 0; gqb < 4; gqb = gqb + 1) begin : g_q_op
			assign op_q0[gqb] = op[gqb];
			assign op_q1[gqb] = op[gqb];
		end
		for (gqb = 0; gqb < 3; gqb = gqb + 1) begin : g_q_rm
			assign rm_q0[gqb] = rm[gqb];
			assign rm_q1[gqb] = rm[gqb];
		end
	endgenerate
	assign sat_q0 = sat;
	assign sat_q1 = sat;
	assign mine_q0 = mine;
	assign mine_q1 = mine;
	assign ovr_lo_q0 = ovr_lo;
	assign ovr_lo_q1 = ovr_lo;
	assign ovr_hi_q0 = ovr_hi;
	assign ovr_hi_q1 = ovr_hi;
	assign hsel_sw_q0 = hsel_swap;
	assign hsel_sw_q1 = hsel_swap;
`else
	assign op_q0 = op & {4{en_post_pk0[0]}};
	assign op_q1 = op & {4{en_post_pk0[1]}};
	assign rm_q0 = rm & {3{en_post_pk0[2]}};
	assign rm_q1 = rm & {3{en_post_pk0[3]}};
	assign sat_q0 = sat && en_post_pk0[4];
	assign sat_q1 = sat && en_post_pk0[5];
	assign mine_q0 = mine && en_post_pk0[6];
	assign mine_q1 = mine && en_post_pk0[7];
	assign ovr_lo_q0 = ovr_lo && en_post_pk0[8];
	assign ovr_lo_q1 = ovr_lo && en_post_pk0[9];
	assign ovr_hi_q0 = ovr_hi && en_post_pk0[10];
	assign ovr_hi_q1 = ovr_hi && en_post_pk0[11];
	assign hsel_sw_q0 = hsel_swap && en_post_pk0[12];
	assign hsel_sw_q1 = hsel_swap && en_post_pk0[13];
`endif

	genvar l;
	generate
	for (l = 0; l < NPHYS; l = l + 1) begin : g_lane
		wire [3:0] op_lane = (l < 4) ? op_q0 : op_q1;
		wire [2:0] rm_lane = (l < 4) ? rm_q0 : rm_q1;
		wire sat_lane      = (l < 4) ? sat_q0 : sat_q1;
		wire mine_lane     = (l < 4) ? mine_q0 : mine_q1;
		wire ovr_lo_lane   = (l < 4) ? ovr_lo_q0 : ovr_lo_q1;
		wire ovr_hi_lane   = (l < 4) ? ovr_hi_q0 : ovr_hi_q1;
		wire hsel_sw_lane  = (l < 4) ? hsel_sw_q0 : hsel_sw_q1;

`ifdef __ICARUS__
		wire [31:0] la  = mine ? x_a[l*32 +: 32] : 32'd0;
		wire [31:0] lb0 = mine ? x_b[l*32 +: 32] : 32'd0;
		wire [31:0] lc  = mine ? x_c[l*32 +: 32] : 32'd0;
`else
		wire [31:0] la = x_a[l*32 +: 32];
		wire [31:0] lb0 = x_b[l*32 +: 32];
		wire [31:0] lc = x_c[l*32 +: 32];
`endif
`ifdef SYNTH_KINTEX7
		wire hsel_sw_lo_l, hsel_sw_hi_l;
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_hsw0 (.I0(hsel_sw_lane), .O(hsel_sw_lo_l));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_hsw1 (.I0(hsel_sw_lane), .O(hsel_sw_hi_l));
		wire [15:0] lb_lo = hsel_sw_lo_l ? lb0[31:16] : lb0[15:0];
		wire [15:0] lb_hi = hsel_sw_hi_l ? lb0[15:0]  : lb0[31:16];
`elsif SYNTH_KINTEX_ULTRASCALE
		wire hsel_sw_lo_l = hsel_sw_lane;
		wire hsel_sw_hi_l = hsel_sw_lane;
		wire [15:0] lb_lo = hsel_sw_lo_l ? lb0[31:16] : lb0[15:0];
		wire [15:0] lb_hi = hsel_sw_hi_l ? lb0[15:0]  : lb0[31:16];
`else
		wire hsel_sw_lo_b = hsel_swap && en_post_pk3[(l % 8) * 2 + 0];
		wire hsel_sw_hi_b = hsel_swap && en_post_pk3[(l % 8) * 2 + 1];
		wire [15:0] lb_lo, lb_hi;
		genvar ghs;
		for (ghs = 0; ghs < 8; ghs = ghs + 1) begin : g_hsw_2b
			wire en_lo = (l < 2) ? en_post_pk5[l*8 + ghs] : (l < 4) ? en_post_pk6[(l-2)*8 + ghs] : (l < 6) ? en_post_pk7[(l-4)*8 + ghs] : en_post_pk8[((l-6)*8 + ghs) & 15];
			wire en_hi = (l < 2) ? en_post_pk9[l*8 + ghs] : (l < 4) ? en_post_pk10[(l-2)*8 + ghs] : (l < 6) ? en_post_pk11[(l-4)*8 + ghs] : en_post_pk12[((l-6)*8 + ghs) & 15];
			wire sel_2b_lo = hsel_sw_lo_b && en_lo;
			wire sel_2b_hi = hsel_sw_hi_b && en_hi;
			assign lb_lo[ghs*2 +: 2] = sel_2b_lo ? lb0[16 + ghs*2 +: 2] : lb0[ghs*2 +: 2];
			assign lb_hi[ghs*2 +: 2] = sel_2b_hi ? lb0[ghs*2 +: 2]      : lb0[16 + ghs*2 +: 2];
		end
`endif
		wire [31:0] lb = {lb_hi, lb_lo};
		wire sub_l, sub_l_hi;
		wire [3:0] op_lo_l, op_hi_l;
		wire [2:0] rm_lo_l, rm_hi_l;
		wire sat_lo_l, sat_hi_l;
		wire mine_lo_l, mine_hi_l;
		wire ovr_lo_l, ovr_hi_l;
`ifdef SYNTH_KINTEX7
		genvar gob;
		for (gob = 0; gob < 4; gob = gob + 1) begin : g_op_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bop_lo (.I0(op_lane[gob]), .O(op_lo_l[gob]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bop_hi (.I0(op_lane[gob]), .O(op_hi_l[gob]));
		end
		for (gob = 0; gob < 3; gob = gob + 1) begin : g_rm_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_brm_lo (.I0(rm_lane[gob]), .O(rm_lo_l[gob]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_brm_hi (.I0(rm_lane[gob]), .O(rm_hi_l[gob]));
		end
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bsat_lo (.I0(sat_lane), .O(sat_lo_l));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bsat_hi (.I0(sat_lane), .O(sat_hi_l));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bmine_lo (.I0(mine_lane), .O(mine_lo_l));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bmine_hi (.I0(mine_lane), .O(mine_hi_l));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bovr_lo (.I0(ovr_lo_lane), .O(ovr_lo_l));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bovr_hi (.I0(ovr_hi_lane), .O(ovr_hi_l));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bsub    (.I0(sub),          .O(sub_l));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bsub_hi (.I0(sub),          .O(sub_l_hi));
		wire [15:0] un_h = {
			(sub_l_hi ? la[31:24] : la[15:8]),
			(sub_l    ? la[23:16] : la[7:0])
		};
`elsif SYNTH_KINTEX_ULTRASCALE
		genvar gob;
		for (gob = 0; gob < 4; gob = gob + 1) begin : g_op_buf
			assign op_lo_l[gob] = op_lane[gob];
			assign op_hi_l[gob] = op_lane[gob];
		end
		for (gob = 0; gob < 3; gob = gob + 1) begin : g_rm_buf
			assign rm_lo_l[gob] = rm_lane[gob];
			assign rm_hi_l[gob] = rm_lane[gob];
		end
		assign sat_lo_l = sat_lane;
		assign sat_hi_l = sat_lane;
		assign mine_lo_l = mine_lane;
		assign mine_hi_l = mine_lane;
		assign ovr_lo_l = ovr_lo_lane;
		assign ovr_hi_l = ovr_hi_lane;
		assign sub_l = sub;
		wire [15:0] un_h = sub_l ? la[31:16] : la[15:0];
`else
		assign op_lo_l = op_lane & {4{en_post_pk2[(l % 8) * 2 + 0]}};
		assign op_hi_l = op_lane & {4{en_post_pk2[(l % 8) * 2 + 1]}};
		assign rm_lo_l = rm_lane & {3{en_post_pk2[(l % 8) * 2 + 0]}};
		assign rm_hi_l = rm_lane & {3{en_post_pk2[(l % 8) * 2 + 1]}};
		assign sat_lo_l = sat_lane && en_post_pk2[(l % 8) * 2 + 0];
		assign sat_hi_l = sat_lane && en_post_pk2[(l % 8) * 2 + 1];
		assign mine_lo_l = mine_lane && en_post_pk2[(l % 8) * 2 + 0];
		assign mine_hi_l = mine_lane && en_post_pk2[(l % 8) * 2 + 1];
		assign ovr_lo_l = ovr_lo_lane && en_post_pk2[(l % 8) * 2 + 0];
		assign ovr_hi_l = ovr_hi_lane && en_post_pk2[(l % 8) * 2 + 1];
		wire sub_l_b0 = sub && en_post_pk3[(l % 8) * 2 + 0];
		wire sub_l_b1 = sub && en_post_pk3[(l % 8) * 2 + 1];
		assign sub_l = sub_l_b0;
		wire [15:0] un_h = {sub_l_b1 ? la[31:24] : la[15:8], sub_l_b0 ? la[23:16] : la[7:0]};
`endif
		wire        un_e1f = (un_h[14:10] == 5'h1F);
		wire        un_ez  = (un_h[14:10] == 5'd0);
		wire        un_mnz = (un_h[9:0]   != 10'd0);
		wire [7:0]  un_en  = {un_h[14], {3{~un_h[14]}}, un_h[13:10]};
		wire [31:0] un = un_e1f ? (un_mnz ? 32'h7FC00000 : {un_h[15], 8'hFF, 23'd0}) :
		                 un_ez  ? {un_h[15], 31'd0} :
		                          {un_h[15], un_en, un_h[9:0], 13'd0};

`ifdef SYNTH_KINTEX7
		wire is_unpack_lo = (op_lo_l == ATG_PK_UNPACKH[3:0]);
		wire is_swaph_lo  = (op_lo_l == ATG_PK_SWAPH[3:0]);
		wire [15:0] ovr_val_lo = is_unpack_lo ? un[15:0]  : is_swaph_lo ? la[31:16] : (PACKED != 0 ? la[15:0]  : 16'd0);

		wire is_unpack_hi = (op_hi_l == ATG_PK_UNPACKH[3:0]);
		wire is_swaph_hi  = (op_hi_l == ATG_PK_SWAPH[3:0]);
		wire [15:0] ovr_val_hi = is_unpack_hi ? un[31:16] : is_swaph_hi ? la[15:0]  : (PACKED != 0 ? la[31:16] : 16'd0);
`elsif SYNTH_KINTEX_ULTRASCALE
		wire is_unpack_lo = (op_lo_l == ATG_PK_UNPACKH[3:0]);
		wire is_swaph_lo  = (op_lo_l == ATG_PK_SWAPH[3:0]);
		wire [15:0] ovr_val_lo = is_unpack_lo ? un[15:0]  : is_swaph_lo ? la[31:16] : (PACKED != 0 ? la[15:0]  : 16'd0);

		wire is_unpack_hi = (op_hi_l == ATG_PK_UNPACKH[3:0]);
		wire is_swaph_hi  = (op_hi_l == ATG_PK_SWAPH[3:0]);
		wire [15:0] ovr_val_hi = is_unpack_hi ? un[31:16] : is_swaph_hi ? la[15:0]  : (PACKED != 0 ? la[31:16] : 16'd0);
`else
		wire is_unpack_lo_b0 = (op_lo_l == ATG_PK_UNPACKH[3:0]) && en_post_pk4[0];
		wire is_unpack_lo_b1 = (op_lo_l == ATG_PK_UNPACKH[3:0]) && en_post_pk4[1];
		wire is_swaph_lo_b0  = (op_lo_l == ATG_PK_SWAPH[3:0])   && en_post_pk4[2];
		wire is_swaph_lo_b1  = (op_lo_l == ATG_PK_SWAPH[3:0])   && en_post_pk4[3];
		wire [15:0] ovr_val_lo = {
			is_unpack_lo_b1 ? un[15:8] : is_swaph_lo_b1 ? la[31:24] : (PACKED != 0 ? la[15:8] : 8'd0),
			is_unpack_lo_b0 ? un[7:0]  : is_swaph_lo_b0 ? la[23:16] : (PACKED != 0 ? la[7:0]  : 8'd0)
		};

		wire is_unpack_hi_b0 = (op_hi_l == ATG_PK_UNPACKH[3:0]) && en_post_pk4[4];
		wire is_unpack_hi_b1 = (op_hi_l == ATG_PK_UNPACKH[3:0]) && en_post_pk4[5];
		wire is_swaph_hi_b0  = (op_hi_l == ATG_PK_SWAPH[3:0])   && en_post_pk4[6];
		wire is_swaph_hi_b1  = (op_hi_l == ATG_PK_SWAPH[3:0])   && en_post_pk4[7];
		wire [15:0] ovr_val_hi = {
			is_unpack_hi_b1 ? un[31:24] : is_swaph_hi_b1 ? la[15:8] : (PACKED != 0 ? la[31:24] : 8'd0),
			is_unpack_hi_b0 ? un[23:16] : is_swaph_hi_b0 ? la[7:0]  : (PACKED != 0 ? la[23:16] : 8'd0)
		};
`endif

		wire [15:0] lo, hi;
		atg_su_pk_half #(.ARITH(PACKED), .FP(!SH), .LAT(SHORT_LAT)) u_lo (
			.clk(clk), .rst_n(rst_n),
			.valid_in(mine_lo_l), .ovr_en(ovr_lo_l), .ovr_val(ovr_val_lo),
			.o(op_lo_l), .ha(la[15:0]), .hb(lb[15:0]), .hc(lc[15:0]), .r(rm_lo_l), .sat(sat_lo_l), .xw(la),
			.y(lo)
		);
		atg_su_pk_half #(.ARITH(PACKED), .FP(!SH), .LAT(SHORT_LAT)) u_hi (
			.clk(clk), .rst_n(rst_n),
			.valid_in(mine_hi_l), .ovr_en(ovr_hi_l), .ovr_val(ovr_val_hi),
			.o(op_hi_l), .ha(la[31:16]), .hb(lb[31:16]), .hc(lc[31:16]), .r(rm_hi_l), .sat(sat_hi_l), .xw(lb0),
			.y(hi)
		);
		assign s_data[l*32 +: 32] = {hi, lo};
	end
	endgenerate

	/* SHORT_LAT stages of control pipeline matching u_lo / u_hi */
	(* shreg_extract = "no" *) reg [CW-1:0] pipe [0:SHORT_LAT-1];
	(* shreg_extract = "no", keep = "true" *) reg [7:0] pipe_v_rep;
	integer k;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			for (k = 0; k < SHORT_LAT; k = k + 1)
				pipe[k] <= {CW{1'b0}};
			pipe_v_rep <= 8'd0;
		end else begin
			pipe[0][CW-1] <= mine;
			for (k = 1; k < SHORT_LAT; k = k + 1)
				pipe[k][CW-1] <= pipe[k-1][CW-1];
			pipe_v_rep <= (SHORT_LAT > 1) ? {8{pipe[SHORT_LAT-2][CW-1]}} : {8{mine}};
			pipe[0][CW-2:0] <= {x_warp, x_grp, x_uop[ATG_UOP_RD +: 7], x_mask[NPHYS-1:0]};
			for (k = 1; k < SHORT_LAT; k = k + 1)
				pipe[k][CW-2:0] <= pipe[k-1][CW-2:0];
		end
	end

	wire [CW-1:0] o_ctrl = pipe[SHORT_LAT-1];
	assign s_valid = o_ctrl[CW-1];
	assign s_valid_rep = pipe_v_rep;
	assign s_warp  = o_ctrl[CW-2 -: WARP_W];
	assign s_grp   = o_ctrl[CW-2-WARP_W -: GRP_W];
	assign s_rd    = o_ctrl[CW-2-WARP_W-GRP_W -: 7];
	assign s_lanes = o_ctrl[NPHYS-1:0];
	assign x_ready = !busy;

	wire unused_ok = &{1'b0, x_last, x_sbe, x_pc, x_mask[2*NPHYS-1:NPHYS], x_info, x_uop,
		(NWARPS != 0)};
endmodule

`default_nettype wire
