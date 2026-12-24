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
	parameter PK_SHARED = 0,	/* With PACKED: the fp16 operations on atg_su_fpu (above) */
	parameter ENABLE_SHADER_INT8 = 0,	/* 4x8-bit integer ops (custom-2 f3=5..7) */
	parameter ENABLE_INT_DOT_PRODUCT = 0	/* 4x8/2x16 integer dot product (custom-2 f3=3 fmt=01) */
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
	localparam HAS_EXT = (ENABLE_SHADER_INT8 != 0) || (ENABLE_INT_DOT_PRODUCT != 0);

	localparam [7:0]
		ATG_PK_IADD4    = 8'd16,
		ATG_PK_ISUB4    = 8'd17,
		ATG_PK_IMUL4    = 8'd18,
		ATG_PK_IMIN4    = 8'd19,
		ATG_PK_IMAX4    = 8'd20,
		ATG_PK_UMIN4    = 8'd21,
		ATG_PK_UMAX4    = 8'd22,
		ATG_PK_ICMPLT4  = 8'd23,
		ATG_PK_ICMPGE4  = 8'd24,
		ATG_PK_ICMPEQ4  = 8'd25,
		ATG_PK_ICMPNE4  = 8'd26,
		ATG_PK_ICMPULT4 = 8'd27,
		ATG_PK_ICMPUGE4 = 8'd28,
		ATG_PK_SEXTB    = 8'd29,
		ATG_PK_ZEXTB    = 8'd30,
		ATG_PK_PACKB4   = 8'd31,
		ATG_PK_DOT      = 8'd32;

	wire rst_p = !rst_n;

	wire [7:0] op8 = x_uop[ATG_UOP_OP +: 8];
	wire [3:0] op = op8[3:0];
	wire is_ext_op = (op8[7:4] != 4'd0);
	/* PK_SHARED: an fp16 operation goes to atg_su_fpu; busy is the cycle
	 * after it is taken (as atg_su_fpu's). */
	wire pk_fp = !is_ext_op && (op <= ATG_PK_FMAX2[3:0] || (op >= ATG_PK_FCMPLT2[3:0] && op <= ATG_PK_FCMPNE2[3:0]));
	reg busy;
	wire grp = x_valid && x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK && x_uop[ATG_UOP_WRD] && !busy;
	wire mine = grp && !(SH && pk_fp);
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
	wire [2:0] rm = x_uop[ATG_UOP_RM +: 3];
	wire [1:0] hsel = x_uop[ATG_UOP_HSEL +: 2];
	wire [2:0] sub3 = x_uop[ATG_UOP_SUB +: 3];
	wire sub = sub3[0];
	wire sat = x_uop[ATG_UOP_MOD + 6];
	wire [DW-1:0] pk16_data;
	wire [DW-1:0] ext_data;
	wire is_dot_in  = (ENABLE_INT_DOT_PRODUCT != 0) && (op8 == ATG_PK_DOT);
	wire dot_is2_in = (sub3 >= 3'd3);
	wire dot_asg_in = (sub3 != 3'd1) && (sub3 != 3'd4);
	wire dot_bsg_in = (sub3 == 3'd0) || (sub3 == 3'd3);
	wire dot_uns_in = (sub3 == 3'd1) || (sub3 == 3'd4);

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
		wire hsel_sw_lo_b = hsel_swap && en_post_pk3[(l % 8) * 2 + 0];
		wire hsel_sw_hi_b = hsel_swap && en_post_pk3[(l % 8) * 2 + 1];
		wire [15:0] lb_lo, lb_hi;
		genvar ghs;
		for (ghs = 0; ghs < 8; ghs = ghs + 1) begin : g_hsw_2b
			wire en_lo = (l < 2) ? en_post_pk5[(l*8 + ghs) & 15] : (l < 4) ? en_post_pk6[((l-2)*8 + ghs) & 15] : (l < 6) ? en_post_pk7[((l-4)*8 + ghs) & 15] : en_post_pk8[((l-6)*8 + ghs) & 15];
			wire en_hi = (l < 2) ? en_post_pk9[(l*8 + ghs) & 15] : (l < 4) ? en_post_pk10[((l-2)*8 + ghs) & 15] : (l < 6) ? en_post_pk11[((l-4)*8 + ghs) & 15] : en_post_pk12[((l-6)*8 + ghs) & 15];
			wire sel_2b_lo = hsel_sw_lo_b && en_lo;
			wire sel_2b_hi = hsel_sw_hi_b && en_hi;
			assign lb_lo[ghs*2 +: 2] = sel_2b_lo ? lb0[16 + ghs*2 +: 2] : lb0[ghs*2 +: 2];
			assign lb_hi[ghs*2 +: 2] = sel_2b_hi ? lb0[ghs*2 +: 2]      : lb0[16 + ghs*2 +: 2];
		end
		wire [31:0] lb = {lb_hi, lb_lo};
		wire sub_l;
		wire [3:0] op_lo_l, op_hi_l;
		wire [2:0] rm_lo_l, rm_hi_l;
		wire sat_lo_l, sat_hi_l;
		wire mine_lo_l, mine_hi_l;
		wire ovr_lo_l, ovr_hi_l;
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
		wire        un_e1f = (un_h[14:10] == 5'h1F);
		wire        un_ez  = (un_h[14:10] == 5'd0);
		wire        un_mnz = (un_h[9:0]   != 10'd0);
		wire [7:0]  un_en  = {un_h[14], {3{~un_h[14]}}, un_h[13:10]};
		wire [31:0] un = un_e1f ? (un_mnz ? 32'h7FC00000 : {un_h[15], 8'hFF, 23'd0}) :
		                 un_ez  ? {un_h[15], 31'd0} :
		                          {un_h[15], un_en, un_h[9:0], 13'd0};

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
		assign pk16_data[l*32 +: 32] = {hi, lo};

		if (HAS_EXT) begin : g_ext_lane
			/* 6-stage pipelined ASIC Int8 + Int-Dot-Product datapath (0 bare arithmetic, <= 12 cmos3).
			 * Shares 4x 17x9 signed am_mul (LAT=2) across IMUL4, dot4 (4x 9x9), and dot2 (2x 17x17 via 17x9hi<<8 + 17x9lo). */
			wire en_ext = en_post_pk1[l % 16];
			wire [7:0] op8_l   = op8 & {8{en_ext}};
			wire [1:0] sub2_l  = sub3[1:0] & {2{en_ext}};
			wire is_dot_l      = is_dot_in && en_ext;
			wire dot_is2_l     = is_dot_l && dot_is2_in;
			wire dot_asg_l     = is_dot_l && dot_asg_in;
			wire dot_bsg_l     = is_dot_l && dot_bsg_in;
			wire dot_uns_l     = dot_uns_in && en_ext;
			wire dot_sat_l     = sat && en_ext;

			wire [8:0] da9_0 = {dot_asg_l ? la[7]  : 1'b0, la[7:0]};
			wire [8:0] da9_1 = {dot_asg_l ? la[15] : 1'b0, la[15:8]};
			wire [8:0] da9_2 = {dot_asg_l ? la[23] : 1'b0, la[23:16]};
			wire [8:0] da9_3 = {dot_asg_l ? la[31] : 1'b0, la[31:24]};
			wire [8:0] db9_0 = {dot_bsg_l ? lb0[7]  : 1'b0, lb0[7:0]};
			wire [8:0] db9_1 = {dot_bsg_l ? lb0[15] : 1'b0, lb0[15:8]};
			wire [8:0] db9_2 = {dot_bsg_l ? lb0[23] : 1'b0, lb0[23:16]};
			wire [8:0] db9_3 = {dot_bsg_l ? lb0[31] : 1'b0, lb0[31:24]};

			wire [16:0] da17_0 = {dot_asg_l ? la[15] : 1'b0, la[15:0]};
			wire [16:0] da17_1 = {dot_asg_l ? la[31] : 1'b0, la[31:16]};
			wire [8:0]  db17_0_lo = {1'b0, lb0[7:0]};
			wire [8:0]  db17_0_hi = {dot_bsg_l ? lb0[15] : 1'b0, lb0[15:8]};
			wire [8:0]  db17_1_lo = {1'b0, lb0[23:16]};
			wire [8:0]  db17_1_hi = {dot_bsg_l ? lb0[31] : 1'b0, lb0[31:24]};

			/* Stage 1: input register per lane (decouples PIs and fanout) */
			reg [31:0] s1_a, s1_b;
			reg [35:0] s1_c_ext;
			reg [7:0]  s1_op;
			reg [1:0]  s1_sub2;
			reg        s1_is_dot, s1_dot_is2, s1_dot_uns, s1_sat;
			reg [16:0] s1_ma0, s1_ma1, s1_ma2, s1_ma3;
			reg [8:0]  s1_mb0, s1_mb1, s1_mb2, s1_mb3;
			wire d2_s0 = dot_is2_l && en_post_pk4[8];
			wire d2_s1 = dot_is2_l && en_post_pk4[9];
			wire d2_s2 = dot_is2_l && en_post_pk4[10];
			wire d2_s3 = dot_is2_l && en_post_pk4[11];
			always @(posedge clk) begin
				s1_a       <= la;
				s1_b       <= lb0;
				s1_c_ext   <= dot_uns_l ? {4'd0, lc} : {{4{lc[31]}}, lc};
				s1_op      <= op8_l;
				s1_sub2    <= sub2_l;
				s1_is_dot  <= is_dot_l;
				s1_dot_is2 <= dot_is2_l;
				s1_dot_uns <= dot_uns_l;
				s1_sat     <= dot_sat_l;
				s1_ma0     <= d2_s0 ? da17_0    : {{8{da9_0[8]}}, da9_0};
				s1_mb0     <= d2_s0 ? db17_0_lo : db9_0;
				s1_ma1     <= d2_s1 ? da17_0    : {{8{da9_1[8]}}, da9_1};
				s1_mb1     <= d2_s1 ? db17_0_hi : db9_1;
				s1_ma2     <= d2_s2 ? da17_1    : {{8{da9_2[8]}}, da9_2};
				s1_mb2     <= d2_s2 ? db17_1_lo : db9_2;
				s1_ma3     <= d2_s3 ? da17_1    : {{8{da9_3[8]}}, da9_3};
				s1_mb3     <= d2_s3 ? db17_1_hi : db9_3;
			end

			/* Shared 4x 17x9 signed multipliers (LAT=2: Stage 1 -> Stage 3) */
			wire [25:0] s3_p0, s3_p1, s3_p2, s3_p3;
			am_mul #(.AW(17), .BW(9), .SIGNED(1), .LAT(2)) u_pm0 (
				.clk(clk), .en(1'b1), .a(s1_ma0), .b(s1_mb0), .p(s3_p0)
			);
			am_mul #(.AW(17), .BW(9), .SIGNED(1), .LAT(2)) u_pm1 (
				.clk(clk), .en(1'b1), .a(s1_ma1), .b(s1_mb1), .p(s3_p1)
			);
			am_mul #(.AW(17), .BW(9), .SIGNED(1), .LAT(2)) u_pm2 (
				.clk(clk), .en(1'b1), .a(s1_ma2), .b(s1_mb2), .p(s3_p2)
			);
			am_mul #(.AW(17), .BW(9), .SIGNED(1), .LAT(2)) u_pm3 (
				.clk(clk), .en(1'b1), .a(s1_ma3), .b(s1_mb3), .p(s3_p3)
			);

			/* Stage 2: 4x 8-bit add/sub/compare using am_add & am_sub */
			wire [31:0] add4_w, sub4_w;
			wire [3:0]  lt_u_w, lt_s_w, eq_w;
			wire [3:0]  add4_co_u;
			genvar gbi;
			for (gbi = 0; gbi < 4; gbi = gbi + 1) begin : g_i8_b
				wire [7:0] a8 = s1_a[gbi*8 +: 8];
				wire [7:0] b8 = s1_b[gbi*8 +: 8];
				wire       bo_u;
				am_add #(.W(8)) u_a8 (.a(a8), .b(b8), .ci(1'b0), .s(add4_w[gbi*8 +: 8]), .co(add4_co_u[gbi]));
				am_sub #(.W(8)) u_s8 (.a(a8), .b(b8), .bi(1'b0), .d(sub4_w[gbi*8 +: 8]), .bo(bo_u));
				assign lt_u_w[gbi] = bo_u;
				assign lt_s_w[gbi] = (a8[7] ^ b8[7]) ? a8[7] : bo_u;
				assign eq_w[gbi]   = (a8 == b8);
			end

			reg [31:0] s2_a, s2_b, s2_add, s2_sub;
			reg [3:0]  s2_lt_u, s2_lt_s, s2_eq;
			reg [7:0]  s2_op_b0, s2_op_b1, s2_op_b2, s2_op_b3, s2_op_ctl;
			reg [1:0]  s2_sub2;
			reg [35:0] s2_c_ext;
			reg        s2_is_dot, s2_dot_is2, s2_dot_uns, s2_sat;
			always @(posedge clk) begin
				s2_a       <= s1_a;
				s2_b       <= s1_b;
				s2_add     <= add4_w;
				s2_sub     <= sub4_w;
				s2_lt_u    <= lt_u_w;
				s2_lt_s    <= lt_s_w;
				s2_eq      <= eq_w;
				s2_op_b0   <= s1_op;
				s2_op_b1   <= s1_op;
				s2_op_b2   <= s1_op;
				s2_op_b3   <= s1_op;
				s2_op_ctl  <= s1_op;
				s2_sub2    <= s1_sub2;
				s2_c_ext   <= s1_c_ext;
				s2_is_dot  <= s1_is_dot;
				s2_dot_is2 <= s1_dot_is2;
				s2_dot_uns <= s1_dot_uns;
				s2_sat     <= s1_sat;
			end

			/* Stage 3: select non-mul Int8 result per byte + delay dot controls */
			wire [7:0] sel_b_s2 =
				(s2_sub2 == 2'd0) ? s2_a[7:0]   :
				(s2_sub2 == 2'd1) ? s2_a[15:8]  :
				(s2_sub2 == 2'd2) ? s2_a[23:16] : s2_a[31:24];
			reg [31:0] int8_nomul_c;
			reg [31:0] s3_int8_nomul;
			(* keep = "true", equivalent_register_removal = "no" *) reg s3_is_imul4_lo, s3_is_imul4_hi;
			reg [35:0] s3_c_ext;
			reg        s3_is_dot, s3_dot_uns, s3_sat;
			(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] s3_dot_is2_r;
			always @(*) begin
				int8_nomul_c = 32'd0;
				if (ENABLE_SHADER_INT8 != 0) begin : g_i8_sel
					reg [7:0] r_b0, r_b1, r_b2, r_b3;
					case (s2_op_b0)
					ATG_PK_IADD4:    r_b0 = s2_add[7:0];
					ATG_PK_ISUB4:    r_b0 = s2_sub[7:0];
					ATG_PK_IMIN4:    r_b0 = s2_lt_s[0] ? s2_a[7:0] : s2_b[7:0];
					ATG_PK_IMAX4:    r_b0 = (!s2_lt_s[0] && !s2_eq[0]) ? s2_a[7:0] : s2_b[7:0];
					ATG_PK_UMIN4:    r_b0 = s2_lt_u[0] ? s2_a[7:0] : s2_b[7:0];
					ATG_PK_UMAX4:    r_b0 = (!s2_lt_u[0] && !s2_eq[0]) ? s2_a[7:0] : s2_b[7:0];
					ATG_PK_ICMPLT4:  r_b0 = {8{s2_lt_s[0]}};
					ATG_PK_ICMPGE4:  r_b0 = {8{!s2_lt_s[0]}};
					ATG_PK_ICMPEQ4:  r_b0 = {8{s2_eq[0]}};
					ATG_PK_ICMPNE4:  r_b0 = {8{!s2_eq[0]}};
					ATG_PK_ICMPULT4: r_b0 = {8{s2_lt_u[0]}};
					ATG_PK_ICMPUGE4: r_b0 = {8{!s2_lt_u[0]}};
					ATG_PK_SEXTB,
					ATG_PK_ZEXTB:    r_b0 = sel_b_s2;
					ATG_PK_PACKB4:   r_b0 = s2_a[7:0];
					default:         r_b0 = 8'd0;
					endcase
					case (s2_op_b1)
					ATG_PK_IADD4:    r_b1 = s2_add[15:8];
					ATG_PK_ISUB4:    r_b1 = s2_sub[15:8];
					ATG_PK_IMIN4:    r_b1 = s2_lt_s[1] ? s2_a[15:8] : s2_b[15:8];
					ATG_PK_IMAX4:    r_b1 = (!s2_lt_s[1] && !s2_eq[1]) ? s2_a[15:8] : s2_b[15:8];
					ATG_PK_UMIN4:    r_b1 = s2_lt_u[1] ? s2_a[15:8] : s2_b[15:8];
					ATG_PK_UMAX4:    r_b1 = (!s2_lt_u[1] && !s2_eq[1]) ? s2_a[15:8] : s2_b[15:8];
					ATG_PK_ICMPLT4:  r_b1 = {8{s2_lt_s[1]}};
					ATG_PK_ICMPGE4:  r_b1 = {8{!s2_lt_s[1]}};
					ATG_PK_ICMPEQ4:  r_b1 = {8{s2_eq[1]}};
					ATG_PK_ICMPNE4:  r_b1 = {8{!s2_eq[1]}};
					ATG_PK_ICMPULT4: r_b1 = {8{s2_lt_u[1]}};
					ATG_PK_ICMPUGE4: r_b1 = {8{!s2_lt_u[1]}};
					ATG_PK_SEXTB:    r_b1 = {8{sel_b_s2[7]}};
					ATG_PK_ZEXTB:    r_b1 = 8'd0;
					ATG_PK_PACKB4:   r_b1 = s2_a[15:8];
					default:         r_b1 = 8'd0;
					endcase
					case (s2_op_b2)
					ATG_PK_IADD4:    r_b2 = s2_add[23:16];
					ATG_PK_ISUB4:    r_b2 = s2_sub[23:16];
					ATG_PK_IMIN4:    r_b2 = s2_lt_s[2] ? s2_a[23:16] : s2_b[23:16];
					ATG_PK_IMAX4:    r_b2 = (!s2_lt_s[2] && !s2_eq[2]) ? s2_a[23:16] : s2_b[23:16];
					ATG_PK_UMIN4:    r_b2 = s2_lt_u[2] ? s2_a[23:16] : s2_b[23:16];
					ATG_PK_UMAX4:    r_b2 = (!s2_lt_u[2] && !s2_eq[2]) ? s2_a[23:16] : s2_b[23:16];
					ATG_PK_ICMPLT4:  r_b2 = {8{s2_lt_s[2]}};
					ATG_PK_ICMPGE4:  r_b2 = {8{!s2_lt_s[2]}};
					ATG_PK_ICMPEQ4:  r_b2 = {8{s2_eq[2]}};
					ATG_PK_ICMPNE4:  r_b2 = {8{!s2_eq[2]}};
					ATG_PK_ICMPULT4: r_b2 = {8{s2_lt_u[2]}};
					ATG_PK_ICMPUGE4: r_b2 = {8{!s2_lt_u[2]}};
					ATG_PK_SEXTB:    r_b2 = {8{sel_b_s2[7]}};
					ATG_PK_ZEXTB:    r_b2 = 8'd0;
					ATG_PK_PACKB4:   r_b2 = s2_b[7:0];
					default:         r_b2 = 8'd0;
					endcase
					case (s2_op_b3)
					ATG_PK_IADD4:    r_b3 = s2_add[31:24];
					ATG_PK_ISUB4:    r_b3 = s2_sub[31:24];
					ATG_PK_IMIN4:    r_b3 = s2_lt_s[3] ? s2_a[31:24] : s2_b[31:24];
					ATG_PK_IMAX4:    r_b3 = (!s2_lt_s[3] && !s2_eq[3]) ? s2_a[31:24] : s2_b[31:24];
					ATG_PK_UMIN4:    r_b3 = s2_lt_u[3] ? s2_a[31:24] : s2_b[31:24];
					ATG_PK_UMAX4:    r_b3 = (!s2_lt_u[3] && !s2_eq[3]) ? s2_a[31:24] : s2_b[31:24];
					ATG_PK_ICMPLT4:  r_b3 = {8{s2_lt_s[3]}};
					ATG_PK_ICMPGE4:  r_b3 = {8{!s2_lt_s[3]}};
					ATG_PK_ICMPEQ4:  r_b3 = {8{s2_eq[3]}};
					ATG_PK_ICMPNE4:  r_b3 = {8{!s2_eq[3]}};
					ATG_PK_ICMPULT4: r_b3 = {8{s2_lt_u[3]}};
					ATG_PK_ICMPUGE4: r_b3 = {8{!s2_lt_u[3]}};
					ATG_PK_SEXTB:    r_b3 = {8{sel_b_s2[7]}};
					ATG_PK_ZEXTB:    r_b3 = 8'd0;
					ATG_PK_PACKB4:   r_b3 = s2_b[15:8];
					default:         r_b3 = 8'd0;
					endcase
					int8_nomul_c = {r_b3, r_b2, r_b1, r_b0};
				end
			end
			always @(posedge clk) begin
				s3_int8_nomul  <= int8_nomul_c;
				s3_is_imul4_lo <= (ENABLE_SHADER_INT8 != 0) && (s2_op_ctl == ATG_PK_IMUL4);
				s3_is_imul4_hi <= (ENABLE_SHADER_INT8 != 0) && (s2_op_ctl == ATG_PK_IMUL4);
				s3_c_ext       <= s2_c_ext;
				s3_is_dot      <= s2_is_dot;
				s3_dot_is2_r   <= {6{s2_dot_is2}};
				s3_dot_uns     <= s2_dot_uns;
				s3_sat         <= s2_sat;
			end

			/* Stage 4: merge IMUL4 bytes + 5->2 CSA reduction for Dot Product */
			wire [35:0] dt0 = {{10{s3_p0[25]}}, s3_p0};
			wire [35:0] dt2 = {{10{s3_p2[25]}}, s3_p2};
			wire [35:0] dt1_sh = {{2{s3_p1[25]}}, s3_p1, 8'd0};
			wire [35:0] dt1_no = {{10{s3_p1[25]}}, s3_p1};
			wire [35:0] dt3_sh = {{2{s3_p3[25]}}, s3_p3, 8'd0};
			wire [35:0] dt3_no = {{10{s3_p3[25]}}, s3_p3};
			wire [35:0] dt1 = {
				s3_dot_is2_r[2] ? dt1_sh[35:24] : dt1_no[35:24],
				s3_dot_is2_r[1] ? dt1_sh[23:12] : dt1_no[23:12],
				s3_dot_is2_r[0] ? dt1_sh[11:0]  : dt1_no[11:0]
			};
			wire [35:0] dt3 = {
				s3_dot_is2_r[5] ? dt3_sh[35:24] : dt3_no[35:24],
				s3_dot_is2_r[4] ? dt3_sh[23:12] : dt3_no[23:12],
				s3_dot_is2_r[3] ? dt3_sh[11:0]  : dt3_no[11:0]
			};
			/* 3:2 CSA on (dt0, dt1, dt2) -> (r0, r1) */
			wire [35:0] r0_w = dt0 ^ dt1 ^ dt2;
			wire [35:0] r1_c = (dt0 & dt1) | (dt0 & dt2) | (dt1 & dt2);
			wire [35:0] r1_w = {r1_c[34:0], 1'b0};
			/* 4:2 compressor on (r0, r1, dt3, s3_c_ext) -> (csa_s, csa_c) */
			wire [35:0] c42_t  = r0_w ^ r1_w;
			wire [35:0] c42_u  = dt3 ^ s3_c_ext;
			wire [35:0] c42_co = (r0_w & r1_w) | (c42_t & dt3);
			wire [35:0] c42_ci = {c42_co[34:0], 1'b0};
			wire [35:0] c42_sp = c42_t ^ c42_u;
			wire [35:0] c42_cv = (c42_sp & c42_ci) | (~c42_sp & s3_c_ext);
			wire [35:0] csa_s_w = c42_sp ^ c42_ci;
			wire [35:0] csa_c_w = {c42_cv[34:0], 1'b0};

			reg [31:0] s4_int8;
			reg [35:0] s4_csa_s, s4_csa_c;
			reg        s4_is_dot, s4_dot_uns, s4_sat;
			always @(posedge clk) begin
				s4_int8[15:0]  <= s3_is_imul4_lo ? {s3_p1[7:0], s3_p0[7:0]} : s3_int8_nomul[15:0];
				s4_int8[31:16] <= s3_is_imul4_hi ? {s3_p3[7:0], s3_p2[7:0]} : s3_int8_nomul[31:16];
				s4_csa_s       <= (ENABLE_INT_DOT_PRODUCT != 0) ? csa_s_w : 36'd0;
				s4_csa_c       <= (ENABLE_INT_DOT_PRODUCT != 0) ? csa_c_w : 36'd0;
				s4_is_dot      <= s3_is_dot;
				s4_dot_uns     <= s3_dot_uns;
				s4_sat         <= s3_sat;
			end

			/* Stage 5: low 16-bit add (am_add W=16) + carry out */
			wire [15:0] dot_lo16_s;
			wire        dot_lo16_co;
			am_add #(.W(16)) u_dot_lo (.a(s4_csa_s[15:0]), .b(s4_csa_c[15:0]), .ci(1'b0), .s(dot_lo16_s), .co(dot_lo16_co));
			reg [31:0] s5_int8;
			reg [15:0] s5_lo_sum;
			reg        s5_lo_co;
			reg [19:0] s5_hi_s, s5_hi_c;
			(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] s5_is_dot_r, s5_dot_uns_r, s5_sat_r;
			always @(posedge clk) begin
				s5_int8      <= s4_int8;
				s5_lo_sum    <= dot_lo16_s;
				s5_lo_co     <= dot_lo16_co;
				s5_hi_s      <= s4_csa_s[35:16];
				s5_hi_c      <= s4_csa_c[35:16];
				s5_is_dot_r  <= {4{s4_is_dot}};
				s5_dot_uns_r <= {4{s4_dot_uns}};
				s5_sat_r     <= {4{s4_sat}};
			end

			/* Stage 6: mid 16-bit add + speculative top 4-bit add + saturation + final mux */
			wire [15:0] dot_mid16_s;
			wire        dot_mid16_co;
			wire [3:0]  dot_top4_0, dot_top4_1;
			wire        dot_t0_co_u, dot_t1_co_u;
			am_add #(.W(16)) u_dot_mid  (.a(s5_hi_s[15:0]),  .b(s5_hi_c[15:0]),  .ci(s5_lo_co), .s(dot_mid16_s), .co(dot_mid16_co));
			am_add #(.W(4))  u_dot_top0 (.a(s5_hi_s[19:16]), .b(s5_hi_c[19:16]), .ci(1'b0),     .s(dot_top4_0),  .co(dot_t0_co_u));
			am_add #(.W(4))  u_dot_top1 (.a(s5_hi_s[19:16]), .b(s5_hi_c[19:16]), .ci(1'b1),     .s(dot_top4_1),  .co(dot_t1_co_u));
			wire [3:0]  dot_top4_s = dot_mid16_co ? dot_top4_1 : dot_top4_0;
			wire [31:0] dot_sum32  = {dot_mid16_s, s5_lo_sum};
			wire        sat_u_ovf  = |dot_top4_s;
			wire        sat_n_ovf  = dot_top4_s[3] && ({dot_top4_s[2:0], dot_mid16_s[15]} != 4'b1111);
			wire        sat_p_ovf  = !dot_top4_s[3] && (|{dot_top4_s[2:0], dot_mid16_s[15]});

			reg [31:0] s6_res;
			genvar gds;
			for (gds = 0; gds < 4; gds = gds + 1) begin : g_dot_sat_b
				wire [7:0] raw_b  = dot_sum32[gds*8 +: 8];
				wire [7:0] maxu_b = 8'hFF;
				wire [7:0] mins_b = (gds == 3) ? 8'h80 : 8'h00;
				wire [7:0] maxs_b = (gds == 3) ? 8'h7F : 8'hFF;
				wire [7:0] dot_b  = !s5_sat_r[gds] ? raw_b :
					s5_dot_uns_r[gds] ? (sat_u_ovf ? maxu_b : raw_b) :
					sat_n_ovf ? mins_b : (sat_p_ovf ? maxs_b : raw_b);
				always @(posedge clk)
					s6_res[gds*8 +: 8] <= s5_is_dot_r[gds] ? dot_b : s5_int8[gds*8 +: 8];
			end

			if (SHORT_LAT > 6) begin : g_ext_delay
				(* shreg_extract = "no" *) reg [31:0] ext_d [0:SHORT_LAT-7];
				integer ed;
				always @(posedge clk) begin
					ext_d[0] <= s6_res;
					for (ed = 1; ed < SHORT_LAT - 6; ed = ed + 1)
						ext_d[ed] <= ext_d[ed-1];
				end
				assign ext_data[l*32 +: 32] = ext_d[SHORT_LAT-7];
			end else begin : g_ext_nodelay
				assign ext_data[l*32 +: 32] = s6_res;
			end
			wire unused_ext_lane = &{1'b0, add4_co_u, dot_t0_co_u, dot_t1_co_u, c42_co[35], c42_cv[35], r1_c[35]};
		end else begin : g_no_ext_lane
			assign ext_data[l*32 +: 32] = 32'd0;
		end
	end
	endgenerate

	generate
	if (HAS_EXT) begin : g_ext_sel_pipe
		(* shreg_extract = "no" *) reg [SHORT_LAT-1:0] ext_sel_r;
		(* keep = "true", equivalent_register_removal = "no" *) reg [NPHYS*2-1:0] ext_sel_out_r;
		integer ek;
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				ext_sel_r     <= {SHORT_LAT{1'b0}};
				ext_sel_out_r <= {(NPHYS*2){1'b0}};
			end else begin
				ext_sel_r[0] <= mine && is_ext_op;
				for (ek = 1; ek < SHORT_LAT; ek = ek + 1)
					ext_sel_r[ek] <= ext_sel_r[ek-1];
				ext_sel_out_r <= (SHORT_LAT > 1) ? {(NPHYS*2){ext_sel_r[SHORT_LAT-2]}} : {(NPHYS*2){mine && is_ext_op}};
			end
		end
		genvar gxs;
		for (gxs = 0; gxs < NPHYS; gxs = gxs + 1) begin : g_xsel
			assign s_data[gxs*32 + 0  +: 16] = ext_sel_out_r[gxs*2 + 0] ? ext_data[gxs*32 + 0  +: 16] : pk16_data[gxs*32 + 0  +: 16];
			assign s_data[gxs*32 + 16 +: 16] = ext_sel_out_r[gxs*2 + 1] ? ext_data[gxs*32 + 16 +: 16] : pk16_data[gxs*32 + 16 +: 16];
		end
		wire unused_ext_sel = &{1'b0, ext_sel_r[SHORT_LAT-1]};
	end else begin : g_no_ext_sel
		assign s_data = pk16_data;
		wire unused_no_ext = &{1'b0, ext_data, is_dot_in, dot_is2_in, dot_asg_in, dot_bsg_in, dot_uns_in};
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
