/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_alu: the integer ALU of the SU (spec/gpu/su/atg_su_alu.md), NPHYS
 * lanes: add/sub, shifts, bitwise logic, Boolean compares (all ones/0),
 * Zbb min/max/andn/orn/xnor, sel (bitwise multiplexer), and lui/movi.
 *
 * Real 6-stage physical pipeline (ws001-p010):
 *   Stage 1 (EX1): Operand latching, bitwise logic, operand prep for add/sub and shift
 *   Stage 2 (EX2): 33-bit addition and subtraction (am_addsub)
 *   Stage 3 (EX3): 33-bit barrel shifter (am_shift) and comparison logic
 *   Stage 4 (EX4): Operation result multiplexer
 *   Stage 5 (EX5): Writeback preparation and formatting
 *   Stage 6 (WB):  Output registers driving s_* exactly SHORT_LAT (6) cycles after x_valid
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_alu #(
	parameter NPHYS = 8,
	parameter NWARPS = 4,
	parameter WARP_W = 2,
	parameter GRP_W = 2,
	parameter SBE_W = 2,
	parameter UOP_W = 113,
	parameter SHORT_LAT = 6	/* Cycles from x_valid to the short result */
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
	output wire fwd_ex3_valid,
	output wire [WARP_W-1:0] fwd_ex3_warp,
	output wire [GRP_W-1:0] fwd_ex3_grp,
	output wire [6:0] fwd_ex3_rd,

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
	localparam DW = NPHYS * 32;

	/* Instruction fields */
	wire rst_p = !rst_n;
	wire [3:0] unit = x_uop[ATG_UOP_UNIT +: 4];
	wire [4:0] op = x_uop[ATG_UOP_OP +: 5];
	wire immb = x_uop[ATG_UOP_OP + ATG_ALU_IMMB];
	wire [3:0] immb_g;
	wire [NPHYS*4-1:0] immb_buf;
	wire [NPHYS-1:0]   immb_amt_buf;
	wire [4:0]         imm_amt_g [0:3];
	wire [31:0] imm;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] rst_l1_n;
	wire [47:0] rst_l2_p;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) rst_l1_n <= 4'd0;
		else        rst_l1_n <= 4'hF;
	end
	genvar gr_a;
	generate
		for (gr_a = 0; gr_a < 3; gr_a = gr_a + 1) begin : g_rst_l2
			(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] rst_l2_p_g;
			always @(posedge clk or negedge rst_l1_n[1 + gr_a]) begin
				if (!rst_l1_n[1 + gr_a]) rst_l2_p_g <= 16'hFFFF;
				else                     rst_l2_p_g <= 16'd0;
			end
			assign rst_l2_p[gr_a*16 +: 16] = rst_l2_p_g;
		end
	endgenerate

	(* keep = "true", equivalent_register_removal = "no" *) reg [11:0] en_p1;
	wire [68:0] en_p2;
	wire [623:0] en_p3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] en_p2_hi;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) en_p1 <= 12'd0;
		else        en_p1 <= 12'hFFF;
	end
	genvar ge2, ge3;
	generate
		for (ge2 = 0; ge2 < 4; ge2 = ge2 + 1) begin : g_en_p2
			(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_p2_g;
			always @(posedge clk or negedge rst_l1_n[1 + (ge2 / 2)]) begin
				if (!rst_l1_n[1 + (ge2 / 2)]) en_p2_g <= 16'd0;
				else                          en_p2_g <= 16'hFFFF;
			end
			assign en_p2[ge2*16 +: 16] = en_p2_g;
		end
		always @(posedge clk or negedge rst_l1_n[3]) begin
			if (!rst_l1_n[3]) en_p2_hi <= 5'd0;
			else              en_p2_hi <= 5'h1F;
		end
		assign en_p2[68:64] = en_p2_hi;
		for (ge3 = 0; ge3 < 39; ge3 = ge3 + 1) begin : g_en_p3
			(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_p3_g;
			always @(posedge clk or posedge rst_l2_p[5 + ge3]) begin
				if (rst_l2_p[5 + ge3]) en_p3_g <= 16'd0;
				else                   en_p3_g <= 16'hFFFF;
			end
			assign en_p3[ge3*16 +: 16] = en_p3_g;
		end
	endgenerate
	wire [11:0] en_l1;
	wire [143:0] en_l2_s1;
	wire [68:0] en_l2;
	wire [1087:0] en_l3;
	genvar gel, gel2;
	generate
		for (gel = 0; gel < 12; gel = gel + 1) begin : g_en_l1
			assign en_l1[gel] = en && en_p1[gel];
			for (gel2 = 0; gel2 < 12; gel2 = gel2 + 1) begin : g_en_l2_s1
				assign en_l2_s1[gel*12 + gel2] = en_l1[gel] && en_p1[(gel + 1 + gel2) % 12];
			end
		end
		for (gel = 0; gel < 64; gel = gel + 1) begin : g_en_l2
			assign en_l2[gel] = en_l2_s1[140 + (gel / 16)] && en_p2[gel];
		end
		for (gel = 64; gel < 69; gel = gel + 1) begin : g_en_l2_hi
			assign en_l2[gel] = en_l1[10 + ((gel - 64) / 3)] && en_p2[gel];
		end
		for (gel = 0; gel < 472; gel = gel + 1) begin : g_en_l3_s2
			assign en_l3[gel] = en_l2[gel / 16] && en_p2[(gel + 30) % 64];
		end
		for (gel = 472; gel < 1088; gel = gel + 1) begin : g_en_l3_s36
			assign en_l3[gel] = en_l2[30 + ((gel - 472) / 16)] && en_p3[gel - 472];
		end
	endgenerate
	genvar g_ib, g_ig;
	generate
		for (g_ig = 0; g_ig < 4; g_ig = g_ig + 1) begin : g_immb_g
			assign immb_g[g_ig] = immb && en_p1[g_ig];
			for (g_ib = 0; g_ib < 5; g_ib = g_ib + 1) begin : g_imm_b
				assign imm_amt_g[g_ig][g_ib] = imm[g_ib] && en_p1[4 + g_ig];
			end
		end
		for (g_ib = 0; g_ib < NPHYS * 4; g_ib = g_ib + 1) begin : g_immb_buf
			assign immb_buf[g_ib] = immb_g[g_ib / NPHYS];
		end
		for (g_ib = 0; g_ib < NPHYS; g_ib = g_ib + 1) begin : g_immba_buf
			assign immb_amt_buf[g_ib] = immb_g[(g_ib * 4) / NPHYS] && en_p1[8 + (g_ib % 4)];
		end
	endgenerate
	assign imm = x_uop[ATG_UOP_IMM +: 32];
	wire mine = x_valid && unit == ATG_UNIT_ALU && x_uop[ATG_UOP_WRD];

	function [31:0] rev;
		input [31:0] w;
		integer b;
		begin
			for (b = 0; b < 32; b = b + 1)
				rev[b] = w[31 - b];
		end
	endfunction

	/*
	 * Stage 1 (EX1): Latch inputs, prepare addsub and shift
	 */
	(* shreg_extract = "no" *) reg s1_valid;
	(* shreg_extract = "no" *) reg [WARP_W-1:0] s1_warp;
	(* shreg_extract = "no" *) reg [GRP_W-1:0]  s1_grp;
	(* shreg_extract = "no" *) reg [6:0]        s1_rd;
	(* shreg_extract = "no" *) reg [NPHYS-1:0]  s1_mask;
	(* shreg_extract = "no", max_fanout = 12 *) reg [4:0]        s1_op;

	(* shreg_extract = "no", max_fanout = 12 *) reg [DW-1:0] s1_la, s1_lb, s1_lb_x;
	(* shreg_extract = "no" *) reg [DW-1:0] s1_lc;
	(* shreg_extract = "no" *) reg [31:0] s1_movi_w;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [NPHYS*8-1:0] s1_is_sll_n;
	(* shreg_extract = "no", max_fanout = 12 *) reg [NPHYS-1:0] s1_sra;
	(* shreg_extract = "no", max_fanout = 12 *) reg [NPHYS*5-1:0] s1_amt;
	(* shreg_extract = "no", keep = "true" *) reg [NPHYS-1:0] s1_sub;
	wire [DW-1:0] s0_lb_sel, s0_lb_x;
	wire [4:0] op_g [0:3];
	genvar gop;
	generate
		for (gop = 0; gop < 4; gop = gop + 1) begin : g_op_g
			assign op_g[gop] = op & {5{en_p1[8 + gop]}};
		end
	endgenerate
	wire [NPHYS*4-1:0] s0_is_sub_b;
	genvar gl1;
	generate
		for (gl1 = 0; gl1 < NPHYS; gl1 = gl1 + 1) begin : g_s0_lb
			wire [4:0] op_g_l = op_g[(gl1 * 4) / NPHYS];
			wire [4:0] op_l_b0 = op_g_l;
			wire [4:0] op_l_b1 = op_g_l;
			wire [4:0] op_l_b2 = op_g_l;
			wire [4:0] op_l_b3 = op_g_l;
			assign s0_is_sub_b[gl1*4+0] = (op_l_b0 != ATG_ALU_ADD);
			assign s0_is_sub_b[gl1*4+1] = (op_l_b1 != ATG_ALU_ADD);
			assign s0_is_sub_b[gl1*4+2] = (op_l_b2 != ATG_ALU_ADD);
			assign s0_is_sub_b[gl1*4+3] = (op_l_b3 != ATG_ALU_ADD);
			wire [15:0] b_lo = {
				immb_buf[gl1*4+1] ? imm[15:8] : x_b[gl1*32 + 8 +: 8],
				immb_buf[gl1*4+0] ? imm[7:0]  : x_b[gl1*32 +: 8]
			};
			wire [15:0] b_hi = {
				immb_buf[gl1*4+3] ? imm[31:24] : x_b[gl1*32 + 24 +: 8],
				immb_buf[gl1*4+2] ? imm[23:16] : x_b[gl1*32 + 16 +: 8]
			};
			assign s0_lb_sel[gl1*32 +: 32] = {b_hi, b_lo};
			assign s0_lb_x[gl1*32 + 0  +: 8]  = s0_is_sub_b[gl1*4+0] ? ~b_lo[7:0]  : b_lo[7:0];
			assign s0_lb_x[gl1*32 + 8  +: 8]  = s0_is_sub_b[gl1*4+1] ? ~b_lo[15:8] : b_lo[15:8];
			assign s0_lb_x[gl1*32 + 16 +: 8]  = s0_is_sub_b[gl1*4+2] ? ~b_hi[7:0]  : b_hi[7:0];
			assign s0_lb_x[gl1*32 + 24 +: 8]  = s0_is_sub_b[gl1*4+3] ? ~b_hi[15:8] : b_hi[15:8];
		end
	endgenerate

`ifdef __ICARUS__
	wire en_s1 = en && mine;
	wire en_s2 = en && s1_valid;
	wire en_s3 = en && s2_valid;
	wire en_s4 = en && s3_valid;
	wire en_s5 = en && s4_valid;
	wire en_s6 = en && s5_valid;
`else
	wire en_s1 = en;
	wire en_s2 = en;
	wire en_s3 = en;
	wire en_s4 = en;
	wire en_s5 = en;
	wire en_s6 = en;
`endif
	wire [NPHYS-1:0] s0_sub_lane, s0_sll_lane, s0_sra_lane;
	genvar gl1_c;
	generate
		for (gl1_c = 0; gl1_c < NPHYS; gl1_c = gl1_c + 1) begin : g_s0_op_c
			wire [4:0] op_s1_l = op_g[(gl1_c * 4) / NPHYS];
			assign s0_sub_lane[gl1_c] = (op_s1_l != ATG_ALU_ADD);
			assign s0_sll_lane[gl1_c] = (op_s1_l == ATG_ALU_SLL);
			assign s0_sra_lane[gl1_c] = (op_s1_l == ATG_ALU_SRA);
		end
	endgenerate
	integer j1;
	always @(posedge clk or negedge rst_l1_n[0]) begin
		if (!rst_l1_n[0]) begin
			s1_valid <= 1'b0;
			s1_warp  <= {WARP_W{1'b0}};
			s1_grp   <= {GRP_W{1'b0}};
			s1_rd    <= 7'd0;
		end else if (en_l1[0]) begin
			s1_valid <= mine;
			s1_warp  <= x_warp;
			s1_grp   <= x_grp;
			s1_rd    <= x_uop[ATG_UOP_RD +: 7];
		end
	end
	always @(posedge clk) begin
		if (en_l1[1]) begin
			s1_mask  <= x_mask[NPHYS-1:0];
			s1_op    <= op;
		end
		if (en_l1[2]) begin
			for (j1 = 0; j1 < NPHYS; j1 = j1 + 1)
				s1_sub[j1] <= s0_sub_lane[j1];
		end
	end

	genvar gs1;
	generate
		for (gs1 = 0; gs1 < NPHYS * 4; gs1 = gs1 + 1) begin : g_s1_dw
			always @(posedge clk) begin
				if (en_l2_s1[0 + gs1])  s1_lc[gs1*8 +: 8]   <= x_c[gs1*8 +: 8];
				if (en_l2_s1[32 + gs1]) s1_lb[gs1*8 +: 8]   <= s0_lb_sel[gs1*8 +: 8];
				if (en_l2_s1[64 + gs1]) s1_lb_x[gs1*8 +: 8] <= s0_lb_x[gs1*8 +: 8];
				if (en_l2_s1[96 + gs1]) s1_la[gs1*8 +: 8]   <= x_a[gs1*8 +: 8];
			end
		end
		for (gs1 = 0; gs1 < 4; gs1 = gs1 + 1) begin : g_s1_movi
			always @(posedge clk) begin
				if (en_l2_s1[128 + gs1]) s1_movi_w[gs1*8 +: 8] <= imm[gs1*8 +: 8];
			end
		end
		for (gs1 = 0; gs1 < NPHYS; gs1 = gs1 + 1) begin : g_s1_ln
			always @(posedge clk) begin
				if (en_l2_s1[132 + gs1]) s1_is_sll_n[gs1*8 +: 8] <= {8{s0_sll_lane[gs1]}};
				if (en_l1[3 + (gs1 / 4)]) begin
					s1_sra[gs1]        <= s0_sra_lane[gs1] && x_a[gs1*32 + 31];
					s1_amt[gs1*5 +: 5] <= immb_amt_buf[gs1] ? imm_amt_g[(gs1 * 4) / NPHYS] : x_b[gs1*32 +: 5];
				end
			end
		end
	endgenerate

	/*
	 * Stage 2 (EX2): 16b + 16b carry-select addition / subtraction and bitwise logic
	 * (final carry-select mux happens in Stage 3 to keep Stage 2 <= 12 cmos3)
	 */
	wire [NPHYS*16-1:0] s2_d_lo_comb;
	wire [NPHYS-1:0]    s2_d_lo_co_comb;
	wire [NPHYS*17-1:0] s2_d_hi0_comb, s2_d_hi1_comb;

	genvar l2;
	generate
	for (l2 = 0; l2 < NPHYS; l2 = l2 + 1) begin : g_ex2_addsub
		wire [15:0] d_lo;
		wire        d_lo_co;
		wire [15:0] d_hi0, d_hi1;
		wire        d_hi0_co, d_hi1_co;
		am_add #(.W(16)) u_d_lo (
			.a(s1_la[l2*32 +: 16]),
			.b(s1_lb_x[l2*32 +: 16]),
			.ci(s1_sub[l2]),
			.s(d_lo),
			.co(d_lo_co)
		);
		am_add #(.W(16)) u_d_hi0 (
			.a(s1_la[l2*32 + 16 +: 16]),
			.b(s1_lb_x[l2*32 + 16 +: 16]),
			.ci(1'b0),
			.s(d_hi0),
			.co(d_hi0_co)
		);
		am_add #(.W(16)) u_d_hi1 (
			.a(s1_la[l2*32 + 16 +: 16]),
			.b(s1_lb_x[l2*32 + 16 +: 16]),
			.ci(1'b1),
			.s(d_hi1),
			.co(d_hi1_co)
		);
		assign s2_d_lo_comb[l2*16 +: 16] = d_lo;
		assign s2_d_lo_co_comb[l2]       = d_lo_co;
		assign s2_d_hi0_comb[l2*17 +: 17] = {s1_sub[l2] ^ d_hi0_co, d_hi0};
		assign s2_d_hi1_comb[l2*17 +: 17] = {s1_sub[l2] ^ d_hi1_co, d_hi1};
	end
	endgenerate

	(* shreg_extract = "no" *) reg s2_valid;
	(* shreg_extract = "no" *) reg [WARP_W-1:0] s2_warp;
	(* shreg_extract = "no" *) reg [GRP_W-1:0]  s2_grp;
	(* shreg_extract = "no" *) reg [6:0]        s2_rd;
	(* shreg_extract = "no" *) reg [NPHYS-1:0]  s2_mask;
	(* shreg_extract = "no", max_fanout = 12 *) reg [4:0]        s2_op;
	(* shreg_extract = "no" *) reg [NPHYS*16-1:0] s2_d_lo;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [NPHYS-1:0] s2_d_lo_co0, s2_d_lo_co1, s2_d_lo_co2;
	(* shreg_extract = "no" *) reg [NPHYS*17-1:0] s2_d_hi0, s2_d_hi1;
	(* shreg_extract = "no" *) reg [DW-1:0] s2_la, s2_lb;
	(* shreg_extract = "no" *) reg [DW-1:0] s2_and, s2_or, s2_xor, s2_andn, s2_orn, s2_xnor, s2_sel, s2_movi;
	(* shreg_extract = "no" *) reg [DW-1:0] s2_sv;
	(* shreg_extract = "no", max_fanout = 12 *) reg [NPHYS-1:0] s2_sra;
	(* shreg_extract = "no", max_fanout = 12 *) reg [NPHYS*5-1:0] s2_amt;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [NPHYS*5-1:0] s2_op_lane;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [NPHYS*2-1:0] s2_la31_r, s2_lb31_r;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [NPHYS*8-1:0] s2_sra_n;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [NPHYS*40-1:0] s2_amt_n;

	always @(posedge clk or posedge rst_l2_p[13]) begin
		if (rst_l2_p[13]) begin
			s2_valid <= 1'b0;
			s2_warp  <= {WARP_W{1'b0}};
			s2_grp   <= {GRP_W{1'b0}};
			s2_rd    <= 7'd0;
		end else if (en_l2[3]) begin
			s2_valid <= s1_valid;
			s2_warp  <= s1_warp;
			s2_grp   <= s1_grp;
			s2_rd    <= s1_rd;
		end
	end
	always @(posedge clk or posedge rst_l2_p[14]) begin
		if (rst_l2_p[14]) begin
			s2_mask  <= {NPHYS{1'b0}};
			s2_op    <= 5'd0;
		end else if (en_l2[4]) begin
			s2_mask  <= s1_mask;
			s2_op    <= s1_op;
		end
	end

	genvar gs2, gs2_j;
	generate
		for (gs2 = 0; gs2 < NPHYS; gs2 = gs2 + 1) begin : g_s2_d
			always @(posedge clk) begin
				if (en_l3[0 + gs2*2 + 0]) s2_d_lo[gs2*16 + 0 +: 8] <= s2_d_lo_comb[gs2*16 + 0 +: 8];
				if (en_l3[0 + gs2*2 + 1]) s2_d_lo[gs2*16 + 8 +: 8] <= s2_d_lo_comb[gs2*16 + 8 +: 8];
				if (en_l3[16 + gs2*3 + 0]) s2_d_hi0[gs2*17 + 0  +: 6] <= s2_d_hi0_comb[gs2*17 + 0  +: 6];
				if (en_l3[16 + gs2*3 + 1]) s2_d_hi0[gs2*17 + 6  +: 6] <= s2_d_hi0_comb[gs2*17 + 6  +: 6];
				if (en_l3[16 + gs2*3 + 2]) s2_d_hi0[gs2*17 + 12 +: 5] <= s2_d_hi0_comb[gs2*17 + 12 +: 5];
				if (en_l3[40 + gs2*3 + 0]) s2_d_hi1[gs2*17 + 0  +: 6] <= s2_d_hi1_comb[gs2*17 + 0  +: 6];
				if (en_l3[40 + gs2*3 + 1]) s2_d_hi1[gs2*17 + 6  +: 6] <= s2_d_hi1_comb[gs2*17 + 6  +: 6];
				if (en_l3[40 + gs2*3 + 2]) s2_d_hi1[gs2*17 + 12 +: 5] <= s2_d_hi1_comb[gs2*17 + 12 +: 5];
				if (en_l3[64 + gs2]) begin
					s2_d_lo_co0[gs2] <= s2_d_lo_co_comb[gs2];
					s2_d_lo_co1[gs2] <= s2_d_lo_co_comb[gs2];
					s2_d_lo_co2[gs2] <= s2_d_lo_co_comb[gs2];
				end
			end
		end
		for (gs2 = 0; gs2 < NPHYS * 4; gs2 = gs2 + 1) begin : g_s2_dw
			wire [31:0] la_r_s = rev(s1_la[(gs2 / 4)*32 +: 32]);
			wire [7:0]  la_r_b = la_r_s[(gs2 % 4)*8 +: 8];
			wire [7:0]  la_b   = s1_la[gs2*8 +: 8];
			wire [1:0]  is_sll_b = s1_is_sll_n[(gs2 / 4)*8 + (gs2 % 4)*2 +: 2];
			always @(posedge clk) begin
				if (en_l3[72  + gs2]) s2_la[gs2*8 +: 8]   <= s1_la[gs2*8 +: 8];
				if (en_l3[104 + gs2]) s2_lb[gs2*8 +: 8]   <= s1_lb[gs2*8 +: 8];
				if (en_l3[136 + gs2]) s2_and[gs2*8 +: 8]  <= s1_la[gs2*8 +: 8] & s1_lb[gs2*8 +: 8];
				if (en_l3[168 + gs2]) s2_or[gs2*8 +: 8]   <= s1_la[gs2*8 +: 8] | s1_lb[gs2*8 +: 8];
				if (en_l3[200 + gs2]) s2_xor[gs2*8 +: 8]  <= s1_la[gs2*8 +: 8] ^ s1_lb[gs2*8 +: 8];
				if (en_l3[232 + gs2]) s2_andn[gs2*8 +: 8] <= s1_la[gs2*8 +: 8] & ~s1_lb[gs2*8 +: 8];
				if (en_l3[264 + gs2]) s2_orn[gs2*8 +: 8]  <= s1_la[gs2*8 +: 8] | ~s1_lb[gs2*8 +: 8];
				if (en_l3[296 + gs2]) s2_xnor[gs2*8 +: 8] <= ~(s1_la[gs2*8 +: 8] ^ s1_lb[gs2*8 +: 8]);
				if (en_l3[328 + gs2]) s2_sel[gs2*8 +: 8]  <= (s1_la[gs2*8 +: 8] & s1_lb[gs2*8 +: 8]) | (~s1_la[gs2*8 +: 8] & s1_lc[gs2*8 +: 8]);
				if (en_l3[360 + gs2]) s2_movi[gs2*8 +: 8] <= s1_movi_w[(gs2 % 4)*8 +: 8];
				if (en_l3[392 + gs2]) begin
					s2_sv[gs2*8 + 0 +: 4] <= is_sll_b[0] ? la_r_b[0 +: 4] : la_b[0 +: 4];
					s2_sv[gs2*8 + 4 +: 4] <= is_sll_b[1] ? la_r_b[4 +: 4] : la_b[4 +: 4];
				end
			end
		end
		for (gs2 = 0; gs2 < NPHYS; gs2 = gs2 + 1) begin : g_s2_ln
			always @(posedge clk) begin
				if (en_l3[424 + gs2]) begin
					s2_op_lane[gs2*5 +: 5] <= s1_op;
					s2_la31_r[gs2*2 +: 2]  <= {2{s1_la[gs2*32 + 31]}};
					s2_lb31_r[gs2*2 +: 2]  <= {2{s1_lb[gs2*32 + 31]}};
					s2_sra[gs2]            <= s1_sra[gs2];
					s2_amt[gs2*5 +: 5]     <= s1_amt[gs2*5 +: 5];
				end
				if (en_l3[432 + gs2]) begin
					s2_sra_n[gs2*8 +: 8] <= {8{s1_sra[gs2]}};
				end
			end
			for (gs2_j = 0; gs2_j < 4; gs2_j = gs2_j + 1) begin : g_s2_amtn
				always @(posedge clk) begin
					if (en_l3[440 + gs2*4 + gs2_j]) begin
						s2_amt_n[gs2*40 + gs2_j*10 + 0 +: 5] <= s1_amt[gs2*5 +: 5];
						s2_amt_n[gs2*40 + gs2_j*10 + 5 +: 5] <= s1_amt[gs2*5 +: 5];
					end
				end
			end
		end
	endgenerate

	/*
	 * Stage 3 (EX3): 33-bit barrel shifter & comparison
	 */
	wire [NPHYS*33-1:0] s3_sh_comb;

	genvar l3;
	generate
	for (l3 = 0; l3 < NPHYS; l3 = l3 + 1) begin : g_ex3_shift
		wire [31:0] sh1, sh2;
		wire [31:0] sv_l = s2_sv[l3*32 +: 32];
		genvar gn3, gb3;
		for (gn3 = 0; gn3 < 8; gn3 = gn3 + 1) begin : g_sh_nib
			wire [4:0] amt_n = s2_amt_n[l3*40 + gn3*5 +: 5];
			wire fill_n = s2_sra_n[l3*8 + gn3];
			for (gb3 = 0; gb3 < 4; gb3 = gb3 + 1) begin : g_sh_bit
				localparam integer B = gn3 * 4 + gb3;
				wire s1_0 = sv_l[B];
				wire s1_1 = (B + 8 < 32)  ? sv_l[(B + 8) & 31]  : fill_n;
				wire s1_2 = (B + 16 < 32) ? sv_l[(B + 16) & 31] : fill_n;
				wire s1_3 = (B + 24 < 32) ? sv_l[(B + 24) & 31] : fill_n;
				assign sh1[B] = (amt_n[4:3] == 2'd0) ? s1_0 :
				                (amt_n[4:3] == 2'd1) ? s1_1 :
				                (amt_n[4:3] == 2'd2) ? s1_2 : s1_3;
				wire s2_1 = (B + 4 < 32) ? sh1[(B + 4) & 31] : fill_n;
				assign sh2[B] = amt_n[2] ? s2_1 : sh1[B];
				wire s3_1 = (B + 1 < 32) ? sh2[(B + 1) & 31] : fill_n;
				wire s3_2 = (B + 2 < 32) ? sh2[(B + 2) & 31] : fill_n;
				wire s3_3 = (B + 3 < 32) ? sh2[(B + 3) & 31] : fill_n;
				assign s3_sh_comb[l3*33 + B] = (amt_n[1:0] == 2'd0) ? sh2[B] :
				                               (amt_n[1:0] == 2'd1) ? s3_1 :
				                               (amt_n[1:0] == 2'd2) ? s3_2 : s3_3;
			end
		end
		assign s3_sh_comb[l3*33 + 32] = s2_sra[l3] & s2_amt[l3*5];
	end
	endgenerate

	(* shreg_extract = "no" *) reg s3_valid;
	(* shreg_extract = "no" *) reg [WARP_W-1:0] s3_warp;
	(* shreg_extract = "no" *) reg [GRP_W-1:0]  s3_grp;
	(* shreg_extract = "no" *) reg [6:0]        s3_rd;
	(* shreg_extract = "no" *) reg [NPHYS-1:0]  s3_mask;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [NPHYS*8*5-1:0] s3_op_n;

	(* shreg_extract = "no" *) reg [DW-1:0] s3_sh;
	(* shreg_extract = "no" *) reg [DW-1:0] s3_d;
	(* shreg_extract = "no" *) reg [DW-1:0] s3_la, s3_lb;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [NPHYS*16-1:0] s3_slt, s3_ltu;
	(* shreg_extract = "no" *) reg [DW-1:0] s3_and, s3_or, s3_xor, s3_andn, s3_orn, s3_xnor, s3_sel, s3_movi;

	always @(posedge clk or posedge rst_l2_p[15]) begin
		if (rst_l2_p[15]) begin
			s3_valid <= 1'b0;
			s3_warp  <= {WARP_W{1'b0}};
			s3_grp   <= {GRP_W{1'b0}};
			s3_rd    <= 7'd0;
		end else if (en_l2[5]) begin
			s3_valid <= s2_valid;
			s3_warp  <= s2_warp;
			s3_grp   <= s2_grp;
			s3_rd    <= s2_rd;
		end
	end
	always @(posedge clk or posedge rst_l2_p[16]) begin
		if (rst_l2_p[16]) begin
			s3_mask  <= {NPHYS{1'b0}};
		end else if (en_l2[6]) begin
			s3_mask  <= s2_mask;
		end
	end

	genvar gs3, gs3_j;
	generate
		for (gs3 = 0; gs3 < NPHYS * 4; gs3 = gs3 + 1) begin : g_s3_dw
			wire [7:0] d_mux_b;
			if ((gs3 % 4) < 2) begin : g_d_lo
				assign d_mux_b = s2_d_lo[(gs3 / 4)*16 + (gs3 % 4)*8 +: 8];
			end else begin : g_d_hi
				wire d_sel = ((gs3 % 4) == 2) ? s2_d_lo_co0[gs3 / 4] : s2_d_lo_co1[gs3 / 4];
				assign d_mux_b = d_sel ?
					s2_d_hi1[(gs3 / 4)*17 + ((gs3 % 4) - 2)*8 +: 8] :
					s2_d_hi0[(gs3 / 4)*17 + ((gs3 % 4) - 2)*8 +: 8];
			end
			always @(posedge clk) begin
				if (en_l3[472 + gs3]) s3_sh[gs3*8 +: 8]   <= s3_sh_comb[(gs3 / 4)*33 + (gs3 % 4)*8 +: 8];
				if (en_l3[504 + gs3]) s3_d[gs3*8 +: 8]    <= d_mux_b;
				if (en_l3[536 + gs3]) s3_la[gs3*8 +: 8]   <= s2_la[gs3*8 +: 8];
				if (en_l3[568 + gs3]) s3_lb[gs3*8 +: 8]   <= s2_lb[gs3*8 +: 8];
				if (en_l3[600 + gs3]) s3_and[gs3*8 +: 8]  <= s2_and[gs3*8 +: 8];
				if (en_l3[632 + gs3]) s3_or[gs3*8 +: 8]   <= s2_or[gs3*8 +: 8];
				if (en_l3[664 + gs3]) s3_xor[gs3*8 +: 8]  <= s2_xor[gs3*8 +: 8];
				if (en_l3[696 + gs3]) s3_andn[gs3*8 +: 8] <= s2_andn[gs3*8 +: 8];
				if (en_l3[728 + gs3]) s3_orn[gs3*8 +: 8]  <= s2_orn[gs3*8 +: 8];
				if (en_l3[760 + gs3]) s3_xnor[gs3*8 +: 8] <= s2_xnor[gs3*8 +: 8];
				if (en_l3[792 + gs3]) s3_sel[gs3*8 +: 8]  <= s2_sel[gs3*8 +: 8];
				if (en_l3[824 + gs3]) s3_movi[gs3*8 +: 8] <= s2_movi[gs3*8 +: 8];
			end
		end
		for (gs3 = 0; gs3 < NPHYS; gs3 = gs3 + 1) begin : g_s3_ln
			wire s2_d31_w = s2_d_lo_co2[gs3] ? s2_d_hi1[gs3*17 + 15] : s2_d_hi0[gs3*17 + 15];
			wire s2_d32_w = s2_d_lo_co2[gs3] ? s2_d_hi1[gs3*17 + 16] : s2_d_hi0[gs3*17 + 16];
			for (gs3_j = 0; gs3_j < 8; gs3_j = gs3_j + 1) begin : g_s3_opn
				always @(posedge clk) begin
					if (en_l3[856 + gs3*8 + gs3_j]) begin
						s3_op_n[(gs3*8 + gs3_j)*5 +: 5] <= s2_op_lane[gs3*5 +: 5];
					end
				end
			end
			always @(posedge clk) begin
				if (en_l3[920 + gs3*2 + 0]) s3_slt[gs3*16 + 0 +: 8] <= {8{(s2_la31_r[gs3*2] != s2_lb31_r[gs3*2]) ? s2_la31_r[gs3*2] : s2_d31_w}};
				if (en_l3[920 + gs3*2 + 1]) s3_slt[gs3*16 + 8 +: 8] <= {8{(s2_la31_r[gs3*2 + 1] != s2_lb31_r[gs3*2 + 1]) ? s2_la31_r[gs3*2 + 1] : s2_d31_w}};
				if (en_l3[936 + gs3*2 + 0]) s3_ltu[gs3*16 + 0 +: 8] <= {8{s2_d32_w}};
				if (en_l3[936 + gs3*2 + 1]) s3_ltu[gs3*16 + 8 +: 8] <= {8{s2_d32_w}};
			end
		end
	endgenerate

	/*
	 * Stage 4 (EX4): Operation result multiplexer
	 */
	reg [DW-1:0] s4_res_comb;
	integer i4, j4;
	always @(*) begin
		s4_res_comb = {DW{1'b0}};
		for (i4 = 0; i4 < NPHYS; i4 = i4 + 1) begin
			for (j4 = 0; j4 < 16; j4 = j4 + 1) begin : blk_ex4_op
				case (s3_op_n[(i4*8 + (j4 / 2))*5 +: 5])
				ATG_ALU_ADD:  s4_res_comb[i4*32 + j4*2 +: 2] = s3_d[i4*32 + j4*2 +: 2];
				ATG_ALU_SUB:  s4_res_comb[i4*32 + j4*2 +: 2] = s3_d[i4*32 + j4*2 +: 2];
				ATG_ALU_SLL:  s4_res_comb[i4*32 + j4*2 +: 2] = {s3_sh[i4*32 + 31 - (j4*2 + 1)], s3_sh[i4*32 + 31 - j4*2]};
				ATG_ALU_SLT:  s4_res_comb[i4*32 + j4*2 +: 2] = {2{s3_slt[i4*16 + j4]}};
				ATG_ALU_SLTU: s4_res_comb[i4*32 + j4*2 +: 2] = {2{s3_ltu[i4*16 + j4]}};
				ATG_ALU_XOR:  s4_res_comb[i4*32 + j4*2 +: 2] = s3_xor[i4*32 + j4*2 +: 2];
				ATG_ALU_SRL:  s4_res_comb[i4*32 + j4*2 +: 2] = s3_sh[i4*32 + j4*2 +: 2];
				ATG_ALU_SRA:  s4_res_comb[i4*32 + j4*2 +: 2] = s3_sh[i4*32 + j4*2 +: 2];
				ATG_ALU_OR:   s4_res_comb[i4*32 + j4*2 +: 2] = s3_or[i4*32 + j4*2 +: 2];
				ATG_ALU_AND:  s4_res_comb[i4*32 + j4*2 +: 2] = s3_and[i4*32 + j4*2 +: 2];
				ATG_ALU_MIN:  s4_res_comb[i4*32 + j4*2 +: 2] = s3_slt[i4*16 + j4] ? s3_la[i4*32 + j4*2 +: 2] : s3_lb[i4*32 + j4*2 +: 2];
				ATG_ALU_MAX:  s4_res_comb[i4*32 + j4*2 +: 2] = s3_slt[i4*16 + j4] ? s3_lb[i4*32 + j4*2 +: 2] : s3_la[i4*32 + j4*2 +: 2];
				ATG_ALU_MINU: s4_res_comb[i4*32 + j4*2 +: 2] = s3_ltu[i4*16 + j4] ? s3_la[i4*32 + j4*2 +: 2] : s3_lb[i4*32 + j4*2 +: 2];
				ATG_ALU_MAXU: s4_res_comb[i4*32 + j4*2 +: 2] = s3_ltu[i4*16 + j4] ? s3_lb[i4*32 + j4*2 +: 2] : s3_la[i4*32 + j4*2 +: 2];
				ATG_ALU_ANDN: s4_res_comb[i4*32 + j4*2 +: 2] = s3_andn[i4*32 + j4*2 +: 2];
				ATG_ALU_ORN:  s4_res_comb[i4*32 + j4*2 +: 2] = s3_orn[i4*32 + j4*2 +: 2];
				ATG_ALU_XNOR: s4_res_comb[i4*32 + j4*2 +: 2] = s3_xnor[i4*32 + j4*2 +: 2];
				ATG_ALU_SEL:  s4_res_comb[i4*32 + j4*2 +: 2] = s3_sel[i4*32 + j4*2 +: 2];
				ATG_ALU_MOVI: s4_res_comb[i4*32 + j4*2 +: 2] = s3_movi[i4*32 + j4*2 +: 2];
				default:      s4_res_comb[i4*32 + j4*2 +: 2] = 2'd0;
				endcase
			end
		end
	end

	(* shreg_extract = "no" *) reg s4_valid;
	(* shreg_extract = "no" *) reg [WARP_W-1:0] s4_warp;
	(* shreg_extract = "no" *) reg [GRP_W-1:0]  s4_grp;
	(* shreg_extract = "no" *) reg [6:0]        s4_rd;
	(* shreg_extract = "no" *) reg [NPHYS-1:0]  s4_mask;
	(* shreg_extract = "no" *) reg [DW-1:0]     s4_data;

	always @(posedge clk or posedge rst_l2_p[17]) begin
		if (rst_l2_p[17]) begin
			s4_valid <= 1'b0;
			s4_warp  <= {WARP_W{1'b0}};
			s4_grp   <= {GRP_W{1'b0}};
			s4_rd    <= 7'd0;
		end else if (en_l2[7]) begin
			s4_valid <= s3_valid;
			s4_warp  <= s3_warp;
			s4_grp   <= s3_grp;
			s4_rd    <= s3_rd;
		end
	end
	always @(posedge clk or posedge rst_l2_p[18]) begin
		if (rst_l2_p[18]) begin
			s4_mask  <= {NPHYS{1'b0}};
		end else if (en_l2[8]) begin
			s4_mask  <= s3_mask;
		end
	end

	genvar gs4;
	generate
		for (gs4 = 0; gs4 < NPHYS * 4; gs4 = gs4 + 1) begin : g_s4_dw
			always @(posedge clk) begin
				if (en_l3[952 + gs4]) s4_data[gs4*8 +: 8] <= s4_res_comb[gs4*8 +: 8];
			end
		end
	endgenerate

	/*
	 * Stage 5 (EX5): Writeback prep and pipeline alignment
	 */
	(* shreg_extract = "no" *) reg s5_valid;
	(* shreg_extract = "no" *) reg [WARP_W-1:0] s5_warp;
	(* shreg_extract = "no" *) reg [GRP_W-1:0]  s5_grp;
	(* shreg_extract = "no" *) reg [6:0]        s5_rd;
	(* shreg_extract = "no" *) reg [NPHYS-1:0]  s5_mask;
	(* shreg_extract = "no" *) reg [DW-1:0]     s5_data;

	always @(posedge clk or posedge rst_l2_p[19]) begin
		if (rst_l2_p[19]) begin
			s5_valid <= 1'b0;
			s5_warp  <= {WARP_W{1'b0}};
			s5_grp   <= {GRP_W{1'b0}};
			s5_rd    <= 7'd0;
		end else if (en_l2[9]) begin
			s5_valid <= s4_valid;
			s5_warp  <= s4_warp;
			s5_grp   <= s4_grp;
			s5_rd    <= s4_rd;
		end
	end
	always @(posedge clk or posedge rst_l2_p[20]) begin
		if (rst_l2_p[20]) begin
			s5_mask  <= {NPHYS{1'b0}};
		end else if (en_l2[10]) begin
			s5_mask  <= s4_mask;
		end
	end

	genvar gs5;
	generate
		for (gs5 = 0; gs5 < NPHYS * 4; gs5 = gs5 + 1) begin : g_s5_dw
			always @(posedge clk) begin
				if (en_l3[984 + gs5]) s5_data[gs5*8 +: 8] <= s4_data[gs5*8 +: 8];
			end
		end
	endgenerate

	/*
	 * Stage 6 (WB): Registered drive to s_* exactly SHORT_LAT (6) cycles after x_valid
	 */
	(* shreg_extract = "no" *) reg s6_valid;
	(* shreg_extract = "no", keep = "true" *) reg [7:0] s6_valid_rep;
	(* shreg_extract = "no" *) reg [WARP_W-1:0] s6_warp;
	(* shreg_extract = "no" *) reg [GRP_W-1:0]  s6_grp;
	(* shreg_extract = "no" *) reg [6:0]        s6_rd;
	(* shreg_extract = "no" *) reg [NPHYS-1:0]  s6_lanes;
	(* shreg_extract = "no" *) reg [DW-1:0]     s6_data;

	always @(posedge clk or posedge rst_l2_p[21]) begin
		if (rst_l2_p[21]) begin
			s6_valid <= 1'b0;
			s6_valid_rep <= 8'd0;
			s6_warp  <= {WARP_W{1'b0}};
			s6_grp   <= {GRP_W{1'b0}};
		end else if (en_l2[11]) begin
			s6_valid <= s5_valid;
			s6_valid_rep <= {8{s5_valid}};
			s6_warp  <= s5_warp;
			s6_grp   <= s5_grp;
		end
	end
	always @(posedge clk or posedge rst_l2_p[22]) begin
		if (rst_l2_p[22]) begin
			s6_rd    <= 7'd0;
			s6_lanes <= {NPHYS{1'b0}};
		end else if (en_l2[12]) begin
			s6_rd    <= s5_rd;
			s6_lanes <= s5_mask;
		end
	end

	genvar gs6;
	generate
		for (gs6 = 0; gs6 < NPHYS * 4; gs6 = gs6 + 1) begin : g_s6_dw
			always @(posedge clk) begin
				if (en_l3[1016 + gs6]) s6_data[gs6*8 +: 8] <= s5_data[gs6*8 +: 8];
			end
		end
	endgenerate

	generate
	if (SHORT_LAT > 6) begin : g_lat7
		localparam integer EXTRA = SHORT_LAT - 6;
		(* shreg_extract = "no" *) reg [EXTRA-1:0]      ex_valid;
		(* shreg_extract = "no", keep = "true" *) reg [7:0] ex_valid_rep [0:EXTRA-1];
		(* shreg_extract = "no" *) reg [WARP_W-1:0]     ex_warp  [0:EXTRA-1];
		(* shreg_extract = "no" *) reg [GRP_W-1:0]      ex_grp   [0:EXTRA-1];
		(* shreg_extract = "no" *) reg [6:0]            ex_rd    [0:EXTRA-1];
		(* shreg_extract = "no" *) reg [NPHYS-1:0]      ex_lanes [0:EXTRA-1];
		(* shreg_extract = "no" *) reg [DW-1:0]         ex_data  [0:EXTRA-1];
		integer ke;
		always @(posedge clk or posedge rst_l2_p[47]) begin
			if (rst_l2_p[47]) begin
				ex_valid <= {EXTRA{1'b0}};
				for (ke = 0; ke < EXTRA; ke = ke + 1) begin
					ex_valid_rep[ke] <= 8'd0;
					ex_warp[ke]      <= {WARP_W{1'b0}};
					ex_grp[ke]       <= {GRP_W{1'b0}};
					ex_rd[ke]        <= 7'd0;
					ex_lanes[ke]     <= {NPHYS{1'b0}};
				end
			end else if (en_l2[63]) begin
				ex_valid[0]     <= s6_valid;
				ex_valid_rep[0] <= s6_valid_rep;
				ex_warp[0]      <= s6_warp;
				ex_grp[0]       <= s6_grp;
				ex_rd[0]        <= s6_rd;
				ex_lanes[0]     <= s6_lanes;
				for (ke = 1; ke < EXTRA; ke = ke + 1) begin
					ex_valid[ke]     <= ex_valid[ke-1];
					ex_valid_rep[ke] <= ex_valid_rep[ke-1];
					ex_warp[ke]      <= ex_warp[ke-1];
					ex_grp[ke]       <= ex_grp[ke-1];
					ex_rd[ke]        <= ex_rd[ke-1];
					ex_lanes[ke]     <= ex_lanes[ke-1];
				end
			end
		end
		always @(posedge clk) begin
			if (en) begin
				ex_data[0] <= s6_data;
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
	end else begin : g_lat6
		assign s_valid     = s6_valid;
		assign s_valid_rep = s6_valid_rep;
		assign s_warp      = s6_warp;
		assign s_grp       = s6_grp;
		assign s_rd        = s6_rd;
		assign s_lanes     = s6_lanes;
		assign s_data      = s6_data;
	end
	endgenerate
	assign x_ready = 1'b1;

	assign fwd_ex3_valid = s3_valid;
	assign fwd_ex3_warp  = s3_warp;
	assign fwd_ex3_grp   = s3_grp;
	assign fwd_ex3_rd    = s3_rd;

	assign fwd_ex4_valid = s4_valid;
	assign fwd_ex4_warp  = s4_warp;
	assign fwd_ex4_grp   = s4_grp;
	assign fwd_ex4_rd    = s4_rd;
	assign fwd_ex4_data  = s4_data;
	assign fwd_ex4_lanes = s4_mask;

	assign fwd_ex5_valid = s5_valid;
	assign fwd_ex5_warp  = s5_warp;
	assign fwd_ex5_grp   = s5_grp;
	assign fwd_ex5_rd    = s5_rd;
	assign fwd_ex5_data  = s5_data;
	assign fwd_ex5_lanes = s5_mask;

	wire unused_ok = &{1'b0, x_last, x_sbe, x_pc, x_mask[2*NPHYS-1:NPHYS], x_info, x_uop,
		s3_sh_comb[32], (NWARPS != 0), (SHORT_LAT != 0)};
endmodule

`default_nettype wire
