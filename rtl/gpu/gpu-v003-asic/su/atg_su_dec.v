/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_dec: Decodes a 64-bit GSI1 instruction (design §3.3, §3.4) into
 * the SU micro-op of include/atg_su_uop.vh: unit, operation, operand
 * numbers (7 bits), immediate, modifiers, latency class, destination
 * count, and the ISA-fault flag.
 *
 * d_* -> u_*: one pipeline register with valid/ready (d_ready when the
 * register is empty or u_ready takes it).  An undefined or disallowed
 * instruction gives a uop with only ILL set (unit NONE); atg_su_sb faults
 * on it.  The op codes are those of include/atg_su_uop.vh; mk/gsi1asm.py
 * holds the same table (its --dec-table output is this module's reference).
 * The opcode table is in the children atg_su_dec_tab and atg_su_dec_tabc.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_dec #(
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
	parameter NREGS = 32,	/* GPRs per thread: 32 or 64 (r0..r62 at most; 63 is rq) */
	parameter PACKED = 0,	/* 16-bit packed arithmetic present (else those opcodes are ISA faults; packh/unpackh always present) */
	parameter SUBGROUP = 0,	/* shfl/vote/ballot present (CAPS[24]) */
	parameter HAS_SA = 0,	/* rq/sactl/qstat/sastat/qtag usable (always 0 in v1) */
	parameter MS4 = 0,	/* texsz.s present (CAPS[29]) */
	parameter PIPE_TAB = 0,	/* 1: 2-stage decode pipeline for high-frequency synthesis */
	parameter ADDR_W = 32,	/* GPU virtual address width (VA_BITS; .a64 requires > 32) */
	parameter GHCI_MINOR = 0,
	parameter ENABLE_STORAGE_8BIT = 0,
	parameter ENABLE_STORAGE_16BIT = 0,
	parameter ENABLE_SHADER_INT8 = 0,
	parameter ENABLE_INT64_ATOMIC = 0,
	parameter ENABLE_INT_DOT_PRODUCT = 0,
	parameter ENABLE_VULKAN_MEMORY_MODEL = 0
) (
	input wire clk,
	input wire rst_n,
	input wire d_valid,
	output wire d_ready,
	input wire [WARP_W-1:0] d_warp,
	input wire [15:0] d_pc,
	input wire [63:0] d_instr,
	input wire [6:0] d_nregs,
	output wire u_valid,
	input wire u_ready,
	output wire [WARP_W-1:0] u_warp,
	output wire [15:0] u_pc,
	output wire [UOP_W-1:0] u_uop,
	output wire busy
);
`include "atg_su_uop.vh"

	/* Formats: which immediate the instruction has. */
	localparam [2:0] FM_I = 3'd1, FM_S = 3'd2, FM_B = 3'd3, FM_U = 3'd4;
	localparam [7:0]
		ATG_LSU_ATOMD64     = 8'd8,
		ATG_LSU_ATOMD64_A64 = 8'd9,
		ATG_LDS_ATOMD64     = 8'd3,
		ATG_PK_SEXTB        = 8'd29,
		ATG_PK_ZEXTB        = 8'd30,
		ATG_PK_DOT          = 8'd32;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_dec0, en_post_dec1;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			en_post_dec0 <= 16'd0;
			en_post_dec1 <= 16'd0;
		end else begin
			en_post_dec0 <= 16'hFFFF;
			en_post_dec1 <= 16'hFFFF;
		end
	end
	wire [5:0] en_post_dec = en_post_dec0[5:0];

	wire [31:0] d_w0 = d_instr[31:0];
	wire [31:0] d_w1 = d_instr[63:32];
	wire [6:0] d_opc = d_w0[6:0];
	wire [2:0] d_f3_t0, d_f3_t1, d_f3_c0, d_f3_c1, d_f3_c2, d_f3_c3;
	wire [6:0] d_f7_t0, d_f7_t1, d_f7_t2, d_f7_t3, d_f7_c0, d_f7_c1;
	wire [4:0] d_rs2f;
	wire [4:0] d_sub;
	assign d_f3_t0 = d_w0[14:12];
	assign d_f3_t1 = d_w0[14:12];
	assign d_f3_c0 = d_w0[14:12];
	assign d_f3_c1 = d_w0[14:12];
	assign d_f3_c2 = d_w0[14:12];
	assign d_f3_c3 = d_w0[14:12];
	assign d_f7_t0 = d_w0[31:25];
	assign d_f7_t1 = d_w0[31:25];
	assign d_f7_t2 = d_w0[31:25];
	assign d_f7_t3 = d_w0[31:25];
	assign d_f7_c0 = d_w0[31:25];
	assign d_f7_c1 = d_w0[31:25];
	assign d_rs2f  = d_w0[24:20];
	assign d_sub   = d_w1[21:17];
	wire [2:0] d_f3 = d_f3_t0;
	wire [6:0] d_f7 = d_f7_t0;
	wire [6:0] d_rs1 = {d_w1[3:2], d_w0[19:15]};
	wire [31:0] d_hi = {{12{d_w1[31]}}, d_w1[31:22], 10'd0} << 2;

	/* The table lookup: the RISC-V opcodes and custom-0..3. */
	wire [6:0] d_opc_tab_r, d_opc_tab_c, d_opc_ctl;
	assign d_opc_tab_r = d_opc;
	assign d_opc_tab_c = d_opc;
	assign d_opc_ctl   = d_opc;
	wire [28:0] tr, tc;
	wire [28:0] d_tab_out;
	wire [31:0] d_imm_isb;
	wire im_co_unused;
	wire [6:0] d_rs1_2;
	wire r2_co_unused;
	am_add #(.W(7)) u_rs1_2 (.a(d_rs1), .b(7'd2), .ci(1'b0), .s(d_rs1_2), .co(r2_co_unused));

	/* In RISC-V / custom encoding, FM_S only occurs for STORE (0100011), sts (0001011 f3=1),
	 * and exp (0101011 f3=4); FM_B only occurs for BRANCH (1100011). */
	wire d_is_b = (d_opc_ctl == 7'b1100011);
	wire d_is_s = (d_opc_ctl == 7'b0100011) ||
		(d_opc_ctl == 7'b0001011 && d_f3 == 3'd1) ||
		(d_opc_ctl == 7'b0101011 && d_f3 == 3'd4);
	wire d_is_u = (d_opc_ctl == 7'b0110111);
	wire [31:0] d_lo_i = {{20{d_w0[31]}}, d_w0[31:20]};
	wire [31:0] d_lo_s = {{20{d_w0[31]}}, d_w0[31:25], d_w0[11:7]};
	wire [31:0] d_lo_b = {{21{d_w0[31]}}, d_w0[7], d_w0[30:25], d_w0[11:8]};
	wire [31:0] d_imm_a_w = d_is_s ? d_lo_s : d_is_b ? d_lo_b : d_lo_i;

	wire [6:0] d_rd = {d_w1[1:0], d_w0[11:7]};
	wire [6:0] d_rs2 = {d_w1[5:4], d_rs2f};
	wire [6:0] d_rs3f = {d_w1[7:6], d_w0[31:27]};

	/* Operand checks (design §3.4.1: registers beyond NREGS, rq without SA). */
	function src_bad_nr;
		input [6:0] r;
		input [6:0] nr;
		begin
			if (r == 7'd63)
				src_bad_nr = HAS_SA == 0;
			else
				src_bad_nr = !r[6] && (r >= nr);
		end
	endfunction

	wire [6:0] d_nr_clamped = (d_nregs < NREGS[6:0]) ? d_nregs : NREGS[6:0];
	wire [6:0] d_nr_m1_s, d_nr_m2_s, d_nr_m3_s;
	wire d_nr_m1_bo, d_nr_m2_bo, d_nr_m3_bo;
	am_sub #(.W(7)) u_d_nrm1 (.a(d_nr_clamped), .b(7'd1), .bi(1'b0), .d(d_nr_m1_s), .bo(d_nr_m1_bo));
	am_sub #(.W(7)) u_d_nrm2 (.a(d_nr_clamped), .b(7'd2), .bi(1'b0), .d(d_nr_m2_s), .bo(d_nr_m2_bo));
	am_sub #(.W(7)) u_d_nrm3 (.a(d_nr_clamped), .b(7'd3), .bi(1'b0), .d(d_nr_m3_s), .bo(d_nr_m3_bo));

	wire d_rs1_lt_60 = (d_rs1 < 7'd60);
	wire d_rs1_lt_61 = (d_rs1 < 7'd61);
	wire d_rs1_lt_62 = (d_rs1 < 7'd62);
	wire d_rs1_bad_t4 = !d_rs1[6] ? (d_nr_m3_bo || (d_rs1 >= d_nr_m3_s) || !d_rs1_lt_60) :
		(d_rs1 == 7'd93 || d_rs1 == 7'd94 || d_rs1 == 7'd95 ||
		 d_rs1 == 7'd124 || d_rs1 == 7'd125 || d_rs1 == 7'd126 || d_rs1 == 7'd127);
	wire d_rs1_bad_t3 = !d_rs1[6] ? (d_nr_m2_bo || (d_rs1 >= d_nr_m2_s) || !d_rs1_lt_61) :
		(d_rs1 == 7'd94 || d_rs1 == 7'd95 || d_rs1 == 7'd125 || d_rs1 == 7'd126 || d_rs1 == 7'd127);
	wire d_pair_bad = !d_rs1[6] ? (d_nr_m1_bo || (d_rs1 >= d_nr_m1_s) || !d_rs1_lt_62) :
		(d_rs1 == 7'd95 || d_rs1 == 7'd126 || d_rs1 == 7'd127);
	wire d_src1_bad = src_bad_nr(d_rs1, d_nr_clamped);
	wire d_src2_bad = src_bad_nr(d_rs2, d_nr_clamped);
	wire d_src3_bad = src_bad_nr(d_rs3f, d_nr_clamped);
	wire d_dst_bad_64 = d_rd[6];
	wire d_dst_bad_63 = (d_rd == 7'd63);
	wire d_dst_bad_tex = d_nr_m3_bo || (d_rd >= d_nr_m3_s) || (&d_rd[5:2]);
	wire d_dst_bad_ge = (d_rd >= d_nr_clamped);
	wire d_rqs1 = (d_rs1 == 7'd63);
	wire d_rqs2 = (d_rs2 == 7'd63);
	wire d_rqs3 = (d_rs3f == 7'd63);
	wire d_rqs1_2 = (d_rs1_2 == 7'd63);
	wire d_w0_11_bad = (d_w0[1:0] != 2'b11);

	wire [UOP_W-1:0] u_uop_pipe, u_uop_comb;
	wire u_valid_pipe, u_valid_comb, busy_pipe;
	wire [WARP_W-1:0] u_warp_pipe, u_warp_comb;
	wire [15:0] u_pc_pipe, u_pc_comb;
	assign u_valid = (PIPE_TAB != 0) ? u_valid_pipe : u_valid_comb;
	assign u_warp  = (PIPE_TAB != 0) ? u_warp_pipe  : u_warp_comb;
	assign u_pc    = (PIPE_TAB != 0) ? u_pc_pipe    : u_pc_comb;
	assign u_uop   = (PIPE_TAB != 0) ? u_uop_pipe   : u_uop_comb;
	assign busy    = (PIPE_TAB != 0) ? busy_pipe    : u_valid_comb;

	(* keep = "true" *) reg s0_valid;
	reg [WARP_W-1:0] s0_warp;
	reg [15:0] s0_pc;
	reg [31:7] s0_w0;
	reg [31:0] s0_w1;
	reg [28:0] s0_tab;
	reg [6:0] s0_rs1_2;
	reg [31:0] s0_imm_isb;
	(* dont_touch = "true" *)
	reg [2:0] s0_not_fmu_r;
	reg s0_tthree_r;
	reg s0_dst_bad_63_r;
	reg s0_rqs1_r, s0_rqs2_r, s0_rqs3_r, s0_rqs1_2_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] s0_fmt_lo_r, s0_fmt_hi_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg s0_tex_lo_r, s0_tex_ctl_r;
	localparam U_SL = (UOP_W + 15) / 16;
	(* keep = "true", equivalent_register_removal = "no" *) reg [U_SL-1:0] s0_ill_rep;

	wire u_adv = !u_valid_comb || u_ready;
	(* dont_touch = "true" *)
	wire rst_p = !rst_n;
	wire u_sk_in_rdy;
	wire [UOP_W-1:0] uop;

	generate
	if (PIPE_TAB != 0) begin : g_pipe_tab2
		/* Stage 0a: Register raw instruction into main 82b am_skid + lockstep table skids */
		localparam integer P0_W = 64 + 16 + 7 + WARP_W;
		wire [P0_W-1:0] p0_in_vec = {d_w1, d_w0, d_pc, d_nr_clamped, d_warp};
		wire            p0_valid;
		wire            p0_out_ready;
		wire            p0_rdy_a = p0_out_ready && en_post_dec0[6];
		wire            p0_rdy_b = p0_out_ready && en_post_dec0[7];
		wire            p0_rdy_c = p0_out_ready && en_post_dec0[8];
		wire            p0_rdy_d = p0_out_ready && en_post_dec0[9];
		wire            d_valid_a = d_valid && en_post_dec0[10];
		wire            d_valid_b = d_valid && en_post_dec0[11];
		wire            d_valid_c = d_valid && en_post_dec0[12];
		wire [P0_W-1:0] p0_out_vec;

		am_skid #(.WIDTH(P0_W), .RST_DATA(0)) u_p0_sk (
			.clk(clk), .rst_n(rst_n),
			.in_valid(d_valid_a), .in_ready(d_ready), .in_data(p0_in_vec),
			.out_valid(p0_valid), .out_ready(p0_rdy_a), .out_data(p0_out_vec)
		);

		wire [19:0] p0_t_in20 = {d_w1[21:17], d_w0[24:20], d_w0[14:12], d_w0[31:25]};
		wire [26:0] p0_t_in27 = {d_w0[6:0], p0_t_in20};
		wire [19:0] p0_op_vec, p0_oi_vec, p0_fp_vec;
		wire [26:0] p0_oth0_vec, p0_oth0b_vec, p0_oth1_vec;
		wire [19:0] p0_c0_vec, p0_c1_vec, p0_c2_vec, p0_c3_vec;
		wire        p0_rdy_op_un, p0_v_op;
		wire        p0_rdy_oi_un, p0_v_oi;
		wire        p0_rdy_fp_un, p0_v_fp;
		wire        p0_rdy_ot0_un, p0_v_ot0;
		wire        p0_rdy_ot0b_un, p0_v_ot0b;
		wire        p0_rdy_ot1_un, p0_v_ot1;
		wire        p0_rdy_c0_un, p0_v_c0;
		wire        p0_rdy_c1_un, p0_v_c1;
		wire        p0_rdy_c2_un, p0_v_c2;
		wire        p0_rdy_c2a_un, p0_rdy_c2b_un, p0_rdy_c2c_un;
		wire        p0_v_c2a_un, p0_v_c2b_un, p0_v_c2c_un;
		wire        p0_rdy_c3_un, p0_v_c3;

		am_skid #(.WIDTH(20), .RST_DATA(0)) u_p0_t_op (
			.clk(clk), .rst_n(rst_n),
			.in_valid(d_valid_a), .in_ready(p0_rdy_op_un), .in_data(p0_t_in20),
			.out_valid(p0_v_op), .out_ready(p0_rdy_a), .out_data(p0_op_vec)
		);
		am_skid #(.WIDTH(20), .RST_DATA(0)) u_p0_t_oi (
			.clk(clk), .rst_n(rst_n),
			.in_valid(d_valid_a), .in_ready(p0_rdy_oi_un), .in_data(p0_t_in20),
			.out_valid(p0_v_oi), .out_ready(p0_rdy_a), .out_data(p0_oi_vec)
		);
		am_skid #(.WIDTH(20), .RST_DATA(0)) u_p0_t_fp (
			.clk(clk), .rst_n(rst_n),
			.in_valid(d_valid_a), .in_ready(p0_rdy_fp_un), .in_data(p0_t_in20),
			.out_valid(p0_v_fp), .out_ready(p0_rdy_a), .out_data(p0_fp_vec)
		);
		am_skid #(.WIDTH(27), .RST_DATA(0)) u_p0_t_oth0 (
			.clk(clk), .rst_n(rst_n),
			.in_valid(d_valid_b), .in_ready(p0_rdy_ot0_un), .in_data(p0_t_in27),
			.out_valid(p0_v_ot0), .out_ready(p0_rdy_b), .out_data(p0_oth0_vec)
		);
		am_skid #(.WIDTH(27), .RST_DATA(0)) u_p0_t_oth0b (
			.clk(clk), .rst_n(rst_n),
			.in_valid(d_valid_b), .in_ready(p0_rdy_ot0b_un), .in_data(p0_t_in27),
			.out_valid(p0_v_ot0b), .out_ready(p0_rdy_b), .out_data(p0_oth0b_vec)
		);
		am_skid #(.WIDTH(27), .RST_DATA(0)) u_p0_t_oth1 (
			.clk(clk), .rst_n(rst_n),
			.in_valid(d_valid_b), .in_ready(p0_rdy_ot1_un), .in_data(p0_t_in27),
			.out_valid(p0_v_ot1), .out_ready(p0_rdy_b), .out_data(p0_oth1_vec)
		);
		am_skid #(.WIDTH(20), .RST_DATA(0)) u_p0_t_c0 (
			.clk(clk), .rst_n(rst_n),
			.in_valid(d_valid_b), .in_ready(p0_rdy_c0_un), .in_data(p0_t_in20),
			.out_valid(p0_v_c0), .out_ready(p0_rdy_b), .out_data(p0_c0_vec)
		);
		am_skid #(.WIDTH(20), .RST_DATA(0)) u_p0_t_c1 (
			.clk(clk), .rst_n(rst_n),
			.in_valid(d_valid_c), .in_ready(p0_rdy_c1_un), .in_data(p0_t_in20),
			.out_valid(p0_v_c1), .out_ready(p0_rdy_c), .out_data(p0_c1_vec)
		);
		am_skid #(.WIDTH(5), .RST_DATA(0)) u_p0_t_c2_0 (
			.clk(clk), .rst_n(rst_n),
			.in_valid(d_valid_c), .in_ready(p0_rdy_c2_un), .in_data(p0_t_in20[4:0]),
			.out_valid(p0_v_c2), .out_ready(p0_rdy_c), .out_data(p0_c2_vec[4:0])
		);
		am_skid #(.WIDTH(5), .RST_DATA(0)) u_p0_t_c2_1 (
			.clk(clk), .rst_n(rst_n),
			.in_valid(d_valid_c), .in_ready(p0_rdy_c2a_un), .in_data(p0_t_in20[9:5]),
			.out_valid(p0_v_c2a_un), .out_ready(p0_rdy_c), .out_data(p0_c2_vec[9:5])
		);
		am_skid #(.WIDTH(5), .RST_DATA(0)) u_p0_t_c2_2 (
			.clk(clk), .rst_n(rst_n),
			.in_valid(d_valid_c), .in_ready(p0_rdy_c2b_un), .in_data(p0_t_in20[14:10]),
			.out_valid(p0_v_c2b_un), .out_ready(p0_rdy_d), .out_data(p0_c2_vec[14:10])
		);
		am_skid #(.WIDTH(5), .RST_DATA(0)) u_p0_t_c2_3 (
			.clk(clk), .rst_n(rst_n),
			.in_valid(d_valid_c), .in_ready(p0_rdy_c2c_un), .in_data(p0_t_in20[19:15]),
			.out_valid(p0_v_c2c_un), .out_ready(p0_rdy_d), .out_data(p0_c2_vec[19:15])
		);
		am_skid #(.WIDTH(20), .RST_DATA(0)) u_p0_t_c3 (
			.clk(clk), .rst_n(rst_n),
			.in_valid(d_valid_c), .in_ready(p0_rdy_c3_un), .in_data(p0_t_in20),
			.out_valid(p0_v_c3), .out_ready(p0_rdy_d), .out_data(p0_c3_vec)
		);

		wire [31:0] p0_w1, p0_w0;
		wire [15:0] p0_pc;
		wire [6:0]  p0_nregs;
		wire [WARP_W-1:0] p0_warp;
		assign {p0_w1, p0_w0, p0_pc, p0_nregs, p0_warp} = p0_out_vec;

		/* Stage 0b: Constant/narrow-opc decode tables + operand checks + hi11 -> p1_* FFs */
		wire [4:0] p0_op_sub, p0_op_rs2f, p0_oi_sub, p0_oi_rs2f, p0_fp_sub, p0_fp_rs2f;
		wire [4:0] p0_ot0_sub, p0_ot0b_sub, p0_ot0_rs2f, p0_ot0b_rs2f, p0_ot1_sub, p0_ot1_rs2f;
		wire [4:0] p0_c0_sub, p0_c0_rs2f, p0_c1_sub, p0_c1_rs2f, p0_c2_sub, p0_c2_rs2f, p0_c3_sub, p0_c3_rs2f;
		wire [2:0] p0_op_f3, p0_oi_f3, p0_fp_f3, p0_ot0_f3, p0_ot0b_f3, p0_ot1_f3, p0_c0_f3, p0_c1_f3, p0_c2_f3, p0_c3_f3;
		wire [6:0] p0_op_f7, p0_oi_f7, p0_fp_f7, p0_ot0_f7, p0_ot0b_f7, p0_ot1_f7, p0_c0_f7, p0_c1_f7, p0_c2_f7, p0_c3_f7;
		wire [6:0] p0_ot0_opc, p0_ot0b_opc, p0_ot1_opc;
		assign {p0_op_sub, p0_op_rs2f, p0_op_f3, p0_op_f7} = p0_op_vec;
		assign {p0_oi_sub, p0_oi_rs2f, p0_oi_f3, p0_oi_f7} = p0_oi_vec;
		assign {p0_fp_sub, p0_fp_rs2f, p0_fp_f3, p0_fp_f7} = p0_fp_vec;
		assign {p0_ot0_opc,  p0_ot0_sub,  p0_ot0_rs2f,  p0_ot0_f3,  p0_ot0_f7}  = p0_oth0_vec;
		assign {p0_ot0b_opc, p0_ot0b_sub, p0_ot0b_rs2f, p0_ot0b_f3, p0_ot0b_f7} = p0_oth0b_vec;
		assign {p0_ot1_opc, p0_ot1_sub, p0_ot1_rs2f, p0_ot1_f3, p0_ot1_f7} = p0_oth1_vec;
		assign {p0_c0_sub, p0_c0_rs2f, p0_c0_f3, p0_c0_f7} = p0_c0_vec;
		assign {p0_c1_sub, p0_c1_rs2f, p0_c1_f3, p0_c1_f7} = p0_c1_vec;
		assign {p0_c2_sub, p0_c2_rs2f, p0_c2_f3, p0_c2_f7} = p0_c2_vec;
		assign {p0_c3_sub, p0_c3_rs2f, p0_c3_f3, p0_c3_f7} = p0_c3_vec;

		wire [28:0] tr_op_w, tr_oi_w, tr_fp_w, tr_ot0_w, tr_ot1_w;
		wire [28:0] tc_0_w, tc_1_w, tc_2_w, tc_3_w;
		atg_su_dec_tab #(
			.OTHER_ONLY(0),
			.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT),
			.ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
			.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL)
		) tab_op (
			.opc(7'b0110011), .f3(p0_op_f3), .f7(p0_op_f7), .rs2f(p0_op_rs2f), .sub(p0_op_sub), .fmt2(p0_op_f7[1:0]),
			.def(tr_op_w[0]), .fmt(tr_op_w[3:1]), .unit(tr_op_w[7:4]), .op(tr_op_w[15:8]), .cls(tr_op_w[18:16]),
			.use1(tr_op_w[19]), .use2(tr_op_w[20]), .use3(tr_op_w[21]), .wrd(tr_op_w[22]), .pair(tr_op_w[23]),
			.side(tr_op_w[24]), .need_pk(tr_op_w[25]), .need_sg(tr_op_w[26]), .need_sa(tr_op_w[27]), .tex(tr_op_w[28])
		);
		atg_su_dec_tab #(
			.OTHER_ONLY(0),
			.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT),
			.ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
			.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL)
		) tab_opimm (
			.opc(7'b0010011), .f3(p0_oi_f3), .f7(p0_oi_f7), .rs2f(p0_oi_rs2f), .sub(p0_oi_sub), .fmt2(p0_oi_f7[1:0]),
			.def(tr_oi_w[0]), .fmt(tr_oi_w[3:1]), .unit(tr_oi_w[7:4]), .op(tr_oi_w[15:8]), .cls(tr_oi_w[18:16]),
			.use1(tr_oi_w[19]), .use2(tr_oi_w[20]), .use3(tr_oi_w[21]), .wrd(tr_oi_w[22]), .pair(tr_oi_w[23]),
			.side(tr_oi_w[24]), .need_pk(tr_oi_w[25]), .need_sg(tr_oi_w[26]), .need_sa(tr_oi_w[27]), .tex(tr_oi_w[28])
		);
		atg_su_dec_tab #(
			.OTHER_ONLY(0),
			.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT),
			.ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
			.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL)
		) tab_fp (
			.opc(7'b1010011), .f3(p0_fp_f3), .f7(p0_fp_f7), .rs2f(p0_fp_rs2f), .sub(p0_fp_sub), .fmt2(p0_fp_f7[1:0]),
			.def(tr_fp_w[0]), .fmt(tr_fp_w[3:1]), .unit(tr_fp_w[7:4]), .op(tr_fp_w[15:8]), .cls(tr_fp_w[18:16]),
			.use1(tr_fp_w[19]), .use2(tr_fp_w[20]), .use3(tr_fp_w[21]), .wrd(tr_fp_w[22]), .pair(tr_fp_w[23]),
			.side(tr_fp_w[24]), .need_pk(tr_fp_w[25]), .need_sg(tr_fp_w[26]), .need_sa(tr_fp_w[27]), .tex(tr_fp_w[28])
		);
		wire [13:0] tr_ot0_lo_un;
		wire [15:0] tr_ot0_hi_un;
		atg_su_dec_tab #(
			.OTHER_ONLY(1),
			.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT),
			.ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
			.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL)
		) tab_oth0 (
			.opc({1'b0, p0_ot0_opc[5:0]}), .f3(p0_ot0_f3), .f7(p0_ot0_f7), .rs2f(p0_ot0_rs2f), .sub(p0_ot0_sub), .fmt2(p0_ot0_f7[1:0]),
			.def(tr_ot0_w[0]), .fmt(tr_ot0_w[3:1]), .unit(tr_ot0_w[7:4]), .op(tr_ot0_w[15:8]), .cls(tr_ot0_lo_un[2:0]),
			.use1(tr_ot0_lo_un[3]), .use2(tr_ot0_lo_un[4]), .use3(tr_ot0_lo_un[5]), .wrd(tr_ot0_lo_un[6]), .pair(tr_ot0_lo_un[7]),
			.side(tr_ot0_lo_un[8]), .need_pk(tr_ot0_lo_un[9]), .need_sg(tr_ot0_lo_un[10]), .need_sa(tr_ot0_lo_un[11]), .tex(tr_ot0_lo_un[12])
		);
		assign tr_ot0_lo_un[13] = 1'b0;
		atg_su_dec_tab #(
			.OTHER_ONLY(1),
			.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT),
			.ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
			.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL)
		) tab_oth0_hi (
			.opc({1'b0, p0_ot0b_opc[5:0]}), .f3(p0_ot0b_f3), .f7(p0_ot0b_f7), .rs2f(p0_ot0b_rs2f), .sub(p0_ot0b_sub), .fmt2(p0_ot0b_f7[1:0]),
			.def(tr_ot0_hi_un[0]), .fmt(tr_ot0_hi_un[3:1]), .unit(tr_ot0_hi_un[7:4]), .op(tr_ot0_hi_un[15:8]), .cls(tr_ot0_w[18:16]),
			.use1(tr_ot0_w[19]), .use2(tr_ot0_w[20]), .use3(tr_ot0_w[21]), .wrd(tr_ot0_w[22]), .pair(tr_ot0_w[23]),
			.side(tr_ot0_w[24]), .need_pk(tr_ot0_w[25]), .need_sg(tr_ot0_w[26]), .need_sa(tr_ot0_w[27]), .tex(tr_ot0_w[28])
		);
		atg_su_dec_tab #(
			.OTHER_ONLY(1),
			.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT),
			.ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
			.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL)
		) tab_oth1 (
			.opc({1'b1, p0_ot1_opc[5:0]}), .f3(p0_ot1_f3), .f7(p0_ot1_f7), .rs2f(p0_ot1_rs2f), .sub(p0_ot1_sub), .fmt2(p0_ot1_f7[1:0]),
			.def(tr_ot1_w[0]), .fmt(tr_ot1_w[3:1]), .unit(tr_ot1_w[7:4]), .op(tr_ot1_w[15:8]), .cls(tr_ot1_w[18:16]),
			.use1(tr_ot1_w[19]), .use2(tr_ot1_w[20]), .use3(tr_ot1_w[21]), .wrd(tr_ot1_w[22]), .pair(tr_ot1_w[23]),
			.side(tr_ot1_w[24]), .need_pk(tr_ot1_w[25]), .need_sg(tr_ot1_w[26]), .need_sa(tr_ot1_w[27]), .tex(tr_ot1_w[28])
		);
		atg_su_dec_tabc #(
			.GHCI_MINOR(GHCI_MINOR),
			.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT),
			.ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
			.ENABLE_SHADER_INT8(ENABLE_SHADER_INT8),
			.ENABLE_INT64_ATOMIC(ENABLE_INT64_ATOMIC),
			.ENABLE_INT_DOT_PRODUCT(ENABLE_INT_DOT_PRODUCT),
			.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL)
		) tab_c0 (
			.opc(7'b0001011), .f3(p0_c0_f3), .f7(p0_c0_f7), .rs2f(p0_c0_rs2f), .sub(p0_c0_sub), .fmt2(p0_c0_f7[1:0]),
			.def(tc_0_w[0]), .fmt(tc_0_w[3:1]), .unit(tc_0_w[7:4]), .op(tc_0_w[15:8]), .cls(tc_0_w[18:16]),
			.use1(tc_0_w[19]), .use2(tc_0_w[20]), .use3(tc_0_w[21]), .wrd(tc_0_w[22]), .pair(tc_0_w[23]),
			.side(tc_0_w[24]), .need_pk(tc_0_w[25]), .need_sg(tc_0_w[26]), .need_sa(tc_0_w[27]), .tex(tc_0_w[28])
		);
		atg_su_dec_tabc #(
			.GHCI_MINOR(GHCI_MINOR),
			.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT),
			.ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
			.ENABLE_SHADER_INT8(ENABLE_SHADER_INT8),
			.ENABLE_INT64_ATOMIC(ENABLE_INT64_ATOMIC),
			.ENABLE_INT_DOT_PRODUCT(ENABLE_INT_DOT_PRODUCT),
			.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL)
		) tab_c1 (
			.opc(7'b0101011), .f3(p0_c1_f3), .f7(p0_c1_f7), .rs2f(p0_c1_rs2f), .sub(p0_c1_sub), .fmt2(p0_c1_f7[1:0]),
			.def(tc_1_w[0]), .fmt(tc_1_w[3:1]), .unit(tc_1_w[7:4]), .op(tc_1_w[15:8]), .cls(tc_1_w[18:16]),
			.use1(tc_1_w[19]), .use2(tc_1_w[20]), .use3(tc_1_w[21]), .wrd(tc_1_w[22]), .pair(tc_1_w[23]),
			.side(tc_1_w[24]), .need_pk(tc_1_w[25]), .need_sg(tc_1_w[26]), .need_sa(tc_1_w[27]), .tex(tc_1_w[28])
		);
		atg_su_dec_tabc #(
			.GHCI_MINOR(GHCI_MINOR),
			.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT),
			.ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
			.ENABLE_SHADER_INT8(ENABLE_SHADER_INT8),
			.ENABLE_INT64_ATOMIC(ENABLE_INT64_ATOMIC),
			.ENABLE_INT_DOT_PRODUCT(ENABLE_INT_DOT_PRODUCT),
			.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL)
		) tab_c2 (
			.opc(7'b1011011), .f3(p0_c2_f3), .f7(p0_c2_f7), .rs2f(p0_c2_rs2f), .sub(p0_c2_sub), .fmt2(p0_c2_f7[1:0]),
			.def(tc_2_w[0]), .fmt(tc_2_w[3:1]), .unit(tc_2_w[7:4]), .op(tc_2_w[15:8]), .cls(tc_2_w[18:16]),
			.use1(tc_2_w[19]), .use2(tc_2_w[20]), .use3(tc_2_w[21]), .wrd(tc_2_w[22]), .pair(tc_2_w[23]),
			.side(tc_2_w[24]), .need_pk(tc_2_w[25]), .need_sg(tc_2_w[26]), .need_sa(tc_2_w[27]), .tex(tc_2_w[28])
		);
		atg_su_dec_tabc #(
			.GHCI_MINOR(GHCI_MINOR),
			.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT),
			.ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
			.ENABLE_SHADER_INT8(ENABLE_SHADER_INT8),
			.ENABLE_INT64_ATOMIC(ENABLE_INT64_ATOMIC),
			.ENABLE_INT_DOT_PRODUCT(ENABLE_INT_DOT_PRODUCT),
			.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL)
		) tab_c3 (
			.opc(7'b1111011), .f3(p0_c3_f3), .f7(p0_c3_f7), .rs2f(p0_c3_rs2f), .sub(p0_c3_sub), .fmt2(p0_c3_f7[1:0]),
			.def(tc_3_w[0]), .fmt(tc_3_w[3:1]), .unit(tc_3_w[7:4]), .op(tc_3_w[15:8]), .cls(tc_3_w[18:16]),
			.use1(tc_3_w[19]), .use2(tc_3_w[20]), .use3(tc_3_w[21]), .wrd(tc_3_w[22]), .pair(tc_3_w[23]),
			.side(tc_3_w[24]), .need_pk(tc_3_w[25]), .need_sg(tc_3_w[26]), .need_sa(tc_3_w[27]), .tex(tc_3_w[28])
		);

		wire [6:0] p0_rd   = {p0_w1[1:0], p0_w0[11:7]};
		wire [6:0] p0_rs1  = {p0_w1[3:2], p0_w0[19:15]};
		wire [6:0] p0_rs2  = {p0_w1[5:4], p0_w0[24:20]};
		wire [6:0] p0_rs3f = {p0_w1[7:6], p0_w0[31:27]};
		wire [6:0] p0_rs1_2;
		wire       p0_r2_co_unused;
		am_add #(.W(7)) u_p0_rs1_2 (.a(p0_rs1), .b(7'd2), .ci(1'b0), .s(p0_rs1_2), .co(p0_r2_co_unused));

		wire [6:0] p0_nregs_a = p0_nregs & {7{en_post_dec0[13]}};
		wire [6:0] p0_nregs_b = p0_nregs & {7{en_post_dec0[14]}};
		wire [6:0] p0_nregs_c = p0_nregs & {7{en_post_dec0[15]}};
		wire [6:0] p0_nr_m1_s, p0_nr_m2_s, p0_nr_m3_s;
		wire p0_nr_m1_bo, p0_nr_m2_bo, p0_nr_m3_bo;
		am_sub #(.W(7)) u_p0_nrm1 (.a(p0_nregs_a), .b(7'd1), .bi(1'b0), .d(p0_nr_m1_s), .bo(p0_nr_m1_bo));
		am_sub #(.W(7)) u_p0_nrm2 (.a(p0_nregs_a), .b(7'd2), .bi(1'b0), .d(p0_nr_m2_s), .bo(p0_nr_m2_bo));
		am_sub #(.W(7)) u_p0_nrm3 (.a(p0_nregs_a), .b(7'd3), .bi(1'b0), .d(p0_nr_m3_s), .bo(p0_nr_m3_bo));
		wire [6:0] p0_nr_m1_sa = p0_nr_m1_s & {7{en_post_dec1[0]}};
		wire [6:0] p0_nr_m1_sb = p0_nr_m1_s & {7{en_post_dec1[1]}};

		wire p0_rs1_bad_t4 = !p0_rs1[6] ? (p0_nr_m3_bo || (p0_rs1 >= p0_nr_m3_s) || (p0_rs1 >= 7'd60)) :
			(p0_rs1 == 7'd93 || p0_rs1 == 7'd94 || p0_rs1 == 7'd95 ||
			 p0_rs1 == 7'd124 || p0_rs1 == 7'd125 || p0_rs1 == 7'd126 || p0_rs1 == 7'd127);
		wire p0_rs1_bad_t3 = !p0_rs1[6] ? (p0_nr_m2_bo || (p0_rs1 >= p0_nr_m2_s) || (p0_rs1 >= 7'd61)) :
			(p0_rs1 == 7'd94 || p0_rs1 == 7'd95 || p0_rs1 == 7'd125 || p0_rs1 == 7'd126 || p0_rs1 == 7'd127);
		wire p0_pair_bad = !p0_rs1[6] ? (p0_nr_m1_bo || (p0_rs1 >= p0_nr_m1_sa) || (p0_rs1 >= 7'd62)) :
			(p0_rs1 == 7'd95 || p0_rs1 == 7'd126 || p0_rs1 == 7'd127);
		wire p0_src1_bad = src_bad_nr(p0_rs1, p0_nregs_b);
		wire p0_src2_bad = src_bad_nr(p0_rs2, p0_nregs_b);
		wire p0_src3_bad = src_bad_nr(p0_rs3f, p0_nregs_c);
		wire p0_dst_bad_64 = p0_rd[6];
		wire p0_dst_bad_63 = (p0_rd == 7'd63);
		wire p0_dst_bad_tex = p0_nr_m3_bo || (p0_rd >= p0_nr_m3_s) || (&p0_rd[5:2]);
		wire p0_dst_bad_ge = (p0_rd >= p0_nregs_c);
		wire p0_dst_bad_pair  = p0_nr_m1_bo || (p0_rd >= p0_nr_m1_sa) || (p0_rd >= 7'd62);
		wire p0_src2_bad_pair = p0_rs2[6] || p0_nr_m1_bo || (p0_rs2 >= p0_nr_m1_sb) || (p0_rs2 >= 7'd62);
		wire p0_src3_bad_pair = p0_rs3f[6] || p0_nr_m1_bo || (p0_rs3f >= p0_nr_m1_sb) || (p0_rs3f >= 7'd62);
		wire p0_rqs1 = (p0_rs1 == 7'd63);
		wire p0_rqs2 = (p0_rs2 == 7'd63);
		wire p0_rqs3 = (p0_rs3f == 7'd63);
		wire p0_rqs1_2 = (p0_rs1_2 == 7'd63);
		wire [5:0] p0_tex_field  = {p0_w1[15:14], p0_w1[20:17]};
		wire [5:0] p0_samp_field = {p0_w1[30], p0_w1[16], p0_w1[9:6]};
		wire [6:0] p0_nr_tcap = (p0_nregs_c < 7'd63) ? p0_nregs_c : 7'd63;
		wire p0_tex_idx_bad  = p0_w1[21] && ({1'b0, p0_tex_field}  >= p0_nr_tcap);
		wire p0_samp_idx_bad = p0_w1[21] && ({1'b0, p0_samp_field} >= p0_nr_tcap);
		wire p0_tex_w1_bad   = p0_w1[31] || p0_tex_idx_bad;
		wire p0_samp_nz      = (p0_samp_field != 6'd0);
		wire p0_texsz_w1_bad = (p0_w1[31:22] != 10'd0) || p0_w1[16] || (p0_w1[9:6] != 4'd0) || p0_tex_idx_bad;
		wire p0_w0_11_bad = (p0_w0[1:0] != 2'b11);
		wire [10:0] p0_imm_hi11_w;
		am_add #(.W(11)) u_imm (.a({11{p0_w0[31]}}), .b({p0_w1[31], p0_w1[31:22]}), .ci(1'b0), .s(p0_imm_hi11_w), .co(im_co_unused));
		assign d_imm_isb = 32'd0;

		wire [6:0] p0_opc_w = p0_w0[6:0];
		wire p0_oh_0 = (p0_opc_w == 7'b0110011);
		wire p0_oh_1 = (p0_opc_w == 7'b0010011);
		wire p0_oh_2 = (p0_opc_w == 7'b1010011);
		wire p0_oh_5 = (p0_opc_w == 7'b0001011);
		wire p0_oh_6 = (p0_opc_w == 7'b0101011);
		wire p0_oh_7 = (p0_opc_w == 7'b1011011);
		wire p0_oh_8 = (p0_opc_w == 7'b1111011);
		wire p0_oh_any9 = p0_oh_0 || p0_oh_1 || p0_oh_2 || p0_oh_5 || p0_oh_6 || p0_oh_7 || p0_oh_8;
		wire p0_oh_3 = !p0_oh_any9 && !p0_opc_w[6];
		wire p0_oh_4 = !p0_oh_any9 && p0_opc_w[6];
		wire [8:0] p0_oh_w = {p0_oh_8, p0_oh_7, p0_oh_6, p0_oh_5, p0_oh_4, p0_oh_3, p0_oh_2, p0_oh_1, p0_oh_0};

		(* keep = "true", equivalent_register_removal = "no" *) reg p1_valid, p1_valid_b;
		(* keep = "true", equivalent_register_removal = "no" *) reg [29:0] p1_valid_rep;
		(* keep = "true", equivalent_register_removal = "no" *) reg p2_valid, p2_valid_b, p2_valid_c;
		(* keep = "true", equivalent_register_removal = "no" *) reg [18:0] p2_valid_rep;
		(* keep = "true", equivalent_register_removal = "no" *) reg [13:0] s0_valid_rep;
		reg [28:0] p1_tr_op, p1_tr_oi, p1_tr_fp, p1_tr_ot0, p1_tr_ot1;
		reg [28:0] p1_tc_0, p1_tc_1, p1_tc_2, p1_tc_3;
		reg [WARP_W-1:0] p1_warp, p2_warp;
		reg [15:0] p1_pc, p2_pc;
		reg [31:0] p1_w0, p2_w0;
		reg [31:0] p1_w1, p2_w1;
		reg [6:0]  p1_rs1_2, p2_rs1_2;
		reg [10:0] p1_imm_hi11;
		(* keep = "true", equivalent_register_removal = "no" *) reg [8:0] p1_oh_a, p1_oh_b, p1_oh_c;
		reg        p1_is_u, p1_rs1_bad_t4, p1_rs1_bad_t3, p1_pair_bad;
		reg        p1_src1_bad, p1_src2_bad, p1_src3_bad;
		reg        p1_dst_bad_64, p1_dst_bad_63, p1_dst_bad_tex, p1_dst_bad_ge, p1_dst_bad_pair, p1_src2_bad_pair, p1_src3_bad_pair;
		reg        p1_rqs1, p1_rqs2, p1_rqs3, p1_rqs1_2, p1_w0_11_bad;
		reg        p1_tex_w1_bad, p1_samp_idx_bad, p1_samp_nz, p1_texsz_w1_bad;
		reg        p2_is_u, p2_rs1_bad_t4, p2_rs1_bad_t3, p2_pair_bad;
		reg        p2_src1_bad, p2_src2_bad, p2_src3_bad;
		reg        p2_dst_bad_64, p2_dst_bad_63, p2_dst_bad_tex, p2_dst_bad_ge, p2_dst_bad_pair, p2_src2_bad_pair, p2_src3_bad_pair;
		reg        p2_rqs1, p2_rqs2, p2_rqs3, p2_rqs1_2, p2_w0_11_bad;
		reg        p2_tex_w1_bad, p2_samp_idx_bad, p2_samp_nz, p2_texsz_w1_bad;
		(* keep = "true", equivalent_register_removal = "no" *) reg [28:0] p2_tab, p2_tab_ill;
		reg        p2_d_db_63_r, p2_d_tc_r, p2_d_t4_r, p2_d_ms_a_r, p2_d_ms_b_r;
		reg        p2_w1_31_14_nz, p2_w1_31_22_nz, p2_w1_16_15_nz, p2_w1_16_15_eq1, p2_w1_16_15_eq2;
		reg        p2_w1_14_8_nz, p2_w1_13_8_nz, p2_w1_7_6_nz, p2_w1_5_4_nz, p2_w1_18_17_eq2;
		reg [31:0] p2_imm_isb;
		reg [2:0]  p2_fmt;

		wire s0_adv     = !s0_valid || u_sk_in_rdy;
		wire s0_adv_p2a = !s0_valid_rep[11] || u_sk_in_rdy;
		wire s0_adv_p2b = !s0_valid_rep[12] || u_sk_in_rdy;
		wire s0_adv_p2c = !s0_valid_rep[13] || u_sk_in_rdy;
		wire p2_adv_a   = !p2_valid || s0_adv_p2a;
		wire p2_adv_b   = !p2_valid || s0_adv_p2b;
		wire p2_adv_c   = !p2_valid || s0_adv_p2c;
		wire p2_adv_p1a = !p2_valid_rep[16] || s0_adv_p2a;
		wire p2_adv_p1b = !p2_valid_rep[17] || s0_adv_p2a;
		wire p2_adv_p1c = !p2_valid_rep[18] || s0_adv_p2b;
		wire p1_adv     = (!p1_valid || p2_adv_p1a) && en_post_dec1[2];
		wire p1_adv_r0  = (!p1_valid || p2_adv_p1a) && en_post_dec1[3];
		wire p1_adv_r1  = (!p1_valid || p2_adv_p1b) && en_post_dec1[4];
		wire p1_adv_r2  = (!p1_valid || p2_adv_p1c) && en_post_dec1[5];
		assign p0_out_ready = p1_adv;

		wire [29:0] p1_ce_b;
		assign p1_ce_b[0]  = (!p1_valid_rep[0]  || p2_adv_p1a) && p0_valid;
		assign p1_ce_b[1]  = (!p1_valid_rep[1]  || p2_adv_p1a) && p0_valid;
		assign p1_ce_b[2]  = (!p1_valid_rep[2]  || p2_adv_p1a) && p0_v_op;
		assign p1_ce_b[3]  = (!p1_valid_rep[3]  || p2_adv_p1a) && p0_v_op;
		assign p1_ce_b[4]  = (!p1_valid_rep[4]  || p2_adv_p1a) && p0_v_oi;
		assign p1_ce_b[5]  = (!p1_valid_rep[5]  || p2_adv_p1a) && p0_v_oi;
		assign p1_ce_b[6]  = (!p1_valid_rep[6]  || p2_adv_p1b) && p0_v_fp;
		assign p1_ce_b[7]  = (!p1_valid_rep[7]  || p2_adv_p1b) && p0_v_fp;
		assign p1_ce_b[8]  = (!p1_valid_rep[8]  || p2_adv_p1b) && p0_v_ot0;
		assign p1_ce_b[9]  = (!p1_valid_rep[9]  || p2_adv_p1b) && p0_v_ot0;
		assign p1_ce_b[10] = (!p1_valid_rep[10] || p2_adv_p1b) && p0_v_ot1;
		assign p1_ce_b[11] = (!p1_valid_rep[11] || p2_adv_p1b) && p0_v_ot1;
		assign p1_ce_b[12] = (!p1_valid_rep[12] || p2_adv_p1b) && p0_v_c0;
		assign p1_ce_b[13] = (!p1_valid_rep[13] || p2_adv_p1b) && p0_v_c0;
		assign p1_ce_b[14] = (!p1_valid_rep[14] || p2_adv_p1c) && p0_v_c1;
		assign p1_ce_b[15] = (!p1_valid_rep[15] || p2_adv_p1c) && p0_v_c1;
		assign p1_ce_b[16] = (!p1_valid_rep[16] || p2_adv_p1c) && p0_v_c2;
		assign p1_ce_b[17] = (!p1_valid_rep[17] || p2_adv_p1c) && p0_v_c2;
		assign p1_ce_b[18] = (!p1_valid_rep[18] || p2_adv_p1c) && p0_v_c3;
		assign p1_ce_b[19] = (!p1_valid_rep[19] || p2_adv_p1c) && p0_v_c3;
		assign p1_ce_b[20] = (!p1_valid_rep[20] || p2_adv_p1c) && p0_v_ot0;
		assign p1_ce_b[21] = (!p1_valid_rep[21] || p2_adv_p1c) && p0_v_ot1;
		assign p1_ce_b[22] = (!p1_valid_rep[22] || p2_adv_p1c) && p0_v_c0;
		assign p1_ce_b[23] = (!p1_valid_rep[23] || p2_adv_p1c) && p0_v_c1;
		assign p1_ce_b[24] = (!p1_valid_rep[24] || p2_adv_p1c) && p0_v_c2;
		assign p1_ce_b[25] = (!p1_valid_rep[25] || p2_adv_p1a) && p0_v_c3;
		assign p1_ce_b[26] = (!p1_valid_rep[26] || p2_adv_p1a) && p0_v_op;
		assign p1_ce_b[27] = (!p1_valid_rep[27] || p2_adv_p1b) && p0_v_oi;
		assign p1_ce_b[28] = (!p1_valid_rep[28] || p2_adv_p1c) && p0_v_fp;
		assign p1_ce_b[29] = (!p1_valid_rep[29] || p2_adv_p1a) && p0_v_c3;

		/* Stage 1a (p1 -> p2): 9-way one-hot table mux + pre-ill sub-terms + lo12 immediate */
		wire [14:0] p1_tab_lo =
			(p1_oh_a[0] ? p1_tr_op[14:0]  : 15'd0) |
			(p1_oh_a[1] ? p1_tr_oi[14:0]  : 15'd0) |
			(p1_oh_a[2] ? p1_tr_fp[14:0]  : 15'd0) |
			(p1_oh_a[3] ? p1_tr_ot0[14:0] : 15'd0) |
			(p1_oh_a[4] ? p1_tr_ot1[14:0] : 15'd0) |
			(p1_oh_a[5] ? p1_tc_0[14:0]   : 15'd0) |
			(p1_oh_a[6] ? p1_tc_1[14:0]   : 15'd0) |
			(p1_oh_a[7] ? p1_tc_2[14:0]   : 15'd0) |
			(p1_oh_a[8] ? p1_tc_3[14:0]   : 15'd0);
		wire [13:0] p1_tab_hi =
			(p1_oh_b[0] ? p1_tr_op[28:15]  : 14'd0) |
			(p1_oh_b[1] ? p1_tr_oi[28:15]  : 14'd0) |
			(p1_oh_b[2] ? p1_tr_fp[28:15]  : 14'd0) |
			(p1_oh_b[3] ? p1_tr_ot0[28:15] : 14'd0) |
			(p1_oh_b[4] ? p1_tr_ot1[28:15] : 14'd0) |
			(p1_oh_b[5] ? p1_tc_0[28:15]   : 14'd0) |
			(p1_oh_b[6] ? p1_tc_1[28:15]   : 14'd0) |
			(p1_oh_b[7] ? p1_tc_2[28:15]   : 14'd0) |
			(p1_oh_b[8] ? p1_tc_3[28:15]   : 14'd0);
		wire [28:0] p1_tab_w = {p1_tab_hi, p1_tab_lo};

		wire p1_d_db_63_w = (HAS_SA == 0 || p1_tab_hi[3:1] != ATG_CLS_A || p1_tab_hi[13]);
		wire p1_d_tc_w    = p1_tab_hi[13] && (p1_tab_lo[8 + ATG_TEX_CFORM] || p1_w0[30]);
		wire p1_d_t4_w    = p1_tab_hi[13] && p1_w0[30] && p1_tab_lo[8 + ATG_TEX_CFORM];
		wire p1_d_ms_a_w  = (p1_tab_lo[7:4] == ATG_UNIT_TEX) && (p1_tab_lo[9:8] == 2'd3);
		wire p1_d_ms_b_w  = p1_tab_lo[14] && p1_tab_lo[11];

		wire [2:0]  p1_fmt_fast =
			(p1_oh_c[3] ? p1_tr_ot0[3:1] : 3'd0) |
			(p1_oh_c[4] ? p1_tr_ot1[3:1] : 3'd0) |
			(p1_oh_c[5] ? p1_tc_0[3:1]   : 3'd0) |
			(p1_oh_c[6] ? p1_tc_1[3:1]   : 3'd0) |
			(p1_oh_c[7] ? p1_tc_2[3:1]   : 3'd0) |
			(p1_oh_c[8] ? p1_tc_3[3:1]   : 3'd0);
		wire [2:0]  p1_fmt_fast_lo = p1_fmt_fast & {3{en_post_dec[0]}};
		wire [2:0]  p1_fmt_fast_hi = p1_fmt_fast & {3{en_post_dec[1]}};
		wire [2:0]  p1_fmt = p1_tab_lo[3:1];
		wire [11:0] p1_lo_i = p1_w0[31:20];
		wire [11:0] p1_lo_s = {p1_w0[31:25], p1_w0[11:7]};
		wire [11:0] p1_lo_b = {p1_w0[31], p1_w0[7], p1_w0[30:25], p1_w0[11:8]};
		wire [5:0]  p1_imm_lo12_0 = (p1_fmt_fast_lo == FM_S) ? p1_lo_s[5:0]  : (p1_fmt_fast_lo == FM_B) ? p1_lo_b[5:0]  : p1_lo_i[5:0];
		wire [5:0]  p1_imm_lo12_1 = (p1_fmt_fast_hi == FM_S) ? p1_lo_s[11:6] : (p1_fmt_fast_hi == FM_B) ? p1_lo_b[11:6] : p1_lo_i[11:6];
		wire [11:0] p1_imm_lo12 = {p1_imm_lo12_1, p1_imm_lo12_0};
		wire [31:0] p1_imm_isb = {{9{p1_imm_hi11[10]}}, p1_imm_hi11, p1_imm_lo12};

		wire [15:0] p2_ce_b;
		assign p2_ce_b[0]  = (!p2_valid_rep[0]  || s0_adv_p2a) && p1_valid;
		assign p2_ce_b[1]  = (!p2_valid_rep[1]  || s0_adv_p2a) && p1_valid;
		assign p2_ce_b[2]  = (!p2_valid_rep[2]  || s0_adv_p2a) && p1_valid;
		assign p2_ce_b[3]  = (!p2_valid_rep[3]  || s0_adv_p2a) && p1_valid;
		assign p2_ce_b[4]  = (!p2_valid_rep[4]  || s0_adv_p2b) && p1_valid_b;
		assign p2_ce_b[5]  = (!p2_valid_rep[5]  || s0_adv_p2b) && p1_valid_b;
		assign p2_ce_b[6]  = (!p2_valid_rep[6]  || s0_adv_p2b) && p1_valid_b;
		assign p2_ce_b[7]  = (!p2_valid_rep[7]  || s0_adv_p2b) && p1_valid_b;
		assign p2_ce_b[8]  = (!p2_valid_rep[8]  || s0_adv_p2c) && p1_valid_b;
		assign p2_ce_b[9]  = (!p2_valid_rep[9]  || s0_adv_p2c) && p1_valid_b;
		assign p2_ce_b[10] = (!p2_valid_rep[10] || s0_adv_p2c) && p1_valid_b;
		assign p2_ce_b[11] = (!p2_valid_rep[11] || s0_adv_p2c) && p1_valid;
		assign p2_ce_b[12] = (!p2_valid_rep[12] || s0_adv_p2c) && p1_valid_b;
		assign p2_ce_b[13] = (!p2_valid_rep[13] || s0_adv_p2a) && p1_valid_b;
		assign p2_ce_b[14] = (!p2_valid_rep[14] || s0_adv_p2b) && p1_valid_b;
		assign p2_ce_b[15] = (!p2_valid_rep[15] || s0_adv_p2c) && p1_valid_b;

		/* Stage 1b (p2 -> s0): Illegal instruction check (<= 9 cmos3) */
		wire p2_d_ms = p2_d_ms_a_r && p2_d_ms_b_r;
		wire p2_d_cb = p2_d_tc_r && (p2_d_t4_r ? p2_rs1_bad_t4 : p2_rs1_bad_t3);
		wire p2_d_db = p2_tab_ill[22] && (p2_dst_bad_64 || (p2_dst_bad_63 ? p2_d_db_63_r :
			(p2_tab_ill[28] ? p2_dst_bad_tex : p2_dst_bad_ge)));
		wire p2_is_texsz = (p2_tab_ill[7:4] == ATG_UNIT_TEX) && (p2_tab_ill[9:8] == 2'd3);
		wire p2_is_texf  = p2_tab_ill[28] && (p2_tab_ill[9:8] == 2'd2);
		wire p2_tex_bad  = (p2_tab_ill[28] && (p2_tex_w1_bad || (p2_is_texf ? p2_samp_nz : p2_samp_idx_bad))) ||
			(p2_is_texsz && p2_texsz_w1_bad);
		wire p2_is_lsu = (p2_tab_ill[7:4] == ATG_UNIT_LSU);
		wire p2_is_lds = (p2_tab_ill[7:4] == ATG_UNIT_LDS);
		wire [7:0] p2_lsu_op = p2_tab_ill[15:8];
		wire p2_is_atomd64 = (p2_is_lsu && (p2_lsu_op == ATG_LSU_ATOMD64 || p2_lsu_op == ATG_LSU_ATOMD64_A64)) ||
			(p2_is_lds && (p2_lsu_op == ATG_LDS_ATOMD64));
		wire p2_is_a64 = p2_is_lsu && ((p2_lsu_op == ATG_LSU_ATOM64 || p2_lsu_op == ATG_LSU_ATOMD64_A64) ||
			((p2_lsu_op == ATG_LSU_LW || p2_lsu_op == ATG_LSU_LD64 || p2_lsu_op == ATG_LSU_SW || p2_lsu_op == ATG_LSU_SD64) && p2_w1_18_17_eq2));
		wire p2_is_fence = p2_is_lsu && (p2_lsu_op == ATG_LSU_FENCE);
		wire p2_lsu_bad = (p2_is_a64 && ((ADDR_W <= 32) || p2_src1_bad || p2_w1[3])) ||
			(p2_is_lsu && (p2_lsu_op == ATG_LSU_LD64) && p2_dst_bad_pair) ||
			(p2_is_lsu && (p2_lsu_op == ATG_LSU_SD64) && p2_src2_bad_pair) ||
			(p2_is_atomd64 && (p2_dst_bad_pair || p2_src2_bad_pair || (p2_tab_ill[21] && p2_src3_bad_pair))) ||
			(p2_is_fence && p2_w1_31_22_nz);
		wire p2_is_pk_int8 = (p2_tab_ill[7:4] == ATG_UNIT_PK) && (p2_lsu_op[7:4] == 4'd1);
		wire p2_is_pk_dot  = (p2_tab_ill[7:4] == ATG_UNIT_PK) && (p2_lsu_op == ATG_PK_DOT);
		wire p2_is_pk_extb = (p2_tab_ill[7:4] == ATG_UNIT_PK) && (p2_lsu_op == ATG_PK_SEXTB || p2_lsu_op == ATG_PK_ZEXTB);
		wire p2_pk_ext_bad = (p2_is_pk_int8 && (p2_w1_16_15_nz || p2_w1_14_8_nz)) ||
			(p2_is_pk_extb && p2_w1_5_4_nz) ||
			(p2_is_pk_dot && (p2_w1_16_15_nz || p2_w1_13_8_nz));
		wire p2_vmm_atom = (ENABLE_VULKAN_MEMORY_MODEL != 0) &&
			((p2_is_lsu && (p2_lsu_op == ATG_LSU_ATOM || p2_lsu_op == ATG_LSU_ATOM64 || p2_lsu_op == ATG_LSU_ATOMD64 || p2_lsu_op == ATG_LSU_ATOMD64_A64)) ||
			 (p2_is_lds && (p2_lsu_op == ATG_LDS_ATOM || p2_lsu_op == ATG_LDS_ATOMD64)));
		wire p2_vmm_lds_ok = (ENABLE_VULKAN_MEMORY_MODEL != 0) && p2_is_lds && (p2_lsu_op == ATG_LDS_LDS) && p2_w1_16_15_eq1;
		wire p2_vmm_sts_ok = (ENABLE_VULKAN_MEMORY_MODEL != 0) && p2_is_lds && (p2_lsu_op == ATG_LDS_STS) && p2_w1_16_15_eq2;
		wire p2_hsel_bad = (p2_tab_ill[7:4] != ATG_UNIT_PK) && p2_w1_16_15_nz &&
			!p2_vmm_atom && !p2_vmm_lds_ok && !p2_vmm_sts_ok;
		wire p2_is_flt = (p2_tab_ill[7:4] == ATG_UNIT_FPU) || (p2_tab_ill[7:4] == ATG_UNIT_XU) || (p2_tab_ill[7:4] == ATG_UNIT_PK);
		wire p2_fmu_bad  = ((p2_tab_ill[3:1] == FM_U) && p2_w1_31_14_nz) ||
			(!p2_tab_ill[28] && (p2_tab_ill[3:1] == 3'd0) && p2_w1_31_22_nz) ||
			(!p2_tab_ill[28] && !p2_is_texsz && (p2_tab_ill[3:1] != FM_U) && (
				p2_hsel_bad || p2_pk_ext_bad ||
				(!p2_is_flt && p2_w1_14_8_nz) ||
				(!p2_tab_ill[21] && p2_w1_7_6_nz)));
		wire p2_ill_nxt = p2_w0_11_bad || !p2_tab_ill[0] || (p2_tab_ill[25] && PACKED == 0) ||
			(p2_d_ms && MS4 == 0) || (p2_tab_ill[26] && SUBGROUP == 0) || (p2_tab_ill[27] && HAS_SA == 0) ||
			(p2_tab_ill[19] && p2_src1_bad) || (p2_tab_ill[20] && p2_src2_bad) || (p2_tab_ill[21] && !p2_d_tc_r && p2_src3_bad) ||
			(p2_tab_ill[23] && p2_pair_bad) || p2_d_cb || p2_d_db || p2_tex_bad || p2_lsu_bad || p2_fmu_bad;
		wire p2_tthree_nxt = p2_tab_ill[28] && p2_w0[30];

		wire [10:0] s0_ce_b;
		genvar gsce;
		for (gsce = 0; gsce < 4; gsce = gsce + 1) begin : g_s0ce_a
			assign s0_ce_b[gsce] = (!s0_valid_rep[gsce] || u_sk_in_rdy) && p2_valid;
		end
		for (gsce = 4; gsce < 8; gsce = gsce + 1) begin : g_s0ce_b
			assign s0_ce_b[gsce] = (!s0_valid_rep[gsce] || u_sk_in_rdy) && p2_valid_b;
		end
		for (gsce = 8; gsce < 11; gsce = gsce + 1) begin : g_s0ce_c
			assign s0_ce_b[gsce] = (!s0_valid_rep[gsce] || u_sk_in_rdy) && p2_valid_c;
		end

		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				p1_valid        <= 1'b0;
				p1_valid_b      <= 1'b0;
				p1_valid_rep    <= 30'd0;
				p1_tr_op        <= 29'd0;
				p1_tr_oi        <= 29'd0;
				p1_tr_fp        <= 29'd0;
				p1_tr_ot0       <= 29'd0;
				p1_tr_ot1       <= 29'd0;
				p1_tc_0         <= 29'd0;
				p1_tc_1         <= 29'd0;
				p1_tc_2         <= 29'd0;
				p1_tc_3         <= 29'd0;
				p1_warp         <= {WARP_W{1'b0}};
				p1_pc           <= 16'd0;
				p1_w0           <= 32'd0;
				p1_w1           <= 32'd0;
				p1_rs1_2        <= 7'd0;
				p1_imm_hi11     <= 11'd0;
				p1_oh_a         <= 9'd0;
				p1_oh_b         <= 9'd0;
				p1_oh_c         <= 9'd0;
				p1_is_u         <= 1'b0;
				p1_rs1_bad_t4   <= 1'b0;
				p1_rs1_bad_t3   <= 1'b0;
				p1_pair_bad     <= 1'b0;
				p1_src1_bad     <= 1'b0;
				p1_src2_bad     <= 1'b0;
				p1_src3_bad     <= 1'b0;
				p1_dst_bad_64   <= 1'b0;
				p1_dst_bad_63   <= 1'b0;
				p1_dst_bad_tex  <= 1'b0;
				p1_dst_bad_ge   <= 1'b0;
				p1_dst_bad_pair <= 1'b0;
				p1_src2_bad_pair <= 1'b0;
				p1_src3_bad_pair <= 1'b0;
				p1_rqs1         <= 1'b0;
				p1_rqs2         <= 1'b0;
				p1_rqs3         <= 1'b0;
				p1_rqs1_2       <= 1'b0;
				p1_w0_11_bad    <= 1'b0;
				p1_tex_w1_bad   <= 1'b0;
				p1_samp_idx_bad <= 1'b0;
				p1_samp_nz      <= 1'b0;
				p1_texsz_w1_bad <= 1'b0;
				p2_valid        <= 1'b0;
				p2_valid_b      <= 1'b0;
				p2_valid_c      <= 1'b0;
				p2_valid_rep    <= 19'd0;
				p2_warp         <= {WARP_W{1'b0}};
				p2_pc           <= 16'd0;
				p2_w0           <= 32'd0;
				p2_w1           <= 32'd0;
				p2_rs1_2        <= 7'd0;
				p2_is_u         <= 1'b0;
				p2_rs1_bad_t4   <= 1'b0;
				p2_rs1_bad_t3   <= 1'b0;
				p2_pair_bad     <= 1'b0;
				p2_src1_bad     <= 1'b0;
				p2_src2_bad     <= 1'b0;
				p2_src3_bad     <= 1'b0;
				p2_dst_bad_64   <= 1'b0;
				p2_dst_bad_63   <= 1'b0;
				p2_dst_bad_tex  <= 1'b0;
				p2_dst_bad_ge   <= 1'b0;
				p2_dst_bad_pair <= 1'b0;
				p2_src2_bad_pair <= 1'b0;
				p2_src3_bad_pair <= 1'b0;
				p2_rqs1         <= 1'b0;
				p2_rqs2         <= 1'b0;
				p2_rqs3         <= 1'b0;
				p2_rqs1_2       <= 1'b0;
				p2_w0_11_bad    <= 1'b0;
				p2_tex_w1_bad   <= 1'b0;
				p2_samp_idx_bad <= 1'b0;
				p2_samp_nz      <= 1'b0;
				p2_texsz_w1_bad <= 1'b0;
				p2_tab          <= 29'd0;
				p2_tab_ill      <= 29'd0;
				p2_d_db_63_r    <= 1'b0;
				p2_d_tc_r       <= 1'b0;
				p2_d_t4_r       <= 1'b0;
				p2_d_ms_a_r     <= 1'b0;
				p2_d_ms_b_r     <= 1'b0;
				p2_w1_31_14_nz  <= 1'b0;
				p2_w1_31_22_nz  <= 1'b0;
				p2_w1_16_15_nz  <= 1'b0;
				p2_w1_16_15_eq1 <= 1'b0;
				p2_w1_16_15_eq2 <= 1'b0;
				p2_w1_14_8_nz   <= 1'b0;
				p2_w1_13_8_nz   <= 1'b0;
				p2_w1_7_6_nz    <= 1'b0;
				p2_w1_5_4_nz    <= 1'b0;
				p2_w1_18_17_eq2 <= 1'b0;
				p2_imm_isb      <= 32'd0;
				p2_fmt          <= 3'd0;
				s0_valid        <= 1'b0;
				s0_valid_rep    <= 14'd0;
				s0_warp         <= {WARP_W{1'b0}};
				s0_pc           <= 16'd0;
				s0_w0           <= 25'd0;
				s0_w1           <= 32'd0;
				s0_tab          <= 29'd0;
				s0_rs1_2        <= 7'd0;
				s0_imm_isb      <= 32'd0;
				s0_not_fmu_r    <= 3'd0;
				s0_tthree_r     <= 1'b0;
				s0_dst_bad_63_r <= 1'b0;
				s0_rqs1_r       <= 1'b0;
				s0_rqs2_r       <= 1'b0;
				s0_rqs3_r       <= 1'b0;
				s0_rqs1_2_r     <= 1'b0;
				s0_fmt_lo_r     <= 3'd0;
				s0_fmt_hi_r     <= 3'd0;
				s0_tex_lo_r     <= 1'b0;
				s0_tex_ctl_r    <= 1'b0;
				s0_ill_rep      <= {U_SL{1'b0}};
			end else begin
				if (p1_adv_r0) begin
					p1_valid          <= p0_valid;
					p1_valid_rep[8:0] <= {9{p0_valid}};
				end
				if (p1_adv_r1) begin
					p1_valid_b          <= p0_v_fp;
					p1_valid_rep[18:9]  <= {10{p0_v_fp}};
				end
				if (p1_adv_r2)
					p1_valid_rep[29:19] <= {11{p0_v_ot0}};

				if (p1_ce_b[0])  p1_pc           <= p0_pc;
				if (p1_ce_b[1])  p1_imm_hi11     <= p0_imm_hi11_w;
				if (p1_ce_b[2])  p1_tr_op[14:0]  <= tr_op_w[14:0];
				if (p1_ce_b[3])  p1_tr_op[28:15] <= tr_op_w[28:15];
				if (p1_ce_b[4])  p1_tr_oi[14:0]  <= tr_oi_w[14:0];
				if (p1_ce_b[5])  p1_tr_oi[28:15] <= tr_oi_w[28:15];
				if (p1_ce_b[6])  p1_tr_fp[14:0]  <= tr_fp_w[14:0];
				if (p1_ce_b[7])  p1_tr_fp[28:15] <= tr_fp_w[28:15];
				if (p1_ce_b[8])  p1_tr_ot0[14:0] <= tr_ot0_w[14:0];
				if (p1_ce_b[9])  p1_tr_ot0[28:15]<= tr_ot0_w[28:15];
				if (p1_ce_b[10]) p1_tr_ot1[14:0] <= tr_ot1_w[14:0];
				if (p1_ce_b[11]) p1_tr_ot1[28:15]<= tr_ot1_w[28:15];
				if (p1_ce_b[12]) p1_tc_0[14:0]   <= tc_0_w[14:0];
				if (p1_ce_b[13]) p1_tc_0[28:15]  <= tc_0_w[28:15];
				if (p1_ce_b[14]) p1_tc_1[14:0]   <= tc_1_w[14:0];
				if (p1_ce_b[15]) p1_tc_1[28:15]  <= tc_1_w[28:15];
				if (p1_ce_b[16]) p1_tc_2[14:0]   <= tc_2_w[14:0];
				if (p1_ce_b[17]) p1_tc_2[28:15]  <= tc_2_w[28:15];
				if (p1_ce_b[18]) p1_tc_3[14:0]   <= tc_3_w[14:0];
				if (p1_ce_b[19]) p1_tc_3[28:15]  <= tc_3_w[28:15];
				if (p1_ce_b[20]) p1_w0[22:7]     <= p0_w0[22:7];
				if (p1_ce_b[21]) begin
					p1_w0[31:23] <= p0_w0[31:23];
					p1_w0[6:0]   <= p0_w0[6:0];
					p1_is_u      <= (p0_w0[6:0] == 7'b0110111);
				end
				if (p1_ce_b[22]) p1_w1[15:0]  <= p0_w1[15:0];
				if (p1_ce_b[23]) p1_w1[31:16] <= p0_w1[31:16];
				if (p1_ce_b[24]) begin
					p1_warp   <= p0_warp;
					p1_rs1_2  <= p0_rs1_2;
					p1_rqs1   <= p0_rqs1;
					p1_rqs2   <= p0_rqs2;
					p1_rqs3   <= p0_rqs3;
					p1_rqs1_2 <= p0_rqs1_2;
				end
				if (p1_ce_b[25]) begin
					p1_rs1_bad_t4  <= p0_rs1_bad_t4;
					p1_rs1_bad_t3  <= p0_rs1_bad_t3;
					p1_pair_bad    <= p0_pair_bad;
					p1_src1_bad    <= p0_src1_bad;
					p1_src2_bad    <= p0_src2_bad;
					p1_src3_bad    <= p0_src3_bad;
					p1_dst_bad_64  <= p0_dst_bad_64;
					p1_dst_bad_63  <= p0_dst_bad_63;
					p1_dst_bad_tex <= p0_dst_bad_tex;
				end
				if (p1_ce_b[29]) begin
					p1_dst_bad_ge    <= p0_dst_bad_ge;
					p1_dst_bad_pair  <= p0_dst_bad_pair;
					p1_src2_bad_pair <= p0_src2_bad_pair;
					p1_src3_bad_pair <= p0_src3_bad_pair;
					p1_w0_11_bad     <= p0_w0_11_bad;
					p1_tex_w1_bad    <= p0_tex_w1_bad;
					p1_samp_idx_bad  <= p0_samp_idx_bad;
					p1_samp_nz       <= p0_samp_nz;
					p1_texsz_w1_bad  <= p0_texsz_w1_bad;
				end
				if (p1_ce_b[26]) p1_oh_a <= p0_oh_w;
				if (p1_ce_b[27]) p1_oh_b <= p0_oh_w;
				if (p1_ce_b[28]) p1_oh_c <= p0_oh_w;

				if (p2_adv_a) begin
					p2_valid          <= p1_valid;
					p2_valid_rep[6:0] <= {7{p1_valid}};
				end
				if (p2_adv_b) begin
					p2_valid_b          <= p1_valid_b;
					p2_valid_rep[12:7]  <= {6{p1_valid_b}};
				end
				if (p2_adv_c) begin
					p2_valid_c           <= p1_valid_b;
					p2_valid_rep[18:13]  <= {6{p1_valid_b}};
				end
				if (p2_ce_b[0])  p2_pc             <= p1_pc;
				if (p2_ce_b[1])  p2_tab[14:0]      <= p1_tab_lo;
				if (p2_ce_b[2])  p2_tab[28:15]     <= p1_tab_hi;
				if (p2_ce_b[3])  p2_tab_ill[14:0]  <= p1_tab_lo;
				if (p2_ce_b[4])  p2_tab_ill[28:15] <= p1_tab_hi;
				if (p2_ce_b[5])  p2_w0[22:7]       <= p1_w0[22:7];
				if (p2_ce_b[6])  p2_w0[31:23]      <= p1_w0[31:23];
				if (p2_ce_b[7])  p2_w1[15:0]       <= p1_w1[15:0];
				if (p2_ce_b[8])  p2_w1[31:16]      <= p1_w1[31:16];
				if (p2_ce_b[9])  p2_imm_isb[15:0]  <= p1_imm_isb[15:0];
				if (p2_ce_b[10]) p2_imm_isb[31:16] <= p1_imm_isb[31:16];
				if (p2_ce_b[11]) begin
					p2_warp   <= p1_warp;
					p2_rs1_2  <= p1_rs1_2;
					p2_is_u   <= p1_is_u;
					p2_fmt    <= p1_fmt;
				end
				if (p2_ce_b[13]) begin
					p2_rqs1     <= p1_rqs1;
					p2_rqs2     <= p1_rqs2;
					p2_rqs3     <= p1_rqs3;
					p2_rqs1_2   <= p1_rqs1_2;
					p2_d_ms_a_r <= p1_d_ms_a_w;
					p2_d_ms_b_r <= p1_d_ms_b_w;
				end
				if (p2_ce_b[12]) begin
					p2_rs1_bad_t4  <= p1_rs1_bad_t4;
					p2_rs1_bad_t3  <= p1_rs1_bad_t3;
					p2_pair_bad    <= p1_pair_bad;
					p2_src1_bad    <= p1_src1_bad;
					p2_src2_bad    <= p1_src2_bad;
					p2_src3_bad    <= p1_src3_bad;
					p2_dst_bad_64  <= p1_dst_bad_64;
					p2_dst_bad_63  <= p1_dst_bad_63;
					p2_dst_bad_tex <= p1_dst_bad_tex;
					p2_dst_bad_ge  <= p1_dst_bad_ge;
				end
				if (p2_ce_b[14]) begin
					p2_dst_bad_pair  <= p1_dst_bad_pair;
					p2_src2_bad_pair <= p1_src2_bad_pair;
					p2_src3_bad_pair <= p1_src3_bad_pair;
					p2_w0_11_bad     <= p1_w0_11_bad;
					p2_tex_w1_bad    <= p1_tex_w1_bad;
					p2_samp_idx_bad  <= p1_samp_idx_bad;
					p2_samp_nz       <= p1_samp_nz;
					p2_texsz_w1_bad  <= p1_texsz_w1_bad;
					p2_d_db_63_r     <= p1_d_db_63_w;
					p2_d_tc_r        <= p1_d_tc_w;
					p2_d_t4_r        <= p1_d_t4_w;
				end
				if (p2_ce_b[15]) begin
					p2_w1_31_14_nz  <= (p1_w1[31:14] != 18'd0);
					p2_w1_31_22_nz  <= (p1_w1[31:22] != 10'd0);
					p2_w1_16_15_nz  <= (p1_w1[16:15] != 2'd0);
					p2_w1_16_15_eq1 <= (p1_w1[16:15] == 2'd1);
					p2_w1_16_15_eq2 <= (p1_w1[16:15] == 2'd2);
					p2_w1_14_8_nz   <= (p1_w1[14:8]  != 7'd0);
					p2_w1_13_8_nz   <= (p1_w1[13:8]  != 6'd0);
					p2_w1_7_6_nz    <= (p1_w1[7:6]   != 2'd0);
					p2_w1_5_4_nz    <= (p1_w1[5:4]   != 2'd0);
					p2_w1_18_17_eq2 <= (p1_w1[18:17] == 2'd2);
				end

				if (s0_adv)      s0_valid           <= p2_valid;
				if (s0_adv_p2a)  s0_valid_rep[3:0]  <= {4{p2_valid}};
				if (s0_adv_p2b)  s0_valid_rep[7:4]  <= {4{p2_valid_b}};
				if (s0_adv_p2c)  s0_valid_rep[13:8] <= {6{p2_valid_c}};
				if (s0_ce_b[0]) begin
					s0_warp      <= p2_warp;
					s0_rs1_2     <= p2_rs1_2;
					s0_not_fmu_r <= {3{!p2_is_u}};
					s0_fmt_lo_r  <= p2_fmt;
				end
				if (s0_ce_b[1]) s0_pc       <= p2_pc;
				if (s0_ce_b[2]) s0_w0[22:7] <= p2_w0[22:7];
				if (s0_ce_b[3]) begin
					s0_w0[31:23]    <= p2_w0[31:23];
					s0_dst_bad_63_r <= p2_dst_bad_63;
					s0_rqs1_r       <= p2_rqs1;
					s0_rqs2_r       <= p2_rqs2;
					s0_rqs3_r       <= p2_rqs3;
					s0_rqs1_2_r     <= p2_rqs1_2;
					s0_tex_ctl_r    <= p2_tab[28];
				end
				if (s0_ce_b[4]) s0_w1[14:0]  <= p2_w1[14:0];
				if (s0_ce_b[5]) s0_w1[31:15] <= p2_w1[31:15];
				if (s0_ce_b[6]) begin
					s0_tab[14:0] <= {p2_tab[14:4], 4'd0};
					s0_tthree_r  <= p2_tthree_nxt;
					s0_fmt_hi_r  <= p2_fmt;
				end
				if (s0_ce_b[7]) begin
					s0_tab[28:15] <= p2_tab[28:15];
					s0_tex_lo_r   <= p2_tab[28];
				end
				if (s0_ce_b[8])  s0_imm_isb[15:0]  <= p2_imm_isb[15:0];
				if (s0_ce_b[9])  s0_imm_isb[31:16] <= p2_imm_isb[31:16];
				if (s0_ce_b[10]) s0_ill_rep <= {U_SL{p2_ill_nxt}};
			end
		end

		am_skid #(.WIDTH(WARP_W + 16 + UOP_W), .RST_DATA(0)) u_uop_sk (
			.clk(clk), .rst_n(rst_n),
			.in_valid(s0_valid), .in_ready(u_sk_in_rdy), .in_data({s0_warp, s0_pc, uop}),
			.out_valid(u_valid_pipe), .out_ready(u_ready), .out_data({u_warp_pipe, u_pc_pipe, u_uop_pipe})
		);
		assign busy_pipe = p0_valid || p1_valid || p2_valid || s0_valid || u_valid_pipe;

		assign tr = 29'd0;
		assign tc = 29'd0;
		assign d_tab_out = 29'd0;
		wire unused_pt2 = &{1'b0, d_opc_tab_c, d_opc_tab_r, d_f3_t0, d_f3_t1, d_f3_c0, d_f3_c2,
			d_f7_t0, d_f7_t1, d_f7_t2, d_f7_c0, d_rd, d_imm_a_w, d_hi, d_rs1_2, d_rqs1, d_rqs2, d_rqs3, d_rqs1_2,
			d_dst_bad_64, d_dst_bad_63, d_dst_bad_tex, d_dst_bad_ge, d_src1_bad, d_src2_bad, d_src3_bad,
			d_pair_bad, d_rs1_bad_t3, d_rs1_bad_t4, d_w0_11_bad, d_is_b, d_is_s, d_is_u, r2_co_unused, p0_r2_co_unused,
			im_co_unused, u_valid_comb, u_warp_comb, u_pc_comb, u_uop_comb, s0_tab[3:0],
			p1_w0[6:0], p2_w0[6:0], p1_tab_w, p2_tab[3:0],
			p0_ot0_opc[6], p0_ot0b_opc[6], p0_ot1_opc[6], p0_rdy_op_un, p0_rdy_oi_un,
			p0_rdy_fp_un, p0_rdy_ot0_un, p0_rdy_ot0b_un, p0_rdy_ot1_un, p0_rdy_c0_un, p0_rdy_c1_un, p0_rdy_c2_un, p0_rdy_c3_un,
			p0_rdy_c2a_un, p0_rdy_c2b_un, p0_rdy_c2c_un, p0_v_c2a_un, p0_v_c2b_un, p0_v_c2c_un,
			p1_oh_c[2:0], p2_tab_ill[24], p2_tab_ill[18:16],
			tr_ot0_lo_un, tr_ot0_hi_un, p0_v_ot0b};
	end else begin : g_comb_tab
		assign u_sk_in_rdy  = 1'b1;
		assign u_valid_pipe = 1'b0;
		assign busy_pipe    = 1'b0;
		assign u_warp_pipe  = {WARP_W{1'b0}};
		assign u_pc_pipe    = 16'd0;
		assign u_uop_pipe   = {UOP_W{1'b0}};
		wire custom_lo = d_opc_ctl == 7'b0001011 || d_opc_ctl == 7'b0101011 || d_opc_ctl == 7'b1011011 ||
			d_opc_ctl == 7'b1111011;
		wire custom_hi = d_opc_ctl == 7'b0001011 || d_opc_ctl == 7'b0101011 || d_opc_ctl == 7'b1011011 ||
			d_opc_ctl == 7'b1111011;
		atg_su_dec_tab #(
			.OTHER_ONLY(0),
			.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT),
			.ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
			.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL)
		) tab (
			.opc(d_opc_tab_r), .f3(d_f3), .f7(d_f7), .rs2f(d_rs2f), .sub(d_sub), .fmt2(d_w0[26:25]),
			.def(tr[0]), .fmt(tr[3:1]), .unit(tr[7:4]), .op(tr[15:8]), .cls(tr[18:16]),
			.use1(tr[19]), .use2(tr[20]), .use3(tr[21]), .wrd(tr[22]), .pair(tr[23]),
			.side(tr[24]), .need_pk(tr[25]), .need_sg(tr[26]), .need_sa(tr[27]), .tex(tr[28])
		);
		atg_su_dec_tabc #(
			.GHCI_MINOR(GHCI_MINOR),
			.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT),
			.ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
			.ENABLE_SHADER_INT8(ENABLE_SHADER_INT8),
			.ENABLE_INT64_ATOMIC(ENABLE_INT64_ATOMIC),
			.ENABLE_INT_DOT_PRODUCT(ENABLE_INT_DOT_PRODUCT),
			.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL)
		) tabc (
			.opc(d_opc_tab_c), .f3(d_f3), .f7(d_f7), .rs2f(d_rs2f), .sub(d_sub), .fmt2(d_w0[26:25]),
			.def(tc[0]), .fmt(tc[3:1]), .unit(tc[7:4]), .op(tc[15:8]), .cls(tc[18:16]),
			.use1(tc[19]), .use2(tc[20]), .use3(tc[21]), .wrd(tc[22]), .pair(tc[23]),
			.side(tc[24]), .need_pk(tc[25]), .need_sg(tc[26]), .need_sa(tc[27]), .tex(tc[28])
		);
		wire [28:0] d_tab_comb = {custom_hi ? tc[28:15] : tr[28:15], custom_lo ? tc[14:0] : tr[14:0]};
		wire [2:0] d_fmt = d_tab_comb[3:1];
		assign d_tab_out = d_tab_comb;
		assign d_ready = u_adv;
		wire [31:0] d_imm_a_comb = (d_fmt == FM_S) ? d_lo_s : (d_fmt == FM_B) ? d_lo_b : d_lo_i;
		am_add #(.W(32)) u_imm (.a(d_imm_a_comb), .b(d_hi), .ci(1'b0), .s(d_imm_isb), .co(im_co_unused));
		always @(posedge clk) begin
			s0_valid <= 1'b0;
			s0_warp <= {WARP_W{1'b0}};
			s0_pc <= 16'd0;
			s0_w0 <= 25'd0;
			s0_w1 <= 32'd0;
			s0_tab <= 29'd0;
			s0_rs1_2 <= 7'd0;
			s0_imm_isb <= 32'd0;
			s0_not_fmu_r <= 3'd0;
			s0_tthree_r <= 1'b0;
			s0_dst_bad_63_r <= 1'b0;
			s0_rqs1_r <= 1'b0;
			s0_rqs2_r <= 1'b0;
			s0_rqs3_r <= 1'b0;
			s0_rqs1_2_r <= 1'b0;
			s0_fmt_lo_r <= 3'd0;
			s0_fmt_hi_r <= 3'd0;
			s0_tex_lo_r <= 1'b0;
			s0_tex_ctl_r <= 1'b0;
			s0_ill_rep <= {U_SL{1'b0}};
		end
		wire unused_comb_tab = &{1'b0, d_imm_a_w, d_rs1_bad_t4, d_rs1_bad_t3, d_pair_bad, d_is_u, d_rd, d_rs1_2};
	end
	endgenerate

	wire [31:0] w0 = (PIPE_TAB != 0) ? {s0_w0, 7'd0} : d_w0;
	wire [31:0] w1 = (PIPE_TAB != 0) ? s0_w1 : d_w1;
	wire [28:0] tab_out = (PIPE_TAB != 0) ? s0_tab : d_tab_out;
	wire [6:0] rs1_2 = (PIPE_TAB != 0) ? s0_rs1_2 : d_rs1_2;
	wire [31:0] imm_isb = (PIPE_TAB != 0) ? s0_imm_isb : d_imm_isb;

	wire [2:0] f3 = w0[14:12];
	wire [6:0] f7 = w0[31:25];
	wire [4:0] sub = w1[21:17];
	wire [6:0] rd = {w1[1:0], w0[11:7]};
	wire [6:0] rs1 = {w1[3:2], w0[19:15]};
	wire [6:0] rs2 = {w1[5:4], w0[24:20]};
	wire [6:0] rs3f = {w1[7:6], w0[31:27]};
	wire [31:0] imm_u = {w0[31:12], w1[13:2]};

	wire def, use1, use2, use3, wrd, pair, side, need_pk, need_sg, need_sa, tex;
	wire [2:0] fmt, cls;
	wire [3:0] unit;
	wire [7:0] op;
	assign {tex, need_sa, need_sg, need_pk, side, pair, wrd, use3, use2, use1, cls, op, unit,
		fmt, def} = tab_out;

	wire rqs1_w   = (PIPE_TAB != 0) ? s0_rqs1_r   : d_rqs1;
	wire rqs2_w   = (PIPE_TAB != 0) ? s0_rqs2_r   : d_rqs2;
	wire rqs3f_w  = (PIPE_TAB != 0) ? s0_rqs3_r   : d_rqs3;
	wire rqs1_2_w = (PIPE_TAB != 0) ? s0_rqs1_2_r : d_rqs1_2;
	wire dst_bad_63 = (PIPE_TAB != 0) ? s0_dst_bad_63_r : d_dst_bad_63;

	/* A texture .c or .3 form reads rs1+2 (Dref or the third coordinate) as
	 * its rs3; .3 with .c also rs1+3 (Dref). */
	wire tthree = (PIPE_TAB != 0) ? s0_tthree_r : (tex && f7[5]);
	wire tex_ctl = (PIPE_TAB != 0) ? s0_tex_ctl_r : tex;
	wire tcmp = tex_ctl && (op[ATG_TEX_CFORM] || tthree);
	wire [6:0] rs3 = tcmp ? rs1_2 : rs3f;
	/* A texture R form's texel offsets: word1 [25:22], [29:26], [13:10]. */
	wire [31:0] imm_t = {20'd0, w1[13:10], w1[29:26], w1[25:22]};
	wire is_d64_rd = ((unit == ATG_UNIT_LSU) && (op == ATG_LSU_LD64 || op == ATG_LSU_ATOMD64 || op == ATG_LSU_ATOMD64_A64)) ||
		((unit == ATG_UNIT_LDS) && (op == ATG_LDS_ATOMD64));
	wire [2:0] ndst = !wrd ? 3'd0 : tex_ctl ? 3'd4 : is_d64_rd ? 3'd2 : 3'd1;
	wire ill;
	if (PIPE_TAB == 0) begin : g_ill_comb
		wire t4 = tthree && op[ATG_TEX_CFORM];
		wire cmp_bad = tcmp && (t4 ? d_rs1_bad_t4 : d_rs1_bad_t3);
		wire pair_bad = pair && d_pair_bad;
		wire is_lsu = (unit == ATG_UNIT_LSU);
		wire is_lds = (unit == ATG_UNIT_LDS);
		wire is_ld64 = is_lsu && (op == ATG_LSU_LD64);
		wire is_sd64 = is_lsu && (op == ATG_LSU_SD64);
		wire is_atomd64 = (is_lsu && (op == ATG_LSU_ATOMD64 || op == ATG_LSU_ATOMD64_A64)) ||
			(is_lds && (op == ATG_LDS_ATOMD64));
		wire is_a64 = is_lsu && ((op == ATG_LSU_ATOM64 || op == ATG_LSU_ATOMD64_A64) ||
			((op == ATG_LSU_LW || is_ld64 || op == ATG_LSU_SW || is_sd64) && (sub[1:0] == 2'd2)));
		wire is_fence = is_lsu && (op == ATG_LSU_FENCE);
		wire d_dst_bad_pair  = d_nr_m1_bo || (d_rd >= d_nr_m1_s) || (d_rd >= 7'd62);
		wire d_src2_bad_pair = d_rs2[6] || d_nr_m1_bo || (d_rs2 >= d_nr_m1_s) || (d_rs2 >= 7'd62);
		wire d_src3_bad_pair = d_rs3f[6] || d_nr_m1_bo || (d_rs3f >= d_nr_m1_s) || (d_rs3f >= 7'd62);
		wire lsu_bad = (is_a64 && ((ADDR_W <= 32) || d_rs1[6])) || (is_sd64 && d_src2_bad_pair) ||
			(is_atomd64 && (d_dst_bad_pair || d_src2_bad_pair || (use3 && d_src3_bad_pair))) ||
			(is_fence && (w1[31:22] != 10'd0));
		wire dst_bad = wrd && (d_dst_bad_64 ||
			(d_dst_bad_63 ? (HAS_SA == 0 || cls != ATG_CLS_A || tex || is_ld64 || is_atomd64) :
			(tex ? d_dst_bad_tex : ((is_ld64 || is_atomd64) ? d_dst_bad_pair : d_dst_bad_ge))));
		wire need_ms = unit == ATG_UNIT_TEX && op[1:0] == 2'd3 && op[6] && op[3];
		wire [5:0] tex_field  = {w1[15:14], w1[20:17]};
		wire [5:0] samp_field = {w1[30], w1[16], w1[9:6]};
		wire [6:0] d_nr_tcap = (d_nr_clamped < 7'd63) ? d_nr_clamped : 7'd63;
		wire tex_idx_bad  = w1[21] && ({1'b0, tex_field}  >= d_nr_tcap);
		wire samp_idx_bad = w1[21] && ({1'b0, samp_field} >= d_nr_tcap);
		wire is_texf      = tex && (op[1:0] == 2'd2);
		wire is_texsz     = (unit == ATG_UNIT_TEX) && (op[1:0] == 2'd3);
		wire tex_bad      = (tex && (w1[31] || tex_idx_bad || (is_texf ? (samp_field != 6'd0) : samp_idx_bad))) ||
			(is_texsz && ((w1[31:22] != 10'd0) || w1[16] || (w1[9:6] != 4'd0) || tex_idx_bad));
		wire is_pk_int8 = (unit == ATG_UNIT_PK) && (op >= 8'd16) && (op <= 8'd31);
		wire is_pk_dot  = (unit == ATG_UNIT_PK) && (op == ATG_PK_DOT);
		wire is_pk_extb = (unit == ATG_UNIT_PK) && (op == ATG_PK_SEXTB || op == ATG_PK_ZEXTB);
		wire pk_ext_bad = (is_pk_int8 && (w1[16:8] != 9'd0)) ||
			(is_pk_extb && (w1[5:4] != 2'd0)) ||
			(is_pk_dot && ((w1[16:15] != 2'd0) || (w1[13:8] != 6'd0)));
		wire vmm_atom = (ENABLE_VULKAN_MEMORY_MODEL != 0) &&
			((is_lsu && (op == ATG_LSU_ATOM || op == ATG_LSU_ATOM64 || op == ATG_LSU_ATOMD64 || op == ATG_LSU_ATOMD64_A64)) ||
			 (is_lds && (op == ATG_LDS_ATOM || op == ATG_LDS_ATOMD64)));
		wire vmm_lds_ok = (ENABLE_VULKAN_MEMORY_MODEL != 0) && is_lds && (op == ATG_LDS_LDS) && (w1[16:15] == 2'd1);
		wire vmm_sts_ok = (ENABLE_VULKAN_MEMORY_MODEL != 0) && is_lds && (op == ATG_LDS_STS) && (w1[16:15] == 2'd2);
		wire hsel_bad = (unit != ATG_UNIT_PK) && (w1[16:15] != 2'd0) && !vmm_atom && !vmm_lds_ok && !vmm_sts_ok;
		wire d_is_flt = (unit == ATG_UNIT_FPU) || (unit == ATG_UNIT_XU) || (unit == ATG_UNIT_PK);
		assign ill = d_w0_11_bad || !def || (need_pk && PACKED == 0) || (need_ms && MS4 == 0) ||
			(need_sg && SUBGROUP == 0) || (need_sa && HAS_SA == 0) ||
			(use1 && d_src1_bad) || (use2 && d_src2_bad) || (use3 && !tcmp && d_src3_bad) ||
			pair_bad || cmp_bad || dst_bad || tex_bad || lsu_bad || ((fmt == FM_U) && (w1[31:14] != 18'd0)) ||
			(!tex && (fmt == 3'd0) && (w1[31:22] != 10'd0)) ||
			(!tex && !is_texsz && (fmt != FM_U) && (
				hsel_bad || pk_ext_bad ||
				(!d_is_flt && (w1[14:8] != 7'd0)) ||
				(!use3 && (w1[7:6] != 2'd0))));
	end else begin : g_ill_pipe
		assign ill = s0_ill_rep[0];
	end
	wire rqs = (use1 && rqs1_w) || (use2 && rqs2_w) || (use3 && (tcmp ? rqs1_2_w : rqs3f_w));
	wire rqd = wrd && dst_bad_63;

	wire [2:0] fmt_lo_0 = ((PIPE_TAB != 0) ? s0_fmt_lo_r : fmt) & {3{en_post_dec[2]}};
	wire [2:0] fmt_lo_1 = ((PIPE_TAB != 0) ? s0_fmt_lo_r : fmt) & {3{en_post_dec[3]}};
	wire [2:0] fmt_hi_0 = ((PIPE_TAB != 0) ? s0_fmt_hi_r : fmt) & {3{en_post_dec[4]}};
	wire [2:0] fmt_hi_1 = ((PIPE_TAB != 0) ? s0_fmt_hi_r : fmt) & {3{en_post_dec[5]}};
	wire tex_lo = (PIPE_TAB != 0) ? s0_tex_lo_r : tex;
	wire not_fmu_0 = (PIPE_TAB != 0) ? s0_not_fmu_r[0] : (fmt != FM_U);
	wire not_fmu_1 = (PIPE_TAB != 0) ? s0_not_fmu_r[1] : (fmt != FM_U);
	wire not_fmu_2 = (PIPE_TAB != 0) ? s0_not_fmu_r[2] : (fmt != FM_U);
	reg [31:0] imm;
	always @(*) begin
		case (fmt_lo_0)
		FM_I, FM_S, FM_B: imm[7:0] = imm_isb[7:0];
		FM_U: imm[7:0] = imm_u[7:0];
		default: imm[7:0] = tex_lo ? imm_t[7:0] : 8'd0;
		endcase
		case (fmt_lo_1)
		FM_I, FM_S, FM_B: imm[15:8] = imm_isb[15:8];
		FM_U: imm[15:8] = imm_u[15:8];
		default: imm[15:8] = tex_lo ? imm_t[15:8] : 8'd0;
		endcase
		case (fmt_hi_0)
		FM_I, FM_S, FM_B: imm[23:16] = imm_isb[23:16];
		FM_U: imm[23:16] = imm_u[23:16];
		default: imm[23:16] = 8'd0;
		endcase
		case (fmt_hi_1)
		FM_I, FM_S, FM_B: imm[31:24] = imm_isb[31:24];
		FM_U: imm[31:24] = imm_u[31:24];
		default: imm[31:24] = 8'd0;
		endcase
	end

	reg [UOP_W-1:0] uop_raw;
	always @(*) begin
		uop_raw = {UOP_W{1'b0}};
		uop_raw[ATG_UOP_UNIT +: 4] = unit;
		uop_raw[ATG_UOP_OP +: 8] = op;
		uop_raw[ATG_UOP_RD +: 7] = rd;
		uop_raw[ATG_UOP_IMM +: 32] = imm;
		uop_raw[ATG_UOP_CLS +: 3] = cls;
		uop_raw[ATG_UOP_NDST +: 3] = ndst;
		uop_raw[ATG_UOP_USE1] = use1;
		uop_raw[ATG_UOP_USE2] = use2;
		uop_raw[ATG_UOP_USE3] = use3;
		uop_raw[ATG_UOP_WRD] = wrd;
		uop_raw[ATG_UOP_PAIR] = pair;
		uop_raw[ATG_UOP_RQS] = rqs;
		uop_raw[ATG_UOP_RQD] = rqd;
		uop_raw[ATG_UOP_SIDE] = side;
		if (not_fmu_0) begin
			uop_raw[ATG_UOP_RS1 +: 7] = rs1;
			uop_raw[ATG_UOP_RS2 +: 7] = rs2;
		end
		if (not_fmu_1) begin
			uop_raw[ATG_UOP_RS3 +: 7] = rs3;
			uop_raw[ATG_UOP_MOD +: 7] = w1[14:8];
		end
		if (not_fmu_2) begin
			uop_raw[ATG_UOP_HSEL +: 2] = w1[16:15];
			uop_raw[ATG_UOP_SUB +: 5] = sub;
			uop_raw[ATG_UOP_RM +: 3] = f3;
			uop_raw[ATG_UOP_SAMP_SLOT +: 6] = tex_ctl ? {w1[30], w1[16], w1[9:6]} : 6'd0;
			uop_raw[ATG_UOP_TEX_HI +: 2] = (unit == ATG_UNIT_TEX) ? w1[15:14] : 2'd0;
			uop_raw[ATG_UOP_THREE] = tthree;
		end
	end

	localparam [UOP_W-1:0] ILL_VEC = ({{(UOP_W-1){1'b0}}, 1'b1} << ATG_UOP_ILL);
	genvar gus;
	generate
		for (gus = 0; gus < U_SL; gus = gus + 1) begin : g_uop_sl
			localparam SL_B = gus * 16;
			localparam SL_W = (SL_B + 16 <= UOP_W) ? 16 : (UOP_W - SL_B);
			wire ill_sl = (PIPE_TAB != 0) ? s0_ill_rep[gus] : ill;
			assign uop[SL_B +: SL_W] = ill_sl ? ILL_VEC[SL_B +: SL_W] : uop_raw[SL_B +: SL_W];
			if (PIPE_TAB == 0) begin : g_uop_comb_r
				wire u_ce_sl = u_adv && d_valid;
				reg [SL_W-1:0] u_uop_sl_r;
				always @(posedge clk or posedge rst_p) begin
					if (rst_p)
						u_uop_sl_r <= {SL_W{1'b0}};
					else if (u_ce_sl)
						u_uop_sl_r <= uop[SL_B +: SL_W];
				end
				assign u_uop_comb[SL_B +: SL_W] = u_uop_sl_r;
			end
		end
	endgenerate

	if (PIPE_TAB == 0) begin : g_hdr_comb
		(* keep = "true" *) wire u_ce_hdr = u_adv && d_valid;
		reg u_valid_reg;
		reg [WARP_W-1:0] u_warp_reg;
		reg [15:0] u_pc_reg;
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				u_valid_reg <= 1'b0;
				u_warp_reg <= {WARP_W{1'b0}};
				u_pc_reg <= 16'd0;
			end else begin
				if (u_adv)
					u_valid_reg <= d_valid;
				if (u_ce_hdr) begin
					u_warp_reg <= d_warp;
					u_pc_reg <= d_pc;
				end
			end
		end
		assign u_valid_comb = u_valid_reg;
		assign u_warp_comb  = u_warp_reg;
		assign u_pc_comb    = u_pc_reg;
	end else begin : g_hdr_pipe_unused
		assign u_valid_comb = 1'b0;
		assign u_warp_comb  = {WARP_W{1'b0}};
		assign u_pc_comb    = 16'd0;
		assign u_uop_comb   = {UOP_W{1'b0}};
	end

	wire unused_ok = &{1'b0, r2_co_unused, im_co_unused, f7[6], f7[4:0], en_post_dec0, en_post_dec1, en_post_dec,
		d_f3_t1, d_f3_c0, d_f3_c1, d_f3_c2, d_f3_c3, d_f7_t1, d_f7_t2, d_f7_t3, d_f7_c0, d_f7_c1,
		d_sub, d_f7, tr, tc, u_adv, w0[6:0], w1[31], s0_valid, s0_warp, s0_pc, u_sk_in_rdy,
		def, need_pk, need_sg, need_sa, imm_t[31:16]};
endmodule

`default_nettype wire
