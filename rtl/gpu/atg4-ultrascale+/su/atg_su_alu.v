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
 * Real 6-stage physical pipeline:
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
	wire [31:0] imm = x_uop[ATG_UOP_IMM +: 32];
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
	reg s1_valid;
	reg [WARP_W-1:0] s1_warp;
	reg [GRP_W-1:0]  s1_grp;
	reg [6:0]        s1_rd;
	reg [NPHYS-1:0]  s1_mask;
	reg [4:0]        s1_op;
	reg [3:0]        s1_log_tt;
	reg              s1_log_sel;
	reg              s1_log_movi;

	reg [DW-1:0] s1_la, s1_lb;
	reg [DW-1:0] s1_lc;
	reg [31:0] s1_movi_w;
	reg [NPHYS-1:0] s1_is_sll;
	reg [NPHYS-1:0] s1_sra;
	reg [NPHYS*5-1:0] s1_amt;
	reg [NPHYS-1:0] s1_sub;

	wire [DW-1:0] s0_lb_sel;
	wire s0_is_sub = (op != ATG_ALU_ADD);
	wire s0_is_sll = (op == ATG_ALU_SLL);
	wire s0_is_sra = (op == ATG_ALU_SRA);

	reg [3:0] s0_log_tt;
	reg       s0_log_sel;
	reg       s0_log_movi;
	always @(*) begin
		s0_log_tt   = 4'b1000;
		s0_log_sel  = 1'b0;
		s0_log_movi = 1'b0;
		case (op)
		ATG_ALU_AND:  s0_log_tt = 4'b1000;
		ATG_ALU_OR:   s0_log_tt = 4'b1110;
		ATG_ALU_XOR:  s0_log_tt = 4'b0110;
		ATG_ALU_ANDN: s0_log_tt = 4'b0100;
		ATG_ALU_ORN:  s0_log_tt = 4'b1101;
		ATG_ALU_XNOR: s0_log_tt = 4'b1001;
		ATG_ALU_SEL:  begin s0_log_tt = 4'b1000; s0_log_sel = 1'b1; end
		default:      s0_log_movi = 1'b1;
		endcase
	end

	genvar gl1;
	generate
		for (gl1 = 0; gl1 < NPHYS; gl1 = gl1 + 1) begin : g_s0_lb
			assign s0_lb_sel[gl1*32 +: 32] = immb ? imm : x_b[gl1*32 +: 32];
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

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			s1_valid    <= 1'b0;
			s1_warp     <= {WARP_W{1'b0}};
			s1_grp      <= {GRP_W{1'b0}};
			s1_rd       <= 7'd0;
			s1_mask     <= {NPHYS{1'b0}};
			s1_op       <= 5'd0;
			s1_log_tt   <= 4'd0;
			s1_log_sel  <= 1'b0;
			s1_log_movi <= 1'b0;
			s1_sub      <= {NPHYS{1'b0}};
		end else if (en) begin
			s1_valid    <= mine;
			s1_warp     <= x_warp;
			s1_grp      <= x_grp;
			s1_rd       <= x_uop[ATG_UOP_RD +: 7];
			s1_mask     <= x_mask[NPHYS-1:0];
			s1_op       <= op;
			s1_log_tt   <= s0_log_tt;
			s1_log_sel  <= s0_log_sel;
			s1_log_movi <= s0_log_movi;
			s1_sub      <= {NPHYS{s0_is_sub}};
		end
	end

	integer i1;
	always @(posedge clk) begin
		if (en_s1) begin
			s1_lc     <= x_c;
			s1_movi_w <= imm;
			s1_lb     <= s0_lb_sel;
			s1_la     <= x_a;
			s1_is_sll <= {NPHYS{s0_is_sll}};
			for (i1 = 0; i1 < NPHYS; i1 = i1 + 1) begin
				s1_sra[i1]        <= s0_is_sra && x_a[i1*32 + 31];
				s1_amt[i1*5 +: 5] <= immb ? imm[4:0] : x_b[i1*32 +: 5];
			end
		end
	end

	/*
	 * Stage 2 (EX2): 32-bit addition/subtraction and bitwise logic
	 */
	wire [NPHYS*33-1:0] s2_d_comb;

	genvar l2;
	generate
	for (l2 = 0; l2 < NPHYS; l2 = l2 + 1) begin : g_ex2_addsub
		wire [31:0] d_sum;
		wire        d_co;
		am_addsub #(.W(32)) u_addsub (
			.a(s1_la[l2*32 +: 32]),
			.b(s1_lb[l2*32 +: 32]),
			.sub(s1_sub[l2]),
			.s(d_sum),
			.co(d_co)
		);
		assign s2_d_comb[l2*33 +: 33] = {~d_co, d_sum};
	end
	endgenerate

	wire [DW-1:0] s2_logic_comb;
	genvar gl2;
	generate
	for (gl2 = 0; gl2 < DW; gl2 = gl2 + 1) begin : g_ex2_logic
		wire bit_log = s1_log_tt[{s1_la[gl2], s1_lb[gl2]}];
		assign s2_logic_comb[gl2] = s1_log_movi ? s1_movi_w[gl2 % 32] :
		                            (s1_log_sel ? (s1_la[gl2] ? bit_log : s1_lc[gl2]) : bit_log);
	end
	endgenerate

	wire s1_is_addsub = (s1_op == ATG_ALU_ADD) || (s1_op == ATG_ALU_SUB);
	wire s1_is_minmax = (s1_op == ATG_ALU_MIN) || (s1_op == ATG_ALU_MAX) ||
	                    (s1_op == ATG_ALU_MINU) || (s1_op == ATG_ALU_MAXU);
	wire s1_use_mm_d  = s1_is_addsub || s1_is_minmax;
	wire s1_is_logic  = (s1_op == ATG_ALU_XOR)  || (s1_op == ATG_ALU_OR)   ||
	                    (s1_op == ATG_ALU_AND)  || (s1_op == ATG_ALU_ANDN) ||
	                    (s1_op == ATG_ALU_ORN)  || (s1_op == ATG_ALU_XNOR) ||
	                    (s1_op == ATG_ALU_SEL)  || (s1_op == ATG_ALU_MOVI);
	wire s1_is_cmp    = (s1_op == ATG_ALU_SLT) || (s1_op == ATG_ALU_SLTU);
	wire s1_is_signed = (s1_op == ATG_ALU_SLT) || (s1_op == ATG_ALU_MIN) || (s1_op == ATG_ALU_MAX);
	wire s1_mm_max    = (s1_op == ATG_ALU_MAX) || (s1_op == ATG_ALU_MAXU);
	wire [1:0] s1_sh_sel = (s1_op == ATG_ALU_SLL) ? 2'd2 :
	                       ((s1_op == ATG_ALU_SRL) || (s1_op == ATG_ALU_SRA)) ? 2'd1 : 2'd0;

	reg s2_valid;
	reg [WARP_W-1:0] s2_warp;
	reg [GRP_W-1:0]  s2_grp;
	reg [6:0]        s2_rd;
	reg [NPHYS-1:0]  s2_mask;
	reg              s2_is_addsub;
	reg              s2_use_mm_d;
	reg              s2_is_logic;
	reg              s2_is_cmp;
	reg              s2_is_signed;
	reg              s2_mm_max;
	reg [1:0]        s2_sh_sel;
	reg [NPHYS*33-1:0] s2_d;
	reg [DW-1:0] s2_la, s2_lb;
	reg [DW-1:0] s2_logic;
	reg [DW-1:0] s2_sv;
	reg [NPHYS-1:0] s2_sra;
	reg [NPHYS*5-1:0] s2_amt;

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			s2_valid     <= 1'b0;
			s2_warp      <= {WARP_W{1'b0}};
			s2_grp       <= {GRP_W{1'b0}};
			s2_rd        <= 7'd0;
			s2_mask      <= {NPHYS{1'b0}};
			s2_is_addsub <= 1'b0;
			s2_use_mm_d  <= 1'b0;
			s2_is_logic  <= 1'b0;
			s2_is_cmp    <= 1'b0;
			s2_is_signed <= 1'b0;
			s2_mm_max    <= 1'b0;
			s2_sh_sel    <= 2'd0;
		end else if (en) begin
			s2_valid     <= s1_valid;
			s2_warp      <= s1_warp;
			s2_grp       <= s1_grp;
			s2_rd        <= s1_rd;
			s2_mask      <= s1_mask;
			s2_is_addsub <= s1_is_addsub;
			s2_use_mm_d  <= s1_use_mm_d;
			s2_is_logic  <= s1_is_logic;
			s2_is_cmp    <= s1_is_cmp;
			s2_is_signed <= s1_is_signed;
			s2_mm_max    <= s1_mm_max;
			s2_sh_sel    <= s1_sh_sel;
		end
	end

	integer i2;
	always @(posedge clk) begin
		if (en_s2) begin
			s2_d     <= s2_d_comb;
			s2_la    <= s1_la;
			s2_lb    <= s1_lb;
			s2_logic <= s2_logic_comb;
			s2_sra   <= s1_sra;
			s2_amt   <= s1_amt;
			for (i2 = 0; i2 < NPHYS; i2 = i2 + 1)
				s2_sv[i2*32 +: 32] <= s1_is_sll[i2] ? rev(s1_la[i2*32 +: 32]) : s1_la[i2*32 +: 32];
		end
	end

	/*
	 * Stage 3 (EX3): 33-bit barrel shifter and non-shift result selection
	 */
	wire [NPHYS*33-1:0] s3_sh_comb;
	wire [DW-1:0]       s3_nonsh_comb;

	genvar l3, b3;
	generate
	for (l3 = 0; l3 < NPHYS; l3 = l3 + 1) begin : g_ex3_lane
		am_shift #(.W(33), .SW(5), .DIR(1)) u_sh (
			.a({s2_sra[l3], s2_sv[l3*32 +: 32]}),
			.amt(s2_amt[l3*5 +: 5]),
			.left(1'b0),
			.arith(1'b1),
			.y(s3_sh_comb[l3*33 +: 33])
		);

		wire s2_slt_l     = (s2_la[l3*32 + 31] != s2_lb[l3*32 + 31]) ?
		                    s2_la[l3*32 + 31] : s2_d[l3*33 + 31];
		wire s2_ltu_l     = s2_d[l3*33 + 32];
		wire s2_cmp_l     = s2_is_signed ? s2_slt_l : s2_ltu_l;
		wire s2_pick_a_l  = s2_cmp_l ^ s2_mm_max;
		wire s2_cmp_val_l = s2_is_cmp && s2_cmp_l;

		for (b3 = 0; b3 < 32; b3 = b3 + 1) begin : g_nonsh_bit
			wire mm_or_d = s2_is_addsub ? s2_d[l3*33 + b3] :
			               (s2_pick_a_l ? s2_la[l3*32 + b3] : s2_lb[l3*32 + b3]);
			assign s3_nonsh_comb[l3*32 + b3] = s2_use_mm_d ? mm_or_d :
			                                   (s2_is_logic ? s2_logic[l3*32 + b3] : s2_cmp_val_l);
		end
	end
	endgenerate

	reg s3_valid;
	reg [WARP_W-1:0] s3_warp;
	reg [GRP_W-1:0]  s3_grp;
	reg [6:0]        s3_rd;
	reg [NPHYS-1:0]  s3_mask;
	reg [NPHYS*2-1:0] s3_sh_sel;

	reg [DW-1:0] s3_sh;
	reg [DW-1:0] s3_nonsh;

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			s3_valid <= 1'b0;
			s3_warp  <= {WARP_W{1'b0}};
			s3_grp   <= {GRP_W{1'b0}};
			s3_rd    <= 7'd0;
			s3_mask  <= {NPHYS{1'b0}};
		end else if (en) begin
			s3_valid <= s2_valid;
			s3_warp  <= s2_warp;
			s3_grp   <= s2_grp;
			s3_rd    <= s2_rd;
			s3_mask  <= s2_mask;
		end
	end

	integer i3;
	always @(posedge clk) begin
		if (en_s3) begin
			s3_nonsh  <= s3_nonsh_comb;
			s3_sh_sel <= {NPHYS{s2_sh_sel}};
			for (i3 = 0; i3 < NPHYS; i3 = i3 + 1)
				s3_sh[i3*32 +: 32] <= s3_sh_comb[i3*33 +: 32];
		end
	end

	/*
	 * Stage 4 (EX4): Shift vs non-shift result multiplexer
	 */
	reg [DW-1:0] s4_res_comb;
	integer i4;
	always @(*) begin
		s4_res_comb = {DW{1'b0}};
		for (i4 = 0; i4 < NPHYS; i4 = i4 + 1) begin
			case (s3_sh_sel[i4*2 +: 2])
			2'd1:    s4_res_comb[i4*32 +: 32] = s3_sh[i4*32 +: 32];
			2'd2:    s4_res_comb[i4*32 +: 32] = rev(s3_sh[i4*32 +: 32]);
			default: s4_res_comb[i4*32 +: 32] = s3_nonsh[i4*32 +: 32];
			endcase
		end
	end

	reg s4_valid;
	reg [WARP_W-1:0] s4_warp;
	reg [GRP_W-1:0]  s4_grp;
	reg [6:0]        s4_rd;
	reg [NPHYS-1:0]  s4_mask;
	(* shreg_extract = "no" *) reg [DW-1:0]     s4_data;

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			s4_valid <= 1'b0;
			s4_warp  <= {WARP_W{1'b0}};
			s4_grp   <= {GRP_W{1'b0}};
			s4_rd    <= 7'd0;
			s4_mask  <= {NPHYS{1'b0}};
		end else if (en) begin
			s4_valid <= s3_valid;
			s4_warp  <= s3_warp;
			s4_grp   <= s3_grp;
			s4_rd    <= s3_rd;
			s4_mask  <= s3_mask;
		end
	end

	always @(posedge clk) begin
		if (en_s4)
			s4_data  <= s4_res_comb;
	end

	/*
	 * Stage 5 (EX5): Writeback prep and pipeline alignment
	 */
	reg s5_valid;
	reg [WARP_W-1:0] s5_warp;
	reg [GRP_W-1:0]  s5_grp;
	reg [6:0]        s5_rd;
	reg [NPHYS-1:0]  s5_mask;
	(* shreg_extract = "no" *) reg [DW-1:0]     s5_data;

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			s5_valid <= 1'b0;
			s5_warp  <= {WARP_W{1'b0}};
			s5_grp   <= {GRP_W{1'b0}};
			s5_rd    <= 7'd0;
			s5_mask  <= {NPHYS{1'b0}};
		end else if (en) begin
			s5_valid <= s4_valid;
			s5_warp  <= s4_warp;
			s5_grp   <= s4_grp;
			s5_rd    <= s4_rd;
			s5_mask  <= s4_mask;
		end
	end

	always @(posedge clk) begin
		if (en_s5)
			s5_data  <= s4_data;
	end

	/*
	 * Stage 6 (WB): Registered drive to s_* exactly SHORT_LAT (6) cycles after x_valid
	 */
	reg s6_valid;
	reg [7:0] s6_valid_rep;
	reg [WARP_W-1:0] s6_warp;
	reg [GRP_W-1:0]  s6_grp;
	reg [6:0]        s6_rd;
	reg [NPHYS-1:0]  s6_lanes;
	(* shreg_extract = "no" *) reg [DW-1:0]     s6_data;

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			s6_valid <= 1'b0;
			s6_valid_rep <= 8'd0;
			s6_warp  <= {WARP_W{1'b0}};
			s6_grp   <= {GRP_W{1'b0}};
			s6_rd    <= 7'd0;
			s6_lanes <= {NPHYS{1'b0}};
		end else if (en) begin
			s6_valid <= s5_valid;
			s6_valid_rep <= {8{s5_valid}};
			s6_warp  <= s5_warp;
			s6_grp   <= s5_grp;
			s6_rd    <= s5_rd;
			s6_lanes <= s5_mask;
		end
	end

	always @(posedge clk) begin
		if (en_s6)
			s6_data  <= s5_data;
	end

	generate
	if (SHORT_LAT > 6) begin : g_lat7
		localparam integer EXTRA = SHORT_LAT - 6;
		(* shreg_extract = "no" *) reg [EXTRA-1:0]      ex_valid;
		(* shreg_extract = "no" *) reg [7:0]            ex_valid_rep_out;
		(* shreg_extract = "no" *) reg [WARP_W-1:0]     ex_warp  [0:EXTRA-1];
		(* shreg_extract = "no" *) reg [GRP_W-1:0]      ex_grp   [0:EXTRA-1];
		(* shreg_extract = "no" *) reg [6:0]            ex_rd    [0:EXTRA-1];
		(* shreg_extract = "no" *) reg [NPHYS-1:0]      ex_lanes [0:EXTRA-1];
		(* shreg_extract = "no" *) reg [DW-1:0]         ex_data  [0:EXTRA-1];
		integer ke;
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				ex_valid         <= {EXTRA{1'b0}};
				ex_valid_rep_out <= 8'd0;
				for (ke = 0; ke < EXTRA; ke = ke + 1) begin
					ex_warp[ke]      <= {WARP_W{1'b0}};
					ex_grp[ke]       <= {GRP_W{1'b0}};
					ex_rd[ke]        <= 7'd0;
					ex_lanes[ke]     <= {NPHYS{1'b0}};
				end
			end else if (en) begin
				ex_valid[0]      <= s6_valid;
				ex_valid_rep_out <= (EXTRA > 1) ? {8{ex_valid[EXTRA-2]}} : {8{s6_valid}};
				ex_warp[0]       <= s6_warp;
				ex_grp[0]        <= s6_grp;
				ex_rd[0]         <= s6_rd;
				ex_lanes[0]      <= s6_lanes;
				for (ke = 1; ke < EXTRA; ke = ke + 1) begin
					ex_valid[ke]     <= ex_valid[ke-1];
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
		assign s_valid_rep = ex_valid_rep_out;
		assign s_warp      = ex_warp[EXTRA-1];
		assign s_grp       = ex_grp[EXTRA-1];
		assign s_rd        = ex_rd[EXTRA-1];
		assign s_lanes     = ex_lanes[EXTRA-1];
		assign s_data      = ex_data[EXTRA-1];
		wire unused_s6_vrep = &{1'b0, s6_valid_rep};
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
