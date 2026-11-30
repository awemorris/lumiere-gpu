/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_dec_tabc: the custom-0..3 half of atg_su_dec's opcode table
 * (design §3.4.1; atg_su_dec_tab has the RISC-V opcodes).  From
 * the major opcode, funct3, funct7, the rs2 field, the sub field and the
 * R4 fmt bits it gives whether the encoding is defined, its immediate
 * format, unit, operation (include/atg_su_uop.vh), latency class, the
 * operands it uses, and the optional sets it needs.  Combinational; the
 * operand-range checks and the uop are atg_su_dec's.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_dec_tabc (
	input wire [6:0] opc,
	input wire [2:0] f3,
	input wire [6:0] f7,
	input wire [4:0] rs2f,
	input wire [4:0] sub,
	input wire [1:0] fmt2,	/* word0[26:25]: the R4 fmt/funct2 */
	output reg def,	/* the opcode/funct/sub combination is defined */
	output reg [2:0] fmt,	/* 0 none, 1 I, 2 S, 3 B, 4 U */
	output reg [3:0] unit,
	output reg [7:0] op,
	output reg [2:0] cls,
	output reg use1,
	output reg use2,
	output reg use3,
	output reg wrd,
	output reg pair,
	output reg side,
	output reg need_pk,
	output reg need_sg,
	output reg need_sa,
	output reg tex	/* texl/texb/texf: four destinations */
);
`include "atg_su_uop.vh"

	localparam [2:0] FM_N = 3'd0, FM_I = 3'd1, FM_S = 3'd2;

	/* Pre-decoded f7 / sub predicates to keep def <= 12 cmos3 levels */
	wire f7_hi5_z = (f7[6:2] == 5'd0);
	wire f7_0     = f7_hi5_z && (f7[1:0] == 2'b00);
	wire f7_2     = f7_hi5_z && (f7[1:0] == 2'b10);
	wire f7_le1   = (f7[6:1] == 6'd0);
	wire f7_le2   = f7_hi5_z && (f7[1:0] != 2'b11);
	wire f7_le3   = f7_hi5_z;
	wire f7_20    = (f7 == 7'h20);
	wire f7_c1_0  = !f7[6] && !f7[4] && ((f7[3:2] == 2'd0) || (f7[1] && !f7[0]));
	wire f7_c1_1  = !f7[6] && (f7[3:1] == 3'd0) && !(f7[4] && f7[0]);
	wire sub_le5  = (sub <= 5'd5);
	wire sub_le4  = (sub <= 5'd4);
	wire sub_le6  = (sub <= 5'd6);
	wire sub_le3  = (sub <= 5'd3);
	wire sub_le1  = (sub <= 5'd1);
	wire sub_z    = (sub == 5'd0);

	reg def_c0, def_c1, def_c2, def_c3;
	always @(*) begin
		case (f3)
		3'd0, 3'd1, 3'd4, 3'd6: def_c0 = sub_z;
		3'd2: def_c0 = (sub[3:0] <= 4'd10) && (fmt2 == 2'd0);
		3'd3: def_c0 = !sub[4] && (sub[3:0] <= 4'd10) && (fmt2 == 2'd0);
		3'd5, 3'd7: def_c0 = f7_0 && sub_z;
		default: def_c0 = 1'b0;
		endcase

		case (f3)
		3'd0: def_c1 = f7_c1_0;
		3'd1: def_c1 = f7_c1_1;
		3'd2: def_c1 = f7_0 || f7_20;
		3'd3: def_c1 = f7_0 && (rs2f[4:2] == 3'd0);
		3'd4: def_c1 = sub_z;
		3'd5: def_c1 = sub_le1;
		3'd6: def_c1 = f7_0 && sub_le5;
		default: def_c1 = f7_0 && sub_le4;
		endcase

		case (f3)
		3'd0, 3'd1, 3'd2: def_c2 = f7_0 && sub_z;
		3'd3: def_c2 = (fmt2 == 2'd0) && sub_z;
		3'd4: def_c2 = f7_le1 && sub_z;
		3'd5: def_c2 = f7_le2 && sub_z;
		3'd6: def_c2 = f7_le3 && sub_z;
		default: def_c2 = (f7_0 && sub_z) || (f7_2 && sub_z) || (f7_le1 && f7[0] && sub_le1);
		endcase

		case (f3)
		3'd0: def_c3 = (fmt2 == 2'd0) && sub_z;
		3'd1: def_c3 = f7_0 && sub_le3;
		3'd2, 3'd5, 3'd6: def_c3 = f7_0 && sub_z;
		3'd3: def_c3 = f7_0 && sub_le6;
		3'd4: def_c3 = f7_0 && sub_le1;
		default: def_c3 = f7_0 && sub_z;
		endcase
	end

	always @(*) begin
		def = 1'b0;
		fmt = FM_N;
		unit = ATG_UNIT_NONE;
		op = 8'd0;
		cls = ATG_CLS_A;
		use1 = 1'b0;
		use2 = 1'b0;
		use3 = 1'b0;
		wrd = 1'b0;
		pair = 1'b0;
		side = 1'b0;
		need_pk = 1'b0;
		need_sg = 1'b0;
		need_sa = 1'b0;
		tex = 1'b0;
		case (opc)
		7'b0001011: begin	/* custom-0: memory, synchronisation */
			def = def_c0;
			case (f3)
			3'd0: begin
				fmt = FM_I;
				unit = ATG_UNIT_LDS;
				op = ATG_LDS_LDS;
				cls = ATG_CLS_M;
				use1 = 1'b1;
				wrd = 1'b1;
			end
			3'd1: begin
				fmt = FM_S;
				unit = ATG_UNIT_LDS;
				op = ATG_LDS_STS;
				cls = ATG_CLS_M;
				use1 = 1'b1;
				use2 = 1'b1;
				side = 1'b1;
			end
			3'd2: begin
				/* atom: sub[4] 0 global memory (atg_su_lsu), 1 shared
				 * memory (atg_su_lds); sub[3:0] the operation. */
				unit = sub[4] ? ATG_UNIT_LDS : ATG_UNIT_LSU;
				op = sub[4] ? ATG_LDS_ATOM : ATG_LSU_ATOM;
				cls = ATG_CLS_M;
				use1 = 1'b1;
				use2 = 1'b1;
				use3 = sub[3:0] == 4'd10;
				wrd = 1'b1;
				side = 1'b1;
			end
			3'd3: begin
				/* atom.a64: global memory 64-bit EA {rs1+1, rs1}; sub[4] must be 0. */
				unit = ATG_UNIT_LSU;
				op = ATG_LSU_ATOM64;
				cls = ATG_CLS_M;
				use1 = 1'b1;
				use2 = 1'b1;
				use3 = sub[3:0] == 4'd10;
				wrd = 1'b1;
				pair = 1'b1;
				side = 1'b1;
			end
			3'd4: begin
				fmt = FM_I;
				unit = ATG_UNIT_LSU;
				op = ATG_LSU_FENCE;
			end
			3'd5: begin
				unit = ATG_UNIT_EXEC;
				op = ATG_EXEC_BAR;
			end
			3'd6: begin
				fmt = FM_I;
				unit = ATG_UNIT_CTL;
				op = ATG_CTL_WAIT;
			end
			3'd7: begin
				unit = ATG_UNIT_EXEC;
				op = ATG_EXEC_END;
			end
			default: ;
			endcase
		end
		7'b0101011: begin	/* custom-1: texture, I/O, lanes */
			def = def_c1;
			case (f3)
			3'd0, 3'd1, 3'd2: begin
				/* texl funct7: [0] .c, [1] gather (texg, no rs2), [3:2] its
				 * component; texb: [0] .c or [4] the LOD query (texqlod, no
				 * rs2); [5] the .3 forms (a third coordinate in rs1+2).  The
				 * modifiers become TEX op bits [6:2] (and the uop's sub[4]
				 * for .3, atg_su_dec). */
				unit = ATG_UNIT_TEX;
				op = {1'b0, f3 == 3'd1 && f7[4], f7[3:2], f7[1], f7[0], f3[1:0]};
				cls = ATG_CLS_T;
				use1 = 1'b1;
				use2 = !(f3 == 3'd0 && f7[1]) && !(f3 == 3'd1 && f7[4]);
				use3 = f7[0] || f7[5];
				wrd = 1'b1;
				pair = 1'b1;
				side = 1'b1;
				tex = 1'b1;
			end
			3'd3: begin
				/* texsz: imm 0; texsz.l (the level count, no rs1): imm 1;
				 * texsz.d (the layer count or the depth): imm 2; texsz.s
				 * (the sample count, no rs1; atg_su_dec faults it without
				 * MS4): imm 3 */
				fmt = FM_I;
				unit = ATG_UNIT_TEX;
				op = ATG_TEX_TEXSZ | {1'b0, rs2f[0], 2'd0, rs2f[1], 3'd0};
				cls = ATG_CLS_T;
				use1 = !rs2f[0];
				wrd = 1'b1;
				side = 1'b1;
			end
			3'd3: begin
				/* atom.a64: global memory 64-bit EA {rs1+1, rs1}; sub[4] must be 0. */
				unit = ATG_UNIT_LSU;
				op = ATG_LSU_ATOM64;
				cls = ATG_CLS_M;
				use1 = 1'b1;
				use2 = 1'b1;
				use3 = sub[3:0] == 4'd10;
				wrd = 1'b1;
				pair = 1'b1;
				side = 1'b1;
			end
			3'd4: begin
				fmt = FM_S;
				unit = ATG_UNIT_EXP;
				op = ATG_EXP_EXP;
				use2 = 1'b1;
				side = 1'b1;
			end
			3'd5: begin
				fmt = FM_I;
				unit = ATG_UNIT_LDA;
				op = ATG_LDA_LDA;
				use1 = sub[0];
				wrd = 1'b1;
			end
			3'd6: begin
				unit = ATG_UNIT_LANE;
				op = ATG_LANE_QD;
				use1 = 1'b1;
				wrd = 1'b1;
			end
			default: begin
				unit = ATG_UNIT_LANE;
				op = ATG_LANE_SHFL;
				use1 = 1'b1;
				use2 = 1'b1;
				wrd = 1'b1;
				need_sg = 1'b1;
			end
			endcase
		end
		7'b1011011: begin	/* custom-2: 16-bit packed */
			def = def_c2;
			unit = ATG_UNIT_PK;
			cls = ATG_CLS_F;
			use1 = 1'b1;
			use2 = 1'b1;
			wrd = 1'b1;
			need_pk = 1'b1;
			case (f3)
			3'd0, 3'd1, 3'd2: begin
				op = {6'd0, f3[1:0]};
			end
			3'd3: begin
				op = ATG_PK_FFMA2;
				use3 = 1'b1;
			end
			3'd4: begin
				op = f7[0] ? ATG_PK_FMAX2 : ATG_PK_FMIN2;
			end
			3'd5: begin
				op = f7[1] ? (f7[0] ? ATG_PK_IADD2 + 8'd3 : ATG_PK_IADD2 + 8'd2) :
					(f7[0] ? ATG_PK_IADD2 + 8'd1 : ATG_PK_IADD2);
			end
			3'd6: begin
				op = f7[1] ? (f7[0] ? ATG_PK_FCMPLT2 + 8'd3 : ATG_PK_FCMPLT2 + 8'd2) :
					(f7[0] ? ATG_PK_FCMPLT2 + 8'd1 : ATG_PK_FCMPLT2);
			end
			default: begin
				case (f7)
				7'd0: begin
					op = ATG_PK_PACKH;
					need_pk = 1'b0;
				end
				7'd1: begin
					op = ATG_PK_UNPACKH;
					use2 = 1'b0;
					need_pk = 1'b0;
				end
				7'd2: begin
					op = ATG_PK_SWAPH;
					use2 = 1'b0;
				end
				default: ;
				endcase
			end
			endcase
		end
		7'b1111011: begin	/* custom-3: control, transcendentals, select, vote */
			def = def_c3;
			case (f3)
			3'd0: begin
				unit = ATG_UNIT_ALU;
				op = {3'd0, ATG_ALU_SEL};
				use1 = 1'b1;
				use2 = 1'b1;
				use3 = 1'b1;
				wrd = 1'b1;
			end
			3'd1: begin
				unit = ATG_UNIT_EXEC;
				op = sub[1] ? (sub[0] ? ATG_EXEC_SET + 8'd3 : ATG_EXEC_SET + 8'd2) :
					(sub[0] ? ATG_EXEC_SET + 8'd1 : ATG_EXEC_SET);
				use1 = sub != 5'd3;
				wrd = sub == 5'd3;
			end
			3'd2: begin
				unit = ATG_UNIT_EXEC;
				op = ATG_EXEC_KILL;
				use1 = 1'b1;
			end
			3'd3: begin
				use1 = 1'b1;
				wrd = 1'b1;
				if (sub == 5'd6) begin
					unit = ATG_UNIT_FPU;
					op = ATG_FPU_FRACT;
					cls = ATG_CLS_F;
				end else begin
					unit = ATG_UNIT_XU;
					op = {5'd0, sub[2:0]};
					cls = ATG_CLS_X;
				end
			end
			3'd4: begin
				unit = ATG_UNIT_LANE;
				op = ATG_LANE_VOTE;
				use1 = 1'b1;
				wrd = 1'b1;
				need_sg = 1'b1;
			end
			3'd5: begin
				unit = ATG_UNIT_LANE;
				op = ATG_LANE_BALLOT;
				use1 = 1'b1;
				wrd = 1'b1;
				need_sg = 1'b1;
			end
			3'd6: begin
				unit = ATG_UNIT_RQ;
				op = ATG_RQ_SACTL;
				use1 = 1'b1;
				need_sa = 1'b1;
			end
			default: ;	/* nop */
			endcase
		end
		default: ;
		endcase
	end

	wire unused_ok = &{1'b0, rs2f};
endmodule

`default_nettype wire
