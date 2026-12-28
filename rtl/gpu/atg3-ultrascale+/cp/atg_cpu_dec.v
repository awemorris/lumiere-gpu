/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu_dec: Combinational instruction decoder for RV32IM, FENCE/FENCE.I,
 * MRET, and WFI.
 *
 * Unrecognized encodings (including CSR*, ECALL, EBREAK, compressed, and
 * reserved funct3/funct7 combinations) assert illegal and clear all class
 * and register-use flags.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_dec (
	input  wire [31:0] inst,
	/* Register indices and usage flags */
	output wire [4:0]  rs1,
	output wire [4:0]  rs2,
	output wire [4:0]  rd,
	output wire        use_rs1,
	output wire        use_rs2,
	output wire        use_rd,
	/* Sign-extended immediate */
	output wire [31:0] imm,
	/* ALU control (matches atg_cpu_alu op codes 0..10) */
	output wire [3:0]  alu_op,
	output wire        alu_a_pc,
	output wire        alu_b_imm,
	/* Instruction classes (mutually exclusive; all 0 when illegal) */
	output wire        is_alu,
	output wire        is_load,
	output wire        is_store,
	output wire        is_branch,
	output wire        is_jal,
	output wire        is_jalr,
	output wire        is_muldiv,
	output wire        is_fence,
	output wire        is_mret,
	output wire        is_wfi,
	output wire        is_csr,
	output wire        illegal,
	/* Sub-operation fields */
	output wire [1:0]  mem_size,
	output wire        mem_unsigned,
	output wire [2:0]  br_op,
	output wire [2:0]  muldiv_op,
	output wire        is_div
);
	localparam [31:0] INSN_MRET = 32'h3020_0073;
	localparam [31:0] INSN_WFI  = 32'h1050_0073;

	localparam [6:0] OPC_LUI    = 7'b0110111;
	localparam [6:0] OPC_AUIPC  = 7'b0010111;
	localparam [6:0] OPC_JAL    = 7'b1101111;
	localparam [6:0] OPC_JALR   = 7'b1100111;
	localparam [6:0] OPC_BRANCH = 7'b1100011;
	localparam [6:0] OPC_LOAD   = 7'b0000011;
	localparam [6:0] OPC_STORE  = 7'b0100011;
	localparam [6:0] OPC_IMM    = 7'b0010011;
	localparam [6:0] OPC_OP     = 7'b0110011;
	localparam [6:0] OPC_FENCE  = 7'b0001111;

	localparam [3:0] A_ADD    = 4'd0;
	localparam [3:0] A_SUB    = 4'd1;
	localparam [3:0] A_SLL    = 4'd2;
	localparam [3:0] A_SLT    = 4'd3;
	localparam [3:0] A_SLTU   = 4'd4;
	localparam [3:0] A_XOR    = 4'd5;
	localparam [3:0] A_SRL    = 4'd6;
	localparam [3:0] A_SRA    = 4'd7;
	localparam [3:0] A_OR     = 4'd8;
	localparam [3:0] A_AND    = 4'd9;
	localparam [3:0] A_PASS_B = 4'd10;

	wire [6:0] opc = inst[6:0];
	wire [2:0] f3  = inst[14:12];
	wire [6:0] f7  = inst[31:25];

	assign rs1          = inst[19:15];
	assign rs2          = inst[24:20];
	assign rd           = inst[11:7];
	assign mem_size     = f3[1:0];
	assign mem_unsigned = f3[2];
	assign br_op        = f3;
	assign muldiv_op    = f3;

	wire f7_zero = (f7 == 7'h00);
	wire f7_alt  = (f7 == 7'h20);
	wire f7_m    = (f7 == 7'h01);

	wire is_lui   = (opc == OPC_LUI);
	wire is_auipc = (opc == OPC_AUIPC);
	wire is_jal_w = (opc == OPC_JAL);
	wire is_jalr_w = (opc == OPC_JALR) && (f3 == 3'd0);
	wire is_br_w   = (opc == OPC_BRANCH) && (f3[2:1] != 2'b01);
	wire is_ld_w   = (opc == OPC_LOAD) && (!f3[2] ? (f3[1:0] != 2'b11) : !f3[1]);
	wire is_st_w   = (opc == OPC_STORE) && !f3[2] && (f3[1:0] != 2'b11);
	wire imm_sh_bad = (f3 == 3'd1 && !f7_zero) || (f3 == 3'd5 && !f7_zero && !f7_alt);
	wire is_imm   = (opc == OPC_IMM) && !imm_sh_bad;
	wire is_op    = (opc == OPC_OP) && (f7_zero || (f7_alt && (f3 == 3'd0 || f3 == 3'd5)));
	wire is_m_w   = (opc == OPC_OP) && f7_m;
	wire is_fen_w = (opc == OPC_FENCE) && (f3[2:1] == 2'b00);
	wire is_mr_w  = (inst == INSN_MRET);
	wire is_wf_w  = (inst == INSN_WFI);

	wire is_alu_w = is_lui || is_auipc || is_imm || is_op;
	wire legal    = is_alu_w || is_ld_w || is_st_w || is_br_w ||
		is_jal_w || is_jalr_w || is_m_w || is_fen_w || is_mr_w || is_wf_w;

	assign is_alu    = is_alu_w;
	assign is_load   = is_ld_w;
	assign is_store  = is_st_w;
	assign is_branch = is_br_w;
	assign is_jal    = is_jal_w;
	assign is_jalr   = is_jalr_w;
	assign is_muldiv = is_m_w;
	assign is_fence  = is_fen_w;
	assign is_mret   = is_mr_w;
	assign is_wfi    = is_wf_w;
	assign is_csr    = 1'b0;
	assign illegal   = !legal;
	assign is_div    = is_m_w && f3[2];

	assign use_rs1 = is_jalr_w || is_br_w || is_ld_w || is_st_w || is_imm || is_op || is_m_w;
	assign use_rs2 = is_br_w || is_st_w || is_op || is_m_w;
	assign use_rd  = (is_alu_w || is_jal_w || is_jalr_w || is_ld_w || is_m_w) && (rd != 5'd0);

	assign alu_a_pc  = is_auipc;
	assign alu_b_imm = is_lui || is_auipc || is_imm;

	wire [3:0] alu_norm =
		(f3 == 3'd0) ? ((opc[5] && f7[5]) ? A_SUB : A_ADD) :
		(f3 == 3'd1) ? A_SLL :
		(f3 == 3'd2) ? A_SLT :
		(f3 == 3'd3) ? A_SLTU :
		(f3 == 3'd4) ? A_XOR :
		(f3 == 3'd5) ? (f7[5] ? A_SRA : A_SRL) :
		(f3 == 3'd6) ? A_OR : A_AND;
	assign alu_op = is_lui ? A_PASS_B : (is_auipc ? A_ADD : alu_norm);

	/* Decode immediate format directly from opcode bits [6:2]. */
	wire [4:0] op5 = inst[6:2];
	wire fmt_u   = !op5[4] && (op5[2:0] == 3'b101);
	wire fmt_j   = (op5 == 5'b11011);
	wire fmt_b   = (op5 == 5'b11000);
	wire fmt_s   = (op5 == 5'b01000);
	wire fmt_uj  = (!op5[4] && (op5[2:0] == 3'b101)) || (op5 == 5'b11011);
	wire fmt_sb  = (op5[3:0] == 4'b1000);
	wire fmt_ujb = (!op5[4] && (op5[2:0] == 3'b101)) || (op5 == 5'b11011) || (op5 == 5'b11000);

	assign imm = {
		fmt_u   ? inst[31:20] : {12{inst[31]}},
		fmt_uj  ? inst[19:12] : {8{inst[31]}},
		fmt_u   ? 1'b0 : (fmt_j ? inst[20] : (fmt_b ? inst[7] : inst[31])),
		fmt_u   ? 6'd0 : inst[30:25],
		fmt_u   ? 4'd0 : (fmt_sb ? inst[11:8] : inst[24:21]),
		fmt_ujb ? 1'b0 : (fmt_s ? inst[7] : inst[20])
	};
endmodule

`default_nettype wire
