`ifdef SYNTH_ASIC
/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu_core: The RV32IM pipeline of the CP's control processor: fetch,
 * decode/register read, execute, writeback (4 stages), Machine mode only,
 * one interrupt line, no CSRs (the control window replaces them).
 *
 * F: i_en with i_addr = pc_f; the word comes back on i_rdata the next
 * cycle and stays there while i_en is 0 (BRAM output register).
 * D: register read of i_rdata's rs1/rs2 (with W's value of this cycle)
 * into E's operand registers, and pre-decode of ALU opcode/immediates
 * into E's control registers (timing at 200 MHz).  E: instruction decode,
 * atg_cpu_alu, branch resolve, the data access (d_valid held with its
 * payload until d_ready) and the atg_cpu_muldiv start; its operands take
 * W's value when W holds the instruction just before (program order).
 * W: the result register and the register file write.  A taken branch,
 * jump, mret or interrupt refetches (2 bubbles).
 *
 * run = 0 stops before the next instruction starts (an access or a
 * multiply/divide already started completes); stopped is then 1.  An
 * interrupt (irq = 1, not in the handler) is taken before an instruction
 * starts: the hidden mepc gets its PC (a WFI's next PC), the core jumps
 * to 0x10, and mret (0x30200073) returns.  WFI waits for irq.  A fault
 * (illegal instruction, CSR/ECALL/EBREAK, misaligned access or jump
 * target, fetch outside 0x0000_0000-0x0001_FFFF) pulses fault with the
 * PC and stops the core until reset.  See spec/gpu/cp/atg_cpu_core.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_core #(
	parameter HAS_RUN_REP = 0
) (
	input wire clk,
	input wire rst_n,
	input wire run,
	input wire [4:0] run_rep,
	output wire stopped,
	input wire irq,
	/* Instruction port (IMEM, synchronous BRAM read) */
	output wire i_en,
	output wire [31:0] i_addr,
	input wire [31:0] i_rdata,
	/* Data port (to atg_cpu_win) */
	output wire d_valid,
	output wire d_write,
	output wire [31:0] d_addr,
	output reg [31:0] d_wdata,
	output reg [3:0] d_be,
	input wire d_ready,
	input wire [31:0] d_rdata,
	/* Faults (to atg_cpu_fw) */
	output reg fault,
	output reg [31:0] fault_pc,
	/* Diagnostics */
	output wire [31:0] curr_pc,
	output wire [3:0] curr_mcause,
	output wire [31:0] curr_mepc,
	output wire curr_in_irq,
	output wire curr_faulted
);
	localparam [31:0] IRQ_VECTOR = 32'h0000_0010;
	/* SYSTEM: only these two; CSR*, ECALL, EBREAK fault. */
	localparam [31:0] MRET = 32'h3020_0073;
	localparam [31:0] WFI = 32'h1050_0073;

	localparam [6:0] OPC_LUI = 7'b0110111;
	localparam [6:0] OPC_AUIPC = 7'b0010111;
	localparam [6:0] OPC_JAL = 7'b1101111;
	localparam [6:0] OPC_JALR = 7'b1100111;
	localparam [6:0] OPC_BRANCH = 7'b1100011;
	localparam [6:0] OPC_LOAD = 7'b0000011;
	localparam [6:0] OPC_STORE = 7'b0100011;
	localparam [6:0] OPC_IMM = 7'b0010011;
	localparam [6:0] OPC_OP = 7'b0110011;
	localparam [6:0] OPC_FENCE = 7'b0001111;

	/* atg_cpu_alu op codes. */
	localparam [3:0] A_ADD = 4'd0;
	localparam [3:0] A_SUB = 4'd1;
	localparam [3:0] A_SLL = 4'd2;
	localparam [3:0] A_SLT = 4'd3;
	localparam [3:0] A_SLTU = 4'd4;
	localparam [3:0] A_XOR = 4'd5;
	localparam [3:0] A_SRL = 4'd6;
	localparam [3:0] A_SRA = 4'd7;
	localparam [3:0] A_OR = 4'd8;
	localparam [3:0] A_AND = 4'd9;
	localparam [3:0] A_PASS_B = 4'd10;

	/* Pipeline state. */
	reg [31:0] pc_f;	/* address fetched this cycle */
	/* 32-bit alternating AOI/OAI Kogge-Stone adder (<= 8 cmos3, zero sc8->sc24 ripple). */
	function [32:0] fn_ks_add32;
		input [31:0] a_in;
		input [31:0] b_in;
		input ci_in;
		reg [31:0] x0, g0_n, p0_n, g1, p1, g2_n, p2_n, g3, p3, g4_n, p4_n, g5, sum_w;
		begin
			x0      = a_in ^ b_in;
			g0_n    = ~(a_in & b_in);
			p0_n    = ~(a_in | b_in);
			g0_n[0] = ~((a_in[0] & b_in[0]) | ((a_in[0] | b_in[0]) & ci_in));
			g1      = ~(g0_n & (p0_n | {g0_n[30:0], 1'b1}));
			p1      = ~(p0_n | {p0_n[30:0], 1'b1});
			g2_n    = ~(g1 | (p1 & {g1[29:0], 2'b00}));
			p2_n    = ~(p1 & {p1[29:0], 2'b00});
			g3      = ~(g2_n & (p2_n | {g2_n[27:0], 4'hF}));
			p3      = ~(p2_n | {p2_n[27:0], 4'hF});
			g4_n    = ~(g3 | (p3 & {g3[23:0], 8'h00}));
			p4_n    = ~(p3 & {p3[23:0], 8'h00});
			g5      = ~(g4_n & (p4_n | {g4_n[15:0], 16'hFFFF}));
			sum_w   = x0 ^ {g5[30:0], ci_in};
			fn_ks_add32 = {g5[31], sum_w};
		end
	endfunction

	/* 32-bit alternating AOI/OAI parallel-prefix comparator (a_in < b_in, <= 7 cmos3). */
	function fn_cmp_lt;
		input [31:0] a_in;
		input [31:0] b_in;
		reg [31:0] g0_n, t0_n, g1, t1, g2_n, t2_n, g3, t3, g4_n, t4_n, g5;
		begin
			g0_n = ~(b_in & ~a_in);
			t0_n = ~(b_in | ~a_in);
			g1   = ~(g0_n & (t0_n | {g0_n[30:0], 1'b1}));
			t1   = ~(t0_n | {t0_n[30:0], 1'b1});
			g2_n = ~(g1 | (t1 & {g1[29:0], 2'b00}));
			t2_n = ~(t1 & {t1[29:0], 2'b00});
			g3   = ~(g2_n & (t2_n | {g2_n[27:0], 4'hF}));
			t3   = ~(t2_n | {t2_n[27:0], 4'hF});
			g4_n = ~(g3 | (t3 & {g3[23:0], 8'h00}));
			t4_n = ~(t3 & {t3[23:0], 8'h00});
			g5   = ~(g4_n & (t4_n | {g4_n[15:0], 16'hFFFF}));
			fn_cmp_lt = g5[31];
		end
	endfunction

	wire [32:0] pc_f_res = fn_ks_add32(pc_f, 32'd4, 1'b0);
	wire [31:0] pc_f_4 = pc_f_res[31:0];	/* pc_f + 4 */
	wire pc_f_co = pc_f_res[32];
	(* DONT_TOUCH = "TRUE" *) reg [31:0] pc_d;	/* address of the instruction in D (d_inst) */
	reg [31:0] pc_d4;
	reg d_vld;
`ifdef SYNTH_ASIC
	reg f2_vld, f2_hold_v, d_skid_v;
	(* keep = "true", equivalent_register_removal = "no" *) reg [32:0] f2_vld_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [38:0] f2_hold_v_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] d_skid_v_b, d_skid_v_imm;
	(* keep = "true", equivalent_register_removal = "no" *) reg [6:0] d_skid_v_dec;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] d_skid_v_ra, d_skid_v_rb;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] d_skid_ra_n [0:7], d_skid_rb_n [0:7];
	reg [31:0] pc_f2, pc_f2_4, f2_hold_pc, f2_hold_pc4, d_skid_inst;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:2] pc_f_io;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] d_skid_dec;
`endif
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] w_wen_ra, w_wen_rb;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] w_rd_ra [0:7], w_rd_rb [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] w_val_ra, w_val_rb;
	(* DONT_TOUCH = "TRUE" *) reg [31:0] pc_e;	/* address of the instruction in E */
	reg [31:0] pc_e4;
	reg [4:0] rd_e;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] rd_wra0_r, rd_wra1_r, rd_wrb0_r, rd_wrb1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] rd_wba_r, rd_wbb_r;
	reg [2:0] f3_e;
	reg rd_nz_e;
	reg is_auipc_e, is_jal_e, is_jalr_e, is_br_e, is_ld_e, is_st_e;
	reg is_m_e, is_mret_e, is_wfi_e, is_fast_e, legal_ab_e, legal_cs_e, is_mem_e, has_rd_e, pc_out_e;
`ifdef SYNTH_KINTEX_ULTRASCALE
	reg legal_ab_lo_e, legal_ab_hi_e, has_rd_ab_e, has_rd_c_e;
	reg legal_c_imm_sh_e, legal_c_imm_oth_e, legal_c_op_e, legal_s_lo_e, legal_s_hi_e;
	reg rs1_w_hit_e, rs2_w_hit_e;
	reg [31:0] w_val_d_e;
`endif
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] has_rd_b, rd_nz_b, legal_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg legal_f_r, pc_out_f_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] pc_out_alu_b, pc_out_bad_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] is_auipc_b_r, is_jalr_b_r, is_ld_wb, is_m_wb;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] alu_b_sel_imm_b_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg is_auipc_sh_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg is_mret_ctl, is_wfi_ctl;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] is_mret_pc_r, is_wfi_mepc_r;
	reg br_sel_j_e, br_sel_eq_e, br_sel_lt_e, br_sel_ltu_e;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] br_sel_j_b, br_sel_eq_b, br_sel_lt_b, br_sel_ltu_b;
	reg [11:0] ea_b_lo_e;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] ea_b_hi_e;
	reg [31:0] pc_imm_b_e;
	(* DONT_TOUCH = "TRUE" *) reg [31:0] rs1_e, rs2_e;	/* its operands as read in D */
	(* keep = "true" *) reg fwd1_e0, fwd1_e1, fwd1_e2, fwd1_e3;
	(* keep = "true" *) reg fwd2_e0, fwd2_e1, fwd2_e2, fwd2_e3, fwd2_e4, fwd2_e5;	/* take them from W instead (decided in D: timing) */
	reg e_vld;
	(* keep = "true", equivalent_register_removal = "no" *) reg [27:0] faulted_d, d_vld_d, e_vld_d, mem_done_d, jump_pend_d, alu_s2_d;
	(* keep = "true", equivalent_register_removal = "no" *) reg [14:0] faulted_alu, e_vld_alu, e_busy_alu, is_alu_alu;
	(* keep = "true", equivalent_register_removal = "no" *) reg [17:0] alu_s1_alu, alu_s2_alu;
	(* keep = "true", equivalent_register_removal = "no" *) reg faulted_ctl, w_wen_lo, w_wen_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] w_wen_bk_lo, w_wen_bk_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] w_rd_bk [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] w_val_lo, w_val_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [58:0] faulted_f;
	(* keep = "true", equivalent_register_removal = "no" *) reg [13:0] faulted_e;
	(* keep = "true", equivalent_register_removal = "no" *) reg [6:0] faulted_w;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] faulted_pc_r, e_vld_pc_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] f3_ld0_r, f3_ld1_r, f3_ld2_r, f3_dbe_r, f3_dw_lo_r, f3_dw_hi0_r, f3_dw_hi1_r, f3_mul_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] f3_dbe_p0_r, f3_dbe_p1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] f3_dbe_p2_r, f3_dbe_p3_r, f3_dbe_p4_r, f3_dbe_p5_r, f3_dbe_p6_r, f3_dbe_p7_r, f3_dbe_p8_r, f3_dbe_p9_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] ea_b_lo_p_r [0:3], op1_p_r [0:3];
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] e_vld_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [10:0] mem_prep_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [50:0] alu_s2_wb;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] is_alu_wb;
	reg e_busy;	/* its access or multiply/divide has started */
	reg mem_prep_r, mem_req_r, mem_done_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] mem_req_b;
	reg d_valid_r, d_write_r;
	reg [31:0] d_addr_r, mem_rdata_r;
	reg [1:0] ea_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] ea_r_b0, ea_r_b1, ea_r_b2, ea_r_b3;
	reg jump_s1_r, jump_pend_r, br_eq_p_r, br_lt_p_r, br_ltu_p_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] jump_s1_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] jump_pend_b, br_eq_p_b, br_lt_p_b, br_ltu_p_b;
	reg md_s1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg md_s1_op_r, md_s1_busy_r;
	reg [31:0] jump_tgt_r;
	reg [31:0] op1_r, op2_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] d_op2_lo_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] md_op1_r, md_op2_r;
	(* DONT_TOUCH = "TRUE" *) reg w_wen;	/* W: the last completed instruction writes w_rd */
	(* DONT_TOUCH = "TRUE" *) reg [4:0] w_rd;
	(* DONT_TOUCH = "TRUE" *) reg [31:0] w_val;
	(* DONT_TOUCH = "TRUE" *) reg [3:0] alu_op_e;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] alu_op_lo_e, alu_op_hi_e;
	reg [19:0] alu_b_imm_lo_e;
	reg [11:0] alu_b_imm_hi_e;
	reg alu_b_u_e, alu_b_i_sign_e;
	(* DONT_TOUCH = "TRUE" *) reg alu_b_sel_imm_e;
	(* DONT_TOUCH = "TRUE" *) reg is_alu_e;
	reg faulted;
	reg in_irq;
	reg [31:0] mepc;
	reg [3:0] mcause_q;
	/* x1..x31; rf[0] is never read (zero-based: an index needs no subtraction). */
	reg [31:0] rf [0:31];

	/* D: register read, with the value W writes in this cycle. */
`ifdef SYNTH_ASIC
	wire [31:0] d_inst = {
		d_skid_v_b[3] ? d_skid_inst[31:24] : i_rdata[31:24],
		d_skid_v_b[2] ? d_skid_inst[23:16] : i_rdata[23:16],
		d_skid_v_b[1] ? d_skid_inst[15:8]  : i_rdata[15:8],
		d_skid_v_b[0] ? d_skid_inst[7:0]   : i_rdata[7:0]
	};
	wire [31:0] d_inst_dec = {
		d_skid_v_dec[3] ? d_skid_dec[31:28] : i_rdata[31:28],
		d_skid_v_dec[6] ? d_skid_dec[27:24] : i_rdata[27:24],
		d_skid_v_dec[2] ? d_skid_dec[23:16] : i_rdata[23:16],
		d_skid_v_dec[5] ? d_skid_dec[15:12] : i_rdata[15:12],
		d_skid_v_dec[1] ? d_skid_dec[11:8]  : i_rdata[11:8],
		d_skid_v_dec[4] ? d_skid_dec[7:4]   : i_rdata[7:4],
		d_skid_v_dec[0] ? d_skid_dec[3:0]   : i_rdata[3:0]
	};
	wire [31:0] d_inst_imm = {
		d_skid_v_imm[3] ? d_skid_inst[31:24] : i_rdata[31:24],
		d_skid_v_imm[2] ? d_skid_inst[23:16] : i_rdata[23:16],
		d_skid_v_imm[1] ? d_skid_inst[15:8]  : i_rdata[15:8],
		d_skid_v_imm[0] ? d_skid_inst[7:0]   : i_rdata[7:0]
	};
	wire [4:0] d_ra = d_inst[19:15];
	wire [4:0] d_rb = d_inst[24:20];
	wire [31:0] d_rs1, d_rs2;
	genvar g_rf;
	generate
		for (g_rf = 0; g_rf < 8; g_rf = g_rf + 1) begin : g_rf_nib
			wire [4:0] ra_g = {d_skid_v_ra[8 + g_rf] ? d_skid_ra_n[g_rf][4] : i_rdata[19],
				d_skid_v_ra[g_rf] ? d_skid_ra_n[g_rf][3:0] : i_rdata[18:15]};
			wire [4:0] rb_g = {d_skid_v_rb[8 + g_rf] ? d_skid_rb_n[g_rf][4] : i_rdata[24],
				d_skid_v_rb[g_rf] ? d_skid_rb_n[g_rf][3:0] : i_rdata[23:20]};
			reg [3:0] rf_a_lo, rf_a_hi, rf_b_lo, rf_b_hi;
			always @(*) begin
				case (ra_g[3:0])
				4'd1:  rf_a_lo = rf[1][g_rf*4 +: 4];  4'd2:  rf_a_lo = rf[2][g_rf*4 +: 4];
				4'd3:  rf_a_lo = rf[3][g_rf*4 +: 4];  4'd4:  rf_a_lo = rf[4][g_rf*4 +: 4];
				4'd5:  rf_a_lo = rf[5][g_rf*4 +: 4];  4'd6:  rf_a_lo = rf[6][g_rf*4 +: 4];
				4'd7:  rf_a_lo = rf[7][g_rf*4 +: 4];  4'd8:  rf_a_lo = rf[8][g_rf*4 +: 4];
				4'd9:  rf_a_lo = rf[9][g_rf*4 +: 4];  4'd10: rf_a_lo = rf[10][g_rf*4 +: 4];
				4'd11: rf_a_lo = rf[11][g_rf*4 +: 4]; 4'd12: rf_a_lo = rf[12][g_rf*4 +: 4];
				4'd13: rf_a_lo = rf[13][g_rf*4 +: 4]; 4'd14: rf_a_lo = rf[14][g_rf*4 +: 4];
				4'd15: rf_a_lo = rf[15][g_rf*4 +: 4]; default: rf_a_lo = 4'd0;
				endcase
				case (ra_g[3:0])
				4'd0:  rf_a_hi = rf[16][g_rf*4 +: 4]; 4'd1:  rf_a_hi = rf[17][g_rf*4 +: 4];
				4'd2:  rf_a_hi = rf[18][g_rf*4 +: 4]; 4'd3:  rf_a_hi = rf[19][g_rf*4 +: 4];
				4'd4:  rf_a_hi = rf[20][g_rf*4 +: 4]; 4'd5:  rf_a_hi = rf[21][g_rf*4 +: 4];
				4'd6:  rf_a_hi = rf[22][g_rf*4 +: 4]; 4'd7:  rf_a_hi = rf[23][g_rf*4 +: 4];
				4'd8:  rf_a_hi = rf[24][g_rf*4 +: 4]; 4'd9:  rf_a_hi = rf[25][g_rf*4 +: 4];
				4'd10: rf_a_hi = rf[26][g_rf*4 +: 4]; 4'd11: rf_a_hi = rf[27][g_rf*4 +: 4];
				4'd12: rf_a_hi = rf[28][g_rf*4 +: 4]; 4'd13: rf_a_hi = rf[29][g_rf*4 +: 4];
				4'd14: rf_a_hi = rf[30][g_rf*4 +: 4]; default: rf_a_hi = rf[31][g_rf*4 +: 4];
				endcase
				case (rb_g[3:0])
				4'd1:  rf_b_lo = rf[1][g_rf*4 +: 4];  4'd2:  rf_b_lo = rf[2][g_rf*4 +: 4];
				4'd3:  rf_b_lo = rf[3][g_rf*4 +: 4];  4'd4:  rf_b_lo = rf[4][g_rf*4 +: 4];
				4'd5:  rf_b_lo = rf[5][g_rf*4 +: 4];  4'd6:  rf_b_lo = rf[6][g_rf*4 +: 4];
				4'd7:  rf_b_lo = rf[7][g_rf*4 +: 4];  4'd8:  rf_b_lo = rf[8][g_rf*4 +: 4];
				4'd9:  rf_b_lo = rf[9][g_rf*4 +: 4];  4'd10: rf_b_lo = rf[10][g_rf*4 +: 4];
				4'd11: rf_b_lo = rf[11][g_rf*4 +: 4]; 4'd12: rf_b_lo = rf[12][g_rf*4 +: 4];
				4'd13: rf_b_lo = rf[13][g_rf*4 +: 4]; 4'd14: rf_b_lo = rf[14][g_rf*4 +: 4];
				4'd15: rf_b_lo = rf[15][g_rf*4 +: 4]; default: rf_b_lo = 4'd0;
				endcase
				case (rb_g[3:0])
				4'd0:  rf_b_hi = rf[16][g_rf*4 +: 4]; 4'd1:  rf_b_hi = rf[17][g_rf*4 +: 4];
				4'd2:  rf_b_hi = rf[18][g_rf*4 +: 4]; 4'd3:  rf_b_hi = rf[19][g_rf*4 +: 4];
				4'd4:  rf_b_hi = rf[20][g_rf*4 +: 4]; 4'd5:  rf_b_hi = rf[21][g_rf*4 +: 4];
				4'd6:  rf_b_hi = rf[22][g_rf*4 +: 4]; 4'd7:  rf_b_hi = rf[23][g_rf*4 +: 4];
				4'd8:  rf_b_hi = rf[24][g_rf*4 +: 4]; 4'd9:  rf_b_hi = rf[25][g_rf*4 +: 4];
				4'd10: rf_b_hi = rf[26][g_rf*4 +: 4]; 4'd11: rf_b_hi = rf[27][g_rf*4 +: 4];
				4'd12: rf_b_hi = rf[28][g_rf*4 +: 4]; 4'd13: rf_b_hi = rf[29][g_rf*4 +: 4];
				4'd14: rf_b_hi = rf[30][g_rf*4 +: 4]; default: rf_b_hi = rf[31][g_rf*4 +: 4];
				endcase
			end
			wire [3:0] rf_a_w = ra_g[4] ? rf_a_hi : rf_a_lo;
			wire [3:0] rf_b_w = rb_g[4] ? rf_b_hi : rf_b_lo;
			assign d_rs1[g_rf*4 +: 4] = (w_wen_ra[g_rf] && (w_rd_ra[g_rf] == ra_g)) ? w_val_ra[g_rf*4 +: 4] : rf_a_w;
			assign d_rs2[g_rf*4 +: 4] = (w_wen_rb[g_rf] && (w_rd_rb[g_rf] == rb_g)) ? w_val_rb[g_rf*4 +: 4] : rf_b_w;
		end
	endgenerate
`else
	wire [31:0] d_inst = i_rdata;
	wire [31:0] d_inst_dec = i_rdata;
	wire [31:0] d_inst_imm = i_rdata;
	wire [4:0] d_ra = d_inst[19:15];
	wire [4:0] d_rb = d_inst[24:20];
	wire [31:0] d_rs1 = (d_ra == 5'd0) ? 32'd0 : (w_wen && w_rd == d_ra) ? w_val : rf[d_ra];
	wire [31:0] d_rs2 = (d_rb == 5'd0) ? 32'd0 : (w_wen && w_rd == d_rb) ? w_val : rf[d_rb];
`endif

	/* D: decode of d_inst for E-stage ALU pre-computation (timing at 200 MHz).
	 * Only ALU instructions (LUI, OP-IMM, OP) need pre-decoding here; loads/stores
	 * use ea_add directly, and JALR computes its target via jalr_t in stage E. */
	wire [6:0] d_opc = d_inst_dec[6:0];
	wire [2:0] d_f3  = d_inst_dec[14:12];
	wire [6:0] d_f7  = d_inst_dec[31:25];

	wire [11:0] d_imm_i_lo = d_inst_imm[31:20];
	wire [11:0] d_imm_s_lo = {d_inst_imm[31:25], d_inst_imm[11:7]};
	wire [31:0] d_imm_b = {{19{d_inst_imm[31]}}, d_inst_imm[31], d_inst_imm[7], d_inst_imm[30:25], d_inst_imm[11:8], 1'b0};
	wire [31:0] d_imm_j = {{11{d_inst_imm[31]}}, d_inst_imm[31], d_inst_imm[19:12], d_inst_imm[20], d_inst_imm[30:21], 1'b0};

	wire d_opc_op  = d_opc[1:0] == 2'b11;
	wire [4:0] d_op5 = d_opc[6:2];
	wire d_is_lui   = d_opc_op && d_op5 == 5'b01101;
	wire d_is_auipc = d_opc_op && d_op5 == 5'b00101;
	wire d_is_jal_lo = d_opc_op && d_op5 == 5'b11011;
	wire d_is_jal   = d_opc_op && d_op5 == 5'b11011;
	wire d_is_jal_hi = d_opc_op && d_op5 == 5'b11011;
	wire d_is_jalr  = d_opc_op && d_op5 == 5'b11001 && d_f3 == 3'd0;
	wire d_is_br    = d_opc_op && d_op5 == 5'b11000 && d_f3[2:1] != 2'b01;
	wire d_is_br_hi = d_opc_op && d_op5 == 5'b11000 && d_f3[2:1] != 2'b01;
	wire d_is_ld    = d_opc_op && d_op5 == 5'b00000 && (d_f3 == 3'd0 || d_f3 == 3'd1 || d_f3 == 3'd2 ||
		d_f3 == 3'd4 || d_f3 == 3'd5);
	wire d_is_st    = d_opc_op && d_op5 == 5'b01000 && (d_f3 == 3'd0 || d_f3 == 3'd1 || d_f3 == 3'd2);
	wire d_f7_0  = (d_f7 == 7'd0);
	wire d_f7_20 = (d_f7 == 7'h20);
	wire d_imm_bad  = (d_f3 == 3'd1 && !d_f7_0) || (d_f3 == 3'd5 && !d_f7_0 && !d_f7_20);
	wire d_is_imm   = d_opc_op && d_op5 == 5'b00100 && !d_imm_bad;
	wire d_is_op    = d_opc_op && d_op5 == 5'b01100 && (d_f7_0 || (d_f7_20 && (d_f3 == 3'd0 || d_f3 == 3'd5)));
	wire d_is_m     = d_opc_op && d_op5 == 5'b01100 && d_f7 == 7'd1;
	wire d_is_fence = d_opc_op && d_op5 == 5'b00011 && d_f3[2:1] == 2'b00;
	wire d_is_mret  = (d_inst_dec == 32'h3020_0073);
	wire d_is_wfi   = (d_inst_dec == 32'h1050_0073);
	wire d_leg_c = d_is_imm || d_is_op || d_is_m;
	wire d_leg_s = d_is_mret || d_is_wfi;
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire ku_f3_ld = !d_f3[2] ? (d_f3[1:0] != 2'b11) : !d_f3[1];
	wire ku_f3_st = !d_f3[2] && (d_f3[1:0] != 2'b11);
	wire ku_f3_br = (d_f3[2:1] != 2'b01);
	wire ku_f3_zr = (d_f3 == 3'd0);
	wire ku_f3_fn = (d_f3[2:1] == 2'b00);
	wire ku_ab_lo0 = (d_op5[2:0] == 3'b000) ? ku_f3_ld : (d_op5[2:0] == 3'b011) ? ku_f3_fn : (d_op5[2:0] == 3'b101);
	wire ku_ab_lo1 = (d_op5[2:0] == 3'b000) ? ku_f3_st : (d_op5[2:0] == 3'b101);
	wire ku_ab_lo  = d_op5[3] ? ku_ab_lo1 : ku_ab_lo0;
	wire ku_ab_hi  = (d_op5[2:0] == 3'b000) ? ku_f3_br : (d_op5[2:0] == 3'b001) ? ku_f3_zr : (d_op5[2:0] == 3'b011);
	wire ku_leg_ab_lo = d_opc_op && !d_op5[4] && ku_ab_lo;
	wire ku_leg_ab_hi = d_opc_op && d_op5[4] && d_op5[3] && ku_ab_hi;
	wire d_leg_ab  = ku_leg_ab_lo || ku_leg_ab_hi;

	wire ku_f7_lo4z  = (d_f7[4:1] == 4'd0) && !d_f7[6];
	wire ku_f7_z     = ku_f7_lo4z && !d_f7[5] && !d_f7[0];
	wire ku_f7_1     = ku_f7_lo4z && !d_f7[5] &&  d_f7[0];
	wire ku_f7_20    = ku_f7_lo4z &&  d_f7[5] && !d_f7[0];
	wire ku_imm_f7ok = (d_f3 == 3'd1) ? ku_f7_z : (d_f3 == 3'd5) ? (ku_f7_z || ku_f7_20) : 1'b1;
	wire ku_op_f7ok  = ku_f7_z || ku_f7_1 || (ku_f7_20 && (d_f3 == 3'd0 || d_f3 == 3'd5));
	wire ku_leg_c    = d_opc_op && !d_op5[4] && (d_op5[2:0] == 3'b100) && (d_op5[3] ? ku_op_f7ok : ku_imm_f7ok);
	wire ku_c_hdr    = d_opc_op && !d_op5[4] && (d_op5[2:0] == 3'b100);
	wire ku_c_imm_sh = ku_c_hdr && !d_op5[3] && (d_f3 == 3'd1 || d_f3 == 3'd5) && !d_f7[6] && (d_f7[4:0] == 5'd0) && (!d_f7[5] || d_f3[2]);
	wire ku_c_imm_ot = ku_c_hdr && !d_op5[3] && (d_f3 != 3'd1) && (d_f3 != 3'd5);
	wire ku_op_f7_50 = !(d_f7[5] && d_f7[0]) && (!d_f7[5] || d_f3 == 3'd0 || d_f3 == 3'd5);
	wire ku_c_op     = ku_c_hdr && d_op5[3] && ku_f7_lo4z && ku_op_f7_50;
	wire ku_sys_lo20 = (i_rdata[19:0] == 20'h00073);
	wire ku_sys_hi12 = (i_rdata[31:20] == 12'h302) || (i_rdata[31:20] == 12'h105);
	wire ku_leg_s    = ku_sys_lo20 && ku_sys_hi12;
	wire d_leg_cs    = ku_leg_c || ku_leg_s;
`else
	wire d_leg_a = d_is_lui || d_is_auipc || d_is_jal || d_is_jalr;
	wire d_leg_b = d_is_br || d_is_ld || d_is_st || d_is_fence;
	wire d_leg_ab = d_leg_a || d_leg_b;
	wire d_leg_cs = d_leg_c || d_leg_s;
`endif
	wire d_legal  = d_leg_ab || d_leg_cs;
	wire d_is_mem   = d_is_ld || d_is_st;
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire ku_rd_lo0 = (d_op5[2:0] == 3'b000) ? ku_f3_ld : (d_op5[2:0] == 3'b101);
	wire ku_rd_lo1 = (d_op5[2:0] == 3'b101);
	wire ku_rd_lo  = d_op5[3] ? ku_rd_lo1 : ku_rd_lo0;
	wire ku_rd_hi  = (d_op5[2:0] == 3'b001) ? ku_f3_zr : (d_op5[2:0] == 3'b011);
	wire ku_rd_ab  = d_opc_op && (d_op5[4] ? (d_op5[3] && ku_rd_hi) : ku_rd_lo);
	wire d_has_rd  = ku_rd_ab || ku_leg_c;
`else
	wire d_has_rd   = d_is_lui || d_is_auipc || d_is_jal || d_is_jalr || d_is_ld || d_is_imm || d_is_op || d_is_m;
`endif
	wire [11:0] d_ea_b_lo  = d_is_st ? d_imm_s_lo : d_imm_i_lo;
	wire [31:0] d_pc_imm_b = {
		(d_is_jal_hi || d_is_br_hi) ? {12{d_inst[31]}} : d_inst[31:20],
		d_is_br_hi ? {8{d_inst[31]}} : d_inst[19:12],
		d_is_jal_lo ? d_imm_j[11:0] : (d_is_br ? d_imm_b[11:0] : 12'd0)
	};

	wire d_is_u_type = d_is_lui || d_is_auipc;
	wire [19:0] d_alu_b_imm_lo = d_is_u_type ? {d_inst[19:12], 12'd0} : {{8{d_inst[31]}}, d_imm_i_lo};
	wire [11:0] d_alu_b_imm_hi = d_inst[31:20];
	wire d_alu_b_sel_imm = d_is_lui || d_is_imm || d_is_auipc;
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire d_is_alu = i_rdata[4] && !(i_rdata[5] && !i_rdata[2] && i_rdata[25]);
	wire ku_sa_lo  = !d_op5[4] && (d_op5[2:0] == 3'b000) && (d_op5[3] ? ku_f3_st : ku_f3_ld);
	wire ku_slow_a = d_opc_op && ((d_op5[4:3] == 2'b11) ? ku_ab_hi : ku_sa_lo);
	wire ku_wfi    = (i_rdata[6:2] == 5'b11100 && !i_rdata[30]);
	wire d_is_fast = !(ku_slow_a || d_is_alu || d_is_m || ku_wfi);
`else
	wire d_is_alu = d_is_lui || d_is_imm || d_is_op || d_is_auipc;
	wire d_is_fast = !(d_is_mem || d_is_br || d_is_jalr || d_is_jal) && !(d_is_alu || d_is_m || d_is_wfi);
`endif
	wire [6:0] d_opc_b = d_inst_imm[6:0];
	wire [2:0] d_f3_b  = d_inst_imm[14:12];
	wire [6:0] d_f7_b  = d_inst_imm[31:25];
	wire d_f7_b_0      = (d_f7_b == 7'd0);
	wire d_is_br_b     = (d_opc_b[1:0] == 2'b11) && (d_opc_b[6:2] == 5'b11000) && (d_f3_b[2:1] != 2'b01);
	wire d_f7_b_20     = (d_f7_b == 7'h20);
	wire d_imm_bad_b   = (d_f3_b == 3'd1 && !d_f7_b_0) || (d_f3_b == 3'd5 && !d_f7_b_0 && !d_f7_b_20);
	wire d_is_imm_b    = (d_opc_b == OPC_IMM) && !d_imm_bad_b;
	wire d_is_op_b     = (d_opc_b == OPC_OP) && (d_f7_b_0 || (d_f7_b_20 && (d_f3_b == 3'd0 || d_f3_b == 3'd5)));
	wire d_is_alu_a    = (d_opc_b == OPC_LUI) || d_is_imm_b || d_is_op_b || (d_opc_b == OPC_AUIPC);

	wire [3:0] d_alu_norm =
		(d_f3 == 3'd0) ? ((d_is_op && d_f7[5]) ? A_SUB : A_ADD) :
		(d_f3 == 3'd1) ? A_SLL :
		(d_f3 == 3'd2) ? A_SLT :
		(d_f3 == 3'd3) ? A_SLTU :
		(d_f3 == 3'd4) ? A_XOR :
		(d_f3 == 3'd5) ? (d_f7[5] ? A_SRA : A_SRL) :
		(d_f3 == 3'd6) ? A_OR : A_AND;
	wire [3:0] d_alu_op = d_is_lui ? A_PASS_B : (d_is_auipc ? A_ADD : d_alu_norm);

	/* E: decode precomputed in D. */
	wire [4:0] rd      = rd_e;
	wire [2:0] f3      = f3_e;
	wire is_jal        = is_jal_e;
	wire is_jalr       = is_jalr_e;
	wire is_br         = is_br_e;
	wire is_ld         = is_ld_e;
	wire is_st         = is_st_e;
	wire is_m          = is_m_e;
	wire is_mret       = is_mret_e;
	wire is_wfi        = is_wfi_e;
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire legal         = legal_ab_lo_e || legal_ab_hi_e || legal_c_imm_sh_e || legal_c_imm_oth_e || legal_c_op_e || (legal_s_lo_e && legal_s_hi_e);
	wire is_mem        = is_mem_e;
	wire has_rd        = has_rd_ab_e || legal_c_imm_sh_e || legal_c_imm_oth_e || legal_c_op_e;
`else
	wire legal         = legal_ab_e || legal_cs_e;
	wire is_mem        = is_mem_e;
	wire has_rd        = has_rd_e;
`endif

	/* E's operands: W holds the instruction just before it (program order). */
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire [31:0] rs1 = {
		fwd1_e3 ? w_val[31:24] : (rs1_w_hit_e ? w_val_d_e[31:24] : rs1_e[31:24]),
		fwd1_e2 ? w_val[23:16] : (rs1_w_hit_e ? w_val_d_e[23:16] : rs1_e[23:16]),
		fwd1_e1 ? w_val[15:8]  : (rs1_w_hit_e ? w_val_d_e[15:8]  : rs1_e[15:8]),
		fwd1_e0 ? w_val[7:0]   : (rs1_w_hit_e ? w_val_d_e[7:0]   : rs1_e[7:0])
	};
	wire [31:0] rs2 = {
		fwd2_e3 ? w_val[31:24] : (rs2_w_hit_e ? w_val_d_e[31:24] : rs2_e[31:24]),
		fwd2_e2 ? w_val[23:16] : (rs2_w_hit_e ? w_val_d_e[23:16] : rs2_e[23:16]),
		fwd2_e1 ? w_val[15:8]  : (rs2_w_hit_e ? w_val_d_e[15:8]  : rs2_e[15:8]),
		fwd2_e0 ? w_val[7:0]   : (rs2_w_hit_e ? w_val_d_e[7:0]   : rs2_e[7:0])
	};
`else
	wire [31:0] rs1 = {
		fwd1_e3 ? w_val[31:24] : rs1_e[31:24],
		fwd1_e2 ? w_val[23:16] : rs1_e[23:16],
		fwd1_e1 ? w_val[15:8]  : rs1_e[15:8],
		fwd1_e0 ? w_val[7:0]   : rs1_e[7:0]
	};
	wire [31:0] rs2 = {
		fwd2_e3 ? w_val[31:24] : rs2_e[31:24],
		fwd2_e2 ? w_val[23:16] : rs2_e[23:16],
		fwd2_e1 ? w_val[15:8]  : rs2_e[15:8],
		fwd2_e0 ? w_val[7:0]   : rs2_e[7:0]
	};
`endif

	/* ALU: registered operands on Cycle 0 (alu_issue), alu_y_r on Cycle 1 (alu_s1_r), wb on Cycle 2 (alu_s2_r). */
	wire [31:0] alu_b_imm_e = {alu_b_u_e ? alu_b_imm_hi_e : {12{alu_b_i_sign_e}}, alu_b_imm_lo_e};
	wire [31:0] alu_b = {
		alu_b_sel_imm_b_r[3] ? alu_b_imm_e[31:24] : rs2[31:24],
		alu_b_sel_imm_b_r[2] ? alu_b_imm_e[23:16] : rs2[23:16],
		alu_b_sel_imm_b_r[1] ? alu_b_imm_e[15:8]  : rs2[15:8],
		alu_b_sel_imm_b_r[0] ? alu_b_imm_e[7:0]   : rs2[7:0]
	};
	wire [3:0] alu_op = alu_op_e;
	wire [31:0] alu_y;
	wire alu_eq, alu_lt, alu_ltu;
	reg irq_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] irq_r_b, in_irq_b;
	reg alu_s1_r, alu_s2_r;
	reg [31:0] alu_a_r, alu_b_r, alu_y_r;
`ifdef SYNTH_ASIC
	wire [4:0] sh_b_l = alu_b_sel_imm_b_r[4] ? alu_b_imm_e[4:0] : (fwd2_e4 ? w_val[4:0] : rs2_e[4:0]);
	wire [4:0] sh_b_r = alu_b_sel_imm_b_r[5] ? alu_b_imm_e[4:0] : (fwd2_e5 ? w_val[4:0] : rs2_e[4:0]);
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] sh_l_r [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] sh_r_r [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] sh_r0_hi_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] sh_rfill_r, alu_sll_r, alu_shr_r;
	wire [31:0] alu_y_lo, alu_y_hi;
	wire alu_eq_hi, alu_lt_hi, alu_ltu_hi;
	atg_cpu_alu #(.NO_SHIFT(1)) alu (
		.op(alu_op_lo_e), .a(alu_a_r), .b(alu_b_r),
		.y(alu_y_lo), .eq(alu_eq), .lt(alu_lt), .ltu(alu_ltu)
	);
	atg_cpu_alu #(.NO_SHIFT(1)) alu_hi (
		.op(alu_op_hi_e), .a(alu_a_r), .b(alu_b_r),
		.y(alu_y_hi), .eq(alu_eq_hi), .lt(alu_lt_hi), .ltu(alu_ltu_hi)
	);
	assign alu_y = {alu_y_hi[31:16], alu_y_lo[15:0]};
	wire [31:0] sh_y;
	genvar g_shb, g_shj, g_shi;
	generate
		for (g_shb = 0; g_shb < 8; g_shb = g_shb + 1) begin : g_sh_nib
			localparam integer SH_BASE = g_shb * 4;
			wire [10:0] tl_w, tr_w;
			wire [3:0] yl_w, yr_w;
			for (g_shj = 0; g_shj < 11; g_shj = g_shj + 1) begin : g_sht
				localparam integer PL0 = SH_BASE - 7 + g_shj;
				localparam integer PL1 = SH_BASE - 15 + g_shj;
				localparam integer PL2 = SH_BASE - 23 + g_shj;
				localparam integer PL3 = SH_BASE - 31 + g_shj;
				localparam integer PR0 = SH_BASE + g_shj;
				localparam integer PR1 = SH_BASE + g_shj + 8;
				localparam integer PR2 = SH_BASE + g_shj + 16;
				localparam integer PR3 = SH_BASE + g_shj + 24;
				wire l0 = (PL0 >= 0 && PL0 < 32) ? alu_a_r[PL0] : 1'b0;
				wire l1 = (PL1 >= 0 && PL1 < 32) ? alu_a_r[PL1] : 1'b0;
				wire l2 = (PL2 >= 0 && PL2 < 32) ? alu_a_r[PL2] : 1'b0;
				wire l3 = (PL3 >= 0 && PL3 < 32) ? alu_a_r[PL3] : 1'b0;
				assign tl_w[g_shj] = (sh_l_r[g_shb][4:3] == 2'd0) ? l0 :
					(sh_l_r[g_shb][4:3] == 2'd1) ? l1 :
					(sh_l_r[g_shb][4:3] == 2'd2) ? l2 : l3;
				wire r0 = (PR0 < 32) ? alu_a_r[PR0] : sh_rfill_r[g_shb];
				wire r1 = (PR1 < 32) ? alu_a_r[PR1] : sh_rfill_r[g_shb];
				wire r2 = (PR2 < 32) ? alu_a_r[PR2] : sh_rfill_r[g_shb];
				wire r3 = (PR3 < 32) ? alu_a_r[PR3] : sh_rfill_r[g_shb];
				wire [1:0] sr_hi = (g_shb == 0 && g_shj >= 6) ? sh_r0_hi_r[4:3] : sh_r_r[g_shb][4:3];
				assign tr_w[g_shj] = (sr_hi == 2'd0) ? r0 :
					(sr_hi == 2'd1) ? r1 :
					(sr_hi == 2'd2) ? r2 : r3;
			end
			for (g_shi = 0; g_shi < 4; g_shi = g_shi + 1) begin : g_shy
				wire [7:0] tl_slice = {
					tl_w[g_shi], tl_w[g_shi+1], tl_w[g_shi+2], tl_w[g_shi+3],
					tl_w[g_shi+4], tl_w[g_shi+5], tl_w[g_shi+6], tl_w[g_shi+7]
				};
				wire [7:0] tr_slice = tr_w[g_shi +: 8];
				assign yl_w[g_shi] = tl_slice[sh_l_r[g_shb][2:0]];
				assign yr_w[g_shi] = tr_slice[sh_r_r[g_shb][2:0]];
				assign sh_y[SH_BASE + g_shi] = alu_sll_r[g_shb] ? yl_w[g_shi] :
					alu_shr_r[g_shb] ? yr_w[g_shi] : alu_y[SH_BASE + g_shi];
			end
		end
	endgenerate
`else
	atg_cpu_alu alu (
		.op(alu_op), .a(alu_a_r), .b(alu_b_r),
		.y(alu_y), .eq(alu_eq), .lt(alu_lt), .ltu(alu_ltu)
	);
	wire [31:0] sh_y = alu_y;
`endif

	/* Parallel prefix branch comparator on resolved op1_r and op2_r (registered into jump_taken_r). */
	wire br_eq = (op1_r[31:24] == op2_r[31:24]) && (op1_r[23:16] == op2_r[23:16]) &&
		(op1_r[15:8] == op2_r[15:8]) && (op1_r[7:0] == op2_r[7:0]);
	wire br_ltu = fn_cmp_lt(op1_r, op2_r);
	wire br_lt  = fn_cmp_lt({~op1_r[31], op1_r[30:0]}, {~op2_r[31], op2_r[30:0]});
	wire [31:0] br_y = 32'd0;

	/* Fast 4-way branch condition from pre-decoded jump/branch type & polarity-adjusted br_*_p_r flags. */
	wire br_cond_pend = br_sel_j_e | (br_sel_eq_e & br_eq_p_r) |
		(br_sel_lt_e & br_lt_p_r) | (br_sel_ltu_e & br_ltu_p_r);
	wire jump_taken_pend = jump_pend_r && br_cond_pend;
	wire [15:0] jump_taken_pend_b;
	genvar g_jtp;
	generate
		for (g_jtp = 0; g_jtp < 16; g_jtp = g_jtp + 1) begin : g_jtp_rep
			wire bcp_k = br_sel_j_b[g_jtp & 7] | (br_sel_eq_b[g_jtp & 7] & br_eq_p_b[g_jtp & 7]) |
				(br_sel_lt_b[g_jtp & 7] & br_lt_p_b[g_jtp & 7]) | (br_sel_ltu_b[g_jtp & 7] & br_ltu_p_b[g_jtp & 7]);
			assign jump_taken_pend_b[g_jtp] = jump_pend_b[g_jtp & 7] && bcp_k;
		end
	endgenerate

	/*
	 * Fast Kogge-Stone effective address (from op1_r) and branch target.
	 */
	wire [31:0] ea_b = {{4{ea_b_hi_e[4]}}, {4{ea_b_hi_e[3]}}, {4{ea_b_hi_e[2]}}, {4{ea_b_hi_e[1]}}, {4{ea_b_hi_e[0]}}, ea_b_lo_e};
	wire [32:0] ea_res = fn_ks_add32(op1_r, ea_b, 1'b0);
	wire [31:0] ea_full = ea_res[31:0];
	wire ea_co = ea_res[32];
	wire [1:0] ea_p = {op1_r[1] ^ ea_b[1] ^ (op1_r[0] & ea_b[0]), op1_r[0] ^ ea_b[0]};
	wire [1:0] ea_p_m0 = {op1_p_r[0][1] ^ ea_b_lo_p_r[0][1] ^ (op1_p_r[0][0] & ea_b_lo_p_r[0][0]), op1_p_r[0][0] ^ ea_b_lo_p_r[0][0]};
	wire [1:0] ea_p_m1 = {op1_p_r[1][1] ^ ea_b_lo_p_r[1][1] ^ (op1_p_r[1][0] & ea_b_lo_p_r[1][0]), op1_p_r[1][0] ^ ea_b_lo_p_r[1][0]};
	wire [1:0] ea_p_m2 = {op1_p_r[2][1] ^ ea_b_lo_p_r[2][1] ^ (op1_p_r[2][0] & ea_b_lo_p_r[2][0]), op1_p_r[2][0] ^ ea_b_lo_p_r[2][0]};
	wire [1:0] ea_p_m3 = {op1_p_r[3][1] ^ ea_b_lo_p_r[3][1] ^ (op1_p_r[3][0] & ea_b_lo_p_r[3][0]), op1_p_r[3][0] ^ ea_b_lo_p_r[3][0]};

	wire [31:0] pc_imm_b = pc_imm_b_e;
	wire [32:0] pi_res = fn_ks_add32(pc_e, pc_imm_b, 1'b0);
	wire [31:0] pc_imm = pi_res[31:0];
	wire pc_imm_co = pi_res[32];

	wire [31:0] link = pc_e4;
	wire [1:0] pc_imm_lo = {pc_e[1] ^ pc_imm_b[1] ^ (pc_e[0] & pc_imm_b[0]), pc_e[0] ^ pc_imm_b[0]};
	wire [31:0] jalr_t = {ea_full[31:1], 1'b0};
	wire taken = is_mret | jump_taken_pend;
	wire [31:0] target = is_mret ? mepc : jump_tgt_r;
	wire [1:0] target_lo = is_mret ? mepc[1:0] : jump_tgt_r[1:0];

	/* Multiply/divide. */
	wire md_busy, md_done;
	wire [31:0] md_y;

`ifdef SYNTH_ASIC
	wire [1:0] d_f3_mp = d_skid_v_b[1] ? d_skid_inst[13:12] : i_rdata[13:12];
`else
	wire [1:0] d_f3_mp = d_f3[1:0];
`endif
	/* Faults of the instruction in E (memory misalignment checked on mem_prep_r from op1_r). */
	wire mis_mem = mem_prep_r && (f3_dbe_r[1] ? (ea_p[1] | ea_p[0]) : (f3_dbe_r[0] & ea_p[0]));
	wire mis_mem_f = mem_prep_r && (f3_dbe_p9_r[1] ? (ea_p_m3[1] | ea_p_m3[0]) : (f3_dbe_p9_r[0] & ea_p_m3[0]));
	wire [10:0] mem_prep_ok_b;
	genvar g_mp;
	generate
		for (g_mp = 0; g_mp < 11; g_mp = g_mp + 1) begin : g_mp_ok
			wire [1:0] f3_m_k =
				(g_mp == 0) ? f3_dbe_p0_r : (g_mp == 1) ? f3_dbe_p1_r :
				(g_mp == 2) ? f3_dbe_p2_r : (g_mp == 3) ? f3_dbe_p3_r :
				(g_mp == 4) ? f3_dbe_p4_r : (g_mp == 5) ? f3_dbe_p5_r :
				(g_mp == 6) ? f3_dbe_p6_r : (g_mp == 7) ? f3_dbe_p7_r :
				(g_mp == 8) ? f3_dbe_p8_r : f3_dbe_p9_r;
			wire [1:0] ea_m_k =
				(g_mp < 3) ? ea_p_m0 :
				(g_mp < 6) ? ea_p_m1 :
				(g_mp < 9) ? ea_p_m2 : ea_p_m3;
			wire mis_m_k = f3_m_k[1] ? (ea_m_k[1] | ea_m_k[0]) : (f3_m_k[0] & ea_m_k[0]);
			assign mem_prep_ok_b[g_mp] = mem_prep_b[g_mp] && !mis_m_k;
		end
	endgenerate
	wire mis_jump = taken && target_lo != 2'd0;
	wire pc_out = pc_out_e;
	wire bad = !legal || mis_mem || mis_jump || pc_out;
	wire [3:0] bad_b;
	genvar g_bb;
	generate
		for (g_bb = 0; g_bb < 4; g_bb = g_bb + 1) begin : g_bad_rep
			assign bad_b[g_bb] = !legal_b[g_bb] || mis_mem || mis_jump || pc_out_bad_b[g_bb];
		end
	endgenerate

	/* Execution control (flattened: exec and issue signals bypass take_irq). */
	wire [4:0] run_b = (HAS_RUN_REP != 0) ? run_rep : {5{run}};
	wire unused_run_rep = &{1'b0, run, run_rep};
	wire irq_cond = irq_r && !in_irq;
	wire [7:0] irq_cond_b = irq_r_b & ~in_irq_b;
	wire take_irq = e_vld && !e_busy && !faulted && run_b[0] && irq_cond;
	wire exec_nf  = e_vld && (e_busy || (run_b[0] && !irq_cond));
	wire do_fault_raw    = (exec_nf && (!legal || mis_jump || pc_out)) || mis_mem;
	wire do_fault_raw_hi = (exec_nf && (!legal_f_r || mis_jump || pc_out_f_r)) || mis_mem_f;
	wire do_fault = !faulted && do_fault_raw;
	wire [15:0] do_fault_b;
	wire [3:0] do_fault_cause = pc_out ? 4'd1 : (!legal ? 4'd2 : (mis_jump ? 4'd0 : (is_ld ? 4'd4 : 4'd6)));
	/* A faulting instruction may still "complete" (it writes nothing and
	 * the core stops the next cycle), so e_done does not wait for the
	 * fault checks (timing). */
	wire [9:0] e_done_other_g;
	wire [27:0] e_done_nf_g, d_adv_nf_g, d_adv_g;
	wire [6:0] fast_done_g;
	genvar gg;
	generate
		for (gg = 0; gg < 10; gg = gg + 1) begin : g_edo_rep
			assign e_done_other_g[gg] = mem_done_d[gg] | jump_pend_d[gg] | alu_s2_d[gg] | md_done;
		end
		for (gg = 0; gg < 7; gg = gg + 1) begin : g_fdone
			assign fast_done_g[gg] = e_vld_d[gg*3] && run_b[0] && !irq_cond_b[gg & 7] && ((is_wfi_e & irq_r_b[gg & 7]) | is_fast_e);
		end
		for (gg = 0; gg < 28; gg = gg + 1) begin : g_dadv
			assign e_done_nf_g[gg] = e_done_other_g[gg % 10] | fast_done_g[(gg < 25) ? (gg >> 2) : 6];
			assign d_adv_nf_g[gg]  = d_vld_d[gg] && (!e_vld_d[gg] || e_done_nf_g[gg]);
			assign d_adv_g[gg]     = !faulted_d[gg] && d_adv_nf_g[gg];
		end
		for (gg = 0; gg < 16; gg = gg + 1) begin : g_df_b
			assign do_fault_b[gg] = !faulted_f[gg] && ((gg < 8) ? do_fault_raw : do_fault_raw_hi);
		end
	endgenerate
	wire d_adv_extra = !faulted_d[24] && d_vld_d[24] && (!e_vld_d[24] || e_done_nf_g[24]);
	wire [14:0] alu_issue_s;
	genvar ga;
	generate
		for (ga = 0; ga < 15; ga = ga + 1) begin : g_alui
			assign alu_issue_s[ga] = !faulted_alu[ga] && e_vld_alu[ga] && !e_busy_alu[ga] &&
				run_b[1] && !irq_cond_b[ga & 7] && !pc_out_alu_b[ga >> 2] && is_alu_alu[ga] && !alu_s1_alu[ga] && !alu_s2_alu[ga];
		end
	endgenerate

	wire issue_base_nf = e_vld && !e_busy && run_b[0] && !irq_cond && !pc_out;
	wire issue_base = !faulted && issue_base_nf;
	wire md_issue_nf   = issue_base_nf && is_m && !md_s1_busy_r;
	wire mem_issue_nf  = issue_base_nf && is_mem && !mem_prep_r && !mem_req_r && !mem_done_r;
	wire jump_issue_nf = issue_base_nf && (is_br || is_jalr || is_jal) && !jump_s1_r && !jump_pend_r;
	wire alu_issue_nf  = issue_base_nf && is_alu_e && !alu_s1_r && !alu_s2_r;
	wire md_issue   = !faulted_e[0] && md_issue_nf;
	wire mem_issue  = !faulted_e[0] && mem_issue_nf;
	wire jump_issue = !faulted_e[0] && jump_issue_nf;
	wire alu_issue  = !faulted_e[0] && alu_issue_nf;
	wire [12:0] op12_en_b;
	genvar g_op;
	generate
		for (g_op = 0; g_op < 13; g_op = g_op + 1) begin : g_open
			wire ib_k = !faulted_alu[g_op] && e_vld_alu[g_op] && !e_busy_alu[g_op] && run_b[2] && !irq_cond_b[g_op & 7] && !pc_out_bad_b[g_op % 4];
			wire mem_k = ib_k && is_mem && !mem_prep_r && !mem_req_r && !mem_done_r;
			wire jmp_k = ib_k && (is_br || is_jalr || is_jal) && !jump_s1_r && !jump_pend_r;
			wire md_k  = ib_k && is_m && !md_s1_op_r;
			assign op12_en_b[g_op] = mem_k || jmp_k || md_k;
		end
	endgenerate
	wire fast_done_nofault = e_vld && run_b[0] && !irq_cond && ((is_wfi && irq_r) | is_fast_e);
	wire e_done_other = mem_done_r | jump_pend_r | alu_s2_r | md_done;
	wire e_done_nofault = e_done_other | fast_done_nofault;
	wire e_done = e_done_other | (!faulted_ctl && fast_done_nofault);

	wire exec_ok_nf = e_vld && !e_busy && run_b[0];
	wire exec_ok = !faulted && exec_ok_nf;
	wire take_irq_nf = exec_ok_nf && irq_cond;
	wire taken_done_nf = jump_taken_pend || (exec_ok_nf && !irq_cond && is_mret_ctl);
	wire taken_done = jump_taken_pend || (exec_ok && !irq_cond && is_mret_ctl);
	wire redirect_nf = jump_taken_pend || (exec_ok_nf && (irq_cond ? !e_busy : is_mret_ctl));
	wire redirect = jump_taken_pend || (exec_ok && (irq_cond ? !e_busy : is_mret_ctl));
	/* D moves into E when E is empty or completes (and nothing is flushed). */
	/* E takes D's instruction when it is empty or completes; a redirect
	 * only marks it invalid (the data registers do not wait for it). */
	wire e_free = !e_vld || e_done;
	wire d_adv_nf = d_adv_nf_g[0];
	wire d_adv = d_adv_g[0];
	wire [57:0] redirect_nf_b;
	wire [7:0] take_irq_nf_b;
	wire [3:0] e_done_nf_b;
	wire [50:0] e_done_wb_b;
	genvar g_df;
	generate
		for (g_df = 0; g_df < 58; g_df = g_df + 1) begin : g_red_rep
			localparam integer ALU_RIDX = g_df % 15;
			assign redirect_nf_b[g_df] = jump_taken_pend_b[g_df & 15] ||
				(!e_busy_alu[ALU_RIDX] && e_vld_alu[ALU_RIDX] && run_b[3] && (irq_cond_b[g_df & 7] || is_mret_ctl));
		end
		for (g_df = 0; g_df < 8; g_df = g_df + 1) begin : g_tiq_rep
			assign take_irq_nf_b[g_df] = e_vld_alu[g_df] && !e_busy_alu[g_df] && run_b[3] && irq_cond_b[g_df & 7];
		end
		for (g_df = 0; g_df < 4; g_df = g_df + 1) begin : g_edn_rep
			assign e_done_nf_b[g_df] = e_done_other_g[g_df] |
				(e_vld_alu[g_df] && run_b[0] && !irq_cond_b[g_df & 7] && ((is_wfi_e & irq_r_b[g_df & 7]) | is_fast_e));
		end
		for (g_df = 0; g_df < 51; g_df = g_df + 1) begin : g_edwb_rep
			localparam integer DK_IDX = g_df % 25;
			assign e_done_wb_b[g_df] = e_done_other_g[g_df % 10] |
				(!faulted_d[DK_IDX] && fast_done_g[DK_IDX / 4]);
		end
	endgenerate
`ifdef SYNTH_ASIC
	wire [26:0] d_free_nf_b;
	wire [31:0] i_en_nf_b;
	genvar g_df_f;
	generate
		for (g_df_f = 0; g_df_f < 27; g_df_f = g_df_f + 1) begin : g_df_rep
			localparam integer EV_IDX = (g_df_f >= 24) ? (g_df_f - 24) : (g_df_f >= 16) ? (g_df_f - 16) : (g_df_f >> 1);
			localparam integer D_IDX  = (g_df_f >= 25) ? (g_df_f - 25) : g_df_f;
			wire ed_k = e_done_other_g[g_df_f % 10] |
				(e_vld_b[EV_IDX] && run_b[4] && !irq_cond_b[g_df_f & 7] && ((is_wfi_e & irq_r_b[g_df_f & 7]) | is_fast_e));
			assign d_free_nf_b[g_df_f] = !d_vld_d[D_IDX] || !e_vld_b[EV_IDX] || ed_k;
		end
		for (g_df_f = 0; g_df_f < 32; g_df_f = g_df_f + 1) begin : g_ie_rep
			localparam integer FI_IDX = (g_df_f < 8) ? g_df_f : (g_df_f < 12) ? (g_df_f + 3) : (g_df_f < 24) ? (g_df_f - 12) : (g_df_f - 24);
			localparam integer HV_IDX = (g_df_f < 12) ? (g_df_f + 11) : (g_df_f - 1);
			assign i_en_nf_b[g_df_f] = !f2_hold_v_b[HV_IDX] && (!f2_vld_b[HV_IDX] || d_free_nf_b[FI_IDX]);
		end
	endgenerate
	wire d_free_nf = d_free_nf_b[0];
	wire i_en_nf = i_en_nf_b[0];
`else
	wire i_en_nf = !d_vld || !e_vld || e_done_nofault;
`endif

	assign i_en = !faulted_ctl && i_en_nf;
`ifdef SYNTH_ASIC
	assign i_addr = {pc_f_io, 2'b00};
`else
	assign i_addr = {pc_f[31:2], 2'b00};
`endif
	assign stopped = faulted || (!run_b[0] && !e_busy);

	/* Data port (fully registered via mem_issue so atg_cpu_win receives clean FFs). */
	assign d_valid = d_valid_r;
	assign d_write = d_write_r;
	assign d_addr  = d_addr_r;
	reg [3:0]  d_be_c;
	wire [31:0] d_wdata_c = {
		(f3_dw_hi1_r[1:0] == 2'd0) ? d_op2_lo_r : (f3_dw_hi1_r[1:0] == 2'd1) ? op2_r[15:8] : op2_r[31:24],
		(f3_dw_hi0_r[1:0] == 2'd0) ? d_op2_lo_r : (f3_dw_hi0_r[1:0] == 2'd1) ? d_op2_lo_r  : op2_r[23:16],
		(f3_dw_lo_r[1:0]  == 2'd0) ? d_op2_lo_r : op2_r[15:8],
		d_op2_lo_r
	};

	always @(*) begin
		case (f3_dbe_r[1:0])
		2'd0: d_be_c = ea_p == 2'd0 ? 4'b0001 : ea_p == 2'd1 ? 4'b0010 : ea_p == 2'd2 ? 4'b0100 : 4'b1000;
		2'd1: d_be_c = ea_p[1] ? 4'b1100 : 4'b0011;
		default: d_be_c = 4'b1111;
		endcase
	end

	/* Split load alignment (mem_req_r && d_ready -> mem_rdata_r) and width/sign decode (mem_done_r -> w_val). */
	(* keep = "true", equivalent_register_removal = "no" *) reg ld_s7_b1, ld_s7_b2, ld_s7_b3, ld_s15_b2, ld_s15_b3;
	wire [31:0] ld_sh_w = {
		ea_r_b3 == 2'd0 ? d_rdata[31:24] : 8'd0,
		ea_r_b2 == 2'd0 ? d_rdata[23:16] : ea_r_b2 == 2'd1 ? d_rdata[31:24] : 8'd0,
		ea_r_b1 == 2'd0 ? d_rdata[15:8]  : ea_r_b1 == 2'd1 ? d_rdata[23:16] : ea_r_b1 == 2'd2 ? d_rdata[31:24] : 8'd0,
		ea_r_b0 == 2'd0 ? d_rdata[7:0]   : ea_r_b0 == 2'd1 ? d_rdata[15:8]  : ea_r_b0 == 2'd2 ? d_rdata[23:16] : d_rdata[31:24]
	};
	wire [31:0] ld_val = {
		(f3_ld2_r == 3'd0) ? {8{ld_s7_b3}} : (f3_ld2_r == 3'd1) ? {8{ld_s15_b3}} :
			(f3_ld2_r == 3'd4 || f3_ld2_r == 3'd5) ? 8'd0 : mem_rdata_r[31:24],
		(f3_ld1_r == 3'd0) ? {8{ld_s7_b2}} : (f3_ld1_r == 3'd1) ? {8{ld_s15_b2}} :
			(f3_ld1_r == 3'd4 || f3_ld1_r == 3'd5) ? 8'd0 : mem_rdata_r[23:16],
		(f3_ld0_r == 3'd0) ? {8{ld_s7_b1}} : (f3_ld0_r == 3'd4) ? 8'd0 : mem_rdata_r[15:8],
		mem_rdata_r[7:0]
	};

	/* Write-back value: split into 4x8b replicated muxes (fanout <= 8 on is_alu_wb / alu_s2_wb). */
	wire [31:0] other_wb = {
		is_ld_wb[3] ? ld_val[31:24] : (is_m_wb[3] ? md_y[31:24] : link[31:24]),
		is_ld_wb[2] ? ld_val[23:16] : (is_m_wb[2] ? md_y[23:16] : link[23:16]),
		is_ld_wb[1] ? ld_val[15:8]  : (is_m_wb[1] ? md_y[15:8]  : link[15:8]),
		is_ld_wb[0] ? ld_val[7:0]   : (is_m_wb[0] ? md_y[7:0]   : link[7:0])
	};
	wire [31:0] wb = {
		is_alu_wb[3] ? alu_y_r[31:24] : other_wb[31:24],
		is_alu_wb[2] ? alu_y_r[23:16] : other_wb[23:16],
		is_alu_wb[1] ? alu_y_r[15:8]  : other_wb[15:8],
		is_alu_wb[0] ? alu_y_r[7:0]   : other_wb[7:0]
	};

	/* W: the register write split into 8 banks x 4 regs so every enable fanout <= 16. */
	integer rfi, rfs;
	always @(posedge clk) begin
		for (rfi = 0; rfi < 4; rfi = rfi + 1) begin
			for (rfs = 0; rfs < 4; rfs = rfs + 1) begin
				if (!(rfi == 0 && rfs == 0)) begin
					if (w_wen_bk_lo[rfi] && (w_rd_bk[rfi] == rfs[1:0]))
						rf[{rfi[2:0], rfs[1:0]}][15:0] <= w_val_lo[15:0];
					if (w_wen_bk_hi[rfi] && (w_rd_bk[rfi] == rfs[1:0]))
						rf[{rfi[2:0], rfs[1:0]}][31:16] <= w_val_lo[31:16];
				end
			end
		end
		for (rfi = 4; rfi < 8; rfi = rfi + 1) begin
			for (rfs = 0; rfs < 4; rfs = rfs + 1) begin
				if (w_wen_bk_lo[rfi] && (w_rd_bk[rfi] == rfs[1:0]))
					rf[{rfi[2:0], rfs[1:0]}][15:0] <= w_val_hi[15:0];
				if (w_wen_bk_hi[rfi] && (w_rd_bk[rfi] == rfs[1:0]))
					rf[{rfi[2:0], rfs[1:0]}][31:16] <= w_val_hi[31:16];
			end
		end
	end

	atg_cpu_muldiv muldiv (
		.clk(clk), .rst_n(rst_n), .start(md_s1_r), .op(f3_mul_r), .a(md_op1_r), .b(md_op2_r),
		.busy(md_busy), .done(md_done), .y(md_y)
	);

	integer rpi;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			pc_f <= 32'd0;
			d_vld <= 1'b0;
`ifdef SYNTH_ASIC
			f2_vld <= 1'b0;
			f2_hold_v <= 1'b0;
			d_skid_v <= 1'b0;
			f2_vld_b <= 33'd0;
			f2_hold_v_b <= 39'd0;
			d_skid_v_b <= 4'd0;
			d_skid_v_dec <= 7'd0;
			d_skid_v_imm <= 4'd0;
			d_skid_v_ra <= 16'd0;
			d_skid_v_rb <= 16'd0;
			for (rpi = 0; rpi < 8; rpi = rpi + 1) begin
				d_skid_ra_n[rpi] <= 5'd0;
				d_skid_rb_n[rpi] <= 5'd0;
			end
			pc_f_io <= 30'd0;
			pc_f2 <= 32'd0;
			pc_f2_4 <= 32'd0;
			f2_hold_pc <= 32'd0;
			f2_hold_pc4 <= 32'd0;
			d_skid_inst <= 32'd0;
			d_skid_dec <= 32'd0;
`endif
			e_vld <= 1'b0;
			e_vld_b <= 8'd0;
			w_wen <= 1'b0;
			w_wen_lo <= 1'b0;
			w_wen_hi <= 1'b0;
			w_wen_bk_lo <= 8'd0;
			w_wen_bk_hi <= 8'd0;
			w_wen_ra <= 8'd0;
			w_wen_rb <= 8'd0;
			e_busy <= 1'b0;
			mem_prep_r <= 1'b0;
			mem_prep_b <= 11'd0;
			mem_req_r <= 1'b0;
			mem_req_b <= 8'd0;
			mem_done_r <= 1'b0;
			d_valid_r <= 1'b0;
			d_write_r <= 1'b0;
			d_addr_r <= 32'd0;
			mem_rdata_r <= 32'd0;
			d_wdata <= 32'd0;
			d_be <= 4'd0;
			ea_r <= 2'd0;
			ea_r_b0 <= 2'd0; ea_r_b1 <= 2'd0; ea_r_b2 <= 2'd0; ea_r_b3 <= 2'd0;
`ifdef SYNTH_ASIC
			sh_l_r[0] <= 5'd0; sh_l_r[1] <= 5'd0; sh_l_r[2] <= 5'd0; sh_l_r[3] <= 5'd0;
			sh_l_r[4] <= 5'd0; sh_l_r[5] <= 5'd0; sh_l_r[6] <= 5'd0; sh_l_r[7] <= 5'd0;
			sh_r_r[0] <= 5'd0; sh_r_r[1] <= 5'd0; sh_r_r[2] <= 5'd0; sh_r_r[3] <= 5'd0;
			sh_r_r[4] <= 5'd0; sh_r_r[5] <= 5'd0; sh_r_r[6] <= 5'd0; sh_r_r[7] <= 5'd0;
			sh_r0_hi_r <= 5'd0;
			sh_rfill_r <= 8'd0; alu_sll_r <= 8'd0; alu_shr_r <= 8'd0;
`endif
			jump_s1_r <= 1'b0;
			jump_s1_b <= 3'd0;
			jump_pend_r <= 1'b0;
			jump_pend_b <= 8'd0;
			br_eq_p_r <= 1'b0;
			br_lt_p_r <= 1'b0;
			br_ltu_p_r <= 1'b0;
			br_eq_p_b <= 8'd0;
			br_lt_p_b <= 8'd0;
			br_ltu_p_b <= 8'd0;
			md_s1_r <= 1'b0;
			md_s1_op_r <= 1'b0;
			md_s1_busy_r <= 1'b0;
			jump_tgt_r <= 32'd0;
			op1_r <= 32'd0;
			op1_p_r[0] <= 2'd0; op1_p_r[1] <= 2'd0; op1_p_r[2] <= 2'd0; op1_p_r[3] <= 2'd0;
			md_op1_r <= 32'd0;
			md_op2_r <= 32'd0;
			op2_r <= 32'd0;
			d_op2_lo_r <= 8'd0;
			irq_r <= 1'b0;
			irq_r_b <= 8'd0;
			alu_s1_r <= 1'b0;
			alu_s2_r <= 1'b0;
			alu_a_r <= 32'd0;
			alu_b_r <= 32'd0;
			alu_y_r <= 32'd0;
			faulted <= 1'b0;
			faulted_ctl <= 1'b0;
			faulted_f <= 59'd0;
			faulted_e <= 14'd0;
			faulted_w <= 7'd0;
			faulted_pc_r <= 4'd0;
			e_vld_pc_r <= 4'd0;
			faulted_d <= 28'd0;
			d_vld_d <= 28'd0;
			e_vld_d <= 28'd0;
			mem_done_d <= 28'd0;
			jump_pend_d <= 28'd0;
			alu_s2_d <= 28'd0;
			faulted_alu <= 15'd0;
			e_vld_alu <= 15'd0;
			e_busy_alu <= 15'd0;
			alu_s1_alu <= 18'd0;
			alu_s2_alu <= 18'd0;
			alu_s2_wb <= 51'd0;
			in_irq <= 1'b0;
			in_irq_b <= 8'd0;
			mepc <= 32'd0;
			mcause_q <= 4'd0;
			fault <= 1'b0;
			fault_pc <= 32'd0;
			ld_s7_b1 <= 1'b0; ld_s7_b2 <= 1'b0; ld_s7_b3 <= 1'b0;
			ld_s15_b2 <= 1'b0; ld_s15_b3 <= 1'b0;
		end else begin
			fault <= 1'b0;
			if (do_fault_b[0]) begin
				faulted     <= 1'b1;
				faulted_ctl <= 1'b1;
				fault       <= 1'b1;
				mcause_q    <= do_fault_cause;
			end
			if (do_fault_b[1]) faulted_d[11:0]  <= 12'hFFF;
			if (do_fault_b[2]) begin
				faulted_d[16:12] <= 5'h1F;
				faulted_alu[6:0] <= 7'h7F;
			end
			if (do_fault_b[3])  faulted_f[12:0]  <= 13'h1FFF;
			if (do_fault_b[7])  faulted_f[25:13] <= 13'h1FFF;
			if (do_fault_b[8])  faulted_f[31:26] <= 6'h3F;
			if (do_fault_b[9])  faulted_f[39:32] <= 8'hFF;
			if (do_fault_b[11]) faulted_f[47:40] <= 8'hFF;
			if (do_fault_b[12]) faulted_f[55:48] <= 8'hFF;
			if (do_fault_b[14]) faulted_f[57:56] <= 2'h3;
			if (do_fault_b[15]) faulted_f[58] <= 1'b1;
			if (do_fault_b[4]) begin
				mcause_q         <= do_fault_cause;
				faulted_w        <= 7'h7F;
			end
			if (do_fault_b[5]) begin
				faulted_alu[14:7] <= 8'hFF;
				faulted_pc_r      <= 4'hF;
			end
			if (do_fault_b[15]) faulted_e <= 14'h3FFF;
			/* Follows E until the fault, then holds (no enable on the
			 * fault checks: timing). */
			if (!faulted_w[1]) fault_pc[7:0]   <= pc_e[7:0];
			if (!faulted_w[2]) fault_pc[15:8]  <= pc_e[15:8];
			if (!faulted_w[3]) fault_pc[23:16] <= pc_e[23:16];
			if (!faulted_w[4]) fault_pc[31:24] <= pc_e[31:24];
			if (op12_en_b[0]) begin
				op1_r[7:0]  <= rs1[7:0];
				op1_p_r[0]  <= rs1[1:0];
				op1_p_r[1]  <= rs1[1:0];
			end
			if (op12_en_b[6]) begin
				op1_r[15:8] <= rs1[15:8];
				op1_p_r[2]  <= rs1[1:0];
				op1_p_r[3]  <= rs1[1:0];
			end
			if (op12_en_b[1]) op1_r[31:16]    <= rs1[31:16];
			if (op12_en_b[2]) op2_r[7:0]      <= rs2[7:0];
			if (op12_en_b[7]) op2_r[15:8]     <= rs2[15:8];
			if (op12_en_b[8]) d_op2_lo_r      <= rs2[7:0];
			if (op12_en_b[3]) op2_r[31:16]    <= rs2[31:16];
			if (op12_en_b[4]) md_op1_r[15:0]  <= rs1[15:0];
			if (op12_en_b[5]) md_op1_r[31:16] <= rs1[31:16];
			if (op12_en_b[9])  md_op2_r[7:0]   <= rs2[7:0];
			if (op12_en_b[10]) md_op2_r[15:8]  <= rs2[15:8];
			if (op12_en_b[11]) md_op2_r[23:16] <= rs2[23:16];
			if (op12_en_b[12]) md_op2_r[31:24] <= rs2[31:24];
			md_s1_r      <= md_issue;
			md_s1_op_r   <= md_issue;
			md_s1_busy_r <= md_issue;
			if (mem_issue) begin
				mem_prep_r <= 1'b1;
				mem_prep_b <= 11'h7FF;
			end else if (mem_prep_r) begin
				mem_prep_r <= 1'b0;
				mem_prep_b <= 11'd0;
			end
			if (mem_prep_ok_b[0]) d_addr_r[7:0]   <= ea_full[7:0];
			if (mem_prep_ok_b[6]) d_addr_r[15:8]  <= ea_full[15:8];
			if (mem_prep_ok_b[1]) d_addr_r[23:16] <= ea_full[23:16];
			if (mem_prep_ok_b[7]) d_addr_r[31:24] <= ea_full[31:24];
			if (mem_prep_ok_b[2]) d_wdata[7:0]    <= d_wdata_c[7:0];
			if (mem_prep_ok_b[8]) d_wdata[15:8]   <= d_wdata_c[15:8];
			if (mem_prep_ok_b[3]) d_wdata[23:16]  <= d_wdata_c[23:16];
			if (mem_prep_ok_b[9]) d_wdata[31:24]  <= d_wdata_c[31:24];
			if (mem_prep_ok_b[5]) begin
				ea_r      <= ea_p;
				ea_r_b0   <= ea_p;
				ea_r_b1   <= ea_p;
				ea_r_b2   <= ea_p;
				ea_r_b3   <= ea_p;
			end
			if (mem_prep_ok_b[4]) begin
				mem_req_r <= 1'b1;
				mem_req_b <= 8'hFF;
				d_valid_r <= 1'b1;
				d_write_r <= is_st_e;
			end else begin
				if (mem_req_b[0] && d_ready) begin
					mem_req_r        <= 1'b0;
					mem_req_b        <= 8'd0;
					d_valid_r        <= 1'b0;
					mem_done_r       <= 1'b1;
				end else if (mem_done_r) begin
					mem_done_r <= 1'b0;
					mem_done_d <= 28'd0;
				end
				if (mem_req_b[7] && d_ready) mem_done_d[10:0]  <= 11'h7FF;
				if (mem_req_b[1] && d_ready) mem_done_d[24:11] <= 14'h3FFF;
				if (mem_req_b[2] && d_ready) begin
					mem_done_d[27:25] <= 3'h7;
					ld_s7_b1  <= ld_sh_w[7];
					ld_s7_b2  <= ld_sh_w[7];
					ld_s7_b3  <= ld_sh_w[7];
					ld_s15_b2 <= ld_sh_w[15];
					ld_s15_b3 <= ld_sh_w[15];
				end
				if (mem_req_b[3] && d_ready) mem_rdata_r[7:0]   <= ld_sh_w[7:0];
				if (mem_req_b[4] && d_ready) mem_rdata_r[15:8]  <= ld_sh_w[15:8];
				if (mem_req_b[5] && d_ready) mem_rdata_r[23:16] <= ld_sh_w[23:16];
				if (mem_req_b[6] && d_ready) mem_rdata_r[31:24] <= ld_sh_w[31:24];
			end
			if (mem_prep_ok_b[10])
				d_be <= d_be_c;
			if (jump_issue) begin
				jump_s1_r <= 1'b1;
				jump_s1_b <= 3'd7;
			end
			if (jump_s1_b[0]) begin
				jump_s1_r        <= 1'b0;
				jump_s1_b        <= 3'd0;
				jump_pend_r      <= 1'b1;
				jump_pend_b      <= 8'hFF;
			end else if (jump_pend_r) begin
				jump_pend_r      <= 1'b0;
				jump_pend_b      <= 8'd0;
			end
			if (jump_s1_b[1])      jump_pend_d[11:0]  <= 12'hFFF;
			else if (jump_pend_r)  jump_pend_d[11:0]  <= 12'd0;
			if (jump_s1_b[2])      jump_pend_d[26:12] <= 15'h7FFF;
			else if (jump_pend_r)  jump_pend_d[26:12] <= 15'd0;
			if (jump_s1_b[1])      jump_pend_d[27]    <= 1'b1;
			else if (jump_pend_r)  jump_pend_d[27]    <= 1'b0;
			/* Latched on jump_s1_r cycle from op1_r/op2_r with f3_e[0] polarity folded in. */
			br_eq_p_r  <= br_eq ^ f3_e[0];
			br_lt_p_r  <= br_lt ^ f3_e[0];
			br_ltu_p_r <= br_ltu ^ f3_e[0];
			br_eq_p_b  <= {8{(br_eq ^ f3_e[0])}};
			br_lt_p_b  <= {8{(br_lt ^ f3_e[0])}};
			br_ltu_p_b <= {8{(br_ltu ^ f3_e[0])}};
			jump_tgt_r[7:0]   <= is_jalr_b_r[0] ? jalr_t[7:0]   : pc_imm[7:0];
			jump_tgt_r[15:8]  <= is_jalr_b_r[1] ? jalr_t[15:8]  : pc_imm[15:8];
			jump_tgt_r[23:16] <= is_jalr_b_r[2] ? jalr_t[23:16] : pc_imm[23:16];
			jump_tgt_r[31:24] <= is_jalr_b_r[3] ? jalr_t[31:24] : pc_imm[31:24];
			alu_y_r <= sh_y;
			if (alu_issue_s[0]) begin
				alu_a_r[7:0]  <= is_auipc_b_r[0] ? pc_e[7:0]  : rs1[7:0];
				alu_a_r[15:8] <= is_auipc_b_r[1] ? pc_e[15:8] : rs1[15:8];
			end
			if (alu_issue_s[1]) begin
				alu_a_r[23:16] <= is_auipc_b_r[2] ? pc_e[23:16] : rs1[23:16];
				alu_a_r[31:24] <= is_auipc_b_r[3] ? pc_e[31:24] : rs1[31:24];
			end
			if (alu_issue_s[2]) alu_b_r[15:0]  <= alu_b[15:0];
			if (alu_issue_s[3]) alu_b_r[31:16] <= alu_b[31:16];
`ifdef SYNTH_ASIC
			if (alu_issue_s[4]) begin
				sh_l_r[0] <= sh_b_l;
				sh_l_r[1] <= sh_b_l;
				alu_sll_r[3:0] <= {4{(alu_op == A_SLL)}};
			end
			if (alu_issue_s[5]) begin
				sh_l_r[2] <= sh_b_l;
				sh_l_r[3] <= sh_b_l;
				alu_shr_r[3:0] <= {4{(alu_op == A_SRL) || (alu_op == A_SRA)}};
			end
			if (alu_issue_s[6]) begin
				sh_r_r[0] <= sh_b_r;
				sh_r_r[1] <= sh_b_r;
				sh_rfill_r[3:0] <= {4{(alu_op == A_SRA) && (is_auipc_sh_r ? pc_e[31] : rs1[31])}};
			end
			if (alu_issue_s[14])
				sh_r0_hi_r <= sh_b_r;
			if (alu_issue_s[7]) begin
				sh_r_r[2] <= sh_b_r;
				sh_r_r[3] <= sh_b_r;
				sh_rfill_r[7:4] <= {4{(alu_op == A_SRA) && (is_auipc_sh_r ? pc_e[31] : rs1[31])}};
			end
			if (alu_issue_s[10]) begin
				sh_l_r[4] <= sh_b_l;
				sh_l_r[5] <= sh_b_l;
				alu_sll_r[7:4] <= {4{(alu_op == A_SLL)}};
			end
			if (alu_issue_s[11]) begin
				sh_l_r[6] <= sh_b_l;
				sh_l_r[7] <= sh_b_l;
				alu_shr_r[7:4] <= {4{(alu_op == A_SRL) || (alu_op == A_SRA)}};
			end
			if (alu_issue_s[12]) begin
				sh_r_r[4] <= sh_b_r;
				sh_r_r[5] <= sh_b_r;
			end
			if (alu_issue_s[13]) begin
				sh_r_r[6] <= sh_b_r;
				sh_r_r[7] <= sh_b_r;
			end
`endif
			if (alu_issue_s[8]) begin
				alu_s1_r        <= 1'b1;
				alu_s1_alu[6:0] <= 7'h7F;
			end else if (alu_s1_alu[8]) begin
				alu_s1_r        <= 1'b0;
				alu_s1_alu[6:0] <= 7'd0;
				alu_s2_r        <= 1'b1;
			end else if (alu_s2_alu[8]) begin
				alu_s2_r        <= 1'b0;
			end
			if (alu_issue_s[9]) begin
				alu_s1_alu[17:7] <= 11'h7FF;
			end else if (alu_s1_alu[9]) begin
				alu_s1_alu[17:7] <= 11'd0;
				alu_s2_alu[6:0]  <= 7'h7F;
			end else if (alu_s2_alu[9]) begin
				alu_s2_alu[6:0]  <= 7'd0;
			end
			if (alu_s1_alu[10]) begin
				alu_s2_alu[17:7] <= 11'h7FF;
			end else if (alu_s2_alu[10]) begin
				alu_s2_alu[17:7] <= 11'd0;
			end
			if (alu_s1_alu[11])      alu_s2_d[11:0]   <= 12'hFFF;
			else if (alu_s2_alu[11]) alu_s2_d[11:0]   <= 12'd0;
			if (alu_s1_alu[12])      alu_s2_d[26:12]  <= 15'h7FFF;
			else if (alu_s2_alu[12]) alu_s2_d[26:12]  <= 15'd0;
			if (alu_s1_alu[11])      alu_s2_d[27]     <= 1'b1;
			else if (alu_s2_alu[11]) alu_s2_d[27]     <= 1'b0;
			if (alu_s1_alu[13])      alu_s2_wb[9:0]   <= 10'h3FF;
			else if (alu_s2_alu[13]) alu_s2_wb[9:0]   <= 10'd0;
			if (alu_s1_alu[14])      alu_s2_wb[19:10] <= 10'h3FF;
			else if (alu_s2_alu[14]) alu_s2_wb[19:10] <= 10'd0;
			if (alu_s1_alu[15])      alu_s2_wb[29:20] <= 10'h3FF;
			else if (alu_s2_alu[15]) alu_s2_wb[29:20] <= 10'd0;
			if (alu_s1_alu[16])      alu_s2_wb[39:30] <= 10'h3FF;
			else if (alu_s2_alu[16]) alu_s2_wb[39:30] <= 10'd0;
			if (alu_s1_alu[17])      alu_s2_wb[50:40] <= 11'h7FF;
			else if (alu_s2_alu[17]) alu_s2_wb[50:40] <= 11'd0;
			irq_r <= irq;
			irq_r_b <= {8{irq}};
			if (faulted_e[1]) begin
				if (e_done_other) begin
					e_busy          <= 1'b0;
					e_busy_alu[6:0] <= 7'd0;
				end
			end else if (e_done_nofault) begin
				e_busy          <= 1'b0;
				e_busy_alu[6:0] <= 7'd0;
			end else if (mem_issue_nf || md_issue_nf || jump_issue_nf || alu_issue_nf) begin
				e_busy          <= 1'b1;
				e_busy_alu[6:0] <= 7'h7F;
			end
			if (faulted_e[7]) begin
				if (e_done_other) e_busy_alu[14:7] <= 8'd0;
			end else if (e_done_nf_b[1]) begin
				e_busy_alu[14:7] <= 8'd0;
			end else if (mem_issue_nf || md_issue_nf || jump_issue_nf || alu_issue_nf) begin
				e_busy_alu[14:7] <= 8'hFF;
			end
			if (faulted_e[2]) begin
				if (e_done_other && is_mret) begin
					in_irq   <= 1'b0;
					in_irq_b <= 8'd0;
				end
			end else if (take_irq_nf_b[4]) begin
`ifdef SYNTH_ASIC
				mepc[7:0]  <= is_wfi_mepc_r[0] ? link[7:0]  : pc_e[7:0];
`else
				mepc       <= is_wfi ? link : pc_e;
`endif
				in_irq   <= 1'b1;
				in_irq_b <= 8'hFF;
				mcause_q <= 4'd11;
			end else if (e_done_nofault && is_mret) begin
				in_irq   <= 1'b0;
				in_irq_b <= 8'd0;
			end
`ifdef SYNTH_ASIC
			if (!faulted_e[13] && take_irq_nf_b[5])
				mepc[15:8]  <= is_wfi_mepc_r[1] ? link[15:8]  : pc_e[15:8];
			if (!faulted_e[10] && take_irq_nf_b[7])
				mepc[23:16] <= is_wfi_mepc_r[2] ? link[23:16] : pc_e[23:16];
			if (!faulted_e[11] && take_irq_nf_b[6])
				mepc[31:24] <= is_wfi_mepc_r[3] ? link[31:24] : pc_e[31:24];
`endif
			if (faulted_w[0] ? e_done_other : e_done_nofault) begin
				w_wen    <= has_rd && rd_nz_e && !bad;
				w_wen_ra <= {8{has_rd_b[0] && rd_nz_b[0] && !bad_b[0]}};
			end
			if (faulted_w[5] ? e_done_other : e_done_nf_b[1]) begin
				for (rpi = 0; rpi < 8; rpi = rpi + 1)
					w_wen_bk_lo[rpi] <= has_rd_b[1] && rd_nz_b[1] && !bad_b[1] && (rd[4:2] == rpi[2:0]);
			end
			if (faulted_w[6] ? e_done_other : e_done_nf_b[2]) begin
				w_wen_rb <= {8{has_rd_b[3] && rd_nz_b[3] && !bad_b[3]}};
				for (rpi = 0; rpi < 8; rpi = rpi + 1)
					w_wen_bk_hi[rpi] <= has_rd_b[2] && rd_nz_b[2] && !bad_b[2] && (rd[4:2] == rpi[2:0]);
			end
			/* E. */
			if (faulted_e[3]) begin
				if (e_done_other) begin
					e_vld   <= 1'b0;
					e_vld_b <= 8'd0;
				end
			end else if (d_adv_nf_g[0]) begin
				e_vld   <= !redirect_nf_b[5];
				e_vld_b <= {8{!redirect_nf_b[5]}};
			end else if (e_done_nf_b[0] || take_irq_nf_b[4]) begin
				e_vld   <= 1'b0;
				e_vld_b <= 8'd0;
			end
			if (faulted_e[8]) begin
				if (e_done_other) e_vld_pc_r <= 4'd0;
			end else if (d_adv_nf_g[0]) begin
				e_vld_pc_r <= {4{!redirect_nf_b[5]}};
			end else if (e_done_nf_b[0] || take_irq_nf_b[4]) begin
				e_vld_pc_r <= 4'd0;
			end
			if (faulted_e[4]) begin
				if (e_done_other) e_vld_alu[7:0] <= 8'd0;
			end else if (d_adv_nf_g[1]) begin
				e_vld_alu[7:0] <= {8{!redirect_nf_b[6]}};
			end else if (e_done_nf_b[1] || take_irq_nf_b[5]) begin
				e_vld_alu[7:0] <= 8'd0;
			end
			if (faulted_e[9]) begin
				if (e_done_other) e_vld_alu[14:8] <= 7'd0;
			end else if (d_adv_nf_g[1]) begin
				e_vld_alu[14:8] <= {7{!redirect_nf_b[6]}};
			end else if (e_done_nf_b[1] || take_irq_nf_b[5]) begin
				e_vld_alu[14:8] <= 7'd0;
			end
			if (faulted_e[5]) begin
				if (e_done_other) e_vld_d[11:0] <= 12'd0;
			end else if (d_adv_nf_g[2]) begin
				e_vld_d[11:0] <= {12{!redirect_nf_b[7]}};
			end else if (e_done_nf_b[2] || take_irq_nf_b[6]) begin
				e_vld_d[11:0] <= 12'd0;
			end
			if (faulted_e[6]) begin
				if (e_done_other) e_vld_d[24:12] <= 13'd0;
			end else if (d_adv_nf_g[3]) begin
				e_vld_d[24:12] <= {13{!redirect_nf_b[8]}};
			end else if (e_done_nf_b[2] || take_irq_nf_b[6]) begin
				e_vld_d[24:12] <= 13'd0;
			end
			if (faulted_e[12]) begin
				if (e_done_other) e_vld_d[27:25] <= 3'd0;
			end else if (d_adv_nf_g[26]) begin
				e_vld_d[27:25] <= {3{!redirect_nf_b[56]}};
			end else if (e_done_nf_b[3] || take_irq_nf_b[7]) begin
				e_vld_d[27:25] <= 3'd0;
			end
			/* F and D: flattened next-PC + 1- or 2-cycle IMEM pipeline. */
`ifdef SYNTH_ASIC
			if (faulted_f[0]) begin
				if (jump_taken_pend_b[0]) begin
					f2_vld    <= 1'b0;
					f2_hold_v <= 1'b0;
					d_skid_v  <= 1'b0;
					d_skid_v_b <= 4'd0;
					d_vld     <= 1'b0;
				end
			end else if (redirect_nf_b[0]) begin
				f2_vld    <= 1'b0;
				f2_hold_v <= 1'b0;
				d_skid_v  <= 1'b0;
				d_skid_v_b <= 4'd0;
				d_vld     <= 1'b0;
			end else begin
				f2_vld <= i_en_nf_b[0];
				if (d_free_nf_b[0]) begin
					d_skid_v   <= 1'b0;
					d_skid_v_b <= 4'd0;
					if (f2_hold_v_b[0]) begin
						f2_hold_v <= 1'b0;
						d_vld     <= 1'b1;
					end else if (f2_vld_b[0]) begin
						d_vld <= 1'b1;
					end else begin
						d_vld <= 1'b0;
					end
				end else if (f2_vld_b[0]) begin
					f2_hold_v  <= 1'b1;
					d_skid_v   <= 1'b1;
					d_skid_v_b <= 4'hF;
				end
			end
			if (faulted_f[12]) begin
				if (jump_taken_pend_b[8]) d_skid_v_ra[7:0] <= 8'd0;
			end else if (redirect_nf_b[12]) begin
				d_skid_v_ra[7:0] <= 8'd0;
			end else if (d_free_nf_b[14]) begin
				d_skid_v_ra[7:0] <= 8'd0;
			end else if (f2_vld_b[19]) begin
				d_skid_v_ra[7:0] <= 8'hFF;
			end
			if (faulted_f[56]) begin
				if (jump_taken_pend_b[9]) d_skid_v_ra[15:8] <= 8'd0;
			end else if (redirect_nf_b[56]) begin
				d_skid_v_ra[15:8] <= 8'd0;
			end else if (d_free_nf_b[25]) begin
				d_skid_v_ra[15:8] <= 8'd0;
			end else if (f2_vld_b[31]) begin
				d_skid_v_ra[15:8] <= 8'hFF;
			end
			if (faulted_f[13]) begin
				if (jump_taken_pend_b[10]) d_skid_v_rb[7:0] <= 8'd0;
			end else if (redirect_nf_b[13]) begin
				d_skid_v_rb[7:0] <= 8'd0;
			end else if (d_free_nf_b[15]) begin
				d_skid_v_rb[7:0] <= 8'd0;
			end else if (f2_vld_b[20]) begin
				d_skid_v_rb[7:0] <= 8'hFF;
			end
			if (faulted_f[57]) begin
				if (jump_taken_pend_b[11]) d_skid_v_rb[15:8] <= 8'd0;
			end else if (redirect_nf_b[57]) begin
				d_skid_v_rb[15:8] <= 8'd0;
			end else if (d_free_nf_b[26]) begin
				d_skid_v_rb[15:8] <= 8'd0;
			end else if (f2_vld_b[32]) begin
				d_skid_v_rb[15:8] <= 8'hFF;
			end
			if (faulted_f[26]) begin
				if (jump_taken_pend_b[12]) d_skid_v_dec <= 7'd0;
			end else if (redirect_nf_b[20]) begin
				d_skid_v_dec <= 7'd0;
			end else if (d_free_nf_b[18]) begin
				d_skid_v_dec <= 7'd0;
			end else if (f2_vld_b[17]) begin
				d_skid_v_dec <= 7'h7F;
			end
			if (faulted_f[27]) begin
				if (jump_taken_pend_b[13]) d_skid_v_imm <= 4'd0;
			end else if (redirect_nf_b[21]) begin
				d_skid_v_imm <= 4'd0;
			end else if (d_free_nf_b[19]) begin
				d_skid_v_imm <= 4'd0;
			end else if (f2_vld_b[18]) begin
				d_skid_v_imm <= 4'hF;
			end
			if (faulted_f[6]) begin
				if (jump_taken_pend_b[14]) f2_vld_b[7:0] <= 8'd0;
			end else if (redirect_nf_b[6]) begin
				f2_vld_b[7:0] <= 8'd0;
			end else begin
				f2_vld_b[7:0] <= {8{i_en_nf_b[6]}};
			end
			if (faulted_f[58]) begin
				if (jump_taken_pend_b[15]) f2_vld_b[15:8] <= 8'd0;
			end else if (redirect_nf_b[7]) begin
				f2_vld_b[15:8] <= 8'd0;
			end else begin
				f2_vld_b[15:8] <= {8{i_en_nf_b[7]}};
			end
			if (faulted_f[18]) begin
				if (jump_taken_pend_b[2]) f2_vld_b[22:16] <= 7'd0;
			end else if (redirect_nf_b[18]) begin
				f2_vld_b[22:16] <= 7'd0;
			end else begin
				f2_vld_b[22:16] <= {7{i_en_nf_b[8]}};
			end
			if (faulted_f[52]) begin
				if (jump_taken_pend_b[4]) f2_vld_b[30:23] <= 8'd0;
			end else if (redirect_nf_b[52]) begin
				f2_vld_b[30:23] <= 8'd0;
			end else begin
				f2_vld_b[30:23] <= {8{i_en_nf_b[9]}};
			end
			if (faulted_f[55]) begin
				if (jump_taken_pend_b[6]) f2_vld_b[32:31] <= 2'd0;
			end else if (redirect_nf_b[55]) begin
				f2_vld_b[32:31] <= 2'd0;
			end else begin
				f2_vld_b[32:31] <= {2{i_en_nf_b[29]}};
			end
			if (faulted_f[8]) begin
				if (jump_taken_pend_b[3]) f2_hold_v_b[7:0] <= 8'd0;
			end else if (redirect_nf_b[8]) begin
				f2_hold_v_b[7:0] <= 8'd0;
			end else if (d_free_nf_b[11]) begin
				if (f2_hold_v_b[11]) f2_hold_v_b[7:0] <= 8'd0;
			end else if (f2_vld_b[11]) begin
				f2_hold_v_b[7:0] <= 8'hFF;
			end
			if (faulted_f[9]) begin
				if (jump_taken_pend_b[8]) f2_hold_v_b[15:8] <= 8'd0;
			end else if (redirect_nf_b[9]) begin
				f2_hold_v_b[15:8] <= 8'd0;
			end else if (d_free_nf_b[12]) begin
				if (f2_hold_v_b[12]) f2_hold_v_b[15:8] <= 8'd0;
			end else if (f2_vld_b[12]) begin
				f2_hold_v_b[15:8] <= 8'hFF;
			end
			if (faulted_f[19]) begin
				if (jump_taken_pend_b[9]) f2_hold_v_b[22:16] <= 7'd0;
			end else if (redirect_nf_b[19]) begin
				f2_hold_v_b[22:16] <= 7'd0;
			end else if (d_free_nf_b[13]) begin
				if (f2_hold_v_b[21]) f2_hold_v_b[22:16] <= 7'd0;
			end else if (f2_vld_b[21]) begin
				f2_hold_v_b[22:16] <= 7'h7F;
			end
			if (faulted_f[53]) begin
				if (jump_taken_pend_b[5]) f2_hold_v_b[30:23] <= 8'd0;
			end else if (redirect_nf_b[53]) begin
				f2_hold_v_b[30:23] <= 8'd0;
			end else if (d_free_nf_b[10]) begin
				if (f2_hold_v_b[20]) f2_hold_v_b[30:23] <= 8'd0;
			end else if (f2_vld_b[20]) begin
				f2_hold_v_b[30:23] <= 8'hFF;
			end
			if (faulted_f[54]) begin
				if (jump_taken_pend_b[10]) f2_hold_v_b[38:31] <= 8'd0;
			end else if (redirect_nf_b[54]) begin
				f2_hold_v_b[38:31] <= 8'd0;
			end else if (d_free_nf_b[23]) begin
				if (f2_hold_v_b[29]) f2_hold_v_b[38:31] <= 8'd0;
			end else if (f2_vld_b[28]) begin
				f2_hold_v_b[38:31] <= 8'hFF;
			end
			if (faulted_f[10]) begin
				if (jump_taken_pend_b[2]) d_vld_d[11:0] <= 12'd0;
			end else if (redirect_nf_b[10]) begin
				d_vld_d[11:0] <= 12'd0;
			end else if (d_free_nf_b[13]) begin
				if (f2_hold_v_b[22] || f2_vld_b[22]) d_vld_d[11:0] <= 12'hFFF;
				else d_vld_d[11:0] <= 12'd0;
			end
			if (faulted_f[11]) begin
				if (jump_taken_pend_b[3]) d_vld_d[24:12] <= 13'd0;
			end else if (redirect_nf_b[11]) begin
				d_vld_d[24:12] <= 13'd0;
			end else if (d_free_nf_b[14]) begin
				if (f2_hold_v_b[14] || f2_vld_b[14]) d_vld_d[24:12] <= 13'h1FFF;
				else d_vld_d[24:12] <= 13'd0;
			end
			if (faulted_f[7]) begin
				if (jump_taken_pend_b[15]) d_vld_d[27:25] <= 3'd0;
			end else if (redirect_nf_b[57]) begin
				d_vld_d[27:25] <= 3'd0;
			end else if (d_free_nf_b[26]) begin
				if (f2_hold_v_b[30] || f2_vld_b[30]) d_vld_d[27:25] <= 3'h7;
				else d_vld_d[27:25] <= 3'd0;
			end

			if (faulted_f[1]) begin
				if (jump_taken_pend_b[0]) pc_f[3:0] <= jump_tgt_r[3:0];
			end else if (redirect_nf_b[1]) begin
				pc_f[3:0] <= take_irq_nf_b[0] ? IRQ_VECTOR[3:0] : (is_mret_pc_r[0] ? mepc[3:0] : jump_tgt_r[3:0]);
			end else if (i_en_nf_b[1]) begin
				pc_f[3:0] <= pc_f_4[3:0];
			end
			if (faulted_f[40]) begin
				if (jump_taken_pend_b[4]) pc_f[7:4] <= jump_tgt_r[7:4];
			end else if (redirect_nf_b[40]) begin
				pc_f[7:4] <= take_irq_nf_b[0] ? IRQ_VECTOR[7:4] : (is_mret_pc_r[0] ? mepc[7:4] : jump_tgt_r[7:4]);
			end else if (i_en_nf_b[24]) begin
				pc_f[7:4] <= pc_f_4[7:4];
			end
			if (faulted_f[2]) begin
				if (jump_taken_pend_b[1]) pc_f[11:8] <= jump_tgt_r[11:8];
			end else if (redirect_nf_b[2]) begin
				pc_f[11:8] <= take_irq_nf_b[1] ? IRQ_VECTOR[11:8] : (is_mret_pc_r[1] ? mepc[11:8] : jump_tgt_r[11:8]);
			end else if (i_en_nf_b[2]) begin
				pc_f[11:8] <= pc_f_4[11:8];
			end
			if (faulted_f[41]) begin
				if (jump_taken_pend_b[5]) pc_f[15:12] <= jump_tgt_r[15:12];
			end else if (redirect_nf_b[41]) begin
				pc_f[15:12] <= take_irq_nf_b[1] ? IRQ_VECTOR[15:12] : (is_mret_pc_r[1] ? mepc[15:12] : jump_tgt_r[15:12]);
			end else if (i_en_nf_b[25]) begin
				pc_f[15:12] <= pc_f_4[15:12];
			end
			if (faulted_f[3]) begin
				if (jump_taken_pend_b[2]) pc_f[19:16] <= jump_tgt_r[19:16];
			end else if (redirect_nf_b[3]) begin
				pc_f[19:16] <= take_irq_nf_b[2] ? IRQ_VECTOR[19:16] : (is_mret_pc_r[2] ? mepc[19:16] : jump_tgt_r[19:16]);
			end else if (i_en_nf_b[3]) begin
				pc_f[19:16] <= pc_f_4[19:16];
			end
			if (faulted_f[42]) begin
				if (jump_taken_pend_b[6]) pc_f[23:20] <= jump_tgt_r[23:20];
			end else if (redirect_nf_b[42]) begin
				pc_f[23:20] <= take_irq_nf_b[2] ? IRQ_VECTOR[23:20] : (is_mret_pc_r[2] ? mepc[23:20] : jump_tgt_r[23:20]);
			end else if (i_en_nf_b[26]) begin
				pc_f[23:20] <= pc_f_4[23:20];
			end
			if (faulted_f[4]) begin
				if (jump_taken_pend_b[3]) pc_f[27:24] <= jump_tgt_r[27:24];
			end else if (redirect_nf_b[4]) begin
				pc_f[27:24] <= take_irq_nf_b[3] ? IRQ_VECTOR[27:24] : (is_mret_pc_r[3] ? mepc[27:24] : jump_tgt_r[27:24]);
			end else if (i_en_nf_b[4]) begin
				pc_f[27:24] <= pc_f_4[27:24];
			end
			if (faulted_f[43]) begin
				if (jump_taken_pend_b[7]) pc_f[31:28] <= jump_tgt_r[31:28];
			end else if (redirect_nf_b[43]) begin
				pc_f[31:28] <= take_irq_nf_b[3] ? IRQ_VECTOR[31:28] : (is_mret_pc_r[3] ? mepc[31:28] : jump_tgt_r[31:28]);
			end else if (i_en_nf_b[27]) begin
				pc_f[31:28] <= pc_f_4[31:28];
			end

			if (faulted_f[36]) begin
				if (jump_taken_pend_b[4]) pc_f_io[5:2] <= jump_tgt_r[5:2];
			end else if (redirect_nf_b[36]) begin
				pc_f_io[5:2] <= take_irq_nf_b[0] ? IRQ_VECTOR[5:2] : (is_mret_pc_r[0] ? mepc[5:2] : jump_tgt_r[5:2]);
			end else if (i_en_nf_b[20]) begin
				pc_f_io[5:2] <= pc_f_4[5:2];
			end
			if (faulted_f[44]) begin
				if (jump_taken_pend_b[0]) pc_f_io[7:6] <= jump_tgt_r[7:6];
			end else if (redirect_nf_b[44]) begin
				pc_f_io[7:6] <= take_irq_nf_b[0] ? IRQ_VECTOR[7:6] : (is_mret_pc_r[0] ? mepc[7:6] : jump_tgt_r[7:6]);
			end else if (i_en_nf_b[28]) begin
				pc_f_io[7:6] <= pc_f_4[7:6];
			end
			if (faulted_f[37]) begin
				if (jump_taken_pend_b[5]) pc_f_io[11:8] <= jump_tgt_r[11:8];
			end else if (redirect_nf_b[37]) begin
				pc_f_io[11:8] <= take_irq_nf_b[1] ? IRQ_VECTOR[11:8] : (is_mret_pc_r[1] ? mepc[11:8] : jump_tgt_r[11:8]);
			end else if (i_en_nf_b[21]) begin
				pc_f_io[11:8] <= pc_f_4[11:8];
			end
			if (faulted_f[45]) begin
				if (jump_taken_pend_b[1]) pc_f_io[15:12] <= jump_tgt_r[15:12];
			end else if (redirect_nf_b[45]) begin
				pc_f_io[15:12] <= take_irq_nf_b[1] ? IRQ_VECTOR[15:12] : (is_mret_pc_r[1] ? mepc[15:12] : jump_tgt_r[15:12]);
			end else if (i_en_nf_b[29]) begin
				pc_f_io[15:12] <= pc_f_4[15:12];
			end
			if (faulted_f[38]) begin
				if (jump_taken_pend_b[6]) pc_f_io[19:16] <= jump_tgt_r[19:16];
			end else if (redirect_nf_b[38]) begin
				pc_f_io[19:16] <= take_irq_nf_b[2] ? IRQ_VECTOR[19:16] : (is_mret_pc_r[2] ? mepc[19:16] : jump_tgt_r[19:16]);
			end else if (i_en_nf_b[22]) begin
				pc_f_io[19:16] <= pc_f_4[19:16];
			end
			if (faulted_f[46]) begin
				if (jump_taken_pend_b[2]) pc_f_io[23:20] <= jump_tgt_r[23:20];
			end else if (redirect_nf_b[46]) begin
				pc_f_io[23:20] <= take_irq_nf_b[2] ? IRQ_VECTOR[23:20] : (is_mret_pc_r[2] ? mepc[23:20] : jump_tgt_r[23:20]);
			end else if (i_en_nf_b[30]) begin
				pc_f_io[23:20] <= pc_f_4[23:20];
			end
			if (faulted_f[39]) begin
				if (jump_taken_pend_b[7]) pc_f_io[27:24] <= jump_tgt_r[27:24];
			end else if (redirect_nf_b[39]) begin
				pc_f_io[27:24] <= take_irq_nf_b[3] ? IRQ_VECTOR[27:24] : (is_mret_pc_r[3] ? mepc[27:24] : jump_tgt_r[27:24]);
			end else if (i_en_nf_b[23]) begin
				pc_f_io[27:24] <= pc_f_4[27:24];
			end
			if (faulted_f[47]) begin
				if (jump_taken_pend_b[3]) pc_f_io[31:28] <= jump_tgt_r[31:28];
			end else if (redirect_nf_b[47]) begin
				pc_f_io[31:28] <= take_irq_nf_b[3] ? IRQ_VECTOR[31:28] : (is_mret_pc_r[3] ? mepc[31:28] : jump_tgt_r[31:28]);
			end else if (i_en_nf_b[31]) begin
				pc_f_io[31:28] <= pc_f_4[31:28];
			end

			if (!faulted_f[28] && !redirect_nf_b[28] && i_en_nf_b[12]) pc_f2[7:0]   <= pc_f[7:0];
			if (!faulted_f[29] && !redirect_nf_b[29] && i_en_nf_b[13]) pc_f2[15:8]  <= pc_f[15:8];
			if (!faulted_f[30] && !redirect_nf_b[30] && i_en_nf_b[14]) pc_f2[23:16] <= pc_f[23:16];
			if (!faulted_f[31] && !redirect_nf_b[31] && i_en_nf_b[15]) pc_f2[31:24] <= pc_f[31:24];
			if (!faulted_f[32] && !redirect_nf_b[32] && i_en_nf_b[16]) pc_f2_4[7:0]   <= pc_f_4[7:0];
			if (!faulted_f[33] && !redirect_nf_b[33] && i_en_nf_b[17]) pc_f2_4[15:8]  <= pc_f_4[15:8];
			if (!faulted_f[34] && !redirect_nf_b[34] && i_en_nf_b[18]) pc_f2_4[23:16] <= pc_f_4[23:16];
			if (!faulted_f[35] && !redirect_nf_b[35] && i_en_nf_b[19]) pc_f2_4[31:24] <= pc_f_4[31:24];

			if (!faulted_f[20] && !redirect_nf_b[14]) begin
				if (d_free_nf_b[1]) begin
					if (f2_hold_v_b[1])  pc_d[3:0]  <= f2_hold_pc[3:0];
					else if (f2_vld_b[1]) pc_d[3:0] <= pc_f2[3:0];
					if (f2_hold_v_b[31]) pc_d[7:4]  <= f2_hold_pc[7:4];
					else if (f2_vld_b[1]) pc_d[7:4] <= pc_f2[7:4];
				end else if (f2_vld_b[1]) f2_hold_pc[7:0] <= pc_f2[7:0];
				if (d_free_nf_b[2]) begin
					if (f2_hold_v_b[2])  pc_d[11:8]  <= f2_hold_pc[11:8];
					else if (f2_vld_b[2]) pc_d[11:8] <= pc_f2[11:8];
					if (f2_hold_v_b[32]) pc_d[15:12]  <= f2_hold_pc[15:12];
					else if (f2_vld_b[2]) pc_d[15:12] <= pc_f2[15:12];
				end else if (f2_vld_b[2]) f2_hold_pc[15:8] <= pc_f2[15:8];
			end
			if (!faulted_f[21] && !redirect_nf_b[15]) begin
				if (d_free_nf_b[3]) begin
					if (f2_hold_v_b[3])  pc_d[19:16]  <= f2_hold_pc[19:16];
					else if (f2_vld_b[3]) pc_d[19:16] <= pc_f2[19:16];
					if (f2_hold_v_b[33]) pc_d[23:20]  <= f2_hold_pc[23:20];
					else if (f2_vld_b[3]) pc_d[23:20] <= pc_f2[23:20];
				end else if (f2_vld_b[3]) f2_hold_pc[23:16] <= pc_f2[23:16];
				if (d_free_nf_b[4]) begin
					if (f2_hold_v_b[4])  pc_d[27:24]  <= f2_hold_pc[27:24];
					else if (f2_vld_b[4]) pc_d[27:24] <= pc_f2[27:24];
					if (f2_hold_v_b[34]) pc_d[31:28]  <= f2_hold_pc[31:28];
					else if (f2_vld_b[4]) pc_d[31:28] <= pc_f2[31:28];
				end else if (f2_vld_b[4]) f2_hold_pc[31:24] <= pc_f2[31:24];
			end
			if (!faulted_f[22] && !redirect_nf_b[16]) begin
				if (d_free_nf_b[5]) begin
					if (f2_hold_v_b[5])  pc_d4[3:0]  <= f2_hold_pc4[3:0];
					else if (f2_vld_b[5]) pc_d4[3:0] <= pc_f2_4[3:0];
					if (f2_hold_v_b[35]) pc_d4[7:4]  <= f2_hold_pc4[7:4];
					else if (f2_vld_b[5]) pc_d4[7:4] <= pc_f2_4[7:4];
				end else if (f2_vld_b[5]) f2_hold_pc4[7:0] <= pc_f2_4[7:0];
				if (d_free_nf_b[6]) begin
					if (f2_hold_v_b[6])  pc_d4[11:8]  <= f2_hold_pc4[11:8];
					else if (f2_vld_b[6]) pc_d4[11:8] <= pc_f2_4[11:8];
					if (f2_hold_v_b[36]) pc_d4[15:12]  <= f2_hold_pc4[15:12];
					else if (f2_vld_b[6]) pc_d4[15:12] <= pc_f2_4[15:12];
				end else if (f2_vld_b[6]) f2_hold_pc4[15:8] <= pc_f2_4[15:8];
			end
			if (!faulted_f[23] && !redirect_nf_b[17]) begin
				if (d_free_nf_b[7]) begin
					if (f2_hold_v_b[7])  pc_d4[19:16]  <= f2_hold_pc4[19:16];
					else if (f2_vld_b[7]) pc_d4[19:16] <= pc_f2_4[19:16];
					if (f2_hold_v_b[37]) pc_d4[23:20]  <= f2_hold_pc4[23:20];
					else if (f2_vld_b[7]) pc_d4[23:20] <= pc_f2_4[23:20];
				end else if (f2_vld_b[7]) f2_hold_pc4[23:16] <= pc_f2_4[23:16];
				if (d_free_nf_b[8]) begin
					if (f2_hold_v_b[8])  pc_d4[27:24]  <= f2_hold_pc4[27:24];
					else if (f2_vld_b[8]) pc_d4[27:24] <= pc_f2_4[27:24];
					if (f2_hold_v_b[38]) pc_d4[31:28]  <= f2_hold_pc4[31:28];
					else if (f2_vld_b[8]) pc_d4[31:28] <= pc_f2_4[31:28];
				end else if (f2_vld_b[8]) f2_hold_pc4[31:24] <= pc_f2_4[31:24];
			end
			if (!faulted_f[24] && !redirect_nf_b[18]) begin
				if (!d_free_nf_b[9] && f2_vld_b[9])
					d_skid_inst[15:0] <= d_inst[15:0];
			end
			if (!faulted_f[25] && !redirect_nf_b[19]) begin
				if (!d_free_nf_b[10] && f2_vld_b[10])
					d_skid_inst[31:16] <= d_inst[31:16];
			end
			if (!faulted_f[26] && !redirect_nf_b[22]) begin
				if (!d_free_nf_b[16] && f2_vld_b[15])
					d_skid_dec[15:0] <= d_inst_dec[15:0];
			end
			if (!faulted_f[27] && !redirect_nf_b[23]) begin
				if (!d_free_nf_b[17] && f2_vld_b[16])
					d_skid_dec[31:16] <= d_inst_dec[31:16];
			end
			if (!faulted_f[14] && !redirect_nf_b[12] && !d_free_nf_b[9] && f2_vld_b[9]) begin
				for (rpi = 0; rpi < 2; rpi = rpi + 1)
					d_skid_ra_n[rpi] <= d_inst[19:15];
			end
			if (!faulted_f[48] && !redirect_nf_b[48] && !d_free_nf_b[20] && f2_vld_b[23]) begin
				for (rpi = 2; rpi < 4; rpi = rpi + 1)
					d_skid_ra_n[rpi] <= d_inst[19:15];
			end
			if (!faulted_f[15] && !redirect_nf_b[13] && !d_free_nf_b[10] && f2_vld_b[10]) begin
				for (rpi = 4; rpi < 6; rpi = rpi + 1)
					d_skid_ra_n[rpi] <= d_inst[19:15];
			end
			if (!faulted_f[49] && !redirect_nf_b[49] && !d_free_nf_b[21] && f2_vld_b[24]) begin
				for (rpi = 6; rpi < 8; rpi = rpi + 1)
					d_skid_ra_n[rpi] <= d_inst[19:15];
			end
			if (!faulted_f[16] && !redirect_nf_b[14] && !d_free_nf_b[11] && f2_vld_b[11]) begin
				for (rpi = 0; rpi < 2; rpi = rpi + 1)
					d_skid_rb_n[rpi] <= d_inst[24:20];
			end
			if (!faulted_f[50] && !redirect_nf_b[50] && !d_free_nf_b[22] && f2_vld_b[25]) begin
				for (rpi = 2; rpi < 4; rpi = rpi + 1)
					d_skid_rb_n[rpi] <= d_inst[24:20];
			end
			if (!faulted_f[17] && !redirect_nf_b[15] && !d_free_nf_b[12] && f2_vld_b[12]) begin
				for (rpi = 4; rpi < 6; rpi = rpi + 1)
					d_skid_rb_n[rpi] <= d_inst[24:20];
			end
			if (!faulted_f[51] && !redirect_nf_b[51] && !d_free_nf_b[23] && f2_vld_b[26]) begin
				for (rpi = 6; rpi < 8; rpi = rpi + 1)
					d_skid_rb_n[rpi] <= d_inst[24:20];
			end
`else
			if (faulted) begin
				if (jump_taken_pend) begin
					d_vld <= 1'b0;
					d_vld_d <= 28'd0;
				end
			end else if (redirect_nf) begin
				d_vld <= 1'b0;
				d_vld_d <= 28'd0;
			end else if (i_en_nf) begin
				d_vld <= 1'b1;
				d_vld_d <= 28'hFFF_FFFF;
			end

			if (faulted) begin
				if (jump_taken_pend)
					pc_f <= jump_tgt_r;
			end else if (take_irq_nf) begin
				pc_f <= IRQ_VECTOR;
			end else if (taken_done_nf) begin
				pc_f <= is_mret ? mepc : jump_tgt_r;
			end else if (i_en_nf) begin
				pc_f <= pc_f_4;
			end
`endif
		end
	end

	/* Data registers of the stages (21 replicated d_adv_g[20:0] groups <= 15 FFs each). */
	integer rpi_d;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
`ifndef SYNTH_ASIC
			pc_d            <= 32'd0;
			pc_d4           <= 32'd0;
`endif
			pc_e            <= 32'd0;
			pc_e4           <= 32'd0;
			rd_e            <= 5'd0;
			rd_wra0_r       <= 5'd0;
			rd_wra1_r       <= 5'd0;
			rd_wrb0_r       <= 5'd0;
			rd_wrb1_r       <= 5'd0;
			rd_wba_r        <= 2'd0;
			rd_wbb_r        <= 2'd0;
			f3_e            <= 3'd0;
			f3_ld0_r        <= 3'd0;
			f3_ld1_r        <= 3'd0;
			f3_ld2_r        <= 3'd0;
			f3_dbe_r        <= 3'd0;
			f3_dbe_p0_r     <= 2'd0;
			f3_dbe_p1_r     <= 2'd0;
			f3_dbe_p2_r     <= 2'd0; f3_dbe_p3_r <= 2'd0; f3_dbe_p4_r <= 2'd0; f3_dbe_p5_r <= 2'd0;
			f3_dbe_p6_r     <= 2'd0; f3_dbe_p7_r <= 2'd0; f3_dbe_p8_r <= 2'd0; f3_dbe_p9_r <= 2'd0;
			ea_b_lo_p_r[0]  <= 2'd0; ea_b_lo_p_r[1] <= 2'd0; ea_b_lo_p_r[2] <= 2'd0; ea_b_lo_p_r[3] <= 2'd0;
			f3_dw_lo_r      <= 3'd0;
			f3_dw_hi0_r     <= 3'd0;
			f3_dw_hi1_r     <= 3'd0;
			f3_mul_r        <= 3'd0;
			rd_nz_e         <= 1'b0;
			is_auipc_b_r    <= 4'd0;
			is_auipc_sh_r   <= 1'b0;
			is_jal_e        <= 1'b0;
			is_jalr_e       <= 1'b0;
			is_jalr_b_r     <= 4'd0;
			is_br_e         <= 1'b0;
			is_ld_e         <= 1'b0;
			is_st_e         <= 1'b0;
			is_m_e          <= 1'b0;
			is_ld_wb        <= 4'd0;
			is_m_wb         <= 4'd0;
			is_mret_e       <= 1'b0;
			is_mret_ctl     <= 1'b0;
			is_mret_pc_r    <= 4'd0;
			is_wfi_e        <= 1'b0;
			is_wfi_ctl      <= 1'b0;
			is_wfi_mepc_r   <= 4'd0;
			is_fast_e       <= 1'b0;
			br_sel_j_e      <= 1'b0;
			br_sel_eq_e     <= 1'b0;
			br_sel_lt_e     <= 1'b0;
			br_sel_ltu_e    <= 1'b0;
			br_sel_j_b      <= 8'd0;
			br_sel_eq_b     <= 8'd0;
			br_sel_lt_b     <= 8'd0;
			br_sel_ltu_b    <= 8'd0;
			legal_ab_e      <= 1'b0;
			legal_cs_e      <= 1'b0;
			is_mem_e        <= 1'b0;
			has_rd_e        <= 1'b0;
`ifdef SYNTH_KINTEX_ULTRASCALE
			legal_ab_lo_e   <= 1'b0;
			legal_ab_hi_e   <= 1'b0;
			has_rd_ab_e     <= 1'b0;
			has_rd_c_e      <= 1'b0;
			legal_c_imm_sh_e  <= 1'b0;
			legal_c_imm_oth_e <= 1'b0;
			legal_c_op_e      <= 1'b0;
			legal_s_lo_e      <= 1'b0;
			legal_s_hi_e      <= 1'b0;
			rs1_w_hit_e       <= 1'b0;
			rs2_w_hit_e       <= 1'b0;
			w_val_d_e         <= 32'd0;
`endif
			pc_out_e        <= 1'b0;
			has_rd_b        <= 4'd0;
			rd_nz_b         <= 4'd0;
			legal_b         <= 4'd0;
			legal_f_r       <= 1'b0;
			pc_out_f_r      <= 1'b0;
			pc_out_alu_b    <= 4'd0;
			pc_out_bad_b    <= 4'd0;
			ea_b_lo_e       <= 12'd0;
			ea_b_hi_e       <= 5'd0;
			pc_imm_b_e      <= 32'd0;
			rs1_e           <= 32'd0;
			rs2_e           <= 32'd0;
			fwd1_e0         <= 1'b0;
			fwd1_e1         <= 1'b0;
			fwd1_e2         <= 1'b0;
			fwd1_e3         <= 1'b0;
			fwd2_e0         <= 1'b0;
			fwd2_e1         <= 1'b0;
			fwd2_e2         <= 1'b0;
			fwd2_e3         <= 1'b0;
			fwd2_e4         <= 1'b0;
			fwd2_e5         <= 1'b0;
			alu_op_e        <= A_ADD;
			alu_op_lo_e     <= A_ADD;
			alu_op_hi_e     <= A_ADD;
			alu_b_imm_lo_e  <= 20'd0;
			alu_b_imm_hi_e  <= 12'd0;
			alu_b_u_e       <= 1'b0;
			alu_b_i_sign_e  <= 1'b0;
			alu_b_sel_imm_e <= 1'b0;
			alu_b_sel_imm_b_r <= 6'd0;
			is_alu_e        <= 1'b0;
			is_alu_alu      <= 15'd0;
			is_alu_wb       <= 4'd0;
			w_rd            <= 5'd0;
			for (rpi_d = 0; rpi_d < 8; rpi_d = rpi_d + 1) begin
				w_rd_bk[rpi_d] <= 2'd0;
				w_rd_ra[rpi_d] <= 5'd0;
				w_rd_rb[rpi_d] <= 5'd0;
			end
			w_val           <= 32'd0;
			w_val_lo        <= 32'd0;
			w_val_hi        <= 32'd0;
			w_val_ra        <= 32'd0;
			w_val_rb        <= 32'd0;
		end else begin
`ifndef SYNTH_ASIC
			if (i_en) begin
				pc_d  <= pc_f;
				pc_d4 <= pc_f_4;
			end
`endif
			if (d_adv_g[0])  pc_e[15:0]           <= pc_d[15:0];
			if (d_adv_g[1])  pc_e[31:16]          <= pc_d[31:16];
			if (d_adv_g[2])  pc_e4[15:0]          <= pc_d4[15:0];
			if (d_adv_g[3])  pc_e4[31:16]         <= pc_d4[31:16];
			if (d_adv_g[4])  rs1_e[15:0]          <= d_rs1[15:0];
			if (d_adv_g[5])  rs1_e[31:16]         <= d_rs1[31:16];
			if (d_adv_g[6])  rs2_e[15:0]          <= d_rs2[15:0];
			if (d_adv_g[7])  rs2_e[31:16]         <= d_rs2[31:16];
			if (d_adv_g[8])  pc_imm_b_e[15:0]     <= d_pc_imm_b[15:0];
			if (d_adv_g[9])  pc_imm_b_e[31:16]    <= d_pc_imm_b[31:16];
			if (d_adv_g[10]) alu_b_imm_lo_e[15:0] <= d_alu_b_imm_lo[15:0];
			if (d_adv_g[11]) begin
				alu_b_imm_lo_e[19:16] <= d_alu_b_imm_lo[19:16];
				alu_b_imm_hi_e        <= d_alu_b_imm_hi;
			end
			if (d_adv_g[12]) begin
				ea_b_lo_e      <= d_ea_b_lo;
				alu_b_u_e      <= d_is_u_type;
				alu_b_i_sign_e <= d_inst[31];
			end
			if (d_adv_g[13]) begin
				rd_e    <= d_inst[11:7];
				f3_e    <= d_f3;
				rd_nz_e <= d_inst[11:7] != 5'd0;
				fwd1_e0 <= d_ra != 5'd0 && (e_vld ? (has_rd && rd == d_ra) : (w_wen && w_rd == d_ra));
				fwd1_e1 <= d_ra != 5'd0 && (e_vld ? (has_rd && rd == d_ra) : (w_wen && w_rd == d_ra));
				fwd1_e2 <= d_ra != 5'd0 && (e_vld ? (has_rd && rd == d_ra) : (w_wen && w_rd == d_ra));
				fwd1_e3 <= d_ra != 5'd0 && (e_vld ? (has_rd && rd == d_ra) : (w_wen && w_rd == d_ra));
				fwd2_e0 <= d_rb != 5'd0 && (e_vld ? (has_rd && rd == d_rb) : (w_wen && w_rd == d_rb));
				fwd2_e1 <= d_rb != 5'd0 && (e_vld ? (has_rd && rd == d_rb) : (w_wen && w_rd == d_rb));
				fwd2_e2 <= d_rb != 5'd0 && (e_vld ? (has_rd && rd == d_rb) : (w_wen && w_rd == d_rb));
			end
			if (d_adv_g[17]) begin
				f3_ld0_r <= d_f3;
				f3_ld1_r <= d_f3;
				f3_ld2_r <= d_f3;
				f3_dbe_r <= d_f3;
				f3_mul_r <= d_f3;
			end
			if (d_adv_g[14]) begin
				fwd2_e3           <= d_rb != 5'd0 && (e_vld ? (has_rd && rd == d_rb) : (w_wen && w_rd == d_rb));
				alu_op_e          <= d_alu_op;
				alu_b_sel_imm_e   <= d_alu_b_sel_imm;
				alu_b_sel_imm_b_r <= {6{d_alu_b_sel_imm}};
				is_alu_e          <= d_is_alu;
				is_alu_wb         <= {4{d_is_alu}};
			end
			if (d_adv_g[24]) begin
				alu_op_lo_e       <= d_alu_op;
				alu_op_hi_e       <= d_alu_op;
				has_rd_b[2:0]     <= {3{d_has_rd}};
				rd_nz_b[2:0]      <= {3{(d_inst[11:7] != 5'd0)}};
				br_sel_eq_b[5:4]  <= {2{(d_is_br_b && !d_f3_b[2])}};
			end
			if (d_adv_g[18]) begin
				is_alu_alu  <= {15{d_is_alu_a}};
			end
			if (d_adv_g[22]) begin
				f3_dw_lo_r  <= d_f3_b;
				f3_dw_hi0_r <= d_f3_b;
				f3_dw_hi1_r <= d_f3_b;
				rd_wrb1_r   <= d_inst[11:7];
			end
			if (d_adv_g[23]) begin
				ea_b_hi_e <= {5{d_inst[31]}};
				rd_wra0_r <= d_inst[11:7];
				rd_wra1_r <= d_inst[11:7];
			end
			if (d_adv_g[15]) begin
				is_auipc_b_r <= {4{d_is_auipc}};
				is_auipc_sh_r<= d_is_auipc;
				is_jal_e     <= d_is_jal;
				is_jalr_e    <= d_is_jalr;
				is_jalr_b_r  <= {4{d_is_jalr}};
				is_br_e      <= d_is_br;
				is_ld_e      <= d_is_ld;
				is_st_e      <= d_is_st;
			end
			if (d_adv_g[19]) begin
				is_m_e   <= d_is_m;
				is_ld_wb <= {4{d_is_ld}};
				is_m_wb  <= {4{d_is_m}};
				rd_wba_r <= d_inst[8:7];
				rd_wbb_r <= d_inst[8:7];
			end
			if (d_adv_extra) begin
				rd_wrb0_r  <= d_inst[11:7];
				fwd2_e4    <= d_rb != 5'd0 && (e_vld ? (has_rd && rd == d_rb) : (w_wen && w_rd == d_rb));
				fwd2_e5    <= d_rb != 5'd0 && (e_vld ? (has_rd && rd == d_rb) : (w_wen && w_rd == d_rb));
				has_rd_b[3] <= d_has_rd;
				rd_nz_b[3]  <= d_inst[11:7] != 5'd0;
				legal_b     <= {4{d_legal}};
			end
			if (d_adv_g[16]) begin
				is_mret_e    <= d_is_mret;
				is_mret_ctl  <= d_is_mret;
				is_mret_pc_r <= {4{d_is_mret}};
				is_wfi_e     <= d_is_wfi;
				is_wfi_ctl   <= d_is_wfi;
				is_wfi_mepc_r<= {4{d_is_wfi}};
				br_sel_eq_b[7:6] <= {2{(d_is_br_b && !d_f3_b[2])}};
			end
			if (d_adv_g[20]) begin
				is_fast_e    <= d_is_fast;
				br_sel_j_e   <= d_is_jal || d_is_jalr;
				br_sel_eq_e  <= d_is_br && !d_f3[2];
				br_sel_lt_e  <= d_is_br &&  d_f3[2] && !d_f3[1];
				br_sel_ltu_e <= d_is_br &&  d_f3[2] &&  d_f3[1];
				legal_ab_e   <= d_leg_ab;
				legal_cs_e   <= d_leg_cs;
				legal_f_r    <= d_legal;
				is_mem_e     <= d_is_mem;
				has_rd_e     <= d_has_rd;
				pc_out_e     <= pc_d[31:17] != 15'd0;
				pc_out_f_r   <= pc_d[31:17] != 15'd0;
				f3_dbe_p0_r  <= d_f3_mp;
				f3_dbe_p1_r  <= d_f3_mp;
			end
			if (d_adv_g[25]) begin
				f3_dbe_p2_r <= d_f3_mp; f3_dbe_p3_r <= d_f3_mp;
				f3_dbe_p4_r <= d_f3_mp; f3_dbe_p5_r <= d_f3_mp;
				f3_dbe_p6_r <= d_f3_mp; f3_dbe_p7_r <= d_f3_mp;
				br_sel_j_b[7:4] <= {4{(d_is_jal || d_is_jalr)}};
			end
			if (d_adv_g[26]) begin
				f3_dbe_p8_r     <= d_f3_mp; f3_dbe_p9_r <= d_f3_mp;
				pc_out_alu_b    <= {4{(pc_d[31:17] != 15'd0)}};
				pc_out_bad_b    <= {4{(pc_d[31:17] != 15'd0)}};
			end
			if (d_adv_g[27]) begin
				ea_b_lo_p_r[0]  <= d_ea_b_lo[1:0];
				ea_b_lo_p_r[1]  <= d_ea_b_lo[1:0];
				ea_b_lo_p_r[2]  <= d_ea_b_lo[1:0];
				ea_b_lo_p_r[3]  <= d_ea_b_lo[1:0];
				br_sel_lt_b[7:4] <= {4{(d_is_br_b &&  d_f3_b[2] && !d_f3_b[1])}};
				br_sel_ltu_b[7:4]<= {4{(d_is_br_b &&  d_f3_b[2] &&  d_f3_b[1])}};
			end
			if (d_adv_g[21]) begin
				br_sel_j_b[3:0]   <= {4{(d_is_jal || d_is_jalr)}};
				br_sel_eq_b[3:0]  <= {4{(d_is_br_b && !d_f3_b[2])}};
				br_sel_lt_b[3:0]  <= {4{(d_is_br_b &&  d_f3_b[2] && !d_f3_b[1])}};
				br_sel_ltu_b[3:0] <= {4{(d_is_br_b &&  d_f3_b[2] &&  d_f3_b[1])}};
			end
			if (alu_s2_wb[0] || e_done_wb_b[0]) w_rd <= rd;
			for (rpi_d = 0; rpi_d < 4; rpi_d = rpi_d + 1) begin
				if (alu_s2_wb[9]  || e_done_wb_b[9])  w_rd_bk[rpi_d]     <= rd_wba_r;
				if (alu_s2_wb[10] || e_done_wb_b[10]) w_rd_bk[rpi_d + 4] <= rd_wbb_r;
			end
			for (rpi_d = 0; rpi_d < 2; rpi_d = rpi_d + 1) begin
				if (alu_s2_wb[43] || e_done_wb_b[43]) w_rd_ra[rpi_d]     <= rd_wra0_r;
				if (alu_s2_wb[44] || e_done_wb_b[44]) w_rd_ra[rpi_d + 2] <= rd_wra0_r;
				if (alu_s2_wb[45] || e_done_wb_b[45]) w_rd_ra[rpi_d + 4] <= rd_wra1_r;
				if (alu_s2_wb[46] || e_done_wb_b[46]) w_rd_ra[rpi_d + 6] <= rd_wra1_r;
				if (alu_s2_wb[47] || e_done_wb_b[47]) w_rd_rb[rpi_d]     <= rd_wrb0_r;
				if (alu_s2_wb[48] || e_done_wb_b[48]) w_rd_rb[rpi_d + 2] <= rd_wrb0_r;
				if (alu_s2_wb[49] || e_done_wb_b[49]) w_rd_rb[rpi_d + 4] <= rd_wrb1_r;
				if (alu_s2_wb[50] || e_done_wb_b[50]) w_rd_rb[rpi_d + 6] <= rd_wrb1_r;
			end
			if (alu_s2_wb[1] || e_done_wb_b[1]) w_val[3:0]     <= alu_s2_wb[1] ? alu_y_r[3:0]   : other_wb[3:0];
			if (alu_s2_wb[2] || e_done_wb_b[2]) w_val[7:4]     <= alu_s2_wb[2] ? alu_y_r[7:4]   : other_wb[7:4];
			if (alu_s2_wb[3] || e_done_wb_b[3]) w_val[11:8]    <= alu_s2_wb[3] ? alu_y_r[11:8]  : other_wb[11:8];
			if (alu_s2_wb[4] || e_done_wb_b[4]) w_val[15:12]   <= alu_s2_wb[4] ? alu_y_r[15:12] : other_wb[15:12];
			if (alu_s2_wb[5] || e_done_wb_b[5]) w_val[19:16]   <= alu_s2_wb[5] ? alu_y_r[19:16] : other_wb[19:16];
			if (alu_s2_wb[6] || e_done_wb_b[6]) w_val[23:20]   <= alu_s2_wb[6] ? alu_y_r[23:20] : other_wb[23:20];
			if (alu_s2_wb[7] || e_done_wb_b[7]) w_val[27:24]   <= alu_s2_wb[7] ? alu_y_r[27:24] : other_wb[27:24];
			if (alu_s2_wb[8] || e_done_wb_b[8]) w_val[31:28]   <= alu_s2_wb[8] ? alu_y_r[31:28] : other_wb[31:28];
			if (alu_s2_wb[11] || e_done_wb_b[11]) w_val_lo[3:0]   <= alu_s2_wb[11] ? alu_y_r[3:0]   : other_wb[3:0];
			if (alu_s2_wb[12] || e_done_wb_b[12]) w_val_lo[7:4]   <= alu_s2_wb[12] ? alu_y_r[7:4]   : other_wb[7:4];
			if (alu_s2_wb[13] || e_done_wb_b[13]) w_val_lo[11:8]  <= alu_s2_wb[13] ? alu_y_r[11:8]  : other_wb[11:8];
			if (alu_s2_wb[14] || e_done_wb_b[14]) w_val_lo[15:12] <= alu_s2_wb[14] ? alu_y_r[15:12] : other_wb[15:12];
			if (alu_s2_wb[15] || e_done_wb_b[15]) w_val_lo[19:16] <= alu_s2_wb[15] ? alu_y_r[19:16] : other_wb[19:16];
			if (alu_s2_wb[16] || e_done_wb_b[16]) w_val_lo[23:20] <= alu_s2_wb[16] ? alu_y_r[23:20] : other_wb[23:20];
			if (alu_s2_wb[17] || e_done_wb_b[17]) w_val_lo[27:24] <= alu_s2_wb[17] ? alu_y_r[27:24] : other_wb[27:24];
			if (alu_s2_wb[18] || e_done_wb_b[18]) w_val_lo[31:28] <= alu_s2_wb[18] ? alu_y_r[31:28] : other_wb[31:28];
			if (alu_s2_wb[19] || e_done_wb_b[19]) w_val_hi[3:0]   <= alu_s2_wb[19] ? alu_y_r[3:0]   : other_wb[3:0];
			if (alu_s2_wb[20] || e_done_wb_b[20]) w_val_hi[7:4]   <= alu_s2_wb[20] ? alu_y_r[7:4]   : other_wb[7:4];
			if (alu_s2_wb[21] || e_done_wb_b[21]) w_val_hi[11:8]  <= alu_s2_wb[21] ? alu_y_r[11:8]  : other_wb[11:8];
			if (alu_s2_wb[22] || e_done_wb_b[22]) w_val_hi[15:12] <= alu_s2_wb[22] ? alu_y_r[15:12] : other_wb[15:12];
			if (alu_s2_wb[23] || e_done_wb_b[23]) w_val_hi[19:16] <= alu_s2_wb[23] ? alu_y_r[19:16] : other_wb[19:16];
			if (alu_s2_wb[24] || e_done_wb_b[24]) w_val_hi[23:20] <= alu_s2_wb[24] ? alu_y_r[23:20] : other_wb[23:20];
			if (alu_s2_wb[25] || e_done_wb_b[25]) w_val_hi[27:24] <= alu_s2_wb[25] ? alu_y_r[27:24] : other_wb[27:24];
			if (alu_s2_wb[26] || e_done_wb_b[26]) w_val_hi[31:28] <= alu_s2_wb[26] ? alu_y_r[31:28] : other_wb[31:28];
			if (alu_s2_wb[27] || e_done_wb_b[27]) w_val_ra[3:0]   <= alu_s2_wb[27] ? alu_y_r[3:0]   : other_wb[3:0];
			if (alu_s2_wb[28] || e_done_wb_b[28]) w_val_ra[7:4]   <= alu_s2_wb[28] ? alu_y_r[7:4]   : other_wb[7:4];
			if (alu_s2_wb[29] || e_done_wb_b[29]) w_val_ra[11:8]  <= alu_s2_wb[29] ? alu_y_r[11:8]  : other_wb[11:8];
			if (alu_s2_wb[30] || e_done_wb_b[30]) w_val_ra[15:12] <= alu_s2_wb[30] ? alu_y_r[15:12] : other_wb[15:12];
			if (alu_s2_wb[31] || e_done_wb_b[31]) w_val_ra[19:16] <= alu_s2_wb[31] ? alu_y_r[19:16] : other_wb[19:16];
			if (alu_s2_wb[32] || e_done_wb_b[32]) w_val_ra[23:20] <= alu_s2_wb[32] ? alu_y_r[23:20] : other_wb[23:20];
			if (alu_s2_wb[33] || e_done_wb_b[33]) w_val_ra[27:24] <= alu_s2_wb[33] ? alu_y_r[27:24] : other_wb[27:24];
			if (alu_s2_wb[34] || e_done_wb_b[34]) w_val_ra[31:28] <= alu_s2_wb[34] ? alu_y_r[31:28] : other_wb[31:28];
			if (alu_s2_wb[35] || e_done_wb_b[35]) w_val_rb[3:0]   <= alu_s2_wb[35] ? alu_y_r[3:0]   : other_wb[3:0];
			if (alu_s2_wb[36] || e_done_wb_b[36]) w_val_rb[7:4]   <= alu_s2_wb[36] ? alu_y_r[7:4]   : other_wb[7:4];
			if (alu_s2_wb[37] || e_done_wb_b[37]) w_val_rb[11:8]  <= alu_s2_wb[37] ? alu_y_r[11:8]  : other_wb[11:8];
			if (alu_s2_wb[38] || e_done_wb_b[38]) w_val_rb[15:12] <= alu_s2_wb[38] ? alu_y_r[15:12] : other_wb[15:12];
			if (alu_s2_wb[39] || e_done_wb_b[39]) w_val_rb[19:16] <= alu_s2_wb[39] ? alu_y_r[19:16] : other_wb[19:16];
			if (alu_s2_wb[40] || e_done_wb_b[40]) w_val_rb[23:20] <= alu_s2_wb[40] ? alu_y_r[23:20] : other_wb[23:20];
			if (alu_s2_wb[41] || e_done_wb_b[41]) w_val_rb[27:24] <= alu_s2_wb[41] ? alu_y_r[27:24] : other_wb[27:24];
			if (alu_s2_wb[42] || e_done_wb_b[42]) w_val_rb[31:28] <= alu_s2_wb[42] ? alu_y_r[31:28] : other_wb[31:28];
		end
	end

	assign curr_pc = {
		faulted_pc_r[3] ? fault_pc[31:24] : (e_vld_pc_r[3] ? pc_e[31:24] : pc_f[31:24]),
		faulted_pc_r[2] ? fault_pc[23:16] : (e_vld_pc_r[2] ? pc_e[23:16] : pc_f[23:16]),
		faulted_pc_r[1] ? fault_pc[15:8]  : (e_vld_pc_r[1] ? pc_e[15:8]  : pc_f[15:8]),
		faulted_pc_r[0] ? fault_pc[7:0]   : (e_vld_pc_r[0] ? pc_e[7:0]   : pc_f[7:0])
	};
	assign curr_mcause = mcause_q;
	assign curr_mepc = mepc;
	assign curr_in_irq = in_irq;
	assign curr_faulted = faulted;

`ifndef SYNTH_ASIC
	wire unused_rf_b = &{1'b0, w_wen_ra, w_wen_rb, w_rd_ra[0], w_rd_ra[1], w_rd_ra[2], w_rd_ra[3],
		w_rd_ra[4], w_rd_ra[5], w_rd_ra[6], w_rd_ra[7], w_rd_rb[0], w_rd_rb[1], w_rd_rb[2], w_rd_rb[3],
		w_rd_rb[4], w_rd_rb[5], w_rd_rb[6], w_rd_rb[7], w_val_ra, w_val_rb,
		alu_s2_wb[50:0], alu_op_lo_e, alu_op_hi_e, fwd2_e4, fwd2_e5, unused_rf0_ok};
	wire unused_rf0_ok = 1'b0;
`else
	wire unused_rf_b = &{1'b0, d_free_nf_b[24], alu_op_e, alu_y_hi[15:0], alu_y_lo[31:16],
		alu_eq_hi, alu_lt_hi, alu_ltu_hi, f2_vld_b[29],
		sh_r0_hi_r[2:0]};
`endif
	wire unused_ok = &{1'b0, md_busy, alu_eq, alu_lt, alu_ltu, br_y, pc_imm_co, ea_co,
		pc_f_co, target, pc_imm_lo, is_wfi_ctl, alu_b_sel_imm_e, f3_dbe_r[2],
		f3_dw_lo_r[2], f3_dw_hi0_r[2], f3_dw_hi1_r[2], do_fault_b[6],
		ea_r, w_wen_lo, w_wen_hi, take_irq_nf_b[3:0], alu_b_sel_imm_b_r[5:4],
		d_is_jal_hi, f3_e, redirect_nf_b[27:24], jump_taken_pend_b,
		irq_r_b, in_irq_b, unused_rf_b};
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
 * atg_cpu_core: The RV32IM pipeline of the CP's control processor: fetch,
 * decode/register read, execute, writeback (4 stages), Machine mode only,
 * one interrupt line, no CSRs (the control window replaces them).
 *
 * F: i_en with i_addr = pc_f; the word comes back on i_rdata the next
 * cycle and stays there while i_en is 0 (BRAM output register).
 * D: register read of i_rdata's rs1/rs2 (with W's value of this cycle)
 * into E's operand registers, and pre-decode of ALU opcode/immediates
 * into E's control registers (timing at 200 MHz).  E: instruction decode,
 * atg_cpu_alu, branch resolve, the data access (d_valid held with its
 * payload until d_ready) and the atg_cpu_muldiv start; its operands take
 * W's value when W holds the instruction just before (program order).
 * W: the result register and the register file write.  A taken branch,
 * jump, mret or interrupt refetches (2 bubbles).
 *
 * run = 0 stops before the next instruction starts (an access or a
 * multiply/divide already started completes); stopped is then 1.  An
 * interrupt (irq = 1, not in the handler) is taken before an instruction
 * starts: the hidden mepc gets its PC (a WFI's next PC), the core jumps
 * to 0x10, and mret (0x30200073) returns.  WFI waits for irq.  A fault
 * (illegal instruction, CSR/ECALL/EBREAK, misaligned access or jump
 * target, fetch outside 0x0000_0000-0x0001_FFFF) pulses fault with the
 * PC and stops the core until reset.  See spec/gpu/cp/atg_cpu_core.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_core #(
	parameter HAS_RUN_REP = 0
) (
	input wire clk,
	input wire rst_n,
	input wire run,
	input wire [4:0] run_rep,
	output wire stopped,
	input wire irq,
	/* Instruction port (IMEM, synchronous BRAM read) */
	output wire i_en,
	output wire [31:0] i_addr,
	input wire [31:0] i_rdata,
	/* Data port (to atg_cpu_win) */
	output wire d_valid,
	output wire d_write,
	output wire [31:0] d_addr,
	output reg [31:0] d_wdata,
	output reg [3:0] d_be,
	input wire d_ready,
	input wire [31:0] d_rdata,
	/* Faults (to atg_cpu_fw) */
	output reg fault,
	output reg [31:0] fault_pc,
	/* Diagnostics */
	output wire [31:0] curr_pc,
	output wire [3:0] curr_mcause,
	output wire [31:0] curr_mepc,
	output wire curr_in_irq,
	output wire curr_faulted
);
	localparam [31:0] IRQ_VECTOR = 32'h0000_0010;
	/* SYSTEM: only these two; CSR*, ECALL, EBREAK fault. */
	localparam [31:0] MRET = 32'h3020_0073;
	localparam [31:0] WFI = 32'h1050_0073;

	localparam [6:0] OPC_LUI = 7'b0110111;
	localparam [6:0] OPC_AUIPC = 7'b0010111;
	localparam [6:0] OPC_JAL = 7'b1101111;
	localparam [6:0] OPC_JALR = 7'b1100111;
	localparam [6:0] OPC_BRANCH = 7'b1100011;
	localparam [6:0] OPC_LOAD = 7'b0000011;
	localparam [6:0] OPC_STORE = 7'b0100011;
	localparam [6:0] OPC_IMM = 7'b0010011;
	localparam [6:0] OPC_OP = 7'b0110011;
	localparam [6:0] OPC_FENCE = 7'b0001111;

	/* atg_cpu_alu op codes. */
	localparam [3:0] A_ADD = 4'd0;
	localparam [3:0] A_SUB = 4'd1;
	localparam [3:0] A_SLL = 4'd2;
	localparam [3:0] A_SLT = 4'd3;
	localparam [3:0] A_SLTU = 4'd4;
	localparam [3:0] A_XOR = 4'd5;
	localparam [3:0] A_SRL = 4'd6;
	localparam [3:0] A_SRA = 4'd7;
	localparam [3:0] A_OR = 4'd8;
	localparam [3:0] A_AND = 4'd9;
	localparam [3:0] A_PASS_B = 4'd10;

	/* Pipeline state. */
	reg [31:0] pc_f;	/* address fetched this cycle */
	/* 32-bit alternating AOI/OAI Kogge-Stone adder (<= 8 cmos3, zero sc8->sc24 ripple). */
	function [32:0] fn_ks_add32;
		input [31:0] a_in;
		input [31:0] b_in;
		input ci_in;
		reg [31:0] x0, g0_n, p0_n, g1, p1, g2_n, p2_n, g3, p3, g4_n, p4_n, g5, sum_w;
		begin
			x0      = a_in ^ b_in;
			g0_n    = ~(a_in & b_in);
			p0_n    = ~(a_in | b_in);
			g0_n[0] = ~((a_in[0] & b_in[0]) | ((a_in[0] | b_in[0]) & ci_in));
			g1      = ~(g0_n & (p0_n | {g0_n[30:0], 1'b1}));
			p1      = ~(p0_n | {p0_n[30:0], 1'b1});
			g2_n    = ~(g1 | (p1 & {g1[29:0], 2'b00}));
			p2_n    = ~(p1 & {p1[29:0], 2'b00});
			g3      = ~(g2_n & (p2_n | {g2_n[27:0], 4'hF}));
			p3      = ~(p2_n | {p2_n[27:0], 4'hF});
			g4_n    = ~(g3 | (p3 & {g3[23:0], 8'h00}));
			p4_n    = ~(p3 & {p3[23:0], 8'h00});
			g5      = ~(g4_n & (p4_n | {g4_n[15:0], 16'hFFFF}));
			sum_w   = x0 ^ {g5[30:0], ci_in};
			fn_ks_add32 = {g5[31], sum_w};
		end
	endfunction

	/* 32-bit alternating AOI/OAI parallel-prefix comparator (a_in < b_in, <= 7 cmos3). */
	function fn_cmp_lt;
		input [31:0] a_in;
		input [31:0] b_in;
		reg [31:0] g0_n, t0_n, g1, t1, g2_n, t2_n, g3, t3, g4_n, t4_n, g5;
		begin
			g0_n = ~(b_in & ~a_in);
			t0_n = ~(b_in | ~a_in);
			g1   = ~(g0_n & (t0_n | {g0_n[30:0], 1'b1}));
			t1   = ~(t0_n | {t0_n[30:0], 1'b1});
			g2_n = ~(g1 | (t1 & {g1[29:0], 2'b00}));
			t2_n = ~(t1 & {t1[29:0], 2'b00});
			g3   = ~(g2_n & (t2_n | {g2_n[27:0], 4'hF}));
			t3   = ~(t2_n | {t2_n[27:0], 4'hF});
			g4_n = ~(g3 | (t3 & {g3[23:0], 8'h00}));
			t4_n = ~(t3 & {t3[23:0], 8'h00});
			g5   = ~(g4_n & (t4_n | {g4_n[15:0], 16'hFFFF}));
			fn_cmp_lt = g5[31];
		end
	endfunction

	wire [32:0] pc_f_res = fn_ks_add32(pc_f, 32'd4, 1'b0);
	wire [31:0] pc_f_4 = pc_f_res[31:0];	/* pc_f + 4 */
	wire pc_f_co = pc_f_res[32];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* DONT_TOUCH = "TRUE" *)
`endif
	reg [31:0] pc_d;	/* address of the instruction in D (i_rdata) */
	reg [31:0] pc_d4;
	reg d_vld;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* DONT_TOUCH = "TRUE" *)
`endif
	reg [31:0] pc_e;	/* address of the instruction in E */
	reg [31:0] pc_e4;
	reg [4:0] rd_e;
	reg [2:0] f3_e;
	reg rd_nz_e;
	reg is_auipc_e, is_jal_e, is_jalr_e, is_br_e, is_ld_e, is_st_e;
	reg is_m_e, is_mret_e, is_wfi_e, is_fast_e, legal_ab_e, legal_cs_e, is_mem_e, has_rd_e, pc_out_e;
`ifdef SYNTH_KINTEX_ULTRASCALE
	reg legal_ab_lo_e, legal_ab_hi_e, has_rd_ab_e, has_rd_c_e;
	reg legal_c_imm_sh_e, legal_c_imm_oth_e, legal_c_op_e, legal_s_lo_e, legal_s_hi_e;
	reg rs1_w_hit_e, rs2_w_hit_e;
	reg [31:0] w_val_d_e;
`endif
	reg br_sel_j_e, br_sel_eq_e, br_sel_lt_e, br_sel_ltu_e;
	reg [31:0] ea_b_e, pc_imm_b_e;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* DONT_TOUCH = "TRUE" *)
`endif
	reg [31:0] rs1_e, rs2_e;	/* its operands as read in D */
	(* keep = "true" *) reg fwd1_e0, fwd1_e1, fwd1_e2, fwd1_e3;
	(* keep = "true" *) reg fwd2_e0, fwd2_e1, fwd2_e2, fwd2_e3;	/* take them from W instead (decided in D: timing) */
	reg e_vld;
	reg e_busy;	/* its access or multiply/divide has started */
	reg mem_prep_r, mem_req_r, mem_done_r;
	reg d_valid_r, d_write_r;
	reg [31:0] d_addr_r, mem_rdata_r;
	reg [1:0] ea_r;
	reg jump_s1_r, jump_pend_r, br_eq_p_r, br_lt_p_r, br_ltu_p_r;
	reg md_s1_r;
	reg [31:0] jump_tgt_r;
	reg [31:0] op1_r, op2_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* DONT_TOUCH = "TRUE" *)
`endif
	reg w_wen;	/* W: the last completed instruction writes w_rd */
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* DONT_TOUCH = "TRUE" *)
`endif
	reg [4:0] w_rd;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* DONT_TOUCH = "TRUE" *)
`endif
	reg [31:0] w_val;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* DONT_TOUCH = "TRUE" *)
`endif
	reg [3:0] alu_op_e;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* DONT_TOUCH = "TRUE" *)
`endif
	reg [31:0] alu_b_imm_e;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* DONT_TOUCH = "TRUE" *)
`endif
	reg alu_b_sel_imm_e;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* DONT_TOUCH = "TRUE" *)
`endif
	reg is_alu_e;
	reg faulted;
	reg in_irq;
	reg [31:0] mepc;
	reg [3:0] mcause_q;
	/* x1..x31; rf[0] is never read (zero-based: an index needs no subtraction). */
	reg [31:0] rf [0:31];
`ifdef SYNTH_KINTEX_ULTRASCALE
	integer ku_rfi;
	initial begin
		for (ku_rfi = 0; ku_rfi < 32; ku_rfi = ku_rfi + 1)
			rf[ku_rfi] = 32'd0;
	end
`endif

	/* D: register read, with the value W writes in this cycle. */
	wire [4:0] d_ra = i_rdata[19:15];
	wire [4:0] d_rb = i_rdata[24:20];
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire [31:0] d_rs1 = rf[d_ra];
	wire [31:0] d_rs2 = rf[d_rb];
`else
	wire [31:0] d_rs1 = (d_ra == 5'd0) ? 32'd0 : (w_wen && w_rd == d_ra) ? w_val : rf[d_ra];
	wire [31:0] d_rs2 = (d_rb == 5'd0) ? 32'd0 : (w_wen && w_rd == d_rb) ? w_val : rf[d_rb];
`endif

	/* D: decode of i_rdata for E-stage ALU pre-computation (timing at 200 MHz).
	 * Only ALU instructions (LUI, OP-IMM, OP) need pre-decoding here; loads/stores
	 * use ea_add directly, and JALR computes its target via jalr_t in stage E. */
	wire [6:0] d_opc = i_rdata[6:0];
	wire [2:0] d_f3  = i_rdata[14:12];
	wire [6:0] d_f7  = i_rdata[31:25];

	wire [31:0] d_imm_i = {{20{i_rdata[31]}}, i_rdata[31:20]};
	wire [31:0] d_imm_s = {{20{i_rdata[31]}}, i_rdata[31:25], i_rdata[11:7]};
	wire [31:0] d_imm_b = {{19{i_rdata[31]}}, i_rdata[31], i_rdata[7], i_rdata[30:25], i_rdata[11:8], 1'b0};
	wire [31:0] d_imm_u = {i_rdata[31:12], 12'd0};
	wire [31:0] d_imm_j = {{11{i_rdata[31]}}, i_rdata[31], i_rdata[19:12], i_rdata[20], i_rdata[30:21], 1'b0};

	wire d_opc_op  = d_opc[1:0] == 2'b11;
	wire [4:0] d_op5 = d_opc[6:2];
	wire d_is_lui   = d_opc_op && d_op5 == 5'b01101;
	wire d_is_auipc = d_opc_op && d_op5 == 5'b00101;
	wire d_is_jal   = d_opc_op && d_op5 == 5'b11011;
	wire d_is_jalr  = d_opc_op && d_op5 == 5'b11001 && d_f3 == 3'd0;
	wire d_is_br    = d_opc_op && d_op5 == 5'b11000 && d_f3[2:1] != 2'b01;
	wire d_is_ld    = d_opc_op && d_op5 == 5'b00000 && (d_f3 == 3'd0 || d_f3 == 3'd1 || d_f3 == 3'd2 ||
		d_f3 == 3'd4 || d_f3 == 3'd5);
	wire d_is_st    = d_opc_op && d_op5 == 5'b01000 && (d_f3 == 3'd0 || d_f3 == 3'd1 || d_f3 == 3'd2);
	wire d_f7_0  = (d_f7 == 7'd0);
	wire d_f7_20 = (d_f7 == 7'h20);
	wire d_imm_bad  = (d_f3 == 3'd1 && !d_f7_0) || (d_f3 == 3'd5 && !d_f7_0 && !d_f7_20);
	wire d_is_imm   = d_opc_op && d_op5 == 5'b00100 && !d_imm_bad;
	wire d_is_op    = d_opc_op && d_op5 == 5'b01100 && (d_f7_0 || (d_f7_20 && (d_f3 == 3'd0 || d_f3 == 3'd5)));
	wire d_is_m     = d_opc_op && d_op5 == 5'b01100 && d_f7 == 7'd1;
	wire d_is_fence = d_opc_op && d_op5 == 5'b00011 && d_f3[2:1] == 2'b00;
	wire d_is_mret  = (i_rdata == 32'h3020_0073);
	wire d_is_wfi   = (i_rdata == 32'h1050_0073);
	wire d_leg_c = d_is_imm || d_is_op || d_is_m;
	wire d_leg_s = d_is_mret || d_is_wfi;
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire ku_f3_ld = !d_f3[2] ? (d_f3[1:0] != 2'b11) : !d_f3[1];
	wire ku_f3_st = !d_f3[2] && (d_f3[1:0] != 2'b11);
	wire ku_f3_br = (d_f3[2:1] != 2'b01);
	wire ku_f3_zr = (d_f3 == 3'd0);
	wire ku_f3_fn = (d_f3[2:1] == 2'b00);
	wire ku_ab_lo0 = (d_op5[2:0] == 3'b000) ? ku_f3_ld : (d_op5[2:0] == 3'b011) ? ku_f3_fn : (d_op5[2:0] == 3'b101);
	wire ku_ab_lo1 = (d_op5[2:0] == 3'b000) ? ku_f3_st : (d_op5[2:0] == 3'b101);
	wire ku_ab_lo  = d_op5[3] ? ku_ab_lo1 : ku_ab_lo0;
	wire ku_ab_hi  = (d_op5[2:0] == 3'b000) ? ku_f3_br : (d_op5[2:0] == 3'b001) ? ku_f3_zr : (d_op5[2:0] == 3'b011);
	wire ku_leg_ab_lo = d_opc_op && !d_op5[4] && ku_ab_lo;
	wire ku_leg_ab_hi = d_opc_op && d_op5[4] && d_op5[3] && ku_ab_hi;
	wire d_leg_ab  = ku_leg_ab_lo || ku_leg_ab_hi;

	wire ku_f7_lo4z  = (d_f7[4:1] == 4'd0) && !d_f7[6];
	wire ku_f7_z     = ku_f7_lo4z && !d_f7[5] && !d_f7[0];
	wire ku_f7_1     = ku_f7_lo4z && !d_f7[5] &&  d_f7[0];
	wire ku_f7_20    = ku_f7_lo4z &&  d_f7[5] && !d_f7[0];
	wire ku_imm_f7ok = (d_f3 == 3'd1) ? ku_f7_z : (d_f3 == 3'd5) ? (ku_f7_z || ku_f7_20) : 1'b1;
	wire ku_op_f7ok  = ku_f7_z || ku_f7_1 || (ku_f7_20 && (d_f3 == 3'd0 || d_f3 == 3'd5));
	wire ku_leg_c    = d_opc_op && !d_op5[4] && (d_op5[2:0] == 3'b100) && (d_op5[3] ? ku_op_f7ok : ku_imm_f7ok);
	wire ku_c_hdr    = d_opc_op && !d_op5[4] && (d_op5[2:0] == 3'b100);
	wire ku_c_imm_sh = ku_c_hdr && !d_op5[3] && (d_f3 == 3'd1 || d_f3 == 3'd5) && !d_f7[6] && (d_f7[4:0] == 5'd0) && (!d_f7[5] || d_f3[2]);
	wire ku_c_imm_ot = ku_c_hdr && !d_op5[3] && (d_f3 != 3'd1) && (d_f3 != 3'd5);
	wire ku_op_f7_50 = !(d_f7[5] && d_f7[0]) && (!d_f7[5] || d_f3 == 3'd0 || d_f3 == 3'd5);
	wire ku_c_op     = ku_c_hdr && d_op5[3] && ku_f7_lo4z && ku_op_f7_50;
	wire ku_sys_lo20 = (i_rdata[19:0] == 20'h00073);
	wire ku_sys_hi12 = (i_rdata[31:20] == 12'h302) || (i_rdata[31:20] == 12'h105);
	wire ku_leg_s    = ku_sys_lo20 && ku_sys_hi12;
	wire d_leg_cs    = ku_leg_c || ku_leg_s;
`else
	wire d_leg_a = d_is_lui || d_is_auipc || d_is_jal || d_is_jalr;
	wire d_leg_b = d_is_br || d_is_ld || d_is_st || d_is_fence;
	wire d_leg_ab = d_leg_a || d_leg_b;
	wire d_leg_cs = d_leg_c || d_leg_s;
`endif
	wire d_legal  = d_leg_ab || d_leg_cs;
	wire d_is_mem   = d_is_ld || d_is_st;
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire ku_rd_lo0 = (d_op5[2:0] == 3'b000) ? ku_f3_ld : (d_op5[2:0] == 3'b101);
	wire ku_rd_lo1 = (d_op5[2:0] == 3'b101);
	wire ku_rd_lo  = d_op5[3] ? ku_rd_lo1 : ku_rd_lo0;
	wire ku_rd_hi  = (d_op5[2:0] == 3'b001) ? ku_f3_zr : (d_op5[2:0] == 3'b011);
	wire ku_rd_ab  = d_opc_op && (d_op5[4] ? (d_op5[3] && ku_rd_hi) : ku_rd_lo);
	wire d_has_rd  = ku_rd_ab || ku_leg_c;
`else
	wire d_has_rd   = d_is_lui || d_is_auipc || d_is_jal || d_is_jalr || d_is_ld || d_is_imm || d_is_op || d_is_m;
`endif
	wire [31:0] d_ea_b     = d_is_st ? d_imm_s : d_imm_i;
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire [31:0] d_pc_imm_b = i_rdata[6] ? (i_rdata[2] ? d_imm_j : d_imm_b) : d_imm_u;
`else
	wire [31:0] d_pc_imm_b = d_is_jal ? d_imm_j : (d_is_br ? d_imm_b : d_imm_u);
`endif

`ifdef SYNTH_KINTEX_ULTRASCALE
	wire [31:0] d_alu_b_imm = i_rdata[2] ? d_imm_u : d_imm_i;
	wire d_alu_b_sel_imm = i_rdata[2] || !i_rdata[5];
`else
	wire [31:0] d_alu_b_imm = (d_is_lui || d_is_auipc) ? d_imm_u : d_imm_i;
	wire d_alu_b_sel_imm = d_is_lui || d_is_imm || d_is_auipc;
`endif
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire d_is_alu = i_rdata[4] && !(i_rdata[5] && !i_rdata[2] && i_rdata[25]);
	wire ku_sa_lo  = !d_op5[4] && (d_op5[2:0] == 3'b000) && (d_op5[3] ? ku_f3_st : ku_f3_ld);
	wire ku_slow_a = d_opc_op && ((d_op5[4:3] == 2'b11) ? ku_ab_hi : ku_sa_lo);
	wire ku_wfi    = (i_rdata[6:2] == 5'b11100 && !i_rdata[30]);
	wire d_is_fast = !(ku_slow_a || d_is_alu || d_is_m || ku_wfi);
`else
	wire d_is_alu = d_is_lui || d_is_imm || d_is_op || d_is_auipc;
	wire d_is_fast = !(d_is_mem || d_is_br || d_is_jalr || d_is_jal) && !(d_is_alu || d_is_m || d_is_wfi);
`endif

	wire [3:0] d_alu_norm =
		(d_f3 == 3'd0) ? ((d_is_op && d_f7[5]) ? A_SUB : A_ADD) :
		(d_f3 == 3'd1) ? A_SLL :
		(d_f3 == 3'd2) ? A_SLT :
		(d_f3 == 3'd3) ? A_SLTU :
		(d_f3 == 3'd4) ? A_XOR :
		(d_f3 == 3'd5) ? (d_f7[5] ? A_SRA : A_SRL) :
		(d_f3 == 3'd6) ? A_OR : A_AND;
	wire [3:0] d_alu_op = d_is_lui ? A_PASS_B : (d_is_auipc ? A_ADD : d_alu_norm);

	/* E: decode precomputed in D. */
	wire [4:0] rd      = rd_e;
	wire [2:0] f3      = f3_e;
	wire is_auipc      = is_auipc_e;
	wire is_jal        = is_jal_e;
	wire is_jalr       = is_jalr_e;
	wire is_br         = is_br_e;
	wire is_ld         = is_ld_e;
	wire is_st         = is_st_e;
	wire is_m          = is_m_e;
	wire is_mret       = is_mret_e;
	wire is_wfi        = is_wfi_e;
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire legal         = legal_ab_lo_e || legal_ab_hi_e || legal_c_imm_sh_e || legal_c_imm_oth_e || legal_c_op_e || (legal_s_lo_e && legal_s_hi_e);
	wire is_mem        = is_mem_e;
	wire has_rd        = has_rd_ab_e || legal_c_imm_sh_e || legal_c_imm_oth_e || legal_c_op_e;
`else
	wire legal         = legal_ab_e || legal_cs_e;
	wire is_mem        = is_mem_e;
	wire has_rd        = has_rd_e;
`endif

	/* E's operands: W holds the instruction just before it (program order). */
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire [31:0] rs1 = {
		fwd1_e3 ? w_val[31:24] : (rs1_w_hit_e ? w_val_d_e[31:24] : rs1_e[31:24]),
		fwd1_e2 ? w_val[23:16] : (rs1_w_hit_e ? w_val_d_e[23:16] : rs1_e[23:16]),
		fwd1_e1 ? w_val[15:8]  : (rs1_w_hit_e ? w_val_d_e[15:8]  : rs1_e[15:8]),
		fwd1_e0 ? w_val[7:0]   : (rs1_w_hit_e ? w_val_d_e[7:0]   : rs1_e[7:0])
	};
	wire [31:0] rs2 = {
		fwd2_e3 ? w_val[31:24] : (rs2_w_hit_e ? w_val_d_e[31:24] : rs2_e[31:24]),
		fwd2_e2 ? w_val[23:16] : (rs2_w_hit_e ? w_val_d_e[23:16] : rs2_e[23:16]),
		fwd2_e1 ? w_val[15:8]  : (rs2_w_hit_e ? w_val_d_e[15:8]  : rs2_e[15:8]),
		fwd2_e0 ? w_val[7:0]   : (rs2_w_hit_e ? w_val_d_e[7:0]   : rs2_e[7:0])
	};
`else
	wire [31:0] rs1 = {
		fwd1_e3 ? w_val[31:24] : rs1_e[31:24],
		fwd1_e2 ? w_val[23:16] : rs1_e[23:16],
		fwd1_e1 ? w_val[15:8]  : rs1_e[15:8],
		fwd1_e0 ? w_val[7:0]   : rs1_e[7:0]
	};
	wire [31:0] rs2 = {
		fwd2_e3 ? w_val[31:24] : rs2_e[31:24],
		fwd2_e2 ? w_val[23:16] : rs2_e[23:16],
		fwd2_e1 ? w_val[15:8]  : rs2_e[15:8],
		fwd2_e0 ? w_val[7:0]   : rs2_e[7:0]
	};
`endif

	/* ALU: registered operands on Cycle 0 (alu_issue), alu_y_r on Cycle 1 (alu_s1_r), wb on Cycle 2 (alu_s2_r). */
	wire [31:0] alu_b = alu_b_sel_imm_e ? alu_b_imm_e : rs2;
	wire [3:0] alu_op = alu_op_e;
	wire [31:0] alu_y;
	wire alu_eq, alu_lt, alu_ltu;
	reg irq_r;
	reg alu_s1_r, alu_s2_r;
	reg [31:0] alu_a_r, alu_b_r, alu_y_r;

	atg_cpu_alu alu (
		.op(alu_op), .a(alu_a_r), .b(alu_b_r),
		.y(alu_y), .eq(alu_eq), .lt(alu_lt), .ltu(alu_ltu)
	);

	/* Parallel prefix branch comparator on resolved op1_r and op2_r (registered into jump_taken_r). */
	wire br_eq = (op1_r[31:24] == op2_r[31:24]) && (op1_r[23:16] == op2_r[23:16]) &&
		(op1_r[15:8] == op2_r[15:8]) && (op1_r[7:0] == op2_r[7:0]);
	wire br_ltu = fn_cmp_lt(op1_r, op2_r);
	wire br_lt  = fn_cmp_lt({~op1_r[31], op1_r[30:0]}, {~op2_r[31], op2_r[30:0]});
	wire [31:0] br_y = 32'd0;

	/* Fast 4-way branch condition from pre-decoded jump/branch type & polarity-adjusted br_*_p_r flags. */
	wire br_cond_pend = br_sel_j_e | (br_sel_eq_e & br_eq_p_r) |
		(br_sel_lt_e & br_lt_p_r) | (br_sel_ltu_e & br_ltu_p_r);
	wire jump_taken_pend = jump_pend_r && br_cond_pend;

	/*
	 * Fast Kogge-Stone effective address (from op1_r) and branch target.
	 */
	wire [31:0] ea_b = ea_b_e;
	wire [32:0] ea_res = fn_ks_add32(op1_r, ea_b, 1'b0);
	wire [31:0] ea_full = ea_res[31:0];
	wire ea_co = ea_res[32];
	wire [1:0] ea_p = {op1_r[1] ^ ea_b[1] ^ (op1_r[0] & ea_b[0]), op1_r[0] ^ ea_b[0]};

	wire [31:0] pc_imm_b = pc_imm_b_e;
	wire [32:0] pi_res = fn_ks_add32(pc_e, pc_imm_b, 1'b0);
	wire [31:0] pc_imm = pi_res[31:0];
	wire pc_imm_co = pi_res[32];

	wire [31:0] link = pc_e4;
	wire [1:0] pc_imm_lo = {pc_e[1] ^ pc_imm_b[1] ^ (pc_e[0] & pc_imm_b[0]), pc_e[0] ^ pc_imm_b[0]};
	wire [31:0] jalr_t = {ea_full[31:1], 1'b0};
	wire taken = is_mret | jump_taken_pend;
	wire [31:0] target = is_mret ? mepc : jump_tgt_r;
	wire [1:0] target_lo = is_mret ? mepc[1:0] : jump_tgt_r[1:0];

	/* Multiply/divide. */
	wire md_busy, md_done;
	wire [31:0] md_y;

	/* Faults of the instruction in E (memory misalignment checked on mem_prep_r from op1_r). */
	wire mis_mem = mem_prep_r && (f3[1] ? (ea_p[1] | ea_p[0]) : (f3[0] & ea_p[0]));
	wire mis_jump = taken && target_lo != 2'd0;
	wire pc_out = pc_out_e;
	wire bad = !legal || mis_mem || mis_jump || pc_out;

	/* Execution control (flattened: exec and issue signals bypass take_irq). */
	wire irq_cond = irq_r && !in_irq;
	wire take_irq = e_vld && !e_busy && !faulted && run && irq_cond;
	wire exec_nf  = e_vld && (e_busy || (run && !irq_cond));
	wire do_fault = !faulted && ((exec_nf && (!legal || mis_jump || pc_out)) || mis_mem);
	wire [3:0] do_fault_cause = pc_out ? 4'd1 : (!legal ? 4'd2 : (mis_jump ? 4'd0 : (is_ld ? 4'd4 : 4'd6)));
	/* A faulting instruction may still "complete" (it writes nothing and
	 * the core stops the next cycle), so e_done does not wait for the
	 * fault checks (timing). */
	wire issue_base_nf = e_vld && !e_busy && run && !irq_cond && !pc_out;
	wire issue_base = !faulted && issue_base_nf;
	wire md_issue_nf   = issue_base_nf && is_m && !md_s1_r;
	wire mem_issue_nf  = issue_base_nf && is_mem && !mem_prep_r && !mem_req_r && !mem_done_r;
	wire jump_issue_nf = issue_base_nf && (is_br || is_jalr || is_jal) && !jump_s1_r && !jump_pend_r;
	wire alu_issue_nf  = issue_base_nf && is_alu_e && !alu_s1_r && !alu_s2_r;
	wire md_issue   = !faulted && md_issue_nf;
	wire mem_issue  = !faulted && mem_issue_nf;
	wire jump_issue = !faulted && jump_issue_nf;
	wire alu_issue  = !faulted && alu_issue_nf;
	wire fast_done_nofault = e_vld && run && !irq_cond && ((is_wfi && irq_r) | is_fast_e);
	wire e_done_other = mem_done_r | jump_pend_r | alu_s2_r | md_done;
	wire e_done_nofault = e_done_other | fast_done_nofault;
	wire e_done = e_done_other | (!faulted && fast_done_nofault);

	wire exec_ok_nf = e_vld && !e_busy && run;
	wire exec_ok = !faulted && exec_ok_nf;
	wire take_irq_nf = exec_ok_nf && irq_cond;
	wire taken_done_nf = jump_taken_pend || (exec_ok_nf && !irq_cond && is_mret);
	wire taken_done = jump_taken_pend || (exec_ok && !irq_cond && is_mret);
	wire redirect_nf = jump_taken_pend || (exec_ok_nf && (irq_cond ? !e_busy : is_mret));
	wire redirect = jump_taken_pend || (exec_ok && (irq_cond ? !e_busy : is_mret));
	/* D moves into E when E is empty or completes (and nothing is flushed). */
	/* E takes D's instruction when it is empty or completes; a redirect
	 * only marks it invalid (the data registers do not wait for it). */
	wire e_free = !e_vld || e_done;
	wire d_adv_nf = d_vld && (!e_vld || e_done_nofault);
	wire d_adv = !faulted && d_adv_nf;
	wire i_en_nf = !d_vld || !e_vld || e_done_nofault;

	assign i_en = !faulted && i_en_nf;
	assign i_addr = {pc_f[31:2], 2'b00};
	assign stopped = faulted || (!run && !e_busy);

	/* Data port (fully registered via mem_issue so atg_cpu_win receives clean FFs). */
	assign d_valid = d_valid_r;
	assign d_write = d_write_r;
	assign d_addr  = d_addr_r;
	reg [3:0]  d_be_c;
	reg [31:0] d_wdata_c;

	always @(*) begin
		case (f3[1:0])
		2'd0: begin
			d_be_c = ea_p == 2'd0 ? 4'b0001 : ea_p == 2'd1 ? 4'b0010 :
				ea_p == 2'd2 ? 4'b0100 : 4'b1000;
			d_wdata_c = {4{op2_r[7:0]}};
		end
		2'd1: begin
			d_be_c = ea_p[1] ? 4'b1100 : 4'b0011;
			d_wdata_c = {2{op2_r[15:0]}};
		end
		default: begin
			d_be_c = 4'b1111;
			d_wdata_c = op2_r;
		end
		endcase
	end

	/* Split load alignment (mem_req_r && d_ready -> mem_rdata_r) and width/sign decode (mem_done_r -> w_val). */
	wire [31:0] ld_sh_w = ea_r == 2'd0 ? d_rdata : ea_r == 2'd1 ? {8'd0, d_rdata[31:8]} :
		ea_r == 2'd2 ? {16'd0, d_rdata[31:16]} : {24'd0, d_rdata[31:24]};
	reg [31:0] ld_val;

	always @(*) begin
		case (f3)
		3'd0: ld_val = {{24{mem_rdata_r[7]}}, mem_rdata_r[7:0]};
		3'd1: ld_val = {{16{mem_rdata_r[15]}}, mem_rdata_r[15:0]};
		3'd4: ld_val = {24'd0, mem_rdata_r[7:0]};
		3'd5: ld_val = {16'd0, mem_rdata_r[15:0]};
		default: ld_val = mem_rdata_r;
		endcase
	end

	/* Write-back value: split into fast registered ALU path and other sources */
	wire [31:0] other_wb = is_ld ? ld_val : (is_m ? md_y : link);
	wire [31:0] wb = is_alu_e ? alu_y_r : other_wb;

	/* W: the register write (repeated while W holds it: harmless). */
	always @(posedge clk) begin
		if (w_wen)
			rf[w_rd] <= w_val;
	end

	atg_cpu_muldiv muldiv (
		.clk(clk), .rst_n(rst_n), .start(md_s1_r), .op(f3), .a(op1_r), .b(op2_r),
		.busy(md_busy), .done(md_done), .y(md_y)
	);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			pc_f <= 32'd0;
			d_vld <= 1'b0;
			e_vld <= 1'b0;
			w_wen <= 1'b0;
			e_busy <= 1'b0;
			mem_prep_r <= 1'b0;
			mem_req_r <= 1'b0;
			mem_done_r <= 1'b0;
			d_valid_r <= 1'b0;
			d_write_r <= 1'b0;
			d_addr_r <= 32'd0;
			mem_rdata_r <= 32'd0;
			d_wdata <= 32'd0;
			d_be <= 4'd0;
			ea_r <= 2'd0;
			jump_s1_r <= 1'b0;
			jump_pend_r <= 1'b0;
			br_eq_p_r <= 1'b0;
			br_lt_p_r <= 1'b0;
			br_ltu_p_r <= 1'b0;
			md_s1_r <= 1'b0;
			jump_tgt_r <= 32'd0;
			op1_r <= 32'd0;
			op2_r <= 32'd0;
			irq_r <= 1'b0;
			alu_s1_r <= 1'b0;
			alu_s2_r <= 1'b0;
			alu_a_r <= 32'd0;
			alu_b_r <= 32'd0;
			alu_y_r <= 32'd0;
			faulted <= 1'b0;
			in_irq <= 1'b0;
			mepc <= 32'd0;
			mcause_q <= 4'd0;
			fault <= 1'b0;
			fault_pc <= 32'd0;
		end else begin
			fault <= 1'b0;
			if (do_fault) begin
				faulted  <= 1'b1;
				fault    <= 1'b1;
				mcause_q <= do_fault_cause;
			end
			/* Follows E until the fault, then holds (no enable on the
			 * fault checks: timing). */
			if (!faulted)
				fault_pc <= pc_e;
			if (mem_issue || jump_issue || md_issue) begin
				op1_r <= rs1;
				op2_r <= rs2;
			end
			md_s1_r <= md_issue;
			if (mem_issue)
				mem_prep_r <= 1'b1;
			else if (mem_prep_r)
				mem_prep_r <= 1'b0;
			if (mem_prep_r && !mis_mem) begin
				mem_req_r <= 1'b1;
				d_valid_r <= 1'b1;
				d_write_r <= is_st_e;
				d_addr_r  <= ea_full;
				d_be      <= d_be_c;
				d_wdata   <= d_wdata_c;
				ea_r      <= ea_p;
			end else if (mem_req_r && d_ready) begin
				mem_req_r   <= 1'b0;
				d_valid_r   <= 1'b0;
				mem_done_r  <= 1'b1;
				mem_rdata_r <= ld_sh_w;
			end else if (mem_done_r) begin
				mem_done_r <= 1'b0;
			end
			if (jump_issue)
				jump_s1_r <= 1'b1;
			if (jump_s1_r) begin
				jump_s1_r   <= 1'b0;
				jump_pend_r <= 1'b1;
			end else if (jump_pend_r) begin
				jump_pend_r <= 1'b0;
			end
			/* Latched on jump_s1_r cycle from op1_r/op2_r with f3_e[0] polarity folded in. */
			br_eq_p_r  <= br_eq ^ f3_e[0];
			br_lt_p_r  <= br_lt ^ f3_e[0];
			br_ltu_p_r <= br_ltu ^ f3_e[0];
			jump_tgt_r <= is_jalr ? jalr_t : pc_imm;
			alu_y_r <= alu_y;
			if (alu_issue) begin
				alu_s1_r <= 1'b1;
				alu_a_r  <= is_auipc ? pc_e : rs1;
				alu_b_r  <= alu_b;
			end else if (alu_s1_r) begin
				alu_s1_r <= 1'b0;
				alu_s2_r <= 1'b1;
			end else if (alu_s2_r) begin
				alu_s2_r <= 1'b0;
			end
			irq_r <= irq;
			if (faulted) begin
				if (e_done_other)
					e_busy <= 1'b0;
			end else if (e_done_nofault)
				e_busy <= 1'b0;
			else if (mem_issue_nf || md_issue_nf || jump_issue_nf || alu_issue_nf)
				e_busy <= 1'b1;
			if (faulted) begin
				if (e_done_other && is_mret)
					in_irq <= 1'b0;
			end else if (take_irq_nf) begin
				mepc <= is_wfi ? link : pc_e;
				in_irq <= 1'b1;
				mcause_q <= 4'd11;
			end else if (e_done_nofault && is_mret) begin
				in_irq <= 1'b0;
			end
			if (faulted ? e_done_other : e_done_nofault)
				w_wen <= has_rd && rd_nz_e && !bad;
			/* E. */
			if (faulted) begin
				if (e_done_other)
					e_vld <= 1'b0;
			end else if (d_adv_nf) begin
				e_vld <= !redirect_nf;
			end else if (e_done_nofault || take_irq_nf) begin
				e_vld <= 1'b0;
			end
			/* F and D: flattened 1-hot next-PC mux (cuts pc_imm -> target -> redirect -> pc_f chain). */
			if (faulted) begin
				if (jump_taken_pend)
					d_vld <= 1'b0;
			end else if (redirect_nf) begin
				d_vld <= 1'b0;
			end else if (i_en_nf) begin
				d_vld <= 1'b1;
			end

			if (faulted) begin
				if (jump_taken_pend)
					pc_f <= jump_tgt_r;
			end else if (take_irq_nf) begin
				pc_f <= IRQ_VECTOR;
			end else if (taken_done_nf) begin
				pc_f <= is_mret ? mepc : jump_tgt_r;
			end else if (i_en_nf) begin
				pc_f <= pc_f_4;
			end
		end
	end

	/* Data registers of the stages */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			pc_d            <= 32'd0;
			pc_d4           <= 32'd0;
			pc_e            <= 32'd0;
			pc_e4           <= 32'd0;
			rd_e            <= 5'd0;
			f3_e            <= 3'd0;
			rd_nz_e         <= 1'b0;
			is_auipc_e      <= 1'b0;
			is_jal_e        <= 1'b0;
			is_jalr_e       <= 1'b0;
			is_br_e         <= 1'b0;
			is_ld_e         <= 1'b0;
			is_st_e         <= 1'b0;
			is_m_e          <= 1'b0;
			is_mret_e       <= 1'b0;
			is_wfi_e        <= 1'b0;
			is_fast_e       <= 1'b0;
			br_sel_j_e      <= 1'b0;
			br_sel_eq_e     <= 1'b0;
			br_sel_lt_e     <= 1'b0;
			br_sel_ltu_e    <= 1'b0;
			legal_ab_e      <= 1'b0;
			legal_cs_e      <= 1'b0;
			is_mem_e        <= 1'b0;
			has_rd_e        <= 1'b0;
`ifdef SYNTH_KINTEX_ULTRASCALE
			legal_ab_lo_e   <= 1'b0;
			legal_ab_hi_e   <= 1'b0;
			has_rd_ab_e     <= 1'b0;
			has_rd_c_e      <= 1'b0;
			legal_c_imm_sh_e  <= 1'b0;
			legal_c_imm_oth_e <= 1'b0;
			legal_c_op_e      <= 1'b0;
			legal_s_lo_e      <= 1'b0;
			legal_s_hi_e      <= 1'b0;
			rs1_w_hit_e       <= 1'b0;
			rs2_w_hit_e       <= 1'b0;
			w_val_d_e         <= 32'd0;
`endif
			pc_out_e        <= 1'b0;
			ea_b_e          <= 32'd0;
			pc_imm_b_e      <= 32'd0;
			rs1_e           <= 32'd0;
			rs2_e           <= 32'd0;
			fwd1_e0         <= 1'b0;
			fwd1_e1         <= 1'b0;
			fwd1_e2         <= 1'b0;
			fwd1_e3         <= 1'b0;
			fwd2_e0         <= 1'b0;
			fwd2_e1         <= 1'b0;
			fwd2_e2         <= 1'b0;
			fwd2_e3         <= 1'b0;
			alu_op_e        <= A_ADD;
			alu_b_imm_e     <= 32'd0;
			alu_b_sel_imm_e <= 1'b0;
			is_alu_e        <= 1'b0;
			w_rd            <= 5'd0;
			w_val           <= 32'd0;
		end else begin
			if (i_en) begin
				pc_d  <= pc_f;
				pc_d4 <= pc_f_4;
			end
			if (d_adv) begin
				pc_e            <= pc_d;
				pc_e4           <= pc_d4;
				rd_e            <= i_rdata[11:7];
				f3_e            <= d_f3;
				rd_nz_e         <= i_rdata[11:7] != 5'd0;
				is_auipc_e      <= d_is_auipc;
				is_jal_e        <= d_is_jal;
				is_jalr_e       <= d_is_jalr;
				is_br_e         <= d_is_br;
				is_ld_e         <= d_is_ld;
				is_st_e         <= d_is_st;
				is_m_e          <= d_is_m;
				is_mret_e       <= d_is_mret;
				is_wfi_e        <= d_is_wfi;
				is_fast_e       <= d_is_fast;
				br_sel_j_e      <= d_is_jal || d_is_jalr;
				br_sel_eq_e     <= d_is_br && !d_f3[2];
				br_sel_lt_e     <= d_is_br &&  d_f3[2] && !d_f3[1];
				br_sel_ltu_e    <= d_is_br &&  d_f3[2] &&  d_f3[1];
				legal_ab_e      <= d_leg_ab;
				legal_cs_e      <= d_leg_cs;
				is_mem_e        <= d_is_mem;
				has_rd_e        <= d_has_rd;
`ifdef SYNTH_KINTEX_ULTRASCALE
				legal_ab_lo_e   <= ku_leg_ab_lo;
				legal_ab_hi_e   <= ku_leg_ab_hi;
				has_rd_ab_e     <= ku_rd_ab;
				has_rd_c_e      <= ku_leg_c;
				legal_c_imm_sh_e  <= ku_c_imm_sh;
				legal_c_imm_oth_e <= ku_c_imm_ot;
				legal_c_op_e      <= ku_c_op;
				legal_s_lo_e      <= ku_sys_lo20;
				legal_s_hi_e      <= ku_sys_hi12;
				rs1_w_hit_e       <= w_wen && (w_rd == d_ra);
				rs2_w_hit_e       <= w_wen && (w_rd == d_rb);
				w_val_d_e         <= w_val;
`endif
				pc_out_e        <= pc_d[31:17] != 15'd0;
				ea_b_e          <= d_ea_b;
				pc_imm_b_e      <= d_pc_imm_b;
				rs1_e           <= d_rs1;
				rs2_e           <= d_rs2;
`ifdef SYNTH_KINTEX_ULTRASCALE
				/* Precompute FF-only fwd enables/targets so imem_reg -> fwd*_e* is 2 LUTs without d_ra!=0. */
				/* verilator lint_off WIDTH */
				begin : b_ku_fwd
					reg ku_fwd1_en_nz, ku_fwd2_en_nz;
					reg [4:0] ku_fwd1_tgt, ku_fwd2_tgt;
					ku_fwd1_en_nz = e_vld ? (has_rd && (rd != 5'd0)) : (w_wen && (w_rd != 5'd0));
					ku_fwd1_tgt   = e_vld ? rd : w_rd;
					ku_fwd2_en_nz = ku_fwd1_en_nz;
					ku_fwd2_tgt   = ku_fwd1_tgt;
					fwd1_e0 <= ku_fwd1_en_nz && (d_ra == ku_fwd1_tgt);
					fwd1_e1 <= ku_fwd1_en_nz && (d_ra == ku_fwd1_tgt);
					fwd1_e2 <= ku_fwd1_en_nz && (d_ra == ku_fwd1_tgt);
					fwd1_e3 <= ku_fwd1_en_nz && (d_ra == ku_fwd1_tgt);
					fwd2_e0 <= ku_fwd2_en_nz && (d_rb == ku_fwd2_tgt);
					fwd2_e1 <= ku_fwd2_en_nz && (d_rb == ku_fwd2_tgt);
					fwd2_e2 <= ku_fwd2_en_nz && (d_rb == ku_fwd2_tgt);
					fwd2_e3 <= ku_fwd2_en_nz && (d_rb == ku_fwd2_tgt);
				end
				/* verilator lint_on WIDTH */
`else
				/* What W will hold while this instruction is in E (e_vld avoids e_done on D). */
				fwd1_e0         <= d_ra != 5'd0 && (e_vld ? (has_rd && rd == d_ra) : (w_wen && w_rd == d_ra));
				fwd1_e1         <= d_ra != 5'd0 && (e_vld ? (has_rd && rd == d_ra) : (w_wen && w_rd == d_ra));
				fwd1_e2         <= d_ra != 5'd0 && (e_vld ? (has_rd && rd == d_ra) : (w_wen && w_rd == d_ra));
				fwd1_e3         <= d_ra != 5'd0 && (e_vld ? (has_rd && rd == d_ra) : (w_wen && w_rd == d_ra));
				fwd2_e0         <= d_rb != 5'd0 && (e_vld ? (has_rd && rd == d_rb) : (w_wen && w_rd == d_rb));
				fwd2_e1         <= d_rb != 5'd0 && (e_vld ? (has_rd && rd == d_rb) : (w_wen && w_rd == d_rb));
				fwd2_e2         <= d_rb != 5'd0 && (e_vld ? (has_rd && rd == d_rb) : (w_wen && w_rd == d_rb));
				fwd2_e3         <= d_rb != 5'd0 && (e_vld ? (has_rd && rd == d_rb) : (w_wen && w_rd == d_rb));
`endif
				alu_op_e        <= d_alu_op;
				alu_b_imm_e     <= d_alu_b_imm;
				alu_b_sel_imm_e <= d_alu_b_sel_imm;
				is_alu_e        <= d_is_alu;
			end
			if (alu_s2_r) begin
				w_rd  <= rd;
				w_val <= alu_y_r;
			end else if (e_done) begin
				w_rd  <= rd;
				w_val <= other_wb;
			end
		end
	end

	assign curr_pc = faulted ? fault_pc : (e_vld ? pc_e : pc_f);
	assign curr_mcause = mcause_q;
	assign curr_mepc = mepc;
	assign curr_in_irq = in_irq;
	assign curr_faulted = faulted;

	wire unused_ok = &{1'b0, md_busy, alu_eq, alu_lt, alu_ltu, br_y, pc_imm_co, ea_co,
		pc_f_co, target, pc_imm_lo, is_auipc_e};
endmodule

`default_nettype wire
`endif
