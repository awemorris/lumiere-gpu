/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_alu: XLS-generated Base RTL (Stage 2, Verilog-2005, arith-lint = 0).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_alu(
  input wire clk,
  input wire rst_n,
  input wire [4:0] op,
  input wire [31:0] a,
  input wire [31:0] b,
  input wire [31:0] c,
  output wire [31:0] out
);
  wire [32:0] ffi_shra_172;
  wire [31:0] ffi_add_28;
  wire [31:0] ffi_sub_30;

  // ===== Pipe stage 0:
  wire [4:0] p0_ATG_ALU_SRL_comb;
  wire [4:0] p0_ATG_ALU_SRA_comb;
  wire [4:0] p0_ATG_ALU_MOVI_comb;
  wire [4:0] p0_ATG_ALU_SEL_comb;
  wire [4:0] p0_ATG_ALU_XNOR_comb;
  wire [4:0] p0_ATG_ALU_ORN_comb;
  wire [4:0] p0_ATG_ALU_ANDN_comb;
  wire [4:0] p0_ATG_ALU_MAXU_comb;
  wire [4:0] p0_ATG_ALU_MINU_comb;
  wire [4:0] p0_ATG_ALU_MAX_comb;
  wire [4:0] p0_ATG_ALU_MIN_comb;
  wire [4:0] p0_ATG_ALU_AND_comb;
  wire [4:0] p0_ATG_ALU_OR_comb;
  wire p0_eq_469_comb;
  wire [4:0] p0_ATG_ALU_XOR_comb;
  wire [4:0] p0_ATG_ALU_SLTU_comb;
  wire [4:0] p0_ATG_ALU_SLT_comb;
  wire [4:0] p0_ATG_ALU_SLL_comb;
  wire [4:0] p0_ATG_ALU_SUB_comb;
  wire [4:0] p0_ATG_ALU_ADD_comb;
  wire p0_eq_470_comb;
  wire [31:0] p0_bit_slice_516_comb;
  wire p0_slt_517_comb;
  wire p0_ult_518_comb;
  wire [31:0] p0_xor_522_comb;
  wire [31:0] p0_and_523_comb;
  wire [17:0] p0_concat_525_comb;
  wire [31:0] p0_one_hot_sel_542_comb;
  wire [4:0] p0_shamt_comb;
  assign p0_ATG_ALU_SRL_comb = 5'h06;
  assign p0_ATG_ALU_SRA_comb = 5'h07;
  assign p0_ATG_ALU_MOVI_comb = 5'h12;
  assign p0_ATG_ALU_SEL_comb = 5'h11;
  assign p0_ATG_ALU_XNOR_comb = 5'h10;
  assign p0_ATG_ALU_ORN_comb = 5'h0f;
  assign p0_ATG_ALU_ANDN_comb = 5'h0e;
  assign p0_ATG_ALU_MAXU_comb = 5'h0d;
  assign p0_ATG_ALU_MINU_comb = 5'h0c;
  assign p0_ATG_ALU_MAX_comb = 5'h0b;
  assign p0_ATG_ALU_MIN_comb = 5'h0a;
  assign p0_ATG_ALU_AND_comb = 5'h09;
  assign p0_ATG_ALU_OR_comb = 5'h08;
  assign p0_eq_469_comb = op == p0_ATG_ALU_SRL_comb;
  assign p0_ATG_ALU_XOR_comb = 5'h05;
  assign p0_ATG_ALU_SLTU_comb = 5'h04;
  assign p0_ATG_ALU_SLT_comb = 5'h03;
  assign p0_ATG_ALU_SLL_comb = 5'h02;
  assign p0_ATG_ALU_SUB_comb = 5'h01;
  assign p0_ATG_ALU_ADD_comb = 5'h00;
  assign p0_eq_470_comb = op == p0_ATG_ALU_SLL_comb;
  assign p0_bit_slice_516_comb = ffi_shra_172[31:0];
  assign p0_slt_517_comb = $signed(a) < $signed(b);
  assign p0_ult_518_comb = a < b;
  assign p0_xor_522_comb = a ^ b;
  assign p0_and_523_comb = a & b;
  assign p0_concat_525_comb = {op == p0_ATG_ALU_MOVI_comb, op == p0_ATG_ALU_SEL_comb, op == p0_ATG_ALU_XNOR_comb, op == p0_ATG_ALU_ORN_comb, op == p0_ATG_ALU_ANDN_comb, op == p0_ATG_ALU_MAXU_comb, op == p0_ATG_ALU_MINU_comb, op == p0_ATG_ALU_MAX_comb, op == p0_ATG_ALU_MIN_comb, op == p0_ATG_ALU_AND_comb, op == p0_ATG_ALU_OR_comb, p0_eq_469_comb | op == p0_ATG_ALU_SRA_comb, op == p0_ATG_ALU_XOR_comb, op == p0_ATG_ALU_SLTU_comb, op == p0_ATG_ALU_SLT_comb, p0_eq_470_comb, op == p0_ATG_ALU_SUB_comb, op == p0_ATG_ALU_ADD_comb};
  assign p0_one_hot_sel_542_comb = ffi_add_28 & {32{p0_concat_525_comb[0]}} | ffi_sub_30 & {32{p0_concat_525_comb[1]}} | {p0_bit_slice_516_comb[0], p0_bit_slice_516_comb[1], p0_bit_slice_516_comb[2], p0_bit_slice_516_comb[3], p0_bit_slice_516_comb[4], p0_bit_slice_516_comb[5], p0_bit_slice_516_comb[6], p0_bit_slice_516_comb[7], p0_bit_slice_516_comb[8], p0_bit_slice_516_comb[9], p0_bit_slice_516_comb[10], p0_bit_slice_516_comb[11], p0_bit_slice_516_comb[12], p0_bit_slice_516_comb[13], p0_bit_slice_516_comb[14], p0_bit_slice_516_comb[15], p0_bit_slice_516_comb[16], p0_bit_slice_516_comb[17], p0_bit_slice_516_comb[18], p0_bit_slice_516_comb[19], p0_bit_slice_516_comb[20], p0_bit_slice_516_comb[21], p0_bit_slice_516_comb[22], p0_bit_slice_516_comb[23], p0_bit_slice_516_comb[24], p0_bit_slice_516_comb[25], p0_bit_slice_516_comb[26], p0_bit_slice_516_comb[27], p0_bit_slice_516_comb[28], p0_bit_slice_516_comb[29], p0_bit_slice_516_comb[30], p0_bit_slice_516_comb[31]} & {32{p0_concat_525_comb[2]}} | {32{p0_slt_517_comb}} & {32{p0_concat_525_comb[3]}} | {32{p0_ult_518_comb}} & {32{p0_concat_525_comb[4]}} | p0_xor_522_comb & {32{p0_concat_525_comb[5]}} | p0_bit_slice_516_comb & {32{p0_concat_525_comb[6]}} | (a | b) & {32{p0_concat_525_comb[7]}} | p0_and_523_comb & {32{p0_concat_525_comb[8]}} | (p0_slt_517_comb ? a : b) & {32{p0_concat_525_comb[9]}} | ($signed(a) > $signed(b) ? a : b) & {32{p0_concat_525_comb[10]}} | (p0_ult_518_comb ? a : b) & {32{p0_concat_525_comb[11]}} | (a > b ? a : b) & {32{p0_concat_525_comb[12]}} | ~(~a | b) & {32{p0_concat_525_comb[13]}} | ~(~a & b) & {32{p0_concat_525_comb[14]}} | ~p0_xor_522_comb & {32{p0_concat_525_comb[15]}} | (p0_and_523_comb | ~(a | ~c)) & {32{p0_concat_525_comb[16]}} | b & {32{p0_concat_525_comb[17]}};
  assign p0_shamt_comb = b[4:0];

  // Registers for pipe stage 0:
  reg [31:0] out__output_flop;
  always @ (posedge clk) begin
    out__output_flop <= p0_one_hot_sel_542_comb;
  end

  // ===== Instantiations
  am_shift #(.W(33), .SW(5), .DIR(1)) __am_shra_33_5_ffi_shra_172_inst (.a({~(p0_eq_469_comb | p0_eq_470_comb | ~a[31]), p0_eq_470_comb ? {a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], a[8], a[9], a[10], a[11], a[12], a[13], a[14], a[15], a[16], a[17], a[18], a[19], a[20], a[21], a[22], a[23], a[24], a[25], a[26], a[27], a[28], a[29], a[30], a[31]} : a}), .amt(p0_shamt_comb), .left(1'b0), .arith(1'b1), .y(ffi_shra_172));
  am_add #(.W(32)) __am_add_32_ffi_add_28_inst (.a(a), .b(b), .ci(1'b0), .s(ffi_add_28), .co());
  am_sub #(.W(32)) __am_sub_32_ffi_sub_30_inst (.a(a), .b(b), .bi(1'b0), .d(ffi_sub_30), .bo());
  assign out = out__output_flop;
endmodule
`default_nettype wire
