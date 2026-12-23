/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_floor: XLS-generated Base RTL (Stage 2, Verilog-2005, arith-lint = 0).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_floor(
  input wire [31:0] a,
  output wire [31:0] out
);
  function automatic [7:0] priority_sel_8b_2way (input reg [1:0] sel, input reg [7:0] case0, input reg [7:0] case1, input reg [7:0] default_value);
    begin
      casez (sel)
        2'b?1: begin
          priority_sel_8b_2way = case0;
        end
        2'b10: begin
          priority_sel_8b_2way = case1;
        end
        2'b00: begin
          priority_sel_8b_2way = default_value;
        end
        default: begin
          // Propagate X
          priority_sel_8b_2way = 8'dx;
        end
      endcase
    end
  endfunction
  function automatic priority_sel_1b_2way (input reg [1:0] sel, input reg case0, input reg case1, input reg default_value);
    begin
      casez (sel)
        2'b?1: begin
          priority_sel_1b_2way = case0;
        end
        2'b10: begin
          priority_sel_1b_2way = case1;
        end
        2'b00: begin
          priority_sel_1b_2way = default_value;
        end
        default: begin
          // Propagate X
          priority_sel_1b_2way = 1'dx;
        end
      endcase
    end
  endfunction
  wire [7:0] exp;
  wire [22:0] fractional_mask__2;
  wire [23:0] fraction_up__2;
  wire [7:0] ffi_add_1137;
  wire [7:0] f_bexp__2;
  wire eq_1425;
  wire and_reduce_1430;
  wire f_sign__1;
  wire [7:0] EXPR_MASK;
  wire ne_1435;
  wire [22:0] fraction_integral__2;
  wire [22:0] fraction_integral__4;
  wire eq_1441;
  wire f_fraction__1;
  wire ult_1450;
  wire and_1454;
  wire [22:0] sel_1455;
  wire f_sign__2;
  wire [7:0] f_bexp__1;
  wire f_fraction__2__22_to_23;
  wire [21:0] f_fraction__2__0_to_22;

  assign f_bexp__2 = a[30:23];
  assign eq_1425 = f_bexp__2 == 8'h00;
  assign and_reduce_1430 = &a[29:23];
  assign f_sign__1 = a[31];
  assign EXPR_MASK = 8'hff;
  assign ne_1435 = a[22:0] != 23'h00_0000;
  assign fraction_integral__2 = ~(~a[22:0] | fractional_mask__2);
  assign fraction_integral__4 = ~(~fraction_up__2[22:0] | fractional_mask__2);
  assign eq_1441 = f_bexp__2 == EXPR_MASK;
  assign f_fraction__1 = ~(~eq_1425 & ne_1435);
  assign ult_1450 = f_bexp__2 < 8'h96;
  assign and_1454 = eq_1441 & ne_1435;
  assign sel_1455 = ult_1450 ? (f_sign__1 ? fraction_integral__4 : fraction_integral__2) & {23{a[30] | and_reduce_1430}} : a[22:0];
  assign f_sign__2 = ~(and_1454 | ~f_sign__1);
  assign f_bexp__1 = priority_sel_8b_2way({eq_1425, eq_1441}, EXPR_MASK, 8'h00, ult_1450 ? (~(a[30] | and_reduce_1430) ? {1'h0, {7{f_sign__1}}} : ffi_add_1137) : f_bexp__2);
  assign f_fraction__2__22_to_23 = priority_sel_1b_2way({eq_1425 | eq_1441 & f_fraction__1, and_1454}, 1'h1, 1'h0, sel_1455[22]);
  assign f_fraction__2__0_to_22 = sel_1455[21:0] & {22{~(eq_1425 | eq_1441)}};
  // ===== Instantiations
  am_add #(.W(8)) __am_add_8_exp_inst (.a(f_bexp__2), .b(8'h81), .ci(1'b0), .s(exp), .co());
  am_shift #(.W(23), .SW(8), .DIR(1)) __am_shrl_23_8_fractional_mask__2_inst (.a(23'h7f_ffff), .amt(exp), .left(1'b0), .arith(1'b0), .y(fractional_mask__2));
  am_add #(.W(24)) __am_add_24_fraction_up__2_inst (.a({1'h0, a[22:0]}), .b({1'h0, fractional_mask__2}), .ci(1'b0), .s(fraction_up__2), .co());
  am_add #(.W(8)) __am_add_8_ffi_add_1137_inst (.a(f_bexp__2), .b({7'h00, f_sign__1 & fraction_up__2[23]}), .ci(1'b0), .s(ffi_add_1137), .co());
  assign out = {f_sign__2, f_bexp__1, f_fraction__2__22_to_23, f_fraction__2__0_to_22};
endmodule
`default_nettype wire
