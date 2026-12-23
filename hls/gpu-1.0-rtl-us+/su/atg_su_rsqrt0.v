/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_rsqrt0: XLS-generated Base RTL (Stage 2, Verilog-2005, arith-lint = 0).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_rsqrt0(
  input wire clk,
  input wire rst_n,
  input wire [31:0] a,
  output wire [31:0] out
);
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
  function automatic [1:0] priority_sel_2b_2way (input reg [1:0] sel, input reg [1:0] case0, input reg [1:0] case1, input reg [1:0] default_value);
    begin
      casez (sel)
        2'b?1: begin
          priority_sel_2b_2way = case0;
        end
        2'b10: begin
          priority_sel_2b_2way = case1;
        end
        2'b00: begin
          priority_sel_2b_2way = default_value;
        end
        default: begin
          // Propagate X
          priority_sel_2b_2way = 2'dx;
        end
      endcase
    end
  endfunction
  wire [47:0] fraction__6;
  wire [47:0] fraction__14;
  wire [25:0] ffi_add_52509;
  wire [8:0] full_result__1;
  wire [47:0] fraction__1;
  wire [9:0] ffi_add_51983;
  wire [9:0] exp__5;
  wire [9:0] exp__8;
  wire [9:0] ffi_add_51475;
  wire [9:0] ffi_add_51912;
  wire [26:0] ffi_sub_52503;
  wire [9:0] exp__2;
  wire [7:0] half_approx_bexp__2;
  wire [27:0] ffi_neg_51618;
  wire [8:0] ffi_add_51509;
  wire [8:0] ffi_add_51943;
  wire [7:0] shift;
  wire [8:0] ffi_add_51435;
  wire [8:0] ffi_add_51886;
  wire [22:0] rounded_frac__3;
  wire [27:0] ffi_shll_51593;
  wire [25:0] shifted_norm;
  wire [22:0] rounded_frac__1;
  wire [47:0] ffi_umul_51508;
  wire [9:0] exp__3;
  wire [22:0] rounded_frac__2;
  wire [24:0] ffi_neg_51601;
  wire [22:0] rounded_frac;
  wire [47:0] ffi_umul_51942;
  wire [9:0] exp__6;
  wire [47:0] ffi_umul_51433;
  wire [9:0] exp;
  wire [9:0] ffi_add_51542;
  wire [26:0] ffi_shrl_51602;
  wire [9:0] nprodase_bexp;

  // ===== Pipe stage 0:
  wire [7:0] p0_high_exp_comb;
  wire p0_overflow_detected_comb;
  wire p0_nc_comb;
  wire [7:0] p0_approx_bexp__1_comb;
  wire [7:0] p0_narrowed_result_comb;
  wire [7:0] p0_ONE_POINT_FIVE_bexpor_mask__1_comb;
  wire p0_eq_55334_comb;
  wire [22:0] p0_unrounded_frac__2_comb;
  wire p0_approx_sign__2_comb;
  wire [8:0] p0_concat_54781_comb;
  wire p0_eq_55666_comb;
  wire [8:0] p0_ONE_POINT_FIVE_bexp_extended__2_comb;
  wire [7:0] p0_result__5_comb;
  assign p0_high_exp_comb = 8'hff;
  assign p0_overflow_detected_comb = full_result__1[8];
  assign p0_nc_comb = ~p0_overflow_detected_comb;
  assign p0_approx_bexp__1_comb = ffi_sub_52503[25:18];
  assign p0_narrowed_result_comb = full_result__1[7:0];
  assign p0_ONE_POINT_FIVE_bexpor_mask__1_comb = {8{p0_nc_comb}};
  assign p0_eq_55334_comb = p0_approx_bexp__1_comb == 8'h00;
  assign p0_unrounded_frac__2_comb = shifted_norm[24:2];
  assign p0_approx_sign__2_comb = ffi_sub_52503[26];
  assign p0_concat_54781_comb = {1'h0, p0_approx_bexp__1_comb};
  assign p0_eq_55666_comb = ffi_sub_52503[17:0] == 18'h0_0000;
  assign p0_ONE_POINT_FIVE_bexp_extended__2_comb = 9'h07f;
  assign p0_result__5_comb = p0_narrowed_result_comb ^ p0_ONE_POINT_FIVE_bexpor_mask__1_comb;

  // Registers for pipe stage 0:
  reg [31:0] a__input_flop;
  reg p0_eq_51427;
  reg [47:0] p0_ffi_umul_51433;
  reg [9:0] p0_exp;
  reg [9:0] p1_exp__2;
  reg [9:0] p4_exp__5;
  reg [9:0] p4_ffi_add_51542;
  reg [26:0] p6_ffi_shrl_51602;
  reg [22:0] p8_unrounded_frac__2;
  reg [9:0] p8_nprodase_bexp;
  reg [9:0] p11_exp__8;
  reg [7:0] p0_approx_bexp__1;
  reg p0_approx_sign__2;
  reg [8:0] p0_concat_52584;
  reg p0_eq_52588;
  always @ (posedge clk) begin
    a__input_flop <= a;
    p0_eq_51427 <= p0_eq_55334_comb;
    p0_ffi_umul_51433 <= ffi_umul_51433;
    p0_exp <= exp;
    p1_exp__2 <= exp__2;
    p4_exp__5 <= exp__5;
    p4_ffi_add_51542 <= ffi_add_51542;
    p6_ffi_shrl_51602 <= ffi_shrl_51602;
    p8_unrounded_frac__2 <= p0_unrounded_frac__2_comb;
    p8_nprodase_bexp <= nprodase_bexp;
    p11_exp__8 <= exp__8;
    p0_approx_bexp__1 <= p0_approx_bexp__1_comb;
    p0_approx_sign__2 <= p0_approx_sign__2_comb;
    p0_concat_52584 <= p0_concat_54781_comb;
    p0_eq_52588 <= p0_eq_55666_comb;
  end

  // ===== Pipe stage 1:
  wire p1_not_54451_comb;
  wire [47:0] p1_fraction_comb;
  wire p1_fraction__5_comb;
  wire p1_fraction__4_comb;
  wire [44:0] p1_fraction__7_comb;
  wire [46:0] p1_fraction__3_comb;
  wire [46:0] p1_sig_comb;
  wire [7:0] p1_x_bexp__2_comb;
  wire p1_lsb_comb;
  wire p1_sticky_comb;
  wire p1_x_sign__1_comb;
  wire p1_eq_55309_comb;
  wire [22:0] p1_unrounded_frac_comb;
  wire p1_guard_comb;
  wire p1_or_55364_comb;
  wire p1_eq_55366_comb;
  wire p1_x__1_fraction__4_comb;
  wire [23:0] p1_approx_fraction__4_comb;
  wire p1_eq_55673_comb;
  wire [9:0] p1_exp__1_comb;
  wire [9:0] p1_fraction_shift__1_comb;
  wire [23:0] p1_x__1_fraction__2_comb;
  assign p1_not_54451_comb = ~p0_eq_51427;
  assign p1_fraction_comb = p0_ffi_umul_51433 & {48{p1_not_54451_comb}};
  assign p1_fraction__5_comb = fraction__1[1];
  assign p1_fraction__4_comb = fraction__1[0] | p1_fraction_comb[0];
  assign p1_fraction__7_comb = fraction__1[46:2];
  assign p1_fraction__3_comb = {fraction__1[46:1], p1_fraction__4_comb};
  assign p1_sig_comb = $signed(exp__2) <= $signed(10'h000) ? {1'h0, p1_fraction__7_comb, p1_fraction__5_comb | fraction__1[0] | p1_fraction_comb[0]} : p1_fraction__3_comb;
  assign p1_x_bexp__2_comb = a__input_flop[30:23];
  assign p1_lsb_comb = p1_sig_comb[23];
  assign p1_sticky_comb = |p1_sig_comb[21:0];
  assign p1_x_sign__1_comb = a__input_flop[31];
  assign p1_eq_55309_comb = p1_x_bexp__2_comb == 8'h00;
  assign p1_unrounded_frac_comb = p1_sig_comb[45:23];
  assign p1_guard_comb = p1_sig_comb[22];
  assign p1_or_55364_comb = p1_lsb_comb | p1_sticky_comb;
  assign p1_eq_55366_comb = p1_x_bexp__2_comb == p0_high_exp_comb;
  assign p1_x__1_fraction__4_comb = a__input_flop[22:0] == 23'h00_0000;
  assign p1_approx_fraction__4_comb = {1'h1, ffi_sub_52503[17:0], ~a__input_flop[5:1]};
  assign p1_eq_55673_comb = a__input_flop[5:1] == 5'h1f;
  assign p1_exp__1_comb = p0_exp & {10{p1_not_54451_comb}};
  assign p1_fraction_shift__1_comb = {9'h000, p1_fraction_comb[47]};
  assign p1_x__1_fraction__2_comb = {1'h1, a__input_flop[22:0]};

  // Registers for pipe stage 1:
  reg p0_x_sign__1;
  reg p0_eq_51414;
  reg p1_eq_51427;
  reg [22:0] p1_unrounded_frac;
  reg p1_guard;
  reg p1_or_51464;
  reg p0_eq_51465;
  reg p1_not_51544;
  reg p0_x__1_fraction__4;
  reg [7:0] p1_approx_bexp__1;
  reg p1_approx_sign__2;
  reg [23:0] p0_approx_fraction__4;
  reg [8:0] p1_concat_52584;
  reg p1_eq_52588;
  reg p0_eq_52620;
  always @ (posedge clk) begin
    p0_x_sign__1 <= p1_x_sign__1_comb;
    p0_eq_51414 <= p1_eq_55309_comb;
    p1_eq_51427 <= p0_eq_51427;
    p1_unrounded_frac <= p1_unrounded_frac_comb;
    p1_guard <= p1_guard_comb;
    p1_or_51464 <= p1_or_55364_comb;
    p0_eq_51465 <= p1_eq_55366_comb;
    p1_not_51544 <= p1_not_54451_comb;
    p0_x__1_fraction__4 <= p1_x__1_fraction__4_comb;
    p1_approx_bexp__1 <= p0_approx_bexp__1;
    p1_approx_sign__2 <= p0_approx_sign__2;
    p0_approx_fraction__4 <= p1_approx_fraction__4_comb;
    p1_concat_52584 <= p0_concat_52584;
    p1_eq_52588 <= p0_eq_52588;
    p0_eq_52620 <= p1_eq_55673_comb;
  end

  // ===== Pipe stage 2:
  wire p2_rounding_carry__1_comb;
  wire [9:0] p2_bexp_comb;
  wire p2_sle_54731_comb;
  wire p2_is_overflow_comb;
  wire p2_do_round_up_comb;
  wire [7:0] p2_result_exp__3_comb;
  assign p2_rounding_carry__1_comb = (&p1_unrounded_frac) & p1_guard;
  assign p2_bexp_comb = p2_rounding_carry__1_comb ? ffi_add_51475 : p1_exp__2;
  assign p2_sle_54731_comb = $signed(p2_bexp_comb) <= $signed(10'h000);
  assign p2_is_overflow_comb = $signed(p2_bexp_comb) >= $signed(10'h0ff);
  assign p2_do_round_up_comb = p1_guard & p1_or_51464;
  assign p2_result_exp__3_comb = (p2_is_overflow_comb ? p0_high_exp_comb : p2_bexp_comb[7:0]) & {8{~(p1_eq_51427 | p2_sle_54731_comb)}};

  // Registers for pipe stage 2:
  reg p1_x_sign__1;
  reg p1_eq_51414;
  reg p2_eq_51427;
  reg p1_eq_51465;
  reg p1_x__1_fraction__4;
  reg [7:0] p2_result_exp__3;
  reg [7:0] p2_approx_bexp__1;
  reg p2_approx_sign__2;
  reg [23:0] p1_approx_fraction__4;
  reg [8:0] p2_concat_52584;
  reg p1_eq_52620;
  always @ (posedge clk) begin
    p1_x_sign__1 <= p0_x_sign__1;
    p1_eq_51414 <= p0_eq_51414;
    p2_eq_51427 <= p1_eq_51427;
    p1_eq_51465 <= p0_eq_51465;
    p1_x__1_fraction__4 <= p0_x__1_fraction__4;
    p2_result_exp__3 <= p2_result_exp__3_comb;
    p2_approx_bexp__1 <= p1_approx_bexp__1;
    p2_approx_sign__2 <= p1_approx_sign__2;
    p1_approx_fraction__4 <= p0_approx_fraction__4;
    p2_concat_52584 <= p1_concat_52584;
    p1_eq_52620 <= p0_eq_52620;
  end

  // ===== Pipe stage 3:
  wire p3_eq_54660_comb;
  wire p3_eq_54685_comb;
  wire p3_and_54729_comb;
  wire p3_and_55027_comb;
  wire p3_not_55180_comb;
  wire p3_and_55370_comb;
  wire p3_nor_55386_comb;
  wire p3_nor_55422_comb;
  wire p3_nor_55563_comb;
  wire [22:0] p3_result_fraction__1_comb;
  wire p3_and_55691_comb;
  assign p3_eq_54660_comb = p2_approx_bexp__1 == 8'h01;
  assign p3_eq_54685_comb = p1_approx_bexp__1 == p0_high_exp_comb;
  assign p3_and_54729_comb = p3_eq_54685_comb & p1_eq_52588 & p1_eq_52620;
  assign p3_and_55027_comb = p1_eq_52588 & p1_eq_52620;
  assign p3_not_55180_comb = ~p1_eq_51465;
  assign p3_and_55370_comb = p1_eq_51465 & p1_x__1_fraction__4;
  assign p3_nor_55386_comb = ~(~p3_eq_54685_comb | p3_and_55027_comb);
  assign p3_nor_55422_comb = ~(p1_not_51544 | p3_and_55027_comb);
  assign p3_nor_55563_comb = ~(p3_not_55180_comb | p1_x__1_fraction__4);
  assign p3_result_fraction__1_comb = rounded_frac__1 & {23{~(p3_and_54729_comb | p1_eq_51427 | p2_sle_54731_comb | p2_is_overflow_comb)}};
  assign p3_and_55691_comb = p1_eq_51427 & p1_eq_52588 & p1_eq_52620;

  // Registers for pipe stage 3:
  reg p2_x_sign__1;
  reg p2_eq_51414;
  reg p3_eq_51427;
  reg p2_and_51472;
  reg p2_nor_51483;
  reg p3_eq_51503;
  reg p2_nor_51548;
  reg p2_not_52122;
  reg p2_nor_52140;
  reg [22:0] p2_result_fraction__1;
  reg p3_approx_sign__2;
  reg [23:0] p2_approx_fraction__4;
  reg [8:0] p3_concat_52584;
  reg p2_and_52621;
  reg p2_and_52622;
  always @ (posedge clk) begin
    p2_x_sign__1 <= p1_x_sign__1;
    p2_eq_51414 <= p1_eq_51414;
    p3_eq_51427 <= p2_eq_51427;
    p2_and_51472 <= p3_and_55370_comb;
    p2_nor_51483 <= p3_nor_55386_comb;
    p3_eq_51503 <= p3_eq_54660_comb;
    p2_nor_51548 <= p3_nor_55422_comb;
    p2_not_52122 <= p3_not_55180_comb;
    p2_nor_52140 <= p3_nor_55563_comb;
    p2_result_fraction__1 <= p3_result_fraction__1_comb;
    p3_approx_sign__2 <= p2_approx_sign__2;
    p2_approx_fraction__4 <= p1_approx_fraction__4;
    p3_concat_52584 <= p2_concat_52584;
    p2_and_52621 <= p3_and_54729_comb;
    p2_and_52622 <= p3_and_55691_comb;
  end

  // ===== Pipe stage 4:
  wire [22:0] p4_nan_fraction_comb;
  wire p4_is_result_nan_comb;
  wire [7:0] p4_result_exp__2_comb;
  wire [22:0] p4_result_fraction__2_comb;
  wire p4_eq_54621_comb;
  wire p4_eq_54622_comb;
  wire p4_eq_54659_comb;
  wire p4_has_0_arg__1_comb;
  wire p4_has_inf_arg__1_comb;
  wire p4_result_sign_comb;
  wire p4_is_result_nan__1_comb;
  wire p4_result_sign__1_comb;
  wire p4_nor_54931_comb;
  wire p4_result_sign__2_comb;
  wire p4_result_sign__3_comb;
  wire [47:0] p4_fraction__2_comb;
  wire [9:0] p4_exp__4_comb;
  wire [23:0] p4_x__1_fraction__3_comb;
  assign p4_nan_fraction_comb = 23'h40_0000;
  assign p4_is_result_nan_comb = p2_nor_52140 | p2_nor_51483;
  assign p4_result_exp__2_comb = p4_is_result_nan_comb | p2_and_52621 ? p0_high_exp_comb : p2_result_exp__3;
  assign p4_result_fraction__2_comb = p4_is_result_nan_comb ? p4_nan_fraction_comb : p2_result_fraction__1;
  assign p4_eq_54621_comb = p4_result_exp__2_comb == p0_high_exp_comb;
  assign p4_eq_54622_comb = p4_result_fraction__2_comb == 23'h00_0000;
  assign p4_eq_54659_comb = p4_result_exp__2_comb == 8'h00;
  assign p4_has_0_arg__1_comb = p4_eq_54659_comb | p3_eq_54660_comb;
  assign p4_has_inf_arg__1_comb = p4_eq_54621_comb & p4_eq_54622_comb | p2_and_52622;
  assign p4_result_sign_comb = p2_x_sign__1 ^ p2_approx_sign__2;
  assign p4_is_result_nan__1_comb = ~(~p4_eq_54621_comb | p4_eq_54622_comb) | p2_nor_51548 | p4_has_0_arg__1_comb & p4_has_inf_arg__1_comb;
  assign p4_result_sign__1_comb = ~p4_is_result_nan_comb & p4_result_sign_comb;
  assign p4_nor_54931_comb = ~(p4_eq_54659_comb | p3_eq_54660_comb);
  assign p4_result_sign__2_comb = p4_result_sign__1_comb ^ p2_approx_sign__2;
  assign p4_result_sign__3_comb = ~p4_is_result_nan__1_comb & p4_result_sign__2_comb;
  assign p4_fraction__2_comb = ffi_umul_51508 & {48{p4_nor_54931_comb}};
  assign p4_exp__4_comb = exp__3 & {10{p4_nor_54931_comb}};
  assign p4_x__1_fraction__3_comb = {1'h1, p4_result_fraction__2_comb};

  // Registers for pipe stage 4:
  reg p3_x_sign__1;
  reg p3_eq_51414;
  reg p4_eq_51427;
  reg p3_and_51472;
  reg p3_nor_51483;
  reg p3_eq_51502;
  reg p4_eq_51503;
  reg p3_has_0_arg__1;
  reg p3_has_inf_arg__1;
  reg p3_is_result_nan__1;
  reg p3_result_sign__3;
  reg p3_not_52122;
  reg p3_nor_52140;
  reg [47:0] p3_fraction__2;
  reg [9:0] p3_exp__4;
  reg p4_approx_sign__2;
  reg [23:0] p3_approx_fraction__4;
  reg [8:0] p4_concat_52584;
  reg p3_and_52621;
  always @ (posedge clk) begin
    p3_x_sign__1 <= p2_x_sign__1;
    p3_eq_51414 <= p2_eq_51414;
    p4_eq_51427 <= p3_eq_51427;
    p3_and_51472 <= p2_and_51472;
    p3_nor_51483 <= p2_nor_51483;
    p3_eq_51502 <= p4_eq_54659_comb;
    p4_eq_51503 <= p3_eq_51503;
    p3_has_0_arg__1 <= p4_has_0_arg__1_comb;
    p3_has_inf_arg__1 <= p4_has_inf_arg__1_comb;
    p3_is_result_nan__1 <= p4_is_result_nan__1_comb;
    p3_result_sign__3 <= p4_result_sign__3_comb;
    p3_not_52122 <= p2_not_52122;
    p3_nor_52140 <= p2_nor_52140;
    p3_fraction__2 <= p4_fraction__2_comb;
    p3_exp__4 <= p4_exp__4_comb;
    p4_approx_sign__2 <= p3_approx_sign__2;
    p3_approx_fraction__4 <= p2_approx_fraction__4;
    p4_concat_52584 <= p3_concat_52584;
    p3_and_52621 <= p2_and_52621;
  end

  // ===== Pipe stage 5:
  wire p5_fraction__8_comb;
  wire p5_fraction__9_comb;
  wire [44:0] p5_fraction__10_comb;
  wire [46:0] p5_fraction__11_comb;
  wire [46:0] p5_sig__1_comb;
  wire p5_lsb__1_comb;
  wire p5_sticky__1_comb;
  wire [22:0] p5_unrounded_frac__1_comb;
  wire p5_guard__1_comb;
  wire p5_do_round_up__1_comb;
  wire p5_rounding_carry__2_comb;
  wire [9:0] p5_fraction_shift__2_comb;
  assign p5_fraction__8_comb = fraction__6[1];
  assign p5_fraction__9_comb = fraction__6[0] | p3_fraction__2[0];
  assign p5_fraction__10_comb = fraction__6[46:2];
  assign p5_fraction__11_comb = {fraction__6[46:1], p5_fraction__9_comb};
  assign p5_sig__1_comb = $signed(exp__5) <= $signed(10'h000) ? {1'h0, p5_fraction__10_comb, p5_fraction__8_comb | fraction__6[0] | p3_fraction__2[0]} : p5_fraction__11_comb;
  assign p5_lsb__1_comb = p5_sig__1_comb[23];
  assign p5_sticky__1_comb = |p5_sig__1_comb[21:0];
  assign p5_unrounded_frac__1_comb = p5_sig__1_comb[45:23];
  assign p5_guard__1_comb = p5_sig__1_comb[22];
  assign p5_do_round_up__1_comb = p5_guard__1_comb & (p5_lsb__1_comb | p5_sticky__1_comb);
  assign p5_rounding_carry__2_comb = (&p5_unrounded_frac__1_comb) & p5_guard__1_comb;
  assign p5_fraction_shift__2_comb = {9'h000, p3_fraction__2[47]};

  // Registers for pipe stage 5:
  reg p4_x_sign__1;
  reg p4_eq_51414;
  reg p5_eq_51427;
  reg p4_and_51472;
  reg p4_nor_51483;
  reg p4_eq_51502;
  reg p4_has_0_arg__1;
  reg [22:0] p4_unrounded_frac__1;
  reg p4_do_round_up__1;
  reg p4_rounding_carry__2;
  reg p4_has_inf_arg__1;
  reg p4_is_result_nan__1;
  reg p4_result_sign__3;
  reg p4_not_52122;
  reg p4_nor_52140;
  reg p5_approx_sign__2;
  reg [23:0] p4_approx_fraction__4;
  reg [8:0] p5_concat_52584;
  reg p4_and_52621;
  always @ (posedge clk) begin
    p4_x_sign__1 <= p3_x_sign__1;
    p4_eq_51414 <= p3_eq_51414;
    p5_eq_51427 <= p4_eq_51427;
    p4_and_51472 <= p3_and_51472;
    p4_nor_51483 <= p3_nor_51483;
    p4_eq_51502 <= p3_eq_51502;
    p4_has_0_arg__1 <= p3_has_0_arg__1;
    p4_unrounded_frac__1 <= p5_unrounded_frac__1_comb;
    p4_do_round_up__1 <= p5_do_round_up__1_comb;
    p4_rounding_carry__2 <= p5_rounding_carry__2_comb;
    p4_has_inf_arg__1 <= p3_has_inf_arg__1;
    p4_is_result_nan__1 <= p3_is_result_nan__1;
    p4_result_sign__3 <= p3_result_sign__3;
    p4_not_52122 <= p3_not_52122;
    p4_nor_52140 <= p3_nor_52140;
    p5_approx_sign__2 <= p4_approx_sign__2;
    p4_approx_fraction__4 <= p3_approx_fraction__4;
    p5_concat_52584 <= p4_concat_52584;
    p4_and_52621 <= p3_and_52621;
  end

  // ===== Pipe stage 6:
  wire [9:0] p6_bexp__1_comb;
  wire p6_sle_54706_comb;
  wire p6_is_overflow__1_comb;
  wire [7:0] p6_result_exp__1_comb;
  wire [7:0] p6_result_exp__4_comb;
  wire [22:0] p6_result_fraction__3_comb;
  assign p6_bexp__1_comb = p4_rounding_carry__2 ? p4_ffi_add_51542 : p4_exp__5;
  assign p6_sle_54706_comb = $signed(p6_bexp__1_comb) <= $signed(10'h000);
  assign p6_is_overflow__1_comb = $signed(p6_bexp__1_comb) >= $signed(10'h0ff);
  assign p6_result_exp__1_comb = (p6_is_overflow__1_comb ? p0_high_exp_comb : p6_bexp__1_comb[7:0]) & {8{~(p4_eq_51502 | p4_eq_51503 | p6_sle_54706_comb)}};
  assign p6_result_exp__4_comb = p4_is_result_nan__1 | p4_has_inf_arg__1 ? p0_high_exp_comb : p6_result_exp__1_comb;
  assign p6_result_fraction__3_comb = rounded_frac__2 & {23{~(p4_has_inf_arg__1 | p4_has_0_arg__1 | p6_sle_54706_comb | p6_is_overflow__1_comb)}};

  // Registers for pipe stage 6:
  reg p5_x_sign__1;
  reg p5_eq_51414;
  reg p6_eq_51427;
  reg p5_and_51472;
  reg p5_nor_51483;
  reg p5_is_result_nan__1;
  reg [7:0] p5_result_exp__4;
  reg p5_result_sign__3;
  reg p5_not_52122;
  reg p5_nor_52140;
  reg [22:0] p5_result_fraction__3;
  reg p6_approx_sign__2;
  reg [23:0] p5_approx_fraction__4;
  reg [8:0] p6_concat_52584;
  reg p5_and_52621;
  always @ (posedge clk) begin
    p5_x_sign__1 <= p4_x_sign__1;
    p5_eq_51414 <= p4_eq_51414;
    p6_eq_51427 <= p5_eq_51427;
    p5_and_51472 <= p4_and_51472;
    p5_nor_51483 <= p4_nor_51483;
    p5_is_result_nan__1 <= p4_is_result_nan__1;
    p5_result_exp__4 <= p6_result_exp__4_comb;
    p5_result_sign__3 <= p4_result_sign__3;
    p5_not_52122 <= p4_not_52122;
    p5_nor_52140 <= p4_nor_52140;
    p5_result_fraction__3 <= p6_result_fraction__3_comb;
    p6_approx_sign__2 <= p5_approx_sign__2;
    p5_approx_fraction__4 <= p4_approx_fraction__4;
    p6_concat_52584 <= p5_concat_52584;
    p5_and_52621 <= p4_and_52621;
  end

  // ===== Pipe stage 7:
  wire [22:0] p7_nprod_fraction_comb;
  wire [22:0] p7_ONE_POINT_FIVE_fraction__1_comb;
  wire [23:0] p7_sign_ext_54787_comb;
  wire [23:0] p7_fraction_y_comb;
  wire [7:0] p7_ONE_POINT_FIVE_bexp__2_comb;
  wire p7_not_55123_comb;
  wire [24:0] p7_wide_x__1_comb;
  wire [7:0] p7_nprod_bexpnot_comb;
  wire [23:0] p7_fraction_y__1_comb;
  wire [2:0] p7_ONE_POINT_FIVEddend_x__2_squeezed_const_lsb_bits_comb;
  wire [7:0] p7_ONE_POINT_FIVE_bexp__3_comb;
  wire p7_eq_55482_comb;
  wire p7_nprod_sign_comb;
  wire [24:0] p7_ONE_POINT_FIVEddend_x__2_squeezed_comb;
  wire [23:0] p7_nor_55608_comb;
  wire [8:0] p7_nprod_bexpnot_extended_comb;
  wire [26:0] p7_wide_y_shift_bits_comb;
  assign p7_nprod_fraction_comb = p0_overflow_detected_comb ? p5_result_fraction__3 : p4_nan_fraction_comb;
  assign p7_ONE_POINT_FIVE_fraction__1_comb = p0_overflow_detected_comb | p5_is_result_nan__1 ? p4_nan_fraction_comb : p5_result_fraction__3;
  assign p7_sign_ext_54787_comb = {24{p5_result_exp__4 != 8'h00}};
  assign p7_fraction_y_comb = {1'h1, p7_nprod_fraction_comb};
  assign p7_ONE_POINT_FIVE_bexp__2_comb = 8'h7f;
  assign p7_not_55123_comb = ~p5_result_sign__3;
  assign p7_wide_x__1_comb = {2'h1, p7_ONE_POINT_FIVE_fraction__1_comb};
  assign p7_nprod_bexpnot_comb = ~p5_result_exp__4;
  assign p7_fraction_y__1_comb = p7_fraction_y_comb & p7_sign_ext_54787_comb;
  assign p7_ONE_POINT_FIVEddend_x__2_squeezed_const_lsb_bits_comb = 3'h0;
  assign p7_ONE_POINT_FIVE_bexp__3_comb = p0_overflow_detected_comb ? p7_ONE_POINT_FIVE_bexp__2_comb : p5_result_exp__4;
  assign p7_eq_55482_comb = p7_ONE_POINT_FIVE_fraction__1_comb == 23'h00_0000;
  assign p7_nprod_sign_comb = p0_overflow_detected_comb & p7_not_55123_comb;
  assign p7_ONE_POINT_FIVEddend_x__2_squeezed_comb = p5_result_sign__3 ? p7_wide_x__1_comb : ffi_neg_51601;
  assign p7_nor_55608_comb = ~({1'h0, ~p7_nprod_fraction_comb} | ~p7_sign_ext_54787_comb | ffi_shll_51593[26:3]);
  assign p7_nprod_bexpnot_extended_comb = {1'h0, p7_nprod_bexpnot_comb};
  assign p7_wide_y_shift_bits_comb = {p7_fraction_y__1_comb, p7_ONE_POINT_FIVEddend_x__2_squeezed_const_lsb_bits_comb};

  // Registers for pipe stage 7:
  reg p6_x_sign__1;
  reg p6_eq_51414;
  reg p7_eq_51427;
  reg p6_and_51472;
  reg p6_nor_51483;
  reg [7:0] p6_ONE_POINT_FIVE_bexp__3;
  reg p6_eq_51889;
  reg p6_not_51890;
  reg p6_nprod_sign;
  reg p6_not_52122;
  reg p6_nor_52140;
  reg [24:0] p6_ONE_POINT_FIVEddend_x__2_squeezed;
  reg [23:0] p6_nor_52520;
  reg p7_approx_sign__2;
  reg [23:0] p6_approx_fraction__4;
  reg [8:0] p7_concat_52584;
  reg p6_and_52621;
  always @ (posedge clk) begin
    p6_x_sign__1 <= p5_x_sign__1;
    p6_eq_51414 <= p5_eq_51414;
    p7_eq_51427 <= p6_eq_51427;
    p6_and_51472 <= p5_and_51472;
    p6_nor_51483 <= p5_nor_51483;
    p6_ONE_POINT_FIVE_bexp__3 <= p7_ONE_POINT_FIVE_bexp__3_comb;
    p6_eq_51889 <= p7_eq_55482_comb;
    p6_not_51890 <= p7_not_55123_comb;
    p6_nprod_sign <= p7_nprod_sign_comb;
    p6_not_52122 <= p5_not_52122;
    p6_nor_52140 <= p5_nor_52140;
    p6_ONE_POINT_FIVEddend_x__2_squeezed <= p7_ONE_POINT_FIVEddend_x__2_squeezed_comb;
    p6_nor_52520 <= p7_nor_55608_comb;
    p7_approx_sign__2 <= p6_approx_sign__2;
    p6_approx_fraction__4 <= p5_approx_fraction__4;
    p7_concat_52584 <= p6_concat_52584;
    p6_and_52621 <= p5_and_52621;
  end

  // ===== Pipe stage 8:
  wire p8_sticky__2_comb;
  wire p8_fraction__20_comb;
  wire [27:0] p8_fraction__12_comb;
  wire [27:0] p8_ONE_POINT_FIVEbs_fraction__1_comb;
  wire p8_fraction_is_zero_comb;
  wire p8_bit_slice_54884_comb;
  wire p8_bit_slice_54887_comb;
  wire p8_bit_slice_54902_comb;
  wire p8_nor_55085_comb;
  wire p8_nor_55090_comb;
  wire p8_nor_55095_comb;
  wire p8_nor_55097_comb;
  wire p8_nor_55100_comb;
  wire p8_nor_55102_comb;
  wire p8_nor_55105_comb;
  wire p8_nor_55107_comb;
  wire p8_nor_55445_comb;
  wire p8_nor_55447_comb;
  wire p8_nor_55449_comb;
  wire p8_nor_55451_comb;
  wire p8_nor_55454_comb;
  wire p8_and_55456_comb;
  wire p8_nor_55458_comb;
  wire p8_and_55460_comb;
  wire p8_nor_55462_comb;
  wire p8_and_55464_comb;
  wire p8_nor_55466_comb;
  wire p8_and_55468_comb;
  wire p8_nor_55470_comb;
  wire p8_and_55472_comb;
  wire p8_and_55475_comb;
  wire p8_or_55477_comb;
  wire p8_result_sign__4_comb;
  wire [1:0] p8_concat_55604_comb;
  wire [1:0] p8_concat_55606_comb;
  wire p8_not_55693_comb;
  wire p8_not_55695_comb;
  wire p8_not_55697_comb;
  wire p8_not_55699_comb;
  wire p8_not_55701_comb;
  wire p8_not_55703_comb;
  assign p8_sticky__2_comb = p6_nor_52520 != 24'h00_0000;
  assign p8_fraction__20_comb = ffi_add_52509[25];
  assign p8_fraction__12_comb = {ffi_add_52509[24:0], p6_ffi_shrl_51602[2:1], p6_ffi_shrl_51602[0] | p8_sticky__2_comb};
  assign p8_ONE_POINT_FIVEbs_fraction__1_comb = p8_fraction__20_comb ? ffi_neg_51618 : p8_fraction__12_comb;
  assign p8_fraction_is_zero_comb = ffi_add_52509 == 26'h000_0000 & ~(p6_ffi_shrl_51602[1] | p6_ffi_shrl_51602[2]) & ~(p6_ffi_shrl_51602[0] | p8_sticky__2_comb);
  assign p8_bit_slice_54884_comb = p8_ONE_POINT_FIVEbs_fraction__1_comb[26];
  assign p8_bit_slice_54887_comb = p8_ONE_POINT_FIVEbs_fraction__1_comb[27];
  assign p8_bit_slice_54902_comb = p8_ONE_POINT_FIVEbs_fraction__1_comb[2];
  assign p8_nor_55085_comb = ~(p8_ONE_POINT_FIVEbs_fraction__1_comb[25] | p8_ONE_POINT_FIVEbs_fraction__1_comb[24]);
  assign p8_nor_55090_comb = ~(p8_ONE_POINT_FIVEbs_fraction__1_comb[17] | p8_ONE_POINT_FIVEbs_fraction__1_comb[16]);
  assign p8_nor_55095_comb = ~(p8_ONE_POINT_FIVEbs_fraction__1_comb[13] | p8_ONE_POINT_FIVEbs_fraction__1_comb[12]);
  assign p8_nor_55097_comb = ~(p8_ONE_POINT_FIVEbs_fraction__1_comb[15] | p8_ONE_POINT_FIVEbs_fraction__1_comb[14]);
  assign p8_nor_55100_comb = ~(p8_ONE_POINT_FIVEbs_fraction__1_comb[9] | p8_ONE_POINT_FIVEbs_fraction__1_comb[8]);
  assign p8_nor_55102_comb = ~(p8_ONE_POINT_FIVEbs_fraction__1_comb[11] | p8_ONE_POINT_FIVEbs_fraction__1_comb[10]);
  assign p8_nor_55105_comb = ~(p8_ONE_POINT_FIVEbs_fraction__1_comb[5] | p8_ONE_POINT_FIVEbs_fraction__1_comb[4]);
  assign p8_nor_55107_comb = ~(p8_ONE_POINT_FIVEbs_fraction__1_comb[7] | p8_ONE_POINT_FIVEbs_fraction__1_comb[6]);
  assign p8_nor_55445_comb = ~(p8_bit_slice_54887_comb | ~p8_bit_slice_54884_comb);
  assign p8_nor_55447_comb = ~(p8_ONE_POINT_FIVEbs_fraction__1_comb[23] | p8_ONE_POINT_FIVEbs_fraction__1_comb[22]);
  assign p8_nor_55449_comb = ~(p8_ONE_POINT_FIVEbs_fraction__1_comb[19] | ~p8_ONE_POINT_FIVEbs_fraction__1_comb[18]);
  assign p8_nor_55451_comb = ~(p8_ONE_POINT_FIVEbs_fraction__1_comb[11] | ~p8_ONE_POINT_FIVEbs_fraction__1_comb[10]);
  assign p8_nor_55454_comb = ~(p8_bit_slice_54887_comb | p8_bit_slice_54884_comb | p8_nor_55085_comb);
  assign p8_and_55456_comb = ~(p8_bit_slice_54887_comb | p8_bit_slice_54884_comb) & p8_nor_55085_comb;
  assign p8_nor_55458_comb = ~(p8_ONE_POINT_FIVEbs_fraction__1_comb[19] | p8_ONE_POINT_FIVEbs_fraction__1_comb[18] | p8_nor_55090_comb);
  assign p8_and_55460_comb = ~(p8_ONE_POINT_FIVEbs_fraction__1_comb[19] | p8_ONE_POINT_FIVEbs_fraction__1_comb[18]) & p8_nor_55090_comb;
  assign p8_nor_55462_comb = ~(p8_ONE_POINT_FIVEbs_fraction__1_comb[15] | p8_ONE_POINT_FIVEbs_fraction__1_comb[14] | p8_nor_55095_comb);
  assign p8_and_55464_comb = p8_nor_55097_comb & p8_nor_55095_comb;
  assign p8_nor_55466_comb = ~(p8_ONE_POINT_FIVEbs_fraction__1_comb[11] | p8_ONE_POINT_FIVEbs_fraction__1_comb[10] | p8_nor_55100_comb);
  assign p8_and_55468_comb = p8_nor_55102_comb & p8_nor_55100_comb;
  assign p8_nor_55470_comb = ~(p8_ONE_POINT_FIVEbs_fraction__1_comb[7] | p8_ONE_POINT_FIVEbs_fraction__1_comb[6] | p8_nor_55105_comb);
  assign p8_and_55472_comb = p8_nor_55107_comb & p8_nor_55105_comb;
  assign p8_and_55475_comb = p8_ONE_POINT_FIVEbs_fraction__1_comb[25] & p8_ONE_POINT_FIVEbs_fraction__1_comb[1] & (p8_bit_slice_54902_comb | p6_ffi_shrl_51602[0] | p8_sticky__2_comb);
  assign p8_or_55477_comb = p8_ONE_POINT_FIVEbs_fraction__1_comb[4] | (|p8_ONE_POINT_FIVEbs_fraction__1_comb[2:0]);
  assign p8_result_sign__4_comb = priority_sel_1b_2way({~(p8_fraction_is_zero_comb | ~p8_fraction__20_comb), p8_fraction_is_zero_comb}, 1'h0, ~p6_nprod_sign, p6_nprod_sign);
  assign p8_concat_55604_comb = {p8_nor_55097_comb, ~(p8_ONE_POINT_FIVEbs_fraction__1_comb[15] | ~p8_ONE_POINT_FIVEbs_fraction__1_comb[14])};
  assign p8_concat_55606_comb = {p8_nor_55107_comb, ~(p8_ONE_POINT_FIVEbs_fraction__1_comb[7] | ~p8_ONE_POINT_FIVEbs_fraction__1_comb[6])};
  assign p8_not_55693_comb = ~p8_ONE_POINT_FIVEbs_fraction__1_comb[25];
  assign p8_not_55695_comb = ~p8_ONE_POINT_FIVEbs_fraction__1_comb[23];
  assign p8_not_55697_comb = ~p8_ONE_POINT_FIVEbs_fraction__1_comb[17];
  assign p8_not_55699_comb = ~p8_ONE_POINT_FIVEbs_fraction__1_comb[13];
  assign p8_not_55701_comb = ~p8_ONE_POINT_FIVEbs_fraction__1_comb[9];
  assign p8_not_55703_comb = ~p8_ONE_POINT_FIVEbs_fraction__1_comb[5];

  // Registers for pipe stage 8:
  reg p7_x_sign__1;
  reg p7_eq_51414;
  reg p8_eq_51427;
  reg p7_and_51472;
  reg p7_nor_51483;
  reg [7:0] p7_ONE_POINT_FIVE_bexp__3;
  reg [27:0] p7_ONE_POINT_FIVEbs_fraction__1;
  reg p7_bit_slice_51620;
  reg p7_bit_slice_51621;
  reg p7_nor_51626;
  reg p7_nor_51646;
  reg p7_nor_51650;
  reg p7_nor_51700;
  reg p7_nor_51701;
  reg p7_nor_51729;
  reg p7_and_51730;
  reg p7_nor_51755;
  reg p7_and_51756;
  reg p7_nor_51775;
  reg p7_and_51776;
  reg p7_nor_51789;
  reg p7_and_51790;
  reg p7_nor_51802;
  reg p7_and_51803;
  reg p7_bit_slice_51805;
  reg p7_and_51883;
  reg p7_or_51885;
  reg p7_eq_51889;
  reg p7_not_51890;
  reg p7_result_sign__4;
  reg p7_not_52122;
  reg p7_nor_52140;
  reg [1:0] p7_concat_52306;
  reg [1:0] p7_concat_52324;
  reg [23:0] p7_approx_fraction__4;
  reg [8:0] p8_concat_52584;
  reg p7_fraction_is_zero;
  reg p7_and_52621;
  reg p7_not_52688;
  reg p7_not_52689;
  reg p7_not_52691;
  reg p7_not_52692;
  reg p7_not_52693;
  reg p7_not_52694;
  always @ (posedge clk) begin
    p7_x_sign__1 <= p6_x_sign__1;
    p7_eq_51414 <= p6_eq_51414;
    p8_eq_51427 <= p7_eq_51427;
    p7_and_51472 <= p6_and_51472;
    p7_nor_51483 <= p6_nor_51483;
    p7_ONE_POINT_FIVE_bexp__3 <= p6_ONE_POINT_FIVE_bexp__3;
    p7_ONE_POINT_FIVEbs_fraction__1 <= p8_ONE_POINT_FIVEbs_fraction__1_comb;
    p7_bit_slice_51620 <= p8_bit_slice_54884_comb;
    p7_bit_slice_51621 <= p8_bit_slice_54887_comb;
    p7_nor_51626 <= p8_nor_55445_comb;
    p7_nor_51646 <= p8_nor_55447_comb;
    p7_nor_51650 <= p8_nor_55449_comb;
    p7_nor_51700 <= p8_nor_55451_comb;
    p7_nor_51701 <= p8_nor_55102_comb;
    p7_nor_51729 <= p8_nor_55454_comb;
    p7_and_51730 <= p8_and_55456_comb;
    p7_nor_51755 <= p8_nor_55458_comb;
    p7_and_51756 <= p8_and_55460_comb;
    p7_nor_51775 <= p8_nor_55462_comb;
    p7_and_51776 <= p8_and_55464_comb;
    p7_nor_51789 <= p8_nor_55466_comb;
    p7_and_51790 <= p8_and_55468_comb;
    p7_nor_51802 <= p8_nor_55470_comb;
    p7_and_51803 <= p8_and_55472_comb;
    p7_bit_slice_51805 <= p8_bit_slice_54902_comb;
    p7_and_51883 <= p8_and_55475_comb;
    p7_or_51885 <= p8_or_55477_comb;
    p7_eq_51889 <= p6_eq_51889;
    p7_not_51890 <= p6_not_51890;
    p7_result_sign__4 <= p8_result_sign__4_comb;
    p7_not_52122 <= p6_not_52122;
    p7_nor_52140 <= p6_nor_52140;
    p7_concat_52306 <= p8_concat_55604_comb;
    p7_concat_52324 <= p8_concat_55606_comb;
    p7_approx_fraction__4 <= p6_approx_fraction__4;
    p8_concat_52584 <= p7_concat_52584;
    p7_fraction_is_zero <= p8_fraction_is_zero_comb;
    p7_and_52621 <= p6_and_52621;
    p7_not_52688 <= p8_not_55693_comb;
    p7_not_52689 <= p8_not_55695_comb;
    p7_not_52691 <= p8_not_55697_comb;
    p7_not_52692 <= p8_not_55699_comb;
    p7_not_52693 <= p8_not_55701_comb;
    p7_not_52694 <= p8_not_55703_comb;
  end

  // ===== Pipe stage 9:
  wire p9_and_54507_comb;
  wire p9_and_54541_comb;
  wire p9_nor_54542_comb;
  wire p9_eq_54636_comb;
  wire p9_and_54627_comb;
  wire [3:0] p9_concat_54668_comb;
  wire p9_and_54802_comb;
  wire [3:0] p9_sel_56274_comb;
  wire [3:0] p9_sel_56275_comb;
  wire p9_result_sign__5_comb;
  wire p9_result_sign__6_comb;
  wire [4:0] p9_init_shift_comb;
  wire p9_do_round_up__2_comb;
  wire p9_nor_55498_comb;
  wire p9_result_sign__7_comb;
  wire [25:0] p9_raw_norm_comb;
  assign p9_and_54507_comb = p7_nor_51646 & ~(p7_ONE_POINT_FIVEbs_fraction__1[21] | p7_ONE_POINT_FIVEbs_fraction__1[20]);
  assign p9_and_54541_comb = p7_and_51730 & p9_and_54507_comb;
  assign p9_nor_54542_comb = ~(~p7_and_51730 | p9_and_54507_comb);
  assign p9_eq_54636_comb = p7_ONE_POINT_FIVE_bexp__3 == p0_high_exp_comb;
  assign p9_and_54627_comb = p7_and_51756 & p7_and_51776;
  assign p9_concat_54668_comb = {p9_and_54541_comb, p9_nor_54542_comb & ~p9_and_54541_comb, priority_sel_2b_2way({p9_nor_54542_comb, p9_and_54541_comb}, 2'h0, p7_nor_51646 ? {1'h1, ~p7_ONE_POINT_FIVEbs_fraction__1[21]} : {1'h0, p7_not_52689}, {p7_nor_51729 & ~p7_and_51730, priority_sel_1b_2way({p7_nor_51729, p7_and_51730}, 1'h0, p7_not_52688, p7_nor_51626)})};
  assign p9_and_54802_comb = p9_eq_54636_comb & p7_eq_51889;
  assign p9_sel_56274_comb = ~(~p9_and_54541_comb | p9_and_54627_comb) ? {1'h1, ~(~p7_and_51756 | p7_and_51776) ? {1'h1, p7_nor_51775 ? {1'h1, p7_not_52692} : p7_concat_52306} : {p7_and_51756, priority_sel_2b_2way({p7_nor_51755, p7_and_51756}, {p7_nor_51650, 1'h0}, {1'h1, p7_not_52691}, {1'h0, p7_nor_51650})}} : p9_concat_54668_comb;
  assign p9_sel_56275_comb = p7_and_51790 & p7_and_51803 ? {2'h2, ~(p7_ONE_POINT_FIVEbs_fraction__1[3] | p7_bit_slice_51805), ~(p7_ONE_POINT_FIVEbs_fraction__1[3] | ~p7_bit_slice_51805)} : {1'h0, ~(~p7_and_51790 | p7_and_51803) ? {1'h1, p7_nor_51802 ? {1'h1, p7_not_52694} : p7_concat_52324} : {p7_and_51790, priority_sel_2b_2way({p7_nor_51789, p7_and_51790}, {p7_nor_51700, 1'h0}, {1'h1, p7_not_52693}, {p7_nor_51701, p7_nor_51700})}};
  assign p9_result_sign__5_comb = p9_and_54802_comb ? ~(~(~p9_eq_54636_comb | ~p7_eq_51889 | p7_not_51890)) : p7_result_sign__4;
  assign p9_result_sign__6_comb = ~(p9_eq_54636_comb & ~p7_eq_51889) & p9_result_sign__5_comb;
  assign p9_init_shift_comb = p9_and_54541_comb & p9_and_54627_comb ? {1'h1, p9_sel_56275_comb} : {1'h0, p9_sel_56274_comb};
  assign p9_do_round_up__2_comb = p7_bit_slice_51621 ? p7_ONE_POINT_FIVEbs_fraction__1[3] & p7_or_51885 : (p7_bit_slice_51620 ? p7_bit_slice_51805 & (p7_ONE_POINT_FIVEbs_fraction__1[3] | (|p7_ONE_POINT_FIVEbs_fraction__1[1:0])) : p7_and_51883);
  assign p9_nor_55498_comb = ~(~p9_eq_54636_comb | p7_eq_51889);
  assign p9_result_sign__7_comb = p7_approx_sign__2 ^ p9_result_sign__6_comb;
  assign p9_raw_norm_comb = p7_ONE_POINT_FIVEbs_fraction__1[27:2];

  // Registers for pipe stage 9:
  reg p8_x_sign__1;
  reg p8_eq_51414;
  reg p9_eq_51427;
  reg p8_and_51472;
  reg p8_nor_51483;
  reg p8_eq_51888;
  reg p8_do_round_up__2;
  reg p8_and_51917;
  reg p8_nor_51919;
  reg p8_result_sign__7;
  reg p8_not_52122;
  reg p8_nor_52140;
  reg [23:0] p8_approx_fraction__4;
  reg [8:0] p9_concat_52584;
  reg p8_fraction_is_zero;
  reg p8_and_52621;
  always @ (posedge clk) begin
    p8_x_sign__1 <= p7_x_sign__1;
    p8_eq_51414 <= p7_eq_51414;
    p9_eq_51427 <= p8_eq_51427;
    p8_and_51472 <= p7_and_51472;
    p8_nor_51483 <= p7_nor_51483;
    p8_eq_51888 <= p9_eq_54636_comb;
    p8_do_round_up__2 <= p9_do_round_up__2_comb;
    p8_and_51917 <= p9_and_54802_comb;
    p8_nor_51919 <= p9_nor_55498_comb;
    p8_result_sign__7 <= p9_result_sign__7_comb;
    p8_not_52122 <= p7_not_52122;
    p8_nor_52140 <= p7_nor_52140;
    p8_approx_fraction__4 <= p7_approx_fraction__4;
    p9_concat_52584 <= p8_concat_52584;
    p8_fraction_is_zero <= p7_fraction_is_zero;
    p8_and_52621 <= p7_and_52621;
  end

  // ===== Pipe stage 10:
  wire p10_rounding_carry__3_comb;
  wire [9:0] p10_nprodexp_comb;
  wire p10_sle_54741_comb;
  wire p10_is_overflow__2_comb;
  wire [7:0] p10_result_exp_comb;
  wire [22:0] p10_result_fraction__6_comb;
  assign p10_rounding_carry__3_comb = (&p8_unrounded_frac__2) & p8_do_round_up__2;
  assign p10_nprodexp_comb = p10_rounding_carry__3_comb ? ffi_add_51912 : p8_nprodase_bexp;
  assign p10_sle_54741_comb = $signed(p10_nprodexp_comb) <= $signed(10'h000);
  assign p10_is_overflow__2_comb = $signed(p10_nprodexp_comb) >= $signed(10'h0ff);
  assign p10_result_exp_comb = (p10_is_overflow__2_comb ? p0_high_exp_comb : p10_nprodexp_comb[7:0]) & {8{~(p8_fraction_is_zero | p10_sle_54741_comb)}};
  assign p10_result_fraction__6_comb = rounded_frac & {23{~(p8_and_51917 | p8_fraction_is_zero | p10_sle_54741_comb | p10_is_overflow__2_comb)}};

  // Registers for pipe stage 10:
  reg p9_x_sign__1;
  reg p9_eq_51414;
  reg p10_eq_51427;
  reg p9_and_51472;
  reg p9_nor_51483;
  reg p9_eq_51888;
  reg p9_nor_51919;
  reg p9_result_sign__7;
  reg p9_not_52122;
  reg p9_nor_52140;
  reg [7:0] p9_result_exp;
  reg [22:0] p9_result_fraction__6;
  reg [23:0] p9_approx_fraction__4;
  reg p9_and_52621;
  always @ (posedge clk) begin
    p9_x_sign__1 <= p8_x_sign__1;
    p9_eq_51414 <= p8_eq_51414;
    p10_eq_51427 <= p9_eq_51427;
    p9_and_51472 <= p8_and_51472;
    p9_nor_51483 <= p8_nor_51483;
    p9_eq_51888 <= p8_eq_51888;
    p9_nor_51919 <= p8_nor_51919;
    p9_result_sign__7 <= p8_result_sign__7;
    p9_not_52122 <= p8_not_52122;
    p9_nor_52140 <= p8_nor_52140;
    p9_result_exp <= p10_result_exp_comb;
    p9_result_fraction__6 <= p10_result_fraction__6_comb;
    p9_approx_fraction__4 <= p8_approx_fraction__4;
    p9_and_52621 <= p8_and_52621;
  end

  // ===== Pipe stage 11:
  wire [7:0] p11_result_exponent__2_comb;
  wire [22:0] p11_result_fraction__7_comb;
  wire p11_eq_54483_comb;
  wire p11_eq_54484_comb;
  wire p11_eq_54516_comb;
  wire p11_has_0_arg__2_comb;
  wire p11_has_inf_arg__2_comb;
  wire p11_is_result_nan__3_comb;
  wire p11_result_sign__8_comb;
  wire p11_nor_54944_comb;
  wire p11_or_55530_comb;
  wire p11_result__4_sign__1_comb;
  wire [47:0] p11_fraction__13_comb;
  wire [9:0] p11_exp__7_comb;
  wire [23:0] p11_diff_fraction__2_comb;
  assign p11_result_exponent__2_comb = p9_eq_51888 ? p0_high_exp_comb : p9_result_exp;
  assign p11_result_fraction__7_comb = p9_nor_51919 ? p4_nan_fraction_comb : p9_result_fraction__6;
  assign p11_eq_54483_comb = p11_result_exponent__2_comb == p0_high_exp_comb;
  assign p11_eq_54484_comb = p11_result_fraction__7_comb == 23'h00_0000;
  assign p11_eq_54516_comb = p11_result_exponent__2_comb == 8'h00;
  assign p11_has_0_arg__2_comb = p9_eq_51427 | p11_eq_54516_comb;
  assign p11_has_inf_arg__2_comb = p9_and_52621 | p11_eq_54483_comb & p11_eq_54484_comb;
  assign p11_is_result_nan__3_comb = p9_nor_51483 | ~(~p11_eq_54483_comb | p11_eq_54484_comb) | p11_has_0_arg__2_comb & p11_has_inf_arg__2_comb;
  assign p11_result_sign__8_comb = ~p11_is_result_nan__3_comb & p9_result_sign__7;
  assign p11_nor_54944_comb = ~(p9_eq_51427 | p11_eq_54516_comb);
  assign p11_or_55530_comb = p9_nor_52140 | p9_x_sign__1;
  assign p11_result__4_sign__1_comb = p9_eq_51414 ? p9_x_sign__1 : ~(p9_nor_52140 | p9_x_sign__1 | ~(p9_and_51472 ? p9_x_sign__1 : p11_result_sign__8_comb));
  assign p11_fraction__13_comb = ffi_umul_51942 & {48{p11_nor_54944_comb}};
  assign p11_exp__7_comb = exp__6 & {10{p11_nor_54944_comb}};
  assign p11_diff_fraction__2_comb = {1'h1, p11_result_fraction__7_comb};

  // Registers for pipe stage 11:
  reg p10_eq_51414;
  reg p11_eq_51427;
  reg p10_eq_51938;
  reg p10_has_0_arg__2;
  reg p10_has_inf_arg__2;
  reg p10_is_result_nan__3;
  reg p10_or_52011;
  reg p10_result__4_sign__1;
  reg p10_not_52122;
  reg [47:0] p10_fraction__13;
  reg [9:0] p10_exp__7;
  always @ (posedge clk) begin
    p10_eq_51414 <= p9_eq_51414;
    p11_eq_51427 <= p10_eq_51427;
    p10_eq_51938 <= p11_eq_54516_comb;
    p10_has_0_arg__2 <= p11_has_0_arg__2_comb;
    p10_has_inf_arg__2 <= p11_has_inf_arg__2_comb;
    p10_is_result_nan__3 <= p11_is_result_nan__3_comb;
    p10_or_52011 <= p11_or_55530_comb;
    p10_result__4_sign__1 <= p11_result__4_sign__1_comb;
    p10_not_52122 <= p9_not_52122;
    p10_fraction__13 <= p11_fraction__13_comb;
    p10_exp__7 <= p11_exp__7_comb;
  end

  // ===== Pipe stage 12:
  wire p12_fraction__15_comb;
  wire p12_fraction__16_comb;
  wire [44:0] p12_fraction__17_comb;
  wire [46:0] p12_fraction__18_comb;
  wire [46:0] p12_sig__2_comb;
  wire p12_lsb__2_comb;
  wire p12_sticky__3_comb;
  wire [22:0] p12_unrounded_frac__3_comb;
  wire p12_guard__2_comb;
  wire p12_do_round_up__3_comb;
  wire p12_rounding_carry__4_comb;
  wire [9:0] p12_fraction_shift__3_comb;
  assign p12_fraction__15_comb = fraction__14[1];
  assign p12_fraction__16_comb = fraction__14[0] | p10_fraction__13[0];
  assign p12_fraction__17_comb = fraction__14[46:2];
  assign p12_fraction__18_comb = {fraction__14[46:1], p12_fraction__16_comb};
  assign p12_sig__2_comb = $signed(exp__8) <= $signed(10'h000) ? {1'h0, p12_fraction__17_comb, p12_fraction__15_comb | fraction__14[0] | p10_fraction__13[0]} : p12_fraction__18_comb;
  assign p12_lsb__2_comb = p12_sig__2_comb[23];
  assign p12_sticky__3_comb = |p12_sig__2_comb[21:0];
  assign p12_unrounded_frac__3_comb = p12_sig__2_comb[45:23];
  assign p12_guard__2_comb = p12_sig__2_comb[22];
  assign p12_do_round_up__3_comb = p12_guard__2_comb & (p12_lsb__2_comb | p12_sticky__3_comb);
  assign p12_rounding_carry__4_comb = (&p12_unrounded_frac__3_comb) & p12_guard__2_comb;
  assign p12_fraction_shift__3_comb = {9'h000, p10_fraction__13[47]};

  // Registers for pipe stage 12:
  reg p11_eq_51414;
  reg p11_eq_51938;
  reg p11_has_0_arg__2;
  reg [22:0] p11_unrounded_frac__3;
  reg p11_do_round_up__3;
  reg p11_has_inf_arg__2;
  reg p11_rounding_carry__4;
  reg p11_is_result_nan__3;
  reg p11_or_52011;
  reg p11_result__4_sign__1;
  reg p11_not_52122;
  always @ (posedge clk) begin
    p11_eq_51414 <= p10_eq_51414;
    p11_eq_51938 <= p10_eq_51938;
    p11_has_0_arg__2 <= p10_has_0_arg__2;
    p11_unrounded_frac__3 <= p12_unrounded_frac__3_comb;
    p11_do_round_up__3 <= p12_do_round_up__3_comb;
    p11_has_inf_arg__2 <= p10_has_inf_arg__2;
    p11_rounding_carry__4 <= p12_rounding_carry__4_comb;
    p11_is_result_nan__3 <= p10_is_result_nan__3;
    p11_or_52011 <= p10_or_52011;
    p11_result__4_sign__1 <= p10_result__4_sign__1;
    p11_not_52122 <= p10_not_52122;
  end

  // ===== Pipe stage 13:
  wire [9:0] p13_bexp__2_comb;
  wire p13_sle_54681_comb;
  wire p13_is_overflow__3_comb;
  wire [22:0] p13_result_fraction__8_comb;
  wire p13_or_55526_comb;
  wire [22:0] p13_result_fraction__9_comb;
  wire [7:0] p13_result_exp__5_comb;
  assign p13_bexp__2_comb = p11_rounding_carry__4 ? ffi_add_51983 : p11_exp__8;
  assign p13_sle_54681_comb = $signed(p13_bexp__2_comb) <= $signed(10'h000);
  assign p13_is_overflow__3_comb = $signed(p13_bexp__2_comb) >= $signed(10'h0ff);
  assign p13_result_fraction__8_comb = rounded_frac__3 & {23{~(p11_has_inf_arg__2 | p11_has_0_arg__2 | p13_sle_54681_comb | p13_is_overflow__3_comb)}};
  assign p13_or_55526_comb = p11_is_result_nan__3 | p11_has_inf_arg__2;
  assign p13_result_fraction__9_comb = p11_is_result_nan__3 ? p4_nan_fraction_comb : p13_result_fraction__8_comb;
  assign p13_result_exp__5_comb = (p13_is_overflow__3_comb ? p0_high_exp_comb : p13_bexp__2_comb[7:0]) & {8{~(p11_eq_51427 | p11_eq_51938 | p13_sle_54681_comb)}};

  // Registers for pipe stage 13:
  reg p12_eq_51414;
  reg p12_or_52003;
  reg [22:0] p12_result_fraction__9;
  reg p12_or_52011;
  reg p12_result__4_sign__1;
  reg p12_not_52122;
  reg [7:0] p12_result_exp__5;
  always @ (posedge clk) begin
    p12_eq_51414 <= p11_eq_51414;
    p12_or_52003 <= p13_or_55526_comb;
    p12_result_fraction__9 <= p13_result_fraction__9_comb;
    p12_or_52011 <= p11_or_52011;
    p12_result__4_sign__1 <= p11_result__4_sign__1;
    p12_not_52122 <= p11_not_52122;
    p12_result_exp__5 <= p13_result_exp__5_comb;
  end

  // ===== Pipe stage 14:
  wire [7:0] p14_result_exp__6_comb;
  wire [7:0] p14_result__4_bexp__1_comb;
  wire [22:0] p14_result__4_fraction__1_comb;
  wire [31:0] p14_concat_55706_comb;
  assign p14_result_exp__6_comb = p12_or_52003 ? p0_high_exp_comb : p12_result_exp__5;
  assign p14_result__4_bexp__1_comb = p12_eq_51414 | p12_or_52011 ? p0_high_exp_comb : p14_result_exp__6_comb & {8{p12_not_52122}};
  assign p14_result__4_fraction__1_comb = (p12_or_52011 ? p4_nan_fraction_comb : p12_result_fraction__9 & {23{p12_not_52122}}) & {23{~p12_eq_51414}};
  assign p14_concat_55706_comb = {p12_result__4_sign__1, p14_result__4_bexp__1_comb, p14_result__4_fraction__1_comb};

  // Registers for pipe stage 14:
  reg [31:0] out__output_flop;
  always @ (posedge clk) begin
    out__output_flop <= p14_concat_55706_comb;
  end

  // ===== Instantiations
  am_shift #(.W(48), .SW(1), .DIR(1)) __am_shrl_48_1_fraction__6_inst (.a(p3_fraction__2), .amt(p3_fraction__2[47]), .left(1'b0), .arith(1'b0), .y(fraction__6));
  am_shift #(.W(48), .SW(1), .DIR(1)) __am_shrl_48_1_fraction__14_inst (.a(p10_fraction__13), .amt(p10_fraction__13[47]), .left(1'b0), .arith(1'b0), .y(fraction__14));
  am_add #(.W(26)) __am_add_26_ffi_add_52509_inst (.a({{1{p6_ONE_POINT_FIVEddend_x__2_squeezed[24]}}, p6_ONE_POINT_FIVEddend_x__2_squeezed}), .b({2'h0, p6_ffi_shrl_51602[26:3]}), .ci(1'b0), .s(ffi_add_52509), .co());
  am_add #(.W(9)) __am_add_9_full_result__1_inst (.a(p7_nprod_bexpnot_extended_comb), .b(p0_ONE_POINT_FIVE_bexp_extended__2_comb), .ci(1'b0), .s(full_result__1), .co());
  am_shift #(.W(48), .SW(1), .DIR(1)) __am_shrl_48_1_fraction__1_inst (.a(p1_fraction_comb), .amt(p1_fraction_comb[47]), .left(1'b0), .arith(1'b0), .y(fraction__1));
  am_add #(.W(10)) __am_add_10_ffi_add_51983_inst (.a(p11_exp__8), .b(10'h001), .ci(1'b0), .s(ffi_add_51983), .co());
  am_add #(.W(10)) __am_add_10_exp__5_inst (.a(p3_exp__4), .b(p5_fraction_shift__2_comb), .ci(1'b0), .s(exp__5), .co());
  am_add #(.W(10)) __am_add_10_exp__8_inst (.a(p10_exp__7), .b(p12_fraction_shift__3_comb), .ci(1'b0), .s(exp__8), .co());
  am_add #(.W(10)) __am_add_10_ffi_add_51475_inst (.a(p1_exp__2), .b(10'h001), .ci(1'b0), .s(ffi_add_51475), .co());
  am_add #(.W(10)) __am_add_10_ffi_add_51912_inst (.a(p8_nprodase_bexp), .b(10'h001), .ci(1'b0), .s(ffi_add_51912), .co());
  am_sub #(.W(27)) __am_sub_27_ffi_sub_52503_inst (.a(27'h2f9_bace), .b({1'h0, a__input_flop[31:6]}), .bi(1'b0), .d(ffi_sub_52503), .bo());
  am_add #(.W(10)) __am_add_10_exp__2_inst (.a(p1_exp__1_comb), .b(p1_fraction_shift__1_comb), .ci(1'b0), .s(exp__2), .co());
  am_add #(.W(8)) __am_add_8_half_approx_bexp__2_inst (.a(p2_approx_bexp__1), .b(p0_high_exp_comb), .ci(1'b0), .s(half_approx_bexp__2), .co());
  am_sub #(.W(28)) __am_neg_28_ffi_neg_51618_inst (.a(28'd0), .b(p8_fraction__12_comb), .bi(1'b0), .d(ffi_neg_51618), .bo());
  am_add #(.W(9)) __am_add_9_ffi_add_51509_inst (.a({1'h0, p4_result_exp__2_comb}), .b({1'h0, half_approx_bexp__2}), .ci(1'b0), .s(ffi_add_51509), .co());
  am_add #(.W(9)) __am_add_9_ffi_add_51943_inst (.a(p9_concat_52584), .b({1'h0, p11_result_exponent__2_comb}), .ci(1'b0), .s(ffi_add_51943), .co());
  am_add #(.W(8)) __am_add_8_shift_inst (.a(p0_result__5_comb), .b({7'h00, p0_overflow_detected_comb}), .ci(1'b0), .s(shift), .co());
  am_add #(.W(9)) __am_add_9_ffi_add_51435_inst (.a({1'h0, p1_x_bexp__2_comb}), .b(p0_concat_54781_comb), .ci(1'b0), .s(ffi_add_51435), .co());
  am_add #(.W(9)) __am_add_9_ffi_add_51886_inst (.a({1'h0, p7_ONE_POINT_FIVE_bexp__3}), .b(9'h001), .ci(1'b0), .s(ffi_add_51886), .co());
  am_add #(.W(23)) __am_add_23_rounded_frac__3_inst (.a(p11_unrounded_frac__3), .b({22'h00_0000, p11_do_round_up__3}), .ci(1'b0), .s(rounded_frac__3), .co());
  am_shift #(.W(28), .SW(8), .DIR(2)) __am_shll_28_8_ffi_shll_51593_inst (.a(28'hfff_ffff), .amt(shift), .left(1'b1), .arith(1'b0), .y(ffi_shll_51593));
  am_shift #(.W(26), .SW(5), .DIR(2)) __am_shll_26_5_shifted_norm_inst (.a(p9_raw_norm_comb), .amt(p9_init_shift_comb), .left(1'b1), .arith(1'b0), .y(shifted_norm));
  am_add #(.W(23)) __am_add_23_rounded_frac__1_inst (.a(p1_unrounded_frac), .b({22'h00_0000, p2_do_round_up_comb}), .ci(1'b0), .s(rounded_frac__1), .co());
  am_mul #(.AW(24), .BW(24), .SIGNED(0), .LAT(0)) __am_umul_48_24_24_ffi_umul_51508_inst (.clk(1'b0), .en(1'b1), .a(p4_x__1_fraction__3_comb), .b(p2_approx_fraction__4), .p(ffi_umul_51508));
  am_add #(.W(10)) __am_add_10_exp__3_inst (.a({1'h0, ffi_add_51509}), .b(10'h381), .ci(1'b0), .s(exp__3), .co());
  am_add #(.W(23)) __am_add_23_rounded_frac__2_inst (.a(p4_unrounded_frac__1), .b({22'h00_0000, p4_do_round_up__1}), .ci(1'b0), .s(rounded_frac__2), .co());
  am_sub #(.W(25)) __am_neg_25_ffi_neg_51601_inst (.a(25'd0), .b(p7_wide_x__1_comb), .bi(1'b0), .d(ffi_neg_51601), .bo());
  am_add #(.W(23)) __am_add_23_rounded_frac_inst (.a(p8_unrounded_frac__2), .b({22'h00_0000, p8_do_round_up__2}), .ci(1'b0), .s(rounded_frac), .co());
  am_mul #(.AW(24), .BW(24), .SIGNED(0), .LAT(0)) __am_umul_48_24_24_ffi_umul_51942_inst (.clk(1'b0), .en(1'b1), .a(p9_approx_fraction__4), .b(p11_diff_fraction__2_comb), .p(ffi_umul_51942));
  am_add #(.W(10)) __am_add_10_exp__6_inst (.a({1'h0, ffi_add_51943}), .b(10'h381), .ci(1'b0), .s(exp__6), .co());
  am_mul #(.AW(24), .BW(24), .SIGNED(0), .LAT(0)) __am_umul_48_24_24_ffi_umul_51433_inst (.clk(1'b0), .en(1'b1), .a(p1_x__1_fraction__2_comb), .b(p1_approx_fraction__4_comb), .p(ffi_umul_51433));
  am_add #(.W(10)) __am_add_10_exp_inst (.a({1'h0, ffi_add_51435}), .b(10'h381), .ci(1'b0), .s(exp), .co());
  am_add #(.W(10)) __am_add_10_ffi_add_51542_inst (.a(exp__5), .b(10'h001), .ci(1'b0), .s(ffi_add_51542), .co());
  am_shift #(.W(27), .SW(8), .DIR(1)) __am_shrl_27_8_ffi_shrl_51602_inst (.a(p7_wide_y_shift_bits_comb), .amt(shift), .left(1'b0), .arith(1'b0), .y(ffi_shrl_51602));
  am_sub #(.W(10)) __am_sub_10_nprodase_bexp_inst (.a({1'h0, ffi_add_51886}), .b({5'h00, p9_init_shift_comb}), .bi(1'b0), .d(nprodase_bexp), .bo());
  assign out = out__output_flop;
endmodule
`default_nettype wire
