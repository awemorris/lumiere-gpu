/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_dc_timing_core: XLS-generated Base RTL (Stage 2, Verilog-2005, arith-lint = 0).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_dc_timing_core(
  input wire clk,
  input wire rst_n,
  input wire [98:0] _ctrl_in,
  input wire _ctrl_in_vld,
  input wire _sig_out_rdy,
  output wire _ctrl_in_rdy,
  output wire [59:0] _sig_out,
  output wire _sig_out_vld
);
  wire [11:0] ffi_add_273;
  wire [11:0] ffi_add_271;
  wire [11:0] ffi_add_238;
  wire [11:0] ffi_add_239;
  wire [11:0] __state_h_sync_start;
  wire [11:0] vsync_line;
  wire [11:0] __state_h_sync_end;
  wire [11:0] __state_v_sync_end;
  wire [11:0] __state_v_total_associative_element__1;
  wire [11:0] __state_h_total_associative_element__1;
  wire [11:0] __state_h_total;
  wire [11:0] __state_v_total;
  wire [11:0] __state_v_total__1;
  wire [11:0] __state_h_total__1;
  wire [31:0] ffi_add_136;
  reg [11:0] p0_vsync_line;
  reg p0_ctrl_enable;
  reg [11:0] p0_ctrl_cfg__4_h_active;
  reg [11:0] p0_ctrl_cfg__4_v_active;
  reg [11:0] p0___state_h_sync_start;
  reg [11:0] p0___state_h_sync_end;
  reg [11:0] p0___state_v_sync_end;
  reg [11:0] p0___state_h_total;
  reg [11:0] p0___state_v_total;
  reg p0_ctrl_cfg__4_hsync_pol;
  reg p0_ctrl_cfg__4_vsync_pol;
  reg [11:0] p0___state_v_total__1;
  reg [11:0] p0___state_h_total__1;
  reg [11:0] ____state_0;
  reg [11:0] ____state_1;
  reg [31:0] ____state_2;
  reg [98:0] ___ctrl_in_skid_reg;
  reg ___ctrl_in_valid_skid_reg;
  reg [98:0] ___ctrl_in_reg;
  reg ___ctrl_in_valid_reg;
  reg [59:0] ___sig_out_skid_reg;
  reg ___sig_out_valid_skid_reg;
  reg [59:0] ___sig_out_reg;
  reg ___sig_out_valid_reg;
  reg p1_inputs_valid;
  wire next_v_1_case_cmp;
  wire _sig_out_from_skid_rdy;
  wire _sig_out_valid_inv;
  wire __implicit_token__send_126__no_explicit_next_active;
  wire next_v_0_case_cmp;
  wire next_v__1_1_case_cmp;
  wire _sig_out_flop_rdy;
  wire ____state_1__no_explicit_next_active;
  wire nand_922;
  wire nor_923;
  wire and_924;
  wire active_outputs_ready_1;
  wire [1:0] ____state_0__next_value_predicates;
  wire [2:0] ____state_1__next_value_predicates;
  wire p1_stage_done;
  wire uge_931;
  wire ult_932;
  wire uge_933;
  wire ult_934;
  wire [2:0] one_hot_948;
  wire [3:0] one_hot_949;
  wire _ctrl_in_valid_or;
  wire stage_outputs_ready_0;
  wire __state_h_in_sync;
  wire __state_v_in_sync;
  wire p0_stage_done;
  wire __state_hs;
  wire __state_vs;
  wire [98:0] _ctrl_in_select;
  wire _ctrl_in_from_skid_rdy;
  wire _ctrl_in_to_is_not_rdy;
  wire _ctrl_in_valid_inv;
  wire _sig_out_to_is_not_rdy;
  wire [1:0] concat_976;
  wire ____state_0__at_most_one_next_value;
  wire reset_active__1;
  wire ____state_1__at_most_one_next_value;
  wire [97:0] ctrl_cfg__4;
  wire [1:0] concat_1041;
  wire [2:0] concat_1044;
  wire _ctrl_in_skid_data_load_en;
  wire _ctrl_in_skid_valid_set_zero;
  wire _ctrl_in_flop_rdy;
  wire _sig_out_skid_data_load_en;
  wire _sig_out_skid_valid_set_zero;
  wire or_1061;
  wire or_1062;
  wire or_1068;
  wire ctrl_enable;
  wire [11:0] ctrl_cfg__4_h_active;
  wire [11:0] ctrl_cfg__4_v_active;
  wire ctrl_cfg__4_hsync_pol;
  wire ctrl_cfg__4_vsync_pol;
  wire [11:0] one_hot_sel_1088;
  wire or_1089;
  wire [11:0] one_hot_sel_1090;
  wire or_1091;
  wire and_1209;
  wire [59:0] _sig_out_select;
  wire _sig_out_valid_or;
  wire _ctrl_in_skid_valid_load_en;
  wire _ctrl_in_load_en;
  wire _sig_out_skid_valid_load_en;
  wire [59:0] ___sig_out_buf;
  wire _sig_out_load_en;
  wire or_1102;
  wire [11:0] ctrl_cfg__4_h_fp;
  wire [11:0] ctrl_cfg__4_v_fp;
  wire [11:0] ctrl_cfg__4_h_sync;
  wire [11:0] ctrl_cfg__4_v_sync;
  wire [11:0] ctrl_cfg__4_v_bp;
  wire [11:0] ctrl_cfg__4_h_bp;

  assign next_v_1_case_cmp = ffi_add_273 >= p0___state_h_total__1;
  assign _sig_out_from_skid_rdy = ~___sig_out_valid_skid_reg;
  assign _sig_out_valid_inv = ~___sig_out_valid_reg;
  assign __implicit_token__send_126__no_explicit_next_active = ~p0_ctrl_enable;
  assign next_v_0_case_cmp = ~next_v_1_case_cmp;
  assign next_v__1_1_case_cmp = ffi_add_271 >= p0___state_v_total__1;
  assign _sig_out_flop_rdy = _sig_out_from_skid_rdy | _sig_out_valid_inv;
  assign ____state_1__no_explicit_next_active = ~(__implicit_token__send_126__no_explicit_next_active | next_v_1_case_cmp);
  assign nand_922 = ~(p0_ctrl_enable & next_v_0_case_cmp);
  assign nor_923 = ~(__implicit_token__send_126__no_explicit_next_active | next_v_0_case_cmp | next_v__1_1_case_cmp);
  assign and_924 = p0_ctrl_enable & next_v_1_case_cmp & next_v__1_1_case_cmp;
  assign active_outputs_ready_1 = _sig_out_flop_rdy | ~1'h1;
  assign ____state_0__next_value_predicates = {____state_1__no_explicit_next_active, nand_922};
  assign ____state_1__next_value_predicates = {__implicit_token__send_126__no_explicit_next_active, nor_923, and_924};
  assign p1_stage_done = p1_inputs_valid & active_outputs_ready_1;
  assign uge_931 = ____state_0 >= p0___state_h_sync_start;
  assign ult_932 = ____state_0 < p0___state_h_sync_end;
  assign uge_933 = ____state_1 >= p0_vsync_line;
  assign ult_934 = ____state_1 < p0___state_v_sync_end;
  assign one_hot_948 = {____state_0__next_value_predicates[1:0] == 2'h0, ____state_0__next_value_predicates[1] && !____state_0__next_value_predicates[0], ____state_0__next_value_predicates[0]};
  assign one_hot_949 = {____state_1__next_value_predicates[2:0] == 3'h0, ____state_1__next_value_predicates[2] && ____state_1__next_value_predicates[1:0] == 2'h0, ____state_1__next_value_predicates[1] && !____state_1__next_value_predicates[0], ____state_1__next_value_predicates[0]};
  assign _ctrl_in_valid_or = ___ctrl_in_valid_reg | ___ctrl_in_valid_skid_reg;
  assign stage_outputs_ready_0 = ~p1_inputs_valid | p1_stage_done;
  assign __state_h_in_sync = uge_931 & ult_932;
  assign __state_v_in_sync = uge_933 & ult_934;
  assign p0_stage_done = _ctrl_in_valid_or & stage_outputs_ready_0;
  assign __state_hs = p0_ctrl_cfg__4_hsync_pol ? __state_h_in_sync : ~(uge_931 & ult_932);
  assign __state_vs = p0_ctrl_cfg__4_vsync_pol ? __state_v_in_sync : ~(uge_933 & ult_934);
  assign _ctrl_in_select = ___ctrl_in_valid_skid_reg ? ___ctrl_in_skid_reg : ___ctrl_in_reg;
  assign _ctrl_in_from_skid_rdy = ~___ctrl_in_valid_skid_reg;
  assign _ctrl_in_to_is_not_rdy = ~p0_stage_done;
  assign _ctrl_in_valid_inv = ~___ctrl_in_valid_reg;
  assign _sig_out_to_is_not_rdy = ~_sig_out_rdy;
  assign concat_976 = {__implicit_token__send_126__no_explicit_next_active, p0_ctrl_enable};
  assign ____state_0__at_most_one_next_value = ____state_1__no_explicit_next_active == one_hot_948[1] & nand_922 == one_hot_948[0];
  assign reset_active__1 = ~rst_n;
  assign ____state_1__at_most_one_next_value = __implicit_token__send_126__no_explicit_next_active == one_hot_949[2] & nor_923 == one_hot_949[1] & and_924 == one_hot_949[0];
  assign ctrl_cfg__4 = _ctrl_in_select[97:0];
  assign concat_1041 = {p1_inputs_valid & ____state_1__no_explicit_next_active, p1_inputs_valid & nand_922};
  assign concat_1044 = {p1_inputs_valid & __implicit_token__send_126__no_explicit_next_active, p1_inputs_valid & nor_923, p1_inputs_valid & and_924};
  assign _ctrl_in_skid_data_load_en = ___ctrl_in_valid_reg & _ctrl_in_from_skid_rdy & _ctrl_in_to_is_not_rdy;
  assign _ctrl_in_skid_valid_set_zero = ___ctrl_in_valid_skid_reg & p0_stage_done;
  assign _ctrl_in_flop_rdy = _ctrl_in_from_skid_rdy | _ctrl_in_valid_inv;
  assign _sig_out_skid_data_load_en = ___sig_out_valid_reg & _sig_out_from_skid_rdy & _sig_out_to_is_not_rdy;
  assign _sig_out_skid_valid_set_zero = ___sig_out_valid_skid_reg & _sig_out_rdy;
  assign or_1061 = ~p1_stage_done | ____state_0__at_most_one_next_value;
  assign or_1062 = ~p1_stage_done | ____state_1__at_most_one_next_value;
  assign or_1068 = p0_stage_done;
  assign ctrl_enable = _ctrl_in_select[98:98];
  assign ctrl_cfg__4_h_active = ctrl_cfg__4[97:86];
  assign ctrl_cfg__4_v_active = ctrl_cfg__4[49:38];
  assign ctrl_cfg__4_hsync_pol = ctrl_cfg__4[1:1];
  assign ctrl_cfg__4_vsync_pol = ctrl_cfg__4[0:0];
  assign one_hot_sel_1088 = 12'h000 & {12{concat_1041[0]}} | ffi_add_273 & {12{concat_1041[1]}};
  assign or_1089 = p1_stage_done & ____state_1__no_explicit_next_active | p1_stage_done & nand_922;
  assign one_hot_sel_1090 = 12'h000 & {12{concat_1044[0]}} | ffi_add_271 & {12{concat_1044[1]}} | p0_vsync_line & {12{concat_1044[2]}};
  assign or_1091 = p1_stage_done & __implicit_token__send_126__no_explicit_next_active | p1_stage_done & nor_923 | p1_stage_done & and_924;
  assign and_1209 = p1_stage_done & p0_ctrl_enable & ____state_0 == ffi_add_238 & ____state_1 == ffi_add_239;
  assign _sig_out_select = ___sig_out_valid_skid_reg ? ___sig_out_skid_reg : ___sig_out_reg;
  assign _sig_out_valid_or = ___sig_out_valid_reg | ___sig_out_valid_skid_reg;
  assign _ctrl_in_skid_valid_load_en = _ctrl_in_skid_data_load_en | _ctrl_in_skid_valid_set_zero;
  assign _ctrl_in_load_en = _ctrl_in_vld & _ctrl_in_flop_rdy;
  assign _sig_out_skid_valid_load_en = _sig_out_skid_data_load_en | _sig_out_skid_valid_set_zero;
  assign ___sig_out_buf = {____state_0 & {12{p0_ctrl_enable}}, ____state_1 & {12{concat_976[0]}} | p0_vsync_line & {12{concat_976[1]}}, ____state_0 < p0_ctrl_cfg__4_h_active & ____state_1 < p0_ctrl_cfg__4_v_active & p0_ctrl_enable, p0_ctrl_enable & __state_hs | ~(p0_ctrl_enable | p0_ctrl_cfg__4_hsync_pol), p0_ctrl_enable & __state_vs | ~(p0_ctrl_enable | p0_ctrl_cfg__4_vsync_pol), ____state_0 == 12'h000 & ____state_1 == p0_vsync_line & p0_ctrl_enable, ____state_2};
  assign _sig_out_load_en = p1_inputs_valid & _sig_out_flop_rdy;
  assign or_1102 = p0_stage_done | p1_stage_done;
  assign ctrl_cfg__4_h_fp = ctrl_cfg__4[85:74];
  assign ctrl_cfg__4_v_fp = ctrl_cfg__4[37:26];
  assign ctrl_cfg__4_h_sync = ctrl_cfg__4[73:62];
  assign ctrl_cfg__4_v_sync = ctrl_cfg__4[25:14];
  assign ctrl_cfg__4_v_bp = ctrl_cfg__4[13:2];
  assign ctrl_cfg__4_h_bp = ctrl_cfg__4[61:50];
  always @ (posedge clk) begin
    p0_vsync_line <= or_1068 ? vsync_line : p0_vsync_line;
    p0_ctrl_enable <= or_1068 ? ctrl_enable : p0_ctrl_enable;
    p0_ctrl_cfg__4_h_active <= or_1068 ? ctrl_cfg__4_h_active : p0_ctrl_cfg__4_h_active;
    p0_ctrl_cfg__4_v_active <= or_1068 ? ctrl_cfg__4_v_active : p0_ctrl_cfg__4_v_active;
    p0___state_h_sync_start <= or_1068 ? __state_h_sync_start : p0___state_h_sync_start;
    p0___state_h_sync_end <= or_1068 ? __state_h_sync_end : p0___state_h_sync_end;
    p0___state_v_sync_end <= or_1068 ? __state_v_sync_end : p0___state_v_sync_end;
    p0___state_h_total <= or_1068 ? __state_h_total : p0___state_h_total;
    p0___state_v_total <= or_1068 ? __state_v_total : p0___state_v_total;
    p0_ctrl_cfg__4_hsync_pol <= or_1068 ? ctrl_cfg__4_hsync_pol : p0_ctrl_cfg__4_hsync_pol;
    p0_ctrl_cfg__4_vsync_pol <= or_1068 ? ctrl_cfg__4_vsync_pol : p0_ctrl_cfg__4_vsync_pol;
    p0___state_v_total__1 <= or_1068 ? __state_v_total__1 : p0___state_v_total__1;
    p0___state_h_total__1 <= or_1068 ? __state_h_total__1 : p0___state_h_total__1;
    ___ctrl_in_skid_reg <= _ctrl_in_skid_data_load_en ? ___ctrl_in_reg : ___ctrl_in_skid_reg;
    ___ctrl_in_reg <= _ctrl_in_load_en ? _ctrl_in : ___ctrl_in_reg;
    ___sig_out_skid_reg <= _sig_out_skid_data_load_en ? ___sig_out_reg : ___sig_out_skid_reg;
    ___sig_out_reg <= _sig_out_load_en ? ___sig_out_buf : ___sig_out_reg;
  end
  always @ (posedge clk) begin
    if (!rst_n) begin
      ____state_0 <= 12'h000;
      ____state_1 <= 12'h1ea;
      ____state_2 <= 32'h0000_0000;
      ___ctrl_in_valid_skid_reg <= 1'h0;
      ___ctrl_in_valid_reg <= 1'h0;
      ___sig_out_valid_skid_reg <= 1'h0;
      ___sig_out_valid_reg <= 1'h0;
      p1_inputs_valid <= 1'h0;
    end else begin
      ____state_0 <= or_1089 ? one_hot_sel_1088 : ____state_0;
      ____state_1 <= or_1091 ? one_hot_sel_1090 : ____state_1;
      ____state_2 <= and_1209 ? ffi_add_136 : ____state_2;
      ___ctrl_in_valid_skid_reg <= _ctrl_in_skid_valid_load_en ? _ctrl_in_from_skid_rdy : ___ctrl_in_valid_skid_reg;
      ___ctrl_in_valid_reg <= _ctrl_in_flop_rdy ? _ctrl_in_vld : ___ctrl_in_valid_reg;
      ___sig_out_valid_skid_reg <= _sig_out_skid_valid_load_en ? _sig_out_from_skid_rdy : ___sig_out_valid_skid_reg;
      ___sig_out_valid_reg <= _sig_out_flop_rdy ? p1_inputs_valid : ___sig_out_valid_reg;
      p1_inputs_valid <= or_1102 ? p0_stage_done : p1_inputs_valid;
    end
  end
  // ===== Instantiations
  am_add #(.W(12)) __am_add_12_ffi_add_273_inst (.a(____state_0), .b(12'h001), .ci(1'b0), .s(ffi_add_273), .co());
  am_add #(.W(12)) __am_add_12_ffi_add_271_inst (.a(____state_1), .b(12'h001), .ci(1'b0), .s(ffi_add_271), .co());
  am_add #(.W(12)) __am_add_12_ffi_add_238_inst (.a(p0___state_h_total), .b(12'hfff), .ci(1'b0), .s(ffi_add_238), .co());
  am_add #(.W(12)) __am_add_12_ffi_add_239_inst (.a(p0___state_v_total), .b(12'hfff), .ci(1'b0), .s(ffi_add_239), .co());
  am_add #(.W(12)) __am_add_12___state_h_sync_start_inst (.a(ctrl_cfg__4_h_active), .b(ctrl_cfg__4_h_fp), .ci(1'b0), .s(__state_h_sync_start), .co());
  am_add #(.W(12)) __am_add_12_vsync_line_inst (.a(ctrl_cfg__4_v_active), .b(ctrl_cfg__4_v_fp), .ci(1'b0), .s(vsync_line), .co());
  am_add #(.W(12)) __am_add_12___state_h_sync_end_inst (.a(__state_h_sync_start), .b(ctrl_cfg__4_h_sync), .ci(1'b0), .s(__state_h_sync_end), .co());
  am_add #(.W(12)) __am_add_12___state_v_sync_end_inst (.a(vsync_line), .b(ctrl_cfg__4_v_sync), .ci(1'b0), .s(__state_v_sync_end), .co());
  am_add #(.W(12)) __am_add_12___state_v_total_associative_element__1_inst (.a(ctrl_cfg__4_v_sync), .b(ctrl_cfg__4_v_bp), .ci(1'b0), .s(__state_v_total_associative_element__1), .co());
  am_add #(.W(12)) __am_add_12___state_h_total_associative_element__1_inst (.a(ctrl_cfg__4_h_sync), .b(ctrl_cfg__4_h_bp), .ci(1'b0), .s(__state_h_total_associative_element__1), .co());
  am_add #(.W(12)) __am_add_12___state_h_total_inst (.a(__state_h_sync_end), .b(ctrl_cfg__4_h_bp), .ci(1'b0), .s(__state_h_total), .co());
  am_add #(.W(12)) __am_add_12___state_v_total_inst (.a(__state_v_sync_end), .b(ctrl_cfg__4_v_bp), .ci(1'b0), .s(__state_v_total), .co());
  am_add #(.W(12)) __am_add_12___state_v_total__1_inst (.a(vsync_line), .b(__state_v_total_associative_element__1), .ci(1'b0), .s(__state_v_total__1), .co());
  am_add #(.W(12)) __am_add_12___state_h_total__1_inst (.a(__state_h_sync_start), .b(__state_h_total_associative_element__1), .ci(1'b0), .s(__state_h_total__1), .co());
  am_add #(.W(32)) __am_add_32_ffi_add_136_inst (.a(____state_2), .b(32'h0000_0001), .ci(1'b0), .s(ffi_add_136), .co());
  assign _ctrl_in_rdy = _ctrl_in_flop_rdy;
  assign _sig_out = _sig_out_select;
  assign _sig_out_vld = _sig_out_valid_or;
  wire unused_ok = &{1'b0, reset_active__1};

endmodule
`default_nettype wire
