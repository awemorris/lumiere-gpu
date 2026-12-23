/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_frontend_core: XLS-generated Base RTL (Stage 2, Verilog-2005, arith-lint = 0).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp_frontend_core(
  input wire clk,
  input wire rst_n,
  input wire [129:0] _cmd_in,
  input wire _cmd_in_vld,
  input wire _disp_out_rdy,
  output wire _cmd_in_rdy,
  output wire [104:0] _disp_out,
  output wire _disp_out_vld
);
  wire literal_2086[0:7];
  assign literal_2086[0] = 1'h0;
  assign literal_2086[1] = 1'h0;
  assign literal_2086[2] = 1'h0;
  assign literal_2086[3] = 1'h0;
  assign literal_2086[4] = 1'h0;
  assign literal_2086[5] = 1'h0;
  assign literal_2086[6] = 1'h0;
  assign literal_2086[7] = 1'h1;
  wire [3:0] literal_2092[0:7];
  assign literal_2092[0] = 4'h0;
  assign literal_2092[1] = 4'h1;
  assign literal_2092[2] = 4'h2;
  assign literal_2092[3] = 4'h3;
  assign literal_2092[4] = 4'h4;
  assign literal_2092[5] = 4'h5;
  assign literal_2092[6] = 4'h6;
  assign literal_2092[7] = 4'h8;
  wire literal_2140[0:7];
  assign literal_2140[0] = 1'h0;
  assign literal_2140[1] = 1'h0;
  assign literal_2140[2] = 1'h1;
  assign literal_2140[3] = 1'h0;
  assign literal_2140[4] = 1'h0;
  assign literal_2140[5] = 1'h0;
  assign literal_2140[6] = 1'h0;
  assign literal_2140[7] = 1'h0;
  wire literal_2141[0:7];
  assign literal_2141[0] = 1'h0;
  assign literal_2141[1] = 1'h0;
  assign literal_2141[2] = 1'h0;
  assign literal_2141[3] = 1'h1;
  assign literal_2141[4] = 1'h0;
  assign literal_2141[5] = 1'h0;
  assign literal_2141[6] = 1'h0;
  assign literal_2141[7] = 1'h0;
  wire literal_2142[0:7];
  assign literal_2142[0] = 1'h0;
  assign literal_2142[1] = 1'h0;
  assign literal_2142[2] = 1'h0;
  assign literal_2142[3] = 1'h0;
  assign literal_2142[4] = 1'h1;
  assign literal_2142[5] = 1'h0;
  assign literal_2142[6] = 1'h0;
  assign literal_2142[7] = 1'h0;
  wire literal_2143[0:7];
  assign literal_2143[0] = 1'h0;
  assign literal_2143[1] = 1'h1;
  assign literal_2143[2] = 1'h0;
  assign literal_2143[3] = 1'h0;
  assign literal_2143[4] = 1'h0;
  assign literal_2143[5] = 1'h0;
  assign literal_2143[6] = 1'h0;
  assign literal_2143[7] = 1'h0;
  wire literal_2144[0:7];
  assign literal_2144[0] = 1'h0;
  assign literal_2144[1] = 1'h0;
  assign literal_2144[2] = 1'h0;
  assign literal_2144[3] = 1'h0;
  assign literal_2144[4] = 1'h0;
  assign literal_2144[5] = 1'h1;
  assign literal_2144[6] = 1'h0;
  assign literal_2144[7] = 1'h0;
  wire literal_2145[0:7];
  assign literal_2145[0] = 1'h0;
  assign literal_2145[1] = 1'h0;
  assign literal_2145[2] = 1'h0;
  assign literal_2145[3] = 1'h0;
  assign literal_2145[4] = 1'h0;
  assign literal_2145[5] = 1'h0;
  assign literal_2145[6] = 1'h1;
  assign literal_2145[7] = 1'h0;
  wire [31:0] rptr_inv;
  wire [31:0] csa_sum;
  wire [31:0] csa_carry;
  wire [31:0] ffi_add_789;
  wire [31:0] ffi_sub_790;
  wire [8:0] total_dw;
  wire [31:0] sum;
  wire [31:0] ffi_sub_797;
  wire [29:0] ffi_add_1155;
  reg p0_cmd_halt;
  reg p0_cmd_has_cpu;
  reg p0_ugt_262;
  reg p0_nor_699;
  reg [5:0] p0_hdr_op__2;
  reg [7:0] p0_hdr_tag__3;
  reg p0_eq_743;
  reg p0_eq_757;
  reg [8:0] p0_total_dw;
  reg p0_eq_785;
  reg p0_bit_slice_907;
  reg p0_bit_slice_908;
  reg [31:0] p0___state_0__1;
  reg [31:0] p0_next_rptr;
  reg [31:0] p0_fetch_addr;
  reg [31:0] ____state_0;
  reg [129:0] ___cmd_in_skid_reg;
  reg ___cmd_in_valid_skid_reg;
  reg [129:0] ___cmd_in_reg;
  reg ___cmd_in_valid_reg;
  reg [104:0] ___disp_out_skid_reg;
  reg ___disp_out_valid_skid_reg;
  reg [104:0] ___disp_out_reg;
  reg ___disp_out_valid_reg;
  reg p1_inputs_valid;
  wire [129:0] _cmd_in_select;
  wire [31:0] cmd_ring_size__1;
  wire [31:0] cmd_wptr;
  wire next_rptr_1_case_cmp;
  wire next_rptr_0_case_cmp;
  wire [31:0] sign_ext_2082;
  wire [3:0] sign_ext_2085;
  wire cmd_halt;
  wire eq_2098;
  wire ugt_2099;
  wire flt;
  wire nor_2110;
  wire uge_2111;
  wire _disp_out_from_skid_rdy;
  wire _disp_out_valid_inv;
  wire [3:0] unit;
  wire [3:0] CP_UNIT_FAULT;
  wire or_2107;
  wire fault;
  wire and_2120;
  wire _disp_out_flop_rdy;
  wire [3:0] sign_ext_2119;
  wire and_2130;
  wire and_2131;
  wire and_2132;
  wire active_outputs_ready_1;
  wire [2:0] ____state_0__next_value_predicates;
  wire p1_stage_done;
  wire [3:0] and_2138;
  wire [1:0] and_2147;
  wire [3:0] one_hot_2166;
  wire _cmd_in_valid_or;
  wire stage_outputs_ready_0;
  wire k_blt;
  wire k_draw;
  wire k_cs;
  wire w_st;
  wire i_fnce;
  wire w_idle;
  wire p0_stage_done;
  wire nor_2171;
  wire __implicit_token__send_256__no_explicit_next_active;
  wire dec_fault;
  wire __implicit_token__send_313__no_explicit_next_active;
  wire [31:0] cmd_dword0;
  wire [31:0] cmd_ring_base;
  wire _cmd_in_from_skid_rdy;
  wire _cmd_in_to_is_not_rdy;
  wire _cmd_in_valid_inv;
  wire _disp_out_to_is_not_rdy;
  wire [1:0] concat_2208;
  wire ____state_0__at_most_one_next_value;
  wire reset_active__1;
  wire [1:0] hdr_pkt_class__2;
  wire [1:0] GHCI_PKT_CLASS_V;
  wire [1:0] GHCI_PKT_CLASS_PAD;
  wire [2:0] concat_2267;
  wire _cmd_in_skid_data_load_en;
  wire _cmd_in_skid_valid_set_zero;
  wire _cmd_in_flop_rdy;
  wire _disp_out_skid_data_load_en;
  wire _disp_out_skid_valid_set_zero;
  wire [7:0] hdr_payload_dwords;
  wire or_2282;
  wire or_2291;
  wire cmd_has_cpu;
  wire [5:0] hdr_op__2;
  wire [7:0] hdr_tag__3;
  wire eq_2300;
  wire eq_2302;
  wire bit_slice_2306;
  wire bit_slice_2308;
  wire [31:0] next_rptr;
  wire [31:0] fetch_addr;
  wire [31:0] one_hot_sel_2315;
  wire or_2316;
  wire [104:0] _disp_out_select;
  wire _disp_out_valid_or;
  wire _cmd_in_skid_valid_load_en;
  wire _cmd_in_load_en;
  wire _disp_out_skid_valid_load_en;
  wire [104:0] ___disp_out_buf;
  wire _disp_out_load_en;
  wire wptr_lt_rptr;
  wire ugt_nowrap;
  wire ugt_wrap;
  wire or_2325;

  assign _cmd_in_select = ___cmd_in_valid_skid_reg ? ___cmd_in_skid_reg : ___cmd_in_reg;
  assign cmd_ring_size__1 = _cmd_in_select[97:66];
  assign cmd_wptr = _cmd_in_select[65:34];
  assign next_rptr_1_case_cmp = cmd_ring_size__1 == 32'h0000_0000;
  assign next_rptr_0_case_cmp = ~next_rptr_1_case_cmp;
  assign sign_ext_2082 = {32{next_rptr_0_case_cmp}};
  assign ugt_nowrap = (ffi_sub_790[31:9] == 23'h00_0000) & (total_dw > ffi_sub_790[8:0]);
  assign ugt_wrap   = (ffi_add_789[31:9] == 23'h00_0000) & (total_dw > ffi_add_789[8:0]);
  assign sign_ext_2085 = {4{p0_cmd_has_cpu}};
  assign cmd_halt = _cmd_in_select[0:0];
  assign eq_2098 = ____state_0 == cmd_wptr;
  assign ugt_2099 = next_rptr_1_case_cmp ? 1'b1 : (wptr_lt_rptr ? ugt_wrap : ugt_nowrap);
  assign flt = literal_2086[p0_hdr_op__2 > 6'h07 ? 3'h7 : p0_hdr_op__2[2:0]];
  assign nor_2110 = ~(cmd_halt | eq_2098 | ugt_2099);
  assign uge_2111 = sum >= cmd_ring_size__1;
  assign _disp_out_from_skid_rdy = ~___disp_out_valid_skid_reg;
  assign _disp_out_valid_inv = ~___disp_out_valid_reg;
  assign unit = literal_2092[p0_hdr_op__2 > 6'h07 ? 3'h7 : p0_hdr_op__2[2:0]];
  assign CP_UNIT_FAULT = 4'h8;
  assign or_2107 = p0_bit_slice_907 | flt;
  assign fault = ~p0_cmd_has_cpu;
  assign and_2120 = nor_2110 & next_rptr_0_case_cmp;
  assign _disp_out_flop_rdy = _disp_out_from_skid_rdy | _disp_out_valid_inv;
  assign sign_ext_2119 = {4{~p0_eq_757}};
  assign and_2130 = nor_2110 & next_rptr_1_case_cmp;
  assign and_2131 = and_2120 & ~uge_2111;
  assign and_2132 = and_2120 & uge_2111;
  assign active_outputs_ready_1 = _disp_out_flop_rdy | ~1'h1;
  assign ____state_0__next_value_predicates = {and_2130, and_2131, and_2132};
  assign p1_stage_done = p1_inputs_valid & active_outputs_ready_1;
  assign and_2138 = (p0_eq_743 ? {~sign_ext_2085[3], sign_ext_2085[2:0]} : (p0_bit_slice_907 ? CP_UNIT_FAULT : unit)) & sign_ext_2119;
  assign and_2147 = (p0_eq_743 ? {1'h0, fault} : {or_2107, 1'h0}) & sign_ext_2119[2:1];
  assign one_hot_2166 = {____state_0__next_value_predicates[2:0] == 3'h0, ____state_0__next_value_predicates[2] && ____state_0__next_value_predicates[1:0] == 2'h0, ____state_0__next_value_predicates[1] && !____state_0__next_value_predicates[0], ____state_0__next_value_predicates[0]};
  assign _cmd_in_valid_or = ___cmd_in_valid_reg | ___cmd_in_valid_skid_reg;
  assign stage_outputs_ready_0 = ~p1_inputs_valid | p1_stage_done;
  assign k_blt = literal_2140[p0_hdr_op__2 > 6'h07 ? 3'h7 : p0_hdr_op__2[2:0]];
  assign k_draw = literal_2141[p0_hdr_op__2 > 6'h07 ? 3'h7 : p0_hdr_op__2[2:0]];
  assign k_cs = literal_2142[p0_hdr_op__2 > 6'h07 ? 3'h7 : p0_hdr_op__2[2:0]];
  assign w_st = literal_2143[p0_hdr_op__2 > 6'h07 ? 3'h7 : p0_hdr_op__2[2:0]];
  assign i_fnce = literal_2144[p0_hdr_op__2 > 6'h07 ? 3'h7 : p0_hdr_op__2[2:0]];
  assign w_idle = literal_2145[p0_hdr_op__2 > 6'h07 ? 3'h7 : p0_hdr_op__2[2:0]];
  assign p0_stage_done = _cmd_in_valid_or & stage_outputs_ready_0;
  assign nor_2171 = ~(p0_cmd_halt | p0_eq_785 | ~p0_ugt_262);
  assign __implicit_token__send_256__no_explicit_next_active = ~(p0_cmd_halt | p0_eq_785);
  assign dec_fault = ~(p0_eq_757 | ~(p0_eq_743 ? fault : or_2107));
  assign __implicit_token__send_313__no_explicit_next_active = p0_cmd_halt | p0_eq_785 | p0_ugt_262;
  assign cmd_dword0 = _cmd_in_select[33:2];
  assign cmd_ring_base = _cmd_in_select[129:98];
  assign _cmd_in_from_skid_rdy = ~___cmd_in_valid_skid_reg;
  assign _cmd_in_to_is_not_rdy = ~p0_stage_done;
  assign _cmd_in_valid_inv = ~___cmd_in_valid_reg;
  assign _disp_out_to_is_not_rdy = ~_disp_out_rdy;
  assign concat_2208 = {__implicit_token__send_313__no_explicit_next_active, p0_nor_699};
  assign ____state_0__at_most_one_next_value = and_2130 == one_hot_2166[2] & and_2131 == one_hot_2166[1] & and_2132 == one_hot_2166[0];
  assign reset_active__1 = ~rst_n;
  assign hdr_pkt_class__2 = cmd_dword0[31:30];
  assign GHCI_PKT_CLASS_V = 2'h2;
  assign GHCI_PKT_CLASS_PAD = 2'h3;
  assign concat_2267 = {_cmd_in_valid_or & and_2130, _cmd_in_valid_or & and_2131, _cmd_in_valid_or & and_2132};
  assign _cmd_in_skid_data_load_en = ___cmd_in_valid_reg & _cmd_in_from_skid_rdy & _cmd_in_to_is_not_rdy;
  assign _cmd_in_skid_valid_set_zero = ___cmd_in_valid_skid_reg & p0_stage_done;
  assign _cmd_in_flop_rdy = _cmd_in_from_skid_rdy | _cmd_in_valid_inv;
  assign _disp_out_skid_data_load_en = ___disp_out_valid_reg & _disp_out_from_skid_rdy & _disp_out_to_is_not_rdy;
  assign _disp_out_skid_valid_set_zero = ___disp_out_valid_skid_reg & _disp_out_rdy;
  assign hdr_payload_dwords = cmd_dword0[7:0];
  assign or_2282 = _cmd_in_to_is_not_rdy | ____state_0__at_most_one_next_value;
  assign or_2291 = p0_stage_done;
  assign cmd_has_cpu = _cmd_in_select[1:1];
  assign hdr_op__2 = cmd_dword0[29:24];
  assign hdr_tag__3 = cmd_dword0[23:16];
  assign eq_2300 = hdr_pkt_class__2 == GHCI_PKT_CLASS_V;
  assign eq_2302 = hdr_pkt_class__2 == GHCI_PKT_CLASS_PAD;
  assign bit_slice_2306 = cmd_dword0[30];
  assign bit_slice_2308 = cmd_dword0[31];
  assign next_rptr = (uge_2111 ? ffi_sub_797 : sum) & sign_ext_2082;
  assign fetch_addr = {ffi_add_1155, cmd_ring_base[1:0]};
  assign one_hot_sel_2315 = next_rptr;
  assign or_2316 = p0_stage_done & nor_2110;
  assign _disp_out_select = ___disp_out_valid_skid_reg ? ___disp_out_skid_reg : ___disp_out_reg;
  assign _disp_out_valid_or = ___disp_out_valid_reg | ___disp_out_valid_skid_reg;
  assign _cmd_in_skid_valid_load_en = _cmd_in_skid_data_load_en | _cmd_in_skid_valid_set_zero;
  assign _cmd_in_load_en = _cmd_in_vld & _cmd_in_flop_rdy;
  assign _disp_out_skid_valid_load_en = _disp_out_skid_data_load_en | _disp_out_skid_valid_set_zero;
  assign ___disp_out_buf = {__implicit_token__send_256__no_explicit_next_active, {p0_nor_699 & and_2138[3] | nor_2171, and_2138[2:0] & {3{p0_nor_699}}}, p0_hdr_op__2 & {6{__implicit_token__send_256__no_explicit_next_active}}, p0_hdr_tag__3 & {8{__implicit_token__send_256__no_explicit_next_active}}, p0_total_dw & {9{__implicit_token__send_256__no_explicit_next_active}}, ~(p0_bit_slice_907 | p0_bit_slice_908 | ~k_blt) & __implicit_token__send_256__no_explicit_next_active, ~(p0_bit_slice_907 | p0_bit_slice_908 | ~k_draw) & __implicit_token__send_256__no_explicit_next_active, ~(p0_bit_slice_907 | p0_bit_slice_908 | ~k_cs) & __implicit_token__send_256__no_explicit_next_active, ~(p0_bit_slice_907 | p0_bit_slice_908 | ~w_st) & __implicit_token__send_256__no_explicit_next_active, ~(p0_bit_slice_907 | p0_bit_slice_908 | ~i_fnce) & __implicit_token__send_256__no_explicit_next_active, ~(p0_bit_slice_907 | p0_bit_slice_908 | ~w_idle) & __implicit_token__send_256__no_explicit_next_active, ~(~p0_eq_757 | p0_cmd_halt | p0_eq_785), p0_eq_743 & p0_cmd_has_cpu & __implicit_token__send_256__no_explicit_next_active, p0_nor_699 & dec_fault | nor_2171, {1'h0, and_2147[1] & p0_nor_699, p0_nor_699 & and_2147[0] | nor_2171, nor_2171}, p0_next_rptr & {32{concat_2208[0]}} | p0___state_0__1 & {32{concat_2208[1]}}, p0_fetch_addr};
  assign _disp_out_load_en = p1_inputs_valid & _disp_out_flop_rdy;
  assign or_2325 = p0_stage_done | p1_stage_done;
  always @ (posedge clk) begin
    p0_cmd_halt <= or_2291 ? cmd_halt : p0_cmd_halt;
    p0_cmd_has_cpu <= or_2291 ? cmd_has_cpu : p0_cmd_has_cpu;
    p0_ugt_262 <= or_2291 ? ugt_2099 : p0_ugt_262;
    p0_nor_699 <= or_2291 ? nor_2110 : p0_nor_699;
    p0_hdr_op__2 <= or_2291 ? hdr_op__2 : p0_hdr_op__2;
    p0_hdr_tag__3 <= or_2291 ? hdr_tag__3 : p0_hdr_tag__3;
    p0_eq_743 <= or_2291 ? eq_2300 : p0_eq_743;
    p0_eq_757 <= or_2291 ? eq_2302 : p0_eq_757;
    p0_total_dw <= or_2291 ? total_dw : p0_total_dw;
    p0_eq_785 <= or_2291 ? eq_2098 : p0_eq_785;
    p0_bit_slice_907 <= or_2291 ? bit_slice_2306 : p0_bit_slice_907;
    p0_bit_slice_908 <= or_2291 ? bit_slice_2308 : p0_bit_slice_908;
    p0___state_0__1 <= or_2291 ? ____state_0 : p0___state_0__1;
    p0_next_rptr <= or_2291 ? next_rptr : p0_next_rptr;
    p0_fetch_addr <= or_2291 ? fetch_addr : p0_fetch_addr;
    ___cmd_in_skid_reg <= _cmd_in_skid_data_load_en ? ___cmd_in_reg : ___cmd_in_skid_reg;
    ___cmd_in_reg <= _cmd_in_load_en ? _cmd_in : ___cmd_in_reg;
    ___disp_out_skid_reg <= _disp_out_skid_data_load_en ? ___disp_out_reg : ___disp_out_skid_reg;
    ___disp_out_reg <= _disp_out_load_en ? ___disp_out_buf : ___disp_out_reg;
  end
  always @ (posedge clk) begin
    if (!rst_n) begin
      ____state_0 <= 32'h0000_0000;
      ___cmd_in_valid_skid_reg <= 1'h0;
      ___cmd_in_valid_reg <= 1'h0;
      ___disp_out_valid_skid_reg <= 1'h0;
      ___disp_out_valid_reg <= 1'h0;
      p1_inputs_valid <= 1'h0;
    end else begin
      ____state_0 <= or_2316 ? one_hot_sel_2315 : ____state_0;
      ___cmd_in_valid_skid_reg <= _cmd_in_skid_valid_load_en ? _cmd_in_from_skid_rdy : ___cmd_in_valid_skid_reg;
      ___cmd_in_valid_reg <= _cmd_in_flop_rdy ? _cmd_in_vld : ___cmd_in_valid_reg;
      ___disp_out_valid_skid_reg <= _disp_out_skid_valid_load_en ? _disp_out_from_skid_rdy : ___disp_out_valid_skid_reg;
      ___disp_out_valid_reg <= _disp_out_flop_rdy ? p1_inputs_valid : ___disp_out_valid_reg;
      p1_inputs_valid <= or_2325 ? p0_stage_done : p1_inputs_valid;
    end
  end
  // ===== Instantiations
  assign rptr_inv = ~____state_0;
  assign csa_sum = cmd_ring_size__1 ^ cmd_wptr ^ rptr_inv;
  assign csa_carry = (cmd_ring_size__1 & cmd_wptr) | (cmd_wptr & rptr_inv) | (cmd_ring_size__1 & rptr_inv);
  am_add #(.W(32)) __am_add_32_ffi_add_789_inst (.a(csa_sum), .b({csa_carry[30:0], 1'b0}), .ci(1'b1), .s(ffi_add_789), .co());
  am_sub #(.W(32)) __am_sub_32_ffi_sub_790_inst (.a(cmd_wptr), .b(____state_0), .bi(1'b0), .d(ffi_sub_790), .bo(wptr_lt_rptr));
  am_add #(.W(9)) __am_add_9_total_dw_inst (.a({1'h0, hdr_payload_dwords}), .b(9'h001), .ci(1'b0), .s(total_dw), .co());
  am_add #(.W(32)) __am_add_32_sum_inst (.a(____state_0), .b({24'h00_0000, hdr_payload_dwords}), .ci(1'b1), .s(sum), .co());
  am_sub #(.W(32)) __am_sub_32_ffi_sub_797_inst (.a(sum), .b(cmd_ring_size__1), .bi(1'b0), .d(ffi_sub_797), .bo());
  am_add #(.W(30)) __am_add_30_ffi_add_1155_inst (.a(cmd_ring_base[31:2]), .b(____state_0[29:0]), .ci(1'b0), .s(ffi_add_1155), .co());
  assign _cmd_in_rdy = _cmd_in_flop_rdy;
  assign _disp_out = _disp_out_select;
  assign _disp_out_vld = _disp_out_valid_or;
  wire unused_ok = &{1'b0, reset_active__1, csa_carry[31]};

endmodule
`default_nettype wire
