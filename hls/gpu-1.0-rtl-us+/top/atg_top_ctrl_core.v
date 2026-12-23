/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_top_ctrl_core: XLS-generated Base RTL (Stage 2, Verilog-2005, arith-lint = 0).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_top_ctrl_core(
  input wire clk,
  input wire rst_n,
  input wire [139:0] _in_ch,
  input wire _in_ch_vld,
  input wire _out_ch_rdy,
  output wire _in_ch_rdy,
  output wire [394:0] _out_ch,
  output wire _out_ch_vld
);
  function automatic [1:0] priority_sel_2b_3way (input reg [2:0] sel, input reg [1:0] case0, input reg [1:0] case1, input reg [1:0] case2, input reg [1:0] default_value);
    begin
      casez (sel)
        3'b??1: begin
          priority_sel_2b_3way = case0;
        end
        3'b?10: begin
          priority_sel_2b_3way = case1;
        end
        3'b100: begin
          priority_sel_2b_3way = case2;
        end
        3'b000: begin
          priority_sel_2b_3way = default_value;
        end
        default: begin
          // Propagate X
          priority_sel_2b_3way = 2'dx;
        end
      endcase
    end
  endfunction
  wire [74:0] literal_2643[0:3];
  assign literal_2643[0] = {1'h0, 6'h00, 4'h0, 16'h0000, 16'h0000, 32'h0000_0000};
  assign literal_2643[1] = {1'h0, 6'h00, 4'h0, 16'h0000, 16'h0000, 32'h0000_0000};
  assign literal_2643[2] = {1'h0, 6'h00, 4'h0, 16'h0000, 16'h0000, 32'h0000_0000};
  assign literal_2643[3] = {1'h0, 6'h00, 4'h0, 16'h0000, 16'h0000, 32'h0000_0000};
  wire [31:0] ffi_add_899;
  wire [1:0] next_ptr;
  reg [3:0] p0_inp_dispatch_pkt_tile_mask__1;
  reg p0_any;
  reg [1:0] p0_idx;
  reg p0_inp_core_rst__2;
  reg [5:0] p0_tuple_index_853;
  reg [15:0] p0_tuple_index_855;
  reg [15:0] p0_tuple_index_856;
  reg [31:0] p0_tuple_index_858;
  reg p0_inp_unit_busy_blt_busy__2;
  reg p0_inp_unit_busy_vf_busy__2;
  reg p0_inp_unit_busy_rx_busy__2;
  reg p0_inp_unit_busy_tu_busy__2;
  reg p0_inp_unit_busy_rop_busy__2;
  reg p0_inp_unit_busy_su_busy__2;
  reg p0_inp_unit_busy_sa_busy__2;
  reg [12:0] p0_next_enable;
  reg p0_inp_unit_busy_running__1;
  reg p0_inp_unit_busy_halted__1;
  reg p0_inp_unit_busy_faulted__1;
  reg p0_inp_unit_busy_mc_idle__1;
  reg p0_inp_unit_busy_ring_empty__1;
  reg p0_inp_unit_busy_mem_ready__1;
  reg p0_inp_unit_busy_axi_stuck__1;
  reg p0_inp_unit_busy_quiesce__1;
  reg p0_and_960;
  reg p0_and_961;
  reg p0_next_count_0_case_cmp;
  reg [12:0] p0_next_status;
  reg [12:0] ____state_0;
  reg [12:0] ____state_1;
  reg ____state_2;
  reg [1:0] ____state_3;
  reg [31:0] ____state_4;
  reg [139:0] ___in_ch_skid_reg;
  reg ___in_ch_valid_skid_reg;
  reg [139:0] ___in_ch_reg;
  reg ___in_ch_valid_reg;
  reg [394:0] ___out_ch_skid_reg;
  reg ___out_ch_valid_skid_reg;
  reg [394:0] ___out_ch_reg;
  reg ___out_ch_valid_reg;
  reg p1_inputs_valid;
  wire [139:0] _in_ch_select;
  wire [74:0] inp_dispatch_pkt__1;
  wire inp_dispatch_pkt_valid__1;
  wire inp_core_rst__2;
  wire [3:0] inp_dispatch_pkt_tile_mask__1;
  wire [3:0] inp_tile_avail__1;
  wire _out_ch_from_skid_rdy;
  wire _out_ch_valid_inv;
  wire next_count_0_case_cmp;
  wire route_dispatched;
  wire [3:0] eligible;
  wire [12:0] inp_w1c_ack__1;
  wire inp_soft_set__1;
  wire _out_ch_flop_rdy;
  wire nor_2499;
  wire and_2500;
  wire and_2501;
  wire and_2502;
  wire [1:0] ____state_0__next_value_predicates;
  wire [1:0] ____state_4__next_value_predicates;
  wire r2;
  wire r0;
  wire r1;
  wire [12:0] inp_event_pulses__1;
  wire [12:0] soft_mask;
  wire p1_stage_done;
  wire [15:0] sign_ext_2527;
  wire [15:0] sign_ext_2533;
  wire [15:0] sign_ext_2537;
  wire [15:0] sign_ext_2541;
  wire [2:0] one_hot_2581;
  wire [2:0] one_hot_2582;
  wire lit_3_squeezed;
  wire r3;
  wire [14:0] inp_unit_busy__1;
  wire [12:0] or_2584;
  wire inp_enable_we__1;
  wire [12:0] inp_new_enable__1;
  wire _in_ch_valid_or;
  wire stage_outputs_ready_0;
  wire [1:0] sign_ext_2554;
  wire inp_unit_busy_blt_busy__2;
  wire inp_unit_busy_vf_busy__2;
  wire inp_unit_busy_rx_busy__2;
  wire inp_unit_busy_tu_busy__2;
  wire inp_unit_busy_rop_busy__2;
  wire inp_unit_busy_su_busy__2;
  wire inp_unit_busy_sa_busy__2;
  wire [12:0] next_status;
  wire [12:0] next_enable;
  wire p0_stage_done;
  wire [74:0] p0;
  wire [74:0] p1;
  wire [74:0] p2;
  wire [74:0] p3;
  wire inp_leaf_req_pending__1;
  wire inp_global_irq_en_we__1;
  wire inp_new_global_irq_en__1;
  wire _in_ch_from_skid_rdy;
  wire _in_ch_to_is_not_rdy;
  wire _in_ch_valid_inv;
  wire _out_ch_to_is_not_rdy;
  wire [74:0] array_2642[0:3];
  wire ____state_0__at_most_one_next_value;
  wire reset_active__1;
  wire ____state_4__at_most_one_next_value;
  wire inp_mc_chk_idle__1;
  wire inp_unit_busy_mc_idle__1;
  wire next_global_en;
  wire [1:0] concat_2723;
  wire [1:0] concat_2731;
  wire _in_ch_skid_data_load_en;
  wire _in_ch_skid_valid_set_zero;
  wire _in_ch_flop_rdy;
  wire _out_ch_skid_data_load_en;
  wire _out_ch_skid_valid_set_zero;
  wire [1:0] route_target_tile;
  wire [74:0] route_tile_pkts[0:3];
  wire [31:0] next_count;
  wire or_2746;
  wire or_2748;
  wire or_2751;
  wire any;
  wire [1:0] idx;
  wire [5:0] tuple_index_2756;
  wire [15:0] tuple_index_2758;
  wire [15:0] tuple_index_2760;
  wire [31:0] tuple_index_2762;
  wire inp_unit_busy_running__1;
  wire inp_unit_busy_halted__1;
  wire inp_unit_busy_faulted__1;
  wire inp_unit_busy_ring_empty__1;
  wire inp_unit_busy_mem_ready__1;
  wire inp_unit_busy_axi_stuck__1;
  wire inp_unit_busy_quiesce__1;
  wire and_2787;
  wire and_2789;
  wire [12:0] one_hot_sel_2793;
  wire or_2794;
  wire and_2795;
  wire and_2796;
  wire [1:0] one_hot_sel_2797;
  wire [31:0] one_hot_sel_2799;
  wire or_2800;
  wire [394:0] _out_ch_select;
  wire _out_ch_valid_or;
  wire _in_ch_skid_valid_load_en;
  wire _in_ch_load_en;
  wire _out_ch_skid_valid_load_en;
  wire [394:0] step_out;
  wire _out_ch_load_en;
  wire or_2809;

  assign _in_ch_select = ___in_ch_valid_skid_reg ? ___in_ch_skid_reg : ___in_ch_reg;
  assign inp_dispatch_pkt__1 = _in_ch_select[78:4];
  assign inp_dispatch_pkt_valid__1 = inp_dispatch_pkt__1[74:74];
  assign inp_core_rst__2 = _in_ch_select[139:139];
  assign inp_dispatch_pkt_tile_mask__1 = inp_dispatch_pkt__1[67:64];
  assign inp_tile_avail__1 = _in_ch_select[3:0];
  assign _out_ch_from_skid_rdy = ~___out_ch_valid_skid_reg;
  assign _out_ch_valid_inv = ~___out_ch_valid_reg;
  assign next_count_0_case_cmp = ~inp_core_rst__2;
  assign route_dispatched = ~(p0_inp_core_rst__2 | ~p0_any);
  assign eligible = inp_dispatch_pkt_tile_mask__1 & inp_tile_avail__1 & {4{inp_dispatch_pkt_valid__1}};
  assign inp_w1c_ack__1 = _in_ch_select[108:96];
  assign inp_soft_set__1 = _in_ch_select[95:95];
  assign _out_ch_flop_rdy = _out_ch_from_skid_rdy | _out_ch_valid_inv;
  assign nor_2499 = ~(~p0_any | p0_idx[0] | p0_idx[1]);
  assign and_2500 = p0_any & p0_idx == 2'h1;
  assign and_2501 = p0_any & p0_idx == 2'h2;
  assign and_2502 = p0_any & p0_idx == 2'h3;
  assign ____state_0__next_value_predicates = {next_count_0_case_cmp, inp_core_rst__2};
  assign ____state_4__next_value_predicates = {p0_inp_core_rst__2, route_dispatched};
  assign r2 = eligible[2];
  assign r0 = eligible[0];
  assign r1 = eligible[1];
  assign inp_event_pulses__1 = _in_ch_select[121:109];
  assign soft_mask = {7'h00, inp_soft_set__1, 5'h00};
  assign p1_stage_done = p1_inputs_valid & _out_ch_flop_rdy;
  assign sign_ext_2527 = {16{nor_2499}};
  assign sign_ext_2533 = {16{and_2500}};
  assign sign_ext_2537 = {16{and_2501}};
  assign sign_ext_2541 = {16{and_2502}};
  assign one_hot_2581 = {____state_0__next_value_predicates[1:0] == 2'h0, ____state_0__next_value_predicates[1] && !____state_0__next_value_predicates[0], ____state_0__next_value_predicates[0]};
  assign one_hot_2582 = {____state_4__next_value_predicates[1:0] == 2'h0, ____state_4__next_value_predicates[1] && !____state_4__next_value_predicates[0], ____state_4__next_value_predicates[0]};
  assign lit_3_squeezed = 1'h1;
  assign r3 = eligible[3];
  assign inp_unit_busy__1 = _in_ch_select[138:124];
  assign or_2584 = ~(~____state_0 | inp_w1c_ack__1) | inp_event_pulses__1 | soft_mask;
  assign inp_enable_we__1 = _in_ch_select[81:81];
  assign inp_new_enable__1 = _in_ch_select[94:82];
  assign _in_ch_valid_or = ___in_ch_valid_reg | ___in_ch_valid_skid_reg;
  assign stage_outputs_ready_0 = ~p1_inputs_valid | p1_stage_done;
  assign sign_ext_2554 = {2{~r0}};
  assign inp_unit_busy_blt_busy__2 = inp_unit_busy__1[11:11];
  assign inp_unit_busy_vf_busy__2 = inp_unit_busy__1[10:10];
  assign inp_unit_busy_rx_busy__2 = inp_unit_busy__1[9:9];
  assign inp_unit_busy_tu_busy__2 = inp_unit_busy__1[8:8];
  assign inp_unit_busy_rop_busy__2 = inp_unit_busy__1[7:7];
  assign inp_unit_busy_su_busy__2 = inp_unit_busy__1[5:5];
  assign inp_unit_busy_sa_busy__2 = inp_unit_busy__1[4:4];
  assign next_status = or_2584 & {13{next_count_0_case_cmp}};
  assign next_enable = inp_enable_we__1 ? inp_new_enable__1 : ____state_1;
  assign p0_stage_done = _in_ch_valid_or & stage_outputs_ready_0;
  assign p0 = {nor_2499, p0_tuple_index_853 & {6{nor_2499}}, p0_inp_dispatch_pkt_tile_mask__1 & {4{nor_2499}}, p0_tuple_index_855 & sign_ext_2527, p0_tuple_index_856 & sign_ext_2527, p0_tuple_index_858 & {32{nor_2499}}};
  assign p1 = {and_2500, p0_tuple_index_853 & {6{and_2500}}, p0_inp_dispatch_pkt_tile_mask__1 & {4{and_2500}}, p0_tuple_index_855 & sign_ext_2533, p0_tuple_index_856 & sign_ext_2533, p0_tuple_index_858 & {32{and_2500}}};
  assign p2 = {and_2501, p0_tuple_index_853 & {6{and_2501}}, p0_inp_dispatch_pkt_tile_mask__1 & {4{and_2501}}, p0_tuple_index_855 & sign_ext_2537, p0_tuple_index_856 & sign_ext_2537, p0_tuple_index_858 & {32{and_2501}}};
  assign p3 = {and_2502, p0_tuple_index_853 & {6{and_2502}}, p0_inp_dispatch_pkt_tile_mask__1 & {4{and_2502}}, p0_tuple_index_855 & sign_ext_2541, p0_tuple_index_856 & sign_ext_2541, p0_tuple_index_858 & {32{and_2502}}};
  assign inp_leaf_req_pending__1 = _in_ch_select[123:123];
  assign inp_global_irq_en_we__1 = _in_ch_select[80:80];
  assign inp_new_global_irq_en__1 = _in_ch_select[79:79];
  assign _in_ch_from_skid_rdy = ~___in_ch_valid_skid_reg;
  assign _in_ch_to_is_not_rdy = ~p0_stage_done;
  assign _in_ch_valid_inv = ~___in_ch_valid_reg;
  assign _out_ch_to_is_not_rdy = ~_out_ch_rdy;
  assign array_2642[0] = p0;
  assign array_2642[1] = p1;
  assign array_2642[2] = p2;
  assign array_2642[3] = p3;
  assign ____state_0__at_most_one_next_value = next_count_0_case_cmp == one_hot_2581[1] & inp_core_rst__2 == one_hot_2581[0];
  assign reset_active__1 = ~rst_n;
  assign ____state_4__at_most_one_next_value = p0_inp_core_rst__2 == one_hot_2582[1] & route_dispatched == one_hot_2582[0];
  assign inp_mc_chk_idle__1 = _in_ch_select[122:122];
  assign inp_unit_busy_mc_idle__1 = inp_unit_busy__1[6:6];
  assign next_global_en = inp_global_irq_en_we__1 ? inp_new_global_irq_en__1 : ____state_2;
  assign concat_2723 = {_in_ch_valid_or & next_count_0_case_cmp, _in_ch_valid_or & inp_core_rst__2};
  assign concat_2731 = {p1_inputs_valid & p0_inp_core_rst__2, p1_inputs_valid & route_dispatched};
  assign _in_ch_skid_data_load_en = ___in_ch_valid_reg & _in_ch_from_skid_rdy & _in_ch_to_is_not_rdy;
  assign _in_ch_skid_valid_set_zero = ___in_ch_valid_skid_reg & p0_stage_done;
  assign _in_ch_flop_rdy = _in_ch_from_skid_rdy | _in_ch_valid_inv;
  assign _out_ch_skid_data_load_en = ___out_ch_valid_reg & _out_ch_from_skid_rdy & _out_ch_to_is_not_rdy;
  assign _out_ch_skid_valid_set_zero = ___out_ch_valid_skid_reg & _out_ch_rdy;
  assign route_target_tile = p0_idx & {2{p0_next_count_0_case_cmp}};
  assign route_tile_pkts[0] = p0_inp_core_rst__2 == 1'h0 ? array_2642[0] : literal_2643[0];
  assign route_tile_pkts[1] = p0_inp_core_rst__2 == 1'h0 ? array_2642[1] : literal_2643[1];
  assign route_tile_pkts[2] = p0_inp_core_rst__2 == 1'h0 ? array_2642[2] : literal_2643[2];
  assign route_tile_pkts[3] = p0_inp_core_rst__2 == 1'h0 ? array_2642[3] : literal_2643[3];
  assign next_count = (route_dispatched ? ffi_add_899 : ____state_4) & {32{p0_next_count_0_case_cmp}};
  assign or_2746 = _in_ch_to_is_not_rdy | ____state_0__at_most_one_next_value;
  assign or_2748 = ~p1_stage_done | ____state_4__at_most_one_next_value;
  assign or_2751 = p0_stage_done;
  assign any = eligible != 4'h0;
  assign idx = priority_sel_2b_3way({____state_3 == 2'h2, ____state_3 == 2'h1, ~(____state_3[0] | ____state_3[1])}, (r1 ? 2'h1 : {lit_3_squeezed, ~r2}) & sign_ext_2554, r1 ? 2'h1 : (r2 ? 2'h2 : {2{r3}}), r2 ? 2'h2 : (r3 ? 2'h3 : {1'h0, ~r0}), r3 ? 2'h3 : {~r1, r1} & sign_ext_2554);
  assign tuple_index_2756 = inp_dispatch_pkt__1[73:68];
  assign tuple_index_2758 = inp_dispatch_pkt__1[63:48];
  assign tuple_index_2760 = inp_dispatch_pkt__1[47:32];
  assign tuple_index_2762 = inp_dispatch_pkt__1[31:0];
  assign inp_unit_busy_running__1 = inp_unit_busy__1[14:14];
  assign inp_unit_busy_halted__1 = inp_unit_busy__1[13:13];
  assign inp_unit_busy_faulted__1 = inp_unit_busy__1[12:12];
  assign inp_unit_busy_ring_empty__1 = inp_unit_busy__1[3:3];
  assign inp_unit_busy_mem_ready__1 = inp_unit_busy__1[2:2];
  assign inp_unit_busy_axi_stuck__1 = inp_unit_busy__1[1:1];
  assign inp_unit_busy_quiesce__1 = inp_unit_busy__1[0:0];
  assign and_2787 = ~(inp_unit_busy_blt_busy__2 | inp_unit_busy_vf_busy__2 | inp_unit_busy_rx_busy__2 | inp_unit_busy_tu_busy__2 | inp_unit_busy_rop_busy__2 | inp_unit_busy_su_busy__2 | inp_unit_busy_sa_busy__2) & ~inp_leaf_req_pending__1 & inp_mc_chk_idle__1 & inp_unit_busy_mc_idle__1;
  assign and_2789 = next_global_en & (next_status & next_enable) != 13'h0000;
  assign one_hot_sel_2793 = 13'h0000 & {13{concat_2723[0]}} | or_2584 & {13{concat_2723[1]}};
  assign or_2794 = p0_stage_done & next_count_0_case_cmp | p0_stage_done & inp_core_rst__2;
  assign and_2795 = p0_stage_done & inp_enable_we__1;
  assign and_2796 = p0_stage_done & inp_global_irq_en_we__1;
  assign one_hot_sel_2797 = 2'h0 & {2{concat_2723[0]}} | next_ptr & {2{concat_2723[1]}};
  assign one_hot_sel_2799 = ffi_add_899 & {32{concat_2731[0]}} | 32'h0000_0000 & {32{concat_2731[1]}};
  assign or_2800 = p1_stage_done & p0_inp_core_rst__2 | p1_stage_done & route_dispatched;
  assign _out_ch_select = ___out_ch_valid_skid_reg ? ___out_ch_skid_reg : ___out_ch_reg;
  assign _out_ch_valid_or = ___out_ch_valid_reg | ___out_ch_valid_skid_reg;
  assign _in_ch_skid_valid_load_en = _in_ch_skid_data_load_en | _in_ch_skid_valid_set_zero;
  assign _in_ch_load_en = _in_ch_vld & _in_ch_flop_rdy;
  assign _out_ch_skid_valid_load_en = _out_ch_skid_data_load_en | _out_ch_skid_valid_set_zero;
  assign step_out = {{17'h0_0000, p0_inp_unit_busy_quiesce__1, p0_inp_unit_busy_axi_stuck__1, p0_inp_unit_busy_mem_ready__1, p0_inp_unit_busy_ring_empty__1, p0_inp_unit_busy_sa_busy__2, p0_inp_unit_busy_su_busy__2, p0_inp_unit_busy_mc_idle__1, p0_inp_unit_busy_rop_busy__2, p0_inp_unit_busy_tu_busy__2, p0_inp_unit_busy_rx_busy__2, p0_inp_unit_busy_vf_busy__2, p0_inp_unit_busy_blt_busy__2, p0_inp_unit_busy_faulted__1, p0_inp_unit_busy_halted__1, p0_inp_unit_busy_running__1}, p0_and_960, p0_and_961, p0_next_status, p0_next_enable, route_dispatched, route_target_tile, {route_tile_pkts[3], route_tile_pkts[2], route_tile_pkts[1], route_tile_pkts[0]}, next_count};
  assign _out_ch_load_en = p1_inputs_valid & _out_ch_flop_rdy;
  assign or_2809 = p0_stage_done | p1_stage_done;
  always @ (posedge clk) begin
    p0_inp_dispatch_pkt_tile_mask__1 <= or_2751 ? inp_dispatch_pkt_tile_mask__1 : p0_inp_dispatch_pkt_tile_mask__1;
    p0_any <= or_2751 ? any : p0_any;
    p0_idx <= or_2751 ? idx : p0_idx;
    p0_inp_core_rst__2 <= or_2751 ? inp_core_rst__2 : p0_inp_core_rst__2;
    p0_tuple_index_853 <= or_2751 ? tuple_index_2756 : p0_tuple_index_853;
    p0_tuple_index_855 <= or_2751 ? tuple_index_2758 : p0_tuple_index_855;
    p0_tuple_index_856 <= or_2751 ? tuple_index_2760 : p0_tuple_index_856;
    p0_tuple_index_858 <= or_2751 ? tuple_index_2762 : p0_tuple_index_858;
    p0_inp_unit_busy_blt_busy__2 <= or_2751 ? inp_unit_busy_blt_busy__2 : p0_inp_unit_busy_blt_busy__2;
    p0_inp_unit_busy_vf_busy__2 <= or_2751 ? inp_unit_busy_vf_busy__2 : p0_inp_unit_busy_vf_busy__2;
    p0_inp_unit_busy_rx_busy__2 <= or_2751 ? inp_unit_busy_rx_busy__2 : p0_inp_unit_busy_rx_busy__2;
    p0_inp_unit_busy_tu_busy__2 <= or_2751 ? inp_unit_busy_tu_busy__2 : p0_inp_unit_busy_tu_busy__2;
    p0_inp_unit_busy_rop_busy__2 <= or_2751 ? inp_unit_busy_rop_busy__2 : p0_inp_unit_busy_rop_busy__2;
    p0_inp_unit_busy_su_busy__2 <= or_2751 ? inp_unit_busy_su_busy__2 : p0_inp_unit_busy_su_busy__2;
    p0_inp_unit_busy_sa_busy__2 <= or_2751 ? inp_unit_busy_sa_busy__2 : p0_inp_unit_busy_sa_busy__2;
    p0_next_enable <= or_2751 ? next_enable : p0_next_enable;
    p0_inp_unit_busy_running__1 <= or_2751 ? inp_unit_busy_running__1 : p0_inp_unit_busy_running__1;
    p0_inp_unit_busy_halted__1 <= or_2751 ? inp_unit_busy_halted__1 : p0_inp_unit_busy_halted__1;
    p0_inp_unit_busy_faulted__1 <= or_2751 ? inp_unit_busy_faulted__1 : p0_inp_unit_busy_faulted__1;
    p0_inp_unit_busy_mc_idle__1 <= or_2751 ? inp_unit_busy_mc_idle__1 : p0_inp_unit_busy_mc_idle__1;
    p0_inp_unit_busy_ring_empty__1 <= or_2751 ? inp_unit_busy_ring_empty__1 : p0_inp_unit_busy_ring_empty__1;
    p0_inp_unit_busy_mem_ready__1 <= or_2751 ? inp_unit_busy_mem_ready__1 : p0_inp_unit_busy_mem_ready__1;
    p0_inp_unit_busy_axi_stuck__1 <= or_2751 ? inp_unit_busy_axi_stuck__1 : p0_inp_unit_busy_axi_stuck__1;
    p0_inp_unit_busy_quiesce__1 <= or_2751 ? inp_unit_busy_quiesce__1 : p0_inp_unit_busy_quiesce__1;
    p0_and_960 <= or_2751 ? and_2787 : p0_and_960;
    p0_and_961 <= or_2751 ? and_2789 : p0_and_961;
    p0_next_count_0_case_cmp <= or_2751 ? next_count_0_case_cmp : p0_next_count_0_case_cmp;
    p0_next_status <= or_2751 ? next_status : p0_next_status;
    ___in_ch_skid_reg <= _in_ch_skid_data_load_en ? ___in_ch_reg : ___in_ch_skid_reg;
    ___in_ch_reg <= _in_ch_load_en ? _in_ch : ___in_ch_reg;
    ___out_ch_skid_reg <= _out_ch_skid_data_load_en ? ___out_ch_reg : ___out_ch_skid_reg;
    ___out_ch_reg <= _out_ch_load_en ? step_out : ___out_ch_reg;
  end
  always @ (posedge clk) begin
    if (!rst_n) begin
      ____state_0 <= 13'h0000;
      ____state_1 <= 13'h0000;
      ____state_2 <= 1'h0;
      ____state_3 <= 2'h0;
      ____state_4 <= 32'h0000_0000;
      ___in_ch_valid_skid_reg <= 1'h0;
      ___in_ch_valid_reg <= 1'h0;
      ___out_ch_valid_skid_reg <= 1'h0;
      ___out_ch_valid_reg <= 1'h0;
      p1_inputs_valid <= 1'h0;
    end else begin
      ____state_0 <= or_2794 ? one_hot_sel_2793 : ____state_0;
      ____state_1 <= and_2795 ? inp_new_enable__1 : ____state_1;
      ____state_2 <= and_2796 ? inp_new_global_irq_en__1 : ____state_2;
      ____state_3 <= or_2794 ? one_hot_sel_2797 : ____state_3;
      ____state_4 <= or_2800 ? one_hot_sel_2799 : ____state_4;
      ___in_ch_valid_skid_reg <= _in_ch_skid_valid_load_en ? _in_ch_from_skid_rdy : ___in_ch_valid_skid_reg;
      ___in_ch_valid_reg <= _in_ch_flop_rdy ? _in_ch_vld : ___in_ch_valid_reg;
      ___out_ch_valid_skid_reg <= _out_ch_skid_valid_load_en ? _out_ch_from_skid_rdy : ___out_ch_valid_skid_reg;
      ___out_ch_valid_reg <= _out_ch_flop_rdy ? p1_inputs_valid : ___out_ch_valid_reg;
      p1_inputs_valid <= or_2809 ? p0_stage_done : p1_inputs_valid;
    end
  end
  // ===== Instantiations
  am_add #(.W(32)) __am_add_32_ffi_add_899_inst (.a(____state_4), .b(32'h0000_0001), .ci(1'b0), .s(ffi_add_899), .co());
  am_add #(.W(2)) __am_add_2_next_ptr_inst (.a(idx), .b(2'h1), .ci(1'b0), .s(next_ptr), .co());
  assign _in_ch_rdy = _in_ch_flop_rdy;
  assign _out_ch = _out_ch_select;
  assign _out_ch_vld = _out_ch_valid_or;
  wire unused_ok = &{1'b0, reset_active__1};

endmodule
`default_nettype wire
