/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_amb_noc_core: XLS-generated Base RTL (Stage 2, Verilog-2005, arith-lint = 0).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_amb_noc_core(
  input wire clk,
  input wire rst_n,
  input wire [324:0] _amb_req_r,
  input wire _amb_req_r_vld,
  input wire _amb_rsp_s_rdy,
  output wire _amb_req_r_rdy,
  output wire [265:0] _amb_rsp_s,
  output wire _amb_rsp_s_vld
);
  wire [31:0] literal_1282[0:7];
  assign literal_1282[0] = 32'h0000_0000;
  assign literal_1282[1] = 32'h0000_0000;
  assign literal_1282[2] = 32'h0000_0000;
  assign literal_1282[3] = 32'h0000_0000;
  assign literal_1282[4] = 32'h0000_0000;
  assign literal_1282[5] = 32'h0000_0000;
  assign literal_1282[6] = 32'h0000_0000;
  assign literal_1282[7] = 32'h0000_0000;
  reg [324:0] ___amb_req_r_skid_reg;
  reg ___amb_req_r_valid_skid_reg;
  reg [324:0] ___amb_req_r_reg;
  reg ___amb_req_r_valid_reg;
  reg [265:0] ___amb_rsp_s_skid_reg;
  reg ___amb_rsp_s_valid_skid_reg;
  reg [265:0] ___amb_rsp_s_reg;
  reg ___amb_rsp_s_valid_reg;
  reg p1_inputs_valid;
  wire _amb_rsp_s_from_skid_rdy;
  wire _amb_rsp_s_valid_inv;
  wire _amb_req_r_valid_or;
  wire _amb_rsp_s_flop_rdy;
  wire [324:0] _amb_req_r_select;
  wire p0_stage_done;
  wire [26:0] req_line;
  wire _amb_req_r_from_skid_rdy;
  wire _amb_req_r_to_is_not_rdy;
  wire _amb_req_r_valid_inv;
  wire _amb_rsp_s_to_is_not_rdy;
  wire req_write__1;
  wire [31:0] req_wdata[0:7];
  wire _amb_req_r_skid_data_load_en;
  wire _amb_req_r_skid_valid_set_zero;
  wire _amb_req_r_flop_rdy;
  wire _amb_rsp_s_skid_data_load_en;
  wire _amb_rsp_s_skid_valid_set_zero;
  wire [7:0] req_tag;
  wire [31:0] sel_1291[0:7];
  wire fault;
  wire [265:0] _amb_rsp_s_select;
  wire _amb_rsp_s_valid_or;
  wire _amb_req_r_skid_valid_load_en;
  wire _amb_req_r_load_en;
  wire _amb_rsp_s_skid_valid_load_en;
  wire [265:0] ___amb_rsp_s_buf;
  wire _amb_rsp_s_load_en;
  wire or_1314;
  assign _amb_rsp_s_from_skid_rdy = ~___amb_rsp_s_valid_skid_reg;
  assign _amb_rsp_s_valid_inv = ~___amb_rsp_s_valid_reg;
  assign _amb_req_r_valid_or = ___amb_req_r_valid_reg | ___amb_req_r_valid_skid_reg;
  assign _amb_rsp_s_flop_rdy = _amb_rsp_s_from_skid_rdy | _amb_rsp_s_valid_inv;
  assign _amb_req_r_select = ___amb_req_r_valid_skid_reg ? ___amb_req_r_skid_reg : ___amb_req_r_reg;
  assign p0_stage_done = _amb_req_r_valid_or & _amb_rsp_s_flop_rdy;
  assign req_line = _amb_req_r_select[323:297];
  assign _amb_req_r_from_skid_rdy = ~___amb_req_r_valid_skid_reg;
  assign _amb_req_r_to_is_not_rdy = ~p0_stage_done;
  assign _amb_req_r_valid_inv = ~___amb_req_r_valid_reg;
  assign _amb_rsp_s_to_is_not_rdy = ~_amb_rsp_s_rdy;
  assign req_write__1 = _amb_req_r_select[324:324];
  assign req_wdata[0] = _amb_req_r_select[40:9];
  assign req_wdata[1] = _amb_req_r_select[72:41];
  assign req_wdata[2] = _amb_req_r_select[104:73];
  assign req_wdata[3] = _amb_req_r_select[136:105];
  assign req_wdata[4] = _amb_req_r_select[168:137];
  assign req_wdata[5] = _amb_req_r_select[200:169];
  assign req_wdata[6] = _amb_req_r_select[232:201];
  assign req_wdata[7] = _amb_req_r_select[264:233];
  assign _amb_req_r_skid_data_load_en = ___amb_req_r_valid_reg & _amb_req_r_from_skid_rdy & _amb_req_r_to_is_not_rdy;
  assign _amb_req_r_skid_valid_set_zero = ___amb_req_r_valid_skid_reg & p0_stage_done;
  assign _amb_req_r_flop_rdy = _amb_req_r_from_skid_rdy | _amb_req_r_valid_inv;
  assign _amb_rsp_s_skid_data_load_en = ___amb_rsp_s_valid_reg & _amb_rsp_s_from_skid_rdy & _amb_rsp_s_to_is_not_rdy;
  assign _amb_rsp_s_skid_valid_set_zero = ___amb_rsp_s_valid_skid_reg & _amb_rsp_s_rdy;
  assign req_tag = _amb_req_r_select[8:1];
  assign sel_1291[0] = req_write__1 == 1'h0 ? literal_1282[0] : req_wdata[0];
  assign sel_1291[1] = req_write__1 == 1'h0 ? literal_1282[1] : req_wdata[1];
  assign sel_1291[2] = req_write__1 == 1'h0 ? literal_1282[2] : req_wdata[2];
  assign sel_1291[3] = req_write__1 == 1'h0 ? literal_1282[3] : req_wdata[3];
  assign sel_1291[4] = req_write__1 == 1'h0 ? literal_1282[4] : req_wdata[4];
  assign sel_1291[5] = req_write__1 == 1'h0 ? literal_1282[5] : req_wdata[5];
  assign sel_1291[6] = req_write__1 == 1'h0 ? literal_1282[6] : req_wdata[6];
  assign sel_1291[7] = req_write__1 == 1'h0 ? literal_1282[7] : req_wdata[7];
  assign fault = req_line[26:23] != 4'h0;
  assign _amb_rsp_s_select = ___amb_rsp_s_valid_skid_reg ? ___amb_rsp_s_skid_reg : ___amb_rsp_s_reg;
  assign _amb_rsp_s_valid_or = ___amb_rsp_s_valid_reg | ___amb_rsp_s_valid_skid_reg;
  assign _amb_req_r_skid_valid_load_en = _amb_req_r_skid_data_load_en | _amb_req_r_skid_valid_set_zero;
  assign _amb_req_r_load_en = _amb_req_r_vld & _amb_req_r_flop_rdy;
  assign _amb_rsp_s_skid_valid_load_en = _amb_rsp_s_skid_data_load_en | _amb_rsp_s_skid_valid_set_zero;
  assign ___amb_rsp_s_buf = {req_write__1, req_tag, {sel_1291[7], sel_1291[6], sel_1291[5], sel_1291[4], sel_1291[3], sel_1291[2], sel_1291[1], sel_1291[0]}, fault};
  assign _amb_rsp_s_load_en = _amb_req_r_valid_or & _amb_rsp_s_flop_rdy;
  assign or_1314 = p0_stage_done | p1_inputs_valid;
  always @ (posedge clk) begin
    ___amb_req_r_skid_reg <= _amb_req_r_skid_data_load_en ? ___amb_req_r_reg : ___amb_req_r_skid_reg;
    ___amb_req_r_reg <= _amb_req_r_load_en ? _amb_req_r : ___amb_req_r_reg;
    ___amb_rsp_s_skid_reg <= _amb_rsp_s_skid_data_load_en ? ___amb_rsp_s_reg : ___amb_rsp_s_skid_reg;
    ___amb_rsp_s_reg <= _amb_rsp_s_load_en ? ___amb_rsp_s_buf : ___amb_rsp_s_reg;
  end
  always @ (posedge clk) begin
    if (!rst_n) begin
      ___amb_req_r_valid_skid_reg <= 1'h0;
      ___amb_req_r_valid_reg <= 1'h0;
      ___amb_rsp_s_valid_skid_reg <= 1'h0;
      ___amb_rsp_s_valid_reg <= 1'h0;
      p1_inputs_valid <= 1'h0;
    end else begin
      ___amb_req_r_valid_skid_reg <= _amb_req_r_skid_valid_load_en ? _amb_req_r_from_skid_rdy : ___amb_req_r_valid_skid_reg;
      ___amb_req_r_valid_reg <= _amb_req_r_flop_rdy ? _amb_req_r_vld : ___amb_req_r_valid_reg;
      ___amb_rsp_s_valid_skid_reg <= _amb_rsp_s_skid_valid_load_en ? _amb_rsp_s_from_skid_rdy : ___amb_rsp_s_valid_skid_reg;
      ___amb_rsp_s_valid_reg <= _amb_rsp_s_flop_rdy ? _amb_req_r_valid_or : ___amb_rsp_s_valid_reg;
      p1_inputs_valid <= or_1314 ? p0_stage_done : p1_inputs_valid;
    end
  end
  assign _amb_req_r_rdy = _amb_req_r_flop_rdy;
  assign _amb_rsp_s = _amb_rsp_s_select;
  assign _amb_rsp_s_vld = _amb_rsp_s_valid_or;
endmodule
`default_nettype wire
