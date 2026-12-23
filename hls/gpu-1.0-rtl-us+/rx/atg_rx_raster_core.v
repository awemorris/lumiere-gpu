/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_raster_core: Stage 4 UltraScale+ 400 MHz RTL for RxRasterProc.
 *   - Pipelined triangle setup with shared FP32 rcp_area_approx calculation
 *   - Pipelined 2x2 quad scan (II=1) with am_mul(LAT=2) DSP48E2 multipliers
 *   - Strict Verilog-2005, arith-lint = 0, reset-free datapath
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx_raster_core(
  input wire clk,
  input wire rst_n,
  input wire [242:0] _tri_req,
  input wire _tri_req_vld,
  input wire _quad_out_rdy,
  output wire _tri_req_rdy,
  output wire [132:0] _quad_out,
  output wire _quad_out_vld
);

  // =========================================================================
  // FSM States
  // =========================================================================
  localparam [5:0]
    ST_IDLE       = 6'd0,
    ST_S0         = 6'd1,
    ST_S1         = 6'd2,
    ST_S2         = 6'd3,
    ST_S3         = 6'd4,
    ST_S4         = 6'd5,
    ST_S5         = 6'd6,
    ST_RCP_I2F_1  = 6'd7,
    ST_RCP_I2F_2  = 6'd8,
    ST_RCP_I2F_3  = 6'd9,
    ST_RCP_I2F_4  = 6'd43,
    ST_RCP_SQ_0   = 6'd10,
    ST_RCP_SQ_1   = 6'd11,
    ST_RCP_SQ_2   = 6'd12,
    ST_RCP_SQ_3   = 6'd13,
    ST_RCP_SQ_4   = 6'd38,
    ST_RCP_APX    = 6'd14,
    ST_RCP_M1_0   = 6'd15,
    ST_RCP_M1_1   = 6'd16,
    ST_RCP_M1_2   = 6'd17,
    ST_RCP_M1_3   = 6'd18,
    ST_RCP_M1_4   = 6'd39,
    ST_RCP_M2_0   = 6'd19,
    ST_RCP_M2_1   = 6'd20,
    ST_RCP_M2_2   = 6'd21,
    ST_RCP_M2_3   = 6'd22,
    ST_RCP_M2_4   = 6'd40,
    ST_RCP_SUB_0  = 6'd23,
    ST_RCP_SUB_1a = 6'd24,
    ST_RCP_SUB_1b = 6'd25,
    ST_RCP_SUB_2  = 6'd26,
    ST_RCP_SUB_3  = 6'd27,
    ST_RCP_M3_0   = 6'd28,
    ST_RCP_M3_1   = 6'd29,
    ST_RCP_M3_2   = 6'd30,
    ST_RCP_M3_3   = 6'd31,
    ST_RCP_M3_4   = 6'd41,
    ST_RCP_M4_0   = 6'd32,
    ST_RCP_M4_1   = 6'd33,
    ST_RCP_M4_2   = 6'd34,
    ST_RCP_M4_3   = 6'd35,
    ST_RCP_M4_4   = 6'd42,
    ST_SCAN       = 6'd36,
    ST_EMPTY_OUT  = 6'd37;

  reg [5:0] fsm_r;

  // =========================================================================
  // Output Register & Backpressure
  // =========================================================================
  reg        quad_out_vld_r;
  reg [132:0] quad_out_r;

  wire pipe_en = ~quad_out_vld_r | _quad_out_rdy;

  assign _quad_out_vld = quad_out_vld_r;
  assign _quad_out     = quad_out_r;

  // Pipeline valid chain (s1..s17 + s6b, s9b, s11b, s15b)
  reg s1_vld_r,  s2_vld_r,  s3_vld_r,  s4_vld_r,  s5_vld_r;
  reg s6_vld_r,  s6b_vld_r, s7_vld_r,  s8_vld_r,  s9_vld_r, s9b_vld_r, s10_vld_r;
  reg s11_vld_r, s11b_vld_r, s12_vld_r, s13_vld_r, s14_vld_r, s15_vld_r, s15b_vld_r;
  reg s16_vld_r, s17_vld_r;

  wire scan_pipe_busy = s1_vld_r | s2_vld_r | s3_vld_r | s4_vld_r | s5_vld_r |
                        s6_vld_r | s6b_vld_r | s7_vld_r | s8_vld_r | s9_vld_r | s9b_vld_r | s10_vld_r |
                        s11_vld_r | s11b_vld_r | s12_vld_r | s13_vld_r | s14_vld_r | s15_vld_r | s15b_vld_r |
                        s16_vld_r | s17_vld_r;

  assign _tri_req_rdy = (fsm_r == ST_IDLE) && !scan_pipe_busy;

  // =========================================================================
  // Latched Triangle Request & Setup Registers (reset-free datapath)
  // =========================================================================
  reg [23:0] req_v0x_r, req_v0y_r, req_v1x_r, req_v1y_r, req_v2x_r, req_v2y_r;
  reg [15:0] req_smin_x_r, req_smin_y_r, req_smax_x_r, req_smax_y_r;
  reg [15:0] req_rt_w_r, req_rt_h_r;
  reg [1:0]  req_cull_r;
  reg        req_front_cw_r;

  // S0 -> S1 registers
  reg [23:0] s_dx1_r, s_dy1_r, s_dx2_r, s_dy2_r;
  reg [23:0] s_min_sub_x_r, s_min_sub_y_r, s_max_sub_x_r, s_max_sub_y_r;

  // S1 -> S2 registers
  reg [15:0] s_rt_xmin_r, s_rt_ymin_r, s_rt_xmax_r, s_rt_ymax_r;

  // S2 -> S3 registers
  reg [15:0] s_xmin_r, s_ymin_r, s_xmax_r, s_ymax_r;

  // S3 -> S4 registers
  reg [47:0] s_raw_area2_r;
  reg        s_bbox_empty_r;

  // S4 -> S5 registers
  reg [47:0] s_area2_r;
  reg [23:0] s_p1x_r, s_p1y_r, s_p2x_r, s_p2y_r;

  // Active Triangle Registers (used during SCAN)
  reg [23:0] e0_a_r, e0_b_r, e0_v0x_r, e0_v0y_r;
  reg        e0_bias_neg1_r;
  reg [23:0] e1_a_r, e1_b_r, e1_v0x_r, e1_v0y_r;
  reg        e1_bias_neg1_r;
  reg [23:0] e2_a_r, e2_b_r, e2_v0x_r, e2_v0y_r;
  reg        e2_bias_neg1_r;
  reg [47:0] e0_step_xy_r, e1_step_xy_r, e2_step_xy_r;

  reg [15:0] qx_r, qy_r, qxmin_r, qxmax_m2_r, qymax_m2_r;
  reg [31:0] rcp_area_r;

  // =========================================================================
  // Setup Combinational & Arithmetic Units
  // =========================================================================
  wire [23:0] s0_dx1, s0_dy1, s0_dx2, s0_dy2;
  am_sub #(.W(24)) u_s0_dx1 (.a(req_v1x_r), .b(req_v0x_r), .bi(1'b0), .d(s0_dx1), .bo());
  am_sub #(.W(24)) u_s0_dy1 (.a(req_v1y_r), .b(req_v0y_r), .bi(1'b0), .d(s0_dy1), .bo());
  am_sub #(.W(24)) u_s0_dx2 (.a(req_v2x_r), .b(req_v0x_r), .bi(1'b0), .d(s0_dx2), .bo());
  am_sub #(.W(24)) u_s0_dy2 (.a(req_v2y_r), .b(req_v0y_r), .bi(1'b0), .d(s0_dy2), .bo());

  wire [23:0] s0_min_x01 = ($signed(req_v0x_r) < $signed(req_v1x_r)) ? req_v0x_r : req_v1x_r;
  wire [23:0] s0_min_x   = ($signed(s0_min_x01) < $signed(req_v2x_r)) ? s0_min_x01 : req_v2x_r;
  wire [23:0] s0_min_y01 = ($signed(req_v0y_r) < $signed(req_v1y_r)) ? req_v0y_r : req_v1y_r;
  wire [23:0] s0_min_y   = ($signed(s0_min_y01) < $signed(req_v2y_r)) ? s0_min_y01 : req_v2y_r;
  wire [23:0] s0_max_x01 = ($signed(req_v0x_r) > $signed(req_v1x_r)) ? req_v0x_r : req_v1x_r;
  wire [23:0] s0_max_x   = ($signed(s0_max_x01) > $signed(req_v2x_r)) ? s0_max_x01 : req_v2x_r;
  wire [23:0] s0_max_y01 = ($signed(req_v0y_r) > $signed(req_v1y_r)) ? req_v0y_r : req_v1y_r;
  wire [23:0] s0_max_y   = ($signed(s0_max_y01) > $signed(req_v2y_r)) ? s0_max_y01 : req_v2y_r;

  // Setup 24x24 signed multipliers (LAT=2)
  wire setup_mul_en = (fsm_r == ST_S1) || (fsm_r == ST_S2);
  wire [47:0] setup_mul_p1, setup_mul_p2;
  am_mul #(.AW(24), .BW(24), .SIGNED(1), .LAT(2)) u_setup_mul1 (
    .clk(clk), .en(setup_mul_en), .a(s_dx1_r), .b(s_dy2_r), .p(setup_mul_p1)
  );
  am_mul #(.AW(24), .BW(24), .SIGNED(1), .LAT(2)) u_setup_mul2 (
    .clk(clk), .en(setup_mul_en), .a(s_dx2_r), .b(s_dy1_r), .p(setup_mul_p2)
  );

  // S1: bbox clip step 1
  wire [15:0] s1_tri_xmin = s_min_sub_x_r[23:8];
  wire [15:0] s1_tri_ymin = s_min_sub_y_r[23:8];
  wire [15:0] s1_tri_xmax, s1_tri_ymax;
  am_add #(.W(16)) u_s1_xmax (.a(s_max_sub_x_r[23:8]), .b(16'd1), .ci(1'b0), .s(s1_tri_xmax), .co());
  am_add #(.W(16)) u_s1_ymax (.a(s_max_sub_y_r[23:8]), .b(16'd1), .ci(1'b0), .s(s1_tri_ymax), .co());

  wire [15:0] s1_rt_xmin = ($signed(s1_tri_xmin) > $signed(16'd0)) ? s1_tri_xmin : 16'd0;
  wire [15:0] s1_rt_ymin = ($signed(s1_tri_ymin) > $signed(16'd0)) ? s1_tri_ymin : 16'd0;
  wire [15:0] s1_rt_xmax = ($signed(s1_tri_xmax) < $signed(req_rt_w_r)) ? s1_tri_xmax : req_rt_w_r;
  wire [15:0] s1_rt_ymax = ($signed(s1_tri_ymax) < $signed(req_rt_h_r)) ? s1_tri_ymax : req_rt_h_r;

  // S2: bbox clip step 2 (scissor)
  wire s2_has_scissor = (req_smax_x_r != 16'd0) || (req_smax_y_r != 16'd0);
  wire [15:0] s2_sc_xmin = ($signed(s_rt_xmin_r) > $signed(req_smin_x_r)) ? s_rt_xmin_r : req_smin_x_r;
  wire [15:0] s2_sc_ymin = ($signed(s_rt_ymin_r) > $signed(req_smin_y_r)) ? s_rt_ymin_r : req_smin_y_r;
  wire [15:0] s2_sc_xmax = ($signed(s_rt_xmax_r) < $signed(req_smax_x_r)) ? s_rt_xmax_r : req_smax_x_r;
  wire [15:0] s2_sc_ymax = ($signed(s_rt_ymax_r) < $signed(req_smax_y_r)) ? s_rt_ymax_r : req_smax_y_r;

  wire [15:0] s2_xmin = s2_has_scissor ? s2_sc_xmin : s_rt_xmin_r;
  wire [15:0] s2_ymin = s2_has_scissor ? s2_sc_ymin : s_rt_ymin_r;
  wire [15:0] s2_xmax = s2_has_scissor ? s2_sc_xmax : s_rt_xmax_r;
  wire [15:0] s2_ymax = s2_has_scissor ? s2_sc_ymax : s_rt_ymax_r;

  // S3: raw_area2 & bbox_empty
  wire [47:0] s3_raw_area2;
  am_sub #(.W(48)) u_s3_area (.a(setup_mul_p1), .b(setup_mul_p2), .bi(1'b0), .d(s3_raw_area2), .bo());
  wire s3_bbox_empty = ($signed(s_xmin_r) >= $signed(s_xmax_r)) || ($signed(s_ymin_r) >= $signed(s_ymax_r));

  // S4: winding, culling, abs(area2)
  wire [47:0] s4_neg_area2;
  am_sub #(.W(48)) u_s4_neg_area (.a(48'd0), .b(s_raw_area2_r), .bi(1'b0), .d(s4_neg_area2), .bo());
  wire s4_area_zero = (s_raw_area2_r == 48'd0);
  wire s4_ccw = ~s_raw_area2_r[47] & ~s4_area_zero;
  wire s4_front = s4_ccw ^ req_front_cw_r;
  wire s4_culled = s4_area_zero || (s4_front && req_cull_r[0]) || (!s4_front && req_cull_r[1]);
  wire s4_empty = s4_culled || s_bbox_empty_r;
  wire [47:0] s4_area2 = s4_ccw ? s_raw_area2_r : s4_neg_area2;

  // S5: edge coefficients & quad bounds
  wire [23:0] s5_e0_a, s5_e0_b, s5_e1_a, s5_e1_b, s5_e2_a, s5_e2_b;
  am_sub #(.W(24)) u_s5_e0a (.a(req_v0y_r), .b(s_p1y_r), .bi(1'b0), .d(s5_e0_a), .bo());
  am_sub #(.W(24)) u_s5_e0b (.a(s_p1x_r), .b(req_v0x_r), .bi(1'b0), .d(s5_e0_b), .bo());
  am_sub #(.W(24)) u_s5_e1a (.a(s_p1y_r), .b(s_p2y_r), .bi(1'b0), .d(s5_e1_a), .bo());
  am_sub #(.W(24)) u_s5_e1b (.a(s_p2x_r), .b(s_p1x_r), .bi(1'b0), .d(s5_e1_b), .bo());
  am_sub #(.W(24)) u_s5_e2a (.a(s_p2y_r), .b(req_v0y_r), .bi(1'b0), .d(s5_e2_a), .bo());
  am_sub #(.W(24)) u_s5_e2b (.a(req_v0x_r), .b(s_p2x_r), .bi(1'b0), .d(s5_e2_b), .bo());

  wire s5_e0_tl = (~s5_e0_a[23] && (s5_e0_a != 24'd0)) || ((s5_e0_a == 24'd0) && ~s5_e0_b[23] && (s5_e0_b != 24'd0));
  wire s5_e1_tl = (~s5_e1_a[23] && (s5_e1_a != 24'd0)) || ((s5_e1_a == 24'd0) && ~s5_e1_b[23] && (s5_e1_b != 24'd0));
  wire s5_e2_tl = (~s5_e2_a[23] && (s5_e2_a != 24'd0)) || ((s5_e2_a == 24'd0) && ~s5_e2_b[23] && (s5_e2_b != 24'd0));

  wire [47:0] s5_e0_step_xy, s5_e1_step_xy, s5_e2_step_xy;
  am_add #(.W(48)) u_s5_sxy0 (.a({{16{s5_e0_a[23]}}, s5_e0_a, 8'd0}), .b({{16{s5_e0_b[23]}}, s5_e0_b, 8'd0}), .ci(1'b0), .s(s5_e0_step_xy), .co());
  am_add #(.W(48)) u_s5_sxy1 (.a({{16{s5_e1_a[23]}}, s5_e1_a, 8'd0}), .b({{16{s5_e1_b[23]}}, s5_e1_b, 8'd0}), .ci(1'b0), .s(s5_e1_step_xy), .co());
  am_add #(.W(48)) u_s5_sxy2 (.a({{16{s5_e2_a[23]}}, s5_e2_a, 8'd0}), .b({{16{s5_e2_b[23]}}, s5_e2_b, 8'd0}), .ci(1'b0), .s(s5_e2_step_xy), .co());

  wire [15:0] s5_xmax_p1, s5_ymax_p1, s5_qxmax_m2, s5_qymax_m2;
  am_add #(.W(16)) u_s5_xmp1 (.a(s_xmax_r), .b(16'd1), .ci(1'b0), .s(s5_xmax_p1), .co());
  am_add #(.W(16)) u_s5_ymp1 (.a(s_ymax_r), .b(16'd1), .ci(1'b0), .s(s5_ymax_p1), .co());
  am_sub #(.W(16)) u_s5_qxmm2 (.a({s5_xmax_p1[15:1], 1'b0}), .b(16'd2), .bi(1'b0), .d(s5_qxmax_m2), .bo());
  am_sub #(.W(16)) u_s5_qymm2 (.a({s5_ymax_p1[15:1], 1'b0}), .b(16'd2), .bi(1'b0), .d(s5_qymax_m2), .bo());

  // =========================================================================
  // Setup Shared FP32 Units for rcp_area_approx
  // =========================================================================
  // 1) s32_to_fp32 (2 cycles)
  wire [31:0] rcp_i2f_in = s_area2_r[31:0];
  wire        rcp_i2f_sign = rcp_i2f_in[31];
  wire [30:0] rcp_i2f_neg;
  am_sub #(.W(31)) u_rcp_i2f_neg (.a(31'd0), .b(rcp_i2f_in[30:0]), .bi(1'b0), .d(rcp_i2f_neg), .bo());
  wire [30:0] rcp_i2f_abs = rcp_i2f_sign ? rcp_i2f_neg : rcp_i2f_in[30:0];
  wire [30:0] rcp_i2f_rev = {
    rcp_i2f_abs[0],  rcp_i2f_abs[1],  rcp_i2f_abs[2],  rcp_i2f_abs[3],
    rcp_i2f_abs[4],  rcp_i2f_abs[5],  rcp_i2f_abs[6],  rcp_i2f_abs[7],
    rcp_i2f_abs[8],  rcp_i2f_abs[9],  rcp_i2f_abs[10], rcp_i2f_abs[11],
    rcp_i2f_abs[12], rcp_i2f_abs[13], rcp_i2f_abs[14], rcp_i2f_abs[15],
    rcp_i2f_abs[16], rcp_i2f_abs[17], rcp_i2f_abs[18], rcp_i2f_abs[19],
    rcp_i2f_abs[20], rcp_i2f_abs[21], rcp_i2f_abs[22], rcp_i2f_abs[23],
    rcp_i2f_abs[24], rcp_i2f_abs[25], rcp_i2f_abs[26], rcp_i2f_abs[27],
    rcp_i2f_abs[28], rcp_i2f_abs[29], rcp_i2f_abs[30]
  };
  wire [31:0] rcp_i2f_oh = {
    rcp_i2f_rev[30:0] == 31'd0,
    rcp_i2f_rev[30] && rcp_i2f_rev[29:0] == 30'd0,
    rcp_i2f_rev[29] && rcp_i2f_rev[28:0] == 29'd0,
    rcp_i2f_rev[28] && rcp_i2f_rev[27:0] == 28'd0,
    rcp_i2f_rev[27] && rcp_i2f_rev[26:0] == 27'd0,
    rcp_i2f_rev[26] && rcp_i2f_rev[25:0] == 26'd0,
    rcp_i2f_rev[25] && rcp_i2f_rev[24:0] == 25'd0,
    rcp_i2f_rev[24] && rcp_i2f_rev[23:0] == 24'd0,
    rcp_i2f_rev[23] && rcp_i2f_rev[22:0] == 23'd0,
    rcp_i2f_rev[22] && rcp_i2f_rev[21:0] == 22'd0,
    rcp_i2f_rev[21] && rcp_i2f_rev[20:0] == 21'd0,
    rcp_i2f_rev[20] && rcp_i2f_rev[19:0] == 20'd0,
    rcp_i2f_rev[19] && rcp_i2f_rev[18:0] == 19'd0,
    rcp_i2f_rev[18] && rcp_i2f_rev[17:0] == 18'd0,
    rcp_i2f_rev[17] && rcp_i2f_rev[16:0] == 17'd0,
    rcp_i2f_rev[16] && rcp_i2f_rev[15:0] == 16'd0,
    rcp_i2f_rev[15] && rcp_i2f_rev[14:0] == 15'd0,
    rcp_i2f_rev[14] && rcp_i2f_rev[13:0] == 14'd0,
    rcp_i2f_rev[13] && rcp_i2f_rev[12:0] == 13'd0,
    rcp_i2f_rev[12] && rcp_i2f_rev[11:0] == 12'd0,
    rcp_i2f_rev[11] && rcp_i2f_rev[10:0] == 11'd0,
    rcp_i2f_rev[10] && rcp_i2f_rev[9:0]  == 10'd0,
    rcp_i2f_rev[9]  && rcp_i2f_rev[8:0]  == 9'd0,
    rcp_i2f_rev[8]  && rcp_i2f_rev[7:0]  == 8'd0,
    rcp_i2f_rev[7]  && rcp_i2f_rev[6:0]  == 7'd0,
    rcp_i2f_rev[6]  && rcp_i2f_rev[5:0]  == 6'd0,
    rcp_i2f_rev[5]  && rcp_i2f_rev[4:0]  == 5'd0,
    rcp_i2f_rev[4]  && rcp_i2f_rev[3:0]  == 4'd0,
    rcp_i2f_rev[3]  && rcp_i2f_rev[2:0]  == 3'd0,
    rcp_i2f_rev[2]  && rcp_i2f_rev[1:0]  == 2'd0,
    rcp_i2f_rev[1]  && !rcp_i2f_rev[0],
    rcp_i2f_rev[0]
  };
  wire [4:0] rcp_i2f_lz = {
    |rcp_i2f_oh[31:16],
    |{rcp_i2f_oh[31:24], rcp_i2f_oh[15:8]},
    |{rcp_i2f_oh[31:28], rcp_i2f_oh[23:20], rcp_i2f_oh[15:12], rcp_i2f_oh[7:4]},
    |{rcp_i2f_oh[31:30], rcp_i2f_oh[27:26], rcp_i2f_oh[23:22], rcp_i2f_oh[19:18], rcp_i2f_oh[15:14], rcp_i2f_oh[11:10], rcp_i2f_oh[7:6], rcp_i2f_oh[3:2]},
    rcp_i2f_oh[31] | rcp_i2f_oh[29] | rcp_i2f_oh[27] | rcp_i2f_oh[25] | rcp_i2f_oh[23] | rcp_i2f_oh[21] | rcp_i2f_oh[19] | rcp_i2f_oh[17] | rcp_i2f_oh[15] | rcp_i2f_oh[13] | rcp_i2f_oh[11] | rcp_i2f_oh[9] | rcp_i2f_oh[7] | rcp_i2f_oh[5] | rcp_i2f_oh[3] | rcp_i2f_oh[1]
  };

  reg        rcp_i2f_sign_r;
  reg [30:0] rcp_i2f_abs_r;
  reg [4:0]  rcp_i2f_lz_r;
  reg        rcp_i2f_negmax_r;
  reg [32:0] rcp_i2f_shifted_r;

  wire [5:0]  rcp_i2f_shamt;
  wire [32:0] rcp_i2f_shifted;
  wire [23:0] rcp_i2f_rnd_inc;
  wire [6:0]  rcp_i2f_bexp_hi;
  wire [7:0]  rcp_i2f_bexp_ovf;
  am_add #(.W(6))  u_rcp_i2f_shamt (.a({1'b0, rcp_i2f_lz_r}), .b(6'h03), .ci(1'b0), .s(rcp_i2f_shamt), .co());
  am_shift #(.W(33), .SW(6), .DIR(2)) u_rcp_i2f_shll (.a({2'b00, rcp_i2f_abs_r}), .amt(rcp_i2f_shamt), .left(1'b1), .arith(1'b0), .y(rcp_i2f_shifted));
  am_add #(.W(24)) u_rcp_i2f_rnd   (.a({1'b0, rcp_i2f_shifted_r[32:10]}), .b(24'd1), .ci(1'b0), .s(rcp_i2f_rnd_inc), .co());
  am_sub #(.W(7))  u_rcp_i2f_bhi   (.a(7'h4e), .b({3'b000, rcp_i2f_lz_r[4:1]}), .bi(1'b0), .d(rcp_i2f_bexp_hi), .bo());
  am_sub #(.W(8))  u_rcp_i2f_bovf  (.a(8'h9e), .b({3'b000, rcp_i2f_lz_r}), .bi(1'b0), .d(rcp_i2f_bexp_ovf), .bo());

  wire [2:0]  rcp_i2f_norm_chk = {rcp_i2f_shifted_r[9:8], rcp_i2f_shifted_r[7] | (rcp_i2f_shifted_r[6:3] != 4'd0)};
  wire [1:0]  rcp_i2f_hw_chk   = rcp_i2f_shifted_r[10:9];
  wire [23:0] rcp_i2f_frac24   = ((rcp_i2f_norm_chk > 3'd4) || (rcp_i2f_hw_chk == 2'd3)) ? rcp_i2f_rnd_inc : {1'b0, rcp_i2f_shifted_r[32:10]};
  wire [7:0]  rcp_i2f_bexp0    = {rcp_i2f_bexp_hi, ~rcp_i2f_lz_r[0]};
  wire [7:0]  rcp_i2f_bexp1    = rcp_i2f_frac24[23] ? rcp_i2f_bexp_ovf : rcp_i2f_bexp0;
  wire [22:0] rcp_i2f_frac23   = rcp_i2f_frac24[22:0];
  wire        rcp_i2f_nz       = rcp_i2f_bexp1[7] | (&rcp_i2f_bexp1[6:0]) | (rcp_i2f_frac23 != 23'd0);
  wire [31:0] rcp_i2f_out      = {
    rcp_i2f_negmax_r | (~rcp_i2f_negmax_r & rcp_i2f_nz & rcp_i2f_sign_r),
    rcp_i2f_negmax_r ? 8'h9e : (rcp_i2f_bexp1 & {8{rcp_i2f_nz}}),
    rcp_i2f_frac23 & {23{~(rcp_i2f_negmax_r | ~rcp_i2f_nz)}}
  };

  // 2) Shared Setup fp32_mul (3 cycles)
  reg [31:0] rcp_i2f_out_r;
  reg [31:0] rcp_a_r, rcp_b_r, rcp_approx_r, rcp_sq_r;
  reg [31:0] smul_a_r, smul_b_r;

  wire smul_en = (fsm_r == ST_RCP_SQ_0) || (fsm_r == ST_RCP_SQ_1) || (fsm_r == ST_RCP_SQ_2) ||
                 (fsm_r == ST_RCP_M1_0) || (fsm_r == ST_RCP_M1_1) || (fsm_r == ST_RCP_M1_2) ||
                 (fsm_r == ST_RCP_M2_0) || (fsm_r == ST_RCP_M2_1) || (fsm_r == ST_RCP_M2_2) ||
                 (fsm_r == ST_RCP_M3_0) || (fsm_r == ST_RCP_M3_1) || (fsm_r == ST_RCP_M3_2) ||
                 (fsm_r == ST_RCP_M4_0) || (fsm_r == ST_RCP_M4_1) || (fsm_r == ST_RCP_M4_2);

  wire [47:0] smul_prod;
  am_mul #(.AW(24), .BW(24), .SIGNED(0), .LAT(2)) u_setup_fp_mul (
    .clk(clk), .en(smul_en),
    .a({1'b1, smul_a_r[22:0]}),
    .b({1'b1, smul_b_r[22:0]}),
    .p(smul_prod)
  );

  // Align metadata across 2 cycles of am_mul
  wire        smul_a_ez   = (smul_a_r[30:23] == 8'h00);
  wire        smul_b_ez   = (smul_b_r[30:23] == 8'h00);
  wire        smul_nz     = ~(smul_a_ez | smul_b_ez);
  wire [8:0]  smul_exp_s0;
  wire [9:0]  smul_exp_s1;
  am_add #(.W(9))  u_smul_e0 (.a({1'b0, smul_a_r[30:23]}), .b({1'b0, smul_b_r[30:23]}), .ci(1'b0), .s(smul_exp_s0), .co());
  am_add #(.W(10)) u_smul_e1 (.a({1'b0, smul_exp_s0}), .b(10'h381), .ci(1'b0), .s(smul_exp_s1), .co());

  wire smul_a_inf = (smul_a_r[30:23] == 8'hff) && (smul_a_r[22:0] == 23'd0);
  wire smul_b_inf = (smul_b_r[30:23] == 8'hff) && (smul_b_r[22:0] == 23'd0);
  wire smul_a_nan = (smul_a_r[30:23] == 8'hff) && (smul_a_r[22:0] != 23'd0);
  wire smul_b_nan = (smul_b_r[30:23] == 8'hff) && (smul_b_r[22:0] != 23'd0);

  reg [9:0] smul_exp_r1, smul_exp_r2;
  reg       smul_has0_r1, smul_has0_r2;
  reg       smul_inf_r1,  smul_inf_r2;
  reg       smul_nan_r1,  smul_nan_r2;
  reg       smul_sgn_r1,  smul_sgn_r2;
  reg       smul_nz_r1,   smul_nz_r2;

  always @(posedge clk) begin
    if (smul_en) begin
      smul_exp_r1  <= smul_exp_s1 & {10{smul_nz}};
      smul_has0_r1 <= smul_a_ez | smul_b_ez;
      smul_inf_r1  <= smul_a_inf | smul_b_inf;
      smul_nan_r1  <= smul_a_nan | smul_b_nan | ((smul_a_ez | smul_b_ez) & (smul_a_inf | smul_b_inf));
      smul_sgn_r1  <= smul_a_r[31] ^ smul_b_r[31];
      smul_nz_r1   <= smul_nz;

      smul_exp_r2  <= smul_exp_r1;
      smul_has0_r2 <= smul_has0_r1;
      smul_inf_r2  <= smul_inf_r1;
      smul_nan_r2  <= smul_nan_r1;
      smul_sgn_r2  <= smul_sgn_r1;
      smul_nz_r2   <= smul_nz_r1;
    end
  end

  wire [47:0] smul_frac_m = smul_prod & {48{smul_nz_r2}};
  wire [47:0] smul_frac_n;
  wire [9:0]  smul_exp2;
  am_shift #(.W(48), .SW(1), .DIR(1)) u_smul_sh (.a(smul_frac_m), .amt(smul_frac_m[47]), .left(1'b0), .arith(1'b0), .y(smul_frac_n));
  am_add #(.W(10)) u_smul_e2   (.a(smul_exp_r2), .b({9'd0, smul_frac_m[47]}), .ci(1'b0), .s(smul_exp2), .co());

  reg [47:0] smul_frac_n_r3;
  reg        smul_frac_m0_r3;
  reg [9:0]  smul_exp2_r3;
  reg        smul_has0_r3, smul_inf_r3, smul_nan_r3, smul_sgn_r3;

  wire [46:0] smul_sig = ($signed(smul_exp2_r3) <= $signed(10'd0)) ?
                         {1'b0, smul_frac_n_r3[46:2], smul_frac_n_r3[1] | smul_frac_n_r3[0] | smul_frac_m0_r3} :
                         {smul_frac_n_r3[46:1], smul_frac_n_r3[0] | smul_frac_m0_r3};
  wire [22:0] smul_unrnd = smul_sig[45:23];
  wire        smul_rnd_up = smul_sig[22] & (smul_sig[23] | (|smul_sig[21:0]));

  reg [22:0] smul_unrnd_r4;
  reg        smul_rnd_up_r4;
  reg [9:0]  smul_exp2_r4;
  reg        smul_has0_r4, smul_inf_r4, smul_nan_r4, smul_sgn_r4;

  wire [9:0]  smul_exp2_p1;
  am_add #(.W(10)) u_smul_e2p1 (.a(smul_exp2_r4), .b(10'd1), .ci(1'b0), .s(smul_exp2_p1), .co());
  wire [22:0] smul_rnd_frac;
  am_add #(.W(23)) u_smul_rf (.a(smul_unrnd_r4), .b({22'd0, smul_rnd_up_r4}), .ci(1'b0), .s(smul_rnd_frac), .co());
  wire [9:0]  smul_bexp = ((&smul_unrnd_r4) & smul_rnd_up_r4) ? smul_exp2_p1 : smul_exp2_r4;
  wire        smul_uf   = ($signed(smul_bexp) <= $signed(10'd0));
  wire        smul_ovf  = ($signed(smul_bexp) >= $signed(10'd255));
  wire [31:0] smul_out  = {
    ~smul_nan_r4 & smul_sgn_r4,
    (smul_nan_r4 | smul_inf_r4) ? 8'hff : ((smul_ovf ? 8'hff : smul_bexp[7:0]) & {8{~(smul_has0_r4 | smul_uf)}}),
    smul_nan_r4 ? 23'h400000 : (smul_rnd_frac & {23{~(smul_inf_r4 | smul_has0_r4 | smul_uf | smul_ovf)}})
  };

  // rsqrt approx step: 27'h2f9_bace - {1'b0, rcp_sq_r[31:6]}
  wire [26:0] rcp_apx_sub;
  am_sub #(.W(27)) u_rcp_apx (.a(27'h2f9_bace), .b({1'b0, rcp_sq_r[31:6]}), .bi(1'b0), .d(rcp_apx_sub), .bo());
  wire [31:0] rcp_apx_val = {rcp_apx_sub, ~rcp_sq_r[5:1]};
  wire [7:0]  rcp_apx_half_exp;
  am_add #(.W(8)) u_rcp_apx_hexp (.a(rcp_approx_r[30:23]), .b(8'hff), .ci(1'b0), .s(rcp_apx_half_exp), .co());
  wire [31:0] rcp_apx_half = {rcp_approx_r[31], rcp_apx_half_exp, rcp_approx_r[22:0]};

  // 3) Setup fp32_sub (1.5 - rcp_a_r) -> 4 cycles
  reg [7:0]  ssub_xb_r1, ssub_yb_r1, ssub_sh_r1;
  reg [22:0] ssub_xf_r1, ssub_yf_r1;
  reg        ssub_xs_r1, ssub_ys_r1, ssub_ovf_r1;
  reg [24:0] ssub_xdd_r1;

  wire [8:0]  ssub_full;
  wire [7:0]  ssub_sh_s0;
  am_add #(.W(9)) u_ssub_full (.a(9'h07f), .b({1'b0, ~rcp_a_r[30:23]}), .ci(1'b0), .s(ssub_full), .co());
  wire ssub_ovf_s0 = ssub_full[8];
  wire [7:0]  ssub_nar = ssub_full[7:0] ^ {8{~ssub_ovf_s0}};
  am_add #(.W(8)) u_ssub_sh (.a(ssub_nar), .b({7'd0, ssub_ovf_s0}), .ci(1'b0), .s(ssub_sh_s0), .co());
  wire [7:0]  ssub_xb_s0 = ssub_ovf_s0 ? 8'h7f : rcp_a_r[30:23];
  wire [22:0] ssub_xf_s0 = ssub_ovf_s0 ? 23'h400000 : rcp_a_r[22:0];
  wire [24:0] ssub_wx_s0 = {1'b0, (ssub_xb_s0 != 8'h00), ssub_xf_s0 & {23{ssub_xb_s0 != 8'h00}}};
  wire [24:0] ssub_wx_neg;
  am_sub #(.W(25)) u_ssub_negx (.a(25'd0), .b(ssub_wx_s0), .bi(1'b0), .d(ssub_wx_neg), .bo());

  wire [26:0] ssub_shrl;
  wire [27:0] ssub_shll;
  am_shift #(.W(27), .SW(8), .DIR(1)) u_ssub_shrl (.a({ssub_yb_r1 != 8'h00, ssub_yf_r1 & {23{ssub_yb_r1 != 8'h00}}, 3'b000}), .amt(ssub_sh_r1), .left(1'b0), .arith(1'b0), .y(ssub_shrl));
  am_shift #(.W(28), .SW(8), .DIR(2)) u_ssub_shll (.a(28'hfff_ffff), .amt(ssub_sh_r1), .left(1'b1), .arith(1'b0), .y(ssub_shll));
  wire ssub_stk_s1 = ({1'b0, ~ssub_yf_r1} | ~{24{ssub_yb_r1 != 8'h00}} | ssub_shll[26:3]) != 24'hff_ffff;

  reg [26:0] ssub_shrl_r1b;
  reg        ssub_stk_r1b;
  reg [24:0] ssub_xdd_r1b;
  reg [7:0]  ssub_xb_r1b, ssub_yb_r1b;
  reg [22:0] ssub_xf_r1b, ssub_yf_r1b;
  reg        ssub_xs_r1b, ssub_ys_r1b;

  wire [25:0] ssub_add26;
  am_add #(.W(26)) u_ssub_add (.a({ssub_xdd_r1b[24], ssub_xdd_r1b}), .b({2'b00, ssub_shrl_r1b[26:3]}), .ci(1'b0), .s(ssub_add26), .co());
  wire [27:0] ssub_frac_s1b = {ssub_add26[24:0], ssub_shrl_r1b[2:1], ssub_shrl_r1b[0] | ssub_stk_r1b};

  reg [27:0] ssub_frac_r2;
  reg        ssub_neg_r2, ssub_fzero_r2;
  reg [7:0]  ssub_xb_r2, ssub_yb_r2;
  reg [22:0] ssub_xf_r2, ssub_yf_r2;
  reg        ssub_xs_r2, ssub_ys_r2;

  wire [27:0] ssub_neg28;
  am_sub #(.W(28)) u_ssub_neg28 (.a(28'd0), .b(ssub_frac_r2), .bi(1'b0), .d(ssub_neg28), .bo());
  wire [27:0] ssub_xbs = ssub_neg_r2 ? ssub_neg28 : ssub_frac_r2;

  // 28-bit CLZ for fp32_sub
  wire [27:0] ssub_rev = {
    ssub_xbs[0],  ssub_xbs[1],  ssub_xbs[2],  ssub_xbs[3],
    ssub_xbs[4],  ssub_xbs[5],  ssub_xbs[6],  ssub_xbs[7],
    ssub_xbs[8],  ssub_xbs[9],  ssub_xbs[10], ssub_xbs[11],
    ssub_xbs[12], ssub_xbs[13], ssub_xbs[14], ssub_xbs[15],
    ssub_xbs[16], ssub_xbs[17], ssub_xbs[18], ssub_xbs[19],
    ssub_xbs[20], ssub_xbs[21], ssub_xbs[22], ssub_xbs[23],
    ssub_xbs[24], ssub_xbs[25], ssub_xbs[26], ssub_xbs[27]
  };
  wire [27:0] ssub_oh = {
    ssub_rev[26:0] == 27'd0,
    ssub_rev[26] && ssub_rev[25:0] == 26'd0,
    ssub_rev[25] && ssub_rev[24:0] == 25'd0,
    ssub_rev[24] && ssub_rev[23:0] == 24'd0,
    ssub_rev[23] && ssub_rev[22:0] == 23'd0,
    ssub_rev[22] && ssub_rev[21:0] == 22'd0,
    ssub_rev[21] && ssub_rev[20:0] == 21'd0,
    ssub_rev[20] && ssub_rev[19:0] == 20'd0,
    ssub_rev[19] && ssub_rev[18:0] == 19'd0,
    ssub_rev[18] && ssub_rev[17:0] == 18'd0,
    ssub_rev[17] && ssub_rev[16:0] == 17'd0,
    ssub_rev[16] && ssub_rev[15:0] == 16'd0,
    ssub_rev[15] && ssub_rev[14:0] == 15'd0,
    ssub_rev[14] && ssub_rev[13:0] == 14'd0,
    ssub_rev[13] && ssub_rev[12:0] == 13'd0,
    ssub_rev[12] && ssub_rev[11:0] == 12'd0,
    ssub_rev[11] && ssub_rev[10:0] == 11'd0,
    ssub_rev[10] && ssub_rev[9:0]  == 10'd0,
    ssub_rev[9]  && ssub_rev[8:0]  == 9'd0,
    ssub_rev[8]  && ssub_rev[7:0]  == 8'd0,
    ssub_rev[7]  && ssub_rev[6:0]  == 7'd0,
    ssub_rev[6]  && ssub_rev[5:0]  == 6'd0,
    ssub_rev[5]  && ssub_rev[4:0]  == 5'd0,
    ssub_rev[4]  && ssub_rev[3:0]  == 4'd0,
    ssub_rev[3]  && ssub_rev[2:0]  == 3'd0,
    ssub_rev[2]  && ssub_rev[1:0]  == 2'd0,
    ssub_rev[1]  && !ssub_rev[0],
    ssub_rev[0]
  };
  wire [4:0] ssub_clz_s2 = {
    |ssub_oh[27:16],
    |{ssub_oh[27:24], ssub_oh[15:8]},
    |{ssub_oh[23:20], ssub_oh[15:12], ssub_oh[7:4]},
    |{ssub_oh[27:26], ssub_oh[23:22], ssub_oh[19:18], ssub_oh[15:14], ssub_oh[11:10], ssub_oh[7:6], ssub_oh[3:2]},
    ssub_oh[27] | ssub_oh[25] | ssub_oh[23] | ssub_oh[21] | ssub_oh[19] | ssub_oh[17] | ssub_oh[15] | ssub_oh[13] | ssub_oh[11] | ssub_oh[9] | ssub_oh[7] | ssub_oh[5] | ssub_oh[3] | ssub_oh[1]
  };

  reg [27:0] ssub_xbs_r3;
  reg [4:0]  ssub_clz_r3;
  reg        ssub_neg_r3, ssub_fzero_r3;
  reg [7:0]  ssub_xb_r3, ssub_yb_r3;
  reg [22:0] ssub_xf_r3, ssub_yf_r3;
  reg        ssub_xs_r3, ssub_ys_r3;

  wire [25:0] ssub_snorm;
  wire [8:0]  ssub_xb_p1;
  wire [9:0]  ssub_bexp0, ssub_bexp0_p1;
  wire [22:0] ssub_rnd_frac;
  am_shift #(.W(26), .SW(5), .DIR(2)) u_ssub_snorm (.a(ssub_xbs_r3[27:2]), .amt(ssub_clz_r3), .left(1'b1), .arith(1'b0), .y(ssub_snorm));
  am_add #(.W(9))  u_ssub_xbp1 (.a({1'b0, ssub_xb_r3}), .b(9'd1), .ci(1'b0), .s(ssub_xb_p1), .co());
  am_sub #(.W(10)) u_ssub_be0  (.a({1'b0, ssub_xb_p1}), .b({5'd0, ssub_clz_r3}), .bi(1'b0), .d(ssub_bexp0), .bo());
  am_add #(.W(10)) u_ssub_bep1 (.a(ssub_bexp0), .b(10'd1), .ci(1'b0), .s(ssub_bexp0_p1), .co());
  wire [22:0] ssub_unrnd = ssub_snorm[24:2];
  wire ssub_rnd_up = ssub_xbs_r3[27] ? (ssub_xbs_r3[3] & (ssub_xbs_r3[4] | (|ssub_xbs_r3[2:0]))) :
                     (ssub_xbs_r3[26] ? (ssub_xbs_r3[2] & (ssub_xbs_r3[3] | (|ssub_xbs_r3[1:0]))) :
                     (ssub_xbs_r3[25] & ssub_xbs_r3[1] & (ssub_xbs_r3[2] | ssub_xbs_r3[0])));
  am_add #(.W(23)) u_ssub_rf (.a(ssub_unrnd), .b({22'd0, ssub_rnd_up}), .ci(1'b0), .s(ssub_rnd_frac), .co());
  wire [9:0] ssub_bexp = ((&ssub_unrnd) & ssub_rnd_up) ? ssub_bexp0_p1 : ssub_bexp0;
  wire ssub_x_inf = (ssub_xb_r3 == 8'hff) && (ssub_xf_r3 == 23'd0);
  wire ssub_y_inf = (ssub_yb_r3 == 8'hff) && (ssub_yf_r3 == 23'd0);
  wire ssub_x_nan = (ssub_xb_r3 == 8'hff) && (ssub_xf_r3 != 23'd0);
  wire ssub_y_nan = (ssub_yb_r3 == 8'hff) && (ssub_yf_r3 != 23'd0);
  wire ssub_pinf  = (ssub_x_inf & ~ssub_xs_r3) | (ssub_y_inf & ~ssub_ys_r3);
  wire ssub_ninf  = (ssub_x_inf & ssub_xs_r3)  | (ssub_y_inf & ssub_ys_r3);
  wire ssub_nan   = ssub_x_nan | ssub_y_nan | (ssub_pinf & ssub_ninf);
  wire ssub_inf   = ssub_x_inf | ssub_y_inf;
  wire ssub_uf    = ($signed(ssub_bexp) <= $signed(10'd0));
  wire ssub_ovf   = ($signed(ssub_bexp) >= $signed(10'd255));
  wire ssub_rsgn0 = ssub_fzero_r3 ? (1'b0 & ~rcp_a_r[31]) : (ssub_neg_r3 ? ~ssub_ys_r3 : ssub_ys_r3);
  wire ssub_rsgn1 = ssub_inf ? ~ssub_pinf : ssub_rsgn0;
  wire [31:0] ssub_out = {
    ~ssub_nan & ssub_rsgn1,
    (ssub_nan | ssub_inf) ? 8'hff : ((ssub_ovf ? 8'hff : ssub_bexp[7:0]) & {8{~(ssub_fzero_r3 | ssub_uf)}}),
    ssub_nan ? 23'h400000 : (ssub_rnd_frac & {23{~(ssub_inf | ssub_fzero_r3 | ssub_uf | ssub_ovf)}})
  };

  // =========================================================================
  // Setup & Scan FSM Control
  // =========================================================================
  wire [15:0] scan_next_qx, scan_next_qy;
  am_add #(.W(16)) u_scan_nqx (.a(qx_r), .b(16'd2), .ci(1'b0), .s(scan_next_qx), .co());
  am_add #(.W(16)) u_scan_nqy (.a(qy_r), .b(16'd2), .ci(1'b0), .s(scan_next_qy), .co());
  wire scan_row_done = ($signed(qx_r) >= $signed(qxmax_m2_r));
  wire [15:0] scan_eff_qy = scan_row_done ? scan_next_qy : qy_r;
  wire scan_is_last = scan_row_done && ($signed(qy_r) >= $signed(qymax_m2_r));

  always @(posedge clk) begin
    if (!rst_n) begin
      fsm_r <= ST_IDLE;
    end else begin
      case (fsm_r)
        ST_IDLE:       if (_tri_req_vld && !scan_pipe_busy) fsm_r <= ST_S0;
        ST_S0:         fsm_r <= ST_S1;
        ST_S1:         fsm_r <= ST_S2;
        ST_S2:         fsm_r <= ST_S3;
        ST_S3:         fsm_r <= ST_S4;
        ST_S4:         fsm_r <= s4_empty ? ST_EMPTY_OUT : ST_S5;
        ST_S5:         fsm_r <= ST_RCP_I2F_1;
        ST_RCP_I2F_1:  fsm_r <= ST_RCP_I2F_2;
        ST_RCP_I2F_2:  fsm_r <= ST_RCP_I2F_3;
        ST_RCP_I2F_3:  fsm_r <= ST_RCP_I2F_4;
        ST_RCP_I2F_4:  fsm_r <= ST_RCP_SQ_0;
        ST_RCP_SQ_0:   fsm_r <= ST_RCP_SQ_1;
        ST_RCP_SQ_1:   fsm_r <= ST_RCP_SQ_2;
        ST_RCP_SQ_2:   fsm_r <= ST_RCP_SQ_3;
        ST_RCP_SQ_3:   fsm_r <= ST_RCP_SQ_4;
        ST_RCP_SQ_4:   fsm_r <= ST_RCP_APX;
        ST_RCP_APX:    fsm_r <= ST_RCP_M1_0;
        ST_RCP_M1_0:   fsm_r <= ST_RCP_M1_1;
        ST_RCP_M1_1:   fsm_r <= ST_RCP_M1_2;
        ST_RCP_M1_2:   fsm_r <= ST_RCP_M1_3;
        ST_RCP_M1_3:   fsm_r <= ST_RCP_M1_4;
        ST_RCP_M1_4:   fsm_r <= ST_RCP_M2_0;
        ST_RCP_M2_0:   fsm_r <= ST_RCP_M2_1;
        ST_RCP_M2_1:   fsm_r <= ST_RCP_M2_2;
        ST_RCP_M2_2:   fsm_r <= ST_RCP_M2_3;
        ST_RCP_M2_3:   fsm_r <= ST_RCP_M2_4;
        ST_RCP_M2_4:   fsm_r <= ST_RCP_SUB_0;
        ST_RCP_SUB_0:  fsm_r <= ST_RCP_SUB_1a;
        ST_RCP_SUB_1a: fsm_r <= ST_RCP_SUB_1b;
        ST_RCP_SUB_1b: fsm_r <= ST_RCP_SUB_2;
        ST_RCP_SUB_2:  fsm_r <= ST_RCP_SUB_3;
        ST_RCP_SUB_3:  fsm_r <= ST_RCP_M3_0;
        ST_RCP_M3_0:   fsm_r <= ST_RCP_M3_1;
        ST_RCP_M3_1:   fsm_r <= ST_RCP_M3_2;
        ST_RCP_M3_2:   fsm_r <= ST_RCP_M3_3;
        ST_RCP_M3_3:   fsm_r <= ST_RCP_M3_4;
        ST_RCP_M3_4:   fsm_r <= ST_RCP_M4_0;
        ST_RCP_M4_0:   fsm_r <= ST_RCP_M4_1;
        ST_RCP_M4_1:   fsm_r <= ST_RCP_M4_2;
        ST_RCP_M4_2:   fsm_r <= ST_RCP_M4_3;
        ST_RCP_M4_3:   fsm_r <= ST_RCP_M4_4;
        ST_RCP_M4_4:   fsm_r <= ST_SCAN;
        ST_SCAN:       if (pipe_en && scan_is_last) fsm_r <= ST_IDLE;
        ST_EMPTY_OUT:  if (pipe_en) fsm_r <= ST_IDLE;
        default:       fsm_r <= ST_IDLE;
      endcase
    end
  end

  // Setup datapath registers (reset-free)
  always @(posedge clk) begin
    if (fsm_r == ST_IDLE && _tri_req_vld && !scan_pipe_busy) begin
      req_v0x_r      <= _tri_req[242:219];
      req_v0y_r      <= _tri_req[218:195];
      req_v1x_r      <= _tri_req[194:171];
      req_v1y_r      <= _tri_req[170:147];
      req_v2x_r      <= _tri_req[146:123];
      req_v2y_r      <= _tri_req[122:99];
      req_smin_x_r   <= _tri_req[98:83];
      req_smin_y_r   <= _tri_req[82:67];
      req_smax_x_r   <= _tri_req[66:51];
      req_smax_y_r   <= _tri_req[50:35];
      req_rt_w_r     <= _tri_req[34:19];
      req_rt_h_r     <= _tri_req[18:3];
      req_cull_r     <= _tri_req[2:1];
      req_front_cw_r <= _tri_req[0];
    end

    if (fsm_r == ST_S0) begin
      s_dx1_r       <= s0_dx1;
      s_dy1_r       <= s0_dy1;
      s_dx2_r       <= s0_dx2;
      s_dy2_r       <= s0_dy2;
      s_min_sub_x_r <= s0_min_x;
      s_min_sub_y_r <= s0_min_y;
      s_max_sub_x_r <= s0_max_x;
      s_max_sub_y_r <= s0_max_y;
    end

    if (fsm_r == ST_S1) begin
      s_rt_xmin_r <= s1_rt_xmin;
      s_rt_ymin_r <= s1_rt_ymin;
      s_rt_xmax_r <= s1_rt_xmax;
      s_rt_ymax_r <= s1_rt_ymax;
    end

    if (fsm_r == ST_S2) begin
      s_xmin_r <= s2_xmin;
      s_ymin_r <= s2_ymin;
      s_xmax_r <= s2_xmax;
      s_ymax_r <= s2_ymax;
    end

    if (fsm_r == ST_S3) begin
      s_raw_area2_r  <= s3_raw_area2;
      s_bbox_empty_r <= s3_bbox_empty;
    end

    if (fsm_r == ST_S4) begin
      s_area2_r <= s4_area2;
      s_p1x_r   <= s4_ccw ? req_v1x_r : req_v2x_r;
      s_p1y_r   <= s4_ccw ? req_v1y_r : req_v2y_r;
      s_p2x_r   <= s4_ccw ? req_v2x_r : req_v1x_r;
      s_p2y_r   <= s4_ccw ? req_v2y_r : req_v1y_r;
    end

    if (fsm_r == ST_S5) begin
      e0_a_r         <= s5_e0_a;
      e0_b_r         <= s5_e0_b;
      e0_bias_neg1_r <= ~s5_e0_tl;
      e0_v0x_r       <= req_v0x_r;
      e0_v0y_r       <= req_v0y_r;
      e1_a_r         <= s5_e1_a;
      e1_b_r         <= s5_e1_b;
      e1_bias_neg1_r <= ~s5_e1_tl;
      e1_v0x_r       <= s_p1x_r;
      e1_v0y_r       <= s_p1y_r;
      e2_a_r         <= s5_e2_a;
      e2_b_r         <= s5_e2_b;
      e2_bias_neg1_r <= ~s5_e2_tl;
      e2_v0x_r       <= s_p2x_r;
      e2_v0y_r       <= s_p2y_r;
      e0_step_xy_r   <= s5_e0_step_xy;
      e1_step_xy_r   <= s5_e1_step_xy;
      e2_step_xy_r   <= s5_e2_step_xy;

      qx_r           <= {s_xmin_r[15:1], 1'b0};
      qy_r           <= {s_ymin_r[15:1], 1'b0};
      qxmin_r        <= {s_xmin_r[15:1], 1'b0};
      qxmax_m2_r     <= s5_qxmax_m2;
      qymax_m2_r     <= s5_qymax_m2;
    end else if (fsm_r == ST_SCAN && pipe_en && !scan_is_last) begin
      qx_r <= scan_row_done ? qxmin_r : scan_next_qx;
      qy_r <= scan_eff_qy;
    end

    // rcp_area_approx FSM steps
    if (fsm_r == ST_RCP_I2F_1) begin
      rcp_i2f_sign_r   <= rcp_i2f_sign;
      rcp_i2f_abs_r    <= rcp_i2f_abs;
      rcp_i2f_lz_r     <= rcp_i2f_lz;
      rcp_i2f_negmax_r <= (rcp_i2f_in == 32'h8000_0000);
    end
    if (fsm_r == ST_RCP_I2F_2) begin
      rcp_i2f_shifted_r <= rcp_i2f_shifted;
    end
    if (fsm_r == ST_RCP_I2F_3) begin
      rcp_i2f_out_r <= rcp_i2f_out;
    end
    if (fsm_r == ST_RCP_I2F_4) begin
      smul_a_r <= rcp_i2f_out_r;
      smul_b_r <= rcp_i2f_out_r;
    end
    if ((fsm_r == ST_RCP_SQ_2) || (fsm_r == ST_RCP_M1_2) || (fsm_r == ST_RCP_M2_2) || (fsm_r == ST_RCP_M3_2) || (fsm_r == ST_RCP_M4_2)) begin
      smul_frac_n_r3  <= smul_frac_n;
      smul_frac_m0_r3 <= smul_frac_m[0];
      smul_exp2_r3    <= smul_exp2;
      smul_has0_r3    <= smul_has0_r2;
      smul_inf_r3     <= smul_inf_r2;
      smul_nan_r3     <= smul_nan_r2;
      smul_sgn_r3     <= smul_sgn_r2;
    end
    if ((fsm_r == ST_RCP_SQ_3) || (fsm_r == ST_RCP_M1_3) || (fsm_r == ST_RCP_M2_3) || (fsm_r == ST_RCP_M3_3) || (fsm_r == ST_RCP_M4_3)) begin
      smul_unrnd_r4  <= smul_unrnd;
      smul_rnd_up_r4 <= smul_rnd_up;
      smul_exp2_r4   <= smul_exp2_r3;
      smul_has0_r4   <= smul_has0_r3;
      smul_inf_r4    <= smul_inf_r3;
      smul_nan_r4    <= smul_nan_r3;
      smul_sgn_r4    <= smul_sgn_r3;
    end
    if (fsm_r == ST_RCP_SQ_4) begin
      rcp_sq_r <= smul_out;
    end
    if (fsm_r == ST_RCP_APX) begin
      rcp_approx_r <= rcp_apx_val;
      smul_a_r     <= rcp_sq_r;
      smul_b_r     <= rcp_apx_val;
    end
    if (fsm_r == ST_RCP_M1_4) begin
      smul_a_r <= smul_out;
      smul_b_r <= rcp_apx_half;
    end
    if (fsm_r == ST_RCP_M2_4) begin
      rcp_a_r <= smul_out;
    end
    if (fsm_r == ST_RCP_SUB_0) begin
      ssub_xb_r1  <= ssub_xb_s0;
      ssub_yb_r1  <= ssub_ovf_s0 ? rcp_a_r[30:23] : 8'h7f;
      ssub_xf_r1  <= ssub_xf_s0;
      ssub_yf_r1  <= ssub_ovf_s0 ? rcp_a_r[22:0] : 23'h400000;
      ssub_xs_r1  <= ssub_ovf_s0 ? 1'b0 : ~rcp_a_r[31];
      ssub_ys_r1  <= ssub_ovf_s0 ? ~rcp_a_r[31] : 1'b0;
      ssub_ovf_r1 <= ssub_ovf_s0;
      ssub_sh_r1  <= ssub_sh_s0;
      ssub_xdd_r1 <= (1'b0 ^ ~rcp_a_r[31]) ? ssub_wx_neg : ssub_wx_s0;
    end
    if (fsm_r == ST_RCP_SUB_1a) begin
      ssub_shrl_r1b <= ssub_shrl;
      ssub_stk_r1b  <= ssub_stk_s1;
      ssub_xdd_r1b  <= ssub_xdd_r1;
      ssub_xb_r1b   <= ssub_xb_r1;
      ssub_yb_r1b   <= ssub_yb_r1;
      ssub_xf_r1b   <= ssub_xf_r1;
      ssub_yf_r1b   <= ssub_yf_r1;
      ssub_xs_r1b   <= ssub_xs_r1;
      ssub_ys_r1b   <= ssub_ys_r1;
    end
    if (fsm_r == ST_RCP_SUB_1b) begin
      ssub_frac_r2  <= ssub_frac_s1b;
      ssub_neg_r2   <= ssub_add26[25];
      ssub_fzero_r2 <= (ssub_add26 == 26'd0) && (ssub_shrl_r1b[2:1] == 2'b00) && !(ssub_shrl_r1b[0] | ssub_stk_r1b);
      ssub_xb_r2    <= ssub_xb_r1b;
      ssub_yb_r2    <= ssub_yb_r1b;
      ssub_xf_r2    <= ssub_xf_r1b;
      ssub_yf_r2    <= ssub_yf_r1b;
      ssub_xs_r2    <= ssub_xs_r1b;
      ssub_ys_r2    <= ssub_ys_r1b;
    end
    if (fsm_r == ST_RCP_SUB_2) begin
      ssub_xbs_r3   <= ssub_xbs;
      ssub_clz_r3   <= ssub_clz_s2;
      ssub_neg_r3   <= ssub_neg_r2;
      ssub_fzero_r3 <= ssub_fzero_r2;
      ssub_xb_r3    <= ssub_xb_r2;
      ssub_yb_r3    <= ssub_yb_r2;
      ssub_xf_r3    <= ssub_xf_r2;
      ssub_yf_r3    <= ssub_yf_r2;
      ssub_xs_r3    <= ssub_xs_r2;
      ssub_ys_r3    <= ssub_ys_r2;
    end
    if (fsm_r == ST_RCP_SUB_3) begin
      smul_a_r <= rcp_approx_r;
      smul_b_r <= ssub_out;
    end
    if (fsm_r == ST_RCP_M3_4) begin
      smul_a_r <= smul_out;
      smul_b_r <= 32'h3f80_0000;
    end
    if (fsm_r == ST_RCP_M4_4) begin
      rcp_area_r <= smul_out;
    end
  end

  // =========================================================================
  // SCAN Feedforward Pipeline (s1 .. s15)
  // =========================================================================
  // Stage s1: (qx, qy, last) -> dx, dy
  reg [15:0] s1_qx_r, s1_qy_r;
  reg        s1_last_r;
  wire [23:0] s1_cx0 = {s1_qx_r, 8'h80};
  wire [23:0] s1_cy0 = {s1_qy_r, 8'h80};

  wire [23:0] s1_dx0, s1_dy0, s1_dx1, s1_dy1, s1_dx2, s1_dy2;
  am_sub #(.W(24)) u_s1_dx0 (.a(s1_cx0), .b(e0_v0x_r), .bi(1'b0), .d(s1_dx0), .bo());
  am_sub #(.W(24)) u_s1_dy0 (.a(s1_cy0), .b(e0_v0y_r), .bi(1'b0), .d(s1_dy0), .bo());
  am_sub #(.W(24)) u_s1_dx1 (.a(s1_cx0), .b(e1_v0x_r), .bi(1'b0), .d(s1_dx1), .bo());
  am_sub #(.W(24)) u_s1_dy1 (.a(s1_cy0), .b(e1_v0y_r), .bi(1'b0), .d(s1_dy1), .bo());
  am_sub #(.W(24)) u_s1_dx2 (.a(s1_cx0), .b(e2_v0x_r), .bi(1'b0), .d(s1_dx2), .bo());
  am_sub #(.W(24)) u_s1_dy2 (.a(s1_cy0), .b(e2_v0y_r), .bi(1'b0), .d(s1_dy2), .bo());

  // Stage s2 -> s3 -> s4: 6x am_mul(LAT=2)
  reg [15:0] s2_qx_r, s2_qy_r, s3_qx_r, s3_qy_r, s4_qx_r, s4_qy_r;
  reg        s2_last_r, s3_last_r, s4_last_r;
  reg [23:0] s2_dx0_r, s2_dy0_r, s2_dx1_r, s2_dy1_r, s2_dx2_r, s2_dy2_r;

  wire [47:0] m_e0_ax, m_e0_by, m_e1_ax, m_e1_by, m_e2_ax, m_e2_by;
  am_mul #(.AW(24), .BW(24), .SIGNED(1), .LAT(2)) u_m_e0_ax (.clk(clk), .en(pipe_en), .a(e0_a_r), .b(s2_dx0_r), .p(m_e0_ax));
  am_mul #(.AW(24), .BW(24), .SIGNED(1), .LAT(2)) u_m_e0_by (.clk(clk), .en(pipe_en), .a(e0_b_r), .b(s2_dy0_r), .p(m_e0_by));
  am_mul #(.AW(24), .BW(24), .SIGNED(1), .LAT(2)) u_m_e1_ax (.clk(clk), .en(pipe_en), .a(e1_a_r), .b(s2_dx1_r), .p(m_e1_ax));
  am_mul #(.AW(24), .BW(24), .SIGNED(1), .LAT(2)) u_m_e1_by (.clk(clk), .en(pipe_en), .a(e1_b_r), .b(s2_dy1_r), .p(m_e1_by));
  am_mul #(.AW(24), .BW(24), .SIGNED(1), .LAT(2)) u_m_e2_ax (.clk(clk), .en(pipe_en), .a(e2_a_r), .b(s2_dx2_r), .p(m_e2_ax));
  am_mul #(.AW(24), .BW(24), .SIGNED(1), .LAT(2)) u_m_e2_by (.clk(clk), .en(pipe_en), .a(e2_b_r), .b(s2_dy2_r), .p(m_e2_by));

  // Stage s4: sum ax + by
  wire [47:0] s4_unb0, s4_unb1, s4_unb2;
  am_add #(.W(48)) u_s4_unb0 (.a(m_e0_ax), .b(m_e0_by), .ci(1'b0), .s(s4_unb0), .co());
  am_add #(.W(48)) u_s4_unb1 (.a(m_e1_ax), .b(m_e1_by), .ci(1'b0), .s(s4_unb1), .co());
  am_add #(.W(48)) u_s4_unb2 (.a(m_e2_ax), .b(m_e2_by), .ci(1'b0), .s(s4_unb2), .co());

  // Stage s5: 4-lane edge values + w0/w1 s32_to_fp32 stage 1
  reg [15:0] s5_qx_r, s5_qy_r;
  reg        s5_last_r;
  reg [47:0] s5_unb0_r, s5_unb1_r, s5_unb2_r;

  wire [47:0] s5_e0_l1, s5_e0_l2, s5_e0_l3;
  wire [47:0] s5_e1_l1, s5_e1_l2, s5_e1_l3;
  wire [47:0] s5_e2_l1, s5_e2_l2, s5_e2_l3;
  am_add #(.W(48)) u_s5_e0l1 (.a(s5_unb0_r), .b({{16{e0_a_r[23]}}, e0_a_r, 8'd0}), .ci(1'b0), .s(s5_e0_l1), .co());
  am_add #(.W(48)) u_s5_e0l2 (.a(s5_unb0_r), .b({{16{e0_b_r[23]}}, e0_b_r, 8'd0}), .ci(1'b0), .s(s5_e0_l2), .co());
  am_add #(.W(48)) u_s5_e0l3 (.a(s5_unb0_r), .b(e0_step_xy_r), .ci(1'b0), .s(s5_e0_l3), .co());
  am_add #(.W(48)) u_s5_e1l1 (.a(s5_unb1_r), .b({{16{e1_a_r[23]}}, e1_a_r, 8'd0}), .ci(1'b0), .s(s5_e1_l1), .co());
  am_add #(.W(48)) u_s5_e1l2 (.a(s5_unb1_r), .b({{16{e1_b_r[23]}}, e1_b_r, 8'd0}), .ci(1'b0), .s(s5_e1_l2), .co());
  am_add #(.W(48)) u_s5_e1l3 (.a(s5_unb1_r), .b(e1_step_xy_r), .ci(1'b0), .s(s5_e1_l3), .co());
  am_add #(.W(48)) u_s5_e2l1 (.a(s5_unb2_r), .b({{16{e2_a_r[23]}}, e2_a_r, 8'd0}), .ci(1'b0), .s(s5_e2_l1), .co());
  am_add #(.W(48)) u_s5_e2l2 (.a(s5_unb2_r), .b({{16{e2_b_r[23]}}, e2_b_r, 8'd0}), .ci(1'b0), .s(s5_e2_l2), .co());
  am_add #(.W(48)) u_s5_e2l3 (.a(s5_unb2_r), .b(e2_step_xy_r), .ci(1'b0), .s(s5_e2_l3), .co());

  // w0 = s5_unb1_r[31:0], w1 = s5_unb2_r[31:0] -> s32_to_fp32 stage 1
  wire [30:0] w0_neg, w1_neg;
  am_sub #(.W(31)) u_w0_neg (.a(31'd0), .b(s5_unb1_r[30:0]), .bi(1'b0), .d(w0_neg), .bo());
  am_sub #(.W(31)) u_w1_neg (.a(31'd0), .b(s5_unb2_r[30:0]), .bi(1'b0), .d(w1_neg), .bo());
  wire [30:0] w0_abs = s5_unb1_r[31] ? w0_neg : s5_unb1_r[30:0];
  wire [30:0] w1_abs = s5_unb2_r[31] ? w1_neg : s5_unb2_r[30:0];

  wire [30:0] w0_rev = {
    w0_abs[0],  w0_abs[1],  w0_abs[2],  w0_abs[3],  w0_abs[4],  w0_abs[5],  w0_abs[6],  w0_abs[7],
    w0_abs[8],  w0_abs[9],  w0_abs[10], w0_abs[11], w0_abs[12], w0_abs[13], w0_abs[14], w0_abs[15],
    w0_abs[16], w0_abs[17], w0_abs[18], w0_abs[19], w0_abs[20], w0_abs[21], w0_abs[22], w0_abs[23],
    w0_abs[24], w0_abs[25], w0_abs[26], w0_abs[27], w0_abs[28], w0_abs[29], w0_abs[30]
  };
  wire [31:0] w0_oh = {
    w0_rev[30:0] == 31'd0,
    w0_rev[30] && w0_rev[29:0] == 30'd0, w0_rev[29] && w0_rev[28:0] == 29'd0,
    w0_rev[28] && w0_rev[27:0] == 28'd0, w0_rev[27] && w0_rev[26:0] == 27'd0,
    w0_rev[26] && w0_rev[25:0] == 26'd0, w0_rev[25] && w0_rev[24:0] == 25'd0,
    w0_rev[24] && w0_rev[23:0] == 24'd0, w0_rev[23] && w0_rev[22:0] == 23'd0,
    w0_rev[22] && w0_rev[21:0] == 22'd0, w0_rev[21] && w0_rev[20:0] == 21'd0,
    w0_rev[20] && w0_rev[19:0] == 20'd0, w0_rev[19] && w0_rev[18:0] == 19'd0,
    w0_rev[18] && w0_rev[17:0] == 18'd0, w0_rev[17] && w0_rev[16:0] == 17'd0,
    w0_rev[16] && w0_rev[15:0] == 16'd0, w0_rev[15] && w0_rev[14:0] == 15'd0,
    w0_rev[14] && w0_rev[13:0] == 14'd0, w0_rev[13] && w0_rev[12:0] == 13'd0,
    w0_rev[12] && w0_rev[11:0] == 12'd0, w0_rev[11] && w0_rev[10:0] == 11'd0,
    w0_rev[10] && w0_rev[9:0]  == 10'd0, w0_rev[9]  && w0_rev[8:0]  == 9'd0,
    w0_rev[8]  && w0_rev[7:0]  == 8'd0,  w0_rev[7]  && w0_rev[6:0]  == 7'd0,
    w0_rev[6]  && w0_rev[5:0]  == 6'd0,  w0_rev[5]  && w0_rev[4:0]  == 5'd0,
    w0_rev[4]  && w0_rev[3:0]  == 4'd0,  w0_rev[3]  && w0_rev[2:0]  == 3'd0,
    w0_rev[2]  && w0_rev[1:0]  == 2'd0,  w0_rev[1]  && !w0_rev[0],
    w0_rev[0]
  };
  wire [4:0] w0_lz = {
    |w0_oh[31:16],
    |{w0_oh[31:24], w0_oh[15:8]},
    |{w0_oh[31:28], w0_oh[23:20], w0_oh[15:12], w0_oh[7:4]},
    |{w0_oh[31:30], w0_oh[27:26], w0_oh[23:22], w0_oh[19:18], w0_oh[15:14], w0_oh[11:10], w0_oh[7:6], w0_oh[3:2]},
    w0_oh[31] | w0_oh[29] | w0_oh[27] | w0_oh[25] | w0_oh[23] | w0_oh[21] | w0_oh[19] | w0_oh[17] | w0_oh[15] | w0_oh[13] | w0_oh[11] | w0_oh[9] | w0_oh[7] | w0_oh[5] | w0_oh[3] | w0_oh[1]
  };

  wire [30:0] w1_rev = {
    w1_abs[0],  w1_abs[1],  w1_abs[2],  w1_abs[3],  w1_abs[4],  w1_abs[5],  w1_abs[6],  w1_abs[7],
    w1_abs[8],  w1_abs[9],  w1_abs[10], w1_abs[11], w1_abs[12], w1_abs[13], w1_abs[14], w1_abs[15],
    w1_abs[16], w1_abs[17], w1_abs[18], w1_abs[19], w1_abs[20], w1_abs[21], w1_abs[22], w1_abs[23],
    w1_abs[24], w1_abs[25], w1_abs[26], w1_abs[27], w1_abs[28], w1_abs[29], w1_abs[30]
  };
  wire [31:0] w1_oh = {
    w1_rev[30:0] == 31'd0,
    w1_rev[30] && w1_rev[29:0] == 30'd0, w1_rev[29] && w1_rev[28:0] == 29'd0,
    w1_rev[28] && w1_rev[27:0] == 28'd0, w1_rev[27] && w1_rev[26:0] == 27'd0,
    w1_rev[26] && w1_rev[25:0] == 26'd0, w1_rev[25] && w1_rev[24:0] == 25'd0,
    w1_rev[24] && w1_rev[23:0] == 24'd0, w1_rev[23] && w1_rev[22:0] == 23'd0,
    w1_rev[22] && w1_rev[21:0] == 22'd0, w1_rev[21] && w1_rev[20:0] == 21'd0,
    w1_rev[20] && w1_rev[19:0] == 20'd0, w1_rev[19] && w1_rev[18:0] == 19'd0,
    w1_rev[18] && w1_rev[17:0] == 18'd0, w1_rev[17] && w1_rev[16:0] == 17'd0,
    w1_rev[16] && w1_rev[15:0] == 16'd0, w1_rev[15] && w1_rev[14:0] == 15'd0,
    w1_rev[14] && w1_rev[13:0] == 14'd0, w1_rev[13] && w1_rev[12:0] == 13'd0,
    w1_rev[12] && w1_rev[11:0] == 12'd0, w1_rev[11] && w1_rev[10:0] == 11'd0,
    w1_rev[10] && w1_rev[9:0]  == 10'd0, w1_rev[9]  && w1_rev[8:0]  == 9'd0,
    w1_rev[8]  && w1_rev[7:0]  == 8'd0,  w1_rev[7]  && w1_rev[6:0]  == 7'd0,
    w1_rev[6]  && w1_rev[5:0]  == 6'd0,  w1_rev[5]  && w1_rev[4:0]  == 5'd0,
    w1_rev[4]  && w1_rev[3:0]  == 4'd0,  w1_rev[3]  && w1_rev[2:0]  == 3'd0,
    w1_rev[2]  && w1_rev[1:0]  == 2'd0,  w1_rev[1]  && !w1_rev[0],
    w1_rev[0]
  };
  wire [4:0] w1_lz = {
    |w1_oh[31:16],
    |{w1_oh[31:24], w1_oh[15:8]},
    |{w1_oh[31:28], w1_oh[23:20], w1_oh[15:12], w1_oh[7:4]},
    |{w1_oh[31:30], w1_oh[27:26], w1_oh[23:22], w1_oh[19:18], w1_oh[15:14], w1_oh[11:10], w1_oh[7:6], w1_oh[3:2]},
    w1_oh[31] | w1_oh[29] | w1_oh[27] | w1_oh[25] | w1_oh[23] | w1_oh[21] | w1_oh[19] | w1_oh[17] | w1_oh[15] | w1_oh[13] | w1_oh[11] | w1_oh[9] | w1_oh[7] | w1_oh[5] | w1_oh[3] | w1_oh[1]
  };

  // Stage s6: mask calculation & w0/w1 s32_to_fp32 stage 2
  reg [15:0] s6_qx_r, s6_qy_r;
  reg        s6_last_r;
  reg [47:0] s6_e0_l0_r, s6_e0_l1_r, s6_e0_l2_r, s6_e0_l3_r;
  reg [47:0] s6_e1_l0_r, s6_e1_l1_r, s6_e1_l2_r, s6_e1_l3_r;
  reg [47:0] s6_e2_l0_r, s6_e2_l1_r, s6_e2_l2_r, s6_e2_l3_r;
  reg        s6_w0_sign_r, s6_w0_negmax_r, s6_w1_sign_r, s6_w1_negmax_r;
  reg [30:0] s6_w0_abs_r, s6_w1_abs_r;
  reg [4:0]  s6_w0_lz_r, s6_w1_lz_r;

  wire s6_e0_p0 = e0_bias_neg1_r ? (~s6_e0_l0_r[47] && (s6_e0_l0_r != 48'd0)) : ~s6_e0_l0_r[47];
  wire s6_e0_p1 = e0_bias_neg1_r ? (~s6_e0_l1_r[47] && (s6_e0_l1_r != 48'd0)) : ~s6_e0_l1_r[47];
  wire s6_e0_p2 = e0_bias_neg1_r ? (~s6_e0_l2_r[47] && (s6_e0_l2_r != 48'd0)) : ~s6_e0_l2_r[47];
  wire s6_e0_p3 = e0_bias_neg1_r ? (~s6_e0_l3_r[47] && (s6_e0_l3_r != 48'd0)) : ~s6_e0_l3_r[47];
  wire s6_e1_p0 = e1_bias_neg1_r ? (~s6_e1_l0_r[47] && (s6_e1_l0_r != 48'd0)) : ~s6_e1_l0_r[47];
  wire s6_e1_p1 = e1_bias_neg1_r ? (~s6_e1_l1_r[47] && (s6_e1_l1_r != 48'd0)) : ~s6_e1_l1_r[47];
  wire s6_e1_p2 = e1_bias_neg1_r ? (~s6_e1_l2_r[47] && (s6_e1_l2_r != 48'd0)) : ~s6_e1_l2_r[47];
  wire s6_e1_p3 = e1_bias_neg1_r ? (~s6_e1_l3_r[47] && (s6_e1_l3_r != 48'd0)) : ~s6_e1_l3_r[47];
  wire s6_e2_p0 = e2_bias_neg1_r ? (~s6_e2_l0_r[47] && (s6_e2_l0_r != 48'd0)) : ~s6_e2_l0_r[47];
  wire s6_e2_p1 = e2_bias_neg1_r ? (~s6_e2_l1_r[47] && (s6_e2_l1_r != 48'd0)) : ~s6_e2_l1_r[47];
  wire s6_e2_p2 = e2_bias_neg1_r ? (~s6_e2_l2_r[47] && (s6_e2_l2_r != 48'd0)) : ~s6_e2_l2_r[47];
  wire s6_e2_p3 = e2_bias_neg1_r ? (~s6_e2_l3_r[47] && (s6_e2_l3_r != 48'd0)) : ~s6_e2_l3_r[47];

  wire [3:0] s6_mask = {
    s6_e0_p3 & s6_e1_p3 & s6_e2_p3,
    s6_e0_p2 & s6_e1_p2 & s6_e2_p2,
    s6_e0_p1 & s6_e1_p1 & s6_e2_p1,
    s6_e0_p0 & s6_e1_p0 & s6_e2_p0
  };

  // w0 s32_to_fp32 stage 2a (shift in s6) & stage 2b (round+pack in s6b)
  reg [15:0] s6b_qx_r, s6b_qy_r;
  reg [3:0]  s6b_mask_r;
  reg        s6b_last_r;
  reg        s6b_w0_sign_r, s6b_w0_negmax_r, s6b_w1_sign_r, s6b_w1_negmax_r;
  reg [4:0]  s6b_w0_lz_r, s6b_w1_lz_r;
  reg [32:0] s6b_w0_shifted_r, s6b_w1_shifted_r;

  wire [5:0]  w0_shamt;
  wire [32:0] w0_shifted;
  wire [23:0] w0_rnd_inc;
  wire [6:0]  w0_bhi;
  wire [7:0]  w0_bovf;
  am_add #(.W(6))  u_w0_shamt (.a({1'b0, s6_w0_lz_r}), .b(6'h03), .ci(1'b0), .s(w0_shamt), .co());
  am_shift #(.W(33), .SW(6), .DIR(2)) u_w0_shll (.a({2'b00, s6_w0_abs_r}), .amt(w0_shamt), .left(1'b1), .arith(1'b0), .y(w0_shifted));
  am_add #(.W(24)) u_w0_rnd   (.a({1'b0, s6b_w0_shifted_r[32:10]}), .b(24'd1), .ci(1'b0), .s(w0_rnd_inc), .co());
  am_sub #(.W(7))  u_w0_bhi   (.a(7'h4e), .b({3'b000, s6b_w0_lz_r[4:1]}), .bi(1'b0), .d(w0_bhi), .bo());
  am_sub #(.W(8))  u_w0_bovf  (.a(8'h9e), .b({3'b000, s6b_w0_lz_r}), .bi(1'b0), .d(w0_bovf), .bo());
  wire [23:0] w0_frac24 = (({s6b_w0_shifted_r[9:8], s6b_w0_shifted_r[7] | (s6b_w0_shifted_r[6:3] != 4'd0)} > 3'd4) || (s6b_w0_shifted_r[10:9] == 2'd3)) ? w0_rnd_inc : {1'b0, s6b_w0_shifted_r[32:10]};
  wire [7:0]  w0_bexp1  = w0_frac24[23] ? w0_bovf : {w0_bhi, ~s6b_w0_lz_r[0]};
  wire        w0_nz     = w0_bexp1[7] | (&w0_bexp1[6:0]) | (w0_frac24[22:0] != 23'd0);
  wire [31:0] s6b_w0_f  = {s6b_w0_negmax_r | (~s6b_w0_negmax_r & w0_nz & s6b_w0_sign_r), s6b_w0_negmax_r ? 8'h9e : (w0_bexp1 & {8{w0_nz}}), w0_frac24[22:0] & {23{~(s6b_w0_negmax_r | ~w0_nz)}}};

  // w1 s32_to_fp32 stage 2a & 2b
  wire [5:0]  w1_shamt;
  wire [32:0] w1_shifted;
  wire [23:0] w1_rnd_inc;
  wire [6:0]  w1_bhi;
  wire [7:0]  w1_bovf;
  am_add #(.W(6))  u_w1_shamt (.a({1'b0, s6_w1_lz_r}), .b(6'h03), .ci(1'b0), .s(w1_shamt), .co());
  am_shift #(.W(33), .SW(6), .DIR(2)) u_w1_shll (.a({2'b00, s6_w1_abs_r}), .amt(w1_shamt), .left(1'b1), .arith(1'b0), .y(w1_shifted));
  am_add #(.W(24)) u_w1_rnd   (.a({1'b0, s6b_w1_shifted_r[32:10]}), .b(24'd1), .ci(1'b0), .s(w1_rnd_inc), .co());
  am_sub #(.W(7))  u_w1_bhi   (.a(7'h4e), .b({3'b000, s6b_w1_lz_r[4:1]}), .bi(1'b0), .d(w1_bhi), .bo());
  am_sub #(.W(8))  u_w1_bovf  (.a(8'h9e), .b({3'b000, s6b_w1_lz_r}), .bi(1'b0), .d(w1_bovf), .bo());
  wire [23:0] w1_frac24 = (({s6b_w1_shifted_r[9:8], s6b_w1_shifted_r[7] | (s6b_w1_shifted_r[6:3] != 4'd0)} > 3'd4) || (s6b_w1_shifted_r[10:9] == 2'd3)) ? w1_rnd_inc : {1'b0, s6b_w1_shifted_r[32:10]};
  wire [7:0]  w1_bexp1  = w1_frac24[23] ? w1_bovf : {w1_bhi, ~s6b_w1_lz_r[0]};
  wire        w1_nz     = w1_bexp1[7] | (&w1_bexp1[6:0]) | (w1_frac24[22:0] != 23'd0);
  wire [31:0] s6b_w1_f  = {s6b_w1_negmax_r | (~s6b_w1_negmax_r & w1_nz & s6b_w1_sign_r), s6b_w1_negmax_r ? 8'h9e : (w1_bexp1 & {8{w1_nz}}), w1_frac24[22:0] & {23{~(s6b_w1_negmax_r | ~w1_nz)}}};

  // Stage s7 -> s8 -> s9 -> s9b: fp32_mul(w0_f, rcp_area_r) and fp32_mul(w1_f, rcp_area_r)
  reg [15:0] s7_qx_r, s7_qy_r, s8_qx_r, s8_qy_r, s9_qx_r, s9_qy_r, s9b_qx_r, s9b_qy_r;
  reg [3:0]  s7_mask_r, s8_mask_r, s9_mask_r, s9b_mask_r;
  reg        s7_last_r, s8_last_r, s9_last_r, s9b_last_r;
  reg [31:0] s7_w0_f_r, s7_w1_f_r;

  wire [47:0] b0_prod, b1_prod;
  am_mul #(.AW(24), .BW(24), .SIGNED(0), .LAT(2)) u_b0_mul (.clk(clk), .en(pipe_en), .a({1'b1, s7_w0_f_r[22:0]}), .b({1'b1, rcp_area_r[22:0]}), .p(b0_prod));
  am_mul #(.AW(24), .BW(24), .SIGNED(0), .LAT(2)) u_b1_mul (.clk(clk), .en(pipe_en), .a({1'b1, s7_w1_f_r[22:0]}), .b({1'b1, rcp_area_r[22:0]}), .p(b1_prod));

  wire [8:0] b0_exp_s0, b1_exp_s0;
  wire [9:0] b0_exp_s1, b1_exp_s1;
  am_add #(.W(9))  u_b0_e0 (.a({1'b0, s7_w0_f_r[30:23]}), .b({1'b0, rcp_area_r[30:23]}), .ci(1'b0), .s(b0_exp_s0), .co());
  am_add #(.W(10)) u_b0_e1 (.a({1'b0, b0_exp_s0}), .b(10'h381), .ci(1'b0), .s(b0_exp_s1), .co());
  am_add #(.W(9))  u_b1_e0 (.a({1'b0, s7_w1_f_r[30:23]}), .b({1'b0, rcp_area_r[30:23]}), .ci(1'b0), .s(b1_exp_s0), .co());
  am_add #(.W(10)) u_b1_e1 (.a({1'b0, b1_exp_s0}), .b(10'h381), .ci(1'b0), .s(b1_exp_s1), .co());

  wire b0_ez = (s7_w0_f_r[30:23] == 8'h00) | (rcp_area_r[30:23] == 8'h00);
  wire b1_ez = (s7_w1_f_r[30:23] == 8'h00) | (rcp_area_r[30:23] == 8'h00);
  wire rcp_inf = (rcp_area_r[30:23] == 8'hff) && (rcp_area_r[22:0] == 23'd0);
  wire rcp_nan = (rcp_area_r[30:23] == 8'hff) && (rcp_area_r[22:0] != 23'd0);
  wire b0_inf = ((s7_w0_f_r[30:23] == 8'hff) && (s7_w0_f_r[22:0] == 23'd0)) | rcp_inf;
  wire b1_inf = ((s7_w1_f_r[30:23] == 8'hff) && (s7_w1_f_r[22:0] == 23'd0)) | rcp_inf;
  wire b0_nan = ((s7_w0_f_r[30:23] == 8'hff) && (s7_w0_f_r[22:0] != 23'd0)) | rcp_nan | (b0_ez & b0_inf);
  wire b1_nan = ((s7_w1_f_r[30:23] == 8'hff) && (s7_w1_f_r[22:0] != 23'd0)) | rcp_nan | (b1_ez & b1_inf);

  reg [9:0] b0_exp_r8, b0_exp_r9, b1_exp_r8, b1_exp_r9;
  reg       b0_ez_r8,  b0_ez_r9,  b1_ez_r8,  b1_ez_r9;
  reg       b0_inf_r8, b0_inf_r9, b1_inf_r8, b1_inf_r9;
  reg       b0_nan_r8, b0_nan_r9, b1_nan_r8, b1_nan_r9;
  reg       b0_sgn_r8, b0_sgn_r9, b1_sgn_r8, b1_sgn_r9;

  wire [47:0] b0_fm = b0_prod & {48{~b0_ez_r9}};
  wire [47:0] b1_fm = b1_prod & {48{~b1_ez_r9}};
  wire [47:0] b0_fn, b1_fn;
  wire [9:0]  b0_e2, b1_e2;
  am_shift #(.W(48), .SW(1), .DIR(1)) u_b0_sh (.a(b0_fm), .amt(b0_fm[47]), .left(1'b0), .arith(1'b0), .y(b0_fn));
  am_shift #(.W(48), .SW(1), .DIR(1)) u_b1_sh (.a(b1_fm), .amt(b1_fm[47]), .left(1'b0), .arith(1'b0), .y(b1_fn));
  am_add #(.W(10)) u_b0_e2   (.a(b0_exp_r9), .b({9'd0, b0_fm[47]}), .ci(1'b0), .s(b0_e2), .co());
  am_add #(.W(10)) u_b1_e2   (.a(b1_exp_r9), .b({9'd0, b1_fm[47]}), .ci(1'b0), .s(b1_e2), .co());

  reg [47:0] b0_fn_r9b, b1_fn_r9b;
  reg        b0_fm0_r9b, b1_fm0_r9b;
  reg [9:0]  b0_e2_r9b, b1_e2_r9b;
  reg        b0_ez_r9b, b0_inf_r9b, b0_nan_r9b, b0_sgn_r9b;
  reg        b1_ez_r9b, b1_inf_r9b, b1_nan_r9b, b1_sgn_r9b;

  wire [9:0]  b0_e2p1, b1_e2p1;
  am_add #(.W(10)) u_b0_e2p1 (.a(b0_e2_r9b), .b(10'd1), .ci(1'b0), .s(b0_e2p1), .co());
  am_add #(.W(10)) u_b1_e2p1 (.a(b1_e2_r9b), .b(10'd1), .ci(1'b0), .s(b1_e2p1), .co());

  wire [46:0] b0_sig = ($signed(b0_e2_r9b) <= $signed(10'd0)) ? {1'b0, b0_fn_r9b[46:2], b0_fn_r9b[1] | b0_fn_r9b[0] | b0_fm0_r9b} : {b0_fn_r9b[46:1], b0_fn_r9b[0] | b0_fm0_r9b};
  wire [46:0] b1_sig = ($signed(b1_e2_r9b) <= $signed(10'd0)) ? {1'b0, b1_fn_r9b[46:2], b1_fn_r9b[1] | b1_fn_r9b[0] | b1_fm0_r9b} : {b1_fn_r9b[46:1], b1_fn_r9b[0] | b1_fm0_r9b};
  wire        b0_rup = b0_sig[22] & (b0_sig[23] | (|b0_sig[21:0]));
  wire        b1_rup = b1_sig[22] & (b1_sig[23] | (|b1_sig[21:0]));
  wire [22:0] b0_rfrac, b1_rfrac;
  am_add #(.W(23)) u_b0_rf (.a(b0_sig[45:23]), .b({22'd0, b0_rup}), .ci(1'b0), .s(b0_rfrac), .co());
  am_add #(.W(23)) u_b1_rf (.a(b1_sig[45:23]), .b({22'd0, b1_rup}), .ci(1'b0), .s(b1_rfrac), .co());
  wire [9:0] b0_bexp = ((&b0_sig[45:23]) & b0_rup) ? b0_e2p1 : b0_e2_r9b;
  wire [9:0] b1_bexp = ((&b1_sig[45:23]) & b1_rup) ? b1_e2p1 : b1_e2_r9b;
  wire b0_uf  = ($signed(b0_bexp) <= $signed(10'd0));
  wire b1_uf  = ($signed(b1_bexp) <= $signed(10'd0));
  wire b0_ovf = ($signed(b0_bexp) >= $signed(10'd255));
  wire b1_ovf = ($signed(b1_bexp) >= $signed(10'd255));
  wire [31:0] s9b_b0 = {~b0_nan_r9b & b0_sgn_r9b, (b0_nan_r9b | b0_inf_r9b) ? 8'hff : ((b0_ovf ? 8'hff : b0_bexp[7:0]) & {8{~(b0_ez_r9b | b0_uf)}}), b0_nan_r9b ? 23'h400000 : (b0_rfrac & {23{~(b0_inf_r9b | b0_ez_r9b | b0_uf | b0_ovf)}})};
  wire [31:0] s9b_b1 = {~b1_nan_r9b & b1_sgn_r9b, (b1_nan_r9b | b1_inf_r9b) ? 8'hff : ((b1_ovf ? 8'hff : b1_bexp[7:0]) & {8{~(b1_ez_r9b | b1_uf)}}), b1_nan_r9b ? 23'h400000 : (b1_rfrac & {23{~(b1_inf_r9b | b1_ez_r9b | b1_uf | b1_ovf)}})};

  // Stage s10..s12: fp32_sub(1.0, b0) -> one_minus_b0
  reg [15:0] s10_qx_r, s10_qy_r, s11_qx_r, s11_qy_r, s11b_qx_r, s11b_qy_r, s12_qx_r, s12_qy_r;
  reg [3:0]  s10_mask_r, s11_mask_r, s11b_mask_r, s12_mask_r;
  reg        s10_last_r, s11_last_r, s11b_last_r, s12_last_r;
  reg [31:0] s10_b0_r, s10_b1_r, s11_b0_r, s11_b1_r, s11b_b0_r, s11b_b1_r, s12_b0_r, s12_b1_r;

  // sub1 stage s10 -> s11
  wire [8:0] sub1_full;
  wire [7:0] sub1_sh_s10;
  am_add #(.W(9)) u_sub1_full (.a(9'h07f), .b({1'b0, ~s10_b0_r[30:23]}), .ci(1'b0), .s(sub1_full), .co());
  wire sub1_ovf_s10 = sub1_full[8];
  wire [7:0] sub1_nar = sub1_full[7:0] ^ {8{~sub1_ovf_s10}};
  am_add #(.W(8)) u_sub1_sh (.a(sub1_nar), .b({7'd0, sub1_ovf_s10}), .ci(1'b0), .s(sub1_sh_s10), .co());
  wire [7:0]  sub1_xb_s10 = sub1_ovf_s10 ? 8'h7f : s10_b0_r[30:23];
  wire [22:0] sub1_xf_s10 = sub1_ovf_s10 ? 23'h000000 : s10_b0_r[22:0];
  wire [24:0] sub1_wx_s10 = {1'b0, (sub1_xb_s10 != 8'h00), sub1_xf_s10 & {23{sub1_xb_s10 != 8'h00}}};
  wire [24:0] sub1_wx_neg;
  am_sub #(.W(25)) u_sub1_negx (.a(25'd0), .b(sub1_wx_s10), .bi(1'b0), .d(sub1_wx_neg), .bo());

  reg [7:0]  sub1_xb_r11, sub1_yb_r11, sub1_sh_r11;
  reg [22:0] sub1_xf_r11, sub1_yf_r11;
  reg        sub1_xs_r11, sub1_ys_r11;
  reg [24:0] sub1_xdd_r11;

  wire [26:0] sub1_shrl;
  wire [27:0] sub1_shll;
  am_shift #(.W(27), .SW(8), .DIR(1)) u_sub1_shrl (.a({sub1_yb_r11 != 8'h00, sub1_yf_r11 & {23{sub1_yb_r11 != 8'h00}}, 3'b000}), .amt(sub1_sh_r11), .left(1'b0), .arith(1'b0), .y(sub1_shrl));
  am_shift #(.W(28), .SW(8), .DIR(2)) u_sub1_shll (.a(28'hfff_ffff), .amt(sub1_sh_r11), .left(1'b1), .arith(1'b0), .y(sub1_shll));
  wire sub1_stk_s11 = ({1'b0, ~sub1_yf_r11} | ~{24{sub1_yb_r11 != 8'h00}} | sub1_shll[26:3]) != 24'hff_ffff;

  reg [26:0] sub1_shrl_r11b;
  reg        sub1_stk_r11b;
  reg [24:0] sub1_xdd_r11b;
  reg [7:0]  sub1_xb_r11b, sub1_yb_r11b;
  reg [22:0] sub1_xf_r11b, sub1_yf_r11b;
  reg        sub1_xs_r11b, sub1_ys_r11b;

  wire [25:0] sub1_add26;
  am_add #(.W(26)) u_sub1_add (.a({sub1_xdd_r11b[24], sub1_xdd_r11b}), .b({2'b00, sub1_shrl_r11b[26:3]}), .ci(1'b0), .s(sub1_add26), .co());
  wire [27:0] sub1_frac_s11b = {sub1_add26[24:0], sub1_shrl_r11b[2:1], sub1_shrl_r11b[0] | sub1_stk_r11b};

  reg [27:0] sub1_frac_r12;
  reg        sub1_neg_r12, sub1_fzero_r12;
  reg [7:0]  sub1_xb_r12, sub1_yb_r12;
  reg [22:0] sub1_xf_r12, sub1_yf_r12;
  reg        sub1_xs_r12, sub1_ys_r12;

  wire [27:0] sub1_neg28;
  am_sub #(.W(28)) u_sub1_neg28 (.a(28'd0), .b(sub1_frac_r12), .bi(1'b0), .d(sub1_neg28), .bo());
  wire [27:0] sub1_xbs = sub1_neg_r12 ? sub1_neg28 : sub1_frac_r12;
  wire [27:0] sub1_rev = {
    sub1_xbs[0],  sub1_xbs[1],  sub1_xbs[2],  sub1_xbs[3],  sub1_xbs[4],  sub1_xbs[5],  sub1_xbs[6],  sub1_xbs[7],
    sub1_xbs[8],  sub1_xbs[9],  sub1_xbs[10], sub1_xbs[11], sub1_xbs[12], sub1_xbs[13], sub1_xbs[14], sub1_xbs[15],
    sub1_xbs[16], sub1_xbs[17], sub1_xbs[18], sub1_xbs[19], sub1_xbs[20], sub1_xbs[21], sub1_xbs[22], sub1_xbs[23],
    sub1_xbs[24], sub1_xbs[25], sub1_xbs[26], sub1_xbs[27]
  };
  wire [27:0] sub1_oh = {
    sub1_rev[26:0] == 27'd0,
    sub1_rev[26] && sub1_rev[25:0] == 26'd0, sub1_rev[25] && sub1_rev[24:0] == 25'd0,
    sub1_rev[24] && sub1_rev[23:0] == 24'd0, sub1_rev[23] && sub1_rev[22:0] == 23'd0,
    sub1_rev[22] && sub1_rev[21:0] == 22'd0, sub1_rev[21] && sub1_rev[20:0] == 21'd0,
    sub1_rev[20] && sub1_rev[19:0] == 20'd0, sub1_rev[19] && sub1_rev[18:0] == 19'd0,
    sub1_rev[18] && sub1_rev[17:0] == 18'd0, sub1_rev[17] && sub1_rev[16:0] == 17'd0,
    sub1_rev[16] && sub1_rev[15:0] == 16'd0, sub1_rev[15] && sub1_rev[14:0] == 15'd0,
    sub1_rev[14] && sub1_rev[13:0] == 14'd0, sub1_rev[13] && sub1_rev[12:0] == 13'd0,
    sub1_rev[12] && sub1_rev[11:0] == 12'd0, sub1_rev[11] && sub1_rev[10:0] == 11'd0,
    sub1_rev[10] && sub1_rev[9:0]  == 10'd0, sub1_rev[9]  && sub1_rev[8:0]  == 9'd0,
    sub1_rev[8]  && sub1_rev[7:0]  == 8'd0,  sub1_rev[7]  && sub1_rev[6:0]  == 7'd0,
    sub1_rev[6]  && sub1_rev[5:0]  == 6'd0,  sub1_rev[5]  && sub1_rev[4:0]  == 5'd0,
    sub1_rev[4]  && sub1_rev[3:0]  == 4'd0,  sub1_rev[3]  && sub1_rev[2:0]  == 3'd0,
    sub1_rev[2]  && sub1_rev[1:0]  == 2'd0,  sub1_rev[1]  && !sub1_rev[0],
    sub1_rev[0]
  };
  wire [4:0] sub1_clz_s12 = {
    |sub1_oh[27:16],
    |{sub1_oh[27:24], sub1_oh[15:8]},
    |{sub1_oh[23:20], sub1_oh[15:12], sub1_oh[7:4]},
    |{sub1_oh[27:26], sub1_oh[23:22], sub1_oh[19:18], sub1_oh[15:14], sub1_oh[11:10], sub1_oh[7:6], sub1_oh[3:2]},
    sub1_oh[27] | sub1_oh[25] | sub1_oh[23] | sub1_oh[21] | sub1_oh[19] | sub1_oh[17] | sub1_oh[15] | sub1_oh[13] | sub1_oh[11] | sub1_oh[9] | sub1_oh[7] | sub1_oh[5] | sub1_oh[3] | sub1_oh[1]
  };

  // Stage s13..s15: sub1 norm/round + fp32_sub(one_minus_b0, b1) -> b2
  reg [15:0] s13_qx_r, s13_qy_r, s14_qx_r, s14_qy_r, s15_qx_r, s15_qy_r;
  reg [3:0]  s13_mask_r, s14_mask_r, s15_mask_r;
  reg        s13_last_r, s14_last_r, s15_last_r;
  reg [31:0] s13_b0_r, s13_b1_r, s14_b0_r, s14_b1_r, s15_b0_r, s15_b1_r;

  reg [27:0] sub1_xbs_r13;
  reg [4:0]  sub1_clz_r13;
  reg        sub1_neg_r13, sub1_fzero_r13;
  reg [7:0]  sub1_xb_r13, sub1_yb_r13;
  reg [22:0] sub1_xf_r13, sub1_yf_r13;
  reg        sub1_xs_r13, sub1_ys_r13;

  wire [25:0] sub1_snorm;
  wire [8:0]  sub1_xb_p1;
  wire [9:0]  sub1_bexp0, sub1_bexp0_p1;
  wire [22:0] sub1_rnd_frac;
  am_shift #(.W(26), .SW(5), .DIR(2)) u_sub1_snorm (.a(sub1_xbs_r13[27:2]), .amt(sub1_clz_r13), .left(1'b1), .arith(1'b0), .y(sub1_snorm));
  am_add #(.W(9))  u_sub1_xbp1 (.a({1'b0, sub1_xb_r13}), .b(9'd1), .ci(1'b0), .s(sub1_xb_p1), .co());
  am_sub #(.W(10)) u_sub1_be0  (.a({1'b0, sub1_xb_p1}), .b({5'd0, sub1_clz_r13}), .bi(1'b0), .d(sub1_bexp0), .bo());
  am_add #(.W(10)) u_sub1_bep1 (.a(sub1_bexp0), .b(10'd1), .ci(1'b0), .s(sub1_bexp0_p1), .co());
  wire sub1_rnd_up = sub1_xbs_r13[27] ? (sub1_xbs_r13[3] & (sub1_xbs_r13[4] | (|sub1_xbs_r13[2:0]))) :
                     (sub1_xbs_r13[26] ? (sub1_xbs_r13[2] & (sub1_xbs_r13[3] | (|sub1_xbs_r13[1:0]))) :
                     (sub1_xbs_r13[25] & sub1_xbs_r13[1] & (sub1_xbs_r13[2] | sub1_xbs_r13[0])));
  am_add #(.W(23)) u_sub1_rf (.a(sub1_snorm[24:2]), .b({22'd0, sub1_rnd_up}), .ci(1'b0), .s(sub1_rnd_frac), .co());
  wire [9:0] sub1_bexp = ((&sub1_snorm[24:2]) & sub1_rnd_up) ? sub1_bexp0_p1 : sub1_bexp0;
  wire sub1_x_inf = (sub1_xb_r13 == 8'hff) && (sub1_xf_r13 == 23'd0);
  wire sub1_y_inf = (sub1_yb_r13 == 8'hff) && (sub1_yf_r13 == 23'd0);
  wire sub1_x_nan = (sub1_xb_r13 == 8'hff) && (sub1_xf_r13 != 23'd0);
  wire sub1_y_nan = (sub1_yb_r13 == 8'hff) && (sub1_yf_r13 != 23'd0);
  wire sub1_pinf  = (sub1_x_inf & ~sub1_xs_r13) | (sub1_y_inf & ~sub1_ys_r13);
  wire sub1_ninf  = (sub1_x_inf & sub1_xs_r13)  | (sub1_y_inf & sub1_ys_r13);
  wire sub1_nan   = sub1_x_nan | sub1_y_nan | (sub1_pinf & sub1_ninf);
  wire sub1_inf   = sub1_x_inf | sub1_y_inf;
  wire sub1_uf    = ($signed(sub1_bexp) <= $signed(10'd0));
  wire sub1_ovf   = ($signed(sub1_bexp) >= $signed(10'd255));
  wire sub1_rsgn0 = sub1_fzero_r13 ? (1'b0 & ~s13_b0_r[31]) : (sub1_neg_r13 ? ~sub1_ys_r13 : sub1_ys_r13);
  wire sub1_rsgn1 = sub1_inf ? ~sub1_pinf : sub1_rsgn0;
  wire [31:0] s13_omb0 = {
    ~sub1_nan & sub1_rsgn1,
    (sub1_nan | sub1_inf) ? 8'hff : ((sub1_ovf ? 8'hff : sub1_bexp[7:0]) & {8{~(sub1_fzero_r13 | sub1_uf)}}),
    sub1_nan ? 23'h400000 : (sub1_rnd_frac & {23{~(sub1_inf | sub1_fzero_r13 | sub1_uf | sub1_ovf)}})
  };

  // sub2: fp32_sub(s13_omb0, s13_b1_r) -> 3 pipeline stages (s13 -> s14 -> s15 -> out)
  // Actually sub2 stage 1 in s13, stage 2 in s14, stage 3+4 in s15? Let's split s13->s14->s15->s16 (add s16) so sub2 has 4 stages just like sub1!
  reg [15:0] s16_qx_r, s16_qy_r, s15b_qx_r, s15b_qy_r;
  reg [3:0]  s16_mask_r, s15b_mask_r;
  reg        s16_last_r, s15b_last_r;
  reg [31:0] s16_b0_r, s16_b1_r, s15b_b0_r, s15b_b1_r;

  // Wait: update scan_pipe_busy to include s16_vld_r! (We'll wire s16_vld_r in a separate assign or include above — let's check!)
  // Actually let's use sub2 in s13->s14->s15->out? No, s13 computes s13_omb0 AND registers s13_omb0_r in s14!
  // Let's trace:
  // s13: computes s13_omb0 (combinational from s13_reg) -> registers s14_omb0_r, s14_b1_r!
  // s14: sub2 stage 0 (exp diff, swap, negx) -> registers sub2_*_r15
  // s15: sub2 stage 1 (shrl, shll, add26) -> registers sub2_*_r16
  // Wait: then s16 has sub2 stage 2 (neg28, clz) -> registers sub2_*_r17
  // s17 has sub2 stage 3 (snorm, round, pack) -> quad_out_r!
  // Let's check: adding s16_vld_r, s17_vld_r is trivial, let's check scan_pipe_busy above!
  // To avoid forward reference issues in Verilog-2005, let's declare s16_vld_r and s17_vld_r at the top with s1..s15.

  wire [8:0] sub2_full;
  wire [7:0] sub2_sh_s13;
  // Even cleaner: s13_omb0 feeds sub2_stage0 directly in s13? No, s13_omb0 already has shll + add + pack (~5 LUT levels).
  // So register s14_omb0_r <= s13_omb0 in s14, then sub2_stage0 in s14, sub2_stage1 in s15, sub2_stage2 in s16, sub2_stage3 in s17!
  // Let's trace sub2 in s14..s17!
  reg [31:0] s14_omb0_r;
  wire sub2_ovf_s14 = sub2_full[8];
  am_add #(.W(9)) u_sub2_full (.a({1'b0, s14_omb0_r[30:23]}), .b({1'b0, ~s14_b1_r[30:23]}), .ci(1'b0), .s(sub2_full), .co());
  wire [7:0] sub2_nar = sub2_full[7:0] ^ {8{~sub2_ovf_s14}};
  am_add #(.W(8)) u_sub2_sh (.a(sub2_nar), .b({7'd0, sub2_ovf_s14}), .ci(1'b0), .s(sub2_sh_s13), .co());
  wire [7:0]  sub2_xb_s14 = sub2_ovf_s14 ? s14_omb0_r[30:23] : s14_b1_r[30:23];
  wire [22:0] sub2_xf_s14 = sub2_ovf_s14 ? s14_omb0_r[22:0]  : s14_b1_r[22:0];
  wire [24:0] sub2_wx_s14 = {1'b0, (sub2_xb_s14 != 8'h00), sub2_xf_s14 & {23{sub2_xb_s14 != 8'h00}}};
  wire [24:0] sub2_wx_neg;
  am_sub #(.W(25)) u_sub2_negx (.a(25'd0), .b(sub2_wx_s14), .bi(1'b0), .d(sub2_wx_neg), .bo());

  reg [7:0]  sub2_xb_r15, sub2_yb_r15, sub2_sh_r15;
  reg [22:0] sub2_xf_r15, sub2_yf_r15;
  reg        sub2_xs_r15, sub2_ys_r15, sub2_as_r15, sub2_bs_r15;
  reg [24:0] sub2_xdd_r15;

  wire [26:0] sub2_shrl;
  wire [27:0] sub2_shll;
  am_shift #(.W(27), .SW(8), .DIR(1)) u_sub2_shrl (.a({sub2_yb_r15 != 8'h00, sub2_yf_r15 & {23{sub2_yb_r15 != 8'h00}}, 3'b000}), .amt(sub2_sh_r15), .left(1'b0), .arith(1'b0), .y(sub2_shrl));
  am_shift #(.W(28), .SW(8), .DIR(2)) u_sub2_shll (.a(28'hfff_ffff), .amt(sub2_sh_r15), .left(1'b1), .arith(1'b0), .y(sub2_shll));
  wire sub2_stk_s15 = ({1'b0, ~sub2_yf_r15} | ~{24{sub2_yb_r15 != 8'h00}} | sub2_shll[26:3]) != 24'hff_ffff;

  reg [26:0] sub2_shrl_r15b;
  reg        sub2_stk_r15b;
  reg [24:0] sub2_xdd_r15b;
  reg [7:0]  sub2_xb_r15b, sub2_yb_r15b;
  reg [22:0] sub2_xf_r15b, sub2_yf_r15b;
  reg        sub2_xs_r15b, sub2_ys_r15b, sub2_as_r15b, sub2_bs_r15b;

  wire [25:0] sub2_add26;
  am_add #(.W(26)) u_sub2_add (.a({sub2_xdd_r15b[24], sub2_xdd_r15b}), .b({2'b00, sub2_shrl_r15b[26:3]}), .ci(1'b0), .s(sub2_add26), .co());
  wire [27:0] sub2_frac_s15b = {sub2_add26[24:0], sub2_shrl_r15b[2:1], sub2_shrl_r15b[0] | sub2_stk_r15b};

  reg [27:0] sub2_frac_r16;
  reg        sub2_neg_r16, sub2_fzero_r16;
  reg [7:0]  sub2_xb_r16, sub2_yb_r16;
  reg [22:0] sub2_xf_r16, sub2_yf_r16;
  reg        sub2_xs_r16, sub2_ys_r16, sub2_as_r16, sub2_bs_r16;

  wire [27:0] sub2_neg28;
  am_sub #(.W(28)) u_sub2_neg28 (.a(28'd0), .b(sub2_frac_r16), .bi(1'b0), .d(sub2_neg28), .bo());
  wire [27:0] sub2_xbs = sub2_neg_r16 ? sub2_neg28 : sub2_frac_r16;
  wire [27:0] sub2_rev = {
    sub2_xbs[0],  sub2_xbs[1],  sub2_xbs[2],  sub2_xbs[3],  sub2_xbs[4],  sub2_xbs[5],  sub2_xbs[6],  sub2_xbs[7],
    sub2_xbs[8],  sub2_xbs[9],  sub2_xbs[10], sub2_xbs[11], sub2_xbs[12], sub2_xbs[13], sub2_xbs[14], sub2_xbs[15],
    sub2_xbs[16], sub2_xbs[17], sub2_xbs[18], sub2_xbs[19], sub2_xbs[20], sub2_xbs[21], sub2_xbs[22], sub2_xbs[23],
    sub2_xbs[24], sub2_xbs[25], sub2_xbs[26], sub2_xbs[27]
  };
  wire [27:0] sub2_oh = {
    sub2_rev[26:0] == 27'd0,
    sub2_rev[26] && sub2_rev[25:0] == 26'd0, sub2_rev[25] && sub2_rev[24:0] == 25'd0,
    sub2_rev[24] && sub2_rev[23:0] == 24'd0, sub2_rev[23] && sub2_rev[22:0] == 23'd0,
    sub2_rev[22] && sub2_rev[21:0] == 22'd0, sub2_rev[21] && sub2_rev[20:0] == 21'd0,
    sub2_rev[20] && sub2_rev[19:0] == 20'd0, sub2_rev[19] && sub2_rev[18:0] == 19'd0,
    sub2_rev[18] && sub2_rev[17:0] == 18'd0, sub2_rev[17] && sub2_rev[16:0] == 17'd0,
    sub2_rev[16] && sub2_rev[15:0] == 16'd0, sub2_rev[15] && sub2_rev[14:0] == 15'd0,
    sub2_rev[14] && sub2_rev[13:0] == 14'd0, sub2_rev[13] && sub2_rev[12:0] == 13'd0,
    sub2_rev[12] && sub2_rev[11:0] == 12'd0, sub2_rev[11] && sub2_rev[10:0] == 11'd0,
    sub2_rev[10] && sub2_rev[9:0]  == 10'd0, sub2_rev[9]  && sub2_rev[8:0]  == 9'd0,
    sub2_rev[8]  && sub2_rev[7:0]  == 8'd0,  sub2_rev[7]  && sub2_rev[6:0]  == 7'd0,
    sub2_rev[6]  && sub2_rev[5:0]  == 6'd0,  sub2_rev[5]  && sub2_rev[4:0]  == 5'd0,
    sub2_rev[4]  && sub2_rev[3:0]  == 4'd0,  sub2_rev[3]  && sub2_rev[2:0]  == 3'd0,
    sub2_rev[2]  && sub2_rev[1:0]  == 2'd0,  sub2_rev[1]  && !sub2_rev[0],
    sub2_rev[0]
  };
  wire [4:0] sub2_clz_s16 = {
    |sub2_oh[27:16],
    |{sub2_oh[27:24], sub2_oh[15:8]},
    |{sub2_oh[23:20], sub2_oh[15:12], sub2_oh[7:4]},
    |{sub2_oh[27:26], sub2_oh[23:22], sub2_oh[19:18], sub2_oh[15:14], sub2_oh[11:10], sub2_oh[7:6], sub2_oh[3:2]},
    sub2_oh[27] | sub2_oh[25] | sub2_oh[23] | sub2_oh[21] | sub2_oh[19] | sub2_oh[17] | sub2_oh[15] | sub2_oh[13] | sub2_oh[11] | sub2_oh[9] | sub2_oh[7] | sub2_oh[5] | sub2_oh[3] | sub2_oh[1]
  };

  reg [15:0] s17_qx_r, s17_qy_r;
  reg [3:0]  s17_mask_r;
  reg        s17_last_r;
  reg [31:0] s17_b0_r, s17_b1_r;
  reg [27:0] sub2_xbs_r17;
  reg [4:0]  sub2_clz_r17;
  reg        sub2_neg_r17, sub2_fzero_r17;
  reg [7:0]  sub2_xb_r17, sub2_yb_r17;
  reg [22:0] sub2_xf_r17, sub2_yf_r17;
  reg        sub2_xs_r17, sub2_ys_r17, sub2_as_r17, sub2_bs_r17;

  wire [25:0] sub2_snorm;
  wire [8:0]  sub2_xb_p1;
  wire [9:0]  sub2_bexp0, sub2_bexp0_p1;
  wire [22:0] sub2_rnd_frac;
  am_shift #(.W(26), .SW(5), .DIR(2)) u_sub2_snorm (.a(sub2_xbs_r17[27:2]), .amt(sub2_clz_r17), .left(1'b1), .arith(1'b0), .y(sub2_snorm));
  am_add #(.W(9))  u_sub2_xbp1 (.a({1'b0, sub2_xb_r17}), .b(9'd1), .ci(1'b0), .s(sub2_xb_p1), .co());
  am_sub #(.W(10)) u_sub2_be0  (.a({1'b0, sub2_xb_p1}), .b({5'd0, sub2_clz_r17}), .bi(1'b0), .d(sub2_bexp0), .bo());
  am_add #(.W(10)) u_sub2_bep1 (.a(sub2_bexp0), .b(10'd1), .ci(1'b0), .s(sub2_bexp0_p1), .co());
  wire sub2_rnd_up = sub2_xbs_r17[27] ? (sub2_xbs_r17[3] & (sub2_xbs_r17[4] | (|sub2_xbs_r17[2:0]))) :
                     (sub2_xbs_r17[26] ? (sub2_xbs_r17[2] & (sub2_xbs_r17[3] | (|sub2_xbs_r17[1:0]))) :
                     (sub2_xbs_r17[25] & sub2_xbs_r17[1] & (sub2_xbs_r17[2] | sub2_xbs_r17[0])));
  am_add #(.W(23)) u_sub2_rf (.a(sub2_snorm[24:2]), .b({22'd0, sub2_rnd_up}), .ci(1'b0), .s(sub2_rnd_frac), .co());
  wire [9:0] sub2_bexp = ((&sub2_snorm[24:2]) & sub2_rnd_up) ? sub2_bexp0_p1 : sub2_bexp0;
  wire sub2_x_inf = (sub2_xb_r17 == 8'hff) && (sub2_xf_r17 == 23'd0);
  wire sub2_y_inf = (sub2_yb_r17 == 8'hff) && (sub2_yf_r17 == 23'd0);
  wire sub2_x_nan = (sub2_xb_r17 == 8'hff) && (sub2_xf_r17 != 23'd0);
  wire sub2_y_nan = (sub2_yb_r17 == 8'hff) && (sub2_yf_r17 != 23'd0);
  wire sub2_pinf  = (sub2_x_inf & ~sub2_xs_r17) | (sub2_y_inf & ~sub2_ys_r17);
  wire sub2_ninf  = (sub2_x_inf & sub2_xs_r17)  | (sub2_y_inf & sub2_ys_r17);
  wire sub2_nan   = sub2_x_nan | sub2_y_nan | (sub2_pinf & sub2_ninf);
  wire sub2_inf   = sub2_x_inf | sub2_y_inf;
  wire sub2_uf    = ($signed(sub2_bexp) <= $signed(10'd0));
  wire sub2_ovf   = ($signed(sub2_bexp) >= $signed(10'd255));
  wire sub2_rsgn0 = sub2_fzero_r17 ? (sub2_as_r17 & ~sub2_bs_r17) : (sub2_neg_r17 ? ~sub2_ys_r17 : sub2_ys_r17);
  wire sub2_rsgn1 = sub2_inf ? ~sub2_pinf : sub2_rsgn0;
  wire [31:0] s17_b2 = {
    ~sub2_nan & sub2_rsgn1,
    (sub2_nan | sub2_inf) ? 8'hff : ((sub2_ovf ? 8'hff : sub2_bexp[7:0]) & {8{~(sub2_fzero_r17 | sub2_uf)}}),
    sub2_nan ? 23'h400000 : (sub2_rnd_frac & {23{~(sub2_inf | sub2_fzero_r17 | sub2_uf | sub2_ovf)}})
  };

  // Pipeline Valid & Output Control (with reset)
  always @(posedge clk) begin
    if (!rst_n) begin
      s1_vld_r  <= 1'b0;
      s2_vld_r  <= 1'b0;
      s3_vld_r  <= 1'b0;
      s4_vld_r  <= 1'b0;
      s5_vld_r  <= 1'b0;
      s6_vld_r  <= 1'b0;
      s6b_vld_r <= 1'b0;
      s7_vld_r  <= 1'b0;
      s8_vld_r  <= 1'b0;
      s9_vld_r  <= 1'b0;
      s9b_vld_r <= 1'b0;
      s10_vld_r <= 1'b0;
      s11_vld_r <= 1'b0;
      s11b_vld_r <= 1'b0;
      s12_vld_r <= 1'b0;
      s13_vld_r <= 1'b0;
      s14_vld_r <= 1'b0;
      s15_vld_r <= 1'b0;
      s15b_vld_r <= 1'b0;
      s16_vld_r <= 1'b0;
      s17_vld_r <= 1'b0;
      quad_out_vld_r <= 1'b0;
    end else if (pipe_en) begin
      s1_vld_r  <= (fsm_r == ST_SCAN);
      s2_vld_r  <= s1_vld_r;
      s3_vld_r  <= s2_vld_r;
      s4_vld_r  <= s3_vld_r;
      s5_vld_r  <= s4_vld_r;
      s6_vld_r  <= s5_vld_r;
      s6b_vld_r <= s6_vld_r;
      s7_vld_r  <= s6b_vld_r;
      s8_vld_r  <= s7_vld_r;
      s9_vld_r  <= s8_vld_r;
      s9b_vld_r <= s9_vld_r;
      s10_vld_r <= s9b_vld_r;
      s11_vld_r <= s10_vld_r;
      s11b_vld_r <= s11_vld_r;
      s12_vld_r <= s11b_vld_r;
      s13_vld_r <= s12_vld_r;
      s14_vld_r <= s13_vld_r;
      s15_vld_r <= s14_vld_r;
      s15b_vld_r <= s15_vld_r;
      s16_vld_r <= s15b_vld_r;
      s17_vld_r <= s16_vld_r;

      if (fsm_r == ST_EMPTY_OUT) begin
        quad_out_vld_r <= 1'b1;
      end else if (s17_vld_r && ((s17_mask_r != 4'd0) || s17_last_r)) begin
        quad_out_vld_r <= 1'b1;
      end else begin
        quad_out_vld_r <= 1'b0;
      end
    end
  end

  // Pipeline Datapath Registers (reset-free)
  always @(posedge clk) begin
    if (pipe_en) begin
      // s1
      s1_qx_r   <= qx_r;
      s1_qy_r   <= qy_r;
      s1_last_r <= scan_is_last;

      // s2
      s2_qx_r   <= s1_qx_r;
      s2_qy_r   <= s1_qy_r;
      s2_last_r <= s1_last_r;
      s2_dx0_r  <= s1_dx0;
      s2_dy0_r  <= s1_dy0;
      s2_dx1_r  <= s1_dx1;
      s2_dy1_r  <= s1_dy1;
      s2_dx2_r  <= s1_dx2;
      s2_dy2_r  <= s1_dy2;

      // s3 & s4
      s3_qx_r   <= s2_qx_r;
      s3_qy_r   <= s2_qy_r;
      s3_last_r <= s2_last_r;
      s4_qx_r   <= s3_qx_r;
      s4_qy_r   <= s3_qy_r;
      s4_last_r <= s3_last_r;

      // s5
      s5_qx_r   <= s4_qx_r;
      s5_qy_r   <= s4_qy_r;
      s5_last_r <= s4_last_r;
      s5_unb0_r <= s4_unb0;
      s5_unb1_r <= s4_unb1;
      s5_unb2_r <= s4_unb2;

      // s6
      s6_qx_r        <= s5_qx_r;
      s6_qy_r        <= s5_qy_r;
      s6_last_r      <= s5_last_r;
      s6_e0_l0_r     <= s5_unb0_r;
      s6_e0_l1_r     <= s5_e0_l1;
      s6_e0_l2_r     <= s5_e0_l2;
      s6_e0_l3_r     <= s5_e0_l3;
      s6_e1_l0_r     <= s5_unb1_r;
      s6_e1_l1_r     <= s5_e1_l1;
      s6_e1_l2_r     <= s5_e1_l2;
      s6_e1_l3_r     <= s5_e1_l3;
      s6_e2_l0_r     <= s5_unb2_r;
      s6_e2_l1_r     <= s5_e2_l1;
      s6_e2_l2_r     <= s5_e2_l2;
      s6_e2_l3_r     <= s5_e2_l3;
      s6_w0_sign_r   <= s5_unb1_r[31];
      s6_w0_negmax_r <= (s5_unb1_r[31:0] == 32'h8000_0000);
      s6_w0_abs_r    <= w0_abs;
      s6_w0_lz_r     <= w0_lz;
      s6_w1_sign_r   <= s5_unb2_r[31];
      s6_w1_negmax_r <= (s5_unb2_r[31:0] == 32'h8000_0000);
      s6_w1_abs_r    <= w1_abs;
      s6_w1_lz_r     <= w1_lz;

      // s6b
      s6b_qx_r         <= s6_qx_r;
      s6b_qy_r         <= s6_qy_r;
      s6b_mask_r       <= s6_mask;
      s6b_last_r       <= s6_last_r;
      s6b_w0_sign_r    <= s6_w0_sign_r;
      s6b_w0_negmax_r  <= s6_w0_negmax_r;
      s6b_w0_lz_r      <= s6_w0_lz_r;
      s6b_w0_shifted_r <= w0_shifted;
      s6b_w1_sign_r    <= s6_w1_sign_r;
      s6b_w1_negmax_r  <= s6_w1_negmax_r;
      s6b_w1_lz_r      <= s6_w1_lz_r;
      s6b_w1_shifted_r <= w1_shifted;

      // s7
      s7_qx_r   <= s6b_qx_r;
      s7_qy_r   <= s6b_qy_r;
      s7_mask_r <= s6b_mask_r;
      s7_last_r <= s6b_last_r;
      s7_w0_f_r <= s6b_w0_f;
      s7_w1_f_r <= s6b_w1_f;

      // s8 & s9 (aligned with b0_mul / b1_mul LAT=2)
      s8_qx_r   <= s7_qx_r;
      s8_qy_r   <= s7_qy_r;
      s8_mask_r <= s7_mask_r;
      s8_last_r <= s7_last_r;
      b0_exp_r8 <= b0_exp_s1 & {10{~b0_ez}};
      b0_ez_r8  <= b0_ez;
      b0_inf_r8 <= b0_inf;
      b0_nan_r8 <= b0_nan;
      b0_sgn_r8 <= s7_w0_f_r[31] ^ rcp_area_r[31];
      b1_exp_r8 <= b1_exp_s1 & {10{~b1_ez}};
      b1_ez_r8  <= b1_ez;
      b1_inf_r8 <= b1_inf;
      b1_nan_r8 <= b1_nan;
      b1_sgn_r8 <= s7_w1_f_r[31] ^ rcp_area_r[31];

      s9_qx_r   <= s8_qx_r;
      s9_qy_r   <= s8_qy_r;
      s9_mask_r <= s8_mask_r;
      s9_last_r <= s8_last_r;
      b0_exp_r9 <= b0_exp_r8;
      b0_ez_r9  <= b0_ez_r8;
      b0_inf_r9 <= b0_inf_r8;
      b0_nan_r9 <= b0_nan_r8;
      b0_sgn_r9 <= b0_sgn_r8;
      b1_exp_r9 <= b1_exp_r8;
      b1_ez_r9  <= b1_ez_r8;
      b1_inf_r9 <= b1_inf_r8;
      b1_nan_r9 <= b1_nan_r8;
      b1_sgn_r9 <= b1_sgn_r8;

      // s9b
      s9b_qx_r   <= s9_qx_r;
      s9b_qy_r   <= s9_qy_r;
      s9b_mask_r <= s9_mask_r;
      s9b_last_r <= s9_last_r;
      b0_fn_r9b  <= b0_fn;
      b0_fm0_r9b <= b0_fm[0];
      b0_e2_r9b  <= b0_e2;
      b0_ez_r9b  <= b0_ez_r9;
      b0_inf_r9b <= b0_inf_r9;
      b0_nan_r9b <= b0_nan_r9;
      b0_sgn_r9b <= b0_sgn_r9;
      b1_fn_r9b  <= b1_fn;
      b1_fm0_r9b <= b1_fm[0];
      b1_e2_r9b  <= b1_e2;
      b1_ez_r9b  <= b1_ez_r9;
      b1_inf_r9b <= b1_inf_r9;
      b1_nan_r9b <= b1_nan_r9;
      b1_sgn_r9b <= b1_sgn_r9;

      // s10
      s10_qx_r   <= s9b_qx_r;
      s10_qy_r   <= s9b_qy_r;
      s10_mask_r <= s9b_mask_r;
      s10_last_r <= s9b_last_r;
      s10_b0_r   <= s9b_b0;
      s10_b1_r   <= s9b_b1;

      // s11 (sub1 stage 1a)
      s11_qx_r     <= s10_qx_r;
      s11_qy_r     <= s10_qy_r;
      s11_mask_r   <= s10_mask_r;
      s11_last_r   <= s10_last_r;
      s11_b0_r     <= s10_b0_r;
      s11_b1_r     <= s10_b1_r;
      sub1_xb_r11  <= sub1_xb_s10;
      sub1_yb_r11  <= sub1_ovf_s10 ? s10_b0_r[30:23] : 8'h7f;
      sub1_xf_r11  <= sub1_xf_s10;
      sub1_yf_r11  <= sub1_ovf_s10 ? s10_b0_r[22:0]  : 23'h000000;
      sub1_xs_r11  <= sub1_ovf_s10 ? 1'b0 : ~s10_b0_r[31];
      sub1_ys_r11  <= sub1_ovf_s10 ? ~s10_b0_r[31] : 1'b0;
      sub1_sh_r11  <= sub1_sh_s10;
      sub1_xdd_r11 <= (1'b0 ^ ~s10_b0_r[31]) ? sub1_wx_neg : sub1_wx_s10;

      // s11b (sub1 stage 1b)
      s11b_qx_r      <= s11_qx_r;
      s11b_qy_r      <= s11_qy_r;
      s11b_mask_r    <= s11_mask_r;
      s11b_last_r    <= s11_last_r;
      s11b_b0_r      <= s11_b0_r;
      s11b_b1_r      <= s11_b1_r;
      sub1_shrl_r11b <= sub1_shrl;
      sub1_stk_r11b  <= sub1_stk_s11;
      sub1_xdd_r11b  <= sub1_xdd_r11;
      sub1_xb_r11b   <= sub1_xb_r11;
      sub1_yb_r11b   <= sub1_yb_r11;
      sub1_xf_r11b   <= sub1_xf_r11;
      sub1_yf_r11b   <= sub1_yf_r11;
      sub1_xs_r11b   <= sub1_xs_r11;
      sub1_ys_r11b   <= sub1_ys_r11;

      // s12 (sub1 stage 2)
      s12_qx_r       <= s11b_qx_r;
      s12_qy_r       <= s11b_qy_r;
      s12_mask_r     <= s11b_mask_r;
      s12_last_r     <= s11b_last_r;
      s12_b0_r       <= s11b_b0_r;
      s12_b1_r       <= s11b_b1_r;
      sub1_frac_r12  <= sub1_frac_s11b;
      sub1_neg_r12   <= sub1_add26[25];
      sub1_fzero_r12 <= (sub1_add26 == 26'd0) && (sub1_shrl_r11b[2:1] == 2'b00) && !(sub1_shrl_r11b[0] | sub1_stk_r11b);
      sub1_xb_r12    <= sub1_xb_r11b;
      sub1_yb_r12    <= sub1_yb_r11b;
      sub1_xf_r12    <= sub1_xf_r11b;
      sub1_yf_r12    <= sub1_yf_r11b;
      sub1_xs_r12    <= sub1_xs_r11b;
      sub1_ys_r12    <= sub1_ys_r11b;

      // s13 (sub1 stage 3)
      s13_qx_r       <= s12_qx_r;
      s13_qy_r       <= s12_qy_r;
      s13_mask_r     <= s12_mask_r;
      s13_last_r     <= s12_last_r;
      s13_b0_r       <= s12_b0_r;
      s13_b1_r       <= s12_b1_r;
      sub1_xbs_r13   <= sub1_xbs;
      sub1_clz_r13   <= sub1_clz_s12;
      sub1_neg_r13   <= sub1_neg_r12;
      sub1_fzero_r13 <= sub1_fzero_r12;
      sub1_xb_r13    <= sub1_xb_r12;
      sub1_yb_r13    <= sub1_yb_r12;
      sub1_xf_r13    <= sub1_xf_r12;
      sub1_yf_r13    <= sub1_yf_r12;
      sub1_xs_r13    <= sub1_xs_r12;
      sub1_ys_r13    <= sub1_ys_r12;

      // s14 (sub1 pack -> s14_omb0_r)
      s14_qx_r   <= s13_qx_r;
      s14_qy_r   <= s13_qy_r;
      s14_mask_r <= s13_mask_r;
      s14_last_r <= s13_last_r;
      s14_b0_r   <= s13_b0_r;
      s14_b1_r   <= s13_b1_r;
      s14_omb0_r <= s13_omb0;

      // s15 (sub2 stage 1)
      s15_qx_r     <= s14_qx_r;
      s15_qy_r     <= s14_qy_r;
      s15_mask_r   <= s14_mask_r;
      s15_last_r   <= s14_last_r;
      s15_b0_r     <= s14_b0_r;
      s15_b1_r     <= s14_b1_r;
      sub2_xb_r15  <= sub2_xb_s14;
      sub2_yb_r15  <= sub2_ovf_s14 ? s14_b1_r[30:23] : s14_omb0_r[30:23];
      sub2_xf_r15  <= sub2_xf_s14;
      sub2_yf_r15  <= sub2_ovf_s14 ? s14_b1_r[22:0]  : s14_omb0_r[22:0];
      sub2_xs_r15  <= sub2_ovf_s14 ? s14_omb0_r[31] : ~s14_b1_r[31];
      sub2_ys_r15  <= sub2_ovf_s14 ? ~s14_b1_r[31]  : s14_omb0_r[31];
      sub2_as_r15  <= s14_omb0_r[31];
      sub2_bs_r15  <= s14_b1_r[31];
      sub2_sh_r15  <= sub2_sh_s13;
      sub2_xdd_r15 <= (s14_omb0_r[31] ^ ~s14_b1_r[31]) ? sub2_wx_neg : sub2_wx_s14;

      // s15b (sub2 stage 1b)
      s15b_qx_r      <= s15_qx_r;
      s15b_qy_r      <= s15_qy_r;
      s15b_mask_r    <= s15_mask_r;
      s15b_last_r    <= s15_last_r;
      s15b_b0_r      <= s15_b0_r;
      s15b_b1_r      <= s15_b1_r;
      sub2_shrl_r15b <= sub2_shrl;
      sub2_stk_r15b  <= sub2_stk_s15;
      sub2_xdd_r15b  <= sub2_xdd_r15;
      sub2_xb_r15b   <= sub2_xb_r15;
      sub2_yb_r15b   <= sub2_yb_r15;
      sub2_xf_r15b   <= sub2_xf_r15;
      sub2_yf_r15b   <= sub2_yf_r15;
      sub2_xs_r15b   <= sub2_xs_r15;
      sub2_ys_r15b   <= sub2_ys_r15;
      sub2_as_r15b   <= sub2_as_r15;
      sub2_bs_r15b   <= sub2_bs_r15;

      // s16 (sub2 stage 2)
      s16_qx_r       <= s15b_qx_r;
      s16_qy_r       <= s15b_qy_r;
      s16_mask_r     <= s15b_mask_r;
      s16_last_r     <= s15b_last_r;
      s16_b0_r       <= s15b_b0_r;
      s16_b1_r       <= s15b_b1_r;
      sub2_frac_r16  <= sub2_frac_s15b;
      sub2_neg_r16   <= sub2_add26[25];
      sub2_fzero_r16 <= (sub2_add26 == 26'd0) && (sub2_shrl_r15b[2:1] == 2'b00) && !(sub2_shrl_r15b[0] | sub2_stk_r15b);
      sub2_xb_r16    <= sub2_xb_r15b;
      sub2_yb_r16    <= sub2_yb_r15b;
      sub2_xf_r16    <= sub2_xf_r15b;
      sub2_yf_r16    <= sub2_yf_r15b;
      sub2_xs_r16    <= sub2_xs_r15b;
      sub2_ys_r16    <= sub2_ys_r15b;
      sub2_as_r16    <= sub2_as_r15b;
      sub2_bs_r16    <= sub2_bs_r15b;

      // s17 (sub2 stage 3)
      s17_qx_r       <= s16_qx_r;
      s17_qy_r       <= s16_qy_r;
      s17_mask_r     <= s16_mask_r;
      s17_last_r     <= s16_last_r;
      s17_b0_r       <= s16_b0_r;
      s17_b1_r       <= s16_b1_r;
      sub2_xbs_r17   <= sub2_xbs;
      sub2_clz_r17   <= sub2_clz_s16;
      sub2_neg_r17   <= sub2_neg_r16;
      sub2_fzero_r17 <= sub2_fzero_r16;
      sub2_xb_r17    <= sub2_xb_r16;
      sub2_yb_r17    <= sub2_yb_r16;
      sub2_xf_r17    <= sub2_xf_r16;
      sub2_yf_r17    <= sub2_yf_r16;
      sub2_xs_r17    <= sub2_xs_r16;
      sub2_ys_r17    <= sub2_ys_r16;
      sub2_as_r17    <= sub2_as_r16;
      sub2_bs_r17    <= sub2_bs_r16;

      // Output register
      if (fsm_r == ST_EMPTY_OUT) begin
        quad_out_r <= 133'd1;
      end else if (s17_vld_r && ((s17_mask_r != 4'd0) || s17_last_r)) begin
        quad_out_r <= {s17_qx_r, s17_qy_r, s17_mask_r, s17_b0_r, s17_b1_r, s17_b2, s17_last_r};
      end
    end
  end

endmodule
`default_nettype wire
