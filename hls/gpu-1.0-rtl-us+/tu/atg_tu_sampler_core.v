/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_sampler_core: Stage 4 UltraScale+ RTL for TuSamplerProc.
 * Combines 9-stage pipelined atg_tu_sampler_pipe (with LAT=2 24x24 DSP48E2
 * multipliers) and dual 24-bit am_div units for REPEAT / MIRRORED_REPEAT wrap.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_sampler_core(
  input wire clk,
  input wire rst_n,
  input wire [427:0] _req_r,
  input wire _req_r_vld,
  input wire _rsp_s_rdy,
  output wire _req_r_rdy,
  output wire [275:0] _rsp_s,
  output wire _rsp_s_vld
);
  localparam [2:0] ST_IDLE  = 3'd0;
  localparam [2:0] ST_PREP  = 3'd1;
  localparam [2:0] ST_DIV   = 3'd2;
  localparam [2:0] ST_CALC1 = 3'd3;
  localparam [2:0] ST_CALC2 = 3'd4;
  localparam [2:0] ST_CALC3 = 3'd5;

  wire [275:0] pipe_rsp;
  wire pipe_rsp_vld;
  wire pipe_rsp_rdy;
  wire [85:0] pipe_meta;

  atg_tu_sampler_pipe u_pipe (
    .clk(clk),
    .rst_n(rst_n),
    ._req_r(_req_r),
    ._req_r_vld(_req_r_vld),
    ._rsp_s_rdy(pipe_rsp_rdy),
    ._req_r_rdy(_req_r_rdy),
    ._rsp_s(pipe_rsp),
    ._rsp_s_vld(pipe_rsp_vld),
    .out_meta(pipe_meta)
  );

  // Unpack metadata from pipe_meta
  wire [23:0] m_i0     = pipe_meta[85:62];
  wire [23:0] m_j0     = pipe_meta[61:38];
  wire [15:0] m_width  = pipe_meta[37:22];
  wire [15:0] m_height = pipe_meta[21:6];
  wire [2:0]  m_wrap_u = pipe_meta[5:3];
  wire [2:0]  m_wrap_v = pipe_meta[2:0];

  wire need_div_u = (m_wrap_u[2:1] == 2'b00);
  wire need_div_v = (m_wrap_v[2:1] == 2'b00);
  wire need_div   = need_div_u | need_div_v;

  // Control registers (with reset)
  reg [2:0] state;
  reg out_vld;
  reg div_start;

  // Datapath registers (reset-free)
  reg [275:0] out_rsp;
  reg [275:0] hold_rsp;
  reg [23:0]  hold_i0;
  reg [23:0]  hold_j0;
  reg [15:0]  hold_width;
  reg [15:0]  hold_height;
  reg         hold_mir_u;
  reg         hold_mir_v;
  reg         hold_need_u;
  reg         hold_need_v;

  reg [23:0]  div_a_u;
  reg [23:0]  div_b_u;
  reg [23:0]  div_a_v;
  reg [23:0]  div_b_v;
  reg [16:0]  hold_n_u;
  reg [16:0]  hold_n_v;
  reg [17:0]  hold_p_u;
  reg [17:0]  hold_p_v;
  reg [17:0]  r_m0_u;
  reg [17:0]  r_m0_v;
  reg [17:0]  r_m1_u;
  reg [17:0]  r_m1_v;
  reg [16:0]  r_2n_m1_u;
  reg [16:0]  r_2n_m1_v;

  // Output handshake
  assign _rsp_s = out_rsp;
  assign _rsp_s_vld = out_vld;

  wire out_can_accept = ~out_vld | _rsp_s_rdy;
  assign pipe_rsp_rdy = (state == ST_IDLE) & out_can_accept;

  // ST_PREP arithmetic: |i0|, |j0|, n_eff, p
  wire [23:0] neg_i0;
  wire [23:0] neg_j0;
  wire neg_i0_bo_unused;
  wire neg_j0_bo_unused;
  am_sub #(.W(24)) u_neg_i0 (.a(24'd0), .b(hold_i0), .bi(1'b0), .d(neg_i0), .bo(neg_i0_bo_unused));
  am_sub #(.W(24)) u_neg_j0 (.a(24'd0), .b(hold_j0), .bi(1'b0), .d(neg_j0), .bo(neg_j0_bo_unused));

  wire [23:0] mag_i0 = hold_i0[23] ? neg_i0 : hold_i0;
  wire [23:0] mag_j0 = hold_j0[23] ? neg_j0 : hold_j0;
  wire [16:0] n_u_eff = (hold_width  == 16'd0) ? 17'd1 : {1'b0, hold_width};
  wire [16:0] n_v_eff = (hold_height == 16'd0) ? 17'd1 : {1'b0, hold_height};
  wire [17:0] p_u_val = hold_mir_u ? {n_u_eff, 1'b0} : {1'b0, n_u_eff};
  wire [17:0] p_v_val = hold_mir_v ? {n_v_eff, 1'b0} : {1'b0, n_v_eff};

  // Dual 24-bit am_div
  wire        div_u_busy;
  wire        div_u_done;
  wire [23:0] div_u_q;
  wire [23:0] div_u_r;
  am_div #(.W(24), .CW(5)) u_div_u (
    .clk(clk),
    .rst_n(rst_n),
    .start(div_start),
    .a(div_a_u),
    .b(div_b_u),
    .busy(div_u_busy),
    .done(div_u_done),
    .q(div_u_q),
    .r(div_u_r)
  );

  wire        div_v_busy;
  wire        div_v_done;
  wire [23:0] div_v_q;
  wire [23:0] div_v_r;
  am_div #(.W(24), .CW(5)) u_div_v (
    .clk(clk),
    .rst_n(rst_n),
    .start(div_start),
    .a(div_a_v),
    .b(div_b_v),
    .busy(div_v_busy),
    .done(div_v_done),
    .q(div_v_q),
    .r(div_v_r)
  );

  wire div_unused_ok = &{1'b0, div_u_busy, div_v_busy, div_v_done, div_u_q, div_v_q,
                         neg_i0_bo_unused, neg_j0_bo_unused};

  // ST_CALC1 arithmetic: pos_mod m0 = (neg && rem != 0) ? (p - rem) : rem
  wire [17:0] p_minus_rem_u;
  wire [17:0] p_minus_rem_v;
  wire pmr_u_bo_unused;
  wire pmr_v_bo_unused;
  am_sub #(.W(18)) u_pmr_u (.a(hold_p_u), .b(div_u_r[17:0]), .bi(1'b0), .d(p_minus_rem_u), .bo(pmr_u_bo_unused));
  am_sub #(.W(18)) u_pmr_v (.a(hold_p_v), .b(div_v_r[17:0]), .bi(1'b0), .d(p_minus_rem_v), .bo(pmr_v_bo_unused));

  wire [17:0] m0_u_val = (hold_i0[23] && (div_u_r[17:0] != 18'd0)) ? p_minus_rem_u : div_u_r[17:0];
  wire [17:0] m0_v_val = (hold_j0[23] && (div_v_r[17:0] != 18'd0)) ? p_minus_rem_v : div_v_r[17:0];

  // ST_CALC2 arithmetic: m1 = (m0 + 1 == p) ? 0 : m0 + 1; 2n - 1
  wire [17:0] m0_u_inc;
  wire [17:0] m0_v_inc;
  wire m0_u_co_unused;
  wire m0_v_co_unused;
  am_add #(.W(18)) u_m0_u_inc (.a(r_m0_u), .b(18'd1), .ci(1'b0), .s(m0_u_inc), .co(m0_u_co_unused));
  am_add #(.W(18)) u_m0_v_inc (.a(r_m0_v), .b(18'd1), .ci(1'b0), .s(m0_v_inc), .co(m0_v_co_unused));

  wire [17:0] m1_u_val = (m0_u_inc == hold_p_u) ? 18'd0 : m0_u_inc;
  wire [17:0] m1_v_val = (m0_v_inc == hold_p_v) ? 18'd0 : m0_v_inc;

  wire [16:0] two_n_m1_u_val;
  wire [16:0] two_n_m1_v_val;
  wire tnm_u_bo_unused;
  wire tnm_v_bo_unused;
  am_sub #(.W(17)) u_tnm_u (.a(hold_p_u[16:0]), .b(17'd1), .bi(1'b0), .d(two_n_m1_u_val), .bo(tnm_u_bo_unused));
  am_sub #(.W(17)) u_tnm_v (.a(hold_p_v[16:0]), .b(17'd1), .bi(1'b0), .d(two_n_m1_v_val), .bo(tnm_v_bo_unused));

  // ST_CALC3 arithmetic: mirror fold if hold_mir_*
  wire [16:0] fold_x0_u;
  wire [16:0] fold_x1_u;
  wire [16:0] fold_x0_v;
  wire [16:0] fold_x1_v;
  wire fx0_u_bo_unused;
  wire fx1_u_bo_unused;
  wire fx0_v_bo_unused;
  wire fx1_v_bo_unused;
  am_sub #(.W(17)) u_fx0_u (.a(r_2n_m1_u), .b(r_m0_u[16:0]), .bi(1'b0), .d(fold_x0_u), .bo(fx0_u_bo_unused));
  am_sub #(.W(17)) u_fx1_u (.a(r_2n_m1_u), .b(r_m1_u[16:0]), .bi(1'b0), .d(fold_x1_u), .bo(fx1_u_bo_unused));
  am_sub #(.W(17)) u_fx0_v (.a(r_2n_m1_v), .b(r_m0_v[16:0]), .bi(1'b0), .d(fold_x0_v), .bo(fx0_v_bo_unused));
  am_sub #(.W(17)) u_fx1_v (.a(r_2n_m1_v), .b(r_m1_v[16:0]), .bi(1'b0), .d(fold_x1_v), .bo(fx1_v_bo_unused));

  wire [15:0] x0_u = (hold_mir_u && (r_m0_u >= {1'b0, hold_n_u})) ? fold_x0_u[15:0] : r_m0_u[15:0];
  wire [15:0] x1_u = (hold_mir_u && (r_m1_u >= {1'b0, hold_n_u})) ? fold_x1_u[15:0] : r_m1_u[15:0];
  wire [15:0] x0_v = (hold_mir_v && (r_m0_v >= {1'b0, hold_n_v})) ? fold_x0_v[15:0] : r_m0_v[15:0];
  wire [15:0] x1_v = (hold_mir_v && (r_m1_v >= {1'b0, hold_n_v})) ? fold_x1_v[15:0] : r_m1_v[15:0];

  wire [15:0] fin_t00_x = hold_need_u ? x0_u : hold_rsp[275:260];
  wire [15:0] fin_t10_x = hold_need_u ? x1_u : hold_rsp[242:227];
  wire [15:0] fin_t01_x = hold_need_u ? x0_u : hold_rsp[209:194];
  wire [15:0] fin_t11_x = hold_need_u ? x1_u : hold_rsp[176:161];

  wire [15:0] fin_t00_y = hold_need_v ? x0_v : hold_rsp[259:244];
  wire [15:0] fin_t10_y = hold_need_v ? x0_v : hold_rsp[226:211];
  wire [15:0] fin_t01_y = hold_need_v ? x1_v : hold_rsp[193:178];
  wire [15:0] fin_t11_y = hold_need_v ? x1_v : hold_rsp[160:145];

  wire [275:0] patched_rsp = {
    fin_t00_x, fin_t00_y, hold_rsp[243],
    fin_t10_x, fin_t10_y, hold_rsp[210],
    fin_t01_x, fin_t01_y, hold_rsp[177],
    fin_t11_x, fin_t11_y, hold_rsp[144],
    hold_rsp[143:0]
  };

  wire calc_unused_ok = &{1'b0, pmr_u_bo_unused, pmr_v_bo_unused,
                          m0_u_co_unused, m0_v_co_unused,
                          tnm_u_bo_unused, tnm_v_bo_unused,
                          fx0_u_bo_unused, fx1_u_bo_unused,
                          fx0_v_bo_unused, fx1_v_bo_unused,
                          div_u_r[23:18], div_v_r[23:18],
                          fold_x0_u[16], fold_x1_u[16],
                          fold_x0_v[16], fold_x1_v[16]};

  // Control FSM (reset)
  always @(posedge clk) begin
    if (!rst_n) begin
      state     <= ST_IDLE;
      out_vld   <= 1'b0;
      div_start <= 1'b0;
    end else begin
      div_start <= 1'b0;
      if (out_vld && _rsp_s_rdy) begin
        out_vld <= 1'b0;
      end
      case (state)
        ST_IDLE: begin
          if (pipe_rsp_vld && out_can_accept) begin
            if (!need_div) begin
              out_vld <= 1'b1;
            end else begin
              state <= ST_PREP;
            end
          end
        end
        ST_PREP: begin
          div_start <= 1'b1;
          state     <= ST_DIV;
        end
        ST_DIV: begin
          if (div_u_done) begin
            state <= ST_CALC1;
          end
        end
        ST_CALC1: begin
          state <= ST_CALC2;
        end
        ST_CALC2: begin
          state <= ST_CALC3;
        end
        ST_CALC3: begin
          out_vld <= 1'b1;
          state   <= ST_IDLE;
        end
        default: begin
          state <= ST_IDLE;
        end
      endcase
    end
  end

  // Datapath registers (reset-free)
  always @(posedge clk) begin
    case (state)
      ST_IDLE: begin
        if (pipe_rsp_vld && out_can_accept) begin
          if (!need_div) begin
            out_rsp <= pipe_rsp;
          end else begin
            hold_rsp    <= pipe_rsp;
            hold_i0     <= m_i0;
            hold_j0     <= m_j0;
            hold_width  <= m_width;
            hold_height <= m_height;
            hold_mir_u  <= m_wrap_u[0];
            hold_mir_v  <= m_wrap_v[0];
            hold_need_u <= need_div_u;
            hold_need_v <= need_div_v;
          end
        end
      end
      ST_PREP: begin
        div_a_u  <= mag_i0;
        div_b_u  <= {6'd0, p_u_val};
        div_a_v  <= mag_j0;
        div_b_v  <= {6'd0, p_v_val};
        hold_n_u <= n_u_eff;
        hold_n_v <= n_v_eff;
        hold_p_u <= p_u_val;
        hold_p_v <= p_v_val;
      end
      ST_CALC1: begin
        r_m0_u <= m0_u_val;
        r_m0_v <= m0_v_val;
      end
      ST_CALC2: begin
        r_m1_u    <= m1_u_val;
        r_m1_v    <= m1_v_val;
        r_2n_m1_u <= two_n_m1_u_val;
        r_2n_m1_v <= two_n_m1_v_val;
      end
      ST_CALC3: begin
        out_rsp <= patched_rsp;
      end
      default: begin
      end
    endcase
  end

endmodule

`default_nettype wire
