/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_warp_core: Stage 4 UltraScale+ RTL for SuWarpProc.
 * Combines 8-lane XLS-generated ALU (atg_su_alu), shared 7-stage pipelined
 * FPU (atg_su_fpu), shared 7-stage pipelined RSQRT (atg_su_rsqrt),
 * combinational FP32 floor (atg_su_floor), 48-bit am_div (RCP), and
 * iterative DSP48E2-pipelined EXP2/LOG2.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_warp_core(
  input wire clk,
  input wire rst_n,
  input wire [62:0] _cmd_r,
  input wire _cmd_r_vld,
  output wire _cmd_r_rdy,
  output wire [4387:0] _rsp_s,
  output wire _rsp_s_vld,
  input wire _rsp_s_rdy
);
  // Unit encodings
  localparam [3:0] ATG_UNIT_ALU  = 4'd1;
  localparam [3:0] ATG_UNIT_FPU  = 4'd2;
  localparam [3:0] ATG_UNIT_XU   = 4'd4;

  // FPU opcodes needed by EXP2 / LOG2
  localparam [7:0] ATG_FPU_FADD    = 8'd0;
  localparam [7:0] ATG_FPU_FSUB    = 8'd1;
  localparam [7:0] ATG_FPU_FMUL    = 8'd2;
  localparam [7:0] ATG_FPU_FCVTWS  = 8'd10;
  localparam [7:0] ATG_FPU_FCVTWUS = 8'd11;
  localparam [7:0] ATG_FPU_FCVTSW  = 8'd12;
  localparam [7:0] ATG_FPU_FCVTSWU = 8'd13;

  // XU opcodes
  localparam [7:0] ATG_XU_RCP  = 8'd0;
  localparam [7:0] ATG_XU_RSQ  = 8'd1;
  localparam [7:0] ATG_XU_EXP2 = 8'd2;
  localparam [7:0] ATG_XU_LOG2 = 8'd3;

  // FSM states
  localparam [4:0] ST_IDLE        = 5'd0;
  localparam [4:0] ST_ALU         = 5'd1;
  localparam [4:0] ST_FPU_PIPE    = 5'd2;
  localparam [4:0] ST_RSQ_PIPE    = 5'd3;
  localparam [4:0] ST_RCP_CHECK   = 5'd4;
  localparam [4:0] ST_RCP_DIV     = 5'd5;
  localparam [4:0] ST_EXP2_CHECK  = 5'd6;
  localparam [4:0] ST_EXP2_FPU    = 5'd7;
  localparam [4:0] ST_EXP2_LOOP   = 5'd8;
  localparam [4:0] ST_EXP2_MUL    = 5'd9;
  localparam [4:0] ST_EXP2_PACK   = 5'd10;
  localparam [4:0] ST_LOG2_CHECK  = 5'd11;
  localparam [4:0] ST_LOG2_LOOP   = 5'd12;
  localparam [4:0] ST_LOG2_MUL    = 5'd13;
  localparam [4:0] ST_LOG2_FPU    = 5'd14;
  localparam [4:0] ST_COMMIT      = 5'd15;

  // Unpack _cmd_r
  wire [3:0]  cmd_unit    = _cmd_r[62:59];
  wire [7:0]  cmd_op      = _cmd_r[58:51];
  wire [3:0]  cmd_rd      = _cmd_r[50:47];
  wire [3:0]  cmd_rs1     = _cmd_r[46:43];
  wire [3:0]  cmd_rs2     = _cmd_r[42:39];
  wire [3:0]  cmd_rs3     = _cmd_r[38:35];
  wire [31:0] cmd_imm     = _cmd_r[34:3];
  wire        cmd_use_imm = _cmd_r[2];
  wire        cmd_sat     = _cmd_r[1];
  wire        cmd_wrd     = _cmd_r[0];

  // Control registers (with synchronous reset)
  reg [4:0]  state;
  reg        out_vld;
  reg [15:0] pc;
  reg [7:0]  exec_mask;
  reg [3:0]  issue_cnt;
  reg [3:0]  cap_cnt;
  reg [2:0]  lane_idx;
  reg [4:0]  iter_idx;
  reg [2:0]  sub_step;
  reg [3:0]  wait_cnt;
  reg        div_start;
  reg [1:0]  mul_wait;

  // Architectural register file: 16 regs x 8 lanes x 32 bits
  reg [31:0] regs [0:127];

  // Latched instruction & operands (reset-free datapath)
  reg [3:0]  r_unit;
  reg [7:0]  r_op;
  reg [3:0]  r_rd;
  reg        r_sat;
  reg        r_wrd;

  reg [31:0] op_a [0:7];
  reg [31:0] op_b [0:7];
  reg [31:0] op_c [0:7];
  reg [31:0] res_lane [0:7];

  reg [31:0] out_lane_res [0:7];
  reg [7:0]  out_wmask;
  reg [3:0]  out_rd;

  // SFU working registers (reset-free)
  reg [31:0] sfu_a;
  reg [31:0] sfu_fl;
  reg [31:0] sfu_n;
  reg [23:0] sfu_fq24;
  reg [39:0] sfu_acc;
  reg [29:0] sfu_m;
  reg [23:0] sfu_lacc;
  reg [31:0] sfu_e_fp;
  reg [31:0] sfu_log_fp;
  reg [47:0] div_a;
  reg [47:0] div_b;

  // Handshake
  wire out_can_accept = !out_vld || _rsp_s_rdy;
  assign _cmd_r_rdy = (state == ST_IDLE) && out_can_accept;
  assign _rsp_s_vld = out_vld;

  // Pack _rsp_s: {regs[15:0][7:0], exec_mask, pc, out_lane_res[7:0], out_wmask, out_rd}
  wire [4095:0] regs_packed;
  genvar gi, gj;
  generate
    for (gi = 0; gi < 16; gi = gi + 1) begin : g_pack_r
      for (gj = 0; gj < 8; gj = gj + 1) begin : g_pack_l
        assign regs_packed[(gi * 8 + gj) * 32 +: 32] = regs[gi * 8 + gj];
      end
    end
  endgenerate

  wire [255:0] out_lanes_packed = {
    out_lane_res[7], out_lane_res[6], out_lane_res[5], out_lane_res[4],
    out_lane_res[3], out_lane_res[2], out_lane_res[1], out_lane_res[0]
  };

  assign _rsp_s = {regs_packed, exec_mask, pc, out_lanes_packed, out_wmask, out_rd};

  // 8-lane ALU
  wire [31:0] alu_out [0:7];
  generate
    for (gj = 0; gj < 8; gj = gj + 1) begin : g_alu
      atg_su_alu u_alu (
        .clk(clk),
        .rst_n(rst_n),
        .op(r_op[4:0]),
        .a(op_a[gj]),
        .b(op_b[gj]),
        .c(op_c[gj]),
        .out(alu_out[gj])
      );
    end
  endgenerate

  // Shared 7-stage pipelined FPU
  reg  [7:0]  fpu_op_r;
  reg  [31:0] fpu_a_r;
  reg  [31:0] fpu_b_r;
  reg  [31:0] fpu_c_r;
  reg         fpu_sat_r;
  wire [31:0] fpu_out;
  atg_su_fpu u_fpu (
    .clk(clk),
    .rst_n(rst_n),
    .op(fpu_op_r),
    .a(fpu_a_r),
    .b(fpu_b_r),
    .c(fpu_c_r),
    .sat(fpu_sat_r),
    .out(fpu_out)
  );

  // Shared 7-stage pipelined RSQRT
  wire [31:0] rsqrt_in = op_a[issue_cnt[2:0]];
  wire [31:0] rsqrt_out;
  atg_su_rsqrt u_rsqrt (
    .clk(clk),
    .rst_n(rst_n),
    .a(rsqrt_in),
    .out(rsqrt_out)
  );

  // Combinational FP32 floor
  wire [31:0] floor_out;
  atg_su_floor u_floor (
    .a(sfu_a),
    .out(floor_out)
  );

  // Shared 48-bit am_div for RCP
  wire        div_busy;
  wire        div_done;
  wire [47:0] div_q;
  wire [47:0] div_r;
  am_div #(.W(48), .CW(6)) u_div (
    .clk(clk),
    .rst_n(rst_n),
    .start(div_start),
    .a(div_a),
    .b(div_b),
    .busy(div_busy),
    .done(div_done),
    .q(div_q),
    .r(div_r)
  );

  // Shared 40x40 LAT=2 DSP48E2 multiplier for EXP2 and LOG2
  reg [39:0] mul_a_r;
  reg [39:0] mul_b_r;
  wire [79:0] mul_p;
  am_mul #(.AW(40), .BW(40), .SIGNED(0), .LAT(2)) u_sfu_mul (
    .clk(clk),
    .en(1'b1),
    .a(mul_a_r),
    .b(mul_b_r),
    .p(mul_p)
  );

  // XU_EXPK_TAB ROM (24 x 40-bit)
  reg [39:0] expk_val;
  always @(*) begin
    case (iter_idx)
      5'd0:  expk_val = 40'd388736063997;
      5'd1:  expk_val = 40'd326886762695;
      5'd2:  expk_val = 40'd299756483061;
      5'd3:  expk_val = 40'd287047791590;
      5'd4:  expk_val = 40'd280896949334;
      5'd5:  expk_val = 40'd277871131102;
      5'd6:  expk_val = 40'd276370466797;
      5'd7:  expk_val = 40'd275623176555;
      5'd8:  expk_val = 40'd275250289512;
      5'd9:  expk_val = 40'd275064035212;
      5'd10: expk_val = 40'd274970955329;
      5'd11: expk_val = 40'd274924427200;
      5'd12: expk_val = 40'd274901166088;
      5'd13: expk_val = 40'd274889536270;
      5'd14: expk_val = 40'd274883721545;
      5'd15: expk_val = 40'd274880814229;
      5'd16: expk_val = 40'd274879360583;
      5'd17: expk_val = 40'd274878633762;
      5'd18: expk_val = 40'd274878270353;
      5'd19: expk_val = 40'd274878088648;
      5'd20: expk_val = 40'd274877997796;
      5'd21: expk_val = 40'd274877952370;
      5'd22: expk_val = 40'd274877929657;
      5'd23: expk_val = 40'd274877918301;
      default: expk_val = 40'd0;
    endcase
  end

  // Helper arithmetic instances (0 bare operators)
  wire [15:0] next_pc;
  wire        pc_co_unused;
  am_add #(.W(16)) u_pc_inc (
    .a(pc),
    .b(16'd1),
    .ci(1'b0),
    .s(next_pc),
    .co(pc_co_unused)
  );

  wire [3:0] next_issue_cnt;
  wire       issue_co_unused;
  am_add #(.W(4)) u_issue_inc (
    .a(issue_cnt),
    .b(4'd1),
    .ci(1'b0),
    .s(next_issue_cnt),
    .co(issue_co_unused)
  );

  wire [3:0] next_cap_cnt;
  wire       cap_co_unused;
  am_add #(.W(4)) u_cap_inc (
    .a(cap_cnt),
    .b(4'd1),
    .ci(1'b0),
    .s(next_cap_cnt),
    .co(cap_co_unused)
  );

  wire [2:0] next_lane_idx;
  wire       lane_co_unused;
  am_add #(.W(3)) u_lane_inc (
    .a(lane_idx),
    .b(3'd1),
    .ci(1'b0),
    .s(next_lane_idx),
    .co(lane_co_unused)
  );

  wire [4:0] next_iter_idx;
  wire       iter_co_unused;
  am_add #(.W(5)) u_iter_inc (
    .a(iter_idx),
    .b(5'd1),
    .ci(1'b0),
    .s(next_iter_idx),
    .co(iter_co_unused)
  );

  wire [3:0] next_wait_cnt;
  wire       wait_co_unused;
  am_add #(.W(4)) u_wait_inc (
    .a(wait_cnt),
    .b(4'd1),
    .ci(1'b0),
    .s(next_wait_cnt),
    .co(wait_co_unused)
  );

  wire [2:0] next_sub_step;
  wire       sub_co_unused;
  am_add #(.W(3)) u_sub_inc (
    .a(sub_step),
    .b(3'd1),
    .ci(1'b0),
    .s(next_sub_step),
    .co(sub_co_unused)
  );

  // RCP exponent calculations
  wire        sfu_sign = sfu_a[31];
  wire [7:0]  sfu_exp  = sfu_a[30:23];
  wire [22:0] sfu_frac = sfu_a[22:0];
  wire        sfu_is_nan = (sfu_exp == 8'hFF) && (sfu_frac != 23'd0);

  wire [8:0] rcp_exp_exact;
  wire       rcp_exp_exact_bo;
  am_sub #(.W(9)) u_rcp_exp_exact (
    .a(9'd254),
    .b({1'b0, sfu_exp}),
    .bi(1'b0),
    .d(rcp_exp_exact),
    .bo(rcp_exp_exact_bo)
  );

  wire [9:0] rcp_exp_s;
  wire       rcp_exp_s_bo;
  am_sub #(.W(10)) u_rcp_exp_s (
    .a(10'd253),
    .b({2'b00, sfu_exp}),
    .bi(1'b0),
    .d(rcp_exp_s),
    .bo(rcp_exp_s_bo)
  );

  // EXP2 rounding & exponent
  wire [23:0] exp2_mant_rounded;
  wire        exp2_mant_co;
  am_add #(.W(24)) u_exp2_round (
    .a({1'b0, sfu_acc[37:15]}),
    .b({23'd0, sfu_acc[14]}),
    .ci(1'b0),
    .s(exp2_mant_rounded),
    .co(exp2_mant_co)
  );

  wire [31:0] exp2_exp_127;
  wire        exp2_exp_127_co;
  am_add #(.W(32)) u_exp2_exp_127 (
    .a(sfu_n),
    .b(32'd127),
    .ci(exp2_mant_rounded[23]),
    .s(exp2_exp_127),
    .co(exp2_exp_127_co)
  );

  // LOG2 exponent e = exp - 127
  wire [31:0] log2_e_s32;
  wire        log2_e_bo;
  am_sub #(.W(32)) u_log2_e (
    .a({24'd0, sfu_exp}),
    .b(32'd127),
    .bi(1'b0),
    .d(log2_e_s32),
    .bo(log2_e_bo)
  );

  // Bit index 23 - iter_idx
  wire [4:0] bit_pos_23;
  wire       bit_pos_bo;
  am_sub #(.W(5)) u_bit_pos (
    .a(5'd23),
    .b(iter_idx),
    .bi(1'b0),
    .d(bit_pos_23),
    .bo(bit_pos_bo)
  );

  wire unused_ok = &{
    1'b0, div_busy, div_r, div_q[47:23],
    mul_p[79:78], mul_p[37:0],
    pc_co_unused, issue_co_unused, cap_co_unused, lane_co_unused,
    iter_co_unused, wait_co_unused, sub_co_unused,
    rcp_exp_exact_bo, rcp_exp_s_bo, exp2_mant_co, exp2_exp_127_co,
    log2_e_bo, bit_pos_bo
  };

  integer k;

  always @(posedge clk) begin
    if (!rst_n) begin
      state     <= ST_IDLE;
      out_vld   <= 1'b0;
      pc        <= 16'd0;
      exec_mask <= 8'hFF;
      issue_cnt <= 4'd0;
      cap_cnt   <= 4'd0;
      lane_idx  <= 3'd0;
      iter_idx  <= 5'd0;
      sub_step  <= 3'd0;
      wait_cnt  <= 4'd0;
      div_start <= 1'b0;
      mul_wait  <= 2'd0;
      for (k = 0; k < 128; k = k + 1) begin
        regs[k] <= 32'd0;
      end
    end else begin
      div_start <= 1'b0;
      if (out_vld && _rsp_s_rdy) begin
        out_vld <= 1'b0;
      end

      case (state)
        ST_IDLE: begin
          if (_cmd_r_vld && out_can_accept) begin
            r_unit <= cmd_unit;
            r_op   <= cmd_op;
            r_rd   <= cmd_rd;
            r_sat  <= cmd_sat;
            r_wrd  <= cmd_wrd;
            for (k = 0; k < 8; k = k + 1) begin
              op_a[k] <= regs[{cmd_rs1, k[2:0]}];
              op_b[k] <= cmd_use_imm ? cmd_imm : regs[{cmd_rs2, k[2:0]}];
              op_c[k] <= regs[{cmd_rs3, k[2:0]}];
            end
            issue_cnt <= 4'd0;
            cap_cnt   <= 4'd0;
            lane_idx  <= 3'd0;
            iter_idx  <= 5'd0;
            sub_step  <= 3'd0;
            wait_cnt  <= 4'd0;
            mul_wait  <= 2'd0;

            case (cmd_unit)
              ATG_UNIT_ALU: state <= ST_ALU;
              ATG_UNIT_FPU: state <= ST_FPU_PIPE;
              ATG_UNIT_XU: begin
                case (cmd_op)
                  ATG_XU_RCP:  state <= ST_RCP_CHECK;
                  ATG_XU_RSQ:  state <= ST_RSQ_PIPE;
                  ATG_XU_EXP2: state <= ST_EXP2_CHECK;
                  ATG_XU_LOG2: state <= ST_LOG2_CHECK;
                  default: begin
                    for (k = 0; k < 8; k = k + 1) res_lane[k] <= 32'h7FC00000;
                    state <= ST_COMMIT;
                  end
                endcase
              end
              default: begin
                for (k = 0; k < 8; k = k + 1) res_lane[k] <= 32'd0;
                state <= ST_COMMIT;
              end
            endcase
          end
        end

        ST_ALU: begin
          if (mul_wait == 2'd0) begin
            mul_wait <= 2'd1;
          end else begin
            mul_wait <= 2'd0;
            for (k = 0; k < 8; k = k + 1) begin
              res_lane[k] <= alu_out[k];
            end
            state <= ST_COMMIT;
          end
        end

        ST_FPU_PIPE: begin
          if (issue_cnt < 4'd8) begin
            fpu_op_r  <= r_op;
            fpu_a_r   <= op_a[issue_cnt[2:0]];
            fpu_b_r   <= op_b[issue_cnt[2:0]];
            fpu_c_r   <= op_c[issue_cnt[2:0]];
            fpu_sat_r <= r_sat;
            issue_cnt <= next_issue_cnt;
          end else if (issue_cnt < 4'd15) begin
            issue_cnt <= next_issue_cnt;
          end
          // atg_su_fpu has 7 register stages: first valid output appears when issue_cnt == 4'd8
          if (issue_cnt >= 4'd8 && cap_cnt < 4'd8) begin
            res_lane[cap_cnt[2:0]] <= fpu_out;
            cap_cnt <= next_cap_cnt;
          end
          if (cap_cnt == 4'd7 && issue_cnt >= 4'd8) begin
            state <= ST_COMMIT;
          end
        end

        ST_RSQ_PIPE: begin
          if (issue_cnt < 4'd8) begin
            issue_cnt <= next_issue_cnt;
          end else if (issue_cnt < 4'd15) begin
            issue_cnt <= next_issue_cnt;
          end
          if (issue_cnt >= 4'd8 && cap_cnt < 4'd8) begin
            res_lane[cap_cnt[2:0]] <= rsqrt_out;
            cap_cnt <= next_cap_cnt;
          end
          if (cap_cnt == 4'd7 && issue_cnt >= 4'd8) begin
            state <= ST_COMMIT;
          end
        end

        ST_RCP_CHECK: begin
          if (sub_step == 3'd0) begin
            sfu_a    <= op_a[lane_idx];
            sub_step <= 3'd1;
          end else begin
            sub_step <= 3'd0;
            if (sfu_is_nan) begin
              res_lane[lane_idx] <= 32'h7FC00000;
              if (lane_idx == 3'd7) state <= ST_COMMIT;
              else lane_idx <= next_lane_idx;
            end else if (sfu_exp == 8'd0) begin
              res_lane[lane_idx] <= {sfu_sign, 8'hFF, 23'd0};
              if (lane_idx == 3'd7) state <= ST_COMMIT;
              else lane_idx <= next_lane_idx;
            end else if (sfu_exp == 8'hFF) begin
              res_lane[lane_idx] <= {sfu_sign, 31'd0};
              if (lane_idx == 3'd7) state <= ST_COMMIT;
              else lane_idx <= next_lane_idx;
            end else if (sfu_frac == 23'd0) begin
              if (rcp_exp_exact >= 9'd255) begin
                res_lane[lane_idx] <= {sfu_sign, 8'hFF, 23'd0};
              end else begin
                res_lane[lane_idx] <= {sfu_sign, rcp_exp_exact[7:0], 23'd0};
              end
              if (lane_idx == 3'd7) state <= ST_COMMIT;
              else lane_idx <= next_lane_idx;
            end else begin
              // m24 = {1'b1, sfu_frac}; dividend = (1<<47) + (m24>>1) = {1'b1, 24'd0, m24[23:1]}
              div_a     <= {1'b1, 24'd0, 1'b1, sfu_frac[22:1]};
              div_b     <= {24'd0, 1'b1, sfu_frac};
              div_start <= 1'b1;
              state     <= ST_RCP_DIV;
            end
          end
        end

        ST_RCP_DIV: begin
          if (div_done) begin
            if (rcp_exp_s[9] || (rcp_exp_s == 10'd0)) begin
              res_lane[lane_idx] <= {sfu_sign, 31'd0};
            end else if (rcp_exp_s >= 10'd255) begin
              res_lane[lane_idx] <= {sfu_sign, 8'hFF, 23'd0};
            end else begin
              res_lane[lane_idx] <= {sfu_sign, rcp_exp_s[7:0], div_q[22:0]};
            end
            if (lane_idx == 3'd7) state <= ST_COMMIT;
            else begin
              lane_idx <= next_lane_idx;
              state    <= ST_RCP_CHECK;
            end
          end
        end

        ST_EXP2_CHECK: begin
          if (sub_step == 3'd0) begin
            sfu_a    <= op_a[lane_idx];
            sub_step <= 3'd1;
          end else begin
            sub_step <= 3'd0;
            if (sfu_is_nan) begin
              res_lane[lane_idx] <= 32'h7FC00000;
              if (lane_idx == 3'd7) state <= ST_COMMIT;
              else lane_idx <= next_lane_idx;
            end else if (sfu_a[31] && (sfu_a[30:0] >= 31'h43000000)) begin
              res_lane[lane_idx] <= 32'h00000000;
              if (lane_idx == 3'd7) state <= ST_COMMIT;
              else lane_idx <= next_lane_idx;
            end else if (!sfu_a[31] && (sfu_a[30:0] >= 31'h43000000)) begin
              res_lane[lane_idx] <= 32'h7F800000;
              if (lane_idx == 3'd7) state <= ST_COMMIT;
              else lane_idx <= next_lane_idx;
            end else begin
              sfu_fl   <= floor_out;
              wait_cnt <= 4'd0;
              sub_step <= 3'd0;
              state    <= ST_EXP2_FPU;
            end
          end
        end

        ST_EXP2_FPU: begin
          // sub_step 0: FCVTWS(sfu_fl) -> sfu_n
          // sub_step 1: FSUB(sfu_a, sfu_fl) -> f_fp
          // sub_step 2: FMUL(f_fp, 0x4B800000) -> f_scaled
          // sub_step 3: FCVTWUS(f_scaled) -> sfu_fq24
          if (wait_cnt == 4'd0) begin
            fpu_sat_r <= 1'b0;
            case (sub_step)
              3'd0: begin fpu_op_r <= ATG_FPU_FCVTWS;  fpu_a_r <= sfu_fl;  fpu_b_r <= 32'd0;         fpu_c_r <= 32'd0; end
              3'd1: begin fpu_op_r <= ATG_FPU_FSUB;    fpu_a_r <= sfu_a;   fpu_b_r <= sfu_fl;        fpu_c_r <= 32'd0; end
              3'd2: begin fpu_op_r <= ATG_FPU_FMUL;    fpu_a_r <= fpu_out; fpu_b_r <= 32'h4B800000;  fpu_c_r <= 32'd0; end
              3'd3: begin fpu_op_r <= ATG_FPU_FCVTWUS; fpu_a_r <= fpu_out; fpu_b_r <= 32'd0;         fpu_c_r <= 32'd0; end
              default: ;
            endcase
            wait_cnt <= 4'd1;
          end else if (wait_cnt < 4'd8) begin
            wait_cnt <= next_wait_cnt;
          end else begin
            wait_cnt <= 4'd0;
            if (sub_step == 3'd0) begin
              sfu_n    <= fpu_out;
              sub_step <= 3'd1;
            end else if (sub_step == 3'd1) begin
              sub_step <= 3'd2;
            end else if (sub_step == 3'd2) begin
              sub_step <= 3'd3;
            end else begin
              sfu_fq24 <= fpu_out[23:0];
              sfu_acc  <= 40'h40_0000_0000;
              iter_idx <= 5'd0;
              sub_step <= 3'd0;
              state    <= ST_EXP2_LOOP;
            end
          end
        end

        ST_EXP2_LOOP: begin
          if (sfu_fq24[bit_pos_23]) begin
            mul_a_r  <= sfu_acc;
            mul_b_r  <= expk_val;
            mul_wait <= 2'd0;
            state    <= ST_EXP2_MUL;
          end else begin
            if (iter_idx == 5'd23) begin
              state <= ST_EXP2_PACK;
            end else begin
              iter_idx <= next_iter_idx;
            end
          end
        end

        ST_EXP2_MUL: begin
          if (mul_wait == 2'd0) begin
            mul_wait <= 2'd1;
          end else if (mul_wait == 2'd1) begin
            mul_wait <= 2'd2;
          end else begin
            sfu_acc  <= mul_p[77:38];
            mul_wait <= 2'd0;
            if (iter_idx == 5'd23) begin
              state <= ST_EXP2_PACK;
            end else begin
              iter_idx <= next_iter_idx;
              state    <= ST_EXP2_LOOP;
            end
          end
        end

        ST_EXP2_PACK: begin
          if (exp2_exp_127[31] || (exp2_exp_127 == 32'd0)) begin
            res_lane[lane_idx] <= 32'h00000000;
          end else if (exp2_exp_127 >= 32'd255) begin
            res_lane[lane_idx] <= 32'h7F800000;
          end else begin
            res_lane[lane_idx] <= {1'b0, exp2_exp_127[7:0], exp2_mant_rounded[22:0]};
          end
          if (lane_idx == 3'd7) state <= ST_COMMIT;
          else begin
            lane_idx <= next_lane_idx;
            state    <= ST_EXP2_CHECK;
          end
        end

        ST_LOG2_CHECK: begin
          if (sub_step == 3'd0) begin
            sfu_a    <= op_a[lane_idx];
            sub_step <= 3'd1;
          end else begin
            sub_step <= 3'd0;
            if (sfu_is_nan) begin
              res_lane[lane_idx] <= 32'h7FC00000;
              if (lane_idx == 3'd7) state <= ST_COMMIT;
              else lane_idx <= next_lane_idx;
            end else if (sfu_exp == 8'd0) begin
              res_lane[lane_idx] <= 32'hFF800000;
              if (lane_idx == 3'd7) state <= ST_COMMIT;
              else lane_idx <= next_lane_idx;
            end else if (sfu_sign) begin
              res_lane[lane_idx] <= 32'h7FC00000;
              if (lane_idx == 3'd7) state <= ST_COMMIT;
              else lane_idx <= next_lane_idx;
            end else if (sfu_exp == 8'hFF) begin
              res_lane[lane_idx] <= 32'h7F800000;
              if (lane_idx == 3'd7) state <= ST_COMMIT;
              else lane_idx <= next_lane_idx;
            end else if (sfu_a == 32'h3F800000) begin
              res_lane[lane_idx] <= 32'h00000000;
              if (lane_idx == 3'd7) state <= ST_COMMIT;
              else lane_idx <= next_lane_idx;
            end else begin
              sfu_n    <= log2_e_s32;
              sfu_m    <= {2'b01, sfu_frac, 5'd0};
              sfu_lacc <= 24'd0;
              iter_idx <= 5'd0;
              state    <= ST_LOG2_LOOP;
            end
          end
        end

        ST_LOG2_LOOP: begin
          mul_a_r  <= {10'd0, sfu_m};
          mul_b_r  <= {10'd0, sfu_m};
          mul_wait <= 2'd0;
          state    <= ST_LOG2_MUL;
        end

        ST_LOG2_MUL: begin
          if (mul_wait == 2'd0) begin
            mul_wait <= 2'd1;
          end else if (mul_wait == 2'd1) begin
            mul_wait <= 2'd2;
          end else begin
            mul_wait <= 2'd0;
            // m_sq = mul_p[57:28] (30 bits)
            if (mul_p[57]) begin
              sfu_m <= {1'b0, mul_p[57:29]};
              sfu_lacc[bit_pos_23] <= 1'b1;
            end else begin
              sfu_m <= mul_p[57:28];
            end
            if (iter_idx == 5'd23) begin
              wait_cnt <= 4'd0;
              sub_step <= 3'd0;
              state    <= ST_LOG2_FPU;
            end else begin
              iter_idx <= next_iter_idx;
              state    <= ST_LOG2_LOOP;
            end
          end
        end

        ST_LOG2_FPU: begin
          // sub_step 0: FCVTSW(sfu_n) -> sfu_e_fp
          // sub_step 1: FCVTSWU({8'd0, sfu_lacc}) -> sfu_log_fp
          // sub_step 2: FMUL(sfu_log_fp, 0x33800000) -> frac_fp
          // sub_step 3: FADD(sfu_e_fp, frac_fp) -> result
          if (wait_cnt == 4'd0) begin
            fpu_sat_r <= 1'b0;
            case (sub_step)
              3'd0: begin fpu_op_r <= ATG_FPU_FCVTSW;  fpu_a_r <= sfu_n;               fpu_b_r <= 32'd0;        fpu_c_r <= 32'd0; end
              3'd1: begin fpu_op_r <= ATG_FPU_FCVTSWU; fpu_a_r <= {8'd0, sfu_lacc};    fpu_b_r <= 32'd0;        fpu_c_r <= 32'd0; end
              3'd2: begin fpu_op_r <= ATG_FPU_FMUL;    fpu_a_r <= sfu_log_fp;          fpu_b_r <= 32'h33800000; fpu_c_r <= 32'd0; end
              3'd3: begin fpu_op_r <= ATG_FPU_FADD;    fpu_a_r <= sfu_e_fp;            fpu_b_r <= fpu_out;      fpu_c_r <= 32'd0; end
              default: ;
            endcase
            wait_cnt <= 4'd1;
          end else if (wait_cnt < 4'd8) begin
            wait_cnt <= next_wait_cnt;
          end else begin
            wait_cnt <= 4'd0;
            if (sub_step == 3'd0) begin
              sfu_e_fp <= fpu_out;
              sub_step <= 3'd1;
            end else if (sub_step == 3'd1) begin
              sfu_log_fp <= fpu_out;
              sub_step   <= 3'd2;
            end else if (sub_step == 3'd2) begin
              sub_step <= 3'd3;
            end else begin
              res_lane[lane_idx] <= fpu_out;
              if (lane_idx == 3'd7) state <= ST_COMMIT;
              else begin
                lane_idx <= next_lane_idx;
                state    <= ST_LOG2_CHECK;
              end
            end
          end
        end

        ST_COMMIT: begin
          for (k = 0; k < 8; k = k + 1) begin
            out_lane_res[k] <= res_lane[k];
            if (r_wrd && (r_rd != 4'd0) && exec_mask[k]) begin
              regs[{r_rd, k[2:0]}] <= res_lane[k];
            end
          end
          out_wmask <= (r_wrd && (r_rd != 4'd0)) ? exec_mask : 8'd0;
          out_rd    <= r_rd;
          pc        <= next_pc;
          out_vld   <= 1'b1;
          state     <= ST_IDLE;
        end

        default: state <= ST_IDLE;
      endcase
    end
  end
endmodule

`default_nettype wire
