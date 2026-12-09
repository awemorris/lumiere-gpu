/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_opd: operand collection.  Takes an issued instruction from
 * atg_su_sb and sends its 32/NPHYS lane groups on the execution bus x_*,
 * one per cycle while the uop's unit is ready.
 *
 * Two stages per group: A addresses the RF (and the constant bank, rq),
 * B selects each operand (GPR 0-62, rq 63, c0-c31 64-95, the specials
 * 96-127 of design §3.2), applies the n/a modifiers for the float units
 * (FPU, XU, PK; PK on both halves) and drives x_*.  i_valid -> first
 * x_valid is 2 cycles; i_ready while stage A is free or ends this cycle.
 * unit_ready 0 holds x_* (the RF output holds while r_en is 0).  The masks
 * come from q_exec/q_killed/q_info of the warp in stage B.  lidx is lidn
 * and lidy/lidz/prim are 0 in v0 (q_info carries no WG_SIZE; 1-D groups).
 * A uop that reads a pair and rs3 (a texture .c or .3 form: rs1, rs1+1, rs2
 * and rs3 = rs1+2, the .3 form with Dref also rs1+3) needs four or five
 * operands: each of its groups goes out twice, the second pass with rs3 as
 * operand 1 (x_a), rs3+1 as operand 3 (x_c) and TEX op bit 7 set on x_uop;
 * x_last is on the second pass of the last group.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_opd #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
	parameter WARP_BASE = 0,	/* The warp operand of slot 0: SU_INDEX x NWARPS, so warp numbers the GPU's resident warps */
	parameter REG_IO = 0	/* 1: RF has registered output q1_pipe/q2_pipe (2-cycle read latency) */
) (
	input wire clk,
	input wire rst_n,
	/* From atg_su_sb */
	input wire i_valid,
	output wire i_ready,
	input wire [WARP_W-1:0] i_warp,
	input wire [15:0] i_pc,
	input wire [UOP_W-1:0] i_uop,
	input wire [SBE_W:0] i_sbe,
	/* Register file (atg_su_rf read port: dual read port) */
	output wire r_en,
	output wire [7:0] r_en_rep,
	output wire [WARP_W-1:0] r_warp,
	output wire [GRP_W-1:0] r_grp,
	output wire [11:0] r_regs,
	input wire [2*NPHYS*32-1:0] r_data,
	/* Constant bank (atg_su_cbank) */
	output wire cr_en,
	output wire [14:0] cr_idx,
	input wire [95:0] cr_data,
	/* Warp state */
	output wire [WARP_W-1:0] a_q_warp,
	output wire [WARP_W*4-1:0] a_q_warp_rep,
	output wire [WARP_W-1:0] q_warp,
	input wire [159:0] q_info,
	input wire [31:0] q_ext,
	input wire [31:0] q_exec,
	input wire [31:0] q_killed,
	/* rq (atg_su_rq) */
	output wire rq_pop,
	input wire [NPHYS*32-1:0] rq_data,
	/* Execution bus (to every unit) */
	output wire x_valid,
	output wire [WARP_W-1:0] x_warp,
	output wire [GRP_W-1:0] x_grp,
	output wire x_last,
	output wire [SBE_W:0] x_sbe,
	output wire [15:0] x_pc,
	output wire [UOP_W-1:0] x_uop,
	output wire [UOP_W-1:0] x_uop_pt,
	output wire [2*UOP_W-1:0] x_uop_rep,
	output wire [NPHYS*32-1:0] x_a,
	output wire [NPHYS*32-1:0] x_b,
	output wire [NPHYS*32-1:0] x_c,
	output wire [2*NPHYS-1:0] x_mask,
	output wire [31:0] x_info,
	input wire [15:0] unit_ready,

	/* VS built-in vtx_idx / inst_idx delivery from VF (stored per warp/lane, never aliased to r60/r61) */
	input wire vl_sys_we,
	input wire vl_sys_sel,
	input wire [WARP_W-1:0] vl_sys_warp,
	input wire [4:0] vl_sys_lane,
	input wire [31:0] vl_sys_data,

	/* Forwarding buses (from ALU, FPU execution pipelines and WB) */
	input wire fwd_alu_ex3_valid,
	input wire [WARP_W-1:0] fwd_alu_ex3_warp,
	input wire [GRP_W-1:0] fwd_alu_ex3_grp,
	input wire [6:0] fwd_alu_ex3_rd,

	input wire fwd_alu_ex4_valid,
	input wire [WARP_W-1:0] fwd_alu_ex4_warp,
	input wire [GRP_W-1:0] fwd_alu_ex4_grp,
	input wire [6:0] fwd_alu_ex4_rd,
	input wire [NPHYS*32-1:0] fwd_alu_ex4_data,
	input wire [NPHYS-1:0] fwd_alu_ex4_lanes,

	input wire fwd_alu_ex5_valid,
	input wire [WARP_W-1:0] fwd_alu_ex5_warp,
	input wire [GRP_W-1:0] fwd_alu_ex5_grp,
	input wire [6:0] fwd_alu_ex5_rd,
	input wire [NPHYS*32-1:0] fwd_alu_ex5_data,
	input wire [NPHYS-1:0] fwd_alu_ex5_lanes,

	input wire fwd_fpu_ex4_valid,
	input wire [WARP_W-1:0] fwd_fpu_ex4_warp,
	input wire [GRP_W-1:0] fwd_fpu_ex4_grp,
	input wire [6:0] fwd_fpu_ex4_rd,
	input wire [NPHYS*32-1:0] fwd_fpu_ex4_data,
	input wire [NPHYS-1:0] fwd_fpu_ex4_lanes,

	input wire fwd_fpu_ex5_valid,
	input wire [WARP_W-1:0] fwd_fpu_ex5_warp,
	input wire [GRP_W-1:0] fwd_fpu_ex5_grp,
	input wire [6:0] fwd_fpu_ex5_rd,
	input wire [NPHYS*32-1:0] fwd_fpu_ex5_data,
	input wire [NPHYS-1:0] fwd_fpu_ex5_lanes,

	input wire fwd_wb_valid,
	input wire [WARP_W-1:0] fwd_wb_warp,
	input wire [GRP_W-1:0] fwd_wb_grp,
	input wire [6:0] fwd_wb_rd,
	input wire [NPHYS*32-1:0] fwd_wb_data,
	input wire [NPHYS-1:0] fwd_wb_lanes,
	output wire x_end_out
);
`include "atg_su_uop.vh"

	localparam DW = NPHYS * 32;
	localparam G = 32 / NPHYS;

	wire rst_p = !rst_n;

	/* Stage A: the instruction whose next group addresses the RF. */
	reg a_act;
	(* keep = "true", equivalent_register_removal = "no" *) reg a_act_b0, a_act_b1, a_act_b2, a_act_b3;
	reg [WARP_W-1:0] a_warp;
	reg [15:0] a_pc;
	reg [UOP_W-1:0] a_uop;
	(* dont_touch = "true" *) reg a_uop_97_w0, a_uop_97_w1, a_uop_97_w2, a_uop_97_ns;
	reg [SBE_W:0] a_sbe;
	reg [GRP_W-1:0] a_grp;
	(* keep = "true", equivalent_register_removal = "no" *) reg [GRP_W-1:0] a_grp_m_r, a_grp_b_r;
	(* dont_touch = "true" *) reg [G-1:0] a_grp_oh_r;
	(* dont_touch = "true", equivalent_register_removal = "no" *) reg [G-1:0] a_grp_oh_ex_r, a_grp_oh_kl_r, a_grp_oh_cv_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] a_grp_base_cl_r, a_grp_base_e0_r, a_grp_base_e1_r;
	(* dont_touch = "true" *) reg [15:0] en_post_opd0, en_post_opd1, en_post_opd2, en_post_opd3, en_post_opd4, en_post_opd5, en_post_opd6, en_post_opd7, en_post_opd8, en_post_opd9, en_post_opd10, en_post_opd11, en_post_opd12, en_post_opd13, en_post_opd14, en_post_opd15, en_post_opd16;
	(* keep = "true", equivalent_register_removal = "no" *) reg a_pair_ctl_r, a_pair_ctl_b_r, a_pair_ctl_c_r, a_pair_ctl_d_r, a_pair_ctl_e_r, a_pair_n3_r, a_pair_n3_b_r, a_pair_n3_cr_r, a_pair_n3_opc0_r, a_pair_n3_opc1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] a_unit_cr_r, a_unit_e0_r, a_unit_e1_r, a_unit_rdy_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] a_mods_cr_r, a_mods_e0_r, a_mods_e1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg a_clr31_1_cr_r, a_inv31_1_cr_r, a_clr15_1_cr_r, a_inv15_1_cr_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg a_clr31_2_cr_r, a_inv31_2_cr_r, a_clr15_2_cr_r, a_inv15_2_cr_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg a_clr31_3_cr_r, a_inv31_3_cr_r, a_clr15_3_cr_r, a_inv15_3_cr_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] a_clr31_1_g_r, a_inv31_1_g_r, a_clr15_1_g_r, a_inv15_1_g_r, a_k31_1_g_r, a_k15_1_g_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] a_clr31_2_g_r, a_inv31_2_g_r, a_clr15_2_g_r, a_inv15_2_g_r, a_k31_2_g_r, a_k15_2_g_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] a_clr31_3_g_r, a_inv31_3_g_r, a_clr15_3_g_r, a_inv15_3_g_r, a_k31_3_g_r, a_k15_3_g_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [23:0] a_kp1_0_g_r, a_kp1_1_g_r, a_kp2_g_r, a_kp3_0_g_r, a_kp3_1_g_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] a_pass_r1_g_r, a_pass_r1_1_r, a_pass_r1_3_r;
	wire [G-1:0] a_grp_oh_next;
	generate
		if (G > 1) begin : g_agoh_n
			assign a_grp_oh_next = {a_grp_oh_r[G-2:0], a_grp_oh_r[G-1]};
		end else begin : g_agoh_1
			assign a_grp_oh_next = 1'b1;
		end
	endgenerate
	reg a_step;	/* 0 = step 0 (reads rs1, rs2), 1 = step 1 (reads rs3) */
	reg a_rmode_pass_r;	/* 1 = extra pass reading Register-mode r_tex/r_samp */
	(* dont_touch = "true" *) reg a_rmode_pass_r_b;
	(* dont_touch = "true" *) reg a_pass_ctl, a_pass_ctl_b;	/* control/FSM pass */
	(* dont_touch = "true" *) reg a_pass_r1_lo, a_pass_r1_hi, a_pass_r1_n3;	/* operand r1/r3 mux pass */
	wire a_pass_r1 = a_pass_r1_lo;
	(* dont_touch = "true" *) reg a_pass_out;	/* output uop/rq_pop pass */
	reg a_wait;	/* 1 = waiting for registered RF output (when REG_IO == 1) */
	(* keep = "true", equivalent_register_removal = "no" *) reg a_wait_b;
	reg a_wait_last;
	(* keep = "true", equivalent_register_removal = "no" *) reg a_wait_last_b, a_wait_last_c, a_wait_last_d, a_wait_last_e;
	(* keep = "true", dont_touch = "true" *) reg [7:0] a_act_pre_r, a_wait_pre_r;
	(* keep = "true", dont_touch = "true" *) reg [3:0] a_act_ren_r, a_wait_ren_r;
	(* keep = "true", dont_touch = "true" *) reg [WARP_W*4-1:0] a_q_warp_rep_r;
	(* dont_touch = "true" *) reg [WARP_W-1:0] a_rf_warp_r;
	(* dont_touch = "true" *) reg [GRP_W-1:0] a_rf_grp_r;
	(* dont_touch = "true" *) reg [5:0] a_rf_r1_r;
	(* dont_touch = "true" *) reg [5:0] a_rf_r2_r;
	reg [4:0] a_cr_r3_r;
	reg [6:0] a_rs1_p1_r, a_rs3_p1_r;
	/* Stage B: the group on x_*. */
	reg b_valid, b_last;
	reg [3:0] b_unit_r;
	reg b_sg_last_r;
	(* dont_touch = "true" *) reg [13:1] b_rdy_oh_r;
	(* dont_touch = "true" *) reg b_valid_last_r;
	reg [WARP_W-1:0] b_warp;
	reg [15:0] b_pc;
	reg [UOP_W-1:0] b_uop;
	(* keep = "true", equivalent_register_removal = "no" *) reg [UOP_W-1:0] b_uop_pt, b_uop_fp, b_uop_ln;
	reg [SBE_W:0] b_sbe;
	reg [GRP_W-1:0] b_grp;
	reg b_pass;
	reg b_step1;
	reg [6:0] b_n1, b_n2, b_n3;
	reg [4:0] b_n1_eq_r, b_n2_eq_r, b_n3_eq_r;
	reg b_is_gpr1, b_is_gpr2, b_is_gpr3;
	reg b_hit_rf_1, b_hit_rf_2, b_hit_rf_3;
	wire [DW-1:0] hold_r1;
	wire [DW-1:0] hold_r2;

	/* Flat 1-hot unit_ready check for REG_IO != 0 */
	wire [13:1] b_not_rdy_vec = b_rdy_oh_r & ~unit_ready[13:1];
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) wire b_adv_fast = !(|b_not_rdy_vec);
`else
	wire b_adv_fast = !(|b_not_rdy_vec);
`endif
	wire b_adv_fast_r, b_adv_fast_x, b_adv_fast_q, b_adv_fast_b;
	wire b_adv_fast_b0, b_adv_fast_b1, b_adv_fast_b2, b_adv_fast_b3;
	wire a_wait_ctl, a_wait_adv, a_act_ctl, a_act_adv, a_step_ctl;
	wire [7:0] a_wait_en_g;
	wire a_wait_en_a, a_wait_en_b, a_wait_en_c, a_wait_en_d, a_wait_en_e, a_step_en_a, a_step_en_b, a_step_en_c, a_step_en_d, a_step_en_e, a_step_en_f, a_step_ctl_b, a_step_ctl_c;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_baf_r  (.I0(b_adv_fast), .O(b_adv_fast_r));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_baf_x  (.I0(b_adv_fast), .O(b_adv_fast_x));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_baf_q  (.I0(b_adv_fast), .O(b_adv_fast_q));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_baf_b  (.I0(b_adv_fast), .O(b_adv_fast_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_baf_b0 (.I0(b_adv_fast), .O(b_adv_fast_b0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_baf_b1 (.I0(b_adv_fast), .O(b_adv_fast_b1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_baf_b2 (.I0(b_adv_fast), .O(b_adv_fast_b2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_baf_b3 (.I0(b_adv_fast), .O(b_adv_fast_b3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_awt_c  (.I0(a_wait_pre_r[7]),  .O(a_wait_ctl));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_awt_a  (.I0(a_wait),           .O(a_wait_adv));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_awt_ea (.I0(a_wait),           .O(a_wait_en_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_awt_eb (.I0(a_wait),           .O(a_wait_en_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_awt_ec (.I0(a_wait),           .O(a_wait_en_c));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_awt_ed (.I0(a_wait),           .O(a_wait_en_d));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_awt_ee (.I0(a_wait),           .O(a_wait_en_e));
	genvar gawg;
	for (gawg = 0; gawg < 8; gawg = gawg + 1) begin : g_awt_g
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_awt_eg (.I0(a_wait), .O(a_wait_en_g[gawg]));
	end
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_aact_c (.I0(a_act_pre_r[7]),   .O(a_act_ctl));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_aact_a (.I0(a_act),            .O(a_act_adv));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_astp_c (.I0(a_step),           .O(a_step_ctl));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_astp_cb(.I0(a_step),           .O(a_step_ctl_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_astp_cc(.I0(a_step),           .O(a_step_ctl_c));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_astp_ea(.I0(a_step),           .O(a_step_en_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_astp_eb(.I0(a_step),           .O(a_step_en_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_astp_ec(.I0(a_step),           .O(a_step_en_c));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_astp_ed(.I0(a_step),           .O(a_step_en_d));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_astp_ee(.I0(a_step),           .O(a_step_en_e));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_astp_ef(.I0(a_step),           .O(a_step_en_f));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign b_adv_fast_r = b_adv_fast;
	assign b_adv_fast_x = b_adv_fast;
	assign b_adv_fast_q = b_adv_fast;
	assign b_adv_fast_b = b_adv_fast;
	assign b_adv_fast_b0 = b_adv_fast;
	assign b_adv_fast_b1 = b_adv_fast;
	assign b_adv_fast_b2 = b_adv_fast;
	assign b_adv_fast_b3 = b_adv_fast;
	assign a_wait_ctl = a_wait_pre_r[7];
	assign a_wait_adv = a_wait;
	assign a_wait_en_a = a_wait; assign a_wait_en_b = a_wait; assign a_wait_en_c = a_wait; assign a_wait_en_d = a_wait; assign a_wait_en_e = a_wait;
	assign a_wait_en_g = {8{a_wait}};
	assign a_act_ctl = a_act_pre_r[7];
	assign a_act_adv = a_act;
	assign a_step_ctl = a_step; assign a_step_ctl_b = a_step; assign a_step_ctl_c = a_step;
	assign a_step_en_a = a_step; assign a_step_en_b = a_step; assign a_step_en_c = a_step; assign a_step_en_d = a_step; assign a_step_en_e = a_step; assign a_step_en_f = a_step;
`else
	assign b_adv_fast_r  = b_adv_fast && en_post_opd10[0];
	assign b_adv_fast_x  = b_adv_fast && en_post_opd10[2];
	assign b_adv_fast_q  = b_adv_fast && en_post_opd10[3];
	assign b_adv_fast_b  = b_adv_fast && en_post_opd10[4];
	assign b_adv_fast_b0 = b_adv_fast && en_post_opd10[5];
	assign b_adv_fast_b1 = b_adv_fast && en_post_opd10[6];
	assign b_adv_fast_b2 = b_adv_fast && en_post_opd13[2];
	assign b_adv_fast_b3 = b_adv_fast && en_post_opd13[3];
	assign a_wait_ctl    = a_wait_pre_r[7];
	assign a_wait_adv    = a_wait;
	assign a_wait_en_a   = a_wait; assign a_wait_en_b = a_wait; assign a_wait_en_c = a_wait; assign a_wait_en_d = a_wait; assign a_wait_en_e = a_wait;
	assign a_wait_en_g   = {8{a_wait}};
	assign a_act_ctl     = a_act_pre_r[7];
	assign a_act_adv     = a_act;
	assign a_step_ctl    = a_step; assign a_step_ctl_b = a_step; assign a_step_ctl_c = a_step;
	assign a_step_en_a   = a_step; assign a_step_en_b = a_step; assign a_step_en_c = a_step; assign a_step_en_d = a_step; assign a_step_en_e = a_step; assign a_step_en_f = a_step;
`endif
	wire a_lid_gate;
	wire r_en_fast   = a_act_ctl && !a_wait_ctl && b_adv_fast_r && a_lid_gate;
	wire cr_en_fast  = a_act_ctl && !a_wait_ctl && !a_step_ctl && b_adv_fast && a_lid_gate;
	wire rq_pop_fast = a_act_ctl && !a_wait_ctl && a_uop[ATG_UOP_RQS] && !a_pass_out && !a_step_ctl_b && b_adv_fast_q && a_lid_gate;
	wire x_end_fast  = b_valid_last_r && b_adv_fast_x;

	wire [3:0] b_unit = b_uop[ATG_UOP_UNIT +: 4];
	wire b_rdy = (REG_IO != 0) ? b_adv_fast_b : unit_ready[b_unit];
	wire b_adv = (REG_IO != 0) ? b_adv_fast_b : (!b_valid || b_rdy);
	wire b_adv_1 = (REG_IO != 0) ? b_adv_fast_b0 : (!b_valid || b_rdy);
	wire b_adv_2 = (REG_IO != 0) ? b_adv_fast_b1 : (!b_valid || b_rdy);
	wire b_adv_3 = (REG_IO != 0) ? b_adv_fast_b2 : (!b_valid || b_rdy);
	wire b_adv_4 = (REG_IO != 0) ? b_adv_fast_b3 : (!b_valid || b_rdy);
	assign x_end_out = (REG_IO != 0) ? x_end_fast : (b_valid && b_last && b_rdy);
	wire a_adv = a_act_adv && ((REG_IO != 0) ? a_wait_adv : b_adv);
	wire a_adv_1, a_adv_2, a_adv_3, a_adv_3a, a_adv_3b, a_adv_3c;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_aadv1 (.I0(a_adv), .O(a_adv_1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_aadv2 (.I0(a_adv), .O(a_adv_2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_aadv3 (.I0(a_adv), .O(a_adv_3));
	assign a_adv_3a = a_adv_3;
	assign a_adv_3b = a_adv_3;
	assign a_adv_3c = a_adv_3;
`elsif SYNTH_KINTEX_ULTRASCALE
	assign a_adv_1 = a_adv;
	assign a_adv_2 = a_adv;
	assign a_adv_3 = a_adv;
	assign a_adv_3a = a_adv;
	assign a_adv_3b = a_adv;
	assign a_adv_3c = a_adv;
`else
	assign a_adv_1  = a_adv && en_post_opd10[7];
	assign a_adv_2  = a_adv && en_post_opd10[8];
	assign a_adv_3  = a_adv && en_post_opd10[9];
	assign a_adv_3a = a_adv && en_post_opd10[9];
	assign a_adv_3b = a_adv && en_post_opd10[10];
	assign a_adv_3c = a_adv && en_post_opd13[4];
`endif
	wire a_tex_rmode = (a_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_TEX) && a_uop[ATG_UOP_SUB + 4] && (a_uop[ATG_UOP_OP +: 2] != 2'd3);
	wire a_texsz_rmode = (a_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_TEX) && a_uop[ATG_UOP_SUB + 4] && (a_uop[ATG_UOP_OP +: 2] == 2'd3);
	wire a_sd64_op = (a_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_LSU) && (a_uop[ATG_UOP_OP +: 8] == ATG_LSU_SD64);
	wire a_sd64_s0 = a_sd64_op && !a_pair_ctl_r;
	wire a_sd64_a64 = a_sd64_op && a_pair_ctl_r;
	wire a_extra_pass = a_tex_rmode || a_sd64_a64;
	wire a_wide = a_pair_ctl_b_r && a_uop_97_w0;
	wire a_wide_b = a_pair_ctl_d_r && a_uop_97_w1;
	wire a_wide_c = a_pair_ctl_e_r && a_uop_97_w2;
	wire a_needs_step1 = !a_rmode_pass_r && (a_uop_97_ns || a_pair_ctl_c_r || a_sd64_s0);
	wire a_needs_step1_ctl, a_needs_step1_urf1, a_needs_step1_urf2, a_needs_step1_seq;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ans1c  (.I0(a_needs_step1), .O(a_needs_step1_ctl));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ans1u1 (.I0(a_needs_step1), .O(a_needs_step1_urf1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ans1u2 (.I0(a_needs_step1), .O(a_needs_step1_urf2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ans1sq (.I0(a_needs_step1), .O(a_needs_step1_seq));
`else
	assign a_needs_step1_ctl  = a_needs_step1;
	assign a_needs_step1_urf1 = a_needs_step1;
	assign a_needs_step1_urf2 = a_needs_step1;
	assign a_needs_step1_seq  = a_needs_step1;
`endif
	wire a_step_done = !a_needs_step1_ctl || a_step_ctl;
	wire a_step_done_lst, a_step_done_stg;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_astpdl (.I0(a_step_done), .O(a_step_done_lst));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_astpds (.I0(a_step_done), .O(a_step_done_stg));
`else
	assign a_step_done_lst = a_step_done;
	assign a_step_done_stg = a_step_done;
`endif
	wire a_pass_done = (!a_wide || a_pass_ctl) && (!a_extra_pass || a_rmode_pass_r) && a_step_done_lst;
	wire a_last = ({{(32-GRP_W){1'b0}}, a_grp_b_r} == G - 1) && a_pass_done;
	wire a_last_0, a_last_1;
	wire a_last_ex, a_last_kl, a_last_e, a_last_e1, a_last_e2, a_last_b, a_last_we, a_last_rf2;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alst_0   (.I0(a_last),   .O(a_last_0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alst_1   (.I0(a_last),   .O(a_last_1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alst_ex  (.I0(a_last_0), .O(a_last_ex));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alst_kl  (.I0(a_last_0), .O(a_last_kl));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alst_e   (.I0(a_last_0), .O(a_last_e));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alst_e1  (.I0(a_last_0), .O(a_last_e1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alst_e2  (.I0(a_last_1), .O(a_last_e2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alst_b   (.I0(a_last_1), .O(a_last_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alst_we  (.I0(a_last_1), .O(a_last_we));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alst_rf2 (.I0(a_last_1), .O(a_last_rf2));
`else
	assign a_last_0   = a_last;
	assign a_last_1   = a_last;
	assign a_last_ex  = a_last && en_post_opd9[2];
	assign a_last_kl  = a_last && en_post_opd9[3];
	assign a_last_e   = a_last && en_post_opd9[4];
	assign a_last_e1  = a_last && en_post_opd12[14];
	assign a_last_e2  = a_last && en_post_opd12[15];
	assign a_last_b   = a_last && en_post_opd9[5];
	assign a_last_we  = a_last && en_post_opd9[6];
	assign a_last_rf2 = a_last && en_post_opd13[13];
`endif
	assign i_ready = !a_act_adv || ((REG_IO != 0) ? a_wait_last : (a_adv && a_last));

	/* Operand numbers; operand 3 is rs1+1 for the PAIR instructions;
	 * operands 1 and 3 are rs3 and rs3+1 on a second pass. */
	wire [6:0] a_r1 = {a_pass_r1_hi ? a_uop[ATG_UOP_RS3 + 3 +: 4] : a_uop[ATG_UOP_RS1 + 3 +: 4],
	                   a_pass_r1_lo ? a_uop[ATG_UOP_RS3 +: 3]     : a_uop[ATG_UOP_RS1 +: 3]};
	wire [6:0] a_n1 = a_r1;
	wire [6:0] a_n2 = a_uop[ATG_UOP_RS2 +: 7];
	wire [6:0] a_n2_b;
	wire [5:0] a_n2_m;
`ifdef SYNTH_KINTEX7
	genvar gn2b;
	for (gn2b = 0; gn2b < 7; gn2b = gn2b + 1) begin : g_n2b
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n2b (.I0(a_n2[gn2b]), .O(a_n2_b[gn2b]));
		if (gn2b < 6) begin : g_n2m
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n2m (.I0(a_n2[gn2b]), .O(a_n2_m[gn2b]));
		end
	end
`else
	assign a_n2_b = a_n2;
	assign a_n2_m = a_n2[5:0];
`endif
	wire [6:0] i_rs1_p1, i_rs3_p1, a_rs2_p1;
	wire [GRP_W-1:0] a_grp_next;
	wire ir1_co_unused, ir2_co_unused, ir3_co_unused, ag_co_unused;
	wire [3:0] i_unit_b, i_unit_c, i_unit_d;
	wire [1:0] i_rs1_b;
	wire i_pair_b, i_pair_a, i_pair_c, i_pair_d;
	wire [6:0] i_rs1_kp, i_rs3_kp;
`ifdef SYNTH_KINTEX7
	genvar giub;
	generate
		for (giub = 0; giub < 4; giub = giub + 1) begin : g_iu_b
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_iunb (.I0(i_uop[ATG_UOP_UNIT + giub]), .O(i_unit_b[giub]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_iunc (.I0(i_uop[ATG_UOP_UNIT + giub]), .O(i_unit_c[giub]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_iund (.I0(i_uop[ATG_UOP_UNIT + giub]), .O(i_unit_d[giub]));
		end
		for (giub = 0; giub < 2; giub = giub + 1) begin : g_ir1_b
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ir1b (.I0(i_uop[ATG_UOP_RS1 + giub]), .O(i_rs1_b[giub]));
		end
		for (giub = 0; giub < 7; giub = giub + 1) begin : g_ikp_b
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ir1kp (.I0(i_uop[ATG_UOP_RS1 + giub]), .O(i_rs1_kp[giub]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ir3kp (.I0(i_uop[ATG_UOP_RS3 + giub]), .O(i_rs3_kp[giub]));
		end
	endgenerate
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_iprb (.I0(i_uop[ATG_UOP_PAIR]), .O(i_pair_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ipra (.I0(i_uop[ATG_UOP_PAIR]), .O(i_pair_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_iprc (.I0(i_uop[ATG_UOP_PAIR]), .O(i_pair_c));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_iprd (.I0(i_uop[ATG_UOP_PAIR]), .O(i_pair_d));
`else
	assign i_unit_b = i_uop[ATG_UOP_UNIT +: 4];
	assign i_unit_c = i_uop[ATG_UOP_UNIT +: 4];
	assign i_unit_d = i_uop[ATG_UOP_UNIT +: 4];
	assign i_rs1_b  = i_uop[ATG_UOP_RS1 +: 2];
	assign i_rs1_kp = i_uop[ATG_UOP_RS1 +: 7];
	assign i_rs3_kp = i_uop[ATG_UOP_RS3 +: 7];
	assign i_pair_b = i_uop[ATG_UOP_PAIR];
	assign i_pair_a = i_uop[ATG_UOP_PAIR];
	assign i_pair_c = i_uop[ATG_UOP_PAIR];
	assign i_pair_d = i_uop[ATG_UOP_PAIR];
`endif
	wire a_n2_0_rs2p;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n2rs2p (.I0(a_n2[0]), .O(a_n2_0_rs2p));
`else
	assign a_n2_0_rs2p = a_n2[0];
`endif
	am_add #(.W(7)) u_i_rs1p (.a({i_uop[ATG_UOP_RS1 + 2 +: 5], i_rs1_b}), .b(7'd0), .ci(1'b1), .s(i_rs1_p1), .co(ir1_co_unused));
	am_add #(.W(7)) u_a_rs2p (.a({a_uop[ATG_UOP_RS2 + 1 +: 6], a_n2_0_rs2p}), .b(7'd0), .ci(1'b1), .s(a_rs2_p1), .co(ir2_co_unused));
	am_add #(.W(7)) u_i_rs3p (.a(i_uop[ATG_UOP_RS3 +: 7]), .b(7'd0), .ci(1'b1), .s(i_rs3_p1), .co(ir3_co_unused));
	am_add #(.W(GRP_W)) u_a_grp (.a(a_grp), .b({GRP_W{1'b0}}), .ci(1'b1), .s(a_grp_next),
		.co(ag_co_unused));
	wire [6:0] a_n3 = a_sd64_s0 ? a_rs2_p1 : (a_pair_n3_b_r ? (a_pass_r1_n3 ? a_rs3_p1_r : a_rs1_p1_r) : a_uop[ATG_UOP_RS3 +: 7]);
	wire [4:0] a_n3_opc_lo = a_pair_n3_opc0_r ? (a_pass_r1_n3 ? a_rs3_p1_r[4:0] : a_rs1_p1_r[4:0]) : a_uop[ATG_UOP_RS3 +: 5];
	wire [4:0] a_n3_opc_hi = a_pair_n3_opc1_r ? (a_pass_r1_n3 ? a_rs3_p1_r[4:0] : a_rs1_p1_r[4:0]) : a_uop[ATG_UOP_RS3 +: 5];
	wire [5:0] a_n3_rf = a_sd64_s0 ? a_rs2_p1[5:0] : (a_pair_n3_r ? (a_pass_r1_n3 ? a_rs3_p1_r[5:0] : a_rs1_p1_r[5:0]) : a_uop[ATG_UOP_RS3 +: 6]);

	wire [6:0] a_rf_r1 = a_rmode_pass_r ? (a_sd64_a64 ? a_rs2_p1 : {1'b0, a_uop[ATG_UOP_TEX_HI +: 2], a_uop[ATG_UOP_SUB +: 4]}) : (a_step_ctl ? a_n3 : a_r1);
	wire [6:0] a_rf_r2 = a_rmode_pass_r ? (a_sd64_a64 ? 7'd0 : {1'b0, a_uop[ATG_UOP_SAMP_SLOT +: 6]}) : (a_texsz_rmode ? {1'b0, a_uop[ATG_UOP_TEX_HI +: 2], a_uop[ATG_UOP_SUB +: 4]} : (a_step_ctl_c ? 7'd0 : a_n2_b));

	assign r_en = (REG_IO != 0) ? r_en_fast : (a_act && b_adv);
	genvar grn;
	generate
		for (grn = 0; grn < 8; grn = grn + 1) begin : g_ren_rep
			wire ren_g4_s = a_act_ren_r[grn % 4] && !a_wait_ren_r[grn % 4];
			assign r_en_rep[grn] = (REG_IO != 0) ? (ren_g4_s && b_adv_fast_r) : r_en;
		end
	endgenerate
	assign r_warp = a_rf_warp_r;
	assign r_grp = a_rf_grp_r;
	assign r_regs = {a_rf_r2_r, a_rf_r1_r};
	assign cr_en = (REG_IO != 0) ? cr_en_fast : (a_act && b_adv && (!a_needs_step1 || !a_step));
	wire [4:0] a_n1_cr, a_n2_cr, a_n3_cr;
	wire [4:0] a_n1_opc_0, a_n1_opc_0h, a_n1_opc_1, a_n1_opc_1_h, a_n1_opc_2, a_n1_opc_3;
	wire [4:0] a_n2_opc_0, a_n2_opc_0h, a_n2_opc_1, a_n2_opc_1_h, a_n2_opc_2, a_n2_opc_3;
	wire [4:0] a_n3_opc_0, a_n3_opc_0h, a_n3_opc_1, a_n3_opc_1_h, a_n3_opc_2, a_n3_opc_3;

	assign a_n1_cr    = (REG_IO != 0) ? a_rf_r1_r[4:0] : a_n1[4:0];
	assign a_n2_cr    = (REG_IO != 0) ? a_rf_r2_r[4:0] : a_n2[4:0];
	assign a_n3_cr    = (REG_IO != 0) ? a_cr_r3_r      : a_n3[4:0];
`ifdef SYNTH_KINTEX7
	genvar gopc;
	generate
		for (gopc = 0; gopc < 5; gopc = gopc + 1) begin : g_an_opc
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n1o0  (.I0(a_n1[gopc]), .O(a_n1_opc_0[gopc]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n1o0h (.I0(a_n1[gopc]), .O(a_n1_opc_0h[gopc]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n1o1  (.I0(a_n1[gopc]), .O(a_n1_opc_1[gopc]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n1o1h (.I0(a_n1[gopc]), .O(a_n1_opc_1_h[gopc]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n1o2  (.I0(a_n1[gopc]), .O(a_n1_opc_2[gopc]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n1o3  (.I0(a_n1[gopc]), .O(a_n1_opc_3[gopc]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n2o0  (.I0(a_n2[gopc]), .O(a_n2_opc_0[gopc]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n2o0h (.I0(a_n2[gopc]), .O(a_n2_opc_0h[gopc]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n2o1  (.I0(a_n2[gopc]), .O(a_n2_opc_1[gopc]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n2o1h (.I0(a_n2[gopc]), .O(a_n2_opc_1_h[gopc]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n2o2  (.I0(a_n2[gopc]), .O(a_n2_opc_2[gopc]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n2o3  (.I0(a_n2[gopc]), .O(a_n2_opc_3[gopc]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n3o0  (.I0(a_n3[gopc]), .O(a_n3_opc_0[gopc]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n3o0h (.I0(a_n3[gopc]), .O(a_n3_opc_0h[gopc]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n3o1  (.I0(a_n3[gopc]), .O(a_n3_opc_1[gopc]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n3o1h (.I0(a_n3[gopc]), .O(a_n3_opc_1_h[gopc]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n3o2  (.I0(a_n3[gopc]), .O(a_n3_opc_2[gopc]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_n3o3  (.I0(a_n3[gopc]), .O(a_n3_opc_3[gopc]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar gopc;
	generate
		for (gopc = 0; gopc < 5; gopc = gopc + 1) begin : g_an_opc
			assign a_n1_opc_0[gopc] = a_n1[gopc];
			assign a_n1_opc_0h[gopc] = a_n1[gopc];
			assign a_n1_opc_1[gopc] = a_n1[gopc];
			assign a_n1_opc_1_h[gopc] = a_n1[gopc];
			assign a_n1_opc_2[gopc] = a_n1[gopc];
			assign a_n1_opc_3[gopc] = a_n1[gopc];
			assign a_n2_opc_0[gopc] = a_n2[gopc];
			assign a_n2_opc_0h[gopc] = a_n2[gopc];
			assign a_n2_opc_1[gopc] = a_n2[gopc];
			assign a_n2_opc_1_h[gopc] = a_n2[gopc];
			assign a_n2_opc_2[gopc] = a_n2[gopc];
			assign a_n2_opc_3[gopc] = a_n2[gopc];
			assign a_n3_opc_0[gopc] = a_n3[gopc];
			assign a_n3_opc_0h[gopc] = a_n3[gopc];
			assign a_n3_opc_1[gopc] = a_n3[gopc];
			assign a_n3_opc_1_h[gopc] = a_n3[gopc];
			assign a_n3_opc_2[gopc] = a_n3[gopc];
			assign a_n3_opc_3[gopc] = a_n3[gopc];
		end
	endgenerate
`else
	assign a_n1_opc_0  = a_n1[4:0];
	assign a_n1_opc_0h = a_n1[4:0] & {5{en_post_opd16[5]}};
	assign a_n1_opc_1  = a_n1[4:0] & {5{en_post_opd16[6]}};
	assign a_n1_opc_1_h = a_n1[4:0] & {5{en_post_opd16[6]}};
	assign a_n1_opc_2  = a_n1[4:0] & {5{en_post_opd14[13]}};
	assign a_n1_opc_3  = a_n1[4:0] & {5{en_post_opd14[14]}};
	assign a_n2_opc_0  = a_n2[4:0];
	assign a_n2_opc_0h = a_n2[4:0] & {5{en_post_opd16[7]}};
	assign a_n2_opc_1  = a_n2[4:0] & {5{en_post_opd16[8]}};
	assign a_n2_opc_1_h = a_n2[4:0] & {5{en_post_opd16[8]}};
	assign a_n2_opc_2  = a_n2[4:0] & {5{en_post_opd14[15]}};
	assign a_n2_opc_3  = a_n2[4:0] & {5{en_post_opd15[0]}};
	assign a_n3_opc_0  = a_n3_opc_lo;
	assign a_n3_opc_0h = a_n3_opc_lo & {5{en_post_opd16[9]}};
	assign a_n3_opc_1  = a_n3_opc_lo & {5{en_post_opd16[10]}};
	assign a_n3_opc_1_h = a_n3_opc_lo & {5{en_post_opd16[10]}};
	assign a_n3_opc_2  = a_n3_opc_hi & {5{en_post_opd15[1]}};
	assign a_n3_opc_3  = a_n3_opc_hi & {5{en_post_opd15[2]}};
`endif

	assign cr_idx = {a_n3_cr, a_n2_cr, a_n1_cr};
	assign rq_pop = (REG_IO != 0) ? (rq_pop_fast && !a_rmode_pass_r) : (a_act && b_adv && a_uop[ATG_UOP_RQS] && !a_pass_out && !a_rmode_pass_r && (!a_needs_step1 || !a_step));

	wire [5:0] fwd_wb_valid_b;
`ifdef SYNTH_KINTEX7
	genvar gfwb;
	for (gfwb = 0; gfwb < 6; gfwb = gfwb + 1) begin : g_fwb_b
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fwvb (.I0(fwd_wb_valid), .O(fwd_wb_valid_b[gfwb]));
	end
`else
	assign fwd_wb_valid_b = {6{fwd_wb_valid}};
`endif
	wire a_match_wb_1 = fwd_wb_valid_b[0] && (a_n1 < 7'd63) && (fwd_wb_rd < 7'd63) &&
	                    (fwd_wb_warp == a_warp) && (fwd_wb_grp == a_grp_m_r) && (fwd_wb_rd[5:0] == a_n1[5:0]);
	wire a_match_wb_2 = fwd_wb_valid_b[1] && !a_n2_b[6] && !(&a_n2_m) && (fwd_wb_rd < 7'd63) &&
	                    (fwd_wb_warp == a_warp) && (fwd_wb_grp == a_grp_m_r) && (fwd_wb_rd[5:0] == a_n2_m);
	wire a_match_wb_3 = fwd_wb_valid_b[2] && (a_n3 < 7'd63) && (fwd_wb_rd < 7'd63) &&
	                    (fwd_wb_warp == a_warp) && (fwd_wb_grp == a_grp_m_r) && (fwd_wb_rd[5:0] == a_n3[5:0]);

	wire a_match_alu_ex4_1 = fwd_alu_ex3_valid && (a_n1 < 7'd63) && (fwd_alu_ex3_rd < 7'd63) &&
	                         (fwd_alu_ex3_warp == a_warp) && (fwd_alu_ex3_grp == a_grp_m_r) && (fwd_alu_ex3_rd[5:0] == a_n1[5:0]);
	wire a_match_alu_ex4_2 = fwd_alu_ex3_valid && !a_n2_b[6] && !(&a_n2_m) && (fwd_alu_ex3_rd < 7'd63) &&
	                         (fwd_alu_ex3_warp == a_warp) && (fwd_alu_ex3_grp == a_grp_m_r) && (fwd_alu_ex3_rd[5:0] == a_n2_m);
	wire a_match_alu_ex4_3 = fwd_alu_ex3_valid && (a_n3 < 7'd63) && (fwd_alu_ex3_rd < 7'd63) &&
	                         (fwd_alu_ex3_warp == a_warp) && (fwd_alu_ex3_grp == a_grp_m_r) && (fwd_alu_ex3_rd[5:0] == a_n3[5:0]);

	wire a_match_alu_ex5_1 = fwd_alu_ex4_valid && (a_n1 < 7'd63) && (fwd_alu_ex4_rd < 7'd63) &&
	                         (fwd_alu_ex4_warp == a_warp) && (fwd_alu_ex4_grp == a_grp_m_r) && (fwd_alu_ex4_rd[5:0] == a_n1[5:0]);
	wire a_match_alu_ex5_2 = fwd_alu_ex4_valid && !a_n2_b[6] && !(&a_n2_m) && (fwd_alu_ex4_rd < 7'd63) &&
	                         (fwd_alu_ex4_warp == a_warp) && (fwd_alu_ex4_grp == a_grp_m_r) && (fwd_alu_ex4_rd[5:0] == a_n2_m);
	wire a_match_alu_ex5_3 = fwd_alu_ex4_valid && (a_n3 < 7'd63) && (fwd_alu_ex4_rd < 7'd63) &&
	                         (fwd_alu_ex4_warp == a_warp) && (fwd_alu_ex4_grp == a_grp_m_r) && (fwd_alu_ex4_rd[5:0] == a_n3[5:0]);

	reg b_hit_alu_ex4_1, b_hit_alu_ex4_2, b_hit_alu_ex4_3;
	reg b_hit_alu_ex5_1, b_hit_alu_ex5_2, b_hit_alu_ex5_3;
	reg [159:0] b_q_info;
	reg [31:0] b_q_ext;

	/* Stage A precomputation registers for REG_IO != 0 */
	(* dont_touch = "true" *) reg [2:0] a_k1_r, a_k2_r, a_k3_r;
	reg [31:0] a_cval1_r, a_cval2_r, a_cval3_r;
	wire [DW-1:0] a_cl_r, a_lidx_r, a_lidy_r, a_lidz_r;

	function [9:0] sub9_fn;
		input [8:0] a;
		input [8:0] b;
		reg [8:0] d;
		reg bw;
		integer si;
		begin
			bw = 1'b0;
			for (si = 0; si < 9; si = si + 1) begin
				d[si] = a[si] ^ b[si] ^ bw;
				bw = (~a[si] & b[si]) | ((~(a[si] ^ b[si])) & bw);
			end
			sub9_fn = {bw, d};
		end
	endfunction

	function [15:0] divmod8_fn;
		input [7:0] n;
		input [7:0] d;
		reg [7:0] q, r;
		reg [9:0] sub_res;
		integer di;
		begin
			if (d == 8'd0) begin
				divmod8_fn = {8'd0, n};
			end else if (d == 8'd1) begin
				divmod8_fn = {n, 8'd0};
			end else begin
				q = 8'd0;
				r = 8'd0;
				for (di = 7; di >= 0; di = di - 1) begin
					sub_res = sub9_fn({r, n[di]}, {1'b0, d});
					if (!sub_res[9]) begin
						r = sub_res[7:0];
						q[di] = 1'b1;
					end else begin
						r = {r[6:0], n[di]};
						q[di] = 1'b0;
					end
				end
				divmod8_fn = {q, r};
			end
		end
	endfunction
	reg [NPHYS-1:0] a_cov_g_r;
	reg [31:0] a_info_r;

	/* Buffered q_info[ATG_WI_FRONT] (6 copies, <= 17 loads each) */
	(* dont_touch = "true" *) wire qi_front_1a = q_info[ATG_WI_FRONT];
	(* dont_touch = "true" *) wire qi_front_1b = q_info[ATG_WI_FRONT];
	(* dont_touch = "true" *) wire qi_front_2a = q_info[ATG_WI_FRONT];
	(* dont_touch = "true" *) wire qi_front_2b = q_info[ATG_WI_FRONT];
	(* dont_touch = "true" *) wire qi_front_3a = q_info[ATG_WI_FRONT];
	(* dont_touch = "true" *) wire qi_front_3b = q_info[ATG_WI_FRONT];
	wire [1:0] q_kind_in_a, q_kind_in_b;
	wire [1:0] q_kind_b0, q_kind_b1, q_kind_b2, q_kind_b3;
`ifdef SYNTH_KINTEX7
	genvar gqk;
	generate
		for (gqk = 0; gqk < 2; gqk = gqk + 1) begin : g_qkind_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qkia (.I0(q_info[ATG_WI_KIND + gqk]), .O(q_kind_in_a[gqk]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qkib (.I0(q_info[ATG_WI_KIND + gqk]), .O(q_kind_in_b[gqk]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qkb0 (.I0(q_kind_in_a[gqk]), .O(q_kind_b0[gqk]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qkb1 (.I0(q_kind_in_a[gqk]), .O(q_kind_b1[gqk]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qkb2 (.I0(q_kind_in_a[gqk]), .O(q_kind_b2[gqk]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qkb3 (.I0(q_kind_in_a[gqk]), .O(q_kind_b3[gqk]));
		end
	endgenerate
`else
	assign q_kind_in_a = q_info[ATG_WI_KIND +: 2];
	assign q_kind_in_b = q_info[ATG_WI_KIND +: 2];
	assign q_kind_b0 = q_kind_in_a;
	assign q_kind_b1 = q_kind_in_a;
	assign q_kind_b2 = q_kind_in_a;
	assign q_kind_b3 = q_kind_in_a;
`endif

	/* Per-slice replicated enables for Stage A precomputation, Stage A->B, and Stage A load */
	wire [7:0] a_pre_k_en;
	wire a_pre_cl_en0 = (REG_IO != 0) && a_act_pre_r[0] && !a_wait_pre_r[0];
	wire a_pre_cl_en1 = (REG_IO != 0) && a_act_pre_r[1] && !a_wait_pre_r[1];
	assign a_pre_k_en[0] = (REG_IO != 0) && a_act_pre_r[2] && !a_wait_pre_r[2] && en_post_opd11[13];
	assign a_pre_k_en[1] = (REG_IO != 0) && a_act_pre_r[2] && !a_wait_pre_r[2] && en_post_opd11[14];
	assign a_pre_k_en[2] = (REG_IO != 0) && a_act_pre_r[3] && !a_wait_pre_r[3] && en_post_opd11[15];
	assign a_pre_k_en[3] = (REG_IO != 0) && a_act_pre_r[3] && !a_wait_pre_r[3] && en_post_opd14[0];
	assign a_pre_k_en[4] = (REG_IO != 0) && a_act_pre_r[4] && !a_wait_pre_r[4] && en_post_opd16[0];
	assign a_pre_k_en[5] = (REG_IO != 0) && a_act_pre_r[4] && !a_wait_pre_r[4] && en_post_opd16[1];
	assign a_pre_k_en[6] = (REG_IO != 0) && a_act_pre_r[5] && !a_wait_pre_r[5] && en_post_opd16[2];
	assign a_pre_k_en[7] = (REG_IO != 0) && a_act_pre_r[5] && !a_wait_pre_r[5] && en_post_opd16[3];
	wire a_pre_we_0  = (REG_IO != 0) && a_act_pre_r[6] && !a_wait_pre_r[6] && en_post_opd15[3];
	wire a_pre_we_1  = (REG_IO != 0) && a_act_pre_r[0] && !a_wait_pre_r[0] && en_post_opd15[4];
	wire a_pre_we_2  = (REG_IO != 0) && a_act_pre_r[1] && !a_wait_pre_r[1] && en_post_opd15[5];
	wire a_pre_we_3  = (REG_IO != 0) && a_act_pre_r[2] && !a_wait_pre_r[2] && en_post_opd15[6];
	wire a_pre_we_4  = (REG_IO != 0) && a_act_pre_r[3] && !a_wait_pre_r[3] && en_post_opd15[7];
	wire a_pre_we_5  = (REG_IO != 0) && a_act_pre_r[4] && !a_wait_pre_r[4] && en_post_opd15[8];
	wire a_pre_we_6  = (REG_IO != 0) && a_act_pre_r[5] && !a_wait_pre_r[5];
	wire a_pre_we_7a = (REG_IO != 0) && a_act_pre_r[6] && !a_wait_pre_r[6] && en_post_opd15[9];
	wire a_pre_we_7b = (REG_IO != 0) && a_act_pre_r[0] && !a_wait_pre_r[0] && en_post_opd15[10];
	wire a_pre_we_7c = (REG_IO != 0) && a_act_pre_r[1] && !a_wait_pre_r[1] && en_post_opd15[11];

	wire a_act_en  = a_act;
	wire a_wait_en = a_wait_en_a;
	wire a_step_en = a_step_en_a;
	(* keep = "true" *) wire [NPHYS-1:0] a_stgb_en_g;
	wire [NPHYS-1:0] a_hold_en_g;
	genvar geg;
	generate
		for (geg = 0; geg < NPHYS; geg = geg + 1) begin : g_en_grp
			assign a_stgb_en_g[geg] = ((REG_IO != 0) ? (a_act_en && ((geg < 4) ? a_wait_en_b : a_wait_en_c) && a_step_done) : (b_adv && a_act_en && a_step_done)) && en_post_opd5[geg % 8];
			assign a_hold_en_g[geg] = (((geg < 2) ? a_step_en_b : (geg < 4) ? a_step_en_c : (geg < 6) ? a_step_en_d : a_step_en_e) && !a_wait_en_g[geg % 8]) && en_post_opd5[8 + (geg % 8)];
		end
	endgenerate

	(* keep = "true" *) wire a_stgb_ctl_base = (REG_IO != 0) ? (a_act_en && a_wait_en && a_step_done_stg) : (b_adv && a_act_en && a_step_done_stg);
	wire a_stgb_ctl_0, a_stgb_ctl_1, a_stgb_ctl_2, a_stgb_ctl_3;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT2 #(.INIT(4'h8)) u_stgbc0 (.I0(a_stgb_ctl_base), .I1(en_post_opd12[0]), .O(a_stgb_ctl_0));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'h8)) u_stgbc1 (.I0(a_stgb_ctl_base), .I1(en_post_opd12[1]), .O(a_stgb_ctl_1));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'h8)) u_stgbc2 (.I0(a_stgb_ctl_base), .I1(en_post_opd12[2]), .O(a_stgb_ctl_2));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'h8)) u_stgbc3 (.I0(a_stgb_ctl_base), .I1(en_post_opd12[3]), .O(a_stgb_ctl_3));
`else
	assign a_stgb_ctl_0 = a_stgb_ctl_base && en_post_opd12[0];
	assign a_stgb_ctl_1 = a_stgb_ctl_base && en_post_opd12[1];
	assign a_stgb_ctl_2 = a_stgb_ctl_base && en_post_opd12[2];
	assign a_stgb_ctl_3 = a_stgb_ctl_base && en_post_opd12[3];
`endif
	wire b_ctl_we_0, b_ctl_we_1, b_ctl_we_2, b_ctl_we_3, b_ctl_we_4, b_ctl_we_5, b_ctl_we_6, b_ctl_we_7;
	wire b_ctl_we_8, b_ctl_we_8_hi, b_ctl_we_9, b_ctl_we_9a, b_ctl_we_9b, b_ctl_we_9c, b_ctl_we_9d, b_ctl_we_9e, b_ctl_we_9f;
	wire b_ctl_we_10, b_ctl_we_11, b_ctl_we_11_m, b_ctl_we_12, b_ctl_we_12_m, b_ctl_we_13, b_ctl_we_14, b_ctl_we_14b;
	wire [8:2] b_ctl_we_pt, b_ctl_we_fp, b_ctl_we_ln;
	assign b_ctl_we_0  = a_stgb_ctl_0 && en_post_opd0[0];
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_1  (.I0(a_stgb_ctl_0), .O(b_ctl_we_1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_2  (.I0(a_stgb_ctl_0), .O(b_ctl_we_2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_3  (.I0(a_stgb_ctl_0), .O(b_ctl_we_3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_4  (.I0(a_stgb_ctl_0), .O(b_ctl_we_4));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_5  (.I0(a_stgb_ctl_0), .O(b_ctl_we_5));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_6  (.I0(a_stgb_ctl_0), .O(b_ctl_we_6));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_7  (.I0(a_stgb_ctl_0), .O(b_ctl_we_7));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_8  (.I0(a_stgb_ctl_0), .O(b_ctl_we_8));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_8h (.I0(a_stgb_ctl_0), .O(b_ctl_we_8_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_9  (.I0(a_stgb_ctl_0), .O(b_ctl_we_9));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_9a (.I0(a_stgb_ctl_1), .O(b_ctl_we_9a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_9b (.I0(a_stgb_ctl_1), .O(b_ctl_we_9b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_9c (.I0(a_stgb_ctl_1), .O(b_ctl_we_9c));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_9d (.I0(a_stgb_ctl_1), .O(b_ctl_we_9d));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_9e (.I0(a_stgb_ctl_1), .O(b_ctl_we_9e));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_9f (.I0(a_stgb_ctl_1), .O(b_ctl_we_9f));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_10 (.I0(a_stgb_ctl_1), .O(b_ctl_we_10));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_11  (.I0(a_stgb_ctl_1), .O(b_ctl_we_11));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_11m (.I0(a_stgb_ctl_1), .O(b_ctl_we_11_m));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_12  (.I0(a_stgb_ctl_1), .O(b_ctl_we_12));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_12m (.I0(a_stgb_ctl_1), .O(b_ctl_we_12_m));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_13 (.I0(a_stgb_ctl_1), .O(b_ctl_we_13));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_14 (.I0(a_stgb_ctl_1), .O(b_ctl_we_14));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_14b(.I0(a_stgb_ctl_1), .O(b_ctl_we_14b));
`else
	assign b_ctl_we_1  = a_stgb_ctl_0 && en_post_opd0[1];
	assign b_ctl_we_2  = a_stgb_ctl_0 && en_post_opd0[2];
	assign b_ctl_we_3  = a_stgb_ctl_0 && en_post_opd0[3];
	assign b_ctl_we_4  = a_stgb_ctl_0 && en_post_opd0[4];
	assign b_ctl_we_5  = a_stgb_ctl_0 && en_post_opd0[5];
	assign b_ctl_we_6  = a_stgb_ctl_0 && en_post_opd0[6];
	assign b_ctl_we_7  = a_stgb_ctl_0 && en_post_opd0[7];
	assign b_ctl_we_8  = a_stgb_ctl_0 && en_post_opd0[8];
	assign b_ctl_we_8_hi = a_stgb_ctl_0 && en_post_opd0[8];
	assign b_ctl_we_9  = a_stgb_ctl_0 && en_post_opd0[9];
	assign b_ctl_we_9a = a_stgb_ctl_1 && en_post_opd0[10];
	assign b_ctl_we_9b = a_stgb_ctl_1 && en_post_opd0[11];
	assign b_ctl_we_9c = a_stgb_ctl_1 && en_post_opd6[2];
	assign b_ctl_we_9d = a_stgb_ctl_1 && en_post_opd6[3];
	assign b_ctl_we_9e = a_stgb_ctl_1 && en_post_opd6[4];
	assign b_ctl_we_9f = a_stgb_ctl_1 && en_post_opd6[5];
	assign b_ctl_we_10  = a_stgb_ctl_1 && en_post_opd0[12];
	assign b_ctl_we_11  = a_stgb_ctl_1 && en_post_opd0[13];
	assign b_ctl_we_11_m = a_stgb_ctl_1 && en_post_opd0[13];
	assign b_ctl_we_12  = a_stgb_ctl_1 && en_post_opd0[14];
	assign b_ctl_we_12_m = a_stgb_ctl_1 && en_post_opd0[14];
	assign b_ctl_we_13  = a_stgb_ctl_1 && en_post_opd0[15];
	assign b_ctl_we_14  = a_stgb_ctl_1 && en_post_opd1[0];
	assign b_ctl_we_14b = a_stgb_ctl_1 && en_post_opd14[8];
`endif
	genvar gbc;
	generate
		for (gbc = 2; gbc <= 8; gbc = gbc + 1) begin : g_bcwe_uop
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_pt (.I0(a_stgb_ctl_2), .O(b_ctl_we_pt[gbc]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_fp (.I0((gbc < 6) ? a_stgb_ctl_2 : a_stgb_ctl_3), .O(b_ctl_we_fp[gbc]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bcw_ln (.I0(a_stgb_ctl_3), .O(b_ctl_we_ln[gbc]));
`else
			assign b_ctl_we_pt[gbc] = a_stgb_ctl_2 && en_post_opd1[gbc - 1];
			assign b_ctl_we_fp[gbc] = ((gbc < 6) ? a_stgb_ctl_2 : a_stgb_ctl_3) && en_post_opd1[gbc + 6];
			assign b_ctl_we_ln[gbc] = a_stgb_ctl_3 && en_post_opd2[gbc - 2];
`endif
		end
	endgenerate

	wire a_load_we_base_0 = !a_act_b0 || ((REG_IO != 0) ? a_wait_last_b : (a_adv && a_last_we));
	wire a_load_we_base_1 = !a_act_b1 || ((REG_IO != 0) ? a_wait_last_c : (a_adv && a_last_we));
	wire a_load_we_base_2 = !a_act_b2 || ((REG_IO != 0) ? a_wait_last_d : (a_adv && a_last_we));
	wire a_load_we_base_3 = !a_act_b3 || ((REG_IO != 0) ? a_wait_last_e : (a_adv && a_last_we));
	wire a_load_we_raw_0 = a_load_we_base_0 && en_post_opd12[4];
	wire a_load_we_raw_1 = a_load_we_base_1 && en_post_opd12[5];
	wire a_load_we_raw_2 = a_load_we_base_2 && en_post_opd12[6];
	wire a_load_we_raw_3 = a_load_we_base_3 && en_post_opd12[7];
	wire a_load_we_0, a_load_we_1, a_load_we_2, a_load_we_3, a_load_we_4;
	wire a_load_we_5, a_load_we_6, a_load_we_7, a_load_we_7_hi, a_load_we_7a, a_load_we_7b, a_load_we_7b1, a_load_we_7c, a_load_we_7d, a_load_we_7e, a_load_we_7f, a_load_we_7g, a_load_we_7h, a_load_we_7i;
	wire a_load_we_8, a_load_we_8a, a_load_we_8b, a_load_we_9, a_load_we_9a, a_load_we_9b, a_load_we_9c;
	wire [9:0] a_load_we_kp;
	wire [WARP_W-1:0] i_warp_a, i_warp_q, i_warp_rf;
	assign a_load_we_0  = a_load_we_raw_0 && en_post_opd2[7];
	assign a_load_we_1  = a_load_we_raw_0 && en_post_opd2[8];
	assign a_load_we_2  = a_load_we_raw_0 && en_post_opd2[9];
	assign a_load_we_3  = a_load_we_raw_0 && en_post_opd2[10];
	assign a_load_we_4  = a_load_we_raw_0 && en_post_opd2[11];
	assign a_load_we_5  = a_load_we_raw_0 && en_post_opd2[12];
	assign a_load_we_6  = a_load_we_raw_0 && en_post_opd2[13];
	assign a_load_we_7  = a_load_we_raw_0 && en_post_opd2[14];
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alw7h (.I0(a_load_we_raw_0), .O(a_load_we_7_hi));
`else
	assign a_load_we_7_hi = a_load_we_raw_0 && en_post_opd2[14];
`endif
	assign a_load_we_7a  = a_load_we_raw_0 && en_post_opd13[0];
	assign a_load_we_7b  = a_load_we_raw_1 && en_post_opd6[6];
	assign a_load_we_7b1 = a_load_we_raw_1 && en_post_opd9[7];
	assign a_load_we_7c = a_load_we_raw_1 && en_post_opd6[9];
	assign a_load_we_7d = a_load_we_raw_1 && en_post_opd6[10];
	assign a_load_we_7e = a_load_we_raw_1 && en_post_opd6[11];
	assign a_load_we_7f = a_load_we_raw_1 && en_post_opd6[12];
	assign a_load_we_7g = a_load_we_raw_1 && en_post_opd6[13];
	assign a_load_we_7h = a_load_we_raw_1 && en_post_opd6[14];
	assign a_load_we_7i = a_load_we_raw_1 && en_post_opd6[15];
	assign a_load_we_8  = a_load_we_raw_2 && en_post_opd2[15];
	assign a_load_we_8a = a_load_we_raw_2 && en_post_opd1[15];
	assign a_load_we_8b = a_load_we_raw_2 && en_post_opd6[7];
	assign a_load_we_9  = a_load_we_raw_2 && en_post_opd6[0];
	assign a_load_we_9a = a_load_we_raw_2 && en_post_opd6[1];
	assign a_load_we_9b = a_load_we_raw_2 && en_post_opd13[1];
	assign a_load_we_9c = a_load_we_raw_2 && en_post_opd13[9];
`ifdef SYNTH_KINTEX7
	genvar gkp;
	generate
		for (gkp = 0; gkp < 10; gkp = gkp + 1) begin : g_akp_we
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_akpwe (.I0(a_load_we_raw_3), .O(a_load_we_kp[gkp]));
		end
	endgenerate
`else
	assign a_load_we_kp[0] = a_load_we_raw_3 && en_post_opd6[8];
	assign a_load_we_kp[1] = a_load_we_raw_3 && en_post_opd7[14];
	assign a_load_we_kp[2] = a_load_we_raw_3 && en_post_opd7[15];
	assign a_load_we_kp[3] = a_load_we_raw_3 && en_post_opd8[0];
	assign a_load_we_kp[4] = a_load_we_raw_3 && en_post_opd8[1];
	assign a_load_we_kp[5] = a_load_we_raw_3 && en_post_opd8[2];
	assign a_load_we_kp[6] = a_load_we_raw_3 && en_post_opd8[3];
	assign a_load_we_kp[7] = a_load_we_raw_3 && en_post_opd8[4];
	assign a_load_we_kp[8] = a_load_we_raw_3 && en_post_opd8[5];
	assign a_load_we_kp[9] = a_load_we_raw_3 && en_post_opd8[6];
`endif
`ifdef SYNTH_KINTEX7
	genvar giw;
	generate
		for (giw = 0; giw < WARP_W; giw = giw + 1) begin : g_iw_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_iwa  (.I0(i_warp[giw]), .O(i_warp_a[giw]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_iwq  (.I0(i_warp[giw]), .O(i_warp_q[giw]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_iwrf (.I0(i_warp[giw]), .O(i_warp_rf[giw]));
		end
	endgenerate
`else
	assign i_warp_a     = i_warp;
	assign i_warp_q     = i_warp;
	assign i_warp_rf    = i_warp;
`endif

	wire [DW-1:0] b_early_va, b_early_vb, b_early_vc;
	reg b_use_rf1, b_use_rf2, b_use_rf3;
	(* keep = "true", dont_touch = "true" *) reg [NPHYS*4-1:0] b_use_rf1_rep, b_use_rf2_rep, b_use_rf3_rep;
	reg b_clr31_1, b_inv31_1, b_clr15_1, b_inv15_1;
	reg b_clr31_2, b_inv31_2, b_clr15_2, b_inv15_2;
	reg b_clr31_3, b_inv31_3, b_clr15_3, b_inv15_3;
	reg [2*NPHYS-1:0] b_mask_r;
	reg [31:0] b_info_r;

	wire [4:0] a_grp_base = (G > 1) ? {a_grp, {($clog2(NPHYS)){1'b0}}} : 5'd0;
	wire [4:0] a_grp_base_cl, a_grp_base_cl_v, a_grp_base_cl_i, a_grp_base_e0, a_grp_base_e1;
`ifdef SYNTH_KINTEX7
	genvar ggbb;
	generate
		for (ggbb = 0; ggbb < 5; ggbb = ggbb + 1) begin : g_agb_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_agbc  (.I0(a_grp_base[ggbb]), .O(a_grp_base_cl[ggbb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_agbcv (.I0(a_grp_base[ggbb]), .O(a_grp_base_cl_v[ggbb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_agbci (.I0(a_grp_base[ggbb]), .O(a_grp_base_cl_i[ggbb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_agbe0 (.I0(a_grp_base[ggbb]), .O(a_grp_base_e0[ggbb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_agbe1 (.I0(a_grp_base[ggbb]), .O(a_grp_base_e1[ggbb]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar ggbb;
	generate
		for (ggbb = 0; ggbb < 5; ggbb = ggbb + 1) begin : g_agb_buf
			assign a_grp_base_cl[ggbb] = a_grp_base[ggbb];
			assign a_grp_base_cl_v[ggbb] = a_grp_base[ggbb];
			assign a_grp_base_cl_i[ggbb] = a_grp_base[ggbb];
			assign a_grp_base_e0[ggbb] = a_grp_base[ggbb];
			assign a_grp_base_e1[ggbb] = a_grp_base[ggbb];
		end
	endgenerate
`else
	assign a_grp_base_cl = a_grp_base_cl_r;
	assign a_grp_base_cl_v = a_grp_base_cl_r;
	assign a_grp_base_cl_i = a_grp_base_cl_r;
	assign a_grp_base_e0 = a_grp_base_e0_r;
	assign a_grp_base_e1 = a_grp_base_e1_r;
`endif
	wire [3:0] a_cl_hi0 = {1'b0, q_info[ATG_WI_LID+5 +: 3]};
	wire [3:0] a_cl_hi1;
	wire a_cl_hi_co_unused;
	am_add #(.W(4)) u_acl_hi (.a(a_cl_hi0), .b(4'd1), .ci(1'b0), .s(a_cl_hi1), .co(a_cl_hi_co_unused));
	wire [DW-1:0] a_cl_comb;
	wire [DW-1:0] a_vtx_r, a_inst_r;
	wire [31:0] sys_vtx_rd [0:31];
	wire [31:0] sys_inst_rd [0:31];
	wire [31:0] sys_vtx_b_rd [0:31];
	wire [31:0] sys_inst_b_rd [0:31];
	wire [WARP_W-1:0] a_q_warp_m [0:15];
	wire [WARP_W-1:0] vl_sys_warp_g_lo [0:15];
	wire [WARP_W-1:0] vl_sys_warp_g_hi [0:15];
	wire [31:0] vl_sys_data_g [0:15];
	wire [4:0] vl_sys_lane_g [0:3];
	wire [WARP_W-1:0] vl_sys_warp_lo, vl_sys_warp_hi;
	genvar gsl, gsb, gsw, gvlg, gvlgi;
	generate
`ifdef SYNTH_KINTEX7
		for (gsw = 0; gsw < WARP_W; gsw = gsw + 1) begin : g_vsw_b
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vswlo (.I0(vl_sys_warp[gsw]), .O(vl_sys_warp_lo[gsw]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vswhi (.I0(vl_sys_warp[gsw]), .O(vl_sys_warp_hi[gsw]));
		end
`else
		assign vl_sys_warp_lo = vl_sys_warp;
		assign vl_sys_warp_hi = vl_sys_warp;
`endif
		for (gsl = 0; gsl < 16; gsl = gsl + 1) begin : g_sys_wm
`ifdef SYNTH_KINTEX7
			for (gsw = 0; gsw < WARP_W; gsw = gsw + 1) begin : g_wmb
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_aqwm (.I0(a_warp[gsw]), .O(a_q_warp_m[gsl][gsw]));
			end
`else
			assign a_q_warp_m[gsl] = a_q_warp;
`endif
		end
		for (gsl = 0; gsl < 16; gsl = gsl + 1) begin : g_sys_wg
`ifdef SYNTH_KINTEX7
			for (gsw = 0; gsw < WARP_W; gsw = gsw + 1) begin : g_vlwb
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vlwgl (.I0((gsl < 8) ? vl_sys_warp_lo[gsw] : vl_sys_warp_hi[gsw]), .O(vl_sys_warp_g_lo[gsl][gsw]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vlwgh (.I0((gsl < 8) ? vl_sys_warp_lo[gsw] : vl_sys_warp_hi[gsw]), .O(vl_sys_warp_g_hi[gsl][gsw]));
			end
			for (gsb = 0; gsb < 32; gsb = gsb + 1) begin : g_vldb
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vldg (.I0(vl_sys_data[gsb]), .O(vl_sys_data_g[gsl][gsb]));
			end
`else
			assign vl_sys_warp_g_lo[gsl] = vl_sys_warp;
			assign vl_sys_warp_g_hi[gsl] = vl_sys_warp;
			assign vl_sys_data_g[gsl]    = vl_sys_data;
`endif
		end
		wire [3:0] vl_sys_we_g, vl_sys_sel_g;
`ifdef SYNTH_KINTEX7
		for (gvlg = 0; gvlg < 4; gvlg = gvlg + 1) begin : g_vsl_g
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vsweg  (.I0(vl_sys_we),  .O(vl_sys_we_g[gvlg]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vsselg (.I0(vl_sys_sel), .O(vl_sys_sel_g[gvlg]));
			for (gvlgi = 0; gvlgi < 5; gvlgi = gvlgi + 1) begin : g_vsl_b
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vslg (.I0(vl_sys_lane[gvlgi]), .O(vl_sys_lane_g[gvlg][gvlgi]));
			end
		end
`else
		for (gvlg = 0; gvlg < 4; gvlg = gvlg + 1) begin : g_vsl_g
			assign vl_sys_we_g[gvlg]  = vl_sys_we;
			assign vl_sys_sel_g[gvlg] = vl_sys_sel;
			assign vl_sys_lane_g[gvlg] = vl_sys_lane;
		end
`endif
		for (gsl = 0; gsl < 32; gsl = gsl + 1) begin : g_sys_lane
			(* ram_style = "registers" *) reg [31:0] sys_vtx_m  [0:(1<<WARP_W)-1];
			(* ram_style = "registers" *) reg [31:0] sys_inst_m [0:(1<<WARP_W)-1];
			wire we_vtx_base  = vl_sys_we_g[gsl >> 3] && !vl_sys_sel_g[gsl >> 3] && (vl_sys_lane_g[gsl >> 3] == gsl[4:0]);
			wire we_inst_base = vl_sys_we_g[gsl >> 3] &&  vl_sys_sel_g[gsl >> 3] && (vl_sys_lane_g[gsl >> 3] == gsl[4:0]);
			wire we_vtx_lo, we_vtx_hi, we_inst_lo, we_inst_hi;
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wvl (.I0(we_vtx_base),  .O(we_vtx_lo));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wvh (.I0(we_vtx_base),  .O(we_vtx_hi));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wil (.I0(we_inst_base), .O(we_inst_lo));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wih (.I0(we_inst_base), .O(we_inst_hi));
`else
			assign we_vtx_lo  = we_vtx_base;
			assign we_vtx_hi  = we_vtx_base;
			assign we_inst_lo = we_inst_base;
			assign we_inst_hi = we_inst_base;
`endif
			always @(posedge clk) begin
				if (we_vtx_lo)
					sys_vtx_m[vl_sys_warp_g_lo[gsl >> 1]][15:0]  <= vl_sys_data_g[gsl >> 1][15:0];
				if (we_vtx_hi)
					sys_vtx_m[vl_sys_warp_g_hi[gsl >> 1]][31:16] <= vl_sys_data_g[gsl >> 1][31:16];
				if (we_inst_lo)
					sys_inst_m[vl_sys_warp_g_lo[gsl >> 1]][15:0]  <= vl_sys_data_g[gsl >> 1][15:0];
				if (we_inst_hi)
					sys_inst_m[vl_sys_warp_g_hi[gsl >> 1]][31:16] <= vl_sys_data_g[gsl >> 1][31:16];
			end
			for (gsb = 0; gsb < 4; gsb = gsb + 1) begin : g_sys_byte
				wire [WARP_W-1:0] aq_wv, aq_wi;
`ifdef SYNTH_KINTEX7
				for (gsw = 0; gsw < WARP_W; gsw = gsw + 1) begin : g_aqwb
					(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_aqwv (.I0(a_q_warp_m[gsl >> 1][gsw]), .O(aq_wv[gsw]));
					(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_aqwi (.I0(a_q_warp_m[gsl >> 1][gsw]), .O(aq_wi[gsw]));
				end
`else
				assign aq_wv = a_q_warp_m[gsl >> 1];
				assign aq_wi = a_q_warp_m[gsl >> 1];
`endif
				assign sys_vtx_rd[gsl][gsb*8 +: 8]  = sys_vtx_m[aq_wv][gsb*8 +: 8];
				assign sys_inst_rd[gsl][gsb*8 +: 8] = sys_inst_m[aq_wi][gsb*8 +: 8];
			end
			assign sys_vtx_b_rd[gsl]  = (REG_IO == 0) ? sys_vtx_m[b_warp]  : 32'd0;
			assign sys_inst_b_rd[gsl] = (REG_IO == 0) ? sys_inst_m[b_warp] : 32'd0;
		end
	endgenerate
	(* keep = "true", equivalent_register_removal = "no" *) reg [NPHYS-1:0] a_lid_run_b;
	reg a_lid_run, a_lid_done;
	reg [3:0] a_lid_cnt;
	wire [3:0] a_lid_cnt_next;
	wire a_lid_cnt_co_unused;
	am_add #(.W(4)) u_lid_cnt (.a(a_lid_cnt), .b(4'd0), .ci(1'b1), .s(a_lid_cnt_next), .co(a_lid_cnt_co_unused));
	(* keep = "true", equivalent_register_removal = "no" *) reg [NPHYS-1:0] a_lid_cnt_hi_b, a_lid_p0_end_b, a_lid_p0_end_b1, a_lid_p0_end_b2, a_lid_p1_end_b;
	(* keep = "true" *) reg a_uses_lid_r;
	wire [6:0] i_rs1_lid = {i_uop[ATG_UOP_RS1 + 2 +: 5], i_rs1_b};
	wire [6:0] i_rs2_lid = i_uop[ATG_UOP_RS2 +: 7];
	wire [6:0] i_rs3_lid = i_uop[ATG_UOP_RS3 +: 7];
	wire i_sd64_lid = (i_unit_b == ATG_UNIT_LSU) && (i_uop[ATG_UOP_OP +: 8] == ATG_LSU_SD64);
	wire i_pair_lid = i_pair_b;
	wire i_uses_lid = ((i_rs1_lid[6:2] == 5'd27) && ((i_rs1_lid[1:0] != 2'd0) || i_pair_lid)) ||
	                  ((i_rs2_lid[6:2] == 5'd27) && ((i_rs2_lid[1:0] != 2'd0) || i_sd64_lid)) ||
	                  ((i_rs3_lid[6:2] == 5'd27) && ((i_rs3_lid[1:0] != 2'd0) || i_pair_lid));
	assign a_lid_gate = (REG_IO == 0) || !a_uses_lid_r || a_lid_done;
	wire a_lid_start = (REG_IO != 0) && a_act_pre_r[6] && !a_wait_pre_r[6] && a_uses_lid_r && !a_lid_run && !a_lid_done;
	wire a_lid_start_0, a_lid_start_1, a_lid_start_2, a_lid_start_3;
	wire a_lid_run_0, a_lid_run_1, a_lid_run_2, a_lid_run_3;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alst0 (.I0(a_lid_start), .O(a_lid_start_0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alst1 (.I0(a_lid_start), .O(a_lid_start_1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alst2 (.I0(a_lid_start), .O(a_lid_start_2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alst3 (.I0(a_lid_start), .O(a_lid_start_3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alrn0 (.I0(a_lid_run),   .O(a_lid_run_0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alrn1 (.I0(a_lid_run),   .O(a_lid_run_1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alrn2 (.I0(a_lid_run),   .O(a_lid_run_2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alrn3 (.I0(a_lid_run),   .O(a_lid_run_3));
`else
	assign a_lid_start_0 = a_lid_start; assign a_lid_start_1 = a_lid_start; assign a_lid_start_2 = a_lid_start; assign a_lid_start_3 = a_lid_start;
	assign a_lid_run_0   = a_lid_run;   assign a_lid_run_1   = a_lid_run;   assign a_lid_run_2   = a_lid_run;   assign a_lid_run_3   = a_lid_run;
`endif

	wire [NPHYS-1:0] a_cl_co_unused;
	genvar la;
	generate
		for (la = 0; la < NPHYS; la = la + 1) begin : g_acl
			wire [4:0] a_grp_base_v_l, a_grp_base_i_l;
			wire [4:0] a_ln;
			wire [4:0] a_ln_vtx [0:15];
			wire [4:0] a_ln_inst [0:15];
`ifdef SYNTH_KINTEX7
			genvar gclb, gcls;
			for (gclb = 0; gclb < 5; gclb = gclb + 1) begin : g_aclb
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_agbv  (.I0(a_grp_base_cl_v[gclb]), .O(a_grp_base_v_l[gclb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_agbi  (.I0(a_grp_base_cl_i[gclb]), .O(a_grp_base_i_l[gclb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alna  (.I0(a_grp_base_cl[gclb] | la[gclb]), .O(a_ln[gclb]));
			end
			for (gcls = 0; gcls < 16; gcls = gcls + 1) begin : g_acls
				for (gclb = 0; gclb < 5; gclb = gclb + 1) begin : g_acls_b
					(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alnv (.I0(a_grp_base_v_l[gclb] | la[gclb]), .O(a_ln_vtx[gcls][gclb]));
					(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_alni (.I0(a_grp_base_i_l[gclb] | la[gclb]), .O(a_ln_inst[gcls][gclb]));
				end
			end
`else
			assign a_grp_base_v_l = a_grp_base_cl_v[4:0];
			assign a_grp_base_i_l = a_grp_base_cl_i[4:0];
			assign a_ln = a_grp_base_cl[4:0] | la[4:0];
			genvar gcls;
			for (gcls = 0; gcls < 16; gcls = gcls + 1) begin : g_acls
				assign a_ln_vtx[gcls]  = a_ln;
				assign a_ln_inst[gcls] = a_ln;
			end
`endif
			wire [4:0] a_cl_lo;
			wire [8:0] a_cl_s = {a_cl_co_unused[la] ? a_cl_hi1 : a_cl_hi0, a_cl_lo};
			am_add #(.W(5)) u_acl (
				.a(q_info[ATG_WI_LID +: 5]),
				.b(a_ln),
				.ci(1'b0),
				.s(a_cl_lo),
				.co(a_cl_co_unused[la])
			);
			assign a_cl_comb[la*32 +: 32] = {23'd0, a_cl_s};
			(* shreg_extract = "no" *) reg [8:0] a_cl_l;
			(* shreg_extract = "no" *) reg [7:0] a_lidx_l, a_lidy_l, a_lidz_l;
			(* shreg_extract = "no" *) reg [31:0] a_vtx_l, a_inst_l;
			(* shreg_extract = "no" *) reg [7:0] a_dm_n, a_dm_r, a_dm_q, a_dm_orig;
			(* shreg_extract = "no" *) reg [7:0] a_dm_dx, a_dm_dy;
			wire [7:0] a_dm_d_cur = a_lid_cnt_hi_b[la] ? a_dm_dy : a_dm_dx;
			wire [1:0] q_kind_la = (la < 2) ? q_kind_b0 : (la < 4) ? q_kind_b1 : (la < 6) ? q_kind_b2 : q_kind_b3;
			wire dm_dx_z0, dm_dx_z1, dm_dx_eq1_0, dm_dx_eq1_1, q_kind_vtx_lo, q_kind_vtx_hi, q_kind_inst_lo, q_kind_inst_hi;
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ddxz0  (.I0(a_dm_dx == 8'd0), .O(dm_dx_z0));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ddxz1  (.I0(a_dm_dx == 8'd0), .O(dm_dx_z1));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ddxe10 (.I0(a_dm_dx == 8'd1), .O(dm_dx_eq1_0));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ddxe11 (.I0(a_dm_dx == 8'd1), .O(dm_dx_eq1_1));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qkvl   (.I0(q_kind_la == 2'd0), .O(q_kind_vtx_lo));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qkvh   (.I0(q_kind_la == 2'd0), .O(q_kind_vtx_hi));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qkil   (.I0(q_kind_la == 2'd0), .O(q_kind_inst_lo));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qkih   (.I0(q_kind_la == 2'd0), .O(q_kind_inst_hi));
`else
			assign dm_dx_z0       = (a_dm_dx == 8'd0);
			assign dm_dx_z1       = (a_dm_dx == 8'd0);
			assign dm_dx_eq1_0    = (a_dm_dx == 8'd1);
			assign dm_dx_eq1_1    = (a_dm_dx == 8'd1);
			assign q_kind_vtx_lo  = (q_kind_la == 2'd0);
			assign q_kind_vtx_hi  = (q_kind_la == 2'd0);
			assign q_kind_inst_lo = (q_kind_la == 2'd0);
			assign q_kind_inst_hi = (q_kind_la == 2'd0);
`endif
			wire [8:0] a_dm_sub_d;
			wire       a_dm_sub_bo;
			am_sub #(.W(9)) u_dm_sub (
				.a({a_dm_r, a_dm_n[7]}),
				.b({1'b0, a_dm_d_cur}),
				.bi(1'b0),
				.d(a_dm_sub_d),
				.bo(a_dm_sub_bo)
			);
			wire a_dm_sub_hi_unused = a_dm_sub_d[8];
			wire dm_bo_r_lo, dm_bo_r_hi, dm_bo_q;
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dmbrl (.I0(a_dm_sub_bo), .O(dm_bo_r_lo));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dmbrh (.I0(a_dm_sub_bo), .O(dm_bo_r_hi));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dmbq  (.I0(a_dm_sub_bo), .O(dm_bo_q));
`else
			assign dm_bo_r_lo = a_dm_sub_bo;
			assign dm_bo_r_hi = a_dm_sub_bo;
			assign dm_bo_q    = a_dm_sub_bo;
`endif
			wire [7:0] a_dm_r_nxt = {
				!dm_bo_r_hi ? a_dm_sub_d[7:4] : a_dm_r[6:3],
				!dm_bo_r_lo ? a_dm_sub_d[3:0] : {a_dm_r[2:0], a_dm_n[7]}
			};
			wire [7:0] a_dm_q_nxt = {a_dm_q[6:0], !dm_bo_q};
			wire a_cl_we_l = (REG_IO != 0) && a_act_pre_r[la % 7] && !a_wait_pre_r[la % 7] && en_post_opd11[la % 8] && !a_lid_run_b[la] && !a_lid_done;
			wire [7:0] a_cl_we_b;
`ifdef SYNTH_KINTEX7
			genvar gclw;
			for (gclw = 0; gclw < 8; gclw = gclw + 1) begin : g_aclwb
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_aclwb (.I0(a_cl_we_l), .O(a_cl_we_b[gclw]));
			end
`else
			assign a_cl_we_b = {8{a_cl_we_l}};
`endif

			integer kvi;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					a_cl_l    <= 9'd0;
					a_lidx_l  <= 8'd0;
					a_lidy_l  <= 8'd0;
					a_lidz_l  <= 8'd0;
					a_vtx_l   <= 32'd0;
					a_inst_l  <= 32'd0;
					a_dm_n    <= 8'd0;
					a_dm_r    <= 8'd0;
					a_dm_q    <= 8'd0;
					a_dm_orig <= 8'd0;
					a_dm_dx   <= 8'd0;
					a_dm_dy   <= 8'd0;
				end else begin
					if (a_cl_we_b[0]) a_cl_l <= a_cl_s;
					if (a_cl_we_b[1]) begin
						for (kvi = 0; kvi < 8; kvi = kvi + 1)
							a_vtx_l[2*kvi +: 2] <= q_kind_vtx_lo ? sys_vtx_rd[a_ln_vtx[kvi]][2*kvi +: 2] : 2'd0;
					end
					if (a_cl_we_b[2]) begin
						for (kvi = 8; kvi < 16; kvi = kvi + 1)
							a_vtx_l[2*kvi +: 2] <= q_kind_vtx_hi ? sys_vtx_rd[a_ln_vtx[kvi]][2*kvi +: 2] : 2'd0;
					end
					if (a_cl_we_b[3]) begin
						for (kvi = 0; kvi < 8; kvi = kvi + 1)
							a_inst_l[2*kvi +: 2] <= q_kind_inst_lo ? sys_inst_rd[a_ln_inst[kvi]][2*kvi +: 2] : 2'd0;
					end
					if (a_cl_we_b[4]) begin
						for (kvi = 8; kvi < 16; kvi = kvi + 1)
							a_inst_l[2*kvi +: 2] <= q_kind_inst_hi ? sys_inst_rd[a_ln_inst[kvi]][2*kvi +: 2] : 2'd0;
					end
					if (a_cl_we_b[5]) begin
						a_dm_n <= a_cl_s[7:0];
						a_dm_r <= 8'd0;
					end else if (a_lid_run_b[la]) begin
						if (a_lid_p0_end_b[la]) begin
							a_dm_n <= dm_dx_eq1_0 ? a_cl_l[7:0] : a_dm_q_nxt;
							a_dm_r <= 8'd0;
						end else if (!a_lid_p1_end_b[la]) begin
							a_dm_n <= {a_dm_n[6:0], 1'b0};
							a_dm_r <= a_dm_r_nxt;
						end
					end
					if (a_cl_we_b[6]) begin
						a_dm_dx <= q_ext[7:0];
						a_dm_dy <= q_ext[15:8];
					end
					if (a_cl_we_b[7]) begin
						a_dm_q <= 8'd0;
					end else if (a_lid_run_b[la]) begin
						if (a_lid_p0_end_b1[la]) begin
							a_dm_orig <= dm_dx_eq1_1 ? a_cl_l[7:0] : a_dm_q_nxt;
							a_dm_q    <= 8'd0;
						end else if (!a_lid_p1_end_b[la]) begin
							a_dm_q <= a_dm_q_nxt;
						end
					end
					if (!a_cl_we_b[0] && a_lid_run_b[la]) begin
						if (a_lid_p0_end_b2[la])
							a_lidx_l <= dm_dx_z0 ? a_cl_l[7:0] : dm_dx_eq1_1 ? 8'd0 : a_dm_r_nxt;
						else if (a_lid_p1_end_b[la]) begin
							a_lidy_l <= dm_dx_z1 ? 8'd0 : (a_dm_dy == 8'd0) ? a_dm_orig : (a_dm_dy == 8'd1) ? 8'd0 : a_dm_r_nxt;
							a_lidz_l <= (dm_dx_z1 || a_dm_dy == 8'd0) ? 8'd0 : (a_dm_dy == 8'd1) ? a_dm_orig : a_dm_q_nxt;
						end
					end
				end
			end
			assign a_cl_r[la*32 +: 32]   = {23'd0, a_cl_l};
			assign a_lidx_r[la*32 +: 32] = {24'd0, a_lidx_l};
			assign a_lidy_r[la*32 +: 32] = {24'd0, a_lidy_l};
			assign a_lidz_r[la*32 +: 32] = {24'd0, a_lidz_l};
			assign a_vtx_r[la*32 +: 32]  = a_vtx_l;
			assign a_inst_r[la*32 +: 32] = a_inst_l;
		end
	endgenerate

	reg [NPHYS-1:0] a_exec_g, a_kill_g, a_cov_g;
	integer agi;
	always @(*) begin
		a_exec_g = {NPHYS{1'b0}};
		a_kill_g = {NPHYS{1'b0}};
		a_cov_g  = {NPHYS{1'b0}};
		for (agi = 0; agi < 32/NPHYS; agi = agi + 1) begin
			a_exec_g = a_exec_g | ({NPHYS{a_grp_oh_ex_r[agi]}} & q_exec[agi*NPHYS +: NPHYS]);
			a_kill_g = a_kill_g | ({NPHYS{a_grp_oh_kl_r[agi]}} & q_killed[agi*NPHYS +: NPHYS]);
			a_cov_g  = a_cov_g  | ({NPHYS{a_grp_oh_cv_r[agi]}} & q_info[ATG_WI_MASK + agi*NPHYS +: NPHYS]);
		end
	end
	wire [NPHYS-1:0] a_kill_g_msk, a_kill_g_1l, a_kill_g_1h, a_kill_g_2l, a_kill_g_2h, a_kill_g_3l, a_kill_g_3h;
`ifdef SYNTH_KINTEX7
	genvar gak;
	generate
		for (gak = 0; gak < NPHYS; gak = gak + 1) begin : g_akill_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_akmsk (.I0(a_kill_g[gak]), .O(a_kill_g_msk[gak]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ak1l  (.I0(a_kill_g[gak]), .O(a_kill_g_1l[gak]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ak1h  (.I0(a_kill_g[gak]), .O(a_kill_g_1h[gak]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ak2l  (.I0(a_kill_g[gak]), .O(a_kill_g_2l[gak]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ak2h  (.I0(a_kill_g[gak]), .O(a_kill_g_2h[gak]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ak3l  (.I0(a_kill_g[gak]), .O(a_kill_g_3l[gak]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ak3h  (.I0(a_kill_g[gak]), .O(a_kill_g_3h[gak]));
		end
	endgenerate
`else
	assign a_kill_g_msk = a_kill_g;
	assign a_kill_g_1l  = a_kill_g;
	assign a_kill_g_1h  = a_kill_g;
	assign a_kill_g_2l  = a_kill_g;
	assign a_kill_g_2h  = a_kill_g;
	assign a_kill_g_3l  = a_kill_g;
	assign a_kill_g_3h  = a_kill_g;
`endif

	wire [3:0] a_unit = a_uop[ATG_UOP_UNIT +: 4];
	wire [7:0] a_op = a_uop[ATG_UOP_OP +: 8];
	wire [6:0] a_mods = a_uop[ATG_UOP_MOD +: 7];
	wire [3:0] a_unit_cr, a_unit_e0, a_unit_e1, a_unit_rdy;
	wire [5:0] a_mods_cr, a_mods_e0, a_mods_e1;
`ifdef SYNTH_KINTEX7
	genvar guab, gmab;
	generate
		for (guab = 0; guab < 4; guab = guab + 1) begin : g_aunit_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_aucr  (.I0(a_unit[guab]), .O(a_unit_cr[guab]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_aue0  (.I0(a_unit[guab]), .O(a_unit_e0[guab]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_aue1  (.I0(a_unit[guab]), .O(a_unit_e1[guab]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_aurdy (.I0(a_unit[guab]), .O(a_unit_rdy[guab]));
		end
		for (gmab = 0; gmab < 6; gmab = gmab + 1) begin : g_amods_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_amcr (.I0(a_mods[gmab]), .O(a_mods_cr[gmab]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ame0 (.I0(a_mods[gmab]), .O(a_mods_e0[gmab]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ame1 (.I0(a_mods[gmab]), .O(a_mods_e1[gmab]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar guab, gmab;
	generate
		for (guab = 0; guab < 4; guab = guab + 1) begin : g_aunit_buf
			assign a_unit_cr[guab] = a_unit[guab];
			assign a_unit_e0[guab] = a_unit[guab];
			assign a_unit_e1[guab] = a_unit[guab];
			assign a_unit_rdy[guab] = a_unit[guab];
		end
		for (gmab = 0; gmab < 6; gmab = gmab + 1) begin : g_amods_buf
			assign a_mods_cr[gmab] = a_mods[gmab];
			assign a_mods_e0[gmab] = a_mods[gmab];
			assign a_mods_e1[gmab] = a_mods[gmab];
		end
	endgenerate
`else
	assign a_unit_cr     = a_unit_cr_r;
	assign a_unit_e0     = a_unit_e0_r;
	assign a_unit_e1     = a_unit_e1_r;
	assign a_unit_rdy    = a_unit_rdy_r;
	assign a_mods_cr     = a_mods_cr_r;
	assign a_mods_e0     = a_mods_e0_r;
	assign a_mods_e1     = a_mods_e1_r;
`endif
	wire a_fp_cr = a_unit_cr == ATG_UNIT_FPU || a_unit_cr == ATG_UNIT_XU;
	wire a_pk_cr = a_unit_cr == ATG_UNIT_PK;
	wire a_fp_unit = a_fp_cr;
	wire a_pk_unit = a_pk_cr;
	wire [31:0] cr_fmod1 = {(cr_data[31] & ~a_clr31_1_cr_r) ^ a_inv31_1_cr_r, cr_data[30:16], (cr_data[15] & ~a_clr15_1_cr_r) ^ a_inv15_1_cr_r, cr_data[14:0]};
	wire [31:0] cr_fmod2 = {(cr_data[63] & ~a_clr31_2_cr_r) ^ a_inv31_2_cr_r, cr_data[62:48], (cr_data[47] & ~a_clr15_2_cr_r) ^ a_inv15_2_cr_r, cr_data[46:32]};
	wire [31:0] cr_fmod3 = {(cr_data[95] & ~a_clr31_3_cr_r) ^ a_inv31_3_cr_r, cr_data[94:80], (cr_data[79] & ~a_clr15_3_cr_r) ^ a_inv15_3_cr_r, cr_data[78:64]};
	wire [31:0] q_fmod1  = {(q_exec[31]  & ~a_clr31_1_cr_r) ^ a_inv31_1_cr_r, q_exec[30:16],  (q_exec[15]  & ~a_clr15_1_cr_r) ^ a_inv15_1_cr_r, q_exec[14:0]};
	wire [31:0] q_fmod2  = {(q_exec[31]  & ~a_clr31_2_cr_r) ^ a_inv31_2_cr_r, q_exec[30:16],  (q_exec[15]  & ~a_clr15_2_cr_r) ^ a_inv15_2_cr_r, q_exec[14:0]};
	wire [31:0] q_fmod3  = {(q_exec[31]  & ~a_clr31_3_cr_r) ^ a_inv31_3_cr_r, q_exec[30:16],  (q_exec[15]  & ~a_clr15_3_cr_r) ^ a_inv15_3_cr_r, q_exec[14:0]};
	wire [31:0] cr_fmod1_g [0:3];
	wire [31:0] cr_fmod2_g [0:3];
	wire [31:0] cr_fmod3_g [0:3];
	wire [31:0] q_fmod1_g  [0:3];
	wire [31:0] q_fmod2_g  [0:3];
	wire [31:0] q_fmod3_g  [0:3];
	wire [15:0] q_fmod1_sg_lo [0:1];
	wire [15:0] q_fmod1_sg_hi [0:1];
	wire [15:0] q_fmod2_sg_lo [0:1];
	wire [15:0] q_fmod2_sg_hi [0:1];
	wire [15:0] q_fmod3_sg_lo [0:1];
	wire [15:0] q_fmod3_sg_hi [0:1];
	assign q_fmod1_sg_lo[0] = q_fmod1[15:0]  & {16{en_post_opd9[8]}};
	assign q_fmod1_sg_hi[0] = q_fmod1[31:16] & {16{en_post_opd12[8]}};
	assign q_fmod1_sg_lo[1] = q_fmod1[15:0]  & {16{en_post_opd9[9]}};
	assign q_fmod1_sg_hi[1] = q_fmod1[31:16] & {16{en_post_opd12[9]}};
	assign q_fmod2_sg_lo[0] = q_fmod2[15:0]  & {16{en_post_opd9[10]}};
	assign q_fmod2_sg_hi[0] = q_fmod2[31:16] & {16{en_post_opd12[10]}};
	assign q_fmod2_sg_lo[1] = q_fmod2[15:0]  & {16{en_post_opd9[11]}};
	assign q_fmod2_sg_hi[1] = q_fmod2[31:16] & {16{en_post_opd12[11]}};
	assign q_fmod3_sg_lo[0] = q_fmod3[15:0]  & {16{en_post_opd9[12]}};
	assign q_fmod3_sg_hi[0] = q_fmod3[31:16] & {16{en_post_opd12[12]}};
	assign q_fmod3_sg_lo[1] = q_fmod3[15:0]  & {16{en_post_opd9[13]}};
	assign q_fmod3_sg_hi[1] = q_fmod3[31:16] & {16{en_post_opd12[13]}};
	genvar gcrg, gcrb;
	generate
		for (gcrg = 0; gcrg < 4; gcrg = gcrg + 1) begin : g_crf_grp
			for (gcrb = 0; gcrb < 32; gcrb = gcrb + 1) begin : g_crf_bit
`ifdef SYNTH_KINTEX7
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_crf1 (.I0(cr_fmod1[gcrb]), .O(cr_fmod1_g[gcrg][gcrb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_crf2 (.I0(cr_fmod2[gcrb]), .O(cr_fmod2_g[gcrg][gcrb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_crf3 (.I0(cr_fmod3[gcrb]), .O(cr_fmod3_g[gcrg][gcrb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qfm1 (.I0(q_fmod1[gcrb]),  .O(q_fmod1_g[gcrg][gcrb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qfm2 (.I0(q_fmod2[gcrb]),  .O(q_fmod2_g[gcrg][gcrb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qfm3 (.I0(q_fmod3[gcrb]),  .O(q_fmod3_g[gcrg][gcrb]));
`elsif SYNTH_KINTEX_ULTRASCALE
				assign cr_fmod1_g[gcrg][gcrb] = cr_fmod1[gcrb];
				assign cr_fmod2_g[gcrg][gcrb] = cr_fmod2[gcrb];
				assign cr_fmod3_g[gcrg][gcrb] = cr_fmod3[gcrb];
				assign q_fmod1_g[gcrg][gcrb] = q_fmod1[gcrb];
				assign q_fmod2_g[gcrg][gcrb] = q_fmod2[gcrb];
				assign q_fmod3_g[gcrg][gcrb] = q_fmod3[gcrb];
`else
				assign cr_fmod1_g[gcrg][gcrb] = cr_fmod1[gcrb];
				assign cr_fmod2_g[gcrg][gcrb] = cr_fmod2[gcrb];
				assign cr_fmod3_g[gcrg][gcrb] = cr_fmod3[gcrb];
				if (gcrb < 16) begin : g_qfm_lo
					assign q_fmod1_g[gcrg][gcrb] = q_fmod1_sg_lo[gcrg / 2][gcrb];
					assign q_fmod2_g[gcrg][gcrb] = q_fmod2_sg_lo[gcrg / 2][gcrb];
					assign q_fmod3_g[gcrg][gcrb] = q_fmod3_sg_lo[gcrg / 2][gcrb];
				end else begin : g_qfm_hi
					assign q_fmod1_g[gcrg][gcrb] = q_fmod1_sg_hi[gcrg / 2][gcrb - 16];
					assign q_fmod2_g[gcrg][gcrb] = q_fmod2_sg_hi[gcrg / 2][gcrb - 16];
					assign q_fmod3_g[gcrg][gcrb] = q_fmod3_sg_hi[gcrg / 2][gcrb - 16];
				end
`endif
			end
		end
	endgenerate
	(* dont_touch = "true" *) wire [31:0] a_com1 = a_cval1_r;
	(* dont_touch = "true" *) wire [31:0] a_com2 = a_cval2_r;
	(* dont_touch = "true" *) wire [31:0] a_com3 = a_cval3_r;
	wire [DW-1:0] a_early_va_comb, a_early_vb_comb, a_early_vc_comb;

	function [5:0] opk_pre_direct;
		input [6:0] n;
		reg is_120, is_104, is_cr, lt63, eq63, eq102, eq105, eq_cl;
		begin
			is_120 = (n == 7'd120) || (n == 7'd121);
			is_104 = (n == 7'd104);
			is_cr  = (n[6:5] == 2'b10);
			lt63   = (!n[6] && !(&n[5:0]));
			eq63   = (n == 7'd63);
			eq102  = (n == 7'd102);
			eq105  = (n == 7'd105);
			eq_cl  = (n == 7'd109) || (n == 7'd110) || (n == 7'd111) || (n == 7'd112);
			opk_pre_direct = {
				is_120,
				is_104,
				is_cr,
				eq105 || eq_cl || is_120,
				eq63 || eq102,
				lt63 || eq102 || eq_cl || is_120
			};
		end
	endfunction

	function [5:0] opk_pre_p1;
		input [6:0] n;
		reg is_120, is_104, is_cr, lt63, eq63, eq102, eq105, eq_cl;
		begin
			is_120 = (n == 7'd119) || (n == 7'd120);
			is_104 = (n == 7'd103);
			is_cr  = (n == 7'd63) || ((n[6:5] == 2'b10) && !(&n[4:0]));
			lt63   = (&n) || (!n[6] && !(&n[5:1]));
			eq63   = (n == 7'd62);
			eq102  = (n == 7'd101);
			eq105  = (n == 7'd104);
			eq_cl  = (n == 7'd108) || (n == 7'd109) || (n == 7'd110) || (n == 7'd111);
			opk_pre_p1 = {
				is_120,
				is_104,
				is_cr,
				eq105 || eq_cl || is_120,
				eq63 || eq102,
				lt63 || eq102 || eq_cl || is_120
			};
		end
	endfunction

	wire q_kind_nz = (q_kind_in_b != 2'd0);
	wire q_kind_nz_pre;
	wire [3:0] q_kind_nz_g;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qknz_pre (.I0(q_kind_nz), .O(q_kind_nz_pre));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qknz_g0  (.I0(q_kind_nz), .O(q_kind_nz_g[0]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qknz_g1  (.I0(q_kind_nz), .O(q_kind_nz_g[1]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qknz_g2  (.I0(q_kind_nz), .O(q_kind_nz_g[2]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qknz_g3  (.I0(q_kind_nz), .O(q_kind_nz_g[3]));
`else
	assign q_kind_nz_pre = q_kind_nz;
	assign q_kind_nz_g   = {4{q_kind_nz}} & en_post_opd7[3:0];
`endif
	wire [5:0] a_kp1_pre_0 = a_pass_r1_g_r[0] ? a_kp1_1_g_r[5:0] : a_kp1_0_g_r[5:0];
	wire [5:0] a_kp2_pre_0 = a_kp2_g_r[5:0];
	wire [5:0] a_kp3_pre_0 = a_pass_r1_g_r[0] ? a_kp3_1_g_r[5:0] : a_kp3_0_g_r[5:0];
	wire [2:0] a_k1_pre    = (a_kp1_pre_0[5] && q_kind_nz_pre) ? 3'd0 : a_kp1_pre_0[2:0];
	wire [2:0] a_k2_pre    = (a_kp2_pre_0[5] && q_kind_nz_pre) ? 3'd0 : a_kp2_pre_0[2:0];
	wire [2:0] a_k3_pre    = (a_kp3_pre_0[5] && q_kind_nz_pre) ? 3'd0 : a_kp3_pre_0[2:0];

	localparam integer NPAIR = (NPHYS > 1) ? ((NPHYS + 1) / 2) : 1;
	wire [NPAIR-1:0] p_s1_1, p_s1_2, p_s1_3, p_s1_5, p_s1_0, p_s1_q, p_s1_cr, p_k1_is4;
	wire [NPAIR-1:0] p_s2_1, p_s2_2, p_s2_3, p_s2_5, p_s2_0, p_s2_q, p_s2_cr, p_k2_is4;
	wire [NPAIR-1:0] p_s3_2, p_s3_3, p_s3_5, p_s3_0, p_s3_q, p_s3_cr, p_k3_is4;
	genvar gp;
	generate
		for (gp = 0; gp < NPAIR; gp = gp + 1) begin : g_kdec
			wire [5:0] kp1_gp = a_pass_r1_1_r[gp % 4] ? a_kp1_1_g_r[(gp % 4)*6 +: 6] : a_kp1_0_g_r[(gp % 4)*6 +: 6];
			wire [5:0] kp2_gp = a_kp2_g_r[(gp % 4)*6 +: 6];
			wire [5:0] kp3_gp = a_pass_r1_3_r[gp % 4] ? a_kp3_1_g_r[(gp % 4)*6 +: 6] : a_kp3_0_g_r[(gp % 4)*6 +: 6];
			wire [2:0] k1_gp  = (kp1_gp[5] && q_kind_nz_g[gp % 4]) ? 3'd0 : kp1_gp[2:0];
			wire [2:0] k2_gp  = (kp2_gp[5] && q_kind_nz_g[gp % 4]) ? 3'd0 : kp2_gp[2:0];
			wire [2:0] k3_gp  = (kp3_gp[5] && q_kind_nz_g[gp % 4]) ? 3'd0 : kp3_gp[2:0];
			wire       g_en0  = en_post_opd7[4 + (gp % 8)];
			wire       g_en1  = en_post_opd14[gp % 8];

			assign p_s1_1[gp]   = (k1_gp == 3'd1) && g_en0;
			assign p_s1_2[gp]   = (k1_gp == 3'd2) && g_en0;
			assign p_s1_3[gp]   = (k1_gp == 3'd3) && g_en0;
			assign p_s1_5[gp]   = (k1_gp == 3'd5) && g_en0;
			assign p_s1_0[gp]   = (k1_gp == 3'd0) && !kp1_gp[4] && !kp1_gp[3] && g_en0;
			assign p_s1_q[gp]   = kp1_gp[4] && g_en0;
			assign p_s1_cr[gp]  = kp1_gp[3] && g_en0;
			assign p_k1_is4[gp] = (k1_gp == 3'd4) && g_en1;

			assign p_s2_1[gp]   = (k2_gp == 3'd1) && g_en0;
			assign p_s2_2[gp]   = (k2_gp == 3'd2) && g_en0;
			assign p_s2_3[gp]   = (k2_gp == 3'd3) && g_en0;
			assign p_s2_5[gp]   = (k2_gp == 3'd5) && g_en0;
			assign p_s2_0[gp]   = (k2_gp == 3'd0) && !kp2_gp[4] && !kp2_gp[3] && g_en0;
			assign p_s2_q[gp]   = kp2_gp[4] && g_en1;
			assign p_s2_cr[gp]  = kp2_gp[3] && g_en1;
			assign p_k2_is4[gp] = (k2_gp == 3'd4) && g_en1;

			assign p_s3_2[gp]   = (k3_gp == 3'd2) && g_en1;
			assign p_s3_3[gp]   = (k3_gp == 3'd3) && g_en1;
			assign p_s3_5[gp]   = (k3_gp == 3'd5) && g_en1;
			assign p_s3_0[gp]   = (k3_gp == 3'd0) && !kp3_gp[4] && !kp3_gp[3] && g_en1;
			assign p_s3_q[gp]   = kp3_gp[4] && g_en1;
			assign p_s3_cr[gp]  = kp3_gp[3] && g_en1;
			assign p_k3_is4[gp] = (k3_gp == 3'd4) && g_en1;
		end
	endgenerate

	genvar lb, lbh;
	generate
		for (lb = 0; lb < NPHYS; lb = lb + 1) begin : g_aearly
			localparam integer LPAIR = lb / 2;
			wire [4:0] a_ln = ((lb < (NPHYS/2)) ? a_grp_base_e0[4:0] : a_grp_base_e1[4:0]) | lb[4:0];
			wire a_clr31_1 = a_clr31_1_g_r[LPAIR % 4], a_inv31_1 = a_inv31_1_g_r[LPAIR % 4];
			wire a_clr15_1 = a_clr15_1_g_r[LPAIR % 4], a_inv15_1 = a_inv15_1_g_r[LPAIR % 4];
			wire a_clr31_2 = a_clr31_2_g_r[LPAIR % 4], a_inv31_2 = a_inv31_2_g_r[LPAIR % 4];
			wire a_clr15_2 = a_clr15_2_g_r[LPAIR % 4], a_inv15_2 = a_inv15_2_g_r[LPAIR % 4];
			wire a_clr31_3 = a_clr31_3_g_r[LPAIR % 4], a_inv31_3 = a_inv31_3_g_r[LPAIR % 4];
			wire a_clr15_3 = a_clr15_3_g_r[LPAIR % 4], a_inv15_3 = a_inv15_3_g_r[LPAIR % 4];
			wire a_k31_1   = a_k31_1_g_r[LPAIR % 4],   a_k15_1   = a_k15_1_g_r[LPAIR % 4];
			wire a_k31_2   = a_k31_2_g_r[LPAIR % 4],   a_k15_2   = a_k15_2_g_r[LPAIR % 4];
			wire a_k31_3   = a_k31_3_g_r[LPAIR % 4],   a_k15_3   = a_k15_3_g_r[LPAIR % 4];
			for (lbh = 0; lbh < 2; lbh = lbh + 1) begin : g_b_early_h
				(* dont_touch = "true" *) reg a_s1_1_lo_r, a_s1_2_lo_r, a_s1_3_lo_r, a_s1_5_lo_r, a_s1_0_lo_r, a_s1_q_lo_r, a_s1_cr_lo_r;
				(* dont_touch = "true" *) reg a_s1_1_hi_r, a_s1_2_hi_r, a_s1_3_hi_r, a_s1_5_hi_r, a_s1_0_hi_r, a_s1_q_hi_r, a_s1_cr_hi_r;
				(* dont_touch = "true" *) reg a_s2_1_lo_r, a_s2_2_lo_r, a_s2_3_lo_r, a_s2_5_lo_r, a_s2_0_lo_r, a_s2_q_lo_r, a_s2_cr_lo_r;
				(* dont_touch = "true" *) reg a_s2_1_hi_r, a_s2_2_hi_r, a_s2_3_hi_r, a_s2_5_hi_r, a_s2_0_hi_r, a_s2_q_hi_r, a_s2_cr_hi_r;
				(* dont_touch = "true" *) reg a_s3_2_lo_r, a_s3_3_lo_r, a_s3_5_lo_r, a_s3_0_lo_r, a_s3_q_lo_r, a_s3_cr_lo_r;
				(* dont_touch = "true" *) reg a_s3_2_hi_r, a_s3_3_hi_r, a_s3_5_hi_r, a_s3_0_hi_r, a_s3_q_hi_r, a_s3_cr_hi_r;
				reg a_k1_lo_is4_r, a_k1_hi_is4_r;
				reg a_k2_lo_is4_r, a_k2_hi_is4_r;
				reg a_k3_lo_is4_r, a_k3_hi_is4_r;
				wire a_k_we_raw = a_pre_k_en[(lb * 8) / NPHYS];
				wire a_k_we_lo0 = a_k_we_raw && en_post_opd3[(lb % 2) * 8 + lbh * 4 + 0];
				wire a_k_we_lo1 = a_k_we_raw && en_post_opd3[(lb % 2) * 8 + lbh * 4 + 1];
				wire a_k_we_hi0 = a_k_we_raw && en_post_opd3[(lb % 2) * 8 + lbh * 4 + 2];
				wire a_k_we_hi1 = a_k_we_raw && en_post_opd3[(lb % 2) * 8 + lbh * 4 + 3];

			always @(posedge clk or posedge rst_p) begin
					if (rst_p) begin
						a_s1_1_lo_r <= 1'b0; a_s1_2_lo_r <= 1'b0; a_s1_3_lo_r <= 1'b0; a_s1_5_lo_r <= 1'b0; a_s1_0_lo_r <= 1'b0; a_s1_q_lo_r <= 1'b0; a_s1_cr_lo_r <= 1'b0;
						a_s1_1_hi_r <= 1'b0; a_s1_2_hi_r <= 1'b0; a_s1_3_hi_r <= 1'b0; a_s1_5_hi_r <= 1'b0; a_s1_0_hi_r <= 1'b0; a_s1_q_hi_r <= 1'b0; a_s1_cr_hi_r <= 1'b0;
						a_s2_1_lo_r <= 1'b0; a_s2_2_lo_r <= 1'b0; a_s2_3_lo_r <= 1'b0; a_s2_5_lo_r <= 1'b0; a_s2_0_lo_r <= 1'b0; a_s2_q_lo_r <= 1'b0; a_s2_cr_lo_r <= 1'b0;
						a_s2_1_hi_r <= 1'b0; a_s2_2_hi_r <= 1'b0; a_s2_3_hi_r <= 1'b0; a_s2_5_hi_r <= 1'b0; a_s2_0_hi_r <= 1'b0; a_s2_q_hi_r <= 1'b0; a_s2_cr_hi_r <= 1'b0;
						a_s3_2_lo_r <= 1'b0; a_s3_3_lo_r <= 1'b0; a_s3_5_lo_r <= 1'b0; a_s3_0_lo_r <= 1'b0; a_s3_q_lo_r <= 1'b0; a_s3_cr_lo_r <= 1'b0;
						a_s3_2_hi_r <= 1'b0; a_s3_3_hi_r <= 1'b0; a_s3_5_hi_r <= 1'b0; a_s3_0_hi_r <= 1'b0; a_s3_q_hi_r <= 1'b0; a_s3_cr_hi_r <= 1'b0;
						a_k1_lo_is4_r <= 1'b0; a_k1_hi_is4_r <= 1'b0;
						a_k2_lo_is4_r <= 1'b0; a_k2_hi_is4_r <= 1'b0;
						a_k3_lo_is4_r <= 1'b0; a_k3_hi_is4_r <= 1'b0;
					end else begin
						if (a_k_we_lo0) begin
							a_s1_1_lo_r  <= p_s1_1[LPAIR];
							a_s1_2_lo_r  <= p_s1_2[LPAIR];
							a_s1_3_lo_r  <= p_s1_3[LPAIR];
							a_s1_5_lo_r  <= p_s1_5[LPAIR];
							a_s1_0_lo_r  <= p_s1_0[LPAIR];
							a_s1_q_lo_r  <= p_s1_q[LPAIR];
							a_s1_cr_lo_r <= p_s1_cr[LPAIR];
							a_s2_1_lo_r  <= p_s2_1[LPAIR];
							a_s2_2_lo_r  <= p_s2_2[LPAIR];
							a_s2_3_lo_r  <= p_s2_3[LPAIR];
							a_s2_5_lo_r  <= p_s2_5[LPAIR];
							a_s2_0_lo_r  <= p_s2_0[LPAIR];
						end
						if (a_k_we_lo1) begin
							a_s2_q_lo_r   <= p_s2_q[LPAIR];
							a_s2_cr_lo_r  <= p_s2_cr[LPAIR];
							a_s3_2_lo_r   <= p_s3_2[LPAIR];
							a_s3_3_lo_r   <= p_s3_3[LPAIR];
							a_s3_5_lo_r   <= p_s3_5[LPAIR];
							a_s3_0_lo_r   <= p_s3_0[LPAIR];
							a_s3_q_lo_r   <= p_s3_q[LPAIR];
							a_s3_cr_lo_r  <= p_s3_cr[LPAIR];
							a_k1_lo_is4_r <= p_k1_is4[LPAIR];
							a_k2_lo_is4_r <= p_k2_is4[LPAIR];
							a_k3_lo_is4_r <= p_k3_is4[LPAIR];
						end
						if (a_k_we_hi0) begin
							a_s1_1_hi_r  <= p_s1_1[LPAIR];
							a_s1_2_hi_r  <= p_s1_2[LPAIR];
							a_s1_3_hi_r  <= p_s1_3[LPAIR];
							a_s1_5_hi_r  <= p_s1_5[LPAIR];
							a_s1_0_hi_r  <= p_s1_0[LPAIR];
							a_s1_q_hi_r  <= p_s1_q[LPAIR];
							a_s1_cr_hi_r <= p_s1_cr[LPAIR];
							a_s2_1_hi_r  <= p_s2_1[LPAIR];
							a_s2_2_hi_r  <= p_s2_2[LPAIR];
							a_s2_3_hi_r  <= p_s2_3[LPAIR];
							a_s2_5_hi_r  <= p_s2_5[LPAIR];
							a_s2_0_hi_r  <= p_s2_0[LPAIR];
						end
						if (a_k_we_hi1) begin
							a_s2_q_hi_r   <= p_s2_q[LPAIR];
							a_s2_cr_hi_r  <= p_s2_cr[LPAIR];
							a_s3_2_hi_r   <= p_s3_2[LPAIR];
							a_s3_3_hi_r   <= p_s3_3[LPAIR];
							a_s3_5_hi_r   <= p_s3_5[LPAIR];
							a_s3_0_hi_r   <= p_s3_0[LPAIR];
							a_s3_q_hi_r   <= p_s3_q[LPAIR];
							a_s3_cr_hi_r  <= p_s3_cr[LPAIR];
							a_k1_hi_is4_r <= p_k1_is4[LPAIR];
							a_k2_hi_is4_r <= p_k2_is4[LPAIR];
							a_k3_hi_is4_r <= p_k3_is4[LPAIR];
						end
					end
				end
				wire a_kl1_lo = a_kill_g_1l[lb] && a_k1_lo_is4_r;
				wire a_kl1_hi = a_kill_g_1h[lb] && a_k1_hi_is4_r;
				wire a_kl2_lo = a_kill_g_2l[lb] && a_k2_lo_is4_r;
				wire a_kl2_hi = a_kill_g_2h[lb] && a_k2_hi_is4_r;
				wire a_kl3_lo = a_kill_g_3l[lb] && a_k3_lo_is4_r;
				wire a_kl3_hi = a_kill_g_3h[lb] && a_k3_hi_is4_r;
				wire [15:0] a_ln_h = (lbh == 0) ? {11'd0, a_ln} : 16'd0;
				wire [15:0] a_ln_1, a_ln_2, a_ln_3;
`ifdef SYNTH_KINTEX7
				if (lbh == 0) begin : g_aln_buf
					genvar glnb;
					for (glnb = 0; glnb < 5; glnb = glnb + 1) begin : g_alnb
						(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_aln1 (.I0(a_ln[glnb]), .O(a_ln_1[glnb]));
						(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_aln2 (.I0(a_ln[glnb]), .O(a_ln_2[glnb]));
						(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_aln3 (.I0(a_ln[glnb]), .O(a_ln_3[glnb]));
					end
					assign a_ln_1[15:5] = 11'd0;
					assign a_ln_2[15:5] = 11'd0;
					assign a_ln_3[15:5] = 11'd0;
				end else begin : g_aln_z
					assign a_ln_1 = 16'd0;
					assign a_ln_2 = 16'd0;
					assign a_ln_3 = 16'd0;
				end
`elsif SYNTH_KINTEX_ULTRASCALE
				if (lbh == 0) begin : g_aln_buf
					genvar glnb;
					for (glnb = 0; glnb < 5; glnb = glnb + 1) begin : g_alnb
						assign a_ln_1[glnb] = a_ln[glnb];
						assign a_ln_2[glnb] = a_ln[glnb];
						assign a_ln_3[glnb] = a_ln[glnb];
					end
					assign a_ln_1[15:5] = 11'd0;
					assign a_ln_2[15:5] = 11'd0;
					assign a_ln_3[15:5] = 11'd0;
				end else begin : g_aln_z
					assign a_ln_1 = 16'd0;
					assign a_ln_2 = 16'd0;
					assign a_ln_3 = 16'd0;
				end
`else
				assign a_ln_1 = a_ln_h;
				assign a_ln_2 = a_ln_h;
				assign a_ln_3 = a_ln_h;
`endif

				wire [4:0] b_n1_eq_h, b_n2_eq_h, b_n3_eq_h;
`ifdef SYNTH_KINTEX7
				genvar gneq;
				for (gneq = 0; gneq < 5; gneq = gneq + 1) begin : g_bneq
					(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bn1eq (.I0(b_n1_eq_r[gneq]), .O(b_n1_eq_h[gneq]));
					(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bn2eq (.I0(b_n2_eq_r[gneq]), .O(b_n2_eq_h[gneq]));
					(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bn3eq (.I0(b_n3_eq_r[gneq]), .O(b_n3_eq_h[gneq]));
				end
`else
				assign b_n1_eq_h = b_n1_eq_r;
				assign b_n2_eq_h = b_n2_eq_r;
				assign b_n3_eq_h = b_n3_eq_r;
`endif
				wire [15:0] a_cl_1 = b_n1_eq_h[0] ? a_lidx_r[lb*32 + lbh*16 +: 16] :
					b_n1_eq_h[1] ? a_lidy_r[lb*32 + lbh*16 +: 16] :
					b_n1_eq_h[2] ? a_lidz_r[lb*32 + lbh*16 +: 16] :
					b_n1_eq_h[3] ? a_vtx_r[lb*32 + lbh*16 +: 16] :
					b_n1_eq_h[4] ? a_inst_r[lb*32 + lbh*16 +: 16] :
					a_cl_r[lb*32 + lbh*16 +: 16];
				wire [15:0] a_cl_2 = b_n2_eq_h[0] ? a_lidx_r[lb*32 + lbh*16 +: 16] :
					b_n2_eq_h[1] ? a_lidy_r[lb*32 + lbh*16 +: 16] :
					b_n2_eq_h[2] ? a_lidz_r[lb*32 + lbh*16 +: 16] :
					b_n2_eq_h[3] ? a_vtx_r[lb*32 + lbh*16 +: 16] :
					b_n2_eq_h[4] ? a_inst_r[lb*32 + lbh*16 +: 16] :
					a_cl_r[lb*32 + lbh*16 +: 16];
				wire [15:0] a_cl_3 = b_n3_eq_h[0] ? a_lidx_r[lb*32 + lbh*16 +: 16] :
					b_n3_eq_h[1] ? a_lidy_r[lb*32 + lbh*16 +: 16] :
					b_n3_eq_h[2] ? a_lidz_r[lb*32 + lbh*16 +: 16] :
					b_n3_eq_h[3] ? a_vtx_r[lb*32 + lbh*16 +: 16] :
					b_n3_eq_h[4] ? a_inst_r[lb*32 + lbh*16 +: 16] :
					a_cl_r[lb*32 + lbh*16 +: 16];

				wire [7:0] a_op1_lo_pre =
					(a_s1_1_lo_r ? hold_r1[lb*32 + lbh*16 +: 8] : 8'd0) |
					(a_s1_2_lo_r ? rq_data[lb*32 + lbh*16 +: 8] : 8'd0) |
					(a_s1_3_lo_r ? a_ln_1[0 +: 8]               : 8'd0) |
					(a_s1_5_lo_r ? a_cl_1[7:0]                  : 8'd0) |
					(a_s1_0_lo_r ? a_com1[lbh*16 +: 8]          : 8'd0);
				wire [7:0] a_op1_hi_raw =
					(a_s1_1_hi_r ? hold_r1[lb*32 + lbh*16 + 8 +: 8] : 8'd0) |
					(a_s1_2_hi_r ? rq_data[lb*32 + lbh*16 + 8 +: 8] : 8'd0) |
					(a_s1_3_hi_r ? a_ln_1[8 +: 8]                   : 8'd0) |
					(a_s1_5_hi_r ? a_cl_1[15:8]                     : 8'd0) |
					(a_s1_0_hi_r ? a_com1[lbh*16 + 8 +: 8]          : 8'd0);
				wire a_op1_hi_top = (a_op1_hi_raw[7] & ~((lbh == 0) ? a_clr15_1 : a_clr31_1)) ^ ((lbh == 0) ? a_inv15_1 : a_inv31_1);
				wire [7:0] a_op1_hi_nk = {a_op1_hi_top, a_op1_hi_raw[6:0]};
				assign a_early_va_comb[lb*32 + lbh*16 +: 8]     = a_s1_cr_lo_r ? cr_fmod1_g[(lb * 4) / NPHYS][lbh*16 +: 8]     : (a_s1_q_lo_r ? q_fmod1_g[(lb * 4) / NPHYS][lbh*16 +: 8]     : (a_kl1_lo ? 8'hFF : a_op1_lo_pre));
				assign a_early_va_comb[lb*32 + lbh*16 + 8 +: 8] = a_s1_cr_hi_r ? cr_fmod1_g[(lb * 4) / NPHYS][lbh*16 + 8 +: 8] : (a_s1_q_hi_r ? q_fmod1_g[(lb * 4) / NPHYS][lbh*16 + 8 +: 8] : (a_kl1_hi ? {(lbh == 0) ? a_k15_1 : a_k31_1, 7'h7F} : a_op1_hi_nk));

				wire [7:0] a_op2_lo_pre =
					(a_s2_1_lo_r ? hold_r2[lb*32 + lbh*16 +: 8] : 8'd0) |
					(a_s2_2_lo_r ? rq_data[lb*32 + lbh*16 +: 8] : 8'd0) |
					(a_s2_3_lo_r ? a_ln_2[0 +: 8]               : 8'd0) |
					(a_s2_5_lo_r ? a_cl_2[7:0]                  : 8'd0) |
					(a_s2_0_lo_r ? a_com2[lbh*16 +: 8]          : 8'd0);
				wire [7:0] a_op2_hi_raw =
					(a_s2_1_hi_r ? hold_r2[lb*32 + lbh*16 + 8 +: 8] : 8'd0) |
					(a_s2_2_hi_r ? rq_data[lb*32 + lbh*16 + 8 +: 8] : 8'd0) |
					(a_s2_3_hi_r ? a_ln_2[8 +: 8]                   : 8'd0) |
					(a_s2_5_hi_r ? a_cl_2[15:8]                     : 8'd0) |
					(a_s2_0_hi_r ? a_com2[lbh*16 + 8 +: 8]          : 8'd0);
				wire a_op2_hi_top = (a_op2_hi_raw[7] & ~((lbh == 0) ? a_clr15_2 : a_clr31_2)) ^ ((lbh == 0) ? a_inv15_2 : a_inv31_2);
				wire [7:0] a_op2_hi_nk = {a_op2_hi_top, a_op2_hi_raw[6:0]};
				assign a_early_vb_comb[lb*32 + lbh*16 +: 8]     = a_s2_cr_lo_r ? cr_fmod2_g[(lb * 4) / NPHYS][lbh*16 +: 8]     : (a_s2_q_lo_r ? q_fmod2_g[(lb * 4) / NPHYS][lbh*16 +: 8]     : (a_kl2_lo ? 8'hFF : a_op2_lo_pre));
				assign a_early_vb_comb[lb*32 + lbh*16 + 8 +: 8] = a_s2_cr_hi_r ? cr_fmod2_g[(lb * 4) / NPHYS][lbh*16 + 8 +: 8] : (a_s2_q_hi_r ? q_fmod2_g[(lb * 4) / NPHYS][lbh*16 + 8 +: 8] : (a_kl2_hi ? {(lbh == 0) ? a_k15_2 : a_k31_2, 7'h7F} : a_op2_hi_nk));

				wire [7:0] a_op3_lo_pre =
					(a_s3_2_lo_r ? rq_data[lb*32 + lbh*16 +: 8] : 8'd0) |
					(a_s3_3_lo_r ? a_ln_3[0 +: 8]               : 8'd0) |
					(a_s3_5_lo_r ? a_cl_3[7:0]                  : 8'd0) |
					(a_s3_0_lo_r ? a_com3[lbh*16 +: 8]          : 8'd0);
				wire [7:0] a_op3_hi_raw =
					(a_s3_2_hi_r ? rq_data[lb*32 + lbh*16 + 8 +: 8] : 8'd0) |
					(a_s3_3_hi_r ? a_ln_3[8 +: 8]                   : 8'd0) |
					(a_s3_5_hi_r ? a_cl_3[15:8]                     : 8'd0) |
					(a_s3_0_hi_r ? a_com3[lbh*16 + 8 +: 8]          : 8'd0);
				wire a_op3_hi_top = (a_op3_hi_raw[7] & ~((lbh == 0) ? a_clr15_3 : a_clr31_3)) ^ ((lbh == 0) ? a_inv15_3 : a_inv31_3);
				wire [7:0] a_op3_hi_nk = {a_op3_hi_top, a_op3_hi_raw[6:0]};
				assign a_early_vc_comb[lb*32 + lbh*16 +: 8]     = a_s3_cr_lo_r ? cr_fmod3_g[(lb * 4) / NPHYS][lbh*16 +: 8]     : (a_s3_q_lo_r ? q_fmod3_g[(lb * 4) / NPHYS][lbh*16 +: 8]     : (a_kl3_lo ? 8'hFF : a_op3_lo_pre));
				assign a_early_vc_comb[lb*32 + lbh*16 + 8 +: 8] = a_s3_cr_hi_r ? cr_fmod3_g[(lb * 4) / NPHYS][lbh*16 + 8 +: 8] : (a_s3_q_hi_r ? q_fmod3_g[(lb * 4) / NPHYS][lbh*16 + 8 +: 8] : (a_kl3_hi ? {(lbh == 0) ? a_k15_3 : a_k31_3, 7'h7F} : a_op3_hi_nk));

				(* shreg_extract = "no", dont_touch = "true" *) reg [15:0] b_va_h, b_vb_h, b_vc_h;
				(* shreg_extract = "no", dont_touch = "true" *) reg [15:0] hold_r1_h, hold_r2_h;
				wire b_va_we_0, b_va_we_1, b_vb_we_0, b_vb_we_1, b_vc_we_0, b_vc_we_1;
`ifdef SYNTH_KINTEX7
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bva0 (.I0(a_stgb_en_g[lb]), .O(b_va_we_0));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bva1 (.I0(a_stgb_en_g[lb]), .O(b_va_we_1));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bvb0 (.I0(a_stgb_en_g[lb]), .O(b_vb_we_0));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bvb1 (.I0(a_stgb_en_g[lb]), .O(b_vb_we_1));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bvc0 (.I0(a_stgb_en_g[lb]), .O(b_vc_we_0));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bvc1 (.I0(a_stgb_en_g[lb]), .O(b_vc_we_1));
`else
				assign b_va_we_0  = a_stgb_en_g[lb] && en_post_opd4[lbh*6 + 0];
				assign b_va_we_1  = a_stgb_en_g[lb] && en_post_opd4[lbh*6 + 1];
				assign b_vb_we_0  = a_stgb_en_g[lb] && en_post_opd4[lbh*6 + 2];
				assign b_vb_we_1  = a_stgb_en_g[lb] && en_post_opd4[lbh*6 + 3];
				assign b_vc_we_0  = a_stgb_en_g[lb] && en_post_opd4[lbh*6 + 4];
				assign b_vc_we_1  = a_stgb_en_g[lb] && en_post_opd4[lbh*6 + 5];
`endif
				wire hold1_we_0 = a_hold_en_g[lb] && en_post_opd4[12 + lbh*2 + 0];
				wire hold1_we_1 = a_hold_en_g[lb] && en_post_opd4[12 + lbh*2 + 1];
				wire hold2_we_0 = a_hold_en_g[lb] && en_post_opd5[12 + lbh*2 + 0];
				wire hold2_we_1 = a_hold_en_g[lb] && en_post_opd5[12 + lbh*2 + 1];

			always @(posedge clk or posedge rst_p) begin
					if (rst_p) begin
						b_va_h <= 16'd0;
						b_vb_h <= 16'd0;
						b_vc_h <= 16'd0;
						hold_r1_h <= 16'd0;
						hold_r2_h <= 16'd0;
					end else begin
						if (b_va_we_0)  b_va_h[7:0]     <= a_early_va_comb[lb*32 + lbh*16 +: 8];
						if (b_va_we_1)  b_va_h[15:8]    <= a_early_va_comb[lb*32 + lbh*16 + 8 +: 8];
						if (b_vb_we_0)  b_vb_h[7:0]     <= a_early_vb_comb[lb*32 + lbh*16 +: 8];
						if (b_vb_we_1)  b_vb_h[15:8]    <= a_early_vb_comb[lb*32 + lbh*16 + 8 +: 8];
						if (b_vc_we_0)  b_vc_h[7:0]     <= a_early_vc_comb[lb*32 + lbh*16 +: 8];
						if (b_vc_we_1)  b_vc_h[15:8]    <= a_early_vc_comb[lb*32 + lbh*16 + 8 +: 8];
						if (hold1_we_0) hold_r1_h[7:0]  <= r_data[lb*32 + lbh*16 +: 8];
						if (hold1_we_1) hold_r1_h[15:8] <= r_data[lb*32 + lbh*16 + 8 +: 8];
						if (hold2_we_0) hold_r2_h[7:0]  <= r_data[DW + lb*32 + lbh*16 +: 8];
						if (hold2_we_1) hold_r2_h[15:8] <= r_data[DW + lb*32 + lbh*16 + 8 +: 8];
					end
				end
				assign b_early_va[lb*32 + lbh*16 +: 16] = b_va_h;
				assign b_early_vb[lb*32 + lbh*16 +: 16] = b_vb_h;
				assign b_early_vc[lb*32 + lbh*16 +: 16] = b_vc_h;
				assign hold_r1[lb*32 + lbh*16 +: 16] = hold_r1_h;
				assign hold_r2[lb*32 + lbh*16 +: 16] = hold_r2_h;
			end
		end
	endgenerate

	wire [159:0] q_info_b1 = {q_info[159:106], q_kind_b1, q_info[103:0]};
	wire [159:0] q_info_b2 = {q_info[159:106], q_kind_b2, q_info[103:0]};
	wire [159:0] q_info_b3 = {q_info[159:106], q_kind_b3, q_info[103:0]};
	wire [7:0] a_cval1_next_lo_b0_l = opc_spec_lo_b0(a_n1_opc_0,  a_warp, q_info_b1, qi_front_1a, q_ext[30:16]);
	wire [7:0] a_cval1_next_lo_b0_h = opc_spec_lo_b0(a_n1_opc_0h, a_warp, q_info_b1, qi_front_1a, q_ext[30:16]);
	wire [7:0] a_cval1_next_lo_b0   = {a_cval1_next_lo_b0_h[7:4], a_cval1_next_lo_b0_l[3:0]};
	wire [7:0] a_cval1_next_lo_b1_l = opc_spec_lo_b1(a_n1_opc_1,   a_warp, q_info_b1, qi_front_1a, q_ext[30:16]);
	wire [7:0] a_cval1_next_lo_b1_h = opc_spec_lo_b1(a_n1_opc_1_h, a_warp, q_info_b1, qi_front_1a, q_ext[30:16]);
	wire [7:0] a_cval1_next_lo_b1   = {a_cval1_next_lo_b1_h[7:4], a_cval1_next_lo_b1_l[3:0]};
	wire [7:0] a_cval1_next_hi_b0 = opc_spec_hi_b0(a_n1_opc_2, a_warp, q_info_b1, qi_front_1b);
	wire [7:0] a_cval1_next_hi_b1 = opc_spec_hi_b1(a_n1_opc_3, a_warp, q_info_b1, qi_front_1b);
	wire [15:0] a_cval1_next_lo = {a_cval1_next_lo_b1, a_cval1_next_lo_b0};
	wire [15:0] a_cval1_next_hi = {a_cval1_next_hi_b1, a_cval1_next_hi_b0};

	wire [7:0] a_cval2_next_lo_b0_l = opc_spec_lo_b0(a_n2_opc_0,  a_warp, q_info_b2, qi_front_2a, q_ext[30:16]);
	wire [7:0] a_cval2_next_lo_b0_h = opc_spec_lo_b0(a_n2_opc_0h, a_warp, q_info_b2, qi_front_2a, q_ext[30:16]);
	wire [7:0] a_cval2_next_lo_b0   = {a_cval2_next_lo_b0_h[7:4], a_cval2_next_lo_b0_l[3:0]};
	wire [7:0] a_cval2_next_lo_b1_l = opc_spec_lo_b1(a_n2_opc_1,   a_warp, q_info_b2, qi_front_2a, q_ext[30:16]);
	wire [7:0] a_cval2_next_lo_b1_h = opc_spec_lo_b1(a_n2_opc_1_h, a_warp, q_info_b2, qi_front_2a, q_ext[30:16]);
	wire [7:0] a_cval2_next_lo_b1   = {a_cval2_next_lo_b1_h[7:4], a_cval2_next_lo_b1_l[3:0]};
	wire [7:0] a_cval2_next_hi_b0 = opc_spec_hi_b0(a_n2_opc_2, a_warp, q_info_b2, qi_front_2b);
	wire [7:0] a_cval2_next_hi_b1 = opc_spec_hi_b1(a_n2_opc_3, a_warp, q_info_b2, qi_front_2b);
	wire [15:0] a_cval2_next_lo = {a_cval2_next_lo_b1, a_cval2_next_lo_b0};
	wire [15:0] a_cval2_next_hi = {a_cval2_next_hi_b1, a_cval2_next_hi_b0};

	wire [7:0] a_cval3_next_lo_b0_l = opc_spec_lo_b0(a_n3_opc_0,  a_warp, q_info_b3, qi_front_3a, q_ext[30:16]);
	wire [7:0] a_cval3_next_lo_b0_h = opc_spec_lo_b0(a_n3_opc_0h, a_warp, q_info_b3, qi_front_3a, q_ext[30:16]);
	wire [7:0] a_cval3_next_lo_b0   = {a_cval3_next_lo_b0_h[7:4], a_cval3_next_lo_b0_l[3:0]};
	wire [7:0] a_cval3_next_lo_b1_l = opc_spec_lo_b1(a_n3_opc_1,   a_warp, q_info_b3, qi_front_3a, q_ext[30:16]);
	wire [7:0] a_cval3_next_lo_b1_h = opc_spec_lo_b1(a_n3_opc_1_h, a_warp, q_info_b3, qi_front_3a, q_ext[30:16]);
	wire [7:0] a_cval3_next_lo_b1 = {a_cval3_next_lo_b1_h[7:4], a_cval3_next_lo_b1_l[3:0]};
	wire [7:0] a_cval3_next_hi_b0 = opc_spec_hi_b0(a_n3_opc_2, a_warp, q_info_b3, qi_front_3b);
	wire [7:0] a_cval3_next_hi_b1 = opc_spec_hi_b1(a_n3_opc_3, a_warp, q_info_b3, qi_front_3b);
	wire [15:0] a_cval3_next_lo = {a_cval3_next_lo_b1, a_cval3_next_lo_b0};
	wire [15:0] a_cval3_next_hi = {a_cval3_next_hi_b1, a_cval3_next_hi_b0};
	wire [31:0] a_cval1_next = {a_cval1_next_hi, a_cval1_next_lo};
	wire [31:0] a_cval2_next = {a_cval2_next_hi, a_cval2_next_lo};
	wire [31:0] a_cval3_next = {a_cval3_next_hi, a_cval3_next_lo};
	wire [UOP_W-1:0] b_uop_next = (REG_IO != 0) ?
		(a_uop | ({{(UOP_W-1){1'b0}}, a_pass_out} << (ATG_UOP_OP + ATG_TEX_PASS2))) :
		a_uop;

	(* keep = "true" *) wire b_urf1_w0 = ((a_k1_r == 3'd1) || a_rmode_pass_r_b) && !a_needs_step1_urf1;
	(* keep = "true" *) wire b_urf1_w1 = ((a_k1_r == 3'd1) || a_rmode_pass_r_b) && !a_needs_step1_urf1;
	(* keep = "true" *) wire b_urf1_w2 = ((a_k1_r == 3'd1) || a_rmode_pass_r_b) && !a_needs_step1_urf1;
	(* keep = "true" *) wire b_urf1_w3 = ((a_k1_r == 3'd1) || a_rmode_pass_r_b) && !a_needs_step1_urf1;
	(* keep = "true" *) wire b_urf1_w4 = ((a_k1_r == 3'd1) || a_rmode_pass_r_b) && !a_needs_step1_urf1;
	(* keep = "true" *) wire b_urf1_w5 = ((a_k1_r == 3'd1) || a_rmode_pass_r_b) && !a_needs_step1_urf1;
	(* keep = "true" *) wire b_urf1_w6 = ((a_k1_r == 3'd1) || a_rmode_pass_r_b) && !a_needs_step1_urf1;
	(* keep = "true" *) wire b_urf1_w7 = ((a_k1_r == 3'd1) || a_rmode_pass_r_b) && !a_needs_step1_urf1;
	(* keep = "true" *) wire b_urf2_w0 = ((a_k2_r == 3'd1) || a_rmode_pass_r_b || a_texsz_rmode) && !a_needs_step1_urf2;
	(* keep = "true" *) wire b_urf2_w1 = ((a_k2_r == 3'd1) || a_rmode_pass_r_b || a_texsz_rmode) && !a_needs_step1_urf2;
	(* keep = "true" *) wire b_urf2_w2 = ((a_k2_r == 3'd1) || a_rmode_pass_r_b || a_texsz_rmode) && !a_needs_step1_urf2;
	(* keep = "true" *) wire b_urf2_w3 = ((a_k2_r == 3'd1) || a_rmode_pass_r_b || a_texsz_rmode) && !a_needs_step1_urf2;
	(* keep = "true" *) wire b_urf2_w4 = ((a_k2_r == 3'd1) || a_rmode_pass_r_b || a_texsz_rmode) && !a_needs_step1_urf2;
	(* keep = "true" *) wire b_urf2_w5 = ((a_k2_r == 3'd1) || a_rmode_pass_r_b || a_texsz_rmode) && !a_needs_step1_urf2;
	(* keep = "true" *) wire b_urf2_w6 = ((a_k2_r == 3'd1) || a_rmode_pass_r_b || a_texsz_rmode) && !a_needs_step1_urf2;
	(* keep = "true" *) wire b_urf2_w7 = ((a_k2_r == 3'd1) || a_rmode_pass_r_b || a_texsz_rmode) && !a_needs_step1_urf2;
	(* keep = "true" *) wire b_urf3_w0 = (a_k3_r == 3'd1);
	(* keep = "true" *) wire b_urf3_w1 = (a_k3_r == 3'd1);
	(* keep = "true" *) wire b_urf3_w2 = (a_k3_r == 3'd1);
	(* keep = "true" *) wire b_urf3_w3 = (a_k3_r == 3'd1);
	(* keep = "true" *) wire b_urf3_w4 = (a_k3_r == 3'd1);
	(* keep = "true" *) wire b_urf3_w5 = (a_k3_r == 3'd1);
	(* keep = "true" *) wire b_urf3_w6 = (a_k3_r == 3'd1);
	(* keep = "true" *) wire b_urf3_w7 = (a_k3_r == 3'd1);
	wire a_grp_ce_0, a_grp_ce_1, a_grp_ce_2, a_grp_ce_3;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_agce0 (.I0(a_adv_2 && en_post_opd8[9]  && !(a_needs_step1_ctl && !a_step_en_a && en_post_opd14[4]) && !(a_wide_b && !a_pass_ctl   && en_post_opd11[8])  && !(a_extra_pass && !a_rmode_pass_r)), .O(a_grp_ce_0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_agce1 (.I0(a_adv_2 && en_post_opd15[12] && !(a_needs_step1_ctl && !a_step_en_e && en_post_opd16[14]) && !(a_wide_b && !a_pass_ctl   && en_post_opd15[13]) && !(a_extra_pass && !a_rmode_pass_r)), .O(a_grp_ce_1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_agce2 (.I0(a_adv_2 && en_post_opd8[10] && !(a_needs_step1_ctl && !a_step_en_f && en_post_opd14[5]) && !(a_wide_c && !a_pass_ctl_b && en_post_opd11[9])  && !(a_extra_pass && !a_rmode_pass_r)), .O(a_grp_ce_2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_agce3 (.I0(a_adv_2 && en_post_opd8[12] && !(a_needs_step1_ctl && !a_step_en_d && en_post_opd14[6]) && !(a_wide_c && !a_pass_ctl_b && en_post_opd11[10]) && !(a_extra_pass && !a_rmode_pass_r)), .O(a_grp_ce_3));
`else
	assign a_grp_ce_0 = a_adv_2 && en_post_opd8[9]  && !(a_needs_step1 && !a_step_en_a && en_post_opd14[4]) && !(a_wide_b && !a_pass_ctl   && en_post_opd11[8])  && !(a_extra_pass && !a_rmode_pass_r);
	assign a_grp_ce_1 = a_adv_2 && en_post_opd15[12] && !(a_needs_step1 && !a_step_en_e && en_post_opd16[14]) && !(a_wide_b && !a_pass_ctl   && en_post_opd15[13]) && !(a_extra_pass && !a_rmode_pass_r);
	assign a_grp_ce_2 = a_adv_2 && en_post_opd8[10] && !(a_needs_step1 && !a_step_en_f && en_post_opd14[5]) && !(a_wide_c && !a_pass_ctl_b && en_post_opd11[9])  && !(a_extra_pass && !a_rmode_pass_r);
	assign a_grp_ce_3 = a_adv_2 && en_post_opd8[12] && !(a_needs_step1 && !a_step_en_d && en_post_opd14[6]) && !(a_wide_c && !a_pass_ctl_b && en_post_opd11[10]) && !(a_extra_pass && !a_rmode_pass_r);
`endif
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			en_post_opd0 <= 16'd0;
			en_post_opd1 <= 16'd0;
			en_post_opd2 <= 16'd0;
			en_post_opd3 <= 16'd0;
			en_post_opd4 <= 16'd0;
			en_post_opd5 <= 16'd0;
			en_post_opd6 <= 16'd0;
			en_post_opd7 <= 16'd0;
			en_post_opd8 <= 16'd0;
			en_post_opd9 <= 16'd0;
			en_post_opd10 <= 16'd0;
			en_post_opd11 <= 16'd0;
			en_post_opd12 <= 16'd0;
			en_post_opd13 <= 16'd0;
			en_post_opd14 <= 16'd0;
			en_post_opd15 <= 16'd0;
			en_post_opd16 <= 16'd0;
			a_pair_ctl_r     <= 1'b0;
			a_pair_ctl_b_r   <= 1'b0;
			a_pair_ctl_c_r   <= 1'b0;
			a_pair_ctl_d_r   <= 1'b0;
			a_pair_ctl_e_r   <= 1'b0;
			a_pair_n3_r      <= 1'b0;
			a_pair_n3_b_r    <= 1'b0;
			a_pair_n3_cr_r   <= 1'b0;
			a_pair_n3_opc0_r <= 1'b0;
			a_pair_n3_opc1_r <= 1'b0;
			a_unit_cr_r  <= 4'd0; a_unit_e0_r <= 4'd0; a_unit_e1_r <= 4'd0; a_unit_rdy_r <= 4'd0;
			a_mods_cr_r  <= 6'd0; a_mods_e0_r <= 6'd0; a_mods_e1_r <= 6'd0;
			a_clr31_1_cr_r <= 1'b0; a_inv31_1_cr_r <= 1'b0; a_clr15_1_cr_r <= 1'b0; a_inv15_1_cr_r <= 1'b0;
			a_clr31_2_cr_r <= 1'b0; a_inv31_2_cr_r <= 1'b0; a_clr15_2_cr_r <= 1'b0; a_inv15_2_cr_r <= 1'b0;
			a_clr31_3_cr_r <= 1'b0; a_inv31_3_cr_r <= 1'b0; a_clr15_3_cr_r <= 1'b0; a_inv15_3_cr_r <= 1'b0;
			a_clr31_1_g_r <= 4'd0; a_inv31_1_g_r <= 4'd0; a_clr15_1_g_r <= 4'd0; a_inv15_1_g_r <= 4'd0; a_k31_1_g_r <= 4'd0; a_k15_1_g_r <= 4'd0;
			a_clr31_2_g_r <= 4'd0; a_inv31_2_g_r <= 4'd0; a_clr15_2_g_r <= 4'd0; a_inv15_2_g_r <= 4'd0; a_k31_2_g_r <= 4'd0; a_k15_2_g_r <= 4'd0;
			a_clr31_3_g_r <= 4'd0; a_inv31_3_g_r <= 4'd0; a_clr15_3_g_r <= 4'd0; a_inv15_3_g_r <= 4'd0; a_k31_3_g_r <= 4'd0; a_k15_3_g_r <= 4'd0;
			a_kp1_0_g_r <= 24'd0; a_kp1_1_g_r <= 24'd0; a_kp2_g_r <= 24'd0; a_kp3_0_g_r <= 24'd0; a_kp3_1_g_r <= 24'd0;
			a_pass_r1_g_r <= 4'd0;
			a_pass_r1_1_r <= 4'd0;
			a_pass_r1_3_r <= 4'd0;
			a_grp_m_r <= {GRP_W{1'b0}};
			a_grp_b_r <= {GRP_W{1'b0}};
			a_grp_base_cl_r <= 5'd0;
			a_grp_base_e0_r <= 5'd0;
			a_grp_base_e1_r <= 5'd0;
			a_cval1_r <= 32'd0;
			a_cval2_r <= 32'd0;
			a_cval3_r <= 32'd0;
			b_rdy_oh_r <= 13'd0;
			b_valid_last_r <= 1'b0;
			a_act <= 1'b0;
			{a_act_b0, a_act_b1, a_act_b2, a_act_b3} <= 4'b0000;
			b_valid <= 1'b0;
			b_unit_r <= 4'd0;
			b_sg_last_r <= 1'b0;
			a_warp <= {WARP_W{1'b0}};
			a_rf_warp_r <= {WARP_W{1'b0}};
			a_pc <= 16'd0;
			a_uop <= {UOP_W{1'b0}};
			a_uses_lid_r <= 1'b0;
			a_sbe <= {(SBE_W+1){1'b0}};
			a_grp <= {GRP_W{1'b0}};
			a_grp_oh_r <= {{(G-1){1'b0}}, 1'b1};
			a_grp_oh_ex_r <= {{(G-1){1'b0}}, 1'b1};
			a_grp_oh_kl_r <= {{(G-1){1'b0}}, 1'b1};
			a_grp_oh_cv_r <= {{(G-1){1'b0}}, 1'b1};
			a_rf_grp_r <= {GRP_W{1'b0}};
			a_step <= 1'b0;
			a_rmode_pass_r <= 1'b0;
			a_rmode_pass_r_b <= 1'b0;
			a_pass_ctl <= 1'b0;
			a_pass_ctl_b <= 1'b0;
			a_pass_r1_lo <= 1'b0;
			a_pass_r1_hi <= 1'b0;
			a_pass_r1_n3 <= 1'b0;
			a_pass_out <= 1'b0;
			a_wait <= 1'b0;
			a_wait_b <= 1'b0;
			{a_wait_last, a_wait_last_b, a_wait_last_c, a_wait_last_d, a_wait_last_e} <= 5'b00000;
			a_lid_run <= 1'b0;
			a_lid_done <= 1'b0;
			a_lid_cnt <= 4'd0;
			a_lid_run_b <= {NPHYS{1'b0}};
			a_lid_cnt_hi_b <= {NPHYS{1'b0}};
			a_lid_p0_end_b <= {NPHYS{1'b0}};
			a_lid_p0_end_b1 <= {NPHYS{1'b0}};
			a_lid_p0_end_b2 <= {NPHYS{1'b0}};
			a_lid_p1_end_b <= {NPHYS{1'b0}};
			a_act_pre_r <= 8'd0;
			a_wait_pre_r <= 8'd0;
			a_act_ren_r <= 4'd0;
			a_wait_ren_r <= 4'd0;
			a_q_warp_rep_r <= {(WARP_W*4){1'b0}};
			a_rf_r1_r <= 6'd0;
			a_rf_r2_r <= 6'd0;
			a_cr_r3_r <= 5'd0;
			a_rs1_p1_r <= 7'd0;
			a_rs3_p1_r <= 7'd0;
			b_pass <= 1'b0;
			b_step1 <= 1'b0;
			b_n1 <= 7'd0;
			b_n2 <= 7'd0;
			b_n3 <= 7'd0;
			b_n1_eq_r <= 5'd0;
			b_n2_eq_r <= 5'd0;
			b_n3_eq_r <= 5'd0;
			b_is_gpr1 <= 1'b0;
			b_is_gpr2 <= 1'b0;
			b_is_gpr3 <= 1'b0;
			b_hit_rf_1 <= 1'b0;
			b_hit_rf_2 <= 1'b0;
			b_hit_rf_3 <= 1'b0;
			b_hit_alu_ex4_1 <= 1'b0;
			b_hit_alu_ex4_2 <= 1'b0;
			b_hit_alu_ex4_3 <= 1'b0;
			b_hit_alu_ex5_1 <= 1'b0;
			b_hit_alu_ex5_2 <= 1'b0;
			b_hit_alu_ex5_3 <= 1'b0;
			b_last <= 1'b0;
			b_warp <= {WARP_W{1'b0}};
			b_q_info <= 160'd0;
			b_q_ext <= 32'd0;
			b_pc <= 16'd0;
			b_uop <= {UOP_W{1'b0}};
			b_uop_pt <= {UOP_W{1'b0}};
			b_uop_fp <= {UOP_W{1'b0}};
			b_uop_ln <= {UOP_W{1'b0}};
			b_sbe <= {(SBE_W+1){1'b0}};
			b_grp <= {GRP_W{1'b0}};
			a_k1_r <= 3'd0;
			a_k2_r <= 3'd0;
			a_k3_r <= 3'd0;
			a_cov_g_r <= {NPHYS{1'b0}};
			a_info_r <= 32'd0;
			b_use_rf1 <= 1'b0;
			b_use_rf2 <= 1'b0;
			b_use_rf3 <= 1'b0;
			b_use_rf1_rep <= {(NPHYS*4){1'b0}};
			b_use_rf2_rep <= {(NPHYS*4){1'b0}};
			b_use_rf3_rep <= {(NPHYS*4){1'b0}};
			b_clr31_1 <= 1'b0; b_inv31_1 <= 1'b0; b_clr15_1 <= 1'b0; b_inv15_1 <= 1'b0;
			b_clr31_2 <= 1'b0; b_inv31_2 <= 1'b0; b_clr15_2 <= 1'b0; b_inv15_2 <= 1'b0;
			b_clr31_3 <= 1'b0; b_inv31_3 <= 1'b0; b_clr15_3 <= 1'b0; b_inv15_3 <= 1'b0;
			b_mask_r <= {(2*NPHYS){1'b0}};
			b_info_r <= 32'd0;
		end else begin
			en_post_opd0 <= 16'hFFFF;
			en_post_opd1 <= 16'hFFFF;
			en_post_opd2 <= 16'hFFFF;
			en_post_opd3 <= 16'hFFFF;
			en_post_opd4 <= 16'hFFFF;
			en_post_opd5 <= 16'hFFFF;
			en_post_opd6 <= 16'hFFFF;
			en_post_opd7 <= 16'hFFFF;
			en_post_opd8 <= 16'hFFFF;
			en_post_opd9 <= 16'hFFFF;
			en_post_opd10 <= 16'hFFFF;
			en_post_opd11 <= 16'hFFFF;
			en_post_opd12 <= 16'hFFFF;
			en_post_opd13 <= 16'hFFFF;
			en_post_opd14 <= 16'hFFFF;
			en_post_opd15 <= 16'hFFFF;
			en_post_opd16 <= 16'hFFFF;
			if (a_pre_we_0) a_cval1_r[15:0]  <= a_cval1_next[15:0];
			if (a_pre_we_1) a_cval1_r[31:16] <= a_cval1_next[31:16];
			if (a_pre_we_2) a_cval2_r[15:0]  <= a_cval2_next[15:0];
			if (a_pre_we_3) a_cval2_r[31:16] <= a_cval2_next[31:16];
			if (a_pre_we_4) a_cval3_r[15:0]  <= a_cval3_next[15:0];
			if (a_pre_we_5) a_cval3_r[31:16] <= a_cval3_next[31:16];

			if (b_adv && !a_wait_b) begin
				b_rdy_oh_r <= 13'd0;
				b_valid_last_r <= 1'b0;
			end else if (b_ctl_we_0) begin
				b_rdy_oh_r <= {
					(a_unit_rdy == 4'd13),
					(a_last_b && (a_unit_rdy == ATG_UNIT_LANE) && (a_op == ATG_LANE_SHFL || a_op == ATG_LANE_VOTE || a_op == ATG_LANE_BALLOT)),
					(a_unit_rdy == 4'd11),
					(a_unit_rdy == 4'd10),
					(a_unit_rdy == 4'd9),
					(a_unit_rdy == 4'd8),
					(a_unit_rdy == 4'd7),
					(a_unit_rdy == 4'd6),
					(a_unit_rdy == 4'd5),
					(a_unit_rdy == 4'd4),
					(a_unit_rdy == 4'd3),
					(a_unit_rdy == 4'd2),
					(a_unit_rdy == 4'd1)
				};
				b_valid_last_r <= a_last_b;
			end

			if (a_pre_we_6) begin
				a_k1_r <= a_k1_pre;
				a_k2_r <= a_k2_pre;
				a_k3_r <= a_k3_pre;
			end
			if (a_pre_we_7a) begin
				a_cov_g_r <= a_cov_g;
			end
			if (a_pre_we_7b)
				a_info_r[15:0]  <= q_info[ATG_WI_SEQ +: 16];
			if (a_pre_we_7c)
				a_info_r[31:16] <= {13'd0, q_info[ATG_WI_FRONT], q_info[ATG_WI_KIND +: 2]};
			if (REG_IO == 0 && b_adv && a_adv && a_step_done) begin
				b_q_info <= q_info;
				b_q_ext  <= q_ext;
			end
			if (b_ctl_we_1)  b_pc <= a_pc;
			if (b_ctl_we_2)  b_uop[15:0]  <= b_uop_next[15:0];
			if (b_ctl_we_3)  b_uop[31:16] <= b_uop_next[31:16];
			if (b_ctl_we_4)  b_uop[47:32] <= b_uop_next[47:32];
			if (b_ctl_we_5)  b_uop[63:48] <= b_uop_next[63:48];
			if (b_ctl_we_6)  b_uop[79:64] <= b_uop_next[79:64];
			if (b_ctl_we_7)  b_uop[95:80] <= b_uop_next[95:80];
			if (b_ctl_we_pt[2]) b_uop_pt[15:0]  <= b_uop_next[15:0];
			if (b_ctl_we_pt[3]) b_uop_pt[31:16] <= b_uop_next[31:16];
			if (b_ctl_we_pt[4]) b_uop_pt[47:32] <= b_uop_next[47:32];
			if (b_ctl_we_pt[5]) b_uop_pt[63:48] <= b_uop_next[63:48];
			if (b_ctl_we_pt[6]) b_uop_pt[79:64] <= b_uop_next[79:64];
			if (b_ctl_we_pt[7]) b_uop_pt[95:80] <= b_uop_next[95:80];
			if (b_ctl_we_fp[2]) b_uop_fp[15:0]  <= b_uop_next[15:0];
			if (b_ctl_we_fp[3]) b_uop_fp[31:16] <= b_uop_next[31:16];
			if (b_ctl_we_fp[4]) b_uop_fp[47:32] <= b_uop_next[47:32];
			if (b_ctl_we_fp[5]) b_uop_fp[63:48] <= b_uop_next[63:48];
			if (b_ctl_we_fp[6]) b_uop_fp[79:64] <= b_uop_next[79:64];
			if (b_ctl_we_fp[7]) b_uop_fp[95:80] <= b_uop_next[95:80];
			if (b_ctl_we_ln[2]) b_uop_ln[15:0]  <= b_uop_next[15:0];
			if (b_ctl_we_ln[3]) b_uop_ln[31:16] <= b_uop_next[31:16];
			if (b_ctl_we_ln[4]) b_uop_ln[47:32] <= b_uop_next[47:32];
			if (b_ctl_we_ln[5]) b_uop_ln[63:48] <= b_uop_next[63:48];
			if (b_ctl_we_ln[6]) b_uop_ln[79:64] <= b_uop_next[79:64];
			if (b_ctl_we_ln[7]) b_uop_ln[95:80] <= b_uop_next[95:80];
			if (b_ctl_we_pt[8]) b_uop_pt[UOP_W-1:96] <= b_uop_next[UOP_W-1:96];
			if (b_ctl_we_fp[8]) b_uop_fp[UOP_W-1:96] <= b_uop_next[UOP_W-1:96];
			if (b_ctl_we_ln[8]) b_uop_ln[UOP_W-1:96] <= b_uop_next[UOP_W-1:96];
			if (b_ctl_we_8)
				b_uop[111:96] <= b_uop_next[111:96];
			if (b_ctl_we_8_hi) begin
				if (UOP_W > 112)
					b_uop[UOP_W-1:112] <= b_uop_next[UOP_W-1:112];
				b_warp <= a_warp;
				b_grp <= a_grp_b_r;
			end
			if (b_ctl_we_9) begin
				b_unit_r <= a_unit;
				b_sg_last_r <= a_last_b && (a_unit == ATG_UNIT_LANE) &&
					(a_op == ATG_LANE_SHFL || a_op == ATG_LANE_VOTE || a_op == ATG_LANE_BALLOT);
				b_sbe <= a_sbe;
				b_pass <= a_pass_out;
				b_last <= a_last_b;
				b_step1 <= a_needs_step1;
				b_use_rf1 <= ((a_k1_r == 3'd1) || a_rmode_pass_r_b) && !a_needs_step1_urf1;
				b_use_rf2 <= ((a_k2_r == 3'd1) || a_rmode_pass_r_b || a_texsz_rmode) && !a_needs_step1_urf2;
				b_use_rf3 <= (a_k3_r == 3'd1);
			end
			if (b_ctl_we_9a) begin
				b_use_rf1_rep[NPHYS*1/2-1:0]         <= {(NPHYS/2){b_urf1_w0}};
				b_use_rf1_rep[NPHYS*1-1:NPHYS*1/2]   <= {(NPHYS/2){b_urf1_w1}};
				b_use_rf1_rep[NPHYS*3/2-1:NPHYS*1]   <= {(NPHYS/2){b_urf1_w2}};
				b_use_rf1_rep[NPHYS*2-1:NPHYS*3/2]   <= {(NPHYS/2){b_urf1_w3}};
			end
			if (b_ctl_we_9b) begin
				b_use_rf1_rep[NPHYS*5/2-1:NPHYS*2]   <= {(NPHYS/2){b_urf1_w4}};
				b_use_rf1_rep[NPHYS*3-1:NPHYS*5/2]   <= {(NPHYS/2){b_urf1_w5}};
				b_use_rf1_rep[NPHYS*7/2-1:NPHYS*3]   <= {(NPHYS/2){b_urf1_w6}};
				b_use_rf1_rep[NPHYS*4-1:NPHYS*7/2]   <= {(NPHYS/2){b_urf1_w7}};
			end
			if (b_ctl_we_9c) begin
				b_use_rf2_rep[NPHYS*1/2-1:0]         <= {(NPHYS/2){b_urf2_w0}};
				b_use_rf2_rep[NPHYS*1-1:NPHYS*1/2]   <= {(NPHYS/2){b_urf2_w1}};
				b_use_rf2_rep[NPHYS*3/2-1:NPHYS*1]   <= {(NPHYS/2){b_urf2_w2}};
				b_use_rf2_rep[NPHYS*2-1:NPHYS*3/2]   <= {(NPHYS/2){b_urf2_w3}};
			end
			if (b_ctl_we_9d) begin
				b_use_rf2_rep[NPHYS*5/2-1:NPHYS*2]   <= {(NPHYS/2){b_urf2_w4}};
				b_use_rf2_rep[NPHYS*3-1:NPHYS*5/2]   <= {(NPHYS/2){b_urf2_w5}};
				b_use_rf2_rep[NPHYS*7/2-1:NPHYS*3]   <= {(NPHYS/2){b_urf2_w6}};
				b_use_rf2_rep[NPHYS*4-1:NPHYS*7/2]   <= {(NPHYS/2){b_urf2_w7}};
			end
			if (b_ctl_we_9e) begin
				b_use_rf3_rep[NPHYS*1/2-1:0]         <= {(NPHYS/2){b_urf3_w0}};
				b_use_rf3_rep[NPHYS*1-1:NPHYS*1/2]   <= {(NPHYS/2){b_urf3_w1}};
				b_use_rf3_rep[NPHYS*3/2-1:NPHYS*1]   <= {(NPHYS/2){b_urf3_w2}};
				b_use_rf3_rep[NPHYS*2-1:NPHYS*3/2]   <= {(NPHYS/2){b_urf3_w3}};
			end
			if (b_ctl_we_9f) begin
				b_use_rf3_rep[NPHYS*5/2-1:NPHYS*2]   <= {(NPHYS/2){b_urf3_w4}};
				b_use_rf3_rep[NPHYS*3-1:NPHYS*5/2]   <= {(NPHYS/2){b_urf3_w5}};
				b_use_rf3_rep[NPHYS*7/2-1:NPHYS*3]   <= {(NPHYS/2){b_urf3_w6}};
				b_use_rf3_rep[NPHYS*4-1:NPHYS*7/2]   <= {(NPHYS/2){b_urf3_w7}};
			end
			if (b_ctl_we_10) begin
				b_n1 <= a_n1;
				b_n2 <= a_n2_b;
				b_n1_eq_r <= {a_n1 == 7'd121, a_n1 == 7'd120, a_n1 == 7'd111, a_n1 == 7'd110, a_n1 == 7'd109};
				b_n2_eq_r <= {a_n2_b == 7'd121, a_n2_b == 7'd120, a_n2_b == 7'd111, a_n2_b == 7'd110, a_n2_b == 7'd109};
				b_is_gpr1 <= (a_n1 < 7'd63) && !a_rmode_pass_r_b;
				b_is_gpr2 <= (a_n2_b < 7'd63) && !a_rmode_pass_r_b && !a_texsz_rmode;
			end
			if (b_ctl_we_11) begin
				b_n3 <= a_n3;
				b_n3_eq_r <= {a_n3 == 7'd121, a_n3 == 7'd120, a_n3 == 7'd111, a_n3 == 7'd110, a_n3 == 7'd109};
				b_is_gpr3 <= (a_n3 < 7'd63);
			end
			if (b_ctl_we_11_m)
				b_mask_r[NPHYS-1:0] <= a_exec_g;
			if (b_ctl_we_12_m)
				b_mask_r[2*NPHYS-1:NPHYS] <= a_exec_g & a_cov_g_r & ~a_kill_g_msk;
			if (b_ctl_we_12) begin
				b_clr31_1 <= (a_fp_unit || a_pk_unit) && a_mods_cr_r[1];
				b_inv31_1 <= (a_fp_unit || a_pk_unit) && a_mods_cr_r[0];
				b_clr15_1 <= a_pk_unit && a_mods_cr_r[1];
				b_inv15_1 <= a_pk_unit && a_mods_cr_r[0];
				b_clr31_2 <= (a_fp_unit || a_pk_unit) && a_mods_cr_r[3];
				b_inv31_2 <= (a_fp_unit || a_pk_unit) && a_mods_cr_r[2];
			end
			if (b_ctl_we_13) begin
				b_clr15_2 <= a_pk_unit && a_mods_cr_r[3];
				b_inv15_2 <= a_pk_unit && a_mods_cr_r[2];
				b_clr31_3 <= (a_fp_unit || a_pk_unit) && a_mods_cr_r[5];
				b_inv31_3 <= (a_fp_unit || a_pk_unit) && a_mods_cr_r[4];
				b_clr15_3 <= a_pk_unit && a_mods_cr_r[5];
				b_inv15_3 <= a_pk_unit && a_mods_cr_r[4];
			end
			if (b_ctl_we_14)
				b_info_r[15:0]  <= a_info_r[15:0];
			if (b_ctl_we_14b)
				b_info_r[31:16] <= a_info_r[31:16];
			if (b_adv_1) begin
				if (a_adv_1) begin
					b_valid <= a_step_done;
					if (a_step_done) begin
						b_hit_rf_1 <= (REG_IO != 0) ? 1'b0 : a_match_wb_1;
						b_hit_rf_2 <= (REG_IO != 0) ? 1'b0 : a_match_wb_2;
						b_hit_rf_3 <= (REG_IO != 0) ? 1'b0 : a_match_wb_3;
						b_hit_alu_ex4_1 <= (REG_IO != 0) ? 1'b0 : a_match_alu_ex4_1;
						b_hit_alu_ex4_2 <= (REG_IO != 0) ? 1'b0 : a_match_alu_ex4_2;
						b_hit_alu_ex4_3 <= (REG_IO != 0) ? 1'b0 : a_match_alu_ex4_3;
						b_hit_alu_ex5_1 <= (REG_IO != 0) ? 1'b0 : a_match_alu_ex5_1;
						b_hit_alu_ex5_2 <= (REG_IO != 0) ? 1'b0 : a_match_alu_ex5_2;
						b_hit_alu_ex5_3 <= (REG_IO != 0) ? 1'b0 : a_match_alu_ex5_3;
					end
				end else begin
					b_valid <= 1'b0;
					b_hit_rf_1 <= 1'b0;
					b_hit_rf_2 <= 1'b0;
					b_hit_rf_3 <= 1'b0;
					b_hit_alu_ex4_1 <= 1'b0;
					b_hit_alu_ex4_2 <= 1'b0;
					b_hit_alu_ex4_3 <= 1'b0;
					b_hit_alu_ex5_1 <= 1'b0;
					b_hit_alu_ex5_2 <= 1'b0;
					b_hit_alu_ex5_3 <= 1'b0;
				end
			end else begin
				b_hit_alu_ex4_1 <= 1'b0;
				b_hit_alu_ex4_2 <= 1'b0;
				b_hit_alu_ex4_3 <= 1'b0;
				b_hit_alu_ex5_1 <= 1'b0;
				b_hit_alu_ex5_2 <= 1'b0;
				b_hit_alu_ex5_3 <= 1'b0;
			end
			if (REG_IO != 0) begin
				if (a_lid_start_0) begin
					a_lid_run      <= 1'b1;
					a_lid_cnt      <= 4'd0;
				end else if (a_lid_run_0) begin
					if (a_lid_cnt == 4'd15) begin
						a_lid_run  <= 1'b0;
						a_lid_done <= 1'b1;
					end else begin
						a_lid_cnt  <= a_lid_cnt_next;
					end
				end else if (a_act_pre_r[7] && !a_wait_pre_r[7] && b_adv_2 && a_lid_done) begin
					a_lid_done <= 1'b0;
				end
				if (a_lid_start_1) begin
					a_lid_run_b    <= {NPHYS{1'b1}};
					a_lid_cnt_hi_b <= {NPHYS{1'b0}};
				end else if (a_lid_run_1) begin
					if (a_lid_cnt == 4'd15)
						a_lid_run_b    <= {NPHYS{1'b0}};
					else
						a_lid_cnt_hi_b <= {NPHYS{a_lid_cnt_next[3]}};
				end
				if (a_lid_start_2) begin
					a_lid_p0_end_b  <= {NPHYS{1'b0}};
					a_lid_p0_end_b1 <= {NPHYS{1'b0}};
				end else if (a_lid_run_2) begin
					if (a_lid_cnt != 4'd15) begin
						a_lid_p0_end_b  <= {NPHYS{a_lid_cnt_next == 4'd7}};
						a_lid_p0_end_b1 <= {NPHYS{a_lid_cnt_next == 4'd7}};
					end
				end
				if (a_lid_start_3) begin
					a_lid_p0_end_b2 <= {NPHYS{1'b0}};
					a_lid_p1_end_b  <= {NPHYS{1'b0}};
				end else if (a_lid_run_3) begin
					if (a_lid_cnt == 4'd15)
						a_lid_p1_end_b <= {NPHYS{1'b0}};
					else begin
						a_lid_p0_end_b2 <= {NPHYS{a_lid_cnt_next == 4'd7}};
						a_lid_p1_end_b  <= {NPHYS{a_lid_cnt_next == 4'd15}};
					end
				end

				if (a_act_pre_r[7] && !a_wait_pre_r[7] && b_adv_2 && a_lid_gate) begin
					a_wait <= 1'b1;
					a_wait_b <= 1'b1;
					{a_wait_last, a_wait_last_b, a_wait_last_c, a_wait_last_d, a_wait_last_e} <= {5{a_last_b}};
				end else if (a_adv_3a) begin
					a_wait <= 1'b0;
					a_wait_b <= 1'b0;
					{a_wait_last, a_wait_last_b, a_wait_last_c, a_wait_last_d, a_wait_last_e} <= 5'b00000;
				end
				if (a_act_pre_r[7] && !a_wait_pre_r[7] && b_adv_3 && en_post_opd10[14] && a_lid_gate)
					a_wait_pre_r <= 8'hFF;
				else if (a_adv_3c)
					a_wait_pre_r <= 8'd0;
				if (a_act_pre_r[7] && !a_wait_pre_r[7] && b_adv_4 && en_post_opd10[15] && a_lid_gate)
					a_wait_ren_r <= 4'hF;
				else if (a_adv_3b)
					a_wait_ren_r <= 4'd0;
			end
			if (a_load_we_0) a_pc <= i_pc;
			if (a_load_we_1) a_uop[15:0] <= i_uop[15:0];
			if (a_load_we_2) a_uop[31:16] <= i_uop[31:16];
			if (a_load_we_3) a_uop[47:32] <= i_uop[47:32];
			if (a_load_we_4) a_uop[63:48] <= i_uop[63:48];
			if (a_load_we_5) a_uop[79:64] <= i_uop[79:64];
			if (a_load_we_6) a_uop[95:80] <= i_uop[95:80];
			if (a_load_we_7) begin
				a_uop[98:96] <= i_uop[98:96];
				a_uop[99] <= i_pair_a;
				a_uop[UOP_W-1:100] <= i_uop[UOP_W-1:100];
			end
			if (a_load_we_7_hi) begin
				a_uop_97_w0 <= i_uop[ATG_UOP_USE3];
				a_uop_97_w1 <= i_uop[ATG_UOP_USE3];
				a_uop_97_w2 <= i_uop[ATG_UOP_USE3];
				a_uop_97_ns <= i_uop[ATG_UOP_USE3];
				a_pair_ctl_r <= i_pair_b && en_post_opd16[11];
				a_pair_ctl_b_r <= i_pair_b && en_post_opd16[11];
				a_pair_ctl_c_r <= i_pair_b && en_post_opd16[11];
				a_pair_ctl_d_r <= i_pair_b && en_post_opd16[11];
				a_pair_ctl_e_r <= i_pair_b && en_post_opd16[11];
				a_pair_n3_r  <= i_pair_b && en_post_opd16[11];
				a_uses_lid_r <= i_uses_lid;
			end
			if (a_load_we_7a) begin
				a_sbe <= i_sbe;
				a_pair_n3_b_r    <= i_pair_b && en_post_opd16[12];
				a_pair_n3_cr_r   <= i_pair_b && en_post_opd16[12];
				a_pair_n3_opc0_r <= i_pair_b && en_post_opd16[12];
				a_pair_n3_opc1_r <= i_pair_b && en_post_opd16[12];
				a_unit_cr_r    <= i_unit_b;
				a_unit_e0_r    <= i_unit_b;
			end
			if (a_load_we_7b) begin
				a_unit_e1_r  <= i_unit_b;
				a_unit_rdy_r <= i_unit_b;
				a_mods_cr_r  <= i_uop[ATG_UOP_MOD +: 6];
			end
			if (a_load_we_7b1) begin
				a_mods_e0_r  <= i_uop[ATG_UOP_MOD +: 6];
				a_mods_e1_r  <= i_uop[ATG_UOP_MOD +: 6];
			end
			if (a_load_we_7c) begin
				a_clr31_1_cr_r <= ((i_unit_c == ATG_UNIT_FPU) || (i_unit_c == ATG_UNIT_XU) || (i_unit_c == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 1];
				a_inv31_1_cr_r <= ((i_unit_c == ATG_UNIT_FPU) || (i_unit_c == ATG_UNIT_XU) || (i_unit_c == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 0];
				a_clr15_1_cr_r <= (i_unit_c == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 1];
				a_inv15_1_cr_r <= (i_unit_c == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 0];
				a_clr31_2_cr_r <= ((i_unit_c == ATG_UNIT_FPU) || (i_unit_c == ATG_UNIT_XU) || (i_unit_c == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 3];
				a_inv31_2_cr_r <= ((i_unit_c == ATG_UNIT_FPU) || (i_unit_c == ATG_UNIT_XU) || (i_unit_c == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 2];
				a_clr15_2_cr_r <= (i_unit_c == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 3];
				a_inv15_2_cr_r <= (i_unit_c == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 2];
				a_clr31_3_cr_r <= ((i_unit_c == ATG_UNIT_FPU) || (i_unit_c == ATG_UNIT_XU) || (i_unit_c == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 5];
				a_inv31_3_cr_r <= ((i_unit_c == ATG_UNIT_FPU) || (i_unit_c == ATG_UNIT_XU) || (i_unit_c == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 4];
				a_clr15_3_cr_r <= (i_unit_c == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 5];
				a_inv15_3_cr_r <= (i_unit_c == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 4];
			end
			if (a_load_we_7d) begin
				a_clr31_1_g_r <= {4{((i_unit_c == ATG_UNIT_FPU) || (i_unit_c == ATG_UNIT_XU) || (i_unit_c == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 1]}};
				a_inv31_1_g_r <= {4{((i_unit_c == ATG_UNIT_FPU) || (i_unit_c == ATG_UNIT_XU) || (i_unit_c == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 0]}};
				a_clr15_1_g_r <= {4{(i_unit_c == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 1]}};
			end
			if (a_load_we_7e) begin
				a_inv15_1_g_r <= {4{(i_unit_c == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 0]}};
				a_k31_1_g_r   <= {4{!(((i_unit_c == ATG_UNIT_FPU) || (i_unit_c == ATG_UNIT_XU) || (i_unit_c == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 1]) ^ (((i_unit_c == ATG_UNIT_FPU) || (i_unit_c == ATG_UNIT_XU) || (i_unit_c == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 0])}};
				a_k15_1_g_r   <= {4{!((i_unit_c == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 1]) ^ ((i_unit_c == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 0])}};
			end
			if (a_load_we_7f) begin
				a_clr31_2_g_r <= {4{((i_unit_d == ATG_UNIT_FPU) || (i_unit_d == ATG_UNIT_XU) || (i_unit_d == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 3]}};
				a_inv31_2_g_r <= {4{((i_unit_d == ATG_UNIT_FPU) || (i_unit_d == ATG_UNIT_XU) || (i_unit_d == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 2]}};
				a_clr15_2_g_r <= {4{(i_unit_d == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 3]}};
			end
			if (a_load_we_7g) begin
				a_inv15_2_g_r <= {4{(i_unit_d == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 2]}};
				a_k31_2_g_r   <= {4{!(((i_unit_d == ATG_UNIT_FPU) || (i_unit_d == ATG_UNIT_XU) || (i_unit_d == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 3]) ^ (((i_unit_d == ATG_UNIT_FPU) || (i_unit_d == ATG_UNIT_XU) || (i_unit_d == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 2])}};
				a_k15_2_g_r   <= {4{!((i_unit_d == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 3]) ^ ((i_unit_d == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 2])}};
			end
			if (a_load_we_7h) begin
				a_clr31_3_g_r <= {4{((i_unit_d == ATG_UNIT_FPU) || (i_unit_d == ATG_UNIT_XU) || (i_unit_d == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 5]}};
				a_inv31_3_g_r <= {4{((i_unit_d == ATG_UNIT_FPU) || (i_unit_d == ATG_UNIT_XU) || (i_unit_d == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 4]}};
				a_clr15_3_g_r <= {4{(i_unit_d == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 5]}};
			end
			if (a_load_we_7i) begin
				a_inv15_3_g_r <= {4{(i_unit_d == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 4]}};
				a_k31_3_g_r   <= {4{!(((i_unit_d == ATG_UNIT_FPU) || (i_unit_d == ATG_UNIT_XU) || (i_unit_d == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 5]) ^ (((i_unit_d == ATG_UNIT_FPU) || (i_unit_d == ATG_UNIT_XU) || (i_unit_d == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 4])}};
				a_k15_3_g_r   <= {4{!((i_unit_d == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 5]) ^ ((i_unit_d == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 4])}};
			end
			if (a_load_we_8a)
				a_act_pre_r <= {8{i_valid}};
			if (a_load_we_8b)
				a_act_ren_r <= {4{i_valid}};
			if (a_load_we_8) begin
				a_warp <= i_warp_a;
				a_q_warp_rep_r <= {4{i_warp_q}};
				a_rf_warp_r <= i_warp_rf;
				a_act <= i_valid;
				{a_act_b0, a_act_b1, a_act_b2, a_act_b3} <= {4{i_valid}};
			end
			if (a_load_we_9)
				a_rf_r1_r <= i_uop[ATG_UOP_RS1 +: 6];
			if (a_load_we_9c)
				a_rf_r2_r <= ((i_unit_d == ATG_UNIT_TEX) && i_uop[ATG_UOP_SUB + 4] && (i_uop[ATG_UOP_OP +: 2] == 2'd3)) ?
				             {i_uop[ATG_UOP_TEX_HI +: 2], i_uop[ATG_UOP_SUB +: 4]} :
				             i_uop[ATG_UOP_RS2 +: 6];
			if (a_load_we_9b) begin
				a_rs1_p1_r <= i_rs1_p1;
			end
			if (a_load_we_9a) begin
				a_rs3_p1_r <= i_rs3_p1;
				a_cr_r3_r <= (i_pair_c && en_post_opd16[13]) ? i_rs1_p1[4:0] : i_uop[ATG_UOP_RS3 +: 5];
			end
			if (a_load_we_kp[0]) a_kp1_0_g_r[11:0]  <= {2{opk_pre_direct(i_rs1_kp)}};
			if (a_load_we_kp[1]) a_kp1_0_g_r[23:12] <= {2{opk_pre_direct(i_rs1_kp)}};
			if (a_load_we_kp[2]) a_kp1_1_g_r[11:0]  <= {2{opk_pre_direct(i_rs3_kp)}};
			if (a_load_we_kp[3]) a_kp1_1_g_r[23:12] <= {2{opk_pre_direct(i_rs3_kp)}};
			if (a_load_we_kp[4]) a_kp2_g_r[11:0]    <= {2{opk_pre_direct(i_uop[ATG_UOP_RS2 +: 7])}};
			if (a_load_we_kp[5]) a_kp2_g_r[23:12]   <= {2{opk_pre_direct(i_uop[ATG_UOP_RS2 +: 7])}};
			if (a_load_we_kp[6]) a_kp3_0_g_r[11:0]  <= {2{((i_pair_c && en_post_opd14[9])  ? opk_pre_p1(i_rs1_kp) : opk_pre_direct(i_rs3_kp))}};
			if (a_load_we_kp[7]) a_kp3_0_g_r[23:12] <= {2{((i_pair_c && en_post_opd14[10]) ? opk_pre_p1(i_rs1_kp) : opk_pre_direct(i_rs3_kp))}};
			if (a_load_we_kp[8]) a_kp3_1_g_r[11:0]  <= {2{((i_pair_d && en_post_opd14[11]) ? opk_pre_p1(i_rs3_kp) : opk_pre_direct(i_rs3_kp))}};
			if (a_load_we_kp[9]) a_kp3_1_g_r[23:12] <= {2{((i_pair_d && en_post_opd14[12]) ? opk_pre_p1(i_rs3_kp) : opk_pre_direct(i_rs3_kp))}};

			if (a_adv_2 && en_post_opd8[8]) begin
				if (a_needs_step1_seq && en_post_opd11[12] && !a_step) begin
					a_step <= 1'b1;
				end else begin
					a_step <= 1'b0;
					if (a_wide && en_post_opd16[4] && !a_pass_ctl) begin
						a_pass_ctl    <= 1'b1;
						a_pass_ctl_b  <= 1'b1;
						a_pass_r1_lo  <= 1'b1;
						a_pass_r1_hi  <= 1'b1;
						a_pass_r1_n3  <= 1'b1;
						a_pass_out    <= 1'b1;
					end else if (a_extra_pass && !a_rmode_pass_r) begin
						a_rmode_pass_r <= 1'b1;
						a_rmode_pass_r_b <= 1'b1;
						a_pass_ctl    <= 1'b0;
						a_pass_ctl_b  <= 1'b0;
						a_pass_r1_lo  <= 1'b0;
						a_pass_r1_hi  <= 1'b0;
						a_pass_r1_n3  <= 1'b0;
						a_pass_out    <= 1'b0;
					end else begin
						a_rmode_pass_r <= 1'b0;
						a_rmode_pass_r_b <= 1'b0;
						a_pass_ctl    <= 1'b0;
						a_pass_ctl_b  <= 1'b0;
						a_pass_r1_lo  <= 1'b0;
						a_pass_r1_hi  <= 1'b0;
						a_pass_r1_n3  <= 1'b0;
						a_pass_out    <= 1'b0;
					end
				end
			end
			if (a_adv_2 && en_post_opd15[14]) begin
				if (!(a_needs_step1_seq && en_post_opd14[1] && !a_step_en_a)) begin
					if (a_wide_b && en_post_opd15[15] && !a_pass_ctl) begin
						a_pass_r1_g_r <= 4'hF;
						a_pass_r1_1_r <= 4'hF;
						a_pass_r1_3_r <= 4'hF;
					end else begin
						a_pass_r1_g_r <= 4'd0;
						a_pass_r1_1_r <= 4'd0;
						a_pass_r1_3_r <= 4'd0;
					end
				end
			end
			if (a_grp_ce_0) begin
				if (a_last_ex) begin
					a_grp         <= {GRP_W{1'b0}};
					a_grp_m_r     <= {GRP_W{1'b0}};
					a_grp_b_r     <= {GRP_W{1'b0}};
					a_rf_grp_r    <= {GRP_W{1'b0}};
				end else begin
					a_grp         <= a_grp_next;
					a_grp_m_r     <= a_grp_next;
					a_grp_b_r     <= a_grp_next;
					a_rf_grp_r    <= a_grp_next;
				end
			end
			if (a_grp_ce_1) begin
				if (a_last_ex) begin
					a_grp_oh_r    <= {{(G-1){1'b0}}, 1'b1};
					a_grp_oh_ex_r <= {{(G-1){1'b0}}, 1'b1};
				end else begin
					a_grp_oh_r    <= a_grp_oh_next;
					a_grp_oh_ex_r <= a_grp_oh_next;
				end
			end
			if (a_grp_ce_2) begin
				if (a_last_kl) begin
					a_grp_oh_kl_r   <= {{(G-1){1'b0}}, 1'b1};
					a_grp_oh_cv_r   <= {{(G-1){1'b0}}, 1'b1};
					a_grp_base_cl_r <= 5'd0;
				end else begin
					a_grp_oh_kl_r   <= a_grp_oh_next;
					a_grp_oh_cv_r   <= a_grp_oh_next;
					a_grp_base_cl_r <= (G > 1) ? {a_grp_next, {($clog2(NPHYS)){1'b0}}} : 5'd0;
				end
			end
			if (a_grp_ce_3) begin
				if (a_last_e) begin
					a_grp_base_e0_r <= 5'd0;
					a_grp_base_e1_r <= 5'd0;
				end else begin
					a_grp_base_e0_r <= (G > 1) ? {a_grp_next, {($clog2(NPHYS)){1'b0}}} : 5'd0;
					a_grp_base_e1_r <= (G > 1) ? {a_grp_next, {($clog2(NPHYS)){1'b0}}} : 5'd0;
				end
			end
			if (a_adv_2 && en_post_opd8[11]) begin
				if (a_needs_step1_seq && en_post_opd11[11] && !a_step_en_c) begin
					a_rf_r1_r <= a_n3_rf;
				end else if (a_wide_c && en_post_opd16[15] && !a_pass_ctl_b) begin
					a_rf_r1_r <= a_uop[ATG_UOP_RS3 +: 6];
				end else if (a_extra_pass && !a_rmode_pass_r) begin
					a_rf_r1_r <= a_sd64_a64 ? a_rs2_p1[5:0] : {a_uop[ATG_UOP_TEX_HI +: 2], a_uop[ATG_UOP_SUB +: 4]};
				end else if (!a_last_e1) begin
					a_rf_r1_r <= a_uop[ATG_UOP_RS1 +: 6];
				end
			end
			if (a_adv_2 && en_post_opd13[10]) begin
				if (a_needs_step1_seq && en_post_opd13[11] && !a_step_en_c) begin
					a_rf_r2_r <= 6'd0;
				end else if (a_wide_c && en_post_opd13[12] && !a_pass_ctl_b) begin
					a_rf_r2_r <= a_uop[ATG_UOP_RS2 +: 6];
				end else if (a_extra_pass && !a_rmode_pass_r) begin
					a_rf_r2_r <= a_sd64_a64 ? 6'd0 : a_uop[ATG_UOP_SAMP_SLOT +: 6];
				end else if (!a_last_rf2) begin
					a_rf_r2_r <= a_texsz_rmode ? {a_uop[ATG_UOP_TEX_HI +: 2], a_uop[ATG_UOP_SUB +: 4]} :
						a_uop[ATG_UOP_RS2 +: 6];
				end
			end
			if (a_adv_2 && en_post_opd8[13] && !(a_needs_step1_seq && !a_step_en_d && en_post_opd14[7])) begin
				if (a_wide_c && !a_pass_ctl_b)
					a_cr_r3_r <= a_pair_n3_cr_r ? a_rs3_p1_r[4:0] : a_uop[ATG_UOP_RS3 +: 5];
				else if (!a_last_e2)
					a_cr_r3_r <= a_pair_n3_cr_r ? a_rs1_p1_r[4:0] : a_uop[ATG_UOP_RS3 +: 5];
			end
		end
	end

	/* Stage B: operand selection. */
	wire [6:0] mods = b_uop[ATG_UOP_MOD +: 7];
	wire fp_unit = b_unit == ATG_UNIT_FPU || b_unit == ATG_UNIT_XU;
	wire pk_unit = b_unit == ATG_UNIT_PK;
	wire [4:0] grp_base = (G > 1) ? {b_grp, {($clog2(NPHYS)){1'b0}}} : 5'd0;

	reg [NPHYS-1:0] exec_g, kill_g, cov_g;
	integer gi;
	always @(*) begin
		exec_g = {NPHYS{1'b0}};
		kill_g = {NPHYS{1'b0}};
		cov_g  = {NPHYS{1'b0}};
		for (gi = 0; gi < 32/NPHYS; gi = gi + 1) begin
			if (b_grp == gi[GRP_W-1:0]) begin
				exec_g = q_exec[gi*NPHYS +: NPHYS];
				kill_g = q_killed[gi*NPHYS +: NPHYS];
				cov_g  = b_q_info[ATG_WI_MASK + gi*NPHYS +: NPHYS];
			end
		end
	end
	wire [WARP_W-1:0] a_q_warp_buf;

	assign a_q_warp_buf = a_warp;

	assign a_q_warp = a_q_warp_buf;
	assign a_q_warp_rep = a_q_warp_rep_r;
`ifdef SYNTH_KINTEX7
	genvar gqw_out;
	for (gqw_out = 0; gqw_out < WARP_W; gqw_out = gqw_out + 1) begin : g_qw_out
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qwo (.I0((REG_IO != 0) ? a_warp[gqw_out] : b_warp[gqw_out]), .O(q_warp[gqw_out]));
	end
`else
	assign q_warp = (REG_IO != 0) ? a_warp : b_warp;
`endif

	/* Stage A special-operand precomputation (only n[4:0] for n in 96..127) */
	function [7:0] opc_spec_lo_b0;
		input [4:0] n_lo;
		input [WARP_W-1:0] wn;
		input [159:0] qi;
		input qf_lo;
		input [14:0] prim_id;
		reg [15:0] full;
		begin
			case (n_lo)
			5'd0:  full = 16'd0;
			5'd1:  full = 16'h0000;
			5'd2:  full = 16'd1;
			5'd3:  full = 16'h0000;
			5'd4:  full = 16'h0000;
			5'd5:  full = 16'h0000;
			5'd7:  full = WARP_BASE[15:0] | {{(16-WARP_W){1'b0}}, wn};
			5'd10: full = qi[ATG_WI_WGX +: 16];
			5'd11: full = qi[ATG_WI_WGX + 16 +: 16];
			5'd12: full = qi[ATG_WI_WGX + 32 +: 16];
			5'd13, 5'd16: full = {8'd0, qi[ATG_WI_LID +: 8]};
			5'd17: full = (qi[ATG_WI_KIND +: 2] == 2'd1) ? {1'b0, prim_id} : 16'd0;
			5'd18: full = {16{qf_lo}};
			5'd19: full = qi[ATG_WI_NWGX +: 16];
			5'd20: full = qi[ATG_WI_NWGX + 16 +: 16];
			5'd21: full = qi[ATG_WI_NWGX + 32 +: 16];
			5'd22: full = 16'h3C00;
			5'd23: full = qi[ATG_WI_MASK +: 16];
			5'd24: full = 16'd0;
			default: full = 16'd0;
			endcase
			opc_spec_lo_b0 = full[7:0];
		end
	endfunction

	function [7:0] opc_spec_lo_b1;
		input [4:0] n_lo;
		input [WARP_W-1:0] wn;
		input [159:0] qi;
		input qf_lo;
		input [14:0] prim_id;
		reg [15:0] full;
		begin
			case (n_lo)
			5'd0:  full = 16'd0;
			5'd1:  full = 16'h0000;
			5'd2:  full = 16'd1;
			5'd3:  full = 16'h0000;
			5'd4:  full = 16'h0000;
			5'd5:  full = 16'h0000;
			5'd7:  full = WARP_BASE[15:0] | {{(16-WARP_W){1'b0}}, wn};
			5'd10: full = qi[ATG_WI_WGX +: 16];
			5'd11: full = qi[ATG_WI_WGX + 16 +: 16];
			5'd12: full = qi[ATG_WI_WGX + 32 +: 16];
			5'd13, 5'd16: full = {8'd0, qi[ATG_WI_LID +: 8]};
			5'd17: full = (qi[ATG_WI_KIND +: 2] == 2'd1) ? {1'b0, prim_id} : 16'd0;
			5'd18: full = {16{qf_lo}};
			5'd19: full = qi[ATG_WI_NWGX +: 16];
			5'd20: full = qi[ATG_WI_NWGX + 16 +: 16];
			5'd21: full = qi[ATG_WI_NWGX + 32 +: 16];
			5'd22: full = 16'h3C00;
			5'd23: full = qi[ATG_WI_MASK +: 16];
			5'd24: full = 16'd0;
			default: full = 16'd0;
			endcase
			opc_spec_lo_b1 = full[15:8];
		end
	endfunction

	function [7:0] opc_spec_hi_b0;
		input [4:0] n_lo;
		input [WARP_W-1:0] wn;
		input [159:0] qi;
		input qf_hi;
		reg [15:0] full;
		begin
			case (n_lo)
			5'd0:  full = 16'd0;
			5'd1:  full = 16'h3F80;
			5'd2:  full = 16'd0;
			5'd3:  full = 16'h3F00;
			5'd4:  full = 16'h4000;
			5'd5:  full = 16'hBF80;
			5'd7:  full = WARP_BASE[31:16];
			5'd10, 5'd11, 5'd12, 5'd13, 5'd16: full = 16'd0;
			5'd18: full = {16{qf_hi}};
			5'd19, 5'd20, 5'd21: full = 16'd0;
			5'd22: full = 16'h3C00;
			5'd23: full = qi[ATG_WI_MASK + 16 +: 16];
			5'd24: full = 16'd0;
			default: full = 16'd0;
			endcase
			opc_spec_hi_b0 = full[7:0];
		end
	endfunction

	function [7:0] opc_spec_hi_b1;
		input [4:0] n_lo;
		input [WARP_W-1:0] wn;
		input [159:0] qi;
		input qf_hi;
		reg [15:0] full;
		begin
			case (n_lo)
			5'd0:  full = 16'd0;
			5'd1:  full = 16'h3F80;
			5'd2:  full = 16'd0;
			5'd3:  full = 16'h3F00;
			5'd4:  full = 16'h4000;
			5'd5:  full = 16'hBF80;
			5'd7:  full = WARP_BASE[31:16];
			5'd10, 5'd11, 5'd12, 5'd13, 5'd16: full = 16'd0;
			5'd18: full = {16{qf_hi}};
			5'd19, 5'd20, 5'd21: full = 16'd0;
			5'd22: full = 16'h3C00;
			5'd23: full = qi[ATG_WI_MASK + 16 +: 16];
			5'd24: full = 16'd0;
			default: full = 16'd0;
			endcase
			opc_spec_hi_b1 = full[15:8];
		end
	endfunction

	/* The value of operand n, split in two: the part that is the same in every
	 * lane (constants, warp and workgroup values, the constant word), made once
	 * per operand, and the lane's own part (its GPR, the rq word, its lane
	 * number, its killed bit), chosen per lane.  Everything they read is an
	 * argument (so that always @(*) sees it). */
	function [31:0] opc;
		input [6:0] n;
		input [31:0] cw;
		input [WARP_W-1:0] wn;
		input [159:0] qi;
		input [31:0] qe;
		begin
			if (n < 7'd96)
				opc = cw;
			else begin
				case (n)
				7'd96: opc = 32'd0;
				7'd97: opc = 32'h3F800000;
				7'd98: opc = 32'd1;
				7'd99: opc = 32'h3F000000;
				7'd100: opc = 32'h40000000;
				7'd101: opc = 32'hBF800000;
				7'd103: opc = WARP_BASE[31:0] | {{(32-WARP_W){1'b0}}, wn};
				7'd104: opc = qe;
				7'd106: opc = {16'd0, qi[ATG_WI_WGX +: 16]};
				7'd107: opc = {16'd0, qi[ATG_WI_WGX + 16 +: 16]};
				7'd108: opc = {16'd0, qi[ATG_WI_WGX + 32 +: 16]};
				7'd109, 7'd112: opc = {24'd0, qi[ATG_WI_LID +: 8]};
				7'd113: opc = (qi[ATG_WI_KIND +: 2] == 2'd1) ? {17'd0, b_q_ext[30:16]} : 32'd0;
				7'd114: opc = {32{qi[ATG_WI_FRONT]}};
				7'd115: opc = {16'd0, qi[ATG_WI_NWGX +: 16]};
				7'd116: opc = {16'd0, qi[ATG_WI_NWGX + 16 +: 16]};
				7'd117: opc = {16'd0, qi[ATG_WI_NWGX + 32 +: 16]};
				7'd118: opc = 32'h3C003C00;
				7'd119: opc = qi[ATG_WI_MASK +: 32];
				7'd120: opc = 32'd0;
				7'd121: opc = 32'd0;
				default: opc = 32'd0;
				endcase
			end
		end
	endfunction

	/* How the lane combines the common part: 0 = the common part, 1 = the GPR,
	 * 2 = rq, 3 = the lane number, 4 = the killed bit, 5 = common + lane
	 * (the local index). */
	function [2:0] opk;
		input [6:0] n;
		input [1:0] kind;
		begin
			if (n < 7'd63)
				opk = 3'd1;
			else if (n == 7'd63)
				opk = 3'd2;
			else if (n == 7'd102)
				opk = 3'd3;
			else if (n == 7'd105)
				opk = 3'd4;
			else if (n == 7'd109 || n == 7'd110 || n == 7'd111 || n == 7'd112)
				opk = 3'd5;
			else if ((n == 7'd120 || n == 7'd121) && kind == 2'd0)
				opk = 3'd5;
			else
				opk = 3'd0;
		end
	endfunction

	function [31:0] opl;
		input [2:0] k;
		input [31:0] com, gpr, rq;
		input [4:0] lane;
		input kl;
		input [31:0] com_lane;	/* com + lane */
		begin
			case (k)
			3'd1: opl = gpr;
			3'd2: opl = rq;
			3'd3: opl = {27'd0, lane};
			3'd4: opl = {32{kl}};
			3'd5: opl = com_lane;
			default: opl = com;
			endcase
		end
	endfunction

	/* The float modifiers: abs, then negate.
	 * Only bit 31 (for fp and pk) and bit 15 (for pk) are modified.
	 * Bits [30:16] and [14:0] pass straight through with zero logic. */
	function [31:0] fmod;
		input [31:0] v;
		input ng, ab, fp, pk;
		reg s31, s15;
		begin
			s31 = v[31];
			s15 = v[15];
			if (fp) begin
				if (ab)
					s31 = 1'b0;
				if (ng)
					s31 = !s31;
			end else if (pk) begin
				if (ab) begin
					s31 = 1'b0;
					s15 = 1'b0;
				end
				if (ng) begin
					s31 = !s31;
					s15 = !s15;
				end
			end
			fmod = {s31, v[30:16], s15, v[14:0]};
		end
	endfunction

	wire [DW-1:0] va, vb, vc;

	/* Register to catch RF write-read collision (1-cycle delay from fwd_wb) */
	reg [DW-1:0]     fwd_rf_data;
	reg [NPHYS-1:0]  fwd_rf_lanes;

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			fwd_rf_data  <= {DW{1'b0}};
			fwd_rf_lanes <= {NPHYS{1'b0}};
		end else begin
			fwd_rf_data  <= fwd_wb_data;
			fwd_rf_lanes <= fwd_wb_lanes;
		end
	end

	/* The common part and the kind of each operand, once per instruction. */
	wire [31:0] com1 = opc(b_n1, cr_data[31:0], b_warp, b_q_info, q_exec);
	wire [31:0] com2 = opc(b_n2, cr_data[63:32], b_warp, b_q_info, q_exec);
	wire [31:0] com3 = opc(b_n3, cr_data[95:64], b_warp, b_q_info, q_exec);
	wire [2:0] k1 = opk(b_n1, b_q_info[ATG_WI_KIND +: 2]);
	wire [2:0] k2 = opk(b_n2, b_q_info[ATG_WI_KIND +: 2]);
	wire [2:0] k3 = opk(b_n3, b_q_info[ATG_WI_KIND +: 2]);

	/* Operand forwarding comparison for GPRs:
	 * - ALU EX4 is registered (s4_data is flip-flop output), safe to forward back-to-back.
	 * - FPU EX4 is combinational (fpu_res has ~21ns logic delay), completely cut.
	 * - Both ALU and FPU forward from EX5 (registered) and WB/RF.
	 */
	wire hit_alu_ex4_1 = (REG_IO == 0) ?
		(fwd_alu_ex4_valid && b_is_gpr1 && (fwd_alu_ex4_rd < 7'd63) && (fwd_alu_ex4_warp == b_warp) && (fwd_alu_ex4_grp == b_grp) && (fwd_alu_ex4_rd[5:0] == b_n1[5:0])) :
		b_hit_alu_ex4_1;
	wire hit_fpu_ex4_1 = 1'b0;
	wire hit_alu_ex5_1 = (REG_IO == 0) ?
		(fwd_alu_ex5_valid && b_is_gpr1 && (fwd_alu_ex5_rd < 7'd63) && (fwd_alu_ex5_warp == b_warp) && (fwd_alu_ex5_grp == b_grp) && (fwd_alu_ex5_rd[5:0] == b_n1[5:0])) :
		b_hit_alu_ex5_1;
	wire hit_fpu_ex5_1 = (REG_IO == 0) ?
		(fwd_fpu_ex5_valid && b_is_gpr1 && (fwd_fpu_ex5_rd < 7'd63) && (fwd_fpu_ex5_warp == b_warp) && (fwd_fpu_ex5_grp == b_grp) && (fwd_fpu_ex5_rd[5:0] == b_n1[5:0])) :
		1'b0;
	wire hit_wb_1      = (REG_IO == 0) ?
		(fwd_wb_valid_b[3] && b_is_gpr1 && (fwd_wb_rd < 7'd63) && (fwd_wb_warp == b_warp) && (fwd_wb_grp == b_grp) && (fwd_wb_rd[5:0] == b_n1[5:0])) :
		1'b0;
	wire hit_rf_1      = b_hit_rf_1;

	wire hit_alu_ex4_2 = (REG_IO == 0) ?
		(fwd_alu_ex4_valid && b_is_gpr2 && (fwd_alu_ex4_rd < 7'd63) && (fwd_alu_ex4_warp == b_warp) && (fwd_alu_ex4_grp == b_grp) && (fwd_alu_ex4_rd[5:0] == b_n2[5:0])) :
		b_hit_alu_ex4_2;
	wire hit_fpu_ex4_2 = 1'b0;
	wire hit_alu_ex5_2 = (REG_IO == 0) ?
		(fwd_alu_ex5_valid && b_is_gpr2 && (fwd_alu_ex5_rd < 7'd63) && (fwd_alu_ex5_warp == b_warp) && (fwd_alu_ex5_grp == b_grp) && (fwd_alu_ex5_rd[5:0] == b_n2[5:0])) :
		b_hit_alu_ex5_2;
	wire hit_fpu_ex5_2 = (REG_IO == 0) ?
		(fwd_fpu_ex5_valid && b_is_gpr2 && (fwd_fpu_ex5_rd < 7'd63) && (fwd_fpu_ex5_warp == b_warp) && (fwd_fpu_ex5_grp == b_grp) && (fwd_fpu_ex5_rd[5:0] == b_n2[5:0])) :
		1'b0;
	wire hit_wb_2      = (REG_IO == 0) ?
		(fwd_wb_valid_b[4] && b_is_gpr2 && (fwd_wb_rd < 7'd63) && (fwd_wb_warp == b_warp) && (fwd_wb_grp == b_grp) && (fwd_wb_rd[5:0] == b_n2[5:0])) :
		1'b0;
	wire hit_rf_2      = b_hit_rf_2;

	wire hit_alu_ex4_3 = (REG_IO == 0) ?
		(fwd_alu_ex4_valid && b_is_gpr3 && (fwd_alu_ex4_rd < 7'd63) && (fwd_alu_ex4_warp == b_warp) && (fwd_alu_ex4_grp == b_grp) && (fwd_alu_ex4_rd[5:0] == b_n3[5:0])) :
		b_hit_alu_ex4_3;
	wire hit_fpu_ex4_3 = 1'b0;
	wire hit_alu_ex5_3 = (REG_IO == 0) ?
		(fwd_alu_ex5_valid && b_is_gpr3 && (fwd_alu_ex5_rd < 7'd63) && (fwd_alu_ex5_warp == b_warp) && (fwd_alu_ex5_grp == b_grp) && (fwd_alu_ex5_rd[5:0] == b_n3[5:0])) :
		b_hit_alu_ex5_3;
	wire hit_fpu_ex5_3 = (REG_IO == 0) ?
		(fwd_fpu_ex5_valid && b_is_gpr3 && (fwd_fpu_ex5_rd < 7'd63) && (fwd_fpu_ex5_warp == b_warp) && (fwd_fpu_ex5_grp == b_grp) && (fwd_fpu_ex5_rd[5:0] == b_n3[5:0])) :
		1'b0;
	wire hit_wb_3      = (REG_IO == 0) ?
		(fwd_wb_valid_b[5] && b_is_gpr3 && (fwd_wb_rd < 7'd63) && (fwd_wb_warp == b_warp) && (fwd_wb_grp == b_grp) && (fwd_wb_rd[5:0] == b_n3[5:0])) :
		1'b0;
	wire hit_rf_3      = b_hit_rf_3;

	/*
	 * Per lane: its number in the warp (the group's base and l: disjoint
	 * bits), local index (LID + ln, 9-bit adder independent of opc).
	 */
	wire [NPHYS-1:0] cl_co_unused;
	genvar l;
	generate
		for (l = 0; l < NPHYS; l = l + 1) begin : g_lane
			wire [4:0] ln = grp_base[4:0] | l[4:0];
			wire [8:0] cl_s;
			am_add #(.W(9)) u_cl (.a({1'b0, b_q_info[ATG_WI_LID +: 8]}), .b({4'd0, ln}), .ci(1'b0),
				.s(cl_s), .co(cl_co_unused[l]));
			wire [31:0] cl = {23'd0, cl_s};
			wire [15:0] dm_x = divmod8_fn(cl_s[7:0], b_q_ext[7:0]);
			wire [15:0] dm_y = (b_q_ext[7:0] == 8'd0) ? 16'd0 : (b_q_ext[15:8] == 8'd0) ? {8'd0, dm_x[15:8]} : divmod8_fn(dm_x[15:8], b_q_ext[15:8]);
			wire is_vs_b = (b_q_info[ATG_WI_KIND +: 2] == 2'd0);
			wire [31:0] cl_1 = ((b_n1 == 7'd109) && (b_q_ext[7:0] != 8'd0)) ? {24'd0, dm_x[7:0]} : (b_n1 == 7'd110) ? {24'd0, dm_y[7:0]} : (b_n1 == 7'd111) ? {24'd0, dm_y[15:8]} : (b_n1 == 7'd120 && is_vs_b) ? sys_vtx_b_rd[ln] : (b_n1 == 7'd121 && is_vs_b) ? sys_inst_b_rd[ln] : cl;
			wire [31:0] cl_2 = ((b_n2 == 7'd109) && (b_q_ext[7:0] != 8'd0)) ? {24'd0, dm_x[7:0]} : (b_n2 == 7'd110) ? {24'd0, dm_y[7:0]} : (b_n2 == 7'd111) ? {24'd0, dm_y[15:8]} : (b_n2 == 7'd120 && is_vs_b) ? sys_vtx_b_rd[ln] : (b_n2 == 7'd121 && is_vs_b) ? sys_inst_b_rd[ln] : cl;
			wire [31:0] cl_3 = ((b_n3 == 7'd109) && (b_q_ext[7:0] != 8'd0)) ? {24'd0, dm_x[7:0]} : (b_n3 == 7'd110) ? {24'd0, dm_y[7:0]} : (b_n3 == 7'd111) ? {24'd0, dm_y[15:8]} : (b_n3 == 7'd120 && is_vs_b) ? sys_vtx_b_rd[ln] : (b_n3 == 7'd121 && is_vs_b) ? sys_inst_b_rd[ln] : cl;

			/* Early operand paths: evaluated in parallel from register sources */
			wire fwd_hit_1 = (hit_alu_ex4_1 && fwd_alu_ex4_lanes[l]) ||
			                 (hit_alu_ex5_1 && fwd_alu_ex5_lanes[l]) ||
			                 (hit_fpu_ex5_1 && fwd_fpu_ex5_lanes[l]) ||
			                 (hit_wb_1      && fwd_wb_lanes[l]) ||
			                 (hit_rf_1      && fwd_rf_lanes[l]);

			wire [31:0] fwd_data_1 = (hit_alu_ex4_1 && fwd_alu_ex4_lanes[l]) ? fwd_alu_ex4_data[l*32 +: 32] :
			                         (hit_alu_ex5_1 && fwd_alu_ex5_lanes[l]) ? fwd_alu_ex5_data[l*32 +: 32] :
			                         (hit_fpu_ex5_1 && fwd_fpu_ex5_lanes[l]) ? fwd_fpu_ex5_data[l*32 +: 32] :
			                         (hit_wb_1      && fwd_wb_lanes[l]) ? fwd_wb_data[l*32 +: 32] :
			                         fwd_rf_data[l*32 +: 32];

			wire use_rf1 = (k1 == 3'd1) && !fwd_hit_1 && !b_step1;
			wire [31:0] early_gpr1 = fwd_hit_1 ? fwd_data_1 : hold_r1[l*32 +: 32];
			wire [31:0] early_op1 = (k1 == 3'd1) ? early_gpr1 : opl(k1, com1, 32'd0, rq_data[l*32 +: 32], ln, kill_g[l], cl_1);
			wire [31:0] early_va1 = fmod(early_op1, mods[0], mods[1], fp_unit, pk_unit);
			wire [31:0] rf_va1_0 = fmod(r_data[l*32 +: 32], mods[0], mods[1], fp_unit, pk_unit);
			wire [31:0] rf_va1_r = {(r_data[l*32 + 31] & ~b_clr31_1) ^ b_inv31_1, r_data[l*32 + 16 +: 15],
				(r_data[l*32 + 15] & ~b_clr15_1) ^ b_inv15_1, r_data[l*32 +: 15]};
			wire b_use_rf1_b0 = b_use_rf1_rep[4*l + 0];
			wire b_use_rf1_b1 = b_use_rf1_rep[4*l + 1];
			wire b_use_rf1_b2 = b_use_rf1_rep[4*l + 2];
			wire b_use_rf1_b3 = b_use_rf1_rep[4*l + 3];
			wire b_use_rf2_b0 = b_use_rf2_rep[4*l + 0];
			wire b_use_rf2_b1 = b_use_rf2_rep[4*l + 1];
			wire b_use_rf2_b2 = b_use_rf2_rep[4*l + 2];
			wire b_use_rf2_b3 = b_use_rf2_rep[4*l + 3];
			wire b_use_rf3_b0 = b_use_rf3_rep[4*l + 0];
			wire b_use_rf3_b1 = b_use_rf3_rep[4*l + 1];
			wire b_use_rf3_b2 = b_use_rf3_rep[4*l + 2];
			wire b_use_rf3_b3 = b_use_rf3_rep[4*l + 3];

			assign va[l*32 + 0  +: 8] = (REG_IO != 0) ? (b_use_rf1_b0 ? rf_va1_r[7:0]   : b_early_va[l*32 + 0  +: 8]) : (use_rf1 ? rf_va1_0[7:0]   : early_va1[7:0]);
			assign va[l*32 + 8  +: 8] = (REG_IO != 0) ? (b_use_rf1_b1 ? rf_va1_r[15:8]  : b_early_va[l*32 + 8  +: 8]) : (use_rf1 ? rf_va1_0[15:8]  : early_va1[15:8]);
			assign va[l*32 + 16 +: 8] = (REG_IO != 0) ? (b_use_rf1_b2 ? rf_va1_r[23:16] : b_early_va[l*32 + 16 +: 8]) : (use_rf1 ? rf_va1_0[23:16] : early_va1[23:16]);
			assign va[l*32 + 24 +: 8] = (REG_IO != 0) ? (b_use_rf1_b3 ? rf_va1_r[31:24] : b_early_va[l*32 + 24 +: 8]) : (use_rf1 ? rf_va1_0[31:24] : early_va1[31:24]);

			wire fwd_hit_2 = (hit_alu_ex4_2 && fwd_alu_ex4_lanes[l]) ||
			                 (hit_alu_ex5_2 && fwd_alu_ex5_lanes[l]) ||
			                 (hit_fpu_ex5_2 && fwd_fpu_ex5_lanes[l]) ||
			                 (hit_wb_2      && fwd_wb_lanes[l]) ||
			                 (hit_rf_2      && fwd_rf_lanes[l]);

			wire [31:0] fwd_data_2 = (hit_alu_ex4_2 && fwd_alu_ex4_lanes[l]) ? fwd_alu_ex4_data[l*32 +: 32] :
			                         (hit_alu_ex5_2 && fwd_alu_ex5_lanes[l]) ? fwd_alu_ex5_data[l*32 +: 32] :
			                         (hit_fpu_ex5_2 && fwd_fpu_ex5_lanes[l]) ? fwd_fpu_ex5_data[l*32 +: 32] :
			                         (hit_wb_2      && fwd_wb_lanes[l]) ? fwd_wb_data[l*32 +: 32] :
			                         fwd_rf_data[l*32 +: 32];

			wire use_rf2 = (k2 == 3'd1) && !fwd_hit_2 && !b_step1;
			wire [31:0] early_gpr2 = fwd_hit_2 ? fwd_data_2 : hold_r2[l*32 +: 32];
			wire [31:0] early_op2 = (k2 == 3'd1) ? early_gpr2 : opl(k2, com2, 32'd0, rq_data[l*32 +: 32], ln, kill_g[l], cl_2);
			wire [31:0] early_vb2 = fmod(early_op2, mods[2], mods[3], fp_unit, pk_unit);
			wire [31:0] rf_vb2_0 = fmod(r_data[DW + l*32 +: 32], mods[2], mods[3], fp_unit, pk_unit);
			wire [31:0] rf_vb2_r = {(r_data[DW + l*32 + 31] & ~b_clr31_2) ^ b_inv31_2, r_data[DW + l*32 + 16 +: 15],
				(r_data[DW + l*32 + 15] & ~b_clr15_2) ^ b_inv15_2, r_data[DW + l*32 +: 15]};
			assign vb[l*32 + 0  +: 8] = (REG_IO != 0) ? (b_use_rf2_b0 ? rf_vb2_r[7:0]   : b_early_vb[l*32 + 0  +: 8]) : (use_rf2 ? rf_vb2_0[7:0]   : early_vb2[7:0]);
			assign vb[l*32 + 8  +: 8] = (REG_IO != 0) ? (b_use_rf2_b1 ? rf_vb2_r[15:8]  : b_early_vb[l*32 + 8  +: 8]) : (use_rf2 ? rf_vb2_0[15:8]  : early_vb2[15:8]);
			assign vb[l*32 + 16 +: 8] = (REG_IO != 0) ? (b_use_rf2_b2 ? rf_vb2_r[23:16] : b_early_vb[l*32 + 16 +: 8]) : (use_rf2 ? rf_vb2_0[23:16] : early_vb2[23:16]);
			assign vb[l*32 + 24 +: 8] = (REG_IO != 0) ? (b_use_rf2_b3 ? rf_vb2_r[31:24] : b_early_vb[l*32 + 24 +: 8]) : (use_rf2 ? rf_vb2_0[31:24] : early_vb2[31:24]);

			wire fwd_hit_3 = (hit_alu_ex4_3 && fwd_alu_ex4_lanes[l]) ||
			                 (hit_alu_ex5_3 && fwd_alu_ex5_lanes[l]) ||
			                 (hit_fpu_ex5_3 && fwd_fpu_ex5_lanes[l]) ||
			                 (hit_wb_3      && fwd_wb_lanes[l]) ||
			                 (hit_rf_3      && fwd_rf_lanes[l]);

			wire [31:0] fwd_data_3 = (hit_alu_ex4_3 && fwd_alu_ex4_lanes[l]) ? fwd_alu_ex4_data[l*32 +: 32] :
			                         (hit_alu_ex5_3 && fwd_alu_ex5_lanes[l]) ? fwd_alu_ex5_data[l*32 +: 32] :
			                         (hit_fpu_ex5_3 && fwd_fpu_ex5_lanes[l]) ? fwd_fpu_ex5_data[l*32 +: 32] :
			                         (hit_wb_3      && fwd_wb_lanes[l]) ? fwd_wb_data[l*32 +: 32] :
			                         fwd_rf_data[l*32 +: 32];

			wire use_rf3 = (k3 == 3'd1) && !fwd_hit_3;
			wire [31:0] early_op3 = (k3 == 3'd1) ? fwd_data_3 : opl(k3, com3, 32'd0, rq_data[l*32 +: 32], ln, kill_g[l], cl_3);
			wire [31:0] early_vc3 = fmod(early_op3, mods[4], mods[5], fp_unit, pk_unit);
			wire [31:0] rf_vc3_0 = fmod(r_data[0 + l*32 +: 32], mods[4], mods[5], fp_unit, pk_unit);
			wire [31:0] rf_vc3_r = {(r_data[l*32 + 31] & ~b_clr31_3) ^ b_inv31_3, r_data[l*32 + 16 +: 15],
				(r_data[l*32 + 15] & ~b_clr15_3) ^ b_inv15_3, r_data[l*32 +: 15]};
			assign vc[l*32 + 0  +: 8] = (REG_IO != 0) ? (b_use_rf3_b0 ? rf_vc3_r[7:0]   : b_early_vc[l*32 + 0  +: 8]) : (use_rf3 ? rf_vc3_0[7:0]   : early_vc3[7:0]);
			assign vc[l*32 + 8  +: 8] = (REG_IO != 0) ? (b_use_rf3_b1 ? rf_vc3_r[15:8]  : b_early_vc[l*32 + 8  +: 8]) : (use_rf3 ? rf_vc3_0[15:8]  : early_vc3[15:8]);
			assign vc[l*32 + 16 +: 8] = (REG_IO != 0) ? (b_use_rf3_b2 ? rf_vc3_r[23:16] : b_early_vc[l*32 + 16 +: 8]) : (use_rf3 ? rf_vc3_0[23:16] : early_vc3[23:16]);
			assign vc[l*32 + 24 +: 8] = (REG_IO != 0) ? (b_use_rf3_b3 ? rf_vc3_r[31:24] : b_early_vc[l*32 + 24 +: 8]) : (use_rf3 ? rf_vc3_0[31:24] : early_vc3[31:24]);
		end
	endgenerate

	assign x_valid = b_valid;
	assign x_warp = b_warp;
	assign x_grp = b_grp;
	assign x_last = b_last;
	assign x_sbe = b_sbe;
	assign x_pc = b_pc;
	assign x_uop = (REG_IO != 0) ? b_uop : (b_uop | ({{(UOP_W-1){1'b0}}, b_pass} << (ATG_UOP_OP + ATG_TEX_PASS2)));
	assign x_uop_pt = (REG_IO != 0) ? b_uop_pt : (b_uop_pt | ({{(UOP_W-1){1'b0}}, b_pass} << (ATG_UOP_OP + ATG_TEX_PASS2)));
	assign x_uop_rep = {
		(REG_IO != 0) ? b_uop_ln : (b_uop_ln | ({{(UOP_W-1){1'b0}}, b_pass} << (ATG_UOP_OP + ATG_TEX_PASS2))),
		(REG_IO != 0) ? b_uop_fp : (b_uop_fp | ({{(UOP_W-1){1'b0}}, b_pass} << (ATG_UOP_OP + ATG_TEX_PASS2)))
	};
	assign x_a = va;
	assign x_b = vb;
	assign x_c = vc;
	assign x_mask = (REG_IO != 0) ? b_mask_r : {exec_g[NPHYS-1:0] & cov_g[NPHYS-1:0] & ~kill_g[NPHYS-1:0],
		exec_g[NPHYS-1:0]};
	assign x_info = (REG_IO != 0) ? b_info_r : {13'd0, b_q_info[ATG_WI_FRONT], b_q_info[ATG_WI_KIND +: 2],
		b_q_info[ATG_WI_SEQ +: 16]};

	wire unused_fwd_ex4 = &{1'b0,
		fwd_fpu_ex4_valid, fwd_fpu_ex4_warp, fwd_fpu_ex4_grp, fwd_fpu_ex4_rd, fwd_fpu_ex4_data, fwd_fpu_ex4_lanes,
		hit_fpu_ex4_1, hit_fpu_ex4_2, hit_fpu_ex4_3, a_cl_co_unused, a_mods[6]};
	wire unused_ok = &{1'b0, a_n1, a_n2[6], a_n3[6], a_rf_r1, a_rf_r2, a_wait, mods[6], exec_g, kill_g, cov_g, grp_base, b_q_info, unused_fwd_ex4, cl_co_unused, a_cl_hi_co_unused, a_cl_co_unused, a_lid_cnt_co_unused, b_unit_r, b_sg_last_r, unit_ready, ir1_co_unused, ir3_co_unused, a_act_pre_r[7], a_wait_pre_r[7], a_adv_3, a_unit_e0, a_unit_e1, a_mods_e0, a_mods_e1, a_unit_e0_r, a_unit_e1_r, a_mods_e0_r, a_mods_e1_r, en_post_opd7[13:12], en_post_opd8[15:14], en_post_opd8[7], en_post_opd13[15:14], en_post_opd13[8:4], en_post_opd14[3:2]};
endmodule

`default_nettype wire
