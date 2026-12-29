/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_opd: operand collection.  Takes an issued instruction from
 * atg_su_sb and sends its 32/NPHYS lane groups on the execution bus x_*.
 *
 * Pipeline stages (REG_IO != 0, 1 group/cycle throughput):
 *   A0: addresses RF (r_en/r_warp/r_grp/r_regs) and constant bank (cr_en/cr_idx),
 *       precomputes warp-common special operands, and advances group/step/pass
 *       every cycle while not stalled.
 *   A1: aligned with RF read cycle 1 and constant bank cr_data; computes
 *       per-lane early operands and masks.
 *   B:  aligned with RF registered output (q1_pipe/q2_pipe); selects operands,
 *       applies float abs/neg modifiers, and drives x_*.
 *
 * Stall and ordering:
 *   Strictly in-order (A0 -> A1 -> B).  When unit_ready is 0, A0 and A1
 *   freeze (r_en/cr_en=0 holds RF stage 1 and cr_data), while 1-entry
 *   b_rdata_hold captures Stage B's RF data on the first stall cycle so
 *   Stage B holds x_* and resumes with 0 bubbles when unit_ready returns.
 *   Instructions reading lid_x/y/z with non-power-of-2 workgroup dimensions
 *   drain non-pipelined in A1 until iterative divmod completes (a1_lid_pend
 *   gates A0).  sess_abort clears all valid/hold flags.
 *
 * REG_IO == 0 uses a 2-stage (A -> B) combinational RF path.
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
	parameter NWARPS = (1 << WARP_W),	/* Resident warps (slots): 2, 4 or 8 */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
	parameter WARP_BASE = 0,	/* The warp operand of slot 0: SU_INDEX x NWARPS, so warp numbers the GPU's resident warps */
	parameter REG_IO = 0,	/* 1: RF has registered output q1_pipe/q2_pipe (2-cycle read latency) */
	parameter SKIP_EMPTY = 1,	/* 1: stop at highest non-empty EXEC group (dynamic last group, when REG_IO != 0 && G > 1) */
	parameter ENABLE_MULTIVIEW = 0	/* 1: operand 126 returns view_idx[4:0]; 0: returns 0 */
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	input wire [4:0] view_idx,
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
	input wire [47:0] q_ext,
	input wire [31:0] q_exec,
	input wire [31:0] q_killed,
	input wire [NWARPS*GRP_W-1:0] exec_last_grp,
	input wire [NWARPS-1:0] exec_pend,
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
	output wire [UOP_W-1:0] x_uop_lds,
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
	localparam integer G_M1 = G - 1;
	localparam [GRP_W-1:0] GRP_MAX = G_M1[GRP_W-1:0];

	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] rst_s0_n;
	(* keep = "true", equivalent_register_removal = "no" *) reg [127:0] rst_s1_p;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_opd_sa0, en_post_opd_sa1;
	(* keep = "true", equivalent_register_removal = "no" *) reg sess_abort_x_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] sa_opd_l1;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rst_s0_n        <= 16'd0;
			en_post_opd_sa0 <= 16'd0;
			en_post_opd_sa1 <= 16'd0;
			sess_abort_x_r  <= 1'b0;
			sa_opd_l1       <= 4'd0;
		end else begin
			rst_s0_n        <= 16'hFFFF;
			en_post_opd_sa0 <= 16'hFFFF;
			en_post_opd_sa1 <= 16'hFFFF;
			sess_abort_x_r  <= sess_abort;
			sa_opd_l1       <= {4{sess_abort}};
		end
	end
	wire sa_opd_out0 = sa_opd_l1[0] && en_post_opd_sa0[4];
	wire sa_opd_out1 = sa_opd_l1[0] && en_post_opd_sa0[5];
	wire sa_opd_g0   = sa_opd_l1[1] && en_post_opd_sa0[6];
	wire sa_opd_g1   = sa_opd_l1[1] && en_post_opd_sa0[7];
	wire sa_opd_g2   = sa_opd_l1[1] && en_post_opd_sa0[8];
	wire sa_opd_g3   = sa_opd_l1[1] && en_post_opd_sa0[9];
	wire sa_opd_g4   = sa_opd_l1[2] && en_post_opd_sa0[10];
	wire sa_opd_g5   = sa_opd_l1[2] && en_post_opd_sa0[11];
	wire sa_opd_g6a  = sa_opd_l1[2] && en_post_opd_sa0[12];
	wire sa_opd_g6b  = sa_opd_l1[2] && en_post_opd_sa0[13];
	wire sa_opd_g7   = sa_opd_l1[3] && en_post_opd_sa0[14];
	wire sa_opd_g8   = sa_opd_l1[3] && en_post_opd_sa0[15];
	wire sa_opd_g9   = sa_opd_l1[3] && en_post_opd_sa1[0];
	wire sa_opd_g10  = sa_opd_l1[3] && en_post_opd_sa1[1];
	genvar gr_o0, gr_o1;
	generate
		for (gr_o0 = 0; gr_o0 < 16; gr_o0 = gr_o0 + 1) begin : g_rst_s1
			for (gr_o1 = 0; gr_o1 < 8; gr_o1 = gr_o1 + 1) begin : g_rst_b
				always @(posedge clk or negedge rst_s0_n[gr_o0]) begin
					if (!rst_s0_n[gr_o0]) rst_s1_p[gr_o0*8 + gr_o1] <= 1'b1;
					else                  rst_s1_p[gr_o0*8 + gr_o1] <= 1'b0;
				end
			end
		end
	endgenerate

	/* Stage A: the instruction whose next group addresses the RF. */
	reg a_act;
	reg [WARP_W-1:0] a_warp;
	reg [15:0] a_pc;
	reg [UOP_W-1:0] a_uop;
	reg [SBE_W:0] a_sbe;
	reg [GRP_W-1:0] a_grp;
	(* keep = "true", equivalent_register_removal = "no" *) reg [GRP_W-1:0] a_grp_m_r, a_grp_b_r;
	(* dont_touch = "true" *)
	reg [G-1:0] a_grp_oh_r;
	(* dont_touch = "true", equivalent_register_removal = "no" *)
	reg [G-1:0] a_grp_oh_ex_r, a_grp_oh_kl_r, a_grp_oh_cv_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] a_grp_base_cl_r, a_grp_base_e0_r, a_grp_base_e1_r;
	(* dont_touch = "true" *)
	reg [15:0] en_post_opd0, en_post_opd1, en_post_opd2, en_post_opd3, en_post_opd4, en_post_opd5, en_post_opd6, en_post_opd7, en_post_opd8, en_post_opd9, en_post_opd10, en_post_opd11, en_post_opd12, en_post_opd13, en_post_opd14, en_post_opd15, en_post_opd16;
	(* keep = "true", equivalent_register_removal = "no" *) reg a_pair_ctl_r, a_pair_n3_r, a_pair_n3_b_r, a_pair_n3_cr_r, a_pair_n3_opc0_r, a_pair_n3_opc1_r;
	reg a_sd64_op_r;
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
	(* dont_touch = "true" *)
	reg a_pass_ctl, a_pass_ctl_b;	/* control/FSM pass */
	(* dont_touch = "true" *)
	reg a_pass_r1_lo, a_pass_r1_hi, a_pass_r1_n3;	/* operand r1/r3 mux pass */
	wire a_pass_r1 = a_pass_r1_lo;
	(* dont_touch = "true" *)
	reg a_pass_out;	/* output uop pass */
	reg a1_v;	/* 1 = Stage A1 holds a valid group ready for Stage B (REG_IO != 0) */
	reg a1_lid_pend;	/* 1 = Stage A1 waiting for iterative lid_x/y/z divmod completion */
	reg a1_lid_use_hold;	/* 1 = Stage A1 step1 uses b_rdata_hold after lid drain */
	reg [WARP_W-1:0] a1_warp;
	reg [15:0] a1_pc;
	reg [UOP_W-1:0] a1_uop;
	reg [SBE_W:0] a1_sbe;
	reg [GRP_W-1:0] a1_grp;
	reg [G-1:0] a1_grp_oh;
	reg a1_step, a1_step_done, a1_needs_step1;
	reg a1_pass, a1_rmode_pass, a1_texsz_rmode;
	reg a1_last;
	reg [3:0] a1_unit;
	reg [7:0] a1_op;
	reg a1_fp_unit, a1_pk_unit;
	reg [5:0] a1_mods_cr;
	reg a1_clr31_1, a1_inv31_1, a1_clr15_1, a1_inv15_1, a1_k31_1, a1_k15_1;
	reg a1_clr31_2, a1_inv31_2, a1_clr15_2, a1_inv15_2, a1_k31_2, a1_k15_2;
	reg a1_clr31_3, a1_inv31_3, a1_clr15_3, a1_inv15_3, a1_k31_3, a1_k15_3;
	reg [6:0] a1_n1, a1_n2, a1_n3;
	reg [7:0] a1_wg_x_r, a1_wg_y_r;
	reg [GRP_W-1:0] a_last_grp_r;	/* registered highest non-empty EXEC group (or G-1 if guarded/disabled) */
	reg a_is_last_r;	/* 1 = current Stage A group is the last group (a_grp == a_last_grp_r) */
	(* keep = "true", dont_touch = "true" *)
	reg [7:0] a_act_pre_r, a_lid_pend_pre_r;
	reg [3:0] a_lid_cnt_r;
	wire [3:0] a_lid_cnt_next;
	wire a_lid_cnt_co_u;
	am_add #(.W(4)) u_lid_cnt (.a(a_lid_cnt_r), .b(4'd0), .ci(1'b1), .s(a_lid_cnt_next), .co(a_lid_cnt_co_u));
	reg       a_wait_s1_r, a_wait_s2_r, a_wait_s3_r, a_wait_s4_r;
	(* keep = "true", dont_touch = "true" *)
	reg [3:0] a_act_ren_r, a_lid_pend_ren_r;
	(* keep = "true", dont_touch = "true" *)
	reg [WARP_W*4-1:0] a_q_warp_rep_r;
	(* dont_touch = "true" *)
	reg [WARP_W-1:0] a_rf_warp_r;
	(* dont_touch = "true" *)
	reg [GRP_W-1:0] a_rf_grp_r;
	(* dont_touch = "true" *)
	reg [5:0] a_rf_r1_r;
	(* dont_touch = "true" *)
	reg [5:0] a_rf_r2_r;
	reg [4:0] a_cr_r3_r;
	reg [6:0] a_rs1_p1_r, a_rs3_p1_r;
	/* Stage B: the group on x_*. */
	reg b_valid, b_last;
	reg b_use_hold;
	reg [2*DW-1:0] b_rdata_hold;
	reg [3:0] b_unit_r;
	reg b_sg_last_r;
	(* dont_touch = "true" *)
	reg [13:1] b_rdy_oh_r;
	(* dont_touch = "true" *)
	reg b_valid_last_r;
	reg [WARP_W-1:0] b_warp;
	reg [15:0] b_pc;
	reg [UOP_W-1:0] b_uop;
	(* keep = "true", equivalent_register_removal = "no" *) reg [UOP_W-1:0] b_uop_pt, b_uop_fp, b_uop_ln, b_uop_lds;
	reg [SBE_W:0] b_sbe;
	reg [GRP_W-1:0] b_grp;
	reg b_pass;
	reg b_step1;
	reg [6:0] b_n1, b_n2, b_n3;
	reg b_is_gpr1, b_is_gpr2, b_is_gpr3;
	reg b_hit_rf_1, b_hit_rf_2, b_hit_rf_3;
	wire [DW-1:0] hold_r1;
	wire [DW-1:0] hold_r2;

	/* Flat 1-hot unit_ready check for REG_IO != 0 */
	wire [13:1] b_not_rdy_vec = b_rdy_oh_r & ~unit_ready[13:1];
	wire b_adv_fast = !(|b_not_rdy_vec);
	wire b_adv_fast_r, b_adv_fast_c, b_adv_fast_x, b_adv_fast_b;
	wire b_adv_fast_b0, b_adv_fast_b1, b_adv_fast_b2, b_adv_fast_b3;
	wire a_lid_pend_ctl, a_act_ctl, a_act_adv, a_step_ctl;
	assign b_adv_fast_r  = b_adv_fast && en_post_opd10[0];
	assign b_adv_fast_c  = b_adv_fast && en_post_opd10[1];
	assign b_adv_fast_x  = b_adv_fast && en_post_opd10[2];
	assign b_adv_fast_b  = b_adv_fast && en_post_opd10[4];
	assign b_adv_fast_b0 = b_adv_fast && en_post_opd10[5];
	assign b_adv_fast_b1 = b_adv_fast && en_post_opd10[6];
	assign b_adv_fast_b2 = b_adv_fast && en_post_opd13[2];
	assign b_adv_fast_b3 = b_adv_fast && en_post_opd13[3];
	assign a_lid_pend_ctl = a_lid_pend_pre_r[7];
	assign a_act_ctl     = a_act_pre_r[7];
	assign a_act_adv     = a_act;
	assign a_step_ctl    = a_step;
	wire r_en_fast   = a_act_ctl && !a_lid_pend_ctl && b_adv_fast_r;
	wire cr_en_fast  = a_act_ctl && !a_lid_pend_ctl && !a_step_ctl && b_adv_fast_c;
	wire x_end_fast  = b_valid_last_r && b_adv_fast_x;

	wire [3:0] b_unit = b_uop[ATG_UOP_UNIT +: 4];
	wire b_rdy = (REG_IO != 0) ? b_adv_fast_b : unit_ready[b_unit];
	wire b_adv = (REG_IO != 0) ? b_adv_fast_b : (!b_valid || b_rdy);
	wire b_adv_1 = (REG_IO != 0) ? b_adv_fast_b0 : (!b_valid || b_rdy);
	wire b_adv_2 = (REG_IO != 0) ? b_adv_fast_b1 : (!b_valid || b_rdy);
	wire b_adv_3 = (REG_IO != 0) ? b_adv_fast_b2 : (!b_valid || b_rdy);
	wire b_adv_4 = (REG_IO != 0) ? b_adv_fast_b3 : (!b_valid || b_rdy);
	assign x_end_out = !sa_opd_out0 && ((REG_IO != 0) ? x_end_fast : (b_valid && b_last && b_rdy));
	wire a0_fire = a_act_adv && !a1_lid_pend && b_adv_fast_b;
	wire a_adv = (REG_IO != 0) ? a0_fire : (a_act_adv && b_adv);
	wire a_adv_1, a_adv_2, a_adv_3, a_adv_3a, a_adv_3b, a_adv_3c;
	assign a_adv_1  = a_adv && en_post_opd10[7];
	assign a_adv_2  = a_adv && en_post_opd10[8];
	assign a_adv_3  = a_adv && en_post_opd10[9];
	assign a_adv_3a = a_adv && en_post_opd10[9];
	assign a_adv_3b = a_adv && en_post_opd10[10];
	assign a_adv_3c = a_adv && en_post_opd13[4];
	wire a_tex_rmode = (a_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_TEX) && a_uop[ATG_UOP_SUB + 4] && (a_uop[ATG_UOP_OP +: 2] != 2'd3);
	wire a_texsz_rmode = (a_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_TEX) && a_uop[ATG_UOP_SUB + 4] && (a_uop[ATG_UOP_OP +: 2] == 2'd3);
	wire a_sd64_op = (a_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_LSU) && (a_uop[ATG_UOP_OP +: 8] == ATG_LSU_SD64);
	wire a_sd64_s0 = a_sd64_op && !a_pair_ctl_r;
	wire a_sd64_a64 = a_sd64_op && a_pair_ctl_r;
	wire a_extra_pass = a_tex_rmode || a_sd64_a64;
	/* A second coordinate pass is pending only before the Register-mode
	 * pass, which is the last one of its group. */
	wire a_wide = a_pair_ctl_r && a_uop[ATG_UOP_USE3] && !a_rmode_pass_r;
	wire a_needs_step1 = !a_rmode_pass_r && (a_uop[ATG_UOP_USE3] || a_pair_ctl_r || a_sd64_s0);
	wire a_step_done = !a_needs_step1 || a_step_ctl;
	wire a_pass_done = (!a_wide || a_pass_ctl) && (!a_extra_pass || a_rmode_pass_r) && a_step_done;

	/*
	 * Dynamic last group (empty-group skip): when SKIP_EMPTY != 0, REG_IO != 0
	 * and G > 1, atg_su_exec exports per-warp registered exec_last_grp (1 cycle
	 * after exec_sl_r) and exec_pend (s1 | s2 | s3 in-flight EXEC updates).
	 * On load (a_load_we_8), capture a_last_grp_r and 1-bit a_is_last_r so
	 * every cycle's a_last is just (a_is_last_r && a_pass_done) — shallower
	 * than comparing a_grp_b_r == G-1 — with zero combinational path from q_exec.
	 * Guarded instructions (EXEC unit, subgroup ops shfl/vote/ballot, mesh export
	 * imm[9]) or instructions loaded while an EXEC update for the same
	 * warp is still in Stage A/B or atg_su_exec s1..s3 (exec_pend) run all G
	 * groups 0..G-1.
	 * Note on warp launch: in atg_su, init_valid -> first i_valid for that warp
	 * traverses sched (1) + u_fetch_skid (1) + fetch/u_ic_req_skid/icache/
	 * ic_rvalid_r (>=4) + u_fet_skid (1) + dec (2) + u_dec_skid (1) + sb (3)
	 * >= 13 cycles (>= 3 cycles), while init_valid -> exec_sl_r -> exec_last_grp
	 * takes 2 cycles (and exec_pend also covers the 1-cycle window after init_valid).
	 */
	wire i_no_skip_uop =
		(i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_EXEC) ||
		((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_LANE) && (i_uop[ATG_UOP_OP +: 8] != ATG_LANE_QD)) ||
		((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_EXP) && i_uop[ATG_UOP_IMM + 9]);
	reg [GRP_W-1:0] i_exec_last_grp;
	reg i_exec_pend;
	integer iwi;
	always @(*) begin
		i_exec_last_grp = exec_last_grp[0 +: GRP_W];
		i_exec_pend     = exec_pend[0];
		for (iwi = 1; iwi < NWARPS; iwi = iwi + 1) begin
			if (i_warp == iwi[WARP_W-1:0]) begin
				i_exec_last_grp = exec_last_grp[iwi*GRP_W +: GRP_W];
				i_exec_pend     = exec_pend[iwi];
			end
		end
	end
	wire i_exec_dirty =
		(a_act && (a_unit_rdy == ATG_UNIT_EXEC) && (a_warp == i_warp)) ||
		((REG_IO != 0) && (a1_v || a1_lid_pend) && (a1_unit == ATG_UNIT_EXEC) && (a1_warp == i_warp)) ||
		(b_valid && (b_unit_r == ATG_UNIT_EXEC) && (b_warp == i_warp)) ||
		i_exec_pend;
	wire [GRP_W-1:0] i_last_grp =
		(SKIP_EMPTY != 0 && REG_IO != 0 && G > 1) ?
			((i_no_skip_uop || i_exec_dirty) ? GRP_MAX : i_exec_last_grp) :
			GRP_MAX;

	wire a_last = a_is_last_r && a_pass_done;
	wire a_last_ex = a_last && en_post_opd9[2];
	wire a_last_kl = a_last && en_post_opd9[3];
	wire a_last_e  = a_last && en_post_opd9[4];
	wire a_last_e1 = a_last && en_post_opd12[14];
	wire a_last_e2 = a_last && en_post_opd12[15];
	wire a_last_b  = a_last && en_post_opd9[5];
	wire a_last_we = a_last && en_post_opd9[6];
	assign i_ready = !a_act_adv || (a_adv && a_last);

	/* Operand numbers; operand 3 is rs1+1 for the PAIR instructions;
	 * operands 1 and 3 are rs3 and rs3+1 on a second pass. */
	wire [6:0] a_r1 = {a_pass_r1_hi ? a_uop[ATG_UOP_RS3 + 3 +: 4] : a_uop[ATG_UOP_RS1 + 3 +: 4],
	                   a_pass_r1_lo ? a_uop[ATG_UOP_RS3 +: 3]     : a_uop[ATG_UOP_RS1 +: 3]};
	wire [6:0] a_n1 = a_r1;
	wire [6:0] a_n2 = a_uop[ATG_UOP_RS2 +: 7];
	wire [6:0] i_rs1_p1, i_rs3_p1, a_rs2_p1;
	wire [GRP_W-1:0] a_grp_next;
	wire ir1_co_unused, ir2_co_unused, ir3_co_unused, ag_co_unused;
	am_add #(.W(7)) u_i_rs1p (.a(i_uop[ATG_UOP_RS1 +: 7]), .b(7'd0), .ci(1'b1), .s(i_rs1_p1), .co(ir1_co_unused));
	am_add #(.W(7)) u_a_rs2p (.a(a_uop[ATG_UOP_RS2 +: 7]), .b(7'd0), .ci(1'b1), .s(a_rs2_p1), .co(ir2_co_unused));
	am_add #(.W(7)) u_i_rs3p (.a(i_uop[ATG_UOP_RS3 +: 7]), .b(7'd0), .ci(1'b1), .s(i_rs3_p1), .co(ir3_co_unused));
	am_add #(.W(GRP_W)) u_a_grp (.a(a_grp), .b({GRP_W{1'b0}}), .ci(1'b1), .s(a_grp_next),
		.co(ag_co_unused));
	wire [6:0] a_n3 = a_sd64_s0 ? a_rs2_p1 : (a_pair_n3_b_r ? (a_pass_r1_n3 ? a_rs3_p1_r : a_rs1_p1_r) : a_uop[ATG_UOP_RS3 +: 7]);
	wire a_uses_lid_w = ((a_n1 >= 7'd109) && (a_n1 <= 7'd111)) ||
	                    ((a_n2 >= 7'd109) && (a_n2 <= 7'd111)) ||
	                    ((a_n3 >= 7'd109) && (a_n3 <= 7'd111));
	wire [4:0] a_n3_opc_lo = a_pair_n3_opc0_r ? (a_pass_r1_n3 ? a_rs3_p1_r[4:0] : a_rs1_p1_r[4:0]) : a_uop[ATG_UOP_RS3 +: 5];
	wire [4:0] a_n3_opc_hi = a_pair_n3_opc1_r ? (a_pass_r1_n3 ? a_rs3_p1_r[4:0] : a_rs1_p1_r[4:0]) : a_uop[ATG_UOP_RS3 +: 5];
	wire [5:0] a_n3_rf = a_sd64_s0 ? a_rs2_p1[5:0] : (a_pair_n3_r ? (a_pass_r1_n3 ? a_rs3_p1_r[5:0] : a_rs1_p1_r[5:0]) : a_uop[ATG_UOP_RS3 +: 6]);

	wire [6:0] a_rf_r1 = a_rmode_pass_r ? (a_sd64_a64 ? a_rs2_p1 : {1'b0, a_uop[ATG_UOP_TEX_HI +: 2], a_uop[ATG_UOP_SUB +: 4]}) : (a_step_ctl ? a_n3 : a_r1);
	wire [6:0] a_rf_r2 = a_rmode_pass_r ? (a_sd64_a64 ? 7'd0 : {1'b0, a_uop[ATG_UOP_SAMP_SLOT +: 6]}) : (a_texsz_rmode ? {1'b0, a_uop[ATG_UOP_TEX_HI +: 2], a_uop[ATG_UOP_SUB +: 4]} : (a_step_ctl ? 7'd0 : a_n2));

	assign r_en = !sa_opd_out0 && ((REG_IO != 0) ? r_en_fast : (a_act && b_adv));
	genvar grn;
	generate
		for (grn = 0; grn < 8; grn = grn + 1) begin : g_ren_rep
			wire ren_g4_s = a_act_ren_r[grn % 4] && !a_lid_pend_ren_r[grn % 4];
			assign r_en_rep[grn] = !sa_opd_out1 && ((REG_IO != 0) ? (ren_g4_s && b_adv_fast_r) : r_en);
		end
	endgenerate
	assign r_warp = a_rf_warp_r;
	assign r_grp = a_rf_grp_r;
	assign r_regs = {a_rf_r2_r, a_rf_r1_r};
	assign cr_en = !sa_opd_out0 && ((REG_IO != 0) ? cr_en_fast : (a_act && b_adv && (!a_needs_step1 || !a_step)));
	wire [4:0] a_n1_cr, a_n2_cr, a_n3_cr;
	wire [4:0] a_n1_opc_0, a_n1_opc_0h, a_n1_opc_1, a_n1_opc_2, a_n1_opc_3;
	wire [4:0] a_n2_opc_0, a_n2_opc_0h, a_n2_opc_1, a_n2_opc_2, a_n2_opc_3;
	wire [4:0] a_n3_opc_0, a_n3_opc_0h, a_n3_opc_1, a_n3_opc_2, a_n3_opc_3;

	assign a_n1_cr    = (REG_IO != 0) ? a_rf_r1_r[4:0] : a_n1[4:0];
	assign a_n2_cr    = (REG_IO != 0) ? a_rf_r2_r[4:0] : a_n2[4:0];
	assign a_n3_cr    = (REG_IO != 0) ? a_cr_r3_r      : a_n3[4:0];
	assign a_n1_opc_0  = a_n1[4:0];
	assign a_n1_opc_0h = a_n1[4:0] & {5{en_post_opd16[5]}};
	assign a_n1_opc_1  = a_n1[4:0] & {5{en_post_opd16[6]}};
	assign a_n1_opc_2  = a_n1[4:0] & {5{en_post_opd14[13]}};
	assign a_n1_opc_3  = a_n1[4:0] & {5{en_post_opd14[14]}};
	assign a_n2_opc_0  = a_n2[4:0];
	assign a_n2_opc_0h = a_n2[4:0] & {5{en_post_opd16[7]}};
	assign a_n2_opc_1  = a_n2[4:0] & {5{en_post_opd16[8]}};
	assign a_n2_opc_2  = a_n2[4:0] & {5{en_post_opd14[15]}};
	assign a_n2_opc_3  = a_n2[4:0] & {5{en_post_opd15[0]}};
	assign a_n3_opc_0  = a_n3_opc_lo;
	assign a_n3_opc_0h = a_n3_opc_lo & {5{en_post_opd16[9]}};
	assign a_n3_opc_1  = a_n3_opc_lo & {5{en_post_opd16[10]}};
	assign a_n3_opc_2  = a_n3_opc_hi & {5{en_post_opd15[1]}};
	assign a_n3_opc_3  = a_n3_opc_hi & {5{en_post_opd15[2]}};

	assign cr_idx = {a_n3_cr, a_n2_cr, a_n1_cr};

	wire a_match_wb_1 = fwd_wb_valid && (a_n1 < 7'd63) && (fwd_wb_rd < 7'd63) &&
	                    (fwd_wb_warp == a_warp) && (fwd_wb_grp == a_grp_m_r) && (fwd_wb_rd[5:0] == a_n1[5:0]);
	wire a_match_wb_2 = fwd_wb_valid && (a_n2 < 7'd63) && (fwd_wb_rd < 7'd63) &&
	                    (fwd_wb_warp == a_warp) && (fwd_wb_grp == a_grp_m_r) && (fwd_wb_rd[5:0] == a_n2[5:0]);
	wire a_match_wb_3 = fwd_wb_valid && (a_n3 < 7'd63) && (fwd_wb_rd < 7'd63) &&
	                    (fwd_wb_warp == a_warp) && (fwd_wb_grp == a_grp_m_r) && (fwd_wb_rd[5:0] == a_n3[5:0]);

	wire a_match_alu_ex4_1 = fwd_alu_ex3_valid && (a_n1 < 7'd63) && (fwd_alu_ex3_rd < 7'd63) &&
	                         (fwd_alu_ex3_warp == a_warp) && (fwd_alu_ex3_grp == a_grp_m_r) && (fwd_alu_ex3_rd[5:0] == a_n1[5:0]);
	wire a_match_alu_ex4_2 = fwd_alu_ex3_valid && (a_n2 < 7'd63) && (fwd_alu_ex3_rd < 7'd63) &&
	                         (fwd_alu_ex3_warp == a_warp) && (fwd_alu_ex3_grp == a_grp_m_r) && (fwd_alu_ex3_rd[5:0] == a_n2[5:0]);
	wire a_match_alu_ex4_3 = fwd_alu_ex3_valid && (a_n3 < 7'd63) && (fwd_alu_ex3_rd < 7'd63) &&
	                         (fwd_alu_ex3_warp == a_warp) && (fwd_alu_ex3_grp == a_grp_m_r) && (fwd_alu_ex3_rd[5:0] == a_n3[5:0]);

	wire a_match_alu_ex5_1 = fwd_alu_ex4_valid && (a_n1 < 7'd63) && (fwd_alu_ex4_rd < 7'd63) &&
	                         (fwd_alu_ex4_warp == a_warp) && (fwd_alu_ex4_grp == a_grp_m_r) && (fwd_alu_ex4_rd[5:0] == a_n1[5:0]);
	wire a_match_alu_ex5_2 = fwd_alu_ex4_valid && (a_n2 < 7'd63) && (fwd_alu_ex4_rd < 7'd63) &&
	                         (fwd_alu_ex4_warp == a_warp) && (fwd_alu_ex4_grp == a_grp_m_r) && (fwd_alu_ex4_rd[5:0] == a_n2[5:0]);
	wire a_match_alu_ex5_3 = fwd_alu_ex4_valid && (a_n3 < 7'd63) && (fwd_alu_ex4_rd < 7'd63) &&
	                         (fwd_alu_ex4_warp == a_warp) && (fwd_alu_ex4_grp == a_grp_m_r) && (fwd_alu_ex4_rd[5:0] == a_n3[5:0]);

	reg b_hit_alu_ex4_1, b_hit_alu_ex4_2, b_hit_alu_ex4_3;
	reg b_hit_alu_ex5_1, b_hit_alu_ex5_2, b_hit_alu_ex5_3;
	reg [159:0] b_q_info;
	reg [47:0] b_q_ext;

	/* Stage A precomputation registers for REG_IO != 0 */
	(* dont_touch = "true" *)
	reg [2:0] a_k1_r, a_k2_r, a_k3_r;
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


	/* sub9_fn is used 1 bit/cycle in iterative divider (<= 10 cmos3/cycle) */
	reg [NPHYS-1:0] a_cov_g_r;
	reg [31:0] a_info_r;

	/* Buffered q_info[ATG_WI_FRONT] (6 copies, <= 17 loads each) */
	(* dont_touch = "true" *)
	wire qi_front_1a = q_info[ATG_WI_FRONT];
	(* dont_touch = "true" *)
	wire qi_front_1b = q_info[ATG_WI_FRONT];
	(* dont_touch = "true" *)
	wire qi_front_2a = q_info[ATG_WI_FRONT];
	(* dont_touch = "true" *)
	wire qi_front_2b = q_info[ATG_WI_FRONT];
	(* dont_touch = "true" *)
	wire qi_front_3a = q_info[ATG_WI_FRONT];
	(* dont_touch = "true" *)
	wire qi_front_3b = q_info[ATG_WI_FRONT];

	/* Per-slice replicated enables for Stage A0 precomputation, Stage A1->B, and Stage A0 load */
	wire [7:0] a_pre_k_en;
	wire a_pre_cl_en0 = (REG_IO != 0) && a_act_pre_r[0] && !a_lid_pend_pre_r[0] && b_adv_fast_b;
	wire a_pre_cl_en1 = (REG_IO != 0) && a_act_pre_r[1] && !a_lid_pend_pre_r[1] && b_adv_fast_b;
	assign a_pre_k_en[0] = (REG_IO != 0) && a_act_pre_r[2] && !a_lid_pend_pre_r[2] && b_adv_fast_b && en_post_opd11[13];
	assign a_pre_k_en[1] = (REG_IO != 0) && a_act_pre_r[2] && !a_lid_pend_pre_r[2] && b_adv_fast_b && en_post_opd11[14];
	assign a_pre_k_en[2] = (REG_IO != 0) && a_act_pre_r[3] && !a_lid_pend_pre_r[3] && b_adv_fast_b && en_post_opd11[15];
	assign a_pre_k_en[3] = (REG_IO != 0) && a_act_pre_r[3] && !a_lid_pend_pre_r[3] && b_adv_fast_b && en_post_opd14[0];
	assign a_pre_k_en[4] = (REG_IO != 0) && a_act_pre_r[4] && !a_lid_pend_pre_r[4] && b_adv_fast_b && en_post_opd16[0];
	assign a_pre_k_en[5] = (REG_IO != 0) && a_act_pre_r[4] && !a_lid_pend_pre_r[4] && b_adv_fast_b && en_post_opd16[1];
	assign a_pre_k_en[6] = (REG_IO != 0) && a_act_pre_r[5] && !a_lid_pend_pre_r[5] && b_adv_fast_b && en_post_opd16[2];
	assign a_pre_k_en[7] = (REG_IO != 0) && a_act_pre_r[5] && !a_lid_pend_pre_r[5] && b_adv_fast_b && en_post_opd16[3];
	wire a_pre_we_0  = (REG_IO != 0) && a_act_pre_r[6] && !a_lid_pend_pre_r[6] && b_adv_fast_b && en_post_opd15[3];
	wire a_pre_we_1  = (REG_IO != 0) && a_act_pre_r[0] && !a_lid_pend_pre_r[0] && b_adv_fast_b && en_post_opd15[4];
	wire a_pre_we_2  = (REG_IO != 0) && a_act_pre_r[1] && !a_lid_pend_pre_r[1] && b_adv_fast_b && en_post_opd15[5];
	wire a_pre_we_3  = (REG_IO != 0) && a_act_pre_r[2] && !a_lid_pend_pre_r[2] && b_adv_fast_b && en_post_opd15[6];
	wire a_pre_we_4  = (REG_IO != 0) && a_act_pre_r[3] && !a_lid_pend_pre_r[3] && b_adv_fast_b && en_post_opd15[7];
	wire a_pre_we_5  = (REG_IO != 0) && a_act_pre_r[4] && !a_lid_pend_pre_r[4] && b_adv_fast_b && en_post_opd15[8];
	wire a_pre_we_6  = (REG_IO != 0) && a_act_pre_r[5] && !a_lid_pend_pre_r[5] && b_adv_fast_b;
	wire a_pre_we_7a = (REG_IO != 0) && a_act_pre_r[6] && !a_lid_pend_pre_r[6] && b_adv_fast_b && en_post_opd15[9];
	wire a_pre_we_7b = (REG_IO != 0) && a_act_pre_r[0] && !a_lid_pend_pre_r[0] && b_adv_fast_b && en_post_opd15[10];
	wire a_pre_we_7c = (REG_IO != 0) && a_act_pre_r[1] && !a_lid_pend_pre_r[1] && b_adv_fast_b && en_post_opd15[11];

	wire a_act_en  = a_act;
	wire a_step_en = a_step;
	wire [NPHYS-1:0] a_stgb_en_g;
	wire [NPHYS-1:0] a_hold_en_g;
	genvar geg;
	generate
		for (geg = 0; geg < NPHYS; geg = geg + 1) begin : g_en_grp
			assign a_stgb_en_g[geg] = ((REG_IO != 0) ? (a1_v && a1_step_done && b_adv_fast_b) : (b_adv && a_act_en && a_step_done)) && en_post_opd5[geg % 8];
			assign a_hold_en_g[geg] = ((REG_IO == 0) && a_step_en && b_adv) && en_post_opd5[8 + (geg % 8)];
		end
	endgenerate

	wire a_stgb_ctl_base = (REG_IO != 0) ? (a1_v && a1_step_done && b_adv_fast_b) : (b_adv && a_act_en && a_step_done);
	wire a_stgb_ctl_0 = a_stgb_ctl_base && en_post_opd12[0];
	wire a_stgb_ctl_1 = a_stgb_ctl_base && en_post_opd12[1];
	wire a_stgb_ctl_2 = a_stgb_ctl_base && en_post_opd12[2];
	wire a_stgb_ctl_3 = a_stgb_ctl_base && en_post_opd12[3];
	wire b_ctl_we_0, b_ctl_we_1, b_ctl_we_2, b_ctl_we_3, b_ctl_we_4, b_ctl_we_5, b_ctl_we_6, b_ctl_we_7;
	wire b_ctl_we_8, b_ctl_we_9, b_ctl_we_9a, b_ctl_we_9b, b_ctl_we_9c, b_ctl_we_9d, b_ctl_we_9e, b_ctl_we_9f;
	wire b_ctl_we_10, b_ctl_we_11, b_ctl_we_12, b_ctl_we_13, b_ctl_we_14, b_ctl_we_14b;
	wire [8:2] b_ctl_we_pt, b_ctl_we_fp, b_ctl_we_ln;
	assign b_ctl_we_0  = a_stgb_ctl_0 && en_post_opd0[0];
	assign b_ctl_we_1  = a_stgb_ctl_0 && en_post_opd0[1];
	assign b_ctl_we_2  = a_stgb_ctl_0 && en_post_opd0[2];
	assign b_ctl_we_3  = a_stgb_ctl_0 && en_post_opd0[3];
	assign b_ctl_we_4  = a_stgb_ctl_0 && en_post_opd0[4];
	assign b_ctl_we_5  = a_stgb_ctl_0 && en_post_opd0[5];
	assign b_ctl_we_6  = a_stgb_ctl_0 && en_post_opd0[6];
	assign b_ctl_we_7  = a_stgb_ctl_0 && en_post_opd0[7];
	assign b_ctl_we_8  = a_stgb_ctl_0 && en_post_opd0[8];
	assign b_ctl_we_9  = a_stgb_ctl_0 && en_post_opd0[9];
	assign b_ctl_we_9a = a_stgb_ctl_1 && en_post_opd0[10];
	assign b_ctl_we_9b = a_stgb_ctl_1 && en_post_opd0[11];
	assign b_ctl_we_9c = a_stgb_ctl_1 && en_post_opd6[2];
	assign b_ctl_we_9d = a_stgb_ctl_1 && en_post_opd6[3];
	assign b_ctl_we_9e = a_stgb_ctl_1 && en_post_opd6[4];
	assign b_ctl_we_9f = a_stgb_ctl_1 && en_post_opd6[5];
	assign b_ctl_we_10  = a_stgb_ctl_1 && en_post_opd0[12];
	assign b_ctl_we_11  = a_stgb_ctl_1 && en_post_opd0[13];
	assign b_ctl_we_12  = a_stgb_ctl_1 && en_post_opd0[14];
	assign b_ctl_we_13  = a_stgb_ctl_1 && en_post_opd0[15];
	assign b_ctl_we_14  = a_stgb_ctl_1 && en_post_opd1[0];
	assign b_ctl_we_14b = a_stgb_ctl_1 && en_post_opd14[8];
	genvar gbc;
	generate
		for (gbc = 2; gbc <= 8; gbc = gbc + 1) begin : g_bcwe_uop
			assign b_ctl_we_pt[gbc] = a_stgb_ctl_2 && en_post_opd1[gbc - 1];
			assign b_ctl_we_fp[gbc] = ((gbc < 6) ? a_stgb_ctl_2 : a_stgb_ctl_3) && en_post_opd1[gbc + 6];
			assign b_ctl_we_ln[gbc] = a_stgb_ctl_3 && en_post_opd2[gbc - 2];
		end
	endgenerate

	wire a_load_we_base = !a_act || (a_adv && a_last_we);
	wire a_load_we_raw_0 = a_load_we_base && en_post_opd12[4];
	wire a_load_we_raw_1 = a_load_we_base && en_post_opd12[5];
	wire a_load_we_raw_2 = a_load_we_base && en_post_opd12[6];
	wire a_load_we_raw_3 = a_load_we_base && en_post_opd12[7];
	wire a_load_we_0, a_load_we_1, a_load_we_2, a_load_we_3, a_load_we_4;
	wire a_load_we_5, a_load_we_6, a_load_we_7, a_load_we_7a, a_load_we_7b, a_load_we_7b1, a_load_we_7c, a_load_we_7d, a_load_we_7e, a_load_we_7f, a_load_we_7g, a_load_we_7h, a_load_we_7i;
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
	assign i_warp_a     = i_warp;
	assign i_warp_q     = i_warp;
	assign i_warp_rf    = i_warp;

	wire [DW-1:0] b_early_va, b_early_vb, b_early_vc;
	reg b_use_rf1, b_use_rf2, b_use_rf3;
	(* keep = "true", dont_touch = "true" *)
	reg [NPHYS*4-1:0] b_use_rf1_rep, b_use_rf2_rep, b_use_rf3_rep;
	reg b_clr31_1, b_inv31_1, b_clr15_1, b_inv15_1;
	reg b_clr31_2, b_inv31_2, b_clr15_2, b_inv15_2;
	reg b_clr31_3, b_inv31_3, b_clr15_3, b_inv15_3;
	reg [2*NPHYS-1:0] b_mask_r;
	reg [31:0] b_info_r;

	wire [4:0] a_grp_base = (G > 1) ? {a_grp, {($clog2(NPHYS)){1'b0}}} : 5'd0;
	wire [4:0] a_grp_base_cl, a_grp_base_e0, a_grp_base_e1;
	assign a_grp_base_cl = a_grp_base_cl_r;
	assign a_grp_base_e0 = a_grp_base_e0_r;
	assign a_grp_base_e1 = a_grp_base_e1_r;
	wire [3:0] a_cl_hi0 = {1'b0, q_info[ATG_WI_LID+5 +: 3]};
	wire [3:0] a_cl_hi1;
	wire a_cl_hi_co_unused;
	am_add #(.W(4)) u_acl_hi (.a(a_cl_hi0), .b(4'd1), .ci(1'b0), .s(a_cl_hi1), .co(a_cl_hi_co_unused));
	wire [DW-1:0] a_cl_comb;
	wire [DW-1:0] a_vtx_r, a_inst_r;
	(* ram_style = "distributed" *) reg [31:0] sys_vtx_mem  [0:(1<<(WARP_W+5))-1];
	(* ram_style = "distributed" *) reg [31:0] sys_inst_mem [0:(1<<(WARP_W+5))-1];
	always @(posedge clk) begin
		if (vl_sys_we && !vl_sys_sel)
			sys_vtx_mem[{vl_sys_warp, vl_sys_lane}] <= vl_sys_data;
		if (vl_sys_we &&  vl_sys_sel)
			sys_inst_mem[{vl_sys_warp, vl_sys_lane}] <= vl_sys_data;
	end
	wire [NPHYS-1:0] a_cl_co_unused;
	genvar la;
	generate
		for (la = 0; la < NPHYS; la = la + 1) begin : g_acl
			wire [4:0] a_ln = a_grp_base_cl[4:0] | la[4:0];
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
			(* shreg_extract = "no" *) reg [5:0] a_cl_s_l;
			(* shreg_extract = "no" *) reg [9:0] a_dm_x_s12_l, a_dm_y_s12_l;
			(* shreg_extract = "no" *) reg [7:0] a_lidx_l, a_lidy_l, a_lidz_l, a_wg_x_l, a_wg_y_l;
			(* shreg_extract = "no" *) reg [7:0] a_div_n_l, a_div_r_l, a_div_q_l;
			(* shreg_extract = "no" *) reg       a_wg_z_zero_l, a_wg_y_zero_l;
			(* shreg_extract = "no" *) reg [31:0] a_vtx_l, a_inst_l;
			wire a_cl_we_l = (REG_IO != 0) && a_act_pre_r[la % 7] && !a_lid_pend_pre_r[la % 7] && b_adv_fast_b && en_post_opd11[la % 8];
			wire a_wg_x_pow2_in = (q_ext[7:0] == 8'd1) || (q_ext[7:0] == 8'd2) || (q_ext[7:0] == 8'd4) || (q_ext[7:0] == 8'd8) ||
			                      (q_ext[7:0] == 8'd16) || (q_ext[7:0] == 8'd32) || (q_ext[7:0] == 8'd64) || (q_ext[7:0] == 8'd128);
			wire a_wg_y_pow2_in = (q_ext[15:8] == 8'd2) || (q_ext[15:8] == 8'd4) || (q_ext[15:8] == 8'd8) ||
			                      (q_ext[15:8] == 8'd16) || (q_ext[15:8] == 8'd32) || (q_ext[15:8] == 8'd64) || (q_ext[15:8] == 8'd128);
			wire [7:0] a_x_p2_rem_l =
				(q_ext[7:0] == 8'd1)   ? 8'd0 :
				(q_ext[7:0] == 8'd2)   ? {7'd0, a_cl_s[0]} :
				(q_ext[7:0] == 8'd4)   ? {6'd0, a_cl_s[1:0]} :
				(q_ext[7:0] == 8'd8)   ? {5'd0, a_cl_s[2:0]} :
				(q_ext[7:0] == 8'd16)  ? {4'd0, a_cl_s[3:0]} :
				(q_ext[7:0] == 8'd32)  ? {3'd0, a_cl_s[4:0]} :
				(q_ext[7:0] == 8'd64)  ? {2'd0, a_cl_s[5:0]} :
				                         {1'd0, a_cl_s[6:0]};
			wire [7:0] a_x_p2_q_l =
				(q_ext[7:0] == 8'd1)   ? a_cl_s[7:0] :
				(q_ext[7:0] == 8'd2)   ? {1'd0, a_cl_s[7:1]} :
				(q_ext[7:0] == 8'd4)   ? {2'd0, a_cl_s[7:2]} :
				(q_ext[7:0] == 8'd8)   ? {3'd0, a_cl_s[7:3]} :
				(q_ext[7:0] == 8'd16)  ? {4'd0, a_cl_s[7:4]} :
				(q_ext[7:0] == 8'd32)  ? {5'd0, a_cl_s[7:5]} :
				(q_ext[7:0] == 8'd64)  ? {6'd0, a_cl_s[7:6]} :
				                         {7'd0, a_cl_s[7]};
			wire [7:0] a_y_in_p2_rem_l =
				(q_ext[15:8] == 8'd2)  ? {7'd0, a_x_p2_q_l[0]} :
				(q_ext[15:8] == 8'd4)  ? {6'd0, a_x_p2_q_l[1:0]} :
				(q_ext[15:8] == 8'd8)  ? {5'd0, a_x_p2_q_l[2:0]} :
				(q_ext[15:8] == 8'd16) ? {4'd0, a_x_p2_q_l[3:0]} :
				(q_ext[15:8] == 8'd32) ? {3'd0, a_x_p2_q_l[4:0]} :
				(q_ext[15:8] == 8'd64) ? {2'd0, a_x_p2_q_l[5:0]} :
				                         {1'd0, a_x_p2_q_l[6:0]};
			wire [7:0] a_y_in_p2_q_l =
				(q_ext[15:8] == 8'd2)  ? {1'd0, a_x_p2_q_l[7:1]} :
				(q_ext[15:8] == 8'd4)  ? {2'd0, a_x_p2_q_l[7:2]} :
				(q_ext[15:8] == 8'd8)  ? {3'd0, a_x_p2_q_l[7:3]} :
				(q_ext[15:8] == 8'd16) ? {4'd0, a_x_p2_q_l[7:4]} :
				(q_ext[15:8] == 8'd32) ? {5'd0, a_x_p2_q_l[7:5]} :
				(q_ext[15:8] == 8'd64) ? {6'd0, a_x_p2_q_l[7:6]} :
				                         {7'd0, a_x_p2_q_l[7]};
			wire a_wg_x_pow2_l = (a_wg_x_l == 8'd1) || (a_wg_x_l == 8'd2) || (a_wg_x_l == 8'd4) || (a_wg_x_l == 8'd8) ||
			                     (a_wg_x_l == 8'd16) || (a_wg_x_l == 8'd32) || (a_wg_x_l == 8'd64) || (a_wg_x_l == 8'd128);
			wire a_wg_y_pow2_l = (a_wg_y_l == 8'd2) || (a_wg_y_l == 8'd4) || (a_wg_y_l == 8'd8) ||
			                     (a_wg_y_l == 8'd16) || (a_wg_y_l == 8'd32) || (a_wg_y_l == 8'd64) || (a_wg_y_l == 8'd128);
			wire [7:0] a_div_d_l = (a_wg_x_pow2_l || ((|a_wg_x_l[7:4]) ? a_lid_cnt_r[2] : a_lid_cnt_r[3])) ? a_wg_y_l : a_wg_x_l;
			wire [9:0] a_div_sub_l = sub9_fn({a_div_r_l, a_div_n_l[7]}, {1'b0, a_div_d_l});
			wire       a_div_take_l = !a_div_sub_l[9];
			wire [7:0] a_div_r_next_l = a_div_take_l ? a_div_sub_l[7:0] : {a_div_r_l[6:0], a_div_n_l[7]};
			wire [7:0] a_div_q_next_l = {a_div_q_l[6:0], a_div_take_l};
			wire [7:0] a_lidy_p2_l =
				(a_wg_y_l == 8'd2)   ? {7'd0, a_div_q_next_l[0]} :
				(a_wg_y_l == 8'd4)   ? {6'd0, a_div_q_next_l[1:0]} :
				(a_wg_y_l == 8'd8)   ? {5'd0, a_div_q_next_l[2:0]} :
				(a_wg_y_l == 8'd16)  ? {4'd0, a_div_q_next_l[3:0]} :
				(a_wg_y_l == 8'd32)  ? {3'd0, a_div_q_next_l[4:0]} :
				(a_wg_y_l == 8'd64)  ? {2'd0, a_div_q_next_l[5:0]} :
				                       {1'd0, a_div_q_next_l[6:0]};
			wire [7:0] a_lidz_p2_l =
				(a_wg_y_l == 8'd2)   ? {1'd0, a_div_q_next_l[7:1]} :
				(a_wg_y_l == 8'd4)   ? {2'd0, a_div_q_next_l[7:2]} :
				(a_wg_y_l == 8'd8)   ? {3'd0, a_div_q_next_l[7:3]} :
				(a_wg_y_l == 8'd16)  ? {4'd0, a_div_q_next_l[7:4]} :
				(a_wg_y_l == 8'd32)  ? {5'd0, a_div_q_next_l[7:5]} :
				(a_wg_y_l == 8'd64)  ? {6'd0, a_div_q_next_l[7:6]} :
				                       {7'd0, a_div_q_next_l[7]};

			always @(posedge clk or posedge rst_s1_p[0]) begin
				if (rst_s1_p[0]) begin
					a_cl_l        <= 9'd0;
					a_cl_s_l      <= 6'd0;
					a_dm_x_s12_l  <= 10'd0;
					a_dm_y_s12_l  <= 10'd0;
					a_lidx_l      <= 8'd0;
					a_div_n_l     <= 8'd0;
					a_div_r_l     <= 8'd0;
					a_div_q_l     <= 8'd0;
					a_lidy_l      <= 8'd0;
					a_lidz_l      <= 8'd0;
					a_wg_x_l      <= 8'd0;
					a_wg_y_l      <= 8'd0;
					a_wg_z_zero_l <= 1'b0;
					a_wg_y_zero_l <= 1'b0;
					a_vtx_l       <= 32'd0;
					a_inst_l      <= 32'd0;
				end else begin
					if (a_cl_we_l) begin
						a_cl_l        <= a_cl_s;
						a_wg_x_l      <= q_ext[7:0];
						a_wg_y_l      <= q_ext[15:8];
						a_wg_z_zero_l <= (q_ext[7:0] == 8'd0);
						a_wg_y_zero_l <= (q_ext[15:8] == 8'd0);
						a_lidx_l      <= a_wg_x_pow2_in ? a_x_p2_rem_l : a_cl_s[7:0];
						a_lidy_l      <= (a_wg_x_pow2_in && (q_ext[15:8] == 8'd0)) ? a_x_p2_q_l :
						                 (a_wg_x_pow2_in && a_wg_y_pow2_in) ? a_y_in_p2_rem_l : 8'd0;
						a_lidz_l      <= (a_wg_x_pow2_in && (q_ext[15:8] == 8'd1)) ? a_x_p2_q_l :
						                 (a_wg_x_pow2_in && a_wg_y_pow2_in) ? a_y_in_p2_q_l : 8'd0;
						a_div_n_l     <= a_wg_x_pow2_in ? ((q_ext[7:0] == 8'd1) ? a_x_p2_q_l : {a_x_p2_q_l[6:0], 1'b0}) :
						                 ((|q_ext[7:4]) ? {a_cl_s[3:0], 4'd0} : a_cl_s[7:0]);
						a_div_r_l     <= (!a_wg_x_pow2_in && (|q_ext[7:4])) ? {4'd0, a_cl_s[7:4]} : 8'd0;
						a_div_q_l     <= 8'd0;
						a_vtx_l       <= (q_info[ATG_WI_KIND +: 2] == 2'd0) ? sys_vtx_mem[{a_q_warp, a_ln}] : 32'd0;
						a_inst_l      <= (q_info[ATG_WI_KIND +: 2] == 2'd0) ? sys_inst_mem[{a_q_warp, a_ln}] : 32'd0;
					end else if ((REG_IO != 0) && a_wait_s1_r) begin : blk_div_step
						reg div_phase_y;
						reg div_last_x;
						reg div_last_y;
						div_phase_y = a_wg_x_pow2_l || ((|a_wg_x_l[7:4]) ? a_lid_cnt_r[2] : a_lid_cnt_r[3]);
						div_last_x  = (|a_wg_x_l[7:4]) ? (a_lid_cnt_r[1:0] == 2'd3) : (a_lid_cnt_r[2:0] == 3'd7);
						div_last_y  = a_wg_x_pow2_l ? ((a_wg_x_l == 8'd1) ? (a_lid_cnt_r[2:0] == 3'd7) : (a_lid_cnt_r[2:0] == 3'd6)) :
						              ((|a_wg_x_l[7:4]) ? ((|a_wg_y_l[7:1]) ? (a_lid_cnt_r[2:0] == 3'd6) : (a_lid_cnt_r[1:0] == 2'd3)) : (a_lid_cnt_r[2:0] == 3'd7));
						if (!div_phase_y) begin
							if (!a_wg_z_zero_l) begin
								a_div_r_l <= div_last_x ? ((|a_wg_x_l[7:4]) && (|a_wg_y_l[7:1]) ? {7'd0, a_div_q_next_l[3]} : 8'd0) : a_div_r_next_l;
								a_div_q_l <= div_last_x ? 8'd0 : a_div_q_next_l;
								a_div_n_l <= div_last_x ? ((|a_wg_x_l[7:4]) ? ((|a_wg_y_l[7:1]) ? {a_div_q_next_l[2:0], 5'd0} : {a_div_q_next_l[3:0], 4'd0}) : a_div_q_next_l) : {a_div_n_l[6:0], 1'b0};
								if (div_last_x) begin
									a_lidx_l <= a_div_r_next_l;
									if (a_wg_y_zero_l) begin
										a_lidy_l <= a_div_q_next_l;
										a_lidz_l <= 8'd0;
									end else if (a_wg_y_l == 8'd1) begin
										a_lidy_l <= 8'd0;
										a_lidz_l <= a_div_q_next_l;
									end else if (a_wg_y_pow2_l) begin
										a_lidy_l <= a_lidy_p2_l;
										a_lidz_l <= a_lidz_p2_l;
									end
								end
							end
						end else begin
							if (!a_wg_z_zero_l && !a_wg_y_zero_l && (a_wg_y_l != 8'd1)) begin
								a_div_r_l <= a_div_r_next_l;
								a_div_q_l <= a_div_q_next_l;
								a_div_n_l <= {a_div_n_l[6:0], 1'b0};
								if (div_last_y) begin
									a_lidy_l <= a_div_r_next_l;
									a_lidz_l <= a_div_q_next_l;
								end
							end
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

	wire [G-1:0] a_ex_oh_eff = (REG_IO != 0) ? a1_grp_oh : a_grp_oh_ex_r;
	wire [G-1:0] a_kl_oh_eff = (REG_IO != 0) ? a1_grp_oh : a_grp_oh_kl_r;
	reg [NPHYS-1:0] a_exec_g, a_kill_g, a_cov_g;
	integer agi;
	always @(*) begin
		a_exec_g = {NPHYS{1'b0}};
		a_kill_g = {NPHYS{1'b0}};
		a_cov_g  = {NPHYS{1'b0}};
		for (agi = 0; agi < 32/NPHYS; agi = agi + 1) begin
			a_exec_g = a_exec_g | ({NPHYS{a_ex_oh_eff[agi]}} & q_exec[agi*NPHYS +: NPHYS]);
			a_kill_g = a_kill_g | ({NPHYS{a_kl_oh_eff[agi]}} & q_killed[agi*NPHYS +: NPHYS]);
			a_cov_g  = a_cov_g  | ({NPHYS{a_grp_oh_cv_r[agi]}} & q_info[ATG_WI_MASK + agi*NPHYS +: NPHYS]);
		end
	end

	wire [3:0] a_unit = a_uop[ATG_UOP_UNIT +: 4];
	wire [7:0] a_op = a_uop[ATG_UOP_OP +: 8];
	wire [6:0] a_mods = a_uop[ATG_UOP_MOD +: 7];
	wire [3:0] a_unit_cr, a_unit_e0, a_unit_e1, a_unit_rdy;
	wire [5:0] a_mods_cr, a_mods_e0, a_mods_e1;
	assign a_unit_cr     = a_unit_cr_r;
	assign a_unit_e0     = a_unit_e0_r;
	assign a_unit_e1     = a_unit_e1_r;
	assign a_unit_rdy    = a_unit_rdy_r;
	assign a_mods_cr     = a_mods_cr_r;
	assign a_mods_e0     = a_mods_e0_r;
	assign a_mods_e1     = a_mods_e1_r;
	wire a_fp_cr = a_unit_cr == ATG_UNIT_FPU || a_unit_cr == ATG_UNIT_XU;
	wire a_pk_cr = a_unit_cr == ATG_UNIT_PK;
	wire a_fp_unit = a_fp_cr;
	wire a_pk_unit = a_pk_cr;
	wire a_clr31_1_cr_eff = (REG_IO != 0) ? a1_clr31_1 : a_clr31_1_cr_r;
	wire a_inv31_1_cr_eff = (REG_IO != 0) ? a1_inv31_1 : a_inv31_1_cr_r;
	wire a_clr15_1_cr_eff = (REG_IO != 0) ? a1_clr15_1 : a_clr15_1_cr_r;
	wire a_inv15_1_cr_eff = (REG_IO != 0) ? a1_inv15_1 : a_inv15_1_cr_r;
	wire a_clr31_2_cr_eff = (REG_IO != 0) ? a1_clr31_2 : a_clr31_2_cr_r;
	wire a_inv31_2_cr_eff = (REG_IO != 0) ? a1_inv31_2 : a_inv31_2_cr_r;
	wire a_clr15_2_cr_eff = (REG_IO != 0) ? a1_clr15_2 : a_clr15_2_cr_r;
	wire a_inv15_2_cr_eff = (REG_IO != 0) ? a1_inv15_2 : a_inv15_2_cr_r;
	wire a_clr31_3_cr_eff = (REG_IO != 0) ? a1_clr31_3 : a_clr31_3_cr_r;
	wire a_inv31_3_cr_eff = (REG_IO != 0) ? a1_inv31_3 : a_inv31_3_cr_r;
	wire a_clr15_3_cr_eff = (REG_IO != 0) ? a1_clr15_3 : a_clr15_3_cr_r;
	wire a_inv15_3_cr_eff = (REG_IO != 0) ? a1_inv15_3 : a_inv15_3_cr_r;
	wire [31:0] cr_fmod1 = {(cr_data[31] & ~a_clr31_1_cr_eff) ^ a_inv31_1_cr_eff, cr_data[30:16], (cr_data[15] & ~a_clr15_1_cr_eff) ^ a_inv15_1_cr_eff, cr_data[14:0]};
	wire [31:0] cr_fmod2 = {(cr_data[63] & ~a_clr31_2_cr_eff) ^ a_inv31_2_cr_eff, cr_data[62:48], (cr_data[47] & ~a_clr15_2_cr_eff) ^ a_inv15_2_cr_eff, cr_data[46:32]};
	wire [31:0] cr_fmod3 = {(cr_data[95] & ~a_clr31_3_cr_eff) ^ a_inv31_3_cr_eff, cr_data[94:80], (cr_data[79] & ~a_clr15_3_cr_eff) ^ a_inv15_3_cr_eff, cr_data[78:64]};
	wire [31:0] q_fmod1  = {(q_exec[31]  & ~a_clr31_1_cr_eff) ^ a_inv31_1_cr_eff, q_exec[30:16],  (q_exec[15]  & ~a_clr15_1_cr_eff) ^ a_inv15_1_cr_eff, q_exec[14:0]};
	wire [31:0] q_fmod2  = {(q_exec[31]  & ~a_clr31_2_cr_eff) ^ a_inv31_2_cr_eff, q_exec[30:16],  (q_exec[15]  & ~a_clr15_2_cr_eff) ^ a_inv15_2_cr_eff, q_exec[14:0]};
	wire [31:0] q_fmod3  = {(q_exec[31]  & ~a_clr31_3_cr_eff) ^ a_inv31_3_cr_eff, q_exec[30:16],  (q_exec[15]  & ~a_clr15_3_cr_eff) ^ a_inv15_3_cr_eff, q_exec[14:0]};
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
			end
		end
	endgenerate
	(* dont_touch = "true" *)
	wire [31:0] a_com1 = a_cval1_r;
	(* dont_touch = "true" *)
	wire [31:0] a_com2 = a_cval2_r;
	(* dont_touch = "true" *)
	wire [31:0] a_com3 = a_cval3_r;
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

	wire q_kind_nz = (q_info[ATG_WI_KIND +: 2] != 2'd0);
	wire [3:0] q_kind_nz_g = {4{q_kind_nz}} & en_post_opd7[3:0];
	wire [5:0] a_kp1_pre_0 = a_pass_r1_g_r[0] ? a_kp1_1_g_r[5:0] : a_kp1_0_g_r[5:0];
	wire [5:0] a_kp2_pre_0 = a_kp2_g_r[5:0];
	wire [5:0] a_kp3_pre_0 = a_pass_r1_g_r[0] ? a_kp3_1_g_r[5:0] : a_kp3_0_g_r[5:0];
	wire [2:0] a_k1_pre    = (a_kp1_pre_0[5] && q_kind_nz) ? 3'd0 : a_kp1_pre_0[2:0];
	wire [2:0] a_k2_pre    = (a_kp2_pre_0[5] && q_kind_nz) ? 3'd0 : a_kp2_pre_0[2:0];
	wire [2:0] a_k3_pre    = (a_kp3_pre_0[5] && q_kind_nz) ? 3'd0 : a_kp3_pre_0[2:0];

	localparam integer NPAIR = (NPHYS > 1) ? ((NPHYS + 1) / 2) : 1;
	wire [NPAIR-1:0] p_s1_1, p_s1_3, p_s1_5, p_s1_0, p_s1_q, p_s1_cr, p_k1_is4;
	wire [NPAIR-1:0] p_s2_1, p_s2_3, p_s2_5, p_s2_0, p_s2_q, p_s2_cr, p_k2_is4;
	wire [NPAIR-1:0] p_s3_3, p_s3_5, p_s3_0, p_s3_q, p_s3_cr, p_k3_is4;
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
			assign p_s1_3[gp]   = (k1_gp == 3'd3) && g_en0;
			assign p_s1_5[gp]   = (k1_gp == 3'd5) && g_en0;
			assign p_s1_0[gp]   = (k1_gp == 3'd0) && !kp1_gp[4] && !kp1_gp[3] && g_en0;
			assign p_s1_q[gp]   = kp1_gp[4] && g_en0;
			assign p_s1_cr[gp]  = kp1_gp[3] && g_en0;
			assign p_k1_is4[gp] = (k1_gp == 3'd4) && g_en1;

			assign p_s2_1[gp]   = (k2_gp == 3'd1) && g_en0;
			assign p_s2_3[gp]   = (k2_gp == 3'd3) && g_en0;
			assign p_s2_5[gp]   = (k2_gp == 3'd5) && g_en0;
			assign p_s2_0[gp]   = (k2_gp == 3'd0) && !kp2_gp[4] && !kp2_gp[3] && g_en0;
			assign p_s2_q[gp]   = kp2_gp[4] && g_en1;
			assign p_s2_cr[gp]  = kp2_gp[3] && g_en1;
			assign p_k2_is4[gp] = (k2_gp == 3'd4) && g_en1;

			assign p_s3_3[gp]   = (k3_gp == 3'd3) && g_en1;
			assign p_s3_5[gp]   = (k3_gp == 3'd5) && g_en1;
			assign p_s3_0[gp]   = (k3_gp == 3'd0) && !kp3_gp[4] && !kp3_gp[3] && g_en1;
			assign p_s3_q[gp]   = kp3_gp[4] && g_en1;
			assign p_s3_cr[gp]  = kp3_gp[3] && g_en1;
			assign p_k3_is4[gp] = (k3_gp == 3'd4) && g_en1;
		end
	endgenerate

	wire [4:0] a1_grp_base = (G > 1) ? {a1_grp, {($clog2(NPHYS)){1'b0}}} : 5'd0;
	wire [6:0] a_n1_eff = (REG_IO != 0) ? a1_n1 : a_n1;
	wire [6:0] a_n2_eff = (REG_IO != 0) ? a1_n2 : a_n2;
	wire [6:0] a_n3_eff = (REG_IO != 0) ? a1_n3 : a_n3;

	genvar lb, lbh;
	generate
		for (lb = 0; lb < NPHYS; lb = lb + 1) begin : g_aearly
			localparam integer LPAIR = lb / 2;
			wire [4:0] a_ln = ((REG_IO != 0) ? a1_grp_base : ((lb < (NPHYS/2)) ? a_grp_base_e0[4:0] : a_grp_base_e1[4:0])) | lb[4:0];
			wire a_clr31_1 = (REG_IO != 0) ? a1_clr31_1 : a_clr31_1_g_r[LPAIR % 4];
			wire a_inv31_1 = (REG_IO != 0) ? a1_inv31_1 : a_inv31_1_g_r[LPAIR % 4];
			wire a_clr15_1 = (REG_IO != 0) ? a1_clr15_1 : a_clr15_1_g_r[LPAIR % 4];
			wire a_inv15_1 = (REG_IO != 0) ? a1_inv15_1 : a_inv15_1_g_r[LPAIR % 4];
			wire a_clr31_2 = (REG_IO != 0) ? a1_clr31_2 : a_clr31_2_g_r[LPAIR % 4];
			wire a_inv31_2 = (REG_IO != 0) ? a1_inv31_2 : a_inv31_2_g_r[LPAIR % 4];
			wire a_clr15_2 = (REG_IO != 0) ? a1_clr15_2 : a_clr15_2_g_r[LPAIR % 4];
			wire a_inv15_2 = (REG_IO != 0) ? a1_inv15_2 : a_inv15_2_g_r[LPAIR % 4];
			wire a_clr31_3 = (REG_IO != 0) ? a1_clr31_3 : a_clr31_3_g_r[LPAIR % 4];
			wire a_inv31_3 = (REG_IO != 0) ? a1_inv31_3 : a_inv31_3_g_r[LPAIR % 4];
			wire a_clr15_3 = (REG_IO != 0) ? a1_clr15_3 : a_clr15_3_g_r[LPAIR % 4];
			wire a_inv15_3 = (REG_IO != 0) ? a1_inv15_3 : a_inv15_3_g_r[LPAIR % 4];
			wire a_k31_1   = (REG_IO != 0) ? a1_k31_1   : a_k31_1_g_r[LPAIR % 4];
			wire a_k15_1   = (REG_IO != 0) ? a1_k15_1   : a_k15_1_g_r[LPAIR % 4];
			wire a_k31_2   = (REG_IO != 0) ? a1_k31_2   : a_k31_2_g_r[LPAIR % 4];
			wire a_k15_2   = (REG_IO != 0) ? a1_k15_2   : a_k15_2_g_r[LPAIR % 4];
			wire a_k31_3   = (REG_IO != 0) ? a1_k31_3   : a_k31_3_g_r[LPAIR % 4];
			wire a_k15_3   = (REG_IO != 0) ? a1_k15_3   : a_k15_3_g_r[LPAIR % 4];
			for (lbh = 0; lbh < 2; lbh = lbh + 1) begin : g_b_early_h
				(* dont_touch = "true" *)
				reg a_s1_1_lo_r, a_s1_3_lo_r, a_s1_5_lo_r, a_s1_0_lo_r, a_s1_q_lo_r, a_s1_cr_lo_r;
				(* dont_touch = "true" *)
				reg a_s1_1_hi_r, a_s1_3_hi_r, a_s1_5_hi_r, a_s1_0_hi_r, a_s1_q_hi_r, a_s1_cr_hi_r;
				(* dont_touch = "true" *)
				reg a_s2_1_lo_r, a_s2_3_lo_r, a_s2_5_lo_r, a_s2_0_lo_r, a_s2_q_lo_r, a_s2_cr_lo_r;
				(* dont_touch = "true" *)
				reg a_s2_1_hi_r, a_s2_3_hi_r, a_s2_5_hi_r, a_s2_0_hi_r, a_s2_q_hi_r, a_s2_cr_hi_r;
				(* dont_touch = "true" *)
				reg a_s3_3_lo_r, a_s3_5_lo_r, a_s3_0_lo_r, a_s3_q_lo_r, a_s3_cr_lo_r;
				(* dont_touch = "true" *)
				reg a_s3_3_hi_r, a_s3_5_hi_r, a_s3_0_hi_r, a_s3_q_hi_r, a_s3_cr_hi_r;
				reg a_k1_lo_is4_r, a_k1_hi_is4_r;
				reg a_k2_lo_is4_r, a_k2_hi_is4_r;
				reg a_k3_lo_is4_r, a_k3_hi_is4_r;
				wire a_k_we_raw = a_pre_k_en[(lb * 8) / NPHYS];
				wire a_k_we_lo0 = a_k_we_raw && en_post_opd3[(lb % 2) * 8 + lbh * 4 + 0];
				wire a_k_we_lo1 = a_k_we_raw && en_post_opd3[(lb % 2) * 8 + lbh * 4 + 1];
				wire a_k_we_hi0 = a_k_we_raw && en_post_opd3[(lb % 2) * 8 + lbh * 4 + 2];
				wire a_k_we_hi1 = a_k_we_raw && en_post_opd3[(lb % 2) * 8 + lbh * 4 + 3];

				always @(posedge clk or posedge rst_s1_p[1]) begin
					if (rst_s1_p[1]) begin
						a_s1_1_lo_r <= 1'b0; a_s1_3_lo_r <= 1'b0; a_s1_5_lo_r <= 1'b0; a_s1_0_lo_r <= 1'b0; a_s1_q_lo_r <= 1'b0; a_s1_cr_lo_r <= 1'b0;
						a_s1_1_hi_r <= 1'b0; a_s1_3_hi_r <= 1'b0; a_s1_5_hi_r <= 1'b0; a_s1_0_hi_r <= 1'b0; a_s1_q_hi_r <= 1'b0; a_s1_cr_hi_r <= 1'b0;
						a_s2_1_lo_r <= 1'b0; a_s2_3_lo_r <= 1'b0; a_s2_5_lo_r <= 1'b0; a_s2_0_lo_r <= 1'b0; a_s2_q_lo_r <= 1'b0; a_s2_cr_lo_r <= 1'b0;
						a_s2_1_hi_r <= 1'b0; a_s2_3_hi_r <= 1'b0; a_s2_5_hi_r <= 1'b0; a_s2_0_hi_r <= 1'b0; a_s2_q_hi_r <= 1'b0; a_s2_cr_hi_r <= 1'b0;
						a_s3_3_lo_r <= 1'b0; a_s3_5_lo_r <= 1'b0; a_s3_0_lo_r <= 1'b0; a_s3_q_lo_r <= 1'b0; a_s3_cr_lo_r <= 1'b0;
						a_s3_3_hi_r <= 1'b0; a_s3_5_hi_r <= 1'b0; a_s3_0_hi_r <= 1'b0; a_s3_q_hi_r <= 1'b0; a_s3_cr_hi_r <= 1'b0;
						a_k1_lo_is4_r <= 1'b0; a_k1_hi_is4_r <= 1'b0;
						a_k2_lo_is4_r <= 1'b0; a_k2_hi_is4_r <= 1'b0;
						a_k3_lo_is4_r <= 1'b0; a_k3_hi_is4_r <= 1'b0;
					end else begin
						if (a_k_we_lo0) begin
							a_s1_1_lo_r  <= p_s1_1[LPAIR];
							a_s1_3_lo_r  <= p_s1_3[LPAIR];
							a_s1_5_lo_r  <= p_s1_5[LPAIR];
							a_s1_0_lo_r  <= p_s1_0[LPAIR];
							a_s1_q_lo_r  <= p_s1_q[LPAIR];
							a_s1_cr_lo_r <= p_s1_cr[LPAIR];
							a_s2_1_lo_r  <= p_s2_1[LPAIR];
							a_s2_3_lo_r  <= p_s2_3[LPAIR];
							a_s2_5_lo_r  <= p_s2_5[LPAIR];
							a_s2_0_lo_r  <= p_s2_0[LPAIR];
						end
						if (a_k_we_lo1) begin
							a_s2_q_lo_r   <= p_s2_q[LPAIR];
							a_s2_cr_lo_r  <= p_s2_cr[LPAIR];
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
							a_s1_3_hi_r  <= p_s1_3[LPAIR];
							a_s1_5_hi_r  <= p_s1_5[LPAIR];
							a_s1_0_hi_r  <= p_s1_0[LPAIR];
							a_s1_q_hi_r  <= p_s1_q[LPAIR];
							a_s1_cr_hi_r <= p_s1_cr[LPAIR];
							a_s2_1_hi_r  <= p_s2_1[LPAIR];
							a_s2_3_hi_r  <= p_s2_3[LPAIR];
							a_s2_5_hi_r  <= p_s2_5[LPAIR];
							a_s2_0_hi_r  <= p_s2_0[LPAIR];
						end
						if (a_k_we_hi1) begin
							a_s2_q_hi_r   <= p_s2_q[LPAIR];
							a_s2_cr_hi_r  <= p_s2_cr[LPAIR];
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
				wire a_kl1_lo = a_kill_g[lb] && a_k1_lo_is4_r;
				wire a_kl1_hi = a_kill_g[lb] && a_k1_hi_is4_r;
				wire a_kl2_lo = a_kill_g[lb] && a_k2_lo_is4_r;
				wire a_kl2_hi = a_kill_g[lb] && a_k2_hi_is4_r;
				wire a_kl3_lo = a_kill_g[lb] && a_k3_lo_is4_r;
				wire a_kl3_hi = a_kill_g[lb] && a_k3_hi_is4_r;
				wire [15:0] a_ln_h = (lbh == 0) ? {11'd0, a_ln} : 16'd0;
				wire [15:0] a_ln_1, a_ln_2, a_ln_3;
				assign a_ln_1 = a_ln_h;
				assign a_ln_2 = a_ln_h;
				assign a_ln_3 = a_ln_h;

				wire [15:0] a_cl_1 = (a_n1_eff == 7'd109) ? a_lidx_r[lb*32 + lbh*16 +: 16] :
					(a_n1_eff == 7'd110) ? a_lidy_r[lb*32 + lbh*16 +: 16] :
					(a_n1_eff == 7'd111) ? a_lidz_r[lb*32 + lbh*16 +: 16] :
					(a_n1_eff == 7'd120) ? a_vtx_r[lb*32 + lbh*16 +: 16] :
					(a_n1_eff == 7'd121) ? a_inst_r[lb*32 + lbh*16 +: 16] :
					a_cl_r[lb*32 + lbh*16 +: 16];
				wire [15:0] a_cl_2 = (a_n2_eff == 7'd109) ? a_lidx_r[lb*32 + lbh*16 +: 16] :
					(a_n2_eff == 7'd110) ? a_lidy_r[lb*32 + lbh*16 +: 16] :
					(a_n2_eff == 7'd111) ? a_lidz_r[lb*32 + lbh*16 +: 16] :
					(a_n2_eff == 7'd120) ? a_vtx_r[lb*32 + lbh*16 +: 16] :
					(a_n2_eff == 7'd121) ? a_inst_r[lb*32 + lbh*16 +: 16] :
					a_cl_r[lb*32 + lbh*16 +: 16];
				wire [15:0] a_cl_3 = (a_n3_eff == 7'd109) ? a_lidx_r[lb*32 + lbh*16 +: 16] :
					(a_n3_eff == 7'd110) ? a_lidy_r[lb*32 + lbh*16 +: 16] :
					(a_n3_eff == 7'd111) ? a_lidz_r[lb*32 + lbh*16 +: 16] :
					(a_n3_eff == 7'd120) ? a_vtx_r[lb*32 + lbh*16 +: 16] :
					(a_n3_eff == 7'd121) ? a_inst_r[lb*32 + lbh*16 +: 16] :
					a_cl_r[lb*32 + lbh*16 +: 16];

				wire [7:0] a_gpr1_lo = (REG_IO != 0) ?
					(a1_lid_use_hold ? b_rdata_hold[lb*32 + lbh*16 +: 8] : r_data[lb*32 + lbh*16 +: 8]) :
					hold_r1[lb*32 + lbh*16 +: 8];
				wire [7:0] a_gpr1_hi = (REG_IO != 0) ?
					(a1_lid_use_hold ? b_rdata_hold[lb*32 + lbh*16 + 8 +: 8] : r_data[lb*32 + lbh*16 + 8 +: 8]) :
					hold_r1[lb*32 + lbh*16 + 8 +: 8];
				wire [7:0] a_gpr2_lo = (REG_IO != 0) ?
					(a1_lid_use_hold ? b_rdata_hold[DW + lb*32 + lbh*16 +: 8] : r_data[DW + lb*32 + lbh*16 +: 8]) :
					hold_r2[lb*32 + lbh*16 +: 8];
				wire [7:0] a_gpr2_hi = (REG_IO != 0) ?
					(a1_lid_use_hold ? b_rdata_hold[DW + lb*32 + lbh*16 + 8 +: 8] : r_data[DW + lb*32 + lbh*16 + 8 +: 8]) :
					hold_r2[lb*32 + lbh*16 + 8 +: 8];

				wire [7:0] a_op1_lo_pre =
					(a_s1_1_lo_r ? a_gpr1_lo                    : 8'd0) |
					(a_s1_3_lo_r ? a_ln_1[0 +: 8]               : 8'd0) |
					(a_s1_5_lo_r ? a_cl_1[7:0]                  : 8'd0) |
					(a_s1_0_lo_r ? a_com1[lbh*16 +: 8]          : 8'd0);
				wire [7:0] a_op1_hi_raw =
					(a_s1_1_hi_r ? a_gpr1_hi                    : 8'd0) |
					(a_s1_3_hi_r ? a_ln_1[8 +: 8]               : 8'd0) |
					(a_s1_5_hi_r ? a_cl_1[15:8]                 : 8'd0) |
					(a_s1_0_hi_r ? a_com1[lbh*16 + 8 +: 8]      : 8'd0);
				wire a_op1_hi_top = (a_op1_hi_raw[7] & ~((lbh == 0) ? a_clr15_1 : a_clr31_1)) ^ ((lbh == 0) ? a_inv15_1 : a_inv31_1);
				wire [7:0] a_op1_hi_nk = {a_op1_hi_top, a_op1_hi_raw[6:0]};
				assign a_early_va_comb[lb*32 + lbh*16 +: 8]     = a_s1_cr_lo_r ? cr_fmod1_g[(lb * 4) / NPHYS][lbh*16 +: 8]     : (a_s1_q_lo_r ? q_fmod1_g[(lb * 4) / NPHYS][lbh*16 +: 8]     : (a_kl1_lo ? 8'hFF : a_op1_lo_pre));
				assign a_early_va_comb[lb*32 + lbh*16 + 8 +: 8] = a_s1_cr_hi_r ? cr_fmod1_g[(lb * 4) / NPHYS][lbh*16 + 8 +: 8] : (a_s1_q_hi_r ? q_fmod1_g[(lb * 4) / NPHYS][lbh*16 + 8 +: 8] : (a_kl1_hi ? {(lbh == 0) ? a_k15_1 : a_k31_1, 7'h7F} : a_op1_hi_nk));

				wire [7:0] a_op2_lo_pre =
					(a_s2_1_lo_r ? a_gpr2_lo                    : 8'd0) |
					(a_s2_3_lo_r ? a_ln_2[0 +: 8]               : 8'd0) |
					(a_s2_5_lo_r ? a_cl_2[7:0]                  : 8'd0) |
					(a_s2_0_lo_r ? a_com2[lbh*16 +: 8]          : 8'd0);
				wire [7:0] a_op2_hi_raw =
					(a_s2_1_hi_r ? a_gpr2_hi                    : 8'd0) |
					(a_s2_3_hi_r ? a_ln_2[8 +: 8]               : 8'd0) |
					(a_s2_5_hi_r ? a_cl_2[15:8]                 : 8'd0) |
					(a_s2_0_hi_r ? a_com2[lbh*16 + 8 +: 8]      : 8'd0);
				wire a_op2_hi_top = (a_op2_hi_raw[7] & ~((lbh == 0) ? a_clr15_2 : a_clr31_2)) ^ ((lbh == 0) ? a_inv15_2 : a_inv31_2);
				wire [7:0] a_op2_hi_nk = {a_op2_hi_top, a_op2_hi_raw[6:0]};
				assign a_early_vb_comb[lb*32 + lbh*16 +: 8]     = a_s2_cr_lo_r ? cr_fmod2_g[(lb * 4) / NPHYS][lbh*16 +: 8]     : (a_s2_q_lo_r ? q_fmod2_g[(lb * 4) / NPHYS][lbh*16 +: 8]     : (a_kl2_lo ? 8'hFF : a_op2_lo_pre));
				assign a_early_vb_comb[lb*32 + lbh*16 + 8 +: 8] = a_s2_cr_hi_r ? cr_fmod2_g[(lb * 4) / NPHYS][lbh*16 + 8 +: 8] : (a_s2_q_hi_r ? q_fmod2_g[(lb * 4) / NPHYS][lbh*16 + 8 +: 8] : (a_kl2_hi ? {(lbh == 0) ? a_k15_2 : a_k31_2, 7'h7F} : a_op2_hi_nk));

				wire [7:0] a_op3_lo_pre =
					(a_s3_3_lo_r ? a_ln_3[0 +: 8]               : 8'd0) |
					(a_s3_5_lo_r ? a_cl_3[7:0]                  : 8'd0) |
					(a_s3_0_lo_r ? a_com3[lbh*16 +: 8]          : 8'd0);
				wire [7:0] a_op3_hi_raw =
					(a_s3_3_hi_r ? a_ln_3[8 +: 8]                   : 8'd0) |
					(a_s3_5_hi_r ? a_cl_3[15:8]                     : 8'd0) |
					(a_s3_0_hi_r ? a_com3[lbh*16 + 8 +: 8]          : 8'd0);
				wire a_op3_hi_top = (a_op3_hi_raw[7] & ~((lbh == 0) ? a_clr15_3 : a_clr31_3)) ^ ((lbh == 0) ? a_inv15_3 : a_inv31_3);
				wire [7:0] a_op3_hi_nk = {a_op3_hi_top, a_op3_hi_raw[6:0]};
				assign a_early_vc_comb[lb*32 + lbh*16 +: 8]     = a_s3_cr_lo_r ? cr_fmod3_g[(lb * 4) / NPHYS][lbh*16 +: 8]     : (a_s3_q_lo_r ? q_fmod3_g[(lb * 4) / NPHYS][lbh*16 +: 8]     : (a_kl3_lo ? 8'hFF : a_op3_lo_pre));
				assign a_early_vc_comb[lb*32 + lbh*16 + 8 +: 8] = a_s3_cr_hi_r ? cr_fmod3_g[(lb * 4) / NPHYS][lbh*16 + 8 +: 8] : (a_s3_q_hi_r ? q_fmod3_g[(lb * 4) / NPHYS][lbh*16 + 8 +: 8] : (a_kl3_hi ? {(lbh == 0) ? a_k15_3 : a_k31_3, 7'h7F} : a_op3_hi_nk));

				(* shreg_extract = "no", dont_touch = "true" *)
				reg [15:0] b_va_h, b_vb_h, b_vc_h;
				(* shreg_extract = "no", dont_touch = "true" *)
				reg [15:0] hold_r1_h, hold_r2_h;
				wire b_va_we_0  = a_stgb_en_g[lb] && en_post_opd4[lbh*6 + 0];
				wire b_va_we_1  = a_stgb_en_g[lb] && en_post_opd4[lbh*6 + 1];
				wire b_vb_we_0  = a_stgb_en_g[lb] && en_post_opd4[lbh*6 + 2];
				wire b_vb_we_1  = a_stgb_en_g[lb] && en_post_opd4[lbh*6 + 3];
				wire b_vc_we_0  = a_stgb_en_g[lb] && en_post_opd4[lbh*6 + 4];
				wire b_vc_we_1  = a_stgb_en_g[lb] && en_post_opd4[lbh*6 + 5];
				wire hold1_we_0 = a_hold_en_g[lb] && en_post_opd4[12 + lbh*2 + 0];
				wire hold1_we_1 = a_hold_en_g[lb] && en_post_opd4[12 + lbh*2 + 1];
				wire hold2_we_0 = a_hold_en_g[lb] && en_post_opd5[12 + lbh*2 + 0];
				wire hold2_we_1 = a_hold_en_g[lb] && en_post_opd5[12 + lbh*2 + 1];

				always @(posedge clk or posedge rst_s1_p[2]) begin
					if (rst_s1_p[2]) begin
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

	wire [7:0] a_cval1_next_lo_b0_l = opc_spec_lo_b0(a_n1_opc_0,  a_warp, q_info, qi_front_1a, q_ext[31:16], view_idx);
	wire [7:0] a_cval1_next_lo_b0_h = opc_spec_lo_b0(a_n1_opc_0h, a_warp, q_info, qi_front_1a, q_ext[31:16], view_idx);
	wire [7:0] a_cval1_next_lo_b0   = {a_cval1_next_lo_b0_h[7:4], a_cval1_next_lo_b0_l[3:0]};
	wire [7:0] a_cval1_next_lo_b1 = opc_spec_lo_b1(a_n1_opc_1, a_warp, q_info, qi_front_1a, q_ext[31:16]);
	wire [7:0] a_cval1_next_hi_b0 = opc_spec_hi_b0(a_n1_opc_2, a_warp, q_info, qi_front_1b, q_ext[47:32]);
	wire [7:0] a_cval1_next_hi_b1 = opc_spec_hi_b1(a_n1_opc_3, a_warp, q_info, qi_front_1b, q_ext[47:32]);
	wire [15:0] a_cval1_next_lo = {a_cval1_next_lo_b1, a_cval1_next_lo_b0};
	wire [15:0] a_cval1_next_hi = {a_cval1_next_hi_b1, a_cval1_next_hi_b0};

	wire [7:0] a_cval2_next_lo_b0_l = opc_spec_lo_b0(a_n2_opc_0,  a_warp, q_info, qi_front_2a, q_ext[31:16], view_idx);
	wire [7:0] a_cval2_next_lo_b0_h = opc_spec_lo_b0(a_n2_opc_0h, a_warp, q_info, qi_front_2a, q_ext[31:16], view_idx);
	wire [7:0] a_cval2_next_lo_b0   = {a_cval2_next_lo_b0_h[7:4], a_cval2_next_lo_b0_l[3:0]};
	wire [7:0] a_cval2_next_lo_b1 = opc_spec_lo_b1(a_n2_opc_1, a_warp, q_info, qi_front_2a, q_ext[31:16]);
	wire [7:0] a_cval2_next_hi_b0 = opc_spec_hi_b0(a_n2_opc_2, a_warp, q_info, qi_front_2b, q_ext[47:32]);
	wire [7:0] a_cval2_next_hi_b1 = opc_spec_hi_b1(a_n2_opc_3, a_warp, q_info, qi_front_2b, q_ext[47:32]);
	wire [15:0] a_cval2_next_lo = {a_cval2_next_lo_b1, a_cval2_next_lo_b0};
	wire [15:0] a_cval2_next_hi = {a_cval2_next_hi_b1, a_cval2_next_hi_b0};

	wire [7:0] a_cval3_next_lo_b0_l = opc_spec_lo_b0(a_n3_opc_0,  a_warp, q_info, qi_front_3a, q_ext[31:16], view_idx);
	wire [7:0] a_cval3_next_lo_b0_h = opc_spec_lo_b0(a_n3_opc_0h, a_warp, q_info, qi_front_3a, q_ext[31:16], view_idx);
	wire [7:0] a_cval3_next_lo_b0   = {a_cval3_next_lo_b0_h[7:4], a_cval3_next_lo_b0_l[3:0]};
	wire [7:0] a_cval3_next_lo_b1 = opc_spec_lo_b1(a_n3_opc_1, a_warp, q_info, qi_front_3a, q_ext[31:16]);
	wire [7:0] a_cval3_next_hi_b0 = opc_spec_hi_b0(a_n3_opc_2, a_warp, q_info, qi_front_3b, q_ext[47:32]);
	wire [7:0] a_cval3_next_hi_b1 = opc_spec_hi_b1(a_n3_opc_3, a_warp, q_info, qi_front_3b, q_ext[47:32]);
	wire [15:0] a_cval3_next_lo = {a_cval3_next_lo_b1, a_cval3_next_lo_b0};
	wire [15:0] a_cval3_next_hi = {a_cval3_next_hi_b1, a_cval3_next_hi_b0};
	wire [31:0] a_cval1_next = {a_cval1_next_hi, a_cval1_next_lo};
	wire [31:0] a_cval2_next = {a_cval2_next_hi, a_cval2_next_lo};
	wire [31:0] a_cval3_next = {a_cval3_next_hi, a_cval3_next_lo};
	wire [UOP_W-1:0] b_uop_next = (REG_IO != 0) ?
		(a1_uop | ({{(UOP_W-1){1'b0}}, a1_pass} << (ATG_UOP_OP + ATG_TEX_PASS2))) :
		a_uop;

	always @(posedge clk or posedge rst_s1_p[3]) begin
		if (rst_s1_p[3]) begin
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
			a_pair_ctl_r     <= 1'b0;
			a_sd64_op_r      <= 1'b0;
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
			b_valid <= 1'b0;
			b_unit_r <= 4'd0;
			b_sg_last_r <= 1'b0;
			a_warp <= {WARP_W{1'b0}};
			a_rf_warp_r <= {WARP_W{1'b0}};
			a_pc <= 16'd0;
			a_uop <= {UOP_W{1'b0}};
			a_sbe <= {(SBE_W+1){1'b0}};
			a_grp <= {GRP_W{1'b0}};
			a_grp_oh_r <= {{(G-1){1'b0}}, 1'b1};
			a_grp_oh_ex_r <= {{(G-1){1'b0}}, 1'b1};
			a_grp_oh_kl_r <= {{(G-1){1'b0}}, 1'b1};
			a_grp_oh_cv_r <= {{(G-1){1'b0}}, 1'b1};
			a_rf_grp_r <= {GRP_W{1'b0}};
			a_step <= 1'b0;
			a_rmode_pass_r <= 1'b0;
			a_pass_ctl <= 1'b0;
			a_pass_ctl_b <= 1'b0;
			a_pass_r1_lo <= 1'b0;
			a_pass_r1_hi <= 1'b0;
			a_pass_r1_n3 <= 1'b0;
			a_pass_out <= 1'b0;
			a1_v <= 1'b0;
			a1_lid_pend <= 1'b0;
			a1_lid_use_hold <= 1'b0;
			a1_warp <= {WARP_W{1'b0}};
			a1_pc <= 16'd0;
			a1_uop <= {UOP_W{1'b0}};
			a1_sbe <= {(SBE_W+1){1'b0}};
			a1_grp <= {GRP_W{1'b0}};
			a1_grp_oh <= {{(G-1){1'b0}}, 1'b1};
			a1_step <= 1'b0;
			a1_step_done <= 1'b0;
			a1_needs_step1 <= 1'b0;
			a1_pass <= 1'b0;
			a1_rmode_pass <= 1'b0;
			a1_texsz_rmode <= 1'b0;
			a1_last <= 1'b0;
			a1_unit <= 4'd0;
			a1_op <= 8'd0;
			a1_fp_unit <= 1'b0;
			a1_pk_unit <= 1'b0;
			a1_mods_cr <= 6'd0;
			a1_clr31_1 <= 1'b0; a1_inv31_1 <= 1'b0; a1_clr15_1 <= 1'b0; a1_inv15_1 <= 1'b0; a1_k31_1 <= 1'b0; a1_k15_1 <= 1'b0;
			a1_clr31_2 <= 1'b0; a1_inv31_2 <= 1'b0; a1_clr15_2 <= 1'b0; a1_inv15_2 <= 1'b0; a1_k31_2 <= 1'b0; a1_k15_2 <= 1'b0;
			a1_clr31_3 <= 1'b0; a1_inv31_3 <= 1'b0; a1_clr15_3 <= 1'b0; a1_inv15_3 <= 1'b0; a1_k31_3 <= 1'b0; a1_k15_3 <= 1'b0;
			a1_n1 <= 7'd0;
			a1_n2 <= 7'd0;
			a1_n3 <= 7'd0;
			a1_wg_x_r <= 8'd0;
			a1_wg_y_r <= 8'd0;
			a_last_grp_r <= GRP_MAX;
			a_is_last_r <= (GRP_MAX == {GRP_W{1'b0}});
			a_act_pre_r <= 8'd0;
			a_lid_pend_pre_r <= 8'd0;
			a_lid_cnt_r <= 4'd0;
			a_wait_s1_r <= 1'b0;
			a_wait_s2_r <= 1'b0;
			a_wait_s3_r <= 1'b0;
			a_wait_s4_r <= 1'b0;
			a_act_ren_r <= 4'd0;
			a_lid_pend_ren_r <= 4'd0;
			b_use_hold <= 1'b0;
			b_rdata_hold <= {(2*DW){1'b0}};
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
			b_q_ext <= 48'd0;
			b_pc <= 16'd0;
			b_uop <= {UOP_W{1'b0}};
			b_uop_pt <= {UOP_W{1'b0}};
			b_uop_fp <= {UOP_W{1'b0}};
			b_uop_ln <= {UOP_W{1'b0}};
			b_uop_lds <= {UOP_W{1'b0}};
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

			if (sa_opd_g8) begin
				b_rdy_oh_r <= 13'd0;
				b_valid_last_r <= 1'b0;
			end else if (b_ctl_we_0) begin
				b_rdy_oh_r <= {
					(((REG_IO != 0) ? a1_unit : a_unit_rdy) == 4'd13),
					(((REG_IO != 0) ? a1_last : a_last_b) && (((REG_IO != 0) ? a1_unit : a_unit_rdy) == ATG_UNIT_LANE) && (((REG_IO != 0) ? a1_op : a_op) == ATG_LANE_SHFL || ((REG_IO != 0) ? a1_op : a_op) == ATG_LANE_VOTE || ((REG_IO != 0) ? a1_op : a_op) == ATG_LANE_BALLOT)),
					(((REG_IO != 0) ? a1_unit : a_unit_rdy) == 4'd11),
					(((REG_IO != 0) ? a1_unit : a_unit_rdy) == 4'd10),
					(((REG_IO != 0) ? a1_unit : a_unit_rdy) == 4'd9),
					(((REG_IO != 0) ? a1_unit : a_unit_rdy) == 4'd8),
					(((REG_IO != 0) ? a1_unit : a_unit_rdy) == 4'd7),
					(((REG_IO != 0) ? a1_unit : a_unit_rdy) == 4'd6),
					(((REG_IO != 0) ? a1_unit : a_unit_rdy) == 4'd5),
					(((REG_IO != 0) ? a1_unit : a_unit_rdy) == 4'd4),
					(((REG_IO != 0) ? a1_unit : a_unit_rdy) == 4'd3),
					(((REG_IO != 0) ? a1_unit : a_unit_rdy) == 4'd2),
					(((REG_IO != 0) ? a1_unit : a_unit_rdy) == 4'd1)
				};
				b_valid_last_r <= (REG_IO != 0) ? a1_last : a_last_b;
			end else if (b_adv) begin
				b_rdy_oh_r <= 13'd0;
				b_valid_last_r <= 1'b0;
			end

			if (a_pre_we_6) begin
				a_k1_r <= a_k1_pre;
				a_k2_r <= a_k2_pre;
				a_k3_r <= a_k3_pre;
			end
			if (sa_opd_g5) begin
				a_last_grp_r <= GRP_MAX;
				a_is_last_r  <= (GRP_MAX == {GRP_W{1'b0}});
			end else if (a_load_we_8) begin
				a_last_grp_r <= i_last_grp;
				a_is_last_r  <= (i_last_grp == {GRP_W{1'b0}});
			end else if (a_adv_2 && en_post_opd8[9] && !(a_needs_step1 && !a_step && en_post_opd14[4]) && !(a_wide && !a_pass_ctl && en_post_opd11[8]) && !(a_extra_pass && !a_rmode_pass_r)) begin
				a_is_last_r  <= (a_grp_next == a_last_grp_r);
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
			if (b_ctl_we_1)  b_pc <= (REG_IO != 0) ? a1_pc : a_pc;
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
			if (b_ctl_we_ln[2]) begin b_uop_ln[15:0]  <= b_uop_next[15:0];  b_uop_lds[15:0]  <= b_uop_next[15:0];  end
			if (b_ctl_we_ln[3]) begin b_uop_ln[31:16] <= b_uop_next[31:16]; b_uop_lds[31:16] <= b_uop_next[31:16]; end
			if (b_ctl_we_ln[4]) begin b_uop_ln[47:32] <= b_uop_next[47:32]; b_uop_lds[47:32] <= b_uop_next[47:32]; end
			if (b_ctl_we_ln[5]) begin b_uop_ln[63:48] <= b_uop_next[63:48]; b_uop_lds[63:48] <= b_uop_next[63:48]; end
			if (b_ctl_we_ln[6]) begin b_uop_ln[79:64] <= b_uop_next[79:64]; b_uop_lds[79:64] <= b_uop_next[79:64]; end
			if (b_ctl_we_ln[7]) begin b_uop_ln[95:80] <= b_uop_next[95:80]; b_uop_lds[95:80] <= b_uop_next[95:80]; end
			if (b_ctl_we_pt[8]) b_uop_pt[UOP_W-1:96] <= b_uop_next[UOP_W-1:96];
			if (b_ctl_we_fp[8]) b_uop_fp[UOP_W-1:96] <= b_uop_next[UOP_W-1:96];
			if (b_ctl_we_ln[8]) begin b_uop_ln[UOP_W-1:96] <= b_uop_next[UOP_W-1:96]; b_uop_lds[UOP_W-1:96] <= b_uop_next[UOP_W-1:96]; end
			if (b_ctl_we_8) begin
				b_uop[UOP_W-1:96] <= b_uop_next[UOP_W-1:96];
				b_warp <= (REG_IO != 0) ? a1_warp : a_warp;
				b_grp <= (REG_IO != 0) ? a1_grp : a_grp_b_r;
			end
			if (sa_opd_g9) begin
				b_last <= 1'b0;
			end else if (b_ctl_we_9) begin
				b_last <= (REG_IO != 0) ? a1_last : a_last_b;
			end
			if (b_ctl_we_9) begin
				b_unit_r <= (REG_IO != 0) ? a1_unit : a_unit;
				b_sg_last_r <= ((REG_IO != 0) ? a1_last : a_last_b) && (((REG_IO != 0) ? a1_unit : a_unit) == ATG_UNIT_LANE) &&
					(((REG_IO != 0) ? a1_op : a_op) == ATG_LANE_SHFL || ((REG_IO != 0) ? a1_op : a_op) == ATG_LANE_VOTE || ((REG_IO != 0) ? a1_op : a_op) == ATG_LANE_BALLOT);
				b_sbe <= (REG_IO != 0) ? a1_sbe : a_sbe;
				b_pass <= (REG_IO != 0) ? a1_pass : a_pass_out;
				b_step1 <= (REG_IO != 0) ? a1_needs_step1 : a_needs_step1;
				b_use_rf1 <= ((a_k1_r == 3'd1) || ((REG_IO != 0) ? a1_rmode_pass : a_rmode_pass_r)) && !((REG_IO != 0) ? a1_needs_step1 : a_needs_step1);
				b_use_rf2 <= ((a_k2_r == 3'd1) || ((REG_IO != 0) ? a1_rmode_pass : a_rmode_pass_r) || ((REG_IO != 0) ? a1_texsz_rmode : a_texsz_rmode)) && !((REG_IO != 0) ? a1_needs_step1 : a_needs_step1);
				b_use_rf3 <= (a_k3_r == 3'd1);
			end
			if (b_ctl_we_9a)
				b_use_rf1_rep[NPHYS*2-1:0] <= {(NPHYS*2){((a_k1_r == 3'd1) || ((REG_IO != 0) ? a1_rmode_pass : a_rmode_pass_r)) && !((REG_IO != 0) ? a1_needs_step1 : a_needs_step1)}};
			if (b_ctl_we_9b)
				b_use_rf1_rep[NPHYS*4-1:NPHYS*2] <= {(NPHYS*2){((a_k1_r == 3'd1) || ((REG_IO != 0) ? a1_rmode_pass : a_rmode_pass_r)) && !((REG_IO != 0) ? a1_needs_step1 : a_needs_step1)}};
			if (b_ctl_we_9c)
				b_use_rf2_rep[NPHYS*2-1:0] <= {(NPHYS*2){((a_k2_r == 3'd1) || ((REG_IO != 0) ? a1_rmode_pass : a_rmode_pass_r) || ((REG_IO != 0) ? a1_texsz_rmode : a_texsz_rmode)) && !((REG_IO != 0) ? a1_needs_step1 : a_needs_step1)}};
			if (b_ctl_we_9d)
				b_use_rf2_rep[NPHYS*4-1:NPHYS*2] <= {(NPHYS*2){((a_k2_r == 3'd1) || ((REG_IO != 0) ? a1_rmode_pass : a_rmode_pass_r) || ((REG_IO != 0) ? a1_texsz_rmode : a_texsz_rmode)) && !((REG_IO != 0) ? a1_needs_step1 : a_needs_step1)}};
			if (b_ctl_we_9e)
				b_use_rf3_rep[NPHYS*2-1:0] <= {(NPHYS*2){(a_k3_r == 3'd1)}};
			if (b_ctl_we_9f)
				b_use_rf3_rep[NPHYS*4-1:NPHYS*2] <= {(NPHYS*2){(a_k3_r == 3'd1)}};
			if (b_ctl_we_10) begin
				b_n1 <= (REG_IO != 0) ? a1_n1 : a_n1;
				b_n2 <= (REG_IO != 0) ? a1_n2 : a_n2;
				b_is_gpr1 <= (((REG_IO != 0) ? a1_n1 : a_n1) < 7'd63) && !((REG_IO != 0) ? a1_rmode_pass : a_rmode_pass_r);
				b_is_gpr2 <= (((REG_IO != 0) ? a1_n2 : a_n2) < 7'd63) && !((REG_IO != 0) ? a1_rmode_pass : a_rmode_pass_r) && !((REG_IO != 0) ? a1_texsz_rmode : a_texsz_rmode);
			end
			if (b_ctl_we_11) begin
				b_n3 <= (REG_IO != 0) ? a1_n3 : a_n3;
				b_is_gpr3 <= (((REG_IO != 0) ? a1_n3 : a_n3) < 7'd63);
				b_mask_r[NPHYS-1:0] <= a_exec_g;
			end
			if (b_ctl_we_12) begin
				b_mask_r[2*NPHYS-1:NPHYS] <= a_exec_g & a_cov_g_r & ~a_kill_g;
				b_clr31_1 <= (REG_IO != 0) ? a1_clr31_1 : ((a_fp_unit || a_pk_unit) && a_mods_cr_r[1]);
				b_inv31_1 <= (REG_IO != 0) ? a1_inv31_1 : ((a_fp_unit || a_pk_unit) && a_mods_cr_r[0]);
				b_clr15_1 <= (REG_IO != 0) ? a1_clr15_1 : (a_pk_unit && a_mods_cr_r[1]);
				b_inv15_1 <= (REG_IO != 0) ? a1_inv15_1 : (a_pk_unit && a_mods_cr_r[0]);
				b_clr31_2 <= (REG_IO != 0) ? a1_clr31_2 : ((a_fp_unit || a_pk_unit) && a_mods_cr_r[3]);
				b_inv31_2 <= (REG_IO != 0) ? a1_inv31_2 : ((a_fp_unit || a_pk_unit) && a_mods_cr_r[2]);
			end
			if (b_ctl_we_13) begin
				b_clr15_2 <= (REG_IO != 0) ? a1_clr15_2 : (a_pk_unit && a_mods_cr_r[3]);
				b_inv15_2 <= (REG_IO != 0) ? a1_inv15_2 : (a_pk_unit && a_mods_cr_r[2]);
				b_clr31_3 <= (REG_IO != 0) ? a1_clr31_3 : ((a_fp_unit || a_pk_unit) && a_mods_cr_r[5]);
				b_inv31_3 <= (REG_IO != 0) ? a1_inv31_3 : ((a_fp_unit || a_pk_unit) && a_mods_cr_r[4]);
				b_clr15_3 <= (REG_IO != 0) ? a1_clr15_3 : (a_pk_unit && a_mods_cr_r[5]);
				b_inv15_3 <= (REG_IO != 0) ? a1_inv15_3 : (a_pk_unit && a_mods_cr_r[4]);
			end
			if (b_ctl_we_14)
				b_info_r[15:0]  <= a_info_r[15:0];
			if (b_ctl_we_14b)
				b_info_r[31:16] <= a_info_r[31:16];
			if (sa_opd_g9) begin
				b_valid <= 1'b0;
				b_use_hold <= 1'b0;
				b_hit_rf_1 <= 1'b0;
				b_hit_rf_2 <= 1'b0;
				b_hit_rf_3 <= 1'b0;
				b_hit_alu_ex4_1 <= 1'b0;
				b_hit_alu_ex4_2 <= 1'b0;
				b_hit_alu_ex4_3 <= 1'b0;
				b_hit_alu_ex5_1 <= 1'b0;
				b_hit_alu_ex5_2 <= 1'b0;
				b_hit_alu_ex5_3 <= 1'b0;
			end else if (b_adv_1) begin
				if (REG_IO != 0) begin
					b_valid <= a1_v && a1_step_done;
					b_use_hold <= 1'b0;
					b_hit_rf_1 <= 1'b0;
					b_hit_rf_2 <= 1'b0;
					b_hit_rf_3 <= 1'b0;
					b_hit_alu_ex4_1 <= 1'b0;
					b_hit_alu_ex4_2 <= 1'b0;
					b_hit_alu_ex4_3 <= 1'b0;
					b_hit_alu_ex5_1 <= 1'b0;
					b_hit_alu_ex5_2 <= 1'b0;
					b_hit_alu_ex5_3 <= 1'b0;
				end else if (a_adv_1) begin
					b_valid <= a_step_done;
					if (a_step_done) begin
						b_hit_rf_1 <= a_match_wb_1;
						b_hit_rf_2 <= a_match_wb_2;
						b_hit_rf_3 <= a_match_wb_3;
						b_hit_alu_ex4_1 <= a_match_alu_ex4_1;
						b_hit_alu_ex4_2 <= a_match_alu_ex4_2;
						b_hit_alu_ex4_3 <= a_match_alu_ex4_3;
						b_hit_alu_ex5_1 <= a_match_alu_ex5_1;
						b_hit_alu_ex5_2 <= a_match_alu_ex5_2;
						b_hit_alu_ex5_3 <= a_match_alu_ex5_3;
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
				if ((REG_IO != 0) && b_valid && !b_use_hold) begin
					b_rdata_hold <= r_data;
					b_use_hold <= 1'b1;
				end
				b_hit_alu_ex4_1 <= 1'b0;
				b_hit_alu_ex4_2 <= 1'b0;
				b_hit_alu_ex4_3 <= 1'b0;
				b_hit_alu_ex5_1 <= 1'b0;
				b_hit_alu_ex5_2 <= 1'b0;
				b_hit_alu_ex5_3 <= 1'b0;
			end
			if (sa_opd_g2) begin
				a_wait_s2_r <= 1'b0;
				a_wait_s3_r <= 1'b0;
				a_wait_s4_r <= 1'b0;
			end
			if (REG_IO != 0) begin
				if (sa_opd_g1 || sa_opd_g2) begin
					a1_v             <= 1'b0;
					a1_lid_pend      <= 1'b0;
					a1_lid_use_hold  <= 1'b0;
					a_wait_s1_r      <= 1'b0;
					a_lid_cnt_r      <= 4'd0;
					a_lid_pend_pre_r <= 8'd0;
					a_lid_pend_ren_r <= 4'd0;
				end else if (a_wait_s1_r) begin
					if ((a_lid_cnt_r == 4'd0) && a1_step) begin
						b_rdata_hold    <= r_data;
						a1_lid_use_hold <= 1'b1;
					end
					if ((((a1_wg_x_r == 8'd1) || (a1_wg_x_r == 8'd2) || (a1_wg_x_r == 8'd4) || (a1_wg_x_r == 8'd8) ||
					      (a1_wg_x_r == 8'd16) || (a1_wg_x_r == 8'd32) || (a1_wg_x_r == 8'd64) || (a1_wg_x_r == 8'd128)) &&
					     (a_lid_cnt_r == ((a1_wg_x_r == 8'd1) ? 4'd7 : 4'd6))) ||
					    (a_lid_cnt_r == ((|a1_wg_x_r[7:4]) ? 4'd3 : 4'd7) && (a1_wg_x_r == 8'd0 || a1_wg_y_r <= 8'd1 ||
					     (a1_wg_y_r == 8'd2) || (a1_wg_y_r == 8'd4) || (a1_wg_y_r == 8'd8) ||
					     (a1_wg_y_r == 8'd16) || (a1_wg_y_r == 8'd32) || (a1_wg_y_r == 8'd64) || (a1_wg_y_r == 8'd128))) ||
					    (a_lid_cnt_r == ((|a1_wg_x_r[7:4]) ? ((|a1_wg_y_r[7:1]) ? 4'd6 : 4'd7) : 4'd15))) begin
						a_wait_s1_r      <= 1'b0;
						a1_lid_pend      <= 1'b0;
						a_lid_pend_pre_r <= 8'd0;
						a_lid_pend_ren_r <= 4'd0;
						a1_v             <= 1'b1;
					end else begin
						a_lid_cnt_r <= a_lid_cnt_next;
					end
				end else if (b_adv_2) begin
					if (a_act && !a1_lid_pend) begin
						a1_warp        <= a_warp;
						a1_pc          <= a_pc;
						a1_uop         <= a_uop;
						a1_sbe         <= a_sbe;
						a1_grp         <= a_grp_b_r;
						a1_grp_oh      <= a_grp_oh_r;
						a1_step        <= a_step;
						a1_step_done   <= a_step_done;
						a1_needs_step1 <= a_needs_step1;
						a1_pass        <= a_pass_out;
						a1_rmode_pass  <= a_rmode_pass_r;
						a1_texsz_rmode <= a_texsz_rmode;
						a1_last        <= a_last_b;
						a1_unit        <= a_unit_rdy;
						a1_op          <= a_op;
						a1_fp_unit     <= a_fp_unit;
						a1_pk_unit     <= a_pk_unit;
						a1_mods_cr     <= a_mods_cr_r;
						a1_clr31_1     <= a_clr31_1_cr_r;
						a1_inv31_1     <= a_inv31_1_cr_r;
						a1_clr15_1     <= a_clr15_1_cr_r;
						a1_inv15_1     <= a_inv15_1_cr_r;
						a1_k31_1       <= a_k31_1_g_r[0];
						a1_k15_1       <= a_k15_1_g_r[0];
						a1_clr31_2     <= a_clr31_2_cr_r;
						a1_inv31_2     <= a_inv31_2_cr_r;
						a1_clr15_2     <= a_clr15_2_cr_r;
						a1_inv15_2     <= a_inv15_2_cr_r;
						a1_k31_2       <= a_k31_2_g_r[0];
						a1_k15_2       <= a_k15_2_g_r[0];
						a1_clr31_3     <= a_clr31_3_cr_r;
						a1_inv31_3     <= a_inv31_3_cr_r;
						a1_clr15_3     <= a_clr15_3_cr_r;
						a1_inv15_3     <= a_inv15_3_cr_r;
						a1_k31_3       <= a_k31_3_g_r[0];
						a1_k15_3       <= a_k15_3_g_r[0];
						a1_n1          <= a_n1;
						a1_n2          <= a_n2;
						a1_n3          <= a_n3;
						a1_wg_x_r      <= q_ext[7:0];
						a1_wg_y_r      <= q_ext[15:8];
						a1_lid_use_hold <= 1'b0;
						if (a_uses_lid_w && !(
							((q_ext[7:0] == 8'd0) || (q_ext[7:0] == 8'd1) || (q_ext[7:0] == 8'd2) || (q_ext[7:0] == 8'd4) ||
							 (q_ext[7:0] == 8'd8) || (q_ext[7:0] == 8'd16) || (q_ext[7:0] == 8'd32) || (q_ext[7:0] == 8'd64) || (q_ext[7:0] == 8'd128)) &&
							((q_ext[15:8] <= 8'd1) || (q_ext[15:8] == 8'd2) || (q_ext[15:8] == 8'd4) || (q_ext[15:8] == 8'd8) ||
							 (q_ext[15:8] == 8'd16) || (q_ext[15:8] == 8'd32) || (q_ext[15:8] == 8'd64) || (q_ext[15:8] == 8'd128)))) begin
							a_wait_s1_r      <= 1'b1;
							a_lid_cnt_r      <= 4'd0;
							a1_lid_pend      <= 1'b1;
							a_lid_pend_pre_r <= 8'hFF;
							a_lid_pend_ren_r <= 4'hF;
							a1_v             <= 1'b0;
						end else begin
							a1_v             <= 1'b1;
						end
					end else begin
						a1_v            <= 1'b0;
						a1_lid_use_hold <= 1'b0;
					end
				end
			end else if (sa_opd_g1) begin
				a1_v             <= 1'b0;
				a1_lid_pend      <= 1'b0;
				a1_lid_use_hold  <= 1'b0;
				a_lid_pend_pre_r <= 8'd0;
				a_lid_pend_ren_r <= 4'd0;
			end
			if (a_load_we_0) a_pc <= i_pc;
			if (a_load_we_1) a_uop[15:0] <= i_uop[15:0];
			if (a_load_we_2) a_uop[31:16] <= i_uop[31:16];
			if (a_load_we_3) a_uop[47:32] <= i_uop[47:32];
			if (a_load_we_4) a_uop[63:48] <= i_uop[63:48];
			if (a_load_we_5) a_uop[79:64] <= i_uop[79:64];
			if (a_load_we_6) a_uop[95:80] <= i_uop[95:80];
			if (a_load_we_7) begin
				a_uop[UOP_W-1:96] <= i_uop[UOP_W-1:96];
				a_pair_ctl_r <= i_uop[ATG_UOP_PAIR] && en_post_opd16[11];
				a_pair_n3_r  <= i_uop[ATG_UOP_PAIR] && en_post_opd16[11];
			end
			if (a_load_we_7a) begin
				a_sbe <= i_sbe;
				a_pair_n3_b_r    <= i_uop[ATG_UOP_PAIR] && en_post_opd16[12];
				a_pair_n3_cr_r   <= i_uop[ATG_UOP_PAIR] && en_post_opd16[12];
				a_pair_n3_opc0_r <= i_uop[ATG_UOP_PAIR] && en_post_opd16[12];
				a_pair_n3_opc1_r <= i_uop[ATG_UOP_PAIR] && en_post_opd16[12];
				a_unit_cr_r    <= i_uop[ATG_UOP_UNIT +: 4];
				a_unit_e0_r    <= i_uop[ATG_UOP_UNIT +: 4];
			end
			if (a_load_we_7b) begin
				a_unit_e1_r  <= i_uop[ATG_UOP_UNIT +: 4];
				a_unit_rdy_r <= i_uop[ATG_UOP_UNIT +: 4];
				a_mods_cr_r  <= i_uop[ATG_UOP_MOD +: 6];
				a_sd64_op_r  <= (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_LSU) && (i_uop[ATG_UOP_OP +: 8] == ATG_LSU_SD64);
			end
			if (a_load_we_7b1) begin
				a_mods_e0_r  <= i_uop[ATG_UOP_MOD +: 6];
				a_mods_e1_r  <= i_uop[ATG_UOP_MOD +: 6];
			end
			if (a_load_we_7c) begin
				a_clr31_1_cr_r <= ((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 1];
				a_inv31_1_cr_r <= ((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 0];
				a_clr15_1_cr_r <= (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 1];
				a_inv15_1_cr_r <= (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 0];
				a_clr31_2_cr_r <= ((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 3];
				a_inv31_2_cr_r <= ((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 2];
				a_clr15_2_cr_r <= (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 3];
				a_inv15_2_cr_r <= (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 2];
				a_clr31_3_cr_r <= ((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 5];
				a_inv31_3_cr_r <= ((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 4];
				a_clr15_3_cr_r <= (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 5];
				a_inv15_3_cr_r <= (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 4];
			end
			if (a_load_we_7d) begin
				a_clr31_1_g_r <= {4{((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 1]}};
				a_inv31_1_g_r <= {4{((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 0]}};
				a_clr15_1_g_r <= {4{(i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 1]}};
			end
			if (a_load_we_7e) begin
				a_inv15_1_g_r <= {4{(i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 0]}};
				a_k31_1_g_r   <= {4{!(((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 1]) ^ (((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 0])}};
				a_k15_1_g_r   <= {4{!((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 1]) ^ ((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 0])}};
			end
			if (a_load_we_7f) begin
				a_clr31_2_g_r <= {4{((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 3]}};
				a_inv31_2_g_r <= {4{((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 2]}};
				a_clr15_2_g_r <= {4{(i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 3]}};
			end
			if (a_load_we_7g) begin
				a_inv15_2_g_r <= {4{(i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 2]}};
				a_k31_2_g_r   <= {4{!(((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 3]) ^ (((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 2])}};
				a_k15_2_g_r   <= {4{!((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 3]) ^ ((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 2])}};
			end
			if (a_load_we_7h) begin
				a_clr31_3_g_r <= {4{((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 5]}};
				a_inv31_3_g_r <= {4{((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 4]}};
				a_clr15_3_g_r <= {4{(i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 5]}};
			end
			if (a_load_we_7i) begin
				a_inv15_3_g_r <= {4{(i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 4]}};
				a_k31_3_g_r   <= {4{!(((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 5]) ^ (((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU) || (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK)) && i_uop[ATG_UOP_MOD + 4])}};
				a_k15_3_g_r   <= {4{!((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 5]) ^ ((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK) && i_uop[ATG_UOP_MOD + 4])}};
			end
			if (sa_opd_g0)
				a_act_pre_r <= 8'd0;
			else if (a_load_we_8a)
				a_act_pre_r <= {8{i_valid}};
			if (sa_opd_g0)
				a_act_ren_r <= 4'd0;
			else if (a_load_we_8b)
				a_act_ren_r <= {4{i_valid}};
			if (sa_opd_g0)
				a_act <= 1'b0;
			else if (a_load_we_8)
				a_act <= i_valid;
			if (a_load_we_8) begin
				a_warp <= i_warp_a;
				a_q_warp_rep_r <= {4{i_warp_q}};
				a_rf_warp_r <= i_warp_rf;
			end
			if (a_load_we_9)
				a_rf_r1_r <= i_uop[ATG_UOP_RS1 +: 6];
			if (a_load_we_9c)
				a_rf_r2_r <= ((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_TEX) && i_uop[ATG_UOP_SUB + 4] && (i_uop[ATG_UOP_OP +: 2] == 2'd3)) ?
				             {i_uop[ATG_UOP_TEX_HI +: 2], i_uop[ATG_UOP_SUB +: 4]} :
				             i_uop[ATG_UOP_RS2 +: 6];
			if (a_load_we_9b) begin
				a_rs1_p1_r <= i_rs1_p1;
			end
			if (a_load_we_9a) begin
				a_rs3_p1_r <= i_rs3_p1;
				a_cr_r3_r <= (i_uop[ATG_UOP_PAIR] && en_post_opd16[13]) ? i_rs1_p1[4:0] : i_uop[ATG_UOP_RS3 +: 5];
			end
			if (a_load_we_kp[0]) a_kp1_0_g_r[11:0]  <= {2{opk_pre_direct(i_uop[ATG_UOP_RS1 +: 7])}};
			if (a_load_we_kp[1]) a_kp1_0_g_r[23:12] <= {2{opk_pre_direct(i_uop[ATG_UOP_RS1 +: 7])}};
			if (a_load_we_kp[2]) a_kp1_1_g_r[11:0]  <= {2{opk_pre_direct(i_uop[ATG_UOP_RS3 +: 7])}};
			if (a_load_we_kp[3]) a_kp1_1_g_r[23:12] <= {2{opk_pre_direct(i_uop[ATG_UOP_RS3 +: 7])}};
			if (a_load_we_kp[4]) a_kp2_g_r[11:0]    <= {2{opk_pre_direct(i_uop[ATG_UOP_RS2 +: 7])}};
			if (a_load_we_kp[5]) a_kp2_g_r[23:12]   <= {2{opk_pre_direct(i_uop[ATG_UOP_RS2 +: 7])}};
			if (a_load_we_kp[6]) a_kp3_0_g_r[11:0]  <= {2{((i_uop[ATG_UOP_PAIR] && en_post_opd14[9])  ? opk_pre_p1(i_uop[ATG_UOP_RS1 +: 7]) : opk_pre_direct(i_uop[ATG_UOP_RS3 +: 7]))}};
			if (a_load_we_kp[7]) a_kp3_0_g_r[23:12] <= {2{((i_uop[ATG_UOP_PAIR] && en_post_opd14[10]) ? opk_pre_p1(i_uop[ATG_UOP_RS1 +: 7]) : opk_pre_direct(i_uop[ATG_UOP_RS3 +: 7]))}};
			if (a_load_we_kp[8]) a_kp3_1_g_r[11:0]  <= {2{((i_uop[ATG_UOP_PAIR] && en_post_opd14[11]) ? opk_pre_p1(i_uop[ATG_UOP_RS3 +: 7]) : opk_pre_direct(i_uop[ATG_UOP_RS3 +: 7]))}};
			if (a_load_we_kp[9]) a_kp3_1_g_r[23:12] <= {2{((i_uop[ATG_UOP_PAIR] && en_post_opd14[12]) ? opk_pre_p1(i_uop[ATG_UOP_RS3 +: 7]) : opk_pre_direct(i_uop[ATG_UOP_RS3 +: 7]))}};

			if (sa_opd_g3) begin
				a_step         <= 1'b0;
				a_rmode_pass_r <= 1'b0;
				a_pass_ctl     <= 1'b0;
				a_pass_ctl_b   <= 1'b0;
				a_pass_r1_lo   <= 1'b0;
				a_pass_r1_hi   <= 1'b0;
				a_pass_r1_n3   <= 1'b0;
				a_pass_out     <= 1'b0;
			end else if (a_adv_2 && en_post_opd8[8]) begin
				if (a_needs_step1 && en_post_opd11[12] && !a_step) begin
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
						a_pass_ctl    <= 1'b0;
						a_pass_ctl_b  <= 1'b0;
						a_pass_r1_lo  <= 1'b0;
						a_pass_r1_hi  <= 1'b0;
						a_pass_r1_n3  <= 1'b0;
						a_pass_out    <= 1'b0;
					end else begin
						a_rmode_pass_r <= 1'b0;
						a_pass_ctl    <= 1'b0;
						a_pass_ctl_b  <= 1'b0;
						a_pass_r1_lo  <= 1'b0;
						a_pass_r1_hi  <= 1'b0;
						a_pass_r1_n3  <= 1'b0;
						a_pass_out    <= 1'b0;
					end
				end
			end
			if (sa_opd_g4) begin
				a_pass_r1_g_r <= 4'd0;
				a_pass_r1_1_r <= 4'd0;
				a_pass_r1_3_r <= 4'd0;
			end else if (a_adv_2 && en_post_opd15[14]) begin
				if (!(a_needs_step1 && en_post_opd14[1] && !a_step)) begin
					if (a_wide && en_post_opd15[15] && !a_pass_ctl) begin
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
			if (sa_opd_g5) begin
				a_grp         <= {GRP_W{1'b0}};
				a_grp_m_r     <= {GRP_W{1'b0}};
				a_grp_b_r     <= {GRP_W{1'b0}};
				a_rf_grp_r    <= {GRP_W{1'b0}};
			end else if (a_adv_2 && en_post_opd8[9] && !(a_needs_step1 && !a_step && en_post_opd14[4]) && !(a_wide && !a_pass_ctl && en_post_opd11[8]) && !(a_extra_pass && !a_rmode_pass_r)) begin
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
			if (sa_opd_g6a) begin
				a_grp_oh_r    <= {{(G-1){1'b0}}, 1'b1};
				a_grp_oh_ex_r <= {{(G-1){1'b0}}, 1'b1};
			end else if (a_adv_2 && en_post_opd15[12] && !(a_needs_step1 && !a_step && en_post_opd16[14]) && !(a_wide && !a_pass_ctl && en_post_opd15[13]) && !(a_extra_pass && !a_rmode_pass_r)) begin
				if (a_last_ex) begin
					a_grp_oh_r    <= {{(G-1){1'b0}}, 1'b1};
					a_grp_oh_ex_r <= {{(G-1){1'b0}}, 1'b1};
				end else begin
					a_grp_oh_r    <= a_grp_oh_next;
					a_grp_oh_ex_r <= a_grp_oh_next;
				end
			end
			if (sa_opd_g6b) begin
				a_grp_oh_kl_r <= {{(G-1){1'b0}}, 1'b1};
				a_grp_oh_cv_r <= {{(G-1){1'b0}}, 1'b1};
			end else if (a_adv_2 && en_post_opd8[10] && !(a_needs_step1 && !a_step && en_post_opd14[5]) && !(a_wide && !a_pass_ctl && en_post_opd11[9]) && !(a_extra_pass && !a_rmode_pass_r)) begin
				if (a_last_kl) begin
					a_grp_oh_kl_r <= {{(G-1){1'b0}}, 1'b1};
					a_grp_oh_cv_r <= {{(G-1){1'b0}}, 1'b1};
				end else begin
					a_grp_oh_kl_r <= a_grp_oh_next;
					a_grp_oh_cv_r <= a_grp_oh_next;
				end
			end
			if (sa_opd_g7) begin
				a_grp_base_cl_r <= 5'd0;
			end else if (a_adv_2 && en_post_opd8[10] && !(a_needs_step1 && !a_step && en_post_opd14[5]) && !(a_wide && !a_pass_ctl && en_post_opd11[9]) && !(a_extra_pass && !a_rmode_pass_r)) begin
				if (a_last_kl)
					a_grp_base_cl_r <= 5'd0;
				else
					a_grp_base_cl_r <= (G > 1) ? {a_grp_next, {($clog2(NPHYS)){1'b0}}} : 5'd0;
			end
			if (sa_opd_g7) begin
				a_grp_base_e0_r <= 5'd0;
				a_grp_base_e1_r <= 5'd0;
			end else if (a_adv_2 && en_post_opd8[12] && !(a_needs_step1 && !a_step && en_post_opd14[6]) && !(a_wide && !a_pass_ctl && en_post_opd11[10]) && !(a_extra_pass && !a_rmode_pass_r)) begin
				if (a_last_e) begin
					a_grp_base_e0_r <= 5'd0;
					a_grp_base_e1_r <= 5'd0;
				end else begin
					a_grp_base_e0_r <= (G > 1) ? {a_grp_next, {($clog2(NPHYS)){1'b0}}} : 5'd0;
					a_grp_base_e1_r <= (G > 1) ? {a_grp_next, {($clog2(NPHYS)){1'b0}}} : 5'd0;
				end
			end
			if (a_adv_2 && en_post_opd8[11]) begin
				if (a_needs_step1 && en_post_opd11[11] && !a_step) begin
					a_rf_r1_r <= a_n3_rf;
				end else if (a_wide && en_post_opd16[15] && !a_pass_ctl_b) begin
					a_rf_r1_r <= a_uop[ATG_UOP_RS3 +: 6];
				end else if (a_extra_pass && !a_rmode_pass_r) begin
					a_rf_r1_r <= a_sd64_a64 ? a_rs2_p1[5:0] : {a_uop[ATG_UOP_TEX_HI +: 2], a_uop[ATG_UOP_SUB +: 4]};
				end else if (!a_last_e1) begin
					a_rf_r1_r <= a_uop[ATG_UOP_RS1 +: 6];
				end
			end
			if (a_adv_2 && en_post_opd13[10]) begin
				if (a_needs_step1 && en_post_opd13[11] && !a_step) begin
					a_rf_r2_r <= 6'd0;
				end else if (a_wide && en_post_opd13[12] && !a_pass_ctl_b) begin
					a_rf_r2_r <= a_uop[ATG_UOP_RS2 +: 6];
				end else if (a_extra_pass && !a_rmode_pass_r) begin
					a_rf_r2_r <= a_sd64_a64 ? 6'd0 : a_uop[ATG_UOP_SAMP_SLOT +: 6];
				end else if (!(a_last && en_post_opd13[13])) begin
					a_rf_r2_r <= a_texsz_rmode ? {a_uop[ATG_UOP_TEX_HI +: 2], a_uop[ATG_UOP_SUB +: 4]} :
						a_uop[ATG_UOP_RS2 +: 6];
				end
			end
			if (a_adv_2 && en_post_opd8[13] && !(a_needs_step1 && !a_step && en_post_opd14[7])) begin
				if (a_wide && !a_pass_ctl_b)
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
	assign q_warp = (REG_IO != 0) ? a1_warp : b_warp;

	/* Stage A special-operand precomputation (only n[4:0] for n in 96..127) */
	function [7:0] opc_spec_lo_b0;
		input [4:0] n_lo;
		input [WARP_W-1:0] wn;
		input [159:0] qi;
		input qf_lo;
		input [15:0] prim_id_lo;
		input [4:0] vidx;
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
			5'd17: full = (qi[ATG_WI_KIND +: 2] == 2'd1) ? prim_id_lo : 16'd0;
			5'd18: full = {16{qf_lo}};
			5'd19: full = qi[ATG_WI_NWGX +: 16];
			5'd20: full = qi[ATG_WI_NWGX + 16 +: 16];
			5'd21: full = qi[ATG_WI_NWGX + 32 +: 16];
			5'd22: full = 16'h3C00;
			5'd23: full = qi[ATG_WI_MASK +: 16];
			5'd24: full = 16'd0;
			5'd30: full = (ENABLE_MULTIVIEW != 0) ? {11'd0, vidx} : 16'd0;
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
		input [15:0] prim_id_lo;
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
			5'd17: full = (qi[ATG_WI_KIND +: 2] == 2'd1) ? prim_id_lo : 16'd0;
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
		input [15:0] prim_id_hi;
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
			5'd17: full = (qi[ATG_WI_KIND +: 2] == 2'd1) ? prim_id_hi : 16'd0;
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
		input [15:0] prim_id_hi;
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
			5'd17: full = (qi[ATG_WI_KIND +: 2] == 2'd1) ? prim_id_hi : 16'd0;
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
	 * per operand, and the lane's own part (its GPR, zero for operand 63, its lane
	 * number, its killed bit), chosen per lane.  Everything they read is an
	 * argument (so that always @(*) sees it). */
	function [31:0] opc;
		input [6:0] n;
		input [31:0] cw;
		input [WARP_W-1:0] wn;
		input [159:0] qi;
		input [31:0] qe;
		input [31:0] prim_id;
		input [4:0] vidx;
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
				7'd113: opc = (qi[ATG_WI_KIND +: 2] == 2'd1) ? prim_id : 32'd0;
				7'd114: opc = {32{qi[ATG_WI_FRONT]}};
				7'd115: opc = {16'd0, qi[ATG_WI_NWGX +: 16]};
				7'd116: opc = {16'd0, qi[ATG_WI_NWGX + 16 +: 16]};
				7'd117: opc = {16'd0, qi[ATG_WI_NWGX + 32 +: 16]};
				7'd118: opc = 32'h3C003C00;
				7'd119: opc = qi[ATG_WI_MASK +: 32];
				7'd120: opc = 32'd0;
				7'd121: opc = 32'd0;
				7'd126: opc = (ENABLE_MULTIVIEW != 0) ? {27'd0, vidx} : 32'd0;
				default: opc = 32'd0;
				endcase
			end
		end
	endfunction

	/* How the lane combines the common part: 0 = the common part, 1 = the GPR,
	 * 2 = zero, 3 = the lane number, 4 = the killed bit, 5 = common + lane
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
		input [31:0] com, gpr;
		input [4:0] lane;
		input kl;
		input [31:0] com_lane;	/* com + lane */
		begin
			case (k)
			3'd1: opl = gpr;
			3'd2: opl = 32'd0;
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

	genvar g_frf;
	generate
		for (g_frf = 0; g_frf < DW; g_frf = g_frf + 16) begin : g_fwd_rf_rst
			always @(posedge clk or posedge rst_s1_p[20 + (g_frf / 16)]) begin
				if (rst_s1_p[20 + (g_frf / 16)]) fwd_rf_data[g_frf +: 16] <= 16'd0;
				else                             fwd_rf_data[g_frf +: 16] <= fwd_wb_data[g_frf +: 16];
			end
		end
	endgenerate
	always @(posedge clk or posedge rst_s1_p[19]) begin
		if (rst_s1_p[19]) fwd_rf_lanes <= {NPHYS{1'b0}};
		else              fwd_rf_lanes <= fwd_wb_lanes;
	end

	/* The common part and the kind of each operand, once per instruction. */
	wire [31:0] com1 = opc(b_n1, cr_data[31:0], b_warp, b_q_info, q_exec, b_q_ext[47:16], view_idx);
	wire [31:0] com2 = opc(b_n2, cr_data[63:32], b_warp, b_q_info, q_exec, b_q_ext[47:16], view_idx);
	wire [31:0] com3 = opc(b_n3, cr_data[95:64], b_warp, b_q_info, q_exec, b_q_ext[47:16], view_idx);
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
		(fwd_wb_valid && b_is_gpr1 && (fwd_wb_rd < 7'd63) && (fwd_wb_warp == b_warp) && (fwd_wb_grp == b_grp) && (fwd_wb_rd[5:0] == b_n1[5:0])) :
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
		(fwd_wb_valid && b_is_gpr2 && (fwd_wb_rd < 7'd63) && (fwd_wb_warp == b_warp) && (fwd_wb_grp == b_grp) && (fwd_wb_rd[5:0] == b_n2[5:0])) :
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
		(fwd_wb_valid && b_is_gpr3 && (fwd_wb_rd < 7'd63) && (fwd_wb_warp == b_warp) && (fwd_wb_grp == b_grp) && (fwd_wb_rd[5:0] == b_n3[5:0])) :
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
			wire [15:0] dm_x = {8'd0, cl_s[7:0]};
			wire [15:0] dm_y = 16'd0;
			wire is_vs_b = (b_q_info[ATG_WI_KIND +: 2] == 2'd0);
			wire [31:0] cl_1 = ((b_n1 == 7'd109) && (b_q_ext[7:0] != 8'd0)) ? {24'd0, dm_x[7:0]} : (b_n1 == 7'd110) ? {24'd0, dm_y[7:0]} : (b_n1 == 7'd111) ? {24'd0, dm_y[15:8]} : (b_n1 == 7'd120 && is_vs_b) ? sys_vtx_mem[{b_warp, ln}] : (b_n1 == 7'd121 && is_vs_b) ? sys_inst_mem[{b_warp, ln}] : cl;
			wire [31:0] cl_2 = ((b_n2 == 7'd109) && (b_q_ext[7:0] != 8'd0)) ? {24'd0, dm_x[7:0]} : (b_n2 == 7'd110) ? {24'd0, dm_y[7:0]} : (b_n2 == 7'd111) ? {24'd0, dm_y[15:8]} : (b_n2 == 7'd120 && is_vs_b) ? sys_vtx_mem[{b_warp, ln}] : (b_n2 == 7'd121 && is_vs_b) ? sys_inst_mem[{b_warp, ln}] : cl;
			wire [31:0] cl_3 = ((b_n3 == 7'd109) && (b_q_ext[7:0] != 8'd0)) ? {24'd0, dm_x[7:0]} : (b_n3 == 7'd110) ? {24'd0, dm_y[7:0]} : (b_n3 == 7'd111) ? {24'd0, dm_y[15:8]} : (b_n3 == 7'd120 && is_vs_b) ? sys_vtx_mem[{b_warp, ln}] : (b_n3 == 7'd121 && is_vs_b) ? sys_inst_mem[{b_warp, ln}] : cl;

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
			wire [31:0] early_op1 = (k1 == 3'd1) ? early_gpr1 : opl(k1, com1, 32'd0, ln, kill_g[l], cl_1);
			wire [31:0] early_va1 = fmod(early_op1, mods[0], mods[1], fp_unit, pk_unit);
			wire [31:0] rf_d1 = ((REG_IO != 0) && b_use_hold) ? b_rdata_hold[l*32 +: 32] : r_data[l*32 +: 32];
			wire [31:0] rf_d2 = ((REG_IO != 0) && b_use_hold) ? b_rdata_hold[DW + l*32 +: 32] : r_data[DW + l*32 +: 32];
			wire [31:0] rf_va1_0 = fmod(r_data[l*32 +: 32], mods[0], mods[1], fp_unit, pk_unit);
			wire [31:0] rf_va1_r = {(rf_d1[31] & ~b_clr31_1) ^ b_inv31_1, rf_d1[16 +: 15],
				(rf_d1[15] & ~b_clr15_1) ^ b_inv15_1, rf_d1[0 +: 15]};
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
			wire [31:0] early_op2 = (k2 == 3'd1) ? early_gpr2 : opl(k2, com2, 32'd0, ln, kill_g[l], cl_2);
			wire [31:0] early_vb2 = fmod(early_op2, mods[2], mods[3], fp_unit, pk_unit);
			wire [31:0] rf_vb2_0 = fmod(r_data[DW + l*32 +: 32], mods[2], mods[3], fp_unit, pk_unit);
			wire [31:0] rf_vb2_r = {(rf_d2[31] & ~b_clr31_2) ^ b_inv31_2, rf_d2[16 +: 15],
				(rf_d2[15] & ~b_clr15_2) ^ b_inv15_2, rf_d2[0 +: 15]};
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
			wire [31:0] early_op3 = (k3 == 3'd1) ? fwd_data_3 : opl(k3, com3, 32'd0, ln, kill_g[l], cl_3);
			wire [31:0] early_vc3 = fmod(early_op3, mods[4], mods[5], fp_unit, pk_unit);
			wire [31:0] rf_vc3_0 = fmod(r_data[0 + l*32 +: 32], mods[4], mods[5], fp_unit, pk_unit);
			wire [31:0] rf_vc3_r = {(rf_d1[31] & ~b_clr31_3) ^ b_inv31_3, rf_d1[16 +: 15],
				(rf_d1[15] & ~b_clr15_3) ^ b_inv15_3, rf_d1[0 +: 15]};
			assign vc[l*32 + 0  +: 8] = (REG_IO != 0) ? (b_use_rf3_b0 ? rf_vc3_r[7:0]   : b_early_vc[l*32 + 0  +: 8]) : (use_rf3 ? rf_vc3_0[7:0]   : early_vc3[7:0]);
			assign vc[l*32 + 8  +: 8] = (REG_IO != 0) ? (b_use_rf3_b1 ? rf_vc3_r[15:8]  : b_early_vc[l*32 + 8  +: 8]) : (use_rf3 ? rf_vc3_0[15:8]  : early_vc3[15:8]);
			assign vc[l*32 + 16 +: 8] = (REG_IO != 0) ? (b_use_rf3_b2 ? rf_vc3_r[23:16] : b_early_vc[l*32 + 16 +: 8]) : (use_rf3 ? rf_vc3_0[23:16] : early_vc3[23:16]);
			assign vc[l*32 + 24 +: 8] = (REG_IO != 0) ? (b_use_rf3_b3 ? rf_vc3_r[31:24] : b_early_vc[l*32 + 24 +: 8]) : (use_rf3 ? rf_vc3_0[31:24] : early_vc3[31:24]);
		end
	endgenerate

	assign x_valid = !sess_abort_x_r && b_valid;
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
	assign x_uop_lds = (REG_IO != 0) ? b_uop_lds : (b_uop_lds | ({{(UOP_W-1){1'b0}}, b_pass} << (ATG_UOP_OP + ATG_TEX_PASS2)));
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
	wire unused_ok = &{1'b0, view_idx, sa_opd_g10, en_post_opd_sa1[15:2], a_n1, a_n2[6], a_n3[6], a_rf_r1, a_rf_r2, a1_lid_pend, a_lid_pend_pre_r, a_lid_pend_ren_r, a1_fp_unit, a1_pk_unit, a1_mods_cr, mods[6], exec_g, kill_g, cov_g, grp_base, b_q_info, unused_fwd_ex4, cl_co_unused, a_cl_hi_co_unused, a_cl_co_unused, b_sg_last_r, unit_ready, ir1_co_unused, ir3_co_unused, a_act_pre_r[7], a_adv_3, a_adv_3a, a_adv_3b, a_adv_3c, b_adv_3, b_adv_4, a_unit_e0, a_unit_e1, a_mods_e0, a_mods_e1, a_unit_e0_r, a_unit_e1_r, a_mods_e0_r, a_mods_e1_r, en_post_opd7[13:12], en_post_opd8[15:14], en_post_opd8[7], en_post_opd10[15:14], en_post_opd13[15:14], en_post_opd13[8:4], en_post_opd14[3:2], exec_last_grp, exec_pend, i_no_skip_uop, i_exec_dirty, i_exec_last_grp, i_exec_pend};
endmodule

`default_nettype wire
