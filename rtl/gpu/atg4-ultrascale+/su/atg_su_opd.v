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
 *   A0: addresses RF (r_en/r_warp/r_grp/r_regs), constant bank (cr_en/cr_idx),
 *       and vtx/inst BRAMs; precomputes warp-common special operands and
 *       advances group/step/pass every cycle while not stalled.
 *   A1: aligned with RF BRAM read cycle 1, constant bank cr_data, and
 *       vtx_q1/inst_q1; computes per-lane early operands and masks.
 *   B:  aligned with RF registered output (q1_pipe/q2_pipe); selects operands,
 *       applies float abs/neg modifiers, and drives x_*.
 *
 * Stall and ordering:
 *   Strictly in-order (A0 -> A1 -> B).  When unit_ready is 0, A0 and A1
 *   freeze (r_en/cr_en=0 holds RF stage 1, cr_data, vtx_q1/inst_q1), while
 *   1-entry b_rdata_hold captures Stage B's RF data on the first stall cycle
 *   so Stage B holds x_* and resumes with 0 bubbles when unit_ready returns.
 *   Instructions reading lid_x/y/z drain non-pipelined in A1 until divmod
 *   completes (a1_lid_pend gates A0).  sess_abort clears all valid/hold flags.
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
	output wire r_oe,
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
	input wire [NWARPS*32-1:0] q_exec_all,
	input wire [NWARPS*32-1:0] q_killed_all,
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

	wire rst_p = !rst_n;

	/* Stage A: the instruction whose next group addresses the RF. */
	reg a_act;
	reg [WARP_W-1:0] a_warp;
	reg [15:0] a_pc;
	reg [UOP_W-1:0] a_uop;
	reg [SBE_W:0] a_sbe;
	reg [GRP_W-1:0] a_grp;
	reg [G-1:0] a_grp_oh_r;
	reg a_pair_r;
	reg a_sd64_op_r;
	reg [5:0] a_mods_cr_r;
	reg a_clr31_1_cr_r, a_inv31_1_cr_r, a_clr15_1_cr_r, a_inv15_1_cr_r;
	reg a_clr31_2_cr_r, a_inv31_2_cr_r, a_clr15_2_cr_r, a_inv15_2_cr_r;
	reg a_clr31_3_cr_r, a_inv31_3_cr_r, a_clr15_3_cr_r, a_inv15_3_cr_r;
	reg [5:0] a_kp1_0_r, a_kp1_1_r, a_kp2_r, a_kp3_0_r, a_kp3_1_r;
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
	reg a_pass_r;	/* second operand pass for PAIR + USE3 */
	reg a1_v;	/* 1 = Stage A1 holds a valid group ready for Stage B (REG_IO != 0) */
	reg a1_lid_pend;	/* 1 = Stage A1 waiting for lid_x/y/z divmod completion */
	reg a1_lid_use_hold;	/* 1 = Stage A1 step1 uses b_rdata_hold after lid drain */
	reg [WARP_W-1:0] a1_warp;
	reg [15:0] a1_pc;
	reg [UOP_W-1:0] a1_uop;
	reg [SBE_W:0] a1_sbe;
	reg [GRP_W-1:0] a1_grp;
	localparam integer WG = NWARPS * G;
	reg [G-1:0] a1_grp_oh;
	reg [WG-1:0] a1_wg_oh;
	reg a1_step, a1_step_done, a1_needs_step1;
	reg a1_pass, a1_rmode_pass, a1_texsz_rmode;
	reg a1_last;
	reg [3:0] a1_unit;
	reg [7:0] a1_op;
	reg a1_fp_unit, a1_pk_unit;
	reg [5:0] a1_mods_cr;
	reg a1_clr31_1, a1_inv31_1, a1_clr15_1, a1_inv15_1;
	reg a1_clr31_2, a1_inv31_2, a1_clr15_2, a1_inv15_2;
	reg a1_clr31_3, a1_inv31_3, a1_clr15_3, a1_inv15_3;
	reg [6:0] a1_n1, a1_n2, a1_n3;
	reg [GRP_W-1:0] a_last_grp_r;	/* registered highest non-empty EXEC group (or G-1 if guarded/disabled) */
	reg a_is_last_r;	/* 1 = current Stage A group is the last group (a_grp == a_last_grp_r) */
	reg [3:0] a_act_pre_r, a_lid_pend_pre_r;
	reg [2:0] a_lid_cnt_r;
	reg       a_wait_s1_r, a_wait_s2_r, a_wait_s3_r, a_wait_s4_r;
	reg [3:0] a_act_ren_r, a_lid_pend_ren_r;
	reg [WARP_W*4-1:0] a_q_warp_rep_r;
	reg [WARP_W-1:0] a_rf_warp_r;
	reg [GRP_W-1:0] a_rf_grp_r;
	reg [5:0] a_rf_r1_r;
	reg [5:0] a_rf_r2_r;
	reg [4:0] a_cr_r3_r;
	reg [6:0] a_rs1_p1_r, a_rs3_p1_r;
	/* Stage B: the group on x_*. */
	reg b_valid, b_last;
	reg [3:0] b_unit_r;
	reg [13:1] b_rdy_oh_r;
	reg b_valid_last_r;
	reg [WARP_W-1:0] b_warp;
	reg [15:0] b_pc;
	reg [UOP_W-1:0] b_uop;
	reg [UOP_W-1:0] b_uop_pt, b_uop_fp, b_uop_ln, b_uop_lds;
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
	wire b_adv_fast_r = b_adv_fast;
	wire b_adv_fast_c = b_adv_fast;
	wire b_adv_fast_x = b_adv_fast;
	wire b_adv_fast_b = b_adv_fast;
	wire a_lid_pend_ctl = a_lid_pend_pre_r[3];
	wire a_act_ctl = a_act_pre_r[3];
	wire a_act_adv = a_act;
	wire a_step_ctl = a_step;
	wire r_en_fast   = a_act_ctl && !a_lid_pend_ctl && b_adv_fast_r;
	wire cr_en_fast  = a_act_ctl && !a_lid_pend_ctl && !a_step_ctl && b_adv_fast_c;
	wire x_end_fast  = b_valid_last_r && b_adv_fast_x;
	assign r_oe = (REG_IO != 0) ? (b_adv_fast_r && !a1_lid_pend) : 1'b1;

	wire [3:0] b_unit = b_uop[ATG_UOP_UNIT +: 4];
	wire b_rdy = (REG_IO != 0) ? b_adv_fast_b : unit_ready[b_unit];
	wire b_adv = (REG_IO != 0) ? b_adv_fast_b : (!b_valid || b_rdy);
	assign x_end_out = !sess_abort && ((REG_IO != 0) ? x_end_fast : (b_valid && b_last && b_rdy));
	wire a0_fire = a_act_adv && !a1_lid_pend && b_adv_fast_b;
	wire a_adv = (REG_IO != 0) ? a0_fire : (a_act_adv && b_adv);
	wire a_tex_rmode = (a_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_TEX) && a_uop[ATG_UOP_SUB + 4] && (a_uop[ATG_UOP_OP +: 2] != 2'd3);
	wire a_texsz_rmode = (a_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_TEX) && a_uop[ATG_UOP_SUB + 4] && (a_uop[ATG_UOP_OP +: 2] == 2'd3);
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire a_sd64_op = a_sd64_op_r;
`else
	wire a_sd64_op = (a_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_LSU) && (a_uop[ATG_UOP_OP +: 8] == ATG_LSU_SD64);
`endif
	wire a_sd64_s0 = a_sd64_op && !a_pair_r;
	wire a_sd64_a64 = a_sd64_op && a_pair_r;
	wire a_extra_pass = a_tex_rmode || a_sd64_a64;
	/* A second coordinate pass is pending only before the Register-mode
	 * pass, which is the last one of its group. */
	wire a_wide = a_pair_r && a_uop[ATG_UOP_USE3] && !a_rmode_pass_r;
	wire a_needs_step1 = !a_rmode_pass_r && (a_uop[ATG_UOP_USE3] || a_pair_r || a_sd64_s0);
	wire a_step_done = !a_needs_step1 || a_step_ctl;
	wire a_pass_done = (!a_wide || a_pass_r) && (!a_extra_pass || a_rmode_pass_r) && a_step_done;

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
		(a_act && (a_unit == ATG_UNIT_EXEC) && (a_warp == i_warp)) ||
		((REG_IO != 0) && (a1_v || a1_lid_pend) && (a1_unit == ATG_UNIT_EXEC) && (a1_warp == i_warp)) ||
		(b_valid && (b_unit_r == ATG_UNIT_EXEC) && (b_warp == i_warp)) ||
		i_exec_pend;
	wire [GRP_W-1:0] i_last_grp =
		(SKIP_EMPTY != 0 && REG_IO != 0 && G > 1) ?
			((i_no_skip_uop || i_exec_dirty) ? GRP_MAX : i_exec_last_grp) :
			GRP_MAX;

	wire a_last = a_is_last_r && a_pass_done;
	assign i_ready = !a_act_adv || (a_adv && a_last);

	/* Operand numbers; operand 3 is rs1+1 for the PAIR instructions;
	 * operands 1 and 3 are rs3 and rs3+1 on a second pass. */
	wire [6:0] a_r1 = a_pass_r ? a_uop[ATG_UOP_RS3 +: 7] : a_uop[ATG_UOP_RS1 +: 7];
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
	wire [6:0] a_n3 = a_sd64_s0 ? a_rs2_p1 : (a_pair_r ? (a_pass_r ? a_rs3_p1_r : a_rs1_p1_r) : a_uop[ATG_UOP_RS3 +: 7]);
	wire a_uses_lid_w = ((a_n1 >= 7'd109) && (a_n1 <= 7'd111)) ||
	                    ((a_n2 >= 7'd109) && (a_n2 <= 7'd111)) ||
	                    ((a_n3 >= 7'd109) && (a_n3 <= 7'd111));
	wire [5:0] a_n3_rf = a_n3[5:0];

	wire [6:0] a_rf_r1 = a_rmode_pass_r ? (a_sd64_a64 ? a_rs2_p1 : {1'b0, a_uop[ATG_UOP_TEX_HI +: 2], a_uop[ATG_UOP_SUB +: 4]}) : (a_step_ctl ? a_n3 : a_r1);
	wire [6:0] a_rf_r2 = a_rmode_pass_r ? (a_sd64_a64 ? 7'd0 : {1'b0, a_uop[ATG_UOP_SAMP_SLOT +: 6]}) : (a_texsz_rmode ? {1'b0, a_uop[ATG_UOP_TEX_HI +: 2], a_uop[ATG_UOP_SUB +: 4]} : (a_step_ctl ? 7'd0 : a_n2));

	assign r_en = !sess_abort && ((REG_IO != 0) ? r_en_fast : (a_act && b_adv));
	genvar grn;
	generate
		for (grn = 0; grn < 8; grn = grn + 1) begin : g_ren_rep
			wire ren_g4_s = a_act_ren_r[grn % 4] && !a_lid_pend_ren_r[grn % 4];
			assign r_en_rep[grn] = !sess_abort && ((REG_IO != 0) ? (ren_g4_s && b_adv_fast_r) : r_en);
		end
	endgenerate
	assign r_warp = a_rf_warp_r;
	assign r_grp = a_rf_grp_r;
	assign r_regs = {a_rf_r2_r, a_rf_r1_r};
	assign cr_en = !sess_abort && ((REG_IO != 0) ? cr_en_fast : (a_act && b_adv && (!a_needs_step1 || !a_step)));
	wire [4:0] a_n1_cr = (REG_IO != 0) ? a_rf_r1_r[4:0] : a_n1[4:0];
	wire [4:0] a_n2_cr = (REG_IO != 0) ? a_rf_r2_r[4:0] : a_n2[4:0];
	wire [4:0] a_n3_cr = (REG_IO != 0) ? a_cr_r3_r      : a_n3[4:0];

	assign cr_idx = {a_n3_cr, a_n2_cr, a_n1_cr};

	wire a_match_wb_1 = fwd_wb_valid && (a_n1 < 7'd63) && (fwd_wb_rd < 7'd63) &&
	                    (fwd_wb_warp == a_warp) && (fwd_wb_grp == a_grp) && (fwd_wb_rd[5:0] == a_n1[5:0]);
	wire a_match_wb_2 = fwd_wb_valid && (a_n2 < 7'd63) && (fwd_wb_rd < 7'd63) &&
	                    (fwd_wb_warp == a_warp) && (fwd_wb_grp == a_grp) && (fwd_wb_rd[5:0] == a_n2[5:0]);
	wire a_match_wb_3 = fwd_wb_valid && (a_n3 < 7'd63) && (fwd_wb_rd < 7'd63) &&
	                    (fwd_wb_warp == a_warp) && (fwd_wb_grp == a_grp) && (fwd_wb_rd[5:0] == a_n3[5:0]);

	wire a_match_alu_ex4_1 = fwd_alu_ex3_valid && (a_n1 < 7'd63) && (fwd_alu_ex3_rd < 7'd63) &&
	                         (fwd_alu_ex3_warp == a_warp) && (fwd_alu_ex3_grp == a_grp) && (fwd_alu_ex3_rd[5:0] == a_n1[5:0]);
	wire a_match_alu_ex4_2 = fwd_alu_ex3_valid && (a_n2 < 7'd63) && (fwd_alu_ex3_rd < 7'd63) &&
	                         (fwd_alu_ex3_warp == a_warp) && (fwd_alu_ex3_grp == a_grp) && (fwd_alu_ex3_rd[5:0] == a_n2[5:0]);
	wire a_match_alu_ex4_3 = fwd_alu_ex3_valid && (a_n3 < 7'd63) && (fwd_alu_ex3_rd < 7'd63) &&
	                         (fwd_alu_ex3_warp == a_warp) && (fwd_alu_ex3_grp == a_grp) && (fwd_alu_ex3_rd[5:0] == a_n3[5:0]);

	wire a_match_alu_ex5_1 = fwd_alu_ex4_valid && (a_n1 < 7'd63) && (fwd_alu_ex4_rd < 7'd63) &&
	                         (fwd_alu_ex4_warp == a_warp) && (fwd_alu_ex4_grp == a_grp) && (fwd_alu_ex4_rd[5:0] == a_n1[5:0]);
	wire a_match_alu_ex5_2 = fwd_alu_ex4_valid && (a_n2 < 7'd63) && (fwd_alu_ex4_rd < 7'd63) &&
	                         (fwd_alu_ex4_warp == a_warp) && (fwd_alu_ex4_grp == a_grp) && (fwd_alu_ex4_rd[5:0] == a_n2[5:0]);
	wire a_match_alu_ex5_3 = fwd_alu_ex4_valid && (a_n3 < 7'd63) && (fwd_alu_ex4_rd < 7'd63) &&
	                         (fwd_alu_ex4_warp == a_warp) && (fwd_alu_ex4_grp == a_grp) && (fwd_alu_ex4_rd[5:0] == a_n3[5:0]);

	reg b_hit_alu_ex4_1, b_hit_alu_ex4_2, b_hit_alu_ex4_3;
	reg b_hit_alu_ex5_1, b_hit_alu_ex5_2, b_hit_alu_ex5_3;
	reg [159:0] b_q_info;
	reg [47:0] b_q_ext;

	/* Stage A precomputation registers for REG_IO != 0 */
	reg [2:0] a_k1_r, a_k2_r, a_k3_r;
	reg [NPHYS*3-1:0] a_k1_l_r, a_k2_l_r, a_k3_l_r;
	reg a_u1_cr_r, a_u1_q_r, a_u2_cr_r, a_u2_q_r, a_u3_cr_r, a_u3_q_r;
	reg [1:0] a_cl_sel1_r, a_cl_sel2_r, a_cl_sel3_r;
	reg [31:0] a_cval1_r, a_cval2_r, a_cval3_r;
	wire [NPHYS*9-1:0] a_cl_r;
	wire [NPHYS*8-1:0] a_lidx_r, a_lidy_r, a_lidz_r;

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

`ifdef SYNTH_KINTEX_ULTRASCALE
	function [9:0] divmod6_r4_s12;
		input [5:0] n;
		input [7:0] d;
		input [6:0] d3_in;
		reg [5:0] d1;
		reg [6:0] d2, d3;
		reg [3:0] qhi;
		reg [5:0] r;
		reg [1:0] r0;
		reg [4:0] r1, s1_1, s1_2, s1_3;
		begin
			d1 = d[5:0];
			d2 = {d1, 1'b0};
			d3 = d3_in;
			qhi = 4'd0;
			if ((d == 8'd0) || (d == 8'd1) || (|d[7:6]) || (d[5:0] > 6'd38)) begin
				r = n;
			end else if (d[5:4] != 2'd0) begin
				r = {2'd0, n[5:2]};
			end else begin
				if (({2'd0, n[5:4]} >= d[3:0]) && (d[3:2] == 2'd0)) begin
					qhi[2] = 1'b1;
					r0 = n[5:4] - d[1:0];
				end else begin
					r0 = n[5:4];
				end
				r1 = {1'b0, r0, n[3:2]};
				s1_1 = r1 - {1'b0, d[3:0]};
				s1_2 = r1 - {d[3:0], 1'b0};
				s1_3 = r1 - d3[4:0];
				if (!s1_3[4] && (d3[6:4] == 3'd0)) begin
					qhi[1:0] = 2'd3;
					r = {2'd0, s1_3[3:0]};
				end else if (!s1_2[4] && !d2[4]) begin
					qhi[1:0] = 2'd2;
					r = {2'd0, s1_2[3:0]};
				end else if (!s1_1[4]) begin
					qhi[1:0] = 2'd1;
					r = {2'd0, s1_1[3:0]};
				end else begin
					qhi[1:0] = 2'd0;
					r = {2'd0, r1[3:0]};
				end
			end
			divmod6_r4_s12 = {qhi, r};
		end
	endfunction

	function [15:0] divmod6_r4_s3;
		input [3:0] qhi;
		input [5:0] r_in;
		input [1:0] n10;
		input [7:0] d;
		input [6:0] d3_in;
		reg [5:0] d1;
		reg [6:0] d2, d3;
		reg [5:0] q, r;
		reg [8:0] r2, s2_1, s2_2, s2_3;
		begin
			if (d == 8'd0 || (|d[7:6]) || (d[5:0] > 6'd38)) begin
				divmod6_r4_s3 = {10'd0, r_in};
			end else if (d == 8'd1) begin
				divmod6_r4_s3 = {2'd0, r_in, 8'd0};
			end else begin
				d1 = d[5:0];
				d2 = {d1, 1'b0};
				d3 = d3_in;
				q[5:2] = qhi;
				r2 = {1'b0, r_in, n10};
				s2_1 = r2 - {3'd0, d1};
				s2_2 = r2 - {2'd0, d2};
				s2_3 = r2 - {2'd0, d3};
				if (!s2_3[8]) begin
					q[1:0] = 2'd3;
					r = s2_3[5:0];
				end else if (!s2_2[8]) begin
					q[1:0] = 2'd2;
					r = s2_2[5:0];
				end else if (!s2_1[8]) begin
					q[1:0] = 2'd1;
					r = s2_1[5:0];
				end else begin
					q[1:0] = 2'd0;
					r = r2[5:0];
				end
				divmod6_r4_s3 = {2'd0, q, 2'd0, r};
			end
		end
	endfunction

	function [15:0] divmod6_r4_fn;
		input [5:0] n;
		input [7:0] d;
		input [6:0] d3_in;
		reg [5:0] d1;
		reg [6:0] d2, d3;
		reg [5:0] q, r;
		reg [1:0] r0;
		reg [4:0] r1, s1_1, s1_2, s1_3;
		reg [8:0] r2, s2_1, s2_2, s2_3;
		begin
			if (d == 8'd0 || (|d[7:6]) || (d[5:0] > 6'd38)) begin
				divmod6_r4_fn = {10'd0, n};
			end else if (d == 8'd1) begin
				divmod6_r4_fn = {2'd0, n, 8'd0};
			end else begin
				d1 = d[5:0];
				d2 = {d1, 1'b0};
				d3 = d3_in;
				q = 6'd0;
				if (d[5:4] != 2'd0) begin
					r = {2'd0, n[5:2]};
				end else begin
					if (({2'd0, n[5:4]} >= d[3:0]) && (d[3:2] == 2'd0)) begin
						q[4] = 1'b1;
						r0 = n[5:4] - d[1:0];
					end else begin
						r0 = n[5:4];
					end
					r1 = {1'b0, r0, n[3:2]};
					s1_1 = r1 - {1'b0, d[3:0]};
					s1_2 = r1 - d[3:0] * 2;
					s1_3 = r1 - d3[4:0];
					if (!s1_3[4] && (d3[6:4] == 3'd0)) begin
						q[3:2] = 2'd3;
						r = {2'd0, s1_3[3:0]};
					end else if (!s1_2[4] && !d2[4]) begin
						q[3:2] = 2'd2;
						r = {2'd0, s1_2[3:0]};
					end else if (!s1_1[4]) begin
						q[3:2] = 2'd1;
						r = {2'd0, s1_1[3:0]};
					end else begin
						q[3:2] = 2'd0;
						r = {2'd0, r1[3:0]};
					end
				end
				r2 = {1'b0, r, n[1:0]};
				s2_1 = r2 - {3'd0, d1};
				s2_2 = r2 - {2'd0, d2};
				s2_3 = r2 - {2'd0, d3};
				if (!s2_3[8]) begin
					q[1:0] = 2'd3;
					r = s2_3[5:0];
				end else if (!s2_2[8]) begin
					q[1:0] = 2'd2;
					r = s2_2[5:0];
				end else if (!s2_1[8]) begin
					q[1:0] = 2'd1;
					r = s2_1[5:0];
				end else begin
					q[1:0] = 2'd0;
					r = r2[5:0];
				end
				divmod6_r4_fn = {2'd0, q, 2'd0, r};
			end
		end
	endfunction
`endif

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

	/* Replicated enables for Stage A0 precomputation, Stage A1->B, and Stage A0 load */
	wire a_pre_en_0 = (REG_IO != 0) && a_act_pre_r[0] && !a_lid_pend_pre_r[0] && b_adv_fast_b;
	wire a_pre_en_1 = (REG_IO != 0) && a_act_pre_r[1] && !a_lid_pend_pre_r[1] && b_adv_fast_b;
	wire a_pre_en_2 = (REG_IO != 0) && a_act_pre_r[2] && !a_lid_pend_pre_r[2] && b_adv_fast_b;
	wire a_pre_en_3 = (REG_IO != 0) && a_act_pre_r[3] && !a_lid_pend_pre_r[3] && b_adv_fast_b;

	wire a_stgb_ctl = (REG_IO != 0) ? (a1_v && a1_step_done && b_adv_fast_b) : (b_adv && a_act && a_step_done);
	wire a_hold_en  = (REG_IO == 0) && a_step && b_adv;
	wire a_load_we  = !a_act || (a_adv && a_last);

	wire [DW-1:0] b_early_va, b_early_vb, b_early_vc;
	wire [DW-1:0] b_sys_vtx, b_sys_inst;
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* equivalent_register_removal = "no" *)
`endif
	reg [NPHYS*4-1:0] b_src1_sel_rep, b_src2_sel_rep, b_src3_sel_rep;
	reg b_clr31_1, b_inv31_1, b_clr15_1, b_inv15_1;
	reg b_clr31_2, b_inv31_2, b_clr15_2, b_inv15_2;
	reg b_clr31_3, b_inv31_3, b_clr15_3, b_inv15_3;
	reg [2*NPHYS-1:0] b_mask_r;
	reg [31:0] b_info_r;

	wire [4:0] a_grp_base = (G > 1) ? {a_grp, {($clog2(NPHYS)){1'b0}}} : 5'd0;
	wire [3:0] a_cl_hi0 = {1'b0, q_info[ATG_WI_LID+5 +: 3]};
	wire [3:0] a_cl_hi1;
	wire a_cl_hi_co_unused;
	am_add #(.W(4)) u_acl_hi (.a(a_cl_hi0), .b(4'd1), .ci(1'b0), .s(a_cl_hi1), .co(a_cl_hi_co_unused));
	wire [NPHYS-1:0] a_cl_co_unused;
	/*
	 * A workgroup is at most min(256, 32 x NWARPS) threads, so the linear local
	 * index and an axis size the divider must tell apart need LID_W bits.
	 */
	localparam LID_W = (NWARPS <= 2) ? 6 : (NWARPS <= 4) ? 7 : 8;
	wire [NPHYS*LID_W-1:0] a_cl_s_all;
	reg [LID_W-1:0] a_wg_x_eff_r, a_wg_y_eff_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	reg [7:0] a_wg_y_full_r;
`endif
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			a_wg_x_eff_r <= {LID_W{1'b0}};
			a_wg_y_eff_r <= {LID_W{1'b0}};
`ifndef SYNTH_KINTEX_ULTRASCALE
			a_wg_y_full_r <= 8'd0;
`endif
		end else if (a_pre_en_0) begin
			a_wg_x_eff_r <= (|(q_ext[7:0] >> LID_W))  ? {LID_W{1'b0}} : q_ext[0 +: LID_W];
			a_wg_y_eff_r <= (|(q_ext[15:8] >> LID_W)) ? {LID_W{1'b0}} : q_ext[8 +: LID_W];
`ifndef SYNTH_KINTEX_ULTRASCALE
			a_wg_y_full_r <= q_ext[15:8];
`endif
		end
	end

	/* Distributed storage for combinational REG_IO == 0 mode */
	generate
		if (REG_IO == 0) begin : g_sys_dist
			(* ram_style = "distributed" *) reg [31:0] sys_vtx_mem  [0:(1<<(WARP_W+5))-1];
			(* ram_style = "distributed" *) reg [31:0] sys_inst_mem [0:(1<<(WARP_W+5))-1];
			always @(posedge clk) begin
				if (vl_sys_we && !vl_sys_sel)
					sys_vtx_mem[{vl_sys_warp, vl_sys_lane}] <= vl_sys_data;
				if (vl_sys_we &&  vl_sys_sel)
					sys_inst_mem[{vl_sys_warp, vl_sys_lane}] <= vl_sys_data;
			end
			assign b_sys_vtx  = {DW{1'b0}};
			assign b_sys_inst = {DW{1'b0}};
		end else begin : g_sys_bram
			/* Banked per-lane BRAM with 2-cycle registered read (DO_REG=1) into Stage B */
			localparam integer LW = (NPHYS > 1) ? $clog2(NPHYS) : 1;
			localparam integer SYS_AW = (G > 1) ? (WARP_W + GRP_W) : WARP_W;
			localparam integer SYS_D  = (1 << SYS_AW);
			genvar lsb;
			for (lsb = 0; lsb < NPHYS; lsb = lsb + 1) begin : g_sb
				wire w_hit = (NPHYS > 1) ? (vl_sys_lane[LW-1:0] == lsb[LW-1:0]) : 1'b1;
				wire [SYS_AW-1:0] wa = (G > 1) ? {vl_sys_warp, vl_sys_lane[4:LW]} : vl_sys_warp;
				wire [SYS_AW-1:0] ra = (G > 1) ? {a_q_warp, a_grp} : a_q_warp;
				wire re = (lsb < (NPHYS / 2)) ? a_pre_en_0 : a_pre_en_1;
				(* ram_style = "block" *) reg [31:0] vtx_m  [0:SYS_D-1];
				(* ram_style = "block" *) reg [31:0] inst_m [0:SYS_D-1];
				reg [31:0] vtx_q1, vtx_q2;
				reg [31:0] inst_q1, inst_q2;
				always @(posedge clk) begin
					if (vl_sys_we && !vl_sys_sel && w_hit)
						vtx_m[wa] <= vl_sys_data;
					if (re)
						vtx_q1 <= vtx_m[ra];
					if (a_stgb_ctl)
						vtx_q2 <= vtx_q1;
				end
				always @(posedge clk) begin
					if (vl_sys_we && vl_sys_sel && w_hit)
						inst_m[wa] <= vl_sys_data;
					if (re)
						inst_q1 <= inst_m[ra];
					if (a_stgb_ctl)
						inst_q2 <= inst_q1;
				end
				assign b_sys_vtx[lsb*32 +: 32]  = vtx_q2;
				assign b_sys_inst[lsb*32 +: 32] = inst_q2;
			end
		end
	endgenerate

	/* Stage A linear local index and lid_x/y/z computation for REG_IO != 0 */
	genvar la;
	generate
		for (la = 0; la < NPHYS; la = la + 1) begin : g_acl
			wire [4:0] a_ln = a_grp_base | la[4:0];
			wire [4:0] a_cl_lo;
			wire [8:0] a_cl_s = {a_cl_co_unused[la] ? a_cl_hi1 : a_cl_hi0, a_cl_lo};
			am_add #(.W(5)) u_acl (
				.a(q_info[ATG_WI_LID +: 5]),
				.b(a_ln),
				.ci(1'b0),
				.s(a_cl_lo),
				.co(a_cl_co_unused[la])
			);
			(* shreg_extract = "no" *) reg [8:0] a_cl_l;
			wire a_cl_we_l = (la < (NPHYS / 2)) ? a_pre_en_0 : a_pre_en_1;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p)
					a_cl_l <= 9'd0;
				else if (a_cl_we_l)
					a_cl_l <= a_cl_s;
			end
			assign a_cl_r[la*9 +: 9]     = a_cl_l;
			assign a_cl_s_all[la*LID_W +: LID_W] = a_cl_l[LID_W-1:0];
`ifndef SYNTH_KINTEX_ULTRASCALE
			reg [7:0] a_lidx_l, a_dm_x_hi_l, a_lidy_l, a_lidz_l;
			reg       a_wg_z_zero_l, a_wg_y_zero_l;
			wire [15:0] a_dm_x = divmod8_fn(a_cl_s[7:0], q_ext[7:0]);
			wire [15:0] a_dm_y = a_wg_z_zero_l ? 16'd0 :
				a_wg_y_zero_l ? {8'd0, a_dm_x_hi_l} :
				divmod8_fn(a_dm_x_hi_l, a_wg_y_full_r);
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					a_lidx_l      <= 8'd0;
					a_dm_x_hi_l   <= 8'd0;
					a_lidy_l      <= 8'd0;
					a_lidz_l      <= 8'd0;
					a_wg_z_zero_l <= 1'b0;
					a_wg_y_zero_l <= 1'b0;
				end else begin
					if (a_cl_we_l) begin
						a_wg_z_zero_l <= (q_ext[7:0] == 8'd0);
						a_wg_y_zero_l <= (q_ext[15:8] == 8'd0);
						a_lidx_l      <= (q_ext[7:0] == 8'd0) ? a_cl_s[7:0] : a_dm_x[7:0];
						a_dm_x_hi_l   <= a_dm_x[15:8];
					end
					if ((REG_IO != 0) && a_wait_s1_r) begin
						a_lidy_l <= a_dm_y[7:0];
						a_lidz_l <= a_dm_y[15:8];
					end
				end
			end
			assign a_lidx_r[la*8 +: 8] = a_lidx_l;
			assign a_lidy_r[la*8 +: 8] = a_lidy_l;
			assign a_lidz_r[la*8 +: 8] = a_lidz_l;
`endif
		end
	endgenerate

`ifdef SYNTH_KINTEX_ULTRASCALE
	/*
	 * Shared TDP BRAM ROM (DOA_REG=1) per lane pair for the local-ID divmod,
	 * addressed by {divisor, dividend} of LID_W bits each: 4096x12b up to 64
	 * threads a workgroup.  A divisor of 0 gives quotient 0 and the dividend
	 * as the remainder, which is also the result for one above the dividend
	 * (an axis size that does not fit LID_W bits is given as 0).
	 */
	generate
		if (REG_IO != 0) begin : g_dm_rom_all
			genvar ldp;
			for (ldp = 0; ldp < NPHYS; ldp = ldp + 2) begin : g_dm_pair
				(* rom_style = "block" *) reg [2*LID_W-1:0] dm_rom [0:(1<<(2*LID_W))-1];
				integer dmi, dmd, dmn, dmq, dmr;
				initial begin
					for (dmi = 0; dmi < (1<<(2*LID_W)); dmi = dmi + 1) begin
						dmd = dmi / (1<<LID_W);
						dmn = dmi % (1<<LID_W);
						/* With 6 bits a divisor above 38 is above every dividend that reaches it. */
						if (dmd == 0 || (LID_W == 6 && dmd > 38)) begin
							dm_rom[dmi] = {{LID_W{1'b0}}, dmn[LID_W-1:0]};
						end else if (dmd == 1) begin
							dm_rom[dmi] = {dmn[LID_W-1:0], {LID_W{1'b0}}};
						end else begin
							dmq = dmn / dmd;
							dmr = dmn % dmd;
							dm_rom[dmi] = {dmq[LID_W-1:0], dmr[LID_W-1:0]};
						end
					end
				end
				reg [2*LID_W-1:0] dm_q1_a, dm_q2_a;
				reg [2*LID_W-1:0] dm_q1_b, dm_q2_b;
				reg [LID_W-1:0]   lidx_a_r, lidx_b_r;
				wire [2*LID_W-1:0] dm_addr_a = a_wait_s3_r ? {a_wg_y_eff_r, dm_q2_a[LID_W +: LID_W]} : {a_wg_x_eff_r, a_cl_s_all[ldp*LID_W +: LID_W]};
				wire [2*LID_W-1:0] dm_addr_b = a_wait_s3_r ? {a_wg_y_eff_r, dm_q2_b[LID_W +: LID_W]} : {a_wg_x_eff_r, a_cl_s_all[(ldp + 1)*LID_W +: LID_W]};
				wire dm_re    = a_wait_s1_r || a_wait_s3_r;
				wire dm_regce = a_wait_s2_r || a_wait_s4_r;
				always @(posedge clk) begin
					if (dm_re)
						dm_q1_a <= dm_rom[dm_addr_a];
					if (dm_regce)
						dm_q2_a <= dm_q1_a;
				end
				always @(posedge clk) begin
					if (dm_re)
						dm_q1_b <= dm_rom[dm_addr_b];
					if (dm_regce)
						dm_q2_b <= dm_q1_b;
				end
				always @(posedge clk or posedge rst_p) begin
					if (rst_p) begin
						lidx_a_r <= {LID_W{1'b0}};
						lidx_b_r <= {LID_W{1'b0}};
					end else if (a_wait_s3_r) begin
						lidx_a_r <= dm_q2_a[0 +: LID_W];
						lidx_b_r <= dm_q2_b[0 +: LID_W];
					end
				end
				assign a_lidx_r[ldp*8 +: 8]       = {{(8-LID_W){1'b0}}, lidx_a_r};
				assign a_lidy_r[ldp*8 +: 8]       = {{(8-LID_W){1'b0}}, dm_q2_a[0 +: LID_W]};
				assign a_lidz_r[ldp*8 +: 8]       = {{(8-LID_W){1'b0}}, dm_q2_a[LID_W +: LID_W]};
				assign a_lidx_r[(ldp + 1)*8 +: 8] = {{(8-LID_W){1'b0}}, lidx_b_r};
				assign a_lidy_r[(ldp + 1)*8 +: 8] = {{(8-LID_W){1'b0}}, dm_q2_b[0 +: LID_W]};
				assign a_lidz_r[(ldp + 1)*8 +: 8] = {{(8-LID_W){1'b0}}, dm_q2_b[LID_W +: LID_W]};
			end
		end else begin : g_dm_rom_none
			assign a_lidx_r = {(NPHYS*8){1'b0}};
			assign a_lidy_r = {(NPHYS*8){1'b0}};
			assign a_lidz_r = {(NPHYS*8){1'b0}};
		end
	endgenerate
`endif

	reg [NPHYS-1:0] a_exec_g, a_kill_g, a_cov_g;
	integer agi;
	always @(*) begin
		a_exec_g = {NPHYS{1'b0}};
		a_kill_g = {NPHYS{1'b0}};
		a_cov_g  = {NPHYS{1'b0}};
		for (agi = 0; agi < WG; agi = agi + 1) begin
			a_exec_g = a_exec_g | ({NPHYS{a1_wg_oh[agi]}} & q_exec_all[agi*NPHYS +: NPHYS]);
			a_kill_g = a_kill_g | ({NPHYS{a1_wg_oh[agi]}} & q_killed_all[agi*NPHYS +: NPHYS]);
		end
		for (agi = 0; agi < G; agi = agi + 1) begin
			a_cov_g  = a_cov_g  | ({NPHYS{a_grp_oh_r[agi]}} & q_info[ATG_WI_MASK + agi*NPHYS +: NPHYS]);
		end
	end

	wire [3:0] a_unit = a_uop[ATG_UOP_UNIT +: 4];
	wire [7:0] a_op = a_uop[ATG_UOP_OP +: 8];
	wire [6:0] a_mods = a_uop[ATG_UOP_MOD +: 7];
	wire a_fp_unit = (a_unit == ATG_UNIT_FPU) || (a_unit == ATG_UNIT_XU);
	wire a_pk_unit = (a_unit == ATG_UNIT_PK);
	/* packh takes fp32 sources: no modifier on bit 15 of its operands. */
	wire a_packh = a_op[3:0] == ATG_PK_PACKH[3:0];

	/* Warp-common operand pre-selection (once per SU, broadcast to lanes) */
	wire [31:0] a_uni1_raw = a_u1_cr_r ? cr_data[31:0]  : (a_u1_q_r ? q_exec : a_cval1_r);
	wire [31:0] a_uni2_raw = a_u2_cr_r ? cr_data[63:32] : (a_u2_q_r ? q_exec : a_cval2_r);
	wire [31:0] a_uni3_raw = a_u3_cr_r ? cr_data[95:64] : (a_u3_q_r ? q_exec : a_cval3_r);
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
	wire [5:0] a_kp1_pre = a_pass_r ? a_kp1_1_r : a_kp1_0_r;
	wire [5:0] a_kp2_pre = a_kp2_r;
	wire [5:0] a_kp3_pre = a_pass_r ? a_kp3_1_r : a_kp3_0_r;
	wire [2:0] a_k1_pre  = (a_kp1_pre[5] && q_kind_nz) ? 3'd0 : a_kp1_pre[2:0];
	wire [2:0] a_k2_pre  = (a_kp2_pre[5] && q_kind_nz) ? 3'd0 : a_kp2_pre[2:0];
	wire [2:0] a_k3_pre  = (a_kp3_pre[5] && q_kind_nz) ? 3'd0 : a_kp3_pre[2:0];
	wire [1:0] a_cl_sel1_w = (a_n1 == 7'd109) ? 2'd1 : (a_n1 == 7'd110) ? 2'd2 : (a_n1 == 7'd111) ? 2'd3 : 2'd0;
	wire [1:0] a_cl_sel2_w = (a_n2 == 7'd109) ? 2'd1 : (a_n2 == 7'd110) ? 2'd2 : (a_n2 == 7'd111) ? 2'd3 : 2'd0;
	wire [1:0] a_cl_sel3_w = (a_n3 == 7'd109) ? 2'd1 : (a_n3 == 7'd110) ? 2'd2 : (a_n3 == 7'd111) ? 2'd3 : 2'd0;

	wire [4:0] a1_grp_base = (G > 1) ? {a1_grp, {($clog2(NPHYS)){1'b0}}} : 5'd0;
	wire [2*DW-1:0] a1_step0_rdata = r_data;
	genvar lb;
	generate
		for (lb = 0; lb < NPHYS; lb = lb + 1) begin : g_aearly
			wire [4:0] a_ln = a1_grp_base | lb[4:0];
			wire [2:0] k1_l = a_k1_l_r[lb*3 +: 3];
			wire [2:0] k2_l = a_k2_l_r[lb*3 +: 3];
			wire [2:0] k3_l = a_k3_l_r[lb*3 +: 3];
			wire [8:0] cl_l   = a_cl_r[lb*9 +: 9];
			wire [8:0] lidx_l = {1'b0, a_lidx_r[lb*8 +: 8]};
			wire [8:0] lidy_l = {1'b0, a_lidy_r[lb*8 +: 8]};
			wire [8:0] lidz_l = {1'b0, a_lidz_r[lb*8 +: 8]};

			wire [8:0] a_cl1_l = (a_cl_sel1_r == 2'd1) ? lidx_l :
			                     (a_cl_sel1_r == 2'd2) ? lidy_l :
			                     (a_cl_sel1_r == 2'd3) ? lidz_l : cl_l;
			wire [8:0] a_cl2_l = (a_cl_sel2_r == 2'd1) ? lidx_l :
			                     (a_cl_sel2_r == 2'd2) ? lidy_l :
			                     (a_cl_sel2_r == 2'd3) ? lidz_l : cl_l;
			wire [8:0] a_cl3_l = (a_cl_sel3_r == 2'd1) ? lidx_l :
			                     (a_cl_sel3_r == 2'd2) ? lidy_l :
			                     (a_cl_sel3_r == 2'd3) ? lidz_l : cl_l;

			reg [31:0] op1_raw, op2_raw, op3_raw;
			always @(*) begin
				case (k1_l)
				3'd1:    op1_raw = a1_step0_rdata[lb*32 +: 32];
				3'd2:    op1_raw = 32'd0;
				3'd3:    op1_raw = {27'd0, a_ln};
				3'd4:    op1_raw = {32{a_kill_g[lb]}};
				3'd5:    op1_raw = {23'd0, a_cl1_l};
				default: op1_raw = a_uni1_raw;
				endcase
				case (k2_l)
				3'd1:    op2_raw = a1_step0_rdata[DW + lb*32 +: 32];
				3'd2:    op2_raw = 32'd0;
				3'd3:    op2_raw = {27'd0, a_ln};
				3'd4:    op2_raw = {32{a_kill_g[lb]}};
				3'd5:    op2_raw = {23'd0, a_cl2_l};
				default: op2_raw = a_uni2_raw;
				endcase
				case (k3_l)
				3'd2:    op3_raw = 32'd0;
				3'd3:    op3_raw = {27'd0, a_ln};
				3'd4:    op3_raw = {32{a_kill_g[lb]}};
				3'd5:    op3_raw = {23'd0, a_cl3_l};
				default: op3_raw = a_uni3_raw;
				endcase
			end

			assign a_early_va_comb[lb*32 +: 32] = {
				(op1_raw[31] & ~a1_clr31_1) ^ a1_inv31_1, op1_raw[30:16],
				(op1_raw[15] & ~a1_clr15_1) ^ a1_inv15_1, op1_raw[14:0]
			};
			assign a_early_vb_comb[lb*32 +: 32] = {
				(op2_raw[31] & ~a1_clr31_2) ^ a1_inv31_2, op2_raw[30:16],
				(op2_raw[15] & ~a1_clr15_2) ^ a1_inv15_2, op2_raw[14:0]
			};
			assign a_early_vc_comb[lb*32 +: 32] = {
				(op3_raw[31] & ~a1_clr31_3) ^ a1_inv31_3, op3_raw[30:16],
				(op3_raw[15] & ~a1_clr15_3) ^ a1_inv15_3, op3_raw[14:0]
			};

			reg [31:0] b_va_l, b_vb_l, b_vc_l;
			reg [31:0] hold_r1_l, hold_r2_l;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					b_va_l    <= 32'd0;
					b_vb_l    <= 32'd0;
					b_vc_l    <= 32'd0;
					hold_r1_l <= 32'd0;
					hold_r2_l <= 32'd0;
				end else begin
					if (a_stgb_ctl) begin
						b_va_l <= a_early_va_comb[lb*32 +: 32];
						b_vb_l <= a_early_vb_comb[lb*32 +: 32];
						b_vc_l <= a_early_vc_comb[lb*32 +: 32];
					end
					if (a_hold_en) begin
						hold_r1_l <= r_data[lb*32 +: 32];
						hold_r2_l <= r_data[DW + lb*32 +: 32];
					end
				end
			end
			assign b_early_va[lb*32 +: 32] = b_va_l;
			assign b_early_vb[lb*32 +: 32] = b_vb_l;
			assign b_early_vc[lb*32 +: 32] = b_vc_l;
			assign hold_r1[lb*32 +: 32]    = hold_r1_l;
			assign hold_r2[lb*32 +: 32]    = hold_r2_l;
		end
	endgenerate

	wire [31:0] a_cval1_next = {
		opc_spec_hi_b1(a_n1[4:0], a_warp, q_info, q_info[ATG_WI_FRONT], q_ext[47:32]),
		opc_spec_hi_b0(a_n1[4:0], a_warp, q_info, q_info[ATG_WI_FRONT], q_ext[47:32]),
		opc_spec_lo_b1(a_n1[4:0], a_warp, q_info, q_info[ATG_WI_FRONT], q_ext[31:16]),
		opc_spec_lo_b0(a_n1[4:0], a_warp, q_info, q_info[ATG_WI_FRONT], q_ext[31:16], view_idx)
	};
	wire [31:0] a_cval2_next = {
		opc_spec_hi_b1(a_n2[4:0], a_warp, q_info, q_info[ATG_WI_FRONT], q_ext[47:32]),
		opc_spec_hi_b0(a_n2[4:0], a_warp, q_info, q_info[ATG_WI_FRONT], q_ext[47:32]),
		opc_spec_lo_b1(a_n2[4:0], a_warp, q_info, q_info[ATG_WI_FRONT], q_ext[31:16]),
		opc_spec_lo_b0(a_n2[4:0], a_warp, q_info, q_info[ATG_WI_FRONT], q_ext[31:16], view_idx)
	};
	wire [31:0] a_cval3_next = {
		opc_spec_hi_b1(a_n3[4:0], a_warp, q_info, q_info[ATG_WI_FRONT], q_ext[47:32]),
		opc_spec_hi_b0(a_n3[4:0], a_warp, q_info, q_info[ATG_WI_FRONT], q_ext[47:32]),
		opc_spec_lo_b1(a_n3[4:0], a_warp, q_info, q_info[ATG_WI_FRONT], q_ext[31:16]),
		opc_spec_lo_b0(a_n3[4:0], a_warp, q_info, q_info[ATG_WI_FRONT], q_ext[31:16], view_idx)
	};
	wire [UOP_W-1:0] b_uop_next = (REG_IO != 0) ?
		(a1_uop | ({{(UOP_W-1){1'b0}}, a1_pass} << (ATG_UOP_OP + ATG_TEX_PASS2))) :
		a_uop;

	wire a_use_rf1_w = ((a_k1_r == 3'd1) || a1_rmode_pass) && !a1_needs_step1;
	wire a_use_rf2_w = ((a_k2_r == 3'd1) || a1_rmode_pass || a1_texsz_rmode) && !a1_needs_step1;
	wire a_use_rf3_w = (a_k3_r == 3'd1);
	wire [1:0] a_src1_sel_w = a_use_rf1_w ? 2'd1 :
	                          ((a_k1_r == 3'd5) && (a1_n1 == 7'd120)) ? 2'd2 :
	                          ((a_k1_r == 3'd5) && (a1_n1 == 7'd121)) ? 2'd3 : 2'd0;
	wire [1:0] a_src2_sel_w = a_use_rf2_w ? 2'd1 :
	                          ((a_k2_r == 3'd5) && (a1_n2 == 7'd120)) ? 2'd2 :
	                          ((a_k2_r == 3'd5) && (a1_n2 == 7'd121)) ? 2'd3 : 2'd0;
	wire [1:0] a_src3_sel_w = a_use_rf3_w ? 2'd1 :
	                          ((a_k3_r == 3'd5) && (a1_n3 == 7'd120)) ? 2'd2 :
	                          ((a_k3_r == 3'd5) && (a1_n3 == 7'd121)) ? 2'd3 : 2'd0;

	wire i_is_fp_or_pk = (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_FPU) ||
	                     (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_XU) ||
	                     (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK);
	wire i_is_pk       = (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_PK);
	wire [5:0] i_kp1_0_w = opk_pre_direct(i_uop[ATG_UOP_RS1 +: 7]);
	wire [5:0] i_kp1_1_w = opk_pre_direct(i_uop[ATG_UOP_RS3 +: 7]);
	wire [5:0] i_kp2_w   = opk_pre_direct(i_uop[ATG_UOP_RS2 +: 7]);
	wire [5:0] i_kp3_0_w = i_uop[ATG_UOP_PAIR] ? opk_pre_p1(i_uop[ATG_UOP_RS1 +: 7]) : i_kp1_1_w;
	wire [5:0] i_kp3_1_w = i_uop[ATG_UOP_PAIR] ? opk_pre_p1(i_uop[ATG_UOP_RS3 +: 7]) : i_kp1_1_w;

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			a_pair_r         <= 1'b0;
			a_sd64_op_r      <= 1'b0;
			a_mods_cr_r      <= 6'd0;
			a_clr31_1_cr_r <= 1'b0; a_inv31_1_cr_r <= 1'b0; a_clr15_1_cr_r <= 1'b0; a_inv15_1_cr_r <= 1'b0;
			a_clr31_2_cr_r <= 1'b0; a_inv31_2_cr_r <= 1'b0; a_clr15_2_cr_r <= 1'b0; a_inv15_2_cr_r <= 1'b0;
			a_clr31_3_cr_r <= 1'b0; a_inv31_3_cr_r <= 1'b0; a_clr15_3_cr_r <= 1'b0; a_inv15_3_cr_r <= 1'b0;
			a_kp1_0_r <= 6'd0; a_kp1_1_r <= 6'd0; a_kp2_r <= 6'd0; a_kp3_0_r <= 6'd0; a_kp3_1_r <= 6'd0;
			a_cval1_r <= 32'd0;
			a_cval2_r <= 32'd0;
			a_cval3_r <= 32'd0;
			b_rdy_oh_r <= 13'd0;
			b_valid_last_r <= 1'b0;
			a_act <= 1'b0;
			b_valid <= 1'b0;
			b_unit_r <= 4'd0;
			a_warp <= {WARP_W{1'b0}};
			a_rf_warp_r <= {WARP_W{1'b0}};
			a_pc <= 16'd0;
			a_uop <= {UOP_W{1'b0}};
			a_sbe <= {(SBE_W+1){1'b0}};
			a_grp <= {GRP_W{1'b0}};
			a_grp_oh_r <= {{(G-1){1'b0}}, 1'b1};
			a_rf_grp_r <= {GRP_W{1'b0}};
			a_step <= 1'b0;
			a_rmode_pass_r <= 1'b0;
			a_pass_r <= 1'b0;
			a1_v <= 1'b0;
			a1_lid_pend <= 1'b0;
			a1_warp <= {WARP_W{1'b0}};
			a1_pc <= 16'd0;
			a1_uop <= {UOP_W{1'b0}};
			a1_sbe <= {(SBE_W+1){1'b0}};
			a1_grp <= {GRP_W{1'b0}};
			a1_grp_oh <= {{(G-1){1'b0}}, 1'b1};
			a1_wg_oh <= {{(WG-1){1'b0}}, 1'b1};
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
			a1_clr31_1 <= 1'b0; a1_inv31_1 <= 1'b0; a1_clr15_1 <= 1'b0; a1_inv15_1 <= 1'b0;
			a1_clr31_2 <= 1'b0; a1_inv31_2 <= 1'b0; a1_clr15_2 <= 1'b0; a1_inv15_2 <= 1'b0;
			a1_clr31_3 <= 1'b0; a1_inv31_3 <= 1'b0; a1_clr15_3 <= 1'b0; a1_inv15_3 <= 1'b0;
			a1_n1 <= 7'd0; a1_n2 <= 7'd0; a1_n3 <= 7'd0;
			a_last_grp_r <= GRP_MAX;
			a_is_last_r <= (GRP_MAX == {GRP_W{1'b0}});
			a_act_pre_r <= 4'd0;
			a_lid_pend_pre_r <= 4'd0;
			a_lid_cnt_r <= 3'd0;
			a_wait_s1_r <= 1'b0;
			a_wait_s2_r <= 1'b0;
			a_wait_s3_r <= 1'b0;
			a_wait_s4_r <= 1'b0;
			a_act_ren_r <= 4'd0;
			a_lid_pend_ren_r <= 4'd0;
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
			a_k1_l_r <= {(NPHYS*3){1'b0}};
			a_k2_l_r <= {(NPHYS*3){1'b0}};
			a_k3_l_r <= {(NPHYS*3){1'b0}};
			a_u1_cr_r <= 1'b0; a_u1_q_r <= 1'b0;
			a_u2_cr_r <= 1'b0; a_u2_q_r <= 1'b0;
			a_u3_cr_r <= 1'b0; a_u3_q_r <= 1'b0;
			a_cl_sel1_r <= 2'd0; a_cl_sel2_r <= 2'd0; a_cl_sel3_r <= 2'd0;
			a_cov_g_r <= {NPHYS{1'b0}};
			a_info_r <= 32'd0;
			b_src1_sel_rep <= {(NPHYS*4){1'b0}};
			b_src2_sel_rep <= {(NPHYS*4){1'b0}};
			b_src3_sel_rep <= {(NPHYS*4){1'b0}};
			b_clr31_1 <= 1'b0; b_inv31_1 <= 1'b0; b_clr15_1 <= 1'b0; b_inv15_1 <= 1'b0;
			b_clr31_2 <= 1'b0; b_inv31_2 <= 1'b0; b_clr15_2 <= 1'b0; b_inv15_2 <= 1'b0;
			b_clr31_3 <= 1'b0; b_inv31_3 <= 1'b0; b_clr15_3 <= 1'b0; b_inv15_3 <= 1'b0;
			b_mask_r <= {(2*NPHYS){1'b0}};
			b_info_r <= 32'd0;
		end else if (sess_abort) begin
			a_act <= 1'b0;
			a_act_pre_r <= 4'd0;
			a_act_ren_r <= 4'd0;
			a1_v <= 1'b0;
			a1_lid_pend <= 1'b0;
			a1_wg_oh <= {{(WG-1){1'b0}}, 1'b1};
			a_lid_pend_pre_r <= 4'd0;
			a_lid_pend_ren_r <= 4'd0;
			a_lid_cnt_r <= 3'd0;
			a_wait_s1_r <= 1'b0;
			a_wait_s2_r <= 1'b0;
			a_wait_s3_r <= 1'b0;
			a_wait_s4_r <= 1'b0;
			a_step <= 1'b0;
			a_rmode_pass_r <= 1'b0;
			a_pass_r <= 1'b0;
			a_grp <= {GRP_W{1'b0}};
			a_rf_grp_r <= {GRP_W{1'b0}};
			a_grp_oh_r <= {{(G-1){1'b0}}, 1'b1};
			a_last_grp_r <= GRP_MAX;
			a_is_last_r <= (GRP_MAX == {GRP_W{1'b0}});
			b_valid <= 1'b0;
			b_rdy_oh_r <= 13'd0;
			b_valid_last_r <= 1'b0;
			b_last <= 1'b0;
			b_hit_rf_1 <= 1'b0;
			b_hit_rf_2 <= 1'b0;
			b_hit_rf_3 <= 1'b0;
			b_hit_alu_ex4_1 <= 1'b0;
			b_hit_alu_ex4_2 <= 1'b0;
			b_hit_alu_ex4_3 <= 1'b0;
			b_hit_alu_ex5_1 <= 1'b0;
			b_hit_alu_ex5_2 <= 1'b0;
			b_hit_alu_ex5_3 <= 1'b0;
		end else begin
			if (a_pre_en_0) begin
				a_cval1_r <= a_cval1_next;
				a_cval2_r <= a_cval2_next;
			end
			if (a_pre_en_1) begin
				a_cval3_r <= a_cval3_next;
				a_cov_g_r <= a_cov_g;
				a_info_r  <= {13'd0, q_info[ATG_WI_FRONT], q_info[ATG_WI_KIND +: 2], q_info[ATG_WI_SEQ +: 16]};
			end
			if (a_pre_en_2) begin
				a_k1_r      <= a_k1_pre;
				a_k2_r      <= a_k2_pre;
				a_k3_r      <= a_k3_pre;
				a_k1_l_r    <= {NPHYS{a_k1_pre}};
				a_k2_l_r    <= {NPHYS{a_k2_pre}};
				a_k3_l_r    <= {NPHYS{a_k3_pre}};
				a_u1_cr_r   <= a_kp1_pre[3];
				a_u1_q_r    <= a_kp1_pre[4];
				a_u2_cr_r   <= a_kp2_pre[3];
				a_u2_q_r    <= a_kp2_pre[4];
				a_u3_cr_r   <= a_kp3_pre[3];
				a_u3_q_r    <= a_kp3_pre[4];
				a_cl_sel1_r <= a_cl_sel1_w;
				a_cl_sel2_r <= a_cl_sel2_w;
				a_cl_sel3_r <= a_cl_sel3_w;
			end

			if (REG_IO != 0) begin
				if (a_stgb_ctl) begin
					b_rdy_oh_r <= {
						(a1_unit == 4'd13),
						(a1_last && (a1_unit == ATG_UNIT_LANE) && (a1_op == ATG_LANE_SHFL || a1_op == ATG_LANE_VOTE || a1_op == ATG_LANE_BALLOT)),
						(a1_unit == 4'd11),
						(a1_unit == 4'd10),
						(a1_unit == 4'd9),
						(a1_unit == 4'd8),
						(a1_unit == 4'd7),
						(a1_unit == 4'd6),
						(a1_unit == 4'd5),
						(a1_unit == 4'd4),
						(a1_unit == 4'd3),
						(a1_unit == 4'd2),
						(a1_unit == 4'd1)
					};
					b_valid_last_r <= a1_last;
				end else if (b_adv_fast_b) begin
					b_rdy_oh_r <= 13'd0;
					b_valid_last_r <= 1'b0;
				end
			end

			if (a_load_we) begin
				a_last_grp_r <= i_last_grp;
				a_is_last_r  <= (i_last_grp == {GRP_W{1'b0}});
			end else if (a_adv && !(a_needs_step1 && !a_step) && !(a_wide && !a_pass_r) && !(a_extra_pass && !a_rmode_pass_r)) begin
				a_is_last_r  <= (a_grp_next == a_last_grp_r);
			end
			if (REG_IO == 0 && b_adv && a_adv && a_step_done) begin
				b_q_info <= q_info;
				b_q_ext  <= q_ext;
			end
			if (a_stgb_ctl) begin
				b_pc      <= (REG_IO != 0) ? a1_pc : a_pc;
				b_uop     <= b_uop_next;
				b_uop_pt  <= b_uop_next;
				b_uop_fp  <= b_uop_next;
				b_uop_ln  <= b_uop_next;
				b_uop_lds <= b_uop_next;
				b_warp    <= (REG_IO != 0) ? a1_warp : a_warp;
				b_grp     <= (REG_IO != 0) ? a1_grp : a_grp;
				b_unit_r  <= (REG_IO != 0) ? a1_unit : a_unit;
				b_sbe     <= (REG_IO != 0) ? a1_sbe : a_sbe;
				b_pass    <= (REG_IO != 0) ? a1_pass : a_pass_r;
				b_last    <= (REG_IO != 0) ? a1_last : a_last;
				b_step1   <= (REG_IO != 0) ? a1_needs_step1 : a_needs_step1;
				b_src1_sel_rep <= {(NPHYS*2){a_src1_sel_w}};
				b_src2_sel_rep <= {(NPHYS*2){a_src2_sel_w}};
				b_src3_sel_rep <= {(NPHYS*2){a_src3_sel_w}};
				b_n1      <= (REG_IO != 0) ? a1_n1 : a_n1;
				b_n2      <= (REG_IO != 0) ? a1_n2 : a_n2;
				b_n3      <= (REG_IO != 0) ? a1_n3 : a_n3;
				b_is_gpr1 <= (REG_IO != 0) ? ((a1_n1 < 7'd63) && !a1_rmode_pass) : ((a_n1 < 7'd63) && !a_rmode_pass_r);
				b_is_gpr2 <= (REG_IO != 0) ? ((a1_n2 < 7'd63) && !a1_rmode_pass && !a1_texsz_rmode) : ((a_n2 < 7'd63) && !a_rmode_pass_r && !a_texsz_rmode);
				b_is_gpr3 <= (REG_IO != 0) ? (a1_n3 < 7'd63) : (a_n3 < 7'd63);
				b_mask_r[NPHYS-1:0]         <= a_exec_g;
				b_mask_r[2*NPHYS-1:NPHYS]   <= a_exec_g & a_cov_g_r & ~a_kill_g;
				b_clr31_1 <= (a1_fp_unit || a1_pk_unit) && a1_mods_cr[1];
				b_inv31_1 <= (a1_fp_unit || a1_pk_unit) && a1_mods_cr[0];
				b_clr15_1 <= a1_clr15_1;
				b_inv15_1 <= a1_inv15_1;
				b_clr31_2 <= (a1_fp_unit || a1_pk_unit) && a1_mods_cr[3];
				b_inv31_2 <= (a1_fp_unit || a1_pk_unit) && a1_mods_cr[2];
				b_clr15_2 <= a1_clr15_2;
				b_inv15_2 <= a1_inv15_2;
				b_clr31_3 <= (a1_fp_unit || a1_pk_unit) && a1_mods_cr[5];
				b_inv31_3 <= (a1_fp_unit || a1_pk_unit) && a1_mods_cr[4];
				b_clr15_3 <= a1_clr15_3;
				b_inv15_3 <= a1_inv15_3;
				b_info_r  <= a_info_r;
			end
			if (b_adv) begin
				if (REG_IO != 0) begin
					b_valid <= a1_v && a1_step_done;
					b_hit_rf_1 <= 1'b0;
					b_hit_rf_2 <= 1'b0;
					b_hit_rf_3 <= 1'b0;
					b_hit_alu_ex4_1 <= 1'b0;
					b_hit_alu_ex4_2 <= 1'b0;
					b_hit_alu_ex4_3 <= 1'b0;
					b_hit_alu_ex5_1 <= 1'b0;
					b_hit_alu_ex5_2 <= 1'b0;
					b_hit_alu_ex5_3 <= 1'b0;
				end else if (a_adv) begin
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
				b_hit_alu_ex4_1 <= 1'b0;
				b_hit_alu_ex4_2 <= 1'b0;
				b_hit_alu_ex4_3 <= 1'b0;
				b_hit_alu_ex5_1 <= 1'b0;
				b_hit_alu_ex5_2 <= 1'b0;
				b_hit_alu_ex5_3 <= 1'b0;
			end
			if (REG_IO != 0) begin
				if (a0_fire) begin
					a1_warp        <= a_warp;
					a1_pc          <= a_pc;
					a1_uop         <= a_uop;
					a1_sbe         <= a_sbe;
					a1_grp         <= a_grp;
					a1_grp_oh      <= a_grp_oh_r;
					begin : g_a1_wg_oh_upd
						integer awi, agj;
						for (awi = 0; awi < NWARPS; awi = awi + 1)
							for (agj = 0; agj < G; agj = agj + 1)
								a1_wg_oh[awi*G + agj] <= (a_warp == awi[WARP_W-1:0]) && a_grp_oh_r[agj];
					end
					a1_step        <= a_step;
					a1_step_done   <= a_step_done;
					a1_needs_step1 <= a_needs_step1;
					a1_pass        <= a_pass_r;
					a1_rmode_pass  <= a_rmode_pass_r;
					a1_texsz_rmode <= a_texsz_rmode;
					a1_last        <= a_last;
					a1_unit        <= a_unit;
					a1_op          <= a_op;
					a1_fp_unit     <= a_fp_unit;
					a1_pk_unit     <= a_pk_unit;
					a1_mods_cr     <= a_mods_cr_r;
					a1_clr31_1 <= a_clr31_1_cr_r; a1_inv31_1 <= a_inv31_1_cr_r;
					a1_clr15_1 <= a_clr15_1_cr_r && !a_packh; a1_inv15_1 <= a_inv15_1_cr_r && !a_packh;
					a1_clr31_2 <= a_clr31_2_cr_r; a1_inv31_2 <= a_inv31_2_cr_r;
					a1_clr15_2 <= a_clr15_2_cr_r && !a_packh; a1_inv15_2 <= a_inv15_2_cr_r && !a_packh;
					a1_clr31_3 <= a_clr31_3_cr_r; a1_inv31_3 <= a_inv31_3_cr_r;
					a1_clr15_3 <= a_clr15_3_cr_r && !a_packh; a1_inv15_3 <= a_inv15_3_cr_r && !a_packh;
					a1_n1          <= a_n1;
					a1_n2          <= a_n2;
					a1_n3          <= a_n3;
				end
`ifdef SYNTH_KINTEX_ULTRASCALE
				if (a0_fire) begin
					if (a_uses_lid_w && a_step_done) begin
						a_lid_cnt_r      <= 3'd4;
						a_wait_s1_r      <= 1'b1;
						a1_v             <= 1'b0;
						a1_lid_pend      <= 1'b1;
						a_lid_pend_pre_r <= 4'hF;
						a_lid_pend_ren_r <= 4'hF;
					end else begin
						a_lid_cnt_r <= 3'd0;
						a1_v        <= 1'b1;
					end
				end else if (a_lid_cnt_r == 3'd4) begin
					a_lid_cnt_r <= 3'd3;
					a_wait_s1_r <= 1'b0;
					a_wait_s2_r <= 1'b1;
				end else if (a_lid_cnt_r == 3'd3) begin
					a_lid_cnt_r <= 3'd2;
					a_wait_s2_r <= 1'b0;
					a_wait_s3_r <= 1'b1;
				end else if (a_lid_cnt_r == 3'd2) begin
					a_lid_cnt_r <= 3'd1;
					a_wait_s3_r <= 1'b0;
					a_wait_s4_r <= 1'b1;
				end else if (a_lid_cnt_r == 3'd1) begin
					a_lid_cnt_r      <= 3'd0;
					a_wait_s4_r      <= 1'b0;
					a1_v             <= 1'b1;
					a1_lid_pend      <= 1'b0;
					a_lid_pend_pre_r <= 4'd0;
					a_lid_pend_ren_r <= 4'd0;
				end else if (b_adv_fast_b) begin
					a1_v <= 1'b0;
				end
`else
				if (a0_fire) begin
					if (a_uses_lid_w && a_step_done) begin
						a_wait_s1_r      <= 1'b1;
						a1_v             <= 1'b0;
						a1_lid_pend      <= 1'b1;
						a_lid_pend_pre_r <= 4'hF;
						a_lid_pend_ren_r <= 4'hF;
					end else begin
						a1_v <= 1'b1;
					end
				end else if (a_wait_s1_r) begin
					a_wait_s1_r      <= 1'b0;
					a1_v             <= 1'b1;
					a1_lid_pend      <= 1'b0;
					a_lid_pend_pre_r <= 4'd0;
					a_lid_pend_ren_r <= 4'd0;
				end else if (b_adv_fast_b) begin
					a1_v <= 1'b0;
				end
`endif
			end
			if (a_load_we) begin
				a_pc        <= i_pc;
				a_uop       <= i_uop;
				a_sbe       <= i_sbe;
				a_pair_r    <= i_uop[ATG_UOP_PAIR];
				a_sd64_op_r <= (i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_LSU) && (i_uop[ATG_UOP_OP +: 8] == ATG_LSU_SD64);
				a_mods_cr_r <= i_uop[ATG_UOP_MOD +: 6];
				a_clr31_1_cr_r <= i_is_fp_or_pk && i_uop[ATG_UOP_MOD + 1];
				a_inv31_1_cr_r <= i_is_fp_or_pk && i_uop[ATG_UOP_MOD + 0];
				a_clr15_1_cr_r <= i_is_pk       && i_uop[ATG_UOP_MOD + 1];
				a_inv15_1_cr_r <= i_is_pk       && i_uop[ATG_UOP_MOD + 0];
				a_clr31_2_cr_r <= i_is_fp_or_pk && i_uop[ATG_UOP_MOD + 3];
				a_inv31_2_cr_r <= i_is_fp_or_pk && i_uop[ATG_UOP_MOD + 2];
				a_clr15_2_cr_r <= i_is_pk       && i_uop[ATG_UOP_MOD + 3];
				a_inv15_2_cr_r <= i_is_pk       && i_uop[ATG_UOP_MOD + 2];
				a_clr31_3_cr_r <= i_is_fp_or_pk && i_uop[ATG_UOP_MOD + 5];
				a_inv31_3_cr_r <= i_is_fp_or_pk && i_uop[ATG_UOP_MOD + 4];
				a_clr15_3_cr_r <= i_is_pk       && i_uop[ATG_UOP_MOD + 5];
				a_inv15_3_cr_r <= i_is_pk       && i_uop[ATG_UOP_MOD + 4];
				a_act          <= i_valid;
				a_act_pre_r    <= {4{i_valid}};
				a_act_ren_r    <= {4{i_valid}};
				a_warp         <= i_warp;
				a_q_warp_rep_r <= {4{i_warp}};
				a_rf_warp_r    <= i_warp;
				a_rf_r1_r      <= i_uop[ATG_UOP_RS1 +: 6];
				a_rf_r2_r      <= ((i_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_TEX) && i_uop[ATG_UOP_SUB + 4] && (i_uop[ATG_UOP_OP +: 2] == 2'd3)) ?
				                  {i_uop[ATG_UOP_TEX_HI +: 2], i_uop[ATG_UOP_SUB +: 4]} :
				                  i_uop[ATG_UOP_RS2 +: 6];
				a_rs1_p1_r     <= i_rs1_p1;
				a_rs3_p1_r     <= i_rs3_p1;
				a_cr_r3_r      <= i_uop[ATG_UOP_PAIR] ? i_rs1_p1[4:0] : i_uop[ATG_UOP_RS3 +: 5];
				a_kp1_0_r      <= i_kp1_0_w;
				a_kp1_1_r      <= i_kp1_1_w;
				a_kp2_r        <= i_kp2_w;
				a_kp3_0_r      <= i_kp3_0_w;
				a_kp3_1_r      <= i_kp3_1_w;
			end

			if (a_adv) begin
				if (a_needs_step1 && !a_step) begin
					a_step    <= 1'b1;
					a_rf_r1_r <= a_n3_rf;
					a_rf_r2_r <= 6'd0;
				end else begin
					a_step <= 1'b0;
					if (a_wide && !a_pass_r) begin
						a_pass_r  <= 1'b1;
						a_rf_r1_r <= a_uop[ATG_UOP_RS3 +: 6];
						a_rf_r2_r <= a_uop[ATG_UOP_RS2 +: 6];
						a_cr_r3_r <= a_pair_r ? a_rs3_p1_r[4:0] : a_uop[ATG_UOP_RS3 +: 5];
					end else if (a_extra_pass && !a_rmode_pass_r) begin
						a_rmode_pass_r <= 1'b1;
						a_pass_r       <= 1'b0;
						a_rf_r1_r      <= a_sd64_a64 ? a_rs2_p1[5:0] : {a_uop[ATG_UOP_TEX_HI +: 2], a_uop[ATG_UOP_SUB +: 4]};
						a_rf_r2_r      <= a_sd64_a64 ? 6'd0 : a_uop[ATG_UOP_SAMP_SLOT +: 6];
						if (!a_last)
							a_cr_r3_r <= a_pair_r ? a_rs1_p1_r[4:0] : a_uop[ATG_UOP_RS3 +: 5];
					end else begin
						a_rmode_pass_r <= 1'b0;
						a_pass_r       <= 1'b0;
						if (a_last) begin
							a_grp      <= {GRP_W{1'b0}};
							a_rf_grp_r <= {GRP_W{1'b0}};
							a_grp_oh_r <= {{(G-1){1'b0}}, 1'b1};
						end else begin
							a_grp      <= a_grp_next;
							a_rf_grp_r <= a_grp_next;
							a_grp_oh_r <= a_grp_oh_next;
							a_rf_r1_r  <= a_uop[ATG_UOP_RS1 +: 6];
							a_rf_r2_r  <= a_texsz_rmode ? {a_uop[ATG_UOP_TEX_HI +: 2], a_uop[ATG_UOP_SUB +: 4]} :
							              a_uop[ATG_UOP_RS2 +: 6];
							a_cr_r3_r  <= a_pair_r ? a_rs1_p1_r[4:0] : a_uop[ATG_UOP_RS3 +: 5];
						end
					end
				end
			end
		end
	end

	/* Stage B: operand selection. */
	wire [6:0] mods = b_uop[ATG_UOP_MOD +: 7];
	wire fp_unit = b_unit == ATG_UNIT_FPU || b_unit == ATG_UNIT_XU;
	wire pk_unit = b_unit == ATG_UNIT_PK;
	/* packh takes fp32 sources: its modifiers act on bit 31 only. */
	wire b_packh = pk_unit && (b_uop[ATG_UOP_OP +: 4] == ATG_PK_PACKH[3:0]);
	wire fm_fp = fp_unit || b_packh;
	wire fm_pk = pk_unit && !b_packh;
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
			5'd17: full = (qi[ATG_WI_KIND +: 2] == 2'd1) ? prim_id_lo : 16'd0;
			5'd18: full = {16{qf_lo}};
			5'd19: full = qi[ATG_WI_NWGX +: 16];
			5'd20: full = qi[ATG_WI_NWGX + 16 +: 16];
			5'd21: full = qi[ATG_WI_NWGX + 32 +: 16];
			5'd22: full = 16'h3C00;
			5'd23: full = qi[ATG_WI_MASK +: 16];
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
			5'd17: full = (qi[ATG_WI_KIND +: 2] == 2'd1) ? prim_id_lo : 16'd0;
			5'd18: full = {16{qf_lo}};
			5'd19: full = qi[ATG_WI_NWGX +: 16];
			5'd20: full = qi[ATG_WI_NWGX + 16 +: 16];
			5'd21: full = qi[ATG_WI_NWGX + 32 +: 16];
			5'd22: full = 16'h3C00;
			5'd23: full = qi[ATG_WI_MASK +: 16];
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
		if (REG_IO == 0) begin : g_lane_comb
			for (l = 0; l < NPHYS; l = l + 1) begin : g_lane
				wire [4:0] ln = grp_base[4:0] | l[4:0];
				wire [8:0] cl_s;
				am_add #(.W(9)) u_cl (.a({1'b0, b_q_info[ATG_WI_LID +: 8]}), .b({4'd0, ln}), .ci(1'b0),
					.s(cl_s), .co(cl_co_unused[l]));
				wire [31:0] cl = {23'd0, cl_s};
				wire [15:0] dm_x = divmod8_fn(cl_s[7:0], b_q_ext[7:0]);
				wire [15:0] dm_y = (b_q_ext[7:0] == 8'd0) ? 16'd0 : (b_q_ext[15:8] == 8'd0) ? {8'd0, dm_x[15:8]} : divmod8_fn(dm_x[15:8], b_q_ext[15:8]);
				wire is_vs_b = (b_q_info[ATG_WI_KIND +: 2] == 2'd0);
				wire [31:0] cl_1 = ((b_n1 == 7'd109) && (b_q_ext[7:0] != 8'd0)) ? {24'd0, dm_x[7:0]} : (b_n1 == 7'd110) ? {24'd0, dm_y[7:0]} : (b_n1 == 7'd111) ? {24'd0, dm_y[15:8]} : (b_n1 == 7'd120 && is_vs_b) ? g_sys_dist.sys_vtx_mem[{b_warp, ln}] : (b_n1 == 7'd121 && is_vs_b) ? g_sys_dist.sys_inst_mem[{b_warp, ln}] : cl;
				wire [31:0] cl_2 = ((b_n2 == 7'd109) && (b_q_ext[7:0] != 8'd0)) ? {24'd0, dm_x[7:0]} : (b_n2 == 7'd110) ? {24'd0, dm_y[7:0]} : (b_n2 == 7'd111) ? {24'd0, dm_y[15:8]} : (b_n2 == 7'd120 && is_vs_b) ? g_sys_dist.sys_vtx_mem[{b_warp, ln}] : (b_n2 == 7'd121 && is_vs_b) ? g_sys_dist.sys_inst_mem[{b_warp, ln}] : cl;
				wire [31:0] cl_3 = ((b_n3 == 7'd109) && (b_q_ext[7:0] != 8'd0)) ? {24'd0, dm_x[7:0]} : (b_n3 == 7'd110) ? {24'd0, dm_y[7:0]} : (b_n3 == 7'd111) ? {24'd0, dm_y[15:8]} : (b_n3 == 7'd120 && is_vs_b) ? g_sys_dist.sys_vtx_mem[{b_warp, ln}] : (b_n3 == 7'd121 && is_vs_b) ? g_sys_dist.sys_inst_mem[{b_warp, ln}] : cl;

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
				wire [31:0] early_va1 = fmod(early_op1, mods[0], mods[1], fm_fp, fm_pk);
				wire [31:0] rf_va1_0 = fmod(r_data[l*32 +: 32], mods[0], mods[1], fm_fp, fm_pk);
				assign va[l*32 +: 32] = use_rf1 ? rf_va1_0 : early_va1;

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
				wire [31:0] early_vb2 = fmod(early_op2, mods[2], mods[3], fm_fp, fm_pk);
				wire [31:0] rf_vb2_0 = fmod(r_data[DW + l*32 +: 32], mods[2], mods[3], fm_fp, fm_pk);
				assign vb[l*32 +: 32] = use_rf2 ? rf_vb2_0 : early_vb2;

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
				wire [31:0] early_vc3 = fmod(early_op3, mods[4], mods[5], fm_fp, fm_pk);
				wire [31:0] rf_vc3_0 = fmod(r_data[0 + l*32 +: 32], mods[4], mods[5], fm_fp, fm_pk);
				assign vc[l*32 +: 32] = use_rf3 ? rf_vc3_0 : early_vc3;
			end
		end else begin : g_lane_reg
			assign cl_co_unused = {NPHYS{1'b0}};
			wire [2*DW-1:0] b_rf_data = r_data;
			for (l = 0; l < NPHYS; l = l + 1) begin : g_lane
				wire [1:0] s1_lo = b_src1_sel_rep[(2*l + 0)*2 +: 2];
				wire [1:0] s1_hi = b_src1_sel_rep[(2*l + 1)*2 +: 2];
				wire [1:0] s2_lo = b_src2_sel_rep[(2*l + 0)*2 +: 2];
				wire [1:0] s2_hi = b_src2_sel_rep[(2*l + 1)*2 +: 2];
				wire [1:0] s3_lo = b_src3_sel_rep[(2*l + 0)*2 +: 2];
				wire [1:0] s3_hi = b_src3_sel_rep[(2*l + 1)*2 +: 2];

				wire [15:0] rs1_lo = (s1_lo == 2'd1) ? b_rf_data[l*32 +: 16] :
				                     (s1_lo == 2'd2) ? b_sys_vtx[l*32 +: 16] :
				                                       b_sys_inst[l*32 +: 16];
				wire [15:0] rs1_hi = (s1_hi == 2'd1) ? b_rf_data[l*32 + 16 +: 16] :
				                     (s1_hi == 2'd2) ? b_sys_vtx[l*32 + 16 +: 16] :
				                                       b_sys_inst[l*32 + 16 +: 16];
				wire [15:0] rs2_lo = (s2_lo == 2'd1) ? b_rf_data[DW + l*32 +: 16] :
				                     (s2_lo == 2'd2) ? b_sys_vtx[l*32 +: 16] :
				                                       b_sys_inst[l*32 +: 16];
				wire [15:0] rs2_hi = (s2_hi == 2'd1) ? b_rf_data[DW + l*32 + 16 +: 16] :
				                     (s2_hi == 2'd2) ? b_sys_vtx[l*32 + 16 +: 16] :
				                                       b_sys_inst[l*32 + 16 +: 16];
				wire [15:0] rs3_lo = (s3_lo == 2'd1) ? b_rf_data[l*32 +: 16] :
				                     (s3_lo == 2'd2) ? b_sys_vtx[l*32 +: 16] :
				                                       b_sys_inst[l*32 +: 16];
				wire [15:0] rs3_hi = (s3_hi == 2'd1) ? b_rf_data[l*32 + 16 +: 16] :
				                     (s3_hi == 2'd2) ? b_sys_vtx[l*32 + 16 +: 16] :
				                                       b_sys_inst[l*32 + 16 +: 16];

				assign va[l*32 +: 16]      = (s1_lo == 2'd0) ? b_early_va[l*32 +: 16]      : {(rs1_lo[15] & ~b_clr15_1) ^ b_inv15_1, rs1_lo[14:0]};
				assign va[l*32 + 16 +: 16] = (s1_hi == 2'd0) ? b_early_va[l*32 + 16 +: 16] : {(rs1_hi[15] & ~b_clr31_1) ^ b_inv31_1, rs1_hi[14:0]};
				assign vb[l*32 +: 16]      = (s2_lo == 2'd0) ? b_early_vb[l*32 +: 16]      : {(rs2_lo[15] & ~b_clr15_2) ^ b_inv15_2, rs2_lo[14:0]};
				assign vb[l*32 + 16 +: 16] = (s2_hi == 2'd0) ? b_early_vb[l*32 + 16 +: 16] : {(rs2_hi[15] & ~b_clr31_2) ^ b_inv31_2, rs2_hi[14:0]};
				assign vc[l*32 +: 16]      = (s3_lo == 2'd0) ? b_early_vc[l*32 +: 16]      : {(rs3_lo[15] & ~b_clr15_3) ^ b_inv15_3, rs3_lo[14:0]};
				assign vc[l*32 + 16 +: 16] = (s3_hi == 2'd0) ? b_early_vc[l*32 + 16 +: 16] : {(rs3_hi[15] & ~b_clr31_3) ^ b_inv31_3, rs3_hi[14:0]};
			end
		end
	endgenerate

	assign x_valid = !sess_abort && b_valid;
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
	wire unused_ok = &{1'b0, view_idx, a_n1, a_n2[6], a_n3[6], a_rf_r1, a_rf_r2, a1_v, a1_lid_pend, a1_step, mods[6], q_killed, a1_grp_oh, exec_g, kill_g, cov_g, grp_base, b_q_info, b_q_ext, unused_fwd_ex4, cl_co_unused, a_cl_hi_co_unused, unit_ready, ir1_co_unused, ir2_co_unused, ir3_co_unused, ag_co_unused, a_act_pre_r[3], a_lid_pend_pre_r[3], a_pre_en_3, a_cl_s_all, a_wg_x_eff_r, a_wg_y_eff_r, b_sys_vtx, b_sys_inst, b_src1_sel_rep, b_src2_sel_rep, b_src3_sel_rep, exec_last_grp, exec_pend, i_no_skip_uop, i_exec_dirty, i_exec_last_grp, i_exec_pend, com1, com2, com3, k1, k2, k3, hit_alu_ex4_1, hit_alu_ex4_2, hit_alu_ex4_3, hit_alu_ex5_1, hit_alu_ex5_2, hit_alu_ex5_3, hit_fpu_ex5_1, hit_fpu_ex5_2, hit_fpu_ex5_3, hit_wb_1, hit_wb_2, hit_wb_3, hit_rf_1, hit_rf_2, hit_rf_3, fwd_rf_data, fwd_rf_lanes, b_step1, b_pass, b_n1, b_n2, b_n3, b_is_gpr1, b_is_gpr2, b_is_gpr3, hold_r1, hold_r2};
endmodule

`default_nettype wire
