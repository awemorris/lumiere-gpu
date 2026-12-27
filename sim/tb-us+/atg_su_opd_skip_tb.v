/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_opd_skip_tb: unit testbench for atg_su_opd empty-group skip
 * (SKIP_EMPTY=1, REG_IO=1, NPHYS=4 -> G=8, NWARPS=4) paired with the real
 * atg_su_exec (3-edge EXEC update + 1-edge registered exec_last_grp and
 * 3-stage exec_pend).  Also checks SKIP_EMPTY=0 on a second instance.
 *
 * Cases:
 *   basic_skip        beat-by-beat x_grp, x_last, x_mask across EXEC masks
 *                     (incl. all-zero -> 1 beat grp 0, partial cov/kill)
 *   guards            EXEC, subgroup (shfl/vote/ballot vs qd), mesh exp vs
 *                     normal exp, RQ / RQS / RQD
 *   lid_special       special operands 109..111 (lidx/lidy/lidz)
 *   sd64              sd64_s0 (PAIR=0) and sd64_a64 (PAIR=1)
 *   tex_rmode         tex R-mode (normal, wide, texsz)
 *   unit_ready_stall  unit_ready=0 on the first Stage A pre cycle
 *   exec_hazard_gaps  exec.set x_last -> same-warp load gap -1..5 cycles
 *                     (verifies no active group above last emitted x_grp)
 *   interleaved_warps other-warp instructions interleaved (incl. during exec)
 *   skip_disabled     SKIP_EMPTY=0 emits all G groups
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_opd_skip_tb;
`include "atg_su_uop.vh"

	localparam NPHYS = 4;
	localparam NWARPS = 4;
	localparam WARP_W = 2;
	localparam G = 32 / NPHYS;
	localparam GRP_W = 3;
	localparam SBE_W = 2;
	localparam UOP_W = ATG_UOP_W;
	localparam DW = NPHYS * 32;

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	/* Drive to DUT (SKIP_EMPTY=1) */
	reg i_valid = 1'b0;
	wire i_ready;
	reg [WARP_W-1:0] i_warp = 2'd0;
	reg [15:0] i_pc = 16'd0;
	reg [UOP_W-1:0] i_uop = {UOP_W{1'b0}};
	reg [SBE_W:0] i_sbe = 3'd0;
	reg [15:0] unit_ready = 16'hFFFF;

	/* RF interface (2-cycle registered read matching REG_IO=1) */
	wire r_en;
	wire [7:0] r_en_rep;
	wire [WARP_W-1:0] r_warp;
	wire [GRP_W-1:0] r_grp;
	wire [11:0] r_regs;
	reg [2*DW-1:0] rf_q1, rf_q2;
	reg [31:0] rf_mask_r1 [0:NWARPS-1]; /* GPR r1 per warp holds 32-bit mask for exec.set */

	/* Warp state & EXEC */
	wire [WARP_W-1:0] a_q_warp, q_warp;
	wire [WARP_W*4-1:0] a_q_warp_rep;
	reg [159:0] w_info [0:NWARPS-1];
	reg [47:0] q_ext_r = 48'd0;
	wire [31:0] q_exec, q_killed;
	wire [NWARPS*GRP_W-1:0] exec_last_grp;
	wire [NWARPS-1:0] exec_pend;

	/* Execution bus */
	wire x_valid, x_last, x_end_out;
	wire [WARP_W-1:0] x_warp;
	wire [GRP_W-1:0] x_grp;
	wire [SBE_W:0] x_sbe;
	wire [15:0] x_pc;
	wire [UOP_W-1:0] x_uop, x_uop_pt;
	wire [2*UOP_W-1:0] x_uop_rep;
	wire [DW-1:0] x_a, x_b, x_c;
	wire [2*NPHYS-1:0] x_mask;
	wire [31:0] x_info;
	wire cr_en, rq_pop;
	wire [14:0] cr_idx;

	/* atg_su_exec init port */
	reg init_valid = 1'b0;
	reg [WARP_W-1:0] init_warp = 2'd0;
	reg [31:0] init_mask = 32'd0;
	wire exec_ready;

	atg_su_opd #(
		.NPHYS(NPHYS), .WARP_W(WARP_W), .NWARPS(NWARPS), .GRP_W(GRP_W),
		.SBE_W(SBE_W), .UOP_W(UOP_W), .WARP_BASE(0), .REG_IO(1), .SKIP_EMPTY(1)
	) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0), .view_idx(5'd0),
		.i_valid(i_valid), .i_ready(i_ready), .i_warp(i_warp),
		.i_pc(i_pc), .i_uop(i_uop), .i_sbe(i_sbe),
		.r_en(r_en), .r_en_rep(r_en_rep), .r_warp(r_warp), .r_grp(r_grp), .r_regs(r_regs),
		.r_data(rf_q2),
		.cr_en(cr_en), .cr_idx(cr_idx), .cr_data(96'd0),
		.a_q_warp(a_q_warp), .a_q_warp_rep(a_q_warp_rep), .q_warp(q_warp),
		.q_info(w_info[a_q_warp]), .q_ext(q_ext_r),
		.q_exec(q_exec), .q_killed(q_killed),
		.exec_last_grp(exec_last_grp), .exec_pend(exec_pend),
		.rq_pop(rq_pop), .rq_data({DW{1'b0}}),
		.x_valid(x_valid), .x_warp(x_warp), .x_grp(x_grp), .x_last(x_last),
		.x_sbe(x_sbe), .x_pc(x_pc), .x_uop(x_uop), .x_uop_pt(x_uop_pt),
		.x_uop_rep(x_uop_rep), .x_a(x_a), .x_b(x_b), .x_c(x_c),
		.x_mask(x_mask), .x_info(x_info),
		.unit_ready(unit_ready & {2'b11, exec_ready, 13'h1FFF}),
		.vl_sys_we(1'b0), .vl_sys_sel(1'b0), .vl_sys_warp(2'd0), .vl_sys_lane(5'd0), .vl_sys_data(32'd0),
		.fwd_alu_ex3_valid(1'b0), .fwd_alu_ex3_warp(2'd0), .fwd_alu_ex3_grp(3'd0), .fwd_alu_ex3_rd(7'd0),
		.fwd_alu_ex4_valid(1'b0), .fwd_alu_ex4_warp(2'd0), .fwd_alu_ex4_grp(3'd0), .fwd_alu_ex4_rd(7'd0),
		.fwd_alu_ex4_data({DW{1'b0}}), .fwd_alu_ex4_lanes({NPHYS{1'b0}}),
		.fwd_alu_ex5_valid(1'b0), .fwd_alu_ex5_warp(2'd0), .fwd_alu_ex5_grp(3'd0), .fwd_alu_ex5_rd(7'd0),
		.fwd_alu_ex5_data({DW{1'b0}}), .fwd_alu_ex5_lanes({NPHYS{1'b0}}),
		.fwd_fpu_ex4_valid(1'b0), .fwd_fpu_ex4_warp(2'd0), .fwd_fpu_ex4_grp(3'd0), .fwd_fpu_ex4_rd(7'd0),
		.fwd_fpu_ex4_data({DW{1'b0}}), .fwd_fpu_ex4_lanes({NPHYS{1'b0}}),
		.fwd_fpu_ex5_valid(1'b0), .fwd_fpu_ex5_warp(2'd0), .fwd_fpu_ex5_grp(3'd0), .fwd_fpu_ex5_rd(7'd0),
		.fwd_fpu_ex5_data({DW{1'b0}}), .fwd_fpu_ex5_lanes({NPHYS{1'b0}}),
		.fwd_wb_valid(1'b0), .fwd_wb_warp(2'd0), .fwd_wb_grp(3'd0), .fwd_wb_rd(7'd0),
		.fwd_wb_data({DW{1'b0}}), .fwd_wb_lanes({NPHYS{1'b0}}),
		.x_end_out(x_end_out)
	);

	atg_su_exec #(
		.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W),
		.SBE_W(SBE_W), .UOP_W(UOP_W), .SHORT_LAT(6)
	) u_exec (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0),
		.x_valid(x_valid), .x_warp(x_warp), .x_grp(x_grp), .x_last(x_last),
		.x_sbe(x_sbe), .x_pc(x_pc), .x_uop(x_uop),
		.x_a(x_a), .x_b(x_b), .x_c(x_c), .x_mask(x_mask), .x_info(x_info),
		.x_ready(exec_ready),
		.s_valid(), .s_valid_rep(), .s_warp(), .s_grp(), .s_rd(), .s_data(), .s_lanes(),
		.wc_valid(), .wc_warp(), .wc_op(), .wc_pc(),
		.q_warp(q_warp), .q_exec(q_exec), .q_killed(q_killed),
		.exec_last_grp(exec_last_grp), .exec_pend(exec_pend),
		.init_valid(init_valid), .init_warp(init_warp), .init_mask(init_mask),
		.fl_init_valid(1'b0), .fl_init_warp({WARP_W{1'b0}}), .fl_init_mask(32'd0)
	);

	/* Second instance: SKIP_EMPTY=0 sanity check */
	reg i0_valid = 1'b0;
	wire i0_ready, x0_valid, x0_last;
	wire [WARP_W-1:0] x0_warp;
	wire [GRP_W-1:0] x0_grp;
	wire [2*NPHYS-1:0] x0_mask;
	atg_su_opd #(
		.NPHYS(NPHYS), .WARP_W(WARP_W), .NWARPS(NWARPS), .GRP_W(GRP_W),
		.SBE_W(SBE_W), .UOP_W(UOP_W), .WARP_BASE(0), .REG_IO(1), .SKIP_EMPTY(0)
	) dut_noskip (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0), .view_idx(5'd0),
		.i_valid(i0_valid), .i_ready(i0_ready), .i_warp(i_warp),
		.i_pc(i_pc), .i_uop(i_uop), .i_sbe(i_sbe),
		.r_en(), .r_en_rep(), .r_warp(), .r_grp(), .r_regs(),
		.r_data({(2*DW){1'b0}}),
		.cr_en(), .cr_idx(), .cr_data(96'd0),
		.a_q_warp(), .a_q_warp_rep(), .q_warp(),
		.q_info(w_info[0]), .q_ext(48'd0),
		.q_exec(32'h0000_000F), .q_killed(32'd0),
		.exec_last_grp({NWARPS{3'd0}}), .exec_pend({NWARPS{1'b0}}),
		.rq_pop(), .rq_data({DW{1'b0}}),
		.x_valid(x0_valid), .x_warp(x0_warp), .x_grp(x0_grp), .x_last(x0_last),
		.x_sbe(), .x_pc(), .x_uop(), .x_uop_pt(), .x_uop_rep(),
		.x_a(), .x_b(), .x_c(), .x_mask(x0_mask), .x_info(),
		.unit_ready(16'hFFFF),
		.vl_sys_we(1'b0), .vl_sys_sel(1'b0), .vl_sys_warp(2'd0), .vl_sys_lane(5'd0), .vl_sys_data(32'd0),
		.fwd_alu_ex3_valid(1'b0), .fwd_alu_ex3_warp(2'd0), .fwd_alu_ex3_grp(3'd0), .fwd_alu_ex3_rd(7'd0),
		.fwd_alu_ex4_valid(1'b0), .fwd_alu_ex4_warp(2'd0), .fwd_alu_ex4_grp(3'd0), .fwd_alu_ex4_rd(7'd0),
		.fwd_alu_ex4_data({DW{1'b0}}), .fwd_alu_ex4_lanes({NPHYS{1'b0}}),
		.fwd_alu_ex5_valid(1'b0), .fwd_alu_ex5_warp(2'd0), .fwd_alu_ex5_grp(3'd0), .fwd_alu_ex5_rd(7'd0),
		.fwd_alu_ex5_data({DW{1'b0}}), .fwd_alu_ex5_lanes({NPHYS{1'b0}}),
		.fwd_fpu_ex4_valid(1'b0), .fwd_fpu_ex4_warp(2'd0), .fwd_fpu_ex4_grp(3'd0), .fwd_fpu_ex4_rd(7'd0),
		.fwd_fpu_ex4_data({DW{1'b0}}), .fwd_fpu_ex4_lanes({NPHYS{1'b0}}),
		.fwd_fpu_ex5_valid(1'b0), .fwd_fpu_ex5_warp(2'd0), .fwd_fpu_ex5_grp(3'd0), .fwd_fpu_ex5_rd(7'd0),
		.fwd_fpu_ex5_data({DW{1'b0}}), .fwd_fpu_ex5_lanes({NPHYS{1'b0}}),
		.fwd_wb_valid(1'b0), .fwd_wb_warp(2'd0), .fwd_wb_grp(3'd0), .fwd_wb_rd(7'd0),
		.fwd_wb_data({DW{1'b0}}), .fwd_wb_lanes({NPHYS{1'b0}}),
		.x_end_out()
	);

	/* 2-cycle RF read model: r1 returns boolean mask from rf_mask_r1[warp]; r2 returns 0xFFFFFFFF */
	integer rl;
	always @(posedge clk) begin
		if (r_en) begin
			for (rl = 0; rl < NPHYS; rl = rl + 1) begin
				if (r_regs[5:0] == 6'd1)
					rf_q1[rl*32 +: 32] <= rf_mask_r1[r_warp][r_grp*NPHYS + rl] ? 32'hFFFF_FFFF : 32'd0;
				else
					rf_q1[rl*32 +: 32] <= {r_warp, 2'd0, r_regs[5:0], 17'd0, r_grp, rl[1:0]};
				rf_q1[DW + rl*32 +: 32] <= {r_warp, 2'd1, r_regs[11:6], 17'd0, r_grp, rl[1:0]};
			end
		end
		rf_q2 <= rf_q1;
	end

	/* Helper to build a uop */
	function [UOP_W-1:0] mk_uop;
		input [3:0] unit;
		input [7:0] op;
		input [6:0] rs1;
		input [6:0] rs2;
		input [6:0] rs3;
		input use3;
		input pair;
		input [4:0] sub;
		input [31:0] imm;
		input rqs;
		input rqd;
		reg [UOP_W-1:0] u;
		begin
			u = {UOP_W{1'b0}};
			u[ATG_UOP_UNIT +: 4] = unit;
			u[ATG_UOP_OP +: 8]   = op;
			u[ATG_UOP_RD +: 7]   = rqd ? 7'd63 : 7'd2;
			u[ATG_UOP_RS1 +: 7]  = rs1;
			u[ATG_UOP_RS2 +: 7]  = rs2;
			u[ATG_UOP_RS3 +: 7]  = rs3;
			u[ATG_UOP_IMM +: 32] = imm;
			u[ATG_UOP_SUB +: 5]  = sub;
			u[ATG_UOP_USE1]      = 1'b1;
			u[ATG_UOP_USE2]      = 1'b1;
			u[ATG_UOP_USE3]      = use3;
			u[ATG_UOP_PAIR]      = pair;
			u[ATG_UOP_RQS]       = rqs;
			u[ATG_UOP_RQD]       = rqd;
			u[ATG_UOP_SAMP_SLOT +: 6] = 6'd3;
			mk_uop = u;
		end
	endfunction

	/* Beat capture FIFO (records every x_valid && unit_ready beat) */
	localparam CAP_MAX = 128;
	integer cap_n;
	reg [WARP_W-1:0] cap_warp [0:CAP_MAX-1];
	reg [GRP_W-1:0]  cap_grp  [0:CAP_MAX-1];
	reg              cap_last [0:CAP_MAX-1];
	reg [2*NPHYS-1:0] cap_mask [0:CAP_MAX-1];
	reg [15:0]       cap_pc   [0:CAP_MAX-1];
	reg [DW-1:0]     cap_a    [0:CAP_MAX-1];
	reg [DW-1:0]     cap_b    [0:CAP_MAX-1];
	integer          cap_cyc  [0:CAP_MAX-1];
	integer          cyc;

	wire x_fire = x_valid && unit_ready[x_uop[ATG_UOP_UNIT +: 4]] &&
	              ((x_uop[ATG_UOP_UNIT +: 4] != ATG_UNIT_EXEC) || exec_ready);

	always @(posedge clk) begin
		if (!rst_n) begin
			cyc <= 0;
			cap_n <= 0;
		end else begin
			cyc <= cyc + 1;
			if (x_fire && cap_n < CAP_MAX) begin
				cap_warp[cap_n] <= x_warp;
				cap_grp[cap_n]  <= x_grp;
				cap_last[cap_n] <= x_last;
				cap_mask[cap_n] <= x_mask;
				cap_pc[cap_n]   <= x_pc;
				cap_a[cap_n]    <= x_a;
				cap_b[cap_n]    <= x_b;
				cap_cyc[cap_n]  <= cyc;
				cap_n <= cap_n + 1;
			end
		end
	end

	integer errs = 0;

	task fail_msg;
		input [8*80-1:0] msg;
		begin
			$display("FAIL atg_su_opd_skip: %0s", msg);
			errs = errs + 1;
		end
	endtask

	task init_warp_exec;
		input [WARP_W-1:0] w;
		input [31:0] emask;
		input [31:0] cmask;
		begin
			w_info[w] = 160'd0;
			w_info[w][ATG_WI_MASK +: 32] = cmask;
			w_info[w][ATG_WI_LID +: 8] = 8'd16;
			@(negedge clk);
			init_valid = 1'b1;
			init_warp  = w;
			init_mask  = emask;
			@(negedge clk);
			init_valid = 1'b0;
			/* Wait 3 cycles so exec_sl_r + exec_last_grp settle (real SU takes >=13 cycles) */
			repeat (3) @(negedge clk);
		end
	endtask

	/* Issue one instruction and wait until its x_last beat completes */
	task issue_and_wait;
		input [WARP_W-1:0] w;
		input [15:0] pc;
		input [UOP_W-1:0] u;
		integer t;
		begin
			cap_n = 0;
			@(negedge clk);
			i_valid = 1'b1;
			i_warp  = w;
			i_pc    = pc;
			i_uop   = u;
			while (!i_ready) @(negedge clk);
			@(negedge clk);
			i_valid = 1'b0;
			t = 0;
			while ((cap_n == 0 || !cap_last[cap_n - 1]) && t < 80) begin
				@(negedge clk);
				t = t + 1;
			end
			repeat (2) @(negedge clk);
		end
	endtask

	/* Verify a single-pass-per-group sequence of n_grps beats (0 .. n_grps-1), bpg beats per group */
	task check_beats;
		input [8*48-1:0] label;
		input [WARP_W-1:0] exp_w;
		input integer exp_grps;
		input integer bpg;
		input [31:0] emask;
		input [31:0] cmask;
		input [31:0] kmask;
		integer b, g, exp_tot;
		reg [NPHYS-1:0] eg, cg, kg;
		reg [2*NPHYS-1:0] exp_m;
		reg exp_l;
		begin
			exp_tot = exp_grps * bpg;
			if (cap_n != exp_tot) begin
				$display("FAIL atg_su_opd_skip.%0s: got %0d beats, want %0d", label, cap_n, exp_tot);
				errs = errs + 1;
			end else begin
				for (b = 0; b < exp_tot; b = b + 1) begin
					g = b / bpg;
					eg = emask[g*NPHYS +: NPHYS];
					cg = cmask[g*NPHYS +: NPHYS];
					kg = kmask[g*NPHYS +: NPHYS];
					exp_m = {eg & cg & ~kg, eg};
					exp_l = (b == exp_tot - 1);
					if (cap_warp[b] !== exp_w || cap_grp[b] !== g[GRP_W-1:0] ||
					    cap_last[b] !== exp_l || cap_mask[b] !== exp_m) begin
						$display("FAIL atg_su_opd_skip.%0s beat %0d: got w=%0d g=%0d last=%0d mask=%h, want w=%0d g=%0d last=%0d mask=%h",
							label, b, cap_warp[b], cap_grp[b], cap_last[b], cap_mask[b],
							exp_w, g, exp_l, exp_m);
						errs = errs + 1;
					end
				end
			end
		end
	endtask

	function integer highest_nz_grp;
		input [31:0] m;
		integer g;
		begin
			highest_nz_grp = 0;
			for (g = 0; g < G; g = g + 1)
				if (|m[g*NPHYS +: NPHYS])
					highest_nz_grp = g;
		end
	endfunction

	integer e_before, gap, k, b, t, last_g, need_g, n0_beats, n0_last;
	reg [UOP_W-1:0] u_alu, u_exec_set, u_exec_set_lid, u_kill;
	reg [31:0] new_mask;

	initial begin
		for (k = 0; k < NWARPS; k = k + 1) begin
			w_info[k] = 160'd0;
			rf_mask_r1[k] = 32'd0;
		end
		rf_q1 = {(2*DW){1'b0}};
		rf_q2 = {(2*DW){1'b0}};
		repeat (4) @(negedge clk);
		rst_n = 1'b1;
		repeat (4) @(negedge clk);

		u_alu = mk_uop(ATG_UNIT_ALU, {3'd0, ATG_ALU_ADD}, 7'd3, 7'd4, 7'd0, 1'b0, 1'b0, 5'd0, 32'd0, 1'b0, 1'b0);
		u_exec_set = mk_uop(ATG_UNIT_EXEC, ATG_EXEC_SET, 7'd1, 7'd0, 7'd0, 1'b0, 1'b0, 5'd0, 32'd0, 1'b0, 1'b0);
		u_kill = mk_uop(ATG_UNIT_EXEC, ATG_EXEC_KILL, 7'd1, 7'd0, 7'd0, 1'b0, 1'b0, 5'd0, 32'd0, 1'b0, 1'b0);

		/* ------------------------------------------------------------
		 * Case 1: basic_skip (beat-by-beat x_grp, x_last, x_mask)
		 * ------------------------------------------------------------ */
		e_before = errs;
		init_warp_exec(2'd0, 32'h0000_000F, 32'hFFFF_FFFF);
		issue_and_wait(2'd0, 16'h0010, u_alu);
		check_beats("basic_g0", 2'd0, 1, 1, 32'h0000_000F, 32'hFFFF_FFFF, 32'd0);

		init_warp_exec(2'd0, 32'h0000_00FF, 32'hFFFF_FFFF);
		issue_and_wait(2'd0, 16'h0011, u_alu);
		check_beats("basic_g1", 2'd0, 2, 1, 32'h0000_00FF, 32'hFFFF_FFFF, 32'd0);

		init_warp_exec(2'd0, 32'h0000_0F00, 32'h0000_0500);
		issue_and_wait(2'd0, 16'h0012, u_alu);
		check_beats("basic_g2_cov", 2'd0, 3, 1, 32'h0000_0F00, 32'h0000_0500, 32'd0);

		init_warp_exec(2'd0, 32'h00F0_0000, 32'hAAAA_AAAA);
		issue_and_wait(2'd0, 16'h0013, u_alu);
		check_beats("basic_g5", 2'd0, 6, 1, 32'h00F0_0000, 32'hAAAA_AAAA, 32'd0);

		init_warp_exec(2'd0, 32'h8000_0000, 32'hFFFF_FFFF);
		issue_and_wait(2'd0, 16'h0014, u_alu);
		check_beats("basic_g7", 2'd0, 8, 1, 32'h8000_0000, 32'hFFFF_FFFF, 32'd0);

		/* All-zero EXEC -> 1 beat at grp 0 with x_mask == 0 */
		init_warp_exec(2'd0, 32'h0000_0000, 32'hFFFF_FFFF);
		issue_and_wait(2'd0, 16'h0015, u_alu);
		check_beats("basic_zero", 2'd0, 1, 1, 32'h0000_0000, 32'hFFFF_FFFF, 32'd0);

		/* Partial cov + killed mask check */
		init_warp_exec(2'd0, 32'h0000_00F5, 32'h0000_00DF);
		rf_mask_r1[0] = 32'h0000_0014; /* kill lanes 2 and 4 */
		issue_and_wait(2'd0, 16'h0016, u_kill);
		repeat (4) @(negedge clk);
		issue_and_wait(2'd0, 16'h0017, u_alu);
		check_beats("basic_kill", 2'd0, 2, 1, 32'h0000_00F5, 32'h0000_00DF, 32'h0000_0014);
		if (errs == e_before) $display("PASS atg_su_opd_skip.basic_skip");

		/* ------------------------------------------------------------
		 * Case 2: guards
		 * ------------------------------------------------------------ */
		e_before = errs;
		init_warp_exec(2'd0, 32'h0000_000F, 32'hFFFF_FFFF);
		issue_and_wait(2'd0, 16'h0020, mk_uop(ATG_UNIT_EXEC, ATG_EXEC_BANY, 7'd3, 7'd0, 7'd0, 1'b0, 1'b0, 5'd0, 32'd0, 1'b0, 1'b0));
		check_beats("guard_exec", 2'd0, 8, 1, 32'h0000_000F, 32'hFFFF_FFFF, 32'd0);

		issue_and_wait(2'd0, 16'h0021, mk_uop(ATG_UNIT_LANE, ATG_LANE_SHFL, 7'd3, 7'd4, 7'd0, 1'b0, 1'b0, 5'd0, 32'd0, 1'b0, 1'b0));
		check_beats("guard_shfl", 2'd0, 8, 1, 32'h0000_000F, 32'hFFFF_FFFF, 32'd0);

		issue_and_wait(2'd0, 16'h0022, mk_uop(ATG_UNIT_LANE, ATG_LANE_VOTE, 7'd3, 7'd0, 7'd0, 1'b0, 1'b0, 5'd0, 32'd0, 1'b0, 1'b0));
		check_beats("guard_vote", 2'd0, 8, 1, 32'h0000_000F, 32'hFFFF_FFFF, 32'd0);

		issue_and_wait(2'd0, 16'h0023, mk_uop(ATG_UNIT_LANE, ATG_LANE_BALLOT, 7'd3, 7'd0, 7'd0, 1'b0, 1'b0, 5'd0, 32'd0, 1'b0, 1'b0));
		check_beats("guard_ballot", 2'd0, 8, 1, 32'h0000_000F, 32'hFFFF_FFFF, 32'd0);

		/* qd is unguarded -> skips to 1 beat */
		issue_and_wait(2'd0, 16'h0024, mk_uop(ATG_UNIT_LANE, ATG_LANE_QD, 7'd3, 7'd0, 7'd0, 1'b0, 1'b0, 5'd0, 32'd0, 1'b0, 1'b0));
		check_beats("unguard_qd", 2'd0, 1, 1, 32'h0000_000F, 32'hFFFF_FFFF, 32'd0);

		/* mesh export (imm[9]=1) guarded -> 8 beats; normal export (imm[9]=0) -> 1 beat */
		issue_and_wait(2'd0, 16'h0025, mk_uop(ATG_UNIT_EXP, ATG_EXP_EXP, 7'd3, 7'd4, 7'd0, 1'b0, 1'b0, 5'd0, 32'h0000_0200, 1'b0, 1'b0));
		check_beats("guard_mesh_exp", 2'd0, 8, 1, 32'h0000_000F, 32'hFFFF_FFFF, 32'd0);

		issue_and_wait(2'd0, 16'h0026, mk_uop(ATG_UNIT_EXP, ATG_EXP_EXP, 7'd3, 7'd4, 7'd0, 1'b0, 1'b0, 5'd0, 32'h0000_0000, 1'b0, 1'b0));
		check_beats("unguard_exp", 2'd0, 1, 1, 32'h0000_000F, 32'hFFFF_FFFF, 32'd0);

		/* RQ / RQS / RQD guarded -> 8 beats */
		issue_and_wait(2'd0, 16'h0027, mk_uop(ATG_UNIT_RQ, ATG_RQ_SACTL, 7'd3, 7'd0, 7'd0, 1'b0, 1'b0, 5'd0, 32'd0, 1'b0, 1'b0));
		check_beats("guard_rq", 2'd0, 8, 1, 32'h0000_000F, 32'hFFFF_FFFF, 32'd0);

		issue_and_wait(2'd0, 16'h0028, mk_uop(ATG_UNIT_ALU, {3'd0, ATG_ALU_ADD}, 7'd63, 7'd4, 7'd0, 1'b0, 1'b0, 5'd0, 32'd0, 1'b1, 1'b0));
		check_beats("guard_rqs", 2'd0, 8, 1, 32'h0000_000F, 32'hFFFF_FFFF, 32'd0);

		issue_and_wait(2'd0, 16'h0029, mk_uop(ATG_UNIT_ALU, {3'd0, ATG_ALU_ADD}, 7'd3, 7'd4, 7'd0, 1'b0, 1'b0, 5'd0, 32'd0, 1'b0, 1'b1));
		check_beats("guard_rqd", 2'd0, 8, 1, 32'h0000_000F, 32'hFFFF_FFFF, 32'd0);
		if (errs == e_before) $display("PASS atg_su_opd_skip.guards");

		/* ------------------------------------------------------------
		 * Case 3: lid special operands (109, 110, 111)
		 * ------------------------------------------------------------ */
		e_before = errs;
		init_warp_exec(2'd0, 32'h0000_000F, 32'hFFFF_FFFF);
		issue_and_wait(2'd0, 16'h0030, mk_uop(ATG_UNIT_ALU, {3'd0, ATG_ALU_ADD}, 7'd109, 7'd4, 7'd0, 1'b0, 1'b0, 5'd0, 32'd0, 1'b0, 1'b0));
		check_beats("lid109_g0", 2'd0, 1, 1, 32'h0000_000F, 32'hFFFF_FFFF, 32'd0);

		init_warp_exec(2'd0, 32'h0000_00FF, 32'hFFFF_FFFF);
		issue_and_wait(2'd0, 16'h0031, mk_uop(ATG_UNIT_ALU, {3'd0, ATG_ALU_ADD}, 7'd3, 7'd110, 7'd0, 1'b0, 1'b0, 5'd0, 32'd0, 1'b0, 1'b0));
		check_beats("lid110_g1", 2'd0, 2, 1, 32'h0000_00FF, 32'hFFFF_FFFF, 32'd0);

		issue_and_wait(2'd0, 16'h0032, mk_uop(ATG_UNIT_ALU, {3'd0, ATG_ALU_SEL}, 7'd3, 7'd4, 7'd111, 1'b1, 1'b0, 5'd0, 32'd0, 1'b0, 1'b0));
		check_beats("lid111_use3_g1", 2'd0, 2, 1, 32'h0000_00FF, 32'hFFFF_FFFF, 32'd0);
		if (cap_n == 2) begin : chk_lid111_ab
			integer ln;
			reg [31:0] exp_a, exp_b, got_a, got_b;
			for (b = 0; b < 2; b = b + 1) begin
				for (ln = 0; ln < NPHYS; ln = ln + 1) begin
					exp_a = {2'd0, 2'd0, 6'd3, 17'd0, b[GRP_W-1:0], ln[1:0]};
					exp_b = {2'd0, 2'd1, 6'd4, 17'd0, b[GRP_W-1:0], ln[1:0]};
					got_a = cap_a[b][ln*32 +: 32];
					got_b = cap_b[b][ln*32 +: 32];
					if (got_a !== exp_a || got_b !== exp_b) begin
						$display("FAIL atg_su_opd_skip.lid111_use3_g1 beat %0d lane %0d: a=%h (want %h) b=%h (want %h)",
							b, ln, got_a, exp_a, got_b, exp_b);
						errs = errs + 1;
					end
				end
			end
		end
		if (errs == e_before) $display("PASS atg_su_opd_skip.lid_special");

		/* ------------------------------------------------------------
		 * Case 4: sd64 (PAIR=0 -> 1 beat/grp with step1; PAIR=1 -> 2 beats/grp)
		 * ------------------------------------------------------------ */
		e_before = errs;
		init_warp_exec(2'd0, 32'h0000_000F, 32'hFFFF_FFFF);
		issue_and_wait(2'd0, 16'h0040, mk_uop(ATG_UNIT_LSU, ATG_LSU_SD64, 7'd3, 7'd4, 7'd0, 1'b0, 1'b0, 5'd0, 32'd0, 1'b0, 1'b0));
		check_beats("sd64_s0_g0", 2'd0, 1, 1, 32'h0000_000F, 32'hFFFF_FFFF, 32'd0);

		issue_and_wait(2'd0, 16'h0041, mk_uop(ATG_UNIT_LSU, ATG_LSU_SD64, 7'd3, 7'd4, 7'd0, 1'b0, 1'b1, 5'd0, 32'd0, 1'b0, 1'b0));
		check_beats("sd64_a64_g0", 2'd0, 1, 2, 32'h0000_000F, 32'hFFFF_FFFF, 32'd0);

		init_warp_exec(2'd0, 32'h0000_00FF, 32'hFFFF_FFFF);
		issue_and_wait(2'd0, 16'h0042, mk_uop(ATG_UNIT_LSU, ATG_LSU_SD64, 7'd3, 7'd4, 7'd0, 1'b0, 1'b0, 5'd0, 32'd0, 1'b0, 1'b0));
		check_beats("sd64_s0_g1", 2'd0, 2, 1, 32'h0000_00FF, 32'hFFFF_FFFF, 32'd0);

		issue_and_wait(2'd0, 16'h0043, mk_uop(ATG_UNIT_LSU, ATG_LSU_SD64, 7'd3, 7'd4, 7'd0, 1'b0, 1'b1, 5'd0, 32'd0, 1'b0, 1'b0));
		check_beats("sd64_a64_g1", 2'd0, 2, 2, 32'h0000_00FF, 32'hFFFF_FFFF, 32'd0);
		if (errs == e_before) $display("PASS atg_su_opd_skip.sd64");

		/* ------------------------------------------------------------
		 * Case 5: tex R-mode (sub[4]=1: normal 2 bpg, wide 3 bpg, texsz 1 bpg)
		 * ------------------------------------------------------------ */
		e_before = errs;
		init_warp_exec(2'd0, 32'h0000_000F, 32'hFFFF_FFFF);
		issue_and_wait(2'd0, 16'h0050, mk_uop(ATG_UNIT_TEX, ATG_TEX_TEXL, 7'd3, 7'd4, 7'd0, 1'b0, 1'b0, 5'b10001, 32'd0, 1'b0, 1'b0));
		check_beats("tex_rmode_g0", 2'd0, 1, 2, 32'h0000_000F, 32'hFFFF_FFFF, 32'd0);

		issue_and_wait(2'd0, 16'h0051, mk_uop(ATG_UNIT_TEX, ATG_TEX_TEXB, 7'd3, 7'd4, 7'd5, 1'b1, 1'b1, 5'b10001, 32'd0, 1'b0, 1'b0));
		check_beats("tex_rmode_wide_g0", 2'd0, 1, 4, 32'h0000_000F, 32'hFFFF_FFFF, 32'd0);

		issue_and_wait(2'd0, 16'h0052, mk_uop(ATG_UNIT_TEX, ATG_TEX_TEXSZ, 7'd3, 7'd4, 7'd0, 1'b0, 1'b0, 5'b10001, 32'd0, 1'b0, 1'b0));
		check_beats("texsz_rmode_g0", 2'd0, 1, 1, 32'h0000_000F, 32'hFFFF_FFFF, 32'd0);

		init_warp_exec(2'd0, 32'h0000_00FF, 32'hFFFF_FFFF);
		issue_and_wait(2'd0, 16'h0053, mk_uop(ATG_UNIT_TEX, ATG_TEX_TEXL, 7'd3, 7'd4, 7'd0, 1'b0, 1'b0, 5'b10001, 32'd0, 1'b0, 1'b0));
		check_beats("tex_rmode_g1", 2'd0, 2, 2, 32'h0000_00FF, 32'hFFFF_FFFF, 32'd0);

		issue_and_wait(2'd0, 16'h0054, mk_uop(ATG_UNIT_TEX, ATG_TEX_TEXB, 7'd3, 7'd4, 7'd5, 1'b1, 1'b1, 5'b10001, 32'd0, 1'b0, 1'b0));
		check_beats("tex_rmode_wide_g1", 2'd0, 2, 4, 32'h0000_00FF, 32'hFFFF_FFFF, 32'd0);
		if (errs == e_before) $display("PASS atg_su_opd_skip.tex_rmode");

		/* ------------------------------------------------------------
		 * Case 6: unit_ready=0 on the very first Stage A pre cycle
		 * ------------------------------------------------------------ */
		e_before = errs;
		/* 6a: 1-group ALU with 1-cycle stall on first pre */
		init_warp_exec(2'd0, 32'h0000_000F, 32'hFFFF_FFFF);
		cap_n = 0;
		@(negedge clk);
		/* Load a back-to-back dummy ALU first so Stage B is busy, then stall unit_ready on next pre */
		i_valid = 1'b1; i_warp = 2'd0; i_pc = 16'h0060; i_uop = u_alu;
		@(negedge clk);
		i_valid = 1'b0;
		/* Now first instruction is in Stage A pre (cycle 1); force unit_ready=0 on next beat */
		/* Also test idle -> load with unit_ready=0 already low on first pre cycle */
		unit_ready = 16'h0000;
		repeat (3) @(negedge clk);
		unit_ready = 16'hFFFF;
		t = 0;
		while ((cap_n == 0 || !cap_last[cap_n - 1]) && t < 40) begin @(negedge clk); t = t + 1; end
		repeat (2) @(negedge clk);
		check_beats("stall_pre_g0", 2'd0, 1, 1, 32'h0000_000F, 32'hFFFF_FFFF, 32'd0);

		/* 6b: Back-to-back two 1-group ALUs where 2nd ALU hits unit_ready=0 on its first pre cycle */
		cap_n = 0;
		@(negedge clk);
		i_valid = 1'b1; i_warp = 2'd0; i_pc = 16'h0061; i_uop = u_alu;
		@(negedge clk); /* insn1 loaded into Stage A pre; i_ready=0 */
		i_pc = 16'h0062;
		while (!i_ready) @(negedge clk); /* insn1 in wait_last, insn2 loads on next posedge */
		@(negedge clk); /* insn1 now in Stage B (x_valid=1), insn2 now in Stage A first pre! */
		i_valid = 1'b0;
		unit_ready = 16'h0000; /* stall Stage B (b_adv_2=0) on insn2's first pre cycle! */
		repeat (3) @(negedge clk);
		unit_ready = 16'hFFFF;
		t = 0;
		while (cap_n < 2 && t < 40) begin @(negedge clk); t = t + 1; end
		repeat (3) @(negedge clk);
		if (cap_n != 2 || cap_grp[0] != 3'd0 || !cap_last[0] || cap_pc[0] != 16'h0061 ||
		    cap_grp[1] != 3'd0 || !cap_last[1] || cap_pc[1] != 16'h0062 ||
		    cap_mask[0] != 8'hFF || cap_mask[1] != 8'hFF) begin
			$display("FAIL atg_su_opd_skip.stall_b2b_pre: cap_n=%0d pc0=%h g0=%0d l0=%0d pc1=%h g1=%0d l1=%0d",
				cap_n, cap_pc[0], cap_grp[0], cap_last[0], cap_pc[1], cap_grp[1], cap_last[1]);
			errs = errs + 1;
		end

		/* 6c: 2-group ALU stalled on first pre cycle (b_adv_2=0 via preceding insn) */
		init_warp_exec(2'd0, 32'h0000_00FF, 32'hFFFF_FFFF);
		cap_n = 0;
		@(negedge clk);
		i_valid = 1'b1; i_warp = 2'd0; i_pc = 16'h0063; i_uop = u_alu;
		@(negedge clk);
		i_pc = 16'h0064;
		while (!i_ready) @(negedge clk);
		@(negedge clk); /* insn1 grp1 in Stage B, insn2 grp0 in Stage A first pre */
		i_valid = 1'b0;
		unit_ready = 16'h0000;
		repeat (2) @(negedge clk);
		unit_ready = 16'hFFFF;
		t = 0;
		while (cap_n < 4 && t < 50) begin @(negedge clk); t = t + 1; end
		repeat (3) @(negedge clk);
		if (cap_n != 4 || cap_grp[0] != 3'd0 || cap_last[0] || cap_grp[1] != 3'd1 || !cap_last[1] ||
		    cap_grp[2] != 3'd0 || cap_last[2] || cap_grp[3] != 3'd1 || !cap_last[3]) begin
			$display("FAIL atg_su_opd_skip.stall_b2b_g1: cap_n=%0d", cap_n);
			errs = errs + 1;
		end
		if (errs == e_before) $display("PASS atg_su_opd_skip.unit_ready_stall");

		/* ------------------------------------------------------------
		 * Case 7: exec.set x_last -> same-warp next load gap 0..5 cycles
		 *         (plus back-to-back on a_wait_last, gap=-1)
		 *         Verifies no non-empty group above last emitted x_grp!
		 * ------------------------------------------------------------ */
		e_before = errs;
		for (k = 0; k < 2; k = k + 1) begin
			new_mask = (k == 0) ? 32'h00F0_0000 : 32'h8000_0000;
			need_g   = highest_nz_grp(new_mask);

			/* Back-to-back on exec.set's a_wait_last (1 cycle before x_last) */
			init_warp_exec(2'd0, 32'h0000_000F, 32'hFFFF_FFFF);
			rf_mask_r1[0] = new_mask;
			cap_n = 0;
			@(negedge clk);
			i_valid = 1'b1; i_warp = 2'd0; i_pc = 16'h0070; i_uop = u_exec_set;
			while (!i_ready) @(negedge clk);
			@(negedge clk); /* exec.set loaded; hold next ALU on i_valid to load at a_wait_last */
			i_pc = 16'h0071; i_uop = u_alu;
			while (!i_ready) @(negedge clk);
			@(negedge clk);
			i_valid = 1'b0;
			t = 0;
			while ((cap_n < 9 || !cap_last[cap_n - 1]) && t < 100) begin @(negedge clk); t = t + 1; end
			repeat (4) @(negedge clk);
			last_g = -1;
			for (b = 0; b < cap_n; b = b + 1)
				if (cap_pc[b] == 16'h0071)
					last_g = cap_grp[b];
			if (last_g < need_g) begin
				$display("FAIL atg_su_opd_skip.exec_gap b2b mask=%h: last_g=%0d < need_g=%0d", new_mask, last_g, need_g);
				errs = errs + 1;
			end

			/* Explicit gaps 0..5 cycles from exec.set's x_valid && x_last to ALU load */
			for (gap = 0; gap <= 5; gap = gap + 1) begin
				init_warp_exec(2'd0, 32'h0000_000F, 32'hFFFF_FFFF);
				rf_mask_r1[0] = new_mask;
				cap_n = 0;
				@(negedge clk);
				i_valid = 1'b1; i_warp = 2'd0; i_pc = 16'h0080 + gap[15:0]; i_uop = u_exec_set;
				while (!i_ready) @(negedge clk);
				@(negedge clk);
				i_valid = 1'b0;
				/* Wait until exec.set's x_last is currently on x_* (at negedge of that cycle) */
				t = 0;
				while (!(x_valid && x_last && x_pc == (16'h0080 + gap[15:0])) && t < 60) begin
					@(negedge clk);
					t = t + 1;
				end
				/* gap=0: assert i_valid RIGHT NOW (same cycle as x_last -> loads on upcoming posedge) */
				repeat (gap) @(negedge clk);
				i_valid = 1'b1; i_warp = 2'd0; i_pc = 16'h0090 + gap[15:0]; i_uop = u_alu;
				if (!i_ready) begin
					$display("FAIL atg_su_opd_skip.exec_gap%0d: i_ready=0 unexpectedly", gap);
					errs = errs + 1;
				end
				@(negedge clk);
				i_valid = 1'b0;
				t = 0;
				while ((cap_n < 9 || !cap_last[cap_n - 1]) && t < 100) begin @(negedge clk); t = t + 1; end
				repeat (4) @(negedge clk);
				last_g = -1;
				for (b = 0; b < cap_n; b = b + 1)
					if (cap_pc[b] == (16'h0090 + gap[15:0]))
						last_g = cap_grp[b];
				if (last_g < need_g) begin
					$display("FAIL atg_su_opd_skip.exec_gap%0d mask=%h: last_g=%0d < need_g=%0d", gap, new_mask, last_g, need_g);
					errs = errs + 1;
				end
				/* Once exec_pend clears (gap >= 4), verify skip actually engages (exact last_g == need_g) */
				if (gap >= 4 && last_g != need_g) begin
					$display("FAIL atg_su_opd_skip.exec_gap%0d mask=%h: expected skip to last_g=%0d, got %0d", gap, new_mask, need_g, last_g);
					errs = errs + 1;
				end
			end
		end
		if (errs == e_before) $display("PASS atg_su_opd_skip.exec_hazard_gaps");

		/* ------------------------------------------------------------
		 * Case 8: interleaved warps (another warp's insn interleaved)
		 * ------------------------------------------------------------ */
		e_before = errs;
		init_warp_exec(2'd0, 32'h0000_000F, 32'hFFFF_FFFF); /* 1 grp */
		init_warp_exec(2'd1, 32'h0000_0F00, 32'hFFFF_FFFF); /* 3 grps */
		init_warp_exec(2'd2, 32'h0000_0000, 32'hFFFF_FFFF); /* 1 grp (empty) */
		init_warp_exec(2'd3, 32'h000F_0000, 32'hFFFF_FFFF); /* 5 grps */
		cap_n = 0;
		/* Issue w0, w1, w2, w3 back-to-back */
		@(negedge clk);
		i_valid = 1'b1; i_warp = 2'd0; i_pc = 16'h0100; i_uop = u_alu;
		while (!i_ready) @(negedge clk); @(negedge clk);
		i_warp = 2'd1; i_pc = 16'h0101;
		while (!i_ready) @(negedge clk); @(negedge clk);
		i_warp = 2'd2; i_pc = 16'h0102;
		while (!i_ready) @(negedge clk); @(negedge clk);
		i_warp = 2'd3; i_pc = 16'h0103;
		while (!i_ready) @(negedge clk); @(negedge clk);
		i_valid = 1'b0;
		t = 0;
		while (cap_n < (1 + 3 + 1 + 5) && t < 80) begin @(negedge clk); t = t + 1; end
		repeat (4) @(negedge clk);
		if (cap_n != 10 ||
		    cap_warp[0] != 2'd0 || cap_grp[0] != 3'd0 || !cap_last[0] || cap_mask[0] != 8'hFF ||
		    cap_warp[1] != 2'd1 || cap_grp[1] != 3'd0 || cap_last[1]  || cap_mask[1] != 8'h00 ||
		    cap_warp[2] != 2'd1 || cap_grp[2] != 3'd1 || cap_last[2]  || cap_mask[2] != 8'h00 ||
		    cap_warp[3] != 2'd1 || cap_grp[3] != 3'd2 || !cap_last[3] || cap_mask[3] != 8'hFF ||
		    cap_warp[4] != 2'd2 || cap_grp[4] != 3'd0 || !cap_last[4] || cap_mask[4] != 8'h00 ||
		    cap_warp[5] != 2'd3 || cap_grp[5] != 3'd0 || cap_last[5]  ||
		    cap_warp[9] != 2'd3 || cap_grp[9] != 3'd4 || !cap_last[9] || cap_mask[9] != 8'hFF) begin
			$display("FAIL atg_su_opd_skip.interleaved_b2b: cap_n=%0d", cap_n);
			errs = errs + 1;
		end

		/* Interleave w1 ALU right after w0 exec.set, then w0 ALU:
		 * w1 must still skip to 3 beats; w0 must not miss newly enabled group 5! */
		rf_mask_r1[0] = 32'h00F0_0000;
		cap_n = 0;
		@(negedge clk);
		i_valid = 1'b1; i_warp = 2'd0; i_pc = 16'h0110; i_uop = u_exec_set;
		while (!i_ready) @(negedge clk); @(negedge clk);
		i_warp = 2'd1; i_pc = 16'h0111; i_uop = u_alu;
		while (!i_ready) @(negedge clk); @(negedge clk);
		i_warp = 2'd0; i_pc = 16'h0112; i_uop = u_alu;
		while (!i_ready) @(negedge clk); @(negedge clk);
		i_valid = 1'b0;
		t = 0;
		while (t < 80) begin @(negedge clk); t = t + 1; end
		/* Count w1 beats (must be 3) and w0 highest emitted grp (must be >= 5) */
		begin : chk_interleave_exec
			integer w1_cnt, w0_cnt, w0_max, cg_i;
			w1_cnt = 0; w0_cnt = 0; w0_max = -1;
			for (b = 0; b < cap_n; b = b + 1) begin
				if (cap_pc[b] == 16'h0111) w1_cnt = w1_cnt + 1;
				if (cap_pc[b] == 16'h0112) begin
					w0_cnt = w0_cnt + 1;
					cg_i = cap_grp[b];
					if (cg_i > w0_max) w0_max = cg_i;
				end
			end
			if (w1_cnt != 3 || w0_cnt == 0 || w0_max < 5) begin
				$display("FAIL atg_su_opd_skip.interleave_exec: w1_cnt=%0d (want 3), w0_cnt=%0d w0_max=%0d (want >=5)", w1_cnt, w0_cnt, w0_max);
				errs = errs + 1;
			end
		end
		if (errs == e_before) $display("PASS atg_su_opd_skip.interleaved_warps");

		/* ------------------------------------------------------------
		 * Case 9: SKIP_EMPTY=0 always emits all 8 groups
		 * ------------------------------------------------------------ */
		e_before = errs;
		n0_beats = 0;
		n0_last = 0;
		@(negedge clk);
		i0_valid = 1'b1; i_warp = 2'd0; i_pc = 16'h0200; i_uop = u_alu;
		while (!i0_ready) @(negedge clk);
		@(negedge clk);
		i0_valid = 1'b0;
		for (t = 0; t < 40; t = t + 1) begin
			@(posedge clk);
			if (x0_valid) begin
				if (x0_grp !== n0_beats[GRP_W-1:0]) begin
					$display("FAIL atg_su_opd_skip.skip_disabled: beat %0d grp=%0d", n0_beats, x0_grp);
					errs = errs + 1;
				end
				n0_beats = n0_beats + 1;
				if (x0_last) n0_last = 1;
			end
		end
		if (n0_beats != 8 || !n0_last) begin
			$display("FAIL atg_su_opd_skip.skip_disabled: beats=%0d last=%0d", n0_beats, n0_last);
			errs = errs + 1;
		end
		if (errs == e_before) $display("PASS atg_su_opd_skip.skip_disabled");

		/* ------------------------------------------------------------
		 * Case 10: exec.set reading lid operands (109..111), gap -1..5
		 * Under -DSYNTH_KINTEX_ULTRASCALE, lid operands add 5 extra
		 * cycles/beat (6 cycles between beats > 3-cycle exec_pend), so
		 * beat 6's exec_pend drains before beat 7 reaches a_wait_last.
		 * Only group 7 turns active, so mutations removing i_exec_dirty's
		 * a-term (gap=-1), b-term (gap=0), or exec_pend_s1 (gap=1) FAIL.
		 * ------------------------------------------------------------ */
		e_before = errs;
		for (k = 0; k < 3; k = k + 1) begin
			if (k == 0) begin
				/* lidz (111) with wg_x=4, wg_y=7: lanes 0..27 -> 0, lanes 28..31 (grp 7) -> 1 */
				q_ext_r = {16'd0, 8'd7, 8'd4};
				u_exec_set_lid = mk_uop(ATG_UNIT_EXEC, ATG_EXEC_SET, 7'd111, 7'd0, 7'd0, 1'b0, 1'b0, 5'd0, 32'd0, 1'b0, 1'b0);
				rf_mask_r1[0] = 32'd0;
			end else if (k == 1) begin
				/* lidy (110) with wg_x=28, wg_y=2: lanes 0..27 -> 0, lanes 28..31 (grp 7) -> 1 */
				q_ext_r = {16'd0, 8'd2, 8'd28};
				u_exec_set_lid = mk_uop(ATG_UNIT_EXEC, ATG_EXEC_SET, 7'd110, 7'd0, 7'd0, 1'b0, 1'b0, 5'd0, 32'd0, 1'b0, 1'b0);
				rf_mask_r1[0] = 32'd0;
			end else begin
				/* lidx (109) in rs2 triggers a_uses_lid_w; rs1=r1 sets grp 7 only */
				q_ext_r = {16'd0, 8'd1, 8'd32};
				u_exec_set_lid = mk_uop(ATG_UNIT_EXEC, ATG_EXEC_SET, 7'd1, 7'd109, 7'd0, 1'b0, 1'b0, 5'd0, 32'd0, 1'b0, 1'b0);
				rf_mask_r1[0] = 32'h8000_0000;
			end
			need_g = 7;

			/* gap = -1: back-to-back load on exec.set's a_wait_last (tests i_exec_dirty a-term) */
			init_warp_exec(2'd0, 32'h0000_000F, 32'hFFFF_FFFF);
			w_info[0][ATG_WI_LID +: 8] = 8'd0;
			cap_n = 0;
			@(negedge clk);
			i_valid = 1'b1; i_warp = 2'd0; i_pc = 16'h0300 + k[15:0]; i_uop = u_exec_set_lid;
			while (!i_ready) @(negedge clk);
			@(negedge clk);
			i_pc = 16'h0310 + k[15:0]; i_uop = u_alu;
			while (!i_ready) @(negedge clk);
			@(negedge clk);
			i_valid = 1'b0;
			t = 0;
			while ((cap_n < 9 || !cap_last[cap_n - 1]) && t < 160) begin @(negedge clk); t = t + 1; end
			repeat (4) @(negedge clk);
			last_g = -1;
			for (b = 0; b < cap_n; b = b + 1)
				if (cap_pc[b] == (16'h0310 + k[15:0]))
					last_g = cap_grp[b];
			if (last_g < need_g) begin
				$display("FAIL atg_su_opd_skip.exec_lid_gap-1 k=%0d: last_g=%0d < need_g=%0d", k, last_g, need_g);
				errs = errs + 1;
			end

			/* gap = 0..5 from exec.set's x_valid && x_last to ALU load */
			for (gap = 0; gap <= 5; gap = gap + 1) begin
				init_warp_exec(2'd0, 32'h0000_000F, 32'hFFFF_FFFF);
				w_info[0][ATG_WI_LID +: 8] = 8'd0;
				cap_n = 0;
				@(negedge clk);
				i_valid = 1'b1; i_warp = 2'd0; i_pc = 16'h0320 + k[15:0] * 16'd8 + gap[15:0]; i_uop = u_exec_set_lid;
				while (!i_ready) @(negedge clk);
				@(negedge clk);
				i_valid = 1'b0;
				t = 0;
				while (!(x_valid && x_last && x_pc == (16'h0320 + k[15:0] * 16'd8 + gap[15:0])) && t < 120) begin
					@(negedge clk);
					t = t + 1;
				end
				repeat (gap) @(negedge clk);
				i_valid = 1'b1; i_warp = 2'd0; i_pc = 16'h0360 + k[15:0] * 16'd8 + gap[15:0]; i_uop = u_alu;
				if (!i_ready) begin
					$display("FAIL atg_su_opd_skip.exec_lid_gap%0d k=%0d: i_ready=0 unexpectedly", gap, k);
					errs = errs + 1;
				end
				@(negedge clk);
				i_valid = 1'b0;
				t = 0;
				while ((cap_n < 9 || !cap_last[cap_n - 1]) && t < 160) begin @(negedge clk); t = t + 1; end
				repeat (4) @(negedge clk);
				last_g = -1;
				for (b = 0; b < cap_n; b = b + 1)
					if (cap_pc[b] == (16'h0360 + k[15:0] * 16'd8 + gap[15:0]))
						last_g = cap_grp[b];
				if (last_g < need_g) begin
					$display("FAIL atg_su_opd_skip.exec_lid_gap%0d k=%0d: last_g=%0d < need_g=%0d", gap, k, last_g, need_g);
					errs = errs + 1;
				end
			end
		end
		q_ext_r = 32'd0;
		if (errs == e_before) $display("PASS atg_su_opd_skip.exec_lid_hazard_gaps");

		if (errs == 0)
			$display("PASS atg_su_opd_skip");
		else
			$display("FAIL atg_su_opd_skip: %0d errors", errs);
		$finish;
	end

	initial begin
		#5000000;
		$display("FAIL atg_su_opd_skip timeout");
		$finish;
	end
endmodule

`default_nettype wire
