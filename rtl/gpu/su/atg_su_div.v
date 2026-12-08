/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_div: The SU's shared integer divider: div, divu, rem, remu
 * (RISC-V semantics), lane by lane, results as long beats.
 *
 * Takes one lane group at a time (x_ready is 1 only in IDLE), divides
 * its EXEC lanes one after the other with a 32-step restoring divider (34
 * cycles per lane: load, 32 steps, sign fix), then returns the group as
 * one long beat (l_wr 1, l_last = the group's x_last, class x).  A group
 * without EXEC lanes returns at once.  Division by zero gives all ones
 * (div/divu) and the dividend (rem/remu); INT_MIN / -1 gives INT_MIN and
 * remainder 0 (RISC-V).  The reference is the reference model gsi1fp div().
 *
 * States: IDLE →(group)→ DIV (lane loop) → RET →(l_ready)→ IDLE.
*/

`timescale 1ns / 1ps
`default_nettype none

module atg_su_div #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
) (
	input wire clk,
	input wire rst_n,
	/* Issued instruction, one lane group per cycle (from atg_su_opd, shared by all units) */
	input wire x_valid,
	input wire [WARP_W-1:0] x_warp,
	input wire [GRP_W-1:0] x_grp,
	input wire x_last,
	input wire [SBE_W:0] x_sbe,
	input wire [15:0] x_pc,
	input wire [UOP_W-1:0] x_uop,
	input wire [NPHYS*32-1:0] x_a,
	input wire [NPHYS*32-1:0] x_b,
	input wire [NPHYS*32-1:0] x_c,
	input wire [2*NPHYS-1:0] x_mask,
	input wire [31:0] x_info,
	output wire x_ready,
	/* Long result to atg_su_wb (any time; wb may refuse with l_ready = 0) */
	output wire l_valid,
	input wire l_ready,
	output wire [WARP_W-1:0] l_warp,
	output wire [GRP_W-1:0] l_grp,
	output wire [6:0] l_rd,
	output wire [NPHYS*32-1:0] l_data,
	output wire [NPHYS-1:0] l_lanes,
	output wire l_wr,
	output wire l_last,
	output wire [SBE_W:0] l_sbe,
	output wire [2:0] l_cls
);
`include "atg_su_uop.vh"

	localparam DW = NPHYS * 32;
	localparam LW = NPHYS > 1 ? $clog2(NPHYS) : 1;
	localparam [1:0] IDLE = 2'd0, DIV = 2'd1, RET = 2'd2;

	(* max_fanout = 12 *) reg [1:0] st;
	(* max_fanout = 12 *) reg [NPHYS-1:0] rm;
	(* max_fanout = 12 *) reg [1:0] rop;
	reg [6:0] rrd;
	reg [WARP_W-1:0] rwarp;
	reg [GRP_W-1:0] rgrp;
	reg rlast;
	reg [SBE_W:0] rsbe;
	(* max_fanout = 12 *) reg [LW-1:0] li;
	(* max_fanout = 12 *) reg [5:0] step;
	/* The divider of the current lane. */
	(* max_fanout = 12 *) reg [31:0] dn, dd, q;
	(* max_fanout = 12 *) reg [31:0] r;
	(* max_fanout = 12 *) reg r32;
	(* max_fanout = 12 *) reg neg_q, neg_r, lb_zero_r;
	wire [31:0] la_cur_r, lb_cur_r;

	(* max_fanout = 12 *) wire mine = x_valid && x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_DIV;
	assign x_ready = st == IDLE;

	/* The next lane in the mask at or after lane n (NPHYS when none). */
	wire [NPHYS-1:0] x_mask_rev;
	wire [NPHYS-1:0] rm_after;
	wire [NPHYS-1:0] rm_after_rev;
	genvar gdr;
	generate
		for (gdr = 0; gdr < NPHYS; gdr = gdr + 1) begin : g_div_rev
			if (gdr == 0) begin : g_div_z
				assign rm_after[gdr] = 1'b0;
			end else begin : g_div_nz
				assign rm_after[gdr] = rm[gdr] && ({{(32-LW){1'b0}}, li} < gdr);
			end
			assign x_mask_rev[gdr]   = x_mask[NPHYS - 1 - gdr];
			assign rm_after_rev[gdr] = rm_after[NPHYS - 1 - gdr];
		end
	endgenerate
	wire [LW-1:0] first_rev_n, after_rev_n;
	wire first_nz, after_nz;
	am_msb #(.W(NPHYS), .SW(LW)) u_div_first (.a(x_mask_rev),   .n(first_rev_n), .nz(first_nz));
	am_msb #(.W(NPHYS), .SW(LW)) u_div_after (.a(rm_after_rev), .n(after_rev_n), .nz(after_nz));
	wire [LW:0] first = first_nz ? {1'b0, ~first_rev_n} : NPHYS[LW:0];
	wire [LW:0] after = after_nz ? {1'b0, ~after_rev_n} : NPHYS[LW:0];
	(* keep = "true" *) reg [LW-1:0] after_q_a0, after_q_a1, after_q_b0, after_q_b1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [LW-1:0] after_q_a2, after_q_a3, after_q_b2, after_q_b3;
	(* keep = "true" *) reg after_nz_q;
	(* keep = "true", equivalent_register_removal = "no" *) reg after_nz_q_li, after_nz_qa0, after_nz_qa1, after_nz_qb0, after_nz_qb1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_div0, en_post_div1, en_post_div2, en_post_div3, en_post_div4, en_post_div5, en_post_div6, en_post_div7, en_post_div8, en_post_div9, en_post_div10, en_post_div11, en_post_div12, en_post_div13, en_post_div14, en_post_div15, en_post_div16;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] st_idle_rep;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] st_ret_rep;
	(* keep = "true", equivalent_register_removal = "no" *) reg [11:0] st_div_rep;
`ifndef SYNTH_KINTEX7
	(* keep = "true", equivalent_register_removal = "no" *) reg [27:0] st_div_op_v, step_ph_op_v, s_load_op_v, s_end_op_v;
`endif
	(* keep = "true", equivalent_register_removal = "no" *) reg rop0_a, rop0_b, rop0_c, rop0_d;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] s_load_d0a_v, s_load_d0b_v, s_load_nb_v, s_end_d0a_v, s_end_d0b_v;
	(* keep = "true", equivalent_register_removal = "no" *) reg s_load_ctl0, s_load_ctl1, s_load_ctl2, s_load_ctl3, s_load_cur;
	(* keep = "true", equivalent_register_removal = "no" *) reg s_end_ctl0, s_end_ctl1, s_end_ctl2, s_end_ctl3, s_end_cur;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] rop1_rep_a, rop1_rep_b, neg_q_rep, neg_r_rep, lb_zero_rep;
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
	(* keep = "true" *) reg [NPHYS-1:0] rm_a0, rm_a1, rm_b0, rm_b1;
	(* keep = "true" *) reg [LW-1:0] li_a0, li_a1, li_b0, li_b1;
	wire [NPHYS-1:0] rm_after_a0, rm_after_a1, rm_after_b0, rm_after_b1;
	wire [NPHYS-1:0] rm_after_rev_a0, rm_after_rev_a1, rm_after_rev_b0, rm_after_rev_b1;
	generate
		for (gdr = 0; gdr < NPHYS; gdr = gdr + 1) begin : g_div_rev_rep
			if (gdr == 0) begin : g_div_rep_z
				assign rm_after_a0[gdr] = 1'b0;
				assign rm_after_a1[gdr] = 1'b0;
				assign rm_after_b0[gdr] = 1'b0;
				assign rm_after_b1[gdr] = 1'b0;
			end else begin : g_div_rep_nz
				assign rm_after_a0[gdr] = rm_a0[gdr] && ({{(32-LW){1'b0}}, li_a0} < gdr);
				assign rm_after_a1[gdr] = rm_a1[gdr] && ({{(32-LW){1'b0}}, li_a1} < gdr);
				assign rm_after_b0[gdr] = rm_b0[gdr] && ({{(32-LW){1'b0}}, li_b0} < gdr);
				assign rm_after_b1[gdr] = rm_b1[gdr] && ({{(32-LW){1'b0}}, li_b1} < gdr);
			end
			assign rm_after_rev_a0[gdr] = rm_after_a0[NPHYS - 1 - gdr];
			assign rm_after_rev_a1[gdr] = rm_after_a1[NPHYS - 1 - gdr];
			assign rm_after_rev_b0[gdr] = rm_after_b0[NPHYS - 1 - gdr];
			assign rm_after_rev_b1[gdr] = rm_after_b1[NPHYS - 1 - gdr];
		end
	endgenerate
	wire [LW-1:0] after_n_a0, after_n_a1, after_n_b0, after_n_b1;
	wire after_nz_a0, after_nz_a1, after_nz_b0, after_nz_b1;
	am_msb #(.W(NPHYS), .SW(LW)) u_da_a0 (.a(rm_after_rev_a0), .n(after_n_a0), .nz(after_nz_a0));
	am_msb #(.W(NPHYS), .SW(LW)) u_da_a1 (.a(rm_after_rev_a1), .n(after_n_a1), .nz(after_nz_a1));
	am_msb #(.W(NPHYS), .SW(LW)) u_da_b0 (.a(rm_after_rev_b0), .n(after_n_b0), .nz(after_nz_b0));
	am_msb #(.W(NPHYS), .SW(LW)) u_da_b1 (.a(rm_after_rev_b1), .n(after_n_b1), .nz(after_nz_b1));
	wire [LW-1:0] after_a0 = ~after_n_a0;
	wire [LW-1:0] after_a1 = ~after_n_a1;
	wire [LW-1:0] after_b0 = ~after_n_b0;
	wire [LW-1:0] after_b1 = ~after_n_b1;
	wire unused_da_nz = &{1'b0, after_nz_a0, after_nz_a1, after_nz_b0, after_nz_b1};
`endif
	wire [DW-1:0] ra, rb, rq;
	wire [31:0] la = la_cur_r;
	wire [31:0] lb = lb_cur_r;
	wire sgn = !rop[0];	/* div, rem */

	/*
	 * One 33-bit subtractor, by step: 0 - a at the load (step 0), the
	 * trial r:dn[31] - d of the steps 1-32, 0 - the result at the end; and
	 * 0 - b at the load.
	 */
	reg s_load_r, s_end_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg s_load_r2, s_load_r3, s_load_r4, s_load_r5, s_end_r2;
	(* dont_touch = "true" *) reg step_ph, step_ph_b, step_ph_c, step_ph_d, step_ph_s;
	(* keep = "true", equivalent_register_removal = "no" *) reg step_ph_f0, step_ph_f1, step_ph_f2, step_ph_f3, step_ph_f4, step_ph_f4b, step_ph_f5, step_ph_f5b, step_ph_f5c;
	wire step_ph_e;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sphe (.I0(step_ph), .O(step_ph_e));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign step_ph_e = step_ph;
`else
	assign step_ph_e = step_ph;
`endif
	wire [2:0] st_step_ph = {st, step_ph_e};
	wire step_ph_done = ((st == DIV) && step_ph_e && !s_load_cur && s_end_cur);
	(* max_fanout = 12 *) wire s_load = s_load_r;
	(* max_fanout = 12 *) wire s_end = s_end_r;
	wire [15:0] d0_lo_w, nb_lo_w, nb_hi0_w, nb_hi1_w;
	wire d0_bo16_w, nb_bo16_w;
	wire [16:0] d0_hi0_w, d0_hi1_w;
	reg [15:0] d0_lo_r, nb_lo_r, nb_hi0_r, nb_hi1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg d0_bo16_r0, d0_bo16_r1, d0_bo16_r2, d0_bo16_r3, d0_bo16_r4;
	(* keep = "true", equivalent_register_removal = "no" *) reg nb_bo16_r0, nb_bo16_r1, nb_bo16_r2, nb_bo16_r3;
	reg [16:0] d0_hi0_r, d0_hi1_r;
	wire d0_bo16_0, d0_bo16_1, d0_bo16_1a, d0_bo16_1b, d0_bo16_1c, d0_bo16_1d;
	wire nb_bo16_0a, nb_bo16_0b, nb_bo16_1a, nb_bo16_1b;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_d0b0  (.I0(d0_bo16_r0), .O(d0_bo16_0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_d0b1  (.I0(d0_bo16_r1), .O(d0_bo16_1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_d0b1a (.I0(d0_bo16_r2), .O(d0_bo16_1a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_d0b1b (.I0(d0_bo16_r3), .O(d0_bo16_1b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_d0b1c (.I0(d0_bo16_r4), .O(d0_bo16_1c));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_d0b1d (.I0(d0_bo16_r4), .O(d0_bo16_1d));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nbb0a (.I0(nb_bo16_r0), .O(nb_bo16_0a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nbb0b (.I0(nb_bo16_r1), .O(nb_bo16_0b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nbb1a (.I0(nb_bo16_r2), .O(nb_bo16_1a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_nbb1b (.I0(nb_bo16_r3), .O(nb_bo16_1b));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign d0_bo16_0  = d0_bo16_r0;
	assign d0_bo16_1  = d0_bo16_r1;
	assign d0_bo16_1a = d0_bo16_r2;
	assign d0_bo16_1b = d0_bo16_r3;
	assign d0_bo16_1c = d0_bo16_r4;
	assign d0_bo16_1d = d0_bo16_r4;
	assign nb_bo16_0a = nb_bo16_r0;
	assign nb_bo16_0b = nb_bo16_r1;
	assign nb_bo16_1a = nb_bo16_r2;
	assign nb_bo16_1b = nb_bo16_r3;
`else
	assign d0_bo16_0  = d0_bo16_r0;
	assign d0_bo16_1  = d0_bo16_r1;
	assign d0_bo16_1a = d0_bo16_r2;
	assign d0_bo16_1b = d0_bo16_r3;
	assign d0_bo16_1c = d0_bo16_r4;
	assign d0_bo16_1d = d0_bo16_r4;
	assign nb_bo16_0a = nb_bo16_r0;
	assign nb_bo16_0b = nb_bo16_r1;
	assign nb_bo16_1a = nb_bo16_r2;
	assign nb_bo16_1b = nb_bo16_r3;
`endif
	wire d0_msb = d0_bo16_1d ? d0_hi1_r[16] : d0_hi0_r[16];
	(* max_fanout = 12 *) wire [32:0] d0 = {
		d0_msb,
		d0_bo16_1c ? d0_hi1_r[15]     : d0_hi0_r[15],
		d0_bo16_1b ? d0_hi1_r[14:12]  : d0_hi0_r[14:12],
		d0_bo16_1a ? d0_hi1_r[11:8]   : d0_hi0_r[11:8],
		d0_bo16_1  ? d0_hi1_r[7:4]    : d0_hi0_r[7:4],
		d0_bo16_0  ? d0_hi1_r[3:0]    : d0_hi0_r[3:0],
		d0_lo_r
	};
	wire [31:0] neg_b = {
		nb_bo16_1b ? nb_hi1_r[15:12] : nb_hi0_r[15:12],
		nb_bo16_1a ? nb_hi1_r[11:8]  : nb_hi0_r[11:8],
		nb_bo16_0b ? nb_hi1_r[7:4]   : nb_hi0_r[7:4],
		nb_bo16_0a ? nb_hi1_r[3:0]   : nb_hi0_r[3:0],
		nb_lo_r
	};
	wire [5:0] step_next;
	wire d0_hi0_bo_unused, d0_hi1_bo_unused, nb_hi0_bo_unused, nb_hi1_bo_unused, sn_co_unused;
	wire nb_bo_unused = &{1'b0, nb_hi0_bo_unused, nb_hi1_bo_unused};
	/* Pipelined 2-cycle 33-bit / 32-bit carry-select subtractors (16b lo + parallel hi0/hi1). */
`ifdef SYNTH_KINTEX7
	wire [32:0] d0_a = s_load || s_end ? 33'd0 : {r[31:0], dn[31]};
	wire [32:0] d0_b = s_load ? {1'b0, la} : s_end ? {1'b0, q} : {1'b0, dd};
	wire [31:0] nb_b = s_load ? lb : r[31:0];
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [32:0] d0_a = s_load || s_end ? 33'd0 : {r[31:0], dn[31]};
	wire [32:0] d0_b = s_load ? {1'b0, la} : s_end ? {1'b0, q} : {1'b0, dd};
	wire [31:0] nb_b = s_load ? lb : r[31:0];
`else
	wire [32:0] d0_a = {
		(s_load_d0a_v[7] || s_end_d0a_v[7]) ? 5'd0 : r[31:27],
		(s_load_d0a_v[6] || s_end_d0a_v[6]) ? 4'd0 : r[26:23],
		(s_load_d0a_v[5] || s_end_d0a_v[5]) ? 4'd0 : r[22:19],
		(s_load_d0a_v[4] || s_end_d0a_v[4]) ? 4'd0 : r[18:15],
		(s_load_d0a_v[3] || s_end_d0a_v[3]) ? 4'd0 : r[14:11],
		(s_load_d0a_v[2] || s_end_d0a_v[2]) ? 4'd0 : r[10:7],
		(s_load_d0a_v[1] || s_end_d0a_v[1]) ? 4'd0 : r[6:3],
		(s_load_d0a_v[0] || s_end_d0a_v[0]) ? 4'd0 : {r[2:0], dn[31]}
	};
	wire [32:0] d0_b = {
		s_load_d0b_v[7] ? {1'b0, la[31:28]} : s_end_d0b_v[7] ? {1'b0, q[31:28]} : {1'b0, dd[31:28]},
		s_load_d0b_v[6] ? la[27:24]         : s_end_d0b_v[6] ? q[27:24]         : dd[27:24],
		s_load_d0b_v[5] ? la[23:20]         : s_end_d0b_v[5] ? q[23:20]         : dd[23:20],
		s_load_d0b_v[4] ? la[19:16]         : s_end_d0b_v[4] ? q[19:16]         : dd[19:16],
		s_load_d0b_v[3] ? la[15:12]         : s_end_d0b_v[3] ? q[15:12]         : dd[15:12],
		s_load_d0b_v[2] ? la[11:8]          : s_end_d0b_v[2] ? q[11:8]          : dd[11:8],
		s_load_d0b_v[1] ? la[7:4]           : s_end_d0b_v[1] ? q[7:4]           : dd[7:4],
		s_load_d0b_v[0] ? la[3:0]           : s_end_d0b_v[0] ? q[3:0]           : dd[3:0]
	};
	wire [31:0] nb_b = {
		s_load_nb_v[7] ? lb[31:28] : r[31:28],
		s_load_nb_v[6] ? lb[27:24] : r[27:24],
		s_load_nb_v[5] ? lb[23:20] : r[23:20],
		s_load_nb_v[4] ? lb[19:16] : r[19:16],
		s_load_nb_v[3] ? lb[15:12] : r[15:12],
		s_load_nb_v[2] ? lb[11:8]  : r[11:8],
		s_load_nb_v[1] ? lb[7:4]   : r[7:4],
		s_load_nb_v[0] ? lb[3:0]   : r[3:0]
	};
`endif
	am_sub #(.W(16)) u_d0_lo  (.a(d0_a[15:0]),  .b(d0_b[15:0]),  .bi(1'b0), .d(d0_lo_w),  .bo(d0_bo16_w));
	am_sub #(.W(17)) u_d0_hi0 (.a(d0_a[32:16]), .b(d0_b[32:16]), .bi(1'b0), .d(d0_hi0_w), .bo(d0_hi0_bo_unused));
	am_sub #(.W(17)) u_d0_hi1 (.a(d0_a[32:16]), .b(d0_b[32:16]), .bi(1'b1), .d(d0_hi1_w), .bo(d0_hi1_bo_unused));
	am_sub #(.W(16)) u_nb_lo  (.a(16'd0),       .b(nb_b[15:0]),  .bi(1'b0), .d(nb_lo_w),  .bo(nb_bo16_w));
	am_sub #(.W(16)) u_nb_hi0 (.a(16'd0),       .b(nb_b[31:16]), .bi(1'b0), .d(nb_hi0_w), .bo(nb_hi0_bo_unused));
	am_sub #(.W(16)) u_nb_hi1 (.a(16'd0),       .b(nb_b[31:16]), .bi(1'b1), .d(nb_hi1_w), .bo(nb_hi1_bo_unused));

	am_add #(.W(6)) u_step (.a(step), .b(6'd0), .ci(1'b1), .s(step_next), .co(sn_co_unused));
	wire trial_pos, trial_pos_lo, trial_pos_hi;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b01)) u_tpos  (.I0(d0_msb), .O(trial_pos));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b01)) u_tpos0 (.I0(d0_msb), .O(trial_pos_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b01)) u_tpos1 (.I0(d0_msb), .O(trial_pos_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b01)) u_tpos  (.I0(d0_msb), .O(trial_pos));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b01)) u_tpos0 (.I0(d0_msb), .O(trial_pos_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b01)) u_tpos1 (.I0(d0_msb), .O(trial_pos_hi));
`else
	assign trial_pos    = !d0[32];
	assign trial_pos_lo = !d0[32];
	assign trial_pos_hi = !d0[32];
`endif

`ifdef SYNTH_KINTEX7
	wire [31:0] div_res = lb_zero_r ? (rop[1] ? la : 32'hFFFFFFFF) :
		rop[1] ? (neg_r ? neg_b : r[31:0]) :
		(neg_q ? d0[31:0] : q);
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [31:0] div_res = lb_zero_r ? (rop[1] ? la : 32'hFFFFFFFF) :
		rop[1] ? (neg_r ? neg_b : r[31:0]) :
		(neg_q ? d0[31:0] : q);
`else
	wire [31:0] div_res;
	genvar gdr_b;
	generate
		for (gdr_b = 0; gdr_b < 8; gdr_b = gdr_b + 1) begin : g_div_res_b
			assign div_res[gdr_b*4 +: 4] = lb_zero_rep[gdr_b] ? (rop1_rep_a[gdr_b] ? la[gdr_b*4 +: 4] : 4'hF) :
				rop1_rep_b[gdr_b] ? (neg_r_rep[gdr_b] ? neg_b[gdr_b*4 +: 4] : r[gdr_b*4 +: 4]) :
				(neg_q_rep[gdr_b] ? d0[gdr_b*4 +: 4] : q[gdr_b*4 +: 4]);
		end
	endgenerate
`endif

	/* Buffered control and index signals */
	/* Buffered control and index signals */
	wire [LW-1:0] first_a_b0, first_a_b1, first_a_b2, first_a_b3;
	wire [LW-1:0] first_b_b0, first_b_b1, first_b_b2, first_b_b3;
	wire [LW-1:0] after_a_b0, after_a_b1, after_a_b2, after_a_b3;
	wire [LW-1:0] after_b_b0, after_b_b1, after_b_b2, after_b_b3;
	genvar gbf;
	generate
		for (gbf = 0; gbf < LW; gbf = gbf + 1) begin : g_buf_sel
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_f_ab0 (.I0(first[gbf]), .O(first_a_b0[gbf]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_f_ab1 (.I0(first[gbf]), .O(first_a_b1[gbf]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_f_ab2 (.I0(first[gbf]), .O(first_a_b2[gbf]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_f_ab3 (.I0(first[gbf]), .O(first_a_b3[gbf]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_f_bb0 (.I0(first[gbf]), .O(first_b_b0[gbf]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_f_bb1 (.I0(first[gbf]), .O(first_b_b1[gbf]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_f_bb2 (.I0(first[gbf]), .O(first_b_b2[gbf]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_f_bb3 (.I0(first[gbf]), .O(first_b_b3[gbf]));

			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_a_ab0 (.I0(after_q_a0[gbf]), .O(after_a_b0[gbf]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_a_ab1 (.I0(after_q_a0[gbf]), .O(after_a_b1[gbf]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_a_ab2 (.I0(after_q_a1[gbf]), .O(after_a_b2[gbf]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_a_ab3 (.I0(after_q_a1[gbf]), .O(after_a_b3[gbf]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_a_bb0 (.I0(after_q_b0[gbf]), .O(after_b_b0[gbf]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_a_bb1 (.I0(after_q_b0[gbf]), .O(after_b_b1[gbf]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_a_bb2 (.I0(after_q_b1[gbf]), .O(after_b_b2[gbf]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_a_bb3 (.I0(after_q_b1[gbf]), .O(after_b_b3[gbf]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign first_a_b0[gbf] = first[gbf];
			assign first_a_b1[gbf] = first[gbf];
			assign first_a_b2[gbf] = first[gbf];
			assign first_a_b3[gbf] = first[gbf];
			assign first_b_b0[gbf] = first[gbf];
			assign first_b_b1[gbf] = first[gbf];
			assign first_b_b2[gbf] = first[gbf];
			assign first_b_b3[gbf] = first[gbf];

			assign after_a_b0[gbf] = after_q_a0[gbf];
			assign after_a_b1[gbf] = after_q_a0[gbf];
			assign after_a_b2[gbf] = after_q_a1[gbf];
			assign after_a_b3[gbf] = after_q_a1[gbf];
			assign after_b_b0[gbf] = after_q_b0[gbf];
			assign after_b_b1[gbf] = after_q_b0[gbf];
			assign after_b_b2[gbf] = after_q_b1[gbf];
			assign after_b_b3[gbf] = after_q_b1[gbf];
`else
			assign first_a_b0[gbf] = first[gbf];
			assign first_a_b1[gbf] = first[gbf];
			assign first_a_b2[gbf] = first[gbf];
			assign first_a_b3[gbf] = first[gbf];
			assign first_b_b0[gbf] = first[gbf];
			assign first_b_b1[gbf] = first[gbf];
			assign first_b_b2[gbf] = first[gbf];
			assign first_b_b3[gbf] = first[gbf];

			assign after_a_b0[gbf] = after_q_a0[gbf];
			assign after_a_b1[gbf] = after_q_a0[gbf];
			assign after_a_b2[gbf] = after_q_a1[gbf];
			assign after_a_b3[gbf] = after_q_a1[gbf];
			assign after_b_b0[gbf] = after_q_b0[gbf];
			assign after_b_b1[gbf] = after_q_b0[gbf];
			assign after_b_b2[gbf] = after_q_b1[gbf];
			assign after_b_b3[gbf] = after_q_b1[gbf];
`endif
		end
	endgenerate

	wire [LW-1:0] first_w = ~first_rev_n;
	wire [LW-1:0] first_w_li = first_w & {LW{en_post_div14[0]}};
	wire [NPHYS-1:0] first_1h_raw;
	generate
		if (NPHYS == 8) begin : g_f1h_8
			wire f1h_nz01 = x_mask[0] || x_mask[1];
			wire f1h_nz02 = f1h_nz01 || x_mask[2];
			wire f1h_lo   = f1h_nz02 || x_mask[3];
			wire f1h_hi4  = x_mask[4] || x_mask[5];
			wire f1h_hi5  = f1h_hi4  || x_mask[6];
			assign first_1h_raw[0] = x_mask[0];
			assign first_1h_raw[1] = x_mask[1] && !x_mask[0];
			assign first_1h_raw[2] = x_mask[2] && !f1h_nz01;
			assign first_1h_raw[3] = x_mask[3] && !f1h_nz02;
			assign first_1h_raw[4] = x_mask[4] && !f1h_lo;
			assign first_1h_raw[5] = x_mask[5] && !f1h_lo && !x_mask[4];
			assign first_1h_raw[6] = x_mask[6] && !f1h_lo && !f1h_hi4;
			assign first_1h_raw[7] = x_mask[7] && !f1h_lo && !f1h_hi5;
		end else begin : g_f1h_n
			genvar gf1;
			assign first_1h_raw[0] = x_mask[0];
			for (gf1 = 1; gf1 < NPHYS; gf1 = gf1 + 1) begin : g_f1h_bit
				assign first_1h_raw[gf1] = x_mask[gf1] && !(|x_mask[gf1-1:0]);
			end
		end
	endgenerate
	wire [NPHYS-1:0] first_1h_a = first_1h_raw & {NPHYS{en_post_div14[1]}};
	wire [NPHYS-1:0] first_1h_b = first_1h_raw & {NPHYS{en_post_div14[2]}};
	wire cur_load_raw_a0 = (st_idle_rep[4] && mine && first_nz) || (st_div_rep[4] && step_ph_e && s_end_cur && after_nz_qa0);
	wire cur_load_raw_a1 = (st_idle_rep[5] && mine && first_nz) || (st_div_rep[5] && step_ph_e && s_end_cur && after_nz_qa1);
	wire cur_load_raw_b0 = (st_idle_rep[6] && mine && first_nz) || (st_div_rep[6] && step_ph_e && s_end_cur && after_nz_qb0);
	wire cur_load_raw_b1 = (st_idle_rep[7] && mine && first_nz) || (st_div_rep[7] && step_ph_e && s_end_cur && after_nz_qb1);
	wire cur_load_raw = cur_load_raw_a0;
	wire idle_sel_raw = st_idle_rep[4];

`ifdef SYNTH_KINTEX7
	wire cur_load_ab0, cur_load_ab1, cur_load_ab2, cur_load_ab3;
	wire cur_load_bb0, cur_load_bb1, cur_load_bb2, cur_load_bb3;
	wire idle_sel_ab0, idle_sel_ab1, idle_sel_ab2, idle_sel_ab3;
	wire idle_sel_bb0, idle_sel_bb1, idle_sel_bb2, idle_sel_bb3;
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_cl_ab0 (.I0(cur_load_raw), .O(cur_load_ab0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_cl_ab1 (.I0(cur_load_raw), .O(cur_load_ab1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_cl_ab2 (.I0(cur_load_raw), .O(cur_load_ab2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_cl_ab3 (.I0(cur_load_raw), .O(cur_load_ab3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_cl_bb0 (.I0(cur_load_raw), .O(cur_load_bb0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_cl_bb1 (.I0(cur_load_raw), .O(cur_load_bb1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_cl_bb2 (.I0(cur_load_raw), .O(cur_load_bb2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_cl_bb3 (.I0(cur_load_raw), .O(cur_load_bb3));

	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_is_ab0 (.I0(idle_sel_raw), .O(idle_sel_ab0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_is_ab1 (.I0(idle_sel_raw), .O(idle_sel_ab1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_is_ab2 (.I0(idle_sel_raw), .O(idle_sel_ab2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_is_ab3 (.I0(idle_sel_raw), .O(idle_sel_ab3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_is_bb0 (.I0(idle_sel_raw), .O(idle_sel_bb0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_is_bb1 (.I0(idle_sel_raw), .O(idle_sel_bb1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_is_bb2 (.I0(idle_sel_raw), .O(idle_sel_bb2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_is_bb3 (.I0(idle_sel_raw), .O(idle_sel_bb3));

	reg [7:0] la_cur_b0, la_cur_b1, la_cur_b2, la_cur_b3;
	reg [7:0] lb_cur_b0, lb_cur_b1, lb_cur_b2, lb_cur_b3;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			la_cur_b0 <= 8'd0;
			la_cur_b1 <= 8'd0;
			la_cur_b2 <= 8'd0;
			la_cur_b3 <= 8'd0;
			lb_cur_b0 <= 8'd0;
			lb_cur_b1 <= 8'd0;
			lb_cur_b2 <= 8'd0;
			lb_cur_b3 <= 8'd0;
		end else begin
			if (cur_load_ab0)
				la_cur_b0 <= idle_sel_ab0 ? x_a[{first_a_b0, 5'd0} +: 8] : ra[{after_a_b0, 5'd0} +: 8];
			if (cur_load_ab1)
				la_cur_b1 <= idle_sel_ab1 ? x_a[{first_a_b1, 5'd8} +: 8] : ra[{after_a_b1, 5'd8} +: 8];
			if (cur_load_ab2)
				la_cur_b2 <= idle_sel_ab2 ? x_a[{first_a_b2, 5'd16} +: 8] : ra[{after_a_b2, 5'd16} +: 8];
			if (cur_load_ab3)
				la_cur_b3 <= idle_sel_ab3 ? x_a[{first_a_b3, 5'd24} +: 8] : ra[{after_a_b3, 5'd24} +: 8];

			if (cur_load_bb0)
				lb_cur_b0 <= idle_sel_bb0 ? x_b[{first_b_b0, 5'd0} +: 8] : rb[{after_b_b0, 5'd0} +: 8];
			if (cur_load_bb1)
				lb_cur_b1 <= idle_sel_bb1 ? x_b[{first_b_b1, 5'd8} +: 8] : rb[{after_b_b1, 5'd8} +: 8];
			if (cur_load_bb2)
				lb_cur_b2 <= idle_sel_bb2 ? x_b[{first_b_b2, 5'd16} +: 8] : rb[{after_b_b2, 5'd16} +: 8];
			if (cur_load_bb3)
				lb_cur_b3 <= idle_sel_bb3 ? x_b[{first_b_b3, 5'd24} +: 8] : rb[{after_b_b3, 5'd24} +: 8];
		end
	end
	assign la_cur_r = {la_cur_b3, la_cur_b2, la_cur_b1, la_cur_b0};
	assign lb_cur_r = {lb_cur_b3, lb_cur_b2, lb_cur_b1, lb_cur_b0};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire cur_load_ab0 = cur_load_raw, cur_load_ab1 = cur_load_raw, cur_load_ab2 = cur_load_raw, cur_load_ab3 = cur_load_raw;
	wire cur_load_bb0 = cur_load_raw, cur_load_bb1 = cur_load_raw, cur_load_bb2 = cur_load_raw, cur_load_bb3 = cur_load_raw;
	wire idle_sel_ab0 = idle_sel_raw, idle_sel_ab1 = idle_sel_raw, idle_sel_ab2 = idle_sel_raw, idle_sel_ab3 = idle_sel_raw;
	wire idle_sel_bb0 = idle_sel_raw, idle_sel_bb1 = idle_sel_raw, idle_sel_bb2 = idle_sel_raw, idle_sel_bb3 = idle_sel_raw;

	reg [7:0] la_cur_b0, la_cur_b1, la_cur_b2, la_cur_b3;
	reg [7:0] lb_cur_b0, lb_cur_b1, lb_cur_b2, lb_cur_b3;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			la_cur_b0 <= 8'd0;
			la_cur_b1 <= 8'd0;
			la_cur_b2 <= 8'd0;
			la_cur_b3 <= 8'd0;
			lb_cur_b0 <= 8'd0;
			lb_cur_b1 <= 8'd0;
			lb_cur_b2 <= 8'd0;
			lb_cur_b3 <= 8'd0;
		end else begin
			if (cur_load_ab0)
				la_cur_b0 <= idle_sel_ab0 ? x_a[{first_a_b0, 5'd0} +: 8] : ra[{after_a_b0, 5'd0} +: 8];
			if (cur_load_ab1)
				la_cur_b1 <= idle_sel_ab1 ? x_a[{first_a_b1, 5'd8} +: 8] : ra[{after_a_b1, 5'd8} +: 8];
			if (cur_load_ab2)
				la_cur_b2 <= idle_sel_ab2 ? x_a[{first_a_b2, 5'd16} +: 8] : ra[{after_a_b2, 5'd16} +: 8];
			if (cur_load_ab3)
				la_cur_b3 <= idle_sel_ab3 ? x_a[{first_a_b3, 5'd24} +: 8] : ra[{after_a_b3, 5'd24} +: 8];

			if (cur_load_bb0)
				lb_cur_b0 <= idle_sel_bb0 ? x_b[{first_b_b0, 5'd0} +: 8] : rb[{after_b_b0, 5'd0} +: 8];
			if (cur_load_bb1)
				lb_cur_b1 <= idle_sel_bb1 ? x_b[{first_b_b1, 5'd8} +: 8] : rb[{after_b_b1, 5'd8} +: 8];
			if (cur_load_bb2)
				lb_cur_b2 <= idle_sel_bb2 ? x_b[{first_b_b2, 5'd16} +: 8] : rb[{after_b_b2, 5'd16} +: 8];
			if (cur_load_bb3)
				lb_cur_b3 <= idle_sel_bb3 ? x_b[{first_b_b3, 5'd24} +: 8] : rb[{after_b_b3, 5'd24} +: 8];
		end
	end
	assign la_cur_r = {la_cur_b3, la_cur_b2, la_cur_b1, la_cur_b0};
	assign lb_cur_r = {lb_cur_b3, lb_cur_b2, lb_cur_b1, lb_cur_b0};
`else
	wire unused_cur_sel = &{1'b0, first_a_b0, first_a_b1, first_a_b2, first_a_b3,
		first_b_b0, first_b_b1, first_b_b2, first_b_b3,
		after_a_b0, after_a_b1, after_a_b2, after_a_b3,
		after_b_b0, after_b_b1, after_b_b2, after_b_b3};
	wire [NPHYS-1:0] f1h_a_b0, f1h_a_b1, f1h_a_b2, f1h_a_b3;
	wire [NPHYS-1:0] f1h_b_b0, f1h_b_b1, f1h_b_b2, f1h_b_b3;
	genvar gfb;
	generate
		for (gfb = 0; gfb < NPHYS; gfb = gfb + 1) begin : g_f1h_b
			assign f1h_a_b0[gfb] = first_1h_a[gfb] && en_post_div10[gfb & 15];
			assign f1h_a_b1[gfb] = first_1h_a[gfb] && en_post_div11[gfb & 15];
			assign f1h_a_b2[gfb] = first_1h_a[gfb] && en_post_div12[gfb & 15];
			assign f1h_a_b3[gfb] = first_1h_a[gfb] && en_post_div13[gfb & 15];
			assign f1h_b_b0[gfb] = first_1h_b[gfb] && en_post_div16[gfb & 15];
			assign f1h_b_b1[gfb] = first_1h_b[gfb] && en_post_div16[(8 + gfb) & 15];
			assign f1h_b_b2[gfb] = first_1h_b[gfb] && en_post_div14[(3 + gfb) & 15];
			assign f1h_b_b3[gfb] = first_1h_b[gfb] && en_post_div4[gfb & 15];
		end
	endgenerate
	genvar glc;
	generate
		for (glc = 0; glc < 16; glc = glc + 1) begin : g_cur_sl
			wire cur_load_a_s = ((glc < 8) ? cur_load_raw_a0 : cur_load_raw_a1) && en_post_div0[glc];
			wire cur_load_b_s = ((glc < 8) ? cur_load_raw_b0 : cur_load_raw_b1) && en_post_div15[glc];
			wire idle_sel_a_s = ((glc < 8) ? st_idle_rep[4] : st_idle_rep[5]) && en_post_div1[glc];
			wire idle_sel_b_s = ((glc < 8) ? st_idle_rep[6] : st_idle_rep[7]) && en_post_div4[8 + (glc % 8)];
			(* keep = "true" *) wire [LW-1:0] aa_s = ((glc < 4) ? after_q_a0 : (glc < 8) ? after_q_a1 : (glc < 12) ? after_q_a2 : after_q_a3) & {LW{en_post_div6[glc % 8]}};
			(* keep = "true" *) wire [LW-1:0] ab_s = ((glc < 4) ? after_q_b0 : (glc < 8) ? after_q_b1 : (glc < 12) ? after_q_b2 : after_q_b3) & {LW{en_post_div2[glc]}};
			wire [NPHYS-1:0] f1h_a0 = (glc < 4) ? f1h_a_b0 : (glc < 8) ? f1h_a_b1 : (glc < 12) ? f1h_a_b2 : f1h_a_b3;
			wire [NPHYS-1:0] f1h_b0 = (glc < 4) ? f1h_b_b0 : (glc < 8) ? f1h_b_b1 : (glc < 12) ? f1h_b_b2 : f1h_b_b3;
			reg [1:0] fx_a_sl, fx_b_sl;
			integer gxl;
			always @(*) begin
				fx_a_sl = 2'd0;
				fx_b_sl = 2'd0;
				for (gxl = 0; gxl < NPHYS; gxl = gxl + 1) begin
					if (f1h_a0[gxl]) fx_a_sl = x_a[gxl*32 + glc*2 +: 2];
					if (f1h_b0[gxl]) fx_b_sl = x_b[gxl*32 + glc*2 +: 2];
				end
			end
			(* shreg_extract = "no" *) reg [1:0] la_c_sl, lb_c_sl;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					la_c_sl <= 2'd0;
					lb_c_sl <= 2'd0;
				end else begin
					if (cur_load_a_s) begin
						la_c_sl[0] <= idle_sel_a_s ? fx_a_sl[0] : ra[{aa_s, glc[3:0], 1'b0}];
						la_c_sl[1] <= idle_sel_a_s ? fx_a_sl[1] : ra[{aa_s, glc[3:0], 1'b1}];
					end
					if (cur_load_b_s) begin
						lb_c_sl[0] <= idle_sel_b_s ? fx_b_sl[0] : rb[{ab_s, glc[3:0], 1'b0}];
						lb_c_sl[1] <= idle_sel_b_s ? fx_b_sl[1] : rb[{ab_s, glc[3:0], 1'b1}];
					end
				end
			end
			assign la_cur_r[glc*2 +: 2] = la_c_sl;
			assign lb_cur_r[glc*2 +: 2] = lb_c_sl;
		end
	endgenerate
`endif

	wire [3:0] idle_mine_g;
	genvar gimg;
	generate
		for (gimg = 0; gimg < 4; gimg = gimg + 1) begin : g_im_buf
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_im (.I0((st == IDLE) && mine), .O(idle_mine_g[gimg]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign idle_mine_g[gimg] = (st == IDLE) && mine;
`else
			assign idle_mine_g[gimg] = (st == IDLE) && mine && en_post_div3[gimg];
`endif
		end
	endgenerate

	genvar gdl, gdh;
	generate
	for (gdl = 0; gdl < NPHYS; gdl = gdl + 1) begin : g_div_lane
		wire idle_mine_sl = idle_mine_g[(gdl * 4) / NPHYS];
		wire rq_we_lane;
		wire step_ph_lane = (gdl < (NPHYS / 2)) ? step_ph_b : step_ph_c;
`ifdef SYNTH_KINTEX7
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rq_lane (.I0((st == DIV) && step_ph_lane && s_end && (li == gdl[LW-1:0])), .O(rq_we_lane));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign rq_we_lane = (st == DIV) && step_ph_lane && s_end && (li == gdl[LW-1:0]);
`else
		wire [LW-1:0] li_lane_sel = (gdl < 2) ? li_a0 : (gdl < 4) ? li_a1 : (gdl < 6) ? li_b0 : li_b1;
		wire st_div_l = st_div_rep[8 + ((gdl / 2) & 3)] && en_post_div4[(8 + gdl) & 15];
		assign rq_we_lane = st_div_l && step_ph_lane && ((gdl < 4) ? s_end_ctl0 : s_end_ctl1) && (li_lane_sel == gdl[LW-1:0]);
`endif
		for (gdh = 0; gdh < 2; gdh = gdh + 1) begin : g_div_half
			wire ra_we_b, rb_we_b, rq_clr_b, rq_we_b;
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ra_we  (.I0(idle_mine_sl), .O(ra_we_b));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rb_we  (.I0(idle_mine_sl), .O(rb_we_b));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rq_clr (.I0(idle_mine_sl), .O(rq_clr_b));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rq_we  (.I0(rq_we_lane), .O(rq_we_b));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign ra_we_b = idle_mine_sl;
			assign rb_we_b = idle_mine_sl;
			assign rq_clr_b = idle_mine_sl;
			assign rq_we_b = rq_we_lane;
`else
			assign ra_we_b  = idle_mine_sl && en_post_div0[(gdl % 2) * 4 + gdh];
			assign rb_we_b  = idle_mine_sl && en_post_div0[8 + (gdl % 2) * 4 + gdh];
			assign rq_clr_b = idle_mine_sl && en_post_div1[(gdl % 2) * 4 + gdh];
			assign rq_we_b  = rq_we_lane   && en_post_div5[(gdl * 2 + gdh) & 15];
`endif
			(* shreg_extract = "no" *) reg [15:0] ra_h_r, rb_h_r, rq_h_r;
			always @(posedge clk) begin
				if (ra_we_b)
					ra_h_r <= x_a[gdl*32 + gdh*16 +: 16];
				if (rb_we_b)
					rb_h_r <= x_b[gdl*32 + gdh*16 +: 16];
				if (rq_clr_b)
					rq_h_r <= 16'd0;
				else if (rq_we_b)
					rq_h_r <= div_res[gdh*16 +: 16];
			end
			assign ra[gdl*32 + gdh*16 +: 16] = ra_h_r;
			assign rb[gdl*32 + gdh*16 +: 16] = rb_h_r;
			assign rq[gdl*32 + gdh*16 +: 16] = rq_h_r;
		end
	end
	wire [1:0] la31_b, lb31_b;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_la31_0 (.I0(la[31]), .O(la31_b[0]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_la31_1 (.I0(la[31]), .O(la31_b[1]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_lb31_0 (.I0(lb[31]), .O(lb31_b[0]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_lb31_1 (.I0(lb[31]), .O(lb31_b[1]));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign la31_b[0] = la[31];
	assign la31_b[1] = la[31];
	assign lb31_b[0] = lb[31];
	assign lb31_b[1] = lb[31];
`else
	assign la31_b[0] = la[31];
	assign la31_b[1] = la[31];
	assign lb31_b[0] = lb[31];
	assign lb31_b[1] = lb[31];
`endif

	for (gdh = 0; gdh < 2; gdh = gdh + 1) begin : g_div_op
		wire sgn_la31_h, sgn_lb31_h;
`ifdef SYNTH_KINTEX7
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_sla (.I0(sgn && la31_b[gdh]), .O(sgn_la31_h));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_slb (.I0(sgn && lb31_b[gdh]), .O(sgn_lb31_h));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign sgn_la31_h = sgn && la31_b[gdh];
		assign sgn_lb31_h = sgn && lb31_b[gdh];
`else
		assign sgn_la31_h = sgn && la31_b[gdh];
		assign sgn_lb31_h = sgn && lb31_b[gdh];
`endif
		wire load_dn, load_dd, load_q, load_r;
		wire step_dn, step_q, step_r;
`ifdef SYNTH_KINTEX7
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_ldn (.I0((st == DIV) && step_ph_e && s_load), .O(load_dn));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_ldd (.I0((st == DIV) && step_ph_e && s_load), .O(load_dd));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_lq  (.I0((st == DIV) && step_ph_e && s_load), .O(load_q));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_lr  (.I0((st == DIV) && step_ph_e && s_load), .O(load_r));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_sdn (.I0((st == DIV) && step_ph_s && !s_load && !s_end), .O(step_dn));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_sq  (.I0((st == DIV) && step_ph_s && !s_load && !s_end), .O(step_q));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_sr  (.I0((st == DIV) && step_ph_s && !s_load && !s_end), .O(step_r));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign load_dn = (st == DIV) && step_ph_e && s_load;
		assign load_dd = (st == DIV) && step_ph_e && s_load;
		assign load_q = (st == DIV) && step_ph_e && s_load;
		assign load_r = (st == DIV) && step_ph_e && s_load;
		assign step_dn = (st == DIV) && step_ph_s && !s_load && !s_end;
		assign step_q = (st == DIV) && step_ph_s && !s_load && !s_end;
		assign step_r = (st == DIV) && step_ph_s && !s_load && !s_end;
`else
	wire sgn_la31_h0 = !((gdh == 0) ? rop0_a : rop0_c) && la31_b[gdh] && en_post_div8[9 + gdh * 2 + 0];
	wire sgn_la31_h1 = !((gdh == 0) ? rop0_b : rop0_d) && la31_b[gdh] && en_post_div8[9 + gdh * 2 + 1];
	wire sgn_lb31_h0 = !((gdh == 0) ? rop0_a : rop0_c) && lb31_b[gdh] && en_post_div8[13 + gdh];
	wire sgn_lb31_h1 = !((gdh == 0) ? rop0_b : rop0_d) && lb31_b[gdh] && ((gdh == 0) ? en_post_div8[15] : en_post_div9[7]);
	localparam integer OP_B = gdh * 14;
	(* dont_touch = "true" *) wire load_dn0_a = st_div_op_v[OP_B + 0]  && step_ph_op_v[OP_B + 0]  && s_load_op_v[OP_B + 0];
	(* dont_touch = "true" *) wire load_dn0_b = st_div_op_v[OP_B + 1]  && step_ph_op_v[OP_B + 1]  && s_load_op_v[OP_B + 1];
	(* dont_touch = "true" *) wire load_dn1_a = st_div_op_v[OP_B + 2]  && step_ph_op_v[OP_B + 2]  && s_load_op_v[OP_B + 2];
	(* dont_touch = "true" *) wire load_dn1_b = st_div_op_v[OP_B + 3]  && step_ph_op_v[OP_B + 3]  && s_load_op_v[OP_B + 3];
	(* dont_touch = "true" *) wire step_dn0_a = st_div_op_v[OP_B + 0]  && step_ph_op_v[OP_B + 0]  && !s_load_op_v[OP_B + 0] && !s_end_op_v[OP_B + 0];
	(* dont_touch = "true" *) wire step_dn0_b = st_div_op_v[OP_B + 1]  && step_ph_op_v[OP_B + 1]  && !s_load_op_v[OP_B + 1] && !s_end_op_v[OP_B + 1];
	(* dont_touch = "true" *) wire step_dn1_a = st_div_op_v[OP_B + 2]  && step_ph_op_v[OP_B + 2]  && !s_load_op_v[OP_B + 2] && !s_end_op_v[OP_B + 2];
	(* dont_touch = "true" *) wire step_dn1_b = st_div_op_v[OP_B + 3]  && step_ph_op_v[OP_B + 3]  && !s_load_op_v[OP_B + 3] && !s_end_op_v[OP_B + 3];
	(* dont_touch = "true" *) wire load_dd0   = st_div_op_v[OP_B + 4]  && step_ph_op_v[OP_B + 4]  && s_load_op_v[OP_B + 4];
	(* dont_touch = "true" *) wire load_dd1   = st_div_op_v[OP_B + 5]  && step_ph_op_v[OP_B + 5]  && s_load_op_v[OP_B + 5];
	(* dont_touch = "true" *) wire load_q0_a  = st_div_op_v[OP_B + 6]  && step_ph_op_v[OP_B + 6]  && s_load_op_v[OP_B + 6];
	(* dont_touch = "true" *) wire load_q0_b  = st_div_op_v[OP_B + 7]  && step_ph_op_v[OP_B + 7]  && s_load_op_v[OP_B + 7];
	(* dont_touch = "true" *) wire load_q1_a  = st_div_op_v[OP_B + 8]  && step_ph_op_v[OP_B + 8]  && s_load_op_v[OP_B + 8];
	(* dont_touch = "true" *) wire load_q1_b  = st_div_op_v[OP_B + 9]  && step_ph_op_v[OP_B + 9]  && s_load_op_v[OP_B + 9];
	(* dont_touch = "true" *) wire step_q0_a  = st_div_op_v[OP_B + 6]  && step_ph_op_v[OP_B + 6]  && !s_load_op_v[OP_B + 6] && !s_end_op_v[OP_B + 6];
	(* dont_touch = "true" *) wire step_q0_b  = st_div_op_v[OP_B + 7]  && step_ph_op_v[OP_B + 7]  && !s_load_op_v[OP_B + 7] && !s_end_op_v[OP_B + 7];
	(* dont_touch = "true" *) wire step_q1_a  = st_div_op_v[OP_B + 8]  && step_ph_op_v[OP_B + 8]  && !s_load_op_v[OP_B + 8] && !s_end_op_v[OP_B + 8];
	(* dont_touch = "true" *) wire step_q1_b  = st_div_op_v[OP_B + 9]  && step_ph_op_v[OP_B + 9]  && !s_load_op_v[OP_B + 9] && !s_end_op_v[OP_B + 9];
	(* dont_touch = "true" *) wire load_r0_a  = st_div_op_v[OP_B + 10] && step_ph_op_v[OP_B + 10] && s_load_op_v[OP_B + 10];
	(* dont_touch = "true" *) wire load_r0_b  = st_div_op_v[OP_B + 11] && step_ph_op_v[OP_B + 11] && s_load_op_v[OP_B + 11];
	(* dont_touch = "true" *) wire load_r1_a  = st_div_op_v[OP_B + 12] && step_ph_op_v[OP_B + 12] && s_load_op_v[OP_B + 12];
	(* dont_touch = "true" *) wire load_r1_b  = st_div_op_v[OP_B + 13] && step_ph_op_v[OP_B + 13] && s_load_op_v[OP_B + 13];
	(* dont_touch = "true" *) wire step_r0_a  = st_div_op_v[OP_B + 10] && step_ph_op_v[OP_B + 10] && !s_load_op_v[OP_B + 10] && !s_end_op_v[OP_B + 10];
	(* dont_touch = "true" *) wire step_r0_b  = st_div_op_v[OP_B + 11] && step_ph_op_v[OP_B + 11] && !s_load_op_v[OP_B + 11] && !s_end_op_v[OP_B + 11];
	(* dont_touch = "true" *) wire step_r1_a  = st_div_op_v[OP_B + 12] && step_ph_op_v[OP_B + 12] && !s_load_op_v[OP_B + 12] && !s_end_op_v[OP_B + 12];
	(* dont_touch = "true" *) wire step_r1_b  = st_div_op_v[OP_B + 13] && step_ph_op_v[OP_B + 13] && !s_load_op_v[OP_B + 13] && !s_end_op_v[OP_B + 13];
`endif
`ifdef SYNTH_KINTEX7
		always @(posedge clk) begin
			if (load_dn)
				dn[gdh*16 +: 16] <= sgn_la31_h ? d0[gdh*16 +: 16] : la[gdh*16 +: 16];
			else if (step_dn) begin
				if (gdh == 0)
					dn[15:0] <= {dn[14:0], 1'b0};
				else
					dn[31:16] <= dn[30:15];
			end
		end
		always @(posedge clk) begin
			if (load_dd)
				dd[gdh*16 +: 16] <= sgn_lb31_h ? neg_b[gdh*16 +: 16] : lb[gdh*16 +: 16];
		end
		always @(posedge clk) begin
			if (load_q)
				q[gdh*16 +: 16] <= 16'd0;
			else if (step_q) begin
				if (gdh == 0)
					q[15:0] <= {q[14:0], trial_pos};
				else
					q[31:16] <= q[30:15];
			end
		end
		always @(posedge clk) begin
			if (load_r)
				r[gdh*16 +: 16] <= 16'd0;
			else if (step_r) begin
				if (gdh == 0)
					r[15:0] <= trial_pos_lo ? d0[15:0] : {r[14:0], dn[31]};
				else
					r[31:16] <= trial_pos_hi ? d0[31:16] : r[30:15];
			end
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		always @(posedge clk) begin
			if (load_dn)
				dn[gdh*16 +: 16] <= sgn_la31_h ? d0[gdh*16 +: 16] : la[gdh*16 +: 16];
			else if (step_dn) begin
				if (gdh == 0)
					dn[15:0] <= {dn[14:0], 1'b0};
				else
					dn[31:16] <= dn[30:15];
			end
		end
		always @(posedge clk) begin
			if (load_dd)
				dd[gdh*16 +: 16] <= sgn_lb31_h ? neg_b[gdh*16 +: 16] : lb[gdh*16 +: 16];
		end
		always @(posedge clk) begin
			if (load_q)
				q[gdh*16 +: 16] <= 16'd0;
			else if (step_q) begin
				if (gdh == 0)
					q[15:0] <= {q[14:0], trial_pos};
				else
					q[31:16] <= q[30:15];
			end
		end
		always @(posedge clk) begin
			if (load_r)
				r[gdh*16 +: 16] <= 16'd0;
			else if (step_r) begin
				if (gdh == 0)
					r[15:0] <= trial_pos_lo ? d0[15:0] : {r[14:0], dn[31]};
				else
					r[31:16] <= trial_pos_hi ? d0[31:16] : r[30:15];
			end
		end
`else
		always @(posedge clk) begin
			if (load_dn0_a)
				dn[gdh*16 +: 4]     <= sgn_la31_h0 ? d0[gdh*16 +: 4]     : la[gdh*16 +: 4];
			else if (step_dn0_a)
				dn[gdh*16 +: 4]     <= (gdh == 0) ? {dn[2:0], 1'b0} : dn[18:15];
			if (load_dn0_b)
				dn[gdh*16 + 4 +: 4] <= sgn_la31_h0 ? d0[gdh*16 + 4 +: 4] : la[gdh*16 + 4 +: 4];
			else if (step_dn0_b)
				dn[gdh*16 + 4 +: 4] <= (gdh == 0) ? dn[6:3] : dn[22:19];
			if (load_dn1_a)
				dn[gdh*16 + 8 +: 4] <= sgn_la31_h1 ? d0[gdh*16 + 8 +: 4] : la[gdh*16 + 8 +: 4];
			else if (step_dn1_a)
				dn[gdh*16 + 8 +: 4] <= (gdh == 0) ? dn[10:7] : dn[26:23];
			if (load_dn1_b)
				dn[gdh*16 + 12 +: 4] <= sgn_la31_h1 ? d0[gdh*16 + 12 +: 4] : la[gdh*16 + 12 +: 4];
			else if (step_dn1_b)
				dn[gdh*16 + 12 +: 4] <= (gdh == 0) ? dn[14:11] : dn[30:27];
		end
		always @(posedge clk) begin
			if (load_dd0)
				dd[gdh*16 +: 8]     <= sgn_lb31_h0 ? neg_b[gdh*16 +: 8]     : lb[gdh*16 +: 8];
			if (load_dd1)
				dd[gdh*16 + 8 +: 8] <= sgn_lb31_h1 ? neg_b[gdh*16 + 8 +: 8] : lb[gdh*16 + 8 +: 8];
		end
		always @(posedge clk) begin
			if (load_q0_a)
				q[gdh*16 +: 4]     <= 4'd0;
			else if (step_q0_a)
				q[gdh*16 +: 4]     <= (gdh == 0) ? {q[2:0], trial_pos} : q[18:15];
			if (load_q0_b)
				q[gdh*16 + 4 +: 4] <= 4'd0;
			else if (step_q0_b)
				q[gdh*16 + 4 +: 4] <= (gdh == 0) ? q[6:3] : q[22:19];
			if (load_q1_a)
				q[gdh*16 + 8 +: 4] <= 4'd0;
			else if (step_q1_a)
				q[gdh*16 + 8 +: 4] <= (gdh == 0) ? q[10:7] : q[26:23];
			if (load_q1_b)
				q[gdh*16 + 12 +: 4] <= 4'd0;
			else if (step_q1_b)
				q[gdh*16 + 12 +: 4] <= (gdh == 0) ? q[14:11] : q[30:27];
		end
		wire tpos_b0a = !d0[32] && en_post_div7[2 + gdh * 2 + 0];
		wire tpos_b0b = !d0[32] && en_post_div14[11 + gdh * 2 + 0];
		wire tpos_b1a = !d0[32] && en_post_div7[2 + gdh * 2 + 1];
		wire tpos_b1b = !d0[32] && en_post_div14[11 + gdh * 2 + 1];
		always @(posedge clk) begin
			if (load_r0_a)
				r[gdh*16 +: 4]     <= 4'd0;
			else if (step_r0_a)
				r[gdh*16 +: 4]     <= tpos_b0a ? d0[gdh*16 +: 4]     : ((gdh == 0) ? {r[2:0], dn[31]} : r[18:15]);
			if (load_r0_b)
				r[gdh*16 + 4 +: 4] <= 4'd0;
			else if (step_r0_b)
				r[gdh*16 + 4 +: 4] <= tpos_b0b ? d0[gdh*16 + 4 +: 4] : ((gdh == 0) ? r[6:3] : r[22:19]);
			if (load_r1_a)
				r[gdh*16 + 8 +: 4] <= 4'd0;
			else if (step_r1_a)
				r[gdh*16 + 8 +: 4] <= tpos_b1a ? d0[gdh*16 + 8 +: 4] : ((gdh == 0) ? r[10:7] : r[26:23]);
			if (load_r1_b)
				r[gdh*16 + 12 +: 4] <= 4'd0;
			else if (step_r1_b)
				r[gdh*16 + 12 +: 4] <= tpos_b1b ? d0[gdh*16 + 12 +: 4] : ((gdh == 0) ? r[14:11] : r[30:27]);
		end
`endif
	end
	endgenerate

	wire rst_p = !rst_n;
	wire idle_mine_rm;
	wire idle_mine_ctl1, idle_mine_ctl1b, idle_mine_ctl1c, idle_mine_ctl2;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_im_rm (.I0((st == IDLE) && mine), .O(idle_mine_rm));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_im_c1 (.I0((st == IDLE) && mine), .O(idle_mine_ctl1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_im_c2 (.I0((st == IDLE) && mine), .O(idle_mine_ctl2));
	assign idle_mine_ctl1b = idle_mine_ctl1;
	assign idle_mine_ctl1c = idle_mine_ctl1;
`elsif SYNTH_KINTEX_ULTRASCALE
	assign idle_mine_rm = (st == IDLE) && mine;
	assign idle_mine_ctl1 = (st == IDLE) && mine;
	assign idle_mine_ctl1b = idle_mine_ctl1;
	assign idle_mine_ctl1c = idle_mine_ctl1;
	assign idle_mine_ctl2 = (st == IDLE) && mine;
`else
	assign idle_mine_rm    = st_idle_rep[0] && mine && en_post_div3[0];
	assign idle_mine_ctl1  = st_idle_rep[0] && mine && en_post_div3[1];
	assign idle_mine_ctl1b = st_idle_rep[1] && mine && en_post_div8[7];
	assign idle_mine_ctl1c = st_idle_rep[1] && mine && en_post_div8[8];
	assign idle_mine_ctl2  = st_idle_rep[0] && mine && en_post_div3[2];
`endif

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			rm <= {NPHYS{1'b0}};
			en_post_div0 <= 16'd0;
			en_post_div1 <= 16'd0;
			en_post_div2 <= 16'd0;
			en_post_div3 <= 16'd0;
			en_post_div4 <= 16'd0;
			en_post_div5 <= 16'd0;
			en_post_div6 <= 16'd0;
			en_post_div7 <= 16'd0;
			en_post_div8 <= 16'd0;
			en_post_div9 <= 16'd0;
			en_post_div10 <= 16'd0;
			en_post_div11 <= 16'd0;
			en_post_div12 <= 16'd0;
			en_post_div13 <= 16'd0;
			en_post_div14 <= 16'd0;
			en_post_div15 <= 16'd0;
			en_post_div16 <= 16'd0;
			rop0_a <= 1'b0; rop0_b <= 1'b0; rop0_c <= 1'b0; rop0_d <= 1'b0;
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
			rop1_rep_a  <= 8'd0;
			rop1_rep_b  <= 8'd0;
			rm_a0 <= {NPHYS{1'b0}};
			rm_a1 <= {NPHYS{1'b0}};
			rm_b0 <= {NPHYS{1'b0}};
			rm_b1 <= {NPHYS{1'b0}};
`endif
			rop <= 2'd0;
			rrd <= 7'd0;
			rwarp <= {WARP_W{1'b0}};
			rgrp <= {GRP_W{1'b0}};
			rlast <= 1'b0;
			rsbe <= {(SBE_W+1){1'b0}};
		end else begin
			en_post_div0 <= 16'hFFFF;
			en_post_div1 <= 16'hFFFF;
			en_post_div2 <= 16'hFFFF;
			en_post_div3 <= 16'hFFFF;
			en_post_div4 <= 16'hFFFF;
			en_post_div5 <= 16'hFFFF;
			en_post_div6 <= 16'hFFFF;
			en_post_div7 <= 16'hFFFF;
			en_post_div8 <= 16'hFFFF;
			en_post_div9 <= 16'hFFFF;
			en_post_div10 <= 16'hFFFF;
			en_post_div11 <= 16'hFFFF;
			en_post_div12 <= 16'hFFFF;
			en_post_div13 <= 16'hFFFF;
			en_post_div14 <= 16'hFFFF;
			en_post_div15 <= 16'hFFFF;
			en_post_div16 <= 16'hFFFF;
			if (idle_mine_rm)
				rm <= x_mask[NPHYS-1:0];
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
			if (st_idle_rep[2] && mine && en_post_div3[3]) rm_a0 <= x_mask[NPHYS-1:0];
			if (st_idle_rep[2] && mine && en_post_div3[4]) rm_a1 <= x_mask[NPHYS-1:0];
			if (st_idle_rep[2] && mine && en_post_div3[5]) rm_b0 <= x_mask[NPHYS-1:0];
			if (st_idle_rep[2] && mine && en_post_div3[6]) rm_b1 <= x_mask[NPHYS-1:0];
`endif
			if (idle_mine_ctl1) begin
				rop <= x_uop[ATG_UOP_OP +: 2];
				rop0_a <= x_uop[ATG_UOP_OP];
				rop0_b <= x_uop[ATG_UOP_OP];
				rop0_c <= x_uop[ATG_UOP_OP];
				rop0_d <= x_uop[ATG_UOP_OP];
				rrd <= x_uop[ATG_UOP_RD +: 7];
			end
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
			if (idle_mine_ctl1b)
				rop1_rep_a <= {8{x_uop[ATG_UOP_OP + 1]}};
			if (idle_mine_ctl1c)
				rop1_rep_b <= {8{x_uop[ATG_UOP_OP + 1]}};
`endif
			if (idle_mine_ctl2) begin
				rwarp <= x_warp;
				rgrp <= x_grp;
				rlast <= x_last;
				rsbe <= x_sbe;
			end
		end
	end

	wire [11:0] div_ph0_ce;
	genvar gdph;
	generate
		for (gdph = 0; gdph < 12; gdph = gdph + 1) begin : g_dph_ce
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_dph (.I0((st == DIV) && !step_ph_d), .O(div_ph0_ce[gdph]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign div_ph0_ce[gdph] = (st == DIV) && !step_ph_d;
`else
			assign div_ph0_ce[gdph] = st_div_rep[3] && !step_ph_d && en_post_div5[gdph];
`endif
		end
	endgenerate

	always @(posedge clk) begin
		if (div_ph0_ce[0])  d0_lo_r[7:0]   <= d0_lo_w[7:0];
		if (div_ph0_ce[1])  d0_lo_r[15:8]  <= d0_lo_w[15:8];
		if (div_ph0_ce[2])  d0_hi0_r[8:0]  <= d0_hi0_w[8:0];
		if (div_ph0_ce[3])  d0_hi0_r[16:9] <= d0_hi0_w[16:9];
		if (div_ph0_ce[4])  d0_hi1_r[8:0]  <= d0_hi1_w[8:0];
		if (div_ph0_ce[5])  d0_hi1_r[16:9] <= d0_hi1_w[16:9];
		if (div_ph0_ce[6])  nb_lo_r[7:0]   <= nb_lo_w[7:0];
		if (div_ph0_ce[7])  nb_lo_r[15:8]  <= nb_lo_w[15:8];
		if (div_ph0_ce[8])  nb_hi0_r[7:0]  <= nb_hi0_w[7:0];
		if (div_ph0_ce[9])  nb_hi0_r[15:8] <= nb_hi0_w[15:8];
		if (div_ph0_ce[10]) nb_hi1_r[7:0]  <= nb_hi1_w[7:0];
		if (div_ph0_ce[11]) nb_hi1_r[15:8] <= nb_hi1_w[15:8];
	end

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st <= IDLE;
			st_idle_rep  <= 8'hFF;
			st_ret_rep   <= 2'd0;
			st_div_rep   <= 12'd0;
`ifndef SYNTH_KINTEX7
			st_div_op_v  <= 28'd0;
			step_ph_op_v <= 28'd0;
			s_load_op_v  <= 28'hFFFFFFF;
			s_end_op_v   <= 28'd0;
`endif
			li <= {LW{1'b0}};
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
			li_a0 <= {LW{1'b0}};
			li_a1 <= {LW{1'b0}};
			li_b0 <= {LW{1'b0}};
			li_b1 <= {LW{1'b0}};
`endif
			after_q_a0 <= {LW{1'b0}};
			after_q_a1 <= {LW{1'b0}};
			after_q_b0 <= {LW{1'b0}};
			after_q_b1 <= {LW{1'b0}};
			after_q_a2 <= {LW{1'b0}};
			after_q_a3 <= {LW{1'b0}};
			after_q_b2 <= {LW{1'b0}};
			after_q_b3 <= {LW{1'b0}};
			after_nz_q <= 1'b0;
			after_nz_q_li <= 1'b0;
			after_nz_qa0 <= 1'b0;
			after_nz_qa1 <= 1'b0;
			after_nz_qb0 <= 1'b0;
			after_nz_qb1 <= 1'b0;
			step <= 6'd0;
			s_load_r <= 1'b1; s_load_r2 <= 1'b1; s_load_r3 <= 1'b1; s_load_r4 <= 1'b1; s_load_r5 <= 1'b1;
			s_end_r  <= 1'b0; s_end_r2  <= 1'b0;
			s_load_d0a_v <= 8'hFF; s_load_d0b_v <= 8'hFF; s_load_nb_v <= 8'hFF;
			s_load_ctl0  <= 1'b1;  s_load_ctl1  <= 1'b1;  s_load_ctl2 <= 1'b1; s_load_ctl3 <= 1'b1; s_load_cur  <= 1'b1;
			s_end_d0a_v  <= 8'd0;  s_end_d0b_v  <= 8'd0;
			s_end_ctl0   <= 1'b0;  s_end_ctl1   <= 1'b0;  s_end_ctl2  <= 1'b0; s_end_ctl3  <= 1'b0; s_end_cur   <= 1'b0;
			neg_q_rep   <= 8'd0;
			neg_r_rep   <= 8'd0;
			lb_zero_rep <= 8'd0;
			step_ph  <= 1'b0;
			step_ph_b <= 1'b0;
			step_ph_c <= 1'b0;
			step_ph_d <= 1'b0;
			step_ph_s <= 1'b0;
			step_ph_f0 <= 1'b0; step_ph_f1 <= 1'b0; step_ph_f2 <= 1'b0;
			step_ph_f3 <= 1'b0; step_ph_f4 <= 1'b0; step_ph_f4b <= 1'b0; step_ph_f5 <= 1'b0; step_ph_f5b <= 1'b0; step_ph_f5c <= 1'b0;
			d0_bo16_r0 <= 1'b0;
			d0_bo16_r1 <= 1'b0;
			d0_bo16_r2 <= 1'b0;
			d0_bo16_r3 <= 1'b0;
			d0_bo16_r4 <= 1'b0;
			nb_bo16_r0 <= 1'b0;
			nb_bo16_r1 <= 1'b0;
			nb_bo16_r2 <= 1'b0;
			nb_bo16_r3 <= 1'b0;
			r32 <= 1'b0;
			neg_q <= 1'b0;
			neg_r <= 1'b0;
			lb_zero_r <= 1'b0;
		end else begin
			if (st_idle_rep[0] && mine && en_post_div7[6]) begin
				s_load_d0a_v <= 8'hFF; s_load_ctl0 <= 1'b1; s_load_ctl2 <= 1'b1;
			end else if (st_div_rep[0] && step_ph_f0 && s_load_ctl0) begin
				s_load_d0a_v <= 8'd0;  s_load_ctl0 <= 1'b0; s_load_ctl2 <= 1'b0;
			end else if (st_div_rep[0] && step_ph_f0 && !s_load_r4 && s_end_r) begin
				s_load_d0a_v <= 8'hFF; s_load_ctl0 <= 1'b1; s_load_ctl2 <= 1'b1;
			end
`ifndef SYNTH_KINTEX7
			if (st_idle_rep[4] && mine && en_post_div15[1])
				s_load_op_v[13:0] <= 14'h3FFF;
			else if (st_div_rep[4] && step_ph_f0 && s_load_ctl0)
				s_load_op_v[13:0] <= 14'd0;
			else if (st_div_rep[4] && step_ph_f0 && !s_load_r4 && s_end_r)
				s_load_op_v[13:0] <= 14'h3FFF;
			if (st_idle_rep[5] && mine && en_post_div15[2])
				s_load_op_v[27:14] <= 14'h3FFF;
			else if (st_div_rep[5] && step_ph_f0 && s_load_ctl0)
				s_load_op_v[27:14] <= 14'd0;
			else if (st_div_rep[5] && step_ph_f0 && !s_load_r4 && s_end_r)
				s_load_op_v[27:14] <= 14'h3FFF;
`endif
			if (st_idle_rep[0] && mine && en_post_div7[7]) begin
				s_load_d0b_v <= 8'hFF; s_load_ctl1 <= 1'b1; s_load_ctl3 <= 1'b1;
			end else if (st_div_rep[9] && step_ph_f1 && s_load_ctl1) begin
				s_load_d0b_v <= 8'd0;  s_load_ctl1 <= 1'b0; s_load_ctl3 <= 1'b0;
			end else if (st_div_rep[9] && step_ph_f1 && !s_load_r4 && s_end_r) begin
				s_load_d0b_v <= 8'hFF; s_load_ctl1 <= 1'b1; s_load_ctl3 <= 1'b1;
			end
			if (st_idle_rep[1] && mine && en_post_div7[8]) begin
				s_load_nb_v <= 8'hFF; s_load_cur <= 1'b1;
				s_end_ctl0  <= 1'b0;  s_end_ctl1 <= 1'b0; s_end_ctl2 <= 1'b0; s_end_ctl3 <= 1'b0;
			end else if (st_div_rep[1] && step_ph_f2 && s_load_cur) begin
				s_load_nb_v <= 8'd0; s_load_cur <= 1'b0;
				s_end_ctl0  <= 1'b0; s_end_ctl1 <= 1'b0; s_end_ctl2 <= 1'b0; s_end_ctl3 <= 1'b0;
			end else if (st_div_rep[1] && step_ph_f2 && !s_load_r2 && !s_end_r && (step == 6'd32)) begin
				s_end_ctl0 <= 1'b1; s_end_ctl1 <= 1'b1; s_end_ctl2 <= 1'b1; s_end_ctl3 <= 1'b1;
			end else if (st_div_rep[1] && step_ph_f2 && !s_load_r2 && s_end_r) begin
				s_load_nb_v <= 8'hFF; s_load_cur <= 1'b1;
				s_end_ctl0  <= 1'b0;  s_end_ctl1 <= 1'b0; s_end_ctl2 <= 1'b0; s_end_ctl3 <= 1'b0;
			end
`ifndef SYNTH_KINTEX7
			if (st_idle_rep[6] && mine && en_post_div15[3])
				s_end_op_v[13:0] <= 14'd0;
			else if (st_div_rep[6] && step_ph_f2 && s_load_cur)
				s_end_op_v[13:0] <= 14'd0;
			else if (st_div_rep[6] && step_ph_f2 && !s_load_r2 && !s_end_r && (step == 6'd32))
				s_end_op_v[13:0] <= 14'h3FFF;
			else if (st_div_rep[6] && step_ph_f2 && !s_load_r2 && s_end_r)
				s_end_op_v[13:0] <= 14'd0;
			if (st_idle_rep[7] && mine && en_post_div15[4])
				s_end_op_v[27:14] <= 14'd0;
			else if (st_div_rep[7] && step_ph_f2 && s_load_cur)
				s_end_op_v[27:14] <= 14'd0;
			else if (st_div_rep[7] && step_ph_f2 && !s_load_r2 && !s_end_r && (step == 6'd32))
				s_end_op_v[27:14] <= 14'h3FFF;
			else if (st_div_rep[7] && step_ph_f2 && !s_load_r2 && s_end_r)
				s_end_op_v[27:14] <= 14'd0;
`endif
			if (st_idle_rep[1] && mine && en_post_div7[9]) begin
				s_end_d0a_v <= 8'd0; s_end_cur <= 1'b0;
			end else if (st_div_rep[1] && step_ph_f3 && s_load_r2) begin
				s_end_d0a_v <= 8'd0; s_end_cur <= 1'b0;
			end else if (st_div_rep[1] && step_ph_f3 && !s_load_r2 && !s_end_r2 && (step == 6'd32)) begin
				s_end_d0a_v <= 8'hFF; s_end_cur <= 1'b1;
			end else if (st_div_rep[1] && step_ph_f3 && !s_load_r2 && s_end_r2) begin
				s_end_d0a_v <= 8'd0; s_end_cur <= 1'b0;
			end
			if (st_idle_rep[2] && mine && en_post_div7[10]) begin
				s_end_d0b_v <= 8'd0; s_end_r <= 1'b0; s_end_r2 <= 1'b0;
			end else if (st_div_rep[2] && step_ph_f4 && s_load_r3) begin
				s_end_r <= 1'b0; s_end_r2 <= 1'b0; s_end_d0b_v <= 8'd0;
			end else if (st_div_rep[2] && step_ph_f4 && !s_load_r3 && !s_end_r2 && (step == 6'd32)) begin
				s_end_d0b_v <= 8'hFF; s_end_r <= 1'b1; s_end_r2 <= 1'b1;
			end else if (st_div_rep[2] && step_ph_f4 && !s_load_r3 && s_end_r2) begin
				s_end_r <= 1'b0; s_end_r2 <= 1'b0; s_end_d0b_v <= 8'd0;
			end
			if (st_div_rep[2] && !step_ph_f5 && en_post_div7[11]) begin
				d0_bo16_r0 <= d0_bo16_w;
				d0_bo16_r1 <= d0_bo16_w;
				d0_bo16_r2 <= d0_bo16_w;
				d0_bo16_r3 <= d0_bo16_w;
				d0_bo16_r4 <= d0_bo16_w;
				nb_bo16_r0 <= nb_bo16_w;
				nb_bo16_r1 <= nb_bo16_w;
				nb_bo16_r2 <= nb_bo16_w;
				nb_bo16_r3 <= nb_bo16_w;
			end
			if (st_div_rep[0] && step_ph_f5 && s_load_r3 && en_post_div7[12])
				neg_q_rep[3:0] <= {4{!rop0_a && (la31_b[0] ^ lb31_b[0])}};
			if (st_div_rep[1] && step_ph_f5 && s_load_r3 && en_post_div8[0]) begin
				neg_q_rep[7:4] <= {4{!rop0_b && (la31_b[1] ^ lb31_b[1])}};
				neg_q          <= !rop0_b && (la31_b[1] ^ lb31_b[1]);
			end
			if (st_div_rep[2] && step_ph_f5 && s_load_r3 && en_post_div7[13])
				neg_r_rep[3:0] <= {4{!rop0_c && la31_b[0]}};
			if (st_div_rep[3] && step_ph_f5 && s_load_r3 && en_post_div8[1]) begin
				neg_r_rep[7:4] <= {4{!rop0_d && la31_b[1]}};
				neg_r          <= !rop0_d && la31_b[1];
			end
			if (st_div_rep[0] && step_ph_f5 && s_load_r4 && en_post_div7[14])
				lb_zero_rep[3:0] <= {4{(lb == 32'd0)}};
			if (st_div_rep[1] && step_ph_f5 && s_load_r4 && en_post_div8[2]) begin
				lb_zero_rep[7:4] <= {4{(lb == 32'd0)}};
				lb_zero_r        <= (lb == 32'd0);
			end
			if (st_idle_rep[3] && mine && en_post_div8[3]) begin
				step <= 6'd0;
				s_load_r <= 1'b1; s_load_r2 <= 1'b1; s_load_r3 <= 1'b1; s_load_r4 <= 1'b1; s_load_r5 <= 1'b1;
				step_ph  <= 1'b0;
				step_ph_b <= 1'b0;
				step_ph_c <= 1'b0;
				step_ph_d <= 1'b0;
				step_ph_s <= 1'b0;
				step_ph_f0 <= 1'b0; step_ph_f1 <= 1'b0; step_ph_f2 <= 1'b0;
				step_ph_f3 <= 1'b0; step_ph_f4 <= 1'b0; step_ph_f4b <= 1'b0; step_ph_f5 <= 1'b0; step_ph_f5b <= 1'b0; step_ph_f5c <= 1'b0;
			end else if (st_div_rep[3] && en_post_div8[4]) begin
				if (!step_ph_f5) begin
					step_ph   <= 1'b1;
					step_ph_b <= 1'b1;
					step_ph_c <= 1'b1;
					step_ph_d <= 1'b1;
					step_ph_s <= 1'b1;
					step_ph_f0 <= 1'b1; step_ph_f1 <= 1'b1; step_ph_f2 <= 1'b1;
					step_ph_f3 <= 1'b1; step_ph_f4 <= 1'b1; step_ph_f4b <= 1'b1; step_ph_f5 <= 1'b1; step_ph_f5b <= 1'b1; step_ph_f5c <= 1'b1;
				end else begin
					step_ph <= 1'b0;
					step_ph_b <= 1'b0;
					step_ph_c <= 1'b0;
					step_ph_d <= 1'b0;
					step_ph_s <= 1'b0;
					step_ph_f0 <= 1'b0; step_ph_f1 <= 1'b0; step_ph_f2 <= 1'b0;
					step_ph_f3 <= 1'b0; step_ph_f4 <= 1'b0; step_ph_f4b <= 1'b0; step_ph_f5 <= 1'b0; step_ph_f5b <= 1'b0; step_ph_f5c <= 1'b0;
				end
			end
`ifndef SYNTH_KINTEX7
			if (st_idle_rep[6] && mine && en_post_div15[10])
				step_ph_op_v[13:0] <= 14'd0;
			else if (st_div_rep[6] && en_post_div15[11])
				step_ph_op_v[13:0] <= !step_ph_f4 ? 14'h3FFF : 14'd0;
			if (st_idle_rep[7] && mine && en_post_div15[12])
				step_ph_op_v[27:14] <= 14'd0;
			else if (st_div_rep[7] && en_post_div15[13])
				step_ph_op_v[27:14] <= !step_ph_f4b ? 14'h3FFF : 14'd0;
`endif
			if (st_div_rep[3] && step_ph_f5b && s_load_r5 && en_post_div8[5]) begin
				r32 <= 1'b0;
				step <= 6'd1;
				s_load_r <= 1'b0; s_load_r2 <= 1'b0; s_load_r3 <= 1'b0; s_load_r4 <= 1'b0; s_load_r5 <= 1'b0;
			end else if (st_div_rep[3] && step_ph_f5c && !s_load_r5 && !s_end_r2 && en_post_div8[6]) begin
				if (step == 6'd1) begin
`ifdef SYNTH_KINTEX7
					after_q_a0 <= ~after_rev_n;
					after_q_a1 <= ~after_rev_n;
					after_q_b0 <= ~after_rev_n;
					after_q_b1 <= ~after_rev_n;
`elsif SYNTH_KINTEX_ULTRASCALE
					after_q_a0 <= ~after_rev_n;
					after_q_a1 <= ~after_rev_n;
					after_q_b0 <= ~after_rev_n;
					after_q_b1 <= ~after_rev_n;
`else
					after_q_a0 <= after_a0;
					after_q_a1 <= after_a1;
					after_q_a2 <= after_a0;
					after_q_a3 <= after_a1;
					after_q_b0 <= after_b0;
					after_q_b1 <= after_b1;
					after_q_b2 <= after_b0;
					after_q_b3 <= after_b1;
`endif
					after_nz_q   <= after_nz;
					after_nz_q_li <= after_nz;
					after_nz_qa0 <= after_nz;
					after_nz_qa1 <= after_nz;
					after_nz_qb0 <= after_nz;
					after_nz_qb1 <= after_nz;
				end
				r32 <= trial_pos ? d0[32] : r[31];
				step <= step_next;
			end else if (st_div_rep[3] && step_ph_f5b && !s_load_r5 && s_end_r2 && en_post_div9[15]) begin
				step <= 6'd0;
				s_load_r <= 1'b1; s_load_r2 <= 1'b1; s_load_r3 <= 1'b1; s_load_r4 <= 1'b1; s_load_r5 <= 1'b1;
			end
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
			if (st_idle_rep[2] && mine && first_nz && en_post_div9[14]) begin
				li_a0 <= first_w_li;
				li_a1 <= first_w_li;
				li_b0 <= first_w_li;
				li_b1 <= first_w_li;
				st_div_rep[3:1] <= 3'h7;
			end
			if (st_div_rep[10] && step_ph_f3 && !s_load_r3 && s_end_r2 && after_nz_q_li && en_post_div16[8]) begin
				li_a0 <= after_q_a0;
				li_a1 <= after_q_a1;
			end
			if (st_div_rep[11] && step_ph_f3 && !s_load_r3 && s_end_r2 && after_nz_q_li && en_post_div16[7]) begin
				li_b0 <= after_q_b0;
				li_b1 <= after_q_b1;
			end
			if (st_idle_rep[4] && mine && en_post_div15[5]) begin
				st_idle_rep[7:4] <= 4'd0;
				if (!first_nz) begin
					st_ret_rep <= 2'h3;
				end else begin
					st_div_rep[7:4] <= 4'hF;
				end
			end
			if (st_idle_rep[5] && mine && first_nz && en_post_div15[6]) begin
				st_div_rep[11:8]  <= 4'hF;
				st_div_op_v[6:0]  <= 7'h7F;
			end
			if (st_idle_rep[6] && mine && first_nz && en_post_div16[9])
				st_div_op_v[13:7] <= 7'h7F;
			if (st_idle_rep[7] && mine && first_nz && en_post_div16[10])
				st_div_op_v[20:14] <= 7'h7F;
			if (st_idle_rep[3] && mine && first_nz && en_post_div16[11])
				st_div_op_v[27:21] <= 7'h7F;
			if (st_div_rep[8] && step_ph_f5 && !s_load_r5 && s_end_r2 && !after_nz_qa0 && en_post_div15[7]) begin
				st_div_rep[7:4] <= 4'd0;
				st_ret_rep      <= 2'h3;
			end
			if (st_div_rep[9] && step_ph_f5 && !s_load_r5 && s_end_r2 && !after_nz_qa1 && en_post_div15[8])
				st_div_op_v[6:0] <= 7'd0;
			if (st_div_rep[10] && step_ph_f5 && !s_load_r5 && s_end_r2 && !after_nz_qa0 && en_post_div16[12])
				st_div_op_v[13:7] <= 7'd0;
			if (st_div_rep[11] && step_ph_f5 && !s_load_r5 && s_end_r2 && !after_nz_qb0 && en_post_div16[13])
				st_div_op_v[20:14] <= 7'd0;
			if (st_div_rep[7] && step_ph_f5 && !s_load_r5 && s_end_r2 && !after_nz_qb1 && en_post_div16[14])
				st_div_op_v[27:21] <= 7'd0;
			if (st_div_rep[6] && step_ph_f5 && !s_load_r5 && s_end_r2 && !after_nz_qb0 && en_post_div16[15])
				st_div_rep[11:8] <= 4'd0;
			if (st_ret_rep[0] && l_ready && en_post_div15[9]) begin
				st_idle_rep[7:4] <= 4'hF;
				st_ret_rep       <= 2'd0;
			end
			if (st_idle_rep[3] && mine && en_post_div15[14])
				st_idle_rep[3:0] <= 4'd0;
			if (st_ret_rep[1] && l_ready && en_post_div15[15])
				st_idle_rep[3:0] <= 4'hF;
`endif
			case (st)
			IDLE: if (mine) begin
`ifdef SYNTH_KINTEX7
				st_idle_rep <= 8'd0;
`elsif SYNTH_KINTEX_ULTRASCALE
				st_idle_rep <= 8'd0;
`endif
				if (!first_nz) begin
					st <= RET;
					st_div_rep[0] <= 1'b0;
				end else begin
`ifdef SYNTH_KINTEX7
					li <= first[LW-1:0];
					st_div_rep <= 12'hFFF;
`elsif SYNTH_KINTEX_ULTRASCALE
					li <= first[LW-1:0];
					st_div_rep <= 12'hFFF;
`else
					li <= first_w_li;
					st_div_rep[0] <= 1'b1;
`endif
					st <= DIV;
				end
			end
			DIV: begin
				if (step_ph && !s_load_r && s_end_r) begin
					if (!after_nz_q) begin
						st <= RET;
`ifdef SYNTH_KINTEX7
						st_div_rep <= 12'd0;
`elsif SYNTH_KINTEX_ULTRASCALE
						st_div_rep <= 12'd0;
`else
						st_div_rep[3:0] <= 4'd0;
`endif
					end else begin
						li <= after_q_a0;
						st <= DIV;
					end
				end
			end
			default: if (l_ready) begin
				st <= IDLE;
`ifdef SYNTH_KINTEX7
				st_idle_rep <= 8'hFF;
				st_div_rep  <= 12'd0;
`elsif SYNTH_KINTEX_ULTRASCALE
				st_idle_rep <= 8'hFF;
				st_div_rep  <= 12'd0;
`else
				st_div_rep[3:0]  <= 4'd0;
`endif
			end
			endcase
		end
	end

	wire l_valid_buf;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_l_val (.I0(st == RET), .O(l_valid_buf));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign l_valid_buf = st == RET;
`else
	assign l_valid_buf = st == RET;
`endif
	assign l_valid = l_valid_buf;
	assign l_warp = rwarp;
	assign l_grp = rgrp;
	assign l_rd = rrd;
	assign l_data = rq;
	assign l_lanes = rm;
	assign l_wr = 1'b1;
	assign l_last = rlast;
	assign l_sbe = rsbe;
	assign l_cls = ATG_CLS_X;

	wire unused_ok = &{1'b0, x_pc, x_c, x_mask[2*NPHYS-1:NPHYS], x_info, x_uop, r32,
		after, (NWARPS != 0), d0_hi0_bo_unused, d0_hi1_bo_unused};
endmodule

`default_nettype wire
