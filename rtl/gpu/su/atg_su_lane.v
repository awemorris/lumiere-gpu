`ifdef SYNTH_ASIC
/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_lane: Cross-lane operations: qd (quad differences and swaps for
 * derivatives, design §3.4.1) always; shfl/vote/ballot with SUBGROUP
 * (staging registers, design §3.4.2).  Short results, SHORT_LAT cycles
 * after the group's slot on the bus.
 *
 * qd works inside a lane group (NPHYS >= 4), one group per cycle.
 * shfl/vote/ballot need all 32 lanes: the groups before the last are
 * staged as they pass (x_ready 1); the last group is staged in its first
 * cycle on the bus and then held there (x_ready 0) for G = 32/NPHYS more
 * cycles, in which the results of groups 0..G-1 enter the result pipeline,
 * one per cycle; x_ready is 1 in the last of them.  So group g's result
 * leaves SHORT_LAT cycles after cycle x_end - (G-1) + g, the same as for
 * an instruction whose groups pass one per cycle: atg_su_sb's short
 * interlock and atg_su_wb's one-short-result-per-cycle rule hold, since
 * the bus carries nothing else in those cycles.  2 × G bus cycles.
 * The behaviour: spec/gpu/su/atg_su_lane.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_lane #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
	parameter SUBGROUP = 0,	/* shfl/vote/ballot present */
	parameter SHORT_LAT = 6	/* Cycles from x_valid to the short result (one fixed pipeline for classes a and f, design §3.1.1) */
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
	output wire sg_emit_done,
	/* Short result to atg_su_wb (exactly SHORT_LAT cycles after x_valid) */
	output wire s_valid,
	output wire [7:0] s_valid_rep,
	output wire [WARP_W-1:0] s_warp,
	output wire [GRP_W-1:0] s_grp,
	output wire [6:0] s_rd,
	output wire [NPHYS*32-1:0] s_data,
	output wire [NPHYS-1:0] s_lanes
);
`include "atg_su_uop.vh"

	localparam DW = NPHYS * 32;
	localparam G = 32 / NPHYS;
	localparam EW = 1 + WARP_W + GRP_W + 7 + NPHYS + DW;

	(* dont_touch = "true" *) wire rst_p = !rst_n;
	wire [3:0] unit = x_uop[ATG_UOP_UNIT +: 4];
	wire [7:0] op = x_uop[ATG_UOP_OP +: 8];
	wire [4:0] sub = x_uop[ATG_UOP_SUB +: 5];
	wire wrd = x_uop[ATG_UOP_WRD];
	wire mine = x_valid && unit == ATG_UNIT_LANE && op == ATG_LANE_QD && wrd;
	/* A subgroup instruction on the bus (they are ISA faults without SUBGROUP). */
	wire sg = SUBGROUP != 0 && x_valid && unit == ATG_UNIT_LANE &&
		(op == ATG_LANE_SHFL || op == ATG_LANE_VOTE || op == ATG_LANE_BALLOT);
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_ln20;
	wire sg_ctl = SUBGROUP != 0 && x_valid && unit == ATG_UNIT_LANE &&
		((op & {8{en_post_ln20[0]}}) == ATG_LANE_SHFL || (op & {8{en_post_ln20[0]}}) == ATG_LANE_VOTE || (op & {8{en_post_ln20[0]}}) == ATG_LANE_BALLOT);
	wire [7:0] sg_g;
	genvar gsg;
	generate
		for (gsg = 0; gsg < 8; gsg = gsg + 1) begin : g_sg_dec
			wire [7:0] op_sg = op & {8{en_post_ln20[1 + gsg]}};
			assign sg_g[gsg] = SUBGROUP != 0 && x_valid && unit == ATG_UNIT_LANE &&
				(op_sg == ATG_LANE_SHFL || op_sg == ATG_LANE_VOTE || op_sg == ATG_LANE_BALLOT);
		end
	endgenerate
`endif

	/* Stage 0 registered input for QD instructions (cuts long path from OPD) */
	(* shreg_extract = "no" *) reg r0_valid;
	(* shreg_extract = "no" *) reg [WARP_W-1:0] r0_warp;
	(* shreg_extract = "no" *) reg [GRP_W-1:0]  r0_grp;
	(* shreg_extract = "no" *) reg [6:0]        r0_rd;
	(* shreg_extract = "no" *) reg [NPHYS-1:0]  r0_mask;
	(* shreg_extract = "no", max_fanout = 16 *) reg [2:0] r0_sub;
	(* shreg_extract = "no" *) reg [DW-1:0]     r0_xa;
	(* shreg_extract = "no" *) reg [(NPHYS/4)*32-1:0] r0_qa_a, r0_qa_b, r0_qb_a, r0_qb_b;
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_ln0, en_post_ln1, en_post_ln2, en_post_ln3, en_post_ln4, en_post_ln5, en_post_ln6, en_post_ln7, en_post_ln8, en_post_ln9, en_post_ln10, en_post_ln11, en_post_ln12, en_post_ln13, en_post_ln14, en_post_ln15, en_post_ln16, en_post_ln17, en_post_ln18, en_post_ln19;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] en_post_ln_we0, en_post_ln_we1, en_post_ln_we2, en_post_ln_we3, en_post_ln_we4, en_post_ln_we5, en_post_ln_we6;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			en_post_ln0 <= 16'd0;
			en_post_ln1 <= 16'd0;
			en_post_ln2 <= 16'd0;
			en_post_ln3 <= 16'd0;
			en_post_ln4 <= 16'd0;
			en_post_ln5 <= 16'd0;
			en_post_ln6 <= 16'd0;
			en_post_ln7 <= 16'd0;
			en_post_ln8 <= 16'd0;
			en_post_ln9 <= 16'd0;
			en_post_ln10 <= 16'd0;
			en_post_ln11 <= 16'd0;
			en_post_ln12 <= 16'd0;
			en_post_ln13 <= 16'd0;
			en_post_ln14 <= 16'd0;
			en_post_ln15 <= 16'd0;
			en_post_ln16 <= 16'd0;
			en_post_ln17 <= 16'd0;
			en_post_ln18 <= 16'd0;
			en_post_ln19 <= 16'd0;
			en_post_ln20 <= 16'd0;
			en_post_ln_we0 <= 32'd0;
			en_post_ln_we1 <= 32'd0;
			en_post_ln_we2 <= 32'd0;
			en_post_ln_we3 <= 32'd0;
			en_post_ln_we4 <= 32'd0;
			en_post_ln_we5 <= 32'd0;
			en_post_ln_we6 <= 32'd0;
		end else begin
			en_post_ln0 <= 16'hFFFF;
			en_post_ln1 <= 16'hFFFF;
			en_post_ln2 <= 16'hFFFF;
			en_post_ln3 <= 16'hFFFF;
			en_post_ln4 <= 16'hFFFF;
			en_post_ln5 <= 16'hFFFF;
			en_post_ln6 <= 16'hFFFF;
			en_post_ln7 <= 16'hFFFF;
			en_post_ln8 <= 16'hFFFF;
			en_post_ln9 <= 16'hFFFF;
			en_post_ln10 <= 16'hFFFF;
			en_post_ln11 <= 16'hFFFF;
			en_post_ln12 <= 16'hFFFF;
			en_post_ln13 <= 16'hFFFF;
			en_post_ln14 <= 16'hFFFF;
			en_post_ln15 <= 16'hFFFF;
			en_post_ln16 <= 16'hFFFF;
			en_post_ln17 <= 16'hFFFF;
			en_post_ln18 <= 16'hFFFF;
			en_post_ln19 <= 16'hFFFF;
			en_post_ln20 <= 16'hFFFF;
			en_post_ln_we0 <= 32'hFFFFFFFF;
			en_post_ln_we1 <= 32'hFFFFFFFF;
			en_post_ln_we2 <= 32'hFFFFFFFF;
			en_post_ln_we3 <= 32'hFFFFFFFF;
			en_post_ln_we4 <= 32'hFFFFFFFF;
			en_post_ln_we5 <= 32'hFFFFFFFF;
			en_post_ln_we6 <= 32'hFFFFFFFF;
		end
	end
`endif

	wire [16*3-1:0] sub_ctl_p;
	wire [2:0] sub_pipe, sub_pipe_q0, sub_pipe_q1, sub_pipe_q2, sub_pipe_q3;
	wire [2:0] sub_ctl_vote;
`ifdef SYNTH_KINTEX7
	wire [2:0] sub_p0, sub_p1, sub_qa;
	genvar gsb_pre;
	generate
		for (gsb_pre = 0; gsb_pre < 3; gsb_pre = gsb_pre + 1) begin : g_sub_pre
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs_p0 (.I0(sub[gsb_pre]), .O(sub_p0[gsb_pre]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs_p1 (.I0(sub[gsb_pre]), .O(sub_p1[gsb_pre]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs_qa (.I0(sub[gsb_pre]), .O(sub_qa[gsb_pre]));
		end
	endgenerate

	genvar gsb, gsp;
	generate
		for (gsp = 0; gsp < 16; gsp = gsp + 1) begin : g_sub_p
			wire [2:0] sub_src = (gsp < 8) ? sub_p0 : sub_p1;
			for (gsb = 0; gsb < 3; gsb = gsb + 1) begin : g_sub_b
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs_ctl (.I0(sub_src[gsb]), .O(sub_ctl_p[gsp*3 + gsb]));
			end
		end
		for (gsb = 0; gsb < 3; gsb = gsb + 1) begin : g_sub_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs_pip (.I0(sub_qa[gsb]), .O(sub_pipe[gsb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs_vot (.I0(sub_qa[gsb]), .O(sub_ctl_vote[gsb]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [2:0] sub_p0, sub_p1, sub_qa;
	genvar gsb_pre;
	generate
		for (gsb_pre = 0; gsb_pre < 3; gsb_pre = gsb_pre + 1) begin : g_sub_pre
			assign sub_p0[gsb_pre] = sub[gsb_pre];
			assign sub_p1[gsb_pre] = sub[gsb_pre];
			assign sub_qa[gsb_pre] = sub[gsb_pre];
		end
	endgenerate

	genvar gsb, gsp;
	generate
		for (gsp = 0; gsp < 16; gsp = gsp + 1) begin : g_sub_p
			wire [2:0] sub_src = (gsp < 8) ? sub_p0 : sub_p1;
			for (gsb = 0; gsb < 3; gsb = gsb + 1) begin : g_sub_b
				assign sub_ctl_p[gsp*3 + gsb] = sub_src[gsb];
			end
		end
		for (gsb = 0; gsb < 3; gsb = gsb + 1) begin : g_sub_buf
			assign sub_pipe[gsb] = sub_qa[gsb];
			assign sub_ctl_vote[gsb] = sub_qa[gsb];
		end
	endgenerate
`else
	wire [2:0] sub_g0   = sub[2:0] & {3{en_post_ln5[0]}};
	wire [2:0] sub_g1   = sub[2:0] & {3{en_post_ln5[1]}};
	wire       sub_g2_0 = sub[0] && en_post_ln5[2];
	wire       sub_g3_0 = sub[0] && en_post_ln5[3];
	genvar gsa_p, gsa_b;
	generate
		for (gsa_p = 0; gsa_p < 16; gsa_p = gsa_p + 1) begin : g_sub_ap
			wire [2:0] sub_gs = (gsa_p < 8) ? sub_g0 : sub_g1;
			for (gsa_b = 0; gsa_b < 3; gsa_b = gsa_b + 1) begin : g_sub_ab
				assign sub_ctl_p[gsa_p*3 + gsa_b] = sub_gs[gsa_b] && en_post_ln0[gsa_p];
			end
		end
	endgenerate
	assign sub_pipe     = sub_g0 & {3{en_post_ln1[0]}};
	assign sub_pipe_q0  = sub_g0 & {3{en_post_ln5[4]}};
	assign sub_pipe_q1  = sub_g0 & {3{en_post_ln5[5]}};
	assign sub_pipe_q2  = sub_g0 & {3{en_post_ln5[6]}};
	assign sub_pipe_q3  = sub_g0 & {3{en_post_ln5[7]}};
	assign sub_ctl_vote = sub_g0 & {3{en_post_ln1[1]}};
`endif

	genvar gqi;
	generate
		wire [1:0] sub0_qa_grp;
`ifdef SYNTH_KINTEX7
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs0_qa_a (.I0(sub_qa[0]), .O(sub0_qa_grp[0]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs0_qa_b (.I0(sub_qa[0]), .O(sub0_qa_grp[1]));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign sub0_qa_grp[0] = sub_qa[0];
		assign sub0_qa_grp[1] = sub_qa[0];
`else
		assign sub0_qa_grp = {sub_g3_0, sub_g2_0};
`endif
		for (gqi = 0; gqi < NPHYS / 4; gqi = gqi + 1) begin : g_qa_mux
`ifdef SYNTH_KINTEX7
			wire sub0_qa_lo, sub0_qa_hi;
			wire sub0_qb_lo, sub0_qb_hi;
			wire sub0_src = sub0_qa_grp[gqi / ((NPHYS / 4 + 1) / 2)];
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs0_qa_lo (.I0(sub0_src), .O(sub0_qa_lo));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs0_qa_hi (.I0(sub0_src), .O(sub0_qa_hi));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs0_qb_lo (.I0(sub0_src), .O(sub0_qb_lo));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs0_qb_hi (.I0(sub0_src), .O(sub0_qb_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
			wire sub0_qa_lo, sub0_qa_hi;
			wire sub0_qb_lo, sub0_qb_hi;
			wire sub0_src = sub0_qa_grp[gqi / ((NPHYS / 4 + 1) / 2)];
			assign sub0_qa_lo = sub0_src;
			assign sub0_qa_hi = sub0_src;
			assign sub0_qb_lo = sub0_src;
			assign sub0_qb_hi = sub0_src;
`else
			wire sub0_src_g = sub0_qa_grp[gqi % 2];
			wire sub0_qa_b0 = sub0_src_g && en_post_ln1[2 + (gqi % 2) * 4 + 0];
			wire sub0_qa_b1 = sub0_src_g && en_post_ln1[2 + (gqi % 2) * 4 + 1];
			wire sub0_qa_b2 = sub0_src_g && en_post_ln1[2 + (gqi % 2) * 4 + 2];
			wire sub0_qa_b3 = sub0_src_g && en_post_ln1[2 + (gqi % 2) * 4 + 3];
			wire sub0_qb_b0 = sub0_src_g && en_post_ln2[(gqi % 2) * 4 + 0];
			wire sub0_qb_b1 = sub0_src_g && en_post_ln2[(gqi % 2) * 4 + 1];
			wire sub0_qb_b2 = sub0_src_g && en_post_ln2[(gqi % 2) * 4 + 2];
			wire sub0_qb_b3 = sub0_src_g && en_post_ln2[(gqi % 2) * 4 + 3];
`endif
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					r0_qa_a[gqi*32 +: 32] <= 32'd0;
					r0_qa_b[gqi*32 +: 32] <= 32'd0;
					r0_qb_a[gqi*32 +: 32] <= 32'd0;
					r0_qb_b[gqi*32 +: 32] <= 32'd0;
				end else begin
					r0_qa_b[gqi*32 +: 32] <= x_a[(4*gqi)*32 +: 32];
					r0_qb_a[gqi*32 +: 32] <= x_a[(4*gqi + 3)*32 +: 32];
`ifdef SYNTH_KINTEX7
					r0_qa_a[gqi*32 +: 16] <= sub0_qa_lo ? x_a[(4*gqi + 2)*32 +: 16] : x_a[(4*gqi + 1)*32 +: 16];
					r0_qa_a[gqi*32+16 +: 16] <= sub0_qa_hi ? x_a[(4*gqi + 2)*32+16 +: 16] : x_a[(4*gqi + 1)*32+16 +: 16];
					r0_qb_b[gqi*32 +: 16] <= sub0_qb_lo ? x_a[(4*gqi + 1)*32 +: 16] : x_a[(4*gqi + 2)*32 +: 16];
					r0_qb_b[gqi*32+16 +: 16] <= sub0_qb_hi ? x_a[(4*gqi + 1)*32+16 +: 16] : x_a[(4*gqi + 2)*32+16 +: 16];
`elsif SYNTH_KINTEX_ULTRASCALE
					r0_qa_a[gqi*32 +: 16] <= sub0_qa_lo ? x_a[(4*gqi + 2)*32 +: 16] : x_a[(4*gqi + 1)*32 +: 16];
					r0_qa_a[gqi*32+16 +: 16] <= sub0_qa_hi ? x_a[(4*gqi + 2)*32+16 +: 16] : x_a[(4*gqi + 1)*32+16 +: 16];
					r0_qb_b[gqi*32 +: 16] <= sub0_qb_lo ? x_a[(4*gqi + 1)*32 +: 16] : x_a[(4*gqi + 2)*32 +: 16];
					r0_qb_b[gqi*32+16 +: 16] <= sub0_qb_hi ? x_a[(4*gqi + 1)*32+16 +: 16] : x_a[(4*gqi + 2)*32+16 +: 16];
`else
					r0_qa_a[gqi*32     +: 8] <= sub0_qa_b0 ? x_a[(4*gqi + 2)*32     +: 8] : x_a[(4*gqi + 1)*32     +: 8];
					r0_qa_a[gqi*32+8   +: 8] <= sub0_qa_b1 ? x_a[(4*gqi + 2)*32+8   +: 8] : x_a[(4*gqi + 1)*32+8   +: 8];
					r0_qa_a[gqi*32+16  +: 8] <= sub0_qa_b2 ? x_a[(4*gqi + 2)*32+16  +: 8] : x_a[(4*gqi + 1)*32+16  +: 8];
					r0_qa_a[gqi*32+24  +: 8] <= sub0_qa_b3 ? x_a[(4*gqi + 2)*32+24  +: 8] : x_a[(4*gqi + 1)*32+24  +: 8];
					r0_qb_b[gqi*32     +: 8] <= sub0_qb_b0 ? x_a[(4*gqi + 1)*32     +: 8] : x_a[(4*gqi + 2)*32     +: 8];
					r0_qb_b[gqi*32+8   +: 8] <= sub0_qb_b1 ? x_a[(4*gqi + 1)*32+8   +: 8] : x_a[(4*gqi + 2)*32+8   +: 8];
					r0_qb_b[gqi*32+16  +: 8] <= sub0_qb_b2 ? x_a[(4*gqi + 1)*32+16  +: 8] : x_a[(4*gqi + 2)*32+16  +: 8];
					r0_qb_b[gqi*32+24  +: 8] <= sub0_qb_b3 ? x_a[(4*gqi + 1)*32+24  +: 8] : x_a[(4*gqi + 2)*32+24  +: 8];
`endif
				end
			end
		end
	endgenerate

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			r0_valid <= 1'b0;
			r0_warp  <= {WARP_W{1'b0}};
			r0_grp   <= {GRP_W{1'b0}};
			r0_rd    <= 7'd0;
			r0_mask  <= {NPHYS{1'b0}};
			r0_sub   <= 3'd0;
			r0_xa    <= {DW{1'b0}};
		end else begin
			r0_valid <= mine;
			r0_warp  <= x_warp;
			r0_grp   <= x_grp;
			r0_rd    <= x_uop[ATG_UOP_RD +: 7];
			r0_mask  <= x_mask[NPHYS-1:0];
			r0_sub   <= sub_pipe;
			r0_xa    <= x_a;
		end
	end

	/* Stage 1 to 5 pipeline match for QD control & operands (quad-swap pre-muxed at r0 -> r1) */
	(* shreg_extract = "no" *) reg r1_valid, r2_valid, r3_valid;
	(* shreg_extract = "no", max_fanout = 12 *) reg r4_valid, r5_valid;
	(* shreg_extract = "no", keep = "true" *) reg [7:0] r5_valid_rep, pipe_v_s6_rep;
	(* shreg_extract = "no" *) reg [WARP_W-1:0] r1_warp, r2_warp, r3_warp, r4_warp, r5_warp;
	(* shreg_extract = "no" *) reg [GRP_W-1:0]  r1_grp,  r2_grp,  r3_grp,  r4_grp,  r5_grp;
	(* shreg_extract = "no" *) reg [6:0]        r1_rd,   r2_rd,   r3_rd,   r4_rd,   r5_rd;
	(* shreg_extract = "no" *) reg [NPHYS-1:0]  r1_mask, r2_mask, r3_mask, r4_mask, r5_mask;
	(* shreg_extract = "no" *) reg [2:0]        r1_sub,  r2_sub,  r3_sub,  r4_sub;
	(* shreg_extract = "no" *) reg [DW-1:0]     r1_xa,   r2_xa,   r3_xa,   r4_xa,   r5_xa;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg [NPHYS*2-1:0] r4_use_qa, r4_use_qb, r4_use_xa;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg [NPHYS*2-1:0] r5_use_qa, r5_use_qb, r5_use_xa;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [NPHYS*8-1:0] r5_use_qa_b, r5_use_qb_b, r6_use_qa_b, r6_use_qb_b;
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [NPHYS-1:0]   r3_valid_q;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [NPHYS*4*3-1:0] r0_sub_b;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [NPHYS*8-1:0] r4_use_xa_b, r5_use_xa_b;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [31:0] s_ex_b0, s_ex_b1;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [GRP_W-1:0] e_cnt_b_lo, e_cnt_b_hi;
`endif

	integer qm, qb;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			r1_valid <= 1'b0; r2_valid <= 1'b0; r3_valid <= 1'b0; r4_valid <= 1'b0; r5_valid <= 1'b0;
			r5_valid_rep <= 8'd0;
			r1_warp  <= {WARP_W{1'b0}}; r2_warp <= {WARP_W{1'b0}}; r3_warp <= {WARP_W{1'b0}}; r4_warp <= {WARP_W{1'b0}}; r5_warp <= {WARP_W{1'b0}};
			r1_grp   <= {GRP_W{1'b0}};  r2_grp  <= {GRP_W{1'b0}};  r3_grp  <= {GRP_W{1'b0}};  r4_grp  <= {GRP_W{1'b0}};  r5_grp  <= {GRP_W{1'b0}};
			r1_rd    <= 7'd0;           r2_rd   <= 7'd0;           r3_rd   <= 7'd0;           r4_rd   <= 7'd0;           r5_rd   <= 7'd0;
			r1_mask  <= {NPHYS{1'b0}};  r2_mask <= {NPHYS{1'b0}};  r3_mask <= {NPHYS{1'b0}};  r4_mask <= {NPHYS{1'b0}};  r5_mask <= {NPHYS{1'b0}};
			r1_sub   <= 3'd0;           r2_sub  <= 3'd0;           r3_sub  <= 3'd0;           r4_sub  <= 3'd0;
			r1_xa    <= {DW{1'b0}};     r2_xa   <= {DW{1'b0}};     r3_xa   <= {DW{1'b0}};     r4_xa   <= {DW{1'b0}};     r5_xa   <= {DW{1'b0}};
			r4_use_qa <= {(NPHYS*2){1'b0}};
			r4_use_qb <= {(NPHYS*2){1'b0}};
			r4_use_xa <= {(NPHYS*2){1'b0}};
			r5_use_qa <= {(NPHYS*2){1'b0}};
			r5_use_qb <= {(NPHYS*2){1'b0}};
			r5_use_xa <= {(NPHYS*2){1'b0}};
			r5_use_qa_b <= {(NPHYS*8){1'b0}};
			r5_use_qb_b <= {(NPHYS*8){1'b0}};
			r6_use_qa_b <= {(NPHYS*8){1'b0}};
			r6_use_qb_b <= {(NPHYS*8){1'b0}};
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
			r3_valid_q  <= {NPHYS{1'b0}};
			r0_sub_b    <= {(NPHYS*4*3){1'b0}};
			r4_use_xa_b <= {(NPHYS*8){1'b0}};
			r5_use_xa_b <= {(NPHYS*8){1'b0}};
`endif
		end else begin
			r1_valid <= r0_valid; r2_valid <= r1_valid; r3_valid <= r2_valid; r4_valid <= r3_valid; r5_valid <= r4_valid;
			r5_valid_rep <= {8{r4_valid}};
			r1_warp  <= r0_warp;  r2_warp  <= r1_warp;  r3_warp  <= r2_warp;  r4_warp  <= r3_warp;  r5_warp  <= r4_warp;
			r1_grp   <= r0_grp;   r2_grp   <= r1_grp;   r3_grp   <= r2_grp;   r4_grp   <= r3_grp;   r5_grp   <= r4_grp;
			r1_rd    <= r0_rd;    r2_rd    <= r1_rd;    r3_rd    <= r2_rd;    r4_rd    <= r3_rd;    r5_rd    <= r4_rd;
			r1_mask  <= r0_mask;  r2_mask  <= r1_mask;  r3_mask  <= r2_mask;  r4_mask  <= r3_mask;  r5_mask  <= r4_mask;
			r1_sub   <= r0_sub;   r2_sub   <= r1_sub;   r3_sub   <= r2_sub;   r4_sub   <= r3_sub;
`ifdef SYNTH_KINTEX7
			for (qm = 0; qm < NPHYS; qm = qm + 1) begin
				r1_xa[qm*32 +: 32] <= (r0_sub == 3'd2) ? r0_xa[(qm ^ 1)*32 +: 32] :
				                      (r0_sub == 3'd3) ? r0_xa[(qm ^ 2)*32 +: 32] :
				                      (r0_sub == 3'd4) ? r0_xa[(qm ^ 3)*32 +: 32] :
				                      r0_xa[(qm & ~3)*32 +: 32];
				r4_use_qa[qm*2 +: 2] <= {2{r3_valid && ((r3_sub == 3'd0 && (qm & 2) == 0) || (r3_sub == 3'd1 && (qm & 1) == 0))}};
				r4_use_qb[qm*2 +: 2] <= {2{r3_valid && ((r3_sub == 3'd0 && (qm & 2) != 0) || (r3_sub == 3'd1 && (qm & 1) != 0))}};
				r4_use_xa[qm*2 +: 2] <= {2{r3_valid && (r3_sub >= 3'd2)}};
			end
`elsif SYNTH_KINTEX_ULTRASCALE
			for (qm = 0; qm < NPHYS; qm = qm + 1) begin
				r1_xa[qm*32 +: 32] <= (r0_sub == 3'd2) ? r0_xa[(qm ^ 1)*32 +: 32] :
				                      (r0_sub == 3'd3) ? r0_xa[(qm ^ 2)*32 +: 32] :
				                      (r0_sub == 3'd4) ? r0_xa[(qm ^ 3)*32 +: 32] :
				                      r0_xa[(qm & ~3)*32 +: 32];
				r4_use_qa[qm*2 +: 2] <= {2{r3_valid && ((r3_sub == 3'd0 && (qm & 2) == 0) || (r3_sub == 3'd1 && (qm & 1) == 0))}};
				r4_use_qb[qm*2 +: 2] <= {2{r3_valid && ((r3_sub == 3'd0 && (qm & 2) != 0) || (r3_sub == 3'd1 && (qm & 1) != 0))}};
				r4_use_xa[qm*2 +: 2] <= {2{r3_valid && (r3_sub >= 3'd2)}};
			end
`else
			r3_valid_q <= {NPHYS{r2_valid}};
			for (qm = 0; qm < NPHYS; qm = qm + 1) begin
				r0_sub_b[qm*12 +: 12] <= {4{(qm < 2) ? sub_pipe_q0 : (qm < 4) ? sub_pipe_q1 : (qm < 6) ? sub_pipe_q2 : sub_pipe_q3}};
				for (qb = 0; qb < 4; qb = qb + 1) begin
					r1_xa[qm*32 + qb*8 +: 8] <= (r0_sub_b[(qm*4 + qb)*3 +: 3] == 3'd2) ? r0_xa[(qm ^ 1)*32 + qb*8 +: 8] :
					                            (r0_sub_b[(qm*4 + qb)*3 +: 3] == 3'd3) ? r0_xa[(qm ^ 2)*32 + qb*8 +: 8] :
					                            (r0_sub_b[(qm*4 + qb)*3 +: 3] == 3'd4) ? r0_xa[(qm ^ 3)*32 + qb*8 +: 8] :
					                            r0_xa[(qm & ~3)*32 + qb*8 +: 8];
				end
				r4_use_qa[qm*2 +: 2] <= {2{r3_valid_q[qm] && ((r3_sub == 3'd0 && (qm & 2) == 0) || (r3_sub == 3'd1 && (qm & 1) == 0))}};
				r4_use_qb[qm*2 +: 2] <= {2{r3_valid_q[qm] && ((r3_sub == 3'd0 && (qm & 2) != 0) || (r3_sub == 3'd1 && (qm & 1) != 0))}};
				r4_use_xa[qm*2 +: 2] <= {2{r3_valid_q[qm] && (r3_sub >= 3'd2)}};
				r4_use_xa_b[qm*8 +: 8] <= {8{r3_valid_q[qm] && (r3_sub >= 3'd2)}};
			end
`endif
			r2_xa <= r1_xa; r3_xa <= r2_xa; r4_xa <= r3_xa; r5_xa <= r4_xa;
			r5_use_qa <= r4_use_qa;
			r5_use_qb <= r4_use_qb;
			r5_use_xa <= r4_use_xa;
			for (qm = 0; qm < NPHYS; qm = qm + 1) begin
				r5_use_qa_b[qm*8 +: 8] <= {4{r4_use_qa[qm*2 +: 2]}};
				r5_use_qb_b[qm*8 +: 8] <= {4{r4_use_qb[qm*2 +: 2]}};
			end
			r6_use_qa_b <= r5_use_qa_b;
			r6_use_qb_b <= r5_use_qb_b;
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
			r5_use_xa_b <= r4_use_xa_b;
`endif
		end
	end

	/* qd: quads inside the group: lane l's partners l^1, l^2, l^3 and l&~3.
	 * The differences x[l|1] - x[l&~1] (sub 0) and x[l|2] - x[l&~2] (sub 1)
	 * take two values per quad, so a quad has two adders: A for lanes 0
	 * and 1 (sub 0) or 0 and 2 (sub 1), B for the other two. */
	wire [DW-1:0] qa_all, qb_all;
	genvar gq, gm;
	generate
		for (gq = 0; gq < NPHYS / 4; gq = gq + 1) begin : g_qd
			wire [31:0] qa, qb;
			wire unused_qa_v, unused_qb_v;
			if (SHORT_LAT >= 8) begin : g_qd_lat6
				atg_su_lane_fp_sub u_qa (
					.clk(clk), .rst_n(rst_n), .i_valid(1'b1),
					.i_a(r0_qa_a[gq*32 +: 32]),
					.i_b(r0_qa_b[gq*32 +: 32]), .i_sub(1'b1),
					.o_valid(unused_qa_v), .o_r(qa)
				);
				atg_su_lane_fp_sub u_qb (
					.clk(clk), .rst_n(rst_n), .i_valid(1'b1),
					.i_a(r0_qb_a[gq*32 +: 32]),
					.i_b(r0_qb_b[gq*32 +: 32]), .i_sub(1'b1),
					.o_valid(unused_qb_v), .o_r(qb)
				);
			end else begin : g_qd_lat5
				am_fp_add #(.LAT(5)) u_qa (
					.clk(clk), .rst_n(rst_n), .i_valid(1'b1),
					.i_a(r0_qa_a[gq*32 +: 32]),
					.i_b(r0_qa_b[gq*32 +: 32]), .i_sub(1'b1),
					.o_valid(unused_qa_v), .o_r(qa)
				);
				am_fp_add #(.LAT(5)) u_qb (
					.clk(clk), .rst_n(rst_n), .i_valid(1'b1),
					.i_a(r0_qb_a[gq*32 +: 32]),
					.i_b(r0_qb_b[gq*32 +: 32]), .i_sub(1'b1),
					.o_valid(unused_qb_v), .o_r(qb)
				);
			end
			for (gm = 4*gq; gm < 4*gq + 4; gm = gm + 1) begin : g_l
				assign qa_all[gm*32 +: 32] = qa;
				assign qb_all[gm*32 +: 32] = qb;
			end
		end
	endgenerate

	/* The state machine of the subgroup instructions: IDLE (groups are
	 * staged as they pass; the last one moves to EMIT) and EMIT (group
	 * e_cnt's result enters the pipeline; x_ready in the last). */
	localparam S_IDLE = 1'b0;
	localparam S_EMIT = 1'b1;
	reg st;
	reg [GRP_W-1:0] e_cnt;
	(* dont_touch = "true" *) reg [GRP_W-1:0] e_cnt_b;
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [GRP_W-1:0] e_cnt_b_pipe, e_cnt_b_nxt, e_cnt_b_nxt_ec0, e_cnt_b_nxt_ec1, e_cnt_b_nxt_ec2, e_cnt_b_nxt_nlo, e_cnt_b_nxt_nhi;
`endif
	(* keep = "true" *) reg [NPHYS*3*GRP_W-1:0] e_cnt_rep;
	(* keep = "true" *) reg [NPHYS*2*4*GRP_W-1:0] e_cnt_n_rep;
	(* keep = "true" *) reg [31:0] st_idle_rep;
	wire e_last = {{(32-GRP_W){1'b0}}, e_cnt_b} == G - 1;
	wire emit = st == S_EMIT;
`ifdef SYNTH_KINTEX7
	wire emit_out_pre = emit;
	wire emit_ecn_pre = emit;
	wire emit_lo_pre  = emit;
	wire emit_ec_pre  = emit;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire emit_out_pre = emit;
	wire emit_ecn_pre = emit;
	wire emit_lo_pre  = emit;
	wire emit_ec_pre  = emit;
`else
	wire emit_out_pre = emit && en_post_ln12[3];
	wire [1:0] emit_ecn_pre_lo = {2{emit}} & en_post_ln12[5:4];
	wire [1:0] emit_ecn_pre_hi = {2{emit}} & en_post_ln19[1:0];
	wire emit_lo_pre  = emit && en_post_ln12[6];
	wire emit_ec_pre  = emit && en_post_ln19[2];
	wire stg_x_r0_pre  = sg_ctl && !emit && en_post_ln12[7]  && x_last && en_post_ln12[8];
	wire stg_x_r1_pre  = sg_ctl && !emit && en_post_ln12[9]  && x_last && en_post_ln12[10];
	wire stg_x_ec_pre  = sg_ctl && !emit && en_post_ln12[11] && x_last && en_post_ln12[12];
	wire [1:0] stg_x_ecn_lo = {2{sg_ctl && !emit && en_post_ln12[13]}} & {2{x_last}} & en_post_ln19[3:2];
	wire [1:0] stg_x_ecn_hi = {2{sg_ctl && !emit && en_post_ln12[14]}} & {2{x_last}} & en_post_ln19[5:4];
	wire e_last_ctl    = e_last && en_post_ln15[0];
	wire e_last_r0     = e_last && en_post_ln15[1];
	wire e_last_r1     = e_last && en_post_ln15[2];
	wire e_last_r2     = e_last && en_post_ln15[3];
	wire e_last_r3     = e_last && en_post_ln15[4];
	wire e_last_ec0    = e_last && en_post_ln15[5];
	wire e_last_ec1    = e_last && en_post_ln15[6];
	wire e_last_ec2    = e_last && en_post_ln15[7];
	wire [1:0] e_last_ecn_lo = {2{e_last}} & en_post_ln19[7:6];
	wire [1:0] e_last_ecn_hi = {2{e_last}} & en_post_ln19[9:8];
`endif
`ifdef SYNTH_KINTEX7
	wire stage = sg && st == S_IDLE;
	assign sg_emit_done = (SUBGROUP == 0) || (emit_out_pre && e_last);
	assign x_ready = !(sg && x_last) || (emit_out_pre && e_last);
`elsif SYNTH_KINTEX_ULTRASCALE
	wire stage = sg && st == S_IDLE;
	assign sg_emit_done = (SUBGROUP == 0) || (emit_out_pre && e_last);
	assign x_ready = !(sg && x_last) || (emit_out_pre && e_last);
`else
	wire stage = sg_ctl && st == S_IDLE;
	assign sg_emit_done = (SUBGROUP == 0) || (emit_out_pre && e_last && en_post_ln15[8]);
	assign x_ready = !(sg_ctl && x_last && en_post_ln15[9]) || (emit_out_pre && e_last && en_post_ln15[10]);
`endif

	/* Staging, per warp lane: rs1, EXEC, and the shfl source lane (s_ok: it
	 * exists, 0..31). */
	reg [32*32-1:0] s_d;
	reg [31:0] s_nz_b0, s_nz_b1, s_nz_b2, s_nz_b3;
	reg [31:0] s_ex;
	reg [31:0] s_ok, s_ok_hi_a, s_ok_hi_b, s_need_ok_hi;
	reg [32*5-1:0] s_src;

	/* The source lane of shfl for lane ln of the group on the bus. */
	/*
	 * Lane ln = x_grp NPHYS + l (disjoint bits); ln + rs2 or ln - rs2 (up,
	 * down) in one adder a lane.
	 */
	wire [NPHYS-1:0] c_ok, c_ok_hi_a, c_ok_hi_b, c_need_ok_hi;
	wire [NPHYS*5-1:0] c_src;
	wire [GRP_W-1:0] x_grp_src, x_grp_stg;
`ifdef SYNTH_KINTEX7
	genvar gxg;
	generate
		for (gxg = 0; gxg < GRP_W; gxg = gxg + 1) begin : g_xgrp_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bxgrp_src (.I0(x_grp[gxg]), .O(x_grp_src[gxg]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bxgrp_stg (.I0(x_grp[gxg]), .O(x_grp_stg[gxg]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar gxg;
	generate
		for (gxg = 0; gxg < GRP_W; gxg = gxg + 1) begin : g_xgrp_buf
			assign x_grp_src[gxg] = x_grp[gxg];
			assign x_grp_stg[gxg] = x_grp[gxg];
		end
	endgenerate
`else
	assign x_grp_src = x_grp;
	assign x_grp_stg = x_grp & {GRP_W{en_post_ln2[8]}};
`endif
	genvar gl;
	generate
		for (gl = 0; gl < NPHYS; gl = gl + 1) begin : g_src
			/* verilator lint_off WIDTHTRUNC */
`ifdef SYNTH_KINTEX7
			wire [4:0] ln = ({{(32-GRP_W){1'b0}}, x_grp_src} << $clog2(NPHYS)) | gl;
`elsif SYNTH_KINTEX_ULTRASCALE
			wire [4:0] ln = ({{(32-GRP_W){1'b0}}, x_grp_src} << $clog2(NPHYS)) | gl;
`else
			wire [4:0] ln = ({{(32-GRP_W){1'b0}}, x_grp_src} << $clog2(NPHYS)) | gl;
`endif
			/* verilator lint_on WIDTHTRUNC */
			wire [31:0] bv = x_b[gl*32 +: 32];
			wire [2:0] sub_ctl_l = (gl / 2 < 16) ? sub_ctl_p[(gl/2)*3 +: 3] : 3'd0;
	wire [4:0] ln_xor, ln_add, ln_sub;
	wire [3:0] sub_ctl_g;
`ifdef SYNTH_KINTEX7
	genvar glnb;
	for (glnb = 0; glnb < 5; glnb = glnb + 1) begin : g_ln_buf
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lnx (.I0(ln[glnb]), .O(ln_xor[glnb]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lna (.I0(ln[glnb]), .O(ln_add[glnb]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lns (.I0(ln[glnb]), .O(ln_sub[glnb]));
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar glnb;
	for (glnb = 0; glnb < 5; glnb = glnb + 1) begin : g_ln_buf
		assign ln_xor[glnb] = ln[glnb];
		assign ln_add[glnb] = ln[glnb];
		assign ln_sub[glnb] = ln[glnb];
	end
`else
	/* One-level en_post buffering directly from x_grp keeps c_src <= 12 cmos3 and x_grp FO <= 7. */
	assign ln_xor = {ln[4:3] & {2{en_post_ln8[gl / 4]}}, ln[2:0]};
	assign ln_add = {ln[4:3] & {2{en_post_ln9[gl / 2]}}, ln[2:0]};
	assign ln_sub = {ln[4:3] & {2{en_post_ln10[gl / 2]}}, ln[2:0]};
`endif
			wire [5:0] sum_add, sum_sub;
			wire co_add_unused, bo_sub_unused;
			am_add #(.W(6)) u_sum_add (.a({1'b0, ln_add}), .b({1'b0, bv[4:0]}), .ci(1'b0),
				.s(sum_add), .co(co_add_unused));
			am_sub #(.W(6)) u_sum_sub (.a({1'b0, ln_sub}), .b({1'b0, bv[4:0]}), .bi(1'b0),
				.d(sum_sub), .bo(bo_sub_unused));
			(* keep = "true" *) wire nz0 = |bv[9:5];
			(* keep = "true" *) wire nz1 = |bv[15:10];
			(* keep = "true" *) wire nz2 = |bv[21:16];
			(* keep = "true" *) wire nz3 = |bv[26:22];
			(* keep = "true" *) wire nz4 = |bv[31:27];
			(* keep = "true" *) wire ok_hi = ~(nz0 | nz1 | nz2 | nz3 | nz4);
			/* (local regs: one block's writes do not wake the other lanes' blocks) */
			reg ok;
			reg [4:0] src;
			always @(*) begin
				ok = 1'b1;
				case (sub_ctl_l)
				3'd0: src = bv[4:0];
				3'd2: begin
					src = sum_sub[4:0];
					ok = !sum_sub[5];
				end
				3'd3: begin
					src = sum_add[4:0];
					ok = !sum_add[5];
				end
				3'd4: begin	/* rot: (l + rs2) mod 32, always a lane */
					src = sum_add[4:0];
					ok = 1'b1;
				end
				default: src = ln_xor ^ bv[4:0];	/* 1 xor */
				endcase
			end
			assign c_ok[gl]         = ok;
			assign c_ok_hi_a[gl]    = ~(nz0 | nz1);
			assign c_ok_hi_b[gl]    = ~(nz2 | nz3 | nz4);
			assign c_need_ok_hi[gl] = (sub_ctl_l != 3'd4);
			assign c_src[gl*5 +: 5] = src;
		end
	endgenerate

	/* Results of group e_cnt.  shfl: the source lane's rs1 when the source
	 * exists and is in EXEC, else the lane's own rs1.  ballot: the EXEC
	 * lanes whose rs1 is not 0; vote: any/all of them as a Boolean. */
	reg [31:0] bal;
	integer bl;
	always @(*) begin
		for (bl = 0; bl < 32; bl = bl + 1)
			bal[bl] = s_ex[bl] && (s_nz_b0[bl] || s_nz_b1[bl] || s_nz_b2[bl] || s_nz_b3[bl]);
	end
	wire is_ballot = (op == ATG_LANE_BALLOT);
	wire is_vote   = (op == ATG_LANE_VOTE);
	wire is_shfl   = (op == ATG_LANE_SHFL);
	wire vote_val  = sub_ctl_vote[0] ? (bal == s_ex) : (bal != 32'd0);
	/* shfl writes the EXEC lanes; vote and ballot every lane. */
	wire [31:0] e_base = {{(32-GRP_W){1'b0}}, e_cnt_b} * NPHYS;
	wire [31:0] ex_g;
	wire [GRP_W-1:0] e_cnt_next;
	wire ec_co_unused;
`ifdef SYNTH_KINTEX7
	am_shift #(.W(32), .SW(6), .DIR(1)) u_ex_g (.a(s_ex), .amt(e_base[5:0]), .left(1'b0), .arith(1'b0),
		.y(ex_g));
`elsif SYNTH_KINTEX_ULTRASCALE
	am_shift #(.W(32), .SW(6), .DIR(1)) u_ex_g (.a(s_ex), .amt(e_base[5:0]), .left(1'b0), .arith(1'b0),
		.y(ex_g));
`else
	localparam integer EX_LO = (NPHYS >= 2) ? (NPHYS / 2) : 1;
	localparam integer EX_HI = NPHYS - EX_LO;
	assign ex_g[EX_LO-1:0] = s_ex[{e_cnt_b_lo, {$clog2(NPHYS){1'b0}}} +: EX_LO];
	if (EX_HI > 0) begin : g_ex_hi
		assign ex_g[NPHYS-1:EX_LO] = s_ex[{e_cnt_b_hi, {$clog2(NPHYS){1'b0}}} + EX_LO +: EX_HI];
	end
	if (NPHYS < 32) begin : g_ex_pad
		assign ex_g[31:NPHYS] = {(32-NPHYS){1'b0}};
	end
`endif
	wire unused_eb = &{1'b0, e_base[31:6]};
`ifdef SYNTH_KINTEX7
	am_add #(.W(GRP_W)) u_e_cnt (.a(e_cnt_b), .b({GRP_W{1'b0}}), .ci(1'b1), .s(e_cnt_next),
		.co(ec_co_unused));
`elsif SYNTH_KINTEX_ULTRASCALE
	am_add #(.W(GRP_W)) u_e_cnt (.a(e_cnt_b), .b({GRP_W{1'b0}}), .ci(1'b1), .s(e_cnt_next),
		.co(ec_co_unused));
`else
	wire [GRP_W-1:0] e_cnt_next_ec0, e_cnt_next_ec1, e_cnt_next_ec2, e_cnt_next_nlo, e_cnt_next_nhi;
	wire [4:0] ec_rep_co_unused;
	am_add #(.W(GRP_W)) u_e_cnt (.a(e_cnt_b_nxt), .b({GRP_W{1'b0}}), .ci(1'b1), .s(e_cnt_next),
		.co(ec_co_unused));
	am_add #(.W(GRP_W)) u_e_cnt_ec0 (.a(e_cnt_b_nxt_ec0), .b({GRP_W{1'b0}}), .ci(1'b1), .s(e_cnt_next_ec0),
		.co(ec_rep_co_unused[0]));
	am_add #(.W(GRP_W)) u_e_cnt_ec1 (.a(e_cnt_b_nxt_ec1), .b({GRP_W{1'b0}}), .ci(1'b1), .s(e_cnt_next_ec1),
		.co(ec_rep_co_unused[1]));
	am_add #(.W(GRP_W)) u_e_cnt_ec2 (.a(e_cnt_b_nxt_ec2), .b({GRP_W{1'b0}}), .ci(1'b1), .s(e_cnt_next_ec2),
		.co(ec_rep_co_unused[2]));
	am_add #(.W(GRP_W)) u_e_cnt_nlo (.a(e_cnt_b_nxt_nlo), .b({GRP_W{1'b0}}), .ci(1'b1), .s(e_cnt_next_nlo),
		.co(ec_rep_co_unused[3]));
	am_add #(.W(GRP_W)) u_e_cnt_nhi (.a(e_cnt_b_nxt_nhi), .b({GRP_W{1'b0}}), .ci(1'b1), .s(e_cnt_next_nhi),
		.co(ec_rep_co_unused[4]));
`endif
	wire [NPHYS-1:0] z_lanes = op == ATG_LANE_SHFL ? ex_g[NPHYS-1:0] : {NPHYS{1'b1}};

	wire [GRP_W-1:0] e_cnt_g [0:7];
`ifdef SYNTH_KINTEX7
	genvar gec, geg;
	generate
		for (geg = 0; geg < 8; geg = geg + 1) begin : g_ec_buf
			for (gec = 0; gec < GRP_W; gec = gec + 1) begin : g_ec_b
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ec (.I0(e_cnt[gec]), .O(e_cnt_g[geg][gec]));
			end
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar gec, geg;
	generate
		for (geg = 0; geg < 8; geg = geg + 1) begin : g_ec_buf
			for (gec = 0; gec < GRP_W; gec = gec + 1) begin : g_ec_b
				assign e_cnt_g[geg][gec] = e_cnt[gec];
			end
		end
	endgenerate
`else
	genvar geg;
	generate
		for (geg = 0; geg < 8; geg = geg + 1) begin : g_ec_buf
			assign e_cnt_g[geg] = e_cnt;
		end
	endgenerate
`endif

	/* Stage-0 shuffle pre-lookup -> registered *_d -> Stage-1 s_ex/s_d mux into pipe[1]. */
	wire [NPHYS*2-1:0] shfl_ok_h;
	wire [4:0] shfl_es_h [0:NPHYS*2-1];
	wire [NPHYS*2-1:0] shfl_es_h_ex0, shfl_es_h_ex1;
	wire [NPHYS*2*4-1:0] shfl_es_h_b0, shfl_es_h_b1;
	wire [15:0] shfl_self_h [0:NPHYS*2-1];
	genvar gzl, gzh;
	generate
		for (gzl = 0; gzl < NPHYS; gzl = gzl + 1) begin: g_shfl_lane
			wire [GRP_W-1:0] e_cnt_lane = e_cnt_g[gzl >> 2];
			wire [GRP_W-1:0] ec_es, ec_h0, ec_h1;
`ifdef SYNTH_KINTEX7
			genvar gec;
			for (gec = 0; gec < GRP_W; gec = gec + 1) begin : g_ec_lane_buf
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bec_es (.I0(e_cnt_lane[gec]), .O(ec_es[gec]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bec_h0 (.I0(e_cnt_lane[gec]), .O(ec_h0[gec]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bec_h1 (.I0(e_cnt_lane[gec]), .O(ec_h1[gec]));
			end
`elsif SYNTH_KINTEX_ULTRASCALE
			genvar gec;
			for (gec = 0; gec < GRP_W; gec = gec + 1) begin : g_ec_lane_buf
				assign ec_es[gec] = e_cnt_lane[gec];
				assign ec_h0[gec] = e_cnt_lane[gec];
				assign ec_h1[gec] = e_cnt_lane[gec];
			end
`else
			assign ec_es = e_cnt_rep[(gzl*3 + 0)*GRP_W +: GRP_W];
			assign ec_h0 = e_cnt_rep[(gzl*3 + 1)*GRP_W +: GRP_W];
			assign ec_h1 = e_cnt_rep[(gzl*3 + 2)*GRP_W +: GRP_W];
`endif
			/* verilator lint_off WIDTHTRUNC */
			/* verilator lint_off WIDTHEXPAND */
			wire [4:0] el_l_es = ({{(32-GRP_W){1'b0}}, ec_es} << $clog2(NPHYS)) | {27'd0, gzl[4:0]};
			wire [4:0] el_l_h0 = ({{(32-GRP_W){1'b0}}, ec_h0} << $clog2(NPHYS)) | {27'd0, gzl[4:0]};
			wire [4:0] el_l_h1 = ({{(32-GRP_W){1'b0}}, ec_h1} << $clog2(NPHYS)) | {27'd0, gzl[4:0]};
			/* verilator lint_on WIDTHEXPAND */
			/* verilator lint_on WIDTHTRUNC */
			reg [4:0] es_l;
			integer sl_idx;
			always @(*) begin
				es_l = s_src[4:0];
				for (sl_idx = 1; sl_idx < 32; sl_idx = sl_idx + 1) begin
					if (el_l_es == sl_idx[4:0])
						es_l = s_src[sl_idx*5 +: 5];
				end
			end
`ifdef SYNTH_KINTEX7
			wire s_ok_l = s_ok[el_l_es] && (!s_need_ok_hi[el_l_es] || (s_ok_hi_a[el_l_es] && s_ok_hi_b[el_l_es]));
`elsif SYNTH_KINTEX_ULTRASCALE
			wire s_ok_l = s_ok[el_l_es] && (!s_need_ok_hi[el_l_es] || (s_ok_hi_a[el_l_es] && s_ok_hi_b[el_l_es]));
`else
			wire s_ok_l = s_ok[el_l_h0] && (!s_need_ok_hi[el_l_h0] || (s_ok_hi_a[el_l_h0] && s_ok_hi_b[el_l_h0]));
`endif
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
			wire [3:0] es0_g_lo = {4{es_l[0]}} & en_post_ln6[3:0];
			wire [3:0] es0_g_hi = {4{es_l[0]}} & en_post_ln6[7:4];
			wire [3:0] es1_g    = {4{es_l[1]}} & en_post_ln6[11:8];
			wire [1:0] es0_ex_g = {2{es_l[0]}} & en_post_ln6[13:12];
			wire [1:0] es1_ex_g = {2{es_l[1]}} & en_post_ln6[15:14];
`endif

			for (gzh = 0; gzh < 2; gzh = gzh + 1) begin: g_half
				localparam integer H_IDX = gzl*2 + gzh;
				wire [4:0] el_l_h = gzh[0] ? el_l_h1 : el_l_h0;
				assign shfl_ok_h[H_IDX]   = s_ok_l;
				assign shfl_es_h[H_IDX]   = es_l;
`ifdef SYNTH_KINTEX7
				assign shfl_self_h[H_IDX] = s_d[{el_l_h, gzh[0], 4'd0} +: 16];
`elsif SYNTH_KINTEX_ULTRASCALE
				assign shfl_self_h[H_IDX] = s_d[{el_l_h, gzh[0], 4'd0} +: 16];
`else
				assign shfl_es_h_ex0[H_IDX] = es0_ex_g[gzh];
				assign shfl_es_h_ex1[H_IDX] = es1_ex_g[gzh];
				genvar gn_self;
				for (gn_self = 0; gn_self < 4; gn_self = gn_self + 1) begin : g_self_n
					wire [GRP_W-1:0] ec_n = e_cnt_n_rep[(H_IDX*4 + gn_self)*GRP_W +: GRP_W];
					/* verilator lint_off WIDTHTRUNC */
					/* verilator lint_off WIDTHEXPAND */
					wire [4:0] el_n = ({{(32-GRP_W){1'b0}}, ec_n} << $clog2(NPHYS)) | {27'd0, gzl[4:0]};
					/* verilator lint_on WIDTHEXPAND */
					/* verilator lint_on WIDTHTRUNC */
					assign shfl_es_h_b0[H_IDX*4 + gn_self] = gzh[0] ? es0_g_hi[gn_self] : es0_g_lo[gn_self];
					assign shfl_es_h_b1[H_IDX*4 + gn_self] = es1_g[gn_self];
					assign shfl_self_h[H_IDX][gn_self*4 +: 4] = s_d[{el_n, gzh[0], gn_self[1:0], 2'd0} +: 4];
				end
`endif
			end
		end
	endgenerate

	/* Buffered bal per half-lane */
	wire [15:0] bal_h [0:NPHYS*2-1];
	genvar g_kp, g_b16;
	generate
		for (g_kp = 0; g_kp < NPHYS*2; g_kp = g_kp + 1) begin: g_bal_h
			wire [15:0] bal_src = g_kp[0] ? bal[31:16] : bal[15:0];
`ifdef SYNTH_KINTEX7
			for (g_b16 = 0; g_b16 < 16; g_b16 = g_b16 + 1) begin: g_bal_b
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_bal (.I0(bal_src[g_b16]), .O(bal_h[g_kp][g_b16]));
			end
`elsif SYNTH_KINTEX_ULTRASCALE
			for (g_b16 = 0; g_b16 < 16; g_b16 = g_b16 + 1) begin: g_bal_b
				assign bal_h[g_kp][g_b16] = bal_src[g_b16];
			end
`else
			assign bal_h[g_kp] = bal_src;
`endif
		end
	endgenerate

	(* shreg_extract = "no" *) reg [EW-1:0] pipe [0:SHORT_LAT-1];
	(* keep = "true" *) wire [DW-1:0] pipe_fb;
	(* keep = "true" *) wire [31:0] stg_we_lo, stg_we_hi;
	wire [NPHYS*2-1:0] is_ballot_h_lo, is_ballot_h_hi;
	wire [NPHYS*2-1:0] is_vote_h_lo, is_vote_h_hi;
	wire [NPHYS*2-1:0] vote_val_h_lo, vote_val_h_hi;
	wire [NPHYS*2-1:0] is_shfl_h_lo;
	(* shreg_extract = "no" *) reg [NPHYS*2-1:0] is_ballot_d, is_vote_d, is_shfl_d, shfl_ok_d;
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [NPHYS*2-1:0] is_ballot_d_hi, is_vote_d_hi, is_shfl_d_hi, vote_val_d_hi;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [3:0] shfl_es_d_ex0  [0:NPHYS*2-1];
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [1:0] shfl_es_d_ex1  [0:NPHYS*2-1];
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [4:2] shfl_es_d_exhi [0:NPHYS*2-1];
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [1:0] shfl_es_n_b43  [0:NPHYS*2*4-1];
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [1:0] shfl_es_n_b2   [0:NPHYS*2*4-1];
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [3:0] shfl_es_n_b1   [0:NPHYS*2*4-1];
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [7:0] shfl_es_n_b0   [0:NPHYS*2*4-1];
	(* keep = "true", equivalent_register_removal = "no" *) wire [31:0] stg_we_lo_d0, stg_we_lo_d1, stg_we_lo_f0, stg_we_lo_f1, stg_we_hi_d0, stg_we_hi_d1, stg_we_hi_s;
`endif
	(* shreg_extract = "no" *) reg [15:0] bal_h_d [0:NPHYS*2-1];
	(* shreg_extract = "no" *) reg [NPHYS*2-1:0] vote_val_d;
	(* shreg_extract = "no" *) reg [4:0] shfl_es_d [0:NPHYS*2-1];
	(* shreg_extract = "no" *) reg [15:0] shfl_self_d [0:NPHYS*2-1];
	wire [15:0] shfl_val_d [0:NPHYS*2-1];
	wire emit_ctrl;
	wire is_ballot_g0, is_ballot_g1;
	wire is_vote_g0, is_vote_g1;
	wire vote_val_g0, vote_val_g1;
	wire is_shfl_g0, is_shfl_g1;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_emit_ctrl (.I0(emit), .O(emit_ctrl));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_bg0       (.I0(is_ballot),  .O(is_ballot_g0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_bg1       (.I0(is_ballot),  .O(is_ballot_g1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_vt0       (.I0(is_vote),    .O(is_vote_g0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_vt1       (.I0(is_vote),    .O(is_vote_g1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_vg0       (.I0(vote_val),   .O(vote_val_g0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_vg1       (.I0(vote_val),   .O(vote_val_g1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_sh0       (.I0(is_shfl),    .O(is_shfl_g0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_sh1       (.I0(is_shfl),    .O(is_shfl_g1));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign emit_ctrl = emit;
	assign is_ballot_g0 = is_ballot;
	assign is_ballot_g1 = is_ballot;
	assign is_vote_g0 = is_vote;
	assign is_vote_g1 = is_vote;
	assign vote_val_g0 = vote_val;
	assign vote_val_g1 = vote_val;
	assign is_shfl_g0 = is_shfl;
	assign is_shfl_g1 = is_shfl;
`else
	assign emit_ctrl     = emit_lo_pre && en_post_ln3[3];
	assign is_ballot_g0  = is_ballot && en_post_ln3[4];
	assign is_ballot_g1  = is_ballot && en_post_ln3[5];
	assign is_vote_g0    = is_vote   && en_post_ln3[6];
	assign is_vote_g1    = is_vote   && en_post_ln3[7];
	assign vote_val_g0   = vote_val  && en_post_ln3[8];
	assign vote_val_g1   = vote_val  && en_post_ln3[9];
	assign is_shfl_g0    = is_shfl   && en_post_ln3[10];
	assign is_shfl_g1    = is_shfl   && en_post_ln3[11];
`endif

	genvar gp;
	generate
		for (gp = 0; gp < NPHYS * 2; gp = gp + 1) begin : g_r4v
`ifdef SYNTH_KINTEX7
			wire r4_use_xa_lo, r4_use_xa_hi;
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_r4x_lo (.I0(r4_use_xa[gp]), .O(r4_use_xa_lo));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_r4x_hi (.I0(r4_use_xa[gp]), .O(r4_use_xa_hi));
			assign pipe_fb[gp*16 +: 8]     = r4_use_xa_lo ? r4_xa[gp*16 +: 8]     : pipe[SHORT_LAT-2][gp*16 +: 8];
			assign pipe_fb[gp*16 + 8 +: 8] = r4_use_xa_hi ? r4_xa[gp*16 + 8 +: 8] : pipe[SHORT_LAT-2][gp*16 + 8 +: 8];
`elsif SYNTH_KINTEX_ULTRASCALE
			wire r4_use_xa_lo = r4_use_xa[gp];
			wire r4_use_xa_hi = r4_use_xa[gp];
			assign pipe_fb[gp*16 +: 8]     = r4_use_xa_lo ? r4_xa[gp*16 +: 8]     : pipe[SHORT_LAT-2][gp*16 +: 8];
			assign pipe_fb[gp*16 + 8 +: 8] = r4_use_xa_hi ? r4_xa[gp*16 + 8 +: 8] : pipe[SHORT_LAT-2][gp*16 + 8 +: 8];
`else
			assign pipe_fb[gp*16 +: 4]      = r4_use_xa_b[gp * 4 + 0] ? r4_xa[gp*16 +: 4]      : pipe[SHORT_LAT-2][gp*16 +: 4];
			assign pipe_fb[gp*16 + 4 +: 4]  = r4_use_xa_b[gp * 4 + 1] ? r4_xa[gp*16 + 4 +: 4]  : pipe[SHORT_LAT-2][gp*16 + 4 +: 4];
			assign pipe_fb[gp*16 + 8 +: 4]  = r4_use_xa_b[gp * 4 + 2] ? r4_xa[gp*16 + 8 +: 4]  : pipe[SHORT_LAT-2][gp*16 + 8 +: 4];
			assign pipe_fb[gp*16 + 12 +: 4] = r4_use_xa_b[gp * 4 + 3] ? r4_xa[gp*16 + 12 +: 4] : pipe[SHORT_LAT-2][gp*16 + 12 +: 4];
`endif
			wire is_ballot_gp  = (gp < NPHYS) ? is_ballot_g0  : is_ballot_g1;
			wire is_vote_gp    = (gp < NPHYS) ? is_vote_g0    : is_vote_g1;
			wire vote_val_gp   = (gp < NPHYS) ? vote_val_g0   : vote_val_g1;
			wire is_shfl_gp    = (gp < NPHYS) ? is_shfl_g0    : is_shfl_g1;
			wire [4:0] shfl_es_ex;
			wire [4:0] shfl_es_b0a, shfl_es_b0b, shfl_es_b1a, shfl_es_b1b;
			wire [4:0] shfl_es_b2a, shfl_es_b2b, shfl_es_b3a, shfl_es_b3b;
			wire sel_shfl_gp, sel_shfl_gp_0, sel_shfl_gp_1, sel_shfl_gp_2, sel_shfl_gp_3;
`ifdef SYNTH_KINTEX7
			genvar gseb;
			for (gseb = 0; gseb < 5; gseb = gseb + 1) begin : g_se_buf
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seex  (.I0(shfl_es_d[gp][gseb]), .O(shfl_es_ex[gseb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb0a (.I0(shfl_es_d[gp][gseb]), .O(shfl_es_b0a[gseb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb0b (.I0(shfl_es_d[gp][gseb]), .O(shfl_es_b0b[gseb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb1a (.I0(shfl_es_d[gp][gseb]), .O(shfl_es_b1a[gseb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb1b (.I0(shfl_es_d[gp][gseb]), .O(shfl_es_b1b[gseb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb2a (.I0(shfl_es_d[gp][gseb]), .O(shfl_es_b2a[gseb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb2b (.I0(shfl_es_d[gp][gseb]), .O(shfl_es_b2b[gseb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb3a (.I0(shfl_es_d[gp][gseb]), .O(shfl_es_b3a[gseb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb3b (.I0(shfl_es_d[gp][gseb]), .O(shfl_es_b3b[gseb]));
			end
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ssg0 (.I0(sel_shfl_gp), .O(sel_shfl_gp_0));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ssg1 (.I0(sel_shfl_gp), .O(sel_shfl_gp_1));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ssg2 (.I0(sel_shfl_gp), .O(sel_shfl_gp_2));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ssg3 (.I0(sel_shfl_gp), .O(sel_shfl_gp_3));
`elsif SYNTH_KINTEX_ULTRASCALE
			genvar gseb;
			for (gseb = 0; gseb < 5; gseb = gseb + 1) begin : g_se_buf
				assign shfl_es_ex[gseb] = shfl_es_d[gp][gseb];
				assign shfl_es_b0a[gseb] = shfl_es_d[gp][gseb];
				assign shfl_es_b0b[gseb] = shfl_es_d[gp][gseb];
				assign shfl_es_b1a[gseb] = shfl_es_d[gp][gseb];
				assign shfl_es_b1b[gseb] = shfl_es_d[gp][gseb];
				assign shfl_es_b2a[gseb] = shfl_es_d[gp][gseb];
				assign shfl_es_b2b[gseb] = shfl_es_d[gp][gseb];
				assign shfl_es_b3a[gseb] = shfl_es_d[gp][gseb];
				assign shfl_es_b3b[gseb] = shfl_es_d[gp][gseb];
			end
			assign sel_shfl_gp_0 = sel_shfl_gp;
			assign sel_shfl_gp_1 = sel_shfl_gp;
			assign sel_shfl_gp_2 = sel_shfl_gp;
			assign sel_shfl_gp_3 = sel_shfl_gp;
`else
			wire [15:0] ex_s1;
			wire [7:0]  ex_s2;
			wire [3:0]  ex_s3;
			wire [1:0]  ex_s4;
			genvar gex1, gex2, gex3, gex4;
			for (gex1 = 0; gex1 < 16; gex1 = gex1 + 1) begin : g_ex_s1
				assign ex_s1[gex1] = shfl_es_d_ex0[gp][gex1 / 4] ? ((gp < 8) ? s_ex_b0[gex1 * 2 + 1] : s_ex_b1[gex1 * 2 + 1]) : ((gp < 8) ? s_ex_b0[gex1 * 2] : s_ex_b1[gex1 * 2]);
			end
			for (gex2 = 0; gex2 < 8; gex2 = gex2 + 1) begin : g_ex_s2
				assign ex_s2[gex2] = shfl_es_d_ex1[gp][gex2 / 4] ? ex_s1[gex2 * 2 + 1] : ex_s1[gex2 * 2];
			end
			for (gex3 = 0; gex3 < 4; gex3 = gex3 + 1) begin : g_ex_s3
				assign ex_s3[gex3] = shfl_es_d_exhi[gp][2] ? ex_s2[gex3 * 2 + 1] : ex_s2[gex3 * 2];
			end
			for (gex4 = 0; gex4 < 2; gex4 = gex4 + 1) begin : g_ex_s4
				assign ex_s4[gex4] = shfl_es_d_exhi[gp][3] ? ex_s3[gex4 * 2 + 1] : ex_s3[gex4 * 2];
			end
			wire shfl_ex_v = shfl_es_d_exhi[gp][4] ? ex_s4[1] : ex_s4[0];
			assign sel_shfl_gp   = shfl_ok_d[gp] && shfl_ex_v;
			assign sel_shfl_gp_0 = sel_shfl_gp && en_post_ln13[0 * 8 + ((gp / 2) % 8)];
			assign sel_shfl_gp_1 = sel_shfl_gp && en_post_ln13[1 * 8 + ((gp / 2) % 8)];
			assign sel_shfl_gp_2 = sel_shfl_gp && en_post_ln17[0 * 8 + ((gp / 2) % 8)];
			assign sel_shfl_gp_3 = sel_shfl_gp && en_post_ln17[1 * 8 + ((gp / 2) % 8)];
			genvar gn_s, g16, g8, g4, g2;
			for (gn_s = 0; gn_s < 4; gn_s = gn_s + 1) begin : g_sd_nib
				localparam integer NIDX = gp * 4 + gn_s;
				wire [3:0] stg1 [0:15];
				wire [3:0] stg2 [0:7];
				wire [3:0] stg3 [0:3];
				wire [3:0] stg4 [0:1];
				for (g16 = 0; g16 < 16; g16 = g16 + 1) begin : g_s1
					wire s0 = shfl_es_n_b0[NIDX][g16 / 2];
					assign stg1[g16] = s0 ?
						s_d[(g16 * 2 + 1) * 32 + gp[0] * 16 + gn_s * 4 +: 4] :
						s_d[(g16 * 2)     * 32 + gp[0] * 16 + gn_s * 4 +: 4];
				end
				for (g8 = 0; g8 < 8; g8 = g8 + 1) begin : g_s2
					assign stg2[g8] = shfl_es_n_b1[NIDX][g8 / 2] ? stg1[g8 * 2 + 1] : stg1[g8 * 2];
				end
				for (g4 = 0; g4 < 4; g4 = g4 + 1) begin : g_s3
					assign stg3[g4] = shfl_es_n_b2[NIDX][g4 / 2] ? stg2[g4 * 2 + 1] : stg2[g4 * 2];
				end
				for (g2 = 0; g2 < 2; g2 = g2 + 1) begin : g_s4
					assign stg4[g2] = shfl_es_n_b43[NIDX][0] ? stg3[g2 * 2 + 1] : stg3[g2 * 2];
				end
				wire [3:0] nib_val = shfl_es_n_b43[NIDX][1] ? stg4[1] : stg4[0];
				wire sel_nib = (gn_s == 0) ? sel_shfl_gp_0 : (gn_s == 1) ? sel_shfl_gp_1 : (gn_s == 2) ? sel_shfl_gp_2 : sel_shfl_gp_3;
				assign shfl_val_d[gp][gn_s * 4 +: 4] = sel_nib ? nib_val : shfl_self_d[gp][gn_s * 4 +: 4];
			end
`endif
`ifdef SYNTH_KINTEX7
			assign sel_shfl_gp   = shfl_ok_d[gp] && s_ex[shfl_es_ex];
			assign shfl_val_d[gp][1:0]   = sel_shfl_gp_0 ? s_d[{shfl_es_b0a, gp[0], 4'd0} +: 2]  : shfl_self_d[gp][1:0];
			assign shfl_val_d[gp][3:2]   = sel_shfl_gp_0 ? s_d[{shfl_es_b0b, gp[0], 4'd2} +: 2]  : shfl_self_d[gp][3:2];
			assign shfl_val_d[gp][5:4]   = sel_shfl_gp_1 ? s_d[{shfl_es_b1a, gp[0], 4'd4} +: 2]  : shfl_self_d[gp][5:4];
			assign shfl_val_d[gp][7:6]   = sel_shfl_gp_1 ? s_d[{shfl_es_b1b, gp[0], 4'd6} +: 2]  : shfl_self_d[gp][7:6];
			assign shfl_val_d[gp][9:8]   = sel_shfl_gp_2 ? s_d[{shfl_es_b2a, gp[0], 4'd8} +: 2]  : shfl_self_d[gp][9:8];
			assign shfl_val_d[gp][11:10] = sel_shfl_gp_2 ? s_d[{shfl_es_b2b, gp[0], 4'd10} +: 2] : shfl_self_d[gp][11:10];
			assign shfl_val_d[gp][13:12] = sel_shfl_gp_3 ? s_d[{shfl_es_b3a, gp[0], 4'd12} +: 2] : shfl_self_d[gp][13:12];
			assign shfl_val_d[gp][15:14] = sel_shfl_gp_3 ? s_d[{shfl_es_b3b, gp[0], 4'd14} +: 2] : shfl_self_d[gp][15:14];
`elsif SYNTH_KINTEX_ULTRASCALE
			assign sel_shfl_gp   = shfl_ok_d[gp] && s_ex[shfl_es_ex];
			assign shfl_val_d[gp][1:0]   = sel_shfl_gp_0 ? s_d[{shfl_es_b0a, gp[0], 4'd0} +: 2]  : shfl_self_d[gp][1:0];
			assign shfl_val_d[gp][3:2]   = sel_shfl_gp_0 ? s_d[{shfl_es_b0b, gp[0], 4'd2} +: 2]  : shfl_self_d[gp][3:2];
			assign shfl_val_d[gp][5:4]   = sel_shfl_gp_1 ? s_d[{shfl_es_b1a, gp[0], 4'd4} +: 2]  : shfl_self_d[gp][5:4];
			assign shfl_val_d[gp][7:6]   = sel_shfl_gp_1 ? s_d[{shfl_es_b1b, gp[0], 4'd6} +: 2]  : shfl_self_d[gp][7:6];
			assign shfl_val_d[gp][9:8]   = sel_shfl_gp_2 ? s_d[{shfl_es_b2a, gp[0], 4'd8} +: 2]  : shfl_self_d[gp][9:8];
			assign shfl_val_d[gp][11:10] = sel_shfl_gp_2 ? s_d[{shfl_es_b2b, gp[0], 4'd10} +: 2] : shfl_self_d[gp][11:10];
			assign shfl_val_d[gp][13:12] = sel_shfl_gp_3 ? s_d[{shfl_es_b3a, gp[0], 4'd12} +: 2] : shfl_self_d[gp][13:12];
			assign shfl_val_d[gp][15:14] = sel_shfl_gp_3 ? s_d[{shfl_es_b3b, gp[0], 4'd14} +: 2] : shfl_self_d[gp][15:14];
`endif
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_bal_lo  (.I0(is_ballot_gp),  .O(is_ballot_h_lo[gp]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_bal_hi  (.I0(is_ballot_gp),  .O(is_ballot_h_hi[gp]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_vot_lo  (.I0(is_vote_gp),    .O(is_vote_h_lo[gp]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_vot_hi  (.I0(is_vote_gp),    .O(is_vote_h_hi[gp]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_val_lo  (.I0(vote_val_gp),   .O(vote_val_h_lo[gp]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_val_hi  (.I0(vote_val_gp),   .O(vote_val_h_hi[gp]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_shf_lo  (.I0(is_shfl_gp),    .O(is_shfl_h_lo[gp]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign is_ballot_h_lo[gp] = is_ballot_gp;
			assign is_ballot_h_hi[gp] = is_ballot_gp;
			assign is_vote_h_lo[gp] = is_vote_gp;
			assign is_vote_h_hi[gp] = is_vote_gp;
			assign vote_val_h_lo[gp] = vote_val_gp;
			assign vote_val_h_hi[gp] = vote_val_gp;
			assign is_shfl_h_lo[gp] = is_shfl_gp;
`else
			assign is_ballot_h_lo[gp] = is_ballot_gp && en_post_ln4[4];
			assign is_ballot_h_hi[gp] = is_ballot_gp && en_post_ln4[5];
			assign is_vote_h_lo[gp]   = is_vote_gp   && en_post_ln4[6];
			assign is_vote_h_hi[gp]   = is_vote_gp   && en_post_ln4[7];
			assign vote_val_h_lo[gp]  = vote_val_gp  && en_post_ln4[8];
			assign vote_val_h_hi[gp]  = vote_val_gp  && en_post_ln4[9];
			assign is_shfl_h_lo[gp]   = is_shfl_gp   && en_post_ln4[10];
`endif
		end
		wire [G-1:0] stage_grp;
		genvar gg;
		for (gg = 0; gg < G; gg = gg + 1) begin : g_stg_grp
			assign stage_grp[gg] = stage && (gg[GRP_W-1:0] == x_grp_stg);
		end
		for (gp = 0; gp < 32; gp = gp + 1) begin : g_stgw
`ifdef SYNTH_KINTEX7
			wire stg_cond = (gp / NPHYS < G) ? stage_grp[gp / NPHYS] : 1'b0;
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_stgw_l (.I0(stg_cond), .O(stg_we_lo[gp]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_stgw_h (.I0(stg_cond), .O(stg_we_hi[gp]));
`elsif SYNTH_KINTEX_ULTRASCALE
			wire stg_cond = (gp / NPHYS < G) ? stage_grp[gp / NPHYS] : 1'b0;
			assign stg_we_lo[gp] = stg_cond;
			assign stg_we_hi[gp] = stg_cond;
`else
			localparam integer GP_G = gp / NPHYS;
			wire stg_cond = (GP_G < G) ? (sg_g[gp / 4] && st_idle_rep[gp] && (GP_G[GRP_W-1:0] == x_grp_stg)) : 1'b0;
			assign stg_we_lo[gp] = stg_cond;
			assign stg_we_hi[gp] = stg_cond;
			assign stg_we_lo_d0[gp] = stg_cond && en_post_ln_we0[gp];
			assign stg_we_lo_d1[gp] = stg_cond && en_post_ln_we1[gp];
			assign stg_we_lo_f0[gp] = stg_cond && en_post_ln_we2[gp];
			assign stg_we_lo_f1[gp] = stg_cond && en_post_ln_we3[gp];
			assign stg_we_hi_d0[gp] = stg_cond && en_post_ln_we4[gp];
			assign stg_we_hi_d1[gp] = stg_cond && en_post_ln_we5[gp];
			assign stg_we_hi_s[gp]  = stg_cond && en_post_ln_we6[gp];
`endif
		end
	endgenerate

	wire [NPHYS*2-1:0] ib_d_lo, ib_d_hi, iv_d_lo, iv_d_hi, is_d_lo, is_d_hi;
	wire stg_last_st, stg_last_ec0, stg_last_ec1, stg_last_ec2;
	wire emit_st_c, emit_ec0, emit_ec1, emit_ec2;
	wire stg_last_rlo, stg_last_rhi, emit_rlo, emit_rhi;
	wire stg_last_r0, stg_last_r1, stg_last_r2, stg_last_r3;
	wire emit_r0, emit_r1, emit_r2, emit_r3;
`ifdef SYNTH_KINTEX7
	genvar gdl;
	generate
		for (gdl = 0; gdl < NPHYS * 2; gdl = gdl + 1) begin : g_d_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ibdl (.I0(is_ballot_d[gdl]), .O(ib_d_lo[gdl]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ibdh (.I0(is_ballot_d[gdl]), .O(ib_d_hi[gdl]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ivdl (.I0(is_vote_d[gdl]),   .O(iv_d_lo[gdl]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ivdh (.I0(is_vote_d[gdl]),   .O(iv_d_hi[gdl]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_isdl (.I0(is_shfl_d[gdl]),   .O(is_d_lo[gdl]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_isdh (.I0(is_shfl_d[gdl]),   .O(is_d_hi[gdl]));
		end
	endgenerate
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slst  (.I0(stage && x_last), .O(stg_last_st));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slrlo (.I0(stage && x_last), .O(stg_last_rlo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slrhi (.I0(stage && x_last), .O(stg_last_rhi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slec0 (.I0(stage && x_last), .O(stg_last_ec0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slec1 (.I0(stage && x_last), .O(stg_last_ec1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slec2 (.I0(stage && x_last), .O(stg_last_ec2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_emst  (.I0(emit), .O(emit_st_c));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_emrlo (.I0(emit), .O(emit_rlo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_emrhi (.I0(emit), .O(emit_rhi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_emec0 (.I0(emit), .O(emit_ec0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_emec1 (.I0(emit), .O(emit_ec1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_emec2 (.I0(emit), .O(emit_ec2));
	assign stg_last_r0 = stg_last_rlo; assign stg_last_r1 = stg_last_rlo;
	assign stg_last_r2 = stg_last_rhi; assign stg_last_r3 = stg_last_rhi;
	assign emit_r0 = emit_rlo; assign emit_r1 = emit_rlo;
	assign emit_r2 = emit_rhi; assign emit_r3 = emit_rhi;
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar gdl;
	generate
		for (gdl = 0; gdl < NPHYS * 2; gdl = gdl + 1) begin : g_d_buf
			assign ib_d_lo[gdl] = is_ballot_d[gdl];
			assign ib_d_hi[gdl] = is_ballot_d[gdl];
			assign iv_d_lo[gdl] = is_vote_d[gdl];
			assign iv_d_hi[gdl] = is_vote_d[gdl];
			assign is_d_lo[gdl] = is_shfl_d[gdl];
			assign is_d_hi[gdl] = is_shfl_d[gdl];
		end
	endgenerate
	assign stg_last_st = stage && x_last;
	assign stg_last_rlo = stage && x_last;
	assign stg_last_rhi = stage && x_last;
	assign stg_last_ec0 = stage && x_last;
	assign stg_last_ec1 = stage && x_last;
	assign stg_last_ec2 = stage && x_last;
	assign emit_st_c = emit;
	assign emit_rlo = emit;
	assign emit_rhi = emit;
	assign emit_ec0 = emit;
	assign emit_ec1 = emit;
	assign emit_ec2 = emit;
	assign stg_last_r0 = stg_last_rlo; assign stg_last_r1 = stg_last_rlo;
	assign stg_last_r2 = stg_last_rhi; assign stg_last_r3 = stg_last_rhi;
	assign emit_r0 = emit_rlo; assign emit_r1 = emit_rlo;
	assign emit_r2 = emit_rhi; assign emit_r3 = emit_rhi;
`else
	assign ib_d_lo = is_ballot_d;    assign ib_d_hi = is_ballot_d_hi;
	assign iv_d_lo = is_vote_d;      assign iv_d_hi = is_vote_d_hi;
	assign is_d_lo = is_shfl_d;      assign is_d_hi = is_shfl_d_hi;
	assign stg_last_st  = stg_x_r0_pre && en_post_ln14[0];
	assign stg_last_r0  = stg_x_r0_pre && en_post_ln14[1];
	assign stg_last_r1  = stg_x_r1_pre && en_post_ln10[8];
	assign stg_last_r2  = stg_x_r0_pre && en_post_ln14[2];
	assign stg_last_r3  = stg_x_r1_pre && en_post_ln10[9];
	assign stg_last_rlo = stg_last_r0;
	assign stg_last_rhi = stg_last_r2;
	assign stg_last_ec0 = stg_x_ec_pre && en_post_ln14[3];
	assign stg_last_ec1 = stg_x_ec_pre && en_post_ln14[4];
	assign stg_last_ec2 = stg_x_ec_pre && en_post_ln14[5];
	wire   stg_last_ec0_hi = stg_x_ec_pre && en_post_ln14[6];
	wire   stg_last_ec1_hi = stg_x_ec_pre && en_post_ln14[7];
	wire   stg_last_ec2_hi = stg_x_ec_pre && en_post_ln14[8];
	assign emit_st_c = emit_lo_pre && en_post_ln14[9];
	assign emit_r0     = emit_lo_pre && en_post_ln14[10];
	assign emit_r1     = emit_lo_pre && en_post_ln10[10];
	assign emit_r2     = emit_lo_pre && en_post_ln14[11];
	assign emit_r3     = emit_lo_pre && en_post_ln10[11];
	assign emit_rlo  = emit_r0;
	assign emit_rhi  = emit_r2;
	assign emit_ec0  = emit_ec_pre && en_post_ln14[12];
	assign emit_ec1  = emit_ec_pre && en_post_ln14[13];
	assign emit_ec2  = emit_ec_pre && en_post_ln14[14];
	wire   emit_ec0_hi = emit_ec_pre && en_post_ln12[0];
	wire   emit_ec1_hi = emit_ec_pre && en_post_ln12[1];
	wire   emit_ec2_hi = emit_ec_pre && en_post_ln12[2];
`endif

	integer k, kp, k_gn;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st <= S_IDLE;
			e_cnt <= {GRP_W{1'b0}};
			e_cnt_b <= {GRP_W{1'b0}};
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
			e_cnt_b_lo      <= {GRP_W{1'b0}};
			e_cnt_b_hi      <= {GRP_W{1'b0}};
			e_cnt_b_pipe    <= {GRP_W{1'b0}};
			e_cnt_b_nxt     <= {GRP_W{1'b0}};
			e_cnt_b_nxt_ec0 <= {GRP_W{1'b0}};
			e_cnt_b_nxt_ec1 <= {GRP_W{1'b0}};
			e_cnt_b_nxt_ec2 <= {GRP_W{1'b0}};
			e_cnt_b_nxt_nlo <= {GRP_W{1'b0}};
			e_cnt_b_nxt_nhi <= {GRP_W{1'b0}};
`endif
			for (k = 0; k < SHORT_LAT; k = k + 1)
				pipe[k] <= {EW{1'b0}};
			pipe_v_s6_rep <= 8'd0;
			is_ballot_d <= {(NPHYS*2){1'b0}};
			is_vote_d   <= {(NPHYS*2){1'b0}};
			is_shfl_d   <= {(NPHYS*2){1'b0}};
			shfl_ok_d   <= {(NPHYS*2){1'b0}};
			vote_val_d  <= {(NPHYS*2){1'b0}};
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
			is_ballot_d_hi <= {(NPHYS*2){1'b0}};
			is_vote_d_hi   <= {(NPHYS*2){1'b0}};
			is_shfl_d_hi   <= {(NPHYS*2){1'b0}};
			vote_val_d_hi  <= {(NPHYS*2){1'b0}};
`endif
			for (kp = 0; kp < NPHYS * 2; kp = kp + 1) begin
				bal_h_d[kp]     <= 16'd0;
				shfl_es_d[kp]   <= 5'd0;
				shfl_self_d[kp] <= 16'd0;
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
				shfl_es_d_ex0[kp]  <= 4'd0;
				shfl_es_d_ex1[kp]  <= 2'd0;
				shfl_es_d_exhi[kp] <= 3'd0;
				for (k_gn = 0; k_gn < 4; k_gn = k_gn + 1) begin
					shfl_es_n_b43[kp*4 + k_gn] <= 2'd0;
					shfl_es_n_b2[kp*4 + k_gn]  <= 2'd0;
					shfl_es_n_b1[kp*4 + k_gn]  <= 4'd0;
					shfl_es_n_b0[kp*4 + k_gn]  <= 8'd0;
				end
`endif
			end
		end else begin
			if (emit_ctrl) begin
`ifdef SYNTH_KINTEX7
				pipe[0][EW-1:DW] <= {wrd, x_warp, e_cnt_b, x_uop[ATG_UOP_RD +: 7], z_lanes};
`elsif SYNTH_KINTEX_ULTRASCALE
				pipe[0][EW-1:DW] <= {wrd, x_warp, e_cnt_b, x_uop[ATG_UOP_RD +: 7], z_lanes};
`else
				pipe[0][EW-1:DW] <= {wrd, x_warp, e_cnt_b_pipe, x_uop[ATG_UOP_RD +: 7], z_lanes};
`endif
			end else
				pipe[0][EW-1:DW] <= {(EW-DW){1'b0}};

			pipe[0][DW-1:0] <= {DW{1'b0}};
			for (kp = 0; kp < NPHYS * 2; kp = kp + 1) begin
				is_ballot_d[kp] <= is_ballot_h_lo[kp];
				is_vote_d[kp]   <= is_vote_h_lo[kp];
				is_shfl_d[kp]   <= is_shfl_h_lo[kp];
				shfl_ok_d[kp]   <= shfl_ok_h[kp];
				bal_h_d[kp]     <= bal_h[kp];
				vote_val_d[kp]  <= vote_val_h_lo[kp];
				shfl_es_d[kp]   <= shfl_es_h[kp];
				shfl_self_d[kp] <= shfl_self_h[kp];
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
				is_ballot_d_hi[kp] <= is_ballot_h_hi[kp];
				is_vote_d_hi[kp]   <= is_vote_h_hi[kp];
				is_shfl_d_hi[kp]   <= is_shfl_h_lo[kp];
				vote_val_d_hi[kp]  <= vote_val_h_hi[kp];
				shfl_es_d_ex0[kp]  <= {4{shfl_es_h_ex0[kp]}};
				shfl_es_d_ex1[kp]  <= {2{shfl_es_h_ex1[kp]}};
				shfl_es_d_exhi[kp] <= shfl_es_h[kp][4:2];
				for (k_gn = 0; k_gn < 4; k_gn = k_gn + 1) begin
					shfl_es_n_b43[kp*4 + k_gn] <= shfl_es_h[kp][4:3];
					shfl_es_n_b2[kp*4 + k_gn]  <= {2{shfl_es_h[kp][2]}};
					shfl_es_n_b1[kp*4 + k_gn]  <= {4{shfl_es_h_b1[kp*4 + k_gn]}};
					shfl_es_n_b0[kp*4 + k_gn]  <= {8{shfl_es_h_b0[kp*4 + k_gn]}};
				end
`endif
			end

			pipe[1][EW-1:DW] <= pipe[0][EW-1:DW];
			for (kp = 0; kp < NPHYS * 2; kp = kp + 1) begin
				pipe[1][kp*16 +: 8] <= ib_d_lo[kp] ? bal_h_d[kp][7:0] :
				                       iv_d_lo[kp] ? {8{vote_val_d[kp]}} :
				                       is_d_lo[kp] ? shfl_val_d[kp][7:0] :
				                       pipe[0][kp*16 +: 8];

`ifdef SYNTH_KINTEX7
				pipe[1][kp*16 + 8 +: 8] <= ib_d_hi[kp] ? bal_h_d[kp][15:8] :
				                          iv_d_hi[kp] ? {8{vote_val_d[kp]}} :
				                          is_d_hi[kp] ? shfl_val_d[kp][15:8] :
				                          pipe[0][kp*16 + 8 +: 8];
`elsif SYNTH_KINTEX_ULTRASCALE
				pipe[1][kp*16 + 8 +: 8] <= ib_d_hi[kp] ? bal_h_d[kp][15:8] :
				                          iv_d_hi[kp] ? {8{vote_val_d[kp]}} :
				                          is_d_hi[kp] ? shfl_val_d[kp][15:8] :
				                          pipe[0][kp*16 + 8 +: 8];
`else
				pipe[1][kp*16 + 8 +: 8] <= ib_d_hi[kp] ? bal_h_d[kp][15:8] :
				                          iv_d_hi[kp] ? {8{vote_val_d_hi[kp]}} :
				                          is_d_hi[kp] ? shfl_val_d[kp][15:8] :
				                          pipe[0][kp*16 + 8 +: 8];
`endif
			end

			for (k = 2; k < SHORT_LAT; k = k + 1)
				pipe[k] <= pipe[k-1];
			pipe_v_s6_rep <= {8{pipe[SHORT_LAT-2][EW-1]}};

			if (stg_last_st) begin
				st <= S_EMIT;
				e_cnt <= {GRP_W{1'b0}};
				e_cnt_b <= {GRP_W{1'b0}};
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
				e_cnt_b_lo      <= {GRP_W{1'b0}};
				e_cnt_b_hi      <= {GRP_W{1'b0}};
				e_cnt_b_pipe    <= {GRP_W{1'b0}};
				e_cnt_b_nxt     <= {GRP_W{1'b0}};
				e_cnt_b_nxt_ec0 <= {GRP_W{1'b0}};
				e_cnt_b_nxt_ec1 <= {GRP_W{1'b0}};
				e_cnt_b_nxt_ec2 <= {GRP_W{1'b0}};
				e_cnt_b_nxt_nlo <= {GRP_W{1'b0}};
				e_cnt_b_nxt_nhi <= {GRP_W{1'b0}};
`endif
			end else if (emit_st_c) begin
`ifdef SYNTH_KINTEX7
				if (e_last) begin
`elsif SYNTH_KINTEX_ULTRASCALE
				if (e_last) begin
`else
				if (e_last_ctl) begin
`endif
					st <= S_IDLE;
				end else begin
					e_cnt <= e_cnt_next;
					e_cnt_b <= e_cnt_next;
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
					e_cnt_b_lo      <= e_cnt_next;
					e_cnt_b_hi      <= e_cnt_next;
					e_cnt_b_pipe    <= e_cnt_next;
					e_cnt_b_nxt     <= e_cnt_next;
					e_cnt_b_nxt_ec0 <= e_cnt_next_ec0;
					e_cnt_b_nxt_ec1 <= e_cnt_next_ec1;
					e_cnt_b_nxt_ec2 <= e_cnt_next_ec2;
					e_cnt_b_nxt_nlo <= e_cnt_next_nlo;
					e_cnt_b_nxt_nhi <= e_cnt_next_nhi;
`endif
				end
			end
		end
	end

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st_idle_rep[7:0] <= 8'hFF;
		end else if (stg_last_r0) begin
			st_idle_rep[7:0] <= 8'd0;
`ifdef SYNTH_KINTEX7
		end else if (emit_r0 && e_last) begin
`elsif SYNTH_KINTEX_ULTRASCALE
		end else if (emit_r0 && e_last) begin
`else
		end else if (emit_r0 && e_last_r0) begin
`endif
			st_idle_rep[7:0] <= 8'hFF;
		end
	end
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st_idle_rep[15:8] <= 8'hFF;
		end else if (stg_last_r1) begin
			st_idle_rep[15:8] <= 8'd0;
`ifdef SYNTH_KINTEX7
		end else if (emit_r1 && e_last) begin
`elsif SYNTH_KINTEX_ULTRASCALE
		end else if (emit_r1 && e_last) begin
`else
		end else if (emit_r1 && e_last_r1) begin
`endif
			st_idle_rep[15:8] <= 8'hFF;
		end
	end
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st_idle_rep[23:16] <= 8'hFF;
		end else if (stg_last_r2) begin
			st_idle_rep[23:16] <= 8'd0;
`ifdef SYNTH_KINTEX7
		end else if (emit_r2 && e_last) begin
`elsif SYNTH_KINTEX_ULTRASCALE
		end else if (emit_r2 && e_last) begin
`else
		end else if (emit_r2 && e_last_r2) begin
`endif
			st_idle_rep[23:16] <= 8'hFF;
		end
	end
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st_idle_rep[31:24] <= 8'hFF;
		end else if (stg_last_r3) begin
			st_idle_rep[31:24] <= 8'd0;
`ifdef SYNTH_KINTEX7
		end else if (emit_r3 && e_last) begin
`elsif SYNTH_KINTEX_ULTRASCALE
		end else if (emit_r3 && e_last) begin
`else
		end else if (emit_r3 && e_last_r3) begin
`endif
			st_idle_rep[31:24] <= 8'hFF;
		end
	end
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			e_cnt_rep[0 +: (NPHYS*GRP_W)] <= {(NPHYS*GRP_W){1'b0}};
		end else begin
`ifdef SYNTH_KINTEX7
			if (stg_last_ec0)
				e_cnt_rep[0 +: (NPHYS*GRP_W)] <= {(NPHYS*GRP_W){1'b0}};
			else if (emit_ec0 && !e_last)
				e_cnt_rep[0 +: (NPHYS*GRP_W)] <= {(NPHYS){e_cnt_next}};
`elsif SYNTH_KINTEX_ULTRASCALE
			if (stg_last_ec0)
				e_cnt_rep[0 +: (NPHYS*GRP_W)] <= {(NPHYS*GRP_W){1'b0}};
			else if (emit_ec0 && !e_last)
				e_cnt_rep[0 +: (NPHYS*GRP_W)] <= {(NPHYS){e_cnt_next}};
`else
			if (stg_last_ec0)
				e_cnt_rep[0 +: (NPHYS*GRP_W/2)] <= {(NPHYS*GRP_W/2){1'b0}};
			else if (emit_ec0 && !e_last_ec0)
				e_cnt_rep[0 +: (NPHYS*GRP_W/2)] <= {(NPHYS/2){e_cnt_next_ec0}};
			if (stg_last_ec0_hi)
				e_cnt_rep[(NPHYS*GRP_W/2) +: (NPHYS*GRP_W/2)] <= {(NPHYS*GRP_W/2){1'b0}};
			else if (emit_ec0_hi && !e_last_ec0)
				e_cnt_rep[(NPHYS*GRP_W/2) +: (NPHYS*GRP_W/2)] <= {(NPHYS/2){e_cnt_next_ec0}};
`endif
		end
	end
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			e_cnt_rep[(NPHYS*GRP_W) +: (NPHYS*GRP_W)] <= {(NPHYS*GRP_W){1'b0}};
		end else begin
`ifdef SYNTH_KINTEX7
			if (stg_last_ec1)
				e_cnt_rep[(NPHYS*GRP_W) +: (NPHYS*GRP_W)] <= {(NPHYS*GRP_W){1'b0}};
			else if (emit_ec1 && !e_last)
				e_cnt_rep[(NPHYS*GRP_W) +: (NPHYS*GRP_W)] <= {(NPHYS){e_cnt_next}};
`elsif SYNTH_KINTEX_ULTRASCALE
			if (stg_last_ec1)
				e_cnt_rep[(NPHYS*GRP_W) +: (NPHYS*GRP_W)] <= {(NPHYS*GRP_W){1'b0}};
			else if (emit_ec1 && !e_last)
				e_cnt_rep[(NPHYS*GRP_W) +: (NPHYS*GRP_W)] <= {(NPHYS){e_cnt_next}};
`else
			if (stg_last_ec1)
				e_cnt_rep[(NPHYS*GRP_W) +: (NPHYS*GRP_W/2)] <= {(NPHYS*GRP_W/2){1'b0}};
			else if (emit_ec1 && !e_last_ec1)
				e_cnt_rep[(NPHYS*GRP_W) +: (NPHYS*GRP_W/2)] <= {(NPHYS/2){e_cnt_next_ec1}};
			if (stg_last_ec1_hi)
				e_cnt_rep[(NPHYS*GRP_W + NPHYS*GRP_W/2) +: (NPHYS*GRP_W/2)] <= {(NPHYS*GRP_W/2){1'b0}};
			else if (emit_ec1_hi && !e_last_ec1)
				e_cnt_rep[(NPHYS*GRP_W + NPHYS*GRP_W/2) +: (NPHYS*GRP_W/2)] <= {(NPHYS/2){e_cnt_next_ec1}};
`endif
		end
	end
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			e_cnt_rep[(2*NPHYS*GRP_W) +: (NPHYS*GRP_W)] <= {(NPHYS*GRP_W){1'b0}};
		end else begin
`ifdef SYNTH_KINTEX7
			if (stg_last_ec2)
				e_cnt_rep[(2*NPHYS*GRP_W) +: (NPHYS*GRP_W)] <= {(NPHYS*GRP_W){1'b0}};
			else if (emit_ec2 && !e_last)
				e_cnt_rep[(2*NPHYS*GRP_W) +: (NPHYS*GRP_W)] <= {(NPHYS){e_cnt_next}};
`elsif SYNTH_KINTEX_ULTRASCALE
			if (stg_last_ec2)
				e_cnt_rep[(2*NPHYS*GRP_W) +: (NPHYS*GRP_W)] <= {(NPHYS*GRP_W){1'b0}};
			else if (emit_ec2 && !e_last)
				e_cnt_rep[(2*NPHYS*GRP_W) +: (NPHYS*GRP_W)] <= {(NPHYS){e_cnt_next}};
`else
			if (stg_last_ec2)
				e_cnt_rep[(2*NPHYS*GRP_W) +: (NPHYS*GRP_W/2)] <= {(NPHYS*GRP_W/2){1'b0}};
			else if (emit_ec2 && !e_last_ec2)
				e_cnt_rep[(2*NPHYS*GRP_W) +: (NPHYS*GRP_W/2)] <= {(NPHYS/2){e_cnt_next_ec2}};
			if (stg_last_ec2_hi)
				e_cnt_rep[(2*NPHYS*GRP_W + NPHYS*GRP_W/2) +: (NPHYS*GRP_W/2)] <= {(NPHYS*GRP_W/2){1'b0}};
			else if (emit_ec2_hi && !e_last_ec2)
				e_cnt_rep[(2*NPHYS*GRP_W + NPHYS*GRP_W/2) +: (NPHYS*GRP_W/2)] <= {(NPHYS/2){e_cnt_next_ec2}};
`endif
		end
	end
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
	genvar ge_q;
	generate
		for (ge_q = 0; ge_q < 8; ge_q = ge_q + 1) begin : g_ec_n_rep
			wire stg_ec_n_lo  = stg_x_ecn_lo[ge_q / 4] && en_post_ln7[ge_q];
			wire stg_ec_n_hi  = stg_x_ecn_hi[ge_q / 4] && en_post_ln16[ge_q];
			wire emit_ec_n_lo = emit_ecn_pre_lo[ge_q / 4] && en_post_ln7[8 + ge_q]  && !e_last_ecn_lo[ge_q / 4];
			wire emit_ec_n_hi = emit_ecn_pre_hi[ge_q / 4] && en_post_ln16[8 + ge_q] && !e_last_ecn_hi[ge_q / 4];
			wire [GRP_W-1:0] ec_nxt_lo = e_cnt_next_nlo & {GRP_W{en_post_ln18[ge_q]}};
			wire [GRP_W-1:0] ec_nxt_hi = e_cnt_next_nhi & {GRP_W{en_post_ln18[8 + ge_q]}};
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					e_cnt_n_rep[ge_q*NPHYS*GRP_W +: (NPHYS*GRP_W/2)] <= {(NPHYS*GRP_W/2){1'b0}};
				end else if (stg_ec_n_lo) begin
					e_cnt_n_rep[ge_q*NPHYS*GRP_W +: (NPHYS*GRP_W/2)] <= {(NPHYS*GRP_W/2){1'b0}};
				end else if (emit_ec_n_lo) begin
					e_cnt_n_rep[ge_q*NPHYS*GRP_W +: (NPHYS*GRP_W/2)] <= {(NPHYS/2){ec_nxt_lo}};
				end
			end
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					e_cnt_n_rep[(ge_q*NPHYS*GRP_W + NPHYS*GRP_W/2) +: (NPHYS*GRP_W/2)] <= {(NPHYS*GRP_W/2){1'b0}};
				end else if (stg_ec_n_hi) begin
					e_cnt_n_rep[(ge_q*NPHYS*GRP_W + NPHYS*GRP_W/2) +: (NPHYS*GRP_W/2)] <= {(NPHYS*GRP_W/2){1'b0}};
				end else if (emit_ec_n_hi) begin
					e_cnt_n_rep[(ge_q*NPHYS*GRP_W + NPHYS*GRP_W/2) +: (NPHYS*GRP_W/2)] <= {(NPHYS/2){ec_nxt_hi}};
				end
			end
		end
	endgenerate
`endif

	/* The staging registers (no reset: written before they are read). */
	integer m;
	always @(posedge clk) begin
		for (m = 0; m < 32; m = m + 1) begin
`ifdef SYNTH_KINTEX7
			if (stg_we_lo[m]) begin
				s_d[m*32 +: 16] <= x_a[(m % NPHYS)*32 +: 16];
				s_nz_b0[m] <= (x_a[(m % NPHYS)*32 +: 8] != 8'd0);
				s_nz_b1[m] <= (x_a[(m % NPHYS)*32 + 8 +: 8] != 8'd0);
				s_ex[m] <= x_mask[m % NPHYS];
				s_ok[m] <= c_ok[m % NPHYS];
				s_ok_hi_a[m] <= c_ok_hi_a[m % NPHYS];
				s_ok_hi_b[m] <= c_ok_hi_b[m % NPHYS];
				s_need_ok_hi[m] <= c_need_ok_hi[m % NPHYS];
			end
			if (stg_we_hi[m]) begin
				s_d[m*32 + 16 +: 16] <= x_a[(m % NPHYS)*32 + 16 +: 16];
				s_nz_b2[m] <= (x_a[(m % NPHYS)*32 + 16 +: 8] != 8'd0);
				s_nz_b3[m] <= (x_a[(m % NPHYS)*32 + 24 +: 8] != 8'd0);
				s_src[m*5 +: 5] <= c_src[(m % NPHYS)*5 +: 5];
			end
`elsif SYNTH_KINTEX_ULTRASCALE
			if (stg_we_lo[m]) begin
				s_d[m*32 +: 16] <= x_a[(m % NPHYS)*32 +: 16];
				s_nz_b0[m] <= (x_a[(m % NPHYS)*32 +: 8] != 8'd0);
				s_nz_b1[m] <= (x_a[(m % NPHYS)*32 + 8 +: 8] != 8'd0);
				s_ex[m] <= x_mask[m % NPHYS];
				s_ok[m] <= c_ok[m % NPHYS];
				s_ok_hi_a[m] <= c_ok_hi_a[m % NPHYS];
				s_ok_hi_b[m] <= c_ok_hi_b[m % NPHYS];
				s_need_ok_hi[m] <= c_need_ok_hi[m % NPHYS];
			end
			if (stg_we_hi[m]) begin
				s_d[m*32 + 16 +: 16] <= x_a[(m % NPHYS)*32 + 16 +: 16];
				s_nz_b2[m] <= (x_a[(m % NPHYS)*32 + 16 +: 8] != 8'd0);
				s_nz_b3[m] <= (x_a[(m % NPHYS)*32 + 24 +: 8] != 8'd0);
				s_src[m*5 +: 5] <= c_src[(m % NPHYS)*5 +: 5];
			end
`else
			if (stg_we_lo_d0[m]) begin
				s_d[m*32 +: 8] <= x_a[(m % NPHYS)*32 +: 8];
				s_nz_b0[m] <= (x_a[(m % NPHYS)*32 +: 8] != 8'd0);
			end
			if (stg_we_lo_d1[m]) begin
				s_d[m*32 + 8 +: 8] <= x_a[(m % NPHYS)*32 + 8 +: 8];
				s_nz_b1[m] <= (x_a[(m % NPHYS)*32 + 8 +: 8] != 8'd0);
			end
			if (stg_we_lo_f0[m]) begin
				s_ex[m]    <= x_mask[m % NPHYS];
				s_ex_b0[m] <= x_mask[m % NPHYS];
				s_ex_b1[m] <= x_mask[m % NPHYS];
			end
			if (stg_we_lo_f1[m]) begin
				s_ok[m] <= c_ok[m % NPHYS];
				s_ok_hi_a[m] <= c_ok_hi_a[m % NPHYS];
				s_ok_hi_b[m] <= c_ok_hi_b[m % NPHYS];
				s_need_ok_hi[m] <= c_need_ok_hi[m % NPHYS];
			end
			if (stg_we_hi_d0[m]) begin
				s_d[m*32 + 16 +: 8] <= x_a[(m % NPHYS)*32 + 16 +: 8];
				s_nz_b2[m] <= (x_a[(m % NPHYS)*32 + 16 +: 8] != 8'd0);
			end
			if (stg_we_hi_d1[m]) begin
				s_d[m*32 + 24 +: 8] <= x_a[(m % NPHYS)*32 + 24 +: 8];
				s_nz_b3[m] <= (x_a[(m % NPHYS)*32 + 24 +: 8] != 8'd0);
			end
			if (stg_we_hi_s[m])
				s_src[m*5 +: 5] <= c_src[(m % NPHYS)*5 +: 5];
`endif
		end
	end

	wire [EW-1:0] o = pipe[SHORT_LAT-1];
	generate
	if (SHORT_LAT > 6) begin : g_lat7
		wire [EW-1:0] o_s6 = pipe[5];
		(* shreg_extract = "no" *) reg r6_valid;
		(* shreg_extract = "no", keep = "true" *) reg [7:0] r6_valid_rep;
		(* shreg_extract = "no" *) reg [WARP_W-1:0] r6_warp;
		(* shreg_extract = "no" *) reg [GRP_W-1:0]  r6_grp;
		(* shreg_extract = "no" *) reg [6:0]        r6_rd;
		(* shreg_extract = "no" *) reg [NPHYS-1:0]  r6_lanes;
		(* shreg_extract = "no" *) reg [DW-1:0]     r6_data;
		integer g_l7;
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				r6_valid     <= 1'b0;
				r6_valid_rep <= 8'd0;
				r6_warp      <= {WARP_W{1'b0}};
				r6_grp       <= {GRP_W{1'b0}};
				r6_rd        <= 7'd0;
				r6_lanes     <= {NPHYS{1'b0}};
			end else begin
`ifdef SYNTH_KINTEX7
				r6_valid     <= r5_valid ? 1'b1 : o_s6[EW-1];
				r6_valid_rep <= {8{r5_valid ? 1'b1 : o_s6[EW-1]}};
				r6_warp      <= r5_valid ? r5_warp : o_s6[EW-2 -: WARP_W];
				r6_grp       <= r5_valid ? r5_grp  : o_s6[EW-2-WARP_W -: GRP_W];
				r6_rd        <= r5_valid ? r5_rd   : o_s6[EW-2-WARP_W-GRP_W -: 7];
				r6_lanes     <= r5_valid ? r5_mask : o_s6[DW +: NPHYS];
`elsif SYNTH_KINTEX_ULTRASCALE
				r6_valid     <= r5_valid ? 1'b1 : o_s6[EW-1];
				r6_valid_rep <= {8{r5_valid ? 1'b1 : o_s6[EW-1]}};
				r6_warp      <= r5_valid ? r5_warp : o_s6[EW-2 -: WARP_W];
				r6_grp       <= r5_valid ? r5_grp  : o_s6[EW-2-WARP_W -: GRP_W];
				r6_rd        <= r5_valid ? r5_rd   : o_s6[EW-2-WARP_W-GRP_W -: 7];
				r6_lanes     <= r5_valid ? r5_mask : o_s6[DW +: NPHYS];
`else
				r6_valid     <= r5_valid_rep[0] ? 1'b1 : o_s6[EW-1];
				r6_valid_rep <= {8{r5_valid_rep[0] ? 1'b1 : o_s6[EW-1]}};
				r6_warp      <= r5_valid_rep[1] ? r5_warp : o_s6[EW-2 -: WARP_W];
				r6_grp       <= r5_valid_rep[1] ? r5_grp  : o_s6[EW-2-WARP_W -: GRP_W];
				r6_rd        <= r5_valid_rep[2] ? r5_rd   : o_s6[EW-2-WARP_W-GRP_W -: 7];
				r6_lanes[NPHYS/2-1:0]       <= r5_valid_rep[3] ? r5_mask[NPHYS/2-1:0]       : o_s6[DW +: NPHYS/2];
				r6_lanes[NPHYS-1:NPHYS/2]   <= r5_valid_rep[4] ? r5_mask[NPHYS-1:NPHYS/2]   : o_s6[DW + NPHYS/2 +: (NPHYS - NPHYS/2)];
`endif
			end
		end
		always @(posedge clk) begin
			if (SHORT_LAT >= 8) begin
`ifdef SYNTH_KINTEX7
				for (g_l7 = 0; g_l7 < NPHYS * 2; g_l7 = g_l7 + 1)
					r6_data[g_l7*16 +: 16] <= r5_use_xa[g_l7] ? r5_xa[g_l7*16 +: 16] : o_s6[g_l7*16 +: 16];
`elsif SYNTH_KINTEX_ULTRASCALE
				for (g_l7 = 0; g_l7 < NPHYS * 2; g_l7 = g_l7 + 1)
					r6_data[g_l7*16 +: 16] <= r5_use_xa[g_l7] ? r5_xa[g_l7*16 +: 16] : o_s6[g_l7*16 +: 16];
`else
				for (g_l7 = 0; g_l7 < NPHYS * 8; g_l7 = g_l7 + 1)
					r6_data[g_l7*4 +: 4] <= r5_use_xa_b[g_l7] ? r5_xa[g_l7*4 +: 4] : o_s6[g_l7*4 +: 4];
`endif
			end else begin
				for (g_l7 = 0; g_l7 < NPHYS * 2; g_l7 = g_l7 + 1)
					r6_data[g_l7*16 +: 16] <= r5_use_qa[g_l7] ? qa_all[g_l7*16 +: 16] :
					                           r5_use_qb[g_l7] ? qb_all[g_l7*16 +: 16] :
					                           r5_use_xa[g_l7] ? r5_xa[g_l7*16 +: 16]  :
					                           o_s6[g_l7*16 +: 16];
			end
		end
		if (SHORT_LAT == 7) begin : g_out7
			assign s_valid     = r6_valid;
			assign s_valid_rep = r6_valid_rep;
			assign s_warp      = r6_warp;
			assign s_grp       = r6_grp;
			assign s_rd        = r6_rd;
			assign s_lanes     = r6_lanes;
			assign s_data      = r6_data;
		end else begin : g_out_gt7
			localparam integer EXTRA7 = SHORT_LAT - 7;
			(* shreg_extract = "no" *) reg [EXTRA7-1:0]     ex_valid;
			(* shreg_extract = "no", keep = "true" *) reg [7:0] ex_valid_rep [0:EXTRA7-1];
			(* shreg_extract = "no" *) reg [WARP_W-1:0]    ex_warp  [0:EXTRA7-1];
			(* shreg_extract = "no" *) reg [GRP_W-1:0]     ex_grp   [0:EXTRA7-1];
			(* shreg_extract = "no" *) reg [6:0]           ex_rd    [0:EXTRA7-1];
			(* shreg_extract = "no" *) reg [NPHYS-1:0]     ex_lanes [0:EXTRA7-1];
			(* shreg_extract = "no" *) reg [DW-1:0]        ex_data  [0:EXTRA7-1];
			integer ke7, g_l8;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					ex_valid <= {EXTRA7{1'b0}};
					for (ke7 = 0; ke7 < EXTRA7; ke7 = ke7 + 1) begin
						ex_valid_rep[ke7] <= 8'd0;
						ex_warp[ke7]      <= {WARP_W{1'b0}};
						ex_grp[ke7]       <= {GRP_W{1'b0}};
						ex_rd[ke7]        <= 7'd0;
						ex_lanes[ke7]     <= {NPHYS{1'b0}};
					end
				end else begin
					ex_valid[0]     <= r6_valid;
					ex_valid_rep[0] <= r6_valid_rep;
					ex_warp[0]      <= r6_warp;
					ex_grp[0]       <= r6_grp;
					ex_rd[0]        <= r6_rd;
					ex_lanes[0]     <= r6_lanes;
					for (ke7 = 1; ke7 < EXTRA7; ke7 = ke7 + 1) begin
						ex_valid[ke7]     <= ex_valid[ke7-1];
						ex_valid_rep[ke7] <= ex_valid_rep[ke7-1];
						ex_warp[ke7]      <= ex_warp[ke7-1];
						ex_grp[ke7]       <= ex_grp[ke7-1];
						ex_rd[ke7]        <= ex_rd[ke7-1];
						ex_lanes[ke7]     <= ex_lanes[ke7-1];
					end
				end
			end
			always @(posedge clk) begin
				for (g_l8 = 0; g_l8 < NPHYS * 8; g_l8 = g_l8 + 1)
					ex_data[0][g_l8*4 +: 4] <= r6_use_qa_b[g_l8] ? qa_all[g_l8*4 +: 4] :
					                           r6_use_qb_b[g_l8] ? qb_all[g_l8*4 +: 4] :
					                           r6_data[g_l8*4 +: 4];
				for (ke7 = 1; ke7 < EXTRA7; ke7 = ke7 + 1)
					ex_data[ke7] <= ex_data[ke7-1];
			end
			assign s_valid     = ex_valid[EXTRA7-1];
			assign s_valid_rep = ex_valid_rep[EXTRA7-1];
			assign s_warp      = ex_warp[EXTRA7-1];
			assign s_grp       = ex_grp[EXTRA7-1];
			assign s_rd        = ex_rd[EXTRA7-1];
			assign s_lanes     = ex_lanes[EXTRA7-1];
			assign s_data      = ex_data[EXTRA7-1];
		end
		wire unused_o_lat7 = &{1'b0, o, r5_valid_rep, pipe_v_s6_rep};
	end else begin : g_lat6
`ifdef SYNTH_KINTEX7
		assign s_valid = r5_valid ? 1'b1 : o[EW-1];
		assign s_valid_rep = r5_valid_rep | pipe_v_s6_rep;
		assign s_warp  = r5_valid ? r5_warp : o[EW-2 -: WARP_W];
		assign s_grp   = r5_valid ? r5_grp : o[EW-2-WARP_W -: GRP_W];
		assign s_rd    = r5_valid ? r5_rd : o[EW-2-WARP_W-GRP_W -: 7];
		assign s_lanes = r5_valid ? r5_mask : o[DW +: NPHYS];

		genvar g_sd;
		for (g_sd = 0; g_sd < NPHYS * 2; g_sd = g_sd + 1) begin : g_s_data
			assign s_data[g_sd*16 +: 16] = r5_use_qa[g_sd] ? qa_all[g_sd*16 +: 16] :
			                               r5_use_qb[g_sd] ? qb_all[g_sd*16 +: 16] :
			                               r5_use_xa[g_sd] ? r5_xa[g_sd*16 +: 16]  :
			                               o[g_sd*16 +: 16];
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		assign s_valid = r5_valid ? 1'b1 : o[EW-1];
		assign s_valid_rep = r5_valid_rep | pipe_v_s6_rep;
		assign s_warp  = r5_valid ? r5_warp : o[EW-2 -: WARP_W];
		assign s_grp   = r5_valid ? r5_grp : o[EW-2-WARP_W -: GRP_W];
		assign s_rd    = r5_valid ? r5_rd : o[EW-2-WARP_W-GRP_W -: 7];
		assign s_lanes = r5_valid ? r5_mask : o[DW +: NPHYS];

		genvar g_sd;
		for (g_sd = 0; g_sd < NPHYS * 2; g_sd = g_sd + 1) begin : g_s_data
			assign s_data[g_sd*16 +: 16] = r5_use_qa[g_sd] ? qa_all[g_sd*16 +: 16] :
			                               r5_use_qb[g_sd] ? qb_all[g_sd*16 +: 16] :
			                               r5_use_xa[g_sd] ? r5_xa[g_sd*16 +: 16]  :
			                               o[g_sd*16 +: 16];
		end
`else
		assign s_valid = r5_valid_rep[0] ? 1'b1 : o[EW-1];
		assign s_valid_rep = r5_valid_rep | pipe_v_s6_rep;
		assign s_warp  = r5_valid_rep[1] ? r5_warp : o[EW-2 -: WARP_W];
		assign s_grp   = r5_valid_rep[1] ? r5_grp : o[EW-2-WARP_W -: GRP_W];
		assign s_rd    = r5_valid_rep[2] ? r5_rd : o[EW-2-WARP_W-GRP_W -: 7];
		assign s_lanes[NPHYS/2-1:0]     = r5_valid_rep[3] ? r5_mask[NPHYS/2-1:0]     : o[DW +: NPHYS/2];
		assign s_lanes[NPHYS-1:NPHYS/2] = r5_valid_rep[4] ? r5_mask[NPHYS-1:NPHYS/2] : o[DW + NPHYS/2 +: (NPHYS - NPHYS/2)];

		genvar g_sd;
		for (g_sd = 0; g_sd < NPHYS * 8; g_sd = g_sd + 1) begin : g_s_data
			assign s_data[g_sd*4 +: 4] = r5_use_qa_b[g_sd] ? qa_all[g_sd*4 +: 4] :
			                             r5_use_qb_b[g_sd] ? qb_all[g_sd*4 +: 4] :
			                             r5_use_xa_b[g_sd] ? r5_xa[g_sd*4 +: 4]  :
			                             o[g_sd*4 +: 4];
		end
`endif
	end
	endgenerate

`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
	wire unused_ln_asic = &{1'b0, stage, sg, en_post_ln20[15:9], ec_rep_co_unused};
`endif
	wire unused_ok = &{1'b0, x_sbe, x_pc, x_c, x_mask[2*NPHYS-1:NPHYS], x_info,
		x_uop, sub[4:3], ex_g, pipe_fb, (NWARPS != 0)};
endmodule

/*
 * Six-cycle IEEE-754 fp32 add/sub for quad derivatives under 13-FO4 ASIC
 * constraints (splits normalize shift and exponent selection across Stage 4/5).
 */
module atg_su_lane_fp_sub (
	input wire clk,
	input wire rst_n,
	input wire i_valid,
	input wire [31:0] i_a,
	input wire [31:0] i_b,
	input wire i_sub,
	output wire o_valid,
	output wire [31:0] o_r
);
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_fps, en_post_fps1, en_post_fps2;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			en_post_fps  <= 16'd0;
			en_post_fps1 <= 16'd0;
			en_post_fps2 <= 16'd0;
		end else begin
			en_post_fps  <= 16'hFFFF;
			en_post_fps1 <= 16'hFFFF;
			en_post_fps2 <= 16'hFFFF;
		end
	end

	/* Stage 1: Unpack, specials, compare magnitudes, swap operands. */
	wire [31:0] b_in = {i_b[31] ^ i_sub, i_b[30:0]};
	wire [7:0] ea = i_a[30:23];
	wire [7:0] eb = b_in[30:23];
	wire ea_ff_lo = &ea[3:0];
	wire ea_ff_hi = &ea[7:4];
	wire eb_ff_lo = &eb[3:0];
	wire eb_ff_hi = &eb[7:4];
	wire ea_nz_lo = |ea[3:0];
	wire ea_nz_hi = |ea[7:4];
	wire eb_nz_lo = |eb[3:0];
	wire eb_nz_hi = |eb[7:4];
	wire ea_ff = ea_ff_lo && ea_ff_hi;
	wire eb_ff = eb_ff_lo && eb_ff_hi;
	wire a_zero = !(ea_nz_lo || ea_nz_hi);
	wire b_zero = !(eb_nz_lo || eb_nz_hi);
	wire [23:0] ma = {
		(a_zero && en_post_fps1[0]) ? 8'd0 : {1'b1, i_a[22:16]},
		(a_zero && en_post_fps1[1]) ? 8'd0 : i_a[15:8],
		(a_zero && en_post_fps1[2]) ? 8'd0 : i_a[7:0]
	};
	wire [23:0] mb = {
		(b_zero && en_post_fps1[3]) ? 8'd0 : {1'b1, b_in[22:16]},
		(b_zero && en_post_fps1[4]) ? 8'd0 : b_in[15:8],
		(b_zero && en_post_fps1[5]) ? 8'd0 : b_in[7:0]
	};
	wire ma_nz = (|i_a[22:16]) || (|i_a[15:8]) || (|i_a[7:0]);
	wire mb_nz = (|b_in[22:16]) || (|b_in[15:8]) || (|b_in[7:0]);
	wire nan_a = ea_ff && ma_nz;
	wire nan_b = eb_ff && mb_nz;
	wire inf_a = ea_ff && !ma_nz;
	wire inf_b = eb_ff && !mb_nz;

	wire [7:0] dab_ab, dab_ba;
	wire eb_gt_ea, ea_gt_eb;
	am_sub #(.W(8)) u_eab (.a(ea), .b(eb), .bi(1'b0), .d(dab_ab), .bo(eb_gt_ea));
	am_sub #(.W(8)) u_eba (.a(eb), .b(ea), .bi(1'b0), .d(dab_ba), .bo(ea_gt_eb));

	/* Fast 32-bit unsigned prefix magnitude compare {ea, cm_a} >= {eb, cm_b} in <= 7 cmos3 + <= 12 loads/slice. */
	wire [31:0] mc_va = {ea, i_a[22:0], 1'b0};
	wire [31:0] mc_vb = {eb, b_in[22:0], 1'b0};
	wire [31:0] mc_g0 = (~mc_va) & mc_vb;
	wire [31:0] mc_p0 = (~mc_va) | mc_vb;
	wire [15:0] mc_g1_n, mc_p1_n;
	wire [7:0]  mc_g2, mc_p2;
	wire [3:0]  mc_g3_n, mc_p3_n;
	wire [1:0]  mc_g4, mc_p4;
	genvar gmc;
	generate
		for (gmc = 0; gmc < 16; gmc = gmc + 1) begin : g_mc1
			assign mc_g1_n[gmc] = ~(mc_g0[2*gmc+1] | (mc_p0[2*gmc+1] & mc_g0[2*gmc]));
			assign mc_p1_n[gmc] = ~(mc_p0[2*gmc+1] & mc_p0[2*gmc]);
		end
		for (gmc = 0; gmc < 8; gmc = gmc + 1) begin : g_mc2
			assign mc_g2[gmc] = ~(mc_g1_n[2*gmc+1] & (mc_p1_n[2*gmc+1] | mc_g1_n[2*gmc]));
			assign mc_p2[gmc] = ~(mc_p1_n[2*gmc+1] | mc_p1_n[2*gmc]);
		end
		for (gmc = 0; gmc < 4; gmc = gmc + 1) begin : g_mc3
			assign mc_g3_n[gmc] = ~(mc_g2[2*gmc+1] | (mc_p2[2*gmc+1] & mc_g2[2*gmc]));
			assign mc_p3_n[gmc] = ~(mc_p2[2*gmc+1] & mc_p2[2*gmc]);
		end
		for (gmc = 0; gmc < 2; gmc = gmc + 1) begin : g_mc4
			assign mc_g4[gmc] = ~(mc_g3_n[2*gmc+1] & (mc_p3_n[2*gmc+1] | mc_g3_n[2*gmc]));
			assign mc_p4[gmc] = ~(mc_p3_n[2*gmc+1] | mc_p3_n[2*gmc]);
		end
	endgenerate
	wire a_big_raw = ~(mc_g4[1] | (mc_p4[1] & mc_g4[0]));
	(* keep = "true" *) wire [12:0] a_big_k;
	genvar gab;
	generate
		for (gab = 0; gab < 13; gab = gab + 1) begin : g_abig_k
			assign a_big_k[gab] = a_big_raw && en_post_fps2[gab];
		end
	endgenerate
	wire [7:0] d1_ba = (a_zero && en_post_fps1[6]) ? 8'd255 : dab_ba;
	wire [7:0] d1_ab = (b_zero && en_post_fps1[7]) ? 8'd255 : dab_ab;
	wire sp1_w = nan_a || nan_b || (inf_a && inf_b && i_a[31] != b_in[31]) || inf_a || inf_b || (a_zero && b_zero);
	wire [31:0] spv1_w = (nan_a || nan_b || (inf_a && inf_b && i_a[31] != b_in[31])) ? 32'h7FC00000 :
		inf_a ? {i_a[31], 8'hFF, 23'd0} :
		inf_b ? {b_in[31], 8'hFF, 23'd0} :
		(a_zero && b_zero) ? {i_a[31] && b_in[31], 31'd0} : 32'd0;
	wire sx1_w = a_big_k[12] ? i_a[31] : b_in[31];
	wire sub1_w = i_a[31] != b_in[31];
	wire eb_gt_ea_lo = eb_gt_ea && en_post_fps[0];
	wire eb_gt_ea_hi = eb_gt_ea && en_post_fps[1];
	wire [7:0] ex1_w = {
		eb_gt_ea_hi ? eb[7:4] : ea[7:4],
		eb_gt_ea_lo ? eb[3:0] : ea[3:0]
	};
	wire [23:0] mx1_w = {
		a_big_k[5] ? ma[23:20] : mb[23:20],
		a_big_k[4] ? ma[19:16] : mb[19:16],
		a_big_k[3] ? ma[15:12] : mb[15:12],
		a_big_k[2] ? ma[11:8]  : mb[11:8],
		a_big_k[1] ? ma[7:4]   : mb[7:4],
		a_big_k[0] ? ma[3:0]   : mb[3:0]
	};
	wire [23:0] my1_w = {
		a_big_k[11] ? mb[23:20] : ma[23:20],
		a_big_k[10] ? mb[19:16] : ma[19:16],
		a_big_k[9]  ? mb[15:12] : ma[15:12],
		a_big_k[8]  ? mb[11:8]  : ma[11:8],
		a_big_k[7]  ? mb[7:4]   : ma[7:4],
		a_big_k[6]  ? mb[3:0]   : ma[3:0]
	};
	wire unused_mc_p0 = &{1'b0, mc_p4[0]};
	wire [7:0] d1_w = {
		(eb_gt_ea && en_post_fps1[8]) ? d1_ba[7:4] : d1_ab[7:4],
		(eb_gt_ea && en_post_fps1[9]) ? d1_ba[3:0] : d1_ab[3:0]
	};

	reg r_v1, r_sp1, r_sx1;
	(* keep = "true", equivalent_register_removal = "no" *) reg r_sub1, r_sub1_lo, r_sub1_hi;
	reg [31:0] r_spv1;
	reg [7:0] r_ex1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] r_d1_a, r_d1_b, r_d1_c, r_d1_d, r_d1_e, r_d1_f, r_d1_stk0, r_d1_stk1, r_d1_stk2;
	reg [23:0] r_mx1, r_my1;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_v1 <= 1'b0;
		else
			r_v1 <= i_valid;
	end
	always @(posedge clk) begin
		r_sp1  <= sp1_w;
		r_spv1 <= spv1_w;
		r_sx1  <= sx1_w;
		r_sub1 <= sub1_w; r_sub1_lo <= sub1_w; r_sub1_hi <= sub1_w;
		r_ex1  <= ex1_w;
		r_mx1  <= mx1_w;
		r_my1  <= my1_w;
		r_d1_a <= d1_w; r_d1_b <= d1_w; r_d1_c <= d1_w; r_d1_d <= d1_w; r_d1_e <= d1_w; r_d1_f <= d1_w;
		r_d1_stk0 <= d1_w; r_d1_stk1 <= d1_w; r_d1_stk2 <= d1_w;
	end

	/* Stage 2: Alignment shift (split lo/hi FO <= 14) and sticky compute. */
	wire [26:0] shi = {r_my1, 3'b000};
	wire [26:0] shr_16, shr_8, shr_4, sh_raw, sh;
	genvar gsb2;
	generate
		for (gsb2 = 0; gsb2 < 27; gsb2 = gsb2 + 1) begin : g_shr_tree
			wire d_bit4 = (gsb2 < 7) ? r_d1_a[4] : (gsb2 < 14) ? r_d1_b[4] : (gsb2 < 21) ? r_d1_e[4] : r_d1_f[4];
			wire d_bit3 = (gsb2 < 7) ? r_d1_c[3] : (gsb2 < 14) ? r_d1_d[3] : (gsb2 < 21) ? r_d1_a[3] : r_d1_b[3];
			wire d_bit2 = (gsb2 < 7) ? r_d1_c[2] : (gsb2 < 14) ? r_d1_d[2] : (gsb2 < 21) ? r_d1_e[2] : r_d1_f[2];
			wire [1:0] d_10 = (gsb2 < 7)  ? r_d1_a[1:0] :
			                  (gsb2 < 14) ? r_d1_b[1:0] :
			                  (gsb2 < 21) ? r_d1_c[1:0] : r_d1_d[1:0];
			assign shr_16[gsb2] = d_bit4 ? ((gsb2 + 16 < 27) ? shi[gsb2 + 16] : 1'b0) : shi[gsb2];
			assign shr_8[gsb2]  = d_bit3 ? ((gsb2 + 8  < 27) ? shr_16[gsb2 + 8]  : 1'b0) : shr_16[gsb2];
			assign shr_4[gsb2]  = d_bit2 ? ((gsb2 + 4  < 27) ? shr_8[gsb2 + 4]   : 1'b0) : shr_8[gsb2];
			wire sh_p1 = (gsb2 + 1 < 27) ? shr_4[gsb2 + 1] : 1'b0;
			wire sh_p2 = (gsb2 + 2 < 27) ? shr_4[gsb2 + 2] : 1'b0;
			wire sh_p3 = (gsb2 + 3 < 27) ? shr_4[gsb2 + 3] : 1'b0;
			assign sh_raw[gsb2] = (d_10 == 2'd0) ? shr_4[gsb2] :
			                      (d_10 == 2'd1) ? sh_p1 :
			                      (d_10 == 2'd2) ? sh_p2 : sh_p3;
		end
	endgenerate
	wire d1_ge27_a = (r_d1_e >= 8'd27);
	wire d1_ge27_b = (r_d1_f >= 8'd27);
	wire d1_ge27_s = (r_d1_stk2 >= 8'd27);
	assign sh = {
		d1_ge27_b ? 13'd0 : sh_raw[26:14],
		d1_ge27_a ? 14'd0 : sh_raw[13:0]
	};
	wire [26:0] stk_mask;
	genvar gsk;
	generate
		for (gsk = 0; gsk < 27; gsk = gsk + 1) begin : g_stkm
			wire [4:0] dstk = (gsk < 9) ? r_d1_stk0[4:0] : (gsk < 18) ? r_d1_stk1[4:0] : r_d1_stk2[4:0];
			if (gsk == 0) begin : g_sz
				assign stk_mask[0] = |dstk;
			end else begin : g_snz
				assign stk_mask[gsk] = (dstk > gsk[4:0]);
			end
		end
	endgenerate
	wire stk_lo = |(shi & stk_mask);
	wire stk = d1_ge27_s ? (r_my1 != 24'd0) : stk_lo;

	reg r_v2, r_sp2, r_sx2;
	(* keep = "true", equivalent_register_removal = "no" *) reg r_sub2_0, r_sub2_1a, r_sub2_1b, r_sub2_2a, r_sub2_2b, r_sub2_3a, r_sub2_3b, r_sub2_c;
	reg [31:0] r_spv2;
	reg [7:0] r_ex2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [26:0] r_px2, r_py2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [26:0] r_px2_sum, r_py2_sum0, r_py2_sum1;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_v2 <= 1'b0;
		else
			r_v2 <= r_v1;
	end
	wire [6:0] sh_hi4 = r_d1_e[2] ? {4'd0, shi[26:24]} : shi[26:20];
	wire [6:0] sh_hi_raw = (r_d1_e[1:0] == 2'd0) ? sh_hi4 :
	                       (r_d1_e[1:0] == 2'd1) ? {1'b0, sh_hi4[6:1]} :
	                       (r_d1_e[1:0] == 2'd2) ? {2'd0, sh_hi4[6:2]} : {3'd0, sh_hi4[6:3]};
	wire [6:0] sh_hi_fast = (r_d1_e[7:3] != 5'd0) ? 7'd0 : sh_hi_raw;
	wire [6:0] py2_hi_in = sh_hi_fast ^ {7{r_sub1_hi}};
	always @(posedge clk) begin
		r_sp2  <= r_sp1;
		r_spv2 <= r_spv1;
		r_sx2  <= r_sx1;
		r_sub2_0 <= r_sub1;
		r_sub2_1a <= r_sub1; r_sub2_1b <= r_sub1;
		r_sub2_2a <= r_sub1; r_sub2_2b <= r_sub1;
		r_sub2_3a <= r_sub1; r_sub2_3b <= r_sub1;
		r_sub2_c <= r_sub1;
		r_ex2  <= r_ex1;
		r_px2  <= {r_mx1, 3'b000};
		r_px2_sum <= {r_mx1, 3'b000};
		r_py2  <= {sh[26:1], sh[0] | stk};
		r_py2_sum0 <= {py2_hi_in, sh[19:1], sh[0] | stk};
		r_py2_sum1 <= {py2_hi_in, sh[19:1], sh[0] | stk};
	end

	/* Stage 3: 12b+8b+8b carry-select add/sub (only 2 carry mux stages -> <= 12 cmos3). */
	wire [11:0] sum_g0_w;
	wire [7:0]  sum_g1_0_w, sum_g1_1_w, sum_g2_0_w, sum_g2_1_w;
	wire sum_c12_w, sum_c20_0_w, sum_c20_1_w, sum_g2_co0_u, sum_g2_co1_u;
	wire [6:0] py2_eff_0  = r_py2_sum0[6:0]          ^ {7{r_sub2_0}};
	wire [4:0] py2_eff_0h = r_py2_sum0[11:7]         ^ {5{r_sub2_1a}};
	wire [7:0] py2_eff_1a = r_py2_sum0[19:12]        ^ {8{r_sub2_2a}};
	wire [7:0] py2_eff_1b = r_py2_sum1[19:12]        ^ {8{r_sub2_2b}};
	wire [7:0] py2_eff_2a = {r_sub2_3a, r_py2_sum0[26:20]};
	wire [7:0] py2_eff_2b = {r_sub2_3b, r_py2_sum1[26:20]};
	am_add #(.W(12)) u_sum_g0   (.a(r_px2_sum[11:0]),          .b({py2_eff_0h, py2_eff_0}), .ci(r_sub2_0), .s(sum_g0_w),   .co(sum_c12_w));
	am_add #(.W(8))  u_sum_g1_0 (.a(r_px2_sum[19:12]),         .b(py2_eff_1a),              .ci(1'b0),     .s(sum_g1_0_w), .co(sum_c20_0_w));
	am_add #(.W(8))  u_sum_g1_1 (.a(r_px2_sum[19:12]),         .b(py2_eff_1b),              .ci(1'b1),     .s(sum_g1_1_w), .co(sum_c20_1_w));
	am_add #(.W(8))  u_sum_g2_0 (.a({1'b0, r_px2_sum[26:20]}), .b(py2_eff_2a),              .ci(1'b0),     .s(sum_g2_0_w), .co(sum_g2_co0_u));
	am_add #(.W(8))  u_sum_g2_1 (.a({1'b0, r_px2_sum[26:20]}), .b(py2_eff_2b),              .ci(1'b1),     .s(sum_g2_1_w), .co(sum_g2_co1_u));
	wire sum_c20_w = sum_c12_w ? sum_c20_1_w : sum_c20_0_w;
	wire [27:0] sum = {
		sum_c20_w ? sum_g2_1_w : sum_g2_0_w,
		sum_c12_w ? sum_g1_1_w : sum_g1_0_w,
		sum_g0_w
	};

	wire [26:0] lza_g = r_px2 & ~r_py2;
	wire [26:0] lza_z = ~r_px2 & r_py2;
	wire [26:0] lza_p = ~(r_px2 ^ r_py2);
	wire [26:0] lza_f;
	assign lza_f[26] = lza_g[26] & ~lza_z[25];
	genvar gi_lza;
	generate
		for (gi_lza = 1; gi_lza < 26; gi_lza = gi_lza + 1) begin : g_lza
			assign lza_f[gi_lza] = lza_p[gi_lza + 1] ?
				(lza_g[gi_lza] & ~lza_z[gi_lza - 1]) :
				(lza_z[gi_lza] & ~lza_z[gi_lza - 1]);
		end
	endgenerate
	assign lza_f[0] = lza_p[1] ? lza_g[0] : lza_z[0];

	wire [27:0] lza_v28 = {lza_f, 1'b0};
	wire [6:0] lza_nib_nz, lza_nib_b1, lza_nib_b0;
	wire [27:0] lza_nib_1h;
	genvar gi_lzn;
	generate
		for (gi_lzn = 0; gi_lzn < 7; gi_lzn = gi_lzn + 1) begin : g_lza_nib
			wire [3:0] nb = lza_v28[gi_lzn*4 +: 4];
			assign lza_nib_nz[gi_lzn] = |nb;
			assign lza_nib_b1[gi_lzn] = ~(nb[3] | nb[2]);
			assign lza_nib_b0[gi_lzn] = (~nb[3]) & (nb[2] | (~nb[1] & nb[0]));
			assign lza_nib_1h[gi_lzn*4 +: 4] = {
				nb[3],
				~nb[3] & nb[2],
				~nb[3] & ~nb[2] & nb[1],
				~(|nb[3:1]) & nb[0]
			};
		end
	endgenerate
	wire lza_hi_nz = |lza_nib_nz[6:4];
	wire [2:0] lza_hw = {
		lza_nib_nz[6],
		~lza_nib_nz[6] & lza_nib_nz[5],
		~lza_nib_nz[6] & ~lza_nib_nz[5] & lza_nib_nz[4]
	};
	wire [3:0] lza_lw = {
		lza_nib_nz[3],
		~lza_nib_nz[3] & lza_nib_nz[2],
		~lza_nib_nz[3] & ~lza_nib_nz[2] & lza_nib_nz[1],
		~(|lza_nib_nz[3:1]) & lza_nib_nz[0]
	};
	wire [6:0] lza_nw = {lza_hw, {4{~lza_hi_nz}} & lza_lw};
	wire lza_any = lza_hi_nz | (|lza_nib_nz[3:0]);
	wire lza_hi_b1 = lza_nib_nz[6] ? lza_nib_b1[6] : lza_nib_nz[5] ? lza_nib_b1[5] : lza_nib_b1[4];
	wire lza_hi_b0 = lza_nib_nz[6] ? lza_nib_b0[6] : lza_nib_nz[5] ? lza_nib_b0[5] : lza_nib_b0[4];
	wire lza_lo_b1 = lza_nib_nz[3] ? lza_nib_b1[3] : lza_nib_nz[2] ? lza_nib_b1[2] : lza_nib_nz[1] ? lza_nib_b1[1] : (lza_nib_nz[0] ? lza_nib_b1[0] : 1'b1);
	wire lza_lo_b0 = lza_nib_nz[3] ? lza_nib_b0[3] : lza_nib_nz[2] ? lza_nib_b0[2] : lza_nib_nz[1] ? lza_nib_b0[1] : (lza_nib_nz[0] ? lza_nib_b0[0] : 1'b1);
	wire [4:0] lz_est = {
		lza_nw[2] | lza_nw[1] | lza_nw[0] | ~lza_any,
		lza_nw[4] | lza_nw[3] | lza_nw[0] | ~lza_any,
		lza_nw[5] | lza_nw[3] | lza_nw[1],
		lza_hi_nz ? lza_hi_b1 : lza_lo_b1,
		lza_hi_nz ? lza_hi_b0 : lza_lo_b0
	};
	wire sz_comb = r_sub2_c && (r_px2 == r_py2);
	wire [8:0] ex2_p1_w;
	wire ex2_p1_co_unused;
	am_add #(.W(9)) u_ex2_p1 (.a({1'b0, r_ex2}), .b(9'd1), .ci(1'b0), .s(ex2_p1_w), .co(ex2_p1_co_unused));

	reg r_v3, r_sp3, r_sx3, r_sz3;
	(* keep = "true", equivalent_register_removal = "no" *) reg r_sub3_a, r_sub3_b, r_sub3_c, r_sub3_d, r_sub3_e;
	reg [31:0] r_spv3;
	reg [7:0] r_ex3;
	reg [8:0] r_ex3_p1;
	reg [27:0] r_sum3, r_lza_1h3;
	reg [6:0] r_lza_nw3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] r_lz3_a, r_lz3_b, r_lz3_c, r_lz3_d, r_lz3_e;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_v3 <= 1'b0;
		else
			r_v3 <= r_v2;
	end
	always @(posedge clk) begin
		r_sp3 <= r_sp2;
		r_spv3 <= r_spv2;
		r_sx3 <= r_sx2;
		r_sz3 <= sz_comb;
		r_sub3_a <= r_sub2_c; r_sub3_b <= r_sub2_c; r_sub3_c <= r_sub2_c; r_sub3_d <= r_sub2_c; r_sub3_e <= r_sub2_c;
		r_ex3 <= r_ex2;
		r_ex3_p1 <= ex2_p1_w;
		r_sum3 <= sum;
		r_lza_nw3 <= lza_nw;
		r_lza_1h3 <= lza_nib_1h;
		r_lz3_a <= lz_est; r_lz3_b <= lz_est; r_lz3_c <= lz_est; r_lz3_d <= lz_est; r_lz3_e <= lz_est;
	end

	/* Stage 4: Split normalize left-shift (FO <= 14) and exponent candidates. */
	wire [27:0] sum_v28_4 = {r_sum3[26:0], 1'b0};
	wire [6:0] lza_nib_hit_w;
	generate
		for (gi_lzn = 0; gi_lzn < 7; gi_lzn = gi_lzn + 1) begin : g_lza_nhit
			assign lza_nib_hit_w[gi_lzn] = |(r_lza_1h3[gi_lzn*4 +: 4] & sum_v28_4[gi_lzn*4 +: 4]);
		end
	endgenerate
	wire nl_hit4 = |(r_lza_nw3 & lza_nib_hit_w);
	wire [26:0] nl_16, nl_8, nl_4, nl_est4;
	genvar gnl4;
	generate
		for (gnl4 = 0; gnl4 < 27; gnl4 = gnl4 + 1) begin : g_nl_tree
			wire lz_b4 = (gnl4 < 7)  ? (r_sub3_a & r_lz3_a[4]) :
			             (gnl4 < 14) ? (r_sub3_c & r_lz3_c[4]) :
			             (gnl4 < 21) ? (r_sub3_b & r_lz3_b[4]) : (r_sub3_d & r_lz3_d[4]);
			wire lz_b3 = (gnl4 < 7)  ? (r_sub3_a & r_lz3_a[3]) :
			             (gnl4 < 14) ? (r_sub3_c & r_lz3_c[3]) :
			             (gnl4 < 21) ? (r_sub3_b & r_lz3_b[3]) : (r_sub3_d & r_lz3_d[3]);
			wire lz_b2 = (gnl4 < 7)  ? (r_sub3_a & r_lz3_a[2]) :
			             (gnl4 < 14) ? (r_sub3_c & r_lz3_c[2]) :
			             (gnl4 < 21) ? (r_sub3_b & r_lz3_b[2]) : (r_sub3_d & r_lz3_d[2]);
			wire [1:0] lz_10 = (gnl4 < 7)  ? ({2{r_sub3_a}} & r_lz3_a[1:0]) :
			                   (gnl4 < 14) ? ({2{r_sub3_b}} & r_lz3_b[1:0]) :
			                   (gnl4 < 21) ? ({2{r_sub3_c}} & r_lz3_c[1:0]) : ({2{r_sub3_d}} & r_lz3_d[1:0]);
			assign nl_16[gnl4] = lz_b4 ? ((gnl4 >= 16) ? r_sum3[gnl4 - 16] : 1'b0) : r_sum3[gnl4];
			assign nl_8[gnl4]  = lz_b3 ? ((gnl4 >= 8)  ? nl_16[gnl4 - 8]   : 1'b0) : nl_16[gnl4];
			assign nl_4[gnl4]  = lz_b2 ? ((gnl4 >= 4)  ? nl_8[gnl4 - 4]    : 1'b0) : nl_8[gnl4];
			wire nl_m1 = (gnl4 >= 1) ? nl_4[gnl4 - 1] : 1'b0;
			wire nl_m2 = (gnl4 >= 2) ? nl_4[gnl4 - 2] : 1'b0;
			wire nl_m3 = (gnl4 >= 3) ? nl_4[gnl4 - 3] : 1'b0;
			assign nl_est4[gnl4] = (lz_10 == 2'd0) ? nl_4[gnl4] :
			                       (lz_10 == 2'd1) ? nl_m1 :
			                       (lz_10 == 2'd2) ? nl_m2 : nl_m3;
		end
	endgenerate
	wire [9:0] e_sub_0, e_sub_m1, e_sub_p1, e_add_1, e_add_2;
	wire [4:0] e_st4_co_unused;
	am_sub #(.W(10)) u_e4_sub0  (.a({2'b00, r_ex3}),    .b({5'd0, r_lz3_e}), .bi(1'b0), .d(e_sub_0),  .bo(e_st4_co_unused[0]));
	am_sub #(.W(10)) u_e4_sub1  (.a({2'b00, r_ex3}),    .b({5'd0, r_lz3_e}), .bi(1'b1), .d(e_sub_m1), .bo(e_st4_co_unused[1]));
	am_sub #(.W(10)) u_e4_subp1 (.a({1'b0,  r_ex3_p1}), .b({5'd0, r_lz3_e}), .bi(1'b0), .d(e_sub_p1), .bo(e_st4_co_unused[2]));
	am_add #(.W(10)) u_e4_add1  (.a({2'b00, r_ex3}),    .b(10'd1),           .ci(1'b0), .s(e_add_1),  .co(e_st4_co_unused[3]));
	am_add #(.W(10)) u_e4_add2  (.a({2'b00, r_ex3}),    .b(10'd2),           .ci(1'b0), .s(e_add_2),  .co(e_st4_co_unused[4]));

	reg r_v4, r_sp4, r_sx4, r_sz4;
	reg [31:0] r_spv4;
	reg [7:0] r_ex4;
	reg [27:0] r_sum4;
	reg [26:0] r_nl_est4;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] r_nl_sh_a, r_nl_sh_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] r_sum4_27;
	(* keep = "true", equivalent_register_removal = "no" *) reg r_nl_hit4_e0a, r_nl_hit4_e0b, r_nl_hit4_e1a, r_nl_hit4_e1b, r_sub4_e0a, r_sub4_e0b, r_sub4_e1a, r_sub4_e1b;
	reg [9:0] r_e_sub0_4, r_e_subm1_4, r_e_subp1_4, r_e_add1_4, r_e_add2_4;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_v4 <= 1'b0;
		else
			r_v4 <= r_v3;
	end
	always @(posedge clk) begin
		r_sp4 <= r_sp3;
		r_spv4 <= r_spv3;
		r_sx4 <= r_sx3;
		r_sz4 <= r_sz3;
		r_ex4 <= r_ex3;
		r_sum4 <= r_sum3;
		r_nl_est4 <= nl_est4;
		r_nl_sh_a <= {4{r_sub3_e && !nl_hit4}};
		r_nl_sh_b <= {4{r_sum3[27]}};
		r_sum4_27 <= {8{r_sum3[27]}};
		r_nl_hit4_e0a <= nl_hit4; r_nl_hit4_e0b <= nl_hit4;
		r_nl_hit4_e1a <= nl_hit4; r_nl_hit4_e1b <= nl_hit4;
		r_sub4_e0a <= r_sub3_e;   r_sub4_e0b <= r_sub3_e;
		r_sub4_e1a <= r_sub3_e;   r_sub4_e1b <= r_sub3_e;
		r_e_sub0_4 <= e_sub_0;
		r_e_subm1_4 <= e_sub_m1;
		r_e_subp1_4 <= e_sub_p1;
		r_e_add1_4 <= e_add_1;
		r_e_add2_4 <= e_add_2;
	end

	/* Stage 5: Post-shift select and exponent flag resolve (<= 8 cmos3, FO <= 12). */
	wire [26:0] nl5 = {
		r_nl_sh_a[3] ? r_nl_est4[25:20] : r_nl_est4[26:21],
		r_nl_sh_a[2] ? r_nl_est4[19:13] : r_nl_est4[20:14],
		r_nl_sh_a[1] ? r_nl_est4[12:6]  : r_nl_est4[13:7],
		r_nl_sh_a[0] ? {r_nl_est4[5:0], 1'b0} : r_nl_est4[6:0]
	};
	wire [26:0] n_comb5 = {
		r_nl_sh_b[3] ? r_sum4[27:22] : nl5[26:21],
		r_nl_sh_b[2] ? r_sum4[21:15] : nl5[20:14],
		r_nl_sh_b[1] ? r_sum4[14:8]  : nl5[13:7],
		r_nl_sh_b[0] ? {r_sum4[7:2], r_sum4[1] | r_sum4[0]} : nl5[6:0]
	};
	wire [9:0] e0_add_sel0 = {
		r_sum4_27[0] ? r_e_add1_4[9:5] : {2'b00, r_ex4[7:5]},
		r_sum4_27[6] ? r_e_add1_4[4:0] : r_ex4[4:0]
	};
	wire [9:0] e0_add_sel1 = {
		r_sum4_27[1] ? r_e_add2_4[9:5] : r_e_add1_4[9:5],
		r_sum4_27[7] ? r_e_add2_4[4:0] : r_e_add1_4[4:0]
	};
	wire [9:0] e0_sub_sel0 = {
		r_sum4_27[2] ? r_e_add1_4[9:5] : (r_nl_hit4_e0a ? r_e_sub0_4[9:5]  : r_e_subm1_4[9:5]),
		r_sum4_27[4] ? r_e_add1_4[4:0] : (r_nl_hit4_e0b ? r_e_sub0_4[4:0]  : r_e_subm1_4[4:0])
	};
	wire [9:0] e0_sub_sel1 = {
		r_sum4_27[3] ? r_e_add2_4[9:5] : (r_nl_hit4_e1a ? r_e_subp1_4[9:5] : r_e_sub0_4[9:5]),
		r_sum4_27[5] ? r_e_add2_4[4:0] : (r_nl_hit4_e1b ? r_e_subp1_4[4:0] : r_e_sub0_4[4:0])
	};
	wire [9:0] e0_comb5    = {r_sub4_e0a ? e0_sub_sel0[9:5] : e0_add_sel0[9:5], r_sub4_e0b ? e0_sub_sel0[4:0] : e0_add_sel0[4:0]};
	wire [9:0] e0_p1_comb5 = {r_sub4_e1a ? e0_sub_sel1[9:5] : e0_add_sel1[9:5], r_sub4_e1b ? e0_sub_sel1[4:0] : e0_add_sel1[4:0]};
	wire e5_ge255_0_w = !e0_comb5[9]    && (e0_comb5[8]    || (&e0_comb5[7:0]));
	wire e5_ge255_1_w = !e0_p1_comb5[9] && (e0_p1_comb5[8] || (&e0_p1_comb5[7:0]));
	wire e5_le0_0_w   =  e0_comb5[9]    || !(|e0_comb5[8:0]);
	wire e5_le0_1_w   =  e0_p1_comb5[9] || !(|e0_p1_comb5[8:0]);

	reg r_v5;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] r_sp5_v, r_sp5_c, r_sx5_v, r_sz5_v, r_sz5_c;
	reg [31:0] r_spv5;
	reg [26:0] r_n5;
	reg [7:0] r_e5_0, r_e5_1;
	reg r_ge255_0, r_ge255_1, r_le0_0, r_le0_1;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_v5 <= 1'b0;
		else
			r_v5 <= r_v4;
	end
	always @(posedge clk) begin
		r_sp5_v <= {4{r_sp4}};
		r_sp5_c <= {4{r_sp4}};
		r_spv5 <= r_spv4;
		r_sx5_v <= {4{r_sx4}};
		r_sz5_v <= {4{r_sz4}};
		r_sz5_c <= {4{r_sz4}};
		r_n5 <= n_comb5;
		r_e5_0 <= e0_comb5[7:0];
		r_e5_1 <= e0_p1_comb5[7:0];
		r_ge255_0 <= e5_ge255_0_w;
		r_ge255_1 <= e5_ge255_1_w;
		r_le0_0 <= e5_le0_0_w;
		r_le0_1 <= e5_le0_1_w;
	end

	/* Stage 6: RNE round & pack. */
	wire inc6 = r_n5[2] && (r_n5[1] || r_n5[0] || r_n5[3]);
	wire [5:0] inc6_g4;
	wire [6:0] inc6_p4;
	wire [23:0] inc6_mask;
	assign inc6_p4[0] = 1'b1;
	genvar gi_m6;
	generate
		for (gi_m6 = 0; gi_m6 < 6; gi_m6 = gi_m6 + 1) begin : g_inc6
			assign inc6_g4[gi_m6] = &r_n5[3 + gi_m6*4 +: 4];
			assign inc6_p4[gi_m6 + 1] = &inc6_g4[gi_m6:0];
			assign inc6_mask[gi_m6*4 + 0] = inc6_p4[gi_m6];
			assign inc6_mask[gi_m6*4 + 1] = inc6_p4[gi_m6] & r_n5[3 + gi_m6*4 + 0];
			assign inc6_mask[gi_m6*4 + 2] = inc6_p4[gi_m6] & (&r_n5[3 + gi_m6*4 + 1 : 3 + gi_m6*4 + 0]);
			assign inc6_mask[gi_m6*4 + 3] = inc6_p4[gi_m6] & (&r_n5[3 + gi_m6*4 + 2 : 3 + gi_m6*4 + 0]);
		end
	endgenerate
	wire m0_ovf6 = inc6 && inc6_p4[6];
	wire [2:0] inc6_v = {3{inc6}} & ~r_sp5_c[2:0] & ~r_sz5_c[2:0];
	wire [23:0] m0_6_lo = {
		r_n5[26:19] ^ ({8{inc6_v[2]}} & inc6_mask[23:16]),
		r_n5[18:11] ^ ({8{inc6_v[1]}} & inc6_mask[15:8]),
		r_n5[10:3]  ^ ({8{inc6_v[0]}} & inc6_mask[7:0])
	};
	wire [24:0] m6 = m0_ovf6 ? 25'h0800000 : {1'b0, m0_6_lo};
	wire [7:0] e6 = m0_ovf6 ? r_e5_1 : r_e5_0;
	wire e6_ge255 = m0_ovf6 ? r_ge255_1 : r_ge255_0;
	wire e6_le0   = m0_ovf6 ? r_le0_1   : r_le0_0;
	wire [3:0] inf6_v = ~r_sp5_c & ~r_sz5_c & {4{e6_ge255}};
	wire [3:0] nrm6_v = ~r_sp5_c & ~r_sz5_c & {4{!e6_ge255 && !e6_le0}};
	wire [3:0] sgn6_v = ~r_sp5_c & ~r_sz5_c & r_sx5_v;
	wire [31:0] o_r_comb6 = {
		r_sp5_v[3] ? r_spv5[31:24] : {sgn6_v[3], (inf6_v[3] ? 7'h7F : nrm6_v[3] ? e6[7:1] : 7'd0)},
		r_sp5_v[2] ? r_spv5[23:16] : {inf6_v[2] ? 1'b1 : (nrm6_v[2] ? e6[0] : 1'b0), nrm6_v[2] ? m6[22:16] : 7'd0},
		r_sp5_v[1] ? r_spv5[15:8]  : (nrm6_v[1] ? m6[15:8] : 8'd0),
		r_sp5_v[0] ? r_spv5[7:0]   : (nrm6_v[0] ? m6[7:0]  : 8'd0)
	};

	reg r_ovalid6;
	(* extract_reset = "no" *) reg [31:0] r_or6;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_ovalid6 <= 1'b0;
		else
			r_ovalid6 <= r_v5;
	end
	always @(posedge clk)
		r_or6 <= o_r_comb6;

	assign o_valid = r_ovalid6;
	assign o_r = r_or6;

	wire unused_ok_fps = &{1'b0, ea_gt_eb, unused_mc_p0, sum_g2_co0_u, sum_g2_co1_u,
		e_st4_co_unused, ex2_p1_co_unused, r_sp5_c[3], r_sz5_c[3], m6[24:23]};
endmodule

`default_nettype wire
`else
/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_lane: Cross-lane operations: qd (quad differences and swaps for
 * derivatives, design §3.4.1) always; shfl/vote/ballot with SUBGROUP
 * (staging registers, design §3.4.2).  Short results, SHORT_LAT cycles
 * after the group's slot on the bus.
 *
 * qd works inside a lane group (NPHYS >= 4), one group per cycle.
 * shfl/vote/ballot need all 32 lanes: the groups before the last are
 * staged as they pass (x_ready 1); the last group is staged in its first
 * cycle on the bus and then held there (x_ready 0) for G = 32/NPHYS more
 * cycles, in which the results of groups 0..G-1 enter the result pipeline,
 * one per cycle; x_ready is 1 in the last of them.  So group g's result
 * leaves SHORT_LAT cycles after cycle x_end - (G-1) + g, the same as for
 * an instruction whose groups pass one per cycle: atg_su_sb's short
 * interlock and atg_su_wb's one-short-result-per-cycle rule hold, since
 * the bus carries nothing else in those cycles.  2 × G bus cycles.
 * The behaviour: spec/gpu/su/atg_su_lane.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_lane #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
	parameter SUBGROUP = 0,	/* shfl/vote/ballot present */
	parameter SHORT_LAT = 6	/* Cycles from x_valid to the short result (one fixed pipeline for classes a and f, design §3.1.1) */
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
	output wire sg_emit_done,
	/* Short result to atg_su_wb (exactly SHORT_LAT cycles after x_valid) */
	output wire s_valid,
	output wire [7:0] s_valid_rep,
	output wire [WARP_W-1:0] s_warp,
	output wire [GRP_W-1:0] s_grp,
	output wire [6:0] s_rd,
	output wire [NPHYS*32-1:0] s_data,
	output wire [NPHYS-1:0] s_lanes
);
`include "atg_su_uop.vh"

	localparam DW = NPHYS * 32;
	localparam G = 32 / NPHYS;
	localparam EW = 1 + WARP_W + GRP_W + 7 + NPHYS + DW;

`ifndef SYNTH_KINTEX_ULTRASCALE
	(* dont_touch = "true" *)
`endif
	wire rst_p = !rst_n;
	wire [3:0] unit = x_uop[ATG_UOP_UNIT +: 4];
	wire [7:0] op = x_uop[ATG_UOP_OP +: 8];
	wire [4:0] sub = x_uop[ATG_UOP_SUB +: 5];
	wire wrd = x_uop[ATG_UOP_WRD];
	wire mine = x_valid && unit == ATG_UNIT_LANE && op == ATG_LANE_QD && wrd;
	/* A subgroup instruction on the bus (they are ISA faults without SUBGROUP). */
	wire sg = SUBGROUP != 0 && x_valid && unit == ATG_UNIT_LANE &&
		(op == ATG_LANE_SHFL || op == ATG_LANE_VOTE || op == ATG_LANE_BALLOT);

	/* Stage 0 registered input for QD instructions (cuts long path from OPD) */
	(* shreg_extract = "no" *) reg r0_valid;
	(* shreg_extract = "no" *) reg [WARP_W-1:0] r0_warp;
	(* shreg_extract = "no" *) reg [GRP_W-1:0]  r0_grp;
	(* shreg_extract = "no" *) reg [6:0]        r0_rd;
	(* shreg_extract = "no" *) reg [NPHYS-1:0]  r0_mask;
	(* shreg_extract = "no", max_fanout = 16 *) reg [2:0] r0_sub;
	(* shreg_extract = "no" *) reg [DW-1:0]     r0_xa;
	(* shreg_extract = "no" *) reg [(NPHYS/4)*32-1:0] r0_qa_a, r0_qa_b, r0_qb_a, r0_qb_b;

	wire [16*3-1:0] sub_ctl_p;
	wire [2:0] sub_pipe;
	wire [2:0] sub_ctl_vote;
`ifdef SYNTH_KINTEX7
	wire [2:0] sub_p0, sub_p1, sub_qa;
	genvar gsb_pre;
	generate
		for (gsb_pre = 0; gsb_pre < 3; gsb_pre = gsb_pre + 1) begin : g_sub_pre
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs_p0 (.I0(sub[gsb_pre]), .O(sub_p0[gsb_pre]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs_p1 (.I0(sub[gsb_pre]), .O(sub_p1[gsb_pre]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs_qa (.I0(sub[gsb_pre]), .O(sub_qa[gsb_pre]));
		end
	endgenerate

	genvar gsb, gsp;
	generate
		for (gsp = 0; gsp < 16; gsp = gsp + 1) begin : g_sub_p
			wire [2:0] sub_src = (gsp < 8) ? sub_p0 : sub_p1;
			for (gsb = 0; gsb < 3; gsb = gsb + 1) begin : g_sub_b
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs_ctl (.I0(sub_src[gsb]), .O(sub_ctl_p[gsp*3 + gsb]));
			end
		end
		for (gsb = 0; gsb < 3; gsb = gsb + 1) begin : g_sub_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs_pip (.I0(sub_qa[gsb]), .O(sub_pipe[gsb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs_vot (.I0(sub_qa[gsb]), .O(sub_ctl_vote[gsb]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [2:0] sub_p0, sub_p1, sub_qa;
	genvar gsb_pre;
	generate
		for (gsb_pre = 0; gsb_pre < 3; gsb_pre = gsb_pre + 1) begin : g_sub_pre
			assign sub_p0[gsb_pre] = sub[gsb_pre];
			assign sub_p1[gsb_pre] = sub[gsb_pre];
			assign sub_qa[gsb_pre] = sub[gsb_pre];
		end
	endgenerate

	genvar gsb, gsp;
	generate
		for (gsp = 0; gsp < 16; gsp = gsp + 1) begin : g_sub_p
			wire [2:0] sub_src = (gsp < 8) ? sub_p0 : sub_p1;
			for (gsb = 0; gsb < 3; gsb = gsb + 1) begin : g_sub_b
				assign sub_ctl_p[gsp*3 + gsb] = sub_src[gsb];
			end
		end
		for (gsb = 0; gsb < 3; gsb = gsb + 1) begin : g_sub_buf
			assign sub_pipe[gsb] = sub_qa[gsb];
			assign sub_ctl_vote[gsb] = sub_qa[gsb];
		end
	endgenerate
`else
	assign sub_ctl_p = {16{sub[2:0]}};
	assign sub_pipe = sub[2:0];
	assign sub_ctl_vote = sub[2:0];
`endif

	genvar gqi;
	generate
		wire [1:0] sub0_qa_grp;
`ifdef SYNTH_KINTEX7
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs0_qa_a (.I0(sub_qa[0]), .O(sub0_qa_grp[0]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs0_qa_b (.I0(sub_qa[0]), .O(sub0_qa_grp[1]));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign sub0_qa_grp[0] = sub_qa[0];
		assign sub0_qa_grp[1] = sub_qa[0];
`else
		assign sub0_qa_grp = {2{sub[0]}};
`endif
		for (gqi = 0; gqi < NPHYS / 4; gqi = gqi + 1) begin : g_qa_mux
			wire sub0_qa_lo, sub0_qa_hi;
			wire sub0_qb_lo, sub0_qb_hi;
			wire sub0_src = sub0_qa_grp[gqi / ((NPHYS / 4 + 1) / 2)];
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs0_qa_lo (.I0(sub0_src), .O(sub0_qa_lo));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs0_qa_hi (.I0(sub0_src), .O(sub0_qa_hi));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs0_qb_lo (.I0(sub0_src), .O(sub0_qb_lo));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bs0_qb_hi (.I0(sub0_src), .O(sub0_qb_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign sub0_qa_lo = sub0_src;
			assign sub0_qa_hi = sub0_src;
			assign sub0_qb_lo = sub0_src;
			assign sub0_qb_hi = sub0_src;
`else
			assign sub0_qa_lo = sub[0];
			assign sub0_qa_hi = sub[0];
			assign sub0_qb_lo = sub[0];
			assign sub0_qb_hi = sub[0];
`endif
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					r0_qa_a[gqi*32 +: 32] <= 32'd0;
					r0_qa_b[gqi*32 +: 32] <= 32'd0;
					r0_qb_a[gqi*32 +: 32] <= 32'd0;
					r0_qb_b[gqi*32 +: 32] <= 32'd0;
				end else begin
					r0_qa_b[gqi*32 +: 32] <= x_a[(4*gqi)*32 +: 32];
					r0_qb_a[gqi*32 +: 32] <= x_a[(4*gqi + 3)*32 +: 32];
					r0_qa_a[gqi*32 +: 16] <= sub0_qa_lo ? x_a[(4*gqi + 2)*32 +: 16] : x_a[(4*gqi + 1)*32 +: 16];
					r0_qa_a[gqi*32+16 +: 16] <= sub0_qa_hi ? x_a[(4*gqi + 2)*32+16 +: 16] : x_a[(4*gqi + 1)*32+16 +: 16];
					r0_qb_b[gqi*32 +: 16] <= sub0_qb_lo ? x_a[(4*gqi + 1)*32 +: 16] : x_a[(4*gqi + 2)*32 +: 16];
					r0_qb_b[gqi*32+16 +: 16] <= sub0_qb_hi ? x_a[(4*gqi + 1)*32+16 +: 16] : x_a[(4*gqi + 2)*32+16 +: 16];
				end
			end
		end
	endgenerate

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			r0_valid <= 1'b0;
			r0_warp  <= {WARP_W{1'b0}};
			r0_grp   <= {GRP_W{1'b0}};
			r0_rd    <= 7'd0;
			r0_mask  <= {NPHYS{1'b0}};
			r0_sub   <= 3'd0;
			r0_xa    <= {DW{1'b0}};
		end else begin
			r0_valid <= mine;
			r0_warp  <= x_warp;
			r0_grp   <= x_grp;
			r0_rd    <= x_uop[ATG_UOP_RD +: 7];
			r0_mask  <= x_mask[NPHYS-1:0];
			r0_sub   <= sub_pipe;
			r0_xa    <= x_a;
		end
	end

	/* Stage 1 to 5 pipeline match for QD control & operands (quad-swap pre-muxed at r0 -> r1) */
	(* shreg_extract = "no" *) reg r1_valid, r2_valid, r3_valid;
	(* shreg_extract = "no", max_fanout = 12 *) reg r4_valid, r5_valid;
	(* shreg_extract = "no", keep = "true" *) reg [7:0] r5_valid_rep, pipe_v_s6_rep;
	(* shreg_extract = "no" *) reg [WARP_W-1:0] r1_warp, r2_warp, r3_warp, r4_warp, r5_warp;
	(* shreg_extract = "no" *) reg [GRP_W-1:0]  r1_grp,  r2_grp,  r3_grp,  r4_grp,  r5_grp;
	(* shreg_extract = "no" *) reg [6:0]        r1_rd,   r2_rd,   r3_rd,   r4_rd,   r5_rd;
	(* shreg_extract = "no" *) reg [NPHYS-1:0]  r1_mask, r2_mask, r3_mask, r4_mask, r5_mask;
	(* shreg_extract = "no" *) reg [2:0]        r1_sub,  r2_sub,  r3_sub,  r4_sub;
	(* shreg_extract = "no" *) reg [DW-1:0]     r1_xa,   r2_xa,   r3_xa,   r4_xa,   r5_xa;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg [NPHYS*2-1:0] r4_use_qa, r4_use_qb, r4_use_xa;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg [NPHYS*2-1:0] r5_use_qa, r5_use_qb, r5_use_xa;

	integer qm;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			r1_valid <= 1'b0; r2_valid <= 1'b0; r3_valid <= 1'b0; r4_valid <= 1'b0; r5_valid <= 1'b0;
			r5_valid_rep <= 8'd0;
			r1_warp  <= {WARP_W{1'b0}}; r2_warp <= {WARP_W{1'b0}}; r3_warp <= {WARP_W{1'b0}}; r4_warp <= {WARP_W{1'b0}}; r5_warp <= {WARP_W{1'b0}};
			r1_grp   <= {GRP_W{1'b0}};  r2_grp  <= {GRP_W{1'b0}};  r3_grp  <= {GRP_W{1'b0}};  r4_grp  <= {GRP_W{1'b0}};  r5_grp  <= {GRP_W{1'b0}};
			r1_rd    <= 7'd0;           r2_rd   <= 7'd0;           r3_rd   <= 7'd0;           r4_rd   <= 7'd0;           r5_rd   <= 7'd0;
			r1_mask  <= {NPHYS{1'b0}};  r2_mask <= {NPHYS{1'b0}};  r3_mask <= {NPHYS{1'b0}};  r4_mask <= {NPHYS{1'b0}};  r5_mask <= {NPHYS{1'b0}};
			r1_sub   <= 3'd0;           r2_sub  <= 3'd0;           r3_sub  <= 3'd0;           r4_sub  <= 3'd0;
			r1_xa    <= {DW{1'b0}};     r2_xa   <= {DW{1'b0}};     r3_xa   <= {DW{1'b0}};     r4_xa   <= {DW{1'b0}};     r5_xa   <= {DW{1'b0}};
			r4_use_qa <= {(NPHYS*2){1'b0}};
			r4_use_qb <= {(NPHYS*2){1'b0}};
			r4_use_xa <= {(NPHYS*2){1'b0}};
			r5_use_qa <= {(NPHYS*2){1'b0}};
			r5_use_qb <= {(NPHYS*2){1'b0}};
			r5_use_xa <= {(NPHYS*2){1'b0}};
		end else begin
			r1_valid <= r0_valid; r2_valid <= r1_valid; r3_valid <= r2_valid; r4_valid <= r3_valid; r5_valid <= r4_valid;
			r5_valid_rep <= {8{r4_valid}};
			r1_warp  <= r0_warp;  r2_warp  <= r1_warp;  r3_warp  <= r2_warp;  r4_warp  <= r3_warp;  r5_warp  <= r4_warp;
			r1_grp   <= r0_grp;   r2_grp   <= r1_grp;   r3_grp   <= r2_grp;   r4_grp   <= r3_grp;   r5_grp   <= r4_grp;
			r1_rd    <= r0_rd;    r2_rd    <= r1_rd;    r3_rd    <= r2_rd;    r4_rd    <= r3_rd;    r5_rd    <= r4_rd;
			r1_mask  <= r0_mask;  r2_mask  <= r1_mask;  r3_mask  <= r2_mask;  r4_mask  <= r3_mask;  r5_mask  <= r4_mask;
			r1_sub   <= r0_sub;   r2_sub   <= r1_sub;   r3_sub   <= r2_sub;   r4_sub   <= r3_sub;
			for (qm = 0; qm < NPHYS; qm = qm + 1) begin
				r1_xa[qm*32 +: 32] <= (r0_sub == 3'd2) ? r0_xa[(qm ^ 1)*32 +: 32] :
				                      (r0_sub == 3'd3) ? r0_xa[(qm ^ 2)*32 +: 32] :
				                      (r0_sub == 3'd4) ? r0_xa[(qm ^ 3)*32 +: 32] :
				                      r0_xa[(qm & ~3)*32 +: 32];
				r4_use_qa[qm*2 +: 2] <= {2{r3_valid && ((r3_sub == 3'd0 && (qm & 2) == 0) || (r3_sub == 3'd1 && (qm & 1) == 0))}};
				r4_use_qb[qm*2 +: 2] <= {2{r3_valid && ((r3_sub == 3'd0 && (qm & 2) != 0) || (r3_sub == 3'd1 && (qm & 1) != 0))}};
				r4_use_xa[qm*2 +: 2] <= {2{r3_valid && (r3_sub >= 3'd2)}};
			end
			r2_xa <= r1_xa; r3_xa <= r2_xa; r4_xa <= r3_xa; r5_xa <= r4_xa;
			r5_use_qa <= r4_use_qa;
			r5_use_qb <= r4_use_qb;
			r5_use_xa <= r4_use_xa;
		end
	end

	/* qd: quads inside the group: lane l's partners l^1, l^2, l^3 and l&~3.
	 * The differences x[l|1] - x[l&~1] (sub 0) and x[l|2] - x[l&~2] (sub 1)
	 * take two values per quad, so a quad has two adders: A for lanes 0
	 * and 1 (sub 0) or 0 and 2 (sub 1), B for the other two. */
	wire [DW-1:0] qa_all, qb_all;
	genvar gq, gm;
	generate
		for (gq = 0; gq < NPHYS / 4; gq = gq + 1) begin : g_qd
			wire [31:0] qa, qb;
			wire unused_qa_v, unused_qb_v;
			am_fp_add #(.LAT(5)) u_qa (
				.clk(clk), .rst_n(rst_n), .i_valid(1'b1),
				.i_a(r0_qa_a[gq*32 +: 32]),
				.i_b(r0_qa_b[gq*32 +: 32]), .i_sub(1'b1),
				.o_valid(unused_qa_v), .o_r(qa)
			);
			am_fp_add #(.LAT(5)) u_qb (
				.clk(clk), .rst_n(rst_n), .i_valid(1'b1),
				.i_a(r0_qb_a[gq*32 +: 32]),
				.i_b(r0_qb_b[gq*32 +: 32]), .i_sub(1'b1),
				.o_valid(unused_qb_v), .o_r(qb)
			);
			for (gm = 4*gq; gm < 4*gq + 4; gm = gm + 1) begin : g_l
				assign qa_all[gm*32 +: 32] = qa;
				assign qb_all[gm*32 +: 32] = qb;
			end
		end
	endgenerate

	/* The state machine of the subgroup instructions: IDLE (groups are
	 * staged as they pass; the last one moves to EMIT) and EMIT (group
	 * e_cnt's result enters the pipeline; x_ready in the last). */
	localparam S_IDLE = 1'b0;
	localparam S_EMIT = 1'b1;
	reg st;
	reg [GRP_W-1:0] e_cnt;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* dont_touch = "true" *)
`endif
	reg [GRP_W-1:0] e_cnt_b;
	(* keep = "true" *) reg [NPHYS*3*GRP_W-1:0] e_cnt_rep;
	(* keep = "true" *) reg [31:0] st_idle_rep;
	wire e_last = {{(32-GRP_W){1'b0}}, e_cnt_b} == G - 1;
	wire emit = st == S_EMIT;
	wire stage = sg && st == S_IDLE;
	assign sg_emit_done = (SUBGROUP == 0) || (emit && e_last);
	assign x_ready = !(sg && x_last) || (emit && e_last);

	/* Staging, per warp lane: rs1, EXEC, and the shfl source lane (s_ok: it
	 * exists, 0..31). */
	reg [32*32-1:0] s_d;
	reg [31:0] s_ex;
	reg [31:0] s_ok, s_ok_hi_a, s_ok_hi_b, s_need_ok_hi;
	reg [32*5-1:0] s_src;

	/* The source lane of shfl for lane ln of the group on the bus. */
	/*
	 * Lane ln = x_grp NPHYS + l (disjoint bits); ln + rs2 or ln - rs2 (up,
	 * down) in one adder a lane.
	 */
	wire [NPHYS-1:0] c_ok, c_ok_hi_a, c_ok_hi_b, c_need_ok_hi;
	wire [NPHYS*5-1:0] c_src;
	wire [GRP_W-1:0] x_grp_src, x_grp_stg;
`ifdef SYNTH_KINTEX7
	genvar gxg;
	generate
		for (gxg = 0; gxg < GRP_W; gxg = gxg + 1) begin : g_xgrp_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bxgrp_src (.I0(x_grp[gxg]), .O(x_grp_src[gxg]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bxgrp_stg (.I0(x_grp[gxg]), .O(x_grp_stg[gxg]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar gxg;
	generate
		for (gxg = 0; gxg < GRP_W; gxg = gxg + 1) begin : g_xgrp_buf
			assign x_grp_src[gxg] = x_grp[gxg];
			assign x_grp_stg[gxg] = x_grp[gxg];
		end
	endgenerate
`else
	assign x_grp_src = x_grp;
	assign x_grp_stg = x_grp;
`endif
	genvar gl;
	generate
		for (gl = 0; gl < NPHYS; gl = gl + 1) begin : g_src
			/* verilator lint_off WIDTHTRUNC */
			wire [4:0] ln = ({{(32-GRP_W){1'b0}}, x_grp_src} << $clog2(NPHYS)) | gl;
			/* verilator lint_on WIDTHTRUNC */
			wire [31:0] bv = x_b[gl*32 +: 32];
			wire [2:0] sub_ctl_l = (gl / 2 < 16) ? sub_ctl_p[(gl/2)*3 +: 3] : 3'd0;
	wire [4:0] ln_xor, ln_add, ln_sub;
	wire [3:0] sub_ctl_g;
`ifdef SYNTH_KINTEX7
	genvar glnb;
	for (glnb = 0; glnb < 5; glnb = glnb + 1) begin : g_ln_buf
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lnx (.I0(ln[glnb]), .O(ln_xor[glnb]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lna (.I0(ln[glnb]), .O(ln_add[glnb]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lns (.I0(ln[glnb]), .O(ln_sub[glnb]));
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar glnb;
	for (glnb = 0; glnb < 5; glnb = glnb + 1) begin : g_ln_buf
		assign ln_xor[glnb] = ln[glnb];
		assign ln_add[glnb] = ln[glnb];
		assign ln_sub[glnb] = ln[glnb];
	end
`else
	assign ln_xor = ln; assign ln_add = ln; assign ln_sub = ln;
`endif
			wire [5:0] sum_add, sum_sub;
			wire co_add_unused, bo_sub_unused;
			am_add #(.W(6)) u_sum_add (.a({1'b0, ln_add}), .b({1'b0, bv[4:0]}), .ci(1'b0),
				.s(sum_add), .co(co_add_unused));
			am_sub #(.W(6)) u_sum_sub (.a({1'b0, ln_sub}), .b({1'b0, bv[4:0]}), .bi(1'b0),
				.d(sum_sub), .bo(bo_sub_unused));
			(* keep = "true" *) wire nz0 = |bv[9:5];
			(* keep = "true" *) wire nz1 = |bv[15:10];
			(* keep = "true" *) wire nz2 = |bv[21:16];
			(* keep = "true" *) wire nz3 = |bv[26:22];
			(* keep = "true" *) wire nz4 = |bv[31:27];
			(* keep = "true" *) wire ok_hi = ~(nz0 | nz1 | nz2 | nz3 | nz4);
			/* (local regs: one block's writes do not wake the other lanes' blocks) */
			reg ok;
			reg [4:0] src;
			always @(*) begin
				ok = 1'b1;
				case (sub_ctl_l)
				3'd0: src = bv[4:0];
				3'd2: begin
					src = sum_sub[4:0];
					ok = !sum_sub[5];
				end
				3'd3: begin
					src = sum_add[4:0];
					ok = !sum_add[5];
				end
				3'd4: begin	/* rot: (l + rs2) mod 32, always a lane */
					src = sum_add[4:0];
					ok = 1'b1;
				end
				default: src = ln_xor ^ bv[4:0];	/* 1 xor */
				endcase
			end
			assign c_ok[gl]         = ok;
			assign c_ok_hi_a[gl]    = ~(nz0 | nz1);
			assign c_ok_hi_b[gl]    = ~(nz2 | nz3 | nz4);
			assign c_need_ok_hi[gl] = (sub_ctl_l != 3'd4);
			assign c_src[gl*5 +: 5] = src;
		end
	endgenerate

	/* Results of group e_cnt.  shfl: the source lane's rs1 when the source
	 * exists and is in EXEC, else the lane's own rs1.  ballot: the EXEC
	 * lanes whose rs1 is not 0; vote: any/all of them as a Boolean. */
	reg [31:0] bal;
	integer bl;
	always @(*) begin
		for (bl = 0; bl < 32; bl = bl + 1)
			bal[bl] = s_ex[bl] && (s_d[bl*32 +: 32] != 32'd0);
	end
	wire is_ballot = (op == ATG_LANE_BALLOT);
	wire is_vote   = (op == ATG_LANE_VOTE);
	wire is_shfl   = (op == ATG_LANE_SHFL);
	wire vote_val  = sub_ctl_vote[0] ? (bal == s_ex) : (bal != 32'd0);
	/* shfl writes the EXEC lanes; vote and ballot every lane. */
	wire [31:0] e_base = {{(32-GRP_W){1'b0}}, e_cnt_b} * NPHYS;
	wire [31:0] ex_g;
	wire [GRP_W-1:0] e_cnt_next;
	wire ec_co_unused;
	am_shift #(.W(32), .SW(6), .DIR(1)) u_ex_g (.a(s_ex), .amt(e_base[5:0]), .left(1'b0), .arith(1'b0),
		.y(ex_g));
	wire unused_eb = &{1'b0, e_base[31:6]};
	am_add #(.W(GRP_W)) u_e_cnt (.a(e_cnt_b), .b({GRP_W{1'b0}}), .ci(1'b1), .s(e_cnt_next),
		.co(ec_co_unused));
	wire [NPHYS-1:0] z_lanes = op == ATG_LANE_SHFL ? ex_g[NPHYS-1:0] : {NPHYS{1'b1}};

	wire [GRP_W-1:0] e_cnt_g [0:7];
`ifdef SYNTH_KINTEX7
	genvar gec, geg;
	generate
		for (geg = 0; geg < 8; geg = geg + 1) begin : g_ec_buf
			for (gec = 0; gec < GRP_W; gec = gec + 1) begin : g_ec_b
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ec (.I0(e_cnt[gec]), .O(e_cnt_g[geg][gec]));
			end
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar gec, geg;
	generate
		for (geg = 0; geg < 8; geg = geg + 1) begin : g_ec_buf
			for (gec = 0; gec < GRP_W; gec = gec + 1) begin : g_ec_b
				assign e_cnt_g[geg][gec] = e_cnt[gec];
			end
		end
	endgenerate
`else
	genvar geg;
	generate
		for (geg = 0; geg < 8; geg = geg + 1) begin : g_ec_buf
			assign e_cnt_g[geg] = e_cnt;
		end
	endgenerate
`endif

	/* Stage-0 shuffle pre-lookup -> registered *_d -> Stage-1 s_ex/s_d mux into pipe[1]. */
	wire [NPHYS*2-1:0] shfl_ok_h;
	wire [4:0] shfl_es_h [0:NPHYS*2-1];
	wire [15:0] shfl_self_h [0:NPHYS*2-1];
	genvar gzl, gzh;
	generate
		for (gzl = 0; gzl < NPHYS; gzl = gzl + 1) begin: g_shfl_lane
			wire [GRP_W-1:0] e_cnt_lane = e_cnt_g[gzl >> 2];
			wire [GRP_W-1:0] ec_es, ec_h0, ec_h1;
`ifdef SYNTH_KINTEX7
			genvar gec;
			for (gec = 0; gec < GRP_W; gec = gec + 1) begin : g_ec_lane_buf
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bec_es (.I0(e_cnt_lane[gec]), .O(ec_es[gec]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bec_h0 (.I0(e_cnt_lane[gec]), .O(ec_h0[gec]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_bec_h1 (.I0(e_cnt_lane[gec]), .O(ec_h1[gec]));
			end
`elsif SYNTH_KINTEX_ULTRASCALE
			genvar gec;
			for (gec = 0; gec < GRP_W; gec = gec + 1) begin : g_ec_lane_buf
				assign ec_es[gec] = e_cnt_lane[gec];
				assign ec_h0[gec] = e_cnt_lane[gec];
				assign ec_h1[gec] = e_cnt_lane[gec];
			end
`else
			assign ec_es = e_cnt_rep[(gzl*3 + 0)*GRP_W +: GRP_W];
			assign ec_h0 = e_cnt_rep[(gzl*3 + 1)*GRP_W +: GRP_W];
			assign ec_h1 = e_cnt_rep[(gzl*3 + 2)*GRP_W +: GRP_W];
`endif
			/* verilator lint_off WIDTHTRUNC */
			/* verilator lint_off WIDTHEXPAND */
			wire [4:0] el_l_es = ({{(32-GRP_W){1'b0}}, ec_es} << $clog2(NPHYS)) | {27'd0, gzl[4:0]};
			wire [4:0] el_l_h0 = ({{(32-GRP_W){1'b0}}, ec_h0} << $clog2(NPHYS)) | {27'd0, gzl[4:0]};
			wire [4:0] el_l_h1 = ({{(32-GRP_W){1'b0}}, ec_h1} << $clog2(NPHYS)) | {27'd0, gzl[4:0]};
			/* verilator lint_on WIDTHEXPAND */
			/* verilator lint_on WIDTHTRUNC */
			reg [4:0] es_l;
			integer sl_idx;
			always @(*) begin
				es_l = s_src[4:0];
				for (sl_idx = 1; sl_idx < 32; sl_idx = sl_idx + 1) begin
					if (el_l_es == sl_idx[4:0])
						es_l = s_src[sl_idx*5 +: 5];
				end
			end
			wire s_ok_l = s_ok[el_l_es] && (!s_need_ok_hi[el_l_es] || (s_ok_hi_a[el_l_es] && s_ok_hi_b[el_l_es]));

			for (gzh = 0; gzh < 2; gzh = gzh + 1) begin: g_half
				localparam integer H_IDX = gzl*2 + gzh;
				wire [4:0] el_l_h = gzh[0] ? el_l_h1 : el_l_h0;
				assign shfl_ok_h[H_IDX]   = s_ok_l;
				assign shfl_es_h[H_IDX]   = es_l;
				assign shfl_self_h[H_IDX] = s_d[{el_l_h, gzh[0], 4'd0} +: 16];
			end
		end
	endgenerate

	/* Buffered bal per half-lane */
	wire [15:0] bal_h [0:NPHYS*2-1];
	genvar g_kp, g_b16;
	generate
		for (g_kp = 0; g_kp < NPHYS*2; g_kp = g_kp + 1) begin: g_bal_h
			wire [15:0] bal_src = g_kp[0] ? bal[31:16] : bal[15:0];
`ifdef SYNTH_KINTEX7
			for (g_b16 = 0; g_b16 < 16; g_b16 = g_b16 + 1) begin: g_bal_b
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_bal (.I0(bal_src[g_b16]), .O(bal_h[g_kp][g_b16]));
			end
`elsif SYNTH_KINTEX_ULTRASCALE
			for (g_b16 = 0; g_b16 < 16; g_b16 = g_b16 + 1) begin: g_bal_b
				assign bal_h[g_kp][g_b16] = bal_src[g_b16];
			end
`else
			assign bal_h[g_kp] = bal_src;
`endif
		end
	endgenerate

	(* shreg_extract = "no" *) reg [EW-1:0] pipe [0:SHORT_LAT-1];
	(* keep = "true" *) wire [DW-1:0] pipe_fb;
	(* keep = "true" *) wire [31:0] stg_we_lo, stg_we_hi;
	wire [NPHYS*2-1:0] is_ballot_h_lo, is_ballot_h_hi;
	wire [NPHYS*2-1:0] is_vote_h_lo, is_vote_h_hi;
	wire [NPHYS*2-1:0] vote_val_h_lo, vote_val_h_hi;
	wire [NPHYS*2-1:0] is_shfl_h_lo;
	(* shreg_extract = "no" *) reg [NPHYS*2-1:0] is_ballot_d, is_vote_d, is_shfl_d, shfl_ok_d;
	(* shreg_extract = "no" *) reg [15:0] bal_h_d [0:NPHYS*2-1];
	(* shreg_extract = "no" *) reg [NPHYS*2-1:0] vote_val_d;
	(* shreg_extract = "no" *) reg [4:0] shfl_es_d [0:NPHYS*2-1];
	(* shreg_extract = "no" *) reg [15:0] shfl_self_d [0:NPHYS*2-1];
	wire [15:0] shfl_val_d [0:NPHYS*2-1];
	wire emit_ctrl;
	wire is_ballot_g0, is_ballot_g1;
	wire is_vote_g0, is_vote_g1;
	wire vote_val_g0, vote_val_g1;
	wire is_shfl_g0, is_shfl_g1;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_emit_ctrl (.I0(emit), .O(emit_ctrl));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_bg0       (.I0(is_ballot),  .O(is_ballot_g0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_bg1       (.I0(is_ballot),  .O(is_ballot_g1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_vt0       (.I0(is_vote),    .O(is_vote_g0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_vt1       (.I0(is_vote),    .O(is_vote_g1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_vg0       (.I0(vote_val),   .O(vote_val_g0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_vg1       (.I0(vote_val),   .O(vote_val_g1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_sh0       (.I0(is_shfl),    .O(is_shfl_g0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_sh1       (.I0(is_shfl),    .O(is_shfl_g1));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign emit_ctrl = emit;
	assign is_ballot_g0 = is_ballot;
	assign is_ballot_g1 = is_ballot;
	assign is_vote_g0 = is_vote;
	assign is_vote_g1 = is_vote;
	assign vote_val_g0 = vote_val;
	assign vote_val_g1 = vote_val;
	assign is_shfl_g0 = is_shfl;
	assign is_shfl_g1 = is_shfl;
`else
	assign emit_ctrl     = emit;
	assign is_ballot_g0  = is_ballot;
	assign is_ballot_g1  = is_ballot;
	assign is_vote_g0    = is_vote;
	assign is_vote_g1    = is_vote;
	assign vote_val_g0   = vote_val;
	assign vote_val_g1   = vote_val;
	assign is_shfl_g0    = is_shfl;
	assign is_shfl_g1    = is_shfl;
`endif

	genvar gp;
	generate
		for (gp = 0; gp < NPHYS * 2; gp = gp + 1) begin : g_r4v
			wire r4_use_xa_lo, r4_use_xa_hi;
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_r4x_lo (.I0(r4_use_xa[gp]), .O(r4_use_xa_lo));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_r4x_hi (.I0(r4_use_xa[gp]), .O(r4_use_xa_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign r4_use_xa_lo = r4_use_xa[gp];
			assign r4_use_xa_hi = r4_use_xa[gp];
`else
			assign r4_use_xa_lo = r4_use_xa[gp];
			assign r4_use_xa_hi = r4_use_xa[gp];
`endif
			assign pipe_fb[gp*16 +: 8]     = r4_use_xa_lo ? r4_xa[gp*16 +: 8]     : pipe[SHORT_LAT-2][gp*16 +: 8];
			assign pipe_fb[gp*16 + 8 +: 8] = r4_use_xa_hi ? r4_xa[gp*16 + 8 +: 8] : pipe[SHORT_LAT-2][gp*16 + 8 +: 8];
			wire is_ballot_gp  = (gp < NPHYS) ? is_ballot_g0  : is_ballot_g1;
			wire is_vote_gp    = (gp < NPHYS) ? is_vote_g0    : is_vote_g1;
			wire vote_val_gp   = (gp < NPHYS) ? vote_val_g0   : vote_val_g1;
			wire is_shfl_gp    = (gp < NPHYS) ? is_shfl_g0    : is_shfl_g1;
			wire [4:0] shfl_es_ex;
			wire [4:0] shfl_es_b0a, shfl_es_b0b, shfl_es_b1a, shfl_es_b1b;
			wire [4:0] shfl_es_b2a, shfl_es_b2b, shfl_es_b3a, shfl_es_b3b;
			wire sel_shfl_gp, sel_shfl_gp_0, sel_shfl_gp_1, sel_shfl_gp_2, sel_shfl_gp_3;
`ifdef SYNTH_KINTEX7
			genvar gseb;
			for (gseb = 0; gseb < 5; gseb = gseb + 1) begin : g_se_buf
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seex  (.I0(shfl_es_d[gp][gseb]), .O(shfl_es_ex[gseb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb0a (.I0(shfl_es_d[gp][gseb]), .O(shfl_es_b0a[gseb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb0b (.I0(shfl_es_d[gp][gseb]), .O(shfl_es_b0b[gseb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb1a (.I0(shfl_es_d[gp][gseb]), .O(shfl_es_b1a[gseb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb1b (.I0(shfl_es_d[gp][gseb]), .O(shfl_es_b1b[gseb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb2a (.I0(shfl_es_d[gp][gseb]), .O(shfl_es_b2a[gseb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb2b (.I0(shfl_es_d[gp][gseb]), .O(shfl_es_b2b[gseb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb3a (.I0(shfl_es_d[gp][gseb]), .O(shfl_es_b3a[gseb]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seb3b (.I0(shfl_es_d[gp][gseb]), .O(shfl_es_b3b[gseb]));
			end
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ssg0 (.I0(sel_shfl_gp), .O(sel_shfl_gp_0));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ssg1 (.I0(sel_shfl_gp), .O(sel_shfl_gp_1));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ssg2 (.I0(sel_shfl_gp), .O(sel_shfl_gp_2));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ssg3 (.I0(sel_shfl_gp), .O(sel_shfl_gp_3));
`elsif SYNTH_KINTEX_ULTRASCALE
			genvar gseb;
			for (gseb = 0; gseb < 5; gseb = gseb + 1) begin : g_se_buf
				assign shfl_es_ex[gseb] = shfl_es_d[gp][gseb];
				assign shfl_es_b0a[gseb] = shfl_es_d[gp][gseb];
				assign shfl_es_b0b[gseb] = shfl_es_d[gp][gseb];
				assign shfl_es_b1a[gseb] = shfl_es_d[gp][gseb];
				assign shfl_es_b1b[gseb] = shfl_es_d[gp][gseb];
				assign shfl_es_b2a[gseb] = shfl_es_d[gp][gseb];
				assign shfl_es_b2b[gseb] = shfl_es_d[gp][gseb];
				assign shfl_es_b3a[gseb] = shfl_es_d[gp][gseb];
				assign shfl_es_b3b[gseb] = shfl_es_d[gp][gseb];
			end
			assign sel_shfl_gp_0 = sel_shfl_gp;
			assign sel_shfl_gp_1 = sel_shfl_gp;
			assign sel_shfl_gp_2 = sel_shfl_gp;
			assign sel_shfl_gp_3 = sel_shfl_gp;
`else
			assign shfl_es_ex  = shfl_es_d[gp];
			assign shfl_es_b0a = shfl_es_d[gp];
			assign shfl_es_b0b = shfl_es_d[gp];
			assign shfl_es_b1a = shfl_es_d[gp];
			assign shfl_es_b1b = shfl_es_d[gp];
			assign shfl_es_b2a = shfl_es_d[gp];
			assign shfl_es_b2b = shfl_es_d[gp];
			assign shfl_es_b3a = shfl_es_d[gp];
			assign shfl_es_b3b = shfl_es_d[gp];
			assign sel_shfl_gp_0 = sel_shfl_gp;
			assign sel_shfl_gp_1 = sel_shfl_gp;
			assign sel_shfl_gp_2 = sel_shfl_gp;
			assign sel_shfl_gp_3 = sel_shfl_gp;
`endif
			assign sel_shfl_gp   = shfl_ok_d[gp] && s_ex[shfl_es_ex];
			assign shfl_val_d[gp][1:0]   = sel_shfl_gp_0 ? s_d[{shfl_es_b0a, gp[0], 4'd0} +: 2]  : shfl_self_d[gp][1:0];
			assign shfl_val_d[gp][3:2]   = sel_shfl_gp_0 ? s_d[{shfl_es_b0b, gp[0], 4'd2} +: 2]  : shfl_self_d[gp][3:2];
			assign shfl_val_d[gp][5:4]   = sel_shfl_gp_1 ? s_d[{shfl_es_b1a, gp[0], 4'd4} +: 2]  : shfl_self_d[gp][5:4];
			assign shfl_val_d[gp][7:6]   = sel_shfl_gp_1 ? s_d[{shfl_es_b1b, gp[0], 4'd6} +: 2]  : shfl_self_d[gp][7:6];
			assign shfl_val_d[gp][9:8]   = sel_shfl_gp_2 ? s_d[{shfl_es_b2a, gp[0], 4'd8} +: 2]  : shfl_self_d[gp][9:8];
			assign shfl_val_d[gp][11:10] = sel_shfl_gp_2 ? s_d[{shfl_es_b2b, gp[0], 4'd10} +: 2] : shfl_self_d[gp][11:10];
			assign shfl_val_d[gp][13:12] = sel_shfl_gp_3 ? s_d[{shfl_es_b3a, gp[0], 4'd12} +: 2] : shfl_self_d[gp][13:12];
			assign shfl_val_d[gp][15:14] = sel_shfl_gp_3 ? s_d[{shfl_es_b3b, gp[0], 4'd14} +: 2] : shfl_self_d[gp][15:14];
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_bal_lo  (.I0(is_ballot_gp),  .O(is_ballot_h_lo[gp]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_bal_hi  (.I0(is_ballot_gp),  .O(is_ballot_h_hi[gp]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_vot_lo  (.I0(is_vote_gp),    .O(is_vote_h_lo[gp]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_vot_hi  (.I0(is_vote_gp),    .O(is_vote_h_hi[gp]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_val_lo  (.I0(vote_val_gp),   .O(vote_val_h_lo[gp]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_val_hi  (.I0(vote_val_gp),   .O(vote_val_h_hi[gp]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_shf_lo  (.I0(is_shfl_gp),    .O(is_shfl_h_lo[gp]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign is_ballot_h_lo[gp] = is_ballot_gp;
			assign is_ballot_h_hi[gp] = is_ballot_gp;
			assign is_vote_h_lo[gp] = is_vote_gp;
			assign is_vote_h_hi[gp] = is_vote_gp;
			assign vote_val_h_lo[gp] = vote_val_gp;
			assign vote_val_h_hi[gp] = vote_val_gp;
			assign is_shfl_h_lo[gp] = is_shfl_gp;
`else
			assign is_ballot_h_lo[gp] = is_ballot_gp;
			assign is_ballot_h_hi[gp] = is_ballot_gp;
			assign is_vote_h_lo[gp]   = is_vote_gp;
			assign is_vote_h_hi[gp]   = is_vote_gp;
			assign vote_val_h_lo[gp]  = vote_val_gp;
			assign vote_val_h_hi[gp]  = vote_val_gp;
			assign is_shfl_h_lo[gp]   = is_shfl_gp;
`endif
		end
		wire [G-1:0] stage_grp;
		genvar gg;
		for (gg = 0; gg < G; gg = gg + 1) begin : g_stg_grp
			assign stage_grp[gg] = stage && (gg[GRP_W-1:0] == x_grp_stg);
		end
		for (gp = 0; gp < 32; gp = gp + 1) begin : g_stgw
`ifdef SYNTH_KINTEX7
			wire stg_cond = (gp / NPHYS < G) ? stage_grp[gp / NPHYS] : 1'b0;
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_stgw_l (.I0(stg_cond), .O(stg_we_lo[gp]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_stgw_h (.I0(stg_cond), .O(stg_we_hi[gp]));
`elsif SYNTH_KINTEX_ULTRASCALE
			wire stg_cond = (gp / NPHYS < G) ? stage_grp[gp / NPHYS] : 1'b0;
			assign stg_we_lo[gp] = stg_cond;
			assign stg_we_hi[gp] = stg_cond;
`else
			localparam integer GP_G = gp / NPHYS;
			wire stg_cond = (GP_G < G) ? (sg && st_idle_rep[gp] && (GP_G[GRP_W-1:0] == x_grp_stg)) : 1'b0;
			assign stg_we_lo[gp] = stg_cond;
			assign stg_we_hi[gp] = stg_cond;
`endif
		end
	endgenerate

	wire [NPHYS*2-1:0] ib_d_lo, ib_d_hi, iv_d_lo, iv_d_hi, is_d_lo, is_d_hi;
	wire stg_last_st, stg_last_ec0, stg_last_ec1, stg_last_ec2;
	wire emit_st_c, emit_ec0, emit_ec1, emit_ec2;
	wire stg_last_rlo, stg_last_rhi, emit_rlo, emit_rhi;
`ifdef SYNTH_KINTEX7
	genvar gdl;
	generate
		for (gdl = 0; gdl < NPHYS * 2; gdl = gdl + 1) begin : g_d_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ibdl (.I0(is_ballot_d[gdl]), .O(ib_d_lo[gdl]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ibdh (.I0(is_ballot_d[gdl]), .O(ib_d_hi[gdl]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ivdl (.I0(is_vote_d[gdl]),   .O(iv_d_lo[gdl]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ivdh (.I0(is_vote_d[gdl]),   .O(iv_d_hi[gdl]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_isdl (.I0(is_shfl_d[gdl]),   .O(is_d_lo[gdl]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_isdh (.I0(is_shfl_d[gdl]),   .O(is_d_hi[gdl]));
		end
	endgenerate
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slst  (.I0(stage && x_last), .O(stg_last_st));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slrlo (.I0(stage && x_last), .O(stg_last_rlo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slrhi (.I0(stage && x_last), .O(stg_last_rhi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slec0 (.I0(stage && x_last), .O(stg_last_ec0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slec1 (.I0(stage && x_last), .O(stg_last_ec1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slec2 (.I0(stage && x_last), .O(stg_last_ec2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_emst  (.I0(emit), .O(emit_st_c));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_emrlo (.I0(emit), .O(emit_rlo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_emrhi (.I0(emit), .O(emit_rhi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_emec0 (.I0(emit), .O(emit_ec0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_emec1 (.I0(emit), .O(emit_ec1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_emec2 (.I0(emit), .O(emit_ec2));
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar gdl;
	generate
		for (gdl = 0; gdl < NPHYS * 2; gdl = gdl + 1) begin : g_d_buf
			assign ib_d_lo[gdl] = is_ballot_d[gdl];
			assign ib_d_hi[gdl] = is_ballot_d[gdl];
			assign iv_d_lo[gdl] = is_vote_d[gdl];
			assign iv_d_hi[gdl] = is_vote_d[gdl];
			assign is_d_lo[gdl] = is_shfl_d[gdl];
			assign is_d_hi[gdl] = is_shfl_d[gdl];
		end
	endgenerate
	assign stg_last_st = stage && x_last;
	assign stg_last_rlo = stage && x_last;
	assign stg_last_rhi = stage && x_last;
	assign stg_last_ec0 = stage && x_last;
	assign stg_last_ec1 = stage && x_last;
	assign stg_last_ec2 = stage && x_last;
	assign emit_st_c = emit;
	assign emit_rlo = emit;
	assign emit_rhi = emit;
	assign emit_ec0 = emit;
	assign emit_ec1 = emit;
	assign emit_ec2 = emit;
`else
	assign ib_d_lo = is_ballot_d; assign ib_d_hi = is_ballot_d;
	assign iv_d_lo = is_vote_d;   assign iv_d_hi = is_vote_d;
	assign is_d_lo = is_shfl_d;   assign is_d_hi = is_shfl_d;
	assign stg_last_st  = stage && x_last;
	assign stg_last_rlo = stage && x_last;
	assign stg_last_rhi = stage && x_last;
	assign stg_last_ec0 = stage && x_last;
	assign stg_last_ec1 = stage && x_last;
	assign stg_last_ec2 = stage && x_last;
	assign emit_st_c = emit; assign emit_rlo = emit; assign emit_rhi = emit;
	assign emit_ec0  = emit; assign emit_ec1 = emit; assign emit_ec2 = emit;
`endif

	integer k, kp;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st <= S_IDLE;
			e_cnt <= {GRP_W{1'b0}};
			e_cnt_b <= {GRP_W{1'b0}};
			for (k = 0; k < SHORT_LAT; k = k + 1)
				pipe[k] <= {EW{1'b0}};
			pipe_v_s6_rep <= 8'd0;
			is_ballot_d <= {(NPHYS*2){1'b0}};
			is_vote_d   <= {(NPHYS*2){1'b0}};
			is_shfl_d   <= {(NPHYS*2){1'b0}};
			shfl_ok_d   <= {(NPHYS*2){1'b0}};
			vote_val_d  <= {(NPHYS*2){1'b0}};
			for (kp = 0; kp < NPHYS * 2; kp = kp + 1) begin
				bal_h_d[kp]     <= 16'd0;
				shfl_es_d[kp]   <= 5'd0;
				shfl_self_d[kp] <= 16'd0;
			end
		end else begin
			if (emit_ctrl)
				pipe[0][EW-1:DW] <= {wrd, x_warp, e_cnt_b, x_uop[ATG_UOP_RD +: 7], z_lanes};
			else
				pipe[0][EW-1:DW] <= {(EW-DW){1'b0}};

			pipe[0][DW-1:0] <= {DW{1'b0}};
			for (kp = 0; kp < NPHYS * 2; kp = kp + 1) begin
				is_ballot_d[kp] <= is_ballot_h_lo[kp];
				is_vote_d[kp]   <= is_vote_h_lo[kp];
				is_shfl_d[kp]   <= is_shfl_h_lo[kp];
				shfl_ok_d[kp]   <= shfl_ok_h[kp];
				bal_h_d[kp]     <= bal_h[kp];
				vote_val_d[kp]  <= vote_val_h_lo[kp];
				shfl_es_d[kp]   <= shfl_es_h[kp];
				shfl_self_d[kp] <= shfl_self_h[kp];
			end

			pipe[1][EW-1:DW] <= pipe[0][EW-1:DW];
			for (kp = 0; kp < NPHYS * 2; kp = kp + 1) begin
				pipe[1][kp*16 +: 8] <= ib_d_lo[kp] ? bal_h_d[kp][7:0] :
				                       iv_d_lo[kp] ? {8{vote_val_d[kp]}} :
				                       is_d_lo[kp] ? shfl_val_d[kp][7:0] :
				                       pipe[0][kp*16 +: 8];

				pipe[1][kp*16 + 8 +: 8] <= ib_d_hi[kp] ? bal_h_d[kp][15:8] :
				                          iv_d_hi[kp] ? {8{vote_val_d[kp]}} :
				                          is_d_hi[kp] ? shfl_val_d[kp][15:8] :
				                          pipe[0][kp*16 + 8 +: 8];
			end

			for (k = 2; k < SHORT_LAT; k = k + 1)
				pipe[k] <= pipe[k-1];
			pipe_v_s6_rep <= {8{pipe[SHORT_LAT-2][EW-1]}};

			if (stg_last_st) begin
				st <= S_EMIT;
				e_cnt <= {GRP_W{1'b0}};
			e_cnt_b <= {GRP_W{1'b0}};
			end else if (emit_st_c) begin
				if (e_last) begin
					st <= S_IDLE;
				end else begin
					e_cnt <= e_cnt_next;
					e_cnt_b <= e_cnt_next;
				end
			end
		end
	end

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st_idle_rep[15:0] <= 16'hFFFF;
		end else if (stg_last_rlo) begin
			st_idle_rep[15:0] <= 16'd0;
		end else if (emit_rlo && e_last) begin
			st_idle_rep[15:0] <= 16'hFFFF;
		end
	end
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st_idle_rep[31:16] <= 16'hFFFF;
		end else if (stg_last_rhi) begin
			st_idle_rep[31:16] <= 16'd0;
		end else if (emit_rhi && e_last) begin
			st_idle_rep[31:16] <= 16'hFFFF;
		end
	end
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			e_cnt_rep[0 +: (NPHYS*GRP_W)] <= {(NPHYS*GRP_W){1'b0}};
		end else if (stg_last_ec0) begin
			e_cnt_rep[0 +: (NPHYS*GRP_W)] <= {(NPHYS*GRP_W){1'b0}};
		end else if (emit_ec0 && !e_last) begin
			e_cnt_rep[0 +: (NPHYS*GRP_W)] <= {(NPHYS){e_cnt_next}};
		end
	end
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			e_cnt_rep[(NPHYS*GRP_W) +: (NPHYS*GRP_W)] <= {(NPHYS*GRP_W){1'b0}};
		end else if (stg_last_ec1) begin
			e_cnt_rep[(NPHYS*GRP_W) +: (NPHYS*GRP_W)] <= {(NPHYS*GRP_W){1'b0}};
		end else if (emit_ec1 && !e_last) begin
			e_cnt_rep[(NPHYS*GRP_W) +: (NPHYS*GRP_W)] <= {(NPHYS){e_cnt_next}};
		end
	end
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			e_cnt_rep[(2*NPHYS*GRP_W) +: (NPHYS*GRP_W)] <= {(NPHYS*GRP_W){1'b0}};
		end else if (stg_last_ec2) begin
			e_cnt_rep[(2*NPHYS*GRP_W) +: (NPHYS*GRP_W)] <= {(NPHYS*GRP_W){1'b0}};
		end else if (emit_ec2 && !e_last) begin
			e_cnt_rep[(2*NPHYS*GRP_W) +: (NPHYS*GRP_W)] <= {(NPHYS){e_cnt_next}};
		end
	end

	/* The staging registers (no reset: written before they are read). */
	integer m;
	always @(posedge clk) begin
		for (m = 0; m < 32; m = m + 1) begin
			if (stg_we_lo[m]) begin
				s_d[m*32 +: 16] <= x_a[(m % NPHYS)*32 +: 16];
				s_ex[m] <= x_mask[m % NPHYS];
				s_ok[m] <= c_ok[m % NPHYS];
				s_ok_hi_a[m] <= c_ok_hi_a[m % NPHYS];
				s_ok_hi_b[m] <= c_ok_hi_b[m % NPHYS];
				s_need_ok_hi[m] <= c_need_ok_hi[m % NPHYS];
			end
			if (stg_we_hi[m]) begin
				s_d[m*32 + 16 +: 16] <= x_a[(m % NPHYS)*32 + 16 +: 16];
				s_src[m*5 +: 5] <= c_src[(m % NPHYS)*5 +: 5];
			end
		end
	end

	wire [EW-1:0] o = pipe[SHORT_LAT-1];
	generate
	if (SHORT_LAT > 6) begin : g_lat7
		wire [EW-1:0] o_s6 = pipe[5];
		(* shreg_extract = "no" *) reg r6_valid;
		(* shreg_extract = "no", keep = "true" *) reg [7:0] r6_valid_rep;
		(* shreg_extract = "no" *) reg [WARP_W-1:0] r6_warp;
		(* shreg_extract = "no" *) reg [GRP_W-1:0]  r6_grp;
		(* shreg_extract = "no" *) reg [6:0]        r6_rd;
		(* shreg_extract = "no" *) reg [NPHYS-1:0]  r6_lanes;
		(* shreg_extract = "no" *) reg [DW-1:0]     r6_data;
		integer g_l7;
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				r6_valid     <= 1'b0;
				r6_valid_rep <= 8'd0;
				r6_warp      <= {WARP_W{1'b0}};
				r6_grp       <= {GRP_W{1'b0}};
				r6_rd        <= 7'd0;
				r6_lanes     <= {NPHYS{1'b0}};
			end else begin
				r6_valid     <= r5_valid ? 1'b1 : o_s6[EW-1];
				r6_valid_rep <= {8{r5_valid ? 1'b1 : o_s6[EW-1]}};
				r6_warp      <= r5_valid ? r5_warp : o_s6[EW-2 -: WARP_W];
				r6_grp       <= r5_valid ? r5_grp  : o_s6[EW-2-WARP_W -: GRP_W];
				r6_rd        <= r5_valid ? r5_rd   : o_s6[EW-2-WARP_W-GRP_W -: 7];
				r6_lanes     <= r5_valid ? r5_mask : o_s6[DW +: NPHYS];
			end
		end
		always @(posedge clk) begin
			for (g_l7 = 0; g_l7 < NPHYS * 2; g_l7 = g_l7 + 1)
				r6_data[g_l7*16 +: 16] <= r5_use_qa[g_l7] ? qa_all[g_l7*16 +: 16] :
				                           r5_use_qb[g_l7] ? qb_all[g_l7*16 +: 16] :
				                           r5_use_xa[g_l7] ? r5_xa[g_l7*16 +: 16]  :
				                           o_s6[g_l7*16 +: 16];
		end
		if (SHORT_LAT == 7) begin : g_out7
			assign s_valid     = r6_valid;
			assign s_valid_rep = r6_valid_rep;
			assign s_warp      = r6_warp;
			assign s_grp       = r6_grp;
			assign s_rd        = r6_rd;
			assign s_lanes     = r6_lanes;
			assign s_data      = r6_data;
		end else begin : g_out_gt7
			localparam integer EXTRA7 = SHORT_LAT - 7;
			(* shreg_extract = "no" *) reg [EXTRA7-1:0]     ex_valid;
			(* shreg_extract = "no", keep = "true" *) reg [7:0] ex_valid_rep [0:EXTRA7-1];
			(* shreg_extract = "no" *) reg [WARP_W-1:0]    ex_warp  [0:EXTRA7-1];
			(* shreg_extract = "no" *) reg [GRP_W-1:0]     ex_grp   [0:EXTRA7-1];
			(* shreg_extract = "no" *) reg [6:0]           ex_rd    [0:EXTRA7-1];
			(* shreg_extract = "no" *) reg [NPHYS-1:0]     ex_lanes [0:EXTRA7-1];
			(* shreg_extract = "no" *) reg [DW-1:0]        ex_data  [0:EXTRA7-1];
			integer ke7;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					ex_valid <= {EXTRA7{1'b0}};
					for (ke7 = 0; ke7 < EXTRA7; ke7 = ke7 + 1) begin
						ex_valid_rep[ke7] <= 8'd0;
						ex_warp[ke7]      <= {WARP_W{1'b0}};
						ex_grp[ke7]       <= {GRP_W{1'b0}};
						ex_rd[ke7]        <= 7'd0;
						ex_lanes[ke7]     <= {NPHYS{1'b0}};
					end
				end else begin
					ex_valid[0]     <= r6_valid;
					ex_valid_rep[0] <= r6_valid_rep;
					ex_warp[0]      <= r6_warp;
					ex_grp[0]       <= r6_grp;
					ex_rd[0]        <= r6_rd;
					ex_lanes[0]     <= r6_lanes;
					for (ke7 = 1; ke7 < EXTRA7; ke7 = ke7 + 1) begin
						ex_valid[ke7]     <= ex_valid[ke7-1];
						ex_valid_rep[ke7] <= ex_valid_rep[ke7-1];
						ex_warp[ke7]      <= ex_warp[ke7-1];
						ex_grp[ke7]       <= ex_grp[ke7-1];
						ex_rd[ke7]        <= ex_rd[ke7-1];
						ex_lanes[ke7]     <= ex_lanes[ke7-1];
					end
				end
			end
			always @(posedge clk) begin
				ex_data[0] <= r6_data;
				for (ke7 = 1; ke7 < EXTRA7; ke7 = ke7 + 1)
					ex_data[ke7] <= ex_data[ke7-1];
			end
			assign s_valid     = ex_valid[EXTRA7-1];
			assign s_valid_rep = ex_valid_rep[EXTRA7-1];
			assign s_warp      = ex_warp[EXTRA7-1];
			assign s_grp       = ex_grp[EXTRA7-1];
			assign s_rd        = ex_rd[EXTRA7-1];
			assign s_lanes     = ex_lanes[EXTRA7-1];
			assign s_data      = ex_data[EXTRA7-1];
		end
		wire unused_o_lat7 = &{1'b0, o, r5_valid_rep, pipe_v_s6_rep};
	end else begin : g_lat6
		assign s_valid = r5_valid ? 1'b1 : o[EW-1];
		assign s_valid_rep = r5_valid_rep | pipe_v_s6_rep;
		assign s_warp  = r5_valid ? r5_warp : o[EW-2 -: WARP_W];
		assign s_grp   = r5_valid ? r5_grp : o[EW-2-WARP_W -: GRP_W];
		assign s_rd    = r5_valid ? r5_rd : o[EW-2-WARP_W-GRP_W -: 7];
		assign s_lanes = r5_valid ? r5_mask : o[DW +: NPHYS];

		genvar g_sd;
		for (g_sd = 0; g_sd < NPHYS * 2; g_sd = g_sd + 1) begin : g_s_data
			assign s_data[g_sd*16 +: 16] = r5_use_qa[g_sd] ? qa_all[g_sd*16 +: 16] :
			                               r5_use_qb[g_sd] ? qb_all[g_sd*16 +: 16] :
			                               r5_use_xa[g_sd] ? r5_xa[g_sd*16 +: 16]  :
			                               o[g_sd*16 +: 16];
		end
	end
	endgenerate

	wire unused_ok = &{1'b0, x_sbe, x_pc, x_c, x_mask[2*NPHYS-1:NPHYS], x_info,
		x_uop, sub[4:3], ex_g, pipe_fb, (NWARPS != 0)};
endmodule


`default_nettype wire
`endif
