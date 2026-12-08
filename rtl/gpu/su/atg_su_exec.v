/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_exec: Warp control: EXEC and KILLED per warp, the
 * exec.set/and/or/save and kill instructions, warp-uniform branches
 * (bany/bnone/ball/j/bexnz/bexz), end and bar; tells the scheduler where
 * the warp continues.
 *
 * The behaviour, and where it differs from
 * the design: spec/gpu/su/atg_su_exec.md (§10 Status).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_exec #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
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
	/* Short result to atg_su_wb (exactly SHORT_LAT cycles after x_valid) */
	output wire s_valid,
	output wire [7:0] s_valid_rep,
	output wire [WARP_W-1:0] s_warp,
	output wire [GRP_W-1:0] s_grp,
	output wire [6:0] s_rd,
	output wire [NPHYS*32-1:0] s_data,
	output wire [NPHYS-1:0] s_lanes,
	/* Warp control (to atg_su_sched) */
	output wire wc_valid,
	output wire [WARP_W-1:0] wc_warp,
	output wire [1:0] wc_op,
	output wire [15:0] wc_pc,
	/* EXEC state */
	input wire [WARP_W-1:0] q_warp,
	output wire [31:0] q_exec,
	output wire [31:0] q_killed,
	input wire init_valid,
	input wire [WARP_W-1:0] init_warp,
	input wire [31:0] init_mask
);
`include "atg_su_uop.vh"

	localparam DW = NPHYS * 32;
	localparam EW = 1 + WARP_W + GRP_W + 7 + NPHYS + DW;
	localparam SKID_W = WARP_W + GRP_W + 1 + 16 + UOP_W + DW;
	localparam LAT_REM = (SHORT_LAT > 2) ? (SHORT_LAT - 2) : 1;

	wire rst_p = !rst_n;
	wire [NWARPS*32-1:0] exec_r, kill_r;

	/* Stage 1: skid-registered input boundary decoupling opd/rf from EXEC logic */
	wire s1_valid;
	wire [SKID_W-1:0] s1_data;
	wire x_exec_in = x_valid && (x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_EXEC);
	atg_su_skid #(.W(SKID_W), .SL_S(8)) u_exec_skid (
		.clk(clk), .rst_n(rst_n),
		.in_valid(x_exec_in), .in_ready(x_ready),
		.in_data({x_warp, x_grp, x_last, x_pc, x_uop, x_a}),
		.out_valid(s1_valid), .out_ready(1'b1), .out_data(s1_data)
	);

	wire [WARP_W-1:0] s1_warp_raw = s1_data[DW + UOP_W + 16 + 1 + GRP_W +: WARP_W];
	wire [WARP_W-1:0] s1_warp, s1_warp_b0, s1_warp_b1, s1_warp_b2, s1_warp_b3;
	wire [GRP_W-1:0]  s1_grp_raw = s1_data[DW + UOP_W + 16 + 1 +: GRP_W];
	wire [GRP_W-1:0]  s1_grp_lo, s1_grp_hi;
	wire [GRP_W-1:0]  s1_grp = s1_grp_lo;
	wire              s1_last_raw = s1_data[DW + UOP_W + 16];
	wire              s1_last;
	wire s1_valid_a, s1_valid_b, s1_valid_c, s1_valid_d, s1_valid_e;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_s1va (.I0(s1_valid), .O(s1_valid_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_s1vb (.I0(s1_valid), .O(s1_valid_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_s1vc (.I0(s1_valid), .O(s1_valid_c));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_s1vd (.I0(s1_valid), .O(s1_valid_d));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_s1ve (.I0(s1_valid), .O(s1_valid_e));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_s1la (.I0(s1_last_raw), .O(s1_last));
	genvar gsw;
	for (gsw = 0; gsw < GRP_W; gsw = gsw + 1) begin : g_s1g_buf
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_s1gl (.I0(s1_grp_raw[gsw]), .O(s1_grp_lo[gsw]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_s1gh (.I0(s1_grp_raw[gsw]), .O(s1_grp_hi[gsw]));
	end
	for (gsw = 0; gsw < WARP_W; gsw = gsw + 1) begin : g_s1w_buf
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_s1w  (.I0(s1_warp_raw[gsw]), .O(s1_warp[gsw]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_s1w0 (.I0(s1_warp[gsw]),     .O(s1_warp_b0[gsw]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_s1w1 (.I0(s1_warp[gsw]),     .O(s1_warp_b1[gsw]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_s1w2 (.I0(s1_warp[gsw]),     .O(s1_warp_b2[gsw]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_s1w3 (.I0(s1_warp[gsw]),     .O(s1_warp_b3[gsw]));
	end
`else
	assign s1_valid_a = s1_valid;
	assign s1_valid_b = s1_valid;
	assign s1_valid_c = s1_valid;
	assign s1_valid_d = s1_valid;
	assign s1_valid_e = s1_valid;
	assign s1_last    = s1_last_raw;
	assign s1_warp    = s1_warp_raw;
	assign s1_warp_b0 = s1_warp_raw;
	assign s1_warp_b1 = s1_warp_raw;
	assign s1_warp_b2 = s1_warp_raw;
	assign s1_warp_b3 = s1_warp_raw;
	assign s1_grp_lo  = s1_grp_raw;
	assign s1_grp_hi  = s1_grp_raw;
`endif
	wire [15:0]       s1_pc   = s1_data[DW + UOP_W +: 16];
	wire [UOP_W-1:0]  s1_uop  = s1_data[DW +: UOP_W];
	wire [DW-1:0]     s1_a    = s1_data[DW-1:0];

	wire [7:0]  s1_op    = s1_uop[ATG_UOP_OP +: 8];
	wire [31:0] s1_imm   = s1_uop[ATG_UOP_IMM +: 32];
	wire [6:0]  s1_rd    = s1_uop[ATG_UOP_RD +: 7];

	/* Stage 2 combinational: per-lane Boolean zero-detect, opcode predecode, PC+1 / target add */
	wire [NPHYS-1:0] s1_bt;
	genvar gl;
	generate
		for (gl = 0; gl < NPHYS; gl = gl + 1) begin : g_bt
			wire bt_hi = |s1_a[gl*32 + 16 +: 16];
			wire bt_lo = |s1_a[gl*32 +: 16];
			assign s1_bt[gl] = bt_hi | bt_lo;
		end
	endgenerate

	wire [15:0] s1_pc_p1, s1_pc_tgt;
	wire [1:0] pc_co_unused;
	am_add #(.W(16)) u_pc_p1  (.a(s1_pc), .b(16'd1),         .ci(1'b0), .s(s1_pc_p1),  .co(pc_co_unused[0]));
	am_add #(.W(16)) u_pc_tgt (.a(s1_pc), .b(s1_imm[15:0]),  .ci(1'b0), .s(s1_pc_tgt), .co(pc_co_unused[1]));

	wire s1_is_br      = (s1_op <= ATG_EXEC_BEXZ);
	wire s1_is_kill    = (s1_op == ATG_EXEC_KILL);
	wire s1_is_exec_op = (s1_op == ATG_EXEC_SET || s1_op == ATG_EXEC_AND || s1_op == ATG_EXEC_OR);
	wire s1_is_save    = (s1_op == ATG_EXEC_SAVE) && s1_uop[ATG_UOP_WRD];
	wire s1_is_wc      = s1_last && (s1_is_br || s1_op == ATG_EXEC_END || s1_op == ATG_EXEC_BAR);
	wire [1:0] s1_wc_op = (s1_op == ATG_EXEC_END) ? 2'd1 : (s1_op == ATG_EXEC_BAR) ? 2'd2 : 2'd0;
	localparam integer NG = 32 / NPHYS;
	localparam integer NWG = NWARPS * NG;
	wire [NWG/2-1:0] s1_wg_1h_lo = ({{(NWG/2-1){1'b0}}, 1'b1} << ({s1_warp_b0, s1_grp_lo})) & {NWG/2{!s1_warp_b0[WARP_W-1]}};
	wire [NWG/2-1:0] s1_wg_1h_hi = ({{(NWG/2-1){1'b0}}, 1'b1} << ({s1_warp_b1[WARP_W-2:0], s1_grp_hi})) & {NWG/2{s1_warp_b1[WARP_W-1]}};
	wire [NWG-1:0] s1_wg_1h = {s1_wg_1h_hi, s1_wg_1h_lo};
	wire [NWARPS-1:0] s1_warp_1h = ({{(NWARPS-1){1'b0}}, 1'b1} << s1_warp_b2);
	wire [NG-1:0] s1_grp_1h = ({{(NG-1){1'b0}}, 1'b1} << s1_grp);
	wire s1_br_j     = (s1_op == ATG_EXEC_J);
	wire s1_br_bexnz = (s1_op == ATG_EXEC_BEXNZ);
	wire s1_br_bexz  = (s1_op == ATG_EXEC_BEXZ);
	wire s1_br_ball  = s1_is_br && (s1_op[2:0] == ATG_EXEC_BALL[2:0]);
	wire s1_br_bany  = s1_is_br && (s1_op[2:0] == ATG_EXEC_BANY[2:0]);
	wire s1_br_bnone = s1_is_br && (s1_op[2:0] == ATG_EXEC_BNONE[2:0]);

	/* Stage 2 registers */
	(* max_fanout = 16 *) reg              s2_valid;
	(* keep = "true", equivalent_register_removal = "no" *) reg s2_valid_kl, s2_valid_ex, s1_valid_wc;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_exec0, en_post_exec1, en_post_exec2, en_post_exec3, en_post_exec4, en_post_exec5;
	(* shreg_extract = "no", keep = "true" *) reg [NWARPS*32-1:0] s2_br_mask;
	(* max_fanout = 12 *) reg [WARP_W-1:0] s2_warp;
	(* keep = "true", equivalent_register_removal = "no" *) reg [WARP_W-1:0] s2_warp_ex_lo_r, s2_warp_ex_hi_r, s2_warp_nz_r, s2_warp_x_r;
	(* max_fanout = 12 *) reg [GRP_W-1:0]  s2_grp;
	(* keep = "true", equivalent_register_removal = "no" *) reg [GRP_W-1:0] s2_grp_br_r, s2_grp_lo_r, s2_grp_hi_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NWG-1:0] s2_wg_1h_br_a, s2_wg_1h_br_b, s2_wg_1h_br2_a, s2_wg_1h_br2_b, s2_wg_1h_ex, s2_wg_1h_kl;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NWARPS-1:0] s2_warp_1h_nz, s2_wg_exec_en;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NWARPS*2-1:0] s2_op_w_r;
	(* max_fanout = 12 *) reg              s2_last, s2_last_b;
	(* max_fanout = 12 *) reg [2:0]        s2_op3;
	(* max_fanout = 12 *) reg [7:0]        s2_op;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NPHYS-1:0] s2_bt, s2_bt_br, s2_bt_all, s2_bt_kl;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NWARPS*NPHYS-1:0] s2_bt_ex_w;
	(* max_fanout = 12 *) reg              s2_is_br, s2_is_kill, s2_is_exec_op, s2_is_save, s2_is_wc;
	(* keep = "true", equivalent_register_removal = "no" *) reg s2_br_j, s2_br_bexnz, s2_br_bexz, s2_br_ball, s2_br_bany, s2_br_bnone;
	(* keep = "true", equivalent_register_removal = "no" *) reg s2_wc_v_ce0, s2_wc_v_ce1, s2_wc_v_ce2;
	(* max_fanout = 12 *) reg [1:0]        s2_wc_op;
	reg [6:0]                              s2_rd;
	reg [7:0]                              s2_pc_p1_lo, s2_pc_p1_hi, s2_pc_tgt_lo, s2_pc_tgt_hi;

	wire [3:0] s1_vg = {s1_valid_d, s1_valid_c, {2{s1_valid_a}}} & en_post_exec5[15:12];
	wire s1_v_ce0  = s1_vg[0] && en_post_exec0[10];
	wire s1_v_ce1  = s1_vg[0] && en_post_exec0[11];
	wire s1_v_ce2  = s1_vg[0] && en_post_exec0[12];
	wire s1_v_ce3a = s1_vg[0] && en_post_exec0[13];
	wire s1_v_ce3b = s1_vg[0] && en_post_exec4[0];
	wire s1_v_ce4a = s1_vg[1] && en_post_exec0[14];
	wire s1_v_ce4b = s1_vg[1] && en_post_exec4[1];
	wire s1_v_ce4c = s1_vg[1] && en_post_exec4[2];
	wire s1_v_ce5a = s1_vg[1] && en_post_exec0[15];
	wire s1_v_ce5b = s1_vg[1] && en_post_exec4[3];
	wire s1_vg_2a, s1_vg_2b, s1_vg_2c, s1_vg_2d;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT2 #(.INIT(4'h8)) u_s1vg2a (.I0(s1_valid_c), .I1(en_post_exec5[14]), .O(s1_vg_2a));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'h8)) u_s1vg2b (.I0(s1_valid_e), .I1(en_post_exec5[14]), .O(s1_vg_2b));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'h8)) u_s1vg2d (.I0(s1_valid_e), .I1(en_post_exec5[14]), .O(s1_vg_2d));
	(* dont_touch = "true" *) LUT2 #(.INIT(4'h8)) u_s1vg2c (.I0(s1_valid_e), .I1(en_post_exec5[15]), .O(s1_vg_2c));
`else
	assign s1_vg_2a = s1_vg[2];
	assign s1_vg_2b = s1_vg[2];
	assign s1_vg_2d = s1_vg[2];
	assign s1_vg_2c = s1_vg[2];
`endif
	wire s1_v_ce6a = s1_vg_2a && en_post_exec2[0];
	wire s1_v_ce6b = s1_vg_2a && en_post_exec4[4];
	wire s1_v_ce6c = s1_vg_2a && en_post_exec4[5];
	wire s1_v_ce6d = s1_vg_2a && en_post_exec4[6];
	(* dont_touch = "true" *) wire s1_v_ce7a = s1_vg_2b && en_post_exec2[1];
	(* dont_touch = "true" *) wire s1_v_ce7b = s1_vg_2d && en_post_exec4[7];
	wire s1_v_ce7c = s1_vg_2c && en_post_exec4[12];
	wire s1_v_ce7d = s1_vg_2c && en_post_exec4[13];
	wire s1_v_ce8  = s1_vg_2c && en_post_exec2[2];
	wire [NWG/2-1:0] s1_v_ce_brm;
	genvar gbrm;
	generate
		for (gbrm = 0; gbrm < NWG/2; gbrm = gbrm + 1) begin : g_brm_ce
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT2 #(.INIT(4'h8)) u_brm_ce (.I0(s1_vg[3]), .I1(en_post_exec5[gbrm % 8]), .O(s1_v_ce_brm[gbrm]));
`else
			assign s1_v_ce_brm[gbrm] = s1_vg[3] && en_post_exec5[gbrm % 8];
`endif
		end
	endgenerate
	wire s1_is_exec_op_a = s1_is_exec_op && en_post_exec4[14];
	wire s1_is_exec_op_b = s1_is_exec_op && en_post_exec4[15];
	wire s1_is_exec_op_c = s1_is_exec_op && en_post_exec5[8];
	wire s1_br_ball_0, s1_br_ball_1;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_s1bb0 (.I0(s1_br_ball), .O(s1_br_ball_0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_s1bb1 (.I0(s1_br_ball), .O(s1_br_ball_1));
`else
	assign s1_br_ball_0 = s1_br_ball;
	assign s1_br_ball_1 = s1_br_ball;
`endif
	(* dont_touch = "true" *) wire [NPHYS-1:0] s1_bt_brm0 = (s1_br_ball_0 ? ~s1_bt : s1_bt) & {NPHYS{en_post_exec5[9]}};
	(* dont_touch = "true" *) wire [NPHYS-1:0] s1_bt_brm1 = (s1_br_ball_1 ? ~s1_bt : s1_bt) & {NPHYS{en_post_exec5[10]}};

	integer kb_wg, kb_ln;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			en_post_exec0 <= 16'd0;
			en_post_exec1 <= 16'd0;
			en_post_exec2 <= 16'd0;
			en_post_exec3 <= 16'd0;
			en_post_exec4 <= 16'd0;
			en_post_exec5 <= 16'd0;
			s2_valid      <= 1'b0;
			s2_valid_kl   <= 1'b0;
			s2_valid_ex   <= 1'b0;
			s1_valid_wc   <= 1'b0;
			s2_br_mask    <= {(NWARPS*32){1'b0}};
			s2_warp       <= {WARP_W{1'b0}};
			s2_warp_ex_lo_r <= {WARP_W{1'b0}};
			s2_warp_ex_hi_r <= {WARP_W{1'b0}};
			s2_warp_nz_r  <= {WARP_W{1'b0}};
			s2_warp_x_r   <= {WARP_W{1'b0}};
			s2_grp        <= {GRP_W{1'b0}};
			s2_grp_br_r   <= {GRP_W{1'b0}};
			s2_grp_lo_r   <= {GRP_W{1'b0}};
			s2_grp_hi_r   <= {GRP_W{1'b0}};
			s2_wg_1h_br_a <= {NWG{1'b0}};
			s2_wg_1h_br_b <= {NWG{1'b0}};
			s2_wg_1h_br2_a <= {NWG{1'b0}};
			s2_wg_1h_br2_b <= {NWG{1'b0}};
			s2_wg_1h_ex   <= {NWG{1'b0}};
			s2_wg_1h_kl   <= {NWG{1'b0}};
			s2_warp_1h_nz <= {NWARPS{1'b0}};
			s2_wg_exec_en <= {NWARPS{1'b0}};
			s2_op_w_r     <= {(NWARPS*2){1'b0}};
			s2_last       <= 1'b0;
			s2_last_b     <= 1'b0;
			s2_op3        <= 3'd0;
			s2_op         <= 8'd0;
			s2_bt         <= {NPHYS{1'b0}};
			s2_bt_br      <= {NPHYS{1'b0}};
			s2_bt_all     <= {NPHYS{1'b0}};
			s2_bt_kl      <= {NPHYS{1'b0}};
			s2_bt_ex_w    <= {(NWARPS*NPHYS){1'b0}};
			s2_is_br      <= 1'b0;
			s2_is_kill    <= 1'b0;
			s2_is_exec_op <= 1'b0;
			s2_is_save    <= 1'b0;
			s2_is_wc      <= 1'b0;
			s2_br_j       <= 1'b0;
			s2_br_bexnz   <= 1'b0;
			s2_br_bexz    <= 1'b0;
			s2_br_ball    <= 1'b0;
			s2_br_bany    <= 1'b0;
			s2_br_bnone   <= 1'b0;
			s2_wc_v_ce0   <= 1'b0;
			s2_wc_v_ce1   <= 1'b0;
			s2_wc_v_ce2   <= 1'b0;
			s2_wc_op      <= 2'd0;
			s2_rd         <= 7'd0;
			s2_pc_p1_lo   <= 8'd0;
			s2_pc_p1_hi   <= 8'd0;
			s2_pc_tgt_lo  <= 8'd0;
			s2_pc_tgt_hi  <= 8'd0;
		end else begin
			en_post_exec0 <= 16'hFFFF;
			en_post_exec1 <= 16'hFFFF;
			en_post_exec2 <= 16'hFFFF;
			en_post_exec3 <= 16'hFFFF;
			en_post_exec4 <= 16'hFFFF;
			en_post_exec5 <= 16'hFFFF;
			s2_valid      <= s1_valid_b;
			s2_valid_kl   <= s1_valid_b;
			s2_valid_ex   <= s1_valid_b;
			s1_valid_wc   <= s1_valid_b;
			s2_wc_v_ce0   <= s1_valid_b && s1_is_wc;
			s2_wc_v_ce1   <= s1_valid_b && s1_is_wc;
			s2_wc_v_ce2   <= s1_valid_b && s1_is_wc;
			if (s1_v_ce0) begin
				s2_warp       <= s1_warp_b3;
				s2_warp_ex_lo_r <= s1_warp_b3;
				s2_warp_ex_hi_r <= s1_warp_b3;
				s2_warp_nz_r  <= s1_warp_b2;
				s2_warp_x_r   <= s1_warp_b2;
				s2_warp_1h_nz <= s1_warp_1h;
			end
			if (s1_v_ce1) begin
				s2_grp        <= s1_grp;
				s2_grp_br_r   <= s1_grp;
				s2_grp_lo_r   <= s1_grp;
				s2_grp_hi_r   <= s1_grp;
				s2_last       <= s1_last;
				s2_last_b     <= s1_last;
			end
			if (s1_v_ce2) begin
				s2_op3        <= s1_op[2:0];
				s2_op         <= s1_op;
				s2_op_w_r     <= {NWARPS{s1_op[1:0]}};
				s2_rd         <= s1_rd;
			end
			if (s1_v_ce3a) begin
				s2_bt         <= s1_bt;
				s2_bt_br      <= s1_bt;
			end
			if (s1_v_ce3b) begin
				s2_bt_all     <= s1_bt;
				s2_bt_kl      <= s1_bt;
			end
			if (s1_v_ce4a)
				s2_bt_ex_w[0 +: (NWARPS*NPHYS)/2] <= {(NWARPS/2){s1_bt}};
			if (s1_v_ce4b)
				s2_bt_ex_w[(NWARPS*NPHYS)/2 +: (NWARPS*NPHYS)/2] <= {(NWARPS/2){s1_bt}};
			if (s1_v_ce4c) begin
				s2_is_br      <= s1_is_br;
				s2_is_kill    <= s1_is_kill;
				s2_is_exec_op <= s1_is_exec_op;
				s2_is_save    <= s1_is_save;
				s2_is_wc      <= s1_is_wc;
				s2_wc_op      <= s1_wc_op;
			end
			if (s1_v_ce5a) begin
				s2_pc_p1_lo   <= s1_pc_p1[7:0];
				s2_pc_tgt_lo  <= s1_pc_tgt[7:0];
			end
			if (s1_v_ce5b) begin
				s2_pc_p1_hi   <= s1_pc_p1[15:8];
				s2_pc_tgt_hi  <= s1_pc_tgt[15:8];
			end
			if (s1_v_ce6a)
				s2_wg_1h_br_a  <= s1_wg_1h;
			if (s1_v_ce6b)
				s2_wg_1h_br_b  <= s1_wg_1h;
			if (s1_v_ce6c)
				s2_wg_1h_br2_a <= s1_wg_1h;
			if (s1_v_ce6d)
				s2_wg_1h_br2_b <= s1_wg_1h;
			for (kb_wg = 0; kb_wg < NWG; kb_wg = kb_wg + 1) begin
				if (s1_v_ce_brm[kb_wg / 2]) begin
					for (kb_ln = 0; kb_ln < NPHYS; kb_ln = kb_ln + 1)
						s2_br_mask[kb_wg*NPHYS + kb_ln] <= s1_wg_1h[kb_wg] && ((kb_wg < NWG / 2) ? s1_bt_brm0[kb_ln] : s1_bt_brm1[kb_ln]);
				end
			end
			if (s1_v_ce7a)
				s2_wg_1h_ex[NWG/2-1:0]   <= s1_is_exec_op_a ? s1_wg_1h[NWG/2-1:0]   : {(NWG/2){1'b0}};
			if (s1_v_ce7d)
				s2_wg_1h_ex[NWG-1:NWG/2] <= s1_is_exec_op_b ? s1_wg_1h[NWG-1:NWG/2] : {(NWG - NWG/2){1'b0}};
			if (s1_v_ce7c)
				s2_wg_exec_en <= {NWARPS{s1_is_exec_op_c}};
			if (s1_v_ce7b)
				s2_wg_1h_kl   <= s1_is_kill    ? s1_wg_1h : {NWG{1'b0}};
			if (s1_v_ce8) begin
				s2_br_j       <= s1_br_j;
				s2_br_bexnz   <= s1_br_bexnz;
				s2_br_bexz    <= s1_br_bexz;
				s2_br_ball    <= s1_br_ball;
				s2_br_bany    <= s1_br_bany;
				s2_br_bnone   <= s1_br_bnone;
			end
		end
	end

	/* Stage 3 combinational: EXEC/KILLED mask read, branch decision, mask write data */
	wire [WARP_W-1:0] s2_warp_ex_lo, s2_warp_ex_hi;
	wire [GRP_W-1:0]  s2_grp_ex;
`ifdef SYNTH_KINTEX7
	genvar gxw;
	generate
		for (gxw = 0; gxw < WARP_W; gxw = gxw + 1) begin : g_buf_xww
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_xww_lo (.I0(s2_warp[gxw]), .O(s2_warp_ex_lo[gxw]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_xww_hi (.I0(s2_warp[gxw]), .O(s2_warp_ex_hi[gxw]));
		end
		for (gxw = 0; gxw < GRP_W; gxw = gxw + 1) begin : g_buf_xgw
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_xgw (.I0(s2_grp[gxw]), .O(s2_grp_ex[gxw]));
		end
	endgenerate
	(* max_fanout = 12 *) wire [31:0] wexec = {
		exec_r[{s2_warp_ex_hi, 5'd16} +: 16],
		exec_r[{s2_warp_ex_lo, 5'd0}  +: 16]
	};
`else
	assign s2_warp_ex_lo = s2_warp_ex_lo_r;
	assign s2_warp_ex_hi = s2_warp_ex_hi_r;
	assign s2_grp_ex     = s2_grp_br_r;
`endif
	(* keep = "true" *) wire [NWARPS-1:0] exec_nz_w;
	genvar gnz;
	generate
		for (gnz = 0; gnz < NWARPS; gnz = gnz + 1) begin : g_exec_nz
			wire nz_lo = |exec_r[gnz*32 +: 16];
			wire nz_hi = |exec_r[gnz*32 + 16 +: 16];
			assign exec_nz_w[gnz] = nz_lo | nz_hi;
		end
	endgenerate
`ifdef SYNTH_KINTEX7
	wire wexec_nz = exec_nz_w[s2_warp_nz_r];
	(* max_fanout = 12 *) reg [NPHYS-1:0] wexec_g, wexec_g_lo, wexec_g_hi;
	integer gi;
	always @(*) begin
		wexec_g    = {NPHYS{1'b0}};
		wexec_g_lo = {NPHYS{1'b0}};
		wexec_g_hi = {NPHYS{1'b0}};
		for (gi = 0; gi < 32/NPHYS; gi = gi + 1) begin
			if (s2_grp_ex == gi[GRP_W-1:0])
				wexec_g = wexec[gi*NPHYS +: NPHYS];
			if (s2_grp_lo_r == gi[GRP_W-1:0])
				wexec_g_lo = wexec[gi*NPHYS +: NPHYS];
			if (s2_grp_hi_r == gi[GRP_W-1:0])
				wexec_g_hi = wexec[gi*NPHYS +: NPHYS];
		end
	end
	wire [NPHYS-1:0] em = wexec_g;
	wire [NPHYS-1:0] bt = s2_bt;
	(* max_fanout = 12 *) reg acc_any, acc_all;
	wire any_now = acc_any || |(bt & em);
	wire all_now = acc_all && &(bt | ~em);
	wire br_static_take = (s2_op == ATG_EXEC_J) ||
	                      (s2_op == ATG_EXEC_BEXNZ && wexec_nz) ||
	                      (s2_op == ATG_EXEC_BEXZ && !wexec_nz);
	wire wc_take_now = s2_is_br && (br_static_take ||
	                   (s2_op3 == ATG_EXEC_BALL[2:0] && all_now) ||
	                   (s2_op3 == ATG_EXEC_BANY[2:0] && any_now) ||
	                   (s2_op3 == ATG_EXEC_BNONE[2:0] && !any_now));
	reg [DW-1:0] save_d;
	integer l;
	always @(*)
		for (l = 0; l < NPHYS; l = l + 1)
			save_d[l*32 +: 32] = {{16{wexec_g_hi[l]}}, {16{wexec_g_lo[l]}}};
	wire [15:0] s2_pc_tgt = {s2_pc_tgt_hi, s2_pc_tgt_lo};
	wire [15:0] s2_pc_p1  = {s2_pc_p1_hi,  s2_pc_p1_lo};
	wire wc_take_lo = wc_take_now;
	wire wc_take_hi = wc_take_now;
`else
	wire wexec_nz = |(s2_warp_1h_nz & exec_nz_w);
	(* keep = "true" *) wire [NPHYS-1:0] wexec_g_lo, wexec_g_hi;
	genvar gwg, gbl;
	generate
		for (gbl = 0; gbl < NPHYS; gbl = gbl + 1) begin : g_br_lane
			wire [NWG-1:0] sv_lo_bits, sv_hi_bits;
			wire [NWG-1:0] wg_sv_s = (gbl < NPHYS / 2) ? s2_wg_1h_br2_a : s2_wg_1h_br2_b;
			for (gwg = 0; gwg < NWG; gwg = gwg + 1) begin : g_br_wg
				assign sv_lo_bits[gwg] = wg_sv_s[gwg] && exec_r[gwg*NPHYS + gbl];
				assign sv_hi_bits[gwg] = wg_sv_s[gwg] && exec_r[gwg*NPHYS + gbl];
			end
			assign wexec_g_lo[gbl] = |sv_lo_bits;
			assign wexec_g_hi[gbl] = |sv_hi_bits;
		end
	endgenerate
	(* max_fanout = 12 *) reg acc_any, acc_all;
	(* keep = "true" *) wire [NWARPS*32-1:0] br_hits = s2_br_mask & exec_r;
	wire [3:0] br_hits_q;
	genvar gbq;
	generate
		for (gbq = 0; gbq < 4; gbq = gbq + 1) begin : g_br_q
			localparam integer QB = gbq * ((NWARPS * 32) / 4);
			localparam integer QW = (gbq == 3) ? (NWARPS * 32 - QB) : ((NWARPS * 32) / 4);
			assign br_hits_q[gbq] = |br_hits[QB +: QW];
		end
	endgenerate
	wire lane_trig = |br_hits_q;
	wire any_now = acc_any || (s2_br_ball ? 1'b0 : lane_trig);
	wire all_now = acc_all && !lane_trig;
	wire br_static_take = s2_br_j || (s2_br_bexnz && wexec_nz) || (s2_br_bexz && !wexec_nz);
	wire tk_force = br_static_take || (s2_br_bany && acc_any);
	wire tk_if_trig = s2_br_bany;
	wire tk_if_ntrig = (s2_br_ball && acc_all) || (s2_br_bnone && !acc_any);
	wire wc_take_now = tk_force || (lane_trig ? tk_if_trig : tk_if_ntrig);
	wire wc_take_lo0 = wc_take_now && en_post_exec4[8];
	wire wc_take_lo1 = wc_take_now && en_post_exec4[9];
	wire wc_take_hi0 = wc_take_now && en_post_exec4[10];
	wire wc_take_hi1 = wc_take_now && en_post_exec4[11];
	reg [DW-1:0] save_d;
	integer l;
	always @(*)
		for (l = 0; l < NPHYS; l = l + 1)
			save_d[l*32 +: 32] = {{16{wexec_g_hi[l]}}, {16{wexec_g_lo[l]}}};
`endif
	wire s_in = s2_valid && s2_is_save;

	(* max_fanout = 12 *) reg [LAT_REM-1:0] pipe_v;
	(* shreg_extract = "no", keep = "true" *) reg [7:0] pipe_v_rep;
	(* shreg_extract = "no", max_fanout = 12 *) reg [EW-2:0] pipe_d [0:LAT_REM-1];
	(* max_fanout = 12 *) reg wc_v;
	(* max_fanout = 12 *) reg [WARP_W-1:0] wc_w;
	(* max_fanout = 12 *) reg [1:0] wc_o;
	reg [15:0] wc_pc_r;

`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) wire wc_ce_ctrl = s2_valid && s2_is_wc;
	wire wc_ce_pclo = wc_ce_ctrl;
	wire wc_ce_pchi = wc_ce_ctrl;
`else
	wire wc_ce_ctrl = s2_wc_v_ce0 && en_post_exec2[8];
	wire wc_ce_pclo = s2_wc_v_ce1 && en_post_exec2[9];
	wire wc_ce_pchi = s2_wc_v_ce2 && en_post_exec2[10];
`endif
	integer k;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			wc_v <= 1'b0;
			wc_w <= {WARP_W{1'b0}};
			wc_o <= 2'd0;
			wc_pc_r <= 16'd0;
			for (k = 0; k < LAT_REM; k = k + 1)
				pipe_v[k] <= 1'b0;
			pipe_v_rep <= 8'd0;
		end else begin
			wc_v <= s2_wc_v_ce0;
			if (wc_ce_ctrl) begin
				wc_w <= s2_warp;
				wc_o <= s2_wc_op;
			end
			if (wc_ce_pclo) begin
`ifdef SYNTH_KINTEX7
				wc_pc_r[7:0]  <= wc_take_lo ? s2_pc_tgt_lo : s2_pc_p1_lo;
`else
				wc_pc_r[3:0]  <= wc_take_lo0 ? s2_pc_tgt_lo[3:0] : s2_pc_p1_lo[3:0];
				wc_pc_r[7:4]  <= wc_take_lo1 ? s2_pc_tgt_lo[7:4] : s2_pc_p1_lo[7:4];
`endif
			end
			if (wc_ce_pchi) begin
`ifdef SYNTH_KINTEX7
				wc_pc_r[15:8] <= wc_take_hi ? s2_pc_tgt_hi : s2_pc_p1_hi;
`else
				wc_pc_r[11:8]  <= wc_take_hi0 ? s2_pc_tgt_hi[3:0] : s2_pc_p1_hi[3:0];
				wc_pc_r[15:12] <= wc_take_hi1 ? s2_pc_tgt_hi[7:4] : s2_pc_p1_hi[7:4];
`endif
			end
			pipe_v[0] <= s_in;
			for (k = 1; k < LAT_REM; k = k + 1)
				pipe_v[k] <= pipe_v[k-1];
			pipe_v_rep <= (LAT_REM > 1) ? {8{pipe_v[LAT_REM-2]}} : {8{s_in}};
		end
	end

	integer kd;
	always @(posedge clk) begin
		pipe_d[0] <= {s2_warp, s2_grp, s2_rd, {NPHYS{1'b1}}, save_d};
		for (kd = 1; kd < LAT_REM; kd = kd + 1)
			pipe_d[kd] <= pipe_d[kd-1];
	end

	wire [1:0] op_w [0:NWARPS-1];
	wire [WARP_W-1:0] x_warp_w [0:NWARPS-1];
	wire exec_op_match_w [0:NWARPS-1];
	wire [WARP_W-1:0] q_warp_ex_lo, q_warp_ex_hi, q_warp_kl_lo, q_warp_kl_hi;
	genvar gwb, gbb;
	generate
	for (gwb = 0; gwb < NWARPS; gwb = gwb + 1) begin : g_buf_w
		for (gbb = 0; gbb < 2; gbb = gbb + 1) begin : g_buf_op
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_op (.I0(s2_op[gbb]), .O(op_w[gwb][gbb]));
`else
			assign op_w[gwb][gbb] = s2_op[gbb] && en_post_exec0[gwb];
`endif
		end
		for (gbb = 0; gbb < WARP_W; gbb = gbb + 1) begin : g_buf_xw
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_xw (.I0(s2_warp[gbb]), .O(x_warp_w[gwb][gbb]));
`else
			assign x_warp_w[gwb][gbb] = s2_warp_x_r[gbb] && en_post_exec0[gwb];
`endif
		end
`ifdef SYNTH_KINTEX7
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_eom (.I0(s2_is_exec_op), .O(exec_op_match_w[gwb]));
`else
		assign exec_op_match_w[gwb] = s2_is_exec_op && en_post_exec0[gwb];
`endif
	end
	for (gbb = 0; gbb < WARP_W; gbb = gbb + 1) begin : g_buf_qw
`ifdef SYNTH_KINTEX7
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_qwe_l (.I0(q_warp[gbb]), .O(q_warp_ex_lo[gbb]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_qwe_h (.I0(q_warp[gbb]), .O(q_warp_ex_hi[gbb]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_qwk_l (.I0(q_warp[gbb]), .O(q_warp_kl_lo[gbb]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_b_qwk_h (.I0(q_warp[gbb]), .O(q_warp_kl_hi[gbb]));
`else
		assign q_warp_ex_lo[gbb] = q_warp[gbb] && en_post_exec1[12];
		assign q_warp_ex_hi[gbb] = q_warp[gbb] && en_post_exec1[13];
		assign q_warp_kl_lo[gbb] = q_warp[gbb] && en_post_exec1[14];
		assign q_warp_kl_hi[gbb] = q_warp[gbb] && en_post_exec1[15];
`endif
	end
	endgenerate

	genvar gw, gg;
	generate
		for (gw = 0; gw < NWARPS; gw = gw + 1) begin : g_warp_state
`ifdef SYNTH_KINTEX7
			wire w_match = s2_valid && (x_warp_w[gw] == gw[WARP_W-1:0]);
			wire exec_op_match = exec_op_match_w[gw];
			wire [1:0] op_gw = op_w[gw];
			wire [NPHYS-1:0] bt_kl_w = s2_bt_kl;
			wire [NPHYS-1:0] bt_ex_w = s2_bt_ex_w[gw*NPHYS +: NPHYS];
`else
			wire [1:0] op_gw = s2_op_w_r[gw*2 +: 2];
			wire [NPHYS-1:0] bt_kl_w = s2_bt_kl;
			wire [NPHYS-1:0] bt_ex_w = s2_bt_ex_w[gw*NPHYS +: NPHYS];
			wire init_vg = init_valid && en_post_exec2[(12 + gw) & 15];
			wire [WARP_W-1:0] init_wg = init_warp & {WARP_W{en_post_exec3[gw]}};
`endif

			wire [WARP_W-1:0] init_warp_w;
			wire init_valid_w;
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_iniv (.I0(init_valid), .O(init_valid_w));
			for (gbb = 0; gbb < WARP_W; gbb = gbb + 1) begin : g_iniw
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_iniw (.I0(init_warp[gbb]), .O(init_warp_w[gbb]));
			end
`endif
			for (gg = 0; gg < 32/NPHYS; gg = gg + 1) begin : g_grp_state
`ifdef SYNTH_KINTEX7
				(* dont_touch = "true" *) wire w_init_kl = init_valid_w && (init_warp_w == gw[WARP_W-1:0]);
				(* dont_touch = "true" *) wire w_init_ex = init_valid_w && (init_warp_w == gw[WARP_W-1:0]);
				wire g_match = w_match && (s2_grp == gg[GRP_W-1:0]);
				wire kill_ce = w_init_kl || (g_match && s2_is_kill);
				wire exec_ce = w_init_ex || (g_match && exec_op_match);
`else
				localparam integer WG_I = gw * (32 / NPHYS) + gg;
				wire w_init_kl = init_vg && (init_wg == gw[WARP_W-1:0]) && en_post_exec3[4 + gg];
				wire w_init_ex = init_vg && (init_wg == gw[WARP_W-1:0]) && en_post_exec3[8 + gg];
				wire kill_ce = w_init_kl || (s2_valid_kl && s2_wg_1h_kl[WG_I]);
				wire exec_ce = w_init_ex || (s2_valid_ex && s2_wg_1h_ex[WG_I]);
				wire op_gw_b1 = op_gw[1] && en_post_exec0[gg];
				wire op_gw_b0 = op_gw[0] && en_post_exec0[4 + gg];
				wire [1:0] op_g = {op_gw_b1, op_gw_b0};
`endif
				(* max_fanout = 12 *) reg [NPHYS-1:0] exec_sl_r, kill_sl_r;
				wire [NPHYS-1:0] cur_exec = exec_sl_r;
				wire [NPHYS-1:0] cur_kill = kill_sl_r;
				wire [NPHYS-1:0] kill_d = w_init_kl ? {NPHYS{1'b0}} : (cur_kill | (bt_kl_w & cur_exec));

				always @(posedge clk or posedge rst_p) begin
					if (rst_p)
						kill_sl_r <= {NPHYS{1'b0}};
					else if (kill_ce)
						kill_sl_r <= kill_d;
				end

				wire [1:0] op_gw_g;
`ifdef SYNTH_KINTEX7
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_opg0 (.I0(op_gw[0]), .O(op_gw_g[0]));
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_opg1 (.I0(op_gw[1]), .O(op_gw_g[1]));
`else
				assign op_gw_g = op_gw;
`endif
				reg [NPHYS-1:0] exec_d;
				always @(*) begin
					if (w_init_ex)
						exec_d = init_mask[gg*NPHYS +: NPHYS];
`ifdef SYNTH_KINTEX7
					else case (op_gw_g)
`else
					else case (op_g)
`endif
						ATG_EXEC_SET[1:0]: exec_d = bt_ex_w;
						ATG_EXEC_AND[1:0]: exec_d = cur_exec & bt_ex_w;
						default:           exec_d = cur_exec | bt_ex_w;
					endcase
				end

				always @(posedge clk or posedge rst_p) begin
					if (rst_p)
						exec_sl_r <= {NPHYS{1'b0}};
					else if (exec_ce)
						exec_sl_r <= exec_d;
				end
				assign exec_r[gw*32 + gg*NPHYS +: NPHYS] = exec_sl_r;
				assign kill_r[gw*32 + gg*NPHYS +: NPHYS] = kill_sl_r;
			end
		end
	endgenerate

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			acc_any <= 1'b0;
			acc_all <= 1'b1;
		end else if (s2_valid) begin
			acc_any <= s2_last_b ? 1'b0 : any_now;
			acc_all <= s2_last_b ? 1'b1 : all_now;
		end
	end

	assign wc_valid = wc_v;
	assign wc_warp = wc_w;
	assign wc_op = wc_o;
	assign wc_pc = wc_pc_r;
	wire [31:0] q_exec_w, q_kill_w;
	genvar gqs, gqw_s;
	generate
		for (gqs = 0; gqs < 8; gqs = gqs + 1) begin : g_q_slice
			wire [WARP_W-1:0] qws_ex = ((gqs < 4) ? q_warp_ex_lo : q_warp_ex_hi) & {WARP_W{en_post_exec1[gqs]}};
			wire [WARP_W-1:0] qws_kl = ((gqs < 4) ? q_warp_kl_lo : q_warp_kl_hi) & {WARP_W{en_post_exec1[gqs]}};
			reg [3:0] ex_nib, kl_nib;
			integer qwi;
			always @(*) begin
				ex_nib = exec_r[gqs*4 +: 4];
				kl_nib = kill_r[gqs*4 +: 4];
				for (qwi = 1; qwi < NWARPS; qwi = qwi + 1) begin
					if (qws_ex == qwi[WARP_W-1:0])
						ex_nib = exec_r[qwi*32 + gqs*4 +: 4];
					if (qws_kl == qwi[WARP_W-1:0])
						kl_nib = kill_r[qwi*32 + gqs*4 +: 4];
				end
			end
			assign q_exec_w[gqs*4 +: 4] = ex_nib;
			assign q_kill_w[gqs*4 +: 4] = kl_nib;
		end
	endgenerate
	assign q_exec   = q_exec_w;
	assign q_killed = q_kill_w;

	wire [EW-2:0] o = pipe_d[LAT_REM-1];
	assign s_valid = pipe_v[LAT_REM-1];
	assign s_valid_rep = pipe_v_rep;
	assign s_warp = o[EW-2 -: WARP_W];
	assign s_grp = o[EW-2-WARP_W -: GRP_W];
	assign s_rd = o[EW-2-WARP_W-GRP_W -: 7];
	assign s_lanes = o[DW +: NPHYS];
	assign s_data = o[DW-1:0];

	wire unused_ok = &{1'b0, x_sbe, x_b, x_c, x_mask, x_info, x_uop,
		s1_imm[31:16], pc_co_unused};
endmodule

`default_nettype wire
