/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_l2: 256 KiB 16-way set-associative write-back / write-allocate Last
 * Level Cache (LLC) for the memory controller (atg_mc).
 *
 * Sits on the root AMB request path between atg_mc_prot (grant) and
 * am_axi_master.
 *
 * Cache geometry (default 64-byte line):
 *   Capacity: 256 KiB
 *   Line size: LINE_BYTES = 64 bytes (LINE_BITS = 512)
 *   Total lines: 4096
 *   Associativity: 16 ways
 *   Sets: 256 sets (SET_W = 8)
 *   Tag width: TAG_W = LA_W - SET_W
 *
 * Storage:
 *   Data: 16 ways of synchronous dual-port Block RAM (RAMB36E1 inferable).
 *   Tag: 16 ways of tag + valid + dirty bits.
 *   Replacement: 15-bit Tree-PLRU per set.
 *
 * Policies:
 *   Hit: Read in 1-2 cycles; Write updates cache and marks dirty.
 *   Miss: Write-allocate; evicts dirty victim line to AXI master before refill.
 *   Bypass / NC: Passes directly to AXI master without allocating.
 *   DC Priority: Requests with s_req_high or ROOT_CLIENT get prioritized access.
 *   Invalidate / Clean: Line, range, or full cache flush with set-parallel scanning.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_l2 #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 64,
	parameter LINE_SHIFT = 6,
	parameter UW = 21,
	parameter LA_W = ADDR_W - LINE_SHIFT,
	parameter LINE_BITS = LINE_BYTES * 8,
	parameter WAYS = 16,
	parameter SET_W = 8,
	parameter NSETS = 1 << SET_W,
	parameter TAG_W = LA_W - SET_W
) (
	input wire clk,
	input wire rst_n,
	input wire flush,
	input wire quiesce,

	/* Upstream request (from atg_mc_prot grant) */
	input wire s_req_valid,
	output wire s_req_ready,
	input wire s_req_write,
	input wire [LA_W-1:0] s_req_line,
	input wire [LINE_BYTES-1:0] s_req_be,
	input wire [LINE_BITS-1:0] s_req_wdata,
	input wire [UW-1:0] s_req_user,
	input wire s_req_id,
	input wire s_req_nc,
	input wire s_req_high,

	/* Upstream response (to atg_mc response router) */
	output reg s_rsp_valid,
	output reg s_rsp_write,
	output reg [UW-1:0] s_rsp_user,
	output reg [LINE_BITS-1:0] s_rsp_rdata,
	output reg s_rsp_error,

	/* Downstream AXI master request (to am_axi_master) */
	output reg m_req_valid,
	input wire m_req_ready,
	output reg m_req_write,
	output reg [LA_W-1:0] m_req_line,
	output reg [LINE_BYTES-1:0] m_req_be,
	output reg [LINE_BITS-1:0] m_req_wdata,
	output reg [UW-1:0] m_req_user,
	output reg m_req_id,
	output reg [7:0] m_req_key,

	/* Downstream AXI master response (from am_axi_master) */
	input wire m_rsp_valid,
	input wire m_rsp_write,
	input wire [UW-1:0] m_rsp_user,
	input wire [LINE_BITS-1:0] m_rsp_rdata,
	input wire m_rsp_error,

	/* Range Invalidate / Clean control */
	input wire ctrl_inv_valid,
	input wire ctrl_inv_clean,
	input wire ctrl_inv_range,
	input wire [LA_W-1:0] ctrl_inv_base,
	input wire [LA_W-1:0] ctrl_inv_limit,
	output reg ctrl_inv_done,

	/* Diagnostics and status */
	output wire idle,
	output wire [3:0] fsm
);

	localparam [SET_W-1:0] MAX_SET = {SET_W{1'b1}};

	/* FSM states */
	localparam S_IDLE         = 4'd0;
	localparam S_LOOKUP       = 4'd1;
	localparam S_EVICT_REQ    = 4'd2;
	localparam S_EVICT_WAIT   = 4'd3;
	localparam S_REFILL_REQ   = 4'd4;
	localparam S_REFILL_WAIT  = 4'd5;
	localparam S_BYPASS_REQ   = 4'd6;
	localparam S_BYPASS_WAIT  = 4'd7;
	localparam S_FLUSH_STEP   = 4'd8;
	localparam S_FLUSH_EVICT  = 4'd9;
	localparam S_FLUSH_WAIT   = 4'd10;
	localparam S_FLUSH_READ   = 4'd11;
	localparam S_READ_WAIT    = 4'd12;
	localparam S_FLUSH_RWAIT  = 4'd13;
	localparam S_WRITE_COMMIT = 4'd14;
	localparam S_BYPASS_RET   = 4'd15;

`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) wire l2_rst_high;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h1)) u_l2_rst (.I0(rst_n), .O(l2_rst_high));
`else
	wire l2_rst_high = !rst_n;
`endif

	(* keep = "true", dont_touch = "true", fsm_encoding = "none" *) reg [3:0] state, state_b, state_c, state_d, state_e, state_f, state_g;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_h, state_i, state_j, state_k, state_m, state_n, state_o, state_p, state_q, state_r, state_s;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_t;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_t2;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_t3;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_u;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_u2;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_u3;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_u4;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_u5;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_u6;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_u7;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_v;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_v2;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_v3;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_w;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_w2;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_w3;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_x;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_x2;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_x3;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y2;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y3;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y4;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y5;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y6;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y7;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y8;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_z;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_z2;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_t_2;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_t3_2;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_t3_st;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_t3_st2;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_u3_2;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_u3_3;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_u4_2, state_u4_3, state_u4_4, state_u4_5;
	wire [3:0] st_flb_s;
`ifdef SYNTH_KINTEX7
	genvar gi_flbs;
	generate
		for (gi_flbs = 0; gi_flbs < 4; gi_flbs = gi_flbs + 1) begin : g_flb_s
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_flbs (.I0(state_u4_5[gi_flbs]), .O(st_flb_s[gi_flbs]));
		end
	endgenerate
`else
	assign st_flb_s = state_u4_5;
`endif

	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_v3_2;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y3_2;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y5_2;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_z2_2;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_t_st;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_z2_3;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_z2_4;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y9;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y10;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y11;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y12;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y13;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y14;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y15;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y16;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y17;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y18;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y19;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y20;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y21;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y22;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y23;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y24;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y25;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y26;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y27;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y28;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y29;
	(* keep = "true", dont_touch = "true", fsm_encoding = "none", equivalent_register_removal = "no" *) reg [3:0] state_y30;
	reg [3:0] saved_state;
	(* keep = "true", dont_touch = "true" *) reg [3:0] wait_phase, wait_phase_b, wait_phase_c, wait_phase_d, wait_phase_e, wait_phase_f, wait_phase_g, wait_phase_h, wait_phase_i, wait_phase_j, wait_phase_k, wait_phase_l, wait_phase_m, wait_phase_n, wait_phase_o, wait_phase_p, wait_phase_q, wait_phase_r, wait_phase_s, wait_phase_t, wait_phase_u, wait_phase_v, wait_phase_w, wait_phase_x, wait_phase_y, wait_phase_z, wait_phase_aa, wait_phase_ab, wait_phase_ac, wait_phase_ad, wait_phase_ae, wait_phase_af, wait_phase_ag, wait_phase_ah, wait_phase_ai, wait_phase_aj, wait_phase_ak, wait_phase_al, wait_phase_am, wait_phase_an, wait_phase_ao, wait_phase_ap, wait_phase_aq, wait_phase_ar, wait_phase_as, wait_phase_at, wait_phase_au, wait_phase_av, wait_phase_aw, wait_phase_ax, wait_phase_ay, wait_phase_az, wait_phase_nxt_r0, wait_phase_nxt_r1, wait_phase_nxt_r2, wait_phase_nxt_r3, wait_phase_nxt_r4, wait_phase_nxt_r5, wait_phase_nxt_r6, wait_phase_nxt_r7, wait_phase_nxt_r8, wait_phase_nxt_r9, wait_phase_nxt_r10, wait_phase_nxt_r11, wait_phase_nxt_r12, wait_phase_nxt_r13, wait_phase_nxt_r14, wait_phase_nxt_r15, wait_phase_nxt_r16, wait_phase_nxt_r17, wait_phase_nxt_r18, wait_phase_nxt_r19, wait_phase_nxt_r20, wait_phase_nxt_r21, wait_phase_nxt_r22, wait_phase_nxt_r23, wait_phase_nxt_r24, wait_phase_nxt_r25, wait_phase_nxt_r26, wait_phase_nxt_r27, wait_phase_nxt_r28, wait_phase_nxt_r29, wait_phase_nxt_r30, wait_phase_nxt_r31, wait_phase_nxt_r32, wait_phase_nxt_r33, wait_phase_nxt_r34, wait_phase_nxt_r35, wait_phase_nxt_r36, wait_phase_nxt_r37, wait_phase_nxt_r38;
	assign fsm = state;
	wire [3:0] wp_st_b_0;
	wire [3:0] wp_st_b_1;
	wire [3:0] wp_st_b_2;
	wire [3:0] wp_st_b_3;
	wire [3:0] wp_st_b_4;
	wire [3:0] wp_st_b_5;
	wire [3:0] wp_st_b_6;
	wire [3:0] wp_st_b_7;
	wire [3:0] wp_st_b_8;
	wire [3:0] wp_st_b_9;
	wire [3:0] wp_st_b_10;
	wire [3:0] wp_st_b_11;
	wire [3:0] wp_st_b_12;
	wire [3:0] wp_st_b_13;
	wire [3:0] wp_st_b_14;
	wire [3:0] wp_st_b_15;
	wire [3:0] wp_st_b_16;
	wire [3:0] wp_st_b_17;
	wire [3:0] wp_st_b_18;
	wire [3:0] wp_st_b_19;
	wire [3:0] wp_st_b_20;
	wire [3:0] wp_st_b_21;
	wire [3:0] wp_st_b_22;
	wire [3:0] wp_st_b_23;
	wire [3:0] wp_st_b_24;
	wire [3:0] wp_st_b_25;
	wire [3:0] wp_st_b_26;
	wire [3:0] wp_st_b_27;
	wire [3:0] wp_st_b_28;
	wire [3:0] wp_st_b_29;
	wire [3:0] wp_st_b_30;
	wire [3:0] wp_st_b_31;
	wire [3:0] wp_st_b_32;
	wire [3:0] wp_st_b_33;
	wire [3:0] wp_st_b_34;
	wire [3:0] wp_st_b_35;
	wire [3:0] wp_st_b_36;
	wire [3:0] wp_st_b_37;
	wire [3:0] wp_st_b_38;
	wire [3:0] wp_st_b_39;
	wire [3:0] wp_st_b_40;
	wire [3:0] wp_st_b_41;
	wire [3:0] wp_st_b_42;
	wire [3:0] wp_st_b_43;
	wire [3:0] wp_st_b_44;
	wire [3:0] wp_st_b_45;
	wire [3:0] wp_st_b_46;
	wire [3:0] wp_st_b_47;
	wire [3:0] wp_st_b_48;
	wire [3:0] wp_st_b_49;
	wire [3:0] wp_st_b_50;
	wire [3:0] wp_st_b_51;
	wire [3:0] wp_st_b_52;
	wire [3:0] wp_st_b_53;
	wire [3:0] wp_st_b_54;
	wire [3:0] wp_st_b_55;
	wire [3:0] wp_st_b_56;
	wire [3:0] wp_st_b_57;
	wire [3:0] wp_st_b_58;
	wire [3:0] wp_st_b_59;
	wire [3:0] wp_st_b_60;
	wire [3:0] wp_st_b_61;
	wire [3:0] wp_st_b_62;
	wire [3:0] wp_st_b_63;
	wire [3:0] wp_st_b_64;
	wire [3:0] wp_st_b_65;
	wire [3:0] wp_st_b_66;
	wire [3:0] wp_st_b_67;
	wire [3:0] wp_st_b_68;
	wire [3:0] wp_st_b_69;
	wire [3:0] wp_st_b_70;
	wire [3:0] wp_st_b_71;
	wire [3:0] wp_st_b_72;
	wire [3:0] wp_st_b_73;
	wire [3:0] wp_st_b_74;
	wire [3:0] wp_st_b_75;
	wire [3:0] wp_st_b_76;
	wire [3:0] wp_st_b_77;
	wire [3:0] wp_st_b_78;
	wire [3:0] wp_st_b_79;
	wire [3:0] wp_st_b_80;
	wire [3:0] wp_st_b_81;
	wire [3:0] wp_st_b_82;
	wire [3:0] wp_st_b_83;
	wire [3:0] wp_st_b_84;
	wire [3:0] wp_st_b_85;
	wire [3:0] wp_st_b_86;
	wire [3:0] wp_st_b_87;
	wire [3:0] wp_st_b_88;
	wire [3:0] wp_st_b_89;
	wire [3:0] wp_st_b_90;
	wire [3:0] wp_st_b_91;
	wire [3:0] wp_st_b_92;
	wire [3:0] wp_st_b_93;
	wire [3:0] wp_st_b_94;
`ifdef SYNTH_KINTEX7
	genvar gi_wpb;
	generate
		for (gi_wpb = 0; gi_wpb < 4; gi_wpb = gi_wpb + 1) begin : g_wp_st_b
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_0 (.I0(state_t3_st2[gi_wpb]), .O(wp_st_b_0[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_1 (.I0(state_v3_2[gi_wpb]), .O(wp_st_b_1[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_2 (.I0(state_w2[gi_wpb]), .O(wp_st_b_2[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_3 (.I0(state_w3[gi_wpb]), .O(wp_st_b_3[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_4 (.I0(state_x[gi_wpb]), .O(wp_st_b_4[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_5 (.I0(state_x3[gi_wpb]), .O(wp_st_b_5[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_6 (.I0(state_y3_2[gi_wpb]), .O(wp_st_b_6[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_7 (.I0(state_y6[gi_wpb]), .O(wp_st_b_7[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_8 (.I0(state_y4[gi_wpb]), .O(wp_st_b_8[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_9 (.I0(state_y7[gi_wpb]), .O(wp_st_b_9[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_10 (.I0(state_y5_2[gi_wpb]), .O(wp_st_b_10[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_11 (.I0(state_y8[gi_wpb]), .O(wp_st_b_11[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_12 (.I0(state_n[gi_wpb]), .O(wp_st_b_12[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_13 (.I0(state_y9[gi_wpb]), .O(wp_st_b_13[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_14 (.I0(state_y13[gi_wpb]), .O(wp_st_b_14[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_15 (.I0(state_y10[gi_wpb]), .O(wp_st_b_15[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_16 (.I0(state_y14[gi_wpb]), .O(wp_st_b_16[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_17 (.I0(state_y11[gi_wpb]), .O(wp_st_b_17[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_18 (.I0(state_y15[gi_wpb]), .O(wp_st_b_18[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_19 (.I0(state_p[gi_wpb]), .O(wp_st_b_19[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_20 (.I0(state_o[gi_wpb]), .O(wp_st_b_20[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_21 (.I0(state_q[gi_wpb]), .O(wp_st_b_21[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_22 (.I0(state_r[gi_wpb]), .O(wp_st_b_22[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_23 (.I0(state_s[gi_wpb]), .O(wp_st_b_23[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_24 (.I0(state_y17[gi_wpb]), .O(wp_st_b_24[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_25 (.I0(state_y18[gi_wpb]), .O(wp_st_b_25[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_26 (.I0(state_y19[gi_wpb]), .O(wp_st_b_26[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_27 (.I0(state_y20[gi_wpb]), .O(wp_st_b_27[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_28 (.I0(state_y21[gi_wpb]), .O(wp_st_b_28[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_29 (.I0(state_y22[gi_wpb]), .O(wp_st_b_29[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_30 (.I0(state_y23[gi_wpb]), .O(wp_st_b_30[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_31 (.I0(state_y24[gi_wpb]), .O(wp_st_b_31[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_32 (.I0(state_e[gi_wpb]), .O(wp_st_b_32[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_33 (.I0(state_f[gi_wpb]), .O(wp_st_b_33[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_34 (.I0(state_g[gi_wpb]), .O(wp_st_b_34[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_35 (.I0(state_h[gi_wpb]), .O(wp_st_b_35[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_36 (.I0(state_b[gi_wpb]), .O(wp_st_b_36[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_37 (.I0(state_c[gi_wpb]), .O(wp_st_b_37[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_38 (.I0(state_i[gi_wpb]), .O(wp_st_b_38[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_39 (.I0(state_j[gi_wpb]), .O(wp_st_b_39[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_40 (.I0(state_d[gi_wpb]), .O(wp_st_b_40[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_41 (.I0(state_k[gi_wpb]), .O(wp_st_b_41[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_42 (.I0(state_m[gi_wpb]), .O(wp_st_b_42[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_43 (.I0(state_n[gi_wpb]), .O(wp_st_b_43[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_44 (.I0(state_p[gi_wpb]), .O(wp_st_b_44[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_45 (.I0(state_q[gi_wpb]), .O(wp_st_b_45[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_46 (.I0(state_r[gi_wpb]), .O(wp_st_b_46[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_47 (.I0(state_s[gi_wpb]), .O(wp_st_b_47[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_48 (.I0(state_t[gi_wpb]), .O(wp_st_b_48[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_49 (.I0(state_t2[gi_wpb]), .O(wp_st_b_49[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_50 (.I0(state_t3[gi_wpb]), .O(wp_st_b_50[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_51 (.I0(state_u[gi_wpb]), .O(wp_st_b_51[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_52 (.I0(state_u2[gi_wpb]), .O(wp_st_b_52[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_53 (.I0(state_u3[gi_wpb]), .O(wp_st_b_53[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_54 (.I0(state_u4[gi_wpb]), .O(wp_st_b_54[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_55 (.I0(state_u5[gi_wpb]), .O(wp_st_b_55[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_56 (.I0(state_u6[gi_wpb]), .O(wp_st_b_56[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_57 (.I0(state_u7[gi_wpb]), .O(wp_st_b_57[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_58 (.I0(state_v[gi_wpb]), .O(wp_st_b_58[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_59 (.I0(state_v2[gi_wpb]), .O(wp_st_b_59[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_60 (.I0(state_v3[gi_wpb]), .O(wp_st_b_60[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_61 (.I0(state_w[gi_wpb]), .O(wp_st_b_61[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_62 (.I0(state_w2[gi_wpb]), .O(wp_st_b_62[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_63 (.I0(state_w3[gi_wpb]), .O(wp_st_b_63[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_64 (.I0(state_x[gi_wpb]), .O(wp_st_b_64[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_65 (.I0(state_x2[gi_wpb]), .O(wp_st_b_65[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_66 (.I0(state_x3[gi_wpb]), .O(wp_st_b_66[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_67 (.I0(state_y[gi_wpb]), .O(wp_st_b_67[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_68 (.I0(state_y2[gi_wpb]), .O(wp_st_b_68[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_69 (.I0(state_y3[gi_wpb]), .O(wp_st_b_69[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_70 (.I0(state_y4[gi_wpb]), .O(wp_st_b_70[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_71 (.I0(state_y5[gi_wpb]), .O(wp_st_b_71[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_72 (.I0(state_y19[gi_wpb]), .O(wp_st_b_72[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_73 (.I0(state_y7[gi_wpb]), .O(wp_st_b_73[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_74 (.I0(state_y8[gi_wpb]), .O(wp_st_b_74[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_75 (.I0(state_y9[gi_wpb]), .O(wp_st_b_75[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_76 (.I0(state_y10[gi_wpb]), .O(wp_st_b_76[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_77 (.I0(state_y11[gi_wpb]), .O(wp_st_b_77[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_78 (.I0(state_y12[gi_wpb]), .O(wp_st_b_78[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_79 (.I0(state_y13[gi_wpb]), .O(wp_st_b_79[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_80 (.I0(state_y14[gi_wpb]), .O(wp_st_b_80[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_81 (.I0(state_y15[gi_wpb]), .O(wp_st_b_81[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_82 (.I0(state_y16[gi_wpb]), .O(wp_st_b_82[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_83 (.I0(state_y27[gi_wpb]), .O(wp_st_b_83[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_84 (.I0(state_y28[gi_wpb]), .O(wp_st_b_84[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_85 (.I0(state_y25[gi_wpb]), .O(wp_st_b_85[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_86 (.I0(state_y29[gi_wpb]), .O(wp_st_b_86[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_87 (.I0(state_y17[gi_wpb]), .O(wp_st_b_87[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_88 (.I0(state_y18[gi_wpb]), .O(wp_st_b_88[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_89 (.I0(state_y3[gi_wpb]), .O(wp_st_b_89[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_90 (.I0(state_y4[gi_wpb]), .O(wp_st_b_90[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_91 (.I0(state_y5[gi_wpb]), .O(wp_st_b_91[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_92 (.I0(state_y6[gi_wpb]), .O(wp_st_b_92[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_93 (.I0(state_y7[gi_wpb]), .O(wp_st_b_93[gi_wpb]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_wpb_94 (.I0(state_y8[gi_wpb]), .O(wp_st_b_94[gi_wpb]));
		end
	endgenerate
`else
	assign wp_st_b_0 = state_t3_st2;
	assign wp_st_b_1 = state_v3_2;
	assign wp_st_b_2 = state_w2;
	assign wp_st_b_3 = state_w3;
	assign wp_st_b_4 = state_x;
	assign wp_st_b_5 = state_x3;
	assign wp_st_b_6 = state_y3_2;
	assign wp_st_b_7 = state_y6;
	assign wp_st_b_8 = state_y4;
	assign wp_st_b_9 = state_y7;
	assign wp_st_b_10 = state_y5_2;
	assign wp_st_b_11 = state_y8;
	assign wp_st_b_12 = state_n;
	assign wp_st_b_13 = state_y9;
	assign wp_st_b_14 = state_y13;
	assign wp_st_b_15 = state_y10;
	assign wp_st_b_16 = state_y14;
	assign wp_st_b_17 = state_y11;
	assign wp_st_b_18 = state_y15;
	assign wp_st_b_19 = state_p;
	assign wp_st_b_20 = state_o;
	assign wp_st_b_21 = state_q;
	assign wp_st_b_22 = state_r;
	assign wp_st_b_23 = state_s;
	assign wp_st_b_24 = state_y17;
	assign wp_st_b_25 = state_y18;
	assign wp_st_b_26 = state_y19;
	assign wp_st_b_27 = state_y20;
	assign wp_st_b_28 = state_y21;
	assign wp_st_b_29 = state_y22;
	assign wp_st_b_30 = state_y23;
	assign wp_st_b_31 = state_y24;
	assign wp_st_b_32 = state_e;
	assign wp_st_b_33 = state_f;
	assign wp_st_b_34 = state_g;
	assign wp_st_b_35 = state_h;
	assign wp_st_b_36 = state_b;
	assign wp_st_b_37 = state_c;
	assign wp_st_b_38 = state_i;
	assign wp_st_b_39 = state_j;
	assign wp_st_b_40 = state_d;
	assign wp_st_b_41 = state_k;
	assign wp_st_b_42 = state_m;
	assign wp_st_b_43 = state_n;
	assign wp_st_b_44 = state_p;
	assign wp_st_b_45 = state_q;
	assign wp_st_b_46 = state_r;
	assign wp_st_b_47 = state_s;
	assign wp_st_b_48 = state_t;
	assign wp_st_b_49 = state_t2;
	assign wp_st_b_50 = state_t3;
	assign wp_st_b_51 = state_u;
	assign wp_st_b_52 = state_u2;
	assign wp_st_b_53 = state_u3;
	assign wp_st_b_54 = state_u4;
	assign wp_st_b_55 = state_u5;
	assign wp_st_b_56 = state_u6;
	assign wp_st_b_57 = state_u7;
	assign wp_st_b_58 = state_v;
	assign wp_st_b_59 = state_v2;
	assign wp_st_b_60 = state_v3;
	assign wp_st_b_61 = state_w;
	assign wp_st_b_62 = state_w2;
	assign wp_st_b_63 = state_w3;
	assign wp_st_b_64 = state_x;
	assign wp_st_b_65 = state_x2;
	assign wp_st_b_66 = state_x3;
	assign wp_st_b_67 = state_y;
	assign wp_st_b_68 = state_y2;
	assign wp_st_b_69 = state_y3;
	assign wp_st_b_70 = state_y4;
	assign wp_st_b_71 = state_y5;
	assign wp_st_b_72 = state_y19;
	assign wp_st_b_73 = state_y7;
	assign wp_st_b_74 = state_y8;
	assign wp_st_b_75 = state_y9;
	assign wp_st_b_76 = state_y10;
	assign wp_st_b_77 = state_y11;
	assign wp_st_b_78 = state_y12;
	assign wp_st_b_79 = state_y13;
	assign wp_st_b_80 = state_y14;
	assign wp_st_b_81 = state_y15;
	assign wp_st_b_82 = state_y16;
	assign wp_st_b_83 = state_y27;
	assign wp_st_b_84 = state_y28;
	assign wp_st_b_85 = state_y25;
	assign wp_st_b_86 = state_y29;
	assign wp_st_b_87 = state_y17;
	assign wp_st_b_88 = state_y18;
	assign wp_st_b_89 = state_y3;
	assign wp_st_b_90 = state_y4;
	assign wp_st_b_91 = state_y5;
	assign wp_st_b_92 = state_y6;
	assign wp_st_b_93 = state_y7;
	assign wp_st_b_94 = state_y8;
`endif
`ifdef SYNTH_KINTEX7
	wire [3:0]  m_req_ready_r;
	wire [39:0] m_req_ready_b;
	genvar gi_mrr;
	generate
		for (gi_mrr = 0; gi_mrr < 4; gi_mrr = gi_mrr + 1) begin : g_mrr_root
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_mrr_r (.I0(m_req_ready), .O(m_req_ready_r[gi_mrr]));
		end
		for (gi_mrr = 0; gi_mrr < 40; gi_mrr = gi_mrr + 1) begin : g_mrr_buf
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_mrr (.I0(m_req_ready_r[gi_mrr / 10]), .O(m_req_ready_b[gi_mrr]));
		end
	endgenerate
`else
	wire [39:0] m_req_ready_b = {40{m_req_ready}};
`endif

	localparam WAY_W = WAYS > 8 ? 4 : (WAYS > 4 ? 3 : (WAYS > 2 ? 2 : 1));
	localparam SL_W = 8;
	localparam NSL = LINE_BITS / SL_W;
	localparam N_GRP = (NSL + 7) / 8;
	localparam NB_RAM = LINE_BITS / 8;
	localparam N_BGRP = (NB_RAM + 7) / 8;
	localparam VB_SZ = (NSETS >= 8) ? 8 : NSETS;
	localparam N_VB = (NSETS + VB_SZ - 1) / VB_SZ;
	localparam N_VBG = (N_VB + 7) / 8;
	localparam N_MRG = N_VB;
	localparam N_MRG_H = (N_MRG + 1) / 2;
	localparam TAG_LO_W  = (TAG_W > 1) ? ((TAG_W + 1) / 2) : 1;
	localparam TAG_LO0_W = (TAG_LO_W > 5) ? 5 : TAG_LO_W;
	localparam TAG_LO1_W = (TAG_LO_W > 5) ? (TAG_LO_W - 5) : 0;
	localparam TAG_HI_W  = (TAG_W > 1) ? (TAG_W - TAG_LO_W) : 0;
	localparam TAG_HI0_W = (TAG_HI_W > 5) ? 5 : TAG_HI_W;
	localparam TAG_HI1_W = (TAG_HI_W > 5) ? (TAG_HI_W - 5) : 0;
	localparam UW_CH = 7;
	localparam N_UCH = (UW + UW_CH - 1) / UW_CH;

	/* Replicated control / address staging FFs (fanout <= 12 everywhere) */
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0] st_idle_c, st_idle_c_b, st_flush_c, st_by_ret_g;
	(* keep = "true", dont_touch = "true" *) reg [7:0]       st_fl_mux_g;
	(* keep = "true", dont_touch = "true" *) reg [2:0]       st_idle_fl_c;
	(* keep = "true", dont_touch = "true" *) reg [5:0]       st_idle_inv_c;
	(* keep = "true", dont_touch = "true" *) reg [WAYS-1:0]  st_fl_mux_tr, st_fl_mux_tm, st_fl_mux_bm, st_fl_mux_mm, st_fl_mux_mb, st_fl_mux_mc;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0] cap_wdata_g;
	(* keep = "true", dont_touch = "true" *) reg [NSL-1:0]   cap_wdata_s;
	reg [LINE_BITS-1:0]  s_req_wdata_q0, s_req_wdata_q1, s_req_wdata_q2;
	reg [LINE_BYTES-1:0] s_req_be_q0, s_req_be_q1, s_req_be_q2;
	reg [LA_W-1:0]       s_req_line_q0, s_req_line_q1;
	reg [UW-1:0]         s_req_user_q0, s_req_user_q1;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0] st_lookup_gr, st_lookup_gm, st_lookup_gb1, st_lookup_gb2, st_lookup_gp;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0] st_wcommit_g, st_fread_g, st_req_hold_g, st_rf_wait_g;
	(* keep = "true", dont_touch = "true" *) reg [NSL-1:0]   st_lookup_sr, st_lookup_sm, st_lookup_sb1, st_lookup_sb2, st_lookup_sp;
	(* keep = "true", dont_touch = "true" *) reg [NSL-1:0]   st_wcommit_s, st_fread_s, st_req_hold_s, st_rf_wait_s;
	(* keep = "true", dont_touch = "true" *) reg [3:0]       st_rf_wait_q, st_fr_q;
	(* keep = "true", dont_touch = "true" *) reg [WAYS-1:0]  st_lk_w, rf_m_go_r;
	(* keep = "true", dont_touch = "true" *) reg [1:0]       rf_err_r;
	(* keep = "true", dont_touch = "true" *) reg             st_lk_plru, rf_m_go_plru_lo, rf_m_go_plru_hi;
	(* keep = "true", dont_touch = "true" *) reg [8:0]       st_ev_q;
	(* keep = "true", dont_touch = "true" *) reg [1:0]       st_fw_q;
	(* keep = "true", dont_touch = "true" *) reg             st_by_q;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0] lk_ret_idle_g, victim_dirty_be;
	(* keep = "true", dont_touch = "true" *) reg [23:0]      victim_dirty_ctl;
	(* keep = "true", dont_touch = "true" *) reg [2*N_GRP-1:0] m_be_lk_g, m_be_fr_g;
	(* keep = "true", dont_touch = "true" *) reg [1:0]       fl_is_max_g;
	(* keep = "true", dont_touch = "true" *) reg             fl_is_max_m;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg fl_done_r, fl_done_r_b, fl_done_r_c, fl_done_r_d, fl_done_r_e, fl_done_r_f;
	(* keep = "true", dont_touch = "true" *) reg [WAY_W-1:0] vway_c [0:5];
	(* keep = "true", dont_touch = "true" *) reg [1:0]       avw_q [0:7];
	(* keep = "true", dont_touch = "true" *) reg [1:0]       vway_tq [0:7];
	(* keep = "true", dont_touch = "true" *) reg [1:0]       vway_tq_m;
	(* keep = "true", dont_touch = "true" *) reg [WAYS-1:0]  way_vd_r;
	(* keep = "true", dont_touch = "true" *) reg             vd_r_a, vd_r_b, vd_r_c;
	(* keep = "true", dont_touch = "true" *) reg [7:0]       meta_wr_all_g;
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] req_set_l1 [0:1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] flush_set_c [0:1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] req_set_w [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] fl_set_w  [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] tag_raddr_r [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] dirty_raddr_r [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] tag_raddr_m [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] bram_raddr_m [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] meta_raddr_ma [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] meta_raddr_mb [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] meta_raddr_mc [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] meta_raddr_mux_lo [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] meta_raddr_mux_hi [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] meta_raddr_g [0:WAYS-1][0:N_MRG-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] bram_raddr [0:WAYS-1][0:N_BGRP-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] bram_waddr [0:WAYS-1][0:N_BGRP-1];
	(* keep = "true", dont_touch = "true" *) reg [TAG_W-1:0] req_tag_ca, req_tag_cb, req_tag_wa, req_tag_wb;
	(* keep = "true", dont_touch = "true" *) reg [NB_RAM-1:0] bram_we_b [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [WAYS-1:0]  lk_we_w;
	(* keep = "true", dont_touch = "true" *) reg [N_BGRP-1:0] lk_we_way [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [N_BGRP-1:0] rf_we_way [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [WAYS-1:0]  tag_we_lo0_r, tag_we_lo1_r, tag_we_hi0_r, tag_we_hi1_r;
	(* keep = "true", dont_touch = "true" *) reg [WAYS-1:0]  dirty_wr_en, dirty_wr_val;
	(* keep = "true", dont_touch = "true" *) reg [N_VBG-1:0] way_v_set_g [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [N_VBG-1:0] way_v_clr_g [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg             plru_wr_en_lo_r, plru_wr_en_hi_r;
	(* keep = "true", dont_touch = "true" *) reg [14:0]      plru_wr_data_r;
	(* keep = "true", dont_touch = "true" *) reg [9:0]       st_lk_m, st_evw_m, st_fr_m;
	(* keep = "true", dont_touch = "true" *) reg [7:0]       st_lk_tq_c, st_frw_p3_c;
	(* keep = "true", dont_touch = "true" *) reg [23:0]      req_nc_m, req_write_m, hit_r_m;
	(* keep = "true", dont_touch = "true" *) reg             req_write_ma1, req_write_ma2, req_write_mb, req_write_mc;
	(* keep = "true", dont_touch = "true" *) reg             hit_a, hit_b;
	(* keep = "true", dont_touch = "true" *) reg [23:0]      saved_fl_c;
	(* keep = "true", dont_touch = "true" *) reg [N_UCH-1:0] st_lk_rsp_u, st_wc_p1_u, st_by_u;
	(* keep = "true", dont_touch = "true" *) reg [1:0]       st_fl_sd_q, st_frw_p0_c;
	(* keep = "true", dont_touch = "true" *) reg [3:0]       st_lk_meta_c;
	(* keep = "true", dont_touch = "true" *) reg [2:0]       st_lk_vtag_c;
	(* keep = "true", dont_touch = "true" *) reg [3:0]       st_frw_p4_c;
	(* keep = "true", dont_touch = "true" *) reg [23:0]      set_has_dirty_ctl;
	(* keep = "true", dont_touch = "true" *) reg [2:0]       state_frw_q;
	(* keep = "true", dont_touch = "true" *) reg             inv_active_c;
	(* keep = "true", dont_touch = "true" *) reg [2:0]       rw_p0_c;
	(* keep = "true", dont_touch = "true" *) reg [10:0]      rw_p1_c;
	(* keep = "true", dont_touch = "true" *) reg [7:0]       rw_p2_c;
	(* keep = "true", dont_touch = "true" *) reg             rw_p3_c;
	(* keep = "true", dont_touch = "true" *) reg [3:0]       rw_p4_c;
	(* keep = "true", dont_touch = "true" *) reg [3:0]       rw_p5_c;
	(* keep = "true", dont_touch = "true" *) reg [8:0]       rw_p6_c;
	(* keep = "true", dont_touch = "true" *) reg [13:0]      rw_p7_c;
	(* keep = "true", dont_touch = "true" *) reg [6:0]       rw_p8_c;
	(* keep = "true", dont_touch = "true" *) reg [3:0]       rw_p9_c;
	(* keep = "true", dont_touch = "true" *) reg [1:0]       fs_p4_c;
	(* keep = "true", dont_touch = "true" *) reg             fs_p6_c, fs_p6_c_b, frw_p5_c, frw_p6_c;
	(* keep = "true", dont_touch = "true" *) reg [3:0]       fs_p7_c, frw_p0_c, frw_p4_c;
	(* keep = "true", dont_touch = "true" *) reg [7:0]       fs_p8_c;
	(* keep = "true", dont_touch = "true" *) reg [7:0]       state_lk_q;
	(* keep = "true", dont_touch = "true" *) reg [2:0]       state_wc1_q, state_flrd_q;
	(* keep = "true", dont_touch = "true" *) reg             state_is_fl_a, state_is_fl_a2, state_is_fl_a3, state_is_fl_b, st_idle_main_g;
	(* keep = "true", dont_touch = "true" *) reg [3:0]       st_fl_main_g;
	(* keep = "true", dont_touch = "true" *) reg             st_idle_fl_s_unused; /* kept minimal */
	reg [TAG_W-1:0] flush_tag_q4 [0:3];

	/* Registered incoming request */
	reg req_write;
	(* keep = "true", dont_touch = "true" *) reg req_write_a, req_write_b, req_write_b2;
	reg [LA_W-1:0] req_line;
	reg [LINE_BYTES-1:0] req_be;
	(* keep = "true", dont_touch = "true" *) reg [LINE_BYTES-1:0] req_be_m;
	reg [LINE_BITS-1:0] req_wdata;
	reg [UW-1:0] req_user;
	reg req_id;
	reg req_nc;
	(* keep = "true", dont_touch = "true" *) reg req_nc_a, req_nc_b1, req_nc_b2;
	(* keep = "true", equivalent_register_removal = "no" *) reg req_nc_b3, req_nc_b4;
	reg req_high;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0] req_nc_g, req_write_g, req_write_g2, hit_g, victim_dirty_g;
	(* keep = "true", dont_touch = "true" *) reg [NSL-1:0] req_nc_s, req_write_s, req_write_s2, hit_s, victim_dirty_s;
	(* keep = "true", dont_touch = "true" *) reg [WAYS-1:0] meta_lk_dirty, meta_vic_match, meta_vic_match_b, meta_req_write;
	(* keep = "true", dont_touch = "true" *) reg [14:0] plru_lk_hit_s;

	wire [SET_W-1:0] req_set = req_line[SET_W-1:0];
	wire [TAG_W-1:0] req_tag = req_line[LA_W-1:SET_W];

	/* Tag array split into <= 5-bit synchronous SRAMs per way (memwr gate FO <= 10) */
	reg [TAG_W-1:0] way_tag_r [0:WAYS-1];
	genvar gw;
	generate
		for (gw = 0; gw < WAYS; gw = gw + 1) begin : g_tag
			wire [TAG_W-1:0] w_tag_din = (gw < (WAYS / 2)) ? req_tag_wa : req_tag_wb;
			(* ram_style = "block" *) reg [TAG_LO0_W-1:0] tag_ram_lo0 [0:NSETS-1];
			reg [TAG_LO0_W-1:0] tag_lo0_s1;
			(* dont_touch = "true" *) reg [TAG_LO0_W-1:0] tag_lo0_q;
`ifndef SYNTHESIS
			integer ti;
			initial begin
				for (ti = 0; ti < NSETS; ti = ti + 1)
					tag_ram_lo0[ti] = {TAG_LO0_W{1'b0}};
			end
`endif
			always @(posedge clk) begin
				if (tag_we_lo0_r[gw])
					tag_ram_lo0[bram_waddr[gw][0]] <= w_tag_din[TAG_LO0_W-1:0];
				tag_lo0_s1 <= tag_ram_lo0[tag_raddr_r[gw]];
				tag_lo0_q  <= tag_lo0_s1;
			end

			wire [TAG_LO_W-1:0] tag_lo_q;
			if (TAG_LO1_W > 0) begin : g_tag_lo1
				(* ram_style = "block" *) reg [TAG_LO1_W-1:0] tag_ram_lo1 [0:NSETS-1];
				reg [TAG_LO1_W-1:0] tag_lo1_s1;
				(* dont_touch = "true" *) reg [TAG_LO1_W-1:0] tag_lo1_q;
`ifndef SYNTHESIS
				integer tl1;
				initial begin
					for (tl1 = 0; tl1 < NSETS; tl1 = tl1 + 1)
						tag_ram_lo1[tl1] = {TAG_LO1_W{1'b0}};
				end
`endif
				always @(posedge clk) begin
					if (tag_we_lo1_r[gw])
						tag_ram_lo1[bram_waddr[gw][0]] <= w_tag_din[TAG_LO_W-1:TAG_LO0_W];
					tag_lo1_s1 <= tag_ram_lo1[tag_raddr_r[gw]];
					tag_lo1_q  <= tag_lo1_s1;
				end
				assign tag_lo_q = {tag_lo1_q, tag_lo0_q};
			end else begin : g_tag_no_lo1
				assign tag_lo_q = tag_lo0_q;
			end

			if (TAG_HI_W > 0) begin : g_tag_hi
				(* ram_style = "block" *) reg [TAG_HI0_W-1:0] tag_ram_hi0 [0:NSETS-1];
				reg [TAG_HI0_W-1:0] tag_hi0_s1;
				(* dont_touch = "true" *) reg [TAG_HI0_W-1:0] tag_hi0_q;
`ifndef SYNTHESIS
				integer thi;
				initial begin
					for (thi = 0; thi < NSETS; thi = thi + 1)
						tag_ram_hi0[thi] = {TAG_HI0_W{1'b0}};
				end
`endif
				always @(posedge clk) begin
					if (tag_we_hi0_r[gw])
						tag_ram_hi0[bram_waddr[gw][0]] <= w_tag_din[TAG_LO_W +: TAG_HI0_W];
					tag_hi0_s1 <= tag_ram_hi0[tag_raddr_r[gw]];
					tag_hi0_q  <= tag_hi0_s1;
				end
				if (TAG_HI1_W > 0) begin : g_tag_hi1
					(* ram_style = "block" *) reg [TAG_HI1_W-1:0] tag_ram_hi1 [0:NSETS-1];
					reg [TAG_HI1_W-1:0] tag_hi1_s1;
					(* dont_touch = "true" *) reg [TAG_HI1_W-1:0] tag_hi1_q;
`ifndef SYNTHESIS
					integer thi1;
					initial begin
						for (thi1 = 0; thi1 < NSETS; thi1 = thi1 + 1)
							tag_ram_hi1[thi1] = {TAG_HI1_W{1'b0}};
					end
`endif
					always @(posedge clk) begin
						if (tag_we_hi1_r[gw])
							tag_ram_hi1[bram_waddr[gw][0]] <= w_tag_din[TAG_W-1:TAG_LO_W+TAG_HI0_W];
						tag_hi1_s1 <= tag_ram_hi1[tag_raddr_r[gw]];
						tag_hi1_q  <= tag_hi1_s1;
					end
					always @(*) way_tag_r[gw] = {tag_hi1_q, tag_hi0_q, tag_lo_q};
				end else begin : g_tag_no_hi1
					always @(*) way_tag_r[gw] = {tag_hi0_q, tag_lo_q};
				end
			end else begin : g_tag_no_hi
				always @(*) way_tag_r[gw] = tag_lo_q;
			end
		end
	endgenerate

	/* 2-stage registered 16:1 victim tag mux (depth <= 6 cmos3) */
	reg [TAG_W-1:0] way_tag_q4 [0:3];
	reg [TAG_W-1:0] victim_tag_r;

	/* Synchronous read data from 8-bit BRAM banks + Rule 4 output pipeline regs */
	reg [LINE_BITS-1:0] way_rdata [0:WAYS-1];
	(* dont_touch = "true" *) reg [LINE_BITS-1:0] way_rdata_r [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [LINE_BITS-1:0] bram_wdata_a_r, bram_wdata_b_r, bram_wdata_a2_r, bram_wdata_b2_r;
	reg pending_rsp_write;
	reg [LINE_BITS-1:0] pending_rsp_rdata;
	reg pending_rsp_error;

	/* Invalidation / flush control registers */
	(* keep = "true", dont_touch = "true" *) reg inv_clean_r, inv_clean_rb, inv_clean_rc, inv_clean_rd, inv_clean_re;
	reg inv_range_r;
	reg [LA_W-1:0] inv_base_r;
	reg [LA_W-1:0] inv_limit_r;
	reg [SET_W-1:0] flush_set;
	reg inv_active_r;

	/* Arithmetic for flush counters */
	wire [SET_W-1:0] next_flush_set;
	wire flush_set_co;
	am_add #(.W(SET_W)) set_add (
		.a(flush_set), .b({SET_W{1'b0}}), .ci(1'b1),
		.s(next_flush_set), .co(flush_set_co)
	);

	/* Per-way metadata: banked resettable valid FFs (<=8 sets/bank) + resetless dirty SRAM */
	wire [WAYS-1:0] way_hit_w;
	reg [WAYS-1:0] way_hit_r;
	reg [WAYS-1:0] way_valid_r;
	reg [WAYS-1:0] way_dirty_s1;
	(* dont_touch = "true" *) reg [WAYS-1:0] way_dirty_r;
	reg [14:0] cur_plru_s1;
	(* dont_touch = "true" *) reg [14:0] cur_plru_r;
	reg [WAYS-1:0] set_dirty_r;
	wire set_has_dirty;
`ifdef SYNTH_KINTEX7
	wire shd_lo_w, shd_hi_w;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_shd_lo (.I0(set_has_dirty), .O(shd_lo_w));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_shd_hi (.I0(set_has_dirty), .O(shd_hi_w));
`else
	wire shd_lo_w = set_has_dirty;
	wire shd_hi_w = set_has_dirty;
`endif
	reg set_has_dirty_r;
	reg [WAY_W-1:0] first_dirty_way_r;
	(* keep = "true", dont_touch = "true" *) reg [WAY_W-1:0] active_victim_way, active_victim_way_b, active_victim_way_c, active_victim_way_d;
	reg [14:0] plru_out_tree;

	reg [N_VB-1:0] valid_rd_b1 [0:WAYS-1];
	wire [N_VBG-1:0] valid_rd_b2 [0:WAYS-1];

	genvar gvb, gvbs;
	generate
		for (gw = 0; gw < WAYS; gw = gw + 1) begin : g_meta
			/* Dirty bit as resetless 1-bit synchronous SRAM (SRAM latency = 2) */
			(* ram_style = "block" *) reg dirty_ram [0:NSETS-1];
`ifndef SYNTHESIS
			integer di;
			initial begin
				for (di = 0; di < NSETS; di = di + 1)
					dirty_ram[di] = 1'b0;
			end
`endif
			always @(posedge clk) begin
				if (dirty_wr_en[gw])
					dirty_ram[dirty_raddr_r[gw]] <= dirty_wr_val[gw];
				way_dirty_s1[gw] <= dirty_ram[dirty_raddr_r[gw]];
				way_dirty_r[gw]  <= way_dirty_s1[gw];
			end

			/* Resettable valid bits split into 8-set banks (fanout <= 10/bank via N_MRG) */
			for (gvb = 0; gvb < N_VB; gvb = gvb + 1) begin : g_vbank
				localparam integer BG  = gvb / 8;
				localparam integer MRG = gvb;
				localparam integer B0  = gvb * VB_SZ;
				localparam integer BW  = (B0 + VB_SZ <= NSETS) ? VB_SZ : (NSETS - B0);
				(* keep = "true", dont_touch = "true" *) reg [BW-1:0] valid_bank;
				wire [SET_W-1:0] m_addr = meta_raddr_g[gw][MRG];
				wire vb_match = (SET_W <= 3) ? 1'b1 : (m_addr[SET_W-1:3] == gvb[(SET_W > 3 ? SET_W - 4 : 0):0]);
				(* keep = "true", dont_touch = "true" *) wire vb_set_en = way_v_set_g[gw][BG] && vb_match;
				(* keep = "true", dont_touch = "true" *) wire vb_clr_en = way_v_clr_g[gw][BG] && vb_match;
				wire [BW-1:0] lo_1h;
				for (gvbs = 0; gvbs < BW; gvbs = gvbs + 1) begin : g_vbit
					assign lo_1h[gvbs] = (m_addr[2:0] == gvbs[2:0]);
					always @(posedge clk or posedge l2_rst_high) begin
						if (l2_rst_high)
							valid_bank[gvbs] <= 1'b0;
						else if (vb_set_en && lo_1h[gvbs])
							valid_bank[gvbs] <= 1'b1;
						else if (vb_clr_en && lo_1h[gvbs])
							valid_bank[gvbs] <= 1'b0;
					end
				end
				always @(posedge clk) begin
					valid_rd_b1[gw][gvb] <= valid_bank[m_addr[2:0]];
				end
			end

			for (gvb = 0; gvb < N_VBG; gvb = gvb + 1) begin : g_vmux_l2
				localparam integer B0 = gvb * 8;
				localparam integer BW = (B0 + 8 <= N_VB) ? 8 : (N_VB - B0);
				wire [7:0] sl_pad = {{(8-BW){1'b0}}, valid_rd_b1[gw][B0 +: BW]};
				if (SET_W <= 3) begin : g_v1
					assign valid_rd_b2[gw][gvb] = valid_rd_b1[gw][0];
				end else if (SET_W < 6) begin : g_v45
					wire [2:0] vbank_lo = {{(6-SET_W){1'b0}}, meta_raddr_mux_lo[gw][SET_W-1:3]};
					wire [2:0] vbank_hi = {{(6-SET_W){1'b0}}, meta_raddr_mux_hi[gw][SET_W-1:3]};
					assign valid_rd_b2[gw][gvb] = sl_pad[(gvb == 0) ? vbank_lo : vbank_hi];
				end else begin : g_v8
					assign valid_rd_b2[gw][gvb] = sl_pad[(gvb == 0) ? meta_raddr_mux_lo[gw][5:3] : meta_raddr_mux_hi[gw][5:3]];
				end
			end

			if (SET_W <= 3 || N_VBG == 1) begin : g_wv_lo
				always @(posedge clk)
					way_valid_r[gw] <= valid_rd_b2[gw][0];
			end else begin : g_wv_hi
				always @(posedge clk)
					way_valid_r[gw] <= valid_rd_b2[gw][meta_raddr_mux_hi[gw][SET_W-1:6]];
			end

			wire [TAG_W-1:0] cmp_tag = (gw < (WAYS / 2)) ? req_tag_ca : req_tag_cb;
			assign way_hit_w[gw] = way_valid_r[gw] && (way_tag_r[gw] == cmp_tag);
		end
	endgenerate

	/* Tree-PLRU as 2 resetless synchronous SRAM banks (<= 8 bits/bank) */
	(* ram_style = "block" *) reg [7:0] plru_ram_lo [0:NSETS-1];
	(* ram_style = "block" *) reg [6:0] plru_ram_hi [0:NSETS-1];
`ifndef SYNTHESIS
	integer pli;
	initial begin
		for (pli = 0; pli < NSETS; pli = pli + 1) begin
			plru_ram_lo[pli] = 8'd0;
			plru_ram_hi[pli] = 7'd0;
		end
	end
`endif
	always @(posedge clk) begin
		if (plru_wr_en_lo_r)
			plru_ram_lo[tag_raddr_r[0]] <= plru_wr_data_r[7:0];
		if (plru_wr_en_hi_r)
			plru_ram_hi[tag_raddr_r[0]] <= plru_wr_data_r[14:8];
		cur_plru_s1[7:0]  <= plru_ram_lo[tag_raddr_r[0]];
		cur_plru_s1[14:8] <= plru_ram_hi[tag_raddr_r[0]];
		cur_plru_r <= cur_plru_s1;
	end

	wire hit = |way_hit_r;
	wire hit_buf = hit;
	wire hit_plru_lo, hit_plru_hi, hit_lk;
	generate
		if (WAYS >= 16) begin : g_hit_plru16
			(* keep = "true" *) wire hpl = (|way_hit_r[7:0]) || (|way_hit_r[WAYS-1:8]);
			(* keep = "true" *) wire hph = (|way_hit_r[7:0]) || (|way_hit_r[WAYS-1:8]);
			(* keep = "true" *) wire hlk = (|way_hit_r[3:0]) || (|way_hit_r[11:4]) || (|way_hit_r[WAYS-1:12]);
			assign hit_plru_lo = hpl;
			assign hit_plru_hi = hph;
			assign hit_lk = hlk;
		end else begin : g_hit_plru8
			(* keep = "true" *) wire hpl = |way_hit_r;
			(* keep = "true" *) wire hph = |way_hit_r;
			(* keep = "true" *) wire hlk = |way_hit_r;
			assign hit_plru_lo = hpl;
			assign hit_plru_hi = hph;
			assign hit_lk = hlk;
		end
	endgenerate

	/* Priority encoder on pre-registered way_hit_r (<= 7 cmos3) */
	wire [WAY_W-1:0] hit_way_idx;
	wire hit_msb_nz;
	generate
		if (WAYS == 16) begin : g_hm16
			wire [3:0] g_nz;
			wire [1:0] g_hi [0:3];
			genvar gh;
			for (gh = 0; gh < 4; gh = gh + 1) begin : g_grp
				wire [3:0] wv = way_hit_r[gh*4 +: 4];
				assign g_nz[gh] = |wv;
				assign g_hi[gh] = wv[3] ? 2'd3 : wv[2] ? 2'd2 : wv[1] ? 2'd1 : 2'd0;
			end
			wire [1:0] top_g = g_nz[3] ? 2'd3 : g_nz[2] ? 2'd2 : g_nz[1] ? 2'd1 : 2'd0;
			assign hit_way_idx = {top_g, g_hi[top_g]};
			assign hit_msb_nz  = |g_nz;
		end else begin : g_hm_gen
			am_msb #(.W(WAYS), .SW(WAY_W)) u_hit_msb (
				.a(way_hit_r), .n(hit_way_idx), .nz(hit_msb_nz)
			);
		end
	endgenerate
	wire unused_hit_nz = hit_msb_nz;

	/* Registered lookup results */
	reg hit_r;
	(* keep = "true", dont_touch = "true" *) reg [WAY_W-1:0] hit_way_r, hit_way_rb, hit_way_rc, hit_way_rd, hit_way_re;
	reg [WAY_W-1:0] victim_way_r;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP*WAY_W-1:0] hit_way_g, evict_way_g, evict_way_g_hi;
	(* keep = "true", dont_touch = "true" *) reg [NSL*WAY_W-1:0] hit_way_s_lo, hit_way_s_hi, evict_way_s_lo, evict_way_s_hi;

	/* Tree-PLRU victim selection for 16 or 4 ways */
	wire [14:0] cur_plru = cur_plru_r;
	reg [WAY_W-1:0] victim_way_idx;
	/* verilator lint_off WIDTHTRUNC */
	/* verilator lint_off WIDTHEXPAND */
	always @(*) begin
		if (WAYS == 4) begin
			if (!cur_plru[0])
				victim_way_idx = cur_plru[1] ? 2'd0 : 2'd1;
			else
				victim_way_idx = cur_plru[2] ? 2'd2 : 2'd3;
		end else begin
			if (!cur_plru[0]) begin
				if (!cur_plru[1]) begin
					if (!cur_plru[3])
						victim_way_idx = cur_plru[7] ? 4'd0 : 4'd1;
					else
						victim_way_idx = cur_plru[8] ? 4'd2 : 4'd3;
				end else begin
					if (!cur_plru[4])
						victim_way_idx = cur_plru[9] ? 4'd4 : 4'd5;
					else
						victim_way_idx = cur_plru[10] ? 4'd6 : 4'd7;
				end
			end else begin
				if (!cur_plru[2]) begin
					if (!cur_plru[5])
						victim_way_idx = cur_plru[11] ? 4'd8 : 4'd9;
					else
						victim_way_idx = cur_plru[12] ? 4'd10 : 4'd11;
				end else begin
					if (!cur_plru[6])
						victim_way_idx = cur_plru[13] ? 4'd12 : 4'd13;
					else
						victim_way_idx = cur_plru[14] ? 4'd14 : 4'd15;
				end
			end
		end
	end
	/* verilator lint_on WIDTHTRUNC */
	/* verilator lint_on WIDTHEXPAND */

	genvar w;

	/* Combinational Tree-PLRU update (split [6:0] / [10:7] / [14:11] -> FO <= 8) */
	wire [WAY_W-1:0] cur_access_way_lo = (state_y12 == S_LOOKUP) ? hit_way_rc : active_victim_way_b;
	wire [WAY_W-1:0] cur_access_way_m  = (state_e == S_LOOKUP) ? hit_way_rd : active_victim_way_c;
	wire [WAY_W-1:0] cur_access_way_hi = (state_e == S_LOOKUP) ? hit_way_re : active_victim_way_d;
	wire [3:0] plru_aw_lo = {{ (4-WAY_W){1'b0} }, cur_access_way_lo};
	wire [3:0] plru_aw_m  = {{ (4-WAY_W){1'b0} }, cur_access_way_m};
	wire [3:0] plru_aw_hi = {{ (4-WAY_W){1'b0} }, cur_access_way_hi};
	wire [14:0] plru_in_tree = cur_plru_r;

	always @(*) begin
		plru_out_tree = plru_in_tree;
		if (WAYS == 4) begin
			plru_out_tree[0] = !plru_aw_lo[1];
			if (!plru_aw_lo[1])
				plru_out_tree[1] = !plru_aw_lo[0];
			else
				plru_out_tree[2] = !plru_aw_lo[0];
		end else begin
			plru_out_tree[0] = !plru_aw_lo[3];
			if (!plru_aw_lo[3]) begin
				plru_out_tree[1] = !plru_aw_lo[2];
				if (!plru_aw_lo[2])
					plru_out_tree[3] = !plru_aw_lo[1];
				else
					plru_out_tree[4] = !plru_aw_lo[1];
			end else begin
				plru_out_tree[2] = !plru_aw_lo[2];
				if (!plru_aw_lo[2])
					plru_out_tree[5] = !plru_aw_lo[1];
				else
					plru_out_tree[6] = !plru_aw_lo[1];
			end
			if (!plru_aw_m[3]) begin
				if (!plru_aw_m[2]) begin
					if (!plru_aw_m[1])
						plru_out_tree[7] = !plru_aw_m[0];
					else
						plru_out_tree[8] = !plru_aw_m[0];
				end else begin
					if (!plru_aw_m[1])
						plru_out_tree[9] = !plru_aw_m[0];
					else
						plru_out_tree[10] = !plru_aw_m[0];
				end
			end else begin
				if (!plru_aw_hi[2]) begin
					if (!plru_aw_hi[1])
						plru_out_tree[11] = !plru_aw_hi[0];
					else
						plru_out_tree[12] = !plru_aw_hi[0];
				end else begin
					if (!plru_aw_hi[1])
						plru_out_tree[13] = !plru_aw_hi[0];
					else
						plru_out_tree[14] = !plru_aw_hi[0];
				end
			end
		end
	end

	/* Sliced 8-bit datapaths (FF/gate fanout <= 8 across 512-bit line) */
	wire [LINE_BITS-1:0] hit_rdata;
	wire [LINE_BITS-1:0] evict_rdata;
	wire [LINE_BITS-1:0] merge_orig_line;
	wire [LINE_BITS-1:0] merged_line_out;
	wire [LINE_BITS-1:0] bram_wdata;
	wire [LINE_BITS-1:0] lookup_mwdata;

	genvar gs, gw_m;
	generate
		for (gs = 0; gs < NSL; gs = gs + 1) begin : g_rdata_slice
			wire [WAY_W-1:0] hw_lo = hit_way_s_lo[gs*WAY_W +: WAY_W];
			wire [WAY_W-1:0] hw_hi = hit_way_s_hi[gs*WAY_W +: WAY_W];
			wire [WAY_W-1:0] ew_lo = evict_way_s_lo[gs*WAY_W +: WAY_W];
			wire [WAY_W-1:0] ew_hi = evict_way_s_hi[gs*WAY_W +: WAY_W];
			wire [3:0] hw_vec_lo [0:WAYS-1];
			wire [3:0] hw_vec_hi [0:WAYS-1];
			wire [3:0] ew_vec_lo [0:WAYS-1];
			wire [3:0] ew_vec_hi [0:WAYS-1];
			for (gw_m = 0; gw_m < WAYS; gw_m = gw_m + 1) begin : g_wvec
				assign hw_vec_lo[gw_m] = way_rdata_r[gw_m][gs*8 +: 4];
				assign hw_vec_hi[gw_m] = way_rdata_r[gw_m][gs*8+4 +: 4];
				assign ew_vec_lo[gw_m] = way_rdata_r[gw_m][gs*8 +: 4];
				assign ew_vec_hi[gw_m] = way_rdata_r[gw_m][gs*8+4 +: 4];
			end
			assign hit_rdata[gs*8 +: 4]   = hw_vec_lo[hw_lo];
			assign hit_rdata[gs*8+4 +: 4] = hw_vec_hi[hw_hi];
			assign evict_rdata[gs*8 +: 4]   = ew_vec_lo[ew_lo];
			assign evict_rdata[gs*8+4 +: 4] = ew_vec_hi[ew_hi];
			assign merge_orig_line[gs*8 +: 8] = st_lookup_sb1[gs] ? hit_rdata[gs*8 +: 8] : m_rsp_rdata_q[gs*8 +: 8];
			assign merged_line_out[gs*8 +: 4] = req_be[gs] ? req_wdata[gs*8 +: 4] : merge_orig_line[gs*8 +: 4];
			assign merged_line_out[gs*8+4 +: 4] = req_be_m[gs] ? req_wdata[gs*8+4 +: 4] : merge_orig_line[gs*8+4 +: 4];
			assign bram_wdata[gs*8 +: 8] = st_lookup_sb2[gs] ? merged_line_out[gs*8 +: 8] :
			                                 ((!req_write_s[gs]) ? m_rsp_rdata_q[gs*8 +: 8] : merged_line_out[gs*8 +: 8]);
			assign lookup_mwdata[gs*8 +: 8] = req_nc_s[gs] ? req_wdata[gs*8 +: 8] :
			                                    ((!hit_s[gs] && victim_dirty_s[gs]) ? evict_rdata[gs*8 +: 8] : 8'd0);

			always @(posedge clk) begin
				s_req_wdata_q0[gs*8 +: 8] <= s_req_wdata[gs*8 +: 8];
				s_req_wdata_q1[gs*8 +: 8] <= s_req_wdata_q0[gs*8 +: 8];
				s_req_wdata_q2[gs*8 +: 8] <= s_req_wdata_q1[gs*8 +: 8];
				s_req_be_q0[gs]           <= s_req_be[gs];
				s_req_be_q1[gs]           <= s_req_be_q0[gs];
				s_req_be_q2[gs]           <= s_req_be_q1[gs];
				if (cap_wdata_s[gs]) begin
					req_wdata[gs*8 +: 8] <= s_req_wdata_q2[gs*8 +: 8];
					req_be[gs]           <= s_req_be_q2[gs];
					req_be_m[gs]         <= s_req_be_q2[gs];
				end
				bram_wdata_a_r[gs*8 +: 8]  <= bram_wdata[gs*8 +: 8];
				bram_wdata_b_r[gs*8 +: 8]  <= bram_wdata[gs*8 +: 8];
				bram_wdata_a2_r[gs*8 +: 8] <= bram_wdata_a_r[gs*8 +: 8];
				bram_wdata_b2_r[gs*8 +: 8] <= bram_wdata_b_r[gs*8 +: 8];

				if (st_rf_wait_s[gs])
					pending_rsp_rdata[gs*8 +: 8] <= req_write_s2[gs] ? 8'd0 : m_rsp_rdata_q[gs*8 +: 8];
				else if (st_lookup_sp[gs] && !req_nc_s[gs] && hit_s[gs] && req_write_s2[gs])
					pending_rsp_rdata[gs*8 +: 8] <= 8'd0;

				if (st_wcommit_s[gs])
					s_rsp_rdata[gs*8 +: 8] <= pending_rsp_rdata[gs*8 +: 8];
				else if (st_lookup_sr[gs])
					s_rsp_rdata[gs*8 +: 8] <= hit_rdata[gs*8 +: 8];
				else
					s_rsp_rdata[gs*8 +: 8] <= m_rsp_rdata_q[gs*8 +: 8];

				if (st_lookup_sm[gs])
					m_req_wdata[gs*8 +: 8] <= lookup_mwdata[gs*8 +: 8];
				else if (st_fread_s[gs])
					m_req_wdata[gs*8 +: 8] <= evict_rdata[gs*8 +: 8];
				else if (!st_req_hold_s[gs])
					m_req_wdata[gs*8 +: 8] <= 8'd0;
			end

			always @(posedge clk or posedge l2_rst_high) begin
				if (l2_rst_high)
					m_req_be[gs] <= 1'b0;
				else if (m_be_lk_g[gs >> 2])
					m_req_be[gs] <= req_nc_s[gs] ? req_be_m[gs] : victim_dirty_be[gs >> 3];
				else if (m_be_fr_g[gs >> 2])
					m_req_be[gs] <= 1'b1;
			end
		end
	endgenerate

	/* Data Block RAMs: 16 x 32-bit banks per way (WR_EN FO = 1, RD/WR ADDR FO = 2, SRAM latency = 2) */
	genvar gw_r;
	generate
		for (w = 0; w < WAYS; w = w + 1) begin : g_bram
			wire [LINE_BITS-1:0] w_din_bus = (w < (WAYS / 2)) ? bram_wdata_a2_r : bram_wdata_b2_r;
			for (gw_r = 0; gw_r < (NB_RAM / 4); gw_r = gw_r + 1) begin : g_bank
				localparam integer BGR = gw_r / 2;
				(* ram_style = "block" *) reg [31:0] data_mem [0:NSETS-1];
`ifndef SYNTHESIS
				integer bki;
				initial begin
					for (bki = 0; bki < NSETS; bki = bki + 1)
						data_mem[bki] = 32'd0;
				end
`endif
				always @(posedge clk) begin
					if (bram_we_b[w][gw_r*4 + 0]) data_mem[bram_waddr[w][BGR]][7:0]   <= w_din_bus[gw_r*32 + 0  +: 8];
					if (bram_we_b[w][gw_r*4 + 1]) data_mem[bram_waddr[w][BGR]][15:8]  <= w_din_bus[gw_r*32 + 8  +: 8];
					if (bram_we_b[w][gw_r*4 + 2]) data_mem[bram_waddr[w][BGR]][23:16] <= w_din_bus[gw_r*32 + 16 +: 8];
					if (bram_we_b[w][gw_r*4 + 3]) data_mem[bram_waddr[w][BGR]][31:24] <= w_din_bus[gw_r*32 + 24 +: 8];
					way_rdata[w][gw_r*32 +: 32]   <= data_mem[bram_raddr[w][BGR]];
					way_rdata_r[w][gw_r*32 +: 32] <= way_rdata[w][gw_r*32 +: 32];
				end
			end
		end
	endgenerate

	/* Set status computed inside flush scan */
	wire [WAYS-1:0] set_dirty_rev;
	generate
		for (w = 0; w < WAYS; w = w + 1) begin : g_dirty_rev
			assign set_dirty_rev[w] = set_dirty_r[WAYS - 1 - w];
		end
	endgenerate
	wire [WAY_W-1:0] first_dirty_rev_idx;
	am_msb #(.W(WAYS), .SW(WAY_W)) u_dirty_msb (
		.a(set_dirty_rev), .n(first_dirty_rev_idx), .nz(set_has_dirty)
	);
	wire [WAY_W-1:0] first_dirty_way = set_has_dirty ? ~first_dirty_rev_idx : {WAY_W{1'b0}};

	wire [TAG_W-1:0] flush_line_tag = way_tag_r[active_victim_way];
	wire [1:0] act_vic_w2, vic_way_w2;
	generate
		if (WAY_W >= 2) begin : g_vw2
			assign act_vic_w2 = active_victim_way[1:0];
			assign vic_way_w2 = victim_way_idx[1:0];
		end else begin : g_vw1
			assign act_vic_w2 = {{(2-WAY_W){1'b0}}, active_victim_way[WAY_W-1:0]};
			assign vic_way_w2 = {{(2-WAY_W){1'b0}}, victim_way_idx[WAY_W-1:0]};
		end
	endgenerate
	wire [1:0] act_vic_grp, act_vic_grp_b, vway_grp0, vway_grp1;
	generate
		if (WAY_W > 2) begin : g_vw_grp
			assign act_vic_grp   = {{(4-WAY_W){1'b0}}, active_victim_way[WAY_W-1:2]};
			assign act_vic_grp_b = {{(4-WAY_W){1'b0}}, active_victim_way_b[WAY_W-1:2]};
			assign vway_grp0     = {{(4-WAY_W){1'b0}}, vway_c[0][WAY_W-1:2]};
			assign vway_grp1     = {{(4-WAY_W){1'b0}}, vway_c[1][WAY_W-1:2]};
		end else begin : g_vw_nogrp
			assign act_vic_grp   = 2'd0;
			assign act_vic_grp_b = 2'd0;
			assign vway_grp0     = 2'd0;
			assign vway_grp1     = 2'd0;
		end
	endgenerate
	wire [LA_W-1:0] flush_line_addr = {flush_line_tag, flush_set};

	/* Pipelined 3-chunk am_sub range check for <= 8 cmos3 and zero raw relational ops */
	reg [LA_W-1:0] flush_line_addr_r;
	(* keep = "true", dont_touch = "true" *) reg            flush_in_range_r, flush_in_range_rb, flush_in_range_rc, flush_in_range_rd, flush_in_range_re;
	localparam integer CH_W = (LA_W + 2) / 3;
	wire [2:0] base_lt_w, base_eq_w, lim_lt_w, lim_eq_w;
	reg  [2:0] base_lt_r, base_eq_r, lim_lt_r, lim_eq_r;
	genvar gc_r;
	generate
		for (gc_r = 0; gc_r < 3; gc_r = gc_r + 1) begin : g_rng_chk
			localparam integer R0 = gc_r * CH_W;
			localparam integer RW_L = (R0 + CH_W <= LA_W) ? CH_W : ((R0 < LA_W) ? (LA_W - R0) : 1);
			if (R0 < LA_W) begin : g_rng_act
				wire [RW_L-1:0] cur_c  = flush_line_addr_r[R0 +: RW_L];
				wire [RW_L-1:0] base_c = inv_base_r[R0 +: RW_L];
				wire [RW_L-1:0] lim_c  = inv_limit_r[R0 +: RW_L];
				wire [RW_L-1:0] db_c, dl_c;
				am_sub #(.W(RW_L)) u_sub_b (.a(cur_c), .b(base_c), .bi(1'b0), .d(db_c), .bo(base_lt_w[gc_r]));
				am_sub #(.W(RW_L)) u_sub_l (.a(cur_c), .b(lim_c),  .bi(1'b0), .d(dl_c), .bo(lim_lt_w[gc_r]));
				assign base_eq_w[gc_r] = (db_c == {RW_L{1'b0}});
				assign lim_eq_w[gc_r]  = (dl_c == {RW_L{1'b0}});
			end else begin : g_rng_pad
				assign base_lt_w[gc_r] = 1'b0;
				assign base_eq_w[gc_r] = 1'b1;
				assign lim_lt_w[gc_r]  = 1'b0;
				assign lim_eq_w[gc_r]  = 1'b1;
			end
		end
	endgenerate
	wire lt_base_all = base_lt_r[2] || (base_eq_r[2] && base_lt_r[1]) || (base_eq_r[2] && base_eq_r[1] && base_lt_r[0]);
	wire lt_lim_all  = lim_lt_r[2]  || (lim_eq_r[2]  && lim_lt_r[1])  || (lim_eq_r[2]  && lim_eq_r[1]  && lim_lt_r[0]);
	wire in_range_comb = !inv_range_r || (!lt_base_all && lt_lim_all);
	wire unused_lim_eq0 = lim_eq_r[0];

	/* Unconditional zero-enable address pipeline (every FF FO <= 9) */
	always @(posedge clk or posedge l2_rst_high) begin : p_addr_pipe
		integer ai, aj;
		if (l2_rst_high) begin
			st_fl_mux_tr <= {WAYS{1'b0}};
			st_fl_mux_tm <= {WAYS{1'b0}};
			st_fl_mux_bm <= {WAYS{1'b0}};
			st_fl_mux_mm <= {WAYS{1'b0}};
			st_fl_mux_mb <= {WAYS{1'b0}};
			st_fl_mux_mc <= {WAYS{1'b0}};
			for (ai = 0; ai < WAYS; ai = ai + 1) begin
				req_set_w[ai]      <= {SET_W{1'b0}};
				fl_set_w[ai]       <= {SET_W{1'b0}};
				tag_raddr_r[ai]    <= {SET_W{1'b0}};
				tag_raddr_m[ai]    <= {SET_W{1'b0}};
				bram_raddr_m[ai]   <= {SET_W{1'b0}};
				meta_raddr_ma[ai]  <= {SET_W{1'b0}};
				meta_raddr_mb[ai]  <= {SET_W{1'b0}};
				meta_raddr_mc[ai]  <= {SET_W{1'b0}};
				meta_raddr_mux_lo[ai] <= {SET_W{1'b0}};
				meta_raddr_mux_hi[ai] <= {SET_W{1'b0}};
				for (aj = 0; aj < N_MRG; aj = aj + 1)
					meta_raddr_g[ai][aj] <= {SET_W{1'b0}};
				for (aj = 0; aj < N_BGRP; aj = aj + 1) begin
					bram_raddr[ai][aj] <= {SET_W{1'b0}};
					bram_waddr[ai][aj] <= {SET_W{1'b0}};
				end
			end
		end else begin
			for (ai = 0; ai < WAYS; ai = ai + 1) begin
				req_set_w[ai]      <= req_set_l1[ai >> 3];
				fl_set_w[ai]       <= flush_set_c[ai >> 3];
				st_fl_mux_tr[ai]   <= st_fl_mux_g[ai >> 1];
				st_fl_mux_tm[ai]   <= st_fl_mux_g[ai >> 1];
				st_fl_mux_bm[ai]   <= st_fl_mux_g[ai >> 1];
				st_fl_mux_mm[ai]   <= st_fl_mux_g[ai >> 1];
				st_fl_mux_mb[ai]   <= st_fl_mux_g[ai >> 1];
				st_fl_mux_mc[ai]   <= st_fl_mux_g[ai >> 1];
				tag_raddr_r[ai]    <= st_fl_mux_tr[ai] ? fl_set_w[ai] : req_set_w[ai];
				dirty_raddr_r[ai]  <= st_fl_mux_tr[ai] ? fl_set_w[ai] : req_set_w[ai];
				tag_raddr_m[ai]    <= st_fl_mux_tm[ai] ? fl_set_w[ai] : req_set_w[ai];
				bram_raddr_m[ai]   <= st_fl_mux_bm[ai] ? fl_set_w[ai] : req_set_w[ai];
				meta_raddr_ma[ai]  <= st_fl_mux_mm[ai] ? fl_set_w[ai] : req_set_w[ai];
				meta_raddr_mb[ai]  <= st_fl_mux_mb[ai] ? fl_set_w[ai] : req_set_w[ai];
				meta_raddr_mc[ai]  <= st_fl_mux_mc[ai] ? fl_set_w[ai] : req_set_w[ai];
				meta_raddr_mux_lo[ai] <= meta_raddr_mc[ai];
				meta_raddr_mux_hi[ai] <= meta_raddr_mc[ai];
				for (aj = 0; aj < N_MRG; aj = aj + 1)
					meta_raddr_g[ai][aj] <= (aj < N_MRG_H) ? meta_raddr_ma[ai] : meta_raddr_mb[ai];
				for (aj = 0; aj < N_BGRP; aj = aj + 1) begin
					bram_raddr[ai][aj] <= bram_raddr_m[ai];
					bram_waddr[ai][aj] <= tag_raddr_m[ai];
				end
			end
		end
	end

	/* Registered m_rsp boundary + replicated write/read pulse FFs (FO <= 7) */
	reg                  m_rsp_valid_q, m_rsp_valid_qb, m_rsp_write_q, m_rsp_write_qb, m_rsp_error_q;
	reg [UW-1:0]         m_rsp_user_q;
	reg [LINE_BITS-1:0]  m_rsp_rdata_q;
	(* keep = "true", dont_touch = "true" *) reg [63:0] m_rsp_wg_q;
	(* keep = "true", dont_touch = "true" *) reg [8:0]  m_rsp_wg_ev;
	(* keep = "true", dont_touch = "true" *) reg [1:0]  m_rsp_wg_fw;
	(* keep = "true", dont_touch = "true" *) reg [47:0] m_rsp_rg_q;
	wire m_rsp_w_d0, m_rsp_w_d1, m_rsp_w_d2, m_rsp_w_d3, m_rsp_w_d4;
	wire m_rsp_r_d0, m_rsp_r_d1, m_rsp_r_d2;
`ifdef SYNTH_KINTEX7
	(* DONT_TOUCH = "TRUE" *) LUT2 #(.INIT(4'h8)) u_mrwd0 (.I0(m_rsp_valid), .I1(m_rsp_write), .O(m_rsp_w_d0));
	(* DONT_TOUCH = "TRUE" *) LUT2 #(.INIT(4'h8)) u_mrwd1 (.I0(m_rsp_valid), .I1(m_rsp_write), .O(m_rsp_w_d1));
	(* DONT_TOUCH = "TRUE" *) LUT2 #(.INIT(4'h8)) u_mrwd2 (.I0(m_rsp_valid), .I1(m_rsp_write), .O(m_rsp_w_d2));
	(* DONT_TOUCH = "TRUE" *) LUT2 #(.INIT(4'h8)) u_mrwd3 (.I0(m_rsp_valid), .I1(m_rsp_write), .O(m_rsp_w_d3));
	(* DONT_TOUCH = "TRUE" *) LUT2 #(.INIT(4'h8)) u_mrwd4 (.I0(m_rsp_valid), .I1(m_rsp_write), .O(m_rsp_w_d4));
	(* DONT_TOUCH = "TRUE" *) LUT2 #(.INIT(4'h2)) u_mrrd0 (.I0(m_rsp_valid), .I1(m_rsp_write), .O(m_rsp_r_d0));
	(* DONT_TOUCH = "TRUE" *) LUT2 #(.INIT(4'h2)) u_mrrd1 (.I0(m_rsp_valid), .I1(m_rsp_write), .O(m_rsp_r_d1));
	(* DONT_TOUCH = "TRUE" *) LUT2 #(.INIT(4'h2)) u_mrrd2 (.I0(m_rsp_valid), .I1(m_rsp_write), .O(m_rsp_r_d2));
`else
	assign m_rsp_w_d0 = m_rsp_valid && m_rsp_write;
	assign m_rsp_w_d1 = m_rsp_valid && m_rsp_write;
	assign m_rsp_w_d2 = m_rsp_valid && m_rsp_write;
	assign m_rsp_w_d3 = m_rsp_valid && m_rsp_write;
	assign m_rsp_w_d4 = m_rsp_valid && m_rsp_write;
	assign m_rsp_r_d0 = m_rsp_valid && !m_rsp_write;
	assign m_rsp_r_d1 = m_rsp_valid && !m_rsp_write;
	assign m_rsp_r_d2 = m_rsp_valid && !m_rsp_write;
`endif
	always @(posedge clk or posedge l2_rst_high) begin
		if (l2_rst_high) begin
			m_rsp_valid_q  <= 1'b0;
			m_rsp_valid_qb <= 1'b0;
			m_rsp_write_q  <= 1'b0;
			m_rsp_write_qb <= 1'b0;
			m_rsp_error_q  <= 1'b0;
			m_rsp_user_q   <= {UW{1'b0}};
			m_rsp_wg_q     <= 64'd0;
			m_rsp_wg_ev    <= 9'd0;
			m_rsp_wg_fw    <= 2'd0;
			m_rsp_rg_q     <= 48'd0;
		end else begin
			m_rsp_valid_q  <= m_rsp_valid;
			m_rsp_valid_qb <= m_rsp_valid;
			m_rsp_write_q  <= m_rsp_write;
			m_rsp_write_qb <= m_rsp_write;
			m_rsp_error_q  <= m_rsp_error;
			m_rsp_user_q   <= m_rsp_user;
			m_rsp_wg_q[15:0]  <= {16{m_rsp_w_d0}};
			m_rsp_wg_q[31:16] <= {16{m_rsp_w_d1}};
			m_rsp_wg_q[47:32] <= {16{m_rsp_w_d3}};
			m_rsp_wg_q[63:48] <= {16{m_rsp_w_d4}};
			m_rsp_wg_ev       <= {9{m_rsp_w_d2}};
			m_rsp_wg_fw       <= {2{m_rsp_w_d2}};
			m_rsp_rg_q[15:0]  <= {16{m_rsp_r_d0}};
			m_rsp_rg_q[31:16] <= {16{m_rsp_r_d1}};
			m_rsp_rg_q[47:32] <= {16{m_rsp_r_d2}};
		end
	end
	always @(posedge clk) begin
		m_rsp_rdata_q <= m_rsp_rdata;
	end

	/* Bounded fanout combinational gates (s_req_valid <= 11 loads) */
	wire [1:0] rf_m_go_q;
	wire [3:0] fr_m_go_q;
	wire [8:0] ev_m_go_q;
	wire [1:0] fw_m_go_q;
	wire [5:0] accept_idle_fl_g;
	wire [47:0] start_fl_g;
`ifdef SYNTH_KINTEX7
	wire ctrl_inv_valid_sfl, ctrl_inv_valid_sfl_root;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_civ_sfl      (.I0(ctrl_inv_valid), .O(ctrl_inv_valid_sfl));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_civ_sfl_root (.I0(ctrl_inv_valid), .O(ctrl_inv_valid_sfl_root));
	wire flush_sfl, flush_sfl_root;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_fl_sfl      (.I0(flush), .O(flush_sfl));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_fl_sfl_root (.I0(flush), .O(flush_sfl_root));
	wire [11:0] s_req_valid_sfl;
	wire [5:0] ctrl_inv_valid_sfl_v, flush_sfl_v, s_req_high_sfl, inv_active_c_v;
	genvar gi_srvs;
	generate
		for (gi_srvs = 0; gi_srvs < 12; gi_srvs = gi_srvs + 1) begin : g_srv_sfl
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_srv_sfl (.I0(s_req_valid), .O(s_req_valid_sfl[gi_srvs]));
			if (gi_srvs < 6) begin : g_sfl6
				(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_civ_v (.I0(ctrl_inv_valid_sfl_root), .O(ctrl_inv_valid_sfl_v[gi_srvs]));
				(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_fl_v  (.I0(flush_sfl_root), .O(flush_sfl_v[gi_srvs]));
				(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_srh_v (.I0(s_req_high), .O(s_req_high_sfl[gi_srvs]));
				(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_iac_v (.I0(inv_active_c), .O(inv_active_c_v[gi_srvs]));
			end
		end
	endgenerate
	wire st_idle_main_g_b;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_simg_b (.I0(st_idle_main_g), .O(st_idle_main_g_b));
`else
	wire ctrl_inv_valid_sfl = ctrl_inv_valid, ctrl_inv_valid_sfl_root = ctrl_inv_valid;
	wire flush_sfl = flush, flush_sfl_root = flush;
	wire [11:0] s_req_valid_sfl = {12{s_req_valid}};
	wire [5:0] ctrl_inv_valid_sfl_v = {6{ctrl_inv_valid}};
	wire [5:0] flush_sfl_v = {6{flush}};
	wire [5:0] s_req_high_sfl = {6{s_req_high}};
	wire [5:0] inv_active_c_v = {6{inv_active_c}};
	wire st_idle_main_g_b = st_idle_main_g;
`endif
`ifdef SYNTH_KINTEX7
	wire s_req_valid_g, s_req_valid_h, s_req_valid_i, s_req_valid_j, s_req_valid_k, s_req_valid_l, s_req_valid_m, s_req_valid_n, s_req_high_g;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_srv_g (.I0(s_req_valid), .O(s_req_valid_g));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_srv_h (.I0(s_req_valid), .O(s_req_valid_h));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_srv_i (.I0(s_req_valid), .O(s_req_valid_i));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_srv_j (.I0(s_req_valid), .O(s_req_valid_j));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_srv_k (.I0(s_req_valid), .O(s_req_valid_k));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_srv_l (.I0(s_req_valid), .O(s_req_valid_l));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_srv_m (.I0(s_req_valid), .O(s_req_valid_m));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_srv_n (.I0(s_req_valid), .O(s_req_valid_n));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_srh_g (.I0(s_req_high), .O(s_req_high_g));
`else
	wire s_req_valid_g = s_req_valid, s_req_valid_h = s_req_valid, s_req_valid_i = s_req_valid, s_req_valid_j = s_req_valid, s_req_valid_k = s_req_valid, s_req_valid_l = s_req_valid, s_req_valid_m = s_req_valid, s_req_valid_n = s_req_valid, s_req_high_g = s_req_high;
`endif
	wire accept_main_w;
	genvar gq;
	generate
		for (gq = 0; gq < 9; gq = gq + 1) begin : g_quad_ctl
			assign ev_m_go_q[gq] = st_ev_q[gq] && m_rsp_wg_ev[gq];
			if (gq < 6) begin : g_q6
				localparam integer ST_IDX = ((gq < 4) ? (gq * 2) : ((gq == 4) ? 5 : 7)) % N_GRP;
				assign accept_idle_fl_g[gq] =
					((gq < 3) ? s_req_valid_g : s_req_valid_m) && ((st_idle_c[ST_IDX] && (s_req_high_g || (!ctrl_inv_valid && !flush))) ||
					                  (st_flush_c[ST_IDX] && s_req_high_g));
			end
			if (gq < 4) begin : g_q4
				assign fr_m_go_q[gq] = st_fr_q[gq]      && !inv_clean_rc && flush_in_range_rc;
			end
			if (gq < 2) begin : g_half_ctl
				assign rf_m_go_q[gq] = st_rf_wait_q[gq] && m_rsp_rg_q[0];
				assign fw_m_go_q[gq] = st_fw_q[gq] && m_rsp_wg_fw[gq];
			end
		end
	endgenerate
`ifdef SYNTH_KINTEX7
	wire s_req_high_b, s_req_high_c, s_req_high_d, s_req_high_e, s_req_high_f;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_srh_b (.I0(s_req_high), .O(s_req_high_b));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_srh_c (.I0(s_req_high), .O(s_req_high_c));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_srh_d (.I0(s_req_high), .O(s_req_high_d));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_srh_e (.I0(s_req_high), .O(s_req_high_e));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_srh_f (.I0(s_req_high), .O(s_req_high_f));
`else
	wire s_req_high_b = s_req_high;
	wire s_req_high_c = s_req_high;
	wire s_req_high_d = s_req_high;
	wire s_req_high_e = s_req_high;
	wire s_req_high_f = s_req_high;
`endif
	wire accept_fl_high_w0 = s_req_valid_j && s_req_high_e;
	wire accept_fl_high_w1 = s_req_valid_k && s_req_high_d;
	wire accept_idle_w = s_req_valid_i && st_idle_main_g && (s_req_high_c || (!ctrl_inv_valid_sfl_root && !flush_sfl_root));
	wire accept_fla_w  = accept_fl_high_w0 && st_fl_main_g[0];
	wire accept_flb0_w = accept_fl_high_w0 && st_fl_main_g[1];
	wire accept_flb1_w = accept_fl_high_w1 && st_fl_main_g[2];
	wire accept_fls_w  = accept_fl_high_w1 && st_fl_main_g[3];
	assign accept_main_w = accept_idle_w || accept_fls_w;
	genvar gi_sfl;
	generate
		for (gi_sfl = 0; gi_sfl < 48; gi_sfl = gi_sfl + 1) begin : g_sfl_buf
			assign start_fl_g[gi_sfl] = ((gi_sfl < 24) ? st_idle_c[gi_sfl % N_GRP] : st_idle_c_b[gi_sfl % N_GRP]) &&
			                            !(s_req_valid_sfl[gi_sfl >> 2] && (s_req_high_sfl[gi_sfl >> 3] || (!ctrl_inv_valid_sfl_v[gi_sfl >> 3] && !flush_sfl_v[gi_sfl >> 3]))) &&
			                            ((ctrl_inv_valid_sfl_v[gi_sfl >> 3] && !inv_active_c_v[gi_sfl >> 3]) || flush_sfl_v[gi_sfl >> 3]);
		end
	endgenerate
	wire [27:0] accept_idle_w_b;
	wire [15:0] by_rsp_go_g;
	wire [15:0] fl_evict_go_g;
`ifdef SYNTH_KINTEX7
	genvar gi_aiw;
	generate
		for (gi_aiw = 0; gi_aiw < 28; gi_aiw = gi_aiw + 1) begin : g_aiw_buf
			if (gi_aiw < 10) begin : g_aiw_lo
				(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'h80808088)) u_aiw (
					.I0(s_req_valid_i), .I1(st_idle_main_g), .I2(s_req_high_c),
					.I3(ctrl_inv_valid), .I4(flush), .O(accept_idle_w_b[gi_aiw])
				);
			end else if (gi_aiw < 16) begin : g_aiw_mid
				(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'h80808088)) u_aiw (
					.I0(s_req_valid_h), .I1(st_idle_main_g), .I2(s_req_high_d),
					.I3(ctrl_inv_valid_sfl), .I4(flush_sfl), .O(accept_idle_w_b[gi_aiw])
				);
			end else if (gi_aiw < 20) begin : g_aiw_hi0
				(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'h80808088)) u_aiw (
					.I0(s_req_valid_h), .I1(st_idle_main_g_b), .I2(s_req_high_b),
					.I3(ctrl_inv_valid_sfl), .I4(flush_sfl), .O(accept_idle_w_b[gi_aiw])
				);
			end else begin : g_aiw_hi1
				(* DONT_TOUCH = "TRUE" *) LUT5 #(.INIT(32'h80808088)) u_aiw (
					.I0(s_req_valid_l), .I1(st_idle_main_g_b), .I2(s_req_high_c),
					.I3(ctrl_inv_valid_sfl_root), .I4(flush_sfl_root), .O(accept_idle_w_b[gi_aiw])
				);
			end
			if (gi_aiw < 8) begin : g_lo
				(* DONT_TOUCH = "TRUE" *) LUT3 #(.INIT(8'h82)) u_brg (
					.I0(m_rsp_valid_q), .I1(m_rsp_write_q), .I2(req_write), .O(by_rsp_go_g[gi_aiw])
				);
				(* DONT_TOUCH = "TRUE" *) LUT2 #(.INIT(4'h8)) u_feg (
					.I0(flush_in_range_r), .I1(inv_clean_r), .O(fl_evict_go_g[gi_aiw])
				);
			end else if (gi_aiw < 16) begin : g_hi
				(* DONT_TOUCH = "TRUE" *) LUT3 #(.INIT(8'h82)) u_brg (
					.I0(m_rsp_valid_qb), .I1(m_rsp_write_qb), .I2(req_write), .O(by_rsp_go_g[gi_aiw])
				);
				(* DONT_TOUCH = "TRUE" *) LUT2 #(.INIT(4'h8)) u_feg (
					.I0(flush_in_range_rb), .I1(inv_clean_rb), .O(fl_evict_go_g[gi_aiw])
				);
			end
		end
	endgenerate
`else
	assign accept_idle_w_b = {28{accept_idle_w}};
	assign by_rsp_go_g = {16{m_rsp_valid_q && (m_rsp_write_q == req_write)}};
	assign fl_evict_go_g = {16{flush_in_range_r && inv_clean_r}};
`endif
	wire [15:0] wp_lk_go_g;
`ifdef SYNTH_KINTEX7
	genvar gi_wlk;
	generate
		for (gi_wlk = 0; gi_wlk < 16; gi_wlk = gi_wlk + 1) begin : g_wlk_buf
			(* DONT_TOUCH = "TRUE" *) LUT3 #(.INIT(8'h40)) u_wlk (
				.I0(req_nc_m[23 - (gi_wlk % 8)]), .I1(hit_r_m[23 - (gi_wlk % 8)]), .I2(req_write_m[23 - (gi_wlk % 8)]), .O(wp_lk_go_g[gi_wlk])
			);
		end
	endgenerate
`else
	assign wp_lk_go_g = {16{!req_nc_m[23] && hit_r_m[23] && req_write_m[23]}};
`endif
	wire [31:0] accept_fls_w_b;
`ifdef SYNTH_KINTEX7
	genvar gi_afw;
	generate
		for (gi_afw = 0; gi_afw < 32; gi_afw = gi_afw + 1) begin : g_afw_buf
			if (gi_afw < 8) begin : g_0
				(* DONT_TOUCH = "TRUE" *) LUT3 #(.INIT(8'h80)) u_afw (.I0(s_req_valid_k), .I1(s_req_high_b), .I2(st_fl_main_g[3]), .O(accept_fls_w_b[gi_afw]));
			end else if (gi_afw < 16) begin : g_1
				(* DONT_TOUCH = "TRUE" *) LUT3 #(.INIT(8'h80)) u_afw (.I0(s_req_valid_l), .I1(s_req_high_d), .I2(st_fl_main_g[3]), .O(accept_fls_w_b[gi_afw]));
			end else if (gi_afw < 24) begin : g_2
				(* DONT_TOUCH = "TRUE" *) LUT3 #(.INIT(8'h80)) u_afw (.I0(s_req_valid_m), .I1(s_req_high_e), .I2(st_fl_main_g[2]), .O(accept_fls_w_b[gi_afw]));
			end else begin : g_3
				(* DONT_TOUCH = "TRUE" *) LUT3 #(.INIT(8'h80)) u_afw (.I0(s_req_valid_n), .I1(s_req_high_f), .I2(st_fl_main_g[1]), .O(accept_fls_w_b[gi_afw]));
			end
		end
	endgenerate
`else
	assign accept_fls_w_b = {32{accept_fls_w}};
`endif

	assign s_req_ready = (state_c == S_IDLE && ((!ctrl_inv_valid && !flush) || s_req_high)) ||
	                     (state_c == S_FLUSH_STEP && s_req_high);
	assign idle = (state_c == S_IDLE);

	/* Pipelined capture of incoming request metadata (port_fo <= 3, FF FO <= 15) */
	always @(posedge clk or posedge l2_rst_high) begin : p_req_cap
		if (l2_rst_high) begin
			s_req_line_q0 <= {LA_W{1'b0}};
			s_req_line_q1 <= {LA_W{1'b0}};
			s_req_user_q0 <= {UW{1'b0}};
			s_req_user_q1 <= {UW{1'b0}};
			req_write     <= 1'b0;
			req_write_a   <= 1'b0;
			req_write_b   <= 1'b0;
			req_write_b2  <= 1'b0;
			req_line      <= {LA_W{1'b0}};
			req_tag_ca    <= {TAG_W{1'b0}};
			req_tag_cb    <= {TAG_W{1'b0}};
			req_tag_wa    <= {TAG_W{1'b0}};
			req_tag_wb    <= {TAG_W{1'b0}};
			req_user      <= {UW{1'b0}};
			req_id        <= 1'b0;
			req_nc        <= 1'b0;
			req_nc_a      <= 1'b0;
			req_nc_b1     <= 1'b0;
			req_nc_b2     <= 1'b0;
			req_nc_b3     <= 1'b0;
			req_nc_b4     <= 1'b0;
			req_high      <= 1'b0;
		end else begin
			s_req_line_q0 <= s_req_line;
			s_req_line_q1 <= s_req_line_q0;
			s_req_user_q0 <= s_req_user;
			s_req_user_q1 <= s_req_user_q0;
			if (st_idle_fl_c[2]) begin
				req_write   <= s_req_write;
				req_write_a <= s_req_write;
				req_write_b  <= s_req_write;
				req_write_b2 <= s_req_write;
				req_nc    <= s_req_nc;
				req_nc_a  <= s_req_nc;
				req_nc_b1 <= s_req_nc;
				req_nc_b2 <= s_req_nc;
				req_nc_b3 <= s_req_nc;
				req_nc_b4 <= s_req_nc;
				req_id    <= s_req_id;
				req_high  <= s_req_high;
			end
			if (rw_p1_c[0])  req_line[6:0]          <= s_req_line_q1[6:0];
			if (rw_p1_c[1])  req_line[13:7]         <= s_req_line_q1[13:7];
			if (rw_p1_c[2])  req_line[19:14]        <= s_req_line_q1[19:14];
			if (rw_p1_c[3])  req_line[LA_W-1:20]    <= s_req_line_q1[LA_W-1:20];
			if (rw_p1_c[4])  req_tag_ca[8:0]        <= s_req_line_q1[SET_W +: 9];
			if (rw_p1_c[5])  req_tag_ca[TAG_W-1:9]  <= s_req_line_q1[LA_W-1:SET_W+9];
			if (rw_p1_c[10]) req_tag_cb[8:0]        <= s_req_line_q1[SET_W +: 9];
			if (rw_p1_c[7])  req_tag_cb[TAG_W-1:9]  <= s_req_line_q1[LA_W-1:SET_W+9];
			if (rw_p1_c[8])  req_user[10:0]         <= s_req_user_q1[10:0];
			if (rw_p1_c[9])  req_user[UW-1:11]      <= s_req_user_q1[UW-1:11];
			if (rw_p2_c[4])  req_tag_wa[5:0]        <= req_line[SET_W +: 6];
			if (rw_p2_c[5])  req_tag_wb[5:0]        <= req_line[SET_W +: 6];
			if (rw_p2_c[6])  req_tag_wa[TAG_W-1:6]  <= req_line[LA_W-1:SET_W+6];
			if (rw_p2_c[7])  req_tag_wb[TAG_W-1:6]  <= req_line[LA_W-1:SET_W+6];
		end
	end

	/* Flush/invalidate descriptor capture (zero primary s_req_valid fanout) */
	always @(posedge clk or posedge l2_rst_high) begin : p_inv_cap
		if (l2_rst_high) begin
			inv_clean_r  <= 1'b0;
			inv_clean_rb <= 1'b0;
			inv_clean_rc <= 1'b0;
			inv_clean_rd <= 1'b0;
			inv_clean_re <= 1'b0;
			inv_range_r  <= 1'b0;
			inv_base_r   <= {LA_W{1'b0}};
			inv_limit_r  <= {LA_W{1'b0}};
		end else begin
			if (start_fl_g[0]) begin
				inv_clean_r  <= ctrl_inv_valid ? ctrl_inv_clean : 1'b1;
				inv_clean_rb <= ctrl_inv_valid ? ctrl_inv_clean : 1'b1;
				inv_clean_rc <= ctrl_inv_valid ? ctrl_inv_clean : 1'b1;
				inv_clean_rd <= ctrl_inv_valid ? ctrl_inv_clean : 1'b1;
				inv_clean_re <= ctrl_inv_valid ? ctrl_inv_clean : 1'b1;
				inv_range_r  <= ctrl_inv_valid ? ctrl_inv_range : 1'b0;
			end
			if (st_idle_inv_c[0]) inv_base_r[8:0]        <= ctrl_inv_base[8:0];
			if (st_idle_inv_c[1]) inv_base_r[17:9]       <= ctrl_inv_base[17:9];
			if (st_idle_inv_c[2]) inv_base_r[LA_W-1:18]  <= ctrl_inv_base[LA_W-1:18];
			if (st_idle_inv_c[3]) inv_limit_r[8:0]       <= ctrl_inv_limit[8:0];
			if (st_idle_inv_c[4]) inv_limit_r[17:9]      <= ctrl_inv_limit[17:9];
			if (st_idle_inv_c[5]) inv_limit_r[LA_W-1:18] <= ctrl_inv_limit[LA_W-1:18];
		end
	end

	/* Sliced s_rsp_user (<= 7 FFs per control copy) */
	genvar gu;
	generate
		for (gu = 0; gu < N_UCH; gu = gu + 1) begin : g_rsp_u
			localparam integer U0 = gu * UW_CH;
			localparam integer WU = (U0 + UW_CH <= UW) ? UW_CH : (UW - U0);
			always @(posedge clk or posedge l2_rst_high) begin
				if (l2_rst_high) begin
					s_rsp_user[U0 +: WU] <= {WU{1'b0}};
				end else if (st_lk_rsp_u[gu] || st_wc_p1_u[gu]) begin
					s_rsp_user[U0 +: WU] <= req_user[U0 +: WU];
				end else if (st_by_u[gu] && by_rsp_go_g[0]) begin
					s_rsp_user[U0 +: WU] <= m_rsp_user_q[U0 +: WU];
				end
			end
		end
	endgenerate

	/* Sliced m_req_line, m_req_user, m_req_key, m_req_write, m_req_id (FO <= 13) */
	wire [LA_W-1:0] evict_line_bus = {victim_tag_r, req_set};
	always @(posedge clk or posedge l2_rst_high) begin
		if (l2_rst_high) begin
			m_req_line  <= {LA_W{1'b0}};
			m_req_user  <= {UW{1'b0}};
			m_req_key   <= 8'd0;
			m_req_write <= 1'b0;
			m_req_id    <= 1'b0;
		end else begin
			if (st_lk_m[0]) begin
				if (req_nc_m[0])
					m_req_line[5:0] <= req_line[5:0];
				else if (!hit_r_m[0])
					m_req_line[5:0] <= victim_dirty_ctl[0] ? evict_line_bus[5:0] : req_line[5:0];
			end else if (ev_m_go_q[0]) begin
				m_req_line[5:0] <= req_line[5:0];
			end else if (st_fr_m[0]) begin
				m_req_line[5:0] <= flush_line_addr_r[5:0];
			end

			if (st_lk_m[1]) begin
				if (req_nc_m[1])
					m_req_line[11:6] <= req_line[11:6];
				else if (!hit_r_m[1])
					m_req_line[11:6] <= victim_dirty_ctl[1] ? evict_line_bus[11:6] : req_line[11:6];
			end else if (ev_m_go_q[1]) begin
				m_req_line[11:6] <= req_line[11:6];
			end else if (st_fr_m[1]) begin
				m_req_line[11:6] <= flush_line_addr_r[11:6];
			end

			if (st_lk_m[2]) begin
				if (req_nc_m[2])
					m_req_line[17:12] <= req_line[17:12];
				else if (!hit_r_m[2])
					m_req_line[17:12] <= victim_dirty_ctl[2] ? evict_line_bus[17:12] : req_line[17:12];
			end else if (ev_m_go_q[2]) begin
				m_req_line[17:12] <= req_line[17:12];
			end else if (st_fr_m[2]) begin
				m_req_line[17:12] <= flush_line_addr_r[17:12];
			end

			if (st_lk_m[3]) begin
				if (req_nc_m[3])
					m_req_line[21:18] <= req_line[21:18];
				else if (!hit_r_m[3])
					m_req_line[21:18] <= victim_dirty_ctl[3] ? evict_line_bus[21:18] : req_line[21:18];
			end else if (ev_m_go_q[3]) begin
				m_req_line[21:18] <= req_line[21:18];
			end else if (st_fr_m[3]) begin
				m_req_line[21:18] <= flush_line_addr_r[21:18];
			end

			if (st_lk_m[9]) begin
				if (req_nc_m[9])
					m_req_line[LA_W-1:22] <= req_line[LA_W-1:22];
				else if (!hit_r_m[9])
					m_req_line[LA_W-1:22] <= victim_dirty_ctl[11] ? evict_line_bus[LA_W-1:22] : req_line[LA_W-1:22];
			end else if (ev_m_go_q[8]) begin
				m_req_line[LA_W-1:22] <= req_line[LA_W-1:22];
			end else if (st_fr_m[8]) begin
				m_req_line[LA_W-1:22] <= flush_line_addr_r[LA_W-1:22];
			end

			if (st_lk_m[4]) begin
				if (req_nc_m[4])
					m_req_user[6:0] <= req_user[6:0];
				else if (!hit_r_m[4])
					m_req_user[6:0] <= victim_dirty_ctl[4] ? 7'd0 : req_user[6:0];
			end else if (ev_m_go_q[4]) begin
				m_req_user[6:0] <= req_user[6:0];
			end else if (st_fr_m[4]) begin
				m_req_user[6:0] <= 7'd0;
			end

			if (st_lk_m[5]) begin
				if (req_nc_m[5])
					m_req_user[13:7] <= req_user[13:7];
				else if (!hit_r_m[5])
					m_req_user[13:7] <= victim_dirty_ctl[5] ? 7'd0 : req_user[13:7];
			end else if (ev_m_go_q[5]) begin
				m_req_user[13:7] <= req_user[13:7];
			end else if (st_fr_m[5]) begin
				m_req_user[13:7] <= 7'd0;
			end

			if (st_lk_m[6]) begin
				if (req_nc_m[6])
					m_req_user[UW-1:14] <= req_user[UW-1:14];
				else if (!hit_r_m[6])
					m_req_user[UW-1:14] <= victim_dirty_ctl[6] ? {(UW-14){1'b0}} : req_user[UW-1:14];
			end else if (ev_m_go_q[5]) begin
				m_req_user[UW-1:14] <= req_user[UW-1:14];
			end else if (st_fr_m[6]) begin
				m_req_user[UW-1:14] <= {(UW-14){1'b0}};
			end

			if (st_lk_m[7]) begin
				m_req_key[5:0] <= req_nc_m[7] ? req_user[13:8] : (victim_dirty_ctl[7] ? 6'h3E : req_user[13:8]);
			end else if (ev_m_go_q[6]) begin
				m_req_key[5:0] <= req_user[13:8];
			end else if (st_fr_m[7]) begin
				m_req_key[5:0] <= 6'h3E;
			end

			if (st_lk_m[8]) begin
				m_req_key[7:6] <= req_nc_m[8] ? req_user[15:14] : (victim_dirty_ctl[8] ? 2'b11 : req_user[15:14]);
				m_req_write    <= req_nc_m[8] ? req_write_m[8] : victim_dirty_ctl[8];
				m_req_id       <= req_id;
			end else if (ev_m_go_q[6]) begin
				m_req_key[7:6] <= req_user[15:14];
				m_req_write    <= 1'b0;
				m_req_id       <= req_id;
			end else if (st_fr_m[9]) begin
				m_req_key[7:6] <= 2'b11;
				m_req_write    <= 1'b1;
				m_req_id       <= 1'b0;
			end
		end
	end

	/* Replicated slice-tree enable registers (fanout <= 14 everywhere, 1-hot pulse driven) */
	integer gi, gj, gk;
	always @(posedge clk or posedge l2_rst_high) begin
		if (l2_rst_high) begin
			st_idle_c     <= {N_GRP{1'b1}};
			st_idle_c_b   <= {N_GRP{1'b1}};
			st_flush_c    <= {N_GRP{1'b0}};
			st_fl_mux_g   <= 8'd0;
			st_by_ret_g   <= {N_GRP{1'b0}};
			st_idle_fl_c  <= 3'h7;
			st_idle_inv_c <= 6'b111111;
			cap_wdata_g   <= {N_GRP{1'b0}};
			cap_wdata_s   <= {NSL{1'b0}};
			fl_is_max_g   <= 2'b00;
			st_lookup_gr  <= {N_GRP{1'b0}};
			st_lookup_gm  <= {N_GRP{1'b0}};
			st_lookup_gb1 <= {N_GRP{1'b0}};
			st_lookup_gb2 <= {N_GRP{1'b0}};
			st_lookup_gp  <= {N_GRP{1'b0}};
			st_lookup_sr  <= {NSL{1'b0}};
			st_lookup_sm  <= {NSL{1'b0}};
			st_lookup_sb1 <= {NSL{1'b0}};
			st_lookup_sb2 <= {NSL{1'b0}};
			st_lookup_sp  <= {NSL{1'b0}};
			st_wcommit_g  <= {N_GRP{1'b0}};
			st_wcommit_s  <= {NSL{1'b0}};
			st_fread_g    <= {N_GRP{1'b0}};
			st_fread_s    <= {NSL{1'b0}};
			st_req_hold_g <= {N_GRP{1'b0}};
			st_req_hold_s <= {NSL{1'b0}};
			st_rf_wait_g  <= {N_GRP{1'b0}};
			st_rf_wait_s  <= {NSL{1'b0}};
			st_rf_wait_q  <= 4'd0;
			st_fr_q       <= 4'd0;
			st_lk_w       <= {WAYS{1'b0}};
			rf_m_go_r     <= {WAYS{1'b0}};
			rf_err_r      <= 2'b00;
			st_lk_plru    <= 1'b0;
			rf_m_go_plru_lo <= 1'b0;
			rf_m_go_plru_hi <= 1'b0;
			st_ev_q       <= 9'd0;
			st_fw_q       <= 2'd0;
			st_by_q       <= 1'b0;
			st_lk_m       <= 10'd0;
			req_nc_m      <= 24'd0;
			req_write_m   <= 24'd0;
			req_write_ma1 <= 1'b0;
			req_write_ma2 <= 1'b0;
			req_write_mb  <= 1'b0;
			req_write_mc  <= 1'b0;
			hit_r_m       <= 24'd0;
			hit_a         <= 1'b0;
			hit_b         <= 1'b0;
			st_fr_m       <= 10'd0;
			st_evw_m      <= 10'd0;
			saved_fl_c    <= 24'd0;
			st_lk_rsp_u   <= {N_UCH{1'b0}};
			st_wc_p1_u    <= {N_UCH{1'b0}};
			st_by_u       <= {N_UCH{1'b0}};
			st_fl_sd_q    <= 2'd0;
			st_lk_meta_c  <= 4'd0;
			st_lk_vtag_c  <= 3'd0;
			st_frw_p0_c   <= 2'd0;
			st_frw_p4_c   <= 4'd0;
			set_has_dirty_ctl <= 24'd0;
			inv_active_c  <= 1'b0;
			lk_ret_idle_g <= {N_GRP{1'b0}};
			victim_dirty_be  <= {N_GRP{1'b0}};
			victim_dirty_ctl <= 24'd0;
			m_be_lk_g     <= {(2*N_GRP){1'b0}};
			m_be_fr_g     <= {(2*N_GRP){1'b0}};
			for (gi = 0; gi < 6; gi = gi + 1)
				vway_c[gi] <= {WAY_W{1'b0}};
			for (gi = 0; gi < 8; gi = gi + 1) begin
				avw_q[gi]   <= 2'd0;
				vway_tq[gi] <= 2'd0;
			end
			way_hit_r     <= {WAYS{1'b0}};
			way_vd_r      <= {WAYS{1'b0}};
			vd_r_a        <= 1'b0;
			vd_r_b        <= 1'b0;
			vd_r_c        <= 1'b0;
			plru_lk_hit_s <= 15'd0;
			meta_wr_all_g <= 8'd0;
			req_nc_g      <= {N_GRP{1'b0}};
			req_nc_s      <= {NSL{1'b0}};
			req_write_g   <= {N_GRP{1'b0}};
			req_write_g2  <= {N_GRP{1'b0}};
			req_write_s   <= {NSL{1'b0}};
			req_write_s2  <= {NSL{1'b0}};
			hit_g         <= {N_GRP{1'b0}};
			hit_s         <= {NSL{1'b0}};
			victim_dirty_g <= {N_GRP{1'b0}};
			victim_dirty_s <= {NSL{1'b0}};
			hit_way_g     <= {(N_GRP*WAY_W){1'b0}};
			hit_way_s_lo  <= {(NSL*WAY_W){1'b0}};
			hit_way_s_hi  <= {(NSL*WAY_W){1'b0}};
			evict_way_g   <= {(N_GRP*WAY_W){1'b0}};
			evict_way_g_hi <= {(N_GRP*WAY_W){1'b0}};
			evict_way_s_lo <= {(NSL*WAY_W){1'b0}};
			evict_way_s_hi <= {(NSL*WAY_W){1'b0}};
			for (gi = 0; gi < 2; gi = gi + 1) begin
				req_set_l1[gi]  <= {SET_W{1'b0}};
				flush_set_c[gi] <= {SET_W{1'b0}};
			end
			rw_p1_c    <= 11'd0;
			rw_p2_c    <= 8'd0;
			rw_p3_c    <= 1'b0;
			rw_p4_c    <= 4'd0;
			rw_p5_c    <= 4'd0;
			rw_p6_c    <= 9'd0;
			rw_p7_c    <= 14'd0;
			rw_p8_c    <= 7'd0;
			rw_p9_c    <= 4'd0;
			st_lk_tq_c <= 8'd0;
			fs_p8_c    <= 8'd0;
			state_lk_q    <= 8'd0;
			state_wc1_q   <= 3'd0;
			state_flrd_q  <= 3'd0;
			st_idle_fl_s_unused <= 1'b0;
			lk_we_w <= {WAYS{1'b0}};
			meta_req_write <= {WAYS{1'b0}};
			for (gi = 0; gi < WAYS; gi = gi + 1) begin
				bram_we_b[gi]    <= {NB_RAM{1'b0}};
				lk_we_way[gi]    <= {N_BGRP{1'b0}};
				rf_we_way[gi]    <= {N_BGRP{1'b0}};
				tag_we_lo0_r[gi] <= 1'b0;
				tag_we_lo1_r[gi] <= 1'b0;
				tag_we_hi0_r[gi] <= 1'b0;
				tag_we_hi1_r[gi] <= 1'b0;
				dirty_wr_en[gi]  <= 1'b0;
				dirty_wr_val[gi] <= 1'b0;
				way_v_set_g[gi]  <= {N_VBG{1'b0}};
				way_v_clr_g[gi]  <= {N_VBG{1'b0}};
			end
			plru_wr_en_lo_r <= 1'b0;
			plru_wr_en_hi_r <= 1'b0;
			plru_wr_data_r  <= 15'd0;
		end else begin
			/* Default clear single-cycle write pulses */
			for (gi = 0; gi < WAYS; gi = gi + 1) begin
				bram_we_b[gi]    <= {NB_RAM{1'b0}};
				tag_we_lo0_r[gi] <= 1'b0;
				tag_we_lo1_r[gi] <= 1'b0;
				tag_we_hi0_r[gi] <= 1'b0;
				tag_we_hi1_r[gi] <= 1'b0;
				dirty_wr_en[gi]  <= 1'b0;
				way_v_set_g[gi]  <= {N_VBG{1'b0}};
				way_v_clr_g[gi]  <= {N_VBG{1'b0}};
			end
			plru_wr_en_lo_r <= 1'b0;
			plru_wr_en_hi_r <= 1'b0;
			meta_wr_all_g   <= 8'd0;
			rf_m_go_r       <= {WAYS{1'b0}};
			rf_err_r        <= 2'b00;
			rf_m_go_plru_lo <= 1'b0;
			rf_m_go_plru_hi <= 1'b0;
			st_evw_m        <= 10'd0;
			if (!ctrl_inv_valid)
				inv_active_c <= 1'b0;

			/* Stage refill write pulses by 1 cycle to align with bram_wdata_*2_r */
			if (rf_m_go_q[0] && !m_rsp_error_q) begin
				rf_m_go_r[(WAYS/2)-1:0] <= {(WAYS/2){1'b1}};
				rf_m_go_plru_lo         <= 1'b1;
				rf_m_go_plru_hi         <= 1'b1;
			end
			if (rf_m_go_q[1] && !m_rsp_error_q)
				rf_m_go_r[WAYS-1:(WAYS/2)] <= {(WAYS - WAYS/2){1'b1}};
			if (rf_m_go_q[0] && m_rsp_error_q)
				rf_err_r[0] <= 1'b1;
			if (rf_m_go_q[1] && m_rsp_error_q)
				rf_err_r[1] <= 1'b1;
			if (ev_m_go_q[7]) st_evw_m[3:0] <= 4'hF;

			/* Unconditional fanout of slice FFs (zero shared enable trees) */
			for (gi = 0; gi < WAYS; gi = gi + 1) begin
				lk_we_way[gi] <= {N_BGRP{lk_we_w[gi]}};
				rf_we_way[gi] <= {N_BGRP{meta_vic_match_b[gi]}};
			end
			for (gi = 0; gi < NSL; gi = gi + 1) begin
				req_nc_s[gi]       <= req_nc_g[gi >> 3];
				req_write_s[gi]    <= req_write_g[gi >> 3];
				req_write_s2[gi]   <= req_write_g2[gi >> 3];
				hit_s[gi]          <= hit_g[gi >> 3];
				victim_dirty_s[gi] <= victim_dirty_g[gi >> 3];
				hit_way_s_lo[gi*WAY_W +: WAY_W]   <= hit_way_g[(gi >> 3)*WAY_W +: WAY_W];
				hit_way_s_hi[gi*WAY_W +: WAY_W]   <= hit_way_g[(gi >> 3)*WAY_W +: WAY_W];
				evict_way_s_lo[gi*WAY_W +: WAY_W] <= evict_way_g[(gi >> 3)*WAY_W +: WAY_W];
				evict_way_s_hi[gi*WAY_W +: WAY_W] <= evict_way_g_hi[(gi >> 3)*WAY_W +: WAY_W];
				st_lookup_sr[gi]   <= st_lookup_gr[gi >> 3];
				st_lookup_sm[gi]   <= st_lookup_gm[gi >> 3];
				st_lookup_sb1[gi]  <= st_lookup_gb1[gi >> 3];
				st_lookup_sb2[gi]  <= st_lookup_gb2[gi >> 3];
				st_lookup_sp[gi]   <= st_lookup_gp[gi >> 3];
				st_wcommit_s[gi]   <= st_wcommit_g[gi >> 3];
				st_fread_s[gi]     <= st_fread_g[gi >> 3];
				st_req_hold_s[gi]  <= st_req_hold_g[gi >> 3];
				st_rf_wait_s[gi]   <= st_rf_wait_g[gi >> 3];
				cap_wdata_s[gi]    <= cap_wdata_g[gi >> 3];
			end

			/* Replicated capture flags (3 bits total, 1 per target group) */
			for (gi = 0; gi < 3; gi = gi + 1) begin
				if (accept_idle_fl_g[(gi == 2) ? 3 : gi])
					st_idle_fl_c[gi] <= 1'b0;
				else if (st_wcommit_g[(gi == 2) ? 3 : gi] ||
				         (st_lookup_gb2[(gi == 2) ? 3 : gi] && lk_ret_idle_g[(gi == 2) ? 3 : gi]) ||
				         st_by_ret_g[(gi == 2) ? 3 : gi] || st_idle_c[(gi == 2) ? 3 : gi] ||
				         st_flush_c[(gi == 2) ? 3 : gi])
					st_idle_fl_c[gi] <= 1'b1;
			end

			/* BRAM/metadata write enables driven per way x bank group (<= 8 loads/gate) */
			for (gi = 0; gi < WAYS; gi = gi + 1) begin
				for (gj = 0; gj < NB_RAM; gj = gj + 1) begin
					if ((st_lk_w[gi] && lk_we_way[gi][gj >> 3]) ||
					    (rf_m_go_r[gi] && rf_we_way[gi][gj >> 3]))
						bram_we_b[gi][gj] <= 1'b1;
				end
				if (rf_m_go_r[gi] && rf_we_way[gi][0]) begin
					tag_we_lo0_r[gi] <= 1'b1;
					tag_we_lo1_r[gi] <= 1'b1;
					tag_we_hi0_r[gi] <= 1'b1;
					tag_we_hi1_r[gi] <= 1'b1;
				end
				if (st_lk_w[gi] && meta_lk_dirty[gi]) begin
					dirty_wr_en[gi]  <= 1'b1;
					dirty_wr_val[gi] <= 1'b1;
				end else if (st_evw_m[gi >> 2] && meta_vic_match[gi]) begin
					dirty_wr_en[gi]  <= 1'b1;
					dirty_wr_val[gi] <= 1'b0;
				end else if (rf_m_go_r[gi] && meta_vic_match[gi]) begin
					dirty_wr_en[gi]  <= 1'b1;
					dirty_wr_val[gi] <= meta_req_write[gi];
					way_v_set_g[gi]  <= {N_VBG{1'b1}};
				end else if (rf_err_r[gi >> 3] && meta_vic_match[gi]) begin
					dirty_wr_en[gi]  <= 1'b1;
					dirty_wr_val[gi] <= 1'b0;
					way_v_clr_g[gi]  <= {N_VBG{1'b1}};
				end else if (fw_m_go_q[gi >> 3] && meta_vic_match[gi]) begin
					dirty_wr_en[gi]  <= 1'b1;
					dirty_wr_val[gi] <= 1'b0;
					way_v_clr_g[gi]  <= {N_VBG{1'b1}};
				end else if (fr_m_go_q[gi >> 2] && meta_vic_match[gi]) begin
					dirty_wr_en[gi]  <= 1'b1;
					dirty_wr_val[gi] <= 1'b0;
					way_v_clr_g[gi]  <= {N_VBG{1'b1}};
				end else if (meta_wr_all_g[gi >> 1]) begin
					dirty_wr_en[gi]  <= 1'b1;
					dirty_wr_val[gi] <= 1'b0;
					way_v_clr_g[gi]  <= {N_VBG{1'b1}};
				end
			end

			if (st_lk_plru && plru_lk_hit_s[0]) begin
				plru_wr_en_lo_r <= 1'b1;
				plru_wr_data_r[7:0] <= plru_out_tree[7:0];
			end else if (rf_m_go_plru_lo) begin
				plru_wr_en_lo_r <= 1'b1;
				plru_wr_data_r[7:0] <= plru_out_tree[7:0];
			end
			if (st_lk_plru && plru_lk_hit_s[8]) begin
				plru_wr_en_hi_r <= 1'b1;
				plru_wr_data_r[14:8] <= plru_out_tree[14:8];
			end else if (rf_m_go_plru_hi) begin
				plru_wr_en_hi_r <= 1'b1;
				plru_wr_data_r[14:8] <= plru_out_tree[14:8];
			end

			/* Default clear transient group flags */
			st_lookup_gr  <= {N_GRP{1'b0}};
			st_lookup_gm  <= {N_GRP{1'b0}};
			st_lookup_gb1 <= {N_GRP{1'b0}};
			st_lookup_gb2 <= {N_GRP{1'b0}};
			st_lookup_gp  <= {N_GRP{1'b0}};
			st_wcommit_g  <= {N_GRP{1'b0}};
			st_fread_g    <= {N_GRP{1'b0}};
			st_by_ret_g   <= {N_GRP{1'b0}};
			cap_wdata_g   <= {N_GRP{1'b0}};
			st_lk_w       <= {WAYS{1'b0}};
			st_lk_plru    <= 1'b0;
			st_lk_m       <= 10'd0;
			st_lk_rsp_u   <= {N_UCH{1'b0}};
			st_wc_p1_u    <= {N_UCH{1'b0}};
			st_fl_sd_q    <= 2'd0;
			st_lk_meta_c  <= 4'd0;
			st_lk_vtag_c  <= 3'd0;
			st_frw_p0_c   <= 2'd0;
			st_frw_p4_c   <= 4'd0;
			m_be_lk_g     <= {(2*N_GRP){1'b0}};
			m_be_fr_g     <= {(2*N_GRP){1'b0}};
			rw_p1_c       <= 11'd0;
			rw_p2_c       <= 8'd0;
			rw_p3_c       <= 1'b0;
			rw_p4_c       <= 4'd0;
			rw_p5_c       <= 4'd0;
			rw_p6_c       <= 9'd0;
			rw_p7_c       <= 14'd0;
			rw_p8_c       <= 7'd0;
			rw_p9_c       <= 4'd0;
			st_lk_tq_c    <= 8'd0;
			fs_p8_c       <= 8'd0;
			state_lk_q    <= 8'd0;
			state_wc1_q   <= 3'd0;
			state_flrd_q  <= 3'd0;

			if (st_idle_fl_c[0]) req_set_l1[0] <= s_req_line[SET_W-1:0];
			if (st_idle_fl_c[1]) req_set_l1[1] <= s_req_line[SET_W-1:0];
			if (st_idle_c[0])    flush_set_c[0] <= {SET_W{1'b0}};
			if (st_idle_c[1])    flush_set_c[1] <= {SET_W{1'b0}};

			for (gi = 0; gi < N_GRP; gi = gi + 1) begin
				if (accept_idle_fl_g[gi >> 1]) begin
					st_idle_c[gi]   <= 1'b0; st_idle_c_b[gi] <= 1'b0;
					st_flush_c[gi]  <= 1'b0;
					if (st_flush_c[gi]) begin
						saved_fl_c[gi] <= 1'b1;
						if (N_GRP <= 4) begin
							saved_fl_c[4 + gi] <= 1'b1;
							saved_fl_c[8 + gi] <= 1'b1;
							saved_fl_c[12 + gi] <= 1'b1;
							saved_fl_c[16 + gi] <= 1'b1;
							saved_fl_c[20 + gi] <= 1'b1;
						end
					end
				end else if (fs_p7_c[gi >> 1]) begin
					if (set_has_dirty_ctl[gi >> 2])
						st_flush_c[gi] <= 1'b0;
					else
						meta_wr_all_g[gi] <= 1'b1;
				end else if (fs_p8_c[gi] && fl_is_max_g[gi >> 2]) begin
					st_flush_c[gi]  <= 1'b0;
					st_idle_c[gi]   <= 1'b1; st_idle_c_b[gi] <= 1'b1;
				end
			end
			for (gi = 0; gi < 8; gi = gi + 1) begin
				if (accept_idle_fl_g[gi >> 1])
					st_fl_mux_g[gi] <= 1'b0;
				else if (!fs_p7_c[gi >> 1] && fs_p8_c[gi] && fl_is_max_g[gi >> 2])
					st_fl_mux_g[gi] <= 1'b0;
			end

			if (start_fl_g[1]) begin
				for (gi = 0; gi < 4; gi = gi + 1) begin
					st_idle_c[gi]   <= 1'b0; st_idle_c_b[gi] <= 1'b0;
					st_flush_c[gi]  <= 1'b1;
					st_fl_mux_g[gi] <= 1'b1;
				end
			end
			if (start_fl_g[2]) begin
				for (gi = 4; gi < N_GRP; gi = gi + 1) begin
					st_idle_c[gi]   <= 1'b0; st_idle_c_b[gi] <= 1'b0;
					st_flush_c[gi]  <= 1'b1;
				end
				st_fl_mux_g[7:4] <= 4'hF;
			end
			if (start_fl_g[3]) begin
				st_idle_inv_c <= 6'd0;
				inv_active_c  <= 1'b1;
			end

			/* 1-hot pulse chain for S_READ_WAIT (0 -> 9 -> state_lk_q) */
			if (rw_p0_c[0]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi < 4) cap_wdata_g[gi] <= 1'b1;
				rw_p1_c[2:0] <= 3'h7;
			end
			if (rw_p0_c[1]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi >= 4) cap_wdata_g[gi] <= 1'b1;
				rw_p1_c[5:3] <= 3'h7;
			end
			if (rw_p0_c[2]) begin
				lk_we_w[(WAYS/2)-1:0] <= {(WAYS/2){1'b0}};
				rw_p1_c[10:6]         <= 5'h1F;
			end

			if (rw_p1_c[0]) req_nc_g     <= {N_GRP{req_nc_a}};
			if (rw_p1_c[1]) req_write_g  <= {N_GRP{req_write_a}};
			if (rw_p1_c[2]) req_write_g2 <= {N_GRP{req_write_b}};
			if (rw_p1_c[4]) begin
				req_write_ma1 <= req_write_a;
				req_write_ma2 <= req_write_a;
				req_write_mb  <= req_write_b;
				req_write_mc  <= req_write_b;
			end
			if (rw_p1_c[5]) lk_we_w[WAYS-1:(WAYS/2)] <= {(WAYS - WAYS/2){1'b0}};
			if (rw_p1_c[6]) rw_p2_c <= 8'hFF;

			if (rw_p2_c[0]) begin
				req_nc_m[9:0] <= {10{req_nc_b1}};
				rw_p3_c       <= 1'b1;
			end
			if (rw_p2_c[1]) req_nc_m[23:10]    <= {14{req_nc_b2}};
			if (rw_p2_c[2]) req_write_m[9:0]   <= {10{req_write_ma1}};
			if (rw_p2_c[3]) req_write_m[23:10] <= {14{req_write_ma2}};
			if (rw_p2_c[4]) begin
				for (gi = 0; gi < (WAYS / 2); gi = gi + 1)
					meta_req_write[gi] <= req_write_mb;
			end
			if (rw_p2_c[5]) begin
				for (gi = WAYS / 2; gi < WAYS; gi = gi + 1)
					meta_req_write[gi] <= req_write_mc;
			end

			if (rw_p3_c) rw_p4_c <= 4'hF;

			if (rw_p4_c[0]) begin
				way_hit_r[(WAYS/2)-1:0] <= way_hit_w[(WAYS/2)-1:0];
				rw_p5_c                 <= 4'hF;
			end
			if (rw_p4_c[1])
				way_hit_r[WAYS-1:(WAYS/2)] <= way_hit_w[WAYS-1:(WAYS/2)];
			if (rw_p4_c[2]) begin
				for (gi = 0; gi < (WAYS / 2); gi = gi + 1)
					way_vd_r[gi] <= way_valid_r[gi] && way_dirty_r[gi];
			end
			if (rw_p4_c[3]) begin
				for (gi = WAYS / 2; gi < WAYS; gi = gi + 1)
					way_vd_r[gi] <= way_valid_r[gi] && way_dirty_r[gi];
			end

			if (rw_p5_c[0]) begin
				for (gi = 0; gi < (WAYS / 2); gi = gi + 1)
					lk_we_w[gi] <= !req_nc_a && req_write_a && way_hit_r[gi];
			end
			if (rw_p5_c[1]) begin
				for (gi = WAYS / 2; gi < WAYS; gi = gi + 1)
					lk_we_w[gi] <= !req_nc_b3 && req_write_b2 && way_hit_r[gi];
				for (gi = 0; gi < 4; gi = gi + 1)
					vway_tq[gi] <= vway_tq_m;
			end
			if (rw_p5_c[2]) begin
				for (gi = 4; gi < 8; gi = gi + 1)
					vway_tq[gi] <= vway_tq_m;
			end
			if (rw_p5_c[3])
				rw_p6_c <= 9'h1FF;

			if (rw_p6_c[0]) begin
				hit_g  <= {N_GRP{hit}};
				hit_a  <= hit;
				hit_b  <= hit;
				vd_r_a <= way_vd_r[victim_way_idx];
				vd_r_b <= way_vd_r[victim_way_idx];
				vd_r_c <= way_vd_r[victim_way_idx];
			end
			if (rw_p6_c[3]) lk_ret_idle_g  <= {N_GRP{!req_nc_a && hit_lk && !req_write_a}};
			if (rw_p6_c[4]) begin
				for (gi = 0; gi < 3; gi = gi + 1) vway_c[gi] <= victim_way_idx;
			end
			if (rw_p6_c[5]) begin
				for (gi = 3; gi < 6; gi = gi + 1) vway_c[gi] <= victim_way_idx;
			end
			if (rw_p6_c[6]) plru_lk_hit_s[7:0]  <= {8{!req_nc_b4 && hit_plru_lo && !req_write_b2}};
			if (rw_p6_c[7]) begin
				plru_lk_hit_s[14:8] <= {7{!req_nc_b2 && hit_plru_hi && !req_write_b}};
				rw_p7_c[6:0]        <= 7'h7F;
			end
			if (rw_p6_c[8]) begin
				st_lk_tq_c    <= 8'hFF;
				rw_p7_c[13:7] <= 7'h7F;
			end

			if (rw_p7_c[0]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi == 1 || gi == 2) hit_way_g[gi*WAY_W +: WAY_W] <= hit_way_r;
			end
			if (rw_p7_c[1]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi == 3 || gi == 4) hit_way_g[gi*WAY_W +: WAY_W] <= hit_way_rb;
			end
			if (rw_p7_c[2]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi == 5 || gi == 6) hit_way_g[gi*WAY_W +: WAY_W] <= hit_way_rb;
			end
			if (rw_p7_c[3]) begin
				hit_way_g[0 +: WAY_W] <= hit_way_r;
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi >= 7) hit_way_g[gi*WAY_W +: WAY_W] <= hit_way_rb;
			end
			if (rw_p7_c[4]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi < 2) begin evict_way_g[gi*WAY_W +: WAY_W] <= vway_c[0]; evict_way_g_hi[gi*WAY_W +: WAY_W] <= vway_c[0]; end
			end
			if (rw_p7_c[5]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi == 2 || gi == 3) begin evict_way_g[gi*WAY_W +: WAY_W] <= vway_c[0]; evict_way_g_hi[gi*WAY_W +: WAY_W] <= vway_c[0]; end
			end
			if (rw_p7_c[6]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi == 4 || gi == 5) begin evict_way_g[gi*WAY_W +: WAY_W] <= vway_c[1]; evict_way_g_hi[gi*WAY_W +: WAY_W] <= vway_c[1]; end
			end
			if (rw_p7_c[7]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi >= 6) begin evict_way_g[gi*WAY_W +: WAY_W] <= vway_c[1]; evict_way_g_hi[gi*WAY_W +: WAY_W] <= vway_c[1]; end
			end
			if (rw_p7_c[8]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					victim_dirty_g[gi] <= vd_r_a;
			end
			if (rw_p7_c[9])  victim_dirty_be  <= {N_GRP{vd_r_b}};
			if (rw_p7_c[10]) victim_dirty_ctl <= {24{vd_r_c}};
			if (rw_p7_c[11]) rw_p8_c <= 7'h7F;
			if (rw_p7_c[12]) hit_r_m[9:0]   <= {10{hit_a}};
			if (rw_p7_c[13]) hit_r_m[23:10] <= {14{hit_b}};

			if (rw_p8_c[0]) st_lookup_gr  <= {N_GRP{1'b1}};
			if (rw_p8_c[1]) st_lookup_gm  <= {N_GRP{1'b1}};
			if (rw_p8_c[2]) st_lookup_gb1 <= {N_GRP{1'b1}};
			if (rw_p8_c[3]) st_lookup_gb2 <= {N_GRP{1'b1}};
			if (rw_p8_c[4]) st_lookup_gp  <= {N_GRP{1'b1}};
			if (rw_p8_c[5]) m_be_lk_g     <= {(2*N_GRP){1'b1}};
			if (rw_p8_c[6]) begin
				st_lk_meta_c <= 4'hF;
				st_lk_vtag_c <= 3'h7;
				rw_p9_c      <= 4'hF;
			end

			if (rw_p9_c[0]) st_lk_w[WAYS/2-1:0]    <= {(WAYS/2){1'b1}};
			if (rw_p9_c[1]) st_lk_w[WAYS-1:WAYS/2] <= {(WAYS - WAYS/2){1'b1}};
			if (rw_p9_c[2]) begin
				st_lk_plru <= 1'b1;
				st_lk_m    <= 10'h3FF;
			end
			if (rw_p9_c[3]) begin
				st_lk_rsp_u <= {N_UCH{!req_nc_a && hit && !req_write}};
				state_lk_q  <= 8'hFF;
			end

			/* S_FLUSH_STEP / S_FLUSH_RWAIT slice enables */
			if (fs_p4_c[0]) st_fl_sd_q[0] <= 1'b1;
			if (fs_p4_c[1]) st_fl_sd_q[1] <= 1'b1;
			if (fs_p6_c)    set_has_dirty_ctl[11:0]  <= {12{shd_lo_w}};
			if (fs_p6_c_b)  set_has_dirty_ctl[23:12] <= {12{shd_hi_w}};
			if (fs_p7_c[2]) fl_is_max_g <= {2{(flush_set == MAX_SET)}};
			if (fs_p7_c[0] && set_has_dirty_ctl[0]) begin
				for (gi = 0; gi < 3; gi = gi + 1) vway_c[gi] <= first_dirty_way_r;
			end
			if (fs_p7_c[1] && set_has_dirty_ctl[16]) begin
				for (gi = 3; gi < 6; gi = gi + 1) vway_c[gi] <= first_dirty_way_r;
			end
			if (fs_p7_c[3] && !set_has_dirty_ctl[3] && !accept_idle_fl_g[3])
				fs_p8_c <= 8'hFF;

			if (fs_p8_c[0] && !accept_idle_fl_g[4] && !fl_is_max_g[0])
				flush_set_c[0] <= next_flush_set;
			if (fs_p8_c[1] && !accept_idle_fl_g[5] && !fl_is_max_g[1])
				flush_set_c[1] <= next_flush_set;
			if (fs_p8_c[7] && !accept_idle_fl_g[3] && fl_is_max_g[1])
				st_idle_inv_c <= 6'b111111;

			if (frw_p0_c[0]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi < 2) begin evict_way_g[gi*WAY_W +: WAY_W] <= vway_c[0]; evict_way_g_hi[gi*WAY_W +: WAY_W] <= vway_c[0]; end
				for (gi = 0; gi < 4; gi = gi + 1)
					avw_q[gi] <= act_vic_w2;
			end
			if (frw_p0_c[1]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi == 2 || gi == 3) begin evict_way_g[gi*WAY_W +: WAY_W] <= vway_c[0]; evict_way_g_hi[gi*WAY_W +: WAY_W] <= vway_c[0]; end
				for (gi = 4; gi < 8; gi = gi + 1)
					avw_q[gi] <= act_vic_w2;
			end
			if (frw_p0_c[2]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi == 4 || gi == 5) begin evict_way_g[gi*WAY_W +: WAY_W] <= vway_c[1]; evict_way_g_hi[gi*WAY_W +: WAY_W] <= vway_c[1]; end
			end
			if (frw_p0_c[3]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi >= 6) begin evict_way_g[gi*WAY_W +: WAY_W] <= vway_c[1]; evict_way_g_hi[gi*WAY_W +: WAY_W] <= vway_c[1]; end
				st_frw_p0_c <= 2'b11;
			end
			if (frw_p4_c[0]) st_frw_p4_c <= 4'hF;
			if (frw_p5_c)    st_fread_g  <= {N_GRP{1'b1}};
			if (frw_p6_c) begin
				st_fr_q      <= 4'hF;
				state_flrd_q <= 3'b111;
			end

			/* S_LOOKUP slice update triggered via pre-decoded 1-hot state_lk_q */
			if (state_lk_q[0]) begin
				if (req_nc_m[11] || !hit_r_m[11]) begin
					for (gi = 0; gi < N_GRP; gi = gi + 1)
						if (gi < 4) st_req_hold_g[gi] <= 1'b1;
				end
				if (req_nc_m[12] || !hit_r_m[12]) begin
					for (gi = 0; gi < N_GRP; gi = gi + 1)
						if (gi >= 4) st_req_hold_g[gi] <= 1'b1;
				end
			end
			if (state_lk_q[1]) begin
				if (!req_nc_m[13] && hit_r_m[13] && !req_write_m[13]) begin
					for (gi = 0; gi < N_GRP; gi = gi + 1) begin
						if (gi < 4) begin
							if (saved_fl_c[0]) st_flush_c[gi] <= 1'b1;
							else begin st_idle_c[gi]  <= 1'b1; st_idle_c_b[gi] <= 1'b1; end
						end
					end
					if (saved_fl_c[2]) st_fl_mux_g[3:0] <= 4'hF;
				end
			end
			if (state_lk_q[4]) begin
				if (!req_nc_m[14] && hit_r_m[14] && !req_write_m[14]) begin
					for (gi = 0; gi < N_GRP; gi = gi + 1) begin
						if (gi >= 4) begin
							if (saved_fl_c[1]) st_flush_c[gi] <= 1'b1;
							else begin st_idle_c[gi]  <= 1'b1; st_idle_c_b[gi] <= 1'b1; end
						end
					end
				end
			end
			if (state_lk_q[7]) begin
				if (!req_nc_m[14] && hit_r_m[14] && !req_write_m[14] && saved_fl_c[3]) begin
					st_fl_mux_g[7:4] <= 4'hF;
				end
			end
			if (state_lk_q[2]) begin
				if (!req_nc_m[15] && hit_r_m[15] && req_write_m[15])
					st_wcommit_g <= {N_GRP{1'b1}};
			end
			if (state_lk_q[5]) begin
				if (!req_nc_m[15] && !hit_r_m[15] && victim_dirty_ctl[9])
					st_ev_q[3:0] <= 4'hF;
			end
			if (state_lk_q[6]) begin
				if (!req_nc_m[19] && !hit_r_m[19] && victim_dirty_ctl[11])
					st_ev_q[8:4] <= 5'h1F;
			end
			if (state_lk_q[3]) begin
				if (!req_nc_m[16] && !hit_r_m[16] && !victim_dirty_ctl[10])
					st_rf_wait_g <= {N_GRP{1'b1}};
				if (req_nc_m[17] || (hit_r_m[17] && !req_write_m[17]))
					saved_fl_c <= 24'd0;
			end

			/* S_WRITE_COMMIT phase-1 commit via state_wc1_q[2:0] */
			if (st_wcommit_g[0]) state_wc1_q <= 3'b111;
			if (state_wc1_q[0]) begin
				st_wc_p1_u <= {N_UCH{1'b1}};
				for (gi = 0; gi < N_GRP; gi = gi + 1) begin
					if (gi < 4) begin
						if (saved_fl_c[0]) st_flush_c[gi]  <= 1'b1;
						else begin st_idle_c[gi]   <= 1'b1; st_idle_c_b[gi] <= 1'b1; end
					end
				end
				if (saved_fl_c[2]) st_fl_mux_g[3:0] <= 4'hF;
			end
			if (state_wc1_q[1]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1) begin
					if (gi >= 4) begin
						if (saved_fl_c[1]) st_flush_c[gi]  <= 1'b1;
						else begin st_idle_c[gi]   <= 1'b1; st_idle_c_b[gi] <= 1'b1; end
					end
				end
				if (saved_fl_c[3]) st_fl_mux_g[7:4] <= 4'hF;
			end
			if (state_wc1_q[2])
				saved_fl_c <= 24'd0;

			/* S_FLUSH_READ via pre-decoded state_flrd_q[2:0] */
			if (state_flrd_q[0]) begin
				st_fr_q <= 4'd0;
				st_fr_m <= 10'd0;
			end
			if (state_flrd_q[1] && fl_evict_go_g[0])
				st_req_hold_g <= {N_GRP{1'b1}};
			if (state_flrd_q[2] && !(fl_evict_go_g[1]))
				st_flush_c <= {N_GRP{1'b1}};

			case (state_y30)
				S_EVICT_REQ: begin
					if (m_req_ready_b[15])
						st_req_hold_g <= {N_GRP{1'b0}};
				end

				S_EVICT_WAIT: begin
					if (m_rsp_wg_q[3]) begin
						st_ev_q[3:0]  <= 4'd0;
						st_req_hold_g <= {N_GRP{1'b1}};
					end
					if (m_rsp_wg_q[2])
						st_rf_wait_g  <= {N_GRP{1'b1}};
				end

				default: begin end
			endcase

			case (wp_st_b_86)
				S_FLUSH_RWAIT: begin
					if (frw_p6_c && in_range_comb && inv_clean_rd)
						st_fr_m <= 10'h3FF;
				end
				S_REFILL_REQ: begin
					if (m_req_ready_b[15]) begin
						st_req_hold_g <= {N_GRP{1'b0}};
						st_rf_wait_q  <= 4'hF;
					end
				end

				S_REFILL_WAIT: begin
					if (m_rsp_rg_q[0]) begin
						st_rf_wait_g <= {N_GRP{1'b0}};
						st_rf_wait_q <= 4'd0;
						st_wcommit_g <= {N_GRP{1'b1}};
					end
				end

				S_BYPASS_RET: begin
					if (saved_fl_c[4]) st_flush_c[3:0]  <= 4'hF;
					else begin st_idle_c[3:0]   <= 4'hF; st_idle_c_b[3:0] <= 4'hF; end
					if (saved_fl_c[6]) st_fl_mux_g[3:0] <= 4'hF;
					saved_fl_c <= 24'd0;
				end
				default: begin end
			endcase

			case (wp_st_b_83)
				S_BYPASS_REQ: begin
					if (m_req_ready_b[15]) begin
						st_req_hold_g <= {N_GRP{1'b0}};
						st_by_q       <= 1'b1;
						st_by_u       <= {N_UCH{1'b1}};
					end
				end

				S_BYPASS_WAIT: begin
					if (m_rsp_valid_q && (m_rsp_write_q == req_write_b)) begin
						st_by_q     <= 1'b0;
						st_by_u     <= {N_UCH{1'b0}};
						st_by_ret_g <= {N_GRP{1'b1}};
					end
				end


				S_FLUSH_EVICT: begin
					if (m_req_ready_b[15]) begin
						st_req_hold_g <= {N_GRP{1'b0}};
						st_fw_q       <= 2'h3;
					end
				end

				S_FLUSH_WAIT: begin
					if (m_rsp_wg_q[6]) begin
						st_fw_q    <= 2'd0;
						st_flush_c <= {N_GRP{1'b1}};
					end
				end

				default: begin end
			endcase
			if (state_y12 == S_FLUSH_RWAIT && frw_p6_c && in_range_comb && inv_clean_rb)
				m_be_fr_g <= {(2*N_GRP){1'b1}};
			if (ev_m_go_q[6])
				st_ev_q[8:4] <= 5'd0;
			if (state_f == S_BYPASS_RET) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1) begin
					if (gi >= 4) begin
						if (saved_fl_c[5]) st_flush_c[gi]  <= 1'b1;
						else begin st_idle_c[gi]   <= 1'b1; st_idle_c_b[gi] <= 1'b1; end
					end
				end
				if (saved_fl_c[6]) st_fl_mux_g[7:4] <= 4'hF;
			end
		end
	end

	/* Sliced metadata capture blocks (fanout <= 9/enable) */
	always @(posedge clk or posedge l2_rst_high) begin : p_meta_vecs
		integer mi;
		if (l2_rst_high) begin
			for (mi = 0; mi < 4; mi = mi + 1) begin
				way_tag_q4[mi]   <= {TAG_W{1'b0}};
				flush_tag_q4[mi] <= {TAG_W{1'b0}};
			end
			victim_tag_r   <= {TAG_W{1'b0}};
			meta_lk_dirty  <= {WAYS{1'b0}};
			meta_vic_match <= {WAYS{1'b0}}; meta_vic_match_b <= {WAYS{1'b0}};
			set_dirty_r    <= {WAYS{1'b0}};
			flush_line_addr_r <= {LA_W{1'b0}};
		end else begin
			if (st_fl_sd_q[0]) begin
				for (mi = 0; mi < (WAYS / 2); mi = mi + 1)
					set_dirty_r[mi] <= way_dirty_r[mi] && way_valid_r[mi];
			end
			if (st_fl_sd_q[1]) begin
				for (mi = WAYS / 2; mi < WAYS; mi = mi + 1)
					set_dirty_r[mi] <= way_dirty_r[mi] && way_valid_r[mi];
			end

			if (st_frw_p3_c[0] && (0*4 + avw_q[0]) < WAYS) flush_tag_q4[0][8:0]       <= way_tag_r[0*4 + avw_q[0]][8:0];
			if (st_frw_p3_c[1] && (0*4 + avw_q[1]) < WAYS) flush_tag_q4[0][TAG_W-1:9] <= way_tag_r[0*4 + avw_q[1]][TAG_W-1:9];
			if (st_frw_p3_c[2] && (1*4 + avw_q[2]) < WAYS) flush_tag_q4[1][8:0]       <= way_tag_r[1*4 + avw_q[2]][8:0];
			if (st_frw_p3_c[3] && (1*4 + avw_q[3]) < WAYS) flush_tag_q4[1][TAG_W-1:9] <= way_tag_r[1*4 + avw_q[3]][TAG_W-1:9];
			if (st_frw_p3_c[4] && (2*4 + avw_q[4]) < WAYS) flush_tag_q4[2][8:0]       <= way_tag_r[2*4 + avw_q[4]][8:0];
			if (st_frw_p3_c[5] && (2*4 + avw_q[5]) < WAYS) flush_tag_q4[2][TAG_W-1:9] <= way_tag_r[2*4 + avw_q[5]][TAG_W-1:9];
			if (st_frw_p3_c[6] && (3*4 + avw_q[6]) < WAYS) flush_tag_q4[3][8:0]       <= way_tag_r[3*4 + avw_q[6]][8:0];
			if (st_frw_p3_c[7] && (3*4 + avw_q[7]) < WAYS) flush_tag_q4[3][TAG_W-1:9] <= way_tag_r[3*4 + avw_q[7]][TAG_W-1:9];

			if (st_frw_p4_c[0]) flush_line_addr_r[SET_W-1:0]               <= flush_set;
			if (st_frw_p4_c[1]) flush_line_addr_r[SET_W +: 8]              <= flush_tag_q4[act_vic_grp][7:0];
			if (st_frw_p4_c[2]) flush_line_addr_r[SET_W + 8 +: 8]          <= flush_tag_q4[act_vic_grp_b][15:8];
			if (st_frw_p4_c[3] && TAG_W > 16) flush_line_addr_r[LA_W-1:SET_W+16] <= flush_tag_q4[act_vic_grp_b][TAG_W-1:16];

			if (st_lk_tq_c[0] && (0*4 + vway_tq[0]) < WAYS) way_tag_q4[0][8:0]       <= way_tag_r[0*4 + vway_tq[0]][8:0];
			if (st_lk_tq_c[1] && (0*4 + vway_tq[1]) < WAYS) way_tag_q4[0][TAG_W-1:9] <= way_tag_r[0*4 + vway_tq[1]][TAG_W-1:9];
			if (st_lk_tq_c[2] && (1*4 + vway_tq[2]) < WAYS) way_tag_q4[1][8:0]       <= way_tag_r[1*4 + vway_tq[2]][8:0];
			if (st_lk_tq_c[3] && (1*4 + vway_tq[3]) < WAYS) way_tag_q4[1][TAG_W-1:9] <= way_tag_r[1*4 + vway_tq[3]][TAG_W-1:9];
			if (st_lk_tq_c[4] && (2*4 + vway_tq[4]) < WAYS) way_tag_q4[2][8:0]       <= way_tag_r[2*4 + vway_tq[4]][8:0];
			if (st_lk_tq_c[5] && (2*4 + vway_tq[5]) < WAYS) way_tag_q4[2][TAG_W-1:9] <= way_tag_r[2*4 + vway_tq[5]][TAG_W-1:9];
			if (st_lk_tq_c[6] && (3*4 + vway_tq[6]) < WAYS) way_tag_q4[3][8:0]       <= way_tag_r[3*4 + vway_tq[6]][8:0];
			if (st_lk_tq_c[7] && (3*4 + vway_tq[7]) < WAYS) way_tag_q4[3][TAG_W-1:9] <= way_tag_r[3*4 + vway_tq[7]][TAG_W-1:9];

			if (st_lk_vtag_c[0])
				victim_tag_r[5:0] <= (WAYS <= 4) ? way_tag_q4[0][5:0] : way_tag_q4[vway_grp0][5:0];
			if (st_lk_vtag_c[1])
				victim_tag_r[11:6] <= (WAYS <= 4) ? way_tag_q4[0][11:6] : way_tag_q4[vway_grp0][11:6];
			if (st_lk_vtag_c[2])
				victim_tag_r[TAG_W-1:12] <= (WAYS <= 4) ? way_tag_q4[0][TAG_W-1:12] : way_tag_q4[vway_grp1][TAG_W-1:12];

			if (st_lk_meta_c[0]) begin
				for (mi = 0; mi < 4; mi = mi + 1) begin
					meta_lk_dirty[mi]  <= lk_we_w[mi];
					meta_vic_match[mi] <= (vway_c[4] == mi[WAY_W-1:0]); meta_vic_match_b[mi] <= (vway_c[4] == mi[WAY_W-1:0]);
				end
			end else if (st_frw_p0_c[0]) begin
				for (mi = 0; mi < 4; mi = mi + 1)
					meta_vic_match[mi] <= (vway_c[4] == mi[WAY_W-1:0]); meta_vic_match_b[mi] <= (vway_c[4] == mi[WAY_W-1:0]);
			end

			if (st_lk_meta_c[1]) begin
				for (mi = 4; mi < (WAYS / 2); mi = mi + 1) begin
					meta_lk_dirty[mi]  <= lk_we_w[mi];
					meta_vic_match[mi] <= (vway_c[4] == mi[WAY_W-1:0]); meta_vic_match_b[mi] <= (vway_c[4] == mi[WAY_W-1:0]);
				end
			end else if (st_frw_p0_c[0]) begin
				for (mi = 4; mi < (WAYS / 2); mi = mi + 1)
					meta_vic_match[mi] <= (vway_c[4] == mi[WAY_W-1:0]); meta_vic_match_b[mi] <= (vway_c[4] == mi[WAY_W-1:0]);
			end

			if (st_lk_meta_c[2]) begin
				for (mi = WAYS / 2; mi < WAYS / 2 + 4; mi = mi + 1) begin
					meta_lk_dirty[mi]  <= lk_we_w[mi];
					meta_vic_match[mi] <= (vway_c[5] == mi[WAY_W-1:0]); meta_vic_match_b[mi] <= (vway_c[5] == mi[WAY_W-1:0]);
				end
			end else if (st_frw_p0_c[1]) begin
				for (mi = WAYS / 2; mi < WAYS / 2 + 4; mi = mi + 1)
					meta_vic_match[mi] <= (vway_c[5] == mi[WAY_W-1:0]); meta_vic_match_b[mi] <= (vway_c[5] == mi[WAY_W-1:0]);
			end

			if (st_lk_meta_c[3]) begin
				for (mi = WAYS / 2 + 4; mi < WAYS; mi = mi + 1) begin
					meta_lk_dirty[mi]  <= lk_we_w[mi];
					meta_vic_match[mi] <= (vway_c[5] == mi[WAY_W-1:0]); meta_vic_match_b[mi] <= (vway_c[5] == mi[WAY_W-1:0]);
				end
			end else if (st_frw_p0_c[1]) begin
				for (mi = WAYS / 2 + 4; mi < WAYS; mi = mi + 1)
					meta_vic_match[mi] <= (vway_c[5] == mi[WAY_W-1:0]); meta_vic_match_b[mi] <= (vway_c[5] == mi[WAY_W-1:0]);
			end
		end
	end

	/* Wait-phase incrementer via am_add */
	wire [3:0] next_wait_phase_0, next_wait_phase_1, next_wait_phase_2, next_wait_phase_3;
	wire [3:0] next_wait_phase_4, next_wait_phase_5, next_wait_phase_6, next_wait_phase_7;
	wire [3:0] next_wait_phase_8, next_wait_phase_9, next_wait_phase_10, next_wait_phase_11;
	wire [3:0] next_wait_phase_12, next_wait_phase_13, next_wait_phase_14, next_wait_phase_15;
	wire [3:0] next_wait_phase_16, next_wait_phase_17, next_wait_phase_18, next_wait_phase_19;
	wire [3:0] next_wait_phase_20, next_wait_phase_21, next_wait_phase_22, next_wait_phase_23;
	wire [3:0] next_wait_phase_24, next_wait_phase_25, next_wait_phase_26, next_wait_phase_27;
	wire [3:0] next_wait_phase_28, next_wait_phase_29, next_wait_phase_30, next_wait_phase_31;
	wire [3:0] next_wait_phase_32, next_wait_phase_33, next_wait_phase_34, next_wait_phase_35;
	wire [3:0] next_wait_phase_36, next_wait_phase_37, next_wait_phase_38;
	wire [38:0] next_wait_phase_co;
	am_add #(.W(4)) u_add_wp0 (.a(wait_phase_nxt_r0), .b(4'd0), .ci(1'b1), .s(next_wait_phase_0), .co(next_wait_phase_co[0]));
	am_add #(.W(4)) u_add_wp1 (.a(wait_phase_nxt_r1), .b(4'd0), .ci(1'b1), .s(next_wait_phase_1), .co(next_wait_phase_co[1]));
	am_add #(.W(4)) u_add_wp2 (.a(wait_phase_nxt_r2), .b(4'd0), .ci(1'b1), .s(next_wait_phase_2), .co(next_wait_phase_co[2]));
	am_add #(.W(4)) u_add_wp3 (.a(wait_phase_nxt_r3), .b(4'd0), .ci(1'b1), .s(next_wait_phase_3), .co(next_wait_phase_co[3]));
	am_add #(.W(4)) u_add_wp4 (.a(wait_phase_nxt_r4), .b(4'd0), .ci(1'b1), .s(next_wait_phase_4), .co(next_wait_phase_co[4]));
	am_add #(.W(4)) u_add_wp5 (.a(wait_phase_nxt_r5), .b(4'd0), .ci(1'b1), .s(next_wait_phase_5), .co(next_wait_phase_co[5]));
	am_add #(.W(4)) u_add_wp6 (.a(wait_phase_nxt_r6), .b(4'd0), .ci(1'b1), .s(next_wait_phase_6), .co(next_wait_phase_co[6]));
	am_add #(.W(4)) u_add_wp7 (.a(wait_phase_nxt_r7), .b(4'd0), .ci(1'b1), .s(next_wait_phase_7), .co(next_wait_phase_co[7]));
	am_add #(.W(4)) u_add_wp8 (.a(wait_phase_nxt_r8), .b(4'd0), .ci(1'b1), .s(next_wait_phase_8), .co(next_wait_phase_co[8]));
	am_add #(.W(4)) u_add_wp9 (.a(wait_phase_nxt_r9), .b(4'd0), .ci(1'b1), .s(next_wait_phase_9), .co(next_wait_phase_co[9]));
	am_add #(.W(4)) u_add_wp10 (.a(wait_phase_nxt_r10), .b(4'd0), .ci(1'b1), .s(next_wait_phase_10), .co(next_wait_phase_co[10]));
	am_add #(.W(4)) u_add_wp11 (.a(wait_phase_nxt_r11), .b(4'd0), .ci(1'b1), .s(next_wait_phase_11), .co(next_wait_phase_co[11]));
	am_add #(.W(4)) u_add_wp12 (.a(wait_phase_nxt_r12), .b(4'd0), .ci(1'b1), .s(next_wait_phase_12), .co(next_wait_phase_co[12]));
	am_add #(.W(4)) u_add_wp13 (.a(wait_phase_nxt_r13), .b(4'd0), .ci(1'b1), .s(next_wait_phase_13), .co(next_wait_phase_co[13]));
	am_add #(.W(4)) u_add_wp14 (.a(wait_phase_nxt_r14), .b(4'd0), .ci(1'b1), .s(next_wait_phase_14), .co(next_wait_phase_co[14]));
	am_add #(.W(4)) u_add_wp15 (.a(wait_phase_nxt_r15), .b(4'd0), .ci(1'b1), .s(next_wait_phase_15), .co(next_wait_phase_co[15]));
	am_add #(.W(4)) u_add_wp16 (.a(wait_phase_nxt_r16), .b(4'd0), .ci(1'b1), .s(next_wait_phase_16), .co(next_wait_phase_co[16]));
	am_add #(.W(4)) u_add_wp17 (.a(wait_phase_nxt_r17), .b(4'd0), .ci(1'b1), .s(next_wait_phase_17), .co(next_wait_phase_co[17]));
	am_add #(.W(4)) u_add_wp18 (.a(wait_phase_nxt_r18), .b(4'd0), .ci(1'b1), .s(next_wait_phase_18), .co(next_wait_phase_co[18]));
	am_add #(.W(4)) u_add_wp19 (.a(wait_phase_nxt_r19), .b(4'd0), .ci(1'b1), .s(next_wait_phase_19), .co(next_wait_phase_co[19]));
	am_add #(.W(4)) u_add_wp20 (.a(wait_phase_nxt_r20), .b(4'd0), .ci(1'b1), .s(next_wait_phase_20), .co(next_wait_phase_co[20]));
	am_add #(.W(4)) u_add_wp21 (.a(wait_phase_nxt_r21), .b(4'd0), .ci(1'b1), .s(next_wait_phase_21), .co(next_wait_phase_co[21]));
	am_add #(.W(4)) u_add_wp22 (.a(wait_phase_nxt_r22), .b(4'd0), .ci(1'b1), .s(next_wait_phase_22), .co(next_wait_phase_co[22]));
	am_add #(.W(4)) u_add_wp23 (.a(wait_phase_nxt_r23), .b(4'd0), .ci(1'b1), .s(next_wait_phase_23), .co(next_wait_phase_co[23]));
	am_add #(.W(4)) u_add_wp24 (.a(wait_phase_nxt_r24), .b(4'd0), .ci(1'b1), .s(next_wait_phase_24), .co(next_wait_phase_co[24]));
	am_add #(.W(4)) u_add_wp25 (.a(wait_phase_nxt_r25), .b(4'd0), .ci(1'b1), .s(next_wait_phase_25), .co(next_wait_phase_co[25]));
	am_add #(.W(4)) u_add_wp26 (.a(wait_phase_nxt_r26), .b(4'd0), .ci(1'b1), .s(next_wait_phase_26), .co(next_wait_phase_co[26]));
	am_add #(.W(4)) u_add_wp27 (.a(wait_phase_nxt_r27), .b(4'd0), .ci(1'b1), .s(next_wait_phase_27), .co(next_wait_phase_co[27]));
	am_add #(.W(4)) u_add_wp28 (.a(wait_phase_nxt_r28), .b(4'd0), .ci(1'b1), .s(next_wait_phase_28), .co(next_wait_phase_co[28]));
	am_add #(.W(4)) u_add_wp29 (.a(wait_phase_nxt_r29), .b(4'd0), .ci(1'b1), .s(next_wait_phase_29), .co(next_wait_phase_co[29]));
	am_add #(.W(4)) u_add_wp30 (.a(wait_phase_nxt_r30), .b(4'd0), .ci(1'b1), .s(next_wait_phase_30), .co(next_wait_phase_co[30]));
	am_add #(.W(4)) u_add_wp31 (.a(wait_phase_nxt_r31), .b(4'd0), .ci(1'b1), .s(next_wait_phase_31), .co(next_wait_phase_co[31]));
	am_add #(.W(4)) u_add_wp32 (.a(wait_phase_nxt_r32), .b(4'd0), .ci(1'b1), .s(next_wait_phase_32), .co(next_wait_phase_co[32]));
	am_add #(.W(4)) u_add_wp33 (.a(wait_phase_nxt_r33), .b(4'd0), .ci(1'b1), .s(next_wait_phase_33), .co(next_wait_phase_co[33]));
	am_add #(.W(4)) u_add_wp34 (.a(wait_phase_nxt_r34), .b(4'd0), .ci(1'b1), .s(next_wait_phase_34), .co(next_wait_phase_co[34]));
	am_add #(.W(4)) u_add_wp35 (.a(wait_phase_nxt_r35), .b(4'd0), .ci(1'b1), .s(next_wait_phase_35), .co(next_wait_phase_co[35]));
	am_add #(.W(4)) u_add_wp36 (.a(wait_phase_nxt_r36), .b(4'd0), .ci(1'b1), .s(next_wait_phase_36), .co(next_wait_phase_co[36]));
	am_add #(.W(4)) u_add_wp37 (.a(wait_phase_nxt_r37), .b(4'd0), .ci(1'b1), .s(next_wait_phase_37), .co(next_wait_phase_co[37]));
	am_add #(.W(4)) u_add_wp38 (.a(wait_phase_nxt_r38), .b(4'd0), .ci(1'b1), .s(next_wait_phase_38), .co(next_wait_phase_co[38]));

	/* Main state machine (strictly small scalar control FFs, <= 14 loads/gate) */
	always @(posedge clk or posedge l2_rst_high) begin : p_main_fsm
		if (l2_rst_high) begin
			fl_done_r <= 1'b0; fl_done_r_b <= 1'b0; fl_done_r_c <= 1'b0; fl_done_r_d <= 1'b0; fl_done_r_e <= 1'b0; fl_done_r_f <= 1'b0;
			state   <= S_IDLE;
			state_b <= S_IDLE;
			state_c <= S_IDLE;
			state_d <= S_IDLE;
			state_e <= S_IDLE;
			state_f <= S_IDLE;
			state_g <= S_IDLE;
			state_h <= S_IDLE;
			state_i <= S_IDLE;
			state_j <= S_IDLE;
			state_k <= S_IDLE;
			state_m <= S_IDLE;
			state_n <= S_IDLE;
			state_o <= S_IDLE;
			state_p <= S_IDLE;
			state_q <= S_IDLE;
			state_r <= S_IDLE;
			state_s <= S_IDLE;
			state_t <= S_IDLE;
			state_t2 <= S_IDLE;
			state_t3 <= S_IDLE;
			state_u <= S_IDLE;
			state_u2 <= S_IDLE;
			state_u3 <= S_IDLE;
			state_v <= S_IDLE;
			state_v2 <= S_IDLE;
			state_u2 <= S_IDLE;
			state_u3 <= S_IDLE;
			state_u4 <= S_IDLE;
			state_u5 <= S_IDLE;
			state_u6 <= S_IDLE;
			state_u7 <= S_IDLE;
			state_v <= S_IDLE;
			state_v2 <= S_IDLE;
			state_v3 <= S_IDLE;
			state_w <= S_IDLE;
			state_w2 <= S_IDLE;
			state_w3 <= S_IDLE;
			state_x <= S_IDLE;
			state_x2 <= S_IDLE;
			state_x3 <= S_IDLE;
			state_y <= S_IDLE;
			state_y2 <= S_IDLE;
			state_y3 <= S_IDLE;
			state_y3_2 <= S_IDLE;
			state_y4 <= S_IDLE;
			state_y5 <= S_IDLE;
			state_y5_2 <= S_IDLE;
			state_y6 <= S_IDLE;
			state_y7 <= S_IDLE;
			state_y8 <= S_IDLE;
			state_z <= S_IDLE;
			state_z2 <= S_IDLE;
			state_z2_2 <= S_IDLE; state_t_st <= S_IDLE; state_z2_3 <= S_IDLE; state_z2_4 <= S_IDLE; state_y9 <= S_IDLE; state_y10 <= S_IDLE; state_y11 <= S_IDLE; state_y12 <= S_IDLE; state_y13 <= S_IDLE; state_y14 <= S_IDLE; state_y15 <= S_IDLE; state_y16 <= S_IDLE; state_y17 <= S_IDLE; state_y18 <= S_IDLE; state_y19 <= S_IDLE; state_y20 <= S_IDLE; state_y21 <= S_IDLE; state_y22 <= S_IDLE; state_y23 <= S_IDLE; state_y24 <= S_IDLE; state_y25 <= S_IDLE; state_y26 <= S_IDLE; state_y27 <= S_IDLE; state_y28 <= S_IDLE; state_y29 <= S_IDLE; state_y30 <= S_IDLE;
			state_t_2 <= S_IDLE; state_t3_2 <= S_IDLE; state_t3_st <= S_IDLE; state_t3_st2 <= S_IDLE; state_u3_2 <= S_IDLE; state_u3_3 <= S_IDLE;
			state_u4_2 <= S_IDLE; state_u4_3 <= S_IDLE; state_u4_4 <= S_IDLE; state_u4_5 <= S_IDLE; state_v3_2 <= S_IDLE; state_y3_2 <= S_IDLE; state_y5_2 <= S_IDLE; state_z2_2 <= S_IDLE;
			state_is_fl_a  <= 1'b0;
			state_is_fl_a2 <= 1'b0;
			state_is_fl_a3 <= 1'b0;
			state_is_fl_b  <= 1'b0;
			st_fl_main_g   <= 4'd0;
			st_idle_main_g <= 1'b1;
			state_frw_q    <= 3'd0;
			wait_phase <= 4'd0; wait_phase_b <= 4'd0; wait_phase_c <= 4'd0; wait_phase_d <= 4'd0; wait_phase_e <= 4'd0; wait_phase_f <= 4'd0; wait_phase_g <= 4'd0; wait_phase_h <= 4'd0; wait_phase_i <= 4'd0; wait_phase_j <= 4'd0; wait_phase_k <= 4'd0; wait_phase_l <= 4'd0; wait_phase_m <= 4'd0; wait_phase_n <= 4'd0; wait_phase_o <= 4'd0; wait_phase_p <= 4'd0; wait_phase_q <= 4'd0; wait_phase_r <= 4'd0; wait_phase_s <= 4'd0; wait_phase_t <= 4'd0; wait_phase_u <= 4'd0; wait_phase_v <= 4'd0; wait_phase_w <= 4'd0; wait_phase_x <= 4'd0; wait_phase_y <= 4'd0; wait_phase_z <= 4'd0; wait_phase_aa <= 4'd0; wait_phase_ab <= 4'd0; wait_phase_ac <= 4'd0; wait_phase_ad <= 4'd0; wait_phase_ae <= 4'd0; wait_phase_af <= 4'd0; wait_phase_ag <= 4'd0; wait_phase_ah <= 4'd0; wait_phase_ai <= 4'd0; wait_phase_aj <= 4'd0; wait_phase_ak <= 4'd0; wait_phase_al <= 4'd0; wait_phase_am <= 4'd0; wait_phase_an <= 4'd0; wait_phase_ao <= 4'd0; wait_phase_ap <= 4'd0; wait_phase_aq <= 4'd0; wait_phase_ar <= 4'd0; wait_phase_as <= 4'd0; wait_phase_at <= 4'd0; wait_phase_au <= 4'd0; wait_phase_av <= 4'd0; wait_phase_aw <= 4'd0; wait_phase_ax <= 4'd0; wait_phase_ay <= 4'd0; wait_phase_az <= 4'd0; wait_phase_nxt_r0 <= 4'd0; wait_phase_nxt_r1 <= 4'd0; wait_phase_nxt_r2 <= 4'd0; wait_phase_nxt_r3 <= 4'd0; wait_phase_nxt_r4 <= 4'd0; wait_phase_nxt_r5 <= 4'd0; wait_phase_nxt_r6 <= 4'd0; wait_phase_nxt_r7 <= 4'd0; wait_phase_nxt_r8 <= 4'd0; wait_phase_nxt_r9 <= 4'd0; wait_phase_nxt_r10 <= 4'd0; wait_phase_nxt_r11 <= 4'd0; wait_phase_nxt_r12 <= 4'd0; wait_phase_nxt_r13 <= 4'd0; wait_phase_nxt_r14 <= 4'd0; wait_phase_nxt_r15 <= 4'd0; wait_phase_nxt_r16 <= 4'd0; wait_phase_nxt_r17 <= 4'd0; wait_phase_nxt_r18 <= 4'd0; wait_phase_nxt_r19 <= 4'd0; wait_phase_nxt_r20 <= 4'd0; wait_phase_nxt_r21 <= 4'd0; wait_phase_nxt_r22 <= 4'd0; wait_phase_nxt_r23 <= 4'd0; wait_phase_nxt_r24 <= 4'd0; wait_phase_nxt_r25 <= 4'd0; wait_phase_nxt_r26 <= 4'd0; wait_phase_nxt_r27 <= 4'd0; wait_phase_nxt_r28 <= 4'd0; wait_phase_nxt_r29 <= 4'd0; wait_phase_nxt_r30 <= 4'd0; wait_phase_nxt_r31 <= 4'd0; wait_phase_nxt_r32 <= 4'd0; wait_phase_nxt_r33 <= 4'd0; wait_phase_nxt_r34 <= 4'd0; wait_phase_nxt_r35 <= 4'd0; wait_phase_nxt_r36 <= 4'd0; wait_phase_nxt_r37 <= 4'd0; wait_phase_nxt_r38 <= 4'd0;
			ctrl_inv_done <= 1'b0;
			inv_active_r <= 1'b0;
			rw_p0_c   <= 3'd0;
			fs_p4_c   <= 2'd0;
			fs_p6_c   <= 1'b0; fs_p6_c_b <= 1'b0; fs_p6_c_b <= 1'b0;
			fs_p7_c   <= 4'd0;
			fl_is_max_m <= 1'b0;
		end else begin
			ctrl_inv_done <= 1'b0;
			if (!ctrl_inv_valid)
				inv_active_r <= 1'b0;
			rw_p0_c   <= 3'd0;
			fs_p4_c   <= 2'd0;
			fs_p6_c   <= 1'b0; fs_p6_c_b <= 1'b0;
			fs_p7_c   <= 4'd0;

			if (state_is_fl_a) begin
				if (accept_fla_w) begin
					rw_p0_c <= 3'b111;
				end else if (wait_phase_an == 4'd8 && fl_is_max_m) begin
					ctrl_inv_done <= 1'b1;
				end
			end

			if (state_is_fl_b) begin
				if (!accept_flb0_w) begin
					case (wait_phase_ao)
						4'd5: begin fs_p6_c <= 1'b1; fs_p6_c_b <= 1'b1; end
						4'd6: begin
							fs_p7_c     <= 4'hF;
							fl_is_max_m <= (flush_set == MAX_SET);
						end
						default: begin end
					endcase
				end
			end

			case (state)
				S_IDLE: begin
					if (accept_idle_w_b[2]) begin
						rw_p0_c        <= 3'b111;
					end else if (start_fl_g[4]) begin
						inv_active_r   <= 1'b1;
					end
				end

				S_READ_WAIT: begin
					if (wait_phase_ap == 4'd9) begin
					end
				end

				S_LOOKUP: begin
					if (req_nc_m[0]) begin
					end else if (hit_r_m[7]) begin
						if (!req_write_m[0]) begin
						end else begin
						end
					end else begin
					end
					if (!req_nc_m[18] && hit_r_m[18] && !req_write_m[18]) begin
					end
				end

				S_WRITE_COMMIT: begin
					if (wait_phase_c != 4'd0) begin
					end
				end

				S_EVICT_REQ: begin
					if (m_req_ready_b[0]) begin
					end
				end

				S_EVICT_WAIT: begin
					if (m_rsp_wg_q[0]) begin
					end
				end

				S_REFILL_REQ: begin
					if (m_req_ready_b[0]) begin
					end
				end

				S_REFILL_WAIT: begin
					if (m_rsp_rg_q[0]) begin
					end
				end

				S_BYPASS_REQ: begin
					if (m_req_ready_b[0]) begin
					end
				end

				S_BYPASS_WAIT: begin
					if (by_rsp_go_g[1]) begin
					end
				end

				S_BYPASS_RET: begin
				end

				S_FLUSH_STEP: begin
					if (accept_fls_w_b[4]) begin
					end else begin
						case (wait_phase_c)
							4'd7: begin
								fl_done_r   <= !set_has_dirty_ctl[0] && fl_is_max_m;
								fl_done_r_b <= !set_has_dirty_ctl[1] && fl_is_max_m;
								fl_done_r_c <= !set_has_dirty_ctl[2] && fl_is_max_m;
								fl_done_r_d <= !set_has_dirty_ctl[3] && fl_is_max_m;
								fl_done_r_e <= !set_has_dirty_ctl[4] && fl_is_max_m;
								fl_done_r_f <= !set_has_dirty_ctl[5] && fl_is_max_m;
								if (set_has_dirty_ctl[6]) begin
									state_frw_q    <= 3'b111;
								end
							end
							4'd8: begin
								fl_done_r   <= 1'b0;
								fl_done_r_b <= 1'b0;
								fl_done_r_c <= 1'b0;
								fl_done_r_d <= 1'b0;
								fl_done_r_e <= 1'b0;
								fl_done_r_f <= 1'b0;
								if (fl_done_r_f) begin
								end
							end
							default: begin end
						endcase
					end
				end

				S_FLUSH_RWAIT: begin
					if (wait_phase_ah > 4'd5) begin
						state_frw_q <= 3'd0;
					end
				end

				S_FLUSH_EVICT: begin
					if (m_req_ready_b[0]) begin
					end
				end

				S_FLUSH_WAIT: begin
					if (m_rsp_wg_q[1]) begin
					end
				end

				S_FLUSH_READ: begin
					if (fl_evict_go_g[2]) begin
					end else begin
					end
				end

				default: begin
				end
			endcase

			case (state_b)
				S_IDLE: begin
					if (accept_idle_w_b[3]) begin
						state_b <= S_READ_WAIT; end else if (start_fl_g[5]) begin
						state_b <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_z == 4'd9) begin
						state_b <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[1]) begin
						state_b <= S_BYPASS_REQ; end else if (hit_r_m[8]) begin
						if (!req_write_m[1]) begin
							state_b <= saved_fl_c[0] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_b <= S_WRITE_COMMIT; end
					end else begin
						state_b <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_ai != 4'd0) begin
						state_b <= saved_fl_c[1] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[1])   begin state_b <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[2]) begin state_b <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[1])   begin state_b <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[1]) begin state_b <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[1])   begin state_b <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (by_rsp_go_g[2]) begin state_b <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_b <= saved_fl_c[2] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[5]) begin
						state_b <= S_READ_WAIT; end else if (wait_phase_y == 4'd7 && set_has_dirty_ctl[7]) begin
						state_b <= S_FLUSH_RWAIT; end else if (wait_phase_z == 4'd8 && fl_done_r) begin
						state_b <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_c > 4'd5) begin state_b <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[1])         begin state_b <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[3])       begin state_b <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (fl_evict_go_g[0]) begin
						state_b <= S_FLUSH_EVICT; end else begin
						state_b <= S_FLUSH_STEP;  end
				end
				default: begin state_b <= S_IDLE; end
			endcase

			case (state_c)
				S_IDLE: begin
					if (accept_idle_w_b[4]) begin
						state_c <= S_READ_WAIT; end else if (start_fl_g[6]) begin
						state_c <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_ar == 4'd9) begin
						state_c <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[2]) begin
						state_c <= S_BYPASS_REQ; end else if (hit_r_m[0]) begin
						if (!req_write_m[2]) begin
							state_c <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_c <= S_WRITE_COMMIT; end
					end else begin
						state_c <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_ad != 4'd0) begin
						state_c <= saved_fl_c[4] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[2])   begin state_c <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[4]) begin state_c <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[2])   begin state_c <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[2]) begin state_c <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[2])   begin state_c <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (by_rsp_go_g[3]) begin state_c <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_c <= saved_fl_c[5] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[6]) begin
						state_c <= S_READ_WAIT; end else if (wait_phase_am == 4'd7 && set_has_dirty_ctl[8]) begin
						state_c <= S_FLUSH_RWAIT; end else if (wait_phase_p == 4'd8 && fl_done_r_d) begin
						state_c <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_ax > 4'd5) begin state_c <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[2])         begin state_c <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[5])       begin state_c <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (fl_evict_go_g[4]) begin
						state_c <= S_FLUSH_EVICT; end else begin
						state_c <= S_FLUSH_STEP;  end
				end
				default: begin state_c <= S_IDLE; end
			endcase

			case (state_d)
				S_IDLE: begin
					if (accept_idle_w_b[5]) begin
						state_d <= S_READ_WAIT; end else if (start_fl_g[7]) begin
						state_d <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_r == 4'd9) begin
						state_d <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[0]) begin
						state_d <= S_BYPASS_REQ; end else if (hit_r_m[7]) begin
						if (!req_write_m[3]) begin
							state_d <= saved_fl_c[6] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_d <= S_WRITE_COMMIT; end
					end else begin
						state_d <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_at != 4'd0) begin
						state_d <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[3])   begin state_d <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[6]) begin state_d <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[3])   begin state_d <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[3]) begin state_d <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[3])   begin state_d <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (by_rsp_go_g[4]) begin state_d <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_d <= saved_fl_c[8] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[7]) begin
						state_d <= S_READ_WAIT; end else if (wait_phase_u == 4'd7 && set_has_dirty_ctl[9]) begin
						state_d <= S_FLUSH_RWAIT; end else if (wait_phase_at == 4'd8 && fl_done_r_b) begin
						state_d <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_w > 4'd5) begin state_d <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[3])         begin state_d <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[7])       begin state_d <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (fl_evict_go_g[5]) begin
						state_d <= S_FLUSH_EVICT; end else begin
						state_d <= S_FLUSH_STEP;  end
				end
				default: begin state_d <= S_IDLE; end
			endcase

			case (state_j)
				S_IDLE: begin
					if (accept_idle_w_b[6]) begin
						state_j <= S_READ_WAIT;
					end else if (start_fl_g[8]) begin
						state_j <= S_FLUSH_STEP;
					end
				end
				S_READ_WAIT: begin
					if (wait_phase_x == 4'd9) begin
						state_j <= S_LOOKUP;
					end
				end
				S_LOOKUP: begin
					if (req_nc_m[1]) begin
						state_j <= S_BYPASS_REQ;
					end else if (hit_r_m[8]) begin
						if (!req_write_m[0]) begin
							state_j <= saved_fl_c[9] ? S_FLUSH_STEP : S_IDLE;
						end else begin
							state_j <= S_WRITE_COMMIT;
						end
					end else begin
						state_j <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
					end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_y != 4'd0) begin
						state_j <= saved_fl_c[10] ? S_FLUSH_STEP : S_IDLE;
					end
				end
				S_EVICT_REQ:   if (m_req_ready_b[4])   begin state_j <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[8]) begin state_j <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[4])   begin state_j <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[4]) begin state_j <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[4])   begin state_j <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (by_rsp_go_g[5]) begin state_j <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_j <= saved_fl_c[11] ? S_FLUSH_STEP : S_IDLE;
				end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[8]) begin
						state_j <= S_READ_WAIT;
					end else if (wait_phase_c == 4'd7 && set_has_dirty_ctl[10]) begin
						state_j <= S_FLUSH_RWAIT;
					end else if (wait_phase_aa == 4'd8 && fl_done_r_f) begin
						state_j <= S_IDLE;
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_ab > 4'd5) begin state_j <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[4])         begin state_j <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[9])       begin state_j <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (fl_evict_go_g[6]) begin
						state_j <= S_FLUSH_EVICT;
					end else begin
						state_j <= S_FLUSH_STEP;
					end
				end
				default: begin state_j <= S_IDLE; end
			endcase

			case (state_h)
				S_IDLE: begin
					if (accept_idle_w_b[7]) begin
						state_h <= S_READ_WAIT; end else if (start_fl_g[9]) begin
						state_h <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_ac == 4'd9) begin
						state_h <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[2]) begin
						state_h <= S_BYPASS_REQ; end else if (hit_r_m[0]) begin
						if (!req_write_m[1]) begin
							state_h <= saved_fl_c[12] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_h <= S_WRITE_COMMIT; end
					end else begin
						state_h <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_ad != 4'd0) begin
						state_h <= saved_fl_c[13] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[5])   begin state_h <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[10]) begin state_h <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[5])   begin state_h <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[5]) begin state_h <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[5])   begin state_h <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (by_rsp_go_g[6]) begin state_h <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_h <= saved_fl_c[14] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[9]) begin
						state_h <= S_READ_WAIT; end else if (wait_phase_ae == 4'd7 && set_has_dirty_ctl[11]) begin
						state_h <= S_FLUSH_RWAIT; end else if (wait_phase_aq == 4'd8 && fl_done_r_f) begin
						state_h <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_ag > 4'd5) begin state_h <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[5])         begin state_h <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[11])       begin state_h <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (fl_evict_go_g[14]) begin
						state_h <= S_FLUSH_EVICT; end else begin
						state_h <= S_FLUSH_STEP;  end
				end
				default: begin state_h <= S_IDLE; end
			endcase

			case (state_i)
				S_IDLE: begin
					if (accept_idle_w_b[8]) begin
						state_i <= S_READ_WAIT;
					end else if (start_fl_g[10]) begin
						state_i <= S_FLUSH_STEP;
					end
				end
				S_READ_WAIT: begin
					if (wait_phase_ah == 4'd9) begin
						state_i <= S_LOOKUP;
					end
				end
				S_LOOKUP: begin
					if (req_nc_m[3]) begin
						state_i <= S_BYPASS_REQ;
					end else if (hit_r_m[1]) begin
						if (!req_write_m[2]) begin
							state_i <= saved_fl_c[15] ? S_FLUSH_STEP : S_IDLE;
						end else begin
							state_i <= S_WRITE_COMMIT;
						end
					end else begin
						state_i <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
					end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_ai != 4'd0) begin
						state_i <= saved_fl_c[16] ? S_FLUSH_STEP : S_IDLE;
					end
				end
				S_EVICT_REQ:   if (m_req_ready_b[6])   begin state_i <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[12]) begin state_i <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[6])   begin state_i <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[6]) begin state_i <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[6])   begin state_i <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (by_rsp_go_g[7]) begin state_i <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_i <= saved_fl_c[17] ? S_FLUSH_STEP : S_IDLE;
				end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[10]) begin
						state_i <= S_READ_WAIT;
					end else if (wait_phase_aj == 4'd7 && set_has_dirty_ctl[12]) begin
						state_i <= S_FLUSH_RWAIT;
					end else if (wait_phase_am == 4'd8 && fl_done_r_f) begin
						state_i <= S_IDLE;
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_an > 4'd5) begin state_i <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[6])         begin state_i <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[13])       begin state_i <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (fl_evict_go_g[8]) begin
						state_i <= S_FLUSH_EVICT;
					end else begin
						state_i <= S_FLUSH_STEP;
					end
				end
				default: begin state_i <= S_IDLE; end
			endcase

			case (state_e)
				S_IDLE: begin
					if (accept_idle_w_b[9]) begin
						state_e <= S_READ_WAIT; end else if (start_fl_g[11]) begin
						state_e <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_c == 4'd9) begin
						state_e <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[4]) begin
						state_e <= S_BYPASS_REQ; end else if (hit_r_m[2]) begin
						if (!req_write_m[3]) begin
							state_e <= saved_fl_c[18] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_e <= S_WRITE_COMMIT; end
					end else begin
						state_e <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_w != 4'd0) begin
						state_e <= saved_fl_c[19] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[7])   begin state_e <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[14]) begin state_e <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[7])   begin state_e <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[7]) begin state_e <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[7])   begin state_e <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (by_rsp_go_g[8]) begin state_e <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_e <= saved_fl_c[20] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[11]) begin
						state_e <= S_READ_WAIT; end else if (wait_phase_ae == 4'd7 && set_has_dirty_ctl[13]) begin
						state_e <= S_FLUSH_RWAIT; end else if (wait_phase_as == 4'd8 && fl_done_r_b) begin
						state_e <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_ak > 4'd5) begin state_e <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[7])         begin state_e <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[15])       begin state_e <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (fl_evict_go_g[14]) begin
						state_e <= S_FLUSH_EVICT; end else begin
						state_e <= S_FLUSH_STEP;  end
				end
				default: begin state_e <= S_IDLE; end
			endcase

			case (state_f)
				S_IDLE: begin
					if (accept_idle_w_b[10]) begin
						state_f <= S_READ_WAIT; end else if (start_fl_g[12]) begin
						state_f <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_aj == 4'd9) begin
						state_f <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_f <= S_BYPASS_REQ; end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_f <= saved_fl_c[21] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_f <= S_WRITE_COMMIT; end
					end else begin
						state_f <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_c != 4'd0) begin
						state_f <= saved_fl_c[22] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[8])   begin state_f <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[16]) begin state_f <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[8])   begin state_f <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[8]) begin state_f <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[8])   begin state_f <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (by_rsp_go_g[9]) begin state_f <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_f <= saved_fl_c[23] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[12]) begin
						state_f <= S_READ_WAIT; end else if (wait_phase_ap == 4'd7 && set_has_dirty_ctl[14]) begin
						state_f <= S_FLUSH_RWAIT; end else if (wait_phase_as == 4'd8 && fl_done_r_d) begin
						state_f <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_ar > 4'd5) begin state_f <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[8])         begin state_f <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[17])       begin state_f <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (fl_evict_go_g[10]) begin
						state_f <= S_FLUSH_EVICT; end else begin
						state_f <= S_FLUSH_STEP;  end
				end
				default: begin state_f <= S_IDLE; end
			endcase

			case (state_g)
				S_IDLE: begin
					if (accept_idle_w_b[20]) begin
						state_g <= S_READ_WAIT; end else if (start_fl_g[13]) begin
						state_g <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_ad == 4'd9) begin
						state_g <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_g <= S_BYPASS_REQ; end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_g <= saved_fl_c[0] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_g <= S_WRITE_COMMIT; end
					end else begin
						state_g <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_an != 4'd0) begin
						state_g <= saved_fl_c[1] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[9])   begin state_g <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[18]) begin state_g <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[9])   begin state_g <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[9]) begin state_g <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[9])   begin state_g <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (by_rsp_go_g[10]) begin state_g <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_g <= saved_fl_c[2] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[0]) begin
						state_g <= S_READ_WAIT; end else if (wait_phase_al == 4'd7 && set_has_dirty_ctl[15]) begin
						state_g <= S_FLUSH_RWAIT; end else if (wait_phase_c == 4'd8 && fl_done_r_f) begin
						state_g <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_am > 4'd5) begin state_g <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[9])         begin state_g <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[19])       begin state_g <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (fl_evict_go_g[11]) begin
						state_g <= S_FLUSH_EVICT; end else begin
						state_g <= S_FLUSH_STEP;  end
				end
				default: begin state_g <= S_IDLE; end
			endcase

			case (state_k)
				S_IDLE: begin
					if (accept_idle_w_b[21]) begin
						state_k <= S_READ_WAIT;
					end else if (start_fl_g[14]) begin
						state_k <= S_FLUSH_STEP;
					end
				end
				S_READ_WAIT: begin
					if (wait_phase_as == 4'd9) begin
						state_k <= S_LOOKUP;
					end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_k <= S_BYPASS_REQ;
					end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_k <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
						end else begin
							state_k <= S_WRITE_COMMIT;
						end
					end else begin
						state_k <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
					end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_u != 4'd0) begin
						state_k <= saved_fl_c[4] ? S_FLUSH_STEP : S_IDLE;
					end
				end
				S_EVICT_REQ:   if (m_req_ready_b[10])   begin state_k <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[20]) begin state_k <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[17])   begin state_k <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[10]) begin state_k <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[18])   begin state_k <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (by_rsp_go_g[11]) begin state_k <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_k <= saved_fl_c[5] ? S_FLUSH_STEP : S_IDLE;
				end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[14]) begin
						state_k <= S_READ_WAIT;
					end else if (wait_phase_at == 4'd7 && set_has_dirty_ctl[16]) begin
						state_k <= S_FLUSH_RWAIT;
					end else if (wait_phase_w == 4'd8 && fl_done_r_f) begin
						state_k <= S_IDLE;
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_x > 4'd5) begin state_k <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[19])         begin state_k <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[21])       begin state_k <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (fl_evict_go_g[12]) begin
						state_k <= S_FLUSH_EVICT;
					end else begin
						state_k <= S_FLUSH_STEP;
					end
				end
				default: begin state_k <= S_IDLE; end
			endcase



			case (state)
				S_IDLE: begin
					if (accept_idle_w_b[22]) state <= S_READ_WAIT;
					else if (start_fl_g[15]) state <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_y == 4'd9) state <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[10]) state <= S_BYPASS_REQ;
					else if (hit_r_m[10]) state <= (!req_write_m[10]) ? (saved_fl_c[6] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_g != 4'd0) state <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[1])  state <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[22])    state <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[1])  state <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[11])     state <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[1])  state <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[12]) state <= S_BYPASS_RET;
				S_BYPASS_RET:  state <= saved_fl_c[8] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[15]) state <= S_READ_WAIT;
					else if (wait_phase_aa == 4'd7 && set_has_dirty_ctl[17]) state <= S_FLUSH_RWAIT;
					else if (wait_phase_ab == 4'd8 && fl_done_r_d) state <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_ac > 4'd5) state <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[1])  state <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[23])    state <= S_FLUSH_STEP;
				S_FLUSH_READ:  state <= (fl_evict_go_g[13]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state <= S_IDLE;
			endcase

			case (state_m)
				S_IDLE: begin
					if (accept_idle_w_b[23]) begin
						state_m <= S_READ_WAIT; end else if (start_fl_g[16]) begin
						state_m <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_ad == 4'd9) begin
						state_m <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_m <= S_BYPASS_REQ; end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_m <= saved_fl_c[9] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_m <= S_WRITE_COMMIT; end
					end else begin
						state_m <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_ae != 4'd0) begin
						state_m <= saved_fl_c[10] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[1])   begin state_m <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[24]) begin state_m <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[1])   begin state_m <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[12]) begin state_m <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[1])   begin state_m <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (by_rsp_go_g[13]) begin state_m <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_m <= saved_fl_c[11] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[16]) begin
						state_m <= S_READ_WAIT; end else if (wait_phase_aq == 4'd7 && set_has_dirty_ctl[18]) begin
						state_m <= S_FLUSH_RWAIT; end else if (wait_phase_ag == 4'd8 && fl_done_r_d) begin
						state_m <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_ah > 4'd5) begin state_m <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[1])         begin state_m <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[25])       begin state_m <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (fl_evict_go_g[0]) begin
						state_m <= S_FLUSH_EVICT; end else begin
						state_m <= S_FLUSH_STEP;  end
				end
				default: begin state_m <= S_IDLE; end
			endcase



			case (state_n)
				S_IDLE: begin
					if (accept_idle_w_b[15]) begin
						state_n <= S_READ_WAIT; end else if (start_fl_g[17]) begin
						state_n <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_ai == 4'd9) begin
						state_n <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_n <= S_BYPASS_REQ; end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_n <= saved_fl_c[12] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_n <= S_WRITE_COMMIT; end
					end else begin
						state_n <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_aj != 4'd0) begin
						state_n <= saved_fl_c[13] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[3])   begin state_n <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[26]) begin state_n <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[3])   begin state_n <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[13]) begin state_n <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[3])   begin state_n <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (by_rsp_go_g[14]) begin state_n <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_n <= saved_fl_c[14] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[17]) begin
						state_n <= S_READ_WAIT; end else if (wait_phase_z == 4'd7 && set_has_dirty_ctl[19]) begin
						state_n <= S_FLUSH_RWAIT; end else if (wait_phase_g == 4'd8 && fl_done_r_e) begin
						state_n <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_c > 4'd5) begin state_n <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[3])         begin state_n <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[27])       begin state_n <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (fl_evict_go_g[15]) begin
						state_n <= S_FLUSH_EVICT; end else begin
						state_n <= S_FLUSH_STEP;  end
				end
				default: begin state_n <= S_IDLE; end
			endcase



			case (state_p)
				S_IDLE: begin
					if (accept_idle_w_b[16]) begin
						state_p <= S_READ_WAIT; end else if (start_fl_g[18]) begin
						state_p <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_d == 4'd9) begin
						state_p <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_p <= S_BYPASS_REQ; end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_p <= saved_fl_c[15] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_p <= S_WRITE_COMMIT; end
					end else begin
						state_p <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_am != 4'd0) begin
						state_p <= saved_fl_c[16] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[5])   begin state_p <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[28]) begin state_p <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[5])   begin state_p <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[14]) begin state_p <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[5])   begin state_p <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (by_rsp_go_g[15]) begin state_p <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_p <= saved_fl_c[17] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[18]) begin
						state_p <= S_READ_WAIT; end else if (wait_phase_c == 4'd7 && set_has_dirty_ctl[20]) begin
						state_p <= S_FLUSH_RWAIT; end else if (wait_phase_ak == 4'd8 && fl_done_r_f) begin
						state_p <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_an > 4'd5) begin state_p <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[5])         begin state_p <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[29])       begin state_p <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (fl_evict_go_g[0]) begin
						state_p <= S_FLUSH_EVICT; end else begin
						state_p <= S_FLUSH_STEP;  end
				end
				default: begin state_p <= S_IDLE; end
			endcase



			case (state_q)
				S_IDLE: begin
					if (accept_idle_w_b[17]) begin
						state_q <= S_READ_WAIT; end else if (start_fl_g[19]) begin
						state_q <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_ag == 4'd9) begin
						state_q <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_q <= S_BYPASS_REQ; end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_q <= saved_fl_c[18] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_q <= S_WRITE_COMMIT; end
					end else begin
						state_q <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_f != 4'd0) begin
						state_q <= saved_fl_c[19] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[7])   begin state_q <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[30]) begin state_q <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[7])   begin state_q <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[15]) begin state_q <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[7])   begin state_q <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (by_rsp_go_g[0]) begin state_q <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_q <= saved_fl_c[20] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[19]) begin
						state_q <= S_READ_WAIT; end else if (wait_phase_i == 4'd7 && set_has_dirty_ctl[21]) begin
						state_q <= S_FLUSH_RWAIT; end else if (wait_phase_af == 4'd8 && fl_done_r_e) begin
						state_q <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_ar > 4'd5) begin state_q <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[7])         begin state_q <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[31])       begin state_q <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (fl_evict_go_g[1]) begin
						state_q <= S_FLUSH_EVICT; end else begin
						state_q <= S_FLUSH_STEP;  end
				end
				default: begin state_q <= S_IDLE; end
			endcase

			case (state_o)
				S_IDLE: begin
					if (accept_idle_w_b[18]) begin
						state_o <= S_READ_WAIT; end else if (start_fl_g[20]) begin
						state_o <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_af == 4'd9) begin
						state_o <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_o <= S_BYPASS_REQ; end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_o <= saved_fl_c[21] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_o <= S_WRITE_COMMIT; end
					end else begin
						state_o <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_ag != 4'd0) begin
						state_o <= saved_fl_c[22] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[11])   begin state_o <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[32]) begin state_o <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[27])   begin state_o <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[16]) begin state_o <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[28])   begin state_o <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (by_rsp_go_g[1]) begin state_o <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_o <= saved_fl_c[23] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[20]) begin
						state_o <= S_READ_WAIT; end else if (wait_phase_al == 4'd7 && set_has_dirty_ctl[22]) begin
						state_o <= S_FLUSH_RWAIT; end else if (wait_phase_c == 4'd8 && fl_done_r_d) begin
						state_o <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_an > 4'd5) begin state_o <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[29])         begin state_o <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[33])       begin state_o <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (fl_evict_go_g[2]) begin
						state_o <= S_FLUSH_EVICT; end else begin
						state_o <= S_FLUSH_STEP;  end
				end
				default: begin state_o <= S_IDLE; end
			endcase

			case (state_r)
				S_IDLE: begin
					if (accept_idle_w_b[19]) begin
						state_r <= S_READ_WAIT; end else if (start_fl_g[21]) begin
						state_r <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_c == 4'd9) begin
						state_r <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_r <= S_BYPASS_REQ; end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_r <= saved_fl_c[0] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_r <= S_WRITE_COMMIT; end
					end else begin
						state_r <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_u != 4'd0) begin
						state_r <= saved_fl_c[1] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[12])   begin state_r <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[34]) begin state_r <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[12])   begin state_r <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[17]) begin state_r <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[12])   begin state_r <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (by_rsp_go_g[2]) begin state_r <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_r <= saved_fl_c[2] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[21]) begin
						state_r <= S_READ_WAIT; end else if (wait_phase_as == 4'd7 && set_has_dirty_ctl[23]) begin
						state_r <= S_FLUSH_RWAIT; end else if (wait_phase_w == 4'd8 && fl_done_r) begin
						state_r <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_x > 4'd5) begin state_r <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[12])         begin state_r <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[35])       begin state_r <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (fl_evict_go_g[1]) begin
						state_r <= S_FLUSH_EVICT; end else begin
						state_r <= S_FLUSH_STEP;  end
				end
				default: begin state_r <= S_IDLE; end
			endcase

			case (state_u3)
				S_IDLE: begin
					if (!accept_idle_w_b[0] && start_fl_g[22])
						state_is_fl_a  <= 1'b1;
				end
				S_LOOKUP: begin
					if (!req_nc_m[18] && hit_r_m[18] && !req_write_m[18])
						state_is_fl_a  <= saved_fl_c[3];
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_y != 4'd0)
						state_is_fl_a  <= saved_fl_c[4];
				end
				S_BYPASS_RET: begin
					state_is_fl_a  <= saved_fl_c[5];
				end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[22])
						state_is_fl_a  <= 1'b0;
					else if ((wait_phase_at == 4'd7 && set_has_dirty_ctl[18]) || (wait_phase_z == 4'd8 && fl_done_r_b))
						state_is_fl_a  <= 1'b0;
				end
				S_FLUSH_WAIT: begin
					if (m_rsp_wg_q[36])
						state_is_fl_a  <= 1'b1;
				end
				S_FLUSH_READ: begin
					if (!(fl_evict_go_g[4]))
						state_is_fl_a  <= 1'b1;
				end
				default: begin end
			endcase

			case (state_u6)
				S_IDLE: begin
					if (!accept_idle_w_b[1] && start_fl_g[23])
						state_is_fl_a2 <= 1'b1;
				end
				S_LOOKUP: begin
					if (!req_nc_m[18] && hit_r_m[18] && !req_write_m[18])
						state_is_fl_a2 <= saved_fl_c[6];
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_aa != 4'd0)
						state_is_fl_a2 <= saved_fl_c[7];
				end
				S_BYPASS_RET: begin
					state_is_fl_a2 <= saved_fl_c[8];
				end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[23])
						state_is_fl_a2 <= 1'b0;
					else if ((wait_phase_ab == 4'd7 && set_has_dirty_ctl[1]) || (wait_phase_ab == 4'd8 && fl_done_r_f))
						state_is_fl_a2 <= 1'b0;
				end
				S_FLUSH_WAIT: begin
					if (m_rsp_wg_q[37])
						state_is_fl_a2 <= 1'b1;
				end
				S_FLUSH_READ: begin
					if (!(fl_evict_go_g[5]))
						state_is_fl_a2 <= 1'b1;
				end
				default: begin end
			endcase

			case (state_u7)
				S_IDLE: begin
					if (!accept_idle_w_b[2] && start_fl_g[24])
						state_is_fl_a3 <= 1'b1;
				end
				S_LOOKUP: begin
					if (!req_nc_m[18] && hit_r_m[18] && !req_write_m[18])
						state_is_fl_a3 <= saved_fl_c[9];
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_ac != 4'd0)
						state_is_fl_a3 <= saved_fl_c[10];
				end
				S_BYPASS_RET: begin
					state_is_fl_a3 <= saved_fl_c[11];
				end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[24])
						state_is_fl_a3 <= 1'b0;
					else if ((wait_phase_ad == 4'd7 && set_has_dirty_ctl[2]) || (wait_phase_ad == 4'd8 && fl_done_r_c))
						state_is_fl_a3 <= 1'b0;
				end
				S_FLUSH_WAIT: begin
					if (m_rsp_wg_q[38])
						state_is_fl_a3 <= 1'b1;
				end
				S_FLUSH_READ: begin
					if (!(fl_evict_go_g[6]))
						state_is_fl_a3 <= 1'b1;
				end
				default: begin end
			endcase

			case (st_flb_s)
				S_IDLE: begin
					if (!accept_idle_w_b[5] && start_fl_g[1]) begin
						state_is_fl_b  <= 1'b1;
						st_fl_main_g   <= 4'hF;
					end
				end
				S_LOOKUP: begin
					if (!req_nc_m[19] && hit_r_m[19] && !req_write_m[19]) begin
						state_is_fl_b  <= saved_fl_c[12];
						st_fl_main_g   <= {4{saved_fl_c[13]}};
					end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_aj != 4'd0) begin
						state_is_fl_b  <= saved_fl_c[14];
						st_fl_main_g   <= {4{saved_fl_c[15]}};
					end
				end
				S_BYPASS_RET: begin
					state_is_fl_b  <= saved_fl_c[16];
					st_fl_main_g   <= {4{saved_fl_c[17]}};
				end
				S_FLUSH_STEP: begin
					if (accept_fls_w) begin
						state_is_fl_b  <= 1'b0;
						st_fl_main_g   <= 4'd0;
					end else if ((wait_phase_z == 4'd7 && set_has_dirty_ctl[3]) || (wait_phase_l == 4'd8 && fl_done_r_b)) begin
						state_is_fl_b  <= 1'b0;
						st_fl_main_g   <= 4'd0;
					end
				end
				S_FLUSH_WAIT: begin
					if (m_rsp_wg_q[39]) begin
						state_is_fl_b  <= 1'b1;
						st_fl_main_g   <= 4'hF;
					end
				end
				S_FLUSH_READ: begin
					if (!(fl_evict_go_g[0])) begin
						state_is_fl_b  <= 1'b1;
						st_fl_main_g   <= 4'hF;
					end
				end
				default: begin end
			endcase

			case (state_u5)
				S_IDLE: begin
					if (accept_idle_w_b[0] || start_fl_g[0])
						st_idle_main_g <= 1'b0;
				end
				S_LOOKUP: begin
					if (!req_nc_m[0] && hit_r_m[0] && !req_write_m[0])
						st_idle_main_g <= !saved_fl_c[18];
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_aj != 4'd0)
						st_idle_main_g <= !saved_fl_c[19];
				end
				S_BYPASS_RET: begin
					st_idle_main_g <= !saved_fl_c[20];
				end
				S_FLUSH_STEP: begin
					if (!accept_fls_w_b[0] && wait_phase_n == 4'd8 && fl_done_r_c)
						st_idle_main_g <= 1'b1;
				end
				default: begin end
			endcase

			case (state_s)
				S_IDLE: begin
					if (accept_idle_w_b[1]) begin
						state_s <= S_READ_WAIT; end else if (start_fl_g[1]) begin
						state_s <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_af == 4'd9) begin
						state_s <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[1]) begin
						state_s <= S_BYPASS_REQ; end else if (hit_r_m[1]) begin
						if (!req_write_m[1]) begin
							state_s <= saved_fl_c[21] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_s <= S_WRITE_COMMIT; end
					end else begin
						state_s <= victim_dirty_ctl[0] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_v != 4'd0) begin
						state_s <= saved_fl_c[22] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[13])   begin state_s <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[40]) begin state_s <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[21])   begin state_s <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[18]) begin state_s <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[22])   begin state_s <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (by_rsp_go_g[0]) begin state_s <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_s <= saved_fl_c[23] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[1]) begin
						state_s <= S_READ_WAIT; end else if (wait_phase_ag == 4'd7 && set_has_dirty_ctl[4]) begin
						state_s <= S_FLUSH_RWAIT; end else if (wait_phase_ay == 4'd8 && fl_done_r_d) begin
						state_s <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_w > 4'd5) begin state_s <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[23])         begin state_s <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[41])       begin state_s <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (fl_evict_go_g[1]) begin
						state_s <= S_FLUSH_EVICT; end else begin
						state_s <= S_FLUSH_STEP;  end
				end
				default: begin state_s <= S_IDLE; end
			endcase

			case (state_t)
				S_IDLE: begin
					if (accept_idle_w_b[2]) state_t <= S_READ_WAIT;
					else if (start_fl_g[2]) state_t <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_ac == 4'd9) state_t <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[2]) state_t <= S_BYPASS_REQ;
					else if (hit_r_m[2]) state_t <= (!req_write_m[2]) ? (saved_fl_c[0] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_t <= victim_dirty_ctl[1] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_ac != 4'd0) state_t <= saved_fl_c[1] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[9])  state_t <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[42])    state_t <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[9])  state_t <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[19])    state_t <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[9])  state_t <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[1]) state_t <= S_BYPASS_RET;
				S_BYPASS_RET:  state_t <= saved_fl_c[2] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[2]) state_t <= S_READ_WAIT;
					else if (wait_phase_ac == 4'd7 && set_has_dirty_ctl[5]) state_t <= S_FLUSH_RWAIT;
					else if (wait_phase_i == 4'd8 && fl_done_r) state_t <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_i > 4'd5) state_t <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[9])  state_t <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[43])    state_t <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_t <= (fl_evict_go_g[2]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_t <= S_IDLE;
			endcase
			case (state_t_2)
				S_IDLE: begin
					if (accept_idle_w_b[3]) state_t_2 <= S_READ_WAIT;
					else if (start_fl_g[3]) state_t_2 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_i == 4'd9) state_t_2 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[3]) state_t_2 <= S_BYPASS_REQ;
					else if (hit_r_m[3]) state_t_2 <= (!req_write_m[3]) ? (saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_t_2 <= victim_dirty_ctl[2] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_i != 4'd0) state_t_2 <= saved_fl_c[4] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[9])  state_t_2 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[44])    state_t_2 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[9])  state_t_2 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[20])    state_t_2 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[9])  state_t_2 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[2]) state_t_2 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_t_2 <= saved_fl_c[5] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[3]) state_t_2 <= S_READ_WAIT;
					else if (wait_phase_i == 4'd7 && set_has_dirty_ctl[6]) state_t_2 <= S_FLUSH_RWAIT;
					else if (wait_phase_i == 4'd8 && fl_done_r_e) state_t_2 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_i > 4'd5) state_t_2 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[9])  state_t_2 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[45])    state_t_2 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_t_2 <= (fl_evict_go_g[3]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_t_2 <= S_IDLE;
			endcase
			case (state_t_st)
				S_IDLE: begin
					if (accept_idle_w_b[4]) state_t_st <= S_READ_WAIT;
					else if (start_fl_g[4]) state_t_st <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_i == 4'd9) state_t_st <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[4]) state_t_st <= S_BYPASS_REQ;
					else if (hit_r_m[4]) state_t_st <= (!req_write_m[4]) ? (saved_fl_c[6] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_t_st <= victim_dirty_ctl[3] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_i != 4'd0) state_t_st <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[37])  state_t_st <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[46])    state_t_st <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[37])  state_t_st <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[21])    state_t_st <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[37])  state_t_st <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[3]) state_t_st <= S_BYPASS_RET;
				S_BYPASS_RET:  state_t_st <= saved_fl_c[8] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[4]) state_t_st <= S_READ_WAIT;
					else if (wait_phase_i == 4'd7 && set_has_dirty_ctl[7]) state_t_st <= S_FLUSH_RWAIT;
					else if (wait_phase_i == 4'd8 && fl_done_r_e) state_t_st <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_i > 4'd5) state_t_st <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[37])  state_t_st <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[47])    state_t_st <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_t_st <= (fl_evict_go_g[4]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_t_st <= S_IDLE;
			endcase

			case (state_u)
				S_IDLE: begin
					if (accept_idle_w_b[5]) state_u <= S_READ_WAIT;
					else if (start_fl_g[5]) state_u <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_aw == 4'd9) state_u <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[5]) state_u <= S_BYPASS_REQ;
					else if (hit_r_m[5]) state_u <= (!req_write_m[5]) ? (saved_fl_c[9] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_u <= victim_dirty_ctl[4] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_ax != 4'd0) state_u <= saved_fl_c[10] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[20]) state_u <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[48])    state_u <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[10]) state_u <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[22])    state_u <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[17]) state_u <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[4]) state_u <= S_BYPASS_RET;
				S_BYPASS_RET:  state_u <= saved_fl_c[11] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[5]) state_u <= S_READ_WAIT;
					else if (wait_phase_ay == 4'd7 && set_has_dirty_ctl[8]) state_u <= S_FLUSH_RWAIT;
					else if (wait_phase_ab == 4'd8 && fl_done_r_c) state_u <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_v > 4'd5) state_u <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[18]) state_u <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[49])    state_u <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_u <= (fl_evict_go_g[5]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_u <= S_IDLE;
			endcase

			case (state_u2)
				S_IDLE: begin
					if (accept_idle_w_b[6]) state_u2 <= S_READ_WAIT;
					else if (start_fl_g[6]) state_u2 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_z == 4'd9) state_u2 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[6]) state_u2 <= S_BYPASS_REQ;
					else if (hit_r_m[6]) state_u2 <= (!req_write_m[6]) ? (saved_fl_c[12] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_u2 <= victim_dirty_ctl[5] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_z != 4'd0) state_u2 <= saved_fl_c[13] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[19]) state_u2 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[50])    state_u2 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[20]) state_u2 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[23])    state_u2 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[10]) state_u2 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[5]) state_u2 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_u2 <= saved_fl_c[14] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[6]) state_u2 <= S_READ_WAIT;
					else if (wait_phase_ac == 4'd7 && set_has_dirty_ctl[9]) state_u2 <= S_FLUSH_RWAIT;
					else if (wait_phase_aw == 4'd8 && fl_done_r_d) state_u2 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_ax > 4'd5) state_u2 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[17]) state_u2 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[51])    state_u2 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_u2 <= (fl_evict_go_g[6]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_u2 <= S_IDLE;
			endcase

			case (state_v)
				S_IDLE: begin
					if (accept_idle_w_b[7]) state_v <= S_READ_WAIT;
					else if (start_fl_g[7]) state_v <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_i == 4'd9) state_v <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[7]) state_v <= S_BYPASS_REQ;
					else if (hit_r_m[7]) state_v <= (!req_write_m[7]) ? (saved_fl_c[15] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_v <= victim_dirty_ctl[6] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_i != 4'd0) state_v <= saved_fl_c[16] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[30]) state_v <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[52])    state_v <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[31]) state_v <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[24])    state_v <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[32]) state_v <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[6]) state_v <= S_BYPASS_RET;
				S_BYPASS_RET:  state_v <= saved_fl_c[17] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[7]) state_v <= S_READ_WAIT;
					else if (wait_phase_i == 4'd7 && set_has_dirty_ctl[10]) state_v <= S_FLUSH_RWAIT;
					else if (wait_phase_i == 4'd8 && fl_done_r) state_v <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_i > 4'd5) state_v <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[33]) state_v <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[53])    state_v <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_v <= (fl_evict_go_g[7]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_v <= S_IDLE;
			endcase

			case (state_w)
				S_IDLE: begin
					if (accept_idle_w_b[8]) state_w <= S_READ_WAIT;
					else if (start_fl_g[8]) state_w <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_ay == 4'd9) state_w <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[8]) state_w <= S_BYPASS_REQ;
					else if (hit_r_m[8]) state_w <= (!req_write_m[8]) ? (saved_fl_c[18] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_w <= victim_dirty_ctl[7] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_ad != 4'd0) state_w <= saved_fl_c[19] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[12]) state_w <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[54])    state_w <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[12]) state_w <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[25])    state_w <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[12]) state_w <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[7]) state_w <= S_BYPASS_RET;
				S_BYPASS_RET:  state_w <= saved_fl_c[20] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[8]) state_w <= S_READ_WAIT;
					else if (wait_phase_v == 4'd7 && set_has_dirty_ctl[11]) state_w <= S_FLUSH_RWAIT;
					else if (wait_phase_z == 4'd8 && fl_done_r_e) state_w <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_au > 4'd5) state_w <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[12]) state_w <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[55])    state_w <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_w <= (fl_evict_go_g[8]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_w <= S_IDLE;
			endcase

			case (state_x)
				S_IDLE: begin
					if (accept_idle_w_b[9]) state_x <= S_READ_WAIT;
					else if (start_fl_g[9]) state_x <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_ae == 4'd9) state_x <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[9]) state_x <= S_BYPASS_REQ;
					else if (hit_r_m[9]) state_x <= (!req_write_m[9]) ? (saved_fl_c[21] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_x <= victim_dirty_ctl[8] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_ae != 4'd0) state_x <= saved_fl_c[22] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[13]) state_x <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[56])    state_x <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[21]) state_x <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[26])    state_x <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[22]) state_x <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[8]) state_x <= S_BYPASS_RET;
				S_BYPASS_RET:  state_x <= saved_fl_c[23] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[9]) state_x <= S_READ_WAIT;
					else if (wait_phase_ae == 4'd7 && set_has_dirty_ctl[12]) state_x <= S_FLUSH_RWAIT;
					else if (wait_phase_av == 4'd8 && fl_done_r_c) state_x <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_aw > 4'd5) state_x <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[23]) state_x <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[57])    state_x <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_x <= (fl_evict_go_g[9]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_x <= S_IDLE;
			endcase

			case (state_y)
				S_IDLE: begin
					if (accept_idle_w_b[10]) state_y <= S_READ_WAIT;
					else if (start_fl_g[10]) state_y <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_d == 4'd9) state_y <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[10]) state_y <= S_BYPASS_REQ;
					else if (hit_r_m[10]) state_y <= (!req_write_m[10]) ? (saved_fl_c[0] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y <= victim_dirty_ctl[9] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_d != 4'd0) state_y <= saved_fl_c[1] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[14]) state_y <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[58])    state_y <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[24]) state_y <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[27])    state_y <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[25]) state_y <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[9]) state_y <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y <= saved_fl_c[2] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[10]) state_y <= S_READ_WAIT;
					else if (wait_phase_d == 4'd7 && set_has_dirty_ctl[13]) state_y <= S_FLUSH_RWAIT;
					else if (wait_phase_d == 4'd8 && fl_done_r_d) state_y <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_d > 4'd5) state_y <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[26]) state_y <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[59])    state_y <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y <= (fl_evict_go_g[10]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y <= S_IDLE;
			endcase

			case (state_y2)
				S_IDLE: begin
					if (accept_idle_w_b[11]) state_y2 <= S_READ_WAIT;
					else if (start_fl_g[11]) state_y2 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_af == 4'd9) state_y2 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[11]) state_y2 <= S_BYPASS_REQ;
					else if (hit_r_m[11]) state_y2 <= (!req_write_m[11]) ? (saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y2 <= victim_dirty_ctl[10] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_af != 4'd0) state_y2 <= saved_fl_c[4] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[14]) state_y2 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[60])    state_y2 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[24]) state_y2 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[28])    state_y2 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[25]) state_y2 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[10]) state_y2 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y2 <= saved_fl_c[5] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[11]) state_y2 <= S_READ_WAIT;
					else if (wait_phase_af == 4'd7 && set_has_dirty_ctl[14]) state_y2 <= S_FLUSH_RWAIT;
					else if (wait_phase_af == 4'd8 && fl_done_r) state_y2 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_ax > 4'd5) state_y2 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[26]) state_y2 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[61])    state_y2 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y2 <= (fl_evict_go_g[11]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y2 <= S_IDLE;
			endcase

			case (state_t2)
				S_IDLE: begin
					if (accept_idle_w_b[12]) state_t2 <= S_READ_WAIT;
					else if (start_fl_g[12]) state_t2 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_ay == 4'd9) state_t2 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[12]) state_t2 <= S_BYPASS_REQ;
					else if (hit_r_m[12]) state_t2 <= (!req_write_m[12]) ? (saved_fl_c[6] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_t2 <= victim_dirty_ctl[11] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_az != 4'd0) state_t2 <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[9])  state_t2 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[62])    state_t2 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[9])  state_t2 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[29])    state_t2 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[9])  state_t2 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[11]) state_t2 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_t2 <= saved_fl_c[8] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[12]) state_t2 <= S_READ_WAIT;
					else if (wait_phase_v == 4'd7 && set_has_dirty_ctl[15]) state_t2 <= S_FLUSH_RWAIT;
					else if (wait_phase_z == 4'd8 && fl_done_r_e) state_t2 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_au > 4'd5) state_t2 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[9])  state_t2 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[63])    state_t2 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_t2 <= (fl_evict_go_g[12]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_t2 <= S_IDLE;
			endcase

			case (state_x2)
				S_IDLE: begin
					if (accept_idle_w_b[13]) state_x2 <= S_READ_WAIT;
					else if (start_fl_g[13]) state_x2 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_av == 4'd9) state_x2 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[13]) state_x2 <= S_BYPASS_REQ;
					else if (hit_r_m[13]) state_x2 <= (!req_write_m[13]) ? (saved_fl_c[9] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_x2 <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_aw != 4'd0) state_x2 <= saved_fl_c[10] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[13]) state_x2 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[0])    state_x2 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[21]) state_x2 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[30])    state_x2 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[22]) state_x2 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[12]) state_x2 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_x2 <= saved_fl_c[11] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[13]) state_x2 <= S_READ_WAIT;
					else if (wait_phase_ax == 4'd7 && set_has_dirty_ctl[16]) state_x2 <= S_FLUSH_RWAIT;
					else if (wait_phase_ay == 4'd8 && fl_done_r_c) state_x2 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_az > 4'd5) state_x2 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[23]) state_x2 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[1])    state_x2 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_x2 <= (fl_evict_go_g[13]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_x2 <= S_IDLE;
			endcase

			case (state_z)
				S_IDLE: begin
					if (accept_idle_w_b[14]) state_z <= S_READ_WAIT;
					else if (start_fl_g[14]) state_z <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_x == 4'd9) state_z <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[14]) state_z <= S_BYPASS_REQ;
					else if (hit_r_m[14]) state_z <= (!req_write_m[14]) ? (saved_fl_c[12] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_z <= victim_dirty_ctl[13] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_x != 4'd0) state_z <= saved_fl_c[13] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[2])  state_z <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[2])    state_z <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[2])  state_z <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[31])     state_z <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[2])  state_z <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[13]) state_z <= S_BYPASS_RET;
				S_BYPASS_RET:  state_z <= saved_fl_c[14] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[14]) state_z <= S_READ_WAIT;
					else if (wait_phase_x == 4'd7 && set_has_dirty_ctl[17]) state_z <= S_FLUSH_RWAIT;
					else if (wait_phase_x == 4'd8 && fl_done_r_d) state_z <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_x > 4'd5) state_z <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[2])  state_z <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[3])    state_z <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_z <= (fl_evict_go_g[14]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_z <= S_IDLE;
			endcase

			case (state_z2)
				S_IDLE: begin
					if (accept_idle_w_b[15]) state_z2 <= S_READ_WAIT;
					else if (start_fl_g[15]) state_z2 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_v == 4'd9) state_z2 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[15]) state_z2 <= S_BYPASS_REQ;
					else if (hit_r_m[15]) state_z2 <= (!req_write_m[15]) ? (saved_fl_c[15] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_z2 <= victim_dirty_ctl[14] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_z != 4'd0) state_z2 <= saved_fl_c[16] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[2])  state_z2 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[4])    state_z2 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[2])  state_z2 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[32])     state_z2 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[2])  state_z2 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[14]) state_z2 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_z2 <= saved_fl_c[17] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[15]) state_z2 <= S_READ_WAIT;
					else if (wait_phase_au == 4'd7 && set_has_dirty_ctl[18]) state_z2 <= S_FLUSH_RWAIT;
					else if (wait_phase_av == 4'd8 && fl_done_r) state_z2 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_aw > 4'd5) state_z2 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[2])  state_z2 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[5])    state_z2 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_z2 <= (fl_evict_go_g[15]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_z2 <= S_IDLE;
			endcase
			case (state_z2_2)
				S_IDLE: begin
					if (accept_idle_w_b[16]) state_z2_2 <= S_READ_WAIT;
					else if (start_fl_g[16]) state_z2_2 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_ax == 4'd9) state_z2_2 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[16]) state_z2_2 <= S_BYPASS_REQ;
					else if (hit_r_m[16]) state_z2_2 <= (!req_write_m[16]) ? (saved_fl_c[18] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_z2_2 <= victim_dirty_ctl[15] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_ay != 4'd0) state_z2_2 <= saved_fl_c[19] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[2])  state_z2_2 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[6])    state_z2_2 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[2])  state_z2_2 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[33])     state_z2_2 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[2])  state_z2_2 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[15]) state_z2_2 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_z2_2 <= saved_fl_c[20] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[16]) state_z2_2 <= S_READ_WAIT;
					else if (wait_phase_az == 4'd7 && set_has_dirty_ctl[19]) state_z2_2 <= S_FLUSH_RWAIT;
					else if (wait_phase_v == 4'd8 && fl_done_r_e) state_z2_2 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_z > 4'd5) state_z2_2 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[2])  state_z2_2 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[7])    state_z2_2 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_z2_2 <= (fl_evict_go_g[0]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_z2_2 <= S_IDLE;
			endcase
			case (state_z2_3)
				S_IDLE: begin
					if (accept_idle_w_b[17]) state_z2_3 <= S_READ_WAIT;
					else if (start_fl_g[17]) state_z2_3 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_au == 4'd9) state_z2_3 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[17]) state_z2_3 <= S_BYPASS_REQ;
					else if (hit_r_m[17]) state_z2_3 <= (!req_write_m[17]) ? (saved_fl_c[21] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_z2_3 <= victim_dirty_ctl[16] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_av != 4'd0) state_z2_3 <= saved_fl_c[22] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[38])  state_z2_3 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[8])    state_z2_3 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[38])  state_z2_3 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[34])     state_z2_3 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[38])  state_z2_3 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[0]) state_z2_3 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_z2_3 <= saved_fl_c[23] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[17]) state_z2_3 <= S_READ_WAIT;
					else if (wait_phase_v == 4'd7 && set_has_dirty_ctl[20]) state_z2_3 <= S_FLUSH_RWAIT;
					else if (wait_phase_v == 4'd8 && fl_done_r_e) state_z2_3 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_v > 4'd5) state_z2_3 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[38])  state_z2_3 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[9])    state_z2_3 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_z2_3 <= (fl_evict_go_g[1]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_z2_3 <= S_IDLE;
			endcase
			case (state_z2_4)
				S_IDLE: begin
					if (accept_idle_w_b[18]) state_z2_4 <= S_READ_WAIT;
					else if (start_fl_g[18]) state_z2_4 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_v == 4'd9) state_z2_4 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[18]) state_z2_4 <= S_BYPASS_REQ;
					else if (hit_r_m[18]) state_z2_4 <= (!req_write_m[18]) ? (saved_fl_c[0] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_z2_4 <= victim_dirty_ctl[17] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase != 4'd0) state_z2_4 <= saved_fl_c[1] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[36])  state_z2_4 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[10])    state_z2_4 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[36])  state_z2_4 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[35])     state_z2_4 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[36])  state_z2_4 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[1]) state_z2_4 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_z2_4 <= saved_fl_c[2] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[18]) state_z2_4 <= S_READ_WAIT;
					else if (wait_phase == 4'd7 && set_has_dirty_ctl[21]) state_z2_4 <= S_FLUSH_RWAIT;
					else if (wait_phase == 4'd8 && fl_done_r_e) state_z2_4 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase > 4'd5) state_z2_4 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[36])  state_z2_4 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[11])    state_z2_4 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_z2_4 <= (fl_evict_go_g[2]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_z2_4 <= S_IDLE;
			endcase

			case (state_t3)
				S_IDLE: begin
					if (accept_idle_w_b[19]) state_t3 <= S_READ_WAIT;
					else if (start_fl_g[19]) state_t3 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_g == 4'd9) state_t3 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[19]) state_t3 <= S_BYPASS_REQ;
					else if (hit_r_m[19]) state_t3 <= (!req_write_m[19]) ? (saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_t3 <= victim_dirty_ctl[18] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_g != 4'd0) state_t3 <= saved_fl_c[4] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[15]) state_t3 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[12])    state_t3 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[17]) state_t3 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[36])    state_t3 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[18]) state_t3 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[2]) state_t3 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_t3 <= saved_fl_c[5] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[19]) state_t3 <= S_READ_WAIT;
					else if (wait_phase_g == 4'd7 && set_has_dirty_ctl[22]) state_t3 <= S_FLUSH_RWAIT;
					else if (wait_phase_g == 4'd8 && fl_done_r_c) state_t3 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_g > 4'd5) state_t3 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[19]) state_t3 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[13])    state_t3 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_t3 <= (fl_evict_go_g[3]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_t3 <= S_IDLE;
			endcase
			case (state_t3_2)
				S_IDLE: begin
					if (accept_idle_w_b[20]) state_t3_2 <= S_READ_WAIT;
					else if (start_fl_g[20]) state_t3_2 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_aw == 4'd9) state_t3_2 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[20]) state_t3_2 <= S_BYPASS_REQ;
					else if (hit_r_m[20]) state_t3_2 <= (!req_write_m[20]) ? (saved_fl_c[6] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_t3_2 <= victim_dirty_ctl[19] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_ax != 4'd0) state_t3_2 <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[20]) state_t3_2 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[14])    state_t3_2 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[21]) state_t3_2 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[37])    state_t3_2 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[22]) state_t3_2 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[3]) state_t3_2 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_t3_2 <= saved_fl_c[8] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[20]) state_t3_2 <= S_READ_WAIT;
					else if (wait_phase_ay == 4'd7 && set_has_dirty_ctl[23]) state_t3_2 <= S_FLUSH_RWAIT;
					else if (wait_phase_az == 4'd8 && fl_done_r_d) state_t3_2 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_v > 4'd5) state_t3_2 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[23]) state_t3_2 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[15])    state_t3_2 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_t3_2 <= (fl_evict_go_g[4]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_t3_2 <= S_IDLE;
			endcase
			case (state_t3_st)
				S_IDLE: begin
					if (accept_idle_w_b[21]) state_t3_st <= S_READ_WAIT;
					else if (start_fl_g[21]) state_t3_st <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_ae == 4'd9) state_t3_st <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[21]) state_t3_st <= S_BYPASS_REQ;
					else if (hit_r_m[21]) state_t3_st <= (!req_write_m[21]) ? (saved_fl_c[9] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_t3_st <= victim_dirty_ctl[20] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_j != 4'd0) state_t3_st <= saved_fl_c[10] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[39]) state_t3_st <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[16])    state_t3_st <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[39]) state_t3_st <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[38])    state_t3_st <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[39]) state_t3_st <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[4]) state_t3_st <= S_BYPASS_RET;
				S_BYPASS_RET:  state_t3_st <= saved_fl_c[11] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[21]) state_t3_st <= S_READ_WAIT;
					else if (wait_phase_j == 4'd7 && set_has_dirty_ctl[19]) state_t3_st <= S_FLUSH_RWAIT;
					else if (wait_phase_j == 4'd8 && fl_done_r) state_t3_st <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_j > 4'd5) state_t3_st <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[39]) state_t3_st <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[17])    state_t3_st <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_t3_st <= (fl_evict_go_g[5]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_t3_st <= S_IDLE;
			endcase
			case (state_t3_st2)
				S_IDLE: begin
					if (accept_idle_w_b[22]) state_t3_st2 <= S_READ_WAIT;
					else if (start_fl_g[22]) state_t3_st2 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_j == 4'd9) state_t3_st2 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[22]) state_t3_st2 <= S_BYPASS_REQ;
					else if (hit_r_m[22]) state_t3_st2 <= (!req_write_m[22]) ? (saved_fl_c[12] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_t3_st2 <= victim_dirty_ctl[21] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_j != 4'd0) state_t3_st2 <= saved_fl_c[13] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[38]) state_t3_st2 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[18])    state_t3_st2 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[38]) state_t3_st2 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[39])    state_t3_st2 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[38]) state_t3_st2 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[5]) state_t3_st2 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_t3_st2 <= saved_fl_c[14] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[22]) state_t3_st2 <= S_READ_WAIT;
					else if (wait_phase_j == 4'd7 && set_has_dirty_ctl[1]) state_t3_st2 <= S_FLUSH_RWAIT;
					else if (wait_phase_j == 4'd8 && fl_done_r_e) state_t3_st2 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_j > 4'd5) state_t3_st2 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[38]) state_t3_st2 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[19])    state_t3_st2 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_t3_st2 <= (fl_evict_go_g[6]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_t3_st2 <= S_IDLE;
			endcase

			case (state_u3)
				S_IDLE: begin
					if (accept_idle_w_b[23]) state_u3 <= S_READ_WAIT;
					else if (start_fl_g[23]) state_u3 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_z == 4'd9) state_u3 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[23]) state_u3 <= S_BYPASS_REQ;
					else if (hit_r_m[23]) state_u3 <= (!req_write_m[23]) ? (saved_fl_c[15] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_u3 <= victim_dirty_ctl[22] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_au != 4'd0) state_u3 <= saved_fl_c[16] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[18]) state_u3 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[20])    state_u3 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[19]) state_u3 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[40])    state_u3 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[20]) state_u3 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[6]) state_u3 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_u3 <= saved_fl_c[17] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[23]) state_u3 <= S_READ_WAIT;
					else if (wait_phase_h == 4'd7 && set_has_dirty_ctl[2]) state_u3 <= S_FLUSH_RWAIT;
					else if (wait_phase_h == 4'd8 && fl_done_r_c) state_u3 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_h > 4'd5) state_u3 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[10]) state_u3 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[21])    state_u3 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_u3 <= (fl_evict_go_g[7]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_u3 <= S_IDLE;
			endcase
			case (state_u3_2)
				S_IDLE: begin
					if (accept_idle_w_b[24]) state_u3_2 <= S_READ_WAIT;
					else if (start_fl_g[24]) state_u3_2 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_h == 4'd9) state_u3_2 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[0]) state_u3_2 <= S_BYPASS_REQ;
					else if (hit_r_m[0]) state_u3_2 <= (!req_write_m[0]) ? (saved_fl_c[18] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_u3_2 <= victim_dirty_ctl[23] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_h != 4'd0) state_u3_2 <= saved_fl_c[19] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[17]) state_u3_2 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[22])    state_u3_2 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[18]) state_u3_2 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[41])    state_u3_2 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[19]) state_u3_2 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[7]) state_u3_2 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_u3_2 <= saved_fl_c[20] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[24]) state_u3_2 <= S_READ_WAIT;
					else if (wait_phase_h == 4'd7 && set_has_dirty_ctl[3]) state_u3_2 <= S_FLUSH_RWAIT;
					else if (wait_phase_h == 4'd8 && fl_done_r_d) state_u3_2 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_h > 4'd5) state_u3_2 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[20]) state_u3_2 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[23])    state_u3_2 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_u3_2 <= (fl_evict_go_g[8]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_u3_2 <= S_IDLE;
			endcase
			case (state_u3_3)
				S_IDLE: begin
					if (accept_idle_w_b[25]) state_u3_3 <= S_READ_WAIT;
					else if (start_fl_g[25]) state_u3_3 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_h == 4'd9) state_u3_3 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[1]) state_u3_3 <= S_BYPASS_REQ;
					else if (hit_r_m[1]) state_u3_3 <= (!req_write_m[1]) ? (saved_fl_c[21] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_u3_3 <= victim_dirty_ctl[0] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_h != 4'd0) state_u3_3 <= saved_fl_c[22] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[10]) state_u3_3 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[24])    state_u3_3 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[17]) state_u3_3 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[42])    state_u3_3 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[18]) state_u3_3 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[8]) state_u3_3 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_u3_3 <= saved_fl_c[23] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[25]) state_u3_3 <= S_READ_WAIT;
					else if (wait_phase_h == 4'd7 && set_has_dirty_ctl[4]) state_u3_3 <= S_FLUSH_RWAIT;
					else if (wait_phase_h == 4'd8 && fl_done_r) state_u3_3 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_h > 4'd5) state_u3_3 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[19]) state_u3_3 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[25])    state_u3_3 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_u3_3 <= (fl_evict_go_g[9]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_u3_3 <= S_IDLE;
			endcase

			case (state_v2)
				S_IDLE: begin
					if (accept_idle_w_b[26]) state_v2 <= S_READ_WAIT;
					else if (start_fl_g[26]) state_v2 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_i == 4'd9) state_v2 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[2]) state_v2 <= S_BYPASS_REQ;
					else if (hit_r_m[2]) state_v2 <= (!req_write_m[2]) ? (saved_fl_c[0] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_v2 <= victim_dirty_ctl[1] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_i != 4'd0) state_v2 <= saved_fl_c[1] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[34]) state_v2 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[26])    state_v2 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[35]) state_v2 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[43])    state_v2 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[11]) state_v2 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[9]) state_v2 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_v2 <= saved_fl_c[2] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[26]) state_v2 <= S_READ_WAIT;
					else if (wait_phase_i == 4'd7 && set_has_dirty_ctl[5]) state_v2 <= S_FLUSH_RWAIT;
					else if (wait_phase_i == 4'd8 && fl_done_r_e) state_v2 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_i > 4'd5) state_v2 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[27]) state_v2 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[27])    state_v2 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_v2 <= (fl_evict_go_g[10]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_v2 <= S_IDLE;
			endcase

			case (state_w2)
				S_IDLE: begin
					if (accept_idle_w_b[27]) state_w2 <= S_READ_WAIT;
					else if (start_fl_g[27]) state_w2 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_ai == 4'd9) state_w2 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[3]) state_w2 <= S_BYPASS_REQ;
					else if (hit_r_m[3]) state_w2 <= (!req_write_m[3]) ? (saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_w2 <= victim_dirty_ctl[2] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_ai != 4'd0) state_w2 <= saved_fl_c[4] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[12]) state_w2 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[28])    state_w2 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[12]) state_w2 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[44])    state_w2 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[12]) state_w2 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[10]) state_w2 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_w2 <= saved_fl_c[5] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[27]) state_w2 <= S_READ_WAIT;
					else if (wait_phase_aj == 4'd7 && set_has_dirty_ctl[6]) state_w2 <= S_FLUSH_RWAIT;
					else if (wait_phase_y == 4'd8 && fl_done_r_c) state_w2 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_y > 4'd5) state_w2 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[12]) state_w2 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[29])    state_w2 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_w2 <= (fl_evict_go_g[11]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_w2 <= S_IDLE;
			endcase

			case (state_x3)
				S_IDLE: begin
					if (accept_idle_w_b[0]) state_x3 <= S_READ_WAIT;
					else if (start_fl_g[28]) state_x3 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase == 4'd9) state_x3 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[4]) state_x3 <= S_BYPASS_REQ;
					else if (hit_r_m[4]) state_x3 <= (!req_write_m[4]) ? (saved_fl_c[6] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_x3 <= victim_dirty_ctl[3] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase != 4'd0) state_x3 <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[13]) state_x3 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[30])    state_x3 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[21]) state_x3 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[45])    state_x3 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[22]) state_x3 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[11]) state_x3 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_x3 <= saved_fl_c[8] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[28]) state_x3 <= S_READ_WAIT;
					else if (wait_phase == 4'd7 && set_has_dirty_ctl[7]) state_x3 <= S_FLUSH_RWAIT;
					else if (wait_phase == 4'd8 && fl_done_r_d) state_x3 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase > 4'd5) state_x3 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[23]) state_x3 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[31])    state_x3 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_x3 <= (fl_evict_go_g[12]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_x3 <= S_IDLE;
			endcase

			case (state_y3)
				S_IDLE: begin
					if (accept_idle_w_b[1]) state_y3 <= S_READ_WAIT;
					else if (start_fl_g[29]) state_y3 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_av == 4'd9) state_y3 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[5]) state_y3 <= S_BYPASS_REQ;
					else if (hit_r_m[5]) state_y3 <= (!req_write_m[5]) ? (saved_fl_c[9] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y3 <= victim_dirty_ctl[4] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_aw != 4'd0) state_y3 <= saved_fl_c[10] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[14]) state_y3 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[32])    state_y3 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[24]) state_y3 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[46])    state_y3 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[25]) state_y3 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[12]) state_y3 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y3 <= saved_fl_c[11] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[29]) state_y3 <= S_READ_WAIT;
					else if (wait_phase_ax == 4'd7 && set_has_dirty_ctl[8]) state_y3 <= S_FLUSH_RWAIT;
					else if (wait_phase_ay == 4'd8 && fl_done_r) state_y3 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_az > 4'd5) state_y3 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[26]) state_y3 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[33])    state_y3 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y3 <= (fl_evict_go_g[13]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y3 <= S_IDLE;
			endcase
			case (state_y3_2)
				S_IDLE: begin
					if (accept_idle_w_b[2]) state_y3_2 <= S_READ_WAIT;
					else if (start_fl_g[30]) state_y3_2 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_v == 4'd9) state_y3_2 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[6]) state_y3_2 <= S_BYPASS_REQ;
					else if (hit_r_m[6]) state_y3_2 <= (!req_write_m[6]) ? (saved_fl_c[12] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y3_2 <= victim_dirty_ctl[5] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_z != 4'd0) state_y3_2 <= saved_fl_c[13] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[14]) state_y3_2 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[34])    state_y3_2 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[24]) state_y3_2 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[47])    state_y3_2 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[25]) state_y3_2 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[13]) state_y3_2 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y3_2 <= saved_fl_c[14] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[30]) state_y3_2 <= S_READ_WAIT;
					else if (wait_phase_au == 4'd7 && set_has_dirty_ctl[9]) state_y3_2 <= S_FLUSH_RWAIT;
					else if (wait_phase_av == 4'd8 && fl_done_r_e) state_y3_2 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_aw > 4'd5) state_y3_2 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[26]) state_y3_2 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[35])    state_y3_2 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y3_2 <= (fl_evict_go_g[14]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y3_2 <= S_IDLE;
			endcase

			case (state_y4)
				S_IDLE: begin
					if (accept_idle_w_b[3]) state_y4 <= S_READ_WAIT;
					else if (start_fl_g[31]) state_y4 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_aa == 4'd9) state_y4 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[7]) state_y4 <= S_BYPASS_REQ;
					else if (hit_r_m[7]) state_y4 <= (!req_write_m[7]) ? (saved_fl_c[15] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y4 <= victim_dirty_ctl[6] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_aa != 4'd0) state_y4 <= saved_fl_c[16] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[14]) state_y4 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[36])    state_y4 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[24]) state_y4 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[0])    state_y4 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[25]) state_y4 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[14]) state_y4 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y4 <= saved_fl_c[17] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[31]) state_y4 <= S_READ_WAIT;
					else if (wait_phase_aa == 4'd7 && set_has_dirty_ctl[10]) state_y4 <= S_FLUSH_RWAIT;
					else if (wait_phase_ax == 4'd8 && fl_done_r_c) state_y4 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_ay > 4'd5) state_y4 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[26]) state_y4 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[37])    state_y4 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y4 <= (fl_evict_go_g[15]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y4 <= S_IDLE;
			endcase

			case (state_y5)
				S_IDLE: begin
					if (accept_idle_w_b[4]) state_y5 <= S_READ_WAIT;
					else if (start_fl_g[32]) state_y5 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_az == 4'd9) state_y5 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[8]) state_y5 <= S_BYPASS_REQ;
					else if (hit_r_m[8]) state_y5 <= (!req_write_m[8]) ? (saved_fl_c[18] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y5 <= victim_dirty_ctl[7] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_v != 4'd0) state_y5 <= saved_fl_c[19] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[14]) state_y5 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[38])    state_y5 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[24]) state_y5 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[1])    state_y5 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[25]) state_y5 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[15]) state_y5 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y5 <= saved_fl_c[20] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[0]) state_y5 <= S_READ_WAIT;
					else if (wait_phase_z == 4'd7 && set_has_dirty_ctl[11]) state_y5 <= S_FLUSH_RWAIT;
					else if (wait_phase_au == 4'd8 && fl_done_r_d) state_y5 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_av > 4'd5) state_y5 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[26]) state_y5 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[39])    state_y5 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y5 <= (fl_evict_go_g[0]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y5 <= S_IDLE;
			endcase
			case (state_y5_2)
				S_IDLE: begin
					if (accept_idle_w_b[5]) state_y5_2 <= S_READ_WAIT;
					else if (start_fl_g[33]) state_y5_2 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_aw == 4'd9) state_y5_2 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[9]) state_y5_2 <= S_BYPASS_REQ;
					else if (hit_r_m[9]) state_y5_2 <= (!req_write_m[9]) ? (saved_fl_c[21] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y5_2 <= victim_dirty_ctl[8] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_ax != 4'd0) state_y5_2 <= saved_fl_c[22] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[14]) state_y5_2 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[40])    state_y5_2 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[24]) state_y5_2 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[2])    state_y5_2 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[25]) state_y5_2 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[0]) state_y5_2 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y5_2 <= saved_fl_c[23] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[1]) state_y5_2 <= S_READ_WAIT;
					else if (wait_phase_ay == 4'd7 && set_has_dirty_ctl[12]) state_y5_2 <= S_FLUSH_RWAIT;
					else if (wait_phase_l == 4'd8 && fl_done_r) state_y5_2 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_l > 4'd5) state_y5_2 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[26]) state_y5_2 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[41])    state_y5_2 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y5_2 <= (fl_evict_go_g[1]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y5_2 <= S_IDLE;
			endcase

			case (state_u4)
				S_IDLE: begin
					if (accept_idle_w_b[6]) state_u4 <= S_READ_WAIT;
					else if (start_fl_g[34]) state_u4 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_az == 4'd9) state_u4 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[10]) state_u4 <= S_BYPASS_REQ;
					else if (hit_r_m[10]) state_u4 <= (!req_write_m[10]) ? (saved_fl_c[0] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_u4 <= victim_dirty_ctl[9] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_ag != 4'd0) state_u4 <= saved_fl_c[1] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[28]) state_u4 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[42])    state_u4 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[29]) state_u4 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[3])    state_u4 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[30]) state_u4 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[1]) state_u4 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_u4 <= saved_fl_c[2] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[2]) state_u4 <= S_READ_WAIT;
					else if (wait_phase_ae == 4'd7 && set_has_dirty_ctl[13]) state_u4 <= S_FLUSH_RWAIT;
					else if (wait_phase_ah == 4'd8 && fl_done_r_b) state_u4 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_p > 4'd5) state_u4 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[31]) state_u4 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[43])    state_u4 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_u4 <= (fl_evict_go_g[2]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_u4 <= S_IDLE;
			endcase
			case (state_u4_2)
				S_IDLE: begin
					if (accept_idle_w_b[7]) state_u4_2 <= S_READ_WAIT;
					else if (start_fl_g[35]) state_u4_2 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_r == 4'd9) state_u4_2 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[11]) state_u4_2 <= S_BYPASS_REQ;
					else if (hit_r_m[11]) state_u4_2 <= (!req_write_m[11]) ? (saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_u4_2 <= victim_dirty_ctl[10] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_aa != 4'd0) state_u4_2 <= saved_fl_c[4] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[32]) state_u4_2 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[44])    state_u4_2 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[33]) state_u4_2 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[4])    state_u4_2 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[34]) state_u4_2 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[2]) state_u4_2 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_u4_2 <= saved_fl_c[5] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[3]) state_u4_2 <= S_READ_WAIT;
					else if (wait_phase_k == 4'd7 && set_has_dirty_ctl[14]) state_u4_2 <= S_FLUSH_RWAIT;
					else if (wait_phase_k == 4'd8 && fl_done_r_c) state_u4_2 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_k > 4'd5) state_u4_2 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[35]) state_u4_2 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[45])    state_u4_2 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_u4_2 <= (fl_evict_go_g[3]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_u4_2 <= S_IDLE;
			endcase
			case (state_u4_3)
				S_IDLE: begin
					if (accept_idle_w_b[7]) state_u4_3 <= S_READ_WAIT;
					else if (start_fl_g[35]) state_u4_3 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_k == 4'd9) state_u4_3 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[11]) state_u4_3 <= S_BYPASS_REQ;
					else if (hit_r_m[11]) state_u4_3 <= (!req_write_m[11]) ? (saved_fl_c[6] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_u4_3 <= victim_dirty_ctl[10] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_k != 4'd0) state_u4_3 <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[32]) state_u4_3 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[46])    state_u4_3 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[33]) state_u4_3 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[5])    state_u4_3 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[34]) state_u4_3 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[2]) state_u4_3 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_u4_3 <= saved_fl_c[8] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[3]) state_u4_3 <= S_READ_WAIT;
					else if (wait_phase_k == 4'd7 && set_has_dirty_ctl[15]) state_u4_3 <= S_FLUSH_RWAIT;
					else if (wait_phase_k == 4'd8 && fl_done_r_c) state_u4_3 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_k > 4'd5) state_u4_3 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[35]) state_u4_3 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[47])    state_u4_3 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_u4_3 <= (fl_evict_go_g[3]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_u4_3 <= S_IDLE;
			endcase
			case (state_u4_4)
				S_IDLE: begin
					if (accept_idle_w_b[7]) state_u4_4 <= S_READ_WAIT;
					else if (start_fl_g[35]) state_u4_4 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_k == 4'd9) state_u4_4 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[11]) state_u4_4 <= S_BYPASS_REQ;
					else if (hit_r_m[11]) state_u4_4 <= (!req_write_m[11]) ? (saved_fl_c[9] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_u4_4 <= victim_dirty_ctl[10] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_k != 4'd0) state_u4_4 <= saved_fl_c[10] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[32]) state_u4_4 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[46])    state_u4_4 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[33]) state_u4_4 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[5])    state_u4_4 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[34]) state_u4_4 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[2]) state_u4_4 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_u4_4 <= saved_fl_c[11] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[3]) state_u4_4 <= S_READ_WAIT;
					else if (wait_phase_k == 4'd7 && set_has_dirty_ctl[16]) state_u4_4 <= S_FLUSH_RWAIT;
					else if (wait_phase_k == 4'd8 && fl_done_r_c) state_u4_4 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_k > 4'd5) state_u4_4 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[35]) state_u4_4 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[47])    state_u4_4 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_u4_4 <= (fl_evict_go_g[3]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_u4_4 <= S_IDLE;
			endcase
			case (state_u4_5)
				S_IDLE: begin
					if (accept_idle_w_b[7]) state_u4_5 <= S_READ_WAIT;
					else if (start_fl_g[35]) state_u4_5 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_c == 4'd9) state_u4_5 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[11]) state_u4_5 <= S_BYPASS_REQ;
					else if (hit_r_m[11]) state_u4_5 <= (!req_write_m[11]) ? (saved_fl_c[9] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_u4_5 <= victim_dirty_ctl[10] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_y != 4'd0) state_u4_5 <= saved_fl_c[10] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[32]) state_u4_5 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[46])    state_u4_5 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[33]) state_u4_5 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[5])    state_u4_5 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[34]) state_u4_5 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[2]) state_u4_5 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_u4_5 <= saved_fl_c[11] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[3]) state_u4_5 <= S_READ_WAIT;
					else if (wait_phase_f == 4'd7 && set_has_dirty_ctl[16]) state_u4_5 <= S_FLUSH_RWAIT;
					else if (wait_phase_aj == 4'd8 && fl_done_r_c) state_u4_5 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_k > 4'd5) state_u4_5 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[35]) state_u4_5 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[47])    state_u4_5 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_u4_5 <= (fl_evict_go_g[3]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_u4_5 <= S_IDLE;
			endcase

			case (state_u5)
				S_IDLE: begin
					if (accept_idle_w_b[8]) state_u5 <= S_READ_WAIT;
					else if (start_fl_g[36]) state_u5 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_ab == 4'd9) state_u5 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[12]) state_u5 <= S_BYPASS_REQ;
					else if (hit_r_m[12]) state_u5 <= (!req_write_m[12]) ? (saved_fl_c[12] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_u5 <= victim_dirty_ctl[11] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_ab != 4'd0) state_u5 <= saved_fl_c[13] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[12]) state_u5 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[48])    state_u5 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[12]) state_u5 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[6])    state_u5 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[12]) state_u5 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[3]) state_u5 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_u5 <= saved_fl_c[14] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[4]) state_u5 <= S_READ_WAIT;
					else if (wait_phase_ab == 4'd7 && set_has_dirty_ctl[17]) state_u5 <= S_FLUSH_RWAIT;
					else if (wait_phase_ac == 4'd8 && fl_done_r_d) state_u5 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_ad > 4'd5) state_u5 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[12]) state_u5 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[49])    state_u5 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_u5 <= (fl_evict_go_g[4]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_u5 <= S_IDLE;
			endcase

			case (state_u6)
				S_IDLE: begin
					if (accept_idle_w_b[9]) state_u6 <= S_READ_WAIT;
					else if (start_fl_g[37]) state_u6 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_v == 4'd9) state_u6 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[13]) state_u6 <= S_BYPASS_REQ;
					else if (hit_r_m[13]) state_u6 <= (!req_write_m[13]) ? (saved_fl_c[15] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_u6 <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_z != 4'd0) state_u6 <= saved_fl_c[16] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[13]) state_u6 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[50])    state_u6 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[21]) state_u6 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[7])    state_u6 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[22]) state_u6 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[4]) state_u6 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_u6 <= saved_fl_c[17] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[5]) state_u6 <= S_READ_WAIT;
					else if (wait_phase_au == 4'd7 && set_has_dirty_ctl[18]) state_u6 <= S_FLUSH_RWAIT;
					else if (wait_phase_b == 4'd8 && fl_done_r) state_u6 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_b > 4'd5) state_u6 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[23]) state_u6 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[51])    state_u6 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_u6 <= (fl_evict_go_g[5]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_u6 <= S_IDLE;
			endcase

			case (state_u7)
				S_IDLE: begin
					if (accept_idle_w_b[10]) state_u7 <= S_READ_WAIT;
					else if (start_fl_g[38]) state_u7 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_f == 4'd9) state_u7 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[14]) state_u7 <= S_BYPASS_REQ;
					else if (hit_r_m[14]) state_u7 <= (!req_write_m[14]) ? (saved_fl_c[18] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_u7 <= victim_dirty_ctl[13] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_f != 4'd0) state_u7 <= saved_fl_c[19] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[4]) state_u7 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[52])    state_u7 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[4]) state_u7 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[8])   state_u7 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[4]) state_u7 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[5]) state_u7 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_u7 <= saved_fl_c[20] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[6]) state_u7 <= S_READ_WAIT;
					else if (wait_phase_f == 4'd7 && set_has_dirty_ctl[19]) state_u7 <= S_FLUSH_RWAIT;
					else if (wait_phase_f == 4'd8 && fl_done_r_b) state_u7 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_f > 4'd5) state_u7 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[4]) state_u7 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[53])    state_u7 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_u7 <= (fl_evict_go_g[6]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_u7 <= S_IDLE;
			endcase

			case (state_v3)
				S_IDLE: begin
					if (accept_idle_w_b[11]) state_v3 <= S_READ_WAIT;
					else if (start_fl_g[39]) state_v3 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_b == 4'd9) state_v3 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[15]) state_v3 <= S_BYPASS_REQ;
					else if (hit_r_m[15]) state_v3 <= (!req_write_m[15]) ? (saved_fl_c[21] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_v3 <= victim_dirty_ctl[14] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_b != 4'd0) state_v3 <= saved_fl_c[22] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[13]) state_v3 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[54])    state_v3 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[21]) state_v3 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[9])    state_v3 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[22]) state_v3 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[6]) state_v3 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_v3 <= saved_fl_c[23] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[7]) state_v3 <= S_READ_WAIT;
					else if (wait_phase_b == 4'd7 && set_has_dirty_ctl[20]) state_v3 <= S_FLUSH_RWAIT;
					else if (wait_phase_b == 4'd8 && fl_done_r_c) state_v3 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_b > 4'd5) state_v3 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[23]) state_v3 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[55])    state_v3 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_v3 <= (fl_evict_go_g[7]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_v3 <= S_IDLE;
			endcase
			case (state_v3_2)
				S_IDLE: begin
					if (accept_idle_w_b[12]) state_v3_2 <= S_READ_WAIT;
					else if (start_fl_g[40]) state_v3_2 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_b == 4'd9) state_v3_2 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[16]) state_v3_2 <= S_BYPASS_REQ;
					else if (hit_r_m[16]) state_v3_2 <= (!req_write_m[16]) ? (saved_fl_c[0] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_v3_2 <= victim_dirty_ctl[15] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_b != 4'd0) state_v3_2 <= saved_fl_c[1] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[13]) state_v3_2 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[56])    state_v3_2 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[21]) state_v3_2 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[10])    state_v3_2 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[22]) state_v3_2 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[7]) state_v3_2 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_v3_2 <= saved_fl_c[2] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[8]) state_v3_2 <= S_READ_WAIT;
					else if (wait_phase_b == 4'd7 && set_has_dirty_ctl[21]) state_v3_2 <= S_FLUSH_RWAIT;
					else if (wait_phase_b == 4'd8 && fl_done_r_d) state_v3_2 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_b > 4'd5) state_v3_2 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[23]) state_v3_2 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[57])    state_v3_2 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_v3_2 <= (fl_evict_go_g[8]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_v3_2 <= S_IDLE;
			endcase

			case (state_w3)
				S_IDLE: begin
					if (accept_idle_w_b[13]) state_w3 <= S_READ_WAIT;
					else if (start_fl_g[41]) state_w3 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_d == 4'd9) state_w3 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[17]) state_w3 <= S_BYPASS_REQ;
					else if (hit_r_m[17]) state_w3 <= (!req_write_m[17]) ? (saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_w3 <= victim_dirty_ctl[16] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_d != 4'd0) state_w3 <= saved_fl_c[4] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[16]) state_w3 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[58])    state_w3 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[16]) state_w3 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[11])    state_w3 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[16]) state_w3 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[8]) state_w3 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_w3 <= saved_fl_c[5] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[9]) state_w3 <= S_READ_WAIT;
					else if (wait_phase_d == 4'd7 && set_has_dirty_ctl[22]) state_w3 <= S_FLUSH_RWAIT;
					else if (wait_phase_d == 4'd8 && fl_done_r) state_w3 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_d > 4'd5) state_w3 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[16]) state_w3 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[59])    state_w3 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_w3 <= (fl_evict_go_g[9]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_w3 <= S_IDLE;
			endcase

			case (state_y6)
				S_IDLE: begin
					if (accept_idle_w_b[14]) state_y6 <= S_READ_WAIT;
					else if (start_fl_g[42]) state_y6 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_h == 4'd9) state_y6 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[18]) state_y6 <= S_BYPASS_REQ;
					else if (hit_r_m[18]) state_y6 <= (!req_write_m[18]) ? (saved_fl_c[6] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y6 <= victim_dirty_ctl[17] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_h != 4'd0) state_y6 <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[15]) state_y6 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[60])    state_y6 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[17]) state_y6 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[12])    state_y6 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[18]) state_y6 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[9]) state_y6 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y6 <= saved_fl_c[8] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[10]) state_y6 <= S_READ_WAIT;
					else if (wait_phase_h == 4'd7 && set_has_dirty_ctl[23]) state_y6 <= S_FLUSH_RWAIT;
					else if (wait_phase_h == 4'd8 && fl_done_r_b) state_y6 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_h > 4'd5) state_y6 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[19]) state_y6 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[61])    state_y6 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y6 <= (fl_evict_go_g[10]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y6 <= S_IDLE;
			endcase

			case (state_y7)
				S_IDLE: begin
					if (accept_idle_w_b[15]) state_y7 <= S_READ_WAIT;
					else if (start_fl_g[43]) state_y7 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_ah == 4'd9) state_y7 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[19]) state_y7 <= S_BYPASS_REQ;
					else if (hit_r_m[19]) state_y7 <= (!req_write_m[19]) ? (saved_fl_c[9] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y7 <= victim_dirty_ctl[18] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_ah != 4'd0) state_y7 <= saved_fl_c[10] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[0]) state_y7 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[62])    state_y7 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[0]) state_y7 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[13])   state_y7 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[0]) state_y7 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[10]) state_y7 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y7 <= saved_fl_c[11] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[11]) state_y7 <= S_READ_WAIT;
					else if (wait_phase_w == 4'd7 && set_has_dirty_ctl[20]) state_y7 <= S_FLUSH_RWAIT;
					else if (wait_phase_w == 4'd8 && fl_done_r_c) state_y7 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_y > 4'd5) state_y7 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[0]) state_y7 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[63])    state_y7 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y7 <= (fl_evict_go_g[11]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y7 <= S_IDLE;
			endcase

			case (state_y8)
				S_IDLE: begin
					if (accept_idle_w_b[16]) state_y8 <= S_READ_WAIT;
					else if (start_fl_g[44]) state_y8 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_u == 4'd9) state_y8 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[20]) state_y8 <= S_BYPASS_REQ;
					else if (hit_r_m[20]) state_y8 <= (!req_write_m[20]) ? (saved_fl_c[12] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y8 <= victim_dirty_ctl[19] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_u != 4'd0) state_y8 <= saved_fl_c[13] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[11]) state_y8 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[0])    state_y8 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[27]) state_y8 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[14])    state_y8 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[28]) state_y8 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[11]) state_y8 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y8 <= saved_fl_c[14] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[12]) state_y8 <= S_READ_WAIT;
					else if (wait_phase_u == 4'd7 && set_has_dirty_ctl[1]) state_y8 <= S_FLUSH_RWAIT;
					else if (wait_phase_u == 4'd8 && fl_done_r_d) state_y8 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_u > 4'd5) state_y8 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[29]) state_y8 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[1])    state_y8 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y8 <= (fl_evict_go_g[12]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y8 <= S_IDLE;
			endcase
			case (state_y9)
				S_IDLE: begin
					if (accept_idle_w_b[17]) state_y9 <= S_READ_WAIT;
					else if (start_fl_g[45]) state_y9 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_af == 4'd9) state_y9 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[21]) state_y9 <= S_BYPASS_REQ;
					else if (hit_r_m[21]) state_y9 <= (!req_write_m[21]) ? (saved_fl_c[15] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y9 <= victim_dirty_ctl[20] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_n != 4'd0) state_y9 <= saved_fl_c[16] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[30]) state_y9 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[2])    state_y9 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[31]) state_y9 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[15])    state_y9 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[32]) state_y9 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[12]) state_y9 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y9 <= saved_fl_c[17] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[13]) state_y9 <= S_READ_WAIT;
					else if (wait_phase_aj == 4'd7 && set_has_dirty_ctl[2]) state_y9 <= S_FLUSH_RWAIT;
					else if (wait_phase_av == 4'd8 && fl_done_r) state_y9 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_ag > 4'd5) state_y9 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[33]) state_y9 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[3])    state_y9 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y9 <= (fl_evict_go_g[13]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y9 <= S_IDLE;
			endcase
			case (state_y10)
				S_IDLE: begin
					if (accept_idle_w_b[18]) state_y10 <= S_READ_WAIT;
					else if (start_fl_g[46]) state_y10 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_aw == 4'd9) state_y10 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[22]) state_y10 <= S_BYPASS_REQ;
					else if (hit_r_m[22]) state_y10 <= (!req_write_m[22]) ? (saved_fl_c[18] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y10 <= victim_dirty_ctl[21] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_s != 4'd0) state_y10 <= saved_fl_c[19] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[34]) state_y10 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[4])    state_y10 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[35]) state_y10 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[16])    state_y10 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[11]) state_y10 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[13]) state_y10 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y10 <= saved_fl_c[20] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[14]) state_y10 <= S_READ_WAIT;
					else if (wait_phase_ag == 4'd7 && set_has_dirty_ctl[3]) state_y10 <= S_FLUSH_RWAIT;
					else if (wait_phase_m == 4'd8 && fl_done_r_b) state_y10 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_n > 4'd5) state_y10 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[27]) state_y10 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[5])    state_y10 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y10 <= (fl_evict_go_g[14]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y10 <= S_IDLE;
			endcase
			case (state_y11)
				S_IDLE: begin
					if (accept_idle_w_b[19]) state_y11 <= S_READ_WAIT;
					else if (start_fl_g[47]) state_y11 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_o == 4'd9) state_y11 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[23]) state_y11 <= S_BYPASS_REQ;
					else if (hit_r_m[23]) state_y11 <= (!req_write_m[23]) ? (saved_fl_c[21] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y11 <= victim_dirty_ctl[22] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_ax != 4'd0) state_y11 <= saved_fl_c[22] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[28]) state_y11 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[6])    state_y11 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[29]) state_y11 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[17])    state_y11 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[30]) state_y11 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[14]) state_y11 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y11 <= saved_fl_c[23] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[15]) state_y11 <= S_READ_WAIT;
					else if (wait_phase_ah == 4'd7 && set_has_dirty_ctl[4]) state_y11 <= S_FLUSH_RWAIT;
					else if (wait_phase_ay == 4'd8 && fl_done_r_c) state_y11 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_s > 4'd5) state_y11 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[31]) state_y11 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[7])    state_y11 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y11 <= (fl_evict_go_g[15]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y11 <= S_IDLE;
			endcase
			case (state_y12)
				S_IDLE: begin
					if (accept_idle_w_b[20]) state_y12 <= S_READ_WAIT;
					else if (start_fl_g[0]) state_y12 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_q == 4'd9) state_y12 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[0]) state_y12 <= S_BYPASS_REQ;
					else if (hit_r_m[0]) state_y12 <= (!req_write_m[0]) ? (saved_fl_c[0] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y12 <= victim_dirty_ctl[23] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_m != 4'd0) state_y12 <= saved_fl_c[1] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[32]) state_y12 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[8])    state_y12 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[33]) state_y12 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[18])    state_y12 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[34]) state_y12 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[15]) state_y12 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y12 <= saved_fl_c[2] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[16]) state_y12 <= S_READ_WAIT;
					else if (wait_phase_n == 4'd7 && set_has_dirty_ctl[5]) state_y12 <= S_FLUSH_RWAIT;
					else if (wait_phase_o == 4'd8 && fl_done_r_d) state_y12 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_az > 4'd5) state_y12 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[35]) state_y12 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[9])    state_y12 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y12 <= (fl_evict_go_g[0]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y12 <= S_IDLE;
			endcase
			case (state_y13)
				S_IDLE: begin
					if (accept_idle_w_b[21]) state_y13 <= S_READ_WAIT;
					else if (start_fl_g[1]) state_y13 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_ai == 4'd9) state_y13 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[1]) state_y13 <= S_BYPASS_REQ;
					else if (hit_r_m[1]) state_y13 <= (!req_write_m[1]) ? (saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y13 <= victim_dirty_ctl[0] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_v != 4'd0) state_y13 <= saved_fl_c[4] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[11]) state_y13 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[10])    state_y13 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[27]) state_y13 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[19])    state_y13 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[28]) state_y13 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[0]) state_y13 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y13 <= saved_fl_c[5] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[17]) state_y13 <= S_READ_WAIT;
					else if (wait_phase_s == 4'd7 && set_has_dirty_ctl[6]) state_y13 <= S_FLUSH_RWAIT;
					else if (wait_phase_aa == 4'd8 && fl_done_r) state_y13 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_m > 4'd5) state_y13 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[29]) state_y13 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[11])    state_y13 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y13 <= (fl_evict_go_g[1]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y13 <= S_IDLE;
			endcase
			case (state_y14)
				S_IDLE: begin
					if (accept_idle_w_b[22]) state_y14 <= S_READ_WAIT;
					else if (start_fl_g[2]) state_y14 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_n == 4'd9) state_y14 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[2]) state_y14 <= S_BYPASS_REQ;
					else if (hit_r_m[2]) state_y14 <= (!req_write_m[2]) ? (saved_fl_c[6] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y14 <= victim_dirty_ctl[1] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_o != 4'd0) state_y14 <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[30]) state_y14 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[12])    state_y14 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[31]) state_y14 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[20])    state_y14 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[32]) state_y14 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[1]) state_y14 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y14 <= saved_fl_c[8] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[18]) state_y14 <= S_READ_WAIT;
					else if (wait_phase_z == 4'd7 && set_has_dirty_ctl[7]) state_y14 <= S_FLUSH_RWAIT;
					else if (wait_phase_ai == 4'd8 && fl_done_r_b) state_y14 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_au > 4'd5) state_y14 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[33]) state_y14 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[13])    state_y14 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y14 <= (fl_evict_go_g[2]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y14 <= S_IDLE;
			endcase
			case (state_y15)
				S_IDLE: begin
					if (accept_idle_w_b[23]) state_y15 <= S_READ_WAIT;
					else if (start_fl_g[3]) state_y15 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_s == 4'd9) state_y15 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[3]) state_y15 <= S_BYPASS_REQ;
					else if (hit_r_m[3]) state_y15 <= (!req_write_m[3]) ? (saved_fl_c[9] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y15 <= victim_dirty_ctl[2] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_t != 4'd0) state_y15 <= saved_fl_c[10] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[34]) state_y15 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[14])    state_y15 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[35]) state_y15 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[21])    state_y15 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[11]) state_y15 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[2]) state_y15 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y15 <= saved_fl_c[11] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[19]) state_y15 <= S_READ_WAIT;
					else if (wait_phase_m == 4'd7 && set_has_dirty_ctl[8]) state_y15 <= S_FLUSH_RWAIT;
					else if (wait_phase_n == 4'd8 && fl_done_r_c) state_y15 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_o > 4'd5) state_y15 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[27]) state_y15 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[15])    state_y15 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y15 <= (fl_evict_go_g[3]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y15 <= S_IDLE;
			endcase
			case (state_y16)
				S_IDLE: begin
					if (accept_idle_w_b[24]) state_y16 <= S_READ_WAIT;
					else if (start_fl_g[4]) state_y16 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_av == 4'd9) state_y16 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[4]) state_y16 <= S_BYPASS_REQ;
					else if (hit_r_m[4]) state_y16 <= (!req_write_m[4]) ? (saved_fl_c[12] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y16 <= victim_dirty_ctl[3] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_q != 4'd0) state_y16 <= saved_fl_c[13] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[28]) state_y16 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[16])    state_y16 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[29]) state_y16 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[22])    state_y16 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[30]) state_y16 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[3]) state_y16 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y16 <= saved_fl_c[14] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[20]) state_y16 <= S_READ_WAIT;
					else if (wait_phase_aw == 4'd7 && set_has_dirty_ctl[9]) state_y16 <= S_FLUSH_RWAIT;
					else if (wait_phase_s == 4'd8 && fl_done_r_d) state_y16 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_t > 4'd5) state_y16 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[31]) state_y16 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[17])    state_y16 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y16 <= (fl_evict_go_g[4]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y16 <= S_IDLE;
			endcase
			case (state_y17)
				S_IDLE: begin
					if (accept_idle_w_b[25]) state_y17 <= S_READ_WAIT;
					else if (start_fl_g[5]) state_y17 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_m == 4'd9) state_y17 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[5]) state_y17 <= S_BYPASS_REQ;
					else if (hit_r_m[5]) state_y17 <= (!req_write_m[5]) ? (saved_fl_c[15] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y17 <= victim_dirty_ctl[4] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_n != 4'd0) state_y17 <= saved_fl_c[16] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[36]) state_y17 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[18])    state_y17 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[36]) state_y17 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[23])    state_y17 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[36]) state_y17 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[4]) state_y17 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y17 <= saved_fl_c[17] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[21]) state_y17 <= S_READ_WAIT;
					else if (wait_phase_o == 4'd7 && set_has_dirty_ctl[10]) state_y17 <= S_FLUSH_RWAIT;
					else if (wait_phase_p == 4'd8 && fl_done_r) state_y17 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_q > 4'd5) state_y17 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[36]) state_y17 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[19])    state_y17 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y17 <= (fl_evict_go_g[5]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y17 <= S_IDLE;
			endcase
			case (state_y18)
				S_IDLE: begin
					if (accept_idle_w_b[26]) state_y18 <= S_READ_WAIT;
					else if (start_fl_g[6]) state_y18 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_r == 4'd9) state_y18 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[6]) state_y18 <= S_BYPASS_REQ;
					else if (hit_r_m[6]) state_y18 <= (!req_write_m[6]) ? (saved_fl_c[18] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y18 <= victim_dirty_ctl[5] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_s != 4'd0) state_y18 <= saved_fl_c[19] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[37]) state_y18 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[20])    state_y18 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[37]) state_y18 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[24])    state_y18 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[37]) state_y18 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[5]) state_y18 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y18 <= saved_fl_c[20] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[22]) state_y18 <= S_READ_WAIT;
					else if (wait_phase_t == 4'd7 && set_has_dirty_ctl[11]) state_y18 <= S_FLUSH_RWAIT;
					else if (wait_phase_m == 4'd8 && fl_done_r_b) state_y18 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_n > 4'd5) state_y18 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[37]) state_y18 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[21])    state_y18 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y18 <= (fl_evict_go_g[6]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y18 <= S_IDLE;
			endcase
			case (state_y19)
				S_IDLE: begin
					if (accept_idle_w_b[27]) state_y19 <= S_READ_WAIT;
					else if (start_fl_g[7]) state_y19 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_o == 4'd9) state_y19 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[7]) state_y19 <= S_BYPASS_REQ;
					else if (hit_r_m[7]) state_y19 <= (!req_write_m[7]) ? (saved_fl_c[21] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y19 <= victim_dirty_ctl[6] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_p != 4'd0) state_y19 <= saved_fl_c[22] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[38]) state_y19 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[22])    state_y19 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[38]) state_y19 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[25])    state_y19 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[38]) state_y19 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[6]) state_y19 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y19 <= saved_fl_c[23] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[23]) state_y19 <= S_READ_WAIT;
					else if (wait_phase_q == 4'd7 && set_has_dirty_ctl[12]) state_y19 <= S_FLUSH_RWAIT;
					else if (wait_phase_r == 4'd8 && fl_done_r_c) state_y19 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_s > 4'd5) state_y19 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[38]) state_y19 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[23])    state_y19 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y19 <= (fl_evict_go_g[7]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y19 <= S_IDLE;
			endcase
			case (state_y20)
				S_IDLE: begin
					if (accept_idle_w_b[0]) state_y20 <= S_READ_WAIT;
					else if (start_fl_g[8]) state_y20 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_t == 4'd9) state_y20 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[8]) state_y20 <= S_BYPASS_REQ;
					else if (hit_r_m[8]) state_y20 <= (!req_write_m[8]) ? (saved_fl_c[0] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y20 <= victim_dirty_ctl[7] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_m != 4'd0) state_y20 <= saved_fl_c[1] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[39]) state_y20 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[24])    state_y20 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[39]) state_y20 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[26])    state_y20 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[39]) state_y20 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[7]) state_y20 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y20 <= saved_fl_c[2] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[24]) state_y20 <= S_READ_WAIT;
					else if (wait_phase_n == 4'd7 && set_has_dirty_ctl[13]) state_y20 <= S_FLUSH_RWAIT;
					else if (wait_phase_o == 4'd8 && fl_done_r_d) state_y20 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_p > 4'd5) state_y20 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[39]) state_y20 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[25])    state_y20 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y20 <= (fl_evict_go_g[8]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y20 <= S_IDLE;
			endcase
			case (state_y21)
				S_IDLE: begin
					if (accept_idle_w_b[1]) state_y21 <= S_READ_WAIT;
					else if (start_fl_g[9]) state_y21 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_q == 4'd9) state_y21 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[9]) state_y21 <= S_BYPASS_REQ;
					else if (hit_r_m[9]) state_y21 <= (!req_write_m[9]) ? (saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y21 <= victim_dirty_ctl[8] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_r != 4'd0) state_y21 <= saved_fl_c[4] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[36]) state_y21 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[26])    state_y21 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[36]) state_y21 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[27])    state_y21 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[36]) state_y21 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[8]) state_y21 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y21 <= saved_fl_c[5] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[25]) state_y21 <= S_READ_WAIT;
					else if (wait_phase_s == 4'd7 && set_has_dirty_ctl[14]) state_y21 <= S_FLUSH_RWAIT;
					else if (wait_phase_t == 4'd8 && fl_done_r) state_y21 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_m > 4'd5) state_y21 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[36]) state_y21 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[27])    state_y21 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y21 <= (fl_evict_go_g[9]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y21 <= S_IDLE;
			endcase
			case (state_y22)
				S_IDLE: begin
					if (accept_idle_w_b[2]) state_y22 <= S_READ_WAIT;
					else if (start_fl_g[10]) state_y22 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_n == 4'd9) state_y22 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[10]) state_y22 <= S_BYPASS_REQ;
					else if (hit_r_m[10]) state_y22 <= (!req_write_m[10]) ? (saved_fl_c[6] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y22 <= victim_dirty_ctl[9] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_o != 4'd0) state_y22 <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[37]) state_y22 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[28])    state_y22 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[37]) state_y22 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[28])    state_y22 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[37]) state_y22 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[9]) state_y22 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y22 <= saved_fl_c[8] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[26]) state_y22 <= S_READ_WAIT;
					else if (wait_phase_p == 4'd7 && set_has_dirty_ctl[15]) state_y22 <= S_FLUSH_RWAIT;
					else if (wait_phase_q == 4'd8 && fl_done_r_b) state_y22 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_r > 4'd5) state_y22 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[37]) state_y22 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[29])    state_y22 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y22 <= (fl_evict_go_g[10]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y22 <= S_IDLE;
			endcase
			case (state_y23)
				S_IDLE: begin
					if (accept_idle_w_b[3]) state_y23 <= S_READ_WAIT;
					else if (start_fl_g[11]) state_y23 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_s == 4'd9) state_y23 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[11]) state_y23 <= S_BYPASS_REQ;
					else if (hit_r_m[11]) state_y23 <= (!req_write_m[11]) ? (saved_fl_c[9] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y23 <= victim_dirty_ctl[10] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_t != 4'd0) state_y23 <= saved_fl_c[10] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[38]) state_y23 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[30])    state_y23 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[38]) state_y23 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[29])    state_y23 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[38]) state_y23 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[10]) state_y23 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y23 <= saved_fl_c[11] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[27]) state_y23 <= S_READ_WAIT;
					else if (wait_phase_m == 4'd7 && set_has_dirty_ctl[16]) state_y23 <= S_FLUSH_RWAIT;
					else if (wait_phase_n == 4'd8 && fl_done_r_c) state_y23 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_o > 4'd5) state_y23 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[38]) state_y23 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[31])    state_y23 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y23 <= (fl_evict_go_g[11]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y23 <= S_IDLE;
			endcase
			case (state_y24)
				S_IDLE: begin
					if (accept_idle_w_b[4]) state_y24 <= S_READ_WAIT;
					else if (start_fl_g[12]) state_y24 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_p == 4'd9) state_y24 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[12]) state_y24 <= S_BYPASS_REQ;
					else if (hit_r_m[12]) state_y24 <= (!req_write_m[12]) ? (saved_fl_c[12] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y24 <= victim_dirty_ctl[11] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_q != 4'd0) state_y24 <= saved_fl_c[13] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[39]) state_y24 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[32])    state_y24 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[39]) state_y24 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[30])    state_y24 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[39]) state_y24 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[11]) state_y24 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y24 <= saved_fl_c[14] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[28]) state_y24 <= S_READ_WAIT;
					else if (wait_phase_r == 4'd7 && set_has_dirty_ctl[17]) state_y24 <= S_FLUSH_RWAIT;
					else if (wait_phase_s == 4'd8 && fl_done_r_d) state_y24 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_t > 4'd5) state_y24 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[39]) state_y24 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[33])    state_y24 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y24 <= (fl_evict_go_g[12]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y24 <= S_IDLE;
			endcase

			case (state_y25)
				S_IDLE: begin
					if (accept_idle_w_b[5]) state_y25 <= S_READ_WAIT;
					else if (start_fl_g[13]) state_y25 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_am == 4'd9) state_y25 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[13]) state_y25 <= S_BYPASS_REQ;
					else if (hit_r_m[13]) state_y25 <= (!req_write_m[13]) ? (saved_fl_c[15] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y25 <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_an != 4'd0) state_y25 <= saved_fl_c[16] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[6]) state_y25 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[34])    state_y25 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[6]) state_y25 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[31])     state_y25 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[6]) state_y25 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[12])   state_y25 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y25 <= saved_fl_c[17] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[29]) state_y25 <= S_READ_WAIT;
					else if (wait_phase_ao == 4'd7 && set_has_dirty_ctl[18]) state_y25 <= S_FLUSH_RWAIT;
					else if (wait_phase_ap == 4'd8 && fl_done_r_f) state_y25 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_ak > 4'd5) state_y25 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[6]) state_y25 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[35])    state_y25 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y25 <= (fl_evict_go_g[13]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y25 <= S_IDLE;
			endcase
			case (state_y26)
				S_IDLE: begin
					if (accept_idle_w_b[6]) state_y26 <= S_READ_WAIT;
					else if (start_fl_g[14]) state_y26 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_am == 4'd9) state_y26 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[14]) state_y26 <= S_BYPASS_REQ;
					else if (hit_r_m[14]) state_y26 <= (!req_write_m[14]) ? (saved_fl_c[18] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y26 <= victim_dirty_ctl[13] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_an != 4'd0) state_y26 <= saved_fl_c[19] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[8]) state_y26 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[36])    state_y26 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[8]) state_y26 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[32])     state_y26 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[8]) state_y26 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[13])   state_y26 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y26 <= saved_fl_c[20] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[30]) state_y26 <= S_READ_WAIT;
					else if (wait_phase_ao == 4'd7 && set_has_dirty_ctl[19]) state_y26 <= S_FLUSH_RWAIT;
					else if (wait_phase_ap == 4'd8 && fl_done_r_f) state_y26 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_ak > 4'd5) state_y26 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[8]) state_y26 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[37])    state_y26 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y26 <= (fl_evict_go_g[14]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y26 <= S_IDLE;
			endcase
			case (state_y27)
				S_IDLE: begin
					if (accept_idle_w_b[7]) state_y27 <= S_READ_WAIT;
					else if (start_fl_g[15]) state_y27 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_am == 4'd9) state_y27 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[15]) state_y27 <= S_BYPASS_REQ;
					else if (hit_r_m[15]) state_y27 <= (!req_write_m[15]) ? (saved_fl_c[21] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y27 <= victim_dirty_ctl[14] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_an != 4'd0) state_y27 <= saved_fl_c[22] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[10]) state_y27 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[38])    state_y27 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[10]) state_y27 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[33])     state_y27 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[10]) state_y27 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[14])   state_y27 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y27 <= saved_fl_c[23] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[31]) state_y27 <= S_READ_WAIT;
					else if (wait_phase_ao == 4'd7 && set_has_dirty_ctl[20]) state_y27 <= S_FLUSH_RWAIT;
					else if (wait_phase_ap == 4'd8 && fl_done_r_f) state_y27 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_ak > 4'd5) state_y27 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[10]) state_y27 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[39])    state_y27 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y27 <= (fl_evict_go_g[15]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y27 <= S_IDLE;
			endcase
			case (state_y28)
				S_IDLE: begin
					if (accept_idle_w_b[8]) state_y28 <= S_READ_WAIT;
					else if (start_fl_g[16]) state_y28 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_am == 4'd9) state_y28 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[16]) state_y28 <= S_BYPASS_REQ;
					else if (hit_r_m[16]) state_y28 <= (!req_write_m[16]) ? (saved_fl_c[0] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y28 <= victim_dirty_ctl[15] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_an != 4'd0) state_y28 <= saved_fl_c[1] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[20]) state_y28 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[40])    state_y28 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[20]) state_y28 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[34])     state_y28 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[20]) state_y28 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[15])   state_y28 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y28 <= saved_fl_c[2] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[0]) state_y28 <= S_READ_WAIT;
					else if (wait_phase_ao == 4'd7 && set_has_dirty_ctl[21]) state_y28 <= S_FLUSH_RWAIT;
					else if (wait_phase_ap == 4'd8 && fl_done_r_f) state_y28 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_ak > 4'd5) state_y28 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[20]) state_y28 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[41])    state_y28 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y28 <= (fl_evict_go_g[0]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y28 <= S_IDLE;
			endcase
			case (state_y29)
				S_IDLE: begin
					if (accept_idle_w_b[9]) state_y29 <= S_READ_WAIT;
					else if (start_fl_g[17]) state_y29 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_am == 4'd9) state_y29 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[17]) state_y29 <= S_BYPASS_REQ;
					else if (hit_r_m[17]) state_y29 <= (!req_write_m[17]) ? (saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y29 <= victim_dirty_ctl[16] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_an != 4'd0) state_y29 <= saved_fl_c[4] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[32]) state_y29 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[42])    state_y29 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[32]) state_y29 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[35])     state_y29 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[32]) state_y29 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[0])   state_y29 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y29 <= saved_fl_c[5] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[1]) state_y29 <= S_READ_WAIT;
					else if (wait_phase_ao == 4'd7 && set_has_dirty_ctl[22]) state_y29 <= S_FLUSH_RWAIT;
					else if (wait_phase_ap == 4'd8 && fl_done_r_f) state_y29 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_ak > 4'd5) state_y29 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[32]) state_y29 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[43])    state_y29 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y29 <= (fl_evict_go_g[1]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y29 <= S_IDLE;
			endcase
			case (state_y30)
				S_IDLE: begin
					if (accept_idle_w_b[10]) state_y30 <= S_READ_WAIT;
					else if (start_fl_g[18]) state_y30 <= S_FLUSH_STEP;
				end
				S_READ_WAIT: if (wait_phase_am == 4'd9) state_y30 <= S_LOOKUP;
				S_LOOKUP: begin
					if (req_nc_m[18]) state_y30 <= S_BYPASS_REQ;
					else if (hit_r_m[18]) state_y30 <= (!req_write_m[18]) ? (saved_fl_c[6] ? S_FLUSH_STEP : S_IDLE) : S_WRITE_COMMIT;
					else state_y30 <= victim_dirty_ctl[17] ? S_EVICT_REQ : S_REFILL_REQ;
				end
				S_WRITE_COMMIT: if (wait_phase_an != 4'd0) state_y30 <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
				S_EVICT_REQ:   if (m_req_ready_b[33]) state_y30 <= S_EVICT_WAIT;
				S_EVICT_WAIT:  if (m_rsp_wg_q[44])    state_y30 <= S_REFILL_REQ;
				S_REFILL_REQ:  if (m_req_ready_b[33]) state_y30 <= S_REFILL_WAIT;
				S_REFILL_WAIT: if (m_rsp_rg_q[36])     state_y30 <= S_WRITE_COMMIT;
				S_BYPASS_REQ:  if (m_req_ready_b[33]) state_y30 <= S_BYPASS_WAIT;
				S_BYPASS_WAIT: if (by_rsp_go_g[1])   state_y30 <= S_BYPASS_RET;
				S_BYPASS_RET:  state_y30 <= saved_fl_c[8] ? S_FLUSH_STEP : S_IDLE;
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[2]) state_y30 <= S_READ_WAIT;
					else if (wait_phase_ao == 4'd7 && set_has_dirty_ctl[23]) state_y30 <= S_FLUSH_RWAIT;
					else if (wait_phase_ap == 4'd8 && fl_done_r_f) state_y30 <= S_IDLE;
				end
				S_FLUSH_RWAIT: if (wait_phase_ak > 4'd5) state_y30 <= S_FLUSH_READ;
				S_FLUSH_EVICT: if (m_req_ready_b[33]) state_y30 <= S_FLUSH_WAIT;
				S_FLUSH_WAIT:  if (m_rsp_wg_q[45])    state_y30 <= S_FLUSH_STEP;
				S_FLUSH_READ:  state_y30 <= (fl_evict_go_g[2]) ? S_FLUSH_EVICT : S_FLUSH_STEP;
				default: state_y30 <= S_IDLE;
			endcase
			case (wp_st_b_0)
				S_IDLE:        if (accept_idle_w_b[11] || start_fl_g[19]) begin wait_phase <= 4'd0; end
				S_READ_WAIT:   if (wait_phase == 4'd9) begin wait_phase <= 4'd0; end
				               else begin wait_phase <= next_wait_phase_0; end
				S_LOOKUP:      if (!req_nc_m[19] && hit_r_m[19] && req_write_m[19]) begin wait_phase <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase == 4'd0) begin wait_phase <= 4'd1; end
				                else begin wait_phase <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[37]) begin wait_phase <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fla_w) begin
						wait_phase <= 4'd0;
					end else begin
						case (wait_phase)
							4'd3: begin wait_phase <= 4'd4; fs_p4_c <= 2'b11; end
							4'd7: if (set_has_dirty_ctl[21]) begin wait_phase <= 4'd0; end
							      else begin wait_phase <= 4'd8; end
							4'd8: begin wait_phase <= 4'd0; end
							default: begin wait_phase <= next_wait_phase_1; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase > 4'd5) begin wait_phase <= 4'd0; end
				               else begin wait_phase <= next_wait_phase_2; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[46]) begin wait_phase <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[3])) begin wait_phase <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_1)
				S_IDLE:        if (accept_idle_w_b[12] || start_fl_g[20]) begin wait_phase_b <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_b == 4'd9) begin wait_phase_b <= 4'd0; end
				               else begin wait_phase_b <= next_wait_phase_3; end
				S_LOOKUP:      if (!req_nc_m[20] && hit_r_m[20] && req_write_m[20]) begin wait_phase_b <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_b == 4'd0) begin wait_phase_b <= 4'd1; end
				                else begin wait_phase_b <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[38]) begin wait_phase_b <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_flb0_w) begin
						wait_phase_b <= 4'd0;
					end else begin
						case (wait_phase_b)
							4'd3: begin wait_phase_b <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[1]) begin wait_phase_b <= 4'd0; end
							      else begin wait_phase_b <= 4'd8; end
							4'd8: begin wait_phase_b <= 4'd0; end
							default: begin wait_phase_b <= next_wait_phase_4; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_b > 4'd5) begin wait_phase_b <= 4'd0; end
				               else begin wait_phase_b <= next_wait_phase_5; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[47]) begin wait_phase_b <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[4])) begin wait_phase_b <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_2)
				S_IDLE:        if (accept_idle_w_b[13] || start_fl_g[21]) begin wait_phase_c <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_at == 4'd9) begin wait_phase_c <= 4'd0; end
				               else begin wait_phase_c <= next_wait_phase_6; end
				S_LOOKUP:      if (!req_nc_m[21] && hit_r_m[21] && req_write_m[21]) begin wait_phase_c <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_at == 4'd0) begin wait_phase_c <= 4'd1; end
				                else begin wait_phase_c <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[39]) begin wait_phase_c <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_flb1_w) begin wait_phase_c <= 4'd0;
					end else begin
						case (wait_phase_at)
							4'd3: begin wait_phase_c <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[2]) begin wait_phase_c <= 4'd0; end
							      else begin wait_phase_c <= 4'd8; end
							4'd8: begin wait_phase_c <= 4'd0; end
							default: begin wait_phase_c <= next_wait_phase_7; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_at > 4'd5) begin wait_phase_c <= 4'd0; end
				               else begin wait_phase_c <= next_wait_phase_8; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[48]) begin wait_phase_c <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[5])) begin wait_phase_c <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_3)
				S_IDLE:        if (accept_idle_w_b[14] || start_fl_g[22]) begin wait_phase_d <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_d == 4'd9) begin wait_phase_d <= 4'd0; end
				               else begin wait_phase_d <= next_wait_phase_9; end
				S_LOOKUP:      if (!req_nc_m[22] && hit_r_m[22] && req_write_m[22]) begin wait_phase_d <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_d == 4'd0) begin wait_phase_d <= 4'd1; end
				                else begin wait_phase_d <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[40]) begin wait_phase_d <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fla_w) begin wait_phase_d <= 4'd0;
					end else begin
						case (wait_phase_d)
							4'd3: begin wait_phase_d <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[3]) begin wait_phase_d <= 4'd0; end
							      else begin wait_phase_d <= 4'd8; end
							4'd8: begin wait_phase_d <= 4'd0; end
							default: begin wait_phase_d <= next_wait_phase_10; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_d > 4'd5) begin wait_phase_d <= 4'd0; end
				               else begin wait_phase_d <= next_wait_phase_11; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[49]) begin wait_phase_d <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[6])) begin wait_phase_d <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_4)
				S_IDLE:        if (accept_idle_w_b[15] || start_fl_g[23]) begin wait_phase_e <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_e == 4'd9) begin wait_phase_e <= 4'd0; end
				               else begin wait_phase_e <= next_wait_phase_12; end
				S_LOOKUP:      if (!req_nc_m[23] && hit_r_m[23] && req_write_m[23]) begin wait_phase_e <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_e == 4'd0) begin wait_phase_e <= 4'd1; end
				                else begin wait_phase_e <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[41]) begin wait_phase_e <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_flb0_w) begin wait_phase_e <= 4'd0;
					end else begin
						case (wait_phase_e)
							4'd3: begin wait_phase_e <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[4]) begin wait_phase_e <= 4'd0; end
							      else begin wait_phase_e <= 4'd8; end
							4'd8: begin wait_phase_e <= 4'd0; end
							default: begin wait_phase_e <= next_wait_phase_13; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_e > 4'd5) begin wait_phase_e <= 4'd0; end
				               else begin wait_phase_e <= next_wait_phase_14; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[50]) begin wait_phase_e <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[7])) begin wait_phase_e <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_5)
				S_IDLE:        if (accept_idle_w_b[16] || start_fl_g[24]) begin wait_phase_f <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_f == 4'd9) begin wait_phase_f <= 4'd0; end
				               else begin wait_phase_f <= next_wait_phase_15; end
				S_LOOKUP:      if (wp_lk_go_g[0]) begin wait_phase_f <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_f == 4'd0) begin wait_phase_f <= 4'd1; end
				                else begin wait_phase_f <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[42]) begin wait_phase_f <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_flb1_w) begin wait_phase_f <= 4'd0;
					end else begin
						case (wait_phase_f)
							4'd3: begin wait_phase_f <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[5]) begin wait_phase_f <= 4'd0; end
							      else begin wait_phase_f <= 4'd8; end
							4'd8: begin wait_phase_f <= 4'd0; end
							default: begin wait_phase_f <= next_wait_phase_16; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_f > 4'd5) begin wait_phase_f <= 4'd0; end
				               else begin wait_phase_f <= next_wait_phase_17; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[51]) begin wait_phase_f <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[8])) begin wait_phase_f <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_6)
				S_IDLE:        if (accept_idle_w_b[17] || start_fl_g[25]) begin wait_phase_g <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_g == 4'd9) begin wait_phase_g <= 4'd0; end
				               else begin wait_phase_g <= next_wait_phase_18; end
				S_LOOKUP:      if (!req_nc_m[0] && hit_r_m[0] && req_write_m[0]) begin wait_phase_g <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_g == 4'd0) begin wait_phase_g <= 4'd1; end
				                else begin wait_phase_g <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[43]) begin wait_phase_g <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[3]) begin wait_phase_g <= 4'd0;
					end else begin
						case (wait_phase_g)
							4'd3: begin wait_phase_g <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[6]) begin wait_phase_g <= 4'd0; end
							      else begin wait_phase_g <= 4'd8; end
							4'd8: begin wait_phase_g <= 4'd0; end
							default: begin wait_phase_g <= next_wait_phase_19; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_g > 4'd5) begin wait_phase_g <= 4'd0; end
				               else begin wait_phase_g <= next_wait_phase_20; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[52]) begin wait_phase_g <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[9])) begin wait_phase_g <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_7)
				S_IDLE:        if (accept_idle_w_b[18] || start_fl_g[26]) begin wait_phase_h <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_al == 4'd9) begin wait_phase_h <= 4'd0; end
				               else begin wait_phase_h <= next_wait_phase_21; end
				S_LOOKUP:      if (!req_nc_m[1] && hit_r_m[1] && req_write_m[1]) begin wait_phase_h <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_al == 4'd0) begin wait_phase_h <= 4'd1; end
				                else begin wait_phase_h <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[44]) begin wait_phase_h <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[4]) begin wait_phase_h <= 4'd0;
					end else begin
						case (wait_phase_al)
							4'd3: begin wait_phase_h <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[7]) begin wait_phase_h <= 4'd0; end
							      else begin wait_phase_h <= 4'd8; end
							4'd8: begin wait_phase_h <= 4'd0; end
							default: begin wait_phase_h <= next_wait_phase_22; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_al > 4'd5) begin wait_phase_h <= 4'd0; end
				               else begin wait_phase_h <= next_wait_phase_23; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[53]) begin wait_phase_h <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[10])) begin wait_phase_h <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_8)
				S_IDLE:        if (accept_idle_w_b[19] || start_fl_g[27]) begin wait_phase_i <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_l == 4'd9) begin wait_phase_i <= 4'd0; end
				               else begin wait_phase_i <= next_wait_phase_24; end
				S_LOOKUP:      if (!req_nc_m[2] && hit_r_m[2] && req_write_m[2]) begin wait_phase_i <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_l == 4'd0) begin wait_phase_i <= 4'd1; end
				                else begin wait_phase_i <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[45]) begin wait_phase_i <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fla_w) begin wait_phase_i <= 4'd0;
					end else begin
						case (wait_phase_l)
							4'd3: begin wait_phase_i <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[8]) begin wait_phase_i <= 4'd0; end
							      else begin wait_phase_i <= 4'd8; end
							4'd8: begin wait_phase_i <= 4'd0; end
							default: begin wait_phase_i <= next_wait_phase_25; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_l > 4'd5) begin wait_phase_i <= 4'd0; end
				               else begin wait_phase_i <= next_wait_phase_26; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[54]) begin wait_phase_i <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[11])) begin wait_phase_i <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_9)
				S_IDLE:        if (accept_idle_w_b[20] || start_fl_g[28]) begin wait_phase_j <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_j == 4'd9) begin wait_phase_j <= 4'd0; end
				               else begin wait_phase_j <= next_wait_phase_27; end
				S_LOOKUP:      if (!req_nc_m[3] && hit_r_m[3] && req_write_m[3]) begin wait_phase_j <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_j == 4'd0) begin wait_phase_j <= 4'd1; end
				                else begin wait_phase_j <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[46]) begin wait_phase_j <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_flb0_w) begin wait_phase_j <= 4'd0;
					end else begin
						case (wait_phase_j)
							4'd3: begin wait_phase_j <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[9]) begin wait_phase_j <= 4'd0; end
							      else begin wait_phase_j <= 4'd8; end
							4'd8: begin wait_phase_j <= 4'd0; end
							default: begin wait_phase_j <= next_wait_phase_28; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_j > 4'd5) begin wait_phase_j <= 4'd0; end
				               else begin wait_phase_j <= next_wait_phase_29; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[55]) begin wait_phase_j <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[12])) begin wait_phase_j <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_10)
				S_IDLE:        if (accept_idle_w_b[21] || start_fl_g[29]) begin wait_phase_k <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_k == 4'd9) begin wait_phase_k <= 4'd0; end
				               else begin wait_phase_k <= next_wait_phase_30; end
				S_LOOKUP:      if (!req_nc_m[4] && hit_r_m[4] && req_write_m[4]) begin wait_phase_k <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_k == 4'd0) begin wait_phase_k <= 4'd1; end
				                else begin wait_phase_k <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[47]) begin wait_phase_k <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_flb1_w) begin wait_phase_k <= 4'd0;
					end else begin
						case (wait_phase_k)
							4'd3: begin wait_phase_k <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[10]) begin wait_phase_k <= 4'd0; end
							      else begin wait_phase_k <= 4'd8; end
							4'd8: begin wait_phase_k <= 4'd0; end
							default: begin wait_phase_k <= next_wait_phase_31; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_k > 4'd5) begin wait_phase_k <= 4'd0; end
				               else begin wait_phase_k <= next_wait_phase_32; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[56]) begin wait_phase_k <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[13])) begin wait_phase_k <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_11)
				S_IDLE:        if (accept_idle_w_b[22] || start_fl_g[30]) begin wait_phase_l <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_l == 4'd9) begin wait_phase_l <= 4'd0; end
				               else begin wait_phase_l <= next_wait_phase_33; end
				S_LOOKUP:      if (wp_lk_go_g[1]) begin wait_phase_l <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_l == 4'd0) begin wait_phase_l <= 4'd1; end
				                else begin wait_phase_l <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[0]) begin wait_phase_l <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[5]) begin wait_phase_l <= 4'd0;
					end else begin
						case (wait_phase_l)
							4'd3: begin wait_phase_l <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[11]) begin wait_phase_l <= 4'd0; end
							      else begin wait_phase_l <= 4'd8; end
							4'd8: begin wait_phase_l <= 4'd0; end
							default: begin wait_phase_l <= next_wait_phase_34; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_l > 4'd5) begin wait_phase_l <= 4'd0; end
				               else begin wait_phase_l <= next_wait_phase_35; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[57]) begin wait_phase_l <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[14])) begin wait_phase_l <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_12)
				S_IDLE:        if (accept_idle_w_b[23] || start_fl_g[31]) begin wait_phase_m <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_m == 4'd9) begin wait_phase_m <= 4'd0; end
				               else begin wait_phase_m <= next_wait_phase_0; end
				S_LOOKUP:      if (wp_lk_go_g[2]) begin wait_phase_m <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_m == 4'd0) begin wait_phase_m <= 4'd1; end
				                else begin wait_phase_m <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[1]) begin wait_phase_m <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[6]) begin wait_phase_m <= 4'd0;
					end else begin
						case (wait_phase_m)
							4'd3: begin wait_phase_m <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[12]) begin wait_phase_m <= 4'd0; end
							      else begin wait_phase_m <= 4'd8; end
							4'd8: begin wait_phase_m <= 4'd0; end
							default: begin wait_phase_m <= next_wait_phase_1; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_m > 4'd5) begin wait_phase_m <= 4'd0; end
				               else begin wait_phase_m <= next_wait_phase_2; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[58]) begin wait_phase_m <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[15])) begin wait_phase_m <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_13)
				S_IDLE:        if (accept_idle_w_b[24] || start_fl_g[32]) begin wait_phase_n <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_ar == 4'd9) begin wait_phase_n <= 4'd0; end
				               else begin wait_phase_n <= next_wait_phase_3; end
				S_LOOKUP:      if (wp_lk_go_g[3]) begin wait_phase_n <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_ar == 4'd0) begin wait_phase_n <= 4'd1; end
				                else begin wait_phase_n <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[2]) begin wait_phase_n <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[7]) begin wait_phase_n <= 4'd0;
					end else begin
						case (wait_phase_ar)
							4'd3: begin wait_phase_n <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[13]) begin wait_phase_n <= 4'd0; end
							      else begin wait_phase_n <= 4'd8; end
							4'd8: begin wait_phase_n <= 4'd0; end
							default: begin wait_phase_n <= next_wait_phase_4; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_ar > 4'd5) begin wait_phase_n <= 4'd0; end
				               else begin wait_phase_n <= next_wait_phase_5; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[59]) begin wait_phase_n <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[0])) begin wait_phase_n <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_14)
				S_IDLE:        if (accept_idle_w_b[25] || start_fl_g[33]) begin wait_phase_o <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_o == 4'd9) begin wait_phase_o <= 4'd0; end
				               else begin wait_phase_o <= next_wait_phase_6; end
				S_LOOKUP:      if (wp_lk_go_g[4]) begin wait_phase_o <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_o == 4'd0) begin wait_phase_o <= 4'd1; end
				                else begin wait_phase_o <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[3]) begin wait_phase_o <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[8]) begin wait_phase_o <= 4'd0;
					end else begin
						case (wait_phase_o)
							4'd3: begin wait_phase_o <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[14]) begin wait_phase_o <= 4'd0; end
							      else begin wait_phase_o <= 4'd8; end
							4'd8: begin wait_phase_o <= 4'd0; end
							default: begin wait_phase_o <= next_wait_phase_7; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_o > 4'd5) begin wait_phase_o <= 4'd0; end
				               else begin wait_phase_o <= next_wait_phase_8; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[60]) begin wait_phase_o <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[1])) begin wait_phase_o <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_15)
				S_IDLE:        if (accept_idle_w_b[26] || start_fl_g[34]) begin wait_phase_p <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_p == 4'd9) begin wait_phase_p <= 4'd0; end
				               else begin wait_phase_p <= next_wait_phase_9; end
				S_LOOKUP:      if (wp_lk_go_g[5]) begin wait_phase_p <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_p == 4'd0) begin wait_phase_p <= 4'd1; end
				                else begin wait_phase_p <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[4]) begin wait_phase_p <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[9]) begin wait_phase_p <= 4'd0;
					end else begin
						case (wait_phase_p)
							4'd3: begin wait_phase_p <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[15]) begin wait_phase_p <= 4'd0; end
							      else begin wait_phase_p <= 4'd8; end
							4'd8: begin wait_phase_p <= 4'd0; end
							default: begin wait_phase_p <= next_wait_phase_10; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_p > 4'd5) begin wait_phase_p <= 4'd0; end
				               else begin wait_phase_p <= next_wait_phase_11; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[61]) begin wait_phase_p <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[2])) begin wait_phase_p <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_16)
				S_IDLE:        if (accept_idle_w_b[27] || start_fl_g[35]) begin wait_phase_q <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_q == 4'd9) begin wait_phase_q <= 4'd0; end
				               else begin wait_phase_q <= next_wait_phase_12; end
				S_LOOKUP:      if (wp_lk_go_g[6]) begin wait_phase_q <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_q == 4'd0) begin wait_phase_q <= 4'd1; end
				                else begin wait_phase_q <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[5]) begin wait_phase_q <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[10]) begin wait_phase_q <= 4'd0;
					end else begin
						case (wait_phase_q)
							4'd3: begin wait_phase_q <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[16]) begin wait_phase_q <= 4'd0; end
							      else begin wait_phase_q <= 4'd8; end
							4'd8: begin wait_phase_q <= 4'd0; end
							default: begin wait_phase_q <= next_wait_phase_13; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_q > 4'd5) begin wait_phase_q <= 4'd0; end
				               else begin wait_phase_q <= next_wait_phase_14; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[62]) begin wait_phase_q <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[3])) begin wait_phase_q <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_17)
				S_IDLE:        if (accept_idle_w_b[0] || start_fl_g[36]) begin wait_phase_r <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_r == 4'd9) begin wait_phase_r <= 4'd0; end
				               else begin wait_phase_r <= next_wait_phase_15; end
				S_LOOKUP:      if (wp_lk_go_g[7]) begin wait_phase_r <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_r == 4'd0) begin wait_phase_r <= 4'd1; end
				                else begin wait_phase_r <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[6]) begin wait_phase_r <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[11]) begin wait_phase_r <= 4'd0;
					end else begin
						case (wait_phase_r)
							4'd3: begin wait_phase_r <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[17]) begin wait_phase_r <= 4'd0; end
							      else begin wait_phase_r <= 4'd8; end
							4'd8: begin wait_phase_r <= 4'd0; end
							default: begin wait_phase_r <= next_wait_phase_16; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_r > 4'd5) begin wait_phase_r <= 4'd0; end
				               else begin wait_phase_r <= next_wait_phase_17; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[63]) begin wait_phase_r <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[4])) begin wait_phase_r <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_18)
				S_IDLE:        if (accept_idle_w_b[1] || start_fl_g[37]) begin wait_phase_s <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_s == 4'd9) begin wait_phase_s <= 4'd0; end
				               else begin wait_phase_s <= next_wait_phase_18; end
				S_LOOKUP:      if (wp_lk_go_g[8]) begin wait_phase_s <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_s == 4'd0) begin wait_phase_s <= 4'd1; end
				                else begin wait_phase_s <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[7]) begin wait_phase_s <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[12]) begin wait_phase_s <= 4'd0;
					end else begin
						case (wait_phase_s)
							4'd3: begin wait_phase_s <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[18]) begin wait_phase_s <= 4'd0; end
							      else begin wait_phase_s <= 4'd8; end
							4'd8: begin wait_phase_s <= 4'd0; end
							default: begin wait_phase_s <= next_wait_phase_19; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_s > 4'd5) begin wait_phase_s <= 4'd0; end
				               else begin wait_phase_s <= next_wait_phase_20; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[0]) begin wait_phase_s <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[5])) begin wait_phase_s <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_19)
				S_IDLE:        if (accept_idle_w_b[2] || start_fl_g[38]) begin wait_phase_t <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_t == 4'd9) begin wait_phase_t <= 4'd0; end
				               else begin wait_phase_t <= next_wait_phase_21; end
				S_LOOKUP:      if (wp_lk_go_g[9]) begin wait_phase_t <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_t == 4'd0) begin wait_phase_t <= 4'd1; end
				                else begin wait_phase_t <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[8]) begin wait_phase_t <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[13]) begin wait_phase_t <= 4'd0;
					end else begin
						case (wait_phase_t)
							4'd3: begin wait_phase_t <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[19]) begin wait_phase_t <= 4'd0; end
							      else begin wait_phase_t <= 4'd8; end
							4'd8: begin wait_phase_t <= 4'd0; end
							default: begin wait_phase_t <= next_wait_phase_22; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_t > 4'd5) begin wait_phase_t <= 4'd0; end
				               else begin wait_phase_t <= next_wait_phase_23; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[1]) begin wait_phase_t <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[6])) begin wait_phase_t <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_20)
				S_IDLE:        if (accept_idle_w_b[3] || start_fl_g[39]) begin wait_phase_u <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_u == 4'd9) begin wait_phase_u <= 4'd0; end
				               else begin wait_phase_u <= next_wait_phase_24; end
				S_LOOKUP:      if (wp_lk_go_g[10]) begin wait_phase_u <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_u == 4'd0) begin wait_phase_u <= 4'd1; end
				                else begin wait_phase_u <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[9]) begin wait_phase_u <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[14]) begin wait_phase_u <= 4'd0;
					end else begin
						case (wait_phase_u)
							4'd3: begin wait_phase_u <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[20]) begin wait_phase_u <= 4'd0; end
							      else begin wait_phase_u <= 4'd8; end
							4'd8: begin wait_phase_u <= 4'd0; end
							default: begin wait_phase_u <= next_wait_phase_25; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_u > 4'd5) begin wait_phase_u <= 4'd0; end
				               else begin wait_phase_u <= next_wait_phase_26; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[2]) begin wait_phase_u <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[7])) begin wait_phase_u <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_21)
				S_IDLE:        if (accept_idle_w_b[4] || start_fl_g[40]) begin wait_phase_v <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_as == 4'd9) begin wait_phase_v <= 4'd0; end
				               else begin wait_phase_v <= next_wait_phase_27; end
				S_LOOKUP:      if (wp_lk_go_g[11]) begin wait_phase_v <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_as == 4'd0) begin wait_phase_v <= 4'd1; end
				                else begin wait_phase_v <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[10]) begin wait_phase_v <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[15]) begin wait_phase_v <= 4'd0;
					end else begin
						case (wait_phase_as)
							4'd3: begin wait_phase_v <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[21]) begin wait_phase_v <= 4'd0; end
							      else begin wait_phase_v <= 4'd8; end
							4'd8: begin wait_phase_v <= 4'd0; end
							default: begin wait_phase_v <= next_wait_phase_28; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_as > 4'd5) begin wait_phase_v <= 4'd0; end
				               else begin wait_phase_v <= next_wait_phase_29; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[3]) begin wait_phase_v <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[8])) begin wait_phase_v <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_22)
				S_IDLE:        if (accept_idle_w_b[5] || start_fl_g[41]) begin wait_phase_w <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_w == 4'd9) begin wait_phase_w <= 4'd0; end
				               else begin wait_phase_w <= next_wait_phase_30; end
				S_LOOKUP:      if (wp_lk_go_g[12]) begin wait_phase_w <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_w == 4'd0) begin wait_phase_w <= 4'd1; end
				                else begin wait_phase_w <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[11]) begin wait_phase_w <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[16]) begin wait_phase_w <= 4'd0;
					end else begin
						case (wait_phase_w)
							4'd3: begin wait_phase_w <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[22]) begin wait_phase_w <= 4'd0; end
							      else begin wait_phase_w <= 4'd8; end
							4'd8: begin wait_phase_w <= 4'd0; end
							default: begin wait_phase_w <= next_wait_phase_31; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_w > 4'd5) begin wait_phase_w <= 4'd0; end
				               else begin wait_phase_w <= next_wait_phase_32; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[4]) begin wait_phase_w <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[9])) begin wait_phase_w <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_23)
				S_IDLE:        if (accept_idle_w_b[6] || start_fl_g[42]) begin wait_phase_x <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_x == 4'd9) begin wait_phase_x <= 4'd0; end
				               else begin wait_phase_x <= next_wait_phase_33; end
				S_LOOKUP:      if (wp_lk_go_g[13]) begin wait_phase_x <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_x == 4'd0) begin wait_phase_x <= 4'd1; end
				                else begin wait_phase_x <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[12]) begin wait_phase_x <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[17]) begin wait_phase_x <= 4'd0;
					end else begin
						case (wait_phase_x)
							4'd3: begin wait_phase_x <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[23]) begin wait_phase_x <= 4'd0; end
							      else begin wait_phase_x <= 4'd8; end
							4'd8: begin wait_phase_x <= 4'd0; end
							default: begin wait_phase_x <= next_wait_phase_34; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_x > 4'd5) begin wait_phase_x <= 4'd0; end
				               else begin wait_phase_x <= next_wait_phase_35; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[5]) begin wait_phase_x <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[10])) begin wait_phase_x <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_24)
				S_IDLE:        if (accept_idle_w_b[7] || start_fl_g[43]) begin wait_phase_y <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_y == 4'd9) begin wait_phase_y <= 4'd0; end
				               else begin wait_phase_y <= next_wait_phase_0; end
				S_LOOKUP:      if (wp_lk_go_g[14]) begin wait_phase_y <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_y == 4'd0) begin wait_phase_y <= 4'd1; end
				                else begin wait_phase_y <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[13]) begin wait_phase_y <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[18]) begin wait_phase_y <= 4'd0;
					end else begin
						case (wait_phase_y)
							4'd3: begin wait_phase_y <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[22]) begin wait_phase_y <= 4'd0; end
							      else begin wait_phase_y <= 4'd8; end
							4'd8: begin wait_phase_y <= 4'd0; end
							default: begin wait_phase_y <= next_wait_phase_1; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_y > 4'd5) begin wait_phase_y <= 4'd0; end
				               else begin wait_phase_y <= next_wait_phase_2; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[6]) begin wait_phase_y <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[11])) begin wait_phase_y <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_25)
				S_IDLE:        if (accept_idle_w_b[8] || start_fl_g[44]) begin wait_phase_z <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_aq == 4'd9) begin wait_phase_z <= 4'd0; end
				               else begin wait_phase_z <= next_wait_phase_3; end
				S_LOOKUP:      if (wp_lk_go_g[15]) begin wait_phase_z <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_aq == 4'd0) begin wait_phase_z <= 4'd1; end
				                else begin wait_phase_z <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[14]) begin wait_phase_z <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[19]) begin wait_phase_z <= 4'd0;
					end else begin
						case (wait_phase_aq)
							4'd3: begin wait_phase_z <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[1]) begin wait_phase_z <= 4'd0; end
							      else begin wait_phase_z <= 4'd8; end
							4'd8: begin wait_phase_z <= 4'd0; end
							default: begin wait_phase_z <= next_wait_phase_4; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_aq > 4'd5) begin wait_phase_z <= 4'd0; end
				               else begin wait_phase_z <= next_wait_phase_5; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[7]) begin wait_phase_z <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[12])) begin wait_phase_z <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_26)
				S_IDLE:        if (accept_idle_w_b[9] || start_fl_g[45]) begin wait_phase_aa <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_aa == 4'd9) begin wait_phase_aa <= 4'd0; end
				               else begin wait_phase_aa <= next_wait_phase_6; end
				S_LOOKUP:      if (wp_lk_go_g[0]) begin wait_phase_aa <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_aa == 4'd0) begin wait_phase_aa <= 4'd1; end
				                else begin wait_phase_aa <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[15]) begin wait_phase_aa <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[20]) begin wait_phase_aa <= 4'd0;
					end else begin
						case (wait_phase_aa)
							4'd3: begin wait_phase_aa <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[2]) begin wait_phase_aa <= 4'd0; end
							      else begin wait_phase_aa <= 4'd8; end
							4'd8: begin wait_phase_aa <= 4'd0; end
							default: begin wait_phase_aa <= next_wait_phase_7; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_aa > 4'd5) begin wait_phase_aa <= 4'd0; end
				               else begin wait_phase_aa <= next_wait_phase_8; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[8]) begin wait_phase_aa <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[13])) begin wait_phase_aa <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_27)
				S_IDLE:        if (accept_idle_w_b[10] || start_fl_g[46]) begin wait_phase_ab <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_ab == 4'd9) begin wait_phase_ab <= 4'd0; end
				               else begin wait_phase_ab <= next_wait_phase_9; end
				S_LOOKUP:      if (wp_lk_go_g[1]) begin wait_phase_ab <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_ab == 4'd0) begin wait_phase_ab <= 4'd1; end
				                else begin wait_phase_ab <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[16]) begin wait_phase_ab <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[21]) begin wait_phase_ab <= 4'd0;
					end else begin
						case (wait_phase_ab)
							4'd3: begin wait_phase_ab <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[3]) begin wait_phase_ab <= 4'd0; end
							      else begin wait_phase_ab <= 4'd8; end
							4'd8: begin wait_phase_ab <= 4'd0; end
							default: begin wait_phase_ab <= next_wait_phase_10; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_ab > 4'd5) begin wait_phase_ab <= 4'd0; end
				               else begin wait_phase_ab <= next_wait_phase_11; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[9]) begin wait_phase_ab <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[14])) begin wait_phase_ab <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_48)
				S_IDLE:        if (accept_idle_w_b[11] || start_fl_g[47]) begin wait_phase_ac <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_ac == 4'd9) begin wait_phase_ac <= 4'd0; end
				               else begin wait_phase_ac <= next_wait_phase_12; end
				S_LOOKUP:      if (wp_lk_go_g[2]) begin wait_phase_ac <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_ac == 4'd0) begin wait_phase_ac <= 4'd1; end
				                else begin wait_phase_ac <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[17]) begin wait_phase_ac <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[22]) begin wait_phase_ac <= 4'd0;
					end else begin
						case (wait_phase_ac)
							4'd3: begin wait_phase_ac <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[4]) begin wait_phase_ac <= 4'd0; end
							      else begin wait_phase_ac <= 4'd8; end
							4'd8: begin wait_phase_ac <= 4'd0; end
							default: begin wait_phase_ac <= next_wait_phase_13; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_ac > 4'd5) begin wait_phase_ac <= 4'd0; end
				               else begin wait_phase_ac <= next_wait_phase_14; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[10]) begin wait_phase_ac <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[15])) begin wait_phase_ac <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_49)
				S_IDLE:        if (accept_idle_w_b[12] || start_fl_g[0]) begin wait_phase_ad <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_ad == 4'd9) begin wait_phase_ad <= 4'd0; end
				               else begin wait_phase_ad <= next_wait_phase_15; end
				S_LOOKUP:      if (wp_lk_go_g[3]) begin wait_phase_ad <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_ad == 4'd0) begin wait_phase_ad <= 4'd1; end
				                else begin wait_phase_ad <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[18]) begin wait_phase_ad <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[23]) begin wait_phase_ad <= 4'd0;
					end else begin
						case (wait_phase_ad)
							4'd3: begin wait_phase_ad <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[5]) begin wait_phase_ad <= 4'd0; end
							      else begin wait_phase_ad <= 4'd8; end
							4'd8: begin wait_phase_ad <= 4'd0; end
							default: begin wait_phase_ad <= next_wait_phase_16; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_ad > 4'd5) begin wait_phase_ad <= 4'd0; end
				               else begin wait_phase_ad <= next_wait_phase_17; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[11]) begin wait_phase_ad <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[0])) begin wait_phase_ad <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_50)
				S_IDLE:        if (accept_idle_w_b[13] || start_fl_g[1]) begin wait_phase_ae <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_ae == 4'd9) begin wait_phase_ae <= 4'd0; end
				               else begin wait_phase_ae <= next_wait_phase_18; end
				S_LOOKUP:      if (wp_lk_go_g[4]) begin wait_phase_ae <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_ae == 4'd0) begin wait_phase_ae <= 4'd1; end
				                else begin wait_phase_ae <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[19]) begin wait_phase_ae <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[24]) begin wait_phase_ae <= 4'd0;
					end else begin
						case (wait_phase_ae)
							4'd3: begin wait_phase_ae <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[6]) begin wait_phase_ae <= 4'd0; end
							      else begin wait_phase_ae <= 4'd8; end
							4'd8: begin wait_phase_ae <= 4'd0; end
							default: begin wait_phase_ae <= next_wait_phase_19; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_ae > 4'd5) begin wait_phase_ae <= 4'd0; end
				               else begin wait_phase_ae <= next_wait_phase_20; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[12]) begin wait_phase_ae <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[1])) begin wait_phase_ae <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_51)
				S_IDLE:        if (accept_idle_w_b[14] || start_fl_g[2]) begin wait_phase_af <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_af == 4'd9) begin wait_phase_af <= 4'd0; end
				               else begin wait_phase_af <= next_wait_phase_21; end
				S_LOOKUP:      if (wp_lk_go_g[5]) begin wait_phase_af <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_af == 4'd0) begin wait_phase_af <= 4'd1; end
				                else begin wait_phase_af <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[20]) begin wait_phase_af <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[25]) begin wait_phase_af <= 4'd0;
					end else begin
						case (wait_phase_af)
							4'd3: begin wait_phase_af <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[7]) begin wait_phase_af <= 4'd0; end
							      else begin wait_phase_af <= 4'd8; end
							4'd8: begin wait_phase_af <= 4'd0; end
							default: begin wait_phase_af <= next_wait_phase_22; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_af > 4'd5) begin wait_phase_af <= 4'd0; end
				               else begin wait_phase_af <= next_wait_phase_23; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[13]) begin wait_phase_af <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[2])) begin wait_phase_af <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_52)
				S_IDLE:        if (accept_idle_w_b[15] || start_fl_g[3]) begin wait_phase_ag <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_ag == 4'd9) begin wait_phase_ag <= 4'd0; end
				               else begin wait_phase_ag <= next_wait_phase_24; end
				S_LOOKUP:      if (wp_lk_go_g[6]) begin wait_phase_ag <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_ag == 4'd0) begin wait_phase_ag <= 4'd1; end
				                else begin wait_phase_ag <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[21]) begin wait_phase_ag <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[26]) begin wait_phase_ag <= 4'd0;
					end else begin
						case (wait_phase_ag)
							4'd3: begin wait_phase_ag <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[8]) begin wait_phase_ag <= 4'd0; end
							      else begin wait_phase_ag <= 4'd8; end
							4'd8: begin wait_phase_ag <= 4'd0; end
							default: begin wait_phase_ag <= next_wait_phase_25; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_ag > 4'd5) begin wait_phase_ag <= 4'd0; end
				               else begin wait_phase_ag <= next_wait_phase_26; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[14]) begin wait_phase_ag <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[3])) begin wait_phase_ag <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_53)
				S_IDLE:        if (accept_idle_w_b[16] || start_fl_g[4]) begin wait_phase_ah <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_ah == 4'd9) begin wait_phase_ah <= 4'd0; end
				               else begin wait_phase_ah <= next_wait_phase_27; end
				S_LOOKUP:      if (wp_lk_go_g[7]) begin wait_phase_ah <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_ah == 4'd0) begin wait_phase_ah <= 4'd1; end
				                else begin wait_phase_ah <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[22]) begin wait_phase_ah <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[27]) begin wait_phase_ah <= 4'd0;
					end else begin
						case (wait_phase_ah)
							4'd3: begin wait_phase_ah <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[9]) begin wait_phase_ah <= 4'd0; end
							      else begin wait_phase_ah <= 4'd8; end
							4'd8: begin wait_phase_ah <= 4'd0; end
							default: begin wait_phase_ah <= next_wait_phase_28; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_ah > 4'd5) begin wait_phase_ah <= 4'd0; end
				               else begin wait_phase_ah <= next_wait_phase_29; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[15]) begin wait_phase_ah <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[4])) begin wait_phase_ah <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_54)
				S_IDLE:        if (accept_idle_w_b[17] || start_fl_g[5]) begin wait_phase_ai <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_ai == 4'd9) begin wait_phase_ai <= 4'd0; end
				               else begin wait_phase_ai <= next_wait_phase_30; end
				S_LOOKUP:      if (wp_lk_go_g[8]) begin wait_phase_ai <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_ai == 4'd0) begin wait_phase_ai <= 4'd1; end
				                else begin wait_phase_ai <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[23]) begin wait_phase_ai <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[28]) begin wait_phase_ai <= 4'd0;
					end else begin
						case (wait_phase_ai)
							4'd3: begin wait_phase_ai <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[10]) begin wait_phase_ai <= 4'd0; end
							      else begin wait_phase_ai <= 4'd8; end
							4'd8: begin wait_phase_ai <= 4'd0; end
							default: begin wait_phase_ai <= next_wait_phase_31; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_ai > 4'd5) begin wait_phase_ai <= 4'd0; end
				               else begin wait_phase_ai <= next_wait_phase_32; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[16]) begin wait_phase_ai <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[5])) begin wait_phase_ai <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_55)
				S_IDLE:        if (accept_idle_w_b[18] || start_fl_g[6]) begin wait_phase_aj <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_aj == 4'd9) begin wait_phase_aj <= 4'd0; end
				               else begin wait_phase_aj <= next_wait_phase_33; end
				S_LOOKUP:      if (wp_lk_go_g[9]) begin wait_phase_aj <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_aj == 4'd0) begin wait_phase_aj <= 4'd1; end
				                else begin wait_phase_aj <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[24]) begin wait_phase_aj <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[29]) begin wait_phase_aj <= 4'd0;
					end else begin
						case (wait_phase_aj)
							4'd3: begin wait_phase_aj <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[11]) begin wait_phase_aj <= 4'd0; end
							      else begin wait_phase_aj <= 4'd8; end
							4'd8: begin wait_phase_aj <= 4'd0; end
							default: begin wait_phase_aj <= next_wait_phase_34; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_aj > 4'd5) begin wait_phase_aj <= 4'd0; end
				               else begin wait_phase_aj <= next_wait_phase_35; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[17]) begin wait_phase_aj <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[6])) begin wait_phase_aj <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_28)
				S_IDLE:        if (accept_idle_w_b[19] || start_fl_g[7]) begin wait_phase_nxt_r0 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r0 == 4'd9) begin wait_phase_nxt_r0 <= 4'd0; end
				               else begin wait_phase_nxt_r0 <= next_wait_phase_0; end
				S_LOOKUP:      if (wp_lk_go_g[2]) begin wait_phase_nxt_r0 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r0 == 4'd0) begin wait_phase_nxt_r0 <= 4'd1; end
				                else begin wait_phase_nxt_r0 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[25]) begin wait_phase_nxt_r0 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[30]) begin wait_phase_nxt_r0 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r0)
							4'd3: begin wait_phase_nxt_r0 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[12]) begin wait_phase_nxt_r0 <= 4'd0; end
							      else begin wait_phase_nxt_r0 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r0 <= 4'd0; end
							default: begin wait_phase_nxt_r0 <= next_wait_phase_0; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r0 > 4'd5) begin wait_phase_nxt_r0 <= 4'd0; end
				               else begin wait_phase_nxt_r0 <= next_wait_phase_0; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[18]) begin wait_phase_nxt_r0 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[7])) begin wait_phase_nxt_r0 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_29)
				S_IDLE:        if (accept_idle_w_b[20] || start_fl_g[8]) begin wait_phase_nxt_r1 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r1 == 4'd9) begin wait_phase_nxt_r1 <= 4'd0; end
				               else begin wait_phase_nxt_r1 <= next_wait_phase_1; end
				S_LOOKUP:      if (wp_lk_go_g[3]) begin wait_phase_nxt_r1 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r1 == 4'd0) begin wait_phase_nxt_r1 <= 4'd1; end
				                else begin wait_phase_nxt_r1 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[26]) begin wait_phase_nxt_r1 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[31]) begin wait_phase_nxt_r1 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r1)
							4'd3: begin wait_phase_nxt_r1 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[13]) begin wait_phase_nxt_r1 <= 4'd0; end
							      else begin wait_phase_nxt_r1 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r1 <= 4'd0; end
							default: begin wait_phase_nxt_r1 <= next_wait_phase_1; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r1 > 4'd5) begin wait_phase_nxt_r1 <= 4'd0; end
				               else begin wait_phase_nxt_r1 <= next_wait_phase_1; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[19]) begin wait_phase_nxt_r1 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[8])) begin wait_phase_nxt_r1 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_30)
				S_IDLE:        if (accept_idle_w_b[21] || start_fl_g[9]) begin wait_phase_nxt_r2 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r2 == 4'd9) begin wait_phase_nxt_r2 <= 4'd0; end
				               else begin wait_phase_nxt_r2 <= next_wait_phase_2; end
				S_LOOKUP:      if (wp_lk_go_g[4]) begin wait_phase_nxt_r2 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r2 == 4'd0) begin wait_phase_nxt_r2 <= 4'd1; end
				                else begin wait_phase_nxt_r2 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[27]) begin wait_phase_nxt_r2 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[0]) begin wait_phase_nxt_r2 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r2)
							4'd3: begin wait_phase_nxt_r2 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[14]) begin wait_phase_nxt_r2 <= 4'd0; end
							      else begin wait_phase_nxt_r2 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r2 <= 4'd0; end
							default: begin wait_phase_nxt_r2 <= next_wait_phase_2; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r2 > 4'd5) begin wait_phase_nxt_r2 <= 4'd0; end
				               else begin wait_phase_nxt_r2 <= next_wait_phase_2; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[20]) begin wait_phase_nxt_r2 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[9])) begin wait_phase_nxt_r2 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_31)
				S_IDLE:        if (accept_idle_w_b[22] || start_fl_g[10]) begin wait_phase_nxt_r3 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r3 == 4'd9) begin wait_phase_nxt_r3 <= 4'd0; end
				               else begin wait_phase_nxt_r3 <= next_wait_phase_3; end
				S_LOOKUP:      if (wp_lk_go_g[5]) begin wait_phase_nxt_r3 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r3 == 4'd0) begin wait_phase_nxt_r3 <= 4'd1; end
				                else begin wait_phase_nxt_r3 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[28]) begin wait_phase_nxt_r3 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[1]) begin wait_phase_nxt_r3 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r3)
							4'd3: begin wait_phase_nxt_r3 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[15]) begin wait_phase_nxt_r3 <= 4'd0; end
							      else begin wait_phase_nxt_r3 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r3 <= 4'd0; end
							default: begin wait_phase_nxt_r3 <= next_wait_phase_3; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r3 > 4'd5) begin wait_phase_nxt_r3 <= 4'd0; end
				               else begin wait_phase_nxt_r3 <= next_wait_phase_3; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[21]) begin wait_phase_nxt_r3 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[10])) begin wait_phase_nxt_r3 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_32)
				S_IDLE:        if (accept_idle_w_b[23] || start_fl_g[11]) begin wait_phase_nxt_r4 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r4 == 4'd9) begin wait_phase_nxt_r4 <= 4'd0; end
				               else begin wait_phase_nxt_r4 <= next_wait_phase_4; end
				S_LOOKUP:      if (wp_lk_go_g[6]) begin wait_phase_nxt_r4 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r4 == 4'd0) begin wait_phase_nxt_r4 <= 4'd1; end
				                else begin wait_phase_nxt_r4 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[29]) begin wait_phase_nxt_r4 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[2]) begin wait_phase_nxt_r4 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r4)
							4'd3: begin wait_phase_nxt_r4 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[16]) begin wait_phase_nxt_r4 <= 4'd0; end
							      else begin wait_phase_nxt_r4 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r4 <= 4'd0; end
							default: begin wait_phase_nxt_r4 <= next_wait_phase_4; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r4 > 4'd5) begin wait_phase_nxt_r4 <= 4'd0; end
				               else begin wait_phase_nxt_r4 <= next_wait_phase_4; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[22]) begin wait_phase_nxt_r4 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[11])) begin wait_phase_nxt_r4 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_33)
				S_IDLE:        if (accept_idle_w_b[24] || start_fl_g[12]) begin wait_phase_nxt_r5 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r5 == 4'd9) begin wait_phase_nxt_r5 <= 4'd0; end
				               else begin wait_phase_nxt_r5 <= next_wait_phase_5; end
				S_LOOKUP:      if (wp_lk_go_g[7]) begin wait_phase_nxt_r5 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r5 == 4'd0) begin wait_phase_nxt_r5 <= 4'd1; end
				                else begin wait_phase_nxt_r5 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[30]) begin wait_phase_nxt_r5 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[3]) begin wait_phase_nxt_r5 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r5)
							4'd3: begin wait_phase_nxt_r5 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[17]) begin wait_phase_nxt_r5 <= 4'd0; end
							      else begin wait_phase_nxt_r5 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r5 <= 4'd0; end
							default: begin wait_phase_nxt_r5 <= next_wait_phase_5; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r5 > 4'd5) begin wait_phase_nxt_r5 <= 4'd0; end
				               else begin wait_phase_nxt_r5 <= next_wait_phase_5; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[23]) begin wait_phase_nxt_r5 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[12])) begin wait_phase_nxt_r5 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_34)
				S_IDLE:        if (accept_idle_w_b[25] || start_fl_g[13]) begin wait_phase_nxt_r6 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r6 == 4'd9) begin wait_phase_nxt_r6 <= 4'd0; end
				               else begin wait_phase_nxt_r6 <= next_wait_phase_6; end
				S_LOOKUP:      if (wp_lk_go_g[8]) begin wait_phase_nxt_r6 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r6 == 4'd0) begin wait_phase_nxt_r6 <= 4'd1; end
				                else begin wait_phase_nxt_r6 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[31]) begin wait_phase_nxt_r6 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[4]) begin wait_phase_nxt_r6 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r6)
							4'd3: begin wait_phase_nxt_r6 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[18]) begin wait_phase_nxt_r6 <= 4'd0; end
							      else begin wait_phase_nxt_r6 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r6 <= 4'd0; end
							default: begin wait_phase_nxt_r6 <= next_wait_phase_6; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r6 > 4'd5) begin wait_phase_nxt_r6 <= 4'd0; end
				               else begin wait_phase_nxt_r6 <= next_wait_phase_6; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[24]) begin wait_phase_nxt_r6 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[13])) begin wait_phase_nxt_r6 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_35)
				S_IDLE:        if (accept_idle_w_b[26] || start_fl_g[14]) begin wait_phase_nxt_r7 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r7 == 4'd9) begin wait_phase_nxt_r7 <= 4'd0; end
				               else begin wait_phase_nxt_r7 <= next_wait_phase_7; end
				S_LOOKUP:      if (wp_lk_go_g[9]) begin wait_phase_nxt_r7 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r7 == 4'd0) begin wait_phase_nxt_r7 <= 4'd1; end
				                else begin wait_phase_nxt_r7 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[32]) begin wait_phase_nxt_r7 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[5]) begin wait_phase_nxt_r7 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r7)
							4'd3: begin wait_phase_nxt_r7 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[19]) begin wait_phase_nxt_r7 <= 4'd0; end
							      else begin wait_phase_nxt_r7 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r7 <= 4'd0; end
							default: begin wait_phase_nxt_r7 <= next_wait_phase_7; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r7 > 4'd5) begin wait_phase_nxt_r7 <= 4'd0; end
				               else begin wait_phase_nxt_r7 <= next_wait_phase_7; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[25]) begin wait_phase_nxt_r7 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[14])) begin wait_phase_nxt_r7 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_36)
				S_IDLE:        if (accept_idle_w_b[27] || start_fl_g[15]) begin wait_phase_nxt_r8 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r8 == 4'd9) begin wait_phase_nxt_r8 <= 4'd0; end
				               else begin wait_phase_nxt_r8 <= next_wait_phase_8; end
				S_LOOKUP:      if (wp_lk_go_g[10]) begin wait_phase_nxt_r8 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r8 == 4'd0) begin wait_phase_nxt_r8 <= 4'd1; end
				                else begin wait_phase_nxt_r8 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[33]) begin wait_phase_nxt_r8 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[6]) begin wait_phase_nxt_r8 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r8)
							4'd3: begin wait_phase_nxt_r8 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[20]) begin wait_phase_nxt_r8 <= 4'd0; end
							      else begin wait_phase_nxt_r8 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r8 <= 4'd0; end
							default: begin wait_phase_nxt_r8 <= next_wait_phase_8; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r8 > 4'd5) begin wait_phase_nxt_r8 <= 4'd0; end
				               else begin wait_phase_nxt_r8 <= next_wait_phase_8; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[26]) begin wait_phase_nxt_r8 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[15])) begin wait_phase_nxt_r8 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_37)
				S_IDLE:        if (accept_idle_w_b[0] || start_fl_g[16]) begin wait_phase_nxt_r9 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r9 == 4'd9) begin wait_phase_nxt_r9 <= 4'd0; end
				               else begin wait_phase_nxt_r9 <= next_wait_phase_9; end
				S_LOOKUP:      if (wp_lk_go_g[11]) begin wait_phase_nxt_r9 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r9 == 4'd0) begin wait_phase_nxt_r9 <= 4'd1; end
				                else begin wait_phase_nxt_r9 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[34]) begin wait_phase_nxt_r9 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[7]) begin wait_phase_nxt_r9 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r9)
							4'd3: begin wait_phase_nxt_r9 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[21]) begin wait_phase_nxt_r9 <= 4'd0; end
							      else begin wait_phase_nxt_r9 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r9 <= 4'd0; end
							default: begin wait_phase_nxt_r9 <= next_wait_phase_9; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r9 > 4'd5) begin wait_phase_nxt_r9 <= 4'd0; end
				               else begin wait_phase_nxt_r9 <= next_wait_phase_9; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[27]) begin wait_phase_nxt_r9 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[0])) begin wait_phase_nxt_r9 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_38)
				S_IDLE:        if (accept_idle_w_b[1] || start_fl_g[17]) begin wait_phase_nxt_r10 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r10 == 4'd9) begin wait_phase_nxt_r10 <= 4'd0; end
				               else begin wait_phase_nxt_r10 <= next_wait_phase_10; end
				S_LOOKUP:      if (wp_lk_go_g[12]) begin wait_phase_nxt_r10 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r10 == 4'd0) begin wait_phase_nxt_r10 <= 4'd1; end
				                else begin wait_phase_nxt_r10 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[35]) begin wait_phase_nxt_r10 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[8]) begin wait_phase_nxt_r10 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r10)
							4'd3: begin wait_phase_nxt_r10 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[22]) begin wait_phase_nxt_r10 <= 4'd0; end
							      else begin wait_phase_nxt_r10 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r10 <= 4'd0; end
							default: begin wait_phase_nxt_r10 <= next_wait_phase_10; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r10 > 4'd5) begin wait_phase_nxt_r10 <= 4'd0; end
				               else begin wait_phase_nxt_r10 <= next_wait_phase_10; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[28]) begin wait_phase_nxt_r10 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[1])) begin wait_phase_nxt_r10 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_39)
				S_IDLE:        if (accept_idle_w_b[2] || start_fl_g[18]) begin wait_phase_nxt_r11 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r11 == 4'd9) begin wait_phase_nxt_r11 <= 4'd0; end
				               else begin wait_phase_nxt_r11 <= next_wait_phase_11; end
				S_LOOKUP:      if (wp_lk_go_g[13]) begin wait_phase_nxt_r11 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r11 == 4'd0) begin wait_phase_nxt_r11 <= 4'd1; end
				                else begin wait_phase_nxt_r11 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[36]) begin wait_phase_nxt_r11 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[9]) begin wait_phase_nxt_r11 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r11)
							4'd3: begin wait_phase_nxt_r11 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[23]) begin wait_phase_nxt_r11 <= 4'd0; end
							      else begin wait_phase_nxt_r11 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r11 <= 4'd0; end
							default: begin wait_phase_nxt_r11 <= next_wait_phase_11; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r11 > 4'd5) begin wait_phase_nxt_r11 <= 4'd0; end
				               else begin wait_phase_nxt_r11 <= next_wait_phase_11; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[29]) begin wait_phase_nxt_r11 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[2])) begin wait_phase_nxt_r11 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_40)
				S_IDLE:        if (accept_idle_w_b[3] || start_fl_g[19]) begin wait_phase_nxt_r12 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r12 == 4'd9) begin wait_phase_nxt_r12 <= 4'd0; end
				               else begin wait_phase_nxt_r12 <= next_wait_phase_12; end
				S_LOOKUP:      if (wp_lk_go_g[14]) begin wait_phase_nxt_r12 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r12 == 4'd0) begin wait_phase_nxt_r12 <= 4'd1; end
				                else begin wait_phase_nxt_r12 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[37]) begin wait_phase_nxt_r12 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[10]) begin wait_phase_nxt_r12 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r12)
							4'd3: begin wait_phase_nxt_r12 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[23]) begin wait_phase_nxt_r12 <= 4'd0; end
							      else begin wait_phase_nxt_r12 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r12 <= 4'd0; end
							default: begin wait_phase_nxt_r12 <= next_wait_phase_12; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r12 > 4'd5) begin wait_phase_nxt_r12 <= 4'd0; end
				               else begin wait_phase_nxt_r12 <= next_wait_phase_12; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[30]) begin wait_phase_nxt_r12 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[3])) begin wait_phase_nxt_r12 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_41)
				S_IDLE:        if (accept_idle_w_b[4] || start_fl_g[20]) begin wait_phase_nxt_r13 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r13 == 4'd9) begin wait_phase_nxt_r13 <= 4'd0; end
				               else begin wait_phase_nxt_r13 <= next_wait_phase_13; end
				S_LOOKUP:      if (wp_lk_go_g[15]) begin wait_phase_nxt_r13 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r13 == 4'd0) begin wait_phase_nxt_r13 <= 4'd1; end
				                else begin wait_phase_nxt_r13 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[38]) begin wait_phase_nxt_r13 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[11]) begin wait_phase_nxt_r13 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r13)
							4'd3: begin wait_phase_nxt_r13 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[1]) begin wait_phase_nxt_r13 <= 4'd0; end
							      else begin wait_phase_nxt_r13 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r13 <= 4'd0; end
							default: begin wait_phase_nxt_r13 <= next_wait_phase_13; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r13 > 4'd5) begin wait_phase_nxt_r13 <= 4'd0; end
				               else begin wait_phase_nxt_r13 <= next_wait_phase_13; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[31]) begin wait_phase_nxt_r13 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[4])) begin wait_phase_nxt_r13 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_42)
				S_IDLE:        if (accept_idle_w_b[5] || start_fl_g[21]) begin wait_phase_nxt_r14 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r14 == 4'd9) begin wait_phase_nxt_r14 <= 4'd0; end
				               else begin wait_phase_nxt_r14 <= next_wait_phase_14; end
				S_LOOKUP:      if (wp_lk_go_g[0]) begin wait_phase_nxt_r14 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r14 == 4'd0) begin wait_phase_nxt_r14 <= 4'd1; end
				                else begin wait_phase_nxt_r14 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[39]) begin wait_phase_nxt_r14 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[12]) begin wait_phase_nxt_r14 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r14)
							4'd3: begin wait_phase_nxt_r14 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[2]) begin wait_phase_nxt_r14 <= 4'd0; end
							      else begin wait_phase_nxt_r14 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r14 <= 4'd0; end
							default: begin wait_phase_nxt_r14 <= next_wait_phase_14; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r14 > 4'd5) begin wait_phase_nxt_r14 <= 4'd0; end
				               else begin wait_phase_nxt_r14 <= next_wait_phase_14; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[32]) begin wait_phase_nxt_r14 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[5])) begin wait_phase_nxt_r14 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_43)
				S_IDLE:        if (accept_idle_w_b[6] || start_fl_g[22]) begin wait_phase_nxt_r15 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r15 == 4'd9) begin wait_phase_nxt_r15 <= 4'd0; end
				               else begin wait_phase_nxt_r15 <= next_wait_phase_15; end
				S_LOOKUP:      if (wp_lk_go_g[1]) begin wait_phase_nxt_r15 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r15 == 4'd0) begin wait_phase_nxt_r15 <= 4'd1; end
				                else begin wait_phase_nxt_r15 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[40]) begin wait_phase_nxt_r15 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[13]) begin wait_phase_nxt_r15 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r15)
							4'd3: begin wait_phase_nxt_r15 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[3]) begin wait_phase_nxt_r15 <= 4'd0; end
							      else begin wait_phase_nxt_r15 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r15 <= 4'd0; end
							default: begin wait_phase_nxt_r15 <= next_wait_phase_15; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r15 > 4'd5) begin wait_phase_nxt_r15 <= 4'd0; end
				               else begin wait_phase_nxt_r15 <= next_wait_phase_15; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[33]) begin wait_phase_nxt_r15 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[6])) begin wait_phase_nxt_r15 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_44)
				S_IDLE:        if (accept_idle_w_b[7] || start_fl_g[23]) begin wait_phase_nxt_r16 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r16 == 4'd9) begin wait_phase_nxt_r16 <= 4'd0; end
				               else begin wait_phase_nxt_r16 <= next_wait_phase_16; end
				S_LOOKUP:      if (wp_lk_go_g[2]) begin wait_phase_nxt_r16 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r16 == 4'd0) begin wait_phase_nxt_r16 <= 4'd1; end
				                else begin wait_phase_nxt_r16 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[41]) begin wait_phase_nxt_r16 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[14]) begin wait_phase_nxt_r16 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r16)
							4'd3: begin wait_phase_nxt_r16 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[4]) begin wait_phase_nxt_r16 <= 4'd0; end
							      else begin wait_phase_nxt_r16 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r16 <= 4'd0; end
							default: begin wait_phase_nxt_r16 <= next_wait_phase_16; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r16 > 4'd5) begin wait_phase_nxt_r16 <= 4'd0; end
				               else begin wait_phase_nxt_r16 <= next_wait_phase_16; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[34]) begin wait_phase_nxt_r16 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[7])) begin wait_phase_nxt_r16 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_45)
				S_IDLE:        if (accept_idle_w_b[8] || start_fl_g[24]) begin wait_phase_nxt_r17 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r17 == 4'd9) begin wait_phase_nxt_r17 <= 4'd0; end
				               else begin wait_phase_nxt_r17 <= next_wait_phase_17; end
				S_LOOKUP:      if (wp_lk_go_g[3]) begin wait_phase_nxt_r17 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r17 == 4'd0) begin wait_phase_nxt_r17 <= 4'd1; end
				                else begin wait_phase_nxt_r17 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[42]) begin wait_phase_nxt_r17 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[15]) begin wait_phase_nxt_r17 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r17)
							4'd3: begin wait_phase_nxt_r17 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[5]) begin wait_phase_nxt_r17 <= 4'd0; end
							      else begin wait_phase_nxt_r17 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r17 <= 4'd0; end
							default: begin wait_phase_nxt_r17 <= next_wait_phase_17; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r17 > 4'd5) begin wait_phase_nxt_r17 <= 4'd0; end
				               else begin wait_phase_nxt_r17 <= next_wait_phase_17; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[35]) begin wait_phase_nxt_r17 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[8])) begin wait_phase_nxt_r17 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_46)
				S_IDLE:        if (accept_idle_w_b[9] || start_fl_g[25]) begin wait_phase_nxt_r18 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r18 == 4'd9) begin wait_phase_nxt_r18 <= 4'd0; end
				               else begin wait_phase_nxt_r18 <= next_wait_phase_18; end
				S_LOOKUP:      if (wp_lk_go_g[4]) begin wait_phase_nxt_r18 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r18 == 4'd0) begin wait_phase_nxt_r18 <= 4'd1; end
				                else begin wait_phase_nxt_r18 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[43]) begin wait_phase_nxt_r18 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[16]) begin wait_phase_nxt_r18 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r18)
							4'd3: begin wait_phase_nxt_r18 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[6]) begin wait_phase_nxt_r18 <= 4'd0; end
							      else begin wait_phase_nxt_r18 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r18 <= 4'd0; end
							default: begin wait_phase_nxt_r18 <= next_wait_phase_18; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r18 > 4'd5) begin wait_phase_nxt_r18 <= 4'd0; end
				               else begin wait_phase_nxt_r18 <= next_wait_phase_18; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[36]) begin wait_phase_nxt_r18 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[9])) begin wait_phase_nxt_r18 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_47)
				S_IDLE:        if (accept_idle_w_b[10] || start_fl_g[26]) begin wait_phase_nxt_r19 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r19 == 4'd9) begin wait_phase_nxt_r19 <= 4'd0; end
				               else begin wait_phase_nxt_r19 <= next_wait_phase_19; end
				S_LOOKUP:      if (wp_lk_go_g[5]) begin wait_phase_nxt_r19 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r19 == 4'd0) begin wait_phase_nxt_r19 <= 4'd1; end
				                else begin wait_phase_nxt_r19 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[44]) begin wait_phase_nxt_r19 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[17]) begin wait_phase_nxt_r19 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r19)
							4'd3: begin wait_phase_nxt_r19 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[7]) begin wait_phase_nxt_r19 <= 4'd0; end
							      else begin wait_phase_nxt_r19 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r19 <= 4'd0; end
							default: begin wait_phase_nxt_r19 <= next_wait_phase_19; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r19 > 4'd5) begin wait_phase_nxt_r19 <= 4'd0; end
				               else begin wait_phase_nxt_r19 <= next_wait_phase_19; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[37]) begin wait_phase_nxt_r19 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[10])) begin wait_phase_nxt_r19 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_56)
				S_IDLE:        if (accept_idle_w_b[11] || start_fl_g[27]) begin wait_phase_nxt_r20 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r20 == 4'd9) begin wait_phase_nxt_r20 <= 4'd0; end
				               else begin wait_phase_nxt_r20 <= next_wait_phase_20; end
				S_LOOKUP:      if (wp_lk_go_g[4]) begin wait_phase_nxt_r20 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r20 == 4'd0) begin wait_phase_nxt_r20 <= 4'd1; end
				                else begin wait_phase_nxt_r20 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[45]) begin wait_phase_nxt_r20 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[18]) begin wait_phase_nxt_r20 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r20)
							4'd3: begin wait_phase_nxt_r20 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[8]) begin wait_phase_nxt_r20 <= 4'd0; end
							      else begin wait_phase_nxt_r20 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r20 <= 4'd0; end
							default: begin wait_phase_nxt_r20 <= next_wait_phase_20; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r20 > 4'd5) begin wait_phase_nxt_r20 <= 4'd0; end
				               else begin wait_phase_nxt_r20 <= next_wait_phase_20; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[38]) begin wait_phase_nxt_r20 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[11])) begin wait_phase_nxt_r20 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_57)
				S_READ_WAIT: if (wait_phase_nxt_r21 == 4'd9) begin wait_phase_nxt_r21 <= 4'd0; end
				             else begin wait_phase_nxt_r21 <= next_wait_phase_21; end
				default:     begin wait_phase_nxt_r21 <= 4'd0; end
			endcase
			case (wp_st_b_58)
				S_IDLE:        if (accept_idle_w_b[12] || start_fl_g[28]) begin wait_phase_nxt_r22 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r22 == 4'd9) begin wait_phase_nxt_r22 <= 4'd0; end
				               else begin wait_phase_nxt_r22 <= next_wait_phase_22; end
				S_LOOKUP:      if (wp_lk_go_g[6]) begin wait_phase_nxt_r22 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r22 == 4'd0) begin wait_phase_nxt_r22 <= 4'd1; end
				                else begin wait_phase_nxt_r22 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[46]) begin wait_phase_nxt_r22 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[19]) begin wait_phase_nxt_r22 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r22)
							4'd3: begin wait_phase_nxt_r22 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[9]) begin wait_phase_nxt_r22 <= 4'd0; end
							      else begin wait_phase_nxt_r22 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r22 <= 4'd0; end
							default: begin wait_phase_nxt_r22 <= next_wait_phase_22; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r22 > 4'd5) begin wait_phase_nxt_r22 <= 4'd0; end
				               else begin wait_phase_nxt_r22 <= next_wait_phase_22; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[39]) begin wait_phase_nxt_r22 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[12])) begin wait_phase_nxt_r22 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_59)
				S_IDLE:        if (accept_idle_w_b[13] || start_fl_g[29]) begin wait_phase_nxt_r23 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r23 == 4'd9) begin wait_phase_nxt_r23 <= 4'd0; end
				               else begin wait_phase_nxt_r23 <= next_wait_phase_23; end
				S_LOOKUP:      if (wp_lk_go_g[7]) begin wait_phase_nxt_r23 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r23 == 4'd0) begin wait_phase_nxt_r23 <= 4'd1; end
				                else begin wait_phase_nxt_r23 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[47]) begin wait_phase_nxt_r23 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[20]) begin wait_phase_nxt_r23 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r23)
							4'd3: begin wait_phase_nxt_r23 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[10]) begin wait_phase_nxt_r23 <= 4'd0; end
							      else begin wait_phase_nxt_r23 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r23 <= 4'd0; end
							default: begin wait_phase_nxt_r23 <= next_wait_phase_23; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r23 > 4'd5) begin wait_phase_nxt_r23 <= 4'd0; end
				               else begin wait_phase_nxt_r23 <= next_wait_phase_23; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[40]) begin wait_phase_nxt_r23 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[13])) begin wait_phase_nxt_r23 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_60)
				S_READ_WAIT: if (wait_phase_nxt_r24 == 4'd9) begin wait_phase_nxt_r24 <= 4'd0; end
				             else begin wait_phase_nxt_r24 <= next_wait_phase_24; end
				default:     begin wait_phase_nxt_r24 <= 4'd0; end
			endcase
			case (wp_st_b_61)
				S_IDLE:        if (accept_idle_w_b[14] || start_fl_g[30]) begin wait_phase_nxt_r25 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r25 == 4'd9) begin wait_phase_nxt_r25 <= 4'd0; end
				               else begin wait_phase_nxt_r25 <= next_wait_phase_25; end
				S_LOOKUP:      if (wp_lk_go_g[9]) begin wait_phase_nxt_r25 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r25 == 4'd0) begin wait_phase_nxt_r25 <= 4'd1; end
				                else begin wait_phase_nxt_r25 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[0]) begin wait_phase_nxt_r25 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[21]) begin wait_phase_nxt_r25 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r25)
							4'd3: begin wait_phase_nxt_r25 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[11]) begin wait_phase_nxt_r25 <= 4'd0; end
							      else begin wait_phase_nxt_r25 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r25 <= 4'd0; end
							default: begin wait_phase_nxt_r25 <= next_wait_phase_25; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r25 > 4'd5) begin wait_phase_nxt_r25 <= 4'd0; end
				               else begin wait_phase_nxt_r25 <= next_wait_phase_25; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[41]) begin wait_phase_nxt_r25 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[14])) begin wait_phase_nxt_r25 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_62)
				S_FLUSH_RWAIT: if (wait_phase_nxt_r26 > 4'd5) begin wait_phase_nxt_r26 <= 4'd0; end
				               else begin wait_phase_nxt_r26 <= next_wait_phase_26; end
				default:       begin wait_phase_nxt_r26 <= 4'd0; end
			endcase
			case (wp_st_b_63)
				S_READ_WAIT: if (wait_phase_nxt_r27 == 4'd9) begin wait_phase_nxt_r27 <= 4'd0; end
				             else begin wait_phase_nxt_r27 <= next_wait_phase_27; end
				default:     begin wait_phase_nxt_r27 <= 4'd0; end
			endcase
			case (wp_st_b_64)
				S_IDLE:        if (accept_idle_w_b[15] || start_fl_g[31]) begin wait_phase_nxt_r28 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r28 == 4'd9) begin wait_phase_nxt_r28 <= 4'd0; end
				               else begin wait_phase_nxt_r28 <= next_wait_phase_28; end
				S_LOOKUP:      if (wp_lk_go_g[3]) begin wait_phase_nxt_r28 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r28 == 4'd0) begin wait_phase_nxt_r28 <= 4'd1; end
				                else begin wait_phase_nxt_r28 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[1]) begin wait_phase_nxt_r28 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[22]) begin wait_phase_nxt_r28 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r28)
							4'd3: begin wait_phase_nxt_r28 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[12]) begin wait_phase_nxt_r28 <= 4'd0; end
							      else begin wait_phase_nxt_r28 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r28 <= 4'd0; end
							default: begin wait_phase_nxt_r28 <= next_wait_phase_28; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r28 > 4'd5) begin wait_phase_nxt_r28 <= 4'd0; end
				               else begin wait_phase_nxt_r28 <= next_wait_phase_28; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[42]) begin wait_phase_nxt_r28 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[15])) begin wait_phase_nxt_r28 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_65)
				S_IDLE:        if (accept_idle_w_b[16] || start_fl_g[32]) begin wait_phase_nxt_r29 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r29 == 4'd9) begin wait_phase_nxt_r29 <= 4'd0; end
				               else begin wait_phase_nxt_r29 <= next_wait_phase_29; end
				S_LOOKUP:      if (wp_lk_go_g[4]) begin wait_phase_nxt_r29 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r29 == 4'd0) begin wait_phase_nxt_r29 <= 4'd1; end
				                else begin wait_phase_nxt_r29 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[2]) begin wait_phase_nxt_r29 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[23]) begin wait_phase_nxt_r29 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r29)
							4'd3: begin wait_phase_nxt_r29 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[13]) begin wait_phase_nxt_r29 <= 4'd0; end
							      else begin wait_phase_nxt_r29 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r29 <= 4'd0; end
							default: begin wait_phase_nxt_r29 <= next_wait_phase_29; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r29 > 4'd5) begin wait_phase_nxt_r29 <= 4'd0; end
				               else begin wait_phase_nxt_r29 <= next_wait_phase_29; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[43]) begin wait_phase_nxt_r29 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[0])) begin wait_phase_nxt_r29 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_66)
				S_READ_WAIT: if (wait_phase_nxt_r30 == 4'd9) begin wait_phase_nxt_r30 <= 4'd0; end
				             else begin wait_phase_nxt_r30 <= next_wait_phase_30; end
				default:     begin wait_phase_nxt_r30 <= 4'd0; end
			endcase
			case (wp_st_b_67)
				S_IDLE:        if (accept_idle_w_b[17] || start_fl_g[33]) begin wait_phase_nxt_r31 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r31 == 4'd9) begin wait_phase_nxt_r31 <= 4'd0; end
				               else begin wait_phase_nxt_r31 <= next_wait_phase_31; end
				S_LOOKUP:      if (wp_lk_go_g[6]) begin wait_phase_nxt_r31 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r31 == 4'd0) begin wait_phase_nxt_r31 <= 4'd1; end
				                else begin wait_phase_nxt_r31 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[3]) begin wait_phase_nxt_r31 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[24]) begin wait_phase_nxt_r31 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r31)
							4'd3: begin wait_phase_nxt_r31 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[14]) begin wait_phase_nxt_r31 <= 4'd0; end
							      else begin wait_phase_nxt_r31 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r31 <= 4'd0; end
							default: begin wait_phase_nxt_r31 <= next_wait_phase_31; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r31 > 4'd5) begin wait_phase_nxt_r31 <= 4'd0; end
				               else begin wait_phase_nxt_r31 <= next_wait_phase_31; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[44]) begin wait_phase_nxt_r31 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[1])) begin wait_phase_nxt_r31 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_68)
				S_IDLE:        if (accept_idle_w_b[18] || start_fl_g[34]) begin wait_phase_nxt_r32 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r32 == 4'd9) begin wait_phase_nxt_r32 <= 4'd0; end
				               else begin wait_phase_nxt_r32 <= next_wait_phase_32; end
				S_LOOKUP:      if (wp_lk_go_g[11]) begin wait_phase_nxt_r32 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r32 == 4'd0) begin wait_phase_nxt_r32 <= 4'd1; end
				                else begin wait_phase_nxt_r32 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[4]) begin wait_phase_nxt_r32 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[25]) begin wait_phase_nxt_r32 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r32)
							4'd3: begin wait_phase_nxt_r32 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[15]) begin wait_phase_nxt_r32 <= 4'd0; end
							      else begin wait_phase_nxt_r32 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r32 <= 4'd0; end
							default: begin wait_phase_nxt_r32 <= next_wait_phase_32; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r32 > 4'd5) begin wait_phase_nxt_r32 <= 4'd0; end
				               else begin wait_phase_nxt_r32 <= next_wait_phase_32; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[45]) begin wait_phase_nxt_r32 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[2])) begin wait_phase_nxt_r32 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_69)
				S_READ_WAIT: if (wait_phase_nxt_r33 == 4'd9) begin wait_phase_nxt_r33 <= 4'd0; end
				             else begin wait_phase_nxt_r33 <= next_wait_phase_33; end
				default:     begin wait_phase_nxt_r33 <= 4'd0; end
			endcase
			case (wp_st_b_70)
				S_IDLE:        if (accept_idle_w_b[19] || start_fl_g[35]) begin wait_phase_nxt_r34 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r34 == 4'd9) begin wait_phase_nxt_r34 <= 4'd0; end
				               else begin wait_phase_nxt_r34 <= next_wait_phase_34; end
				S_LOOKUP:      if (wp_lk_go_g[13]) begin wait_phase_nxt_r34 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r34 == 4'd0) begin wait_phase_nxt_r34 <= 4'd1; end
				                else begin wait_phase_nxt_r34 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[5]) begin wait_phase_nxt_r34 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[26]) begin wait_phase_nxt_r34 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r34)
							4'd3: begin wait_phase_nxt_r34 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[16]) begin wait_phase_nxt_r34 <= 4'd0; end
							      else begin wait_phase_nxt_r34 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r34 <= 4'd0; end
							default: begin wait_phase_nxt_r34 <= next_wait_phase_34; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r34 > 4'd5) begin wait_phase_nxt_r34 <= 4'd0; end
				               else begin wait_phase_nxt_r34 <= next_wait_phase_34; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[46]) begin wait_phase_nxt_r34 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[3])) begin wait_phase_nxt_r34 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_71)
				S_IDLE:        if (accept_idle_w_b[20] || start_fl_g[36]) begin wait_phase_nxt_r35 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r35 == 4'd9) begin wait_phase_nxt_r35 <= 4'd0; end
				               else begin wait_phase_nxt_r35 <= next_wait_phase_35; end
				S_LOOKUP:      if (wp_lk_go_g[14]) begin wait_phase_nxt_r35 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r35 == 4'd0) begin wait_phase_nxt_r35 <= 4'd1; end
				                else begin wait_phase_nxt_r35 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[6]) begin wait_phase_nxt_r35 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[24]) begin wait_phase_nxt_r35 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r35)
							4'd3: begin wait_phase_nxt_r35 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[17]) begin wait_phase_nxt_r35 <= 4'd0; end
							      else begin wait_phase_nxt_r35 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r35 <= 4'd0; end
							default: begin wait_phase_nxt_r35 <= next_wait_phase_35; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r35 > 4'd5) begin wait_phase_nxt_r35 <= 4'd0; end
				               else begin wait_phase_nxt_r35 <= next_wait_phase_35; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[47]) begin wait_phase_nxt_r35 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[15])) begin wait_phase_nxt_r35 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_72)
				S_IDLE:        if (accept_idle_w_b[20] || start_fl_g[15]) begin wait_phase_ak <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_ak == 4'd9) begin wait_phase_ak <= 4'd0; end
				               else begin wait_phase_ak <= next_wait_phase_36; end
				S_LOOKUP:      if (wp_lk_go_g[0]) begin wait_phase_ak <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_ak == 4'd0) begin wait_phase_ak <= 4'd1; end
				                else begin wait_phase_ak <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[7]) begin wait_phase_ak <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[1]) begin wait_phase_ak <= 4'd0;
					end else begin
						case (wait_phase_ak)
							4'd3: begin wait_phase_ak <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[18]) begin wait_phase_ak <= 4'd0; end
							      else begin wait_phase_ak <= 4'd8; end
							4'd8: begin wait_phase_ak <= 4'd0; end
							default: begin wait_phase_ak <= next_wait_phase_36; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_ak > 4'd5) begin wait_phase_ak <= 4'd0; end
				               else begin wait_phase_ak <= next_wait_phase_36; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[48]) begin wait_phase_ak <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[1])) begin wait_phase_ak <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_73)
				S_IDLE:        if (accept_idle_w_b[21] || start_fl_g[16]) begin wait_phase_al <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_al == 4'd9) begin wait_phase_al <= 4'd0; end
				               else begin wait_phase_al <= next_wait_phase_36; end
				S_LOOKUP:      if (wp_lk_go_g[1]) begin wait_phase_al <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_al == 4'd0) begin wait_phase_al <= 4'd1; end
				                else begin wait_phase_al <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[8]) begin wait_phase_al <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[2]) begin wait_phase_al <= 4'd0;
					end else begin
						case (wait_phase_al)
							4'd3: begin wait_phase_al <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[19]) begin wait_phase_al <= 4'd0; end
							      else begin wait_phase_al <= 4'd8; end
							4'd8: begin wait_phase_al <= 4'd0; end
							default: begin wait_phase_al <= next_wait_phase_36; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_al > 4'd5) begin wait_phase_al <= 4'd0; end
				               else begin wait_phase_al <= next_wait_phase_36; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[49]) begin wait_phase_al <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[2])) begin wait_phase_al <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_74)
				S_IDLE:        if (accept_idle_w_b[22] || start_fl_g[17]) begin wait_phase_am <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_am == 4'd9) begin wait_phase_am <= 4'd0; end
				               else begin wait_phase_am <= next_wait_phase_37; end
				S_LOOKUP:      if (wp_lk_go_g[2]) begin wait_phase_am <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_am == 4'd0) begin wait_phase_am <= 4'd1; end
				                else begin wait_phase_am <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[9]) begin wait_phase_am <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[3]) begin wait_phase_am <= 4'd0;
					end else begin
						case (wait_phase_am)
							4'd3: begin wait_phase_am <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[20]) begin wait_phase_am <= 4'd0; end
							      else begin wait_phase_am <= 4'd8; end
							4'd8: begin wait_phase_am <= 4'd0; end
							default: begin wait_phase_am <= next_wait_phase_37; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_am > 4'd5) begin wait_phase_am <= 4'd0; end
				               else begin wait_phase_am <= next_wait_phase_37; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[50]) begin wait_phase_am <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[3])) begin wait_phase_am <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_75)
				S_IDLE:        if (accept_idle_w_b[23] || start_fl_g[18]) begin wait_phase_an <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_an == 4'd9) begin wait_phase_an <= 4'd0; end
				               else begin wait_phase_an <= next_wait_phase_37; end
				S_LOOKUP:      if (wp_lk_go_g[3]) begin wait_phase_an <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_an == 4'd0) begin wait_phase_an <= 4'd1; end
				                else begin wait_phase_an <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[10]) begin wait_phase_an <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[4]) begin wait_phase_an <= 4'd0;
					end else begin
						case (wait_phase_an)
							4'd3: begin wait_phase_an <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[21]) begin wait_phase_an <= 4'd0; end
							      else begin wait_phase_an <= 4'd8; end
							4'd8: begin wait_phase_an <= 4'd0; end
							default: begin wait_phase_an <= next_wait_phase_37; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_an > 4'd5) begin wait_phase_an <= 4'd0; end
				               else begin wait_phase_an <= next_wait_phase_37; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[51]) begin wait_phase_an <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[4])) begin wait_phase_an <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_76)
				S_IDLE:        if (accept_idle_w_b[24] || start_fl_g[19]) begin wait_phase_ao <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_ao == 4'd9) begin wait_phase_ao <= 4'd0; end
				               else begin wait_phase_ao <= next_wait_phase_38; end
				S_LOOKUP:      if (wp_lk_go_g[4]) begin wait_phase_ao <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_ao == 4'd0) begin wait_phase_ao <= 4'd1; end
				                else begin wait_phase_ao <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[11]) begin wait_phase_ao <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[5]) begin wait_phase_ao <= 4'd0;
					end else begin
						case (wait_phase_ao)
							4'd3: begin wait_phase_ao <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[22]) begin wait_phase_ao <= 4'd0; end
							      else begin wait_phase_ao <= 4'd8; end
							4'd8: begin wait_phase_ao <= 4'd0; end
							default: begin wait_phase_ao <= next_wait_phase_38; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_ao > 4'd5) begin wait_phase_ao <= 4'd0; end
				               else begin wait_phase_ao <= next_wait_phase_38; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[52]) begin wait_phase_ao <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[5])) begin wait_phase_ao <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_77)
				S_IDLE:        if (accept_idle_w_b[25] || start_fl_g[20]) begin wait_phase_ap <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_ap == 4'd9) begin wait_phase_ap <= 4'd0; end
				               else begin wait_phase_ap <= next_wait_phase_38; end
				S_LOOKUP:      if (wp_lk_go_g[5]) begin wait_phase_ap <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_ap == 4'd0) begin wait_phase_ap <= 4'd1; end
				                else begin wait_phase_ap <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[12]) begin wait_phase_ap <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[6]) begin wait_phase_ap <= 4'd0;
					end else begin
						case (wait_phase_ap)
							4'd3: begin wait_phase_ap <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[23]) begin wait_phase_ap <= 4'd0; end
							      else begin wait_phase_ap <= 4'd8; end
							4'd8: begin wait_phase_ap <= 4'd0; end
							default: begin wait_phase_ap <= next_wait_phase_38; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_ap > 4'd5) begin wait_phase_ap <= 4'd0; end
				               else begin wait_phase_ap <= next_wait_phase_38; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[53]) begin wait_phase_ap <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[6])) begin wait_phase_ap <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_81)
				S_IDLE:        if (accept_idle_w_b[22] || start_fl_g[22]) begin wait_phase_aq <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_aq == 4'd9) begin wait_phase_aq <= 4'd0; end
				               else begin wait_phase_aq <= next_wait_phase_36; end
				S_LOOKUP:      if (wp_lk_go_g[10]) begin wait_phase_aq <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_aq == 4'd0) begin wait_phase_aq <= 4'd1; end
				                else begin wait_phase_aq <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[13]) begin wait_phase_aq <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[20]) begin wait_phase_aq <= 4'd0;
					end else begin
						case (wait_phase_aq)
							4'd3: begin wait_phase_aq <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[18]) begin wait_phase_aq <= 4'd0; end
							      else begin wait_phase_aq <= 4'd8; end
							4'd8: begin wait_phase_aq <= 4'd0; end
							default: begin wait_phase_aq <= next_wait_phase_36; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_aq > 4'd5) begin wait_phase_aq <= 4'd0; end
				               else begin wait_phase_aq <= next_wait_phase_36; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[54]) begin wait_phase_aq <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[14])) begin wait_phase_aq <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_82)
				S_IDLE:        if (accept_idle_w_b[23] || start_fl_g[23]) begin wait_phase_ar <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_ar == 4'd9) begin wait_phase_ar <= 4'd0; end
				               else begin wait_phase_ar <= next_wait_phase_37; end
				S_LOOKUP:      if (wp_lk_go_g[11]) begin wait_phase_ar <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_ar == 4'd0) begin wait_phase_ar <= 4'd1; end
				                else begin wait_phase_ar <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[14]) begin wait_phase_ar <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[22]) begin wait_phase_ar <= 4'd0;
					end else begin
						case (wait_phase_ar)
							4'd3: begin wait_phase_ar <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[1]) begin wait_phase_ar <= 4'd0; end
							      else begin wait_phase_ar <= 4'd8; end
							4'd8: begin wait_phase_ar <= 4'd0; end
							default: begin wait_phase_ar <= next_wait_phase_37; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_ar > 4'd5) begin wait_phase_ar <= 4'd0; end
				               else begin wait_phase_ar <= next_wait_phase_37; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[55]) begin wait_phase_ar <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[3])) begin wait_phase_ar <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_87)
				S_IDLE:        if (accept_idle_w_b[24] || start_fl_g[24]) begin wait_phase_as <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_as == 4'd9) begin wait_phase_as <= 4'd0; end
				               else begin wait_phase_as <= next_wait_phase_38; end
				S_LOOKUP:      if (wp_lk_go_g[12]) begin wait_phase_as <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_as == 4'd0) begin wait_phase_as <= 4'd1; end
				                else begin wait_phase_as <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[15]) begin wait_phase_as <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[25]) begin wait_phase_as <= 4'd0;
					end else begin
						case (wait_phase_as)
							4'd3: begin wait_phase_as <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[2]) begin wait_phase_as <= 4'd0; end
							      else begin wait_phase_as <= 4'd8; end
							4'd8: begin wait_phase_as <= 4'd0; end
							default: begin wait_phase_as <= next_wait_phase_38; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_as > 4'd5) begin wait_phase_as <= 4'd0; end
				               else begin wait_phase_as <= next_wait_phase_38; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[56]) begin wait_phase_as <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[10])) begin wait_phase_as <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_88)
				S_IDLE:        if (accept_idle_w_b[25] || start_fl_g[25]) begin wait_phase_at <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_at == 4'd9) begin wait_phase_at <= 4'd0; end
				               else begin wait_phase_at <= next_wait_phase_38; end
				S_LOOKUP:      if (wp_lk_go_g[13]) begin wait_phase_at <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_at == 4'd0) begin wait_phase_at <= 4'd1; end
				                else begin wait_phase_at <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[16]) begin wait_phase_at <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[27]) begin wait_phase_at <= 4'd0;
					end else begin
						case (wait_phase_at)
							4'd3: begin wait_phase_at <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[3]) begin wait_phase_at <= 4'd0; end
							      else begin wait_phase_at <= 4'd8; end
							4'd8: begin wait_phase_at <= 4'd0; end
							default: begin wait_phase_at <= next_wait_phase_38; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_at > 4'd5) begin wait_phase_at <= 4'd0; end
				               else begin wait_phase_at <= next_wait_phase_38; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[57]) begin wait_phase_at <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[11])) begin wait_phase_at <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_89)
				S_IDLE:        if (accept_idle_w_b[18] || start_fl_g[40]) begin wait_phase_au <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_au == 4'd9) begin wait_phase_au <= 4'd0; end
				               else begin wait_phase_au <= next_wait_phase_20; end
				S_LOOKUP:      if (wp_lk_go_g[8]) begin wait_phase_au <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_au == 4'd0) begin wait_phase_au <= 4'd1; end
				                else begin wait_phase_au <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[17]) begin wait_phase_au <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[20]) begin wait_phase_au <= 4'd0;
					end else begin
						case (wait_phase_au)
							4'd3: begin wait_phase_au <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[4]) begin wait_phase_au <= 4'd0; end
							      else begin wait_phase_au <= 4'd8; end
							4'd8: begin wait_phase_au <= 4'd0; end
							default: begin wait_phase_au <= next_wait_phase_20; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_au > 4'd5) begin wait_phase_au <= 4'd0; end
				               else begin wait_phase_au <= next_wait_phase_20; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[58]) begin wait_phase_au <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[8])) begin wait_phase_au <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_90)
				S_IDLE:        if (accept_idle_w_b[19] || start_fl_g[41]) begin wait_phase_av <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_av == 4'd9) begin wait_phase_av <= 4'd0; end
				               else begin wait_phase_av <= next_wait_phase_22; end
				S_LOOKUP:      if (wp_lk_go_g[9]) begin wait_phase_av <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_av == 4'd0) begin wait_phase_av <= 4'd1; end
				                else begin wait_phase_av <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[18]) begin wait_phase_av <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[21]) begin wait_phase_av <= 4'd0;
					end else begin
						case (wait_phase_av)
							4'd3: begin wait_phase_av <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[5]) begin wait_phase_av <= 4'd0; end
							      else begin wait_phase_av <= 4'd8; end
							4'd8: begin wait_phase_av <= 4'd0; end
							default: begin wait_phase_av <= next_wait_phase_22; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_av > 4'd5) begin wait_phase_av <= 4'd0; end
				               else begin wait_phase_av <= next_wait_phase_22; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[59]) begin wait_phase_av <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[9])) begin wait_phase_av <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_91)
				S_IDLE:        if (accept_idle_w_b[20] || start_fl_g[42]) begin wait_phase_aw <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_aw == 4'd9) begin wait_phase_aw <= 4'd0; end
				               else begin wait_phase_aw <= next_wait_phase_23; end
				S_LOOKUP:      if (wp_lk_go_g[10]) begin wait_phase_aw <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_aw == 4'd0) begin wait_phase_aw <= 4'd1; end
				                else begin wait_phase_aw <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[19]) begin wait_phase_aw <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[22]) begin wait_phase_aw <= 4'd0;
					end else begin
						case (wait_phase_aw)
							4'd3: begin wait_phase_aw <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[6]) begin wait_phase_aw <= 4'd0; end
							      else begin wait_phase_aw <= 4'd8; end
							4'd8: begin wait_phase_aw <= 4'd0; end
							default: begin wait_phase_aw <= next_wait_phase_23; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_aw > 4'd5) begin wait_phase_aw <= 4'd0; end
				               else begin wait_phase_aw <= next_wait_phase_23; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[60]) begin wait_phase_aw <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[10])) begin wait_phase_aw <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_92)
				S_IDLE:        if (accept_idle_w_b[21] || start_fl_g[43]) begin wait_phase_ax <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_ax == 4'd9) begin wait_phase_ax <= 4'd0; end
				               else begin wait_phase_ax <= next_wait_phase_25; end
				S_LOOKUP:      if (wp_lk_go_g[11]) begin wait_phase_ax <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_ax == 4'd0) begin wait_phase_ax <= 4'd1; end
				                else begin wait_phase_ax <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[20]) begin wait_phase_ax <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[23]) begin wait_phase_ax <= 4'd0;
					end else begin
						case (wait_phase_ax)
							4'd3: begin wait_phase_ax <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[7]) begin wait_phase_ax <= 4'd0; end
							      else begin wait_phase_ax <= 4'd8; end
							4'd8: begin wait_phase_ax <= 4'd0; end
							default: begin wait_phase_ax <= next_wait_phase_25; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_ax > 4'd5) begin wait_phase_ax <= 4'd0; end
				               else begin wait_phase_ax <= next_wait_phase_25; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[61]) begin wait_phase_ax <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[11])) begin wait_phase_ax <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_93)
				S_IDLE:        if (accept_idle_w_b[22] || start_fl_g[44]) begin wait_phase_ay <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_ay == 4'd9) begin wait_phase_ay <= 4'd0; end
				               else begin wait_phase_ay <= next_wait_phase_28; end
				S_LOOKUP:      if (wp_lk_go_g[12]) begin wait_phase_ay <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_ay == 4'd0) begin wait_phase_ay <= 4'd1; end
				                else begin wait_phase_ay <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[21]) begin wait_phase_ay <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[24]) begin wait_phase_ay <= 4'd0;
					end else begin
						case (wait_phase_ay)
							4'd3: begin wait_phase_ay <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[8]) begin wait_phase_ay <= 4'd0; end
							      else begin wait_phase_ay <= 4'd8; end
							4'd8: begin wait_phase_ay <= 4'd0; end
							default: begin wait_phase_ay <= next_wait_phase_28; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_ay > 4'd5) begin wait_phase_ay <= 4'd0; end
				               else begin wait_phase_ay <= next_wait_phase_28; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[62]) begin wait_phase_ay <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[12])) begin wait_phase_ay <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_94)
				S_IDLE:        if (accept_idle_w_b[23] || start_fl_g[45]) begin wait_phase_az <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_az == 4'd9) begin wait_phase_az <= 4'd0; end
				               else begin wait_phase_az <= next_wait_phase_29; end
				S_LOOKUP:      if (wp_lk_go_g[13]) begin wait_phase_az <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_az == 4'd0) begin wait_phase_az <= 4'd1; end
				                else begin wait_phase_az <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[22]) begin wait_phase_az <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[25]) begin wait_phase_az <= 4'd0;
					end else begin
						case (wait_phase_az)
							4'd3: begin wait_phase_az <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[9]) begin wait_phase_az <= 4'd0; end
							      else begin wait_phase_az <= 4'd8; end
							4'd8: begin wait_phase_az <= 4'd0; end
							default: begin wait_phase_az <= next_wait_phase_29; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_az > 4'd5) begin wait_phase_az <= 4'd0; end
				               else begin wait_phase_az <= next_wait_phase_29; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[63]) begin wait_phase_az <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[13])) begin wait_phase_az <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_78)
				S_IDLE:        if (accept_idle_w_b[26] || start_fl_g[21]) begin wait_phase_nxt_r36 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r36 == 4'd9) begin wait_phase_nxt_r36 <= 4'd0; end
				               else begin wait_phase_nxt_r36 <= next_wait_phase_36; end
				S_LOOKUP:      if (wp_lk_go_g[6]) begin wait_phase_nxt_r36 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r36 == 4'd0) begin wait_phase_nxt_r36 <= 4'd1; end
				                else begin wait_phase_nxt_r36 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[23]) begin wait_phase_nxt_r36 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[7]) begin wait_phase_nxt_r36 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r36)
							4'd3: begin wait_phase_nxt_r36 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[10]) begin wait_phase_nxt_r36 <= 4'd0; end
							      else begin wait_phase_nxt_r36 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r36 <= 4'd0; end
							default: begin wait_phase_nxt_r36 <= next_wait_phase_36; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r36 > 4'd5) begin wait_phase_nxt_r36 <= 4'd0; end
				               else begin wait_phase_nxt_r36 <= next_wait_phase_36; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[0]) begin wait_phase_nxt_r36 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[7])) begin wait_phase_nxt_r36 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_79)
				S_IDLE:        if (accept_idle_w_b[27] || start_fl_g[22]) begin wait_phase_nxt_r37 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r37 == 4'd9) begin wait_phase_nxt_r37 <= 4'd0; end
				               else begin wait_phase_nxt_r37 <= next_wait_phase_37; end
				S_LOOKUP:      if (wp_lk_go_g[7]) begin wait_phase_nxt_r37 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r37 == 4'd0) begin wait_phase_nxt_r37 <= 4'd1; end
				                else begin wait_phase_nxt_r37 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[24]) begin wait_phase_nxt_r37 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[8]) begin wait_phase_nxt_r37 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r37)
							4'd3: begin wait_phase_nxt_r37 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[11]) begin wait_phase_nxt_r37 <= 4'd0; end
							      else begin wait_phase_nxt_r37 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r37 <= 4'd0; end
							default: begin wait_phase_nxt_r37 <= next_wait_phase_37; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r37 > 4'd5) begin wait_phase_nxt_r37 <= 4'd0; end
				               else begin wait_phase_nxt_r37 <= next_wait_phase_37; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[1]) begin wait_phase_nxt_r37 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[8])) begin wait_phase_nxt_r37 <= 4'd0; end
				default: begin end
			endcase
			case (wp_st_b_80)
				S_IDLE:        if (accept_idle_w_b[20] || start_fl_g[23]) begin wait_phase_nxt_r38 <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_nxt_r38 == 4'd9) begin wait_phase_nxt_r38 <= 4'd0; end
				               else begin wait_phase_nxt_r38 <= next_wait_phase_38; end
				S_LOOKUP:      if (wp_lk_go_g[9]) begin wait_phase_nxt_r38 <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_nxt_r38 == 4'd0) begin wait_phase_nxt_r38 <= 4'd1; end
				                else begin wait_phase_nxt_r38 <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[25]) begin wait_phase_nxt_r38 <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w_b[9]) begin wait_phase_nxt_r38 <= 4'd0;
					end else begin
						case (wait_phase_nxt_r38)
							4'd3: begin wait_phase_nxt_r38 <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[12]) begin wait_phase_nxt_r38 <= 4'd0; end
							      else begin wait_phase_nxt_r38 <= 4'd8; end
							4'd8: begin wait_phase_nxt_r38 <= 4'd0; end
							default: begin wait_phase_nxt_r38 <= next_wait_phase_38; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_nxt_r38 > 4'd5) begin wait_phase_nxt_r38 <= 4'd0; end
				               else begin wait_phase_nxt_r38 <= next_wait_phase_38; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[2]) begin wait_phase_nxt_r38 <= 4'd0; end
				S_FLUSH_READ:  if (!(fl_evict_go_g[9])) begin wait_phase_nxt_r38 <= 4'd0; end
				default: begin end
			endcase
		end
	end

	always @(posedge clk or posedge l2_rst_high) begin : p_main_data
		if (l2_rst_high) begin
			s_rsp_valid <= 1'b0;
			s_rsp_write <= 1'b0;
			s_rsp_error <= 1'b0;
			m_req_valid <= 1'b0;
			set_has_dirty_r <= 1'b0;
			first_dirty_way_r <= {WAY_W{1'b0}};
			flush_set <= {SET_W{1'b0}};
			hit_r <= 1'b0;
			hit_way_r  <= {WAY_W{1'b0}};
			hit_way_rb <= {WAY_W{1'b0}};
			hit_way_rc <= {WAY_W{1'b0}};
			hit_way_rd <= {WAY_W{1'b0}};
			hit_way_re <= {WAY_W{1'b0}};
			victim_way_r <= {WAY_W{1'b0}};
			active_victim_way   <= {WAY_W{1'b0}};
			active_victim_way_b <= {WAY_W{1'b0}};
			active_victim_way_c <= {WAY_W{1'b0}};
			active_victim_way_d <= {WAY_W{1'b0}};
			flush_in_range_r  <= 1'b0;
			flush_in_range_rb <= 1'b0;
			flush_in_range_rc <= 1'b0;
			flush_in_range_rd <= 1'b0;
			flush_in_range_re <= 1'b0;
			base_lt_r <= 3'd0;
			base_eq_r <= 3'd0;
			lim_lt_r <= 3'd0;
			lim_eq_r <= 3'd0;
			pending_rsp_write <= 1'b0;
			pending_rsp_error <= 1'b0;
			vway_tq_m <= 2'd0;
			frw_p0_c  <= 4'd0;
			frw_p4_c  <= 4'd0;
			frw_p5_c  <= 1'b0;
			frw_p6_c  <= 1'b0;
			st_frw_p3_c <= 8'd0;
		end else begin
			s_rsp_valid <= 1'b0;
			frw_p0_c  <= 4'd0;
			frw_p4_c  <= 4'd0;
			frw_p5_c  <= 1'b0;
			frw_p6_c  <= 1'b0;
			st_frw_p3_c <= 8'd0;

			if (fs_p6_c_b) begin
				set_has_dirty_r   <= set_has_dirty;
				first_dirty_way_r <= first_dirty_way;
			end
			if (state_is_fl_a2 && !accept_fla_w && wait_phase_e == 4'd7 && set_has_dirty_ctl[13])
				active_victim_way   <= first_dirty_way_r;
			if (state_is_fl_a && !accept_fla_w && wait_phase_e == 4'd7 && set_has_dirty_ctl[14])
				active_victim_way_b <= first_dirty_way_r;
			if (state_is_fl_a3 && !accept_fla_w && wait_phase_e == 4'd7 && set_has_dirty_ctl[15]) begin
				active_victim_way_c <= first_dirty_way_r;
				active_victim_way_d <= first_dirty_way_r;
			end
			if (state_is_fl_a3 && !accept_fla_w && wait_phase_e == 4'd7 && set_has_dirty_ctl[16]) begin
				frw_p0_c            <= 4'hF;
			end
			if (state_is_fl_b && !accept_flb1_w && wait_phase_e == 4'd8 && !fl_is_max_m)
				flush_set <= next_flush_set;

			if (state_frw_q[0]) begin
				case (wait_phase_e)
					4'd1: st_frw_p3_c <= 8'hFF;
					4'd2: frw_p4_c    <= 4'hF;
					4'd4: frw_p5_c    <= 1'b1;
					default: begin end
				endcase
			end
			if (state_frw_q[1] && wait_phase_e == 4'd5) begin
				base_lt_r  <= base_lt_w;
				base_eq_r  <= base_eq_w;
				lim_lt_r   <= lim_lt_w;
				lim_eq_r   <= lim_eq_w;
				frw_p6_c   <= 1'b1;
			end
			if (state_frw_q[2] && wait_phase_e > 4'd5) begin
				flush_in_range_r  <= in_range_comb;
				flush_in_range_rb <= in_range_comb;
				flush_in_range_rc <= in_range_comb;
				flush_in_range_rd <= in_range_comb;
				flush_in_range_re <= in_range_comb;
			end

			case (wp_st_b_85)
				S_IDLE: flush_set <= {SET_W{1'b0}};
				S_READ_WAIT: begin
					if (wait_phase_ak == 4'd4)
						vway_tq_m <= vic_way_w2;
					else if (wait_phase_al == 4'd6) begin
						hit_r      <= hit;
						hit_way_r  <= hit_way_idx;
						hit_way_rb <= hit_way_idx;
						hit_way_rc <= hit_way_idx;
					end
				end
				S_LOOKUP: begin
					if (!req_nc_m[10] && hit_r_m[10] && !req_write_m[10]) begin
						s_rsp_valid <= 1'b1;
						s_rsp_write <= 1'b0;
						s_rsp_error <= 1'b0;
					end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_v != 4'd0) begin
						s_rsp_valid <= 1'b1;
						s_rsp_write <= pending_rsp_write;
						s_rsp_error <= pending_rsp_error;
					end
				end
				S_BYPASS_WAIT: if (m_rsp_valid_qb && (m_rsp_write_qb == req_write)) begin
					s_rsp_valid <= 1'b1;
					s_rsp_write <= m_rsp_write_q;
					s_rsp_error <= m_rsp_error_q;
				end
				default: begin end
			endcase
			case (state_z2_2)
				S_LOOKUP: begin
					if (req_nc_m[10] || !hit_r_m[10])
						m_req_valid <= 1'b1;
				end
				default: begin end
			endcase
			case (state_y26)
				S_EVICT_REQ: if (m_req_ready_b[16]) m_req_valid <= 1'b0;
				S_EVICT_WAIT: if (m_rsp_wg_q[3]) m_req_valid <= 1'b1;
				S_REFILL_REQ: if (m_req_ready_b[16]) m_req_valid <= 1'b0;
				S_BYPASS_REQ: if (m_req_ready_b[16]) m_req_valid <= 1'b0;
				S_FLUSH_EVICT: if (m_req_ready_b[16]) m_req_valid <= 1'b0;
				S_FLUSH_READ: if (fl_evict_go_g[3]) m_req_valid <= 1'b1;
				default: begin end
			endcase
			if (state_f == S_READ_WAIT && wait_phase_g == 4'd6) begin
				hit_way_rd   <= hit_way_idx;
				hit_way_re   <= hit_way_idx;
				victim_way_r <= victim_way_idx;
			end
			if (state_f == S_LOOKUP) begin
				if (!req_nc_m[20] && hit_r_m[20] && req_write_m[20]) begin
					pending_rsp_write <= 1'b1;
					pending_rsp_error <= 1'b0;
				end else if (!req_nc_m[20] && !hit_r_m[20]) begin
					active_victim_way <= victim_way_r;
				end
			end else if (state_f == S_REFILL_WAIT && m_rsp_rg_q[26]) begin
				pending_rsp_write <= req_write;
				pending_rsp_error <= m_rsp_error_q;
			end
			if (state_y15 == S_LOOKUP && !req_nc_m[23] && !hit_r_m[23]) begin
				active_victim_way_b <= victim_way_r;
			end
			if (state_g == S_LOOKUP) begin
				if (!req_nc_m[21] && !hit_r_m[21]) begin
					active_victim_way_c <= victim_way_r;
				end
				if (!req_nc_m[22] && !hit_r_m[22]) begin
					active_victim_way_d <= victim_way_r;
				end
			end
		end
	end

	wire unused_co = &{1'b0, flush_set_co, quiesce, req_high, req_tag, unused_hit_nz, unused_lim_eq0,
		hit_r, way_tag_q4[1], way_tag_q4[2], way_tag_q4[3], flush_tag_q4[1], flush_tag_q4[2], flush_tag_q4[3],
		set_has_dirty_r, st_evw_m[9:2], st_lk_m[9],
		req_write_m[23], req_write_m[19], req_write_m[17:9], req_write_m[7:0],
		st_idle_fl_s_unused, flush_line_addr, next_wait_phase_co};
endmodule

`default_nettype wire
