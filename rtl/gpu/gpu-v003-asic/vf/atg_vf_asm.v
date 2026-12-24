/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_vf_asm: VF warp and primitive assembly: packs vertices into 32-lane
 * vertex warps (one SU slot and 32 PT entries each), starts the warps, and
 * builds the primitive list (points, lines, strips, fans, triangles,
 * restart) as PT entries for the RX, with last-use flags.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_vf_asm (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire sess_abort,
	/* Index stream (atg_vf_index → atg_vf_asm) */
	input wire iv_valid,
	output wire iv_ready,
	input wire [31:0] iv_index,
	input wire [31:0] iv_inst,
	input wire iv_restart,
	input wire iv_last,
	/* Vertices of a warp (atg_vf_asm → atg_vf_fetch) */
	output reg vb_valid,
	input wire vb_ready,
	output reg [31:0] vb_index,
	output reg [31:0] vb_inst,
	output reg [4:0] vb_lane,
	output reg vb_last,
	input wire conv_done,
	/* Vertex warps to the SU (atg_su vl_*) */
	output wire vl_req,
	input wire vl_gnt,
	input wire [7:0] vl_ptbase,
	output reg vl_go,
	output reg [31:0] vl_mask,
	/* Primitives to the RX */
	output wire prim_valid,
	input wire prim_ready,
	output wire [25:0] prim_vtx,	/* [25:24] kind: 0 point, 1 line, 2 triangle */
	output wire [2:0] prim_free,
	output wire prim_last,
	output wire [31:0] prim_id,
	output wire busy
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"

	/* Named synchronous reset net so asic-lint excludes it from data fanout checks */
	(* keep = "true" *) wire rst_sync = !rst_n;

	/* STATE: TOPOLOGY 0x020, INDEX_FORMAT 0x022, VERTEX_OFFSET 0x028, PROVOKING 0x05D. */
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] s_topo_0;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] s_topo_1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] s_topo_2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] s_topo_3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] s_ind_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg s_last_0;
	(* keep = "true", equivalent_register_removal = "no" *) reg s_last_1;
	(* keep = "true", equivalent_register_removal = "no" *) reg s_last_2;
	reg [31:0] s_voff;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] we_voff_r;
	reg we_ifmt_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_wd_lo_r, st_wd_hi_r;
	reg [31:0] s_voff_g_r;

	wire we_topo = st_we && (st_idx == GHCI_S_TOPOLOGY);
	wire we_ifmt = st_we && (st_idx == GHCI_S_INDEX_FORMAT);
	wire we_voff = st_we && (st_idx == GHCI_S_VERTEX_OFFSET);
	wire we_prov = st_we && (st_idx == GHCI_S_PROVOKING);

	genvar gb;

	always @(posedge clk) begin
		st_wd_lo_r <= st_wdata[15:0];
		st_wd_hi_r <= st_wdata[31:16];
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			s_topo_0 <= 3'd0;
			s_topo_1 <= 3'd0;
			s_topo_2 <= 3'd0;
			s_topo_3 <= 3'd0;
			s_ind_r  <= 4'd0;
			s_voff   <= 32'd0;
			s_voff_g_r <= 32'd0;
			we_voff_r <= 4'd0;
			we_ifmt_r <= 1'b0;
			s_last_0 <= 1'b0;
			s_last_1 <= 1'b0;
			s_last_2 <= 1'b0;
		end else begin
			we_voff_r <= {4{we_voff}};
			we_ifmt_r <= we_ifmt;
			if (we_topo) begin
				s_topo_0 <= st_wdata[2:0];
				s_topo_1 <= st_wdata[2:0];
				s_topo_2 <= st_wdata[2:0];
				s_topo_3 <= st_wdata[2:0];
			end
			if (we_ifmt)       s_ind_r       <= {4{st_wdata[1:0] != 2'd0}};
			if (we_voff)       s_voff        <= st_wdata;
			if (we_voff_r[0] || we_ifmt_r) s_voff_g_r[7:0]   <= s_ind_r[0] ? s_voff[7:0]   : 8'd0;
			if (we_voff_r[1] || we_ifmt_r) s_voff_g_r[15:8]  <= s_ind_r[1] ? s_voff[15:8]  : 8'd0;
			if (we_voff_r[2] || we_ifmt_r) s_voff_g_r[23:16] <= s_ind_r[2] ? s_voff[23:16] : 8'd0;
			if (we_voff_r[3] || we_ifmt_r) s_voff_g_r[31:24] <= s_ind_r[3] ? s_voff[31:24] : 8'd0;
			if (we_prov) begin
				s_last_0 <= st_wdata[0];
				s_last_1 <= st_wdata[0];
				s_last_2 <= st_wdata[0];
			end
		end
	end

	/*
	 * 2-entry input skid buffer (sk0, sk1) on iv_* followed by 1-entry
	 * pre-added vertex stage (in_*).
	 * iv_ready = !sk1_v (0 combinational paths from any input or ready port).
	 */
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] sk0_v_r, in_v_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] sk1_v_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] in_rst_r, in_inst_ne_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] in_last_r;
	wire sk0_v = sk0_v_r[0];
	wire sk1_v = sk1_v_r[0];
	wire in_v  = in_v_r[0];
	wire in_rst = in_rst_r[0];
	wire in_last = in_last_r[0];
	wire in_inst_ne = in_inst_ne_r[0];
	reg [31:0] sk0_idx, sk0_inst;
	reg sk0_rst, sk0_last;
	reg [31:0] sk1_idx, sk1_inst;
	reg sk1_rst, sk1_last;

	reg [31:0] in_vidx, in_inst;

	/* 2-level registered sess_abort fanout tree (FO <= 14 everywhere, 0 feedthrough) */
	(* keep = "true", dont_touch = "true" *) reg [7:0]  ab_g;
	(* keep = "true", dont_touch = "true" *) reg [62:0] ab_sl;

	assign iv_ready = !sk1_v_r[31] && !ab_sl[0];

	wire sk_pop = sk0_v && !in_v;
	wire ce_sk0 = (!sk0_v_r[14] && iv_valid) || ((sk0_v_r[14] && !in_v_r[14]) && (sk1_v_r[30] || iv_valid));
	wire ce_sk1 = sk0_v_r[15] && in_v_r[15] && !sk1_v_r[30] && iv_valid;
	wire sel_sk0_meta = sk1_v_r[29];

	wire [1:0] ce_sk0_idx_b, ce_sk0_inst_b;
	wire [7:0] sel_sk0_idx_b, sel_sk0_inst_b;
	wire [1:0] ce_sk1_idx_b, ce_sk1_inst_b;
	wire [3:0] ce_in_idx_b, ce_in_inst_b;
	generate
		for (gb = 0; gb < 8; gb = gb + 1) begin : g_sk_sel
			assign sel_sk0_idx_b[gb]  = sk1_v_r[gb];
			assign sel_sk0_inst_b[gb] = sk1_v_r[8 + gb];
		end
		for (gb = 0; gb < 2; gb = gb + 1) begin : g_sk_hw
			wire skp_idx  = sk0_v_r[8 + gb]  && !in_v_r[8 + gb];
			wire skp_inst = sk0_v_r[12 + gb] && !in_v_r[12 + gb];
			assign ce_sk0_idx_b[gb]  = (!sk0_v_r[8 + gb]  && iv_valid) || (skp_idx  && (sk1_v_r[16 + gb] || iv_valid));
			assign ce_sk0_inst_b[gb] = (!sk0_v_r[12 + gb] && iv_valid) || (skp_inst && (sk1_v_r[20 + gb] || iv_valid));
			assign ce_sk1_idx_b[gb]  = sk0_v_r[gb]     && in_v_r[gb]     && !sk1_v_r[24 + gb] && iv_valid;
			assign ce_sk1_inst_b[gb] = sk0_v_r[4 + gb] && in_v_r[4 + gb] && !sk1_v_r[28 + gb] && iv_valid;
		end
		for (gb = 0; gb < 4; gb = gb + 1) begin : g_in_buf
			assign ce_in_idx_b[gb]    = sk0_v_r[gb]     && !in_v_r[gb];
			assign ce_in_inst_b[gb]   = sk0_v_r[4 + gb] && !in_v_r[4 + gb];
		end
	endgenerate
	wire ce_in_meta0 = sk0_v_r[10] && !in_v_r[10];
	wire ce_in_meta1 = sk0_v_r[11] && !in_v_r[11];
	wire ce_in_meta2 = sk0_v_r[14] && !in_v_r[14];
	wire ce_in_meta3 = sk0_v_r[15] && !in_v_r[15];

	wire [31:0] v_off;
	wire vo_co_unused;
	wire vo_c0, vo_c1_0, vo_c1_1, vo_lo_co;
	wire vo_c2_0, vo_c2_1, vo_c3_0, vo_c3_1;
	wire [7:0] vo_1_0, vo_1_1, vo_2_0, vo_2_1, vo_3_0, vo_3_1;
	am_add #(.W(8)) u_voff_b0  (.a(sk0_idx[7:0]),   .b(s_voff_g_r[7:0]),   .ci(1'b0), .s(v_off[7:0]), .co(vo_c0));
	am_add #(.W(8)) u_voff_b10 (.a(sk0_idx[15:8]),  .b(s_voff_g_r[15:8]),  .ci(1'b0), .s(vo_1_0),     .co(vo_c1_0));
	am_add #(.W(8)) u_voff_b11 (.a(sk0_idx[15:8]),  .b(s_voff_g_r[15:8]),  .ci(1'b1), .s(vo_1_1),     .co(vo_c1_1));
	am_add #(.W(8)) u_voff_b20 (.a(sk0_idx[23:16]), .b(s_voff_g_r[23:16]), .ci(1'b0), .s(vo_2_0),     .co(vo_c2_0));
	am_add #(.W(8)) u_voff_b21 (.a(sk0_idx[23:16]), .b(s_voff_g_r[23:16]), .ci(1'b1), .s(vo_2_1),     .co(vo_c2_1));
	am_add #(.W(8)) u_voff_b30 (.a(sk0_idx[31:24]), .b(s_voff_g_r[31:24]), .ci(1'b0), .s(vo_3_0),     .co(vo_c3_0));
	am_add #(.W(8)) u_voff_b31 (.a(sk0_idx[31:24]), .b(s_voff_g_r[31:24]), .ci(1'b1), .s(vo_3_1),     .co(vo_c3_1));
	assign v_off[15:8]  = vo_c0 ? vo_1_1 : vo_1_0;
	assign vo_lo_co     = vo_c0 ? vo_c1_1 : vo_c1_0;
	assign v_off[23:16] = vo_lo_co ? vo_2_1 : vo_2_0;
	wire [7:0] vo_3_lo0 = vo_c2_0 ? vo_3_1 : vo_3_0;
	wire [7:0] vo_3_lo1 = vo_c2_1 ? vo_3_1 : vo_3_0;
	assign v_off[31:24] = vo_lo_co ? vo_3_lo1 : vo_3_lo0;
	wire vo_c2_co       = vo_lo_co ? vo_c2_1 : vo_c2_0;
	assign vo_co_unused = vo_c2_co ? vo_c3_1 : vo_c3_0;

	/* TOPOLOGY: 0 points, 1 lines, 2 line strip, 3 triangles, 4 strip, 5 fan
	 * (6, 7 reserved: points). */
	localparam [2:0] T_LINES = 3'd1, T_LSTRIP = 3'd2, T_TRIS = 3'd3, T_STRIP = 3'd4,
		T_FAN = 3'd5;

	/* One-hot FSM state registers (replicated FFs keep control/CE fanouts <= 16) */
	reg st_is_idle;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] st_is_next_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [23:0] st_is_alloc_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] st_is_send_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_is_close_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] st_is_wait_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_is_go_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_is_prims_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_is_prims_1_r;
	wire st_is_next    = st_is_next_r[0];
	wire st_is_alloc   = st_is_alloc_r[0];
	wire st_is_send    = st_is_send_r[0];
	wire st_is_close   = st_is_close_r[0];
	wire st_is_wait    = st_is_wait_r[0];
	wire st_is_go      = st_is_go_r[0];
	wire st_is_prims   = st_is_prims_r[0];
	wire st_is_prims_1 = st_is_prims_1_r[0];
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] fin_r;	/* this warp is the draw's last */
	wire fin = fin_r[0];

	/* Assembly: up to two earlier vertices of the open primitive, strip or fan
	 * (A older, or the fan's centre; B newer), their lanes in this warp. */
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] cnt_0, cnt_1, cnt_2, cnt_3, cnt_4, cnt_5, cnt_6, cnt_7;
	reg [31:0] a_idx, a_inst, b_idx, b_inst, cur_inst;
	reg [4:0] a_lane, b_lane;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] par_r;	/* strip: odd triangle */
	wire par = par_r[0];

	/* Precomputed 32-bit inequality sk0_inst != cur_inst (3 LUT levels into FF in_inst_ne) */
	(* keep = "true" *) wire [10:0] sk_ne_p;
	generate
		for (gb = 0; gb < 10; gb = gb + 1) begin : g_skne_p
			assign sk_ne_p[gb] = (sk0_inst[3*gb +: 3] != cur_inst[3*gb +: 3]);
		end
	endgenerate
	assign sk_ne_p[10] = (sk0_inst[31:30] != cur_inst[31:30]);
	(* keep = "true" *) wire sk_ne_lo = |sk_ne_p[5:0];
	(* keep = "true" *) wire sk_ne_hi = |sk_ne_p[10:6];
	wire sk_inst_ne = sk_ne_lo || sk_ne_hi;

	/* The warp. */
	reg [5:0] lane;	/* next lane, 0..32 */
	(* keep = "true", equivalent_register_removal = "no" *) reg [23:0] lane0_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] lane_early_b;
	reg lane_is31_r;
	reg [31:0] used;	/* lanes used by a primitive */
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] u_add_v_r;
	reg [7:0] ptbase;
	reg [1:0] carry;	/* carried vertices still to send */
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] carry_z_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] vb_valid_r;
	reg sg_v;	/* the vertex held back from vb */
	reg [31:0] sg_idx, sg_inst;
	reg [4:0] sg_lane;

	/* The open primitive (its free flags not final) and the warp's list. */
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] p_v_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [14:0] p_l_dec [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [14:0] p_l_wr_0, p_l_wr_1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] p_fa_0, p_fa_1, p_fl_0, p_fl_1;
	(* keep = "true", equivalent_register_removal = "no" *) reg p_rst_pid_0, p_rst_pid_1;
	reg new_inst_pend;
	reg [31:0] prim_id_cnt;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] pid_lo_all1_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] f_head_q_rst_pid;
	reg [8:0]  f_mem_lo [0:31];
	reg [13:0] f_mem_hi [0:31];
	reg [21:0] f_head_q;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] g_emit_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] f_wp_lo [0:3];
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] f_wp_hi [0:3];
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] f_wp_bank [0:3];
	reg [4:0] f_wp_c;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] f_n_ge32_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] f_n_is0_r, f_n_is1_r, f_n_gt0_r;
	reg [5:0] f_n;
	reg [4:0] f_rp_c;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] f_rp_lo_half [0:22];
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] f_rp_hi_half [0:22];
	(* keep = "true", equivalent_register_removal = "no" *) reg [22:0] f_rp_top;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] f_rp_inc_c;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] h_v_r;
	wire h_v = h_v_r[0];
	reg [23:0] h_vtx;
	reg [2:0] h_free;

	/* The new primitive when vertex V goes to lane L (g_*); lanes s0..s2. */
	wire [4:0] L_g0   = {lane[4:1], lane0_r[16]};
	wire [4:0] L_g1   = {lane[4:1], lane0_r[17]};
	wire [4:0] L_g2   = {lane[4:1], lane0_r[18]};
	wire [4:0] L_a    = {lane[4:1], lane0_r[19]};
	wire [4:0] L_b    = {lane[4:1], lane0_r[20]};
	wire [4:0] L_sg   = {lane[4:1], lane0_r[21]};
	wire [4:0] L      = L_g0;
	wire [1:0] cnt_inc = {cnt_0[1] ^ cnt_0[0], ~cnt_0[0]};

	/*
	 * When a primitive is emitted (ce_pl_b), g0/g1/g2 each select from {a_lane, b_lane, L}.
	 * Because emission only occurs when the primitive is complete (cnt != 0 for lines,
	 * cnt == 2 for tris/strip/fan), the mux selects depend ONLY on 5 FF bits:
	 * s_topo_0[2:0], s_last_0, and par (1 LUT5 each, fanout 5 each).
	 */
	(* keep = "true" *) wire g0_sel_a = !s_last_0 &&
		(s_topo_0 == T_LINES || s_topo_0 == T_LSTRIP || s_topo_0 == T_TRIS || s_topo_0 == T_STRIP);
	(* keep = "true" *) wire g0_sel_b = !s_last_0 && (s_topo_0 == T_FAN);

	(* keep = "true" *) wire g1_sel_a = s_last_0 &&
		(s_topo_0 == T_LINES || s_topo_0 == T_LSTRIP || s_topo_0 == T_TRIS ||
		 (s_topo_0 == T_STRIP && !par) || s_topo_0 == T_FAN);
	(* keep = "true" *) wire g1_sel_b =
		(s_topo_0 == T_TRIS && !s_last_0) ||
		(s_topo_0 == T_STRIP && (s_last_0 ? par : !par));

	(* keep = "true" *) wire g2_sel_a =
		((s_topo_0 == T_LINES || s_topo_0 == T_LSTRIP) && s_last_0) ||
		(s_topo_0 == T_STRIP && s_last_0 && par) ||
		(s_topo_0 == T_FAN && !s_last_0);
	(* keep = "true" *) wire g2_sel_b =
		(s_topo_0 == T_TRIS && s_last_0) ||
		(s_topo_0 == T_STRIP && (s_last_0 ^ par)) ||
		(s_topo_0 == T_FAN && s_last_0);

	(* keep = "true" *) wire [4:0] g0 = g0_sel_a ? a_lane : (g0_sel_b ? b_lane : L_g0);
	(* keep = "true" *) wire [4:0] g1 = g1_sel_a ? a_lane : (g1_sel_b ? b_lane : L_g1);
	(* keep = "true" *) wire [4:0] g2 = g2_sel_a ? a_lane : (g2_sel_b ? b_lane : L_g2);
	(* keep = "true" *) wire [14:0] g_l_w = {g2, g1, g0};

	wire [1:0] g_cnt =
		(s_topo_1 == T_LINES)  ? {1'b0, cnt_0 == 2'd0} :
		(s_topo_1 == T_LSTRIP) ? 2'd1 :
		(s_topo_1 == T_TRIS)   ? (cnt_0 == 2'd2 ? 2'd0 : cnt_inc) :
		(s_topo_1 == T_STRIP || s_topo_1 == T_FAN) ? (cnt_0 == 2'd0 ? 2'd1 : 2'd2) :
		2'd0;

	/* Direct 1-LUT decode from FFs s_topo_2 and cnt_2 */
	(* keep = "true" *) wire g_wa_w = (s_topo_2 == T_LINES && cnt_2 == 2'd0) ||
		(s_topo_2 == T_LSTRIP) ||
		((s_topo_2 == T_TRIS || s_topo_2 == T_STRIP || s_topo_2 == T_FAN) && cnt_2 == 2'd0);
	(* keep = "true" *) wire g_wa_sh_w = (s_topo_2 == T_LINES && cnt_2 == 2'd0) ||
		(s_topo_2 == T_LSTRIP) ||
		(s_topo_2 == T_TRIS && cnt_2 == 2'd0) ||
		(s_topo_2 == T_STRIP && (cnt_2 == 2'd0 || cnt_2 == 2'd2)) ||
		(s_topo_2 == T_FAN && cnt_2 == 2'd0);
	(* keep = "true" *) wire g_wb_w = (s_topo_2 == T_TRIS && cnt_2 == 2'd1) ||
		((s_topo_2 == T_STRIP || s_topo_2 == T_FAN) && cnt_2 != 2'd0);
	function emit_of;
		input [2:0] tp;
		input [1:0] cn;
		begin
			emit_of = (tp == T_LINES && cn != 2'd0) ||
				(tp == T_LSTRIP && cn != 2'd0) ||
				((tp == T_TRIS || tp == T_STRIP || tp == T_FAN) && cn == 2'd2) ||
				(tp != T_LINES && tp != T_LSTRIP && tp != T_TRIS && tp != T_STRIP && tp != T_FAN);
		end
	endfunction
	wire g_emit_w = g_emit_b[0];

	(* keep = "true" *) wire [2:0] g_fa_w =
		(s_topo_3 == T_LINES)  ? 3'b011 :
		(s_topo_3 == T_LSTRIP) ? (s_last_2 ? 3'b010 : 3'b001) :
		(s_topo_3 == T_TRIS)   ? 3'b111 :
		(s_topo_3 == T_STRIP)  ? (!s_last_2 ? 3'b001 : (par ? 3'b100 : 3'b010)) :
		(s_topo_3 == T_FAN)    ? (s_last_2 ? 3'b100 : 3'b001) :
		3'b001;
	(* keep = "true" *) wire [2:0] g_fl_w =
		(s_topo_3 == T_LSTRIP) ? (s_last_2 ? 3'b001 : 3'b010) :
		(s_topo_3 == T_STRIP)  ? (!s_last_2 ? 3'b110 : (par ? 3'b011 : 3'b101)) :
		(s_topo_3 == T_FAN)    ? (s_last_2 ? 3'b011 : 3'b110) :
		3'b000;

	/* SEND: what happens to the item on in_*. */
	wire vfree = !vb_valid_r[0] || vb_ready;
	wire inst_chg = in_inst_ne_r[0] && (cnt_0 != 2'd0);
	wire early = lane_early_b[0] && (cnt_0 == 2'd0);
	wire c_put = st_is_send_r[0] && vfree && !carry_z_r[0];
	wire s_go = st_is_send_r[0] && vfree && carry_z_r[0] && in_v_r[0];
	wire s_rst = s_go && in_rst_r[0];
	wire s_put = s_go && !in_rst_r[0] && !inst_chg && !early;
	wire s_put_ctrl_0 = st_is_send_r[8]  && (!vb_valid_r[4] || vb_ready) && carry_z_r[8]  && in_v_r[10] && !in_rst_r[8]  && !(in_inst_ne_r[8]  && (cnt_3 != 2'd0)) && !(lane_early_b[8]  && (cnt_3 == 2'd0));
	wire s_put_ctrl_1 = st_is_send_r[9]  && (!vb_valid_r[5] || vb_ready) && carry_z_r[9]  && in_v_r[11] && !in_rst_r[9]  && !(in_inst_ne_r[9]  && (cnt_3 != 2'd0)) && !(lane_early_b[9]  && (cnt_3 == 2'd0));
	wire s_put_ctrl_2 = st_is_send_r[10] && (!vb_valid_r[6] || vb_ready) && carry_z_r[10] && in_v_r[12] && !in_rst_r[10] && !(in_inst_ne_r[10] && (cnt_1 != 2'd0)) && !(lane_early_b[10] && (cnt_1 == 2'd0));
	wire s_put_ctrl_3 = st_is_send_r[11] && (!vb_valid_r[7] || vb_ready) && carry_z_r[11] && in_v_r[13] && !in_rst_r[11] && !(in_inst_ne_r[11] && (cnt_1 != 2'd0)) && !(lane_early_b[11] && (cnt_1 == 2'd0));
	wire s_put_ctrl_4 = st_is_send_r[14] && (!vb_valid_r[4] || vb_ready) && carry_z_r[14] && in_v_r[14] && !in_rst_r[14] && !(in_inst_ne_r[14] && (cnt_4 != 2'd0)) && !(lane_early_b[14] && (cnt_4 == 2'd0));
	wire s_put_ctrl   = s_put_ctrl_0;
	wire n_rst = st_is_next_r[0] && in_v_r[0] && in_rst_r[0];
	wire in_take = s_rst || s_put || n_rst;
	wire in_take_a = (st_is_send_r[12] && (!vb_valid_r[6] || vb_ready) && carry_z_r[12] && in_v_r[14] && (in_rst_r[12] || (!(in_inst_ne_r[12] && (cnt_1 != 2'd0)) && !(lane_early_b[12] && (cnt_1 == 2'd0))))) || (st_is_next_r[2] && in_v_r[14] && in_rst_r[12]);
	wire in_take_b = (st_is_send_r[13] && (!vb_valid_r[7] || vb_ready) && carry_z_r[13] && in_v_r[15] && (in_rst_r[13] || (!(in_inst_ne_r[13] && (cnt_1 != 2'd0)) && !(lane_early_b[13] && (cnt_1 == 2'd0))))) || (st_is_next_r[3] && in_v_r[15] && in_rst_r[13]);
	wire seg_end = s_rst || (s_go && !in_rst_r[0] && inst_chg);
	wire cnt_clr_w = seg_end ||
		(st_is_next_r[1] && in_v_r[1] && (in_rst_r[1] || (in_inst_ne_r[1] && cnt_2 != 2'd0))) ||
		(st_is_prims_r[0] && (f_n == 6'd0) && fin_r[0] && (!h_v || h_take));
	wire cnt_clr_0 = (st_is_send_r[8] && (!vb_valid_r[4] || vb_ready) && carry_z_r[8] && in_v_r[10] && (in_rst_r[8] || (in_inst_ne_r[8] && (cnt_3 != 2'd0)))) ||
		(st_is_next_r[1] && in_v_r[1] && (in_rst_r[1] || (in_inst_ne_r[1] && cnt_2 != 2'd0))) ||
		(st_is_prims_r[7] && (f_n == 6'd0) && fin_r[4] && (!h_v_r[14] || h_take_1));
	wire cnt_clr_1 = (st_is_send_r[9] && (!vb_valid_r[5] || vb_ready) && carry_z_r[9] && in_v_r[11] && (in_rst_r[9] || (in_inst_ne_r[9] && (cnt_3 != 2'd0)))) ||
		(st_is_next_r[2] && in_v_r[2] && (in_rst_r[2] || (in_inst_ne_r[2] && cnt_2 != 2'd0))) ||
		(st_is_prims_r[6] && (f_n == 6'd0) && fin_r[5] && (!h_v_r[15] || h_take_2));
	wire cnt_clr_2 = (st_is_send_r[14] && (!vb_valid_r[4] || vb_ready) && carry_z_r[14] && in_v_r[14] && (in_rst_r[14] || (in_inst_ne_r[14] && (cnt_4 != 2'd0)))) ||
		(st_is_next_r[6] && in_v_r[6] && (in_rst_r[6] || (in_inst_ne_r[6] && cnt_4 != 2'd0))) ||
		(st_is_prims_r[14] && (f_n == 6'd0) && fin_r[6] && (!h_v_r[13] || h_take_0));
	wire g_emit_put = (s_topo_2 == T_LINES) ? (cnt_0 == 2'd0) :
		(s_topo_2 == T_TRIS) ? (cnt_0 == 2'd1) :
		(s_topo_2 == T_STRIP || s_topo_2 == T_FAN) ? (cnt_0 != 2'd0) :
		1'b1;

	assign vl_req = st_is_alloc && !ab_sl[0];
	assign busy = !st_is_idle || sk0_v || sk1_v || in_v || vb_valid;
	assign prim_valid = h_v_r[12] && st_is_prims_1_r[8] && ((f_n != 6'd0) || fin_r[1]) && !ab_sl[0];
	/* The kind from TOPOLOGY (its SET_REG waits while the VF is busy). */
	wire [1:0] p_kind = s_topo_3 == T_LINES || s_topo_3 == T_LSTRIP ? 2'd1 :
		s_topo_3 == T_TRIS || s_topo_3 == T_STRIP || s_topo_3 == T_FAN ? 2'd2 : 2'd0;
	assign prim_vtx = {p_kind, h_vtx};
	assign prim_free = h_free;
	assign prim_last = fin_r[2] && (f_n == 6'd0);
	assign prim_id = prim_id_cnt;
	wire h_take   = (h_v_r[12] && st_is_prims_1_r[8]  && ((f_n != 6'd0) || fin_r[1])) && prim_ready;
	wire h_take_0 = (h_v_r[13] && st_is_prims_1_r[9]  && ((f_n != 6'd0) || fin_r[3])) && prim_ready;
	wire h_take_1 = (h_v_r[14] && st_is_prims_1_r[10] && ((f_n != 6'd0) || fin_r[4])) && prim_ready;
	wire h_take_2 = (h_v_r[15] && st_is_prims_1_r[11] && ((f_n != 6'd0) || fin_r[5])) && prim_ready;
	wire [17:0] f_top_ram = {f_head_q[21] ? (f_head_q[17:15] | f_head_q[20:18]) : f_head_q[17:15], f_head_q[14:0]};
	wire [17:0] f_top = f_top_ram;

	/* Carry-split 16+16 primitive ID incrementer (depth <= 8 cmos3, FO <= 10) */
	wire [15:0] prim_id_lo_next, prim_id_hi_next;
	wire pid_lo_co_unused, pid_hi_co_unused;
	am_add #(.W(16)) u_pid_lo_inc (.a(prim_id_cnt[15:0]), .b(16'd0), .ci(1'b1),
		.s(prim_id_lo_next), .co(pid_lo_co_unused));
	am_add #(.W(16)) u_pid_hi_inc (.a(prim_id_cnt[31:16]), .b(16'd0), .ci(1'b1),
		.s(prim_id_hi_next), .co(pid_hi_co_unused));

	/* Push the open primitive: superseded (fa) or final (fa | fl). */
	wire [4:0] p_push_b;
	generate
		for (gb = 0; gb < 5; gb = gb + 1) begin : g_ppush_buf
			localparam integer R4 = gb & 3;
			wire vf_g  = !vb_valid_r[R4] || vb_ready;
			wire ic_g  = in_inst_ne_r[R4] && (cnt_3 != 2'd0);
			wire ea_g  = lane_early_b[R4] && (cnt_3 == 2'd0);
			wire sg_g  = st_is_send_r[gb] && vf_g && carry_z_r[gb] && in_v_r[gb];
			wire spc_g = in_rst_r[R4] || ic_g || (!ea_g && g_emit_b[R4]);
			assign p_push_b[gb] = p_v_r[R4] && ((sg_g && spc_g) || (st_is_close_r[gb] && vf_g));
		end
	endgenerate
	wire p_final = seg_end || st_is_close;

	wire f_pop_0 = st_is_prims_1_r[3] && f_n_gt0_r[3] && (!h_v_r[8]  || h_take);
	wire f_pop_1 = st_is_prims_1_r[4] && f_n_gt0_r[4] && (!h_v_r[9]  || h_take);
	wire f_pop_2 = st_is_prims_1_r[5] && f_n_gt0_r[5] && (!h_v_r[10] || h_take);
	(* keep = "true" *) wire ce_fn_0 = p_push_b[0] || f_pop_0;
	(* keep = "true" *) wire ce_fn_1 = p_push_b[1] || f_pop_1;
	(* keep = "true" *) wire ce_fn_2 = p_push_b[2] || f_pop_2;
	wire [22:0] f_mem_rdata;
	generate
		for (gb = 0; gb < 9; gb = gb + 1) begin : g_fmem_rd_lo
			wire lo_h = f_mem_lo[{1'b0, f_rp_lo_half[gb]}][gb];
			wire hi_h = f_mem_lo[{1'b1, f_rp_hi_half[gb]}][gb];
			assign f_mem_rdata[gb] = f_rp_top[gb] ? hi_h : lo_h;
		end
		for (gb = 0; gb < 14; gb = gb + 1) begin : g_fmem_rd_hi
			wire lo_h = f_mem_hi[{1'b0, f_rp_lo_half[9+gb]}][gb];
			wire hi_h = f_mem_hi[{1'b1, f_rp_hi_half[9+gb]}][gb];
			assign f_mem_rdata[9+gb] = f_rp_top[9+gb] ? hi_h : lo_h;
		end
	endgenerate
	wire [23:0] fhd_ld_rp_b;
	wire fhd_ld_lo = (st_is_go_r[0] && !f_n_is0_r[0]) || (st_is_prims_r[0] && f_n_gt0_r[0] && (!h_v_r[0] || prim_ready) && !f_n_is1_r[0]);
	wire fhd_ld_hi = (st_is_go_r[1] && !f_n_is0_r[1]) || (st_is_prims_r[1] && f_n_gt0_r[1] && (!h_v_r[1] || prim_ready) && !f_n_is1_r[1]);
	generate
		for (gb = 0; gb < 24; gb = gb + 1) begin : g_fhd_rp
			localparam integer R5 = gb % 5;
			localparam integer R7 = gb % 7;
			localparam integer Q3 = gb / 3;
			wire hv_g    = h_v_r[2 + R5];
			wire st_go_g = st_is_go_r[2 + R5];
			wire st_pr_g = st_is_prims_r[2 + R5];
			wire f0_g    = f_n_is0_r[R7];
			wire fgt_g   = f_n_gt0_r[(gb + 1) % 7];
			wire f1_g    = f_n_is1_r[Q3];
			assign fhd_ld_rp_b[gb] = (st_go_g && !f0_g) || (st_pr_g && fgt_g && (!hv_g || prim_ready) && !f1_g);
		end
	endgenerate
	wire [4:0] f_wp_next;
	wire [5:0] f_n_inc;
	wire [5:0] f_n_dec;
	wire [5:0] lane_next;
	wire [1:0] carry_next;
	wire fni_co_unused, fnd_bo_unused, ln_co_unused, cy_bo_unused;
	assign f_wp_next = f_wp_c ^ {&f_wp_c[3:0], &f_wp_c[2:0], &f_wp_c[1:0], f_wp_c[0], 1'b1};
	wire [4:0] f_rp_next_0 = f_rp_c ^ {&f_rp_c[3:0], &f_rp_c[2:0], &f_rp_c[1:0], f_rp_c[0], 1'b1};
	wire [4:0] f_rp_next_1 = {f_rp_inc_c[0], f_rp_c[3:0]} ^ {(&f_rp_c[2:0] && f_rp_c[3]), &f_rp_c[2:0], &f_rp_c[1:0], f_rp_c[0], 1'b1};
	wire [4:0] f_rp_next_2 = {f_rp_c[4], f_rp_inc_c[1], f_rp_c[2:0]} ^ {(&f_rp_c[2:0] && f_rp_inc_c[1]), &f_rp_c[2:0], &f_rp_c[1:0], f_rp_c[0], 1'b1};
	wire [4:0] f_rp_next_3 = {f_rp_c[4:3], f_rp_inc_c[2], f_rp_c[1:0]} ^ {(&f_rp_c[1:0] && f_rp_inc_c[2] && f_rp_c[3]), (&f_rp_c[1:0] && f_rp_inc_c[2]), &f_rp_c[1:0], f_rp_c[0], 1'b1};
	wire [4:0] f_rp_next   = f_rp_next_0;
	am_add #(.W(6)) u_fn_inc (.a(f_n), .b(6'd0), .ci(1'b1), .s(f_n_inc), .co(fni_co_unused));
	am_sub #(.W(6)) u_fn_dec (.a(f_n), .b(6'd0), .bi(1'b1), .d(f_n_dec), .bo(fnd_bo_unused));
	am_add #(.W(6)) u_lane (.a(lane), .b(6'd0), .ci(1'b1), .s(lane_next), .co(ln_co_unused));
	am_sub #(.W(2)) u_carry (.a(carry), .b(2'd0), .bi(1'b1), .d(carry_next), .bo(cy_bo_unused));

	/* Decode p_l_dec[0..7] into 32 lane-use bits (<= 12 loads per FF bit) */
	wire [31:0] pl_used;
	generate
		for (gb = 0; gb < 32; gb = gb + 1) begin : g_pl_used
			localparam integer DGRP = gb / 4;
			(* keep = "true" *) wire m0 = (p_l_dec[DGRP][4:0]   == gb[4:0]);
			(* keep = "true" *) wire m1 = (p_l_dec[DGRP][9:5]   == gb[4:0]);
			(* keep = "true" *) wire m2 = (p_l_dec[DGRP][14:10] == gb[4:0]);
			assign pl_used[gb] = m0 || m1 || m2;
		end
	endgenerate

	wire [7:0] pt0;
	wire [7:0] pt1;
	wire [7:0] pt2;
	wire p0_co_unused, p1_co_unused, p2_co_unused;
	am_add #(.W(8)) u_pt0 (.a(ptbase), .b({3'd0, f_top[4:0]}), .ci(1'b0),
		.s(pt0), .co(p0_co_unused));
	am_add #(.W(8)) u_pt1 (.a(ptbase), .b({3'd0, f_top[9:5]}), .ci(1'b0),
		.s(pt1), .co(p1_co_unused));
	am_add #(.W(8)) u_pt2 (.a(ptbase), .b({3'd0, f_top[14:10]}), .ci(1'b0),
		.s(pt2), .co(p2_co_unused));

	/* Low-depth, independent replicated CEs and mux selects (fanout <= 16) */
	wire [4:0] ce_step_b;
	generate
		for (gb = 0; gb < 5; gb = gb + 1) begin : g_cestep
			localparam integer R8 = gb & 7;
			wire vfr_g = !vb_valid_r[R8] || vb_ready;
			wire ic_g  = in_inst_ne_r[11 + gb] && ((gb < 2 ? cnt_0 : cnt_1) != 2'd0);
			wire ea_g  = lane_early_b[11 + gb] && ((gb < 2 ? cnt_0 : cnt_1) == 2'd0);
			wire sp_g  = carry_z_r[12 + gb] && in_v_r[11 + gb] && !in_rst_r[11 + gb] && !ic_g && !ea_g;
			assign ce_step_b[gb] = st_is_send_r[12 + gb] && vfr_g && (!carry_z_r[12 + gb] || sp_g);
		end
	endgenerate
	wire ce_step = ce_step_b[0];
	wire ce_vb_all_0 = ce_step_b[0] || (st_is_close_r[8] && (!vb_valid_r[0] || vb_ready));
	wire ce_vb_all_1 = ce_step_b[1] || (st_is_close_r[9] && (!vb_valid_r[1] || vb_ready));
	(* keep = "true" *) wire ce_p_emit_0 = (st_is_send_r[10] && (!vb_valid_r[6] || vb_ready) && carry_z_r[10] && in_v_r[10] && !in_rst_r[10] && !(in_inst_ne_r[10] && (cnt_1 != 2'd0)) && !(lane_early_b[10] && (cnt_1 == 2'd0))) && g_emit_b[1];
	(* keep = "true" *) wire ce_p_emit_1 = (st_is_send_r[14] && (!vb_valid_r[4] || vb_ready) && carry_z_r[14] && in_v_r[14] && !in_rst_r[14] && !(in_inst_ne_r[14] && (cnt_3 != 2'd0)) && !(lane_early_b[14] && (cnt_3 == 2'd0))) && g_emit_b[2];
	(* keep = "true" *) wire ce_a_lane = (st_is_close_r[10] && (!vb_valid_r[6] || vb_ready)) || ((st_is_send_r[14] && (!vb_valid_r[4] || vb_ready) && carry_z_r[14] && in_v_r[14] && !in_rst_r[14] && !(in_inst_ne_r[14] && (cnt_3 != 2'd0)) && !(lane_early_b[14] && (cnt_3 == 2'd0))) && g_wa_sh_w);
	(* keep = "true" *) wire ce_b_lane = (st_is_close_r[11] && (!vb_valid_r[7] || vb_ready)) || ((st_is_send_r[15] && (!vb_valid_r[5] || vb_ready) && carry_z_r[15] && in_v_r[15] && !in_rst_r[15] && !(in_inst_ne_r[15] && (cnt_3 != 2'd0)) && !(lane_early_b[15] && (cnt_3 == 2'd0))) && g_wb_w);

	wire [3:0] ce_vb_idx_b, ce_vb_inst_b;
	wire [3:0] ce_sg_idx_b, ce_sg_inst_b;
	wire [7:0] sel_cput_idx_b, sel_cput_inst_b, sel_l0_idx_b, sel_l0_inst_b;
	wire [3:0] ce_a_idx_b, ce_a_inst_b;
	wire [7:0] sel_gwa_idx_b, sel_gwa_inst_b;
	wire [3:0] ce_b_idx_b, ce_b_inst_b, ce_cur_inst_b;
	wire [3:0] ce_used_b, sel_used_clr_b, ce_vlmask_b;
	wire [2:0] ce_hvtx_b;
	wire [3:0] ce_pid_b;
	wire [9:0] ce_pl_b;

	generate
		for (gb = 0; gb < 10; gb = gb + 1) begin : g_pl_ce
			localparam integer R2 = gb & 1;
			localparam integer R4 = gb & 3;
			localparam integer R8 = gb & 7;
			wire vf_p = !vb_valid_r[R4] || vb_ready;
			wire ic_p = in_inst_ne_r[R4] && (cnt_3 != 2'd0);
			wire ea_p = lane_early_b[R4] && (cnt_3 == 2'd0);
			wire sp_p = st_is_send_r[R8] && vf_p && carry_z_r[R8] && in_v_r[R8] && !in_rst_r[R4] && !ic_p && !ea_p;
			assign ce_pl_b[gb] = sp_p && g_emit_b[R4];
		end
		for (gb = 0; gb < 8; gb = gb + 1) begin : g_nib_sel
			localparam integer IT = gb & 3;
			localparam integer IC = gb >> 2;
			wire [2:0] t_gwa = (IT == 0) ? s_topo_0 : (IT == 1) ? s_topo_1 : (IT == 2) ? s_topo_2 : s_topo_3;
			wire [1:0] c_idx = (IC == 0) ? cnt_4 : cnt_5;
			wire [1:0] c_ins = (IC == 0) ? cnt_6 : cnt_7;
			assign sel_cput_idx_b[gb]  = st_is_send_r[16 + gb] && (!vb_valid_r[gb] || vb_ready) && !carry_z_r[16 + gb];
			assign sel_cput_inst_b[gb] = st_is_send_r[24 + gb] && (!vb_valid_r[gb] || vb_ready) && !carry_z_r[24 + gb];
			assign sel_l0_idx_b[gb]    = lane0_r[gb];
			assign sel_l0_inst_b[gb]   = lane0_r[8 + gb];
			assign sel_gwa_idx_b[gb]   = (t_gwa == T_LINES && c_idx == 2'd0) || (t_gwa == T_LSTRIP) || ((t_gwa == T_TRIS || t_gwa == T_STRIP || t_gwa == T_FAN) && c_idx == 2'd0);
			assign sel_gwa_inst_b[gb]  = (t_gwa == T_LINES && c_ins == 2'd0) || (t_gwa == T_LSTRIP) || ((t_gwa == T_TRIS || t_gwa == T_STRIP || t_gwa == T_FAN) && c_ins == 2'd0);
		end
		for (gb = 0; gb < 4; gb = gb + 1) begin : g_dp_buf
			wire vf_i  = !vb_valid_r[gb] || vb_ready;
			wire vf_n  = !vb_valid_r[3 - gb] || vb_ready;
			wire cp_i  = st_is_send_r[gb]   && vf_i && !carry_z_r[gb];
			wire cp_n  = st_is_send_r[4+gb] && vf_n && !carry_z_r[4+gb];
			wire ic_i  = in_inst_ne_r[gb]   && (cnt_2 != 2'd0);
			wire ic_n  = in_inst_ne_r[3-gb] && (cnt_3 != 2'd0);
			wire ea_i  = lane_early_b[gb]   && (cnt_2 == 2'd0);
			wire ea_n  = lane_early_b[3-gb] && (cnt_3 == 2'd0);
			wire sp_i  = st_is_send_r[gb]   && vf_i && carry_z_r[gb]   && in_v_r[gb]   && !in_rst_r[gb]   && !ic_i && !ea_i;
			wire sp_n  = st_is_send_r[4+gb] && vf_n && carry_z_r[4+gb] && in_v_r[4+gb] && !in_rst_r[3-gb] && !ic_n && !ea_n;

			assign ce_vb_idx_b[gb]    = cp_i || sp_i || (st_is_close_r[gb]   && vf_i);
			assign ce_vb_inst_b[gb]   = cp_n || sp_n || (st_is_close_r[4+gb] && vf_n);
			assign ce_sg_idx_b[gb]    = cp_i || sp_i;
			assign ce_sg_inst_b[gb]   = cp_n || sp_n;

			assign ce_a_idx_b[gb]     = sp_i && g_wa_sh_w;
			assign ce_a_inst_b[gb]    = sp_n && g_wa_sh_w;
			assign ce_b_idx_b[gb]     = sp_i && g_wb_w;
			assign ce_b_inst_b[gb]    = sp_n && g_wb_w;
			assign ce_cur_inst_b[gb]  = sp_i;

			assign ce_used_b[gb]      = (st_is_alloc_r[gb] && vl_gnt) || u_add_v_r[gb];
			assign sel_used_clr_b[gb] = st_is_alloc_r[gb];
			assign ce_vlmask_b[gb]    = st_is_wait_r[gb]  && conv_done;
		end
		for (gb = 0; gb < 3; gb = gb + 1) begin : g_hv_ce
			assign ce_hvtx_b[gb] = st_is_prims_1_r[gb] && f_n_gt0_r[gb] && (!h_v_r[gb] || prim_ready);
		end
		for (gb = 0; gb < 4; gb = gb + 1) begin : g_pid_ce
			assign ce_pid_b[gb] = st_is_prims_r[3 + gb] && f_n_gt0_r[3 + gb] && (!h_v_r[3 + gb] || prim_ready);
		end
	endgenerate

	wire p_final_fast_0 = st_is_close_r[0] || in_rst_r[0] || (in_inst_ne_r[0] && (cnt_2 != 2'd0));
	wire p_final_fast_1 = st_is_close_r[4] || in_rst_r[2] || (in_inst_ne_r[2] && (cnt_3 != 2'd0));
	wire [22:0] f_wdata_0 = {p_rst_pid_0, p_final_fast_0, p_fl_0, p_fa_0, p_l_wr_0};
	wire [22:0] f_wdata_1 = {p_rst_pid_1, p_final_fast_1, p_fl_1, p_fa_1, p_l_wr_1};

	wire [3:0] f_mem_we_lo, f_mem_we_hi;
	generate
		for (gb = 0; gb < 4; gb = gb + 1) begin : g_fmem_we
			assign f_mem_we_lo[gb] = p_v_r[gb] && !f_n_ge32_r[gb] && (st_is_send_r[gb]   || st_is_close_r[gb])   && (f_wp_bank[gb] == gb[1:0]);
			assign f_mem_we_hi[gb] = p_v_r[gb] && !f_n_ge32_r[gb] && (st_is_send_r[4+gb] || st_is_close_r[4+gb]) && (f_wp_bank[gb] == gb[1:0]);
		end
	endgenerate
	wire [23:0] h_vtx_next = {pt2, pt1, pt0};

	integer fi;
	always @(posedge clk) begin
		for (fi = 0; fi < 8; fi = fi + 1) begin
			if (f_mem_we_lo[0] && (f_wp_lo[0] == fi[2:0])) f_mem_lo[fi]      <= f_wdata_0[8:0];
			if (f_mem_we_lo[1] && (f_wp_lo[1] == fi[2:0])) f_mem_lo[8  + fi] <= f_wdata_0[8:0];
			if (f_mem_we_lo[2] && (f_wp_lo[2] == fi[2:0])) f_mem_lo[16 + fi] <= f_wdata_1[8:0];
			if (f_mem_we_lo[3] && (f_wp_lo[3] == fi[2:0])) f_mem_lo[24 + fi] <= f_wdata_1[8:0];

			if (f_mem_we_hi[0] && (f_wp_hi[0] == fi[2:0])) f_mem_hi[fi]      <= f_wdata_0[22:9];
			if (f_mem_we_hi[1] && (f_wp_hi[1] == fi[2:0])) f_mem_hi[8  + fi] <= f_wdata_0[22:9];
			if (f_mem_we_hi[2] && (f_wp_hi[2] == fi[2:0])) f_mem_hi[16 + fi] <= f_wdata_1[22:9];
			if (f_mem_we_hi[3] && (f_wp_hi[3] == fi[2:0])) f_mem_hi[24 + fi] <= f_wdata_1[22:9];
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			ab_g  <= 8'd0;
			ab_sl <= 63'd0;
			vl_go <= 1'b0;
			sk0_v_r <= 16'd0;
			sk1_v_r <= 32'd0;
			sk0_idx <= 32'd0;
			sk0_inst <= 32'd0;
			sk0_rst <= 1'b0;
			sk0_last <= 1'b0;
			sk1_idx <= 32'd0;
			sk1_inst <= 32'd0;
			sk1_rst <= 1'b0;
			sk1_last <= 1'b0;
			in_v_r <= 16'd0;
			in_vidx <= 32'd0;
			in_inst <= 32'd0;
			in_rst_r <= 16'd0;
			in_last_r <= 4'd0;
			in_inst_ne_r <= 16'd0;
			st_is_idle  <= 1'b1;
			st_is_next_r  <= 8'd0;
			st_is_alloc_r <= 24'd0;
			st_is_send_r  <= 32'd0;
			st_is_close_r <= 16'd0;
			st_is_wait_r  <= 8'd0;
			st_is_go_r    <= 16'd0;
			st_is_prims_r <= 16'd0;
			st_is_prims_1_r <= 16'd0;
			vb_valid <= 1'b0;
			vb_valid_r <= 8'd0;
			vb_index <= 32'd0;
			vb_inst <= 32'd0;
			vb_lane <= 5'd0;
			vb_last <= 1'b0;
			cnt_0 <= 2'd0;
			cnt_1 <= 2'd0;
			cnt_2 <= 2'd0;
			cnt_3 <= 2'd0;
			cnt_4 <= 2'd0;
			cnt_5 <= 2'd0;
			cnt_6 <= 2'd0;
			cnt_7 <= 2'd0;
			g_emit_b <= 4'hF;
			par_r <= 4'd0;
			f_head_q <= 22'd0;
			fin_r <= 8'd0;
			a_idx <= 32'd0;
			a_inst <= 32'd0;
			b_idx <= 32'd0;
			b_inst <= 32'd0;
			cur_inst <= 32'd0;
			a_lane <= 5'd0;
			b_lane <= 5'd0;
			lane <= 6'd0;
			lane0_r <= 24'd0;
			lane_early_b <= 16'd0;
			lane_is31_r <= 1'b0;
			used <= 32'd0;
			u_add_v_r <= 4'd0;
			ptbase <= 8'd0;
			carry <= 2'd0;
			carry_z_r <= 32'hFFFFFFFF;
			sg_v <= 1'b0;
			sg_idx <= 32'd0;
			sg_inst <= 32'd0;
			sg_lane <= 5'd0;
			p_v_r <= 4'd0;
			for (fi = 0; fi < 8; fi = fi + 1)
				p_l_dec[fi] <= 15'd0;
			p_l_wr_0 <= 15'd0;
			p_l_wr_1 <= 15'd0;
			p_fa_0 <= 3'd0; p_fa_1 <= 3'd0;
			p_fl_0 <= 3'd0; p_fl_1 <= 3'd0;
			p_rst_pid_0 <= 1'b1; p_rst_pid_1 <= 1'b1;
			new_inst_pend <= 1'b1;
			prim_id_cnt <= 32'd0;
			pid_lo_all1_b <= 2'd0;
			f_head_q_rst_pid <= 4'd0;
			h_v_r <= 16'd0;
			h_vtx <= 24'd0;
			h_free <= 3'd0;
			for (fi = 0; fi < 4; fi = fi + 1) begin
				f_wp_lo[fi] <= 3'd0;
				f_wp_hi[fi] <= 3'd0;
				f_wp_bank[fi] <= 2'd0;
			end
			f_wp_c <= 5'd0;
			for (fi = 0; fi < 23; fi = fi + 1) begin
				f_rp_lo_half[fi] <= 4'd0;
				f_rp_hi_half[fi] <= 4'd0;
			end
			f_rp_top <= 23'd0;
			f_rp_c <= 5'd0;
			f_rp_inc_c <= 4'd0;
			f_n <= 6'd0;
			f_n_ge32_r <= 8'd0;
			f_n_is0_r <= 8'hFF;
			f_n_is1_r <= 8'd0;
			f_n_gt0_r <= 8'd0;
			vl_mask <= 32'd0;
		end else begin
			vl_go <= 1'b0;
			u_add_v_r <= {4{ce_p_emit_1}};

			/* Skid buffer sk0 / sk1 (16-bit CEs, nibble-sliced selects) */
			for (fi = 0; fi < 2; fi = fi + 1) begin
				if (ce_sk0_idx_b[fi]) begin
					sk0_idx[16*fi +: 4]      <= sel_sk0_idx_b[4*fi]     ? sk1_idx[16*fi +: 4]      : iv_index[16*fi +: 4];
					sk0_idx[16*fi + 4 +: 4]  <= sel_sk0_idx_b[4*fi + 1] ? sk1_idx[16*fi + 4 +: 4]  : iv_index[16*fi + 4 +: 4];
					sk0_idx[16*fi + 8 +: 4]  <= sel_sk0_idx_b[4*fi + 2] ? sk1_idx[16*fi + 8 +: 4]  : iv_index[16*fi + 8 +: 4];
					sk0_idx[16*fi + 12 +: 4] <= sel_sk0_idx_b[4*fi + 3] ? sk1_idx[16*fi + 12 +: 4] : iv_index[16*fi + 12 +: 4];
				end
				if (ce_sk0_inst_b[fi]) begin
					sk0_inst[16*fi +: 4]      <= sel_sk0_inst_b[4*fi]     ? sk1_inst[16*fi +: 4]      : iv_inst[16*fi +: 4];
					sk0_inst[16*fi + 4 +: 4]  <= sel_sk0_inst_b[4*fi + 1] ? sk1_inst[16*fi + 4 +: 4]  : iv_inst[16*fi + 4 +: 4];
					sk0_inst[16*fi + 8 +: 4]  <= sel_sk0_inst_b[4*fi + 2] ? sk1_inst[16*fi + 8 +: 4]  : iv_inst[16*fi + 8 +: 4];
					sk0_inst[16*fi + 12 +: 4] <= sel_sk0_inst_b[4*fi + 3] ? sk1_inst[16*fi + 12 +: 4] : iv_inst[16*fi + 12 +: 4];
				end
				if (ce_sk1_idx_b[fi])  sk1_idx[16*fi +: 16]  <= iv_index[16*fi +: 16];
				if (ce_sk1_inst_b[fi]) sk1_inst[16*fi +: 16] <= iv_inst[16*fi +: 16];
			end
			if (ce_sk0) begin
				sk0_rst  <= sel_sk0_meta ? sk1_rst  : iv_restart;
				sk0_last <= sel_sk0_meta ? sk1_last : iv_last;
			end
			if (ce_sk1) begin
				sk1_rst  <= iv_restart;
				sk1_last <= iv_last;
			end
			if ((sk0_v_r[8] && !in_v_r[8]) ? !sk1_v_r[24] : !sk0_v_r[8])
				sk0_v_r[7:0] <= {8{iv_valid}};
			else if (sk0_v_r[8] && !in_v_r[8] && sk1_v_r[24])
				sk0_v_r[7:0] <= 8'hFF;
			if ((sk0_v_r[9] && !in_v_r[9]) ? !sk1_v_r[25] : !sk0_v_r[9])
				sk0_v_r[15:8] <= {8{iv_valid}};
			else if (sk0_v_r[9] && !in_v_r[9] && sk1_v_r[25])
				sk0_v_r[15:8] <= 8'hFF;
			for (fi = 0; fi < 4; fi = fi + 1) begin : blk_sk1v
				if (sk0_v_r[2 + fi] && !in_v_r[2 + fi] && sk1_v_r[24 + fi])
					sk1_v_r[8*fi +: 8] <= 8'd0;
				else if (sk0_v_r[2 + fi] && in_v_r[2 + fi] && !sk1_v_r[24 + fi])
					sk1_v_r[8*fi +: 8] <= {8{iv_valid}};
			end

			/* Pre-added vertex stage in_* */
			for (fi = 0; fi < 4; fi = fi + 1) begin
				if (ce_in_idx_b[fi])  in_vidx[8*fi +: 8] <= v_off[8*fi +: 8];
				if (ce_in_inst_b[fi]) in_inst[8*fi +: 8] <= sk0_inst[8*fi +: 8];
			end
			if (ce_in_meta0) begin
				in_rst_r[7:0] <= {8{sk0_rst}};
				in_last_r     <= {4{sk0_last}};
			end
			if (ce_in_meta2)
				in_rst_r[15:8] <= {8{sk0_rst}};
			if (ce_in_meta1)
				in_inst_ne_r[7:0]  <= {8{sk_inst_ne}};
			if (ce_in_meta3)
				in_inst_ne_r[15:8] <= {8{sk_inst_ne}};
			if (in_v_r[8]) begin
				if (in_take_a) in_v_r[7:0] <= 8'd0;
			end else if (sk0_v_r[6]) begin
				in_v_r[7:0] <= 8'hFF;
			end
			if (in_v_r[9]) begin
				if (in_take_b) in_v_r[15:8] <= 8'd0;
			end else if (sk0_v_r[7]) begin
				in_v_r[15:8] <= 8'hFF;
			end

			/* Top-level datapath updates (nibble-sliced selects, byte-sliced CEs) */
			for (fi = 0; fi < 4; fi = fi + 1) begin
				if (ce_vb_idx_b[fi])  vb_index[8*fi +: 8] <= sg_idx[8*fi +: 8];
				if (ce_vb_inst_b[fi]) vb_inst[8*fi +: 8]  <= sg_inst[8*fi +: 8];
				if (ce_sg_idx_b[fi]) begin
					sg_idx[8*fi +: 4]     <= sel_cput_idx_b[2*fi]     ? (sel_l0_idx_b[2*fi]     ? b_idx[8*fi +: 4]      : a_idx[8*fi +: 4])      : in_vidx[8*fi +: 4];
					sg_idx[8*fi + 4 +: 4] <= sel_cput_idx_b[2*fi + 1] ? (sel_l0_idx_b[2*fi + 1] ? b_idx[8*fi + 4 +: 4]  : a_idx[8*fi + 4 +: 4])  : in_vidx[8*fi + 4 +: 4];
				end
				if (ce_sg_inst_b[fi]) begin
					sg_inst[8*fi +: 4]     <= sel_cput_inst_b[2*fi]     ? (sel_l0_inst_b[2*fi]     ? b_inst[8*fi +: 4]      : a_inst[8*fi +: 4])      : in_inst[8*fi +: 4];
					sg_inst[8*fi + 4 +: 4] <= sel_cput_inst_b[2*fi + 1] ? (sel_l0_inst_b[2*fi + 1] ? b_inst[8*fi + 4 +: 4]  : a_inst[8*fi + 4 +: 4])  : in_inst[8*fi + 4 +: 4];
				end
				if (ce_a_idx_b[fi]) begin
					a_idx[8*fi +: 4]     <= sel_gwa_idx_b[2*fi]     ? in_vidx[8*fi +: 4]      : b_idx[8*fi +: 4];
					a_idx[8*fi + 4 +: 4] <= sel_gwa_idx_b[2*fi + 1] ? in_vidx[8*fi + 4 +: 4]  : b_idx[8*fi + 4 +: 4];
				end
				if (ce_a_inst_b[fi]) begin
					a_inst[8*fi +: 4]     <= sel_gwa_inst_b[2*fi]     ? in_inst[8*fi +: 4]      : b_inst[8*fi +: 4];
					a_inst[8*fi + 4 +: 4] <= sel_gwa_inst_b[2*fi + 1] ? in_inst[8*fi + 4 +: 4]  : b_inst[8*fi + 4 +: 4];
				end
				if (ce_b_idx_b[fi])   b_idx[8*fi +: 8]    <= in_vidx[8*fi +: 8];
				if (ce_b_inst_b[fi])  b_inst[8*fi +: 8]   <= in_inst[8*fi +: 8];
				if (ce_cur_inst_b[fi])cur_inst[8*fi +: 8] <= in_inst[8*fi +: 8];
				if (ce_used_b[fi])    used[8*fi +: 8]     <= sel_used_clr_b[fi]  ? 8'd0 : (used[8*fi +: 8] | pl_used[8*fi +: 8]);
				if (ce_vlmask_b[fi])  vl_mask[8*fi +: 8]  <= used[8*fi +: 8];
			end
			if (ce_vb_all_0) begin
				vb_lane <= sg_lane;
				vb_last <= st_is_close_r[8];
			end

			for (fi = 0; fi < 3; fi = fi + 1) begin
				if (ce_hvtx_b[fi]) h_vtx[8*fi +: 8] <= h_vtx_next[8*fi +: 8];
			end

			for (fi = 0; fi < 8; fi = fi + 1) begin
				if (ce_pl_b[fi]) p_l_dec[fi] <= g_l_w;
			end
			if (ce_pl_b[8]) p_l_wr_0 <= g_l_w;
			if (ce_pl_b[9]) p_l_wr_1 <= g_l_w;
			if (ce_p_emit_0) begin
				p_fa_0 <= g_fa_w;
				p_fa_1 <= g_fa_w;
				p_fl_0 <= g_fl_w;
				p_fl_1 <= g_fl_w;
				p_rst_pid_0 <= new_inst_pend || in_inst_ne_r[0];
				p_rst_pid_1 <= new_inst_pend || in_inst_ne_r[0];
			end
			if (st_is_idle) begin
				new_inst_pend <= 1'b1;
			end else if (s_put_ctrl_0) begin
				if (ce_p_emit_0)
					new_inst_pend <= 1'b0;
				else if (in_inst_ne_r[0])
					new_inst_pend <= 1'b1;
			end

			if (ce_a_lane)       a_lane        <= st_is_close_r[10] ? 5'd0 : (g_wa_w ? L_a : b_lane);
			if (ce_b_lane)       b_lane        <= st_is_close_r[11] ? 5'd1 : L_b;

			if (ce_vb_all_0) begin
				vb_valid        <= st_is_close_r[8] ? 1'b1 : sg_v;
				vb_valid_r[3:0] <= {4{st_is_close_r[8] ? 1'b1 : sg_v}};
			end else if (vb_valid_r[0] && vb_ready) begin
				vb_valid        <= 1'b0;
				vb_valid_r[3:0] <= 4'd0;
			end
			if (ce_vb_all_1)
				vb_valid_r[7:4] <= {4{st_is_close_r[9] ? 1'b1 : sg_v}};
			else if (vb_valid_r[1] && vb_ready)
				vb_valid_r[7:4] <= 4'd0;

			if (st_is_close_r[12] && (!vb_valid_r[4] || vb_ready))
				sg_v <= 1'b0;
			else if (ce_step_b[1]) begin
				sg_v <= 1'b1;
				sg_lane <= L_sg;
			end

			if (st_is_alloc_r[5] && vl_gnt) begin
				ptbase <= vl_ptbase;
				carry <= cnt_2;
			end else if (ce_step_b[4] && c_put) begin
				carry <= carry_next;
			end
			if ((st_is_alloc_r[8] && vl_gnt) || (ce_step_b[2] && c_put))
				carry_z_r[10:0] <= {11{st_is_alloc_r[8] ? (cnt_2 == 2'd0) : (carry == 2'd1)}};
			if ((st_is_alloc_r[9] && vl_gnt) || (st_is_send_r[13] && (!vb_valid_r[5] || vb_ready) && !carry_z_r[13]))
				carry_z_r[21:11] <= {11{st_is_alloc_r[9] ? (cnt_3 == 2'd0) : (carry == 2'd1)}};
			if ((st_is_alloc_r[15] && vl_gnt) || (st_is_send_r[15] && (!vb_valid_r[5] || vb_ready) && !carry_z_r[15]))
				carry_z_r[31:22] <= {10{st_is_alloc_r[15] ? (cnt_4 == 2'd0) : (carry == 2'd1)}};

			if ((st_is_alloc_r[10] && vl_gnt) || ce_step_b[1]) begin
				lane <= st_is_alloc_r[10] ? 6'd0 : lane_next;
				lane_is31_r <= !st_is_alloc_r[10] && (lane == 6'd30);
				lane_early_b[7:0] <= {8{!st_is_alloc_r[10] && ((s_topo_3 == T_LINES && lane >= 6'd30) ||
					(s_topo_3 == T_TRIS && lane >= 6'd29))}};
			end
			if ((st_is_alloc_r[11] && vl_gnt) || ce_step_b[2])
				lane0_r[11:0] <= {12{!st_is_alloc_r[11] && lane_next[0]}};
			if ((st_is_alloc_r[12] && vl_gnt) || ce_step_b[3])
				lane0_r[23:12] <= {12{!st_is_alloc_r[12] && lane_next[0]}};
			if ((st_is_alloc_r[17] && vl_gnt) || ce_step_b[4])
				lane_early_b[15:8] <= {8{!st_is_alloc_r[17] && ((s_topo_2 == T_LINES && lane >= 6'd30) ||
					(s_topo_2 == T_TRIS && lane >= 6'd29))}};

			if (p_push_b[1])
				f_wp_c <= f_wp_next;
			if (p_push_b[2]) begin
				for (fi = 0; fi < 4; fi = fi + 1)
					f_wp_lo[fi] <= f_wp_next[2:0];
			end
			if (p_push_b[3]) begin
				for (fi = 0; fi < 4; fi = fi + 1)
					f_wp_hi[fi] <= f_wp_next[2:0];
			end
			if (p_push_b[4]) begin
				for (fi = 0; fi < 4; fi = fi + 1)
					f_wp_bank[fi] <= f_wp_next[4:3];
			end
			if (ce_fn_0) begin : blk_fn0
				reg [5:0] fn_nxt;
				fn_nxt = st_is_prims_1_r[3] ? f_n_dec : f_n_inc;
				f_n <= fn_nxt;
				f_n_ge32_r[3:0] <= {4{fn_nxt[5]}};
				f_n_is0_r[3:0]  <= {4{st_is_prims_1_r[3] ? (f_n == 6'd1) : (f_n == 6'd63)}};
			end
			if (ce_fn_1) begin : blk_fn1
				reg [5:0] fn_nxt;
				fn_nxt = st_is_prims_1_r[4] ? f_n_dec : f_n_inc;
				f_n_ge32_r[7:4] <= {4{fn_nxt[5]}};
				f_n_is0_r[7:4]  <= {4{st_is_prims_1_r[4] ? (f_n == 6'd1) : (f_n == 6'd63)}};
				f_n_is1_r[3:0]  <= {4{st_is_prims_1_r[4] ? (f_n == 6'd2) : (f_n == 6'd0)}};
			end
			if (ce_fn_2) begin : blk_fn2
				f_n_is1_r[7:4]  <= {4{st_is_prims_1_r[5] ? (f_n == 6'd2) : (f_n == 6'd0)}};
				f_n_gt0_r       <= {8{st_is_prims_1_r[5] ? (f_n != 6'd1) : (f_n != 6'd63)}};
			end

			if (seg_end || (st_is_close && vfree))
				p_v_r <= 4'd0;
			else if (ce_p_emit_1)
				p_v_r <= 4'hF;

			if (we_topo && !cnt_clr_w && !s_put_ctrl)
				g_emit_b <= {4{emit_of(st_wdata[2:0], cnt_2)}};

			if (cnt_clr_0) begin
				cnt_0 <= 2'd0;
				cnt_1 <= 2'd0;
				cnt_2 <= 2'd0;
				cnt_3 <= 2'd0;
			end else if (s_put_ctrl_0) begin
				cnt_0 <= g_cnt;
				cnt_1 <= g_cnt;
				cnt_2 <= g_cnt;
				cnt_3 <= g_cnt;
			end
			if (cnt_clr_2) begin
				cnt_4 <= 2'd0;
				cnt_5 <= 2'd0;
				cnt_6 <= 2'd0;
				cnt_7 <= 2'd0;
			end else if (s_put_ctrl_4) begin
				cnt_4 <= g_cnt;
				cnt_5 <= g_cnt;
				cnt_6 <= g_cnt;
				cnt_7 <= g_cnt;
			end
			if (cnt_clr_1) begin
				g_emit_b <= {4{emit_of(s_topo_2, 2'd0)}};
				par_r <= 4'd0;
			end else if (s_put_ctrl_1) begin
				g_emit_b <= {4{g_emit_put}};
				if (s_topo_1 == T_STRIP && cnt_1 == 2'd2)
					par_r <= {4{!par}};
			end

			fin_r <= {8{(st_is_next_r[3] && in_v_r[3] && in_rst_r[3] && in_last_r[3]) ||
			            (st_is_send_r[15] && ((st_is_send_r[15] && (!vb_valid_r[5] || vb_ready) && carry_z_r[15] && in_v_r[15] && in_rst_r[15]) || s_put_ctrl_1) && in_last_r[3]) ||
			            (fin_r[7] && !(st_is_prims_r[8] && (f_n == 6'd0) && (!h_v_r[15] || h_take_2)))}};

			/* One-hot state transitions (independent if blocks, fanout <= 16) */
			if (st_is_idle && in_v) begin
				st_is_idle   <= 1'b0;
				st_is_next_r <= 8'hFF;
			end
			if (st_is_next && in_v) begin
				if (in_rst || (in_inst_ne && cnt_2 != 2'd0)) begin
					if (in_rst && in_last_r[0]) begin
						st_is_next_r <= 8'd0;
						st_is_prims_r[7:0] <= 8'hFF;
						st_is_prims_1_r[7:0] <= 8'hFF;
					end
				end else begin
					st_is_next_r <= 8'd0;
					st_is_alloc_r[7:0] <= 8'hFF;
				end
			end
			if (st_is_next_r[4] && in_v_r[4]) begin
				if (in_rst_r[4] || (in_inst_ne_r[4] && cnt_2 != 2'd0)) begin
					if (in_rst_r[4] && in_last_r[0]) begin
						st_is_prims_r[15:8]   <= 8'hFF;
						st_is_prims_1_r[15:8] <= 8'hFF;
					end
				end else begin
					st_is_alloc_r[15:8] <= 8'hFF;
				end
			end
			if (st_is_next_r[5] && in_v_r[5] && !(in_rst_r[5] || (in_inst_ne_r[5] && cnt_2 != 2'd0)))
				st_is_alloc_r[23:16] <= 8'hFF;

			if (st_is_alloc_r[6] && vl_gnt)
				st_is_alloc_r[11:0]  <= 12'd0;
			if (st_is_alloc_r[7] && vl_gnt)
				st_is_alloc_r[23:12] <= 12'd0;
			if (st_is_alloc_r[13] && vl_gnt)
				st_is_send_r[10:0]   <= 11'h7FF;
			if (st_is_alloc_r[14] && vl_gnt)
				st_is_send_r[21:11]  <= 11'h7FF;
			if (st_is_alloc_r[19] && vl_gnt)
				st_is_send_r[31:22]  <= 10'h3FF;

			if (st_is_send_r[10]) begin
				if ((st_is_send_r[10] && (!vb_valid_r[6] || vb_ready) && carry_z_r[10] && in_v_r[12] && in_rst_r[10] && in_last_r[1]) ||
				    (st_is_send_r[10] && (!vb_valid_r[6] || vb_ready) && carry_z_r[10] && in_v_r[12] && !in_rst_r[10] && lane_early_b[10] && (cnt_1 == 2'd0)) ||
				    (s_put_ctrl_2 && (in_last_r[1] || lane_is31_r)))
					st_is_send_r[7:0] <= 8'd0;
			end
			if (st_is_send_r[11]) begin
				if ((st_is_send_r[11] && (!vb_valid_r[7] || vb_ready) && carry_z_r[11] && in_v_r[13] && in_rst_r[11] && in_last_r[2]) ||
				    (st_is_send_r[11] && (!vb_valid_r[7] || vb_ready) && carry_z_r[11] && in_v_r[13] && !in_rst_r[11] && lane_early_b[11] && (cnt_1 == 2'd0)) ||
				    (s_put_ctrl_3 && (in_last_r[2] || lane_is31_r)))
					st_is_send_r[15:8] <= 8'd0;
			end
			if (st_is_send_r[15]) begin
				if ((st_is_send_r[15] && (!vb_valid_r[5] || vb_ready) && carry_z_r[15] && in_v_r[14] && in_rst_r[15] && in_last_r[3]) ||
				    (st_is_send_r[15] && (!vb_valid_r[5] || vb_ready) && carry_z_r[15] && in_v_r[14] && !in_rst_r[15] && lane_early_b[15] && (cnt_3 == 2'd0)) ||
				    (s_put_ctrl_4 && (in_last_r[3] || lane_is31_r))) begin
					st_is_send_r[23:16] <= 8'd0;
				end
			end
			if (st_is_send_r[24]) begin
				if ((st_is_send_r[24] && (!vb_valid_r[4] || vb_ready) && carry_z_r[24] && in_v_r[15] && in_rst_r[14] && in_last_r[3]) ||
				    (st_is_send_r[24] && (!vb_valid_r[4] || vb_ready) && carry_z_r[24] && in_v_r[15] && !in_rst_r[14] && lane_early_b[14] && (cnt_4 == 2'd0)) ||
				    (s_put_ctrl_4 && (in_last_r[3] || lane_is31_r))) begin
					st_is_send_r[31:24] <= 8'd0;
				end
			end
			if (st_is_send_r[18]) begin
				if ((st_is_send_r[18] && (!vb_valid_r[2] || vb_ready) && carry_z_r[18] && in_v_r[12] && in_rst_r[10] && in_last_r[1]) ||
				    (st_is_send_r[18] && (!vb_valid_r[2] || vb_ready) && carry_z_r[18] && in_v_r[12] && !in_rst_r[10] && lane_early_b[10] && (cnt_1 == 2'd0)) ||
				    (s_put_ctrl_2 && (in_last_r[1] || lane_is31_r))) begin
					st_is_close_r[7:0] <= 8'hFF;
				end
			end
			if (st_is_send_r[19]) begin
				if ((st_is_send_r[19] && (!vb_valid_r[3] || vb_ready) && carry_z_r[19] && in_v_r[13] && in_rst_r[11] && in_last_r[2]) ||
				    (st_is_send_r[19] && (!vb_valid_r[3] || vb_ready) && carry_z_r[19] && in_v_r[13] && !in_rst_r[11] && lane_early_b[11] && (cnt_1 == 2'd0)) ||
				    (s_put_ctrl_3 && (in_last_r[2] || lane_is31_r))) begin
					st_is_close_r[15:8] <= 8'hFF;
				end
			end

			if (st_is_close_r[6] && (!vb_valid_r[2] || vb_ready)) begin
				st_is_close_r[7:0] <= 8'd0;
				st_is_wait_r       <= 8'hFF;
			end
			if (st_is_close_r[7] && (!vb_valid_r[3] || vb_ready))
				st_is_close_r[15:8] <= 8'd0;
			if (st_is_wait_r[4] && conv_done) begin
				vl_go <= 1'b1;
				st_is_wait_r <= 8'd0;
			end
			if (st_is_wait_r[5] && conv_done)
				st_is_go_r[7:0]  <= 8'hFF;
			if (st_is_wait_r[6] && conv_done)
				st_is_go_r[15:8] <= 8'hFF;

			if (fhd_ld_lo) f_head_q[10:0]  <= f_mem_rdata[10:0];
			if (fhd_ld_hi) begin
				f_head_q[21:11]  <= f_mem_rdata[21:11];
				f_head_q_rst_pid <= {4{f_mem_rdata[22]}};
			end
			if (fhd_ld_rp_b[23]) begin
				f_rp_c     <= f_rp_next_0;
				f_rp_inc_c <= {f_rp_next_0[1], f_rp_next_0[2], f_rp_next_0[3], f_rp_next_0[4]};
			end
			for (fi = 0; fi < 23; fi = fi + 1) begin
				if (fhd_ld_rp_b[fi]) begin : blk_rprd
					reg [4:0] rn;
					rn = (fi < 6) ? f_rp_next_0 : (fi < 12) ? f_rp_next_1 : (fi < 18) ? f_rp_next_2 : f_rp_next_3;
					f_rp_lo_half[fi] <= rn[3:0];
					f_rp_hi_half[fi] <= rn[3:0];
					f_rp_top[fi]     <= rn[4];
				end
			end
			if (st_is_go_r[7])
				st_is_go_r[7:0] <= 8'd0;
			if (st_is_go_r[8])
				st_is_go_r[15:8] <= 8'd0;
			if (st_is_go_r[9])
				st_is_prims_r[7:0] <= 8'hFF;
			if (st_is_go_r[10])
				st_is_prims_r[15:8] <= 8'hFF;
			if (st_is_go_r[11])
				st_is_prims_1_r[7:0] <= 8'hFF;
			if (st_is_go_r[12])
				st_is_prims_1_r[15:8] <= 8'hFF;

			if (st_is_prims_r[9]) begin
				if (f_n_gt0_r[0] && (!h_v_r[11] || h_take_0)) begin
					h_v_r[7:0] <= 8'hFF;
					h_free     <= f_top[17:15];
				end else if (h_take_0) begin
					h_v_r[7:0] <= 8'd0;
				end
			end
			if (st_is_prims_r[10]) begin
				if (f_n_gt0_r[1] && (!h_v_r[12] || h_take_1))
					h_v_r[15:8] <= 8'hFF;
				else if (h_take_1)
					h_v_r[15:8] <= 8'd0;
			end
			if (st_is_prims_r[11] && f_n_is0_r[0] && (!fin_r[6] || (!h_v_r[13] || h_take_2)))
				st_is_prims_r[7:0]   <= 8'd0;
			if (st_is_prims_r[14] && f_n_is0_r[3] && (!fin_r[4] || (!h_v_r[14] || h_take_0)))
				st_is_prims_1_r[7:0] <= 8'd0;
			if (st_is_prims_r[12] && f_n_is0_r[1] && (!fin_r[7] || (!h_v_r[14] || h_take_1)))
				st_is_prims_r[15:8]   <= 8'd0;
			if (st_is_prims_r[15] && f_n_is0_r[4] && (!fin_r[5] || (!h_v_r[15] || h_take_2)))
				st_is_prims_1_r[15:8] <= 8'd0;
			if (st_is_prims_r[13] && f_n_is0_r[2]) begin
				if (!fin_r[6])
					st_is_next_r <= 8'hFF;
				else if (!h_v_r[15] || h_take_2)
					st_is_idle   <= 1'b1;
			end

			if (ce_pid_b[0]) begin
				prim_id_cnt[7:0] <= f_head_q_rst_pid[0] ? 8'd0 : prim_id_lo_next[7:0];
				pid_lo_all1_b    <= {2{!f_head_q_rst_pid[0] && (prim_id_cnt[15:0] == 16'hFFFE)}};
			end
			if (ce_pid_b[1])
				prim_id_cnt[15:8] <= f_head_q_rst_pid[1] ? 8'd0 : prim_id_lo_next[15:8];
			if (ce_pid_b[2])
				prim_id_cnt[23:16] <= f_head_q_rst_pid[2] ? 8'd0 : (pid_lo_all1_b[0] ? prim_id_hi_next[7:0] : prim_id_cnt[23:16]);
			if (ce_pid_b[3])
				prim_id_cnt[31:24] <= f_head_q_rst_pid[3] ? 8'd0 : (pid_lo_all1_b[1] ? prim_id_hi_next[15:8] : prim_id_cnt[31:24]);

			/* 2-level registered sess_abort tree & fanout-capped clears (<= 14 FFs per ab_sl bit) */
			ab_g <= {8{sess_abort}};
			for (fi = 0; fi < 63; fi = fi + 1)
				ab_sl[fi] <= ab_g[fi / 8];

			if (ab_sl[1])  sk0_v_r[7:0]        <= 8'd0;
			if (ab_sl[2])  sk0_v_r[15:8]       <= 8'd0;
			if (ab_sl[3])  sk1_v_r[10:0]       <= 11'd0;
			if (ab_sl[4])  sk1_v_r[21:11]      <= 11'd0;
			if (ab_sl[5])  sk1_v_r[31:22]      <= 10'd0;
			if (ab_sl[6])  in_v_r[7:0]         <= 8'd0;
			if (ab_sl[7])  in_v_r[15:8]        <= 8'd0;
			if (ab_sl[8]) begin
				vl_go        <= 1'b0;
				st_is_idle   <= 1'b1;
				st_is_next_r <= 8'd0;
			end
			if (ab_sl[9])  st_is_alloc_r[11:0]  <= 12'd0;
			if (ab_sl[10]) st_is_alloc_r[23:12] <= 12'd0;
			if (ab_sl[11]) st_is_send_r[10:0]   <= 11'd0;
			if (ab_sl[12]) st_is_send_r[21:11]  <= 11'd0;
			if (ab_sl[13]) st_is_send_r[31:22]  <= 10'd0;
			if (ab_sl[14]) st_is_close_r[7:0]   <= 8'd0;
			if (ab_sl[15]) st_is_close_r[15:8]  <= 8'd0;
			if (ab_sl[16]) st_is_wait_r         <= 8'd0;
			if (ab_sl[17]) st_is_go_r[7:0]      <= 8'd0;
			if (ab_sl[18]) st_is_go_r[15:8]     <= 8'd0;
			if (ab_sl[19]) st_is_prims_r[7:0]   <= 8'd0;
			if (ab_sl[20]) st_is_prims_r[15:8]  <= 8'd0;
			if (ab_sl[21]) st_is_prims_1_r[7:0] <= 8'd0;
			if (ab_sl[22]) st_is_prims_1_r[15:8] <= 8'd0;
			if (ab_sl[23]) begin
				vb_valid   <= 1'b0;
				vb_valid_r <= 8'd0;
			end
			if (ab_sl[24]) begin
				cnt_0    <= 2'd0; cnt_1 <= 2'd0; cnt_2 <= 2'd0; cnt_3 <= 2'd0;
				g_emit_b <= {4{emit_of(s_topo_2, 2'd0)}};
			end
			if (ab_sl[25]) begin
				cnt_4 <= 2'd0; cnt_5 <= 2'd0; cnt_6 <= 2'd0; cnt_7 <= 2'd0;
				par_r <= 4'd0;
			end
			if (ab_sl[26]) begin
				fin_r     <= 8'd0;
				u_add_v_r <= 4'd0;
			end
			if (ab_sl[27]) begin
				carry         <= 2'd0;
				sg_v          <= 1'b0;
				p_v_r         <= 4'd0;
				p_rst_pid_0   <= 1'b1;
				p_rst_pid_1   <= 1'b1;
				new_inst_pend <= 1'b1;
				pid_lo_all1_b <= 2'd0;
			end
			if (ab_sl[28]) carry_z_r[10:0]      <= 11'h7FF;
			if (ab_sl[29]) carry_z_r[21:11]     <= 11'h7FF;
			if (ab_sl[30]) carry_z_r[31:22]     <= 10'h3FF;
			if (ab_sl[31]) prim_id_cnt[7:0]     <= 8'd0;
			if (ab_sl[32]) prim_id_cnt[15:8]    <= 8'd0;
			if (ab_sl[33]) prim_id_cnt[23:16]   <= 8'd0;
			if (ab_sl[34]) prim_id_cnt[31:24]   <= 8'd0;
			if (ab_sl[35]) h_v_r[7:0]           <= 8'd0;
			if (ab_sl[36]) h_v_r[15:8]          <= 8'd0;
			if (ab_sl[37]) begin
				for (fi = 0; fi < 4; fi = fi + 1)
					f_wp_lo[fi] <= 3'd0;
			end
			if (ab_sl[38]) begin
				for (fi = 0; fi < 4; fi = fi + 1)
					f_wp_hi[fi] <= 3'd0;
			end
			if (ab_sl[39]) begin
				for (fi = 0; fi < 4; fi = fi + 1)
					f_wp_bank[fi] <= 2'd0;
				f_wp_c <= 5'd0;
			end
			for (fi = 0; fi < 23; fi = fi + 1) begin
				if (ab_sl[40 + (fi / 3)]) f_rp_lo_half[fi] <= 4'd0;
				if (ab_sl[48 + (fi / 3)]) f_rp_hi_half[fi] <= 4'd0;
			end
			if (ab_sl[56]) f_rp_top[11:0]  <= 12'd0;
			if (ab_sl[57]) f_rp_top[22:12] <= 11'd0;
			if (ab_sl[58]) begin
				f_rp_c     <= 5'd0;
				f_rp_inc_c <= 4'd0;
			end
			if (ab_sl[59]) begin
				f_n        <= 6'd0;
				f_n_ge32_r <= 8'd0;
			end
			if (ab_sl[60]) f_n_is0_r <= 8'hFF;
			if (ab_sl[61]) f_n_is1_r <= 8'd0;
			if (ab_sl[62]) f_n_gt0_r <= 8'd0;
		end
	end

	wire unused_ok = &{1'b0, lane[5], vo_co_unused, pid_lo_co_unused, pid_hi_co_unused,
		fni_co_unused, fnd_bo_unused, ln_co_unused, cy_bo_unused,
		p0_co_unused, p1_co_unused, p2_co_unused};
endmodule

`default_nettype wire
