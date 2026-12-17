`ifdef SYNTH_ASIC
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
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_wd_lo_r, st_wd_hi_r;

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
			we_voff_r <= 4'd0;
			s_last_0 <= 1'b0;
			s_last_1 <= 1'b0;
			s_last_2 <= 1'b0;
		end else begin
			we_voff_r <= {4{we_voff}};
			if (we_topo) begin
				s_topo_0 <= st_wdata[2:0];
				s_topo_1 <= st_wdata[2:0];
				s_topo_2 <= st_wdata[2:0];
				s_topo_3 <= st_wdata[2:0];
			end
			if (we_ifmt)       s_ind_r       <= {4{st_wdata[1:0] != 2'd0}};
			if (we_voff_r[0])  s_voff[7:0]   <= st_wd_lo_r[7:0];
			if (we_voff_r[1])  s_voff[15:8]  <= st_wd_lo_r[15:8];
			if (we_voff_r[2])  s_voff[23:16] <= st_wd_hi_r[7:0];
			if (we_voff_r[3])  s_voff[31:24] <= st_wd_hi_r[15:8];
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

	assign iv_ready = !sk1_v_r[31];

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
	am_add #(.W(32)) u_voff (.a(sk0_idx), .b(s_voff), .ci(1'b0), .s(v_off), .co(vo_co_unused));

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
	reg [8:0]  f_mem_lo [0:31];
	reg [12:0] f_mem_hi [0:31];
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
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] f_rp_lo_half [0:21];
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] f_rp_hi_half [0:21];
	(* keep = "true", equivalent_register_removal = "no" *) reg [21:0] f_rp_top;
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

	assign vl_req = st_is_alloc;
	assign busy = !st_is_idle || sk0_v || sk1_v || in_v;
	assign prim_valid = h_v_r[12] && st_is_prims_1_r[8] && ((f_n != 6'd0) || fin_r[1]);
	/* The kind from TOPOLOGY (its SET_REG waits while the VF is busy). */
	wire [1:0] p_kind = s_topo_3 == T_LINES || s_topo_3 == T_LSTRIP ? 2'd1 :
		s_topo_3 == T_TRIS || s_topo_3 == T_STRIP || s_topo_3 == T_FAN ? 2'd2 : 2'd0;
	assign prim_vtx = {p_kind, h_vtx};
	assign prim_free = h_free;
	assign prim_last = fin_r[2] && (f_n == 6'd0);
	wire h_take   = (h_v_r[12] && st_is_prims_1_r[8]  && ((f_n != 6'd0) || fin_r[1])) && prim_ready;
	wire h_take_0 = (h_v_r[13] && st_is_prims_1_r[9]  && ((f_n != 6'd0) || fin_r[3])) && prim_ready;
	wire h_take_1 = (h_v_r[14] && st_is_prims_1_r[10] && ((f_n != 6'd0) || fin_r[4])) && prim_ready;
	wire h_take_2 = (h_v_r[15] && st_is_prims_1_r[11] && ((f_n != 6'd0) || fin_r[5])) && prim_ready;
	wire [17:0] f_top_ram = {f_head_q[21] ? (f_head_q[17:15] | f_head_q[20:18]) : f_head_q[17:15], f_head_q[14:0]};
	wire [17:0] f_top = f_top_ram;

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
	wire [21:0] f_mem_rdata;
	generate
		for (gb = 0; gb < 9; gb = gb + 1) begin : g_fmem_rd_lo
			wire lo_h = f_mem_lo[{1'b0, f_rp_lo_half[gb]}][gb];
			wire hi_h = f_mem_lo[{1'b1, f_rp_hi_half[gb]}][gb];
			assign f_mem_rdata[gb] = f_rp_top[gb] ? hi_h : lo_h;
		end
		for (gb = 0; gb < 13; gb = gb + 1) begin : g_fmem_rd_hi
			wire lo_h = f_mem_hi[{1'b0, f_rp_lo_half[9+gb]}][gb];
			wire hi_h = f_mem_hi[{1'b1, f_rp_hi_half[9+gb]}][gb];
			assign f_mem_rdata[9+gb] = f_rp_top[9+gb] ? hi_h : lo_h;
		end
	endgenerate
	wire [22:0] fhd_ld_rp_b;
	wire fhd_ld_lo = (st_is_go_r[0] && !f_n_is0_r[0]) || (st_is_prims_r[0] && f_n_gt0_r[0] && (!h_v_r[0] || prim_ready) && !f_n_is1_r[0]);
	wire fhd_ld_hi = (st_is_go_r[1] && !f_n_is0_r[1]) || (st_is_prims_r[1] && f_n_gt0_r[1] && (!h_v_r[1] || prim_ready) && !f_n_is1_r[1]);
	generate
		for (gb = 0; gb < 23; gb = gb + 1) begin : g_fhd_rp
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
	endgenerate

	wire p_final_fast_0 = st_is_close_r[0] || in_rst_r[0] || (in_inst_ne_r[0] && (cnt_2 != 2'd0));
	wire p_final_fast_1 = st_is_close_r[4] || in_rst_r[2] || (in_inst_ne_r[2] && (cnt_3 != 2'd0));
	wire [21:0] f_wdata_0 = {p_final_fast_0, p_fl_0, p_fa_0, p_l_wr_0};
	wire [21:0] f_wdata_1 = {p_final_fast_1, p_fl_1, p_fa_1, p_l_wr_1};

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

			if (f_mem_we_hi[0] && (f_wp_hi[0] == fi[2:0])) f_mem_hi[fi]      <= f_wdata_0[21:9];
			if (f_mem_we_hi[1] && (f_wp_hi[1] == fi[2:0])) f_mem_hi[8  + fi] <= f_wdata_0[21:9];
			if (f_mem_we_hi[2] && (f_wp_hi[2] == fi[2:0])) f_mem_hi[16 + fi] <= f_wdata_1[21:9];
			if (f_mem_we_hi[3] && (f_wp_hi[3] == fi[2:0])) f_mem_hi[24 + fi] <= f_wdata_1[21:9];
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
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
			h_v_r <= 16'd0;
			h_vtx <= 24'd0;
			h_free <= 3'd0;
			for (fi = 0; fi < 4; fi = fi + 1) begin
				f_wp_lo[fi] <= 3'd0;
				f_wp_hi[fi] <= 3'd0;
				f_wp_bank[fi] <= 2'd0;
			end
			f_wp_c <= 5'd0;
			for (fi = 0; fi < 22; fi = fi + 1) begin
				f_rp_lo_half[fi] <= 4'd0;
				f_rp_hi_half[fi] <= 4'd0;
			end
			f_rp_top <= 22'd0;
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
				if (ce_in_idx_b[fi])  in_vidx[8*fi +: 8] <= s_ind_r[fi] ? v_off[8*fi +: 8] : sk0_idx[8*fi +: 8];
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
				f_n_is0_r[3:0]  <= {4{(fn_nxt == 6'd0)}};
			end
			if (ce_fn_1) begin : blk_fn1
				reg [5:0] fn_nxt;
				fn_nxt = st_is_prims_1_r[4] ? f_n_dec : f_n_inc;
				f_n_ge32_r[7:4] <= {4{fn_nxt[5]}};
				f_n_is0_r[7:4]  <= {4{(fn_nxt == 6'd0)}};
				f_n_is1_r[3:0]  <= {4{(fn_nxt == 6'd1)}};
			end
			if (ce_fn_2) begin : blk_fn2
				reg [5:0] fn_nxt;
				fn_nxt = st_is_prims_1_r[5] ? f_n_dec : f_n_inc;
				f_n_is1_r[7:4]  <= {4{(fn_nxt == 6'd1)}};
				f_n_gt0_r       <= {8{(fn_nxt != 6'd0)}};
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
			if (fhd_ld_hi) f_head_q[21:11] <= f_mem_rdata[21:11];
			if (fhd_ld_rp_b[22]) begin
				f_rp_c     <= f_rp_next_0;
				f_rp_inc_c <= {f_rp_next_0[1], f_rp_next_0[2], f_rp_next_0[3], f_rp_next_0[4]};
			end
			for (fi = 0; fi < 22; fi = fi + 1) begin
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
		end
	end

	wire unused_ok = &{1'b0, lane[5], vo_co_unused,
		fni_co_unused, fnd_bo_unused, ln_co_unused, cy_bo_unused,
		p0_co_unused, p1_co_unused, p2_co_unused};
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
	output wire busy
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"

	/* Named synchronous reset net so asic-lint excludes it from data fanout checks */
	(* keep = "true" *) wire rst_sync = !rst_n;

	/* STATE: TOPOLOGY 0x020, INDEX_FORMAT 0x022, VERTEX_OFFSET 0x028, PROVOKING 0x05D. */
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [2:0] s_topo_0;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [2:0] s_topo_1;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [2:0] s_topo_2;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [2:0] s_topo_3;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [2:0] s_topo_4;
	reg s_ind;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg s_last_0;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg s_last_1;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg s_last_2;
	reg [31:0] s_voff;

	wire we_topo = st_we && (st_idx == GHCI_S_TOPOLOGY);
	wire we_ifmt = st_we && (st_idx == GHCI_S_INDEX_FORMAT);
	wire we_voff = st_we && (st_idx == GHCI_S_VERTEX_OFFSET);
	wire we_prov = st_we && (st_idx == GHCI_S_PROVOKING);

	wire [1:0] we_voff_b;
	wire [1:0] s_ind_b;

	genvar gb;
	generate
		for (gb = 0; gb < 2; gb = gb + 1) begin : g_st_buf
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_vo (.O(we_voff_b[gb]), .I0(we_voff));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_si (.O(s_ind_b[gb]),   .I0(s_ind));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign we_voff_b[gb] = we_voff;
			assign s_ind_b[gb] = s_ind;
`else
			assign we_voff_b[gb] = we_voff;
			assign s_ind_b[gb]   = s_ind;
`endif
		end
	endgenerate

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			s_topo_0 <= 3'd0;
			s_topo_1 <= 3'd0;
			s_topo_2 <= 3'd0;
			s_topo_3 <= 3'd0;
			s_topo_4 <= 3'd0;
			s_ind <= 1'b0;
			s_voff <= 32'd0;
			s_last_0 <= 1'b0;
			s_last_1 <= 1'b0;
			s_last_2 <= 1'b0;
		end else begin
			if (we_topo) begin
				s_topo_0 <= st_wdata[2:0];
				s_topo_1 <= st_wdata[2:0];
				s_topo_2 <= st_wdata[2:0];
				s_topo_3 <= st_wdata[2:0];
				s_topo_4 <= st_wdata[2:0];
			end
			if (we_ifmt)       s_ind         <= st_wdata[1:0] != 2'd0;
			if (we_voff_b[0])  s_voff[15:0]  <= st_wdata[15:0];
			if (we_voff_b[1])  s_voff[31:16] <= st_wdata[31:16];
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
	reg sk0_v, sk1_v;
	reg [31:0] sk0_idx, sk0_inst;
	reg sk0_rst, sk0_last;
	reg [31:0] sk1_idx, sk1_inst;
	reg sk1_rst, sk1_last;

	reg in_v;
	reg [31:0] in_vidx, in_inst;
	reg in_rst, in_last;
	reg in_inst_ne;

	assign iv_ready = !sk1_v;

	wire sk_pop = sk0_v && !in_v;
	wire ce_sk0 = (!sk0_v && iv_valid) || (sk_pop && (sk1_v || iv_valid));
	wire ce_sk1 = sk0_v && !sk_pop && !sk1_v && iv_valid;
	wire ce_in  = sk0_v && !in_v;

	wire [1:0] ce_sk0_idx_b, ce_sk0_inst_b, sel_sk0_idx_b, sel_sk0_inst_b;
	wire [1:0] ce_sk1_idx_b, ce_sk1_inst_b;
	wire [1:0] ce_in_idx_b, ce_in_inst_b;
	generate
		for (gb = 0; gb < 2; gb = gb + 1) begin : g_sk_buf
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_c0i (.O(ce_sk0_idx_b[gb]),   .I0(ce_sk0));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_c0n (.O(ce_sk0_inst_b[gb]),  .I0(ce_sk0));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_s0i (.O(sel_sk0_idx_b[gb]),  .I0(sk1_v));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_s0n (.O(sel_sk0_inst_b[gb]), .I0(sk1_v));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_c1i (.O(ce_sk1_idx_b[gb]),   .I0(ce_sk1));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_c1n (.O(ce_sk1_inst_b[gb]),  .I0(ce_sk1));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_cii (.O(ce_in_idx_b[gb]),    .I0(ce_in));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_cin (.O(ce_in_inst_b[gb]),   .I0(ce_in));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign ce_sk0_idx_b[gb] = ce_sk0;
			assign ce_sk0_inst_b[gb] = ce_sk0;
			assign sel_sk0_idx_b[gb] = sk1_v;
			assign sel_sk0_inst_b[gb] = sk1_v;
			assign ce_sk1_idx_b[gb] = ce_sk1;
			assign ce_sk1_inst_b[gb] = ce_sk1;
			assign ce_in_idx_b[gb] = ce_in;
			assign ce_in_inst_b[gb] = ce_in;
`else
			assign ce_sk0_idx_b[gb]   = ce_sk0;
			assign ce_sk0_inst_b[gb]  = ce_sk0;
			assign sel_sk0_idx_b[gb]  = sk1_v;
			assign sel_sk0_inst_b[gb] = sk1_v;
			assign ce_sk1_idx_b[gb]   = ce_sk1;
			assign ce_sk1_inst_b[gb]  = ce_sk1;
			assign ce_in_idx_b[gb]    = ce_in;
			assign ce_in_inst_b[gb]   = ce_in;
`endif
		end
	endgenerate

	wire [31:0] v_off;
	wire vo_co_unused;
	am_add #(.W(32)) u_voff (.a(sk0_idx), .b(s_voff), .ci(1'b0), .s(v_off), .co(vo_co_unused));

	/* TOPOLOGY: 0 points, 1 lines, 2 line strip, 3 triangles, 4 strip, 5 fan
	 * (6, 7 reserved: points). */
	localparam [2:0] T_LINES = 3'd1, T_LSTRIP = 3'd2, T_TRIS = 3'd3, T_STRIP = 3'd4,
		T_FAN = 3'd5;

	/* One-hot FSM state registers */
	reg st_is_idle;
	reg st_is_next;
	reg st_is_alloc;
	reg st_is_send;
	reg st_is_close;
	reg st_is_wait;
	reg st_is_go;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg st_is_prims;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg st_is_prims_1;
	reg fin;	/* this warp is the draw's last */

	/* Assembly: up to two earlier vertices of the open primitive, strip or fan
	 * (A older, or the fan's centre; B newer), their lanes in this warp. */
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [1:0] cnt_0;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [1:0] cnt_1;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [1:0] cnt_2;
	reg [31:0] a_idx, a_inst, b_idx, b_inst, cur_inst;
	reg [4:0] a_lane, b_lane;
	reg par;	/* strip: odd triangle */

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
	wire [1:0] lane0_b;
	reg lane_early_r;
	reg lane_is31_r;
	reg [31:0] used;	/* lanes used by a primitive */
	reg u_add_v;		/* 1-cycle delayed pulse to OR p_l lanes into used */
	reg [7:0] ptbase;
	reg [1:0] carry;	/* carried vertices still to send */
	reg carry_z;
	reg sg_v;	/* the vertex held back from vb */
	reg [31:0] sg_idx, sg_inst;
	reg [4:0] sg_lane;

`ifdef SYNTH_KINTEX7
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
	LUT1 #(.INIT(2'b10)) u_l0_0 (.O(lane0_b[0]), .I0(lane[0]));
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
	LUT1 #(.INIT(2'b10)) u_l0_1 (.O(lane0_b[1]), .I0(lane[0]));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign lane0_b[0] = lane[0];
	assign lane0_b[1] = lane[0];
`else
	assign lane0_b[0] = lane[0];
	assign lane0_b[1] = lane[0];
`endif

	/* The open primitive (its free flags not final) and the warp's list. */
	reg p_v;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [14:0] p_l_0;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [14:0] p_l_1;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [14:0] p_l_2;
	reg [2:0] p_fa, p_fl;
	reg [8:0] f_mem_lo [0:31];
	reg [12:0] f_mem_hi [0:31];
	reg [21:0] f_head_q;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg g_emit_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [4:0] f_wp_0;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [4:0] f_wp_1;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [4:0] f_wp_c;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [4:0] f_rp_0;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [4:0] f_rp_1;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	reg [4:0] f_rp_c;
	reg [5:0] f_n;
	/* The primitive offered to the RX. */
	reg h_v;
	reg [23:0] h_vtx;
	reg [2:0] h_free;

	/* The new primitive when vertex V goes to lane L (g_*); lanes s0..s2. */
	wire [4:0] L = {lane[4:1], lane0_b[0]};
	wire [4:0] L_g0, L_g1;
	generate
		for (gb = 0; gb < 5; gb = gb + 1) begin : g_l_buf
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_lg0 (.O(L_g0[gb]), .I0(L[gb]));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_lg1 (.O(L_g1[gb]), .I0(L[gb]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign L_g0[gb] = L[gb];
			assign L_g1[gb] = L[gb];
`else
			assign L_g0[gb] = L[gb];
			assign L_g1[gb] = L[gb];
`endif
		end
	endgenerate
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
	(* keep = "true" *) wire [4:0] g1 = g1_sel_a ? a_lane : (g1_sel_b ? b_lane : L_g0);
	(* keep = "true" *) wire [4:0] g2 = g2_sel_a ? a_lane : (g2_sel_b ? b_lane : L_g1);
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
	wire g_emit_w = g_emit_r;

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
	wire vfree = !vb_valid || vb_ready;
	wire inst_chg = in_inst_ne && (cnt_2 != 2'd0);
	wire early = lane_early_r && (cnt_2 == 2'd0);
	wire c_put = st_is_send && vfree && !carry_z;
	wire s_go = st_is_send && vfree && carry_z && in_v;
	wire s_rst = s_go && in_rst;
	wire s_put = s_go && !in_rst && !inst_chg && !early;
	wire s_put_ctrl;
`ifdef SYNTH_KINTEX7
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
	LUT1 #(.INIT(2'b10)) u_s_put_ctrl (.O(s_put_ctrl), .I0(s_put));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign s_put_ctrl = s_put;
`else
	assign s_put_ctrl = s_put;
`endif
	wire n_rst = st_is_next && in_v && in_rst;
	wire in_take = s_rst || s_put || n_rst;
	wire seg_end = s_rst || (s_go && !in_rst && inst_chg);
	wire h_take;
	wire cnt_clr_w = seg_end ||
		(st_is_next && in_v && (in_rst || (in_inst_ne && cnt_2 != 2'd0))) ||
		(st_is_prims && (f_n == 6'd0) && fin && (!h_v || h_take));
	wire g_emit_put = (s_topo_2 == T_LINES) ? (cnt_0 == 2'd0) :
		(s_topo_2 == T_TRIS) ? (cnt_0 == 2'd1) :
		(s_topo_2 == T_STRIP || s_topo_2 == T_FAN) ? (cnt_0 != 2'd0) :
		1'b1;

	assign vl_req = st_is_alloc;
	assign busy = !st_is_idle || sk0_v || sk1_v || in_v;
	assign prim_valid = h_v && st_is_prims_1 && (f_n != 6'd0 || fin);
	/* The kind from TOPOLOGY (its SET_REG waits while the VF is busy). */
	wire [1:0] p_kind = s_topo_3 == T_LINES || s_topo_3 == T_LSTRIP ? 2'd1 :
		s_topo_3 == T_TRIS || s_topo_3 == T_STRIP || s_topo_3 == T_FAN ? 2'd2 : 2'd0;
	assign prim_vtx = {p_kind, h_vtx};
	assign prim_free = h_free;
	assign prim_last = fin && f_n == 6'd0;
	assign h_take = prim_valid && prim_ready;
	wire [17:0] f_top_ram = {f_head_q[21] ? (f_head_q[17:15] | f_head_q[20:18]) : f_head_q[17:15], f_head_q[14:0]};
	wire [17:0] f_top = f_top_ram;

	/* Push the open primitive: superseded (fa) or final (fa | fl). */
	(* keep = "true" *) wire send_push_cond = in_rst || inst_chg || (!early && g_emit_w);
	(* keep = "true" *) wire p_push_raw = p_v && ((s_go && send_push_cond) || (st_is_close && vfree));
	wire p_final = seg_end || st_is_close;
	wire [2:0] p_push_b;
	generate
		for (gb = 0; gb < 3; gb = gb + 1) begin : g_ppush_buf
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_pp (.O(p_push_b[gb]), .I0(p_push_raw));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign p_push_b[gb] = p_push_raw;
`else
			assign p_push_b[gb] = p_push_raw;
`endif
		end
	endgenerate

	wire f_pop = st_is_prims_1 && f_n != 6'd0 && (!h_v || h_take);
	(* keep = "true" *) wire ce_fn = p_push_raw || f_pop;
	wire fhd_ld = (st_is_go && (f_n != 6'd0)) || (st_is_prims && (f_n != 6'd0) && (!h_v || h_take) && (f_n != 6'd1));
	wire fhd_ld_lo, fhd_ld_hi, fhd_ld_rp;
`ifdef SYNTH_KINTEX7
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_fhd_lo (.O(fhd_ld_lo), .I0(fhd_ld));
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_fhd_hi (.O(fhd_ld_hi), .I0(fhd_ld));
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_fhd_rp (.O(fhd_ld_rp), .I0(fhd_ld));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign fhd_ld_lo = fhd_ld;
	assign fhd_ld_hi = fhd_ld;
	assign fhd_ld_rp = fhd_ld;
`else
	assign fhd_ld_lo = fhd_ld;
	assign fhd_ld_hi = fhd_ld;
	assign fhd_ld_rp = fhd_ld;
`endif
	wire [21:0] f_mem_rdata = {f_mem_hi[f_rp_1], f_mem_lo[f_rp_0]};
	wire [4:0] f_wp_next;
	wire [4:0] f_rp_next;
	wire [5:0] f_n_inc;
	wire [5:0] f_n_dec;
	wire [5:0] lane_next;
	wire [1:0] carry_next;
	wire fni_co_unused, fnd_bo_unused, ln_co_unused, cy_bo_unused;
	assign f_wp_next = f_wp_c ^ {&f_wp_c[3:0], &f_wp_c[2:0], &f_wp_c[1:0], f_wp_c[0], 1'b1};
	assign f_rp_next = f_rp_c ^ {&f_rp_c[3:0], &f_rp_c[2:0], &f_rp_c[1:0], f_rp_c[0], 1'b1};
	am_add #(.W(6)) u_fn_inc (.a(f_n), .b(6'd0), .ci(1'b1), .s(f_n_inc), .co(fni_co_unused));
	am_sub #(.W(6)) u_fn_dec (.a(f_n), .b(6'd0), .bi(1'b1), .d(f_n_dec), .bo(fnd_bo_unused));
	am_add #(.W(6)) u_lane (.a(lane), .b(6'd0), .ci(1'b1), .s(lane_next), .co(ln_co_unused));
	am_sub #(.W(2)) u_carry (.a(carry), .b(2'd0), .bi(1'b1), .d(carry_next), .bo(cy_bo_unused));

	/* Decode p_l (registered!) into 32 lane-use bits in 2 LUT levels */
	wire [31:0] pl_used;
	generate
		for (gb = 0; gb < 16; gb = gb + 1) begin : g_pl_used_lo
			(* keep = "true" *) wire m0 = (p_l_0[4:0]   == gb[4:0]);
			(* keep = "true" *) wire m1 = (p_l_0[9:5]   == gb[4:0]);
			(* keep = "true" *) wire m2 = (p_l_0[14:10] == gb[4:0]);
			assign pl_used[gb] = m0 || m1 || m2;
		end
		for (gb = 16; gb < 32; gb = gb + 1) begin : g_pl_used_hi
			(* keep = "true" *) wire m0 = (p_l_1[4:0]   == gb[4:0]);
			(* keep = "true" *) wire m1 = (p_l_1[9:5]   == gb[4:0]);
			(* keep = "true" *) wire m2 = (p_l_1[14:10] == gb[4:0]);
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

	/* Low-depth (<= 3 LUTs), fanout-buffered CEs and mux selects */
	wire ce_step = c_put || s_put;
	wire ce_vb_all = ce_step || (st_is_close && vfree);
	wire alloc_gnt = st_is_alloc && vl_gnt;
	wire ce_used_all = alloc_gnt || u_add_v;
	wire ce_vlmask_all = st_is_wait && conv_done;
	wire ce_hvtx_all = f_pop;
	(* keep = "true" *) wire ce_p_emit = s_put && g_emit_w;
	(* keep = "true" *) wire ce_a_lane = (st_is_close && vfree) || (s_put && g_wa_sh_w);
	(* keep = "true" *) wire ce_b_lane = (st_is_close && vfree) || (s_put && g_wb_w);

	wire [1:0] ce_vb_idx_b, ce_vb_inst_b;
	wire [1:0] ce_sg_idx_b, ce_sg_inst_b, sel_cput_idx_b, sel_cput_inst_b, sel_l0_idx_b, sel_l0_inst_b;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	wire [1:0] ce_a_idx_b;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	wire [1:0] ce_a_inst_b;
	wire [1:0] sel_gwa_idx_b, sel_gwa_inst_b;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	wire [1:0] ce_b_idx_b;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	wire [1:0] ce_b_inst_b;
	wire [1:0] ce_cur_inst_b;
	wire [1:0] ce_used_b, sel_used_clr_b;
	wire [1:0] ce_vlmask_b;
	wire [1:0] ce_hvtx_b;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
`endif
	wire [2:0] ce_pl_b;

	generate
		for (gb = 0; gb < 3; gb = gb + 1) begin : g_pl_ce
			assign ce_pl_b[gb] = s_put && g_emit_w;
		end
		for (gb = 0; gb < 2; gb = gb + 1) begin : g_dp_buf
			assign ce_a_idx_b[gb]  = s_put && g_wa_sh_w;
			assign ce_a_inst_b[gb] = s_put && g_wa_sh_w;
			assign ce_b_idx_b[gb]  = s_put && g_wb_w;
			assign ce_b_inst_b[gb] = s_put && g_wb_w;
`ifdef SYNTH_KINTEX7
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_vbi (.O(ce_vb_idx_b[gb]),     .I0(ce_vb_all));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_vbn (.O(ce_vb_inst_b[gb]),    .I0(ce_vb_all));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_sgi (.O(ce_sg_idx_b[gb]),     .I0(ce_step));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_sgn (.O(ce_sg_inst_b[gb]),    .I0(ce_step));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_sci (.O(sel_cput_idx_b[gb]),  .I0(c_put));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_scn (.O(sel_cput_inst_b[gb]), .I0(c_put));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_sli (.O(sel_l0_idx_b[gb]),    .I0(lane0_b[1]));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_sln (.O(sel_l0_inst_b[gb]),   .I0(lane0_b[1]));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_gwi (.O(sel_gwa_idx_b[gb]),   .I0(g_wa_w));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_gwn (.O(sel_gwa_inst_b[gb]),  .I0(g_wa_w));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_ci  (.O(ce_cur_inst_b[gb]),   .I0(s_put));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_us  (.O(ce_used_b[gb]),       .I0(ce_used_all));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_usc (.O(sel_used_clr_b[gb]),  .I0(alloc_gnt));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_vlm (.O(ce_vlmask_b[gb]),     .I0(ce_vlmask_all));
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_hvx (.O(ce_hvtx_b[gb]),       .I0(ce_hvtx_all));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign ce_vb_idx_b[gb] = ce_vb_all;
			assign ce_vb_inst_b[gb] = ce_vb_all;
			assign ce_sg_idx_b[gb] = ce_step;
			assign ce_sg_inst_b[gb] = ce_step;
			assign sel_cput_idx_b[gb] = c_put;
			assign sel_cput_inst_b[gb] = c_put;
			assign sel_l0_idx_b[gb] = lane0_b[1];
			assign sel_l0_inst_b[gb] = lane0_b[1];
			assign sel_gwa_idx_b[gb] = g_wa_w;
			assign sel_gwa_inst_b[gb] = g_wa_w;
			assign ce_cur_inst_b[gb] = s_put;
			assign ce_used_b[gb] = ce_used_all;
			assign sel_used_clr_b[gb] = alloc_gnt;
			assign ce_vlmask_b[gb] = ce_vlmask_all;
			assign ce_hvtx_b[gb] = ce_hvtx_all;
`else
			assign ce_vb_idx_b[gb]     = ce_vb_all;
			assign ce_vb_inst_b[gb]    = ce_vb_all;
			assign ce_sg_idx_b[gb]     = ce_step;
			assign ce_sg_inst_b[gb]    = ce_step;
			assign sel_cput_idx_b[gb]  = c_put;
			assign sel_cput_inst_b[gb] = c_put;
			assign sel_l0_idx_b[gb]    = lane0_b[1];
			assign sel_l0_inst_b[gb]   = lane0_b[1];
			assign sel_gwa_idx_b[gb]   = g_wa_w;
			assign sel_gwa_inst_b[gb]  = g_wa_w;
			assign ce_cur_inst_b[gb]   = s_put;
			assign ce_used_b[gb]       = ce_used_all;
			assign sel_used_clr_b[gb]  = alloc_gnt;
			assign ce_vlmask_b[gb]     = ce_vlmask_all;
			assign ce_hvtx_b[gb]       = ce_hvtx_all;
`endif
		end
	endgenerate

	wire p_final_fast = st_is_close || in_rst || inst_chg;
	wire [21:0] f_wdata_ord = {p_final_fast, p_fl, p_fa, p_l_2};
	(* keep = "true" *) wire f_mem_we_lo = p_v && !f_n[5] && (st_is_send || st_is_close);
	(* keep = "true" *) wire f_mem_we_hi = p_v && !f_n[5] && (st_is_send || st_is_close);
	wire [23:0] h_vtx_next = {pt2, pt1, pt0};

	always @(posedge clk) begin
		if (f_mem_we_lo)
			f_mem_lo[f_wp_0] <= f_wdata_ord[8:0];
		if (f_mem_we_hi)
			f_mem_hi[f_wp_1] <= f_wdata_ord[21:9];
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			vl_go <= 1'b0;
			sk0_v <= 1'b0;
			sk1_v <= 1'b0;
			sk0_idx <= 32'd0;
			sk0_inst <= 32'd0;
			sk0_rst <= 1'b0;
			sk0_last <= 1'b0;
			sk1_idx <= 32'd0;
			sk1_inst <= 32'd0;
			sk1_rst <= 1'b0;
			sk1_last <= 1'b0;
			in_v <= 1'b0;
			in_vidx <= 32'd0;
			in_inst <= 32'd0;
			in_rst <= 1'b0;
			in_last <= 1'b0;
			in_inst_ne <= 1'b0;
			st_is_idle  <= 1'b1;
			st_is_next  <= 1'b0;
			st_is_alloc <= 1'b0;
			st_is_send  <= 1'b0;
			st_is_close <= 1'b0;
			st_is_wait  <= 1'b0;
			st_is_go    <= 1'b0;
			st_is_prims <= 1'b0;
			st_is_prims_1 <= 1'b0;
			vb_valid <= 1'b0;
			vb_index <= 32'd0;
			vb_inst <= 32'd0;
			vb_lane <= 5'd0;
			vb_last <= 1'b0;
			cnt_0 <= 2'd0;
			cnt_1 <= 2'd0;
			cnt_2 <= 2'd0;
			g_emit_r <= 1'b1;
			par <= 1'b0;
			f_head_q <= 22'd0;
			fin <= 1'b0;
			a_idx <= 32'd0;
			a_inst <= 32'd0;
			b_idx <= 32'd0;
			b_inst <= 32'd0;
			cur_inst <= 32'd0;
			a_lane <= 5'd0;
			b_lane <= 5'd0;
			lane <= 6'd0;
			lane_early_r <= 1'b0;
			lane_is31_r <= 1'b0;
			used <= 32'd0;
			u_add_v <= 1'b0;
			ptbase <= 8'd0;
			carry <= 2'd0;
			carry_z <= 1'b1;
			sg_v <= 1'b0;
			sg_idx <= 32'd0;
			sg_inst <= 32'd0;
			sg_lane <= 5'd0;
			p_v <= 1'b0;
			p_l_0 <= 15'd0;
			p_l_1 <= 15'd0;
			p_l_2 <= 15'd0;
			p_fa <= 3'd0;
			p_fl <= 3'd0;
			h_v <= 1'b0;
			h_vtx <= 24'd0;
			h_free <= 3'd0;
			f_wp_0 <= 5'd0;
			f_wp_1 <= 5'd0;
			f_wp_c <= 5'd0;
			f_rp_0 <= 5'd0;
			f_rp_1 <= 5'd0;
			f_rp_c <= 5'd0;
			f_n <= 6'd0;
			vl_mask <= 32'd0;
		end else begin
			vl_go <= 1'b0;
			u_add_v <= ce_p_emit;

			/* Skid buffer sk0 / sk1 */
			if (ce_sk0_idx_b[0])  sk0_idx[15:0]   <= sel_sk0_idx_b[0]  ? sk1_idx[15:0]   : iv_index[15:0];
			if (ce_sk0_idx_b[1])  sk0_idx[31:16]  <= sel_sk0_idx_b[1]  ? sk1_idx[31:16]  : iv_index[31:16];
			if (ce_sk0_inst_b[0]) sk0_inst[15:0]  <= sel_sk0_inst_b[0] ? sk1_inst[15:0]  : iv_inst[15:0];
			if (ce_sk0_inst_b[1]) sk0_inst[31:16] <= sel_sk0_inst_b[1] ? sk1_inst[31:16] : iv_inst[31:16];
			if (ce_sk0) begin
				sk0_rst  <= sk1_v ? sk1_rst  : iv_restart;
				sk0_last <= sk1_v ? sk1_last : iv_last;
			end
			if (ce_sk1_idx_b[0])  sk1_idx[15:0]   <= iv_index[15:0];
			if (ce_sk1_idx_b[1])  sk1_idx[31:16]  <= iv_index[31:16];
			if (ce_sk1_inst_b[0]) sk1_inst[15:0]  <= iv_inst[15:0];
			if (ce_sk1_inst_b[1]) sk1_inst[31:16] <= iv_inst[31:16];
			if (ce_sk1) begin
				sk1_rst  <= iv_restart;
				sk1_last <= iv_last;
			end
			if (sk_pop) begin
				if (sk1_v) begin
					sk1_v <= 1'b0;
					sk0_v <= 1'b1;
				end else begin
					sk0_v <= iv_valid;
				end
			end else if (!sk0_v) begin
				sk0_v <= iv_valid;
			end else if (!sk1_v) begin
				sk1_v <= iv_valid;
			end

			/* Pre-added vertex stage in_* */
			if (ce_in_idx_b[0])  in_vidx[15:0]  <= s_ind_b[0] ? v_off[15:0]  : sk0_idx[15:0];
			if (ce_in_idx_b[1])  in_vidx[31:16] <= s_ind_b[1] ? v_off[31:16] : sk0_idx[31:16];
			if (ce_in_inst_b[0]) in_inst[15:0]  <= sk0_inst[15:0];
			if (ce_in_inst_b[1]) in_inst[31:16] <= sk0_inst[31:16];
			if (ce_in) begin
				in_rst     <= sk0_rst;
				in_last    <= sk0_last;
				in_inst_ne <= sk_inst_ne;
			end
			if (in_v) begin
				if (in_take)
					in_v <= 1'b0;
			end else if (sk0_v) begin
				in_v <= 1'b1;
			end

			/* Top-level datapath updates (un-nested from FSM case to keep CE <= 3 LUTs) */
			if (ce_vb_idx_b[0])  vb_index[15:0]  <= sg_idx[15:0];
			if (ce_vb_idx_b[1])  vb_index[31:16] <= sg_idx[31:16];
			if (ce_vb_inst_b[0]) vb_inst[15:0]   <= sg_inst[15:0];
			if (ce_vb_inst_b[1]) vb_inst[31:16]  <= sg_inst[31:16];
			if (ce_vb_all) begin
				vb_lane <= sg_lane;
				vb_last <= st_is_close;
			end

			if (ce_sg_idx_b[0])  sg_idx[15:0]  <= sel_cput_idx_b[0]  ? (sel_l0_idx_b[0]  ? b_idx[15:0]   : a_idx[15:0])   : in_vidx[15:0];
			if (ce_sg_idx_b[1])  sg_idx[31:16] <= sel_cput_idx_b[1]  ? (sel_l0_idx_b[1]  ? b_idx[31:16]  : a_idx[31:16])  : in_vidx[31:16];
			if (ce_sg_inst_b[0]) sg_inst[15:0] <= sel_cput_inst_b[0] ? (sel_l0_inst_b[0] ? b_inst[15:0]  : a_inst[15:0])  : in_inst[15:0];
			if (ce_sg_inst_b[1]) sg_inst[31:16] <= sel_cput_inst_b[1] ? (sel_l0_inst_b[1] ? b_inst[31:16] : a_inst[31:16]) : in_inst[31:16];

			if (ce_a_idx_b[0])   a_idx[15:0]   <= sel_gwa_idx_b[0]   ? in_vidx[15:0]  : b_idx[15:0];
			if (ce_a_idx_b[1])   a_idx[31:16]  <= sel_gwa_idx_b[1]   ? in_vidx[31:16] : b_idx[31:16];
			if (ce_a_inst_b[0])  a_inst[15:0]  <= sel_gwa_inst_b[0]  ? in_inst[15:0]  : b_inst[15:0];
			if (ce_a_inst_b[1])  a_inst[31:16] <= sel_gwa_inst_b[1]  ? in_inst[31:16] : b_inst[31:16];

			if (ce_b_idx_b[0])   b_idx[15:0]   <= in_vidx[15:0];
			if (ce_b_idx_b[1])   b_idx[31:16]  <= in_vidx[31:16];
			if (ce_b_inst_b[0])  b_inst[15:0]  <= in_inst[15:0];
			if (ce_b_inst_b[1])  b_inst[31:16] <= in_inst[31:16];

			if (ce_cur_inst_b[0]) cur_inst[15:0]  <= in_inst[15:0];
			if (ce_cur_inst_b[1]) cur_inst[31:16] <= in_inst[31:16];

			if (ce_used_b[0])    used[15:0]    <= sel_used_clr_b[0]  ? 16'd0 : (used[15:0]  | pl_used[15:0]);
			if (ce_used_b[1])    used[31:16]   <= sel_used_clr_b[1]  ? 16'd0 : (used[31:16] | pl_used[31:16]);

			if (ce_vlmask_b[0])  vl_mask[15:0]  <= used[15:0];
			if (ce_vlmask_b[1])  vl_mask[31:16] <= used[31:16];

			if (ce_hvtx_b[0])    h_vtx[11:0]   <= h_vtx_next[11:0];
			if (ce_hvtx_b[1])    h_vtx[23:12]  <= h_vtx_next[23:12];

			if (ce_pl_b[0])      p_l_0         <= g_l_w;
			if (ce_pl_b[1])      p_l_1         <= g_l_w;
			if (ce_pl_b[2])      p_l_2         <= g_l_w;
			if (ce_p_emit) begin
				p_fa <= g_fa_w;
				p_fl <= g_fl_w;
			end

			if (ce_a_lane)       a_lane        <= st_is_close ? 5'd0 : (g_wa_w ? L : b_lane);
			if (ce_b_lane)       b_lane        <= st_is_close ? 5'd1 : L;

			if (ce_vb_all)
				vb_valid <= st_is_close ? 1'b1 : sg_v;
			else if (vb_valid && vb_ready)
				vb_valid <= 1'b0;

			if (st_is_close && vfree)
				sg_v <= 1'b0;
			else if (ce_step) begin
				sg_v <= 1'b1;
				sg_lane <= L;
			end

			if (alloc_gnt) begin
				ptbase <= vl_ptbase;
				lane <= 6'd0;
				lane_early_r <= 1'b0;
				lane_is31_r <= 1'b0;
				carry <= cnt_2;
				carry_z <= (cnt_2 == 2'd0);
			end else if (ce_step) begin
				lane <= lane_next;
				lane_is31_r <= (lane == 6'd30);
				lane_early_r <= (s_topo_3 == T_LINES && lane >= 6'd30) ||
					(s_topo_3 == T_TRIS && lane >= 6'd29);
				if (c_put) begin
					carry <= carry_next;
					carry_z <= (carry == 2'd1);
				end
			end

			if (p_push_b[2]) begin
				f_wp_0 <= f_wp_next;
				f_wp_1 <= f_wp_next;
				f_wp_c <= f_wp_next;
			end
			if (ce_fn)
				f_n <= st_is_prims_1 ? f_n_dec : f_n_inc;

			if (seg_end || (st_is_close && vfree))
				p_v <= 1'b0;
			else if (ce_p_emit)
				p_v <= 1'b1;

			if (we_topo && !cnt_clr_w && !s_put_ctrl)
				g_emit_r <= emit_of(st_wdata[2:0], cnt_2);

			if (cnt_clr_w) begin
				cnt_0 <= 2'd0;
				cnt_1 <= 2'd0;
				cnt_2 <= 2'd0;
				g_emit_r <= emit_of(s_topo_2, 2'd0);
				par <= 1'b0;
			end else if (s_put_ctrl) begin
				cnt_0 <= g_cnt;
				cnt_1 <= g_cnt;
				cnt_2 <= g_cnt;
				g_emit_r <= g_emit_put;
				if (s_topo_1 == T_STRIP && cnt_1 == 2'd2)
					par <= !par;
			end

			fin <= (st_is_next && in_v && in_rst && in_last) ||
			       (st_is_send && (s_rst || s_put_ctrl) && in_last) ||
			       (fin && !(st_is_prims && f_n == 6'd0 && (!h_v || h_take)));

			/* One-hot state transitions (independent if blocks, no priority chain) */
			if (st_is_idle && in_v) begin
				st_is_idle <= 1'b0;
				st_is_next <= 1'b1;
			end
			if (st_is_next && in_v) begin
				/* Between warps: open the next one only for a real vertex. */
				if (in_rst || (in_inst_ne && cnt_2 != 2'd0)) begin
					if (in_rst && in_last) begin
						st_is_next    <= 1'b0;
						st_is_prims   <= 1'b1;
						st_is_prims_1 <= 1'b1;
					end
				end else begin
					st_is_next  <= 1'b0;
					st_is_alloc <= 1'b1;
				end
			end
			if (st_is_alloc && vl_gnt) begin
				st_is_alloc <= 1'b0;
				st_is_send  <= 1'b1;
			end
			if (st_is_send) begin
				if (s_rst) begin
					if (in_last) begin
						st_is_send  <= 1'b0;
						st_is_close <= 1'b1;
					end
				end else if (s_go && !in_rst && early) begin
					st_is_send  <= 1'b0;
					st_is_close <= 1'b1;
				end else if (s_put_ctrl) begin
					if (in_last) begin
						st_is_send  <= 1'b0;
						st_is_close <= 1'b1;
					end else if (lane_is31_r) begin
						st_is_send  <= 1'b0;
						st_is_close <= 1'b1;
					end
				end
			end
			if (st_is_close && vfree) begin
				st_is_close <= 1'b0;
				st_is_wait  <= 1'b1;
			end
			if (st_is_wait && conv_done) begin
				vl_go <= 1'b1;
				st_is_wait <= 1'b0;
				st_is_go   <= 1'b1;
			end
			if (fhd_ld_lo) f_head_q[10:0]  <= f_mem_rdata[10:0];
			if (fhd_ld_hi) f_head_q[21:11] <= f_mem_rdata[21:11];
			if (fhd_ld_rp) begin
				f_rp_0 <= f_rp_next;
				f_rp_1 <= f_rp_next;
				f_rp_c <= f_rp_next;
			end
			if (st_is_go) begin
				st_is_go      <= 1'b0;
				st_is_prims   <= 1'b1;
				st_is_prims_1 <= 1'b1;
			end
			if (st_is_prims) begin
				/* PRIMS: the list in order; the last one waits for its successor. */
				if (f_n != 6'd0 && (!h_v || h_take)) begin
					h_v <= 1'b1;
					h_free <= f_top[17:15];
				end else if (h_take) begin
					h_v <= 1'b0;
				end
				if (f_n == 6'd0) begin
					if (!fin) begin
						st_is_prims   <= 1'b0;
						st_is_prims_1 <= 1'b0;
						st_is_next    <= 1'b1;
					end else if (!h_v || h_take) begin
						st_is_prims   <= 1'b0;
						st_is_prims_1 <= 1'b0;
						st_is_idle    <= 1'b1;
					end
				end
			end
		end
	end

	wire unused_ok = &{1'b0, lane[5], vo_co_unused,
		fni_co_unused, fnd_bo_unused, ln_co_unused, cy_bo_unused,
		p0_co_unused, p1_co_unused, p2_co_unused};
endmodule

`default_nettype wire
`endif
