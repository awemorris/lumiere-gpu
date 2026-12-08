/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_cpoly: the clipping polygon of one primitive: a buffer of up to
 * 10 vertices of 7 fp32 words {x, y, z, w, w0, w1, w2} (clip-space
 * position and the weights of the original vertices) and the cut of the
 * polygon, or of a line segment, by one plane at a time (Sutherland-Hodgman).
 *
 * atg_rx_clip loads the vertices (ld_*, while idle), then sends one cmd per
 * plane (cmd_first on the first: ld_n and ld_line apply); done pulses when
 * the cut is finished, with n_out the vertex count now (0: nothing left),
 * and the vertices are read back on rd_* (the next cycle, while idle).
 * Planes (inside is dist >= 0, -0 and denormals included, NaN outside):
 * 0 w - 2^-16, 1 z, 2 w - z, 3 G w - (x_off w + x_scale x), 4 G w +
 * (x_off w + x_scale x), 5 and 6 the same in y, G = 16383.  All inside:
 * the polygon is unchanged; none: n_out = 0.  Otherwise each edge (p, q)
 * from the first inside vertex after an outside one (a line: its one edge,
 * from vertex 0) gives p when p is inside and, when exactly one of p and q
 * is inside, the intersection a + (b - a) t, t = d_a / (d_a - d_b), from
 * the inside vertex a to the outside one b, on every one of the 7 words.
 * The new polygon goes to the other half of a two-polygon buffer.  One
 * fadd, fmul or fdiv at a time (the RX's fp32: round to nearest even,
 * denormals flushed).  See spec/gpu/rx/atg_rx_cpoly.md.
 */

`timescale 1ns / 1ps
`default_nettype none

`ifndef SYNTH_ASIC
(* keep_hierarchy = "yes" *)
`endif
module atg_rx_cpoly (
	input wire clk,
	input wire rst_n,
	input wire [127:0] vp,	/* x scale, y scale, x offset, y offset */
	input wire ld_we,
	input wire [3:0] ld_idx,
	input wire [223:0] ld_data,
	input wire [3:0] ld_n,
	input wire ld_line,
	input wire cmd_valid,
	output wire cmd_ready,
	input wire [2:0] cmd_plane,
	input wire cmd_first,
	output reg done,
	output reg [3:0] n_out,
	input wire [3:0] rd_idx,
	output reg [223:0] rd_data
);
	localparam [31:0] EPS = 32'h37800000;	/* 2^-16 */
	localparam [31:0] GUARD = 32'h467FFC00;	/* 16383.0 */

	localparam [2:0] S_IDLE = 3'd0, S_DOP = 3'd1, S_DW = 3'd2, S_DEC = 3'd3, S_CUT = 3'd4,
		S_IOP = 3'd5, S_IW = 3'd6, S_DFETCH = 3'd7;
	(* max_fanout = 16 *) reg [2:0] st;
	wire rst_sync = !rst_n;

	/* Two 10-vertex buffers sliced into 14 x 16-bit words (224 bits total) */
	reg [15:0] pb0 [0:13][0:9];
	reg [15:0] pb1 [0:13][0:9];
	reg [31:0] dd [0:9];	/* the distances */
	reg [127:0] r_vd;	/* registered vertex {x, y, z, w} for S_DOP */
	reg half;	/* the current polygon's half */
`ifndef SYNTH_ASIC
	(* keep = "true", dont_touch = "true" *) reg [10:0] r_half_v [0:27];
`endif
	(* keep = "true", dont_touch = "true" *) reg [27:0] r_half_v_ab;
	(* keep = "true", dont_touch = "true" *) reg [13:0] r_half_w0;
	(* keep = "true", dont_touch = "true" *) reg [13:0] r_half_w1;
	(* keep = "true", dont_touch = "true" *) reg [13:0] r_half_d0;
	(* keep = "true", dont_touch = "true" *) reg [13:0] r_half_d1;
`ifdef SYNTH_ASIC
	(* keep = "true", dont_touch = "true" *) reg [13:0] r_half_rd;
	(* keep = "true", dont_touch = "true" *) reg r_half_ld0, r_half_ld1;
	(* keep = "true", dont_touch = "true" *) reg [55:0] r_half_vd;
	(* keep = "true", dont_touch = "true" *) reg [5:0] r_half_mid;
	(* keep = "true", dont_touch = "true" *) reg [13:0] r_half_va, r_half_vb, r_half_p;
	(* keep = "true", dont_touch = "true" *) reg [27:0] r_st_cut_d0, r_st_cut_d1;
	(* keep = "true", dont_touch = "true" *) reg [13:0] r_st_idle_ld0, r_st_idle_ld1, r_st_cut_en0, r_st_cut_en1;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  r_st_cut_mid;
	(* keep = "true", dont_touch = "true" *) reg [2:0]  r_st_idle_mid;
	(* keep = "true", dont_touch = "true" *) reg [13:0] r_va_we, r_vb_we;
	(* keep = "true", dont_touch = "true" *) reg [13:0] r_pbp_cut_en, r_pbp_iw_en;
	(* keep = "true", dont_touch = "true" *) reg [47:0] r_op_we_fa;
	(* keep = "true", dont_touch = "true" *) reg [23:0] r_op_we_fm;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  r_op_we_div;
	(* keep = "true", dont_touch = "true" *) reg r_op_we_sub;
	(* keep = "true", dont_touch = "true" *) reg [1:0]  r_t0_we, r_t1_we;
	(* keep = "true", dont_touch = "true" *) reg [11:0] r_act_fa, r_act_fm;
	(* keep = "true", dont_touch = "true" *) reg [15:0] r_act_fa_rv, r_act_fm_rv;
	(* keep = "true", dont_touch = "true" *) reg [23:0] r_st_i_oh;
	(* keep = "true", dont_touch = "true" *) reg [7:0]  r_d_last_ioh;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  r_iop_rdy_b;
	(* keep = "true", dont_touch = "true" *) reg r_fa_s1, r_fa_s2;
	(* keep = "true", dont_touch = "true" *) reg [2:0]  r_fa_s3;
	(* keep = "true", dont_touch = "true" *) reg [9:0]  r_fa_s4_dd_lo, r_fa_s4_dd_hi, r_fa_s4_ins;
	(* keep = "true", dont_touch = "true" *) reg [9:0]  r_dd_dop_en_lo, r_dd_dop_en_hi, r_dd_dop_en_ins;
	(* keep = "true", dont_touch = "true" *) reg [5:0]  r_fa_s4_xi_lo, r_fa_s4_xi_hi;
	(* keep = "true", dont_touch = "true" *) reg [7:0]  r_st_dfetch_vd;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  r_fa_d_last_rep;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  r_st_dw_rep, r_st_iw_rep;
	(* keep = "true", dont_touch = "true" *) reg [5:0]  r_st_iop_op;
	(* keep = "true", dont_touch = "true" *) reg [13:0] r_ld_we_s1, r_ld_half_s1;
	(* keep = "true", dont_touch = "true" *) reg [139:0] r_ld_idx_oh;
	(* keep = "true", dont_touch = "true" *) reg [223:0] r_ld_data_s1;
	(* keep = "true", dont_touch = "true" *) reg [279:0] r_pi_oh;
	(* keep = "true", dont_touch = "true" *) reg [27:0] r_pi_iw;
	(* keep = "true", dont_touch = "true" *) reg        r_st_cut_en_src0, r_st_cut_en_src1;
	(* keep = "true", dont_touch = "true" *) reg [383:0] r_op_a_fa, r_op_b_fa;
	(* keep = "true", dont_touch = "true" *) reg [7:0]  r_op_sub_fa;
	(* keep = "true", dont_touch = "true" *) reg [191:0] r_op_a_fm, r_op_b_fm;
	(* keep = "true", dont_touch = "true" *) reg [17:0] r_st_c;
	(* keep = "true", dont_touch = "true" *) reg [2:0]  r_st_fsm_a, r_st_fsm_b, r_st_fsm_c, r_st_fsm_d;
	(* keep = "true", dont_touch = "true" *) reg [2:0]  r_st_cnt, r_st_fpu, r_st_k, r_st_qi, r_st_cd, r_st_ia, r_st_ib;
	(* keep = "true", dont_touch = "true" *) reg [2:0]  r_st_dec, r_st_ph, r_st_cutb, r_st_m, r_st_ibb;
	(* keep = "true", dont_touch = "true" *) reg [5:0]  r_xing_ok;
	(* keep = "true", dont_touch = "true" *) reg [7:0]  r_st_dop_a_md, r_st_dop_b_md;
	(* keep = "true", dont_touch = "true" *) reg [23:0] r_ph_md_a, r_ph_md_b, r_plane_md_a, r_plane_md_b;
	(* keep = "true", dont_touch = "true" *) reg [11:0] r_ph_cut;
	(* keep = "true", dont_touch = "true" *) reg [2:0]  r_ph_root_a, r_ph_root_b, r_ph_root_c, r_ph_root_d;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  r_m_a, r_m_b;
	(* keep = "true", dont_touch = "true" *) reg [1:0]  r_cdone_b, r_cdone_c;
	(* keep = "true", dont_touch = "true" *) reg [13:0] r_cdone_d;
	(* keep = "true", dont_touch = "true" *) reg [1:0]  r_cdone_e;
	(* keep = "true", dont_touch = "true" *) reg [5:0]  r_cut_end_v;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  r_rd_en_g;
	(* keep = "true", dont_touch = "true" *) reg [55:0] r_rd_en_sub;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  r_dec_step_v, r_all_in_v, r_none_in_v;
	reg        r_k_is_end, r_k_is_zero, r_qi_wrap;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  r_half_b;
	(* keep = "true", dont_touch = "true" *) reg [13:0] r_half_rd_ld;
	(* keep = "true", dont_touch = "true" *) reg r_ins_pi_c, r_ins_pi_d, r_ins_pi_e, r_ins_pi_f, r_ins_pi_g, r_ins_pi_h, r_ins_pi_j, r_ins_pi_k;
	(* keep = "true", dont_touch = "true" *) reg r_d_last_a, r_d_last_b, r_d_last_c, r_d_last_d, r_d_last_e;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  r_qi_b0, r_qi_b1;
	(* keep = "true", dont_touch = "true" *) reg [15:0] r_ia_b, r_ib_b;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  r_ia_c, r_ib_c;
	(* keep = "true", dont_touch = "true" *) reg [11:0] r_plane_c;

`endif
	(* max_fanout = 16 *) reg [3:0] n;	/* its vertex count */
	(* max_fanout = 16 *) reg line;
	(* max_fanout = 16 *) reg r_cut_end;
	(* max_fanout = 16 *) reg [2:0] plane;
	(* keep = "true", dont_touch = "true" *) reg [23:0] r_plane_a, r_plane_b;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_gy_c;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_gy_sc;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_gy_of;
	(* max_fanout = 16 *) reg [3:0] i;	/* DIST: vertex */
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [31:0] r_i_rep;
	(* max_fanout = 16 *) reg [2:0] ph;	/* operation of a sequence */
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [23:0] r_ph_a, r_ph_b;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [7:0] r_st_dop_a, r_st_dop_b;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [19:0] r_st_dop_dd_lo, r_st_dop_dd_hi;
	(* extract_reset = "no" *) reg r_st_dop_ins;
	reg r_d_last;
	(* keep = "true", dont_touch = "true" *) reg [31:0] t0, t1;
	reg [3:0] j, k, m;	/* CUT: start, edge, vertices written */
	(* keep = "true", dont_touch = "true" *) reg [55:0] r_m_w0, r_m_w1;
	(* max_fanout = 16 *) reg [1:0] cdone;	/* CUT: edge k's vertex handled (1: copy p, 3: write isect) */
	reg [9:0] r_ins;
	(* extract_reset = "no" *) reg [9:0] r_ins_succ;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg r_ins_pi, r_ins_pi_b, r_ins_pi_k7, r_ins_pi_k7_b, r_ins_pbp, r_ins_qi;
	(* extract_reset = "no" *) reg [3:0] r_nm1;
	reg [223:0] r_pbp;
	(* max_fanout = 16 *) reg dec_step;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_jsel, r_jsel_q, r_jsel_ins;
	(* max_fanout = 16 *) reg r_all_in, r_none_in;
	reg iop_rdy;
	(* max_fanout = 16 *) reg [3:0] ia, ib;	/* the edge's inside and outside vertices */
`ifndef SYNTH_ASIC
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [223:0] r_pi_rep;
`endif
	(* keep = "true", dont_touch = "true" *) reg [55:0] r_ia_rep, r_ib_rep;
	(* keep = "true", dont_touch = "true" *) reg [279:0] r_ia_oh, r_ib_oh;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [319:0] r_i_oh;
	(* keep = "true", dont_touch = "true" *) reg [15:0] r_ia_da, r_ib_db;
	(* keep = "true", dont_touch = "true" *) reg [39:0] r_ia_da_oh, r_ib_db_oh;
	(* max_fanout = 16 *) reg [2:0] c;	/* ISECT: word */
	(* keep = "true", dont_touch = "true" *) reg [11:0] r_c_va, r_c_vb;
	reg [191:0] xi;
	integer q, gs_idx;

	/* Inside: dist >= 0, -0 and denormals included, NaN outside. */
	function cin;
		input [31:0] d;
		cin = !(d[30:23] == 8'hFF && d[22:0] != 23'd0) && !(d[31] && d[30:23] != 8'd0);
	endfunction

	/* n - 1; CUT's p and its successor q; the counters + 1 */
	wire [3:0] nm1, i1, m1, k1;
	(* max_fanout = 16 *) reg [3:0] pi, qi;
	wire [2:0] ph1, c1;
	wire [8:0] cp_carry_unused;
	am_sub #(.W(4)) u_nm1 (.a(n), .b(4'd0), .bi(1'b1), .d(nm1), .bo(cp_carry_unused[0]));

	/* 0-CARRY4 3-LUT all_in / none_in reduction */
	(* keep = "true" *) wire [9:0] v_out_in, v_in_in;
	genvar gi_v0;
	generate
	for (gi_v0 = 0; gi_v0 < 10; gi_v0 = gi_v0 + 1) begin : g_vin_chk
		assign v_out_in[gi_v0] = (gi_v0[3:0] < n) && !r_ins[gi_v0];
		assign v_in_in[gi_v0]  = (gi_v0[3:0] < n) &&  r_ins[gi_v0];
	end
	endgenerate
	(* keep = "true" *) wire all_in_lo  = (v_out_in[4:0] == 5'd0);
	(* keep = "true" *) wire all_in_hi  = (v_out_in[9:5] == 5'd0);
	(* keep = "true" *) wire none_in_lo = (v_in_in[4:0]  == 5'd0);
	(* keep = "true" *) wire none_in_hi = (v_in_in[9:5]  == 5'd0);
	wire all_in  = all_in_lo  && all_in_hi;
	wire none_in = none_in_lo && none_in_hi;
	/* The first inside vertex after an outside one (a triangle) using registered r_nm1 */
	wire [15:0] ins16 = {6'd0, r_ins};
	wire [9:0] prv = {r_ins[8:0], ins16[r_nm1]};	/* the vertex before is inside */
	wire [9:0] jsel_cand;
	genvar gi_v;
	generate
	for (gi_v = 0; gi_v < 10; gi_v = gi_v + 1) begin : g_jsel_c
		assign jsel_cand[gi_v] = (gi_v[3:0] < n) && r_ins[gi_v] && !prv[gi_v];
	end
	endgenerate
	wire js_h1 = |jsel_cand[9:8];
	wire js_h0 = |jsel_cand[7:4];
	wire [3:0] jsel_hi = jsel_cand[9] ? 4'd9 : 4'd8;
	wire [3:0] jsel_mid = jsel_cand[7] ? 4'd7 : (jsel_cand[6] ? 4'd6 : (jsel_cand[5] ? 4'd5 : 4'd4));
	wire [3:0] jsel_lo  = jsel_cand[3] ? 4'd3 : (jsel_cand[2] ? 4'd2 : (jsel_cand[1] ? 4'd1 : 4'd0));
	wire [3:0] jsel = js_h1 ? jsel_hi : (js_h0 ? jsel_mid : jsel_lo);

	wire [3:0] j1 = {r_jsel_q[3] ^ (&r_jsel_q[2:0]), r_jsel_q[2] ^ (&r_jsel_q[1:0]), r_jsel_q[1] ^ r_jsel_q[0], ~r_jsel_q[0]};
	(* keep = "true" *) wire j_wrap = (r_jsel_q == r_nm1);
	(* keep = "true" *) wire [3:0] q_init = j_wrap ? 4'd0 : j1;
	wire [3:0] qi1 = {qi[3] ^ (&qi[2:0]), qi[2] ^ (&qi[1:0]), qi[1] ^ qi[0], ~qi[0]};
`ifdef SYNTH_ASIC
	(* keep = "true" *) wire qi_wrap = r_qi_wrap;
`else
	(* keep = "true" *) wire qi_wrap = (qi == r_nm1);
`endif
	(* keep = "true" *) wire [3:0] next_qi = qi_wrap ? 4'd0 : qi1;
	assign cp_carry_unused[1] = 1'b0;
	assign cp_carry_unused[2] = 1'b0;
	assign cp_carry_unused[3] = 1'b0;
	assign cp_carry_unused[4] = 1'b0;
	assign cp_carry_unused[5] = 1'b0;
	assign cp_carry_unused[6] = 1'b0;
	assign cp_carry_unused[7] = 1'b0;
	assign i1  = {i[3] ^ (&i[2:0]), i[2] ^ (&i[1:0]), i[1] ^ i[0], ~i[0]};
	assign m1  = {m[3] ^ (&m[2:0]), m[2] ^ (&m[1:0]), m[1] ^ m[0], ~m[0]};
	assign k1  = {k[3] ^ (&k[2:0]), k[2] ^ (&k[1:0]), k[1] ^ k[0], ~k[0]};
	assign ph1 = {ph[2] ^ (&ph[1:0]), ph[1] ^ ph[0], ~ph[0]};
	am_add #(.W(3)) u_c1 (.a(c), .b(3'd0), .ci(1'b1), .s(c1), .co(cp_carry_unused[8]));

	/* Pre-computed inside bit of each vertex's successor (1 LUT6 per vertex) */
	wire [9:0] ins_succ_w;
	genvar gi_s, gi_sub, gi_b;
	generate
	for (gi_v = 0; gi_v < 10; gi_v = gi_v + 1) begin : g_ins_succ
		localparam integer SUCC_V = (gi_v + 1) % 10;
		assign ins_succ_w[gi_v] = (r_nm1 == gi_v[3:0]) ? r_ins[0] : r_ins[SUCC_V];
	end
	endgenerate

	/* 2-LUT 10:1 lookups into r_ins and r_ins_succ */
	wire cj_lo  = r_ins[{2'b00, r_jsel_ins[1:0]}];
	wire cj_mid = r_ins[{2'b01, r_jsel_ins[1:0]}];
	wire cj_hi  = r_jsel_ins[0] ? r_ins[9] : r_ins[8];
	wire ins_cur_jsel = r_jsel_ins[3] ? cj_hi : (r_jsel_ins[2] ? cj_mid : cj_lo);

	wire cp_lo  = r_ins[{2'b00, pi[1:0]}];
	wire cp_mid = r_ins[{2'b01, pi[1:0]}];
	wire cp_hi  = pi[0] ? r_ins[9] : r_ins[8];
	wire ins_cur_pi = pi[3] ? cp_hi : (pi[2] ? cp_mid : cp_lo);

`ifdef SYNTH_ASIC
	wire cq_lo  = r_ins[{2'b00, r_qi_b0[1:0]}];
	wire cq_mid = r_ins[{2'b01, r_qi_b0[1:0]}];
	wire cq_hi  = r_qi_b0[0] ? r_ins[9] : r_ins[8];
	wire ins_cur_qi = r_qi_b0[3] ? cq_hi : (r_qi_b0[2] ? cq_mid : cq_lo);
`else
	wire cq_lo  = r_ins[{2'b00, qi[1:0]}];
	wire cq_mid = r_ins[{2'b01, qi[1:0]}];
	wire cq_hi  = qi[0] ? r_ins[9] : r_ins[8];
	wire ins_cur_qi = qi[3] ? cq_hi : (qi[2] ? cq_mid : cq_lo);
`endif

	wire sj_lo  = r_ins_succ[{2'b00, r_jsel_ins[1:0]}];
	wire sj_mid = r_ins_succ[{2'b01, r_jsel_ins[1:0]}];
	wire sj_hi  = r_jsel_ins[0] ? r_ins_succ[9] : r_ins_succ[8];
	wire ins_succ_jsel = r_jsel_ins[3] ? sj_hi : (r_jsel_ins[2] ? sj_mid : sj_lo);

`ifdef SYNTH_ASIC
	wire sq_lo  = r_ins_succ[{2'b00, r_qi_b1[1:0]}];
	wire sq_mid = r_ins_succ[{2'b01, r_qi_b1[1:0]}];
	wire sq_hi  = r_qi_b1[0] ? r_ins_succ[9] : r_ins_succ[8];
	wire ins_succ_qi = r_qi_b1[3] ? sq_hi : (r_qi_b1[2] ? sq_mid : sq_lo);
`else
	wire sq_lo  = r_ins_succ[{2'b00, qi[1:0]}];
	wire sq_mid = r_ins_succ[{2'b01, qi[1:0]}];
	wire sq_hi  = qi[0] ? r_ins_succ[9] : r_ins_succ[8];
	wire ins_succ_qi = qi[3] ? sq_hi : (qi[2] ? sq_mid : sq_lo);
`endif

	/* CUT: edge k from vertex pi to its successor qi */
`ifdef SYNTH_ASIC
	wire xing_st = (r_ins_pi   != r_ins_qi) && (!line || r_k_is_zero);
	wire xing_a  = (r_ins_pi_b != r_ins_qi) && (!line || r_k_is_zero);
	wire xing_b  = (r_ins_pi_c != r_ins_qi) && (!line || r_k_is_zero);
	wire xing_c  = (r_ins_pi_d != r_ins_qi) && (!line || r_k_is_zero);
	wire xing_d  = (r_ins_pi_e != r_ins_qi) && (!line || r_k_is_zero);
	wire xing    = xing_st;
`else
	wire xing = (r_ins_pi != r_ins_qi) && (!line || k == 4'd0);
`endif

	/* Active half selection and fanout-bounded read/write trees for pb0/pb1 */
	(* keep = "true" *) wire [15:0] pb_cur [0:13][0:9];
	wire [3:0] ld_idx_l1 [0:13];
	wire [3:0] rd_idx_l1 [0:27];
	generate
	for (gi_s = 0; gi_s < 14; gi_s = gi_s + 1) begin : g_idx_l1
`ifdef SYNTH_KINTEX7
		assign ld_idx_l1[gi_s] = 4'd0;
`elsif SYNTH_KINTEX_ULTRASCALE
		for (gi_b = 0; gi_b < 4; gi_b = gi_b + 1) begin : g_il_bit
			assign ld_idx_l1[gi_s][gi_b] = ld_idx[gi_b];
		end
`else
		assign ld_idx_l1[gi_s] = ld_idx;
`endif
	end
	wire [3:0] ld_idx_oh_in;
`ifdef SYNTH_KINTEX7
	for (gi_b = 0; gi_b < 4; gi_b = gi_b + 1) begin : g_ldoh_in
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ldoh_in (.I0(ld_idx[gi_b]), .O(ld_idx_oh_in[gi_b]));
	end
`else
	assign ld_idx_oh_in = ld_idx;
`endif
	wire [3:0] rd_idx_m0, rd_idx_m1;
`ifdef SYNTH_KINTEX7
	for (gi_b = 0; gi_b < 4; gi_b = gi_b + 1) begin : g_rdm_bit
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_rdm0 (.I0(rd_idx[gi_b]), .O(rd_idx_m0[gi_b]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_rdm1 (.I0(rd_idx[gi_b]), .O(rd_idx_m1[gi_b]));
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	for (gi_b = 0; gi_b < 4; gi_b = gi_b + 1) begin : g_rdm_bit
		assign rd_idx_m0[gi_b] = rd_idx[gi_b];
		assign rd_idx_m1[gi_b] = rd_idx[gi_b];
	end
`else
	assign rd_idx_m0 = rd_idx;
	assign rd_idx_m1 = rd_idx;
`endif
	for (gi_s = 0; gi_s < 28; gi_s = gi_s + 1) begin : g_rd_l1
`ifdef SYNTH_KINTEX7
		for (gi_b = 0; gi_b < 4; gi_b = gi_b + 1) begin : g_rl_bit
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_rdib (
				.I0((gi_s < 14) ? rd_idx_m0[gi_b] : rd_idx_m1[gi_b]),
				.O(rd_idx_l1[gi_s][gi_b])
			);
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		for (gi_b = 0; gi_b < 4; gi_b = gi_b + 1) begin : g_rl_bit
			assign rd_idx_l1[gi_s][gi_b] = (gi_s < 14) ? rd_idx_m0[gi_b] : rd_idx_m1[gi_b];
		end
`else
		assign rd_idx_l1[gi_s] = rd_idx;
`endif
	end

	wire ld_we_0, ld_we_1;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ldwe0 (.I0(ld_we), .O(ld_we_0));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ldwe1 (.I0(ld_we), .O(ld_we_1));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign ld_we_0 = ld_we;
	assign ld_we_1 = ld_we;
`else
	assign ld_we_0 = ld_we;
	assign ld_we_1 = ld_we;
`endif

	for (gi_s = 0; gi_s < 14; gi_s = gi_s + 1) begin : g_pb_slice
		wire [3:0] ld_idx_w0 = ld_idx_l1[gi_s];
		wire [3:0] ld_idx_w1 = ld_idx_l1[gi_s];

`ifdef SYNTH_ASIC
		wire en_ld0_raw  = !r_ld_half_s1[gi_s] && r_ld_we_s1[gi_s];
		wire en_cut0_raw =  r_half_w0[gi_s] && r_st_cut_en0[gi_s];
		wire en_ld1_raw  =  r_ld_half_s1[gi_s] && r_ld_we_s1[gi_s];
		wire en_cut1_raw = !r_half_w1[gi_s] && r_st_cut_en1[gi_s];
`else
		wire en_ld0_raw  = !r_half_w0[gi_s] && (st == S_IDLE) && ld_we_0;
		wire en_cut0_raw =  r_half_w0[gi_s] && (st == S_CUT)  && cdone[0];
		wire en_ld1_raw  =  r_half_w1[gi_s] && (st == S_IDLE) && ld_we_1;
		wire en_cut1_raw = !r_half_w1[gi_s] && (st == S_CUT)  && cdone[0];
`endif
		wire en_ld0, en_cut0, en_ld1, en_cut1;
`ifdef SYNTH_KINTEX7
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_eld0 (.I0(en_ld0_raw),  .O(en_ld0));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ect0 (.I0(en_cut0_raw), .O(en_cut0));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_eld1 (.I0(en_ld1_raw),  .O(en_ld1));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ect1 (.I0(en_cut1_raw), .O(en_cut1));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign en_ld0 = en_ld0_raw;
		assign en_cut0 = en_cut0_raw;
		assign en_ld1 = en_ld1_raw;
		assign en_cut1 = en_cut1_raw;
`else
		assign en_ld0  = en_ld0_raw;
		assign en_cut0 = en_cut0_raw;
		assign en_ld1  = en_ld1_raw;
		assign en_cut1 = en_cut1_raw;
`endif

`ifdef SYNTH_ASIC
		wire [15:0] wdata0 = {
			r_st_cut_d0[2 * gi_s + 1] ? r_pbp[16 * gi_s + 8 +: 8] : r_ld_data_s1[16 * gi_s + 8 +: 8],
			r_st_cut_d0[2 * gi_s]     ? r_pbp[16 * gi_s +: 8]     : r_ld_data_s1[16 * gi_s +: 8]
		};
		wire [15:0] wdata1 = {
			r_st_cut_d1[2 * gi_s + 1] ? r_pbp[16 * gi_s + 8 +: 8] : r_ld_data_s1[16 * gi_s + 8 +: 8],
			r_st_cut_d1[2 * gi_s]     ? r_pbp[16 * gi_s +: 8]     : r_ld_data_s1[16 * gi_s +: 8]
		};
`else
		wire [15:0] wdata0 = r_half_d0[gi_s] ? r_pbp[16 * gi_s +: 16] : ld_data[16 * gi_s +: 16];
		wire [15:0] wdata1 = r_half_d1[gi_s] ? ld_data[16 * gi_s +: 16] : r_pbp[16 * gi_s +: 16];
`endif

		for (gi_v = 0; gi_v < 10; gi_v = gi_v + 1) begin : g_vtx
`ifdef SYNTH_ASIC
			assign pb_cur[gi_s][gi_v] = 16'd0;
			wire we0 = (en_ld0 && r_ld_idx_oh[10 * gi_s + gi_v]) ||
				(en_cut0 && r_m_w0[4 * gi_s +: 4] == gi_v[3:0]);
			wire we1 = (en_ld1 && r_ld_idx_oh[10 * gi_s + gi_v]) ||
				(en_cut1 && r_m_w1[4 * gi_s +: 4] == gi_v[3:0]);
`else
			wire half_rv_lo = r_half_v[2 * gi_s][gi_v];
			wire half_rv_hi = r_half_v[2 * gi_s + 1][gi_v];
			assign pb_cur[gi_s][gi_v][7:0]  = half_rv_lo ? pb1[gi_s][gi_v][7:0]  : pb0[gi_s][gi_v][7:0];
			assign pb_cur[gi_s][gi_v][15:8] = half_rv_hi ? pb1[gi_s][gi_v][15:8] : pb0[gi_s][gi_v][15:8];

			wire we0 = (en_ld0 && ld_idx_w0 == gi_v[3:0]) ||
				(en_cut0 && r_m_w0[4 * gi_s +: 4] == gi_v[3:0]);
			wire we1 = (en_ld1 && ld_idx_w1 == gi_v[3:0]) ||
				(en_cut1 && r_m_w1[4 * gi_s +: 4] == gi_v[3:0]);
`endif

			always @(posedge clk) begin
				if (we0)
					pb0[gi_s][gi_v] <= wdata0;
				if (we1)
					pb1[gi_s][gi_v] <= wdata1;
			end
		end
	end
	endgenerate

	/* Read index tree buffers (4 bits per sub-slice of 4 data bits -> fanout 12) */
	wire [3:0] rd_idx_b [0:55];
	wire [3:0] pi_b [0:55];
	wire [3:0] ia_b [0:55];
	wire [3:0] ib_b [0:55];
	wire [3:0] i_b [0:31];
	wire [9:0] rd_idx_oh_hb [0:27];
	generate
`ifdef SYNTH_ASIC
	wire [3:0] rd_lo_oh = {(rd_idx[1:0] == 2'd3), (rd_idx[1:0] == 2'd2), (rd_idx[1:0] == 2'd1), (rd_idx[1:0] == 2'd0)};
	wire [2:0] rd_hi_oh = {(rd_idx[3:2] == 2'd2), (rd_idx[3:2] == 2'd1), (rd_idx[3:2] == 2'd0)};
	wire [9:0] rd_oh_g [0:3];
	for (gi_s = 0; gi_s < 4; gi_s = gi_s + 1) begin : g_rdoh_g
		for (gi_b = 0; gi_b < 10; gi_b = gi_b + 1) begin : g_rg_b
			assign rd_oh_g[gi_s][gi_b] = rd_lo_oh[gi_b % 4] && rd_hi_oh[gi_b / 4] && r_rd_en_g[gi_s];
		end
	end
	for (gi_s = 0; gi_s < 28; gi_s = gi_s + 1) begin : g_rdoh_hb
		assign rd_idx_oh_hb[gi_s] = 10'd0;
	end
`else
	for (gi_s = 0; gi_s < 28; gi_s = gi_s + 1) begin : g_rdoh_hb
		wire [3:0] rdi_s = rd_idx_l1[gi_s];
`ifdef SYNTH_KINTEX7
		for (gi_b = 0; gi_b < 10; gi_b = gi_b + 1) begin : g_roh_b
			localparam [15:0] OH_INIT = (16'h0001 << gi_b);
			(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(OH_INIT)) u_roh (
				.I0(rdi_s[0]), .I1(rdi_s[1]), .I2(rdi_s[2]), .I3(rdi_s[3]),
				.O(rd_idx_oh_hb[gi_s][gi_b])
			);
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		for (gi_b = 0; gi_b < 10; gi_b = gi_b + 1) begin : g_roh_b
			localparam [15:0] OH_INIT = (16'h0001 << gi_b);
			(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(OH_INIT)) u_roh (
				.I0(rdi_s[0]), .I1(rdi_s[1]), .I2(rdi_s[2]), .I3(rdi_s[3]),
				.O(rd_idx_oh_hb[gi_s][gi_b])
			);
		end
`else
		assign rd_idx_oh_hb[gi_s] = {
			(rdi_s == 4'd9), (rdi_s == 4'd8), (rdi_s == 4'd7), (rdi_s == 4'd6), (rdi_s == 4'd5),
			(rdi_s == 4'd4), (rdi_s == 4'd3), (rdi_s == 4'd2), (rdi_s == 4'd1), (rdi_s == 4'd0)
		};
`endif
	end
`endif
	wire [223:0] pb_rd_data, pb_p_data, pb_va_data, pb_vb_data;
	wire [127:0] pb_vd_data;
	wire [31:0] res, res_dd;
	wire [223:0] iw_full_w = {res, xi};

	for (gi_sub = 0; gi_sub < 56; gi_sub = gi_sub + 1) begin : g_pb_read
		localparam integer SL = gi_sub / 4;
		localparam integer OF = (gi_sub % 4) * 4;
		localparam integer BY = (gi_sub % 4) / 2;
		localparam integer HB = 2 * SL + BY;
		assign rd_idx_b[gi_sub] = rd_idx_l1[SL];
`ifndef SYNTH_ASIC
		assign pi_b[gi_sub]     = r_pi_rep[4 * gi_sub +: 4];
`else
		assign pi_b[gi_sub]     = 4'd0;
`endif
		assign ia_b[gi_sub]     = r_ia_rep[4 * SL +: 4];
		assign ib_b[gi_sub]     = r_ib_rep[4 * SL +: 4];

`ifdef SYNTH_ASIC
		wire [9:0] rd_oh = rd_oh_g[gi_sub / 14] & {10{r_rd_en_sub[gi_sub]}};
`else
		wire [9:0] rd_oh = rd_idx_oh_hb[HB];
`endif
		wire [9:0] va_oh = r_ia_oh[10 * HB +: 10];
		wire [9:0] vb_oh = r_ib_oh[10 * HB +: 10];
		for (gi_b = 0; gi_b < 4; gi_b = gi_b + 1) begin : g_p_mux
			localparam integer BIT_IDX = 4 * gi_sub + gi_b;
			wire [9:0] pv0 = {
				pb0[SL][9][OF + gi_b], pb0[SL][8][OF + gi_b],
				pb0[SL][7][OF + gi_b], pb0[SL][6][OF + gi_b],
				pb0[SL][5][OF + gi_b], pb0[SL][4][OF + gi_b],
				pb0[SL][3][OF + gi_b], pb0[SL][2][OF + gi_b],
				pb0[SL][1][OF + gi_b], pb0[SL][0][OF + gi_b]
			};
			wire [9:0] pv1 = {
				pb1[SL][9][OF + gi_b], pb1[SL][8][OF + gi_b],
				pb1[SL][7][OF + gi_b], pb1[SL][6][OF + gi_b],
				pb1[SL][5][OF + gi_b], pb1[SL][4][OF + gi_b],
				pb1[SL][3][OF + gi_b], pb1[SL][2][OF + gi_b],
				pb1[SL][1][OF + gi_b], pb1[SL][0][OF + gi_b]
			};
`ifdef SYNTH_ASIC
			assign pb_rd_data[BIT_IDX] = r_half_rd[SL] ? (|(rd_oh & pv1)) : (|(rd_oh & pv0));
			assign pb_va_data[BIT_IDX] = r_half_va[SL] ? (|(va_oh & pv1)) : (|(va_oh & pv0));
			assign pb_vb_data[BIT_IDX] = r_half_vb[SL] ? (|(vb_oh & pv1)) : (|(vb_oh & pv0));
			wire [9:0] pi_oh_s = r_pi_oh[10 * HB +: 10];
			wire p0_sel = |(pi_oh_s & pv0);
			wire p1_sel = |(pi_oh_s & pv1);
			assign pb_p_data[BIT_IDX] = r_pi_iw[HB] ? iw_full_w[BIT_IDX] :
				(r_half_p[SL] ? p1_sel : p0_sel);
`else
			wire h_sel_rd = r_half_v[HB][10];
			wire h_sel_ab = r_half_v_ab[HB];
			assign pb_rd_data[BIT_IDX] = h_sel_rd ? (|(rd_oh & pv1)) : (|(rd_oh & pv0));
			assign pb_va_data[BIT_IDX] = h_sel_ab ? (|(va_oh & pv1)) : (|(va_oh & pv0));
			assign pb_vb_data[BIT_IDX] = h_sel_ab ? (|(vb_oh & pv1)) : (|(vb_oh & pv0));
			wire [9:0] pv = {
				pb_cur[SL][9][OF + gi_b], pb_cur[SL][8][OF + gi_b],
				pb_cur[SL][7][OF + gi_b], pb_cur[SL][6][OF + gi_b],
				pb_cur[SL][5][OF + gi_b], pb_cur[SL][4][OF + gi_b],
				pb_cur[SL][3][OF + gi_b], pb_cur[SL][2][OF + gi_b],
				pb_cur[SL][1][OF + gi_b], pb_cur[SL][0][OF + gi_b]
			};
			(* keep = "true" *) wire p_lo4  = pv[{2'b00, pi_b[gi_sub][1:0]}];
			(* keep = "true" *) wire p_mid4 = pv[{2'b01, pi_b[gi_sub][1:0]}];
			(* keep = "true" *) wire p_hi2  = pi_b[gi_sub][0] ? pv[9] : pv[8];
			assign pb_p_data[BIT_IDX] = (pi_b[gi_sub][3:2] == 2'b11) ? iw_full_w[BIT_IDX] :
				(pi_b[gi_sub][3] ? p_hi2 : (pi_b[gi_sub][2] ? p_mid4 : p_lo4));
`endif
		end
	end
	for (gi_sub = 0; gi_sub < 32; gi_sub = gi_sub + 1) begin : g_vd_read
		localparam integer SL = gi_sub / 4;
		localparam integer OF = (gi_sub % 4) * 4;
		localparam integer BY = (gi_sub % 4) / 2;
		localparam integer HB = 2 * SL + BY;
		assign i_b[gi_sub] = r_i_rep[4 * (gi_sub / 8) +: 4];
		wire [9:0] vd_oh = r_i_oh[10 * gi_sub +: 10];
		for (gi_b = 0; gi_b < 4; gi_b = gi_b + 1) begin : g_vd_b
			wire [9:0] dv0 = {
				pb0[SL][9][OF + gi_b], pb0[SL][8][OF + gi_b],
				pb0[SL][7][OF + gi_b], pb0[SL][6][OF + gi_b],
				pb0[SL][5][OF + gi_b], pb0[SL][4][OF + gi_b],
				pb0[SL][3][OF + gi_b], pb0[SL][2][OF + gi_b],
				pb0[SL][1][OF + gi_b], pb0[SL][0][OF + gi_b]
			};
			wire [9:0] dv1 = {
				pb1[SL][9][OF + gi_b], pb1[SL][8][OF + gi_b],
				pb1[SL][7][OF + gi_b], pb1[SL][6][OF + gi_b],
				pb1[SL][5][OF + gi_b], pb1[SL][4][OF + gi_b],
				pb1[SL][3][OF + gi_b], pb1[SL][2][OF + gi_b],
				pb1[SL][1][OF + gi_b], pb1[SL][0][OF + gi_b]
			};
`ifdef SYNTH_ASIC
			assign pb_vd_data[4 * gi_sub + gi_b] = r_half_vd[gi_sub] ? (|(vd_oh & dv1)) : (|(vd_oh & dv0));
`else
			assign pb_vd_data[4 * gi_sub + gi_b] = r_half_v[HB][10] ? (|(vd_oh & dv1)) : (|(vd_oh & dv0));
`endif
		end
	end
	endgenerate

	/* Buffered edge vertices for intersection */
	reg [223:0] r_va, r_vb;
	wire [127:0] vd = r_vd;
	wire [31:0] g_c, g_sc, g_of;
	wire gy_raw = (plane == 3'd5) || (plane == 3'd6);
	generate
	for (gi_s = 0; gi_s < 4; gi_s = gi_s + 1) begin : g_gy_mux
		assign g_c[8 * gi_s +: 8]  = r_gy_c[gi_s]  ? vd[32 + 8 * gi_s +: 8] : vd[8 * gi_s +: 8];
		assign g_sc[8 * gi_s +: 8] = r_gy_sc[gi_s] ? vp[32 + 8 * gi_s +: 8] : vp[8 * gi_s +: 8];
		assign g_of[8 * gi_s +: 8] = r_gy_of[gi_s] ? vp[96 + 8 * gi_s +: 8] : vp[64 + 8 * gi_s +: 8];
	end
	endgenerate

	wire [31:0] a_c, b_c, d_a, d_b;
	generate
	for (gi_s = 0; gi_s < 4; gi_s = gi_s + 1) begin : g_ab_mux
		wire [7:0] va_w [0:6];
		wire [7:0] vb_w [0:6];
		for (gi_v = 0; gi_v < 7; gi_v = gi_v + 1) begin : g_ab_w
			assign va_w[gi_v] = r_va[32 * gi_v + 8 * gi_s +: 8];
			assign vb_w[gi_v] = r_vb[32 * gi_v + 8 * gi_s +: 8];
		end
		assign a_c[8 * gi_s +: 8] = va_w[r_c_va[3 * gi_s +: 3]];
		assign b_c[8 * gi_s +: 8] = vb_w[r_c_vb[3 * gi_s +: 3]];
`ifdef SYNTH_ASIC
		for (gi_b = 0; gi_b < 8; gi_b = gi_b + 1) begin : g_dab_bit
			wire [9:0] dd_col = {
				dd[9][8 * gi_s + gi_b], dd[8][8 * gi_s + gi_b],
				dd[7][8 * gi_s + gi_b], dd[6][8 * gi_s + gi_b],
				dd[5][8 * gi_s + gi_b], dd[4][8 * gi_s + gi_b],
				dd[3][8 * gi_s + gi_b], dd[2][8 * gi_s + gi_b],
				dd[1][8 * gi_s + gi_b], dd[0][8 * gi_s + gi_b]
			};
			assign d_a[8 * gi_s + gi_b] = |(r_ia_da_oh[10 * gi_s +: 10] & dd_col);
			assign d_b[8 * gi_s + gi_b] = |(r_ib_db_oh[10 * gi_s +: 10] & dd_col);
		end
`else
		assign d_a[8 * gi_s +: 8] = dd[r_ia_da[4 * gi_s +: 4]][8 * gi_s +: 8];
		assign d_b[8 * gi_s +: 8] = dd[r_ib_db[4 * gi_s +: 4]][8 * gi_s +: 8];
`endif
	end
	endgenerate

	reg [1:0] op;	/* 0 fadd, 1 fmul, 2 fdiv */
	wire [31:0] op_a, op_b;
	reg op_sub;

	always @(*) begin
		op = 2'd0;
		op_sub = 1'b0;
		if (st == S_DOP) begin
			case (plane)
			3'd0: op_sub = 1'b1;
			3'd2: op_sub = 1'b1;
			default:
				case (ph)
				3'd0, 3'd1, 3'd3: op = 2'd1;
				3'd2: op = 2'd0;
				default: op_sub = plane == 3'd3 || plane == 3'd5;
				endcase
			endcase
		end else begin
			case (ph)
			3'd0: op_sub = 1'b1;
			3'd1: op = 2'd2;
			3'd2: op_sub = 1'b1;
			3'd3: op = 2'd1;
			default: op = 2'd0;
			endcase
		end
	end

`ifdef SYNTH_ASIC
	wire [31:0] op_a_add, op_b_add, op_a_md, op_b_md;
`endif
	generate
	for (gi_s = 0; gi_s < 8; gi_s = gi_s + 1) begin : g_op_slice
		wire st_dop_a = r_st_dop_a[gi_s];
		wire st_dop_b = r_st_dop_b[gi_s];
		wire [2:0] pl_a  = r_plane_a[3 * gi_s +: 3];
		wire [2:0] ph_sa = r_ph_a[3 * gi_s +: 3];
`ifdef SYNTH_ASIC
	wire [2:0] pl_b  = r_plane_b[3 * (gi_s / 2) +: 3];
`else
	wire [2:0] pl_b  = r_plane_b[3 * gi_s +: 3];
`endif
		wire [2:0] ph_sb = r_ph_b[3 * gi_s +: 3];
		(* keep = "true" *) reg [3:0] sl_a_dop, sl_b_dop;
		always @(*) begin
			case (pl_a)
			3'd0: sl_a_dop = vd[96 + 4 * gi_s +: 4];
			3'd2: sl_a_dop = vd[96 + 4 * gi_s +: 4];
			default:
				case (ph_sa)
				3'd0: sl_a_dop = g_of[4 * gi_s +: 4];
				3'd1: sl_a_dop = g_sc[4 * gi_s +: 4];
				3'd2: sl_a_dop = t0[4 * gi_s +: 4];
				3'd3: sl_a_dop = GUARD[4 * gi_s +: 4];
				default: sl_a_dop = t1[4 * gi_s +: 4];
				endcase
			endcase

			case (pl_b)
			3'd0: sl_b_dop = EPS[4 * gi_s +: 4];
			3'd2: sl_b_dop = vd[64 + 4 * gi_s +: 4];
			default:
				case (ph_sb)
				3'd0: sl_b_dop = vd[96 + 4 * gi_s +: 4];
				3'd1: sl_b_dop = g_c[4 * gi_s +: 4];
				3'd2: sl_b_dop = t1[4 * gi_s +: 4];
				3'd3: sl_b_dop = vd[96 + 4 * gi_s +: 4];
				default: sl_b_dop = t0[4 * gi_s +: 4];
				endcase
			endcase
		end
		(* keep = "true" *) wire [3:0] sl_a_dba = ph_sa[2] ? a_c[4 * gi_s +: 4] :
			(ph_sa[1] ? b_c[4 * gi_s +: 4] : d_a[4 * gi_s +: 4]);
		(* keep = "true" *) wire iop_t0_a = !st_dop_a && (ph_sa == 3'd3);
		assign op_a[4 * gi_s +: 4] = st_dop_a ? sl_a_dop :
			(iop_t0_a ? t0[4 * gi_s +: 4] : sl_a_dba);

		(* keep = "true" *) wire [3:0] sl_b_even = ph_sb[2] ? t0[4 * gi_s +: 4] :
			(ph_sb[1] ? a_c[4 * gi_s +: 4] : d_b[4 * gi_s +: 4]);
		(* keep = "true" *) wire [3:0] sl_b_odd = ph_sb[1] ? t1[4 * gi_s +: 4] : t0[4 * gi_s +: 4];
		assign op_b[4 * gi_s +: 4] = st_dop_b ? sl_b_dop :
			(ph_sb[0] ? sl_b_odd : sl_b_even);
`ifdef SYNTH_ASIC
		assign op_a_add[4 * gi_s +: 4] = op_a[4 * gi_s +: 4];
		assign op_b_add[4 * gi_s +: 4] = op_b[4 * gi_s +: 4];
		wire st_dop_am = r_st_dop_a_md[gi_s];
		wire st_dop_bm = r_st_dop_b_md[gi_s];
		wire [2:0] pl_am  = r_plane_md_a[3 * gi_s +: 3];
		wire [2:0] ph_sam = r_ph_md_a[3 * gi_s +: 3];
		wire [2:0] pl_bm  = r_plane_md_b[3 * gi_s +: 3];
		wire [2:0] ph_sbm = r_ph_md_b[3 * gi_s +: 3];
		(* keep = "true" *) reg [3:0] sl_am_dop, sl_bm_dop;
		always @(*) begin
			case (pl_am)
			3'd0: sl_am_dop = vd[96 + 4 * gi_s +: 4];
			3'd2: sl_am_dop = vd[96 + 4 * gi_s +: 4];
			default:
				case (ph_sam)
				3'd0: sl_am_dop = g_of[4 * gi_s +: 4];
				3'd1: sl_am_dop = g_sc[4 * gi_s +: 4];
				3'd2: sl_am_dop = t0[4 * gi_s +: 4];
				3'd3: sl_am_dop = GUARD[4 * gi_s +: 4];
				default: sl_am_dop = t1[4 * gi_s +: 4];
				endcase
			endcase

			case (pl_bm)
			3'd0: sl_bm_dop = EPS[4 * gi_s +: 4];
			3'd2: sl_bm_dop = vd[64 + 4 * gi_s +: 4];
			default:
				case (ph_sbm)
				3'd0: sl_bm_dop = vd[96 + 4 * gi_s +: 4];
				3'd1: sl_bm_dop = g_c[4 * gi_s +: 4];
				3'd2: sl_bm_dop = t1[4 * gi_s +: 4];
				3'd3: sl_bm_dop = vd[96 + 4 * gi_s +: 4];
				default: sl_bm_dop = t0[4 * gi_s +: 4];
				endcase
			endcase
		end
		(* keep = "true" *) wire [3:0] sl_am_dba = ph_sam[2] ? a_c[4 * gi_s +: 4] :
			(ph_sam[1] ? b_c[4 * gi_s +: 4] : d_a[4 * gi_s +: 4]);
		(* keep = "true" *) wire iop_t0_am = !st_dop_am && (ph_sam == 3'd3);
		assign op_a_md[4 * gi_s +: 4] = st_dop_am ? sl_am_dop :
			(iop_t0_am ? t0[4 * gi_s +: 4] : sl_am_dba);

		(* keep = "true" *) wire [3:0] sl_bm_even = ph_sbm[2] ? t0[4 * gi_s +: 4] :
			(ph_sbm[1] ? a_c[4 * gi_s +: 4] : d_b[4 * gi_s +: 4]);
		(* keep = "true" *) wire [3:0] sl_bm_odd = ph_sbm[1] ? t1[4 * gi_s +: 4] : t0[4 * gi_s +: 4];
		assign op_b_md[4 * gi_s +: 4] = st_dop_bm ? sl_bm_dop :
			(ph_sbm[0] ? sl_bm_odd : sl_bm_even);
`endif
	end
	endgenerate

	wire fa_o, fm_o, fd_o, fd_busy;
	wire [31:0] fa_r, fm_r, fd_r;
	reg r_fa_v, r_fm_v, r_fd_v;
	(* keep = "true", dont_touch = "true" *) reg [31:0] r_op_a, r_op_b, r_op_a_mul, r_op_b_mul, r_op_a_div, r_op_b_div;
	reg r_op_sub;
`ifdef SYNTH_ASIC
	atg_rx_fadd_asic #(.LAT(4)) fadd (
		.clk(clk), .rst_n(rst_n), .i_valid(r_fa_v),
		.i_a0(r_op_a_fa[0  +: 32]), .i_a1(r_op_a_fa[32 +: 32]), .i_a2(r_op_a_fa[64  +: 32]), .i_a3(r_op_a_fa[96  +: 32]),
		.i_a4(r_op_a_fa[128+: 32]), .i_a5(r_op_a_fa[160+: 32]), .i_a6(r_op_a_fa[192 +: 32]), .i_a7(r_op_a_fa[224 +: 32]),
		.i_a8(r_op_a_fa[256+: 32]), .i_a9(r_op_a_fa[288+: 32]), .i_a10(r_op_a_fa[320+: 32]), .i_a11(r_op_a_fa[352+: 32]),
		.i_b0(r_op_b_fa[0  +: 32]), .i_b1(r_op_b_fa[32 +: 32]), .i_b2(r_op_b_fa[64  +: 32]), .i_b3(r_op_b_fa[96  +: 32]),
		.i_b4(r_op_b_fa[128+: 32]), .i_b5(r_op_b_fa[160+: 32]), .i_b6(r_op_b_fa[192 +: 32]), .i_b7(r_op_b_fa[224 +: 32]),
		.i_b8(r_op_b_fa[256+: 32]), .i_b9(r_op_b_fa[288+: 32]), .i_b10(r_op_b_fa[320+: 32]), .i_b11(r_op_b_fa[352+: 32]),
		.i_sub_v(r_op_sub_fa), .o_valid(fa_o), .o_r(fa_r)
	);
	atg_rx_fmul_asic #(.LAT(4)) fmul (
		.clk(clk), .rst_n(rst_n), .i_valid(r_fm_v),
		.i_a0(r_op_a_fm[0  +: 32]), .i_a1(r_op_a_fm[32 +: 32]), .i_a2(r_op_a_fm[64  +: 32]),
		.i_a3(r_op_a_fm[96 +: 32]), .i_a4(r_op_a_fm[128+: 32]), .i_a5(r_op_a_fm[160 +: 32]),
		.i_b0(r_op_b_fm[0  +: 32]), .i_b1(r_op_b_fm[32 +: 32]), .i_b2(r_op_b_fm[64  +: 32]),
		.i_b3(r_op_b_fm[96 +: 32]), .i_b4(r_op_b_fm[128+: 32]), .i_b5(r_op_b_fm[160 +: 32]),
		.o_valid(fm_o), .o_r(fm_r)
	);
	wire unused_op_orig = &{1'b0, op_a, op_b};
`else
	atg_rx_fadd #(.LAT(4)) fadd (.clk(clk), .rst_n(rst_n), .i_valid(r_fa_v), .i_a(r_op_a),
		.i_b(r_op_b), .i_sub(r_op_sub), .o_valid(fa_o), .o_r(fa_r));
	atg_rx_fmul #(.LAT(4)) fmul (.clk(clk), .rst_n(rst_n), .i_valid(r_fm_v), .i_a(r_op_a_mul),
		.i_b(r_op_b_mul), .o_valid(fm_o), .o_r(fm_r));
`endif
	atg_rx_fdiv fdiv (.clk(clk), .rst_n(rst_n), .i_start(r_fd_v), .i_a(r_op_a_div),
		.i_b(r_op_b_div), .busy(fd_busy), .o_done(fd_o), .o_r(fd_r));

	wire [2:0] cmd_valid_b;
`ifdef SYNTH_ASIC
	wire [15:0] res_v_b_asic;
	genvar g_rva;
	generate
	for (g_rva = 0; g_rva < 16; g_rva = g_rva + 1) begin : g_rv_asic
		assign res_v_b_asic[g_rva] = r_act_fa_rv[g_rva] ? fa_o : (r_act_fm_rv[g_rva] ? fm_o : fd_o);
	end
	endgenerate
	wire [6:0] res_v_b = res_v_b_asic[6:0];
	wire res_v_raw = 1'b0;
	assign cmd_valid_b = {3{cmd_valid}};
`else
	wire res_v_raw = fa_o || fm_o || fd_o;
	wire [6:0] res_v_b;
`ifdef SYNTH_KINTEX7
	genvar g_rv;
	generate
	for (g_rv = 0; g_rv < 7; g_rv = g_rv + 1) begin : g_rv_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_rvb (.I0(res_v_raw), .O(res_v_b[g_rv]));
	end
	endgenerate
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_cmv0 (.I0(cmd_valid), .O(cmd_valid_b[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_cmv1 (.I0(cmd_valid), .O(cmd_valid_b[1]));
	assign cmd_valid_b[2] = 1'b0;
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar g_rv;
	generate
	for (g_rv = 0; g_rv < 7; g_rv = g_rv + 1) begin : g_rv_buf
		assign res_v_b[g_rv] = res_v_raw;
	end
	endgenerate
	assign cmd_valid_b[0] = cmd_valid;
	assign cmd_valid_b[1] = cmd_valid;
	assign cmd_valid_b[2] = 1'b0;
`else
	assign res_v_b     = {7{res_v_raw}};
	assign cmd_valid_b = {3{cmd_valid}};
`endif
`endif

	generate
	for (gi_s = 0; gi_s < 4; gi_s = gi_s + 1) begin : g_res_mux
`ifdef SYNTH_ASIC
		assign res[8 * gi_s +: 8] = r_act_fa[gi_s] ? fa_r[8 * gi_s +: 8] :
			r_act_fm[gi_s] ? fm_r[8 * gi_s +: 8] : fd_r[8 * gi_s +: 8];
		assign res_dd[8 * gi_s +: 8] = r_act_fa[4 + gi_s] ? fa_r[8 * gi_s +: 8] :
			r_act_fm[4 + gi_s] ? fm_r[8 * gi_s +: 8] : fd_r[8 * gi_s +: 8];
`else
		wire fa_s, fm_s, fa_d, fm_d;
`ifdef SYNTH_KINTEX7
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fas (.I0(fa_o), .O(fa_s));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fms (.I0(fm_o), .O(fm_s));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fad (.I0(fa_o), .O(fa_d));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fmd (.I0(fm_o), .O(fm_d));
`else
		assign fa_s = fa_o;
		assign fm_s = fm_o;
		assign fa_d = fa_o;
		assign fm_d = fm_o;
`endif
		assign res[8 * gi_s +: 8] = fa_s ? fa_r[8 * gi_s +: 8] :
			fm_s ? fm_r[8 * gi_s +: 8] : fd_r[8 * gi_s +: 8];
		assign res_dd[8 * gi_s +: 8] = fa_d ? fa_r[8 * gi_s +: 8] :
			fm_d ? fm_r[8 * gi_s +: 8] : fd_r[8 * gi_s +: 8];
`endif
	end
	endgenerate

	/* the last operation of a distance: planes 0 and 2 have one, 3-6 five */
	wire d_last = plane == 3'd0 || plane == 3'd2 || ph == 3'd4;

	wire cmd_ready_w;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT3 #(.INIT(8'h01)) u_cmdrdy (.I0(st[0]), .I1(st[1]), .I2(st[2]), .O(cmd_ready_w));
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *) LUT3 #(.INIT(8'h01)) u_cmdrdy (.I0(st[0]), .I1(st[1]), .I2(st[2]), .O(cmd_ready_w));
`else
	assign cmd_ready_w = (st == S_IDLE);
`endif
	assign cmd_ready = cmd_ready_w;

	/* Split clock enables for 32-bit, 128-bit, and 224-bit datapath registers (max 16 FFs per CE) */
	wire op_we_raw = ((st == S_DOP) && (plane != 3'd1)) || ((st == S_IOP) && iop_rdy);
	wire opa_we_lo, opa_we_hi, opb_we_lo, opb_we_hi, op_we_sub;
	wire opa_we_m_lo, opa_we_m_hi, opb_we_m_lo, opb_we_m_hi;
	wire opa_we_d_lo, opa_we_d_hi, opb_we_d_lo, opb_we_d_hi;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_opal  (.I0(op_we_raw), .O(opa_we_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_opah  (.I0(op_we_raw), .O(opa_we_hi));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_opbl  (.I0(op_we_raw), .O(opb_we_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_opbh  (.I0(op_we_raw), .O(opb_we_hi));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_opml  (.I0(op_we_raw), .O(opa_we_m_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_opmh  (.I0(op_we_raw), .O(opa_we_m_hi));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_opbml (.I0(op_we_raw), .O(opb_we_m_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_opbmh (.I0(op_we_raw), .O(opb_we_m_hi));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_opdl  (.I0(op_we_raw), .O(opa_we_d_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_opdh  (.I0(op_we_raw), .O(opa_we_d_hi));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_opbdl (.I0(op_we_raw), .O(opb_we_d_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_opbdh (.I0(op_we_raw), .O(opb_we_d_hi));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_opsub (.I0(op_we_raw), .O(op_we_sub));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign opa_we_lo = op_we_raw;
	assign opa_we_hi = op_we_raw;
	assign opb_we_lo = op_we_raw;
	assign opb_we_hi = op_we_raw;
	assign opa_we_m_lo = op_we_raw;
	assign opa_we_m_hi = op_we_raw;
	assign opb_we_m_lo = op_we_raw;
	assign opb_we_m_hi = op_we_raw;
	assign opa_we_d_lo = op_we_raw;
	assign opa_we_d_hi = op_we_raw;
	assign opb_we_d_lo = op_we_raw;
	assign opb_we_d_hi = op_we_raw;
	assign op_we_sub = op_we_raw;
`else
	assign opa_we_lo = op_we_raw; assign opa_we_hi = op_we_raw;
	assign opb_we_lo = op_we_raw; assign opb_we_hi = op_we_raw;
	assign opa_we_m_lo = op_we_raw; assign opa_we_m_hi = op_we_raw;
	assign opb_we_m_lo = op_we_raw; assign opb_we_m_hi = op_we_raw;
	assign opa_we_d_lo = op_we_raw; assign opa_we_d_hi = op_we_raw;
	assign opb_we_d_lo = op_we_raw; assign opb_we_d_hi = op_we_raw;
	assign op_we_sub = op_we_raw;
`endif

`ifdef SYNTH_ASIC
	wire t0_en = ((st == S_DW) && !r_d_last_b && (ph == 3'd0 || ph == 3'd2)) ||
		((st == S_IW) && (ph == 3'd0 || ph == 3'd2 || ph == 3'd3));
	wire t1_en = ((st == S_DW) && !r_d_last_b && !(ph == 3'd0 || ph == 3'd2)) ||
		((st == S_IW) && (ph == 3'd1));
`else
	wire t0_en = ((st == S_DW) && !r_d_last && (ph == 3'd0 || ph == 3'd2)) ||
		((st == S_IW) && (ph == 3'd0 || ph == 3'd2 || ph == 3'd3));
	wire t1_en = ((st == S_DW) && !r_d_last && !(ph == 3'd0 || ph == 3'd2)) ||
		((st == S_IW) && (ph == 3'd1));
`endif
	wire t0_we_lo_r = t0_en && res_v_b[0];
	wire t1_we_lo_r = t1_en && res_v_b[0];
	wire t0_we_lo, t0_we_hi, t1_we_lo, t1_we_hi;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_t0l (.I0(t0_we_lo_r), .O(t0_we_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_t0h (.I0(t0_we_lo_r), .O(t0_we_hi));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_t1l (.I0(t1_we_lo_r), .O(t1_we_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_t1h (.I0(t1_we_lo_r), .O(t1_we_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign t0_we_lo = t0_we_lo_r;
	assign t0_we_hi = t0_we_lo_r;
	assign t1_we_lo = t1_we_lo_r;
	assign t1_we_hi = t1_we_lo_r;
`else
	assign t0_we_lo = t0_we_lo_r; assign t0_we_hi = t0_we_lo_r;
	assign t1_we_lo = t1_we_lo_r; assign t1_we_hi = t1_we_lo_r;
`endif

	wire vd_we_raw  = (st == S_DFETCH);
	wire vab_we_raw = (st == S_IOP) && iop_rdy && (ph == 3'd0);
`ifdef SYNTH_ASIC
	(* keep = "true" *) wire pbp_cut_en    = (st == S_CUT) && !r_cut_end_v[5] && (r_cdone_b == 2'd0);
`else
	(* keep = "true" *) wire pbp_cut_en    = (st == S_CUT) && !r_cut_end && (cdone == 2'd0);
`endif
	(* keep = "true" *) wire pbp_iw_phc    = (ph == 3'd4) && (c == 3'd6);
	(* keep = "true" *) wire pbp_iw_en_pre = (st == S_IW) && pbp_iw_phc;

	wire vab_we_l1_a = vab_we_raw;
	wire vab_we_l1_b = vab_we_raw;

	/* 2-LUT explicit tree for cin(fa_r) and cin(r_vd[95:64]) + 1-LUT mux into r_ins (<= 3-4 LUTs total) */
	(* keep = "true" *) wire fa_m0 = (&fa_r[30:29]) && (fa_r[3:0]   != 4'd0);
	(* keep = "true" *) wire fa_m1 = (&fa_r[30:29]) && (fa_r[7:4]   != 4'd0);
	(* keep = "true" *) wire fa_m2 = (&fa_r[30:29]) && (fa_r[11:8]  != 4'd0);
	(* keep = "true" *) wire fa_m3 = (&fa_r[30:29]) && (fa_r[15:12] != 4'd0);
	(* keep = "true" *) wire fa_m4 = (&fa_r[30:29]) && (fa_r[19:16] != 4'd0);
	(* keep = "true" *) wire fa_m5 = (&fa_r[30:29]) && (fa_r[22:20] != 3'd0);
	(* keep = "true" *) wire fa_ef = (&fa_r[28:23]);
	(* keep = "true" *) wire fa_nh = fa_r[31] && (fa_r[30:26] != 5'd0);
	(* keep = "true" *) wire fa_nl = fa_r[31] && (fa_r[25:23] != 3'd0);
	(* keep = "true" *) wire fa_bad0 = fa_ef && (fa_m0 || fa_m1 || fa_m2 || fa_m3 || fa_m4);
	(* keep = "true" *) wire fa_bad1 = (fa_ef && fa_m5) || fa_nh || fa_nl;

	(* keep = "true" *) wire vd_m0 = (&r_vd[94:93]) && (r_vd[67:64] != 4'd0);
	(* keep = "true" *) wire vd_m1 = (&r_vd[94:93]) && (r_vd[71:68] != 4'd0);
	(* keep = "true" *) wire vd_m2 = (&r_vd[94:93]) && (r_vd[75:72] != 4'd0);
	(* keep = "true" *) wire vd_m3 = (&r_vd[94:93]) && (r_vd[79:76] != 4'd0);
	(* keep = "true" *) wire vd_m4 = (&r_vd[94:93]) && (r_vd[83:80] != 4'd0);
	(* keep = "true" *) wire vd_m5 = (&r_vd[94:93]) && (r_vd[86:84] != 3'd0);
	(* keep = "true" *) wire vd_ef = (&r_vd[92:87]);
	(* keep = "true" *) wire vd_nh = r_vd[95] && (r_vd[94:90] != 5'd0);
	(* keep = "true" *) wire vd_nl = r_vd[95] && (r_vd[89:87] != 3'd0);
	(* keep = "true" *) wire vd_bad0 = vd_ef && (vd_m0 || vd_m1 || vd_m2 || vd_m3 || vd_m4);
	(* keep = "true" *) wire vd_bad1 = (vd_ef && vd_m5) || vd_nh || vd_nl;

	wire ins_wdata = r_st_dop_ins ? (!vd_bad0 && !vd_bad1) : (!fa_bad0 && !fa_bad1);

	wire [1:0] vab_we_mid_a, vab_we_mid_b, pbp_we_mid;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_vama0 (.I0(vab_we_l1_a), .O(vab_we_mid_a[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_vama1 (.I0(vab_we_l1_a), .O(vab_we_mid_a[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_vamb0 (.I0(vab_we_l1_b), .O(vab_we_mid_b[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_vamb1 (.I0(vab_we_l1_b), .O(vab_we_mid_b[1]));
	(* keep = "true", dont_touch = "true" *) LUT6 #(.INIT(64'hF8F8F8F8F8F8F888)) u_pbpm0 (
		.I0(pbp_cut_en), .I1(r_ins_pbp), .I2(pbp_iw_en_pre), .I3(fa_o), .I4(fm_o), .I5(fd_o), .O(pbp_we_mid[0])
	);
	(* keep = "true", dont_touch = "true" *) LUT6 #(.INIT(64'hF8F8F8F8F8F8F888)) u_pbpm1 (
		.I0(pbp_cut_en), .I1(r_ins_pbp), .I2(pbp_iw_en_pre), .I3(fa_o), .I4(fm_o), .I5(fd_o), .O(pbp_we_mid[1])
	);
`elsif SYNTH_KINTEX_ULTRASCALE
	assign vab_we_mid_a[0] = vab_we_l1_a;
	assign vab_we_mid_a[1] = vab_we_l1_a;
	assign vab_we_mid_b[0] = vab_we_l1_b;
	assign vab_we_mid_b[1] = vab_we_l1_b;
	(* keep = "true", dont_touch = "true" *) LUT6 #(.INIT(64'hF8F8F8F8F8F8F888)) u_pbpm0 (
		.I0(pbp_cut_en), .I1(r_ins_pbp), .I2(pbp_iw_en_pre), .I3(fa_o), .I4(fm_o), .I5(fd_o), .O(pbp_we_mid[0])
	);
	(* keep = "true", dont_touch = "true" *) LUT6 #(.INIT(64'hF8F8F8F8F8F8F888)) u_pbpm1 (
		.I0(pbp_cut_en), .I1(r_ins_pbp), .I2(pbp_iw_en_pre), .I3(fa_o), .I4(fm_o), .I5(fd_o), .O(pbp_we_mid[1])
	);
`else
	assign vab_we_mid_a  = {2{vab_we_l1_a}};
	assign vab_we_mid_b  = {2{vab_we_l1_b}};
	assign pbp_we_mid    = {2{(pbp_cut_en && r_ins_pbp) || (pbp_iw_en_pre && (fa_o || fm_o || fd_o))}};
`endif
	generate
	for (gi_s = 0; gi_s < 8; gi_s = gi_s + 1) begin : g_vd_reg
		wire vd_we;
`ifdef SYNTH_KINTEX7
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_vdwe (.I0(vd_we_raw), .O(vd_we));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign vd_we = vd_we_raw;
`elsif SYNTH_ASIC
		assign vd_we = r_st_dfetch_vd[gi_s];
`else
		assign vd_we = vd_we_raw;
`endif
		always @(posedge clk) begin
			if (vd_we)
				r_vd[16 * gi_s +: 16] <= pb_vd_data[16 * gi_s +: 16];
		end
	end
	for (gi_v = 0; gi_v < 10; gi_v = gi_v + 1) begin : g_dd_reg
		wire sel_dop_lo0 = r_st_dop_dd_lo[2 * gi_v];
		wire sel_dop_lo1 = r_st_dop_dd_lo[2 * gi_v + 1];
		wire sel_dop_hi0 = r_st_dop_dd_hi[2 * gi_v];
		wire sel_dop_hi1 = r_st_dop_dd_hi[2 * gi_v + 1];
`ifdef SYNTH_ASIC
		wire dd_we_lo = r_dd_dop_en_lo[gi_v] || r_fa_s4_dd_lo[gi_v];
		wire dd_we_hi = r_dd_dop_en_hi[gi_v] || r_fa_s4_dd_hi[gi_v];
		wire ins_we   = r_dd_dop_en_ins[gi_v] || r_fa_s4_ins[gi_v];
`else
		(* keep = "true" *) wire dd_dop = (st == S_DOP) && (plane == 3'd1) && (i == gi_v[3:0]);
		(* keep = "true" *) wire dd_dw  = (st == S_DW)  && r_d_last        && (i == gi_v[3:0]);
		wire dd_we_lo_r = dd_dop || (dd_dw && res_v_b[0]);
		wire dd_we_hi_r = dd_dop || (dd_dw && res_v_b[1]);
		wire dd_we_lo, dd_we_hi;
`ifdef SYNTH_KINTEX7
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ddwl (.I0(dd_we_lo_r), .O(dd_we_lo));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ddwh (.I0(dd_we_hi_r), .O(dd_we_hi));
`else
		assign dd_we_lo = dd_we_lo_r;
		assign dd_we_hi = dd_we_hi_r;
`endif
		wire ins_we   = dd_dop || (dd_dw && res_v_b[4]);
`endif
		always @(posedge clk or posedge rst_sync) begin
			if (rst_sync)
				r_ins[gi_v] <= 1'b0;
			else if (ins_we)
				r_ins[gi_v] <= ins_wdata;
		end
		always @(posedge clk) begin
			if (dd_we_lo) begin
				dd[gi_v][7:0]   <= sel_dop_lo0 ? r_vd[71:64] : res_dd[7:0];
				dd[gi_v][15:8]  <= sel_dop_lo1 ? r_vd[79:72] : res_dd[15:8];
			end
			if (dd_we_hi) begin
				dd[gi_v][23:16] <= sel_dop_hi0 ? r_vd[87:80] : res_dd[23:16];
				dd[gi_v][31:24] <= sel_dop_hi1 ? r_vd[95:88] : res_dd[31:24];
			end
		end
	end
	for (gi_v = 0; gi_v < 6; gi_v = gi_v + 1) begin : g_xi_reg
`ifdef SYNTH_ASIC
		wire xi_we_lo = r_fa_s4_xi_lo[gi_v];
		wire xi_we_hi = r_fa_s4_xi_hi[gi_v];
`else
		(* keep = "true" *) wire xi_en = (st == S_IW) && (ph == 3'd4) && (c == gi_v[2:0]);
		wire xi_we_lo_r = xi_en && res_v_b[2];
		wire xi_we_lo, xi_we_hi;
`ifdef SYNTH_KINTEX7
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_xil (.I0(xi_we_lo_r), .O(xi_we_lo));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_xih (.I0(xi_we_lo_r), .O(xi_we_hi));
`else
		assign xi_we_lo = xi_we_lo_r;
		assign xi_we_hi = xi_we_lo_r;
`endif
`endif
		always @(posedge clk) begin
			if (xi_we_lo)
				xi[32 * gi_v +: 16] <= res[15:0];
			if (xi_we_hi)
				xi[32 * gi_v + 16 +: 16] <= res[31:16];
		end
	end
	for (gi_s = 0; gi_s < 14; gi_s = gi_s + 1) begin : g_wide_regs
		wire va_we, vb_we, pbp_we;
`ifdef SYNTH_KINTEX7
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_vaw  (.I0(vab_we_mid_a[gi_s / 7]), .O(va_we));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_vbw  (.I0(vab_we_mid_b[gi_s / 7]), .O(vb_we));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pbpw (.I0(pbp_we_mid[gi_s / 7]),   .O(pbp_we));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign va_we = vab_we_mid_a[gi_s / 7];
		assign vb_we = vab_we_mid_b[gi_s / 7];
		assign pbp_we = pbp_we_mid[gi_s / 7];
`elsif SYNTH_ASIC
		assign va_we  = r_va_we[gi_s];
		assign vb_we  = r_vb_we[gi_s];
		assign pbp_we = r_pbp_cut_en[gi_s] || r_pbp_iw_en[gi_s];
`else
		assign va_we  = vab_we_mid_a[gi_s / 7];
		assign vb_we  = vab_we_mid_b[gi_s / 7];
		assign pbp_we = pbp_we_mid[gi_s / 7];
`endif

		always @(posedge clk) begin
			if (va_we)
				r_va[16 * gi_s +: 16] <= pb_va_data[16 * gi_s +: 16];
			if (vb_we)
				r_vb[16 * gi_s +: 16] <= pb_vb_data[16 * gi_s +: 16];
			if (pbp_we)
				r_pbp[16 * gi_s +: 16] <= pb_p_data[16 * gi_s +: 16];
		end
	end
	endgenerate

	/* Single-cycle shadow copies (async rst_sync keeps rst_n out of D/E/SRST) */
`ifdef SYNTH_ASIC
	wire nh_v    = ((r_st_fsm_c == S_CUT && !r_cdone_d[0] && r_cut_end_v[1]) ? !half : half);
	wire nh_v_ld = ((r_st_fsm_d == S_CUT && !r_cdone_d[2] && r_cut_end_v[4]) ? !r_half_b[3] : r_half_b[3]);
	wire nh_w0   = ((r_st_fsm_c == S_CUT && !r_cdone_d[0] && r_cut_end_v[1]) ? !half : half);
	wire nh_w1   = ((r_st_fsm_c == S_CUT && !r_cdone_d[0] && r_cut_end_v[1]) ? !half : half);
	wire nh_d0_a = ((r_st_fsm_a == S_CUT && !r_cdone_d[1] && r_cut_end_v[2]) ? !half : half);
	wire nh_d0_b = ((r_st_fsm_b == S_CUT && !r_cdone_d[1] && r_cut_end_v[3]) ? !half : half);
	wire nh_d1_a = ((r_st_fsm_c == S_CUT && !r_cdone_d[1] && r_cut_end_v[4]) ? !half : half);
	wire nh_d1_b = ((r_st_fsm_d == S_CUT && !r_cdone_d[2] && r_cut_end_v[5]) ? !half : half);
`else
	wire nh_v  = ((st == S_CUT && !cdone[0] && r_cut_end) ? !half : half);
	wire nh_w0 = ((st == S_CUT && !cdone[0] && r_cut_end) ? !half : half);
	wire nh_w1 = ((st == S_CUT && !cdone[0] && r_cut_end) ? !half : half);
	wire nh_d0 = ((st == S_CUT && !cdone[0] && r_cut_end) ? !half : half);
	wire nh_d1 = ((st == S_CUT && !cdone[0] && r_cut_end) ? !half : half);
`endif
	wire [3:0] nh_v_mid;
	wire [27:0] nh_v_leaf;
	wire [27:0] nh_v_ab_leaf;
	wire [3:0] nh_m_mid;
`ifdef SYNTH_KINTEX7
	genvar g_nh;
	generate
	for (g_nh = 0; g_nh < 4; g_nh = g_nh + 1) begin : g_nh_mid
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_nhm (.I0(nh_v), .O(nh_v_mid[g_nh]));
	end
	for (g_nh = 0; g_nh < 28; g_nh = g_nh + 1) begin : g_nh_lf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_nhl   (.I0(nh_v_mid[g_nh / 7]), .O(nh_v_leaf[g_nh]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_nhlab (.I0(nh_v_mid[g_nh / 7]), .O(nh_v_ab_leaf[g_nh]));
	end
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_nhw0 (.I0(nh_w0), .O(nh_m_mid[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_nhw1 (.I0(nh_w1), .O(nh_m_mid[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_nhd0 (.I0(nh_d0), .O(nh_m_mid[2]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_nhd1 (.I0(nh_d1), .O(nh_m_mid[3]));
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar g_nh;
	generate
	for (g_nh = 0; g_nh < 4; g_nh = g_nh + 1) begin : g_nh_mid
		assign nh_v_mid[g_nh] = nh_v;
	end
	for (g_nh = 0; g_nh < 28; g_nh = g_nh + 1) begin : g_nh_lf
		assign nh_v_leaf[g_nh] = nh_v_mid[g_nh / 7];
		assign nh_v_ab_leaf[g_nh] = nh_v_mid[g_nh / 7];
	end
	assign nh_m_mid[0] = nh_w0;
	assign nh_m_mid[1] = nh_w1;
	assign nh_m_mid[2] = nh_d0;
	assign nh_m_mid[3] = nh_d1;
	endgenerate
`else
	assign nh_v_mid     = {4{nh_v}};
	assign nh_v_leaf    = {28{nh_v}};
	assign nh_v_ab_leaf = {28{nh_v}};
`ifdef SYNTH_ASIC
	assign nh_m_mid     = {nh_d1_a, nh_d0_a, nh_w1, nh_w0};
`else
	assign nh_m_mid     = {nh_d1, nh_d0, nh_w1, nh_w0};
`endif
`endif
	wire [3:0] m_b0, m_b1;
	wire [3:0] pi_nxt_a, pi_nxt_b, pi_nxt_c, pi_nxt_d;
	wire st_dop_nxt_a, st_dop_nxt_b, st_dop_nxt_c, st_dop_nxt_d, st_dop_nxt_e, st_dop_nxt_f;
	wire [3:0] ia_oh_b [0:3], ib_oh_b [0:3];
	wire [9:0] ia_oh_w [0:3], ib_oh_w [0:3], pi_oh_w [0:3];
	wire [3:0] pi_iw_w;

	/* Unconditional shadow copies (CE = 1, R = 0 -> zero CE fanout, <= 3 LUT levels) */
	wire [3:0] pi_nxt = (st == S_DEC) ? r_jsel :
		((st == S_CUT) ? (cdone[1] ? qi : pi) : 4'hC);
	wire ins_pi_nxt = (st == S_DEC) ? ins_cur_jsel :
		((st == S_CUT) ? (cdone[1] ? r_ins_qi : r_ins_pi) : ins_cur_pi);
	wire ins_qi_nxt = (st == S_DEC) ? ins_succ_jsel :
		((st == S_CUT) ? (cdone[1] ? ins_succ_qi : r_ins_qi) : ins_cur_qi);
`ifdef SYNTH_ASIC
	wire i_adv = (st == S_DOP && plane == 3'd1) || (st == S_DW && res_v_b[5] && r_d_last_a);
	wire [3:0] i_nxt = (st == S_IDLE) ? 4'd0 : (i_adv ? i1 : i);
	wire [2:0] ph1_a = {r_ph_root_a[2] ^ (&r_ph_root_a[1:0]), r_ph_root_a[1] ^ r_ph_root_a[0], ~r_ph_root_a[0]};
	wire [2:0] ph1_b = {r_ph_root_b[2] ^ (&r_ph_root_b[1:0]), r_ph_root_b[1] ^ r_ph_root_b[0], ~r_ph_root_b[0]};
	wire [2:0] ph1_c = {r_ph_root_c[2] ^ (&r_ph_root_c[1:0]), r_ph_root_c[1] ^ r_ph_root_c[0], ~r_ph_root_c[0]};
	wire [2:0] ph1_d = {r_ph_root_d[2] ^ (&r_ph_root_d[1:0]), r_ph_root_d[1] ^ r_ph_root_d[0], ~r_ph_root_d[0]};
	wire [2:0] ph_nxt_a = (st == S_IDLE || st == S_CUT) ? 3'd0 :
		((st == S_DW && res_v_b[5]) ? (r_d_last_a ? 3'd0 : ph1_a) :
		((st == S_IW && res_v_b[5]) ? (r_ph_root_a == 3'd4 ? 3'd2 : ph1_a) : r_ph_root_a));
	wire [2:0] ph_nxt_b = (r_st_fsm_a == S_IDLE || r_st_fsm_a == S_CUT) ? 3'd0 :
		((r_st_fsm_a == S_DW && res_v_b_asic[9]) ? (r_d_last_b ? 3'd0 : ph1_b) :
		((r_st_fsm_a == S_IW && res_v_b_asic[9]) ? (r_ph_root_b == 3'd4 ? 3'd2 : ph1_b) : r_ph_root_b));
	wire [2:0] ph_nxt_c = (r_st_fsm_b == S_IDLE || r_st_fsm_b == S_CUT) ? 3'd0 :
		((r_st_fsm_b == S_DW && res_v_b_asic[10]) ? (r_d_last_c ? 3'd0 : ph1_c) :
		((r_st_fsm_b == S_IW && res_v_b_asic[10]) ? (r_ph_root_c == 3'd4 ? 3'd2 : ph1_c) : r_ph_root_c));
	wire [2:0] ph_nxt_d = (r_st_fsm_c == S_IDLE || r_st_fsm_c == S_CUT) ? 3'd0 :
		((r_st_fsm_c == S_DW && res_v_b_asic[11]) ? (r_d_last_d ? 3'd0 : ph1_d) :
		((r_st_fsm_c == S_IW && res_v_b_asic[11]) ? (r_ph_root_d == 3'd4 ? 3'd2 : ph1_d) : r_ph_root_d));
	wire [2:0] ph_nxt = ph_nxt_a;
	wire st_dop_nxt_raw = ((st == S_DFETCH) || (st == S_DW && res_v_b[5] && !r_d_last_a));
`else
	wire i_adv = (st == S_DOP && plane == 3'd1) || (st == S_DW && res_v_b[5] && r_d_last);
	wire [3:0] i_nxt = (st == S_IDLE) ? 4'd0 : (i_adv ? i1 : i);
	wire [2:0] ph_nxt = (st == S_IDLE || st == S_CUT) ? 3'd0 :
		((st == S_DW && res_v_b[5]) ? (r_d_last ? 3'd0 : ph1) :
		((st == S_IW && res_v_b[5]) ? (ph == 3'd4 ? 3'd2 : ph1) : ph));
	wire st_dop_nxt_raw = ((st == S_DFETCH) || (st == S_DW && res_v_b[5] && !r_d_last));
`endif
`ifdef SYNTH_KINTEX7
	wire [3:0] i_nxt_a, i_nxt_b, i_nxt_c;
	wire [9:0] i_nxt_oh_a, i_nxt_oh_b, i_nxt_oh_c;
	genvar g_cp_b;
	generate
	for (g_cp_b = 0; g_cp_b < 4; g_cp_b = g_cp_b + 1) begin : g_cp_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ina  (.I0(i_nxt[g_cp_b]), .O(i_nxt_a[g_cp_b]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_inb  (.I0(i_nxt[g_cp_b]), .O(i_nxt_b[g_cp_b]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_inc  (.I0(i_nxt[g_cp_b]), .O(i_nxt_c[g_cp_b]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_mb0  (.I0(m[g_cp_b]),      .O(m_b0[g_cp_b]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_mb1  (.I0(m[g_cp_b]),      .O(m_b1[g_cp_b]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pna  (.I0(pi_nxt[g_cp_b]), .O(pi_nxt_a[g_cp_b]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pnb  (.I0(pi_nxt[g_cp_b]), .O(pi_nxt_b[g_cp_b]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pnc  (.I0(pi_nxt[g_cp_b]), .O(pi_nxt_c[g_cp_b]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pnd  (.I0(pi_nxt[g_cp_b]), .O(pi_nxt_d[g_cp_b]));
		for (gi_b = 0; gi_b < 4; gi_b = gi_b + 1) begin : g_iab_buf
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_iab (.I0(ia[gi_b]), .O(ia_oh_b[g_cp_b][gi_b]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ibb (.I0(ib[gi_b]), .O(ib_oh_b[g_cp_b][gi_b]));
		end
		for (gi_v = 0; gi_v < 10; gi_v = gi_v + 1) begin : g_iab_oh
			localparam [15:0] OH_I = (16'h0001 << gi_v);
			(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(OH_I)) u_iaoh (
				.I0(ia_oh_b[g_cp_b][0]), .I1(ia_oh_b[g_cp_b][1]),
				.I2(ia_oh_b[g_cp_b][2]), .I3(ia_oh_b[g_cp_b][3]),
				.O(ia_oh_w[g_cp_b][gi_v])
			);
			(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(OH_I)) u_iboh (
				.I0(ib_oh_b[g_cp_b][0]), .I1(ib_oh_b[g_cp_b][1]),
				.I2(ib_oh_b[g_cp_b][2]), .I3(ib_oh_b[g_cp_b][3]),
				.O(ib_oh_w[g_cp_b][gi_v])
			);
		end
	end
	for (g_cp_b = 0; g_cp_b < 10; g_cp_b = g_cp_b + 1) begin : g_ioh_buf
		(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(16'h0001 << g_cp_b)) u_ioha (.I0(i_nxt_a[0]), .I1(i_nxt_a[1]), .I2(i_nxt_a[2]), .I3(i_nxt_a[3]), .O(i_nxt_oh_a[g_cp_b]));
		(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(16'h0001 << g_cp_b)) u_iohb (.I0(i_nxt_b[0]), .I1(i_nxt_b[1]), .I2(i_nxt_b[2]), .I3(i_nxt_b[3]), .O(i_nxt_oh_b[g_cp_b]));
		(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(16'h0001 << g_cp_b)) u_iohc (.I0(i_nxt_c[0]), .I1(i_nxt_c[1]), .I2(i_nxt_c[2]), .I3(i_nxt_c[3]), .O(i_nxt_oh_c[g_cp_b]));
	end
	endgenerate
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_sdna (.I0(st_dop_nxt_raw), .O(st_dop_nxt_a));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_sdnb (.I0(st_dop_nxt_raw), .O(st_dop_nxt_b));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_sdnc (.I0(st_dop_nxt_raw), .O(st_dop_nxt_c));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_sdnd (.I0(st_dop_nxt_raw), .O(st_dop_nxt_d));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_sdne (.I0(st_dop_nxt_raw), .O(st_dop_nxt_e));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_sdnf (.I0(st_dop_nxt_raw), .O(st_dop_nxt_f));
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar g_cp_b;
	generate
	for (g_cp_b = 0; g_cp_b < 4; g_cp_b = g_cp_b + 1) begin : g_cp_buf
		assign m_b0[g_cp_b] = m[g_cp_b];
		assign m_b1[g_cp_b] = m[g_cp_b];
		assign pi_nxt_a[g_cp_b] = pi_nxt[g_cp_b];
		assign pi_nxt_b[g_cp_b] = pi_nxt[g_cp_b];
		assign pi_nxt_c[g_cp_b] = pi_nxt[g_cp_b];
		assign pi_nxt_d[g_cp_b] = pi_nxt[g_cp_b];
		for (gi_b = 0; gi_b < 4; gi_b = gi_b + 1) begin : g_iab_buf
			assign ia_oh_b[g_cp_b][gi_b] = ia[gi_b];
			assign ib_oh_b[g_cp_b][gi_b] = ib[gi_b];
		end
		for (gi_v = 0; gi_v < 10; gi_v = gi_v + 1) begin : g_iab_oh
			localparam [15:0] OH_I = (16'h0001 << gi_v);
			(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(OH_I)) u_iaoh (
				.I0(ia_oh_b[g_cp_b][0]), .I1(ia_oh_b[g_cp_b][1]),
				.I2(ia_oh_b[g_cp_b][2]), .I3(ia_oh_b[g_cp_b][3]),
				.O(ia_oh_w[g_cp_b][gi_v])
			);
			(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(OH_I)) u_iboh (
				.I0(ib_oh_b[g_cp_b][0]), .I1(ib_oh_b[g_cp_b][1]),
				.I2(ib_oh_b[g_cp_b][2]), .I3(ib_oh_b[g_cp_b][3]),
				.O(ib_oh_w[g_cp_b][gi_v])
			);
		end
	end
	endgenerate
	assign st_dop_nxt_a = st_dop_nxt_raw;
	assign st_dop_nxt_b = st_dop_nxt_raw;
	assign st_dop_nxt_c = st_dop_nxt_raw;
	assign st_dop_nxt_d = st_dop_nxt_raw;
	assign st_dop_nxt_e = st_dop_nxt_raw;
	assign st_dop_nxt_f = st_dop_nxt_raw;
`else
`ifdef SYNTH_ASIC
	wire [3:0] i_nxt_sl [0:7];
	genvar g_iohs;
	generate
	for (g_iohs = 0; g_iohs < 8; g_iohs = g_iohs + 1) begin : g_inxt_sl
		wire [2:0] st_s = r_st_i_oh[3 * (g_iohs / 2) +: 3];
		wire [2:0] pl_s = r_plane_b[3 * (g_iohs / 2) +: 3];
		wire [3:0] iv_s = r_i_rep[4 * g_iohs +: 4];
		wire [3:0] iv_p1 = {
			iv_s[3] ^ (&iv_s[2:0]),
			iv_s[2] ^ (&iv_s[1:0]),
			iv_s[1] ^ iv_s[0],
			~iv_s[0]
		};
		wire adv_s = (st_s == S_DOP && pl_s == 3'd1) || (st_s == S_DW && res_v_b_asic[6 + g_iohs] && r_d_last_ioh[g_iohs]);
		assign i_nxt_sl[g_iohs] = (st_s == S_IDLE) ? 4'd0 : (adv_s ? iv_p1 : iv_s);
	end
	endgenerate
	assign m_b0 = r_m_a;
	assign m_b1 = r_m_b;
	wire [3:0] pi_nxt_c0 = (r_st_c[2:0] == S_DEC) ? r_jsel :
		((r_st_c[2:0] == S_CUT) ? (r_cdone_b[1] ? r_qi_b1 : pi) : 4'hC);
	assign pi_nxt_a = pi_nxt;
	assign pi_nxt_b = pi_nxt_c0;
	assign pi_nxt_c = pi_nxt;
	assign pi_nxt_d = pi_nxt_c0;
	assign st_dop_nxt_a = (r_st_c[2:0]   == S_DFETCH) || ((r_st_c[2:0]   == S_DW) && res_v_b_asic[0] && !r_fa_d_last_rep[0]);
	assign st_dop_nxt_b = (r_st_c[5:3]   == S_DFETCH) || ((r_st_c[5:3]   == S_DW) && res_v_b_asic[1] && !r_fa_d_last_rep[1]);
	assign st_dop_nxt_c = (r_st_c[8:6]   == S_DFETCH) || ((r_st_c[8:6]   == S_DW) && res_v_b_asic[2] && !r_fa_d_last_rep[2]);
	assign st_dop_nxt_d = (r_st_c[11:9]  == S_DFETCH) || ((r_st_c[11:9]  == S_DW) && res_v_b_asic[3] && !r_fa_d_last_rep[3]);
	assign st_dop_nxt_e = (r_st_c[14:12] == S_DFETCH) || ((r_st_c[14:12] == S_DW) && res_v_b_asic[7] && !r_fa_d_last_rep[0]);
	assign st_dop_nxt_f = (r_st_c[17:15] == S_DFETCH) || ((r_st_c[17:15] == S_DW) && res_v_b_asic[8] && !r_fa_d_last_rep[1]);
	wire   st_dop_nxt_g = (r_st_fsm_a    == S_DFETCH) || ((r_st_fsm_a    == S_DW) && res_v_b_asic[9]  && !r_fa_d_last_rep[2]);
	wire   st_dop_nxt_h = (r_st_fsm_b    == S_DFETCH) || ((r_st_fsm_b    == S_DW) && res_v_b_asic[10] && !r_fa_d_last_rep[3]);
	generate
	for (gi_s = 0; gi_s < 4; gi_s = gi_s + 1) begin : g_cp_nobuf
		wire [3:0] pi_s = (gi_s < 2) ? pi_nxt : pi_nxt_c0;
		assign ia_oh_b[gi_s] = r_ia_b[4 * gi_s +: 4];
		assign ib_oh_b[gi_s] = r_ib_b[4 * gi_s +: 4];
		assign pi_iw_w[gi_s] = (pi_s[3:2] == 2'b11);
		for (gi_v = 0; gi_v < 10; gi_v = gi_v + 1) begin : g_iab_oh
			assign ia_oh_w[gi_s][gi_v] = (ia_oh_b[gi_s] == gi_v[3:0]);
			assign ib_oh_w[gi_s][gi_v] = (ib_oh_b[gi_s] == gi_v[3:0]);
			assign pi_oh_w[gi_s][gi_v] = (pi_s == gi_v[3:0]);
		end
	end
	endgenerate
`else
	assign m_b0 = m;
	assign m_b1 = m;
	assign pi_nxt_a = pi_nxt;
	assign pi_nxt_b = pi_nxt;
	assign pi_nxt_c = pi_nxt;
	assign pi_nxt_d = pi_nxt;
	assign st_dop_nxt_a = st_dop_nxt_raw;
	assign st_dop_nxt_b = st_dop_nxt_raw;
	assign st_dop_nxt_c = st_dop_nxt_raw;
	assign st_dop_nxt_d = st_dop_nxt_raw;
	assign st_dop_nxt_e = st_dop_nxt_raw;
	assign st_dop_nxt_f = st_dop_nxt_raw;
	generate
	for (gi_s = 0; gi_s < 4; gi_s = gi_s + 1) begin : g_cp_nobuf
		assign ia_oh_b[gi_s] = ia;
		assign ib_oh_b[gi_s] = ib;
		assign pi_iw_w[gi_s] = (pi_nxt[3:2] == 2'b11);
		for (gi_v = 0; gi_v < 10; gi_v = gi_v + 1) begin : g_iab_oh
			assign ia_oh_w[gi_s][gi_v] = (ia == gi_v[3:0]);
			assign ib_oh_w[gi_s][gi_v] = (ib == gi_v[3:0]);
			assign pi_oh_w[gi_s][gi_v] = (pi_nxt == gi_v[3:0]);
		end
	end
	endgenerate
`endif
`endif

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			r_st_dop_a     <= 8'd0;
			r_st_dop_b     <= 8'd0;
			r_st_dop_dd_lo <= 20'd0;
			r_st_dop_dd_hi <= 20'd0;
			r_st_dop_ins   <= 1'b0;
`ifdef SYNTH_ASIC
			r_st_dop_a_md  <= 8'd0;
			r_st_dop_b_md  <= 8'd0;
`endif
`ifndef SYNTH_ASIC
			for (gs_idx = 0; gs_idx < 28; gs_idx = gs_idx + 1)
				r_half_v[gs_idx] <= 11'd0;
`endif
			r_half_v_ab <= 28'd0;
			r_half_w0 <= 14'd0;
			r_half_w1 <= 14'd0;
			r_half_d0 <= 14'd0;
			r_half_d1 <= 14'd0;
`ifdef SYNTH_ASIC
			r_half_rd <= 14'd0;
			r_half_ld0 <= 1'b0; r_half_ld1 <= 1'b0;
			r_half_vd <= 56'd0; r_half_mid <= 6'd0;
			r_half_va <= 14'd0; r_half_vb <= 14'd0; r_half_p <= 14'd0;
			r_st_cut_d0 <= 28'd0; r_st_cut_d1 <= 28'd0;
			r_st_idle_ld0 <= 14'h3FFF; r_st_idle_ld1 <= 14'h3FFF;
			r_st_cut_en0 <= 14'd0; r_st_cut_en1 <= 14'd0;
			r_st_cut_mid <= 4'd0; r_st_idle_mid <= 3'b111;
			r_rd_en_g <= 4'hF; r_rd_en_sub <= {56{1'b1}};
			r_st_dfetch_vd <= 8'd0;
			r_va_we <= 14'd0; r_vb_we <= 14'd0;
			r_pbp_cut_en <= 14'd0; r_pbp_iw_en <= 14'd0;
			r_op_we_fa <= 48'd0; r_op_we_fm <= 24'd0;
			r_op_we_div <= 4'd0; r_op_we_sub <= 1'b0;
			r_t0_we <= 2'd0; r_t1_we <= 2'd0;
			r_act_fa <= 12'd0; r_act_fm <= 12'd0;
			r_act_fa_rv <= 16'd0; r_act_fm_rv <= 16'd0;
			r_d_last_ioh <= 8'd0;
			r_fa_s1 <= 1'b0; r_fa_s2 <= 1'b0; r_fa_s3 <= 3'd0;
			r_dd_dop_en_lo <= 10'd0; r_dd_dop_en_hi <= 10'd0; r_dd_dop_en_ins <= 10'd0;
			r_fa_s4_dd_lo <= 10'd0; r_fa_s4_dd_hi <= 10'd0; r_fa_s4_ins <= 10'd0;
			r_fa_s4_xi_lo <= 6'd0; r_fa_s4_xi_hi <= 6'd0;
			r_fa_d_last_rep <= 4'd0;
			r_st_dw_rep <= 4'd0; r_st_iw_rep <= 4'd0;
			r_st_iop_op <= 6'd0;
			r_ld_we_s1 <= 14'd0; r_ld_half_s1 <= 14'd0;
			r_st_cut_en_src0 <= 1'b0; r_st_cut_en_src1 <= 1'b0;
`endif
		end else begin
			r_st_dop_a     <= {8{st_dop_nxt_a}};
			r_st_dop_b     <= {8{st_dop_nxt_b}};
			r_st_dop_dd_lo[9:0]   <= {10{st_dop_nxt_c}};
			r_st_dop_dd_lo[19:10] <= {10{st_dop_nxt_e}};
			r_st_dop_dd_hi[9:0]   <= {10{st_dop_nxt_d}};
			r_st_dop_dd_hi[19:10] <= {10{st_dop_nxt_f}};
			r_st_dop_ins   <= st_dop_nxt_b;
`ifdef SYNTH_ASIC
			r_st_dop_a_md  <= {8{st_dop_nxt_g}};
			r_st_dop_b_md  <= {8{st_dop_nxt_h}};
			r_half_rd  <= {14{nh_v}};
			r_half_rd_ld <= {14{nh_v_ld}};
			r_half_ld0 <= nh_v_ld;
			r_half_ld1 <= nh_v_ld;
			r_half_vd[13:0]  <= {14{r_half_b[0]}};
			r_half_vd[27:14] <= {14{r_half_b[1]}};
			r_half_vd[41:28] <= {14{r_half_b[2]}};
			r_half_vd[55:42] <= {14{r_half_b[3]}};
			r_half_mid <= {6{half}};
			for (gs_idx = 0; gs_idx < 14; gs_idx = gs_idx + 1) begin
				r_half_va[gs_idx] <= r_half_mid[gs_idx % 2];
				r_half_vb[gs_idx] <= r_half_mid[2 + (gs_idx % 2)];
				r_half_p[gs_idx]  <= r_half_mid[4 + (gs_idx % 2)];
				r_half_w0[gs_idx] <= nh_w0;
				r_half_w1[gs_idx] <= nh_w1;
				r_st_cut_d0[2 * gs_idx]     <= (gs_idx < 7) ? nh_d0_a : nh_d0_b;
				r_st_cut_d0[2 * gs_idx + 1] <= (gs_idx < 7) ? nh_d0_a : nh_d0_b;
				r_st_cut_d1[2 * gs_idx]     <= (gs_idx < 7) ? !nh_d1_a : !nh_d1_b;
				r_st_cut_d1[2 * gs_idx + 1] <= (gs_idx < 7) ? !nh_d1_a : !nh_d1_b;
				r_st_idle_ld0[gs_idx] <= (gs_idx < 7) ? r_st_idle_mid[0] : r_st_idle_mid[1];
				r_st_idle_ld1[gs_idx] <= (gs_idx < 7) ? r_st_idle_mid[1] : r_st_idle_mid[2];
			end
			r_st_cut_mid <= 4'd0;
			r_st_idle_mid <= {3{ (r_st_fsm_c == S_IDLE && !cmd_valid_b[0]) || (r_st_fsm_c == S_DEC && r_dec_step_v[0] && (r_all_in_v[0] || r_none_in_v[0])) || (r_st_fsm_c == S_CUT && !r_cdone_b[0] && r_cut_end_v[0]) }};
			r_rd_en_g[0] <= (r_st_c[2:0]   == S_IDLE && !cmd_valid) || (r_st_c[2:0]   == S_DEC && r_dec_step_v[0] && (r_all_in_v[0] || r_none_in_v[0])) || (r_st_c[2:0]   == S_CUT && !r_cdone_b[0] && r_cut_end_v[0]);
			r_rd_en_g[1] <= (r_st_c[5:3]   == S_IDLE && !cmd_valid) || (r_st_c[5:3]   == S_DEC && r_dec_step_v[1] && (r_all_in_v[1] || r_none_in_v[1])) || (r_st_c[5:3]   == S_CUT && !r_cdone_c[0] && r_cut_end_v[3]);
			r_rd_en_g[2] <= (r_st_c[8:6]   == S_IDLE && !cmd_valid) || (r_st_c[8:6]   == S_DEC && r_dec_step_v[2] && (r_all_in_v[2] || r_none_in_v[2])) || (r_st_c[8:6]   == S_CUT && !r_cdone_e[0] && r_cut_end_v[4]);
			r_rd_en_g[3] <= (r_st_c[11:9]  == S_IDLE && !cmd_valid) || (r_st_c[11:9]  == S_DEC && r_dec_step_v[3] && (r_all_in_v[3] || r_none_in_v[3])) || (r_st_c[11:9]  == S_CUT && !cdone[0]     && r_cut_end_v[5]);
			r_rd_en_sub[13:0]  <= {14{(r_st_c[2:0]  == S_IDLE && !cmd_valid) || (r_st_c[2:0]  == S_DEC && r_dec_step_v[0] && (r_all_in_v[0] || r_none_in_v[0])) || (r_st_c[2:0]  == S_CUT && !r_cdone_b[0] && r_cut_end_v[0])}};
			r_rd_en_sub[27:14] <= {14{(r_st_c[5:3]  == S_IDLE && !cmd_valid) || (r_st_c[5:3]  == S_DEC && r_dec_step_v[1] && (r_all_in_v[1] || r_none_in_v[1])) || (r_st_c[5:3]  == S_CUT && !r_cdone_c[0] && r_cut_end_v[3])}};
			r_rd_en_sub[41:28] <= {14{(r_st_c[8:6]  == S_IDLE && !cmd_valid) || (r_st_c[8:6]  == S_DEC && r_dec_step_v[2] && (r_all_in_v[2] || r_none_in_v[2])) || (r_st_c[8:6]  == S_CUT && !r_cdone_e[0] && r_cut_end_v[4])}};
			r_rd_en_sub[55:42] <= {14{(r_st_c[11:9] == S_IDLE && !cmd_valid) || (r_st_c[11:9] == S_DEC && r_dec_step_v[3] && (r_all_in_v[3] || r_none_in_v[3])) || (r_st_c[11:9] == S_CUT && !cdone[0]     && r_cut_end_v[5])}};
			r_st_iop_op <= {6{ (r_st_fsm_d == S_IOP) }};
			r_ld_we_s1 <= {14{ (r_st_fsm_d == S_IDLE) && ld_we }};
			for (gs_idx = 0; gs_idx < 14; gs_idx = gs_idx + 1)
				r_ld_half_s1[gs_idx] <= r_half_rd_ld[gs_idx];
			r_st_cut_en_src0 <= 1'b0;
			r_st_cut_en_src1 <= 1'b0;
			r_st_cut_en0[6:0]  <= {7{(r_st_c[2:0]  == S_CUT && r_cdone_c == 2'd0 && !r_cut_end_v[3] && r_ins_pi_b) || (r_st_c[2:0]  == S_IW && res_v_b_asic[6] && r_ph_cut[2:0]  == 3'd4 && c == 3'd6)}};
			r_st_cut_en0[13:7] <= {7{(r_st_c[5:3]  == S_CUT && r_cdone_b == 2'd0 && !r_cut_end_v[3] && r_ins_pi_c) || (r_st_c[5:3]  == S_IW && res_v_b_asic[7] && r_ph_cut[5:3]  == 3'd4 && c == 3'd6)}};
			r_st_cut_en1[6:0]  <= {7{(r_st_c[8:6]  == S_CUT && r_cdone_e == 2'd0 && !r_cut_end_v[4] && r_ins_pi_b) || (r_st_c[8:6]  == S_IW && res_v_b_asic[8] && r_ph_cut[8:6]  == 3'd4 && c == 3'd6)}};
			r_st_cut_en1[13:7] <= {7{(r_st_c[11:9] == S_CUT && cdone     == 2'd0 && !r_cut_end_v[4] && r_ins_pi_e) || (r_st_c[11:9] == S_IW && res_v_b_asic[9] && r_ph_cut[11:9] == 3'd4 && c == 3'd6)}};
			begin : b_cut_en_nx
				reg pbp_cut_nx_a, pbp_cut_nx_b;
				reg dfetch_nx_v;
				reg [5:0] iop_rdy_nx_s;
				pbp_cut_nx_a = ((r_st_fsm_d == S_DEC && r_dec_step_v[1] && !(r_all_in_v[1] || r_none_in_v[1])) ||
					(r_st_fsm_d == S_CUT && !r_cdone_b[0] && !r_cut_end_v[5] && (r_cdone_b != 2'd0) && !xing_a && !r_k_is_end) ||
					(r_st_fsm_d == S_CUT && r_cdone_b[0] && r_cdone_b[1] && !r_k_is_end)) && ins_pi_nxt;
				pbp_cut_nx_b = ((r_st_fsm_c == S_DEC && r_dec_step_v[2] && !(r_all_in_v[2] || r_none_in_v[2])) ||
					(r_st_fsm_c == S_CUT && !r_cdone_c[0] && !r_cut_end_v[4] && (r_cdone_c != 2'd0) && !xing_b && !r_k_is_end) ||
					(r_st_fsm_c == S_CUT && r_cdone_c[0] && r_cdone_c[1] && !r_k_is_end)) && ins_pi_nxt;
				dfetch_nx_v = (r_st_fsm_c == S_IDLE && cmd_valid) ||
					(r_st_fsm_c == S_DOP && plane == 3'd1 && (i != r_nm1)) ||
					(r_st_fsm_c == S_DW && res_v_b_asic[13] && r_d_last_ioh[0] && (i != r_nm1));
				iop_rdy_nx_s[0] = ((r_st_c[2:0]   == S_IOP) && !r_iop_rdy_b[0]) || ((r_st_c[2:0]   == S_IW) && res_v_b_asic[8]  && (r_ph_cut[2:0]  != 3'd4));
				iop_rdy_nx_s[1] = ((r_st_c[5:3]   == S_IOP) && !r_iop_rdy_b[1]) || ((r_st_c[5:3]   == S_IW) && res_v_b_asic[9]  && (r_ph_cut[5:3]  != 3'd4));
				iop_rdy_nx_s[2] = ((r_st_c[8:6]   == S_IOP) && !r_iop_rdy_b[2]) || ((r_st_c[8:6]   == S_IW) && res_v_b_asic[10] && (r_ph_cut[8:6]  != 3'd4));
				iop_rdy_nx_s[3] = ((r_st_c[11:9]  == S_IOP) && !r_iop_rdy_b[3]) || ((r_st_c[11:9]  == S_IW) && res_v_b_asic[11] && (r_ph_cut[11:9] != 3'd4));
				iop_rdy_nx_s[4] = ((r_st_c[14:12] == S_IOP) && !r_iop_rdy_b[0]) || ((r_st_c[14:12] == S_IW) && res_v_b_asic[12] && (r_ph_cut[8:6]  != 3'd4));
				iop_rdy_nx_s[5] = ((r_st_c[17:15] == S_IOP) && !r_iop_rdy_b[1]) || ((r_st_c[17:15] == S_IW) && res_v_b_asic[13] && (r_ph_cut[11:9] != 3'd4));
				r_pbp_cut_en[6:0]  <= {7{pbp_cut_nx_a}};
				r_pbp_cut_en[13:7] <= {7{pbp_cut_nx_b}};
				r_st_dfetch_vd <= {8{dfetch_nx_v}};
				r_va_we <= {14{((r_st_c[2:0]  == S_IOP) && !r_iop_rdy_b[0]) && (r_ph_cut[2:0] == 3'd0)}};
				r_vb_we <= {14{((r_st_c[5:3]  == S_IOP) && !r_iop_rdy_b[1]) && (r_ph_cut[5:3] == 3'd0)}};
				r_op_we_fa[7:0]   <= {8{(st_dop_nxt_e && (r_plane_c[2:0] != 3'd1)) || iop_rdy_nx_s[0]}};
				r_op_we_fa[15:8]  <= {8{(st_dop_nxt_b && (r_plane_c[2:0] != 3'd1)) || iop_rdy_nx_s[1]}};
				r_op_we_fa[23:16] <= {8{(st_dop_nxt_a && (r_plane_c[2:0] != 3'd1)) || iop_rdy_nx_s[2]}};
				r_op_we_fa[31:24] <= {8{(st_dop_nxt_c && (r_plane_c[5:3] != 3'd1)) || iop_rdy_nx_s[3]}};
				r_op_we_fa[39:32] <= {8{(st_dop_nxt_d && (r_plane_c[5:3] != 3'd1)) || iop_rdy_nx_s[4]}};
				r_op_we_fa[47:40] <= {8{(st_dop_nxt_f && (r_plane_c[5:3] != 3'd1)) || iop_rdy_nx_s[5]}};
				r_op_we_fm[11:0]  <= {12{(st_dop_nxt_c && (r_plane_c[8:6] != 3'd1)) || iop_rdy_nx_s[2]}};
				r_op_we_fm[23:12] <= {12{(st_dop_nxt_d && (r_plane_c[8:6] != 3'd1)) || iop_rdy_nx_s[3]}};
				r_op_we_div       <= {4 {(st_dop_nxt_f && (r_plane_c[8:6] != 3'd1)) || iop_rdy_nx_s[4]}};
				r_op_we_sub       <=    (st_dop_nxt_f && (r_plane_c[8:6] != 3'd1)) || iop_rdy_nx_s[5];
			end
			if ((r_st_c[2:0] == S_DOP && r_plane_a[2:0] != 3'd1) || (r_st_c[2:0] == S_IOP && r_iop_rdy_b[0])) begin
				r_act_fa <= {12{(op == 2'd0)}};
			end
			if ((r_st_c[5:3] == S_DOP && r_plane_a[5:3] != 3'd1) || (r_st_c[5:3] == S_IOP && r_iop_rdy_b[1])) begin
				r_act_fm <= {12{(op == 2'd1)}};
			end
			if ((r_st_c[8:6] == S_DOP && r_plane_a[8:6] != 3'd1) || (r_st_c[8:6] == S_IOP && r_iop_rdy_b[2])) begin
				r_act_fa_rv <= {16{(op == 2'd0)}};
			end
			if ((r_st_c[11:9] == S_DOP && r_plane_a[11:9] != 3'd1) || (r_st_c[11:9] == S_IOP && r_iop_rdy_b[3])) begin
				r_act_fm_rv <= {16{(op == 2'd1)}};
			end
			r_fa_s1 <= r_fa_v;
			r_fa_s2 <= r_fa_s1;
			r_fa_s3 <= {3{r_fa_s2}};
			r_fa_d_last_rep <= {4{r_d_last_b}};
			r_d_last_ioh <= {8{r_d_last_e}};
			r_st_dw_rep <= {4{(r_st_fsm_c == S_DW && !res_v_b_asic[12]) || (r_st_fsm_c == S_DOP && r_plane_c[2:0] != 3'd1 && op == 2'd0)}};
			r_st_iw_rep <= {4{(r_st_fsm_d == S_IW && !res_v_b_asic[11]) || (r_st_fsm_d == S_IOP && r_iop_rdy_b[0] && op == 2'd0)}};
			for (gs_idx = 0; gs_idx < 10; gs_idx = gs_idx + 1) begin
				r_dd_dop_en_lo[gs_idx]  <= st_dop_nxt_c && (r_plane_c[11:9] == 3'd1) && (r_i_rep[0 +: 4] == gs_idx[3:0]);
				r_dd_dop_en_hi[gs_idx]  <= st_dop_nxt_d && (r_plane_c[11:9] == 3'd1) && (r_i_rep[4 +: 4] == gs_idx[3:0]);
				r_dd_dop_en_ins[gs_idx] <= st_dop_nxt_e && (r_plane_c[11:9] == 3'd1) && (r_i_rep[8 +: 4] == gs_idx[3:0]);
				r_fa_s4_dd_lo[gs_idx]   <= r_fa_s3[0] && r_st_dw_rep[0] && r_fa_d_last_rep[0] && r_i_oh[100 + gs_idx];
				r_fa_s4_dd_hi[gs_idx]   <= r_fa_s3[0] && r_st_dw_rep[1] && r_fa_d_last_rep[1] && r_i_oh[110 + gs_idx];
				r_fa_s4_ins[gs_idx]     <= r_fa_s3[1] && r_st_dw_rep[2] && r_fa_d_last_rep[2] && r_i_oh[130 + gs_idx];
			end
			for (gs_idx = 0; gs_idx < 6; gs_idx = gs_idx + 1) begin
				r_fa_s4_xi_lo[gs_idx] <= r_fa_s3[1] && r_st_iw_rep[0] && (r_ph_cut[2:0] == 3'd4) && (c == gs_idx[2:0]);
				r_fa_s4_xi_hi[gs_idx] <= r_fa_s3[2] && r_st_iw_rep[1] && (r_ph_cut[5:3] == 3'd4) && (c == gs_idx[2:0]);
			end
			r_pbp_iw_en <= {14{r_fa_s3[2] && r_st_iw_rep[2] && (r_ph_cut[8:6] == 3'd4) && (c == 3'd6)}};
`else
			for (gs_idx = 0; gs_idx < 28; gs_idx = gs_idx + 1) begin
				r_half_v[gs_idx] <= {11{nh_v_leaf[gs_idx]}};
				r_half_v_ab[gs_idx] <= nh_v_ab_leaf[gs_idx];
			end
			r_half_w0 <= {14{nh_m_mid[0]}};
			r_half_w1 <= {14{nh_m_mid[1]}};
			r_half_d0 <= {14{nh_m_mid[2]}};
			r_half_d1 <= {14{nh_m_mid[3]}};
`endif
		end
	end

	always @(posedge clk) begin
		r_nm1          <= nm1;
		r_ins_succ     <= ins_succ_w;
		r_ins_pi       <= ins_pi_nxt;
		r_ins_pi_b     <= ins_pi_nxt;
		r_ins_pi_k7    <= ins_pi_nxt;
		r_ins_pi_k7_b  <= ins_pi_nxt;
`ifdef SYNTH_ASIC
		r_ins_pi_c     <= ins_pi_nxt;
		r_ins_pi_d     <= ins_pi_nxt;
		r_ins_pi_e     <= ins_pi_nxt;
		r_ins_pi_f     <= ins_pi_nxt;
		r_ins_pi_g     <= ins_pi_nxt;
		r_ins_pi_h     <= ins_pi_nxt;
		r_ins_pi_j     <= ins_pi_nxt;
		r_ins_pi_k     <= ins_pi_nxt;
`endif
		r_ins_pbp      <= ins_pi_nxt;
		r_ins_qi       <= ins_qi_nxt;
		r_gy_c    <= {4{gy_raw}};
		r_gy_sc   <= {4{gy_raw}};
		r_gy_of   <= {4{gy_raw}};
`ifdef SYNTH_ASIC
		r_ld_data_s1 <= ld_data;
		begin : b_ld_oh
			reg [9:0] ld_oh_a, ld_oh_b;
			integer lq;
			for (lq = 0; lq < 10; lq = lq + 1) begin
				ld_oh_a[lq] = (ld_idx_oh_in == lq[3:0]);
				ld_oh_b[lq] = (ld_idx_oh_in == lq[3:0]);
			end
			for (gs_idx = 0; gs_idx < 7; gs_idx = gs_idx + 1)
				r_ld_idx_oh[10 * gs_idx +: 10] <= ld_oh_a;
			for (gs_idx = 7; gs_idx < 14; gs_idx = gs_idx + 1)
				r_ld_idx_oh[10 * gs_idx +: 10] <= ld_oh_b;
		end
		for (gs_idx = 0; gs_idx < 28; gs_idx = gs_idx + 1) begin
			r_pi_iw[gs_idx] <= pi_iw_w[gs_idx / 7];
			r_pi_oh[10 * gs_idx +: 10] <= pi_oh_w[gs_idx / 7];
			r_ia_oh[10 * gs_idx +: 10] <= ia_oh_w[gs_idx / 7];
			r_ib_oh[10 * gs_idx +: 10] <= ib_oh_w[gs_idx / 7];
		end
`else
		for (gs_idx = 0; gs_idx < 56; gs_idx = gs_idx + 1)
			r_pi_rep[4 * gs_idx +: 4] <= (gs_idx < 14) ? pi_nxt_a :
			                             (gs_idx < 28) ? pi_nxt_c :
			                             (gs_idx < 42) ? pi_nxt_b : pi_nxt_d;
		for (gs_idx = 0; gs_idx < 28; gs_idx = gs_idx + 1) begin
			r_ia_oh[10 * gs_idx +: 10] <= ia_oh_w[gs_idx / 7];
			r_ib_oh[10 * gs_idx +: 10] <= ib_oh_w[gs_idx / 7];
		end
`endif
		for (gs_idx = 0; gs_idx < 14; gs_idx = gs_idx + 1) begin
			r_m_w0[4 * gs_idx +: 4] <= m_b0;
			r_m_w1[4 * gs_idx +: 4] <= m_b1;
			r_ia_rep[4 * gs_idx +: 4] <= ia;
			r_ib_rep[4 * gs_idx +: 4] <= ib;
		end
		for (gs_idx = 0; gs_idx < 4; gs_idx = gs_idx + 1) begin
`ifdef SYNTH_ASIC
			r_ia_da[4 * gs_idx +: 4]  <= r_ia_c;
			r_ib_db[4 * gs_idx +: 4]  <= r_ib_c;
`else
			r_ia_da[4 * gs_idx +: 4]  <= ia;
			r_ib_db[4 * gs_idx +: 4]  <= ib;
`endif
			r_c_va[3 * gs_idx +: 3]   <= c;
			r_c_vb[3 * gs_idx +: 3]   <= c;
			r_ia_da_oh[10 * gs_idx +: 10] <= ia_oh_w[gs_idx];
			r_ib_db_oh[10 * gs_idx +: 10] <= ib_oh_w[gs_idx];
		end
		for (gs_idx = 0; gs_idx < 32; gs_idx = gs_idx + 1) begin
			for (q = 0; q < 10; q = q + 1)
`ifdef SYNTH_ASIC
				r_i_oh[10 * gs_idx + q] <= (i_nxt_sl[gs_idx / 4] == q[3:0]);
`elsif SYNTH_KINTEX7
				r_i_oh[10 * gs_idx + q] <= (gs_idx < 11) ? i_nxt_oh_a[q] : ((gs_idx < 22) ? i_nxt_oh_b[q] : i_nxt_oh_c[q]);
`else
				r_i_oh[10 * gs_idx + q] <= (i_nxt == q[3:0]);
`endif
		end
		for (gs_idx = 0; gs_idx < 8; gs_idx = gs_idx + 1) begin
			r_i_rep[4 * gs_idx +: 4]   <= i_nxt;
`ifdef SYNTH_ASIC
			r_plane_a[3 * gs_idx +: 3] <= r_plane_c[11:9];
			if (gs_idx < 4)
				r_plane_b[3 * gs_idx +: 3] <= plane;
			r_ph_a[3 * gs_idx +: 3]    <= ph_nxt_a;
			r_ph_b[3 * gs_idx +: 3]    <= ph_nxt_b;
			r_plane_md_a[3 * gs_idx +: 3] <= r_plane_c[5:3];
			r_plane_md_b[3 * gs_idx +: 3] <= r_plane_c[8:6];
			r_ph_md_a[3 * gs_idx +: 3]    <= ph_nxt_c;
			r_ph_md_b[3 * gs_idx +: 3]    <= ph_nxt_d;
`else
			r_plane_a[3 * gs_idx +: 3] <= plane;
			r_plane_b[3 * gs_idx +: 3] <= plane;
			r_ph_a[3 * gs_idx +: 3]    <= ph_nxt;
			r_ph_b[3 * gs_idx +: 3]    <= ph_nxt;
`endif
		end
`ifdef SYNTH_ASIC
		r_ph_root_a     <= ph_nxt_a;
		r_ph_root_b     <= ph_nxt_b;
		r_ph_root_c     <= ph_nxt_c;
		r_ph_root_d     <= ph_nxt_d;
		r_ph_cut[2:0]   <= ph_nxt_a;
		r_ph_cut[5:3]   <= ph_nxt_b;
		r_ph_cut[8:6]   <= ph_nxt_c;
		r_ph_cut[11:9]  <= ph_nxt_d;
`endif
	end

	always @(posedge clk) begin
		rd_data <= pb_rd_data;
`ifdef SYNTH_ASIC
		for (gs_idx = 0; gs_idx < 12; gs_idx = gs_idx + 1) begin
			if (r_op_we_fa[2 * gs_idx])          r_op_a_fa[32 * gs_idx +: 16]      <= op_a_add[15:0];
			if (r_op_we_fa[2 * gs_idx + 1])      r_op_a_fa[32 * gs_idx + 16 +: 16] <= op_a_add[31:16];
			if (r_op_we_fa[24 + 2 * gs_idx])     r_op_b_fa[32 * gs_idx +: 16]      <= op_b_add[15:0];
			if (r_op_we_fa[24 + 2 * gs_idx + 1]) r_op_b_fa[32 * gs_idx + 16 +: 16] <= op_b_add[31:16];
		end
		for (gs_idx = 0; gs_idx < 6; gs_idx = gs_idx + 1) begin
			if (r_op_we_fm[2 * gs_idx])          r_op_a_fm[32 * gs_idx +: 16]      <= op_a_md[15:0];
			if (r_op_we_fm[2 * gs_idx + 1])      r_op_a_fm[32 * gs_idx + 16 +: 16] <= op_a_md[31:16];
			if (r_op_we_fm[12 + 2 * gs_idx])     r_op_b_fm[32 * gs_idx +: 16]      <= op_b_md[15:0];
			if (r_op_we_fm[12 + 2 * gs_idx + 1]) r_op_b_fm[32 * gs_idx + 16 +: 16] <= op_b_md[31:16];
		end
		if (r_op_we_div[0]) r_op_a_div[15:0]  <= op_a_md[15:0];
		if (r_op_we_div[1]) r_op_a_div[31:16] <= op_a_md[31:16];
		if (r_op_we_div[2]) r_op_b_div[15:0]  <= op_b_md[15:0];
		if (r_op_we_div[3]) r_op_b_div[31:16] <= op_b_md[31:16];
		if (r_op_we_sub)    r_op_sub_fa <= {8{op_sub}};
`else
		if (opa_we_lo)
			r_op_a[15:0] <= op_a[15:0];
		if (opa_we_hi)
			r_op_a[31:16] <= op_a[31:16];
		if (opb_we_lo)
			r_op_b[15:0] <= op_b[15:0];
		if (opb_we_hi)
			r_op_b[31:16] <= op_b[31:16];
		if (opa_we_m_lo)
			r_op_a_mul[15:0] <= op_a[15:0];
		if (opa_we_m_hi)
			r_op_a_mul[31:16] <= op_a[31:16];
		if (opb_we_m_lo)
			r_op_b_mul[15:0] <= op_b[15:0];
		if (opb_we_m_hi)
			r_op_b_mul[31:16] <= op_b[31:16];
		if (opa_we_d_lo)
			r_op_a_div[15:0] <= op_a[15:0];
		if (opa_we_d_hi)
			r_op_a_div[31:16] <= op_a[31:16];
		if (opb_we_d_lo)
			r_op_b_div[15:0] <= op_b[15:0];
		if (opb_we_d_hi)
			r_op_b_div[31:16] <= op_b[31:16];
		if (op_we_sub)
			r_op_sub <= op_sub;
`endif
`ifdef SYNTH_ASIC
		for (gs_idx = 0; gs_idx < 4; gs_idx = gs_idx + 1) begin
			if (((r_st_dw_rep[gs_idx] && !r_fa_d_last_rep[gs_idx] && (r_ph_a[3 * gs_idx +: 3] == 3'd0 || r_ph_a[3 * gs_idx +: 3] == 3'd2)) ||
			     (r_st_iw_rep[gs_idx] && (r_ph_a[3 * gs_idx +: 3] == 3'd0 || r_ph_a[3 * gs_idx +: 3] == 3'd2 || r_ph_a[3 * gs_idx +: 3] == 3'd3))) && res_v_b_asic[gs_idx])
				t0[8 * gs_idx +: 8] <= res[8 * gs_idx +: 8];
			if (((r_st_dw_rep[gs_idx] && !r_fa_d_last_rep[gs_idx] && !(r_ph_a[3 * gs_idx +: 3] == 3'd0 || r_ph_a[3 * gs_idx +: 3] == 3'd2)) ||
			     (r_st_iw_rep[gs_idx] && (r_ph_a[3 * gs_idx +: 3] == 3'd1))) && res_v_b_asic[8 + gs_idx])
				t1[8 * gs_idx +: 8] <= res[8 * gs_idx +: 8];
		end
`else
		if (t0_we_lo)
			t0[15:0] <= res[15:0];
		if (t0_we_hi)
			t0[31:16] <= res[31:16];
		if (t1_we_lo)
			t1[15:0] <= res[15:0];
		if (t1_we_hi)
			t1[31:16] <= res[31:16];
`endif
	end

`ifdef SYNTH_ASIC
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			st <= S_IDLE;
			half <= 1'b0; r_half_b <= 4'd0;
			n <= 4'd0; n_out <= 4'd0; line <= 1'b0;
			plane <= 3'd0; r_plane_c[5:0] <= 6'd0;
			r_d_last <= 1'b0; r_d_last_a <= 1'b0;
			done <= 1'b0;
		end else begin
			done <= 1'b0;
			case (st)
			S_IDLE: begin
				plane <= cmd_plane;
				if (cmd_valid_b[0]) begin
					st <= S_DFETCH;
					r_plane_c[5:0] <= {2{cmd_plane}};
					if (cmd_first) begin
						n <= ld_n;
						line <= ld_line;
					end
				end
			end
			S_DFETCH: begin
				r_plane_c[5:0] <= {2{plane}};
				st <= S_DOP;
			end
			S_DOP: begin
				r_d_last <= d_last; r_d_last_a <= d_last;
				if (plane == 3'd1)
					st <= (i == r_nm1) ? S_DEC : S_DFETCH;
				else
					st <= S_DW;
			end
			S_DW:
				if (res_v_b_asic[6]) begin
					if (r_d_last) st <= (i == r_nm1) ? S_DEC : S_DFETCH;
					else          st <= S_DOP;
				end
			S_DEC:
				if (r_dec_step_v[3]) begin
					if (r_all_in_v[0] || r_none_in_v[0]) begin
						done <= 1'b1;
						n_out <= r_none_in_v[0] ? 4'd0 : n;
						if (r_none_in_v[0]) n <= 4'd0;
						st <= S_IDLE;
					end else begin
						st <= S_CUT;
					end
				end
			S_CUT:
				if (!r_cdone_d[8] && !r_cdone_d[9]) begin
					if (r_cut_end) begin
						half <= !half; r_half_b <= ~r_half_b;
						n <= m; n_out <= m; done <= 1'b1;
						st <= S_IDLE;
					end else if (r_cdone_e != 2'd0 && r_xing_ok[0]) begin
						st <= S_IOP;
					end
				end
			S_IOP:
				if (r_iop_rdy_b[0]) st <= S_IW;
			default:
				if (res_v_b_asic[6] && (r_ph_cut[11:9] == 3'd4) && (c == 3'd6)) st <= S_CUT;
				else if (res_v_b_asic[6]) st <= S_IOP;
			endcase
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			i <= 4'd0; r_iop_rdy_b <= 4'd0; r_plane_c[11:6] <= 6'd0;
		end else begin
			case (r_st_cnt)
			S_IDLE:   begin
				i <= 4'd0;
				if (cmd_valid_b[1]) r_plane_c[11:6] <= {2{cmd_plane}};
			end
			S_DFETCH: r_plane_c[11:6] <= {2{plane}};
			S_DOP:    if (r_plane_c[2:0] == 3'd1) i <= i1;
			S_DW:     if (res_v_b_asic[7] && r_d_last_a) i <= i1;
			S_CUT:    if (!r_cdone_d[10] && !r_cdone_d[11] && !r_cut_end_v[1] && (r_cdone_b != 2'd0) && r_xing_ok[1]) r_iop_rdy_b <= 4'd0;
			S_IOP:    if (!r_iop_rdy_b[1]) r_iop_rdy_b <= 4'hF;
			S_IW:     if (res_v_b_asic[7] && (r_ph_cut[2:0] == 3'd4)) r_iop_rdy_b <= 4'd0;
			default: ;
			endcase
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			ph <= 3'd0; c <= 3'd0; iop_rdy <= 1'b0;
			r_d_last_b <= 1'b0; r_d_last_c <= 1'b0; r_d_last_d <= 1'b0; r_d_last_e <= 1'b0;
		end else begin
			case (r_st_ph)
			S_IDLE:   ph <= 3'd0;
			S_DOP:    begin r_d_last_b <= d_last; r_d_last_c <= d_last; r_d_last_d <= d_last; r_d_last_e <= d_last; end
			S_DW:     if (res_v_b_asic[14]) ph <= r_d_last_b ? 3'd0 : ph1;
			S_CUT:    if (!r_cdone_d[10] && !r_cdone_d[11] && !r_cut_end_v[2] && (r_cdone_c != 2'd0) && r_xing_ok[2]) begin ph <= 3'd0; c <= 3'd0; iop_rdy <= 1'b0; end
			S_IOP:    if (!r_iop_rdy_b[2]) iop_rdy <= 1'b1;
			S_IW:     if (res_v_b_asic[14]) begin
				ph <= (ph == 3'd4) ? 3'd2 : ph1;
				if (ph == 3'd4) begin c <= c1; iop_rdy <= 1'b0; end
			end
			default: ;
			endcase
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			r_fa_v <= 1'b0; r_fm_v <= 1'b0; r_fd_v <= 1'b0;
			r_jsel <= 4'd0; r_jsel_q <= 4'd0; r_jsel_ins <= 4'd0;
		end else begin
			r_fa_v <= 1'b0; r_fm_v <= 1'b0; r_fd_v <= 1'b0;
			case (r_st_fpu)
			S_DOP: if (r_plane_c[5:3] != 3'd1) begin r_fa_v <= (op == 2'd0); r_fm_v <= (op == 2'd1); r_fd_v <= (op == 2'd2); end
			S_DEC: if (!r_dec_step_v[1]) begin r_jsel <= line ? 4'd0 : jsel; r_jsel_q <= line ? 4'd0 : jsel; r_jsel_ins <= line ? 4'd0 : jsel; end
			S_IOP: if (r_iop_rdy_b[3]) begin r_fa_v <= (op == 2'd0); r_fm_v <= (op == 2'd1); r_fd_v <= (op == 2'd2); end
			default: ;
			endcase
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			dec_step <= 1'b0; r_dec_step_v <= 4'd0;
			r_all_in <= 1'b0; r_none_in <= 1'b0; r_all_in_v <= 4'd0; r_none_in_v <= 4'd0;
		end else begin
			case (r_st_dec)
			S_DOP: if (r_plane_c[8:6] == 3'd1) begin dec_step <= 1'b0; r_dec_step_v <= 4'd0; end
			S_DW:  if (res_v_b_asic[9] && r_d_last_c) begin dec_step <= 1'b0; r_dec_step_v <= 4'd0; end
			S_DEC: if (!r_dec_step_v[2]) begin
				r_all_in <= all_in; r_none_in <= none_in;
				r_all_in_v <= {4{all_in}}; r_none_in_v <= {4{none_in}};
				dec_step <= 1'b1; r_dec_step_v <= 4'hF;
			end else begin
				dec_step <= 1'b0; r_dec_step_v <= 4'd0;
			end
			default: ;
			endcase
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			k <= 4'd0; j <= 4'd0; r_k_is_end <= 1'b0; r_k_is_zero <= 1'b0;
		end else begin
			case (r_st_k)
			S_DEC: if (r_dec_step_v[0] && !(r_all_in_v[0] || r_none_in_v[0])) begin
				k <= 4'd0; j <= r_jsel; r_k_is_end <= !line && (r_nm1 == 4'd0); r_k_is_zero <= 1'b1;
			end
			S_CUT: if ((r_cdone_d[2] && r_cdone_e[1]) || (!r_cdone_d[10] && !r_cdone_d[11] && !r_cut_end_v[0] && (r_cdone_c != 2'd0) && !r_xing_ok[3])) begin
				k <= k1; r_k_is_end <= line ? (k1 == 4'd1) : (k1 == r_nm1); r_k_is_zero <= (&k);
			end
			default: ;
			endcase
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			r_qi_b0 <= 4'd0; r_qi_b1 <= 4'd0; r_cdone_d[13:7] <= 7'd0;
		end else begin
			case (r_st_cutb)
			S_DEC: if (r_dec_step_v[3] && !(r_all_in_v[3] || r_none_in_v[3])) begin
				r_qi_b0 <= q_init; r_qi_b1 <= q_init; r_cdone_d[13:7] <= 7'd0;
			end
			S_CUT: begin
				if ((r_cdone_d[3] && r_cdone_b[1]) || (!r_cdone_d[12] && !r_cdone_d[13] && !r_cut_end_v[0] && (r_cdone_c != 2'd0) && !r_xing_ok[4])) begin
					r_qi_b0 <= next_qi; r_qi_b1 <= next_qi;
				end
				if (r_cdone_d[6]) r_cdone_d[13:7] <= 7'd0;
				else if (!r_cdone_d[7]) begin
					if (!r_cut_end_v[0] && r_cdone_c == 2'd0) r_cdone_d[13:7] <= r_ins_pi_g ? 7'h7F : 7'd0;
					else if (!r_cut_end_v[0] && !r_xing_ok[4]) r_cdone_d[13:7] <= 7'd0;
				end
			end
			S_IW: if (res_v_b_asic[12] && (r_ph_cut[5:3] == 3'd4) && (c == 3'd6)) r_cdone_d[13:7] <= 7'h7F;
			default: ;
			endcase
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			pi <= 4'd0; qi <= 4'd0; r_qi_wrap <= 1'b0;
		end else begin
			case (r_st_qi)
			S_DEC: if (r_dec_step_v[1] && !(r_all_in_v[1] || r_none_in_v[1])) begin
				pi <= r_jsel; qi <= q_init; r_qi_wrap <= (q_init == r_nm1);
			end
			S_CUT: if ((r_cdone_d[2] && r_cdone_e[1]) || (!r_cdone_d[10] && !r_cdone_d[11] && !r_cut_end_v[1] && (r_cdone_c != 2'd0) && !r_xing_ok[5])) begin
				pi <= qi; qi <= next_qi; r_qi_wrap <= (next_qi == r_nm1);
			end
			default: ;
			endcase
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			cdone <= 2'd0; r_cdone_b <= 2'd0; r_cdone_c <= 2'd0; r_cdone_e <= 2'd0; r_cdone_d[6:0] <= 7'd0;
		end else begin
			case (r_st_cd)
			S_DEC: if (r_dec_step_v[2] && !(r_all_in_v[2] || r_none_in_v[2])) begin
				cdone <= 2'd0; r_cdone_b <= 2'd0; r_cdone_c <= 2'd0; r_cdone_d[6:0] <= 7'd0; r_cdone_e <= 2'd0;
			end
			S_CUT: if (r_cdone_d[4]) begin
				if (r_cdone_b[1]) begin cdone <= 2'd0; r_cdone_b <= 2'd0; r_cdone_c <= 2'd0; r_cdone_d[6:0] <= 7'd0; r_cdone_e <= 2'd0; end
				else              begin cdone <= 2'd2; r_cdone_b <= 2'd2; r_cdone_c <= 2'd2; r_cdone_d[6:0] <= 7'd0; r_cdone_e <= 2'd2; end
			end else if (!r_cdone_d[5]) begin
				if (!r_cut_end && r_cdone_e == 2'd0) begin
					if (r_ins_pi_d) begin cdone <= 2'd1; r_cdone_b <= 2'd1; end
					else            begin cdone <= 2'd2; r_cdone_b <= 2'd2; end
					if (r_ins_pi_h) begin r_cdone_c <= 2'd1; r_cdone_e <= 2'd1; end
					else            begin r_cdone_c <= 2'd2; r_cdone_e <= 2'd2; end
					r_cdone_d[6:0] <= r_ins_pi_k ? 7'h7F : 7'd0;
				end else if (!r_cut_end && !r_xing_ok[0]) begin
					cdone <= 2'd0; r_cdone_b <= 2'd0; r_cdone_c <= 2'd0; r_cdone_d[6:0] <= 7'd0; r_cdone_e <= 2'd0;
				end
			end
			S_IW: if (res_v_b_asic[11] && (r_ph_cut[2:0] == 3'd4) && (c == 3'd6)) begin
				cdone <= 2'd3; r_cdone_b <= 2'd3; r_cdone_c <= 2'd3; r_cdone_d[6:0] <= 7'h7F; r_cdone_e <= 2'd3;
			end
			default: ;
			endcase
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			m <= 4'd0; r_m_a <= 4'd0; r_cut_end <= 1'b0;
		end else begin
			case (r_st_m)
			S_DEC: if (r_dec_step_v[0] && !(r_all_in_v[0] || r_none_in_v[0])) begin
				m <= 4'd0; r_m_a <= 4'd0; r_cut_end <= 1'b0;
			end
			S_CUT: begin
				if (r_cdone_c[0]) begin m <= m1; r_m_a <= m1; end
				if ((r_cdone_c[0] && r_cdone_e[1]) || (!r_cdone_d[10] && !r_cdone_d[11] && !r_cut_end_v[0] && (r_cdone_c != 2'd0) && !r_xing_ok[1])) begin
					r_cut_end <= r_k_is_end;
				end
			end
			default: ;
			endcase
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			r_m_b <= 4'd0; r_cut_end_v <= 6'd0;
		end else begin
			case (r_st_fsm_c)
			S_DEC: if (r_dec_step_v[1] && !(r_all_in_v[1] || r_none_in_v[1])) begin
				r_m_b <= 4'd0; r_cut_end_v <= 6'd0;
			end
			S_CUT: begin
				if (r_cdone_c[0]) r_m_b <= m1;
				if ((r_cdone_c[0] && r_cdone_e[1]) || (!r_cdone_d[10] && !r_cdone_d[11] && !r_cut_end_v[1] && (r_cdone_c != 2'd0) && !r_xing_ok[2])) begin
					r_cut_end_v <= {6{r_k_is_end}};
				end
			end
			default: ;
			endcase
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			r_xing_ok <= 6'd0;
		end else begin
			r_xing_ok[0] <= (r_ins_pi   != r_ins_qi) && (!line || r_k_is_zero);
			r_xing_ok[1] <= (r_ins_pi_b != r_ins_qi) && (!line || r_k_is_zero);
			r_xing_ok[2] <= (r_ins_pi_c != r_ins_qi) && (!line || r_k_is_zero);
			r_xing_ok[3] <= (r_ins_pi_d != r_ins_qi) && (!line || r_k_is_zero);
			r_xing_ok[4] <= (r_ins_pi_e != r_ins_qi) && (!line || r_k_is_zero);
			r_xing_ok[5] <= (r_ins_pi_f != r_ins_qi) && (!line || r_k_is_zero);
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			ia <= 4'd0; r_ia_c <= 4'd0; r_ia_b[3:0] <= 4'd0;
		end else if ((r_st_ia == S_CUT) && !r_cdone_d[8] && !r_cdone_d[9] && !r_cut_end_v[3] && (r_cdone_e != 2'd0) && r_xing_ok[2]) begin
			ia <= r_ins_pi_d ? pi : qi;
			r_ia_c <= r_ins_pi_c ? pi : r_qi_b0;
			r_ia_b[3:0] <= r_ins_pi_e ? pi : r_qi_b0;
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			r_ia_b[15:4] <= 12'd0;
		end else if ((r_st_ib == S_CUT) && !r_cdone_d[8] && !r_cdone_d[9] && !r_cut_end_v[4] && (r_cdone_b != 2'd0) && r_xing_ok[3]) begin
			r_ia_b[15:4] <= {3{r_ins_pi_f ? pi : r_qi_b1}};
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			ib <= 4'd0; r_ib_c <= 4'd0; r_ib_b[3:0] <= 4'd0;
		end else if ((r_st_fsm_a == S_CUT) && !r_cdone_d[8] && !r_cdone_d[9] && !r_cut_end_v[5] && (r_cdone_c != 2'd0) && r_xing_ok[4]) begin
			ib <= r_ins_pi_b ? qi : pi;
			r_ib_c <= r_ins_pi_g ? r_qi_b0 : pi;
			r_ib_b[3:0] <= r_ins_pi_h ? r_qi_b0 : pi;
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			r_ib_b[15:4] <= 12'd0;
		end else if ((r_st_ibb == S_CUT) && !r_cdone_d[8] && !r_cdone_d[9] && !r_cut_end_v[2] && (cdone != 2'd0) && r_xing_ok[5]) begin
			r_ib_b[15:4] <= {3{r_ins_pi_j ? r_qi_b1 : pi}};
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			r_st_c <= {6{S_IDLE}};
			r_st_i_oh <= {8{S_IDLE}};
			r_st_fsm_a <= S_IDLE; r_st_fsm_b <= S_IDLE; r_st_fsm_c <= S_IDLE; r_st_fsm_d <= S_IDLE;
			r_st_dec <= S_IDLE; r_st_ph <= S_IDLE; r_st_cutb <= S_IDLE; r_st_m <= S_IDLE; r_st_ibb <= S_IDLE;
			r_st_cnt <= S_IDLE; r_st_fpu <= S_IDLE; r_st_k <= S_IDLE;
			r_st_qi <= S_IDLE; r_st_cd <= S_IDLE; r_st_ia <= S_IDLE; r_st_ib <= S_IDLE;
		end else begin : b_st_rep_split
			reg [2:0] nxt_s_a, nxt_s_b;
			nxt_s_a = r_st_fsm_a;
			case (r_st_fsm_a)
			S_IDLE:   if (cmd_valid_b[0]) nxt_s_a = S_DFETCH;
			S_DFETCH: nxt_s_a = S_DOP;
			S_DOP:    nxt_s_a = (r_plane_c[2:0] == 3'd1) ? ((i == r_nm1) ? S_DEC : S_DFETCH) : S_DW;
			S_DW:     if (res_v_b_asic[9]) nxt_s_a = r_d_last_a ? ((i == r_nm1) ? S_DEC : S_DFETCH) : S_DOP;
			S_DEC:    if (r_dec_step_v[0]) nxt_s_a = (r_all_in_v[0] || r_none_in_v[0]) ? S_IDLE : S_CUT;
			S_CUT:    if (!r_cdone_d[8]) begin if (r_cut_end_v[0]) nxt_s_a = S_IDLE; else if (r_cdone_b != 2'd0 && r_xing_ok[0]) nxt_s_a = S_IOP; end
			S_IOP:    if (r_iop_rdy_b[0]) nxt_s_a = S_IW;
			default:  if (res_v_b_asic[9]) nxt_s_a = (r_ph_cut[2:0] == 3'd4 && c == 3'd6) ? S_CUT : S_IOP;
			endcase

			nxt_s_b = r_st_fsm_b;
			case (r_st_fsm_b)
			S_IDLE:   if (cmd_valid_b[1]) nxt_s_b = S_DFETCH;
			S_DFETCH: nxt_s_b = S_DOP;
			S_DOP:    nxt_s_b = (r_plane_c[5:3] == 3'd1) ? ((i == r_nm1) ? S_DEC : S_DFETCH) : S_DW;
			S_DW:     if (res_v_b_asic[15]) nxt_s_b = r_d_last_b ? ((i == r_nm1) ? S_DEC : S_DFETCH) : S_DOP;
			S_DEC:    if (r_dec_step_v[1]) nxt_s_b = (r_all_in_v[1] || r_none_in_v[1]) ? S_IDLE : S_CUT;
			S_CUT:    if (!r_cdone_d[9]) begin if (r_cut_end_v[1]) nxt_s_b = S_IDLE; else if (r_cdone_c != 2'd0 && r_xing_ok[1]) nxt_s_b = S_IOP; end
			S_IOP:    if (r_iop_rdy_b[1]) nxt_s_b = S_IW;
			default:  if (res_v_b_asic[15]) nxt_s_b = (r_ph_cut[5:3] == 3'd4 && c == 3'd6) ? S_CUT : S_IOP;
			endcase

			r_st_fsm_a <= nxt_s_a;
			r_st_fsm_c <= nxt_s_a;
			r_st_fsm_d <= nxt_s_a;
			r_st_c[8:0]      <= {3{nxt_s_a}};
			r_st_i_oh[11:0]  <= {4{nxt_s_a}};
			r_st_i_oh[23:12] <= 12'd0;
			r_st_cnt <= nxt_s_a; r_st_fpu <= nxt_s_a; r_st_k <= nxt_s_a;
			r_st_fsm_b <= nxt_s_b;
			r_st_c[17:9] <= {3{nxt_s_b}};
			r_st_qi <= nxt_s_b; r_st_cd <= nxt_s_b; r_st_ia <= nxt_s_b; r_st_ib <= nxt_s_b;
			r_st_dec <= nxt_s_b; r_st_ph <= nxt_s_b; r_st_cutb <= nxt_s_b; r_st_m <= nxt_s_b; r_st_ibb <= nxt_s_b;
		end
	end
`else
	(* keep = "true" *) wire cut_xing_ce = (st == S_CUT) && !cdone[0] && !r_cut_end && (cdone != 2'd0) && xing;
	always @(posedge clk) begin
		if (cut_xing_ce) begin
			ia <= r_ins_pi_k7 ? pi : qi;
			ib <= r_ins_pi_k7_b ? qi : pi;
		end
	end
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			st <= S_IDLE;
			half <= 1'b0;
			n <= 4'd0;
			line <= 1'b0;
			r_cut_end <= 1'b0;
			n_out <= 4'd0;
			pi <= 4'd0;
			qi <= 4'd0;
			ph <= 3'd0;
			i <= 4'd0;
			j <= 4'd0;
			k <= 4'd0;
			m <= 4'd0;
			c <= 3'd0;
			plane <= 3'd0;
			cdone <= 2'd0;
			dec_step <= 1'b0;
			r_jsel <= 4'd0;
			r_jsel_q <= 4'd0;
			r_jsel_ins <= 4'd0;
			r_all_in <= 1'b0;
			r_none_in <= 1'b0;
			r_d_last <= 1'b0;
			iop_rdy <= 1'b0;
			done <= 1'b0;
			r_fa_v <= 1'b0;
			r_fm_v <= 1'b0;
			r_fd_v <= 1'b0;
		end else begin
			done <= 1'b0;
			r_fa_v <= 1'b0;
			r_fm_v <= 1'b0;
			r_fd_v <= 1'b0;

			case (st)
		S_IDLE: begin
			if (cmd_valid_b[0]) begin
				i <= 4'd0;
				ph <= 3'd0;
				st <= S_DFETCH;
			end
			if (cmd_valid_b[1]) begin
				plane <= cmd_plane;
				if (cmd_first) begin
					n <= ld_n;
					line <= ld_line;
				end
			end
		end
		S_DFETCH: begin
			st <= S_DOP;
		end
		S_DOP: begin
			r_d_last <= d_last;
			if (plane == 3'd1) begin
				i <= i1;
				dec_step <= 1'b0;
				if (i == r_nm1)
					st <= S_DEC;
				else
					st <= S_DFETCH;
			end else begin
				r_fa_v <= op == 2'd0;
				r_fm_v <= op == 2'd1;
				r_fd_v <= op == 2'd2;
				st <= S_DW;
			end
		end
		S_DW:
			if (res_v_b[6]) begin
				if (r_d_last) begin
					ph <= 3'd0;
					i <= i1;
					dec_step <= 1'b0;
					st <= (i == r_nm1) ? S_DEC : S_DFETCH;
				end else begin
					ph <= ph1;
					st <= S_DOP;
				end
			end
		S_DEC: begin
			if (!dec_step) begin
				r_jsel <= line ? 4'd0 : jsel;
				r_jsel_q <= line ? 4'd0 : jsel;
				r_jsel_ins <= line ? 4'd0 : jsel;
				r_all_in <= all_in;
				r_none_in <= none_in;
				dec_step <= 1'b1;
			end else begin
				dec_step <= 1'b0;
				if (r_all_in || r_none_in) begin
					done <= 1'b1;
					n_out <= r_none_in ? 4'd0 : n;
					if (r_none_in)
						n <= 4'd0;
					st <= S_IDLE;
				end else begin
					j <= r_jsel;
					pi <= r_jsel;
					qi <= q_init;
					k <= 4'd0;
					m <= 4'd0;
					cdone <= 2'd0;
					r_cut_end <= 1'b0;
					st <= S_CUT;
				end
			end
		end
		S_CUT:
			if (cdone[0]) begin
				m <= m1;
				if (cdone[1]) begin
					k <= k1;
					pi <= qi;
					qi <= next_qi;
					cdone <= 2'd0;
					r_cut_end <= line ? (k == 4'd1) : (k == r_nm1);
				end else begin
					cdone <= 2'd2;
				end
			end else if (r_cut_end) begin
				half <= !half;
				n <= m;
				n_out <= m;
				done <= 1'b1;
				st <= S_IDLE;
			end else if (cdone == 2'd0) begin
				if (r_ins_pi_k7_b)
					cdone <= 2'd1;
				else
					cdone <= 2'd2;
			end else if (xing) begin
				ph <= 3'd0;
				c <= 3'd0;
				iop_rdy <= 1'b0;
				st <= S_IOP;
			end else begin
				k <= k1;
				pi <= qi;
				qi <= next_qi;
				cdone <= 2'd0;
				r_cut_end <= line ? (k == 4'd1) : (k == r_nm1);
			end
		S_IOP: begin
			if (!iop_rdy) begin
				iop_rdy <= 1'b1;
			end else begin
				r_fa_v <= op == 2'd0;
				r_fm_v <= op == 2'd1;
				r_fd_v <= op == 2'd2;
				st <= S_IW;
			end
		end
		default:	/* S_IW */
			if (res_v_b[3]) begin
				st <= S_IOP;
				ph <= ph == 3'd4 ? 3'd2 : ph1;
				if (ph == 3'd4) begin
					c <= c1;
					iop_rdy <= 1'b0;
					if (c == 3'd6) begin
						cdone <= 2'd3;
						st <= S_CUT;
					end
				end
			end
		endcase
		end
	end
`endif

	wire unused_ok = &{1'b0, fd_busy, j, ins16[15:10], cmd_valid_b[2:1], rd_idx_b[0], ia_b[0], ib_b[0], i_b[0]};
endmodule

`default_nettype wire
