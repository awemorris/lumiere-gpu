/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_cube_sc: one of atg_tu_cube's face coordinates before the
 * division (the former function scaled): floor(v 2^(150 - em)) with the
 * sign flipped by neg, clamped to [-3 mm, 3 mm], plus 3 mm: [0, 6 mm]
 * (m3 = 3 mm, computed by the caller once for both coordinates).
 * Combinational.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_cube_sc (
	input wire clk,
	input wire rst_n,
	input wire [31:0] v,
	input wire neg,
	input wire [7:0] em,
	input wire [26:0] m3,
	output wire [26:0] o
);
	wire [3:0] rst_inv_sc_rst;
`ifdef SYNTH_KINTEX7
	genvar gr_sc;
	generate
	for (gr_sc = 0; gr_sc < 4; gr_sc = gr_sc + 1) begin : g_sc_rst
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_sc_rst (.I0(rst_n), .O(rst_inv_sc_rst[gr_sc]));
	end
	endgenerate
`else
	assign rst_inv_sc_rst = {4{!rst_n}};
`endif

	/* Stage 1 (P0 -> P1): sh = e - em, k = em - e, direct sh_gt2 via 3:2 CSA (e - em - 3 >= 0) */
	(* keep = "true", dont_touch = "true" *) wire [8:0] sh_w, k_w_a, k_w_b;
	wire [9:0] sh_gt2_sum;
	wire [5:0] carry_unused;
	am_sub #(.W(9)) u_sh  (.a({1'b0, v[30:23]}), .b({1'b0, em}), .bi(1'b0), .d(sh_w),  .bo(carry_unused[0]));
	am_sub #(.W(9)) u_ka  (.a({1'b0, em}), .b({1'b0, v[30:23]}), .bi(1'b0), .d(k_w_a), .bo(carry_unused[1]));
	am_sub #(.W(9)) u_kb  (.a({1'b0, em}), .b({1'b0, v[30:23]}), .bi(1'b0), .d(k_w_b), .bo(carry_unused[5]));
	wire [9:0] gt2_a = {2'b00, v[30:23]};
	wire [9:0] gt2_b = {2'b11, ~em};
	wire [9:0] gt2_c = 10'h3FE;
	wire [9:0] gt2_s = gt2_a ^ gt2_b ^ gt2_c;
	wire [9:0] gt2_k = {(gt2_a[8:0] & gt2_b[8:0]) | (gt2_a[8:0] & gt2_c[8:0]) | (gt2_b[8:0] & gt2_c[8:0]), 1'b0};
	am_add #(.W(10)) u_sh_gt2 (.a(gt2_s), .b(gt2_k), .ci(1'b0), .s(sh_gt2_sum), .co(carry_unused[4]));
	wire sh_gt2_w = !sh_gt2_sum[9];
	wire v_zero_w = (v[30:23] == 8'd0);
	wire k_lt24_w = (k_w_a[8:5] == 4'd0) && !(k_w_a[4] && k_w_a[3]);
	wire [1:0] q_mode_w = v_zero_w ? 2'd0 : sh_gt2_w ? 2'd1 : !sh_w[8] ? 2'd2 : k_lt24_w ? 2'd3 : 2'd0;

	(* extract_reset = "no" *) reg [31:0] v_p1;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [22:0] v_p1_b;
	reg neg_p1;
	(* keep = "true", dont_touch = "true" *) reg [1:0] sh_p1_lo_r [0:3];
	(* keep = "true", dont_touch = "true" *) reg [1:0] q_mode_p1_r [0:3];
	(* keep = "true", dont_touch = "true" *) reg [3:0] sh_p1_8_r, v_zero_p1_r, sh_gt2_p1_r, k_lt24_p1_r;
	(* extract_reset = "no" *) reg [8:0] k_p1_st0, k_p1_st1;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [1:0] k_p1_hi_r [0:11];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [2:0] k_p1_lo_r [0:26];
	(* extract_reset = "no" *) reg [26:0] m3_p1;
	integer j_sc;

	wire [2:0] k_w_a_lo2;
`ifdef SYNTH_KINTEX7
	genvar gk_b;
	generate
	for (gk_b = 0; gk_b < 3; gk_b = gk_b + 1) begin : g_ka_lo_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_kalb (.O(k_w_a_lo2[gk_b]), .I0(k_w_a[gk_b]));
	end
	endgenerate
`else
	assign k_w_a_lo2 = k_w_a[2:0];
`endif
	always @(posedge clk) begin
		v_p1 <= v;
		v_p1_b <= v[22:0];
		for (j_sc = 0; j_sc < 12; j_sc = j_sc + 1)
			k_p1_hi_r[j_sc]  <= (j_sc < 6) ? k_w_a[4:3] : k_w_b[4:3];
		for (j_sc = 0; j_sc < 27; j_sc = j_sc + 1)
			k_p1_lo_r[j_sc]  <= (j_sc < 7) ? k_w_a[2:0] : (j_sc < 14) ? k_w_a_lo2 : k_w_b[2:0];
		k_p1_st0 <= k_w_a;
		k_p1_st1 <= k_w_b;
		m3_p1 <= m3;
	end
	always @(posedge clk or posedge rst_inv_sc_rst[0]) begin
		if (rst_inv_sc_rst[0]) begin
			neg_p1 <= 1'b0;
			sh_p1_8_r <= 4'd0;
			v_zero_p1_r <= 4'd0;
			sh_gt2_p1_r <= 4'd0;
			k_lt24_p1_r <= 4'd0;
			for (j_sc = 0; j_sc < 4; j_sc = j_sc + 1) begin
				sh_p1_lo_r[j_sc] <= 2'd0;
				q_mode_p1_r[j_sc] <= 2'd0;
			end
		end else begin
			neg_p1 <= neg;
			sh_p1_8_r <= {4{sh_w[8]}};
			v_zero_p1_r <= {4{v_zero_w}};
			sh_gt2_p1_r <= {4{sh_gt2_w}};
			k_lt24_p1_r <= {4{k_lt24_w}};
			for (j_sc = 0; j_sc < 4; j_sc = j_sc + 1) begin
				sh_p1_lo_r[j_sc] <= sh_w[1:0];
				q_mode_p1_r[j_sc] <= q_mode_w;
			end
		end
	end

	/* Stage 2 (P1 -> P2): 4x 7-bit 2-stage sliced right shift and sticky bit (FO <= 12) */
	wire [26:0] qs_r;
	wire [23:0] v_mant = {1'b1, v_p1[22:0]};
	wire [23:0] v_mant_b = {1'b1, v_p1_b};
	genvar gqs, gqb;
	generate
	for (gqs = 0; gqs < 4; gqs = gqs + 1) begin : g_qs_sl
		localparam integer QBASE = gqs * 7;
		localparam integer QW    = (gqs == 3) ? 6 : 7;
		wire [QW+6:0] qc_win;
		for (gqb = 0; gqb < QW + 7; gqb = gqb + 1) begin : g_qc
			localparam integer QBIT = QBASE + gqb;
			wire [1:0] khi = k_p1_hi_r[gqs*3 + ((gqb >= 10) ? 2 : (gqb >= 5) ? 1 : 0)];
			assign qc_win[gqb] =
				(khi == 2'd0) ? ((QBIT      < 24) ? ((gqs < 2) ? v_mant[QBIT]      : v_mant_b[QBIT])      : 1'b0) :
				(khi == 2'd1) ? ((QBIT + 8  < 24) ? ((gqs < 2) ? v_mant[QBIT + 8]  : v_mant_b[QBIT + 8])  : 1'b0) :
				(khi == 2'd2) ? ((QBIT + 16 < 24) ? ((gqs < 2) ? v_mant[QBIT + 16] : v_mant_b[QBIT + 16]) : 1'b0) :
				                1'b0;
		end
		for (gqb = 0; gqb < QW; gqb = gqb + 1) begin : g_qf
			assign qs_r[QBASE + gqb] = qc_win[gqb + {1'b0, k_p1_lo_r[QBASE + gqb]}];
		end
	end
	endgenerate
	wire [26:0] qs_l_0 = {3'd0, v_mant};
	wire [26:0] qs_l_1 = {2'd0, v_mant, 1'b0};
	wire [26:0] qs_l_2 = {1'd0, v_mant, 2'b00};
	wire [26:0] qs_l = {
		(sh_p1_lo_r[3] == 2'd0) ? qs_l_0[26:21] : (sh_p1_lo_r[3] == 2'd1) ? qs_l_1[26:21] : qs_l_2[26:21],
		(sh_p1_lo_r[2] == 2'd0) ? qs_l_0[20:14] : (sh_p1_lo_r[2] == 2'd1) ? qs_l_1[20:14] : qs_l_2[20:14],
		(sh_p1_lo_r[1] == 2'd0) ? qs_l_0[13:7]  : (sh_p1_lo_r[1] == 2'd1) ? qs_l_1[13:7]  : qs_l_2[13:7],
		(sh_p1_lo_r[0] == 2'd0) ? qs_l_0[6:0]   : (sh_p1_lo_r[0] == 2'd1) ? qs_l_1[6:0]   : qs_l_2[6:0]
	};

	wire [26:0] q_w = {
		(q_mode_p1_r[3] == 2'd1) ? m3_p1[26:21] : (q_mode_p1_r[3] == 2'd2) ? qs_l[26:21] : (q_mode_p1_r[3] == 2'd3) ? qs_r[26:21] : 6'd0,
		(q_mode_p1_r[2] == 2'd1) ? m3_p1[20:14] : (q_mode_p1_r[2] == 2'd2) ? qs_l[20:14] : (q_mode_p1_r[2] == 2'd3) ? qs_r[20:14] : 7'd0,
		(q_mode_p1_r[1] == 2'd1) ? m3_p1[13:7]  : (q_mode_p1_r[1] == 2'd2) ? qs_l[13:7]  : (q_mode_p1_r[1] == 2'd3) ? qs_r[13:7]  : 7'd0,
		(q_mode_p1_r[0] == 2'd1) ? m3_p1[6:0]   : (q_mode_p1_r[0] == 2'd2) ? qs_l[6:0]   : (q_mode_p1_r[0] == 2'd3) ? qs_r[6:0]   : 7'd0
	};
	/* Parallel 6-nibble sticky evaluation (<= 7 cmos3, zero comparison loops) */
	wire [23:0] st_v_pad = v_mant;
	wire [5:0]  st_nib;
	wire [5:0]  st_nib_gt;
	assign st_nib_gt[0] = |k_p1_st0[4:2];
	assign st_nib_gt[1] = k_p1_st0[4] || k_p1_st0[3];
	assign st_nib_gt[2] = k_p1_st0[4] || (k_p1_st0[3] && k_p1_st0[2]);
	assign st_nib_gt[3] = k_p1_st1[4];
	assign st_nib_gt[4] = k_p1_st1[4] && k_p1_st1[2];
	assign st_nib_gt[5] = 1'b0;
	genvar gb_st;
	generate
	for (gb_st = 0; gb_st < 6; gb_st = gb_st + 1) begin : g_st_nib
		wire [3:0] nib   = st_v_pad[gb_st*4 +: 4];
		wire [4:0] k_sel = (gb_st < 3) ? k_p1_st0[4:0] : k_p1_st1[4:0];
		wire nib_all     = |nib;
		wire nib_part    = (k_sel[1:0] == 2'd1) ? nib[0] :
		                   (k_sel[1:0] == 2'd2) ? (|nib[1:0]) :
		                   (k_sel[1:0] == 2'd3) ? (|nib[2:0]) : 1'b0;
		assign st_nib[gb_st] = (st_nib_gt[gb_st] && nib_all) || ((k_sel[4:2] == gb_st[2:0]) && nib_part);
	end
	endgenerate
	wire sticky_w = !v_zero_p1_r[0] && !sh_gt2_p1_r[0] && sh_p1_8_r[0] && (!k_lt24_p1_r[0] || (|st_nib));
	wire unused_k_st_hi = &{1'b0, k_p1_st0[8:5], k_p1_st1[8:5]};

	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [26:0] q_p2_a0, q_p2_a1, q_p2_b0, q_p2_b1, m3_p2_a0, m3_p2_a1, m3_p2_b0, m3_p2_b1;
	reg sticky_p2, ng_p2, v_zero_p2;

	always @(posedge clk) begin
		q_p2_a0  <= q_w; q_p2_a1  <= q_w; q_p2_b0  <= q_w; q_p2_b1  <= q_w;
		m3_p2_a0 <= m3_p1; m3_p2_a1 <= m3_p1; m3_p2_b0 <= m3_p1; m3_p2_b1 <= m3_p1;
	end
	always @(posedge clk or posedge rst_inv_sc_rst[1]) begin
		if (rst_inv_sc_rst[1]) begin
			sticky_p2 <= 1'b0;
			ng_p2 <= 1'b0;
			v_zero_p2 <= 1'b0;
		end else begin
			sticky_p2 <= sticky_w;
			ng_p2 <= v_p1[31] ^ neg_p1;
			v_zero_p2 <= v_zero_p1_r[0];
		end
	end

	/* Stage 3 (P2 -> P3): 4-way split clamp q <= m3 (FO <= 14 per comparator copy) */
	wire [26:0] qm_d_a0, qm_d_a1, qm_d_b0, qm_d_b1;
	wire qm_bo_a0, qm_bo_a1, qm_bo_b0, qm_bo_b1;
	am_sub #(.W(27)) u_qm_a0 (.a(m3_p2_a0), .b(q_p2_a0), .bi(1'b0), .d(qm_d_a0), .bo(qm_bo_a0));
	am_sub #(.W(27)) u_qm_a1 (.a(m3_p2_a1), .b(q_p2_a1), .bi(1'b0), .d(qm_d_a1), .bo(qm_bo_a1));
	am_sub #(.W(27)) u_qm_b0 (.a(m3_p2_b0), .b(q_p2_b0), .bi(1'b0), .d(qm_d_b0), .bo(qm_bo_b0));
	am_sub #(.W(27)) u_qm_b1 (.a(m3_p2_b1), .b(q_p2_b1), .bi(1'b0), .d(qm_d_b1), .bo(qm_bo_b1));
	wire [26:0] q_c = {
		qm_bo_b1 ? m3_p2_b1[26:21] : q_p2_b1[26:21],
		qm_bo_b0 ? m3_p2_b0[20:14] : q_p2_b0[20:14],
		qm_bo_a1 ? m3_p2_a1[13:7]  : q_p2_a1[13:7],
		qm_bo_a0 ? m3_p2_a0[6:0]   : q_p2_a0[6:0]
	};

	wire [26:0] m3_m1_w;
	wire m3_m1_nc;
	am_sub #(.W(27)) u_m3_m1 (.a(m3_p2_a0), .b(27'd0), .bi(1'b1), .d(m3_m1_w), .bo(m3_m1_nc));

	(* extract_reset = "no" *) reg [26:0] q_p3, m3_p3, m3_m1_p3;
	reg sticky_p3, v_zero_p3;
	(* keep = "true", dont_touch = "true" *) reg [4:0] ng_p3_r;

	always @(posedge clk) begin
		q_p3 <= q_c;
		m3_p3 <= m3_p2_a0;
		m3_m1_p3 <= m3_m1_w;
	end
	always @(posedge clk or posedge rst_inv_sc_rst[2]) begin
		if (rst_inv_sc_rst[2]) begin
			sticky_p3 <= 1'b0;
			ng_p3_r <= 5'd0;
			v_zero_p3 <= 1'b0;
		end else begin
			sticky_p3 <= sticky_p2;
			ng_p3_r <= {5{ng_p2}};
			v_zero_p3 <= v_zero_p2;
		end
	end

	/* Stage 4 (P3 -> P4): r = m3 +/- q and fast qst_lt_m3 = ((q + sticky) < m3) (<= 12 FO4) */
	wire [26:0] r_w, mq_d_w;
	wire mq_bo_w;
	am_sub #(.W(27)) u_mq_cmp (.a(m3_p3), .b(q_p3), .bi(1'b1), .d(mq_d_w), .bo(mq_bo_w));
	wire qp1_eq_m3 = (q_p3 == m3_m1_p3);
	wire qst_lt_m3_w = !mq_bo_w && !(sticky_p3 && qp1_eq_m3);
	wire [26:0] q_rin_w = {
		ng_p3_r[4] ? ~q_p3[26:21] : q_p3[26:21],
		ng_p3_r[3] ? ~q_p3[20:14] : q_p3[20:14],
		ng_p3_r[2] ? ~q_p3[13:7]  : q_p3[13:7],
		ng_p3_r[1] ? ~q_p3[6:0]   : q_p3[6:0]
	};
	am_add #(.W(27)) u_r (
		.a(m3_p3),
		.b(q_rin_w),
		.ci(ng_p3_r[0] && !sticky_p3),
		.s(r_w),
		.co(carry_unused[3])
	);

	(* extract_reset = "no" *) reg [26:0] r_p4, m3_p4;
	(* keep = "true", dont_touch = "true" *) reg [4:0] zero_r_p4, v_zero_p4_r;

	always @(posedge clk) begin
		r_p4 <= r_w;
		m3_p4 <= m3_p3;
	end
	always @(posedge clk or posedge rst_inv_sc_rst[3]) begin
		if (rst_inv_sc_rst[3]) begin
			zero_r_p4 <= 5'd0;
			v_zero_p4_r <= 5'd0;
		end else begin
			zero_r_p4 <= {5{(ng_p3_r[0] && !qst_lt_m3_w)}};
			v_zero_p4_r <= {5{v_zero_p3}};
		end
	end

	/* Stage 5 (P4): final 1-FO4 mux (FO <= 7) */
	wire [26:0] o_mux;
	assign o_mux[6:0]   = v_zero_p4_r[0] ? m3_p4[6:0]   : zero_r_p4[0] ? 7'd0 : r_p4[6:0];
	assign o_mux[10:7]  = v_zero_p4_r[1] ? m3_p4[10:7]  : zero_r_p4[1] ? 4'd0 : r_p4[10:7];
	assign o_mux[13:11] = v_zero_p4_r[4] ? m3_p4[13:11] : zero_r_p4[4] ? 3'd0 : r_p4[13:11];
	assign o_mux[20:14] = v_zero_p4_r[2] ? m3_p4[20:14] : zero_r_p4[2] ? 7'd0 : r_p4[20:14];
	assign o_mux[26:21] = v_zero_p4_r[3] ? m3_p4[26:21] : zero_r_p4[3] ? 6'd0 : r_p4[26:21];
	assign o = o_mux;

	wire unused_ok = &{1'b0, unused_k_st_hi, carry_unused, qm_d_a0, qm_d_a1, qm_d_b0, qm_d_b1, mq_d_w, m3_m1_nc, sh_gt2_sum[8:0]};
endmodule

`default_nettype wire
