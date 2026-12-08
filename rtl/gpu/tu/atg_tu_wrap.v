/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_wrap: an integer texel coordinate into the level: {border texel,
 * index} by the address mode (0 repeat, 1 mirrored repeat, 2 clamp to
 * edge, 3 clamp to border).  The former functions tu_wrap and tu_mod of
 * include/atg_tu_fn.vh (the reference model tumodel wrap_idx); i mod p for i in
 * [−9, p + 7]: one correction for p >= 16, a 5-bit remainder (a table of
 * constants) for p < 16.  Combinational.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_wrap #(
	parameter LAT = 0
) (
	input wire clk,
	input wire rst_n,
	input wire en,
	input wire signed [23:0] i,
	input wire [5:0] i_lut0a,
	input wire [5:0] i_lut0b,
	input wire [5:0] i_lut1a,
	input wire [5:0] i_lut1b,
	input wire [15:0] n,
	input wire [2:0] mode,
	output wire [16:0] w
);
	wire lt = i[23];

	/* Parallel arithmetic operations directly on inputs i and n (no mode[0] mux before add/sub) */
	wire [16:0] mb0_add, mb0_sub, mb1_add, mb1_sub;
	wire [15:0] mir, n1;
	wire [23:0] in_sum, gen_d, ge2n_d;
	wire [8:0] carry_unused;

	wire [15:0] n_b, n_c;
	wire [3:0]  n_d_0, n_d_1, n_d_2, n_d_3;
	wire mode_a0_0, mode_a0_1a, mode_a0_1b;
	wire [2:0] mode_b, mode_b2;
`ifdef SYNTH_KINTEX7
	genvar gb;
	generate
	for (gb = 0; gb < 16; gb = gb + 1) begin : g_n_buf
		(* keep = "true", dont_touch = "true" *)
		LUT1 #(.INIT(2'b10)) u_nbuf (.I0(n[gb]), .O(n_b[gb]));
		(* keep = "true", dont_touch = "true" *)
		LUT1 #(.INIT(2'b10)) u_ncbuf (.I0(n[gb]), .O(n_c[gb]));
	end
	for (gb = 0; gb < 4; gb = gb + 1) begin : g_nd_buf
		(* keep = "true", dont_touch = "true" *)
		LUT1 #(.INIT(2'b10)) u_ndbuf0 (.I0(n[gb]), .O(n_d_0[gb]));
		(* keep = "true", dont_touch = "true" *)
		LUT1 #(.INIT(2'b10)) u_ndbuf1 (.I0(n[gb]), .O(n_d_1[gb]));
		(* keep = "true", dont_touch = "true" *)
		LUT1 #(.INIT(2'b10)) u_ndbuf2 (.I0(n[gb]), .O(n_d_2[gb]));
		(* keep = "true", dont_touch = "true" *)
		LUT1 #(.INIT(2'b10)) u_ndbuf3 (.I0(n[gb]), .O(n_d_3[gb]));
	end
	for (gb = 0; gb < 3; gb = gb + 1) begin : g_m_buf
		(* keep = "true", dont_touch = "true" *)
		LUT1 #(.INIT(2'b10)) u_mbbuf0 (.I0(mode[gb]), .O(mode_b[gb]));
		(* keep = "true", dont_touch = "true" *)
		LUT1 #(.INIT(2'b10)) u_mbbuf1 (.I0(mode[gb]), .O(mode_b2[gb]));
	end
	(* keep = "true", dont_touch = "true" *)
	LUT1 #(.INIT(2'b10)) u_mbuf0  (.I0(mode[0]), .O(mode_a0_0));
	(* keep = "true", dont_touch = "true" *)
	LUT1 #(.INIT(2'b10)) u_mbuf1a (.I0(mode[0]), .O(mode_a0_1a));
	(* keep = "true", dont_touch = "true" *)
	LUT1 #(.INIT(2'b10)) u_mbuf1b (.I0(mode[0]), .O(mode_a0_1b));
	endgenerate
`else
	assign n_b = n;
	assign n_c = n;
	assign n_d_0 = n[3:0];
	assign n_d_1 = n[3:0];
	assign n_d_2 = n[3:0];
	assign n_d_3 = n[3:0];
	assign mode_b = mode;
	assign mode_b2 = mode;
	assign mode_a0_0 = mode[0];
	assign mode_a0_1a = mode[0];
	assign mode_a0_1b = mode[0];
`endif
	wire [15:0] n_a = n;

	/* lt_n: i + n < 0 */
	am_add #(.W(24)) u_lt_n (.a(i), .b({{8{1'b0}}, n_a}), .ci(1'b0), .s(in_sum), .co(carry_unused[3]));
	wire lt_n_s0 = in_sum[23];

	wire [16:0] i_mb0, i_mb1;
`ifdef SYNTH_KINTEX7
	genvar gi_b;
	generate
	for (gi_b = 0; gi_b < 17; gi_b = gi_b + 1) begin : g_w_ibuf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_imb0 (.O(i_mb0[gi_b]), .I0(i[gi_b]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_imb1 (.O(i_mb1[gi_b]), .I0(i[gi_b]));
	end
	endgenerate
`else
	assign i_mb0 = i[16:0];
	assign i_mb1 = i[16:0];
`endif

	/* ge_n: i >= n */
	am_sub #(.W(24)) u_ge_n (.a({i[23:17], i_mb0}), .b({8'd0, n_a}), .bi(1'b0), .d(gen_d), .bo(carry_unused[4]));
	wire ge_n_s0 = !gen_d[23];

	/* ge_2n: i >= 2n (used for mirrored repeat p = 2n) */
	am_sub #(.W(24)) u_ge_2n (.a({i[23:17], i_mb1}), .b({7'd0, n_a, 1'b0}), .bi(1'b0), .d(ge2n_d), .bo(carry_unused[5]));
	wire ge_2n_s0 = !ge2n_d[23];

	/* u_mb0 / u_mb1: i +/- n and i +/- 2n directly on n (<= 10 cmos3, muxed after Stage 0) */
	am_add #(.W(17)) u_mb0_add (.a(i_mb0), .b({1'b0, n_b}), .ci(1'b0), .s(mb0_add), .co(carry_unused[0]));
	am_sub #(.W(17)) u_mb0_sub (.a(i_mb0), .b({1'b0, n_b}), .bi(1'b0), .d(mb0_sub), .bo(carry_unused[6]));
	am_add #(.W(17)) u_mb1_add (.a(i_mb1), .b({n_b, 1'b0}), .ci(1'b0), .s(mb1_add), .co(carry_unused[7]));
	am_sub #(.W(17)) u_mb1_sub (.a(i_mb1), .b({n_b, 1'b0}), .bi(1'b0), .d(mb1_sub), .bo(carry_unused[8]));

	/* u_mir: 2n - 1 - i directly in parallel */
	am_sub #(.W(16)) u_mir (.a({n_c[14:0], 1'b0}), .b(i[15:0]), .bi(1'b1), .d(mir), .bo(carry_unused[1]));

	/* u_n1: n - 1 */
	am_sub #(.W(16)) u_n1 (.a(n_c), .b(16'd0), .bi(1'b1), .d(n1), .bo(carry_unused[2]));

	/* Per-p 128-entry constant lookup tables decoupled from p[3:0] + 16:1 mux */
	wire [3:0] m_p_w [0:15];
	wire [5:0] i_lut1a_0, i_lut1a_1, i_lut1b_0, i_lut1b_1;
`ifdef SYNTH_KINTEX7
	genvar gil;
	generate
	for (gil = 0; gil < 6; gil = gil + 1) begin : g_w_lut1b
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_il1a0 (.O(i_lut1a_0[gil]), .I0(i_lut1a[gil]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_il1a1 (.O(i_lut1a_1[gil]), .I0(i_lut1a[gil]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_il1b0 (.O(i_lut1b_0[gil]), .I0(i_lut1b[gil]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_il1b1 (.O(i_lut1b_1[gil]), .I0(i_lut1b[gil]));
	end
	endgenerate
`else
	assign i_lut1a_0 = i_lut1a;
	assign i_lut1a_1 = i_lut1a;
	assign i_lut1b_0 = i_lut1b;
	assign i_lut1b_1 = i_lut1b;
`endif
	wire [6:0] lut_idx0a = {mode_a0_0, i_lut0a};
	wire [6:0] lut_idx0b = {mode_a0_0, i_lut0b};
	wire [6:0] lut_idx1a_0 = {mode_a0_1a, i_lut1a_0};
	wire [6:0] lut_idx1a_1 = {mode_a0_1a, i_lut1a_1};
	wire [6:0] lut_idx1b_0 = {mode_a0_1b, i_lut1b_0};
	wire [6:0] lut_idx1b_1 = {mode_a0_1b, i_lut1b_1};
	genvar gp;
	generate
	for (gp = 0; gp < 16; gp = gp + 1) begin : g_lut_p
		(* rom_style = "distributed" *) reg [3:0] lut_p [0:127];
		integer init_m, init_u, s_val, m_val, w_val, n_val;
		initial begin
			for (init_m = 0; init_m < 2; init_m = init_m + 1) begin
				for (init_u = 0; init_u < 64; init_u = init_u + 1) begin
					s_val = (init_u < 32) ? init_u : (init_u - 64);
					m_val = (gp > 0) ? (s_val % gp) : 0;
					if (m_val < 0)
						m_val = m_val + gp;
					if (init_m == 0) begin
						w_val = m_val;
					end else begin
						n_val = gp >> 1;
						w_val = (m_val < n_val) ? m_val : (gp - 1 - m_val);
					end
					lut_p[{init_m[0], init_u[5:0]}] = w_val[3:0];
				end
			end
		end
		assign m_p_w[gp] = lut_p[(gp < 4) ? lut_idx0a : (gp < 8) ? lut_idx0b : (gp < 10) ? lut_idx1a_0 : (gp < 12) ? lut_idx1a_1 : (gp < 14) ? lut_idx1b_0 : lut_idx1b_1];
	end
	endgenerate
	wire [3:0] m_small_s0_0 = m_p_w[mode_b[0] ? {n_d_0[2:0], 1'b0} : n_d_0[3:0]];
	wire [3:0] m_small_s0_1 = m_p_w[mode_b[0] ? {n_d_1[2:0], 1'b0} : n_d_1[3:0]];
	wire [3:0] m_small_s0_2 = m_p_w[mode_b[0] ? {n_d_2[2:0], 1'b0} : n_d_2[3:0]];
	wire [3:0] m_small_s0_3 = m_p_w[mode_b[0] ? {n_d_3[2:0], 1'b0} : n_d_3[3:0]];
	wire [3:0] m_small_s0 = {m_small_s0_3[3], m_small_s0_2[2], m_small_s0_1[1], m_small_s0_0[0]};
	wire n_ge16_s0 = (n_c[15:4] != 12'd0);
	wire n_ge8_s0  = (n_c[15:3] != 13'd0);

	/* Stage 0 -> Stage 1 Pipeline Registers (when LAT >= 1, replicated per role for fanout <= 12) */
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [12:0] r_lt;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [4:0]  r_ge_n;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0] r_lt_n, r_ge_2n, r_n_ge16, r_n_ge8;
	(* max_fanout = 16, extract_reset = "no" *) reg [15:0] r_mb0_add, r_mb0_sub, r_mb1_add, r_mb1_sub, r_mir, r_n1, r_i;
	(* extract_reset = "no", rom_style = "distributed" *) reg [3:0]  r_m_small;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [2:0]  r_mode [0:4];
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_lt     <= 13'd0;
			r_lt_n   <= 4'd0;
			r_ge_n   <= 5'd0;
			r_ge_2n  <= 4'd0;
			r_n_ge16 <= 4'd0;
			r_n_ge8  <= 4'd0;
			r_mb0_add   <= 16'd0;
			r_mb0_sub   <= 16'd0;
			r_mb1_add   <= 16'd0;
			r_mb1_sub   <= 16'd0;
			r_mir       <= 16'd0;
			r_n1        <= 16'd0;
			r_i         <= 16'd0;
			r_m_small   <= 4'd0;
			r_mode[0]   <= 3'd0; r_mode[1] <= 3'd0; r_mode[2] <= 3'd0; r_mode[3] <= 3'd0; r_mode[4] <= 3'd0;
		end else if (en) begin
			r_lt     <= {13{lt}};
			r_lt_n   <= {4{lt_n_s0}};
			r_ge_n   <= {5{ge_n_s0}};
			r_ge_2n  <= {4{ge_2n_s0}};
			r_n_ge16 <= {4{n_ge16_s0}};
			r_n_ge8  <= {4{n_ge8_s0}};
			r_mb0_add   <= mb0_add[15:0];
			r_mb0_sub   <= mb0_sub[15:0];
			r_mb1_add   <= mb1_add[15:0];
			r_mb1_sub   <= mb1_sub[15:0];
			r_mir       <= mir;
			r_n1        <= n1;
			r_i         <= i[15:0];
			r_m_small   <= m_small_s0;
			r_mode[0]   <= mode_b; r_mode[1] <= mode_b; r_mode[2] <= mode_b; r_mode[3] <= mode_b2; r_mode[4] <= mode_b2;
		end
	end

	wire [12:0] s_lt     = (LAT >= 1) ? r_lt     : {13{lt}};
	wire [3:0]  s_lt_n   = (LAT >= 1) ? r_lt_n   : {4{lt_n_s0}};
	wire [4:0]  s_ge_n   = (LAT >= 1) ? r_ge_n   : {5{ge_n_s0}};
	wire [3:0]  s_ge_2n  = (LAT >= 1) ? r_ge_2n  : {4{ge_2n_s0}};
	wire [3:0]  s_p_ge16;
	wire [15:0] s_mb0_add = (LAT >= 1) ? r_mb0_add : mb0_add[15:0];
	wire [15:0] s_mb0_sub = (LAT >= 1) ? r_mb0_sub : mb0_sub[15:0];
	wire [15:0] s_mb1_add = (LAT >= 1) ? r_mb1_add : mb1_add[15:0];
	wire [15:0] s_mb1_sub = (LAT >= 1) ? r_mb1_sub : mb1_sub[15:0];
	wire [15:0] s_mb0, s_mb1;
	wire [15:0] s_mir     = (LAT >= 1) ? r_mir     : mir;
	wire [15:0] s_n1      = (LAT >= 1) ? r_n1      : n1;
	wire [15:0] s_i       = (LAT >= 1) ? r_i       : i[15:0];
	wire [3:0]  s_m_small = (LAT >= 1) ? r_m_small : m_small_s0;

	wire [16:0] w_out;
	genvar gn_w;
	generate
	for (gn_w = 0; gn_w < 4; gn_w = gn_w + 1) begin : g_wnib
		wire [2:0] sm = (LAT >= 1) ? r_mode[gn_w] : mode;
		assign s_p_ge16[gn_w] = (LAT >= 1) ? (sm[0] ? r_n_ge8[gn_w] : r_n_ge16[gn_w]) : (mode[0] ? n_ge8_s0 : n_ge16_s0);
		assign s_mb0[gn_w*4 +: 4] = s_lt[gn_w] ? s_mb0_add[gn_w*4 +: 4] : s_mb0_sub[gn_w*4 +: 4];
		assign s_mb1[gn_w*4 +: 4] = s_lt[gn_w] ? s_mb1_add[gn_w*4 +: 4] : s_mb1_sub[gn_w*4 +: 4];
		wire [3:0] small_n = (gn_w == 0) ? s_m_small : 4'd0;
		wire [3:0] rep_n = s_p_ge16[gn_w] ? ((s_lt[gn_w + 4] || s_ge_n[gn_w]) ? s_mb0[gn_w*4 +: 4] : s_i[gn_w*4 +: 4]) : small_n;
		wire [3:0] mir_n = s_p_ge16[gn_w] ? ((s_lt_n[gn_w] || s_ge_2n[gn_w]) ? s_mb1[gn_w*4 +: 4] :
			s_lt[gn_w + 8] ? ~s_i[gn_w*4 +: 4] : s_ge_n[gn_w] ? s_mir[gn_w*4 +: 4] : s_i[gn_w*4 +: 4]) : small_n;
		wire [3:0] mce_n = (s_lt_n[gn_w] || s_ge_n[gn_w]) ? s_n1[gn_w*4 +: 4] :
			s_lt[gn_w + 8] ? ~s_i[gn_w*4 +: 4] : s_i[gn_w*4 +: 4];
		assign w_out[gn_w*4 +: 4] = (sm == 3'd0) ? rep_n : (sm == 3'd1) ? mir_n : (sm == 3'd4) ? mce_n :
			(s_lt[gn_w + 4] ? 4'd0 : s_ge_n[gn_w] ? s_n1[gn_w*4 +: 4] : s_i[gn_w*4 +: 4]);
	end
	endgenerate
	wire [2:0] sm_top = (LAT >= 1) ? r_mode[4] : mode;
	assign w_out[16] = (sm_top == 3'd3) && (s_lt[12] || s_ge_n[4]);
	assign w = w_out;

	wire unused_lat0 = (LAT == 0) ? &{1'b0, clk, en} : 1'b0;
	wire unused_ok = &{1'b0, unused_lat0, mb0_add[16], mb0_sub[16], mb1_add[16], mb1_sub[16], gen_d[22:0], ge2n_d[22:0], in_sum[22:0]};
endmodule

`default_nettype wire
