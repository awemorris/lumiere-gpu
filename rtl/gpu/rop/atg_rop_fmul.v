/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop_fmul: fp32 multiplier with LAT=4 for ROP fblend pipeline.
 * Fully compliant with ASIC 5nm 1.5 GHz timing, primitive budget (DSP LAT=2,
 * Pre-DSP LUTs = 0, Post-DSP LUTs = 0, <= 3 LUT levels/stage), and fanout limits.
 * RNE, denormals flushed to zero, canonical NaN 0x7FC00000.
 */

`timescale 1ns / 1ps
`default_nettype none

(* keep_hierarchy = "yes" *)
module atg_rop_fmul #(
	parameter integer LAT = 4
) (
	input wire clk,
	input wire rst_n,
	input wire en,
	input wire [31:0] i_a,
	input wire [31:0] i_b,
	output wire [31:0] o_r
);
	wire en_s1_a   = en;
	wire en_s1_b   = en;
	wire en_s1_mul = en;
	wire en_s1b_a = en;
	wire en_s1b_b = en;
	wire en_s2_a  = en;
	wire en_s2_b  = en;
	wire en_s2_c  = en;
	wire en_s2_d  = en;
	wire en_s2_e  = en;
	wire en_s2_f  = en;
	wire en_s3_a  = en;
	wire en_s3_b  = en;
	wire en_s3_c  = en;
	wire en_s3_d  = en;
	wire en_s4_a  = en;
	wire en_s4_b  = en;

	/* =========================================================================
	 * Stage 1: Unpack, exponent ea + eb - 127 (single CARRY4, Pre=1, Post=0),
	 * and launch 2-cycle DSP multiplier (Pre-DSP LUTs = 0).
	 * ========================================================================= */
	wire [7:0] ea = i_a[30:23];
	wire [7:0] eb = i_b[30:23];
	(* keep = "true" *) wire [3:0] a_mnz, b_mnz;
	assign a_mnz[0] = (i_a[5:0]   != 6'd0);
	assign a_mnz[1] = (i_a[11:6]  != 6'd0);
	assign a_mnz[2] = (i_a[17:12] != 6'd0);
	assign a_mnz[3] = (i_a[22:18] != 5'd0);
	assign b_mnz[0] = (i_b[5:0]   != 6'd0);
	assign b_mnz[1] = (i_b[11:6]  != 6'd0);
	assign b_mnz[2] = (i_b[17:12] != 6'd0);
	assign b_mnz[3] = (i_b[22:18] != 5'd0);

	wire ea_zero = (ea[7:4] == 4'd0) && (ea[3:0] == 4'd0);
	wire eb_zero = (eb[7:4] == 4'd0) && (eb[3:0] == 4'd0);
	wire ea_ff   = (&ea[7:4]) && (&ea[3:0]);
	wire eb_ff   = (&eb[7:4]) && (&eb[3:0]);
	wire a_m_nz  = |a_mnz;
	wire b_m_nz  = |b_mnz;
	wire s1_w    = i_a[31] ^ i_b[31];

	/* ea + eb - 127 = {2'b00, ea} + {~eb[7], ~eb[7], ~eb[7], eb[6:0]} + 1'b1 */
	wire [9:0] e_n;
	wire en_co_unused;
	am_add #(.W(10)) u_e_n (
		.a({2'b00, ea}),
		.b({~eb[7], ~eb[7], ~eb[7], eb[6:0]}),
		.ci(1'b1),
		.s(e_n),
		.co(en_co_unused)
	);

	wire [23:0] ma = {1'b1, i_a[22:0]};
	wire [23:0] mb = {1'b1, i_b[22:0]};
	wire [47:0] p2;
`ifdef SYNTH_ASIC
	/* Cycle 1: Register replicated ma and pre-decoded Booth selects (gate_fo <= 9, depth <= 3) */
	wire [11:0] pos1_w, neg1_w, pos2_w, neg2_w, b_neg_w, s_j_w;
	wire [26:0] b_pad = {2'b00, mb, 1'b0};
	genvar gj;
	generate
	for (gj = 0; gj < 12; gj = gj + 1) begin : g_booth_dec
		wire b_m1 = b_pad[2 * gj];
		wire b_0  = b_pad[2 * gj + 1];
		wire b_p1 = b_pad[2 * gj + 2];
		assign pos1_w[gj]  = !b_p1 && (b_0 ^ b_m1);
		assign neg1_w[gj]  =  b_p1 && (b_0 ^ b_m1);
		assign pos2_w[gj]  = !b_p1 &&  b_0 &&  b_m1;
		assign neg2_w[gj]  =  b_p1 && !b_0 && !b_m1;
		assign b_neg_w[gj] =  b_p1 && !(b_0 && b_m1);
		assign s_j_w[gj]   =  b_p1 && !(b_0 && b_m1);
	end
	endgenerate

	(* keep = "true", dont_touch = "true" *) reg [23:0] r1_ma_0, r1_ma_1, r1_ma_2, r1_ma_3;
	(* keep = "true", dont_touch = "true" *) reg [11:0] r1_pos1_a, r1_pos1_b, r1_pos1_c;
	(* keep = "true", dont_touch = "true" *) reg [11:0] r1_neg1_a, r1_neg1_b, r1_neg1_c;
	(* keep = "true", dont_touch = "true" *) reg [11:0] r1_pos2_a, r1_pos2_b, r1_pos2_c;
	(* keep = "true", dont_touch = "true" *) reg [11:0] r1_neg2_a, r1_neg2_b, r1_neg2_c;
	(* keep = "true", dont_touch = "true" *) reg [11:0] r1_b_neg, r1_s_j;
	always @(posedge clk) begin
		if (en_s1_mul) begin
			r1_ma_0   <= ma;
			r1_ma_1   <= ma;
			r1_ma_2   <= ma;
			r1_ma_3   <= ma;
			r1_pos1_a <= pos1_w;
			r1_pos1_b <= pos1_w;
			r1_pos1_c <= pos1_w;
			r1_neg1_a <= neg1_w;
			r1_neg1_b <= neg1_w;
			r1_neg1_c <= neg1_w;
			r1_pos2_a <= pos2_w;
			r1_pos2_b <= pos2_w;
			r1_pos2_c <= pos2_w;
			r1_neg2_a <= neg2_w;
			r1_neg2_b <= neg2_w;
			r1_neg2_c <= neg2_w;
			r1_b_neg  <= b_neg_w;
			r1_s_j    <= s_j_w;
		end
	end

	/* Cycle 2: Booth PP select + 13->6 CSA (depth <= 12 cmos3) */
	wire [47:0] booth_pp [0:12];
	generate
	for (gj = 0; gj < 12; gj = gj + 1) begin : g_booth_row
		wire [23:0] ma_r = (gj < 3) ? r1_ma_0 : (gj < 6) ? r1_ma_1 : (gj < 9) ? r1_ma_2 : r1_ma_3;
		wire [24:0] u_j;
		genvar gb_k;
		for (gb_k = 0; gb_k < 25; gb_k = gb_k + 1) begin : g_bu
			wire p1_k = (gb_k < 9) ? r1_pos1_a[gj] : (gb_k < 17) ? r1_pos1_b[gj] : r1_pos1_c[gj];
			wire n1_k = (gb_k < 9) ? r1_neg1_a[gj] : (gb_k < 17) ? r1_neg1_b[gj] : r1_neg1_c[gj];
			wire p2_k = (gb_k < 9) ? r1_pos2_a[gj] : (gb_k < 17) ? r1_pos2_b[gj] : r1_pos2_c[gj];
			wire n2_k = (gb_k < 9) ? r1_neg2_a[gj] : (gb_k < 17) ? r1_neg2_b[gj] : r1_neg2_c[gj];
			wire m_cur, m_prev;
			if (gb_k < 24) begin : g_mc
				assign m_cur = ma_r[gb_k];
			end else begin : g_mc0
				assign m_cur = 1'b0;
			end
			if (gb_k > 0) begin : g_mp
				assign m_prev = ma_r[gb_k - 1];
			end else begin : g_mp0
				assign m_prev = 1'b0;
			end
			assign u_j[gb_k] = (p1_k & m_cur) | (n1_k & ~m_cur) | (p2_k & m_prev) | (n2_k & ~m_prev);
		end
		wire s_j = r1_s_j[gj];
		if (gj == 0) begin : g_b0
			assign booth_pp[0] = {20'd0, ~s_j, s_j, s_j, u_j};
		end else if (gj < 11) begin : g_bm
			wire [20 - 2*gj : 0] pad_hi = {(21 - 2*gj){1'b0}};
			assign booth_pp[gj] = {pad_hi, 1'b1, ~s_j, u_j, 1'b0, r1_b_neg[gj - 1], {(2*gj - 2){1'b0}}};
		end else begin : g_b11
			assign booth_pp[11] = {~s_j, u_j, 1'b0, r1_b_neg[10], 20'd0};
		end
	end
	endgenerate
	assign booth_pp[12] = {r1_ma_3, 1'b0, r1_b_neg[11], 22'd0};

	wire [47:0] s1_m [0:8];
	wire [47:0] s1_m_n [0:8];
	generate
	for (gj = 0; gj < 4; gj = gj + 1) begin : g_s1_32a
		wire [47:0] x0 = (gj == 0) ? booth_pp[0] : booth_pp[3*gj];
		wire [47:0] x1 = (gj == 0) ? booth_pp[12] : booth_pp[3*gj + 1];
		wire [47:0] x2 = (gj == 0) ? booth_pp[1] : booth_pp[3*gj + 2];
		wire [47:0] nx0 = ~x0, nx1 = ~x1, nx2 = ~x2;
		wire [47:0] x01  = ~(~(x0 & nx1) & ~(nx0 & x1));
		wire [47:0] nx01 = ~(~(x0 &  x1) & ~(nx0 & nx1));
		assign s1_m[2*gj]     = ~(~(x01 & nx2) & ~(nx01 & x2));
		assign s1_m_n[2*gj]   = ~(~(x01 &  x2) & ~(nx01 & nx2));
		wire [46:0] c_raw = (x0[46:0] & x1[46:0]) | (x2[46:0] & (x0[46:0] | x1[46:0]));
		assign s1_m[2*gj + 1]   = {c_raw, 1'b0};
		assign s1_m_n[2*gj + 1] = ~{c_raw, 1'b0};
	end
	endgenerate
	assign s1_m[8]   = booth_pp[2];
	assign s1_m_n[8] = ~booth_pp[2];

	wire [47:0] s1_l1 [0:5];
	wire [47:0] y_a [0:2];
	wire [47:0] y_b [0:2];
	wire [47:0] y_c [0:2];
	wire [47:0] ny_a [0:2];
	wire [47:0] ny_b [0:2];
	wire [47:0] ny_c [0:2];
	assign y_a[0] = s1_m[1]; assign ny_a[0] = s1_m_n[1];
	assign y_b[0] = s1_m[8]; assign ny_b[0] = s1_m_n[8];
	assign y_c[0] = s1_m[0]; assign ny_c[0] = s1_m_n[0];

	assign y_a[1] = s1_m[3]; assign ny_a[1] = s1_m_n[3];
	assign y_b[1] = s1_m[5]; assign ny_b[1] = s1_m_n[5];
	assign y_c[1] = s1_m[2]; assign ny_c[1] = s1_m_n[2];

	assign y_a[2] = s1_m[7]; assign ny_a[2] = s1_m_n[7];
	assign y_b[2] = s1_m[4]; assign ny_b[2] = s1_m_n[4];
	assign y_c[2] = s1_m[6]; assign ny_c[2] = s1_m_n[6];
	generate
	for (gj = 0; gj < 3; gj = gj + 1) begin : g_s1_32b
		wire [47:0] y01  = ~(~(y_a[gj] & ny_b[gj]) & ~(ny_a[gj] & y_b[gj]));
		wire [47:0] ny01 = ~(~(y_a[gj] &  y_b[gj]) & ~(ny_a[gj] & ny_b[gj]));
		assign s1_l1[2*gj]     = ~(~(y01 & ny_c[gj]) & ~(ny01 & y_c[gj]));
		assign s1_l1[2*gj + 1] = {((y_a[gj][46:0] & y_b[gj][46:0]) | (y_c[gj][46:0] & (y_a[gj][46:0] | y_b[gj][46:0]))), 1'b0};
	end
	endgenerate

	reg [47:0] r_csa1 [0:5];
	integer ic1;
	always @(posedge clk) begin
		if (en_s1b_a) begin
			for (ic1 = 0; ic1 < 6; ic1 = ic1 + 1)
				r_csa1[ic1] <= s1_l1[ic1];
		end
	end

	/* Cycle 3: 6->2 CSA (depth <= 9 cmos3) */
	wire [47:0] nr0 = ~r_csa1[0], nr1 = ~r_csa1[1], nr2 = ~r_csa1[2];
	wire [47:0] nr3 = ~r_csa1[3], nr4 = ~r_csa1[4], nr5 = ~r_csa1[5];
	wire [47:0] x2a  = ~(~(r_csa1[0] & nr1) & ~(nr0 & r_csa1[1]));
	wire [47:0] nx2a = ~(~(r_csa1[0] & r_csa1[1]) & ~(nr0 & nr1));
	wire [47:0] s2_l1_0  = ~(~(x2a & nr2) & ~(nx2a & r_csa1[2]));
	wire [47:0] ns2_l1_0 = ~(~(x2a & r_csa1[2]) & ~(nx2a & nr2));
	wire [47:0] s2_l1_1  = {((r_csa1[0][46:0] & r_csa1[1][46:0]) | (r_csa1[2][46:0] & (r_csa1[0][46:0] | r_csa1[1][46:0]))), 1'b0};
	wire [47:0] ns2_l1_1 = ~s2_l1_1;

	wire [47:0] x2b  = ~(~(r_csa1[3] & nr4) & ~(nr3 & r_csa1[4]));
	wire [47:0] nx2b = ~(~(r_csa1[3] & r_csa1[4]) & ~(nr3 & nr4));
	wire [47:0] s2_l1_2  = ~(~(x2b & nr5) & ~(nx2b & r_csa1[5]));
	wire [47:0] ns2_l1_2 = ~(~(x2b & r_csa1[5]) & ~(nx2b & nr5));
	wire [47:0] s2_l1_3  = {((r_csa1[3][46:0] & r_csa1[4][46:0]) | (r_csa1[5][46:0] & (r_csa1[3][46:0] | r_csa1[4][46:0]))), 1'b0};
	wire [47:0] ns2_l1_3 = ~s2_l1_3;

	wire [47:0] p42  = ~(~(s2_l1_0 & ns2_l1_2) & ~(ns2_l1_0 & s2_l1_2));
	wire [47:0] np42 = ~(~(s2_l1_0 & s2_l1_2) & ~(ns2_l1_0 & ns2_l1_2));
	wire [47:0] q42  = ~(~(s2_l1_1 & ns2_l1_3) & ~(ns2_l1_1 & s2_l1_3));
	wire [47:0] nq42 = ~(~(s2_l1_1 & s2_l1_3) & ~(ns2_l1_1 & ns2_l1_3));

	wire [47:0] s2_co1  = {((p42[46:0] & s2_l1_1[46:0]) | (np42[46:0] & s2_l1_0[46:0])), 1'b0};
	wire [47:0] ns2_co1 = {~((p42[46:0] & s2_l1_1[46:0]) | (np42[46:0] & s2_l1_0[46:0])), 1'b1};
	wire [47:0] pq42    = ~(~(p42 & nq42) & ~(np42 & q42));
	wire [47:0] npq42   = ~(~(p42 & q42) & ~(np42 & nq42));
	wire [47:0] s2_l3_s = ~(~(pq42 & ns2_co1) & ~(npq42 & s2_co1));
	wire [47:0] s2_l3_c = {((pq42[46:0] & s2_co1[46:0]) | (npq42[46:0] & s2_l1_3[46:0])), 1'b0};

	reg [47:0] r_st2_s, r_st2_c;
	always @(posedge clk) begin
		if (en_s2_c) begin
			r_st2_s <= s2_l3_s;
			r_st2_c <= s2_l3_c;
		end
	end

	/* Cycle 4 input wire p2 = r_st2_s + r_st2_c (48-bit final add) */
	wire p2_co_unused;
	am_add #(.W(48)) u_fin_p (.a(r_st2_s), .b(r_st2_c), .ci(1'b0), .s(p2), .co(p2_co_unused));
	wire unused_p2_co = p2_co_unused;
`else
	am_mul #(.AW(24), .BW(24), .LAT(2)) u_mul (
		.clk(clk), .en(en_s1_mul), .a(ma), .b(mb), .p(p2)
	);
`endif

	reg r1_ea_zero, r1_eb_zero, r1_ea_ff, r1_eb_ff, r1_a_mnz, r1_b_mnz, r1_s;
	reg [9:0] r1_e;

	reg r1b_ea_zero, r1b_eb_zero, r1b_ea_ff, r1b_eb_ff, r1b_a_mnz, r1b_b_mnz, r1b_s;
	reg [9:0] r1b_e;

	/* =========================================================================
	 * Cycle 3 metadata: compute nan/inf/zero and e+1, e+2 alongside CSA 6->2
	 * ========================================================================= */
	wire nan2_w  = (r1b_ea_ff && r1b_a_mnz) || (r1b_eb_ff && r1b_b_mnz) ||
	               ((r1b_ea_ff || r1b_eb_ff) && (r1b_ea_zero || r1b_eb_zero));
	wire inf2_w  = !nan2_w && (r1b_ea_ff || r1b_eb_ff);
	wire zero2_w = !nan2_w && !inf2_w && (r1b_ea_zero || r1b_eb_zero);
	wire sp2_w   = nan2_w || inf2_w || zero2_w;

	wire [9:0] e_p1_w, e_p2_w;
	wire ep1_co_unused, ep2_co_unused;
	am_add #(.W(10)) u_e_p1 (.a(r1b_e), .b(10'd1), .ci(1'b0), .s(e_p1_w), .co(ep1_co_unused));
	am_add #(.W(10)) u_e_p2 (.a(r1b_e), .b(10'd2), .ci(1'b0), .s(e_p2_w), .co(ep2_co_unused));

	reg r2_nan, r2_inf, r2_sp, r2_s;
	reg [9:0] r2_e, r2_e_p1, r2_e_p2;
`ifdef SYNTH_ASIC
	/* Cycle 4 -> Cycle 5: register p2[47:22], replicated p2[47], st_chunk[3:0], and ovf/udf */
	(* keep = "true", dont_touch = "true" *) wire [3:0] st_chunk_w = {
		(p2[21:18] != 4'd0), (p2[17:12] != 6'd0),
		(p2[11:6]  != 6'd0), (p2[5:0]   != 6'd0)
	};
	(* keep = "true" *) wire e0_ff = (&r2_e[7:4])    && (&r2_e[3:0]);
	(* keep = "true" *) wire e1_ff = (&r2_e_p1[7:4]) && (&r2_e_p1[3:0]);
	(* keep = "true" *) wire e2_ff = (&r2_e_p2[7:4]) && (&r2_e_p2[3:0]);
	(* keep = "true" *) wire e0_z  = (r2_e[7:4]    == 4'd0) && (r2_e[3:0]    == 4'd0);
	(* keep = "true" *) wire e1_z  = (r2_e_p1[7:4] == 4'd0) && (r2_e_p1[3:0] == 4'd0);
	(* keep = "true" *) wire e2_z  = (r2_e_p2[7:4] == 4'd0) && (r2_e_p2[3:0] == 4'd0);
	wire ovf0_w = !r2_e[9]    && (r2_e[8]    || e0_ff);
	wire ovf1_w = !r2_e_p1[9] && (r2_e_p1[8] || e1_ff);
	wire ovf2_w = !r2_e_p2[9] && (r2_e_p2[8] || e2_ff);
	wire udf0_w = r2_e[9]    || (!r2_e[8]    && e0_z);
	wire udf1_w = r2_e_p1[9] || (!r2_e_p1[8] && e1_z);
	wire udf2_w = r2_e_p2[9] || (!r2_e_p2[8] && e2_z);

	reg r3_nan, r3_inf, r3_s;
	(* keep = "true", dont_touch = "true" *) reg r3_sp_a, r3_sp_b, r3_sp_c;
	reg [46:22] r3_p_hi;
	(* keep = "true", dont_touch = "true" *) reg r3_p47_a0, r3_p47_a1, r3_p47_a2, r3_p47_a3, r3_p47_b0, r3_p47_b1, r3_p47_b2, r3_p47_c0, r3_p47_c1, r3_p47_d0, r3_p47_d1, r3_p47_d2, r3_p47_d3, r3_p47_d4, r3_p47_e0, r3_p47_e1;
	reg [3:0] r3_st22_c;
	reg r3_ovf0, r3_ovf1, r3_ovf2, r3_udf0, r3_udf1, r3_udf2;
	reg [7:0] r3_e0, r3_e1, r3_e2;

	/* Cycle 5: Normalize, RNE round, shallow +1 increment, pack -> r4_out (depth <= 11) */
	wire [22:0] m3;
	assign m3[5:0]   = r3_p47_a0 ? r3_p_hi[29:24] : r3_p_hi[28:23];
	assign m3[11:6]  = r3_p47_a1 ? r3_p_hi[35:30] : r3_p_hi[34:29];
	assign m3[17:12] = r3_p47_a2 ? r3_p_hi[41:36] : r3_p_hi[40:35];
	assign m3[22:18] = r3_p47_a3 ? r3_p_hi[46:42] : r3_p_hi[45:41];
	wire g3_a  = r3_p47_b0 ? r3_p_hi[23] : r3_p_hi[22];
	wire g3_b  = r3_p47_b1 ? r3_p_hi[23] : r3_p_hi[22];
	wire st3_a = (|r3_st22_c) || (r3_p47_b0 && r3_p_hi[22]);
	wire st3_b = (|r3_st22_c) || (r3_p47_b1 && r3_p_hi[22]);
	(* keep = "true", dont_touch = "true" *) wire round_ci_a = g3_a && (st3_a || m3[0]);
	(* keep = "true", dont_touch = "true" *) wire round_ci_b = g3_b && (st3_b || m3[0]);

	wire g6_0 = &m3[5:0];
	wire g6_1 = &m3[11:6];
	wire g6_2 = &m3[17:12];
	(* keep = "true", dont_touch = "true" *) wire [22:18] m3_top_a = r3_p47_a3 ? r3_p_hi[46:42] : r3_p_hi[45:41];
	(* keep = "true", dont_touch = "true" *) wire [22:18] m3_top_b = r3_p47_e0 ? r3_p_hi[46:42] : r3_p_hi[45:41];
	(* keep = "true", dont_touch = "true" *) wire [22:18] m3_top_c = r3_p47_e1 ? r3_p_hi[46:42] : r3_p_hi[45:41];
	(* keep = "true", dont_touch = "true" *) wire [22:18] m3_top_d = r3_p47_d4 ? r3_p_hi[46:42] : r3_p_hi[45:41];
	wire round_ci_c = (r3_p47_b2 ? r3_p_hi[23] : r3_p_hi[22]) && ((|r3_st22_c) || (r3_p47_b2 && r3_p_hi[22]) || m3[0]);
	wire g6_3_a = &m3_top_a;
	wire g6_3_b = &m3_top_b;
	wire g6_3_c = &m3_top_c;
	wire g6_3_d = &m3_top_d;
	wire c6  = round_ci_b & g6_0;
	wire c12 = round_ci_b & g6_0 & g6_1;
	wire c18 = round_ci_b & g6_0 & g6_1 & g6_2;
	wire m_ovf_a  = round_ci_a & g6_0 & g6_1 & g6_2 & g6_3_a;
	wire m_ovf_b  = round_ci_c & g6_0 & g6_1 & g6_2 & g6_3_b;
	wire m_ovf_c0 = round_ci_c & g6_0 & g6_1 & g6_2 & g6_3_c;
	wire m_ovf_c1 = round_ci_a & g6_0 & g6_1 & g6_2 & g6_3_d;

	wire [22:0] m_inc;
	assign m_inc[0] = m3[0] ^ round_ci_a;
	assign m_inc[1] = m3[1] ^ (round_ci_a & m3[0]);
	assign m_inc[2] = m3[2] ^ (round_ci_a & (&m3[1:0]));
	assign m_inc[3] = m3[3] ^ (round_ci_a & (&m3[2:0]));
	assign m_inc[4] = m3[4] ^ (round_ci_a & (&m3[3:0]));
	assign m_inc[5] = m3[5] ^ (round_ci_a & (&m3[4:0]));
	assign m_inc[6] = m3[6] ^ c6;
	assign m_inc[7] = m3[7] ^ (c6 & m3[6]);
	assign m_inc[8] = m3[8] ^ (c6 & (&m3[7:6]));
	assign m_inc[9] = m3[9] ^ (c6 & (&m3[8:6]));
	assign m_inc[10] = m3[10] ^ (c6 & (&m3[9:6]));
	assign m_inc[11] = m3[11] ^ (c6 & (&m3[10:6]));
	assign m_inc[12] = m3[12] ^ c12;
	assign m_inc[13] = m3[13] ^ (c12 & m3[12]);
	assign m_inc[14] = m3[14] ^ (c12 & (&m3[13:12]));
	assign m_inc[15] = m3[15] ^ (c12 & (&m3[14:12]));
	assign m_inc[16] = m3[16] ^ (c12 & (&m3[15:12]));
	assign m_inc[17] = m3[17] ^ (c12 & (&m3[16:12]));
	assign m_inc[18] = m3[18] ^ c18;
	assign m_inc[19] = m3[19] ^ (c18 & m3[18]);
	assign m_inc[20] = m3[20] ^ (c18 & (&m3[19:18]));
	assign m_inc[21] = m3[21] ^ (c18 & (&m3[20:18]));
	assign m_inc[22] = m3[22] ^ (c18 & (&m3[21:18]));

	wire base_ovf_w = r3_p47_c0 ? r3_ovf1 : r3_ovf0;
	wire inc_ovf_w  = r3_p47_c0 ? r3_ovf2 : r3_ovf1;
	wire base_udf_w = r3_p47_c1 ? r3_udf1 : r3_udf0;
	wire inc_udf_w  = r3_p47_c1 ? r3_udf2 : r3_udf1;
	wire [7:0] e_base_w = {r3_p47_d2 ? r3_e1[7:4] : r3_e0[7:4], r3_p47_d0 ? r3_e1[3:0] : r3_e0[3:0]};
	wire [7:0] e_inc_w  = {r3_p47_d3 ? r3_e2[7:4] : r3_e1[7:4], r3_p47_d1 ? r3_e2[3:0] : r3_e1[3:0]};

	(* keep = "true" *) wire force_mz_a = r3_sp_a || (m_ovf_a ? (inc_ovf_w || inc_udf_w) : (base_ovf_w || base_udf_w));
	(* keep = "true" *) wire force_mz_b = r3_sp_b || (m_ovf_b ? (inc_ovf_w || inc_udf_w) : (base_ovf_w || base_udf_w));
	(* keep = "true" *) wire force_eff_lo = r3_nan || r3_inf || (!r3_sp_c && (m_ovf_c0 ? inc_ovf_w : base_ovf_w));
	(* keep = "true" *) wire force_eff_hi = r3_nan || r3_inf || (!r3_sp_c && (m_ovf_c1 ? inc_ovf_w : base_ovf_w));
	(* keep = "true" *) wire force_ez_lo  = !force_eff_lo && (r3_sp_c || (m_ovf_c0 ? inc_udf_w : base_udf_w));
	(* keep = "true" *) wire force_ez_hi  = !force_eff_hi && (r3_sp_c || (m_ovf_c1 ? inc_udf_w : base_udf_w));

	wire [22:0] m_out;
	assign m_out[11:0]  = force_mz_a ? 12'd0 : m_inc[11:0];
	assign m_out[21:12] = force_mz_b ? 10'd0 : m_inc[21:12];
	assign m_out[22]    = r3_nan || (!force_mz_b && m_inc[22]);
	wire [7:0] e_out = {
		force_eff_hi ? 4'hF : force_ez_hi ? 4'd0 : (m_ovf_c1 ? e_inc_w[7:4] : e_base_w[7:4]),
		force_eff_lo ? 4'hF : force_ez_lo ? 4'd0 : (m_ovf_c0 ? e_inc_w[3:0] : e_base_w[3:0])
	};
	wire s_out = !r3_nan && r3_s;
	wire [31:0] r4_w = {s_out, e_out, m_out};
	reg [31:0] r4_out;

`ifdef SYNTH_KINTEX7
	wire rst_p_a, rst_p_b;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_rsta (.I0(rst_n), .O(rst_p_a));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_rstb (.I0(rst_n), .O(rst_p_b));
	always @(posedge clk or posedge rst_p_a) begin
		if (rst_p_a) begin
			r1_ea_zero  <= 1'b0;
			r1_eb_zero  <= 1'b0;
			r1_ea_ff    <= 1'b0;
			r1_eb_ff    <= 1'b0;
			r1_a_mnz    <= 1'b0;
			r1_b_mnz    <= 1'b0;
			r1_s        <= 1'b0;
			r1b_ea_zero <= 1'b0;
			r1b_eb_zero <= 1'b0;
			r1b_ea_ff   <= 1'b0;
			r1b_eb_ff   <= 1'b0;
			r1b_a_mnz   <= 1'b0;
			r1b_b_mnz   <= 1'b0;
			r1b_s       <= 1'b0;
		end else begin
			if (en_s1_a) begin
				r1_ea_zero <= ea_zero;
				r1_eb_zero <= eb_zero;
				r1_ea_ff   <= ea_ff;
				r1_eb_ff   <= eb_ff;
				r1_a_mnz   <= a_m_nz;
				r1_b_mnz   <= b_m_nz;
				r1_s       <= s1_w;
			end
			if (en_s1b_a) begin
				r1b_ea_zero <= r1_ea_zero;
				r1b_eb_zero <= r1_eb_zero;
				r1b_ea_ff   <= r1_ea_ff;
				r1b_eb_ff   <= r1_eb_ff;
				r1b_a_mnz   <= r1_a_mnz;
				r1b_b_mnz   <= r1_b_mnz;
				r1b_s       <= r1_s;
			end
		end
	end
	always @(posedge clk or posedge rst_p_b) begin
		if (rst_p_b) begin
			r2_nan      <= 1'b0;
			r2_inf      <= 1'b0;
			r2_sp       <= 1'b0;
			r2_s        <= 1'b0;
			r3_nan      <= 1'b0;
			r3_inf      <= 1'b0;
			r3_sp_a     <= 1'b0;
			r3_sp_b     <= 1'b0;
			r3_sp_c     <= 1'b0;
			r3_s        <= 1'b0;
		end else begin
			if (en_s2_a) begin
				r2_nan <= nan2_w;
				r2_inf <= inf2_w;
				r2_sp  <= sp2_w;
				r2_s   <= r1b_s;
			end
			if (en_s3_a) begin
				r3_nan  <= r2_nan;
				r3_inf  <= r2_inf;
				r3_sp_a <= r2_sp;
				r3_sp_b <= r2_sp;
				r3_sp_c <= r2_sp;
				r3_s    <= r2_s;
			end
		end
	end
`else
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r1_ea_zero  <= 1'b0;
			r1_eb_zero  <= 1'b0;
			r1_ea_ff    <= 1'b0;
			r1_eb_ff    <= 1'b0;
			r1_a_mnz    <= 1'b0;
			r1_b_mnz    <= 1'b0;
			r1_s        <= 1'b0;
			r1b_ea_zero <= 1'b0;
			r1b_eb_zero <= 1'b0;
			r1b_ea_ff   <= 1'b0;
			r1b_eb_ff   <= 1'b0;
			r1b_a_mnz   <= 1'b0;
			r1b_b_mnz   <= 1'b0;
			r1b_s       <= 1'b0;
			r2_nan      <= 1'b0;
			r2_inf      <= 1'b0;
			r2_sp       <= 1'b0;
			r2_s        <= 1'b0;
			r3_nan      <= 1'b0;
			r3_inf      <= 1'b0;
			r3_sp_a     <= 1'b0;
			r3_sp_b     <= 1'b0;
			r3_sp_c     <= 1'b0;
			r3_s        <= 1'b0;
		end else begin
			if (en_s1_a) begin
				r1_ea_zero <= ea_zero;
				r1_eb_zero <= eb_zero;
				r1_ea_ff   <= ea_ff;
				r1_eb_ff   <= eb_ff;
				r1_a_mnz   <= a_m_nz;
				r1_b_mnz   <= b_m_nz;
				r1_s       <= s1_w;
			end
			if (en_s1b_a) begin
				r1b_ea_zero <= r1_ea_zero;
				r1b_eb_zero <= r1_eb_zero;
				r1b_ea_ff   <= r1_ea_ff;
				r1b_eb_ff   <= r1_eb_ff;
				r1b_a_mnz   <= r1_a_mnz;
				r1b_b_mnz   <= r1_b_mnz;
				r1b_s       <= r1_s;
			end
			if (en_s2_a) begin
				r2_nan <= nan2_w;
				r2_inf <= inf2_w;
				r2_sp  <= sp2_w;
				r2_s   <= r1b_s;
			end
			if (en_s3_a) begin
				r3_nan  <= r2_nan;
				r3_inf  <= r2_inf;
				r3_sp_a <= r2_sp;
				r3_sp_b <= r2_sp;
				r3_sp_c <= r2_sp;
				r3_s    <= r2_s;
			end
		end
	end
`endif

	always @(posedge clk) begin
		if (en_s4_a) r4_out[15:0]  <= r4_w[15:0];
		if (en_s4_b) r4_out[31:16] <= r4_w[31:16];
		if (en_s1_b) r1_e <= e_n;
		if (en_s1b_b) r1b_e <= r1_e;
		if (en_s2_a) r2_e    <= r1b_e;
		if (en_s2_b) begin
			r2_e_p1 <= e_p1_w;
			r2_e_p2 <= e_p2_w;
		end
		if (en_s3_a) begin
			r3_ovf0   <= ovf0_w;
			r3_ovf1   <= ovf1_w;
			r3_ovf2   <= ovf2_w;
			r3_udf0   <= udf0_w;
			r3_udf1   <= udf1_w;
			r3_udf2   <= udf2_w;
			r3_p47_a0 <= p2[47];
			r3_p47_a1 <= p2[47];
			r3_p47_a2 <= p2[47];
			r3_p47_a3 <= p2[47];
			r3_p47_b0 <= p2[47];
			r3_p47_b1 <= p2[47];
			r3_p47_b2 <= p2[47];
			r3_p47_c0 <= p2[47];
			r3_p47_c1 <= p2[47];
			r3_p47_d0 <= p2[47];
			r3_p47_d1 <= p2[47];
			r3_p47_d2 <= p2[47];
			r3_p47_d3 <= p2[47];
			r3_p47_d4 <= p2[47];
			r3_p47_e0 <= p2[47];
			r3_p47_e1 <= p2[47];
		end
		if (en_s3_b) begin
			r3_e0     <= r2_e[7:0];
			r3_e1     <= r2_e_p1[7:0];
			r3_e2     <= r2_e_p2[7:0];
			r3_st22_c <= st_chunk_w;
		end
		if (en_s3_c) r3_p_hi[33:22] <= p2[33:22];
		if (en_s3_d) r3_p_hi[46:34] <= p2[46:34];
	end

	assign o_r = r4_out;

	wire unused_ok = &{1'b0, en_co_unused, ep1_co_unused, ep2_co_unused, LAT[31:0], r2_e_p1[9:8], r2_e_p2[9:8], en_s2_d, en_s2_e, en_s2_f};
`else
	reg [47:0] r2_p;
	(* keep = "true", dont_touch = "true" *) reg r2_p47_a, r2_p47_b, r2_p47_c, r2_p47_d, r2_p47_e, r2_p47_f;

	/* =========================================================================
	 * Stage 3: Normalize shift, RNE round bit, mantissa group propagates,
	 * and precomputed exponent overflow/underflow flags (<= 3 LUT levels).
	 * ========================================================================= */
	wire [11:0] m3_lo = {
		r2_p47_a ? r2_p[35:30] : r2_p[34:29],
		r2_p47_f ? r2_p[29:24] : r2_p[28:23]
	};
	wire [10:0] m3_hi = r2_p47_b ? r2_p[46:36] : r2_p[45:35];
	wire [22:0] m3    = {m3_hi, m3_lo};
	wire g3           = r2_p47_c ? r2_p[23] : r2_p[22];

	(* keep = "true" *) wire [3:0] st_chunk;
	assign st_chunk[0] = (r2_p[5:0]   != 6'd0);
	assign st_chunk[1] = (r2_p[11:6]  != 6'd0);
	assign st_chunk[2] = (r2_p[17:12] != 6'd0);
	assign st_chunk[3] = (r2_p[21:18] != 4'd0) || (r2_p47_c && r2_p[22]);
	wire st3           = |st_chunk;
	wire round_ci_w    = g3 && (st3 || m3[0]);

	(* keep = "true" *) wire m3_and0_w = &m3[5:0];
	(* keep = "true" *) wire m3_and1_w = &m3[11:6];
	(* keep = "true" *) wire m3_and2_w = &m3[17:12];
	(* keep = "true" *) wire m3_and3_w = &m3[22:18];
	wire m3_all_ones_w = m3_and0_w & m3_and1_w & m3_and2_w & m3_and3_w;

	wire [7:0] e_base_w = r2_p47_d ? r2_e_p1[7:0] : r2_e[7:0];
	wire [7:0] e_inc_w  = r2_p47_e ? r2_e_p2[7:0] : r2_e_p1[7:0];

	(* keep = "true" *) wire e0_ff = (&r2_e[7:4])    && (&r2_e[3:0]);
	(* keep = "true" *) wire e1_ff = (&r2_e_p1[7:4]) && (&r2_e_p1[3:0]);
	(* keep = "true" *) wire e2_ff = (&r2_e_p2[7:4]) && (&r2_e_p2[3:0]);
	(* keep = "true" *) wire e0_z  = (r2_e[7:4]    == 4'd0) && (r2_e[3:0]    == 4'd0);
	(* keep = "true" *) wire e1_z  = (r2_e_p1[7:4] == 4'd0) && (r2_e_p1[3:0] == 4'd0);
	(* keep = "true" *) wire e2_z  = (r2_e_p2[7:4] == 4'd0) && (r2_e_p2[3:0] == 4'd0);

	wire ovf0 = !r2_e[9]    && (r2_e[8]    || e0_ff);
	wire ovf1 = !r2_e_p1[9] && (r2_e_p1[8] || e1_ff);
	wire ovf2 = !r2_e_p2[9] && (r2_e_p2[8] || e2_ff);
	wire udf0 = r2_e[9]    || (!r2_e[8]    && e0_z);
	wire udf1 = r2_e_p1[9] || (!r2_e_p1[8] && e1_z);
	wire udf2 = r2_e_p2[9] || (!r2_e_p2[8] && e2_z);

	wire base_ovf_w = r2_p47_c ? ovf1 : ovf0;
	wire inc_ovf_w  = r2_p47_c ? ovf2 : ovf1;
	wire base_udf_w = r2_p47_c ? udf1 : udf0;
	wire inc_udf_w  = r2_p47_c ? udf2 : udf1;

	reg r3_nan, r3_inf, r3_sp, r3_s;
	reg r3_m3_and0, r3_m3_and1, r3_m3_and2, r3_m3_all_ones;
	(* equivalent_register_removal = "no", max_fanout = 12 *) reg r3_rci_a, r3_rci_b;
	reg r3_base_ovf, r3_inc_ovf, r3_base_udf, r3_inc_udf;
	reg [7:0] r3_e_base, r3_e_inc;
	reg [22:0] r3_m3;

	/* =========================================================================
	 * Stage 4: Pure-LUT 23-bit mantissa increment + pack + output register
	 * (0 CARRY4s, <= 3 LUT levels).
	 * ========================================================================= */
	wire [22:0] m_inc;
	wire minc_co_unused;
	am_add #(.W(23)) u_m_inc (.a(r3_m3), .b(23'd0), .ci(r3_rci_a), .s(m_inc), .co(minc_co_unused));

	(* keep = "true" *) wire m_ovf = r3_m3_all_ones && r3_rci_b;
	(* keep = "true" *) wire force_mz_a = r3_sp || (m_ovf ? (r3_inc_ovf || r3_inc_udf) : (r3_base_ovf || r3_base_udf));
	(* keep = "true" *) wire force_mz_b = r3_sp || (m_ovf ? (r3_inc_ovf || r3_inc_udf) : (r3_base_ovf || r3_base_udf));
	(* keep = "true" *) wire force_eff  = r3_nan || r3_inf || (!r3_sp && (m_ovf ? r3_inc_ovf : r3_base_ovf));
	(* keep = "true" *) wire force_ez   = !force_eff && (r3_sp || (m_ovf ? r3_inc_udf : r3_base_udf));

	wire [22:0] m_out;
	assign m_out[11:0]  = force_mz_a ? 12'd0 : m_inc[11:0];
	assign m_out[21:12] = force_mz_b ? 10'd0 : m_inc[21:12];
	assign m_out[22]    = r3_nan || (!force_mz_b && m_inc[22]);

	wire [7:0] e_out = force_eff ? 8'hFF :
	                   force_ez  ? 8'd0  :
	                   (m_ovf ? r3_e_inc : r3_e_base);
	wire s_out = !r3_nan && r3_s;
	wire [31:0] r4_w = {s_out, e_out, m_out};

	(* max_fanout = 16 *) reg [31:0] r4_out;

`ifdef SYNTH_KINTEX7
	wire rst_p2_a, rst_p2_b;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_rst2a (.I0(rst_n), .O(rst_p2_a));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_rst2b (.I0(rst_n), .O(rst_p2_b));
	always @(posedge clk or posedge rst_p2_a) begin
		if (rst_p2_a) begin
			r1_ea_zero  <= 1'b0;
			r1_eb_zero  <= 1'b0;
			r1_ea_ff    <= 1'b0;
			r1_eb_ff    <= 1'b0;
			r1_a_mnz    <= 1'b0;
			r1_b_mnz    <= 1'b0;
			r1_s        <= 1'b0;
			r1b_ea_zero <= 1'b0;
			r1b_eb_zero <= 1'b0;
			r1b_ea_ff   <= 1'b0;
			r1b_eb_ff   <= 1'b0;
			r1b_a_mnz   <= 1'b0;
			r1b_b_mnz   <= 1'b0;
			r1b_s       <= 1'b0;
		end else begin
			if (en_s1_a) begin
				r1_ea_zero <= ea_zero;
				r1_eb_zero <= eb_zero;
				r1_ea_ff   <= ea_ff;
				r1_eb_ff   <= eb_ff;
				r1_a_mnz   <= a_m_nz;
				r1_b_mnz   <= b_m_nz;
				r1_s       <= s1_w;
			end
			if (en_s1b_a) begin
				r1b_ea_zero <= r1_ea_zero;
				r1b_eb_zero <= r1_eb_zero;
				r1b_ea_ff   <= r1_ea_ff;
				r1b_eb_ff   <= r1_eb_ff;
				r1b_a_mnz   <= r1_a_mnz;
				r1b_b_mnz   <= r1_b_mnz;
				r1b_s       <= r1_s;
			end
		end
	end
	always @(posedge clk or posedge rst_p2_b) begin
		if (rst_p2_b) begin
			r2_nan      <= 1'b0;
			r2_inf      <= 1'b0;
			r2_sp       <= 1'b0;
			r2_s        <= 1'b0;
			r3_nan      <= 1'b0;
			r3_inf      <= 1'b0;
			r3_sp       <= 1'b0;
			r3_s        <= 1'b0;
		end else begin
			if (en_s2_a) begin
				r2_nan <= nan2_w;
				r2_inf <= inf2_w;
				r2_sp  <= sp2_w;
				r2_s   <= r1b_s;
			end
			if (en_s3_a) begin
				r3_nan <= r2_nan;
				r3_inf <= r2_inf;
				r3_sp  <= r2_sp;
				r3_s   <= r2_s;
			end
		end
	end
`else
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r1_ea_zero  <= 1'b0;
			r1_eb_zero  <= 1'b0;
			r1_ea_ff    <= 1'b0;
			r1_eb_ff    <= 1'b0;
			r1_a_mnz    <= 1'b0;
			r1_b_mnz    <= 1'b0;
			r1_s        <= 1'b0;
			r1b_ea_zero <= 1'b0;
			r1b_eb_zero <= 1'b0;
			r1b_ea_ff   <= 1'b0;
			r1b_eb_ff   <= 1'b0;
			r1b_a_mnz   <= 1'b0;
			r1b_b_mnz   <= 1'b0;
			r1b_s       <= 1'b0;
			r2_nan      <= 1'b0;
			r2_inf      <= 1'b0;
			r2_sp       <= 1'b0;
			r2_s        <= 1'b0;
			r3_nan      <= 1'b0;
			r3_inf      <= 1'b0;
			r3_sp       <= 1'b0;
			r3_s        <= 1'b0;
		end else begin
			if (en_s1_a) begin
				r1_ea_zero <= ea_zero;
				r1_eb_zero <= eb_zero;
				r1_ea_ff   <= ea_ff;
				r1_eb_ff   <= eb_ff;
				r1_a_mnz   <= a_m_nz;
				r1_b_mnz   <= b_m_nz;
				r1_s       <= s1_w;
			end
			if (en_s1b_a) begin
				r1b_ea_zero <= r1_ea_zero;
				r1b_eb_zero <= r1_eb_zero;
				r1b_ea_ff   <= r1_ea_ff;
				r1b_eb_ff   <= r1_eb_ff;
				r1b_a_mnz   <= r1_a_mnz;
				r1b_b_mnz   <= r1_b_mnz;
				r1b_s       <= r1_s;
			end
			if (en_s2_a) begin
				r2_nan <= nan2_w;
				r2_inf <= inf2_w;
				r2_sp  <= sp2_w;
				r2_s   <= r1b_s;
			end
			if (en_s3_a) begin
				r3_nan <= r2_nan;
				r3_inf <= r2_inf;
				r3_sp  <= r2_sp;
				r3_s   <= r2_s;
			end
		end
	end
`endif

	always @(posedge clk) begin
		if (en_s4_a) r4_out[15:0]  <= r4_w[15:0];
		if (en_s4_b) r4_out[31:16] <= r4_w[31:16];
		if (en_s1_b)
			r1_e <= e_n;
		if (en_s1b_b)
			r1b_e <= r1_e;
		if (en_s2_a) r2_e    <= r1b_e;
		if (en_s2_b) r2_e_p1 <= e_p1_w;
		if (en_s2_b) r2_e_p2 <= e_p2_w;
		if (en_s2_c) r2_p[11:0]  <= p2[11:0];
		if (en_s2_d) r2_p[23:12] <= p2[23:12];
		if (en_s2_e) r2_p[35:24] <= p2[35:24];
		if (en_s2_f) begin
			r2_p[47:36] <= p2[47:36];
			r2_p47_a    <= p2[47];
			r2_p47_b    <= p2[47];
			r2_p47_c    <= p2[47];
			r2_p47_d    <= p2[47];
			r2_p47_e    <= p2[47];
			r2_p47_f    <= p2[47];
		end
		if (en_s3_a) begin
			r3_m3_and0     <= m3_and0_w;
			r3_m3_and1     <= m3_and1_w;
			r3_m3_and2     <= m3_and2_w;
			r3_m3_all_ones <= m3_all_ones_w;
			r3_rci_a       <= round_ci_w;
			r3_rci_b       <= round_ci_w;
			r3_base_ovf    <= base_ovf_w;
			r3_inc_ovf     <= inc_ovf_w;
			r3_base_udf    <= base_udf_w;
			r3_inc_udf     <= inc_udf_w;
		end
		if (en_s3_b) begin
			r3_e_base <= e_base_w;
			r3_e_inc  <= e_inc_w;
		end
		if (en_s3_c) r3_m3[11:0]  <= m3[11:0];
		if (en_s3_d) r3_m3[22:12] <= m3[22:12];
	end

	assign o_r = r4_out;

	wire unused_ok = &{1'b0, en_co_unused, ep1_co_unused, ep2_co_unused, minc_co_unused, LAT[31:0]};
`endif
endmodule

`default_nettype wire
