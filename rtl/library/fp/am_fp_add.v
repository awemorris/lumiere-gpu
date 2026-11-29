/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_fp_add: fp32 adder / subtractor with configurable latency (LAT = 0 or 4).
 * IEEE single, round to nearest even, denormals flushed to zero on input
 * and output, NaN results the canonical 0x7FC00000.
 * i_sub negates b.
 * See spec/library/fp/am_fp_add.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_fp_add #(
	parameter LAT = 4
) (
	input wire clk,
	input wire rst_n,
	input wire i_valid,
	input wire [31:0] i_a,
	input wire [31:0] i_b,
	input wire i_sub,
	output wire o_valid,
	output wire [31:0] o_r
);
	/* Stage 1: unpack, specials, order by magnitude. */
	wire [31:0] b_in = {i_b[31] ^ i_sub, i_b[30:0]};
	wire [7:0] ea = i_a[30:23];
	wire [7:0] eb = b_in[30:23];
	wire [23:0] ma = ea == 8'd0 ? 24'd0 : {1'b1, i_a[22:0]};
	wire [23:0] mb = eb == 8'd0 ? 24'd0 : {1'b1, b_in[22:0]};
	wire nan_a = ea == 8'hFF && i_a[22:0] != 23'd0;
	wire nan_b = eb == 8'hFF && b_in[22:0] != 23'd0;
	wire inf_a = ea == 8'hFF && i_a[22:0] == 23'd0;
	wire inf_b = eb == 8'hFF && b_in[22:0] == 23'd0;
	/* Parallel exponent differences and mantissa magnitude compare */
	wire [7:0] dab_ab, dab_ba;
	wire eb_gt_ea, ea_gt_eb;
	am_sub #(.W(8)) u_eab (.a(ea), .b(eb), .bi(1'b0), .d(dab_ab), .bo(eb_gt_ea));
	am_sub #(.W(8)) u_eba (.a(eb), .b(ea), .bi(1'b0), .d(dab_ba), .bo(ea_gt_eb));

	wire [7:0] mg_g, mg_e;
	wire [31:0] mag_a = {1'b0, ea, i_a[22:0]};
	wire [31:0] mag_b = {1'b0, eb, b_in[22:0]};
	genvar gmg;
	generate
		for (gmg = 0; gmg < 8; gmg = gmg + 1) begin : g_mge
			wire [3:0] ma4 = mag_a[4*gmg +: 4];
			wire [3:0] mb4 = mag_b[4*gmg +: 4];
			assign mg_g[gmg] = (ma4 > mb4);
			assign mg_e[gmg] = (ma4 == mb4);
		end
	endgenerate
	/* Balanced 2-bit pair prefix tree for 31-bit compare (<= 8 cmos3 -> Stage 1 <= 12 cmos3) */
	wire [3:0] mg_g2, mg_e2;
	assign mg_g2[0] = mg_g[1] || (mg_e[1] && (mg_g[0] || mg_e[0]));
	assign mg_e2[0] = mg_e[1] && mg_e[0];
	assign mg_g2[1] = mg_g[3] || (mg_e[3] && mg_g[2]);
	assign mg_e2[1] = mg_e[3] && mg_e[2];
	assign mg_g2[2] = mg_g[5] || (mg_e[5] && mg_g[4]);
	assign mg_e2[2] = mg_e[5] && mg_e[4];
	assign mg_g2[3] = mg_g[7] || (mg_e[7] && mg_g[6]);
	assign mg_e2[3] = mg_e[7] && mg_e[6];
	wire m_ge_lo = mg_g2[1] || (mg_e2[1] && mg_g2[0]);
	wire m_ge_hi = mg_g2[3] || (mg_e2[3] && mg_g2[2]);
	wire m_e_hi  = mg_e2[3] && mg_e2[2];
	wire a_big   = m_ge_hi || (m_e_hi && m_ge_lo);
	wire [7:0] dab = eb_gt_ea ? dab_ba : dab_ab;
	wire unused_ea_gt_eb = ea_gt_eb ^ mg_e2[0];

	wire a_zero = (ea == 8'd0);
	wire b_zero = (eb == 8'd0);
	wire v1_w = rst_n && i_valid;
	wire sp1_w = nan_a || nan_b || (inf_a && inf_b && i_a[31] != b_in[31]) || inf_a || inf_b || (a_zero && b_zero);
	wire [31:0] spv1_w = (nan_a || nan_b || (inf_a && inf_b && i_a[31] != b_in[31])) ? 32'h7FC00000 :
		inf_a ? {i_a[31], 8'hFF, 23'd0} :
		inf_b ? {b_in[31], 8'hFF, 23'd0} :
		(a_zero && b_zero) ? {i_a[31] && b_in[31], 31'd0} : 32'd0;
	wire sx1_w = a_big ? i_a[31] : b_in[31];
	wire sub1_w = i_a[31] != b_in[31];
	wire [7:0] ex1_w = a_big ? ea : eb;
	wire [23:0] mx1_w = a_big ? ma : mb;
	wire [23:0] my1_w = a_big ? mb : ma;
	wire [7:0] d1_w = a_big ? (b_zero ? 8'd255 : dab) : (a_zero ? 8'd255 : dab);

	wire v1;
	wire sp1, sx1, sub1;
	wire [31:0] spv1;
	wire [7:0] ex1, d1;
	wire [7:0] d1_sh, d1_stk;
	wire [23:0] mx1, my1;

	wire [26:0] shi = {my1, 3'b000};
	wire [26:0] shr, shr_b;	/* (d1 < 27 where it is used) */
	am_shift #(.W(27), .SW(5), .DIR(1)) u_shr   (.a(shi), .amt(d1[4:0]),     .left(1'b0), .arith(1'b0), .y(shr));
	am_shift #(.W(27), .SW(5), .DIR(1)) u_shr_b (.a(shi), .amt(d1_sh[4:0]),  .left(1'b0), .arith(1'b0), .y(shr_b));
	wire d1_ge27_sh_hi = (LAT >= 5) ? (d1_sh >= 8'd27) : (d1 >= 8'd27);
	wire d1_ge27_sh_lo = (LAT >= 5) ? (d1    >= 8'd27) : (d1 >= 8'd27);
	wire d1_ge27_stk   = (LAT >= 5) ? (d1_stk >= 8'd27) : (d1 >= 8'd27);
	wire [4:0] d1_stk_amt = (LAT >= 5) ? d1_stk[4:0] : d1[4:0];
	wire [26:0] stk_mask;
	genvar gsk;
	generate
		for (gsk = 0; gsk < 27; gsk = gsk + 1) begin : g_stkm
			if (gsk == 0) begin : g_sz
				assign stk_mask[0] = |d1_stk_amt;
			end else begin : g_snz
				assign stk_mask[gsk] = (d1_stk_amt > gsk[4:0]);
			end
		end
	endgenerate
	wire stk_lo = |(shi & stk_mask);
	wire stk = d1_ge27_stk ? (my1 != 24'd0) : stk_lo;
	wire [26:0] sh = {
		d1_ge27_sh_hi ? 13'd0 : shr_b[26:14],
		d1_ge27_sh_lo ? 14'd0 : shr[13:0]
	};
	wire unused_shr_split = (^shr_b[13:0]) ^ (^shr[26:14]);

	wire v2_w = rst_n && v1;
	wire sp2_w = sp1;
	wire [31:0] spv2_w = spv1;
	wire sx2_w = sx1;
	wire sub2_w = sub1;
	wire [7:0] ex2_w = ex1;
	wire [26:0] px2_w = {mx1, 3'b000};
	wire [26:0] py2_w = {sh[26:1], sh[0] | stk};

	wire v2;
	wire sp2, sx2, sub2;
	wire [31:0] spv2;
	wire [7:0] ex2;
	wire [26:0] px2, py2;

	/* Stage 3: add or subtract, parallel LZA + zero detect, normalise shift & exponent. */
	wire [27:0] sum;
	wire sum_co_unused;
	am_addsub #(.W(28)) u_sum (.a({1'b0, px2}), .b({1'b0, py2}), .sub(sub2), .s(sum), .co(sum_co_unused));

	/* Parallel LZA for subtraction (px2 >= py2 guaranteed by Stage 1): error in {0, +1} bit left */
	wire [26:0] lza_g = px2 & ~py2;
	wire [26:0] lza_z = ~px2 & py2;
	wire [26:0] lza_p = ~(px2 ^ py2);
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

	/* 7x4 hierarchical nibble LOD on {lza_f, 1'b0}: computes lza_1h, lz_est, lz_est_p1 in ~8 cmos3. */
	wire [27:0] lza_v28 = {lza_f, 1'b0};
	wire [6:0]  lza_nib_nz, lza_nib_b1, lza_nib_b0;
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
	wire [27:0] lza_1h_28;
	generate
		for (gi_lzn = 0; gi_lzn < 7; gi_lzn = gi_lzn + 1) begin : g_lza_1h
			assign lza_1h_28[gi_lzn*4 +: 4] = {4{lza_nw[gi_lzn]}} & lza_nib_1h[gi_lzn*4 +: 4];
		end
	endgenerate
	wire [26:0] lza_1h = lza_1h_28[27:1];

	/* lz_est[4:2] = 6 - k (when lza_any), else 6 (27 = 5'd27); direct 3/4-input priority b1/b0 cuts 2 cmos3 */
	wire lza_hi_b1 = lza_nib_nz[6] ? lza_nib_b1[6] : lza_nib_nz[5] ? lza_nib_b1[5] : lza_nib_b1[4];
	wire lza_hi_b0 = lza_nib_nz[6] ? lza_nib_b0[6] : lza_nib_nz[5] ? lza_nib_b0[5] : lza_nib_b0[4];
	wire lza_lo_nz = |lza_nib_nz[3:0];
	wire lza_lo_b1 = lza_nib_nz[3] ? lza_nib_b1[3] : lza_nib_nz[2] ? lza_nib_b1[2] : lza_nib_nz[1] ? lza_nib_b1[1] : (lza_nib_nz[0] ? lza_nib_b1[0] : 1'b1);
	wire lza_lo_b0 = lza_nib_nz[3] ? lza_nib_b0[3] : lza_nib_nz[2] ? lza_nib_b0[2] : lza_nib_nz[1] ? lza_nib_b0[1] : (lza_nib_nz[0] ? lza_nib_b0[0] : 1'b1);
	wire [4:0] lz_est = {
		lza_nw[2] | lza_nw[1] | lza_nw[0] | ~lza_any,
		lza_nw[4] | lza_nw[3] | lza_nw[0] | ~lza_any,
		lza_nw[5] | lza_nw[3] | lza_nw[1],
		lza_hi_nz ? lza_hi_b1 : lza_lo_b1,
		lza_hi_nz ? lza_hi_b0 : lza_lo_b0
	};
	wire unused_lza_lonz = lza_lo_nz;
	wire [27:0] sum_v28 = {sum[26:0], 1'b0};
	wire [6:0]  lza_nib_hit_w;
	generate
		for (gi_lzn = 0; gi_lzn < 7; gi_lzn = gi_lzn + 1) begin : g_lza_nhit
			assign lza_nib_hit_w[gi_lzn] = |(lza_nib_1h[gi_lzn*4 +: 4] & sum_v28[gi_lzn*4 +: 4]);
		end
	endgenerate
	wire [3:0] nl_hit_g_w = (LAT < 5) ? {
		|(lza_1h[26:21] & sum[26:21]),
		|(lza_1h[20:14] & sum[20:14]),
		|(lza_1h[13:7]  & sum[13:7]),
		|(lza_1h[6:0]   & sum[6:0])
	} : 4'd0;
	wire [4:0] lz_in = sub2 ? lz_est : 5'd0;
	wire [26:0] nl_est;
	wire [26:0] nl;
	wire [4:0] lz;
	wire [26:0] n_comb;
	generate
		if (LAT < 5) begin : g_nl_early
			wire [26:0] lza_1h_m0 = lza_1h; /* bit b -> lz_est_p1 = (b==0 ? 27 : 27 - b) */
			wire [4:0] lz_est_p1_e = {
				lza_1h_m0[11] | lza_1h_m0[10] | lza_1h_m0[9]  | lza_1h_m0[8]  |
				lza_1h_m0[7]  | lza_1h_m0[6]  | lza_1h_m0[5]  | lza_1h_m0[4]  |
				lza_1h_m0[3]  | lza_1h_m0[2]  | lza_1h_m0[1]  | lza_1h_m0[0]  | ~lza_any,

				lza_1h_m0[19] | lza_1h_m0[18] | lza_1h_m0[17] | lza_1h_m0[16] |
				lza_1h_m0[15] | lza_1h_m0[14] | lza_1h_m0[13] | lza_1h_m0[12] |
				lza_1h_m0[3]  | lza_1h_m0[2]  | lza_1h_m0[1]  | lza_1h_m0[0]  | ~lza_any,

				lza_1h_m0[23] | lza_1h_m0[22] | lza_1h_m0[21] | lza_1h_m0[20] |
				lza_1h_m0[15] | lza_1h_m0[14] | lza_1h_m0[13] | lza_1h_m0[12] |
				lza_1h_m0[7]  | lza_1h_m0[6]  | lza_1h_m0[5]  | lza_1h_m0[4],

				lza_1h_m0[25] | lza_1h_m0[24] | lza_1h_m0[21] | lza_1h_m0[20] |
				lza_1h_m0[17] | lza_1h_m0[16] | lza_1h_m0[13] | lza_1h_m0[12] |
				lza_1h_m0[9]  | lza_1h_m0[8]  | lza_1h_m0[5]  | lza_1h_m0[4]  |
				lza_1h_m0[1]  | lza_1h_m0[0]  | ~lza_any,

				lza_1h_m0[26] | lza_1h_m0[24] | lza_1h_m0[22] | lza_1h_m0[20] |
				lza_1h_m0[18] | lza_1h_m0[16] | lza_1h_m0[14] | lza_1h_m0[12] |
				lza_1h_m0[10] | lza_1h_m0[8]  | lza_1h_m0[6]  | lza_1h_m0[4]  |
				lza_1h_m0[2]  | lza_1h_m0[0]  | ~lza_any
			};
			am_shift #(.W(27), .SW(5), .DIR(2)) u_nl (.a(sum[26:0]), .amt(lz_in), .left(1'b1), .arith(1'b0), .y(nl_est));
			assign nl = (sub2 && !nl_est[26]) ? {nl_est[25:0], 1'b0} : nl_est;
			assign lz = (!sub2 || sum[27]) ? 5'd0 : (nl_est[26] ? lz_est : lz_est_p1_e);
			assign n_comb = sum[27] ? {sum[27:2], sum[1] | sum[0]} : nl;
		end else begin : g_nl_unused
			assign nl_est = 27'd0;
			assign nl = 27'd0;
			assign lz = 5'd0;
			assign n_comb = 27'd0;
		end
	endgenerate
	wire sz_comb = sub2 && (px2 == py2);

	wire v3_w = rst_n && v2;
	wire sp3_w = sp2;
	wire [31:0] spv3_w = spv2;
	wire sx3_w = sx2;
	wire [26:0] n3_w = n_comb;
	wire [7:0] ex3_w = ex2;
	wire sum27_3_w = sum[27];
	wire [4:0] lz3_w = lz;
	wire sz3_w = sz_comb;

	wire v3;
	wire sp3, sx3, sz3, sum27_3;
	wire [31:0] spv3;
	wire [26:0] n3;
	wire [7:0] ex3;
	wire [4:0] lz3;

	/* Stage 4: round to nearest even, pack. */
	wire inc = n3[2] && (n3[1] || n3[0] || n3[3]);
	wire m0_ovf = (&n3[26:3]) && inc;
	wire [24:0] m0;
	wire m_co_unused;
	am_add #(.W(25)) u_m0 (.a({1'b0, n3[26:3]}), .b(25'd0), .ci(inc), .s(m0), .co(m_co_unused));
	wire [24:0] m = m0[24] ? {1'b0, m0[24:1]} : m0;
	wire [9:0] e0_4;
	wire e0_co_unused;
	am_addsub #(.W(10)) u_e0 (.a({2'b00, ex3}), .b(sum27_3 ? 10'd1 : {5'd0, lz3}), .sub(!sum27_3),
		.s(e0_4), .co(e0_co_unused));
	wire [9:0] e;
	wire e_co_unused;
	am_add #(.W(10)) u_e (.a(e0_4), .b(10'd0), .ci(m0_ovf), .s(e), .co(e_co_unused));
	wire unused_m = &{1'b0, m[24:23], e0_co_unused, e_co_unused, m_co_unused, sum_co_unused};

	wire o_valid_comb = rst_n && v3;
	wire [31:0] o_r_comb = sp3 ? spv3 :
		sz3 ? 32'd0 :
		(!e[9] && e >= 10'd255) ? {sx3, 8'hFF, 23'd0} :
		(e[9] || e == 10'd0) ? {sx3, 31'd0} :
		{sx3, e[7:0], m[22:0]};

	generate
		if (LAT == 0) begin : g_lat0
			assign v1 = i_valid;
			assign sp1 = sp1_w;
			assign spv1 = spv1_w;
			assign sx1 = sx1_w;
			assign sub1 = sub1_w;
			assign ex1 = ex1_w;
			assign mx1 = mx1_w;
			assign my1 = my1_w;
			assign d1 = d1_w;
			assign d1_sh = d1;
			assign d1_stk = d1;

			assign v2 = v1;
			assign sp2 = sp2_w;
			assign spv2 = spv2_w;
			assign sx2 = sx2_w;
			assign sub2 = sub2_w;
			assign ex2 = ex2_w;
			assign px2 = px2_w;
			assign py2 = py2_w;

			assign v3 = v2;
			assign sp3 = sp3_w;
			assign spv3 = spv3_w;
			assign sx3 = sx3_w;
			assign n3 = n3_w;
			assign ex3 = ex3_w;
			assign sum27_3 = sum27_3_w;
			assign lz3 = lz3_w;
			assign sz3 = sz3_w;

			assign o_valid = o_valid_comb;
			assign o_r = o_r_comb;

			wire unused_clk = &{1'b0, clk, v1_w, v2_w, v3_w};
		end else if (LAT == 4) begin : g_lat4
			reg r_v1;
			reg r_sp1, r_sx1, r_sub1;
			reg [31:0] r_spv1;
			reg [7:0] r_ex1, r_d1;
			reg [23:0] r_mx1, r_my1;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					r_v1 <= 1'b0;
				else
					r_v1 <= i_valid;
			end

			always @(posedge clk) begin
				r_sp1 <= sp1_w;
				r_spv1 <= spv1_w;
				r_sx1 <= sx1_w;
				r_sub1 <= sub1_w;
				r_ex1 <= ex1_w;
				r_mx1 <= mx1_w;
				r_my1 <= my1_w;
				r_d1 <= d1_w;
			end

			assign v1 = r_v1;
			assign sp1 = r_sp1;
			assign spv1 = r_spv1;
			assign sx1 = r_sx1;
			assign sub1 = r_sub1;
			assign ex1 = r_ex1;
			assign mx1 = r_mx1;
			assign my1 = r_my1;
			assign d1 = r_d1;
			assign d1_sh = d1;
			assign d1_stk = d1;

			reg r_v2;
			reg r_sp2, r_sx2, r_sub2;
			reg [31:0] r_spv2;
			reg [7:0] r_ex2;
			reg [26:0] r_px2, r_py2;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					r_v2 <= 1'b0;
				else
					r_v2 <= v1;
			end

			always @(posedge clk) begin
				r_sp2 <= sp2_w;
				r_spv2 <= spv2_w;
				r_sx2 <= sx2_w;
				r_sub2 <= sub2_w;
				r_ex2 <= ex2_w;
				r_px2 <= px2_w;
				r_py2 <= py2_w;
			end

			assign v2 = r_v2;
			assign sp2 = r_sp2;
			assign spv2 = r_spv2;
			assign sx2 = r_sx2;
			assign sub2 = r_sub2;
			assign ex2 = r_ex2;
			assign px2 = r_px2;
			assign py2 = r_py2;

			reg r_v3;
			reg r_sp3, r_sx3, r_sz3, r_sum27_3;
			reg [31:0] r_spv3;
			reg [26:0] r_n3;
			reg [7:0] r_ex3;
			reg [4:0] r_lz3;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					r_v3 <= 1'b0;
				else
					r_v3 <= v2;
			end

			always @(posedge clk) begin
				r_sp3     <= sp3_w;
				r_spv3    <= spv3_w;
				r_sx3     <= sx3_w;
				r_n3      <= n3_w;
				r_ex3     <= ex3_w;
				r_sum27_3 <= sum27_3_w;
				r_lz3     <= lz3_w;
				r_sz3     <= sz3_w;
			end

			assign v3      = r_v3;
			assign sp3     = r_sp3;
			assign spv3    = r_spv3;
			assign sx3     = r_sx3;
			assign n3      = r_n3;
			assign ex3     = r_ex3;
			assign sum27_3 = r_sum27_3;
			assign lz3     = r_lz3;
			assign sz3     = r_sz3;

			reg r_ovalid;
			(* extract_reset = "no" *) reg [31:0] r_or;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					r_ovalid <= 1'b0;
				else
					r_ovalid <= v3;
			end

			always @(posedge clk) begin
				r_or     <= o_r_comb;
			end

			assign o_valid = r_ovalid;
			assign o_r     = r_or;

			wire unused_lat4 = &{1'b0, v1_w, v2_w, v3_w, o_valid_comb};
		end else begin : g_lat5
			reg r_v1;
			reg r_sp1, r_sx1, r_sub1;
			reg [31:0] r_spv1;
			reg [7:0] r_ex1, r_d1;
			(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] r_d1_sh, r_d1_stk;
			reg [23:0] r_mx1, r_my1;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					r_v1 <= 1'b0;
				else
					r_v1 <= i_valid;
			end

			always @(posedge clk) begin
				r_sp1    <= sp1_w;
				r_spv1   <= spv1_w;
				r_sx1    <= sx1_w;
				r_sub1   <= sub1_w;
				r_ex1    <= ex1_w;
				r_mx1    <= mx1_w;
				r_my1    <= my1_w;
				r_d1     <= d1_w;
				r_d1_sh  <= d1_w;
				r_d1_stk <= d1_w;
			end

			assign v1 = r_v1;
			assign sp1 = r_sp1;
			assign spv1 = r_spv1;
			assign sx1 = r_sx1;
			assign sub1 = r_sub1;
			assign ex1 = r_ex1;
			assign mx1 = r_mx1;
			assign my1 = r_my1;
			assign d1 = r_d1;
			assign d1_sh = d1;
			assign d1_stk = d1;
			assign d1_sh = r_d1_sh;
			assign d1_stk = r_d1_stk;

			reg r_v2;
			reg r_sp2, r_sx2, r_sub2;
			reg [31:0] r_spv2;
			reg [7:0] r_ex2;
			reg [26:0] r_px2, r_py2;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					r_v2 <= 1'b0;
				else
					r_v2 <= v1;
			end

			always @(posedge clk) begin
				r_sp2  <= sp2_w;
				r_spv2 <= spv2_w;
				r_sx2  <= sx2_w;
				r_sub2 <= sub2_w;
				r_ex2  <= ex2_w;
				r_px2  <= px2_w;
				r_py2  <= py2_w;
			end

			assign v2 = r_v2;
			assign sp2 = r_sp2;
			assign spv2 = r_spv2;
			assign sx2 = r_sx2;
			assign sub2 = r_sub2;
			assign ex2 = r_ex2;
			assign px2 = r_px2;
			assign py2 = r_py2;

			/* Stage 3: Add/Sub & LZA hit mask (split OR tree + replicated sum[27] keeps <= 12 cmos3 & FO <= 16) */
			reg r_v3;
			(* keep = "true", equivalent_register_removal = "no" *) reg r_sp3, r_sx3, r_sz3, r_sub3, r_sub3_b, r_sub3_nl, r_sub3_nl2, r_sub3_e0, r_sub3_e1;
			(* keep = "true", equivalent_register_removal = "no" *) reg r_sum3_27_nl, r_sum3_27_ea, r_sum3_27_eb, r_sum3_27_ec, r_sum3_27_ec2, r_sum3_27_ed, r_sum3_27_ed2, r_sum3_27_na, r_sum3_27_nb, r_sum3_27_nc, r_sum3_27_nd;
			reg [31:0] r_spv3;
			reg [7:0] r_ex3;
			reg [8:0] r_ex3_p1;
			reg [27:0] r_sum3;
			(* keep = "true", equivalent_register_removal = "no" *) reg [6:0] r_lza_nw3, r_lza_nw3_b, r_lza_hit3, r_lza_hit3_b;
			(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] r_lz_est3, r_lz_est3_b, r_lz_est3_e;

			wire [8:0] ex2_p1_w;
			wire       ex2_p1_co_unused;
			am_add #(.W(9)) u_ex2_p1 (.a({1'b0, r_ex2}), .b(9'd1), .ci(1'b0), .s(ex2_p1_w), .co(ex2_p1_co_unused));

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					r_v3 <= 1'b0;
				else
					r_v3 <= r_v2;
			end

			always @(posedge clk) begin
				r_sp3         <= r_sp2;
				r_spv3        <= r_spv2;
				r_sx3         <= r_sx2;
				r_sz3         <= sz_comb;
				r_sub3        <= r_sub2;
				r_sub3_b      <= r_sub2;
				r_sub3_nl     <= r_sub2;
				r_sub3_nl2    <= r_sub2;
				r_sub3_e0     <= r_sub2;
				r_sub3_e1     <= r_sub2;
				r_ex3         <= r_ex2;
				r_ex3_p1      <= ex2_p1_w;
				r_sum3        <= sum;
				r_sum3_27_nl  <= sum[27];
				r_sum3_27_ea  <= sum[27];
				r_sum3_27_eb  <= sum[27];
				r_sum3_27_ec  <= sum[27];
				r_sum3_27_ec2 <= sum[27];
				r_sum3_27_ed  <= sum[27];
				r_sum3_27_ed2 <= sum[27];
				r_sum3_27_na  <= sum[27];
				r_sum3_27_nb  <= sum[27];
				r_sum3_27_nc  <= sum[27];
				r_sum3_27_nd  <= sum[27];
				r_lza_nw3     <= lza_nw;
				r_lza_nw3_b   <= lza_nw;
				r_lza_hit3    <= lza_nib_hit_w;
				r_lza_hit3_b  <= lza_nib_hit_w;
				r_lz_est3     <= lz_est;
				r_lz_est3_b   <= lz_est;
				r_lz_est3_e   <= lz_est;
			end

			/* Stage 4: Split nl5 shift into hi/lo halves so lz5_in FO <= 14 */
			wire nl_hit5   = |(r_lza_nw3   & r_lza_hit3);
			wire nl_hit5_b = |(r_lza_nw3_b & r_lza_hit3_b);
			wire [4:0] lz5_in_a = r_sub3_nl  ? r_lz_est3   : 5'd0;
			wire [4:0] lz5_in_b = r_sub3_nl2 ? r_lz_est3_b : 5'd0;
			wire [26:0] nl_est5_a, nl_est5_b;
			am_shift #(.W(27), .SW(5), .DIR(2)) u_nl5_a (.a(r_sum3[26:0]), .amt(lz5_in_a), .left(1'b1), .arith(1'b0), .y(nl_est5_a));
			am_shift #(.W(27), .SW(5), .DIR(2)) u_nl5_b (.a(r_sum3[26:0]), .amt(lz5_in_b), .left(1'b1), .arith(1'b0), .y(nl_est5_b));
			wire [26:0] nl5 = {
				(r_sub3_b && !nl_hit5_b) ? nl_est5_b[25:14] : nl_est5_b[26:15],
				(r_sub3   && !nl_hit5)   ? {nl_est5_a[13:0], 1'b0} : nl_est5_a[14:0]
			};
			wire unused_nl_split = (^nl_est5_b[14:0]) ^ (^nl_est5_a[26:15]);
			wire [26:0] n_comb5 = {
				r_sum3_27_nd ? {r_sum3[27:22]} : nl5[26:21],
				r_sum3_27_nc ? {r_sum3[21:15]} : nl5[20:14],
				r_sum3_27_nb ? {r_sum3[14:8]}  : nl5[13:7],
				r_sum3_27_na ? {r_sum3[7:2], r_sum3[1] | r_sum3[0]} : nl5[6:0]
			};

			/* Parallel exponent candidates: ex3 - lz_est - {1,0,-1} and ex3 + {0,1,2} */
			wire [9:0] e_sub_0, e_sub_m1, e_sub_p1, e_add_1, e_add_2;
			wire [4:0] e_st4_co_unused;
			am_sub #(.W(10)) u_e4_sub0  (.a({2'b00, r_ex3}),    .b({5'd0, r_lz_est3_e}), .bi(1'b0), .d(e_sub_0),  .bo(e_st4_co_unused[0]));
			am_sub #(.W(10)) u_e4_sub1  (.a({2'b00, r_ex3}),    .b({5'd0, r_lz_est3_e}), .bi(1'b1), .d(e_sub_m1), .bo(e_st4_co_unused[1]));
			am_sub #(.W(10)) u_e4_subp1 (.a({1'b0,  r_ex3_p1}), .b({5'd0, r_lz_est3_e}), .bi(1'b0), .d(e_sub_p1), .bo(e_st4_co_unused[2]));
			am_add #(.W(10)) u_e4_add1  (.a({2'b00, r_ex3}),    .b(10'd1),                .ci(1'b0), .s(e_add_1),  .co(e_st4_co_unused[3]));
			am_add #(.W(10)) u_e4_add2  (.a({2'b00, r_ex3}),    .b(10'd2),                .ci(1'b0), .s(e_add_2),  .co(e_st4_co_unused[4]));
			wire [9:0] e0_add_sel0  = r_sum3_27_ea ? e_add_1 : {2'b00, r_ex3};
			wire [9:0] e0_add_sel1  = r_sum3_27_eb ? e_add_2 : e_add_1;
			wire [9:0] e0_sub_sel0  = {
				r_sum3_27_ec2 ? e_add_1[9:5] : (nl_hit5 ? e_sub_0[9:5]  : e_sub_m1[9:5]),
				r_sum3_27_ec  ? e_add_1[4:0] : (nl_hit5 ? e_sub_0[4:0]  : e_sub_m1[4:0])
			};
			wire [9:0] e0_sub_sel1  = {
				r_sum3_27_ed2 ? e_add_2[9:5] : (nl_hit5 ? e_sub_p1[9:5] : e_sub_0[9:5]),
				r_sum3_27_ed  ? e_add_2[4:0] : (nl_hit5 ? e_sub_p1[4:0] : e_sub_0[4:0])
			};
			wire [9:0] e0_comb5     = r_sub3_e0 ? e0_sub_sel0 : e0_add_sel0;
			wire [9:0] e0_p1_comb5  = r_sub3_e1 ? e0_sub_sel1 : e0_add_sel1;
			wire e5_ge255_0_w = !e0_comb5[9]    && (e0_comb5[8]    || (&e0_comb5[7:0]));
			wire e5_ge255_1_w = !e0_p1_comb5[9] && (e0_p1_comb5[8] || (&e0_p1_comb5[7:0]));
			wire e5_le0_0_w   =  e0_comb5[9]    || !(|e0_comb5[8:0]);
			wire e5_le0_1_w   =  e0_p1_comb5[9] || !(|e0_p1_comb5[8:0]);

			reg r_v4;
			(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] r_sp4_v, r_sp4_c, r_sx4_v, r_sz4_v, r_sz4_c;
			reg [31:0] r_spv4;
			reg [26:0] r_n4;
			reg [7:0]  r_e4_0, r_e4_1;
			reg        r_ge255_0, r_ge255_1, r_le0_0, r_le0_1;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					r_v4 <= 1'b0;
				else
					r_v4 <= r_v3;
			end

			always @(posedge clk) begin
				r_sp4_v   <= {4{r_sp3}};
				r_sp4_c   <= {4{r_sp3}};
				r_spv4    <= r_spv3;
				r_sx4_v   <= {4{r_sx3}};
				r_sz4_v   <= {4{r_sz3}};
				r_sz4_c   <= {4{r_sz3}};
				r_n4      <= n_comb5;
				r_e4_0    <= e0_comb5[7:0];
				r_e4_1    <= e0_p1_comb5[7:0];
				r_ge255_0 <= e5_ge255_0_w;
				r_ge255_1 <= e5_ge255_1_w;
				r_le0_0   <= e5_le0_0_w;
				r_le0_1   <= e5_le0_1_w;
			end

			/* Stage 5: Round & pack (zero exponent adder -> <= 10 cmos3, FO <= 12) */
			wire inc5 = r_n4[2] && (r_n4[1] || r_n4[0] || r_n4[3]);
			wire [5:0] inc5_g4;
			wire [6:0] inc5_p4;
			wire [23:0] inc5_mask;
			assign inc5_p4[0] = 1'b1;
			genvar gi_m5;
			for (gi_m5 = 0; gi_m5 < 6; gi_m5 = gi_m5 + 1) begin : g_inc5
				assign inc5_g4[gi_m5] = &r_n4[3 + gi_m5*4 +: 4];
				assign inc5_p4[gi_m5 + 1] = &inc5_g4[gi_m5:0];
				assign inc5_mask[gi_m5*4 + 0] = inc5_p4[gi_m5];
				assign inc5_mask[gi_m5*4 + 1] = inc5_p4[gi_m5] & r_n4[3 + gi_m5*4 + 0];
				assign inc5_mask[gi_m5*4 + 2] = inc5_p4[gi_m5] & (&r_n4[3 + gi_m5*4 + 1 : 3 + gi_m5*4 + 0]);
				assign inc5_mask[gi_m5*4 + 3] = inc5_p4[gi_m5] & (&r_n4[3 + gi_m5*4 + 2 : 3 + gi_m5*4 + 0]);
			end
			wire m0_ovf5 = inc5 && inc5_p4[6];
			wire [2:0] inc5_v = {3{inc5}} & ~r_sp4_c[2:0] & ~r_sz4_c[2:0];
			wire [23:0] m0_5_lo = {
				r_n4[26:19] ^ ({8{inc5_v[2]}} & inc5_mask[23:16]),
				r_n4[18:11] ^ ({8{inc5_v[1]}} & inc5_mask[15:8]),
				r_n4[10:3]  ^ ({8{inc5_v[0]}} & inc5_mask[7:0])
			};
			wire [24:0] m5 = m0_ovf5 ? 25'h0800000 : {1'b0, m0_5_lo};
			wire m_co_unused5 = 1'b0;
			wire [7:0] e5 = m0_ovf5 ? r_e4_1 : r_e4_0;
			wire e5_ge255 = m0_ovf5 ? r_ge255_1 : r_ge255_0;
			wire e5_le0   = m0_ovf5 ? r_le0_1   : r_le0_0;
			wire [3:0] inf5_v = ~r_sp4_c & ~r_sz4_c & {4{e5_ge255}};
			wire [3:0] nrm5_v = ~r_sp4_c & ~r_sz4_c & {4{!e5_ge255 && !e5_le0}};
			wire [3:0] sgn5_v = ~r_sp4_c & ~r_sz4_c & r_sx4_v;
			wire unused_spz3 = unused_ea_gt_eb ^ r_sp4_c[3] ^ r_sz4_c[3];

			wire [31:0] o_r_comb5 = {
				r_sp4_v[3] ? r_spv4[31:24] : {sgn5_v[3], (inf5_v[3] ? 7'h7F : nrm5_v[3] ? e5[7:1] : 7'd0)},
				r_sp4_v[2] ? r_spv4[23:16] : {inf5_v[2] ? 1'b1 : (nrm5_v[2] ? e5[0] : 1'b0), nrm5_v[2] ? m5[22:16] : 7'd0},
				r_sp4_v[1] ? r_spv4[15:8]  : (nrm5_v[1] ? m5[15:8] : 8'd0),
				r_sp4_v[0] ? r_spv4[7:0]   : (nrm5_v[0] ? m5[7:0]  : 8'd0)
			};

			reg r_ovalid5;
			(* extract_reset = "no" *) reg [31:0] r_or5;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					r_ovalid5 <= 1'b0;
				else
					r_ovalid5 <= r_v4;
			end

			always @(posedge clk) begin
				r_or5     <= o_r_comb5;
			end

			assign o_valid = r_ovalid5;
			assign o_r     = r_or5;

			assign n3      = 27'd0;
			assign ex3     = 8'd0;
			assign sum27_3 = 1'b0;
			assign lz3     = 5'd0;
			assign v3      = 1'b0;
			assign sp3     = 1'b0;
			assign spv3    = 32'd0;
			assign sx3     = 1'b0;
			assign sz3     = 1'b0;

			wire unused_lat5 = &{1'b0, m5[24:23], e_st4_co_unused, ex2_p1_co_unused, r_sum3_27_nl, m_co_unused5,
				nl_hit_g_w, nl_est, nl, lz, n_comb, n3_w, ex3_w, sum27_3_w, lz3_w, e0_4, m0_ovf, m0, e, o_valid_comb, o_r_comb, v3_w, sp3_w, spv3_w, sx3_w, sz3_w};
		end
	endgenerate
endmodule

`default_nettype wire
