/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_fp_fma: fp32 fused multiply-add with configurable latency (LAT = 0 or 10).
 * Rounded once to nearest even with denormals flushed.
 * See spec/library/fp/am_fp_fma.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_fp_fma #(
	parameter TW = 16,
	parameter LAT = 10
) (
	input wire clk,
	input wire rst_n,
	input wire i_vld,
	input wire [TW-1:0] i_tag,
	input wire [31:0] i_a,
	input wire [31:0] i_b,
	/* The addend, read in cycle 3 (or cycle 0 if LAT=0) */
	output wire c_vld,
	output wire [TW-1:0] c_tag,
	input wire [31:0] c_val,
	input wire [2:0] rm,
	input wire noc,
	/* The result */
	output wire r_vld,
	output wire [TW-1:0] r_tag,
	output wire [31:0] r_val,
	output wire o_busy
);
	generate
		if (LAT == 0) begin : g_lat0
			wire [23:0] ma0 = i_a[30:23] != 8'd0 ? {1'b1, i_a[22:0]} : 24'd0;
			wire [23:0] mb0 = i_b[30:23] != 8'd0 ? {1'b1, i_b[22:0]} : 24'd0;
			wire [47:0] pp0;
			am_mul #(.AW(24), .BW(24), .LAT(0)) u_pp0 (.clk(clk), .en(1'b1), .a(ma0), .b(mb0), .p(pp0));
			wire [31:0] r0;
			am_fp_fma_p #(.LAT(0)) u_f0 (.clk(clk), .rst_n(rst_n), .en(1'b1), .a0(i_a), .b0(i_b), .c0(c_val), .rm(rm), .noc(noc), .p(pp0), .r(r0));

			assign c_vld = i_vld;
			assign c_tag = i_tag;
			assign r_vld = i_vld;
			assign r_tag = i_tag;
			assign r_val = r0;
			assign o_busy = 1'b0;

			wire unused_lat0 = &{1'b0, clk, rst_n};
		end else begin : g_lat10
			wire u_eab_nc, u_q150_nc, u_q175_nc, u_eb99_nc, u_k_nc, u_u_nc, u_ec2_nc, u_cp_nc,
				u_er_nc, u_rnd_nc, u_er1_nc;
			genvar g_i;

			/* ---- M0: a and b ---- */
			wire [7:0] ea = i_a[30:23], eb = i_b[30:23];
			wire za = ea == 8'd0, zb = eb == 8'd0;
			wire nan_a = ea == 8'hFF && i_a[22:0] != 23'd0, nan_b = eb == 8'hFF && i_b[22:0] != 23'd0;
			wire inf_a = ea == 8'hFF && i_a[22:0] == 23'd0, inf_b = eb == 8'hFF && i_b[22:0] == 23'd0;
			wire [8:0] eab0;

			am_add #(.W(9)) u_eab (.a({1'b0, ea}), .b({1'b0, eb}), .ci(1'b0), .s(eab0), .co(u_eab_nc));

			reg v1;
			reg [TW-1:0] t1;
			reg [23:0] sa1, sb1;
			reg sp1, nanp1, infp1, zp1;
			reg [8:0] eab1;
			always @(posedge clk) begin
				/* zp1/spec_a1 bypass product p4 whenever za || zb, so bit[23] is 0 without gating [22:0] */
				sa1 <= {!za, i_a[22:0]};
				sb1 <= {!zb, i_b[22:0]};
				sp1 <= i_a[31] ^ i_b[31];
				nanp1 <= nan_a || nan_b || (inf_a && zb) || (inf_b && za);
				infp1 <= inf_a || inf_b;
				zp1 <= za || zb;
				eab1 <= eab0;
				t1 <= i_tag;
			end

			/* ---- The product (R2-R4) and the constants of the exponents ---- */
			wire [47:0] p4;

			am_mul #(.AW(24), .BW(24), .SIGNED(0), .LAT(3)) u_mul (
				.clk(clk), .en(1'b1), .a(sa1), .b(sb1), .p(p4)
			);

			wire [11:0] q150, q175, eb99;

			am_sub #(.W(12)) u_q150 (.a(12'd150), .b({3'd0, eab1}), .bi(1'b0), .d(q150), .bo(u_q150_nc));
			am_sub #(.W(12)) u_q175 (.a(12'd175), .b({3'd0, eab1}), .bi(1'b0), .d(q175), .bo(u_q175_nc));
			am_sub #(.W(12)) u_eb99 (.a({3'd0, eab1}), .b(12'd99), .bi(1'b0), .d(eb99), .bo(u_eb99_nc));

			reg v2, v3, v4;
			reg [TW-1:0] t2, t3, t4;
			reg sp2, sp3, nanp2, nanp3, infp2, infp3, zp2, zp3;
			(* keep = "true" *) reg [3:0] sp4_v, nanp4_v, infp4_v, zp4_v;
			reg sp4;
			reg [11:0] q150_2, q150_3, q150_4, q175_2, q175_3, q175_4, eb99_2, eb99_3, eb99_4;
			always @(posedge clk) begin
				{sp2, nanp2, infp2, zp2, t2} <= {sp1, nanp1, infp1, zp1, t1};
				{sp3, nanp3, infp3, zp3, t3} <= {sp2, nanp2, infp2, zp2, t2};
				sp4 <= sp3;
				sp4_v   <= {4{sp3}};
				nanp4_v <= {4{nanp3}};
				infp4_v <= {4{infp3}};
				zp4_v   <= {4{zp3}};
				t4 <= t3;
				{q150_2, q175_2, eb99_2} <= {q150, q175, eb99};
				{q150_3, q175_3, eb99_3} <= {q150_2, q175_2, eb99_2};
				{q150_4, q175_4, eb99_4} <= {q150_3, q175_3, eb99_3};
			end

			/* The addend is read in cycle 3 and registered. */
			assign c_vld = v3;
			assign c_tag = t3;
			reg [31:0] c4;
			(* keep = "true" *) reg [4:0] zc4_sres_v;
			(* keep = "true" *) reg [4:0] inf_c4_v;
			(* keep = "true" *) reg [3:0] nan_c4_v;
			(* keep = "true" *) reg [2:0] zc4_mc_v;
			reg       zc4_a1, sc4;
			wire c_val_zc  = (c_val[30:23] == 8'd0);
			wire c_val_ff  = (c_val[30:23] == 8'hFF);
			wire c_val_mnz = (c_val[22:0] != 23'd0);
			always @(posedge clk) begin
				c4         <= c_val;
				sc4        <= c_val[31];
				zc4_a1     <= c_val_zc;
				zc4_mc_v   <= {3{c_val_zc}};
				zc4_sres_v <= {5{c_val_zc}};
				nan_c4_v   <= {4{c_val_ff && c_val_mnz}};
				inf_c4_v   <= {5{c_val_ff && !c_val_mnz}};
			end

			/* ---- A1: the addend ---- */
			wire [7:0] ec = c4[30:23];
			wire [11:0] k_a1, u_a1, ec2;

			am_add #(.W(12)) u_k (.a({4'd0, ec}), .b(q150_4), .ci(1'b0), .s(k_a1), .co(u_k_nc));
			am_add #(.W(12)) u_u (.a({4'd0, ec}), .b(q175_4), .ci(1'b0), .s(u_a1), .co(u_u_nc));
			am_add #(.W(12)) u_ec2 (.a({4'd0, ec}), .b(12'd2), .ci(1'b0), .s(ec2), .co(u_ec2_nc));

			wire spec_a1 = nanp4_v[0] || nan_c4_v[0] || infp4_v[0] || inf_c4_v[4] || zp4_v[0];
			wire [31:0] sres_a1;
			wire [31:0] sres_nan  = 32'h7FC00000;
			wire [31:0] sres_infp = {sp4_v[3], 8'hFF, 23'd0};
			wire [31:0] sres_cf   = {sc4, zc4_sres_v[4] ? 7'd0 : c4[30:24], zc4_sres_v[2] ? 8'd0 : c4[23:16],
				zc4_sres_v[1] ? 8'd0 : c4[15:8], zc4_sres_v[0] ? 8'd0 : c4[7:0]};
			wire [31:0] sres_zp   = {zc4_sres_v[3] ? (sp4_v[3] & sc4) : sres_cf[31],
				zc4_sres_v[3] ? 7'd0 : sres_cf[30:24],
				zc4_sres_v[2] ? 8'd0 : sres_cf[23:16],
				zc4_sres_v[1] ? 8'd0 : sres_cf[15:8],
				zc4_sres_v[0] ? 8'd0 : sres_cf[7:0]};
			assign sres_a1[31:24] = (nanp4_v[3] || nan_c4_v[3]) ? sres_nan[31:24] :
				infp4_v[3] ? ((inf_c4_v[3] && sc4 != sp4_v[3]) ? sres_nan[31:24] : sres_infp[31:24]) :
				inf_c4_v[3] ? sres_cf[31:24] : zp4_v[3] ? sres_zp[31:24] : 8'd0;
			assign sres_a1[23:16] = (nanp4_v[2] || nan_c4_v[2]) ? sres_nan[23:16] :
				infp4_v[2] ? ((inf_c4_v[2] && sc4 != sp4_v[2]) ? sres_nan[23:16] : sres_infp[23:16]) :
				inf_c4_v[2] ? sres_cf[23:16] : zp4_v[2] ? sres_zp[23:16] : 8'd0;
			assign sres_a1[15:8] = (nanp4_v[1] || nan_c4_v[1]) ? sres_nan[15:8] :
				infp4_v[1] ? ((inf_c4_v[1] && sc4 != sp4_v[1]) ? sres_nan[15:8] : sres_infp[15:8]) :
				inf_c4_v[1] ? sres_cf[15:8] : zp4_v[1] ? sres_zp[15:8] : 8'd0;
			assign sres_a1[7:0] = (nanp4_v[0] || nan_c4_v[0]) ? sres_nan[7:0] :
				infp4_v[0] ? ((inf_c4_v[0] && sc4 != sp4_v[0]) ? sres_nan[7:0] : sres_infp[7:0]) :
				inf_c4_v[0] ? sres_cf[7:0] : zp4_v[0] ? sres_zp[7:0] : 8'd0;

			reg v5;
			reg [TW-1:0] t5;
			reg [47:0] p5;
			(* keep = "true" *) reg [9:0] big5_v;
			(* keep = "true" *) reg [9:0] tiny5_v;
			(* keep = "true" *) reg [9:0] zc5_v;
			(* keep = "true" *) reg big5_eb_lo, big5_eb_hi;
			reg zc5_sub;
			reg [6:0] amt5;
			reg [11:0] eb99_5, ec2_5;
			wire signed [11:0] ks = k_a1;
			reg [23:0] mc5;
			reg sc5, sp5, spec5;
			reg [31:0] sres5;
			always @(posedge clk) begin
				p5 <= p4;
				big5_v <= {10{!zc4_a1 && ks > 12'sd49}};
				tiny5_v <= {10{ks < -12'sd25}};
				zc5_v <= {10{zc4_a1}};
				big5_eb_lo <= !zc4_a1 && ks > 12'sd49;
				big5_eb_hi <= !zc4_a1 && ks > 12'sd49;
				zc5_sub <= zc4_a1;
				amt5 <= !zc4_a1 && ks > 12'sd49 ? 7'd74 : u_a1[6:0];
				eb99_5 <= eb99_4;
				ec2_5 <= ec2;
				mc5[7:0]   <= zc4_mc_v[0] ? 8'd0 : c4[7:0];
				mc5[15:8]  <= zc4_mc_v[1] ? 8'd0 : c4[15:8];
				mc5[23:16] <= zc4_mc_v[2] ? 8'd0 : {1'b1, c4[22:16]};
				sc5 <= sc4;
				sp5 <= sp4;
				spec5 <= spec_a1;
				sres5 <= sres_a1;
				t5 <= t4;
			end

			/* ---- A2: the window (P's LSB at bit 2) ---- */
			wire [6:0] amt = amt5;
			wire [97:0] csh;

			am_shift #(.W(98), .SW(7)) u_csh (
				.a({74'd0, mc5}), .amt(amt), .left(1'b1), .arith(1'b0), .y(csh)
			);

			wire csh_st = csh[23] | (|csh[22:0]);
			wire [76:0] csh_w = {2'b00, csh[97:24], csh_st};
			wire [76:0] p5_w  = {27'd0, p5, 2'b00};
			wire [76:0] cw_a2, pw_a2;
			assign cw_a2[0] = zc5_v[0] ? 1'b0 : tiny5_v[0] ? 1'b1 : csh_w[0];
			assign pw_a2[0] = big5_v[0] ? 1'b1 : p5_w[0];
			assign cw_a2[7:1] = (zc5_v[0] || tiny5_v[0]) ? 7'd0 : csh_w[7:1];
			assign pw_a2[7:1] = big5_v[0] ? 7'd0 : p5_w[7:1];
			for (g_i = 1; g_i < 9; g_i = g_i + 1) begin : g_a2_sl
				assign cw_a2[g_i*8 +: 8] = (zc5_v[g_i] || tiny5_v[g_i]) ? 8'd0 : csh_w[g_i*8 +: 8];
				assign pw_a2[g_i*8 +: 8] = big5_v[g_i] ? 8'd0 : p5_w[g_i*8 +: 8];
			end
			assign cw_a2[76:72] = (zc5_v[9] || tiny5_v[9]) ? 5'd0 : csh_w[76:72];
			assign pw_a2[76:72] = big5_v[9] ? 5'd0 : p5_w[76:72];

			reg v6;
			reg [TW-1:0] t6;
			reg [76:0] pw6, cw6;
			reg sub6, sp6, sc6, spec6;
			reg [11:0] eb6;
			reg [31:0] sres6;
			always @(posedge clk) begin
				pw6 <= pw_a2;
				cw6 <= cw_a2;
				sub6 <= !zc5_sub && sp5 != sc5;
				sp6 <= sp5;
				sc6 <= sc5;
				eb6[5:0]  <= big5_eb_lo ? ec2_5[5:0]  : eb99_5[5:0];
				eb6[11:6] <= big5_eb_hi ? ec2_5[11:6] : eb99_5[11:6];
				spec6 <= spec5;
				sres6 <= sres5;
				t6 <= t5;
			end

			/* ---- B: P + C, or |P - C| ---- */
			wire [76:0] s1, s2;
			wire co1;

			am_addsub #(.W(77)) u_pc (.a(pw6), .b(cw6), .sub(sub6), .s(s1), .co(co1));
			am_sub #(.W(77)) u_cp (.a(cw6), .b(pw6), .bi(1'b0), .d(s2), .bo(u_cp_nc));

			wire neg_b = sub6 && !co1;

			reg v7;
			reg [TW-1:0] t7;
			reg [76:0] s1_7, s2_7;
			(* keep = "true" *) reg [9:0] neg7_v;
			reg sr7, spec7;
			reg [11:0] eb7;
			reg [31:0] sres7;
			always @(posedge clk) begin
				s1_7 <= s1;
				s2_7 <= s2;
				neg7_v <= {10{neg_b}};
				sr7 <= neg_b ? sc6 : sp6;
				eb7 <= eb6;
				spec7 <= spec6;
				sres7 <= sres6;
				t7 <= t6;
			end

			/* ---- C1: the magnitude, its leading zeros (parallel radix-4 LZD <= 12 cmos3) ---- */
			wire [76:0] sum7;
			for (g_i = 0; g_i < 9; g_i = g_i + 1) begin : g_c1_sl
				assign sum7[g_i*8 +: 8] = neg7_v[g_i] ? s2_7[g_i*8 +: 8] : s1_7[g_i*8 +: 8];
			end
			assign sum7[76:72] = neg7_v[9] ? s2_7[76:72] : s1_7[76:72];

			wire [127:0] rev_sum7;
			for (g_i = 0; g_i < 77; g_i = g_i + 1) begin : g_c1_rev
				assign rev_sum7[51 + g_i] = sum7[g_i];
			end
			assign rev_sum7[50:0] = 51'd0;

			wire [6:0] msb_rev7;
			wire       sum7_nz;
			am_msb #(.W(128), .SW(7)) u_lzd (.a(rev_sum7), .n(msb_rev7), .nz(sum7_nz));
			wire [6:0] lz_c1 = sum7_nz ? ~msb_rev7 : 7'd0;

			reg v8;
			reg [TW-1:0] t8;
			reg [76:0] sum8;
			reg [6:0] lz8;
			reg sr8, zero8, spec8;
			reg [11:0] eb8;
			reg [31:0] sres8;
			always @(posedge clk) begin
				sum8 <= sum7;
				lz8 <= lz_c1;
				zero8 <= !sum7_nz;
				sr8 <= sr7;
				eb8 <= eb7;
				spec8 <= spec7;
				sres8 <= sres7;
				t8 <= t7;
			end

			/* ---- C2: normalised (the leading one at bit 76), exponent ---- */
			wire [76:0] nrm;
			wire [11:0] er_c2;

			am_shift #(.W(77), .SW(7)) u_nrm (.a(sum8), .amt(lz8), .left(1'b1), .arith(1'b0), .y(nrm));
			am_sub #(.W(12)) u_er (.a(eb8), .b({5'd0, lz8}), .bi(1'b0), .d(er_c2), .bo(u_er_nc));

			reg v9;
			reg [TW-1:0] t9;
			reg [24:0] m9;
			reg st9, sr9, zero9, spec9;
			reg [11:0] er9;
			reg [31:0] sres9;
			always @(posedge clk) begin
				m9 <= nrm[76:52];
				st9 <= |nrm[51:0];
				er9 <= er_c2;
				sr9 <= sr8;
				zero9 <= zero8;
				spec9 <= spec8;
				sres9 <= sres8;
				t9 <= t8;
			end

			/* ---- D1: round to nearest even + speculative overflow/underflow flags ---- */
			wire up = m9[0] && (st9 || m9[1]);
			wire [24:0] mr_d1;
			wire [11:0] er1_d1;

			am_add #(.W(25)) u_rnd (.a({1'b0, m9[24:1]}), .b(25'd0), .ci(up), .s(mr_d1), .co(u_rnd_nc));
			am_add #(.W(12)) u_er1 (.a(er9), .b(12'd0), .ci(1'b1), .s(er1_d1), .co(u_er1_nc));

			wire ovf0_d1 = !er9[11] && ((er9[10:8] != 3'd0) || (&er9[7:0]));
			wire udf0_d1 = er9[11] || (er9[10:0] == 11'd0);
			wire ovf1_d1 = !er9[11] && ((er9[10:8] != 3'd0) || (&er9[7:1]));
			wire udf1_d1 = er9[11];

			reg v10;
			reg [TW-1:0] t10;
			reg [23:0] mr10_lo;
			(* keep = "true" *) reg [7:0] mr10_c_v;
			(* keep = "true" *) reg [3:0] ovf0_10_v, udf0_10_v, ovf1_10_v, udf1_10_v, sr10_v, zero10_v, spec10_v;
			reg [7:0] er10_8, er1_10_8;
			reg [31:0] sres10;
			always @(posedge clk) begin
				mr10_lo <= mr_d1[23:0];
				mr10_c_v <= {8{mr_d1[24]}};
				er10_8 <= er9[7:0];
				er1_10_8 <= er1_d1[7:0];
				ovf0_10_v <= {4{ovf0_d1}};
				udf0_10_v <= {4{udf0_d1}};
				ovf1_10_v <= {4{ovf1_d1}};
				udf1_10_v <= {4{udf1_d1}};
				sr10_v <= {4{sr9}};
				zero10_v <= {4{zero9}};
				spec10_v <= {4{spec9}};
				sres10 <= sres9;
				t10 <= t9;
			end

			/* ---- D2: the carry of the rounding, the range ---- */
			wire [31:0] rnd_r10;
			wire [7:0]  ef8;
			assign ef8[3:0] = mr10_c_v[6] ? er1_10_8[3:0] : er10_8[3:0];
			assign ef8[7:4] = mr10_c_v[7] ? er1_10_8[7:4] : er10_8[7:4];
			wire [22:0] mf  = {
				mr10_c_v[5] ? mr10_lo[23:20] : mr10_lo[22:19],
				mr10_c_v[4] ? mr10_lo[19:16] : mr10_lo[18:15],
				mr10_c_v[3] ? mr10_lo[15:12] : mr10_lo[14:11],
				mr10_c_v[2] ? mr10_lo[11:8]  : mr10_lo[10:7],
				mr10_c_v[1] ? mr10_lo[7:4]   : mr10_lo[6:3],
				mr10_c_v[0] ? mr10_lo[3:1]   : mr10_lo[2:0]
			};
			wire ovf_3 = mr10_c_v[7] ? ovf1_10_v[3] : ovf0_10_v[3];
			wire udf_3 = mr10_c_v[7] ? udf1_10_v[3] : udf0_10_v[3];
			wire ovf_2 = mr10_c_v[5] ? ovf1_10_v[2] : ovf0_10_v[2];
			wire udf_2 = mr10_c_v[5] ? udf1_10_v[2] : udf0_10_v[2];
			wire ovf_1 = mr10_c_v[3] ? ovf1_10_v[1] : ovf0_10_v[1];
			wire udf_1 = mr10_c_v[3] ? udf1_10_v[1] : udf0_10_v[1];
			wire ovf_0 = mr10_c_v[1] ? ovf1_10_v[0] : ovf0_10_v[0];
			wire udf_0 = mr10_c_v[1] ? udf1_10_v[0] : udf0_10_v[0];

			assign rnd_r10[31:24] = ovf_3 ? {sr10_v[3], 7'h7F} : udf_3 ? {sr10_v[3], 7'd0} : {sr10_v[3], ef8[7:1]};
			assign rnd_r10[23:16] = ovf_2 ? 8'h80 : udf_2 ? 8'd0 : {ef8[0], mf[22:16]};
			assign rnd_r10[15:8]  = (ovf_1 || udf_1) ? 8'd0 : mf[15:8];
			assign rnd_r10[7:0]   = (ovf_0 || udf_0) ? 8'd0 : mf[7:0];

			assign r_val[31:24] = spec10_v[3] ? sres10[31:24] : zero10_v[3] ? 8'd0 : rnd_r10[31:24];
			assign r_val[23:16] = spec10_v[2] ? sres10[23:16] : zero10_v[2] ? 8'd0 : rnd_r10[23:16];
			assign r_val[15:8]  = spec10_v[1] ? sres10[15:8]  : zero10_v[1] ? 8'd0 : rnd_r10[15:8];
			assign r_val[7:0]   = spec10_v[0] ? sres10[7:0]   : zero10_v[0] ? 8'd0 : rnd_r10[7:0];
			assign r_vld = v10;
			assign r_tag = t10;
			assign o_busy = |{v1, v2, v3, v4, v5, v6, v7, v8, v9, v10};

			/* The valid bits. */
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					{v1, v2, v3, v4, v5, v6, v7, v8, v9, v10} <= 10'd0;
				else
					{v1, v2, v3, v4, v5, v6, v7, v8, v9, v10} <=
						{i_vld, v1, v2, v3, v4, v5, v6, v7, v8, v9};
			end

			wire unused_ok = &{1'b0, u_eab_nc, u_q150_nc, u_q175_nc, u_eb99_nc, u_k_nc, u_u_nc,
				u_ec2_nc, u_cp_nc, u_er_nc, u_rnd_nc, u_er1_nc, u_a1[11:7], rm, noc};
		end
	endgenerate
endmodule

`default_nettype wire
