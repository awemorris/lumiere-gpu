/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_fma: TU fp32 fused multiply-add (LAT = 10), bit-for-bit identical
 * to am_fp_fma #(.LAT(10)) with high-frequency pipeline stage balancing
 * (<= 4 LUTs random logic, <= 1 Pre/Post LUT around carry chains).
 */

`timescale 1ns / 1ps
`default_nettype none
/* verilator lint_off GENUNNAMED */

module atg_tu_fma #(
	parameter TW = 4
) (
	input wire clk,
	input wire rst_n,
	input wire i_vld,
	input wire [TW-1:0] i_tag,
	input wire [31:0] i_a,
	input wire [31:0] i_b,
	/* The addend, read in cycle 3 */
	output wire c_vld,
	output wire [TW-1:0] c_tag,
	input wire [31:0] c_val,
	input wire [2:0] rm,
	input wire noc,
	/* The result in cycle 10 */
	output wire r_vld,
	output wire [TW-1:0] r_tag,
	output wire [31:0] r_val,
	output wire o_busy,
	output wire [15:0] o_busy_v,
	output wire [7:0] o_busy_v2
);
	wire u_q100_nc, u_q175_nc, u_eb99_nc, u_eab2_nc,
		u_ec2_nc, u_er_nc, u_rnd_nc, u_er1_nc;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* dont_touch = "true" *)
`endif
	wire rst_inv = !rst_n;

	/* ---- M0: a and b ---- */
	wire [7:0] ea = i_a[30:23], eb = i_b[30:23];
	(* keep = "true" *) wire ea_z_lo0 = (ea[3:0] == 4'd0);
	(* keep = "true" *) wire ea_z_lo1 = (ea[3:0] == 4'd0);
	(* keep = "true" *) wire ea_z_hi0 = (ea[7:4] == 4'd0);
	(* keep = "true" *) wire ea_z_hi1 = (ea[7:4] == 4'd0);
	(* keep = "true" *) wire eb_z_lo0 = (eb[3:0] == 4'd0);
	(* keep = "true" *) wire eb_z_lo1 = (eb[3:0] == 4'd0);
	(* keep = "true" *) wire eb_z_hi0 = (eb[7:4] == 4'd0);
	(* keep = "true" *) wire eb_z_hi1 = (eb[7:4] == 4'd0);
	(* keep = "true" *) wire ma_nz_lo = (i_a[11:0]  != 12'd0);
	(* keep = "true" *) wire ma_nz_hi = (i_a[22:12] != 11'd0);
	(* keep = "true" *) wire mb_nz_lo = (i_b[11:0]  != 12'd0);
	(* keep = "true" *) wire mb_nz_hi = (i_b[22:12] != 11'd0);

	reg v1;
	(* extract_reset = "no" *) reg [TW-1:0] t1;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [23:0] sa1_a, sa1_b, sa1_c;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [23:0] sb1_0, sb1_1, sb1_2;
	(* extract_reset = "no" *) reg sp1, za1, zb1, ea_ff1, eb_ff1, ma_nz1, mb_nz1;
	(* extract_reset = "no" *) reg [7:0] ea1, eb1;
	wire [23:0] sa0_w = {1'b1, i_a[22:0]};
	wire [23:0] sb0_w = {1'b1, i_b[22:0]};
	always @(posedge clk) begin
		sa1_a <= sa0_w;
		sa1_b <= sa0_w;
		sa1_c <= sa0_w;
		sb1_0 <= sb0_w;
		sb1_1 <= sb0_w;
		sb1_2 <= sb0_w;
		sp1 <= i_a[31] ^ i_b[31];
		za1 <= ea_z_lo0 && ea_z_hi0;
		zb1 <= eb_z_lo0 && eb_z_hi0;
		ea_ff1 <= (ea == 8'hFF);
		eb_ff1 <= (eb == 8'hFF);
		ma_nz1 <= ma_nz_lo || ma_nz_hi;
		mb_nz1 <= mb_nz_lo || mb_nz_hi;
		ea1 <= ea;
		eb1 <= eb;
		t1 <= i_tag;
	end

	/* ---- The product (R1->R5: 4-stage 24x24 unsigned CSA + split 24b am_add <= 11 cmos3, FO <= 12) ---- */
	wire [47:0] mp_pp [0:23];
	genvar gm_r;
	generate
	for (gm_r = 0; gm_r < 24; gm_r = gm_r + 1) begin : g_mp_pp
		wire [23:0] ra = (gm_r < 8) ? sa1_a : (gm_r < 16) ? sa1_b : sa1_c;
		wire [23:0] row_w = {
			sb1_2[gm_r] ? ra[23:16] : 8'd0,
			sb1_1[gm_r] ? ra[15:8]  : 8'd0,
			sb1_0[gm_r] ? ra[7:0]   : 8'd0
		};
		assign mp_pp[gm_r] = {{(24 - gm_r){1'b0}}, row_w, {gm_r{1'b0}}};
	end
	endgenerate
	wire [47:0] mp_s1 [0:5], mp_c1 [0:5];
	generate
	for (gm_r = 0; gm_r < 6; gm_r = gm_r + 1) begin : g_mp_s1
		wire [47:0] p0 = mp_pp[gm_r*4 + 0], p1 = mp_pp[gm_r*4 + 1];
		wire [47:0] p2 = mp_pp[gm_r*4 + 2], p3 = mp_pp[gm_r*4 + 3];
		wire [47:0] x01 = p0 ^ p1, x23 = p2 ^ p3, sm = x01 ^ x23;
		wire [47:0] co0 = (p0 & p1) | (x01 & p2);
		wire [47:0] ci0 = {co0[46:0], 1'b0};
		wire [47:0] co1 = (sm & ci0) | (~sm & p3);
		assign mp_s1[gm_r] = sm ^ ci0;
		assign mp_c1[gm_r] = {co1[46:0], 1'b0};
	end
	endgenerate
	(* extract_reset = "no" *) reg [47:0] mp2_r [0:11];
	integer jm;
	always @(posedge clk) begin
		for (jm = 0; jm < 6; jm = jm + 1) begin
			mp2_r[jm*2 + 0] <= mp_s1[jm];
			mp2_r[jm*2 + 1] <= mp_c1[jm];
		end
	end
	wire [47:0] mp_s2 [0:2], mp_c2 [0:2];
	generate
	for (gm_r = 0; gm_r < 3; gm_r = gm_r + 1) begin : g_mp_s2
		wire [47:0] p0 = mp2_r[gm_r*4 + 0], p1 = mp2_r[gm_r*4 + 1];
		wire [47:0] p2 = mp2_r[gm_r*4 + 2], p3 = mp2_r[gm_r*4 + 3];
		wire [47:0] x01 = p0 ^ p1, x23 = p2 ^ p3, sm = x01 ^ x23;
		wire [47:0] co0 = (p0 & p1) | (x01 & p2);
		wire [47:0] ci0 = {co0[46:0], 1'b0};
		wire [47:0] co1 = (sm & ci0) | (~sm & p3);
		assign mp_s2[gm_r] = sm ^ ci0;
		assign mp_c2[gm_r] = {co1[46:0], 1'b0};
	end
	endgenerate
	(* extract_reset = "no" *) reg [47:0] mp3_r [0:5];
	always @(posedge clk) begin
		for (jm = 0; jm < 3; jm = jm + 1) begin
			mp3_r[jm*2 + 0] <= mp_s2[jm];
			mp3_r[jm*2 + 1] <= mp_c2[jm];
		end
	end
	wire [47:0] mp_3a_s = mp3_r[0] ^ mp3_r[1] ^ mp3_r[2];
	wire [47:0] mp_3a_cw = (mp3_r[0] & mp3_r[1]) | (mp3_r[0] & mp3_r[2]) | (mp3_r[1] & mp3_r[2]);
	wire [47:0] mp_3b_s = mp3_r[3] ^ mp3_r[4] ^ mp3_r[5];
	wire [47:0] mp_3b_cw = (mp3_r[3] & mp3_r[4]) | (mp3_r[3] & mp3_r[5]) | (mp3_r[4] & mp3_r[5]);
	wire [47:0] mp_3a_c = {mp_3a_cw[46:0], 1'b0};
	wire [47:0] mp_3b_c = {mp_3b_cw[46:0], 1'b0};
	wire [47:0] mp_x01 = mp_3a_s ^ mp_3a_c, mp_x23 = mp_3b_s ^ mp_3b_c, mp_sm = mp_x01 ^ mp_x23;
	wire [47:0] mp_co0 = (mp_3a_s & mp_3a_c) | (mp_x01 & mp_3b_s), mp_ci0 = {mp_co0[46:0], 1'b0};
	wire [47:0] mp_co1 = (mp_sm & mp_ci0) | (~mp_sm & mp_3b_c);
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no", keep = "true", dont_touch = "true" *)
`endif
	reg [47:0] mp4_s, mp4_c, mp4_s_b, mp4_c_b;
	always @(posedge clk) begin
		mp4_s   <= mp_sm ^ mp_ci0;
		mp4_c   <= {mp_co1[46:0], 1'b0};
		mp4_s_b <= mp_sm ^ mp_ci0;
		mp4_c_b <= {mp_co1[46:0], 1'b0};
	end
	wire [23:0] mp_lo_w;
	wire [23:0] mp_hi0_w, mp_hi1_w;
	wire [1:0] mp_lo_co_a, mp_lo_co_b;
	wire mp_hi0_nc, mp_hi1_nc;
	wire [23:0] mp_lo_w_b_nc, mp_lo_w_c_nc, mp_lo_w_d_nc;
	am_add #(.W(24)) u_mp_lo_a (.a(mp4_s[23:0]),   .b(mp4_c[23:0]),   .ci(1'b0), .s(mp_lo_w),      .co(mp_lo_co_a[0]));
	am_add #(.W(24)) u_mp_lo_c (.a(mp4_s[23:0]),   .b(mp4_c[23:0]),   .ci(1'b0), .s(mp_lo_w_c_nc), .co(mp_lo_co_a[1]));
	am_add #(.W(24)) u_mp_lo_b (.a(mp4_s_b[23:0]), .b(mp4_c_b[23:0]), .ci(1'b0), .s(mp_lo_w_b_nc), .co(mp_lo_co_b[0]));
	am_add #(.W(24)) u_mp_lo_d (.a(mp4_s_b[23:0]), .b(mp4_c_b[23:0]), .ci(1'b0), .s(mp_lo_w_d_nc), .co(mp_lo_co_b[1]));
	am_add #(.W(24)) u_mp_hi0 (.a(mp4_s[47:24]), .b(mp4_c[47:24]), .ci(1'b0), .s(mp_hi0_w), .co(mp_hi0_nc));
	am_add #(.W(24)) u_mp_hi1 (.a(mp4_s[47:24]), .b(mp4_c[47:24]), .ci(1'b1), .s(mp_hi1_w), .co(mp_hi1_nc));
	wire [47:0] p_prod4 = {
		mp_lo_co_b[1] ? mp_hi1_w[23:18] : mp_hi0_w[23:18],
		mp_lo_co_b[0] ? mp_hi1_w[17:12] : mp_hi0_w[17:12],
		mp_lo_co_a[1] ? mp_hi1_w[11:6]  : mp_hi0_w[11:6],
		mp_lo_co_a[0] ? mp_hi1_w[5:0]   : mp_hi0_w[5:0],
		mp_lo_w
	};

	/* q100 = 100 - eab (computed across R1->R3 so R0->R1 has zero adder delay on i_a/i_b) */
	wire [8:0] eab_w2;
	am_add #(.W(9)) u_eab (.a({1'b0, ea1}), .b({1'b0, eb1}), .ci(1'b0), .s(eab_w2), .co(u_eab2_nc));
	(* extract_reset = "no", shreg_extract = "no" *) reg [8:0] eab2;
	wire [11:0] q100, q175, eb99;
	am_sub #(.W(12)) u_q100 (.a(12'd100), .b({3'd0, eab2}), .bi(1'b0), .d(q100), .bo(u_q100_nc));
	am_sub #(.W(12)) u_q175 (.a(12'd175), .b({3'd0, eab2}), .bi(1'b0), .d(q175), .bo(u_q175_nc));
	am_sub #(.W(12)) u_eb99 (.a({3'd0, eab2}), .b(12'd99), .bi(1'b0), .d(eb99), .bo(u_eb99_nc));

	wire nan_a1 = ea_ff1 && ma_nz1;
	wire nan_b1 = eb_ff1 && mb_nz1;
	wire inf_a1 = ea_ff1 && !ma_nz1;
	wire inf_b1 = eb_ff1 && !mb_nz1;
	wire nanp1 = nan_a1 || nan_b1 || (inf_a1 && zb1) || (inf_b1 && za1);
	wire infp1 = inf_a1 || inf_b1;
	wire zp1 = za1 || zb1;

	reg v2, v3, v4;
	(* extract_reset = "no", shreg_extract = "no" *) reg [TW-1:0] t2, t3, t4;
	(* extract_reset = "no", shreg_extract = "no" *) reg sp2, sp3, sp4, nanp2, nanp3, nanp4, infp2, infp3, infp4, zp2, zp3, zp4;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no", shreg_extract = "no" *)
`endif
	reg nanp4_lo0, nanp4_lo1, infp4_lo0, infp4_lo1, zp4_lo0, zp4_lo1;
	(* extract_reset = "no", shreg_extract = "no" *) reg [11:0] q100_3, q175_3, eb99_3, eb99_4;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no", shreg_extract = "no" *)
`endif
	reg [11:0] q100_4 [0:7], q175_4 [0:7];
	always @(posedge clk) begin
		{sp2, nanp2, infp2, zp2, t2} <= {sp1, nanp1, infp1, zp1, t1};
		{sp3, nanp3, infp3, zp3, t3} <= {sp2, nanp2, infp2, zp2, t2};
		{sp4, nanp4, infp4, zp4, t4} <= {sp3, nanp3, infp3, zp3, t3};
		{nanp4_lo0, nanp4_lo1, infp4_lo0, infp4_lo1, zp4_lo0, zp4_lo1} <= {nanp3, nanp3, infp3, infp3, zp3, zp3};
		eab2 <= eab_w2;
		{q100_3, q175_3, eb99_3} <= {q100, q175, eb99};
		eb99_4 <= eb99_3;
		for (jm = 0; jm < 8; jm = jm + 1) begin
			q100_4[jm] <= q100_3;
			q175_4[jm] <= q175_3;
		end
	end

	/* The addend is read in cycle 3 and registered (with pre-decoded zero flag zc4_r). */
	assign c_vld = v3;
	assign c_tag = t3;
	(* extract_reset = "no", max_fanout = 16 *) reg [31:0] c4;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg sc4_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no", shreg_extract = "no" *)
`endif
	reg [7:0] c4_ec_r [0:7];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [9:0] zc4_r;
	always @(posedge clk) begin
		c4 <= c_val;
		sc4_r <= c_val[31];
		for (jm = 0; jm < 8; jm = jm + 1)
			c4_ec_r[jm] <= c_val[30:23];
		zc4_r <= {10{(c_val[30:23] == 8'd0)}};
	end

	/* ---- A1: the addend ---- */
	wire [7:0] ec = c4_ec_r[0];
	wire zc = zc4_r[9];
	wire mc_nz_lo_a = (c4[5:0]   != 6'd0);
	wire mc_nz_lo_b = (c4[11:6]  != 6'd0);
	wire mc_nz_hi_a = (c4[17:12] != 6'd0);
	wire mc_nz_hi_b = (c4[22:18] != 5'd0);
	wire mc_nz = mc_nz_lo_a || mc_nz_lo_b || mc_nz_hi_a || mc_nz_hi_b;
	wire ec_ff    = (c4_ec_r[0] == 8'hFF);
	wire ec_ff_lo0 = (c4_ec_r[1] == 8'hFF);
	wire ec_ff_lo1 = (c4_ec_r[4] == 8'hFF);
	wire ec_ff_nz  = (c4_ec_r[2] == 8'hFF);
	wire ec_ff_z   = (c4_ec_r[3] == 8'hFF);
	wire sc = c4[31];
	wire [11:0] ec2;
	/* 25 lo-shift copies (3 bits each -> FO <= 12) + 9 hi-decode copies (2 bits each -> FO <= 10) */
	wire [11:0] u_a1_0;
	wire [11:0] u_a1_lo [0:24];
	wire [6:0] amt5_lo_w [0:24];
	wire [4:0] amt5_hi_w [0:8];
	wire [5:0] st_hi_lt_w [0:1], st_hi_eq_w [0:1];
	wire [24:0] big_lo_cp, u_k50_lo_nc, u_u_lo_nc;
	wire [8:0] big_hi_cp, u_k50_hi_nc, u_u_hi_nc;
	wire big_a1, u_k50_b_nc;
	wire [11:0] k_m50_b;
	am_add #(.W(12)) u_k50_b (.a({4'd0, c4_ec_r[7]}), .b(q100_4[7]), .ci(1'b0), .s(k_m50_b), .co(u_k50_b_nc));
	assign big_a1 = !zc4_r[7] && !k_m50_b[11];
	genvar gua;
	generate
	for (gua = 0; gua < 25; gua = gua + 1) begin : g_lo_cp
		localparam integer BIX = (gua * 7) / 25;
		wire [11:0] k_m50_w, u_w;
		am_add #(.W(12)) u_k50_c (.a({4'd0, c4_ec_r[BIX]}), .b(q100_4[BIX]), .ci(1'b0), .s(k_m50_w), .co(u_k50_lo_nc[gua]));
		am_add #(.W(12)) u_u_c   (.a({4'd0, c4_ec_r[BIX]}), .b(q175_4[BIX]), .ci(1'b0), .s(u_w),     .co(u_u_lo_nc[gua]));
		assign u_a1_lo[gua]   = u_w;
		assign big_lo_cp[gua] = !zc4_r[BIX] && !k_m50_w[11];
		assign amt5_lo_w[gua] = big_lo_cp[gua] ? 7'd74 : u_w[6:0];
		if (gua == 0) assign u_a1_0 = u_w;
		if (gua == 24 || gua == 21) begin : g_st_pre
			localparam integer STIX = (gua == 24) ? 0 : 1;
			genvar gk_s;
			for (gk_s = 0; gk_s < 6; gk_s = gk_s + 1) begin : g_stk
				if (gk_s == 0)
					assign st_hi_lt_w[STIX][gk_s] = 1'b0;
				else
					assign st_hi_lt_w[STIX][gk_s] = (u_w[4:2] < gk_s[2:0]);
				assign st_hi_eq_w[STIX][gk_s] = (u_w[4:2] == gk_s[2:0]);
			end
		end
	end
	for (gua = 0; gua < 9; gua = gua + 1) begin : g_hi_cp
		localparam integer HIX = (gua * 8) / 9;
		wire [11:0] k_m50_w, u_w;
		am_add #(.W(12)) u_k50_h (.a({4'd0, c4_ec_r[HIX]}), .b(q100_4[HIX]), .ci(1'b0), .s(k_m50_w), .co(u_k50_hi_nc[gua]));
		am_add #(.W(12)) u_u_h   (.a({4'd0, c4_ec_r[HIX]}), .b(q175_4[HIX]), .ci(1'b0), .s(u_w),     .co(u_u_hi_nc[gua]));
		assign big_hi_cp[gua] = !zc4_r[HIX] && !k_m50_w[11];
		/* Parallel 1-hot decode (u[6:4]==0..4 & big_hi_cp -> depth <= 11 cmos3) */
		assign amt5_hi_w[gua][0] = !big_hi_cp[gua] && (u_w[6:4] == 3'd0);
		assign amt5_hi_w[gua][1] = !big_hi_cp[gua] && (u_w[6:4] == 3'd1);
		assign amt5_hi_w[gua][2] = !big_hi_cp[gua] && (u_w[6:4] == 3'd2);
		assign amt5_hi_w[gua][3] = !big_hi_cp[gua] && (u_w[6:4] == 3'd3);
		assign amt5_hi_w[gua][4] =  big_hi_cp[gua] || (u_w[6:4] == 3'd4);
	end
	endgenerate
	am_add #(.W(12)) u_ec2 (.a({4'd0, ec}), .b(12'd2), .ci(1'b0), .s(ec2), .co(u_ec2_nc));

	/* Speculative special result: [21:0] computed here; [31:22] muxed on registered mc_nz5 in R5->R6 (FO <= 12) */
	wire spec_a1 = nanp4 || ec_ff || infp4 || zp4;
	wire [31:22] sres_nz_hi, sres_z_hi;
	wire [21:0] sres_a1_lo;
	wire scf_lo0 = !nanp4_lo0 && !ec_ff_lo0 && !infp4_lo0 && zp4_lo0;
	wire scf_lo1 = !nanp4_lo1 && !ec_ff_lo1 && !infp4_lo1 && zp4_lo1;
	assign sres_a1_lo[7:0]   = (scf_lo0 && !zc4_r[5]) ? c4[7:0]   : 8'd0;
	assign sres_a1_lo[11:8]  = (scf_lo0 && !zc4_r[6]) ? c4[11:8]  : 4'd0;
	assign sres_a1_lo[15:12] = (scf_lo1 && !zc4_r[6]) ? c4[15:12] : 4'd0;
	assign sres_a1_lo[21:16] = (scf_lo1 && !zc4_r[7]) ? c4[21:16] : 6'd0;

	wire zcb_2 = zc4_r[7], zcb_3 = zc4_r[8];
	wire sqn_nz_2 = nanp4 || ec_ff_nz, sip_nz_2 = !sqn_nz_2 && infp4, scf_nz_2 = !sqn_nz_2 && !infp4 && zp4 && !zcb_2;
	wire sqn_nz_3 = nanp4 || ec_ff_nz, sip_nz_3 = !sqn_nz_3 && infp4, scf_nz_3 = !sqn_nz_3 && !infp4 && zp4 && !zcb_3;
	wire sz0_nz_3 = !sqn_nz_3 && !infp4 && zp4 && zcb_3;
	assign sres_nz_hi[23:22] = ({2{sqn_nz_2}} & 2'b11) | ({2{sip_nz_2}} & 2'b10) | ({2{scf_nz_2}} & c4[23:22]);
	assign sres_nz_hi[31:24] = ({8{sqn_nz_3}} & 8'h7F) | ({8{sip_nz_3}} & {sp4, 7'h7F}) |
	                           ({8{scf_nz_3}} & {sc, c4[30:24]}) | ({8{sz0_nz_3}} & {sp4 & sc4_r, 7'd0});

	wire sqn_z_2 = nanp4 || (infp4 && ec_ff_z && (sc4_r != sp4)), sip_z_2 = !sqn_z_2 && infp4;
	wire scf_z_2 = !sqn_z_2 && !infp4 && (ec_ff_z || (zp4 && !zcb_2));
	wire sqn_z_3 = nanp4 || (infp4 && ec_ff_z && (sc4_r != sp4)), sip_z_3 = !sqn_z_3 && infp4;
	wire scf_z_3 = !sqn_z_3 && !infp4 && (ec_ff_z || (zp4 && !zcb_3));
	wire sz0_z_3 = !sqn_z_3 && !infp4 && !ec_ff_z && zp4 && zcb_3;
	assign sres_z_hi[23:22] = ({2{sqn_z_2}} & 2'b11) | ({2{sip_z_2}} & 2'b10) | ({2{scf_z_2}} & c4[23:22]);
	assign sres_z_hi[31:24] = ({8{sqn_z_3}} & 8'h7F) | ({8{sip_z_3}} & {sp4, 7'h7F}) |
	                          ({8{scf_z_3}} & {sc, c4[30:24]}) | ({8{sz0_z_3}} & {sp4 & sc4_r, 7'd0});

	reg v5;
	(* extract_reset = "no" *) reg [TW-1:0] t5;
	(* extract_reset = "no", max_fanout = 16 *) reg [47:0] p5;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [7:0] big5_s;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [6:0] tiny5_s;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [4:0] amt5_hi_1h [0:17];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [4:0] amt5_lo [0:73];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [6:0] amt5_st [0:2];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [5:0] st_hi_lt5 [0:1], st_hi_eq5 [0:1];
	(* extract_reset = "no" *) reg [11:0] eb99_5, ec2_5;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [23:0] mc5_a, mc5_b, mc5_c, mc5_d;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [12:0] sc5_r, sp5_r, zc5_sub_r;
	(* extract_reset = "no" *) reg spec5;
	(* extract_reset = "no" *) reg [21:0] sres5_lo;
	(* extract_reset = "no" *) reg [31:22] sres_nz5_hi, sres_z5_hi;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg mc_nz5_a, mc_nz5_b;
	integer j_fma;
	always @(posedge clk) begin
		p5 <= p_prod4;
		big5_s  <= {8{big_a1}};
		tiny5_s <= {7{u_a1_0[11]}};
		for (j_fma = 0; j_fma < 18; j_fma = j_fma + 1)
			amt5_hi_1h[j_fma] <= amt5_hi_w[j_fma >> 1];
		for (j_fma = 0; j_fma < 74; j_fma = j_fma + 1)
			amt5_lo[j_fma] <= {amt5_lo_w[j_fma / 3][0], amt5_lo_w[j_fma / 3][3:0]};
		amt5_st[0] <= amt5_lo_w[24];
		amt5_st[1] <= amt5_lo_w[21];
		amt5_st[2] <= amt5_lo_w[18];
		st_hi_lt5[0] <= st_hi_lt_w[0]; st_hi_lt5[1] <= st_hi_lt_w[1];
		st_hi_eq5[0] <= st_hi_eq_w[0]; st_hi_eq5[1] <= st_hi_eq_w[1];
		eb99_5 <= eb99_4;
		ec2_5 <= ec2;
		mc5_a[11:0]  <= (zc4_r[2] || u_a1_lo[0][11]) ? 12'd0 : c4[11:0];
		mc5_a[23:12] <= (zc4_r[2] || u_a1_lo[0][11]) ? 12'd0 : {1'b1, c4[22:12]};
		mc5_b[11:0]  <= (zc4_r[3] || u_a1_lo[1][11]) ? 12'd0 : c4[11:0];
		mc5_b[23:12] <= (zc4_r[3] || u_a1_lo[1][11]) ? 12'd0 : {1'b1, c4[22:12]};
		mc5_c[11:0]  <= (zc4_r[3] || u_a1_lo[2][11]) ? 12'd0 : c4[11:0];
		mc5_c[23:12] <= (zc4_r[3] || u_a1_lo[2][11]) ? 12'd0 : {1'b1, c4[22:12]};
		mc5_d[11:0]  <= (zc4_r[4] || u_a1_lo[3][11]) ? 12'd0 : c4[11:0];
		mc5_d[23:12] <= (zc4_r[4] || u_a1_lo[3][11]) ? 12'd0 : {1'b1, c4[22:12]};
		sc5_r     <= {13{sc4_r}};
		sp5_r     <= {13{sp4}};
		zc5_sub_r <= {13{zc}};
		spec5 <= spec_a1;
		sres5_lo <= sres_a1_lo;
		sres_nz5_hi <= sres_nz_hi;
		sres_z5_hi  <= sres_z_hi;
		mc_nz5_a <= mc_nz;
		mc_nz5_b <= mc_nz;
		t5 <= t4;
	end

	/* ---- A2: the window (P's LSB at bit 2): 2-stage 9x 8b sliced shifter + pre-invert cw_a2 ---- */
	wire big = big5_s[6];
	wire [103:0] mc5_ext_a = {80'd0, mc5_a};
	wire [103:0] mc5_ext_b = {80'd0, mc5_b};
	wire [103:0] mc5_ext_c = {80'd0, mc5_c};
	wire [73:0] csh_hi;
	genvar gw, gs2;
	generate
	/* 9 chunks covering csh[97:24] -> total 74 bits (last chunk 10 bits, others 8 bits).
	 * Coarse shift 1-hot amt5_hi_1h[4:0] (by 16) feeds fine window [base-15 : base+hi]. */
	for (gw = 0; gw < 9; gw = gw + 1) begin : g_csh
		localparam integer BASE = 24 + gw * 8;
		localparam integer CW = (gw == 8) ? 10 : 8;
		wire [CW+14:0] c_win;
		for (gs2 = 0; gs2 < CW + 15; gs2 = gs2 + 1) begin : g_cw
			localparam integer SRC_B = BASE - 15 + gs2;
			wire [4:0] ahi1h = amt5_hi_1h[gw*2 + (gs2 >= 12 ? 1 : 0)];
			wire [4:0] s_in = {
				(SRC_B >= 64) ? ((gw < 3) ? mc5_ext_a[SRC_B >= 64 ? SRC_B - 64 : 0] : (gw < 6) ? mc5_ext_b[SRC_B >= 64 ? SRC_B - 64 : 0] : mc5_ext_c[SRC_B >= 64 ? SRC_B - 64 : 0]) : 1'b0,
				(SRC_B >= 48) ? ((gw < 3) ? mc5_ext_a[SRC_B >= 48 ? SRC_B - 48 : 0] : (gw < 6) ? mc5_ext_b[SRC_B >= 48 ? SRC_B - 48 : 0] : mc5_ext_c[SRC_B >= 48 ? SRC_B - 48 : 0]) : 1'b0,
				(SRC_B >= 32) ? ((gw < 3) ? mc5_ext_a[SRC_B >= 32 ? SRC_B - 32 : 0] : (gw < 6) ? mc5_ext_b[SRC_B >= 32 ? SRC_B - 32 : 0] : mc5_ext_c[SRC_B >= 32 ? SRC_B - 32 : 0]) : 1'b0,
				(SRC_B >= 16) ? ((gw < 3) ? mc5_ext_a[SRC_B >= 16 ? SRC_B - 16 : 0] : (gw < 6) ? mc5_ext_b[SRC_B >= 16 ? SRC_B - 16 : 0] : mc5_ext_c[SRC_B >= 16 ? SRC_B - 16 : 0]) : 1'b0,
				                ((gw < 3) ? mc5_ext_a[SRC_B]      : (gw < 6) ? mc5_ext_b[SRC_B]      : mc5_ext_c[SRC_B])
			};
			assign c_win[gs2] = |(ahi1h & s_in);
		end
		for (gs2 = 0; gs2 < CW; gs2 = gs2 + 1) begin : g_fw
			wire [4:0] alo = amt5_lo[gw*8 + gs2];
			wire [7:0] f_l1 = {
				alo[4] ? c_win[gs2 + 15 - 15] : c_win[gs2 + 15 - 14],
				alo[4] ? c_win[gs2 + 15 - 13] : c_win[gs2 + 15 - 12],
				alo[4] ? c_win[gs2 + 15 - 11] : c_win[gs2 + 15 - 10],
				alo[4] ? c_win[gs2 + 15 - 9]  : c_win[gs2 + 15 - 8],
				alo[0] ? c_win[gs2 + 15 - 7]  : c_win[gs2 + 15 - 6],
				alo[0] ? c_win[gs2 + 15 - 5]  : c_win[gs2 + 15 - 4],
				alo[0] ? c_win[gs2 + 15 - 3]  : c_win[gs2 + 15 - 2],
				alo[0] ? c_win[gs2 + 15 - 1]  : c_win[gs2 + 15 - 0]
			};
			wire [3:0] f_l2 = alo[1] ? {f_l1[7], f_l1[5], f_l1[3], f_l1[1]} :
			                           {f_l1[6], f_l1[4], f_l1[2], f_l1[0]};
			wire [1:0] f_l3 = alo[2] ? {f_l2[3], f_l2[1]} : {f_l2[2], f_l2[0]};
			assign csh_hi[gw*8 + gs2] = alo[3] ? f_l3[1] : f_l3[0];
		end
	end
	endgenerate

	/* Fast sticky bit of csh[23:0] using pre-decoded st_hi_lt5/st_hi_eq5 (<= 3 FO4 comparator) */
	wire [23:0] st_bit;
	genvar gb;
	generate
	for (gb = 0; gb < 24; gb = gb + 1) begin : g_st_a2
		localparam [4:0] MAX_AMT = 5'd23 - gb[4:0];
		localparam [2:0] MAX_HI  = MAX_AMT[4:2];
		localparam [1:0] MAX_LO  = MAX_AMT[1:0];
		localparam integer SBIN  = (gb >= 12) ? 1 : 0;
		assign st_bit[gb] = mc5_d[gb] && (st_hi_lt5[SBIN][MAX_HI] ||
			(st_hi_eq5[SBIN][MAX_HI] && ((MAX_LO == 2'd3) ? 1'b1 : (amt5_st[SBIN][1:0] <= MAX_LO))));
	end
	endgenerate
	wire [3:0] st_grp = {
		|st_bit[23:18], |st_bit[17:12], |st_bit[11:6], |st_bit[5:0]
	};
	wire csh_st_ok = (amt5_st[2][6:5] == 2'b00);
	wire csh_st    = csh_st_ok && (|st_grp);
	wire cw_st_lo  = csh_st_ok && (st_grp[1] || st_grp[0]);
	wire cw_st_hi  = csh_st_ok && (st_grp[3] || st_grp[2]);
	wire cw_pre_st = !zc5_sub_r[0] && tiny5_s[0];
	wire cw_a2_b0  = cw_pre_st || cw_st_lo || cw_st_hi;

	/* Since mc5_a..d = 0 when zc || tiny, cw_raw[76:1] is already 0 when zc || tiny! */
	wire [76:0] cw_raw = {2'b00, csh_hi, csh_st};
	wire [49:0] pw_raw = {p5, 2'b00};
	wire [76:0] cw_a2 = {cw_raw[76:1], cw_a2_b0};
	wire [49:0] pw_a2;
	assign pw_a2[12:0]  = big5_s[0] ? 13'd1 : pw_raw[12:0];
	assign pw_a2[25:13] = big5_s[1] ? 13'd0 : pw_raw[25:13];
	assign pw_a2[38:26] = big5_s[2] ? 13'd0 : pw_raw[38:26];
	assign pw_a2[49:39] = big5_s[3] ? 11'd0 : pw_raw[49:39];

	reg v6;
	(* extract_reset = "no" *) reg [TW-1:0] t6;
	(* extract_reset = "no" *) reg [49:0] pw6;
	(* extract_reset = "no" *) reg [76:0] cw6, cw6_pc;
	(* extract_reset = "no" *) reg [2:0] sub6;
	(* extract_reset = "no" *) reg sp6, sc6, spec6;
	(* extract_reset = "no" *) reg [11:0] eb6;
	(* extract_reset = "no" *) reg [31:0] sres6;
	wire [12:0] sub_a2_r;
	generate
	for (gw = 0; gw < 13; gw = gw + 1) begin : g_sub_a2
		assign sub_a2_r[gw] = !zc5_sub_r[gw] && (sp5_r[gw] != sc5_r[gw]);
	end
	endgenerate
	always @(posedge clk) begin
		pw6 <= pw_a2;
		cw6 <= cw_a2;
		cw6_pc[0]   <= sub_a2_r[0] ? !cw_a2_b0      : cw_a2_b0;
		cw6_pc[5:1] <= sub_a2_r[0] ? ~cw_a2[5:1]    : cw_a2[5:1];
		for (j_fma = 1; j_fma < 12; j_fma = j_fma + 1)
			cw6_pc[j_fma*6 +: 6] <= sub_a2_r[j_fma] ? ~cw_a2[j_fma*6 +: 6] : cw_a2[j_fma*6 +: 6];
		cw6_pc[76:72] <= sub_a2_r[12] ? ~cw_a2[76:72] : cw_a2[76:72];
		sub6 <= {sub_a2_r[2], sub_a2_r[1], sub_a2_r[0]};
		sp6 <= sp5_r[12];
		sc6 <= sc5_r[12];
		eb6 <= {big5_s[7] ? ec2_5[11:6] : eb99_5[11:6], big5_s[6] ? ec2_5[5:0] : eb99_5[5:0]};
		spec6 <= spec5;
		sres6 <= {mc_nz5_b ? sres_nz5_hi[31:28] : sres_z5_hi[31:28],
		          mc_nz5_a ? sres_nz5_hi[27:22] : sres_z5_hi[27:22],
		          sres5_lo};
		t6 <= t5;
	end

	/* ---- B: P + C, or |P - C| (16x 3b Kogge-Stone [47:0] + split [76:48], <= 12 cmos3, FO <= 12) ---- */
	wire [76:0] s1, s2;
	wire [2:0] s1_b0 [0:15], s1_b1 [0:15], s2_b0 [0:15], s2_b1 [0:15];
	wire [15:0] c1_g0, c1_p0, b2_g0, b2_p0;
	wire [15:0] u_pc_nc0, u_pc_nc1, u_cp_nc0, u_cp_nc1;
	genvar gb3;
	generate
	for (gb3 = 0; gb3 < 16; gb3 = gb3 + 1) begin : g_pc_cp
		wire [2:0] pa_s = pw6[gb3*3 +: 3];
		wire [2:0] pc_s = cw6_pc[gb3*3 +: 3];
		wire [2:0] ca_s = cw6[gb3*3 +: 3];
		/* 3b fast block generate/propagate (<= 3 cmos3) */
		wire [2:0] pt1 = pa_s | pc_s, pg1 = pa_s & pc_s;
		wire p3_1 = &pt1;
		wire g3_1 = pg1[2] | (pt1[2] & (pg1[1] | (pt1[1] & pg1[0])));

		wire [2:0] bp2 = ~ca_s | pa_s, bg2 = ~ca_s & pa_s;
		wire p3_2 = &bp2;
		wire g3_2 = bg2[2] | (bp2[2] & (bg2[1] | (bp2[1] & bg2[0])));

		if (gb3 == 0) begin : g_b0
			am_add #(.W(3)) u_pc_0 (.a(pa_s), .b(pc_s), .ci(sub6[0]), .s(s1_b0[0]), .co(u_pc_nc0[0]));
			am_sub #(.W(3)) u_cp_0 (.a(ca_s), .b(pa_s), .bi(1'b0),    .d(s2_b0[0]), .bo(u_cp_nc0[0]));
			assign u_pc_nc1[0] = 1'b0; assign u_cp_nc1[0] = 1'b0;
			assign c1_g0[0] = g3_1 | (p3_1 & sub6[0]);
			assign b2_g0[0] = g3_2;
			assign c1_p0[0] = 1'b0;
			assign b2_p0[0] = 1'b0;
			assign s1_b1[0] = 3'd0;
			assign s2_b1[0] = 3'd0;
		end else begin : g_bk
			am_add #(.W(3)) u_pc_k0 (.a(pa_s), .b(pc_s), .ci(1'b0), .s(s1_b0[gb3]), .co(u_pc_nc0[gb3]));
			am_add #(.W(3)) u_pc_k1 (.a(pa_s), .b(pc_s), .ci(1'b1), .s(s1_b1[gb3]), .co(u_pc_nc1[gb3]));
			am_sub #(.W(3)) u_cp_k0 (.a(ca_s), .b(pa_s), .bi(1'b0), .d(s2_b0[gb3]), .bo(u_cp_nc0[gb3]));
			am_sub #(.W(3)) u_cp_k1 (.a(ca_s), .b(pa_s), .bi(1'b1), .d(s2_b1[gb3]), .bo(u_cp_nc1[gb3]));
			assign c1_g0[gb3] = g3_1;
			assign c1_p0[gb3] = p3_1;
			assign b2_g0[gb3] = g3_2;
			assign b2_p0[gb3] = p3_2;
		end
	end
	endgenerate

	/* Upper [76:48] speculative block sum/diff + separate tail carries (c48, c54, c66 / b48, b54, b66) */
	wire [5:0] s1_b0_8, s1_b1_8, s2_b0_8, s2_b1_8;
	wire c54_0, c54_1, b54_0, b54_1;
	wire [11:0] s1_top0_p1, s2_top0_m1;
	wire [10:0] s1_top1_p1, s2_top1_m1;
	wire u_pc_t0_nc, u_pc_t1_nc, u_cp_t0_nc, u_cp_t1_nc;
	am_add #(.W(6))  u_pc_8_0  (.a({4'd0, pw6[49:48]}), .b(cw6_pc[53:48]), .ci(1'b0), .s(s1_b0_8), .co(c54_0));
	am_add #(.W(6))  u_pc_8_1  (.a({4'd0, pw6[49:48]}), .b(cw6_pc[53:48]), .ci(1'b1), .s(s1_b1_8), .co(c54_1));
	am_add #(.W(12)) u_pc_top0 (.a(cw6_pc[65:54]), .b(12'd0), .ci(1'b1), .s(s1_top0_p1), .co(u_pc_t0_nc));
	am_add #(.W(11)) u_pc_top1 (.a(cw6_pc[76:66]), .b(11'd0), .ci(1'b1), .s(s1_top1_p1), .co(u_pc_t1_nc));

	am_sub #(.W(6))  u_cp_8_0  (.a(cw6[53:48]), .b({4'd0, pw6[49:48]}), .bi(1'b0), .d(s2_b0_8), .bo(b54_0));
	am_sub #(.W(6))  u_cp_8_1  (.a(cw6[53:48]), .b({4'd0, pw6[49:48]}), .bi(1'b1), .d(s2_b1_8), .bo(b54_1));
	am_sub #(.W(12)) u_cp_top0 (.a(cw6[65:54]), .b(12'd0), .bi(1'b1), .d(s2_top0_m1), .bo(u_cp_t0_nc));
	am_sub #(.W(11)) u_cp_top1 (.a(cw6[76:66]), .b(11'd0), .bi(1'b1), .d(s2_top1_m1), .bo(u_cp_t1_nc));

	wire c1_p53_48 = (&cw6_pc[53:50]) && (&(pw6[49:48] | cw6_pc[49:48]));
	wire c1_p65_54 = &cw6_pc[65:54];
	wire c1_g15_54 = c54_0 | (c1_p53_48 & c1_g0[15]);
	wire c1_p15_54 = c1_p53_48 & c1_p0[15];
	wire c1_g15_66 = (c1_p65_54 & c54_0) | ((c1_p65_54 & c1_p53_48) & c1_g0[15]);
	wire c1_p15_66 = (c1_p65_54 & c1_p53_48) & c1_p0[15];

	wire b2_p65_54 = (cw6[65:54] == 12'd0);
	wire b2_g15_54 = b54_0 | (b54_1 & b2_g0[15]);
	wire b2_p15_54 = b54_1 & b2_p0[15];
	wire b2_g15_66 = (b2_p65_54 & b54_0) | ((b2_p65_54 & b54_1) & b2_g0[15]);
	wire b2_p15_66 = (b2_p65_54 & b54_1) & b2_p0[15];

	/* 4-stage Kogge-Stone prefix for [47:0] (c[1..15], c48) + independent c54, c66 tracks */
	wire [15:0] c1_g1, c1_p1, c1_g2, c1_p2, c1_g3, c1_p3, c1_g4;
	wire [15:0] b2_g1, b2_p1, b2_g2, b2_p2, b2_g3, b2_p3, b2_g4;
	generate
	for (gb3 = 0; gb3 < 16; gb3 = gb3 + 1) begin : g_ks
		if (gb3 < 1) begin : g_s1_0
			assign c1_g1[gb3] = c1_g0[gb3]; assign c1_p1[gb3] = c1_p0[gb3];
			assign b2_g1[gb3] = b2_g0[gb3]; assign b2_p1[gb3] = b2_p0[gb3];
		end else begin : g_s1_k
			assign c1_g1[gb3] = c1_g0[gb3] | (c1_p0[gb3] & c1_g0[gb3-1]);
			assign c1_p1[gb3] = c1_p0[gb3] & c1_p0[gb3-1];
			assign b2_g1[gb3] = b2_g0[gb3] | (b2_p0[gb3] & b2_g0[gb3-1]);
			assign b2_p1[gb3] = b2_p0[gb3] & b2_p0[gb3-1];
		end
		if (gb3 < 2) begin : g_s2_0
			assign c1_g2[gb3] = c1_g1[gb3]; assign c1_p2[gb3] = c1_p1[gb3];
			assign b2_g2[gb3] = b2_g1[gb3]; assign b2_p2[gb3] = b2_p1[gb3];
		end else begin : g_s2_k
			assign c1_g2[gb3] = c1_g1[gb3] | (c1_p1[gb3] & c1_g1[gb3-2]);
			assign c1_p2[gb3] = c1_p1[gb3] & c1_p1[gb3-2];
			assign b2_g2[gb3] = b2_g1[gb3] | (b2_p1[gb3] & b2_g1[gb3-2]);
			assign b2_p2[gb3] = b2_p1[gb3] & b2_p1[gb3-2];
		end
		if (gb3 < 4) begin : g_s3_0
			assign c1_g3[gb3] = c1_g2[gb3]; assign c1_p3[gb3] = c1_p2[gb3];
			assign b2_g3[gb3] = b2_g2[gb3]; assign b2_p3[gb3] = b2_p2[gb3];
		end else begin : g_s3_k
			assign c1_g3[gb3] = c1_g2[gb3] | (c1_p2[gb3] & c1_g2[gb3-4]);
			assign c1_p3[gb3] = c1_p2[gb3] & c1_p2[gb3-4];
			assign b2_g3[gb3] = b2_g2[gb3] | (b2_p2[gb3] & b2_g2[gb3-4]);
			assign b2_p3[gb3] = b2_p2[gb3] & b2_p2[gb3-4];
		end
		if (gb3 < 8) begin : g_s4_0
			assign c1_g4[gb3] = c1_g3[gb3];
			assign b2_g4[gb3] = b2_g3[gb3];
		end else begin : g_s4_k
			assign c1_g4[gb3] = c1_g3[gb3] | (c1_p3[gb3] & c1_g3[gb3-8]);
			assign b2_g4[gb3] = b2_g3[gb3] | (b2_p3[gb3] & b2_g3[gb3-8]);
		end
	end
	endgenerate

	wire c1_g54_1 = c1_g15_54 | (c1_p15_54 & c1_g0[14]), c1_p54_1 = c1_p15_54 & c1_p0[14];
	wire c1_g54_2 = c1_g54_1  | (c1_p54_1  & c1_g1[13]), c1_p54_2 = c1_p54_1  & c1_p1[13];
	wire c1_g54_3 = c1_g54_2  | (c1_p54_2  & c1_g2[11]), c1_p54_3 = c1_p54_2  & c1_p2[11];
	wire c54      = c1_g54_3  | (c1_p54_3  & c1_g3[7]);

	wire c1_g66_1 = c1_g15_66 | (c1_p15_66 & c1_g0[14]), c1_p66_1 = c1_p15_66 & c1_p0[14];
	wire c1_g66_2 = c1_g66_1  | (c1_p66_1  & c1_g1[13]), c1_p66_2 = c1_p66_1  & c1_p1[13];
	wire c1_g66_3 = c1_g66_2  | (c1_p66_2  & c1_g2[11]), c1_p66_3 = c1_p66_2  & c1_p2[11];
	wire c66      = c1_g66_3  | (c1_p66_3  & c1_g3[7]);

	wire b2_g54_1 = b2_g15_54 | (b2_p15_54 & b2_g0[14]), b2_p54_1 = b2_p15_54 & b2_p0[14];
	wire b2_g54_2 = b2_g54_1  | (b2_p54_1  & b2_g1[13]), b2_p54_2 = b2_p54_1  & b2_p1[13];
	wire b2_g54_3 = b2_g54_2  | (b2_p54_2  & b2_g2[11]), b2_p54_3 = b2_p54_2  & b2_p2[11];
	wire b54      = b2_g54_3  | (b2_p54_3  & b2_g3[7]);

	wire b2_g66_1 = b2_g15_66 | (b2_p15_66 & b2_g0[14]), b2_p66_1 = b2_p15_66 & b2_p0[14];
	wire b2_g66_2 = b2_g66_1  | (b2_p66_1  & b2_g1[13]), b2_p66_2 = b2_p66_1  & b2_p1[13];
	wire b2_g66_3 = b2_g66_2  | (b2_p66_2  & b2_g2[11]), b2_p66_3 = b2_p66_2  & b2_p2[11];
	wire b66      = b2_g66_3  | (b2_p66_3  & b2_g3[7]);

	assign s1[2:0] = s1_b0[0];
	assign s2[2:0] = s2_b0[0];
	generate
	for (gb3 = 1; gb3 < 16; gb3 = gb3 + 1) begin : g_s_mux
		assign s1[gb3*3 +: 3] = c1_g4[gb3-1] ? s1_b1[gb3] : s1_b0[gb3];
		assign s2[gb3*3 +: 3] = b2_g4[gb3-1] ? s2_b1[gb3] : s2_b0[gb3];
	end
	endgenerate

	wire c48 = c1_g4[15];
	wire b48 = b2_g4[15];
	assign s1[53:48] = c48 ? s1_b1_8    : s1_b0_8;
	assign s1[65:54] = c54 ? s1_top0_p1 : cw6_pc[65:54];
	assign s1[76:66] = c66 ? s1_top1_p1 : cw6_pc[76:66];
	assign s2[53:48] = b48 ? s2_b1_8    : s2_b0_8;
	assign s2[65:54] = b54 ? s2_top0_m1 : cw6[65:54];
	assign s2[76:66] = b66 ? s2_top1_m1 : cw6[76:66];

	wire co1_top_and = &cw6_pc[76:66];
	wire co1   = c66 && co1_top_and;
	wire co1_b = c66 && co1_top_and;
	wire u_cp_nc = b66 && (cw6[76:66] == 11'd0);

	wire neg_b_a = sub6[1] && !co1;
	wire neg_b_b = sub6[2] && !co1_b;

	reg v7;
	(* extract_reset = "no" *) reg [TW-1:0] t7;
	(* extract_reset = "no" *) reg [76:0] s1_7, s2_7;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [27:0] neg7_s;
	(* extract_reset = "no" *) reg sr7, spec7;
	(* extract_reset = "no" *) reg [11:0] eb7;
	(* extract_reset = "no" *) reg [31:0] sres7;
	always @(posedge clk) begin
		s1_7 <= s1;
		s2_7 <= s2;
		neg7_s[13:0]  <= {14{neg_b_a}};
		neg7_s[27:14] <= {14{neg_b_b}};
		sr7 <= neg_b_a ? sc6 : sp6;
		eb7 <= eb6;
		spec7 <= spec6;
		sres7 <= sres6;
		t7 <= t6;
	end

	/* ---- C1: the magnitude, its leading zeros (4-level 6-input-bounded LZC <= 4 LUTs) ---- */
	wire [76:0] sum7 = {
		neg7_s[12] ? s2_7[76:72] : s1_7[76:72],
		neg7_s[11] ? s2_7[71:66] : s1_7[71:66],
		neg7_s[10] ? s2_7[65:60] : s1_7[65:60],
		neg7_s[9]  ? s2_7[59:54] : s1_7[59:54],
		neg7_s[8]  ? s2_7[53:48] : s1_7[53:48],
		neg7_s[7]  ? s2_7[47:42] : s1_7[47:42],
		neg7_s[6]  ? s2_7[41:36] : s1_7[41:36],
		neg7_s[5]  ? s2_7[35:30] : s1_7[35:30],
		neg7_s[4]  ? s2_7[29:24] : s1_7[29:24],
		neg7_s[3]  ? s2_7[23:18] : s1_7[23:18],
		neg7_s[2]  ? s2_7[17:12] : s1_7[17:12],
		neg7_s[1]  ? s2_7[11:6]  : s1_7[11:6],
		neg7_s[0]  ? s2_7[5:0]   : s1_7[5:0]
	};

	/* Level 1: 6-input LUTs on 6-bit slices of s1_7 and s2_7 + direct 1-hot [6:4] */
	wire [5:0] sz1_hi, sz2_hi;
	wire [6:0] sp1_hi [0:5], sp2_hi [0:5], sp1_lo [0:5], sp2_lo [0:5];
	wire [4:0] sp1_hi_1h [0:5], sp2_hi_1h [0:5], sp1_lo_1h [0:5], sp2_lo_1h [0:5];
	wire [5:1] u1_lo, u2_lo, wm_lo;

	genvar gp;
	generate
	for (gp = 0; gp < 6; gp = gp + 1) begin : g_lzc_l1
		localparam [6:0] HI_BASE = 7'd65 - 7'd13 * gp[6:0];
		localparam [6:0] LO_BASE = 7'd71 - 7'd13 * gp[6:0];
		localparam [6:0] H_V0 = HI_BASE + 7'd0, H_V1 = HI_BASE + 7'd1, H_V2 = HI_BASE + 7'd2;
		localparam [6:0] H_V3 = HI_BASE + 7'd3, H_V4 = HI_BASE + 7'd4, H_V5 = HI_BASE + 7'd5;
		localparam [4:0] H_1H0 = 5'd1 << H_V0[6:4], H_1H1 = 5'd1 << H_V1[6:4], H_1H2 = 5'd1 << H_V2[6:4];
		localparam [4:0] H_1H3 = 5'd1 << H_V3[6:4], H_1H4 = 5'd1 << H_V4[6:4], H_1H5 = 5'd1 << H_V5[6:4];
		wire [5:0] w1_hi = s1_7[13*gp + 6 +: 6];
		wire [5:0] w2_hi = s2_7[13*gp + 6 +: 6];
		wire [5:0] w1_lo = s1_7[13*gp +: 6];
		wire [5:0] w2_lo = s2_7[13*gp +: 6];

		assign sz1_hi[gp] = |w1_hi;
		assign sz2_hi[gp] = |w2_hi;
		/* Parallel 1-hot priority OR for 6-bit slice leading zeros (<= 3 cmos3) */
		wire [5:0] oh1_hi = {w1_hi[5], !w1_hi[5]&w1_hi[4], !(|w1_hi[5:4])&w1_hi[3],
		                     !(|w1_hi[5:3])&w1_hi[2], !(|w1_hi[5:2])&w1_hi[1], !(|w1_hi[5:1])};
		wire [5:0] oh2_hi = {w2_hi[5], !w2_hi[5]&w2_hi[4], !(|w2_hi[5:4])&w2_hi[3],
		                     !(|w2_hi[5:3])&w2_hi[2], !(|w2_hi[5:2])&w2_hi[1], !(|w2_hi[5:1])};
		assign sp1_hi[gp] = ({7{oh1_hi[5]}} & H_V0) | ({7{oh1_hi[4]}} & H_V1) |
		                    ({7{oh1_hi[3]}} & H_V2) | ({7{oh1_hi[2]}} & H_V3) |
		                    ({7{oh1_hi[1]}} & H_V4) | ({7{oh1_hi[0]}} & H_V5);
		assign sp2_hi[gp] = ({7{oh2_hi[5]}} & H_V0) | ({7{oh2_hi[4]}} & H_V1) |
		                    ({7{oh2_hi[3]}} & H_V2) | ({7{oh2_hi[2]}} & H_V3) |
		                    ({7{oh2_hi[1]}} & H_V4) | ({7{oh2_hi[0]}} & H_V5);
		assign sp1_hi_1h[gp] = ({5{oh1_hi[5]}} & H_1H0) | ({5{oh1_hi[4]}} & H_1H1) |
		                       ({5{oh1_hi[3]}} & H_1H2) | ({5{oh1_hi[2]}} & H_1H3) |
		                       ({5{oh1_hi[1]}} & H_1H4) | ({5{oh1_hi[0]}} & H_1H5);
		assign sp2_hi_1h[gp] = ({5{oh2_hi[5]}} & H_1H0) | ({5{oh2_hi[4]}} & H_1H1) |
		                       ({5{oh2_hi[3]}} & H_1H2) | ({5{oh2_hi[2]}} & H_1H3) |
		                       ({5{oh2_hi[1]}} & H_1H4) | ({5{oh2_hi[0]}} & H_1H5);
		if (gp == 0) begin : g_p0
			wire [5:0] oh1_lo = {w1_lo[5], !w1_lo[5]&w1_lo[4], !(|w1_lo[5:4])&w1_lo[3],
			                     !(|w1_lo[5:3])&w1_lo[2], !(|w1_lo[5:2])&w1_lo[1], !(|w1_lo[5:1])};
			wire [5:0] oh2_lo = {w2_lo[5], !w2_lo[5]&w2_lo[4], !(|w2_lo[5:4])&w2_lo[3],
			                     !(|w2_lo[5:3])&w2_lo[2], !(|w2_lo[5:2])&w2_lo[1], !(|w2_lo[5:1])};
			assign sp1_lo[gp] = ({7{oh1_lo[5]}} & 7'd71) | ({7{oh1_lo[4]}} & 7'd72) |
			                    ({7{oh1_lo[3]}} & 7'd73) | ({7{oh1_lo[2]}} & 7'd74) |
			                    ({7{oh1_lo[1]}} & 7'd75) | ({7{oh1_lo[0]}} & 7'd76);
			assign sp2_lo[gp] = ({7{oh2_lo[5]}} & 7'd71) | ({7{oh2_lo[4]}} & 7'd72) |
			                    ({7{oh2_lo[3]}} & 7'd73) | ({7{oh2_lo[2]}} & 7'd74) |
			                    ({7{oh2_lo[1]}} & 7'd75) | ({7{oh2_lo[0]}} & 7'd76);
			assign sp1_lo_1h[gp] = 5'b10000;
			assign sp2_lo_1h[gp] = 5'b10000;
		end else begin : g_p1_5
			localparam [6:0] L_V0 = LO_BASE + 7'd0, L_V1 = LO_BASE + 7'd1, L_V2 = LO_BASE + 7'd2, L_V3 = LO_BASE + 7'd3;
			localparam [6:0] L_V4 = LO_BASE + 7'd4, L_V5 = LO_BASE + 7'd5, L_V6 = LO_BASE + 7'd6;
			localparam [4:0] L_1H0 = 5'd1 << L_V0[6:4], L_1H1 = 5'd1 << L_V1[6:4], L_1H2 = 5'd1 << L_V2[6:4], L_1H3 = 5'd1 << L_V3[6:4];
			localparam [4:0] L_1H4 = 5'd1 << L_V4[6:4], L_1H5 = 5'd1 << L_V5[6:4], L_1H6 = 5'd1 << L_V6[6:4];
			wire [6:0] oh1_lo = {w1_lo[5], !w1_lo[5]&w1_lo[4], !(|w1_lo[5:4])&w1_lo[3],
			                     !(|w1_lo[5:3])&w1_lo[2], !(|w1_lo[5:2])&w1_lo[1],
			                     !(|w1_lo[5:1])&w1_lo[0], !(|w1_lo[5:0])};
			wire [6:0] oh2_lo = {w2_lo[5], !w2_lo[5]&w2_lo[4], !(|w2_lo[5:4])&w2_lo[3],
			                     !(|w2_lo[5:3])&w2_lo[2], !(|w2_lo[5:2])&w2_lo[1],
			                     !(|w2_lo[5:1])&w2_lo[0], !(|w2_lo[5:0])};
			assign sp1_lo[gp] = ({7{oh1_lo[6]}} & L_V0) | ({7{oh1_lo[5]}} & L_V1) |
			                    ({7{oh1_lo[4]}} & L_V2) | ({7{oh1_lo[3]}} & L_V3) |
			                    ({7{oh1_lo[2]}} & L_V4) | ({7{oh1_lo[1]}} & L_V5) |
			                    ({7{oh1_lo[0]}} & L_V6);
			assign sp2_lo[gp] = ({7{oh2_lo[6]}} & L_V0) | ({7{oh2_lo[5]}} & L_V1) |
			                    ({7{oh2_lo[4]}} & L_V2) | ({7{oh2_lo[3]}} & L_V3) |
			                    ({7{oh2_lo[2]}} & L_V4) | ({7{oh2_lo[1]}} & L_V5) |
			                    ({7{oh2_lo[0]}} & L_V6);
			assign sp1_lo_1h[gp] = ({5{oh1_lo[6]}} & L_1H0) | ({5{oh1_lo[5]}} & L_1H1) |
			                       ({5{oh1_lo[4]}} & L_1H2) | ({5{oh1_lo[3]}} & L_1H3) |
			                       ({5{oh1_lo[2]}} & L_1H4) | ({5{oh1_lo[1]}} & L_1H5) |
			                       ({5{oh1_lo[0]}} & L_1H6);
			assign sp2_lo_1h[gp] = ({5{oh2_lo[6]}} & L_1H0) | ({5{oh2_lo[5]}} & L_1H1) |
			                       ({5{oh2_lo[4]}} & L_1H2) | ({5{oh2_lo[3]}} & L_1H3) |
			                       ({5{oh2_lo[2]}} & L_1H4) | ({5{oh2_lo[1]}} & L_1H5) |
			                       ({5{oh2_lo[0]}} & L_1H6);
			assign u1_lo[gp] = |s1_7[13*gp - 1 +: 6];
			assign u2_lo[gp] = |s2_7[13*gp - 1 +: 6];
			assign wm_lo[gp] = neg7_s[12 + gp] ? s2_7[13*gp + 5] : s1_7[13*gp + 5];
		end
	end
	endgenerate

	/* Level 2: 3-input pair position and 6-input pair non-zero */
	wire [6:0] pp1 [0:5], pp2 [0:5];
	wire [4:0] pp1_1h [0:5], pp2_1h [0:5];
	wire [5:1] pz_m, pz_m_f;
	wire [5:1] wm_lo_f;
	generate
	for (gp = 0; gp < 6; gp = gp + 1) begin : g_lzc_l2
		assign pp1[gp]    = sz1_hi[gp] ? sp1_hi[gp]    : sp1_lo[gp];
		assign pp2[gp]    = sz2_hi[gp] ? sp2_hi[gp]    : sp2_lo[gp];
		assign pp1_1h[gp] = sz1_hi[gp] ? sp1_hi_1h[gp] : sp1_lo_1h[gp];
		assign pp2_1h[gp] = sz2_hi[gp] ? sp2_hi_1h[gp] : sp2_lo_1h[gp];
		if (gp >= 1) begin : g_pz
			assign pz_m[gp] = wm_lo[gp] | (neg7_s[12 + gp] ? (sz2_hi[gp] | u2_lo[gp]) : (sz1_hi[gp] | u1_lo[gp]));
			assign wm_lo_f[gp] = neg7_s[18 + gp] ? s2_7[13*gp + 5] : s1_7[13*gp + 5];
			assign pz_m_f[gp] = wm_lo_f[gp] | (neg7_s[18 + gp] ? (sz2_hi[gp] | u2_lo[gp]) : (sz1_hi[gp] | u1_lo[gp]));
		end
	end
	endgenerate

	/* Level 3: 6-input group position + parallel 1-hot [6:4], 2-input group non-zero */
	wire [6:0] grp_p [0:2], grp_pf [0:2];
	wire [4:0] grp_1h [0:2];
	wire [2:1] grp_z, grp_zf;
	genvar gg;
	generate
	for (gg = 0; gg < 3; gg = gg + 1) begin : g_lzc_l3
		wire [6:0] g_p2 = pp2[2*gg + 1], g_p1 = pp1[2*gg + 1];
		wire [6:0] g_q2 = pp2[2*gg],     g_q1 = pp1[2*gg];
		assign grp_p[gg] = pz_m[2*gg + 1] ? (neg7_s[21 + gg] ? g_p2 : g_p1) :
		                                    (neg7_s[18 + gg] ? g_q2 : g_q1);
		assign grp_pf[gg] = pz_m_f[2*gg + 1] ? (neg7_s[24 + gg] ? g_p2 : g_p1) :
		                                       (neg7_s[14 + gg] ? g_q2 : g_q1);
		assign grp_1h[gg] = pz_m[2*gg + 1] ? (neg7_s[21 + gg] ? pp2_1h[2*gg + 1] : pp1_1h[2*gg + 1]) :
		                                     (neg7_s[18 + gg] ? pp2_1h[2*gg]     : pp1_1h[2*gg]);
		if (gg >= 1) begin : g_gz
			assign grp_z[gg]  = pz_m[2*gg + 1] | pz_m[2*gg];
			assign grp_zf[gg] = pz_m_f[2*gg + 1] | pz_m_f[2*gg];
		end
	end
	endgenerate

	/* Level 4: 5-input final mux (pre-decoded 1-hot skips extra compare after l4!) */
	wire [6:0] lz_c1   = grp_z[2]  ? grp_p[2]  : grp_z[1]  ? grp_p[1]  : grp_p[0];
	wire [6:0] lz_c1_f = grp_zf[2] ? grp_pf[2] : grp_zf[1] ? grp_pf[1] : grp_pf[0];
	wire s1_z = (s1_7 == 77'd0);
	wire s2_z = (s2_7 == 77'd0);

	reg v8;
	(* extract_reset = "no" *) reg [TW-1:0] t8;
	(* extract_reset = "no" *) reg [76:0] sum8;
	(* extract_reset = "no" *) reg [6:0] lz8;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [4:0] lz8_c_1h [0:9];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [4:0] lz8_f [0:9];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [6:0] lz8_st [0:3];
	(* extract_reset = "no" *) reg sr8, zero8, spec8;
	(* extract_reset = "no" *) reg [11:0] eb8;
	(* extract_reset = "no" *) reg [31:0] sres8;
	wire [4:0] lz_c1_1h = grp_z[2] ? grp_1h[2] : grp_z[1] ? grp_1h[1] : grp_1h[0];
	always @(posedge clk) begin
		sum8 <= sum7;
		lz8 <= lz_c1;
		for (j_fma = 0; j_fma < 10; j_fma = j_fma + 1) begin
			lz8_c_1h[j_fma] <= lz_c1_1h;
			if (j_fma < 5)
				lz8_f[j_fma] <= {lz_c1[0], lz_c1[3:0]};
			else
				lz8_f[j_fma] <= {lz_c1_f[0], lz_c1_f[3:0]};
		end
		for (j_fma = 0; j_fma < 4; j_fma = j_fma + 1)
			lz8_st[j_fma] <= (j_fma < 2) ? lz_c1 : lz_c1_f;
		zero8 <= neg7_s[20] ? s2_z : s1_z;
		sr8 <= sr7;
		eb8 <= eb7;
		spec8 <= spec7;
		sres8 <= sres7;
		t8 <= t7;
	end

	/* ---- C2: normalised (the leading one at bit 76), exponent (2-stage sliced shifter) ---- */
	wire [24:0] nrm_hi;
	wire [11:0] er_c2;

	generate
	for (gw = 0; gw < 5; gw = gw + 1) begin : g_nrm
		localparam integer NBASE = 52 + gw * 5;
		wire [19:0] nc_win;
		for (gs2 = 0; gs2 < 20; gs2 = gs2 + 1) begin : g_ncw
			localparam integer SRC_N = NBASE - 15 + gs2;
			wire [4:0] lzc_oh = lz8_c_1h[gw*2 + (gs2 >= 10 ? 1 : 0)];
			wire [4:0] sn;
			if (SRC_N >= 64) assign sn[4] = sum8[SRC_N - 64]; else assign sn[4] = 1'b0;
			if (SRC_N >= 48) assign sn[3] = sum8[SRC_N - 48]; else assign sn[3] = 1'b0;
			if (SRC_N >= 32) assign sn[2] = sum8[SRC_N - 32]; else assign sn[2] = 1'b0;
			if (SRC_N >= 16) assign sn[1] = sum8[SRC_N - 16]; else assign sn[1] = 1'b0;
			assign sn[0] = sum8[SRC_N];
			assign nc_win[gs2] = |(lzc_oh & sn);
		end
		for (gs2 = 0; gs2 < 5; gs2 = gs2 + 1) begin : g_nfw
			wire [4:0] lzf = lz8_f[gw*2 + (gs2 >= 3 ? 1 : 0)];
			wire [7:0] nl1 = {
				lzf[4] ? nc_win[gs2 + 15 - 15] : nc_win[gs2 + 15 - 14],
				lzf[4] ? nc_win[gs2 + 15 - 13] : nc_win[gs2 + 15 - 12],
				lzf[4] ? nc_win[gs2 + 15 - 11] : nc_win[gs2 + 15 - 10],
				lzf[4] ? nc_win[gs2 + 15 - 9]  : nc_win[gs2 + 15 - 8],
				lzf[0] ? nc_win[gs2 + 15 - 7]  : nc_win[gs2 + 15 - 6],
				lzf[0] ? nc_win[gs2 + 15 - 5]  : nc_win[gs2 + 15 - 4],
				lzf[0] ? nc_win[gs2 + 15 - 3]  : nc_win[gs2 + 15 - 2],
				lzf[0] ? nc_win[gs2 + 15 - 1]  : nc_win[gs2 + 15 - 0]
			};
			wire [3:0] nl2 = lzf[1] ? {nl1[7], nl1[5], nl1[3], nl1[1]} : {nl1[6], nl1[4], nl1[2], nl1[0]};
			wire [1:0] nl3 = lzf[2] ? {nl2[3], nl2[1]} : {nl2[2], nl2[0]};
			assign nrm_hi[gw*5 + gs2] = lzf[3] ? nl3[1] : nl3[0];
		end
	end
	endgenerate
	am_sub #(.W(12)) u_er (.a(eb8), .b({5'd0, lz8}), .bi(1'b0), .d(er_c2), .bo(u_er_nc));

	/* Fast sticky bit of nrm[51:0] directly from sum8[51:0] and lz8 (<= 3 LUTs) */
	wire [51:0] nrm_st_bit;
	genvar gs;
	generate
	for (gs = 0; gs < 52; gs = gs + 1) begin : g_st_c2
		localparam [5:0] MAX_LZ = 6'd51 - gs[5:0];
		assign nrm_st_bit[gs] = sum8[gs] && (lz8_st[gs / 13][5:0] <= MAX_LZ);
	end
	endgenerate
	wire [8:0] nrm_st_grp = {
		|nrm_st_bit[51:48], |nrm_st_bit[47:42], |nrm_st_bit[41:36],
		|nrm_st_bit[35:30], |nrm_st_bit[29:24], |nrm_st_bit[23:18],
		|nrm_st_bit[17:12], |nrm_st_bit[11:6],  |nrm_st_bit[5:0]
	};
	wire st9_w = !lz8_st[0][6] && (|nrm_st_grp);

	reg v9;
	(* extract_reset = "no" *) reg [TW-1:0] t9;
	(* extract_reset = "no", max_fanout = 16 *) reg [24:0] m9;
	(* extract_reset = "no", max_fanout = 16 *) reg st9, sr9, zero9, spec9;
	(* extract_reset = "no", max_fanout = 16 *) reg [11:0] er9;
	(* extract_reset = "no" *) reg [31:0] sres9;
	always @(posedge clk) begin
		m9 <= nrm_hi;
		st9 <= st9_w;
		er9 <= er_c2;
		sr9 <= sr8;
		zero9 <= zero8;
		spec9 <= spec8;
		sres9 <= sres8;
		t9 <= t8;
	end

	/* ---- D1: round to nearest even & pre-decode exponent range ---- */
	wire up = m9[0] && (st9 || m9[1]);
	wire [24:0] mr_d1;
	wire [11:0] er1_d1;

	am_add #(.W(25)) u_rnd (.a({1'b0, m9[24:1]}), .b(25'd0), .ci(up), .s(mr_d1), .co(u_rnd_nc));
	am_add #(.W(12)) u_er1 (.a(er9), .b(12'd0), .ci(1'b1), .s(er1_d1), .co(u_er1_nc));

	wire ovf0_d1 = !er9[11] && (|er9[10:8] || (&er9[7:0]));
	wire udf0_d1 = er9[11] || (er9[10:0] == 11'd0);
	wire ovf1_d1 = !er9[11] && (|er9[10:8] || (&er9[7:1]));
	wire udf1_d1 = er9[11];

	reg v10;
	(* extract_reset = "no" *) reg [TW-1:0] t10;
	(* extract_reset = "no" *) reg [23:0] mr10;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [5:0] mr10_24_s;
	(* extract_reset = "no" *) reg [7:0] e0_10, e1_10;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [3:0] m0_en_10_s, m1_en_10_s;
	(* extract_reset = "no" *) reg sr10;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [3:0] spec10_s;
	(* extract_reset = "no" *) reg [31:0] sres10;
	always @(posedge clk) begin
		mr10 <= mr_d1[23:0];
		mr10_24_s <= {6{mr_d1[24]}};
		e0_10 <= (zero9 || udf0_d1) ? 8'd0 : ovf0_d1 ? 8'hFF : er9[7:0];
		e1_10 <= (zero9 || udf1_d1) ? 8'd0 : ovf1_d1 ? 8'hFF : er1_d1[7:0];
		m0_en_10_s <= {4{!zero9 && !ovf0_d1 && !udf0_d1}};
		m1_en_10_s <= {4{!zero9 && !ovf1_d1 && !udf1_d1}};
		sr10 <= zero9 ? 1'b0 : sr9;
		spec10_s <= {4{spec9}};
		sres10 <= sres9;
		t10 <= t9;
	end

	/* ---- D2: 1-LUT output mux ---- */
	wire [7:0] ef = {
		mr10_24_s[5] ? e1_10[7:4] : e0_10[7:4],
		mr10_24_s[4] ? e1_10[3:0] : e0_10[3:0]
	};
	wire [11:0] mf_lo = {
		mr10_24_s[1] ? (m1_en_10_s[1] ? mr10[12:7] : 6'd0) : (m0_en_10_s[1] ? mr10[11:6] : 6'd0),
		mr10_24_s[0] ? (m1_en_10_s[0] ? mr10[6:1]  : 6'd0) : (m0_en_10_s[0] ? mr10[5:0]  : 6'd0)
	};
	wire [10:0] mf_hi = {
		mr10_24_s[3] ? (m1_en_10_s[3] ? mr10[23:19] : 5'd0) : (m0_en_10_s[3] ? mr10[22:18] : 5'd0),
		mr10_24_s[2] ? (m1_en_10_s[2] ? mr10[18:13] : 6'd0) : (m0_en_10_s[2] ? mr10[17:12] : 6'd0)
	};
	wire [31:0] norm_val = {sr10, ef, mf_hi, mf_lo};
	assign r_val = {
		spec10_s[3] ? sres10[31:24] : norm_val[31:24],
		spec10_s[2] ? sres10[23:16] : norm_val[23:16],
		spec10_s[1] ? sres10[15:8]  : norm_val[15:8],
		spec10_s[0] ? sres10[7:0]   : norm_val[7:0]
	};
	/* The valid bits. */
	(* keep = "true" *) reg busy_q;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [23:0] busy_v_r;
	assign r_vld = v10;
	assign r_tag = t10;
	assign o_busy = busy_q;
	assign o_busy_v = {
		~busy_v_r[15], busy_v_r[14], ~busy_v_r[13], busy_v_r[12],
		~busy_v_r[11], busy_v_r[10], ~busy_v_r[9],  busy_v_r[8],
		~busy_v_r[7],  busy_v_r[6],  ~busy_v_r[5],  busy_v_r[4],
		~busy_v_r[3],  busy_v_r[2],  ~busy_v_r[1],  busy_v_r[0]
	};
	assign o_busy_v2 = {
		~busy_v_r[23], busy_v_r[22], ~busy_v_r[21], busy_v_r[20],
		~busy_v_r[19], busy_v_r[18], ~busy_v_r[17], busy_v_r[16]
	};

	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			{v1, v2, v3, v4, v5, v6, v7, v8, v9, v10} <= 10'd0;
			busy_q <= 1'b0;
			busy_v_r <= 24'hAAAAAA;
		end else begin
			{v1, v2, v3, v4, v5, v6, v7, v8, v9, v10} <=
				{i_vld, v1, v2, v3, v4, v5, v6, v7, v8, v9};
			busy_q <= i_vld || (|{v1, v2, v3, v4, v5, v6, v7, v8, v9});
			busy_v_r <= {12{!(i_vld || (|{v1, v2, v3, v4, v5, v6, v7, v8, v9})), i_vld || (|{v1, v2, v3, v4, v5, v6, v7, v8, v9})}};
		end
	end

	wire unused_ok = &{1'b0, u_eab2_nc, u_q100_nc, u_q175_nc, u_eb99_nc,
		u_k50_lo_nc, u_u_lo_nc, u_k50_hi_nc, u_u_hi_nc, u_k50_b_nc, k_m50_b[10:0], big5_s[5:4],
		u_ec2_nc, u_er_nc, u_rnd_nc, u_er1_nc, mp_lo_w_b_nc, mp_lo_w_c_nc, mp_lo_w_d_nc, mp_hi0_nc, mp_hi1_nc,
		u_a1_0[10:7], er1_d1[11:8], lz8_st[1][6], lz8_st[2][6], lz8_st[3][6],
		amt5_st[1][6:5], amt5_st[2][4:0], s1_b1[0], s2_b1[0], u_pc_nc0, u_pc_nc1, u_cp_nc0, u_cp_nc1,
		u_pc_t0_nc, u_pc_t1_nc, u_cp_t0_nc, u_cp_t1_nc, u_cp_nc, rm, noc};
endmodule

/* verilator lint_on GENUNNAMED */
`default_nettype wire
