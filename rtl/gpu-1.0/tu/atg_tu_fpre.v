`ifdef SYNTH_ASIC
/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_fpre: the per-lane front of atg_tu_filter (P1 → P5): the
 * compare reference Dref (the lane's tc_value word) as unorm24 (as
 * atg_fmt_depth_u24), unorm16 (as atg_fmt_f2unorm with 16 bits) or the fp32
 * order key (atg_fmt_depth_key), the texels' keys, VkCompareOp i_op of Dref
 * against each texel (as atg_depth_pass: D32F a NaN on either side passes
 * NOT_EQUAL and ALWAYS only); the bilinear weights of the four texels
 * ((256 - fu or fu)(256 - fv or fv); without bilinear 65536 for texel 0)
 * and the pass's (fw or 256 - fw)(fl or 256 - fl); the LOD query's
 * magnitudes |tc_value[15:0]|, |[31:16]|.
 *
 * Pipelined, no stall: the inputs in cycle 1 (atg_tu_filter's P1),
 * o_ok in cycle 4 (combinational from P4's registers), the weights and
 * the magnitudes in cycle 5 (registers).
 * See spec/gpu/tu/atg_tu_filter.md.
 */

`timescale 1ns / 1ps
`default_nettype none
/* verilator lint_off GENUNNAMED */

module atg_tu_fpre (
	input wire clk,
	input wire rst_n,
	input wire [31:0] i_vw,	/* Dref, or the query's fixed-point values */
	input wire i_vw0_b,	/* replicated i_vw[0] for vw2_fa_r[0] (FO <= 16) */
	input wire [4:0] i_t24_a,	/* replicated i_vw[27:23] for u_t24_m (FO <= 11) */
	input wire [4:0] i_t24_b,	/* replicated i_vw[27:23] for u_t24_lo (FO <= 11) */
	input wire [4:0] i_t24_c,	/* replicated i_vw[27:23] for u_t24_lo2 (FO <= 11) */
	input wire [5:0] i_exp_b,	/* replicated i_vw[28:23] for u_sam1_m (FO <= 10) */
	input wire [5:0] i_exp_c,	/* replicated i_vw[28:23] for u_sam1_hi0/hi1 (FO <= 12) */
	input wire [127:0] i_lt,	/* the lane's texels */
	input wire [31:0] i_wl,	/* the lane's {fw, fl, fv, fu} */
	input wire [7:0] i_bil,
	input wire i_p17,
	input wire i_p18,
	input wire i_d32,	/* D32F (else D24, or D16) */
	input wire i_d16,
	input wire [2:0] i_op,
	output wire [3:0] o_ok,
	output wire [67:0] o_w0,	/* texel t's weight in [17t +: 17], ch 0 (FO <= 8 in fsum) */
	output wire [67:0] o_w1,
	output wire [67:0] o_w2,
	output wire [67:0] o_w3,
	output wire [16:0] o_wp,
	output wire [31:0] o_fa
);
	`include "atg_depth.vh"
	integer i, t;

	/* ---- P1 → P2: Dref's conversions (as atg_fmt_depth_u24, atg_fmt_f2unorm
	 * with 16 bits and atg_fmt_depth_key), the texels' keys, the weights ---- */
	wire [7:0] de = i_vw[30:23];
	(* keep = "true" *) wire dnan = de == 8'hFF && i_vw[22:0] != 23'd0;
	wire [47:0] p24, p16;
	wire [4:0] t24_m, t24_lo, t24_lo2;
	wire [5:0] sam1_m, sam1_hi0, sam1_hi1;
	wire [32:0] dkey;
	wire p24_nc, p16_nc;
	wire [2:0] t24_nc;
	wire [2:0] sam1_nc;

	/* m (2^24 - 1) and m (2^16 - 1), split <= 24b for <= 11 cmos3 */
	wire [23:0] p24_lo, p24_hi;
	wire [15:0] p16_l16;
	wire [11:0] p16_m12, p16_h12_1;
	wire p24_bo_u0, p24_bo_u1, p16_bo_l16, p16_bo_m12, p16_bo_h12_1;
	am_sub #(.W(24)) u_p24_lo (.a(24'd0),              .b({1'b1, i_vw[22:0]}), .bi(1'b0),      .d(p24_lo), .bo(p24_bo_u0));
	am_sub #(.W(24)) u_p24_hi (.a({1'b1, i_vw[22:0]}), .b(24'd0),              .bi(p24_bo_u0), .d(p24_hi), .bo(p24_bo_u1));
	assign p24 = {p24_hi, p24_lo};
	/* Split 40-bit p16 into 16b + 12b + carry-selected 12b so cmos3 <= 12 */
	wire p16_bi_m12 = |{i_vw[15:1], i_vw0_b};
	am_sub #(.W(16)) u_p16_l16   (.a(16'd0),                 .b({i_vw[15:1], i_vw0_b}),     .bi(1'b0),       .d(p16_l16),   .bo(p16_bo_l16));
	am_sub #(.W(12)) u_p16_m12   (.a({i_vw[11:1], i_vw0_b}), .b({4'd0, 1'b1, i_vw[22:16]}), .bi(p16_bi_m12), .d(p16_m12),   .bo(p16_bo_m12));
	am_sub #(.W(12)) u_p16_h12_1 (.a({1'b1, i_vw[22:12]}),   .b(12'd0),                     .bi(1'b1),       .d(p16_h12_1), .bo(p16_bo_h12_1));
	wire [11:0] p16_h12 = p16_bo_m12 ? p16_h12_1 : {1'b1, i_vw[22:12]};
	assign p16 = {8'd0, p16_h12, p16_m12, p16_l16};
	assign p24_nc = 1'b0;
	assign p16_nc = p16_bo_l16 && p16_bo_h12_1;
	am_sub #(.W(5)) u_t24_m    (.a(5'd30), .b(i_t24_a), .bi(1'b0), .d(t24_m),    .bo(t24_nc[0]));
	am_sub #(.W(5)) u_t24_lo   (.a(5'd30), .b(i_t24_b), .bi(1'b0), .d(t24_lo),   .bo(t24_nc[1]));
	am_sub #(.W(5)) u_t24_lo2  (.a(5'd30), .b(i_t24_c), .bi(1'b0), .d(t24_lo2),  .bo(t24_nc[2]));
	am_sub #(.W(6)) u_sam1_m   (.a(6'd21), .b(i_exp_b[5:0]), .bi(1'b0), .d(sam1_m),   .bo(sam1_nc[0]));
	am_sub #(.W(6)) u_sam1_hi0 (.a(6'd21), .b(i_exp_c[5:0]), .bi(1'b0), .d(sam1_hi0), .bo(sam1_nc[1]));
	am_sub #(.W(6)) u_sam1_hi1 (.a(6'd21), .b(i_exp_c[5:0]), .bi(1'b0), .d(sam1_hi1), .bo(sam1_nc[2]));
	/* the fp32 order key of Dref computed at P2->P3; texel keys computed from lt2 at P2->P3 */
	wire d_sm_co = 1'b0;
	wire [3:0] t_sm_co = 4'd0;

	wire [8:0] ru, rv, rw, rl;
	wire [3:0] w_nc;

	am_sub #(.W(9)) u_ru (.a(9'd256), .b({1'b0, i_wl[7:0]}), .bi(1'b0), .d(ru), .bo(w_nc[0]));
	am_sub #(.W(9)) u_rv (.a(9'd256), .b({1'b0, i_wl[15:8]}), .bi(1'b0), .d(rv), .bo(w_nc[1]));
	am_sub #(.W(9)) u_rl (.a(9'd256), .b({1'b0, i_wl[23:16]}), .bi(1'b0), .d(rl), .bo(w_nc[2]));
	am_sub #(.W(9)) u_rw (.a(9'd256), .b({1'b0, i_wl[31:24]}), .bi(1'b0), .d(rw), .bo(w_nc[3]));

	(* extract_reset = "no", max_fanout = 16 *) reg [47:0] p24_2, p16_2;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [4:0] t24_2_m [0:5];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [1:0] t24_2_hi [0:7];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [2:0] t24_2_lo [0:24];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [5:0] sam1_2_m [0:5];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [2:0] sam1_2_hi [0:23];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [2:0] sam1_2_lo [0:8];
	reg u24z2, u24o2, u16z2, u16o2;
	(* extract_reset = "no", shreg_extract = "no" *) reg [127:0] lt2;
	(* keep = "true", dont_touch = "true", extract_reset = "no", shreg_extract = "no" *) reg [3:0] lt2_sgn_r [0:3];
	(* keep = "true", dont_touch = "true", extract_reset = "no", shreg_extract = "no" *) reg [3:0] lt2_z_r [0:3];
	(* extract_reset = "no", shreg_extract = "no" *) reg [31:0]  vw2;
	(* keep = "true", dont_touch = "true", extract_reset = "no", shreg_extract = "no" *) reg [31:0] vw2_fa_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no", shreg_extract = "no" *) reg [3:0] vw2_fa_sgn_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no", shreg_extract = "no" *) reg [2:0] vw2_z_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no", shreg_extract = "no" *) reg [5:0] vw2_sgn_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] d32_2_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0]  d16_2_r;
	reg dnan2;
	reg [3:0] tnan2;
	(* extract_reset = "no", shreg_extract = "no" *) reg [8:0] wu2 [0:3];
	(* extract_reset = "no", shreg_extract = "no" *) reg [8:0] wv2 [0:3];
	(* extract_reset = "no", shreg_extract = "no" *) reg [8:0] wa2, wb2;

	wire [3:0] tnan_w;
	genvar gk, gt;
	generate
	for (gt = 0; gt < 4; gt = gt + 1) begin : g_tnan
		wire [30:0] tw = i_lt[gt*32 +: 31];
		assign tnan_w[gt] = tw[30:23] == 8'hFF && tw[22:0] != 23'd0;
	end
	endgenerate
	integer j_fp;
	always @(posedge clk) begin
		p24_2 <= p24;
		p16_2 <= p16;
		for (j_fp = 0; j_fp < 6; j_fp = j_fp + 1) begin
			t24_2_m[j_fp]   <= t24_m;
			sam1_2_m[j_fp]  <= sam1_m;
		end
		for (j_fp = 0; j_fp < 9; j_fp = j_fp + 1)
			sam1_2_lo[j_fp] <= sam1_m[2:0];
		for (j_fp = 0; j_fp < 12; j_fp = j_fp + 1) begin
			sam1_2_hi[j_fp]      <= sam1_hi0[5:3];
			sam1_2_hi[12 + j_fp] <= sam1_hi1[5:3];
		end
		for (j_fp = 0; j_fp < 8; j_fp = j_fp + 1)
			t24_2_hi[j_fp] <= t24_m[4:3];
		for (j_fp = 0; j_fp < 25; j_fp = j_fp + 1)
			t24_2_lo[j_fp] <= (j_fp < 13) ? t24_lo[2:0] : t24_lo2[2:0];
		u24z2 <= de == 8'd0 || i_vw[31] || dnan || de < 8'd102;
		u24o2 <= de >= 8'd127;
		u16z2 <= i_vw[31] || dnan || de < 8'd103;
		u16o2 <= de >= 8'd127;
		lt2 <= i_lt;
		for (j_fp = 0; j_fp < 4; j_fp = j_fp + 1) begin
			lt2_sgn_r[j_fp] <= {4{i_lt[j_fp*32 + 31]}};
			lt2_z_r[j_fp]   <= {4{(i_lt[j_fp*32 + 23 +: 8] == 8'd0)}};
		end
		vw2 <= i_vw;
		vw2_fa_r <= {i_vw[31:1], i_vw0_b};
		vw2_fa_sgn_r <= {i_vw[31], i_vw[31], i_vw[15], i_vw[15]};
		vw2_z_r <= {3{(de == 8'd0)}};
		vw2_sgn_r <= {6{i_vw[31]}};
		d32_2_r <= {16{i_d32}};
		d16_2_r <= {4{i_d16}};
		dnan2 <= dnan;
		tnan2 <= tnan_w;
		for (t = 0; t < 4; t = t + 1) begin
			/* Gate non-bilinear at P1->P2 so u_w runs at LAT=3 straight to o_w */
			wu2[t] <= !i_bil[t]     ? (t == 0 ? 9'd256 : 9'd0) : (t[0] ? {1'b0, i_wl[7:0]}  : ru);
			wv2[t] <= !i_bil[4 + t] ? (t == 0 ? 9'd256 : 9'd0) : (t[1] ? {1'b0, i_wl[15:8]} : rv);
		end
		wa2 <= i_p17 ? {1'b0, i_wl[31:24]} : rw;
		wb2 <= i_p18 ? {1'b0, i_wl[23:16]} : rl;
	end

	/* ---- P2 → P3: sliced 2-stage right shifters (max FO <= 14) ---- */
	wire [24:0] z24_w;
	wire [16:0] s16_w;
	genvar gsh, gsb;
	generate
	/* z24_w = p24_2[47:23] >> t24_2 (25 bits in 4 chunks: 7, 6, 6, 6) */
	for (gsh = 0; gsh < 4; gsh = gsh + 1) begin : g_z24_sl
		localparam integer ZBASE = gsh * 6;
		localparam integer ZW    = (gsh == 3) ? 7 : 6;
		wire [ZW+6:0] zc_win;
		for (gsb = 0; gsb < ZW + 7; gsb = gsb + 1) begin : g_zc
			localparam integer BIT = ZBASE + gsb;
			wire zc_b0, zc_b1, zc_b2, zc_b3;
			if (BIT < 25)      assign zc_b0 = p24_2[23 + BIT];      else assign zc_b0 = 1'b0;
			if (BIT + 8 < 25)  assign zc_b1 = p24_2[23 + BIT + 8];  else assign zc_b1 = 1'b0;
			if (BIT + 16 < 25) assign zc_b2 = p24_2[23 + BIT + 16]; else assign zc_b2 = 1'b0;
			if (BIT + 24 < 25) assign zc_b3 = p24_2[23 + BIT + 24]; else assign zc_b3 = 1'b0;
			wire [1:0] zc_hi = t24_2_hi[gsh*2 + (gsb >= 7 ? 1 : 0)];
			assign zc_win[gsb] = (zc_hi == 2'd0) ? zc_b0 :
			                     (zc_hi == 2'd1) ? zc_b1 :
			                     (zc_hi == 2'd2) ? zc_b2 : zc_b3;
		end
		for (gsb = 0; gsb < ZW; gsb = gsb + 1) begin : g_zf
			localparam integer ZB = ZBASE + gsb;
			assign z24_w[ZB] = zc_win[gsb + {1'b0, t24_2_lo[ZB]}];
		end
	end
	/* s16_w = p16_2[47:0] >> sam1_2 (17 bits in 3 chunks: 6, 6, 5) */
	for (gsh = 0; gsh < 3; gsh = gsh + 1) begin : g_s16_sl
		localparam integer SBASE = gsh * 6;
		localparam integer SW_   = (gsh == 2) ? 5 : 6;
		wire [SW_+6:0] sc_win;
		for (gsb = 0; gsb < SW_ + 7; gsb = gsb + 1) begin : g_sc
			localparam integer SBIT = SBASE + gsb;
			wire sc_b5, sc_b4, sc_b3, sc_b2, sc_b1, sc_b0;
			if (SBIT + 40 < 48) assign sc_b5 = p16_2[SBIT + 40]; else assign sc_b5 = 1'b0;
			if (SBIT + 32 < 48) assign sc_b4 = p16_2[SBIT + 32]; else assign sc_b4 = 1'b0;
			if (SBIT + 24 < 48) assign sc_b3 = p16_2[SBIT + 24]; else assign sc_b3 = 1'b0;
			if (SBIT + 16 < 48) assign sc_b2 = p16_2[SBIT + 16]; else assign sc_b2 = 1'b0;
			if (SBIT + 8  < 48) assign sc_b1 = p16_2[SBIT + 8];  else assign sc_b1 = 1'b0;
			if (SBIT      < 48) assign sc_b0 = p16_2[SBIT];      else assign sc_b0 = 1'b0;
			wire [7:0] sc_cands = {2'b00, sc_b5, sc_b4, sc_b3, sc_b2, sc_b1, sc_b0};
			assign sc_win[gsb] = sc_cands[sam1_2_hi[gsh*8 + (gsb >> 1)]];
		end
		for (gsb = 0; gsb < SW_; gsb = gsb + 1) begin : g_sf
			assign s16_w[SBASE + gsb] = sc_win[gsb + {1'b0, sam1_2_lo[gsh*3 + (gsb / 2)]}];
		end
	end
	endgenerate

	wire [47:0] m24, m16;
	genvar gm_p;
	generate
	for (gm_p = 0; gm_p < 48; gm_p = gm_p + 1) begin : g_m_pre
		localparam [5:0] GM6 = gm_p;
		localparam [31:0] GM32 = gm_p;
		wire [4:0] t24_m = t24_2_m[gm_p / 8];
		wire [5:0] s16_m = sam1_2_m[gm_p / 8];
		if (gm_p <= 22)
			assign m24[gm_p] = (GM32 + 24 >= {27'd0, t24_m});
		else
			assign m24[gm_p] = (GM32 + 24 >= {27'd0, t24_m}) && ({27'd0, t24_m} >= GM32 - 22);
		assign m16[gm_p] = GM6 < s16_m;
	end
	endgenerate

	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [16:0] w5_c0 [0:3], w5_c1 [0:3], w5_c2 [0:3], w5_c3 [0:3];
	reg [16:0] wp5;
	wire [3:0] w5_add_nc;
	wire wp5_add_nc;
	generate
	for (gt = 0; gt < 4; gt = gt + 1) begin : g_w
		wire [7:0] wa_w = wu2[gt][7:0];
		wire [7:0] wb_w = wv2[gt][7:0];
		/* P2->P3: low & high 4-bit partial-product 4:2 compressors (depth <= 6, FO <= 9) */
		wire [10:0] plo0 = wb_w[0] ? {3'd0, wa_w}       : 11'd0;
		wire [10:0] plo1 = wb_w[1] ? {2'd0, wa_w, 1'd0} : 11'd0;
		wire [10:0] plo2 = wb_w[2] ? {1'd0, wa_w, 2'd0} : 11'd0;
		wire [10:0] plo3 = wb_w[3] ? {wa_w, 3'd0}       : 11'd0;
		wire [10:0] lo_t  = plo0 ^ plo1;
		wire [10:0] lo_u  = plo2 ^ plo3;
		wire [10:0] lo_co = (plo0 & plo1) | (lo_t & plo2);
		wire [10:0] lo_ci = {lo_co[9:0], 1'b0};
		wire [10:0] lo_sp = lo_t ^ lo_u;
		wire [10:0] lo_cv = (lo_sp & lo_ci) | (~lo_sp & plo3);

		wire [11:0] phi0 = wb_w[4] ? {4'd0, wa_w}       : 12'd0;
		wire [11:0] phi1 = wb_w[5] ? {3'd0, wa_w, 1'd0} : 12'd0;
		wire [11:0] phi2 = wb_w[6] ? {2'd0, wa_w, 2'd0} : 12'd0;
		wire [11:0] phi3 = wb_w[7] ? {1'd0, wa_w, 3'd0} : 12'd0;
		wire [11:0] hi_t  = phi0 ^ phi1;
		wire [11:0] hi_u  = phi2 ^ phi3;
		wire [11:0] hi_co = (phi0 & phi1) | (hi_t & phi2);
		wire [11:0] hi_ci = {hi_co[10:0], 1'b0};
		wire [11:0] hi_sp = hi_t ^ hi_u;
		wire [11:0] hi_cv = (hi_sp & hi_ci) | (~hi_sp & phi3);

		(* extract_reset = "no", shreg_extract = "no" *) reg [10:0] s_lo3, c_lo3;
		(* extract_reset = "no", shreg_extract = "no" *) reg [11:0] s_hi3, c_hi3;
		(* extract_reset = "no", shreg_extract = "no" *) reg [15:0] ws4, wc4;
		(* extract_reset = "no", shreg_extract = "no" *) reg [7:0] wu_p3, wu_p4, wv_p3, wv_p4;
		(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [4:0] wu8_p3, wv8_p3;
		(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [5:0] wu8_p4, wv8_p4;

		/* P3->P4: merge 4 compressed vectors via 4:2 compressor (depth <= 5) */
		wire [15:0] x0 = {5'd0, s_lo3};
		wire [15:0] x1 = {5'd0, c_lo3};
		wire [15:0] x2 = {s_hi3, 4'd0};
		wire [15:0] x3 = {c_hi3, 4'd0};
		wire [15:0] xt  = x0 ^ x1;
		wire [15:0] xu  = x2 ^ x3;
		wire [15:0] xco = (x0 & x1) | (xt & x2);
		wire [15:0] xci = {xco[14:0], 1'b0};
		wire [15:0] xsp = xt ^ xu;
		wire [15:0] xcv = (xsp & xci) | (~xsp & x3);

		wire [15:0] p4_sum;
		am_add #(.W(16)) u_w_sum (.a(ws4), .b(wc4), .ci(1'b0), .s(p4_sum), .co(w5_add_nc[gt]));
		always @(posedge clk) begin
			s_lo3 <= lo_sp ^ lo_ci;
			c_lo3 <= {lo_cv[9:0], 1'b0};
			s_hi3 <= hi_sp ^ hi_ci;
			c_hi3 <= {hi_cv[10:0], 1'b0};
			wu8_p3 <= {5{wu2[gt][8]}}; wu8_p4 <= {2{wu8_p3[2:0]}};
			wv8_p3 <= {5{wv2[gt][8]}}; wv8_p4 <= {2{wv8_p3[2:0]}};
			wu_p3 <= wa_w;
			wv_p3 <= wb_w;
			/* Fold special-case wu==256/wv==256 muxes into ws4/wc4 before u_w_sum for <= 12 cmos3 */
			ws4[7:0]   <= (wu8_p3[3] || wv8_p3[3]) ? 8'd0 : (xsp[7:0] ^ xci[7:0]);
			ws4[11:8]  <= (wu8_p3[3] && wv8_p3[3]) ? 4'd0 :
			              wu8_p3[3]                ? wv_p3[3:0] :
			              wv8_p3[3]                ? wu_p3[3:0] : (xsp[11:8] ^ xci[11:8]);
			ws4[15:12] <= (wu8_p3[4] && wv8_p3[4]) ? 4'd0 :
			              wu8_p3[4]                ? wv_p3[7:4] :
			              wv8_p3[4]                ? wu_p3[7:4] : (xsp[15:12] ^ xci[15:12]);
			wc4        <= (wu8_p3[0] || wv8_p3[0]) ? 16'd0 : {xcv[14:0], 1'b0};
			wu_p4 <= wu_p3;
			wv_p4 <= wv_p3;
			w5_c0[gt][15:0] <= p4_sum;
			w5_c1[gt][15:0] <= p4_sum;
			w5_c2[gt][15:0] <= p4_sum;
			w5_c3[gt][15:0] <= p4_sum;
			w5_c0[gt][16]   <= wu8_p4[2] && wv8_p4[2];
			w5_c1[gt][16]   <= wu8_p4[2] && wv8_p4[2];
			w5_c2[gt][16]   <= wu8_p4[5] && wv8_p4[5];
			w5_c3[gt][16]   <= wu8_p4[5] && wv8_p4[5];
		end
	end
	endgenerate
	wire [10:0] wp_plo0 = wb2[0] ? {3'd0, wa2[7:0]}       : 11'd0;
	wire [10:0] wp_plo1 = wb2[1] ? {2'd0, wa2[7:0], 1'd0} : 11'd0;
	wire [10:0] wp_plo2 = wb2[2] ? {1'd0, wa2[7:0], 2'd0} : 11'd0;
	wire [10:0] wp_plo3 = wb2[3] ? {wa2[7:0], 3'd0}       : 11'd0;
	wire [10:0] wp_lo_t  = wp_plo0 ^ wp_plo1;
	wire [10:0] wp_lo_u  = wp_plo2 ^ wp_plo3;
	wire [10:0] wp_lo_co = (wp_plo0 & wp_plo1) | (wp_lo_t & wp_plo2);
	wire [10:0] wp_lo_ci = {wp_lo_co[9:0], 1'b0};
	wire [10:0] wp_lo_sp = wp_lo_t ^ wp_lo_u;
	wire [10:0] wp_lo_cv = (wp_lo_sp & wp_lo_ci) | (~wp_lo_sp & wp_plo3);

	wire [11:0] wp_phi0 = wb2[4] ? {4'd0, wa2[7:0]}       : 12'd0;
	wire [11:0] wp_phi1 = wb2[5] ? {3'd0, wa2[7:0], 1'd0} : 12'd0;
	wire [11:0] wp_phi2 = wb2[6] ? {2'd0, wa2[7:0], 2'd0} : 12'd0;
	wire [11:0] wp_phi3 = wb2[7] ? {1'd0, wa2[7:0], 3'd0} : 12'd0;
	wire [11:0] wp_hi_t  = wp_phi0 ^ wp_phi1;
	wire [11:0] wp_hi_u  = wp_phi2 ^ wp_phi3;
	wire [11:0] wp_hi_co = (wp_phi0 & wp_phi1) | (wp_hi_t & wp_phi2);
	wire [11:0] wp_hi_ci = {wp_hi_co[10:0], 1'b0};
	wire [11:0] wp_hi_sp = wp_hi_t ^ wp_hi_u;
	wire [11:0] wp_hi_cv = (wp_hi_sp & wp_hi_ci) | (~wp_hi_sp & wp_phi3);

	(* extract_reset = "no", shreg_extract = "no" *) reg [10:0] wp_slo3, wp_clo3;
	(* extract_reset = "no", shreg_extract = "no" *) reg [11:0] wp_shi3, wp_chi3;
	(* extract_reset = "no", shreg_extract = "no" *) reg [15:0] wp_ws4, wp_wc4;
	wire [15:0] wp_x0 = {5'd0, wp_slo3};
	wire [15:0] wp_x1 = {5'd0, wp_clo3};
	wire [15:0] wp_x2 = {wp_shi3, 4'd0};
	wire [15:0] wp_x3 = {wp_chi3, 4'd0};
	wire [15:0] wp_xt  = wp_x0 ^ wp_x1;
	wire [15:0] wp_xu  = wp_x2 ^ wp_x3;
	wire [15:0] wp_xco = (wp_x0 & wp_x1) | (wp_xt & wp_x2);
	wire [15:0] wp_xci = {wp_xco[14:0], 1'b0};
	wire [15:0] wp_xsp = wp_xt ^ wp_xu;
	wire [15:0] wp_xcv = (wp_xsp & wp_xci) | (~wp_xsp & wp_x3);

	wire [15:0] p4_wp_sum;
	am_add #(.W(16)) u_wp_sum (.a(wp_ws4), .b(wp_wc4), .ci(1'b0), .s(p4_wp_sum), .co(wp5_add_nc));
	(* extract_reset = "no", shreg_extract = "no" *) reg [7:0] wa_p3, wa_p4, wb_p3, wb_p4;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [4:0] wa8_p3, wb8_p3;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [2:0] wa8_p4, wb8_p4;
	always @(posedge clk) begin
		wp_slo3 <= wp_lo_sp ^ wp_lo_ci;
		wp_clo3 <= {wp_lo_cv[9:0], 1'b0};
		wp_shi3 <= wp_hi_sp ^ wp_hi_ci;
		wp_chi3 <= {wp_hi_cv[10:0], 1'b0};
		wa_p3 <= wa2[7:0]; wa_p4 <= wa_p3;
		wb_p3 <= wb2[7:0]; wb_p4 <= wb_p3;
		wa8_p3 <= {5{wa2[8]}}; wa8_p4 <= wa8_p3[2:0];
		wb8_p3 <= {5{wb2[8]}}; wb8_p4 <= wb8_p3[2:0];
		wp_ws4[7:0]   <= (wa8_p3[3] || wb8_p3[3]) ? 8'd0 : (wp_xsp[7:0] ^ wp_xci[7:0]);
		wp_ws4[11:8]  <= (wa8_p3[3] && wb8_p3[3]) ? 4'd0 :
		                 wa8_p3[3]                ? wb_p3[3:0] :
		                 wb8_p3[3]                ? wa_p3[3:0] : (wp_xsp[11:8] ^ wp_xci[11:8]);
		wp_ws4[15:12] <= (wa8_p3[4] && wb8_p3[4]) ? 4'd0 :
		                 wa8_p3[4]                ? wb_p3[7:4] :
		                 wb8_p3[4]                ? wa_p3[7:4] : (wp_xsp[15:12] ^ wp_xci[15:12]);
		wp_wc4        <= (wa8_p3[0] || wb8_p3[0]) ? 16'd0 : {wp_xcv[14:0], 1'b0};
		wp5[15:0] <= p4_wp_sum;
		wp5[16]   <= wa8_p4[2] && wb8_p4[2];
	end

	/* Compute Dref key dkey and texel keys kbw + LOD magnitudes |vw2| at P2->P3 (FO <= 16) */
	wire [32:0] dkey_p2;
	generate
	if (1) begin : b_dkey
		wire [31:0] kf = vw2;
		wire [32:0] k_neg_in = {2'b11, ~kf[30:0]};
		wire [7:0]  k_z4;
		genvar gn;
		for (gn = 0; gn < 7; gn = gn + 1) begin : g_kn
			assign k_z4[gn] = (kf[gn*4 +: 4] == 4'd0);
		end
		assign k_z4[7] = (kf[30:28] == 3'd0);
		wire k_p8_0  = k_z4[1] && k_z4[0];
		wire k_p8_1  = k_z4[3] && k_z4[2];
		wire k_p8_2  = k_z4[5] && k_z4[4];
		wire k_p16_0 = k_p8_1 && k_p8_0;
		wire [8:0] k_cin;
		assign k_cin[0] = 1'b1;
		assign k_cin[1] = k_z4[0];
		assign k_cin[2] = k_p8_0;
		assign k_cin[3] = k_p8_0 && k_z4[2];
		assign k_cin[4] = k_p16_0;
		assign k_cin[5] = k_p16_0 && k_z4[4];
		assign k_cin[6] = k_p16_0 && k_p8_2;
		assign k_cin[7] = k_p16_0 && k_p8_2 && k_z4[6];
		assign k_cin[8] = k_p16_0 && k_p8_2 && k_z4[7] && k_z4[6];
		wire [32:0] k_neg;
		for (gn = 0; gn < 8; gn = gn + 1) begin : g_ks
			wire [3:0] kn = k_neg_in[gn*4 +: 4];
			wire kc = k_cin[gn];
			assign k_neg[gn*4 + 0] = kn[0] ^ kc;
			assign k_neg[gn*4 + 1] = kn[1] ^ (kc && kn[0]);
			assign k_neg[gn*4 + 2] = kn[2] ^ (kc && kn[1] && kn[0]);
			assign k_neg[gn*4 + 3] = kn[3] ^ (kc && kn[2] && kn[1] && kn[0]);
		end
		assign k_neg[32] = k_neg_in[32] ^ k_cin[8];
		assign dkey_p2 = {
			vw2_z_r[2] ? 4'd0  : (vw2_sgn_r[5] ? k_neg[32:29] : {2'b00, kf[30:29]}),
			vw2_z_r[2] ? 4'd0  : (vw2_sgn_r[4] ? k_neg[28:25] : kf[28:25]),
			vw2_z_r[1] ? 5'd0  : (vw2_sgn_r[3] ? k_neg[24:20] : kf[24:20]),
			vw2_z_r[1] ? 4'd0  : (vw2_sgn_r[2] ? k_neg[19:16] : kf[19:16]),
			vw2_z_r[0] ? 8'd0  : (vw2_sgn_r[1] ? k_neg[15:8]  : kf[15:8]),
			vw2_z_r[0] ? 8'd0  : (vw2_sgn_r[0] ? k_neg[7:0]   : kf[7:0])
		};
	end
	endgenerate
	wire [131:0] kbw_p2;
	generate
	for (gt = 0; gt < 4; gt = gt + 1) begin : g_kb_p2
		wire [31:0] kf = lt2[gt*32 +: 32];
		wire [32:0] tkey_g;
		wire [32:0] k_neg_in = {2'b11, ~kf[30:0]};
		wire [7:0]  k_z4;
		genvar gn;
		for (gn = 0; gn < 7; gn = gn + 1) begin : g_kn
			assign k_z4[gn] = (kf[gn*4 +: 4] == 4'd0);
		end
		assign k_z4[7] = (kf[30:28] == 3'd0);
		wire k_p8_0  = k_z4[1] && k_z4[0];
		wire k_p8_1  = k_z4[3] && k_z4[2];
		wire k_p8_2  = k_z4[5] && k_z4[4];
		wire k_p16_0 = k_p8_1 && k_p8_0;
		wire [8:0] k_cin;
		assign k_cin[0] = 1'b1;
		assign k_cin[1] = k_z4[0];
		assign k_cin[2] = k_p8_0;
		assign k_cin[3] = k_p8_0 && k_z4[2];
		assign k_cin[4] = k_p16_0;
		assign k_cin[5] = k_p16_0 && k_z4[4];
		assign k_cin[6] = k_p16_0 && k_p8_2;
		assign k_cin[7] = k_p16_0 && k_p8_2 && k_z4[6];
		assign k_cin[8] = k_p16_0 && k_p8_2 && k_z4[7] && k_z4[6];
		wire [32:0] k_neg;
		for (gn = 0; gn < 8; gn = gn + 1) begin : g_ks
			wire [3:0] kn = k_neg_in[gn*4 +: 4];
			wire kc = k_cin[gn];
			assign k_neg[gn*4 + 0] = kn[0] ^ kc;
			assign k_neg[gn*4 + 1] = kn[1] ^ (kc && kn[0]);
			assign k_neg[gn*4 + 2] = kn[2] ^ (kc && kn[1] && kn[0]);
			assign k_neg[gn*4 + 3] = kn[3] ^ (kc && kn[2] && kn[1] && kn[0]);
		end
		assign k_neg[32] = k_neg_in[32] ^ k_cin[8];
		assign tkey_g = {
			lt2_z_r[gt][3] ? 4'd0  : (lt2_sgn_r[gt][3] ? k_neg[32:29] : {2'b00, kf[30:29]}),
			lt2_z_r[gt][2] ? 4'd0  : (lt2_sgn_r[gt][2] ? k_neg[28:25] : kf[28:25]),
			lt2_z_r[gt][1] ? 9'd0  : (lt2_sgn_r[gt][1] ? k_neg[24:16] : kf[24:16]),
			lt2_z_r[gt][0] ? 16'd0 : (lt2_sgn_r[gt][0] ? k_neg[15:0]  : kf[15:0])
		};
		assign kbw_p2[gt*33 +: 8]      = d32_2_r[gt*4 + 0] ? tkey_g[7:0]   : kf[7:0];
		assign kbw_p2[gt*33 + 8 +: 8]  = d32_2_r[gt*4 + 1] ? tkey_g[15:8]  : kf[15:8];
		assign kbw_p2[gt*33 + 16 +: 8] = d32_2_r[gt*4 + 2] ? tkey_g[23:16] : d16_2_r[gt] ? 8'd0 : kf[23:16];
		assign kbw_p2[gt*33 + 24 +: 9] = d32_2_r[gt*4 + 3] ? tkey_g[32:24] : 9'd0;
	end
	endgenerate
	wire [15:0] fan0, fan1;
	wire [1:0]  fa_nc;
	am_sub #(.W(16)) u_fa0 (.a(16'd0), .b(vw2_fa_r[15:0]),  .bi(1'b0), .d(fan0), .bo(fa_nc[0]));
	am_sub #(.W(16)) u_fa1 (.a(16'd0), .b(vw2_fa_r[31:16]), .bi(1'b0), .d(fan1), .bo(fa_nc[1]));
	wire [31:0] fa3_w = {
		vw2_fa_sgn_r[3] ? fan1[15:8] : vw2_fa_r[31:24],
		vw2_fa_sgn_r[2] ? fan1[7:0]  : vw2_fa_r[23:16],
		vw2_fa_sgn_r[1] ? fan0[15:8] : vw2_fa_r[15:8],
		vw2_fa_sgn_r[0] ? fan0[7:0]  : vw2_fa_r[7:0]
	};

	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [24:0] z3_r [0:3];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [1:0] st24_3_r, st16_3_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [16:0] s16_3_r [0:3];
	(* keep = "true", dont_touch = "true", extract_reset = "no", shreg_extract = "no" *) reg [32:0] ka32_3_r [0:3];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [7:0] sel3_d32_r, sel3_q24_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0] sel3_q16_r, sel3_z_lo_r, sel3_o_lo_r, sel3_z_mid_r, sel3_o_mid_r;
	(* extract_reset = "no", shreg_extract = "no" *) reg [131:0] kb3;
	reg [3:0] kn3;
	(* extract_reset = "no", shreg_extract = "no" *) reg [31:0] fa3;
	wire sel3_d32_w   = d32_2_r[1];
	wire sel3_q16_w   = !d32_2_r[2] &&  d16_2_r[0] && !u16z2 && !u16o2;
	wire sel3_q24_w   = !d32_2_r[2] && !d16_2_r[0] && !u24z2 && !u24o2;
	wire sel3_z_lo_w  = !d32_2_r[3] && (d16_2_r[0] ? u16z2 : u24z2);
	wire sel3_o_lo_w  = !d32_2_r[3] && (d16_2_r[0] ? (!u16z2 && u16o2) : (!u24z2 && u24o2));
	wire sel3_z_mid_w = !d32_2_r[4] && (d16_2_r[0] || u24z2);
	wire sel3_o_mid_w = !d32_2_r[4] && !d16_2_r[0] && !u24z2 && u24o2;
	always @(posedge clk) begin
		for (j_fp = 0; j_fp < 4; j_fp = j_fp + 1) begin
			z3_r[j_fp]     <= z24_w;
			s16_3_r[j_fp]  <= s16_w;
			ka32_3_r[j_fp] <= dkey_p2;
		end
		st24_3_r <= {2{((p24_2 & m24) != 48'd0)}};
		st16_3_r <= {2{((p16_2 & m16) != 48'd0)}};
		{kb3, fa3} <= {kbw_p2, fa3_w};
		sel3_d32_r   <= {8{sel3_d32_w}};
		sel3_q24_r   <= {8{sel3_q24_w}};
		sel3_q16_r   <= {4{sel3_q16_w}};
		sel3_z_lo_r  <= {4{sel3_z_lo_w}};
		sel3_o_lo_r  <= {4{sel3_o_lo_w}};
		sel3_z_mid_r <= {4{sel3_z_mid_w}};
		sel3_o_mid_r <= {4{sel3_o_mid_w}};
		for (t = 0; t < 4; t = t + 1)
			kn3[t] <= d32_2_r[t*4 + 3] && (dnan2 || tnan2[t]);
	end

	/* ---- P3 → P4: parallel carry-select 16-chunk compare pre-stage (<= 11 cmos3, FO <= 12) ---- */
	wire [11:0] cin24_p [0:1];
	wire [7:0]  cin16_p [0:1];
	wire [5:0]  z24_p4  [0:1];
	wire [3:0]  s16_p4  [0:1];
	genvar gq24, gc_h;
	generate
	for (gc_h = 0; gc_h < 2; gc_h = gc_h + 1) begin : g_cin_h
		wire [24:0] z3_h = z3_r[gc_h * 2];
		wire [16:0] s16_3_h = s16_3_r[gc_h * 2];
		wire ci24 = z3_h[0] && (st24_3_r[gc_h] || z3_h[1]);
		for (gq24 = 0; gq24 < 6; gq24 = gq24 + 1) begin : g_q24_p4
			assign z24_p4[gc_h][gq24] = &z3_h[1 + gq24*4 +: 4];
		end
		wire z24_p8_0 = z24_p4[gc_h][1] && z24_p4[gc_h][0];
		wire z24_p8_1 = z24_p4[gc_h][3] && z24_p4[gc_h][2];
		assign cin24_p[gc_h][0]  = ci24;
		assign cin24_p[gc_h][1]  = ci24 && (&z3_h[2:1]);
		assign cin24_p[gc_h][2]  = ci24 && z24_p4[gc_h][0];
		assign cin24_p[gc_h][3]  = ci24 && z24_p4[gc_h][0] && (&z3_h[6:5]);
		assign cin24_p[gc_h][4]  = ci24 && z24_p8_0;
		assign cin24_p[gc_h][5]  = ci24 && z24_p8_0 && (&z3_h[10:9]);
		assign cin24_p[gc_h][6]  = ci24 && z24_p8_0 && z24_p4[gc_h][2];
		assign cin24_p[gc_h][7]  = ci24 && z24_p8_0 && z24_p4[gc_h][2] && (&z3_h[14:13]);
		assign cin24_p[gc_h][8]  = ci24 && z24_p8_0 && z24_p8_1;
		assign cin24_p[gc_h][9]  = ci24 && z24_p8_0 && z24_p8_1 && (&z3_h[18:17]);
		assign cin24_p[gc_h][10] = ci24 && z24_p8_0 && z24_p8_1 && z24_p4[gc_h][4];
		assign cin24_p[gc_h][11] = ci24 && z24_p8_0 && z24_p8_1 && z24_p4[gc_h][4] && (&z3_h[22:21]);

		wire ci16 = s16_3_h[0] && (st16_3_r[gc_h] || s16_3_h[1]);
		for (gq24 = 0; gq24 < 4; gq24 = gq24 + 1) begin : g_q16_p4
			assign s16_p4[gc_h][gq24] = &s16_3_h[1 + gq24*4 +: 4];
		end
		wire s16_p8_0 = s16_p4[gc_h][1] && s16_p4[gc_h][0];
		assign cin16_p[gc_h][0] = ci16;
		assign cin16_p[gc_h][1] = ci16 && (&s16_3_h[2:1]);
		assign cin16_p[gc_h][2] = ci16 && s16_p4[gc_h][0];
		assign cin16_p[gc_h][3] = ci16 && s16_p4[gc_h][0] && (&s16_3_h[6:5]);
		assign cin16_p[gc_h][4] = ci16 && s16_p8_0;
		assign cin16_p[gc_h][5] = ci16 && s16_p8_0 && (&s16_3_h[10:9]);
		assign cin16_p[gc_h][6] = ci16 && s16_p8_0 && s16_p4[gc_h][2];
		assign cin16_p[gc_h][7] = ci16 && s16_p8_0 && s16_p4[gc_h][2] && (&s16_3_h[14:13]);
	end
	endgenerate

	/* the compare's fields to P4 */
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0] d32_3_r;
	(* max_fanout = 16 *) reg [2:0] op2, op3;
	(* extract_reset = "no" *) reg [15:0] p4_eq2 [0:3];
	(* extract_reset = "no" *) reg [15:0] p4_lt2 [0:3];
	(* extract_reset = "no" *) reg [3:0] p4_flt, p4_feq, p4_inv_eff;
	(* extract_reset = "no", shreg_extract = "no" *) reg [31:0] fa4;

	wire op3_use_base = (op3 != 3'd0) && (op3 != 3'd7);
	wire op3_nan_pass = (op3 == 3'd5);
	wire op3_always_1 = (op3 == 3'd7);

	wire [15:0] eq2_p3 [0:3];
	wire [15:0] lt2_p3 [0:3];
	generate
	for (gt = 0; gt < 4; gt = gt + 1) begin : g_cmp_p3
		wire [32:0] kb3_t = kb3[gt*33 +: 33];
		wire [32:0] ka32_t = ka32_3_r[gt];
		wire [24:0] z3_t   = z3_r[gt];
		wire [16:0] s16_t  = s16_3_r[gt];
		genvar gc2;
		for (gc2 = 0; gc2 < 15; gc2 = gc2 + 1) begin : g_c2
			wire [1:0] b2 = kb3_t[gc2*2 +: 2];
			wire [1:0] ad = ka32_t[gc2*2 +: 2];
			wire [1:0] xd = ~(ad ^ b2);
			wire eq_d32 = &xd;
			wire lt_d32 = (!ad[1] && b2[1]) || (xd[1] && !ad[0] && b2[0]);
			if (gc2 >= 12) begin : g_hi_c
				/* d24 and d16 are 0 in bits [29:24] */
				wire eq_z = (b2 == 2'b00);
				wire lt_z = (b2 != 2'b00);
				assign eq2_p3[gt][gc2] = sel3_d32_r[gt*2 + 1] ? eq_d32 : eq_z;
				assign lt2_p3[gt][gc2] = sel3_d32_r[gt*2 + 1] ? lt_d32 : lt_z;
			end else begin : g_lo_c
				wire [1:0] z0 = z3_t[1 + gc2*2 +: 2];
				wire [1:0] z1 = {z0[1] ^ z0[0], ~z0[0]};
				wire [1:0] xz0 = ~(z0 ^ b2);
				wire [1:0] xz1 = ~(z1 ^ b2);
				wire eq_24_0 = &xz0;
				wire lt_24_0 = (!z0[1] && b2[1]) || (xz0[1] && !z0[0] && b2[0]);
				wire eq_24_1 = &xz1;
				wire lt_24_1 = (!z1[1] && b2[1]) || (xz1[1] && !z1[0] && b2[0]);
				wire eq_24_q = cin24_p[gt[1]][gc2] ? eq_24_1 : eq_24_0;
				wire lt_24_q = cin24_p[gt[1]][gc2] ? lt_24_1 : lt_24_0;
				if (gc2 >= 8) begin : g_16z
					wire eq_const_mid = (sel3_d32_r[gt*2 + 1] && eq_d32) || (sel3_z_mid_r[gt] && (b2 == 2'b00)) || (sel3_o_mid_r[gt] && (b2 == 2'b11));
					wire lt_const_mid = (sel3_d32_r[gt*2 + 1] && lt_d32) || (sel3_z_mid_r[gt] && (b2 != 2'b00));
					assign eq2_p3[gt][gc2] = (sel3_q24_r[gt*2 + 1] && eq_24_q) || eq_const_mid;
					assign lt2_p3[gt][gc2] = (sel3_q24_r[gt*2 + 1] && lt_24_q) || lt_const_mid;
				end else begin : g_16q
					wire [1:0] s0 = s16_t[1 + gc2*2 +: 2];
					wire [1:0] s1 = {s0[1] ^ s0[0], ~s0[0]};
					wire [1:0] xs0 = ~(s0 ^ b2);
					wire [1:0] xs1 = ~(s1 ^ b2);
					wire eq_16_0 = &xs0;
					wire lt_16_0 = (!s0[1] && b2[1]) || (xs0[1] && !s0[0] && b2[0]);
					wire eq_16_1 = &xs1;
					wire lt_16_1 = (!s1[1] && b2[1]) || (xs1[1] && !s1[0] && b2[0]);
					wire eq_16_q = cin16_p[gt[1]][gc2] ? eq_16_1 : eq_16_0;
					wire lt_16_q = cin16_p[gt[1]][gc2] ? lt_16_1 : lt_16_0;
					wire eq_const_lo = (sel3_d32_r[gt*2] && eq_d32) || (sel3_z_lo_r[gt] && (b2 == 2'b00)) || (sel3_o_lo_r[gt] && (b2 == 2'b11));
					wire lt_const_lo = (sel3_d32_r[gt*2] && lt_d32) || (sel3_z_lo_r[gt] && (b2 != 2'b00));
					assign eq2_p3[gt][gc2] = (sel3_q16_r[gt] && eq_16_q) || (sel3_q24_r[gt*2] && eq_24_q) || eq_const_lo;
					assign lt2_p3[gt][gc2] = (sel3_q16_r[gt] && lt_16_q) || (sel3_q24_r[gt*2] && lt_24_q) || lt_const_lo;
				end
			end
		end
		/* Chunk 15 includes inverted sign bit [32] so signed < maps to unsigned < */
		wire [2:0] a3 = d32_3_r[gt] ? {!ka32_t[32], ka32_t[31:30]} : 3'b100;
		wire [2:0] b3 = {!kb3_t[32], kb3_t[31:30]};
		wire [2:0] x3 = ~(a3 ^ b3);
		assign eq2_p3[gt][15] = &x3;
		assign lt2_p3[gt][15] = (!a3[2] && b3[2]) || (x3[2] && !a3[1] && b3[1]) || (x3[2] && x3[1] && !a3[0] && b3[0]);
	end
	endgenerate
	wire unused_p4_tops = &{1'b0, z24_p4[0][5], z24_p4[1][5], s16_p4[0][3], s16_p4[1][3]};

	always @(posedge clk) begin
		op2 <= i_op;
		d32_3_r <= {4{d32_2_r[5]}};
		op3     <= op2;
		fa4 <= fa3;
		for (t = 0; t < 4; t = t + 1) begin
			p4_eq2[t]     <= eq2_p3[t];
			p4_lt2[t]     <= lt2_p3[t];
			p4_flt[t]     <= op3_use_base && !kn3[t] && (op3[2] ^ op3[0]);
			p4_feq[t]     <= op3_use_base && !kn3[t] && (op3[2] ^ op3[1]);
			p4_inv_eff[t] <= (op3_use_base && !kn3[t]) ? op3[2] : (op3_always_1 || (op3_nan_pass && kn3[t]));
		end
	end

	/* P4: 4-level binary tree over 16 chunks + 2-gate op collapse */
	generate
	for (gt = 0; gt < 4; gt = gt + 1) begin : g_cmp
		wire [15:0] ceq0 = p4_eq2[gt];
		wire [15:0] clt0 = p4_lt2[gt];
		wire [7:0] ceq1, clt1;
		wire [3:0] ceq2, clt2;
		wire [1:0] ceq3, clt3;
		genvar gn;
		for (gn = 0; gn < 8; gn = gn + 1) begin : g_l1
			assign ceq1[gn] = ceq0[2*gn+1] && ceq0[2*gn];
			assign clt1[gn] = clt0[2*gn+1] || (ceq0[2*gn+1] && clt0[2*gn]);
		end
		for (gn = 0; gn < 4; gn = gn + 1) begin : g_l2
			assign ceq2[gn] = ceq1[2*gn+1] && ceq1[2*gn];
			assign clt2[gn] = clt1[2*gn+1] || (ceq1[2*gn+1] && clt1[2*gn]);
		end
		for (gn = 0; gn < 2; gn = gn + 1) begin : g_l3
			assign ceq3[gn] = ceq2[2*gn+1] && ceq2[2*gn];
			assign clt3[gn] = clt2[2*gn+1] || (ceq2[2*gn+1] && clt2[2*gn]);
		end
		wire eq_full = ceq3[1] && ceq3[0];
		wire lt_full = clt3[1] || (ceq3[1] && clt3[0]);
		wire raw_cmp = (p4_flt[gt] && lt_full) || (p4_feq[gt] && eq_full);
		assign o_ok[gt] = p4_inv_eff[gt] ^ raw_cmp;
	end
	endgenerate

	(* extract_reset = "no", shreg_extract = "no" *) reg [31:0] fa5;
	always @(posedge clk) begin
		fa5 <= fa4;
	end
	assign o_w0 = {w5_c0[3], w5_c0[2], w5_c0[1], w5_c0[0]};
	assign o_w1 = {w5_c1[3], w5_c1[2], w5_c1[1], w5_c1[0]};
	assign o_w2 = {w5_c2[3], w5_c2[2], w5_c2[1], w5_c2[0]};
	assign o_w3 = {w5_c3[3], w5_c3[2], w5_c3[1], w5_c3[0]};
	assign o_wp = wp5;
	assign o_fa = fa5;

	wire unused_ok = &{1'b0, rst_n, unused_p4_tops, d_sm_co, t_sm_co, p16_nc, p24_nc, sam1_nc, t24_nc, w_nc, fa_nc, w5_add_nc, wp5_add_nc};
endmodule

/* verilator lint_on GENUNNAMED */
`default_nettype wire
`else
/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_fpre: the per-lane front of atg_tu_filter (P1 → P5): the
 * compare reference Dref (the lane's tc_value word) as unorm24 (as
 * atg_fmt_depth_u24), unorm16 (as atg_fmt_f2unorm with 16 bits) or the fp32
 * order key (atg_fmt_depth_key), the texels' keys, VkCompareOp i_op of Dref
 * against each texel (as atg_depth_pass: D32F a NaN on either side passes
 * NOT_EQUAL and ALWAYS only); the bilinear weights of the four texels
 * ((256 - fu or fu)(256 - fv or fv); without bilinear 65536 for texel 0)
 * and the pass's (fw or 256 - fw)(fl or 256 - fl); the LOD query's
 * magnitudes |tc_value[15:0]|, |[31:16]|.
 *
 * Pipelined, no stall: the inputs in cycle 1 (atg_tu_filter's P1),
 * o_ok in cycle 4 (combinational from P4's registers), the weights and
 * the magnitudes in cycle 5 (registers).
 * See spec/gpu/tu/atg_tu_filter.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_fpre #(
	parameter NEAREST = 0	/* nearest, one pass: the weights are constants (atg_tu_fsum's NEAREST) */
) (
	input wire clk,
	input wire rst_n,
	input wire [31:0] i_vw,	/* Dref, or the query's fixed-point values */
	input wire [127:0] i_lt,	/* the lane's texels */
	input wire [31:0] i_wl,	/* the lane's {fw, fl, fv, fu} */
	input wire i_bil,
	input wire i_p17,
	input wire i_p18,
	input wire i_d32,	/* D32F (else D24, or D16) */
	input wire i_d16,
	input wire [2:0] i_op,
	output wire [3:0] o_ok,
	output wire [67:0] o_w,	/* texel t's weight in [17t +: 17] */
	output wire [16:0] o_wp,
	output wire [31:0] o_fa
);
	`include "atg_depth.vh"
	integer i, t;

	/* ---- P1 → P2: Dref's conversions (as atg_fmt_depth_u24, atg_fmt_f2unorm
	 * with 16 bits and atg_fmt_depth_key), the texels' keys, the weights ---- */
	wire [7:0] de = i_vw[30:23];
	(* keep = "true" *) wire dnan = de == 8'hFF && i_vw[22:0] != 23'd0;
	wire [47:0] p24, p16;
	wire [4:0] t24;
	wire [5:0] sam1;
	wire [32:0] dkey;
	wire p24_nc, p16_nc, t24_nc, sam1_nc;

	/* m (2^24 − 1) and m (2^16 − 1), m the significand */
	am_sub #(.W(48)) u_p24 (.a({1'b1, i_vw[22:0], 24'd0}), .b({24'd0, 1'b1, i_vw[22:0]}),
		.bi(1'b0), .d(p24), .bo(p24_nc));
	am_sub #(.W(48)) u_p16 (.a({8'd0, 1'b1, i_vw[22:0], 16'd0}), .b({24'd0, 1'b1, i_vw[22:0]}),
		.bi(1'b0), .d(p16), .bo(p16_nc));
	am_sub #(.W(5)) u_t24 (.a(5'd30), .b(i_vw[27:23]), .bi(1'b0), .d(t24), .bo(t24_nc));
	am_sub #(.W(6)) u_sam1 (.a(6'd21), .b(i_vw[28:23]), .bi(1'b0), .d(sam1), .bo(sam1_nc));
	/* the fp32 order keys of Dref and of the four texels (fast 33b decoupled +1 prefix, <= 10 cmos3) */
	wire [31:0] key_in [0:4];
	wire [32:0] key_sm [0:4];
	assign key_in[0] = i_vw;
	assign key_in[1] = i_lt[31:0];
	assign key_in[2] = i_lt[63:32];
	assign key_in[3] = i_lt[95:64];
	assign key_in[4] = i_lt[127:96];

	genvar gk, gt;
	generate
	for (gk = 0; gk < 5; gk = gk + 1) begin : g_key
		wire [31:0] kf = key_in[gk];
		(* keep = "true" *) wire k_sub_lo = kf[31];
		(* keep = "true" *) wire k_sub_hi = kf[31];
		(* keep = "true" *) wire k_z_lo = (kf[30:23] == 8'd0);
		(* keep = "true" *) wire k_z_hi = (kf[30:23] == 8'd0);
		wire [32:0] k_neg_in = {2'b11, ~kf[30:0]};
		wire [7:0]  k_z4;
		genvar gn;
		for (gn = 0; gn < 7; gn = gn + 1) begin : g_kn
			assign k_z4[gn] = (kf[gn*4 +: 4] == 4'd0);
		end
		assign k_z4[7] = (kf[30:28] == 3'd0);
		wire k_p8_0  = k_z4[1] && k_z4[0];
		wire k_p8_1  = k_z4[3] && k_z4[2];
		wire k_p8_2  = k_z4[5] && k_z4[4];
		wire k_p16_0 = k_p8_1 && k_p8_0;
		wire [8:0] k_cin;
		assign k_cin[0] = 1'b1;
		assign k_cin[1] = k_z4[0];
		assign k_cin[2] = k_p8_0;
		assign k_cin[3] = k_p8_0 && k_z4[2];
		assign k_cin[4] = k_p16_0;
		assign k_cin[5] = k_p16_0 && k_z4[4];
		assign k_cin[6] = k_p16_0 && k_p8_2;
		assign k_cin[7] = k_p16_0 && k_p8_2 && k_z4[6];
		assign k_cin[8] = k_p16_0 && k_p8_2 && k_z4[7] && k_z4[6];
		wire [32:0] k_neg;
		for (gn = 0; gn < 8; gn = gn + 1) begin : g_ks
			wire [3:0] kn = k_neg_in[gn*4 +: 4];
			wire kc = k_cin[gn];
			assign k_neg[gn*4 + 0] = kn[0] ^ kc;
			assign k_neg[gn*4 + 1] = kn[1] ^ (kc && kn[0]);
			assign k_neg[gn*4 + 2] = kn[2] ^ (kc && kn[1] && kn[0]);
			assign k_neg[gn*4 + 3] = kn[3] ^ (kc && kn[2] && kn[1] && kn[0]);
		end
		assign k_neg[32] = k_neg_in[32] ^ k_cin[8];
		assign key_sm[gk] = {
			k_z_hi ? 17'd0 : (k_sub_hi ? k_neg[32:16] : {2'b00, kf[30:16]}),
			k_z_lo ? 16'd0 : (k_sub_lo ? k_neg[15:0]  : kf[15:0])
		};
	end
	endgenerate

	wire d_sm_co = 1'b0;
	wire [3:0] t_sm_co = 4'd0;
	assign dkey = key_sm[0];
	wire [32:0] tkey [0:3];
	assign tkey[0] = key_sm[1];
	assign tkey[1] = key_sm[2];
	assign tkey[2] = key_sm[3];
	assign tkey[3] = key_sm[4];

	wire [15:0] fan0, fan1;
	wire [5:0] w_nc;

	/* the LOD query's magnitudes */
	am_sub #(.W(16)) u_fa0 (.a(16'd0), .b(i_vw[15:0]), .bi(1'b0), .d(fan0), .bo(w_nc[4]));
	am_sub #(.W(16)) u_fa1 (.a(16'd0), .b(i_vw[31:16]), .bi(1'b0), .d(fan1), .bo(w_nc[5]));

	(* extract_reset = "no", max_fanout = 16 *) reg [47:0] p24_2, p16_2;
	(* extract_reset = "no", max_fanout = 16 *) reg [4:0] t24_2;
	(* extract_reset = "no", max_fanout = 16 *) reg [5:0] sam1_2;
	(* extract_reset = "no", shreg_extract = "no" *) reg [32:0] ka32_2;
	reg u24z2, u24o2, u16z2, u16o2;
	(* extract_reset = "no", shreg_extract = "no" *) reg [131:0] kb2;
	reg dnan2;
	reg [3:0] tnan2;
	(* extract_reset = "no", shreg_extract = "no" *) reg [31:0] fa2;
	/* texel t's key (D32F: the order key; D16, D24: the bits) and NaN */
	wire [131:0] kbw;
	wire [3:0] tnan_w;
	generate
	for (gt = 0; gt < 4; gt = gt + 1) begin : g_kb
		wire [30:0] tw = i_lt[gt*32 +: 31];	/* (the sign: in tkey) */
`ifndef SYNTH_KINTEX_ULTRASCALE
		(* dont_touch = "true" *)
`endif
		wire d32_lo  = i_d32;
`ifndef SYNTH_KINTEX_ULTRASCALE
		(* dont_touch = "true" *)
`endif
		wire d32_hi0 = i_d32;
`ifndef SYNTH_KINTEX_ULTRASCALE
		(* dont_touch = "true" *)
`endif
		wire d32_hi1 = i_d32;
`ifndef SYNTH_KINTEX_ULTRASCALE
		(* dont_touch = "true" *)
`endif
		wire d16_hi0 = i_d16;
		assign tnan_w[gt] = tw[30:23] == 8'hFF && tw[22:0] != 23'd0;
		assign kbw[gt*33 +: 16] = d32_lo ? tkey[gt][15:0] : tw[15:0];
		assign kbw[gt*33 + 16 +: 8] = d32_hi0 ? tkey[gt][23:16] : d16_hi0 ? 8'd0 : tw[23:16];
		assign kbw[gt*33 + 24 +: 9] = d32_hi1 ? tkey[gt][32:24] : 9'd0;
	end
	endgenerate
	always @(posedge clk) begin
		p24_2 <= p24;
		p16_2 <= p16;
		t24_2 <= t24;
		sam1_2 <= sam1;
		ka32_2 <= dkey;
		u24z2 <= de == 8'd0 || i_vw[31] || dnan || de < 8'd102;
		u24o2 <= de >= 8'd127;
		u16z2 <= i_vw[31] || dnan || de < 8'd103;
		u16o2 <= de >= 8'd127;
		kb2 <= kbw;
		dnan2 <= dnan;
		tnan2 <= tnan_w;
		fa2 <= {i_vw[31] ? fan1 : i_vw[31:16], i_vw[15] ? fan0 : i_vw[15:0]};
	end

	/* ---- P2 → P3 ---- */
	wire [71:0] z24;
	wire [47:0] s16;

	am_shift #(.W(72), .SW(5)) u_z24 (.a({p24_2, 24'd0}), .amt(t24_2), .left(1'b0),
		.arith(1'b0), .y(z24));
	am_shift #(.W(48), .SW(6)) u_s16 (.a(p16_2), .amt(sam1_2), .left(1'b0), .arith(1'b0),
		.y(s16));

	reg [47:0] m24, m16;
	always @(*)
		for (i = 0; i < 48; i = i + 1) begin
			m24[i] = (i + 24 >= {27'd0, t24_2}) && (i <= 22 || {27'd0, t24_2} >= i - 22);
			m16[i] = i[5:0] < sam1_2;
		end

	/* The weights: P1 → P2 the factors (256 − f or f), P2 → P5 the products
	 * (am_mul, 3 registers). */
	wire [17:0] w5 [0:3];
	wire [17:0] wp5;
	generate
	if (NEAREST != 0) begin : g_w_nearest
		/* Nearest, one pass: 65536 for texel 0 and W = 65536. */
		assign w5[0] = 18'h10000;
		assign w5[1] = 18'd0;
		assign w5[2] = 18'd0;
		assign w5[3] = 18'd0;
		assign wp5 = 18'h10000;
		assign w_nc[3:0] = 4'd0;
		wire unused_w = &{1'b0, i_wl, i_bil, i_p17, i_p18};
	end else begin : g_w_full
		wire [8:0] ru, rv, rw, rl;
		am_sub #(.W(9)) u_ru (.a(9'd256), .b({1'b0, i_wl[7:0]}), .bi(1'b0), .d(ru), .bo(w_nc[0]));
		am_sub #(.W(9)) u_rv (.a(9'd256), .b({1'b0, i_wl[15:8]}), .bi(1'b0), .d(rv), .bo(w_nc[1]));
		am_sub #(.W(9)) u_rl (.a(9'd256), .b({1'b0, i_wl[23:16]}), .bi(1'b0), .d(rl), .bo(w_nc[2]));
		am_sub #(.W(9)) u_rw (.a(9'd256), .b({1'b0, i_wl[31:24]}), .bi(1'b0), .d(rw), .bo(w_nc[3]));
		(* extract_reset = "no", shreg_extract = "no" *) reg [8:0] wu2 [0:3];
		(* extract_reset = "no", shreg_extract = "no" *) reg [8:0] wv2 [0:3];
		(* extract_reset = "no", shreg_extract = "no" *) reg [8:0] wa2, wb2;
		(* keep = "true" *) wire [3:0] bil_u = {4{i_bil}};
		(* keep = "true" *) wire [3:0] bil_v = {4{i_bil}};
		integer tw;
		always @(posedge clk) begin
			for (tw = 0; tw < 4; tw = tw + 1) begin
				/* texel tw's bilinear factors (without bilinear 256 × 256 for texel 0) */
				wu2[tw] <= !bil_u[tw] ? (tw == 0 ? 9'd256 : 9'd0) : tw[0] ? {1'b0, i_wl[7:0]} : ru;
				wv2[tw] <= !bil_v[tw] ? 9'd256 : tw[1] ? {1'b0, i_wl[15:8]} : rv;
			end
			wa2 <= i_p17 ? {1'b0, i_wl[31:24]} : rw;
			wb2 <= i_p18 ? {1'b0, i_wl[23:16]} : rl;
		end
		for (gt = 0; gt < 4; gt = gt + 1) begin : g_w
			am_mul #(.AW(9), .BW(9), .SIGNED(0), .LAT(3)) u_w (
				.clk(clk), .en(1'b1), .a(wu2[gt]), .b(wv2[gt]), .p(w5[gt])
			);
		end
		am_mul #(.AW(9), .BW(9), .SIGNED(0), .LAT(3)) u_wp (
			.clk(clk), .en(1'b1), .a(wa2), .b(wb2), .p(wp5)
		);
	end
	endgenerate

	reg [24:0] z3;	/* bits 71:47 */
	reg st24_3, st16_3;
	reg [16:0] s16_3;	/* bits 16:0 */
	(* extract_reset = "no", shreg_extract = "no" *) reg [32:0] ka32_3;
	(* max_fanout = 16 *) reg sel3_d32, sel3_q16, sel3_q24, sel3_z_lo, sel3_o_lo, sel3_z_mid, sel3_o_mid;
	(* extract_reset = "no", shreg_extract = "no" *) reg [131:0] kb3;
	reg [3:0] kn3;
	(* extract_reset = "no", shreg_extract = "no" *) reg [31:0] fa3;
	(* max_fanout = 16 *) reg d32_2, d32_3, d16_2;
	always @(posedge clk) begin
		z3 <= z24[71:47];
		st24_3 <= (p24_2 & m24) != 48'd0;
		s16_3 <= s16[16:0];
		st16_3 <= (p16_2 & m16) != 48'd0;
		{ka32_3, kb3, fa3} <= {ka32_2, kb2, fa2};
		sel3_d32   <= d32_2;
		sel3_q16   <= !d32_2 &&  d16_2 && !u16z2 && !u16o2;
		sel3_q24   <= !d32_2 && !d16_2 && !u24z2 && !u24o2;
		sel3_z_lo  <= !d32_2 && (d16_2 ? u16z2 : u24z2);
		sel3_o_lo  <= !d32_2 && (d16_2 ? (!u16z2 && u16o2) : (!u24z2 && u24o2));
		sel3_z_mid <= !d32_2 && (d16_2 || u24z2);
		sel3_o_mid <= !d32_2 && !d16_2 && !u24z2 && u24o2;
		for (t = 0; t < 4; t = t + 1)
			kn3[t] <= d32_2 && (dnan2 || tnan2[t]);
	end

	/* ---- P3 → P4: parallel carry-select 16-chunk compare pre-stage (<= 11 cmos3) ---- */
	wire ci24 = z3[0] && (st24_3 || z3[1]);
	wire [11:0] cin24;
	wire [5:0] z24_p4;
	genvar gq24;
	generate
	for (gq24 = 0; gq24 < 6; gq24 = gq24 + 1) begin : g_q24_p4
		assign z24_p4[gq24] = &z3[1 + gq24*4 +: 4];
	end
	endgenerate
	wire z24_p8_0 = z24_p4[1] && z24_p4[0];
	wire z24_p8_1 = z24_p4[3] && z24_p4[2];
	assign cin24[0]  = ci24;
	assign cin24[1]  = ci24 && (&z3[2:1]);
	assign cin24[2]  = ci24 && z24_p4[0];
	assign cin24[3]  = ci24 && z24_p4[0] && (&z3[6:5]);
	assign cin24[4]  = ci24 && z24_p8_0;
	assign cin24[5]  = ci24 && z24_p8_0 && (&z3[10:9]);
	assign cin24[6]  = ci24 && z24_p8_0 && z24_p4[2];
	assign cin24[7]  = ci24 && z24_p8_0 && z24_p4[2] && (&z3[14:13]);
	assign cin24[8]  = ci24 && z24_p8_0 && z24_p8_1;
	assign cin24[9]  = ci24 && z24_p8_0 && z24_p8_1 && (&z3[18:17]);
	assign cin24[10] = ci24 && z24_p8_0 && z24_p8_1 && z24_p4[4];
	assign cin24[11] = ci24 && z24_p8_0 && z24_p8_1 && z24_p4[4] && (&z3[22:21]);

	wire ci16 = s16_3[0] && (st16_3 || s16_3[1]);
	wire [7:0] cin16;
	wire [3:0] s16_p4;
	generate
	for (gq24 = 0; gq24 < 4; gq24 = gq24 + 1) begin : g_q16_p4
		assign s16_p4[gq24] = &s16_3[1 + gq24*4 +: 4];
	end
	endgenerate
	wire s16_p8_0 = s16_p4[1] && s16_p4[0];
	assign cin16[0] = ci16;
	assign cin16[1] = ci16 && (&s16_3[2:1]);
	assign cin16[2] = ci16 && s16_p4[0];
	assign cin16[3] = ci16 && s16_p4[0] && (&s16_3[6:5]);
	assign cin16[4] = ci16 && s16_p8_0;
	assign cin16[5] = ci16 && s16_p8_0 && (&s16_3[10:9]);
	assign cin16[6] = ci16 && s16_p8_0 && s16_p4[2];
	assign cin16[7] = ci16 && s16_p8_0 && s16_p4[2] && (&s16_3[14:13]);

	/* the compare's fields to P4 */
	(* max_fanout = 16 *) reg [2:0] op2, op3;
	(* extract_reset = "no" *) reg [15:0] p4_eq2 [0:3];
	(* extract_reset = "no" *) reg [15:0] p4_lt2 [0:3];
	(* extract_reset = "no" *) reg [3:0] p4_flt, p4_feq, p4_inv_eff;
	(* extract_reset = "no", shreg_extract = "no" *) reg [31:0] fa4;

	wire op3_use_base = (op3 != 3'd0) && (op3 != 3'd7);
	wire op3_nan_pass = (op3 == 3'd5);
	wire op3_always_1 = (op3 == 3'd7);

	wire [15:0] eq2_p3 [0:3];
	wire [15:0] lt2_p3 [0:3];
	generate
	for (gt = 0; gt < 4; gt = gt + 1) begin : g_cmp_p3
		wire [32:0] kb3_t = kb3[gt*33 +: 33];
		genvar gc2;
		for (gc2 = 0; gc2 < 15; gc2 = gc2 + 1) begin : g_c2
			wire [1:0] b2 = kb3_t[gc2*2 +: 2];
			wire [1:0] ad = ka32_3[gc2*2 +: 2];
			wire [1:0] xd = ~(ad ^ b2);
			wire eq_d32 = &xd;
			wire lt_d32 = (!ad[1] && b2[1]) || (xd[1] && !ad[0] && b2[0]);
			if (gc2 >= 12) begin : g_hi_c
				/* d24 and d16 are 0 in bits [29:24] */
				wire eq_z = (b2 == 2'b00);
				wire lt_z = (b2 != 2'b00);
				assign eq2_p3[gt][gc2] = d32_3 ? eq_d32 : eq_z;
				assign lt2_p3[gt][gc2] = d32_3 ? lt_d32 : lt_z;
			end else begin : g_lo_c
				wire [1:0] z0 = z3[1 + gc2*2 +: 2];
				wire [1:0] z1 = {z0[1] ^ z0[0], ~z0[0]};
				wire [1:0] xz0 = ~(z0 ^ b2);
				wire [1:0] xz1 = ~(z1 ^ b2);
				wire eq_24_0 = &xz0;
				wire lt_24_0 = (!z0[1] && b2[1]) || (xz0[1] && !z0[0] && b2[0]);
				wire eq_24_1 = &xz1;
				wire lt_24_1 = (!z1[1] && b2[1]) || (xz1[1] && !z1[0] && b2[0]);
				wire eq_24_q = cin24[gc2] ? eq_24_1 : eq_24_0;
				wire lt_24_q = cin24[gc2] ? lt_24_1 : lt_24_0;
				if (gc2 >= 8) begin : g_16z
					wire eq_const_mid = (sel3_d32 && eq_d32) || (sel3_z_mid && (b2 == 2'b00)) || (sel3_o_mid && (b2 == 2'b11));
					wire lt_const_mid = (sel3_d32 && lt_d32) || (sel3_z_mid && (b2 != 2'b00));
					assign eq2_p3[gt][gc2] = (sel3_q24 && eq_24_q) || eq_const_mid;
					assign lt2_p3[gt][gc2] = (sel3_q24 && lt_24_q) || lt_const_mid;
				end else begin : g_16q
					wire [1:0] s0 = s16_3[1 + gc2*2 +: 2];
					wire [1:0] s1 = {s0[1] ^ s0[0], ~s0[0]};
					wire [1:0] xs0 = ~(s0 ^ b2);
					wire [1:0] xs1 = ~(s1 ^ b2);
					wire eq_16_0 = &xs0;
					wire lt_16_0 = (!s0[1] && b2[1]) || (xs0[1] && !s0[0] && b2[0]);
					wire eq_16_1 = &xs1;
					wire lt_16_1 = (!s1[1] && b2[1]) || (xs1[1] && !s1[0] && b2[0]);
					wire eq_16_q = cin16[gc2] ? eq_16_1 : eq_16_0;
					wire lt_16_q = cin16[gc2] ? lt_16_1 : lt_16_0;
					wire eq_const_lo = (sel3_d32 && eq_d32) || (sel3_z_lo && (b2 == 2'b00)) || (sel3_o_lo && (b2 == 2'b11));
					wire lt_const_lo = (sel3_d32 && lt_d32) || (sel3_z_lo && (b2 != 2'b00));
					assign eq2_p3[gt][gc2] = (sel3_q16 && eq_16_q) || (sel3_q24 && eq_24_q) || eq_const_lo;
					assign lt2_p3[gt][gc2] = (sel3_q16 && lt_16_q) || (sel3_q24 && lt_24_q) || lt_const_lo;
				end
			end
		end
		/* Chunk 15 includes inverted sign bit [32] so signed < maps to unsigned < */
		wire [2:0] a3 = d32_3 ? {!ka32_3[32], ka32_3[31:30]} : 3'b100;
		wire [2:0] b3 = {!kb3_t[32], kb3_t[31:30]};
		wire [2:0] x3 = ~(a3 ^ b3);
		assign eq2_p3[gt][15] = &x3;
		assign lt2_p3[gt][15] = (!a3[2] && b3[2]) || (x3[2] && !a3[1] && b3[1]) || (x3[2] && x3[1] && !a3[0] && b3[0]);
	end
	endgenerate
	wire unused_p4_tops = &{1'b0, z24_p4[5], s16_p4[3]};

	always @(posedge clk) begin
		{d32_2, d16_2, op2} <= {i_d32, i_d16, i_op};
		{d32_3, op3}        <= {d32_2, op2};
		fa4 <= fa3;
		for (t = 0; t < 4; t = t + 1) begin
			p4_eq2[t]     <= eq2_p3[t];
			p4_lt2[t]     <= lt2_p3[t];
			p4_flt[t]     <= op3_use_base && !kn3[t] && (op3[2] ^ op3[0]);
			p4_feq[t]     <= op3_use_base && !kn3[t] && (op3[2] ^ op3[1]);
			p4_inv_eff[t] <= (op3_use_base && !kn3[t]) ? op3[2] : (op3_always_1 || (op3_nan_pass && kn3[t]));
		end
	end

	/* P4: 4-level binary tree over 16 chunks + 2-gate op collapse */
	generate
	for (gt = 0; gt < 4; gt = gt + 1) begin : g_cmp
		wire [15:0] ceq0 = p4_eq2[gt];
		wire [15:0] clt0 = p4_lt2[gt];
		wire [7:0] ceq1, clt1;
		wire [3:0] ceq2, clt2;
		wire [1:0] ceq3, clt3;
		genvar gn;
		for (gn = 0; gn < 8; gn = gn + 1) begin : g_l1
			assign ceq1[gn] = ceq0[2*gn+1] && ceq0[2*gn];
			assign clt1[gn] = clt0[2*gn+1] || (ceq0[2*gn+1] && clt0[2*gn]);
		end
		for (gn = 0; gn < 4; gn = gn + 1) begin : g_l2
			assign ceq2[gn] = ceq1[2*gn+1] && ceq1[2*gn];
			assign clt2[gn] = clt1[2*gn+1] || (ceq1[2*gn+1] && clt1[2*gn]);
		end
		for (gn = 0; gn < 2; gn = gn + 1) begin : g_l3
			assign ceq3[gn] = ceq2[2*gn+1] && ceq2[2*gn];
			assign clt3[gn] = clt2[2*gn+1] || (ceq2[2*gn+1] && clt2[2*gn]);
		end
		wire eq_full = ceq3[1] && ceq3[0];
		wire lt_full = clt3[1] || (ceq3[1] && clt3[0]);
		wire raw_cmp = (p4_flt[gt] && lt_full) || (p4_feq[gt] && eq_full);
		assign o_ok[gt] = p4_inv_eff[gt] ^ raw_cmp;
	end
	endgenerate

	(* extract_reset = "no", shreg_extract = "no" *) reg [31:0] fa5;
	always @(posedge clk) begin
		fa5 <= fa4;
	end
	assign o_w = {w5[3][16:0], w5[2][16:0], w5[1][16:0], w5[0][16:0]};
	assign o_wp = wp5[16:0];
	assign o_fa = fa5;

	wire unused_ok = &{1'b0, rst_n, unused_p4_tops, d_sm_co, t_sm_co, p16_nc, p24_nc, sam1_nc, t24_nc, w_nc, s16[47:17], z24[46:0], wp5[17], w5[0][17], w5[1][17],
		w5[2][17], w5[3][17]};
endmodule

`default_nettype wire
`endif
