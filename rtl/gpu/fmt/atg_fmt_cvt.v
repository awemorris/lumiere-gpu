/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_fmt_cvt: one component of a texel to 32 bits, pipelined: bit for
 * bit atg_fmt_comp (its combinational form) of (i_raw, i_inf, i_k, i_sten)
 * (mk/fmtmodel.py unpack; spec/gpu/fmt/atg_fmt.md): UNORM and SNORM to
 * the nearest fp32, the 16-bit, packed unsigned and E5B9G9R9 floats
 * exactly, integers zero or sign extended, sRGB R, G, B through
 * atg_srgb_dec and A as UNORM, the stencil aspect, and the constants of
 * the components a format does not have.
 *
 * One conversion a cycle, no stall: the inputs in cycle 0, o_val in cycle
 * 7 (a register).  Stages: U1 (the component's place and width, the
 * constant results) R0; U1b (the field and its mask) R1; U2 (SNORM's magnitude, the inputs of the
 * normalisations, the integer and sRGB results) R2; U3 (UNORM's repeated
 * bits; the 10-bit leading zeros of the floats) R3; U3b (UNORM's leading
 * zeros) R3b; U4 (UNORM normalised; the 16-bit, packed and E5 floats) R4;
 * U5 (UNORM's rounding, SNORM's sign, the selection) R5.
 * See spec/gpu/fmt/atg_fmt_cvt.md.
 */

`timescale 1ns / 1ps
`default_nettype none

(* rom_style = "distributed" *)
module atg_fmt_cvt (
	input wire clk,
	input wire rst_n,
	input wire [127:0] i_raw,
	input wire [67:0] i_inf,	/* the format's atg_fmt_info word */
	input wire [1:0] i_k,	/* the component */
	input wire i_sten,	/* the stencil aspect */
	output reg [31:0] o_val
);
	`include "atg_fmt_info.vh"
	`include "atg_srgb.vh"
	wire u_neg_nc, u_wm1_nc, u_e5b_nc, u_hexp_nc, u_hden_nc, u_e5x_nc, u_q_nc, u_e127_nc,
		u_e126_nc;	/* the carries not used */
	integer i;

	/* The result's kinds (the selection of U5). */
	localparam [2:0] K_CST = 3'd0, K_DIR = 3'd1, K_UN = 3'd2, K_SN = 3'd3, K_HF = 3'd4,
		K_E5 = 3'd5;

	/* Named active-high reset net so asic-lint excludes it from data fanout checks */
	(* keep = "true" *) wire rst_sync = !rst_n;

	/* ---- U1 ---- */
	wire [1:0] k_cval, k_wp;
`ifdef SYNTH_KINTEX7
	genvar gk;
	generate
	for (gk = 0; gk < 2; gk = gk + 1) begin : g_k_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_kc (.I0(i_k[gk]), .O(k_cval[gk]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_kw (.I0(i_k[gk]), .O(k_wp[gk]));
	end
	endgenerate
`else
	assign k_cval = i_k;
	assign k_wp   = i_k;
`endif

	wire [2:0] ty = i_inf[11:9];
	wire isint = ty == ATG_FMT_UINT || ty == ATG_FMT_SINT;
	reg cst_u1;
	reg [31:0] cval_u1;
	reg [6:0] pos;
	always @(*) begin
		cst_u1 = 1'b1;
		if (!i_inf[0] || i_inf[14])
			cval_u1 = k_cval == 2'd3 ? 32'h3F800000 : 32'd0;
		else if (i_sten)
			cval_u1 = k_cval == 2'd3 ? (i_inf[13] ? 32'd1 : 32'h3F800000) :
				k_cval == 2'd0 && i_inf[13] ? {24'd0, i_raw[31:24]} : 32'd0;
		else if ({1'b0, k_cval} >= i_inf[8:6])
			cval_u1 = k_cval == 2'd3 ? (isint ? 32'd1 : 32'h3F800000) : 32'd0;
		else begin
			cval_u1 = 32'd0;
			cst_u1 = 1'b0;
		end
		case (k_wp)
		2'd0: pos = i_inf[22:16];
		2'd1: pos = i_inf[35:29];
		2'd2: pos = i_inf[48:42];
		default: pos = i_inf[61:55];
		endcase
	end

	function [7:0] sel_byte16;
		input [127:0] raw;
		input [2:0]   off;
		input [3:0]   bpos;
		case (bpos)
		4'd0:  sel_byte16 = raw[8*0  + off*8 +: 8];
		4'd1:  sel_byte16 = raw[8*1  + off*8 +: 8];
		4'd2:  sel_byte16 = raw[8*2  + off*8 +: 8];
		4'd3:  sel_byte16 = raw[8*3  + off*8 +: 8];
		4'd4:  sel_byte16 = raw[8*4  + off*8 +: 8];
		4'd5:  sel_byte16 = raw[8*5  + off*8 +: 8];
		4'd6:  sel_byte16 = raw[8*6  + off*8 +: 8];
		4'd7:  sel_byte16 = raw[8*7  + off*8 +: 8];
		4'd8:  sel_byte16 = raw[8*8  + off*8 +: 8];
		4'd9:  sel_byte16 = raw[8*9  + off*8 +: 8];
		4'd10: sel_byte16 = raw[8*10 + off*8 +: 8];
		4'd11: sel_byte16 = (off >= 3'd5) ? 8'd0 : raw[8*11 + off*8 +: 8];
		4'd12: sel_byte16 = (off >= 3'd4) ? 8'd0 : raw[8*12 + off*8 +: 8];
		4'd13: sel_byte16 = (off >= 3'd3) ? 8'd0 : raw[8*13 + off*8 +: 8];
		4'd14: sel_byte16 = (off >= 3'd2) ? 8'd0 : raw[8*14 + off*8 +: 8];
		default: sel_byte16 = (off >= 3'd1) ? 8'd0 : raw[127:120];
		endcase
	endfunction

	(* keep = "true", equivalent_register_removal = "no" *) reg cst0_0, cst0_1, cst0_2, cst0_3, cst0_k;
	reg cval0_hi_one, cval0_lsb;
	reg [7:1] cval0_st;
	(* ram_style = "registers" *) reg [127:0] raw0;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] pos0_hi [0:4], pos0_hi_b [0:4], pos0_hi_2a, pos0_hi_2b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] pos0_lo [0:10];
	(* keep = "true", equivalent_register_removal = "no" *) reg [23:0] w0_packed, w0_uw_pa, w0_uw_pb;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] ty0_0, ty0_1, ty0_2, ty0_3, ty0_k;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] ty0_sn0, ty0_sn1, ty0_sn2, ty0_uw, ty0_snmin, ty0_he, ty0_x;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] k0_0, k0_w0, k0_w1, k0_w2, k0_w3, k0_uw_a0, k0_uw_a1, k0_uw_b;
	reg [4:0] e5e0;
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			cst0_0 <= 1'b0;
			cst0_1 <= 1'b0;
			cst0_2 <= 1'b0;
			cst0_3 <= 1'b0;
			cst0_k <= 1'b0;
			cval0_hi_one <= 1'b0;
			cval0_lsb <= 1'b0;
			cval0_st <= 7'd0;
			raw0 <= 128'd0;
			for (i = 0; i < 5; i = i + 1) begin
				pos0_hi[i] <= 4'd0;
				pos0_hi_b[i] <= 4'd0;
			end
			pos0_hi_2a <= 4'd0; pos0_hi_2b <= 4'd0;
			for (i = 0; i < 11; i = i + 1)
				pos0_lo[i] <= 3'd0;
			w0_packed <= 24'd0;
			w0_uw_pa  <= 24'd0;
			w0_uw_pb  <= 24'd0;
			ty0_0 <= 3'd0;
			ty0_1 <= 3'd0;
			ty0_2 <= 3'd0;
			ty0_3 <= 3'd0;
			ty0_k <= 3'd0;
			ty0_sn0 <= 3'd0;
			ty0_sn1 <= 3'd0;
			ty0_sn2 <= 3'd0;
			ty0_uw <= 3'd0;
			ty0_snmin <= 3'd0;
			ty0_he <= 3'd0;
			ty0_x <= 3'd0;
			k0_0 <= 2'd0;
			k0_w0 <= 2'd0;
			k0_w1 <= 2'd0;
			k0_w2 <= 2'd0;
			k0_w3 <= 2'd0;
			k0_uw_a0 <= 2'd0;
			k0_uw_a1 <= 2'd0;
			k0_uw_b  <= 2'd0;
			e5e0 <= 5'd0;
		end else begin
			cst0_0 <= cst_u1;
			cst0_1 <= cst_u1;
			cst0_2 <= cst_u1;
			cst0_3 <= cst_u1;
			cst0_k <= cst_u1;
			cval0_hi_one <= cval_u1[29];
			cval0_lsb <= cval_u1[0];
			cval0_st <= cval_u1[7:1];
			raw0 <= i_raw;
			for (i = 0; i < 5; i = i + 1) begin
				pos0_hi[i] <= pos[6:3];
				pos0_hi_b[i] <= pos[6:3];
			end
			pos0_hi_2a <= pos[6:3]; pos0_hi_2b <= pos[6:3];
			for (i = 0; i < 11; i = i + 1)
				pos0_lo[i] <= pos[2:0];
			w0_packed <= {i_inf[67:62], i_inf[54:49], i_inf[41:36], i_inf[28:23]};
			w0_uw_pa  <= {i_inf[67:62], i_inf[54:49], i_inf[41:36], i_inf[28:23]};
			w0_uw_pb  <= {i_inf[67:62], i_inf[54:49], i_inf[41:36], i_inf[28:23]};
			ty0_0 <= ty;
			ty0_1 <= ty;
			ty0_2 <= ty;
			ty0_3 <= ty;
			ty0_k <= ty;
			ty0_sn0 <= ty;
			ty0_sn1 <= ty;
			ty0_sn2 <= ty;
			ty0_uw <= ty;
			ty0_snmin <= ty;
			ty0_he <= ty;
			ty0_x <= ty;
			k0_0 <= i_k;
			k0_w0 <= i_k;
			k0_w1 <= i_k;
			k0_w2 <= i_k;
			k0_w3 <= i_k;
			k0_uw_a0 <= i_k;
			k0_uw_a1 <= i_k;
			k0_uw_b  <= i_k;
			e5e0 <= i_raw[31:27];
		end
	end

	/* ---- U1b: the field (byte-window select + 3-bit select) + component width select ---- */
	wire [5:0] w0_0 = (k0_w0 == 2'd0) ? w0_packed[5:0] : (k0_w0 == 2'd1) ? w0_packed[11:6] : (k0_w0 == 2'd2) ? w0_packed[17:12] : w0_packed[23:18];
	wire [5:0] w0_1 = (k0_w1 == 2'd0) ? w0_packed[5:0] : (k0_w1 == 2'd1) ? w0_packed[11:6] : (k0_w1 == 2'd2) ? w0_packed[17:12] : w0_packed[23:18];
	wire [5:0] w0_2 = (k0_w2 == 2'd0) ? w0_packed[5:0] : (k0_w2 == 2'd1) ? w0_packed[11:6] : (k0_w2 == 2'd2) ? w0_packed[17:12] : w0_packed[23:18];
	wire [5:0] w0_3  = (k0_w3   == 2'd0) ? w0_packed[5:0] : (k0_w3   == 2'd1) ? w0_packed[11:6] : (k0_w3   == 2'd2) ? w0_packed[17:12] : w0_packed[23:18];
	wire [5:0] w0_uwa = {
		(k0_uw_a1 == 2'd0) ? w0_uw_pa[5:3] : (k0_uw_a1 == 2'd1) ? w0_uw_pa[11:9] : (k0_uw_a1 == 2'd2) ? w0_uw_pa[17:15] : w0_uw_pa[23:21],
		(k0_uw_a0 == 2'd0) ? w0_uw_pa[2:0] : (k0_uw_a0 == 2'd1) ? w0_uw_pa[8:6]  : (k0_uw_a0 == 2'd2) ? w0_uw_pa[14:12] : w0_uw_pa[20:18]
	};
	wire [5:0] w0_uwb = (k0_uw_b == 2'd0) ? w0_uw_pb[5:0] : (k0_uw_b == 2'd1) ? w0_uw_pb[11:6] : (k0_uw_b == 2'd2) ? w0_uw_pb[17:12] : w0_uw_pb[23:18];
	wire [39:0] raw0_win;
	genvar gsb_w;
	generate
	for (gsb_w = 0; gsb_w < 5; gsb_w = gsb_w + 1) begin : g_raw_win
		if (gsb_w == 2) begin : g_sb2
			wire [7:0] sb_lo0 = sel_byte16(raw0, 3'd2, pos0_hi[2]);
			wire [7:0] sb_lo1 = sel_byte16(raw0, 3'd2, pos0_hi_2a);
			wire [7:0] sb_hi0 = sel_byte16(raw0, 3'd2, pos0_hi_b[2]);
			wire [7:0] sb_hi1 = sel_byte16(raw0, 3'd2, pos0_hi_2b);
			assign raw0_win[8 * 2 +: 8] = {sb_hi1[7:6], sb_hi0[5:4], sb_lo1[3:2], sb_lo0[1:0]};
			wire unused_sb2 = &{1'b0, sb_hi1[5:0], sb_hi0[7:6], sb_hi0[3:0], sb_lo1[7:4], sb_lo1[1:0], sb_lo0[7:2]};
		end else begin : g_sb_oth
			wire [7:0] sb_lo = sel_byte16(raw0, gsb_w[2:0], pos0_hi[gsb_w]);
			wire [7:0] sb_hi = sel_byte16(raw0, gsb_w[2:0], pos0_hi_b[gsb_w]);
			assign raw0_win[8 * gsb_w +: 8] = {sb_hi[7:4], sb_lo[3:0]};
			wire unused_sb = &{1'b0, sb_hi[3:0], sb_lo[7:4]};
		end
	end
	endgenerate
	wire [31:0] fsel_w;
	genvar gf;
	generate
	for (gf = 0; gf < 32; gf = gf + 1) begin : g_fsel
		wire [7:0] sl8 = raw0_win[gf +: 8];
		assign fsel_w[gf] = sl8[pos0_lo[gf / 3]];
	end
	endgenerate
	wire [7:0] fsel_0 = fsel_w[7:0];
	wire [15:0] fsel_lo = fsel_w[15:0];
	wire [15:0] fsel_hi = fsel_w[31:16];

	reg [7:0] msk_u1_0, msk_u1_1, msk_u1_2, msk_u1_3;
	always @(*) begin
		for (i = 0; i < 8; i = i + 1)
			msk_u1_0[i] = i[5:0] < w0_0;
		for (i = 8; i < 16; i = i + 1)
			msk_u1_1[i - 8] = i[5:0] < w0_1;
		for (i = 16; i < 24; i = i + 1)
			msk_u1_2[i - 16] = i[5:0] < w0_2;
		for (i = 24; i < 32; i = i + 1)
			msk_u1_3[i - 24] = i[5:0] < w0_3;
	end

	wire [15:0] msk_u1_lo = {msk_u1_1, msk_u1_0};
	wire [15:0] msk_u1_hi = {msk_u1_3, msk_u1_2};

	wire [5:0] wm1_u1;
	am_sub #(.W(6)) u_wm1_stage1 (.a(w0_uwa), .b(6'd1), .bi(1'b0), .d(wm1_u1), .bo(u_wm1_nc));
	wire [5:0] uw_u1 = (ty0_uw == ATG_FMT_SNORM) ? wm1_u1 : (ty0_uw == ATG_FMT_SRGB) ? 6'd8 : w0_uwb;
	reg [3:0] uw_code_u1;
	always @(*)
		case (uw_u1)
		6'd1: uw_code_u1 = 4'd1;
		6'd2: uw_code_u1 = 4'd2;
		6'd4: uw_code_u1 = 4'd3;
		6'd5: uw_code_u1 = 4'd4;
		6'd6: uw_code_u1 = 4'd5;
		6'd7: uw_code_u1 = 4'd6;
		6'd8: uw_code_u1 = 4'd7;
		6'd10: uw_code_u1 = 4'd8;
		6'd11: uw_code_u1 = 4'd9;
		6'd15: uw_code_u1 = 4'd10;
		6'd16: uw_code_u1 = 4'd11;
		default: uw_code_u1 = 4'd0;
		endcase
	reg [3:0] uw_code1;

	(* keep = "true", equivalent_register_removal = "no" *) reg cst1_0_lo, cst1_0_hi, cst1_1_lo, cst1_1_hi, cst1_2_lo, cst1_2_hi, cst1_3_lo, cst1_3_hi, cst1_k;
	reg [31:0] cval1;
	(* ram_style = "registers", keep = "true", equivalent_register_removal = "no" *) reg [15:0] fld1_lo_a, fld1_lo_b;
	(* ram_style = "registers" *) reg [15:0] fld1_hi;
	(* ram_style = "registers", keep = "true", equivalent_register_removal = "no" *) reg [7:0] fld1_srgb_0, fld1_srgb_1, fld1_srgb_2, fld1_srgb_3, fld1_srgb_4, fld1_srgb_5, fld1_srgb_6, fld1_srgb_7;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] w1_msk_lo_a, w1_msk_lo_b, w1_msk_hi_a, w1_msk_hi_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] w1_ctrl_a, w1_ctrl_he, w1_ctrl_x;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] w1_ctrl_b_lo0, w1_ctrl_b_lo1, w1_ctrl_b_hi0, w1_ctrl_b_hi1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] w1_ctrl_b_lo0_hi, w1_ctrl_b_lo1_hi, w1_ctrl_b_hi0_hi, w1_ctrl_b_hi1_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] ty1_0, ty1_1, ty1_2, ty1_3, ty1_k;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] ty1_sn0, ty1_sn1, ty1_sn2, ty1_uw, ty1_snmin, ty1_he, ty1_x;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] k1_0, k1_1, k1_2, k1_3;
	reg [4:0] e5e1;
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			cst1_0_lo <= 1'b0; cst1_0_hi <= 1'b0;
			cst1_1_lo <= 1'b0; cst1_1_hi <= 1'b0;
			cst1_2_lo <= 1'b0; cst1_2_hi <= 1'b0;
			cst1_3_lo <= 1'b0; cst1_3_hi <= 1'b0;
			cst1_k <= 1'b0;
			cval1 <= 32'd0;
			fld1_lo_a <= 16'd0; fld1_lo_b <= 16'd0;
			fld1_hi <= 16'd0;
			fld1_srgb_0 <= 8'd0;
			fld1_srgb_1 <= 8'd0;
			fld1_srgb_2 <= 8'd0;
			fld1_srgb_3 <= 8'd0;
			fld1_srgb_4 <= 8'd0;
			fld1_srgb_5 <= 8'd0;
			fld1_srgb_6 <= 8'd0;
			fld1_srgb_7 <= 8'd0;
			w1_msk_lo_a <= 6'd0; w1_msk_lo_b <= 6'd0;
			w1_msk_hi_a <= 6'd0; w1_msk_hi_b <= 6'd0;
			w1_ctrl_a <= 6'd0; w1_ctrl_he <= 6'd0; w1_ctrl_x <= 6'd0;
			w1_ctrl_b_lo0 <= 6'd0; w1_ctrl_b_lo1 <= 6'd0;
			w1_ctrl_b_hi0 <= 6'd0; w1_ctrl_b_hi1 <= 6'd0;
			w1_ctrl_b_lo0_hi <= 4'd0; w1_ctrl_b_lo1_hi <= 4'd0;
			w1_ctrl_b_hi0_hi <= 4'd0; w1_ctrl_b_hi1_hi <= 4'd0;
			uw_code1 <= 4'd0;
			ty1_0 <= 3'd0;
			ty1_1 <= 3'd0;
			ty1_2 <= 3'd0;
			ty1_3 <= 3'd0;
			ty1_k <= 3'd0;
			ty1_sn0 <= 3'd0;
			ty1_sn1 <= 3'd0;
			ty1_sn2 <= 3'd0;
			ty1_uw <= 3'd0;
			ty1_snmin <= 3'd0;
			ty1_he <= 3'd0;
			ty1_x <= 3'd0;
			k1_0 <= 2'd0;
			k1_1 <= 2'd0;
			k1_2 <= 2'd0;
			k1_3 <= 2'd0;
			e5e1 <= 5'd0;
		end else begin
			cst1_0_lo <= cst0_0; cst1_0_hi <= cst0_0;
			cst1_1_lo <= cst0_1; cst1_1_hi <= cst0_1;
			cst1_2_lo <= cst0_2; cst1_2_hi <= cst0_2;
			cst1_3_lo <= cst0_3; cst1_3_hi <= cst0_3;
			cst1_k <= cst0_k;
			cval1 <= {2'd0, {7{cval0_hi_one}}, 15'd0, cval0_st, cval0_lsb};
			fld1_lo_a <= fsel_lo & msk_u1_lo;
			fld1_lo_b <= fsel_lo & msk_u1_lo;
			fld1_lo_b <= fsel_lo & msk_u1_lo;
			fld1_hi <= fsel_hi & msk_u1_hi;
			fld1_srgb_0 <= fsel_0 & msk_u1_0;
			fld1_srgb_1 <= fsel_0 & msk_u1_0;
			fld1_srgb_2 <= fsel_0 & msk_u1_0;
			fld1_srgb_3 <= fsel_0 & msk_u1_0;
			fld1_srgb_4 <= fsel_0 & msk_u1_0;
			fld1_srgb_5 <= fsel_0 & msk_u1_0;
			fld1_srgb_6 <= fsel_0 & msk_u1_0;
			fld1_srgb_7 <= fsel_0 & msk_u1_0;
			w1_msk_lo_a <= w0_0; w1_msk_lo_b <= w0_0;
			w1_msk_hi_a <= w0_2; w1_msk_hi_b <= w0_2;
			w1_ctrl_a <= w0_1; w1_ctrl_he <= w0_1; w1_ctrl_x <= w0_1;
			w1_ctrl_b_lo0 <= w0_3; w1_ctrl_b_lo1 <= w0_3;
			w1_ctrl_b_hi0 <= w0_3; w1_ctrl_b_hi1 <= w0_3;
			w1_ctrl_b_lo0_hi <= w0_3[3:0]; w1_ctrl_b_lo1_hi <= w0_3[3:0];
			w1_ctrl_b_hi0_hi <= w0_3[3:0]; w1_ctrl_b_hi1_hi <= w0_3[3:0];
			uw_code1 <= uw_code_u1;
			ty1_0 <= ty0_0;
			ty1_1 <= ty0_1;
			ty1_2 <= ty0_2;
			ty1_3 <= ty0_3;
			ty1_k <= ty0_k;
			ty1_sn0 <= ty0_sn0;
			ty1_sn1 <= ty0_sn1;
			ty1_sn2 <= ty0_sn2;
			ty1_uw <= ty0_uw;
			ty1_snmin <= ty0_snmin;
			ty1_he <= ty0_he;
			ty1_x <= ty0_x;
			k1_0 <= k0_0;
			k1_1 <= k0_0;
			k1_2 <= k0_0;
			k1_3 <= k0_0;
			e5e1 <= e5e0;
		end
	end

	/* ---- U2 ---- */
	wire [31:0] fld1 = {fld1_hi, fld1_lo_a};
	wire w8_a = w1_ctrl_a == 6'd8;
	wire w8_b = w1_ctrl_b_lo0 == 6'd8;
	wire w8_r = w1_msk_lo_a == 6'd8;
	wire neg_0 = w8_a ? fld1_lo_a[7] : fld1_lo_a[15];
	wire neg_1 = w8_b ? fld1_lo_b[7] : fld1_lo_b[15];
	wire neg_reg = w8_r ? fld1_lo_b[7] : fld1_lo_b[15];
	wire [15:0] n16;

	am_sub #(.W(16)) u_neg (.a(16'd0), .b(fld1_lo_b), .bi(1'b0), .d(n16), .bo(u_neg_nc));

	wire sn_neg_lo = (ty1_sn0 == ATG_FMT_SNORM) && neg_0;
	wire sn_neg_hi = (ty1_sn1 == ATG_FMT_SNORM) && neg_0;

	wire sn_1 = ty1_sn1 == ATG_FMT_SNORM;
	wire sn_2 = ty1_sn2 == ATG_FMT_SNORM;
	wire sn_min = ty1_snmin == ATG_FMT_SNORM;

	wire snmin = sn_min && (w8_a ? (fld1_lo_a[7:0] == 8'h80) : (fld1_lo_a == 16'h8000));
	/* Compute UNORM/SNORM magnitude uc_u2 in U2 so R2 replicates uc2 FFs cleanly */
	wire [3:0] uc_u2_0l = sn_neg_lo ? n16[3:0] : fld1_lo_a[3:0];
	wire [3:0] uc_u2_0h = sn_neg_hi ? n16[7:4] : fld1_lo_a[7:4];
	wire [7:0] uc_u2_1  = sn_1 ? (neg_1 ? (w8_b ? 8'd0 : n16[15:8]) : fld1_lo_a[15:8]) : fld1_lo_a[15:8];
	wire [7:0] uc_u2_2  = sn_2 ? 8'd0 : fld1_hi[7:0];
	wire [23:0] uc_u2   = {uc_u2_2, uc_u2_1, uc_u2_0h, uc_u2_0l};

	/* the inputs of the one normalisation of the floats */
	wire [4:0] he = ty1_he == ATG_FMT_SFLOAT ? fld1[14:10] : w1_ctrl_he == 6'd11 ? fld1[10:6] : fld1[9:5];
	wire [9:0] x = ty1_x == ATG_FMT_SFLOAT ? fld1[9:0] : ty1_x == ATG_FMT_UFLOAT ?
		(w1_ctrl_x == 6'd11 ? {fld1[5:0], 4'd0} : {fld1[4:0], 5'd0}) : {1'b0, fld1[8:0]};
	wire hs = ty1_k == ATG_FMT_SFLOAT && fld1[15];
	/* SINT: the field's top bit (w - 1) above it */
	wire [32:0] fx = {fld1_hi, fld1_lo_b, 1'b0};
	wire [15:0] fx_l16 = fx[15:0];
	wire [15:0] fx_h16 = fx[31:16];
	reg [15:0] msk2_lo;
	reg [15:0] msk2_hi;
	always @(*) begin
		for (i = 0; i < 8; i = i + 1)
			msk2_lo[i] = i[5:0] < w1_msk_lo_a;
		for (i = 8; i < 16; i = i + 1)
			msk2_lo[i] = i[5:0] < w1_msk_lo_b;
		for (i = 16; i < 24; i = i + 1)
			msk2_hi[i - 16] = i[5:0] < w1_msk_hi_a;
		for (i = 24; i < 32; i = i + 1)
			msk2_hi[i - 16] = i[5:0] < w1_msk_hi_b;
	end
	wire fx_s_lo0 = w1_ctrl_b_lo0[5] ? fx[32] : (w1_ctrl_b_lo0[4] ? fx_h16[w1_ctrl_b_lo0_hi] : fx_l16[w1_ctrl_b_lo0[3:0]]);
	wire fx_s_lo1 = w1_ctrl_b_lo1[5] ? fx[32] : (w1_ctrl_b_lo1[4] ? fx_h16[w1_ctrl_b_lo1_hi] : fx_l16[w1_ctrl_b_lo1[3:0]]);
	wire fx_s_hi0 = w1_ctrl_b_hi0[5] ? fx[32] : (w1_ctrl_b_hi0[4] ? fx_h16[w1_ctrl_b_hi0_hi] : fx_l16[w1_ctrl_b_hi0[3:0]]);
	wire fx_s_hi1 = w1_ctrl_b_hi1[5] ? fx[32] : (w1_ctrl_b_hi1[4] ? fx_h16[w1_ctrl_b_hi1_hi] : fx_l16[w1_ctrl_b_hi1[3:0]]);
	wire [15:0] sint_lo = {fld1_lo_b[15:8] | (fx_s_lo1 ? ~msk2_lo[15:8] : 8'd0),
	                       fld1_lo_b[7:0]  | (fx_s_lo0 ? ~msk2_lo[7:0]  : 8'd0)};
	wire [15:0] sint_hi = {fld1_hi[15:8] | (fx_s_hi1 ? ~msk2_hi[15:8] : 8'd0),
	                       fld1_hi[7:0]  | (fx_s_hi0 ? ~msk2_hi[7:0]  : 8'd0)};

	(* rom_style = "distributed" *) wire [31:0] srgb_0 = atg_srgb_dec(fld1_srgb_0);
	(* rom_style = "distributed" *) wire [31:0] srgb_1 = atg_srgb_dec(fld1_srgb_1);
	(* rom_style = "distributed" *) wire [31:0] srgb_2 = atg_srgb_dec(fld1_srgb_2);
	(* rom_style = "distributed" *) wire [31:0] srgb_3 = atg_srgb_dec(fld1_srgb_3);
	(* rom_style = "distributed" *) wire [31:0] srgb_4 = atg_srgb_dec(fld1_srgb_4);
	(* rom_style = "distributed" *) wire [31:0] srgb_5 = atg_srgb_dec(fld1_srgb_5);
	(* rom_style = "distributed" *) wire [31:0] srgb_6 = atg_srgb_dec(fld1_srgb_6);
	(* rom_style = "distributed" *) wire [31:0] srgb_7 = atg_srgb_dec(fld1_srgb_7);

	wire [31:0] srgb_val = {srgb_7[31:28], srgb_6[27:24], srgb_5[23:20], srgb_4[19:16],
		srgb_3[15:12], srgb_2[11:8], srgb_1[7:4], srgb_0[3:0]};

	reg [2:0] kind_u2;
	reg [7:0] dir_u2_0, dir_u2_1, dir_u2_2, dir_u2_3;
	always @(*) begin
		kind_u2 = K_DIR;
		if (cst1_k) begin
			kind_u2 = K_CST;
		end else
			case (ty1_k)
			ATG_FMT_UNORM: kind_u2 = K_UN;
			ATG_FMT_SNORM: kind_u2 = K_SN;
			ATG_FMT_UINT: ;
			ATG_FMT_SINT: ;
			ATG_FMT_SFLOAT: kind_u2 = w1_ctrl_a == 6'd32 ? K_DIR : K_HF;
			ATG_FMT_SRGB:
				if (k1_3 == 2'd3)
					kind_u2 = K_UN;
			ATG_FMT_UFLOAT: kind_u2 = K_HF;
			default: kind_u2 = K_E5;
			endcase

		dir_u2_0[3:0] = cst1_0_lo ? cval1[3:0] :
			(ty1_0 == ATG_FMT_SINT) ? sint_lo[3:0] :
			(ty1_0 == ATG_FMT_SRGB && k1_0 != 2'd3) ? srgb_val[3:0] : fld1_lo_b[3:0];
		dir_u2_0[7:4] = cst1_0_hi ? cval1[7:4] :
			(ty1_0 == ATG_FMT_SINT) ? sint_lo[7:4] :
			(ty1_0 == ATG_FMT_SRGB && k1_0 != 2'd3) ? srgb_val[7:4] : fld1_lo_b[7:4];

		dir_u2_1[3:0] = cst1_1_lo ? cval1[11:8] :
			(ty1_1 == ATG_FMT_SINT) ? sint_lo[11:8] :
			(ty1_1 == ATG_FMT_SRGB && k1_1 != 2'd3) ? srgb_val[11:8] : fld1_lo_b[11:8];
		dir_u2_1[7:4] = cst1_1_hi ? cval1[15:12] :
			(ty1_1 == ATG_FMT_SINT) ? sint_lo[15:12] :
			(ty1_1 == ATG_FMT_SRGB && k1_1 != 2'd3) ? srgb_val[15:12] : fld1_lo_b[15:12];

		dir_u2_2[3:0] = cst1_2_lo ? cval1[19:16] :
			(ty1_2 == ATG_FMT_SINT) ? sint_hi[3:0] :
			(ty1_2 == ATG_FMT_SRGB && k1_2 != 2'd3) ? srgb_val[19:16] : fld1_hi[3:0];
		dir_u2_2[7:4] = cst1_2_hi ? cval1[23:20] :
			(ty1_2 == ATG_FMT_SINT) ? sint_hi[7:4] :
			(ty1_2 == ATG_FMT_SRGB && k1_2 != 2'd3) ? srgb_val[23:20] : fld1_hi[7:4];

		dir_u2_3[3:0] = cst1_3_lo ? cval1[27:24] :
			(ty1_3 == ATG_FMT_SINT) ? sint_hi[11:8] :
			(ty1_3 == ATG_FMT_SRGB && k1_3 != 2'd3) ? srgb_val[27:24] : fld1_hi[11:8];
		dir_u2_3[7:4] = cst1_3_hi ? cval1[31:28] :
			(ty1_3 == ATG_FMT_SINT) ? sint_hi[15:12] :
			(ty1_3 == ATG_FMT_SRGB && k1_3 != 2'd3) ? srgb_val[31:28] : fld1_hi[15:12];
	end
	wire [7:0] e5b;

	am_add #(.W(8)) u_e5b (.a(8'd112), .b({3'd0, e5e1}), .ci(1'b0), .s(e5b), .co(u_e5b_nc));

	wire [3:0] uw_code_u2 = uw_code1;

	(* max_fanout = 16 *) reg [2:0] kind2;
	(* keep = "true" *) reg [7:0] dir2_0, dir2_1, dir2_2, dir2_3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] uc2_lo_0, uc2_lo_1, uc2_lo_2, uc2_lo_3, uc2_lo_4, uc2_lo_5, uc2_lo_6, uc2_lo_7;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] uc2_lo_8, uc2_lo_9, uc2_lo_10, uc2_lo_11, uc2_lo_12, uc2_lo_13, uc2_lo_14, uc2_lo_15;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] uc2_hi_0, uc2_hi_1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] uw_code2_0, uw_code2_1, uw_code2_2, uw_code2_3, uw_code2_4, uw_code2_5, uw_code2_6, uw_code2_7, uw_code2_8, uw_code2_9, uw_code2_10, uw_code2_11, uw_code2_12, uw_code2_13, uw_code2_14, uw_code2_15;
	reg neg2, snmin2, hs2;
	reg [4:0] he2;
	reg [9:0] x2;
	reg [7:0] e5b2;
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			kind2 <= 3'd0;
			dir2_0 <= 8'd0;
			dir2_1 <= 8'd0;
			dir2_2 <= 8'd0;
			dir2_3 <= 8'd0;
			uc2_lo_0 <= 16'd0; uc2_lo_1 <= 16'd0; uc2_lo_2 <= 16'd0; uc2_lo_3 <= 16'd0;
			uc2_lo_4 <= 16'd0; uc2_lo_5 <= 16'd0; uc2_lo_6 <= 16'd0; uc2_lo_7 <= 16'd0;
			uc2_lo_8 <= 16'd0; uc2_lo_9 <= 16'd0; uc2_lo_10 <= 16'd0; uc2_lo_11 <= 16'd0;
			uc2_lo_12 <= 16'd0; uc2_lo_13 <= 16'd0; uc2_lo_14 <= 16'd0; uc2_lo_15 <= 16'd0;
			uc2_hi_0 <= 8'd0; uc2_hi_1 <= 8'd0;
			uw_code2_0 <= 4'd0;
			uw_code2_1 <= 4'd0;
			uw_code2_2 <= 4'd0;
			uw_code2_3 <= 4'd0;
			uw_code2_4 <= 4'd0;
			uw_code2_5 <= 4'd0;
			uw_code2_6 <= 4'd0;
			uw_code2_7 <= 4'd0;
			uw_code2_8 <= 4'd0;
			uw_code2_9 <= 4'd0;
			uw_code2_10 <= 4'd0;
			uw_code2_11 <= 4'd0;
			uw_code2_12 <= 4'd0;
			uw_code2_13 <= 4'd0;
			uw_code2_14 <= 4'd0;
			uw_code2_15 <= 4'd0;
			neg2 <= 1'b0;
			snmin2 <= 1'b0;
			he2 <= 5'd0;
			x2 <= 10'd0;
			hs2 <= 1'b0;
			e5b2 <= 8'd0;
		end else begin
			kind2 <= kind_u2;
			dir2_0 <= dir_u2_0;
			dir2_1 <= dir_u2_1;
			dir2_2 <= dir_u2_2;
			dir2_3 <= dir_u2_3;
			uc2_lo_0 <= uc_u2[15:0]; uc2_lo_1 <= uc_u2[15:0]; uc2_lo_2 <= uc_u2[15:0]; uc2_lo_3 <= uc_u2[15:0];
			uc2_lo_4 <= uc_u2[15:0]; uc2_lo_5 <= uc_u2[15:0]; uc2_lo_6 <= uc_u2[15:0]; uc2_lo_7 <= uc_u2[15:0];
			uc2_lo_8 <= uc_u2[15:0]; uc2_lo_9 <= uc_u2[15:0]; uc2_lo_10 <= uc_u2[15:0]; uc2_lo_11 <= uc_u2[15:0];
			uc2_lo_12 <= uc_u2[15:0]; uc2_lo_13 <= uc_u2[15:0]; uc2_lo_14 <= uc_u2[15:0]; uc2_lo_15 <= uc_u2[15:0];
			uc2_hi_0 <= uc_u2[23:16]; uc2_hi_1 <= uc_u2[23:16];
			uw_code2_0 <= uw_code_u2;
			uw_code2_1 <= uw_code_u2;
			uw_code2_2 <= uw_code_u2;
			uw_code2_3 <= uw_code_u2;
			uw_code2_4 <= uw_code_u2;
			uw_code2_5 <= uw_code_u2;
			uw_code2_6 <= uw_code_u2;
			uw_code2_7 <= uw_code_u2;
			uw_code2_8 <= uw_code_u2;
			uw_code2_9 <= uw_code_u2;
			uw_code2_10 <= uw_code_u2;
			uw_code2_11 <= uw_code_u2;
			uw_code2_12 <= uw_code_u2;
			uw_code2_13 <= uw_code_u2;
			uw_code2_14 <= uw_code_u2;
			uw_code2_15 <= uw_code_u2;
			neg2 <= neg_reg;
			snmin2 <= snmin;
			he2 <= he;
			x2 <= x;
			hs2 <= hs;
			e5b2 <= e5b;
		end
	end

	/* ---- U3: c / (2^w - 1) is 0.ccc... (atg_fmt_unorm), the repeated bits;
	 * precompute 6-nibble LZ for U3b and 10-bit leading zeros of floats ---- */
	function [79:0] calc_r;
		input [3:0] code;
		input [23:0] u;
		case (code)
		4'd1: calc_r = {80{u[0]}};
		4'd2: calc_r = {40{u[1:0]}};
		4'd3: calc_r = {20{u[3:0]}};
		4'd4: calc_r = {16{u[4:0]}};
		4'd5: calc_r = {u[5:0], {12{u[5:0]}}, u[5:4]};
		4'd6: calc_r = {u[6:0], {10{u[6:0]}}, u[6:4]};
		4'd7: calc_r = {10{u[7:0]}};
		4'd8: calc_r = {8{u[9:0]}};
		4'd9: calc_r = {u[10:0], {6{u[10:0]}}, u[10:8]};
		4'd10: calc_r = {u[14:0], {4{u[14:0]}}, u[14:10]};
		4'd11: calc_r = {5{u[15:0]}};
		default: calc_r = {u, u, u, u[23:16]};
		endcase
	endfunction

	wire [79:0] r_full_0  = calc_r(uw_code2_0,  {uc2_hi_0, uc2_lo_0});
	wire [79:0] r_full_1  = calc_r(uw_code2_1,  {uc2_hi_0, uc2_lo_1});
	wire [79:0] r_full_2  = calc_r(uw_code2_2,  {uc2_hi_0, uc2_lo_2});
	wire [79:0] r_full_3  = calc_r(uw_code2_3,  {uc2_hi_0, uc2_lo_3});
	wire [79:0] r_full_4  = calc_r(uw_code2_4,  {uc2_hi_0, uc2_lo_4});
	wire [79:0] r_full_5  = calc_r(uw_code2_5,  {uc2_hi_0, uc2_lo_5});
	wire [79:0] r_full_6  = calc_r(uw_code2_6,  {uc2_hi_0, uc2_lo_6});
	wire [79:0] r_full_7  = calc_r(uw_code2_7,  {uc2_hi_0, uc2_lo_7});
	wire [79:0] r_full_8  = calc_r(uw_code2_8,  {uc2_hi_1, uc2_lo_8});
	wire [79:0] r_full_9  = calc_r(uw_code2_9,  {uc2_hi_1, uc2_lo_9});
	wire [79:0] r_full_10 = calc_r(uw_code2_10, {uc2_hi_1, uc2_lo_10});
	wire [79:0] r_full_11 = calc_r(uw_code2_11, {uc2_hi_1, uc2_lo_11});
	wire [79:0] r_full_12 = calc_r(uw_code2_12, {uc2_hi_1, uc2_lo_12});
	wire [79:0] r_full_13 = calc_r(uw_code2_13, {uc2_hi_1, uc2_lo_13});
	wire [79:0] r_full_14 = calc_r(uw_code2_14, {uc2_hi_1, uc2_lo_14});
	wire [79:0] r_full_15 = calc_r(uw_code2_15, {uc2_hi_1, uc2_lo_15});

	wire [79:0] r_u3 = {
		r_full_15[79:75], r_full_14[74:70], r_full_13[69:65], r_full_12[64:60],
		r_full_11[59:55], r_full_10[54:50], r_full_9[49:45], r_full_8[44:40],
		r_full_7[39:35], r_full_6[34:30], r_full_5[29:25], r_full_4[24:20],
		r_full_3[19:15], r_full_2[14:10], r_full_1[9:5], r_full_0[4:0]
	};

	/* Precompute 6-nibble LZ in U3 from r_u3[79:56] to keep U3b <= 13 cmos3 */
	wire [5:0] nib_nz_u3;
	wire [11:0] nib_lz_u3;
	genvar gn;
	generate
	for (gn = 0; gn < 6; gn = gn + 1) begin : g_nib_lz
		wire [3:0] nb = r_u3[79 - 4*gn -: 4];
		assign nib_nz_u3[gn] = |nb;
		assign nib_lz_u3[2*gn +: 2] = nb[3] ? 2'd0 : nb[2] ? 2'd1 : nb[1] ? 2'd2 : 2'd3;
	end
	endgenerate

	/* Parallel-prefix 1-hot leading-zero encoder for x2[9:0] */
	wire [9:0] hx_p1 = x2 | {1'b0, x2[9:1]};
	wire [9:0] hx_p2 = hx_p1 | {2'b0, hx_p1[9:2]};
	wire [9:0] hx_p4 = hx_p2 | {4'b0, hx_p2[9:4]};
	wire [9:0] hx_p8 = hx_p4 | {8'b0, hx_p4[9:8]};
	wire [9:0] hx_1h = x2 & ~{1'b0, hx_p8[9:1]};
	reg [3:0] hlz_u3;
	always @(*) begin
		hlz_u3 = 4'd0;
		for (i = 0; i < 10; i = i + 1)
			if (hx_1h[9 - i])
				hlz_u3 = hlz_u3 | i[3:0];
	end

	(* max_fanout = 16 *) reg [2:0] kind3;
	(* keep = "true" *) reg [7:0] dir3_0, dir3_1, dir3_2, dir3_3;
	reg [79:0] rr3;
	reg [5:0] nib_nz3;
	reg [11:0] nib_lz3;
	reg neg3, snmin3, hs3;
	reg [4:0] he3;
	reg [9:0] x3;
	reg [3:0] hlz3;
	reg [7:0] e5b3;
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			kind3 <= 3'd0;
			dir3_0 <= 8'd0;
			dir3_1 <= 8'd0;
			dir3_2 <= 8'd0;
			dir3_3 <= 8'd0;
			rr3 <= 80'd0;
			nib_nz3 <= 6'd0;
			nib_lz3 <= 12'd0;
			neg3 <= 1'b0;
			snmin3 <= 1'b0;
			hs3 <= 1'b0;
			he3 <= 5'd0;
			x3 <= 10'd0;
			hlz3 <= 4'd0;
			e5b3 <= 8'd0;
		end else begin
			kind3 <= kind2;
			dir3_0 <= dir2_0;
			dir3_1 <= dir2_1;
			dir3_2 <= dir2_2;
			dir3_3 <= dir2_3;
			rr3 <= r_u3;
			nib_nz3 <= nib_nz_u3;
			nib_lz3 <= nib_lz_u3;
			neg3 <= neg2;
			snmin3 <= snmin2;
			hs3 <= hs2;
			he3 <= he2;
			x3 <= x2;
			hlz3 <= hlz_u3;
			e5b3 <= e5b2;
		end
	end

	/* ---- U3b: UNORM's leading zeros (registered 6-nibble LZ reduction) ---- */
	wire found_u3 = |nib_nz3;
	wire [5:0] nib_hit_u3;
	assign nib_hit_u3[0] = nib_nz3[0];
	assign nib_hit_u3[1] = !nib_nz3[0] && nib_nz3[1];
	assign nib_hit_u3[2] = !nib_nz3[0] && !nib_nz3[1] && nib_nz3[2];
	assign nib_hit_u3[3] = !nib_nz3[0] && !nib_nz3[1] && !nib_nz3[2] && nib_nz3[3];
	assign nib_hit_u3[4] = !nib_nz3[0] && !nib_nz3[1] && !nib_nz3[2] && !nib_nz3[3] && nib_nz3[4];
	assign nib_hit_u3[5] = !nib_nz3[0] && !nib_nz3[1] && !nib_nz3[2] && !nib_nz3[3] && !nib_nz3[4] && nib_nz3[5];

	wire [2:0] lz_hi_u3 = {
		nib_hit_u3[4] || nib_hit_u3[5],
		nib_hit_u3[2] || nib_hit_u3[3],
		nib_hit_u3[1] || nib_hit_u3[3] || nib_hit_u3[5]
	};
	wire [1:0] lz_lo_u3 =
		({2{nib_hit_u3[0]}} & nib_lz3[1:0])  |
		({2{nib_hit_u3[1]}} & nib_lz3[3:2])  |
		({2{nib_hit_u3[2]}} & nib_lz3[5:4])  |
		({2{nib_hit_u3[3]}} & nib_lz3[7:6])  |
		({2{nib_hit_u3[4]}} & nib_lz3[9:8])  |
		({2{nib_hit_u3[5]}} & nib_lz3[11:10]);
	wire [4:0] lz_u3 = {lz_hi_u3, lz_lo_u3};

	wire [9:0] fsh_u3b;
	wire [7:0] hexp_u3b, hden_u3b, e5x_u3b;
	wire [3:0] hden_lo4_u3b;
	am_shift #(.W(10), .SW(4)) u_hf (.a(x3), .amt(hlz3), .left(1'b1), .arith(1'b0), .y(fsh_u3b));
	am_sub #(.W(4)) u_hden_lo (.a(4'd0), .b(hlz3), .bi(1'b0), .d(hden_lo4_u3b), .bo(u_hden_nc));
	assign hexp_u3b = {he3[4], {3{~he3[4]}}, he3[3:0]};
	assign hden_u3b = (hlz3 == 4'd0) ? 8'd112 : {4'b0110, hden_lo4_u3b};
	assign u_hexp_nc = 1'b0;
	am_sub #(.W(8)) u_e5x (.a(e5b3), .b({4'd0, hlz3}), .bi(1'b0), .d(e5x_u3b), .bo(u_e5x_nc));

	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] kind3b_0, kind3b_1, kind3b_2, kind3b_3, kind3b_e5_e, kind3b_e5_f0, kind3b_e5_f1, kind3b_out;
	(* keep = "true" *) reg [7:0] dir3b_0, dir3b_1, dir3b_2, dir3b_3;
	reg [47:0] r3_hi;
	reg r_low_or;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] lz3_e127, lz3_e126, lz3_st0, lz3_st1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] lz3_un_c0, lz3_un_c1, lz3_un_c2, lz3_un_c3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] lz3_un_f0a, lz3_un_f0b, lz3_un_f1a, lz3_un_f1b, lz3_un_f2a, lz3_un_f2b, lz3_un_f3a, lz3_un_f3b, lz3_un_f4a, lz3_un_f4b, lz3_un_f5a, lz3_un_f5b;
	reg found3, neg3b, snmin3b, hs3b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] he3b_lo, he3b_hi;
	reg [9:0] x3b;
	(* keep = "true", equivalent_register_removal = "no" *) reg x3b_nz_lo, x3b_nz_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg x3b_lo9_nz_e, x3b_lo9_nz_f;
	reg [8:0] fsh3b;
	reg [7:0] hexp3b, hden3b, e5x3b;
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			kind3b_0 <= 3'd0; kind3b_1 <= 3'd0; kind3b_2 <= 3'd0; kind3b_3 <= 3'd0;
			kind3b_e5_e <= 3'd0; kind3b_e5_f0 <= 3'd0; kind3b_e5_f1 <= 3'd0; kind3b_out <= 3'd0;
			dir3b_0 <= 8'd0;
			dir3b_1 <= 8'd0;
			dir3b_2 <= 8'd0;
			dir3b_3 <= 8'd0;
			r3_hi <= 48'd0;
			r_low_or <= 1'b0;
			lz3_e127 <= 5'd0; lz3_e126 <= 5'd0;
			lz3_st0 <= 5'd0; lz3_st1 <= 5'd0;
			lz3_un_c0 <= 2'd0; lz3_un_c1 <= 2'd0; lz3_un_c2 <= 2'd0; lz3_un_c3 <= 2'd0;
			lz3_un_f0a <= 3'd0; lz3_un_f0b <= 3'd0; lz3_un_f1a <= 3'd0; lz3_un_f1b <= 3'd0;
			lz3_un_f2a <= 3'd0; lz3_un_f2b <= 3'd0; lz3_un_f3a <= 3'd0; lz3_un_f3b <= 3'd0;
			lz3_un_f4a <= 3'd0; lz3_un_f4b <= 3'd0; lz3_un_f5a <= 3'd0; lz3_un_f5b <= 3'd0;
			found3 <= 1'b0;
			neg3b <= 1'b0;
			snmin3b <= 1'b0;
			hs3b <= 1'b0;
			he3b_lo <= 5'd0; he3b_hi <= 5'd0;
			x3b <= 10'd0;
			x3b_nz_lo <= 1'b0; x3b_nz_hi <= 1'b0;
			x3b_lo9_nz_e <= 1'b0;
			x3b_lo9_nz_f <= 1'b0;
			fsh3b <= 9'd0;
			hexp3b <= 8'd0;
			hden3b <= 8'd0;
			e5x3b <= 8'd0;
		end else begin
			kind3b_0 <= kind3; kind3b_1 <= kind3; kind3b_2 <= kind3; kind3b_3 <= kind3;
			kind3b_e5_e <= kind3; kind3b_e5_f0 <= kind3; kind3b_e5_f1 <= kind3; kind3b_out <= kind3;
			dir3b_0 <= dir3_0;
			dir3b_1 <= dir3_1;
			dir3b_2 <= dir3_2;
			dir3b_3 <= dir3_3;
			r3_hi <= rr3[79:32];
			r_low_or <= |rr3[31:8];
			lz3_e127 <= lz_u3; lz3_e126 <= lz_u3;
			lz3_st0 <= lz_u3; lz3_st1 <= lz_u3;
			lz3_un_c0 <= lz_u3[4:3]; lz3_un_c1 <= lz_u3[4:3];
			lz3_un_c2 <= lz_u3[4:3]; lz3_un_c3 <= lz_u3[4:3];
			lz3_un_f0a <= lz_u3[2:0]; lz3_un_f0b <= lz_u3[2:0];
			lz3_un_f1a <= lz_u3[2:0]; lz3_un_f1b <= lz_u3[2:0];
			lz3_un_f2a <= lz_u3[2:0]; lz3_un_f2b <= lz_u3[2:0];
			lz3_un_f3a <= lz_u3[2:0]; lz3_un_f3b <= lz_u3[2:0];
			lz3_un_f4a <= lz_u3[2:0]; lz3_un_f4b <= lz_u3[2:0];
			lz3_un_f5a <= lz_u3[2:0]; lz3_un_f5b <= lz_u3[2:0];
			found3 <= found_u3;
			neg3b <= neg3;
			snmin3b <= snmin3;
			hs3b <= hs3;
			he3b_lo <= he3; he3b_hi <= he3;
			x3b <= x3;
			x3b_nz_lo <= (x3 != 10'd0);
			x3b_nz_hi <= (x3 != 10'd0);
			x3b_lo9_nz_e <= (x3[8:0] != 9'd0);
			x3b_lo9_nz_f <= (x3[8:0] != 9'd0);
			fsh3b <= fsh_u3b[8:0];
			hexp3b <= hexp_u3b;
			hden3b <= hden_u3b;
			e5x3b <= e5x_u3b;
		end
	end

	/* ---- U4 ---- */
	/* Split 24-bit normalisation (r3_hi[46:0] << lz)[46:23] into 8-bit coarse mux + 6-bit am_shift slices */
	wire [31:0] r_coarse;
	assign r_coarse[31:24] = (lz3_un_c3 == 2'd0) ? r3_hi[46:39] : (lz3_un_c3 == 2'd1) ? r3_hi[38:31] : r3_hi[30:23];
	assign r_coarse[23:16] = (lz3_un_c2 == 2'd0) ? r3_hi[38:31] : (lz3_un_c2 == 2'd1) ? r3_hi[30:23] : r3_hi[22:15];
	assign r_coarse[15:8]  = (lz3_un_c1 == 2'd0) ? r3_hi[30:23] : (lz3_un_c1 == 2'd1) ? r3_hi[22:15] : r3_hi[14:7];
	assign r_coarse[7:0]   = (lz3_un_c0 == 2'd0) ? r3_hi[22:15] : (lz3_un_c0 == 2'd1) ? r3_hi[14:7]  : {r3_hi[6:0], 1'b0};

	wire [8:0] um_sl5_hi, um_sl5_lo, um_sl4_hi, um_sl4_lo, um_sl3_hi, um_sl3_lo;
	wire [8:0] um_sl2_hi, um_sl2_lo, um_sl1_hi, um_sl1_lo, um_sl0_hi, um_sl0_lo;
	am_shift #(.W(9), .SW(3), .DIR(2)) u_un5_hi (.a(r_coarse[31:23]), .amt(lz3_un_f5a), .left(1'b1), .arith(1'b0), .y(um_sl5_hi));
	am_shift #(.W(9), .SW(3), .DIR(2)) u_un5_lo (.a(r_coarse[29:21]), .amt(lz3_un_f5b), .left(1'b1), .arith(1'b0), .y(um_sl5_lo));
	am_shift #(.W(9), .SW(3), .DIR(2)) u_un4_hi (.a(r_coarse[27:19]), .amt(lz3_un_f4a), .left(1'b1), .arith(1'b0), .y(um_sl4_hi));
	am_shift #(.W(9), .SW(3), .DIR(2)) u_un4_lo (.a(r_coarse[25:17]), .amt(lz3_un_f4b), .left(1'b1), .arith(1'b0), .y(um_sl4_lo));
	am_shift #(.W(9), .SW(3), .DIR(2)) u_un3_hi (.a(r_coarse[23:15]), .amt(lz3_un_f3a), .left(1'b1), .arith(1'b0), .y(um_sl3_hi));
	am_shift #(.W(9), .SW(3), .DIR(2)) u_un3_lo (.a(r_coarse[21:13]), .amt(lz3_un_f3b), .left(1'b1), .arith(1'b0), .y(um_sl3_lo));
	am_shift #(.W(9), .SW(3), .DIR(2)) u_un2_hi (.a(r_coarse[19:11]), .amt(lz3_un_f2a), .left(1'b1), .arith(1'b0), .y(um_sl2_hi));
	am_shift #(.W(9), .SW(3), .DIR(2)) u_un2_lo (.a(r_coarse[17:9]),  .amt(lz3_un_f2b), .left(1'b1), .arith(1'b0), .y(um_sl2_lo));
	am_shift #(.W(9), .SW(3), .DIR(2)) u_un1_hi (.a(r_coarse[15:7]),  .amt(lz3_un_f1a), .left(1'b1), .arith(1'b0), .y(um_sl1_hi));
	am_shift #(.W(9), .SW(3), .DIR(2)) u_un1_lo (.a(r_coarse[13:5]),  .amt(lz3_un_f1b), .left(1'b1), .arith(1'b0), .y(um_sl1_lo));
	am_shift #(.W(9), .SW(3), .DIR(2)) u_un0_hi (.a(r_coarse[11:3]),  .amt(lz3_un_f0a), .left(1'b1), .arith(1'b0), .y(um_sl0_hi));
	am_shift #(.W(9), .SW(3), .DIR(2)) u_un0_lo (.a(r_coarse[9:1]),   .amt(lz3_un_f0b), .left(1'b1), .arith(1'b0), .y(um_sl0_lo));
	wire [23:0] um_hi_w = {
		um_sl5_hi[8:7], um_sl5_lo[8:7], um_sl4_hi[8:7], um_sl4_lo[8:7],
		um_sl3_hi[8:7], um_sl3_lo[8:7], um_sl2_hi[8:7], um_sl2_lo[8:7],
		um_sl1_hi[8:7], um_sl1_lo[8:7], um_sl0_hi[8:7], um_sl0_lo[8:7]
	};

	/* f: the bits below the leading one (x << (lz + 1)) */
	wire [9:0] f = {fsh3b, 1'b0};
	reg [31:0] hval;
	always @(*) begin
		hval[12:0] = 13'd0;
		hval[17:13] = (kind3b_e5_f0 == K_E5) ? {x3b_lo9_nz_f ? f[4:1] : 4'd0, 1'b0} :
			(he3b_lo == 5'd31) ? 5'd0 : (he3b_lo == 5'd0) ? (!x3b_nz_lo ? 5'd0 : f[4:0]) : x3b[4:0];
		hval[22:18] = (kind3b_e5_f1 == K_E5) ? (x3b_lo9_nz_f ? f[9:5] : 5'd0) :
			(he3b_lo == 5'd31) ? {x3b_nz_lo, 4'd0} : (he3b_lo == 5'd0) ? (!x3b_nz_lo ? 5'd0 : f[9:5]) : x3b[9:5];

		if (kind3b_e5_e == K_E5)
			hval[31:23] = {1'b0, x3b_lo9_nz_e ? e5x3b : 8'd0};
		else if (he3b_hi == 5'd31)
			hval[31:23] = x3b_nz_hi ? 9'h0FF : {hs3b, 8'hFF};
		else if (he3b_hi == 5'd0)
			hval[31:23] = !x3b_nz_hi ? {hs3b, 8'd0} : {hs3b, hden3b};
		else
			hval[31:23] = {hs3b, hexp3b};
	end

	/* Direct 3-LUT sticky bit calculation for |um_hi[22:0] | r_low_or */
	wire [22:0] u_st_b;
	genvar gsb;
	generate
	for (gsb = 0; gsb < 23; gsb = gsb + 1) begin : g_st_u4
		localparam [4:0] MAX_LZ_U4 = 5'd22 - gsb[4:0];
		assign u_st_b[gsb] = r3_hi[gsb] && ((gsb < 12 ? lz3_st0 : lz3_st1) <= MAX_LZ_U4);
	end
	endgenerate
	wire [3:0] u_st_grp = {
		|u_st_b[22:18], |u_st_b[17:12], |u_st_b[11:6], |{u_st_b[5:0], r_low_or}
	};
	wire st4_w = |u_st_grp;

	wire [7:0] e127_u4, e126_u4;
	am_sub #(.W(8)) u_e127 (.a(8'd127), .b({3'd0, lz3_e127}), .bi(1'b0), .d(e127_u4), .bo(u_e127_nc));
	am_sub #(.W(8)) u_e126 (.a(8'd126), .b({3'd0, lz3_e126}), .bi(1'b0), .d(e126_u4), .bo(u_e126_nc));

	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] kind4_0, kind4_1, kind4_2, kind4_3;
	(* keep = "true" *) reg [7:0] dir4_0, dir4_1, dir4_2, dir4_3;
	reg [23:0] um4;	/* bits 70:47 of um */
	reg st4;
	reg [7:0] e127_4, e126_4;
	(* keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg found4_lo, found4_hi;
	(* max_fanout = 16 *) reg neg4;
	(* keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg snmin4_lo, snmin4_hi;
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			kind4_0 <= 3'd0; kind4_1 <= 3'd0; kind4_2 <= 3'd0; kind4_3 <= 3'd0;
			dir4_0 <= 8'd0;
			dir4_1 <= 8'd0;
			dir4_2 <= 8'd0;
			dir4_3 <= 8'd0;
			um4 <= 24'd0;
			st4 <= 1'b0;
			e127_4 <= 8'd0;
			e126_4 <= 8'd0;
			found4_lo <= 1'b0;
			found4_hi <= 1'b0;
			neg4 <= 1'b0;
			snmin4_lo <= 1'b0;
			snmin4_hi <= 1'b0;
		end else begin
			kind4_0 <= kind3b_out; kind4_1 <= kind3b_out;
			kind4_2 <= kind3b_out; kind4_3 <= kind3b_out;
			dir4_0 <= (kind3b_0 == K_HF || kind3b_0 == K_E5) ? hval[7:0]   : dir3b_0;
			dir4_1 <= (kind3b_1 == K_HF || kind3b_1 == K_E5) ? hval[15:8]  : dir3b_1;
			dir4_2 <= (kind3b_2 == K_HF || kind3b_2 == K_E5) ? hval[23:16] : dir3b_2;
			dir4_3 <= (kind3b_3 == K_HF || kind3b_3 == K_E5) ? hval[31:24] : dir3b_3;
			um4 <= um_hi_w;
			st4 <= st4_w;
			e127_4 <= e127_u4;
			e126_4 <= e126_u4;
			found4_lo <= found3;
			found4_hi <= found3;
			neg4 <= neg3b;
			snmin4_lo <= snmin3b;
			snmin4_hi <= snmin3b;
		end
	end

	/* ---- U5: UNORM's rounding (never a tie), SNORM ---- */
	wire [22:0] q22;
	wire ci = um4[0] && (st4 || um4[1]);
	wire q23 = (&um4[23:1]) && ci;

	am_add #(.W(23)) u_q (.a(um4[23:1]), .b(23'd0), .ci(ci), .s(q22), .co(u_q_nc));

	wire [7:0] exp = q23 ? e127_4 : e126_4;
	wire is_norm_0 = (kind4_0 == K_UN) || (kind4_0 == K_SN);
	wire is_norm_1 = (kind4_1 == K_UN) || (kind4_1 == K_SN);
	wire is_norm_2 = (kind4_2 == K_UN) || (kind4_2 == K_SN);
	wire is_norm_3 = (kind4_3 == K_UN) || (kind4_3 == K_SN);
	wire is_snmin_0 = (kind4_0 == K_SN) && snmin4_lo;
	wire is_snmin_1 = (kind4_1 == K_SN) && snmin4_lo;
	wire is_snmin_2 = (kind4_2 == K_SN) && snmin4_hi;
	wire is_snmin_3 = (kind4_3 == K_SN) && snmin4_hi;

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			o_val <= 32'd0;
		end else begin
			o_val[7:0]   <= is_norm_0 ? ((found4_lo && !is_snmin_0) ? q22[7:0]   : 8'd0) : dir4_0;
			o_val[15:8]  <= is_norm_1 ? ((found4_lo && !is_snmin_1) ? q22[15:8]  : 8'd0) : dir4_1;
			o_val[22:16] <= is_norm_2 ? ((found4_hi && !is_snmin_2) ? q22[22:16] : 7'd0) : dir4_2[6:0];
			o_val[23]    <= is_norm_2 ? (is_snmin_2 ? 1'b1 : (found4_hi ? exp[0] : 1'b0)) : dir4_2[7];
			o_val[30:24] <= is_norm_3 ? (is_snmin_3 ? 7'h3F : (found4_hi ? exp[7:1] : 7'd0)) : dir4_3[6:0];
			o_val[31]    <= is_norm_3 ? ((kind4_3 == K_SN) ? (is_snmin_3 || (found4_hi && neg4)) : 1'b0) : dir4_3[7];
		end
	end
	wire unused_ok = &{1'b0, i_inf[15], i_inf[12], i_inf[5:1], r3_hi[47], r_coarse[0],
		um_sl5_hi[6:0], um_sl5_lo[6:0], um_sl4_hi[6:0], um_sl4_lo[6:0],
		um_sl3_hi[6:0], um_sl3_lo[6:0], um_sl2_hi[6:0], um_sl2_lo[6:0],
		um_sl1_hi[6:0], um_sl1_lo[6:0], um_sl0_hi[6:0], um_sl0_lo[6:0],
		fsh_u3b[9], u_neg_nc,
		u_wm1_nc, u_e5b_nc, u_hexp_nc, u_hden_nc, u_e5x_nc, u_q_nc, u_e127_nc,
		u_e126_nc};
endmodule

`default_nettype wire
