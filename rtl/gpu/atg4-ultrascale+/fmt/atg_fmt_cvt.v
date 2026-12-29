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
 * When VERTEX_ONLY != 0, non-vertex paths (sRGB, E5B9G9R9, stencil, and
 * UNORM/SNORM widths > 16 or not used by vertex formats) are omitted while
 * preserving all vertex formats including B10G11R11_UFLOAT (11/10-bit UFLOAT).
 *
 * One conversion a cycle, no stall: the inputs in cycle 0, o_val in cycle
 * 7 (a register).
 */

`timescale 1ns / 1ps
`default_nettype none

(* rom_style = "distributed" *)
module atg_fmt_cvt #(
	parameter VERTEX_ONLY = 0
) (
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

	wire u_neg_nc, u_wm1_nc, u_hden_nc, u_q_nc;
	integer i;

	/* The result's kinds (the selection of U5). */
	localparam [2:0] K_CST = 3'd0, K_DIR = 3'd1, K_UN = 3'd2, K_SN = 3'd3, K_HF = 3'd4,
		K_E5 = 3'd5;

	/* Active-high reset net */
	wire rst_sync = !rst_n;

	/* ---- U1 ---- */
	wire [2:0] ty = i_inf[11:9];
	wire isint = ty == ATG_FMT_UINT || ty == ATG_FMT_SINT;
	reg cst_u1;
	reg cval_hi_one_u1, cval_lsb_u1;
	reg [7:1] cval_st_u1;
	reg [6:0] pos;
	reg [5:0] w_u1;
	always @(*) begin
		cst_u1 = 1'b1;
		cval_hi_one_u1 = 1'b0;
		cval_lsb_u1 = 1'b0;
		cval_st_u1 = 7'd0;
		if (!i_inf[0] || i_inf[14]) begin
			cval_hi_one_u1 = (i_k == 2'd3);
		end else if ((VERTEX_ONLY == 0) && i_sten) begin
			if (i_k == 2'd3) begin
				cval_hi_one_u1 = !i_inf[13];
				cval_lsb_u1 = i_inf[13];
			end else if (i_k == 2'd0 && i_inf[13]) begin
				cval_lsb_u1 = i_raw[24];
				cval_st_u1 = i_raw[31:25];
			end
		end else if ({1'b0, i_k} >= i_inf[8:6]) begin
			if (i_k == 2'd3) begin
				cval_hi_one_u1 = !isint;
				cval_lsb_u1 = isint;
			end
		end else begin
			cst_u1 = 1'b0;
		end
		case (i_k)
		2'd0: begin pos = i_inf[22:16]; w_u1 = i_inf[28:23]; end
		2'd1: begin pos = i_inf[35:29]; w_u1 = i_inf[41:36]; end
		2'd2: begin pos = i_inf[48:42]; w_u1 = i_inf[54:49]; end
		default: begin pos = i_inf[61:55]; w_u1 = i_inf[67:62]; end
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

	reg cst0;
	reg cval0_hi_one, cval0_lsb;
	(* ram_style = "registers" *) reg [127:0] raw0;
	reg [3:0] pos0_hi [0:4];
	reg [2:0] pos0_lo [0:3];
	reg [5:0] w0_a, w0_b;
	reg [2:0] ty0;
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			cst0 <= 1'b0;
			cval0_hi_one <= 1'b0;
			cval0_lsb <= 1'b0;
			raw0 <= 128'd0;
			for (i = 0; i < 5; i = i + 1)
				pos0_hi[i] <= 4'd0;
			for (i = 0; i < 4; i = i + 1)
				pos0_lo[i] <= 3'd0;
			w0_a <= 6'd0;
			w0_b <= 6'd0;
			ty0 <= 3'd0;
		end else begin
			cst0 <= cst_u1;
			cval0_hi_one <= cval_hi_one_u1;
			cval0_lsb <= cval_lsb_u1;
			raw0 <= i_raw;
			for (i = 0; i < 5; i = i + 1)
				pos0_hi[i] <= pos[6:3];
			for (i = 0; i < 4; i = i + 1)
				pos0_lo[i] <= pos[2:0];
			w0_a <= w_u1;
			w0_b <= w_u1;
			ty0 <= ty;
		end
	end

	wire [6:0] cval0_st_w;
	wire [1:0] k0_w;
	wire [4:0] e5e0_w;
	generate
		if (VERTEX_ONLY == 0) begin : g_r0_full
			reg [6:0] cval0_st_r;
			reg [1:0] k0_r;
			reg [4:0] e5e0_r;
			always @(posedge clk or posedge rst_sync) begin
				if (rst_sync) begin
					cval0_st_r <= 7'd0;
					k0_r <= 2'd0;
					e5e0_r <= 5'd0;
				end else begin
					cval0_st_r <= cval_st_u1;
					k0_r <= i_k;
					e5e0_r <= i_raw[31:27];
				end
			end
			assign cval0_st_w = cval0_st_r;
			assign k0_w = k0_r;
			assign e5e0_w = e5e0_r;
		end else begin : g_r0_vo
			assign cval0_st_w = 7'd0;
			assign k0_w = 2'd0;
			assign e5e0_w = 5'd0;
		end
	endgenerate

	/* ---- U1b: byte-window select + 3-bit bit select + mask ---- */
	wire [39:0] raw0_win = {
		sel_byte16(raw0, 3'd4, pos0_hi[4]),
		sel_byte16(raw0, 3'd3, pos0_hi[3]),
		sel_byte16(raw0, 3'd2, pos0_hi[2]),
		sel_byte16(raw0, 3'd1, pos0_hi[1]),
		sel_byte16(raw0, 3'd0, pos0_hi[0])
	};
	wire [31:0] fsel_w;
	genvar gf;
	generate
		for (gf = 0; gf < 32; gf = gf + 1) begin : g_fsel
			wire [7:0] sl8 = raw0_win[gf +: 8];
			assign fsel_w[gf] = sl8[pos0_lo[gf / 8]];
		end
	endgenerate
	wire [15:0] fsel_lo = fsel_w[15:0];
	wire [15:0] fsel_hi = fsel_w[31:16];

	reg [15:0] msk_u1_lo;
	reg [15:0] msk_u1_hi;
	always @(*) begin
		for (i = 0; i < 16; i = i + 1)
			msk_u1_lo[i] = i[5:0] < w0_a;
		for (i = 16; i < 32; i = i + 1)
			msk_u1_hi[i - 16] = i[5:0] < w0_b;
	end

	wire [5:0] wm1_u1;
	am_sub #(.W(6)) u_wm1_stage1 (.a(w0_b), .b(6'd1), .bi(1'b0), .d(wm1_u1), .bo(u_wm1_nc));
	wire [5:0] uw_u1 = (ty0 == ATG_FMT_SNORM) ? wm1_u1 :
		((VERTEX_ONLY == 0) && (ty0 == ATG_FMT_SRGB)) ? 6'd8 : w0_b;

	localparam integer UWC_W = (VERTEX_ONLY != 0) ? 3 : 4;
	wire [UWC_W-1:0] uw_code_u1;
	generate
		if (VERTEX_ONLY != 0) begin : g_uwc_vo
			reg [2:0] uwc_r;
			always @(*)
				case (uw_u1)
				6'd2:  uwc_r = 3'd0;
				6'd7:  uwc_r = 3'd1;
				6'd8:  uwc_r = 3'd2;
				6'd10: uwc_r = 3'd3;
				6'd15: uwc_r = 3'd4;
				default: uwc_r = 3'd5;
				endcase
			assign uw_code_u1 = uwc_r;
		end else begin : g_uwc_full
			reg [3:0] uwc_r;
			always @(*)
				case (uw_u1)
				6'd1:  uwc_r = 4'd1;
				6'd2:  uwc_r = 4'd2;
				6'd4:  uwc_r = 4'd3;
				6'd5:  uwc_r = 4'd4;
				6'd6:  uwc_r = 4'd5;
				6'd7:  uwc_r = 4'd6;
				6'd8:  uwc_r = 4'd7;
				6'd10: uwc_r = 4'd8;
				6'd11: uwc_r = 4'd9;
				6'd15: uwc_r = 4'd10;
				6'd16: uwc_r = 4'd11;
				default: uwc_r = 4'd0;
				endcase
			assign uw_code_u1 = uwc_r;
		end
	endgenerate

	reg cst1_lo, cst1_hi;
	reg cval1_hi_one, cval1_lsb;
	(* ram_style = "registers" *) reg [15:0] fld1_lo_a, fld1_lo_b;
	(* ram_style = "registers" *) reg [15:0] fld1_hi;
	reg [5:0] w1_a, w1_b;
	reg [2:0] ty1_a, ty1_b;
	reg [UWC_W-1:0] uw_code1;
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			cst1_lo <= 1'b0;
			cst1_hi <= 1'b0;
			cval1_hi_one <= 1'b0;
			cval1_lsb <= 1'b0;
			fld1_lo_a <= 16'd0;
			fld1_lo_b <= 16'd0;
			fld1_hi <= 16'd0;
			w1_a <= 6'd0;
			w1_b <= 6'd0;
			ty1_a <= 3'd0;
			ty1_b <= 3'd0;
			uw_code1 <= {UWC_W{1'b0}};
		end else begin
			cst1_lo <= cst0;
			cst1_hi <= cst0;
			cval1_hi_one <= cval0_hi_one;
			cval1_lsb <= cval0_lsb;
			fld1_lo_a <= fsel_lo & msk_u1_lo;
			fld1_lo_b <= fsel_lo & msk_u1_lo;
			fld1_hi <= fsel_hi & msk_u1_hi;
			w1_a <= w0_a;
			w1_b <= w0_b;
			ty1_a <= ty0;
			ty1_b <= ty0;
			uw_code1 <= uw_code_u1;
		end
	end

	wire [6:0] cval1_st_w;
	wire [1:0] k1_w;
	wire [7:0] e5b_u2_w;
	wire [31:0] srgb_val_w;
	generate
		if (VERTEX_ONLY == 0) begin : g_r1_full
			reg [6:0] cval1_st_r;
			reg [1:0] k1_r;
			reg [4:0] e5e1_r;
			(* ram_style = "registers" *) reg [7:0] fld1_srgb_lo, fld1_srgb_hi;
			wire u_e5b_nc;
			always @(posedge clk or posedge rst_sync) begin
				if (rst_sync) begin
					cval1_st_r <= 7'd0;
					k1_r <= 2'd0;
					e5e1_r <= 5'd0;
					fld1_srgb_lo <= 8'd0;
					fld1_srgb_hi <= 8'd0;
				end else begin
					cval1_st_r <= cval0_st_w;
					k1_r <= k0_w;
					e5e1_r <= e5e0_w;
					fld1_srgb_lo <= fsel_lo[7:0] & msk_u1_lo[7:0];
					fld1_srgb_hi <= fsel_lo[7:0] & msk_u1_lo[7:0];
				end
			end
			(* rom_style = "distributed" *) wire [31:0] srgb_lo = atg_srgb_dec(fld1_srgb_lo);
			(* rom_style = "distributed" *) wire [31:0] srgb_hi = atg_srgb_dec(fld1_srgb_hi);
			assign srgb_val_w = {srgb_hi[31:16], srgb_lo[15:0]};
			assign cval1_st_w = cval1_st_r;
			assign k1_w = k1_r;
			am_add #(.W(8)) u_e5b (.a(8'd112), .b({3'd0, e5e1_r}), .ci(1'b0), .s(e5b_u2_w), .co(u_e5b_nc));
			wire unused_r1_full = &{1'b0, srgb_lo[31:16], srgb_hi[15:0], u_e5b_nc};
		end else begin : g_r1_vo
			assign cval1_st_w = 7'd0;
			assign k1_w = 2'd0;
			assign e5b_u2_w = 8'd0;
			assign srgb_val_w = 32'd0;
		end
	endgenerate

	/* ---- U2 ---- */
	wire w8_a = (w1_a == 6'd8);
	wire neg_0 = w8_a ? fld1_lo_a[7] : fld1_lo_a[15];
	wire [15:0] n16;
	am_sub #(.W(16)) u_neg (.a(16'd0), .b(fld1_lo_a), .bi(1'b0), .d(n16), .bo(u_neg_nc));

	wire sn_a = (ty1_a == ATG_FMT_SNORM);
	wire snmin = sn_a && (w8_a ? (fld1_lo_a[7:0] == 8'h80) : (fld1_lo_a == 16'h8000));
	wire [15:0] uc_u2_lo = {
		sn_a ? (neg_0 ? (w8_a ? 8'd0 : n16[15:8]) : fld1_lo_a[15:8]) : fld1_lo_a[15:8],
		(sn_a && neg_0) ? n16[7:0] : fld1_lo_a[7:0]
	};
	wire [7:0] uc_u2_hi = sn_a ? 8'd0 : fld1_hi[7:0];

	/* Normalisation inputs for FP16, B10G11R11 (UFLOAT), and E5B9G9R9 */
	wire [4:0] he = (ty1_a == ATG_FMT_SFLOAT) ? fld1_lo_a[14:10] :
		(w1_a == 6'd11) ? fld1_lo_a[10:6] : fld1_lo_a[9:5];
	wire [9:0] x = (ty1_a == ATG_FMT_SFLOAT) ? fld1_lo_a[9:0] :
		((VERTEX_ONLY != 0) || (ty1_a == ATG_FMT_UFLOAT)) ?
			((w1_a == 6'd11) ? {fld1_lo_a[5:0], 4'd0} : {fld1_lo_a[4:0], 5'd0}) :
			{1'b0, fld1_lo_a[8:0]};
	wire hs = (ty1_a == ATG_FMT_SFLOAT) && fld1_lo_a[15];

	/* SINT sign extension */
	wire [32:0] fx = {fld1_hi, fld1_lo_b, 1'b0};
	reg [31:0] msk2;
	always @(*) begin
		for (i = 0; i < 32; i = i + 1)
			msk2[i] = i[5:0] < w1_b;
	end
	wire fx_s = w1_b[5] ? fx[32] : fx[w1_b[4:0]];
	wire [31:0] sint_val = {fld1_hi, fld1_lo_b} | (fx_s ? ~msk2 : 32'd0);

	wire [31:0] cval1_32 = {2'd0, {7{cval1_hi_one}}, 15'd0, cval1_st_w, cval1_lsb};

	reg [2:0] kind_u2;
	always @(*) begin
		kind_u2 = K_DIR;
		if (cst1_lo) begin
			kind_u2 = K_CST;
		end else begin
			case (ty1_a)
			ATG_FMT_UNORM:  kind_u2 = K_UN;
			ATG_FMT_SNORM:  kind_u2 = K_SN;
			ATG_FMT_UINT:   kind_u2 = K_DIR;
			ATG_FMT_SINT:   kind_u2 = K_DIR;
			ATG_FMT_SFLOAT: kind_u2 = (w1_a == 6'd32) ? K_DIR : K_HF;
			ATG_FMT_SRGB:   kind_u2 = ((VERTEX_ONLY == 0) && (k1_w == 2'd3)) ? K_UN : K_DIR;
			ATG_FMT_UFLOAT: kind_u2 = K_HF;
			default:        kind_u2 = (VERTEX_ONLY == 0) ? K_E5 : K_DIR;
			endcase
		end
	end

	wire use_srgb_u2 = (VERTEX_ONLY == 0) && (ty1_b == ATG_FMT_SRGB) && (k1_w != 2'd3);
	wire [15:0] dir_u2_lo = cst1_lo ? cval1_32[15:0] :
		(ty1_b == ATG_FMT_SINT) ? sint_val[15:0] :
		use_srgb_u2 ? srgb_val_w[15:0] : fld1_lo_b;
	wire [15:0] dir_u2_hi = cst1_hi ? cval1_32[31:16] :
		(ty1_b == ATG_FMT_SINT) ? sint_val[31:16] :
		use_srgb_u2 ? srgb_val_w[31:16] : fld1_hi;

	reg [2:0] kind2;
	reg [31:0] dir2;
	reg [15:0] uc2_lo_0, uc2_lo_1;
	reg [UWC_W-1:0] uw_code2_0, uw_code2_1, uw_code2_2, uw_code2_3;
	reg neg2, snmin2, hs2;
	reg [4:0] he2;
	reg [9:0] x2;
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			kind2 <= 3'd0;
			dir2 <= 32'd0;
			uc2_lo_0 <= 16'd0;
			uc2_lo_1 <= 16'd0;
			uw_code2_0 <= {UWC_W{1'b0}};
			uw_code2_1 <= {UWC_W{1'b0}};
			uw_code2_2 <= {UWC_W{1'b0}};
			uw_code2_3 <= {UWC_W{1'b0}};
			neg2 <= 1'b0;
			snmin2 <= 1'b0;
			he2 <= 5'd0;
			x2 <= 10'd0;
			hs2 <= 1'b0;
		end else begin
			kind2 <= kind_u2;
			dir2 <= {dir_u2_hi, dir_u2_lo};
			uc2_lo_0 <= uc_u2_lo;
			uc2_lo_1 <= uc_u2_lo;
			uw_code2_0 <= uw_code1;
			uw_code2_1 <= uw_code1;
			uw_code2_2 <= uw_code1;
			uw_code2_3 <= uw_code1;
			neg2 <= neg_0;
			snmin2 <= snmin;
			he2 <= he;
			x2 <= x;
			hs2 <= hs;
		end
	end

	wire [7:0] uc2_hi_w;
	wire [7:0] e5b2_w;
	generate
		if (VERTEX_ONLY == 0) begin : g_r2_full
			reg [7:0] uc2_hi_r;
			reg [7:0] e5b2_r;
			always @(posedge clk or posedge rst_sync) begin
				if (rst_sync) begin
					uc2_hi_r <= 8'd0;
					e5b2_r <= 8'd0;
				end else begin
					uc2_hi_r <= uc_u2_hi;
					e5b2_r <= e5b_u2_w;
				end
			end
			assign uc2_hi_w = uc2_hi_r;
			assign e5b2_w = e5b2_r;
		end else begin : g_r2_vo
			assign uc2_hi_w = 8'd0;
			assign e5b2_w = 8'd0;
		end
	endgenerate

	/* ---- U3: periodic UNORM bit expansion + nibble LZ + 10-bit float LZ ---- */
	localparam integer RR_W   = (VERTEX_ONLY != 0) ? 40 : 48;
	localparam integer NNIB   = (VERTEX_ONLY != 0) ? 4 : 6;
	localparam integer LZ_W   = (VERTEX_ONLY != 0) ? 4 : 5;
	localparam integer LZC_W  = (VERTEX_ONLY != 0) ? 1 : 2;

	wire [RR_W-1:0] r_u3;
	generate
		if (VERTEX_ONLY != 0) begin : g_calcr_vo
			function [39:0] calc_r_vo;
				input [2:0] code;
				input [15:0] u;
				case (code)
				3'd0: calc_r_vo = {20{u[1:0]}};
				3'd1: calc_r_vo = {{5{u[6:0]}}, u[6:2]};
				3'd2: calc_r_vo = {5{u[7:0]}};
				3'd3: calc_r_vo = {4{u[9:0]}};
				3'd4: calc_r_vo = {{2{u[14:0]}}, u[14:5]};
				default: calc_r_vo = {{2{u[15:0]}}, u[15:8]};
				endcase
			endfunction
			wire [39:0] r0 = calc_r_vo(uw_code2_0, uc2_lo_0);
			wire [39:0] r1 = calc_r_vo(uw_code2_1, uc2_lo_0);
			wire [39:0] r2 = calc_r_vo(uw_code2_2, uc2_lo_1);
			wire [39:0] r3 = calc_r_vo(uw_code2_3, uc2_lo_1);
			assign r_u3 = {r3[39:30], r2[29:20], r1[19:10], r0[9:0]};
			wire unused_cr_vo = &{1'b0, r3[29:0], r2[39:30], r2[19:0], r1[39:20], r1[9:0], r0[39:10]};
		end else begin : g_calcr_full
			function [47:0] calc_r_full;
				input [3:0] code;
				input [23:0] u;
				case (code)
				4'd1:  calc_r_full = {48{u[0]}};
				4'd2:  calc_r_full = {24{u[1:0]}};
				4'd3:  calc_r_full = {12{u[3:0]}};
				4'd4:  calc_r_full = {{9{u[4:0]}}, u[4:2]};
				4'd5:  calc_r_full = {8{u[5:0]}};
				4'd6:  calc_r_full = {{6{u[6:0]}}, u[6:1]};
				4'd7:  calc_r_full = {6{u[7:0]}};
				4'd8:  calc_r_full = {{4{u[9:0]}}, u[9:2]};
				4'd9:  calc_r_full = {{4{u[10:0]}}, u[10:7]};
				4'd10: calc_r_full = {{3{u[14:0]}}, u[14:12]};
				4'd11: calc_r_full = {3{u[15:0]}};
				default: calc_r_full = {u, u};
				endcase
			endfunction
			wire [47:0] r0 = calc_r_full(uw_code2_0, {uc2_hi_w, uc2_lo_0});
			wire [47:0] r1 = calc_r_full(uw_code2_1, {uc2_hi_w, uc2_lo_0});
			wire [47:0] r2 = calc_r_full(uw_code2_2, {uc2_hi_w, uc2_lo_1});
			wire [47:0] r3 = calc_r_full(uw_code2_3, {uc2_hi_w, uc2_lo_1});
			assign r_u3 = {r3[47:36], r2[35:24], r1[23:12], r0[11:0]};
			wire unused_cr_full = &{1'b0, r3[35:0], r2[47:36], r2[23:0], r1[47:24], r1[11:0], r0[47:12]};
		end
	endgenerate

	wire [NNIB-1:0] nib_nz_u3;
	wire [2*NNIB-1:0] nib_lz_u3;
	genvar gn;
	generate
		for (gn = 0; gn < NNIB; gn = gn + 1) begin : g_nib_lz
			wire [3:0] nb = r_u3[RR_W - 1 - 4*gn -: 4];
			assign nib_nz_u3[gn] = |nb;
			assign nib_lz_u3[2*gn +: 2] = nb[3] ? 2'd0 : nb[2] ? 2'd1 : nb[1] ? 2'd2 : 2'd3;
		end
	endgenerate

	/* Leading-zero encoder for x2[9:0] */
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

	reg [2:0] kind3;
	reg [31:0] dir3;
	reg [RR_W-1:0] rr3;
	reg [NNIB-1:0] nib_nz3;
	reg [2*NNIB-1:0] nib_lz3;
	reg neg3, snmin3, hs3;
	reg [4:0] he3;
	reg [9:0] x3;
	reg [3:0] hlz3;
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			kind3 <= 3'd0;
			dir3 <= 32'd0;
			rr3 <= {RR_W{1'b0}};
			nib_nz3 <= {NNIB{1'b0}};
			nib_lz3 <= {(2*NNIB){1'b0}};
			neg3 <= 1'b0;
			snmin3 <= 1'b0;
			hs3 <= 1'b0;
			he3 <= 5'd0;
			x3 <= 10'd0;
			hlz3 <= 4'd0;
		end else begin
			kind3 <= kind2;
			dir3 <= dir2;
			rr3 <= r_u3;
			nib_nz3 <= nib_nz_u3;
			nib_lz3 <= nib_lz_u3;
			neg3 <= neg2;
			snmin3 <= snmin2;
			hs3 <= hs2;
			he3 <= he2;
			x3 <= x2;
			hlz3 <= hlz_u3;
		end
	end

	wire [7:0] e5x_u3b_w;
	generate
		if (VERTEX_ONLY == 0) begin : g_r3_full
			reg [7:0] e5b3_r;
			wire u_e5x_nc;
			always @(posedge clk or posedge rst_sync) begin
				if (rst_sync)
					e5b3_r <= 8'd0;
				else
					e5b3_r <= e5b2_w;
			end
			am_sub #(.W(8)) u_e5x (.a(e5b3_r), .b({4'd0, hlz3}), .bi(1'b0), .d(e5x_u3b_w), .bo(u_e5x_nc));
			wire unused_r3_full = &{1'b0, u_e5x_nc};
		end else begin : g_r3_vo
			assign e5x_u3b_w = 8'd0;
		end
	endgenerate

	/* ---- U3b: UNORM leading-zero reduction + float denorm shift ---- */
	wire found_u3 = |nib_nz3;
	wire [LZ_W-1:0] lz_u3;
	generate
		if (VERTEX_ONLY != 0) begin : g_lz_vo
			wire [1:0] lz_hi = nib_nz3[0] ? 2'd0 : nib_nz3[1] ? 2'd1 : nib_nz3[2] ? 2'd2 : 2'd3;
			wire [1:0] lz_lo = nib_nz3[0] ? nib_lz3[1:0] :
				nib_nz3[1] ? nib_lz3[3:2] :
				nib_nz3[2] ? nib_lz3[5:4] : nib_lz3[7:6];
			assign lz_u3 = {lz_hi, lz_lo};
		end else begin : g_lz_full
			wire [5:0] nib_hit;
			assign nib_hit[0] = nib_nz3[0];
			assign nib_hit[1] = !nib_nz3[0] && nib_nz3[1];
			assign nib_hit[2] = !nib_nz3[0] && !nib_nz3[1] && nib_nz3[2];
			assign nib_hit[3] = !nib_nz3[0] && !nib_nz3[1] && !nib_nz3[2] && nib_nz3[3];
			assign nib_hit[4] = !nib_nz3[0] && !nib_nz3[1] && !nib_nz3[2] && !nib_nz3[3] && nib_nz3[4];
			assign nib_hit[5] = !nib_nz3[0] && !nib_nz3[1] && !nib_nz3[2] && !nib_nz3[3] && !nib_nz3[4] && nib_nz3[5];
			wire [2:0] lz_hi = {
				nib_hit[4] || nib_hit[5],
				nib_hit[2] || nib_hit[3],
				nib_hit[1] || nib_hit[3] || nib_hit[5]
			};
			wire [1:0] lz_lo =
				({2{nib_hit[0]}} & nib_lz3[1:0])  |
				({2{nib_hit[1]}} & nib_lz3[3:2])  |
				({2{nib_hit[2]}} & nib_lz3[5:4])  |
				({2{nib_hit[3]}} & nib_lz3[7:6])  |
				({2{nib_hit[4]}} & nib_lz3[9:8])  |
				({2{nib_hit[5]}} & nib_lz3[11:10]);
			assign lz_u3 = {lz_hi, lz_lo};
		end
	endgenerate

	wire [9:0] fsh_u3b;
	wire [3:0] hden_lo4_u3b;
	am_shift #(.W(10), .SW(4), .DIR(2)) u_hf (.a(x3), .amt(hlz3), .left(1'b1), .arith(1'b0), .y(fsh_u3b));
	am_sub #(.W(4)) u_hden_lo (.a(4'd0), .b(hlz3), .bi(1'b0), .d(hden_lo4_u3b), .bo(u_hden_nc));
	wire [7:0] hexp_u3b = {he3[4], {3{~he3[4]}}, he3[3:0]};
	wire [7:0] hden_u3b = (hlz3 == 4'd0) ? 8'd112 : {4'b0110, hden_lo4_u3b};

	reg [2:0] kind3b_a, kind3b_b;
	reg [31:0] dir3b;
	reg [RR_W-2:0] r3_hi;
	reg [LZ_W-1:0] lz3_exp;
	reg [LZC_W-1:0] lz3_un_c0, lz3_un_c1;
	reg [2:0] lz3_un_fa, lz3_un_fb;
	reg found3, neg3b, snmin3b, hs3b;
	reg [4:0] he3b;
	reg [9:0] x3b;
	reg x3b_nz;
	reg [8:0] fsh3b;
	reg [7:0] hexp3b, hden3b;
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			kind3b_a <= 3'd0;
			kind3b_b <= 3'd0;
			dir3b <= 32'd0;
			r3_hi <= {(RR_W-1){1'b0}};
			lz3_exp <= {LZ_W{1'b0}};
			lz3_un_c0 <= {LZC_W{1'b0}};
			lz3_un_c1 <= {LZC_W{1'b0}};
			lz3_un_fa <= 3'd0;
			lz3_un_fb <= 3'd0;
			found3 <= 1'b0;
			neg3b <= 1'b0;
			snmin3b <= 1'b0;
			hs3b <= 1'b0;
			he3b <= 5'd0;
			x3b <= 10'd0;
			x3b_nz <= 1'b0;
			fsh3b <= 9'd0;
			hexp3b <= 8'd0;
			hden3b <= 8'd0;
		end else begin
			kind3b_a <= kind3;
			kind3b_b <= kind3;
			dir3b <= dir3;
			r3_hi <= rr3[RR_W-2:0];
			lz3_exp <= lz_u3;
			lz3_un_c0 <= lz_u3[LZ_W-1:3];
			lz3_un_c1 <= lz_u3[LZ_W-1:3];
			lz3_un_fa <= lz_u3[2:0];
			lz3_un_fb <= lz_u3[2:0];
			found3 <= found_u3;
			neg3b <= neg3;
			snmin3b <= snmin3;
			hs3b <= hs3;
			he3b <= he3;
			x3b <= x3;
			x3b_nz <= (x3 != 10'd0);
			fsh3b <= fsh_u3b[8:0];
			hexp3b <= hexp_u3b;
			hden3b <= hden_u3b;
		end
	end

	wire x3b_lo9_nz_w;
	wire [7:0] e5x3b_w;
	generate
		if (VERTEX_ONLY == 0) begin : g_r3b_full
			reg x3b_lo9_nz_r;
			reg [7:0] e5x3b_r;
			always @(posedge clk or posedge rst_sync) begin
				if (rst_sync) begin
					x3b_lo9_nz_r <= 1'b0;
					e5x3b_r <= 8'd0;
				end else begin
					x3b_lo9_nz_r <= (x3[8:0] != 9'd0);
					e5x3b_r <= e5x_u3b_w;
				end
			end
			assign x3b_lo9_nz_w = x3b_lo9_nz_r;
			assign e5x3b_w = e5x3b_r;
		end else begin : g_r3b_vo
			assign x3b_lo9_nz_w = 1'b0;
			assign e5x3b_w = 8'd0;
		end
	endgenerate

	/* ---- U4: coarse 8-bit mux + dual 19-bit fine left shifter + float pack ---- */
	wire [30:0] r_coarse;
	generate
		if (VERTEX_ONLY != 0) begin : g_rcoarse_vo
			assign r_coarse[30:16] = lz3_un_c1 ? r3_hi[30:16] : r3_hi[38:24];
			assign r_coarse[15:0]  = lz3_un_c0 ? r3_hi[15:0]  : r3_hi[23:8];
		end else begin : g_rcoarse_full
			assign r_coarse[30:16] = (lz3_un_c1 == 2'd0) ? r3_hi[46:32] :
				(lz3_un_c1 == 2'd1) ? r3_hi[38:24] : r3_hi[30:16];
			assign r_coarse[15:0]  = (lz3_un_c0 == 2'd0) ? r3_hi[31:16] :
				(lz3_un_c0 == 2'd1) ? r3_hi[23:8]  : r3_hi[15:0];
		end
	endgenerate

	wire [18:0] um_sh_hi, um_sh_lo;
	am_shift #(.W(19), .SW(3), .DIR(2)) u_un_hi (.a(r_coarse[30:12]), .amt(lz3_un_fa), .left(1'b1), .arith(1'b0), .y(um_sh_hi));
	am_shift #(.W(19), .SW(3), .DIR(2)) u_un_lo (.a(r_coarse[18:0]),  .amt(lz3_un_fb), .left(1'b1), .arith(1'b0), .y(um_sh_lo));
	wire [23:0] um_hi_w = {um_sh_hi[18:7], um_sh_lo[18:7]};

	/* Float mantissa and exponent assembly */
	wire [9:0] f = {fsh3b, 1'b0};
	wire is_e5_3b = (VERTEX_ONLY == 0) && (kind3b_a == K_E5);
	reg [31:0] hval;
	always @(*) begin
		hval[12:0] = 13'd0;
		hval[17:13] = is_e5_3b ? {x3b_lo9_nz_w ? f[4:1] : 4'd0, 1'b0} :
			(he3b == 5'd31) ? 5'd0 : (he3b == 5'd0) ? (x3b_nz ? f[4:0] : 5'd0) : x3b[4:0];
		hval[22:18] = is_e5_3b ? (x3b_lo9_nz_w ? f[9:5] : 5'd0) :
			(he3b == 5'd31) ? {x3b_nz, 4'd0} : (he3b == 5'd0) ? (x3b_nz ? f[9:5] : 5'd0) : x3b[9:5];
		if (is_e5_3b)
			hval[31:23] = {1'b0, x3b_lo9_nz_w ? e5x3b_w : 8'd0};
		else if (he3b == 5'd31)
			hval[31:23] = x3b_nz ? 9'h0FF : {hs3b, 8'hFF};
		else if (he3b == 5'd0)
			hval[31:23] = x3b_nz ? {hs3b, hden3b} : {hs3b, 8'd0};
		else
			hval[31:23] = {hs3b, hexp3b};
	end

	wire [7:0] e127_4_w, e126_4_w;
	generate
		if (VERTEX_ONLY != 0) begin : g_exp_vo
			wire [4:0] e126_lo5_u4;
			wire u_e126_nc;
			am_sub #(.W(5)) u_e126 (.a(5'd30), .b({1'b0, lz3_exp}), .bi(1'b0), .d(e126_lo5_u4), .bo(u_e126_nc));
			reg [3:0] e127_lo4_r;
			reg [4:0] e126_lo5_r;
			always @(posedge clk or posedge rst_sync) begin
				if (rst_sync) begin
					e127_lo4_r <= 4'd0;
					e126_lo5_r <= 5'd0;
				end else begin
					e127_lo4_r <= ~lz3_exp;
					e126_lo5_r <= e126_lo5_u4;
				end
			end
			assign e127_4_w = {4'b0111, e127_lo4_r};
			assign e126_4_w = {3'b011, e126_lo5_r};
			wire unused_exp_vo = &{1'b0, u_e126_nc};
		end else begin : g_exp_full
			wire [7:0] e127_u4, e126_u4;
			wire u_e127_nc, u_e126_nc;
			am_sub #(.W(8)) u_e127 (.a(8'd127), .b({3'd0, lz3_exp}), .bi(1'b0), .d(e127_u4), .bo(u_e127_nc));
			am_sub #(.W(8)) u_e126 (.a(8'd126), .b({3'd0, lz3_exp}), .bi(1'b0), .d(e126_u4), .bo(u_e126_nc));
			reg [7:0] e127_r, e126_r;
			always @(posedge clk or posedge rst_sync) begin
				if (rst_sync) begin
					e127_r <= 8'd0;
					e126_r <= 8'd0;
				end else begin
					e127_r <= e127_u4;
					e126_r <= e126_u4;
				end
			end
			assign e127_4_w = e127_r;
			assign e126_4_w = e126_r;
			wire unused_exp_full = &{1'b0, u_e127_nc, u_e126_nc};
		end
	endgenerate

	wire use_hval_lo = (kind3b_a == K_HF) || ((VERTEX_ONLY == 0) && (kind3b_a == K_E5));
	wire use_hval_hi = (kind3b_b == K_HF) || ((VERTEX_ONLY == 0) && (kind3b_b == K_E5));

	reg [2:0] kind4_a, kind4_b;
	reg [31:0] dir4;
	reg [23:0] um4;
	reg found4_lo, found4_hi;
	reg neg4, snmin4;
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			kind4_a <= 3'd0;
			kind4_b <= 3'd0;
			dir4 <= 32'd0;
			um4 <= 24'd0;
			found4_lo <= 1'b0;
			found4_hi <= 1'b0;
			neg4 <= 1'b0;
			snmin4 <= 1'b0;
		end else begin
			kind4_a <= kind3b_a;
			kind4_b <= kind3b_b;
			dir4[15:0]  <= use_hval_lo ? hval[15:0]  : dir3b[15:0];
			dir4[31:16] <= use_hval_hi ? hval[31:16] : dir3b[31:16];
			um4 <= um_hi_w;
			found4_lo <= found3;
			found4_hi <= found3;
			neg4 <= neg3b;
			snmin4 <= snmin3b;
		end
	end

	/* ---- U5: UNORM rounding (sticky is always 1 when nonzero for periodic w <= 24) ---- */
	wire [22:0] q22;
	wire ci = um4[0];
	wire q23 = (&um4[23:1]) && ci;
	am_add #(.W(23)) u_q (.a(um4[23:1]), .b(23'd0), .ci(ci), .s(q22), .co(u_q_nc));

	wire [7:0] exp = q23 ? e127_4_w : e126_4_w;
	wire is_norm_lo = (kind4_a == K_UN) || (kind4_a == K_SN);
	wire is_norm_hi = (kind4_b == K_UN) || (kind4_b == K_SN);
	wire is_snmin_lo = (kind4_a == K_SN) && snmin4;
	wire is_snmin_hi = (kind4_b == K_SN) && snmin4;

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			o_val <= 32'd0;
		end else begin
			o_val[15:0]  <= is_norm_lo ? ((found4_lo && !is_snmin_lo) ? q22[15:0] : 16'd0) : dir4[15:0];
			o_val[22:16] <= is_norm_hi ? ((found4_hi && !is_snmin_hi) ? q22[22:16] : 7'd0) : dir4[22:16];
			o_val[23]    <= is_norm_hi ? (is_snmin_hi ? 1'b1 : (found4_hi ? exp[0] : 1'b0)) : dir4[23];
			o_val[30:24] <= is_norm_hi ? (is_snmin_hi ? 7'h3F : (found4_hi ? exp[7:1] : 7'd0)) : dir4[30:24];
			o_val[31]    <= is_norm_hi ? ((kind4_b == K_SN) ? (is_snmin_hi || (found4_hi && neg4)) : 1'b0) : dir4[31];
		end
	end

	wire unused_ok = &{1'b0, i_sten, i_inf[15], i_inf[13:12], i_inf[5:1],
		rr3[RR_W-1], uc_u2_hi, uc2_hi_w, cval_st_u1, cval0_st_w, cval1_st_w,
		k0_w, k1_w, e5e0_w, e5b_u2_w, e5b2_w, e5x_u3b_w, e5x3b_w, x3b_lo9_nz_w,
		srgb_val_w, um_sh_hi[6:0], um_sh_lo[6:0], fsh_u3b[9], f[0],
		u_neg_nc, u_wm1_nc, u_hden_nc, u_q_nc};
endmodule

`default_nettype wire
