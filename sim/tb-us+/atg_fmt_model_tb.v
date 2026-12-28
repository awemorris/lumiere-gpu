/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_fmt_model_tb: the format conversions of the RTL against the
 * functional model of hls/atg3/fmt/, with the vectors of
 * sim/model/atg_fmt_model.py (sim/vec/fmt_model.txt; with +full
 * build/fmt_model_full.txt).
 *
 * Under test, by what is in the GPU:
 *   cvt          atg_fmt_cvt, the converter of the vertex fetcher.
 *   f2u8, f2unorm, f2h, srgb_enc, srgbenc, srgb_dec
 *                the converters of the render backend and of the blitter.
 *   rop          colour writes through atg_rop_wb, atg_rop_blend (no
 *                blending) and amb_mem, with the packing path, and with the
 *                float blender for the formats that take it.
 *   caps         the capability block of atg_cp_caps, for the board's build
 *                options and for all of them on.
 * For reference only, no unit of the GPU has them: atg_fmt_comp,
 * atg_fmt_unorm, atg_fmt_f2unorm, am_fp_f2h, atg_fmt_pack, atg_fmt_depth_u24,
 * atg_fmt_depth_key.
 *
 * A difference in one of these is shown but does not make the test fail.
 *
 * A difference does not stop the run.  It is counted by unit and by class,
 * the formats of each class are kept, and the first four of each class are
 * shown.
 *   PASS atg_fmt_model    every unit was compared and no unit of the GPU differs
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_fmt_model_tb;
	`include "atg_fmt_info.vh"
	`include "atg_srgb.vh"
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"

	localparam NDUT = 18, NCLS = 100;
	localparam D_CVT = 0, D_COMP = 1, D_UNORM = 2, D_F2U8 = 3, D_F2UN = 4, D_F2UN_R = 5,
		D_F2H = 6, D_F2H_R = 7, D_ROP = 8, D_PK0 = 9, D_PK2 = 10, D_SDEC = 11,
		D_SENC = 12, D_SBLT = 13, D_DEPTH = 14, D_KEY = 15, D_CAPS = 16;
	/* D_CAPS, + 1 (all options) */

	reg clk = 1'b0;
	always #5 clk = !clk;
	reg rst_n = 1'b0;

	/* ------------------------------------------------------------ counting */
	integer ncmp [0:NDUT-1];
	integer ndiff [0:NDUT*NCLS-1];
	reg [255:0] dfmt [0:NDUT*NCLS-1];
	reg [255:0] seen;

	/* Whether no unit of the GPU has the module. */
	function is_ref;
		input integer d;
		is_ref = d == D_COMP || d == D_UNORM || d == D_F2UN_R || d == D_F2H_R ||
			d == D_PK0 || d == D_PK2 || d == D_DEPTH || d == D_KEY;
	endfunction

	task note;
		input integer dut;
		input integer cls;
		input integer fmt;
		output reg show;
		begin
			show = ndiff[dut * NCLS + cls] < 4;
			ndiff[dut * NCLS + cls] = ndiff[dut * NCLS + cls] + 1;
			dfmt[dut * NCLS + cls][fmt[7:0]] = 1'b1;
		end
	endtask

	function [8*24-1:0] dut_name;
		input integer d;
		case (d)
		D_CVT: dut_name = "cvt(vf)";
		D_COMP: dut_name = "comp(ref)";
		D_UNORM: dut_name = "unorm(ref)";
		D_F2U8: dut_name = "f2u8(rop)";
		D_F2UN: dut_name = "f2unorm(rop)";
		D_F2UN_R: dut_name = "fmt_f2unorm(ref)";
		D_F2H: dut_name = "f2h(rop)";
		D_F2H_R: dut_name = "am_fp_f2h(ref)";
		D_ROP: dut_name = "rop_write";
		D_PK0: dut_name = "fmt_pack_lat0(ref)";
		D_PK2: dut_name = "fmt_pack_lat2(ref)";
		D_SDEC: dut_name = "srgb_dec";
		D_SENC: dut_name = "srgb_enc(rop)";
		D_SBLT: dut_name = "srgbenc(blt)";
		D_DEPTH: dut_name = "depth_u24(ref)";
		D_KEY: dut_name = "depth_key(ref)";
		D_CAPS: dut_name = "caps(board)";
		default: dut_name = "caps(all)";
		endcase
	endfunction

	/* The bits of a FMT word and of the upper half of FMT2. */
	function [8*32-1:0] bit_name;
		input integer n;
		case (n)
		0: bit_name = "OPT_SAMPLED";
		1: bit_name = "OPT_FILTER_LINEAR";
		2: bit_name = "OPT_COLOR_ATTACHMENT";
		3: bit_name = "OPT_BLEND";
		4: bit_name = "OPT_DEPTH_STENCIL";
		5: bit_name = "OPT_STORAGE_ATOMIC";
		6: bit_name = "OPT_BLIT_SRC";
		7: bit_name = "OPT_BLIT_DST";
		8: bit_name = "OPT_STORAGE_IMAGE";
		9: bit_name = "LIN_SAMPLED";
		10: bit_name = "LIN_FILTER_LINEAR";
		11: bit_name = "LIN_COLOR_ATTACHMENT";
		12: bit_name = "LIN_BLEND";
		13: bit_name = "LIN_DEPTH_STENCIL";
		14: bit_name = "LIN_STORAGE_ATOMIC";
		15: bit_name = "LIN_BLIT_SRC";
		16: bit_name = "LIN_BLIT_DST";
		17: bit_name = "LIN_STORAGE_IMAGE";
		18: bit_name = "BUF_UNIFORM_TEXEL";
		19: bit_name = "BUF_STORAGE_TEXEL";
		20: bit_name = "BUF_STORAGE_TEXEL_ATOMIC";
		21: bit_name = "BUF_VERTEX";
		22: bit_name = "SCANOUT";
		32: bit_name = "OPT_TRANSFER_SRC";
		33: bit_name = "OPT_TRANSFER_DST";
		34: bit_name = "OPT_FILTER_MINMAX";
		35: bit_name = "OPT_DEPTH_COMPARE";
		36: bit_name = "OPT_READ_WITHOUT_FORMAT";
		37: bit_name = "OPT_WRITE_WITHOUT_FORMAT";
		38: bit_name = "OPT_MIDPOINT";
		39: bit_name = "OPT_COSITED";
		40: bit_name = "OPT_YCBCR_LINEAR";
		41: bit_name = "OPT_DISJOINT";
		44: bit_name = "LIN_TRANSFER_SRC";
		45: bit_name = "LIN_TRANSFER_DST";
		46: bit_name = "LIN_FILTER_MINMAX";
		47: bit_name = "LIN_DEPTH_COMPARE";
		48: bit_name = "LIN_READ_WITHOUT_FORMAT";
		49: bit_name = "LIN_WRITE_WITHOUT_FORMAT";
		56: bit_name = "BUF_EXT_0";
		57: bit_name = "BUF_EXT_1";
		58: bit_name = "BUF_EXT_2";
		59: bit_name = "BUF_EXT_3";
		default: bit_name = "other bit";
		endcase
	endfunction

	function [8*64-1:0] cls_name;
		input integer d;
		input integer c;
		reg [8*64-1:0] s;
		reg [8*32-1:0] flag;
		begin
			s = "";
			if (d == D_CVT || d == D_COMP) begin
				case (c / 2)
				0: flag = "value";
				1: flag = "special float value";
				2: flag = "stencil aspect";
				3: flag = "stencil aspect, no stencil";
				default: flag = "not a texel format";
				endcase
				$sformat(s, "%0s%0s", flag, c[0] ? ", vertex format" : "");
			end else if (d == D_UNORM) begin
				s = c == 1 ? "width 11 (no format has it)" : "value";
			end else if (d == D_F2U8 || d == D_F2UN || d == D_F2UN_R) begin
				case (c % 3)
				0: flag = "boundary";
				1: flag = "special input";
				default: flag = "random";
				endcase
				$sformat(s, "%0s%0s", flag, c >= 3 ? ", more than 1 code" : ", 1 code");
			end else if (d == D_F2H || d == D_F2H_R || d == D_DEPTH) begin
				s = c == 0 ? "boundary" : c == 1 ? "special input" : "random";
			end else if (d == D_ROP) begin
				if (c == 24)
					s = "model writes, RTL: not a colour attachment";
				else if (c == 25)
					s = "bytes outside the written pixels changed";
				else if (c == 26)
					s = "colour attachment in the RTL, no vector";
				else begin
					case ((c / 2) % 4)
					0: flag = "value";
					1: flag = "special float input";
					2: flag = "integer in range";
					default: flag = "integer out of range";
					endcase
					$sformat(s, "path %0d, %0s%0s", c / 8, flag, c[0] ? ", more than 1 code" :
						", 1 code");
				end
			end else if (d == D_PK0 || d == D_PK2) begin
				case (c / 2)
				0: flag = "value";
				1: flag = "special float input";
				2: flag = "integer in range";
				default: flag = "integer out of range";
				endcase
				$sformat(s, "%0s%0s", flag, c[0] ? ", more than 1 code" : ", 1 code");
			end else if (d == D_SENC || d == D_SBLT) begin
				$sformat(s, "%0s%0s", c >= 2 ? "special or above 1" : "value in range",
					c[0] ? ", more than 1 code" : ", 1 code");
			end else if (d == D_KEY) begin
				s = c == 0 ? "with a NaN" : c == 1 ? "with a denormal" : c == 2 ? "with -0" :
					"other";
			end else if (d >= D_CAPS) begin
				if (c < 32)
					$sformat(s, "FMT %0s", bit_name(c));
				else if (c < 64)
					$sformat(s, "FMT2[63:32] %0s", bit_name(c));
				else if (c < 96)
					$sformat(s, "FMT2[31:0] %0s", bit_name(c - 64));
				else
					s = c == 96 ? "header word" : "outside the format tables";
			end else
				s = "value";
			cls_name = s;
		end
	endfunction

	/* ------------------------------------------------------------ units */
	reg [127:0] cv_raw = 0;
	reg [67:0] cv_inf = 0;
	reg [1:0] cv_k = 0;
	reg cv_sten = 0;
	wire [31:0] cv_o, comp_o;
	atg_fmt_cvt u_cvt (.clk(clk), .rst_n(rst_n), .i_raw(cv_raw), .i_inf(cv_inf), .i_k(cv_k),
		.i_sten(cv_sten), .o_val(cv_o));
	atg_fmt_comp u_comp (.raw(cv_raw), .inf(cv_inf), .k(cv_k), .sten(cv_sten), .v(comp_o));

	reg [23:0] u_c = 0;
	reg [5:0] u_w = 0;
	wire [31:0] u_f;
	atg_fmt_unorm u_unorm (.c(u_c), .w(u_w), .f(u_f));

	reg [31:0] fx = 0;
	reg [5:0] fw = 6'd1;
	wire [7:0] f2u8_o;
	wire [15:0] r10_o, r8_o, r2_o, fun_o, h3_o, h0_o;
	atg_rop_f2u8 u_f2u8 (.f(fx), .u(f2u8_o));
	atg_rop_f2unorm #(.W_CONST(10)) u_r10 (.clk(clk), .rst_n(rst_n), .en(1'b1), .f(fx), .u(r10_o));
	atg_rop_f2unorm #(.W_CONST(8)) u_r8 (.clk(clk), .rst_n(rst_n), .en(1'b1), .f(fx), .u(r8_o));
	atg_rop_f2unorm #(.W_CONST(2)) u_r2 (.clk(clk), .rst_n(rst_n), .en(1'b1), .f(fx), .u(r2_o));
	atg_fmt_f2unorm u_fun (.f(fx), .w(fw), .u(fun_o));
	atg_rop_f2h u_f2h (.clk(clk), .rst_n(rst_n), .en(1'b1), .f(fx), .h(h3_o));
	am_fp_f2h #(.LAT(0)) u_f2h0 (.f(fx), .h(h0_o));

	/* atg_fmt_pack with its two converters a component, as sim/tb-us+/atg_fmt_tb.v. */
	localparam integer NPK = 34;
	localparam [8*NPK-1:0] PKF = {8'h6C, 8'h6B, 8'h6A, 8'h5C, 8'h5B, 8'h5A, 8'h54, 8'h53, 8'h52,
		8'h44, 8'h43, 8'h42, 8'h3C, 8'h3B, 8'h3A, 8'h34, 8'h33, 8'h32, 8'h2C, 8'h28, 8'h24,
		8'h23, 8'h22, 8'h20, 8'h1B, 8'h1A, 8'h18, 8'h13, 8'h12, 8'h10, 8'h05, 8'h04, 8'h03,
		8'h02};
	reg [127:0] pc = 0;
	reg [7:0] pfmt = 0;
	reg [3:0] pwm = 0;
	wire [67:0] pinf = atg_fmt_info(pfmt);
	wire [63:0] pun, phf;
	genvar gk;
	generate
	for (gk = 0; gk < 4; gk = gk + 1) begin : g_conv
		atg_fmt_f2unorm u_un (.f(pc[32 * gk +: 32]), .w(pinf[23 + 13 * gk +: 6]),
			.u(pun[16 * gk +: 16]));
		am_fp_f2h #(.LAT(0)) u_hf (.f(pc[32 * gk +: 32]), .h(phf[16 * gk +: 16]));
	end
	endgenerate
	wire [255:0] pk0_o, pk2_o;
	atg_fmt_pack #(.N(NPK), .FMTS(PKF), .LAT(0)) u_pk0 (.clk(clk), .rst_n(rst_n), .en(1'b1),
		.c(pc), .un(pun), .hf(phf), .fmt(pfmt), .wm(pwm), .o(pk0_o));
	atg_fmt_pack #(.N(NPK), .FMTS(PKF), .LAT(2)) u_pk2 (.clk(clk), .rst_n(rst_n), .en(1'b1),
		.c(pc), .un(pun), .hf(phf), .fmt(pfmt), .wm(pwm), .o(pk2_o));

	wire [7:0] senc_o, sblt_o;
	atg_srgb_enc u_senc (.clk(clk), .rst_n(rst_n), .en(1'b1), .b_a(fx), .b_b(fx), .b_c(fx),
		.srgb(senc_o));
	reg sb_valid = 1'b0;
	wire sb_ready, sb_ovalid;
	atg_fmt_srgbenc u_sblt (.clk(clk), .rst_n(rst_n), .i_valid(sb_valid), .i_ready(sb_ready),
		.i_x(fx), .o_valid(sb_ovalid), .o_ready(1'b1), .o_code(sblt_o));

	wire [23:0] du_o;
	atg_fmt_depth_u24 u_du (.f(fx), .u(du_o));
	reg [31:0] ka = 0, kb = 0;
	wire [32:0] ka_k, kb_k;
	atg_fmt_depth_key u_ka (.f(ka), .k(ka_k));
	atg_fmt_depth_key u_kb (.f(kb), .k(kb_k));

	reg [9:0] cidx = 0;
	wire [31:0] cap_board, cap_all;
	/* The table of atg_fmt_model.py: the board's options. */
	atg_cp_caps #(.GHCI_MINOR(0), .NSU(1), .HAS_VF(1), .HAS_TU(1), .HAS_ROP(1), .HAS_DISP(1),
		.HAS_BLT(1), .HAS_CPU(1), .MRT_COUNT(4'd1), .HAS_FFILT(0), .TU_BILINEAR(0),
		.HAS_BC(0), .HAS_ETC(0), .ENABLE_ASTC(0), .ENABLE_ASTC_HDR(0),
		.ENABLE_SAMPLER_MINMAX(0), .ENABLE_SAMPLER_YCBCR(0), .HAS_FMT_SRGB(1),
		.HAS_FMT_RGB565(0), .HAS_D16(0), .HAS_D24S8(1), .HAS_D32F(0), .HAS_STENCIL(1),
		.HAS_FBLEND(0), .HAS_ROP_PACK(0), .ENABLE_TEXEL_BUFFER(0),
		.ENABLE_OPT_STORAGE_IMAGE(0), .DC_FIXED_VGA(1)
	) u_cap_board (.clk(clk), .rst_n(rst_n), .r_idx(cidx), .r_data(cap_board), .fmt_idx(8'd0));
	atg_cp_caps #(.GHCI_MINOR(1), .NSU(1), .HAS_VF(1), .HAS_TU(1), .HAS_ROP(1), .HAS_DISP(1),
		.HAS_BLT(1), .HAS_CPU(1), .MRT_COUNT(4'd4), .HAS_FFILT(1), .TU_BILINEAR(1),
		.HAS_BC(1), .HAS_BC6H(1), .HAS_BC7(1),	/* the model has one BC option */
		.HAS_ETC(1), .ENABLE_ASTC(1), .ENABLE_ASTC_HDR(1),
		.ENABLE_SAMPLER_MINMAX(1), .ENABLE_SAMPLER_YCBCR(1), .HAS_FMT_SRGB(1),
		.HAS_FMT_RGB565(1), .HAS_D16(1), .HAS_D24S8(1), .HAS_D32F(1), .HAS_STENCIL(1),
		.HAS_D32S8(1), .HAS_S8(1),
		.HAS_FBLEND(1), .HAS_ROP_PACK(1), .ENABLE_TEXEL_BUFFER(1),
		.ENABLE_OPT_STORAGE_IMAGE(1), .DC_FIXED_VGA(0)
	) u_cap_all (.clk(clk), .rst_n(rst_n), .r_idx(cidx), .r_data(cap_all), .fmt_idx(8'd0));

	/* The render backend, one sample, one attachment, its clock stopped while
	 * the other sections run. */
	localparam LINE_BYTES = 32, LINE_SHIFT = 5;
	localparam [31:0] RT_BASE_A = 32'h2000, RT_STRIDE_A = 32'd512;
	localparam integer RT_WORDS = 4 * 512 / 4;
	/* Two builds of the backend share the memory: with the float blender for
	 * the formats that take it, without it (much cheaper to simulate) for
	 * the others.  Only the one in use is clocked. */
	reg rop_on = 1'b0, rop_reset = 1'b0, rop_fb = 1'b0;
	wire mclk = clk & rop_on;
	wire rclk0 = clk & (rop_reset | rop_on & !rop_fb);
	wire rclk1 = clk & (rop_reset | rop_on & rop_fb);
	reg rrst_n = 1'b0;
	reg st_we = 1'b0;
	reg [8:0] st_idx = 0;
	reg [31:0] st_wdata = 0;
	reg d_valid = 1'b0;
	reg [31:0] d_xy = 0;
	reg [15:0] d_smask = 0;
	reg [511:0] d_color = 0;
	wire d_ready0, d_ready1, rbusy0, rbusy1;
	wire d_ready = rop_fb ? d_ready1 : d_ready0;
	wire rbusy = rop_fb ? rbusy1 : rbusy0;
	wire req_ready, rsp_valid, rsp_write, rsp_error;
	wire req_valid0, req_valid1, req_write0, req_write1;
	wire [31-LINE_SHIFT:0] req_line0, req_line1;
	wire [LINE_BYTES-1:0] req_be0, req_be1;
	wire [LINE_BYTES*8-1:0] req_wdata0, req_wdata1, rsp_rdata;
	wire [7:0] req_tag0, req_tag1, rsp_tag;
	wire req_valid = rop_fb ? req_valid1 : req_valid0;
	wire req_write = rop_fb ? req_write1 : req_write0;
	wire [31-LINE_SHIFT:0] req_line = rop_fb ? req_line1 : req_line0;
	wire [LINE_BYTES-1:0] req_be = rop_fb ? req_be1 : req_be0;
	wire [LINE_BYTES*8-1:0] req_wdata = rop_fb ? req_wdata1 : req_wdata0;
	wire [7:0] req_tag = rop_fb ? req_tag1 : req_tag0;
	atg_fmt_model_rop #(.FBLEND(0)) u_rop0 (.clk(rclk0), .rst_n(rrst_n), .st_we(st_we),
		.st_idx(st_idx), .st_wdata(st_wdata), .d_valid(d_valid & !rop_fb), .d_ready(d_ready0),
		.d_xy(d_xy), .d_smask(d_smask), .d_color(d_color), .busy(rbusy0), .req_valid(req_valid0),
		.req_ready(req_ready), .req_write(req_write0), .req_line(req_line0), .req_be(req_be0),
		.req_wdata(req_wdata0), .req_tag(req_tag0), .rsp_valid(rsp_valid), .rsp_write(rsp_write),
		.rsp_tag(rsp_tag), .rsp_rdata(rsp_rdata), .rsp_error(rsp_error));
	atg_fmt_model_rop #(.FBLEND(1)) u_rop1 (.clk(rclk1), .rst_n(rrst_n), .st_we(st_we),
		.st_idx(st_idx), .st_wdata(st_wdata), .d_valid(d_valid & rop_fb), .d_ready(d_ready1),
		.d_xy(d_xy), .d_smask(d_smask), .d_color(d_color), .busy(rbusy1), .req_valid(req_valid1),
		.req_ready(req_ready), .req_write(req_write1), .req_line(req_line1), .req_be(req_be1),
		.req_wdata(req_wdata1), .req_tag(req_tag1), .rsp_valid(rsp_valid), .rsp_write(rsp_write),
		.rsp_tag(rsp_tag), .rsp_rdata(rsp_rdata), .rsp_error(rsp_error));
	amb_mem #(.LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT), .MEM_WORDS(8192), .SEED(3)) u_mem (
		.clk(mclk), .rst_n(rrst_n), .req_valid(req_valid), .req_ready(req_ready),
		.req_write(req_write), .req_line(req_line), .req_be(req_be), .req_wdata(req_wdata),
		.req_tag(req_tag), .rsp_valid(rsp_valid), .rsp_write(rsp_write), .rsp_tag(rsp_tag),
		.rsp_rdata(rsp_rdata), .rsp_error(rsp_error));

	/* ------------------------------------------------------------ R: texels */
	reg pl_v [0:6];
	reg [31:0] pl_exp [0:6];
	reg [31:0] pl_info [0:6];	/* {class[15:0], k, sten, fmt} */
	reg [127:0] pl_raw [0:6];
	integer pl_at = 0, pl_pending = 0;

	task cvt_step;
		input valid;
		input integer cls;
		input [7:0] fmt;
		input sten;
		input [1:0] k;
		input [127:0] raw;
		input [31:0] exp;
		reg show;
		begin
			@(negedge clk);
			if (pl_v[pl_at]) begin
				ncmp[D_CVT] = ncmp[D_CVT] + 1;
				pl_pending = pl_pending - 1;
				if (cv_o !== pl_exp[pl_at]) begin
					note(D_CVT, pl_info[pl_at][31:16], pl_info[pl_at][7:0], show);
					if (show)
						$display("diff %0s [%0s]: fmt %h sten %0d k %0d raw %h: rtl %h model %h",
							dut_name(D_CVT), cls_name(D_CVT, pl_info[pl_at][31:16]),
							pl_info[pl_at][7:0], pl_info[pl_at][8], pl_info[pl_at][10:9],
							pl_raw[pl_at], cv_o, pl_exp[pl_at]);
				end
			end
			cv_raw = raw;
			cv_inf = atg_fmt_info(fmt);
			cv_k = k;
			cv_sten = sten;
			pl_v[pl_at] = valid;
			pl_exp[pl_at] = exp;
			pl_info[pl_at] = {cls[15:0], 5'd0, k, sten, fmt};
			pl_raw[pl_at] = raw;
			if (valid)
				pl_pending = pl_pending + 1;
			pl_at = pl_at == 6 ? 0 : pl_at + 1;
			#1;
			if (valid) begin
				ncmp[D_COMP] = ncmp[D_COMP] + 1;
				if (comp_o !== exp) begin
					note(D_COMP, cls, fmt, show);
					if (show)
						$display("diff %0s [%0s]: fmt %h sten %0d k %0d raw %h: rtl %h model %h",
							dut_name(D_COMP), cls_name(D_COMP, cls), fmt, sten, k, raw, comp_o, exp);
				end
			end
		end
	endtask

	task cvt_flush;
		while (pl_pending > 0)
			cvt_step(1'b0, 0, 8'd0, 1'b0, 2'd0, 128'd0, 32'd0);
	endtask

	task do_texel;
		input [3:0] flag;
		input [7:0] fmt;
		input sten;
		input [127:0] raw;
		input [127:0] exp;	/* {v3, v2, v1, v0} */
		reg [22:0] feat;
		integer k, cls;
		begin
			feat = atg_fmt_feat(fmt, 1'b0, 1'b0);
			cls = 2 * flag + feat[21];
			for (k = 0; k < 4; k = k + 1)
				cvt_step(1'b1, cls, fmt, sten, k[1:0], raw, exp[32 * k +: 32]);
		end
	endtask

	/* ------------------------------------------------------------ scalars */
	function integer absdiff;
		input [31:0] a, b;
		absdiff = a > b ? a - b : b - a;
	endfunction

	/* One binary32 to UNORM comparison: the class splits at one code. */
	task check_un;
		input integer dut;
		input [3:0] flag;
		input integer w;
		input [31:0] x;
		input [31:0] got;
		input [31:0] exp;
		reg show;
		integer cls;
		begin
			ncmp[dut] = ncmp[dut] + 1;
			if (got !== exp) begin
				cls = flag + (^got === 1'bx || absdiff(got, exp) > 1 ? 3 : 0);
				note(dut, cls, w, show);
				if (show)
					$display("diff %0s [%0s]: width %0d x %h: rtl %h model %h", dut_name(dut),
						cls_name(dut, cls), w, x, got, exp);
			end
		end
	endtask

	task do_to_unorm;
		input [3:0] flag;
		input integer w;
		input [31:0] x;
		input [31:0] exp;
		begin
			@(negedge clk);
			fx = x;
			fw = w[5:0];
			#1;
			check_un(D_F2UN_R, flag, w, x, {16'd0, fun_o}, exp);
			if (w == 8)
				check_un(D_F2U8, flag, w, x, {24'd0, f2u8_o}, exp);
			if (w == 2 || w == 8 || w == 10) begin
				repeat (4) @(posedge clk);
				#1;
				check_un(D_F2UN, flag, w, x, {16'd0, w == 10 ? r10_o : w == 8 ? r8_o : r2_o}, exp);
			end
		end
	endtask

	task do_to_half;
		input [3:0] flag;
		input [31:0] x;
		input [15:0] exp;
		reg show;
		begin
			@(negedge clk);
			fx = x;
			repeat (4) @(posedge clk);
			#1;
			ncmp[D_F2H] = ncmp[D_F2H] + 1;
			if (h3_o !== exp) begin
				note(D_F2H, flag, 8'h34, show);
				if (show)
					$display("diff %0s [%0s]: x %h: rtl %h model %h", dut_name(D_F2H),
						cls_name(D_F2H, flag), x, h3_o, exp);
			end
			ncmp[D_F2H_R] = ncmp[D_F2H_R] + 1;
			if (h0_o !== exp) begin
				note(D_F2H_R, flag, 8'h34, show);
				if (show)
					$display("diff %0s [%0s]: x %h: rtl %h model %h", dut_name(D_F2H_R),
						cls_name(D_F2H_R, flag), x, h0_o, exp);
			end
		end
	endtask

	task do_unorm;
		input [3:0] flag;
		input integer w;
		input [23:0] c;
		input [31:0] exp;
		reg show;
		begin
			u_c = c;
			u_w = w[5:0];
			#1;
			ncmp[D_UNORM] = ncmp[D_UNORM] + 1;
			if (u_f !== exp) begin
				note(D_UNORM, flag, w, show);
				if (show)
					$display("diff %0s [%0s]: width %0d code %h: rtl %h model %h",
						dut_name(D_UNORM), cls_name(D_UNORM, flag), w, c, u_f, exp);
			end
		end
	endtask

	task do_srgb_dec;
		input [7:0] c;
		input [31:0] exp;
		reg show;
		reg [31:0] got;
		begin
			got = atg_srgb_dec(c);
			ncmp[D_SDEC] = ncmp[D_SDEC] + 1;
			if (got !== exp) begin
				note(D_SDEC, 0, 8'h24, show);
				if (show)
					$display("diff %0s: code %h: rtl %h model %h", dut_name(D_SDEC), c, got, exp);
			end
		end
	endtask

	task check_srgb;
		input integer dut;
		input [3:0] flag;
		input [31:0] x;
		input [7:0] got;
		input [7:0] exp;
		reg show;
		integer cls;
		begin
			ncmp[dut] = ncmp[dut] + 1;
			if (got !== exp) begin
				cls = 2 * flag + (^got === 1'bx || absdiff(got, exp) > 1);
				note(dut, cls, 8'h24, show);
				if (show)
					$display("diff %0s [%0s]: x %h: rtl %h model %h", dut_name(dut),
						cls_name(dut, cls), x, got, exp);
			end
		end
	endtask

	task do_srgb_enc;
		input [3:0] flag;
		input [31:0] x;
		input [7:0] exp;
		integer n;
		begin
			@(negedge clk);
			fx = x;
			repeat (5) @(posedge clk);
			#1;
			check_srgb(D_SENC, flag, x, senc_o, exp);
			@(negedge clk);
			n = 0;
			while (!sb_ready && n < 100) begin
				@(negedge clk);
				n = n + 1;
			end
			sb_valid = 1'b1;
			@(negedge clk);
			sb_valid = 1'b0;
			n = 0;
			while (!sb_ovalid && n < 100) begin
				@(negedge clk);
				n = n + 1;
			end
			check_srgb(D_SBLT, flag, x, sb_ovalid ? sblt_o : 8'hxx, exp);
		end
	endtask

	task do_depth;
		input [3:0] flag;
		input [31:0] x;
		input [23:0] exp;
		reg show;
		begin
			fx = x;
			#1;
			ncmp[D_DEPTH] = ncmp[D_DEPTH] + 1;
			if (du_o !== exp) begin
				note(D_DEPTH, flag, 8'h71, show);
				if (show)
					$display("diff %0s [%0s]: x %h: rtl %h model %h", dut_name(D_DEPTH),
						cls_name(D_DEPTH, flag), x, du_o, exp);
			end
		end
	endtask

	/* Bit op of the masks: that comparison (never, less, equal, ... always). */
	task do_key;
		input [3:0] flag;
		input [31:0] a, b;
		input [7:0] exp;
		reg lt, eq;
		reg [7:0] got;
		reg show;
		begin
			ka = a;
			kb = b;
			#1;
			lt = $signed(ka_k) < $signed(kb_k);
			eq = ka_k === kb_k;
			got = {1'b1, !lt, !eq, !(lt || eq), lt || eq, eq, lt, 1'b0};
			ncmp[D_KEY] = ncmp[D_KEY] + 1;
			if (got !== exp) begin
				note(D_KEY, flag, 8'h72, show);
				if (show)
					$display("diff %0s [%0s]: a %h b %h: rtl ops %b model %b", dut_name(D_KEY),
						cls_name(D_KEY, flag), a, b, got, exp);
			end
		end
	endtask

	/* ------------------------------------------------------------ P: writes */
	reg [127:0] q_c [0:63];
	reg [127:0] q_data [0:63];
	reg [127:0] q_mask [0:63];
	reg [3:0] q_flag [0:63];
	integer qn = 0;
	reg [7:0] q_fmt;
	reg [3:0] q_wm;
	reg [31:0] want_w [0:RT_WORDS-1];
	reg [4*RT_WORDS-1:0] in_pix;	/* the bytes of the run's pixels */
	reg rop_started = 1'b0;
	integer rop_runs = 0, rop_clocks = 0;
	always @(posedge mclk)
		rop_clocks = rop_clocks + 1;

	/* More than one code of some field, or a bit outside the fields. */
	function big_diff;
		input [7:0] fmt;
		input [127:0] a, b;
		reg [67:0] inf;
		reg [127:0] rest, fa, fb, m;
		integer c, w, p;
		begin
			inf = atg_fmt_info(fmt);
			rest = a ^ b;
			big_diff = ^a === 1'bx;
			for (c = 0; c < 4; c = c + 1) begin
				p = inf[16 + 13 * c +: 7];
				w = inf[23 + 13 * c +: 6];
				if (w != 0) begin
					m = (128'd1 << w) - 128'd1;
					fa = (a >> p) & m;
					fb = (b >> p) & m;
					if ((fa > fb ? fa - fb : fb - fa) > 128'd1)
						big_diff = 1'b1;
					rest = rest & ~(m << p);
				end
			end
			if (rest != 128'd0)
				big_diff = 1'b1;
		end
	endfunction

	task check_pack;
		input integer dut;
		input integer i;
		input [255:0] o;
		reg [127:0] data, mask;
		reg show;
		integer cls;
		begin
			mask = ~o[255:128];
			data = o[127:0] & mask;
			ncmp[dut] = ncmp[dut] + 1;
			if (data !== q_data[i] || mask !== q_mask[i]) begin
				cls = 2 * q_flag[i] + (mask !== q_mask[i] || big_diff(q_fmt, data, q_data[i]));
				note(dut, cls, q_fmt, show);
				if (show)
					$display("diff %0s [%0s]: fmt %h wm %h rgba %h: rtl data %h mask %h model %h %h",
						dut_name(dut), cls_name(dut, cls), q_fmt, q_wm, q_c[i], data, mask,
						q_data[i], q_mask[i]);
			end
		end
	endtask

	task st_put;
		input [8:0] i_;
		input [31:0] val;
		begin
			@(negedge clk);
			st_we = 1'b1;
			st_idx = i_;
			st_wdata = val;
			@(negedge clk);
			st_we = 1'b0;
		end
	endtask

	function [31:0] background;
		input integer n;
		background = {n[7:0] ^ 8'h5A, n[7:0] + 8'h33, ~n[7:0], n[7:0] ^ 8'hC3};
	endfunction

	task rop_run;
		reg [67:0] inf;
		reg [22:0] feat;
		reg [127:0] got, exp, data, mask;
		reg accepted, show, attach, stray;
		integer ps, i, j, l, byte_at, addr, x, y, n, path, cls;
		begin
			inf = atg_fmt_info(q_fmt);
			feat = atg_fmt_feat(q_fmt, 1'b0, 1'b0);
			attach = feat[2];
			ps = inf[5:1];
			path = (q_fmt == 8'h28 || q_fmt == 8'h20 || q_fmt == 8'h02 || q_fmt == 8'h10 ||
				q_fmt == 8'h18 || q_fmt == 8'h03) ? 0 :
				(q_fmt == 8'h24 || q_fmt == 8'h2C || q_fmt == 8'h04 || q_fmt == 8'h34 ||
				q_fmt == 8'h3C || q_fmt == 8'h44) ? 1 : 2;
			@(negedge clk);
			rop_fb = path == 1;
			rop_on = 1'b1;
			if (!rop_started) begin
				rop_reset = 1'b1;
				repeat (4) @(negedge clk);
				rrst_n = 1'b1;
				repeat (2) @(negedge clk);
				rop_reset = 1'b0;
				repeat (2) @(negedge clk);
				rop_started = 1'b1;
			end
			for (i = 0; i < RT_WORDS; i = i + 1) begin
				want_w[i] = background(i);
				u_mem.poke(RT_BASE_A + 4 * i, background(i));
			end
			in_pix = {4 * RT_WORDS{1'b0}};
			st_put(GHCI_S_MS_CTRL, 32'd0);
			st_put(GHCI_S_ROP_CTRL, 32'd0);
			st_put(GHCI_S_RT_FORMATS, {24'd0, q_fmt});
			st_put(GHCI_S_RT_FORMAT, 32'd0);
			st_put(GHCI_S_BLEND, 32'd0);
			st_put(GHCI_S_BLEND_CONST, 32'd0);
			st_put(GHCI_S_WRITE_MASK, {28'd0, q_wm});
			st_put(GHCI_S_RT_BASE, RT_BASE_A);
			st_put(GHCI_S_RT_STRIDE, RT_STRIDE_A);
			repeat (16) @(negedge clk);
			/* Quad j covers the pixels (2j, 0), (2j + 1, 0), (2j, 1), (2j + 1, 1). */
			for (j = 0; 4 * j < qn; j = j + 1) begin
				d_smask = 16'd0;
				d_color = 512'd0;
				for (l = 0; l < 4; l = l + 1)
					if (4 * j + l < qn) begin
						d_smask[4 * l] = 1'b1;
						d_color[128 * l +: 128] = q_c[4 * j + l];
					end
				d_xy = 2 * j;
				d_valid = 1'b1;
				accepted = 1'b0;
				n = 0;
				while (!accepted && n < 2000) begin
					#4;
					accepted = d_ready;
					@(negedge clk);
					n = n + 1;
				end
				d_valid = 1'b0;
			end
			repeat (8) @(negedge clk);
			n = 0;
			while (rbusy !== 1'b0 && n < 5000) begin
				@(negedge clk);
				n = n + 1;
			end
			if (rbusy !== 1'b0) begin
				$display("FAIL atg_fmt_model: the render backend stays busy, fmt %h wm %h", q_fmt,
					q_wm);
				$finish;
			end
			for (i = 0; i < qn; i = i + 1) begin
				x = 2 * (i / 4) + (i % 4) % 2;
				y = (i % 4) / 2;
				byte_at = y * 512 + x * ps;
				got = 128'd0;
				exp = 128'd0;
				for (j = 0; j < ps; j = j + 1) begin
					addr = byte_at + j;
					data = {96'd0, u_mem.peek(RT_BASE_A + (addr & ~3))};
					got[8 * j +: 8] = data[8 * (addr & 3) +: 8];
					data = {96'd0, want_w[addr / 4]};
					exp[8 * j +: 8] = (data[8 * (addr & 3) +: 8] & ~q_mask[i][8 * j +: 8]) |
						(q_data[i][8 * j +: 8] & q_mask[i][8 * j +: 8]);
					in_pix[addr] = 1'b1;
				end
				ncmp[D_ROP] = ncmp[D_ROP] + 1;
				if (got !== exp) begin
					cls = !attach ? 24 : 8 * path + 2 * q_flag[i] + big_diff(q_fmt, got, exp);
					note(D_ROP, cls, q_fmt, show);
					if (show)
						$display("diff %0s [%0s]: fmt %h wm %h rgba %h: memory %h model %h", dut_name(D_ROP),
							cls_name(D_ROP, cls), q_fmt, q_wm, q_c[i], got, exp);
				end
			end
			/* Every byte outside the pixels of the run keeps its value. */
			stray = 1'b0;
			for (addr = 0; addr < 4 * RT_WORDS; addr = addr + 1)
				if (!in_pix[addr]) begin
					data = {96'd0, u_mem.peek(RT_BASE_A + (addr & ~3))};
					mask = {96'd0, want_w[addr / 4]};
					if (data[8 * (addr & 3) +: 8] !== mask[8 * (addr & 3) +: 8])
						stray = 1'b1;
				end
			if (stray) begin
				note(D_ROP, 25, q_fmt, show);
				if (show)
					$display("diff %0s [%0s]: fmt %h wm %h, run of %0d pixels", dut_name(D_ROP),
						cls_name(D_ROP, 25), q_fmt, q_wm, qn);
			end
			rop_on = 1'b0;
			rop_runs = rop_runs + 1;
		end
	endtask

	task flush_writes;
		reg [67:0] inf;
		reg [22:0] feat;
		integer i;
		begin
			if (qn > 0) begin
				inf = atg_fmt_info(q_fmt);
				feat = atg_fmt_feat(q_fmt, 1'b0, 1'b0);
				/* atg_fmt_pack takes sRGB codes for sRGB: not compared here. */
				if (feat[2] && inf[11:9] != ATG_FMT_SRGB)
					for (i = 0; i < qn; i = i + 1) begin
						@(negedge clk);
						pc = q_c[i];
						pfmt = q_fmt;
						pwm = q_wm;
						#1;
						check_pack(D_PK0, i, pk0_o);
						repeat (2) @(posedge clk);
						#1;
						check_pack(D_PK2, i, pk2_o);
					end
				rop_run;
				qn = 0;
			end
		end
	endtask

	task do_write;
		input [3:0] flag;
		input [7:0] fmt;
		input [3:0] wm;
		input [127:0] c;
		input [127:0] data, mask;
		begin
			if (qn > 0 && (fmt != q_fmt || wm != q_wm || qn == 64))
				flush_writes;
			q_fmt = fmt;
			q_wm = wm;
			q_c[qn] = c;
			q_data[qn] = data;
			q_mask[qn] = mask;
			q_flag[qn] = flag;
			qn = qn + 1;
			seen[fmt] = 1'b1;
		end
	endtask

	/* ------------------------------------------------------------ C: caps */
	task do_cap;
		input [1:0] cfg;
		input [9:0] idx;
		input [31:0] exp, mask;
		reg [31:0] got, d;
		reg show;
		integer b, cls, fmt, count, second;
		begin
			cidx = idx;
			#1;
			got = cfg == 1 ? cap_all : cap_board;
			ncmp[D_CAPS + cfg] = ncmp[D_CAPS + cfg] + 1;
			d = (got ^ exp) & mask;
			if (d !== 32'd0) begin
				count = cfg == 1 ? 214 : 160;
				second = cfg == 1 ? 246 : 0;
				for (b = 0; b < 32; b = b + 1)
					if (d[b] !== 1'b0) begin
						fmt = 0;
						if (idx < 32)
							cls = 96;
						else if (idx < 32 + count) begin
							cls = b;
							fmt = idx - 32;
						end else if (second != 0 && idx >= second && idx < second + 2 * count) begin
							fmt = (idx - second) / 2;
							cls = (idx - second) % 2 == 1 ? 32 + b : 64 + b;
						end else
							cls = 97;
						note(D_CAPS + cfg, cls, fmt, show);
						if (show)
							$display("diff %0s [%0s]: word %0d fmt %h: rtl %h model %h",
								dut_name(D_CAPS + cfg), cls_name(D_CAPS + cfg, cls), idx, fmt[7:0],
								got & mask, exp & mask);
					end
			end
		end
	endtask

	/* ------------------------------------------------------------ run */
	integer fd, code, i, d, c, total, nkinds;
	reg [7:0] tag;
	reg [7:0] last_tag = 0;
	reg [31:0] a0, a1, a2, a3;
	reg [31:0] v0, v1, v2, v3;
	reg [127:0] r128, data128, mask128;

	initial begin
		#4000000000;
		$display("FAIL atg_fmt_model: timeout");
		$finish;
	end

	initial begin
		for (i = 0; i < NDUT; i = i + 1)
			ncmp[i] = 0;
		for (i = 0; i < NDUT * NCLS; i = i + 1) begin
			ndiff[i] = 0;
			dfmt[i] = 256'd0;
		end
		for (i = 0; i < 7; i = i + 1)
			pl_v[i] = 1'b0;
		seen = 256'd0;
		if ($test$plusargs("full"))
			fd = $fopen("build/fmt_model_full.txt", "r");
		else
			fd = $fopen("sim/vec/fmt_model.txt", "r");
		if (fd == 0) begin
			$display("FAIL atg_fmt_model: no vector file (sim/model/atg_fmt_model.py)");
			$finish;
		end
		repeat (4) @(negedge clk);
		rst_n = 1'b1;
		repeat (4) @(negedge clk);
		code = 1;
		while (code > 0) begin
			code = $fscanf(fd, " %c", tag);
			if (code <= 0)
				code = 0;
			else begin
				if (tag != last_tag) begin
					$display("records of kind %c", tag);
					$fflush;
					last_tag = tag;
				end
				if (tag != "R")
					cvt_flush;
				if (tag != "P")
					flush_writes;
				case (tag)
				"R": begin
					code = $fscanf(fd, " %h %h %h %h %h %h %h %h", a0, a1, a2, r128, v0, v1, v2, v3);
					do_texel(a0[3:0], a1[7:0], a2[0], r128, {v3, v2, v1, v0});
				end
				"U": begin
					code = $fscanf(fd, " %h %h %h %h", a0, a1, a2, v0);
					do_unorm(a0[3:0], a1, a2[23:0], v0);
				end
				"F": begin
					code = $fscanf(fd, " %h %h %h %h", a0, a1, a2, v0);
					do_to_unorm(a0[3:0], a1, a2, v0);
				end
				"H": begin
					code = $fscanf(fd, " %h %h %h", a0, a1, v0);
					do_to_half(a0[3:0], a1, v0[15:0]);
				end
				"P": begin
					code = $fscanf(fd, " %h %h %h %h %h %h %h %h %h", a0, a1, a2, v0, v1, v2, v3,
						data128, mask128);
					do_write(a0[3:0], a1[7:0], a2[3:0], {v3, v2, v1, v0}, data128, mask128);
				end
				"D": begin
					code = $fscanf(fd, " %h %h", a0, v0);
					do_srgb_dec(a0[7:0], v0);
				end
				"E": begin
					code = $fscanf(fd, " %h %h %h", a0, a1, v0);
					do_srgb_enc(a0[3:0], a1, v0[7:0]);
				end
				"Z": begin
					code = $fscanf(fd, " %h %h %h", a0, a1, v0);
					do_depth(a0[3:0], a1, v0[23:0]);
				end
				"K": begin
					code = $fscanf(fd, " %h %h %h %h", a0, a1, a2, v0);
					do_key(a0[3:0], a1, a2, v0[7:0]);
				end
				"C": begin
					code = $fscanf(fd, " %h %h %h %h", a0, a1, v0, v1);
					do_cap(a0[1:0], a1[9:0], v0, v1);
				end
				default: begin
					$display("FAIL atg_fmt_model: bad record %h", tag);
					$finish;
				end
				endcase
			end
		end
		cvt_flush;
		flush_writes;
		$fclose(fd);
		for (i = 0; i < 256; i = i + 1) begin : seen_loop
			reg [22:0] feat;
			reg show;
			feat = atg_fmt_feat(i[7:0], 1'b0, 1'b0);
			if (feat[2] && !seen[i]) begin
				note(D_ROP, 26, i, show);
				if (show)
					$display("diff %0s [%0s]: fmt %h", dut_name(D_ROP), cls_name(D_ROP, 26), i[7:0]);
			end
		end

		$display("rop_write: %0d runs, %0d clocks", rop_runs, rop_clocks);
		total = 0;
		nkinds = 0;
		for (d = 0; d < NDUT; d = d + 1) begin
			a0 = 0;
			for (c = 0; c < NCLS; c = c + 1)
				a0 = a0 + ndiff[d * NCLS + c];
			$display("unit %0s: compared %0d, differences %0d", dut_name(d), ncmp[d], a0);
			for (c = 0; c < NCLS; c = c + 1)
				if (ndiff[d * NCLS + c] != 0) begin
					$write("  kind %0s [%0s]: %0d, formats:", dut_name(d), cls_name(d, c),
						ndiff[d * NCLS + c]);
					for (i = 0; i < 256; i = i + 1)
						if (dfmt[d * NCLS + c][i])
							$write(" %h", i[7:0]);
					$write("\n");
					if (!is_ref(d)) begin
						total = total + ndiff[d * NCLS + c];
						nkinds = nkinds + 1;
					end
				end
			if (ncmp[d] == 0) begin
				$display("FAIL atg_fmt_model: nothing compared for %0s", dut_name(d));
				total = total + 1;
			end
		end
		if (total == 0)
			$display("PASS atg_fmt_model");
		else
			$display("FAIL atg_fmt_model: %0d differences of %0d kinds", total, nkinds);
		$finish;
	end
endmodule

`default_nettype wire

`default_nettype none

/* The render backend's colour side: one sample, one attachment, the packing
 * path, with or without the float blender. */
module atg_fmt_model_rop #(
	parameter FBLEND = 0
) (
	input wire clk,
	input wire rst_n,
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire d_valid,
	output wire d_ready,
	input wire [31:0] d_xy,
	input wire [15:0] d_smask,
	input wire [511:0] d_color,
	output wire busy,
	output wire req_valid,
	input wire req_ready,
	output wire req_write,
	output wire [26:0] req_line,
	output wire [31:0] req_be,
	output wire [255:0] req_wdata,
	output wire [7:0] req_tag,
	input wire rsp_valid,
	input wire rsp_write,
	input wire [7:0] rsp_tag,
	input wire [255:0] rsp_rdata,
	input wire rsp_error
);
	wire b_valid, b_rvalid;
	wire [511:0] b_src;
	wire [127:0] b_dst, b_pix;
	wire [3:0] b_mask;
	wire [2:0] b_rt;

	atg_rop_wb #(.LINE_BYTES(32), .LINE_SHIFT(5), .MRT_COUNT(1), .ENABLE_MSAA(0),
		.ENABLE_FBLEND(FBLEND), .ENABLE_PACK(1)) u_wb (.clk(clk), .rst_n(rst_n), .sess_abort(1'b0),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata), .d_valid(d_valid), .d_ready(d_ready),
		.d_xy(d_xy), .d_smask(d_smask), .d_color(d_color), .d_src1(512'd0), .d_rt(3'd0),
		.d_layer(12'd0), .d_nocol(1'b0), .b_valid(b_valid), .b_src(b_src), .b_dst(b_dst),
		.b_mask(b_mask), .b_rt(b_rt), .b_rvalid(b_rvalid), .b_pix(b_pix), .busy(busy),
		.req_valid(req_valid), .req_ready(req_ready), .req_write(req_write), .req_line(req_line),
		.req_be(req_be), .req_wdata(req_wdata), .req_tag(req_tag), .rsp_valid(rsp_valid),
		.rsp_write(rsp_write), .rsp_tag(rsp_tag), .rsp_rdata(rsp_rdata), .rsp_error(rsp_error));
	atg_rop_blend #(.MRT_COUNT(1), .DST_LATE(1)) u_blend (.clk(clk), .rst_n(rst_n),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata), .b_valid(b_valid), .b_src(b_src),
		.b_src1(512'd0), .b_has_src1(1'b0), .b_dst(b_dst), .b_mask(b_mask), .b_rt(b_rt),
		.b_rvalid(b_rvalid), .b_pix(b_pix));
endmodule

`default_nettype wire
