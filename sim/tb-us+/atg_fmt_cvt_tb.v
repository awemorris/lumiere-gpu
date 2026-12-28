/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_fmt_cvt_tb: atg_fmt_cvt against atg_fmt_comp (its combinational
 * form, checked against mk/fmtmodel.py by atg_fmt_tb), one conversion a cycle (seeded): every
 * VkFormat code 0-255 (atg_fmt_info, entries or not), the block kinds of
 * atg_tu_ffilt (atg_fmt_i of RGBA8 and the 11- and 10-bit EAC words),
 * each component, the stencil aspect, and texels of random bits, small
 * and large values, zeros, ones and the floats' specials.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_fmt_cvt_tb;
	`include "atg_fmt_info.vh"
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg [127:0] raw = 128'd0;
	reg [67:0] inf = 68'd0;
	reg [67:0] inf_vo = 68'd0;
	reg [1:0] k = 2'd0;
	reg sten = 1'b0;
	wire [31:0] val;
	wire [31:0] val_vo;

	atg_fmt_cvt dut (.clk(clk), .rst_n(rst_n), .i_raw(raw), .i_inf(inf), .i_k(k), .i_sten(sten), .o_val(val));
	atg_fmt_cvt #(.VERTEX_ONLY(1)) dut_vo (.clk(clk), .rst_n(rst_n), .i_raw(raw), .i_inf(inf_vo), .i_k(k), .i_sten(1'b0), .o_val(val_vo));
	wire [31:0] ref_v;
	wire [31:0] ref_vo;
	atg_fmt_comp u_ref (.raw(raw), .inf(inf), .k(k), .sten(sten), .v(ref_v));
	atg_fmt_comp u_ref_vo (.raw(raw), .inf(inf_vo), .k(k), .sten(1'b0), .v(ref_vo));

	localparam LAT = 7;
	integer seed, errs, j, n;
	reg [31:0] xq [0:LAT];
	reg [31:0] xq_vo [0:LAT];
	reg vq [0:LAT];
	reg [31:0] r0;
	reg [127:0] rr;
	reg [7:0] f;
	reg vo_ok;

	function is_vo_fmt;
		input [7:0] fmt;
		reg [22:0] ft;
		begin
			ft = atg_fmt_feat(fmt, 1'b0, 1'b0);
			is_vo_fmt = ft[21] || (fmt == 8'h06);
		end
	endfunction

	task check_golden;
		input [7:0]   g_fmt;
		input [127:0] g_raw;
		input [1:0]   g_k;
		input         g_sten;
		input [31:0]  g_exp;
		input [1:0]   g_ulp_tol;
		integer       g_diff;
		reg           g_vo;
		begin
			g_vo = !g_sten && is_vo_fmt(g_fmt);
			raw    <= g_raw;
			inf    <= atg_fmt_info(g_fmt);
			inf_vo <= g_vo ? atg_fmt_info(g_fmt) : 68'd0;
			k      <= g_k;
			sten   <= g_sten;
			repeat (LAT) @(posedge clk);
			#1;
			g_diff = (val > g_exp) ? (val - g_exp) : (g_exp - val);
			if (val === 32'bx || (g_ulp_tol == 2'd0 ? (val !== g_exp) : (g_diff > {30'd0, g_ulp_tol}))) begin
				$display("FAIL atg_fmt_cvt golden fmt=%02h k=%0d sten=%0d: got %08h exp %08h",
					g_fmt, g_k, g_sten, val, g_exp);
				errs = errs + 1;
			end
			if (g_vo && (val_vo === 32'bx || (g_ulp_tol == 2'd0 ? (val_vo !== g_exp) : (((val_vo > g_exp) ? (val_vo - g_exp) : (g_exp - val_vo)) > {30'd0, g_ulp_tol})))) begin
				$display("FAIL atg_fmt_cvt vertex_only golden fmt=%02h k=%0d: got %08h exp %08h",
					g_fmt, g_k, val_vo, g_exp);
				errs = errs + 1;
			end
		end
	endtask

	initial begin
		seed = 1;
		if ($value$plusargs("seed=%d", seed))
			seed = seed + 0;
		errs = 0;
		n = 0;
		repeat (2) @(posedge clk);
		rst_n <= 1'b1;
		@(posedge clk);
		/* Table-independent specification golden vectors (does not rely on atg_fmt_comp). */
		check_golden(8'h02, 128'h0000F800, 2'd0, 1'b0, 32'h3F800000, 2'd0); /* R5G6B5 R=1.0 */
		check_golden(8'h02, 128'h000007E0, 2'd1, 1'b0, 32'h3F800000, 2'd0); /* R5G6B5 G=1.0 */
		check_golden(8'h02, 128'h0000001F, 2'd2, 1'b0, 32'h3F800000, 2'd0); /* R5G6B5 B=1.0 */
		check_golden(8'h02, 128'h00000000, 2'd3, 1'b0, 32'h3F800000, 2'd0); /* R5G6B5 A=1.0 */
		check_golden(8'h01, 128'h000000F0, 2'd0, 1'b0, 32'h3F800000, 2'd0); /* B4G4R4A4 R=1.0 */
		check_golden(8'h01, 128'h0000F000, 2'd2, 1'b0, 32'h3F800000, 2'd0); /* B4G4R4A4 B=1.0 */
		check_golden(8'h03, 128'h00008000, 2'd3, 1'b0, 32'h3F800000, 2'd0); /* A1R5G5B5 A=1.0 */
		check_golden(8'h10, 128'h00000080, 2'd0, 1'b0, 32'h3F008081, 2'd0); /* R8_UNORM 128/255 */
		check_golden(8'h11, 128'h00000080, 2'd0, 1'b0, 32'hBF800000, 2'd0); /* R8_SNORM -128 -> -1.0 */
		check_golden(8'h11, 128'h0000007F, 2'd0, 1'b0, 32'h3F800000, 2'd0); /* R8_SNORM +127 -> +1.0 */
		check_golden(8'h12, 128'h000000AB, 2'd0, 1'b0, 32'h000000AB, 2'd0); /* R8_UINT */
		check_golden(8'h12, 128'h000000AB, 2'd3, 1'b0, 32'h00000001, 2'd0); /* R8_UINT A=1 */
		check_golden(8'h13, 128'h00000080, 2'd0, 1'b0, 32'hFFFFFF80, 2'd0); /* R8_SINT -128 */
		check_golden(8'h20, 128'hFF804000, 2'd3, 1'b0, 32'h3F800000, 2'd0); /* RGBA8_UNORM A=1.0 */
		check_golden(8'h24, 128'h80808080, 2'd0, 1'b0, 32'h3E5D0A89, 2'd1); /* RGBA8_SRGB R=sRGB(128/255) */
		check_golden(8'h24, 128'h80808080, 2'd3, 1'b0, 32'h3F008081, 2'd0); /* RGBA8_SRGB A=linear */
		check_golden(8'h28, 128'hFF0000FF, 2'd0, 1'b0, 32'h00000000, 2'd0); /* BGRA8_UNORM R=0 */
		check_golden(8'h28, 128'hFF0000FF, 2'd2, 1'b0, 32'h3F800000, 2'd0); /* BGRA8_UNORM B=1.0 */
		check_golden(8'h44, 128'h7C000400BC003C00, 2'd0, 1'b0, 32'h3F800000, 2'd0); /* RGBA16F +1.0 */
		check_golden(8'h44, 128'h7C000400BC003C00, 2'd1, 1'b0, 32'hBF800000, 2'd0); /* RGBA16F -1.0 */
		check_golden(8'h44, 128'h7C000400BC003C00, 2'd2, 1'b0, 32'h38800000, 2'd0); /* RGBA16F 2^-14 */
		check_golden(8'h44, 128'h7C000400BC003C00, 2'd3, 1'b0, 32'h7F800000, 2'd0); /* RGBA16F +Inf */
		check_golden(8'h04, 128'hC00003FF, 2'd0, 1'b0, 32'h3F800000, 2'd0); /* A2B10G10R10 R=1.0 */
		check_golden(8'h04, 128'hC00003FF, 2'd3, 1'b0, 32'h3F800000, 2'd0); /* A2B10G10R10 A=1.0 */
		check_golden(8'h06, 128'h000003C0, 2'd0, 1'b0, 32'h3F800000, 2'd0); /* B10G11R11F R=1.0 */
		check_golden(8'h06, 128'h001E0000, 2'd1, 1'b0, 32'h3F800000, 2'd0); /* B10G11R11F G=1.0 */
		check_golden(8'h06, 128'h78000000, 2'd2, 1'b0, 32'h3F800000, 2'd0); /* B10G11R11F B=1.0 */
		check_golden(8'h06, 128'h00000000, 2'd3, 1'b0, 32'h3F800000, 2'd0); /* B10G11R11F A=1.0 */
		check_golden(8'h06, 128'h00400001, 2'd0, 1'b0, 32'h35800000, 2'd0); /* B10G11R11F R=subnorm 2^-20 */
		check_golden(8'h06, 128'h00400001, 2'd2, 1'b0, 32'h36000000, 2'd0); /* B10G11R11F B=subnorm 2^-19 */
		check_golden(8'h06, 128'hF80007C0, 2'd0, 1'b0, 32'h7F800000, 2'd0); /* B10G11R11F R=+Inf */
		check_golden(8'h06, 128'hF80007C0, 2'd2, 1'b0, 32'h7F800000, 2'd0); /* B10G11R11F B=+Inf */
		check_golden(8'h06, 128'hFC0007C1, 2'd0, 1'b0, 32'h7FC00000, 2'd0); /* B10G11R11F R=NaN */
		check_golden(8'h06, 128'hFC0007C1, 2'd2, 1'b0, 32'h7FC00000, 2'd0); /* B10G11R11F B=NaN */
		check_golden(8'h07, 128'h80000100, 2'd0, 1'b0, 32'h3F800000, 2'd0); /* E5B9G9R9 R=1.0 */
		check_golden(8'h70, 128'h0000FFFF, 2'd0, 1'b0, 32'h3F800000, 2'd0); /* D16_UNORM 1.0 */
		check_golden(8'h72, 128'h3F000000, 2'd0, 1'b0, 32'h3F000000, 2'd0); /* D32_SFLOAT 0.5 */
		check_golden(8'h74, 128'hABFFFFFF, 2'd0, 1'b0, 32'h3F800000, 2'd0); /* D24S8 depth=1.0 */
		check_golden(8'h74, 128'hABFFFFFF, 2'd0, 1'b1, 32'h000000AB, 2'd0); /* D24S8 stencil=0xAB */
		for (j = 0; j <= LAT; j = j + 1)
			vq[j] = 1'b0;
		for (j = 0; j < 400000; j = j + 1) begin
			r0 = $random(seed);
			rr = {$random(seed), $random(seed), $random(seed), $random(seed)};
			case (r0[3:0])
			4'd0: rr = 128'd0;
			4'd1: rr = ~128'd0;
			4'd2: rr = rr & {4{32'h000000FF}};
			4'd3: rr = rr | {4{32'h7C007C00}};	/* fp16 infinities and NaNs */
			4'd4: rr = rr & {4{32'h83FF83FF}};	/* fp16 denormals */
			4'd5: rr = rr & {4{32'h0000001F}};
			4'd6: rr = rr | {4{32'h80008000}};
			default: ;
			endcase
			f = $random(seed);
			vo_ok = 1'b0;
			case (r0[6:4])
			3'd0: inf = atg_fmt_i(5'd4, 3'd2, ATG_FMT_UNORM, 3'b000, atg_fmt_c(7'd0, 6'd11),
				atg_fmt_c(7'd16, 6'd11), atg_fmt_c(7'd0, 6'd0), atg_fmt_c(7'd0, 6'd0));
			3'd1: inf = atg_fmt_i(5'd4, 3'd2, ATG_FMT_UNORM, 3'b000, atg_fmt_c(7'd0, 6'd10),
				atg_fmt_c(7'd16, 6'd10), atg_fmt_c(7'd0, 6'd0), atg_fmt_c(7'd0, 6'd0));
			default: begin
				inf = atg_fmt_info(f);
				vo_ok = is_vo_fmt(f);
			end
			endcase
			inf_vo = vo_ok ? inf : 68'd0;
			raw <= rr;
			k <= r0[9:8];
			sten <= r0[12:10] == 3'd0;
			@(posedge clk);
			/* the expected value of the inputs just taken (o_val 6 edges later) */
			for (n = LAT; n > 0; n = n - 1) begin
				xq[n] = xq[n - 1];
				xq_vo[n] = xq_vo[n - 1];
				vq[n] = vq[n - 1];
			end
			xq[0] = ref_v;
			xq_vo[0] = ref_vo;
			vq[0] = 1'b1;
			#1;
			if (vq[LAT - 1] && val !== xq[LAT - 1]) begin
				if (errs < 10)
					$display("FAIL atg_fmt_cvt: %h, model %h", val, xq[LAT - 1]);
				errs = errs + 1;
			end
			if (vq[LAT - 1] && val_vo !== xq_vo[LAT - 1]) begin
				if (errs < 10)
					$display("FAIL atg_fmt_cvt (VERTEX_ONLY=1): %h, model %h", val_vo, xq_vo[LAT - 1]);
				errs = errs + 1;
			end
		end
		if (errs == 0)
			$display("PASS atg_fmt_cvt");
		else
			$display("FAIL atg_fmt_cvt: %0d errors", errs);
		$finish;
	end
endmodule

`default_nettype wire
