/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_lod_slot_tb: verifies that GHCI_TEX_LOD fields (min_lod, max_lod,
 * mirror-clamp-to-edge, border_color_idx, ycbcr_en, ycbcr_idx) are read from
 * tx_samp_slot rather than tx_slot when texture and sampler slots differ,
 * across both FS and VS slot banks.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_lod_slot_tb;
	`include "atg1_regs.vh"

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg         st_we = 1'b0;
	reg  [9:0]  st_idx = 10'd0;
	reg  [31:0] st_wdata = 32'd0;
	wire        desc_busy, addr_busy;
	reg         tx_valid = 1'b0;
	wire        tx_ready;
	reg  [7:0]  tx_op = 8'd0;
	reg  [5:0]  tx_slot = 6'd0;
	reg  [5:0]  tx_samp_slot = 6'd0;
	reg         tx_vs = 1'b0;
	reg  [3:0]  tx_mask = 4'h1;
	reg  [639:0] tx_coord = 640'd0;
	reg  [11:0] tx_off = 12'd0;
	reg  [15:0] tx_tag = 16'd0;
	reg         tx_last = 1'b1;

	wire        ta_valid, ta_last;
	wire [511:0] ta_addr;
	wire [31:0] ta_base_hi;
	wire [15:0] ta_addr_cy, ta_tbuf_hi, ta_bord, ta_tag;
	wire [127:0] ta_wts, ta_value;
	wire [3:0]  ta_mask;
	wire [49:0] ta_ctl;
	wire [3:0]  ta_bcol_idx;
	wire [1:0]  ta_red_mode;
	wire        ta_ycbcr_en;
	wire [3:0]  ta_ycbcr_idx;

	atg_tu_addr #(
		.ENABLE_BILINEAR(0),
		.ENABLE_MIPMAP(1),
		.ENABLE_TRILINEAR(0),
		.ENABLE_3D_CUBE(0),
		.ENABLE_BC(0),
		.ENABLE_ETC2(0),
		.ENABLE_ANISO(0),
		.ENABLE_SEAMLESS_CUBE(0),
		.ENABLE_ARRAY(0),
		.ENABLE_MSAA(0),
		.ENABLE_FFILT(0),
		.ONE_TAP(0),
		.ENABLE_TEXEL_BUFFER(0),
		.ENABLE_ASTC(0),
		.ENABLE_ASTC_HDR(0),
		.ENABLE_SAMPLER_MINMAX(0),
		.ENABLE_SAMPLER_YCBCR(1)
	) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.desc_busy(desc_busy), .addr_busy(addr_busy),
		.tx_valid(tx_valid), .tx_ready(tx_ready), .tx_op(tx_op),
		.tx_slot(tx_slot), .tx_samp_slot(tx_samp_slot), .tx_vs(tx_vs),
		.tx_mask(tx_mask), .tx_coord(tx_coord), .tx_off(tx_off),
		.tx_tag(tx_tag), .tx_last(tx_last),
		.ta_valid(ta_valid), .ta_ready(1'b1), .ta_addr(ta_addr),
		.ta_base_hi(ta_base_hi), .ta_addr_cy(ta_addr_cy),
		.ta_tbuf_hi(ta_tbuf_hi), .ta_bord(ta_bord),
		.ta_wts(ta_wts), .ta_tag(ta_tag), .ta_mask(ta_mask),
		.ta_ctl(ta_ctl), .ta_bcol_idx(ta_bcol_idx),
		.ta_red_mode(ta_red_mode), .ta_ycbcr_en(ta_ycbcr_en),
		.ta_ycbcr_idx(ta_ycbcr_idx), .ta_value(ta_value), .ta_last(ta_last)
	);

	integer errs = 0;

	task wr_st(input [9:0] idx, input [31:0] data);
		begin
			@(negedge clk);
			st_we    = 1'b1;
			st_idx   = idx;
			st_wdata = data;
			@(posedge clk);
			@(negedge clk);
			st_we    = 1'b0;
		end
	endtask

	task wait_desc;
		integer to;
		begin
			to = 0;
			@(posedge clk);
			while (desc_busy && to < 500) begin
				@(posedge clk);
				to = to + 1;
			end
			if (desc_busy) begin
				$display("FAIL atg_tu_lod_slot: timeout waiting for !desc_busy");
				$fatal(1);
			end
		end
	endtask

	function [9:0] slot_base(input vs, input [3:0] sl);
		begin
			slot_base = vs ? (GHCI_S_TU_VS + {2'd0, sl, 4'd0}) :
			                 ({1'b0, GHCI_S_TU} + {2'd0, sl, 4'd0});
		end
	endfunction

	task write_tex2d(input vs, input [3:0] sl, input [31:0] base_addr);
		reg [9:0] sb;
		begin
			sb = slot_base(vs, sl);
			/* 64x64 RGBA8 UNORM (fmt 0x20), 4 mip levels, linear */
			wr_st(sb + 10'd0, base_addr);
			wr_st(sb + 10'd1, {16'd64, 16'd64});
			wr_st(sb + 10'd2, {16'd1, 4'd0, 3'd0, 1'b0, 4'd0, 4'd4});
			wr_st(sb + 10'd3, 32'd0);
			wr_st(sb + 10'd6, 32'h0000_0020);
			wr_st(sb + 10'd7, 32'd0);
			wr_st(sb + {6'd0, GHCI_TEX_BASE_HI}, 32'd0);
			wait_desc;
		end
	endtask

	task write_samp(
		input vs, input [3:0] sl,
		input [1:0] wrap_u, input [2:0] mce,
		input [7:0] min_l, input [7:0] max_l,
		input [3:0] bcol, input ycc_en, input [3:0] ycc_idx
	);
		reg [9:0] sb;
		reg [31:0] w_samp, w_lod;
		begin
			sb = slot_base(vs, sl);
			w_samp = {13'd0, 2'd0, 1'b0, 3'd0, 3'd0, 1'b0, 1'b0, 1'b0, 1'b0, 2'd2, 2'd2, wrap_u};
			w_lod  = {ycc_idx, bcol, ~max_l, 4'hF, min_l, ycc_en, mce};
			wr_st(sb + 10'd4, w_samp);
			wr_st(sb + 10'd5, w_lod);
			wait_desc;
		end
	endtask

	function [639:0] mk_coord(input [31:0] u, input [31:0] v, input [31:0] lod);
		reg [159:0] l0;
		begin
			l0 = {32'd0, 32'd0, lod, v, u};
			mk_coord = {4{l0}};
		end
	endfunction

	task check_sample(
		input [8*20-1:0] label,
		input vs, input [3:0] tsl, input [3:0] ssl,
		input [31:0] u, input [31:0] v, input [31:0] lod,
		input [31:0] exp_addr, input [3:0] exp_bcol,
		input exp_ycc_en, input [3:0] exp_ycc_idx
	);
		integer to;
		reg got;
		reg [31:0] cap_addr;
		reg [3:0]  cap_bcol, cap_yidx;
		reg        cap_yen;
		begin
			@(negedge clk);
			tx_valid     = 1'b1;
			tx_op        = 8'h00;
			tx_vs        = vs;
			tx_slot      = {2'd0, tsl};
			tx_samp_slot = {2'd0, ssl};
			tx_mask      = 4'h1;
			tx_coord     = mk_coord(u, v, lod);
			tx_off       = 12'd0;
			tx_tag       = {8'h50, tsl, ssl};
			tx_last      = 1'b1;
			to = 0;
			@(posedge clk);
			while (!tx_ready && to < 200) begin
				@(posedge clk);
				to = to + 1;
			end
			if (!tx_ready) begin
				$display("FAIL atg_tu_lod_slot(%0s): timeout waiting for tx_ready", label);
				$fatal(1);
			end
			@(negedge clk);
			tx_valid = 1'b0;

			got = 1'b0;
			to = 0;
			while (!got && to < 200) begin
				@(posedge clk);
				if (ta_valid) begin
					got      = 1'b1;
					cap_addr = ta_addr[31:0];
					cap_bcol = ta_bcol_idx;
					cap_yen  = ta_ycbcr_en;
					cap_yidx = ta_ycbcr_idx;
				end
				to = to + 1;
			end
			if (!got) begin
				$display("FAIL atg_tu_lod_slot(%0s): timeout waiting for ta_valid", label);
				$fatal(1);
			end
			if (cap_addr !== exp_addr || cap_bcol !== exp_bcol ||
			    cap_yen !== exp_ycc_en || cap_yidx !== exp_ycc_idx) begin
				$display("FAIL atg_tu_lod_slot(%0s): vs=%0d tex=%0d samp=%0d got addr=%h bcol=%0d ycc=%0d/%0d exp addr=%h bcol=%0d ycc=%0d/%0d",
					label, vs, tsl, ssl, cap_addr, cap_bcol, cap_yen, cap_yidx,
					exp_addr, exp_bcol, exp_ycc_en, exp_ycc_idx);
				errs = errs + 1;
			end
			repeat (4) @(posedge clk);
		end
	endtask

	initial begin
		#35 rst_n = 1'b1;
		repeat (3) @(posedge clk);

		/* FS bank: texture at slot 0, distinct sampler LOD words at slots 0, 5, 7 */
		write_tex2d(1'b0, 4'd0, 32'h0040_0000);
		write_samp(1'b0, 4'd0, 2'd2, 3'b000, 8'h00, 8'hFF, 4'd0, 1'b0, 4'd0);
		write_samp(1'b0, 4'd5, 2'd0, 3'b001, 8'h20, 8'hFF, 4'd9, 1'b1, 4'd6);
		write_samp(1'b0, 4'd7, 2'd2, 3'b000, 8'h00, 8'h10, 4'd3, 1'b0, 4'd0);

		/* Matched slot baseline: tex=0 samp=0, lod=0, u=-0.25 -> mip0, clamp x=0 */
		check_sample("fs_same_0_0", 1'b0, 4'd0, 4'd0,
			32'hBE80_0000, 32'h0000_0000, 32'h0000_0000,
			32'h0040_0000, 4'd0, 1'b0, 4'd0);

		/* Mismatched FS: tex=0 samp=5 -> min_lod=2.0 (mip2=0x5000, 16x16), MCE u=-0.25 -> i=-4 -> x=3 (+0x0c) */
		check_sample("fs_diff_0_5", 1'b0, 4'd0, 4'd5,
			32'hBE80_0000, 32'h0000_0000, 32'h0000_0000,
			32'h0040_500C, 4'd9, 1'b1, 4'd6);

		/* Mismatched FS: tex=0 samp=7 -> max_lod=1.0 clamps lod=3.0 -> mip1 (0x4000), clamp u=-0.25 -> x=0 */
		check_sample("fs_diff_0_7", 1'b0, 4'd0, 4'd7,
			32'hBE80_0000, 32'h0000_0000, 32'h4040_0000,
			32'h0040_4000, 4'd3, 1'b0, 4'd0);

		/* VS bank: texture at VS slot 2, distinct sampler LOD words at VS slots 2 and 11 */
		write_tex2d(1'b1, 4'd2, 32'h0060_0000);
		write_samp(1'b1, 4'd2,  2'd2, 3'b000, 8'h00, 8'hFF, 4'd1, 1'b0, 4'd0);
		write_samp(1'b1, 4'd11, 2'd0, 3'b001, 8'h10, 8'hFF, 4'd12, 1'b1, 4'd5);

		/* Mismatched VS: tex=2 samp=11 -> min_lod=1.0 (mip1=0x4000, 32x32), MCE u=-0.25 -> i=-8 -> x=7 (+0x1c) */
		check_sample("vs_diff_2_11", 1'b1, 4'd2, 4'd11,
			32'hBE80_0000, 32'h0000_0000, 32'h0000_0000,
			32'h0060_401C, 4'd12, 1'b1, 4'd5);

		if (errs != 0) begin
			$display("FAIL atg_tu_lod_slot: errs=%0d", errs);
			$fatal(1);
		end
		$display("PASS atg_tu_lod_slot");
		$finish;
	end
endmodule

`default_nettype wire
