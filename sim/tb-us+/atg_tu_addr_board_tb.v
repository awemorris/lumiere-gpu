/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_addr_board_tb: fast verification of atg_tu_addr in both the full
 * default configuration (sampled across all 23 groups of sim/vec/tu_addr.txt)
 * and the XCKU5P board configuration (ENABLE_BILINEAR=0, ENABLE_MIPMAP=0,
 * ENABLE_TRILINEAR=0, ONE_TAP=1, ENABLE_TEXEL_BUFFER=1).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_addr_board_tb;
	`include "atg_vk_to_ghci.vh"
	localparam integer QUADS_PER_GROUP = 16;

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	/* Full-feature instance (default parameters) */
	reg st_we = 1'b0;
	reg [9:0] st_idx = 10'd0;
	reg [31:0] st_wdata = 32'd0;
	reg tx_valid = 1'b0;
	reg [7:0] tx_op = 8'd0;
	reg [5:0] tx_slot = 6'd0, tx_samp_slot = 6'd0;
	reg [3:0] tx_mask = 4'd0;
	reg tx_vs = 1'b0;
	reg [639:0] tx_coord = 640'd0;
	reg [11:0] tx_off = 12'd0;
	reg [15:0] tx_tag = 16'd0;
	reg tx_last = 1'b0;
	reg ta_ready = 1'b0;
	wire tx_ready, ta_valid, ta_last, desc_busy;
	wire [511:0] ta_addr;
	wire [15:0] ta_bord;
	wire [127:0] ta_wts;
	wire [15:0] ta_tag;
	wire [3:0] ta_mask;
	wire [49:0] ta_ctl;
	wire [127:0] ta_value;

	atg_tu_addr dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.desc_busy(desc_busy), .addr_busy(),
		.tx_valid(tx_valid), .tx_ready(tx_ready), .tx_op(tx_op),
		.tx_slot(tx_slot), .tx_samp_slot(tx_samp_slot), .tx_vs(tx_vs),
		.tx_mask(tx_mask), .tx_coord(tx_coord), .tx_off(tx_off),
		.tx_tag(tx_tag), .tx_last(tx_last),
		.ta_valid(ta_valid), .ta_ready(ta_ready), .ta_addr(ta_addr),
		.ta_base_hi(), .ta_addr_cy(), .ta_tbuf_hi(),
		.ta_bord(ta_bord), .ta_wts(ta_wts), .ta_tag(ta_tag),
		.ta_mask(ta_mask), .ta_ctl(ta_ctl), .ta_bcol_idx(),
		.ta_red_mode(), .ta_ycbcr_en(), .ta_ycbcr_idx(),
		.ta_value(ta_value), .ta_last(ta_last)
	);

	/* Board-configuration instance (NO_LOD=1, ONE_TAP=1, ENABLE_TEXEL_BUFFER=1) */
	reg ku_st_we = 1'b0;
	reg [9:0] ku_st_idx = 10'd0;
	reg [31:0] ku_st_wdata = 32'd0;
	reg ku_tx_valid = 1'b0;
	reg [7:0] ku_tx_op = 8'd0;
	reg [5:0] ku_tx_slot = 6'd0, ku_tx_samp_slot = 6'd0;
	reg [3:0] ku_tx_mask = 4'd0;
	reg ku_tx_vs = 1'b0;
	reg [639:0] ku_tx_coord = 640'd0;
	reg [11:0] ku_tx_off = 12'd0;
	reg [15:0] ku_tx_tag = 16'd0;
	reg ku_tx_last = 1'b0;
	reg ku_ta_ready = 1'b0;
	wire ku_tx_ready, ku_ta_valid, ku_ta_last, ku_desc_busy;
	wire [511:0] ku_ta_addr;
	wire [31:0] ku_ta_base_hi;
	wire [15:0] ku_ta_addr_cy, ku_ta_tbuf_hi, ku_ta_bord, ku_ta_tag;
	wire [127:0] ku_ta_wts, ku_ta_value;
	wire [3:0] ku_ta_mask;
	wire [49:0] ku_ta_ctl;

	atg_tu_addr #(
		.ENABLE_BILINEAR(0), .ENABLE_MIPMAP(0), .ENABLE_TRILINEAR(0),
		.ENABLE_3D_CUBE(0), .ENABLE_BC(0), .ENABLE_ETC2(0),
		.ENABLE_ANISO(0), .ENABLE_SEAMLESS_CUBE(0), .ENABLE_ARRAY(0),
		.ENABLE_MSAA(0), .ENABLE_FFILT(0), .ONE_TAP(1),
		.ENABLE_TEXEL_BUFFER(1), .ENABLE_ASTC(0), .ENABLE_ASTC_HDR(0),
		.ENABLE_SAMPLER_MINMAX(0), .ENABLE_SAMPLER_YCBCR(0)
	) dut_ku (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0),
		.st_we(ku_st_we), .st_idx(ku_st_idx), .st_wdata(ku_st_wdata),
		.desc_busy(ku_desc_busy), .addr_busy(),
		.tx_valid(ku_tx_valid), .tx_ready(ku_tx_ready), .tx_op(ku_tx_op),
		.tx_slot(ku_tx_slot), .tx_samp_slot(ku_tx_samp_slot), .tx_vs(ku_tx_vs),
		.tx_mask(ku_tx_mask), .tx_coord(ku_tx_coord), .tx_off(ku_tx_off),
		.tx_tag(ku_tx_tag), .tx_last(ku_tx_last),
		.ta_valid(ku_ta_valid), .ta_ready(ku_ta_ready), .ta_addr(ku_ta_addr),
		.ta_base_hi(ku_ta_base_hi), .ta_addr_cy(ku_ta_addr_cy), .ta_tbuf_hi(ku_ta_tbuf_hi),
		.ta_bord(ku_ta_bord), .ta_wts(ku_ta_wts), .ta_tag(ku_ta_tag),
		.ta_mask(ku_ta_mask), .ta_ctl(ku_ta_ctl), .ta_bcol_idx(),
		.ta_red_mode(), .ta_ycbcr_en(), .ta_ycbcr_idx(),
		.ta_value(ku_ta_value), .ta_last(ku_ta_last)
	);

	integer fd, code, seed, errs, gerrs, nq, gq, ng, tmo, np, ip;
	reg [8*12-1:0] kind, gname;
	reg [9:0] sidx;
	reg [31:0] sval, sval_g;
	reg [7:0] op;
	reg [4:0] slot;
	reg [3:0] mask;
	reg [15:0] tag;
	reg last;
	reg [639:0] crd;
	reg [11:0] off;
	reg [511:0] x_addr;
	reg [15:0] x_bord;
	reg [127:0] x_wts;
	reg [49:0] x_ctl;
	reg [127:0] x_value;

	/* Shadow state for skipped quads so every group sees exact descriptors */
	reg [31:0] sh_val [0:31][0:8];
	reg        sh_dirty [0:31][0:8];

	function [4:0] idx_to_slot;
		input [9:0] idx;
		begin
			if (idx >= 10'h200 && idx < 10'h300)
				idx_to_slot = {1'b1, idx[7:4]};
			else
				idx_to_slot = {1'b0, (idx - 10'h090) >> 4};
		end
	endfunction

	function [9:0] slot_word_to_idx;
		input [4:0] s;
		input [3:0] w;
		begin
			if (s[4])
				slot_word_to_idx = 10'h200 + {2'd0, s[3:0], w};
			else
				slot_word_to_idx = 10'h090 + {2'd0, s[3:0], w};
		end
	endfunction

	task wr_st_full;
		input [9:0] idx;
		input [31:0] data;
		begin
			st_we <= 1'b1;
			st_idx <= idx;
			st_wdata <= data;
			@(posedge clk);
			st_we <= 1'b0;
		end
	endtask

	task flush_slot_shadow;
		input [4:0] s;
		integer wi;
		begin
			for (wi = 0; wi < 9; wi = wi + 1) begin
				if (sh_dirty[s][wi]) begin
					wr_st_full(slot_word_to_idx(s, wi[3:0]), sh_val[s][wi]);
					sh_dirty[s][wi] = 1'b0;
				end
			end
		end
	endtask

	task check_out;
		integer l, t;
		begin
			#1;
			tmo = 0;
			while (!ta_valid && tmo < 2000) begin
				@(posedge clk);
				tmo = tmo + 1;
			end
			while (($random(seed) & 3) == 0)
				@(posedge clk);
			if (!ta_valid) begin
				$display("FAIL atg_tu_addr_board: quad %0d: no ta_valid", nq);
				gerrs = gerrs + 1;
			end else begin
				for (l = 0; l < 4; l = l + 1)
					for (t = 0; t < 4; t = t + 1)
						if ((ta_addr[(l*4+t)*32 +: 32] !== x_addr[(l*4+t)*32 +: 32] ||
						     ta_bord[l*4+t] !== x_bord[l*4+t]) &&
						    (t == 0 || x_ctl[0] || (t == 1 && x_ctl[26:25] != 2'd0) ||
						     x_ctl[26:25] == 2'd2) && mask[l] && !x_ctl[2]) begin
							if (gerrs < 10)
								$display("FAIL atg_tu_addr_board: quad %0d lane %0d slot %0d: %h %b, model %h %b",
									nq, l, t, ta_addr[(l*4+t)*32 +: 32], ta_bord[l*4+t],
									x_addr[(l*4+t)*32 +: 32], x_bord[l*4+t]);
							gerrs = gerrs + 1;
						end
				for (l = 0; l < 4; l = l + 1)
					if (mask[l] && (ta_wts[l*32 +: 32] !== x_wts[l*32 +: 32] ||
					    ta_value[l*32 +: 32] !== x_value[l*32 +: 32])) begin
						if (gerrs < 10)
							$display("FAIL atg_tu_addr_board: quad %0d lane %0d: wts %h value %h, model %h %h",
								nq, l, ta_wts[l*32 +: 32], ta_value[l*32 +: 32],
								x_wts[l*32 +: 32], x_value[l*32 +: 32]);
						gerrs = gerrs + 1;
					end
				/* A compare (ctl[9]) that is no gather (ctl[13]) takes no
				 * component swizzle (ctl[47:36]): R, G, B, A. */
				if (ta_ctl !== {x_ctl[49:48], (x_ctl[9] && !x_ctl[13]) ? 12'hD63 : x_ctl[47:36], x_ctl[35],
				                vk_to_ghci(x_ctl[34:27]), x_ctl[26:0]} ||
				    ta_tag !== tag || ta_mask !== mask || ta_last !== last) begin
					if (gerrs < 10)
						$display("FAIL atg_tu_addr_board: quad %0d: ctl %h tag %h mask %h last %b, model %h %h %h %b",
							nq, ta_ctl, ta_tag, ta_mask, ta_last, x_ctl, tag, mask, last);
					gerrs = gerrs + 1;
				end
			end
			ta_ready <= 1'b1;
			@(posedge clk);
			ta_ready <= 1'b0;
		end
	endtask

	task ku_wr_st;
		input [9:0] idx;
		input [31:0] data;
		begin
			ku_st_we <= 1'b1;
			ku_st_idx <= idx;
			ku_st_wdata <= data;
			@(posedge clk);
			ku_st_we <= 1'b0;
		end
	endtask

	task ku_run_quad;
		input [7:0] q_op;
		input [3:0] q_slot;
		input [3:0] q_mask;
		input [11:0] q_off;
		input [639:0] q_crd;
		input [15:0] q_tag;
		integer kt;
		begin
			while (ku_desc_busy)
				@(posedge clk);
			ku_tx_valid <= 1'b1;
			ku_tx_op <= q_op;
			ku_tx_slot <= {2'd0, q_slot};
			ku_tx_samp_slot <= {2'd0, q_slot};
			ku_tx_vs <= 1'b0;
			ku_tx_mask <= q_mask;
			ku_tx_coord <= q_crd;
			ku_tx_off <= q_off;
			ku_tx_tag <= q_tag;
			ku_tx_last <= 1'b1;
			@(posedge clk);
			while (!ku_tx_ready)
				@(posedge clk);
			ku_tx_valid <= 1'b0;
			ku_tx_coord <= 640'd0;
			#1;
			kt = 0;
			while (!ku_ta_valid && kt < 2000) begin
				@(posedge clk);
				kt = kt + 1;
			end
			if (!ku_ta_valid) begin
				$display("FAIL atg_tu_addr_board.board: tag=%0d no ta_valid", q_tag);
				gerrs = gerrs + 1;
			end
			if (ku_ta_ctl[0] !== 1'b0 || ku_ta_ctl[13] !== 1'b0 || ku_ta_wts !== 128'd0 ||
			    ku_ta_ctl[4] !== 1'b0 || ku_ta_tag !== q_tag || ku_ta_mask !== q_mask) begin
				$display("FAIL atg_tu_addr_board.board: tag=%0d ctl=%h wts=%h tag=%h mask=%h",
					q_tag, ku_ta_ctl, ku_ta_wts, ku_ta_tag, ku_ta_mask);
				gerrs = gerrs + 1;
			end
		end
	endtask

	task ku_ack;
		begin
			ku_ta_ready <= 1'b1;
			@(posedge clk);
			ku_ta_ready <= 1'b0;
		end
	endtask

	task ku_check_val;
		input [127:0] exp_val;
		input [15:0] q_tag;
		begin
			if (ku_ta_value !== exp_val) begin
				$display("FAIL atg_tu_addr_board.board: tag=%0d val=%h exp=%h", q_tag, ku_ta_value, exp_val);
				gerrs = gerrs + 1;
			end
		end
	endtask

	task run_board_suite;
		reg [639:0] qcrd;
		begin
			gerrs = 0;
			/* Slot 0: 64x32 RGBA8 linear, nlev=1, base=0x0010_0000, base_hi=5 */
			ku_wr_st(10'h090, 32'h0010_0000);
			ku_wr_st(10'h091, {16'd32, 16'd64});
			ku_wr_st(10'h092, {16'd1, 4'd0, 3'd0, 1'b0, 4'd0, 4'd1});
			ku_wr_st(10'h093, 32'd0);
			ku_wr_st(10'h094, 32'h0000_00C0);	/* mag/min linear requested -> ignored */
			ku_wr_st(10'h095, 32'h0000_0000);	/* minlod=0, maxlod_inv=0 (maxlod=0xFFF) */
			ku_wr_st(10'h096, 32'h0000_0020);	/* GHCI RGBA8 */
			ku_wr_st(10'h097, 32'd0);
			ku_wr_st(10'h098, 32'h0000_0005);

			/* 1. texl on 64x32 RGBA8 at (0.5, 0.5) -> texel (32, 16), addr = 0x100000 + (16*64+32)*4 = 0x101080 */
			qcrd = {4{32'd0, 32'd0, 32'h3F800000, 32'h3F000000, 32'h3F000000}};
			ku_run_quad(8'h00, 4'd0, 4'hF, 12'd0, qcrd, 16'd100);
			if (ku_ta_addr[31:0] !== 32'h0010_1080 || ku_ta_base_hi !== 32'h0000_0005 || ku_ta_bord !== 16'd0) begin
				$display("FAIL atg_tu_addr_board.board: texl addr=%h bhi=%h bord=%h", ku_ta_addr[31:0], ku_ta_base_hi, ku_ta_bord);
				gerrs = gerrs + 1;
			end
			ku_ack;

			/* 2. texb (normal sample) with non-zero cw2 -> level 0 addr, nearest */
			ku_run_quad(8'h01, 4'd0, 4'hF, 12'd0, qcrd, 16'd101);
			if (ku_ta_addr[31:0] !== 32'h0010_1080 || ku_ta_bord !== 16'd0) begin
				$display("FAIL atg_tu_addr_board.board: texb addr=%h bord=%h", ku_ta_addr[31:0], ku_ta_bord);
				gerrs = gerrs + 1;
			end
			ku_ack;

			/* 3. texqlod: nlev=1 (maxl=0), sbias=0, minlod=0, maxlod=0xFFF -> {0x1000, 0x0000} */
			ku_run_quad(8'h41, 4'd0, 4'hF, 12'd0, qcrd, 16'd102);
			ku_check_val({4{32'h1000_0000}}, 16'd102);
			ku_ack;

			/* Update slot 0 to nlev=4 (maxl=3) to test all texqlod clamp paths */
			ku_wr_st(10'h092, {16'd1, 4'd0, 3'd0, 1'b0, 4'd0, 4'd4});
			/* 4. texqlod: sbias=+0x380 (+3.5), min=0, max=0xFFF -> lamp=0x1380, dq=0x0300 */
			ku_wr_st(10'h094, {13'h0380, 19'd0});
			ku_run_quad(8'h41, 4'd0, 4'hF, 12'd0, qcrd, 16'd103);
			ku_check_val({4{32'h1380_0300}}, 16'd103);
			ku_ack;

			/* 5. texqlod: sbias=-0xE80 (13'h1180) -> lamp=0x0180, dq=0x0180 */
			ku_wr_st(10'h094, {13'h1180, 19'd0});
			ku_run_quad(8'h41, 4'd0, 4'hF, 12'd0, qcrd, 16'd104);
			ku_check_val({4{32'h0180_0180}}, 16'd104);
			ku_ack;

			/* 6. texqlod: sbias=-0xF00 (13'h1100) -> lamp=0x0100 < minlod(0x0200) -> dq=0x0200 */
			ku_wr_st(10'h094, {13'h1100, 19'd0});
			ku_wr_st(10'h095, {8'd0, 12'h000, 8'h20, 4'd0});
			ku_run_quad(8'h41, 4'd0, 4'hF, 12'd0, qcrd, 16'd105);
			ku_check_val({4{32'h0100_0200}}, 16'd105);
			ku_ack;

			/* 7. texqlod: sbias=-0xD00 (13'h1300) -> lamp=0x0300 > maxlod(0x0240) -> dq=0x0240 */
			ku_wr_st(10'h094, {13'h1300, 19'd0});
			ku_wr_st(10'h095, {8'd0, ~12'h240, 8'h10, 4'd0});
			ku_run_quad(8'h41, 4'd0, 4'hF, 12'd0, qcrd, 16'd106);
			ku_check_val({4{32'h0300_0240}}, 16'd106);
			ku_ack;

			/* 8. texqlod: maxlod(0x0140) < minlod(0x0280) -> use_min -> dq=0x0280 */
			ku_wr_st(10'h094, {13'h1200, 19'd0});
			ku_wr_st(10'h095, {8'd0, ~12'h140, 8'h28, 4'd0});
			ku_run_quad(8'h41, 4'd0, 4'hF, 12'd0, qcrd, 16'd107);
			ku_check_val({4{32'h0200_0280}}, 16'd107);
			ku_ack;

			/* 9. texqlod: extreme negative sbias=-0x1000 (13'h1000) -> lamp=0x0000, dq=0x0000 */
			ku_wr_st(10'h094, {13'h1000, 19'd0});
			ku_wr_st(10'h095, 32'd0);
			ku_run_quad(8'h41, 4'd0, 4'hF, 12'd0, qcrd, 16'd108);
			ku_check_val({4{32'h0000_0000}}, 16'd108);
			ku_ack;

			/* 10. texqlod: extreme positive sbias=+0x0FFF -> lamp=0x1FFF, dq=0x0300 */
			ku_wr_st(10'h094, {13'h0FFF, 19'd0});
			ku_run_quad(8'h41, 4'd0, 4'hF, 12'd0, qcrd, 16'd109);
			ku_check_val({4{32'h1FFF_0300}}, 16'd109);
			ku_ack;

			/* 11. texqlod: unnorm=1 -> lamp=0x0000, dq=0x0000 */
			ku_wr_st(10'h094, {13'h0200, 2'd0, 1'b1, 16'd0});
			ku_wr_st(10'h095, {8'd0, 12'h000, 8'h10, 4'd0});
			ku_run_quad(8'h41, 4'd0, 4'hF, 12'd0, qcrd, 16'd110);
			ku_check_val({4{32'h0000_0000}}, 16'd110);
			ku_ack;

			/* Restore nlev=1 on slot 0 for texf & texsz tests */
			ku_wr_st(10'h092, {16'd1, 4'd0, 3'd0, 1'b0, 4'd0, 4'd1});
			ku_wr_st(10'h094, 32'd0);
			ku_wr_st(10'h095, 32'd0);

			/* 12. 2D texf: lane0=(3,2,lod=0) in-bounds, lane1=(3,2,lod=1) OOB, lane2=(3,2,lod=-1) OOB, lane3=(70,2,lod=0) OOB */
			qcrd = {
				{32'd0, 32'd0, 32'd0, 32'd2, 32'd70},
				{32'd0, 32'd0, 32'hFFFF_FFFF, 32'd2, 32'd3},
				{32'd0, 32'd0, 32'd1, 32'd2, 32'd3},
				{32'd0, 32'd0, 32'd0, 32'd2, 32'd3}
			};
			ku_run_quad(8'h02, 4'd0, 4'hF, 12'd0, qcrd, 16'd111);
			if (ku_ta_addr[31:0] !== 32'h0010_020C || ku_ta_bord[0] !== 1'b0 ||
			    ku_ta_bord[4] !== 1'b1 || ku_ta_bord[8] !== 1'b1 || ku_ta_bord[12] !== 1'b1 ||
			    ku_ta_ctl[3] !== 1'b1) begin
				$display("FAIL atg_tu_addr_board.board: texf 2D addr=%h bord=%h ctl=%h", ku_ta_addr[31:0], ku_ta_bord, ku_ta_ctl);
				gerrs = gerrs + 1;
			end
			ku_ack;

			/* 13. 2D texsz: lane0 lod=0 -> {32,64}, lane1 lod=1 -> OOB 0 */
			qcrd = {
				{32'd0, 32'd0, 32'd0, 32'd0, 32'd0},
				{32'd0, 32'd0, 32'd0, 32'd0, 32'd0},
				{32'd0, 32'd0, 32'd0, 32'd0, 32'd1},
				{32'd0, 32'd0, 32'd0, 32'd0, 32'd0}
			};
			ku_run_quad(8'h03, 4'd0, 4'hF, 12'd0, qcrd, 16'd112);
			ku_check_val({32'h0020_0040, 32'h0020_0040, 32'h0000_0000, 32'h0020_0040}, 16'd112);
			ku_ack;

			/* 14. texsz.l (nlevq=1) -> 1, texsz.d (dszq=1, lane1 lod=1 OOB -> 0), texsz.s (smpq=1) -> 1 */
			ku_run_quad(8'h43, 4'd0, 4'hF, 12'd0, qcrd, 16'd113);
			ku_check_val({4{32'd1}}, 16'd113);
			ku_ack;
			ku_run_quad(8'h0B, 4'd0, 4'hF, 12'd0, qcrd, 16'd114);
			ku_check_val({32'd1, 32'd1, 32'd0, 32'd1}, 16'd114);
			ku_ack;
			ku_run_quad(8'h4B, 4'd0, 4'hF, 12'd0, qcrd, 16'd115);
			ku_check_val({4{32'd1}}, 16'd115);
			ku_ack;

			/* 15. Slot 1: TEXEL_BUFFER (256 elements, RGBA8, base=0x0020_0000) */
			ku_wr_st(10'h0A0, 32'h0020_0000);
			ku_wr_st(10'h0A1, 32'd256);
			ku_wr_st(10'h0A2, {16'd1, 4'd0, 3'd0, 1'b0, 4'd0, 4'd1});
			ku_wr_st(10'h0A3, 32'd0);
			ku_wr_st(10'h0A4, 32'd0);
			ku_wr_st(10'h0A5, 32'd0);
			ku_wr_st(10'h0A6, 32'h0000_0020);
			ku_wr_st(10'h0A7, 32'h0000_0018);	/* is1d=1, tbuf=1 */
			ku_wr_st(10'h0A8, 32'd0);

			/* 16. tbuf texf: lane0 x=10 in-bounds -> 0x200028, lane1 x=256 OOB -> bord */
			qcrd = {
				{32'd0, 32'd0, 32'd0, 32'd0, 32'd0},
				{32'd0, 32'd0, 32'd0, 32'd0, 32'hFFFF_FFFF},
				{32'd0, 32'd0, 32'd0, 32'd0, 32'd256},
				{32'd0, 32'd0, 32'd0, 32'd0, 32'd10}
			};
			ku_run_quad(8'h02, 4'd1, 4'hF, 12'd0, qcrd, 16'd116);
			if (ku_ta_addr[31:0] !== 32'h0020_0028 || ku_ta_bord[0] !== 1'b0 ||
			    ku_ta_bord[4] !== 1'b1 || ku_ta_bord[8] !== 1'b1 || ku_ta_bord[12] !== 1'b0) begin
				$display("FAIL atg_tu_addr_board.board: tbuf texf addr=%h bord=%h", ku_ta_addr[31:0], ku_ta_bord);
				gerrs = gerrs + 1;
			end
			ku_ack;

			/* 17. tbuf texsz: lane0 lod=0 -> 256, lane1 lod=1 -> 0 */
			qcrd = {
				{32'd0, 32'd0, 32'd0, 32'd0, 32'd0},
				{32'd0, 32'd0, 32'd0, 32'd0, 32'd0},
				{32'd0, 32'd0, 32'd0, 32'd0, 32'd1},
				{32'd0, 32'd0, 32'd0, 32'd0, 32'd0}
			};
			ku_run_quad(8'h03, 4'd1, 4'hF, 12'd0, qcrd, 16'd117);
			ku_check_val({32'd256, 32'd256, 32'd0, 32'd256}, 16'd117);
			ku_ack;

			/* 18. Slot 2: Legacy RGB565 (fmt=4, legacy) texf -> ta_ctl[19]=1, ta_ctl[3]=1 */
			ku_wr_st(10'h0B0, 32'h0030_0000);
			ku_wr_st(10'h0B1, {16'd16, 16'd16});
			ku_wr_st(10'h0B2, {16'd1, 4'd0, 3'd0, 1'b0, 4'd4, 4'd1});
			ku_wr_st(10'h0B6, 32'd0);
			ku_wr_st(10'h0B7, 32'd0);
			qcrd = {4{32'd0, 32'd0, 32'd0, 32'd1, 32'd2}};
			ku_run_quad(8'h02, 4'd2, 4'hF, 12'd0, qcrd, 16'd118);
			if (ku_ta_addr[31:0] !== 32'h0030_0024 || ku_ta_ctl[19] !== 1'b1 || ku_ta_ctl[3] !== 1'b1) begin
				$display("FAIL atg_tu_addr_board.board: rgb565 texf addr=%h ctl=%h", ku_ta_addr[31:0], ku_ta_ctl);
				gerrs = gerrs + 1;
			end
			ku_ack;

			/* 19. Slot 3: Tiled 16x16 RGBA8 + MCE wrap + texel offset */
			ku_wr_st(10'h0C0, 32'h0040_0000);
			ku_wr_st(10'h0C1, {16'd16, 16'd16});
			ku_wr_st(10'h0C2, {16'd1, 4'd0, 3'd0, 1'b1, 4'd0, 4'd1});
			ku_wr_st(10'h0C4, 32'd0);
			ku_wr_st(10'h0C5, 32'h0000_0003);	/* MCE on U, V */
			ku_wr_st(10'h0C6, 32'h0000_0020);
			ku_wr_st(10'h0C7, 32'd0);
			qcrd = {4{32'd0, 32'd0, 32'd0, 32'h3E80_0000, 32'hBE80_0000}};
			ku_run_quad(8'h00, 4'd3, 4'hF, 12'h012, qcrd, 16'd119);
			ku_ack;

			/* 20. Slot 4: Legacy D24 with compare sampler -> ta_value passes Dref (cw3) */
			ku_wr_st(10'h0D0, 32'h0050_0000);
			ku_wr_st(10'h0D1, {16'd16, 16'd16});
			ku_wr_st(10'h0D2, {16'd1, 4'd0, 3'd0, 1'b0, 4'd2, 4'd1});
			ku_wr_st(10'h0D4, 32'h0000_0E00);	/* compare=1, op=3 */
			ku_wr_st(10'h0D5, 32'd0);
			ku_wr_st(10'h0D6, 32'd0);
			ku_wr_st(10'h0D7, 32'd0);
			qcrd = {4{32'd0, 32'h3F00_0000, 32'd0, 32'h3E80_0000, 32'h3E80_0000}};
			ku_run_quad(8'h00, 4'd4, 4'hF, 12'd0, qcrd, 16'd120);
			ku_check_val({4{32'h3F00_0000}}, 16'd120);
			if (ku_ta_ctl[9] !== 1'b1 || ku_ta_ctl[8] !== 1'b1) begin
				$display("FAIL atg_tu_addr_board.board: d24 cmp ctl=%h", ku_ta_ctl);
				gerrs = gerrs + 1;
			end
			ku_ack;

			/* 21. Slot 5: Unnormalized 64x32 RGBA8 (unnorm=1, wrap=clamp_to_edge) boundary & floor tests */
			ku_wr_st(10'h0E0, 32'h0060_0000);
			ku_wr_st(10'h0E1, {16'd32, 16'd64});
			ku_wr_st(10'h0E2, {16'd1, 4'd0, 3'd0, 1'b0, 4'd0, 4'd1});
			ku_wr_st(10'h0E3, 32'd0);
			ku_wr_st(10'h0E4, 32'h0001_000A);	/* unnorm=1, wrap_u=2, wrap_v=2 (clamp_to_edge) */
			ku_wr_st(10'h0E5, 32'd0);
			ku_wr_st(10'h0E6, 32'h0000_0020);
			ku_wr_st(10'h0E7, 32'd0);
			ku_wr_st(10'h0E8, 32'd0);
			/* lane0=(3.75, 2.25)->(3,2), lane1=(-0.25, +Inf)->(0,31), lane2=(+NaN, -Inf)->(0,0), lane3=(+1e7, -0.0)->(63,0) */
			qcrd = {
				{32'd0, 32'd0, 32'd0, 32'h8000_0000, 32'h4B18_9680},
				{32'd0, 32'd0, 32'd0, 32'hFF80_0000, 32'h7FC0_0001},
				{32'd0, 32'd0, 32'd0, 32'h7F80_0000, 32'hBE80_0000},
				{32'd0, 32'd0, 32'd0, 32'h4010_0000, 32'h4070_0000}
			};
			ku_run_quad(8'h00, 4'd5, 4'hF, 12'd0, qcrd, 16'd121);
			if (ku_ta_addr[31:0] !== 32'h0060_020C || ku_ta_addr[159:128] !== 32'h0060_1F00 ||
			    ku_ta_addr[287:256] !== 32'h0060_0000 || ku_ta_addr[415:384] !== 32'h0060_00FC ||
			    ku_ta_bord !== 16'd0) begin
				$display("FAIL atg_tu_addr_board.board: unnorm1 addr0=%h addr1=%h addr2=%h addr3=%h bord=%h",
					ku_ta_addr[31:0], ku_ta_addr[159:128], ku_ta_addr[287:256], ku_ta_addr[415:384], ku_ta_bord);
				gerrs = gerrs + 1;
			end
			ku_ack;

			/* 22. Slot 5: Unnormalized clamp_to_border (-2^-8, -2^-9, +2^-9, denormal, +-2^20) */
			ku_wr_st(10'h0E4, 32'h0001_000F);	/* unnorm=1, wrap_u=3, wrap_v=3 (clamp_to_border) */
			/* lane0=(-2^-9, 1.0)->floor(-0.5)=-1(bord), lane1=(+2^-9, denorm)->(0,0), lane2=(+2^20, 0.0)->bord, lane3=(-2^20, 0.0)->bord */
			qcrd = {
				{32'd0, 32'd0, 32'd0, 32'h0000_0000, 32'hC980_0000},
				{32'd0, 32'd0, 32'd0, 32'h0000_0000, 32'h4980_0000},
				{32'd0, 32'd0, 32'd0, 32'h0000_0001, 32'h3B00_0000},
				{32'd0, 32'd0, 32'd0, 32'h3F80_0000, 32'hBB00_0000}
			};
			ku_run_quad(8'h00, 4'd5, 4'hF, 12'd0, qcrd, 16'd122);
			if (ku_ta_bord[0] !== 1'b1 || ku_ta_bord[4] !== 1'b0 || ku_ta_addr[159:128] !== 32'h0060_0000 ||
			    ku_ta_bord[8] !== 1'b1 || ku_ta_bord[12] !== 1'b1) begin
				$display("FAIL atg_tu_addr_board.board: unnorm2 addr1=%h bord=%h", ku_ta_addr[159:128], ku_ta_bord);
				gerrs = gerrs + 1;
			end
			ku_ack;

			if (gerrs == 0)
				$display("PASS atg_tu_addr_board.board");
			errs = errs + gerrs;
			gerrs = 0;
		end
	endtask

	integer si_i, wi_i;
	reg [4:0] st_sl;
	reg grp_sel;
	initial begin
		seed = 1;
		if ($value$plusargs("seed=%d", seed))
			seed = seed + 0;
		errs = 0;
		gerrs = 0;
		nq = 0;
		gq = 0;
		ng = 0;
		grp_sel = 1'b0;
		for (si_i = 0; si_i < 32; si_i = si_i + 1)
			for (wi_i = 0; wi_i < 9; wi_i = wi_i + 1) begin
				sh_val[si_i][wi_i] = 32'd0;
				sh_dirty[si_i][wi_i] = 1'b0;
			end
		fd = $fopen("sim/vec/tu_addr.txt", "r");
		if (fd == 0) begin
			$display("FAIL atg_tu_addr_board: no sim/vec/tu_addr.txt");
			$finish;
		end
		repeat (3) @(posedge clk);
		rst_n <= 1'b1;
		@(posedge clk);

		/* Run board-config suite first */
		run_board_suite;

		/* Sample QUADS_PER_GROUP quads from the v003-consistent feature groups
		 * (lod=1, trilinear=3, border=4, lodclamp=6, gather=7, cube=12) on full-feature dut */
		while (!$feof(fd)) begin
			grp_sel = (ng == 1 || ng == 3 || ng == 4 || ng == 6 || ng == 7 || ng == 12);
			code = $fscanf(fd, "%s", kind);
			if (code != 1) begin
				/* end of file */
			end else if (kind == "S") begin
				code = $fscanf(fd, "%h %h\n", sidx, sval);
				if (((sidx >= 10'h090 && sidx < 10'h190) ||
				     (sidx >= 10'h200 && sidx < 10'h300)) && sidx[3:0] == 4'h6)
					sval_g = {sval[31:8], vk_to_ghci(sval[7:0])};
				else
					sval_g = sval;
				st_sl = idx_to_slot(sidx);
				if (sidx[3:0] < 4'd9) begin
					sh_val[st_sl][sidx[3:0]] = sval_g;
					if (grp_sel && gq < QUADS_PER_GROUP) begin
						wr_st_full(sidx, sval_g);
						sh_dirty[st_sl][sidx[3:0]] = 1'b0;
					end else begin
						sh_dirty[st_sl][sidx[3:0]] = 1'b1;
					end
				end
			end else if (kind == "Q") begin
				code = $fscanf(fd, "%h %h %h %h %h %h %h %h\n", op, slot, mask, tag, last, off, crd,
					np);
				if (grp_sel && gq < QUADS_PER_GROUP) begin
					flush_slot_shadow(slot);
					while (($random(seed) & 3) == 0)
						@(posedge clk);
					tx_valid <= 1'b1;
					tx_op <= op;
					tx_slot <= {2'd0, slot[3:0]};
					tx_samp_slot <= {2'd0, slot[3:0]};
					tx_vs <= slot[4];
					tx_mask <= mask;
					tx_coord <= crd;
					tx_off <= off;
					tx_tag <= tag;
					tx_last <= last;
					@(posedge clk);
					while (!tx_ready)
						@(posedge clk);
					tx_valid <= 1'b0;
					tx_coord <= {20{$random(seed)}};
					tx_off <= $random(seed);
					tx_slot <= $random(seed);
					tx_samp_slot <= $random(seed);
					for (ip = 0; ip < np; ip = ip + 1) begin
						code = $fscanf(fd, "%s %h %h %h %h %h\n", kind, x_addr, x_bord, x_wts, x_ctl,
							x_value);
						check_out;
					end
					nq = nq + 1;
				end else begin
					for (ip = 0; ip < np; ip = ip + 1)
						code = $fscanf(fd, "%s %h %h %h %h %h\n", kind, x_addr, x_bord, x_wts, x_ctl,
							x_value);
				end
				gq = gq + 1;
			end else if (kind == "P") begin
				code = $fscanf(fd, "%s\n", gname);
				if (grp_sel) begin
					if (gerrs == 0)
						$display("PASS atg_tu_addr_board.%0s", gname);
					errs = errs + gerrs;
				end
				gerrs = 0;
				gq = 0;
				ng = ng + 1;
			end
		end
		$fclose(fd);
		$display("INFO atg_tu_addr_board: %0d full quads across 6 groups, 22 board cases", nq);
		if (errs == 0 && nq == 96)
			$display("PASS atg_tu_addr_board");
		else
			$display("FAIL atg_tu_addr_board: %0d errors, %0d quads", errs, nq);
		$finish;
	end

	initial begin
		#20000000;
		$display("FAIL atg_tu_addr_board: timeout");
		$finish;
	end
endmodule

`default_nettype wire
