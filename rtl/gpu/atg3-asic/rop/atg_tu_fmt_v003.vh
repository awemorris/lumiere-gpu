/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_fmt_v003.vh: GHCI 1.1 (v003) TU format classification and compact
 * block-dimension helpers.  Included inside a module body after
 * atg_fmt_info.vh and atg_fmt_v003.vh.
 *
 * NOTE (ASIC):
 * - tu_blk_wh_v3 uses a 4-bit ASTC index (16 entries) instead of a 256-entry
 *   switch so Yosys never infers an unmapped 256x8 ROM.
 * - Non-power-of-2 block-dimension div/ceil-div/mod helpers (ASTC 4..12) are
 *   implemented in pipelined zero-bare-arithmetic RTL module atg_tu_blkdiv.v.
 */

/* verilator lint_off UNUSED */

function [7:0] tu_blk_wh_v3;
	input [7:0] f_id;
	reg is_bc_etc;
	reg is_astc_ldr;
	reg is_astc_hdr;
	reg is_ycc422;
	reg [3:0] aidx;
	reg [7:0] abwh;
	begin
		is_bc_etc   = (f_id >= 8'h80) && (f_id <= 8'h99);
		is_astc_ldr = (f_id >= 8'hA0) && (f_id <= 8'hBB);
		is_astc_hdr = (f_id >= 8'hC0) && (f_id <= 8'hCD);
		is_ycc422   = (f_id == 8'hD0) || (f_id == 8'hD1);
		aidx        = is_astc_hdr ? f_id[3:0] : f_id[4:1];
		case (aidx)
		4'd0:    abwh = {4'd4,  4'd4};
		4'd1:    abwh = {4'd4,  4'd5};
		4'd2:    abwh = {4'd5,  4'd5};
		4'd3:    abwh = {4'd5,  4'd6};
		4'd4:    abwh = {4'd6,  4'd6};
		4'd5:    abwh = {4'd5,  4'd8};
		4'd6:    abwh = {4'd6,  4'd8};
		4'd7:    abwh = {4'd8,  4'd8};
		4'd8:    abwh = {4'd5,  4'd10};
		4'd9:    abwh = {4'd6,  4'd10};
		4'd10:   abwh = {4'd8,  4'd10};
		4'd11:   abwh = {4'd10, 4'd10};
		4'd12:   abwh = {4'd10, 4'd12};
		4'd13:   abwh = {4'd12, 4'd12};
		default: abwh = {4'd4,  4'd4};
		endcase
		if (is_astc_ldr || is_astc_hdr)
			tu_blk_wh_v3 = abwh;
		else if (is_bc_etc)
			tu_blk_wh_v3 = {4'd4, 4'd4};
		else if (is_ycc422)
			tu_blk_wh_v3 = {4'd1, 4'd2};
		else
			tu_blk_wh_v3 = {4'd1, 4'd1};
	end
endfunction

function [12:0] tu_fcls_v3;
	input [20:0] tf_f;
	input [3:0] tf_l;
	input en_etc;
	input en_bc;
	input en_astc;
	input en_astc_hdr;
	input en_ycbcr;
	input en_bc6h;
	input en_bc7;
	reg [67:0] tf_i;
	reg [31:0] tf_ft;
	reg [7:0] tf_v;
	reg [1:0] tf_lc;
	reg [2:0] tf_p;
	reg tf_s;
	begin
		tf_v  = tf_f[7:0];
		tf_i  = atg_fmt_info_v3(tf_v);
		tf_ft = atg_fmt_feat_v3(tf_v, en_etc, en_bc, 1'b1, en_astc, en_astc_hdr,
		                        en_ycbcr, 1'b1, 1'b1, 1'b1, 1'b1, 1'b1, 1'b1, 1'b1, 1'b1,
		                        1'b1, 1'b1, en_bc6h, en_bc7);
		tf_lc = tf_l[3:2] != 2'd0 ? 2'd0 : tf_l[1:0];
		tf_p  = tf_i[5:1] == 5'd1 ? 3'd0 : tf_i[5:1] == 5'd2 ? 3'd1 : tf_i[5:1] == 5'd8 ? 3'd3 :
			tf_i[5:1] == 5'd16 ? 3'd4 : 3'd2;
		tf_s  = tf_f[GHCI_TFMT_STENCIL] && tf_i[13];
		if (tf_v == 8'd0)
			tu_fcls_v3 = {3'b000, tf_lc[0], 1'b0, tf_lc[1], 4'b0001, tf_l == 4'd4 ? 3'd1 : 3'd2};
		else if (!tf_ft[0])
			tu_fcls_v3 = {8'd0, 2'b10, 3'd2};
		else
			tu_fcls_v3 = {tf_i[14], tf_s || tf_i[11:9] == ATG_FMT_UINT || tf_i[11:9] == ATG_FMT_SINT,
				tf_v == 8'h70, tf_v == 8'h28 || tf_v == 8'h72, tf_s, tf_i[12] && !tf_s,
				tf_ft[1] && !tf_s,
				tf_v == 8'h10 || tf_v == 8'h18 || tf_v == 8'h20 || tf_v == 8'h28,
				2'b00, tf_p};
	end
endfunction

/* verilator lint_on UNUSED */
