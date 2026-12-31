/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_fmt_v003.vh: GHCI 1.1 (v003) TU format classification and exact
 * block-dimension division/modulo helpers for ASTC (4x4..12x12) and Y'CbCr
 * packed 4:2:2 (2x1).  Included inside a module body after atg_fmt_info.vh
 * and atg_fmt_v003.vh.
 */

/* verilator lint_off UNUSED */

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

/* Exact floor(v / b) for v in 0..16395, b in {1, 2, 4, 5, 6, 8, 10, 12} */
function [15:0] tu_div_blk;
	input [15:0] v;
	input [3:0] b;
	reg [33:0] prod5;
	reg [31:0] prod3;
	reg [14:0] v_div2;
	reg [13:0] v_div4;
	begin
		v_div2 = v[15:1];
		v_div4 = v[15:2];
		case (b)
		4'd1:  tu_div_blk = v;
		4'd2:  tu_div_blk = {1'd0, v_div2};
		4'd4:  tu_div_blk = {2'd0, v_div4};
		4'd5: begin
			prod5 = v * 17'd52429;
			tu_div_blk = prod5[33:18];
		end
		4'd6: begin
			prod3 = {1'b0, v_div2} * 16'd21846;
			tu_div_blk = prod3[31:16];
		end
		4'd8:  tu_div_blk = {3'd0, v[15:3]};
		4'd10: begin
			prod5 = {1'b0, v_div2} * 17'd52429;
			tu_div_blk = prod5[33:18];
		end
		4'd12: begin
			prod3 = {2'd0, v_div4} * 16'd21846;
			tu_div_blk = prod3[31:16];
		end
		default: tu_div_blk = {2'd0, v_div4};
		endcase
	end
endfunction

/* Exact ceil(v / b) for v in 1..16384, b in {1, 2, 4, 5, 6, 8, 10, 12} */
function [15:0] tu_ceil_div_blk;
	input [15:0] v;
	input [3:0] b;
	reg [15:0] vp;
	begin
		vp = v + {12'd0, b} - 16'd1;
		tu_ceil_div_blk = tu_div_blk(vp, b);
	end
endfunction

/* Exact v mod b (0..11) for v in 0..16384, b in {1, 2, 4, 5, 6, 8, 10, 12} */
function [3:0] tu_mod_blk;
	input [15:0] v;
	input [3:0] b;
	reg [15:0] q;
	reg [19:0] qb;
	reg [15:0] rem;
	begin
		q = tu_div_blk(v, b);
		qb = q * {12'd0, b};
		rem = v - qb[15:0];
		tu_mod_blk = rem[3:0];
	end
endfunction

/* Exact v - q * b (0..11) given precomputed q = tu_div_blk(v, b) */
function [3:0] tu_rem_blk;
	input [15:0] v;
	input [15:0] q;
	input [3:0] b;
	reg [19:0] qb;
	reg [15:0] rem;
	begin
		qb = q * {12'd0, b};
		rem = v - qb[15:0];
		tu_rem_blk = rem[3:0];
	end
endfunction

/* verilator lint_on UNUSED */
