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

/* Fast zero-DSP 7-Series base-16 nibble-sum helpers for exact floor(v / b):
 *   4096*n3 + 256*n2 + 16*n1 + n0
 *     = 5*(819*n3 + 51*n2 + 3*n1)  + (n3 + n2 + n1 + n0)
 *     = 3*(1365*n3 + 85*n2 + 5*n1) + (n3 + n2 + n1 + n0)
 * Max depth: 4-bit ROMs + 6-bit LUT6 + 2 parallel adders (~2 ns, 0 DSPs).
 */
function [13:0] tu_mul819_4;
	input [3:0] nib;
	begin
		case (nib)
		4'd0:    tu_mul819_4 = 14'd0;
		4'd1:    tu_mul819_4 = 14'd819;
		4'd2:    tu_mul819_4 = 14'd1638;
		4'd3:    tu_mul819_4 = 14'd2457;
		4'd4:    tu_mul819_4 = 14'd3276;
		4'd5:    tu_mul819_4 = 14'd4095;
		4'd6:    tu_mul819_4 = 14'd4914;
		4'd7:    tu_mul819_4 = 14'd5733;
		4'd8:    tu_mul819_4 = 14'd6552;
		4'd9:    tu_mul819_4 = 14'd7371;
		4'd10:   tu_mul819_4 = 14'd8190;
		4'd11:   tu_mul819_4 = 14'd9009;
		4'd12:   tu_mul819_4 = 14'd9828;
		4'd13:   tu_mul819_4 = 14'd10647;
		4'd14:   tu_mul819_4 = 14'd11466;
		default: tu_mul819_4 = 14'd12285;
		endcase
	end
endfunction

function [9:0] tu_mul51_4;
	input [3:0] nib;
	begin
		case (nib)
		4'd0:    tu_mul51_4 = 10'd0;
		4'd1:    tu_mul51_4 = 10'd51;
		4'd2:    tu_mul51_4 = 10'd102;
		4'd3:    tu_mul51_4 = 10'd153;
		4'd4:    tu_mul51_4 = 10'd204;
		4'd5:    tu_mul51_4 = 10'd255;
		4'd6:    tu_mul51_4 = 10'd306;
		4'd7:    tu_mul51_4 = 10'd357;
		4'd8:    tu_mul51_4 = 10'd408;
		4'd9:    tu_mul51_4 = 10'd459;
		4'd10:   tu_mul51_4 = 10'd510;
		4'd11:   tu_mul51_4 = 10'd561;
		4'd12:   tu_mul51_4 = 10'd612;
		4'd13:   tu_mul51_4 = 10'd663;
		4'd14:   tu_mul51_4 = 10'd714;
		default: tu_mul51_4 = 10'd765;
		endcase
	end
endfunction

function [14:0] tu_mul1365_4;
	input [3:0] nib;
	begin
		case (nib)
		4'd0:    tu_mul1365_4 = 15'd0;
		4'd1:    tu_mul1365_4 = 15'd1365;
		4'd2:    tu_mul1365_4 = 15'd2730;
		4'd3:    tu_mul1365_4 = 15'd4095;
		4'd4:    tu_mul1365_4 = 15'd5460;
		4'd5:    tu_mul1365_4 = 15'd6825;
		4'd6:    tu_mul1365_4 = 15'd8190;
		4'd7:    tu_mul1365_4 = 15'd9555;
		4'd8:    tu_mul1365_4 = 15'd10920;
		4'd9:    tu_mul1365_4 = 15'd12285;
		4'd10:   tu_mul1365_4 = 15'd13650;
		4'd11:   tu_mul1365_4 = 15'd15015;
		4'd12:   tu_mul1365_4 = 15'd16380;
		4'd13:   tu_mul1365_4 = 15'd17745;
		4'd14:   tu_mul1365_4 = 15'd19110;
		default: tu_mul1365_4 = 15'd20475;
		endcase
	end
endfunction

function [10:0] tu_mul85_4;
	input [3:0] nib;
	begin
		case (nib)
		4'd0:    tu_mul85_4 = 11'd0;
		4'd1:    tu_mul85_4 = 11'd85;
		4'd2:    tu_mul85_4 = 11'd170;
		4'd3:    tu_mul85_4 = 11'd255;
		4'd4:    tu_mul85_4 = 11'd340;
		4'd5:    tu_mul85_4 = 11'd425;
		4'd6:    tu_mul85_4 = 11'd510;
		4'd7:    tu_mul85_4 = 11'd595;
		4'd8:    tu_mul85_4 = 11'd680;
		4'd9:    tu_mul85_4 = 11'd765;
		4'd10:   tu_mul85_4 = 11'd850;
		4'd11:   tu_mul85_4 = 11'd935;
		4'd12:   tu_mul85_4 = 11'd1020;
		4'd13:   tu_mul85_4 = 11'd1105;
		4'd14:   tu_mul85_4 = 11'd1190;
		default: tu_mul85_4 = 11'd1275;
		endcase
	end
endfunction

function [3:0] tu_div5_6b;
	input [5:0] sv;
	begin
		case (sv)
		6'd0,  6'd1,  6'd2,  6'd3,  6'd4:  tu_div5_6b = 4'd0;
		6'd5,  6'd6,  6'd7,  6'd8,  6'd9:  tu_div5_6b = 4'd1;
		6'd10, 6'd11, 6'd12, 6'd13, 6'd14: tu_div5_6b = 4'd2;
		6'd15, 6'd16, 6'd17, 6'd18, 6'd19: tu_div5_6b = 4'd3;
		6'd20, 6'd21, 6'd22, 6'd23, 6'd24: tu_div5_6b = 4'd4;
		6'd25, 6'd26, 6'd27, 6'd28, 6'd29: tu_div5_6b = 4'd5;
		6'd30, 6'd31, 6'd32, 6'd33, 6'd34: tu_div5_6b = 4'd6;
		6'd35, 6'd36, 6'd37, 6'd38, 6'd39: tu_div5_6b = 4'd7;
		6'd40, 6'd41, 6'd42, 6'd43, 6'd44: tu_div5_6b = 4'd8;
		6'd45, 6'd46, 6'd47, 6'd48, 6'd49: tu_div5_6b = 4'd9;
		6'd50, 6'd51, 6'd52, 6'd53, 6'd54: tu_div5_6b = 4'd10;
		6'd55, 6'd56, 6'd57, 6'd58, 6'd59: tu_div5_6b = 4'd11;
		default:                           tu_div5_6b = 4'd12;
		endcase
	end
endfunction

function [4:0] tu_div3_6b;
	input [5:0] sv;
	begin
		case (sv)
		6'd0,  6'd1,  6'd2:  tu_div3_6b = 5'd0;
		6'd3,  6'd4,  6'd5:  tu_div3_6b = 5'd1;
		6'd6,  6'd7,  6'd8:  tu_div3_6b = 5'd2;
		6'd9,  6'd10, 6'd11: tu_div3_6b = 5'd3;
		6'd12, 6'd13, 6'd14: tu_div3_6b = 5'd4;
		6'd15, 6'd16, 6'd17: tu_div3_6b = 5'd5;
		6'd18, 6'd19, 6'd20: tu_div3_6b = 5'd6;
		6'd21, 6'd22, 6'd23: tu_div3_6b = 5'd7;
		6'd24, 6'd25, 6'd26: tu_div3_6b = 5'd8;
		6'd27, 6'd28, 6'd29: tu_div3_6b = 5'd9;
		6'd30, 6'd31, 6'd32: tu_div3_6b = 5'd10;
		6'd33, 6'd34, 6'd35: tu_div3_6b = 5'd11;
		6'd36, 6'd37, 6'd38: tu_div3_6b = 5'd12;
		6'd39, 6'd40, 6'd41: tu_div3_6b = 5'd13;
		6'd42, 6'd43, 6'd44: tu_div3_6b = 5'd14;
		6'd45, 6'd46, 6'd47: tu_div3_6b = 5'd15;
		6'd48, 6'd49, 6'd50: tu_div3_6b = 5'd16;
		6'd51, 6'd52, 6'd53: tu_div3_6b = 5'd17;
		6'd54, 6'd55, 6'd56: tu_div3_6b = 5'd18;
		6'd57, 6'd58, 6'd59: tu_div3_6b = 5'd19;
		default:             tu_div3_6b = 5'd20;
		endcase
	end
endfunction

/* Stage 1 of 2-stage zero-DSP floor(v / b): returns 23-bit {hi[15:0], lo[6:0]} */
function [22:0] tu_div_s1;
	input [15:0] v;
	input [3:0] b;
	reg [15:0] x5, x3;
	reg [5:0]  s5, s3;
	reg [13:0] hi5;
	reg [5:0]  lo5;
	reg [14:0] hi3;
	reg [6:0]  lo3;
	begin
		x5 = (b == 4'd10) ? {1'b0, v[15:1]} : v;
		s5 = {2'd0, x5[3:0]} + {2'd0, x5[7:4]} + {2'd0, x5[11:8]} + {2'd0, x5[15:12]};
		hi5 = tu_mul819_4(x5[15:12]) + {4'd0, tu_mul51_4(x5[11:8])};
		lo5 = ({1'b0, x5[7:4], 1'b0} + {2'd0, x5[7:4]}) + {2'd0, tu_div5_6b(s5)};

		x3 = (b == 4'd12) ? {2'd0, v[15:2]} : {1'b0, v[15:1]};
		s3 = {2'd0, x3[3:0]} + {2'd0, x3[7:4]} + {2'd0, x3[11:8]} + {2'd0, x3[15:12]};
		hi3 = tu_mul1365_4(x3[15:12]) + {4'd0, tu_mul85_4(x3[11:8])};
		lo3 = ({1'b0, x3[7:4], 2'b00} + {3'd0, x3[7:4]}) + {2'd0, tu_div3_6b(s3)};

		case (b)
		4'd1:        tu_div_s1 = {v, 7'd0};
		4'd2:        tu_div_s1 = {{1'b0, v[15:1]}, 7'd0};
		4'd4:        tu_div_s1 = {{2'd0, v[15:2]}, 7'd0};
		4'd5, 4'd10: tu_div_s1 = {{2'd0, hi5}, {1'b0, lo5}};
		4'd6, 4'd12: tu_div_s1 = {{1'b0, hi3}, lo3};
		4'd8:        tu_div_s1 = {{3'd0, v[15:3]}, 7'd0};
		default:     tu_div_s1 = {{2'd0, v[15:2]}, 7'd0};
		endcase
	end
endfunction

/* Stage 2 of 2-stage zero-DSP floor(v / b): single 16-bit CARRY4 add (~1.0 ns) */
function [15:0] tu_div_s2;
	input [22:0] s1;
	begin
		tu_div_s2 = s1[22:7] + {9'd0, s1[6:0]};
	end
endfunction

/* Exact floor(v / b) for v in 0..65535, b in {1, 2, 4, 5, 6, 8, 10, 12} (0 DSPs) */
function [15:0] tu_div_blk;
	input [15:0] v;
	input [3:0] b;
	begin
		tu_div_blk = tu_div_s2(tu_div_s1(v, b));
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

/* Exact x mod 5 for 16-bit unsigned x using 16 == 1 (mod 5) nibble sum + 6-bit LUT */
function [2:0] tu_mod5_16;
	input [15:0] xv;
	reg [5:0] sv;
	begin
		sv = {2'd0, xv[3:0]} + {2'd0, xv[7:4]} + {2'd0, xv[11:8]} + {2'd0, xv[15:12]};
		case (sv)
		6'd0, 6'd5, 6'd10, 6'd15, 6'd20, 6'd25, 6'd30, 6'd35, 6'd40, 6'd45, 6'd50, 6'd55, 6'd60:
			tu_mod5_16 = 3'd0;
		6'd1, 6'd6, 6'd11, 6'd16, 6'd21, 6'd26, 6'd31, 6'd36, 6'd41, 6'd46, 6'd51, 6'd56:
			tu_mod5_16 = 3'd1;
		6'd2, 6'd7, 6'd12, 6'd17, 6'd22, 6'd27, 6'd32, 6'd37, 6'd42, 6'd47, 6'd52, 6'd57:
			tu_mod5_16 = 3'd2;
		6'd3, 6'd8, 6'd13, 6'd18, 6'd23, 6'd28, 6'd33, 6'd38, 6'd43, 6'd48, 6'd53, 6'd58:
			tu_mod5_16 = 3'd3;
		default:
			tu_mod5_16 = 3'd4;
		endcase
	end
endfunction

/* Exact x mod 3 for 16-bit unsigned x using 4 == 1 (mod 3) 2-bit pair sum + 5-bit LUT */
function [1:0] tu_mod3_16;
	input [15:0] xv;
	reg [4:0] sv;
	begin
		sv = {3'd0, xv[1:0]} + {3'd0, xv[3:2]} + {3'd0, xv[5:4]} + {3'd0, xv[7:6]} +
		     {3'd0, xv[9:8]} + {3'd0, xv[11:10]} + {3'd0, xv[13:12]} + {3'd0, xv[15:14]};
		case (sv)
		5'd0, 5'd3, 5'd6, 5'd9, 5'd12, 5'd15, 5'd18, 5'd21, 5'd24:
			tu_mod3_16 = 2'd0;
		5'd1, 5'd4, 5'd7, 5'd10, 5'd13, 5'd16, 5'd19, 5'd22:
			tu_mod3_16 = 2'd1;
		default:
			tu_mod3_16 = 2'd2;
		endcase
	end
endfunction

/* Exact v mod b (0..11) for v in 0..16395, b in {1, 2, 4, 5, 6, 8, 10, 12} (0 DSPs) */
function [3:0] tu_mod_blk;
	input [15:0] v;
	input [3:0] b;
	reg [2:0] m5;
	reg [1:0] m3;
	begin
		m5 = tu_mod5_16((b == 4'd10) ? {1'b0, v[15:1]} : v);
		m3 = tu_mod3_16((b == 4'd12) ? {2'd0, v[15:2]} : {1'b0, v[15:1]});
		case (b)
		4'd1:    tu_mod_blk = 4'd0;
		4'd2:    tu_mod_blk = {3'd0, v[0]};
		4'd4:    tu_mod_blk = {2'd0, v[1:0]};
		4'd5:    tu_mod_blk = {1'b0, m5};
		4'd6:    tu_mod_blk = {1'b0, m3, v[0]};
		4'd8:    tu_mod_blk = {1'b0, v[2:0]};
		4'd10:   tu_mod_blk = {m5, v[0]};
		4'd12:   tu_mod_blk = {m3, v[1:0]};
		default: tu_mod_blk = {2'd0, v[1:0]};
		endcase
	end
endfunction

/* verilator lint_on UNUSED */
