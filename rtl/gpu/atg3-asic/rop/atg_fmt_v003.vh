/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_fmt_v003.vh: GHCI 1.1 (v003) format info and FMT / FMT2 capability
 * helpers, included after atg_fmt_info.vh inside a module body.
 *
 * Extends include/atg_fmt_info.vh without modifying include/ with:
 *   - 0x73 (S8_UINT), 0x75 (D32_SFLOAT_S8_UINT)
 *   - 0xA0..0xBB (ASTC LDR UNORM/SRGB, 14 block sizes)
 *   - 0xC0..0xCD (ASTC HDR SFLOAT, 14 block sizes)
 *   - 0xD0..0xD5 (Y'CbCr 422 packed / 420 & 422 multi-planar)
 *   - GHCI 1.1 OPTIMAL.STORAGE_IMAGE, OPTIMAL.STORAGE_ATOMIC,
 *     BUFFER.UNIFORM_TEXEL_BUFFER, LINEAR >= OPTIMAL invariant
 *   - 64-bit FMT2[id] upper word [63:32] (ghci-1.1.md §3.2.5)
 */

/* verilator lint_off UNUSED */

/* Block width/height for compressed/macropixel formats: {bh[3:0], bw[3:0]} */
function [7:0] atg_fmt_blk_wh_v3;
	input [7:0] f_id;
	begin
		case (f_id)
		8'h80, 8'h81, 8'h82, 8'h83, 8'h84, 8'h85, 8'h86, 8'h87,
		8'h88, 8'h89, 8'h8A, 8'h8B, 8'h8C, 8'h8D, 8'h8E, 8'h8F,
		8'h90, 8'h91, 8'h92, 8'h93, 8'h94, 8'h95, 8'h96, 8'h97, 8'h98, 8'h99,
		8'hA0, 8'hA1, 8'hC0: atg_fmt_blk_wh_v3 = {4'd4,  4'd4};
		8'hA2, 8'hA3, 8'hC1: atg_fmt_blk_wh_v3 = {4'd4,  4'd5};
		8'hA4, 8'hA5, 8'hC2: atg_fmt_blk_wh_v3 = {4'd5,  4'd5};
		8'hA6, 8'hA7, 8'hC3: atg_fmt_blk_wh_v3 = {4'd5,  4'd6};
		8'hA8, 8'hA9, 8'hC4: atg_fmt_blk_wh_v3 = {4'd6,  4'd6};
		8'hAA, 8'hAB, 8'hC5: atg_fmt_blk_wh_v3 = {4'd5,  4'd8};
		8'hAC, 8'hAD, 8'hC6: atg_fmt_blk_wh_v3 = {4'd6,  4'd8};
		8'hAE, 8'hAF, 8'hC7: atg_fmt_blk_wh_v3 = {4'd8,  4'd8};
		8'hB0, 8'hB1, 8'hC8: atg_fmt_blk_wh_v3 = {4'd5,  4'd10};
		8'hB2, 8'hB3, 8'hC9: atg_fmt_blk_wh_v3 = {4'd6,  4'd10};
		8'hB4, 8'hB5, 8'hCA: atg_fmt_blk_wh_v3 = {4'd8,  4'd10};
		8'hB6, 8'hB7, 8'hCB: atg_fmt_blk_wh_v3 = {4'd10, 4'd10};
		8'hB8, 8'hB9, 8'hCC: atg_fmt_blk_wh_v3 = {4'd10, 4'd12};
		8'hBA, 8'hBB, 8'hCD: atg_fmt_blk_wh_v3 = {4'd12, 4'd12};
		8'hD0, 8'hD1:        atg_fmt_blk_wh_v3 = {4'd1,  4'd2};
		default:             atg_fmt_blk_wh_v3 = {4'd1,  4'd1};
		endcase
	end
endfunction

function [67:0] atg_fmt_info_v3;
	input [7:0] fi_fmt;
	begin
		case (fi_fmt)
		8'h73: /* GHCI_FMT_S8_UINT */
			atg_fmt_info_v3 = atg_fmt_i(5'd1, 3'd1, ATG_FMT_UINT, 3'b010,
				atg_fmt_c(7'd0, 6'd8), atg_fmt_c(7'd0, 6'd0),
				atg_fmt_c(7'd0, 6'd0), atg_fmt_c(7'd0, 6'd0));
		8'h75: /* GHCI_FMT_D32_SFLOAT_S8_UINT */
			atg_fmt_info_v3 = atg_fmt_i(5'd8, 3'd1, ATG_FMT_SFLOAT, 3'b011,
				atg_fmt_c(7'd0, 6'd32), atg_fmt_c(7'd32, 6'd8),
				atg_fmt_c(7'd0, 6'd0), atg_fmt_c(7'd0, 6'd0));
		/* ASTC LDR UNORM (even 0xA0..0xBA) and SRGB (odd 0xA1..0xBB): 16B/block */
		8'hA0, 8'hA2, 8'hA4, 8'hA6, 8'hA8, 8'hAA, 8'hAC,
		8'hAE, 8'hB0, 8'hB2, 8'hB4, 8'hB6, 8'hB8, 8'hBA:
			atg_fmt_info_v3 = atg_fmt_i(5'd16, 3'd4, ATG_FMT_UNORM, 3'b100,
				atg_fmt_c(7'd0, 6'd0), atg_fmt_c(7'd0, 6'd0),
				atg_fmt_c(7'd0, 6'd0), atg_fmt_c(7'd0, 6'd0));
		8'hA1, 8'hA3, 8'hA5, 8'hA7, 8'hA9, 8'hAB, 8'hAD,
		8'hAF, 8'hB1, 8'hB3, 8'hB5, 8'hB7, 8'hB9, 8'hBB:
			atg_fmt_info_v3 = atg_fmt_i(5'd16, 3'd4, ATG_FMT_SRGB, 3'b100,
				atg_fmt_c(7'd0, 6'd0), atg_fmt_c(7'd0, 6'd0),
				atg_fmt_c(7'd0, 6'd0), atg_fmt_c(7'd0, 6'd0));
		/* ASTC HDR SFLOAT (0xC0..0xCD): 16B/block */
		8'hC0, 8'hC1, 8'hC2, 8'hC3, 8'hC4, 8'hC5, 8'hC6,
		8'hC7, 8'hC8, 8'hC9, 8'hCA, 8'hCB, 8'hCC, 8'hCD:
			atg_fmt_info_v3 = atg_fmt_i(5'd16, 3'd4, ATG_FMT_SFLOAT, 3'b100,
				atg_fmt_c(7'd0, 6'd0), atg_fmt_c(7'd0, 6'd0),
				atg_fmt_c(7'd0, 6'd0), atg_fmt_c(7'd0, 6'd0));
		/* Y'CbCr packed 422 (0xD0..0xD1: 4B/2x1 macropixel) and multi-planar (0xD2..0xD5) */
		8'hD0, 8'hD1:
			atg_fmt_info_v3 = atg_fmt_i(5'd4, 3'd3, ATG_FMT_UNORM, 3'b000,
				atg_fmt_c(7'd0, 6'd8), atg_fmt_c(7'd8, 6'd8),
				atg_fmt_c(7'd16, 6'd8), atg_fmt_c(7'd24, 6'd8));
		8'hD2, 8'hD3, 8'hD4, 8'hD5:
			atg_fmt_info_v3 = atg_fmt_i(5'd1, 3'd3, ATG_FMT_UNORM, 3'b000,
				atg_fmt_c(7'd0, 6'd8), atg_fmt_c(7'd0, 6'd0),
				atg_fmt_c(7'd0, 6'd0), atg_fmt_c(7'd0, 6'd0));
		default:
			atg_fmt_info_v3 = atg_fmt_info(fi_fmt);
		endcase
	end
endfunction

/*
 * GHCI 1.1 per-format 32-bit capability word (FMT[id] / FMT2[id][31:0]).
 * Enforces LINEAR >= OPTIMAL ([17:9] >= [8:0]).
 */
function [31:0] atg_fmt_feat_v3;
	input [7:0] fi_fmt;
	input fi_etc;
	input fi_bc;
	input fi_blt;
	input fi_astc;
	input fi_astc_hdr;
	input fi_ycbcr;
	input fi_opt_stor;
	input fi_texel_buf;
	input fi_srgb;
	input fi_d16;
	input fi_d24s8;
	input fi_d32f;
	input fi_stencil;
	input fi_ghci11;
	input fi_d32s8;
	input fi_s8;
	input fi_bc6h;
	input fi_bc7;
	reg [22:0] base_f;
	reg [31:0] f;
	reg is_utb;
	reg is_astc_ldr;
	reg is_astc_h;
	reg is_ycbcr_f;
	begin
		base_f = atg_fmt_feat_caps(fi_fmt, fi_etc, fi_bc, fi_blt);
		f = {9'd0, base_f};

		is_astc_ldr = (fi_fmt >= 8'hA0 && fi_fmt <= 8'hBB);
		is_astc_h   = (fi_fmt >= 8'hC0 && fi_fmt <= 8'hCD);
		is_ycbcr_f  = (fi_fmt >= 8'hD0 && fi_fmt <= 8'hD5);

		/* Additional GHCI 1.1 formats */
		if (fi_fmt == 8'h73 && fi_ghci11 && fi_stencil && fi_s8) begin
			/* S8_UINT: Depth/Stencil attachment */
			f[4]  = 1'b1; /* OPT_DS */
			f[13] = 1'b1; /* LIN_DS */
		end else if (fi_fmt == 8'h75 && fi_ghci11 && fi_d32f && fi_stencil && fi_d32s8) begin
			/* D32_SFLOAT_S8_UINT: Point sampled + DS attachment */
			f[0]  = 1'b1; /* OPT_SAMPLED */
			f[4]  = 1'b1; /* OPT_DS */
			f[9]  = 1'b1; /* LIN_SAMPLED */
			f[13] = 1'b1; /* LIN_DS */
		end else if (is_astc_ldr && fi_ghci11 && fi_astc) begin
			/* ASTC LDR: SAMPLED | FILTER_LINEAR */
			f[0]  = 1'b1;
			f[1]  = 1'b1;
			f[9]  = 1'b1;
			f[10] = 1'b1;
		end else if (is_astc_h && fi_ghci11 && fi_astc && fi_astc_hdr) begin
			/* ASTC HDR: SAMPLED | FILTER_LINEAR */
			f[0]  = 1'b1;
			f[1]  = 1'b1;
			f[9]  = 1'b1;
			f[10] = 1'b1;
		end else if (is_ycbcr_f && fi_ghci11 && fi_ycbcr) begin
			/* Y'CbCr: SAMPLED */
			f[0]  = 1'b1;
			f[9]  = 1'b1;
		end

		/* Depth format enables */
		if (fi_fmt == 8'h70 && !fi_d16) f = 32'd0;
		if ((fi_fmt == 8'h71 || fi_fmt == 8'h74) && !fi_d24s8) f = 32'd0;
		if (fi_fmt == 8'h72 && !fi_d32f) f = 32'd0;

		/* sRGB gate */
		if ((fi_fmt == 8'h24 || fi_fmt == 8'h2C) && !fi_srgb) f = 32'd0;

		/* BC6H and BC7 have their own options on top of BC: their decoders
		 * are not complete. */
		if ((fi_fmt == 8'h8C || fi_fmt == 8'h8D) && !(fi_bc && fi_bc6h)) f = 32'd0;
		if ((fi_fmt == 8'h8E || fi_fmt == 8'h8F) && !(fi_bc && fi_bc7)) f = 32'd0;

		/* GHCI 1.1: OPTIMAL.STORAGE_IMAGE ([8]) & OPTIMAL.STORAGE_ATOMIC ([5])
		 * Mirror LINEAR storage bits ([17], [14]) when fi_opt_stor && fi_ghci11.
		 * R32G32B32_* (0x62..0x64) already have [17]=0, [14]=0 in base_f. */
		if (fi_ghci11 && fi_opt_stor) begin
			f[8] = f[17]; /* OPTIMAL_STORAGE_IMAGE */
			f[5] = f[14]; /* OPTIMAL_STORAGE_ATOMIC */
		end else begin
			f[8] = 1'b0;
			f[5] = 1'b0;
		end

		/* GHCI 1.1: BUFFER.UNIFORM_TEXEL_BUFFER ([18]) per ghci-1.1.md §8.5.1 */
		is_utb = 1'b0;
		case (fi_fmt)
		8'h04, 8'h05, 8'h06,
		8'h10, 8'h11, 8'h12, 8'h13,
		8'h18, 8'h19, 8'h1A, 8'h1B,
		8'h20, 8'h21, 8'h22, 8'h23, 8'h28,
		8'h32, 8'h33, 8'h34,
		8'h3A, 8'h3B, 8'h3C,
		8'h42, 8'h43, 8'h44,
		8'h52, 8'h53, 8'h54,
		8'h5A, 8'h5B, 8'h5C,
		8'h6A, 8'h6B, 8'h6C:
			is_utb = 1'b1;
		default:
			is_utb = 1'b0;
		endcase
		if (fi_ghci11 && fi_texel_buf && is_utb && f[0])
			f[18] = 1'b1;
		else
			f[18] = 1'b0;

		/* Enforce LINEAR >= OPTIMAL ([17:9] >= [8:0]) */
		f[17:9] = f[17:9] | f[8:0];

		atg_fmt_feat_v3 = f;
	end
endfunction

/*
 * GHCI 1.1 FMT2[id] upper 32 bits ([63:32], ghci-1.1.md §3.2.5):
 *   [11:0]  (FMT2[43:32]) OPTIMAL extended bits:
 *     [0]  OPT_TRANSFER_SRC
 *     [1]  OPT_TRANSFER_DST
 *     [2]  OPT_SAMPLED_FILTER_MINMAX
 *     [3]  OPT_SAMPLED_DEPTH_COMPARE
 *     [4]  OPT_STORAGE_READ_WITHOUT_FORMAT
 *     [5]  OPT_STORAGE_WRITE_WITHOUT_FORMAT
 *     [6]  OPT_MIDPOINT_CHROMA_SAMPLES
 *     [7]  OPT_COSITED_CHROMA_SAMPLES
 *     [8]  OPT_SAMPLED_YCBCR_LINEAR
 *     [9]  OPT_DISJOINT
 *     [11:10] Reserved (0)
 *   [23:12] (FMT2[55:44]) LINEAR extended bits (mirrors OPTIMAL; LINEAR >= OPTIMAL)
 *   [27:24] (FMT2[59:56]) BUFFER extended bits:
 *     [24] BUF_STORAGE_READ_WITHOUT_FORMAT
 *     [25] BUF_STORAGE_WRITE_WITHOUT_FORMAT
 *     [27:26] Reserved (0)
 *   [31:28] Reserved (0)
 */
function [31:0] atg_fmt_feat2_hi_v3;
	input [7:0]  fi_fmt;
	input [31:0] fi_lo;
	input fi_blt;
	input fi_minmax;
	input fi_ycbcr;
	reg [11:0] opt_ext;
	reg [11:0] lin_ext;
	reg [3:0]  buf_ext;
	reg is_depth;
	reg is_ycbcr_f;
	reg is_ycbcr_mp;
	reg any_opt;
	reg any_lin;
	begin
		opt_ext = 12'd0;
		lin_ext = 12'd0;
		buf_ext = 4'd0;

		is_depth    = (fi_fmt == 8'h70 || fi_fmt == 8'h71 || fi_fmt == 8'h72 ||
		               fi_fmt == 8'h74 || fi_fmt == 8'h75);
		is_ycbcr_f  = (fi_fmt >= 8'hD0 && fi_fmt <= 8'hD5);
		is_ycbcr_mp = (fi_fmt >= 8'hD2 && fi_fmt <= 8'hD5);

		any_opt = |fi_lo[8:0];
		any_lin = |fi_lo[17:9];

		/* OPTIMAL extended bits */
		opt_ext[0] = fi_blt && any_opt;                        /* OPT_TRANSFER_SRC */
		opt_ext[1] = fi_blt && any_opt;                        /* OPT_TRANSFER_DST */
		opt_ext[2] = fi_minmax && fi_lo[0] && fi_lo[1] && !is_ycbcr_f; /* OPT_SAMPLED_FILTER_MINMAX */
		opt_ext[3] = fi_lo[0] && is_depth;                     /* OPT_SAMPLED_DEPTH_COMPARE */
		opt_ext[4] = fi_lo[8];                                 /* OPT_STORAGE_READ_WITHOUT_FORMAT */
		opt_ext[5] = fi_lo[8];                                 /* OPT_STORAGE_WRITE_WITHOUT_FORMAT */
		if (fi_ycbcr && is_ycbcr_f && fi_lo[0]) begin
			opt_ext[6] = 1'b1;                                 /* OPT_MIDPOINT_CHROMA_SAMPLES */
			opt_ext[7] = 1'b1;                                 /* OPT_COSITED_CHROMA_SAMPLES */
			opt_ext[8] = 1'b1;                                 /* OPT_SAMPLED_YCBCR_LINEAR */
			opt_ext[9] = is_ycbcr_mp;                          /* OPT_DISJOINT */
		end

		/* LINEAR extended bits (LINEAR >= OPTIMAL) */
		lin_ext[0] = fi_blt && any_lin;
		lin_ext[1] = fi_blt && any_lin;
		lin_ext[2] = fi_minmax && fi_lo[9] && fi_lo[10] && !is_ycbcr_f;
		lin_ext[3] = fi_lo[9] && is_depth;
		lin_ext[4] = fi_lo[17];
		lin_ext[5] = fi_lo[17];
		if (fi_ycbcr && is_ycbcr_f && fi_lo[9]) begin
			lin_ext[6] = 1'b1;
			lin_ext[7] = 1'b1;
			lin_ext[8] = 1'b1;
			lin_ext[9] = is_ycbcr_mp;
		end
		lin_ext = lin_ext | opt_ext;

		/* BUFFER extended bits */
		buf_ext[0] = fi_lo[19]; /* BUF_STORAGE_READ_WITHOUT_FORMAT */
		buf_ext[1] = fi_lo[19]; /* BUF_STORAGE_WRITE_WITHOUT_FORMAT */

		atg_fmt_feat2_hi_v3 = {4'd0, buf_ext, lin_ext, opt_ext};
	end
endfunction

/* verilator lint_on UNUSED */
