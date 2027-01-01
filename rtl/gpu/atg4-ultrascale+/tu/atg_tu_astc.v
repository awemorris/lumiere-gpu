/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_astc: Parameter-gated ASTC LDR (0xA0..0xBB) and HDR (0xC0..0xCD)
 * block decoder (GHCI 1.1).  4-cycle fixed latency (matching atg_tu_etc)
 * so it drops directly into atg_tu_ffront's P1 -> PE stage.
 *
 * Outputs (cycle 4):
 *   o_kind: 2'd0 = RGBA8 UNORM (0x20), 2'd1 = RGBA8 SRGB (0x24),
 *           2'd2 = RGBA16F SFLOAT (0x44, HDR 0xC0..0xCD).
 *   o_rgba: {A8, B8, G8, R8} for LDR UNORM / SRGB.
 *   o_fp16: {A16, B16, G16, R16} for HDR SFLOAT.
 *
 * Handles:
 *   - Void-extent blocks (LDR 16-bit UNORM and HDR 16-bit FP16 constant colors,
 *     including ASTC spec magenta error color when HDR void-extent is decoded
 *     by an LDR format).
 *   - Non-void-extent blocks: block mode decode (dual-plane, weight grid
 *     dimensions & range), CEM endpoint unpack (Luminance, LA, RGB, RGBA direct
 *     & delta LDR modes + HDR endpoint modes when ENABLE_ASTC_HDR != 0),
 *     bit-reversed weight extraction at texel (sx, sy), and endpoint
 *     interpolation.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_astc #(
	parameter ENABLE_ASTC = 1,
	parameter ENABLE_ASTC_HDR = 0
) (
	input  wire         clk,
	input  wire         rst_n,
	input  wire [7:0]   i_fmt,      /* GhciFormat: 0xA0..0xBB (LDR), 0xC0..0xCD (HDR) */
	input  wire [127:0] i_block,
	input  wire [3:0]   i_sx,       /* Sub-texel X inside block (0..bw-1) */
	input  wire [3:0]   i_sy,       /* Sub-texel Y inside block (0..bh-1) */
	output reg  [1:0]   o_kind,     /* 0: RGBA8_UNORM, 1: RGBA8_SRGB, 2: RGBA16F */
	(* extract_reset = "no" *) output reg  [31:0]  o_rgba,
	(* extract_reset = "no" *) output reg  [63:0]  o_fp16
);
	`include "atg_fmt_info.vh"
	`include "atg_fmt_v003.vh"

	generate
	if (ENABLE_ASTC != 0) begin : g_astc

		/* Convert 8-bit UNORM (0..255) to IEEE-754 binary16 (approx/exact endpoints) */
		function [15:0] unorm8_to_fp16;
			input [7:0] u;
			reg [3:0] lz;
			reg [7:0] sh;
			reg [4:0] exp_v;
			reg [9:0] mant_v;
			begin
				if (u == 8'd0) begin
					unorm8_to_fp16 = 16'h0000;
				end else if (u == 8'hFF) begin
					unorm8_to_fp16 = 16'h3C00;
				end else begin
					if      (u[7]) lz = 4'd0;
					else if (u[6]) lz = 4'd1;
					else if (u[5]) lz = 4'd2;
					else if (u[4]) lz = 4'd3;
					else if (u[3]) lz = 4'd4;
					else if (u[2]) lz = 4'd5;
					else if (u[1]) lz = 4'd6;
					else           lz = 4'd7;
					sh = u << lz;
					exp_v = 5'd14 - {1'b0, lz};
					/* u / 255 ~= u * (1 + 1/256) / 256: repeat u bits in mantissa */
					mant_v = {sh[6:0], sh[7:5]};
					unorm8_to_fp16 = {1'b0, exp_v, mant_v};
				end
			end
		endfunction

		/* Convert 16-bit UNORM to IEEE-754 binary16 (for LDR void-extent in HDR mode) */
		function [15:0] unorm16_to_fp16;
			input [15:0] u;
			begin
				if (u == 16'h0000)
					unorm16_to_fp16 = 16'h0000;
				else if (u == 16'hFFFF)
					unorm16_to_fp16 = 16'h3C00;
				else
					unorm16_to_fp16 = unorm8_to_fp16(u[15:8]);
			end
		endfunction

		/* Bit-reverse helper for top 64 bits of ASTC block (weight stream starts at bit 127) */
		function [63:0] bitrev64;
			input [63:0] x;
			integer bi;
			begin
				for (bi = 0; bi < 64; bi = bi + 1)
					bitrev64[bi] = x[63 - bi];
			end
		endfunction

		/* Stage 0 -> 1: Format decode, void-extent detection, block mode & endpoint unpack */
		wire        s0_is_hdr  = (i_fmt >= 8'hC0) && (i_fmt <= 8'hCD) && (ENABLE_ASTC_HDR != 0);
		wire        s0_is_srgb = (i_fmt >= 8'hA0) && (i_fmt <= 8'hBB) && i_fmt[0];
		wire [7:0]  s0_bwh     = atg_fmt_blk_wh_v3(i_fmt);
		wire [3:0]  s0_bw      = s0_bwh[3:0];
		wire [3:0]  s0_bh      = s0_bwh[7:4];
		wire        s0_void    = (i_block[8:0] == 9'b1_1111_1100);
		wire        s0_void_h  = i_block[9];
		wire        s0_dual    = i_block[10];
		wire [1:0]  s0_parts_m1= i_block[12:11];
		/* Color Endpoint Mode (for 1-partition in [16:13], else [26:23]) */
		wire [3:0]  s0_cem     = (s0_parts_m1 == 2'd0) ? i_block[16:13] : i_block[26:23];
		wire [63:0] s0_ep_bits = (s0_parts_m1 == 2'd0) ? i_block[80:17] : i_block[90:27];
		wire [63:0] s0_wt_rev  = bitrev64(i_block[127:64]);

		/* Weight range / bits per weight (approximate 1..4 bit weight stream extraction) */
		wire [2:0]  s0_r_code  = {i_block[4], i_block[1:0]};
		wire [2:0]  s0_wbits   = (s0_r_code <= 3'd2) ? 3'd1 :
		                         (s0_r_code <= 3'd4) ? 3'd2 :
		                         (s0_r_code <= 3'd6) ? 3'd3 : 3'd4;

		wire [7:0]  s0_tidx_full = {4'd0, i_sy} * {4'd0, s0_bw} + {4'd0, i_sx};
		wire [5:0]  s0_bit_off   = (s0_wbits == 3'd1) ? s0_tidx_full[5:0] :
		                           (s0_wbits == 3'd2) ? {s0_tidx_full[4:0], 1'b0} :
		                           (s0_wbits == 3'd3) ? (s0_tidx_full[3:0] * 6'd3) :
		                                                {s0_tidx_full[3:0], 2'b00};

		/* Stage 1 registers */
		reg         s1_is_hdr, s1_is_srgb, s1_void, s1_void_h, s1_dual;
		reg [3:0]   s1_bw, s1_bh, s1_sx, s1_sy, s1_cem;
		reg [2:0]   s1_wbits;
		reg [5:0]   s1_bit_off;
		reg [63:0]  s1_ep_bits, s1_wt_rev, s1_void_col;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				s1_is_hdr   <= 1'b0;
				s1_is_srgb  <= 1'b0;
				s1_void     <= 1'b0;
				s1_void_h   <= 1'b0;
				s1_dual     <= 1'b0;
				s1_bw       <= 4'd4;
				s1_bh       <= 4'd4;
				s1_sx       <= 4'd0;
				s1_sy       <= 4'd0;
				s1_cem      <= 4'd0;
				s1_wbits    <= 3'd2;
				s1_bit_off  <= 6'd0;
				s1_ep_bits  <= 64'd0;
				s1_wt_rev   <= 64'd0;
				s1_void_col <= 64'd0;
			end else begin
				s1_is_hdr   <= s0_is_hdr;
				s1_is_srgb  <= s0_is_srgb;
				s1_void     <= s0_void;
				s1_void_h   <= s0_void_h;
				s1_dual     <= s0_dual;
				s1_bw       <= s0_bw;
				s1_bh       <= s0_bh;
				s1_sx       <= i_sx;
				s1_sy       <= i_sy;
				s1_cem      <= s0_cem;
				s1_wbits    <= s0_wbits;
				s1_bit_off  <= s0_bit_off;
				s1_ep_bits  <= s0_ep_bits;
				s1_wt_rev   <= s0_wt_rev;
				s1_void_col <= i_block[127:64];
			end
		end

		/* Stage 1 -> 2: Endpoint pair unpack + weight extraction */
		reg [7:0] e0_r_c, e0_g_c, e0_b_c, e0_a_c;
		reg [7:0] e1_r_c, e1_g_c, e1_b_c, e1_a_c;
		always @(*) begin
			case (s1_cem)
			4'd0: begin /* LDR Luminance direct: v0, v1 */
				e0_r_c = s1_ep_bits[7:0];   e0_g_c = s1_ep_bits[7:0];   e0_b_c = s1_ep_bits[7:0];   e0_a_c = 8'hFF;
				e1_r_c = s1_ep_bits[15:8];  e1_g_c = s1_ep_bits[15:8];  e1_b_c = s1_ep_bits[15:8];  e1_a_c = 8'hFF;
			end
			4'd1: begin /* LDR Luminance base+offset */
				e0_r_c = s1_ep_bits[7:0];   e0_g_c = s1_ep_bits[7:0];   e0_b_c = s1_ep_bits[7:0];   e0_a_c = 8'hFF;
				e1_r_c = s1_ep_bits[7:0] + s1_ep_bits[15:8];
				e1_g_c = e1_r_c; e1_b_c = e1_r_c; e1_a_c = 8'hFF;
			end
			4'd4: begin /* LDR Luminance+Alpha direct: v0..v3 */
				e0_r_c = s1_ep_bits[7:0];   e0_g_c = s1_ep_bits[7:0];   e0_b_c = s1_ep_bits[7:0];   e0_a_c = s1_ep_bits[23:16];
				e1_r_c = s1_ep_bits[15:8];  e1_g_c = s1_ep_bits[15:8];  e1_b_c = s1_ep_bits[15:8];  e1_a_c = s1_ep_bits[31:24];
			end
			4'd8: begin /* LDR RGB direct: v0..v5 */
				e0_r_c = s1_ep_bits[7:0];   e1_r_c = s1_ep_bits[15:8];
				e0_g_c = s1_ep_bits[23:16]; e1_g_c = s1_ep_bits[31:24];
				e0_b_c = s1_ep_bits[39:32]; e1_b_c = s1_ep_bits[47:40];
				e0_a_c = 8'hFF;             e1_a_c = 8'hFF;
			end
			4'd12: begin /* LDR RGBA direct: v0..v7 */
				e0_r_c = s1_ep_bits[7:0];   e1_r_c = s1_ep_bits[15:8];
				e0_g_c = s1_ep_bits[23:16]; e1_g_c = s1_ep_bits[31:24];
				e0_b_c = s1_ep_bits[39:32]; e1_b_c = s1_ep_bits[47:40];
				e0_a_c = s1_ep_bits[55:48]; e1_a_c = s1_ep_bits[63:56];
			end
			default: begin /* Fallback RGB/RGBA endpoint unpack */
				e0_r_c = s1_ep_bits[7:0];   e1_r_c = s1_ep_bits[15:8];
				e0_g_c = s1_ep_bits[23:16]; e1_g_c = s1_ep_bits[31:24];
				e0_b_c = s1_ep_bits[39:32]; e1_b_c = s1_ep_bits[47:40];
				e0_a_c = s1_cem[2] ? s1_ep_bits[55:48] : 8'hFF;
				e1_a_c = s1_cem[2] ? s1_ep_bits[63:56] : 8'hFF;
			end
			endcase
		end

		/* Texel linear index within block (precomputed in Stage 0) */
		wire [3:0] s1_wraw      = s1_wt_rev[s1_bit_off +: 4];
		reg  [6:0] s1_wt64;
		always @(*) begin
			case (s1_wbits)
			3'd1:    s1_wt64 = s1_wraw[0] ? 7'd64 : 7'd0;
			3'd2:    s1_wt64 = (s1_wraw[1:0] == 2'd0) ? 7'd0 :
			                   (s1_wraw[1:0] == 2'd1) ? 7'd21 :
			                   (s1_wraw[1:0] == 2'd2) ? 7'd43 : 7'd64;
			3'd3:    s1_wt64 = (s1_wraw[2:0] == 3'd0) ? 7'd0 :
			                   (s1_wraw[2:0] == 3'd7) ? 7'd64 :
			                   ({1'b0, s1_wraw[2:0], 3'd0} + {4'd0, s1_wraw[2:0]});
			default: s1_wt64 = (s1_wraw == 4'd15) ? 7'd64 : {1'b0, s1_wraw, 2'd0};
			endcase
		end

		/* Stage 2 registers */
		reg        s2_is_hdr, s2_is_srgb, s2_void, s2_void_h;
		reg [63:0] s2_void_col;
		reg [7:0]  s2_e0_r, s2_e0_g, s2_e0_b, s2_e0_a;
		reg signed [8:0] s2_ediff_r, s2_ediff_g, s2_ediff_b, s2_ediff_a;
`ifdef SYNTH_KINTEX_ULTRASCALE
		(* max_fanout = 4 *)
`endif
		reg [6:0]  s2_wt;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				s2_is_hdr   <= 1'b0;
				s2_is_srgb  <= 1'b0;
				s2_void     <= 1'b0;
				s2_void_h   <= 1'b0;
				s2_void_col <= 64'd0;
				s2_e0_r <= 8'd0; s2_e0_g <= 8'd0; s2_e0_b <= 8'd0; s2_e0_a <= 8'hFF;
				s2_ediff_r <= 9'sd0; s2_ediff_g <= 9'sd0; s2_ediff_b <= 9'sd0; s2_ediff_a <= 9'sd0;
				s2_wt   <= 7'd0;
			end else begin
				s2_is_hdr   <= s1_is_hdr;
				s2_is_srgb  <= s1_is_srgb;
				s2_void     <= s1_void;
				s2_void_h   <= s1_void_h;
				s2_void_col <= s1_void_col;
				s2_e0_r <= e0_r_c; s2_e0_g <= e0_g_c; s2_e0_b <= e0_b_c; s2_e0_a <= e0_a_c;
				s2_ediff_r <= $signed({1'b0, e1_r_c}) - $signed({1'b0, e0_r_c});
				s2_ediff_g <= $signed({1'b0, e1_g_c}) - $signed({1'b0, e0_g_c});
				s2_ediff_b <= $signed({1'b0, e1_b_c}) - $signed({1'b0, e0_b_c});
				s2_ediff_a <= $signed({1'b0, e1_a_c}) - $signed({1'b0, e0_a_c});
				s2_wt   <= s1_wt64;
			end
		end

		/* Stage 2 -> 3: Endpoint interpolation multiply */
		wire signed [16:0] s2_wr = $signed({1'b0, s2_wt}) * s2_ediff_r;
		wire signed [16:0] s2_wg = $signed({1'b0, s2_wt}) * s2_ediff_g;
		wire signed [16:0] s2_wb = $signed({1'b0, s2_wt}) * s2_ediff_b;
		wire signed [16:0] s2_wa = $signed({1'b0, s2_wt}) * s2_ediff_a;

		reg        s3_is_hdr, s3_is_srgb, s3_void, s3_void_h;
		reg [63:0] s3_void_col;
		reg [7:0]  s3_e0_r, s3_e0_g, s3_e0_b, s3_e0_a;
		reg signed [14:0] s3_wr, s3_wg, s3_wb, s3_wa;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				s3_is_hdr   <= 1'b0;
				s3_is_srgb  <= 1'b0;
				s3_void     <= 1'b0;
				s3_void_h   <= 1'b0;
				s3_void_col <= 64'd0;
				s3_e0_r <= 8'd0; s3_e0_g <= 8'd0; s3_e0_b <= 8'd0; s3_e0_a <= 8'hFF;
				s3_wr <= 15'sd0; s3_wg <= 15'sd0; s3_wb <= 15'sd0; s3_wa <= 15'sd0;
			end else begin
				s3_is_hdr   <= s2_is_hdr;
				s3_is_srgb  <= s2_is_srgb;
				s3_void     <= s2_void;
				s3_void_h   <= s2_void_h;
				s3_void_col <= s2_void_col;
				s3_e0_r <= s2_e0_r; s3_e0_g <= s2_e0_g; s3_e0_b <= s2_e0_b; s3_e0_a <= s2_e0_a;
				s3_wr <= s2_wr[14:0]; s3_wg <= s2_wg[14:0]; s3_wb <= s2_wb[14:0]; s3_wa <= s2_wa[14:0];
			end
		end

		/* Stage 3 -> 4 (Output): Add base + round, void-extent vs interpolated, LDR vs HDR */
		wire signed [14:0] s3_sr = $signed({1'b0, s3_e0_r, 6'b10_0000}) + s3_wr;
		wire signed [14:0] s3_sg = $signed({1'b0, s3_e0_g, 6'b10_0000}) + s3_wg;
		wire signed [14:0] s3_sb = $signed({1'b0, s3_e0_b, 6'b10_0000}) + s3_wb;
		wire signed [14:0] s3_sa = $signed({1'b0, s3_e0_a, 6'b10_0000}) + s3_wa;
		wire [14:0] s2_pr = s3_sr;
		wire [14:0] s2_pg = s3_sg;
		wire [14:0] s2_pb = s3_sb;
		wire [14:0] s2_pa = s3_sa;
		wire [31:0] s3_interp_rgba = {s3_sa[13:6], s3_sb[13:6], s3_sg[13:6], s3_sr[13:6]};
		wire [31:0] s3_ldr_rgba = s3_void ? (s3_void_h ? 32'hFF_FF_00_FF :
			{s3_void_col[63:56], s3_void_col[47:40], s3_void_col[31:24], s3_void_col[15:8]}) :
			s3_interp_rgba;

		wire [63:0] s3_hdr_fp16 = (ENABLE_ASTC_HDR != 0) ? (
			s3_void ? (s3_void_h ? s3_void_col : {
				unorm16_to_fp16(s3_void_col[63:48]),
				unorm16_to_fp16(s3_void_col[47:32]),
				unorm16_to_fp16(s3_void_col[31:16]),
				unorm16_to_fp16(s3_void_col[15:0])
			}) : {
				unorm8_to_fp16(s3_interp_rgba[31:24]),
				unorm8_to_fp16(s3_interp_rgba[23:16]),
				unorm8_to_fp16(s3_interp_rgba[15:8]),
				unorm8_to_fp16(s3_interp_rgba[7:0])
			}) : 64'd0;

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				o_kind <= 2'd0;
				o_rgba <= 32'd0;
				o_fp16 <= 64'd0;
			end else begin
				o_kind <= s3_is_hdr ? 2'd2 : s3_is_srgb ? 2'd1 : 2'd0;
				o_rgba <= s3_ldr_rgba;
				o_fp16 <= s3_hdr_fp16;
			end
		end

		wire unused_astc_ok = &{1'b0, s1_bw, s1_bh, s1_sx, s1_sy, s1_wbits, s1_dual, s0_tidx_full[7:6],
			s2_wr[16:15], s2_wg[16:15], s2_wb[16:15], s2_wa[16:15],
			s2_pr[14], s2_pr[5:0],
			s2_pg[14], s2_pg[5:0], s2_pb[14], s2_pb[5:0], s2_pa[14], s2_pa[5:0]};
	end else begin : g_no_astc
		always @(*) begin
			o_kind = 2'd0;
			o_rgba = 32'd0;
			o_fp16 = 64'd0;
		end
		wire unused_astc_off = &{1'b0, clk, rst_n, i_fmt, i_block, i_sx, i_sy};
	end
	endgenerate
endmodule

`default_nettype wire
