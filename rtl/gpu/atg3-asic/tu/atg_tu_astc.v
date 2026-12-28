/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_astc: Parameter-gated ASTC LDR (0xA0..0xBB) and HDR (0xC0..0xCD)
 * block decoder (GHCI 1.1) — ASIC 5nm 1.5 GHz implementation.
 *
 * 9-cycle fixed latency (aligned directly into atg_tu_ffront P0 -> PE=9):
 *   Stage 0 -> 1: Format/header decode + 3:2 CSA for tidx=(sy*bw+sx) (depth <= 9)
 *   Stage 1 -> 2: 6b am_add for tidx, endpoint select (s1_ep), void 1-hot pre-decode
 *   Stage 2 -> 3: Weight offset off=(tidx*wbits)[5:0] + replicated FFs, CEM=1 8b am_add,
 *                 void unorm16->fp16 mux
 *   Stage 3 -> 4: Banked 64 -> 4 weight extraction, endpoint CEM unpack
 *   Stage 4 -> 5: Final 4 -> 1 weight select + wt64 LUT
 *   Stage 5 -> 6: Interpolation CSA level 1 (w?e1:e0 + 2x 4:2 compressors, depth <= 8)
 *   Stage 6 -> 7: Interpolation CSA level 2 (1x 4:2 compressor, depth <= 6)
 *   Stage 7 -> 8: 14-bit am_add final sum + w==64 mux -> 8-bit interpolated RGBA
 *   Stage 8 -> 9: Parallel 1-hot LDR RGBA8 -> HDR FP16 + void-extent mux -> outputs
 *
 * Zero bare arithmetic, <= 12 cmos3 depth, fanout <= 16, zero feedthrough,
 * zero unmapped memories, zero Verilator warnings.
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
	output wire [31:0]  o_rgba,
	output wire [63:0]  o_fp16
);
	generate
	if (ENABLE_ASTC != 0) begin : g_astc

		/* Parallel 1-hot priority encoder for 8-bit UNORM */
		function [7:0] u8_onehot;
			input [7:0] u;
			reg hi_nz;
			begin
				hi_nz = |u[7:4];
				u8_onehot[7] = u[7];
				u8_onehot[6] = !u[7] && u[6];
				u8_onehot[5] = !(u[7] || u[6]) && u[5];
				u8_onehot[4] = !(u[7] || u[6] || u[5]) && u[4];
				u8_onehot[3] = !hi_nz && u[3];
				u8_onehot[2] = !hi_nz && !u[3] && u[2];
				u8_onehot[1] = !hi_nz && !(u[3] || u[2]) && u[1];
				u8_onehot[0] = !hi_nz && !(u[3] || u[2] || u[1]) && u[0];
			end
		endfunction

		/* 1-hot 8-bit UNORM -> IEEE-754 binary16 given precomputed 1-hot vector p */
		function [15:0] u8_oh_to_fp16;
			input [7:0] u;
			input [7:0] p;
			input       is_zero;
			input       is_one;
			reg [7:0] sh;
			reg [4:0] exp_v;
			reg [4:0] exp_out;
			reg [9:0] mant_out;
			reg       zo_lo, zo_hi;
			begin
				sh = ({8{p[7]}} & u) |
				     ({8{p[6]}} & {u[6:0], 1'b0}) |
				     ({8{p[5]}} & {u[5:0], 2'b0}) |
				     ({8{p[4]}} & {u[4:0], 3'b0}) |
				     ({8{p[3]}} & {u[3:0], 4'b0}) |
				     ({8{p[2]}} & {u[2:0], 5'b0}) |
				     ({8{p[1]}} & {u[1:0], 6'b0}) |
				     ({8{p[0]}} & {u[0],   7'b0});
				exp_v = ({5{p[7]}} & 5'd14) |
				        ({5{p[6]}} & 5'd13) |
				        ({5{p[5]}} & 5'd12) |
				        ({5{p[4]}} & 5'd11) |
				        ({5{p[3]}} & 5'd10) |
				        ({5{p[2]}} & 5'd9)  |
				        ({5{p[1]}} & 5'd8)  |
				        ({5{p[0]}} & 5'd7);
				exp_out  = is_zero ? 5'd0 : is_one ? 5'd15 : exp_v;
				zo_lo = is_zero || is_one;
				zo_hi = is_zero || is_one;
				mant_out[4:0] = zo_lo ? 5'd0 : {sh[1:0], sh[7:5]};
				mant_out[9:5] = zo_hi ? 5'd0 : sh[6:2];
				u8_oh_to_fp16 = {1'b0, exp_out, mant_out};
			end
		endfunction

		function [63:0] bitrev64;
			input [63:0] x;
			integer bi;
			begin
				for (bi = 0; bi < 64; bi = bi + 1)
					bitrev64[bi] = x[63 - bi];
			end
		endfunction

		function [6:0] wt3_lut;
			input [2:0] w3;
			begin
				case (w3)
				3'd0: wt3_lut = 7'd0;
				3'd1: wt3_lut = 7'd9;
				3'd2: wt3_lut = 7'd18;
				3'd3: wt3_lut = 7'd27;
				3'd4: wt3_lut = 7'd36;
				3'd5: wt3_lut = 7'd45;
				3'd6: wt3_lut = 7'd54;
				default: wt3_lut = 7'd64;
				endcase
			end
		endfunction

		/* Reset fanout tree (<= 16 FFs per leaf) */
		(* keep = "true" *) wire rst_inv = !rst_n;
		(* keep = "true" *) wire [1:0] rst_l1 = ~{2{rst_inv}};
		(* keep = "true" *) wire [7:0] rst_o0 = ~{8{rst_l1[0]}};
		(* keep = "true" *) wire [3:0] rst_o1 = ~{4{rst_l1[1]}};

		/* ----------------------------------------------------------------- */
		/* Stage 0 -> 1: Direct block-width decode + header capture (d <= 8) */
		/* ----------------------------------------------------------------- */
		wire        s0_void    = (i_block[8:0] == 9'b1_1111_1100);
		wire        s0_void_h  = i_block[9];
		wire        s0_p0z     = (i_block[12:11] == 2'd0);
		wire [3:0]  s0_cem     = s0_p0z ? i_block[16:13] : i_block[26:23];
		wire [63:0] s0_wt_rev  = bitrev64(i_block[127:64]);
		wire [2:0]  s0_r_code  = {i_block[4], i_block[1:0]};
		wire [2:0]  s0_wbits   = (s0_r_code <= 3'd2) ? 3'd1 :
		                         (s0_r_code <= 3'd4) ? 3'd2 :
		                         (s0_r_code <= 3'd6) ? 3'd3 : 3'd4;
		/* Direct single-level decode from s0_aidx -> s0_ma, s0_mb (depth <= 7, FO(i_fmt) <= 10) */
		wire [3:0]  s0_a       = i_fmt[6] ? i_fmt[3:0] : i_fmt[4:1];
		wire        s0_bw8     = s0_a[3] || (s0_a[2] && (s0_a[1] || s0_a[0]));
		wire        s0_mb_x1   = !s0_a[3] && !s0_a[2] && (s0_a[1] ^ s0_a[0]);
		wire        s0_mb_x2   = (!s0_a[3] && ((!s0_a[2] && s0_a[1] && s0_a[0]) || (s0_a[2] && !s0_a[1] && !s0_a[0]))) ||
		                         (s0_a[3] && !s0_a[2]);
		wire        s0_mb_x4   = s0_a[3] && s0_a[2] && !s0_a[1];
		wire [5:0]  s0_ma      = s0_bw8 ? {i_sy[2:0], 3'b000} : {i_sy[3:0], 2'b00};
		wire [5:0]  s0_mb      = ({6{s0_mb_x1}} & {2'b00, i_sy}) |
		                         ({6{s0_mb_x2}} & {1'b0, i_sy, 1'b0}) |
		                         ({6{s0_mb_x4}} & {i_sy, 2'b00});

		(* extract_reset = "no" *) reg [7:0]  s1_fmt;
		(* extract_reset = "no" *) reg        s1_void, s1_void_h;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [7:0] s1_p0z;
		(* extract_reset = "no" *) reg [3:0]  s1_cem;
		(* extract_reset = "no" *) reg [2:0]  s1_wbits;
		(* extract_reset = "no" *) reg [5:0]  s1_ma, s1_mb;
		(* extract_reset = "no" *) reg [3:0]  s1_sx;
		(* extract_reset = "no" *) reg [73:0] s1_blk_ep;
		(* extract_reset = "no" *) reg [63:0] s1_wt_rev, s1_void_col;
		always @(posedge clk) begin
			s1_fmt      <= i_fmt;
			s1_void     <= s0_void;
			s1_void_h   <= s0_void_h;
			s1_p0z      <= {8{s0_p0z}};
			s1_cem      <= s0_cem;
			s1_wbits    <= s0_wbits;
			s1_ma       <= s0_ma;
			s1_mb       <= s0_mb;
			s1_sx       <= i_sx;
			s1_blk_ep   <= i_block[90:17];
			s1_wt_rev   <= s0_wt_rev;
			s1_void_col <= i_block[127:64];
		end

		/* ----------------------------------------------------------------- */
		/* Stage 1 -> 2: 3:2 CSA + 6b am_add tidx, s1_ep mux, void pre-dec   */
		/* ----------------------------------------------------------------- */
		wire        s1_is_hdr  = (s1_fmt >= 8'hC0) && (s1_fmt <= 8'hCD) && (ENABLE_ASTC_HDR != 0);
		wire        s1_is_srgb = (s1_fmt >= 8'hA0) && (s1_fmt <= 8'hBB) && s1_fmt[0];

		wire [5:0]  s1_mc    = {2'b00, s1_sx};
		wire [5:0]  s1_cs_s  = s1_ma ^ s1_mb ^ s1_mc;
		wire [5:0]  s1_cs_cr = (s1_ma & s1_mb) | (s1_ma & s1_mc) | (s1_mb & s1_mc);
		wire [5:0]  s1_tidx;
		wire        s1_tidx_co_u;
		am_add #(.W(6)) u_tidx (.a(s1_cs_s), .b({s1_cs_cr[4:0], 1'b0}), .ci(1'b0), .s(s1_tidx), .co(s1_tidx_co_u));

		wire [63:0] s1_ep;
		genvar ge;
		for (ge = 0; ge < 8; ge = ge + 1) begin : g_ep_sel
			assign s1_ep[ge*8 +: 8] = s1_p0z[ge] ? s1_blk_ep[ge*8 +: 8] : s1_blk_ep[10 + ge*8 +: 8];
		end

		wire [7:0] s1_v_oh [0:3];
		wire [3:0] s1_v_zero, s1_v_one;
		genvar gv;
		for (gv = 0; gv < 4; gv = gv + 1) begin : g_v_pre
			if (ENABLE_ASTC_HDR != 0) begin : g_vhp
				wire [7:0] vc_hi = s1_void_col[gv*16+8 +: 8];
				assign s1_v_oh[gv]   = u8_onehot(vc_hi);
				assign s1_v_zero[gv] = (vc_hi == 8'h00);
				assign s1_v_one[gv]  = (vc_hi == 8'hFF);
			end else begin : g_vnp
				assign s1_v_oh[gv]   = 8'd0;
				assign s1_v_zero[gv] = 1'b0;
				assign s1_v_one[gv]  = 1'b0;
			end
		end

		(* extract_reset = "no" *) reg        s2_is_hdr, s2_is_srgb, s2_void;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [8:0] s2_void_h;
		(* extract_reset = "no" *) reg [3:0]  s2_cem;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [2:0] s2_wbits_a, s2_wbits_b;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [2:0] s2_wbits_lo [0:3];
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [1:0] s2_tidx_lo  [0:3];
		(* extract_reset = "no" *) reg [5:0]  s2_tidx;
		(* extract_reset = "no" *) reg [63:0] s2_ep, s2_wt_rev, s2_void_col;
		(* extract_reset = "no" *) reg [7:0]  s2_v_oh [0:3];
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [3:0] s2_v_zero_a, s2_v_zero_b;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [3:0] s2_v_one_a,  s2_v_one_b;
		integer ri;
		always @(posedge clk) begin
			s2_is_hdr   <= s1_is_hdr;
			s2_is_srgb  <= s1_is_srgb;
			s2_void     <= s1_void;
			s2_void_h   <= {9{s1_void_h}};
			s2_cem      <= s1_cem;
			s2_wbits_a  <= s1_wbits;
			s2_wbits_b  <= s1_wbits;
			for (ri = 0; ri < 4; ri = ri + 1) begin
				s2_wbits_lo[ri] <= s1_wbits;
				s2_tidx_lo[ri]  <= s1_tidx[1:0];
			end
			s2_tidx     <= s1_tidx;
			s2_ep       <= s1_ep;
			s2_wt_rev   <= s1_wt_rev;
			s2_void_col <= s1_void_col;
			for (ri = 0; ri < 4; ri = ri + 1)
				s2_v_oh[ri] <= s1_v_oh[ri];
			s2_v_zero_a <= s1_v_zero; s2_v_zero_b <= s1_v_zero;
			s2_v_one_a  <= s1_v_one;  s2_v_one_b  <= s1_v_one;
		end

		/* ----------------------------------------------------------------- */
		/* Stage 2 -> 3: Weight offset + CEM1 8b add + void FP16 mux         */
		/* ----------------------------------------------------------------- */
		wire [5:0] s2_tidx_x3;
		wire       s2_m3_co_u;
		am_add #(.W(6)) u_m3 (.a({2'b00, s2_tidx[3:0]}), .b({1'b0, s2_tidx[3:0], 1'b0}), .ci(1'b0), .s(s2_tidx_x3), .co(s2_m3_co_u));
		wire [2:0] s2_off_lo3 = (s2_wbits_a == 3'd1) ? s2_tidx[2:0] :
		                        (s2_wbits_a == 3'd2) ? {s2_tidx[1:0], 1'b0} :
		                        (s2_wbits_a == 3'd3) ? s2_tidx_x3[2:0] :
		                                               {s2_tidx[0], 2'b00};
		wire [2:0] s2_off_hi3 = (s2_wbits_b == 3'd1) ? s2_tidx[5:3] :
		                        (s2_wbits_b == 3'd2) ? s2_tidx[4:2] :
		                        (s2_wbits_b == 3'd3) ? s2_tidx_x3[5:3] :
		                                               s2_tidx[3:1];
		wire [5:0] s2_off = {s2_off_hi3, s2_off_lo3};
		/* 4 independent copies of s2_off[1:0] driven from dont_touch FFs (FO = 8 each!) */
		wire [1:0] s2_off_lo_rep [0:3];
		genvar go2;
		for (go2 = 0; go2 < 4; go2 = go2 + 1) begin : g_off_lo_rep
			wire [1:0] tl = s2_tidx_lo[go2];
			wire [2:0] wb = s2_wbits_lo[go2];
			assign s2_off_lo_rep[go2] =
				(wb == 3'd1) ? tl :
				(wb == 3'd2) ? {tl[0], 1'b0} :
				(wb == 3'd3) ? {tl[1] ^ tl[0], tl[0]} : 2'b00;
		end

		wire [7:0] s2_cem1_sum;
		wire       s2_cem1_co_u;
		am_add #(.W(8)) u_cem1 (.a(s2_ep[7:0]), .b(s2_ep[15:8]), .ci(1'b0), .s(s2_cem1_sum), .co(s2_cem1_co_u));

		wire [63:0] s2_void_fp16_w;
		for (gv = 0; gv < 4; gv = gv + 1) begin : g_vfp
			if (ENABLE_ASTC_HDR != 0) begin : g_vh
				wire [15:0] u16_fp_lo = u8_oh_to_fp16(s2_void_col[gv*16+8 +: 8], s2_v_oh[gv], s2_v_zero_a[gv], s2_v_one_a[gv]);
				wire [15:0] u16_fp_hi = u8_oh_to_fp16(s2_void_col[gv*16+8 +: 8], s2_v_oh[gv], s2_v_zero_b[gv], s2_v_one_b[gv]);
				assign s2_void_fp16_w[gv*16 + 0 +: 8] = s2_void_h[gv*2 + 0] ? s2_void_col[gv*16 + 0 +: 8] : u16_fp_lo[7:0];
				assign s2_void_fp16_w[gv*16 + 8 +: 8] = s2_void_h[gv*2 + 1] ? s2_void_col[gv*16 + 8 +: 8] : u16_fp_hi[15:8];
				wire unused_u16_fp = &{1'b0, u16_fp_lo[15:8], u16_fp_hi[7:0]};
			end else begin : g_vn
				assign s2_void_fp16_w[gv*16 +: 16] = 16'd0;
			end
		end

		(* extract_reset = "no" *) reg        s3_is_hdr, s3_is_srgb, s3_void, s3_void_h;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [3:0] s3_cem_r, s3_cem_g0, s3_cem_g1, s3_cem_b0, s3_cem_b1, s3_cem_a0, s3_cem_a1;
		(* extract_reset = "no" *) reg [2:0]  s3_wbits;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [1:0] s3_off_lo  [0:31];
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [1:0] s3_off_mid [0:3];
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [1:0] s3_off_hi  [0:3];
		(* extract_reset = "no" *) reg [63:0] s3_ep, s3_wt_rev;
		(* extract_reset = "no" *) reg [7:0]  s3_cem1_sum;
		(* extract_reset = "no" *) reg [31:0] s3_void_ldr;
		(* extract_reset = "no" *) reg [63:0] s3_void_hdr;
		always @(posedge clk) begin
			s3_is_hdr   <= s2_is_hdr;
			s3_is_srgb  <= s2_is_srgb;
			s3_void     <= s2_void;
			s3_void_h   <= s2_void_h[8];
			s3_cem_r    <= s2_cem;
			s3_cem_g0   <= s2_cem; s3_cem_g1 <= s2_cem;
			s3_cem_b0   <= s2_cem; s3_cem_b1 <= s2_cem;
			s3_cem_a0   <= s2_cem; s3_cem_a1 <= s2_cem;
			s3_wbits    <= s2_wbits_a;
			for (ri = 0; ri < 8; ri = ri + 1) begin
				s3_off_lo[ri]      <= s2_off_lo_rep[0];
				s3_off_lo[ri + 8]  <= s2_off_lo_rep[1];
				s3_off_lo[ri + 16] <= s2_off_lo_rep[2];
				s3_off_lo[ri + 24] <= s2_off_lo_rep[3];
			end
			for (ri = 0; ri < 4; ri = ri + 1) begin
				s3_off_mid[ri] <= s2_off[3:2];
				s3_off_hi[ri]  <= s2_off[5:4];
			end
			s3_ep       <= s2_ep;
			s3_cem1_sum <= s2_cem1_sum;
			s3_wt_rev   <= s2_wt_rev;
			s3_void_ldr <= {s2_void_col[63:56], s2_void_col[47:40], s2_void_col[31:24], s2_void_col[15:8]};
			s3_void_hdr <= s2_void_fp16_w;
		end

		/* ----------------------------------------------------------------- */
		/* Stage 3 -> 4: Banked 64 -> 4 weight extract + endpoint CEM unpack */
		/* ----------------------------------------------------------------- */
		reg [7:0] e0_r_c, e0_g_c, e0_b_c, e0_a_c;
		reg [7:0] e1_r_c, e1_g_c, e1_b_c, e1_a_c;
		always @(*) begin
			e0_r_c = s3_ep[7:0];
			e1_r_c = (s3_cem_r == 4'd1) ? s3_cem1_sum : s3_ep[15:8];
			case (s3_cem_g0)
			4'd0, 4'd1, 4'd4: e0_g_c = s3_ep[7:0];
			default:          e0_g_c = s3_ep[23:16];
			endcase
			case (s3_cem_g1)
			4'd0, 4'd4: e1_g_c = s3_ep[15:8];
			4'd1:       e1_g_c = s3_cem1_sum;
			default:    e1_g_c = s3_ep[31:24];
			endcase
			case (s3_cem_b0)
			4'd0, 4'd1, 4'd4: e0_b_c = s3_ep[7:0];
			default:          e0_b_c = s3_ep[39:32];
			endcase
			case (s3_cem_b1)
			4'd0, 4'd4: e1_b_c = s3_ep[15:8];
			4'd1:       e1_b_c = s3_cem1_sum;
			default:    e1_b_c = s3_ep[47:40];
			endcase
			case (s3_cem_a0)
			4'd0, 4'd1, 4'd8: e0_a_c = 8'hFF;
			4'd4:             e0_a_c = s3_ep[23:16];
			4'd12:            e0_a_c = s3_ep[55:48];
			default:          e0_a_c = s3_cem_a0[2] ? s3_ep[55:48] : 8'hFF;
			endcase
			case (s3_cem_a1)
			4'd0, 4'd1, 4'd8: e1_a_c = 8'hFF;
			4'd4:             e1_a_c = s3_ep[31:24];
			4'd12:            e1_a_c = s3_ep[63:56];
			default:          e1_a_c = s3_cem_a1[2] ? s3_ep[63:56] : 8'hFF;
			endcase
		end

		wire [66:0] s3_wt_pad = {3'd0, s3_wt_rev};
		wire [3:0]  s3_wt4 [0:3];
		genvar gwb, gq;
		for (gwb = 0; gwb < 4; gwb = gwb + 1) begin : g_wt_64to4
			wire [63:0] wt_sh = s3_wt_pad[gwb +: 64];
			wire [15:0] l1_w;
			for (gq = 0; gq < 16; gq = gq + 1) begin : g_l1
				wire [1:0] olo = s3_off_lo[gwb * 8 + (gq / 2)];
				assign l1_w[gq] = olo[1] ? (olo[0] ? wt_sh[gq*4+3] : wt_sh[gq*4+2]) :
				                           (olo[0] ? wt_sh[gq*4+1] : wt_sh[gq*4+0]);
			end
			for (gq = 0; gq < 4; gq = gq + 1) begin : g_l2
				wire [1:0] omid = s3_off_mid[gwb];
				assign s3_wt4[gwb][gq] = omid[1] ? (omid[0] ? l1_w[gq*4+3] : l1_w[gq*4+2]) :
				                                   (omid[0] ? l1_w[gq*4+1] : l1_w[gq*4+0]);
			end
		end

		(* extract_reset = "no" *) reg        s4_is_hdr, s4_is_srgb, s4_void, s4_void_h;
		(* extract_reset = "no" *) reg [2:0]  s4_wbits;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [1:0] s4_off_hi [0:3];
		(* extract_reset = "no" *) reg [3:0]  s4_wt4 [0:3];
		(* extract_reset = "no" *) reg [31:0] s4_void_ldr;
		(* extract_reset = "no" *) reg [63:0] s4_void_hdr;
		(* extract_reset = "no" *) reg [7:0]  s4_e0 [0:3];
		(* extract_reset = "no" *) reg [7:0]  s4_e1 [0:3];
		always @(posedge clk) begin
			s4_is_hdr   <= s3_is_hdr;
			s4_is_srgb  <= s3_is_srgb;
			s4_void     <= s3_void;
			s4_void_h   <= s3_void_h;
			s4_wbits    <= s3_wbits;
			s4_void_ldr <= s3_void_ldr;
			s4_void_hdr <= s3_void_hdr;
			for (ri = 0; ri < 4; ri = ri + 1) begin
				s4_off_hi[ri] <= s3_off_hi[ri];
				s4_wt4[ri]    <= s3_wt4[ri];
			end
			s4_e0[0] <= e0_r_c; s4_e0[1] <= e0_g_c; s4_e0[2] <= e0_b_c; s4_e0[3] <= e0_a_c;
			s4_e1[0] <= e1_r_c; s4_e1[1] <= e1_g_c; s4_e1[2] <= e1_b_c; s4_e1[3] <= e1_a_c;
		end

		/* ----------------------------------------------------------------- */
		/* Stage 4 -> 5: Final 4 -> 1 weight select + wt64 LUT (depth <= 9)  */
		/* ----------------------------------------------------------------- */
		wire [3:0] s4_wraw;
		for (gwb = 0; gwb < 4; gwb = gwb + 1) begin : g_wt_4to1
			wire [1:0] ohi = s4_off_hi[gwb];
			assign s4_wraw[gwb] = ohi[1] ? (ohi[0] ? s4_wt4[gwb][3] : s4_wt4[gwb][2]) :
			                               (ohi[0] ? s4_wt4[gwb][1] : s4_wt4[gwb][0]);
		end
		reg [6:0] s4_wt64;
		always @(*) begin
			case (s4_wbits)
			3'd1:    s4_wt64 = s4_wraw[0] ? 7'd64 : 7'd0;
			3'd2:    s4_wt64 = (s4_wraw[1:0] == 2'd0) ? 7'd0 :
			                   (s4_wraw[1:0] == 2'd1) ? 7'd21 :
			                   (s4_wraw[1:0] == 2'd2) ? 7'd43 : 7'd64;
			3'd3:    s4_wt64 = wt3_lut(s4_wraw[2:0]);
			default: s4_wt64 = (s4_wraw == 4'd15) ? 7'd64 : {1'b0, s4_wraw, 2'd0};
			endcase
		end

		(* extract_reset = "no" *) reg        s5_is_hdr, s5_is_srgb, s5_void, s5_void_h;
		(* extract_reset = "no" *) reg [31:0] s5_void_ldr;
		(* extract_reset = "no" *) reg [63:0] s5_void_hdr;
		/* Replicated e0/e1 per half-CSA -> FO <= 8 on every bit! */
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [7:0] s5_e0_a [0:3], s5_e0_b [0:3];
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [7:0] s5_e1_a [0:3], s5_e1_b [0:3];
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [6:0] s5_wt [0:3];
		always @(posedge clk) begin
			s5_is_hdr   <= s4_is_hdr;
			s5_is_srgb  <= s4_is_srgb;
			s5_void     <= s4_void;
			s5_void_h   <= s4_void_h;
			s5_void_ldr <= s4_void_ldr;
			s5_void_hdr <= s4_void_hdr;
			for (ri = 0; ri < 4; ri = ri + 1) begin
				s5_e0_a[ri] <= s4_e0[ri]; s5_e0_b[ri] <= s4_e0[ri];
				s5_e1_a[ri] <= s4_e1[ri]; s5_e1_b[ri] <= s4_e1[ri];
				s5_wt[ri]   <= s4_wt64;
			end
		end

		/* ----------------------------------------------------------------- */
		/* Stage 5 -> 6: Interpolation CSA level 1 (depth <= 8, FO <= 10)    */
		/* ----------------------------------------------------------------- */
		wire [13:0] s5_l1_0 [0:3], s5_l1_1 [0:3], s5_l1_2 [0:3], s5_l1_3 [0:3];
		genvar gc;
		for (gc = 0; gc < 4; gc = gc + 1) begin : g_csa_l1
			wire [7:0]  e0a = s5_e0_a[gc]; wire [7:0] e0b = s5_e0_b[gc];
			wire [7:0]  e1a = s5_e1_a[gc]; wire [7:0] e1b = s5_e1_b[gc];
			wire [5:0]  w   = s5_wt[gc][5:0];
			wire [13:0] r0 = {6'd0, w[0] ? e1a : e0a};
			wire [13:0] r1 = {5'd0, w[1] ? e1a : e0a, 1'd0};
			wire [13:0] r2 = {4'd0, w[2] ? e1a : e0a, 2'd0};
			wire [13:0] r3 = {3'd0, w[3] ? e1b : e0b, 3'd0};
			wire [13:0] r4 = {2'd0, w[4] ? e1b : e0b, 4'd0};
			wire [13:0] r5 = {1'd0, w[5] ? e1b : e0b, 5'd0};
			wire [13:0] r6 = {6'd0, e0b};
			wire [13:0] r7 = 14'd32;

			wire [13:0] ta   = r0 ^ r1;
			wire [13:0] ua   = r2 ^ r3;
			wire [13:0] coa  = (r0 & r1) | (ta & r2);
			wire [13:0] cina = {coa[12:0], 1'b0};
			wire [13:0] spa  = ta ^ ua;
			wire [13:0] ca_v = (spa & cina) | (~spa & r3);
			assign s5_l1_0[gc] = spa ^ cina;
			assign s5_l1_1[gc] = {ca_v[12:0], 1'b0};

			wire [13:0] tb   = r4 ^ r5;
			wire [13:0] ub   = r6 ^ r7;
			wire [13:0] cob  = (r4 & r5) | (tb & r6);
			wire [13:0] cinb = {cob[12:0], 1'b0};
			wire [13:0] spb  = tb ^ ub;
			wire [13:0] cb_v = (spb & cinb) | (~spb & r7);
			assign s5_l1_2[gc] = spb ^ cinb;
			assign s5_l1_3[gc] = {cb_v[12:0], 1'b0};
			wire unused_l1_hi = &{1'b0, coa[13], ca_v[13], cob[13], cb_v[13]};
		end

		(* extract_reset = "no" *) reg        s6_is_hdr, s6_is_srgb, s6_void, s6_void_h;
		(* extract_reset = "no" *) reg [3:0]  s6_w64;
		(* extract_reset = "no" *) reg [31:0] s6_void_ldr;
		(* extract_reset = "no" *) reg [63:0] s6_void_hdr;
		(* extract_reset = "no" *) reg [13:0] s6_l1_0 [0:3], s6_l1_1 [0:3], s6_l1_2 [0:3], s6_l1_3 [0:3];
		(* extract_reset = "no" *) reg [7:0]  s6_e1 [0:3];
		always @(posedge clk) begin
			s6_is_hdr   <= s5_is_hdr;
			s6_is_srgb  <= s5_is_srgb;
			s6_void     <= s5_void;
			s6_void_h   <= s5_void_h;
			s6_w64      <= {s5_wt[3][6], s5_wt[2][6], s5_wt[1][6], s5_wt[0][6]};
			s6_void_ldr <= s5_void_ldr;
			s6_void_hdr <= s5_void_hdr;
			for (ri = 0; ri < 4; ri = ri + 1) begin
				s6_l1_0[ri] <= s5_l1_0[ri]; s6_l1_1[ri] <= s5_l1_1[ri];
				s6_l1_2[ri] <= s5_l1_2[ri]; s6_l1_3[ri] <= s5_l1_3[ri];
				s6_e1[ri]   <= s5_e1_a[ri];
			end
		end

		/* ----------------------------------------------------------------- */
		/* Stage 6 -> 7: Interpolation CSA level 2 (depth <= 6)              */
		/* ----------------------------------------------------------------- */
		wire [13:0] s6_sum_w [0:3], s6_cry_w [0:3];
		for (gc = 0; gc < 4; gc = gc + 1) begin : g_csa_l2
			wire [13:0] t2   = s6_l1_0[gc] ^ s6_l1_1[gc];
			wire [13:0] u2   = s6_l1_2[gc] ^ s6_l1_3[gc];
			wire [13:0] co2  = (s6_l1_0[gc] & s6_l1_1[gc]) | (t2 & s6_l1_2[gc]);
			wire [13:0] cin2 = {co2[12:0], 1'b0};
			wire [13:0] sp2  = t2 ^ u2;
			wire [13:0] c2_v = (sp2 & cin2) | (~sp2 & s6_l1_3[gc]);
			assign s6_sum_w[gc] = sp2 ^ cin2;
			assign s6_cry_w[gc] = {c2_v[12:0], 1'b0};
			wire unused_l2_hi = &{1'b0, co2[13], c2_v[13]};
		end

		(* extract_reset = "no" *) reg        s7_is_hdr, s7_is_srgb, s7_void, s7_void_h;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [3:0] s7_w64;
		(* extract_reset = "no" *) reg [31:0] s7_void_ldr;
		(* extract_reset = "no" *) reg [63:0] s7_void_hdr;
		(* extract_reset = "no" *) reg [13:0] s7_sum [0:3], s7_cry [0:3];
		(* extract_reset = "no" *) reg [7:0]  s7_e1 [0:3];
		always @(posedge clk) begin
			s7_is_hdr   <= s6_is_hdr;
			s7_is_srgb  <= s6_is_srgb;
			s7_void     <= s6_void;
			s7_void_h   <= s6_void_h;
			s7_w64      <= s6_w64;
			s7_void_ldr <= s6_void_ldr;
			s7_void_hdr <= s6_void_hdr;
			for (ri = 0; ri < 4; ri = ri + 1) begin
				s7_sum[ri] <= s6_sum_w[ri];
				s7_cry[ri] <= s6_cry_w[ri];
				s7_e1[ri]  <= s6_e1[ri];
			end
		end

		/* ----------------------------------------------------------------- */
		/* Stage 7 -> 8: 14-bit am_add final sum + w64 mux (depth <= 10)     */
		/* ----------------------------------------------------------------- */
		wire [7:0] s7_interp [0:3];
		wire [3:0] s7_add_co_u;
		wire [3:0] s7_sum_lo_u;
		for (gc = 0; gc < 4; gc = gc + 1) begin : g_fin_add
			wire [13:0] fin_s;
			am_add #(.W(14)) u_fin (.a(s7_sum[gc]), .b(s7_cry[gc]), .ci(1'b0), .s(fin_s), .co(s7_add_co_u[gc]));
			assign s7_sum_lo_u[gc] = &{1'b0, fin_s[5:0]};
			assign s7_interp[gc]   = s7_w64[gc] ? s7_e1[gc] : fin_s[13:6];
		end

		(* extract_reset = "no" *) reg        s8_is_hdr, s8_is_srgb;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [3:0] s8_void_rgba, s8_void_h_rgba;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [7:0] s8_void_fp16;
		(* extract_reset = "no" *) reg [31:0] s8_void_ldr;
		(* extract_reset = "no" *) reg [63:0] s8_void_hdr;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [7:0] s8_interp_a [0:3], s8_interp_b [0:3];
		always @(posedge clk) begin
			s8_is_hdr      <= s7_is_hdr;
			s8_is_srgb     <= s7_is_srgb;
			s8_void_rgba   <= {4{s7_void}};
			s8_void_h_rgba <= {4{s7_void_h}};
			s8_void_fp16   <= {8{s7_void}};
			s8_void_ldr    <= s7_void_ldr;
			s8_void_hdr    <= s7_void_hdr;
			for (ri = 0; ri < 4; ri = ri + 1) begin
				s8_interp_a[ri] <= s7_interp[ri];
				s8_interp_b[ri] <= s7_interp[ri];
			end
		end

		/* ----------------------------------------------------------------- */
		/* Stage 8 -> 9 (Output): LDR RGBA8 -> HDR FP16 + void-extent mux    */
		/* ----------------------------------------------------------------- */
		wire [31:0] s8_ldr_rgba;
		wire [63:0] s8_hdr_fp16;
		for (gc = 0; gc < 4; gc = gc + 1) begin : g_fin_out
			wire [7:0] err_b = (gc == 1) ? 8'h00 : 8'hFF; /* magenta 0xFF_FF_00_FF */
			assign s8_ldr_rgba[gc*8 +: 8] = s8_void_rgba[gc] ?
				(s8_void_h_rgba[gc] ? err_b : s8_void_ldr[gc*8 +: 8]) :
				s8_interp_a[gc];

			if (ENABLE_ASTC_HDR != 0) begin : g_hdr_ch
				wire [7:0]  oh_u    = u8_onehot(s8_interp_a[gc]);
				wire        u_zero_a = (s8_interp_a[gc] == 8'd0);
				wire        u_one_a  = (s8_interp_a[gc] == 8'hFF);
				wire        u_zero_b = (s8_interp_b[gc] == 8'd0);
				wire        u_one_b  = (s8_interp_b[gc] == 8'hFF);
				wire [15:0] fp_u8_lo = u8_oh_to_fp16(s8_interp_b[gc], oh_u, u_zero_a, u_one_a);
				wire [15:0] fp_u8_hi = u8_oh_to_fp16(s8_interp_b[gc], oh_u, u_zero_b, u_one_b);
				assign s8_hdr_fp16[gc*16 + 0 +: 8] = s8_void_fp16[gc*2 + 0] ? s8_void_hdr[gc*16 + 0 +: 8] : fp_u8_lo[7:0];
				assign s8_hdr_fp16[gc*16 + 8 +: 8] = s8_void_fp16[gc*2 + 1] ? s8_void_hdr[gc*16 + 8 +: 8] : fp_u8_hi[15:8];
				wire unused_fp_u8 = &{1'b0, fp_u8_lo[15:8], fp_u8_hi[7:0]};
			end else begin : g_no_hdr_ch
				assign s8_hdr_fp16[gc*16 +: 16] = 16'd0;
			end
		end

		/* Output registers split across reset tree leaves (<= 16 FFs/leaf, 0 MULTIDRIVEN) */
		always @(posedge clk or posedge rst_o1[0]) begin
			if (rst_o1[0]) o_kind <= 2'd0;
			else           o_kind <= s8_is_hdr ? 2'd2 : s8_is_srgb ? 2'd1 : 2'd0;
		end
		genvar go;
		for (go = 0; go < 4; go = go + 1) begin : g_o_rgba
			(* extract_reset = "no" *) reg [7:0] r_rgba_b;
			always @(posedge clk or posedge rst_o1[go]) begin
				if (rst_o1[go]) r_rgba_b <= 8'd0;
				else            r_rgba_b <= s8_ldr_rgba[go*8 +: 8];
			end
			assign o_rgba[go*8 +: 8] = r_rgba_b;
		end
		for (go = 0; go < 8; go = go + 1) begin : g_o_fp16
			(* extract_reset = "no" *) reg [7:0] r_fp16_b;
			always @(posedge clk or posedge rst_o0[go]) begin
				if (rst_o0[go]) r_fp16_b <= 8'd0;
				else            r_fp16_b <= s8_hdr_fp16[go*8 +: 8];
			end
			assign o_fp16[go*8 +: 8] = r_fp16_b;
		end

		wire unused_astc_ok = &{1'b0, i_block[10], s1_cs_cr[5], s2_off[1:0],
			s1_tidx_co_u, s2_m3_co_u, s2_cem1_co_u, s7_add_co_u, s7_sum_lo_u,
			s1_void_col, s2_void_col, s2_void_h, s2_v_oh[0], s2_v_oh[1], s2_v_oh[2], s2_v_oh[3],
			s2_v_zero_a, s2_v_zero_b, s2_v_one_a, s2_v_one_b, s3_wt_pad[66:64],
			s8_void_fp16, s8_void_hdr, s8_interp_b[0], s8_interp_b[1], s8_interp_b[2], s8_interp_b[3]};
	end else begin : g_no_astc
		always @(*) o_kind = 2'd0;
		assign o_rgba = 32'd0;
		assign o_fp16 = 64'd0;
		wire unused_astc_off = &{1'b0, clk, rst_n, i_fmt, i_block, i_sx, i_sy};
	end
	endgenerate
endmodule

`default_nettype wire
