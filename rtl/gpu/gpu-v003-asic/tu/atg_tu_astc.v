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
 * 4-cycle fixed latency (matching atg_tu_etc) so it drops directly into
 * atg_tu_ffront's P1 -> PE stage:
 *   Stage 0 -> 1: Format decode (14-entry 4b LUT, 0 ROM), void-extent, header,
 *                 6-bit texel index (sy*bw+sx) via 3:2 CSA + 6-bit am_add
 *   Stage 1 -> 2: Endpoint pair unpack (CEM=1 via 8-bit am_add), 64:4 banked
 *                 weight extraction (*3 via 6b am_add, 0 ROM) and weight LUT
 *   Stage 2 -> 3: Endpoint interpolation via exact identity:
 *                 e0*(64-w) + e1*w + 32 = e0 + 32 + sum_{j=0..5} ((w[j]?e1:e0)<<j)
 *                 reduced to carry-save (sum, cry) via 4:2 compressors (0 multipliers)
 *   Stage 3 -> 4: 14-bit am_add final sum, void-extent vs interpolated mux,
 *                 parallel 1-hot LDR RGBA8 -> HDR FP16 conversion (0 bare arith)
 *
 * Zero bare arithmetic, <= 12 cmos3 depth, fanout <= 16, zero feedthrough,
 * zero unmapped memories.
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
	`include "atg1_regs.vh"
	`include "atg_fmt_info.vh"
	`include "atg_fmt_v003.vh"
	`include "atg_tu_fmt_v003.vh"

	generate
	if (ENABLE_ASTC != 0) begin : g_astc

		/* Parallel 1-hot 8-bit UNORM -> IEEE-754 binary16 (zero bare arith, depth <= 5) */
		function [15:0] unorm8_to_fp16;
			input [7:0] u;
			reg [7:0] p;
			reg [7:0] sh;
			reg [4:0] exp_v;
			begin
				p[7] = u[7];
				p[6] = !u[7] && u[6];
				p[5] = !(u[7] || u[6]) && u[5];
				p[4] = !(u[7] || u[6] || u[5]) && u[4];
				p[3] = !(|u[7:4]) && u[3];
				p[2] = !(|u[7:3]) && u[2];
				p[1] = !(|u[7:2]) && u[1];
				p[0] = !(|u[7:1]) && u[0];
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
				if (u == 8'd0)
					unorm8_to_fp16 = 16'h0000;
				else if (u == 8'hFF)
					unorm8_to_fp16 = 16'h3C00;
				else
					unorm8_to_fp16 = {1'b0, exp_v, sh[6:0], sh[7:5]};
			end
		endfunction

		function [15:0] unorm16_to_fp16;
			input [15:0] u;
			reg [15:0] u8_fp;
			begin
				u8_fp = unorm8_to_fp16(u[15:8]);
				if (u == 16'h0000)
					unorm16_to_fp16 = 16'h0000;
				else if (u == 16'hFFFF)
					unorm16_to_fp16 = 16'h3C00;
				else
					unorm16_to_fp16 = u8_fp;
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

		/* 3-bit * 9 LUT (0..64 with 7->64) with zero bare arithmetic */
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
		/* Stage 0 -> 1: Format decode, void-extent, header, 6b texel index  */
		/* ----------------------------------------------------------------- */
		wire        s0_is_hdr   = (i_fmt >= 8'hC0) && (i_fmt <= 8'hCD) && (ENABLE_ASTC_HDR != 0);
		wire        s0_is_srgb  = (i_fmt >= 8'hA0) && (i_fmt <= 8'hBB) && i_fmt[0];
		wire [7:0]  s0_bwh      = tu_blk_wh_v3(i_fmt);
		wire [3:0]  s0_bw       = s0_bwh[3:0];
		wire        s0_void     = (i_block[8:0] == 9'b1_1111_1100);
		wire        s0_void_h   = i_block[9];
		wire        s0_p0z      = (i_block[12:11] == 2'd0);
		wire [3:0]  s0_cem      = s0_p0z ? i_block[16:13] : i_block[26:23];
		wire [63:0] s0_wt_rev   = bitrev64(i_block[127:64]);
		wire [2:0]  s0_r_code   = {i_block[4], i_block[1:0]};
		wire [2:0]  s0_wbits    = (s0_r_code <= 3'd2) ? 3'd1 :
		                          (s0_r_code <= 3'd4) ? 3'd2 :
		                          (s0_r_code <= 3'd6) ? 3'd3 : 3'd4;

		/* Compute (sy * bw + sx)[5:0] via 2-term shift + 6-bit 3:2 CSA + 6-bit am_add */
		wire [5:0] s0_ma = s0_bw[3] ? {i_sy[2:0], 3'b000} : {i_sy[3:0], 2'b00};
		reg  [5:0] s0_mb;
		always @(*) begin
			case (s0_bw)
			4'd5:    s0_mb = {2'b00, i_sy};
			4'd6,
			4'd10:   s0_mb = {1'b0, i_sy, 1'b0};
			4'd12:   s0_mb = {i_sy[3:0], 2'b00};
			default: s0_mb = 6'd0;
			endcase
		end
		wire [5:0] s0_mc    = {2'b00, i_sx};
		wire [5:0] s0_cs_s  = s0_ma ^ s0_mb ^ s0_mc;
		wire [5:0] s0_cs_cr = (s0_ma & s0_mb) | (s0_ma & s0_mc) | (s0_mb & s0_mc);
		wire [5:0] s0_cs_c  = {s0_cs_cr[4:0], 1'b0};
		wire [5:0] s0_tidx;
		wire       s0_tidx_co_u;
		am_add #(.W(6)) u_tidx (.a(s0_cs_s), .b(s0_cs_c), .ci(1'b0), .s(s0_tidx), .co(s0_tidx_co_u));

		/* Stage 1 registers */
		(* extract_reset = "no" *) reg        s1_is_hdr, s1_is_srgb, s1_void, s1_void_h;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [7:0]  s1_p0z;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [3:0]  s1_cem_r, s1_cem_g, s1_cem_b, s1_cem_a;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [2:0]  s1_wbits_0, s1_wbits_1, s1_wbits_2, s1_wbits_3;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [5:0]  s1_tidx_0, s1_tidx_1, s1_tidx_2, s1_tidx_3;
		(* extract_reset = "no" *) reg [73:0] s1_blk_ep;
		(* extract_reset = "no" *) reg [63:0] s1_wt_rev, s1_void_col;
		always @(posedge clk) begin
			s1_is_hdr   <= s0_is_hdr;
			s1_is_srgb  <= s0_is_srgb;
			s1_void     <= s0_void;
			s1_void_h   <= s0_void_h;
			s1_p0z      <= {8{s0_p0z}};
			s1_cem_r    <= s0_cem;
			s1_cem_g    <= s0_cem;
			s1_cem_b    <= s0_cem;
			s1_cem_a    <= s0_cem;
			s1_wbits_0  <= s0_wbits;
			s1_wbits_1  <= s0_wbits;
			s1_wbits_2  <= s0_wbits;
			s1_wbits_3  <= s0_wbits;
			s1_tidx_0   <= s0_tidx;
			s1_tidx_1   <= s0_tidx;
			s1_tidx_2   <= s0_tidx;
			s1_tidx_3   <= s0_tidx;
			s1_blk_ep   <= i_block[90:17];
			s1_wt_rev   <= s0_wt_rev;
			s1_void_col <= i_block[127:64];
		end

		/* ----------------------------------------------------------------- */
		/* Stage 1 -> 2: Endpoint pair unpack + banked 64:4 weight extract   */
		/* ----------------------------------------------------------------- */
		wire [63:0] s1_ep;
		genvar ge;
		for (ge = 0; ge < 8; ge = ge + 1) begin : g_ep_sel
			assign s1_ep[ge*8 +: 8] = s1_p0z[ge] ? s1_blk_ep[ge*8 +: 8] : s1_blk_ep[10 + ge*8 +: 8];
		end

		wire [7:0] s1_cem1_sum;
		wire       s1_cem1_co_u;
		am_add #(.W(8)) u_cem1 (.a(s1_ep[7:0]), .b(s1_ep[15:8]), .ci(1'b0), .s(s1_cem1_sum), .co(s1_cem1_co_u));

		reg [7:0] e0_r_c, e0_g_c, e0_b_c, e0_a_c;
		reg [7:0] e1_r_c, e1_g_c, e1_b_c, e1_a_c;
		always @(*) begin
			e0_r_c = s1_ep[7:0];
			e1_r_c = (s1_cem_r == 4'd1) ? s1_cem1_sum : s1_ep[15:8];
			case (s1_cem_g)
			4'd0, 4'd4: begin e0_g_c = s1_ep[7:0];   e1_g_c = s1_ep[15:8]; end
			4'd1:       begin e0_g_c = s1_ep[7:0];   e1_g_c = s1_cem1_sum; end
			default:    begin e0_g_c = s1_ep[23:16]; e1_g_c = s1_ep[31:24]; end
			endcase
			case (s1_cem_b)
			4'd0, 4'd4: begin e0_b_c = s1_ep[7:0];   e1_b_c = s1_ep[15:8]; end
			4'd1:       begin e0_b_c = s1_ep[7:0];   e1_b_c = s1_cem1_sum; end
			default:    begin e0_b_c = s1_ep[39:32]; e1_b_c = s1_ep[47:40]; end
			endcase
			case (s1_cem_a)
			4'd0, 4'd1, 4'd8: begin e0_a_c = 8'hFF;        e1_a_c = 8'hFF; end
			4'd4:             begin e0_a_c = s1_ep[23:16]; e1_a_c = s1_ep[31:24]; end
			4'd12:            begin e0_a_c = s1_ep[55:48]; e1_a_c = s1_ep[63:56]; end
			default: begin
				e0_a_c = s1_cem_a[2] ? s1_ep[55:48] : 8'hFF;
				e1_a_c = s1_cem_a[2] ? s1_ep[63:56] : 8'hFF;
			end
			endcase
		end

		/* Banked 64->4 weight extraction: 4 independent copies of off_l -> FO <= 12 */
		wire [3:0] s1_wraw;
		wire [3:0] s1_m3_co_u;
		genvar gwb;
		for (gwb = 0; gwb < 4; gwb = gwb + 1) begin : g_wt_ext
			wire [2:0] wb_l = (gwb == 0) ? s1_wbits_0 : (gwb == 1) ? s1_wbits_1 :
			                  (gwb == 2) ? s1_wbits_2 : s1_wbits_3;
			wire [5:0] ti_l = (gwb == 0) ? s1_tidx_0  : (gwb == 1) ? s1_tidx_1  :
			                  (gwb == 2) ? s1_tidx_2  : s1_tidx_3;
			wire [5:0] ti_x3;
			am_add #(.W(6)) u_m3 (.a({2'b00, ti_l[3:0]}), .b({1'b0, ti_l[3:0], 1'b0}), .ci(1'b0), .s(ti_x3), .co(s1_m3_co_u[gwb]));
			wire [5:0] off_l = (wb_l == 3'd1) ? ti_l :
			                   (wb_l == 3'd2) ? {ti_l[4:0], 1'b0} :
			                   (wb_l == 3'd3) ? ti_x3 :
			                                    {ti_l[3:0], 2'b00};
			wire [66:0] wt_pad = {3'd0, s1_wt_rev};
			wire [63:0] wt_sh  = wt_pad[gwb +: 64];
			/* Split off_l[1:0] into 4 quarter-copies so each bit drives <= 8 muxes */
			wire [15:0] l1_w;
			wire [3:0]  l2_w;
			genvar gq;
			for (gq = 0; gq < 16; gq = gq + 1) begin : g_q4
				assign l1_w[gq] = off_l[1] ? (off_l[0] ? wt_sh[gq*4+3] : wt_sh[gq*4+2]) :
				                             (off_l[0] ? wt_sh[gq*4+1] : wt_sh[gq*4+0]);
			end
			for (gq = 0; gq < 4; gq = gq + 1) begin : g_q16
				assign l2_w[gq] = off_l[3] ? (off_l[2] ? l1_w[gq*4+3] : l1_w[gq*4+2]) :
				                             (off_l[2] ? l1_w[gq*4+1] : l1_w[gq*4+0]);
			end
			assign s1_wraw[gwb] = off_l[5] ? (off_l[4] ? l2_w[3] : l2_w[2]) :
			                                 (off_l[4] ? l2_w[1] : l2_w[0]);
		end

		reg [6:0] s1_wt64;
		always @(*) begin
			case (s1_wbits_0)
			3'd1:    s1_wt64 = s1_wraw[0] ? 7'd64 : 7'd0;
			3'd2:    s1_wt64 = (s1_wraw[1:0] == 2'd0) ? 7'd0 :
			                   (s1_wraw[1:0] == 2'd1) ? 7'd21 :
			                   (s1_wraw[1:0] == 2'd2) ? 7'd43 : 7'd64;
			3'd3:    s1_wt64 = wt3_lut(s1_wraw[2:0]);
			default: s1_wt64 = (s1_wraw == 4'd15) ? 7'd64 : {1'b0, s1_wraw, 2'd0};
			endcase
		end

		/* Stage 2 registers */
		(* extract_reset = "no" *) reg        s2_is_hdr, s2_is_srgb, s2_void, s2_void_h;
		(* extract_reset = "no" *) reg [63:0] s2_void_col;
		(* extract_reset = "no" *) reg [7:0]  s2_e0 [0:3];
		(* extract_reset = "no" *) reg [7:0]  s2_e1 [0:3];
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [6:0]  s2_wt [0:3];
		always @(posedge clk) begin
			s2_is_hdr   <= s1_is_hdr;
			s2_is_srgb  <= s1_is_srgb;
			s2_void     <= s1_void;
			s2_void_h   <= s1_void_h;
			s2_void_col <= s1_void_col;
			s2_e0[0] <= e0_r_c; s2_e0[1] <= e0_g_c; s2_e0[2] <= e0_b_c; s2_e0[3] <= e0_a_c;
			s2_e1[0] <= e1_r_c; s2_e1[1] <= e1_g_c; s2_e1[2] <= e1_b_c; s2_e1[3] <= e1_a_c;
			s2_wt[0] <= s1_wt64; s2_wt[1] <= s1_wt64; s2_wt[2] <= s1_wt64; s2_wt[3] <= s1_wt64;
		end

		/* ----------------------------------------------------------------- */
		/* Stage 2 -> 3: Carry-save endpoint interpolation (0 multipliers!)  */
		/*   e0*(64-w) + e1*w + 32 = e0 + 32 + sum_{j=0..5} ((w[j]?e1:e0)<<j)*/
		/*   Also precompute unorm16_to_fp16(s2_void_col) in parallel!       */
		/* ----------------------------------------------------------------- */
		wire [13:0] s2_sum_w [0:3];
		wire [13:0] s2_cry_w [0:3];
		wire [63:0] s2_void_fp16_u16;
		genvar gc;
		for (gc = 0; gc < 4; gc = gc + 1) begin : g_interp_csa
			wire [7:0]  e0 = s2_e0[gc];
			wire [7:0]  e1 = s2_e1[gc];
			wire [5:0]  w  = s2_wt[gc][5:0];
			wire [13:0] r0 = {6'd0, w[0] ? e1 : e0};
			wire [13:0] r1 = {5'd0, w[1] ? e1 : e0, 1'd0};
			wire [13:0] r2 = {4'd0, w[2] ? e1 : e0, 2'd0};
			wire [13:0] r3 = {3'd0, w[3] ? e1 : e0, 3'd0};
			wire [13:0] r4 = {2'd0, w[4] ? e1 : e0, 4'd0};
			wire [13:0] r5 = {1'd0, w[5] ? e1 : e0, 5'd0};
			wire [13:0] r6 = {6'd0, e0};
			wire [13:0] r7 = 14'd32;

			wire [13:0] ta   = r0 ^ r1;
			wire [13:0] ua   = r2 ^ r3;
			wire [13:0] coa  = (r0 & r1) | (ta & r2);
			wire [13:0] cina = {coa[12:0], 1'b0};
			wire [13:0] spa  = ta ^ ua;
			wire [13:0] ca_v = (spa & cina) | (~spa & r3);
			wire [13:0] l1_0 = spa ^ cina;
			wire [13:0] l1_1 = {ca_v[12:0], 1'b0};

			wire [13:0] tb   = r4 ^ r5;
			wire [13:0] ub   = r6 ^ r7;
			wire [13:0] cob  = (r4 & r5) | (tb & r6);
			wire [13:0] cinb = {cob[12:0], 1'b0};
			wire [13:0] spb  = tb ^ ub;
			wire [13:0] cb_v = (spb & cinb) | (~spb & r7);
			wire [13:0] l1_2 = spb ^ cinb;
			wire [13:0] l1_3 = {cb_v[12:0], 1'b0};

			wire [13:0] t2   = l1_0 ^ l1_1;
			wire [13:0] u2   = l1_2 ^ l1_3;
			wire [13:0] co2  = (l1_0 & l1_1) | (t2 & l1_2);
			wire [13:0] cin2 = {co2[12:0], 1'b0};
			wire [13:0] sp2  = t2 ^ u2;
			wire [13:0] c2_v = (sp2 & cin2) | (~sp2 & l1_3);
			assign s2_sum_w[gc] = sp2 ^ cin2;
			assign s2_cry_w[gc] = {c2_v[12:0], 1'b0};

			if (ENABLE_ASTC_HDR != 0) begin : g_vfp
				assign s2_void_fp16_u16[gc*16 +: 16] = s2_void_h ?
					s2_void_col[gc*16 +: 16] : unorm16_to_fp16(s2_void_col[gc*16 +: 16]);
			end else begin : g_no_vfp
				assign s2_void_fp16_u16[gc*16 +: 16] = 16'd0;
			end
			wire unused_csa_hi = &{1'b0, coa[13], ca_v[13], cob[13], cb_v[13], co2[13], c2_v[13]};
		end

		/* Stage 3 registers */
		(* extract_reset = "no" *) reg        s3_is_hdr, s3_is_srgb;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [3:0]  s3_void_rgba, s3_void_h_rgba, s3_w64;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [7:0]  s3_void_fp16;
		(* extract_reset = "no" *) reg [31:0] s3_void_ldr;
		(* extract_reset = "no" *) reg [63:0] s3_void_hdr;
		(* extract_reset = "no" *) reg [13:0] s3_sum [0:3];
		(* extract_reset = "no" *) reg [13:0] s3_cry [0:3];
		(* extract_reset = "no" *) reg [7:0]  s3_e1  [0:3];
		always @(posedge clk) begin
			s3_is_hdr      <= s2_is_hdr;
			s3_is_srgb     <= s2_is_srgb;
			s3_void_rgba   <= {4{s2_void}};
			s3_void_h_rgba <= {4{s2_void_h}};
			s3_void_fp16   <= {8{s2_void}};
			s3_w64         <= {s2_wt[3][6], s2_wt[2][6], s2_wt[1][6], s2_wt[0][6]};
			s3_void_ldr    <= {s2_void_col[63:56], s2_void_col[47:40], s2_void_col[31:24], s2_void_col[15:8]};
			s3_void_hdr    <= s2_void_fp16_u16;
			s3_sum[0] <= s2_sum_w[0]; s3_sum[1] <= s2_sum_w[1];
			s3_sum[2] <= s2_sum_w[2]; s3_sum[3] <= s2_sum_w[3];
			s3_cry[0] <= s2_cry_w[0]; s3_cry[1] <= s2_cry_w[1];
			s3_cry[2] <= s2_cry_w[2]; s3_cry[3] <= s2_cry_w[3];
			s3_e1[0]  <= s2_e1[0];    s3_e1[1]  <= s2_e1[1];
			s3_e1[2]  <= s2_e1[2];    s3_e1[3]  <= s2_e1[3];
		end

		/* ----------------------------------------------------------------- */
		/* Stage 3 -> 4 (Output): 14-bit am_add + void-extent + HDR FP16     */
		/* ----------------------------------------------------------------- */
		wire [7:0]  s3_interp [0:3];
		wire [31:0] s3_ldr_rgba;
		wire [63:0] s3_hdr_fp16;
		wire [3:0]  s3_add_co_u;
		wire [3:0]  s3_sum_lo_u;
		for (gc = 0; gc < 4; gc = gc + 1) begin : g_fin_ch
			wire [13:0] fin_s;
			am_add #(.W(14)) u_fin (.a(s3_sum[gc]), .b(s3_cry[gc]), .ci(1'b0), .s(fin_s), .co(s3_add_co_u[gc]));
			assign s3_sum_lo_u[gc] = &{1'b0, fin_s[5:0]};
			assign s3_interp[gc]   = s3_w64[gc] ? s3_e1[gc] : fin_s[13:6];

			wire [7:0] err_b = (gc == 1) ? 8'h00 : 8'hFF; /* magenta 0xFF_FF_00_FF */
			assign s3_ldr_rgba[gc*8 +: 8] = s3_void_rgba[gc] ?
				(s3_void_h_rgba[gc] ? err_b : s3_void_ldr[gc*8 +: 8]) :
				s3_interp[gc];

			if (ENABLE_ASTC_HDR != 0) begin : g_hdr_ch
				wire [15:0] fp_u8 = unorm8_to_fp16(s3_interp[gc]);
				assign s3_hdr_fp16[gc*16 + 0 +: 8] = s3_void_fp16[gc*2 + 0] ? s3_void_hdr[gc*16 + 0 +: 8] : fp_u8[7:0];
				assign s3_hdr_fp16[gc*16 + 8 +: 8] = s3_void_fp16[gc*2 + 1] ? s3_void_hdr[gc*16 + 8 +: 8] : fp_u8[15:8];
			end else begin : g_no_hdr_ch
				assign s3_hdr_fp16[gc*16 +: 16] = 16'd0;
			end
		end

		/* Output registers split across reset tree leaves (<= 16 FFs per leaf) */
		always @(posedge clk or posedge rst_o1[0]) begin
			if (rst_o1[0]) o_kind <= 2'd0;
			else           o_kind <= s3_is_hdr ? 2'd2 : s3_is_srgb ? 2'd1 : 2'd0;
		end
		genvar go;
		for (go = 0; go < 4; go = go + 1) begin : g_o_rgba
			always @(posedge clk or posedge rst_o1[go]) begin
				if (rst_o1[go]) o_rgba[go*8 +: 8] <= 8'd0;
				else            o_rgba[go*8 +: 8] <= s3_ldr_rgba[go*8 +: 8];
			end
		end
		for (go = 0; go < 8; go = go + 1) begin : g_o_fp16
			always @(posedge clk or posedge rst_o0[go]) begin
				if (rst_o0[go]) o_fp16[go*8 +: 8] <= 8'd0;
				else            o_fp16[go*8 +: 8] <= s3_hdr_fp16[go*8 +: 8];
			end
		end

		wire unused_astc_ok = &{1'b0, s0_bwh[7:4], i_block[10], s0_cs_cr[5],
			s0_tidx_co_u, s1_cem1_co_u, s1_m3_co_u, s3_add_co_u, s3_sum_lo_u, s3_void_fp16, s3_void_hdr};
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
