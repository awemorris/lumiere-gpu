/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_blt_favg: the floating-point and sRGB averages of the blitter's
 * RESOLVE (docs/ghci.md sections 8.2 and 8.5), one group of up to four
 * pixels at a time (atg_blt_rsv_px stalls while it works).  The input and
 * output layouts are atg_blt_avg's (sample s of pixel p at slot 4 p + s of
 * 2^psl bytes; pixel p at bits 8 ps p).
 *
 *   fmt 3 SRGB8_A8  32-bit pixels: bytes 0-2 decoded to linear fp32
 *                   (atg_srgb_dec), averaged, encoded to the nearest code
 *                   (atg_fmt_srgbenc); byte 3 as UNORM8 (atg_blt_avg's rule)
 *   fmt 4 SFLOAT16  every 16 bits of 16-, 32- and 64-bit pixels: to fp32
 *                   exactly, averaged, to binary16 to nearest even
 *                   (am_fp_f2h)
 *   fmt 5 SFLOAT32  every 32 bits of 32-, 64- and 128-bit pixels, averaged
 *
 * The average of a channel is ((s0 + s1) + (s2 + s3)) x 0.25 in fp32, each
 * step one fused multiply-add (am_fp_fma_p; round to nearest
 * even, denormals flushed, NaN 0x7FC00000), four steps a channel (and the
 * encoder's nine cycles for sRGB).  i_valid/i_ready: a group, taken in
 * IDLE (npx pixels); o_valid/o_ready: its averages, held until taken.
 * See spec/gpu/blt/atg_blt_favg.md.
 *
 * States: IDLE →(i_valid)→ RUN (channel by channel: steps 0-3, sRGB: ENC)
 * → OUT →(o_ready)→ IDLE.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_blt_favg (
	input wire clk,
	input wire rst_n,
	input wire i_valid,
	output wire i_ready,
	input wire [2:0] fmt,
	input wire [2:0] psl,
	input wire [2:0] npx,	/* pixels */
	input wire [511:0] in_s,
	output wire o_valid,
	input wire o_ready,
	output reg [127:0] out_p
);
	`include "atg_srgb.vh"
	localparam [3:0] IDLE = 4'd0, RUN = 4'd1, ENC_START = 4'd2, ENC = 4'd3,
		FH0 = 4'd4, FH1 = 4'd5, FH2 = 4'd6, FH3 = 4'd7, COMMIT = 4'd8, OUT = 4'd9;
	localparam [31:0] ONE = 32'h3F800000, QUARTER = 32'h3E800000;

	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] rst_l1_n;
	(* keep = "true", equivalent_register_removal = "no" *) reg       rst_fma_n, rst_enc_n, rst_ctl_n;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rst_l1_n <= 4'd0;
		else
			rst_l1_n <= 4'hF;
	end
	always @(posedge clk or negedge rst_l1_n[0]) begin
		if (!rst_l1_n[0]) rst_fma_n <= 1'b0;
		else              rst_fma_n <= 1'b1;
	end
	always @(posedge clk or negedge rst_l1_n[1]) begin
		if (!rst_l1_n[1]) rst_enc_n <= 1'b0;
		else              rst_enc_n <= 1'b1;
	end
	always @(posedge clk or negedge rst_l1_n[2]) begin
		if (!rst_l1_n[2]) rst_ctl_n <= 1'b0;
		else              rst_ctl_n <= 1'b1;
	end

	(* keep = "true", dont_touch = "true" *) reg [3:0] st, st_out_r;
	(* keep = "true", dont_touch = "true" *) reg [31:0] st_idle_sin;
	(* keep = "true", dont_touch = "true" *) reg [15:0] r_clr_out;
	(* keep = "true", dont_touch = "true" *) reg [15:0] r_out_e_sel, r_out_h_sel;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  r_out_w_sel, r_out_a_sel;
	(* keep = "true", dont_touch = "true" *) reg        r_out_commit_e, r_out_commit_h, r_out_commit_w;
	reg [511:0] s_in;
	(* keep = "true", dont_touch = "true" *) reg [2:0] m_fmt, m_fmt_c, m_psl, m_psl_c;
	reg [2:0] m_n;
	(* keep = "true", dont_touch = "true" *) reg [1:0] p, p_c;		/* the pixel */
	(* keep = "true", dont_touch = "true" *) reg [2:0] j, j_c, j_a, j_c_i;		/* its channel */
	(* keep = "true", dont_touch = "true" *) reg [1:0] step, step_c, step_i, step_f0, step_f1, step_s;
	(* keep = "true", dont_touch = "true" *) reg [7:0] step_fa_rep;
	reg [4:0] fma_wait;
	reg [31:0] r01, r23, sm, r_final;
	reg [31:0] r_fa, r_fb, r_fc;
	reg        r_fa_nrm;
	reg [31:0] r_dec_a, r_dec_c;
	reg [127:0] r_xa_128, r_xc_128;
	(* max_fanout = 16 *) reg [31:0] r_xa, r_xc;
	(* dont_touch = "true" *) reg [31:0] r_srgb_a_rom, r_srgb_c_rom;
	(* dont_touch = "true" *) reg [31:0] r_srgb_a, r_srgb_c;
	reg [39:0] aq_s_r, aq_c_r;
	reg [31:0] aq_r;
	reg        r_ha_exp_sp0, r_ha_zero0, r_ha_sign0, r_hc_exp_sp0, r_hc_zero0, r_hc_sign0;
	reg [9:0]  r_ha_man0, r_hc_man0;
	reg [3:0]  r_ha_lz0, r_hc_lz0;
	reg [4:0]  r_ha_exp0, r_hc_exp0;
	(* equivalent_register_removal = "no" *) reg [15:0] ca_sl_rep, cc_sl_rep;
	(* keep = "true", dont_touch = "true" *) reg [31:0] ia_s_rep, ic_s_rep;
	(* keep = "true", dont_touch = "true" *) reg [11:0] ia_h_ra_rep, ia_h_rb_rep, ic_h_ra_rep, ic_h_rb_rep;
	(* keep = "true", dont_touch = "true" *) reg [3:0] ia_f_ra, ia_f_rb, ia_f_rc, ia_f_rd;
	(* keep = "true", dont_touch = "true" *) reg [3:0] ic_f_ra, ic_f_rb, ic_f_rc, ic_f_rd;
	(* keep = "true", dont_touch = "true" *) reg [3:0] ia_f_ra2, ia_f_rb2, ia_f_rc2, ia_f_rd2;
	(* keep = "true", dont_touch = "true" *) reg [3:0] ic_f_ra2, ic_f_rb2, ic_f_rc2, ic_f_rd2;
	reg [2:0] cpp_last_r, n_last_r;

	/* Direct 3-bit table for (cpp - 1) to meet <= 12 cmos3 from psl/fmt. */
	reg [2:0] cpp_last_in;
	always @(*) begin
		if (fmt == 3'd3)
			cpp_last_in = 3'd2;
		else if (fmt == 3'd4) begin
			case (psl)
			3'd1: cpp_last_in = 3'd0;
			3'd2: cpp_last_in = 3'd1;
			3'd3: cpp_last_in = 3'd3;
			default: cpp_last_in = 3'd7;
			endcase
		end else begin
			case (psl)
			3'd2: cpp_last_in = 3'd0;
			3'd3: cpp_last_in = 3'd1;
			3'd4: cpp_last_in = 3'd3;
			default: cpp_last_in = 3'd7;
			endcase
		end
	end
	wire [2:0] n_last_in;
	wire n_co_unused;
	am_sub #(.W(3)) s_n (.a(npx), .b(3'd1), .bi(1'b0), .d(n_last_in), .bo(n_co_unused));

	/* Steps 0 and 1 add two samples each: (s0 + s1), then (s2 + s3); only
	 * those two samples are decoded. */
`ifdef MUT_FAVG_PAIR
	wire [1:0] sn_a = step_i == 2'd1 ? 2'd2 : 2'd0;
	wire [1:0] sn_c = step_i == 2'd1 ? 2'd1 : 2'd2;
`else
	wire [1:0] sn_a = step_i == 2'd1 ? 2'd2 : 2'd0;
	wire [1:0] sn_c = step_i == 2'd1 ? 2'd3 : 2'd1;
`endif
	wire [5:0] ia_s = {p, sn_a, j_a[1:0]};
	wire [5:0] ic_s = {p, sn_c, j_c_i[1:0]};
	wire [4:0] ia_h = (m_psl == 3'd1) ? {1'b0, p, sn_a} :
	                  (m_psl == 3'd2) ? {p, sn_a, j_a[0]} : {p[0], sn_a, j_a[1:0]};
	wire [4:0] ic_h = (m_psl == 3'd1) ? {1'b0, p, sn_c} :
	                  (m_psl == 3'd2) ? {p, sn_c, j_c_i[0]} : {p[0], sn_c, j_c_i[1:0]};
	wire [3:0] ia_f = (m_psl == 3'd2) ? {p, sn_a} :
	                  (m_psl == 3'd3) ? {p[0], sn_a, j_a[0]} : {sn_a, j_a[1:0]};
	wire [3:0] ic_f = (m_psl == 3'd2) ? {p, sn_c} :
	                  (m_psl == 3'd3) ? {p[0], sn_c, j_c_i[0]} : {sn_c, j_c_i[1:0]};
	wire [5:0] idx_co_unused = 6'd0;
	wire [1:0] ta_ps = 2'd0, tc_ps = 2'd0;

	/* Direct 4-cmos3 chunk select (no ripple carry across p+sn_a+j since j < 2^(psl-fmt_off)). */
	wire [1:0] chk_a_n = (m_fmt == 3'd3) ? p :
	                     (m_fmt == 3'd4) ? ((m_psl == 3'd1) ? {1'b0, p[1]} : (m_psl == 3'd2) ? p : {p[0], sn_a[1]}) :
	                                       ((m_psl == 3'd2) ? p : (m_psl == 3'd3) ? {p[0], sn_a[1]} : sn_a);
	wire [1:0] chk_c_n = (m_fmt == 3'd3) ? p :
	                     (m_fmt == 3'd4) ? ((m_psl == 3'd1) ? {1'b0, p[1]} : (m_psl == 3'd2) ? p : {p[0], sn_c[1]}) :
	                                       ((m_psl == 3'd2) ? p : (m_psl == 3'd3) ? {p[0], sn_c[1]} : sn_c);
	wire [127:0] raw_xa_128, raw_xc_128;
	genvar gc128;
	generate
		for (gc128 = 0; gc128 < 8; gc128 = gc128 + 1) begin : g_chk128
			reg [15:0] xas_m, xcs_m;
			wire [1:0] ca_s_l = ca_sl_rep[gc128*2 +: 2];
			wire [1:0] cc_s_l = cc_sl_rep[gc128*2 +: 2];
			always @(*) begin
				case (ca_s_l)
				2'd0: xas_m = s_in[  0 + gc128*16 +: 16];
				2'd1: xas_m = s_in[128 + gc128*16 +: 16];
				2'd2: xas_m = s_in[256 + gc128*16 +: 16];
				default: xas_m = s_in[384 + gc128*16 +: 16];
				endcase
				case (cc_s_l)
				2'd0: xcs_m = s_in[  0 + gc128*16 +: 16];
				2'd1: xcs_m = s_in[128 + gc128*16 +: 16];
				2'd2: xcs_m = s_in[256 + gc128*16 +: 16];
				default: xcs_m = s_in[384 + gc128*16 +: 16];
				endcase
			end
			assign raw_xa_128[gc128*16 +: 16] = xas_m;
			assign raw_xc_128[gc128*16 +: 16] = xcs_m;
		end
	endgenerate

	wire [31:0] raw_xa, raw_xc;
	genvar grx;
	generate
		for (grx = 0; grx < 8; grx = grx + 1) begin : g_rx_b0
			wire [3:0] ia_s_l = ia_s_rep[grx*4 +: 4];
			wire [3:0] ic_s_l = ic_s_rep[grx*4 +: 4];
			wire [2:0] ia_ha_l = ia_h_ra_rep[(grx/2)*3 +: 3];
			wire [2:0] ia_hb_l = ia_h_rb_rep[(grx/2)*3 +: 3];
			wire [2:0] ic_ha_l = ic_h_ra_rep[(grx/2)*3 +: 3];
			wire [2:0] ic_hb_l = ic_h_rb_rep[(grx/2)*3 +: 3];
			wire [1:0] ia_fa_l = (grx < 4) ? ia_f_ra[1:0] : ia_f_ra2[1:0];
			wire [1:0] ia_fb_l = (grx < 4) ? ia_f_rb[1:0] : ia_f_rb2[1:0];
			wire [1:0] ic_fa_l = (grx < 4) ? ic_f_ra[1:0] : ic_f_ra2[1:0];
			wire [1:0] ic_fb_l = (grx < 4) ? ic_f_rb[1:0] : ic_f_rb2[1:0];
			assign raw_xa[grx] = (m_fmt == 3'd3) ? r_xa_128[{ia_s_l, grx[2:0]}] :
			                     (m_fmt == 3'd4) ? r_xa_128[{ia_ha_l, 1'b0, grx[2:0]}] :
			                                       r_xa_128[{ia_fa_l, 2'b00, grx[2:0]}];
			assign raw_xa[8+grx] = (m_fmt == 3'd3) ? 1'b0 :
			                       (m_fmt == 3'd4) ? r_xa_128[{ia_hb_l, 1'b1, grx[2:0]}] :
			                                         r_xa_128[{ia_fb_l, 2'b01, grx[2:0]}];
			assign raw_xc[grx] = (m_fmt == 3'd3) ? r_xc_128[{ic_s_l, grx[2:0]}] :
			                     (m_fmt == 3'd4) ? r_xc_128[{ic_ha_l, 1'b0, grx[2:0]}] :
			                                       r_xc_128[{ic_fa_l, 2'b00, grx[2:0]}];
			assign raw_xc[8+grx] = (m_fmt == 3'd3) ? 1'b0 :
			                       (m_fmt == 3'd4) ? r_xc_128[{ic_hb_l, 1'b1, grx[2:0]}] :
			                                         r_xc_128[{ic_fb_l, 2'b01, grx[2:0]}];
		end
	endgenerate
	assign raw_xa[19:16] = (m_fmt == 3'd3 || m_fmt == 3'd4) ? 4'd0 : r_xa_128[{ia_f_rc[1:0],  5'b10000} +: 4];
	assign raw_xa[23:20] = (m_fmt == 3'd3 || m_fmt == 3'd4) ? 4'd0 : r_xa_128[{ia_f_rc2[1:0], 5'b10100} +: 4];
	assign raw_xa[27:24] = (m_fmt == 3'd3 || m_fmt == 3'd4) ? 4'd0 : r_xa_128[{ia_f_rd[1:0],  5'b11000} +: 4];
	assign raw_xa[31:28] = (m_fmt == 3'd3 || m_fmt == 3'd4) ? 4'd0 : r_xa_128[{ia_f_rd2[1:0], 5'b11100} +: 4];
	assign raw_xc[19:16] = (m_fmt == 3'd3 || m_fmt == 3'd4) ? 4'd0 : r_xc_128[{ic_f_rc[1:0],  5'b10000} +: 4];
	assign raw_xc[23:20] = (m_fmt == 3'd3 || m_fmt == 3'd4) ? 4'd0 : r_xc_128[{ic_f_rc2[1:0], 5'b10100} +: 4];
	assign raw_xc[27:24] = (m_fmt == 3'd3 || m_fmt == 3'd4) ? 4'd0 : r_xc_128[{ic_f_rd[1:0],  5'b11000} +: 4];
	assign raw_xc[31:28] = (m_fmt == 3'd3 || m_fmt == 3'd4) ? 4'd0 : r_xc_128[{ic_f_rd2[1:0], 5'b11100} +: 4];
	wire [31:0] unused_if_hi = {ia_f_ra[3:2], ia_f_rb[3:2], ia_f_rc[3:2], ia_f_rd[3:2],
	                            ic_f_ra[3:2], ic_f_rb[3:2], ic_f_rc[3:2], ic_f_rd[3:2],
	                            ia_f_ra2[3:2], ia_f_rb2[3:2], ia_f_rc2[3:2], ia_f_rd2[3:2],
	                            ic_f_ra2[3:2], ic_f_rb2[3:2], ic_f_rc2[3:2], ic_f_rd2[3:2]};

	/* 2-stage fp16 -> fp32 with denormal normalization (<= 8 cmos3 per stage). */
	function [3:0] fp16_lz;
		input [9:0] m;
		casez (m)
		10'b1?????????: fp16_lz = 4'd0;
		10'b01????????: fp16_lz = 4'd1;
		10'b001???????: fp16_lz = 4'd2;
		10'b0001??????: fp16_lz = 4'd3;
		10'b00001?????: fp16_lz = 4'd4;
		10'b000001????: fp16_lz = 4'd5;
		10'b0000001???: fp16_lz = 4'd6;
		10'b00000001??: fp16_lz = 4'd7;
		10'b000000001?: fp16_lz = 4'd8;
		default:        fp16_lz = 4'd9;
		endcase
	endfunction
	wire [3:0] ha_lz_w = fp16_lz(r_xa[9:0]);
	wire [3:0] hc_lz_w = fp16_lz(r_xc[9:0]);
	wire [3:0] ha_lz1_w, hc_lz1_w;
	wire [9:0] ha_fr_w, hc_fr_w;
	wire [7:0] ha_ed_w, ha_en_w, hc_ed_w, hc_en_w;
	wire [5:0] h2f_co_unused;
	am_add #(.W(4)) u_halz (.a(r_ha_lz0), .b(4'd0), .ci(1'b1), .s(ha_lz1_w), .co(h2f_co_unused[0]));
	am_shift #(.W(10), .SW(4), .DIR(2)) u_hafr (.a(r_ha_man0), .amt(ha_lz1_w), .left(1'b1), .arith(1'b0), .y(ha_fr_w));
	am_sub #(.W(8)) u_haed (.a(8'd112), .b({4'd0, r_ha_lz0}), .bi(1'b0), .d(ha_ed_w), .bo(h2f_co_unused[1]));
	am_add #(.W(8)) u_haen (.a({3'd0, r_ha_exp0}), .b(8'd112), .ci(1'b0), .s(ha_en_w), .co(h2f_co_unused[2]));
	am_add #(.W(4)) u_hclz (.a(r_hc_lz0), .b(4'd0), .ci(1'b1), .s(hc_lz1_w), .co(h2f_co_unused[3]));
	am_shift #(.W(10), .SW(4), .DIR(2)) u_hcfr (.a(r_hc_man0), .amt(hc_lz1_w), .left(1'b1), .arith(1'b0), .y(hc_fr_w));
	am_sub #(.W(8)) u_hced (.a(8'd112), .b({4'd0, r_hc_lz0}), .bi(1'b0), .d(hc_ed_w), .bo(h2f_co_unused[4]));
	am_add #(.W(8)) u_hcen (.a({3'd0, r_hc_exp0}), .b(8'd112), .ci(1'b0), .s(hc_en_w), .co(h2f_co_unused[5]));
	wire [31:0] ha = r_ha_exp_sp0 ? ((r_ha_man0 != 10'd0) ? 32'h7FC00000 : {r_ha_sign0, 31'h7F800000}) :
		r_ha_zero0 ? ((r_ha_man0 == 10'd0) ? {r_ha_sign0, 31'd0} : {r_ha_sign0, ha_ed_w, ha_fr_w, 13'd0}) :
		{r_ha_sign0, ha_en_w, r_ha_man0, 13'd0};
	wire [31:0] hc = r_hc_exp_sp0 ? ((r_hc_man0 != 10'd0) ? 32'h7FC00000 : {r_hc_sign0, 31'h7F800000}) :
		r_hc_zero0 ? ((r_hc_man0 == 10'd0) ? {r_hc_sign0, 31'd0} : {r_hc_sign0, hc_ed_w, hc_fr_w, 13'd0}) :
		{r_hc_sign0, hc_en_w, r_hc_man0, 13'd0};
	wire [31:0] xa = (m_fmt == 3'd3) ? r_srgb_a : (m_fmt == 3'd4) ? ha : r_xa;
	wire [31:0] xc = (m_fmt == 3'd3) ? r_srgb_c : (m_fmt == 3'd4) ? hc : r_xc;
	/* The fma: fb is 1.0 or 0.25 (a significand of 2^23), so the product of
	 * the significands is fa's shifted (no multiplier). */
	wire [31:0] fr;
	am_fp_fma_p #(.LAT(16)) u_fma (.clk(clk), .rst_n(rst_fma_n), .en(1'b1), .a0(r_fa), .b0(r_fb), .c0(r_fc), .rm(3'd0), .noc(1'b0),
		.p({1'b0, r_fa_nrm ? {1'b1, r_fa[22:0]} : 24'd0, 23'd0}), .r(fr));

	/*
	 * 4-cycle pipelined fp32 -> fp16 conversion (exact match to am_fp_f2h)
	 * so every stage stays <= 12 cmos3 levels instead of 63 cmos3.
	 */
	wire [23:0] fh_m = {1'b1, r_final[22:0]};
	wire [11:0] fh_q_w;
	wire [4:0] fh_sh_w, fh_sh1_w;
	wire [5:0] fh_co_unused;
	am_add #(.W(12)) u_fh_q (.a({1'b0, fh_m[23:13]}), .b(12'd0),
		.ci(r_final[12] && (r_final[11:0] != 12'd0 || r_final[13])), .s(fh_q_w), .co(fh_co_unused[0]));
	am_sub #(.W(5)) u_fh_sh (.a(5'd30), .b(r_final[27:23]), .bi(1'b0), .d(fh_sh_w), .bo(fh_co_unused[1]));
	am_sub #(.W(5)) u_fh_sh1 (.a(5'd29), .b(r_final[27:23]), .bi(1'b0), .d(fh_sh1_w), .bo(fh_co_unused[2]));

	reg        fh0_sign_r, fh0_ef_r, fh0_mnz_r, fh0_ge113_r, fh0_gt142_r, fh0_le101_r;
	reg [11:0] fh0_q_r;
	(* keep = "true", dont_touch = "true" *) reg [74:0] fh0_sh_rep;
	(* keep = "true", dont_touch = "true" *) reg [29:0] fh0_sh1_rep;
	(* keep = "true", dont_touch = "true" *) reg [4:0]  fh0_sh1_rc;
	wire [7:0] fh_ex_w;
	wire [14:0] fh_ds_lo_w;
	wire [23:0] fh_hi_w;
	wire [7:0]  fh_ds_top_unused = 8'd0;
	am_sub #(.W(8)) u_fh_ex (.a(r_final[30:23]), .b(fh0_q_r[11] ? 8'd111 : 8'd112), .bi(1'b0),
		.d(fh_ex_w), .bo(fh_co_unused[3]));
	genvar gds;
	generate
		for (gds = 0; gds < 15; gds = gds + 1) begin : g_fh_ds
			wire [23:0] ds_b;
			am_shift #(.W(24), .SW(5), .DIR(1)) u_fh_ds (.a(fh_m), .amt(fh0_sh_rep[gds*5 +: 5]), .left(1'b0), .arith(1'b0), .y(ds_b));
			assign fh_ds_lo_w[gds] = ds_b[gds];
		end
	endgenerate
	genvar ghi;
	generate
		for (ghi = 0; ghi < 24; ghi = ghi + 1) begin : g_fh_hi
			wire [4:0] sh1_l = fh0_sh1_rep[(ghi/4)*5 +: 5];
			assign fh_hi_w[ghi] = (ghi[4:0] >= sh1_l);
		end
	endgenerate
	wire [23:0] fh_hi_unused = 24'd0;

	reg [7:0]  fh1_ex_r;
	reg [14:0] fh1_ds_r;
	reg [23:0] fh1_hi_r;
	reg        fh1_g_r;
	wire fh2_st_w = (fh_m & ~fh1_hi_r) != 24'd0;
	wire fh2_rnd_w = fh1_g_r && (fh2_st_w || fh1_ds_r[0]);

	reg [14:0] fh2_ds_r;
	reg        fh2_rnd_r, fh2_ovf_r;
	wire [14:0] fh3_dr_w;
	am_add #(.W(15)) u_fh_dr (.a(fh2_ds_r), .b(15'd0), .ci(fh2_rnd_r), .s(fh3_dr_w), .co(fh_co_unused[4]));
	assign fh_co_unused[5] = 1'b0;

	reg [15:0] fh_r;
	wire [15:0] fh_mux_w = fh0_ef_r ? (fh0_mnz_r ? 16'h7E00 : {fh0_sign_r, 15'h7C00}) :
		fh0_ge113_r ? (fh2_ovf_r ? {fh0_sign_r, 15'h7C00} :
			{fh0_sign_r, fh1_ex_r[4:0], fh0_q_r[11:10] != 2'b01 ? 10'd0 : fh0_q_r[9:0]}) :
		fh0_le101_r ? {fh0_sign_r, 15'd0} : {fh0_sign_r, fh3_dr_w};
	wire [15:0] fh = fh_r;
	wire lastj = j == cpp_last_r;
	wire lastp = {1'b0, p} == n_last_r;

	/* The sRGB encoder. */
	wire e_ready, e_valid;
	wire [7:0] e_code;
	atg_fmt_srgbenc enc (
		.clk(clk), .rst_n(rst_enc_n), .i_valid(st == ENC_START),
		.i_ready(e_ready), .i_x(r_final), .o_valid(e_valid), .o_ready(st == ENC), .o_code(e_code)
	);

	/* sRGB alpha: byte 3, 2-stage pipelined UNORM8 average of the four samples, ties to even. */
	wire [39:0] ac2_s_w, ac2_c_w;
	wire [31:0] aq_w;	/* pixel q's at bits 8 q */

	genvar q;
	generate
		for (q = 0; q < 4; q = q + 1) begin : g_alpha
			wire [9:0] aw0 = {2'd0, s_in[8 * (4 * (4 * q) + 3) +: 8]};
			wire [9:0] aw1 = {2'd0, s_in[8 * (4 * (4 * q + 1) + 3) +: 8]};
			wire [9:0] aw2 = {2'd0, s_in[8 * (4 * (4 * q + 2) + 3) +: 8]};
			wire [9:0] aw3 = {2'd0, s_in[8 * (4 * (4 * q + 3) + 3) +: 8]};
			wire [9:0] ac1_s = aw0 ^ aw1 ^ aw2;
			wire [9:0] ac1_c = {((aw0[8:0] & aw1[8:0]) | (aw1[8:0] & aw2[8:0]) | (aw0[8:0] & aw2[8:0])), 1'b0};
			assign ac2_s_w[q*10 +: 10] = ac1_s ^ ac1_c ^ aw3;
			assign ac2_c_w[q*10 +: 10] = {((ac1_s[8:0] & ac1_c[8:0]) | (ac1_c[8:0] & aw3[8:0]) | (ac1_s[8:0] & aw3[8:0])), 1'b0};
			wire [9:0] ac2_s = aq_s_r[q*10 +: 10];
			wire [9:0] ac2_c = aq_c_r[q*10 +: 10];
			wire [9:0] asum, asum_p4;
			wire [1:0] a_co_unused;
			am_add #(.W(10)) a_s (.a(ac2_s), .b(ac2_c), .ci(1'b0), .s(asum), .co(a_co_unused[0]));
			wire [7:0] ap4_s = ac2_s[9:2] ^ ac2_c[9:2] ^ 8'd1;
			wire [7:0] ap4_c = {((ac2_s[8:2] & ac2_c[8:2]) | (ac2_s[8:2] & 7'd1) | (ac2_c[8:2] & 7'd1)), 1'b0};
			am_add #(.W(10)) a_sp4 (.a({ap4_s, ac2_s[1:0]}), .b({ap4_c, ac2_c[1:0]}), .ci(1'b0), .s(asum_p4), .co(a_co_unused[1]));
			assign aq_w[8 * q +: 8] = (asum[1] && (asum[0] || asum[2])) ? asum_p4[9:2] : asum[9:2];

			wire unused_ok = &{1'b0, a_co_unused, asum_p4[1:0]};
		end
	endgenerate

	assign i_ready = (st_out_r == IDLE);
	assign o_valid = (st_out_r == OUT);

	/* The channel's result goes in, at its place in the output (as the samples' places, sample 0). */
	wire take = (st == COMMIT) || (st == ENC && e_valid);
	wire [2:0] j_inc;
	wire [1:0] p_inc, step_inc;
	wire [2:0] out_co_unused;
	integer k;

	am_add #(.W(3)) a_j (.a(j), .b(3'd0), .ci(1'b1), .s(j_inc), .co(out_co_unused[0]));
	am_add #(.W(2)) a_p (.a(p), .b(2'd0), .ci(1'b1), .s(p_inc), .co(out_co_unused[1]));
	am_add #(.W(2)) a_step (.a(step_c), .b(2'd0), .ci(1'b1), .s(step_inc), .co(out_co_unused[2]));

	wire [2:0] h_idx = (m_psl_c == 3'd1) ? {1'b0, p_c} :
	                   (m_psl_c == 3'd2) ? {p_c, j_c[0]} :
	                   {p_c[0], j_c[1:0]};
	wire [1:0] w_idx = (m_psl_c == 3'd2) ? p_c :
	                   (m_psl_c == 3'd3) ? {p_c[0], j_c[0]} :
	                   j_c[1:0];

	/* Datapath s_in captures in_s continuously while in IDLE; freezes on IDLE->RUN edge (zero i_valid/i_ready FO). */
	genvar gsin;
	generate
		for (gsin = 0; gsin < 32; gsin = gsin + 1) begin : g_sin_sl
			always @(posedge clk) begin
				if (st_idle_sin[gsin])
					s_in[gsin*16 +: 16] <= in_s[gsin*16 +: 16];
			end
		end
	endgenerate

	always @(posedge clk) begin
		r_xa_128 <= raw_xa_128;
		r_xc_128 <= raw_xc_128;
		r_srgb_a_rom <= atg_srgb_dec(r_xa[7:0]);
		r_srgb_c_rom <= atg_srgb_dec(r_xc[7:0]);
		r_srgb_a <= r_srgb_a_rom;
		r_srgb_c <= r_srgb_c_rom;
		aq_s_r <= ac2_s_w;
		aq_c_r <= ac2_c_w;
		aq_r <= aq_w;
		r_ha_exp_sp0 <= (r_xa[14:10] == 5'd31);
		r_ha_zero0   <= (r_xa[14:10] == 5'd0);
		r_ha_sign0   <= r_xa[15];
		r_ha_man0    <= r_xa[9:0];
		r_ha_exp0    <= r_xa[14:10];
		r_ha_lz0     <= ha_lz_w;
		r_hc_exp_sp0 <= (r_xc[14:10] == 5'd31);
		r_hc_zero0   <= (r_xc[14:10] == 5'd0);
		r_hc_sign0   <= r_xc[15];
		r_hc_man0    <= r_xc[9:0];
		r_hc_exp0    <= r_xc[14:10];
		r_hc_lz0     <= hc_lz_w;
		r_dec_a  <= xa;
		r_dec_c  <= xc;
	end

	always @(posedge clk or negedge rst_ctl_n) begin
		if (!rst_ctl_n) begin
			st <= IDLE;
			st_out_r <= IDLE;
			st_idle_sin <= 32'hFFFFFFFF;
			r_clr_out <= 16'd0;
			r_out_e_sel <= 16'd0;
			r_out_h_sel <= 16'd0;
			r_out_w_sel <= 4'd0;
			r_out_a_sel <= 4'd0;
			r_out_commit_e <= 1'b0;
			r_out_commit_h <= 1'b0;
			r_out_commit_w <= 1'b0;
			m_fmt <= 3'd0;
			m_fmt_c <= 3'd0;
			m_psl <= 3'd0;
			m_psl_c <= 3'd0;
			m_n <= 3'd0;
			cpp_last_r <= 3'd0;
			n_last_r <= 3'd0;
			p <= 2'd0;
			p_c <= 2'd0;
			j <= 3'd0;
			j_c <= 3'd0;
			j_a <= 3'd0;
			j_c_i <= 3'd0;
			step <= 2'd0;
			step_c <= 2'd0;
			step_i <= 2'd0;
			step_f0 <= 2'd0;
			step_f1 <= 2'd0;
			step_s <= 2'd0;
			step_fa_rep <= 8'd0;
			fma_wait <= 5'd0;
			r01 <= 32'd0;
			r23 <= 32'd0;
			sm <= 32'd0;
			r_final <= 32'd0;
			r_fa <= 32'd0;
			r_fa_nrm <= 1'b0;
			r_fb <= 32'd0;
			r_fc <= 32'd0;
			r_xa <= 32'd0;
			r_xc <= 32'd0;
			ia_s_rep <= 32'd0;
			ic_s_rep <= 32'd0;
			ia_h_ra_rep <= 12'd0;
			ia_h_rb_rep <= 12'd0;
			ic_h_ra_rep <= 12'd0;
			ic_h_rb_rep <= 12'd0;
			ia_f_ra <= 4'd0; ia_f_rb <= 4'd0; ia_f_rc <= 4'd0; ia_f_rd <= 4'd0;
			ic_f_ra <= 4'd0; ic_f_rb <= 4'd0; ic_f_rc <= 4'd0; ic_f_rd <= 4'd0;
			ia_f_ra2 <= 4'd0; ia_f_rb2 <= 4'd0; ia_f_rc2 <= 4'd0; ia_f_rd2 <= 4'd0;
			ic_f_ra2 <= 4'd0; ic_f_rb2 <= 4'd0; ic_f_rc2 <= 4'd0; ic_f_rd2 <= 4'd0;
			ca_sl_rep <= 16'd0;
			cc_sl_rep <= 16'd0;
			fh0_sign_r <= 1'b0;
			fh0_ef_r <= 1'b0;
			fh0_mnz_r <= 1'b0;
			fh0_ge113_r <= 1'b0;
			fh0_gt142_r <= 1'b0;
			fh0_le101_r <= 1'b0;
			fh0_q_r <= 12'd0;
			fh0_sh_rep <= 75'd0;
			fh0_sh1_rep <= 30'd0;
			fh0_sh1_rc <= 5'd0;
			fh1_ex_r <= 8'd0;
			fh1_ds_r <= 15'd0;
			fh1_hi_r <= 24'd0;
			fh1_g_r <= 1'b0;
			fh2_ds_r <= 15'd0;
			fh2_rnd_r <= 1'b0;
			fh2_ovf_r <= 1'b0;
			fh_r <= 16'd0;
			out_p <= 128'd0;
		end else begin
			r_clr_out <= 16'd0;
			r_out_commit_e <= 1'b0;
			r_out_commit_h <= 1'b0;
			r_out_commit_w <= 1'b0;
			case (st)
			IDLE: if (i_valid) begin
				m_fmt <= fmt;
				m_fmt_c <= fmt;
				m_psl <= psl;
				m_psl_c <= psl;
				m_n <= npx;
				cpp_last_r <= cpp_last_in;
				n_last_r <= n_last_in;
				p <= 2'd0;
				p_c <= 2'd0;
				j <= 3'd0;
				j_c <= 3'd0;
				j_a <= 3'd0;
				j_c_i <= 3'd0;
				step <= 2'd0;
				step_c <= 2'd0;
				step_i <= 2'd0;
				step_f0 <= 2'd0;
				step_f1 <= 2'd0;
				step_s <= 2'd0;
				step_fa_rep <= 8'd0;
				fma_wait <= 5'd0;
				st <= RUN;
				st_out_r <= RUN;
				st_idle_sin <= 32'd0;
			end
			RUN: begin
				case (fma_wait)
				5'd0: begin
					if (step_c == 2'd0 && p_c == 2'd0 && j_c == 3'd0)
						r_clr_out <= 16'hFFFF;
					ia_s_rep <= {8{ia_s[3:0]}};
					ic_s_rep <= {8{ic_s[3:0]}};
					ia_h_ra_rep <= {4{ia_h[2:0]}};
					ia_h_rb_rep <= {4{ia_h[2:0]}};
					ic_h_ra_rep <= {4{ic_h[2:0]}};
					ic_h_rb_rep <= {4{ic_h[2:0]}};
					ia_f_ra <= ia_f; ia_f_rb <= ia_f; ia_f_rc <= ia_f; ia_f_rd <= ia_f;
					ic_f_ra <= ic_f; ic_f_rb <= ic_f; ic_f_rc <= ic_f; ic_f_rd <= ic_f;
					ia_f_ra2 <= ia_f; ia_f_rb2 <= ia_f; ia_f_rc2 <= ia_f; ia_f_rd2 <= ia_f;
					ic_f_ra2 <= ic_f; ic_f_rb2 <= ic_f; ic_f_rc2 <= ic_f; ic_f_rd2 <= ic_f;
					ca_sl_rep <= {8{chk_a_n}};
					cc_sl_rep <= {8{chk_c_n}};
					fma_wait <= 5'd1;
				end
				5'd1: begin
					/* r_xa_128 / r_xc_128 capture 128b chunk this edge */
					fma_wait <= 5'd2;
				end
				5'd2: begin
					r_xa <= raw_xa;
					r_xc <= raw_xc;
					fma_wait <= 5'd3;
				end
				5'd3: begin
					/* r_srgb_*_rom and r_h*_0 capture this edge */
					fma_wait <= 5'd4;
				end
				5'd4: begin
					/* r_srgb_* <= r_srgb_*_rom and ha/hc ready on this edge */
					fma_wait <= 5'd5;
				end
				5'd5: begin
					/* r_dec_a / r_dec_c capture decoded fp32 this edge */
					fma_wait <= 5'd6;
				end
				5'd6: begin : b_load_fma
					reg [31:0] nxt_fa;
					reg [1:0] sfa0, sfa1, sfa2, sfa3;
					sfa0 = step_fa_rep[1:0];
					sfa1 = step_fa_rep[3:2];
					sfa2 = step_fa_rep[5:4];
					sfa3 = step_fa_rep[7:6];
					nxt_fa[ 7: 0] = sfa0[1] ? (sfa0[0] ? sm[ 7: 0] : r01[ 7: 0]) : r_dec_a[ 7: 0];
					nxt_fa[15: 8] = sfa1[1] ? (sfa1[0] ? sm[15: 8] : r01[15: 8]) : r_dec_a[15: 8];
					nxt_fa[23:16] = sfa2[1] ? (sfa2[0] ? sm[23:16] : r01[23:16]) : r_dec_a[23:16];
					nxt_fa[31:24] = sfa3[1] ? (sfa3[0] ? sm[31:24] : r01[31:24]) : r_dec_a[31:24];
					r_fa <= nxt_fa;
					r_fa_nrm <= (nxt_fa[30:23] != 8'd0);
					r_fb <= step_f0 == 2'd3 ? QUARTER : ONE;
					r_fc <= step_f1[1] ? (step_f1[0] ? 32'h80000000 : r23) : r_dec_c;
					fma_wait <= 5'd7;
				end
				5'd7:  fma_wait <= 5'd8;
				5'd8:  fma_wait <= 5'd9;
				5'd9:  fma_wait <= 5'd10;
				5'd10: fma_wait <= 5'd11;
				5'd11: fma_wait <= 5'd12;
				5'd12: fma_wait <= 5'd13;
				5'd13: fma_wait <= 5'd14;
				5'd14: fma_wait <= 5'd15;
				5'd15: fma_wait <= 5'd16;
				5'd16: fma_wait <= 5'd17;
				5'd17: fma_wait <= 5'd18;
				5'd18: fma_wait <= 5'd19;
				5'd19: fma_wait <= 5'd20;
				5'd20: fma_wait <= 5'd21;
				5'd21: fma_wait <= 5'd22;
				5'd22: fma_wait <= 5'd23;
				5'd23: begin
					fma_wait <= 5'd0;
					if (step_s == 2'd0) begin
						r01 <= fr;
						step <= step_inc;
						step_c <= step_inc;
						step_i <= step_inc;
						step_f0 <= step_inc;
						step_f1 <= step_inc;
						step_s <= step_inc;
						step_fa_rep <= {4{step_inc}};
					end else if (step_s == 2'd1) begin
						r23 <= fr;
						step <= step_inc;
						step_c <= step_inc;
						step_i <= step_inc;
						step_f0 <= step_inc;
						step_f1 <= step_inc;
						step_s <= step_inc;
						step_fa_rep <= {4{step_inc}};
					end else if (step_s == 2'd2) begin
						sm <= fr;
						step <= step_inc;
						step_c <= step_inc;
						step_i <= step_inc;
						step_f0 <= step_inc;
						step_f1 <= step_inc;
						step_s <= step_inc;
						step_fa_rep <= {4{step_inc}};
					end else begin
						r_final <= fr;
						step <= 2'd0;
						step_c <= 2'd0;
						step_i <= 2'd0;
						step_f0 <= 2'd0;
						step_f1 <= 2'd0;
						step_s <= 2'd0;
						step_fa_rep <= 8'd0;
						if (m_fmt_c == 3'd3) begin
							st <= ENC_START;
						end else if (m_fmt_c == 3'd4) begin
							st <= FH0;
						end else begin
							st <= COMMIT;
							r_out_commit_w <= 1'b1;
							r_out_w_sel <= {w_idx == 2'd3, w_idx == 2'd2, w_idx == 2'd1, w_idx == 2'd0};
						end
					end
				end
				default: fma_wait <= 5'd0;
				endcase
			end
			FH0: begin
				fh0_sign_r  <= r_final[31];
				fh0_ef_r    <= (r_final[30:23] == 8'hFF);
				fh0_mnz_r   <= (r_final[22:0] != 23'd0);
				fh0_ge113_r <= (r_final[30:23] >= 8'd113);
				fh0_gt142_r <= (r_final[30:23] > 8'd142);
				fh0_le101_r <= (r_final[30:23] <= 8'd101);
				fh0_q_r     <= fh_q_w;
				fh0_sh_rep  <= {15{fh_sh_w}};
				fh0_sh1_rep <= {6{fh_sh1_w}};
				fh0_sh1_rc  <= fh_sh1_w;
				st <= FH1;
			end
			FH1: begin
				fh1_ex_r <= fh_ex_w;
				fh1_ds_r <= fh_ds_lo_w;
				fh1_hi_r <= fh_hi_w;
				fh1_g_r  <= fh_m[fh0_sh1_rc];
				st <= FH2;
			end
			FH2: begin
				fh2_ds_r  <= fh1_ds_r;
				fh2_rnd_r <= fh2_rnd_w;
				fh2_ovf_r <= (fh1_ex_r >= 8'd31) || fh0_gt142_r;
				st <= FH3;
			end
			FH3: begin
				fh_r <= fh_mux_w;
				st <= COMMIT;
				r_out_commit_h <= 1'b1;
				for (k = 0; k < 16; k = k + 1)
					r_out_h_sel[k] <= ({1'b0, h_idx} == k[3:0]);
			end
			ENC_START: begin
				st <= ENC;
				for (k = 0; k < 16; k = k + 1)
					r_out_e_sel[k] <= ({p_c, j_c[1:0]} == k[3:0]);
				for (k = 0; k < 4; k = k + 1)
					r_out_a_sel[k] <= (lastj && lastp && (k < m_n));
			end
			ENC: ;
			COMMIT: ;
			default: if (o_ready) begin
				st <= IDLE;
				st_out_r <= IDLE;
				st_idle_sin <= 32'hFFFFFFFF;
			end
			endcase
			for (k = 0; k < 16; k = k + 1) begin
				if (r_clr_out[k])
					out_p[8*k +: 8] <= 8'd0;
			end
			if (st == ENC && e_valid) begin
				for (k = 0; k < 16; k = k + 1)
					if (r_out_e_sel[k]) out_p[8*k +: 8] <= e_code;
				for (k = 0; k < 4; k = k + 1)
					if (r_out_a_sel[k]) out_p[8*(4*k+3) +: 8] <= aq_r[8*k +: 8];
			end
			if (r_out_commit_h) begin
				for (k = 0; k < 8; k = k + 1)
					if (r_out_h_sel[k]) out_p[16*k +: 16] <= fh;
			end
			if (r_out_commit_w) begin
				for (k = 0; k < 4; k = k + 1)
					if (r_out_w_sel[k]) out_p[32*k +: 32] <= r_final;
			end
			if (take) begin
				fma_wait <= 5'd0;
				j <= lastj ? 3'd0 : j_inc;
				j_c <= lastj ? 3'd0 : j_inc;
				j_a <= lastj ? 3'd0 : j_inc;
				j_c_i <= lastj ? 3'd0 : j_inc;
				if (lastj) begin
					p <= p_inc;
					p_c <= p_inc;
				end
				step <= 2'd0;
				step_c <= 2'd0;
				step_i <= 2'd0;
				step_f0 <= 2'd0;
				step_f1 <= 2'd0;
				step_s <= 2'd0;
				step_fa_rep <= 8'd0;
				if (lastj && lastp) begin
					st <= OUT;
					st_out_r <= OUT;
				end else begin
					st <= RUN;
				end
			end
		end
	end

	wire unused_ok = &{1'b0, e_ready, idx_co_unused, n_co_unused, out_co_unused, fh_co_unused, h2f_co_unused,
		fh_ds_top_unused, fh_hi_unused, unused_if_hi, step, ia_h[4:3], ic_h[4:3],
		r_out_commit_e, r_out_h_sel[15:8], ta_ps[0], tc_ps[0], m_n};
endmodule

`default_nettype wire
