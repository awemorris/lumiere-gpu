/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_etc: the ETC2 and EAC block decoder of the TU (VkFormat 147-156,
 * docs/ghci.md section 8.5): one 4 x 4 block and the
 * texel's column s and row t in it to that texel, written from the
 * Khronos Data Format Specification's ETC2 and EAC text (the reference model etcmodel
 * is the reference, bit for bit).  Pipelined: the inputs in cycle 0,
 * o_kind and o_texel in cycle 4 (registers), one texel a cycle; E0 the
 * words; E1 the mode, the colours and the modifier, EAC's modifier; E1b
 * planar's terms, EAC's modifier times the multiplier; E2 the sums and the
 * clamps.
 *
 * i_fmt = VkFormat - 147: 0 ETC2_R8G8B8_UNORM, 1 its SRGB, 2
 * ETC2_R8G8B8A1_UNORM, 3 its SRGB, 4 ETC2_R8G8B8A8_UNORM, 5 its SRGB, 6
 * EAC_R11_UNORM, 7 EAC_R11_SNORM, 8 EAC_R11G11_UNORM, 9 EAC_R11G11_SNORM.
 * The block's bytes as stored (byte 0 in [7:0]); each 64-bit half is the
 * big-endian integer of its eight bytes.  The colour modes individual,
 * differential, T, H and planar; RGB8A1 without the individual mode, its
 * opaque bit and transparent index 2 (0, 0, 0, 0); RGBA8's alpha block
 * first; EAC R11 base x 8 + 4 + modifier x multiplier x 8 (multiplier 0:
 * the modifier alone), signed base x 8 + modifier x multiplier x 8 (base
 * -128 as -127), clamped to [0, 2047] and [-1023, 1023].
 * o_kind: 0 RGBA8 UNORM, 1 RGBA8 with sRGB R, G, B, 2 unsigned 11-bit, 3
 * signed 11-bit; o_texel: R in [7:0], G [15:8], B [23:16], A [31:24]
 * (alpha 255 without alpha), or R in [10:0], G in [26:16] (two's
 * complement for kind 3; G 0 for one channel).  i_fmt 10-15: 0, kind 0.
 * See spec/gpu/tu/atg_tu_etc.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_etc (
	input wire clk,
	input wire rst_n,
	input wire [3:0] i_fmt,
	input wire [127:0] i_block,
	input wire [1:0] i_s,
	input wire [1:0] i_t,
	output reg [1:0] o_kind,
	(* extract_reset = "no" *) output reg [31:0] o_texel
);
	integer c;


	function [7:0] clamp8;
		input signed [11:0] v;
		clamp8 = v < 0 ? 8'd0 : v > 255 ? 8'd255 : v[7:0];
	endfunction

	function [7:0] ext4;
		input [3:0] x;
		ext4 = {x, x};
	endfunction

	function [7:0] ext5;
		input [4:0] x;
		ext5 = {x, x[4:2]};
	endfunction

	function [7:0] ext6;
		input [5:0] x;
		ext6 = {x, x[5:4]};
	endfunction

	function [7:0] ext7;
		input [6:0] x;
		ext7 = {x, x[6]};
	endfunction

	/* The modifier pairs (a, b) of the individual and differential modes,
	 * and the distances of T and H. */
	function [15:0] mods;
		input [2:0] i;
		case (i)
		3'd0: mods = {8'd8, 8'd2};
		3'd1: mods = {8'd17, 8'd5};
		3'd2: mods = {8'd29, 8'd9};
		3'd3: mods = {8'd42, 8'd13};
		3'd4: mods = {8'd60, 8'd18};
		3'd5: mods = {8'd80, 8'd24};
		3'd6: mods = {8'd106, 8'd33};
		default: mods = {8'd183, 8'd47};
		endcase
	endfunction

	function [6:0] tdist;
		input [2:0] i;
		case (i)
		3'd0: tdist = 7'd3;
		3'd1: tdist = 7'd6;
		3'd2: tdist = 7'd11;
		3'd3: tdist = 7'd16;
		3'd4: tdist = 7'd23;
`ifdef MUT_ETC_TMODE
		3'd5: tdist = 7'd33;	/* a deliberate error (the TB must fail) */
`else
		3'd5: tdist = 7'd32;
`endif
		3'd6: tdist = 7'd41;
		default: tdist = 7'd64;
		endcase
	endfunction

	/* ---- E0: the block's two words, the colour block's word, pre-additions ---- */
	wire [63:0] wa_i = {
		i_block[7:0],
		i_block[15:8],
		i_block[23:16],
		i_block[31:24],
		i_block[39:32],
		i_block[47:40],
		i_block[55:48],
		i_block[63:56]
	};
	wire [63:0] wb_i = {
		i_block[71:64],
		i_block[79:72],
		i_block[87:80],
		i_block[95:88],
		i_block[103:96],
		i_block[111:104],
		i_block[119:112],
		i_block[127:120]
	};
	(* keep = "true", dont_touch = "true" *) wire rgbb_i_raw   = i_fmt == 4'd4 || i_fmt == 4'd5;	/* RGBA8: the colour block second */
	(* keep = "true", dont_touch = "true" *) wire rgbb_i_raw_b = i_fmt == 4'd4 || i_fmt == 4'd5;
	(* keep = "true", dont_touch = "true" *) wire rgbb_i_raw_c = i_fmt == 4'd4 || i_fmt == 4'd5;
	wire rgbb_i_eac = !rgbb_i_raw_c;

	/* Compute r2/g2/b2 (5b unsigned + 3b signed using 3b am_add + shallow upper bits -> cuts wa_i/wb_i FO) */
	wire [5:0] r2_wa, g2_wa, b2_wa, r2_wb, g2_wb, b2_wb;
	wire [5:0] d_nc;
	function [2:0] diff_hi3;
		input [1:0] ahi;
		input       bsgn;
		input       co3;
		reg inc, dec;
		begin
			inc = !bsgn && co3;
			dec = bsgn && !co3;
			diff_hi3[0] = ahi[0] ^ (inc || dec);
			diff_hi3[1] = inc ? (ahi[1] ^ ahi[0]) : dec ? (ahi[1] ^ !ahi[0]) : ahi[1];
			diff_hi3[2] = inc ? (ahi[1] && ahi[0]) : dec ? !(ahi[1] || ahi[0]) : 1'b0;
		end
	endfunction
	/* Compute r2/g2/b2 and g==0 diffs bitwise to keep wa_i[58]/wb_i[58] FO <= 12 */
	wire [2:0] r2a_p = wa_i[61:59] ^ wa_i[58:56], r2a_g = wa_i[61:59] & wa_i[58:56];
	wire r2a_c1 = r2a_g[0], r2a_c2 = r2a_g[1] | (r2a_p[1] & r2a_c1);
	wire [2:0] r2_wa_lo = {r2a_p[2] ^ r2a_c2, r2a_p[1] ^ r2a_c1, r2a_p[0]};
	assign d_nc[0] = r2a_g[2] | (r2a_p[2] & r2a_c2);

	wire [2:0] r2b_p = wb_i[61:59] ^ wb_i[58:56], r2b_g = wb_i[61:59] & wb_i[58:56];
	wire r2b_c1 = r2b_g[0], r2b_c2 = r2b_g[1] | (r2b_p[1] & r2b_c1);
	wire [2:0] r2_wb_lo = {r2b_p[2] ^ r2b_c2, r2b_p[1] ^ r2b_c1, r2b_p[0]};
	assign d_nc[3] = r2b_g[2] | (r2b_p[2] & r2b_c2);

	wire [2:0] g2_wa_lo, b2_wa_lo, g2_wb_lo, b2_wb_lo;
	am_add #(.W(3)) u_g2_a (.a(wa_i[53:51]), .b(wa_i[50:48]), .ci(1'b0), .s(g2_wa_lo), .co(d_nc[1]));
	am_add #(.W(3)) u_b2_a (.a(wa_i[45:43]), .b(wa_i[42:40]), .ci(1'b0), .s(b2_wa_lo), .co(d_nc[2]));
	am_add #(.W(3)) u_g2_b (.a(wb_i[53:51]), .b(wb_i[50:48]), .ci(1'b0), .s(g2_wb_lo), .co(d_nc[4]));
	am_add #(.W(3)) u_b2_b (.a(wb_i[45:43]), .b(wb_i[42:40]), .ci(1'b0), .s(b2_wb_lo), .co(d_nc[5]));
	assign r2_wa = {diff_hi3(wa_i[63:62], wa_i[58], d_nc[0]), r2_wa_lo};
	assign g2_wa = {diff_hi3(wa_i[55:54], wa_i[50], d_nc[1]), g2_wa_lo};
	assign b2_wa = {diff_hi3(wa_i[47:46], wa_i[42], d_nc[2]), b2_wa_lo};
	assign r2_wb = {diff_hi3(wb_i[63:62], wb_i[58], d_nc[3]), r2_wb_lo};
	assign g2_wb = {diff_hi3(wb_i[55:54], wb_i[50], d_nc[4]), g2_wb_lo};
	assign b2_wb = {diff_hi3(wb_i[47:46], wb_i[42], d_nc[5]), b2_wb_lo};

	function cmp_lt12;
		input [11:0] a;
		input [11:0] b;
		reg [2:0] lt4, eq4;
		integer k;
		begin
			for (k = 0; k < 3; k = k + 1) begin
				lt4[k] = a[k*4 +: 4] < b[k*4 +: 4];
				eq4[k] = a[k*4 +: 4] == b[k*4 +: 4];
			end
			cmp_lt12 = lt4[2] || (eq4[2] && (lt4[1] || (eq4[1] && lt4[0])));
		end
	endfunction
	wire [11:0] h_v1_a = {wa_i[62:59], wa_i[58:56], wa_i[52], wa_i[51], wa_i[49:47]};
	wire [11:0] h_v2_a = {wa_i[46:43], wa_i[42:39], wa_i[38:35]};
	wire hcmp_bo_a = cmp_lt12(h_v1_a, h_v2_a);

	wire [11:0] h_v1_b = {wb_i[62:59], wb_i[58:56], wb_i[52], wb_i[51], wb_i[49:47]};
	wire [11:0] h_v2_b = {wb_i[46:43], wb_i[42:39], wb_i[38:35]};
	wire hcmp_bo_b = cmp_lt12(h_v1_b, h_v2_b);

	wire [23:0] po_a = {ext6({wa_i[48], wa_i[44:43], wa_i[41:39]}), ext7({wa_i[56], wa_i[54:49]}), ext6(wa_i[62:57])};
	wire [23:0] ph_a = {ext6(wa_i[24:19]), ext7(wa_i[31:25]), ext6({wa_i[38:34], wa_i[32]})};
	wire [23:0] pv_a = {ext6(wa_i[5:0]), ext7(wa_i[12:6]), ext6(wa_i[18:13])};
	wire [23:0] po_b = {ext6({wb_i[48], wb_i[44:43], wb_i[41:39]}), ext7({wb_i[56], wb_i[54:49]}), ext6(wb_i[62:57])};
	wire [23:0] ph_b = {ext6(wb_i[24:19]), ext7(wb_i[31:25]), ext6({wb_i[38:34], wb_i[32]})};
	wire [23:0] pv_b = {ext6(wb_i[5:0]), ext7(wb_i[12:6]), ext6(wb_i[18:13])};
	wire [8:0] dh_a_i [0:2], dv_a_i [0:2], dh_b_i [0:2], dv_b_i [0:2];
	wire [47:0] p_nc;
	genvar g;
	generate
	for (g = 0; g < 3; g = g + 1) begin : g_pl
		wire [7:0] ph_ac = ph_a[g*8 +: 8], pv_ac = pv_a[g*8 +: 8], po_ac = po_a[g*8 +: 8];
		wire [7:0] ph_bc = ph_b[g*8 +: 8], pv_bc = pv_b[g*8 +: 8], po_bc = po_b[g*8 +: 8];
		wire [3:0] dh_al, dh_ah0, dh_ah1, dv_al, dv_ah0, dv_ah1;
		wire [3:0] dh_bl, dh_bh0, dh_bh1, dv_bl, dv_bh0, dv_bh1;
		wire dha_bo, dhaa_bo0, dhaa_bo1, dva_bo, dvaa_bo0, dvaa_bo1;
		wire dhb_bo, dhba_bo0, dhba_bo1, dvb_bo, dvba_bo0, dvba_bo1;
		if (g == 0) begin : g_sub4_bw
			wire [3:0] dha_p = ph_ac[3:0] ^ po_ac[3:0], dha_bg = ~ph_ac[3:0] & po_ac[3:0], dha_bp = ~ph_ac[3:0] | po_ac[3:0];
			wire dha_b1 = dha_bg[0], dha_b2 = dha_bg[1] | (dha_bp[1] & dha_b1), dha_b3 = dha_bg[2] | (dha_bp[2] & dha_b2);
			assign dha_bo = dha_bg[3] | (dha_bp[3] & dha_b3);
			assign dh_al  = {dha_p[3] ^ dha_b3, dha_p[2] ^ dha_b2, dha_p[1] ^ dha_b1, dha_p[0]};

			wire [3:0] dva_p = pv_ac[3:0] ^ po_ac[3:0], dva_bg = ~pv_ac[3:0] & po_ac[3:0], dva_bp = ~pv_ac[3:0] | po_ac[3:0];
			wire dva_b1 = dva_bg[0], dva_b2 = dva_bg[1] | (dva_bp[1] & dva_b1), dva_b3 = dva_bg[2] | (dva_bp[2] & dva_b2);
			assign dva_bo = dva_bg[3] | (dva_bp[3] & dva_b3);
			assign dv_al  = {dva_p[3] ^ dva_b3, dva_p[2] ^ dva_b2, dva_p[1] ^ dva_b1, dva_p[0]};

			wire [3:0] dhb_p = ph_bc[3:0] ^ po_bc[3:0], dhb_bg = ~ph_bc[3:0] & po_bc[3:0], dhb_bp = ~ph_bc[3:0] | po_bc[3:0];
			wire dhb_b1 = dhb_bg[0], dhb_b2 = dhb_bg[1] | (dhb_bp[1] & dhb_b1), dhb_b3 = dhb_bg[2] | (dhb_bp[2] & dhb_b2);
			assign dhb_bo = dhb_bg[3] | (dhb_bp[3] & dhb_b3);
			assign dh_bl  = {dhb_p[3] ^ dhb_b3, dhb_p[2] ^ dhb_b2, dhb_p[1] ^ dhb_b1, dhb_p[0]};

			wire [3:0] dvb_p = pv_bc[3:0] ^ po_bc[3:0], dvb_bg = ~pv_bc[3:0] & po_bc[3:0], dvb_bp = ~pv_bc[3:0] | po_bc[3:0];
			wire dvb_b1 = dvb_bg[0], dvb_b2 = dvb_bg[1] | (dvb_bp[1] & dvb_b1), dvb_b3 = dvb_bg[2] | (dvb_bp[2] & dvb_b2);
			assign dvb_bo = dvb_bg[3] | (dvb_bp[3] & dvb_b3);
			assign dv_bl  = {dvb_p[3] ^ dvb_b3, dvb_p[2] ^ dvb_b2, dvb_p[1] ^ dvb_b1, dvb_p[0]};
		end else begin : g_sub4_am
			am_sub #(.W(4)) u_dh_al (.a(ph_ac[3:0]), .b(po_ac[3:0]), .bi(1'b0), .d(dh_al), .bo(dha_bo));
			am_sub #(.W(4)) u_dv_al (.a(pv_ac[3:0]), .b(po_ac[3:0]), .bi(1'b0), .d(dv_al), .bo(dva_bo));
			am_sub #(.W(4)) u_dh_bl (.a(ph_bc[3:0]), .b(po_bc[3:0]), .bi(1'b0), .d(dh_bl), .bo(dhb_bo));
			am_sub #(.W(4)) u_dv_bl (.a(pv_bc[3:0]), .b(po_bc[3:0]), .bi(1'b0), .d(dv_bl), .bo(dvb_bo));
		end
		/* Shared (p, bg, bp) for bi=0/1 upper 4-bit borrow lookahead (cuts wa_i/wb_i[62:59] FO in half) */
		wire [3:0] dha_hp = ph_ac[7:4] ^ po_ac[7:4], dha_hbg = ~ph_ac[7:4] & po_ac[7:4], dha_hbp = ~ph_ac[7:4] | po_ac[7:4];
		wire dha_0_1 = dha_hbg[0], dha_0_2 = dha_hbg[1] | (dha_hbp[1] & dha_0_1), dha_0_3 = dha_hbg[2] | (dha_hbp[2] & dha_0_2);
		wire dha_1_1 = dha_hbp[0], dha_1_2 = dha_hbg[1] | (dha_hbp[1] & dha_1_1), dha_1_3 = dha_hbg[2] | (dha_hbp[2] & dha_1_2);
		assign dhaa_bo0 = dha_hbg[3] | (dha_hbp[3] & dha_0_3);
		assign dhaa_bo1 = dha_hbg[3] | (dha_hbp[3] & dha_1_3);
		assign dh_ah0 = {dha_hp[3] ^ dha_0_3, dha_hp[2] ^ dha_0_2, dha_hp[1] ^ dha_0_1, dha_hp[0]};
		assign dh_ah1 = {dha_hp[3] ^ dha_1_3, dha_hp[2] ^ dha_1_2, dha_hp[1] ^ dha_1_1, !dha_hp[0]};

		wire [3:0] dva_hp = pv_ac[7:4] ^ po_ac[7:4], dva_hbg = ~pv_ac[7:4] & po_ac[7:4], dva_hbp = ~pv_ac[7:4] | po_ac[7:4];
		wire dva_0_1 = dva_hbg[0], dva_0_2 = dva_hbg[1] | (dva_hbp[1] & dva_0_1), dva_0_3 = dva_hbg[2] | (dva_hbp[2] & dva_0_2);
		wire dva_1_1 = dva_hbp[0], dva_1_2 = dva_hbg[1] | (dva_hbp[1] & dva_1_1), dva_1_3 = dva_hbg[2] | (dva_hbp[2] & dva_1_2);
		assign dvaa_bo0 = dva_hbg[3] | (dva_hbp[3] & dva_0_3);
		assign dvaa_bo1 = dva_hbg[3] | (dva_hbp[3] & dva_1_3);
		assign dv_ah0 = {dva_hp[3] ^ dva_0_3, dva_hp[2] ^ dva_0_2, dva_hp[1] ^ dva_0_1, dva_hp[0]};
		assign dv_ah1 = {dva_hp[3] ^ dva_1_3, dva_hp[2] ^ dva_1_2, dva_hp[1] ^ dva_1_1, !dva_hp[0]};

		wire [3:0] dhb_hp = ph_bc[7:4] ^ po_bc[7:4], dhb_hbg = ~ph_bc[7:4] & po_bc[7:4], dhb_hbp = ~ph_bc[7:4] | po_bc[7:4];
		wire dhb_0_1 = dhb_hbg[0], dhb_0_2 = dhb_hbg[1] | (dhb_hbp[1] & dhb_0_1), dhb_0_3 = dhb_hbg[2] | (dhb_hbp[2] & dhb_0_2);
		wire dhb_1_1 = dhb_hbp[0], dhb_1_2 = dhb_hbg[1] | (dhb_hbp[1] & dhb_1_1), dhb_1_3 = dhb_hbg[2] | (dhb_hbp[2] & dhb_1_2);
		assign dhba_bo0 = dhb_hbg[3] | (dhb_hbp[3] & dhb_0_3);
		assign dhba_bo1 = dhb_hbg[3] | (dhb_hbp[3] & dhb_1_3);
		assign dh_bh0 = {dhb_hp[3] ^ dhb_0_3, dhb_hp[2] ^ dhb_0_2, dhb_hp[1] ^ dhb_0_1, dhb_hp[0]};
		assign dh_bh1 = {dhb_hp[3] ^ dhb_1_3, dhb_hp[2] ^ dhb_1_2, dhb_hp[1] ^ dhb_1_1, !dhb_hp[0]};

		wire [3:0] dvb_hp = pv_bc[7:4] ^ po_bc[7:4], dvb_hbg = ~pv_bc[7:4] & po_bc[7:4], dvb_hbp = ~pv_bc[7:4] | po_bc[7:4];
		wire dvb_0_1 = dvb_hbg[0], dvb_0_2 = dvb_hbg[1] | (dvb_hbp[1] & dvb_0_1), dvb_0_3 = dvb_hbg[2] | (dvb_hbp[2] & dvb_0_2);
		wire dvb_1_1 = dvb_hbp[0], dvb_1_2 = dvb_hbg[1] | (dvb_hbp[1] & dvb_1_1), dvb_1_3 = dvb_hbg[2] | (dvb_hbp[2] & dvb_1_2);
		assign dvba_bo0 = dvb_hbg[3] | (dvb_hbp[3] & dvb_0_3);
		assign dvba_bo1 = dvb_hbg[3] | (dvb_hbp[3] & dvb_1_3);
		assign dv_bh0 = {dvb_hp[3] ^ dvb_0_3, dvb_hp[2] ^ dvb_0_2, dvb_hp[1] ^ dvb_0_1, dvb_hp[0]};
		assign dv_bh1 = {dvb_hp[3] ^ dvb_1_3, dvb_hp[2] ^ dvb_1_2, dvb_hp[1] ^ dvb_1_1, !dvb_hp[0]};
		assign dh_a_i[g] = {dha_bo ? dhaa_bo1 : dhaa_bo0, dha_bo ? dh_ah1 : dh_ah0, dh_al};
		assign dv_a_i[g] = {dva_bo ? dvaa_bo1 : dvaa_bo0, dva_bo ? dv_ah1 : dv_ah0, dv_al};
		assign dh_b_i[g] = {dhb_bo ? dhba_bo1 : dhba_bo0, dhb_bo ? dh_bh1 : dh_bh0, dh_bl};
		assign dv_b_i[g] = {dvb_bo ? dvba_bo1 : dvba_bo0, dvb_bo ? dv_bh1 : dv_bh0, dv_bl};
		assign p_nc[g*16 +: 16] = 16'd0;
	end
	endgenerate

	/* ---- E0-E2, the EAC blocks (wa_i: R or alpha, wb_i: G) ---- */
	wire [10:0] ea, eb;

	atg_tu_eac #(.K_SWAP(0)) eac_a (.clk(clk), .rst_n(rst_n), .i_w(wa_i), .i_k({i_s, i_t}), .i_r11(rgbb_i_eac),
		.i_sg(i_fmt[0]), .o_v(ea));
	atg_tu_eac #(.K_SWAP(1)) eac_b (.clk(clk), .rst_n(rst_n), .i_w(wb_i), .i_k({i_s, i_t}), .i_r11(1'b1),
		.i_sg(i_fmt[0]), .o_v(eb));

	(* extract_reset = "no" *) reg [63:32] wa_hi0, wb_hi0;
	(* extract_reset = "no" *) reg [31:0] wa_lo0, wb_lo0;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] wa_lo0_b, wb_lo0_b;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0] fmt0;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [11:0] fmt0_rgbb;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [2:0] fmt0_ab0, fmt0_ab1, fmt0_abc0, fmt0_abc1, fmt0_ctl0, fmt0_ctl1, fmt0_ctl2, fmt0_ctl3;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [2:0] fmt0_chi0, fmt0_chi1, fmt0_chi2;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [13:0] rgbb0_rep;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [1:0] x_t_a [0:5], x_t_b [0:5], y_t_a [0:5], y_t_b [0:5];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [1:0] x_t_idx_a, x_t_idx_b;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0] y_oh_a, y_oh_a2, y_oh_a3, y_oh_b, y_oh_b2;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0] idv_a0_dmag0, idv_b0_dmag0, idv_a0_dmag1, idv_b0_dmag1, tm_a0_dmag, tm_b0_dmag, opq0_dmag;
	(* extract_reset = "no" *) reg [5:0] r2_a0, g2_a0, b2_a0, r2_b0, g2_b0, b2_b0;
	(* extract_reset = "no" *) reg h_ge_a0, h_ge_b0;
	(* extract_reset = "no" *) reg [6:0] d_t_a0, d_t_b0, d_h0_a0, d_h1_a0, d_h0_b0, d_h1_b0;
	wire sub_wa = wa_i[32] ? i_t[1] : i_s[1];
	wire sub_wb = wb_i[32] ? i_t[1] : i_s[1];
	wire [15:0] ab_wa = mods(sub_wa ? wa_i[36:34] : wa_i[39:37]);
	wire [15:0] ab_wb = mods(sub_wb ? wb_i[36:34] : wb_i[39:37]);

	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg indiv_a0, indiv_b0, indiv_a0_c2, indiv_b0_c2;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg indiv_hi_a0_c1, indiv_hi_b0_c1, indiv_hi_a0_c2, indiv_hi_b0_c2;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg idv_a0, idv_b0, idv_a0_lo1, idv_b0_lo1, idv_a0_lo1_c, idv_b0_lo1_c, idv_a0_hi0_c, idv_b0_hi0_c, idv_a0_hi1, idv_b0_hi1, idv_a0_ds, idv_b0_ds, idv_a0_dzc, idv_b0_dzc;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg tm_a0, tm_b0, tm_b0_d, tm_a0_c0, tm_b0_c0, tm_a0_lo1, tm_b0_lo1, tm_a0_lo1_c, tm_b0_lo1_c, tm_a0_hi, tm_b0_hi, tm_a0_hi_c, tm_b0_hi_c, tm_a0_hi1, tm_b0_hi1, tm_a0_ds, tm_b0_ds, tm_a0_dzc, tm_b0_dzc;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg opq0_r, opq0_c_r, punch0_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] ab_a0, ab_b0, ab_a0_c, ab_b0_c;
	(* extract_reset = "no" *) reg [11:0] dh_a0 [0:2], dv_a0 [0:2], dh_b0 [0:2], dv_b0 [0:2];
	wire punch_wa = i_fmt[1];
	wire indiv_wa = !(punch_wa && !rgbb_i_raw_b) && !wa_i[33];
	wire indiv_wb = !wb_i[33];
	wire idv_wa   = indiv_wa || (!r2_wa[5] && !g2_wa[5] && !b2_wa[5]);
	wire idv_wb   = indiv_wb || (!r2_wb[5] && !g2_wb[5] && !b2_wb[5]);
	wire tm_wa    = !indiv_wa && r2_wa[5];
	wire tm_wb    = !indiv_wb && r2_wb[5];
	wire opq_e0   = (punch_wa && !rgbb_i_raw_b) ? wa_i[33] : 1'b1;
	wire [3:0] y_oh_e0 = { i_t[1] && i_t[0],  i_t[1] && !i_t[0], !i_t[1] && i_t[0], !i_t[1] && !i_t[0]};
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			wa_hi0 <= 32'd0;
			wb_hi0 <= 32'd0;
			wa_lo0 <= 32'd0;
			wb_lo0 <= 32'd0;
			wa_lo0_b <= 16'd0;
			wb_lo0_b <= 16'd0;
			fmt0 <= 4'd0;
			fmt0_rgbb <= 12'd0;
			fmt0_ab0  <= 3'd0; fmt0_ab1  <= 3'd0;
			fmt0_abc0 <= 3'd0; fmt0_abc1 <= 3'd0;
			fmt0_ctl0 <= 3'd0; fmt0_ctl1 <= 3'd0;
			fmt0_ctl2 <= 3'd0; fmt0_ctl3 <= 3'd0;
			fmt0_chi0 <= 3'd0; fmt0_chi1 <= 3'd0; fmt0_chi2 <= 3'd0;
			rgbb0_rep <= 14'd0;
			x_t_idx_a <= 2'd0; x_t_idx_b <= 2'd0;
			y_oh_a    <= 4'd0; y_oh_a2   <= 4'd0; y_oh_a3   <= 4'd0; y_oh_b    <= 4'd0; y_oh_b2   <= 4'd0;
			idv_a0_dmag0 <= 4'd0; idv_b0_dmag0 <= 4'd0;
			idv_a0_dmag1 <= 4'd0; idv_b0_dmag1 <= 4'd0;
			tm_a0_dmag   <= 4'd0; tm_b0_dmag   <= 4'd0;
			opq0_dmag    <= 4'd0;
			for (c = 0; c < 6; c = c + 1) begin
				x_t_a[c] <= 2'd0; x_t_b[c] <= 2'd0;
				y_t_a[c] <= 2'd0; y_t_b[c] <= 2'd0;
			end
			r2_a0 <= 6'd0; g2_a0 <= 6'd0; b2_a0 <= 6'd0;
			r2_b0 <= 6'd0; g2_b0 <= 6'd0; b2_b0 <= 6'd0;
			h_ge_a0 <= 1'b0; h_ge_b0 <= 1'b0;
			d_t_a0 <= 7'd0; d_t_b0 <= 7'd0;
			d_h0_a0 <= 7'd0; d_h1_a0 <= 7'd0;
			d_h0_b0 <= 7'd0; d_h1_b0 <= 7'd0;
			indiv_a0 <= 1'b0; indiv_b0 <= 1'b0;
			indiv_a0_c2 <= 1'b0; indiv_b0_c2 <= 1'b0;
			indiv_hi_a0_c1 <= 1'b0; indiv_hi_b0_c1 <= 1'b0;
			indiv_hi_a0_c2 <= 1'b0; indiv_hi_b0_c2 <= 1'b0;
			idv_a0   <= 1'b0; idv_b0   <= 1'b0;
			idv_a0_lo1 <= 1'b0; idv_b0_lo1 <= 1'b0;
			idv_a0_lo1_c <= 1'b0; idv_b0_lo1_c <= 1'b0;
			idv_a0_hi0_c <= 1'b0; idv_b0_hi0_c <= 1'b0;
			idv_a0_hi1 <= 1'b0; idv_b0_hi1 <= 1'b0;
			idv_a0_ds  <= 1'b0; idv_b0_ds  <= 1'b0;
			idv_a0_dzc <= 1'b0; idv_b0_dzc <= 1'b0;
			tm_a0    <= 1'b0; tm_b0    <= 1'b0; tm_b0_d <= 1'b0;
			tm_a0_c0 <= 1'b0; tm_b0_c0 <= 1'b0;
			tm_a0_lo1 <= 1'b0; tm_b0_lo1 <= 1'b0;
			tm_a0_lo1_c <= 1'b0; tm_b0_lo1_c <= 1'b0;
			tm_a0_hi <= 1'b0; tm_b0_hi <= 1'b0;
			tm_a0_hi_c <= 1'b0; tm_b0_hi_c <= 1'b0;
			tm_a0_hi1 <= 1'b0; tm_b0_hi1 <= 1'b0;
			tm_a0_ds <= 1'b0; tm_b0_ds <= 1'b0;
			tm_a0_dzc <= 1'b0; tm_b0_dzc <= 1'b0;
			opq0_r   <= 1'b0; opq0_c_r <= 1'b0; punch0_r <= 1'b0;
			ab_a0 <= 16'd0; ab_b0 <= 16'd0; ab_a0_c <= 16'd0; ab_b0_c <= 16'd0;
			for (c = 0; c < 3; c = c + 1) begin
				dh_a0[c] <= 12'd0; dv_a0[c] <= 12'd0;
				dh_b0[c] <= 12'd0; dv_b0[c] <= 12'd0;
			end
		end else begin
			wa_hi0 <= wa_i[63:32];
			wb_hi0 <= wb_i[63:32];
			wa_lo0 <= wa_i[31:0];
			wb_lo0 <= wb_i[31:0];
			wa_lo0_b <= wa_i[15:0];
			wb_lo0_b <= wb_i[15:0];
			fmt0 <= i_fmt;
			fmt0_rgbb <= {12{i_fmt[3:1] == 3'd2}};
			fmt0_ab0  <= i_fmt[3:1];
			fmt0_ab1  <= i_fmt[3:1];
			fmt0_abc0 <= i_fmt[3:1];
			fmt0_abc1 <= i_fmt[3:1];
			fmt0_ctl0 <= i_fmt[3:1];
			fmt0_ctl1 <= i_fmt[3:1];
			fmt0_ctl2 <= i_fmt[3:1];
			fmt0_ctl3 <= i_fmt[3:1];
			fmt0_chi0 <= i_fmt[3:1]; fmt0_chi1 <= i_fmt[3:1]; fmt0_chi2 <= i_fmt[3:1];
			rgbb0_rep[7:0]  <= {8{rgbb_i_raw}};
			rgbb0_rep[13:8] <= {6{rgbb_i_raw_b}};
			x_t_idx_a <= i_s;     x_t_idx_b <= i_s;
			y_oh_a    <= y_oh_e0; y_oh_a2   <= y_oh_e0; y_oh_a3   <= y_oh_e0; y_oh_b    <= y_oh_e0; y_oh_b2   <= y_oh_e0;
			idv_a0_dmag0 <= {4{idv_wa}}; idv_b0_dmag0 <= {4{idv_wb}};
			idv_a0_dmag1 <= {4{idv_wa}}; idv_b0_dmag1 <= {4{idv_wb}};
			tm_a0_dmag   <= {4{tm_wa}};  tm_b0_dmag   <= {4{tm_wb}};
			opq0_dmag    <= {4{opq_e0}};
			for (c = 0; c < 6; c = c + 1) begin
				x_t_a[c] <= i_s; x_t_b[c] <= i_s;
				y_t_a[c] <= i_t; y_t_b[c] <= i_t;
			end
			r2_a0 <= r2_wa; g2_a0 <= g2_wa; b2_a0 <= b2_wa;
			r2_b0 <= r2_wb; g2_b0 <= g2_wb; b2_b0 <= b2_wb;
			h_ge_a0 <= !hcmp_bo_a; h_ge_b0 <= !hcmp_bo_b;
			d_t_a0 <= tdist({wa_i[35:34], wa_i[32]});
			d_t_b0 <= tdist({wb_i[35:34], wb_i[32]});
			d_h0_a0 <= tdist({wa_i[34], wa_i[32], 1'b0});
			d_h1_a0 <= tdist({wa_i[34], wa_i[32], 1'b1});
			d_h0_b0 <= tdist({wb_i[34], wb_i[32], 1'b0});
			d_h1_b0 <= tdist({wb_i[34], wb_i[32], 1'b1});
			indiv_a0 <= indiv_wa; indiv_b0 <= indiv_wb;
			indiv_a0_c2 <= indiv_wa; indiv_b0_c2 <= indiv_wb;
			indiv_hi_a0_c1 <= indiv_wa; indiv_hi_b0_c1 <= indiv_wb;
			indiv_hi_a0_c2 <= indiv_wa; indiv_hi_b0_c2 <= indiv_wb;
			idv_a0   <= idv_wa;   idv_b0   <= idv_wb;
			idv_a0_lo1 <= idv_wa; idv_b0_lo1 <= idv_wb;
			idv_a0_lo1_c <= idv_wa; idv_b0_lo1_c <= idv_wb;
			idv_a0_hi0_c <= idv_wa; idv_b0_hi0_c <= idv_wb;
			idv_a0_hi1 <= idv_wa; idv_b0_hi1 <= idv_wb;
			idv_a0_ds  <= idv_wa; idv_b0_ds  <= idv_wb;
			idv_a0_dzc <= idv_wa; idv_b0_dzc <= idv_wb;
			tm_a0    <= tm_wa;    tm_b0    <= tm_wb; tm_b0_d <= tm_wb;
			tm_a0_c0 <= tm_wa;    tm_b0_c0 <= tm_wb;
			tm_a0_lo1 <= tm_wa;   tm_b0_lo1 <= tm_wb;
			tm_a0_lo1_c <= tm_wa; tm_b0_lo1_c <= tm_wb;
			tm_a0_hi <= tm_wa;    tm_b0_hi <= tm_wb;
			tm_a0_hi_c <= tm_wa;  tm_b0_hi_c <= tm_wb;
			tm_a0_hi1 <= tm_wa;   tm_b0_hi1 <= tm_wb;
			tm_a0_ds <= tm_wa;    tm_b0_ds <= tm_wb;
			tm_a0_dzc <= tm_wa;   tm_b0_dzc <= tm_wb;
			opq0_r   <= opq_e0;   opq0_c_r <= opq_e0; punch0_r <= punch_wa && !rgbb_i_raw_b;
			ab_a0 <= ab_wa; ab_b0 <= ab_wb; ab_a0_c <= ab_wa; ab_b0_c <= ab_wb;
			for (c = 0; c < 3; c = c + 1) begin
				dh_a0[c] <= {{3{dh_a_i[c][8]}}, dh_a_i[c]};
				dv_a0[c] <= {{3{dv_a_i[c][8]}}, dv_a_i[c]};
				dh_b0[c] <= {{3{dh_b_i[c][8]}}, dh_b_i[c]};
				dv_b0[c] <= {{3{dv_b_i[c][8]}}, dv_b_i[c]};
			end
		end
	end

	/* ---- E1, the colour block ---- */
	wire [31:0] w_hi;
	assign w_hi[3:0]   = rgbb0_rep[0]  ? wb_hi0[35:32] : wa_hi0[35:32];
	assign w_hi[7:4]   = fmt0_rgbb[0]  ? wb_hi0[39:36] : wa_hi0[39:36];
	assign w_hi[15:8]  = rgbb0_rep[1]  ? wb_hi0[47:40] : wa_hi0[47:40];
	assign w_hi[23:16] = rgbb0_rep[2]  ? wb_hi0[55:48] : wa_hi0[55:48];
	assign w_hi[31:24] = rgbb0_rep[3]  ? wb_hi0[63:56] : wa_hi0[63:56];
	wire w_32_b = rgbb0_rep[0] ? wb_hi0[32] : wa_hi0[32];
	wire [63:32] w = w_hi;

	function sel16_1hot;
		input [15:0] v;
		input [3:0]  x_oh;
		input [3:0]  y_oh;
		reg [3:0] col;
		integer k;
		begin
			for (k = 0; k < 4; k = k + 1)
				col[k] = (v[k*4 + 0] && y_oh[0]) || (v[k*4 + 1] && y_oh[1]) ||
				         (v[k*4 + 2] && y_oh[2]) || (v[k*4 + 3] && y_oh[3]);
			sel16_1hot = (col[0] && x_oh[0]) || (col[1] && x_oh[1]) ||
			             (col[2] && x_oh[2]) || (col[3] && x_oh[3]);
		end
	endfunction
	wire [3:0] x_oh_a = { x_t_idx_a[1] && x_t_idx_a[0],  x_t_idx_a[1] && !x_t_idx_a[0], !x_t_idx_a[1] && x_t_idx_a[0], !x_t_idx_a[1] && !x_t_idx_a[0]};
	wire [3:0] x_oh_b = { x_t_idx_b[1] && x_t_idx_b[0],  x_t_idx_b[1] && !x_t_idx_b[0], !x_t_idx_b[1] && x_t_idx_b[0], !x_t_idx_b[1] && !x_t_idx_b[0]};
	wire [1:0] idx_a0 = {
		sel16_1hot(wa_lo0[31:16], x_oh_a, y_oh_a),
		sel16_1hot(wa_lo0[15:0],  x_oh_a, y_oh_a2)
	};
	wire [1:0] idx_b0 = {
		sel16_1hot(wb_lo0[31:16], x_oh_b, y_oh_b),
		sel16_1hot(wb_lo0[15:0],  x_oh_b, y_oh_b)
	};
	wire idx_a0_0_b = sel16_1hot(wa_lo0_b, x_oh_a, y_oh_a3);
	wire idx_b0_0_b = sel16_1hot(wb_lo0_b, x_oh_b, y_oh_b2);
	wire [1:0] idx_a0_b = {idx_a0[1], idx_a0_0_b};
	wire [1:0] idx_b0_b = {idx_b0[1], idx_b0_0_b};
	wire fmt0_ab0_v   = (fmt0_ab0   == 3'd2);
	wire fmt0_ab1_v   = (fmt0_ab1   == 3'd2);
	wire fmt0_abc0_v  = (fmt0_abc0  == 3'd2);
	wire fmt0_abc1_v  = (fmt0_abc1  == 3'd2);
	wire fmt0_ctl0_v  = (fmt0_ctl0  == 3'd2);
	wire fmt0_ctl1_v  = (fmt0_ctl1  == 3'd2);
	wire fmt0_ctl2_v  = (fmt0_ctl2  == 3'd2);
	wire fmt0_ctl3_v  = (fmt0_ctl3  == 3'd2);
	wire fmt0_ctl_v   = rgbb0_rep[13];
	wire fmt0_chi0_v  = (fmt0_chi0  == 3'd2);
	wire fmt0_chi1_v  = (fmt0_chi1  == 3'd2);
	wire fmt0_chi2_v  = (fmt0_chi2  == 3'd2);
	wire [7:0] ab_0   = fmt0_ab0_v  ? ab_b0[7:0]   : ab_a0[7:0];
	wire [7:0] ab_1   = fmt0_ab1_v  ? ab_b0[15:8]  : ab_a0[15:8];
	wire [7:0] ab_c_0 = fmt0_abc0_v ? ab_b0_c[7:0]  : ab_a0_c[7:0];
	wire [7:0] ab_c_1 = fmt0_abc1_v ? ab_b0_c[15:8] : ab_a0_c[15:8];
	wire [5:0] r2 = rgbb0_rep[4] ? r2_b0 : r2_a0;
	wire [5:0] g2 = rgbb0_rep[5] ? g2_b0 : g2_a0;
	wire [5:0] b2 = rgbb0_rep[6] ? b2_b0 : b2_a0;
	wire h_ge_0   = rgbb0_rep[6] ? h_ge_b0 : h_ge_a0;
	wire rgbb     = rgbb0_rep[9];
	wire [1:0] idx_c0_lo = rgbb0_rep[8]  ? idx_b0   : idx_a0;
	wire [1:0] idx_c0_hi = rgbb0_rep[11] ? idx_b0_b : idx_a0_b;
	wire [1:0] idx_c0_ds = rgbb0_rep[11] ? idx_b0_b : idx_a0_b;
	wire [1:0] idx_c1_lo = rgbb0_rep[9]  ? idx_b0_b : idx_a0_b;
	wire [1:0] idx_c1_hi = rgbb0_rep[12] ? idx_b0_b : idx_a0_b;
	wire [1:0] idx_c1_ds = rgbb0_rep[12] ? idx_b0_b : idx_a0_b;
	wire [1:0] idx_c2 = rgbb0_rep[10] ? idx_b0_b : idx_a0_b;
	wire idx_c3_0_lo = fmt0_rgbb[1] ? idx_b0[0]  : idx_a0[0];
	wire idx_c3_0_hi = fmt0_rgbb[3] ? idx_b0[0]  : idx_a0[0];
	wire idx_c3_1_lo = fmt0_rgbb[2] ? idx_b0_0_b : idx_a0_0_b;
	wire idx_c3_1_hi = fmt0_rgbb[4] ? idx_b0_0_b : idx_a0_0_b;
	wire idx_c3_c_lo = fmt0_rgbb[5] ? idx_b0[0]  : idx_a0[0];
	wire idx_c3_c_hi = fmt0_rgbb[5] ? idx_b0_0_b : idx_a0_0_b;
	wire [1:0] idx_c4 = fmt0_rgbb[2]  ? idx_b0_b : idx_a0_b;
	wire punch    = punch0_r;
	wire opq      = opq0_r;
	wire trn      = punch && !w[33] && idx_c4 == 2'd2;
	wire [4:0] r5 = w[63:59], g5 = w[55:51], b5 = w[47:43];

	wire indiv_lo_1 = fmt0_rgbb[0] ? indiv_b0       : indiv_a0;
	wire indiv_lo_2 = fmt0_rgbb[1] ? indiv_b0_c2    : indiv_a0_c2;
	wire indiv_hi_1 = fmt0_rgbb[2] ? indiv_hi_b0_c1 : indiv_hi_a0_c1;
	wire indiv_hi_2 = fmt0_rgbb[3] ? indiv_hi_b0_c2 : indiv_hi_a0_c2;
	wire idv_lo_0   = rgbb0_rep[7]  ? idv_b0         : idv_a0;
	wire idv_lo_1   = fmt0_ctl1_v   ? idv_b0_lo1     : idv_a0_lo1;
	wire idv_lo_1_c = fmt0_chi1_v   ? idv_b0_lo1_c   : idv_a0_lo1_c;
	wire idv_hi_0   = rgbb0_rep[8]  ? idv_b0_hi1     : idv_a0_hi1;
	wire idv_hi_0_c = fmt0_chi2_v   ? idv_b0_hi0_c   : idv_a0_hi0_c;
	wire idv_hi_1   = fmt0_ctl3_v   ? idv_b0_hi1     : idv_a0_hi1;
	wire idv_dsub_a = rgbb0_rep[7]  ? idv_b0_ds      : idv_a0_ds;
	wire idv_dsub_b = rgbb0_rep[8]  ? idv_b0_ds      : idv_a0_ds;
	wire idv_ctl    = fmt0_ctl_v    ? idv_b0         : idv_a0;
	wire tm_lo_a    = fmt0_ctl0_v   ? tm_b0          : tm_a0;
	wire tm_lo_a_c  = fmt0_chi0_v   ? tm_b0_c0       : tm_a0_c0;
	wire tm_lo_b    = fmt0_ctl1_v   ? tm_b0_lo1      : tm_a0_lo1;
	wire tm_lo_b_c  = fmt0_chi1_v   ? tm_b0_lo1_c    : tm_a0_lo1_c;
	wire tm_lo_ds   = fmt0_ctl_v    ? tm_b0_ds       : tm_a0_ds;
	wire tm_hi_a    = fmt0_ctl2_v   ? tm_b0_hi       : tm_a0_hi;
	wire tm_hi_a_c  = fmt0_chi2_v   ? tm_b0_hi_c     : tm_a0_hi_c;
	wire tm_hi_b    = fmt0_ctl3_v   ? tm_b0_hi1      : tm_a0_hi1;
	wire tm_hi_ds   = fmt0_ctl_v    ? tm_b0_ds       : tm_a0_ds;
	wire tm_ctl     = rgbb0_rep[9]  ? tm_b0          : tm_a0;
	wire hm         = !idv_ctl && !r2[5] && g2[5];	/* H */
	wire pm_a1_e1   = !indiv_a0 && !r2_a0[5] && !g2_a0[5] && b2_a0[5];
	wire pm_b1_e1   = !indiv_b0 && !r2_b0[5] && !g2_b0[5] && b2_b0[5];
	wire pm         = fmt0_ctl_v    ? pm_b1_e1       : pm_a1_e1;	/* planar */

	/* individual and differential: the sub-block's colour and the modifier */
	wire [23:0] i_c1_raw0 = {ext4(w[47:44]), ext4(w[55:52]), ext4(w[63:60])};
	wire [23:0] i_c1_raw1 = {ext5(b5), ext5(g5), ext5(r5)};
	wire [23:0] i_c1 = {
		indiv_hi_1 ? i_c1_raw0[23:12] : i_c1_raw1[23:12],
		indiv_lo_1 ? i_c1_raw0[11:0]  : i_c1_raw1[11:0]
	};
	wire [23:0] i_c2_raw0 = {ext4(w[43:40]), ext4(w[51:48]), ext4(w[59:56])};
	wire [23:0] i_c2_raw1 = {ext5(b2[4:0]), ext5(g2[4:0]), ext5(r2[4:0])};
	wire [23:0] i_c2 = {
		indiv_hi_2 ? i_c2_raw0[23:12] : i_c2_raw1[23:12],
		indiv_lo_2 ? i_c2_raw0[11:0]  : i_c2_raw1[11:0]
	};
	wire sub_lo_0 = w[32]  ? y_t_a[1][1] : x_t_a[1][1];
	wire sub_lo_1 = w[32]  ? y_t_a[0][1] : x_t_a[0][1];
	wire sub_hi_0 = w_32_b ? y_t_b[1][1] : x_t_b[1][1];
	wire sub_hi_1 = w_32_b ? y_t_b[0][1] : x_t_b[0][1];
	/* T and H: the colours and the distance */
	wire [23:0] t_c1 = {ext4(w[51:48]), ext4(w[55:52]), ext4({w[60:59], w[57:56]})};
	wire [23:0] t_c2 = {ext4(w[39:36]), ext4(w[43:40]), ext4(w[47:44])};
	wire [23:0] h_c1 = {ext4({w[51], w[49:47]}), ext4({w[58:56], w[52]}), ext4(w[62:59])};
	wire [23:0] h_c2 = {ext4(w[38:35]), ext4(w[42:39]), ext4(w[46:43])};
	wire [6:0] d_h_a0 = h_ge_a0 ? d_h1_a0 : d_h0_a0;
	wire [6:0] d_h_b0 = h_ge_b0 ? d_h1_b0 : d_h0_b0;
	wire [6:0] d_a0   = tm_a0   ? d_t_a0 : d_h_a0;
	wire [6:0] d_b0   = tm_b0_d ? d_t_b0 : d_h_b0;
	wire [6:0] d_a = fmt0_rgbb[6] ? d_b0 : d_a0;
	wire [6:0] d_b = fmt0_rgbb[7] ? d_b0 : d_a0;
	wire [6:0] d_c = fmt0_rgbb[7] ? d_b0 : d_a0;
	/* The base colour and a signed offset of all three channels: q = base +/-
	 * dmag (individual, differential, T, H). Replicated per E1 destination FF to keep gate FO <= 12. */
	wire d_dm_a_v    = fmt0_rgbb[10];
	wire d_dm_a_hi_v = fmt0_rgbb[11];
	wire d_idv0_a_lo = d_dm_a_v    ? idv_b0_dmag0[0] : idv_a0_dmag0[0];
	wire d_idv1_a_lo = d_dm_a_v    ? idv_b0_dmag1[0] : idv_a0_dmag1[0];
	wire d_tm_a_lo   = d_dm_a_v    ? tm_b0_dmag[0]   : tm_a0_dmag[0];
	wire d_z_a_lo    = d_idv0_a_lo ? !opq0_dmag[0]   : d_tm_a_lo;
	wire d_idv0_a_hi = d_dm_a_hi_v ? idv_b0_dmag0[3] : idv_a0_dmag0[3];
	wire d_idv1_a_hi = d_dm_a_hi_v ? idv_b0_dmag1[3] : idv_a0_dmag1[3];
	wire d_tm_a_hi   = d_dm_a_hi_v ? tm_b0_dmag[3]   : tm_a0_dmag[3];
	wire d_z_a_hi    = d_idv0_a_hi ? !opq0_dmag[3]   : d_tm_a_hi;
	wire [7:0] dmag_v0_a = {
		d_z_a_hi ? 4'd0 : (d_idv0_a_hi ? ab_0[7:4] : {1'b0, d_a[6:4]}),
		d_z_a_lo ? 4'd0 : (d_idv0_a_lo ? ab_0[3:0] : d_a[3:0])
	};
	wire [7:0] dmag_v1_a = {
		d_idv1_a_hi ? ab_1[7:4] : {1'b0, d_a[6:4]},
		d_idv1_a_lo ? ab_1[3:0] : d_a[3:0]
	};

	wire d_idv0_b = fmt0_rgbb[8] ? idv_b0_dmag0[1] : idv_a0_dmag0[1];
	wire d_idv1_b = fmt0_rgbb[8] ? idv_b0_dmag1[1] : idv_a0_dmag1[1];
	wire d_tm_b   = fmt0_rgbb[8] ? tm_b0_dmag[1]   : tm_a0_dmag[1];
	wire d_z_b    = d_idv0_b ? !opq0_dmag[1] : d_tm_b;
	wire [7:0] dmag_v0_b = d_z_b    ? 8'd0 : (d_idv0_b ? ab_0 : {1'b0, d_b});
	wire [7:0] dmag_v1_b = d_idv1_b ? ab_1 : {1'b0, d_b};

	wire d_idv0_c = fmt0_rgbb[9] ? idv_b0_dmag0[2] : idv_a0_dmag0[2];
	wire d_idv1_c = fmt0_rgbb[9] ? idv_b0_dmag1[2] : idv_a0_dmag1[2];
	wire d_tm_c   = fmt0_rgbb[9] ? tm_b0_dmag[2]   : tm_a0_dmag[2];
	wire d_z_c    = d_idv0_c ? !opq0_dmag[2] : d_tm_c;
	wire [7:0] dmag_v0_c = d_z_c    ? 8'd0 : (d_idv0_c ? ab_c_0 : {1'b0, d_c});
	wire [7:0] dmag_v1_c = d_idv1_c ? ab_c_1 : {1'b0, d_c};

	wire [7:0] dmag_e1   = {idx_c3_0_hi ? dmag_v1_a[7:4] : dmag_v0_a[7:4], idx_c3_0_lo ? dmag_v1_a[3:0] : dmag_v0_a[3:0]};
	wire [7:0] dmag_e1_b = {idx_c3_1_hi ? dmag_v1_b[7:4] : dmag_v0_b[7:4], idx_c3_1_lo ? dmag_v1_b[3:0] : dmag_v0_b[3:0]};
	wire [7:0] dmag_e1_c = {idx_c3_c_hi ? dmag_v1_c[7:4] : dmag_v0_c[7:4], idx_c3_c_lo ? dmag_v1_c[3:0] : dmag_v0_c[3:0]};
	wire dsub_e1   = idv_ctl    ? idx_c2[1]    : tm_ctl   ? (idx_c2[1] && idx_c2[0])       : idx_c2[0];
	wire dsub_e1_a = idv_dsub_a ? idx_c0_ds[1] : tm_lo_ds ? (idx_c0_ds[1] && idx_c0_ds[0]) : idx_c0_ds[0];
	wire dsub_e1_b = idv_dsub_b ? idx_c1_ds[1] : tm_hi_ds ? (idx_c1_ds[1] && idx_c1_ds[0]) : idx_c1_ds[0];

	/* Flatten 3-way base mux: c_lo/c_hi finish at ~6 FO4; sel_hi = idx[1] | (tm & idx[0]) selects in 1 mux */
	wire [5:0] ibase_0 = sub_lo_0 ? i_c2[5:0]   : i_c1[5:0];
	wire [5:0] ibase_1 = sub_lo_1 ? i_c2[11:6]  : i_c1[11:6];
	wire [5:0] ibase_2 = sub_hi_0 ? i_c2[17:12] : i_c1[17:12];
	wire [5:0] ibase_3 = sub_hi_1 ? i_c2[23:18] : i_c1[23:18];

	wire [5:0] clo_0 = idv_lo_0   ? ibase_0 : (tm_lo_a   ? t_c1[5:0]   : h_c1[5:0]);
	wire [5:0] chi_0 = idv_lo_0   ? ibase_0 : (tm_lo_a_c ? t_c2[5:0]   : h_c2[5:0]);
	wire       sel_0 = (rgbb0_rep[8]  ? idx_b0[1]   : idx_a0[1])   | (tm_lo_a && (rgbb0_rep[8]  ? idx_b0[0]   : idx_a0[0]));

	wire [5:0] clo_1 = idv_lo_1   ? ibase_1 : (tm_lo_b   ? t_c1[11:6]  : h_c1[11:6]);
	wire [5:0] chi_1 = idv_lo_1_c ? ibase_1 : (tm_lo_b_c ? t_c2[11:6]  : h_c2[11:6]);
	wire       sel_1 = (rgbb0_rep[11] ? idx_b0_b[1] : idx_a0_b[1]) | (tm_lo_b && (rgbb0_rep[11] ? idx_b0_b[0] : idx_a0_b[0]));

	wire [5:0] clo_2 = idv_hi_0   ? ibase_2 : (tm_hi_a   ? t_c1[17:12] : h_c1[17:12]);
	wire [5:0] chi_2 = idv_hi_0_c ? ibase_2 : (tm_hi_a_c ? t_c2[17:12] : h_c2[17:12]);
	wire       sel_2 = (rgbb0_rep[9]  ? idx_b0_b[1] : idx_a0_b[1]) | (tm_hi_a && (rgbb0_rep[9]  ? idx_b0_b[0] : idx_a0_b[0]));

	wire [5:0] clo_3 = idv_hi_1 ? ibase_3 : (tm_hi_b ? t_c1[23:18] : h_c1[23:18]);
	wire [5:0] chi_3 = idv_hi_1 ? ibase_3 : (tm_hi_b ? t_c2[23:18] : h_c2[23:18]);
	wire       sel_3 = (rgbb0_rep[12] ? idx_b0_b[1] : idx_a0_b[1]) | (tm_hi_b && (rgbb0_rep[12] ? idx_b0_b[0] : idx_a0_b[0]));

	wire [23:0] base = {
		sel_3 ? chi_3 : clo_3,
		sel_2 ? chi_2 : clo_2,
		sel_1 ? chi_1 : clo_1,
		sel_0 ? chi_0 : clo_0
	};

	wire [23:0] po_a1 = {ext6({wa_hi0[48], wa_hi0[44:43], wa_hi0[41:39]}), ext7({wa_hi0[56], wa_hi0[54:49]}),
		ext6(wa_hi0[62:57])};
	wire [23:0] po_b1 = {ext6({wb_hi0[48], wb_hi0[44:43], wb_hi0[41:39]}), ext7({wb_hi0[56], wb_hi0[54:49]}),
		ext6(wb_hi0[62:57])};

	/* planar's 5->2 CSA computed in E1 for wa and wb in parallel (<= 10 FO4), muxed & added in E1b */
	wire [11:0] qpa_s [0:2], qpa_c [0:2], qpb_s [0:2], qpb_c [0:2];
	generate
	for (g = 0; g < 3; g = g + 1) begin : g_t
		localparam integer TX0 = 2 * g;
		localparam integer TX1 = 2 * g + 1;
		wire [8:0] pa0_lo = {
			x_t_a[TX1][0] ? dh_a0[g][8:5] : 4'd0,
			x_t_a[TX0][0] ? dh_a0[g][4:0] : 5'd0
		};
		wire [8:0] pa1_lo = {
			y_t_a[TX1][0] ? dv_a0[g][8:5] : 4'd0,
			y_t_a[TX0][0] ? dv_a0[g][4:0] : 5'd0
		};
		wire [11:0] pa0 = {{3{pa0_lo[8]}}, pa0_lo};
		wire [11:0] pa1 = {{3{pa1_lo[8]}}, pa1_lo};
		wire [9:0] pa2_lo = {
			x_t_a[TX1][1] ? dh_a0[g][8:4] : 5'd0,
			x_t_a[TX0][1] ? {dh_a0[g][3:0], 1'b0} : 5'd0
		};
`ifdef SYNTH_KINTEX7
		wire yta_p3h, yta_p3l, ytb_p3h, ytb_p3l;
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ytaph (.O(yta_p3h), .I0(y_t_a[TX1][1]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ytapl (.O(yta_p3l), .I0(y_t_a[TX1][1]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ytbph (.O(ytb_p3h), .I0(y_t_b[TX1][1]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ytbpl (.O(ytb_p3l), .I0(y_t_b[TX1][1]));
`else
		wire yta_p3h = y_t_a[TX1][1];
		wire yta_p3l = y_t_a[TX1][1];
		wire ytb_p3h = y_t_b[TX1][1];
		wire ytb_p3l = y_t_b[TX1][1];
`endif
		wire [9:0] pa3_lo = {
			yta_p3h ? dv_a0[g][8:7] : 2'd0,
			yta_p3l ? dv_a0[g][6:4] : 3'd0,
			y_t_a[TX0][1] ? {dv_a0[g][3:0], 1'b0} : 5'd0
		};
		wire [11:0] pa2 = {{2{pa2_lo[9]}}, pa2_lo};
		wire [11:0] pa3 = {{2{pa3_lo[9]}}, pa3_lo};
		wire [11:0] pa4 = {2'd0, po_a1[g*8 +: 8], 2'b10};
		wire [11:0] as0 = pa0 ^ pa1 ^ pa2;
		wire [11:0] ac0 = {(pa0[10:0] & pa1[10:0]) | (pa0[10:0] & pa2[10:0]) | (pa1[10:0] & pa2[10:0]), 1'b0};
		wire [11:0] at  = as0 ^ ac0;
		wire [11:0] au  = pa3 ^ pa4;
		wire [11:0] aco = (as0 & ac0) | (at & pa3);
		wire [11:0] aci = {aco[10:0], 1'b0};
		wire [11:0] asp = at ^ au;
		wire [11:0] acv = (asp & aci) | (~asp & pa4);
		assign qpa_s[g] = asp ^ aci;
		assign qpa_c[g] = {acv[10:0], 1'b0};

		wire [8:0] pb0_lo = {
			x_t_b[TX1][0] ? dh_b0[g][8:5] : 4'd0,
			x_t_b[TX0][0] ? dh_b0[g][4:0] : 5'd0
		};
		wire [8:0] pb1_lo = {
			y_t_b[TX1][0] ? dv_b0[g][8:5] : 4'd0,
			y_t_b[TX0][0] ? dv_b0[g][4:0] : 5'd0
		};
		wire [11:0] pb0 = {{3{pb0_lo[8]}}, pb0_lo};
		wire [11:0] pb1 = {{3{pb1_lo[8]}}, pb1_lo};
		wire [9:0] pb2_lo = {
			x_t_b[TX1][1] ? dh_b0[g][8:4] : 5'd0,
			x_t_b[TX0][1] ? {dh_b0[g][3:0], 1'b0} : 5'd0
		};
		wire [9:0] pb3_lo = {
			ytb_p3h ? dv_b0[g][8:7] : 2'd0,
			ytb_p3l ? dv_b0[g][6:4] : 3'd0,
			y_t_b[TX0][1] ? {dv_b0[g][3:0], 1'b0} : 5'd0
		};
		wire [11:0] pb2 = {{2{pb2_lo[9]}}, pb2_lo};
		wire [11:0] pb3 = {{2{pb3_lo[9]}}, pb3_lo};
		wire [11:0] pb4 = {2'd0, po_b1[g*8 +: 8], 2'b10};
		wire [11:0] bs0 = pb0 ^ pb1 ^ pb2;
		wire [11:0] bc0 = {(pb0[10:0] & pb1[10:0]) | (pb0[10:0] & pb2[10:0]) | (pb1[10:0] & pb2[10:0]), 1'b0};
		wire [11:0] bt  = bs0 ^ bc0;
		wire [11:0] bu  = pb3 ^ pb4;
		wire [11:0] bco = (bs0 & bc0) | (bt & pb3);
		wire [11:0] bci = {bco[10:0], 1'b0};
		wire [11:0] bsp = bt ^ bu;
		wire [11:0] bcv = (bsp & bci) | (~bsp & pb4);
		assign qpb_s[g] = bsp ^ bci;
		assign qpb_c[g] = {bcv[10:0], 1'b0};
	end
	endgenerate

	/* ---- E1 registers (with replicated dsub1 and rgbb1 for fanout <= 12) ---- */
	(* extract_reset = "no", max_fanout = 16 *) reg [3:0] fmt1;
	(* extract_reset = "no", max_fanout = 16 *) reg trn1, pm1;
	(* extract_reset = "no" *) reg rgbb1_qp;
	(* extract_reset = "no", max_fanout = 16 *) reg [23:0] base1;
	(* extract_reset = "no" *) reg [7:0] dmag_b1 [0:2];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [8:0] dsub1_c;
	(* extract_reset = "no" *) reg [11:0] qpa_s1 [0:2], qpa_c1 [0:2], qpb_s1 [0:2], qpb_c1 [0:2];
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			fmt1 <= 4'd0;
			trn1 <= 1'b0;
			pm1 <= 1'b0;
			rgbb1_qp <= 1'b0;
			base1 <= 24'd0;
			dsub1_c <= 9'd0;
			for (c = 0; c < 3; c = c + 1) begin
				dmag_b1[c] <= 8'd0;
				qpa_s1[c] <= 12'd0; qpa_c1[c] <= 12'd0;
				qpb_s1[c] <= 12'd0; qpb_c1[c] <= 12'd0;
			end
		end else begin
			fmt1 <= fmt0;
			trn1 <= trn && !pm;
			pm1 <= pm;
			rgbb1_qp <= fmt0_ctl_v;
			base1 <= base;
			dsub1_c <= {{3{dsub_e1_b}}, {3{dsub_e1_a}}, {3{dsub_e1}}};
			dmag_b1[0] <= dmag_e1;
			dmag_b1[1] <= dmag_e1_b;
			dmag_b1[2] <= dmag_e1_c;
			for (c = 0; c < 3; c = c + 1) begin
				qpa_s1[c] <= qpa_s[c]; qpa_c1[c] <= qpa_c[c];
				qpb_s1[c] <= qpb_s[c]; qpb_c1[c] <= qpb_c[c];
			end
		end
	end

	/* ---- E1b: the sums (qn = base1 +/- dmag1, qpa/qpb added in parallel <= 11 FO4) ---- */
	wire [11:0] qn [0:2];
	wire [11:0] qpa_w [0:2], qpb_w [0:2];
	wire [8:0] q_nc;
	generate
	for (g = 0; g < 3; g = g + 1) begin : g_q
		wire sgn_lo  = dsub1_c[g*3 + 0];
		wire sgn_mid = dsub1_c[g*3 + 1];
		wire sgn_hi  = dsub1_c[g*3 + 2];
		wire [7:0] dm_xor_lo = { sgn_mid ? ~dmag_b1[g][7:4] : dmag_b1[g][7:4], sgn_lo ? ~dmag_b1[g][3:0] : dmag_b1[g][3:0] };
		wire [3:0] qn_k0, qn_k1_0, qn_k1_1;
		wire qn_c4, qn_c8_0, qn_c8_1;
		am_add #(.W(4)) u_qn0  (.a(base1[g*8 +: 4]),     .b(dm_xor_lo[3:0]), .ci(sgn_lo), .s(qn_k0),   .co(qn_c4));
		am_add #(.W(4)) u_qn10 (.a(base1[g*8 + 4 +: 4]), .b(dm_xor_lo[7:4]), .ci(1'b0),   .s(qn_k1_0), .co(qn_c8_0));
		am_add #(.W(4)) u_qn11 (.a(base1[g*8 + 4 +: 4]), .b(dm_xor_lo[7:4]), .ci(1'b1),   .s(qn_k1_1), .co(qn_c8_1));
		wire qn_c8 = qn_c4 ? qn_c8_1 : qn_c8_0;
		wire [3:0] qn_hi = sgn_hi ? (qn_c8 ? 4'h0 : 4'hF) : (qn_c8 ? 4'h1 : 4'h0);
		assign qn[g] = { qn_hi, qn_c4 ? qn_k1_1 : qn_k1_0, qn_k0 };
		assign q_nc[g*3 + 0] = 1'b0;
		am_add #(.W(12)) u_qpa (
			.a(qpa_s1[g]), .b(qpa_c1[g]), .ci(1'b0), .s(qpa_w[g]), .co(q_nc[g*3 + 1])
		);
		am_add #(.W(12)) u_qpb (
			.a(qpb_s1[g]), .b(qpb_c1[g]), .ci(1'b0), .s(qpb_w[g]), .co(q_nc[g*3 + 2])
		);
	end
	endgenerate

	/* ---- E1b registers ---- */
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [4:0] fmt2_rgb_r, fmt2_rgba_r, fmt2_eac_r;
	(* extract_reset = "no" *) reg [1:0] fmt2_kind_r, fmt2_eac_hi_r;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0] trn2_c;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [2:0] pm2_c;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [8:0] rgbb2_c;
	(* extract_reset = "no" *) reg [11:0] qn_2 [0:2];
	(* extract_reset = "no" *) reg [11:0] qpa_2 [0:2], qpb_2 [0:2];
	wire f1_rgb  = (fmt1 <= 4'd3);
	wire f1_rgba = (fmt1 == 4'd4 || fmt1 == 4'd5);
	wire f1_eac  = (fmt1 >= 4'd6 && fmt1 <= 4'd9);
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			fmt2_rgb_r    <= 5'd0;
			fmt2_rgba_r   <= 5'd0;
			fmt2_eac_r    <= 5'd0;
			fmt2_kind_r   <= 2'd0;
			fmt2_eac_hi_r <= 2'd0;
			trn2_c <= 4'd0;
			pm2_c <= 3'd0;
			rgbb2_c <= 9'd0;
			for (c = 0; c < 3; c = c + 1) begin
				qn_2[c] <= 12'd0;
				qpa_2[c] <= 12'd0;
				qpb_2[c] <= 12'd0;
			end
		end else begin
			fmt2_rgb_r    <= {5{f1_rgb}};
			fmt2_rgba_r   <= {5{f1_rgba}};
			fmt2_eac_r    <= {5{f1_eac}};
			fmt2_kind_r   <= {2{fmt1[0]}};
			fmt2_eac_hi_r <= {2{fmt1[3]}};
			trn2_c <= {4{trn1}};
			pm2_c <= {3{pm1}};
			rgbb2_c <= {9{rgbb1_qp}};
			for (c = 0; c < 3; c = c + 1) begin
				qn_2[c] <= qn[c];
				qpa_2[c] <= qpa_w[c];
				qpb_2[c] <= qpb_w[c];
			end
		end
	end

	/* ---- E2: the clamps ---- */
	wire [23:0] pc;
	generate
	for (g = 0; g < 3; g = g + 1) begin : g_cl
		wire [11:0] qp_sel = {
			rgbb2_c[g*3 + 2] ? qpb_2[g][11:8] : qpa_2[g][11:8],
			rgbb2_c[g*3 + 1] ? qpb_2[g][7:4]  : qpa_2[g][7:4],
			rgbb2_c[g*3 + 0] ? qpb_2[g][3:0]  : qpa_2[g][3:0]
		};
		wire [7:0] cl_v = pm2_c[g] ? clamp8({{2{qp_sel[11]}}, qp_sel[11:2]}) : clamp8(qn_2[g]);
		assign pc[g*8 +: 8] = trn2_c[g] ? 8'd0 : cl_v;
	end
	endgenerate

	wire [31:0] rgbv = {trn2_c[3] ? 8'h00 : 8'hFF, pc};

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			o_kind <= 2'd0;
			o_texel <= 32'd0;
		end else begin
			o_kind <= fmt2_eac_r[4] ? {1'b1, fmt2_kind_r[0]} :
			          (fmt2_rgb_r[4] || fmt2_rgba_r[4]) ? {1'b0, fmt2_kind_r[0]} : 2'd0;
			o_texel[7:0]   <= fmt2_eac_r[0]  ? ea[7:0] :
			                  (fmt2_rgb_r[0] || fmt2_rgba_r[0]) ? rgbv[7:0] : 8'd0;
			o_texel[15:8]  <= fmt2_eac_r[1]  ? {5'd0, ea[10:8]} :
			                  (fmt2_rgb_r[1] || fmt2_rgba_r[1]) ? rgbv[15:8] : 8'd0;
			o_texel[23:16] <= fmt2_eac_r[2]  ? (fmt2_eac_hi_r[0] ? eb[7:0] : 8'd0) :
			                  (fmt2_rgb_r[2] || fmt2_rgba_r[2]) ? rgbv[23:16] : 8'd0;
			o_texel[31:24] <= fmt2_eac_r[3]  ? {5'd0, fmt2_eac_hi_r[1] ? eb[10:8] : 3'd0} :
			                  fmt2_rgba_r[3] ? ea[7:0] :
			                  fmt2_rgb_r[3]  ? rgbv[31:24] : 8'd0;
		end
	end

	wire unused_ok = &{1'b0, d_nc, p_nc, q_nc, opq, hm, ea[10:8],
		rgbv[31:24], wa_hi0[38:32], wb_hi0[38:32]};
endmodule

`default_nettype wire
