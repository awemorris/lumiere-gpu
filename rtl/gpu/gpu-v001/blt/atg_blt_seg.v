/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_blt_seg: the segment geometry of the blitter's 2D engine
 * (atg_blt_2d), combinational, in bytes: the length of the segment that
 * starts at pixel px (byte address da) and stays inside one destination
 * line (reversed: from px back to the line's start) and inside one row of
 * a 4x4 tile (a tiled destination or source), at most rem pixels; the
 * bytes back from the rightmost pixel of a reversed segment; the source
 * window (the source byte that maps to byte 0 of the destination line,
 * and the line of the segment's last source byte); the write's byte
 * enables: bytes p0 .. p0 + snu - 1 of the line without the KEEP bytes of
 * each 32-bit pixel.
 * See spec/gpu/blt/atg_blt_seg.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_blt_seg #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter BURST = 0,
	parameter USE_SNU_M1_ONLY = 0,
	parameter USE_IN_ROOM_ONLY = 0,
	parameter USE_IN_DA_PX_ONLY = 0,
	parameter USE_ROOM_TILE3_ONLY = 0
) (
	input wire [2:0] psl,	/* log2 of the pixel's bytes */
	input wire [LINE_SHIFT:0] line_pix,	/* LINE_BYTES >> psl */
	input wire rev,
	input wire dtile,
	input wire stile,
	input wire [3:0] keep,
	/* S_SB: the segment's length */
	input wire [LINE_SHIFT-1:0] da,	/* the byte of px in its line */
	input wire [1:0] px,
	input wire [1:0] spx,
	input wire [16:0] rem,
	input wire [LINE_SHIFT:0] in_room,
	input wire use_in_room,
	input wire [LINE_SHIFT:0] in_da_px,
	input wire use_in_da_px,
	input wire [2:0] in_room_tile3,
	input wire use_room_tile3,
	input wire [LINE_SHIFT:0] in_snu_m1,
	input wire use_snu_m1,
	output wire [LINE_SHIFT:0] seg_n,
	output wire seg_last,
	output wire [LINE_SHIFT:0] room,
	/* S_SC: back from the rightmost pixel (reversed) */
	input wire [LINE_SHIFT:0] sn,
	output wire [ADDR_W-1:0] back,
	/* S_SD: the source window */
	input wire [LINE_SHIFT:0] snu,
	input wire [LINE_SHIFT-1:0] dlo,	/* the byte of the first destination byte */
	input wire [ADDR_W-1:0] slo,
	output wire [ADDR_W-1:0] src_base,
	output wire [ADDR_W-LINE_SHIFT-1:0] last_line,	/* the line of the last source byte */
	/* S_WR: the byte enables */
	input wire [LINE_SHIFT-1:0] p0,
	output reg [LINE_BYTES-1:0] be
);
	localparam US = LINE_SHIFT;

	wire [US-1:0] p_da = da;
	wire [US:0] da_px, room_r, back_n, p_end;
	wire [ADDR_W-1:0] src_next, src_last;
	wire [7:0] seg_co_unused;
	assign seg_co_unused[7] = 1'b0;
	assign seg_co_unused[1:0] = 2'b00;
	wire [3:0] cs_co_unused;

	/* Pre-shift da by pixel size (da_px = p_da >> psl) */
	generate
		if (USE_IN_DA_PX_ONLY) begin : g_dapx_in
			assign da_px = in_da_px;
		end else begin : g_dapx_dyn
			assign da_px = use_in_da_px ? in_da_px :
			               (psl == 3'd4) ? {5'b00000, p_da[US-1:4]} :
			               (psl == 3'd3) ? {4'b0000, p_da[US-1:3]}  :
			               (psl == 3'd2) ? {3'b000, p_da[US-1:2]}   :
			               (psl == 3'd1) ? {2'b00, p_da[US-1:1]}    : {1'b0, p_da};
		end
	endgenerate

	/* Line pixels: LINE_BYTES >> psl */
	wire [US:0] line_pixels = line_pix;

	/* Forward: line_pixels - da_px; Reverse: da_px + 1 */
	wire [US:0] room_f;

`ifdef SYNTH_ASIC
	/* Helper function: {c_top, fcr[US+1]} for (a + ~b + ~c + 2 >= 0), split [2:0] + [US:3] CSLA. */
	function automatic [1:0] fn_csa_ge0_p2_2b;
		input [US:0] a;
		input [US:0] b;
		input [US:0] c;
		reg [US:0] fa, fb, fc, bc_xor, bc_or, bc_and, fs;
		reg [US+1:0] fcr;
		reg [2:1] lg0_n;
		reg lp0_n2, lg1_p2, c3;
		reg [US:3] hg0_n, hp0_n, hg1_p, hp1_p;
		reg [US:5] hg2_n;
		reg c_hi0_n, c_hi1_n, c_top;
		integer k;
		begin
			fa = a;
			fb = ~b;
			fc = ~c;
			bc_xor = fb ^ fc;
			bc_or  = fb | fc;
			bc_and = fb & fc;
			fs     = (fa & ~bc_xor) | (~fa & bc_xor);
			fcr    = {(fa & bc_or) | bc_and, 1'b1};
			/* Low [2:1] (fcr[0]=1, ci=1 => carry into bit 1 is 1'b1) */
			lg0_n[1] = ~(fs[1] | fcr[1]);
			lg0_n[2] = ~(fs[2] & fcr[2]);
			lp0_n2   = ~(fs[2] | fcr[2]);
			lg1_p2   = ~(lg0_n[2] & (lp0_n2 | lg0_n[1]));
			c3 = lg1_p2;
			/* High [US:3] in parallel for ci_3 = 0 and ci_3 = 1 */
			for (k = 3; k <= US; k = k + 1) begin
				hg0_n[k] = ~(fs[k] & fcr[k]);
				hp0_n[k] = ~(fs[k] | fcr[k]);
			end
			for (k = 3; k <= US; k = k + 1) begin
				hg1_p[k] = (k >= 4) ? (~(hg0_n[k] & (hp0_n[k] | hg0_n[k-1]))) : ~hg0_n[k];
				hp1_p[k] = (k >= 4) ? (~(hp0_n[k] | hp0_n[k-1])) : ~hp0_n[3];
			end
			for (k = 5; k <= US; k = k + 1) begin
				hg2_n[k] = ~(hg1_p[k] | (hp1_p[k] & hg1_p[k-2]));
			end
			if (US == 5) begin
				c_hi0_n = hg2_n[5];
				c_hi1_n = hg2_n[5] & ~(hp1_p[5] & ~hp0_n[3]);
			end else begin
				c_hi0_n = hg2_n[6];
				c_hi1_n = hg2_n[6] & ~(hp1_p[6] & hp1_p[4]);
			end
			c_top = ~(c3 ? c_hi1_n : c_hi0_n);
			fn_csa_ge0_p2_2b = {c_top, fcr[US+1]};
		end
	endfunction

	function automatic fn_csa_ge0_p2;
		input [US:0] a;
		input [US:0] b;
		input [US:0] c;
		reg [1:0] sp;
		begin
			sp = fn_csa_ge0_p2_2b(a, b, c);
			fn_csa_ge0_p2 = sp[1] & sp[0];
		end
	endfunction

	/* Helper: {c3_out, c_hi1, c_hi0, fcr[US+1]} for (a - b > {0, c3}) <=> (a + ~b + ~{0, c3} + 1 >= 0). */
	function automatic [3:0] fn_csa_gt3_split;
		input [US:0] a;
		input [US:0] b;
		input [2:0]  c3;
		reg [US:0] fs;
		reg [US+1:1] fcr;
		reg [2:0] fa2, bc_x2, bc_on2, bc_an2;
		reg lg0_n1, lp0_n1, lg0_n2, lp0_n2, lg1_p1, c3_out;
		reg [US:3] hg0_n, hp0_n, hg1_p, hp1_p;
		reg [US:5] hg2_n;
		reg c_hi0_n, c_hi1_n;
		integer k;
		begin
			fa2 = a[2:0];
			bc_x2  = b[2:0] ^ c3;
			bc_on2 = ~(b[2:0] & c3);
			bc_an2 = ~(b[2:0] | c3);
			fs[2:0] = (fa2 & ~bc_x2) | (~fa2 & bc_x2);
			for (k = 0; k < 3; k = k + 1) begin
				fcr[k+1] = (fa2[k] & bc_on2[k]) | bc_an2[k];
			end
			for (k = 3; k <= US; k = k + 1) begin
				fs[k] = a[k] ^ b[k];
				fcr[k+1] = a[k] | ~b[k];
			end
			lg0_n1 = ~(fs[1] & fcr[1]);
			lp0_n1 = ~(fs[1] | fcr[1]);
			lg0_n2 = ~(fs[2] & fcr[2]);
			lp0_n2 = ~(fs[2] | fcr[2]);
			lg1_p1 = ~(lg0_n1 & (lp0_n1 | ~fs[0]));
			c3_out = ~(lg0_n2 & (lp0_n2 | ~lg1_p1));
			for (k = 3; k <= US; k = k + 1) begin
				hg0_n[k] = ~(fs[k] & fcr[k]);
				hp0_n[k] = ~(fs[k] | fcr[k]);
			end
			for (k = 3; k <= US; k = k + 1) begin
				hg1_p[k] = (k >= 4) ? (~(hg0_n[k] & (hp0_n[k] | hg0_n[k-1]))) : ~hg0_n[k];
				hp1_p[k] = (k >= 4) ? (~(hp0_n[k] | hp0_n[k-1])) : ~hp0_n[3];
			end
			for (k = 5; k <= US; k = k + 1) begin
				hg2_n[k] = ~(hg1_p[k] | (hp1_p[k] & hg1_p[k-2]));
			end
			if (US == 5) begin
				c_hi0_n = hg2_n[5];
				c_hi1_n = hg2_n[5] & ~(hp1_p[5] & ~hp0_n[3]);
			end else begin
				c_hi0_n = hg2_n[6];
				c_hi1_n = hg2_n[6] & ~(hp1_p[6] & hp1_p[4]);
			end
			fn_csa_gt3_split = {c3_out, ~c_hi1_n, ~c_hi0_n, fcr[US+1]};
		end
	endfunction

	function automatic fn_csa_gt3;
		input [US:0] a;
		input [US:0] b;
		input [2:0]  c3;
		reg [3:0] sp;
		begin
			sp = fn_csa_gt3_split(a, b, c3);
			fn_csa_gt3 = sp[0] & (sp[3] ? sp[2] : sp[1]);
		end
	endfunction

	/* Helper: ~rsum[US+1] = (a - b + 1 >= 0) <=> (a + ~b + 2 >= 0), alternating AOI/OAI CLA. */
	function automatic fn_rr_le;
		input [US:0] a;
		input [US:0] b;
		reg [US+1:0] ra, rb, rc, rs, rcr;
		reg [US:0] g0_n, kp0_n, g1_p, p1_p, g2_n, p2_n, g3_p;
		reg c_top;
		integer k;
		begin
			ra = {1'b0, a};
			rb = {1'b1, ~b};
			rc = {{US{1'b0}}, 2'b10};
			rs = ra ^ rb ^ rc;
			rcr = {((ra[US:0] & rb[US:0]) | (rb[US:0] & rc[US:0]) | (ra[US:0] & rc[US:0])), 1'b0};
			for (k = 0; k <= US; k = k + 1) begin
				g0_n[k] = ~(rs[k] & rcr[k]);
				kp0_n[k] = ~(rs[k] | rcr[k]);
			end
			for (k = 0; k <= US; k = k + 1) begin
				g1_p[k] = (k >= 1) ? (~(g0_n[k] & (kp0_n[k] | g0_n[k-1]))) : ~g0_n[k];
				p1_p[k] = (k >= 1) ? (~(kp0_n[k] | kp0_n[k-1])) : 1'b0;
			end
			for (k = 0; k <= US; k = k + 1) begin
				g2_n[k] = (k >= 2) ? (~(g1_p[k] | (p1_p[k] & g1_p[k-2]))) : ~g1_p[k];
				p2_n[k] = (k >= 2) ? (~(p1_p[k] & p1_p[k-2])) : 1'b1;
			end
			for (k = 0; k <= US; k = k + 1) begin
				g3_p[k] = (k >= 4) ? (~(g2_n[k] & (p2_n[k] | g2_n[k-4]))) : ~g2_n[k];
			end
			c_top = g3_p[US];
			fn_rr_le = ~(rcr[US+1] ^ c_top);
		end
	endfunction

	/* Parallel alternating AOI/OAI CLA borrow room_f/room_r (<= 7 cmos3). */
	wire [US:0] rf_in_only, rr_in_only;
	assign rf_in_only[0] = line_pixels[0] ^ in_da_px[0];
	assign rr_in_only[0] = ~in_da_px[0];
	genvar g_rfi;
	generate
		wire [US-1:0] inl = ~line_pixels[US-1:0];
		wire [US-1:0] ig_n = ~(inl & in_da_px[US-1:0]);
		wire [US-1:0] ip_n = ~(inl | in_da_px[US-1:0]);
		wire [US-1:0] ig1_p, ip1_p, ig2_n, ip2_n, ig3_p;
		wire [US:0] ibor;
		assign ibor[0] = 1'b0;
		for (g_rfi = 0; g_rfi < US; g_rfi = g_rfi + 1) begin : g_iks
			if (g_rfi >= 1) begin : g_l1_hi
				assign ig1_p[g_rfi] = ~(ig_n[g_rfi] & (ip_n[g_rfi] | ig_n[g_rfi-1]));
				assign ip1_p[g_rfi] = ~(ip_n[g_rfi] | ip_n[g_rfi-1]);
			end else begin : g_l1_lo
				assign ig1_p[g_rfi] = ~ig_n[0];
				assign ip1_p[g_rfi] = 1'b0;
			end
			if (g_rfi >= 2) begin : g_l2_hi
				assign ig2_n[g_rfi] = ~(ig1_p[g_rfi] | (ip1_p[g_rfi] & ig1_p[g_rfi-2]));
				assign ip2_n[g_rfi] = ~(ip1_p[g_rfi] & ip1_p[g_rfi-2]);
			end else begin : g_l2_lo
				assign ig2_n[g_rfi] = ~ig1_p[g_rfi];
				assign ip2_n[g_rfi] = 1'b1;
			end
			if (g_rfi >= 4) begin : g_l3_hi
				assign ig3_p[g_rfi] = ~(ig2_n[g_rfi] & (ip2_n[g_rfi] | ig2_n[g_rfi-4]));
			end else begin : g_l3_lo
				assign ig3_p[g_rfi] = ~ig2_n[g_rfi];
			end
			assign ibor[g_rfi+1] = ig3_p[g_rfi];
		end
		for (g_rfi = 1; g_rfi < US; g_rfi = g_rfi + 1) begin : g_rfi_bits
			assign rf_in_only[g_rfi] = (line_pixels[g_rfi] ^ in_da_px[g_rfi]) ^ ibor[g_rfi];
			assign rr_in_only[g_rfi] = in_da_px[g_rfi] ^ (&in_da_px[g_rfi-1:0]);
		end
	endgenerate
	assign rf_in_only[US] = (line_pixels[US] ^ in_da_px[US]) ^ ibor[US];
	assign rr_in_only[US] = in_da_px[US] ^ (&in_da_px[US-1:0]);

	assign room_f = rf_in_only;
	assign room_r = rr_in_only;
`else
	assign room_f[0] = da_px[0];
	assign room_r[0] = ~da_px[0];

	genvar g_rf;
	generate
		for (g_rf = 1; g_rf < US; g_rf = g_rf + 1) begin : g_rf_bits
			assign room_f[g_rf] = (|line_pixels[US:g_rf+1]) ?
				(da_px[g_rf] ^ (|da_px[g_rf-1:0])) :
				((da_px[g_rf-1:0] == {g_rf{1'b0}}) & line_pixels[g_rf]);
			assign room_r[g_rf] = da_px[g_rf] ^ (&da_px[g_rf-1:0]);
		end
	endgenerate

	assign room_f[US] = (da_px[US-1:0] == {US{1'b0}}) & line_pixels[US];
	assign room_r[US] = da_px[US] ^ (&da_px[US-1:0]);
`endif
	wire [2:0] tile_room_d = {px == 2'b00, px[1] ^ px[0], px[0]};
	wire [2:0] tile_room_s = {spx == 2'b00, spx[1] ^ spx[0], spx[0]};

	wire rem_large = |rem[16:US];
	wire tiled = dtile || stile;

	wire [US:0] fwd_rem = {1'b0, rem[US-1:0]};
	wire [US:0] room_line = rev ? room_r : room_f;
	wire [2:0] room_tile3;
	wire [US:0] eff_room;
	wire rem_done;
`ifdef SYNTH_ASIC
	generate
		if (USE_ROOM_TILE3_ONLY) begin : g_rt3_in
			assign room_tile3 = in_room_tile3;
		end else begin : g_rt3_dyn
			wire [2:0] room_t3 = tile_room_d;
			wire [2:0] room_s3 = tile_room_s;
			wire [2:0] room_tile3_comb = (dtile && stile) ? (room_t3 < room_s3 ? room_t3 : room_s3) :
			                             dtile ? room_t3 : room_s3;
			assign room_tile3 = use_room_tile3 ? in_room_tile3 : room_tile3_comb;
		end
	endgenerate
	generate
		if (USE_IN_ROOM_ONLY || BURST) begin : g_asic_in
			assign room     = room_line;
			assign eff_room = in_room;
			assign rem_done = !rem_large && (fwd_rem <= eff_room);
			assign seg_n =
				({(US+1){rem_done}}                  & fwd_rem) |
				({(US+1){!rem_done && use_in_room}}  & in_room) |
				({(US+1){!rem_done && !use_in_room}} & room);
		end else begin : g_asic_dyn
			/* Parallel room_f/room_r & CSA tile/rem compares before rev/use_in_room mux (<= 13 cmos3). */
			wire use_rt3_eff = USE_ROOM_TILE3_ONLY ? 1'b1 : use_room_tile3;
			wire [2:0] room_t3 = tile_room_d;
			wire [2:0] room_s3 = tile_room_s;
			wire t3_lt_s3 = (room_t3 < room_s3);

			wire [US:0] rf_eff, rr_eff;
			wire take_tile_f, take_tile_r, rem_le_rf, rem_le_rr;

			if (USE_IN_DA_PX_ONLY) begin : g_dpx_in_only
				assign rf_eff = rf_in_only;
				assign rr_eff = rr_in_only;
				if (USE_ROOM_TILE3_ONLY) begin : g_tt_i3
					wire [3:0] ttf_sp = fn_csa_gt3_split(line_pixels, in_da_px, in_room_tile3);
					wire ttf_gate_n = ~(tiled && ttf_sp[0]);
					wire ttf_0_n = ttf_gate_n | ~ttf_sp[1];
					wire ttf_1_n = ttf_gate_n | ~ttf_sp[2];
					assign take_tile_f = ~(ttf_sp[3] ? ttf_1_n : ttf_0_n);
					assign take_tile_r = tiled && ((|in_da_px[US:3]) || (in_da_px[2:0] >= in_room_tile3));
				end else begin : g_tt_dyn3
					wire ttf_i3 = fn_csa_gt3(line_pixels, in_da_px, in_room_tile3);
					wire ttf_t3 = fn_csa_gt3(line_pixels, in_da_px, room_t3);
					wire ttf_s3 = fn_csa_gt3(line_pixels, in_da_px, room_s3);
					assign take_tile_f = tiled && (use_rt3_eff ? ttf_i3 : ((dtile && (!stile || t3_lt_s3)) ? ttf_t3 : ttf_s3));
					assign take_tile_r = tiled && ((|in_da_px[US:3]) || (in_da_px[2:0] >= room_tile3));
				end
				assign rem_le_rf = fn_csa_ge0_p2(line_pixels, in_da_px, fwd_rem);
				assign rem_le_rr = fn_rr_le(in_da_px, fwd_rem);
			end else begin : g_dpx_dyn
				wire [5:0] dpx_sel = {
					use_in_da_px,
					!use_in_da_px && (psl == 3'd4),
					!use_in_da_px && (psl == 3'd3),
					!use_in_da_px && (psl == 3'd2),
					!use_in_da_px && (psl == 3'd1),
					!use_in_da_px && (psl != 3'd4) && (psl != 3'd3) && (psl != 3'd2) && (psl != 3'd1)
				};
				wire [US:0] rf_p_w [0:4];
				wire [US:0] rr_p_w [0:4];
				wire [5:0]  rem_le_rf_k, rem_le_rr_k, take_tile_f_k, take_tile_r_k;
				genvar g_pl, g_rb;
				for (g_pl = 0; g_pl < 5; g_pl = g_pl + 1) begin : g_rf_pl
					wire [US:0] dp = (g_pl == 4) ? {5'b00000, p_da[US-1:4]} :
					                 (g_pl == 3) ? {4'b0000,  p_da[US-1:3]} :
					                 (g_pl == 2) ? {3'b000,   p_da[US-1:2]} :
					                 (g_pl == 1) ? {2'b00,    p_da[US-1:1]} : {1'b0, p_da};
					wire [US-1:0] bg_n = ~(inl & dp[US-1:0]);
					wire [US-1:0] bp_n = ~(inl | dp[US-1:0]);
					wire [US-1:0] bg1_p, bp1_p, bg2_n, bp2_n, bg3_p;
					wire [US:0] br;
					assign br[0] = 1'b0;
					for (g_rb = 0; g_rb < US; g_rb = g_rb + 1) begin : g_bks
						assign bg1_p[g_rb] = (g_rb >= 1) ? (~(bg_n[g_rb] & (bp_n[g_rb] | bg_n[g_rb-1]))) : ~bg_n[0];
						assign bp1_p[g_rb] = (g_rb >= 1) ? (~(bp_n[g_rb] | bp_n[g_rb-1])) : 1'b0;
						assign bg2_n[g_rb] = (g_rb >= 2) ? (~(bg1_p[g_rb] | (bp1_p[g_rb] & bg1_p[g_rb-2]))) : ~bg1_p[g_rb];
						assign bp2_n[g_rb] = (g_rb >= 2) ? (~(bp1_p[g_rb] & bp1_p[g_rb-2])) : 1'b1;
						assign bg3_p[g_rb] = (g_rb >= 4) ? (~(bg2_n[g_rb] & (bp2_n[g_rb] | bg2_n[g_rb-4]))) : ~bg2_n[g_rb];
						assign br[g_rb+1] = bg3_p[g_rb];
					end
					assign rr_p_w[g_pl][0] = ~dp[0];
					assign rr_p_w[g_pl][1] = dp[1] ^ dp[0];
					assign rr_p_w[g_pl][2] = dp[2] ^ (dp[1] & dp[0]);
					assign rf_p_w[g_pl][0] = line_pixels[0] ^ dp[0];
					assign rf_p_w[g_pl][1] = (line_pixels[1] ^ dp[1]) ^ br[1];
					assign rf_p_w[g_pl][2] = (line_pixels[2] ^ dp[2]) ^ br[2];
					for (g_rb = 3; g_rb < US; g_rb = g_rb + 1) begin : g_rrb
						assign rf_p_w[g_pl][g_rb] = (line_pixels[g_rb] ^ dp[g_rb]) ^ br[g_rb];
						assign rr_p_w[g_pl][g_rb] = dp[g_rb] ^ (&dp[g_rb-1:0]);
					end
					assign rf_p_w[g_pl][US] = (line_pixels[US] ^ dp[US]) ^ br[US];
					assign rr_p_w[g_pl][US] = dp[US] ^ (&dp[US-1:0]);

					if (USE_ROOM_TILE3_ONLY) begin : g_pl_i3
						assign take_tile_f_k[g_pl] = tiled && fn_csa_gt3(line_pixels, dp, in_room_tile3);
					end else begin : g_pl_d3
						wire pk_i3 = fn_csa_gt3(line_pixels, dp, in_room_tile3);
						wire pk_t3 = fn_csa_gt3(line_pixels, dp, room_t3);
						wire pk_s3 = fn_csa_gt3(line_pixels, dp, room_s3);
						assign take_tile_f_k[g_pl] = tiled && (use_rt3_eff ? pk_i3 : ((dtile && (!stile || t3_lt_s3)) ? pk_t3 : pk_s3));
					end
					assign take_tile_r_k[g_pl] = tiled && ((|dp[US:3]) || (dp[2:0] >= room_tile3));
					assign rem_le_rf_k[g_pl] = fn_csa_ge0_p2(line_pixels, dp, fwd_rem);
					assign rem_le_rr_k[g_pl] = fn_rr_le(dp, fwd_rem);
				end

				/* Branch 5: in_da_px */
				if (USE_ROOM_TILE3_ONLY) begin : g_b5_i3
					assign take_tile_f_k[5] = tiled && fn_csa_gt3(line_pixels, in_da_px, in_room_tile3);
				end else begin : g_b5_d3
					wire b5_i3 = fn_csa_gt3(line_pixels, in_da_px, in_room_tile3);
					wire b5_t3 = fn_csa_gt3(line_pixels, in_da_px, room_t3);
					wire b5_s3 = fn_csa_gt3(line_pixels, in_da_px, room_s3);
					assign take_tile_f_k[5] = tiled && (use_rt3_eff ? b5_i3 : ((dtile && (!stile || t3_lt_s3)) ? b5_t3 : b5_s3));
				end
				assign take_tile_r_k[5] = tiled && ((|in_da_px[US:3]) || (in_da_px[2:0] >= room_tile3));
				assign rem_le_rf_k[5] = fn_csa_ge0_p2(line_pixels, in_da_px, fwd_rem);
				assign rem_le_rr_k[5] = fn_rr_le(in_da_px, fwd_rem);

				/* Balanced 4-cmos3 6:1 mux for rf_eff and rr_eff */
				wire [US:0] rfn_5 = ~({(US+1){dpx_sel[5]}} & rf_in_only);
				wire [US:0] rfn_4 = ~({(US+1){dpx_sel[4]}} & rf_p_w[4]);
				wire [US:0] rfn_3 = ~({(US+1){dpx_sel[3]}} & rf_p_w[3]);
				wire [US:0] rfn_2 = ~({(US+1){dpx_sel[2]}} & rf_p_w[2]);
				wire [US:0] rfn_1 = ~({(US+1){dpx_sel[1]}} & rf_p_w[1]);
				wire [US:0] rfn_0 = ~({(US+1){dpx_sel[0]}} & rf_p_w[0]);
				wire [US:0] rfp_54 = ~(rfn_5 & rfn_4);
				wire [US:0] rfp_32 = ~(rfn_3 & rfn_2);
				wire [US:0] rfp_10 = ~(rfn_1 & rfn_0);
				assign rf_eff = rfp_54 | rfp_32 | rfp_10;

				wire [US:0] rrn_5 = ~({(US+1){dpx_sel[5]}} & rr_in_only);
				wire [US:0] rrn_4 = ~({(US+1){dpx_sel[4]}} & rr_p_w[4]);
				wire [US:0] rrn_3 = ~({(US+1){dpx_sel[3]}} & rr_p_w[3]);
				wire [US:0] rrn_2 = ~({(US+1){dpx_sel[2]}} & rr_p_w[2]);
				wire [US:0] rrn_1 = ~({(US+1){dpx_sel[1]}} & rr_p_w[1]);
				wire [US:0] rrn_0 = ~({(US+1){dpx_sel[0]}} & rr_p_w[0]);
				wire [US:0] rrp_54 = ~(rrn_5 & rrn_4);
				wire [US:0] rrp_32 = ~(rrn_3 & rrn_2);
				wire [US:0] rrp_10 = ~(rrn_1 & rrn_0);
				assign rr_eff = rrp_54 | rrp_32 | rrp_10;

				assign take_tile_f = |(dpx_sel & take_tile_f_k);
				assign take_tile_r = |(dpx_sel & take_tile_r_k);
				assign rem_le_rf   = |(dpx_sel & rem_le_rf_k);
				assign rem_le_rr   = |(dpx_sel & rem_le_rr_k);
			end

			wire rem_hi_z      = !(|fwd_rem[US:3]);
			wire rem_le_t3     = rem_hi_z && (fwd_rem[2:0] <= room_t3);
			wire rem_le_s3     = rem_hi_z && (fwd_rem[2:0] <= room_s3);
			wire rem_le_i3     = rem_hi_z && (fwd_rem[2:0] <= in_room_tile3);
			wire rem_le_tile   = !tiled || (use_rt3_eff ? rem_le_i3 : ((!dtile || rem_le_t3) && (!stile || rem_le_s3)));
			wire cond_rem_base = !rem_large && rem_le_tile;
			wire cond_fwd_rem  = !use_in_room && !rev && cond_rem_base;
			wire cond_rev_rem  = !use_in_room &&  rev && cond_rem_base;
			wire rem_done_in   = !rem_large && (fwd_rem <= in_room);

			wire [US:0] room_f_w = {take_tile_f ? {(US-2){1'b0}} : rf_eff[US:3],
			                        take_tile_f ? room_tile3     : rf_eff[2:0]};
			wire [US:0] room_r_w = {take_tile_r ? {(US-2){1'b0}} : rr_eff[US:3],
			                        take_tile_r ? room_tile3     : rr_eff[2:0]};
			wire [US:0] room_calc = rev ? room_r_w : room_f_w;
			assign room     = room_calc;
			assign eff_room = use_in_room ? in_room : room_calc;
			assign rem_done = (use_in_room && rem_done_in) | (cond_fwd_rem & rem_le_rf) | (cond_rev_rem & rem_le_rr);

			wire [US:0] seg_n_rev   = (cond_rem_base && rem_le_rr) ? fwd_rem : room_r_w;
			wire [US:0] seg_n_in    = rem_done_in ? fwd_rem : in_room;
			wire [US:0] seg_n_other = use_in_room ? seg_n_in : seg_n_rev;
			if (USE_IN_DA_PX_ONLY) begin : g_sn_in_2b
				wire [1:0] rem_rf_2b = fn_csa_ge0_p2_2b(line_pixels, in_da_px, fwd_rem);
				wire rem_fwd_pre   = !use_in_room && !rev && !rem_large && rem_rf_2b[0] && rem_rf_2b[1];
				wire rem_fwd_hit   = rem_fwd_pre && rem_le_tile;
				wire [US:0] seg_n_fwd = rem_fwd_hit ? fwd_rem : room_f_w;
				assign seg_n = (use_in_room || rev) ? seg_n_other : seg_n_fwd;
			end else begin : g_sn_dyn_1b
				wire [US:0] seg_n_fwd = (cond_rem_base && rem_le_rf) ? fwd_rem : room_f_w;
				assign seg_n = (use_in_room || rev) ? seg_n_other : seg_n_fwd;
			end
		end
	endgenerate
	assign seg_last = rem_done;
`else
	generate
		if (USE_ROOM_TILE3_ONLY) begin : g_rt3_in
			assign room_tile3 = in_room_tile3;
		end else begin : g_rt3_dyn
			wire [2:0] room_t3 = tile_room_d;
			wire [2:0] room_s3 = tile_room_s;
			wire [2:0] room_tile3_comb = (dtile && stile) ? (room_t3 < room_s3 ? room_t3 : room_s3) :
			                             dtile ? room_t3 : room_s3;
			assign room_tile3 = use_room_tile3 ? in_room_tile3 : room_tile3_comb;
		end
	endgenerate
	/* Parallel forward/reverse tile comparison before rev mux cuts leg_room to <= 10 cmos3. */
	wire take_tile_f = tiled && ((|room_f[US:3]) || (room_tile3 < room_f[2:0]));
	wire take_tile_r = tiled && ((|room_r[US:3]) || (room_tile3 < room_r[2:0]));
	wire [US:0] room_calc_f = {take_tile_f ? {(US-2){1'b0}} : room_f[US:3],
	                           take_tile_f ? room_tile3     : room_f[2:0]};
	wire [US:0] room_calc_r = {take_tile_r ? {(US-2){1'b0}} : room_r[US:3],
	                           take_tile_r ? room_tile3     : room_r[2:0]};
	wire [US:0] room_calc = rev ? room_calc_r : room_calc_f;
	assign room = room_calc;
	generate
		if (USE_IN_ROOM_ONLY || BURST) begin : g_eff_in
			assign eff_room = in_room;
		end else begin : g_eff_dyn
			assign eff_room = use_in_room ? in_room : room_calc;
		end
	endgenerate

	assign rem_done = !rem_large && (fwd_rem <= eff_room);
`endif
`ifndef SYNTH_ASIC
	assign seg_n = rem_done ? fwd_rem : eff_room;
	assign seg_last = rem_done;
`endif

	/* The bytes back from the rightmost pixel, and the source window. */
	am_sub #(.W(US + 1)) s_bn (.a(sn), .b({(US + 1){1'b0}}), .bi(1'b1), .d(back_n), .bo(seg_co_unused[2]));
	assign back = (psl == 3'd4) ? {{(ADDR_W - US - 5){1'b0}}, back_n, 4'b0000} :
	              (psl == 3'd3) ? {{(ADDR_W - US - 4){1'b0}}, back_n, 3'b000}  :
	              (psl == 3'd2) ? {{(ADDR_W - US - 3){1'b0}}, back_n, 2'b00}   :
	              (psl == 3'd1) ? {{(ADDR_W - US - 2){1'b0}}, back_n, 1'b0}    :
	                              {{(ADDR_W - US - 1){1'b0}}, back_n};
	wire [7:0] snu_m1_8;
	wire snu_m1_bo;
	generate
		if (USE_SNU_M1_ONLY) begin : g_snum1_in
			assign snu_m1_8 = {{(7-US){1'b0}}, in_snu_m1};
			assign snu_m1_bo = 1'b0;
		end else begin : g_snum1_dyn
			wire [7:0] snu_m1_comb_8;
			am_sub #(.W(8)) s_snum1 (.a({{(7-US){1'b0}}, snu}), .b(8'd1), .bi(1'b0), .d(snu_m1_comb_8), .bo(snu_m1_bo));
			assign snu_m1_8 = use_snu_m1 ? {{(7-US){1'b0}}, in_snu_m1} : snu_m1_comb_8;
		end
	endgenerate
`ifdef SYNTH_KINTEX7
	/* 16+16 carry-select on Kintex-7 keeps CARRY4 Pre<=1, Post<=1 (Rule 1 clean). */
	wire sb_bo_lo, sb_bo_hi0, sb_bo_hi1;
	wire [ADDR_W-17:0] sb_hi0, sb_hi1;
	am_sub #(.W(16))        s_sb_lo  (.a(slo[15:0]),        .b({{(16-US){1'b0}}, dlo}), .bi(1'b0), .d(src_base[15:0]), .bo(sb_bo_lo));
	am_sub #(.W(ADDR_W-16)) s_sb_hi0 (.a(slo[ADDR_W-1:16]), .b({(ADDR_W-16){1'b0}}),     .bi(1'b0), .d(sb_hi0),         .bo(sb_bo_hi0));
	am_sub #(.W(ADDR_W-16)) s_sb_hi1 (.a(slo[ADDR_W-1:16]), .b({(ADDR_W-16){1'b0}}),     .bi(1'b1), .d(sb_hi1),         .bo(sb_bo_hi1));
	assign src_base[ADDR_W-1:16] = sb_bo_lo ? sb_hi1 : sb_hi0;
	assign seg_co_unused[3] = sb_bo_lo ? sb_bo_hi1 : sb_bo_hi0;

	wire [15:0] sl_op_lo = {{8{snu_m1_8[7]}}, snu_m1_8};
	wire [ADDR_W-17:0] sl_op_hi = {(ADDR_W-16){snu_m1_8[7]}};
	wire sl_c0, sl_c10, sl_c11;
	wire [ADDR_W-17:0] sl_hi0, sl_hi1;
	am_add #(.W(16))        a_sl_lo  (.a(slo[15:0]),        .b(sl_op_lo), .ci(1'b0), .s(src_last[15:0]), .co(sl_c0));
	am_add #(.W(ADDR_W-16)) a_sl_hi0 (.a(slo[ADDR_W-1:16]), .b(sl_op_hi), .ci(1'b0), .s(sl_hi0),         .co(sl_c10));
	am_add #(.W(ADDR_W-16)) a_sl_hi1 (.a(slo[ADDR_W-1:16]), .b(sl_op_hi), .ci(1'b1), .s(sl_hi1),         .co(sl_c11));
	assign src_last[ADDR_W-1:16] = sl_c0 ? sl_hi1 : sl_hi0;
	assign src_next = src_last;
	assign seg_co_unused[4] = sl_c0 ? sl_c11 : sl_c10;
	wire cs_b3_dummy = sb_bo_hi1 & sl_c11;
`elsif SYNTH_KINTEX_ULTRASCALE
	/* 16+16 carry-select on Kintex-7 keeps CARRY4 Pre<=1, Post<=1 (Rule 1 clean). */
	wire sb_bo_lo, sb_bo_hi0, sb_bo_hi1;
	wire [ADDR_W-17:0] sb_hi0, sb_hi1;
	am_sub #(.W(16))        s_sb_lo  (.a(slo[15:0]),        .b({{(16-US){1'b0}}, dlo}), .bi(1'b0), .d(src_base[15:0]), .bo(sb_bo_lo));
	am_sub #(.W(ADDR_W-16)) s_sb_hi0 (.a(slo[ADDR_W-1:16]), .b({(ADDR_W-16){1'b0}}),     .bi(1'b0), .d(sb_hi0),         .bo(sb_bo_hi0));
	am_sub #(.W(ADDR_W-16)) s_sb_hi1 (.a(slo[ADDR_W-1:16]), .b({(ADDR_W-16){1'b0}}),     .bi(1'b1), .d(sb_hi1),         .bo(sb_bo_hi1));
	assign src_base[ADDR_W-1:16] = sb_bo_lo ? sb_hi1 : sb_hi0;
	assign seg_co_unused[3] = sb_bo_lo ? sb_bo_hi1 : sb_bo_hi0;

	wire [15:0] sl_op_lo = {{8{snu_m1_8[7]}}, snu_m1_8};
	wire [ADDR_W-17:0] sl_op_hi = {(ADDR_W-16){snu_m1_8[7]}};
	wire sl_c0, sl_c10, sl_c11;
	wire [ADDR_W-17:0] sl_hi0, sl_hi1;
	am_add #(.W(16))        a_sl_lo  (.a(slo[15:0]),        .b(sl_op_lo), .ci(1'b0), .s(src_last[15:0]), .co(sl_c0));
	am_add #(.W(ADDR_W-16)) a_sl_hi0 (.a(slo[ADDR_W-1:16]), .b(sl_op_hi), .ci(1'b0), .s(sl_hi0),         .co(sl_c10));
	am_add #(.W(ADDR_W-16)) a_sl_hi1 (.a(slo[ADDR_W-1:16]), .b(sl_op_hi), .ci(1'b1), .s(sl_hi1),         .co(sl_c11));
	assign src_last[ADDR_W-1:16] = sl_c0 ? sl_hi1 : sl_hi0;
	assign src_next = src_last;
	assign seg_co_unused[4] = sl_c0 ? sl_c11 : sl_c10;
	wire cs_b3_dummy = sb_bo_hi1 & sl_c11;
`else
	/* ASIC SYNTH_ASIC: 8+12+6+6 carry-select s_sb + CSA carry tree for s_sl (cuts -> <= 12 cmos3, fo <= 12). */
	localparam integer SB_H1A = (ADDR_W > 26) ? 6 : (ADDR_W - 20);
	localparam integer SB_H1B = (ADDR_W > 26) ? (ADDR_W - 26) : 1;
	wire sb_bo_lo, sb_bo_mid0, sb_bo_mid1, sb_bo_ha0, sb_bo_ha1, sb_bo_hb0, sb_bo_hb1;
	wire [11:0] sb_mid0, sb_mid1;
	wire [SB_H1A-1:0] sb_ha0, sb_ha1;
	wire [SB_H1B-1:0] sb_hb0, sb_hb1;
	am_sub #(.W(8))      s_sb_lo   (.a(slo[7:0]),             .b({{(8-US){1'b0}}, dlo}), .bi(1'b0), .d(src_base[7:0]), .bo(sb_bo_lo));
	am_sub #(.W(12))     s_sb_m0   (.a(slo[19:8]),            .b(12'd0),                 .bi(1'b0), .d(sb_mid0),       .bo(sb_bo_mid0));
	am_sub #(.W(12))     s_sb_m1   (.a(slo[19:8]),            .b(12'd0),                 .bi(1'b1), .d(sb_mid1),       .bo(sb_bo_mid1));
	am_sub #(.W(SB_H1A)) s_sb_ha0  (.a(slo[20 +: SB_H1A]),    .b({SB_H1A{1'b0}}),        .bi(1'b0), .d(sb_ha0),        .bo(sb_bo_ha0));
	am_sub #(.W(SB_H1A)) s_sb_ha1  (.a(slo[20 +: SB_H1A]),    .b({SB_H1A{1'b0}}),        .bi(1'b1), .d(sb_ha1),        .bo(sb_bo_ha1));
	wire sb_bo_1 = sb_bo_mid0 | (sb_bo_mid1 & sb_bo_lo);
	assign src_base[19:8]          = sb_bo_lo ? sb_mid1 : sb_mid0;
	assign src_base[20 +: SB_H1A]  = sb_bo_1  ? sb_ha1  : sb_ha0;
	generate
		if (ADDR_W > 26) begin : g_sb_hi_b
			am_sub #(.W(SB_H1B)) s_sb_hb0 (.a(slo[ADDR_W-1:26]), .b({SB_H1B{1'b0}}), .bi(1'b0), .d(sb_hb0), .bo(sb_bo_hb0));
			am_sub #(.W(SB_H1B)) s_sb_hb1 (.a(slo[ADDR_W-1:26]), .b({SB_H1B{1'b0}}), .bi(1'b1), .d(sb_hb1), .bo(sb_bo_hb1));
			wire sb_bo_2 = sb_bo_ha0 | (sb_bo_ha1 & sb_bo_1);
			assign src_base[ADDR_W-1:26] = sb_bo_2 ? sb_hb1 : sb_hb0;
			assign seg_co_unused[3] = sb_bo_2 ? sb_bo_hb1 : sb_bo_hb0;
		end else begin : g_sb_no_b
			assign sb_hb0 = 1'b0;
			assign sb_hb1 = 1'b0;
			assign sb_bo_hb0 = 1'b0;
			assign sb_bo_hb1 = 1'b0;
			assign seg_co_unused[3] = (sb_bo_1 ? sb_bo_ha1 : sb_bo_ha0) & &{sb_hb0, sb_hb1, sb_bo_hb0, sb_bo_hb1};
		end
	endgenerate

	generate
		if (USE_SNU_M1_ONLY) begin : g_sl_in
			am_add #(.W(ADDR_W)) a_sl (
				.a(slo),
				.b({{(ADDR_W-US-1){1'b0}}, in_snu_m1}),
				.ci(1'b0),
				.s(src_last),
				.co(seg_co_unused[4])
			);
		end else begin : g_sl_csa
			/* Direct CSA (slo + snu + 0xFF) for sl_lo & c_gt2k without snu_m1_w/eq_m_bit (<= 11 cmos3). */
			wire snu_zero  = (snu == {(US+1){1'b0}});
			wire [7:0] snu_8    = {{(7-US){1'b0}}, snu};
			wire [7:0] in_snu_8 = {{(7-US){1'b0}}, in_snu_m1};

			wire [US:0] cgt_s = ~(slo[US:0] ^ snu);
			wire [US+1:1] cgt_c;
			genvar g_cgt;
			for (g_cgt = 0; g_cgt <= US; g_cgt = g_cgt + 1) begin : g_cgt_fcr
				assign cgt_c[g_cgt+1] = slo[g_cgt] | snu[g_cgt];
			end
			wire [US:1] cg0_n = ~(cgt_s[US:1] & cgt_c[US:1]);
			wire [US:1] cp0_n = ~(cgt_s[US:1] | cgt_c[US:1]);
			wire [US:1] cg1_p, cp1_p, cg2_n, cp2_n, cg3_p;
			for (g_cgt = 1; g_cgt <= US; g_cgt = g_cgt + 1) begin : g_cgt_ks
				if (g_cgt >= 2) begin : g_c1
					assign cg1_p[g_cgt] = ~(cg0_n[g_cgt] & (cp0_n[g_cgt] | cg0_n[g_cgt-1]));
					assign cp1_p[g_cgt] = ~(cp0_n[g_cgt] | cp0_n[g_cgt-1]);
				end else begin : g_c1_0
					assign cg1_p[g_cgt] = ~cg0_n[1];
					assign cp1_p[g_cgt] = 1'b0;
				end
				if (g_cgt >= 3) begin : g_c2
					assign cg2_n[g_cgt] = ~(cg1_p[g_cgt] | (cp1_p[g_cgt] & cg1_p[g_cgt-2]));
					assign cp2_n[g_cgt] = ~(cp1_p[g_cgt] & cp1_p[g_cgt-2]);
				end else begin : g_c2_0
					assign cg2_n[g_cgt] = ~cg1_p[g_cgt];
					assign cp2_n[g_cgt] = 1'b1;
				end
				if (g_cgt >= 5) begin : g_c3
					assign cg3_p[g_cgt] = ~(cg2_n[g_cgt] & (cp2_n[g_cgt] | cg2_n[g_cgt-4]));
				end else begin : g_c3_0
					assign cg3_p[g_cgt] = ~cg2_n[g_cgt];
				end
			end
			wire c_gt2k = cgt_c[US+1] & cg3_p[US];
			wire c8_csa = (&slo[7:US+1]) & c_gt2k;
			wire unused_cgt = &{1'b0, cgt_s[0], cp1_p, cp2_n};

			wire [7:0] gi0_n = ~(slo[7:0] & in_snu_8);
			wire [7:0] pi0_n = ~(slo[7:0] | in_snu_8);
			wire [3:0] gi1_p = {~(gi0_n[7] & (pi0_n[7] | gi0_n[6])), ~(gi0_n[5] & (pi0_n[5] | gi0_n[4])),
			                    ~(gi0_n[3] & (pi0_n[3] | gi0_n[2])), ~(gi0_n[1] & (pi0_n[1] | gi0_n[0]))};
			wire [3:0] pi1_p = {~(pi0_n[7] | pi0_n[6]), ~(pi0_n[5] | pi0_n[4]), ~(pi0_n[3] | pi0_n[2]), ~(pi0_n[1] | pi0_n[0])};
			wire [1:0] gi2_n = {~(gi1_p[3] | (pi1_p[3] & gi1_p[2])), ~(gi1_p[1] | (pi1_p[1] & gi1_p[0]))};
			wire       pi2_hi_n = ~(pi1_p[3] & pi1_p[2]);
			wire       c8_ism = ~(gi2_n[1] & (pi2_hi_n | gi2_n[0]));

			wire [7:0] csa_s = ~(slo[7:0] ^ snu_8);
			wire [7:0] csa_c = {slo[6:0] | snu_8[6:0], 1'b0};
			wire [3:0] sl_csa_l, sl_csa_h0, sl_csa_h1;
			wire       c4_csa, c8_csa_0, c8_csa_1;
			am_add #(.W(4)) a_sl_cl  (.a(csa_s[3:0]), .b(csa_c[3:0]), .ci(1'b0), .s(sl_csa_l),  .co(c4_csa));
			am_add #(.W(4)) a_sl_ch0 (.a(csa_s[7:4]), .b(csa_c[7:4]), .ci(1'b0), .s(sl_csa_h0), .co(c8_csa_0));
			am_add #(.W(4)) a_sl_ch1 (.a(csa_s[7:4]), .b(csa_c[7:4]), .ci(1'b1), .s(sl_csa_h1), .co(c8_csa_1));
			wire [7:0] sl_lo_csa = {c4_csa ? sl_csa_h1 : sl_csa_h0, sl_csa_l};

			wire [3:0] sl_ism_l, sl_ism_h0, sl_ism_h1;
			wire       c4_ism, c8_ism_0, c8_ism_1;
			am_add #(.W(4)) a_sl_il  (.a(slo[3:0]), .b(in_snu_8[3:0]), .ci(1'b0), .s(sl_ism_l),  .co(c4_ism));
			am_add #(.W(4)) a_sl_ih0 (.a(slo[7:4]), .b(in_snu_8[7:4]), .ci(1'b0), .s(sl_ism_h0), .co(c8_ism_0));
			am_add #(.W(4)) a_sl_ih1 (.a(slo[7:4]), .b(in_snu_8[7:4]), .ci(1'b1), .s(sl_ism_h1), .co(c8_ism_1));
			wire [7:0] sl_lo_ism = {c4_ism ? sl_ism_h1 : sl_ism_h0, sl_ism_l};

			localparam integer HI_W  = ADDR_W - 8;
			localparam integer HI_LO = HI_W / 2;
			localparam integer HI_HI = HI_W - HI_LO;
			wire [HI_LO-1:0] slo_p1_lo, slo_m1_lo;
			wire hi_p_c0, hi_p_c10, hi_p_c11, hi_m_b0, hi_m_b10, hi_m_b11;
			wire [HI_HI-1:0] hp_s0, hp_s1, hm_d0, hm_d1;
			am_add #(.W(HI_LO)) a_hp0  (.a(slo[8 +: HI_LO]),       .b({HI_LO{1'b0}}), .ci(1'b1), .s(slo_p1_lo), .co(hi_p_c0));
			am_add #(.W(HI_HI)) a_hp10 (.a(slo[ADDR_W-1:8+HI_LO]), .b({HI_HI{1'b0}}), .ci(1'b0), .s(hp_s0),     .co(hi_p_c10));
			am_add #(.W(HI_HI)) a_hp11 (.a(slo[ADDR_W-1:8+HI_LO]), .b({HI_HI{1'b0}}), .ci(1'b1), .s(hp_s1),     .co(hi_p_c11));

			am_sub #(.W(HI_LO)) s_hm0  (.a(slo[8 +: HI_LO]),       .b({HI_LO{1'b0}}), .bi(1'b1), .d(slo_m1_lo), .bo(hi_m_b0));
			am_sub #(.W(HI_HI)) s_hm10 (.a(slo[ADDR_W-1:8+HI_LO]), .b({HI_HI{1'b0}}), .bi(1'b0), .d(hm_d0),     .bo(hi_m_b10));
			am_sub #(.W(HI_HI)) s_hm11 (.a(slo[ADDR_W-1:8+HI_LO]), .b({HI_HI{1'b0}}), .bi(1'b1), .d(hm_d1),     .bo(hi_m_b11));

			wire sel_p1 = use_snu_m1 ? c8_ism : (!snu_zero && c8_csa);
			wire sel_m1 = !use_snu_m1 && snu_zero && (slo[7:0] == 8'd0);
			wire [HI_HI-1:0] top_p = hi_p_c0 ? hp_s1 : slo[ADDR_W-1:8+HI_LO];
			wire [HI_HI-1:0] top_m = hi_m_b0 ? hm_d1 : slo[ADDR_W-1:8+HI_LO];
			assign src_last[7:0] = use_snu_m1 ? sl_lo_ism : sl_lo_csa;
			assign src_last[8 +: HI_LO] = sel_p1 ? slo_p1_lo : (sel_m1 ? slo_m1_lo : slo[8 +: HI_LO]);
			assign src_last[ADDR_W-1:8+HI_LO] = sel_p1 ? top_p : (sel_m1 ? top_m : slo[ADDR_W-1:8+HI_LO]);
			assign seg_co_unused[4] = &{hi_p_c10, hi_p_c11, hi_m_b10, hi_m_b11, c8_csa_0, c8_csa_1, c8_ism_0, c8_ism_1,
			                           hp_s0, hm_d0, pi1_p[0], snu_m1_8, unused_cgt};
		end
	endgenerate
	assign src_next = src_last;
	wire cs_b3_dummy = 1'b0;
`endif
	assign seg_co_unused[5] = snu_m1_bo;
	assign last_line = src_last[ADDR_W-1:US];

	/* The end of the write's bytes */
`ifdef SYNTH_KINTEX7
	localparam NUM_BE_GRP = LINE_BYTES / 8;
	integer u;
	wire pe_c0, pe_c10, pe_c11, pe_c20, pe_c21;
	wire [1:0] pe_m0, pe_m1;
	wire [US-4:0] pe_hi0, pe_hi1;
	am_add #(.W(2))    a_pe_0   (.a(p0[1:0]),             .b(snu[1:0]),    .ci(1'b0), .s(p_end[1:0]), .co(pe_c0));
	am_add #(.W(2))    a_pe_10  (.a(p0[3:2]),             .b(snu[3:2]),    .ci(1'b0), .s(pe_m0),      .co(pe_c10));
	am_add #(.W(2))    a_pe_11  (.a(p0[3:2]),             .b(snu[3:2]),    .ci(1'b1), .s(pe_m1),      .co(pe_c11));
	am_add #(.W(US-3)) a_pe_hi0 (.a({1'b0, p0[US-1:4]}),  .b(snu[US:4]),   .ci(1'b0), .s(pe_hi0),     .co(pe_c20));
	am_add #(.W(US-3)) a_pe_hi1 (.a({1'b0, p0[US-1:4]}),  .b(snu[US:4]),   .ci(1'b1), .s(pe_hi1),     .co(pe_c21));
	wire pe_c1 = pe_c10 | (pe_c11 & pe_c0);
	assign p_end[3:2]  = pe_c0 ? pe_m1  : pe_m0;
	assign p_end[US:4] = pe_c1 ? pe_hi1 : pe_hi0;
	assign seg_co_unused[6] = pe_c1 ? pe_c21 : pe_c20;
	assign cs_co_unused = {cs_b3_dummy, pe_c21, pe_c20, 1'b0};

	(* keep = "true" *) wire [US-1:0] p0_0, p0_1, p0_2, p0_3;
	genvar g_p0;
	generate
		for (g_p0 = 0; g_p0 < US; g_p0 = g_p0 + 1) begin : g_p0_bufs
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_p0_0 (.I0(p0[g_p0]), .O(p0_0[g_p0]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_p0_1 (.I0(p0[g_p0]), .O(p0_1[g_p0]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_p0_2 (.I0(p0[g_p0]), .O(p0_2[g_p0]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_p0_3 (.I0(p0[g_p0]), .O(p0_3[g_p0]));
		end
	endgenerate
	wire [NUM_BE_GRP-1:0] pend_hi_gt, pend_hi_eq;
	wire [7:0] pend_lo_gt_0, pend_lo_gt_1, pend_lo_gt_2, pend_lo_gt_3;
	wire [2:0] pend_lo_0, pend_lo_1, pend_lo_2, pend_lo_3;
	genvar gp3;
	generate
		for (gp3 = 0; gp3 < 3; gp3 = gp3 + 1) begin : g_pend_lo_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pl0 (.I0(p_end[gp3]), .O(pend_lo_0[gp3]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pl1 (.I0(p_end[gp3]), .O(pend_lo_1[gp3]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pl2 (.I0(p_end[gp3]), .O(pend_lo_2[gp3]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pl3 (.I0(p_end[gp3]), .O(pend_lo_3[gp3]));
		end
	endgenerate
	genvar gb;
	generate
		for (gb = 0; gb < NUM_BE_GRP; gb = gb + 1) begin : g_pend_hi
			assign pend_hi_gt[gb] = (p_end[US:3] > gb[US-3:0]);
			assign pend_hi_eq[gb] = (p_end[US:3] == gb[US-3:0]);
		end
		for (gb = 0; gb < 7; gb = gb + 1) begin : g_pend_lo
			assign pend_lo_gt_0[gb] = (pend_lo_0 > gb[2:0]);
			assign pend_lo_gt_1[gb] = (pend_lo_1 > gb[2:0]);
			assign pend_lo_gt_2[gb] = (pend_lo_2 > gb[2:0]);
			assign pend_lo_gt_3[gb] = (pend_lo_3 > gb[2:0]);
		end
		assign pend_lo_gt_0[7] = 1'b0;
		assign pend_lo_gt_1[7] = 1'b0;
		assign pend_lo_gt_2[7] = 1'b0;
		assign pend_lo_gt_3[7] = 1'b0;
	endgenerate

	always @(*) begin
		for (u = 0; u < LINE_BYTES; u = u + 1) begin
			if (u < 16)
				be[u] = (u[US:0] >= {1'b0, p0_0} && !keep[u % 4]) &&
				        (pend_hi_gt[u >> 3] || (pend_hi_eq[u >> 3] && pend_lo_gt_0[u & 7]));
			else if (u < 32)
				be[u] = (u[US:0] >= {1'b0, p0_1} && !keep[u % 4]) &&
				        (pend_hi_gt[u >> 3] || (pend_hi_eq[u >> 3] && pend_lo_gt_1[u & 7]));
			else if (u < 48)
				be[u] = (u[US:0] >= {1'b0, p0_2} && !keep[u % 4]) &&
				        (pend_hi_gt[u >> 3] || (pend_hi_eq[u >> 3] && pend_lo_gt_2[u & 7]));
			else
				be[u] = (u[US:0] >= {1'b0, p0_3} && !keep[u % 4]) &&
				        (pend_hi_gt[u >> 3] || (pend_hi_eq[u >> 3] && pend_lo_gt_3[u & 7]));
		end
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	localparam NUM_BE_GRP = LINE_BYTES / 8;
	integer u;
	wire pe_c0, pe_c10, pe_c11, pe_c20, pe_c21;
	wire [1:0] pe_m0, pe_m1;
	wire [US-4:0] pe_hi0, pe_hi1;
	am_add #(.W(2))    a_pe_0   (.a(p0[1:0]),             .b(snu[1:0]),    .ci(1'b0), .s(p_end[1:0]), .co(pe_c0));
	am_add #(.W(2))    a_pe_10  (.a(p0[3:2]),             .b(snu[3:2]),    .ci(1'b0), .s(pe_m0),      .co(pe_c10));
	am_add #(.W(2))    a_pe_11  (.a(p0[3:2]),             .b(snu[3:2]),    .ci(1'b1), .s(pe_m1),      .co(pe_c11));
	am_add #(.W(US-3)) a_pe_hi0 (.a({1'b0, p0[US-1:4]}),  .b(snu[US:4]),   .ci(1'b0), .s(pe_hi0),     .co(pe_c20));
	am_add #(.W(US-3)) a_pe_hi1 (.a({1'b0, p0[US-1:4]}),  .b(snu[US:4]),   .ci(1'b1), .s(pe_hi1),     .co(pe_c21));
	wire pe_c1 = pe_c10 | (pe_c11 & pe_c0);
	assign p_end[3:2]  = pe_c0 ? pe_m1  : pe_m0;
	assign p_end[US:4] = pe_c1 ? pe_hi1 : pe_hi0;
	assign seg_co_unused[6] = pe_c1 ? pe_c21 : pe_c20;
	assign cs_co_unused = {cs_b3_dummy, pe_c21, pe_c20, 1'b0};

	(* keep = "true" *) wire [US-1:0] p0_0, p0_1, p0_2, p0_3;
	genvar g_p0;
	generate
		for (g_p0 = 0; g_p0 < US; g_p0 = g_p0 + 1) begin : g_p0_bufs
			assign p0_0[g_p0] = p0[g_p0];
			assign p0_1[g_p0] = p0[g_p0];
			assign p0_2[g_p0] = p0[g_p0];
			assign p0_3[g_p0] = p0[g_p0];
		end
	endgenerate
	wire [NUM_BE_GRP-1:0] pend_hi_gt, pend_hi_eq;
	wire [7:0] pend_lo_gt_0, pend_lo_gt_1, pend_lo_gt_2, pend_lo_gt_3;
	wire [2:0] pend_lo_0, pend_lo_1, pend_lo_2, pend_lo_3;
	genvar gp3;
	generate
		for (gp3 = 0; gp3 < 3; gp3 = gp3 + 1) begin : g_pend_lo_buf
			assign pend_lo_0[gp3] = p_end[gp3];
			assign pend_lo_1[gp3] = p_end[gp3];
			assign pend_lo_2[gp3] = p_end[gp3];
			assign pend_lo_3[gp3] = p_end[gp3];
		end
	endgenerate
	genvar gb;
	generate
		for (gb = 0; gb < NUM_BE_GRP; gb = gb + 1) begin : g_pend_hi
			assign pend_hi_gt[gb] = (p_end[US:3] > gb[US-3:0]);
			assign pend_hi_eq[gb] = (p_end[US:3] == gb[US-3:0]);
		end
		for (gb = 0; gb < 7; gb = gb + 1) begin : g_pend_lo
			assign pend_lo_gt_0[gb] = (pend_lo_0 > gb[2:0]);
			assign pend_lo_gt_1[gb] = (pend_lo_1 > gb[2:0]);
			assign pend_lo_gt_2[gb] = (pend_lo_2 > gb[2:0]);
			assign pend_lo_gt_3[gb] = (pend_lo_3 > gb[2:0]);
		end
		assign pend_lo_gt_0[7] = 1'b0;
		assign pend_lo_gt_1[7] = 1'b0;
		assign pend_lo_gt_2[7] = 1'b0;
		assign pend_lo_gt_3[7] = 1'b0;
	endgenerate

	always @(*) begin
		for (u = 0; u < LINE_BYTES; u = u + 1) begin
			if (u < 16)
				be[u] = (u[US:0] >= {1'b0, p0_0} && !keep[u % 4]) &&
				        (pend_hi_gt[u >> 3] || (pend_hi_eq[u >> 3] && pend_lo_gt_0[u & 7]));
			else if (u < 32)
				be[u] = (u[US:0] >= {1'b0, p0_1} && !keep[u % 4]) &&
				        (pend_hi_gt[u >> 3] || (pend_hi_eq[u >> 3] && pend_lo_gt_1[u & 7]));
			else if (u < 48)
				be[u] = (u[US:0] >= {1'b0, p0_2} && !keep[u % 4]) &&
				        (pend_hi_gt[u >> 3] || (pend_hi_eq[u >> 3] && pend_lo_gt_2[u & 7]));
			else
				be[u] = (u[US:0] >= {1'b0, p0_3} && !keep[u % 4]) &&
				        (pend_hi_gt[u >> 3] || (pend_hi_eq[u >> 3] && pend_lo_gt_3[u & 7]));
		end
	end
`else
	/* Carry-only constant-K prefix compare for pend_hi0/1_gt (<= 11 cmos3 end-to-end). */
	localparam NUM_BE_GRP2 = LINE_BYTES / 4;
	localparam W_PE_HI     = US - 2;
	wire pe_c0;
	am_add #(.W(2)) a_pe_0 (.a(p0[1:0]), .b(snu[1:0]), .ci(1'b0), .s(p_end[1:0]), .co(pe_c0));
	assign p_end[US:2] = {(US-1){1'b0}};
	assign seg_co_unused[6] = 1'b0;
	assign cs_co_unused = {cs_b3_dummy, 3'b000};

	wire [W_PE_HI-1:0] pe_ab_and = p0[US-1:2] & snu[US-1:2];
	wire [W_PE_HI-1:0] pe_ab_or  = p0[US-1:2] | snu[US-1:2];
	wire [NUM_BE_GRP2-1:0] pend_hi0_gt, pend_hi1_gt, pend_hi0_ge, pend_hi1_ge;
	wire [3:0] pend_lo_gt;
	genvar gb;
	generate
		for (gb = 0; gb < NUM_BE_GRP2; gb = gb + 1) begin : g_pend_hi
			localparam [W_PE_HI-1:0] K_HI = ~gb[W_PE_HI-1:0];
			wire [W_PE_HI-1:0] g_k = (K_HI & pe_ab_or) | ((~K_HI) & pe_ab_and);
			wire [W_PE_HI-1:0] p_k = K_HI | pe_ab_or;
			if (W_PE_HI == 4) begin : g_w4
				wire g32 = g_k[3] | (p_k[3] & g_k[2]);
				wire p32 = p_k[3] & p_k[2];
				wire g10 = g_k[1] | (p_k[1] & g_k[0]);
				wire p10 = p_k[1] & p_k[0];
				wire g30 = g32 | (p32 & g10);
				wire p30 = p32 & p10;
				assign pend_hi0_gt[gb] = snu[US] | g30;
				assign pend_hi1_gt[gb] = snu[US] | g30 | p30;
			end else begin : g_w3
				wire g21 = g_k[2] | (p_k[2] & g_k[1]);
				wire p21 = p_k[2] & p_k[1];
				wire g20 = g21 | (p21 & g_k[0]);
				wire p20 = p21 & p_k[0];
				assign pend_hi0_gt[gb] = snu[US] | g20;
				assign pend_hi1_gt[gb] = snu[US] | g20 | p20;
			end
			if (gb == 0) begin : g_ge0
				assign pend_hi0_ge[0] = 1'b1;
				assign pend_hi1_ge[0] = 1'b1;
			end else begin : g_gen
				assign pend_hi0_ge[gb] = pend_hi0_gt[gb - 1];
				assign pend_hi1_ge[gb] = pend_hi1_gt[gb - 1];
			end
		end
		for (gb = 0; gb < 3; gb = gb + 1) begin : g_pend_lo
			assign pend_lo_gt[gb] = (p_end[1:0] > gb[1:0]);
		end
		assign pend_lo_gt[3] = 1'b0;
	endgenerate

	wire [NUM_BE_GRP2-1:0] p0_lt_grp, p0_eq_grp;
	wire [3:0] p0_le_bit;
	genvar ggp;
	generate
		for (ggp = 0; ggp < NUM_BE_GRP2; ggp = ggp + 1) begin : g_p0_grp
			assign p0_lt_grp[ggp] = (ggp == 0) ? 1'b0 : (ggp[W_PE_HI-1:0] > p0[US-1:2]);
			assign p0_eq_grp[ggp] = (ggp[W_PE_HI-1:0] == p0[US-1:2]);
		end
		for (ggp = 0; ggp < 4; ggp = ggp + 1) begin : g_p0_bit
			assign p0_le_bit[ggp] = (ggp == 0) ? (p0[1:0] == 2'd0) : (ggp == 3) ? 1'b1 : (ggp[1:0] >= p0[1:0]);
		end
	endgenerate

	wire [NUM_BE_GRP2-1:0] pend_hi_gt, pend_hi_ge;
	genvar gb2;
	generate
		for (gb2 = 0; gb2 < NUM_BE_GRP2; gb2 = gb2 + 1) begin : g_pend_hi_sel
			assign pend_hi_gt[gb2] = pe_c0 ? pend_hi1_gt[gb2] : pend_hi0_gt[gb2];
			if (gb2 == 0) begin : g_phg_0
				assign pend_hi_ge[gb2] = 1'b1;
			end else begin : g_phg_n
				assign pend_hi_ge[gb2] = pend_hi_gt[gb2 - 1];
			end
		end
	endgenerate

	wire [LINE_BYTES-1:0] be_ge_p0, be_w;
	genvar gu;
	generate
		for (gu = 0; gu < LINE_BYTES; gu = gu + 1) begin : g_be_pre
			localparam integer GRP = gu >> 2;
			localparam integer BIT = gu & 3;
			wire ge_p0_w = (gu == 0) ? (p0 == {US{1'b0}}) :
			               (gu == LINE_BYTES - 1) ? 1'b1 :
			               (p0_lt_grp[GRP] || (p0_eq_grp[GRP] && p0_le_bit[BIT]));
			assign be_ge_p0[gu] = ge_p0_w && !keep[gu % 4];
			if (BIT == 3) begin : g_b3
				assign be_w[gu] = be_ge_p0[gu] && pend_hi_gt[GRP];
			end else begin : g_b02
				assign be_w[gu] = be_ge_p0[gu] && (pend_hi_gt[GRP] || (pend_hi_ge[GRP] && pend_lo_gt[BIT]));
			end
		end
	endgenerate

	always @(*) begin
		be = be_w;
	end
	wire [US-2:0] p_end_hi_unused = p_end[US:2];
	wire unused_pend_ge = &{1'b0, pend_hi0_ge, pend_hi1_ge, room_line, p_end_hi_unused, da_px, eff_room};
`endif

	wire unused_ok = &{1'b0, src_last[US-1:0], src_next, keep, seg_co_unused, cs_co_unused};
endmodule

`default_nettype wire
