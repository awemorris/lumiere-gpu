/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_edge: the integer part of the RX setup: snaps the window
 * coordinates to 15.8 fixed point, builds the triangle that the scan
 * converter walks (a triangle, or one of the two sub-triangles of a line's
 * parallelogram or of a point's square), its edges with the top-left rule,
 * its bounding box (the pixels of the whole primitive) ∩ scissor ∩ render
 * target (∩ the viewport's rectangle), its facing and culling, and writes
 * the integer deltas of the triangle that defines the planes back to
 * atg_rx_setup's fp registers as fp32.
 *
 * start runs it; it reads fp registers 31, 32, 34, 35, 37, 38 (the window
 * x, y of vertices 0-2) and 76-79 (the viewport's rectangle x0, x1, y0,
 * y1) through r_ra / r_rd (data the next cycle), and writes DX1, DY1, DX2,
 * DY2, DF, OX, OY to registers 40-46 through r_we / r_wa / r_wd, then
 * pulses done; edges, bbox, front and empty hold until the next start.
 * Line (vertices 0 = a, 1 = b): x-major when |dx| >= |dy|; corners a and b
 * -+ (0, 128) (x-major) or -+ (128, 0) subpixels; sub-triangle 0 (a-, b-,
 * b+), 1 (a-, b+, a+); planes of (a, b, a + one pixel along the minor
 * axis).  Point (vertex 0 = p): corners p -+ (128, 128); sub-triangle 0
 * (p--, p+-, p++), 1 (p--, p++, p-+); planes of (p, p + (1, 0), p + (0,
 * 1)).  Lines and points are front and never culled.  An empty result
 * (zero area, culled, empty bbox) zeroes the edges and the bbox and writes
 * no register.  See spec/gpu/rx/atg_rx_edge.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx_edge (
	input wire clk,
	input wire rst_n,
	input wire start,
	input wire [3:0] mode,	/* [1:0] kind, [2] sub-triangle, [3] raw */
	input wire [31:0] smin,
	input wire [31:0] smax,
	input wire [31:0] rts,
	input wire [2:0] cull,
	input wire vprect,
	input wire [15:0] line_width,
	input wire [15:0] point_size,
	output reg [6:0] r_ra,
	input wire [31:0] r_rd,
	output reg r_we,
	output reg [6:0] r_wa,
	output reg [31:0] r_wd,
	output reg done,
	output wire [287:0] edges,
	output wire [63:0] bbox,
	output reg front,
	output reg empty
);
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]  rst_n_l1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [23:0] rst_n_l2;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rst_n_l1 <= 4'd0;
		else
			rst_n_l1 <= 4'hF;
	end
	genvar gr_e;
	generate
		for (gr_e = 0; gr_e < 4; gr_e = gr_e + 1) begin : g_edge_rst_l2
			always @(posedge clk or negedge rst_n_l1[gr_e]) begin
				if (!rst_n_l1[gr_e])
					rst_n_l2[6*gr_e +: 6] <= 6'd0;
				else
					rst_n_l2[6*gr_e +: 6] <= 6'h3F;
			end
		end
	endgenerate
	wire unused_rst_l2 = &{1'b0, rst_n_l2[23:22]};
	(* max_fanout = 16 *) reg run;
	(* extract_reset = "no", extract_enable = "no", max_fanout = 16 *) reg [36:0] phase_oh;
	(* keep = "true", dont_touch = "true" *)
	reg [36:0] phase_oh_b, phase_oh_c, phase_oh_d, phase_oh_e;
	(* extract_enable = "no", max_fanout = 16 *) reg [3:0] md;
	(* keep = "true", dont_touch = "true", extract_enable = "no" *)
	reg [63:0] r_is_tri_c;
	(* keep = "true", dont_touch = "true", extract_enable = "no" *)
	reg [47:0] r_is_line_c;
	(* equivalent_register_removal = "no", extract_enable = "no", max_fanout = 16 *) reg [15:0] r_is_pt_c;
	wire [1:0] kind = md[1:0];
	wire is_tri = r_is_tri_c[0];
	integer k, k_b;	/* one per always block */
	genvar gi, gs;

	wire [55:0] carry_unused;	/* the adders' carries */
	wire [251:0] cmp_d_unused;

	/* Pipelined f2fix stage 1: registered r_rd -> coarse+fine shift -> round prep -> add */
	localparam [23:0] SAT_POS = 24'h3FFFFF;
	localparam [23:0] SAT_NEG = 24'hC00001;

	(* dont_touch = "true", extract_enable = "no", extract_reset = "no" *)
	reg [31:0] r_rd_snap;
	(* keep = "true", dont_touch = "true", extract_enable = "no", extract_reset = "no" *) reg [7:0] r_rd_snap_e1, r_rd_snap_e2, r_rd_snap_e3;
	wire [7:0] snap_exp = r_rd_snap[30:23];
	wire [22:0] snap_mant = r_rd_snap[22:0];
	wire [7:0] snap_exp_ovf = snap_exp;
	assign carry_unused[49] = 1'b0;

	/* Exponent subtraction (3 cmos3 for sub14_lo, 4 cmos3 for one-hot sh_hi_oh[7:0]) */
	wire [1:0] sub14_lo = {!(snap_exp[1] ^ snap_exp[0]), snap_exp[0]};
	wire [3:0] sub14_lo_oh = {
		sub14_lo[1]  &  sub14_lo[0],
		sub14_lo[1]  & ~sub14_lo[0],
		~sub14_lo[1] &  sub14_lo[0],
		~sub14_lo[1] & ~sub14_lo[0]
	};
	wire snap_amt5_hi = !snap_exp[7] && !(&snap_exp[3:0]);
	wire sn_g3 = (&snap_exp[3:0]) | (!snap_exp[3] & !snap_exp[2] & !(snap_exp[1] & snap_exp[0]));
	wire sn_g2 = (!snap_exp[3] & !snap_exp[2] & snap_exp[1] & snap_exp[0]) | (!snap_exp[3] & snap_exp[2] & !(snap_exp[1] & snap_exp[0]));
	wire sn_g1 = (!snap_exp[3] & snap_exp[2] & snap_exp[1] & snap_exp[0]) | (snap_exp[3] & !snap_exp[2] & !(snap_exp[1] & snap_exp[0]));
	wire sn_g0 = (snap_exp[3] & !snap_exp[2] & snap_exp[1] & snap_exp[0]) | (snap_exp[3] & snap_exp[2] & !(snap_exp[1] & snap_exp[0]));
	(* keep = "true" *) wire [7:0] sh_hi_oh = {
		 snap_amt5_hi && sn_g3,
		 snap_amt5_hi && sn_g2,
		 snap_amt5_hi && sn_g1,
		 snap_amt5_hi && sn_g0,
		!snap_amt5_hi && sn_g3,
		!snap_amt5_hi && sn_g2,
		!snap_amt5_hi && sn_g1,
		!snap_amt5_hi && sn_g0
	};
	wire [47:0] snap_in = {1'b1, snap_mant, 24'd0};
	/* ASIC 15 FO4: 2-bit fine shift (0..3) in parallel with 3-bit 4-bit-step coarse shift (0..28) (<= 9 cmos3) */
	wire [50:0] snap_fine_pad = {3'b000, snap_in};
	wire [47:0] snap_fine;
	wire [75:0] snap_fine_zpad = {28'd0, snap_fine};
	wire [47:0] snap_shifted;
	genvar gs_sn, gb_sn;
	generate
	for (gs_sn = 0; gs_sn < 4; gs_sn = gs_sn + 1) begin : g_snap_sl
		wire [7:0] snap_exp_s = (gs_sn == 0) ? snap_exp :
			(gs_sn == 1) ? r_rd_snap_e1 :
			(gs_sn == 2) ? r_rd_snap_e2 : r_rd_snap_e3;
		wire [1:0] s14_lo_s = {!(snap_exp_s[1] ^ snap_exp_s[0]), snap_exp_s[0]};
		wire [3:0] sub14_lo_s = (gs_sn == 0) ? sub14_lo_oh : {
			 s14_lo_s[1] &  s14_lo_s[0],
			 s14_lo_s[1] & ~s14_lo_s[0],
			~s14_lo_s[1] &  s14_lo_s[0],
			~s14_lo_s[1] & ~s14_lo_s[0]
		};
		wire sam5_hi_s = !snap_exp_s[7] && !(&snap_exp_s[3:0]);
		wire sng3 = (&snap_exp_s[3:0]) | (!snap_exp_s[3] & !snap_exp_s[2] & !(snap_exp_s[1] & snap_exp_s[0]));
		wire sng2 = (!snap_exp_s[3] & !snap_exp_s[2] & snap_exp_s[1] & snap_exp_s[0]) | (!snap_exp_s[3] & snap_exp_s[2] & !(snap_exp_s[1] & snap_exp_s[0]));
		wire sng1 = (!snap_exp_s[3] & snap_exp_s[2] & snap_exp_s[1] & snap_exp_s[0]) | (snap_exp_s[3] & !snap_exp_s[2] & !(snap_exp_s[1] & snap_exp_s[0]));
		wire sng0 = (snap_exp_s[3] & !snap_exp_s[2] & snap_exp_s[1] & snap_exp_s[0]) | (snap_exp_s[3] & snap_exp_s[2] & !(snap_exp_s[1] & snap_exp_s[0]));
		(* keep = "true" *) wire [7:0] sh_hi_s = (gs_sn == 0) ? sh_hi_oh : {
			 sam5_hi_s && sng3, sam5_hi_s && sng2, sam5_hi_s && sng1, sam5_hi_s && sng0,
			!sam5_hi_s && sng3, !sam5_hi_s && sng2, !sam5_hi_s && sng1, !sam5_hi_s && sng0
		};
		for (gb_sn = 0; gb_sn < 12; gb_sn = gb_sn + 1) begin : g_snap_bit
			localparam integer GD = 12 * gs_sn + gb_sn;
			assign snap_fine[GD] =
				(sub14_lo_s[0] & snap_fine_pad[GD]) |
				(sub14_lo_s[1] & snap_fine_pad[GD + 1]) |
				(sub14_lo_s[2] & snap_fine_pad[GD + 2]) |
				(sub14_lo_s[3] & snap_fine_pad[GD + 3]);
			wire [3:0] sf_lo = {
				sh_hi_s[3] & snap_fine_zpad[GD + 12],
				sh_hi_s[2] & snap_fine_zpad[GD + 8],
				sh_hi_s[1] & snap_fine_zpad[GD + 4],
				sh_hi_s[0] & snap_fine_zpad[GD]
			};
			wire [3:0] sf_hi = {
				sh_hi_s[7] & snap_fine_zpad[GD + 28],
				sh_hi_s[6] & snap_fine_zpad[GD + 24],
				sh_hi_s[5] & snap_fine_zpad[GD + 20],
				sh_hi_s[4] & snap_fine_zpad[GD + 16]
			};
			assign snap_shifted[GD] = (|sf_lo) | (|sf_hi);
		end
	end
	endgenerate

	(* dont_touch = "true", extract_enable = "no", extract_reset = "no", max_fanout = 16 *)
	reg [47:0] r_snap_shifted;
	(* extract_enable = "no", max_fanout = 16 *) reg r_snap_sign1, r_snap_ovf1, r_snap_zero_out1;
	(* keep = "true", dont_touch = "true", extract_enable = "no", extract_reset = "no" *) reg r_snap_sign1_lo, r_snap_sign1_hi;
	(* extract_enable = "no", max_fanout = 16 *) reg [3:0] r_snap_tsn1, r_snap_tsn2;
	(* extract_enable = "no", max_fanout = 16 *) reg r_snap_v1, r_snap_v2;
	(* dont_touch = "true", extract_enable = "no", extract_reset = "no" *)
	reg [23:0] r_s2_base;
	(* extract_enable = "no", max_fanout = 16 *) reg r_s2_cin;
	(* keep = "true", dont_touch = "true", extract_enable = "no" *) reg [1:0] r_s2_sign, r_s2_ovf, r_s2_zero_out;
	(* extract_enable = "no", max_fanout = 16 *) reg [3:0] r_snap_tsn;
	(* extract_enable = "no", max_fanout = 16 *) reg r_snap_v;

	/* Pipelined f2fix stage 2a: sticky/sign pre-register */
	wire [23:0] s2_unrounded = r_snap_shifted[47:24];
	wire s2_guard = r_snap_shifted[23];
	wire s2_lsb = s2_unrounded[0];
	wire s2_sticky_lo = (r_snap_shifted[11:0] != 12'd0);
	wire s2_sticky_hi = (r_snap_shifted[22:12] != 11'd0);
	wire [23:0] s2_base = {r_snap_sign1_hi ? ~s2_unrounded[23:12] : s2_unrounded[23:12], r_snap_sign1_lo ? ~s2_unrounded[11:0] : s2_unrounded[11:0]};
	wire s2_cin = r_snap_sign1 ^ (s2_guard && (s2_lsb || s2_sticky_lo || s2_sticky_hi));

	/* Pipelined f2fix stage 2b: 24-bit round + saturate from registered s2_base/cin */
	wire [23:0] s2_signed_rnd;
	am_add #(.W(24)) u_s2_rnd (
		.a(r_s2_base),
		.b(24'd0),
		.ci(r_s2_cin),
		.s(s2_signed_rnd),
		.co(carry_unused[50])
	);
	assign carry_unused[51] = 1'b0;

	wire [23:0] snap_out;
	generate
	for (gs = 0; gs < 2; gs = gs + 1) begin : g_snap_out
		wire sgn_s, z_s, ov_s;
		assign sgn_s = r_s2_sign[gs];
		assign z_s   = r_s2_zero_out[gs];
		assign ov_s  = r_s2_ovf[gs];
		wire [11:0] sat_s = sgn_s ? SAT_NEG[12 * gs +: 12] : SAT_POS[12 * gs +: 12];
		(* keep = "true" *) wire [11:0] out_s = z_s ? 12'd0 : (ov_s ? sat_s : s2_signed_rnd[12 * gs +: 12]);
		assign snap_out[12 * gs +: 12] = out_s;
	end
	endgenerate

	/* The registers read, in order: 31 32 34 35 37 38, then 76-79 (one-hot phase_oh[8:0]) */
	wire [6:0] rrv =
		phase_oh[0] ? 7'd32 : phase_oh[1] ? 7'd34 : phase_oh[2] ? 7'd35 :
		phase_oh[3] ? 7'd37 : phase_oh[4] ? 7'd38 : phase_oh[5] ? 7'd76 :
		phase_oh[6] ? 7'd77 : phase_oh[7] ? 7'd78 : 7'd79;

	/* Packed snapped coordinates sv[0..9] with 12-bit sliced write enables */
	(* dont_touch = "true", extract_reset = "no" *)
	reg [239:0] sv_pk;
	wire signed [23:0] sv [0:9];
	generate
	for (gi = 0; gi < 10; gi = gi + 1) begin : g_sv_reg
		assign sv[gi] = sv_pk[24 * gi +: 24];
		always @(posedge clk) begin
			if (r_sv_we[2 * gi])     sv_pk[24 * gi +: 12]      <= snap_out[11:0];
			if (r_sv_we[2 * gi + 1]) sv_pk[24 * gi + 12 +: 12] <= snap_out[23:12];
		end
	end
	endgenerate

	wire signed [23:0] ax = sv[0], ay = sv[1], bx = sv[2], by = sv[3];
	wire signed [23:0] ddx, ddy;
	wire [23:0] neg_ddx, neg_ddy;
	wire [23:0] adx, ady;
	(* dont_touch = "true", extract_enable = "no", extract_reset = "no", max_fanout = 16 *)
	reg signed [23:0] r_ddx, r_ddy;
	(* dont_touch = "true", extract_enable = "no", extract_reset = "no", max_fanout = 16 *)
	reg [23:0] r_adx, r_ady;
	(* dont_touch = "true", extract_enable = "no", extract_reset = "no", max_fanout = 16 *)
	reg signed [23:0] r_hx, r_hy;
	(* dont_touch = "true", extract_enable = "no", extract_reset = "no", max_fanout = 16 *)
	reg signed [23:0] r_hx_g, r_hy_g, r_hx_g_neg, r_hy_g_neg, r_hy_g_c3, r_hx_g_c4, r_hy_g_c5, r_hx_g_c6;
	(* extract_enable = "no", max_fanout = 16 *) reg r_xmaj;
	wire [11:0] ddx_lo, ddx_hi0, ddx_hi1, ddy_lo, ddy_hi0, ddy_hi1;
	wire ddx_bo12, ddy_bo12, ddx_u0, ddx_u1, ddy_u0, ddy_u1;
	am_sub #(.W(12)) u_ddx_lo  (.a(bx[11:0]),  .b(ax[11:0]),  .bi(1'b0), .d(ddx_lo),  .bo(ddx_bo12));
	am_sub #(.W(12)) u_ddx_hi0 (.a(bx[23:12]), .b(ax[23:12]), .bi(1'b0), .d(ddx_hi0), .bo(ddx_u0));
	am_sub #(.W(12)) u_ddx_hi1 (.a(bx[23:12]), .b(ax[23:12]), .bi(1'b1), .d(ddx_hi1), .bo(ddx_u1));
	am_sub #(.W(12)) u_ddy_lo  (.a(by[11:0]),  .b(ay[11:0]),  .bi(1'b0), .d(ddy_lo),  .bo(ddy_bo12));
	am_sub #(.W(12)) u_ddy_hi0 (.a(by[23:12]), .b(ay[23:12]), .bi(1'b0), .d(ddy_hi0), .bo(ddy_u0));
	am_sub #(.W(12)) u_ddy_hi1 (.a(by[23:12]), .b(ay[23:12]), .bi(1'b1), .d(ddy_hi1), .bo(ddy_u1));
	assign ddx = {ddx_bo12 ? ddx_hi1 : ddx_hi0, ddx_lo};
	assign ddy = {ddy_bo12 ? ddy_hi1 : ddy_hi0, ddy_lo};
	assign carry_unused[4:3] = {ddx_u0 & ddx_u1, ddy_u0 & ddy_u1};
	/* Pure-gate 3->9->24 prefix-OR abs for -r_ddx / -r_ddy (<= 7 cmos3) */
	wire [7:0] ddx_o3 = {
		|r_ddx[23:21], |r_ddx[20:18], |r_ddx[17:15], |r_ddx[14:12],
		|r_ddx[11:9],  |r_ddx[8:6],   |r_ddx[5:3],   |r_ddx[2:0]
	};
	wire [7:0] ddy_o3 = {
		|r_ddy[23:21], |r_ddy[20:18], |r_ddy[17:15], |r_ddy[14:12],
		|r_ddy[11:9],  |r_ddy[8:6],   |r_ddy[5:3],   |r_ddy[2:0]
	};
	wire ddx_o9_0 = |ddx_o3[2:0], ddx_o9_1 = |ddx_o3[5:3];
	wire ddy_o9_0 = |ddy_o3[2:0], ddy_o9_1 = |ddy_o3[5:3];
	wire [23:0] ddx_or_lo = {
		ddx_o9_0 | ddx_o9_1 | ddx_o3[6] | r_ddx[21] | r_ddx[22],
		ddx_o9_0 | ddx_o9_1 | ddx_o3[6] | r_ddx[21],
		ddx_o9_0 | ddx_o9_1 | ddx_o3[6],
		ddx_o9_0 | ddx_o9_1 | r_ddx[18] | r_ddx[19],
		ddx_o9_0 | ddx_o9_1 | r_ddx[18],
		ddx_o9_0 | ddx_o9_1,
		ddx_o9_0 | ddx_o3[3] | ddx_o3[4] | r_ddx[15] | r_ddx[16],
		ddx_o9_0 | ddx_o3[3] | ddx_o3[4] | r_ddx[15],
		ddx_o9_0 | ddx_o3[3] | ddx_o3[4],
		ddx_o9_0 | ddx_o3[3] | r_ddx[12] | r_ddx[13],
		ddx_o9_0 | ddx_o3[3] | r_ddx[12],
		ddx_o9_0 | ddx_o3[3],
		ddx_o9_0 | r_ddx[9] | r_ddx[10],
		ddx_o9_0 | r_ddx[9],
		ddx_o9_0,
		ddx_o3[0] | ddx_o3[1] | r_ddx[6] | r_ddx[7],
		ddx_o3[0] | ddx_o3[1] | r_ddx[6],
		ddx_o3[0] | ddx_o3[1],
		ddx_o3[0] | r_ddx[3] | r_ddx[4],
		ddx_o3[0] | r_ddx[3],
		ddx_o3[0],
		r_ddx[0] | r_ddx[1],
		r_ddx[0],
		1'b0
	};
	wire [23:0] ddy_or_lo = {
		ddy_o9_0 | ddy_o9_1 | ddy_o3[6] | r_ddy[21] | r_ddy[22],
		ddy_o9_0 | ddy_o9_1 | ddy_o3[6] | r_ddy[21],
		ddy_o9_0 | ddy_o9_1 | ddy_o3[6],
		ddy_o9_0 | ddy_o9_1 | r_ddy[18] | r_ddy[19],
		ddy_o9_0 | ddy_o9_1 | r_ddy[18],
		ddy_o9_0 | ddy_o9_1,
		ddy_o9_0 | ddy_o3[3] | ddy_o3[4] | r_ddy[15] | r_ddy[16],
		ddy_o9_0 | ddy_o3[3] | ddy_o3[4] | r_ddy[15],
		ddy_o9_0 | ddy_o3[3] | ddy_o3[4],
		ddy_o9_0 | ddy_o3[3] | r_ddy[12] | r_ddy[13],
		ddy_o9_0 | ddy_o3[3] | r_ddy[12],
		ddy_o9_0 | ddy_o3[3],
		ddy_o9_0 | r_ddy[9] | r_ddy[10],
		ddy_o9_0 | r_ddy[9],
		ddy_o9_0,
		ddy_o3[0] | ddy_o3[1] | r_ddy[6] | r_ddy[7],
		ddy_o3[0] | ddy_o3[1] | r_ddy[6],
		ddy_o3[0] | ddy_o3[1],
		ddy_o3[0] | r_ddy[3] | r_ddy[4],
		ddy_o3[0] | r_ddy[3],
		ddy_o3[0],
		r_ddy[0] | r_ddy[1],
		r_ddy[0],
		1'b0
	};
	(* keep = "true", dont_touch = "true", extract_enable = "no", extract_reset = "no" *) reg [2:0] r_ddx23_rep;
	(* keep = "true", dont_touch = "true", extract_enable = "no", extract_reset = "no" *) reg [1:0] r_ddy23_rep;
	assign adx[11:0]  = r_ddx[11:0]  ^ ({12{r_ddx23_rep[0]}} & ddx_or_lo[11:0]);
	assign adx[23:12] = r_ddx[23:12] ^ ({12{r_ddx23_rep[1]}} & ddx_or_lo[23:12]);
	assign ady[11:0]  = r_ddy[11:0]  ^ ({12{r_ddy23_rep[0]}} & ddy_or_lo[11:0]);
	assign ady[23:12] = r_ddy[23:12] ^ ({12{r_ddy23_rep[1]}} & ddy_or_lo[23:12]);
	assign carry_unused[6:5] = {ddx_o3[7] & neg_ddx[0], ddy_o3[7] & neg_ddy[0]};
	assign neg_ddx = ~r_ddx;
	assign neg_ddy = ~r_ddy;

`ifdef MUT_LINE_MAJOR
	wire xmaj = r_adx > r_ady;
`else
	/* Pure-LUT 24-bit comparator r_adx >= r_ady using 2-bit base cells (<= 7 cmos3) */
	wire [23:0] xm_eq1 = ~(r_adx ^ r_ady);
	wire [11:0] xm_lt2;
	genvar gxm;
	generate
	for (gxm = 0; gxm < 12; gxm = gxm + 1) begin : g_xm_c2
		wire [1:0] xa2 = r_adx[2*gxm +: 2];
		wire [1:0] xb2 = r_ady[2*gxm +: 2];
		assign xm_lt2[gxm] = (~xa2[1] & xb2[1]) | ((~xa2[1] | xb2[1]) & ~xa2[0] & xb2[0]);
	end
	endgenerate
	wire [5:0] xm_lt4;
	wire [5:0] xm_eq4;
	generate
	for (gxm = 0; gxm < 6; gxm = gxm + 1) begin : g_xm_c4
		assign xm_lt4[gxm] = xm_lt2[2*gxm+1] | (xm_eq1[4*gxm+3] & xm_eq1[4*gxm+2] & xm_lt2[2*gxm]);
		assign xm_eq4[gxm] = &xm_eq1[4*gxm +: 4];
	end
	endgenerate
	wire [2:0] xm_lt8, xm_eq8;
	assign xm_lt8[0] = xm_lt4[1] | (xm_eq4[1] & xm_lt4[0]);
	assign xm_eq8[0] = &xm_eq1[7:0];
	assign xm_lt8[1] = xm_lt4[3] | (xm_eq4[3] & xm_lt4[2]);
	assign xm_eq8[1] = &xm_eq1[15:8];
	assign xm_lt8[2] = xm_lt4[5] | (xm_eq4[5] & xm_lt4[4]);
	assign xm_eq8[2] = &xm_eq1[23:16];
	wire xmaj = !(xm_lt8[2] | (xm_eq8[2] & xm_lt8[1]) | (xm_eq8[2] & xm_eq8[1] & xm_lt8[0]));
	wire [3:0] xmaj_cmp_sl;
	for (gxm = 0; gxm < 4; gxm = gxm + 1) begin : g_xm_sl
		wire [23:0] ax_s = r_adx_s[24 * gxm +: 24];
		wire [23:0] ay_s = r_ady_s[24 * gxm +: 24];
		wire [23:0] xeq1 = ~(ax_s ^ ay_s);
		wire [11:0] xlt2;
		genvar gxi;
		for (gxi = 0; gxi < 12; gxi = gxi + 1) begin : g_c2
			wire [1:0] xa = ax_s[2*gxi +: 2], xb = ay_s[2*gxi +: 2];
			assign xlt2[gxi] = (~xa[1] & xb[1]) | ((~xa[1] | xb[1]) & ~xa[0] & xb[0]);
		end
		wire [5:0] xlt4, xeq4;
		for (gxi = 0; gxi < 6; gxi = gxi + 1) begin : g_c4
			assign xlt4[gxi] = xlt2[2*gxi+1] | (xeq1[4*gxi+3] & xeq1[4*gxi+2] & xlt2[2*gxi]);
			assign xeq4[gxi] = &xeq1[4*gxi +: 4];
		end
		wire [2:0] xlt8, xeq8;
		assign xlt8[0] = xlt4[1] | (xeq4[1] & xlt4[0]); assign xeq8[0] = &xeq1[7:0];
		assign xlt8[1] = xlt4[3] | (xeq4[3] & xlt4[2]); assign xeq8[1] = &xeq1[15:8];
		assign xlt8[2] = xlt4[5] | (xeq4[5] & xlt4[4]); assign xeq8[2] = &xeq1[23:16];
		assign xmaj_cmp_sl[gxm] = !(xlt8[2] | (xeq8[2] & xlt8[1]) | (xeq8[2] & xeq8[1] & xlt8[0]));
	end
`endif
	wire lw_lt_min_w = !(|line_width[15:8]);
	wire lw_gt_max_w = (|line_width[15:12]) || ((&line_width[11:4]) && (|line_width[3:0]));
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0] r_lw_lt_min, r_lw_gt_max;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [10:0] r_lw_d1_a, r_lw_d1_b;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [10:0] r_hlw_x0, r_hlw_x1, r_hlw_y0, r_hlw_y1;
	always @(posedge clk) begin
		r_lw_lt_min <= {4{lw_lt_min_w}};
		r_lw_gt_max <= {4{lw_gt_max_w}};
		r_lw_d1_a   <= line_width[11:1];
		r_lw_d1_b   <= line_width[11:1];
		r_hlw_x0 <= r_lw_lt_min[0] ? 11'h080 : (r_lw_gt_max[0] ? 11'h7F8 : r_lw_d1_a);
		r_hlw_x1 <= r_lw_lt_min[1] ? 11'h080 : (r_lw_gt_max[1] ? 11'h7F8 : r_lw_d1_a);
		r_hlw_y0 <= r_lw_lt_min[2] ? 11'h080 : (r_lw_gt_max[2] ? 11'h7F8 : r_lw_d1_b);
		r_hlw_y1 <= r_lw_lt_min[3] ? 11'h080 : (r_lw_gt_max[3] ? 11'h7F8 : r_lw_d1_b);
	end
	wire [15:0] eff_point_s = point_size == 16'd0 ? 16'h0100 : point_size;
	wire signed [23:0] half_line_w_x0 = {13'd0, r_hlw_x0};
	wire signed [23:0] half_line_w_x1 = {13'd0, r_hlw_x1};
	wire signed [23:0] half_line_w_y0 = {13'd0, r_hlw_y0};
	wire signed [23:0] half_line_w_y1 = {13'd0, r_hlw_y1};
	wire signed [23:0] half_point_s = {9'd0, eff_point_s[15:1]};

	wire is_line = r_is_line_c[0];
	wire is_line_hx = r_is_line_c[1];
	wire is_line_hy = r_is_line_c[2];
	wire is_line_w  = r_is_line_c[3];
	wire is_line_w2 = r_is_line_c[4];

	/* The corners: a triangle's vertices (and v0 again); a line's a-, a+,
	 * b-, b+; a point's p--, p+-, p++, p-+.  The walked triangle is corners
	 * (0, w1, w2). */
	wire signed [23:0] vx2 = sv[4], vy2 = sv[5];
	wire signed [23:0] hx = r_hx;
	wire signed [23:0] hy = r_hy;
	wire signed [23:0] c0x_n, c0y_n, c1x_n, c1y_n, c2x_n, c2y_n, c3x_n, c3y_n;
	/* ASIC 15 FO4: 8+8+8 direct-CLA carry-select corners using pre-gated r_hx_g/r_hy_g & 1-hot mode */
	wire [23:0] cn_a [0:7];
	reg  [23:0] r_cn_a [0:7];
	wire [23:0] cn_b [0:7];
	wire [23:0] cn_res [0:7];
	wire [7:0] cn_sub;
	assign cn_a[0] = ax;
	assign cn_a[1] = ay;
	genvar gcn_s;
	generate
	for (gcn_s = 0; gcn_s < 3; gcn_s = gcn_s + 1) begin : g_cn_aslice
		assign cn_a[2][8*gcn_s +: 8] = r_is_tri_cn[0 + gcn_s] ? bx[8*gcn_s +: 8] : ax[8*gcn_s +: 8];
		assign cn_a[3][8*gcn_s +: 8] = r_is_tri_cn[3 + gcn_s] ? by[8*gcn_s +: 8] : ay[8*gcn_s +: 8];
		assign cn_a[4][8*gcn_s +: 8] = r_is_tri_cn[6 + gcn_s] ? vx2[8*gcn_s +: 8] : (r_is_line_cn[0 + gcn_s] ? bx[8*gcn_s +: 8] : ax[8*gcn_s +: 8]);
		assign cn_a[5][8*gcn_s +: 8] = r_is_tri_cn[9 + gcn_s] ? vy2[8*gcn_s +: 8] : (r_is_line_cn[3 + gcn_s] ? by[8*gcn_s +: 8] : ay[8*gcn_s +: 8]);
		assign cn_a[6][8*gcn_s +: 8] = r_is_line_cn[6 + gcn_s] ? bx[8*gcn_s +: 8] : ax[8*gcn_s +: 8];
		assign cn_a[7][8*gcn_s +: 8] = r_is_line_cn[9 + gcn_s] ? by[8*gcn_s +: 8] : ay[8*gcn_s +: 8];
	end
	endgenerate
	assign cn_sub[0] = 1'b1;
	assign cn_sub[1] = 1'b1;
	assign cn_sub[2] = 1'b0;
	assign cn_sub[3] = r_is_pt_cn[6];
	assign cn_sub[4] = r_is_line_cn[12];
	assign cn_sub[5] = r_is_line_cn[13];
	assign cn_sub[6] = r_is_pt_cn[7];
	assign cn_sub[7] = 1'b0;

	assign cn_b[0] = r_hx_g_neg; assign cn_b[1] = r_hy_g_neg;
	assign cn_b[2] = r_hx_g;     assign cn_b[3] = r_hy_g_c3;
	assign cn_b[4] = r_hx_g_c4;  assign cn_b[5] = r_hy_g_c5;
	assign cn_b[6] = r_hx_g_c6;  assign cn_b[7] = r_hy_g;

	function [3:0] edge_cla3;
		input [2:0] a, b;
		input ci;
		reg [2:0] p, g, c;
		begin
			p = a ^ b;
			g = a & b;
			c[0] = ci;
			c[1] = g[0] | (p[0] & ci);
			c[2] = g[1] | (p[1] & g[0]) | (p[1] & p[0] & ci);
			edge_cla3 = {
				g[2] | (p[2] & g[1]) | (p[2] & p[1] & g[0]) | (p[2] & p[1] & p[0] & ci),
				p ^ c
			};
		end
	endfunction

	generate
	for (gi = 0; gi < 8; gi = gi + 1) begin : g_corner_cs
		always @(posedge clk) begin
			if (r_wc9_cna[2 * gi])     r_cn_a[gi][11:0]  <= cn_a[gi][11:0];
			if (r_wc9_cna[2 * gi + 1]) r_cn_a[gi][23:12] <= cn_a[gi][23:12];
		end
		wire [2:0] s0_0 [0:7];
		wire [2:0] s0_1 [0:7];
		wire [7:0] g3_w, p3_w;
		genvar gcn;
		for (gcn = 0; gcn < 8; gcn = gcn + 1) begin : g_cn3
			wire [2:0] ca = r_cn_a[gi][3*gcn +: 3];
			wire [2:0] cb = cn_b[gi][3*gcn +: 3];
			wire [2:0] pg = ca | cb;
			wire [2:0] gg = ca & cb;
			wire [3:0] r0 = edge_cla3(ca, cb, 1'b0);
			wire [3:0] r1 = edge_cla3(ca, cb, 1'b1);
			assign s0_0[gcn] = r0[2:0];
			assign s0_1[gcn] = r1[2:0];
			assign p3_w[gcn] = &pg;
			assign g3_w[gcn] = gg[2] | (pg[2] & gg[1]) | (pg[2] & pg[1] & gg[0]);
		end
		wire g6_0 = g3_w[1] | (p3_w[1] & g3_w[0]);
		wire p6_0 = p3_w[1] & p3_w[0];
		wire g6_1 = g3_w[3] | (p3_w[3] & g3_w[2]);
		wire p6_1 = p3_w[3] & p3_w[2];
		wire g6_2 = g3_w[5] | (p3_w[5] & g3_w[4]);
		wire p6_2 = p3_w[5] & p3_w[4];
		wire g12_0 = g6_1 | (p6_1 & g6_0);
		wire p12_0 = p6_1 & p6_0;
		wire ci_s = cn_sub[gi];
		wire [7:0] cb_sel;
		wire cb_s2 = g6_0 | (p6_0 & ci_s);
		wire cb_s4 = g12_0 | (p12_0 & ci_s);
		wire cb_s6 = g6_2 | (p6_2 & g12_0) | (p6_2 & p12_0 & ci_s);
		assign cb_sel[0] = ci_s;
		assign cb_sel[1] = g3_w[0] | (p3_w[0] & ci_s);
		assign cb_sel[2] = cb_s2;
		assign cb_sel[3] = g3_w[2] | (p3_w[2] & cb_s2);
		assign cb_sel[4] = cb_s4;
		assign cb_sel[5] = g3_w[4] | (p3_w[4] & cb_s4);
		assign cb_sel[6] = cb_s6;
		assign cb_sel[7] = g3_w[6] | (p3_w[6] & cb_s6);
		for (gcn = 0; gcn < 8; gcn = gcn + 1) begin : g_cn_mux
			assign cn_res[gi][3*gcn +: 3] = cb_sel[gcn] ? s0_1[gcn] : s0_0[gcn];
		end
		assign carry_unused[7 + gi] = g3_w[7] & p3_w[7];
	end
	endgenerate
	assign c0x_n = cn_res[0];
	assign c0y_n = cn_res[1];
	assign c1x_n = cn_res[2];
	assign c1y_n = cn_res[3];
	assign c2x_n = cn_res[4];
	assign c2y_n = cn_res[5];
	assign c3x_n = cn_res[6];
	assign c3y_n = cn_res[7];

	(* dont_touch = "true", extract_reset = "no" *)
	reg [191:0] r_c_pk;
	wire signed [23:0] r_c0x = r_c_pk[0   +: 24];
	wire signed [23:0] r_c0y = r_c_pk[24  +: 24];
	wire signed [23:0] r_c1x = r_c_pk[48  +: 24];
	wire signed [23:0] r_c1y = r_c_pk[72  +: 24];
	wire signed [23:0] r_c2x = r_c_pk[96  +: 24];
	wire signed [23:0] r_c2y = r_c_pk[120 +: 24];
	wire signed [23:0] r_c3x = r_c_pk[144 +: 24];
	wire signed [23:0] r_c3y = r_c_pk[168 +: 24];

	(* dont_touch = "true", extract_reset = "no" *) reg [127:0] r_c_cmp1, r_c_cmp2;
	generate
	for (gs = 0; gs < 2; gs = gs + 1) begin : g_c_half
		localparam integer HI = 12 * gs;
		always @(posedge clk) begin
			if (r_we_c[8*gs + 0]) r_c_pk[0   + HI +: 12] <= c0x_n[HI +: 12];
			if (r_we_c[8*gs + 1]) r_c_pk[24  + HI +: 12] <= c0y_n[HI +: 12];
			if (r_we_c[8*gs + 2]) r_c_pk[48  + HI +: 12] <= c1x_n[HI +: 12];
			if (r_we_c[8*gs + 3]) r_c_pk[72  + HI +: 12] <= c1y_n[HI +: 12];
			if (r_we_c[8*gs + 4]) r_c_pk[96  + HI +: 12] <= c2x_n[HI +: 12];
			if (r_we_c[8*gs + 5]) r_c_pk[120 + HI +: 12] <= c2y_n[HI +: 12];
			if (r_we_c[8*gs + 6]) r_c_pk[144 + HI +: 12] <= c3x_n[HI +: 12];
			if (r_we_c[8*gs + 7]) r_c_pk[168 + HI +: 12] <= c3y_n[HI +: 12];
			if (gs == 0) begin
				if (r_we_c_cmp1[0]) r_c_cmp1[0   +: 4] <= c0x_n[11:8];
				if (r_we_c_cmp1[1]) r_c_cmp1[16  +: 4] <= c0y_n[11:8];
				if (r_we_c_cmp1[2]) r_c_cmp1[32  +: 4] <= c1x_n[11:8];
				if (r_we_c_cmp1[3]) r_c_cmp1[48  +: 4] <= c1y_n[11:8];
				if (r_we_c_cmp1[4]) r_c_cmp1[64  +: 4] <= c2x_n[11:8];
				if (r_we_c_cmp1[5]) r_c_cmp1[80  +: 4] <= c2y_n[11:8];
				if (r_we_c_cmp1[6]) r_c_cmp1[96  +: 4] <= c3x_n[11:8];
				if (r_we_c_cmp1[7]) r_c_cmp1[112 +: 4] <= c3y_n[11:8];
				if (r_we_c_cmp2[0]) r_c_cmp2[0   +: 4] <= c0x_n[11:8];
				if (r_we_c_cmp2[1]) r_c_cmp2[16  +: 4] <= c0y_n[11:8];
				if (r_we_c_cmp2[2]) r_c_cmp2[32  +: 4] <= c1x_n[11:8];
				if (r_we_c_cmp2[3]) r_c_cmp2[48  +: 4] <= c1y_n[11:8];
				if (r_we_c_cmp2[4]) r_c_cmp2[64  +: 4] <= c2x_n[11:8];
				if (r_we_c_cmp2[5]) r_c_cmp2[80  +: 4] <= c2y_n[11:8];
				if (r_we_c_cmp2[6]) r_c_cmp2[96  +: 4] <= c3x_n[11:8];
				if (r_we_c_cmp2[7]) r_c_cmp2[112 +: 4] <= c3y_n[11:8];
			end else begin
				if (r_we_c_cmp1[8])  r_c_cmp1[4   +: 12] <= c0x_n[23:12];
				if (r_we_c_cmp1[9])  r_c_cmp1[20  +: 12] <= c0y_n[23:12];
				if (r_we_c_cmp1[10]) r_c_cmp1[36  +: 12] <= c1x_n[23:12];
				if (r_we_c_cmp1[11]) r_c_cmp1[52  +: 12] <= c1y_n[23:12];
				if (r_we_c_cmp1[12]) r_c_cmp1[68  +: 12] <= c2x_n[23:12];
				if (r_we_c_cmp1[13]) r_c_cmp1[84  +: 12] <= c2y_n[23:12];
				if (r_we_c_cmp1[14]) r_c_cmp1[100 +: 12] <= c3x_n[23:12];
				if (r_we_c_cmp1[15]) r_c_cmp1[116 +: 12] <= c3y_n[23:12];
				if (r_we_c_cmp2[8])  r_c_cmp2[4   +: 12] <= c0x_n[23:12];
				if (r_we_c_cmp2[9])  r_c_cmp2[20  +: 12] <= c0y_n[23:12];
				if (r_we_c_cmp2[10]) r_c_cmp2[36  +: 12] <= c1x_n[23:12];
				if (r_we_c_cmp2[11]) r_c_cmp2[52  +: 12] <= c1y_n[23:12];
				if (r_we_c_cmp2[12]) r_c_cmp2[68  +: 12] <= c2x_n[23:12];
				if (r_we_c_cmp2[13]) r_c_cmp2[84  +: 12] <= c2y_n[23:12];
				if (r_we_c_cmp2[14]) r_c_cmp2[100 +: 12] <= c3x_n[23:12];
				if (r_we_c_cmp2[15]) r_c_cmp2[116 +: 12] <= c3y_n[23:12];
			end
		end
	end
	endgenerate

	wire [1:0] w1 = r_is_tri_c[8] ? 2'd1 : is_line_w  ? (md[2] ? 2'd3 : 2'd2) : (md[2] ? 2'd2 : 2'd1);
	wire [1:0] w2 = r_is_tri_c[9] ? 2'd2 : is_line_w2 ? (md[2] ? 2'd1 : 2'd3) : (md[2] ? 2'd3 : 2'd2);

	/* The walked triangle, the four corners (bbox) and the plane triangle. */
	(* dont_touch = "true", extract_reset = "no" *)
	reg [71:0] fx_pk;
	(* dont_touch = "true", extract_reset = "no" *)
	reg [71:0] fy_pk;
	wire signed [23:0] fx [0:2];
	wire signed [23:0] fy [0:2];
	assign fx[0] = fx_pk[0  +: 24];
	assign fx[1] = fx_pk[24 +: 24];
	assign fx[2] = fx_pk[48 +: 24];
	assign fy[0] = fy_pk[0  +: 24];
	assign fy[1] = fy_pk[24 +: 24];
	assign fy[2] = fy_pk[48 +: 24];

	(* dont_touch = "true", extract_reset = "no" *)
	reg signed [23:0] pdx1, pdy1, pdx2, pdy2, p0x, p0y;
	(* dont_touch = "true", extract_reset = "no" *)
	reg signed [47:0] pdd;	/* the plane triangle's D (lines and points) */
	wire signed [23:0] fx0 = fx[0], fx1 = fx[1], fx2 = fx[2];
	wire signed [23:0] fy0 = fy[0], fy1 = fy[1], fy2 = fy[2];
	wire signed [23:0] dx1, dy1, dx2, dy2;
	am_sub #(.W(24)) u_dx1 (.a(fx1), .b(fx0), .bi(1'b0), .d(dx1), .bo(carry_unused[15]));
	am_sub #(.W(24)) u_dy1 (.a(fy1), .b(fy0), .bi(1'b0), .d(dy1), .bo(carry_unused[16]));
	am_sub #(.W(24)) u_dx2 (.a(fx2), .b(fx0), .bi(1'b0), .d(dx2), .bo(carry_unused[17]));
	am_sub #(.W(24)) u_dy2 (.a(fy2), .b(fy0), .bi(1'b0), .d(dy2), .bo(carry_unused[18]));
	(* dont_touch = "true", extract_reset = "no" *)
	reg signed [23:0] r_dx1, r_dy1, r_dx2, r_dy2;

	/* bbox: the corners' pixels, max exclusive, ∩ scissor (when SCISSOR_MAX
	 * != 0) ∩ the viewport's rectangle (vprect, not raw) ∩ RT. */
	function signed [17:0] pix;
		input [15:0] v;	/* a 15.8 value's integer bits */
		pix = {{2{v[15]}}, v};
	endfunction
	wire signed [23:0] q0x = r_c0x, q1x = r_c1x, q2x = r_c2x, q3x = r_c3x;
	wire signed [23:0] q0y = r_c0y, q1y = r_c1y, q2y = r_c2y, q3y = r_c3y;
	wire signed [23:0] s6 = sv[6], s7 = sv[7], s8 = sv[8], s9 = sv[9];
	wire signed [17:0] rx0 = pix(s6[23:8]), rx1 = pix(s7[23:8]);
	wire signed [17:0] ry0 = pix(s8[23:8]), ry1 = pix(s9[23:8]);
	(* dont_touch = "true", extract_reset = "no" *)
	reg signed [17:0] r_min01_x, r_max01_x, r_min23_x, r_max23_x;
	(* dont_touch = "true", extract_reset = "no" *)
	reg signed [17:0] r_min01_y, r_max01_y, r_min23_y, r_max23_y;
	(* dont_touch = "true", extract_reset = "no" *)
	reg signed [17:0] r_lx, r_ly, r_mx, r_my;
	(* dont_touch = "true", extract_reset = "no" *)
	reg signed [17:0] r_mx1, r_my1;
	(* dont_touch = "true", extract_reset = "no" *)
	reg signed [17:0] r_clx, r_cly, r_cmx, r_cmy;
	(* dont_touch = "true", extract_reset = "no" *) reg signed [17:0] r_min01_x_b, r_max01_x_b, r_min23_x_b, r_max23_x_b;
	(* dont_touch = "true", extract_reset = "no" *) reg signed [17:0] r_min01_y_b, r_max01_y_b, r_min23_y_b, r_max23_y_b;
	(* dont_touch = "true", extract_reset = "no" *) reg signed [17:0] r_min01_x_c, r_max01_x_c, r_min23_x_c, r_max23_x_c;
	(* dont_touch = "true", extract_reset = "no" *) reg signed [17:0] r_min01_y_c, r_max01_y_c, r_min23_y_c, r_max23_y_c;
	(* dont_touch = "true", extract_reset = "no" *) reg signed [17:0] r_lx_b, r_ly_b, r_mx1_b, r_my1_b;
	(* dont_touch = "true", extract_reset = "no" *) reg signed [17:0] r_lx_c, r_ly_c, r_mx1_c, r_my1_c;
	(* dont_touch = "true", extract_reset = "no" *)
	reg signed [17:0] bx0, by0, bx1, by1;
	wire [17:0] m_x1, m_y1;	/* the largest pixel + 1 (calculated in Stage 2) */
	am_add #(.W(18)) u_m_x1 (.a(r_mx), .b(18'd0), .ci(1'b1), .s(m_x1), .co(carry_unused[19]));
	am_add #(.W(18)) u_m_y1 (.a(r_my), .b(18'd0), .ci(1'b1), .s(m_y1), .co(carry_unused[20]));

	/* Stage 3 of bbox: scissor, viewport, and RT clamping */
	(* max_fanout = 16 *) reg r_scis_en;
	(* dont_touch = "true", extract_reset = "no" *)
	reg signed [17:0] r_scis_rt_min_x, r_scis_rt_max_x;
	(* dont_touch = "true", extract_reset = "no" *)
	reg signed [17:0] r_scis_rt_min_y, r_scis_rt_max_y;

	(* dont_touch = "true", extract_reset = "no" *)
	reg signed [17:0] r_win_min_x, r_win_max_x, r_win_min_y, r_win_max_y;
	function lt18_u;
		input [17:0] a;
		input [17:0] b;
		reg [17:0] eq1;
		reg [8:0] lt2;
		reg [2:0] lt6, eq6;
		integer i2;
		begin
			eq1 = ~(a ^ b);
			for (i2 = 0; i2 < 9; i2 = i2 + 1)
				lt2[i2] = (~a[2*i2+1] & b[2*i2+1]) | ((~a[2*i2+1] | b[2*i2+1]) & ~a[2*i2] & b[2*i2]);
			for (i2 = 0; i2 < 3; i2 = i2 + 1) begin
				lt6[i2] = lt2[3*i2+2] | ((&eq1[6*i2+4 +: 2]) & lt2[3*i2+1]) | ((&eq1[6*i2+2 +: 4]) & lt2[3*i2]);
				eq6[i2] = &eq1[6*i2 +: 6];
			end
			lt18_u = lt6[2] | (eq6[2] & lt6[1]) | (eq6[2] & eq6[1] & lt6[0]);
		end
	endfunction
	wire win_mnx_bo = lt18_u(r_scis_rt_min_x, rx0);
	wire win_mxx_bo = lt18_u(rx1, r_scis_rt_max_x);
	wire win_mny_bo = lt18_u(r_scis_rt_min_y, ry0);
	wire win_mxy_bo = lt18_u(ry1, r_scis_rt_max_y);
	wire sc_mnx_bo  = lt18_u(r_lx, r_win_min_x);
	wire sc_mxx_bo  = lt18_u(r_win_max_x, r_mx1);
	wire sc_mny_bo  = lt18_u(r_ly, r_win_min_y);
	wire sc_mxy_bo  = lt18_u(r_win_max_y, r_my1);
	assign cmp_d_unused[143:0] = 144'd0;
	(* keep = "true" *) wire win_min_x_sel = vprect && !md[3] && ((r_scis_rt_min_x[17] != rx0[17]) ? r_scis_rt_min_x[17] : win_mnx_bo);
	(* keep = "true" *) wire win_max_x_sel = vprect && !md[3] && ((rx1[17] != r_scis_rt_max_x[17]) ? rx1[17] : win_mxx_bo);
	(* keep = "true" *) wire win_min_y_sel = vprect && !md[3] && ((r_scis_rt_min_y[17] != ry0[17]) ? r_scis_rt_min_y[17] : win_mny_bo);
	(* keep = "true" *) wire win_max_y_sel = vprect && !md[3] && ((ry1[17] != r_scis_rt_max_y[17]) ? ry1[17] : win_mxy_bo);
	(* dont_touch = "true", extract_reset = "no" *) reg signed [17:0] r_scis_rt_min_x_b, r_scis_rt_max_x_b, r_scis_rt_min_y_b, r_scis_rt_max_y_b;
	(* dont_touch = "true", extract_reset = "no" *) reg signed [17:0] r_win_min_x_b, r_win_max_x_b, r_win_min_y_b, r_win_max_y_b;
	(* dont_touch = "true", extract_reset = "no" *) reg signed [17:0] r_win_min_x_c, r_win_max_x_c, r_win_min_y_c, r_win_max_y_c;
	wire win_mnx_bo_b = lt18_u(r_scis_rt_min_x_b, rx0);
	wire win_mxx_bo_b = lt18_u(rx1, r_scis_rt_max_x_b);
	wire win_mny_bo_b = lt18_u(r_scis_rt_min_y_b, ry0);
	wire win_mxy_bo_b = lt18_u(ry1, r_scis_rt_max_y_b);
	wire win_min_x_sel_b = vprect && !md[3] && ((r_scis_rt_min_x_b[17] != rx0[17]) ? r_scis_rt_min_x_b[17] : win_mnx_bo_b);
	wire win_max_x_sel_b = vprect && !md[3] && ((rx1[17] != r_scis_rt_max_x_b[17]) ? rx1[17] : win_mxx_bo_b);
	wire win_min_y_sel_b = vprect && !md[3] && ((r_scis_rt_min_y_b[17] != ry0[17]) ? r_scis_rt_min_y_b[17] : win_mny_bo_b);
	wire win_max_y_sel_b = vprect && !md[3] && ((ry1[17] != r_scis_rt_max_y_b[17]) ? ry1[17] : win_mxy_bo_b);
	(* keep = "true", dont_touch = "true", extract_enable = "no", extract_reset = "no" *) reg [8:0] r_win_mnx_sel, r_win_mny_sel, r_win_mxx_sel, r_win_mxy_sel;
	wire [3:0] win_cmp_unused = {win_max_y_sel, win_min_y_sel, win_max_x_sel, win_min_x_sel};

	(* keep = "true" *) wire lo_scis_x_sel = (r_lx[17] != r_win_min_x[17]) ? r_lx[17] : sc_mnx_bo;
	(* keep = "true" *) wire hi_scis_x_sel = (r_win_max_x[17] != r_mx1[17]) ? r_win_max_x[17] : sc_mxx_bo;
	(* keep = "true" *) wire lo_scis_y_sel = (r_ly[17] != r_win_min_y[17]) ? r_ly[17] : sc_mny_bo;
	(* keep = "true" *) wire hi_scis_y_sel = (r_win_max_y[17] != r_my1[17]) ? r_win_max_y[17] : sc_mxy_bo;
	(* keep = "true" *) wire lo_scis_x_sel_b = (r_lx_b[17] != r_win_min_x_b[17]) ? r_lx_b[17] : lt18_u(r_lx_b, r_win_min_x_b);
	(* keep = "true" *) wire hi_scis_x_sel_b = (r_win_max_x_b[17] != r_mx1_b[17]) ? r_win_max_x_b[17] : lt18_u(r_win_max_x_b, r_mx1_b);
	(* keep = "true" *) wire lo_scis_y_sel_b = (r_ly_b[17] != r_win_min_y_b[17]) ? r_ly_b[17] : lt18_u(r_ly_b, r_win_min_y_b);
	(* keep = "true" *) wire hi_scis_y_sel_b = (r_win_max_y_b[17] != r_my1_b[17]) ? r_win_max_y_b[17] : lt18_u(r_win_max_y_b, r_my1_b);
	(* keep = "true" *) wire lo_scis_x_sel_c = (r_lx_c[17] != r_win_min_x_c[17]) ? r_lx_c[17] : lt18_u(r_lx_c, r_win_min_x_c);
	(* keep = "true" *) wire hi_scis_x_sel_c = (r_win_max_x_c[17] != r_mx1_c[17]) ? r_win_max_x_c[17] : lt18_u(r_win_max_x_c, r_mx1_c);
	(* keep = "true" *) wire lo_scis_y_sel_c = (r_ly_c[17] != r_win_min_y_c[17]) ? r_ly_c[17] : lt18_u(r_ly_c, r_win_min_y_c);
	(* keep = "true" *) wire hi_scis_y_sel_c = (r_win_max_y_c[17] != r_my1_c[17]) ? r_win_max_y_c[17] : lt18_u(r_win_max_y_c, r_my1_c);

	/* The sample at the bbox origin, in subpixels. */
	wire signed [24:0] sx = {bx0[16:0], 8'd128};
	wire signed [24:0] sy = {by0[16:0], 8'd128};

	(* dont_touch = "true", extract_reset = "no" *)
	reg signed [47:0] dd;	/* D = dx1 dy2 - dx2 dy1 (subpixel^2); area2 = -D */
	(* dont_touch = "true", extract_reset = "no" *)
	reg signed [47:0] r_dx1_dy2;
	wire ccw = dd[47];
	(* dont_touch = "true", extract_reset = "no" *)
	reg [71:0] eA_pk;
	(* dont_touch = "true", extract_reset = "no" *)
	reg [71:0] eB_pk;
	(* dont_touch = "true", extract_reset = "no" *)
	reg [74:0] oX_pk;
	(* dont_touch = "true", extract_reset = "no" *)
	reg [74:0] oY_pk;
	wire signed [23:0] eA [0:2];
	wire signed [23:0] eB [0:2];
	wire signed [24:0] oX [0:2];
	wire signed [24:0] oY [0:2];
	assign eA[0] = eA_pk[0  +: 24];
	assign eA[1] = eA_pk[24 +: 24];
	assign eA[2] = eA_pk[48 +: 24];
	assign eB[0] = eB_pk[0  +: 24];
	assign eB[1] = eB_pk[24 +: 24];
	assign eB[2] = eB_pk[48 +: 24];
	assign oX[0] = oX_pk[0  +: 25];
	assign oX[1] = oX_pk[25 +: 25];
	assign oX[2] = oX_pk[50 +: 25];
	assign oY[0] = oY_pk[0  +: 25];
	assign oY[1] = oY_pk[25 +: 25];
	assign oY[2] = oY_pk[50 +: 25];

	reg [2:0] tl;
	(* dont_touch = "true", extract_reset = "no" *)
	reg [143:0] eE_pk;
	wire [47:0] eE [0:2];
	assign eE[0] = eE_pk[0  +: 48];
	assign eE[1] = eE_pk[48 +: 48];
	assign eE[2] = eE_pk[96 +: 48];
	(* dont_touch = "true", extract_reset = "no" *)
	reg [49:0] acc;

	/* Vertex of the ordered (area2 > 0) triangle's corner i: (0,1,2) or (0,2,1). */
	function [1:0] vtx;
		input [1:0] i;
		input c;
		vtx = c ? i : (i == 2'd0 ? 2'd0 : 2'd3 - i);
	endfunction

	/* Steps 23-29 select DX1 DY1 DX2 DY2 DF OX OY of the plane triangle (OX, OY:
	 * dedicated subtracters calculated at cnt 16-17). */
	(* dont_touch = "true", extract_reset = "no" *)
	reg [47:0] r_cox_d, r_coy_d;
	wire [47:0] cox_d, coy_d;
	wire sx_s_lo, sx_s_hi, sy_s_lo, sy_s_hi;
	wire p0x_s_lo, p0x_s_hi, p0y_s_lo, p0y_s_hi;
	wire pdx1_s_lo, pdx1_s_hi, pdy1_s_lo, pdy1_s_hi, pdx2_s_lo, pdx2_s_hi, pdy2_s_lo, pdy2_s_hi;
	assign sx_s_lo   = sx[24];
	assign sx_s_hi   = sx[24];
	assign sy_s_lo   = sy[24];
	assign sy_s_hi   = sy[24];
	assign p0x_s_lo  = p0x[23];
	assign p0x_s_hi  = p0x[23];
	assign p0y_s_lo  = p0y[23];
	assign p0y_s_hi  = p0y[23];
	assign pdx1_s_lo = pdx1[23];
	assign pdx1_s_hi = pdx1[23];
	assign pdy1_s_lo = pdy1[23];
	assign pdy1_s_hi = pdy1[23];
	assign pdx2_s_lo = pdx2[23];
	assign pdx2_s_hi = pdx2[23];
	assign pdy2_s_lo = pdy2[23];
	assign pdy2_s_hi = pdy2[23];
	wire [47:0] sx_ext   = {{12{sx_s_hi}},   {11{sx_s_lo}},   sx};
	wire [47:0] sy_ext   = {{12{sy_s_hi}},   {11{sy_s_lo}},   sy};
	wire [47:0] p0x_ext  = {{12{p0x_s_hi}},  {12{p0x_s_lo}},  p0x};
	wire [47:0] p0y_ext  = {{12{p0y_s_hi}},  {12{p0y_s_lo}},  p0y};
	wire [47:0] pdx1_ext = {{12{pdx1_s_hi}}, {12{pdx1_s_lo}}, pdx1};
	wire [47:0] pdy1_ext = {{12{pdy1_s_hi}}, {12{pdy1_s_lo}}, pdy1};
	wire [47:0] pdx2_ext = {{12{pdx2_s_hi}}, {12{pdx2_s_lo}}, pdx2};
	wire [47:0] pdy2_ext = {{12{pdy2_s_hi}}, {12{pdy2_s_lo}}, pdy2};

	wire [25:0] cox_d26, coy_d26;
	am_sub #(.W(26)) u_cox_sub (.a({sx[24], sx}), .b({{2{p0x[23]}}, p0x}), .bi(1'b0), .d(cox_d26), .bo(carry_unused[25]));
	am_sub #(.W(26)) u_coy_sub (.a({sy[24], sy}), .b({{2{p0y[23]}}, p0y}), .bi(1'b0), .d(coy_d26), .bo(carry_unused[47]));
	assign cox_d = {{22{cox_d26[25]}}, cox_d26};
	assign coy_d = {{22{coy_d26[25]}}, coy_d26};
	wire unused_edge_exts = &{1'b0, sx_ext, sy_ext, p0x_ext, p0y_ext};

	/* int2f: a 48-bit signed integer times 2^-sh to fp32, four stages:
	 * Stage 1 (cnt 23-29): absolute value & leading zeros
	 * Stage 2 (cnt 24-30): latch abs & shift amount
	 * Stage 3 (cnt 25-31): barrel shifter and exponent addition
	 * Stage 4 (cnt 26-32): rounding increment, exponent subtract, and pack into fp registers 40-46 */
	(* dont_touch = "true", extract_enable = "no", extract_reset = "no", max_fanout = 16 *)
	reg [47:0] r_cabs;
	(* extract_enable = "no", max_fanout = 16 *) reg r_cs;
	(* extract_enable = "no", max_fanout = 16 *) reg [4:0] r_csh;
	(* dont_touch = "true", extract_enable = "no", extract_reset = "no", max_fanout = 16 *)
	reg [47:0] ca;
	reg [3:0] r_cabs_nz;
	(* extract_enable = "no", max_fanout = 16 *) reg cs;
	(* extract_enable = "no", max_fanout = 16 *) reg [5:0] clz;
	(* extract_enable = "no", max_fanout = 16 *) reg [5:0] r_clz_hi_oh_a, r_clz_hi_oh_b, r_clz_hi_oh_c;
	(* extract_enable = "no", max_fanout = 16 *) reg [3:0] r_clz_lo_oh_a, r_clz_lo_oh_b, r_clz_lo_oh_c;
	(* extract_enable = "no", max_fanout = 16 *) reg r_clz0_a, r_clz0_b, r_clz0_c;
	(* extract_enable = "no", max_fanout = 16 *) reg [4:0] csh;
	(* dont_touch = "true", extract_enable = "no", extract_reset = "no", max_fanout = 16 *)
	reg [47:0] r_ci;
	(* extract_enable = "no", max_fanout = 16 *) reg [4:0] r_ci_sh;
	(* extract_enable = "no", max_fanout = 16 *) reg r_ci_sgn;
	(* keep = "true", dont_touch = "true", extract_enable = "no" *) reg [5:0] r_ci_sgn_b;

	wire [47:0] neg_ci, cabs;
	/* Parallel byte-zero carry-free cabs negation (<= 7 cmos3) */
	wire [5:0] nci_zb = {
		(r_ci[47:40] == 8'd0),
		(r_ci[39:32] == 8'd0),
		(r_ci[31:24] == 8'd0),
		(r_ci[23:16] == 8'd0),
		(r_ci[15:8]  == 8'd0),
		(r_ci[7:0]   == 8'd0)
	};
	wire [7:0] nci_s_p1 [0:5];
	wire [5:0] nci_u_co;
	genvar gnc;
	generate
	for (gnc = 0; gnc < 6; gnc = gnc + 1) begin : g_nci8
		wire [7:0] nb = ~r_ci[8*gnc +: 8];
		wire [3:0] l_s = {nb[3] ^ (&nb[2:0]), nb[2] ^ (nb[1] & nb[0]), nb[1] ^ nb[0], ~nb[0]};
		wire l_co = &nb[3:0];
		wire [3:0] h_s1 = {nb[7] ^ (&nb[6:4]), nb[6] ^ (nb[5] & nb[4]), nb[5] ^ nb[4], ~nb[4]};
		assign nci_s_p1[gnc] = {l_co ? h_s1 : nb[7:4], l_s};
		assign nci_u_co[gnc] = &nb[7:4];
	end
	endgenerate
	wire nci_c8  =  nci_zb[0];
	wire nci_c16 =  nci_zb[1] & nci_zb[0];
	wire nci_c24 =  nci_zb[2] & nci_zb[1] & nci_zb[0];
	wire nci_c32 = &nci_zb[3:0];
	wire nci_c40 = &nci_zb[4:0];
	assign neg_ci = {
		nci_c40 ? nci_s_p1[5] : ~r_ci[47:40],
		nci_c32 ? nci_s_p1[4] : ~r_ci[39:32],
		nci_c24 ? nci_s_p1[3] : ~r_ci[31:24],
		nci_c16 ? nci_s_p1[2] : ~r_ci[23:16],
		nci_c8  ? nci_s_p1[1] : ~r_ci[15:8],
		nci_s_p1[0]
	};
	assign carry_unused[21] = (&nci_u_co) & nci_zb[5];
	generate
	for (gs = 0; gs < 6; gs = gs + 1) begin : g_cabs_sel
		wire ci_sgn_s = r_ci_sgn_b[gs];
		assign cabs[8 * gs +: 8] = ci_sgn_s ? neg_ci[8 * gs +: 8] : r_ci[8 * gs +: 8];
	end
	endgenerate

	/* Hierarchical 6x8-bit CLZ for r_cabs[47:0] (shallow 2-level priority tree) */
	wire [5:0] cabs_nz;
	wire [2:0] cabs_lz [0:5];
	generate
	for (gi = 0; gi < 6; gi = gi + 1) begin : g_cabs_clz
		wire [7:0] cb = r_cabs[8 * gi +: 8];
		assign cabs_nz[gi] = |cb;
		assign cabs_lz[gi] =
			cb[7] ? 3'd0 : cb[6] ? 3'd1 : cb[5] ? 3'd2 : cb[4] ? 3'd3 :
			cb[3] ? 3'd4 : cb[2] ? 3'd5 : cb[1] ? 3'd6 : 3'd7;
	end
	endgenerate

	wire cabs_hi_nz = |cabs_nz[5:3];
	wire cabs_lo_nz = |cabs_nz[2:0];
	wire [5:0] cl_hi = cabs_nz[5] ? {3'd0, cabs_lz[5]} : (cabs_nz[4] ? {3'd1, cabs_lz[4]} : {3'd2, cabs_lz[3]});
	wire [5:0] cl_lo = cabs_nz[2] ? {3'd3, cabs_lz[2]} : (cabs_nz[1] ? {3'd4, cabs_lz[1]} : {3'd5, cabs_lz[0]});
	wire [5:0] cl = cabs_hi_nz ? cl_hi : (cabs_lo_nz ? cl_lo : 6'd48);

	/* Stage 3: fast one-hot byte+bit barrel left shift (<= 7 cmos3, fanout <= 16) */
	wire [7:0] ca_b [0:5];
	assign ca_b[0] = ca[7:0];
	assign ca_b[1] = ca[15:8];
	assign ca_b[2] = ca[23:16];
	assign ca_b[3] = ca[31:24];
	assign ca_b[4] = ca[39:32];
	assign ca_b[5] = ca[47:40];

	wire [47:0] ca_sh8;
	genvar gcb;
	generate
	for (gcb = 0; gcb < 6; gcb = gcb + 1) begin : g_cn_bytes
		wire [5:0] h_oh = (gcb < 2) ? r_clz_hi_oh_a : (gcb < 4) ? r_clz_hi_oh_b : r_clz_hi_oh_c;
		wire [7:0] b0 = ca_b[gcb];
		wire [7:0] b1, b2, b3, b4, b5;
		if (gcb >= 1) begin : g_b1 assign b1 = ca_b[gcb - 1]; end else begin : g_b1z assign b1 = 8'd0; end
		if (gcb >= 2) begin : g_b2 assign b2 = ca_b[gcb - 2]; end else begin : g_b2z assign b2 = 8'd0; end
		if (gcb >= 3) begin : g_b3 assign b3 = ca_b[gcb - 3]; end else begin : g_b3z assign b3 = 8'd0; end
		if (gcb >= 4) begin : g_b4 assign b4 = ca_b[gcb - 4]; end else begin : g_b4z assign b4 = 8'd0; end
		if (gcb >= 5) begin : g_b5 assign b5 = ca_b[gcb - 5]; end else begin : g_b5z assign b5 = 8'd0; end
		assign ca_sh8[8 * gcb +: 8] =
			({8{h_oh[0]}} & b0) | ({8{h_oh[1]}} & b1) | ({8{h_oh[2]}} & b2) |
			({8{h_oh[3]}} & b3) | ({8{h_oh[4]}} & b4) | ({8{h_oh[5]}} & b5);
	end
	endgenerate

	wire [47:0] cn_s21;
	wire [47:0] cn;
	generate
	for (gcb = 0; gcb < 48; gcb = gcb + 1) begin : g_cn_bits
		wire [3:0] l_oh = (gcb < 16) ? r_clz_lo_oh_a : (gcb < 32) ? r_clz_lo_oh_b : r_clz_lo_oh_c;
		wire b0_sel = (gcb < 16) ? r_clz0_a : (gcb < 32) ? r_clz0_b : r_clz0_c;
		wire s2, s4, sh6;
		if (gcb >= 2) begin : g_s2 assign s2 = ca_sh8[gcb - 2]; end else begin : g_s2z assign s2 = 1'b0; end
		if (gcb >= 4) begin : g_s4 assign s4 = ca_sh8[gcb - 4]; end else begin : g_s4z assign s4 = 1'b0; end
		if (gcb >= 6) begin : g_s6 assign sh6 = ca_sh8[gcb - 6]; end else begin : g_s6z assign sh6 = 1'b0; end
		assign cn_s21[gcb] = (l_oh[0] & ca_sh8[gcb]) | (l_oh[1] & s2) | (l_oh[2] & s4) | (l_oh[3] & sh6);
		if (gcb >= 1) begin : g_cn_sh1
			assign cn[gcb] = b0_sel ? cn_s21[gcb - 1] : cn_s21[gcb];
		end else begin : g_cn_sh0
			assign cn[gcb] = b0_sel ? 1'b0 : cn_s21[0];
		end
	end
	endgenerate

	/* Fast sticky directly from ca + clz (<= 7 cmos3, decoupled from barrel shifter) */
	function automatic ca_byte_part;
		input [7:0] b;
		input [2:0] s;
		begin
			case (s)
			3'd0: ca_byte_part = |b[6:0];
			3'd1: ca_byte_part = |b[5:0];
			3'd2: ca_byte_part = |b[4:0];
			3'd3: ca_byte_part = |b[3:0];
			3'd4: ca_byte_part = |b[2:0];
			3'd5: ca_byte_part = |b[1:0];
			3'd6: ca_byte_part = b[0];
			default: ca_byte_part = 1'b0;
			endcase
		end
	endfunction
	wire ca_nz_b0 = |ca[7:0];
	wire ca_nz_b1 = |ca[15:8];
	wire ca_stk_fast =
		(r_clz_hi_oh_a[0] & (ca_byte_part(ca[23:16], clz[2:0]) || ca_nz_b1 || ca_nz_b0)) ||
		(r_clz_hi_oh_a[1] & (ca_byte_part(ca[15:8],  clz[2:0]) || ca_nz_b0)) ||
		(r_clz_hi_oh_a[2] & ca_byte_part(ca[7:0],   clz[2:0]));

	wire [8:0] czs;
	am_add #(.W(9)) u_czs (.a({3'd0, clz}), .b({4'd0, csh}), .ci(1'b0), .s(czs),
		.co(carry_unused[23]));

	(* dont_touch = "true", extract_reset = "no" *)
	reg [47:0] r_cn;
	(* dont_touch = "true", extract_reset = "no" *)
	reg r_cn_guard;
	(* dont_touch = "true", extract_reset = "no" *)
	reg r_cn_stk0;
	(* dont_touch = "true", extract_reset = "no" *)
	reg r_cn_stk1;
	(* max_fanout = 16 *) reg r_cs2;
	reg [8:0] r_czs;
	(* max_fanout = 16 *) reg r_ca_zero;
	reg r_cn_guard_a, r_cn_guard_b;
	reg r_ca_zero_lo, r_ca_zero_hi;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [19:0] r_sv_we;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] r_we_c, r_we_c_cmp1, r_we_c_cmp2;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0] r_mp_dx1, r_mp_dx2, r_mp_ea0, r_mp_eb0, r_mp_ea1, r_mp_eb1, r_mp_ea2, r_mp_eb2;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [5:0] r_we_snap;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg r_we_c1;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [7:0] r_we_c2;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [1:0] r_wc6_x, r_wc6_y;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [9:0] r_wc7_x, r_wc7_y;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] r_wc9_cna;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [47:0] r_wc10;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [11:0] r_wc10_f;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0] r_w1x_b0, r_w1x_b1, r_w1y_b0, r_w1y_b1, r_w2x_b0, r_w2x_b1, r_w2y_b0, r_w2y_b1;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [19:0] r_wc11;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [11:0] r_wl11;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg r_we_c11_win, r_we_c11_win_b, r_we_c11_win_c;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [7:0] r_we_pdd, r_is_ln_pdd, r_xmaj_pdd;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [17:0] r_wc12;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [8:0]  r_wc12_c;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [5:0]  r_wc12_d;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [11:0] r_wc13, r_wbx, r_sc14;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0] r_wdx1dy2, r_wcox, r_wcoy, r_wacc, r_wcabs, r_wca, r_wcn;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [13:0] r_wdd;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [9:0] r_wdd_d;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [107:0] r_dd_ccw_s;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [11:0] r_is_tri_cn;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [17:0] r_is_line_cn;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [8:0]  r_is_pt_cn;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [5:0] r_wea, r_web, r_sc16a, r_sc16b, r_wox, r_woy;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [8:0] r_wee, r_emp_ee;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg r_we_wd_lo, r_we_wd_hi;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [4:0] r_we_hx_lo, r_we_hx_hi, r_we_hy_lo, r_we_hy_hi;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] r_hx_isl, r_hy_isl;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [95:0] r_adx_s, r_ady_s;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [6:0] r_we_ci_b;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [32:26] r_phc_ci_0, r_phc_ci_1, r_phc_ci_2, r_phc_ci_3;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [7:0] r_ph0_tri;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [7:0] r_ph0_line;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg r_ph0_pt;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [6:0] r_ph_10_1;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [1:0] r_rsv1;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [5:0] r_rsv2;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg r_ph21_tl, r_ph36_done;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg r_en_p30_lo, r_en_p30_hi, r_en_p30_top, r_en_p30_top_b;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [3:0] r_ph_34_28_c;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg r_ph_33_27, r_ph_35_29, r_ph_36_30;

	/* Stage 4: CARRY4 rounding incrementer with registered sticky/guard bits */
	wire [23:0] cm_in = r_cn[47:24];
	wire cm_inc = r_cn_guard && (r_cn_stk0 || r_cn_stk1 || r_cn[24]);
	wire [24:0] cm;
	am_add #(.W(25)) u_cm (
		.a({1'b0, cm_in}),
		.b(25'd0),
		.ci(cm_inc),
		.s(cm),
		.co(carry_unused[52])
	);

	wire [8:0] ce0, ce1;
	am_sub #(.W(9)) u_ce0 (.a(9'd174), .b(r_czs), .bi(1'b0), .d(ce0), .bo(carry_unused[24]));
	am_sub #(.W(9)) u_ce1 (.a(9'd175), .b(r_czs), .bi(1'b0), .d(ce1), .bo(carry_unused[22]));

	wire caz_lo, caz_hi, cm24_ce, cm24_hi, cm24_lo;
	assign caz_lo  = r_ca_zero_lo;
	assign caz_hi  = r_ca_zero_hi;
	assign cm24_ce = cm[24];
	wire cm_all1 = (&r_cn[47:36]) && (&r_cn[35:24]);
	wire cm_stk  = r_cn_stk0 || r_cn_stk1 || r_cn[24];
	assign cm24_hi = cm_all1 && r_cn_guard_a && cm_stk;
	assign cm24_lo = cm_all1 && r_cn_guard_b && cm_stk;
	wire [7:0] ce = cm24_ce ? ce1[7:0] : ce0[7:0];
	wire [22:0] cm_mant = {cm24_hi ? cm[23:13] : cm[22:12], cm24_lo ? cm[12:1] : cm[11:0]};
	wire [31:0] c_out = {caz_hi ? 16'd0 : {r_cs2, ce[7:0], cm_mant[22:16]},
	                     caz_lo ? 16'd0 : cm_mant[15:0]};

	/* steps 21-26: feed edge ce_e / 2; 25-30: their results;
	 * steps 1-10: the snapped value; the register written (40..46) */
	wire [2:0] ce_e = {2'd0, phase_oh[22] | phase_oh[24] | phase_oh[26]};
	wire [3:0] tsn = {
		phase_oh[9] | phase_oh[10],
		phase_oh[5] | phase_oh[6] | phase_oh[7] | phase_oh[8],
		phase_oh[3] | phase_oh[4] | phase_oh[7] | phase_oh[8],
		phase_oh[2] | phase_oh[4] | phase_oh[6] | phase_oh[8] | phase_oh[10]
	};
	wire [6:0] wa_n = {
		4'b0101,
		phase_oh[34] | phase_oh[35] | phase_oh[36],
		phase_oh[32] | phase_oh[33] | phase_oh[36],
		phase_oh[31] | phase_oh[33] | phase_oh[35]
	};
	wire [1:0] ej = {phase_oh[25] | phase_oh[26], phase_oh[23] | phase_oh[24]};
	wire [1:0] ek = {phase_oh[29] | phase_oh[30], phase_oh[27] | phase_oh[28]};
	assign carry_unused[2] = 1'b0;
	assign carry_unused[1] = 1'b0;
	assign carry_unused[0] = 1'b0;
	assign carry_unused[26] = 1'b0;
	assign carry_unused[27] = 1'b0;
	assign carry_unused[28] = 1'b0;
	assign carry_unused[29] = 1'b0;
	assign carry_unused[30] = 1'b0;
	/* the plane triangle's second delta; D's line form; D = dx1 dy2 - dx2 dy1 */
	wire signed [23:0] vdx2, vdy2;
	wire [47:0] ndy, dd_n;
	wire [24:0] ndy25;
	wire r_ddy_s_ndy;
	assign r_ddy_s_ndy = r_ddy[23];
	wire [11:0] vdx2_lo, vdx2_hi0, vdx2_hi1, vdy2_lo, vdy2_hi0, vdy2_hi1;
	wire vdx2_bo12, vdy2_bo12, vdx2_u0, vdx2_u1, vdy2_u0, vdy2_u1;
	am_sub #(.W(12)) u_vdx2_lo  (.a(vx2[11:0]),  .b(ax[11:0]),  .bi(1'b0), .d(vdx2_lo),  .bo(vdx2_bo12));
	am_sub #(.W(12)) u_vdx2_hi0 (.a(vx2[23:12]), .b(ax[23:12]), .bi(1'b0), .d(vdx2_hi0), .bo(vdx2_u0));
	am_sub #(.W(12)) u_vdx2_hi1 (.a(vx2[23:12]), .b(ax[23:12]), .bi(1'b1), .d(vdx2_hi1), .bo(vdx2_u1));
	am_sub #(.W(12)) u_vdy2_lo  (.a(vy2[11:0]),  .b(ay[11:0]),  .bi(1'b0), .d(vdy2_lo),  .bo(vdy2_bo12));
	am_sub #(.W(12)) u_vdy2_hi0 (.a(vy2[23:12]), .b(ay[23:12]), .bi(1'b0), .d(vdy2_hi0), .bo(vdy2_u0));
	am_sub #(.W(12)) u_vdy2_hi1 (.a(vy2[23:12]), .b(ay[23:12]), .bi(1'b1), .d(vdy2_hi1), .bo(vdy2_u1));
	assign vdx2 = {vdx2_bo12 ? vdx2_hi1 : vdx2_hi0, vdx2_lo};
	assign vdy2 = {vdy2_bo12 ? vdy2_hi1 : vdy2_hi0, vdy2_lo};
	assign carry_unused[32:31] = {vdx2_u0 & vdx2_u1, vdy2_u0 & vdy2_u1};
	/* Pure-LUT 25-bit negation 0 - {r_ddy_s_ndy, r_ddy} via 4->12->25 prefix-OR (<= 7 cmos3) */
	wire [24:0] ndy_in = {r_ddy_s_ndy, r_ddy};
	wire [5:0] ndy_or4 = {|ndy_in[23:20], |ndy_in[19:16], |ndy_in[15:12], |ndy_in[11:8], |ndy_in[7:4], |ndy_in[3:0]};
	wire [1:0] ndy_or12 = {|ndy_or4[5:3], |ndy_or4[2:0]};
	wire [24:0] ndy_or_below;
	assign ndy_or_below[0] = 1'b0;
	genvar gndy;
	generate
	for (gndy = 1; gndy < 24; gndy = gndy + 1) begin : g_ndy_neg
		localparam integer NG4 = gndy / 4;
		localparam integer NR4 = gndy % 4;
		wire n_lo4 = (NR4 == 0) ? 1'b0 : (NR4 == 1) ? ndy_in[4*NG4] : (NR4 == 2) ? (|ndy_in[4*NG4 +: 2]) : (|ndy_in[4*NG4 +: 3]);
		wire n_mid =
			(NG4 == 0) ? 1'b0 :
			(NG4 == 1) ? ndy_or4[0] :
			(NG4 == 2) ? (ndy_or4[1] | ndy_or4[0]) :
			(NG4 == 3) ? ndy_or12[0] :
			(NG4 == 4) ? (ndy_or12[0] | ndy_or4[3]) :
			             (ndy_or12[0] | ndy_or4[4] | ndy_or4[3]);
		assign ndy_or_below[gndy] = n_lo4 | n_mid;
	end
	endgenerate
	assign ndy_or_below[24] = ndy_or12[0] | ndy_or12[1];
	assign ndy25 = ndy_in ^ ndy_or_below;
	assign carry_unused[33] = 1'b0;
	assign ndy = {{15{ndy25[24]}}, ndy25, 8'd0};

	/* The multiplier: registered operands + 3-stage pipeline (LAT = 3), sliced muxes for fanout <= 13 */
	wire signed [24:0] ma_comb, mb_comb;
	wire [2:0] eA_s23_mp;
	assign eA_s23_mp = {eA[2][23], eA[1][23], eA[0][23]};
	wire [24:0] eA_ext [0:2];
	wire [24:0] eB_ext [0:2];
	assign eA_ext[0] = {eA_s23_mp[0], eA[0]};
	assign eA_ext[1] = {eA_s23_mp[1], eA[1]};
	assign eA_ext[2] = {eA_s23_mp[2], eA[2]};
	assign eB_ext[0] = {eB[0][23], eB[0]};
	assign eB_ext[1] = {eB[1][23], eB[1]};
	assign eB_ext[2] = {eB[2][23], eB[2]};
	wire [24:0] dx1_25 = {r_dx1[23], r_dx1};
	wire [24:0] dx2_25 = {r_dx2[23], r_dx2};
	wire [24:0] dy1_25 = {r_dy1[23], r_dy1};
	wire [24:0] dy2_25 = {r_dy2[23], r_dy2};
	generate
	for (gs = 0; gs < 4; gs = gs + 1) begin : g_mp_mux
		localparam integer LO = (gs == 0) ? 0  : (gs == 1) ? 6 : (gs == 2) ? 12 : 18;
		localparam integer W  = (gs == 3) ? 7 : 6;
		wire s_dx1 = r_mp_dx1[gs], s_dx2 = r_mp_dx2[gs], s_ea0 = r_mp_ea0[gs], s_eb0 = r_mp_eb0[gs];
		wire s_ea1 = r_mp_ea1[gs], s_eb1 = r_mp_eb1[gs], s_ea2 = r_mp_ea2[gs], s_eb2 = r_mp_eb2[gs];
		wire [W-1:0] ma_t0 = ({W{s_dx1}} & dx1_25[LO +: W])    | ({W{s_dx2}} & dx2_25[LO +: W]);
		wire [W-1:0] ma_t1 = ({W{s_ea0}} & eA_ext[0][LO +: W]) | ({W{s_ea1}} & eA_ext[1][LO +: W]);
		wire [W-1:0] ma_t2 = ({W{s_ea2}} & eA_ext[2][LO +: W]) | ({W{s_eb0}} & eB_ext[0][LO +: W]);
		wire [W-1:0] ma_t3 = ({W{s_eb1}} & eB_ext[1][LO +: W]) | ({W{s_eb2}} & eB_ext[2][LO +: W]);
		assign ma_comb[LO +: W] = (ma_t0 | ma_t1) | (ma_t2 | ma_t3);

		wire [W-1:0] mb_t0 = ({W{s_dx1}} & dy2_25[LO +: W]) | ({W{s_dx2}} & dy1_25[LO +: W]);
		wire [W-1:0] mb_t1 = ({W{s_ea0}} & oX[0][LO +: W])  | ({W{s_ea1}} & oX[1][LO +: W]);
		wire [W-1:0] mb_t2 = ({W{s_ea2}} & oX[2][LO +: W])  | ({W{s_eb0}} & oY[0][LO +: W]);
		wire [W-1:0] mb_t3 = ({W{s_eb1}} & oY[1][LO +: W])  | ({W{s_eb2}} & oY[2][LO +: W]);
		assign mb_comb[LO +: W] = (mb_t0 | mb_t1) | (mb_t2 | mb_t3);
	end
	endgenerate

	(* keep = "true", dont_touch = "true", extract_enable = "no", extract_reset = "no" *)
	reg signed [24:0] r_mp_a, r_mp_a_b, r_mp_a_c, r_mp_a_d, r_mp_a_e, r_mp_a_f, r_mp_b;
	(* dont_touch = "true" *) reg [11:0] r_mp_bo_p1x, r_mp_bo_p1x_b, r_mp_bo_n1x, r_mp_bo_n1x_b;
	(* dont_touch = "true" *) reg [11:0] r_mp_bo_p2x, r_mp_bo_p2x_b, r_mp_bo_n2x, r_mp_bo_n2x_b;
	reg [12:0] r_mp_bo_neg;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_mp_12_p, r_mp_12_n;
	wire [26:0] mb_pad_comb = {mb_comb[24], mb_comb, 1'b0};
	always @(posedge clk) begin
		r_mp_a   <= ma_comb;
		r_mp_a_b <= ma_comb;
		r_mp_a_c <= ma_comb;
		r_mp_a_d <= ma_comb;
		r_mp_a_e <= ma_comb;
		r_mp_a_f <= ma_comb;
		r_mp_b   <= mb_comb;
		for (k = 0; k < 12; k = k + 1) begin
			r_mp_bo_p1x[k]   <= (mb_pad_comb[2*k] ^ mb_pad_comb[2*k+1]) && !mb_pad_comb[2*k+2];
			r_mp_bo_p1x_b[k] <= (mb_pad_comb[2*k] ^ mb_pad_comb[2*k+1]) && !mb_pad_comb[2*k+2];
			r_mp_bo_n1x[k]   <= (mb_pad_comb[2*k] ^ mb_pad_comb[2*k+1]) &&  mb_pad_comb[2*k+2];
			r_mp_bo_n1x_b[k] <= (mb_pad_comb[2*k] ^ mb_pad_comb[2*k+1]) &&  mb_pad_comb[2*k+2];
			r_mp_bo_p2x[k]   <= !mb_pad_comb[2*k+2] &&  mb_pad_comb[2*k+1] &&  mb_pad_comb[2*k];
			r_mp_bo_p2x_b[k] <= !mb_pad_comb[2*k+2] &&  mb_pad_comb[2*k+1] &&  mb_pad_comb[2*k];
			r_mp_bo_n2x[k]   <=  mb_pad_comb[2*k+2] && !mb_pad_comb[2*k+1] && !mb_pad_comb[2*k];
			r_mp_bo_n2x_b[k] <=  mb_pad_comb[2*k+2] && !mb_pad_comb[2*k+1] && !mb_pad_comb[2*k];
			r_mp_bo_neg[k]   <= mb_pad_comb[2*k+2] && !(mb_pad_comb[2*k+1] && mb_pad_comb[2*k]);
		end
		r_mp_12_p <= {4{!mb_pad_comb[26] &&  mb_pad_comb[24]}};
		r_mp_12_n <= {4{ mb_pad_comb[26] && !mb_pad_comb[24]}};
		r_mp_bo_neg[12] <= mb_pad_comb[26] && !mb_pad_comb[24];
	end

	wire signed [49:0] mp;
	/* 3-stage Radix-4 Booth 25x25 signed multiplier with sign-folded Booth selects (<= 11 cmos3 Stage 1) */
	wire [12:0] mp_bneg = r_mp_bo_neg;
	wire [49:0] mp_pp [0:12];
	wire [25:0] mp_a1x_0 = {r_mp_a[24],   r_mp_a};
	wire [25:0] mp_a1x_1 = {r_mp_a_b[24], r_mp_a_b};
	wire [25:0] mp_a1x_2 = {r_mp_a_c[24], r_mp_a_c};
	wire [25:0] mp_a1x_3 = {r_mp_a_d[24], r_mp_a_d};
	wire [25:0] mp_a1x_4 = {r_mp_a_e[24], r_mp_a_e};
	wire [25:0] mp_a1x_5 = {r_mp_a_f[24], r_mp_a_f};
	wire [25:0] mp_a2x_0 = {r_mp_a,   1'b0};
	wire [25:0] mp_a2x_1 = {r_mp_a_b, 1'b0};
	wire [25:0] mp_a2x_2 = {r_mp_a_c, 1'b0};
	wire [25:0] mp_a2x_3 = {r_mp_a_d, 1'b0};
	wire [25:0] mp_a2x_4 = {r_mp_a_e, 1'b0};
	wire [25:0] mp_a2x_5 = {r_mp_a_f, 1'b0};
	genvar gmp;
	generate
	for (gmp = 0; gmp < 12; gmp = gmp + 1) begin : g_mp_b
		wire [25:0] cur_a1x = (gmp < 2) ? mp_a1x_0 : (gmp < 4) ? mp_a1x_1 : (gmp < 6) ? mp_a1x_2 : (gmp < 8) ? mp_a1x_3 : (gmp < 10) ? mp_a1x_4 : mp_a1x_5;
		wire [25:0] cur_a2x = (gmp < 2) ? mp_a2x_0 : (gmp < 4) ? mp_a2x_1 : (gmp < 6) ? mp_a2x_2 : (gmp < 8) ? mp_a2x_3 : (gmp < 10) ? mp_a2x_4 : mp_a2x_5;
		wire p1x_lo = r_mp_bo_p1x[gmp], p1x_hi = r_mp_bo_p1x_b[gmp];
		wire n1x_lo = r_mp_bo_n1x[gmp], n1x_hi = r_mp_bo_n1x_b[gmp];
		wire p2x_lo = r_mp_bo_p2x[gmp], p2x_hi = r_mp_bo_p2x_b[gmp];
		wire n2x_lo = r_mp_bo_n2x[gmp], n2x_hi = r_mp_bo_n2x_b[gmp];
		wire [12:0] pp_lo =
			(({13{p1x_lo}} &  cur_a1x[12:0]) | ({13{n1x_lo}} & ~cur_a1x[12:0])) |
			(({13{p2x_lo}} &  cur_a2x[12:0]) | ({13{n2x_lo}} & ~cur_a2x[12:0]));
		wire [12:0] pp_hi =
			(({13{p1x_hi}} &  cur_a1x[25:13]) | ({13{n1x_hi}} & ~cur_a1x[25:13])) |
			(({13{p2x_hi}} &  cur_a2x[25:13]) | ({13{n2x_hi}} & ~cur_a2x[25:13]));
		wire [25:0] u_j   = {pp_hi, pp_lo};
		wire s_j          = u_j[25];
		wire [49:0] row_base;
		if (gmp == 0) begin : g_mb0
			assign row_base = {22'd0, ~s_j, s_j, s_j, u_j[24:0]};
		end else if (gmp < 11) begin : g_mbm
			wire [22 - 2*gmp : 0] pad_hi = {(23 - 2*gmp){1'b0}};
			assign row_base = {pad_hi, 1'b1, ~s_j, u_j[24:0], {(2*gmp){1'b0}}};
		end else begin : g_mb11
			assign row_base = {1'b0, 1'b1, ~s_j, u_j[24:0], 22'd0};
		end
		if (gmp == 0) begin : g_mn0
			assign mp_pp[0] = row_base;
		end else begin : g_mnj
			wire [49:0] neg_ins = {{(50 - (2*gmp - 1)){1'b0}}, mp_bneg[gmp - 1], {(2*gmp - 2){1'b0}}};
			assign mp_pp[gmp] = row_base | neg_ins;
		end
	end
	endgenerate
	wire [25:0] mp12_u = {
		r_mp_12_n[3] ? ~mp_a1x_2[25:20] : (r_mp_12_p[3] ? mp_a1x_2[25:20] : 6'd0),
		r_mp_12_n[2] ? ~mp_a1x_2[19:14] : (r_mp_12_p[2] ? mp_a1x_2[19:14] : 6'd0),
		r_mp_12_n[1] ? ~mp_a1x_2[13:7]  : (r_mp_12_p[1] ? mp_a1x_2[13:7]  : 7'd0),
		r_mp_12_n[0] ? ~mp_a1x_2[6:0]   : (r_mp_12_p[0] ? mp_a1x_2[6:0]   : 7'd0)
	};
	assign mp_pp[12] = {~mp12_u[25], mp12_u[24:0], 1'b0, mp_bneg[11], 22'd0};
	wire [24:0] unused_r_mp_b = r_mp_b;

	/* Stage 1 CSA: 13 -> 9 -> 6 rows with fast replicated r_mp_a */
	wire [49:0] mp_s1_m [0:8];
	generate
	for (gmp = 0; gmp < 4; gmp = gmp + 1) begin : g_mp_s1_32a
		wire [49:0] x0 = mp_pp[3*gmp];
		wire [49:0] x1 = mp_pp[3*gmp + 1];
		wire [49:0] x2 = mp_pp[3*gmp + 2];
		assign mp_s1_m[2*gmp]     = x0 ^ x1 ^ x2;
		assign mp_s1_m[2*gmp + 1] = {((x0[48:0] & x1[48:0]) | (x0[48:0] & x2[48:0]) | (x1[48:0] & x2[48:0])), 1'b0};
	end
	endgenerate
	assign mp_s1_m[8] = mp_pp[12];

	wire [49:0] mp_s1_l1 [0:5];
	generate
	for (gmp = 0; gmp < 3; gmp = gmp + 1) begin : g_mp_s1_32b
		wire [49:0] y0 = mp_s1_m[3*gmp];
		wire [49:0] y1 = mp_s1_m[3*gmp + 1];
		wire [49:0] y2 = mp_s1_m[3*gmp + 2];
		assign mp_s1_l1[2*gmp]     = y0 ^ y1 ^ y2;
		assign mp_s1_l1[2*gmp + 1] = {((y0[48:0] & y1[48:0]) | (y0[48:0] & y2[48:0]) | (y1[48:0] & y2[48:0])), 1'b0};
	end
	endgenerate

	reg [49:0] r_mp_csa1 [0:5];
	integer imp;
	always @(posedge clk) begin
		for (imp = 0; imp < 6; imp = imp + 1)
			r_mp_csa1[imp] <= mp_s1_l1[imp];
	end

	/* Stage 2 CSA: 6 -> 4 (2x 3:2) -> 2 rows (1x 4:2) (<= 10 cmos3 total) */
	wire [49:0] mp_s2_l2_0 = r_mp_csa1[0] ^ r_mp_csa1[1] ^ r_mp_csa1[2];
	wire [49:0] mp_s2_l2_1 = {((r_mp_csa1[0][48:0] & r_mp_csa1[1][48:0]) | (r_mp_csa1[0][48:0] & r_mp_csa1[2][48:0]) | (r_mp_csa1[1][48:0] & r_mp_csa1[2][48:0])), 1'b0};
	wire [49:0] mp_s2_l2_2 = r_mp_csa1[3] ^ r_mp_csa1[4] ^ r_mp_csa1[5];
	wire [49:0] mp_s2_l2_3 = {((r_mp_csa1[3][48:0] & r_mp_csa1[4][48:0]) | (r_mp_csa1[3][48:0] & r_mp_csa1[5][48:0]) | (r_mp_csa1[4][48:0] & r_mp_csa1[5][48:0])), 1'b0};

	wire [49:0] mp42_p0 = mp_s2_l2_0 ^ mp_s2_l2_1;
	wire [49:0] mp42_p1 = mp_s2_l2_2 ^ mp_s2_l2_3;
	wire [49:0] mp42_cout = {((mp42_p0[48:0] & mp_s2_l2_2[48:0]) | (~mp42_p0[48:0] & mp_s2_l2_0[48:0])), 1'b0};
	wire [48:0] mp42_x  = mp42_p0[48:0] ^ mp42_p1[48:0];
	wire [49:0] mp_s2_l3_s = mp42_p0 ^ mp42_p1 ^ mp42_cout;
	wire [49:0] mp_s2_l3_c = {((mp42_x & mp42_cout[48:0]) | (~mp42_x & mp_s2_l2_3[48:0])), 1'b0};

	reg [49:0] r_mp_s2, r_mp_c2;
	always @(posedge clk) begin
		r_mp_s2 <= mp_s2_l3_s;
		r_mp_c2 <= mp_s2_l3_c;
	end

	/* Stage 3: 50-bit split Kogge-Stone am_add (25 + 13 + 12) to keep FO <= 16 */
	wire [24:0] mp_fin_lo;
	wire [12:0] mp_fin_mid0, mp_fin_mid1;
	wire [11:0] mp_fin_hi0, mp_fin_hi1;
	wire mp_fin_c25, mp_fin_c38_0, mp_fin_c38_1, mp_fin_cu0, mp_fin_cu1;
	am_add #(.W(25)) u_mp_fin_lo   (.a(r_mp_s2[24:0]),  .b(r_mp_c2[24:0]),  .ci(mp_bneg[12]), .s(mp_fin_lo),   .co(mp_fin_c25));
	am_add #(.W(13)) u_mp_fin_mid0 (.a(r_mp_s2[37:25]), .b(r_mp_c2[37:25]), .ci(1'b0),        .s(mp_fin_mid0), .co(mp_fin_c38_0));
	am_add #(.W(13)) u_mp_fin_mid1 (.a(r_mp_s2[37:25]), .b(r_mp_c2[37:25]), .ci(1'b1),        .s(mp_fin_mid1), .co(mp_fin_c38_1));
	am_add #(.W(12)) u_mp_fin_hi0  (.a(r_mp_s2[49:38]), .b(r_mp_c2[49:38]), .ci(1'b0),        .s(mp_fin_hi0),  .co(mp_fin_cu0));
	am_add #(.W(12)) u_mp_fin_hi1  (.a(r_mp_s2[49:38]), .b(r_mp_c2[49:38]), .ci(1'b1),        .s(mp_fin_hi1),  .co(mp_fin_cu1));
	wire mp_fin_c38 = mp_fin_c38_0 | (mp_fin_c38_1 & mp_fin_c25);
	wire [49:0] mp_sum_w = {mp_fin_c38 ? mp_fin_hi1 : mp_fin_hi0, mp_fin_c25 ? mp_fin_mid1 : mp_fin_mid0, mp_fin_lo};
	wire mp_co_unused = mp_fin_c38 ? mp_fin_cu1 : mp_fin_cu0;
	reg [49:0] r_mp_p3;
	always @(posedge clk)
		r_mp_p3 <= mp_sum_w;
	assign mp = r_mp_p3;

	/* 6x 8-bit speculative borrow-select subtractor (cmos3 <= 10, FO <= 12) */
	wire [7:0] dd_s0;
	wire [7:0] dd_s_0 [1:5];
	wire [7:0] dd_s_1 [1:5];
	wire dd_b8;
	wire [5:1] dd_bk_0, dd_bk_1;
	am_sub #(.W(8)) u_dd_s0 (.a(r_dx1_dy2[7:0]), .b(mp[7:0]), .bi(1'b0), .d(dd_s0), .bo(dd_b8));
	genvar gd_k;
	generate
		for (gd_k = 1; gd_k < 6; gd_k = gd_k + 1) begin : g_dd8
			am_sub #(.W(8)) u_dd_0 (.a(r_dx1_dy2[8*gd_k +: 8]), .b(mp[8*gd_k +: 8]), .bi(1'b0), .d(dd_s_0[gd_k]), .bo(dd_bk_0[gd_k]));
			am_sub #(.W(8)) u_dd_1 (.a(r_dx1_dy2[8*gd_k +: 8]), .b(mp[8*gd_k +: 8]), .bi(1'b1), .d(dd_s_1[gd_k]), .bo(dd_bk_1[gd_k]));
		end
	endgenerate
	wire dd_b16 = dd_bk_0[1] | (dd_bk_1[1] & dd_b8);
	wire dd_g21 = dd_bk_0[2] | (dd_bk_1[2] & dd_bk_0[1]);
	wire dd_p21 = dd_bk_1[2] & dd_bk_1[1];
	wire dd_b24 = dd_g21 | (dd_p21 & dd_b8);
	wire dd_b32 = dd_bk_0[3] | (dd_bk_1[3] & dd_b24);
	wire dd_g43 = dd_bk_0[4] | (dd_bk_1[4] & dd_bk_0[3]);
	wire dd_p43 = dd_bk_1[4] & dd_bk_1[3];
	wire dd_b40 = dd_g43 | (dd_p43 & dd_b24);
	assign dd_n = {
		dd_b40 ? dd_s_1[5] : dd_s_0[5],
		dd_b32 ? dd_s_1[4] : dd_s_0[4],
		dd_b24 ? dd_s_1[3] : dd_s_0[3],
		dd_b16 ? dd_s_1[2] : dd_s_0[2],
		dd_b8  ? dd_s_1[1] : dd_s_0[1],
		dd_s0
	};
	assign carry_unused[34] = dd_b40 ? dd_bk_1[5] : dd_bk_0[5];
	/* the edges of the ordered triangle: A = y1 - y0, B = x0 - x1, oX = sx - x0, oY = sy - y0 */
	wire [23:0] eA_n [0:2];
	wire [23:0] eB_n [0:2];
	wire [24:0] oX_n [0:2];
	wire [24:0] oY_n [0:2];
	wire [47:0] eE_n;
	(* keep = "true", dont_touch = "true" *)
	reg [11:0] r_dd_ccw;
	wire [2:0] ccw_e_a = r_dd_ccw[2:0];
	wire [2:0] ccw_e_b = r_dd_ccw[5:3];
	wire [2:0] ccw_e_c = r_dd_ccw[8:6];

	/* Zero-XOR 6x4-bit borrow lookahead with speculative 4-bit sum (<= 9 cmos3 vs 13) */
	function [24:0] edge_sub25;
		input [24:0] a, b;
		reg [24:0] gb, pb, px;
		reg [11:0] gn2, pn2;
		reg [5:0] g4, p4;
		reg gn8_0, pn8_0, gn8_1, pn8_1, g8_2, p8_2;
		reg [6:0] c4;
		integer m, kb;
		reg [3:0] g4b, p4b, x4b, s0, s1;
		reg c0_1, c0_2, c0_3, c1_1, c1_2, c1_3;
		begin
			gb = (~a) & b;
			pb = (~a) | b;
			px = a ^ b;
			for (kb = 0; kb < 12; kb = kb + 1) begin
				gn2[kb] = !(gb[2*kb+1] | (pb[2*kb+1] & gb[2*kb]));
				pn2[kb] = !(pb[2*kb+1] & pb[2*kb]);
			end
			for (kb = 0; kb < 6; kb = kb + 1) begin
				g4[kb] = !(gn2[2*kb+1] & (pn2[2*kb+1] | gn2[2*kb]));
				p4[kb] = !(pn2[2*kb+1] | pn2[2*kb]);
			end
			c4[0] = 1'b0;
			c4[1] = g4[0];
			gn8_0 = !(g4[1] | (p4[1] & g4[0]));
			pn8_0 = !(p4[1] & p4[0]);
			c4[2] = !gn8_0;
			c4[3] = g4[2] | (p4[2] & g4[1]) | (p4[2] & p4[1] & g4[0]);
			gn8_1 = !(g4[3] | (p4[3] & g4[2]));
			pn8_1 = !(p4[3] & p4[2]);
			c4[4] = !(gn8_1 & (pn8_1 | gn8_0));
			c4[5] = g4[4] | (p4[4] & c4[4]);
			g8_2  = g4[5] | (p4[5] & g4[4]);
			p8_2  = p4[5] & p4[4];
			c4[6] = g8_2 | (p8_2 & c4[4]);
			for (m = 0; m < 6; m = m + 1) begin
				g4b = gb[4*m +: 4];
				p4b = pb[4*m +: 4];
				x4b = px[4*m +: 4];
				c0_1 = g4b[0];
				c0_2 = g4b[1] | (p4b[1] & g4b[0]);
				c0_3 = g4b[2] | (p4b[2] & c0_2);
				s0 = x4b ^ {c0_3, c0_2, c0_1, 1'b0};
				c1_1 = p4b[0];
				c1_2 = g4b[1] | (p4b[1] & p4b[0]);
				c1_3 = g4b[2] | (p4b[2] & c1_2);
				s1 = x4b ^ {c1_3, c1_2, c1_1, 1'b1};
				edge_sub25[4*m +: 4] = c4[m] ? s1 : s0;
			end
			edge_sub25[24] = px[24] ^ c4[6];
		end
	endfunction

	genvar ge;
	generate
	for (ge = 0; ge < 3; ge = ge + 1) begin : g_e
		localparam [1:0] K0 = ge, K1 = ge == 2 ? 0 : ge + 1;
		wire [23:0] fy_v0, fy_v0_oy, fy_v1, fx_v0, fx_v0_ox, fx_v1;
		for (gs = 0; gs < 6; gs = gs + 1) begin : g_vtx_s
			localparam integer HI = 4 * gs;
			wire [1:0] v0_a    = vtx(K0, r_dd_ccw_s[36*ge + 6*gs + 0]);
			wire [1:0] v0_a_oy = vtx(K0, r_dd_ccw_s[36*ge + 6*gs + 1]);
			wire [1:0] v1_a    = vtx(K1, r_dd_ccw_s[36*ge + 6*gs + 2]);
			wire [1:0] v0_b    = vtx(K0, r_dd_ccw_s[36*ge + 6*gs + 3]);
			wire [1:0] v0_b_ox = vtx(K0, r_dd_ccw_s[36*ge + 6*gs + 4]);
			wire [1:0] v1_b    = vtx(K1, r_dd_ccw_s[36*ge + 6*gs + 5]);
			assign fy_v0[HI +: 4]    = fy[v0_a][HI +: 4];
			assign fy_v0_oy[HI +: 4] = fy[v0_a_oy][HI +: 4];
			assign fy_v1[HI +: 4]    = fy[v1_a][HI +: 4];
			assign fx_v0[HI +: 4]    = fx[v0_b][HI +: 4];
			assign fx_v0_ox[HI +: 4] = fx[v0_b_ox][HI +: 4];
			assign fx_v1[HI +: 4]    = fx[v1_b][HI +: 4];
		end
		wire [24:0] ea_sub25 = edge_sub25({1'b0, fy_v1}, {1'b0, fy_v0});
		wire [24:0] eb_sub25 = edge_sub25({1'b0, fx_v0}, {1'b0, fx_v1});
		assign eA_n[ge] = ea_sub25[23:0];
		assign eB_n[ge] = eb_sub25[23:0];
		assign oX_n[ge] = edge_sub25(sx, {fx_v0_ox[23], fx_v0_ox});
		assign oY_n[ge] = edge_sub25(sy, {fy_v0_oy[23], fy_v0_oy});
		assign carry_unused[35 + 4 * ge +: 4] = {2'b00, eb_sub25[24], ea_sub25[24]};
	end
	endgenerate
	/* E_k = (A_k oX_k - !tl_k) + B_k oY_k */
	wire [47:0] acc_n;
	/* 4x 12-bit fast NOR4-tree zero-detect conditional decrement (- !tl[ek], <= 9 cmos3) */
	wire [8:0] acc_z4;
	wire [47:0] acc_mp_m1;
	wire acc_dec_en = !tl[ek];
	genvar ga_b, ga_q;
	for (ga_q = 0; ga_q < 9; ga_q = ga_q + 1) begin : g_acc_z4
		assign acc_z4[ga_q] = ~(|mp[4*ga_q +: 4]);
	end
	wire acc_bor0 = acc_dec_en;
	wire acc_bor1 = acc_dec_en & (&acc_z4[2:0]);
	wire acc_bor2 = acc_bor1   & (&acc_z4[5:3]);
	wire acc_bor3 = acc_bor2   & (&acc_z4[8:6]);
	wire [3:0] acc_bor_v = {acc_bor3, acc_bor2, acc_bor1, acc_bor0};
	for (ga_b = 0; ga_b < 4; ga_b = ga_b + 1) begin : g_acc_dec
		wire [11:0] ab = mp[12*ga_b +: 12];
		wire [11:0] ab_m1;
		wire ab_bo_unused;
		am_sub #(.W(12)) u_acc_m1 (.a(ab), .b(12'd0), .bi(1'b1), .d(ab_m1), .bo(ab_bo_unused));
		assign acc_mp_m1[12*ga_b +: 12] = ab_m1;
		assign acc_n[12*ga_b +: 12] = acc_bor_v[ga_b] ? acc_mp_m1[12*ga_b +: 12] : ab;
	end
	assign carry_unused[48] = 1'b0;
	assign carry_unused[55:54] = 2'b00;
	/* 4x 12-bit speculative carry-select adder (cmos3 <= 11, FO <= 14) */
	wire [11:0] eE_s0, eE_s1_0, eE_s1_1, eE_s2_0, eE_s2_1, eE_s3_0, eE_s3_1;
	wire eE_c12, eE_c24_0, eE_c24_1, eE_c36_0, eE_c36_1, eE_c48_0, eE_c48_1;
	am_add #(.W(12)) u_eE_lo   (.a(acc[11:0]),  .b(mp[11:0]),  .ci(1'b0), .s(eE_s0),   .co(eE_c12));
	am_add #(.W(12)) u_eE_s1_0 (.a(acc[23:12]), .b(mp[23:12]), .ci(1'b0), .s(eE_s1_0), .co(eE_c24_0));
	am_add #(.W(12)) u_eE_s1_1 (.a(acc[23:12]), .b(mp[23:12]), .ci(1'b1), .s(eE_s1_1), .co(eE_c24_1));
	am_add #(.W(12)) u_eE_s2_0 (.a(acc[35:24]), .b(mp[35:24]), .ci(1'b0), .s(eE_s2_0), .co(eE_c36_0));
	am_add #(.W(12)) u_eE_s2_1 (.a(acc[35:24]), .b(mp[35:24]), .ci(1'b1), .s(eE_s2_1), .co(eE_c36_1));
	am_add #(.W(12)) u_eE_s3_0 (.a(acc[47:36]), .b(mp[47:36]), .ci(1'b0), .s(eE_s3_0), .co(eE_c48_0));
	am_add #(.W(12)) u_eE_s3_1 (.a(acc[47:36]), .b(mp[47:36]), .ci(1'b1), .s(eE_s3_1), .co(eE_c48_1));
	wire eE_c24 = eE_c24_0 | (eE_c24_1 & eE_c12);
	wire eE_c36 = eE_c36_0 | (eE_c36_1 & eE_c24_0) | (eE_c36_1 & eE_c24_1 & eE_c12);
	assign eE_n = {eE_c36 ? eE_s3_1 : eE_s3_0, eE_c24 ? eE_s2_1 : eE_s2_0, eE_c12 ? eE_s1_1 : eE_s1_0, eE_s0};
	assign carry_unused[53] = eE_c36 ? eE_c48_1 : eE_c48_0;

	/* Sliced datapath register updates to keep every write-enable and mux select fanout <= 16 */
	wire c_act;
	wire empty_eab = empty;
	wire empty_bx  = empty;
	assign c_act = !start && run;

	/* cnt == 2..11: r_snap_shifted (6 x 8-bit) */
	wire we_snap_raw = c_act && r_snap_v1;
	generate
	for (gs = 0; gs < 6; gs = gs + 1) begin : g_snap_reg
		wire we_s;
		assign we_s = r_we_snap[gs];
		always @(posedge clk) begin
			if (we_s) r_snap_shifted[8 * gs +: 8] <= snap_shifted[8 * gs +: 8];
		end
	end
	endgenerate

	/* cnt == 1, 2: 2-stage pipelined scissor/viewport calculation */
	wire we_c1_raw   = c_act && phase_oh[1];
	wire we_c2_raw   = c_act && phase_oh[2];
	(* keep = "true", dont_touch = "true", extract_enable = "no", extract_reset = "no" *)
	reg [3:0] r_sc_minx, r_sc_maxx, r_sc_miny, r_sc_maxy;
	wire [3:0] we_c2_s;
	wire we_c1_s = r_we_c1;
	assign we_c2_s = r_we_c2[3:0];
	always @(posedge clk) begin
		if (we_c1_s) begin
			r_sc_minx <= {4{r_scis_en && ($signed({2'b00, smin[15:0]})  > 18'sd0)}};
			r_sc_maxx <= {4{r_scis_en && ($signed({2'b00, smax[15:0]})  < $signed({2'b00, rts[15:0]}))}};
			r_sc_miny <= {4{r_scis_en && ($signed({2'b00, smin[31:16]}) > 18'sd0)}};
			r_sc_maxy <= {4{r_scis_en && ($signed({2'b00, smax[31:16]}) < $signed({2'b00, rts[31:16]}))}};
		end
		if (we_c2_s[0]) begin
			r_scis_rt_min_x[7:0]   <= r_sc_minx[0] ? smin[7:0]  : 8'd0;
			r_scis_rt_min_x[17:8]  <= r_sc_minx[1] ? {2'b00, smin[15:8]} : 10'd0;
		end
		if (r_we_c2[6]) begin
			r_scis_rt_min_x_b[7:0]  <= r_sc_minx[2] ? smin[7:0]  : 8'd0;
			r_scis_rt_min_x_b[17:8] <= r_sc_minx[3] ? {2'b00, smin[15:8]} : 10'd0;
		end
		if (we_c2_s[1]) begin
			r_scis_rt_max_x[7:0]   <= r_sc_maxx[0] ? smax[7:0]  : rts[7:0];
			r_scis_rt_max_x[17:8]  <= r_sc_maxx[1] ? {2'b00, smax[15:8]} : {2'b00, rts[15:8]};
		end
		if (r_we_c2[4]) begin
			r_scis_rt_max_x_b[7:0]  <= r_sc_maxx[2] ? smax[7:0]  : rts[7:0];
			r_scis_rt_max_x_b[17:8] <= r_sc_maxx[3] ? {2'b00, smax[15:8]} : {2'b00, rts[15:8]};
		end
		if (we_c2_s[2]) begin
			r_scis_rt_min_y[7:0]   <= r_sc_miny[0] ? smin[23:16] : 8'd0;
			r_scis_rt_min_y[17:8]  <= r_sc_miny[1] ? {2'b00, smin[31:24]} : 10'd0;
		end
		if (r_we_c2[7]) begin
			r_scis_rt_min_y_b[7:0]  <= r_sc_miny[2] ? smin[23:16] : 8'd0;
			r_scis_rt_min_y_b[17:8] <= r_sc_miny[3] ? {2'b00, smin[31:24]} : 10'd0;
		end
		if (we_c2_s[3]) begin
			r_scis_rt_max_y[7:0]   <= r_sc_maxy[0] ? smax[23:16] : rts[23:16];
			r_scis_rt_max_y[17:8]  <= r_sc_maxy[1] ? {2'b00, smax[31:24]} : {2'b00, rts[31:24]};
		end
		if (r_we_c2[5]) begin
			r_scis_rt_max_y_b[7:0]  <= r_sc_maxy[2] ? smax[23:16] : rts[23:16];
			r_scis_rt_max_y_b[17:8] <= r_sc_maxy[3] ? {2'b00, smax[31:24]} : {2'b00, rts[31:24]};
		end
	end

	/* cnt == 8, 9: r_ddx, r_ddy, r_adx, r_ady (2 x 12-bit slices) */
	wire we_c6_raw = c_act && phase_oh[8];
	wire we_c7_raw = c_act && phase_oh[9];
	generate
	for (gs = 0; gs < 2; gs = gs + 1) begin : g_c67_reg
		localparam integer HI = 12 * gs;
		wire wc6_x, wc6_y, wc7_x, wc7_y;
		assign wc6_x = r_wc6_x[gs];
		assign wc6_y = r_wc6_y[gs];
		assign wc7_x = r_wc7_x[gs];
		assign wc7_y = r_wc7_y[gs];
		always @(posedge clk) begin
			if (wc6_x) r_ddx[HI +: 12] <= ddx[HI +: 12];
			if (wc6_y) r_ddy[HI +: 12] <= ddy[HI +: 12];
			if (wc7_x) r_adx[HI +: 12] <= adx[HI +: 12];
			if (wc7_y) r_ady[HI +: 12] <= ady[HI +: 12];
			if (r_wc7_x[2 + gs]) r_adx_s[0  + HI +: 12] <= adx[HI +: 12];
			if (r_wc7_x[4 + gs]) r_adx_s[24 + HI +: 12] <= adx[HI +: 12];
			if (r_wc7_y[2 + gs]) r_ady_s[0  + HI +: 12] <= ady[HI +: 12];
			if (r_wc7_y[4 + gs]) r_ady_s[24 + HI +: 12] <= ady[HI +: 12];
			if (r_wc7_x[6 + gs]) r_adx_s[48 + HI +: 12] <= adx[HI +: 12];
			if (r_wc7_x[8 + gs]) r_adx_s[72 + HI +: 12] <= adx[HI +: 12];
			if (r_wc7_y[6 + gs]) r_ady_s[48 + HI +: 12] <= ady[HI +: 12];
			if (r_wc7_y[8 + gs]) r_ady_s[72 + HI +: 12] <= ady[HI +: 12];
		end
		if (gs == 1) begin : g_d23_rep
			always @(posedge clk) begin
				if (wc6_x) r_ddx23_rep <= {3{ddx[23]}};
				if (wc6_y) r_ddy23_rep <= {2{ddy[23]}};
			end
		end
	end
	endgenerate

	/* cnt == 12: r_min01_x..r_max23_y (2 x 9-bit slices) using Kogge-Stone am_sub comparators */
	wire we_c10_raw = c_act && phase_oh[12];
	wire signed [17:0] p_q0x = pix(q0x[23:8]), p_q1x = pix(q1x[23:8]), p_q2x = pix(q2x[23:8]), p_q3x = pix(q3x[23:8]);
	wire signed [17:0] p_q0y = pix(q0y[23:8]), p_q1y = pix(q1y[23:8]), p_q2y = pix(q2y[23:8]), p_q3y = pix(q3y[23:8]);
	wire mn01x_bo, mx01x_bo, mn23x_bo, mx23x_bo, mn01y_bo, mx01y_bo, mn23y_bo, mx23y_bo;
	assign mn01x_bo = lt17_u(p_q0x[16:0], p_q1x[16:0]);
	assign mx01x_bo = lt17_u(p_q1x[16:0], p_q0x[16:0]);
	assign mn23x_bo = lt17_u(p_q2x[16:0], p_q3x[16:0]);
	assign mx23x_bo = lt17_u(p_q3x[16:0], p_q2x[16:0]);
	assign mn01y_bo = lt17_u(p_q0y[16:0], p_q1y[16:0]);
	assign mx01y_bo = lt17_u(p_q1y[16:0], p_q0y[16:0]);
	assign mn23y_bo = lt17_u(p_q2y[16:0], p_q3y[16:0]);
	assign mx23y_bo = lt17_u(p_q3y[16:0], p_q2y[16:0]);
	assign cmp_d_unused[251:144] = 108'd0;
	(* keep = "true" *) wire cmp_min01_x = (p_q0x[17] != p_q1x[17]) ? p_q0x[17] : mn01x_bo;
	(* keep = "true" *) wire cmp_max01_x = (p_q1x[17] != p_q0x[17]) ? p_q1x[17] : mx01x_bo;
	(* keep = "true" *) wire cmp_min23_x = (p_q2x[17] != p_q3x[17]) ? p_q2x[17] : mn23x_bo;
	(* keep = "true" *) wire cmp_max23_x = (p_q3x[17] != p_q2x[17]) ? p_q3x[17] : mx23x_bo;
	(* keep = "true" *) wire cmp_min01_y = (p_q0y[17] != p_q1y[17]) ? p_q0y[17] : mn01y_bo;
	(* keep = "true" *) wire cmp_max01_y = (p_q1y[17] != p_q0y[17]) ? p_q1y[17] : mx01y_bo;
	(* keep = "true" *) wire cmp_min23_y = (p_q2y[17] != p_q3y[17]) ? p_q2y[17] : mn23y_bo;
	(* keep = "true" *) wire cmp_max23_y = (p_q3y[17] != p_q2y[17]) ? p_q3y[17] : mx23y_bo;
	generate
	wire signed [17:0] p_q0x_b = pix(r_c_cmp1[0   +: 16]), p_q1x_b = pix(r_c_cmp1[32  +: 16]), p_q2x_b = pix(r_c_cmp1[64  +: 16]), p_q3x_b = pix(r_c_cmp1[96  +: 16]);
	wire signed [17:0] p_q0y_b = pix(r_c_cmp1[16  +: 16]), p_q1y_b = pix(r_c_cmp1[48  +: 16]), p_q2y_b = pix(r_c_cmp1[80  +: 16]), p_q3y_b = pix(r_c_cmp1[112 +: 16]);
	wire signed [17:0] p_q0x_c = pix(r_c_cmp2[0   +: 16]), p_q1x_c = pix(r_c_cmp2[32  +: 16]), p_q2x_c = pix(r_c_cmp2[64  +: 16]), p_q3x_c = pix(r_c_cmp2[96  +: 16]);
	wire signed [17:0] p_q0y_c = pix(r_c_cmp2[16  +: 16]), p_q1y_c = pix(r_c_cmp2[48  +: 16]), p_q2y_c = pix(r_c_cmp2[80  +: 16]), p_q3y_c = pix(r_c_cmp2[112 +: 16]);
	wire cmp_min01_x_b = (p_q0x_b[17] != p_q1x_b[17]) ? p_q0x_b[17] : lt17_u(p_q0x_b[16:0], p_q1x_b[16:0]);
	wire cmp_max01_x_b = (p_q1x_b[17] != p_q0x_b[17]) ? p_q1x_b[17] : lt17_u(p_q1x_b[16:0], p_q0x_b[16:0]);
	wire cmp_min23_x_b = (p_q2x_b[17] != p_q3x_b[17]) ? p_q2x_b[17] : lt17_u(p_q2x_b[16:0], p_q3x_b[16:0]);
	wire cmp_max23_x_b = (p_q3x_b[17] != p_q2x_b[17]) ? p_q3x_b[17] : lt17_u(p_q3x_b[16:0], p_q2x_b[16:0]);
	wire cmp_min01_y_b = (p_q0y_b[17] != p_q1y_b[17]) ? p_q0y_b[17] : lt17_u(p_q0y_b[16:0], p_q1y_b[16:0]);
	wire cmp_max01_y_b = (p_q1y_b[17] != p_q0y_b[17]) ? p_q1y_b[17] : lt17_u(p_q1y_b[16:0], p_q0y_b[16:0]);
	wire cmp_min23_y_b = (p_q2y_b[17] != p_q3y_b[17]) ? p_q2y_b[17] : lt17_u(p_q2y_b[16:0], p_q3y_b[16:0]);
	wire cmp_max23_y_b = (p_q3y_b[17] != p_q2y_b[17]) ? p_q3y_b[17] : lt17_u(p_q3y_b[16:0], p_q2y_b[16:0]);
	wire cmp_min01_x_c = (p_q0x_c[17] != p_q1x_c[17]) ? p_q0x_c[17] : lt17_u(p_q0x_c[16:0], p_q1x_c[16:0]);
	wire cmp_max01_x_c = (p_q1x_c[17] != p_q0x_c[17]) ? p_q1x_c[17] : lt17_u(p_q1x_c[16:0], p_q0x_c[16:0]);
	wire cmp_min23_x_c = (p_q2x_c[17] != p_q3x_c[17]) ? p_q2x_c[17] : lt17_u(p_q2x_c[16:0], p_q3x_c[16:0]);
	wire cmp_max23_x_c = (p_q3x_c[17] != p_q2x_c[17]) ? p_q3x_c[17] : lt17_u(p_q3x_c[16:0], p_q2x_c[16:0]);
	wire cmp_min01_y_c = (p_q0y_c[17] != p_q1y_c[17]) ? p_q0y_c[17] : lt17_u(p_q0y_c[16:0], p_q1y_c[16:0]);
	wire cmp_max01_y_c = (p_q1y_c[17] != p_q0y_c[17]) ? p_q1y_c[17] : lt17_u(p_q1y_c[16:0], p_q0y_c[16:0]);
	wire cmp_min23_y_c = (p_q2y_c[17] != p_q3y_c[17]) ? p_q2y_c[17] : lt17_u(p_q2y_c[16:0], p_q3y_c[16:0]);
	wire cmp_max23_y_c = (p_q3y_c[17] != p_q2y_c[17]) ? p_q3y_c[17] : lt17_u(p_q3y_c[16:0], p_q2y_c[16:0]);
	for (gs = 0; gs < 3; gs = gs + 1) begin : g_c10_reg
		localparam integer HI = 6 * gs;
		wire [7:0] wc10;
		wire [7:0] wc10_bc;
		for (gi = 0; gi < 8; gi = gi + 1) begin : g_wc10_b
			assign wc10[gi]    = r_wc10[8 * gs + gi];
			assign wc10_bc[gi] = r_wc10[24 + 8 * gs + gi];
		end
		wire s_mn01x = (gs == 0) ? cmp_min01_x : (gs == 1) ? cmp_min01_x_b : cmp_min01_x_c;
		wire s_mx01x = (gs == 0) ? cmp_max01_x : (gs == 1) ? cmp_max01_x_b : cmp_max01_x_c;
		wire s_mn23x = (gs == 0) ? cmp_min23_x : (gs == 1) ? cmp_min23_x_b : cmp_min23_x_c;
		wire s_mx23x = (gs == 0) ? cmp_max23_x : (gs == 1) ? cmp_max23_x_b : cmp_max23_x_c;
		wire s_mn01y = (gs == 0) ? cmp_min01_y : (gs == 1) ? cmp_min01_y_b : cmp_min01_y_c;
		wire s_mx01y = (gs == 0) ? cmp_max01_y : (gs == 1) ? cmp_max01_y_b : cmp_max01_y_c;
		wire s_mn23y = (gs == 0) ? cmp_min23_y : (gs == 1) ? cmp_min23_y_b : cmp_min23_y_c;
		wire s_mx23y = (gs == 0) ? cmp_max23_y : (gs == 1) ? cmp_max23_y_b : cmp_max23_y_c;
		wire [5:0] s_q0x = (gs == 0) ? p_q0x[HI +: 6] : (gs == 1) ? p_q0x_b[HI +: 6] : p_q0x_c[HI +: 6];
		wire [5:0] s_q1x = (gs == 0) ? p_q1x[HI +: 6] : (gs == 1) ? p_q1x_b[HI +: 6] : p_q1x_c[HI +: 6];
		wire [5:0] s_q2x = (gs == 0) ? p_q2x[HI +: 6] : (gs == 1) ? p_q2x_b[HI +: 6] : p_q2x_c[HI +: 6];
		wire [5:0] s_q3x = (gs == 0) ? p_q3x[HI +: 6] : (gs == 1) ? p_q3x_b[HI +: 6] : p_q3x_c[HI +: 6];
		wire [5:0] s_q0y = (gs == 0) ? p_q0y[HI +: 6] : (gs == 1) ? p_q0y_b[HI +: 6] : p_q0y_c[HI +: 6];
		wire [5:0] s_q1y = (gs == 0) ? p_q1y[HI +: 6] : (gs == 1) ? p_q1y_b[HI +: 6] : p_q1y_c[HI +: 6];
		wire [5:0] s_q2y = (gs == 0) ? p_q2y[HI +: 6] : (gs == 1) ? p_q2y_b[HI +: 6] : p_q2y_c[HI +: 6];
		wire [5:0] s_q3y = (gs == 0) ? p_q3y[HI +: 6] : (gs == 1) ? p_q3y_b[HI +: 6] : p_q3y_c[HI +: 6];
		wire [5:0] m_mn01x = s_mn01x ? s_q0x : s_q1x;
		wire [5:0] m_mx01x = s_mx01x ? s_q0x : s_q1x;
		wire [5:0] m_mn23x = s_mn23x ? s_q2x : s_q3x;
		wire [5:0] m_mx23x = s_mx23x ? s_q2x : s_q3x;
		wire [5:0] m_mn01y = s_mn01y ? s_q0y : s_q1y;
		wire [5:0] m_mx01y = s_mx01y ? s_q0y : s_q1y;
		wire [5:0] m_mn23y = s_mn23y ? s_q2y : s_q3y;
		wire [5:0] m_mx23y = s_mx23y ? s_q2y : s_q3y;
		always @(posedge clk) begin
			if (wc10[0]) r_min01_x[HI +: 6] <= m_mn01x;
			if (wc10[1]) r_max01_x[HI +: 6] <= m_mx01x;
			if (wc10[2]) r_min23_x[HI +: 6] <= m_mn23x;
			if (wc10[3]) r_max23_x[HI +: 6] <= m_mx23x;
			if (wc10[4]) r_min01_y[HI +: 6] <= m_mn01y;
			if (wc10[5]) r_max01_y[HI +: 6] <= m_mx01y;
			if (wc10[6]) r_min23_y[HI +: 6] <= m_mn23y;
			if (wc10[7]) r_max23_y[HI +: 6] <= m_mx23y;
			if (wc10_bc[0]) begin r_min01_x_b[HI +: 6] <= m_mn01x; r_min01_x_c[HI +: 6] <= m_mn01x; end
			if (wc10_bc[1]) begin r_max01_x_b[HI +: 6] <= m_mx01x; r_max01_x_c[HI +: 6] <= m_mx01x; end
			if (wc10_bc[2]) begin r_min23_x_b[HI +: 6] <= m_mn23x; r_min23_x_c[HI +: 6] <= m_mn23x; end
			if (wc10_bc[3]) begin r_max23_x_b[HI +: 6] <= m_mx23x; r_max23_x_c[HI +: 6] <= m_mx23x; end
			if (wc10_bc[4]) begin r_min01_y_b[HI +: 6] <= m_mn01y; r_min01_y_c[HI +: 6] <= m_mn01y; end
			if (wc10_bc[5]) begin r_max01_y_b[HI +: 6] <= m_mx01y; r_max01_y_c[HI +: 6] <= m_mx01y; end
			if (wc10_bc[6]) begin r_min23_y_b[HI +: 6] <= m_mn23y; r_min23_y_c[HI +: 6] <= m_mn23y; end
			if (wc10_bc[7]) begin r_max23_y_b[HI +: 6] <= m_mx23y; r_max23_y_c[HI +: 6] <= m_mx23y; end
		end
	end
	for (gs = 0; gs < 2; gs = gs + 1) begin : g_c10_fxy
		localparam integer HI = 12 * gs;
		wire wc10_f_mid;
		wire [5:0] wc10_f;
		wire [3:0] w1x_b, w1y_b, w2x_b, w2y_b;
		assign wc10_f_mid = 1'b0;
		assign w1x_b = (gs == 0) ? r_w1x_b0 : r_w1x_b1;
		assign w1y_b = (gs == 0) ? r_w1y_b0 : r_w1y_b1;
		assign w2x_b = (gs == 0) ? r_w2x_b0 : r_w2x_b1;
		assign w2y_b = (gs == 0) ? r_w2y_b0 : r_w2y_b1;
		for (gi = 0; gi < 6; gi = gi + 1) begin : g_wc10_fb
			assign wc10_f[gi] = r_wc10_f[6 * gs + gi];
		end
		always @(posedge clk) begin
			if (wc10_f[0]) fx_pk[0  + HI +: 12] <= r_c0x[HI +: 12];
			if (wc10_f[1]) fy_pk[0  + HI +: 12] <= r_c0y[HI +: 12];
			if (wc10_f[2]) begin
				fx_pk[24 + HI +: 6]     <= w1x_b[1] ? (w1x_b[0] ? r_c3x[HI +: 6]     : r_c2x[HI +: 6])     : r_c1x[HI +: 6];
				fx_pk[24 + HI + 6 +: 6] <= w1x_b[3] ? (w1x_b[2] ? r_c3x[HI + 6 +: 6] : r_c2x[HI + 6 +: 6]) : r_c1x[HI + 6 +: 6];
			end
			if (wc10_f[3]) begin
				fy_pk[24 + HI +: 6]     <= w1y_b[1] ? (w1y_b[0] ? r_c3y[HI +: 6]     : r_c2y[HI +: 6])     : r_c1y[HI +: 6];
				fy_pk[24 + HI + 6 +: 6] <= w1y_b[3] ? (w1y_b[2] ? r_c3y[HI + 6 +: 6] : r_c2y[HI + 6 +: 6]) : r_c1y[HI + 6 +: 6];
			end
			if (wc10_f[4]) begin
				fx_pk[48 + HI +: 6]     <= w2x_b[1] ? (w2x_b[0] ? r_c3x[HI +: 6]     : r_c2x[HI +: 6])     : r_c1x[HI +: 6];
				fx_pk[48 + HI + 6 +: 6] <= w2x_b[3] ? (w2x_b[2] ? r_c3x[HI + 6 +: 6] : r_c2x[HI + 6 +: 6]) : r_c1x[HI + 6 +: 6];
			end
			if (wc10_f[5]) begin
				fy_pk[48 + HI +: 6]     <= w2y_b[1] ? (w2y_b[0] ? r_c3y[HI +: 6]     : r_c2y[HI +: 6])     : r_c1y[HI +: 6];
				fy_pk[48 + HI + 6 +: 6] <= w2y_b[3] ? (w2y_b[2] ? r_c3y[HI + 6 +: 6] : r_c2y[HI + 6 +: 6]) : r_c1y[HI + 6 +: 6];
			end
		end
	end
	endgenerate

	/* cnt == 13: pdx1..p0y, r_dx1..r_dy2, pdd, r_lx..r_my */
	wire we_c11_raw, we_c11_win, we_c11_win_b;
	assign we_c11_raw = 1'b0;
	assign we_c11_win = r_we_c11_win;
	assign we_c11_win_b = r_we_c11_win_b;
	wire [2:0] c11_mid;
	generate
	for (gi = 0; gi < 3; gi = gi + 1) begin : g_c11_mid
		assign c11_mid[gi] = we_c11_raw;
	end
	for (gs = 0; gs < 2; gs = gs + 1) begin : g_c11_fxy
		localparam integer HI = 12 * gs;
		wire [11:0] wc11;
		for (gi = 0; gi < 12; gi = gi + 1) begin : g_wc11_b
			if (gi < 4) begin : g_w11_a
				assign wc11[gi] = r_wc11[10 * gs + gi];
			end else if (gi >= 6) begin : g_w11_b
				assign wc11[gi] = r_wc11[10 * gs + gi - 2];
			end else begin : g_w11_z
				assign wc11[gi] = 1'b0;
			end
		end
		wire tl_sx, tl_sy, tr_x, tr_y, lnx_s, lny_s;
		assign tl_sx = r_is_tri_c[12 + 4 * gs] || r_is_line_c[11 + 4 * gs];
		assign tl_sy = r_is_tri_c[13 + 4 * gs] || r_is_line_c[12 + 4 * gs];
		assign tr_x  = r_is_tri_c[10 + 4 * gs];
		assign tr_y  = r_is_tri_c[11 + 4 * gs];
		assign lnx_s = r_is_line_c[9  + 4 * gs] && !r_xmaj;
		assign lny_s = r_is_line_c[10 + 4 * gs] && !r_xmaj;
		wire [23:0] c256 = 24'sd256;
		wire [11:0] pdx2_s = tr_x ? vdx2[HI +: 12] : (lnx_s ? c256[HI +: 12] : 12'd0);
		wire [11:0] pdy2_s = tr_y ? vdy2[HI +: 12] : (lny_s ? 12'd0          : c256[HI +: 12]);
		always @(posedge clk) begin
			if (wc11[0])  r_dx1[HI +: 12] <= dx1[HI +: 12];
			if (wc11[1])  r_dy1[HI +: 12] <= dy1[HI +: 12];
			if (wc11[2])  r_dx2[HI +: 12] <= dx2[HI +: 12];
			if (wc11[3])  r_dy2[HI +: 12] <= dy2[HI +: 12];
			if (wc11[6])  pdx1[HI +: 12] <= tl_sx ? r_ddx[HI +: 12] : c256[HI +: 12];
			if (wc11[7])  pdy1[HI +: 12] <= tl_sy ? r_ddy[HI +: 12] : 12'd0;
			if (wc11[8])  pdx2[HI +: 12] <= pdx2_s;
			if (wc11[9])  pdy2[HI +: 12] <= pdy2_s;
			if (wc11[10]) p0x[HI +: 12]  <= ax[HI +: 12];
			if (wc11[11]) p0y[HI +: 12]  <= ay[HI +: 12];
		end
	end
	endgenerate

	/* pdd (3 x 16-bit slices, written at cnt == 11 or cnt == 15 && is_tri) */
	wire ddx_s_pdd;
	assign ddx_s_pdd = r_ddx23_rep[2];
	wire [47:0] ddx_pdd_ext = {{16{ddx_s_pdd}}, r_ddx, 8'd0};
	wire [47:0] pdd_c65536  = 48'sd65536;
	wire we_pdd_root;
	assign we_pdd_root = c_act && phase_oh[13];
	generate
	for (gs = 0; gs < 8; gs = gs + 1) begin : g_pdd_reg
		localparam integer HI = 6 * gs;
		wire we_pdd_s = r_we_pdd[gs];
		wire is_ln_s  = r_is_ln_pdd[gs];
		wire xmaj_s   = r_xmaj_pdd[gs];
		(* keep = "true" *) wire [5:0] pdd_11_s = !is_ln_s ? pdd_c65536[HI +: 6] :
			(xmaj_s ? ddx_pdd_ext[HI +: 6] : ndy[HI +: 6]);
		always @(posedge clk) begin
			if (we_pdd_s)
				pdd[HI +: 6] <= pdd_11_s;
		end
	end
	endgenerate

	/* cnt == 13: r_lx, r_ly, r_mx, r_my (2 x 9-bit slices) */
	wire lx_bo = lt18_u(r_min01_x, r_min23_x);
	wire ly_bo = lt18_u(r_min01_y, r_min23_y);
	wire mx_bo = lt18_u(r_max23_x, r_max01_x);
	wire my_bo = lt18_u(r_max23_y, r_max01_y);
	(* keep = "true" *) wire cmp_lx = (r_min01_x[17] != r_min23_x[17]) ? r_min01_x[17] : lx_bo;
	(* keep = "true" *) wire cmp_ly = (r_min01_y[17] != r_min23_y[17]) ? r_min01_y[17] : ly_bo;
	(* keep = "true" *) wire cmp_mx = (r_max23_x[17] != r_max01_x[17]) ? r_max23_x[17] : mx_bo;
	(* keep = "true" *) wire cmp_my = (r_max23_y[17] != r_max01_y[17]) ? r_max23_y[17] : my_bo;
	wire cmp_lx_b = (r_min01_x_b[17] != r_min23_x_b[17]) ? r_min01_x_b[17] : lt18_u(r_min01_x_b, r_min23_x_b);
	wire cmp_ly_b = (r_min01_y_b[17] != r_min23_y_b[17]) ? r_min01_y_b[17] : lt18_u(r_min01_y_b, r_min23_y_b);
	wire cmp_mx_b = (r_max23_x_b[17] != r_max01_x_b[17]) ? r_max23_x_b[17] : lt18_u(r_max23_x_b, r_max01_x_b);
	wire cmp_my_b = (r_max23_y_b[17] != r_max01_y_b[17]) ? r_max23_y_b[17] : lt18_u(r_max23_y_b, r_max01_y_b);
	wire cmp_lx_c = (r_min01_x_c[17] != r_min23_x_c[17]) ? r_min01_x_c[17] : lt18_u(r_min01_x_c, r_min23_x_c);
	wire cmp_ly_c = (r_min01_y_c[17] != r_min23_y_c[17]) ? r_min01_y_c[17] : lt18_u(r_min01_y_c, r_min23_y_c);
	wire cmp_mx_c = (r_max23_x_c[17] != r_max01_x_c[17]) ? r_max23_x_c[17] : lt18_u(r_max23_x_c, r_max01_x_c);
	wire cmp_my_c = (r_max23_y_c[17] != r_max01_y_c[17]) ? r_max23_y_c[17] : lt18_u(r_max23_y_c, r_max01_y_c);
	generate
	for (gs = 0; gs < 3; gs = gs + 1) begin : g_lmxy_reg
		localparam integer HI = 6 * gs;
		wire [3:0] wl11 = r_wl11[4 * gs +: 4];
		wire s_lx = (gs == 0) ? cmp_lx : ((gs == 1) ? cmp_lx_b : cmp_lx_c);
		wire s_ly = (gs == 0) ? cmp_ly : ((gs == 1) ? cmp_ly_b : cmp_ly_c);
		wire s_mx = (gs == 0) ? cmp_mx : ((gs == 1) ? cmp_mx_b : cmp_mx_c);
		wire s_my = (gs == 0) ? cmp_my : ((gs == 1) ? cmp_my_b : cmp_my_c);
		wire [5:0] mn01x_s = (gs == 2) ? r_min01_x_c[HI +: 6] : r_min01_x[HI +: 6];
		wire [5:0] mn23x_s = (gs == 2) ? r_min23_x_c[HI +: 6] : r_min23_x[HI +: 6];
		wire [5:0] mn01y_s = (gs == 2) ? r_min01_y_c[HI +: 6] : r_min01_y[HI +: 6];
		wire [5:0] mn23y_s = (gs == 2) ? r_min23_y_c[HI +: 6] : r_min23_y[HI +: 6];
		wire [5:0] mx01x_s = (gs == 2) ? r_max01_x_c[HI +: 6] : r_max01_x[HI +: 6];
		wire [5:0] mx23x_s = (gs == 2) ? r_max23_x_c[HI +: 6] : r_max23_x[HI +: 6];
		wire [5:0] mx01y_s = (gs == 2) ? r_max01_y_c[HI +: 6] : r_max01_y[HI +: 6];
		wire [5:0] mx23y_s = (gs == 2) ? r_max23_y_c[HI +: 6] : r_max23_y[HI +: 6];
		always @(posedge clk) begin
			if (wl11[0]) r_lx[HI +: 6] <= s_lx ? mn01x_s : mn23x_s;
			if (wl11[1]) r_ly[HI +: 6] <= s_ly ? mn01y_s : mn23y_s;
			if (wl11[2]) r_mx[HI +: 6] <= s_mx ? mx01x_s : mx23x_s;
			if (wl11[3]) r_my[HI +: 6] <= s_my ? mx01y_s : mx23y_s;
		end
	end
	endgenerate

	/* cnt == 14, 15, 16/21: r_mx1..r_win_max_y, r_clx..r_cmy, bx0..by1 (2 x 9-bit slices; ASIC 3 x 6-bit) */
	wire we_c12_raw = c_act && phase_oh[14];
	wire we_c13_raw = c_act && phase_oh[15];
	wire we_bx_raw  = c_act && (phase_oh[16] || (phase_oh[21] && empty_bx));
	wire is_c14_raw = phase_oh[16];
	always @(posedge clk) begin
		if (we_c11_win) begin
			r_win_mnx_sel[5:0] <= {{3{win_min_x_sel_b}}, {3{win_min_x_sel}}};
			r_win_mny_sel[5:0] <= {{3{win_min_y_sel_b}}, {3{win_min_y_sel}}};
		end
		if (we_c11_win_b) begin
			r_win_mxx_sel[5:0] <= {{3{win_max_x_sel_b}}, {3{win_max_x_sel}}};
			r_win_mxy_sel[5:0] <= {{3{win_max_y_sel_b}}, {3{win_max_y_sel}}};
		end
		if (r_we_c11_win_c) begin
			r_win_mnx_sel[8:6] <= {3{win_min_x_sel_b}};
			r_win_mny_sel[8:6] <= {3{win_min_y_sel_b}};
			r_win_mxx_sel[8:6] <= {3{win_max_x_sel_b}};
			r_win_mxy_sel[8:6] <= {3{win_max_y_sel_b}};
		end
	end
	generate
	for (gs = 0; gs < 3; gs = gs + 1) begin : g_bbox_pipe
		localparam integer HI = 6 * gs;
		wire [5:0] wc12 = r_wc12[6 * gs +: 6];
		wire [3:0] wc13 = r_wc13[4 * gs +: 4];
		wire [3:0] wbx  = r_wbx[4 * gs +: 4];
		wire [3:0] sc14 = r_sc14[4 * gs +: 4];
		wire sw_mnx_a = r_win_mnx_sel[gs];
		wire sw_mnx_b = r_win_mnx_sel[3 + gs];
		wire sw_mnx_c = r_win_mnx_sel[6 + gs];
		wire sw_mxx_a = r_win_mxx_sel[gs];
		wire sw_mxx_b = r_win_mxx_sel[3 + gs];
		wire sw_mxx_c = r_win_mxx_sel[6 + gs];
		wire sw_mny_a = r_win_mny_sel[gs];
		wire sw_mny_b = r_win_mny_sel[3 + gs];
		wire sw_mny_c = r_win_mny_sel[6 + gs];
		wire sw_mxy_a = r_win_mxy_sel[gs];
		wire sw_mxy_b = r_win_mxy_sel[3 + gs];
		wire sw_mxy_c = r_win_mxy_sel[6 + gs];
		wire sl_x   = (gs == 0) ? lo_scis_x_sel : ((gs == 1) ? lo_scis_x_sel_b : lo_scis_x_sel_c);
		wire sh_x   = (gs == 0) ? hi_scis_x_sel : ((gs == 1) ? hi_scis_x_sel_b : hi_scis_x_sel_c);
		wire sl_y   = (gs == 0) ? lo_scis_y_sel : ((gs == 1) ? lo_scis_y_sel_b : lo_scis_y_sel_c);
		wire sh_y   = (gs == 0) ? hi_scis_y_sel : ((gs == 1) ? hi_scis_y_sel_b : hi_scis_y_sel_c);
		wire [5:0] wmnx_s = (gs == 0) ? r_win_min_x[HI +: 6] : ((gs == 1) ? r_win_min_x_b[HI +: 6] : r_win_min_x_c[HI +: 6]);
		wire [5:0] wmxx_s = (gs == 0) ? r_win_max_x[HI +: 6] : ((gs == 1) ? r_win_max_x_b[HI +: 6] : r_win_max_x_c[HI +: 6]);
		wire [5:0] wmny_s = (gs == 0) ? r_win_min_y[HI +: 6] : ((gs == 1) ? r_win_min_y_b[HI +: 6] : r_win_min_y_c[HI +: 6]);
		wire [5:0] wmxy_s = (gs == 0) ? r_win_max_y[HI +: 6] : ((gs == 1) ? r_win_max_y_b[HI +: 6] : r_win_max_y_c[HI +: 6]);
		wire [5:0] lx_s   = (gs == 0) ? r_lx[HI +: 6]  : ((gs == 1) ? r_lx_b[HI +: 6]  : r_lx_c[HI +: 6]);
		wire [5:0] ly_s   = (gs == 0) ? r_ly[HI +: 6]  : ((gs == 1) ? r_ly_b[HI +: 6]  : r_ly_c[HI +: 6]);
		wire [5:0] mx1_s  = (gs == 0) ? r_mx1[HI +: 6] : ((gs == 1) ? r_mx1_b[HI +: 6] : r_mx1_c[HI +: 6]);
		wire [5:0] my1_s  = (gs == 0) ? r_my1[HI +: 6] : ((gs == 1) ? r_my1_b[HI +: 6] : r_my1_c[HI +: 6]);
		always @(posedge clk) begin
			if (wc12[0]) begin r_mx1[HI +: 6]       <= m_x1[HI +: 6]; r_mx1_b[HI +: 6]       <= m_x1[HI +: 6]; end
			if (wc12[1]) begin r_my1[HI +: 6]       <= m_y1[HI +: 6]; r_my1_b[HI +: 6]       <= m_y1[HI +: 6]; end
			if (r_wc12_c[gs]) begin
				r_mx1_c[HI +: 6] <= m_x1[HI +: 6];
				r_my1_c[HI +: 6] <= m_y1[HI +: 6];
			end
			if (r_wc12_d[gs]) begin
				r_lx_b[HI +: 6] <= r_lx[HI +: 6];
				r_ly_b[HI +: 6] <= r_ly[HI +: 6];
			end
			if (r_wc12_d[3 + gs]) begin
				r_lx_c[HI +: 6] <= r_lx[HI +: 6];
				r_ly_c[HI +: 6] <= r_ly[HI +: 6];
			end
			if (wc12[2]) begin
				r_win_min_x[HI +: 6]   <= sw_mnx_a ? rx0[HI +: 6] : r_scis_rt_min_x[HI +: 6];
				r_win_min_x_b[HI +: 6] <= sw_mnx_b ? rx0[HI +: 6] : r_scis_rt_min_x_b[HI +: 6];
			end
			if (wc12[3]) begin
				r_win_max_x[HI +: 6]   <= sw_mxx_a ? rx1[HI +: 6] : r_scis_rt_max_x[HI +: 6];
				r_win_max_x_b[HI +: 6] <= sw_mxx_b ? rx1[HI +: 6] : r_scis_rt_max_x_b[HI +: 6];
			end
			if (r_wc12_c[3 + gs]) begin
				r_win_min_x_c[HI +: 6] <= sw_mnx_c ? rx0[HI +: 6] : r_scis_rt_min_x_b[HI +: 6];
				r_win_max_x_c[HI +: 6] <= sw_mxx_c ? rx1[HI +: 6] : r_scis_rt_max_x_b[HI +: 6];
			end
			if (wc12[4]) begin
				r_win_min_y[HI +: 6]   <= sw_mny_a ? ry0[HI +: 6] : r_scis_rt_min_y[HI +: 6];
				r_win_min_y_b[HI +: 6] <= sw_mny_b ? ry0[HI +: 6] : r_scis_rt_min_y_b[HI +: 6];
			end
			if (wc12[5]) begin
				r_win_max_y[HI +: 6]   <= sw_mxy_a ? ry1[HI +: 6] : r_scis_rt_max_y[HI +: 6];
				r_win_max_y_b[HI +: 6] <= sw_mxy_b ? ry1[HI +: 6] : r_scis_rt_max_y_b[HI +: 6];
			end
			if (r_wc12_c[6 + gs]) begin
				r_win_min_y_c[HI +: 6] <= sw_mny_c ? ry0[HI +: 6] : r_scis_rt_min_y_b[HI +: 6];
				r_win_max_y_c[HI +: 6] <= sw_mxy_c ? ry1[HI +: 6] : r_scis_rt_max_y_b[HI +: 6];
			end
			if (wc13[0]) r_clx[HI +: 6] <= sl_x ? wmnx_s : lx_s;
			if (wc13[1]) r_cly[HI +: 6] <= sl_y ? wmny_s : ly_s;
			if (wc13[2]) r_cmx[HI +: 6] <= sh_x ? wmxx_s : mx1_s;
			if (wc13[3]) r_cmy[HI +: 6] <= sh_y ? wmxy_s : my1_s;
			if (wbx[0])  bx0[HI +: 6]   <= sc14[0] ? r_clx[HI +: 6] : 6'd0;
			if (wbx[1])  by0[HI +: 6]   <= sc14[1] ? r_cly[HI +: 6] : 6'd0;
			if (wbx[2])  bx1[HI +: 6]   <= sc14[2] ? r_cmx[HI +: 6] : 6'd0;
			if (wbx[3])  by1[HI +: 6]   <= sc14[3] ? r_cmy[HI +: 6] : 6'd0;
		end
	end
	endgenerate

	/* dd (3 x 16-bit slices), r_dx1_dy2, r_cox_d, r_coy_d, acc, r_cabs, ca, r_cn (3 x 16-bit slices) */
	wire we_dx1dy2_raw = c_act && phase_oh[18];
	wire we_dd_raw     = c_act && phase_oh[19];
	wire we_cox_raw    = c_act && phase_oh[20];
	wire we_coy_raw    = c_act && phase_oh[21];
	wire we_acc_raw    = c_act && (phase_oh[25] || phase_oh[27] || phase_oh[29]);
	wire we_cabs_raw   = c_act && (|phase_oh[33:27]);
	wire ph_34_28_raw  = (|phase_oh[34:28]);
	wire ph_34_28_wca, ph_34_28_ca, ph_34_28_cb, ph_34_28_cc;
	assign ph_34_28_wca = ph_34_28_raw;
	assign ph_34_28_ca  = ph_34_28_raw;
	assign ph_34_28_cb  = ph_34_28_raw;
	assign ph_34_28_cc  = ph_34_28_raw;
	wire we_ca_raw     = c_act && ph_34_28_wca;
	wire we_cn_raw     = c_act && (|phase_oh[35:29]);
	generate
	for (gs = 0; gs < 4; gs = gs + 1) begin : g_48b_regs
		localparam integer HI = 12 * gs;
		wire wdx1dy2 = r_wdx1dy2[gs];
		wire wdd     = r_wdd[gs];
		wire wcox    = r_wcox[gs];
		wire wcoy    = r_wcoy[gs];
		wire wacc    = r_wacc[gs];
		wire wcabs   = r_wcabs[gs];
		wire wca     = r_wca[gs];
		wire wcn     = r_wcn[gs];
		always @(posedge clk) begin
			if (wdx1dy2) r_dx1_dy2[HI +: 12] <= mp[HI +: 12];
			if (wdd)     dd[HI +: 12]        <= dd_n[HI +: 12];
			if (wcox)    r_cox_d[HI +: 12]   <= (gs == 3) ? {12{r_cox_d[25]}} : cox_d[HI +: 12];
			if (wcoy)    r_coy_d[HI +: 12]   <= (gs == 3) ? {12{r_coy_d[25]}} : coy_d[HI +: 12];
			if (wacc)    acc[HI +: 12]       <= acc_n[HI +: 12];
			if (wcabs)   r_cabs[HI +: 12]    <= cabs[HI +: 12];
			if (wca) begin
				ca[HI +: 12]  <= r_cabs[HI +: 12];
				r_cabs_nz[gs] <= (r_cabs[HI +: 12] != 12'd0);
			end
			if (wcn) begin
				r_cn[HI +: 12] <= cn[HI +: 12];
				if (gs == 0) r_cn_stk0 <= ca_stk_fast;
				if (gs == 1) begin
					r_cn_guard   <= cn[23];
					r_cn_guard_a <= cn[23];
					r_cn_guard_b <= cn[23];
					r_cn_stk1    <= 1'b0;
				end
			end
		end
	end
	endgenerate
	always @(posedge clk) begin
		if (r_wacc[0]) acc[49:48] <= 2'b00;
		if (r_wdd[4])  r_dd_ccw          <= {12{dd_n[47] & r_wdd_d[0]}};
		if (r_wdd[5])  r_dd_ccw_s[11:0]  <= {12{dd_n[47] & r_wdd_d[1]}};
		if (r_wdd[6])  r_dd_ccw_s[23:12] <= {12{dd_n[47] & r_wdd_d[2]}};
		if (r_wdd[7])  r_dd_ccw_s[35:24] <= {12{dd_n[47] & r_wdd_d[3]}};
		if (r_wdd[8])  r_dd_ccw_s[47:36] <= {12{dd_n[47] & r_wdd_d[4]}};
		if (r_wdd[9])  r_dd_ccw_s[59:48] <= {12{dd_n[47] & r_wdd_d[5]}};
		if (r_wdd[10]) r_dd_ccw_s[71:60] <= {12{dd_n[47] & r_wdd_d[6]}};
		if (r_wdd[11]) r_dd_ccw_s[83:72] <= {12{dd_n[47] & r_wdd_d[7]}};
		if (r_wdd[12]) r_dd_ccw_s[95:84] <= {12{dd_n[47] & r_wdd_d[8]}};
		if (r_wdd[13]) r_dd_ccw_s[107:96]<= {12{dd_n[47] & r_wdd_d[9]}};
	end

	/* eA, eB, oX, oY, eE (sliced <= 16-bit write enables) */
	wire we_eab_raw = c_act && (phase_oh_b[20] || (phase_oh_b[21] && empty_eab));
	wire is_c16_eab = phase_oh_b[20];
	reg [47:0] r_eE_pipe;
	always @(posedge clk)
		r_eE_pipe <= eE_n;

	generate
	for (ge = 0; ge < 3; ge = ge + 1) begin : g_edge_regs
		for (gs = 0; gs < 2; gs = gs + 1) begin : g_eab_s
			localparam integer HI = 12 * gs;
			localparam integer O_LO = (gs == 0) ? 0  : 13;
			localparam integer O_W  = (gs == 0) ? 13 : 12;
			wire wea, web, sc16a, sc16b, wox, woy;
			assign wea   = r_wea[2 * ge + gs];
			assign web   = r_web[2 * ge + gs];
			assign sc16a = r_sc16a[2 * ge + gs];
			assign sc16b = r_sc16b[2 * ge + gs];
			assign wox   = r_wox[2 * ge + gs];
			assign woy   = r_woy[2 * ge + gs];
			always @(posedge clk) begin
				if (wea) eA_pk[24 * ge + HI +: 12]   <= sc16a ? eA_n[ge][HI +: 12] : 12'd0;
				if (web) eB_pk[24 * ge + HI +: 12]   <= sc16b ? eB_n[ge][HI +: 12] : 12'd0;
				if (wox) oX_pk[25 * ge + O_LO +: O_W] <= oX_n[ge][O_LO +: O_W];
				if (woy) oY_pk[25 * ge + O_LO +: O_W] <= oY_n[ge][O_LO +: O_W];
			end
		end
		for (gs = 0; gs < 3; gs = gs + 1) begin : g_ee_s
			localparam integer HI = 16 * gs;
			wire emp_ee;
			assign emp_ee = r_emp_ee[3 * ge + gs];
			wire wee_raw = run && ((phase_oh_b[21] && emp_ee) ||
				((ge == 0) ? phase_oh[27] : (ge == 1) ? phase_oh[29] : phase_oh[31]));
			wire wee_s;
			assign wee_s = r_wee[3 * ge + gs];
			always @(posedge clk) begin
				if (wee_s)
					eE_pk[48 * ge + HI +: 16] <= emp_ee ? 16'd0 : r_eE_pipe[HI +: 16];
			end
		end
	end
	endgenerate

	/* r_wd (2 x 16-bit slices) */
	wire we_wd_raw = c_act && (|phase_oh[36:30]);
	wire we_wd_lo, we_wd_hi;
	assign we_wd_lo = r_we_wd_lo;
	assign we_wd_hi = r_we_wd_hi;
	always @(posedge clk) begin
		if (we_wd_lo) r_wd[15:0]  <= c_out[15:0];
		if (we_wd_hi) r_wd[31:16] <= c_out[31:16];
	end

	/* Pre-computed dd == 0 in 3 x 16-bit chunks for empty check */
	wire [2:0] dd_nz = {dd[47:32] != 16'd0, dd[31:16] != 16'd0, dd[15:0] != 16'd0};

	wire [3:0] xmaj_hx, xmaj_hy;
	wire we_h_raw = run && phase_oh[10];
	wire we_hx_mid, we_hy_mid;
	wire [4:0] we_hx_lo, we_hx_hi, we_hy_lo, we_hy_hi;
	wire hx_isl_nx_l, hx_isl_nx_h, hx_isl_pr_l, hx_isl_pr_h, hx_isl_ng_l, hx_isl_ng_h, hx_isl_c_l, hx_isl_c_h;
	wire hy_isl_nx_l, hy_isl_nx_h, hy_isl_pr_l, hy_isl_pr_h, hy_isl_ng_l, hy_isl_ng_h, hy_isl_c_l, hy_isl_c_h;
	wire hx_ist_pr_l, hx_ist_pr_h, hx_ist_ng_l, hx_ist_ng_h, hx_ist_c4_l, hx_ist_c4_h, hx_ist_c6_l, hx_ist_c6_h;
	wire hy_ist_pr_l, hy_ist_pr_h, hy_ist_ng_l, hy_ist_ng_h, hy_ist_c3_l, hy_ist_c3_h, hy_ist_c5_l, hy_ist_c5_h;
	assign xmaj_hx   = 4'd0;
	assign xmaj_hy   = 4'd0;
	assign we_hx_mid = 1'b0;
	assign we_hy_mid = 1'b0;
	assign we_hx_lo  = r_we_hx_lo;
	assign we_hx_hi  = r_we_hx_hi;
	assign we_hy_lo  = r_we_hy_lo;
	assign we_hy_hi  = r_we_hy_hi;
	assign hx_isl_nx_l = r_hx_isl[0]; assign hx_isl_nx_h = r_hx_isl[1];
	assign hx_isl_pr_l = r_hx_isl[2]; assign hx_isl_pr_h = r_hx_isl[3];
	assign hx_isl_ng_l = r_hx_isl[4]; assign hx_isl_ng_h = r_hx_isl[5];
	assign hx_isl_c_l  = r_hx_isl[6]; assign hx_isl_c_h  = r_hx_isl[7];
	assign hy_isl_nx_l = r_hy_isl[0]; assign hy_isl_nx_h = r_hy_isl[1];
	assign hy_isl_pr_l = r_hy_isl[2]; assign hy_isl_pr_h = r_hy_isl[3];
	assign hy_isl_ng_l = r_hy_isl[4]; assign hy_isl_ng_h = r_hy_isl[5];
	assign hy_isl_c_l  = r_hy_isl[6]; assign hy_isl_c_h  = r_hy_isl[7];
	assign hx_ist_pr_l = r_is_tri_c[4];  assign hx_ist_pr_h = r_is_tri_c[5];
	assign hx_ist_ng_l = r_is_tri_c[21]; assign hx_ist_ng_h = r_is_tri_c[5];
	assign hx_ist_c4_l = r_is_tri_c[22]; assign hx_ist_c4_h = r_is_tri_c[5];
	assign hx_ist_c6_l = r_is_tri_c[23]; assign hx_ist_c6_h = r_is_tri_c[5];
	assign hy_ist_pr_l = r_is_tri_c[6];  assign hy_ist_pr_h = r_is_tri_c[7];
	assign hy_ist_ng_l = r_is_tri_c[24]; assign hy_ist_ng_h = r_is_tri_c[7];
	assign hy_ist_c3_l = r_is_tri_c[25]; assign hy_ist_c3_h = r_is_tri_c[7];
	assign hy_ist_c5_l = r_is_tri_c[26]; assign hy_ist_c5_h = r_is_tri_c[7];
	wire [23:0] hx_next = {(hx_isl_nx_h && !xmaj_cmp_sl[0]) ? half_line_w_x0[23:12] : (hx_isl_nx_h ? 12'd0 : half_point_s[23:12]),
	                       (hx_isl_nx_l && !xmaj_cmp_sl[0]) ? half_line_w_x0[11:0]  : (hx_isl_nx_l ? 12'd0 : half_point_s[11:0])};
	wire [23:0] hy_next = {(hy_isl_nx_h &&  xmaj_cmp_sl[2]) ? half_line_w_y0[23:12] : (hy_isl_nx_h ? 12'd0 : half_point_s[23:12]),
	                       (hy_isl_nx_l &&  xmaj_cmp_sl[2]) ? half_line_w_y0[11:0]  : (hy_isl_nx_l ? 12'd0 : half_point_s[11:0])};

	wire [11:0] hx_pre_lo = hx_ist_pr_l ? 12'd0   : {r_hx_isl[14] ? half_line_w_x0[11:6] : half_point_s[11:6], r_hx_isl[2] ? half_line_w_x0[5:0] : half_point_s[5:0]};
	wire [11:0] hx_pre_hi = hx_ist_pr_h ? 12'd0   : (hx_isl_pr_h ? half_line_w_x0[23:12] : half_point_s[23:12]);
	wire [11:0] hx_neg_lo = hx_ist_ng_l ? 12'hFFF : ~{r_hx_isl[15] ? half_line_w_x0[11:6] : half_point_s[11:6], r_hx_isl[4] ? half_line_w_x0[5:0] : half_point_s[5:0]};
	wire [11:0] hx_neg_hi = hx_ist_ng_h ? 12'hFFF : ~(hx_isl_ng_h ? half_line_w_x0[23:12] : half_point_s[23:12]);
	wire [11:0] hx_c4_lo  = hx_ist_c4_l ? 12'd0 : (r_is_line_c[5] ? ~half_line_w_x1[11:0]  : half_point_s[11:0]);
	wire [11:0] hx_c4_hi  = hx_ist_c4_h ? 12'd0 : (r_is_line_c[6] ? ~half_line_w_x1[23:12] : half_point_s[23:12]);
	wire [11:0] hx_c6_lo  = hx_ist_c6_l ? 12'd0 : {{6{r_is_pt_c[13]}} & ~half_point_s[11:6] | {6{~r_is_pt_c[13]}} & half_line_w_x1[11:6],
	                                               {6{r_is_pt_c[9]}}  & ~half_point_s[5:0]  | {6{~r_is_pt_c[9]}}  & half_line_w_x1[5:0]};
	wire [11:0] hx_c6_hi  = hx_ist_c6_h ? 12'd0 : (r_is_pt_c[10]   ? ~half_point_s[23:12] : half_line_w_x1[23:12]);

	wire [11:0] hy_pre_lo = hy_ist_pr_l ? 12'd0   : {r_hy_isl[14] ? half_line_w_y0[11:6] : half_point_s[11:6], r_hy_isl[2] ? half_line_w_y0[5:0] : half_point_s[5:0]};
	wire [11:0] hy_pre_hi = hy_ist_pr_h ? 12'd0   : (hy_isl_pr_h ? half_line_w_y0[23:12] : half_point_s[23:12]);
	wire [11:0] hy_neg_lo = hy_ist_ng_l ? 12'hFFF : ~{r_hy_isl[15] ? half_line_w_y0[11:6] : half_point_s[11:6], r_hy_isl[4] ? half_line_w_y0[5:0] : half_point_s[5:0]};
	wire [11:0] hy_neg_hi = hy_ist_ng_h ? 12'hFFF : ~(hy_isl_ng_h ? half_line_w_y0[23:12] : half_point_s[23:12]);
	wire [11:0] hy_c3_lo  = hy_ist_c3_l ? 12'd0 : {{6{r_is_pt_c[14]}} & ~half_point_s[11:6] | {6{~r_is_pt_c[14]}} & half_line_w_y1[11:6],
	                                               {6{r_is_pt_c[11]}} & ~half_point_s[5:0]  | {6{~r_is_pt_c[11]}} & half_line_w_y1[5:0]};
	wire [11:0] hy_c3_hi  = hy_ist_c3_h ? 12'd0 : (r_is_pt_c[12]   ? ~half_point_s[23:12] : half_line_w_y1[23:12]);
	wire [11:0] hy_c5_lo  = hy_ist_c5_l ? 12'd0 : (r_is_line_c[7] ? ~half_line_w_y1[11:0]  : half_point_s[11:0]);
	wire [11:0] hy_c5_hi  = hy_ist_c5_h ? 12'd0 : (r_is_line_c[8] ? ~half_line_w_y1[23:12] : half_point_s[23:12]);

	always @(posedge clk or negedge rst_n_l2[0]) begin
		if (!rst_n_l2[0]) begin
			r_xmaj <= 1'b0;
		end else if (we_h_raw) begin
			r_xmaj <= xmaj;
		end
	end

	always @(posedge clk) begin
		if (we_hx_lo[0]) r_hx[11:0]       <= hx_next[11:0];
		if (we_hx_hi[0]) r_hx[23:12]      <= hx_next[23:12];
		if (we_hy_lo[0]) r_hy[11:0]       <= hy_next[11:0];
		if (we_hy_hi[0]) r_hy[23:12]      <= hy_next[23:12];
		if (we_hx_lo[1]) r_hx_g[11:0]     <= (r_hx_isl[10] && xmaj_cmp_sl[0]) ? 12'd0   : hx_pre_lo;
		if (we_hx_lo[2]) r_hx_g_neg[11:0] <= (r_hx_isl[11] && xmaj_cmp_sl[1]) ? 12'hFFF : hx_neg_lo;
		if (we_hx_lo[3]) r_hx_g_c4[11:0]  <= (hx_isl_c_l  && xmaj_cmp_sl[1]) ? (hx_ist_c4_l ? 12'd0 : (r_is_line_c[5] ? 12'hFFF : 12'd0)) : hx_c4_lo;
		if (we_hx_lo[4]) r_hx_g_c6[11:0]  <= (r_hx_isl[8] && xmaj_cmp_sl[0]) ? 12'd0   : hx_c6_lo;
		if (we_hx_hi[1]) r_hx_g[23:12]    <= (r_hx_isl[12] && xmaj_cmp_sl[0]) ? 12'd0   : hx_pre_hi;
		if (we_hx_hi[2]) r_hx_g_neg[23:12]<= (r_hx_isl[13] && xmaj_cmp_sl[1]) ? 12'hFFF : hx_neg_hi;
		if (we_hx_hi[3]) r_hx_g_c4[23:12] <= (hx_isl_c_h  && xmaj_cmp_sl[1]) ? (hx_ist_c4_h ? 12'd0 : (r_is_line_c[6] ? 12'hFFF : 12'd0)) : hx_c4_hi;
		if (we_hx_hi[4]) r_hx_g_c6[23:12] <= (r_hx_isl[9] && xmaj_cmp_sl[0]) ? 12'd0   : hx_c6_hi;
		if (we_hy_lo[1]) r_hy_g[11:0]     <= (r_hy_isl[10] && !xmaj_cmp_sl[2]) ? 12'd0   : hy_pre_lo;
		if (we_hy_lo[2]) r_hy_g_neg[11:0] <= (r_hy_isl[11] && !xmaj_cmp_sl[2]) ? 12'hFFF : hy_neg_lo;
		if (we_hy_lo[3]) r_hy_g_c3[11:0]  <= (hy_isl_c_l  && !xmaj_cmp_sl[3]) ? 12'd0   : hy_c3_lo;
		if (we_hy_lo[4]) r_hy_g_c5[11:0]  <= (r_hy_isl[8] && !xmaj_cmp_sl[3]) ? (hy_ist_c5_l ? 12'd0 : (r_is_line_c[7] ? 12'hFFF : 12'd0)) : hy_c5_lo;
		if (we_hy_hi[1]) r_hy_g[23:12]    <= (r_hy_isl[12] && !xmaj_cmp_sl[2]) ? 12'd0   : hy_pre_hi;
		if (we_hy_hi[2]) r_hy_g_neg[23:12]<= (r_hy_isl[13] && !xmaj_cmp_sl[2]) ? 12'hFFF : hy_neg_hi;
		if (we_hy_hi[3]) r_hy_g_c3[23:12] <= (hy_isl_c_h  && !xmaj_cmp_sl[3]) ? 12'd0   : hy_c3_hi;
		if (we_hy_hi[4]) r_hy_g_c5[23:12] <= (r_hy_isl[9] && !xmaj_cmp_sl[3]) ? (hy_ist_c5_h ? 12'd0 : (r_is_line_c[8] ? 12'hFFF : 12'd0)) : hy_c5_hi;
	end

	wire bx_empty_bo, by_empty_bo;
	function lt17_u;
		input [16:0] a, b;
		reg [7:0] lt2, eq2;
		reg [3:0] lt4, eq4;
		reg [1:0] lt8, eq8;
		reg lt16, eq16;
		integer i2;
		begin
			for (i2 = 0; i2 < 8; i2 = i2 + 1) begin
				lt2[i2] = (~a[2*i2+1] & b[2*i2+1]) | ((~a[2*i2+1] | b[2*i2+1]) & ~a[2*i2] & b[2*i2]);
				eq2[i2] = (a[2*i2+1] ~^ b[2*i2+1]) & (a[2*i2] ~^ b[2*i2]);
			end
			for (i2 = 0; i2 < 4; i2 = i2 + 1) begin
				lt4[i2] = lt2[2*i2+1] | (eq2[2*i2+1] & lt2[2*i2]);
				eq4[i2] = eq2[2*i2+1] & eq2[2*i2];
			end
			lt8[0] = lt4[1] | (eq4[1] & lt4[0]); eq8[0] = eq4[1] & eq4[0];
			lt8[1] = lt4[3] | (eq4[3] & lt4[2]); eq8[1] = eq4[3] & eq4[2];
			lt16   = lt8[1] | (eq8[1] & lt8[0]); eq16   = eq8[1] & eq8[0];
			lt17_u = (!a[16] & b[16]) | ((!a[16] | b[16]) & lt16);
		end
	endfunction
	assign bx_empty_bo = lt17_u(bx0[16:0], bx1[16:0]);
	assign by_empty_bo = lt17_u(by0[16:0], by1[16:0]);
	wire bx1_le_bx0 = !((bx0[17] != bx1[17]) ? bx0[17] : bx_empty_bo);
	wire by1_le_by0 = !((by0[17] != by1[17]) ? by0[17] : by_empty_bo);

	(* keep = "true", dont_touch = "true" *) reg empty_int;
	wire empty_w_a = (dd_nz == 3'b000) || (is_tri && cull[0] && (cull[2] ? ccw : !ccw)) ||
		(is_tri && cull[1] && !(cull[2] ? ccw : !ccw)) || bx1_le_bx0 || by1_le_by0;
	wire empty_w_b = (dd_nz == 3'b000) || (is_tri && cull[0] && (cull[2] ? ccw : !ccw)) ||
		(is_tri && cull[1] && !(cull[2] ? ccw : !ccw)) || bx1_le_bx0 || by1_le_by0;
	wire empty_w_c = (dd_nz == 3'b000) || (is_tri && cull[0] && (cull[2] ? ccw : !ccw)) ||
		(is_tri && cull[1] && !(cull[2] ? ccw : !ccw)) || bx1_le_bx0 || by1_le_by0;
	always @(posedge clk or negedge rst_n_l2[0]) begin
		if (!rst_n_l2[0]) begin
			front <= 1'b0;
			empty <= 1'b0;
			empty_int <= 1'b0;
		end else if (phase_oh_b[20]) begin
			front <= !is_tri || (cull[2] ? ccw : !ccw);
			empty <= empty_w_a;
			empty_int <= empty_w_a;
		end
	end

	/* Pre-register phase_30 value (dd/pdd) and we_ci on cycle 25..31 to cut dd/phase_oh -> r_ci (15 -> <= 9 cmos3) */
	reg [47:0] r_p30_val;
	reg r_p30_sgn, r_we_ci;
	always @(posedge clk or negedge rst_n_l2[0]) begin
		if (!rst_n_l2[0]) begin
			r_we_ci <= 1'b0;
		end else begin
			r_we_ci <= !start && run && (|phase_oh_b[31:25]);
		end
	end
	wire en_p30_lo  = r_en_p30_lo;
	wire en_p30_hi  = r_en_p30_hi;
	wire en_p30_top = r_en_p30_top;
	always @(posedge clk) begin
		if (en_p30_lo) begin
			r_p30_val[7:0]   <= r_is_tri_c[1]  ? dd[7:0]   : pdd[7:0];
			r_p30_val[15:8]  <= r_is_tri_c[2]  ? dd[15:8]  : pdd[15:8];
		end
		if (en_p30_hi) begin
			r_p30_val[23:16] <= r_is_tri_c[18] ? dd[23:16] : pdd[23:16];
			r_p30_val[31:24] <= r_is_tri_c[19] ? dd[31:24] : pdd[31:24];
		end
		if (en_p30_top) begin
			r_p30_val[35:32] <= r_is_tri_c[17] ? dd[35:32] : pdd[35:32];
			r_p30_val[39:36] <= r_is_tri_c[8]  ? dd[39:36] : pdd[39:36];
			r_p30_val[47:40] <= r_is_tri_c[20] ? dd[47:40] : pdd[47:40];
		end
		if (r_en_p30_top_b)
			r_p30_sgn        <= r_is_tri_c[16] ? dd[47]    : pdd[47];
	end

	wire [32:26] phc_ci_0, phc_ci_1, phc_ci_2, phc_ci_3;
	assign phc_ci_0 = r_phc_ci_0;
	assign phc_ci_1 = r_phc_ci_1;
	assign phc_ci_2 = r_phc_ci_2;
	assign phc_ci_3 = r_phc_ci_3;

	wire [47:0] ci_g0, ci_g1, ci_g2, ci_g3;
	assign ci_g0[15:0]  = ({16{phc_ci_0[26]}} & pdx1_ext[15:0])   | ({16{phc_ci_0[27]}} & pdy1_ext[15:0]);
	assign ci_g0[31:16] = ({16{phc_ci_1[26]}} & pdx1_ext[31:16])  | ({16{phc_ci_1[27]}} & pdy1_ext[31:16]);
	assign ci_g0[47:32] = ({16{phc_ci_2[26]}} & pdx1_ext[47:32])  | ({16{phc_ci_2[27]}} & pdy1_ext[47:32]);
	assign ci_g1[15:0]  = ({16{phc_ci_0[28]}} & pdx2_ext[15:0])   | ({16{phc_ci_0[29]}} & pdy2_ext[15:0]);
	assign ci_g1[31:16] = ({16{phc_ci_1[28]}} & pdx2_ext[31:16])  | ({16{phc_ci_1[29]}} & pdy2_ext[31:16]);
	assign ci_g1[47:32] = ({16{phc_ci_2[28]}} & pdx2_ext[47:32])  | ({16{phc_ci_2[29]}} & pdy2_ext[47:32]);
	assign ci_g2[15:0]  = ({16{phc_ci_0[30]}} & r_p30_val[15:0])  | ({16{phc_ci_0[31]}} & r_cox_d[15:0]);
	assign ci_g2[31:16] = ({16{phc_ci_1[30]}} & r_p30_val[31:16]) | ({16{phc_ci_1[31]}} & r_cox_d[31:16]);
	assign ci_g2[47:32] = ({16{phc_ci_2[30]}} & r_p30_val[47:32]) | ({16{phc_ci_2[31]}} & r_cox_d[47:32]);
	assign ci_g3[15:0]  =  {16{phc_ci_0[32]}} & r_coy_d[15:0];
	assign ci_g3[31:16] =  {16{phc_ci_1[32]}} & r_coy_d[31:16];
	assign ci_g3[47:32] =  {16{phc_ci_2[32]}} & r_coy_d[47:32];
	wire [47:0] ci_next = (ci_g0 | ci_g1) | (ci_g2 | ci_g3);
	wire [4:0] ci_sh_next = phc_ci_3[30] ? 5'd16 : 5'd8;
	wire ci_sgn_g0 = (phc_ci_3[26] & pdx1[23])    | (phc_ci_3[27] & pdy1[23]);
	wire ci_sgn_g1 = (phc_ci_3[28] & pdx2[23])    | (phc_ci_3[29] & pdy2[23]);
	wire ci_sgn_g2 = (phc_ci_3[30] & r_p30_sgn)   | (phc_ci_3[31] & r_cox_d[47]);
	wire ci_sgn_g3 =  phc_ci_3[32] & r_coy_d[47];
	wire ci_sgn_next = (ci_sgn_g0 | ci_sgn_g1) | (ci_sgn_g2 | ci_sgn_g3);

	wire we_ci_s0a, we_ci_s0b, we_ci_s1a, we_ci_s1b, we_ci_s2a, we_ci_s2b, we_ci_ctrl;
	assign we_ci_s0a  = r_we_ci_b[0];
	assign we_ci_s0b  = r_we_ci_b[1];
	assign we_ci_s1a  = r_we_ci_b[2];
	assign we_ci_s1b  = r_we_ci_b[3];
	assign we_ci_s2a  = r_we_ci_b[4];
	assign we_ci_s2b  = r_we_ci_b[5];
	assign we_ci_ctrl = r_we_ci_b[6];

	always @(posedge clk) begin
		if (we_ci_s0a) r_ci[7:0]   <= ci_next[7:0];
		if (we_ci_s0b) r_ci[15:8]  <= ci_next[15:8];
		if (we_ci_s1a) r_ci[23:16] <= ci_next[23:16];
		if (we_ci_s1b) r_ci[31:24] <= ci_next[31:24];
		if (we_ci_s2a) r_ci[39:32] <= ci_next[39:32];
		if (we_ci_s2b) r_ci[47:40] <= ci_next[47:40];
		if (we_ci_ctrl) begin
			r_ci_sh  <= ci_sh_next;
			r_ci_sgn <= ci_sgn_next;
			r_ci_sgn_b <= {6{ci_sgn_next}};
		end
	end

	always @(posedge clk or negedge rst_n_l2[2]) begin
		if (!rst_n_l2[2]) begin
			r_we <= 1'b0;
			r_cs <= 1'b0;
			r_csh <= 5'd0;
			cs <= 1'b0;
			clz <= 6'd0;
		end else begin
			r_we <= 1'b0;
			if (r_ph_33_27) begin
				r_cs <= r_ci_sgn;
				r_csh <= r_ci_sh;
			end
			if (r_ph_34_28_c[3]) begin
				cs <= r_cs;
				clz <= cl;
			end
			if (r_ph_36_30) begin
				r_we <= 1'b1;
			end
		end
	end

	always @(posedge clk or negedge rst_n_l2[3]) begin
		if (!rst_n_l2[3]) begin
			r_clz_hi_oh_a <= 6'd1;
			r_clz_lo_oh_a <= 4'd1;
			r_clz0_a <= 1'b0;
			csh <= 5'd0;
		end else begin
			if (r_ph_34_28_c[3]) csh <= r_csh;
			if (r_ph_34_28_c[0]) begin
				r_clz_hi_oh_a <= (|cabs_nz[5:0]) ? {cabs_nz == 6'b000001, ~cabs_nz[5]&~cabs_nz[4]&~cabs_nz[3]&~cabs_nz[2]&cabs_nz[1], ~cabs_nz[5]&~cabs_nz[4]&~cabs_nz[3]&cabs_nz[2], ~cabs_nz[5]&~cabs_nz[4]&cabs_nz[3], ~cabs_nz[5]&cabs_nz[4], cabs_nz[5]} : 6'd0;
				r_clz_lo_oh_a <= {(cl[2:1] == 2'd3), (cl[2:1] == 2'd2), (cl[2:1] == 2'd1), (cl[2:1] == 2'd0)};
				r_clz0_a <= cl[0];
			end
		end
	end

	always @(posedge clk or negedge rst_n_l2[4]) begin
		if (!rst_n_l2[4]) begin
			r_clz_hi_oh_b <= 6'd1;
			r_clz_lo_oh_b <= 4'd1;
			r_clz0_b <= 1'b0;
		end else if (r_ph_34_28_c[1]) begin
			r_clz_hi_oh_b <= (|cabs_nz[5:0]) ? {cabs_nz == 6'b000001, ~cabs_nz[5]&~cabs_nz[4]&~cabs_nz[3]&~cabs_nz[2]&cabs_nz[1], ~cabs_nz[5]&~cabs_nz[4]&~cabs_nz[3]&cabs_nz[2], ~cabs_nz[5]&~cabs_nz[4]&cabs_nz[3], ~cabs_nz[5]&cabs_nz[4], cabs_nz[5]} : 6'd0;
			r_clz_lo_oh_b <= {(cl[2:1] == 2'd3), (cl[2:1] == 2'd2), (cl[2:1] == 2'd1), (cl[2:1] == 2'd0)};
			r_clz0_b <= cl[0];
		end
	end

	always @(posedge clk or negedge rst_n_l2[20]) begin
		if (!rst_n_l2[20]) begin
			r_clz_hi_oh_c <= 6'd1;
			r_clz_lo_oh_c <= 4'd1;
			r_clz0_c <= 1'b0;
		end else if (r_ph_34_28_c[2]) begin
			r_clz_hi_oh_c <= (|cabs_nz[5:0]) ? {cabs_nz == 6'b000001, ~cabs_nz[5]&~cabs_nz[4]&~cabs_nz[3]&~cabs_nz[2]&cabs_nz[1], ~cabs_nz[5]&~cabs_nz[4]&~cabs_nz[3]&cabs_nz[2], ~cabs_nz[5]&~cabs_nz[4]&cabs_nz[3], ~cabs_nz[5]&cabs_nz[4], cabs_nz[5]} : 6'd0;
			r_clz_lo_oh_c <= {(cl[2:1] == 2'd3), (cl[2:1] == 2'd2), (cl[2:1] == 2'd1), (cl[2:1] == 2'd0)};
			r_clz0_c <= cl[0];
		end
	end

	always @(posedge clk or negedge rst_n_l2[21]) begin
		if (!rst_n_l2[21]) begin
			r_cs2 <= 1'b0;
			r_czs <= 9'd0;
			r_ca_zero <= 1'b1;
			r_ca_zero_lo <= 1'b1;
			r_ca_zero_hi <= 1'b1;
		end else if (r_ph_35_29) begin
			r_cs2 <= cs;
			r_czs <= czs;
			r_ca_zero <= (r_cabs_nz == 4'b0000);
			r_ca_zero_lo <= (r_cabs_nz == 4'b0000);
			r_ca_zero_hi <= (r_cabs_nz == 4'b0000);
		end
	end

	always @(posedge clk or negedge rst_n_l2[0]) begin
		if (!rst_n_l2[0])
			r_wa <= 7'd0;
		else if (r_ph_36_30)
			r_wa <= wa_n;
	end


	wire s1_snap_ge_141 = snap_exp_ovf[7] && ((snap_exp_ovf[6:4] != 3'd0) || (snap_exp_ovf[3:0] >= 4'd13));
	wire s1_snap_eq_140 = snap_exp_ovf[7] && (snap_exp_ovf[6:4] == 3'd0) && (snap_exp_ovf[3:0] == 4'd12);
	wire s1_snap_mant_h = (&snap_mant[22:17]) && (&snap_mant[16:11]) && (&snap_mant[10:6]) && (&snap_mant[5:1]);
	wire s1_snap_ovf_w  = s1_snap_ge_141 || (s1_snap_eq_140 && s1_snap_mant_h);
	wire s1_snap_lt_118 = !snap_exp_ovf[7] && ((snap_exp_ovf[6:4] != 3'd7) || (snap_exp_ovf[3:0] < 4'd6));
	wire s1_snap_mant_nz = (|snap_mant[22:17]) || (|snap_mant[16:11]) || (|snap_mant[10:5]) || (|snap_mant[4:0]);
	wire s1_snap_zout_w = ((&snap_exp_ovf) && s1_snap_mant_nz) || s1_snap_lt_118;

	wire [15:0] start_leaf = {16{start}};
	wire [15:0] run_leaf   = {16{run}};

	/* ASIC phase_oh: single-FF start capture; [36:1] shift cleanly since drained at done */
	always @(posedge clk or negedge rst_n_l2[5]) begin
		if (!rst_n_l2[5]) phase_oh[11:0] <= 12'd0;
		else begin phase_oh[0] <= start; phase_oh[11:1] <= phase_oh[10:0]; end
	end
	always @(posedge clk or negedge rst_n_l2[6]) begin
		if (!rst_n_l2[6]) phase_oh[23:12] <= 12'd0;
		else begin phase_oh[21:12] <= phase_oh[20:11]; phase_oh[22] <= !empty_int && phase_oh[21]; phase_oh[23] <= phase_oh[22]; end
	end
	always @(posedge clk or negedge rst_n_l2[7]) begin
		if (!rst_n_l2[7]) phase_oh[36:24] <= 13'd0;
		else phase_oh[36:24] <= phase_oh[35:23];
	end

	always @(posedge clk or negedge rst_n_l2[8]) begin
		if (!rst_n_l2[8]) phase_oh_b[11:0] <= 12'd0;
		else begin phase_oh_b[0] <= start; phase_oh_b[11:1] <= phase_oh_b[10:0]; end
	end
	always @(posedge clk or negedge rst_n_l2[9]) begin
		if (!rst_n_l2[9]) phase_oh_b[23:12] <= 12'd0;
		else begin phase_oh_b[21:12] <= phase_oh_b[20:11]; phase_oh_b[22] <= !empty_int && phase_oh_b[21]; phase_oh_b[23] <= phase_oh_b[22]; end
	end
	always @(posedge clk or negedge rst_n_l2[10]) begin
		if (!rst_n_l2[10]) phase_oh_b[36:24] <= 13'd0;
		else phase_oh_b[36:24] <= phase_oh_b[35:23];
	end

	always @(posedge clk or negedge rst_n_l2[11]) begin
		if (!rst_n_l2[11]) phase_oh_c[11:0] <= 12'd0;
		else begin phase_oh_c[0] <= start; phase_oh_c[11:1] <= phase_oh_c[10:0]; end
	end
	always @(posedge clk or negedge rst_n_l2[12]) begin
		if (!rst_n_l2[12]) phase_oh_c[23:12] <= 12'd0;
		else begin phase_oh_c[21:12] <= phase_oh_c[20:11]; phase_oh_c[22] <= !empty_int && phase_oh_c[21]; phase_oh_c[23] <= phase_oh_c[22]; end
	end
	always @(posedge clk or negedge rst_n_l2[13]) begin
		if (!rst_n_l2[13]) phase_oh_c[36:24] <= 13'd0;
		else phase_oh_c[36:24] <= phase_oh_c[35:23];
	end

	always @(posedge clk or negedge rst_n_l2[14]) begin
		if (!rst_n_l2[14]) phase_oh_d[11:0] <= 12'd0;
		else begin phase_oh_d[0] <= start; phase_oh_d[11:1] <= phase_oh_d[10:0]; end
	end
	always @(posedge clk or negedge rst_n_l2[15]) begin
		if (!rst_n_l2[15]) phase_oh_d[23:12] <= 12'd0;
		else begin phase_oh_d[21:12] <= phase_oh_d[20:11]; phase_oh_d[22] <= !empty_int && phase_oh_d[21]; phase_oh_d[23] <= phase_oh_d[22]; end
	end
	always @(posedge clk or negedge rst_n_l2[16]) begin
		if (!rst_n_l2[16]) phase_oh_d[36:24] <= 13'd0;
		else phase_oh_d[36:24] <= phase_oh_d[35:23];
	end

	always @(posedge clk or negedge rst_n_l2[17]) begin
		if (!rst_n_l2[17]) phase_oh_e[11:0] <= 12'd0;
		else begin phase_oh_e[0] <= start; phase_oh_e[11:1] <= phase_oh_e[10:0]; end
	end
	always @(posedge clk or negedge rst_n_l2[18]) begin
		if (!rst_n_l2[18]) phase_oh_e[23:12] <= 12'd0;
		else begin phase_oh_e[21:12] <= phase_oh_e[20:11]; phase_oh_e[22] <= !empty_int && phase_oh_e[21]; phase_oh_e[23] <= phase_oh_e[22]; end
	end
	always @(posedge clk or negedge rst_n_l2[19]) begin
		if (!rst_n_l2[19]) phase_oh_e[36:24] <= 13'd0;
		else phase_oh_e[36:24] <= phase_oh_e[35:23];
	end

	wire mode_tri_w  = md[1] || md[3];
	wire mode_line_w = !(md[1] || md[3]) && (md[1:0] == 2'd1);
	wire mode_pt_w   = !(md[1] || md[3]) && (md[1:0] != 2'd1);

	/* Registered 1-cycle lookahead enables / control FFs (zero run/rst_n fanout; phase_oh == 0 drains naturally) */
	integer ak;
	always @(posedge clk) begin
		for (ak = 0; ak < 10; ak = ak + 1) begin : g_svwe_set
			r_sv_we[2 * ak]     <= ((ak < 5) ? r_rsv2[0] : r_rsv2[1]) && (r_snap_tsn2 == ak[3:0]);
			r_sv_we[2 * ak + 1] <= ((ak < 5) ? r_rsv2[0] : r_rsv2[1]) && (r_snap_tsn2 == ak[3:0]);
		end
		r_we_c[9:0]       <= {10{phase_oh[10]}};
		r_we_c[15:10]     <= {6{phase_oh_b[10]}};
		r_we_c_cmp1[3:0]  <= {4{phase_oh_b[10]}};
		r_we_c_cmp1[13:4] <= {10{phase_oh_c[10]}};
		r_we_c_cmp1[15:14]<= {2{phase_oh_d[10]}};
		r_we_c_cmp2[7:0]  <= {8{phase_oh_d[10]}};
		r_we_c_cmp2[15:8] <= {8{phase_oh_e[10]}};
		r_mp_dx1     <= {4{phase_oh_b[13]}};
		r_mp_dx2     <= {4{phase_oh_b[14]}};
		r_mp_ea0     <= {4{phase_oh_b[20]}};
		r_mp_eb0     <= {4{phase_oh_b[21]}};
		r_mp_ea1     <= {4{phase_oh_b[22]}};
		r_mp_eb1     <= {4{phase_oh_b[23]}};
		r_mp_ea2     <= {4{phase_oh_b[24]}};
		r_mp_eb2     <= {4{phase_oh_b[25]}};
		r_we_snap    <= {6{r_ph_10_1[4]}};
		r_we_c1      <= phase_oh[0];
		r_we_c2[0]   <= phase_oh[1];
		r_we_c2[1]   <= phase_oh[2];
		r_we_c2[2]   <= phase_oh[3];
		r_we_c2[3]   <= phase_oh[4];
		r_we_c2[4]   <= phase_oh[5];
		r_we_c2[5]   <= phase_oh[6];
		r_we_c2[6]   <= phase_oh_d[1];
		r_we_c2[7]   <= phase_oh_d[4];
		r_wc6_x      <= {2{phase_oh[7]}};
		r_wc6_y      <= {2{phase_oh[7]}};
		r_wc7_x      <= {10{phase_oh_b[8]}};
		r_wc7_y      <= {10{phase_oh_c[8]}};
		r_wc9_cna[7:0]  <= {8{phase_oh_d[9]}};
		r_wc9_cna[15:8] <= {8{phase_oh_e[9]}};
		r_wc10[11:0]  <= {12{phase_oh[11]}};
		r_wc10[23:12] <= {12{phase_oh_b[11]}};
		r_wc10[35:24] <= {12{phase_oh_c[11]}};
		r_wc10[47:36] <= {12{phase_oh_d[11]}};
		r_wc10_f     <= {12{phase_oh_e[11]}};
		r_wc11[11:0] <= {12{phase_oh[12]}};
		r_wc11[19:12]<= {8{phase_oh_b[12]}};
		r_we_c11_win   <= phase_oh_b[12];
		r_we_c11_win_b <= phase_oh_e[12];
		r_we_c11_win_c <= phase_oh_e[12];
		r_wl11[3:0]  <= {4{phase_oh_b[12]}};
		r_wl11[11:4] <= {8{phase_oh_c[12]}};
		r_we_pdd[3:0]<= {4{phase_oh_c[12]}};
		r_we_pdd[7:4]<= {4{phase_oh_d[12]}};
		r_wc12       <= {{6{phase_oh_e[13]}}, {6{phase_oh_d[13]}}, {6{phase_oh_b[13]}}};
		r_wc12_c     <= {9{phase_oh[13]}};
		r_wc12_d     <= {6{phase_oh_c[13]}};
		r_wc13       <= {{4{phase_oh_e[14]}}, {4{phase_oh_d[14]}}, {4{phase_oh_b[14]}}};
		r_wbx        <= {{4{phase_oh_e[15] || (phase_oh_e[20] && empty_w_c)}},
		                 {4{phase_oh_d[15] || (phase_oh_d[20] && empty_w_b)}},
		                 {4{phase_oh[15]   || (phase_oh[20]   && empty_w_a)}}};
		r_sc14       <= {{4{phase_oh_e[15]}}, {4{phase_oh_d[15]}}, {4{phase_oh_c[15]}}};
		r_wdx1dy2    <= {4{phase_oh_b[17]}};
		r_wdd        <= {14{phase_oh_d[18]}};
		r_wdd_d      <= {10{phase_oh_e[18]}};
		r_wcox       <= {phase_oh_d[20], {3{phase_oh_b[19]}}};
		r_wcoy       <= {phase_oh_d[21], {3{phase_oh_c[20]}}};
		r_wacc       <= {4{phase_oh_d[24] || phase_oh_d[26] || phase_oh_d[28]}};
		r_wcabs      <= {4{|phase_oh_b[32:26]}};
		r_wca        <= {4{|phase_oh_d[33:27]}};
		r_wcn        <= {4{|phase_oh_e[34:28]}};
		r_wea        <= {6{phase_oh[19] || (phase_oh[20] && empty_w_a)}};
		r_web        <= {6{phase_oh_c[19] || (phase_oh_c[20] && empty_w_b)}};
		r_sc16a      <= {6{phase_oh_d[19]}};
		r_sc16b      <= {6{phase_oh_e[19]}};
		r_wox        <= {6{phase_oh_b[19]}};
		r_woy        <= {6{phase_oh_c[19]}};
		r_emp_ee     <= {9{phase_oh_c[20] && empty_w_b}};
		r_wee[2:0]   <= {3{(phase_oh_e[20] && empty_w_c) || phase_oh_e[26]}};
		r_wee[5:3]   <= {3{(phase_oh_e[20] && empty_w_c) || phase_oh_e[28]}};
		r_wee[8:6]   <= {3{(phase_oh_e[20] && empty_w_c) || phase_oh_e[30]}};
		r_we_wd_lo   <= |phase_oh_b[35:29];
		r_we_wd_hi   <= |phase_oh_b[35:29];
		r_we_hx_lo   <= {5{phase_oh[9]}};
		r_we_hx_hi   <= {5{phase_oh_c[9]}};
		r_we_hy_lo   <= {5{phase_oh_d[9]}};
		r_we_hy_hi   <= {5{phase_oh_e[9]}};
		r_we_ci_b    <= {7{|phase_oh_b[31:25]}};
		r_phc_ci_0   <= phase_oh[31:25];
		r_phc_ci_1   <= phase_oh_b[31:25];
		r_phc_ci_2   <= phase_oh_c[31:25];
		r_phc_ci_3   <= phase_oh_d[31:25];
		r_ph_10_1[3:0] <= {4{|phase_oh_d[9:0]}};
		r_ph_10_1[6:4] <= {3{|phase_oh_e[9:0]}};
		r_ph21_tl    <= phase_oh_d[20];
		r_ph36_done  <= phase_oh_e[35];
		r_en_p30_lo    <= phase_oh_c[28];
		r_en_p30_hi    <= phase_oh_c[28];
		r_en_p30_top   <= phase_oh_d[28];
		r_en_p30_top_b <= phase_oh_e[28];
		r_ph_34_28_c <= {|phase_oh[33:27], |phase_oh_c[33:27], |phase_oh_d[33:27], |phase_oh_e[33:27]};
		r_ph_33_27   <= |phase_oh_d[32:26];
		r_ph_35_29   <= |phase_oh_e[34:28];
		r_ph_36_30   <= |phase_oh_e[35:29];
		if (phase_oh_b[0]) begin
			r_ph0_tri  <= {8{mode_tri_w}};
		end
		if (phase_oh_d[0]) begin
			r_ph0_line <= {8{mode_line_w}};
			r_ph0_pt   <= mode_pt_w;
		end
		for (ak = 0; ak < 8; ak = ak + 1) begin : g_tric_sync
			r_is_tri_c[8 * ak +: 8] <= {8{r_ph0_tri[ak]}};
		end
		for (ak = 0; ak < 6; ak = ak + 1) begin : g_lnc_sync
			r_is_line_c[8 * ak +: 8] <= {8{r_ph0_line[ak]}};
		end
		r_is_pt_c    <= {16{r_ph0_pt}};
		r_is_tri_cn  <= {{6{r_ph0_tri[1]}}, {6{r_ph0_tri[0]}}};
		r_is_line_cn <= {{9{r_ph0_line[7]}}, {9{r_ph0_line[6]}}};
		r_is_pt_cn   <= {9{r_ph0_pt}};
		if (phase_oh_b[5]) begin
			r_w1x_b0 <= {2{w1}}; r_w1x_b1 <= {2{w1}};
		end
		if (phase_oh_d[5]) begin
			r_w1y_b0 <= {2{w1}}; r_w1y_b1 <= {2{w1}};
		end
		if (phase_oh_c[5]) begin
			r_w2x_b0 <= {2{w2}}; r_w2x_b1 <= {2{w2}};
		end
		if (phase_oh_e[5]) begin
			r_w2y_b0 <= {2{w2}}; r_w2y_b1 <= {2{w2}};
		end
		if (phase_oh_d[7]) r_hx_isl[7:0]  <= {8{r_is_line_c[1]}};
		if (phase_oh_b[7]) r_hx_isl[15:8] <= {8{r_is_line_c[45]}};
		if (phase_oh_e[7]) r_hy_isl[7:0]  <= {8{r_is_line_c[2]}};
		if (phase_oh_c[7]) r_hy_isl[15:8] <= {8{r_is_line_c[46]}};
		if (phase_oh_d[12]) r_is_ln_pdd <= {8{is_line}};
		if (phase_oh_e[12]) r_xmaj_pdd  <= {8{r_xmaj}};
	end

	always @(posedge clk or negedge rst_n_l2[1]) begin
		if (!rst_n_l2[1]) begin
			done <= 1'b0;
			run <= 1'b0;
			r_scis_en <= 1'b0;
			md <= 4'd0;
			r_ra <= 7'd0;
			tl[0] <= 1'b0;
			tl[1] <= 1'b0;
			tl[2] <= 1'b0;
		end else begin
			done <= 1'b0;
			if (start) begin
				run <= 1'b1;
				md <= mode;
			end else if ((r_ph21_tl && empty) || r_ph36_done) begin
				run <= 1'b0;
				done <= 1'b1;
			end
			if (start || (|phase_oh_c[8:0])) r_ra <= start ? 7'd31 : rrv;
			if (phase_oh[0]) r_scis_en <= (smax != 32'd0);
			if (r_ph21_tl) begin
				for (ak = 0; ak < 3; ak = ak + 1) begin : g_tl_s
					tl[ak] <= (!eA[ak][23] && ((|eA[ak][22:16]) | (|eA[ak][15:8]) | (|eA[ak][7:0]))) ||
					          (!(|eA[ak][23:16]) && !(|eA[ak][15:8]) && !(|eA[ak][7:0]) &&
					           !eB[ak][23] && ((|eB[ak][22:16]) | (|eB[ak][15:8]) | (|eB[ak][7:0])));
				end
			end
		end
	end

	always @(posedge clk) begin
		r_snap_v1 <= r_ph_10_1[4];
		r_rsv1    <= {2{r_ph_10_1[4]}};
		r_snap_v2 <= r_rsv1[0];
		r_rsv2    <= {6{r_rsv1[0]}};
		r_snap_v  <= r_rsv2[2];
		if (r_ph_10_1[0]) r_rd_snap[7:0]   <= r_rd[7:0];
		if (r_ph_10_1[1]) r_rd_snap[15:8]  <= r_rd[15:8];
		if (r_ph_10_1[2]) r_rd_snap[23:16] <= r_rd[23:16];
		if (r_ph_10_1[3]) r_rd_snap[31:24] <= r_rd[31:24];
		if (r_ph_10_1[5]) r_rd_snap_e1     <= r_rd[30:23];
		if (r_ph_10_1[6]) begin
			r_rd_snap_e2 <= r_rd[30:23];
			r_rd_snap_e3 <= r_rd[30:23];
		end
		r_snap_tsn1 <= tsn;
		if (r_rsv1[1]) begin
			r_snap_sign1     <= r_rd_snap[31];
			r_snap_sign1_lo  <= r_rd_snap[31];
			r_snap_sign1_hi  <= r_rd_snap[31];
			r_snap_ovf1      <= s1_snap_ovf_w;
			r_snap_zero_out1 <= s1_snap_zout_w;
			r_snap_tsn2      <= r_snap_tsn1;
		end
		if (r_rsv2[3]) r_s2_base[7:0]   <= s2_base[7:0];
		if (r_rsv2[4]) r_s2_base[15:8]  <= s2_base[15:8];
		if (r_rsv2[5]) r_s2_base[23:16] <= s2_base[23:16];
		if (r_rsv2[2]) begin
			r_s2_cin      <= s2_cin;
			r_s2_sign     <= {2{r_snap_sign1}};
			r_s2_ovf      <= {2{r_snap_ovf1}};
			r_s2_zero_out <= {2{r_snap_zero_out1}};
			r_snap_tsn    <= r_snap_tsn2;
		end
	end
	genvar g;
	generate
	for (g = 0; g < 3; g = g + 1) begin : g_edge
		assign edges[96 * g +: 96] = {eE[g], eB[g], eA[g]};
	end
	endgenerate
	assign bbox = {by1[15:0], bx1[15:0], by0[15:0], bx0[15:0]};

	wire unused_ok = &{1'b0, carry_unused, cmp_d_unused, ce_e[2:1], win_cmp_unused, ek,
		acc[49:48], ce0[8], ce1[8], bx0[17:16], by0[17:16], bx1[17:16],
		by1[17:16], adx[23], ady[23], q0x[7:0], q1x[7:0],
		q2x[7:0], q3x[7:0], q0y[7:0], q1y[7:0], q2y[7:0], q3y[7:0], s6[7:0], s7[7:0],
		s8[7:0], s9[7:0], line_width[0], eff_point_s[0], unused_edge_exts
		, unused_r_mp_b
	};
endmodule

`default_nettype wire
