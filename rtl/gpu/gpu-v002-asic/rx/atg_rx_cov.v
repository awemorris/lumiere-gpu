/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_cov: the sample offsets of atg_rx_scan's multisampling (docs/
 * ghci.md section 12.11).  At the triangle's load (i_load, the edges' A
 * and B in 15.8 subpixel steps) it makes, per edge, P = 32 A + 96 B and
 * Q = 96 A - 32 B: the edge's change from the pixel centre to the
 * standard sample locations (offsets (-32, -96), (96, -32), (-96, 32),
 * (32, 96) subpixels) are -P, +Q, -Q, +P for samples 0..3.  The next cycle
 * o_lowm holds, per edge, the bits below the top bit of |P| | |Q|, set: a
 * value v < -(o_lowm + 1) is further outside than any sample reaches.
 *
 * es, the edges at the quad plus a sample's offset: i_start loads sample
 * 0's (i_ec - P), i_step with i_sc = s the next sample's (i_ec + the
 * offset of s + 1).  o_eb = es while i_samp, else i_ec (the lanes' adders
 * of atg_rx_scan take o_eb).  Values referenced: Vulkan specification,
 * Multisampling, standard sample locations (VK_SAMPLE_COUNT_4_BIT).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx_cov_asic (
	input wire clk,
	input wire rst_n,
	input wire [5:0] i_load_v,
	input wire [143:0] i_ab,	/* edge e: {B, A} (24 bits each) at bits 48 e */
	input wire [143:0] i_ec,	/* the edges at the quad, 48 bits each */
	input wire [11:0] i_start_v,
	input wire [11:0] i_step_v,
	input wire [23:0] i_sc_v,
	input wire [23:0] i_samp_v,
	input wire i_ms2,
	output wire [143:0] o_eb,
	output reg [143:0] o_lowm,
	output wire [143:0] o_op,
	output wire [143:0] o_oq,
	output wire [143:0] o_op_b,
	output wire [143:0] o_oq_b
);
	(* MAX_FANOUT = 16 *) reg signed [47:0] op [0:2];
	(* MAX_FANOUT = 16 *) reg signed [47:0] oq [0:2];
	(* keep = "true", dont_touch = "true" *) reg signed [47:0] op_b [0:2];
	(* keep = "true", dont_touch = "true" *) reg signed [47:0] oq_b [0:2];
	(* MAX_FANOUT = 16 *) reg signed [47:0] es [0:2];

	wire [2:0] i_load_edge = i_load_v[2:0];
	wire i_load_rl = i_load_v[0];


	wire [5:0] w_load_op [0:2];
	wire [5:0] w_load_oq [0:2];
	wire [5:0] w_load_op_b [0:2];
	wire [5:0] w_load_oq_b [0:2];
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] rst_n_l1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [8:0] rst_n_l2;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rst_n_l1 <= 3'd0;
		else
			rst_n_l1 <= 3'h7;
	end
	genvar gr_c;
	generate
		for (gr_c = 0; gr_c < 3; gr_c = gr_c + 1) begin : g_cov_rst_l2
			always @(posedge clk or negedge rst_n_l1[gr_c]) begin
				if (!rst_n_l1[gr_c])
					rst_n_l2[3*gr_c +: 3] <= 3'd0;
				else
					rst_n_l2[3*gr_c +: 3] <= 3'h7;
			end
		end
	endgenerate

	genvar gg, gsl;
	generate
		for (gg = 0; gg < 3; gg = gg + 1) begin : g_ld_buf
			for (gsl = 0; gsl < 6; gsl = gsl + 1) begin : g_ld_s
				(* keep = "true", dont_touch = "true" *) reg r_ld_op_s, r_ld_oq_s;
				(* keep = "true", dont_touch = "true" *) reg r_ld_op_sb, r_ld_oq_sb;
				wire ld_rst_n = rst_n_l2[3*gg + (gsl / 2)];
				always @(posedge clk or negedge ld_rst_n) begin
					if (!ld_rst_n) begin
						r_ld_op_s  <= 1'b0;
						r_ld_oq_s  <= 1'b0;
						r_ld_op_sb <= 1'b0;
						r_ld_oq_sb <= 1'b0;
					end else begin
						r_ld_op_s  <= i_load_v[gg];
						r_ld_oq_s  <= i_load_v[gg];
						r_ld_op_sb <= i_load_v[3 + gg];
						r_ld_oq_sb <= i_load_v[3 + gg];
					end
				end
				assign w_load_op[gg][gsl]   = r_ld_op_s;
				assign w_load_oq[gg][gsl]   = r_ld_oq_s;
				assign w_load_op_b[gg][gsl] = r_ld_op_sb;
				assign w_load_oq_b[gg][gsl] = r_ld_oq_sb;
			end
		end
	endgenerate

	function signed [47:0] sx48;
		input [23:0] v;
		sx48 = {{24{v[23]}}, v};
	endfunction

	/* All the bits below the top set bit of v, set (v itself included).
	 * Implemented with hierarchical prefix-OR across 8 groups of 6 bits
	 * guaranteeing <= 2 LUT levels. */
	/* verilator lint_off BLKSEQ */
	function [47:0] smear;
		input [47:0] v;
		reg [7:0] grp;
		reg [7:0] pfx;
		integer k, j, m;
		reg w;
		begin
			for (k = 0; k < 8; k = k + 1)
				grp[k] = |v[k*6 +: 6];
			pfx[7] = grp[7];
			for (k = 6; k >= 0; k = k - 1)
				pfx[k] = grp[k] | pfx[k+1];
			for (k = 0; k < 8; k = k + 1) begin
				for (j = 0; j < 6; j = j + 1) begin
					w = 1'b0;
					for (m = j; m < 6; m = m + 1)
						w = w | v[k*6 + m];
					if (k < 7)
						smear[k*6 + j] = pfx[k+1] | w;
					else
						smear[k*6 + j] = w;
				end
			end
		end
	endfunction
	/* verilator lint_on BLKSEQ */

	genvar ge;
	generate
	for (ge = 0; ge < 3; ge = ge + 1) begin : g_e
		wire [47:0] a = sx48(i_ab[48 * ge +: 24]);
		wire [47:0] b = sx48(i_ab[48 * ge + 24 +: 24]);
		/* op = 32 A + 64 B + 32 B, oq = 64 A + 32 A - 32 B; |op|, |oq| */
		wire [47:0] op1, oq1, pa, qa, es_n;
		wire [6:0] carry_unused;
		wire [23:0] a24 = i_ab[48 * ge +: 24];
		wire [23:0] b24 = i_ab[48 * ge + 24 +: 24];
		wire [12:0] op1_lo_s, op1_hi0_s, op1_hi1_s;
		wire [12:0] oq1_lo_s, oq1_hi0_s, oq1_hi1_s;
		wire op1_c13, oq1_c13, cu_op1_hi1, cu_oq1_hi1, cu_op_hi0b;
		am_add #(.W(13)) u_op1_lo  (.a({a24[13:1]}), .b({b24[12:0]}), .ci(1'b0), .s(op1_lo_s), .co(op1_c13));
		am_add #(.W(13)) u_op1_hi0 (.a({{3{a24[23]}}, a24[23:14]}), .b({{2{b24[23]}}, b24[23:13]}), .ci(1'b0), .s(op1_hi0_s), .co(carry_unused[0]));
		am_add #(.W(13)) u_op1_hi1 (.a({{3{a24[23]}}, a24[23:14]}), .b({{2{b24[23]}}, b24[23:13]}), .ci(1'b1), .s(op1_hi1_s), .co(cu_op1_hi1));
		wire [25:0] op1_hi_s = {op1_c13 ? op1_hi1_s : op1_hi0_s, op1_lo_s};

		am_add #(.W(13)) u_oq1_lo  (.a({a24[12:0]}), .b({a24[13:1]}), .ci(1'b0), .s(oq1_lo_s), .co(oq1_c13));
		am_add #(.W(13)) u_oq1_hi0 (.a({{2{a24[23]}}, a24[23:13]}), .b({{3{a24[23]}}, a24[23:14]}), .ci(1'b0), .s(oq1_hi0_s), .co(carry_unused[2]));
		am_add #(.W(13)) u_oq1_hi1 (.a({{2{a24[23]}}, a24[23:13]}), .b({{3{a24[23]}}, a24[23:14]}), .ci(1'b1), .s(oq1_hi1_s), .co(cu_oq1_hi1));
		wire [25:0] oq1_hi_s = {oq1_c13 ? oq1_hi1_s : oq1_hi0_s, oq1_lo_s};

		assign op1 = {{16{op1_hi_s[25]}}, op1_hi_s, a24[0], 5'd0};
		assign oq1 = {{16{oq1_hi_s[25]}}, oq1_hi_s, a24[0], 5'd0};

		(* extract_reset = "no" *) reg signed [26:0] op1_r_asic;
		(* extract_reset = "no" *) reg signed [26:0] oq1_r_asic;
		(* extract_reset = "no" *) reg signed [24:0] b_s5_op_r_asic;
		(* extract_reset = "no" *) reg signed [24:0] b_s5_oq_r_asic;
		(* keep = "true", equivalent_register_removal = "no", extract_reset = "no" *) reg [3:0] r_b_op_sgn_asic;
		(* keep = "true", equivalent_register_removal = "no", extract_reset = "no" *) reg [3:0] r_b_oq_sgn_asic;
		(* extract_reset = "no" *) reg r_oq_ci_asic;
		always @(posedge clk) begin
			op1_r_asic     <= {op1_hi_s, a24[0]};
			oq1_r_asic     <= i_ms2 ? {op1_hi_s, a24[0]} : {oq1_hi_s, a24[0]};
			b_s5_op_r_asic <= i_ms2 ? {a24[23], a24} : {b24[23], b24};
			b_s5_oq_r_asic <= i_ms2 ? {a24[23], a24} : ~{b24[23], b24};
			r_b_op_sgn_asic <= {4{i_ms2 ? a24[23] : b24[23]}};
			r_b_oq_sgn_asic <= {4{i_ms2 ? a24[23] : ~b24[23]}};
			r_oq_ci_asic   <= !i_ms2;
		end
		wire [27:0] op_a28 = {op1_r_asic[26], op1_r_asic};
		wire [27:0] op_b28 = {{3{r_b_op_sgn_asic[0]}}, b_s5_op_r_asic};
		wire [27:0] op_b28_b = {{3{r_b_op_sgn_asic[1]}}, b_s5_op_r_asic};
		wire [27:0] oq_a28 = {oq1_r_asic[26], oq1_r_asic};
		wire [27:0] oq_b28 = {{3{r_b_oq_sgn_asic[0]}}, b_s5_oq_r_asic};
		wire [27:0] oq_b28_b = {{3{r_b_oq_sgn_asic[1]}}, b_s5_oq_r_asic};

		wire [13:0] op_lo_s, op_hi0_s, op_hi1_s;
		wire [13:0] op_lo_b, op_hi0_b, op_hi1_b;
		wire [13:0] oq_lo_s, oq_hi0_s, oq_hi1_s;
		wire [13:0] oq_lo_b, oq_hi0_b, oq_hi1_b;
		wire op_c14_s, op_c14_b, oq_c14_s, oq_c14_b;
		wire cu_op_s2, cu_oq_s2, cu_op_b_s2, cu_oq_b_s2, cu_oq_b_s3;

		am_add #(.W(14)) u_op_lo   (.a(op_a28[13:0]),  .b(op_b28[13:0]),  .ci(1'b0), .s(op_lo_s),  .co(op_c14_s));
		am_add #(.W(14)) u_op_hi0  (.a(op_a28[27:14]), .b(op_b28[27:14]), .ci(1'b0), .s(op_hi0_s), .co(carry_unused[1]));
		am_add #(.W(14)) u_op_hi1  (.a(op_a28[27:14]), .b(op_b28[27:14]), .ci(1'b1), .s(op_hi1_s), .co(cu_op_s2));
		wire [27:0] op_n_s = {op_c14_s ? op_hi1_s : op_hi0_s, op_lo_s};

		am_add #(.W(14)) u_op_lob  (.a(op_a28[13:0]),  .b(op_b28_b[13:0]),  .ci(1'b0), .s(op_lo_b),  .co(op_c14_b));
		am_add #(.W(14)) u_op_hi0b (.a(op_a28[27:14]), .b(op_b28_b[27:14]), .ci(1'b0), .s(op_hi0_b), .co(cu_op_hi0b));
		am_add #(.W(14)) u_op_hi1b (.a(op_a28[27:14]), .b(op_b28_b[27:14]), .ci(1'b1), .s(op_hi1_b), .co(cu_op_b_s2));
		wire [27:0] op_n_b_s = {op_c14_b ? op_hi1_b : op_hi0_b, op_lo_b};
		wire [27:0] op_n_sgn_s = op_n_s;

		am_add #(.W(14)) u_oq_lo   (.a(oq_a28[13:0]),  .b(oq_b28[13:0]),  .ci(r_oq_ci_asic), .s(oq_lo_s),  .co(oq_c14_s));
		am_add #(.W(14)) u_oq_hi0  (.a(oq_a28[27:14]), .b(oq_b28[27:14]), .ci(1'b0),         .s(oq_hi0_s), .co(carry_unused[3]));
		am_add #(.W(14)) u_oq_hi1  (.a(oq_a28[27:14]), .b(oq_b28[27:14]), .ci(1'b1),         .s(oq_hi1_s), .co(cu_oq_s2));
		wire [27:0] oq_n_s = {oq_c14_s ? oq_hi1_s : oq_hi0_s, oq_lo_s};

		am_add #(.W(14)) u_oq_lob  (.a(oq_a28[13:0]),  .b(oq_b28_b[13:0]),  .ci(r_oq_ci_asic), .s(oq_lo_b),  .co(oq_c14_b));
		am_add #(.W(14)) u_oq_hi0b (.a(oq_a28[27:14]), .b(oq_b28_b[27:14]), .ci(1'b0),         .s(oq_hi0_b), .co(cu_oq_b_s3));
		am_add #(.W(14)) u_oq_hi1b (.a(oq_a28[27:14]), .b(oq_b28_b[27:14]), .ci(1'b1),         .s(oq_hi1_b), .co(cu_oq_b_s2));
		wire [27:0] oq_n_b_s = {oq_c14_b ? oq_hi1_b : oq_hi0_b, oq_lo_b};
		wire [27:0] oq_n_sgn_s = oq_n_s;

		wire [47:0] op_n   = {{15{op_n_s[27]}},   op_n_s,   5'd0};
		wire [47:0] oq_n   = {{15{oq_n_s[27]}},   oq_n_s,   5'd0};
		wire [47:0] op_n_b = {{15{op_n_b_s[27]}}, op_n_b_s, 5'd0};
		wire [47:0] oq_n_b = {{15{oq_n_b_s[27]}}, oq_n_b_s, 5'd0};
		(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [11:0] r_op_sgn, r_oq_sgn;
		wire unused_s2_cov = &{1'b0, cu_op_s2, cu_oq_s2, cu_op_b_s2, cu_oq_b_s2, cu_oq_b_s3, cu_op1_hi1, cu_oq1_hi1, cu_op_hi0b, op_n_sgn_s[26:0], oq_n_sgn_s[26:0], carry_unused[5:4], carry_unused[6]};
		wire [47:0] pa_in = op[ge];
		wire [47:0] qa_in = oq[ge];
		/* 6x 8-bit pure-LUT abs (~v + 1 = ~v + byte-carry, <= 8 cmos3) */
		wire [5:0] pa_z, qa_z;
		wire [5:0] pa_c, qa_c;
		wire [47:0] pa_p1, qa_p1;
		genvar gba, gbi;
		for (gba = 0; gba < 6; gba = gba + 1) begin : g_abs_b
			wire [7:0] pb = pa_in[8*gba +: 8];
			wire [7:0] qb = qa_in[8*gba +: 8];
			wire [7:0] npb = ~pb;
			wire [7:0] nqb = ~qb;
			assign pa_z[gba] = (pb == 8'd0);
			assign qa_z[gba] = (qb == 8'd0);
			assign pa_p1[8*gba + 0] = ~npb[0];
			assign qa_p1[8*gba + 0] = ~nqb[0];
			for (gbi = 1; gbi < 4; gbi = gbi + 1) begin : g_p1_lo
				assign pa_p1[8*gba + gbi] = npb[gbi] ^ (&npb[gbi-1:0]);
				assign qa_p1[8*gba + gbi] = nqb[gbi] ^ (&nqb[gbi-1:0]);
			end
			wire pa_and4 = &npb[3:0];
			wire qa_and4 = &nqb[3:0];
			assign pa_p1[8*gba + 4] = npb[4] ^ pa_and4;
			assign qa_p1[8*gba + 4] = nqb[4] ^ qa_and4;
			for (gbi = 5; gbi < 8; gbi = gbi + 1) begin : g_p1_hi
				assign pa_p1[8*gba + gbi] = npb[gbi] ^ (pa_and4 & (&npb[gbi-1:4]));
				assign qa_p1[8*gba + gbi] = nqb[gbi] ^ (qa_and4 & (&nqb[gbi-1:4]));
			end
			if (gba == 0) begin : g_bc0
				assign pa_c[0] = 1'b1;
				assign qa_c[0] = 1'b1;
			end else begin : g_bck
				assign pa_c[gba] = &pa_z[gba-1:0];
				assign qa_c[gba] = &qa_z[gba-1:0];
			end
			wire pa_sgn_lo = r_op_sgn[2*gba];
			wire pa_sgn_hi = r_op_sgn[2*gba + 1];
			wire qa_sgn_lo = r_oq_sgn[2*gba];
			wire qa_sgn_hi = r_oq_sgn[2*gba + 1];
			assign pa[8*gba +: 4]     = !pa_sgn_lo ? pb[3:0] : (pa_c[gba] ? pa_p1[8*gba +: 4]     : npb[3:0]);
			assign pa[8*gba + 4 +: 4] = !pa_sgn_hi ? pb[7:4] : (pa_c[gba] ? pa_p1[8*gba + 4 +: 4] : npb[7:4]);
			assign qa[8*gba +: 4]     = !qa_sgn_lo ? qb[3:0] : (qa_c[gba] ? qa_p1[8*gba +: 4]     : nqb[3:0]);
			assign qa[8*gba + 4 +: 4] = !qa_sgn_hi ? qb[7:4] : (qa_c[gba] ? qa_p1[8*gba + 4 +: 4] : nqb[7:4]);
		end
		assign carry_unused[5:4] = 2'b00;
		/* es: ec - op (start), ec + oq (sample 0), ec - oq (1), ec + op (2, 3) */
		/* Fast 48-bit adder for op/oq with [4:0]==0: [4:0] pass-through + 3-bit [7:5] + 5x 8-bit carry-select (<= 12 cmos3) */
		/* verilator lint_off BLKSEQ */
		function [47:0] cov_add48;
			input [47:0] fa;
			input [47:0] fb;
			input fci;
			reg [7:0] an, bn, gn, pn, s0b, s1b;
			reg [3:0] g4l, p4l, g4h, p4h, c0l, c1l, c0h, c1h;
			reg [4:0] g8, p8;
			reg [4:0] cb;
			reg [39:0] s0, s1;
			reg g_lo, p_lo, g_hi, p_hi, c8, c16, c24, g32, p32, c32, c40;
			reg [2:0] a3, b3, g3, p3, c3;
			integer fn;
			begin
				cov_add48[4:0] = fa[4:0];
				a3 = fa[7:5]; b3 = fb[7:5];
				g3 = a3 & b3; p3 = a3 | b3;
				c3[0] = fci;
				c3[1] = g3[0] | (p3[0] & fci);
				c3[2] = g3[1] | (p3[1] & g3[0]) | (p3[1] & p3[0] & fci);
				cov_add48[7:5] = a3 ^ b3 ^ c3;
				c8 = g3[2] | (p3[2] & g3[1]) | (p3[2] & p3[1] & g3[0]) | (p3[2] & p3[1] & p3[0] & fci);

				for (fn = 0; fn < 5; fn = fn + 1) begin
					an = fa[8 + 8*fn +: 8];
					bn = fb[8 + 8*fn +: 8];
					gn = an & bn;
					pn = an | bn;
					g_lo = (gn[3] | (pn[3] & gn[2])) | ((pn[3] & pn[2]) & (gn[1] | (pn[1] & gn[0])));
					p_lo = (pn[3] & pn[2]) & (pn[1] & pn[0]);
					g_hi = (gn[7] | (pn[7] & gn[6])) | ((pn[7] & pn[6]) & (gn[5] | (pn[5] & gn[4])));
					p_hi = (pn[7] & pn[6]) & (pn[5] & pn[4]);
					g8[fn] = g_hi | (p_hi & g_lo);
					p8[fn] = p_hi & p_lo;

					c0l[0] = 1'b0;
					c0l[1] = gn[0];
					c0l[2] = gn[1] | (pn[1] & gn[0]);
					c0l[3] = gn[2] | (pn[2] & gn[1]) | (pn[2] & pn[1] & gn[0]);
					c1l[0] = 1'b1;
					c1l[1] = gn[0] | pn[0];
					c1l[2] = gn[1] | (pn[1] & (gn[0] | pn[0]));
					c1l[3] = gn[2] | (pn[2] & gn[1]) | (pn[2] & pn[1] & (gn[0] | pn[0]));

					c0h[0] = 1'b0;
					c0h[1] = gn[4];
					c0h[2] = gn[5] | (pn[5] & gn[4]);
					c0h[3] = gn[6] | (pn[6] & gn[5]) | (pn[6] & pn[5] & gn[4]);
					c1h[0] = 1'b1;
					c1h[1] = gn[4] | pn[4];
					c1h[2] = gn[5] | (pn[5] & (gn[4] | pn[4]));
					c1h[3] = gn[6] | (pn[6] & gn[5]) | (pn[6] & pn[5] & (gn[4] | pn[4]));

					s0b[3:0] = an[3:0] ^ bn[3:0] ^ c0l;
					s1b[3:0] = an[3:0] ^ bn[3:0] ^ c1l;
					s0b[7:4] = (g_lo ? (an[7:4] ^ bn[7:4] ^ c1h) : (an[7:4] ^ bn[7:4] ^ c0h));
					s1b[7:4] = ((g_lo | p_lo) ? (an[7:4] ^ bn[7:4] ^ c1h) : (an[7:4] ^ bn[7:4] ^ c0h));
					s0[8*fn +: 8] = s0b;
					s1[8*fn +: 8] = s1b;
				end
				c16 = g8[0] | (p8[0] & c8);
				c24 = g8[1] | (p8[1] & g8[0]) | (p8[1] & p8[0] & c8);
				g32 = g8[2] | (p8[2] & g8[1]);
				p32 = p8[2] & p8[1];
				c32 = g32 | (p32 & c16);
				c40 = g8[3] | (p8[3] & g32) | (p8[3] & p32 & c16);
				cb = {c40, c32, c24, c16, c8};
				for (fn = 0; fn < 5; fn = fn + 1)
					cov_add48[8 + 8*fn +: 8] = cb[fn] ? s1[8*fn +: 8] : s0[8*fn +: 8];
			end
		endfunction
		/* verilator lint_on BLKSEQ */
		wire [47:0] es_ec = i_ec[48*ge +: 48];
		wire [47:0] es_op_p = cov_add48(es_ec,  op[ge], 1'b0);
		wire [47:0] es_op_n = cov_add48(es_ec, ~op[ge], 1'b1);
		wire [47:0] es_oq_p = cov_add48(es_ec,  oq[ge], 1'b0);
		wire [47:0] es_oq_n = cov_add48(es_ec, ~oq[ge], 1'b1);
		assign carry_unused[6] = 1'b0;
		genvar g_es;
		for (g_es = 0; g_es < 4; g_es = g_es + 1) begin : g_es_sl
			wire sl_start  = i_start_v[4*ge + g_es];
			wire sl_step   = i_step_v[4*ge + g_es];
			wire [1:0] sl_sc = i_sc_v[8*ge + 2*g_es +: 2];
			wire sl_sub_w;
`ifdef MUT_SAMPLE_SWAP
			assign sl_sub_w = sl_start || sl_sc == 2'd0;
`else
			assign sl_sub_w = sl_start || sl_sc == 2'd1;
`endif
			wire sl_use_op = sl_start || sl_sc[1];
			assign es_n[12*g_es +: 12] = sl_use_op ?
				(sl_sub_w ? es_op_n[12*g_es +: 12] : es_op_p[12*g_es +: 12]) :
				(sl_sub_w ? es_oq_n[12*g_es +: 12] : es_oq_p[12*g_es +: 12]);
			always @(posedge clk) begin
				if (sl_start || sl_step)
					es[ge][12*g_es +: 12] <= es_n[12*g_es +: 12];
			end
		end
		(* dont_touch = "true", extract_reset = "no" *)
		reg [47:0] r_pqa;
		always @(posedge clk) begin
			r_pqa <= pa | qa;
`ifdef MUT_COV_SKIP
			o_lowm[48 * ge +: 48] <= smear(r_pqa) >> 3;
`else
			o_lowm[48 * ge +: 48] <= smear(r_pqa);
`endif
		end

		genvar gs_e;
		for (gs_e = 0; gs_e < 6; gs_e = gs_e + 1) begin : g_opq_slices
			always @(posedge clk) begin
				if (w_load_op[ge][gs_e]) op[ge][8 * gs_e +: 8] <= op_n[8 * gs_e +: 8];
				if (w_load_oq[ge][gs_e]) oq[ge][8 * gs_e +: 8] <= oq_n[8 * gs_e +: 8];
				if (w_load_op_b[ge][gs_e]) op_b[ge][8 * gs_e +: 8] <= op_n_b[8 * gs_e +: 8];
				if (w_load_oq_b[ge][gs_e]) oq_b[ge][8 * gs_e +: 8] <= oq_n_b[8 * gs_e +: 8];
				if (w_load_op_b[ge][gs_e]) begin
					r_op_sgn[2*gs_e]     <= op_n_sgn_s[27];
					r_op_sgn[2*gs_e + 1] <= op_n_sgn_s[27];
				end
				if (w_load_oq_b[ge][gs_e]) begin
					r_oq_sgn[2*gs_e]     <= oq_n_sgn_s[27];
					r_oq_sgn[2*gs_e + 1] <= oq_n_sgn_s[27];
				end
			end
		end
	end
	endgenerate

	wire signed [47:0] es_0 = es[0], es_1 = es[1], es_2 = es[2];
	wire [143:0] es_all = {es_2, es_1, es_0};
	genvar gs_eb;
	generate
		for (gs_eb = 0; gs_eb < 24; gs_eb = gs_eb + 1) begin : g_eb_sl
			assign o_eb[6*gs_eb +: 6] = i_samp_v[gs_eb] ? es_all[6*gs_eb +: 6] : i_ec[6*gs_eb +: 6];
		end
	endgenerate
	assign o_op = {op[2], op[1], op[0]};
	assign o_oq = {oq[2], oq[1], oq[0]};
	assign o_op_b = {op_b[2], op_b[1], op_b[0]};
	assign o_oq_b = {oq_b[2], oq_b[1], oq_b[0]};

	wire unused_ok = &{1'b0, i_load_edge};
endmodule

module atg_rx_cov (
	input wire clk,
	input wire rst_n,
	input wire i_load,
	input wire [143:0] i_ab,
	input wire [143:0] i_ec,
	input wire i_start,
	input wire i_step,
	input wire [1:0] i_sc,
	input wire i_samp,
	input wire i_ms2,
	output wire [143:0] o_eb,
	output wire [143:0] o_lowm,
	output wire [143:0] o_op,
	output wire [143:0] o_oq
);
	wire [143:0] unused_op_b, unused_oq_b;
	atg_rx_cov_asic u_cov (
		.clk(clk),
		.rst_n(rst_n),
		.i_load_v({6{i_load}}),
		.i_ab(i_ab),
		.i_ec(i_ec),
		.i_start_v({12{i_start}}),
		.i_step_v({12{i_step}}),
		.i_sc_v({12{i_sc}}),
		.i_samp_v({24{i_samp}}),
		.i_ms2(i_ms2),
		.o_eb(o_eb),
		.o_lowm(o_lowm),
		.o_op(o_op),
		.o_oq(o_oq),
		.o_op_b(unused_op_b),
		.o_oq_b(unused_oq_b)
	);
	wire unused_wrap = &{1'b0, unused_op_b, unused_oq_b};
endmodule

`default_nettype wire
