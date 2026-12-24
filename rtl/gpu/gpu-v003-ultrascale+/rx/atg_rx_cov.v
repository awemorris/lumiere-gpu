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
	input wire [2:0] i_load_v,
	input wire [143:0] i_ab,	/* edge e: {B, A} (24 bits each) at bits 48 e */
	input wire [143:0] i_ec,	/* the edges at the quad, 48 bits each */
	input wire i_start,
	input wire i_step,
	input wire [1:0] i_sc,
	input wire i_samp,
	input wire i_ms2,
	output wire [143:0] o_eb,
	output reg [143:0] o_lowm,
	output wire [143:0] o_op,
	output wire [143:0] o_oq,
	output wire [143:0] o_op_b,
	output wire [143:0] o_oq_b
);
	reg signed [47:0] op [0:2];
	reg signed [47:0] oq [0:2];
	reg signed [47:0] es [0:2];

`ifdef SYNTH_KINTEX7
	wire [2:0] i_load_edge;
	wire i_load_rl;
	LUT1 #(.INIT(2'b10)) u_ild_0 (.I0(i_load_v[0]), .O(i_load_edge[0]));
	LUT1 #(.INIT(2'b10)) u_ild_1 (.I0(i_load_v[1]), .O(i_load_edge[1]));
	LUT1 #(.INIT(2'b10)) u_ild_2 (.I0(i_load_v[2]), .O(i_load_edge[2]));
	LUT1 #(.INIT(2'b10)) u_ild_r (.I0(i_load_v[0]), .O(i_load_rl));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [2:0] i_load_edge;
	wire i_load_rl;
	assign i_load_edge[0] = i_load_v[0];
	assign i_load_edge[1] = i_load_v[1];
	assign i_load_edge[2] = i_load_v[2];
	assign i_load_rl = i_load_v[0];
`else
	wire [2:0] i_load_edge = i_load_v[2:0];
	wire i_load_rl = i_load_v[0];
`endif

	reg r_load;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_load <= 1'b0;
		else
			r_load <= i_load_rl;
	end

	wire [5:0] w_load_op [0:2];
	wire [5:0] w_load_oq [0:2];
	genvar gg, gsl;
	generate
		for (gg = 0; gg < 3; gg = gg + 1) begin : g_ld_buf
			for (gsl = 0; gsl < 6; gsl = gsl + 1) begin : g_ld_s
`ifdef SYNTH_KINTEX7
				LUT1 #(.INIT(2'b10)) u_w_op (.I0(r_load), .O(w_load_op[gg][gsl]));
				LUT1 #(.INIT(2'b10)) u_w_oq (.I0(r_load), .O(w_load_oq[gg][gsl]));
`elsif SYNTH_KINTEX_ULTRASCALE
				assign w_load_op[gg][gsl] = r_load;
				assign w_load_oq[gg][gsl] = r_load;
`else
				reg r_ld_op_s, r_ld_oq_s;
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						r_ld_op_s  <= 1'b0;
						r_ld_oq_s  <= 1'b0;
					end else begin
						r_ld_op_s  <= i_load_v[gg];
						r_ld_oq_s  <= i_load_v[gg];
					end
				end
				assign w_load_op[gg][gsl]   = r_ld_op_s;
				assign w_load_oq[gg][gsl]   = r_ld_oq_s;
`endif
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
`ifdef SYNTH_KINTEX7
		wire sgn_a_0, sgn_a_1, sgn_a_2, sgn_a_3;
		wire sgn_b_0, sgn_b_1, sgn_b_2, sgn_b_3;
		LUT1 #(.INIT(2'b10)) u_sgn_a0 (.I0(i_ab[48 * ge + 23]), .O(sgn_a_0));
		LUT1 #(.INIT(2'b10)) u_sgn_a1 (.I0(i_ab[48 * ge + 23]), .O(sgn_a_1));
		LUT1 #(.INIT(2'b10)) u_sgn_a2 (.I0(i_ab[48 * ge + 23]), .O(sgn_a_2));
		LUT1 #(.INIT(2'b10)) u_sgn_a3 (.I0(i_ab[48 * ge + 23]), .O(sgn_a_3));
		LUT1 #(.INIT(2'b10)) u_sgn_b0 (.I0(i_ab[48 * ge + 47]), .O(sgn_b_0));
		LUT1 #(.INIT(2'b10)) u_sgn_b1 (.I0(i_ab[48 * ge + 47]), .O(sgn_b_1));
		LUT1 #(.INIT(2'b10)) u_sgn_b2 (.I0(i_ab[48 * ge + 47]), .O(sgn_b_2));
		LUT1 #(.INIT(2'b10)) u_sgn_b3 (.I0(i_ab[48 * ge + 47]), .O(sgn_b_3));
		wire [47:0] a = {{6{sgn_a_3}}, {6{sgn_a_2}}, {6{sgn_a_1}}, {6{sgn_a_0}}, i_ab[48 * ge +: 24]};
		wire [47:0] b = {{6{sgn_b_3}}, {6{sgn_b_2}}, {6{sgn_b_1}}, {6{sgn_b_0}}, i_ab[48 * ge + 24 +: 24]};
`elsif SYNTH_KINTEX_ULTRASCALE
		wire sgn_a_0, sgn_a_1, sgn_a_2, sgn_a_3;
		wire sgn_b_0, sgn_b_1, sgn_b_2, sgn_b_3;
		assign sgn_a_0 = i_ab[48 * ge + 23];
		assign sgn_a_1 = i_ab[48 * ge + 23];
		assign sgn_a_2 = i_ab[48 * ge + 23];
		assign sgn_a_3 = i_ab[48 * ge + 23];
		assign sgn_b_0 = i_ab[48 * ge + 47];
		assign sgn_b_1 = i_ab[48 * ge + 47];
		assign sgn_b_2 = i_ab[48 * ge + 47];
		assign sgn_b_3 = i_ab[48 * ge + 47];
		wire [47:0] a = {{6{sgn_a_3}}, {6{sgn_a_2}}, {6{sgn_a_1}}, {6{sgn_a_0}}, i_ab[48 * ge +: 24]};
		wire [47:0] b = {{6{sgn_b_3}}, {6{sgn_b_2}}, {6{sgn_b_1}}, {6{sgn_b_0}}, i_ab[48 * ge + 24 +: 24]};
`else
		wire [47:0] a = sx48(i_ab[48 * ge +: 24]);
		wire [47:0] b = sx48(i_ab[48 * ge + 24 +: 24]);
`endif
		/* op = 32 A + 64 B + 32 B, oq = 64 A + 32 A - 32 B; |op|, |oq| */
		wire [47:0] op1, oq1, pa, qa, es_n;
		wire [6:0] carry_unused;
		am_add #(.W(48)) u_op1 (.a(a <<< 5), .b(b <<< 6), .ci(1'b0), .s(op1), .co(carry_unused[0]));
		am_add #(.W(48)) u_oq1 (.a(a <<< 6), .b(a <<< 5), .ci(1'b0), .s(oq1), .co(carry_unused[2]));

		wire [47:0] b_s5 = b <<< 5;
		(* extract_reset = "no" *) reg signed [15:0] op1_r [0:2];
		(* extract_reset = "no" *) reg signed [15:0] oq1_r [0:2];
		(* extract_reset = "no" *) reg signed [15:0] b_s5_op_r [0:2];
		(* extract_reset = "no" *) reg signed [15:0] b_s5_oq_r [0:2];
		genvar gr;
		for (gr = 0; gr < 3; gr = gr + 1) begin : g_r_pipe
`ifdef SYNTH_KINTEX7
			wire we_op1, we_oq1, we_bop, we_boq;
			LUT1 #(.INIT(2'b10)) u_we_op1 (.I0(i_load_edge[ge]), .O(we_op1));
			LUT1 #(.INIT(2'b10)) u_we_oq1 (.I0(i_load_edge[ge]), .O(we_oq1));
			LUT1 #(.INIT(2'b10)) u_we_bop (.I0(i_load_edge[ge]), .O(we_bop));
			LUT1 #(.INIT(2'b10)) u_we_boq (.I0(i_load_edge[ge]), .O(we_boq));
`elsif SYNTH_KINTEX_ULTRASCALE
			wire we_op1, we_oq1, we_bop, we_boq;
			assign we_op1 = i_load_edge[ge];
			assign we_oq1 = i_load_edge[ge];
			assign we_bop = i_load_edge[ge];
			assign we_boq = i_load_edge[ge];
`else
			wire we_op1 = i_load_edge[ge];
			wire we_oq1 = i_load_edge[ge];
			wire we_bop = i_load_edge[ge];
			wire we_boq = i_load_edge[ge];
`endif
			wire [47:0] ms2_s5 = {a[42:0], 5'b0};
			always @(posedge clk) begin
				if (we_op1) op1_r[gr]     <= op1[16 * gr +: 16];
				if (we_oq1) oq1_r[gr]     <= oq1[16 * gr +: 16];
				if (we_bop) b_s5_op_r[gr] <= i_ms2 ? ms2_s5[16 * gr +: 16] : b_s5[16 * gr +: 16];
				if (we_boq) b_s5_oq_r[gr] <= b_s5[16 * gr +: 16];
			end
		end
		wire [47:0] op1_r_w     = {op1_r[2], op1_r[1], op1_r[0]};
		wire [47:0] oq1_r_w     = {oq1_r[2], oq1_r[1], oq1_r[0]};
		wire [47:0] b_s5_op_r_w = {b_s5_op_r[2], b_s5_op_r[1], b_s5_op_r[0]};
		wire [47:0] b_s5_oq_r_w = {b_s5_oq_r[2], b_s5_oq_r[1], b_s5_oq_r[0]};
		wire [47:0] op_n, oq_n_4x;
		am_add #(.W(48)) u_op (.a(op1_r_w), .b(b_s5_op_r_w), .ci(1'b0), .s(op_n), .co(carry_unused[1]));
		am_sub #(.W(48)) u_oq (.a(oq1_r_w), .b(b_s5_oq_r_w), .bi(1'b0), .d(oq_n_4x), .bo(carry_unused[3]));
		wire [47:0] oq_n = i_ms2 ? op_n : oq_n_4x;
		wire [47:0] pa_in = op[ge];
		wire [47:0] qa_in = oq[ge];
		wire [11:0] r_op_sgn = {12{pa_in[47]}};
		wire [11:0] r_oq_sgn = {12{qa_in[47]}};
`ifdef SYNTH_KINTEX7
		am_addsub #(.W(48)) u_pa (.a(48'd0), .b(pa_in), .sub(pa_in[47]), .s(pa), .co(carry_unused[4]));
		am_addsub #(.W(48)) u_qa (.a(48'd0), .b(qa_in), .sub(qa_in[47]), .s(qa), .co(carry_unused[5]));
`elsif SYNTH_KINTEX_ULTRASCALE
		am_addsub #(.W(48)) u_pa (.a(48'd0), .b(pa_in), .sub(pa_in[47]), .s(pa), .co(carry_unused[4]));
		am_addsub #(.W(48)) u_qa (.a(48'd0), .b(qa_in), .sub(qa_in[47]), .s(qa), .co(carry_unused[5]));
`else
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
`endif
		/* es: ec - op (start), ec + oq (sample 0), ec - oq (1), ec + op (2, 3) */
		am_addsub #(.W(48)) u_es (.a(i_ec[48 * ge +: 48]), .b(i_start || i_sc[1] ? op[ge] : oq[ge]),
`ifdef MUT_SAMPLE_SWAP
			.sub(i_start || i_sc == 2'd0),
`else
			.sub(i_start || i_sc == 2'd1),
`endif
			.s(es_n), .co(carry_unused[6]));
`ifndef SYNTH_KINTEX_ULTRASCALE
		(* extract_reset = "no" *)
`endif
		reg [47:0] r_pqa;
		always @(posedge clk) begin
			r_pqa <= pa | qa;
`ifdef MUT_COV_SKIP
			o_lowm[48 * ge +: 48] <= smear(r_pqa) >> 3;
`else
			o_lowm[48 * ge +: 48] <= smear(r_pqa);
`endif
			if (i_start || i_step)
				es[ge] <= es_n;
		end

		genvar gs_e;
		for (gs_e = 0; gs_e < 6; gs_e = gs_e + 1) begin : g_opq_slices
			always @(posedge clk) begin
				if (w_load_op[ge][gs_e]) op[ge][8 * gs_e +: 8] <= op_n[8 * gs_e +: 8];
				if (w_load_oq[ge][gs_e]) oq[ge][8 * gs_e +: 8] <= oq_n[8 * gs_e +: 8];
			end
		end
	end
	endgenerate

	wire signed [47:0] es_0 = es[0], es_1 = es[1], es_2 = es[2];
	assign o_eb = i_samp ? {es_2, es_1, es_0} : i_ec;
	assign o_op = {op[2], op[1], op[0]};
	assign o_oq = {oq[2], oq[1], oq[0]};
	assign o_op_b = {op[2], op[1], op[0]};
	assign o_oq_b = {oq[2], oq[1], oq[0]};

	wire unused_ok = &{1'b0, rst_n, i_load_edge};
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
		.i_load_v({3{i_load}}),
		.i_ab(i_ab),
		.i_ec(i_ec),
		.i_start(i_start),
		.i_step(i_step),
		.i_sc(i_sc),
		.i_samp(i_samp),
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
