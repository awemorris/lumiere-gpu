/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_fsum: one channel of atg_tu_filter's sums (P5 → P11): R = the
 * four texels' bytes times their bilinear weights (below 2^24), then A =
 * (i_acc ? the lane's sum i_al : 0) + R × W, W the pass's weight.
 *
 * Pipelined, no stall: i_by, i_w and i_wp in cycle 5 (atg_tu_filter's
 * P5), the products in 7 (am_mul, 2 registers), R in 9, R × W in 11
 * (am_mul, 2 registers); i_al and i_acc in cycle 11, o_rr combinational
 * in that cycle (atg_tu_filter writes it back and registers it).
 * See spec/gpu/tu/atg_tu_filter.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_fsum (
	input wire clk,
	input wire rst_n,
	input wire [31:0] i_by,	/* texel t's byte in [8t +: 8] (bits [15:0] of sh_p) */
	input wire [31:0] i_by_hi,	/* replicated i_by for bits [16:9] of sh_p */
	input wire [31:0] i_by_top,	/* replicated i_by for bits [24:17] of sh_p */
	input wire [67:0] i_w,	/* texel t's weight in [17t +: 17] */
	input wire [16:0] i_wp,
	input wire [39:0] i_al,
	input wire [3:0] i_acc,
	output wire [39:0] o_rr
);
	wire [24:0] pr [0:3];
	genvar g, gk;
	generate
	for (g = 0; g < 4; g = g + 1) begin : g_pr
		/* 3-stage 17x8 unsigned CSA + 25b am_add (<= 9 cmos3/stage, FF/gate FO <= 9) */
		wire [16:0] pa_in = i_w[g*17 +: 17];
		wire [16:0] pa_in_lo, pa_in_hi;
`ifdef SYNTH_KINTEX7
		genvar gp_b;
		for (gp_b = 0; gp_b < 17; gp_b = gp_b + 1) begin : g_pa_buf
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_palo (.O(pa_in_lo[gp_b]), .I0(pa_in[gp_b]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pahi (.O(pa_in_hi[gp_b]), .I0(pa_in[gp_b]));
		end
`else
		assign pa_in_lo = pa_in;
		assign pa_in_hi = pa_in;
`endif
		wire [7:0]  pb_in = i_by[g*8 +: 8];
		wire [7:0]  pb_in_hi = i_by_hi[g*8 +: 8];
		wire [7:0]  pb_in_top = i_by_top[g*8 +: 8];
		wire [24:0] p8 [0:7];
		for (gk = 0; gk < 8; gk = gk + 1) begin : g_p8
			wire [16:0] pa_sel = (gk < 4) ? pa_in_lo : pa_in_hi;
			wire [24:0] sh_p = {{(8 - gk){1'b0}}, pa_sel, {gk{1'b0}}};
`ifdef SYNTH_KINTEX7
			wire pb_lo_b, pb_hi_b;
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pblo (.O(pb_lo_b), .I0(pb_in[gk]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pbhi (.O(pb_hi_b), .I0(pb_in_hi[gk]));
`else
			wire pb_lo_b = pb_in[gk];
			wire pb_hi_b = pb_in_hi[gk];
`endif
			assign p8[gk] = {
				pb_in_top[gk] ? sh_p[24:17] : 8'd0,
				pb_hi_b       ? sh_p[16:13] : 4'd0,
				pb_in_hi[gk]  ? sh_p[12:9]  : 4'd0,
				pb_lo_b       ? sh_p[8:4]   : 5'd0,
				pb_in[gk]     ? sh_p[3:0]   : 4'd0
			};
		end
		wire [24:0] p_s1a [0:1], p_c1a [0:1];
		for (gk = 0; gk < 2; gk = gk + 1) begin : g_p_42
			wire [24:0] q0 = p8[gk*4 + 0], q1 = p8[gk*4 + 1], q2 = p8[gk*4 + 2], q3 = p8[gk*4 + 3];
			wire [24:0] x01 = q0 ^ q1;
			wire [24:0] x23 = q2 ^ q3;
			wire [24:0] sm  = x01 ^ x23;
			wire [24:0] co0 = (q0 & q1) | (x01 & q2);
			wire [24:0] ci0 = {co0[23:0], 1'b0};
			wire [24:0] co1 = (sm & ci0) | (~sm & q3);
			assign p_s1a[gk] = sm ^ ci0;
			assign p_c1a[gk] = {co1[23:0], 1'b0};
		end
		(* extract_reset = "no" *) reg [24:0] pr1_m [0:3];
		always @(posedge clk) begin
			pr1_m[0] <= p_s1a[0]; pr1_m[1] <= p_c1a[0];
			pr1_m[2] <= p_s1a[1]; pr1_m[3] <= p_c1a[1];
		end
		wire [24:0] px01 = pr1_m[0] ^ pr1_m[1];
		wire [24:0] px23 = pr1_m[2] ^ pr1_m[3];
		wire [24:0] psm  = px01 ^ px23;
		wire [24:0] pco0 = (pr1_m[0] & pr1_m[1]) | (px01 & pr1_m[2]);
		wire [24:0] pci0 = {pco0[23:0], 1'b0};
		wire [24:0] pco1 = (psm & pci0) | (~psm & pr1_m[3]);
		(* extract_reset = "no" *) reg [24:0] pr2_s, pr2_c;
		always @(posedge clk) begin
			pr2_s <= psm ^ pci0;
			pr2_c <= {pco1[23:0], 1'b0};
		end
		wire [24:0] pr_sum_w;
		wire pr_nc;
		am_add #(.W(25)) u_pr_add (.a(pr2_s), .b(pr2_c), .ci(1'b0), .s(pr_sum_w), .co(pr_nc));
		(* extract_reset = "no" *) reg [24:0] pr3_r;
		always @(posedge clk) begin
			pr3_r <= pr_sum_w;
		end
		assign pr[g] = pr3_r;
	end
	endgenerate

	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no", extract_reset = "no" *) reg [16:0] wp6, wp7, wp8, wp9_a, wp9_b;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no", extract_reset = "no" *) reg [16:0] wp10_lo_a0 [0:1], wp10_lo_a1 [0:1], wp10_lo_b0 [0:1], wp10_lo_b1 [0:1], wp10_mid_a [0:1], wp10_mid_b [0:1], wp10_hi_a0 [0:1], wp10_hi_a1 [0:1], wp10_hi_b0 [0:1], wp10_hi_b1 [0:1];
	always @(posedge clk) begin
		wp6  <= i_wp;
		wp7  <= wp6;
		wp8  <= wp7;
		wp9_a <= wp8;
		wp9_b <= wp8;
		wp10_lo_a0[0] <= wp9_a; wp10_lo_a0[1] <= wp9_a;
		wp10_lo_a1[0] <= wp9_a; wp10_lo_a1[1] <= wp9_a;
		wp10_lo_b0[0] <= wp9_a; wp10_lo_b0[1] <= wp9_a;
		wp10_lo_b1[0] <= wp9_a; wp10_lo_b1[1] <= wp9_a;
		wp10_mid_a[0] <= wp9_a; wp10_mid_a[1] <= wp9_a;
		wp10_mid_b[0] <= wp9_b; wp10_mid_b[1] <= wp9_b;
		wp10_hi_a0[0] <= wp9_b; wp10_hi_a0[1] <= wp9_b;
		wp10_hi_a1[0] <= wp9_b; wp10_hi_a1[1] <= wp9_b;
		wp10_hi_b0[0] <= wp9_b; wp10_hi_b0[1] <= wp9_b;
		wp10_hi_b1[0] <= wp9_b; wp10_hi_b1[1] <= wp9_b;
	end

	wire [25:0] s01, s23, rs;
	wire [3:0] s_nc;
	reg [25:0] s01_8, s23_8;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [23:0] r9_0, r9_1, r9_2, r9_3;

	am_add #(.W(26)) u_s01 (.a({1'b0, pr[0]}), .b({1'b0, pr[1]}), .ci(1'b0), .s(s01),
		.co(s_nc[0]));
	am_add #(.W(26)) u_s23 (.a({1'b0, pr[2]}), .b({1'b0, pr[3]}), .ci(1'b0), .s(s23),
		.co(s_nc[1]));
	am_add #(.W(26)) u_r (.a(s01_8), .b(s23_8), .ci(1'b0), .s(rs), .co(s_nc[2]));

	always @(posedge clk) begin
		s01_8 <= s01;
		s23_8 <= s23;
		r9_0 <= rs[23:0];
		r9_1 <= rs[23:0];
		r9_2 <= rs[23:0];
		r9_3 <= rs[23:0];
	end

	/* 3-stage 24x17 unsigned CSA + 40b am_add (<= 10 cmos3/stage, FF/gate FO <= 12) */
	wire [39:0] pp [0:16];
	generate
	for (gk = 0; gk < 17; gk = gk + 1) begin : g_pp
		wire [23:0] ra = (gk < 5) ? r9_0 : (gk < 10) ? r9_1 : (gk < 14) ? r9_2 : r9_3;
		wire wb_lo_a0  = (gk < 9) ? wp10_lo_a0[0][gk] : wp10_lo_a0[1][gk];
		wire wb_lo_a1  = (gk < 9) ? wp10_lo_a1[0][gk] : wp10_lo_a1[1][gk];
		wire wb_lo_b0  = (gk < 9) ? wp10_lo_b0[0][gk] : wp10_lo_b0[1][gk];
		wire wb_lo_b1  = (gk < 9) ? wp10_lo_b1[0][gk] : wp10_lo_b1[1][gk];
		wire wb_mid_a  = (gk < 9) ? wp10_mid_a[0][gk] : wp10_mid_a[1][gk];
		wire wb_mid_b  = (gk < 9) ? wp10_mid_b[0][gk] : wp10_mid_b[1][gk];
		wire wb_hi_a0  = (gk < 9) ? wp10_hi_a0[0][gk] : wp10_hi_a0[1][gk];
		wire wb_hi_a1  = (gk < 9) ? wp10_hi_a1[0][gk] : wp10_hi_a1[1][gk];
		wire wb_hi_b0  = (gk < 9) ? wp10_hi_b0[0][gk] : wp10_hi_b0[1][gk];
		wire wb_hi_b1  = (gk < 9) ? wp10_hi_b1[0][gk] : wp10_hi_b1[1][gk];
		wire [39:0] sh_a = {{(16 - gk){1'b0}}, ra, {gk{1'b0}}};
		wire [39:0] masked = {
			wb_hi_b1 ? sh_a[39:36] : 4'd0,
			wb_hi_b0 ? sh_a[35:32] : 4'd0,
			wb_hi_a1 ? sh_a[31:28] : 4'd0,
			wb_hi_a0 ? sh_a[27:24] : 4'd0,
			wb_mid_b ? sh_a[23:20] : 4'd0,
			wb_mid_a ? sh_a[19:16] : 4'd0,
			wb_lo_b1 ? sh_a[15:12] : 4'd0,
			wb_lo_b0 ? sh_a[11:8]  : 4'd0,
			wb_lo_a1 ? sh_a[7:4]   : 4'd0,
			wb_lo_a0 ? sh_a[3:0]   : 4'd0
		};
		assign pp[gk] = masked;
	end
	endgenerate

	/* S1: 17 rows -> 4x 3:2 + 1 pass -> 12 rows -> 4x 3:2 -> 8 rows? Wait: 17->12 (5x3:2 + 2) -> 8 (4x3:2): 2 levels of 3:2 = 6 cmos3! */
	/* Or 4x 4:2 on pp[0..15] -> 8 rows + pp[16] = 9 rows -> 3x 3:2 -> 6 rows (<= 10 cmos3). */
	wire [39:0] s1a_s [0:3], s1a_c [0:3];
	wire [39:0] s1b_s [0:2], s1b_c [0:2];
	generate
	for (gk = 0; gk < 4; gk = gk + 1) begin : g_s1_42
		wire [39:0] p0 = pp[gk*4 + 0], p1 = pp[gk*4 + 1], p2 = pp[gk*4 + 2], p3 = pp[gk*4 + 3];
		wire [39:0] x01 = p0 ^ p1;
		wire [39:0] x23 = p2 ^ p3;
		wire [39:0] sm  = x01 ^ x23;
		wire [39:0] co0 = (p0 & p1) | (x01 & p2);
		wire [39:0] ci0 = {co0[38:0], 1'b0};
		wire [39:0] co1 = (sm & ci0) | (~sm & p3);
		assign s1a_s[gk] = sm ^ ci0;
		assign s1a_c[gk] = {co1[38:0], 1'b0};
	end
	endgenerate
	wire [39:0] s1_in [0:8];
	assign s1_in[0] = s1a_s[0]; assign s1_in[1] = s1a_c[0];
	assign s1_in[2] = s1a_s[1]; assign s1_in[3] = s1a_c[1];
	assign s1_in[4] = s1a_s[2]; assign s1_in[5] = s1a_c[2];
	assign s1_in[6] = s1a_s[3]; assign s1_in[7] = s1a_c[3];
	assign s1_in[8] = pp[16];
	generate
	for (gk = 0; gk < 3; gk = gk + 1) begin : g_s1_32
		wire [39:0] a = s1_in[gk*3 + 0], b = s1_in[gk*3 + 1], c = s1_in[gk*3 + 2];
		assign s1b_s[gk] = a ^ b ^ c;
		wire [39:0] cw = (a & b) | (a & c) | (b & c);
		assign s1b_c[gk] = {cw[38:0], 1'b0};
	end
	endgenerate

	(* extract_reset = "no" *) reg [39:0] r1_m [0:5];
	integer jr;
	always @(posedge clk) begin
		for (jr = 0; jr < 3; jr = jr + 1) begin
			r1_m[jr*2 + 0] <= s1b_s[jr];
			r1_m[jr*2 + 1] <= s1b_c[jr];
		end
	end

	/* S2: 6 rows -> 2x 3:2 -> 4 rows -> 1x 4:2 -> 2 rows (<= 9 cmos3) */
	wire [39:0] s2a_s [0:1], s2a_c [0:1];
	generate
	for (gk = 0; gk < 2; gk = gk + 1) begin : g_s2_32
		wire [39:0] a = r1_m[gk*3 + 0], b = r1_m[gk*3 + 1], c = r1_m[gk*3 + 2];
		assign s2a_s[gk] = a ^ b ^ c;
		wire [39:0] cw = (a & b) | (a & c) | (b & c);
		assign s2a_c[gk] = {cw[38:0], 1'b0};
	end
	endgenerate
	wire [39:0] s2_x01 = s2a_s[0] ^ s2a_c[0];
	wire [39:0] s2_x23 = s2a_s[1] ^ s2a_c[1];
	wire [39:0] s2_sm  = s2_x01 ^ s2_x23;
	wire [39:0] s2_co0 = (s2a_s[0] & s2a_c[0]) | (s2_x01 & s2a_s[1]);
	wire [39:0] s2_ci0 = {s2_co0[38:0], 1'b0};
	wire [39:0] s2_co1 = (s2_sm & s2_ci0) | (~s2_sm & s2a_c[1]);
	wire [39:0] s2_fin_s = s2_sm ^ s2_ci0;
	wire [39:0] s2_fin_c = {s2_co1[38:0], 1'b0};

	(* extract_reset = "no" *) reg [39:0] r2_s, r2_c;
	always @(posedge clk) begin
		r2_s <= s2_fin_s;
		r2_c <= s2_fin_c;
	end

	/* S3: 40b am_add -> rw11_r (<= 10 cmos3) */
	wire [39:0] rw_sum_w;
	wire rw_add_nc;
	am_add #(.W(40)) u_rw_add (.a(r2_s), .b(r2_c), .ci(1'b0), .s(rw_sum_w), .co(rw_add_nc));
	(* extract_reset = "no" *) reg [39:0] rw11_r;
	always @(posedge clk) begin
		rw11_r <= rw_sum_w;
	end

	wire [39:0] s1a_in_hi = pp[16];
	wire [39:0] al_gated = {
		i_acc[3] ? i_al[39:30] : 10'd0,
		i_acc[2] ? i_al[29:20] : 10'd0,
		i_acc[1] ? i_al[19:10] : 10'd0,
		i_acc[0] ? i_al[9:0]   : 10'd0
	};
	am_add #(.W(40)) u_rr (.a(al_gated), .b(rw11_r), .ci(1'b0), .s(o_rr),
		.co(s_nc[3]));

	wire unused_ok = &{1'b0, rst_n, s_nc, rs[25:24], rw_add_nc, s1a_in_hi};
endmodule

`default_nettype wire
