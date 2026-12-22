/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_blt_blend: the blend-over of the blitter's 2D engine (atg_blt_2d):
 * a line of 32-bit pixels, source over destination with premultiplied
 * alpha in bits 31:24, per byte out = src + round(dst x (255 - src.a) /
 * 255), saturated at 255 (docs/ghci.md section 8.2).
 *
 * go (a pulse) starts a line: src and dst are held by the caller until
 * done; three stages, one word a cycle (take the words, the four 8 x 8
 * products, the sums); out holds the blended line from done (a pulse,
 * WPL + 2 cycles after go) until the next go.  round(t / 255) is (t + 128
 * + ((t + 128) >> 8)) >> 8.  See spec/gpu/blt/atg_blt_blend.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_blt_blend #(
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5	/* log2(LINE_BYTES) */
) (
	input wire clk,
	input wire rst_n,
	input wire go,
	input wire [LINE_BYTES*8-1:0] src,
	input wire [LINE_BYTES*8-1:0] dst,
	output reg done,
	output wire [LINE_BYTES*8-1:0] out
);
	localparam WPL = LINE_BYTES / 4;	/* 32-bit words per line */
	localparam WS = LINE_SHIFT - 2;		/* log2(WPL) */

	/* verilator lint_off WIDTHTRUNC */
	localparam [WS:0] WPL_V = WPL;
	/* verilator lint_on WIDTHTRUNC */

	(* max_fanout = 16 *) reg run;
	(* max_fanout = 16 *) reg [WS:0] bi;		/* the next word to take */
	(* max_fanout = 16 *) reg a_v;
	(* max_fanout = 16 *) reg [WS-1:0] a_i;
	(* max_fanout = 16 *) reg [31:0] a_s;
	(* max_fanout = 16 *) reg [31:0] a_d;
	(* max_fanout = 16 *) reg m1_v;
	(* max_fanout = 16 *) reg [WS-1:0] m1_i;
	(* max_fanout = 16 *) reg [31:0] m1_s;
	(* max_fanout = 16 *) reg m2_v;
	(* max_fanout = 16 *) reg [WS-1:0] m2_i;
	(* max_fanout = 16 *) reg [31:0] m2_s;
	reg m3_v;
	reg [WS-1:0] m3_i;
	reg [31:0] m3_s;
	(* keep = "true", dont_touch = "true" *) reg [7:0] a_inv_a0, a_inv_a1, a_inv_a2, a_inv_a3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] rst_s0_q;
	(* keep = "true", equivalent_register_removal = "no" *) reg [19:0] rst_s1_q;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rst_s0_q <= 5'd0;
		else
			rst_s0_q <= 5'h1F;
	end

	genvar gr_i;
	generate
		for (gr_i = 0; gr_i < 20; gr_i = gr_i + 1) begin : g_rst_s1
			wire rst_s0_w = rst_s0_q[gr_i / 4];
			always @(posedge clk or negedge rst_s0_w) begin
				if (!rst_s0_w)
					rst_s1_q[gr_i] <= 1'b0;
				else
					rst_s1_q[gr_i] <= 1'b1;
			end
		end
	endgenerate

	(* keep = "true", dont_touch = "true" *) reg [WS-1:0] bi_s_r [0:15];
	(* keep = "true", dont_touch = "true" *) reg [WS-1:0] bi_d_r [0:15];
	(* keep = "true", dont_touch = "true" *) reg [7:0] run_g, bi_nend_g, bi_nend_d_n_g;
	(* keep = "true", dont_touch = "true" *) reg r1_v_lo0, r1_v_lo1, r1_v_hi0, r1_v_hi1;
	(* keep = "true", dont_touch = "true" *) reg [WS-1:0] r1_i_lo0, r1_i_lo1, r1_i_hi0, r1_i_hi1;
	(* keep = "true", dont_touch = "true" *) reg [WPL-1:0] ce_lo0_r, ce_lo1_r, ce_hi0_r, ce_hi1_r;
	(* max_fanout = 16 *) reg r1_v;
	(* max_fanout = 16 *) reg [WS-1:0] r1_i;
	(* max_fanout = 16 *) reg [31:0] r1_s;
	(* max_fanout = 16 *) reg [67:0] r1_t1;
	(* max_fanout = 16 *) reg c_v;
	(* max_fanout = 16 *) reg [WS-1:0] c_i;
	(* max_fanout = 16 *) reg [31:0] c_s;
	(* max_fanout = 16 *) reg [35:0] c_r;
	wire [7:0] inv_a = ~a_s[31:24];	/* 255 - a */

	/*
	 * Per channel: the product d x (255 - a) (am_mul LAT=2, or LAT=3 on ASIC),
	 * then round(t / 255) as (t + 128 + ((t + 128) >> 8)) >> 8 registered in c_r (stage 2.5),
	 * then c_s + c_r, saturated (stage 3).
	 */
	wire [63:0] prod;
	(* keep = "true", max_fanout = 16 *) wire [31:0] b_out;
	wire [WS:0] bi_inc;
	wire bi_co_unused;

	am_add #(.W(WS + 1)) a_bi (.a(bi), .b({(WS + 1){1'b0}}), .ci(1'b1), .s(bi_inc), .co(bi_co_unused));
	wire [WS:0] bi_inc_s, bi_inc_d;
	wire [1:0] bi_sd_co_unused;
	am_add #(.W(WS + 1)) a_bi_s (.a(bi), .b({(WS + 1){1'b0}}), .ci(1'b1), .s(bi_inc_s), .co(bi_sd_co_unused[0]));
	am_add #(.W(WS + 1)) a_bi_d (.a(bi), .b({(WS + 1){1'b0}}), .ci(1'b1), .s(bi_inc_d), .co(bi_sd_co_unused[1]));

	wire [35:0] stage2_round;
	genvar c;
	generate
	for (c = 0; c < 4; c = c + 1) begin : g_ch
		wire [16:0] t1, t2;
		wire t1_co_unused, t2_co_unused;

		/* 3-stage 8x8 unsigned 4:2 CSA + am_add (LAT=3, max_fo <= 8 per bit, <= 10 cmos3/stage). */
		wire [7:0] ch_inv_a = (c == 0) ? a_inv_a0 : (c == 1) ? a_inv_a1 : (c == 2) ? a_inv_a2 : a_inv_a3;
		wire [7:0] ch_d = a_d[c*8 +: 8];
		wire [15:0] pp0 = {8'd0, {8{ch_inv_a[0]}} & ch_d};
		wire [15:0] pp1 = {7'd0, {8{ch_inv_a[1]}} & ch_d, 1'b0};
		wire [15:0] pp2 = {6'd0, {8{ch_inv_a[2]}} & ch_d, 2'b0};
		wire [15:0] pp3 = {5'd0, {8{ch_inv_a[3]}} & ch_d, 3'b0};
		wire [15:0] pp4 = {4'd0, {8{ch_inv_a[4]}} & ch_d, 4'b0};
		wire [15:0] pp5 = {3'd0, {8{ch_inv_a[5]}} & ch_d, 5'b0};
		wire [15:0] pp6 = {2'd0, {8{ch_inv_a[6]}} & ch_d, 6'b0};
		wire [15:0] pp7 = {1'd0, {8{ch_inv_a[7]}} & ch_d, 7'b0};

		wire [15:0] t_a = pp0 ^ pp1;
		wire [15:0] u_a = pp2 ^ pp3;
		wire [15:0] co_a = (pp0 & pp1) | (t_a & pp2);
		wire [15:0] cin_a = {co_a[14:0], 1'b0};
		wire [15:0] sp_a = t_a ^ u_a;
		wire [15:0] cv_a = (sp_a & cin_a) | (~sp_a & pp3);
		wire [15:0] w_m1_0 = sp_a ^ cin_a;
		wire [15:0] w_m1_1 = {cv_a[14:0], 1'b0};

		wire [15:0] t_b = pp4 ^ pp5;
		wire [15:0] u_b = pp6 ^ pp7;
		wire [15:0] co_b = (pp4 & pp5) | (t_b & pp6);
		wire [15:0] cin_b = {co_b[14:0], 1'b0};
		wire [15:0] sp_b = t_b ^ u_b;
		wire [15:0] cv_b = (sp_b & cin_b) | (~sp_b & pp7);
		wire [15:0] w_m1_2 = sp_b ^ cin_b;
		wire [15:0] w_m1_3 = {cv_b[14:0], 1'b0};

		reg [15:0] m1_pp0, m1_pp1, m1_pp2, m1_pp3;
		wire [15:0] t_c = m1_pp0 ^ m1_pp1;
		wire [15:0] u_c = m1_pp2 ^ m1_pp3;
		wire [15:0] co_c = (m1_pp0 & m1_pp1) | (t_c & m1_pp2);
		wire [15:0] cin_c = {co_c[14:0], 1'b0};
		wire [15:0] sp_c = t_c ^ u_c;
		wire [15:0] cv_c = (sp_c & cin_c) | (~sp_c & m1_pp3);
		wire [15:0] w_m2_s = sp_c ^ cin_c;
		wire [15:0] w_m2_c = {cv_c[14:0], 1'b0};

		reg [15:0] m2_s_r, m2_c_r, m3_p_r;
		wire [15:0] w_m3_sum;
		wire m3_co_unused;
		am_add #(.W(16)) u_madd (.a(m2_s_r), .b(m2_c_r), .ci(1'b0), .s(w_m3_sum), .co(m3_co_unused));
		always @(posedge clk) begin
			m1_pp0 <= w_m1_0;
			m1_pp1 <= w_m1_1;
			m1_pp2 <= w_m1_2;
			m1_pp3 <= w_m1_3;
			m2_s_r <= w_m2_s;
			m2_c_r <= w_m2_c;
			m3_p_r <= w_m3_sum;
		end
		assign prod[c*16 +: 16] = m3_p_r;
		wire m3_unused = m3_co_unused;
		am_add #(.W(17)) a_t1 (.a({1'b0, prod[c*16 +: 16]}), .b(17'd128), .ci(1'b0), .s(t1), .co(t1_co_unused));
		am_add #(.W(17)) a_t2 (.a(r1_t1[c*17 +: 17]), .b({8'd0, r1_t1[c*17 + 8 +: 9]}), .ci(1'b0), .s(t2), .co(t2_co_unused));
		assign stage2_round[c*9 +: 9] = t2[16:8];

		wire [7:0] sum8;
		wire sum8_co;
		am_add #(.W(8)) a_s (.a(c_s[c*8 +: 8]), .b(c_r[c*9 +: 8]), .ci(1'b0), .s(sum8), .co(sum8_co));
		/* Fast carry-out using OR propagate (2 cmos3 levels vs 3 for XOR) to meet <= 12 cmos3 */
		wire [7:0] cs_c = c_s[c*8 +: 8];
		wire [7:0] cr_c = c_r[c*9 +: 8];
		wire [7:0] cg0 = cs_c & cr_c;
		wire [7:0] cp0 = cs_c | cr_c;
		wire cg1_0 = cg0[1] | (cp0[1] & cg0[0]);
		wire cg1_1 = cg0[3] | (cp0[3] & cg0[2]);
		wire cp1_1 = cp0[3] & cp0[2];
		wire cg1_2 = cg0[5] | (cp0[5] & cg0[4]);
		wire cg1_3 = cg0[7] | (cp0[7] & cg0[6]);
		wire cp1_3 = cp0[7] & cp0[6];
		wire cg2_0 = cg1_1 | (cp1_1 & cg1_0);
		wire cg2_1 = cg1_3 | (cp1_3 & cg1_2);
		wire cp2_1 = cp1_3 & (cp0[5] & cp0[4]);
		wire sat = cg2_1 | (cp2_1 & cg2_0) | c_r[c*9 + 8];
		assign b_out[c*8 +: 8] = sum8 | {8{sat}};

		wire unused_ok = &{1'b0, t1_co_unused, t2_co_unused, sum8_co, t2[7:0], m3_unused};
	end
	endgenerate

	(* keep = "true" *) wire take_word = run && (bi != WPL_V);

	/* Sliced output registers for fanout control (<= 16 per enable in cmos3) */
	genvar oi;
	generate
		for (oi = 0; oi < WPL; oi = oi + 1) begin : g_out
			wire rst_out_n = rst_s1_q[10 + (oi / 2)];
			always @(posedge clk or negedge rst_out_n) begin
				if (!rst_out_n) begin
					ce_lo0_r[oi] <= 1'b0;
					ce_lo1_r[oi] <= 1'b0;
					ce_hi0_r[oi] <= 1'b0;
					ce_hi1_r[oi] <= 1'b0;
				end else begin
					ce_lo0_r[oi] <= r1_v_lo0 && (r1_i_lo0 == oi[WS-1:0]);
					ce_lo1_r[oi] <= r1_v_lo1 && (r1_i_lo1 == oi[WS-1:0]);
					ce_hi0_r[oi] <= r1_v_hi0 && (r1_i_hi0 == oi[WS-1:0]);
					ce_hi1_r[oi] <= r1_v_hi1 && (r1_i_hi1 == oi[WS-1:0]);
				end
			end
			(* equivalent_register_removal = "no" *) reg [7:0] w_lo0, w_lo1, w_hi0, w_hi1;
			always @(posedge clk) begin
				if (ce_lo0_r[oi]) w_lo0 <= b_out[7:0];
				if (ce_lo1_r[oi]) w_lo1 <= b_out[15:8];
				if (ce_hi0_r[oi]) w_hi0 <= b_out[23:16];
				if (ce_hi1_r[oi]) w_hi1 <= b_out[31:24];
			end
			assign out[oi*32 +: 8]      = w_lo0;
			assign out[oi*32 + 8 +: 8]  = w_lo1;
			assign out[oi*32 + 16 +: 8] = w_hi0;
			assign out[oi*32 + 24 +: 8] = w_hi1;
		end
	endgenerate

	/* Slice input word mux into 2-bit chunks (16 slices) on ASIC so bi_s_r/bi_d_r fanout <= 12 */
	wire [31:0] sel_src;
	wire [31:0] sel_dst;
	genvar mxi;
	generate
		for (mxi = 0; mxi < 16; mxi = mxi + 1) begin : g_in_mux
			wire [WS-1:0] bi_s = bi_s_r[mxi];
			wire [WS-1:0] bi_d = bi_d_r[mxi];
			assign sel_src[mxi*2 +: 2] = src[{bi_s, mxi[3:0], 1'b0} +: 2];
			assign sel_dst[mxi*2 +: 2] = dst[{bi_d, mxi[3:0], 1'b0} +: 2];
		end
	endgenerate

	wire [7:0] take_word_g;
	wire [7:0] bi_s_inc_g;
	genvar bgi;
	generate
		for (bgi = 0; bgi < 8; bgi = bgi + 1) begin : g_bi_grp
			wire rst_grp_n = rst_s1_q[2 + bgi];
			wire [WS-1:0] bi_g_inc0, bi_g_inc1, bi_d_inc0, bi_d_inc1;
			wire [3:0] bi_g_co;
			am_add #(.W(WS)) a_bi_g0 (.a(bi_s_r[2*bgi]),   .b({WS{1'b0}}), .ci(1'b1), .s(bi_g_inc0), .co(bi_g_co[0]));
			am_add #(.W(WS)) a_bi_g1 (.a(bi_s_r[2*bgi+1]), .b({WS{1'b0}}), .ci(1'b1), .s(bi_g_inc1), .co(bi_g_co[1]));
			am_add #(.W(WS)) a_bi_d0 (.a(bi_d_r[2*bgi]),   .b({WS{1'b0}}), .ci(1'b1), .s(bi_d_inc0), .co(bi_g_co[2]));
			am_add #(.W(WS)) a_bi_d1 (.a(bi_d_r[2*bgi+1]), .b({WS{1'b0}}), .ci(1'b1), .s(bi_d_inc1), .co(bi_g_co[3]));
			assign bi_s_inc_g[bgi] = &bi_g_co;
			assign take_word_g[bgi] = run_g[bgi] && bi_nend_g[bgi];
			(* keep = "true" *) wire tw_s = run_g[bgi] && bi_nend_g[bgi];
			(* keep = "true" *) wire tw_d = run_g[bgi] && !bi_nend_d_n_g[bgi];
			always @(posedge clk or negedge rst_grp_n) begin
				if (!rst_grp_n) begin
					run_g[bgi] <= 1'b0;
					bi_nend_g[bgi] <= 1'b1;
					bi_nend_d_n_g[bgi] <= 1'b0;
					bi_s_r[2*bgi]   <= {WS{1'b0}};
					bi_s_r[2*bgi+1] <= {WS{1'b0}};
					bi_d_r[2*bgi]   <= {WS{1'b0}};
					bi_d_r[2*bgi+1] <= {WS{1'b0}};
				end else begin
					if (go)
						run_g[bgi] <= 1'b1;
					else if (run_g[bgi] && !bi_nend_g[bgi])
						run_g[bgi] <= 1'b0;

					if (tw_s) begin
						bi_s_r[2*bgi]   <= bi_g_inc0;
						bi_s_r[2*bgi+1] <= bi_g_inc1;
					end
					if (tw_d) begin
						bi_d_r[2*bgi]   <= bi_d_inc0;
						bi_d_r[2*bgi+1] <= bi_d_inc1;
					end
					if (run_g[bgi]) begin
						if (take_word_g[bgi]) begin
							bi_nend_g[bgi]     <= (bi_s_r[2*bgi] != (WPL_V[WS-1:0] - {{(WS-1){1'b0}}, 1'b1}));
							bi_nend_d_n_g[bgi] <= (bi_s_r[2*bgi] == (WPL_V[WS-1:0] - {{(WS-1){1'b0}}, 1'b1}));
						end else begin
							bi_nend_g[bgi]     <= 1'b1;
							bi_nend_d_n_g[bgi] <= 1'b0;
						end
					end
				end
			end
		end
	endgenerate

	wire rst_ctl_a_n = rst_s1_q[0];
	wire rst_ctl_b_n = rst_s1_q[1];

	always @(posedge clk or negedge rst_ctl_a_n) begin
		if (!rst_ctl_a_n) begin
			run <= 1'b0;
			done <= 1'b0;
			bi <= {(WS + 1){1'b0}};
			a_v <= 1'b0;
			m1_v <= 1'b0;
			m2_v <= 1'b0;
			m3_v <= 1'b0;
		end else begin
			done <= 1'b0;
			if (go)
				run <= 1'b1;
			else if (run && bi == WPL_V && !a_v && !m1_v && !m2_v && !m3_v && !r1_v && !c_v)
				run <= 1'b0;

			if (run) begin
				a_v <= bi != WPL_V;
				if (take_word) begin
					bi <= bi_inc;
				end
				m1_v <= a_v;
				m2_v <= m1_v;
				m3_v <= m2_v;
				if (bi == WPL_V && !a_v && !m1_v && !m2_v && !m3_v && !r1_v && !c_v) begin
					bi <= {(WS + 1){1'b0}};
					done <= 1'b1;
				end
			end
		end
	end

	always @(posedge clk or negedge rst_ctl_b_n) begin
		if (!rst_ctl_b_n) begin
			r1_v_lo0 <= 1'b0;
			r1_v_lo1 <= 1'b0;
			r1_v_hi0 <= 1'b0;
			r1_v_hi1 <= 1'b0;
			r1_v <= 1'b0;
			c_v <= 1'b0;
		end else begin
			if (run) begin
				r1_v <= m3_v;
				r1_v_lo0 <= m3_v;
				r1_v_lo1 <= m3_v;
				r1_v_hi0 <= m3_v;
				r1_v_hi1 <= m3_v;
			end
			c_v <= !go && run && r1_v;
		end
	end

	/* Free-running datapath registers in separate always block (no rst_n CE!) */
	always @(posedge clk) begin
		a_s <= sel_src;
		a_d <= sel_dst;
		a_i <= bi[WS-1:0];
		a_inv_a0 <= ~sel_src[31:24];
		a_inv_a1 <= ~sel_src[31:24];
		a_inv_a2 <= ~sel_src[31:24];
		a_inv_a3 <= ~sel_src[31:24];
		m3_s <= m2_s;
		m3_i <= m2_i;
		r1_s <= m3_s;
		r1_i <= m3_i;
		r1_i_lo0 <= m3_i;
		r1_i_lo1 <= m3_i;
		r1_i_hi0 <= m3_i;
		r1_i_hi1 <= m3_i;
		m1_s <= a_s;
		m1_i <= a_i;
		m2_s <= m1_s;
		m2_i <= m1_i;
		r1_t1 <= {g_ch[3].t1, g_ch[2].t1, g_ch[1].t1, g_ch[0].t1};
		c_s <= r1_s;
		c_i <= r1_i;
		c_r <= stage2_round;
	end

	wire unused_ok = &{1'b0, bi_co_unused, bi_sd_co_unused, inv_a, bi_s_inc_g};
endmodule

`default_nettype wire
