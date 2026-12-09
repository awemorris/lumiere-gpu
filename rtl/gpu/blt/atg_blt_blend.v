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

(* keep_hierarchy = "yes" *)
module atg_blt_blend #(
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5	/* log2(LINE_BYTES) */
) (
	input wire clk,
	input wire rst_n,
	input wire go,
	input wire go_b,
	input wire go_c,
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
`ifdef SYNTH_ASIC
	reg m3_v;
	reg [WS-1:0] m3_i;
	reg [31:0] m3_s;
	(* keep = "true", dont_touch = "true" *) reg [7:0] a_inv_a0, a_inv_a1, a_inv_a2, a_inv_a3;
	(* keep = "true", dont_touch = "true" *) reg [WS-1:0] bi_s_r [0:15];
	(* keep = "true", dont_touch = "true" *) reg [WS-1:0] bi_d_r [0:15];
	(* keep = "true", dont_touch = "true" *) reg [15:0] run_g, bi_nend_g;
	(* keep = "true", dont_touch = "true" *) reg run_out_lo, run_out_hi;
	(* keep = "true", dont_touch = "true" *) reg c_v_lo, c_v_hi;
	(* keep = "true", dont_touch = "true" *) reg [WS-1:0] c_i_lo, c_i_hi;
`endif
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
	(* keep = "true", dont_touch = "true", max_fanout = 16 *) wire [31:0] b_out;
	wire [WS:0] bi_inc;
	wire bi_co_unused;

	am_add #(.W(WS + 1)) a_bi (.a(bi), .b({(WS + 1){1'b0}}), .ci(1'b1), .s(bi_inc), .co(bi_co_unused));
`ifdef SYNTH_ASIC
	wire [WS:0] bi_inc_s, bi_inc_d;
	wire [1:0] bi_sd_co_unused;
	am_add #(.W(WS + 1)) a_bi_s (.a(bi), .b({(WS + 1){1'b0}}), .ci(1'b1), .s(bi_inc_s), .co(bi_sd_co_unused[0]));
	am_add #(.W(WS + 1)) a_bi_d (.a(bi), .b({(WS + 1){1'b0}}), .ci(1'b1), .s(bi_inc_d), .co(bi_sd_co_unused[1]));
`endif

	wire [35:0] stage2_round;
	genvar c;
	generate
	for (c = 0; c < 4; c = c + 1) begin : g_ch
		wire [16:0] t1, t2;
		wire [8:0] sum;
		wire t1_co_unused, t2_co_unused, sum_co_unused;

`ifdef SYNTH_ASIC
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
`else
		am_mul #(.AW(8), .BW(8), .SIGNED(0), .LAT(2)) m_p (.clk(clk), .en(1'b1), .a(a_d[c*8 +: 8]), .b(inv_a),
			.p(prod[c*16 +: 16]));
`endif
		am_add #(.W(17)) a_t1 (.a({1'b0, prod[c*16 +: 16]}), .b(17'd128), .ci(1'b0), .s(t1), .co(t1_co_unused));
		am_add #(.W(17)) a_t2 (.a(r1_t1[c*17 +: 17]), .b({8'd0, r1_t1[c*17 + 8 +: 9]}), .ci(1'b0), .s(t2), .co(t2_co_unused));
		assign stage2_round[c*9 +: 9] = t2[16:8];

		am_add #(.W(9)) a_s (.a({1'b0, c_s[c*8 +: 8]}), .b(c_r[c*9 +: 9]), .ci(1'b0), .s(sum), .co(sum_co_unused));
		assign b_out[c*8 +: 8] = sum[8] ? 8'hFF : sum[7:0];

`ifdef SYNTH_ASIC
		wire unused_ok = &{1'b0, t1_co_unused, t2_co_unused, sum_co_unused, t2[7:0], m3_unused};
`else
		wire unused_ok = &{1'b0, t1_co_unused, t2_co_unused, sum_co_unused, t2[7:0]};
`endif
	end
	endgenerate

	(* keep = "true", dont_touch = "true" *) wire rst_blend_high = !rst_n;
`ifdef SYNTH_ASIC
	(* keep = "true", dont_touch = "true" *) wire go_n0 = ~go;
	(* keep = "true", dont_touch = "true" *) wire go_n1 = ~go;
	(* keep = "true", dont_touch = "true" *) wire go_n2 = ~go;
	(* keep = "true", dont_touch = "true" *) wire go_n3 = ~go;
	(* keep = "true", dont_touch = "true" *) wire go_ctl_b  = ~go_n0;
	(* keep = "true", dont_touch = "true" *) wire go_out_lo = ~go_n0;
	(* keep = "true", dont_touch = "true" *) wire go_out_hi = ~go_n0;
	(* keep = "true", dont_touch = "true" *) wire [15:0] go_gb = {
		~go_n3, ~go_n3, ~go_n3, ~go_n3,
		~go_n2, ~go_n2, ~go_n2, ~go_n2,
		~go_n1, ~go_n1, ~go_n1, ~go_n1,
		~go_n1, ~go_n0, ~go_n0, ~go_n0
	};
`endif
	(* keep = "true" *) wire take_word = run && (bi != WPL_V);

	/* Sliced output registers for fanout control (<= 16 per enable) */
	genvar oi;
	generate
		for (oi = 0; oi < WPL; oi = oi + 1) begin : g_out
`ifdef SYNTH_ASIC
			(* keep = "true" *) wire ce_lo = !go_out_lo && run_out_lo && c_v_lo && (c_i_lo == oi[WS-1:0]);
			(* keep = "true" *) wire ce_hi = !go_out_hi && run_out_hi && c_v_hi && (c_i_hi == oi[WS-1:0]);
			(* keep = "true" *) wire ce_hi2 = !go_out_hi && run_out_hi && c_v_hi && (c_i_hi == oi[WS-1:0]);
`else
			(* keep = "true" *) wire ce_lo = !go_c && run && c_v && (c_i == oi[WS-1:0]);
			(* keep = "true" *) wire ce_hi = !go_b && run && c_v && (c_i == oi[WS-1:0]);
			(* keep = "true" *) wire ce_hi2 = !go_b && run && c_v && (c_i == oi[WS-1:0]);
`endif
			(* equivalent_register_removal = "no", max_fanout = 16 *) reg [15:0] w_lo;
			(* equivalent_register_removal = "no", max_fanout = 16 *) reg [15:0] w_hi;
			always @(posedge clk) begin
				if (ce_lo)
					w_lo <= b_out[15:0];
				if (ce_hi)
					w_hi[7:0] <= b_out[23:16];
				if (ce_hi2)
					w_hi[15:8] <= b_out[31:24];
			end
			assign out[oi*32 +: 16] = w_lo;
			assign out[oi*32 + 16 +: 16] = w_hi;
		end
	endgenerate

	/* Slice input word mux into 2-bit chunks (16 slices) on ASIC so bi_s_r/bi_d_r fanout <= 8 */
	wire [31:0] sel_src;
	wire [31:0] sel_dst;
	genvar mxi;
`ifdef SYNTH_KINTEX7
	genvar mbi;
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar mbi;
`endif
	generate
`ifdef SYNTH_ASIC
		for (mxi = 0; mxi < 16; mxi = mxi + 1) begin : g_in_mux
			wire [WS-1:0] bi_s = bi_s_r[mxi];
			wire [WS-1:0] bi_d = bi_d_r[mxi];
			assign sel_src[mxi*2 +: 2] = src[{bi_s, mxi[3:0], 1'b0} +: 2];
			assign sel_dst[mxi*2 +: 2] = dst[{bi_d, mxi[3:0], 1'b0} +: 2];
		end
`else
		for (mxi = 0; mxi < 8; mxi = mxi + 1) begin : g_in_mux
			wire [WS-1:0] bi_s, bi_d;
`ifdef SYNTH_KINTEX7
			for (mbi = 0; mbi < WS; mbi = mbi + 1) begin : g_bibuf
				LUT1 #(.INIT(2'b10)) u_bs (.I0(bi[mbi]), .O(bi_s[mbi]));
				LUT1 #(.INIT(2'b10)) u_bd (.I0(bi[mbi]), .O(bi_d[mbi]));
			end
`elsif SYNTH_KINTEX_ULTRASCALE
			for (mbi = 0; mbi < WS; mbi = mbi + 1) begin : g_bibuf
				assign bi_s[mbi] = bi[mbi];
				assign bi_d[mbi] = bi[mbi];
			end
`else
			assign bi_s = bi[WS-1:0];
			assign bi_d = bi[WS-1:0];
`endif
			assign sel_src[mxi*4 +: 4] = src[{bi_s, mxi[2:0], 2'b00} +: 4];
			assign sel_dst[mxi*4 +: 4] = dst[{bi_d, mxi[2:0], 2'b00} +: 4];
		end
`endif
	endgenerate

`ifdef SYNTH_ASIC
	wire [15:0] take_word_g;
	wire [15:0] bi_s_inc_g;
	genvar bgi;
	generate
		for (bgi = 0; bgi < 16; bgi = bgi + 1) begin : g_bi_grp
			wire [WS-1:0] bi_g_inc;
			wire bi_g_co;
			am_add #(.W(WS)) a_bi_g (.a(bi_s_r[bgi]), .b({WS{1'b0}}), .ci(1'b1), .s(bi_g_inc), .co(bi_g_co));
			assign bi_s_inc_g[bgi] = bi_g_co;
			assign take_word_g[bgi] = run_g[bgi] && bi_nend_g[bgi];
			always @(posedge clk or posedge rst_blend_high) begin
				if (rst_blend_high) begin
					run_g[bgi] <= 1'b0;
					bi_nend_g[bgi] <= 1'b0;
					bi_s_r[bgi] <= {WS{1'b0}};
					bi_d_r[bgi] <= {WS{1'b0}};
				end else if (go_gb[bgi]) begin
					run_g[bgi] <= 1'b1;
					bi_nend_g[bgi] <= 1'b1;
					bi_s_r[bgi] <= {WS{1'b0}};
					bi_d_r[bgi] <= {WS{1'b0}};
				end else if (run_g[bgi]) begin
					if (take_word_g[bgi]) begin
						bi_s_r[bgi] <= bi_g_inc;
						bi_d_r[bgi] <= bi_g_inc;
						bi_nend_g[bgi] <= (bi_s_r[bgi] != (WPL_V[WS-1:0] - {{(WS-1){1'b0}}, 1'b1}));
					end
					if (bi == WPL_V && !a_v && !m1_v && !m2_v && !m3_v && !r1_v && !(bgi < 8 ? c_v_lo : c_v_hi)) begin
						run_g[bgi] <= 1'b0;
					end
				end
			end
		end
	endgenerate
`endif

	always @(posedge clk or posedge rst_blend_high) begin
		if (rst_blend_high) begin
			run <= 1'b0;
			done <= 1'b0;
			bi <= {(WS + 1){1'b0}};
			a_v <= 1'b0;
			m1_v <= 1'b0;
			m2_v <= 1'b0;
`ifdef SYNTH_ASIC
			m3_v <= 1'b0;
			run_out_lo <= 1'b0;
			run_out_hi <= 1'b0;
			c_v_lo <= 1'b0;
			c_v_hi <= 1'b0;
`endif
			r1_v <= 1'b0;
			c_v <= 1'b0;
		end else begin
			done <= 1'b0;
`ifdef SYNTH_ASIC
			if (go_ctl_b) begin
`else
			if (go) begin
`endif
				run <= 1'b1;
				bi <= {(WS + 1){1'b0}};
				a_v <= 1'b0;
				m1_v <= 1'b0;
				m2_v <= 1'b0;
`ifdef SYNTH_ASIC
				m3_v <= 1'b0;
				run_out_lo <= 1'b1;
				run_out_hi <= 1'b1;
				c_v_lo <= 1'b0;
				c_v_hi <= 1'b0;
`endif
				r1_v <= 1'b0;
				c_v <= 1'b0;
			end else if (run) begin
				/* Stage 1: take word bi. */
				a_v <= bi != WPL_V;
				if (take_word) begin
					bi <= bi_inc;
				end
				/* Stage 1.1: am_mul pipeline match */
				m1_v <= a_v;
				/* Stage 1.2: am_mul pipeline match */
				m2_v <= m1_v;
`ifdef SYNTH_ASIC
				m3_v <= m2_v;
				r1_v <= m3_v;
				if (bi == WPL_V && !a_v && !m1_v && !m2_v && !m3_v && !r1_v && !c_v) begin
					run <= 1'b0;
					run_out_lo <= 1'b0;
					run_out_hi <= 1'b0;
					done <= 1'b1;
				end
`else
				/* Stage 2.1: register prod + 128 (Post-DSP LUT <= 1) */
				r1_v <= m2_v;
				if (bi == WPL_V && !a_v && !m1_v && !m2_v && !r1_v && !c_v) begin
					run <= 1'b0;
					done <= 1'b1;
				end
`endif
			end
`ifdef SYNTH_ASIC
			c_v <= !go_ctl_b && run && r1_v;
			c_v_lo <= !go_ctl_b && run && r1_v;
			c_v_hi <= !go_ctl_b && run && r1_v;
`else
			c_v <= !go && run && r1_v;
`endif
		end
	end

	/* Free-running datapath registers in separate always block (no rst_blend_high CE!) */
	always @(posedge clk) begin
		a_s <= sel_src;
		a_d <= sel_dst;
		a_i <= bi[WS-1:0];
`ifdef SYNTH_ASIC
		a_inv_a0 <= ~sel_src[31:24];
		a_inv_a1 <= ~sel_src[31:24];
		a_inv_a2 <= ~sel_src[31:24];
		a_inv_a3 <= ~sel_src[31:24];
		m3_s <= m2_s;
		m3_i <= m2_i;
		r1_s <= m3_s;
		r1_i <= m3_i;
		c_i_lo <= r1_i;
		c_i_hi <= r1_i;
`else
		r1_s <= m2_s;
		r1_i <= m2_i;
`endif
		m1_s <= a_s;
		m1_i <= a_i;
		m2_s <= m1_s;
		m2_i <= m1_i;
		r1_t1 <= {g_ch[3].t1, g_ch[2].t1, g_ch[1].t1, g_ch[0].t1};
		c_s <= r1_s;
		c_i <= r1_i;
		c_r <= stage2_round;
	end

`ifdef SYNTH_ASIC
	wire unused_ok = &{1'b0, bi_co_unused, bi_sd_co_unused, inv_a, bi_s_inc_g};
`else
	wire unused_ok = &{1'b0, bi_co_unused};
`endif
endmodule

`default_nettype wire
