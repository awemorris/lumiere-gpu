/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_dc_tgen: The DC's timing generator in the pixel clock: h/v counters,
 * DE/HSYNC/VSYNC, pixel pop from the FIFO, format conversion to RGB888,
 * the test pattern, frame start and vsync events.  See
 * spec/gpu/dc/atg_dc_tgen.md.
 *
 * A line is H_ACTIVE pixels, then the front porch, the sync and the back
 * porch; a frame is V_ACTIVE lines, then the same in lines.  Pixel (0, 0)
 * is the first active one.  SYNC_POL[0]/[1] = 1 makes HSYNC/VSYNC active
 * high.  The timing words are quasi-static (atg_dc_regs §7): the bounds
 * are registered once more here and must be stable while enable is 1.
 *
 * While enable is 0 the counters wait at the first pixel of the vsync line
 * (h = 0, v = V_ACTIVE + V_FP) and the outputs are idle (DE 0, syncs
 * inactive, black), so a frame always starts with a vsync: vsync_toggle
 * toggles at the start of each vsync, frame_toggle at the start of the
 * back porch (the DMA starts the frame there; it has the back porch to
 * fill the FIFO).  During the vsync lines the FIFO is drained: pixels left
 * from a frame the DMA did not finish in time (or that did not fit the
 * active area) are dropped, so each frame starts aligned.
 *
 * During DE a pixel is popped each cycle (not in TEST_PATTERN, which reads
 * no memory); an empty FIFO gives black and toggles underflow_toggle.
 * Formats: 0 BGRA8 (memory bytes B, G, R, A), 1 RGBA8, 2 RGB565 in the low
 * 16 bits (channels widened by repeating their top bits).
 *
 * The test pattern: eight vertical bars of H_ACTIVE / 8 pixels (white,
 * yellow, cyan, green, magenta, red, blue, black) and a white border of
 * one pixel around the active area.
 *
 * Outputs are registered: rgb, de, hs and vs of a pixel come out together
 * one cycle after its counters.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_dc_tgen (
	input wire clk,
	input wire rst_n,
	input wire enable,
	input wire test_pattern,
	input wire [1:0] format,
	input wire [287:0] timing,
	input wire px_valid,
`ifdef SYNTH_ASIC
	input wire [6:0] px_valid_vec,
`endif
	output wire px_ready,
	input wire [31:0] px_data,
	(* max_fanout = 16 *) output reg [23:0] rgb,
	(* max_fanout = 16 *) output reg de,
	(* max_fanout = 16 *) output reg hs,
	(* max_fanout = 16 *) output reg vs,
	(* max_fanout = 16 *) output reg frame_toggle,
	(* max_fanout = 16 *) output reg vsync_toggle,
	(* max_fanout = 16 *) output reg underflow_toggle,
	output wire [11:0] line,
`ifdef SYNTH_ASIC
	output wire [11:0] line_p2,
`endif
	/* Extended WSI / VRR ports (ws002-p010) */
	input wire vrr_en,
	input wire flip_ready,
	input wire [11:0] vrr_vmax,
	output wire [11:0] col,
	output reg [29:0] rgb10
);
	/* The timing words (12 bits used of each). */
	wire [11:0] t_ha = timing[11:0];
	wire [11:0] t_hfp = timing[43:32];
	wire [11:0] t_hs = timing[75:64];
	wire [11:0] t_hbp = timing[107:96];
	wire [11:0] t_va = timing[139:128];
	wire [11:0] t_vfp = timing[171:160];
	wire [11:0] t_vs = timing[203:192];
	wire [11:0] t_vbp = timing[235:224];
	wire [1:0] t_pol = timing[257:256];


`ifdef SYNTH_KINTEX7
	wire tgen_rst_high;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h1)) u_tgen_rst_h (.I0(rst_n), .O(tgen_rst_high));
	wire [7:0] tgen_rst_m;
	wire [63:0] tgen_rst_b;
	genvar gi_tr;
	generate
		for (gi_tr = 0; gi_tr < 8; gi_tr = gi_tr + 1) begin : g_tr_mid
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_trm (.I0(tgen_rst_high), .O(tgen_rst_m[gi_tr]));
		end
		for (gi_tr = 0; gi_tr < 64; gi_tr = gi_tr + 1) begin : g_tr_leaf
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_trl (.I0(tgen_rst_m[gi_tr >> 3]), .O(tgen_rst_b[gi_tr]));
		end
	endgenerate
`else
	wire tgen_rst_high = ~rst_n;
	wire [63:0] tgen_rst_b = {64{tgen_rst_high}};
`endif

`ifdef SYNTH_KINTEX7
	reg vrr_en_q, flip_ready_q;
	reg [11:0] vrr_vmax_q;
	always @(posedge clk or posedge tgen_rst_b[0]) begin
		if (tgen_rst_b[0]) begin
			vrr_en_q <= 1'b0;
			flip_ready_q <= 1'b0;
			vrr_vmax_q <= 12'd0;
		end else begin
			vrr_en_q <= vrr_en;
			flip_ready_q <= flip_ready;
			vrr_vmax_q <= vrr_vmax;
		end
	end
	wire d_vrr_en = vrr_en_q;
	wire d_flip_ready = flip_ready_q;
	wire [11:0] d_vrr_vmax = vrr_vmax_q;
`elsif SYNTH_KINTEX_ULTRASCALE
	reg vrr_en_q, flip_ready_q;
	reg [11:0] vrr_vmax_q;
	always @(posedge clk or posedge tgen_rst_b[1]) begin
		if (tgen_rst_b[1]) begin
			vrr_en_q <= 1'b0;
			flip_ready_q <= 1'b0;
			vrr_vmax_q <= 12'd0;
		end else begin
			vrr_en_q <= vrr_en;
			flip_ready_q <= flip_ready;
			vrr_vmax_q <= vrr_vmax;
		end
	end
	wire d_vrr_en = vrr_en_q;
	wire d_flip_ready = flip_ready_q;
	wire [11:0] d_vrr_vmax = vrr_vmax_q;
`elsif SYNTH_ASIC
	reg vrr_en_q, flip_ready_q, vrr_vmax_nz_lo, vrr_vmax_nz_hi;
	reg [11:0] vrr_vmax_q;
	always @(posedge clk or posedge tgen_rst_b[2]) begin
		if (tgen_rst_b[2]) begin
			vrr_en_q <= 1'b0;
			flip_ready_q <= 1'b0;
			vrr_vmax_nz_lo <= 1'b0;
			vrr_vmax_nz_hi <= 1'b0;
			vrr_vmax_q <= 12'd0;
		end else begin
			vrr_en_q <= vrr_en;
			flip_ready_q <= flip_ready;
			vrr_vmax_nz_lo <= (vrr_vmax != 12'd0);
			vrr_vmax_nz_hi <= (vrr_vmax != 12'd0);
			vrr_vmax_q <= vrr_vmax;
		end
	end
	wire d_vrr_en = vrr_en_q;
	wire d_flip_ready = flip_ready_q;
	wire [11:0] d_vrr_vmax = vrr_vmax_q;
`else
	wire d_vrr_en = vrr_en;
	wire d_flip_ready = flip_ready;
	wire [11:0] d_vrr_vmax = vrr_vmax;
`endif

	/* The bounds, registered. */
	reg [11:0] ha, hss, hse, hlast, va, vss, vse, vlast, bar_w;
	reg [1:0] pol;

	/* 2-stage pipelined timing computation (Rule 1: at most 1 adder per stage) */
	wire [11:0] p1_hss_w, p1_hshbp_m1_w, p1_vss_w, p1_vsvbp_m1_w;
	wire [11:0] h_csa_s = ~(t_hs ^ t_hbp);
	wire [11:0] h_csa_c = {t_hs[10:0] | t_hbp[10:0], 1'b0};
	wire [11:0] v_csa_s = ~(t_vs ^ t_vbp);
	wire [11:0] v_csa_c = {t_vs[10:0] | t_vbp[10:0], 1'b0};
	wire [3:0] p1_co_unused;
	am_add #(.W(12)) u_p1_hss   (.a(t_ha),    .b(t_hfp),   .ci(1'b0), .s(p1_hss_w),      .co(p1_co_unused[0]));
	am_add #(.W(12)) u_p1_hshbp (.a(h_csa_s), .b(h_csa_c), .ci(1'b0), .s(p1_hshbp_m1_w), .co(p1_co_unused[1]));
	am_add #(.W(12)) u_p1_vss   (.a(t_va),    .b(t_vfp),   .ci(1'b0), .s(p1_vss_w),      .co(p1_co_unused[2]));
	am_add #(.W(12)) u_p1_vsvbp (.a(v_csa_s), .b(v_csa_c), .ci(1'b0), .s(p1_vsvbp_m1_w), .co(p1_co_unused[3]));

	reg [11:0] p1_ha, p1_hss, p1_hs, p1_hshbp_m1;
	reg [11:0] p1_va, p1_vss, p1_vs, p1_vsvbp_m1;
	reg [1:0]  p1_pol;
	always @(posedge clk or posedge tgen_rst_b[3]) begin
		if (tgen_rst_b[3]) begin
			p1_ha       <= 12'd0;
			p1_hss      <= 12'd0;
			p1_hs       <= 12'd0;
			p1_hshbp_m1 <= 12'd0;
			p1_va       <= 12'd0;
			p1_vss      <= 12'd0;
			p1_vs       <= 12'd0;
			p1_vsvbp_m1 <= 12'd0;
			p1_pol      <= 2'd0;
		end else begin
			p1_ha       <= t_ha;
			p1_hss      <= p1_hss_w;
			p1_hs       <= t_hs;
			p1_hshbp_m1 <= p1_hshbp_m1_w;
			p1_va       <= t_va;
			p1_vss      <= p1_vss_w;
			p1_vs       <= t_vs;
			p1_vsvbp_m1 <= p1_vsvbp_m1_w;
			p1_pol      <= t_pol;
		end
	end

	wire [11:0] p2_hse_w, p2_hlast_w, p2_vse_w, p2_vlast_w;
	wire [3:0] p2_co_unused;
	am_add #(.W(12)) u_p2_hse   (.a(p1_hss), .b(p1_hs),       .ci(1'b0), .s(p2_hse_w),   .co(p2_co_unused[0]));
	am_add #(.W(12)) u_p2_hlast (.a(p1_hss), .b(p1_hshbp_m1), .ci(1'b0), .s(p2_hlast_w), .co(p2_co_unused[1]));
	am_add #(.W(12)) u_p2_vse   (.a(p1_vss), .b(p1_vs),       .ci(1'b0), .s(p2_vse_w),   .co(p2_co_unused[2]));
	am_add #(.W(12)) u_p2_vlast (.a(p1_vss), .b(p1_vsvbp_m1), .ci(1'b0), .s(p2_vlast_w), .co(p2_co_unused[3]));

	always @(posedge clk or posedge tgen_rst_b[4]) begin
		if (tgen_rst_b[4]) begin
			ha    <= 12'd0;
			hss   <= 12'd0;
			hse   <= 12'd0;
			hlast <= 12'd0;
			va    <= 12'd0;
			vss   <= 12'd0;
			vse   <= 12'd0;
			vlast <= 12'd0;
			bar_w <= 12'd0;
			pol   <= 2'd0;
		end else begin
			ha    <= p1_ha;
			hss   <= p1_hss;
			hse   <= p2_hse_w;
			hlast <= p2_hlast_w;
			va    <= p1_va;
			vss   <= p1_vss;
			vse   <= p2_vse_w;
			vlast <= p2_vlast_w;
			bar_w <= {3'd0, p1_ha[11:3]};
			pol   <= p1_pol;
		end
	end
	wire [7:0] bnd_co_unused = {p1_co_unused, p2_co_unused};

	/* The counters, and the test pattern's bar and place in it.  running
	 * rises one cycle after enable with the counters still at the start of
	 * the vsync line. */
	/* verilator lint_off MULTIDRIVEN */
	(* extract_reset = "no" *) (* max_fanout = 16 *) reg [11:0] h, v, bx;
	/* verilator lint_on MULTIDRIVEN */
`ifdef SYNTH_ASIC
	(* keep = "true" *) reg [11:0] v_p2;
`endif
	(* extract_reset = "no" *) (* max_fanout = 16 *) reg [2:0] bar;
	(* max_fanout = 16 *) reg running;
`ifdef SYNTH_ASIC
	(* keep = "true" *) reg run_r0, run_r2, run_10a, run_10b, run_10c, run_10d;
	(* keep = "true" *) reg run_h0, run_h1, run_bx, run_v, run_v_hi, run_vp2, run_vp2_hi, run_vrr, run_act;
	(* keep = "true" *) reg tp_r0, tp_r1, tp_r2, tp_10a, tp_10b, tp_10c, tp_10d, tp_ctl;
	(* keep = "true" *) reg [1:0] fmt_r0, fmt_r1, fmt_r2, fmt_10a, fmt_10b, fmt_10c, fmt_10d;
`endif

	assign line = v;
`ifdef SYNTH_ASIC
	assign line_p2 = v_p2;
`endif
	assign col = h;

	/* TEST_PATTERN and FORMAT are taken while stopped and at each vsync,
	 * so a write of CTRL that clears them with ENABLE (whose am_sync is two
	 * cycles slower) does not change the frame being shown. */
	(* max_fanout = 16 *) reg tp;
	(* max_fanout = 16 *) reg [1:0] fmt;

	/* The counters' next values, and the last column of a bar, of the screen and its last line. */
	wire [11:0] h_inc, v_inc, bx_inc;
	wire [2:0] bar_inc;
	wire [6:0] cnt_co_unused;

`ifdef SYNTH_ASIC
	wire [3:0] h_n0, h_n1, h_n2, v_n0, v_n1, v_n2;
	wire [5:0] hv_co_unused;
	am_add #(.W(4)) a_h0 (.a(h[3:0]),  .b(4'd0), .ci(1'b1), .s(h_n0), .co(hv_co_unused[0]));
	am_add #(.W(4)) a_h1 (.a(h[7:4]),  .b(4'd0), .ci(1'b1), .s(h_n1), .co(hv_co_unused[1]));
	am_add #(.W(4)) a_h2 (.a(h[11:8]), .b(4'd0), .ci(1'b1), .s(h_n2), .co(hv_co_unused[2]));
	wire h_a0 = &h[3:0];
	wire h_a1 = h_a0 && (&h[7:4]);
	assign h_inc = {h_a1 ? h_n2 : h[11:8], h_a0 ? h_n1 : h[7:4], h_n0};

	am_add #(.W(4)) a_v0 (.a(v[3:0]),  .b(4'd0), .ci(1'b1), .s(v_n0), .co(hv_co_unused[3]));
	am_add #(.W(4)) a_v1 (.a(v[7:4]),  .b(4'd0), .ci(1'b1), .s(v_n1), .co(hv_co_unused[4]));
	am_add #(.W(4)) a_v2 (.a(v[11:8]), .b(4'd0), .ci(1'b1), .s(v_n2), .co(hv_co_unused[5]));
	wire v_a0 = &v[3:0];
	wire v_a1 = v_a0 && (&v[7:4]);
	assign v_inc = {v_a1 ? v_n2 : v[11:8], v_a0 ? v_n1 : v[7:4], v_n0};
	assign cnt_co_unused[1:0] = {&hv_co_unused[5:3], &hv_co_unused[2:0]};
`else
	am_add #(.W(12)) a_h (.a(h), .b(12'd0), .ci(1'b1), .s(h_inc), .co(cnt_co_unused[0]));
	am_add #(.W(12)) a_v (.a(v), .b(12'd0), .ci(1'b1), .s(v_inc), .co(cnt_co_unused[1]));
`endif
	am_add #(.W(12)) a_bx (.a(bx), .b(12'd0), .ci(1'b1), .s(bx_inc), .co(cnt_co_unused[2]));
	am_add #(.W(3)) a_bar (.a(bar), .b(3'd0), .ci(1'b1), .s(bar_inc), .co(cnt_co_unused[3]));

`ifdef SYNTH_KINTEX7
	wire [11:0] bar_last_w;
	am_sub #(.W(12)) s_barw (.a(bar_w), .b(12'd1), .bi(1'b0), .d(bar_last_w), .bo(cnt_co_unused[4]));
	reg [11:0] bar_last_r;
	always @(posedge clk or posedge tgen_rst_b[5]) begin
		if (tgen_rst_b[5])
			bar_last_r <= 12'd0;
		else
			bar_last_r <= bar_last_w;
	end
	wire [11:0] bar_last = bar_last_r;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [11:0] bar_last_w;
	am_sub #(.W(12)) s_barw (.a(bar_w), .b(12'd1), .bi(1'b0), .d(bar_last_w), .bo(cnt_co_unused[4]));
	reg [11:0] bar_last_r;
	always @(posedge clk or posedge tgen_rst_b[6]) begin
		if (tgen_rst_b[6])
			bar_last_r <= 12'd0;
		else
			bar_last_r <= bar_last_w;
	end
	wire [11:0] bar_last = bar_last_r;
`elsif SYNTH_ASIC
	wire [11:0] bar_last_w;
	am_sub #(.W(12)) s_barw (.a(bar_w), .b(12'd1), .bi(1'b0), .d(bar_last_w), .bo(cnt_co_unused[4]));
	reg [11:0] bar_last_r;
	always @(posedge clk or posedge tgen_rst_b[7]) begin
		if (tgen_rst_b[7])
			bar_last_r <= 12'd0;
		else
			bar_last_r <= bar_last_w;
	end
	wire [11:0] bar_last = bar_last_r;
`else
	wire [11:0] bar_last;
	am_sub #(.W(12)) s_barw (.a(bar_w), .b(12'd1), .bi(1'b0), .d(bar_last), .bo(cnt_co_unused[4]));
`endif

`ifdef SYNTH_KINTEX7
	wire [11:0] ha_last_w, va_last_w, hlast_m1_w;
	wire hlm1_bo_unused;
	am_sub #(.W(12)) s_ha   (.a(ha),    .b(12'd1), .bi(1'b0), .d(ha_last_w),  .bo(cnt_co_unused[5]));
	am_sub #(.W(12)) s_va   (.a(va),    .b(12'd1), .bi(1'b0), .d(va_last_w),  .bo(cnt_co_unused[6]));
	am_sub #(.W(12)) s_hlm1 (.a(hlast), .b(12'd1), .bi(1'b0), .d(hlast_m1_w), .bo(hlm1_bo_unused));
	reg [11:0] ha_last_r, va_last_r, hlast_m1_r;
	always @(posedge clk or posedge tgen_rst_b[8]) begin
		if (tgen_rst_b[8]) begin
			ha_last_r  <= 12'd0;
			va_last_r  <= 12'd0;
			hlast_m1_r <= 12'd0;
		end else begin
			ha_last_r  <= ha_last_w;
			va_last_r  <= va_last_w;
			hlast_m1_r <= hlast_m1_w;
		end
	end
	wire [11:0] ha_last = ha_last_r;
	wire [11:0] va_last = va_last_r;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [11:0] ha_last_w, va_last_w, hlast_m1_w;
	wire hlm1_bo_unused;
	am_sub #(.W(12)) s_ha   (.a(ha),    .b(12'd1), .bi(1'b0), .d(ha_last_w),  .bo(cnt_co_unused[5]));
	am_sub #(.W(12)) s_va   (.a(va),    .b(12'd1), .bi(1'b0), .d(va_last_w),  .bo(cnt_co_unused[6]));
	am_sub #(.W(12)) s_hlm1 (.a(hlast), .b(12'd1), .bi(1'b0), .d(hlast_m1_w), .bo(hlm1_bo_unused));
	reg [11:0] ha_last_r, va_last_r, hlast_m1_r;
	always @(posedge clk or posedge tgen_rst_b[9]) begin
		if (tgen_rst_b[9]) begin
			ha_last_r  <= 12'd0;
			va_last_r  <= 12'd0;
			hlast_m1_r <= 12'd0;
		end else begin
			ha_last_r  <= ha_last_w;
			va_last_r  <= va_last_w;
			hlast_m1_r <= hlast_m1_w;
		end
	end
	wire [11:0] ha_last = ha_last_r;
	wire [11:0] va_last = va_last_r;
`elsif SYNTH_ASIC
	wire [11:0] ha_last_w, va_last_w, hlast_m1_w, hss_m1_w, hse_m1_w;
	wire [2:0] hm1_bo_unused;
	am_sub #(.W(12)) s_ha   (.a(ha),    .b(12'd1), .bi(1'b0), .d(ha_last_w),  .bo(cnt_co_unused[5]));
	am_sub #(.W(12)) s_va   (.a(va),    .b(12'd1), .bi(1'b0), .d(va_last_w),  .bo(cnt_co_unused[6]));
	am_sub #(.W(12)) s_hlm1 (.a(hlast), .b(12'd1), .bi(1'b0), .d(hlast_m1_w), .bo(hm1_bo_unused[0]));
	am_sub #(.W(12)) s_hssm (.a(hss),   .b(12'd1), .bi(1'b0), .d(hss_m1_w),   .bo(hm1_bo_unused[1]));
	am_sub #(.W(12)) s_hsem (.a(hse),   .b(12'd1), .bi(1'b0), .d(hse_m1_w),   .bo(hm1_bo_unused[2]));
	reg [11:0] ha_last_r, va_last_r, hlast_m1_r, hss_m1_r, hse_m1_r;
	always @(posedge clk or posedge tgen_rst_b[10]) begin
		if (tgen_rst_b[10]) begin
			ha_last_r  <= 12'd0;
			va_last_r  <= 12'd0;
			hlast_m1_r <= 12'd0;
			hss_m1_r   <= 12'd0;
			hse_m1_r   <= 12'd0;
		end else begin
			ha_last_r  <= ha_last_w;
			va_last_r  <= va_last_w;
			hlast_m1_r <= hlast_m1_w;
			hss_m1_r   <= hss_m1_w;
			hse_m1_r   <= hse_m1_w;
		end
	end
	wire [11:0] ha_last = ha_last_r;
	wire [11:0] va_last = va_last_r;
`else
	wire [11:0] ha_last, va_last;
	am_sub #(.W(12)) s_ha (.a(ha), .b(12'd1), .bi(1'b0), .d(ha_last), .bo(cnt_co_unused[5]));
	am_sub #(.W(12)) s_va (.a(va), .b(12'd1), .bi(1'b0), .d(va_last), .bo(cnt_co_unused[6]));
`endif

`ifdef SYNTH_KINTEX7
	wire [11:0] diff_hlast = h ^ hlast;
	wire h_last_match = ~(|diff_hlast);
	wire [11:0] diff_halast = h ^ ha_last;
	wire h_act_end_match = ~(|diff_halast);

	wire [11:0] diff_vlast = v ^ vlast;
	reg v_last_match_r;
	(* keep = "true" *) reg v_last_match_r2;
	always @(posedge clk or posedge tgen_rst_b[11]) begin
		if (tgen_rst_b[11]) begin
			v_last_match_r  <= 1'b0;
			v_last_match_r2 <= 1'b0;
		end else begin
			v_last_match_r  <= ~(|diff_vlast);
			v_last_match_r2 <= ~(|diff_vlast);
		end
	end
	wire v_last_match   = v_last_match_r;
	wire v_last_match_b = v_last_match_r2;
	wire [11:0] diff_valast = v ^ va_last;
	wire v_act_end_match = ~(|diff_valast);

	reg h_act_r, v_act_r;
	always @(posedge clk or posedge tgen_rst_b[12]) begin
		if (tgen_rst_b[12]) begin
			h_act_r <= 1'b0;
			v_act_r <= 1'b0;
		end else if (!running) begin
			h_act_r <= 1'b1;
			v_act_r <= 1'b0;
		end else begin
			if (h_last_match) begin
				h_act_r <= 1'b1;
				if (v_last_match)
					v_act_r <= 1'b1;
				else if (v_act_end_match)
					v_act_r <= 1'b0;
			end else if (h_act_end_match) begin
				h_act_r <= 1'b0;
			end
		end
	end
	wire h_act_r_a, h_act_r_b, h_act_r_c;
	wire v_act_r_a, v_act_r_b, v_act_r_c;
	LUT1 #(.INIT(2'b10)) u_buf_ha_a (.I0(h_act_r), .O(h_act_r_a));
	LUT1 #(.INIT(2'b10)) u_buf_ha_b (.I0(h_act_r), .O(h_act_r_b));
	LUT1 #(.INIT(2'b10)) u_buf_ha_c (.I0(h_act_r), .O(h_act_r_c));
	LUT1 #(.INIT(2'b10)) u_buf_va_a (.I0(v_act_r), .O(v_act_r_a));
	LUT1 #(.INIT(2'b10)) u_buf_va_b (.I0(v_act_r), .O(v_act_r_b));
	LUT1 #(.INIT(2'b10)) u_buf_va_c (.I0(v_act_r), .O(v_act_r_c));

	wire de_c = h_act_r_a && v_act_r_a;
	wire de_c_rgb = h_act_r_b && v_act_r_b;
	wire de_c_rgb10 = h_act_r_c && v_act_r_c;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [11:0] diff_hlast = h ^ hlast;
	wire h_last_match = ~(|diff_hlast);
	wire [11:0] diff_halast = h ^ ha_last;
	wire h_act_end_match = ~(|diff_halast);

	wire [11:0] diff_vlast = v ^ vlast;
	reg v_last_match_r;
	always @(posedge clk or posedge tgen_rst_b[13]) begin
		if (tgen_rst_b[13])
			v_last_match_r <= 1'b0;
		else
			v_last_match_r <= ~(|diff_vlast);
	end
	wire v_last_match = v_last_match_r;
	wire v_last_match_b = v_last_match_r;
	wire [11:0] diff_valast = v ^ va_last;
	wire v_act_end_match = ~(|diff_valast);

	reg h_act_r, v_act_r;
	always @(posedge clk or posedge tgen_rst_b[14]) begin
		if (tgen_rst_b[14]) begin
			h_act_r <= 1'b0;
			v_act_r <= 1'b0;
		end else if (!running) begin
			h_act_r <= 1'b1;
			v_act_r <= 1'b0;
		end else begin
			if (h_last_match) begin
				h_act_r <= 1'b1;
				if (v_last_match)
					v_act_r <= 1'b1;
				else if (v_act_end_match)
					v_act_r <= 1'b0;
			end else if (h_act_end_match) begin
				h_act_r <= 1'b0;
			end
		end
	end
	wire h_act_r_a, h_act_r_b, h_act_r_c;
	wire v_act_r_a, v_act_r_b, v_act_r_c;
	assign h_act_r_a = h_act_r;
	assign h_act_r_b = h_act_r;
	assign h_act_r_c = h_act_r;
	assign v_act_r_a = v_act_r;
	assign v_act_r_b = v_act_r;
	assign v_act_r_c = v_act_r;

	wire de_c = h_act_r_a && v_act_r_a;
	wire de_c_rgb = h_act_r_b && v_act_r_b;
	wire de_c_rgb10 = h_act_r_c && v_act_r_c;
`elsif SYNTH_ASIC
	wire [11:0] diff_hlast = h ^ hlast;
	wire h_last_match = ~(|diff_hlast);
	wire [11:0] diff_halast = h ^ ha_last;
	wire h_act_end_match = ~(|diff_halast);

	wire [11:0] diff_vlast = v ^ vlast;
	reg v_last_match_r;
	always @(posedge clk or posedge tgen_rst_b[15]) begin
		if (tgen_rst_b[15])
			v_last_match_r <= 1'b0;
		else
			v_last_match_r <= ~(|diff_vlast);
	end
	wire v_last_match = v_last_match_r;
	wire v_last_match_b = v_last_match_r;
	wire [11:0] diff_valast = v ^ va_last;
	wire v_act_end_match = ~(|diff_valast);

	(* keep = "true" *) reg h_act_r0, h_act_r1, h_act_r2, h_act_10a, h_act_10b, h_act_10c, h_act_10d, h_act_ctl;
	(* keep = "true" *) reg v_act_r0, v_act_r1, v_act_r2, v_act_10a, v_act_10b, v_act_10c, v_act_10d, v_act_ctl;
	always @(posedge clk or posedge tgen_rst_b[16]) begin
		if (tgen_rst_b[16]) begin
			h_act_r0 <= 1'b0; h_act_r1 <= 1'b0; h_act_r2 <= 1'b0; h_act_10a <= 1'b0;
			h_act_10b <= 1'b0; h_act_10c <= 1'b0; h_act_10d <= 1'b0; h_act_ctl <= 1'b0;
			v_act_r0 <= 1'b0; v_act_r1 <= 1'b0; v_act_r2 <= 1'b0; v_act_10a <= 1'b0;
			v_act_10b <= 1'b0; v_act_10c <= 1'b0; v_act_10d <= 1'b0; v_act_ctl <= 1'b0;
		end else if (!run_act) begin
			h_act_r0 <= 1'b1; h_act_r1 <= 1'b1; h_act_r2 <= 1'b1; h_act_10a <= 1'b1;
			h_act_10b <= 1'b1; h_act_10c <= 1'b1; h_act_10d <= 1'b1; h_act_ctl <= 1'b1;
			v_act_r0 <= 1'b0; v_act_r1 <= 1'b0; v_act_r2 <= 1'b0; v_act_10a <= 1'b0;
			v_act_10b <= 1'b0; v_act_10c <= 1'b0; v_act_10d <= 1'b0; v_act_ctl <= 1'b0;
		end else begin
			if (h_last_match) begin
				h_act_r0 <= 1'b1; h_act_r1 <= 1'b1; h_act_r2 <= 1'b1; h_act_10a <= 1'b1;
				h_act_10b <= 1'b1; h_act_10c <= 1'b1; h_act_10d <= 1'b1; h_act_ctl <= 1'b1;
				if (v_last_match) begin
					v_act_r0 <= 1'b1; v_act_r1 <= 1'b1; v_act_r2 <= 1'b1; v_act_10a <= 1'b1;
					v_act_10b <= 1'b1; v_act_10c <= 1'b1; v_act_10d <= 1'b1; v_act_ctl <= 1'b1;
				end else if (v_act_end_match) begin
					v_act_r0 <= 1'b0; v_act_r1 <= 1'b0; v_act_r2 <= 1'b0; v_act_10a <= 1'b0;
					v_act_10b <= 1'b0; v_act_10c <= 1'b0; v_act_10d <= 1'b0; v_act_ctl <= 1'b0;
				end
			end else if (h_act_end_match) begin
				h_act_r0 <= 1'b0; h_act_r1 <= 1'b0; h_act_r2 <= 1'b0; h_act_10a <= 1'b0;
				h_act_10b <= 1'b0; h_act_10c <= 1'b0; h_act_10d <= 1'b0; h_act_ctl <= 1'b0;
			end
		end
	end
	wire de_c     = h_act_ctl && v_act_ctl;
	wire de_c_r0  = h_act_r0  && v_act_r0;
	wire de_c_r1  = h_act_r1  && v_act_r1;
	wire de_c_r2  = h_act_r2  && v_act_r2;
	wire de_c_10a = h_act_10a && v_act_10a;
	wire de_c_10b = h_act_10b && v_act_10b;
	wire de_c_10c = h_act_10c && v_act_10c;
	wire de_c_10d = h_act_10d && v_act_10d;
	wire de_c_rgb = de_c;
	wire de_c_rgb10 = de_c;
`else
	wire de_c = h < ha && v < va;
	wire de_c_rgb = de_c;
	wire de_c_rgb10 = de_c;
	wire [11:0] diff_vlast = v ^ vlast;
	wire v_last_match = ~(|diff_vlast);
	wire v_last_match_b = v_last_match;
`endif
`ifdef SYNTH_ASIC
	reg hs_c_r;
	always @(posedge clk or posedge tgen_rst_b[17]) begin
		if (tgen_rst_b[17])
			hs_c_r <= 1'b0;
		else if (!run_h0)
			hs_c_r <= 1'b0;
		else if (~(|(h ^ hss_m1_r)))
			hs_c_r <= 1'b1;
		else if (~(|(h ^ hse_m1_r)))
			hs_c_r <= 1'b0;
	end
	wire hs_c = hs_c_r;
`else
	wire hs_c = h >= hss && h < hse;
`endif
`ifdef SYNTH_KINTEX7
	reg vs_c_r;
	always @(posedge clk or posedge tgen_rst_b[18]) begin
		if (tgen_rst_b[18])
			vs_c_r <= 1'b0;
		else
			vs_c_r <= (v >= vss && v < vse);
	end
	wire vs_c = vs_c_r;
`elsif SYNTH_KINTEX_ULTRASCALE
	reg vs_c_r;
	always @(posedge clk or posedge tgen_rst_b[19]) begin
		if (tgen_rst_b[19])
			vs_c_r <= 1'b0;
		else
			vs_c_r <= (v >= vss && v < vse);
	end
	wire vs_c = vs_c_r;
`elsif SYNTH_ASIC
	reg vs_c_r;
	wire v_ge_vss = (v[11:6] > vss[11:6]) || ((v[11:6] == vss[11:6]) && (v[5:0] >= vss[5:0]));
	wire v_lt_vse = (v[11:6] < vse[11:6]) || ((v[11:6] == vse[11:6]) && (v[5:0] < vse[5:0]));
	always @(posedge clk or posedge tgen_rst_b[20]) begin
		if (tgen_rst_b[20])
			vs_c_r <= 1'b0;
		else
			vs_c_r <= v_ge_vss && v_lt_vse;
	end
	wire vs_c = vs_c_r;
`else
	wire vs_c = v >= vss && v < vse;
`endif
`ifdef SYNTH_KINTEX7
	wire px_valid_rgb_lo, px_valid_rgb_hi, px_valid_10l, px_valid_10h, px_valid_ctl;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_pxv_rl  (.I0(px_valid), .O(px_valid_rgb_lo));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_pxv_rh  (.I0(px_valid), .O(px_valid_rgb_hi));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_pxv_10l (.I0(px_valid), .O(px_valid_10l));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_pxv_10h (.I0(px_valid), .O(px_valid_10h));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_pxv_ctl (.I0(px_valid), .O(px_valid_ctl));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire px_valid_rgb_lo, px_valid_rgb_hi, px_valid_10l, px_valid_10h, px_valid_ctl;
	assign px_valid_rgb_lo = px_valid;
	assign px_valid_rgb_hi = px_valid;
	assign px_valid_10l = px_valid;
	assign px_valid_10h = px_valid;
	assign px_valid_ctl = px_valid;
`else
	wire px_valid_rgb_lo = px_valid;
	wire px_valid_rgb_hi = px_valid;
	wire px_valid_10l = px_valid;
	wire px_valid_10h = px_valid;
	wire px_valid_ctl = px_valid;
`endif
`ifdef SYNTH_ASIC
	wire take = de_c && !tp_ctl;
	assign px_ready = running && px_valid && (take || vs_c);

	wire h0_vss = (~(|h)) && (~(|(v ^ vss)));
	always @(posedge clk or posedge tgen_rst_b[21]) begin
		if (tgen_rst_b[21]) begin
			tp <= 1'b0;
			tp_r0 <= 1'b0; tp_r1 <= 1'b0; tp_r2 <= 1'b0;
			tp_10a <= 1'b0; tp_10b <= 1'b0; tp_10c <= 1'b0; tp_10d <= 1'b0; tp_ctl <= 1'b0;
			fmt <= 2'd0;
			fmt_r0 <= 2'd0; fmt_r1 <= 2'd0; fmt_r2 <= 2'd0;
			fmt_10a <= 2'd0; fmt_10b <= 2'd0; fmt_10c <= 2'd0; fmt_10d <= 2'd0;
		end else begin
			if (!run_h1 || h0_vss) begin
				tp     <= test_pattern;
				tp_r0  <= test_pattern;
				tp_r1  <= test_pattern;
				tp_r2  <= test_pattern;
				tp_10a <= test_pattern;
				tp_10b <= test_pattern;
				tp_10c <= test_pattern;
				tp_10d <= test_pattern;
				tp_ctl <= test_pattern;
			end
			if (!run_r2 || h0_vss) begin
				fmt     <= format;
				fmt_r0  <= format;
				fmt_r1  <= format;
				fmt_r2  <= format;
				fmt_10a <= format;
				fmt_10b <= format;
				fmt_10c <= format;
				fmt_10d <= format;
			end
		end
	end
`else
	wire take = de_c && !tp;
	assign px_ready = running && px_valid_ctl && (take || vs_c);

	always @(posedge clk or posedge tgen_rst_b[22]) begin
		if (tgen_rst_b[22]) begin
			tp <= 1'b0;
			fmt <= 2'd0;
		end else if (!running || (h == 12'd0 && v == vss)) begin
			tp <= test_pattern;
			fmt <= format;
		end
	end
`endif

	reg vrr_flip_latched;
	(* extract_reset = "no" *) (* max_fanout = 16 *) reg [11:0] vrr_lines;
	wire [11:0] vrr_lines_inc;
	wire vrr_co_unused;
	am_add #(.W(12)) a_vrr_lines (.a(vrr_lines), .b(12'd0), .ci(1'b1), .s(vrr_lines_inc), .co(vrr_co_unused));

`ifdef SYNTH_KINTEX7
	reg [11:0] eff_vmax_r;
	always @(posedge clk or posedge tgen_rst_b[23]) begin
		if (tgen_rst_b[23])
			eff_vmax_r <= 12'd0;
		else
			eff_vmax_r <= (d_vrr_vmax != 12'd0) ? d_vrr_vmax : vlast;
	end
	wire [11:0] eff_vmax = eff_vmax_r;
`elsif SYNTH_KINTEX_ULTRASCALE
	reg [11:0] eff_vmax_r;
	always @(posedge clk or posedge tgen_rst_b[24]) begin
		if (tgen_rst_b[24])
			eff_vmax_r <= 12'd0;
		else
			eff_vmax_r <= (d_vrr_vmax != 12'd0) ? d_vrr_vmax : vlast;
	end
	wire [11:0] eff_vmax = eff_vmax_r;
`elsif SYNTH_ASIC
	reg [11:0] eff_vmax_r;
	always @(posedge clk or posedge tgen_rst_b[25]) begin
		if (tgen_rst_b[25])
			eff_vmax_r <= 12'd0;
		else begin
			eff_vmax_r[5:0]  <= vrr_vmax_nz_lo ? d_vrr_vmax[5:0]  : vlast[5:0];
			eff_vmax_r[11:6] <= vrr_vmax_nz_hi ? d_vrr_vmax[11:6] : vlast[11:6];
		end
	end
	wire [11:0] eff_vmax = eff_vmax_r;
`else
	wire [11:0] eff_vmax = (d_vrr_vmax != 12'd0) ? d_vrr_vmax : vlast;
`endif
`ifdef SYNTH_KINTEX7
	reg vrr_hold_r;
	always @(posedge clk or posedge tgen_rst_b[26]) begin
		if (tgen_rst_b[26])
			vrr_hold_r <= 1'b0;
		else
			vrr_hold_r <= d_vrr_en && (~(|(v ^ vss))) && !d_flip_ready && !vrr_flip_latched && (vrr_lines < eff_vmax);
	end
	wire vrr_hold = vrr_hold_r;
	wire vrr_hold_v, vrr_hold_l, vrr_hold_t;
	LUT1 #(.INIT(2'b10)) u_buf_vh_v (.I0(vrr_hold), .O(vrr_hold_v));
	LUT1 #(.INIT(2'b10)) u_buf_vh_l (.I0(vrr_hold), .O(vrr_hold_l));
	LUT1 #(.INIT(2'b10)) u_buf_vh_t (.I0(vrr_hold), .O(vrr_hold_t));

	wire bx_match = ~(|(bx ^ bar_last));
	wire bx_match_b, bx_match_c;
	LUT1 #(.INIT(2'b10)) u_buf_bx_b (.I0(bx_match), .O(bx_match_b));
	LUT1 #(.INIT(2'b10)) u_buf_bx_c (.I0(bx_match), .O(bx_match_c));

	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_h0;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_h1;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_v;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_vrr2;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_t;
	wire h_next_is_last = ~(|(h ^ hlast_m1_r));
	always @(posedge clk or posedge tgen_rst_b[27]) begin
		if (tgen_rst_b[27]) begin
			h_last_match_h0   <= 1'b0;
			h_last_match_h1   <= 1'b0;
			h_last_match_v    <= 1'b0;
			h_last_match_vrr2 <= 1'b0;
			h_last_match_b    <= 1'b0;
			h_last_match_t    <= 1'b0;
		end else if (!running) begin
			h_last_match_h0   <= 1'b0;
			h_last_match_h1   <= 1'b0;
			h_last_match_v    <= 1'b0;
			h_last_match_vrr2 <= 1'b0;
			h_last_match_b    <= 1'b0;
			h_last_match_t    <= 1'b0;
		end else begin
			h_last_match_h0   <= h_next_is_last;
			h_last_match_h1   <= h_next_is_last;
			h_last_match_v    <= h_next_is_last;
			h_last_match_vrr2 <= h_next_is_last;
			h_last_match_b  <= h_next_is_last;
			h_last_match_t  <= h_next_is_last;
		end
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	reg vrr_hold_r;
	always @(posedge clk or posedge tgen_rst_b[28]) begin
		if (tgen_rst_b[28])
			vrr_hold_r <= 1'b0;
		else
			vrr_hold_r <= d_vrr_en && (~(|(v ^ vss))) && !d_flip_ready && !vrr_flip_latched && (vrr_lines < eff_vmax);
	end
	wire vrr_hold = vrr_hold_r;
	wire vrr_hold_v, vrr_hold_l, vrr_hold_t;
	assign vrr_hold_v = vrr_hold;
	assign vrr_hold_l = vrr_hold;
	assign vrr_hold_t = vrr_hold;

	wire bx_match = ~(|(bx ^ bar_last));
	wire bx_match_b, bx_match_c;
	assign bx_match_b = bx_match;
	assign bx_match_c = bx_match;

	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_h0;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_h1;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_v;
	wire h_last_match_vrr2 = h_last_match_v;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_t;
	wire h_next_is_last = ~(|(h ^ hlast_m1_r));
	always @(posedge clk or posedge tgen_rst_b[29]) begin
		if (tgen_rst_b[29]) begin
			h_last_match_h0 <= 1'b0;
			h_last_match_h1 <= 1'b0;
			h_last_match_v  <= 1'b0;
			h_last_match_b  <= 1'b0;
			h_last_match_t  <= 1'b0;
		end else if (!running) begin
			h_last_match_h0 <= 1'b0;
			h_last_match_h1 <= 1'b0;
			h_last_match_v  <= 1'b0;
			h_last_match_b  <= 1'b0;
			h_last_match_t  <= 1'b0;
		end else begin
			h_last_match_h0 <= h_next_is_last;
			h_last_match_h1 <= h_next_is_last;
			h_last_match_v  <= h_next_is_last;
			h_last_match_b  <= h_next_is_last;
			h_last_match_t  <= h_next_is_last;
		end
	end
`elsif SYNTH_ASIC
	reg vrr_lt_vmax_r;
	(* keep = "true" *) reg vrr_hold_v_lo_r, vrr_hold_v_hi_r, vrr_hold_vp2_lo_r, vrr_hold_vp2_hi_r, vrr_hold_l_r, vrr_hold_t_r;
	wire vrr_en_cond = d_vrr_en && (~(|(v ^ vss))) && !d_flip_ready && !vrr_flip_latched && vrr_lt_vmax_r;
	always @(posedge clk or posedge tgen_rst_b[30]) begin
		if (tgen_rst_b[30]) begin
			vrr_lt_vmax_r     <= 1'b0;
			vrr_hold_v_lo_r   <= 1'b0;
			vrr_hold_v_hi_r   <= 1'b0;
			vrr_hold_vp2_lo_r <= 1'b0;
			vrr_hold_vp2_hi_r <= 1'b0;
			vrr_hold_l_r      <= 1'b0;
			vrr_hold_t_r      <= 1'b0;
		end else begin
			vrr_lt_vmax_r     <= (vrr_lines < eff_vmax);
			vrr_hold_v_lo_r   <= vrr_en_cond;
			vrr_hold_v_hi_r   <= vrr_en_cond;
			vrr_hold_vp2_lo_r <= vrr_en_cond;
			vrr_hold_vp2_hi_r <= vrr_en_cond;
			vrr_hold_l_r      <= vrr_en_cond;
			vrr_hold_t_r      <= vrr_en_cond;
		end
	end
	wire vrr_hold = vrr_hold_t_r;
	wire vrr_hold_v = vrr_hold_v_lo_r, vrr_hold_v_hi = vrr_hold_v_hi_r;
	wire vrr_hold_vp2 = vrr_hold_vp2_lo_r, vrr_hold_vp2_hi = vrr_hold_vp2_hi_r;
	wire vrr_hold_l = vrr_hold_l_r, vrr_hold_t = vrr_hold_t_r;
	wire bx_match = ~(|(bx ^ bar_last));
	wire bx_match_b = bx_match, bx_match_c = bx_match;

	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_h0;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_h1;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_v;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_v_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_vp2;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_vp2_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_vrr;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_t;
	wire h_next_is_last = ~(|(h ^ hlast_m1_r));
	always @(posedge clk or posedge tgen_rst_b[31]) begin
		if (tgen_rst_b[31]) begin
			h_last_match_h0     <= 1'b0;
			h_last_match_h1     <= 1'b0;
			h_last_match_v      <= 1'b0;
			h_last_match_v_hi   <= 1'b0;
			h_last_match_vrr    <= 1'b0;
			h_last_match_b      <= 1'b0;
			h_last_match_t      <= 1'b0;
		end else if (!run_h0) begin
			h_last_match_h0     <= 1'b0;
			h_last_match_h1     <= 1'b0;
			h_last_match_v      <= 1'b0;
			h_last_match_v_hi   <= 1'b0;
			h_last_match_vrr    <= 1'b0;
			h_last_match_b      <= 1'b0;
			h_last_match_t      <= 1'b0;
		end else begin
			h_last_match_h0     <= h_next_is_last;
			h_last_match_h1     <= h_next_is_last;
			h_last_match_v      <= h_next_is_last;
			h_last_match_v_hi   <= h_next_is_last;
			h_last_match_vrr    <= h_next_is_last;
			h_last_match_b      <= h_next_is_last;
			h_last_match_t      <= h_next_is_last;
		end
	end
	always @(posedge clk or posedge tgen_rst_b[32]) begin
		if (tgen_rst_b[32]) begin
			h_last_match_vp2    <= 1'b0;
			h_last_match_vp2_hi <= 1'b0;
		end else if (!run_h1) begin
			h_last_match_vp2    <= 1'b0;
			h_last_match_vp2_hi <= 1'b0;
		end else begin
			h_last_match_vp2    <= h_next_is_last;
			h_last_match_vp2_hi <= h_next_is_last;
		end
	end
`else
	wire vrr_hold = d_vrr_en && (v == vss) && !d_flip_ready && !vrr_flip_latched && (vrr_lines < eff_vmax);
	wire vrr_hold_v = vrr_hold;
	wire vrr_hold_l = vrr_hold;
	wire vrr_hold_t = vrr_hold;
	wire bx_match = bx == bar_last;
	wire bx_match_b = bx_match;
	wire bx_match_c = bx_match;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_h0;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_h1;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_v;
	wire h_last_match_vrr2 = h_last_match_v;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg h_last_match_t;
	wire h_next_is_last = (h_inc == hlast);
	always @(posedge clk or posedge tgen_rst_b[33]) begin
		if (tgen_rst_b[33]) begin
			h_last_match_h0 <= 1'b0;
			h_last_match_h1 <= 1'b0;
			h_last_match_v  <= 1'b0;
			h_last_match_b  <= 1'b0;
			h_last_match_t  <= 1'b0;
		end else if (!running) begin
			h_last_match_h0 <= 1'b0;
			h_last_match_h1 <= 1'b0;
			h_last_match_v  <= 1'b0;
			h_last_match_b  <= 1'b0;
			h_last_match_t  <= 1'b0;
		end else begin
			h_last_match_h0 <= h_next_is_last;
			h_last_match_h1 <= h_next_is_last;
			h_last_match_v  <= h_next_is_last;
			h_last_match_b  <= h_next_is_last;
			h_last_match_t  <= h_next_is_last;
		end
	end
	wire h_last_match = h_last_match_t;
`endif
	wire vrr_take = d_vrr_en && (v == vss) && h_last_match_t && !vrr_hold_t;

	always @(posedge clk or posedge tgen_rst_b[34]) begin
		if (tgen_rst_b[34]) begin
			vrr_flip_latched <= 1'b0;
`ifdef SYNTH_ASIC
		end else if (!run_vrr) begin
`else
		end else if (!enable) begin
`endif
			vrr_flip_latched <= 1'b0;
		end else begin
			if (d_flip_ready)
				vrr_flip_latched <= 1'b1;
			else if (vrr_take)
				vrr_flip_latched <= 1'b0;
		end
	end

	always @(posedge clk or posedge tgen_rst_b[35]) begin
		if (tgen_rst_b[35]) begin
			h[5:0] <= 6'd0;
`ifdef SYNTH_ASIC
		end else if (!run_h0) begin
`else
		end else if (!running) begin
`endif
			h[5:0] <= 6'd0;
		end else if (h_last_match_h0) begin
			h[5:0] <= 6'd0;
		end else begin
			h[5:0] <= h_inc[5:0];
		end
	end

`ifdef SYNTH_ASIC
`ifdef SYNTH_KINTEX7
	wire v_last_match_b;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_vlm (.I0(v_last_match), .O(v_last_match_b));
`else
	wire v_last_match_b = v_last_match;
`endif
	always @(posedge clk or posedge tgen_rst_b[36]) begin
		if (tgen_rst_b[36]) begin
			running <= 1'b0;
			run_r0 <= 1'b0; run_r2 <= 1'b0;
			run_10a <= 1'b0; run_10b <= 1'b0; run_10c <= 1'b0; run_10d <= 1'b0;
			run_h0 <= 1'b0; run_h1 <= 1'b0; run_bx <= 1'b0;
			run_v <= 1'b0; run_v_hi <= 1'b0; run_vp2 <= 1'b0; run_vp2_hi <= 1'b0; run_vrr <= 1'b0; run_act <= 1'b0;
		end else begin
			running <= enable || (running && !(h_last_match && v_last_match));
			run_r0 <= enable || (running && !(h_last_match && v_last_match));
			run_r2 <= enable || (running && !(h_last_match && v_last_match));
			run_10a <= enable || (running && !(h_last_match && v_last_match));
			run_10b <= enable || (running && !(h_last_match && v_last_match));
			run_10c <= enable || (running && !(h_last_match && v_last_match));
			run_10d <= enable || (running && !(h_last_match && v_last_match));
			run_h0 <= enable || (running && !(h_last_match && v_last_match_b));
			run_h1 <= enable || (running && !(h_last_match && v_last_match_b));
			run_bx <= enable || (running && !(h_last_match && v_last_match_b));
			run_v <= enable || (running && !(h_last_match && v_last_match_b));
			run_v_hi <= enable || (running && !(h_last_match && v_last_match_b));
			run_vp2 <= enable || (running && !(h_last_match && v_last_match_b));
			run_vp2_hi <= enable || (running && !(h_last_match && v_last_match_b));
			run_vrr <= enable || (running && !(h_last_match && v_last_match_b));
			run_act <= enable || (running && !(h_last_match && v_last_match_b));
		end
	end

	always @(posedge clk or posedge tgen_rst_b[37]) begin
		if (tgen_rst_b[37])
			h[11:6] <= 6'd0;
		else if (!run_h1)
			h[11:6] <= 6'd0;
		else if (h_last_match_h1)
			h[11:6] <= 6'd0;
		else
			h[11:6] <= h_inc[11:6];
	end
`else
	always @(posedge clk or posedge tgen_rst_b[38]) begin
		if (tgen_rst_b[38]) begin
			h[11:6] <= 6'd0;
			running <= 1'b0;
		end else if (!enable && (!running || (h_last_match && v_last_match))) begin
			h[11:6] <= 6'd0;
			running <= 1'b0;
		end else if (!running) begin
			running <= 1'b1;
			h[11:6] <= 6'd0;
		end else if (h_last_match_h1) begin
			h[11:6] <= 6'd0;
		end else begin
			h[11:6] <= h_inc[11:6];
		end
	end
`endif

`ifdef SYNTH_ASIC
	wire v_step_lo = run_v && h_last_match_v;
	wire v_step_hi = run_v_hi && h_last_match_v_hi;
	wire v_step_p2_lo = run_vp2 && h_last_match_vp2;
	wire v_step_p2_hi = run_vp2_hi && h_last_match_vp2_hi;
	wire vrr_step = run_vrr && h_last_match_vrr;
`else
	wire v_step = running && h_last_match_v;
	wire vrr_step = running && h_last_match_vrr2;
`endif
`ifdef SYNTH_ASIC
	reg [11:0] v_inc_q;
	(* keep = "true" *) reg [11:0] v_inc_p2_q;
	(* keep = "true" *) reg v_last_match_p2_q;
	always @(posedge clk or posedge tgen_rst_b[39]) begin
		if (tgen_rst_b[39]) begin
			v_inc_q           <= 12'd0;
			v_inc_p2_q        <= 12'd0;
			v_last_match_p2_q <= 1'b0;
		end else begin
			v_inc_q           <= v_inc;
			v_inc_p2_q        <= v_inc;
			v_last_match_p2_q <= v_last_match;
		end
	end
	wire [5:0]  v_step_val_lo    = vrr_hold_v    ? vss[5:0]  : (v_last_match      ? 6'd0 : v_inc_q[5:0]);
	wire [11:6] v_step_val_hi    = vrr_hold_v_hi ? vss[11:6] : (v_last_match      ? 6'd0 : v_inc_q[11:6]);
	wire [5:0]  v_step_val_p2_lo = vrr_hold_vp2    ? vss[5:0]  : (v_last_match_p2_q ? 6'd0 : v_inc_p2_q[5:0]);
	wire [11:6] v_step_val_p2_hi = vrr_hold_vp2_hi ? vss[11:6] : (v_last_match_p2_q ? 6'd0 : v_inc_p2_q[11:6]);
`else
	wire [11:0] v_step_val = vrr_hold_v ? vss : (v_last_match_b ? 12'd0 : v_inc);
`endif

	always @(posedge clk or posedge tgen_rst_b[40]) begin
		if (tgen_rst_b[40]) begin
			v <= 12'd0;
`ifdef SYNTH_ASIC
			v_p2 <= 12'd0;
		end else begin
			if (!run_v)
				v[5:0] <= p1_vss[5:0];
			else if (v_step_lo)
				v[5:0] <= v_step_val_lo;
			if (!run_v_hi)
				v[11:6] <= p1_vss[11:6];
			else if (v_step_hi)
				v[11:6] <= v_step_val_hi;
			if (!run_vp2)
				v_p2[5:0] <= p1_vss[5:0];
			else if (v_step_p2_lo)
				v_p2[5:0] <= v_step_val_p2_lo;
			if (!run_vp2_hi)
				v_p2[11:6] <= p1_vss[11:6];
			else if (v_step_p2_hi)
				v_p2[11:6] <= v_step_val_p2_hi;
		end
`else
		end else if (!enable)
			v <= p1_vss;
		else if (v_step)
			v <= v_step_val;
`endif
	end

	always @(posedge clk or posedge tgen_rst_b[41]) begin
		if (tgen_rst_b[41])
			vrr_lines <= 12'd0;
`ifdef SYNTH_ASIC
		else if (!run_vrr)
`else
		else if (!enable)
`endif
			vrr_lines <= 12'd0;
		else if (vrr_step)
			vrr_lines <= vrr_hold_l ? vrr_lines_inc : 12'd0;
	end

`ifdef SYNTH_ASIC
	wire bx_clr = !run_bx || h_last_match_b;
`else
	wire bx_clr = !enable || !running || h_last_match_b;
`endif
	always @(posedge clk or posedge tgen_rst_b[42]) begin
		if (tgen_rst_b[42])
			bx <= 12'd0;
		else if (bx_clr)
			bx <= 12'd0;
		else if (bx_match_b)
			bx <= 12'd0;
		else
			bx <= bx_inc;
	end

	always @(posedge clk or posedge tgen_rst_b[43]) begin
		if (tgen_rst_b[43])
			bar <= 3'd0;
		else if (bx_clr)
			bar <= 3'd0;
		else if (bx_match_c)
			bar <= bar_inc;
	end

	/* verilator lint_off UNUSEDSIGNAL */
	/* A memory pixel to RGB888. */
	function [23:0] convert;
		input [1:0] f;
		input [31:0] w;	/* full 32-bit pixel */
		begin
			case (f)
			2'd1: convert = {w[7:0], w[15:8], w[23:16]};
			2'd2: convert = {w[15:11], w[15:13], w[10:5], w[10:9], w[4:0], w[4:2]};
			2'd3: convert = {w[9:2], w[19:12], w[29:22]}; /* A2B10G10R10 */
			default: convert = w[23:0];
			endcase
		end
	endfunction

	/* A memory pixel to 10-bit RGB (30-bit: [29:20] R, [19:10] G, [9:0] B). */
	function [29:0] convert10;
		input [1:0] f;
		input [31:0] w;
		begin
			case (f)
			2'd0: convert10 = {{w[23:16], w[23:22]}, {w[15:8], w[15:14]}, {w[7:0], w[7:6]}}; /* BGRA8 */
			2'd1: convert10 = {{w[7:0], w[7:6]}, {w[15:8], w[15:14]}, {w[23:16], w[23:22]}}; /* RGBA8 */
			2'd2: convert10 = {{w[15:11], w[15:11]}, {w[10:5], w[10:7]}, {w[4:0], w[4:0]}}; /* RGB565 */
			2'd3: convert10 = {w[9:0], w[19:10], w[29:20]}; /* A2B10G10R10 */
			endcase
		end
	endfunction
	/* verilator lint_on UNUSEDSIGNAL */

	reg [23:0] pattern;

	always @(*) begin
`ifdef SYNTH_KINTEX7
		if (~(|h) || h_act_end_match || ~(|v) || v_act_end_match)
`elsif SYNTH_KINTEX_ULTRASCALE
		if (~(|h) || h_act_end_match || ~(|v) || v_act_end_match)
`elsif SYNTH_ASIC
		if (~(|h) || h_act_end_match || ~(|v) || v_act_end_match)
`else
		if (h == 12'd0 || h == ha_last || v == 12'd0 || v == va_last)
`endif
			pattern = 24'hFFFFFF;
		else
			case (bar)
			3'd0: pattern = 24'hFFFFFF;
			3'd1: pattern = 24'hFFFF00;
			3'd2: pattern = 24'h00FFFF;
			3'd3: pattern = 24'h00FF00;
			3'd4: pattern = 24'hFF00FF;
			3'd5: pattern = 24'hFF0000;
			3'd6: pattern = 24'h0000FF;
			default: pattern = 24'h000000;
			endcase
	end

`ifdef SYNTH_KINTEX7
	wire clr_rgb, clr_rgb_hi, clr_rgb10_lo, clr_rgb10_hi;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_rgb  (.I0(!running || !de_c_rgb), .O(clr_rgb));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_rgbh (.I0(!running || !de_c_rgb), .O(clr_rgb_hi));
	LUT1 #(.INIT(2'b10)) u_buf_clr_10l (.I0(!running || !de_c_rgb10), .O(clr_rgb10_lo));
	LUT1 #(.INIT(2'b10)) u_buf_clr_10h (.I0(!running || !de_c_rgb10), .O(clr_rgb10_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire clr_rgb, clr_rgb_hi, clr_rgb10_lo, clr_rgb10_hi;
	assign clr_rgb = !running || !de_c_rgb;
	assign clr_rgb_hi = !running || !de_c_rgb;
	assign clr_rgb10_lo = !running || !de_c_rgb10;
	assign clr_rgb10_hi = !running || !de_c_rgb10;
`else
	wire clr_rgb = !running || !de_c;
	wire clr_rgb_hi = clr_rgb;
	wire clr_rgb10_lo = clr_rgb;
	wire clr_rgb10_hi = clr_rgb;
`endif
	wire [29:0] pattern10 = {{pattern[23:16], pattern[23:22]}, {pattern[15:8], pattern[15:14]}, {pattern[7:0], pattern[7:6]}};
`ifdef SYNTH_ASIC
	wire clr_r0  = !run_r0  || !de_c_r0;
	wire clr_r1  = !run_r0  || !de_c_r1;
	wire clr_r2  = !run_r2  || !de_c_r2;
	wire clr_10a = !run_10a || !de_c_10a;
	wire clr_10b = !run_10b || !de_c_10b;
	wire clr_10c = !run_10c || !de_c_10c;
	wire clr_10d = !run_10d || !de_c_10d;
	wire [23:0] px_rgb_r0 = convert(fmt_r0, px_data);
	wire [23:0] px_rgb_r1 = convert(fmt_r1, px_data);
	wire [23:0] px_rgb_r2 = convert(fmt_r2, px_data);
	wire [29:0] px_10_a   = convert10(fmt_10a, px_data);
	wire [29:0] px_10_b   = convert10(fmt_10b, px_data);
	wire [29:0] px_10_c   = convert10(fmt_10c, px_data);
	wire [29:0] px_10_d   = convert10(fmt_10d, px_data);

	always @(posedge clk or posedge tgen_rst_b[44]) begin
		if (tgen_rst_b[44]) begin
			rgb <= 24'd0;
			rgb10 <= 30'd0;
			de <= 1'b0;
			hs <= 1'b0;
			vs <= 1'b0;
			frame_toggle <= 1'b0;
			vsync_toggle <= 1'b0;
			underflow_toggle <= 1'b0;
		end else begin
			de <= running && de_c;
			hs <= (running && hs_c) == pol[0];
			vs <= (running && vs_c) == pol[1];

			if (clr_r0)
				rgb[7:0] <= 8'd0;
			else if (tp_r0)
				rgb[7:0] <= pattern[7:0];
			else if (px_valid_vec[0])
				rgb[7:0] <= px_rgb_r0[7:0];
			else
				rgb[7:0] <= 8'd0;

			if (clr_r1)
				rgb[15:8] <= 8'd0;
			else if (tp_r1)
				rgb[15:8] <= pattern[15:8];
			else if (px_valid_vec[1])
				rgb[15:8] <= px_rgb_r1[15:8];
			else
				rgb[15:8] <= 8'd0;

			if (clr_r2)
				rgb[23:16] <= 8'd0;
			else if (tp_r2)
				rgb[23:16] <= pattern[23:16];
			else if (px_valid_vec[2])
				rgb[23:16] <= px_rgb_r2[23:16];
			else
				rgb[23:16] <= 8'd0;

			if (clr_10a)
				rgb10[7:0] <= 8'd0;
			else if (tp_10a)
				rgb10[7:0] <= pattern10[7:0];
			else if (px_valid_vec[3])
				rgb10[7:0] <= px_10_a[7:0];
			else
				rgb10[7:0] <= 8'd0;

			if (clr_10b)
				rgb10[15:8] <= 8'd0;
			else if (tp_10b)
				rgb10[15:8] <= pattern10[15:8];
			else if (px_valid_vec[4])
				rgb10[15:8] <= px_10_b[15:8];
			else
				rgb10[15:8] <= 8'd0;

			if (clr_10c)
				rgb10[23:16] <= 8'd0;
			else if (tp_10c)
				rgb10[23:16] <= pattern10[23:16];
			else if (px_valid_vec[5])
				rgb10[23:16] <= px_10_c[23:16];
			else
				rgb10[23:16] <= 8'd0;

			if (clr_10d)
				rgb10[29:24] <= 6'd0;
			else if (tp_10d)
				rgb10[29:24] <= pattern10[29:24];
			else if (px_valid_vec[6])
				rgb10[29:24] <= px_10_d[29:24];
			else
				rgb10[29:24] <= 6'd0;

			if (running && (~(|h)) && (~(|(v ^ vss))))
				vsync_toggle <= !vsync_toggle;
			if (running && (~(|h)) && (~(|(v ^ vse))))
				frame_toggle <= !frame_toggle;
			if (running && take && !px_valid)
				underflow_toggle <= !underflow_toggle;
		end
	end
`else
	wire [29:0] px_data10 = convert10(fmt, px_data);

	always @(posedge clk or posedge tgen_rst_b[45]) begin
		if (tgen_rst_b[45]) begin
			rgb <= 24'd0;
			rgb10 <= 30'd0;
			de <= 1'b0;
			hs <= 1'b0;
			vs <= 1'b0;
			frame_toggle <= 1'b0;
			vsync_toggle <= 1'b0;
			underflow_toggle <= 1'b0;
		end else begin
			de <= running && de_c;
			hs <= (running && hs_c) == pol[0];
			vs <= (running && vs_c) == pol[1];
			if (clr_rgb) begin
				rgb[11:0] <= 12'd0;
			end else if (tp) begin
				rgb[11:0] <= pattern[11:0];
			end else if (px_valid_rgb_lo) begin
				rgb[11:0] <= convert(fmt, px_data) & 12'hFFF;
			end else begin
				rgb[11:0] <= 12'd0;
			end
			if (clr_rgb_hi) begin
				rgb[23:12] <= 12'd0;
			end else if (tp) begin
				rgb[23:12] <= pattern[23:12];
			end else if (px_valid_rgb_hi) begin
				rgb[23:12] <= (convert(fmt, px_data) >> 12);
			end else begin
				rgb[23:12] <= 12'd0;
			end

			if (clr_rgb10_lo) begin
				rgb10[14:0] <= 15'd0;
			end else if (tp) begin
				rgb10[14:0] <= pattern10[14:0];
			end else if (px_valid_10l) begin
				rgb10[14:0] <= px_data10[14:0];
			end else begin
				rgb10[14:0] <= 15'd0;
			end

			if (clr_rgb10_hi) begin
				rgb10[29:15] <= 15'd0;
			end else if (tp) begin
				rgb10[29:15] <= pattern10[29:15];
			end else if (px_valid_10h) begin
				rgb10[29:15] <= px_data10[29:15];
			end else begin
				rgb10[29:15] <= 15'd0;
			end
			if (running && h == 12'd0 && v == vss)
				vsync_toggle <= !vsync_toggle;
			if (running && h == 12'd0 && v == vse)
				frame_toggle <= !frame_toggle;
			if (running && take && !px_valid_ctl)
				underflow_toggle <= !underflow_toggle;
		end
	end
`endif

	wire unused_ok = &{1'b0, bnd_co_unused, cnt_co_unused, vrr_co_unused,
		timing[287:258], timing[255:236], timing[223:204],
		timing[191:172], timing[159:140], timing[127:108], timing[95:76], timing[63:44],
		timing[31:12]};
endmodule

`default_nettype wire
