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

module atg_dc_tgen #(
	parameter FIXED_VGA = 0	/* 640x480@60, syncs active low: the bounds are constants */
) (
	input wire clk,
	input wire rst_n,
	input wire enable,
	input wire test_pattern,
	input wire [1:0] format,
	input wire [287:0] timing,
	input wire px_valid,
	output wire px_ready,
	input wire [31:0] px_data,
	 output reg [23:0] rgb,
	 output reg de,
	 output reg hs,
	 output reg vs,
	 output reg frame_toggle,
	 output reg vsync_toggle,
	 output reg underflow_toggle,
	output wire [11:0] line,
	/* Extended WSI / VRR ports */
	input wire vrr_en,
	input wire flip_ready,
	input wire [11:0] vrr_vmax,
	output wire [11:0] col,
	output reg [29:0] rgb10
);

	localparam FX = (FIXED_VGA != 0);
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
	reg vrr_en_q, flip_ready_q;
	reg [11:0] vrr_vmax_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			vrr_en_q <= 1'b0;
			flip_ready_q <= 1'b0;
			vrr_vmax_q <= 12'd0;
		end else begin
			vrr_en_q <= vrr_en;
			flip_ready_q <= flip_ready;
			vrr_vmax_q <= vrr_vmax;
		end
	end
	wire d_vrr_en = !FX && vrr_en_q;
	wire d_flip_ready = flip_ready_q;
	wire [11:0] d_vrr_vmax = vrr_vmax_q;
`elsif SYNTH_KINTEX_ULTRASCALE
	reg vrr_en_q, flip_ready_q;
	reg [11:0] vrr_vmax_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			vrr_en_q <= 1'b0;
			flip_ready_q <= 1'b0;
			vrr_vmax_q <= 12'd0;
		end else begin
			vrr_en_q <= vrr_en;
			flip_ready_q <= flip_ready;
			vrr_vmax_q <= vrr_vmax;
		end
	end
	wire d_vrr_en = !FX && vrr_en_q;
	wire d_flip_ready = flip_ready_q;
	wire [11:0] d_vrr_vmax = vrr_vmax_q;
`elsif SYNTH_ASIC
	reg vrr_en_q, flip_ready_q, vrr_vmax_nz_lo, vrr_vmax_nz_hi;
	reg [11:0] vrr_vmax_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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
	wire d_vrr_en = !FX && vrr_en_q;
	wire d_flip_ready = flip_ready_q;
	wire [11:0] d_vrr_vmax = vrr_vmax_q;
`else
	wire d_vrr_en = !FX && vrr_en;
	wire d_flip_ready = flip_ready;
	wire [11:0] d_vrr_vmax = vrr_vmax;
`endif

	/* The bounds, registered when variable timing is enabled. */
	wire [11:0] ha, hss, hse, hlast, va, vss, vse, vlast, bar_w, p1_vss_eff;
	wire [1:0]  pol;
	wire [7:0]  bnd_co_unused;
	generate
	if (FIXED_VGA != 0) begin : g_timing_fx
		assign ha         = 12'd640;
		assign hss        = 12'd656;
		assign hse        = 12'd752;
		assign hlast      = 12'd799;
		assign va         = 12'd480;
		assign vss        = 12'd490;
		assign vse        = 12'd492;
		assign vlast      = 12'd524;
		assign bar_w      = 12'd80;
		assign pol        = 2'd0;
		assign p1_vss_eff = 12'd490;
		assign bnd_co_unused = 8'd0;
	end else begin : g_timing_var
		reg [11:0] ha_q, hss_q, hse_q, hlast_q, va_q, vss_q, vse_q, vlast_q, bar_w_q;
		reg [1:0] pol_q;
		assign ha    = ha_q;
		assign hss   = hss_q;
		assign hse   = hse_q;
		assign hlast = hlast_q;
		assign va    = va_q;
		assign vss   = vss_q;
		assign vse   = vse_q;
		assign vlast = vlast_q;
		assign bar_w = bar_w_q;
		assign pol   = pol_q;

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
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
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
		assign p1_vss_eff = p1_vss;

		wire [11:0] p2_hse_w, p2_hlast_w, p2_vse_w, p2_vlast_w;
		wire [3:0] p2_co_unused;
		am_add #(.W(12)) u_p2_hse   (.a(p1_hss), .b(p1_hs),       .ci(1'b0), .s(p2_hse_w),   .co(p2_co_unused[0]));
		am_add #(.W(12)) u_p2_hlast (.a(p1_hss), .b(p1_hshbp_m1), .ci(1'b0), .s(p2_hlast_w), .co(p2_co_unused[1]));
		am_add #(.W(12)) u_p2_vse   (.a(p1_vss), .b(p1_vs),       .ci(1'b0), .s(p2_vse_w),   .co(p2_co_unused[2]));
		am_add #(.W(12)) u_p2_vlast (.a(p1_vss), .b(p1_vsvbp_m1), .ci(1'b0), .s(p2_vlast_w), .co(p2_co_unused[3]));

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				ha_q    <= 12'd0;
				hss_q   <= 12'd0;
				hse_q   <= 12'd0;
				hlast_q <= 12'd0;
				va_q    <= 12'd0;
				vss_q   <= 12'd0;
				vse_q   <= 12'd0;
				vlast_q <= 12'd0;
				bar_w_q <= 12'd0;
				pol_q   <= 2'd0;
			end else begin
				ha_q    <= p1_ha;
				hss_q   <= p1_hss;
				hse_q   <= p2_hse_w;
				hlast_q <= p2_hlast_w;
				va_q    <= p1_va;
				vss_q   <= p1_vss;
				vse_q   <= p2_vse_w;
				vlast_q <= p2_vlast_w;
				bar_w_q <= {3'd0, p1_ha[11:3]};
				pol_q   <= p1_pol;
			end
		end
		assign bnd_co_unused = {p1_co_unused, p2_co_unused};
	end
	endgenerate

	/* The counters, and the test pattern's bar and place in it.  running
	 * rises one cycle after enable with the counters still at the start of
	 * the vsync line. */
	localparam integer HW  = (FIXED_VGA != 0) ? 10 : 12;
	localparam integer VW  = (FIXED_VGA != 0) ? 10 : 12;
	localparam integer BXW = (FIXED_VGA != 0) ? 7  : 12;
	(* extract_reset = "no" *)  reg [VW-1:0] v_q;
	(* extract_reset = "no" *)  reg [BXW-1:0] bx_q;
	/* h's halves are written by their own always blocks. */
	(* extract_reset = "no" *)  reg [5:0] h_lo;
	(* extract_reset = "no" *)  reg [HW-7:0] h_hi;
	wire [11:0] h, v, bx;
	(* extract_reset = "no" *)  reg [2:0] bar;
	reg running;

	assign line = v;
	assign col = h;

	/* TEST_PATTERN and FORMAT are taken while stopped and at each vsync,
	 * so a write of CTRL that clears them with ENABLE (whose am_sync is two
	 * cycles slower) does not change the frame being shown. */
	reg tp;
	reg [1:0] fmt;

	/* The counters' next values, and the last column of a bar, of the screen and its last line. */
	wire [HW-1:0] h_inc_n;
	wire [VW-1:0] v_inc_n;
	wire [BXW-1:0] bx_inc_n;
	wire [11:0] h_inc, v_inc, bx_inc;
	wire [2:0] bar_inc;
	wire [6:0] cnt_co_unused;

	am_add #(.W(HW))  a_h  (.a({h_hi, h_lo}), .b({HW{1'b0}}),  .ci(1'b1), .s(h_inc_n),  .co(cnt_co_unused[0]));
	am_add #(.W(VW))  a_v  (.a(v_q),          .b({VW{1'b0}}),  .ci(1'b1), .s(v_inc_n),  .co(cnt_co_unused[1]));
	am_add #(.W(BXW)) a_bx (.a(bx_q),         .b({BXW{1'b0}}), .ci(1'b1), .s(bx_inc_n), .co(cnt_co_unused[2]));
	am_add #(.W(3))   a_bar (.a(bar),         .b(3'd0),        .ci(1'b1), .s(bar_inc),  .co(cnt_co_unused[3]));

	generate
	if (FIXED_VGA != 0) begin : g_cnt_fx
		assign h      = {2'd0, h_hi, h_lo};
		assign v      = {2'd0, v_q};
		assign bx     = {5'd0, bx_q};
		assign h_inc  = {2'd0, h_inc_n};
		assign v_inc  = {2'd0, v_inc_n};
		assign bx_inc = {5'd0, bx_inc_n};
	end else begin : g_cnt_var
		assign h      = {h_hi, h_lo};
		assign v      = v_q;
		assign bx     = bx_q;
		assign h_inc  = h_inc_n;
		assign v_inc  = v_inc_n;
		assign bx_inc = bx_inc_n;
	end
	endgenerate

`ifdef SYNTH_KINTEX7
	wire [11:0] bar_last_w;
	am_sub #(.W(12)) s_barw (.a(bar_w), .b(12'd1), .bi(1'b0), .d(bar_last_w), .bo(cnt_co_unused[4]));
	reg [11:0] bar_last_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			bar_last_r <= 12'd0;
		else
			bar_last_r <= bar_last_w;
	end
	wire [11:0] bar_last = bar_last_r;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [11:0] bar_last_w;
	am_sub #(.W(12)) s_barw (.a(bar_w), .b(12'd1), .bi(1'b0), .d(bar_last_w), .bo(cnt_co_unused[4]));
	reg [11:0] bar_last_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			bar_last_r <= 12'd0;
		else
			bar_last_r <= bar_last_w;
	end
	wire [11:0] bar_last = FX ? 12'd79 : bar_last_r;
`elsif SYNTH_ASIC
	wire [11:0] bar_last_w;
	am_sub #(.W(12)) s_barw (.a(bar_w), .b(12'd1), .bi(1'b0), .d(bar_last_w), .bo(cnt_co_unused[4]));
	reg [11:0] bar_last_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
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
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ha_last_r  <= 12'd0;
			va_last_r  <= 12'd0;
			hlast_m1_r <= 12'd0;
		end else begin
			ha_last_r  <= ha_last_w;
			va_last_r  <= va_last_w;
			hlast_m1_r <= hlast_m1_w;
		end
	end
	wire [11:0] ha_last = FX ? 12'd639 : ha_last_r;
	wire [11:0] va_last = FX ? 12'd479 : va_last_r;
	wire [11:0] hlast_m1 = FX ? 12'd798 : hlast_m1_r;
`elsif SYNTH_ASIC
	wire [11:0] ha_last_w, va_last_w, hlast_m1_w, hss_m1_w, hse_m1_w;
	wire [2:0] hm1_bo_unused;
	am_sub #(.W(12)) s_ha   (.a(ha),    .b(12'd1), .bi(1'b0), .d(ha_last_w),  .bo(cnt_co_unused[5]));
	am_sub #(.W(12)) s_va   (.a(va),    .b(12'd1), .bi(1'b0), .d(va_last_w),  .bo(cnt_co_unused[6]));
	am_sub #(.W(12)) s_hlm1 (.a(hlast), .b(12'd1), .bi(1'b0), .d(hlast_m1_w), .bo(hm1_bo_unused[0]));
	am_sub #(.W(12)) s_hssm (.a(hss),   .b(12'd1), .bi(1'b0), .d(hss_m1_w),   .bo(hm1_bo_unused[1]));
	am_sub #(.W(12)) s_hsem (.a(hse),   .b(12'd1), .bi(1'b0), .d(hse_m1_w),   .bo(hm1_bo_unused[2]));
	reg [11:0] ha_last_r, va_last_r, hlast_m1_r, hss_m1_r, hse_m1_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			v_last_match_r <= 1'b0;
		else
			v_last_match_r <= ~(|diff_vlast);
	end
	wire v_last_match = v_last_match_r;
	wire [11:0] diff_valast = v ^ va_last;
	wire v_act_end_match = ~(|diff_valast);

	reg h_act_r, v_act_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			v_last_match_r <= 1'b0;
		else
			v_last_match_r <= ~(|diff_vlast);
	end
	wire v_last_match = v_last_match_r;
	wire [11:0] diff_valast = v ^ va_last;
	wire v_act_end_match = ~(|diff_valast);

	reg h_act_r, v_act_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			v_last_match_r <= 1'b0;
		else
			v_last_match_r <= ~(|diff_vlast);
	end
	wire v_last_match = v_last_match_r;
	wire [11:0] diff_valast = v ^ va_last;
	wire v_act_end_match = ~(|diff_valast);

	reg h_act_r0, h_act_r1, h_act_r2, h_act_10a, h_act_10b, h_act_10c, h_act_10d, h_act_ctl;
	reg v_act_r0, v_act_r1, v_act_r2, v_act_10a, v_act_10b, v_act_10c, v_act_10d, v_act_ctl;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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
`endif
	wire hs_c = h >= hss && h < hse;
`ifdef SYNTH_KINTEX7
	reg vs_c_r;	/* written with v (below): the range of v's next value */
	wire vs_c = vs_c_r;
`elsif SYNTH_KINTEX_ULTRASCALE
	reg vs_c_r;	/* written with v (below): the range of v's next value */
	wire vs_c = vs_c_r;
`elsif SYNTH_ASIC
	reg vs_c_r;
	wire v_ge_vss = (v[11:6] > vss[11:6]) || ((v[11:6] == vss[11:6]) && (v[5:0] >= vss[5:0]));
	wire v_lt_vse = (v[11:6] < vse[11:6]) || ((v[11:6] == vse[11:6]) && (v[5:0] < vse[5:0]));
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			vs_c_r <= 1'b0;
		else
			vs_c_r <= v_ge_vss && v_lt_vse;
	end
	wire vs_c = vs_c_r;
`else
	wire vs_c = v >= vss && v < vse;
`endif
`ifdef SYNTH_KINTEX7
	wire px_valid_rgb, px_valid_10l, px_valid_10h, px_valid_ctl;
	LUT1 #(.INIT(2'b10)) u_buf_pxv_r   (.I0(px_valid), .O(px_valid_rgb));
	LUT1 #(.INIT(2'b10)) u_buf_pxv_10l (.I0(px_valid), .O(px_valid_10l));
	LUT1 #(.INIT(2'b10)) u_buf_pxv_10h (.I0(px_valid), .O(px_valid_10h));
	LUT1 #(.INIT(2'b10)) u_buf_pxv_ctl (.I0(px_valid), .O(px_valid_ctl));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire px_valid_rgb, px_valid_10l, px_valid_10h, px_valid_ctl;
	assign px_valid_rgb = px_valid;
	assign px_valid_10l = px_valid;
	assign px_valid_10h = px_valid;
	assign px_valid_ctl = px_valid;
`else
	wire px_valid_rgb = px_valid;
	wire px_valid_10l = px_valid;
	wire px_valid_10h = px_valid;
	wire px_valid_ctl = px_valid;
`endif
	wire take = de_c && !tp;
	assign px_ready = running && px_valid_ctl && (take || vs_c);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			tp <= 1'b0;
			fmt <= 2'd0;
		end else begin
			if (!running || (h == 12'd0 && v == vss))
				tp <= test_pattern;
			if (!running || (v == vlast))
				fmt <= format;
		end
	end

	reg vrr_flip_latched;
	(* extract_reset = "no" *)  reg [11:0] vrr_lines;
	wire [11:0] vrr_lines_inc;
	wire vrr_co_unused;
	am_add #(.W(12)) a_vrr_lines (.a(vrr_lines), .b(12'd0), .ci(1'b1), .s(vrr_lines_inc), .co(vrr_co_unused));

`ifdef SYNTH_KINTEX7
	reg [11:0] eff_vmax_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			eff_vmax_r <= 12'd0;
		else
			eff_vmax_r <= (d_vrr_vmax != 12'd0) ? d_vrr_vmax : vlast;
	end
	wire [11:0] eff_vmax = eff_vmax_r;
`elsif SYNTH_KINTEX_ULTRASCALE
	reg [11:0] eff_vmax_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			eff_vmax_r <= 12'd0;
		else
			eff_vmax_r <= (d_vrr_vmax != 12'd0) ? d_vrr_vmax : vlast;
	end
	wire [11:0] eff_vmax = eff_vmax_r;
`elsif SYNTH_ASIC
	reg [11:0] eff_vmax_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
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
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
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

	reg h_last_match_h0;
	reg h_last_match_h1;
	reg h_last_match_v;
	reg h_last_match_b;
	reg h_last_match_t;
	wire h_next_is_last = ~(|(h ^ hlast_m1_r));
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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
`elsif SYNTH_KINTEX_ULTRASCALE
	reg vrr_hold_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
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

	reg h_last_match_h0;
	reg h_last_match_h1;
	reg h_last_match_v;
	reg h_last_match_b;
	reg h_last_match_t;
	wire h_next_is_last = ~(|(h ^ hlast_m1));
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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
	reg vrr_hold_v_lo_r, vrr_hold_v_hi_r, vrr_hold_vp2_lo_r, vrr_hold_vp2_hi_r, vrr_hold_l_r, vrr_hold_t_r;
	wire vrr_en_cond = d_vrr_en && (~(|(v ^ vss))) && !d_flip_ready && !vrr_flip_latched && vrr_lt_vmax_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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

	reg h_last_match_h0;
	reg h_last_match_h1;
	reg h_last_match_v;
	reg h_last_match_v_hi;
	reg h_last_match_vp2;
	reg h_last_match_vp2_hi;
	reg h_last_match_vrr;
	reg h_last_match_b;
	reg h_last_match_t;
	wire h_next_is_last = ~(|(h ^ hlast_m1_r));
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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
	reg h_last_match_h0;
	reg h_last_match_h1;
	reg h_last_match_v;
	reg h_last_match_b;
	reg h_last_match_t;
	wire h_next_is_last = (h_inc == hlast);
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			vrr_flip_latched <= 1'b0;
		end else if (!running) begin
			vrr_flip_latched <= 1'b0;
		end else begin
			if (d_flip_ready)
				vrr_flip_latched <= 1'b1;
			else if (vrr_take)
				vrr_flip_latched <= 1'b0;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			h_lo <= 6'd0;
		end else if (!running) begin
			h_lo <= 6'd0;
		end else if (h_last_match_h0) begin
			h_lo <= 6'd0;
		end else begin
			h_lo <= h_inc[5:0];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			h_hi <= {(HW-6){1'b0}};
			running <= 1'b0;
		end else if (!enable && (!running || (h_last_match && v_last_match))) begin
			h_hi <= {(HW-6){1'b0}};
			running <= 1'b0;
		end else if (!running) begin
			running <= 1'b1;
			h_hi <= {(HW-6){1'b0}};
		end else if (h_last_match_h1) begin
			h_hi <= {(HW-6){1'b0}};
		end else begin
			h_hi <= h_inc[HW-1:6];
		end
	end

	wire v_step = running && h_last_match_v;
	wire vrr_step = running && h_last_match_v;
	wire [11:0] v_step_val = vrr_hold_v ? vss : (v_last_match ? 12'd0 : v_inc);
	/* vs_c_r follows the value v takes (the v always block below), so it is
	 * the range of the counters' v in the same cycle as hs_c and de_c. */
`ifdef SYNTH_KINTEX7
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			vs_c_r <= 1'b0;
		else if (!running)
			vs_c_r <= FX ? 1'b1 : (p1_vss_eff >= vss && p1_vss_eff < vse);
		else if (v_step)
			vs_c_r <= (v_step_val >= vss && v_step_val < vse);
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			vs_c_r <= 1'b0;
		else if (!running)
			vs_c_r <= FX ? 1'b1 : (p1_vss_eff >= vss && p1_vss_eff < vse);
		else if (v_step)
			vs_c_r <= (v_step_val >= vss && v_step_val < vse);
	end
`endif

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			v_q <= {VW{1'b0}};
		end else if (!running)
			v_q <= FX ? vss[VW-1:0] : p1_vss_eff[VW-1:0];
		else if (v_step)
			v_q <= v_step_val[VW-1:0];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			vrr_lines <= 12'd0;
		else if (!running)
			vrr_lines <= 12'd0;
		else if (vrr_step)
			vrr_lines <= vrr_hold_l ? vrr_lines_inc : 12'd0;
	end

	wire bx_clr = !running || h_last_match_b;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			bx_q <= {BXW{1'b0}};
		else if (bx_clr)
			bx_q <= {BXW{1'b0}};
		else if (bx_match_b)
			bx_q <= {BXW{1'b0}};
		else
			bx_q <= bx_inc[BXW-1:0];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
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
	wire clr_rgb, clr_rgb10_lo, clr_rgb10_hi;
	LUT1 #(.INIT(2'b10)) u_buf_clr_rgb (.I0(!running || !de_c_rgb), .O(clr_rgb));
	LUT1 #(.INIT(2'b10)) u_buf_clr_10l (.I0(!running || !de_c_rgb10), .O(clr_rgb10_lo));
	LUT1 #(.INIT(2'b10)) u_buf_clr_10h (.I0(!running || !de_c_rgb10), .O(clr_rgb10_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire clr_rgb, clr_rgb10_lo, clr_rgb10_hi;
	assign clr_rgb = !running || !de_c_rgb;
	assign clr_rgb10_lo = !running || !de_c_rgb10;
	assign clr_rgb10_hi = !running || !de_c_rgb10;
`else
	wire clr_rgb = !running || !de_c;
	wire clr_rgb10_lo = clr_rgb;
	wire clr_rgb10_hi = clr_rgb;
`endif
	wire [29:0] pattern10 = {{pattern[23:16], pattern[23:22]}, {pattern[15:8], pattern[15:14]}, {pattern[7:0], pattern[7:6]}};
	wire [29:0] px_data10 = convert10(fmt, px_data);

	reg uf_seen;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			uf_seen <= 1'b0;
		end else if (!running || (h == 12'd0 && v == vss)) begin
			uf_seen <= 1'b0;
		end else if (take && !px_valid_ctl) begin
			uf_seen <= 1'b1;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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
				rgb <= 24'd0;
			end else if (tp) begin
				rgb <= pattern;
			end else if (px_valid_rgb) begin
				/* FIXED_VGA omits RGB565 (2'd2), so fmt[1] selects A2B10G10R10. */
				rgb <= FX ? (fmt[1] ? {px_data[9:2], px_data[19:12], px_data[29:22]} :
				             fmt[0] ? {px_data[7:0], px_data[15:8], px_data[23:16]} :
				                      px_data[23:0])
				          : convert(fmt, px_data);
			end else begin
				rgb <= 24'd0;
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
			if (running && take && !px_valid_ctl && !uf_seen)
				underflow_toggle <= !underflow_toggle;
		end
	end

	wire unused_ok = &{1'b0, bnd_co_unused, cnt_co_unused, vrr_co_unused,
		t_ha, t_hfp, t_hs, t_hbp, t_va, t_vfp, t_vs, t_vbp, t_pol, p1_vss_eff,
		timing[287:258], timing[255:236], timing[223:204],
		timing[191:172], timing[159:140], timing[127:108], timing[95:76], timing[63:44],
		timing[31:12]};
endmodule

`default_nettype wire
