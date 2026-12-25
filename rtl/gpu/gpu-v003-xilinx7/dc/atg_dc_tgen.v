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
	/* Extended WSI / VRR ports (ws002-p010) */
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

	/* The bounds, registered. */
reg [11:0] ha_q, hss_q, hse_q, hlast_q, va_q, vss_q, vse_q, vlast_q, bar_w_q;
reg [1:0] pol_q;
wire [11:0] ha    = FX ? 12'd640 : ha_q;
wire [11:0] hss   = FX ? 12'd656 : hss_q;
wire [11:0] hse   = FX ? 12'd752 : hse_q;
wire [11:0] hlast = FX ? 12'd799 : hlast_q;
wire [11:0] va    = FX ? 12'd480 : va_q;
wire [11:0] vss   = FX ? 12'd490 : vss_q;
wire [11:0] vse   = FX ? 12'd492 : vse_q;
wire [11:0] vlast = FX ? 12'd524 : vlast_q;
wire [11:0] bar_w = FX ? 12'd80  : bar_w_q;
wire [1:0]  pol   = FX ? 2'd0    : pol_q;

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
wire [7:0] bnd_co_unused = {p1_co_unused, p2_co_unused};

	/* The counters, and the test pattern's bar and place in it.  running
	 * rises one cycle after enable with the counters still at the start of
	 * the vsync line. */
	 reg [11:0] v, bx;
	/* h's halves are written by their own always blocks. */
	 reg [5:0] h_lo, h_hi;
wire [11:0] h = {h_hi, h_lo};
	 reg [2:0] bar;
	reg running;

assign line = v;
assign col = h;

	/* TEST_PATTERN and FORMAT are taken while stopped and at each vsync,
	 * so a write of CTRL that clears them with ENABLE (whose am_sync is two
	 * cycles slower) does not change the frame being shown. */
	reg tp;
	reg [1:0] fmt;

	/* The counters' next values, and the last column of a bar, of the screen and its last line. */
wire [11:0] h_inc, v_inc, bx_inc;
wire [2:0] bar_inc;
wire [6:0] cnt_co_unused;

	am_add #(.W(12)) a_h (.a(h), .b(12'd0), .ci(1'b1), .s(h_inc), .co(cnt_co_unused[0]));
	am_add #(.W(12)) a_v (.a(v), .b(12'd0), .ci(1'b1), .s(v_inc), .co(cnt_co_unused[1]));
	am_add #(.W(12)) a_bx (.a(bx), .b(12'd0), .ci(1'b1), .s(bx_inc), .co(cnt_co_unused[2]));
	am_add #(.W(3)) a_bar (.a(bar), .b(3'd0), .ci(1'b1), .s(bar_inc), .co(cnt_co_unused[3]));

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
wire hs_c = h >= hss && h < hse;
reg vs_c_r;	/* written with v (below): the range of v's next value */
wire vs_c = vs_c_r;
wire px_valid_rgb, px_valid_10l, px_valid_10h, px_valid_ctl;
	assign px_valid_rgb = px_valid;
	assign px_valid_10l = px_valid;
	assign px_valid_10h = px_valid;
	assign px_valid_ctl = px_valid;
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
	 reg [11:0] vrr_lines;
wire [11:0] vrr_lines_inc;
wire vrr_co_unused;
	am_add #(.W(12)) a_vrr_lines (.a(vrr_lines), .b(12'd0), .ci(1'b1), .s(vrr_lines_inc), .co(vrr_co_unused));

reg [11:0] eff_vmax_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			eff_vmax_r <= 12'd0;
		else
			eff_vmax_r <= (d_vrr_vmax != 12'd0) ? d_vrr_vmax : vlast;
	end
wire [11:0] eff_vmax = eff_vmax_r;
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
			h_hi <= 6'd0;
			running <= 1'b0;
		end else if (!enable && (!running || (h_last_match && v_last_match))) begin
			h_hi <= 6'd0;
			running <= 1'b0;
		end else if (!running) begin
			running <= 1'b1;
			h_hi <= 6'd0;
		end else if (h_last_match_h1) begin
			h_hi <= 6'd0;
		end else begin
			h_hi <= h_inc[11:6];
		end
	end

wire v_step = running && h_last_match_v;
wire vrr_step = running && h_last_match_v;
wire [11:0] v_step_val = vrr_hold_v ? vss : (v_last_match ? 12'd0 : v_inc);
	/* vs_c_r follows the value v takes (the v always block below), so it is
	 * the range of the counters' v in the same cycle as hs_c and de_c. */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			vs_c_r <= 1'b0;
		else if (!running)
			vs_c_r <= (p1_vss >= vss && p1_vss < vse);
		else if (v_step)
			vs_c_r <= (v_step_val >= vss && v_step_val < vse);
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			v <= 12'd0;
		end else if (!running)
			v <= p1_vss;
		else if (v_step)
			v <= v_step_val;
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
			bx <= 12'd0;
		else if (bx_clr)
			bx <= 12'd0;
		else if (bx_match_b)
			bx <= 12'd0;
		else
			bx <= bx_inc;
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
		if (~(|h) || h_act_end_match || ~(|v) || v_act_end_match)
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

wire clr_rgb, clr_rgb10_lo, clr_rgb10_hi;
assign clr_rgb = !running || !de_c_rgb;
assign clr_rgb10_lo = !running || !de_c_rgb10;
assign clr_rgb10_hi = !running || !de_c_rgb10;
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
				rgb <= convert(fmt, px_data);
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
		timing[287:258], timing[255:236], timing[223:204],
		timing[191:172], timing[159:140], timing[127:108], timing[95:76], timing[63:44],
		timing[31:12]};
endmodule

`default_nettype wire
