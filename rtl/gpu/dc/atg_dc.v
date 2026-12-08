/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_dc: the display controller (DISP2, docs/ghci.md section 13.2), a
 * unit of the GPU in atg_top: registers and DMA in gclk, a pixel FIFO
 * (am_afifo) to the pixel clock, the timing generator, a TMDS encoder and
 * a parallel output, optional I2C; one AMB client port (MC client C_DC).
 * The CP reaches it through atg_cp_disp: the internal register bus (d_*),
 * the flips (flip_*, taken) and the status for the records.
 *
 * Wiring of its children; see spec/gpu/dc/atg_dc.md.  The only clock
 * crossings: the pixel FIFO (am_afifo), ENABLE and CTRL.RESET to pclk, the
 * event toggles and the line to gclk (am_sync).  The timing, format and
 * test pattern are quasi-static and go to pclk directly (atg_dc_regs).
 * rst_n is the board reset; the DC's own CTRL.RESET (dc_reset) resets the
 * gclk side of the FIFO, the I2C master and the event synchronisers, and
 * clears the DMA (whose count of outstanding reads survives it).
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

module atg_dc #(
`ifdef SYNTH_KINTEX7
	parameter REG_RDATA = 1,
`elsif SYNTH_KINTEX_ULTRASCALE
	parameter REG_RDATA = 1,
`else
	parameter REG_RDATA = 0,
`endif
	parameter HAS_I2C = 0,	/* ADV7511 I2C master present (KC705, DC_CAPS[2]) */
`ifdef CFG_DC_ENABLE_CURSOR
	parameter HAS_CURSOR = (`CFG_DC_ENABLE_CURSOR != 0),	/* the cursor plane, plane 1 (DC_CAPS[8], atg_dc_cursor) */
`else
	parameter HAS_CURSOR = 1,	/* the cursor plane, plane 1 (DC_CAPS[8], atg_dc_cursor) */
`endif
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter FIFO_LOG2 = 11,	/* Pixel FIFO depth (2048 words, ws001-p038: 13.8 us margin at 1080p@60Hz) */
	parameter PX_FMT = 0,	/* The parallel output: 0 RGB888 (px_rgb = {r, g, b}), 1 YCbCr 4:2:2 16-bit (px_rgb = {8'd0, C, Y}, the KC705's ADV7511, atg_dc_ycc) */
	parameter TEST_MODE = 0,	/* 1: a simulation's one small mode instead of the board's two (atg_dc_mode) */
	parameter I2C_CLK_DIV = 250,
	parameter [31:0] SCL_TIMEOUT_CYCLES = 32'd2500000	/* 25 ms at 100 MHz (atg_dc_i2c) */
) (
	input wire clk,
	input wire rst_n,
	input wire pclk,
	input wire prst_n,
	/* The internal register bus (from atg_cp_disp) */
	(* max_fanout = 16 *) input wire d_we,
	(* max_fanout = 16 *) input wire [5:0] d_idx,
	(* max_fanout = 16 *) input wire [31:0] d_wdata,
	(* max_fanout = 16 *) input wire [31:0] d_wmask,
	(* max_fanout = 16 *) input wire [5:0] d_ridx,
	output wire [31:0] d_rdata,
	/* Flips and the status for the records (atg_cp_disp) */
	(* max_fanout = 16 *) input wire flip_valid,
	(* max_fanout = 16 *) input wire flip_plane,
	input wire [31:0] flip_base,
	output wire [1:0] taken,
	output wire [1:0] taken_cancel,
	output wire [1:0] pending,
	input wire [1:0] dc_err,
	output wire idle,
	output wire [31:0] frame_count,
	/* Events (one-cycle pulses): IRQ_STATUS VBLANK, DISP_ERROR, HOTPLUG */
	output wire ev_vblank,
	output wire ev_error,
	output wire ev_hotplug,
	output wire irq_display,
	output wire pclk_sel,
	/* Watermark preemption signals to MC (ws001-p039) */
	output wire dc_urgent,
	output wire dc_panic,
	/* AMB client port (design §4.1) */
	output wire req_valid,
	input wire req_ready,
	output wire req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] req_line,
	output wire [LINE_BYTES-1:0] req_be,
	output wire [LINE_BYTES*8-1:0] req_wdata,
	output wire [7:0] req_tag,
	input wire rsp_valid,
	input wire rsp_write,
	input wire [7:0] rsp_tag,
	input wire [LINE_BYTES*8-1:0] rsp_rdata,
	input wire rsp_error,
	/* Video outputs (pclk) */
	output wire [29:0] tmds,
	output wire [23:0] px_rgb,
	output wire px_de,
	output wire px_hs,
	output wire px_vs,
	/* I2C (gclk; open drain through the board's IOBUF) */
	output wire scl_t,
	input wire scl_i,
	output wire sda_t,
	input wire sda_i
);
	wire enable, test_pattern, blank, dc_reset, dc_reset_dma, dma_idle, dma_done, dma_err;
	wire [1:0] format;
	wire [31:0] fb_stride, fb_size, fb_base, fb_base_hi, cursor_base_hi, scan_sum, scan_words;
	wire cur_imm;
	wire [287:0] timing;
	wire i2c_we;
	wire [1:0] i2c_idx, i2c_ridx;
	wire [31:0] i2c_wdata, i2c_rdata;
	wire px_w_valid, px_w_ready, px_r_valid, px_r_ready;
	wire [31:0] px_w_data, px_r_data;

`ifdef SYNTH_KINTEX7
	wire [31:0] d_wdata_b0, d_wdata_b1;
	wire [31:0] d_wmask_b0, d_wmask_b1;
	genvar gwb;
	generate
		for (gwb = 0; gwb < 32; gwb = gwb + 1) begin : g_wdata_buf
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_d0 (.I0(d_wdata[gwb]), .O(d_wdata_b0[gwb]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_d1 (.I0(d_wdata[gwb]), .O(d_wdata_b1[gwb]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_m0 (.I0(d_wmask[gwb]), .O(d_wmask_b0[gwb]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_m1 (.I0(d_wmask[gwb]), .O(d_wmask_b1[gwb]));
		end
	endgenerate
	wire flip_valid_b0 = flip_valid;
	wire flip_valid_b1;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_fv1 (.I0(flip_valid), .O(flip_valid_b1));
	wire flip_plane_b0, flip_plane_b1;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_fp0 (.I0(flip_plane), .O(flip_plane_b0));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_fp1 (.I0(flip_plane), .O(flip_plane_b1));
	wire rsp_error_b0, rsp_error_b1;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_re0 (.I0(rsp_error), .O(rsp_error_b0));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_re1 (.I0(rsp_error), .O(rsp_error_b1));
	wire d_we_b0 = d_we;
	wire d_we_b1;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_we1 (.I0(d_we), .O(d_we_b1));
	wire [5:0] d_idx_b0 = d_idx;
	wire [5:0] d_idx_b1;
	wire [5:0] d_ridx_b0, d_ridx_b1;
	genvar gib;
	generate
		for (gib = 0; gib < 6; gib = gib + 1) begin : g_idx_buf
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_i1 (.I0(d_idx[gib]), .O(d_idx_b1[gib]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ri0 (.I0(d_ridx[gib]), .O(d_ridx_b0[gib]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ri1 (.I0(d_ridx[gib]), .O(d_ridx_b1[gib]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [31:0] d_wdata_b0, d_wdata_b1;
	wire [31:0] d_wmask_b0, d_wmask_b1;
	genvar gwb;
	generate
		for (gwb = 0; gwb < 32; gwb = gwb + 1) begin : g_wdata_buf
			assign d_wdata_b0[gwb] = d_wdata[gwb];
			assign d_wdata_b1[gwb] = d_wdata[gwb];
			assign d_wmask_b0[gwb] = d_wmask[gwb];
			assign d_wmask_b1[gwb] = d_wmask[gwb];
		end
	endgenerate
	wire flip_valid_b0 = flip_valid;
	wire flip_valid_b1;
	assign flip_valid_b1 = flip_valid;
	wire flip_plane_b0, flip_plane_b1;
	assign flip_plane_b0 = flip_plane;
	assign flip_plane_b1 = flip_plane;
	wire rsp_error_b0, rsp_error_b1;
	assign rsp_error_b0 = rsp_error;
	assign rsp_error_b1 = rsp_error;
	wire d_we_b0 = d_we;
	wire d_we_b1;
	assign d_we_b1 = d_we;
	wire [5:0] d_idx_b0 = d_idx;
	wire [5:0] d_idx_b1;
	wire [5:0] d_ridx_b0, d_ridx_b1;
	genvar gib;
	generate
		for (gib = 0; gib < 6; gib = gib + 1) begin : g_idx_buf
			assign d_idx_b1[gib] = d_idx[gib];
			assign d_ridx_b0[gib] = d_ridx[gib];
			assign d_ridx_b1[gib] = d_ridx[gib];
		end
	endgenerate
`else
	wire [31:0] d_wdata_b0 = d_wdata, d_wdata_b1 = d_wdata;
	wire [31:0] d_wmask_b0 = d_wmask, d_wmask_b1 = d_wmask;
	wire flip_valid_b0 = flip_valid, flip_valid_b1 = flip_valid;
	wire flip_plane_b0 = flip_plane, flip_plane_b1 = flip_plane;
	wire rsp_error_b0 = rsp_error, rsp_error_b1 = rsp_error;
	wire d_we_b0 = d_we, d_we_b1 = d_we;
	wire [5:0] d_idx_b0 = d_idx, d_idx_b1 = d_idx;
	wire [5:0] d_ridx_b0 = d_ridx, d_ridx_b1 = d_ridx;
`endif

	wire de, hs, vs;
	wire frame_toggle, vsync_toggle, underflow_toggle;
	wire [11:0] p_line;
	wire [2:0] g_toggles;
	reg [2:0] g_toggles_q;
`ifdef SYNTH_KINTEX7
	(* keep = "true" *) wire dc_top_rst_high;
	LUT1 #(.INIT(2'b01)) u_top_rst_inv (.I0(rst_n), .O(dc_top_rst_high));
	wire rst_high = dc_top_rst_high;

	(* keep = "true" *) wire dc_top_prst_high;
	LUT1 #(.INIT(2'b01)) u_top_prst_inv (.I0(prst_n), .O(dc_top_prst_high));
	wire prst_high = dc_top_prst_high;

	(* keep = "true" *) wire dc_rst_high;
	LUT2 #(.INIT(4'b1101)) u_top_dc_rst (.I0(rst_n), .I1(dc_reset), .O(dc_rst_high));
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true" *) wire dc_top_rst_high;
	LUT1 #(.INIT(2'b01)) u_top_rst_inv (.I0(rst_n), .O(dc_top_rst_high));
	wire rst_high = dc_top_rst_high;

	(* keep = "true" *) wire dc_top_prst_high;
	LUT1 #(.INIT(2'b01)) u_top_prst_inv (.I0(prst_n), .O(dc_top_prst_high));
	wire prst_high = dc_top_prst_high;

	(* keep = "true" *) wire dc_rst_high;
	LUT2 #(.INIT(4'b1101)) u_top_dc_rst (.I0(rst_n), .I1(dc_reset), .O(dc_rst_high));
`else
	(* keep = "true" *) wire rst_high = !rst_n;
	(* keep = "true" *) wire prst_high = !prst_n;
`ifdef SYNTH_ASIC
	wire enable_cur, enable_dma, dc_reset_cur, dc_reset_mode;
	(* keep = "true" *) wire dc_rst_high = !rst_n || dc_reset_mode;
`else
	(* keep = "true" *) wire dc_rst_high = !rst_n || dc_reset;
`endif
`endif
	wire dc_rst_n = !dc_rst_high;
	wire g_rst_n = dc_rst_n;
	wire [31:0] regs_rdata, mode_rdata;
	wire connected;
	wire [31:0] cur_pos, cursor_base;
	wire cur_show;

	/* Extended WSI / HDR / VRR / Plane2 signals */
	wire hdr_en, vrr_en, flip_ready, plane2_en;
	wire [11:0] vrr_vmax;
	wire [11:0] plane2_pos_x, plane2_pos_y, plane2_width, plane2_height;
	wire [7:0]  plane2_alpha;
	wire        plane2_colorkey_en, plane2_yuv_mode;
	wire [23:0] plane2_colorkey;

	wire clk_g = clk;
	wire p_clk = pclk;

	(* keep = "true" *) wire rst_n_net = rst_n;
	(* max_fanout = 16 *) wire rsp_error_b = rsp_error;
	(* max_fanout = 16 *) wire enable_b = enable;
	(* max_fanout = 16 *) wire flip_valid_b = flip_valid;
	(* max_fanout = 16 *) wire flip_plane_b = flip_plane;

`ifdef SYNTH_KINTEX7
	(* keep = "true" *) wire [1:0] format_dma, format_cursor, format_tgen;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_fmt_d0 (.I0(format[0]), .O(format_dma[0]));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_fmt_d1 (.I0(format[1]), .O(format_dma[1]));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_fmt_c0 (.I0(format[0]), .O(format_cursor[0]));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_fmt_c1 (.I0(format[1]), .O(format_cursor[1]));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_fmt_t0 (.I0(format[0]), .O(format_tgen[0]));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_fmt_t1 (.I0(format[1]), .O(format_tgen[1]));

	(* keep = "true" *) wire connected_regs;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_conn (.I0(connected), .O(connected_regs));

	wire [15:0] fb_size_cur_w;
	genvar gfb;
	generate
		for (gfb = 0; gfb < 16; gfb = gfb + 1) begin : g_fb_cur_buf
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_fbc (.I0(fb_size[gfb]), .O(fb_size_cur_w[gfb]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true" *) wire [1:0] format_dma, format_cursor, format_tgen;
	assign format_dma[0] = format[0];
	assign format_dma[1] = format[1];
	assign format_cursor[0] = format[0];
	assign format_cursor[1] = format[1];
	assign format_tgen[0] = format[0];
	assign format_tgen[1] = format[1];

	(* keep = "true" *) wire connected_regs;
	assign connected_regs = connected;

	wire [15:0] fb_size_cur_w;
	genvar gfb;
	generate
		for (gfb = 0; gfb < 16; gfb = gfb + 1) begin : g_fb_cur_buf
			assign fb_size_cur_w[gfb] = fb_size[gfb];
		end
	endgenerate
`else
	wire [1:0] format_dma = format, format_cursor = format, format_tgen = format;
	wire connected_regs = connected;
	wire [15:0] fb_size_cur_w = fb_size[15:0];
`endif

	(* max_fanout = 16 *) wire p_hdr_en, p_vrr_en, p_flip_ready, p_plane2_en;
	(* DONT_TOUCH = "TRUE" *) am_sync sync_hdr (.clk(p_clk), .rst_n(prst_n), .d(hdr_en), .q(p_hdr_en));
	(* DONT_TOUCH = "TRUE" *) am_sync sync_vrr (.clk(p_clk), .rst_n(prst_n), .d(vrr_en), .q(p_vrr_en));
	(* DONT_TOUCH = "TRUE" *) am_sync sync_fr  (.clk(p_clk), .rst_n(prst_n), .d(flip_ready), .q(p_flip_ready));
	(* DONT_TOUCH = "TRUE" *) am_sync sync_p2  (.clk(p_clk), .rst_n(prst_n), .d(plane2_en), .q(p_plane2_en));
`ifdef SYNTH_ASIC
	wire p_plane2_en_hr0, p_plane2_en_hr1, p_plane2_en_hg0, p_plane2_en_hg1, p_plane2_en_hb0, p_plane2_en_hb1;
	am_sync sync_p2_hr0 (.clk(p_clk), .rst_n(prst_n), .d(plane2_en), .q(p_plane2_en_hr0));
	am_sync sync_p2_hr1 (.clk(p_clk), .rst_n(prst_n), .d(plane2_en), .q(p_plane2_en_hr1));
	am_sync sync_p2_hg0 (.clk(p_clk), .rst_n(prst_n), .d(plane2_en), .q(p_plane2_en_hg0));
	am_sync sync_p2_hg1 (.clk(p_clk), .rst_n(prst_n), .d(plane2_en), .q(p_plane2_en_hg1));
	am_sync sync_p2_hb0 (.clk(p_clk), .rst_n(prst_n), .d(plane2_en), .q(p_plane2_en_hb0));
	am_sync sync_p2_hb1 (.clk(p_clk), .rst_n(prst_n), .d(plane2_en), .q(p_plane2_en_hb1));
`elsif SYNTH_KINTEX7
	wire p_plane2_en_hr0, p_plane2_en_hr1, p_plane2_en_hg0, p_plane2_en_hg1, p_plane2_en_hb0, p_plane2_en_hb1;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_p2_hr0 (.I0(p_plane2_en), .O(p_plane2_en_hr0));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_p2_hr1 (.I0(p_plane2_en), .O(p_plane2_en_hr1));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_p2_hg0 (.I0(p_plane2_en), .O(p_plane2_en_hg0));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_p2_hg1 (.I0(p_plane2_en), .O(p_plane2_en_hg1));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_p2_hb0 (.I0(p_plane2_en), .O(p_plane2_en_hb0));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_p2_hb1 (.I0(p_plane2_en), .O(p_plane2_en_hb1));
`else
	wire p_plane2_en_hr0 = p_plane2_en, p_plane2_en_hr1 = p_plane2_en;
	wire p_plane2_en_hg0 = p_plane2_en, p_plane2_en_hg1 = p_plane2_en;
	wire p_plane2_en_hb0 = p_plane2_en, p_plane2_en_hb1 = p_plane2_en;
`endif

	/* pclk → gclk events as toggles (am_sync), edges here. */
	am_sync #(.W(3)) sync_ev (
		.clk(clk_g), .rst_n(1'b1), .d({underflow_toggle, vsync_toggle, frame_toggle}),
		.q(g_toggles)
	);
	always @(posedge clk_g) begin
		if (rst_high)
			g_toggles_q <= 3'd0;
		else
			g_toggles_q <= g_toggles;
	end
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] g_ev;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:1] g_ev_regs;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] g_ev_dma;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] g_ev_cursor;
	always @(posedge clk_g) begin
		if (dc_rst_high) begin
			g_ev <= 3'd0;
			g_ev_regs <= 2'd0;
			g_ev_dma <= 3'd0;
			g_ev_cursor <= 3'd0;
		end else begin
			g_ev <= g_toggles ^ g_toggles_q;
			g_ev_regs <= g_toggles[2:1] ^ g_toggles_q[2:1];
			g_ev_dma <= g_toggles ^ g_toggles_q;
			g_ev_cursor <= g_toggles ^ g_toggles_q;
		end
	end

	/* gclk → pclk: ENABLE, and CTRL.RESET (a 32-cycle pulse) so that both
	 * sides of the pixel FIFO are reset together (am_afifo's rule). */
	wire p_dc_reset;
	(* max_fanout = 16 *) wire p_enable;
	(* DONT_TOUCH = "TRUE" *) am_sync sync_en (.clk(p_clk), .rst_n(prst_n), .d(enable_b), .q(p_enable));
	am_sync sync_rst (.clk(p_clk), .rst_n(prst_n), .d(dc_reset), .q(p_dc_reset));
	(* keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg p_enable_q_tgen, p_enable_q_p2;
	always @(posedge p_clk) begin
		p_enable_q_tgen <= p_enable;
		p_enable_q_p2 <= p_enable;
	end
	(* dont_touch = "true" *) wire p_rst_high = !prst_n || p_dc_reset;
	(* dont_touch = "true" *) wire p_rst_n = !p_rst_high;
	wire [5:0] p_rst_n_sub;
`ifdef SYNTH_KINTEX7
	genvar gi_prst;
	generate
		for (gi_prst = 0; gi_prst < 6; gi_prst = gi_prst + 1) begin : g_prst_sub
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_prst_sub (.I0(p_rst_n), .O(p_rst_n_sub[gi_prst]));
		end
	endgenerate
`else
	assign p_rst_n_sub = {6{p_rst_n}};
`endif

	/* The current line, approximate (status only). */
	wire [11:0] g_line;
	am_sync #(.W(12)) sync_line (.clk(clk_g), .rst_n(1'b1), .d(p_line), .q(g_line));

	/* Register read data (Rule 3 feedthrough elimination under synthesis) */
	reg [31:0] d_rdata_q;
	always @(posedge clk_g)
		d_rdata_q <= regs_rdata | mode_rdata;
	assign d_rdata = REG_RDATA ? d_rdata_q : (regs_rdata | mode_rdata);
	wire cur_idle, cur_err;
	wire [31:0] dma_px_data;
	wire dma_px_valid, dma_px_ready;
	/* The DMA's AMB port (requester 0 of the DC's mux with the cursor). */
	wire m_req_valid, m_req_ready, m_req_write, m_rsp_valid;
	wire [ADDR_W-LINE_SHIFT-1:0] m_req_line;
	wire [LINE_BYTES-1:0] m_req_be;
	wire [LINE_BYTES*8-1:0] m_req_wdata;
	wire [7:0] m_req_tag;

	atg_dc_regs #(.HAS_I2C(HAS_I2C), .HAS_CURSOR(HAS_CURSOR), .MODES(TEST_MODE != 0 ? 1 : 2)) regs (
		.clk(clk_g), .rst_n(rst_n_net),
		.d_we(d_we_b0), .d_idx(d_idx_b0), .d_wdata(d_wdata_b0), .d_wmask(d_wmask_b0), .d_ridx(d_ridx_b0),
		.d_rdata(regs_rdata),
		.enable(enable), .test_pattern(test_pattern), .blank(blank), .format(format), .fb_base(fb_base),
		.fb_base_hi(fb_base_hi), .cursor_base_hi(cursor_base_hi), .cur_imm(cur_imm),
		.fb_stride(fb_stride), .fb_size(fb_size), .timing(timing), .pclk_sel(pclk_sel),
		.dc_reset(dc_reset), .dc_reset_dma(dc_reset_dma),
`ifdef SYNTH_ASIC
		.enable_cur(enable_cur), .enable_dma(enable_dma), .dc_reset_cur(dc_reset_cur), .dc_reset_mode(dc_reset_mode),
`endif
		.flip_valid(flip_valid_b0 && !flip_plane_b0), .flip_base(flip_base),
		.taken(taken[0]), .taken_cancel(taken_cancel[0]), .pending(pending[0]),
		.ev_vsync(g_ev_regs[1]), .ev_underflow(g_ev_regs[2]), .idle_in(idle), .line(g_line),
		.scan_sum(scan_sum), .scan_words(scan_words), .rd_err(dma_err || cur_err),
		.dc_err(dc_err),
		.connected(connected_regs), .pending1(pending[1]),
		.ev_vblank(ev_vblank), .ev_error(ev_error), .frame_count(frame_count),
		.irq_display(irq_display),
		.i2c_we(i2c_we), .i2c_idx(i2c_idx), .i2c_ridx(i2c_ridx), .i2c_wdata(i2c_wdata), .i2c_rdata(i2c_rdata),
		.hdr_en(hdr_en), .vrr_en(vrr_en), .vrr_vmax(vrr_vmax), .flip_ready(flip_ready),
		.plane2_en(plane2_en), .plane2_pos_x(plane2_pos_x), .plane2_pos_y(plane2_pos_y),
		.plane2_width(plane2_width), .plane2_height(plane2_height),
		.plane2_alpha(plane2_alpha), .plane2_colorkey_en(plane2_colorkey_en),
		.plane2_colorkey(plane2_colorkey), .plane2_yuv_mode(plane2_yuv_mode)
	);

	atg_dc_mode #(.TEST_MODE(TEST_MODE)) mode (
`ifdef SYNTH_ASIC
		.clk(clk_g), .rst_n(rst_n_net), .dc_reset(dc_reset_mode),
`else
		.clk(clk_g), .rst_n(rst_n_net), .dc_reset(dc_reset),
`endif
		.d_we(d_we_b1), .d_idx(d_idx_b1), .d_wdata(d_wdata_b1), .d_wmask(d_wmask_b1), .d_ridx(d_ridx_b1),
		.d_rdata(mode_rdata), .connected(connected), .ev_hotplug(ev_hotplug),
		.cur_pos(cur_pos), .cur_show(cur_show), .cursor_base(cursor_base)
	);

`ifdef SYNTH_ASIC
	wire m_req_v_l0, m_req_v_l1, m_req_v_l2, m_req_v_l3, m_req_v_tag, m_req_v_ctl;
`endif
	atg_dc_dma #(.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT)) dma (
		.clk(clk_g), .rst_n(rst_n_net), .clear(dc_reset_dma),
`ifdef SYNTH_ASIC
		.enable(enable_dma), .frame_start(g_ev_dma[0]), .fb_base(fb_base), .fb_base_hi(fb_base_hi), .fb_stride(fb_stride),
`else
		.enable(enable_b), .frame_start(g_ev_dma[0]), .fb_base(fb_base), .fb_base_hi(fb_base_hi), .fb_stride(fb_stride),
`endif
		.fb_size(fb_size), .format(format_dma),
		.px_valid(dma_px_valid), .px_ready(dma_px_ready), .px_data(dma_px_data),
		.idle(dma_idle), .done(dma_done), .err(dma_err),
		.scan_sum(scan_sum), .scan_words(scan_words),
		.req_valid(m_req_valid), .req_ready(m_req_ready), .req_write(m_req_write),
`ifdef SYNTH_ASIC
		.req_valid_ctl(m_req_v_ctl), .req_valid_tag(m_req_v_tag),
		.req_valid_l0(m_req_v_l0), .req_valid_l1(m_req_v_l1), .req_valid_l2(m_req_v_l2), .req_valid_l3(m_req_v_l3),
`endif
		.req_line(m_req_line), .req_be(m_req_be), .req_wdata(m_req_wdata), .req_tag(m_req_tag),
		.rsp_valid(m_rsp_valid), .rsp_write(rsp_write), .rsp_tag(rsp_tag),
		.rsp_rdata(rsp_rdata), .rsp_error(rsp_error_b0)
	);

	/* The cursor between the DMA and the pixel FIFO, its reads behind the DMA's. */
	generate
	if (HAS_CURSOR != 0) begin : g_cursor
		wire c_req_valid, c_req_ready, c_req_write, c_rsp_valid;
		wire [ADDR_W-LINE_SHIFT-1:0] c_req_line;
		wire [LINE_BYTES-1:0] c_req_be;
		wire [LINE_BYTES*8-1:0] c_req_wdata;
		wire [7:0] c_req_tag, mux_rsp_tag;
		wire mux_rsp_write, mux_rsp_error;
		wire [LINE_BYTES*8-1:0] mux_rsp_rdata;

		atg_dc_cursor #(.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT)) cursor (
`ifdef SYNTH_ASIC
			.clk(clk_g), .rst_n(rst_n_net), .dc_reset(dc_reset_cur), .enable(enable_cur), .format(format_cursor),
`else
			.clk(clk_g), .rst_n(rst_n_net), .dc_reset(dc_reset), .enable(enable_b), .format(format_cursor),
`endif
			.frame_start(g_ev_cursor[0]), .dma_done(dma_done), .fb_width(fb_size_cur_w),
			.i_valid(dma_px_valid), .i_ready(dma_px_ready), .i_data(dma_px_data),
			.o_valid(px_w_valid), .o_ready(px_w_ready), .o_data(px_w_data),
			.pos(cur_pos), .show(cur_show),
			.flip_valid(flip_valid_b1 && flip_plane_b1), .flip_base(flip_base),
			.flip_base_hi(cursor_base_hi), .flip_imm(cur_imm),
			.taken(taken[1]), .taken_cancel(taken_cancel[1]), .pending(pending[1]),
			.cursor_base(cursor_base), .idle(cur_idle), .err(cur_err),
			.req_valid(c_req_valid), .req_ready(c_req_ready), .req_write(c_req_write),
			.req_line(c_req_line), .req_be(c_req_be), .req_wdata(c_req_wdata),
			.req_tag(c_req_tag),
			.rsp_valid(c_rsp_valid), .rsp_write(mux_rsp_write), .rsp_tag(mux_rsp_tag),
			.rsp_rdata(mux_rsp_rdata), .rsp_error(mux_rsp_error)
		);

		/* Registered AMB arbiter output slice between DMA (0) and Cursor (1).
		 * Isolates c_req_valid -> dma and external req_ready -> dma/cursor. */
		localparam integer DC_AW = ADDR_W - LINE_SHIFT;
`ifdef SYNTH_KINTEX7
		wire m_req_v_l0, m_req_v_l1, m_req_v_l2, m_req_v_tag, m_req_v_ctl;
		(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_mrv_l0  (.I0(m_req_valid), .O(m_req_v_l0));
		(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_mrv_l1  (.I0(m_req_valid), .O(m_req_v_l1));
		(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_mrv_l2  (.I0(m_req_valid), .O(m_req_v_l2));
		(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_mrv_tag (.I0(m_req_valid), .O(m_req_v_tag));
		(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_mrv_ctl (.I0(m_req_valid), .O(m_req_v_ctl));
`elsif SYNTH_KINTEX_ULTRASCALE
		wire m_req_v_l0, m_req_v_l1, m_req_v_l2, m_req_v_tag, m_req_v_ctl;
		assign m_req_v_l0 = m_req_valid;
		assign m_req_v_l1 = m_req_valid;
		assign m_req_v_l2 = m_req_valid;
		assign m_req_v_tag = m_req_valid;
		assign m_req_v_ctl = m_req_valid;
`elsif SYNTH_ASIC
`else
		wire m_req_v_l0 = m_req_valid, m_req_v_l1 = m_req_valid, m_req_v_l2 = m_req_valid;
		wire m_req_v_tag = m_req_valid, m_req_v_ctl = m_req_valid;
`endif
`ifdef SYNTH_ASIC
		wire arb_in_valid = m_req_v_ctl || c_req_valid;
		wire [DC_AW-1:0] arb_in_line = {
			m_req_v_l3 ? m_req_line[DC_AW-1:21] : c_req_line[DC_AW-1:21],
			m_req_v_l2 ? m_req_line[20:14]      : c_req_line[20:14],
			m_req_v_l1 ? m_req_line[13:7]       : c_req_line[13:7],
			m_req_v_l0 ? m_req_line[6:0]        : c_req_line[6:0]
		};
`else
		wire arb_in_valid = m_req_v_ctl || c_req_valid;
		wire [DC_AW-1:0] arb_in_line = {
			m_req_v_l2 ? m_req_line[DC_AW-1:18] : c_req_line[DC_AW-1:18],
			m_req_v_l1 ? m_req_line[17:9]       : c_req_line[17:9],
			m_req_v_l0 ? m_req_line[8:0]        : c_req_line[8:0]
		};
`endif
		wire [7:0] arb_in_tag = m_req_v_tag ? {1'b0, m_req_tag[6:0]} : {1'b1, c_req_tag[6:0]};
		wire arb_in_ready;
		wire [DC_AW+8-1:0] arb_out_data;
		wire [DC_AW+8-1:0] arb_in_data = {arb_in_tag, arb_in_line};
		localparam integer ASK_W = DC_AW + 8;
		localparam integer ASK_Q = (ASK_W + 3) / 4;
		wire unused_ask_v1, unused_ask_v2, unused_ask_v3;
		wire unused_ask_r1, unused_ask_r2, unused_ask_r3;
		wire [3:0] arb_iv_b, req_rdy_b, ask_rst_n;
`ifdef SYNTH_KINTEX7
		genvar gi_ask;
		for (gi_ask = 0; gi_ask < 4; gi_ask = gi_ask + 1) begin : g_ask_buf
			(* DONT_TOUCH = "TRUE" *) LUT2 #(.INIT(4'hE)) u_aiv (.I0(m_req_v_ctl), .I1(c_req_valid), .O(arb_iv_b[gi_ask]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_rrdy (.I0(req_ready), .O(req_rdy_b[gi_ask]));
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_arst (.I0(rst_n_net), .O(ask_rst_n[gi_ask]));
		end
`else
		assign arb_iv_b = {4{arb_in_valid}};
		assign req_rdy_b = {4{req_ready}};
		assign ask_rst_n = {4{rst_n_net}};
`endif
		am_skid #(.WIDTH(ASK_Q), .RST_DATA(1)) u_req_skid_0 (
			.clk(clk_g), .rst_n(ask_rst_n[0]),
			.in_valid(arb_iv_b[0]), .in_ready(arb_in_ready),
			.in_data(arb_in_data[0 +: ASK_Q]),
			.out_valid(req_valid), .out_ready(req_rdy_b[0]),
			.out_data(arb_out_data[0 +: ASK_Q])
		);
		am_skid #(.WIDTH(ASK_Q), .RST_DATA(1)) u_req_skid_1 (
			.clk(clk_g), .rst_n(ask_rst_n[1]),
			.in_valid(arb_iv_b[1]), .in_ready(unused_ask_r1),
			.in_data(arb_in_data[ASK_Q +: ASK_Q]),
			.out_valid(unused_ask_v1), .out_ready(req_rdy_b[1]),
			.out_data(arb_out_data[ASK_Q +: ASK_Q])
		);
		am_skid #(.WIDTH(ASK_Q), .RST_DATA(1)) u_req_skid_2 (
			.clk(clk_g), .rst_n(ask_rst_n[2]),
			.in_valid(arb_iv_b[2]), .in_ready(unused_ask_r2),
			.in_data(arb_in_data[2*ASK_Q +: ASK_Q]),
			.out_valid(unused_ask_v2), .out_ready(req_rdy_b[2]),
			.out_data(arb_out_data[2*ASK_Q +: ASK_Q])
		);
		am_skid #(.WIDTH(ASK_W - 3*ASK_Q), .RST_DATA(1)) u_req_skid_3 (
			.clk(clk_g), .rst_n(ask_rst_n[3]),
			.in_valid(arb_iv_b[3]), .in_ready(unused_ask_r3),
			.in_data(arb_in_data[ASK_W-1 : 3*ASK_Q]),
			.out_valid(unused_ask_v3), .out_ready(req_rdy_b[3]),
			.out_data(arb_out_data[ASK_W-1 : 3*ASK_Q])
		);
		assign req_write = 1'b0;
		assign req_line = arb_out_data[DC_AW-1:0];
		assign req_be = {LINE_BYTES{1'b0}};
		assign req_wdata = {(LINE_BYTES*8){1'b0}};
		assign req_tag = arb_out_data[DC_AW +: 8];

		assign m_req_ready = arb_in_ready;
		assign c_req_ready = arb_in_ready && !m_req_v_ctl;

		assign m_rsp_valid = rsp_valid && (rsp_tag[7] == 1'b0);
		assign c_rsp_valid = rsp_valid && (rsp_tag[7] == 1'b1);
		assign mux_rsp_write = rsp_write;
		assign mux_rsp_tag = {1'b0, rsp_tag[6:0]};
		assign mux_rsp_rdata = rsp_rdata;
		assign mux_rsp_error = rsp_error_b1;
		assign idle = dma_idle && cur_idle;
		wire unused_arb_bits = &{1'b0, m_req_write, m_req_be, m_req_wdata, m_req_tag[7],
			c_req_write, c_req_be, c_req_wdata, c_req_tag[7]};
	end else begin : g_no_cursor
		/* Register slice with sync flush on frame abort/disable isolates DMA from pixel FIFO (Rule 3/4). */
		wire px_skid_clr = g_ev_dma[0] || !enable_b;
		reg px_skid_in_rdy, px_skid_out_val, px_skid_buf_val;
		reg [31:0] px_skid_out_dat, px_skid_buf_dat;
		wire px_skid_load_out = px_skid_buf_val ? px_w_ready : (dma_px_valid && (px_w_ready || !px_skid_out_val));
		wire [31:0] px_skid_next_out = px_skid_buf_val ? px_skid_buf_dat : dma_px_data;

		always @(posedge clk_g or negedge g_rst_n) begin
			if (!g_rst_n) begin
				px_skid_in_rdy  <= 1'b1;
				px_skid_out_val <= 1'b0;
				px_skid_out_dat <= 32'd0;
				px_skid_buf_val <= 1'b0;
				px_skid_buf_dat <= 32'd0;
			end else if (px_skid_clr) begin
				px_skid_in_rdy  <= 1'b1;
				px_skid_out_val <= 1'b0;
				px_skid_buf_val <= 1'b0;
			end else begin
				if (px_skid_buf_val) begin
					if (px_w_ready) begin
						px_skid_out_val <= 1'b1;
						px_skid_buf_val <= 1'b0;
						px_skid_in_rdy  <= 1'b1;
					end
				end else begin
					if (px_w_ready || !px_skid_out_val) begin
						px_skid_out_val <= dma_px_valid;
					end else if (dma_px_valid && px_skid_in_rdy) begin
						px_skid_buf_val <= 1'b1;
						px_skid_in_rdy  <= 1'b0;
					end
				end
				if (px_skid_load_out)
					px_skid_out_dat <= px_skid_next_out;
				if (dma_px_valid && px_skid_in_rdy)
					px_skid_buf_dat <= dma_px_data;
			end
		end
		assign dma_px_ready = px_skid_in_rdy;
		assign px_w_valid   = px_skid_out_val;
		assign px_w_data    = px_skid_out_dat;
		assign req_valid = m_req_valid;
		assign m_req_ready = req_ready;
		assign req_write = m_req_write;
		assign req_line = m_req_line;
		assign req_be = m_req_be;
		assign req_wdata = m_req_wdata;
		assign req_tag = m_req_tag;
		assign m_rsp_valid = rsp_valid;
		assign taken[1] = 1'b0;
		assign taken_cancel[1] = 1'b0;
		assign pending[1] = 1'b0;
		assign cursor_base = 32'd0;
		assign cur_idle = 1'b1;
		assign cur_err = 1'b0;
		assign idle = dma_idle;
		wire unused_cur = &{1'b0, cur_pos, cur_show, dma_done};
	end
	endgenerate

	wire [FIFO_LOG2:0] px_fifo_count;
`ifdef SYNTH_ASIC
	wire [6:0] px_r_valid_vec;
`endif
	atg_dc_fifo #(.W(32), .DEPTH_LOG2(FIFO_LOG2)) pixels (
		.w_clk(clk_g), .w_rst_n(g_rst_n), .w_valid(px_w_valid), .w_ready(px_w_ready),
		.w_data(px_w_data),
		.r_clk(p_clk), .r_rst_n(p_rst_n_sub[0]), .r_valid(px_r_valid),
`ifdef SYNTH_ASIC
		.r_valid_vec(px_r_valid_vec),
`endif
		.r_ready(px_r_ready),
		.r_data(px_r_data),
		.r_count(px_fifo_count)
	);

	/* Watermark detection in pclk domain, synchronized to clk */
	localparam [FIFO_LOG2:0] WM_URGENT = (40 * (1 << FIFO_LOG2)) / 100;
	localparam [FIFO_LOG2:0] WM_PANIC  = (20 * (1 << FIFO_LOG2)) / 100;

	reg p_urgent, p_panic;
	always @(posedge p_clk) begin
		if (prst_high) begin
			p_urgent <= 1'b0;
			p_panic  <= 1'b0;
		end else begin
			p_urgent <= p_enable && (px_fifo_count < WM_URGENT);
			p_panic  <= p_enable && (px_fifo_count < WM_PANIC);
		end
	end

	am_sync sync_urgent (
		.clk(clk_g), .rst_n(1'b1), .d(p_urgent), .q(dc_urgent)
	);
	am_sync sync_panic (
		.clk(clk_g), .rst_n(1'b1), .d(p_panic), .q(dc_panic)
	);

	wire [11:0] p_col;
	wire [23:0] tgen_rgb, p2_rgb, final_rgb;
	wire [29:0] tgen_rgb10;
	/* verilator lint_off UNUSEDSIGNAL */
	wire p2_de;
	/* verilator lint_on UNUSEDSIGNAL */
	wire [9:0] hdr_in_r, hdr_in_g, hdr_in_b;
	/* verilator lint_off UNUSEDSIGNAL */
	wire [9:0] hdr_out_r, hdr_out_g, hdr_out_b;
	/* verilator lint_on UNUSEDSIGNAL */

`ifdef SYNTH_ASIC
	wire [11:0] p_line_p2;
`else
	wire [11:0] p_line_p2 = p_line;
`endif
	atg_dc_tgen tgen (
		.clk(p_clk), .rst_n(p_rst_n_sub[1]), .enable(p_enable_q_tgen), .test_pattern(test_pattern || blank),
		.format(format_tgen), .timing(timing),
		.px_valid(px_r_valid),
`ifdef SYNTH_ASIC
		.px_valid_vec(px_r_valid_vec),
		.line_p2(p_line_p2),
`endif
		.px_ready(px_r_ready), .px_data(px_r_data),
		.rgb(tgen_rgb), .de(de), .hs(hs), .vs(vs),
		.frame_toggle(frame_toggle), .vsync_toggle(vsync_toggle),
		.underflow_toggle(underflow_toggle), .line(p_line),
		.vrr_en(p_vrr_en), .flip_ready(p_flip_ready), .vrr_vmax(vrr_vmax),
		.col(p_col), .rgb10(tgen_rgb10)
	);

	/* verilator lint_off PINCONNECTEMPTY */
	atg_dc_plane2 #(
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT)
	) u_plane2 (
		.clk(p_clk), .rst_n(p_rst_n_sub[2]), .enable(p_enable_q_p2),
		.plane_en(p_plane2_en),
		.pos_x(plane2_pos_x), .pos_y(plane2_pos_y),
		.width(plane2_width), .height(plane2_height),
		.alpha(plane2_alpha), .colorkey_en(plane2_colorkey_en),
		.colorkey(plane2_colorkey), .yuv_mode(plane2_yuv_mode),
		.cur_x(p_col), .cur_y(p_line_p2),
		.prim_rgb(tgen_rgb), .prim_valid(de),
		.out_rgb(p2_rgb), .out_valid(p2_de),
		.ov_valid(1'b0), .ov_ready(), .ov_y(8'd0), .ov_u(8'd0), .ov_v(8'd0), .ov_rgb(24'd0),
		.req_valid(), .req_ready(1'b0), .req_write(), .req_line(), .req_be(), .req_wdata(), .req_tag(),
		.rsp_valid(1'b0), .rsp_write(1'b0), .rsp_tag(8'd0), .rsp_rdata({(LINE_BYTES*8){1'b0}}), .rsp_error(1'b0)
	);
	/* verilator lint_on PINCONNECTEMPTY */

	assign hdr_in_r = {
		p_plane2_en_hr1 ? p2_rgb[23:19] : tgen_rgb10[29:25],
		p_plane2_en_hr0 ? {p2_rgb[18:16], p2_rgb[23:22]} : tgen_rgb10[24:20]
	};
	assign hdr_in_g = {
		p_plane2_en_hg1 ? p2_rgb[15:11] : tgen_rgb10[19:15],
		p_plane2_en_hg0 ? {p2_rgb[10:8],  p2_rgb[15:14]} : tgen_rgb10[14:10]
	};
	assign hdr_in_b = {
		p_plane2_en_hb1 ? p2_rgb[7:3]   : tgen_rgb10[9:5],
		p_plane2_en_hb0 ? {p2_rgb[2:0],   p2_rgb[7:6]}   : tgen_rgb10[4:0]
	};

	atg_dc_hdr #(
		.CSC_ENABLE(1)
	) u_hdr (
		.pclk(p_clk), .prst_n(p_rst_n_sub[3]),
		.hdr_en(p_hdr_en),
		.in_r(hdr_in_r), .in_g(hdr_in_g), .in_b(hdr_in_b),
		.out_r(hdr_out_r), .out_g(hdr_out_g), .out_b(hdr_out_b)
	);

	(* keep = "true", equivalent_register_removal = "no" *) reg p_plane2_en_r, p_plane2_en_g, p_plane2_en_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg p_hdr_en_r, p_hdr_en_g, p_hdr_en_b;
	always @(posedge p_clk) begin
		p_plane2_en_r <= p_plane2_en;
		p_plane2_en_g <= p_plane2_en;
		p_plane2_en_b <= p_plane2_en;
		p_hdr_en_r    <= p_hdr_en;
		p_hdr_en_g    <= p_hdr_en;
		p_hdr_en_b    <= p_hdr_en;
	end

	assign final_rgb[23:16] = blank ? 8'd0 : (p_hdr_en_r ? hdr_out_r[9:2] : (p_plane2_en_r ? p2_rgb[23:16] : tgen_rgb[23:16]));
	assign final_rgb[15:8]  = blank ? 8'd0 : (p_hdr_en_g ? hdr_out_g[9:2] : (p_plane2_en_g ? p2_rgb[15:8]  : tgen_rgb[15:8]));
	assign final_rgb[7:0]   = blank ? 8'd0 : (p_hdr_en_b ? hdr_out_b[9:2] : (p_plane2_en_b ? p2_rgb[7:0]   : tgen_rgb[7:0]));

	(* equivalent_register_removal = "no" *) reg [23:0] final_rgb_tmds_r, final_rgb_px_r;
	(* equivalent_register_removal = "no" *) reg de_tmds_r, hs_tmds_r, vs_tmds_r;
	(* equivalent_register_removal = "no" *) reg de_px_r, hs_px_r, vs_px_r;
	always @(posedge p_clk or negedge prst_n) begin
		if (!prst_n) begin
			final_rgb_tmds_r <= 24'd0;
			final_rgb_px_r   <= 24'd0;
			de_tmds_r        <= 1'b0;
			hs_tmds_r        <= 1'b0;
			vs_tmds_r        <= 1'b0;
			de_px_r          <= 1'b0;
			hs_px_r          <= 1'b0;
			vs_px_r          <= 1'b0;
		end else if (p_dc_reset) begin
			final_rgb_tmds_r <= 24'd0;
			final_rgb_px_r   <= 24'd0;
			de_tmds_r        <= 1'b0;
			hs_tmds_r        <= 1'b0;
			vs_tmds_r        <= 1'b0;
			de_px_r          <= 1'b0;
			hs_px_r          <= 1'b0;
			vs_px_r          <= 1'b0;
		end else begin
			final_rgb_tmds_r <= final_rgb;
			final_rgb_px_r   <= final_rgb;
			de_tmds_r        <= de;
			hs_tmds_r        <= hs;
			vs_tmds_r        <= vs;
			de_px_r          <= de;
			hs_px_r          <= hs;
			vs_px_r          <= vs;
		end
	end

	atg_dc_tmds tmds_enc (
		.clk(p_clk), .rst_n(p_rst_n_sub[4]), .rgb(final_rgb_tmds_r), .de(de_tmds_r), .hs(hs_tmds_r), .vs(vs_tmds_r), .tmds(tmds)
	);

	/* The parallel output (KC705 ADV7511). */
	generate
	if (PX_FMT == 1) begin : g_ycc
		wire [15:0] ycc;

		atg_dc_ycc ycc_enc (
			.clk(p_clk), .rst_n(p_rst_n_sub[5]), .rgb(final_rgb_px_r), .de(de_px_r), .hs(hs_px_r), .vs(vs_px_r),
			.ycc(ycc), .ycc_de(px_de), .ycc_hs(px_hs), .ycc_vs(px_vs)
		);
		assign px_rgb = {8'd0, ycc};
	end else begin : g_rgb
		assign px_rgb = final_rgb_px_r;
		assign px_de = de_px_r;
		assign px_hs = hs_px_r;
		assign px_vs = vs_px_r;
	end
	endgenerate

	generate
	if (HAS_I2C != 0) begin : g_i2c
		atg_dc_i2c #(.CLK_DIV(I2C_CLK_DIV), .SCL_TIMEOUT_CYCLES(SCL_TIMEOUT_CYCLES)) i2c (
			.clk(clk_g), .rst_n(g_rst_n), .i_we(i2c_we), .i_idx(i2c_idx), .i_ridx(i2c_ridx), .i_wdata(i2c_wdata),
			.i_rdata(i2c_rdata), .scl_t(scl_t), .scl_i(scl_i), .sda_t(sda_t), .sda_i(sda_i)
		);
	end else begin : g_no_i2c
		assign i2c_rdata = 32'd0;
		assign scl_t = 1'b1;
		assign sda_t = 1'b1;
		wire unused_i2c = &{1'b0, i2c_we, i2c_idx, i2c_ridx, i2c_wdata, scl_i, sda_i};
	end
	endgenerate

	wire unused_ok = &{1'b0, cur_idle};
endmodule

`default_nettype wire
