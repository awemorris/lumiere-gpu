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
	parameter REG_RDATA = 0,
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
	parameter FIXED_VGA = 0,	/* 1: only 640x480@60, 32 bpp: no mode table, HDR, plane 2, VRR, RGB565 (DVI board) */
	parameter ARBITRARY_PCLK = 0,	/* 1: arbitrary HDMI pixel clock */
	parameter TMDS_SCRAMBLE = 0,	/* 1: HDMI 2.0 TMDS scrambling (>340 MHz) */
	parameter HAS_SENSE = 0,	/* 1: external HPD sink sense */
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
	output wire [31:0] pclk_khz,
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
	/* I2C (gclk; open drain through the board's IOBUF) & HPD sense */
	output wire scl_t,
	input wire scl_i,
	output wire sda_t,
	input wire sda_i,
	input wire hpd_i
);
	wire enable, test_pattern, blank, dc_reset, dma_idle, dma_done, dma_err;
	wire scramble_en_g, p_scramble_en;
	wire [1:0] format;
	wire [31:0] fb_stride, fb_size, fb_base, fb_base_hi, cursor_base_hi, scan_sum, scan_words;
	wire cur_imm;
	wire [287:0] timing;
	wire i2c_we;
	wire [1:0] i2c_idx, i2c_ridx;
	wire [31:0] i2c_wdata, i2c_rdata;
	wire px_w_valid, px_w_ready, px_r_valid, px_r_ready;
	wire [31:0] px_w_data, px_r_data;

	wire [31:0] d_wdata_b0 = d_wdata, d_wdata_b1 = d_wdata;
	wire [31:0] d_wmask_b0 = d_wmask, d_wmask_b1 = d_wmask;
	wire flip_valid_b0 = flip_valid, flip_valid_b1 = flip_valid;
	wire flip_plane_b0 = flip_plane, flip_plane_b1 = flip_plane;
	wire rsp_error_b0 = rsp_error, rsp_error_b1 = rsp_error;
	wire d_we_b0 = d_we, d_we_b1 = d_we;
	wire [5:0] d_idx_b0 = d_idx, d_idx_b1 = d_idx;
	wire [5:0] d_ridx_b0 = d_ridx, d_ridx_b1 = d_ridx;

	wire de, hs, vs;
	wire frame_toggle, vsync_toggle, underflow_toggle;
	wire [11:0] p_line;
	wire [2:0] g_toggles;
	reg [2:0] g_toggles_q;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] rst_s0_q;
	wire [31:0] rst_s1_q;
	always @(posedge clk_g or negedge rst_n) begin
		if (!rst_n)
			rst_s0_q <= 8'd0;
		else
			rst_s0_q <= 8'hFF;
	end
	genvar gr_dc;
	generate
		for (gr_dc = 0; gr_dc < 32; gr_dc = gr_dc + 1) begin : g_dc_rst_s1
			wire rst_s0_w = rst_s0_q[gr_dc / 4];
			(* keep = "true", equivalent_register_removal = "no" *) reg rst_s1_bit;
			always @(posedge clk_g or negedge rst_s0_w) begin
				if (!rst_s0_w)
					rst_s1_bit <= 1'b0;
				else
					rst_s1_bit <= 1'b1;
			end
			assign rst_s1_q[gr_dc] = rst_s1_bit;
		end
	endgenerate

	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] prst_s0_q;
	wire [31:0] prst_s1_q;
	always @(posedge p_clk or negedge prst_n) begin
		if (!prst_n)
			prst_s0_q <= 8'd0;
		else
			prst_s0_q <= 8'hFF;
	end
	generate
		for (gr_dc = 0; gr_dc < 32; gr_dc = gr_dc + 1) begin : g_dc_prst_s1
			wire prst_s0_w = prst_s0_q[gr_dc / 4];
			(* keep = "true", equivalent_register_removal = "no" *) reg prst_s1_bit;
			always @(posedge p_clk or negedge prst_s0_w) begin
				if (!prst_s0_w)
					prst_s1_bit <= 1'b0;
				else
					prst_s1_bit <= 1'b1;
			end
			assign prst_s1_q[gr_dc] = prst_s1_bit;
		end
	endgenerate

	(* keep = "true" *) wire rst_high = !rst_s1_q[10];
	wire enable_cur, enable_dma, dc_reset_cur, dc_reset_mode;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] g_rst_s0_q;
	wire [15:0] g_rst_s1_q;
	always @(posedge clk_g or negedge rst_s0_q[7]) begin
		if (!rst_s0_q[7])
			g_rst_s0_q <= 4'd0;
		else if (dc_reset_mode)
			g_rst_s0_q <= 4'd0;
		else
			g_rst_s0_q <= 4'hF;
	end
	generate
		for (gr_dc = 0; gr_dc < 16; gr_dc = gr_dc + 1) begin : g_dc_grst_s1
			wire grst_s0_w = g_rst_s0_q[gr_dc / 4];
			(* keep = "true", equivalent_register_removal = "no" *) reg grst_s1_bit;
			always @(posedge clk_g or negedge grst_s0_w) begin
				if (!grst_s0_w)
					grst_s1_bit <= 1'b0;
				else
					grst_s1_bit <= 1'b1;
			end
			assign g_rst_s1_q[gr_dc] = grst_s1_bit;
		end
	endgenerate
	wire g_rst_n = g_rst_s1_q[0];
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

	wire [1:0] format_dma = format, format_cursor = format, format_tgen = format;
	wire connected_regs = connected;
	wire [15:0] fb_size_cur_w = fb_size[15:0];

	(* max_fanout = 16 *) wire p_hdr_en, p_vrr_en, p_flip_ready, p_plane2_en;
	generate
	if (FIXED_VGA == 0) begin : g_wsi_sync
		am_sync sync_hdr (.clk(p_clk), .rst_n(prst_s1_q[0]), .d(hdr_en), .q(p_hdr_en));
		am_sync sync_vrr (.clk(p_clk), .rst_n(prst_s1_q[1]), .d(vrr_en), .q(p_vrr_en));
		am_sync sync_fr  (.clk(p_clk), .rst_n(prst_s1_q[2]), .d(flip_ready), .q(p_flip_ready));
		am_sync sync_p2  (.clk(p_clk), .rst_n(prst_s1_q[3]), .d(plane2_en), .q(p_plane2_en));
	end else begin : g_wsi_fixed
		/* FIXED_VGA: no HDR, VRR or plane 2 (atg_dc_regs holds them 0). */
		assign p_hdr_en = 1'b0;
		assign p_vrr_en = 1'b0;
		assign p_flip_ready = 1'b0;
		assign p_plane2_en = 1'b0;
		wire unused_wsi = &{1'b0, hdr_en, vrr_en, flip_ready, plane2_en};
	end
	endgenerate
	wire p_plane2_en_hr0, p_plane2_en_hr1, p_plane2_en_hg0, p_plane2_en_hg1, p_plane2_en_hb0, p_plane2_en_hb1;
	am_sync sync_p2_hr0 (.clk(p_clk), .rst_n(prst_s1_q[4]), .d(plane2_en), .q(p_plane2_en_hr0));
	am_sync sync_p2_hr1 (.clk(p_clk), .rst_n(prst_s1_q[5]), .d(plane2_en), .q(p_plane2_en_hr1));
	am_sync sync_p2_hg0 (.clk(p_clk), .rst_n(prst_s1_q[6]), .d(plane2_en), .q(p_plane2_en_hg0));
	am_sync sync_p2_hg1 (.clk(p_clk), .rst_n(prst_s1_q[7]), .d(plane2_en), .q(p_plane2_en_hg1));
	am_sync sync_p2_hb0 (.clk(p_clk), .rst_n(prst_s1_q[8]), .d(plane2_en), .q(p_plane2_en_hb0));
	am_sync sync_p2_hb1 (.clk(p_clk), .rst_n(prst_s1_q[9]), .d(plane2_en), .q(p_plane2_en_hb1));

	/* pclk → gclk events as toggles (am_sync), edges here. */
	am_sync #(.W(3)) sync_ev (
		.clk(clk_g), .rst_n(1'b1), .d({underflow_toggle, vsync_toggle, frame_toggle}),
		.q(g_toggles)
	);
	always @(posedge clk_g or posedge rst_high) begin
		if (rst_high)
			g_toggles_q <= 3'd0;
		else
			g_toggles_q <= g_toggles;
	end
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] g_ev;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:1] g_ev_regs;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] g_ev_dma;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] g_ev_cursor;
	always @(posedge clk_g or negedge g_rst_s1_q[7]) begin
		if (!g_rst_s1_q[7]) begin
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
	am_sync sync_en (.clk(p_clk), .rst_n(prst_s1_q[10]), .d(enable_b), .q(p_enable));
	am_sync sync_rst (.clk(p_clk), .rst_n(prst_s1_q[11]), .d(dc_reset), .q(p_dc_reset));
	(* max_fanout = 16 *) reg p_enable_q;
	always @(posedge p_clk)
		p_enable_q <= p_enable;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] p_rst_s0_q;
	wire [15:0] p_rst_s1_q;
	always @(posedge p_clk or negedge prst_s0_q[7]) begin
		if (!prst_s0_q[7])
			p_rst_s0_q <= 4'd0;
		else if (p_dc_reset)
			p_rst_s0_q <= 4'd0;
		else
			p_rst_s0_q <= 4'hF;
	end
	generate
		for (gr_dc = 0; gr_dc < 16; gr_dc = gr_dc + 1) begin : g_dc_prst_dc_s1
			wire prst_dc_s0_w = p_rst_s0_q[gr_dc / 4];
			(* keep = "true", equivalent_register_removal = "no" *) reg prst_dc_s1_bit;
			always @(posedge p_clk or negedge prst_dc_s0_w) begin
				if (!prst_dc_s0_w)
					prst_dc_s1_bit <= 1'b0;
				else
					prst_dc_s1_bit <= 1'b1;
			end
			assign p_rst_s1_q[gr_dc] = prst_dc_s1_bit;
		end
	endgenerate
	wire p_rst_n = p_rst_s1_q[0];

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

	atg_dc_regs #(.HAS_I2C(HAS_I2C), .HAS_CURSOR(HAS_CURSOR), .MODES((TEST_MODE != 0 || FIXED_VGA != 0) ? 1 : 2),
		.FIXED_VGA(FIXED_VGA), .ARBITRARY_PCLK(ARBITRARY_PCLK), .TMDS_SCRAMBLE(TMDS_SCRAMBLE),
		.HAS_SENSE(HAS_SENSE)) regs (
		.clk(clk_g), .rst_n(rst_n_net),
		.d_we(d_we_b0), .d_idx(d_idx_b0), .d_wdata(d_wdata_b0), .d_wmask(d_wmask_b0), .d_ridx(d_ridx_b0),
		.d_rdata(regs_rdata),
		.enable(enable), .test_pattern(test_pattern), .blank(blank), .format(format), .fb_base(fb_base),
		.fb_base_hi(fb_base_hi), .cursor_base_hi(cursor_base_hi), .cur_imm(cur_imm),
		.fb_stride(fb_stride), .fb_size(fb_size), .timing(timing), .pclk_sel(pclk_sel),
		.pclk_khz(pclk_khz), .scramble_en(scramble_en_g),
		.dc_reset(dc_reset),
		.enable_cur(enable_cur), .enable_dma(enable_dma), .dc_reset_cur(dc_reset_cur), .dc_reset_mode(dc_reset_mode),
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

	generate
	if (FIXED_VGA == 0) begin : g_mode
		atg_dc_mode #(.TEST_MODE(TEST_MODE), .HAS_SENSE(HAS_SENSE)) mode (
			.clk(clk_g), .rst_n(rst_n_net), .dc_reset(dc_reset_mode),
			.d_we(d_we_b1), .d_idx(d_idx_b1), .d_wdata(d_wdata_b1), .d_wmask(d_wmask_b1), .d_ridx(d_ridx_b1),
			.d_rdata(mode_rdata), .hpd_i(hpd_i), .connected(connected), .ev_hotplug(ev_hotplug),
			.cur_pos(cur_pos), .cur_show(cur_show), .cursor_base(cursor_base)
		);
	end else begin : g_mode_fixed
		/* FIXED_VGA: no mode table and no sense; the sink counts as
		 * connected (HAS_SENSE is 0), no cursor. */
		assign mode_rdata = 32'd0;
		assign connected = 1'b1;
		assign ev_hotplug = 1'b0;
		assign cur_pos = 32'd0;
		assign cur_show = 1'b0;	/* cursor_base: g_no_cursor (no cursor with FIXED_VGA) */
		wire unused_mode = &{1'b0, hpd_i, d_we_b1, d_idx_b1, d_wdata_b1, d_wmask_b1, d_ridx_b1};
	end
	endgenerate

	wire [1:0] dma_active_fmt;
	wire m_req_v_l0, m_req_v_l1, m_req_v_l2, m_req_v_l3, m_req_v_tag, m_req_v_ctl;
	atg_dc_dma #(.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT), .FIXED_VGA(FIXED_VGA)) dma (
		.clk(clk_g), .rst_n(rst_s1_q[2]), .clear(dc_reset),
		.enable(enable_dma), .frame_start(g_ev_dma[0]), .fb_base(fb_base), .fb_base_hi(fb_base_hi), .fb_stride(fb_stride),
		.fb_size(fb_size), .format(format_dma), .active_fmt(dma_active_fmt),
		.px_valid(dma_px_valid), .px_ready(dma_px_ready), .px_data(dma_px_data),
		.idle(dma_idle), .done(dma_done), .err(dma_err),
		.scan_sum(scan_sum), .scan_words(scan_words),
		.req_valid(m_req_valid), .req_ready(m_req_ready), .req_write(m_req_write),
		.req_valid_ctl(m_req_v_ctl), .req_valid_tag(m_req_v_tag),
		.req_valid_l0(m_req_v_l0), .req_valid_l1(m_req_v_l1), .req_valid_l2(m_req_v_l2), .req_valid_l3(m_req_v_l3),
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
			.clk(clk_g), .rst_n(rst_s1_q[3]), .dc_reset(dc_reset_cur), .enable(enable_cur), .format(format_cursor),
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
		wire arb_in_valid = m_req_v_ctl || c_req_valid;
		wire [DC_AW-1:0] arb_in_line = {
			m_req_v_l3 ? m_req_line[DC_AW-1:21] : c_req_line[DC_AW-1:21],
			m_req_v_l2 ? m_req_line[20:14]      : c_req_line[20:14],
			m_req_v_l1 ? m_req_line[13:7]       : c_req_line[13:7],
			m_req_v_l0 ? m_req_line[6:0]        : c_req_line[6:0]
		};
		wire [7:0] arb_in_tag = m_req_v_tag ? {1'b0, m_req_tag[6:0]} : {1'b1, c_req_tag[6:0]};
		wire arb_in_ready;
		wire [DC_AW+8-1:0] arb_out_data;
		am_skid #(.WIDTH(DC_AW + 8), .RST_DATA(1)) u_req_skid (
			.clk(clk_g), .rst_n(rst_s1_q[4]),
			.in_valid(arb_in_valid), .in_ready(arb_in_ready),
			.in_data({arb_in_tag, arb_in_line}),
			.out_valid(req_valid), .out_ready(req_ready),
			.out_data(arb_out_data)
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

		always @(posedge clk_g or negedge g_rst_s1_q[2]) begin
			if (!g_rst_s1_q[2]) begin
				px_skid_in_rdy  <= 1'b1;
				px_skid_out_val <= 1'b0;
				px_skid_buf_val <= 1'b0;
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
			end
		end
		always @(posedge clk_g or negedge g_rst_s1_q[3]) begin
			if (!g_rst_s1_q[3])
				px_skid_out_dat[15:0] <= 16'd0;
			else if (!px_skid_clr && px_skid_load_out)
				px_skid_out_dat[15:0] <= px_skid_next_out[15:0];
		end
		always @(posedge clk_g or negedge g_rst_s1_q[4]) begin
			if (!g_rst_s1_q[4])
				px_skid_out_dat[31:16] <= 16'd0;
			else if (!px_skid_clr && px_skid_load_out)
				px_skid_out_dat[31:16] <= px_skid_next_out[31:16];
		end
		always @(posedge clk_g or negedge g_rst_s1_q[5]) begin
			if (!g_rst_s1_q[5])
				px_skid_buf_dat[15:0] <= 16'd0;
			else if (!px_skid_clr && dma_px_valid && px_skid_in_rdy)
				px_skid_buf_dat[15:0] <= dma_px_data[15:0];
		end
		always @(posedge clk_g or negedge g_rst_s1_q[6]) begin
			if (!g_rst_s1_q[6])
				px_skid_buf_dat[31:16] <= 16'd0;
			else if (!px_skid_clr && dma_px_valid && px_skid_in_rdy)
				px_skid_buf_dat[31:16] <= dma_px_data[31:16];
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

	wire px_fifo_clr = g_ev_dma[0] || !enable_b || dc_reset;
	wire [FIFO_LOG2:0] px_fifo_count;
	wire [6:0] px_r_valid_vec;
	atg_dc_fifo #(.W(32), .DEPTH_LOG2(FIFO_LOG2)) pixels (
		.w_clk(clk_g), .w_rst_n(g_rst_n), .w_clr(px_fifo_clr), .w_valid(px_w_valid), .w_ready(px_w_ready),
		.w_data(px_w_data),
		.r_clk(p_clk), .r_rst_n(p_rst_n), .r_valid(px_r_valid),
		.r_valid_vec(px_r_valid_vec),
		.r_ready(px_r_ready),
		.r_data(px_r_data),
		.r_count(px_fifo_count)
	);

	/* Watermark detection in pclk domain, synchronized to clk */
	localparam [FIFO_LOG2:0] WM_URGENT = (40 * (1 << FIFO_LOG2)) / 100;
	localparam [FIFO_LOG2:0] WM_PANIC  = (20 * (1 << FIFO_LOG2)) / 100;

	reg p_urgent, p_panic;
	always @(posedge p_clk or negedge prst_s1_q[17]) begin
		if (!prst_s1_q[17]) begin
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

	wire [1:0] p_dma_fmt;
	am_sync #(.W(2)) sync_dma_fmt (
		.clk(p_clk), .rst_n(1'b1), .d(dma_active_fmt), .q(p_dma_fmt)
	);
	wire unused_fmt_tgen = &{1'b0, format_tgen};

	wire [11:0] p_line_p2;
	atg_dc_tgen #(.FIXED_VGA(FIXED_VGA)) tgen (
		.clk(p_clk), .rst_n(p_rst_s1_q[1]), .enable(p_enable_q), .test_pattern(test_pattern || blank),
		.format(p_dma_fmt), .timing(timing),
		.px_valid(px_r_valid),
		.px_valid_vec(px_r_valid_vec),
		.line_p2(p_line_p2),
		.px_ready(px_r_ready), .px_data(px_r_data),
		.rgb(tgen_rgb), .de(de), .hs(hs), .vs(vs),
		.frame_toggle(frame_toggle), .vsync_toggle(vsync_toggle),
		.underflow_toggle(underflow_toggle), .line(p_line),
		.vrr_en(p_vrr_en), .flip_ready(p_flip_ready), .vrr_vmax(vrr_vmax),
		.col(p_col), .rgb10(tgen_rgb10)
	);

	generate
	if (FIXED_VGA == 0) begin : g_wsi
		/* verilator lint_off PINCONNECTEMPTY */
		atg_dc_plane2 #(
			.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT)
		) u_plane2 (
			.clk(p_clk), .rst_n(p_rst_s1_q[2]), .enable(p_enable_q),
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
			.pclk(p_clk), .prst_n(p_rst_s1_q[3]),
			.hdr_en(p_hdr_en),
			.in_r(hdr_in_r), .in_g(hdr_in_g), .in_b(hdr_in_b),
			.out_r(hdr_out_r), .out_g(hdr_out_g), .out_b(hdr_out_b)
		);

		(* equivalent_register_removal = "no" *) reg p_plane2_en_r, p_plane2_en_g, p_plane2_en_b;
		(* equivalent_register_removal = "no" *) reg p_hdr_en_r, p_hdr_en_g, p_hdr_en_b;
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
	end else begin : g_wsi_none
		/* FIXED_VGA: the primary plane straight to the encoders. */
		assign final_rgb = blank ? 24'd0 : tgen_rgb;
		assign p2_rgb = 24'd0;
		assign p2_de = 1'b0;
		assign hdr_in_r = 10'd0;
		assign hdr_in_g = 10'd0;
		assign hdr_in_b = 10'd0;
		assign hdr_out_r = 10'd0;
		assign hdr_out_g = 10'd0;
		assign hdr_out_b = 10'd0;
		wire unused_wsi_none = &{1'b0, tgen_rgb10, p_col, p_line_p2, p_hdr_en, p_plane2_en,
			p_plane2_en_hr0, p_plane2_en_hr1, p_plane2_en_hg0, p_plane2_en_hg1,
			p_plane2_en_hb0, p_plane2_en_hb1, plane2_pos_x, plane2_pos_y, plane2_width,
			plane2_height, plane2_alpha, plane2_colorkey_en, plane2_colorkey, plane2_yuv_mode};
	end
	endgenerate

	(* equivalent_register_removal = "no" *) reg [11:0] final_rgb_tmds_lo_r, final_rgb_tmds_hi_r;
	(* equivalent_register_removal = "no" *) reg [11:0] final_rgb_px_lo_r, final_rgb_px_hi_r;
	wire [23:0] final_rgb_tmds_r = {final_rgb_tmds_hi_r, final_rgb_tmds_lo_r};
	wire [23:0] final_rgb_px_r   = {final_rgb_px_hi_r, final_rgb_px_lo_r};
	(* equivalent_register_removal = "no" *) reg de_tmds_r, hs_tmds_r, vs_tmds_r;
	(* equivalent_register_removal = "no" *) reg de_px_r, hs_px_r, vs_px_r;
	always @(posedge p_clk or negedge prst_s1_q[12]) begin
		if (!prst_s1_q[12])
			final_rgb_tmds_lo_r <= 12'd0;
		else if (p_dc_reset)
			final_rgb_tmds_lo_r <= 12'd0;
		else
			final_rgb_tmds_lo_r <= final_rgb[11:0];
	end
	always @(posedge p_clk or negedge prst_s1_q[13]) begin
		if (!prst_s1_q[13])
			final_rgb_tmds_hi_r <= 12'd0;
		else if (p_dc_reset)
			final_rgb_tmds_hi_r <= 12'd0;
		else
			final_rgb_tmds_hi_r <= final_rgb[23:12];
	end
	always @(posedge p_clk or negedge prst_s1_q[14]) begin
		if (!prst_s1_q[14])
			final_rgb_px_lo_r <= 12'd0;
		else if (p_dc_reset)
			final_rgb_px_lo_r <= 12'd0;
		else
			final_rgb_px_lo_r <= final_rgb[11:0];
	end
	always @(posedge p_clk or negedge prst_s1_q[15]) begin
		if (!prst_s1_q[15])
			final_rgb_px_hi_r <= 12'd0;
		else if (p_dc_reset)
			final_rgb_px_hi_r <= 12'd0;
		else
			final_rgb_px_hi_r <= final_rgb[23:12];
	end
	always @(posedge p_clk or negedge prst_s1_q[16]) begin
		if (!prst_s1_q[16]) begin
			de_tmds_r <= 1'b0;
			hs_tmds_r <= 1'b0;
			vs_tmds_r <= 1'b0;
			de_px_r   <= 1'b0;
			hs_px_r   <= 1'b0;
			vs_px_r   <= 1'b0;
		end else if (p_dc_reset) begin
			de_tmds_r <= 1'b0;
			hs_tmds_r <= 1'b0;
			vs_tmds_r <= 1'b0;
			de_px_r   <= 1'b0;
			hs_px_r   <= 1'b0;
			vs_px_r   <= 1'b0;
		end else begin
			de_tmds_r <= de;
			hs_tmds_r <= hs;
			vs_tmds_r <= vs;
			de_px_r   <= de;
			hs_px_r   <= hs;
			vs_px_r   <= vs;
		end
	end

	am_sync #(.W(1), .RESET_VALUE(1'b0)) sync_scr_p (
		.clk(p_clk), .rst_n(p_rst_s1_q[4]), .d(scramble_en_g), .q(p_scramble_en)
	);

	atg_dc_tmds #(.HAS_SCRAMBLE(TMDS_SCRAMBLE)) tmds_enc (
		.clk(p_clk), .rst_n(p_rst_s1_q[4]), .rgb(final_rgb_tmds_r), .de(de_tmds_r), .hs(hs_tmds_r), .vs(vs_tmds_r),
		.scramble_en(p_scramble_en), .tmds(tmds)
	);

	/* The parallel output (KC705 ADV7511). */
	generate
	if (PX_FMT == 1) begin : g_ycc
		wire [15:0] ycc;

		atg_dc_ycc ycc_enc (
			.clk(p_clk), .rst_n(p_rst_s1_q[5]), .rgb(final_rgb_px_r), .de(de_px_r), .hs(hs_px_r), .vs(vs_px_r),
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
			.clk(clk_g), .rst_n(g_rst_s1_q[1]), .i_we(i2c_we), .i_idx(i2c_idx), .i_ridx(i2c_ridx), .i_wdata(i2c_wdata),
			.i_rdata(i2c_rdata), .scl_t(scl_t), .scl_i(scl_i), .sda_t(sda_t), .sda_i(sda_i)
		);
	end else begin : g_no_i2c
		assign i2c_rdata = 32'd0;
		assign scl_t = 1'b1;
		assign sda_t = 1'b1;
		wire unused_i2c = &{1'b0, i2c_we, i2c_idx, i2c_ridx, i2c_wdata, scl_i, sda_i};
	end
	endgenerate

	/* FIXED_VGA needs the shape it was cut for: 64-byte lines, no cursor, no
	 * I2C, the RGB parallel output, the board's modes.  Another shape does not
	 * elaborate (the module below does not exist). */
	generate
	if (FIXED_VGA != 0 && (LINE_BYTES != 64 || HAS_CURSOR != 0 || HAS_I2C != 0 || PX_FMT != 0 ||
		TEST_MODE != 0)) begin : g_fixed_vga_bad
		atg_dc_fixed_vga_needs_line64_no_cursor_no_i2c_rgb_out u_bad ();
	end
	endgenerate

	wire unused_ok = &{1'b0, cur_idle};
endmodule

`default_nettype wire
