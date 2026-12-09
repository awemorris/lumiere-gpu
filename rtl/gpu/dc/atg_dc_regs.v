/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_dc_regs: the DC's scan-out registers of the DISP2 window
 * (docs/ghci.md section 13.2): DC_ID/VERSION/CAPS, CTRL, STATUS, FB_*,
 * the timing, FRAME_COUNT, PCLK_SEL, the I2C window and the vendor
 * SCAN_SUM/SCAN_WORDS; plane 0's pending flip; the events.  See
 * spec/gpu/dc/atg_dc_regs.md.
 *
 * The register bus is the DC's internal one (d_*): atg_cp_disp has
 * already decided who may write (the kinds of section 13.2), so every
 * write that reaches it is taken; a write takes effect in its cycle, the
 * read data is combinational from d_ridx and 0 for the words this module
 * does not hold (atg_dc ORs its children's).  CTRL.RESET (W1S) raises
 * dc_reset for RESET_CYCLES cycles and clears ENABLE, the sticky status,
 * FRAME_COUNT and plane 0's pending flip (taken as cancelled); the
 * configuration keeps its values.  A write of the timing, FB_STRIDE,
 * FB_SIZE or PCLK_SEL while ENABLE is 1, or of CTRL with another FORMAT
 * that keeps ENABLE 1, is refused (CTRL's other bits are taken) and sets
 * BAD_WRITE.
 *
 * Plane 0: a flip of the CP (flip_valid) or a host write of FB_NEXT makes
 * FB_NEXT pending while ENABLE is 1, taken at the next vsync; while ENABLE
 * is 0 (or falls in that cycle) it sets FB_BASE at once.  ENABLE falling
 * and CTRL.RESET take a pending flip as cancelled, and so does a host
 * write of FB_NEXT over a flip of the CP.  taken/taken_cancel pulse (the
 * cycle after) only for the CP's flips.
 *
 * DISP_ERROR (ev_error) pulses when one of the sticky errors is set: at
 * most once a frame while ENABLE is 1, at every error while it is 0.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_dc_regs #(
	parameter HAS_I2C = 0,	/* ADV7511 I2C master present (KC705, DC_CAPS[2]) */
	parameter HAS_CURSOR = 0,	/* the cursor plane (DC_CAPS[8]) */
	parameter MODES = 2	/* the modes of atg_dc_mode's table (DC_CAPS[11:9]) */
) (
	input wire clk,
	input wire rst_n,
	/* The DC's register bus (from atg_cp_disp) */
	input wire d_we,
	input wire [5:0] d_idx,
	input wire [31:0] d_wdata,
	input wire [31:0] d_wmask,
	input wire [5:0] d_ridx,
	output wire [31:0] d_rdata,
	/* Configuration to atg_dc_dma and atg_dc_tgen */
	output wire enable,
	output wire test_pattern,
	output wire blank,
	output wire [1:0] format,
	output wire [31:0] fb_base,
	output wire [31:0] fb_base_hi,
	output wire [31:0] cursor_base_hi,
	output wire cur_imm,
	output wire [31:0] fb_stride,
	output wire [31:0] fb_size,
	output wire [287:0] timing,
	output wire pclk_sel,
	output wire dc_reset,
	(* keep = "true", dont_touch = "true" *) output reg dc_reset_dma,
`ifdef SYNTH_ASIC
	output reg enable_cur,
	output reg enable_dma,
	output reg dc_reset_cur,
	output reg dc_reset_mode,
`endif
	/* Plane 0's flips (from atg_cp_disp) */
	input wire flip_valid,
	input wire [31:0] flip_base,
	output reg taken,
	output reg taken_cancel,
	output wire pending,
	/* Status (gclk, already synchronised by atg_dc) */
	input wire ev_vsync,
	input wire ev_underflow,
	input wire idle_in,
	input wire [11:0] line,
	input wire [31:0] scan_sum,
	input wire [31:0] scan_words,
	input wire rd_err,
	input wire [1:0] dc_err,
	input wire connected,
	input wire pending1,
	/* Events (one-cycle pulses) and FRAME_COUNT */
	output wire ev_vblank,
	output reg ev_error,
	output wire [31:0] frame_count,
	output wire irq_display,
	/* I2C window (to atg_dc_i2c) */
	output wire i2c_we,
	output wire [1:0] i2c_idx,
	output wire [1:0] i2c_ridx,
	output wire [31:0] i2c_wdata,
	input wire [31:0] i2c_rdata,
	/* Extended WSI / HDR / VRR / Plane2 outputs */
	output wire hdr_en,
	output wire vrr_en,
	output wire [11:0] vrr_vmax,
	output wire flip_ready,
	output wire plane2_en,
	output wire [11:0] plane2_pos_x,
	output wire [11:0] plane2_pos_y,
	output wire [11:0] plane2_width,
	output wire [11:0] plane2_height,
	output wire [7:0]  plane2_alpha,
	output wire        plane2_colorkey_en,
	output wire [23:0] plane2_colorkey,
	output wire        plane2_yuv_mode
);
	`include "ghci_regs.vh"
	/*
	 * ATG1 display controller (DISP2 window) register offsets and bits: no longer in the GHCI 1.0 include/ghci_regs.vh (875e54b3
	 * restore).  Module-local copies with the previous values keep the
	 * current behavior until the follow-up GHCI 1.0 alignment steps.
	 */
	/* verilator lint_off UNUSEDPARAM */
	localparam [31:0] GHCI_DC_ID_VALUE = 32'h41544443;	/* "ATDC" */
	localparam [16:0] GHCI_DC_ID = 17'h00;
	localparam [16:0] GHCI_DC_VERSION = 17'h04;
	localparam [16:0] GHCI_DC_CAPS = 17'h08;
	localparam [16:0] GHCI_DC_CTRL = 17'h10;
	localparam [16:0] GHCI_DC_STATUS = 17'h14;
	localparam [16:0] GHCI_DC_IRQ_STATUS = 17'h18;
	localparam [16:0] GHCI_DC_IRQ_ENABLE = 17'h1C;
	localparam [16:0] GHCI_DC_FB_BASE = 17'h20;
	localparam [16:0] GHCI_DC_FB_NEXT = 17'h24;
	localparam [16:0] GHCI_DC_FB_STRIDE = 17'h28;
	localparam [16:0] GHCI_DC_FB_SIZE = 17'h2C;
	localparam [16:0] GHCI_DC_TIMING = 17'h30;	/* 0x30..0x50: H_ACTIVE..V_BP, SYNC_POL */
	localparam [16:0] GHCI_DC_SYNC_POL = 17'h50;
	localparam [16:0] GHCI_DC_FRAME_COUNT = 17'h54;
	localparam [16:0] GHCI_DC_PCLK_SEL = 17'h58;
	localparam [16:0] GHCI_DC_I2C = 17'h60;	/* 0x60 CTRL, 0x64 DATA, 0x68 STATUS */
	localparam [16:0] GHCI_DC_SCAN_SUM = 17'h70;	/* sum of the last frame's pixel words */
	localparam [16:0] GHCI_DC_SCAN_WORDS = 17'h74;	/* pixel words of the last frame */
	localparam GHCI_DC_CTRL_ENABLE = 0;
	localparam GHCI_DC_CTRL_RESET = 1;
	localparam GHCI_DC_CTRL_TEST_PATTERN = 2;
	localparam GHCI_DC_CTRL_FORMAT = 4;	/* [5:4] */
	localparam GHCI_DC_CTRL_OUTPUT = 6;
	localparam GHCI_DC_ST_UNDERFLOW = 1;
	localparam GHCI_DC_ST_READ_ERROR = 3;
	localparam GHCI_DC_ST_RECORD_ERROR = 4;
	localparam GHCI_DC_ST_BAD_WRITE = 5;
	/* verilator lint_on UNUSEDPARAM */

	localparam [31:0] DC_VERSION_VALUE = 32'h00000002;	/* 0.2: DISP2 */
	/* DC_CAPS: [1] TMDS without the transmitter, [2] the transmitter with
	 * it; [7:4] formats 0..2; [8] the cursor plane; [11:9] the modes. */
	localparam [2:0] MODES_VALUE = MODES;
	localparam [31:0] DC_CAPS_VALUE = {16'd0, 1'b1, 1'b1, 1'b1, 1'b0, MODES_VALUE, HAS_CURSOR != 0, 4'b1111, 1'b0,
		HAS_I2C != 0 ? 3'b100 : 3'b010};
	localparam [5:0] RESET_CYCLES = 6'd32;
	localparam [5:0] I_CTRL = GHCI_DC_CTRL[7:2];
	localparam [5:0] I_STATUS = GHCI_DC_STATUS[7:2];
	localparam [5:0] I_DC_IRQ_STATUS = GHCI_DC_IRQ_STATUS[7:2];
	localparam [5:0] I_DC_IRQ_ENABLE = GHCI_DC_IRQ_ENABLE[7:2];
	localparam [5:0] I_FB_BASE = GHCI_DC_FB_BASE[7:2];
	localparam [5:0] I_FB_NEXT = GHCI_DC_FB_NEXT[7:2];
	localparam [5:0] I_FB_STRIDE = GHCI_DC_FB_STRIDE[7:2];
	localparam [5:0] I_FB_SIZE = GHCI_DC_FB_SIZE[7:2];
	localparam [5:0] I_TIMING = GHCI_DC_TIMING[7:2];
	localparam [5:0] I_SYNC_POL = GHCI_DC_SYNC_POL[7:2];
	localparam [5:0] I_FRAME_COUNT = GHCI_DC_FRAME_COUNT[7:2];
	localparam [5:0] I_PCLK_SEL = GHCI_DC_PCLK_SEL[7:2];
	localparam [5:0] I_I2C = GHCI_DC_I2C[7:2];
	localparam [5:0] I_SCAN_SUM = GHCI_DC_SCAN_SUM[7:2];
	localparam [5:0] I_SCAN_WORDS = GHCI_DC_SCAN_WORDS[7:2];
	/* Internal 64-bit flip staging registers (written by atg_cp_disp) */
	localparam [5:0] I_STG_BASE_HI = 6'h03;
	localparam [5:0] I_STG_STRIDE  = 6'h17;
	localparam [5:0] I_STG_META    = 6'h1E;

`ifdef SYNTH_ASIC
	(* keep = "true" *) reg do_reset_q_lo0, do_reset_q_lo1, do_reset_q_hi0, do_reset_q_hi1;
	(* keep = "true" *) reg do_reset_q_dc, do_reset_q_en, do_reset_q_st;
`else
	(* keep = "true" *) reg do_reset_q;
`endif

`ifdef SYNTH_KINTEX7
	(* keep = "true", DONT_TOUCH = "TRUE" *) wire regs_rst_high;
	LUT1 #(.INIT(2'b01)) u_regs_rst (.I0(rst_n), .O(regs_rst_high));
	wire rst_high = regs_rst_high;

	wire [31:0] d_wdata_b0, d_wdata_b1, d_wdata_b2;
	wire [31:0] d_wmask_b0, d_wmask_b1, d_wmask_b2;
	genvar gwd;
	generate
		for (gwd = 0; gwd < 32; gwd = gwd + 1) begin : g_wdata_tree
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_wd0 (.I0(d_wdata[gwd]), .O(d_wdata_b0[gwd]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_wd1 (.I0(d_wdata[gwd]), .O(d_wdata_b1[gwd]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_wd2 (.I0(d_wdata[gwd]), .O(d_wdata_b2[gwd]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_wm0 (.I0(d_wmask[gwd]), .O(d_wmask_b0[gwd]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_wm1 (.I0(d_wmask[gwd]), .O(d_wmask_b1[gwd]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_wm2 (.I0(d_wmask[gwd]), .O(d_wmask_b2[gwd]));
		end
	endgenerate

	wire [5:0] idx_ctl, idx_cfg, idx_cfg_l, idx_cfg_h;
	wire [5:0] idx_ext_l, idx_ext_h;
	genvar gidx;
	generate
		for (gidx = 0; gidx < 6; gidx = gidx + 1) begin : g_idx_buf
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ict  (.I0(d_idx[gidx]), .O(idx_ctl[gidx]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_icf  (.I0(d_idx[gidx]), .O(idx_cfg[gidx]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_icfl (.I0(d_idx[gidx]), .O(idx_cfg_l[gidx]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_icfh (.I0(d_idx[gidx]), .O(idx_cfg_h[gidx]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_iel  (.I0(d_idx[gidx]), .O(idx_ext_l[gidx]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ieh  (.I0(d_idx[gidx]), .O(idx_ext_h[gidx]));
		end
	endgenerate
	wire d_we_ctl, d_we_cfg, d_we_cfg_l, d_we_cfg_h, d_we_ext_l, d_we_ext_h;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_wct  (.I0(d_we), .O(d_we_ctl));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_wcf  (.I0(d_we), .O(d_we_cfg));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_wcfl (.I0(d_we), .O(d_we_cfg_l));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_wcfh (.I0(d_we), .O(d_we_cfg_h));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_wel  (.I0(d_we), .O(d_we_ext_l));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_weh  (.I0(d_we), .O(d_we_ext_h));
	wire flip_valid_b0, flip_valid_b1, flip_valid_n0, flip_valid_n1, flip_valid_ctl;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_fvb0 (.I0(flip_valid), .O(flip_valid_b0));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_fvb1 (.I0(flip_valid), .O(flip_valid_b1));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_fvn0 (.I0(flip_valid), .O(flip_valid_n0));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_fvn1 (.I0(flip_valid), .O(flip_valid_n1));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_fvct (.I0(flip_valid), .O(flip_valid_ctl));
	wire w_next_bl = d_we_cfg_l && (idx_cfg_l == I_FB_NEXT);
	wire w_next_bh = d_we_cfg_h && (idx_cfg_h == I_FB_NEXT);
	wire w_next_nl = w_next_bl;
	wire w_next_nh = w_next_bh;
	wire w_next_ctl = d_we_ctl && (idx_ctl == I_FB_NEXT);
	wire r_enable_l, r_enable_h;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_renl (.I0(r_enable), .O(r_enable_l));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_renh (.I0(r_enable), .O(r_enable_h));
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", DONT_TOUCH = "TRUE" *) wire regs_rst_high;
	LUT1 #(.INIT(2'b01)) u_regs_rst (.I0(rst_n), .O(regs_rst_high));
	wire rst_high = regs_rst_high;

	wire [31:0] d_wdata_b0, d_wdata_b1, d_wdata_b2;
	wire [31:0] d_wmask_b0, d_wmask_b1, d_wmask_b2;
	genvar gwd;
	generate
		for (gwd = 0; gwd < 32; gwd = gwd + 1) begin : g_wdata_tree
			assign d_wdata_b0[gwd] = d_wdata[gwd];
			assign d_wdata_b1[gwd] = d_wdata[gwd];
			assign d_wdata_b2[gwd] = d_wdata[gwd];
			assign d_wmask_b0[gwd] = d_wmask[gwd];
			assign d_wmask_b1[gwd] = d_wmask[gwd];
			assign d_wmask_b2[gwd] = d_wmask[gwd];
		end
	endgenerate

	wire [5:0] idx_ctl, idx_cfg, idx_cfg_l, idx_cfg_h;
	wire [5:0] idx_ext_l, idx_ext_h;
	genvar gidx;
	generate
		for (gidx = 0; gidx < 6; gidx = gidx + 1) begin : g_idx_buf
			assign idx_ctl[gidx] = d_idx[gidx];
			assign idx_cfg[gidx] = d_idx[gidx];
			assign idx_cfg_l[gidx] = d_idx[gidx];
			assign idx_cfg_h[gidx] = d_idx[gidx];
			assign idx_ext_l[gidx] = d_idx[gidx];
			assign idx_ext_h[gidx] = d_idx[gidx];
		end
	endgenerate
	wire d_we_ctl, d_we_cfg, d_we_cfg_l, d_we_cfg_h, d_we_ext_l, d_we_ext_h;
	assign d_we_ctl = d_we;
	assign d_we_cfg = d_we;
	assign d_we_cfg_l = d_we;
	assign d_we_cfg_h = d_we;
	assign d_we_ext_l = d_we;
	assign d_we_ext_h = d_we;
	wire flip_valid_b0, flip_valid_b1, flip_valid_n0, flip_valid_n1, flip_valid_ctl;
	assign flip_valid_b0 = flip_valid;
	assign flip_valid_b1 = flip_valid;
	assign flip_valid_n0 = flip_valid;
	assign flip_valid_n1 = flip_valid;
	assign flip_valid_ctl = flip_valid;
	wire w_next_bl = d_we_cfg_l && (idx_cfg_l == I_FB_NEXT);
	wire w_next_bh = d_we_cfg_h && (idx_cfg_h == I_FB_NEXT);
	wire w_next_nl = w_next_bl;
	wire w_next_nh = w_next_bh;
	wire w_next_ctl = d_we_ctl && (idx_ctl == I_FB_NEXT);
	wire r_enable_l, r_enable_h;
	assign r_enable_l = r_enable;
	assign r_enable_h = r_enable;
`elsif SYNTH_ASIC
	(* keep = "true" *) wire rst_high = !rst_n;
	wire [31:0] d_wdata_b0 = d_wdata, d_wdata_b1 = d_wdata, d_wdata_b2 = d_wdata;
	wire [31:0] d_wmask_b0 = d_wmask, d_wmask_b1 = d_wmask, d_wmask_b2 = d_wmask;
	wire [5:0] idx_ctl = d_idx, idx_cfg = d_idx, idx_cfg_l = d_idx, idx_cfg_h = d_idx;
	wire [5:0] idx_ext_l = d_idx, idx_ext_h = d_idx;
	wire d_we_ctl = d_we, d_we_cfg = d_we, d_we_cfg_l = d_we, d_we_cfg_h = d_we;
	wire d_we_ext_l = d_we, d_we_ext_h = d_we;
	wire flip_valid_b0 = flip_valid, flip_valid_b1 = flip_valid;
	wire flip_valid_n0 = flip_valid, flip_valid_n1 = flip_valid;
	wire flip_valid_ctl = flip_valid;
	wire w_next_bl = d_we && (d_idx == I_FB_NEXT);
	wire w_next_bh = w_next_bl;
	wire w_next_nl = w_next_bl;
	wire w_next_nh = w_next_bh;
	wire w_next_ctl = w_next_bl;
	wire r_enable_l = r_enable, r_enable_h = r_enable;
	wire wm_b0 = |d_wmask[7:0];
	wire wm_b1 = |d_wmask[15:8];
	wire wm_b2 = |d_wmask[23:16];
	wire wm_b3 = |d_wmask[31:24];
`else
	(* keep = "true" *) wire rst_high = !rst_n;
	wire [31:0] d_wdata_b0 = d_wdata, d_wdata_b1 = d_wdata, d_wdata_b2 = d_wdata;
	wire [31:0] d_wmask_b0 = d_wmask, d_wmask_b1 = d_wmask, d_wmask_b2 = d_wmask;
	wire [5:0] idx_ctl = d_idx, idx_cfg = d_idx, idx_cfg_l = d_idx, idx_cfg_h = d_idx;
	wire [5:0] idx_ext_l = d_idx, idx_ext_h = d_idx;
	wire d_we_ctl = d_we, d_we_cfg = d_we, d_we_cfg_l = d_we, d_we_cfg_h = d_we;
	wire d_we_ext_l = d_we, d_we_ext_h = d_we;
	wire flip_valid_b0 = flip_valid, flip_valid_b1 = flip_valid;
	wire flip_valid_n0 = flip_valid, flip_valid_n1 = flip_valid;
	wire flip_valid_ctl = flip_valid;
	wire w_next_bl = w_next, w_next_bh = w_next, w_next_nl = w_next, w_next_nh = w_next, w_next_ctl = w_next;
	wire r_enable_l = r_enable, r_enable_h = r_enable;
`endif
	wire [5:0] idx = idx_ctl;
	/* ATG1 DC implementation-specific extensions (moved from ghci_regs.vh) */
	localparam [16:0] ATG_DC_PLANE2_BASE     = 17'hC0;
	localparam [16:0] ATG_DC_PLANE2_POS      = 17'hC4;
	localparam [16:0] ATG_DC_PLANE2_SIZE     = 17'hC8;
	localparam [16:0] ATG_DC_PLANE2_CTRL     = 17'hCC;
	localparam [16:0] ATG_DC_PLANE2_COLORKEY = 17'hD0;
	localparam [16:0] ATG_DC_VRR_CTRL        = 17'hD4;
	localparam [16:0] ATG_DC_HDR_CTRL        = 17'hD8;
	localparam [16:0] ATG_DC_FLIP_READY      = 17'hDC;
	localparam        ATG_DC_CTRL_HDR        = 7;
	localparam        ATG_DC_CTRL_VRR        = 8;
	localparam        ATG_DC_CTRL_PLANE2     = 9;
	localparam [1:0]  ATG_DC_FMT_A2B10G10R10 = 2'd3;
	localparam [5:0] I_PLANE2_BASE = ATG_DC_PLANE2_BASE[7:2];
	localparam [5:0] I_PLANE2_POS = ATG_DC_PLANE2_POS[7:2];
	localparam [5:0] I_PLANE2_SIZE = ATG_DC_PLANE2_SIZE[7:2];
	localparam [5:0] I_PLANE2_CTRL = ATG_DC_PLANE2_CTRL[7:2];
	localparam [5:0] I_PLANE2_COLORKEY = ATG_DC_PLANE2_COLORKEY[7:2];
	localparam [5:0] I_VRR_CTRL = ATG_DC_VRR_CTRL[7:2];
	localparam [5:0] I_HDR_CTRL = ATG_DC_HDR_CTRL[7:2];
	localparam [5:0] I_FLIP_READY = ATG_DC_FLIP_READY[7:2];

	reg r_enable, r_test, r_output, r_blank;
`ifdef SYNTH_ASIC
	(* keep = "true" *) reg r_enable_c0, r_enable_c1, r_enable_c2, r_enable_c3, r_enable_c4, r_enable_c5;
	(* keep = "true" *) reg r_enable_c6, r_enable_c7, r_enable_c8, r_enable_c9;
	(* keep = "true" *) reg r_enable_rd, r_enable_ctl, r_enable_wq;
	(* keep = "true" *) reg pend_c0, pend_c1;
`endif
	reg [1:0] r_format;
	reg [15:0] r_fb_base_lo, r_fb_base_hi;
	wire [31:0] r_fb_base = {r_fb_base_hi, r_fb_base_lo};
	reg [31:0] r_fb_base_hi32, r_fb_next_hi32;
	reg [31:0] r_next_stride;
	reg [1:0] r_next_fmt;
	(* keep = "true", equivalent_register_removal = "no" *) reg r_next_has_meta, r_next_has_meta_lo, r_next_has_meta_hi, r_next_has_meta_fb;
	reg [31:0] r_stg_base_hi, r_stg_stride;
	reg [4:0] r_stg_meta;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] r_stg_meta_slo, r_stg_meta_shi;
	wire stg_pri_meta = r_stg_meta[2];
	wire stg_imm      = r_stg_meta[3];
	reg [15:0] r_fb_next_lo, r_fb_next_hi;
	wire [31:0] r_fb_next = {r_fb_next_hi, r_fb_next_lo};
	reg [15:0] r_stride_lo, r_stride_hi;
	wire [31:0] r_stride = {r_stride_hi, r_stride_lo};
	reg [15:0] r_size_lo, r_size_hi;
	wire [31:0] r_size = {r_size_hi, r_size_lo};
	reg [15:0] r_timing_lo [0:8], r_timing_hi [0:8];
	wire [31:0] r_timing [0:8];
	wire [143:0] timing_lo;
	wire [143:0] timing_hi;
	genvar gti;
	generate
		for (gti = 0; gti < 9; gti = gti + 1) begin : g_tim
			assign r_timing[gti] = {r_timing_hi[gti], r_timing_lo[gti]};
			assign timing_lo[16*gti +: 16] = r_timing_lo[gti];
			assign timing_hi[16*gti +: 16] = r_timing_hi[gti];
		end
	endgenerate
	reg [3:0] r_pclk_sel;
	reg st_underflow, st_rd_err, st_rec_err, st_bad;
	(* keep = "true", equivalent_register_removal = "no" *) reg pend, pend_cp, pend_cp_lo, pend_cp_hi;
	reg err_frame;	/* DISP_ERROR was raised in this frame */
	reg [15:0] r_frame_count_lo, r_frame_count_hi;
	wire [31:0] r_frame_count = {r_frame_count_hi, r_frame_count_lo};
	reg [5:0] reset_left;

	reg r_hdr_en, r_vrr_en, r_plane2_en;
	reg [15:0] r_plane2_base_lo, r_plane2_base_hi;
	wire [31:0] r_plane2_base = {r_plane2_base_hi, r_plane2_base_lo};
	reg [15:0] r_plane2_pos_lo, r_plane2_pos_hi;
	wire [31:0] r_plane2_pos = {r_plane2_pos_hi, r_plane2_pos_lo};
	reg [15:0] r_plane2_size_lo, r_plane2_size_hi;
	wire [31:0] r_plane2_size = {r_plane2_size_hi, r_plane2_size_lo};
	reg [15:0] r_plane2_ctrl_lo, r_plane2_ctrl_hi;
	wire [31:0] r_plane2_ctrl = {r_plane2_ctrl_hi, r_plane2_ctrl_lo};
	reg [15:0] r_plane2_colorkey_lo, r_plane2_colorkey_hi;
	wire [31:0] r_plane2_colorkey = {r_plane2_colorkey_hi, r_plane2_colorkey_lo};
	reg [15:0] r_vrr_ctrl_lo, r_vrr_ctrl_hi;
	wire [31:0] r_vrr_ctrl = {r_vrr_ctrl_hi, r_vrr_ctrl_lo};
	reg [15:0] r_hdr_ctrl_lo, r_hdr_ctrl_hi;
	wire [31:0] r_hdr_ctrl = {r_hdr_ctrl_hi, r_hdr_ctrl_lo};
	reg r_flip_ready;

	reg [5:0] disp_irq_status;
	reg [5:0] disp_irq_enable;
	(* keep = "true" *) reg connected_q;
	(* keep = "true" *) reg ev_hotplug_q;
	assign irq_display = |(disp_irq_status & disp_irq_enable);

	assign enable = r_enable;
	assign test_pattern = r_test;
	assign blank = r_blank;
	assign format = r_format;
	assign fb_base = r_fb_base;
	assign fb_base_hi = r_fb_base_hi32;
	assign cursor_base_hi = r_stg_meta[4] ? r_stg_base_hi : 32'd0;
	assign cur_imm = stg_imm;
	assign fb_stride = r_stride;
	assign fb_size = r_size;
	assign pclk_sel = r_pclk_sel[0];
	wire [31:0] wbits_ctl = d_wdata_b0 & d_wmask_b0;
	wire [31:0] wbits_cfg = d_wdata_b1 & d_wmask_b1;
	wire [31:0] wbits_ext = d_wdata_b2 & d_wmask_b2;
	wire [31:0] d_wmask_cfg = d_wmask_b1;
	wire [31:0] d_wmask_ext = d_wmask_b2;
	wire [31:0] wbits = wbits_ctl;
	wire [31:0] ctrl_old = {21'd0, r_blank, r_plane2_en, r_vrr_en, r_hdr_en, r_output, r_format, 1'b0, r_test, 1'b0, r_enable};
	wire [31:0] ctrl_new = (ctrl_old & ~d_wmask_b0) | wbits_ctl;
	wire w_ctrl = d_we && idx == I_CTRL;
	wire do_reset = w_ctrl && d_wmask[GHCI_DC_CTRL_RESET] && d_wdata[GHCI_DC_CTRL_RESET];

	always @(posedge clk or posedge rst_high) begin
		if (rst_high) begin
`ifdef SYNTH_ASIC
			do_reset_q_lo0  <= 1'b0;
			do_reset_q_lo1  <= 1'b0;
			do_reset_q_hi0  <= 1'b0;
			do_reset_q_hi1  <= 1'b0;
			do_reset_q_dc   <= 1'b0;
			do_reset_q_en   <= 1'b0;
			do_reset_q_st   <= 1'b0;
		end else begin
			do_reset_q_lo0  <= do_reset;
			do_reset_q_lo1  <= do_reset;
			do_reset_q_hi0  <= do_reset;
			do_reset_q_hi1  <= do_reset;
			do_reset_q_dc   <= do_reset;
			do_reset_q_en   <= do_reset;
			do_reset_q_st   <= do_reset;
		end
`else
			do_reset_q <= 1'b0;
		end else begin
			do_reset_q <= do_reset;
		end
`endif
	end

	(* keep = "true" *) reg dc_reset_q;
	always @(posedge clk or posedge rst_high) begin
		if (rst_high) begin
			dc_reset_q <= 1'b0;
			dc_reset_dma <= 1'b0;
`ifdef SYNTH_ASIC
			dc_reset_cur  <= 1'b0;
			dc_reset_mode <= 1'b0;
`endif
		end else begin
`ifdef SYNTH_ASIC
			dc_reset_q    <= (reset_left != 6'd0) || do_reset_q_dc;
			dc_reset_dma  <= (reset_left != 6'd0) || do_reset_q_dc;
			dc_reset_cur  <= (reset_left != 6'd0) || do_reset_q_dc;
			dc_reset_mode <= (reset_left != 6'd0) || do_reset_q_dc;
`else
			dc_reset_q <= (reset_left != 6'd0) || do_reset_q;
			dc_reset_dma <= (reset_left != 6'd0) || do_reset_q;
`endif
		end
	end
	assign dc_reset = dc_reset_q;
	assign pending = pend;
	assign frame_count = r_frame_count;
	assign ev_vblank = ev_vsync && r_enable;

	assign hdr_en = r_hdr_en || r_hdr_ctrl[0];
	assign vrr_en = r_vrr_en || r_vrr_ctrl[0];
	assign vrr_vmax = r_vrr_ctrl[27:16];
	assign flip_ready = r_flip_ready;
	assign plane2_en = r_plane2_en || r_plane2_ctrl[0];
	assign plane2_pos_x = r_plane2_pos[11:0];
	assign plane2_pos_y = r_plane2_pos[27:16];
	assign plane2_width = r_plane2_size[11:0];
	assign plane2_height = r_plane2_size[27:16];
	assign plane2_alpha = r_plane2_ctrl[15:8];
	assign plane2_colorkey_en = r_plane2_ctrl[16];
	assign plane2_yuv_mode = r_plane2_ctrl[17];
	assign plane2_colorkey = r_plane2_colorkey[23:0];

	genvar t;
	generate
	for (t = 0; t < 9; t = t + 1) begin : g_timing
		assign timing[32*t +: 32] = r_timing[t];
	end
	endgenerate

	wire w_timing = d_we_cfg && idx_cfg >= I_TIMING && idx_cfg <= I_SYNC_POL;
	genvar gtw;
	generate
		for (gtw = 0; gtw < 9; gtw = gtw + 1) begin : g_twrite
`ifdef SYNTH_ASIC
			wire we_t_b0 = d_we && (d_idx == (I_TIMING + gtw)) && !r_enable_c0;
			wire we_t_b1 = d_we && (d_idx == (I_TIMING + gtw)) && !r_enable_c1;
			wire we_t_b2 = d_we && (d_idx == (I_TIMING + gtw)) && !r_enable_c2;
			wire we_t_b3 = d_we && (d_idx == (I_TIMING + gtw)) && !r_enable_c3;
			integer tb;
			always @(posedge clk or posedge rst_high) begin
				if (rst_high) begin
					r_timing_lo[gtw] <= 16'd0;
					r_timing_hi[gtw] <= 16'd0;
				end else begin
					for (tb = 0; tb < 8; tb = tb + 1) begin
						if (we_t_b0 && d_wmask[tb])      r_timing_lo[gtw][tb]     <= d_wdata[tb];
						if (we_t_b1 && d_wmask[8 + tb])  r_timing_lo[gtw][8 + tb] <= d_wdata[8 + tb];
						if (we_t_b2 && d_wmask[16 + tb]) r_timing_hi[gtw][tb]     <= d_wdata[16 + tb];
						if (we_t_b3 && d_wmask[24 + tb]) r_timing_hi[gtw][8 + tb] <= d_wdata[24 + tb];
					end
				end
			end
`else
			(* keep = "true" *) wire we_t_l = d_we_cfg_l && (idx_cfg_l == (I_TIMING + gtw)) && !r_enable_l;
			(* keep = "true" *) wire we_t_h = d_we_cfg_h && (idx_cfg_h == (I_TIMING + gtw)) && !r_enable_h;
			always @(posedge clk or posedge rst_high) begin
				if (rst_high) begin
					r_timing_lo[gtw] <= 16'd0;
					r_timing_hi[gtw] <= 16'd0;
				end else begin
					if (we_t_l)
						r_timing_lo[gtw] <= (r_timing_lo[gtw] & ~d_wmask_cfg[15:0])  | wbits_cfg[15:0];
					if (we_t_h)
						r_timing_hi[gtw] <= (r_timing_hi[gtw] & ~d_wmask_cfg[31:16]) | wbits_cfg[31:16];
				end
			end
`endif
		end
	endgenerate
	wire [11:0] idx_bo_unused;
	wire w_quasi = w_timing || (d_we_cfg && (idx_cfg == I_FB_STRIDE || idx_cfg == I_FB_SIZE ||
		idx_cfg == I_PCLK_SEL));
	/* A FORMAT change that keeps ENABLE 1 is refused (the rest of CTRL is taken). */
	wire fmt_bad = w_ctrl && r_enable && ctrl_new[GHCI_DC_CTRL_ENABLE] &&
		ctrl_new[GHCI_DC_CTRL_FORMAT +: 2] != r_format;
	wire quasi_bad = w_quasi && r_enable;
	wire en_fall = w_ctrl && r_enable && !ctrl_new[GHCI_DC_CTRL_ENABLE];
	wire en_eff = r_enable && !en_fall;	/* ENABLE after this cycle */

`ifdef SYNTH_KINTEX7
	wire en_eff_blo, en_eff_bhi, en_eff_nlo, en_eff_nhi, en_eff_ctl;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ebl (.I0(en_eff), .O(en_eff_blo));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ebh (.I0(en_eff), .O(en_eff_bhi));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_enl (.I0(en_eff), .O(en_eff_nlo));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_enh (.I0(en_eff), .O(en_eff_nhi));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ect (.I0(en_eff), .O(en_eff_ctl));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire en_eff_blo, en_eff_bhi, en_eff_nlo, en_eff_nhi, en_eff_ctl;
	assign en_eff_blo = en_eff;
	assign en_eff_bhi = en_eff;
	assign en_eff_nlo = en_eff;
	assign en_eff_nhi = en_eff;
	assign en_eff_ctl = en_eff;
`elsif SYNTH_ASIC
	wire en_eff_c0 = r_enable_c0 && !en_fall;
	wire en_eff_c1 = r_enable_c1 && !en_fall;
	wire en_eff_c2 = r_enable_c2 && !en_fall;
	wire en_eff_c3 = r_enable_c3 && !en_fall;
	wire en_eff_c4 = r_enable_c4 && !en_fall;
	wire en_eff_c5 = r_enable_c5 && !en_fall;
	wire en_eff_c6 = r_enable_c6 && !en_fall;
	wire en_eff_c7 = r_enable_c7 && !en_fall;
	wire en_eff_c8 = r_enable_c8 && !en_fall;
	wire en_eff_c9 = r_enable_c9 && !en_fall;
	wire en_eff_ctl = r_enable_ctl && !en_fall;
	wire en_eff_wq  = r_enable_wq  && !en_fall;
`else
	wire en_eff_blo = en_eff, en_eff_bhi = en_eff, en_eff_nlo = en_eff, en_eff_nhi = en_eff, en_eff_ctl = en_eff;
`endif

	wire w_next = d_we_cfg && idx_cfg == I_FB_NEXT;
	wire [31:0] next_new = (r_fb_next & ~d_wmask_cfg) | wbits_cfg;

	/* The reset's countdown and the vsync count (decoupled 16-bit halves). */
	wire [5:0] reset_dec;
	wire [15:0] frame_inc_lo, frame_inc_hi;
	wire frame_co_lo, frame_lo_c8, frame_hi_c8;
	reg frame_hi_inc_q;
`ifdef SYNTH_ASIC
	(* keep = "true" *) reg frame_hi_inc_q0, frame_hi_inc_q1;
`endif

	am_sub #(.W(6)) s_reset (.a(reset_left), .b(6'd0), .bi(1'b1), .d(reset_dec), .bo(idx_bo_unused[2]));
	am_add #(.W(8)) a_frame_l0 (.a(r_frame_count_lo[7:0]), .b(8'd0), .ci(1'b1), .s(frame_inc_lo[7:0]), .co(frame_lo_c8));
	am_add #(.W(8)) a_frame_l1 (.a(r_frame_count_lo[15:8]), .b(8'd0), .ci(frame_lo_c8), .s(frame_inc_lo[15:8]), .co(frame_co_lo));
	am_add #(.W(8)) a_frame_h0 (.a(r_frame_count_hi[7:0]), .b(8'd0), .ci(1'b1), .s(frame_inc_hi[7:0]), .co(frame_hi_c8));
	am_add #(.W(8)) a_frame_h1 (.a(r_frame_count_hi[15:8]), .b(8'd0), .ci(frame_hi_c8), .s(frame_inc_hi[15:8]), .co(idx_bo_unused[3]));

`ifdef SYNTH_KINTEX7
	wire stg_stride_we_raw = (d_we && idx == I_STG_STRIDE);
	wire stg_stride_we_lo, stg_stride_we_hi;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_ssw_lo (.I0(stg_stride_we_raw), .O(stg_stride_we_lo));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_ssw_hi (.I0(stg_stride_we_raw), .O(stg_stride_we_hi));
	wire fb_nh_we_raw = !(en_fall && pend) && flip_valid_ctl && !(!en_eff_ctl || stg_imm) && stg_pri_meta;
	wire fb_nh_we_lo, fb_nh_we_hi, ns_we_lo, ns_we_hi;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_fbn_lo (.I0(fb_nh_we_raw), .O(fb_nh_we_lo));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_fbn_hi (.I0(fb_nh_we_raw), .O(fb_nh_we_hi));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_ns_lo  (.I0(fb_nh_we_raw), .O(ns_we_lo));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_ns_hi  (.I0(fb_nh_we_raw), .O(ns_we_hi));
`else
	wire stg_stride_we_lo = (d_we && idx == I_STG_STRIDE);
	wire stg_stride_we_hi = stg_stride_we_lo;
	wire fb_nh_we_lo = !(en_fall && pend) && flip_valid_ctl && !(!en_eff_ctl || stg_imm) && stg_pri_meta;
	wire fb_nh_we_hi = fb_nh_we_lo;
	wire ns_we_lo = fb_nh_we_lo, ns_we_hi = fb_nh_we_lo;
`endif
`ifdef SYNTH_KINTEX7
	wire p2_base_we_raw = (d_we_ext_l && idx_ext_l == I_PLANE2_BASE);
	wire p2_base_we_lo0, p2_base_we_lo1;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_p2b0 (.I0(p2_base_we_raw), .O(p2_base_we_lo0));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_p2b1 (.I0(p2_base_we_raw), .O(p2_base_we_lo1));
`else
	wire p2_base_we_lo0 = (d_we_ext_l && idx_ext_l == I_PLANE2_BASE);
	wire p2_base_we_lo1 = p2_base_we_lo0;
`endif

`ifdef SYNTH_KINTEX7
	wire ev_vsync_lo, ev_vsync_hi;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_vsl (.I0(ev_vsync), .O(ev_vsync_lo));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_vsh (.I0(ev_vsync), .O(ev_vsync_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire ev_vsync_lo, ev_vsync_hi;
	assign ev_vsync_lo = ev_vsync;
	assign ev_vsync_hi = ev_vsync;
`else
	wire ev_vsync_lo = ev_vsync;
	wire ev_vsync_hi = ev_vsync;
`endif

	always @(posedge clk or posedge rst_high) begin
		if (rst_high) begin
			r_frame_count_lo <= 16'd0;
			frame_hi_inc_q   <= 1'b0;
`ifdef SYNTH_ASIC
			frame_hi_inc_q0  <= 1'b0;
			frame_hi_inc_q1  <= 1'b0;
		end else begin
			if (do_reset_q_lo0)
				r_frame_count_lo[7:0] <= 8'd0;
			else if (ev_vsync_lo)
				r_frame_count_lo[7:0] <= frame_inc_lo[7:0];
			if (do_reset_q_lo1)
				r_frame_count_lo[15:8] <= 8'd0;
			else if (ev_vsync_lo)
				r_frame_count_lo[15:8] <= frame_inc_lo[15:8];
			if (do_reset_q_lo0) begin
				frame_hi_inc_q  <= 1'b0;
				frame_hi_inc_q0 <= 1'b0;
				frame_hi_inc_q1 <= 1'b0;
			end else begin
				frame_hi_inc_q  <= ev_vsync_lo && (&r_frame_count_lo);
				frame_hi_inc_q0 <= ev_vsync_lo && (&r_frame_count_lo);
				frame_hi_inc_q1 <= ev_vsync_lo && (&r_frame_count_lo);
			end
		end
`else
		end else if (do_reset_q) begin
			r_frame_count_lo <= 16'd0;
			frame_hi_inc_q   <= 1'b0;
		end else begin
			if (ev_vsync_lo)
				r_frame_count_lo <= frame_inc_lo;
			frame_hi_inc_q <= ev_vsync_lo && (&r_frame_count_lo);
		end
`endif
	end

	always @(posedge clk or posedge rst_high) begin
		if (rst_high)
			r_frame_count_hi <= 16'd0;
`ifdef SYNTH_ASIC
		else begin
			if (do_reset_q_hi0)
				r_frame_count_hi[7:0] <= 8'd0;
			else if (frame_hi_inc_q0)
				r_frame_count_hi[7:0] <= frame_inc_hi[7:0];
			if (do_reset_q_hi1)
				r_frame_count_hi[15:8] <= 8'd0;
			else if (frame_hi_inc_q1)
				r_frame_count_hi[15:8] <= frame_inc_hi[15:8];
		end
`else
		else if (do_reset_q)
			r_frame_count_hi <= 16'd0;
		else if (frame_hi_inc_q)
			r_frame_count_hi <= frame_inc_hi;
`endif
	end
	wire w_status = d_we && idx == I_STATUS;
	wire [3:0] st_clear = w_status ? {wbits[GHCI_DC_ST_BAD_WRITE], wbits[GHCI_DC_ST_RECORD_ERROR],
		wbits[GHCI_DC_ST_READ_ERROR], wbits[GHCI_DC_ST_UNDERFLOW]} : 4'd0;
	wire bad_now = dc_err[1] || fmt_bad || quasi_bad;
	wire err_now = ev_underflow || rd_err || dc_err[0] || bad_now;
	wire ev_hotplug_pulse = connected ^ connected_q;
	wire [5:0] disp_ev = {
		err_now,
		ev_underflow,
		ev_hotplug_q,
		1'b0,
		taken && !taken_cancel,
		ev_vsync && r_enable
	};

	integer k;
	wire vsync_pend = ev_vsync_hi && pend;
`ifdef SYNTH_KINTEX7
	wire vsync_pend_lo0, vsync_pend_lo1, vsync_pend_hi0, vsync_pend_hi1;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_vpl0 (.I0(vsync_pend), .O(vsync_pend_lo0));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_vpl1 (.I0(vsync_pend), .O(vsync_pend_lo1));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_vph0 (.I0(vsync_pend), .O(vsync_pend_hi0));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_vph1 (.I0(vsync_pend), .O(vsync_pend_hi1));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire vsync_pend_lo0, vsync_pend_lo1, vsync_pend_hi0, vsync_pend_hi1;
	assign vsync_pend_lo0 = vsync_pend;
	assign vsync_pend_lo1 = vsync_pend;
	assign vsync_pend_hi0 = vsync_pend;
	assign vsync_pend_hi1 = vsync_pend;
`elsif SYNTH_ASIC
	wire vsync_pend_c0 = ev_vsync_hi && pend_c0;
	wire vsync_pend_c1 = ev_vsync_hi && pend_c1;
	wire vsync_pend_c2 = ev_vsync_hi && pend;
	wire w_next_hit = d_we && (d_idx == I_FB_NEXT);
	(* keep = "true" *) reg w_next_q0, w_next_q1, w_next_q2;
	(* keep = "true" *) reg w_next_bq0, w_next_bq1, w_next_bq2;
	reg [31:0] w_next_wdata_q, w_next_wmask_q;
	wire [31:0] fb_next_eff = {
		w_next_q2 ? ((r_fb_next_hi[15:6] & ~w_next_wmask_q[31:22]) | (w_next_wdata_q[31:22] & w_next_wmask_q[31:22])) : r_fb_next_hi[15:6],
		w_next_q1 ? ((r_fb_next_hi[5:0]  & ~w_next_wmask_q[21:16]) | (w_next_wdata_q[21:16] & w_next_wmask_q[21:16])) : r_fb_next_hi[5:0],
		w_next_q1 ? ((r_fb_next_lo[15:11] & ~w_next_wmask_q[15:11]) | (w_next_wdata_q[15:11] & w_next_wmask_q[15:11])) : r_fb_next_lo[15:11],
		w_next_q0 ? ((r_fb_next_lo[10:0] & ~w_next_wmask_q[10:0])  | (w_next_wdata_q[10:0]  & w_next_wmask_q[10:0]))  : r_fb_next_lo[10:0]
	};
`else
	wire vsync_pend_lo0 = vsync_pend;
	wire vsync_pend_lo1 = vsync_pend;
	wire vsync_pend_hi0 = vsync_pend;
	wire vsync_pend_hi1 = vsync_pend;
`endif

	always @(posedge clk or posedge rst_high) begin
		if (rst_high) begin
			r_fb_base_lo <= 16'd0;
			r_fb_base_hi <= 16'd0;
			r_fb_next_lo <= 16'd0;
			r_fb_next_hi <= 16'd0;
`ifdef SYNTH_ASIC
			w_next_q0      <= 1'b0; w_next_q1 <= 1'b0; w_next_q2 <= 1'b0;
			w_next_bq0     <= 1'b0; w_next_bq1 <= 1'b0; w_next_bq2 <= 1'b0;
			w_next_wdata_q <= 32'd0;
			w_next_wmask_q <= 32'd0;
		end else begin
			w_next_q0      <= w_next_hit && !(flip_valid && en_eff_wq);
			w_next_q1      <= w_next_hit && !(flip_valid && en_eff_wq);
			w_next_q2      <= w_next_hit && !(flip_valid && en_eff_wq);
			w_next_bq0     <= w_next_hit && !en_eff_wq && !flip_valid;
			w_next_bq1     <= w_next_hit && !en_eff_wq && !flip_valid;
			w_next_bq2     <= w_next_hit && !en_eff_wq && !flip_valid;
			w_next_wdata_q <= d_wdata;
			w_next_wmask_q <= d_wmask;

			if (vsync_pend_c0) r_fb_base_lo[6:0] <= fb_next_eff[6:0];
			else if (flip_valid && (!en_eff_c0 || stg_imm)) r_fb_base_lo[6:0] <= flip_base[6:0];
			else if (w_next_bq0) r_fb_base_lo[6:0] <= (r_fb_base_lo[6:0] & ~w_next_wmask_q[6:0]) | (w_next_wdata_q[6:0] & w_next_wmask_q[6:0]);

			if (vsync_pend_c0) r_fb_base_lo[7] <= fb_next_eff[7];
			else if (flip_valid && (!en_eff_c1 || stg_imm)) r_fb_base_lo[7] <= flip_base[7];
			else if (w_next_bq0) r_fb_base_lo[7] <= (r_fb_base_lo[7] & ~w_next_wmask_q[7]) | (w_next_wdata_q[7] & w_next_wmask_q[7]);

			if (vsync_pend_c0) r_fb_base_lo[11:8] <= fb_next_eff[11:8];
			else if (flip_valid && (!en_eff_c1 || stg_imm)) r_fb_base_lo[11:8] <= flip_base[11:8];
			else if (w_next_bq0) r_fb_base_lo[11:8] <= (r_fb_base_lo[11:8] & ~w_next_wmask_q[11:8]) | (w_next_wdata_q[11:8] & w_next_wmask_q[11:8]);

			if (vsync_pend_c1) r_fb_base_lo[13:12] <= fb_next_eff[13:12];
			else if (flip_valid && (!en_eff_c1 || stg_imm)) r_fb_base_lo[13:12] <= flip_base[13:12];
			else if (w_next_bq1) r_fb_base_lo[13:12] <= (r_fb_base_lo[13:12] & ~w_next_wmask_q[13:12]) | (w_next_wdata_q[13:12] & w_next_wmask_q[13:12]);

			if (vsync_pend_c1) r_fb_base_lo[15:14] <= fb_next_eff[15:14];
			else if (flip_valid && (!en_eff_c2 || stg_imm)) r_fb_base_lo[15:14] <= flip_base[15:14];
			else if (w_next_bq1) r_fb_base_lo[15:14] <= (r_fb_base_lo[15:14] & ~w_next_wmask_q[15:14]) | (w_next_wdata_q[15:14] & w_next_wmask_q[15:14]);

			if (vsync_pend_c1) r_fb_base_hi[4:0] <= fb_next_eff[20:16];
			else if (flip_valid && (!en_eff_c2 || stg_imm)) r_fb_base_hi[4:0] <= flip_base[20:16];
			else if (w_next_bq1) r_fb_base_hi[4:0] <= (r_fb_base_hi[4:0] & ~w_next_wmask_q[20:16]) | (w_next_wdata_q[20:16] & w_next_wmask_q[20:16]);

			if (vsync_pend_c1) r_fb_base_hi[7:5] <= fb_next_eff[23:21];
			else if (flip_valid && (!en_eff_c3 || stg_imm)) r_fb_base_hi[7:5] <= flip_base[23:21];
			else if (w_next_bq2) r_fb_base_hi[7:5] <= (r_fb_base_hi[7:5] & ~w_next_wmask_q[23:21]) | (w_next_wdata_q[23:21] & w_next_wmask_q[23:21]);

			if (vsync_pend_c2) r_fb_base_hi[10:8] <= fb_next_eff[26:24];
			else if (flip_valid && (!en_eff_c3 || stg_imm)) r_fb_base_hi[10:8] <= flip_base[26:24];
			else if (w_next_bq2) r_fb_base_hi[10:8] <= (r_fb_base_hi[10:8] & ~w_next_wmask_q[26:24]) | (w_next_wdata_q[26:24] & w_next_wmask_q[26:24]);

			if (vsync_pend_c2) r_fb_base_hi[15:11] <= fb_next_eff[31:27];
			else if (flip_valid && (!en_eff_c4 || stg_imm)) r_fb_base_hi[15:11] <= flip_base[31:27];
			else if (w_next_bq2) r_fb_base_hi[15:11] <= (r_fb_base_hi[15:11] & ~w_next_wmask_q[31:27]) | (w_next_wdata_q[31:27] & w_next_wmask_q[31:27]);

			if (flip_valid && en_eff_c5 && !stg_imm) r_fb_next_lo[6:0] <= flip_base[6:0];
			else if (w_next_q0) r_fb_next_lo[6:0] <= (r_fb_next_lo[6:0] & ~w_next_wmask_q[6:0]) | (w_next_wdata_q[6:0] & w_next_wmask_q[6:0]);

			if (flip_valid && en_eff_c6 && !stg_imm) r_fb_next_lo[10:7] <= flip_base[10:7];
			else if (w_next_q0) r_fb_next_lo[10:7] <= (r_fb_next_lo[10:7] & ~w_next_wmask_q[10:7]) | (w_next_wdata_q[10:7] & w_next_wmask_q[10:7]);

			if (flip_valid && en_eff_c6 && !stg_imm) r_fb_next_lo[12:11] <= flip_base[12:11];
			else if (w_next_q1) r_fb_next_lo[12:11] <= (r_fb_next_lo[12:11] & ~w_next_wmask_q[12:11]) | (w_next_wdata_q[12:11] & w_next_wmask_q[12:11]);

			if (flip_valid && en_eff_c7 && !stg_imm) r_fb_next_lo[15:13] <= flip_base[15:13];
			else if (w_next_q1) r_fb_next_lo[15:13] <= (r_fb_next_lo[15:13] & ~w_next_wmask_q[15:13]) | (w_next_wdata_q[15:13] & w_next_wmask_q[15:13]);

			if (flip_valid && en_eff_c7 && !stg_imm) r_fb_next_hi[2:0] <= flip_base[18:16];
			else if (w_next_q1) r_fb_next_hi[2:0] <= (r_fb_next_hi[2:0] & ~w_next_wmask_q[18:16]) | (w_next_wdata_q[18:16] & w_next_wmask_q[18:16]);

			if (flip_valid && en_eff_c8 && !stg_imm) r_fb_next_hi[5:3] <= flip_base[21:19];
			else if (w_next_q1) r_fb_next_hi[5:3] <= (r_fb_next_hi[5:3] & ~w_next_wmask_q[21:19]) | (w_next_wdata_q[21:19] & w_next_wmask_q[21:19]);

			if (flip_valid && en_eff_c8 && !stg_imm) r_fb_next_hi[8:6] <= flip_base[24:22];
			else if (w_next_q2) r_fb_next_hi[8:6] <= (r_fb_next_hi[8:6] & ~w_next_wmask_q[24:22]) | (w_next_wdata_q[24:22] & w_next_wmask_q[24:22]);

			if (flip_valid && en_eff_c9 && !stg_imm) r_fb_next_hi[15:9] <= flip_base[31:25];
			else if (w_next_q2) r_fb_next_hi[15:9] <= (r_fb_next_hi[15:9] & ~w_next_wmask_q[31:25]) | (w_next_wdata_q[31:25] & w_next_wmask_q[31:25]);
		end
`else
		end else begin
			if (vsync_pend_lo0)
				r_fb_base_lo[7:0] <= r_fb_next_lo[7:0];
			else if (flip_valid_b0 && (!en_eff_blo || stg_imm))
				r_fb_base_lo[7:0] <= flip_base[7:0];
			else if (w_next_bl && !en_eff_blo)
				r_fb_base_lo[7:0] <= next_new[7:0];

			if (vsync_pend_lo1)
				r_fb_base_lo[15:8] <= r_fb_next_lo[15:8];
			else if (flip_valid_b0 && (!en_eff_blo || stg_imm))
				r_fb_base_lo[15:8] <= flip_base[15:8];
			else if (w_next_bl && !en_eff_blo)
				r_fb_base_lo[15:8] <= next_new[15:8];

			if (vsync_pend_hi0)
				r_fb_base_hi[7:0] <= r_fb_next_hi[7:0];
			else if (flip_valid_b1 && (!en_eff_bhi || stg_imm))
				r_fb_base_hi[7:0] <= flip_base[23:16];
			else if (w_next_bh && !en_eff_bhi)
				r_fb_base_hi[7:0] <= next_new[23:16];

			if (vsync_pend_hi1)
				r_fb_base_hi[15:8] <= r_fb_next_hi[15:8];
			else if (flip_valid_b1 && (!en_eff_bhi || stg_imm))
				r_fb_base_hi[15:8] <= flip_base[31:24];
			else if (w_next_bh && !en_eff_bhi)
				r_fb_base_hi[15:8] <= next_new[31:24];

			if (flip_valid_n0 && en_eff_nlo && !stg_imm)
				r_fb_next_lo <= flip_base[15:0];
			else if (w_next_nl)
				r_fb_next_lo <= next_new[15:0];

			if (flip_valid_n1 && en_eff_nhi && !stg_imm)
				r_fb_next_hi <= flip_base[31:16];
			else if (w_next_nh)
				r_fb_next_hi <= next_new[31:16];
		end
`endif
	end

	always @(posedge clk or posedge rst_high) begin
		if (rst_high) begin
			taken <= 1'b0;
			taken_cancel <= 1'b0;
`ifndef SYNTH_ASIC
			ev_error <= 1'b0;
`endif
			r_enable <= 1'b0;
`ifdef SYNTH_ASIC
			pend_c0 <= 1'b0; pend_c1 <= 1'b0;
`endif
			r_test <= 1'b0;
			r_blank <= 1'b0;
			r_output <= 1'b0;
			r_format <= 2'd0;
			r_fb_base_hi32 <= 32'd0;
			r_fb_next_hi32 <= 32'd0;
			r_next_stride <= 32'd0;
			r_next_fmt <= 2'd0;
			r_next_has_meta <= 1'b0;
			r_next_has_meta_lo <= 1'b0;
			r_next_has_meta_hi <= 1'b0;
			r_next_has_meta_fb <= 1'b0;
			r_stg_base_hi <= 32'd0;
			r_stg_stride <= 32'd0;
			r_stg_meta <= 5'd0;
			r_stg_meta_slo <= 2'd0;
			r_stg_meta_shi <= 2'd0;
`ifndef SYNTH_ASIC
			r_stride_lo <= 16'd0; r_stride_hi <= 16'd0;
			r_size_lo <= 16'd0; r_size_hi <= 16'd0;

			r_pclk_sel <= 4'd0;
`endif
`ifndef SYNTH_ASIC
			st_underflow <= 1'b0;
			st_rd_err <= 1'b0;
			st_rec_err <= 1'b0;
			st_bad <= 1'b0;
`endif
			pend <= 1'b0;
			pend_cp <= 1'b0;
`ifndef SYNTH_ASIC
			err_frame <= 1'b0;
			reset_left <= 6'd0;
`endif
			r_hdr_en <= 1'b0;
			r_vrr_en <= 1'b0;
			r_plane2_en <= 1'b0;
`ifndef SYNTH_ASIC
			r_plane2_base_lo <= 16'd0; r_plane2_base_hi <= 16'd0;
			r_plane2_pos_lo <= 16'd0; r_plane2_pos_hi <= 16'd0;
			r_plane2_size_lo <= 16'd0; r_plane2_size_hi <= 16'd0;
			r_plane2_ctrl_lo <= 16'd0; r_plane2_ctrl_hi <= 16'd0;
			r_plane2_colorkey_lo <= 16'd0; r_plane2_colorkey_hi <= 16'd0;
			r_vrr_ctrl_lo <= 16'd0; r_vrr_ctrl_hi <= 16'd0;
			r_hdr_ctrl_lo <= 16'd0; r_hdr_ctrl_hi <= 16'd0;
`endif
			r_flip_ready <= 1'b0;
`ifndef SYNTH_ASIC
			disp_irq_status <= 6'd0;
			disp_irq_enable <= 6'd0;
			connected_q <= 1'b1;
			ev_hotplug_q <= 1'b0;
`endif
		end else if (do_reset) begin
			taken <= 1'b0;
			taken_cancel <= 1'b0;
			r_enable <= 1'b0;
`ifndef SYNTH_ASIC
			ev_error <= 1'b0;
			st_underflow <= 1'b0;
			st_rd_err <= 1'b0;
			st_rec_err <= 1'b0;
			st_bad <= 1'b0;
			err_frame <= 1'b0;
			reset_left <= RESET_CYCLES;
			disp_irq_status <= 6'd0;
`endif
			pend <= 1'b0;
			r_next_has_meta <= 1'b0;
			r_next_has_meta_lo <= 1'b0;
			r_next_has_meta_hi <= 1'b0;
			r_next_has_meta_fb <= 1'b0;
			if (pend && pend_cp) begin
				taken <= 1'b1;
				taken_cancel <= 1'b1;
			end
		end else begin
			taken <= 1'b0;
			taken_cancel <= 1'b0;
`ifndef SYNTH_ASIC
			ev_error <= 1'b0;
			if (reset_left != 6'd0)
				reset_left <= reset_dec;
			/* The sticky status and DISP_ERROR. */
			st_underflow <= (st_underflow && !st_clear[0]) || ev_underflow;
			st_rd_err <= (st_rd_err && !st_clear[1]) || rd_err;
			st_rec_err <= (st_rec_err && !st_clear[2]) || dc_err[0];
			st_bad <= (st_bad && !st_clear[3]) || bad_now;
			if (err_now && !err_frame) begin
				ev_error <= 1'b1;
				err_frame <= r_enable;
			end else if (ev_vsync || !r_enable) begin
				err_frame <= 1'b0;
			end
			connected_q <= connected;
			ev_hotplug_q <= ev_hotplug_pulse;
			disp_irq_status <= (disp_irq_status & ~(d_we && idx == I_DC_IRQ_STATUS ? wbits[5:0] : 6'd0)) | disp_ev;
			if (d_we && idx == I_DC_IRQ_ENABLE)
				disp_irq_enable <= (disp_irq_enable & ~d_wmask[5:0]) | wbits[5:0];
`endif
			/* Staging registers for 64-bit flip attributes. */
			if (d_we && idx == I_STG_BASE_HI)
				r_stg_base_hi <= (r_stg_base_hi & ~d_wmask_b0) | wbits_ctl;
			if (stg_stride_we_lo)
				r_stg_stride[15:0] <= (r_stg_stride[15:0] & ~d_wmask_b0[15:0]) | wbits_ctl[15:0];
			if (stg_stride_we_hi)
				r_stg_stride[31:16] <= (r_stg_stride[31:16] & ~d_wmask_b0[31:16]) | wbits_ctl[31:16];
			if (d_we && idx == I_STG_META) begin
				r_stg_meta <= (r_stg_meta & ~d_wmask_b0[4:0]) | wbits_ctl[4:0];
				r_stg_meta_slo <= (r_stg_meta_slo & ~d_wmask_b0[3:2]) | wbits_ctl[3:2];
				r_stg_meta_shi <= (r_stg_meta_shi & ~d_wmask_b0[3:2]) | wbits_ctl[3:2];
			end
			/* Plane 0. */
			if (en_fall && pend) begin
				pend <= 1'b0;
				r_next_has_meta <= 1'b0;
			r_next_has_meta_lo <= 1'b0;
			r_next_has_meta_hi <= 1'b0;
			r_next_has_meta_fb <= 1'b0;
`ifdef SYNTH_ASIC
				pend_c0 <= 1'b0; pend_c1 <= 1'b0;
`endif
				if (pend_cp) begin
					taken <= 1'b1;
					taken_cancel <= 1'b1;
				end
			end else if (flip_valid_ctl) begin
				if (!en_eff_ctl || stg_imm) begin
					taken <= 1'b1;
					pend <= 1'b0;
					r_next_has_meta <= 1'b0;
			r_next_has_meta_lo <= 1'b0;
			r_next_has_meta_hi <= 1'b0;
			r_next_has_meta_fb <= 1'b0;
`ifdef SYNTH_ASIC
					pend_c0 <= 1'b0; pend_c1 <= 1'b0;
`endif
					if (stg_pri_meta) begin
						r_fb_base_hi32 <= r_stg_base_hi;
						r_format <= r_stg_meta[1:0];
					end
				end else begin
					pend <= 1'b1;
`ifdef SYNTH_ASIC
					pend_c0 <= 1'b1; pend_c1 <= 1'b1;
`endif
					pend_cp <= 1'b1;
					pend_cp_lo <= 1'b1;
					pend_cp_hi <= 1'b1;
					if (stg_pri_meta) begin
						r_next_fmt <= r_stg_meta[1:0];
						r_next_has_meta_lo <= 1'b1;
						r_next_has_meta_hi <= 1'b1;
						r_next_has_meta_fb <= 1'b1;
						r_next_has_meta <= 1'b1;
					end else begin
						r_next_has_meta <= 1'b0;
			r_next_has_meta_lo <= 1'b0;
			r_next_has_meta_hi <= 1'b0;
			r_next_has_meta_fb <= 1'b0;
					end
				end
			end else if (w_next_ctl) begin
				r_next_has_meta <= 1'b0;
			r_next_has_meta_lo <= 1'b0;
			r_next_has_meta_hi <= 1'b0;
			r_next_has_meta_fb <= 1'b0;
				if (pend && pend_cp) begin
					taken <= 1'b1;
					taken_cancel <= 1'b1;
				end
				if (!en_eff_ctl) begin
					pend <= 1'b0;
`ifdef SYNTH_ASIC
					pend_c0 <= 1'b0; pend_c1 <= 1'b0;
`endif
				end else begin
					pend <= 1'b1;
`ifdef SYNTH_ASIC
					pend_c0 <= 1'b1; pend_c1 <= 1'b1;
`endif
					pend_cp <= 1'b0;
					pend_cp_lo <= 1'b0;
					pend_cp_hi <= 1'b0;
				end
			end else if (ev_vsync && pend) begin
				pend <= 1'b0;
`ifdef SYNTH_ASIC
				pend_c0 <= 1'b0; pend_c1 <= 1'b0;
`endif
				if (pend_cp) begin
					taken <= 1'b1;
					if (r_next_has_meta_fb) begin
						r_fb_base_hi32 <= r_fb_next_hi32;
						r_format <= r_next_fmt;
						r_next_has_meta <= 1'b0;
			r_next_has_meta_lo <= 1'b0;
			r_next_has_meta_hi <= 1'b0;
			r_next_has_meta_fb <= 1'b0;
					end
				end
			end
`ifdef SYNTH_ASIC
			if (do_reset_q_dc) begin
				pend_c0 <= 1'b0; pend_c1 <= 1'b0;
			end
`endif

			r_flip_ready <= (d_we && idx == I_FLIP_READY && wbits[0]) || flip_valid_ctl || w_next_ctl;
			if (w_ctrl) begin
`ifndef SYNTH_ASIC
				/* ENABLE rising clears the sticky underflow. */
				if (ctrl_new[GHCI_DC_CTRL_ENABLE] && !r_enable)
					st_underflow <= 1'b0;
`endif
				r_enable <= ctrl_new[GHCI_DC_CTRL_ENABLE];
				r_test <= ctrl_new[GHCI_DC_CTRL_TEST_PATTERN];
				r_blank <= ctrl_new[10];
				if (!fmt_bad)
					r_format <= ctrl_new[GHCI_DC_CTRL_FORMAT +: 2];
				r_output <= ctrl_new[GHCI_DC_CTRL_OUTPUT];
				r_hdr_en <= ctrl_new[ATG_DC_CTRL_HDR];
				r_vrr_en <= ctrl_new[ATG_DC_CTRL_VRR];
				r_plane2_en <= ctrl_new[ATG_DC_CTRL_PLANE2];
			end
`ifndef SYNTH_ASIC
			if (p2_base_we_lo0)
				r_plane2_base_lo[7:0] <= (r_plane2_base_lo[7:0] & ~d_wmask_ext[7:0]) | wbits_ext[7:0];
			if (p2_base_we_lo1)
				r_plane2_base_lo[15:8] <= (r_plane2_base_lo[15:8] & ~d_wmask_ext[15:8]) | wbits_ext[15:8];
			if (d_we_ext_h && idx_ext_h == I_PLANE2_BASE)
				r_plane2_base_hi <= (r_plane2_base_hi & ~d_wmask_ext[31:16]) | wbits_ext[31:16];

			if (d_we_ext_l && idx_ext_l == I_PLANE2_POS)
				r_plane2_pos_lo <= (r_plane2_pos_lo & ~d_wmask_ext[15:0])  | wbits_ext[15:0];
			if (d_we_ext_h && idx_ext_h == I_PLANE2_POS)
				r_plane2_pos_hi <= (r_plane2_pos_hi & ~d_wmask_ext[31:16]) | wbits_ext[31:16];

			if (d_we_ext_l && idx_ext_l == I_PLANE2_SIZE)
				r_plane2_size_lo <= (r_plane2_size_lo & ~d_wmask_ext[15:0])  | wbits_ext[15:0];
			if (d_we_ext_h && idx_ext_h == I_PLANE2_SIZE)
				r_plane2_size_hi <= (r_plane2_size_hi & ~d_wmask_ext[31:16]) | wbits_ext[31:16];

			if (d_we_ext_l && idx_ext_l == I_PLANE2_CTRL)
				r_plane2_ctrl_lo <= (r_plane2_ctrl_lo & ~d_wmask_ext[15:0])  | wbits_ext[15:0];
			if (d_we_ext_h && idx_ext_h == I_PLANE2_CTRL)
				r_plane2_ctrl_hi <= (r_plane2_ctrl_hi & ~d_wmask_ext[31:16]) | wbits_ext[31:16];

			if (d_we_ext_l && idx_ext_l == I_PLANE2_COLORKEY)
				r_plane2_colorkey_lo <= (r_plane2_colorkey_lo & ~d_wmask_ext[15:0])  | wbits_ext[15:0];
			if (d_we_ext_h && idx_ext_h == I_PLANE2_COLORKEY)
				r_plane2_colorkey_hi <= (r_plane2_colorkey_hi & ~d_wmask_ext[31:16]) | wbits_ext[31:16];

			if (d_we_ext_l && idx_ext_l == I_VRR_CTRL)
				r_vrr_ctrl_lo <= (r_vrr_ctrl_lo & ~d_wmask_ext[15:0])  | wbits_ext[15:0];
			if (d_we_ext_h && idx_ext_h == I_VRR_CTRL)
				r_vrr_ctrl_hi <= (r_vrr_ctrl_hi & ~d_wmask_ext[31:16]) | wbits_ext[31:16];

			if (d_we_ext_l && idx_ext_l == I_HDR_CTRL)
				r_hdr_ctrl_lo <= (r_hdr_ctrl_lo & ~d_wmask_ext[15:0])  | wbits_ext[15:0];
			if (d_we_ext_h && idx_ext_h == I_HDR_CTRL)
				r_hdr_ctrl_hi <= (r_hdr_ctrl_hi & ~d_wmask_ext[31:16]) | wbits_ext[31:16];

			if (ns_we_lo)
				r_next_stride[15:0] <= r_stg_stride[15:0];
			if (ns_we_hi)
				r_next_stride[31:16] <= r_stg_stride[31:16];
			if (fb_nh_we_lo)
				r_fb_next_hi32[15:0] <= r_stg_base_hi[15:0];
			if (fb_nh_we_hi)
				r_fb_next_hi32[31:16] <= r_stg_base_hi[31:16];

			if (flip_valid_ctl && (!en_eff_ctl || r_stg_meta_slo[1]) && r_stg_meta_slo[0])
				r_stride_lo <= r_stg_stride[15:0];
			else if (!en_fall && ev_vsync && pend && pend_cp_lo && r_next_has_meta_lo)
				r_stride_lo <= r_next_stride[15:0];
			else if (!r_enable_l && d_we_cfg_l && idx_cfg_l == I_FB_STRIDE)
				r_stride_lo <= (r_stride_lo & ~d_wmask_cfg[15:0]) | wbits_cfg[15:0];

			if (flip_valid_ctl && (!en_eff_ctl || r_stg_meta_shi[1]) && r_stg_meta_shi[0])
				r_stride_hi <= r_stg_stride[31:16];
			else if (!en_fall && ev_vsync && pend && pend_cp_hi && r_next_has_meta_hi)
				r_stride_hi <= r_next_stride[31:16];
			else if (!r_enable_h && d_we_cfg_h && idx_cfg_h == I_FB_STRIDE)
				r_stride_hi <= (r_stride_hi & ~d_wmask_cfg[31:16]) | wbits_cfg[31:16];
			if (!r_enable_l) begin
				if (d_we_cfg_l && idx_cfg_l == I_FB_SIZE)
					r_size_lo <= (r_size_lo & ~d_wmask_cfg[15:0])  | wbits_cfg[15:0];
				if (d_we_cfg && idx_cfg == I_PCLK_SEL)
					r_pclk_sel <= (r_pclk_sel & ~d_wmask_cfg[3:0]) | wbits_cfg[3:0];
			end
			if (!r_enable_h) begin
				if (d_we_cfg_h && idx_cfg_h == I_FB_SIZE)
					r_size_hi <= (r_size_hi & ~d_wmask_cfg[31:16]) | wbits_cfg[31:16];
			end
`endif
		end
	end

`ifdef SYNTH_ASIC
	wire en_rise_clr = w_ctrl && ctrl_new[GHCI_DC_CTRL_ENABLE] && !r_enable;
	always @(posedge clk or posedge rst_high) begin
		if (rst_high) begin
			ev_error        <= 1'b0;
			st_underflow    <= 1'b0;
			st_rd_err       <= 1'b0;
			st_rec_err      <= 1'b0;
			st_bad          <= 1'b0;
			err_frame       <= 1'b0;
			reset_left      <= 6'd0;
			disp_irq_status <= 6'd0;
			disp_irq_enable <= 6'd0;
			connected_q     <= 1'b1;
			ev_hotplug_q    <= 1'b0;
		end else begin
			ev_error <= 1'b0;
			if (do_reset_q_dc)
				reset_left <= RESET_CYCLES - 6'd1;
			else if (reset_left != 6'd0)
				reset_left <= reset_dec;
			if (do_reset_q_st) begin
				st_underflow    <= 1'b0;
				st_rd_err       <= 1'b0;
				st_rec_err      <= 1'b0;
				st_bad          <= 1'b0;
				err_frame       <= 1'b0;
				disp_irq_status <= 6'd0;
			end else begin
				st_underflow <= !en_rise_clr && ((st_underflow && !st_clear[0]) || ev_underflow);
				st_rd_err    <= (st_rd_err && !st_clear[1]) || rd_err;
				st_rec_err   <= (st_rec_err && !st_clear[2]) || dc_err[0];
				st_bad       <= (st_bad && !st_clear[3]) || bad_now;
				if (err_now && !err_frame) begin
					ev_error  <= 1'b1;
					err_frame <= r_enable;
				end else if (ev_vsync || !r_enable) begin
					err_frame <= 1'b0;
				end
				disp_irq_status <= (disp_irq_status & ~(d_we && idx == I_DC_IRQ_STATUS ? wbits[5:0] : 6'd0)) | disp_ev;
			end
			connected_q  <= connected;
			ev_hotplug_q <= ev_hotplug_pulse;
			if (d_we && idx == I_DC_IRQ_ENABLE) begin
				for (k = 0; k < 6; k = k + 1)
					if (d_wmask[k]) disp_irq_enable[k] <= d_wdata[k];
			end
		end
	end
`endif

`ifdef SYNTH_ASIC
	/* Separate ASIC configuration write block (no do_reset fanout, <=8-FF byte-lane enables). */
	/* Register pipeline for extended PLANE2/VRR/HDR config (keeps d_we/d_wmask fanout <= 16). */
	reg        d_we_p2_q;
	reg [2:0]  d_idx_p2_q;
	reg [31:0] d_wdata_p2_q, d_wmask_p2_q;
	wire [31:0] wbits_p2_q = d_wdata_p2_q & d_wmask_p2_q;
	wire wm_p2_b0 = |d_wmask_p2_q[7:0];
	wire wm_p2_b1 = |d_wmask_p2_q[15:8];
	wire wm_p2_b2 = |d_wmask_p2_q[23:16];
	wire wm_p2_b3 = |d_wmask_p2_q[31:24];
	wire [31:0] wbits_cfg_a = d_wdata & d_wmask;
	wire r_en_next_rep  = (do_reset || do_reset_q_en) ? 1'b0 : (w_ctrl ? ctrl_new[GHCI_DC_CTRL_ENABLE] : r_enable);
	wire r_en_next_cfg  = do_reset_q_en ? 1'b0 : (w_ctrl ? ctrl_new[GHCI_DC_CTRL_ENABLE] : r_enable);
	always @(posedge clk or posedge rst_high) begin
		if (rst_high) begin
			r_enable_c0  <= 1'b0; r_enable_c1  <= 1'b0; r_enable_c2  <= 1'b0; r_enable_c3  <= 1'b0;
			r_enable_c4  <= 1'b0; r_enable_c5  <= 1'b0; r_enable_c6  <= 1'b0; r_enable_c7  <= 1'b0;
			r_enable_c8  <= 1'b0; r_enable_c9  <= 1'b0;
			r_enable_rd  <= 1'b0; r_enable_ctl <= 1'b0; r_enable_wq  <= 1'b0;
			enable_cur   <= 1'b0; enable_dma   <= 1'b0;
		end else begin
			r_enable_c0  <= r_en_next_cfg;
			r_enable_c1  <= r_en_next_cfg;
			r_enable_c2  <= r_en_next_cfg;
			r_enable_c3  <= r_en_next_cfg;
			r_enable_c4  <= r_en_next_cfg;
			r_enable_c5  <= r_en_next_cfg;
			r_enable_c6  <= r_en_next_cfg;
			r_enable_c7  <= r_en_next_cfg;
			r_enable_c8  <= r_en_next_cfg;
			r_enable_c9  <= r_en_next_cfg;
			r_enable_rd  <= r_en_next_cfg;
			r_enable_ctl <= r_en_next_rep;
			r_enable_wq  <= r_en_next_cfg;
			enable_cur   <= r_en_next_rep;
			enable_dma   <= r_en_next_rep && !r_blank;
		end
	end
	always @(posedge clk or posedge rst_high) begin
		if (rst_high) begin
			d_we_p2_q            <= 1'b0;
			d_idx_p2_q           <= 3'd0;
			d_wdata_p2_q         <= 32'd0;
			d_wmask_p2_q         <= 32'd0;
			r_stride_lo          <= 16'd0;
			r_stride_hi          <= 16'd0;
			r_size_lo            <= 16'd0;
			r_size_hi            <= 16'd0;
			r_pclk_sel           <= 4'd0;
			r_plane2_base_lo     <= 16'd0;
			r_plane2_base_hi     <= 16'd0;
			r_plane2_pos_lo      <= 16'd0;
			r_plane2_pos_hi      <= 16'd0;
			r_plane2_size_lo     <= 16'd0;
			r_plane2_size_hi     <= 16'd0;
			r_plane2_ctrl_lo     <= 16'd0;
			r_plane2_ctrl_hi     <= 16'd0;
			r_plane2_colorkey_lo <= 16'd0;
			r_plane2_colorkey_hi <= 16'd0;
			r_vrr_ctrl_lo        <= 16'd0;
			r_vrr_ctrl_hi        <= 16'd0;
			r_hdr_ctrl_lo        <= 16'd0;
			r_hdr_ctrl_hi        <= 16'd0;
		end else begin
			d_we_p2_q    <= d_we && (d_idx[5:3] == 3'b110) && (d_idx[2:0] != 3'd7);
			d_idx_p2_q   <= d_idx[2:0];
			d_wdata_p2_q <= d_wdata;
			d_wmask_p2_q <= d_wmask;
			if (d_we_p2_q && d_idx_p2_q == I_PLANE2_BASE[2:0]) begin
				if (wm_p2_b0) r_plane2_base_lo[7:0]  <= (r_plane2_base_lo[7:0]  & ~d_wmask_p2_q[7:0])   | wbits_p2_q[7:0];
				if (wm_p2_b1) r_plane2_base_lo[15:8] <= (r_plane2_base_lo[15:8] & ~d_wmask_p2_q[15:8])  | wbits_p2_q[15:8];
				if (wm_p2_b2) r_plane2_base_hi[7:0]  <= (r_plane2_base_hi[7:0]  & ~d_wmask_p2_q[23:16]) | wbits_p2_q[23:16];
				if (wm_p2_b3) r_plane2_base_hi[15:8] <= (r_plane2_base_hi[15:8] & ~d_wmask_p2_q[31:24]) | wbits_p2_q[31:24];
			end
			if (d_we_p2_q && d_idx_p2_q == I_PLANE2_POS[2:0]) begin
				if (wm_p2_b0) r_plane2_pos_lo[7:0]  <= (r_plane2_pos_lo[7:0]  & ~d_wmask_p2_q[7:0])   | wbits_p2_q[7:0];
				if (wm_p2_b1) r_plane2_pos_lo[15:8] <= (r_plane2_pos_lo[15:8] & ~d_wmask_p2_q[15:8])  | wbits_p2_q[15:8];
				if (wm_p2_b2) r_plane2_pos_hi[7:0]  <= (r_plane2_pos_hi[7:0]  & ~d_wmask_p2_q[23:16]) | wbits_p2_q[23:16];
				if (wm_p2_b3) r_plane2_pos_hi[15:8] <= (r_plane2_pos_hi[15:8] & ~d_wmask_p2_q[31:24]) | wbits_p2_q[31:24];
			end
			if (d_we_p2_q && d_idx_p2_q == I_PLANE2_SIZE[2:0]) begin
				if (wm_p2_b0) r_plane2_size_lo[7:0]  <= (r_plane2_size_lo[7:0]  & ~d_wmask_p2_q[7:0])   | wbits_p2_q[7:0];
				if (wm_p2_b1) r_plane2_size_lo[15:8] <= (r_plane2_size_lo[15:8] & ~d_wmask_p2_q[15:8])  | wbits_p2_q[15:8];
				if (wm_p2_b2) r_plane2_size_hi[7:0]  <= (r_plane2_size_hi[7:0]  & ~d_wmask_p2_q[23:16]) | wbits_p2_q[23:16];
				if (wm_p2_b3) r_plane2_size_hi[15:8] <= (r_plane2_size_hi[15:8] & ~d_wmask_p2_q[31:24]) | wbits_p2_q[31:24];
			end
			if (d_we_p2_q && d_idx_p2_q == I_PLANE2_CTRL[2:0]) begin
				if (wm_p2_b0) r_plane2_ctrl_lo[7:0]  <= (r_plane2_ctrl_lo[7:0]  & ~d_wmask_p2_q[7:0])   | wbits_p2_q[7:0];
				if (wm_p2_b1) r_plane2_ctrl_lo[15:8] <= (r_plane2_ctrl_lo[15:8] & ~d_wmask_p2_q[15:8])  | wbits_p2_q[15:8];
				if (wm_p2_b2) r_plane2_ctrl_hi[7:0]  <= (r_plane2_ctrl_hi[7:0]  & ~d_wmask_p2_q[23:16]) | wbits_p2_q[23:16];
				if (wm_p2_b3) r_plane2_ctrl_hi[15:8] <= (r_plane2_ctrl_hi[15:8] & ~d_wmask_p2_q[31:24]) | wbits_p2_q[31:24];
			end
			if (d_we_p2_q && d_idx_p2_q == I_PLANE2_COLORKEY[2:0]) begin
				if (wm_p2_b0) r_plane2_colorkey_lo[7:0]  <= (r_plane2_colorkey_lo[7:0]  & ~d_wmask_p2_q[7:0])   | wbits_p2_q[7:0];
				if (wm_p2_b1) r_plane2_colorkey_lo[15:8] <= (r_plane2_colorkey_lo[15:8] & ~d_wmask_p2_q[15:8])  | wbits_p2_q[15:8];
				if (wm_p2_b2) r_plane2_colorkey_hi[7:0]  <= (r_plane2_colorkey_hi[7:0]  & ~d_wmask_p2_q[23:16]) | wbits_p2_q[23:16];
				if (wm_p2_b3) r_plane2_colorkey_hi[15:8] <= (r_plane2_colorkey_hi[15:8] & ~d_wmask_p2_q[31:24]) | wbits_p2_q[31:24];
			end
			if (d_we_p2_q && d_idx_p2_q == I_VRR_CTRL[2:0]) begin
				if (wm_p2_b0) r_vrr_ctrl_lo[7:0]  <= (r_vrr_ctrl_lo[7:0]  & ~d_wmask_p2_q[7:0])   | wbits_p2_q[7:0];
				if (wm_p2_b1) r_vrr_ctrl_lo[15:8] <= (r_vrr_ctrl_lo[15:8] & ~d_wmask_p2_q[15:8])  | wbits_p2_q[15:8];
				if (wm_p2_b2) r_vrr_ctrl_hi[7:0]  <= (r_vrr_ctrl_hi[7:0]  & ~d_wmask_p2_q[23:16]) | wbits_p2_q[23:16];
				if (wm_p2_b3) r_vrr_ctrl_hi[15:8] <= (r_vrr_ctrl_hi[15:8] & ~d_wmask_p2_q[31:24]) | wbits_p2_q[31:24];
			end
			if (d_we_p2_q && d_idx_p2_q == I_HDR_CTRL[2:0]) begin
				if (wm_p2_b0) r_hdr_ctrl_lo[7:0]  <= (r_hdr_ctrl_lo[7:0]  & ~d_wmask_p2_q[7:0])   | wbits_p2_q[7:0];
				if (wm_p2_b1) r_hdr_ctrl_lo[15:8] <= (r_hdr_ctrl_lo[15:8] & ~d_wmask_p2_q[15:8])  | wbits_p2_q[15:8];
				if (wm_p2_b2) r_hdr_ctrl_hi[7:0]  <= (r_hdr_ctrl_hi[7:0]  & ~d_wmask_p2_q[23:16]) | wbits_p2_q[23:16];
				if (wm_p2_b3) r_hdr_ctrl_hi[15:8] <= (r_hdr_ctrl_hi[15:8] & ~d_wmask_p2_q[31:24]) | wbits_p2_q[31:24];
			end
			if (flip_valid && (!en_eff_c4 || stg_imm) && stg_pri_meta) begin
				r_stride_lo <= r_stg_stride[15:0];
				r_stride_hi <= r_stg_stride[31:16];
			end else if (!en_fall && vsync_pend_c0 && pend_cp && r_next_has_meta) begin
				r_stride_lo <= r_next_stride[15:0];
				r_stride_hi <= r_next_stride[31:16];
			end else if (!r_enable_c4 && d_we && d_idx == I_FB_STRIDE) begin
				if (wm_b0) r_stride_lo[7:0]  <= (r_stride_lo[7:0]  & ~d_wmask[7:0])   | wbits_cfg_a[7:0];
				if (wm_b1) r_stride_lo[15:8] <= (r_stride_lo[15:8] & ~d_wmask[15:8])  | wbits_cfg_a[15:8];
				if (wm_b2) r_stride_hi[7:0]  <= (r_stride_hi[7:0]  & ~d_wmask[23:16]) | wbits_cfg_a[23:16];
				if (wm_b3) r_stride_hi[15:8] <= (r_stride_hi[15:8] & ~d_wmask[31:24]) | wbits_cfg_a[31:24];
			end
			if (!r_enable_c5 && d_we && d_idx == I_FB_SIZE) begin
				if (wm_b0) r_size_lo[7:0]  <= (r_size_lo[7:0]  & ~d_wmask[7:0])   | wbits_cfg_a[7:0];
				if (wm_b1) r_size_lo[15:8] <= (r_size_lo[15:8] & ~d_wmask[15:8])  | wbits_cfg_a[15:8];
				if (wm_b2) r_size_hi[7:0]  <= (r_size_hi[7:0]  & ~d_wmask[23:16]) | wbits_cfg_a[23:16];
				if (wm_b3) r_size_hi[15:8] <= (r_size_hi[15:8] & ~d_wmask[31:24]) | wbits_cfg_a[31:24];
			end
			if (!r_enable_rd && d_we && d_idx == I_PCLK_SEL && wm_b0)
				r_pclk_sel <= (r_pclk_sel & ~d_wmask[3:0]) | wbits_cfg_a[3:0];
		end
	end
`endif

	/* The I2C window 0x60..0x68. Writes and reads use independent indices. */
	assign i2c_we = d_we && idx[5:2] == I_I2C[5:2] && idx[1:0] != 2'd3;
	assign i2c_idx = idx[1:0];
`ifdef SYNTH_ASIC
	assign i2c_ridx = ridx_b0_m1[1:0];
`else
	assign i2c_ridx = d_ridx[1:0];
`endif
	assign i2c_wdata = d_wdata;

	/* Reads: Split into 8-bit lanes and smaller sub-cases with kept LUT1 buffers (Rule 2 fanout <= 16). */
`ifdef SYNTH_KINTEX7
	wire [5:0] ridx_b0_lo, ridx_b0_m0, ridx_b0_m1, ridx_b0_m2, ridx_b0_hi;
	wire [5:0] ridx_b1_lo, ridx_b1_m0, ridx_b1_m1, ridx_b1_hi;
	wire [5:0] ridx_b2_lo, ridx_b2_m0, ridx_b2_m1, ridx_b2_hi;
	wire [5:0] ridx_b3_lo, ridx_b3_m0, ridx_b3_m1, ridx_b3_hi;
	genvar gri;
	generate
		for (gri = 0; gri < 6; gri = gri + 1) begin : g_ridx_buf
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_0l   (.I0(d_ridx[gri]), .O(ridx_b0_lo[gri]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_0m0  (.I0(d_ridx[gri]), .O(ridx_b0_m0[gri]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_0m1  (.I0(d_ridx[gri]), .O(ridx_b0_m1[gri]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_0m2  (.I0(d_ridx[gri]), .O(ridx_b0_m2[gri]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_0h   (.I0(d_ridx[gri]), .O(ridx_b0_hi[gri]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_1l   (.I0(d_ridx[gri]), .O(ridx_b1_lo[gri]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_1m0  (.I0(d_ridx[gri]), .O(ridx_b1_m0[gri]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_1m1  (.I0(d_ridx[gri]), .O(ridx_b1_m1[gri]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_1h   (.I0(d_ridx[gri]), .O(ridx_b1_hi[gri]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_2l   (.I0(d_ridx[gri]), .O(ridx_b2_lo[gri]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_2m0  (.I0(d_ridx[gri]), .O(ridx_b2_m0[gri]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_2m1  (.I0(d_ridx[gri]), .O(ridx_b2_m1[gri]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_2h   (.I0(d_ridx[gri]), .O(ridx_b2_hi[gri]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_3l   (.I0(d_ridx[gri]), .O(ridx_b3_lo[gri]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_3m0  (.I0(d_ridx[gri]), .O(ridx_b3_m0[gri]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_3m1  (.I0(d_ridx[gri]), .O(ridx_b3_m1[gri]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_3h   (.I0(d_ridx[gri]), .O(ridx_b3_hi[gri]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [5:0] ridx_b0_lo, ridx_b0_m0, ridx_b0_m1, ridx_b0_m2, ridx_b0_hi;
	wire [5:0] ridx_b1_lo, ridx_b1_m0, ridx_b1_m1, ridx_b1_hi;
	wire [5:0] ridx_b2_lo, ridx_b2_m0, ridx_b2_m1, ridx_b2_hi;
	wire [5:0] ridx_b3_lo, ridx_b3_m0, ridx_b3_m1, ridx_b3_hi;
	genvar gri;
	generate
		for (gri = 0; gri < 6; gri = gri + 1) begin : g_ridx_buf
			assign ridx_b0_lo[gri] = d_ridx[gri];
			assign ridx_b0_m0[gri] = d_ridx[gri];
			assign ridx_b0_m1[gri] = d_ridx[gri];
			assign ridx_b0_m2[gri] = d_ridx[gri];
			assign ridx_b0_hi[gri] = d_ridx[gri];
			assign ridx_b1_lo[gri] = d_ridx[gri];
			assign ridx_b1_m0[gri] = d_ridx[gri];
			assign ridx_b1_m1[gri] = d_ridx[gri];
			assign ridx_b1_hi[gri] = d_ridx[gri];
			assign ridx_b2_lo[gri] = d_ridx[gri];
			assign ridx_b2_m0[gri] = d_ridx[gri];
			assign ridx_b2_m1[gri] = d_ridx[gri];
			assign ridx_b2_hi[gri] = d_ridx[gri];
			assign ridx_b3_lo[gri] = d_ridx[gri];
			assign ridx_b3_m0[gri] = d_ridx[gri];
			assign ridx_b3_m1[gri] = d_ridx[gri];
			assign ridx_b3_hi[gri] = d_ridx[gri];
		end
	endgenerate
`elsif SYNTH_ASIC
	(* keep = "true" *) reg [5:0] ridx_b0_lo, ridx_b0_m0, ridx_b0_hi;
	(* keep = "true" *) reg [5:0] ridx_b1_lo, ridx_b1_m0, ridx_b1_hi;
	(* keep = "true" *) reg [5:0] ridx_b2_lo, ridx_b2_m0, ridx_b2_hi;
	(* keep = "true" *) reg [5:0] ridx_b3_lo, ridx_b3_m0, ridx_b3_hi;
	wire [5:0] ridx_b0_m1 = ridx_b0_m0;
	wire [5:0] ridx_b0_m2 = ridx_b0_m0;
	wire [5:0] ridx_b1_m1 = ridx_b1_m0;
	wire [5:0] ridx_b2_m1 = ridx_b2_m0;
	wire [5:0] ridx_b3_m1 = ridx_b3_m0;
	always @(posedge clk or posedge rst_high) begin
		if (rst_high) begin
			ridx_b0_lo <= 6'd0; ridx_b0_m0 <= 6'd0; ridx_b0_hi <= 6'd0;
			ridx_b1_lo <= 6'd0; ridx_b1_m0 <= 6'd0; ridx_b1_hi <= 6'd0;
			ridx_b2_lo <= 6'd0; ridx_b2_m0 <= 6'd0; ridx_b2_hi <= 6'd0;
			ridx_b3_lo <= 6'd0; ridx_b3_m0 <= 6'd0; ridx_b3_hi <= 6'd0;
		end else begin
			ridx_b0_lo <= d_ridx; ridx_b0_m0 <= d_ridx; ridx_b0_hi <= d_ridx;
			ridx_b1_lo <= d_ridx; ridx_b1_m0 <= d_ridx; ridx_b1_hi <= d_ridx;
			ridx_b2_lo <= d_ridx; ridx_b2_m0 <= d_ridx; ridx_b2_hi <= d_ridx;
			ridx_b3_lo <= d_ridx; ridx_b3_m0 <= d_ridx; ridx_b3_hi <= d_ridx;
		end
	end
`else
	wire [5:0] ridx_b0_lo = d_ridx, ridx_b0_m0 = d_ridx, ridx_b0_m1 = d_ridx, ridx_b0_m2 = d_ridx, ridx_b0_hi = d_ridx;
	wire [5:0] ridx_b1_lo = d_ridx, ridx_b1_m0 = d_ridx, ridx_b1_m1 = d_ridx, ridx_b1_hi = d_ridx;
	wire [5:0] ridx_b2_lo = d_ridx, ridx_b2_m0 = d_ridx, ridx_b2_m1 = d_ridx, ridx_b2_hi = d_ridx;
	wire [5:0] ridx_b3_lo = d_ridx, ridx_b3_m0 = d_ridx, ridx_b3_m1 = d_ridx, ridx_b3_hi = d_ridx;
`endif

	localparam [5:0] I_TIMING_0 = I_TIMING + 6'd0;
	localparam [5:0] I_TIMING_1 = I_TIMING + 6'd1;
	localparam [5:0] I_TIMING_2 = I_TIMING + 6'd2;
	localparam [5:0] I_TIMING_3 = I_TIMING + 6'd3;
	localparam [5:0] I_TIMING_4 = I_TIMING + 6'd4;
	localparam [5:0] I_TIMING_5 = I_TIMING + 6'd5;
	localparam [5:0] I_TIMING_6 = I_TIMING + 6'd6;
	localparam [5:0] I_TIMING_7 = I_TIMING + 6'd7;
	localparam [5:0] I_TIMING_8 = I_TIMING + 6'd8;
	localparam [5:0] I_I2C_0    = I_I2C + 6'd0;
	localparam [5:0] I_I2C_1    = I_I2C + 6'd1;
	localparam [5:0] I_I2C_2    = I_I2C + 6'd2;
	wire unused_rd_meta = &{1'b0, idx_bo_unused[11:4], idx_bo_unused[1:0], frame_co_lo};

	reg [7:0] rdata_b0_lo, rdata_b0_m0, rdata_b0_m1, rdata_b0_m2, rdata_b0_hi;
	always @(*) begin
		case (ridx_b0_lo)
		GHCI_DC_ID[7:2]:      rdata_b0_lo = GHCI_DC_ID_VALUE[7:0];
		GHCI_DC_VERSION[7:2]: rdata_b0_lo = DC_VERSION_VALUE[7:0];
		GHCI_DC_CAPS[7:2]:    rdata_b0_lo = DC_CAPS_VALUE[7:0];
		I_CTRL:               rdata_b0_lo = ctrl_old[7:0];
		I_STATUS:             rdata_b0_lo = {2'd0, st_bad, st_rec_err, st_rd_err, !r_enable && idle_in, st_underflow, r_enable};
		I_DC_IRQ_STATUS:      rdata_b0_lo = {2'd0, disp_irq_status};
		I_DC_IRQ_ENABLE:      rdata_b0_lo = {2'd0, disp_irq_enable};
		I_FRAME_COUNT:        rdata_b0_lo = r_frame_count_lo[7:0];
		I_PCLK_SEL:           rdata_b0_lo = {4'd0, r_pclk_sel};
		default:              rdata_b0_lo = 8'd0;
		endcase
	end

	always @(*) begin
		case (ridx_b0_m0)
		I_TIMING_0:        rdata_b0_m0 = timing_lo[16*0 +: 8];
		I_TIMING_1:        rdata_b0_m0 = timing_lo[16*1 +: 8];
		I_TIMING_2:        rdata_b0_m0 = timing_lo[16*2 +: 8];
		I_TIMING_3:        rdata_b0_m0 = timing_lo[16*3 +: 8];
		I_TIMING_4:        rdata_b0_m0 = timing_lo[16*4 +: 8];
		I_TIMING_5:        rdata_b0_m0 = timing_lo[16*5 +: 8];
		I_TIMING_6:        rdata_b0_m0 = timing_lo[16*6 +: 8];
		I_TIMING_7:        rdata_b0_m0 = timing_lo[16*7 +: 8];
		I_SCAN_SUM:        rdata_b0_m0 = scan_sum[7:0];
		default:           rdata_b0_m0 = 8'd0;
		endcase
	end

	always @(*) begin
		case (ridx_b0_m1)
		I_FB_BASE:         rdata_b0_m1 = r_fb_base_lo[7:0];
		I_FB_NEXT:         rdata_b0_m1 = r_fb_next_lo[7:0];
		I_FB_STRIDE:       rdata_b0_m1 = r_stride_lo[7:0];
		I_FB_SIZE:         rdata_b0_m1 = r_size_lo[7:0];
		default:           rdata_b0_m1 = 8'd0;
		endcase
	end

	always @(*) begin
		case (ridx_b0_m2)
		I_TIMING_8:        rdata_b0_m2 = timing_lo[16*8 +: 8];
		I_I2C_0, I_I2C_1, I_I2C_2:
		                   rdata_b0_m2 = (HAS_I2C != 0) ? i2c_rdata[7:0] : 8'd0;
		I_SCAN_WORDS:      rdata_b0_m2 = scan_words[7:0];
		default:           rdata_b0_m2 = 8'd0;
		endcase
	end

	always @(*) begin
		case (ridx_b0_hi)
		I_PLANE2_BASE:     rdata_b0_hi = r_plane2_base_lo[7:0];
		I_PLANE2_POS:      rdata_b0_hi = r_plane2_pos_lo[7:0];
		I_PLANE2_SIZE:     rdata_b0_hi = r_plane2_size_lo[7:0];
		I_PLANE2_CTRL:     rdata_b0_hi = r_plane2_ctrl_lo[7:0];
		I_PLANE2_COLORKEY: rdata_b0_hi = r_plane2_colorkey_lo[7:0];
		I_VRR_CTRL:        rdata_b0_hi = r_vrr_ctrl_lo[7:0];
		I_HDR_CTRL:        rdata_b0_hi = r_hdr_ctrl_lo[7:0];
		I_FLIP_READY:      rdata_b0_hi = {7'd0, r_flip_ready};
		default:           rdata_b0_hi = 8'd0;
		endcase
	end
	wire [7:0] d_rdata_b0 = rdata_b0_lo | rdata_b0_m0 | rdata_b0_m1 | rdata_b0_m2 | rdata_b0_hi;

	reg [7:0] rdata_b1_lo, rdata_b1_m0, rdata_b1_m1, rdata_b1_hi;
	always @(*) begin
		case (ridx_b1_lo)
		GHCI_DC_ID[7:2]:      rdata_b1_lo = GHCI_DC_ID_VALUE[15:8];
		GHCI_DC_VERSION[7:2]: rdata_b1_lo = DC_VERSION_VALUE[15:8];
		GHCI_DC_CAPS[7:2]:    rdata_b1_lo = DC_CAPS_VALUE[15:8];
		I_CTRL:               rdata_b1_lo = ctrl_old[15:8];
		I_STATUS:             rdata_b1_lo = 8'd0;
		I_DC_IRQ_STATUS:      rdata_b1_lo = 8'd0;
		I_DC_IRQ_ENABLE:      rdata_b1_lo = 8'd0;
		I_FB_BASE:            rdata_b1_lo = r_fb_base_lo[15:8];
		I_FB_NEXT:            rdata_b1_lo = r_fb_next_lo[15:8];
		I_FB_STRIDE:          rdata_b1_lo = r_stride_lo[15:8];
		I_FB_SIZE:            rdata_b1_lo = r_size_lo[15:8];
		default:              rdata_b1_lo = 8'd0;
		endcase
	end

	always @(*) begin
		case (ridx_b1_m0)
		I_TIMING_0:        rdata_b1_m0 = timing_lo[16*0 + 8 +: 8];
		I_TIMING_1:        rdata_b1_m0 = timing_lo[16*1 + 8 +: 8];
		I_TIMING_2:        rdata_b1_m0 = timing_lo[16*2 + 8 +: 8];
		I_TIMING_3:        rdata_b1_m0 = timing_lo[16*3 + 8 +: 8];
		I_TIMING_4:        rdata_b1_m0 = timing_lo[16*4 + 8 +: 8];
		I_TIMING_5:        rdata_b1_m0 = timing_lo[16*5 + 8 +: 8];
		I_TIMING_6:        rdata_b1_m0 = timing_lo[16*6 + 8 +: 8];
		I_TIMING_7:        rdata_b1_m0 = timing_lo[16*7 + 8 +: 8];
		default:           rdata_b1_m0 = 8'd0;
		endcase
	end

	always @(*) begin
		case (ridx_b1_m1)
		I_TIMING_8:        rdata_b1_m1 = timing_lo[16*8 + 8 +: 8];
		I_FRAME_COUNT:     rdata_b1_m1 = r_frame_count_lo[15:8];
		I_PCLK_SEL:        rdata_b1_m1 = 8'd0;
		I_I2C_0, I_I2C_1, I_I2C_2:
		                   rdata_b1_m1 = (HAS_I2C != 0) ? i2c_rdata[15:8] : 8'd0;
		I_SCAN_SUM:        rdata_b1_m1 = scan_sum[15:8];
		I_SCAN_WORDS:      rdata_b1_m1 = scan_words[15:8];
		default:           rdata_b1_m1 = 8'd0;
		endcase
	end

	always @(*) begin
		case (ridx_b1_hi)
		I_PLANE2_BASE:     rdata_b1_hi = r_plane2_base_lo[15:8];
		I_PLANE2_POS:      rdata_b1_hi = r_plane2_pos_lo[15:8];
		I_PLANE2_SIZE:     rdata_b1_hi = r_plane2_size_lo[15:8];
		I_PLANE2_CTRL:     rdata_b1_hi = r_plane2_ctrl_lo[15:8];
		I_PLANE2_COLORKEY: rdata_b1_hi = r_plane2_colorkey_lo[15:8];
		I_VRR_CTRL:        rdata_b1_hi = r_vrr_ctrl_lo[15:8];
		I_HDR_CTRL:        rdata_b1_hi = r_hdr_ctrl_lo[15:8];
		I_FLIP_READY:      rdata_b1_hi = 8'd0;
		default:           rdata_b1_hi = 8'd0;
		endcase
	end
	wire [7:0] d_rdata_b1 = rdata_b1_lo | rdata_b1_m0 | rdata_b1_m1 | rdata_b1_hi;

	reg [7:0] rdata_b2_lo, rdata_b2_m0, rdata_b2_m1, rdata_b2_hi;
	always @(*) begin
		case (ridx_b2_lo)
		GHCI_DC_ID[7:2]:      rdata_b2_lo = GHCI_DC_ID_VALUE[23:16];
		GHCI_DC_VERSION[7:2]: rdata_b2_lo = DC_VERSION_VALUE[23:16];
		GHCI_DC_CAPS[7:2]:    rdata_b2_lo = DC_CAPS_VALUE[23:16];
		I_CTRL:               rdata_b2_lo = ctrl_old[23:16];
		I_STATUS:             rdata_b2_lo = line[7:0];
		I_DC_IRQ_STATUS:      rdata_b2_lo = 8'd0;
		I_DC_IRQ_ENABLE:      rdata_b2_lo = 8'd0;
		I_FB_BASE:            rdata_b2_lo = r_fb_base_hi[7:0];
		I_FB_NEXT:            rdata_b2_lo = r_fb_next_hi[7:0];
		I_FB_STRIDE:          rdata_b2_lo = r_stride_hi[7:0];
		I_FB_SIZE:            rdata_b2_lo = r_size_hi[7:0];
		default:              rdata_b2_lo = 8'd0;
		endcase
	end

	always @(*) begin
		case (ridx_b2_m0)
		I_TIMING_0:        rdata_b2_m0 = timing_hi[16*0 +: 8];
		I_TIMING_1:        rdata_b2_m0 = timing_hi[16*1 +: 8];
		I_TIMING_2:        rdata_b2_m0 = timing_hi[16*2 +: 8];
		I_TIMING_3:        rdata_b2_m0 = timing_hi[16*3 +: 8];
		I_TIMING_4:        rdata_b2_m0 = timing_hi[16*4 +: 8];
		I_TIMING_5:        rdata_b2_m0 = timing_hi[16*5 +: 8];
		I_TIMING_6:        rdata_b2_m0 = timing_hi[16*6 +: 8];
		I_TIMING_7:        rdata_b2_m0 = timing_hi[16*7 +: 8];
		default:           rdata_b2_m0 = 8'd0;
		endcase
	end

	always @(*) begin
		case (ridx_b2_m1)
		I_TIMING_8:        rdata_b2_m1 = timing_hi[16*8 +: 8];
		I_FRAME_COUNT:     rdata_b2_m1 = r_frame_count_hi[7:0];
		I_PCLK_SEL:        rdata_b2_m1 = 8'd0;
		I_I2C_0, I_I2C_1, I_I2C_2:
		                   rdata_b2_m1 = (HAS_I2C != 0) ? i2c_rdata[23:16] : 8'd0;
		I_SCAN_SUM:        rdata_b2_m1 = scan_sum[23:16];
		I_SCAN_WORDS:      rdata_b2_m1 = scan_words[23:16];
		default:           rdata_b2_m1 = 8'd0;
		endcase
	end

	always @(*) begin
		case (ridx_b2_hi)
		I_PLANE2_BASE:     rdata_b2_hi = r_plane2_base_hi[7:0];
		I_PLANE2_POS:      rdata_b2_hi = r_plane2_pos_hi[7:0];
		I_PLANE2_SIZE:     rdata_b2_hi = r_plane2_size_hi[7:0];
		I_PLANE2_CTRL:     rdata_b2_hi = r_plane2_ctrl_hi[7:0];
		I_PLANE2_COLORKEY: rdata_b2_hi = r_plane2_colorkey_hi[7:0];
		I_VRR_CTRL:        rdata_b2_hi = r_vrr_ctrl_hi[7:0];
		I_HDR_CTRL:        rdata_b2_hi = r_hdr_ctrl_hi[7:0];
		I_FLIP_READY:      rdata_b2_hi = 8'd0;
		default:           rdata_b2_hi = 8'd0;
		endcase
	end
	wire [7:0] d_rdata_b2 = rdata_b2_lo | rdata_b2_m0 | rdata_b2_m1 | rdata_b2_hi;

	reg [7:0] rdata_b3_lo, rdata_b3_m0, rdata_b3_m1, rdata_b3_hi;
	always @(*) begin
		case (ridx_b3_lo)
		GHCI_DC_ID[7:2]:      rdata_b3_lo = GHCI_DC_ID_VALUE[31:24];
		GHCI_DC_VERSION[7:2]: rdata_b3_lo = DC_VERSION_VALUE[31:24];
		GHCI_DC_CAPS[7:2]:    rdata_b3_lo = DC_CAPS_VALUE[31:24];
		I_CTRL:               rdata_b3_lo = ctrl_old[31:24];
		I_STATUS:             rdata_b3_lo = {1'b0, pending1, pend, connected, line[11:8]};
		I_DC_IRQ_STATUS:      rdata_b3_lo = 8'd0;
		I_DC_IRQ_ENABLE:      rdata_b3_lo = 8'd0;
		I_FB_BASE:            rdata_b3_lo = r_fb_base_hi[15:8];
		I_FB_NEXT:            rdata_b3_lo = r_fb_next_hi[15:8];
		I_FB_STRIDE:          rdata_b3_lo = r_stride_hi[15:8];
		I_FB_SIZE:            rdata_b3_lo = r_size_hi[15:8];
		default:              rdata_b3_lo = 8'd0;
		endcase
	end

	always @(*) begin
		case (ridx_b3_m0)
		I_TIMING_0:        rdata_b3_m0 = timing_hi[16*0 + 8 +: 8];
		I_TIMING_1:        rdata_b3_m0 = timing_hi[16*1 + 8 +: 8];
		I_TIMING_2:        rdata_b3_m0 = timing_hi[16*2 + 8 +: 8];
		I_TIMING_3:        rdata_b3_m0 = timing_hi[16*3 + 8 +: 8];
		I_TIMING_4:        rdata_b3_m0 = timing_hi[16*4 + 8 +: 8];
		I_TIMING_5:        rdata_b3_m0 = timing_hi[16*5 + 8 +: 8];
		I_TIMING_6:        rdata_b3_m0 = timing_hi[16*6 + 8 +: 8];
		I_TIMING_7:        rdata_b3_m0 = timing_hi[16*7 + 8 +: 8];
		default:           rdata_b3_m0 = 8'd0;
		endcase
	end

	always @(*) begin
		case (ridx_b3_m1)
		I_TIMING_8:        rdata_b3_m1 = timing_hi[16*8 + 8 +: 8];
		I_FRAME_COUNT:     rdata_b3_m1 = r_frame_count_hi[15:8];
		I_PCLK_SEL:        rdata_b3_m1 = 8'd0;
		I_I2C_0, I_I2C_1, I_I2C_2:
		                   rdata_b3_m1 = (HAS_I2C != 0) ? i2c_rdata[31:24] : 8'd0;
		I_SCAN_SUM:        rdata_b3_m1 = scan_sum[31:24];
		I_SCAN_WORDS:      rdata_b3_m1 = scan_words[31:24];
		default:           rdata_b3_m1 = 8'd0;
		endcase
	end

	always @(*) begin
		case (ridx_b3_hi)
		I_PLANE2_BASE:     rdata_b3_hi = r_plane2_base_hi[15:8];
		I_PLANE2_POS:      rdata_b3_hi = r_plane2_pos_hi[15:8];
		I_PLANE2_SIZE:     rdata_b3_hi = r_plane2_size_hi[15:8];
		I_PLANE2_CTRL:     rdata_b3_hi = r_plane2_ctrl_hi[15:8];
		I_PLANE2_COLORKEY: rdata_b3_hi = r_plane2_colorkey_hi[15:8];
		I_VRR_CTRL:        rdata_b3_hi = r_vrr_ctrl_hi[15:8];
		I_HDR_CTRL:        rdata_b3_hi = r_hdr_ctrl_hi[15:8];
		I_FLIP_READY:      rdata_b3_hi = 8'd0;
		default:           rdata_b3_hi = 8'd0;
		endcase
	end
	wire [7:0] d_rdata_b3 = rdata_b3_lo | rdata_b3_m0 | rdata_b3_m1 | rdata_b3_hi;

	assign d_rdata = {d_rdata_b3, d_rdata_b2, d_rdata_b1, d_rdata_b0};
endmodule

`default_nettype wire
