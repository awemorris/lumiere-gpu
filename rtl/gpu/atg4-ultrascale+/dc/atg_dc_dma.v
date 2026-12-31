/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_dc_dma: The DC's scan-out DMA: reads the framebuffer FB_BASE line by
 * line (FB_STRIDE, FB_SIZE) through the AMB and pushes pixel words into
 * the pixel FIFO towards pclk.  See spec/gpu/dc/atg_dc_dma.md.
 *
 * A frame starts at frame_start (with enable 1): the base, stride, size
 * and format are taken then.  Each row of FB_SIZE.w pixels (4 bytes, or 2
 * for RGB565) is read as ceil(row bytes / LINE_BYTES) lines from
 * base + y * stride; base and stride are LINE_BYTES aligned (the low bits
 * are ignored).  Read responses go to a line FIFO of LFIFO entries; a
 * request is made only when the outstanding requests and the lines
 * waiting fit in it, so the responses (which cannot be held back) always
 * have room.  At most one request every two cycles.  The unpacker sends
 * the pixels of each line in order, one per cycle, as px_data (a 32-bit
 * pixel, or RGB565 in the low 16 bits) with px_valid/px_ready.  An error
 * response gives pixels 0 (the MC raised the fault).
 *
 * frame_start during a frame and enable = 0 abort it: no new request (a
 * request already offered stays until req_ready), the line FIFO and the
 * unpacker are cleared, and the responses still to come are dropped: each
 * request carries the frame's epoch in its tag, and responses of an older
 * epoch are not kept.  px_valid may fall without px_ready at an abort.
 * idle is 1 when no request is offered or outstanding.
 *
 * scan_sum and scan_words are the sum and the number of the pixel words
 * pushed in the last frame (taken at the next frame_start or abort): a
 * check that the scan-out read the framebuffer, without a display.
 *
 * clear (the DC's CTRL.RESET) aborts like enable = 0 and starts no frame;
 * the count of outstanding requests is kept (rst_n is the board reset), so
 * the responses of reads issued before it are still counted and dropped.
 * err pulses for an error response of the current frame (its line is
 * black).  done is 1 when the frame has no line left to request and no
 * pixel left to push (or there is no frame): the cursor may read then.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_dc_dma #(
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter LFIFO_LOG2 = 5,	/* 32 entries */
	parameter FIXED_VGA = 0	/* 640x480 32-bpp scanout only (no RGB565 unpack) */
) (
	input wire clk,
	input wire rst_n,
	input wire clear,
	input wire enable,
	input wire frame_start,
	input wire [31:0] fb_base,
	input wire [31:0] fb_base_hi,
	input wire [31:0] fb_stride,
	input wire [31:0] fb_size,
	input wire [1:0] format,
	output wire [1:0] active_fmt,
	output wire px_valid,
	input wire px_ready,
	output wire [31:0] px_data,
	output wire idle,
	output wire done,
	output reg err,
	output wire [31:0] scan_sum,
	output wire [31:0] scan_words,
	/* AMB client port (design §4.1) */
	output reg req_valid,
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
	input wire rsp_error
);

	/* FIXED_VGA: RGB565 is never selected (the fetch length is the 32-bpp one). */
	wire nfx16 = (FIXED_VGA == 0);
	localparam LW = LINE_BYTES * 8;
	localparam AW = ADDR_W - LINE_SHIFT;
	localparam [LFIFO_LOG2:0] LFIFO = 1 << LFIFO_LOG2;
	localparam [LFIFO_LOG2:0] LFIFO_M1 = LFIFO - 1;
	localparam integer PPL32_I = LINE_BYTES / 4;	/* pixels in a line */
	localparam integer PPL16_I = LINE_BYTES / 2;
	localparam [5:0] PPL32 = PPL32_I[5:0];
	localparam [5:0] PPL16 = PPL16_I[5:0];
	localparam [5:0] PPL32_LAST = PPL32 - 6'd1;
	localparam [5:0] PPL16_LAST = PPL16 - 6'd1;
	localparam [5:0] PPL32_M2 = PPL32 - 6'd2;
	localparam [5:0] PPL16_M2 = PPL16 - 6'd2;
	localparam integer LB_I = LINE_BYTES - 1;
	localparam RB_HI_W = 18 - LINE_SHIFT;

	assign req_write = 1'b0;
	assign req_be = {LINE_BYTES{1'b0}};
	assign req_wdata = {LW{1'b0}};

	reg enable_q, enable_q_ab0, enable_q_ab1;

`ifdef SYNTH_KINTEX7
	wire fs_ab_s, fs_st, fs_iss;
	LUT1 #(.INIT(2'b10)) u_buf_fs_abs (.I0(frame_start), .O(fs_ab_s));
	LUT1 #(.INIT(2'b10)) u_buf_fs_st  (.I0(frame_start), .O(fs_st));
	LUT1 #(.INIT(2'b10)) u_buf_fs_iss (.I0(frame_start), .O(fs_iss));

	wire clr_t0, clr_t1, clr_ab_s, clr_st, clr_iss;
	LUT1 #(.INIT(2'b10)) u_buf_clr_t0  (.I0(clear), .O(clr_t0));
	LUT1 #(.INIT(2'b10)) u_buf_clr_t1  (.I0(clear), .O(clr_t1));
	LUT1 #(.INIT(2'b10)) u_buf_clr_abs (.I0(clear), .O(clr_ab_s));
	LUT1 #(.INIT(2'b10)) u_buf_clr_st  (.I0(clear), .O(clr_st));
	LUT1 #(.INIT(2'b10)) u_buf_clr_iss (.I0(clear), .O(clr_iss));
	wire clr_k, clr_r, clr_ctl0, clr_ctl1, clr_used, clr_eq;
	wire clr_rql, clr_rqh, clr_curl, clr_curh, clr_rowl, clr_rowh, clr_nr, clr_strl, clr_strh, clr_err;
	LUT1 #(.INIT(2'b10)) u_buf_clr_k    (.I0(clr_t0), .O(clr_k));
	LUT1 #(.INIT(2'b10)) u_buf_clr_r    (.I0(clr_t0), .O(clr_r));
	LUT1 #(.INIT(2'b10)) u_buf_clr_ctl0 (.I0(clr_t0), .O(clr_ctl0));
	LUT1 #(.INIT(2'b10)) u_buf_clr_ctl1 (.I0(clr_t0), .O(clr_ctl1));
	LUT1 #(.INIT(2'b10)) u_buf_clr_used (.I0(clr_t0), .O(clr_used));
	LUT1 #(.INIT(2'b10)) u_buf_clr_eq   (.I0(clr_t0), .O(clr_eq));
	LUT1 #(.INIT(2'b10)) u_buf_clr_rql  (.I0(clr_t1), .O(clr_rql));
	LUT1 #(.INIT(2'b10)) u_buf_clr_rqh  (.I0(clr_t1), .O(clr_rqh));
	LUT1 #(.INIT(2'b10)) u_buf_clr_curl (.I0(clr_t1), .O(clr_curl));
	LUT1 #(.INIT(2'b10)) u_buf_clr_curh (.I0(clr_t1), .O(clr_curh));
	LUT1 #(.INIT(2'b10)) u_buf_clr_rowl (.I0(clr_t1), .O(clr_rowl));
	LUT1 #(.INIT(2'b10)) u_buf_clr_rowh (.I0(clr_t1), .O(clr_rowh));
	LUT1 #(.INIT(2'b10)) u_buf_clr_nr   (.I0(clr_t1), .O(clr_nr));
	LUT1 #(.INIT(2'b10)) u_buf_clr_strl (.I0(clr_t1), .O(clr_strl));
	LUT1 #(.INIT(2'b10)) u_buf_clr_strh (.I0(clr_t1), .O(clr_strh));
	LUT1 #(.INIT(2'b10)) u_buf_clr_err  (.I0(clr_t1), .O(clr_err));

	wire en_ab_s, en_st, en_iss;
	LUT1 #(.INIT(2'b10)) u_buf_en_abs (.I0(enable), .O(en_ab_s));
	LUT1 #(.INIT(2'b10)) u_buf_en_st  (.I0(enable), .O(en_st));
	LUT1 #(.INIT(2'b10)) u_buf_en_iss (.I0(enable), .O(en_iss));

	wire abort = fs_ab_s || (enable_q_ab1 && !en_ab_s) || clr_ab_s;
	wire start = fs_st && en_st && !clr_st;

	wire start_t0, start_t1;
	LUT1 #(.INIT(2'b10)) u_buf_st_t0 (.I0(start), .O(start_t0));
	LUT1 #(.INIT(2'b10)) u_buf_st_t1 (.I0(start), .O(start_t1));
	wire start_k, start_r, start_ctl0, start_ctl1, start_fnl, start_fnm, start_fhl, start_fhm;
	wire start_curl, start_curh, start_rowl, start_rowh, start_nr, start_strl, start_strh, start_up;
	LUT1 #(.INIT(2'b10)) u_buf_st_k    (.I0(start_t0), .O(start_k));
	LUT1 #(.INIT(2'b10)) u_buf_st_r    (.I0(start_t0), .O(start_r));
	LUT1 #(.INIT(2'b10)) u_buf_st_ctl0 (.I0(start_t0), .O(start_ctl0));
	LUT1 #(.INIT(2'b10)) u_buf_st_ctl1 (.I0(start_t0), .O(start_ctl1));
	LUT1 #(.INIT(2'b10)) u_buf_st_fnl  (.I0(start_t0), .O(start_fnl));
	LUT1 #(.INIT(2'b10)) u_buf_st_fnm  (.I0(start_t0), .O(start_fnm));
	LUT1 #(.INIT(2'b10)) u_buf_st_fhl  (.I0(start_t0), .O(start_fhl));
	LUT1 #(.INIT(2'b10)) u_buf_st_fhm  (.I0(start_t0), .O(start_fhm));
	LUT1 #(.INIT(2'b10)) u_buf_st_curl (.I0(start_t1), .O(start_curl));
	LUT1 #(.INIT(2'b10)) u_buf_st_curh (.I0(start_t1), .O(start_curh));
	LUT1 #(.INIT(2'b10)) u_buf_st_rowl (.I0(start_t1), .O(start_rowl));
	LUT1 #(.INIT(2'b10)) u_buf_st_rowh (.I0(start_t1), .O(start_rowh));
	LUT1 #(.INIT(2'b10)) u_buf_st_nr   (.I0(start_t1), .O(start_nr));
	LUT1 #(.INIT(2'b10)) u_buf_st_strl (.I0(start_t1), .O(start_strl));
	LUT1 #(.INIT(2'b10)) u_buf_st_strh (.I0(start_t1), .O(start_strh));
	LUT1 #(.INIT(2'b10)) u_buf_st_up   (.I0(start_t1), .O(start_up));

	wire abort_t1, abort_slow;
	LUT1 #(.INIT(2'b10)) u_buf_ab_t1   (.I0(abort), .O(abort_t1));
	LUT1 #(.INIT(2'b10)) u_buf_ab_slow (.I0(abort), .O(abort_slow));
	wire abort_ctl, abort_used, abort_rsp_in, abort_rsp_k0, abort_rsp_k1, abort_rsp_e0, abort_rsp_e1;
	wire abort_lfifo0, abort_lfifo1;
	LUT1 #(.INIT(2'b10)) u_buf_ab_ctl    (.I0(abort), .O(abort_ctl));
	LUT1 #(.INIT(2'b10)) u_buf_ab_used   (.I0(abort), .O(abort_used));
	LUT1 #(.INIT(2'b10)) u_buf_ab_rspin  (.I0(abort), .O(abort_rsp_in));
	LUT1 #(.INIT(2'b10)) u_buf_ab_rspk0  (.I0(abort), .O(abort_rsp_k0));
	LUT1 #(.INIT(2'b10)) u_buf_ab_rspk1  (.I0(abort), .O(abort_rsp_k1));
	LUT1 #(.INIT(2'b10)) u_buf_ab_rspe0  (.I0(abort), .O(abort_rsp_e0));
	LUT1 #(.INIT(2'b10)) u_buf_ab_rspe1  (.I0(abort), .O(abort_rsp_e1));
	LUT1 #(.INIT(2'b10)) u_buf_ab_lf0    (.I0(abort), .O(abort_lfifo0));
	LUT1 #(.INIT(2'b10)) u_buf_ab_lf1    (.I0(abort), .O(abort_lfifo1));

	/* Fast single-LUT4 aborts directly from frame_start/enable_q_ab0/enable/clear (Rule 1 <= 3 LUTs, no shared sub-LUT). */
	wire abort_row_end, abort_act, abort_sum_l, abort_sum_h;
	wire abort_w_l, abort_w_h, abort_x, abort_row, abort_idx, abort_sp;
	LUT4 #(.INIT(16'hFFAE)) u_ab_rend (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clear), .O(abort_row_end));
	LUT4 #(.INIT(16'hFFAE)) u_ab_act  (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clear), .O(abort_act));
	LUT4 #(.INIT(16'hFFAE)) u_ab_suml (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clear), .O(abort_sum_l));
	LUT4 #(.INIT(16'hFFAE)) u_ab_sumh (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clear), .O(abort_sum_h));
	LUT4 #(.INIT(16'hFFAE)) u_ab_wl   (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clear), .O(abort_w_l));
	LUT4 #(.INIT(16'hFFAE)) u_ab_wh   (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clear), .O(abort_w_h));
	LUT4 #(.INIT(16'hFFAE)) u_ab_x    (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clear), .O(abort_x));
	LUT4 #(.INIT(16'hFFAE)) u_ab_row  (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clear), .O(abort_row));
	LUT4 #(.INIT(16'hFFAE)) u_ab_idx  (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clear), .O(abort_idx));
	LUT4 #(.INIT(16'hFFAE)) u_ab_sp   (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clear), .O(abort_sp));

	wire fmt_is16_ll, fmt_is16_lh, fmt_is16_ml, fmt_is16_mh, fmt_is16_n, fmt_is16_c;
	LUT2 #(.INIT(4'b0100)) u_fmt_ll (.I0(format[0]), .I1(format[1]), .O(fmt_is16_ll));
	LUT2 #(.INIT(4'b0100)) u_fmt_lh (.I0(format[0]), .I1(format[1]), .O(fmt_is16_lh));
	LUT2 #(.INIT(4'b0100)) u_fmt_ml (.I0(format[0]), .I1(format[1]), .O(fmt_is16_ml));
	LUT2 #(.INIT(4'b0100)) u_fmt_mh (.I0(format[0]), .I1(format[1]), .O(fmt_is16_mh));
	LUT2 #(.INIT(4'b0100)) u_fmt_n  (.I0(format[0]), .I1(format[1]), .O(fmt_is16_n));
	LUT2 #(.INIT(4'b0100)) u_fmt_c  (.I0(format[0]), .I1(format[1]), .O(fmt_is16_c));

	wire [15:0] fb_w_c0, fb_w_c1, fb_w_nl0, fb_w_nl1, fb_w_ff, fb_h_c0, fb_h_c1;
	genvar gfb;
	generate
		for (gfb = 0; gfb < 16; gfb = gfb + 1) begin : g_fb_buf
			LUT1 #(.INIT(2'b10)) u_bw_c0  (.I0(fb_size[gfb]),      .O(fb_w_c0[gfb]));
			LUT1 #(.INIT(2'b10)) u_bw_c1  (.I0(fb_size[gfb]),      .O(fb_w_c1[gfb]));
			LUT1 #(.INIT(2'b10)) u_bw_nl0 (.I0(fb_size[gfb]),      .O(fb_w_nl0[gfb]));
			LUT1 #(.INIT(2'b10)) u_bw_nl1 (.I0(fb_size[gfb]),      .O(fb_w_nl1[gfb]));
			LUT1 #(.INIT(2'b10)) u_bw_ff  (.I0(fb_size[gfb]),      .O(fb_w_ff[gfb]));
			LUT1 #(.INIT(2'b10)) u_bh_c0  (.I0(fb_size[16 + gfb]), .O(fb_h_c0[gfb]));
			LUT1 #(.INIT(2'b10)) u_bh_c1  (.I0(fb_size[16 + gfb]), .O(fb_h_c1[gfb]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire fs_ab_s, fs_st, fs_iss;
	assign fs_ab_s = frame_start;
	assign fs_st = frame_start;
	assign fs_iss = frame_start;

	wire clr_t0, clr_t1, clr_ab_s, clr_st, clr_iss;
	assign clr_t0 = clear;
	assign clr_t1 = clear;
	assign clr_ab_s = clear;
	assign clr_st = clear;
	assign clr_iss = clear;
	wire clr_k, clr_r, clr_ctl0, clr_ctl1, clr_used, clr_eq;
	wire clr_rql, clr_rqh, clr_curl, clr_curh, clr_rowl, clr_rowh, clr_nr, clr_strl, clr_strh, clr_err;
	assign clr_k = clr_t0;
	assign clr_r = clr_t0;
	assign clr_ctl0 = clr_t0;
	assign clr_ctl1 = clr_t0;
	assign clr_used = clr_t0;
	assign clr_eq = clr_t0;
	assign clr_rql = clr_t1;
	assign clr_rqh = clr_t1;
	assign clr_curl = clr_t1;
	assign clr_curh = clr_t1;
	assign clr_rowl = clr_t1;
	assign clr_rowh = clr_t1;
	assign clr_nr = clr_t1;
	assign clr_strl = clr_t1;
	assign clr_strh = clr_t1;
	assign clr_err = clr_t1;

	wire en_ab_s, en_st, en_iss;
	assign en_ab_s = enable;
	assign en_st = enable;
	assign en_iss = enable;

	wire abort = fs_ab_s || (enable_q_ab1 && !en_ab_s) || clr_ab_s;
	wire start = fs_st && en_st && !clr_st;

	wire start_t0, start_t1;
	assign start_t0 = start;
	assign start_t1 = start;
	wire start_k, start_r, start_ctl0, start_ctl1, start_fnl, start_fnm, start_fhl, start_fhm;
	wire start_curl, start_curh, start_rowl, start_rowh, start_nr, start_strl, start_strh, start_up;
	assign start_k = start_t0;
	assign start_r = start_t0;
	assign start_ctl0 = start_t0;
	assign start_ctl1 = start_t0;
	assign start_fnl = start_t0;
	assign start_fnm = start_t0;
	assign start_fhl = start_t0;
	assign start_fhm = start_t0;
	assign start_curl = start_t1;
	assign start_curh = start_t1;
	assign start_rowl = start_t1;
	assign start_rowh = start_t1;
	assign start_nr = start_t1;
	assign start_strl = start_t1;
	assign start_strh = start_t1;
	assign start_up = start_t1;

	wire abort_t1, abort_slow;
	assign abort_t1 = abort;
	assign abort_slow = abort;
	wire abort_ctl, abort_used, abort_rsp_in, abort_rsp_k0, abort_rsp_k1, abort_rsp_e0, abort_rsp_e1;
	wire abort_lfifo0, abort_lfifo1;
	assign abort_ctl = abort;
	assign abort_used = abort;
	assign abort_rsp_in = abort;
	assign abort_rsp_k0 = abort;
	assign abort_rsp_k1 = abort;
	assign abort_rsp_e0 = abort;
	assign abort_rsp_e1 = abort;
	assign abort_lfifo0 = abort;
	assign abort_lfifo1 = abort;

	/* Fast single-LUT4 aborts directly from frame_start/enable_q_ab0/enable/clear (Rule 1 <= 3 LUTs, no shared sub-LUT). */
	wire abort_row_end, abort_act, abort_sum_l, abort_sum_h;
	wire abort_w_l, abort_w_h, abort_x, abort_row, abort_idx, abort_sp;
	assign abort_row_end = |(((16'hFFAE) >> ({clear, enable, enable_q_ab0, frame_start})) & 1'b1);
	assign abort_act = |(((16'hFFAE) >> ({clear, enable, enable_q_ab0, frame_start})) & 1'b1);
	assign abort_sum_l = |(((16'hFFAE) >> ({clear, enable, enable_q_ab0, frame_start})) & 1'b1);
	assign abort_sum_h = |(((16'hFFAE) >> ({clear, enable, enable_q_ab0, frame_start})) & 1'b1);
	assign abort_w_l = |(((16'hFFAE) >> ({clear, enable, enable_q_ab0, frame_start})) & 1'b1);
	assign abort_w_h = |(((16'hFFAE) >> ({clear, enable, enable_q_ab0, frame_start})) & 1'b1);
	assign abort_x = |(((16'hFFAE) >> ({clear, enable, enable_q_ab0, frame_start})) & 1'b1);
	assign abort_row = |(((16'hFFAE) >> ({clear, enable, enable_q_ab0, frame_start})) & 1'b1);
	assign abort_idx = |(((16'hFFAE) >> ({clear, enable, enable_q_ab0, frame_start})) & 1'b1);
	assign abort_sp = |(((16'hFFAE) >> ({clear, enable, enable_q_ab0, frame_start})) & 1'b1);

	wire fmt_is16_ll, fmt_is16_lh, fmt_is16_ml, fmt_is16_mh, fmt_is16_n, fmt_is16_c;
	assign fmt_is16_ll = |(((4'b0100) >> ({format[1], format[0]})) & 1'b1);
	assign fmt_is16_lh = |(((4'b0100) >> ({format[1], format[0]})) & 1'b1);
	assign fmt_is16_ml = |(((4'b0100) >> ({format[1], format[0]})) & 1'b1);
	assign fmt_is16_mh = |(((4'b0100) >> ({format[1], format[0]})) & 1'b1);
	assign fmt_is16_n = |(((4'b0100) >> ({format[1], format[0]})) & 1'b1);
	assign fmt_is16_c = |(((4'b0100) >> ({format[1], format[0]})) & 1'b1);

	wire [15:0] fb_w_c0, fb_w_c1, fb_w_nl0, fb_w_nl1, fb_w_ff, fb_h_c0, fb_h_c1;
	genvar gfb;
	generate
		for (gfb = 0; gfb < 16; gfb = gfb + 1) begin : g_fb_buf
			assign fb_w_c0[gfb] = fb_size[gfb];
			assign fb_w_c1[gfb] = fb_size[gfb];
			assign fb_w_nl0[gfb] = fb_size[gfb];
			assign fb_w_nl1[gfb] = fb_size[gfb];
			assign fb_w_ff[gfb] = fb_size[gfb];
			assign fb_h_c0[gfb] = fb_size[16 + gfb];
			assign fb_h_c1[gfb] = fb_size[16 + gfb];
		end
	endgenerate
`elsif SYNTH_ASIC
	wire [14:0] abort_v;
	genvar gav;
	generate
		for (gav = 0; gav < 15; gav = gav + 1) begin : g_abv
			assign abort_v[gav] = frame_start || (enable_q_ab[gav] && !enable) || clear;
		end
	endgenerate
	wire abort = abort_v[0];
	wire start = frame_start && enable && !clear;
	wire en_nclr = enable && !clear;
	reg [15:0] start_d1;
	reg [7:0] start_d2;
	reg [1:0] frame_nz_d1;
	reg [3:0] fmt_16_d1;
	reg [4:0] rb_lo_nz32_d1, rb_lo_nz16_d1;
	reg abort_d1_l0, abort_d1_l1, abort_d1_l2, abort_d1_err, abort_d1_used, abort_d1_nr, abort_d1_up0, abort_d1_up1, abort_d1_k0, abort_d1_k1, abort_d1_r0, abort_d1_r1;
	reg [4:0] abort_d1_of;
	reg [11:0] abort_d1_acc;
	reg [3:0] abort_d2_sl;
	reg [2:0] abort_d2_sr;
	reg [11:0] abort_d2_up;

	wire fs_iss = frame_start;
	wire clr_iss = clear, clr_err = clear;
	wire en_iss = enable;
	wire abort_ctl = abort_v[0], abort_rsp_in = abort_v[12], abort_rsp_in1 = abort_v[13];
	wire fmt_is16_ll = fmt_16_d1[0], fmt_is16_lh = fmt_16_d1[1];
	wire fmt_is16_ml = fmt_16_d1[2], fmt_is16_mh = fmt_16_d1[3];
	wire fmt_is16_n  = fmt_16_d1[2], fmt_is16_c  = fmt_16_d1[0];
	wire [15:0] fb_w_c0 = fb_size[15:0], fb_w_c1 = fb_size[15:0];
	wire [15:0] fb_w_nl0 = fb_size[15:0], fb_w_nl1 = fb_size[15:0], fb_w_ff = fb_size[15:0];
	wire [15:0] fb_h_c0 = fb_size[31:16], fb_h_c1 = fb_size[31:16];
`else
	wire fs_iss = frame_start;
	wire clr_iss = clear, clr_k = clear, clr_r = clear;
	wire clr_ctl0 = clear, clr_ctl1 = clear, clr_used = clear, clr_eq = clear, clr_rql = clear, clr_rqh = clear;
	wire clr_curl = clear, clr_curh = clear, clr_rowl = clear, clr_rowh = clear;
	wire clr_nr = clear, clr_strl = clear, clr_strh = clear, clr_err = clear;
	wire en_iss = enable;
	wire abort = frame_start || (enable_q && !enable) || clear;
	wire start = frame_start && enable && !clear;
	wire start_k = start, start_r = start, start_ctl0 = start, start_ctl1 = start;
	wire start_fnl = start, start_fnm = start, start_fhl = start, start_fhm = start;
	wire start_curl = start, start_curh = start, start_rowl = start, start_rowh = start;
	wire start_nr = start, start_strl = start, start_strh = start, start_up = start;
	wire abort_ctl = abort, abort_used = abort, abort_rsp_in = abort, abort_rsp_k0 = abort, abort_rsp_k1 = abort;
	wire abort_rsp_e0 = abort, abort_rsp_e1 = abort, abort_lfifo0 = abort, abort_lfifo1 = abort;
	wire abort_row_end = abort, abort_act = abort, abort_sum_l = abort, abort_sum_h = abort;
	wire abort_w_l = abort, abort_w_h = abort, abort_x = abort, abort_row = abort, abort_idx = abort, abort_sp = abort;
	wire abort_t1 = abort, abort_slow = abort;
	wire fmt_is16_ll = (format == 2'd2), fmt_is16_lh = (format == 2'd2);
	wire fmt_is16_ml = (format == 2'd2), fmt_is16_mh = (format == 2'd2);
	wire fmt_is16_n = (format == 2'd2), fmt_is16_c = (format == 2'd2);
	wire [15:0] fb_w_c0 = fb_size[15:0], fb_w_c1 = fb_size[15:0];
	wire [15:0] fb_w_nl0 = fb_size[15:0], fb_w_nl1 = fb_size[15:0], fb_w_ff = fb_size[15:0];
	wire [15:0] fb_h_c0 = fb_size[31:16], fb_h_c1 = fb_size[31:16];
`endif
	reg [6:0] epoch;
	reg [6:0] tag_q;
	assign req_tag = {1'b0, tag_q};
	reg [1:0] f_fmt;
	assign active_fmt = f_fmt;

	/* The frame's parameters. */
	reg [13:0] f_stride_lo;
	reg [AW-1:14] f_stride_hi;
	wire [AW-1:0] f_stride = {f_stride_hi, f_stride_lo};
	reg [15:0] f_w, f_h;
	reg f_16, f_16_lo0, f_16_lo1, f_16_hi0, f_16_hi1;
	localparam RB16_W = 17 - LINE_SHIFT;
	localparam RB32_W = 18 - LINE_SHIFT;
	localparam integer FX_NL      = (640 * 4) / LINE_BYTES;
	localparam [15:0]  FX_NL_LAST = FX_NL - 1;
	localparam [15:0]  FX_NL_M2   = FX_NL - 2;
	localparam [15:0]  FX_H_LAST  = 16'd479;
	localparam [15:0]  FX_H_M2    = 16'd478;
	localparam [15:0]  FX_W_LAST  = 16'd639;
	localparam [15:0]  FX_W_M2    = 16'd638;
	localparam integer RK_W       = (FIXED_VGA != 0) ? ((LINE_BYTES >= 64) ? 6 : 7) : 16;
	localparam integer RR_W       = (FIXED_VGA != 0) ? 9 : 16;
	localparam integer UX_W       = (FIXED_VGA != 0) ? 10 : 16;
	localparam integer UR_W       = (FIXED_VGA != 0) ? 9 : 16;

	wire [15:0] calc_nl_last, calc_nl_m2;
	wire nl_is_1;
	wire [15:0] row_co_unused_v;
	generate
	if (FIXED_VGA != 0) begin : g_nl_fx
		assign calc_nl_last = FX_NL_LAST;
		assign calc_nl_m2   = FX_NL_M2;
		assign nl_is_1      = 1'b0;
		assign row_co_unused_v = 16'd0;
	end else begin : g_nl_var
		wire [15:0] rb_hi_32 = {{(16 - RB32_W){1'b0}}, fb_w_nl0[15:LINE_SHIFT-2]};
		wire [15:0] rb_hi_16 = {{(16 - RB16_W){1'b0}}, fb_w_nl1[15:LINE_SHIFT-1]};
		wire rb_lo_nz_32 = |fb_w_nl0[LINE_SHIFT-3:0];
		wire rb_lo_nz_16 = |fb_w_nl1[LINE_SHIFT-2:0];
		wire [15:0] rb_hi_32_m1, rb_hi_32_m2, rb_hi_16_m1, rb_hi_16_m2;
		am_sub #(.W(16)) s_r32_1 (.a(rb_hi_32), .b(16'd1), .bi(1'b0), .d(rb_hi_32_m1), .bo(row_co_unused_v[0]));
		am_sub #(.W(16)) s_r32_2 (.a(rb_hi_32), .b(16'd2), .bi(1'b0), .d(rb_hi_32_m2), .bo(row_co_unused_v[1]));
		am_sub #(.W(16)) s_r16_1 (.a(rb_hi_16), .b(16'd1), .bi(1'b0), .d(rb_hi_16_m1), .bo(row_co_unused_v[2]));
		am_sub #(.W(16)) s_r16_2 (.a(rb_hi_16), .b(16'd2), .bi(1'b0), .d(rb_hi_16_m2), .bo(row_co_unused_v[3]));
		assign row_co_unused_v[15:4] = 12'd0;
`ifdef SYNTH_KINTEX7
		wire lnz32_ll, lnz32_lh, lnz32_ml, lnz32_mh;
		wire lnz16_ll, lnz16_lh, lnz16_ml, lnz16_mh;
		LUT1 #(.INIT(2'b10)) u_lnz32_ll (.I0(rb_lo_nz_32), .O(lnz32_ll));
		LUT1 #(.INIT(2'b10)) u_lnz32_lh (.I0(rb_lo_nz_32), .O(lnz32_lh));
		LUT1 #(.INIT(2'b10)) u_lnz32_ml (.I0(rb_lo_nz_32), .O(lnz32_ml));
		LUT1 #(.INIT(2'b10)) u_lnz32_mh (.I0(rb_lo_nz_32), .O(lnz32_mh));
		LUT1 #(.INIT(2'b10)) u_lnz16_ll (.I0(rb_lo_nz_16), .O(lnz16_ll));
		LUT1 #(.INIT(2'b10)) u_lnz16_lh (.I0(rb_lo_nz_16), .O(lnz16_lh));
		LUT1 #(.INIT(2'b10)) u_lnz16_ml (.I0(rb_lo_nz_16), .O(lnz16_ml));
		LUT1 #(.INIT(2'b10)) u_lnz16_mh (.I0(rb_lo_nz_16), .O(lnz16_mh));
`elsif SYNTH_KINTEX_ULTRASCALE
		wire lnz32_ll, lnz32_lh, lnz32_ml, lnz32_mh;
		wire lnz16_ll, lnz16_lh, lnz16_ml, lnz16_mh;
		assign lnz32_ll = rb_lo_nz_32;
		assign lnz32_lh = rb_lo_nz_32;
		assign lnz32_ml = rb_lo_nz_32;
		assign lnz32_mh = rb_lo_nz_32;
		assign lnz16_ll = rb_lo_nz_16;
		assign lnz16_lh = rb_lo_nz_16;
		assign lnz16_ml = rb_lo_nz_16;
		assign lnz16_mh = rb_lo_nz_16;
`else
		wire lnz32_ll = rb_lo_nz_32, lnz32_lh = rb_lo_nz_32;
		wire lnz32_ml = rb_lo_nz_32, lnz32_mh = rb_lo_nz_32;
		wire lnz16_ll = rb_lo_nz_16, lnz16_lh = rb_lo_nz_16;
		wire lnz16_ml = rb_lo_nz_16, lnz16_mh = rb_lo_nz_16;
`endif
		wire [15:0] nl_last_32 = {lnz32_lh ? rb_hi_32[15:8]    : rb_hi_32_m1[15:8], lnz32_ll ? rb_hi_32[7:0]    : rb_hi_32_m1[7:0]};
		wire [15:0] nl_last_16 = {lnz16_lh ? rb_hi_16[15:8]    : rb_hi_16_m1[15:8], lnz16_ll ? rb_hi_16[7:0]    : rb_hi_16_m1[7:0]};
		wire [15:0] nl_m2_32   = {lnz32_mh ? rb_hi_32_m1[15:8] : rb_hi_32_m2[15:8], lnz32_ml ? rb_hi_32_m1[7:0] : rb_hi_32_m2[7:0]};
		wire [15:0] nl_m2_16   = {lnz16_mh ? rb_hi_16_m1[15:8] : rb_hi_16_m2[15:8], lnz16_ml ? rb_hi_16_m1[7:0] : rb_hi_16_m2[7:0]};
		assign calc_nl_last = {(nfx16 && fmt_is16_lh) ? nl_last_16[15:8] : nl_last_32[15:8], (nfx16 && fmt_is16_ll) ? nl_last_16[7:0] : nl_last_32[7:0]};
		assign calc_nl_m2   = {(nfx16 && fmt_is16_mh) ? nl_m2_16[15:8]   : nl_m2_32[15:8],   (nfx16 && fmt_is16_ml) ? nl_m2_16[7:0]   : nl_m2_32[7:0]};
		wire nl_is_1_32 = ~(|rb_hi_32) || (~(|(rb_hi_32 ^ 16'd1)) && !rb_lo_nz_32);
		wire nl_is_1_16 = ~(|rb_hi_16) || (~(|(rb_hi_16 ^ 16'd1)) && !rb_lo_nz_16);
		assign nl_is_1 = (nfx16 && fmt_is16_n) ? nl_is_1_16 : nl_is_1_32;
	end
	endgenerate

	/* Requests. */
	reg rq_active;
	(* extract_reset = "no" *) reg [RK_W-1:0] rq_k;
	(* extract_reset = "no" *) reg [RR_W-1:0] rq_row;
	reg k_is_nl_r, row_is_last_r;
	reg [15:0] f_nl;
	reg [15:0] rq_row_line_lo;
	reg [AW-1:16] rq_row_line_hi;
	wire [AW-1:0] rq_row_line = {rq_row_line_hi, rq_row_line_lo};
	reg [15:0] rq_next_row_lo, rq_next_row_lo_r;
	reg [AW-1:16] rq_next_row_hi;
	wire [AW-1:0] rq_next_row_r = {rq_next_row_hi, rq_next_row_lo};
	reg [1:0] nrow_st;
	reg nrow_c16_q;

	reg [13:0] rq_cur_lo;
	reg [AW-1:14] rq_cur_hi;
	wire [AW-1:0] rq_cur = {rq_cur_hi, rq_cur_lo};

	reg [13:0] req_line_lo;
	reg [AW-1:14] req_line_hi;
	assign req_line = {req_line_hi, req_line_lo};
	reg [LFIFO_LOG2:0] inflight;
`ifdef SYNTH_KINTEX7
	wire req_valid_iss, req_valid_take, req_valid_idle, req_valid_clrl, req_valid_clrh, req_valid_ctl;
	LUT1 #(.INIT(2'b10)) u_buf_rv_iss  (.I0(req_valid), .O(req_valid_iss));
	LUT1 #(.INIT(2'b10)) u_buf_rv_take (.I0(req_valid), .O(req_valid_take));
	LUT1 #(.INIT(2'b10)) u_buf_rv_idle (.I0(req_valid), .O(req_valid_idle));
	LUT1 #(.INIT(2'b10)) u_buf_rv_clrl (.I0(req_valid), .O(req_valid_clrl));
	LUT1 #(.INIT(2'b10)) u_buf_rv_clrh (.I0(req_valid), .O(req_valid_clrh));
	LUT1 #(.INIT(2'b10)) u_buf_rv_ctl  (.I0(req_valid), .O(req_valid_ctl));
	wire req_ready_take, req_ready_iss;
	LUT1 #(.INIT(2'b10)) u_buf_rr_take (.I0(req_ready), .O(req_ready_take));
	LUT1 #(.INIT(2'b10)) u_buf_rr_iss  (.I0(req_ready), .O(req_ready_iss));
	wire take = req_valid_take && req_ready_take;
	wire take_infl, take_used, take_ctl, take_clrl, take_clrh;
	LUT1 #(.INIT(2'b10)) u_buf_tk_infl (.I0(take), .O(take_infl));
	LUT1 #(.INIT(2'b10)) u_buf_tk_used (.I0(take), .O(take_used));
	LUT1 #(.INIT(2'b10)) u_buf_tk_ctl  (.I0(take), .O(take_ctl));
	LUT1 #(.INIT(2'b10)) u_buf_tk_clrl (.I0(take), .O(take_clrl));
	LUT1 #(.INIT(2'b10)) u_buf_tk_clrh (.I0(take), .O(take_clrh));
	wire req_v_ctl = req_valid_ctl;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire req_valid_iss, req_valid_take, req_valid_idle, req_valid_clrl, req_valid_clrh, req_valid_ctl;
	assign req_valid_iss = req_valid;
	assign req_valid_take = req_valid;
	assign req_valid_idle = req_valid;
	assign req_valid_clrl = req_valid;
	assign req_valid_clrh = req_valid;
	assign req_valid_ctl = req_valid;
	wire req_ready_take, req_ready_iss;
	assign req_ready_take = req_ready;
	assign req_ready_iss = req_ready;
	wire take = req_valid_take && req_ready_take;
	wire take_infl, take_used, take_ctl, take_clrl, take_clrh;
	assign take_infl = take;
	assign take_used = take;
	assign take_ctl = take;
	assign take_clrl = take;
	assign take_clrh = take;
	wire req_v_ctl = req_valid_ctl;
`else
	wire req_valid_iss = req_valid, req_valid_idle = req_valid;
	wire req_valid_clrl = req_valid, req_valid_clrh = req_valid, req_v_ctl = req_valid;
	wire req_ready_iss = req_ready;
	wire take = req_valid && req_ready;
	wire take_infl = take, take_used = take, take_ctl = take, take_clrl = take, take_clrh = take;
`endif
	wire clr_rqline_lo = clr_rql && (!req_valid_clrl || take_clrl);
	wire clr_rqline_hi = clr_rqh && (!req_valid_clrh || take_clrh);
	wire rsp_read = rsp_valid && !rsp_write;
	localparam [LFIFO_LOG2-1:0] LFIFO_M1_LO = LFIFO - 1;
	localparam [LFIFO_LOG2-1:0] LFIFO_M2_LO = LFIFO - 2;
	reg [LFIFO_LOG2:0] used;
	reg used_ge31_r, used_ge32_r;
	wire [LFIFO_LOG2:0] used_inc, used_dec;
	wire [1:0] u_co_unused;
	am_add #(.W(LFIFO_LOG2 + 1)) a_uinc (.a(used), .b({(LFIFO_LOG2 + 1){1'b0}}), .ci(1'b1), .s(used_inc), .co(u_co_unused[0]));
	am_sub #(.W(LFIFO_LOG2 + 1)) s_udec (.a(used), .b({(LFIFO_LOG2 + 1){1'b0}}), .bi(1'b1), .d(used_dec), .bo(u_co_unused[1]));

`ifdef SYNTH_KINTEX7
	wire rq_active_iss, rq_active_done;
	LUT1 #(.INIT(2'b10)) u_buf_rqa (.I0(rq_active), .O(rq_active_iss));
	LUT1 #(.INIT(2'b10)) u_buf_rqd (.I0(rq_active), .O(rq_active_done));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire rq_active_iss, rq_active_done;
	assign rq_active_iss = rq_active;
	assign rq_active_done = rq_active;
`else
	wire rq_active_iss = rq_active;
	wire rq_active_done = rq_active;
`endif
	reg nrow_rdy_r, nrow_rdy_nr, nrow_rdy_nr2, nrow_rdy_nhi;
	wire iss_room = req_valid_iss ? (!used_ge31_r && req_ready_iss) : !used_ge32_r;
	wire issue_step = !fs_iss && !clr_iss && en_iss && rq_active_iss && (!k_is_nl_r || nrow_rdy_r) && iss_room;

	assign idle = !req_valid_idle && inflight == {(LFIFO_LOG2 + 1){1'b0}};

	/*
	 * The requests' sums: the lines in flight or waiting, the next counts
	 * (in flight, epoch, row, line of the row, the next row's first line,
	 * the line), and the last line of a row and the last row.
	 */
	wire [LFIFO_LOG2:0] infl_inc, infl_dec;
	wire [LFIFO_LOG2:0] infl_next = (take_infl && !rsp_read) ? infl_inc :
	                                (!take_infl && rsp_read) ? infl_dec : inflight;
	wire [6:0] epoch_inc;
	wire [RR_W-1:0] rq_row_inc;
	wire [RK_W-1:0] rq_k_inc;
	wire [RK_W-1:0] eff_nl_last, eff_nl_m2;
	wire [RR_W-1:0] eff_h_last, eff_h_m2;
	wire [AW-1:0] rq_cur_inc;
	wire [13:0] rq_co_unused;

	assign rq_co_unused[0] = 1'b0;
	am_add #(.W(LFIFO_LOG2 + 1)) a_infl (.a(inflight), .b({(LFIFO_LOG2 + 1){1'b0}}), .ci(1'b1), .s(infl_inc),
		.co(rq_co_unused[1]));
	am_sub #(.W(LFIFO_LOG2 + 1)) s_infl (.a(inflight), .b({(LFIFO_LOG2 + 1){1'b0}}), .bi(1'b1), .d(infl_dec),
		.bo(rq_co_unused[2]));
	am_add #(.W(7)) a_epoch (.a(epoch), .b(7'd0), .ci(1'b1), .s(epoch_inc), .co(rq_co_unused[3]));
	assign rq_co_unused[4] = 1'b0;

	wire [AW-1:0] nrow_sum_w;
	am_add #(.W(RR_W)) a_row (.a(rq_row),   .b({RR_W{1'b0}}), .ci(1'b1), .s(rq_row_inc),  .co(rq_co_unused[5]));
	am_add #(.W(RK_W)) a_k   (.a(rq_k),     .b({RK_W{1'b0}}), .ci(1'b1), .s(rq_k_inc),    .co(rq_co_unused[6]));
	generate
	if (FIXED_VGA != 0) begin : g_rq_bnd_fx
		assign eff_nl_last = FX_NL_LAST[RK_W-1:0];
		assign eff_nl_m2   = FX_NL_M2[RK_W-1:0];
		assign eff_h_last  = FX_H_LAST[RR_W-1:0];
		assign eff_h_m2    = FX_H_M2[RR_W-1:0];
		assign rq_co_unused[7] = 1'b0;
		assign rq_co_unused[8] = 1'b0;
	end else begin : g_rq_bnd_var
		wire [15:0] calc_h_last, calc_h_m2;
		reg [15:0] f_nl_last, f_nl_m2, f_h_last, f_h_m2;
		am_sub #(.W(16)) s_h  (.a(fb_h_c0), .b(16'd1), .bi(1'b0), .d(calc_h_last), .bo(rq_co_unused[7]));
		am_sub #(.W(16)) s_hm (.a(fb_h_c1), .b(16'd2), .bi(1'b0), .d(calc_h_m2),   .bo(rq_co_unused[8]));
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				f_nl_last <= 16'd0;
			else if (start_fnl)
				f_nl_last <= calc_nl_last;
		end
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				f_nl_m2 <= 16'd0;
			else if (start_fnm)
				f_nl_m2 <= calc_nl_m2;
		end
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				f_h_last <= 16'd0;
			else if (start_fhl)
				f_h_last <= calc_h_last;
		end
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				f_h_m2 <= 16'd0;
			else if (start_fhm)
				f_h_m2 <= calc_h_m2;
		end
		assign eff_nl_last = f_nl_last[RK_W-1:0];
		assign eff_nl_m2   = f_nl_m2[RK_W-1:0];
		assign eff_h_last  = f_h_last[RR_W-1:0];
		assign eff_h_m2    = f_h_m2[RR_W-1:0];
	end
	endgenerate
	am_add #(.W(AW)) a_cur (.a(rq_cur),   .b({AW{1'b0}}),    .ci(1'b1), .s(rq_cur_inc),  .co(rq_co_unused[9]));
	am_add #(.W(AW)) a_nr  (.a(rq_row_line), .b(f_stride),  .ci(1'b0), .s(nrow_sum_w),  .co(rq_co_unused[10]));
	assign rq_co_unused[13:11] = {3{nrow_c16_q}};

	wire k_is_nl = k_is_nl_r;
`ifdef SYNTH_KINTEX7
	wire k_is_nl_a0, k_is_nl_a1, k_is_nl_b0, k_is_nl_b1;
	LUT1 #(.INIT(2'b10)) u_buf_knl_a0 (.I0(k_is_nl), .O(k_is_nl_a0));
	LUT1 #(.INIT(2'b10)) u_buf_knl_a1 (.I0(k_is_nl), .O(k_is_nl_a1));
	LUT1 #(.INIT(2'b10)) u_buf_knl_b0 (.I0(k_is_nl), .O(k_is_nl_b0));
	LUT1 #(.INIT(2'b10)) u_buf_knl_b1 (.I0(k_is_nl), .O(k_is_nl_b1));
	wire issue_step_rql = issue_step, issue_step_rqh = issue_step;
	wire issue_step_curl = issue_step, issue_step_curh = issue_step;
	wire issue_step_rowl = issue_step, issue_step_rowh = issue_step;
	wire issue_step_ctla = issue_step, issue_step_ctlk = issue_step;
	wire issue_step_ctlr = issue_step, issue_step_nr = issue_step;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire k_is_nl_a0, k_is_nl_a1, k_is_nl_b0, k_is_nl_b1;
	assign k_is_nl_a0 = k_is_nl;
	assign k_is_nl_a1 = k_is_nl;
	assign k_is_nl_b0 = k_is_nl;
	assign k_is_nl_b1 = k_is_nl;
	wire issue_step_rql = issue_step, issue_step_rqh = issue_step;
	wire issue_step_curl = issue_step, issue_step_curh = issue_step;
	wire issue_step_rowl = issue_step, issue_step_rowh = issue_step;
	wire issue_step_ctla = issue_step, issue_step_ctlk = issue_step;
	wire issue_step_ctlr = issue_step, issue_step_nr = issue_step;
`elsif SYNTH_ASIC
	reg k_is_nl_a0, k_is_nl_a1, k_is_nl_a2, k_is_nl_a3, k_is_nl_b0, k_is_nl_b1, k_is_nl_b2, k_is_nl_c0, k_is_nl_c1, k_is_nl_d0, k_is_nl_d1;
	wire issue_step_ctla = issue_step_v[0], issue_step_ctlk = issue_step_v[1];
	wire issue_step_ctlk2 = issue_step_v[2], issue_step_ctlk3 = issue_step_v[3];
	wire issue_step_ctlr = issue_step_v[4], issue_step_ctlr2 = issue_step_v[5];
	wire issue_step_nr   = issue_step_v[6], issue_step_rqh  = issue_step_v[6];
	wire issue_step_rql  = issue_step_v[7];
	wire issue_step_rql2 = issue_step_v[8], issue_step_curl = issue_step_v[8];
	wire issue_step_curl2 = issue_step_v[9], issue_step_curh = issue_step_v[9];
	wire issue_step_curh2 = issue_step_v[10], issue_step_rowl = issue_step_v[10];
	wire issue_step_rowl2 = issue_step_v[11], issue_step_rowh = issue_step_v[11];
	wire issue_step_rowh2 = issue_step_v[12];
`else
	wire k_is_nl_a0 = k_is_nl;
	wire k_is_nl_a1 = k_is_nl;
	wire k_is_nl_b0 = k_is_nl;
	wire k_is_nl_b1 = k_is_nl;
	wire issue_step_rql = issue_step, issue_step_rqh = issue_step;
	wire issue_step_curl = issue_step, issue_step_curh = issue_step;
	wire issue_step_rowl = issue_step, issue_step_rowh = issue_step;
	wire issue_step_ctla = issue_step, issue_step_ctlk = issue_step;
	wire issue_step_ctlr = issue_step, issue_step_nr = issue_step;
`endif
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rq_k <= {RK_W{1'b0}};
			k_is_nl_r <= 1'b0;
		end else if (clr_k || start_k) begin
			rq_k <= {RK_W{1'b0}};
			k_is_nl_r <= (FIXED_VGA != 0) ? 1'b0 : (!clr_k && nl_is_1);
		end else if (issue_step_ctlk) begin
			if (k_is_nl_a0) begin
				rq_k <= {RK_W{1'b0}};
				k_is_nl_r <= (FIXED_VGA != 0) ? 1'b0 : ~(|eff_nl_last);
			end else begin
				rq_k <= rq_k_inc;
				k_is_nl_r <= (rq_k == eff_nl_m2);
			end
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rq_row <= {RR_W{1'b0}};
			row_is_last_r <= 1'b0;
		end else if (clr_r) begin
			rq_row <= {RR_W{1'b0}};
			row_is_last_r <= 1'b0;
		end else if (start_r) begin
			rq_row <= {RR_W{1'b0}};
			row_is_last_r <= (FIXED_VGA != 0) ? 1'b0 : ~(|(fb_h_c0 ^ 16'd1));
		end else if (issue_step_ctlr && k_is_nl_b0) begin
			rq_row <= rq_row_inc;
			row_is_last_r <= (rq_row == eff_h_m2);
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			enable_q     <= 1'b0;
			enable_q_ab0 <= 1'b0;
			enable_q_ab1 <= 1'b0;
		end else if (clr_eq) begin
			enable_q     <= 1'b0;
			enable_q_ab0 <= 1'b0;
			enable_q_ab1 <= 1'b0;
		end else begin
			enable_q     <= enable;
			enable_q_ab0 <= enable;
			enable_q_ab1 <= enable;
		end
	end

	wire l_pop;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			used        <= {(LFIFO_LOG2 + 1){1'b0}};
			used_ge31_r <= 1'b0;
			used_ge32_r <= 1'b0;
		end else if (clr_used || abort_used) begin
			used        <= {(LFIFO_LOG2 + 1){1'b0}};
			used_ge31_r <= 1'b0;
			used_ge32_r <= 1'b0;
		end else begin
			case ({take_used && (tag_q == epoch),
				l_pop
			})
			2'b10: begin
				used <= used_inc;
				used_ge31_r <= used_ge31_r || (used[LFIFO_LOG2-1:0] == LFIFO_M2_LO);
				used_ge32_r <= used_ge32_r || (used[LFIFO_LOG2-1:0] == LFIFO_M1_LO);
			end
			2'b01: begin
				used <= used_dec;
				used_ge31_r <= used_ge32_r;
				used_ge32_r <= 1'b0;
			end
			default: ;
			endcase
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			epoch <= 7'd0;
			tag_q <= 7'd0;
			f_fmt <= 2'd0;
			rq_active <= 1'b0;
			req_valid <= 1'b0;
			inflight <= {(LFIFO_LOG2 + 1){1'b0}};
			f_nl <= 16'd0;
			f_16 <= 1'b0;
			f_16_lo0 <= 1'b0;
			f_16_lo1 <= 1'b0;
			f_16_hi0 <= 1'b0;
			f_16_hi1 <= 1'b0;
		end else if (clr_ctl0) begin
			epoch <= epoch_inc;
			f_fmt <= format;
			if (!req_v_ctl || take_ctl) begin
				tag_q <= 7'd0;
				req_valid <= 1'b0;
			end
			rq_active <= 1'b0;
			inflight <= infl_next;
			f_nl <= 16'd0;
			f_16 <= 1'b0;
			f_16_lo0 <= 1'b0;
			f_16_lo1 <= 1'b0;
			f_16_hi0 <= 1'b0;
			f_16_hi1 <= 1'b0;
		end else begin
			inflight <= infl_next;
			if (!enable)
				f_fmt <= format;
			if (abort_ctl) begin
				epoch <= epoch_inc;
				rq_active <= 1'b0;
			end
			if (start_ctl0) begin
				if (take_ctl)
					req_valid <= 1'b0;
				rq_active <= fb_w_ff != 16'd0 && fb_h_c0 != 16'd0;
				f_nl <= 16'd0;
				f_fmt <= format;
				f_16 <= fmt_is16_c;
				f_16_lo0 <= fmt_is16_c;
				f_16_lo1 <= fmt_is16_c;
				f_16_hi0 <= fmt_is16_c;
				f_16_hi1 <= fmt_is16_c;
			end else if (issue_step_ctla) begin
				/* One line of the frame. */
				req_valid <= 1'b1;
				tag_q <= epoch;
				if (k_is_nl_b0 && row_is_last_r)
					rq_active <= 1'b0;
			end else if (take_ctl) begin
				req_valid <= 1'b0;
			end
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			f_w <= 16'd0;
			f_h <= 16'd0;
		end else if (clr_ctl1) begin
			f_w <= 16'd0;
			f_h <= 16'd0;
		end else if (start_ctl1) begin
			f_w <= fb_w_ff;
			f_h <= fb_h_c0;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			req_line_lo <= 14'd0;
		else if (clr_rqline_lo)
			req_line_lo <= 14'd0;
		else if (issue_step_rql)
			req_line_lo <= rq_cur_lo;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			req_line_hi <= {(AW-14){1'b0}};
		else if (clr_rqline_hi)
			req_line_hi <= {(AW-14){1'b0}};
		else if (issue_step_rqh)
			req_line_hi <= rq_cur_hi;
	end

	wire [63:0] fb_base_ext = {fb_base_hi, fb_base};
	wire [63:0] fb_stride_ext = {32'd0, fb_stride};
	wire [AW-1:0] rq_cur_src_lo = start_curl ? fb_base_ext[LINE_SHIFT +: AW] : rq_next_row_r;
	wire [AW-1:0] rq_cur_src_hi = start_curh ? fb_base_ext[LINE_SHIFT +: AW] : rq_next_row_r;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rq_cur_lo <= 14'd0;
		else if (clr_curl)
			rq_cur_lo <= 14'd0;
		else if (start_curl || issue_step_curl)
			rq_cur_lo <= (start_curl || k_is_nl_a1) ? rq_cur_src_lo[13:0] : rq_cur_inc[13:0];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rq_cur_hi <= {(AW-14){1'b0}};
		else if (clr_curh)
			rq_cur_hi <= {(AW-14){1'b0}};
		else if (start_curh || issue_step_curh)
			rq_cur_hi <= (start_curh || k_is_nl_b1) ? rq_cur_src_hi[AW-1:14] : rq_cur_inc[AW-1:14];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rq_row_line_lo <= 16'd0;
		else if (clr_rowl)
			rq_row_line_lo <= 16'd0;
		else if (start_rowl)
			rq_row_line_lo <= fb_base[LINE_SHIFT +: 16];
		else if (issue_step_rowl && k_is_nl_a1)
			rq_row_line_lo <= rq_next_row_lo_r;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rq_row_line_hi <= {(AW-16){1'b0}};
		else if (clr_rowh)
			rq_row_line_hi <= {(AW-16){1'b0}};
		else if (start_rowh)
			rq_row_line_hi <= fb_base_ext[LINE_SHIFT + 16 +: AW - 16];
		else if (issue_step_rowh && k_is_nl_b1)
			rq_row_line_hi <= rq_next_row_hi;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			nrow_st      <= 2'd0;
			nrow_c16_q   <= 1'b0;
			nrow_rdy_r   <= 1'b0;
			nrow_rdy_nr  <= 1'b0;
			nrow_rdy_nr2 <= 1'b0;
			nrow_rdy_nhi <= 1'b0;
		end else if (clr_nr || start_nr || (issue_step_nr && k_is_nl_a1)) begin
			nrow_st      <= 2'd0;
			nrow_c16_q   <= 1'b0;
			nrow_rdy_r   <= 1'b0;
			nrow_rdy_nr  <= 1'b0;
			nrow_rdy_nr2 <= 1'b0;
			nrow_rdy_nhi <= 1'b0;
		end else if (!nrow_rdy_r) begin
			nrow_rdy_r   <= 1'b1;
			nrow_rdy_nr  <= 1'b1;
			nrow_rdy_nr2 <= 1'b1;
			nrow_rdy_nhi <= 1'b1;
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rq_next_row_lo <= 16'd0;
		else if (!nrow_rdy_nr)
			rq_next_row_lo <= nrow_sum_w[15:0];
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rq_next_row_lo_r <= 16'd0;
		else if (!nrow_rdy_nr2)
			rq_next_row_lo_r <= nrow_sum_w[15:0];
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rq_next_row_hi <= {(AW-16){1'b0}};
		else if (!nrow_rdy_nhi)
			rq_next_row_hi <= nrow_sum_w[AW-1:16];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			f_stride_lo <= 14'd0;
		else if (clr_strl)
			f_stride_lo <= 14'd0;
		else if (start_strl)
			f_stride_lo <= fb_stride[LINE_SHIFT +: 14];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			f_stride_hi <= {(AW-14){1'b0}};
		else if (clr_strh)
			f_stride_hi <= {(AW-14){1'b0}};
		else if (start_strh)
			f_stride_hi <= fb_stride_ext[LINE_SHIFT + 14 +: AW - 14];
	end

	localparam NUM_L_SLICES = LW / 16;
	localparam NUM_L_GROUPS = 4;
	localparam SLICES_PER_GROUP = NUM_L_SLICES / NUM_L_GROUPS;

	/* Sliced line FIFO (Rule 2 fanout isolation for 512-bit width) */
	wire l_valid;
	wire [LW-1:0] l_data;
	wire l_in_ready = 1'b1;	/* always 1 when a response comes: the requests wait for room */
	wire keep_in = rsp_read && rsp_tag[6:0] == epoch && !abort_rsp_in;
	reg rsp_keep_ctl;
	reg [NUM_L_SLICES-1:0] rsp_keep_grp;
	reg [NUM_L_SLICES-1:0] rsp_err_grp;
	reg rsp_err_ctl;
	reg [LW-1:0] rsp_rdata_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rsp_keep_ctl <= 1'b0;
			rsp_err_ctl  <= 1'b0;
		end else if (abort_rsp_in) begin
			rsp_keep_ctl <= 1'b0;
			rsp_err_ctl  <= 1'b0;
		end else begin
			rsp_keep_ctl <= keep_in;
			rsp_err_ctl  <= keep_in && rsp_error;
		end
	end
	/* One always per register (a slice driven from two async-reset always
	 * blocks is a held set/reset flop to Vivado); slices 16 and up keep
	 * their own abort copy. */
	wire [NUM_L_SLICES-1:0] rsp_keep_grp_nx, rsp_err_grp_nx;
	genvar gg;
	generate
		for (gg = 0; gg < NUM_L_SLICES; gg = gg + 1) begin : g_rsp_grp
			wire ab_k = (gg < 16) ? abort_rsp_k0 : abort_rsp_k1;
			wire ab_e = (gg < 16) ? abort_rsp_e0 : abort_rsp_e1;
			assign rsp_keep_grp_nx[gg] = !ab_k && keep_in;
			assign rsp_err_grp_nx[gg]  = !ab_e && keep_in && rsp_error;
		end
	endgenerate
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rsp_keep_grp <= {NUM_L_SLICES{1'b0}};
		else
			rsp_keep_grp <= rsp_keep_grp_nx;
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rsp_err_grp <= {NUM_L_SLICES{1'b0}};
		else
			rsp_err_grp <= rsp_err_grp_nx;
	end
	always @(posedge clk) begin
		rsp_rdata_q <= rsp_rdata;
	end
	wire keep = rsp_keep_ctl;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			err <= 1'b0;
		else if (clr_err)
			err <= 1'b0;
		else
			err <= keep_in && rsp_error;
	end

	reg [LFIFO_LOG2:0] l_wp, l_rp, l_rp_p1;
	wire [LFIFO_LOG2:0] l_wp_next, l_rp_p1_next;
	wire [1:0] l_fifo_co_unused;
	am_add #(.W(LFIFO_LOG2 + 1)) a_lwp (.a(l_wp),    .b({(LFIFO_LOG2 + 1){1'b0}}), .ci(1'b1), .s(l_wp_next),    .co(l_fifo_co_unused[0]));
	am_add #(.W(LFIFO_LOG2 + 1)) a_lrp (.a(l_rp_p1), .b({(LFIFO_LOG2 + 1){1'b0}}), .ci(1'b1), .s(l_rp_p1_next), .co(l_fifo_co_unused[1]));

	reg l_valid_r;
	wire l_will_empty = (l_rp_p1 == l_wp);
	assign l_valid = l_valid_r;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			l_wp <= {(LFIFO_LOG2 + 1){1'b0}};
			l_rp <= {(LFIFO_LOG2 + 1){1'b0}};
		end else if (abort_lfifo0) begin
			l_wp <= {(LFIFO_LOG2 + 1){1'b0}};
			l_rp <= {(LFIFO_LOG2 + 1){1'b0}};
		end else begin
			if (keep)
				l_wp <= l_wp_next;
			if (l_pop)
				l_rp <= l_rp_p1;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			l_rp_p1 <= {{LFIFO_LOG2{1'b0}}, 1'b1};
			l_valid_r <= 1'b0;
		end else if (abort_lfifo1) begin
			l_rp_p1 <= {{LFIFO_LOG2{1'b0}}, 1'b1};
			l_valid_r <= 1'b0;
		end else begin
			if (l_pop)
				l_rp_p1 <= l_rp_p1_next;
			case ({keep, l_pop})
			2'b10: l_valid_r <= 1'b1;
			2'b01: l_valid_r <= !l_will_empty;
			default: ;
			endcase
		end
	end

`ifdef SYNTH_KINTEX7
	localparam NUM_BUFS = NUM_L_SLICES * 4;
	localparam NUM_TREE = (NUM_BUFS + 15) / 16;
	wire [NUM_BUFS-1:0] keep_b;
	wire [NUM_BUFS-1:0] l_pop_b;
	wire [NUM_BUFS-1:0] rsp_error_b;

	wire [NUM_TREE-1:0] keep_tree;
	wire [NUM_TREE-1:0] l_pop_tree;
	wire [NUM_TREE-1:0] rsp_error_tree;
	genvar gti;
	generate
		for (gti = 0; gti < NUM_TREE; gti = gti + 1) begin : g_slice_tree
			LUT1 #(.INIT(2'b10)) u_t_k (.I0(keep), .O(keep_tree[gti]));
			LUT1 #(.INIT(2'b10)) u_t_p (.I0(l_pop), .O(l_pop_tree[gti]));
			LUT1 #(.INIT(2'b10)) u_t_e (.I0(rsp_err_ctl), .O(rsp_error_tree[gti]));
		end
	endgenerate

	genvar gki;
	generate
		for (gki = 0; gki < NUM_BUFS; gki = gki + 1) begin : g_slice_bufs
			LUT1 #(.INIT(2'b10)) u_buf_k (.I0(keep_tree[gki / 16]), .O(keep_b[gki]));
			LUT1 #(.INIT(2'b10)) u_buf_p (.I0(l_pop_tree[gki / 16]), .O(l_pop_b[gki]));
			LUT1 #(.INIT(2'b10)) u_buf_e (.I0(rsp_error_tree[gki / 16]), .O(rsp_error_b[gki]));
		end
	endgenerate

	wire [LFIFO_LOG2-1:0] l_wp_tree [0:NUM_TREE-1];
	wire [LFIFO_LOG2-1:0] l_rp_tree [0:NUM_TREE-1];
	genvar gptr;
	generate
		for (gptr = 0; gptr < NUM_TREE; gptr = gptr + 1) begin : g_ptr_tree
			LUT1 #(.INIT(2'b10)) u_buf_wp0 (.I0(l_wp_next[0]), .O(l_wp_tree[gptr][0]));
			LUT1 #(.INIT(2'b10)) u_buf_wp1 (.I0(l_wp_next[1]), .O(l_wp_tree[gptr][1]));
			LUT1 #(.INIT(2'b10)) u_buf_wp2 (.I0(l_wp_next[2]), .O(l_wp_tree[gptr][2]));
			LUT1 #(.INIT(2'b10)) u_buf_wp3 (.I0(l_wp_next[3]), .O(l_wp_tree[gptr][3]));
			LUT1 #(.INIT(2'b10)) u_buf_wp4 (.I0(l_wp_next[4]), .O(l_wp_tree[gptr][4]));
			LUT1 #(.INIT(2'b10)) u_buf_rp0 (.I0(l_rp_p1[0]),   .O(l_rp_tree[gptr][0]));
			LUT1 #(.INIT(2'b10)) u_buf_rp1 (.I0(l_rp_p1[1]),   .O(l_rp_tree[gptr][1]));
			LUT1 #(.INIT(2'b10)) u_buf_rp2 (.I0(l_rp_p1[2]),   .O(l_rp_tree[gptr][2]));
			LUT1 #(.INIT(2'b10)) u_buf_rp3 (.I0(l_rp_p1[3]),   .O(l_rp_tree[gptr][3]));
			LUT1 #(.INIT(2'b10)) u_buf_rp4 (.I0(l_rp_p1[4]),   .O(l_rp_tree[gptr][4]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	/*
	 * The line FIFO in 14-bit-aligned distributed RAM (RAM32M16) banks:
	 * KU_FULL banks of 70 bits plus a tail bank (l_tail_mem) holding the
	 * remaining data bits and the line error flag, each bank with its own
	 * copy of the pointers (fanout).  The response's data is written as it
	 * came, an error response only marks its line in bit KU_REM of
	 * l_tail_mem, and that line's pixels are made 0 after the unpacker's
	 * multiplexer (32 bits, not 512).  No reset on the memories (their
	 * entries are written before they are read).
	 */
	localparam integer KU_FULL = LW / 70;
	localparam integer KU_REM  = LW - KU_FULL * 70;
	reg [LFIFO_LOG2-1:0] s_wp_e, s_rp_e;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			s_wp_e <= {LFIFO_LOG2{1'b0}};
			s_rp_e <= {LFIFO_LOG2{1'b0}};
		end else if (abort_t1) begin
			s_wp_e <= {LFIFO_LOG2{1'b0}};
			s_rp_e <= {LFIFO_LOG2{1'b0}};
		end else begin
			if (keep)
				s_wp_e <= l_wp_next[LFIFO_LOG2-1:0];
			if (l_pop)
				s_rp_e <= l_rp_p1[LFIFO_LOG2-1:0];
		end
	end
	(* ram_style = "distributed" *) reg [KU_REM:0] l_tail_mem [0:LFIFO-1];
	always @(posedge clk) begin
		if (keep)
			l_tail_mem[s_wp_e] <= {rsp_err_ctl, rsp_rdata_q[LW-1 : KU_FULL*70]};
	end
	wire [KU_REM:0] l_tail_rd = l_tail_mem[s_rp_e];
	wire l_err_ku = l_tail_rd[KU_REM];
	assign l_data[LW-1 : KU_FULL*70] = l_tail_rd[KU_REM-1:0];
`elsif SYNTH_ASIC
	wire [4:0] l_pop_v;
	wire [21:0] push_v;
	reg [7:0] rsp_keep_b;
	reg [LFIFO_LOG2-1:0] s_wp_err, s_rp_err;
	reg err_mem_lo0 [0:LFIFO-1], err_mem_lo1 [0:LFIFO-1];
	reg err_mem_hi0 [0:LFIFO-1], err_mem_hi1 [0:LFIFO-1];
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rsp_keep_b <= 8'd0;
			s_wp_err   <= {LFIFO_LOG2{1'b0}};
			s_rp_err   <= {LFIFO_LOG2{1'b0}};
		end else begin
			rsp_keep_b <= {8{keep_in_b}};
			if (abort_d1_err) begin
				s_wp_err <= {LFIFO_LOG2{1'b0}};
			end else if (rsp_keep_err) begin
				s_wp_err <= l_wp_next[LFIFO_LOG2-1:0];
			end
			if (abort_d2_sr[2]) begin
				s_rp_err <= {LFIFO_LOG2{1'b0}};
			end else if (l_pop_v[2]) begin
				s_rp_err <= l_rp_p1[LFIFO_LOG2-1:0];
			end
		end
	end
	always @(posedge clk) begin
		if (rsp_keep_err0) begin
			err_mem_lo0[s_wp_err] <= rsp_err_d2;
			err_mem_lo1[s_wp_err] <= rsp_err_d2;
		end
		if (rsp_keep_err1) begin
			err_mem_hi0[s_wp_err] <= rsp_err_d2;
			err_mem_hi1[s_wp_err] <= rsp_err_d2;
		end
	end
	wire l_err_lo0 = err_mem_lo0[s_rp_err];
	wire l_err_lo1 = err_mem_lo1[s_rp_err];
	wire l_err_hi0 = err_mem_hi0[s_rp_err];
	wire l_err_hi1 = err_mem_hi1[s_rp_err];
`else
	reg [LFIFO_LOG2-1:0] s_wp;
	reg [LFIFO_LOG2-1:0] s_rp;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			s_wp <= {LFIFO_LOG2{1'b0}};
			s_rp <= {LFIFO_LOG2{1'b0}};
		end else if (abort) begin
			s_wp <= {LFIFO_LOG2{1'b0}};
			s_rp <= {LFIFO_LOG2{1'b0}};
		end else begin
			if (keep)
				s_wp <= l_wp_next[LFIFO_LOG2-1:0];
			if (l_pop)
				s_rp <= l_rp_p1[LFIFO_LOG2-1:0];
		end
	end
`endif

`ifdef SYNTH_KINTEX7
	wire [7:0] abort_lg_tree;
	genvar galg;
	generate
		for (galg = 0; galg < 8; galg = galg + 1) begin : g_ab_lg_tree
			LUT1 #(.INIT(2'b10)) u_ab_lgt (.I0(abort_t1), .O(abort_lg_tree[galg]));
		end
	endgenerate
`endif

`ifdef SYNTH_KINTEX_ULTRASCALE
	genvar gkb;
	generate
	for (gkb = 0; gkb < KU_FULL; gkb = gkb + 1) begin : g_l_bank
		reg [LFIFO_LOG2-1:0] s_wp_b;
`ifdef SYNTH_KINTEX_ULTRASCALE
		(* max_fanout = 16 *)
`endif
		reg [LFIFO_LOG2-1:0] s_rp_b;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				s_wp_b <= {LFIFO_LOG2{1'b0}};
				s_rp_b <= {LFIFO_LOG2{1'b0}};
			end else if (abort_t1) begin
				s_wp_b <= {LFIFO_LOG2{1'b0}};
				s_rp_b <= {LFIFO_LOG2{1'b0}};
			end else begin
				if (keep)
					s_wp_b <= l_wp_next[LFIFO_LOG2-1:0];
				if (l_pop)
					s_rp_b <= l_rp_p1[LFIFO_LOG2-1:0];
			end
		end
		(* ram_style = "distributed" *) reg [69:0] l_mem [0:LFIFO-1];
		always @(posedge clk) begin
			if (keep)
				l_mem[s_wp_b] <= rsp_rdata_q[gkb*70 +: 70];
		end
		assign l_data[gkb*70 +: 70] = l_mem[s_rp_b];
	end
	endgenerate
`else
	genvar igrp;
	generate
	for (igrp = 0; igrp < NUM_L_SLICES * 4; igrp = igrp + 1) begin : g_l_grp
`ifdef SYNTH_KINTEX7
		wire abort_grp;
		LUT1 #(.INIT(2'b10)) u_ab_grp (.I0(abort_lg_tree[igrp / 16]), .O(abort_grp));
		reg [LFIFO_LOG2-1:0] s_wp_r;
		reg [LFIFO_LOG2-1:0] s_rp_r;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				s_wp_r <= {LFIFO_LOG2{1'b0}};
				s_rp_r <= {LFIFO_LOG2{1'b0}};
			end else if (abort_grp) begin
				s_wp_r <= {LFIFO_LOG2{1'b0}};
				s_rp_r <= {LFIFO_LOG2{1'b0}};
			end else begin
				if (keep_b[igrp])
					s_wp_r <= l_wp_tree[igrp / 16];
				if (l_pop_b[igrp])
					s_rp_r <= l_rp_tree[igrp / 16];
			end
		end

		RAM32X1D u_ram0 (
			.WCLK(clk), .WE(keep_b[igrp]),
			.D(rsp_error_b[igrp] ? 1'b0 : rsp_rdata_q[igrp*4 + 0]),
			.A0(s_wp_r[0]), .A1(s_wp_r[1]), .A2(s_wp_r[2]), .A3(s_wp_r[3]), .A4(s_wp_r[4]),
			.DPRA0(s_rp_r[0]), .DPRA1(s_rp_r[1]), .DPRA2(s_rp_r[2]), .DPRA3(s_rp_r[3]), .DPRA4(s_rp_r[4]),
			.SPO(), .DPO(l_data[igrp*4 + 0])
		);
		RAM32X1D u_ram1 (
			.WCLK(clk), .WE(keep_b[igrp]),
			.D(rsp_error_b[igrp] ? 1'b0 : rsp_rdata_q[igrp*4 + 1]),
			.A0(s_wp_r[0]), .A1(s_wp_r[1]), .A2(s_wp_r[2]), .A3(s_wp_r[3]), .A4(s_wp_r[4]),
			.DPRA0(s_rp_r[0]), .DPRA1(s_rp_r[1]), .DPRA2(s_rp_r[2]), .DPRA3(s_rp_r[3]), .DPRA4(s_rp_r[4]),
			.SPO(), .DPO(l_data[igrp*4 + 1])
		);
		RAM32X1D u_ram2 (
			.WCLK(clk), .WE(keep_b[igrp]),
			.D(rsp_error_b[igrp] ? 1'b0 : rsp_rdata_q[igrp*4 + 2]),
			.A0(s_wp_r[0]), .A1(s_wp_r[1]), .A2(s_wp_r[2]), .A3(s_wp_r[3]), .A4(s_wp_r[4]),
			.DPRA0(s_rp_r[0]), .DPRA1(s_rp_r[1]), .DPRA2(s_rp_r[2]), .DPRA3(s_rp_r[3]), .DPRA4(s_rp_r[4]),
			.SPO(), .DPO(l_data[igrp*4 + 2])
		);
		RAM32X1D u_ram3 (
			.WCLK(clk), .WE(keep_b[igrp]),
			.D(rsp_error_b[igrp] ? 1'b0 : rsp_rdata_q[igrp*4 + 3]),
			.A0(s_wp_r[0]), .A1(s_wp_r[1]), .A2(s_wp_r[2]), .A3(s_wp_r[3]), .A4(s_wp_r[4]),
			.DPRA0(s_rp_r[0]), .DPRA1(s_rp_r[1]), .DPRA2(s_rp_r[2]), .DPRA3(s_rp_r[3]), .DPRA4(s_rp_r[4]),
			.SPO(), .DPO(l_data[igrp*4 + 3])
		);
`else
		reg [3:0] grp_mem [0:LFIFO-1];
		always @(posedge clk) begin
			if (rsp_keep_grp[igrp / 4])
				grp_mem[s_wp] <= rsp_err_grp[igrp / 4] ? 4'd0 : rsp_rdata_q[igrp*4 +: 4];
		end
		assign l_data[igrp*4 +: 4] = grp_mem[s_rp];
`endif
	end
	endgenerate
`endif

	wire [LFIFO_LOG2:0] lcount = {(LFIFO_LOG2 + 1){1'b0}};

	/* The unpacker. */
	reg up_active;
	reg [UR_W-1:0] up_row;
	reg [UX_W-1:0] up_x;
	reg [2:0] up_idx_lo, up_idx_hi;
	wire [5:0] up_idx = {up_idx_hi, up_idx_lo};
	/* FIXED_VGA: 32 bpp only, so the RGB565 paths are constant and trimmed. */
	wire f_16_u = (FIXED_VGA != 0) ? 1'b0 : f_16;
	wire f_16_lo0_u = (FIXED_VGA != 0) ? 1'b0 : f_16_lo0;
	wire f_16_lo1_u = (FIXED_VGA != 0) ? 1'b0 : f_16_lo1;
	wire f_16_hi0_u = (FIXED_VGA != 0) ? 1'b0 : f_16_hi0;
	wire f_16_hi1_u = (FIXED_VGA != 0) ? 1'b0 : f_16_hi1;
	wire [5:0] ppl = f_16_u ? PPL16 : PPL32;
	wire push = px_valid && px_ready;
	wire [5:0] ppl_last = f_16_u ? PPL16_LAST : PPL32_LAST;
	wire [5:0] ppl_m2   = f_16_u ? PPL16_M2   : PPL32_M2;
	wire [7:0] up_co_unused;
	wire next_is_row_end, zero_w_last;
	assign up_co_unused[7:2] = 6'd0;

	reg row_end_r;
	wire row_end = row_end_r;
	wire [UR_W-1:0] diff_h_last = up_row ^ eff_h_last;
	wire row_h_end = ~(|diff_h_last);
	reg ppl_match_r;
	wire ppl_match = ppl_match_r;

	reg [2:0] up_idx_m_lo, up_idx_m_hi;
	wire [5:0] up_idx_m = {up_idx_m_hi, up_idx_m_lo};
`ifdef SYNTH_KINTEX7
	wire row_end_pop, row_end_x, row_end_idx0, row_end_idx1, row_end_row, row_end_act;
	LUT1 #(.INIT(2'b10)) u_buf_rep  (.I0(row_end), .O(row_end_pop));
	LUT1 #(.INIT(2'b10)) u_buf_rex  (.I0(row_end), .O(row_end_x));
	LUT1 #(.INIT(2'b10)) u_buf_rei0 (.I0(row_end), .O(row_end_idx0));
	LUT1 #(.INIT(2'b10)) u_buf_rei1 (.I0(row_end), .O(row_end_idx1));
	LUT1 #(.INIT(2'b10)) u_buf_rer  (.I0(row_end), .O(row_end_row));
	LUT1 #(.INIT(2'b10)) u_buf_rea  (.I0(row_end), .O(row_end_act));
	wire abort_fw_l, abort_fw_m, abort_spx_l, abort_spx_h;
	wire abort_scan_l, abort_scan_h, abort_sw_l, abort_sw_h;
	LUT1 #(.INIT(2'b10)) u_buf_ab_fwl  (.I0(abort_slow), .O(abort_fw_l));
	LUT1 #(.INIT(2'b10)) u_buf_ab_fwm  (.I0(abort_slow), .O(abort_fw_m));
	LUT1 #(.INIT(2'b10)) u_buf_ab_spxl (.I0(abort_slow), .O(abort_spx_l));
	LUT1 #(.INIT(2'b10)) u_buf_ab_spxh (.I0(abort_slow), .O(abort_spx_h));
	LUT1 #(.INIT(2'b10)) u_buf_ab_scl  (.I0(abort_slow), .O(abort_scan_l));
	LUT1 #(.INIT(2'b10)) u_buf_ab_sch  (.I0(abort_slow), .O(abort_scan_h));
	LUT1 #(.INIT(2'b10)) u_buf_ab_swl  (.I0(abort_slow), .O(abort_sw_l));
	LUT1 #(.INIT(2'b10)) u_buf_ab_swh  (.I0(abort_slow), .O(abort_sw_h));
	wire [LINE_SHIFT-2:0] up_idx_d0a, up_idx_d0b, up_idx_d0c, up_idx_d0d;
	wire [LINE_SHIFT-2:0] up_idx_d1a, up_idx_d1b, up_idx_d1c, up_idx_d1d;
	wire [LINE_SHIFT-2:0] up_idx_d2a, up_idx_d2b, up_idx_d3a, up_idx_d3b;
	genvar gui;
	generate
		for (gui = 0; gui < LINE_SHIFT - 1; gui = gui + 1) begin : g_ui_buf
			LUT1 #(.INIT(2'b10)) u_ui0a (.I0(up_idx_m[gui]), .O(up_idx_d0a[gui]));
			LUT1 #(.INIT(2'b10)) u_ui0b (.I0(up_idx_m[gui]), .O(up_idx_d0b[gui]));
			LUT1 #(.INIT(2'b10)) u_ui0c (.I0(up_idx_m[gui]), .O(up_idx_d0c[gui]));
			LUT1 #(.INIT(2'b10)) u_ui0d (.I0(up_idx_m[gui]), .O(up_idx_d0d[gui]));
			LUT1 #(.INIT(2'b10)) u_ui1a (.I0(up_idx_m[gui]), .O(up_idx_d1a[gui]));
			LUT1 #(.INIT(2'b10)) u_ui1b (.I0(up_idx_m[gui]), .O(up_idx_d1b[gui]));
			LUT1 #(.INIT(2'b10)) u_ui1c (.I0(up_idx_m[gui]), .O(up_idx_d1c[gui]));
			LUT1 #(.INIT(2'b10)) u_ui1d (.I0(up_idx_m[gui]), .O(up_idx_d1d[gui]));
			LUT1 #(.INIT(2'b10)) u_ui2a (.I0(up_idx[gui]),   .O(up_idx_d2a[gui]));
			LUT1 #(.INIT(2'b10)) u_ui2b (.I0(up_idx[gui]),   .O(up_idx_d2b[gui]));
			LUT1 #(.INIT(2'b10)) u_ui3a (.I0(up_idx[gui]),   .O(up_idx_d3a[gui]));
			LUT1 #(.INIT(2'b10)) u_ui3b (.I0(up_idx[gui]),   .O(up_idx_d3b[gui]));
		end
	endgenerate
	wire px_valid_k7 = up_active && l_valid && !frame_start && (!enable_q_ab0 || enable) && !clear;
	assign px_valid = px_valid_k7;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire row_end_pop, row_end_x, row_end_idx0, row_end_idx1, row_end_row, row_end_act;
	assign row_end_pop = row_end;
	assign row_end_x = row_end;
	assign row_end_idx0 = row_end;
	assign row_end_idx1 = row_end;
	assign row_end_row = row_end;
	assign row_end_act = row_end;
	wire abort_fw_l, abort_fw_m, abort_spx_l, abort_spx_h;
	wire abort_scan_l, abort_scan_h, abort_sw_l, abort_sw_h;
	assign abort_fw_l = abort_slow;
	assign abort_fw_m = abort_slow;
	assign abort_spx_l = abort_slow;
	assign abort_spx_h = abort_slow;
	assign abort_scan_l = abort_slow;
	assign abort_scan_h = abort_slow;
	assign abort_sw_l = abort_slow;
	assign abort_sw_h = abort_slow;
	wire [LINE_SHIFT-2:0] up_idx_d0a, up_idx_d0b, up_idx_d0c, up_idx_d0d;
	wire [LINE_SHIFT-2:0] up_idx_d1a, up_idx_d1b, up_idx_d1c, up_idx_d1d;
	wire [LINE_SHIFT-2:0] up_idx_d2a, up_idx_d2b, up_idx_d3a, up_idx_d3b;
	genvar gui;
	generate
		for (gui = 0; gui < LINE_SHIFT - 1; gui = gui + 1) begin : g_ui_buf
			assign up_idx_d0a[gui] = up_idx_m[gui];
			assign up_idx_d0b[gui] = up_idx_m[gui];
			assign up_idx_d0c[gui] = up_idx_m[gui];
			assign up_idx_d0d[gui] = up_idx_m[gui];
			assign up_idx_d1a[gui] = up_idx_m[gui];
			assign up_idx_d1b[gui] = up_idx_m[gui];
			assign up_idx_d1c[gui] = up_idx_m[gui];
			assign up_idx_d1d[gui] = up_idx_m[gui];
			assign up_idx_d2a[gui] = up_idx[gui];
			assign up_idx_d2b[gui] = up_idx[gui];
			assign up_idx_d3a[gui] = up_idx[gui];
			assign up_idx_d3b[gui] = up_idx[gui];
		end
	endgenerate
	wire px_valid_k7 = up_active && l_valid && !frame_start && (!enable_q_ab0 || enable) && !clear;
	assign px_valid = px_valid_k7;
`elsif SYNTH_ASIC
	reg [21:0] up_active_v;
	reg [21:0] up_go_v;
	reg [3:0] o_valid_q;
	reg [2:0] ofifo_cnt;
	reg [1:0] ofifo_wp_b [0:7];
	reg [1:0] ofifo_rp_b [0:7];
	reg up_idx_p0_lo [0:15];
	reg [LINE_SHIFT-2:1] up_idx_p0_m [0:7];
	reg [1:0] up_idx_p1_lo [0:7];
	reg [LINE_SHIFT-3:2] up_idx_p1_hi [0:3];
	wire [31:0] up_px_w;
	genvar glp;
	generate
		for (glp = 0; glp < 5; glp = glp + 1) begin : g_lpop_v
			assign l_pop_v[glp] = push_v[17 + glp] && (row_end_b[0] || ppl_match_b[0]);
		end
		for (glp = 0; glp < 4; glp = glp + 1) begin : g_push_v0
			assign push_v[glp] = up_active_v[glp] && l_valid_v[0] && !abort_v[0] && up_go_v[glp];
		end
		for (glp = 4; glp < 8; glp = glp + 1) begin : g_push_v1
			assign push_v[glp] = up_active_v[glp] && l_valid_v[0] && !abort_v[2] && up_go_v[glp];
		end
		for (glp = 8; glp < 10; glp = glp + 1) begin : g_push_v2
			assign push_v[glp] = up_active_v[glp] && l_valid_v[0] && !abort_v[11] && up_go_v[glp];
		end
		for (glp = 10; glp < 16; glp = glp + 1) begin : g_push_v3
			assign push_v[glp] = up_active_v[glp] && l_valid_v[glp / 11] && !abort_v[10] && up_go_v[glp];
		end
		for (glp = 16; glp < 22; glp = glp + 1) begin : g_push_v4
			assign push_v[glp] = up_active_v[glp] && l_valid_v[1] && !abort_v[12] && up_go_v[glp];
		end
		for (glp = 0; glp < 8; glp = glp + 1) begin : g_px_lo0
			localparam [3:0] B_OFF = glp;
			assign up_px_w[glp] = l_err_lo0 ? 1'b0 : (f_16_lo0 ? l_data[{up_idx_p0_m[glp / 2], up_idx_p0_lo[glp], B_OFF}] : l_data[{up_idx_p0_m[glp / 2][LINE_SHIFT-3:1], up_idx_p0_lo[glp], 1'b0, B_OFF}]);
		end
		for (glp = 8; glp < 16; glp = glp + 1) begin : g_px_lo1
			localparam [3:0] B_OFF = glp;
			assign up_px_w[glp] = l_err_lo1 ? 1'b0 : (f_16_lo1 ? l_data[{up_idx_p0_m[glp / 2], up_idx_p0_lo[glp], B_OFF}] : l_data[{up_idx_p0_m[glp / 2][LINE_SHIFT-3:1], up_idx_p0_lo[glp], 1'b0, B_OFF}]);
		end
		for (glp = 0; glp < 4; glp = glp + 1) begin : g_px_hi0
			localparam [4:0] B_OFF = 16 + glp * 2;
			assign up_px_w[16 + glp * 2 +: 2] = (l_err_hi0 || f_16_hi0) ? 2'd0 : l_data[{up_idx_p1_hi[glp / 2], up_idx_p1_lo[glp], B_OFF} +: 2];
		end
		for (glp = 4; glp < 8; glp = glp + 1) begin : g_px_hi1
			localparam [4:0] B_OFF = 16 + glp * 2;
			assign up_px_w[16 + glp * 2 +: 2] = (l_err_hi1 || f_16_hi1) ? 2'd0 : l_data[{up_idx_p1_hi[glp / 2], up_idx_p1_lo[glp], B_OFF} +: 2];
		end
		for (glp = 0; glp < 8; glp = glp + 1) begin : g_ofifo_bank
			reg [3:0] bank [0:3];
			wire of_wr = push_v[13 + (glp / 2)];
			wire [3:0] of_we = {
				of_wr && (ofifo_wp_b[glp] == 2'd3),
				of_wr && (ofifo_wp_b[glp] == 2'd2),
				of_wr && (ofifo_wp_b[glp] == 2'd1),
				of_wr && (ofifo_wp_b[glp] == 2'd0)
			};
			always @(posedge clk) begin
				if (of_we[0]) bank[0] <= up_px_w[glp*4 +: 4];
				if (of_we[1]) bank[1] <= up_px_w[glp*4 +: 4];
				if (of_we[2]) bank[2] <= up_px_w[glp*4 +: 4];
				if (of_we[3]) bank[3] <= up_px_w[glp*4 +: 4];
			end
			assign px_data[glp*4 +: 4] = bank[ofifo_rp_b[glp]];
		end
	endgenerate
	wire pop_o0 = o_valid_q[0] && px_ready && !abort_v[0];
	wire pop_o1 = o_valid_q[1] && px_ready && !abort_v[0];
	wire pop_o2 = o_valid_q[2] && px_ready && !abort_v[0];
	wire pop_o3 = o_valid_q[3] && px_ready && !abort_v[0];
	wire [2:0] cnt_inc, cnt_dec;
	wire [1:0] ofifo_co_un;
	am_add #(.W(3)) a_ocnt (.a(ofifo_cnt), .b(3'd0), .ci(1'b1), .s(cnt_inc), .co(ofifo_co_un[0]));
	am_sub #(.W(3)) s_ocnt (.a(ofifo_cnt), .b(3'd0), .bi(1'b1), .d(cnt_dec), .bo(ofifo_co_un[1]));
	integer iof;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ofifo_cnt <= 3'd0;
			o_valid_q <= 4'd0;
			up_go_v   <= 22'h3FFFFF;
			for (iof = 0; iof < 8; iof = iof + 1) begin
				ofifo_wp_b[iof] <= 2'd0;
				ofifo_rp_b[iof] <= 2'd0;
			end
		end else begin
			if (abort_d1_of[0]) ofifo_cnt <= 3'd0;
			else if (push_v[0] && !pop_o0) ofifo_cnt <= cnt_inc;
			else if (!push_v[0] && pop_o0) ofifo_cnt <= cnt_dec;

			if (abort_v[14]) o_valid_q <= 4'd0;
			else begin
				case ({push_v[0], pop_o0})
				2'b10: o_valid_q <= 4'b1111;
				2'b01: o_valid_q <= {4{|cnt_dec}};
				default: ;
				endcase
			end

			if (abort_d1_of[1]) begin
				up_go_v[21:11] <= 11'h7FF;
			end else begin
				case ({push_v[11], pop_o1})
				2'b10: up_go_v[21:11] <= {11{!cnt_inc[2]}};
				2'b01: up_go_v[21:11] <= 11'h7FF;
				default: ;
				endcase
			end

			if (abort_d1_of[0]) begin
				up_go_v[10:0] <= 11'h7FF;
			end else begin
				case ({push_v[0], pop_o0})
				2'b10: up_go_v[7:0]  <= {8{!cnt_inc[2]}};
				2'b01: up_go_v[7:0]  <= 8'hFF;
				default: ;
				endcase
				case ({push_v[11], pop_o1})
				2'b10: up_go_v[10:8] <= {3{!cnt_inc[2]}};
				2'b01: up_go_v[10:8] <= 3'h7;
				default: ;
				endcase
			end

			for (iof = 0; iof < 6; iof = iof + 1) begin
				if (abort_d1_of[2]) ofifo_wp_b[iof] <= 2'd0;
				else if (push_v[13 + (iof / 2)]) ofifo_wp_b[iof] <= {ofifo_wp_b[iof][1] ^ ofifo_wp_b[iof][0], ~ofifo_wp_b[iof][0]};
			end
			for (iof = 6; iof < 8; iof = iof + 1) begin
				if (abort_d1_of[3]) ofifo_wp_b[iof] <= 2'd0;
				else if (push_v[16]) ofifo_wp_b[iof] <= {ofifo_wp_b[iof][1] ^ ofifo_wp_b[iof][0], ~ofifo_wp_b[iof][0]};
			end
			for (iof = 0; iof < 5; iof = iof + 1) begin
				if (abort_d1_of[3]) ofifo_rp_b[iof] <= 2'd0;
				else if (pop_o2) ofifo_rp_b[iof] <= {ofifo_rp_b[iof][1] ^ ofifo_rp_b[iof][0], ~ofifo_rp_b[iof][0]};
			end
			if (abort_d1_of[4]) ofifo_rp_b[5] <= 2'd0;
			else if (pop_o2) ofifo_rp_b[5] <= {ofifo_rp_b[5][1] ^ ofifo_rp_b[5][0], ~ofifo_rp_b[5][0]};
			for (iof = 6; iof < 8; iof = iof + 1) begin
				if (abort_d1_of[4]) ofifo_rp_b[iof] <= 2'd0;
				else if (pop_o3) ofifo_rp_b[iof] <= {ofifo_rp_b[iof][1] ^ ofifo_rp_b[iof][0], ~ofifo_rp_b[iof][0]};
			end
		end
	end
	assign px_valid = o_valid_q[0] && !abort_v[0];
	assign l_pop = l_pop_v[3];
`else
	wire row_end_pop = row_end, row_end_x = row_end;
	wire row_end_idx0 = row_end, row_end_idx1 = row_end;
	wire row_end_row = row_end, row_end_act = row_end;
	wire abort_fw_l = abort_slow, abort_fw_m = abort_slow, abort_spx_l = abort_slow, abort_spx_h = abort_slow;
	wire abort_scan_l = abort_slow, abort_scan_h = abort_slow, abort_sw_l = abort_slow, abort_sw_h = abort_slow;
	wire [LINE_SHIFT-2:0] up_idx_d0a = up_idx[LINE_SHIFT-2:0], up_idx_d0b = up_idx[LINE_SHIFT-2:0];
	wire [LINE_SHIFT-2:0] up_idx_d0c = up_idx[LINE_SHIFT-2:0], up_idx_d0d = up_idx[LINE_SHIFT-2:0];
	wire [LINE_SHIFT-2:0] up_idx_d1a = up_idx[LINE_SHIFT-2:0], up_idx_d1b = up_idx[LINE_SHIFT-2:0];
	wire [LINE_SHIFT-2:0] up_idx_d1c = up_idx[LINE_SHIFT-2:0], up_idx_d1d = up_idx[LINE_SHIFT-2:0];
	wire [LINE_SHIFT-2:0] up_idx_d2a = up_idx[LINE_SHIFT-2:0], up_idx_d2b = up_idx[LINE_SHIFT-2:0];
	wire [LINE_SHIFT-2:0] up_idx_d3a = up_idx[LINE_SHIFT-2:0], up_idx_d3b = up_idx[LINE_SHIFT-2:0];
	assign px_valid = up_active && l_valid && !abort;
`endif

	assign l_pop = push && (row_end_pop || ppl_match);
	wire [31:0] px_data_mx;
	assign px_data_mx[1:0]   = f_16_lo0_u ? l_data[{up_idx_d0a[LINE_SHIFT-2:0], 4'd0}  +: 2] : l_data[{up_idx_d0a[LINE_SHIFT-3:0], 5'd0}  +: 2];
	assign px_data_mx[3:2]   = f_16_lo0_u ? l_data[{up_idx_d0b[LINE_SHIFT-2:0], 4'd2}  +: 2] : l_data[{up_idx_d0b[LINE_SHIFT-3:0], 5'd2}  +: 2];
	assign px_data_mx[5:4]   = f_16_lo0_u ? l_data[{up_idx_d0c[LINE_SHIFT-2:0], 4'd4}  +: 2] : l_data[{up_idx_d0c[LINE_SHIFT-3:0], 5'd4}  +: 2];
	assign px_data_mx[7:6]   = f_16_lo0_u ? l_data[{up_idx_d0d[LINE_SHIFT-2:0], 4'd6}  +: 2] : l_data[{up_idx_d0d[LINE_SHIFT-3:0], 5'd6}  +: 2];
	assign px_data_mx[9:8]   = f_16_lo1_u ? l_data[{up_idx_d1a[LINE_SHIFT-2:0], 4'd8}  +: 2] : l_data[{up_idx_d1a[LINE_SHIFT-3:0], 5'd8}  +: 2];
	assign px_data_mx[11:10] = f_16_lo1_u ? l_data[{up_idx_d1b[LINE_SHIFT-2:0], 4'd10} +: 2] : l_data[{up_idx_d1b[LINE_SHIFT-3:0], 5'd10} +: 2];
	assign px_data_mx[13:12] = f_16_lo1_u ? l_data[{up_idx_d1c[LINE_SHIFT-2:0], 4'd12} +: 2] : l_data[{up_idx_d1c[LINE_SHIFT-3:0], 5'd12} +: 2];
	assign px_data_mx[15:14] = f_16_lo1_u ? l_data[{up_idx_d1d[LINE_SHIFT-2:0], 4'd14} +: 2] : l_data[{up_idx_d1d[LINE_SHIFT-3:0], 5'd14} +: 2];
	assign px_data_mx[19:16] = f_16_hi0_u ? 4'd0 : l_data[{up_idx_d2a[LINE_SHIFT-3:0], 5'd16} +: 4];
	assign px_data_mx[23:20] = f_16_hi0_u ? 4'd0 : l_data[{up_idx_d2b[LINE_SHIFT-3:0], 5'd20} +: 4];
	assign px_data_mx[27:24] = f_16_hi1_u ? 4'd0 : l_data[{up_idx_d3a[LINE_SHIFT-3:0], 5'd24} +: 4];
	assign px_data_mx[31:28] = f_16_hi1_u ? 4'd0 : l_data[{up_idx_d3b[LINE_SHIFT-3:0], 5'd28} +: 4];
`ifdef SYNTH_KINTEX_ULTRASCALE
	/* A line of an error response is shown black (its data was written as it came). */
	assign px_data = l_err_ku ? 32'd0 : px_data_mx;
`else
	assign px_data = px_data_mx;
`endif

	/* Pipelined pixel accumulator (Rule 1 & Rule 4) */
	reg [15:0] sum_px_lo, sum_px_hi;
	wire [31:0] sum_px = {sum_px_hi, sum_px_lo};
	reg sum_push, sum_push_lo, sum_push_hi;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			sum_px_lo <= 16'd0;
		end else if (abort_spx_l) begin
			sum_px_lo <= 16'd0;
		end else begin
			sum_px_lo <= px_data[15:0];
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			sum_px_hi <= 16'd0;
		end else if (abort_spx_h) begin
			sum_px_hi <= 16'd0;
		end else begin
			sum_px_hi <= px_data[31:16];
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			sum_push <= 1'b0;
			sum_push_lo <= 1'b0;
			sum_push_hi <= 1'b0;
		end else if (abort_sp) begin
			sum_push <= 1'b0;
			sum_push_lo <= 1'b0;
			sum_push_hi <= 1'b0;
		end else begin
			sum_push <= push;
			sum_push_lo <= push;
			sum_push_hi <= push;
		end
	end

	/* Halves written by their own always blocks. */
	reg [15:0] sum_acc_lo, sum_acc_hi, words_acc_lo, words_acc_hi;
	wire [31:0] sum_acc = {sum_acc_hi, sum_acc_lo};
	wire [31:0] words_acc = {words_acc_hi, words_acc_lo};
	reg sum_c16_q, words_c16_q;

	wire [31:0] sum_next, words_inc;
	wire [15:0] scan_sum_hi_p1, scan_words_hi_p1;
	wire sum_c16_w, words_c16_w;
	wire [UR_W-1:0] up_row_inc;
	wire [UX_W-1:0] up_x_inc;
	wire [5:0] up_idx_inc;
	wire [4:0] acc_co_unused;
	am_add #(.W(32))   a_sum  (.a(sum_acc),   .b(sum_px),       .ci(1'b0), .s(sum_next),   .co(acc_co_unused[3]));
	am_add #(.W(32))   a_w    (.a(words_acc), .b(32'd0),        .ci(1'b1), .s(words_inc),  .co(acc_co_unused[4]));
	am_add #(.W(UR_W)) a_urow (.a(up_row),    .b({UR_W{1'b0}}), .ci(1'b1), .s(up_row_inc), .co(acc_co_unused[0]));
	am_add #(.W(UX_W)) a_ux   (.a(up_x),      .b({UX_W{1'b0}}), .ci(1'b1), .s(up_x_inc),   .co(acc_co_unused[1]));
	am_add #(.W(6))    a_uidx (.a(up_idx),    .b(6'd0),         .ci(1'b1), .s(up_idx_inc), .co(acc_co_unused[2]));
	assign sum_c16_w = 1'b0;
	assign words_c16_w = 1'b0;
	assign scan_sum_hi_p1 = sum_acc[31:16];
	assign scan_words_hi_p1 = words_acc[31:16];
	wire unused_dma_sum_top = sum_c16_q ^ words_c16_q;

	assign done = !rq_active_done && !up_active && !sum_push;

`ifdef SYNTH_KINTEX7
	wire push_w_lo, push_w_hi, push_up0, push_up1, push_idx_lo, push_idx_hi;
	LUT2 #(.INIT(4'h8)) u_buf_pwl   (.I0(px_valid), .I1(px_ready), .O(push_w_lo));
	LUT2 #(.INIT(4'h8)) u_buf_pwh   (.I0(px_valid), .I1(px_ready), .O(push_w_hi));
	LUT2 #(.INIT(4'h8)) u_buf_pup0  (.I0(px_valid), .I1(px_ready), .O(push_up0));
	LUT2 #(.INIT(4'h8)) u_buf_pup1  (.I0(px_valid), .I1(px_ready), .O(push_up1));
	LUT2 #(.INIT(4'h8)) u_buf_pidxl (.I0(px_valid), .I1(px_ready), .O(push_idx_lo));
	LUT2 #(.INIT(4'h8)) u_buf_pidxh (.I0(px_valid), .I1(px_ready), .O(push_idx_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire push_w_lo, push_w_hi, push_up0, push_up1, push_idx_lo, push_idx_hi;
	assign push_w_lo = |(((4'h8) >> ({px_ready, px_valid})) & 1'b1);
	assign push_w_hi = |(((4'h8) >> ({px_ready, px_valid})) & 1'b1);
	assign push_up0 = |(((4'h8) >> ({px_ready, px_valid})) & 1'b1);
	assign push_up1 = |(((4'h8) >> ({px_ready, px_valid})) & 1'b1);
	assign push_idx_lo = |(((4'h8) >> ({px_ready, px_valid})) & 1'b1);
	assign push_idx_hi = |(((4'h8) >> ({px_ready, px_valid})) & 1'b1);
`elsif SYNTH_ASIC
	wire unused_pwb = &{1'b0, push};
`else
	wire push_w_lo = push;
	wire push_w_hi = push;
	wire push_up0 = push;
	wire push_up1 = push;
	wire push_idx_lo = push;
	wire push_idx_hi = push;
`endif

	generate
	if (FIXED_VGA != 0) begin : g_up_bnd_fx
		assign up_co_unused[0] = 1'b0;
		assign up_co_unused[1] = 1'b0;
		assign next_is_row_end = (up_x == FX_W_M2[UX_W-1:0]);
		assign zero_w_last     = 1'b0;
	end else begin : g_up_bnd_var
		wire [15:0] calc_w_last, calc_w_m2;
		reg [15:0] f_w_last, f_w_m2;
		am_sub #(.W(16)) s_w  (.a(fb_w_c0), .b(16'd1), .bi(1'b0), .d(calc_w_last), .bo(up_co_unused[0]));
		am_sub #(.W(16)) s_wm (.a(fb_w_c1), .b(16'd2), .bi(1'b0), .d(calc_w_m2),   .bo(up_co_unused[1]));
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				f_w_last <= 16'd0;
			else if (abort_fw_l)
				f_w_last <= calc_w_last;
		end
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				f_w_m2 <= 16'd0;
			else if (abort_fw_m)
				f_w_m2 <= calc_w_m2;
		end
		wire [3:0] eq_w_m2 = {
			(up_x[15:12] == f_w_m2[15:12]),
			(up_x[11:8]  == f_w_m2[11:8]),
			(up_x[7:4]   == f_w_m2[7:4]),
			(up_x[3:0]   == f_w_m2[3:0])
		};
		assign next_is_row_end = &eq_w_m2;
		assign zero_w_last     = ~(|f_w_last);
	end
	endgenerate

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			row_end_r <= 1'b0;
		end else if (abort_row_end) begin
			row_end_r <= (FIXED_VGA != 0) ? 1'b0 : ~(|(fb_w_ff ^ 16'd1));
		end else if (push) begin
			if (row_end_r)
				row_end_r <= zero_w_last;
			else
				row_end_r <= next_is_row_end;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			up_active <= 1'b0;
		else if (abort_act)
			up_active <= start_up && ((FIXED_VGA != 0) || (fb_w_ff != 16'd0 && fb_h_c0 != 16'd0));
		else if (push_up1 && row_end_act && row_h_end)
			up_active <= 1'b0;
	end

	/* Halves written by their own always blocks. */
	reg [15:0] scan_sum_lo, scan_sum_hi, scan_words_lo, scan_words_hi;
	assign scan_sum = {scan_sum_hi, scan_sum_lo};
	assign scan_words = {scan_words_hi, scan_words_lo};

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			scan_sum_lo <= 16'd0;
		else if (abort_scan_l)
			scan_sum_lo <= sum_acc[15:0];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			scan_sum_hi <= 16'd0;
		else if (abort_scan_h)
			scan_sum_hi <= sum_c16_q ? scan_sum_hi_p1 : sum_acc[31:16];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			scan_words_lo <= 16'd0;
		else if (abort_sw_l)
			scan_words_lo <= words_acc[15:0];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			scan_words_hi <= 16'd0;
		else if (abort_sw_h)
			scan_words_hi <= words_c16_q ? scan_words_hi_p1 : words_acc[31:16];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			sum_acc_lo <= 16'd0;
			sum_c16_q     <= 1'b0;
		end else if (abort_sum_l) begin
			sum_acc_lo <= 16'd0;
			sum_c16_q     <= 1'b0;
		end else if (sum_push_lo) begin
			sum_acc_lo <= sum_next[15:0];
			sum_c16_q     <= sum_c16_w;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			sum_acc_hi <= 16'd0;
		else if (abort_sum_h)
			sum_acc_hi <= 16'd0;
		else if (sum_push_hi)
			sum_acc_hi <= sum_next[31:16];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			words_acc_lo <= 16'd0;
			words_c16_q     <= 1'b0;
		end else if (abort_w_l) begin
			words_acc_lo <= 16'd0;
			words_c16_q     <= 1'b0;
		end else if (push_w_lo) begin
			words_acc_lo <= words_inc[15:0];
			words_c16_q     <= words_c16_w;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			words_acc_hi <= 16'd0;
		else if (abort_w_h)
			words_acc_hi <= 16'd0;
		else if (push_w_hi)
			words_acc_hi <= words_inc[31:16];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			up_x <= {UX_W{1'b0}};
		else if (abort_x)
			up_x <= {UX_W{1'b0}};
		else if (push_up0)
			up_x <= row_end_x ? {UX_W{1'b0}} : up_x_inc;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			up_idx_lo   <= 3'd0;
			up_idx_m_lo <= 3'd0;
			ppl_match_r   <= 1'b0;
		end else if (abort_idx) begin
			up_idx_lo   <= 3'd0;
			up_idx_m_lo <= 3'd0;
			ppl_match_r   <= 1'b0;
		end else if (push_idx_lo) begin
			up_idx_lo   <= row_end_idx0 ? 3'd0 : (ppl_match ? 3'd0 : up_idx_inc[2:0]);
			up_idx_m_lo <= row_end_idx0 ? 3'd0 : (ppl_match ? 3'd0 : up_idx_inc[2:0]);
			ppl_match_r   <= (row_end_idx0 || ppl_match) ? 1'b0 : (up_idx == ppl_m2);
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			up_idx_hi   <= 3'd0;
			up_idx_m_hi <= 3'd0;
		end else if (abort_idx) begin
			up_idx_hi   <= 3'd0;
			up_idx_m_hi <= 3'd0;
		end else if (push_idx_hi) begin
			up_idx_hi   <= row_end_idx1 ? 3'd0 : (ppl_match ? 3'd0 : up_idx_inc[5:3]);
			up_idx_m_hi <= row_end_idx1 ? 3'd0 : (ppl_match ? 3'd0 : up_idx_inc[5:3]);
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			up_row <= {UR_W{1'b0}};
		else if (abort_row)
			up_row <= {UR_W{1'b0}};
		else if (push_up1 && row_end_row)
			up_row <= up_row_inc;
	end

	wire unused_ok = &{1'b0, fb_base[LINE_SHIFT-1:0], fb_stride[LINE_SHIFT-1:0],
		rsp_tag[7], l_in_ready, up_idx[5:LINE_SHIFT-1], up_idx_m[5:LINE_SHIFT-1], row_co_unused_v, rq_co_unused,
		up_co_unused, acc_co_unused, u_co_unused, rsp_err_ctl, f_nl, f_w, f_h, ppl,
		abort_rsp_k1, abort_rsp_e1,
		unused_dma_sum_top, l_fifo_co_unused, nrow_c16_q,
		nrow_rdy_nr, nrow_rdy_nr2, nrow_rdy_nhi,
		calc_nl_last, calc_nl_m2, nl_is_1, fb_w_c0, fb_w_c1, fb_w_nl0, fb_w_nl1, fb_h_c1,
		start_fnl, start_fnm, start_fhl, start_fhm, abort_fw_l, abort_fw_m,
		fmt_is16_lh, fmt_is16_ll, fmt_is16_mh, fmt_is16_ml, fmt_is16_n, nfx16, FX_W_LAST};
endmodule

`default_nettype wire
