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
	parameter LFIFO_LOG2 = 5	/* 32 entries (ws001-p038) */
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
	output wire px_valid,
	input wire px_ready,
	output wire [31:0] px_data,
	output wire idle,
	output wire done,
	output reg err,
	output reg [31:0] scan_sum,
	output reg [31:0] scan_words,
	/* AMB client port (design §4.1) */
	output reg req_valid,
`ifdef SYNTH_ASIC
	output reg req_valid_ctl,
	output reg req_valid_tag,
	output reg req_valid_l0,
	output reg req_valid_l1,
	output reg req_valid_l2,
	output reg req_valid_l3,
`endif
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

`ifdef SYNTH_ASIC
	(* keep = "true", equivalent_register_removal = "no" *) reg [14:0] enable_q_ab;
	wire enable_q = enable_q_ab[0];
	wire enable_q_ab0 = enable_q_ab[0];
	wire enable_q_ab1 = enable_q_ab[1];
`else
	(* keep = "true", equivalent_register_removal = "no" *) reg enable_q, enable_q_ab0, enable_q_ab1;
`endif

`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) wire dma_rst_high;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h1)) u_dma_rst_inv (.I0(rst_n), .O(dma_rst_high));
`else
	wire dma_rst_high = ~rst_n;
`endif

`ifdef SYNTH_KINTEX7
	wire fs_ab_s, fs_st, fs_iss;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_fs_abs (.I0(frame_start), .O(fs_ab_s));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_fs_st  (.I0(frame_start), .O(fs_st));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_fs_iss (.I0(frame_start), .O(fs_iss));

	wire clr_t0, clr_t1, clr_ab_s, clr_st, clr_st2, clr_iss, clr_ab0, clr_ab1;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_t0  (.I0(clear), .O(clr_t0));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_t1  (.I0(clear), .O(clr_t1));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_abs (.I0(clear), .O(clr_ab_s));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_st  (.I0(clear), .O(clr_st));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_st2 (.I0(clear), .O(clr_st2));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_iss (.I0(clear), .O(clr_iss));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_ab0 (.I0(clear), .O(clr_ab0));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_ab1 (.I0(clear), .O(clr_ab1));
	wire clr_k, clr_k_b, clr_r, clr_r_b, clr_ctl0, clr_ctl1, clr_used, clr_eq;
	wire clr_rql, clr_rqh, clr_curl, clr_curh, clr_rowl, clr_rowl_b, clr_rowh, clr_nr, clr_strl, clr_strh, clr_err;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_k    (.I0(clr_t0), .O(clr_k));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_kb   (.I0(clr_t0), .O(clr_k_b));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_r    (.I0(clr_t0), .O(clr_r));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_rb   (.I0(clr_t0), .O(clr_r_b));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_ctl0 (.I0(clr_t0), .O(clr_ctl0));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_ctl1 (.I0(clr_t0), .O(clr_ctl1));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_used (.I0(clr_t0), .O(clr_used));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_eq   (.I0(clr_t0), .O(clr_eq));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_rql  (.I0(clr_t1), .O(clr_rql));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_rqh  (.I0(clr_t1), .O(clr_rqh));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_curl (.I0(clr_t1), .O(clr_curl));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_curh (.I0(clr_t1), .O(clr_curh));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_rowl (.I0(clr_t1), .O(clr_rowl));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_rowlb(.I0(clr_t1), .O(clr_rowl_b));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_rowh (.I0(clr_t1), .O(clr_rowh));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_nr   (.I0(clr_t1), .O(clr_nr));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_strl (.I0(clr_t1), .O(clr_strl));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_strh (.I0(clr_t1), .O(clr_strh));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_clr_err  (.I0(clr_t1), .O(clr_err));

	wire en_ab_s, en_st, en_iss;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_en_abs (.I0(enable), .O(en_ab_s));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_en_st  (.I0(enable), .O(en_st));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_en_iss (.I0(enable), .O(en_iss));

	wire abort = fs_ab_s || (enable_q_ab1 && !en_ab_s) || clr_ab_s;
	wire start = fs_st && en_st && !clr_st;
	wire start2;
	(* DONT_TOUCH = "TRUE" *) LUT3 #(.INIT(8'h08)) u_start2 (.I0(fs_st), .I1(en_st), .I2(clr_st2), .O(start2));

	wire start_t0, start_t1, start_t2, start_t3;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_st_t0 (.I0(start), .O(start_t0));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_st_t1 (.I0(start), .O(start_t1));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_st_t2 (.I0(start2), .O(start_t2));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_st_t3 (.I0(start2), .O(start_t3));
	wire start_k, start_k_b, start_r, start_r_b, start_ctl0, start_ctl1, start_fnl, start_fnm, start_fhl, start_fhm;
	wire start_curl, start_curh, start_rowl, start_rowl_b, start_rowh, start_nr, start_strl, start_strh, start_up;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_st_k    (.I0(start_t0), .O(start_k));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_st_kb   (.I0(start_t0), .O(start_k_b));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_st_r    (.I0(start_t0), .O(start_r));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_st_rb   (.I0(start_t0), .O(start_r_b));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_st_ctl0 (.I0(start_t0), .O(start_ctl0));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_st_ctl1 (.I0(start_t0), .O(start_ctl1));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_st_fnl  (.I0(start_t2), .O(start_fnl));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_st_fnm  (.I0(start_t2), .O(start_fnm));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_st_fhl  (.I0(start_t2), .O(start_fhl));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_st_fhm  (.I0(start_t2), .O(start_fhm));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_st_curl (.I0(start_t1), .O(start_curl));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_st_curh (.I0(start_t1), .O(start_curh));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_st_rowl (.I0(start_t1), .O(start_rowl));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_st_rowlb(.I0(start_t1), .O(start_rowl_b));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_st_rowh (.I0(start_t1), .O(start_rowh));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_st_nr   (.I0(start_t3), .O(start_nr));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_st_strl (.I0(start_t3), .O(start_strl));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_st_strh (.I0(start_t3), .O(start_strh));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'b10)) u_buf_st_up   (.I0(start_t3), .O(start_up));

	wire abort_t1, abort_slow;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ab_t1   (.I0(abort), .O(abort_t1));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ab_slow (.I0(abort), .O(abort_slow));
	wire abort_ctl, abort_used, abort_rsp_in, abort_rsp_k0, abort_rsp_k1, abort_rsp_e0, abort_rsp_e1;
	wire abort_lfifo0, abort_lfifo1;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ab_ctl    (.I0(abort), .O(abort_ctl));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ab_used   (.I0(abort), .O(abort_used));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ab_rspin  (.I0(abort), .O(abort_rsp_in));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ab_rspk0  (.I0(abort), .O(abort_rsp_k0));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ab_rspk1  (.I0(abort), .O(abort_rsp_k1));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ab_rspe0  (.I0(abort), .O(abort_rsp_e0));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ab_rspe1  (.I0(abort), .O(abort_rsp_e1));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ab_lf0    (.I0(abort), .O(abort_lfifo0));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ab_lf1    (.I0(abort), .O(abort_lfifo1));

	/* Fast single-LUT4 aborts directly from frame_start/enable_q_ab0/enable/clear (Rule 1 <= 3 LUTs, no shared sub-LUT). */
	wire abort_row_end, abort_act, abort_sum_l, abort_sum_lb, abort_sum_h, abort_sum_hb;
	wire abort_w_l, abort_w_lb, abort_w_h, abort_w_hb, abort_x, abort_xb, abort_row, abort_rowb, abort_idx, abort_sp;
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_rend (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab0), .O(abort_row_end));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_act  (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab0), .O(abort_act));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_suml (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab0), .O(abort_sum_l));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_sumlb(.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab0), .O(abort_sum_lb));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_sumh (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab0), .O(abort_sum_h));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_sumhb(.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab0), .O(abort_sum_hb));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_wl   (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab0), .O(abort_w_l));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_wlb  (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab0), .O(abort_w_lb));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_wh   (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab1), .O(abort_w_h));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_whb  (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab1), .O(abort_w_hb));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_x    (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab1), .O(abort_x));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_xb   (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab1), .O(abort_xb));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_row  (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab1), .O(abort_row));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_rowb (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab1), .O(abort_rowb));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_idx  (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab1), .O(abort_idx));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_sp   (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab1), .O(abort_sp));

	wire fmt_is16_ll, fmt_is16_lh, fmt_is16_ml, fmt_is16_mh, fmt_is16_n, fmt_is16_c;
	(* keep = "true" *) LUT2 #(.INIT(4'b0100)) u_fmt_ll (.I0(format[0]), .I1(format[1]), .O(fmt_is16_ll));
	(* keep = "true" *) LUT2 #(.INIT(4'b0100)) u_fmt_lh (.I0(format[0]), .I1(format[1]), .O(fmt_is16_lh));
	(* keep = "true" *) LUT2 #(.INIT(4'b0100)) u_fmt_ml (.I0(format[0]), .I1(format[1]), .O(fmt_is16_ml));
	(* keep = "true" *) LUT2 #(.INIT(4'b0100)) u_fmt_mh (.I0(format[0]), .I1(format[1]), .O(fmt_is16_mh));
	(* keep = "true" *) LUT2 #(.INIT(4'b0100)) u_fmt_n  (.I0(format[0]), .I1(format[1]), .O(fmt_is16_n));
	(* keep = "true" *) LUT2 #(.INIT(4'b0100)) u_fmt_c  (.I0(format[0]), .I1(format[1]), .O(fmt_is16_c));

	wire [15:0] fb_w_c0, fb_w_c1, fb_w_nl0, fb_w_nl1, fb_w_ff, fb_h_c0, fb_h_c1;
	genvar gfb;
	generate
		for (gfb = 0; gfb < 16; gfb = gfb + 1) begin : g_fb_buf
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_bw_c0  (.I0(fb_size[gfb]),      .O(fb_w_c0[gfb]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_bw_c1  (.I0(fb_size[gfb]),      .O(fb_w_c1[gfb]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_bw_nl0 (.I0(fb_size[gfb]),      .O(fb_w_nl0[gfb]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_bw_nl1 (.I0(fb_size[gfb]),      .O(fb_w_nl1[gfb]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_bw_ff  (.I0(fb_size[gfb]),      .O(fb_w_ff[gfb]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_bh_c0  (.I0(fb_size[16 + gfb]), .O(fb_h_c0[gfb]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_bh_c1  (.I0(fb_size[16 + gfb]), .O(fb_h_c1[gfb]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire fs_ab_s, fs_st, fs_iss;
	assign fs_ab_s = frame_start;
	assign fs_st = frame_start;
	assign fs_iss = frame_start;

	wire clr_t0, clr_t1, clr_ab_s, clr_st, clr_iss, clr_ab0, clr_ab1;
	assign clr_t0 = clear;
	assign clr_t1 = clear;
	assign clr_ab_s = clear;
	assign clr_st = clear;
	assign clr_iss = clear;
	assign clr_ab0 = clear;
	assign clr_ab1 = clear;
	wire clr_k = clr_t0, clr_k_b = clr_t0, clr_r = clr_t0, clr_r_b = clr_t0, clr_ctl0 = clr_t0, clr_ctl1 = clr_t0, clr_used = clr_t0, clr_eq = clr_t0;
	wire clr_rql = clr_t1, clr_rqh = clr_t1, clr_curl = clr_t1, clr_curh = clr_t1, clr_rowl = clr_t1, clr_rowl_b = clr_t1, clr_rowh = clr_t1, clr_nr = clr_t1, clr_strl = clr_t1, clr_strh = clr_t1, clr_err = clr_t1;

	wire en_ab_s, en_st, en_iss;
	assign en_ab_s = enable;
	assign en_st = enable;
	assign en_iss = enable;

	wire abort = fs_ab_s || (enable_q_ab1 && !en_ab_s) || clr_ab_s;
	wire start = fs_st && en_st && !clr_st;

	wire start_t0, start_t1, start_t2, start_t3;
	assign start_t0 = start;
	assign start_t1 = start;
	assign start_t2 = start;
	assign start_t3 = start;
	wire start_k = start_t0, start_k_b = start_t0, start_r = start_t0, start_r_b = start_t0, start_ctl0 = start_t0, start_ctl1 = start_t0, start_fnl = start_t2, start_fnm = start_t2, start_fhl = start_t2, start_fhm = start_t2;
	wire start_curl = start_t1, start_curh = start_t1, start_rowl = start_t1, start_rowl_b = start_t1, start_rowh = start_t1, start_nr = start_t3, start_strl = start_t3, start_strh = start_t3, start_up = start_t3;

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
	wire abort_row_end, abort_act, abort_sum_l, abort_sum_lb, abort_sum_h, abort_sum_hb;
	wire abort_w_l, abort_w_lb, abort_w_h, abort_w_hb, abort_x, abort_xb, abort_row, abort_rowb, abort_idx, abort_sp;
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_rend (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab0), .O(abort_row_end));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_act  (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab0), .O(abort_act));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_suml (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab0), .O(abort_sum_l));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_sumlb(.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab0), .O(abort_sum_lb));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_sumh (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab0), .O(abort_sum_h));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_sumhb(.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab0), .O(abort_sum_hb));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_wl   (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab0), .O(abort_w_l));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_wlb  (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab0), .O(abort_w_lb));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_wh   (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab1), .O(abort_w_h));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_whb  (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab1), .O(abort_w_hb));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_x    (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab1), .O(abort_x));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_xb   (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab1), .O(abort_xb));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_row  (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab1), .O(abort_row));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_rowb (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab1), .O(abort_rowb));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_idx  (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab1), .O(abort_idx));
	(* keep = "true" *) LUT4 #(.INIT(16'hFFAE)) u_ab_sp   (.I0(frame_start), .I1(enable_q_ab0), .I2(enable), .I3(clr_ab1), .O(abort_sp));

	wire fmt_is16_ll, fmt_is16_lh, fmt_is16_ml, fmt_is16_mh, fmt_is16_n, fmt_is16_c;
	(* keep = "true" *) LUT2 #(.INIT(4'b0100)) u_fmt_ll (.I0(format[0]), .I1(format[1]), .O(fmt_is16_ll));
	(* keep = "true" *) LUT2 #(.INIT(4'b0100)) u_fmt_lh (.I0(format[0]), .I1(format[1]), .O(fmt_is16_lh));
	(* keep = "true" *) LUT2 #(.INIT(4'b0100)) u_fmt_ml (.I0(format[0]), .I1(format[1]), .O(fmt_is16_ml));
	(* keep = "true" *) LUT2 #(.INIT(4'b0100)) u_fmt_mh (.I0(format[0]), .I1(format[1]), .O(fmt_is16_mh));
	(* keep = "true" *) LUT2 #(.INIT(4'b0100)) u_fmt_n  (.I0(format[0]), .I1(format[1]), .O(fmt_is16_n));
	(* keep = "true" *) LUT2 #(.INIT(4'b0100)) u_fmt_c  (.I0(format[0]), .I1(format[1]), .O(fmt_is16_c));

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
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] start_d1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] start_d2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] frame_nz_d1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] fmt_16_d1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] rb_lo_nz32_d1, rb_lo_nz16_d1;
	(* keep = "true", equivalent_register_removal = "no" *) reg abort_d1_l0, abort_d1_l1, abort_d1_l2, abort_d1_err, abort_d1_used, abort_d1_nr, abort_d1_up0, abort_d1_up1, abort_d1_k0, abort_d1_k1, abort_d1_r0, abort_d1_r1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] abort_d1_of;
	(* keep = "true", equivalent_register_removal = "no" *) reg [11:0] abort_d1_acc;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] abort_d2_sl;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] abort_d2_sr;
	(* keep = "true", equivalent_register_removal = "no" *) reg [11:0] abort_d2_up;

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
	wire clr_iss = clear, clr_k = clear, clr_k_b = clear, clr_r = clear, clr_r_b = clear;
	wire clr_ctl0 = clear, clr_ctl1 = clear, clr_used = clear, clr_eq = clear, clr_rql = clear, clr_rqh = clear;
	wire clr_curl = clear, clr_curh = clear, clr_rowl = clear, clr_rowl_b = clear, clr_rowh = clear;
	wire clr_nr = clear, clr_strl = clear, clr_strh = clear, clr_err = clear;
	wire en_iss = enable;
	wire abort = frame_start || (enable_q && !enable) || clear;
	wire start = frame_start && enable && !clear;
	wire start_k = start, start_k_b = start, start_r = start, start_r_b = start, start_ctl0 = start, start_ctl1 = start;
	wire start_fnl = start, start_fnm = start, start_fhl = start, start_fhm = start;
	wire start_curl = start, start_curh = start, start_rowl = start, start_rowl_b = start, start_rowh = start;
	wire start_nr = start, start_strl = start, start_strh = start, start_up = start;
	wire abort_ctl = abort, abort_used = abort, abort_rsp_in = abort, abort_rsp_k0 = abort, abort_rsp_k1 = abort;
	wire abort_rsp_e0 = abort, abort_rsp_e1 = abort, abort_lfifo0 = abort, abort_lfifo1 = abort;
	wire abort_row_end = abort, abort_act = abort, abort_sum_l = abort, abort_sum_lb = abort, abort_sum_h = abort, abort_sum_hb = abort;
	wire abort_w_l = abort, abort_w_lb = abort, abort_w_h = abort, abort_w_hb = abort, abort_x = abort, abort_xb = abort, abort_row = abort, abort_rowb = abort, abort_idx = abort, abort_sp = abort;
	wire abort_t1 = abort, abort_slow = abort;
	wire fmt_is16_ll = (format == 2'd2), fmt_is16_lh = (format == 2'd2);
	wire fmt_is16_ml = (format == 2'd2), fmt_is16_mh = (format == 2'd2);
	wire fmt_is16_n = (format == 2'd2), fmt_is16_c = (format == 2'd2);
	wire [15:0] fb_w_c0 = fb_size[15:0], fb_w_c1 = fb_size[15:0];
	wire [15:0] fb_w_nl0 = fb_size[15:0], fb_w_nl1 = fb_size[15:0], fb_w_ff = fb_size[15:0];
	wire [15:0] fb_h_c0 = fb_size[31:16], fb_h_c1 = fb_size[31:16];
`endif
	reg [3:0] epoch;
`ifdef SYNTH_ASIC
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] epoch_b;
`endif
	reg [3:0] tag_q;
	assign req_tag = {4'd0, tag_q};

	/* The frame's parameters. */
	reg [13:0] f_stride_lo;
	reg [AW-1:14] f_stride_hi;
	wire [AW-1:0] f_stride = {f_stride_hi, f_stride_lo};
`ifdef SYNTH_ASIC
	wire [15:0] f_w = 16'd0, f_h = 16'd0;
`else
	reg [15:0] f_w, f_h;
`endif
	(* keep = "true" *) reg f_16, f_16_lo0, f_16_lo1, f_16_hi0, f_16_hi1;
	localparam RB16_W = 17 - LINE_SHIFT;
	localparam RB32_W = 18 - LINE_SHIFT;
	wire [15:0] rb_hi_32 = {{(16 - RB32_W){1'b0}}, fb_w_nl0[15:LINE_SHIFT-2]};
	wire [15:0] rb_hi_16 = {{(16 - RB16_W){1'b0}}, fb_w_nl1[15:LINE_SHIFT-1]};
	wire rb_lo_nz_32 = |fb_w_nl0[LINE_SHIFT-3:0];
	wire rb_lo_nz_16 = |fb_w_nl1[LINE_SHIFT-2:0];
	wire [15:0] calc_nl_last, calc_nl_m2;
	wire nl_is_1;
`ifdef SYNTH_ASIC
	/* Balanced 4-bit nibble subtractors computed in parallel before format/lo_nz mux (<= 10 cmos3). */
	wire [3:0] r32_1_n0, r32_1_n1, r32_1_n2, r32_1_n3;
	wire [3:0] r16_1_n0, r16_1_n1, r16_1_n2, r16_1_n3;
	wire [3:0] r32_2_n0, r32_2_n1, r32_2_n2, r32_2_n3;
	wire [3:0] r16_2_n0, r16_2_n1, r16_2_n2, r16_2_n3;
	wire [15:0] row_co_unused_v;
	am_sub #(.W(4)) s_r32_10 (.a(rb_hi_32[3:0]),   .b(4'd1), .bi(1'b0), .d(r32_1_n0), .bo(row_co_unused_v[0]));
	am_sub #(.W(4)) s_r32_11 (.a(rb_hi_32[7:4]),   .b(4'd1), .bi(1'b0), .d(r32_1_n1), .bo(row_co_unused_v[1]));
	am_sub #(.W(4)) s_r32_12 (.a(rb_hi_32[11:8]),  .b(4'd1), .bi(1'b0), .d(r32_1_n2), .bo(row_co_unused_v[2]));
	am_sub #(.W(4)) s_r32_13 (.a(rb_hi_32[15:12]), .b(4'd1), .bi(1'b0), .d(r32_1_n3), .bo(row_co_unused_v[3]));
	wire r32b1_0 = ~(|rb_hi_32[3:0]);
	wire r32b1_1 = r32b1_0 && ~(|rb_hi_32[7:4]);
	wire r32b1_2 = r32b1_1 && ~(|rb_hi_32[11:8]);
	wire [15:0] rb_hi_32_m1 = {r32b1_2 ? r32_1_n3 : rb_hi_32[15:12], r32b1_1 ? r32_1_n2 : rb_hi_32[11:8], r32b1_0 ? r32_1_n1 : rb_hi_32[7:4], r32_1_n0};

	am_sub #(.W(4)) s_r16_10 (.a(rb_hi_16[3:0]),   .b(4'd1), .bi(1'b0), .d(r16_1_n0), .bo(row_co_unused_v[4]));
	am_sub #(.W(4)) s_r16_11 (.a(rb_hi_16[7:4]),   .b(4'd1), .bi(1'b0), .d(r16_1_n1), .bo(row_co_unused_v[5]));
	am_sub #(.W(4)) s_r16_12 (.a(rb_hi_16[11:8]),  .b(4'd1), .bi(1'b0), .d(r16_1_n2), .bo(row_co_unused_v[6]));
	am_sub #(.W(4)) s_r16_13 (.a(rb_hi_16[15:12]), .b(4'd1), .bi(1'b0), .d(r16_1_n3), .bo(row_co_unused_v[7]));
	wire r16b1_0 = ~(|rb_hi_16[3:0]);
	wire r16b1_1 = r16b1_0 && ~(|rb_hi_16[7:4]);
	wire r16b1_2 = r16b1_1 && ~(|rb_hi_16[11:8]);
	wire [15:0] rb_hi_16_m1 = {r16b1_2 ? r16_1_n3 : rb_hi_16[15:12], r16b1_1 ? r16_1_n2 : rb_hi_16[11:8], r16b1_0 ? r16_1_n1 : rb_hi_16[7:4], r16_1_n0};

	am_sub #(.W(4)) s_r32_20 (.a(rb_hi_32[3:0]),   .b(4'd2), .bi(1'b0), .d(r32_2_n0), .bo(row_co_unused_v[8]));
	am_sub #(.W(4)) s_r32_21 (.a(rb_hi_32[7:4]),   .b(4'd1), .bi(1'b0), .d(r32_2_n1), .bo(row_co_unused_v[9]));
	am_sub #(.W(4)) s_r32_22 (.a(rb_hi_32[11:8]),  .b(4'd1), .bi(1'b0), .d(r32_2_n2), .bo(row_co_unused_v[10]));
	am_sub #(.W(4)) s_r32_23 (.a(rb_hi_32[15:12]), .b(4'd1), .bi(1'b0), .d(r32_2_n3), .bo(row_co_unused_v[11]));
	wire r32b2_0 = ~(|rb_hi_32[3:1]);
	wire r32b2_1 = r32b2_0 && ~(|rb_hi_32[7:4]);
	wire r32b2_2 = r32b2_1 && ~(|rb_hi_32[11:8]);
	wire [15:0] rb_hi_32_m2 = {r32b2_2 ? r32_2_n3 : rb_hi_32[15:12], r32b2_1 ? r32_2_n2 : rb_hi_32[11:8], r32b2_0 ? r32_2_n1 : rb_hi_32[7:4], r32_2_n0};

	am_sub #(.W(4)) s_r16_20 (.a(rb_hi_16[3:0]),   .b(4'd2), .bi(1'b0), .d(r16_2_n0), .bo(row_co_unused_v[12]));
	am_sub #(.W(4)) s_r16_21 (.a(rb_hi_16[7:4]),   .b(4'd1), .bi(1'b0), .d(r16_2_n1), .bo(row_co_unused_v[13]));
	am_sub #(.W(4)) s_r16_22 (.a(rb_hi_16[11:8]),  .b(4'd1), .bi(1'b0), .d(r16_2_n2), .bo(row_co_unused_v[14]));
	am_sub #(.W(4)) s_r16_23 (.a(rb_hi_16[15:12]), .b(4'd1), .bi(1'b0), .d(r16_2_n3), .bo(row_co_unused_v[15]));
	wire r16b2_0 = ~(|rb_hi_16[3:1]);
	wire r16b2_1 = r16b2_0 && ~(|rb_hi_16[7:4]);
	wire r16b2_2 = r16b2_1 && ~(|rb_hi_16[11:8]);
	wire [15:0] rb_hi_16_m2 = {r16b2_2 ? r16_2_n3 : rb_hi_16[15:12], r16b2_1 ? r16_2_n2 : rb_hi_16[11:8], r16b2_0 ? r16_2_n1 : rb_hi_16[7:4], r16_2_n0};

	wire [15:0] nl_last_32 = {rb_lo_nz32_d1[1] ? rb_hi_32[15:8] : rb_hi_32_m1[15:8], rb_lo_nz32_d1[0] ? rb_hi_32[7:0] : rb_hi_32_m1[7:0]};
	wire [15:0] nl_last_16 = {rb_lo_nz16_d1[1] ? rb_hi_16[15:8] : rb_hi_16_m1[15:8], rb_lo_nz16_d1[0] ? rb_hi_16[7:0] : rb_hi_16_m1[7:0]};
	wire [15:0] nl_m2_32   = {rb_lo_nz32_d1[3] ? rb_hi_32_m1[15:8] : rb_hi_32_m2[15:8], rb_lo_nz32_d1[2] ? rb_hi_32_m1[7:0] : rb_hi_32_m2[7:0]};
	wire [15:0] nl_m2_16   = {rb_lo_nz16_d1[3] ? rb_hi_16_m1[15:8] : rb_hi_16_m2[15:8], rb_lo_nz16_d1[2] ? rb_hi_16_m1[7:0] : rb_hi_16_m2[7:0]};
	assign calc_nl_last = {fmt_is16_lh ? nl_last_16[15:8] : nl_last_32[15:8], fmt_is16_ll ? nl_last_16[7:0] : nl_last_32[7:0]};
	assign calc_nl_m2   = {fmt_is16_mh ? nl_m2_16[15:8]   : nl_m2_32[15:8],   fmt_is16_ml ? nl_m2_16[7:0]   : nl_m2_32[7:0]};
	wire nl_is_1_32 = ~(|rb_hi_32) || (~(|(rb_hi_32 ^ 16'd1)) && !rb_lo_nz32_d1[4]);
	wire nl_is_1_16 = ~(|rb_hi_16) || (~(|(rb_hi_16 ^ 16'd1)) && !rb_lo_nz16_d1[4]);
	assign nl_is_1 = fmt_is16_n ? nl_is_1_16 : nl_is_1_32;
`else
	wire [15:0] rb_hi_32_m1, rb_hi_32_m2, rb_hi_16_m1, rb_hi_16_m2;
	wire [15:0] row_co_unused_v;
	am_sub #(.W(16)) s_r32_1 (.a(rb_hi_32), .b(16'd1), .bi(1'b0), .d(rb_hi_32_m1), .bo(row_co_unused_v[0]));
	am_sub #(.W(16)) s_r32_2 (.a(rb_hi_32), .b(16'd2), .bi(1'b0), .d(rb_hi_32_m2), .bo(row_co_unused_v[1]));
	am_sub #(.W(16)) s_r16_1 (.a(rb_hi_16), .b(16'd1), .bi(1'b0), .d(rb_hi_16_m1), .bo(row_co_unused_v[2]));
	am_sub #(.W(16)) s_r16_2 (.a(rb_hi_16), .b(16'd2), .bi(1'b0), .d(rb_hi_16_m2), .bo(row_co_unused_v[3]));
	assign row_co_unused_v[15:4] = 12'd0;
`ifdef SYNTH_KINTEX7
	wire lnz32_ll, lnz32_lh, lnz32_ml, lnz32_mh;
	wire lnz16_ll, lnz16_lh, lnz16_ml, lnz16_mh;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_lnz32_ll (.I0(rb_lo_nz_32), .O(lnz32_ll));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_lnz32_lh (.I0(rb_lo_nz_32), .O(lnz32_lh));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_lnz32_ml (.I0(rb_lo_nz_32), .O(lnz32_ml));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_lnz32_mh (.I0(rb_lo_nz_32), .O(lnz32_mh));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_lnz16_ll (.I0(rb_lo_nz_16), .O(lnz16_ll));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_lnz16_lh (.I0(rb_lo_nz_16), .O(lnz16_lh));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_lnz16_ml (.I0(rb_lo_nz_16), .O(lnz16_ml));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_lnz16_mh (.I0(rb_lo_nz_16), .O(lnz16_mh));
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
	assign calc_nl_last = {fmt_is16_lh ? nl_last_16[15:8] : nl_last_32[15:8], fmt_is16_ll ? nl_last_16[7:0] : nl_last_32[7:0]};
	assign calc_nl_m2   = {fmt_is16_mh ? nl_m2_16[15:8]   : nl_m2_32[15:8],   fmt_is16_ml ? nl_m2_16[7:0]   : nl_m2_32[7:0]};
	wire nl_is_1_32 = ~(|rb_hi_32) || (~(|(rb_hi_32 ^ 16'd1)) && !rb_lo_nz_32);
	wire nl_is_1_16 = ~(|rb_hi_16) || (~(|(rb_hi_16 ^ 16'd1)) && !rb_lo_nz_16);
	assign nl_is_1 = fmt_is16_n ? nl_is_1_16 : nl_is_1_32;
`endif

	/* Requests. */
	reg rq_active;
	(* extract_reset = "no" *) reg [15:0] rq_k;
	(* extract_reset = "no" *) reg [15:0] rq_row;
	reg k_is_nl_r, row_is_last_r;
`ifdef SYNTH_ASIC
	wire [15:0] f_nl = 16'd0;
`else
	reg [15:0] f_nl;
`endif
	reg [15:0] rq_row_line_lo;
	reg [AW-1:16] rq_row_line_hi;
	wire [AW-1:0] rq_row_line = {rq_row_line_hi, rq_row_line_lo};
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] rq_next_row_lo, rq_next_row_lo_r;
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
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rv_iss  (.I0(req_valid), .O(req_valid_iss));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rv_take (.I0(req_valid), .O(req_valid_take));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rv_idle (.I0(req_valid), .O(req_valid_idle));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rv_clrl (.I0(req_valid), .O(req_valid_clrl));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rv_clrh (.I0(req_valid), .O(req_valid_clrh));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rv_ctl  (.I0(req_valid), .O(req_valid_ctl));
	wire req_ready_take, req_ready_iss;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rr_take (.I0(req_ready), .O(req_ready_take));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rr_iss  (.I0(req_ready), .O(req_ready_iss));
	wire take = req_valid_take && req_ready_take;
	wire take_infl, take_used, take_ctl, take_clrl, take_clrh;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_tk_infl (.I0(take), .O(take_infl));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_tk_used (.I0(take), .O(take_used));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_tk_ctl  (.I0(take), .O(take_ctl));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_tk_clrl (.I0(take), .O(take_clrl));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_tk_clrh (.I0(take), .O(take_clrh));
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
`ifdef SYNTH_ASIC
	wire req_valid_iss = req_valid, req_valid_idle = req_valid;
	wire req_v_ctl = req_valid;
	wire req_ready_iss = req_ready;
	wire take = req_valid && req_ready;
	wire take_infl = take, take_used = take, take_ctl = take;
	wire unused_clr_rq = 1'b0;
`else
	wire req_valid_iss = req_valid, req_valid_idle = req_valid;
	wire req_valid_clrl = req_valid, req_valid_clrh = req_valid, req_v_ctl = req_valid;
	wire req_ready_iss = req_ready;
	wire take = req_valid && req_ready;
	wire take_infl = take, take_used = take, take_ctl = take, take_clrl = take, take_clrh = take;
`endif
`endif
`ifndef SYNTH_ASIC
	wire clr_rqline_lo = clr_rql && (!req_valid_clrl || take_clrl);
	wire clr_rqline_hi = clr_rqh && (!req_valid_clrh || take_clrh);
`endif
	wire rsp_read = rsp_valid && !rsp_write;
	localparam [LFIFO_LOG2-1:0] LFIFO_M1_LO = LFIFO - 1;
	localparam [LFIFO_LOG2-1:0] LFIFO_M2_LO = LFIFO - 2;
	(* max_fanout = 16 *) reg [LFIFO_LOG2:0] used;
	reg used_ge31_r, used_ge32_r;
	wire [LFIFO_LOG2:0] used_inc, used_dec;
	wire [1:0] u_co_unused;
	am_add #(.W(LFIFO_LOG2 + 1)) a_uinc (.a(used), .b({(LFIFO_LOG2 + 1){1'b0}}), .ci(1'b1), .s(used_inc), .co(u_co_unused[0]));
	am_sub #(.W(LFIFO_LOG2 + 1)) s_udec (.a(used), .b({(LFIFO_LOG2 + 1){1'b0}}), .bi(1'b1), .d(used_dec), .bo(u_co_unused[1]));

`ifdef SYNTH_KINTEX7
	wire rq_active_iss, rq_active_done;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rqa (.I0(rq_active), .O(rq_active_iss));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rqd (.I0(rq_active), .O(rq_active_done));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire rq_active_iss, rq_active_done;
	assign rq_active_iss = rq_active;
	assign rq_active_done = rq_active;
`else
	wire rq_active_iss = rq_active;
	wire rq_active_done = rq_active;
`endif
	(* keep = "true", equivalent_register_removal = "no" *) reg nrow_rdy_r, nrow_rdy_nr, nrow_rdy_nr2, nrow_rdy_nhi;
	wire iss_room = req_valid_iss ? (!used_ge31_r && req_ready_iss) : !used_ge32_r;
`ifdef SYNTH_ASIC
	(* keep = "true", equivalent_register_removal = "no" *) reg [12:0] rq_active_v;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] nrow_rdy_v;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] k_is_nl_g;
	wire issue_en_w = !fs_iss && !clr_iss && en_iss && iss_room;
	wire [12:0] issue_step_v;
	genvar gis;
	generate
		for (gis = 0; gis < 13; gis = gis + 1) begin : g_iss_v
			assign issue_step_v[gis] = issue_en_w && rq_active_v[gis] && (!k_is_nl_g[gis / 5] || nrow_rdy_v[gis / 5]);
		end
	endgenerate
`else
	wire issue_step = !fs_iss && !clr_iss && en_iss && rq_active_iss && (!k_is_nl_r || nrow_rdy_r) && iss_room;
`endif

	assign idle = !req_valid_idle && inflight == {(LFIFO_LOG2 + 1){1'b0}};

	/*
	 * The requests' sums: the lines in flight or waiting, the next counts
	 * (in flight, epoch, row, line of the row, the next row's first line,
	 * the line), and the last line of a row and the last row.
	 */
	wire [LFIFO_LOG2:0] infl_inc, infl_dec;
	wire [LFIFO_LOG2:0] infl_next = (take_infl && !rsp_read) ? infl_inc :
	                                (!take_infl && rsp_read) ? infl_dec : inflight;
	wire [3:0] epoch_inc;
	wire [15:0] rq_row_inc, calc_h_last, calc_h_m2, rq_k_inc;
	(* max_fanout = 16 *) reg [15:0] f_nl_last, f_nl_m2, f_h_last, f_h_m2;
	wire [AW-1:0] rq_cur_inc;
	wire [13:0] rq_co_unused;

	assign rq_co_unused[0] = 1'b0;
	am_add #(.W(LFIFO_LOG2 + 1)) a_infl (.a(inflight), .b({(LFIFO_LOG2 + 1){1'b0}}), .ci(1'b1), .s(infl_inc),
		.co(rq_co_unused[1]));
	am_sub #(.W(LFIFO_LOG2 + 1)) s_infl (.a(inflight), .b({(LFIFO_LOG2 + 1){1'b0}}), .bi(1'b1), .d(infl_dec),
		.bo(rq_co_unused[2]));
	am_add #(.W(4)) a_epoch (.a(epoch), .b(4'd0), .ci(1'b1), .s(epoch_inc), .co(rq_co_unused[3]));
	assign rq_co_unused[4] = 1'b0;

`ifdef SYNTH_ASIC
	/* 4-bit split increments for rq_k, and 8+8 for rq_row and fb_size.h (<= 10 cmos3). */
	wire [7:0] rq_row_lo_inc, rq_row_hi_inc;
	wire [3:0] rq_k_n0, rq_k_n1, rq_k_n2, rq_k_n3;
	wire [7:0] rk_co_unused;
	am_add #(.W(8)) a_row_lo (.a(rq_row[7:0]),  .b(8'd0), .ci(1'b1), .s(rq_row_lo_inc), .co(rq_co_unused[5]));
	am_add #(.W(8)) a_row_hi (.a(rq_row[15:8]), .b(8'd0), .ci(1'b1), .s(rq_row_hi_inc), .co(rq_co_unused[6]));
	assign rq_row_inc = {(&rq_row[7:0]) ? rq_row_hi_inc : rq_row[15:8], rq_row_lo_inc};

	am_add #(.W(4)) a_k_n0 (.a(rq_k[3:0]),   .b(4'd0), .ci(1'b1), .s(rq_k_n0), .co(rk_co_unused[0]));
	am_add #(.W(4)) a_k_n1 (.a(rq_k[7:4]),   .b(4'd0), .ci(1'b1), .s(rq_k_n1), .co(rk_co_unused[1]));
	am_add #(.W(4)) a_k_n2 (.a(rq_k[11:8]),  .b(4'd0), .ci(1'b1), .s(rq_k_n2), .co(rk_co_unused[2]));
	am_add #(.W(4)) a_k_n3 (.a(rq_k[15:12]), .b(4'd0), .ci(1'b1), .s(rq_k_n3), .co(rk_co_unused[3]));
	wire k_g0 = &rq_k[3:0];
	wire k_g1 = &rq_k[7:4];
	wire k_g2 = &rq_k[11:8];
	wire k_all1_0 = k_g0;
	wire k_all1_1 = k_g0 && k_g1;
	wire k_all1_2 = k_all1_1 && k_g2;
	assign rq_k_inc = {
		k_all1_2 ? rq_k_n3 : rq_k[15:12],
		k_all1_1 ? rq_k_n2 : rq_k[11:8],
		k_all1_0 ? rq_k_n1 : rq_k[7:4],
		rq_k_n0
	};

	/* Balanced 4-bit nibble subtractors for fb_size.h -> calc_h_last / calc_h_m2 (<= 9 cmos3). */
	wire [3:0] ch_1_n0, ch_1_n1, ch_1_n2, ch_1_n3, ch_2_n0, ch_2_n1, ch_2_n2, ch_2_n3;
	am_sub #(.W(4)) s_h_n0  (.a(fb_h_c0[3:0]),   .b(4'd1), .bi(1'b0), .d(ch_1_n0), .bo(rk_co_unused[4]));
	am_sub #(.W(4)) s_h_n1  (.a(fb_h_c0[7:4]),   .b(4'd1), .bi(1'b0), .d(ch_1_n1), .bo(rk_co_unused[5]));
	am_sub #(.W(4)) s_h_n2  (.a(fb_h_c0[11:8]),  .b(4'd1), .bi(1'b0), .d(ch_1_n2), .bo(rk_co_unused[6]));
	am_sub #(.W(4)) s_h_n3  (.a(fb_h_c0[15:12]), .b(4'd1), .bi(1'b0), .d(ch_1_n3), .bo(rk_co_unused[7]));
	wire ch1_b0 = ~(|fb_h_c0[3:0]);
	wire ch1_b1 = ch1_b0 && ~(|fb_h_c0[7:4]);
	wire ch1_b2 = ch1_b1 && ~(|fb_h_c0[11:8]);
	assign calc_h_last = {ch1_b2 ? ch_1_n3 : fb_h_c0[15:12], ch1_b1 ? ch_1_n2 : fb_h_c0[11:8], ch1_b0 ? ch_1_n1 : fb_h_c0[7:4], ch_1_n0};

	wire [3:0] chm_co_un;
	am_sub #(.W(4)) s_hm_n0 (.a(fb_h_c1[3:0]),   .b(4'd2), .bi(1'b0), .d(ch_2_n0), .bo(chm_co_un[0]));
	am_sub #(.W(4)) s_hm_n1 (.a(fb_h_c1[7:4]),   .b(4'd1), .bi(1'b0), .d(ch_2_n1), .bo(chm_co_un[1]));
	am_sub #(.W(4)) s_hm_n2 (.a(fb_h_c1[11:8]),  .b(4'd1), .bi(1'b0), .d(ch_2_n2), .bo(chm_co_un[2]));
	am_sub #(.W(4)) s_hm_n3 (.a(fb_h_c1[15:12]), .b(4'd1), .bi(1'b0), .d(ch_2_n3), .bo(chm_co_un[3]));
	wire ch2_b0 = ~(|fb_h_c1[3:1]);
	wire ch2_b1 = ch2_b0 && ~(|fb_h_c1[7:4]);
	wire ch2_b2 = ch2_b1 && ~(|fb_h_c1[11:8]);
	assign calc_h_m2 = {ch2_b2 ? ch_2_n3 : fb_h_c1[15:12], ch2_b1 ? ch_2_n2 : fb_h_c1[11:8], ch2_b0 ? ch_2_n1 : fb_h_c1[7:4], ch_2_n0};
	assign rq_co_unused[7]  = (&rk_co_unused) ^ (&chm_co_un);
	assign rq_co_unused[8]  = 1'b0;
	assign rq_co_unused[9]  = 1'b0;
	assign rq_co_unused[10] = 1'b0;

	/* 2-cycle pipelined 8-bit carry-select adder for rq_next_row_r = rq_row_line + f_stride. */
	wire [7:0] nrow_b0, nrow_b1_0, nrow_b1_1, nrow_b2;
	wire [AW-25:0] nrow_b3_0, nrow_b3_1;
	wire nrow_c8, nrow_c16_0, nrow_c16_1, nrow_c24;
	wire [1:0] nrow_hi_co_un;
	am_add #(.W(8)) a_nrow_0   (.a(rq_row_line[7:0]),     .b(f_stride[7:0]),     .ci(1'b0),       .s(nrow_b0),   .co(nrow_c8));
	am_add #(.W(8)) a_nrow_1_0 (.a(rq_row_line[15:8]),    .b(f_stride[15:8]),    .ci(1'b0),       .s(nrow_b1_0), .co(nrow_c16_0));
	am_add #(.W(8)) a_nrow_1_1 (.a(rq_row_line[15:8]),    .b(f_stride[15:8]),    .ci(1'b1),       .s(nrow_b1_1), .co(nrow_c16_1));
	am_add #(.W(8)) a_nrow_2   (.a(rq_row_line[23:16]),   .b(f_stride[23:16]),   .ci(nrow_c16_q), .s(nrow_b2),   .co(nrow_c24));
	am_add #(.W(AW-24)) a_nrow_3_0 (.a(rq_row_line[AW-1:24]), .b(f_stride[AW-1:24]), .ci(1'b0), .s(nrow_b3_0), .co(nrow_hi_co_un[0]));
	am_add #(.W(AW-24)) a_nrow_3_1 (.a(rq_row_line[AW-1:24]), .b(f_stride[AW-1:24]), .ci(1'b1), .s(nrow_b3_1), .co(nrow_hi_co_un[1]));
	wire [15:0] nrow_lo_w = {nrow_c8 ? nrow_b1_1 : nrow_b1_0, nrow_b0};
	wire nrow_c16_w = nrow_c8 ? nrow_c16_1 : nrow_c16_0;
	wire [AW-1:16] nrow_hi_w = {nrow_c24 ? nrow_b3_1 : nrow_b3_0, nrow_b2};

	/* 8-bit chunks for AW-bit rq_cur increment (<= 10 cmos3). */
	wire [7:0] cur_b0, cur_b1, cur_b2;
	wire [AW-25:0] cur_b3;
	wire [2:0] cur_co_unused;
	am_add #(.W(8))     a_cur_0 (.a(rq_cur[7:0]),     .b(8'd0),            .ci(1'b1), .s(cur_b0), .co(cur_co_unused[0]));
	am_add #(.W(8))     a_cur_1 (.a(rq_cur[15:8]),    .b(8'd0),            .ci(1'b1), .s(cur_b1), .co(cur_co_unused[1]));
	am_add #(.W(8))     a_cur_2 (.a(rq_cur[23:16]),   .b(8'd0),            .ci(1'b1), .s(cur_b2), .co(cur_co_unused[2]));
	am_add #(.W(AW-24)) a_cur_3 (.a(rq_cur[AW-1:24]), .b({(AW-24){1'b0}}), .ci(1'b1), .s(cur_b3), .co(rq_co_unused[11]));
	wire cur_g0 = &rq_cur[7:0];
	wire cur_g1 = &rq_cur[15:8];
	wire cur_g2 = &rq_cur[23:16];
	wire cur_a1 = cur_g0 && cur_g1;
	wire cur_a2 = cur_a1 && cur_g2;
	assign rq_cur_inc = {
		cur_a2 ? cur_b3 : rq_cur[AW-1:24],
		cur_a1 ? cur_b2 : rq_cur[23:16],
		cur_g0 ? cur_b1 : rq_cur[15:8],
		cur_b0
	};
	assign rq_co_unused[12] = &cur_co_unused;
	assign rq_co_unused[13] = &nrow_hi_co_un;
`else
	wire [AW-1:0] nrow_sum_w;
	am_add #(.W(16)) a_row (.a(rq_row),   .b(16'd0),        .ci(1'b1), .s(rq_row_inc),  .co(rq_co_unused[5]));
	am_add #(.W(16)) a_k   (.a(rq_k),     .b(16'd0),        .ci(1'b1), .s(rq_k_inc),    .co(rq_co_unused[6]));
	am_sub #(.W(16)) s_h   (.a(fb_h_c0),  .b(16'd1),        .bi(1'b0), .d(calc_h_last), .bo(rq_co_unused[7]));
	am_sub #(.W(16)) s_hm  (.a(fb_h_c1),  .b(16'd2),        .bi(1'b0), .d(calc_h_m2),   .bo(rq_co_unused[8]));
	am_add #(.W(AW)) a_cur (.a(rq_cur),   .b({AW{1'b0}}),    .ci(1'b1), .s(rq_cur_inc),  .co(rq_co_unused[9]));
	am_add #(.W(AW)) a_nr  (.a(rq_row_line), .b(f_stride),  .ci(1'b0), .s(nrow_sum_w),  .co(rq_co_unused[10]));
	assign rq_co_unused[13:11] = {3{nrow_c16_q}};
`endif

	wire k_is_nl = k_is_nl_r;
`ifdef SYNTH_KINTEX7
	wire k_is_nl_a0, k_is_nl_a0b, k_is_nl_a1, k_is_nl_a1b, k_is_nl_b0, k_is_nl_b1;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_knl_a0  (.I0(k_is_nl), .O(k_is_nl_a0));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_knl_a0b (.I0(k_is_nl), .O(k_is_nl_a0b));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_knl_a1  (.I0(k_is_nl), .O(k_is_nl_a1));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_knl_a1b (.I0(k_is_nl), .O(k_is_nl_a1b));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_knl_b0  (.I0(k_is_nl), .O(k_is_nl_b0));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_knl_b1  (.I0(k_is_nl), .O(k_is_nl_b1));
	wire issue_step_rql, issue_step_rqlb, issue_step_curl, issue_step_rowl, issue_step_ctla;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_is_rql  (.I0(issue_step), .O(issue_step_rql));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_is_rqlb (.I0(issue_step), .O(issue_step_rqlb));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_is_curl (.I0(issue_step), .O(issue_step_curl));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_is_rowl (.I0(issue_step), .O(issue_step_rowl));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_is_ctla (.I0(issue_step), .O(issue_step_ctla));
	wire issue_step_rqh = issue_step;
	wire issue_step_curh = issue_step;
	wire issue_step_rowh = issue_step;
	wire issue_step_ctlk = issue_step;
	wire issue_step_ctlr = issue_step, issue_step_nr = issue_step;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire k_is_nl_a0, k_is_nl_a0b, k_is_nl_a1, k_is_nl_a1b, k_is_nl_b0, k_is_nl_b1;
	assign k_is_nl_a0 = k_is_nl;
	assign k_is_nl_a0b = k_is_nl;
	assign k_is_nl_a1 = k_is_nl;
	assign k_is_nl_a1b = k_is_nl;
	assign k_is_nl_b0 = k_is_nl;
	assign k_is_nl_b1 = k_is_nl;
	wire issue_step_rql = issue_step, issue_step_rqlb = issue_step, issue_step_rqh = issue_step;
	wire issue_step_curl = issue_step, issue_step_curh = issue_step;
	wire issue_step_rowl = issue_step, issue_step_rowh = issue_step;
	wire issue_step_ctla = issue_step, issue_step_ctlk = issue_step;
	wire issue_step_ctlr = issue_step, issue_step_nr = issue_step;
`elsif SYNTH_ASIC
	(* keep = "true", equivalent_register_removal = "no" *) reg k_is_nl_a0, k_is_nl_a1, k_is_nl_a2, k_is_nl_a3, k_is_nl_b0, k_is_nl_b1, k_is_nl_b2, k_is_nl_c0, k_is_nl_c1, k_is_nl_d0, k_is_nl_d1;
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
	wire k_is_nl_a0b = k_is_nl;
	wire k_is_nl_a1 = k_is_nl;
	wire k_is_nl_a1b = k_is_nl;
	wire k_is_nl_b0 = k_is_nl;
	wire k_is_nl_b1 = k_is_nl;
	wire issue_step_rql = issue_step, issue_step_rqlb = issue_step, issue_step_rqh = issue_step;
	wire issue_step_curl = issue_step, issue_step_curh = issue_step;
	wire issue_step_rowl = issue_step, issue_step_rowh = issue_step;
	wire issue_step_ctla = issue_step, issue_step_ctlk = issue_step;
	wire issue_step_ctlr = issue_step, issue_step_nr = issue_step;
`endif
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
			rq_k <= 16'd0;
			k_is_nl_r <= 1'b0;
`ifdef SYNTH_ASIC
			k_is_nl_a0 <= 1'b0; k_is_nl_a1 <= 1'b0; k_is_nl_a2 <= 1'b0; k_is_nl_a3 <= 1'b0;
			k_is_nl_b0 <= 1'b0; k_is_nl_b1 <= 1'b0; k_is_nl_b2 <= 1'b0;
			k_is_nl_c0 <= 1'b0; k_is_nl_c1 <= 1'b0; k_is_nl_d0 <= 1'b0; k_is_nl_d1 <= 1'b0;
			k_is_nl_g  <= 3'd0;
		end else begin
			if (abort_d1_k0) rq_k[7:0]  <= 8'd0;
			else if (issue_step_ctlk)  rq_k[7:0]  <= k_is_nl_r  ? 8'd0 : rq_k_inc[7:0];
			if (abort_d1_k1) rq_k[15:8] <= 8'd0;
			else if (issue_step_ctlk2) rq_k[15:8] <= k_is_nl_a0 ? 8'd0 : rq_k_inc[15:8];

			if (start_d1[6]) begin
				k_is_nl_r <= nl_is_1; k_is_nl_a0 <= nl_is_1;
				k_is_nl_a1 <= nl_is_1; k_is_nl_a2 <= nl_is_1;
				k_is_nl_b0 <= nl_is_1; k_is_nl_b1 <= nl_is_1; k_is_nl_b2 <= nl_is_1;
			end else if (issue_step_ctlk2) begin
				k_is_nl_r  <= k_is_nl_a0 ? ~(|f_nl_last) : (rq_k == f_nl_m2);
				k_is_nl_a0 <= k_is_nl_a0 ? ~(|f_nl_last) : (rq_k == f_nl_m2);
				k_is_nl_a1 <= k_is_nl_a0 ? ~(|f_nl_last) : (rq_k == f_nl_m2);
				k_is_nl_a2 <= k_is_nl_a0 ? ~(|f_nl_last) : (rq_k == f_nl_m2);
				k_is_nl_b0 <= k_is_nl_a0 ? ~(|f_nl_last) : (rq_k == f_nl_m2);
				k_is_nl_b1 <= k_is_nl_a0 ? ~(|f_nl_last) : (rq_k == f_nl_m2);
				k_is_nl_b2 <= k_is_nl_a0 ? ~(|f_nl_last) : (rq_k == f_nl_m2);
			end

			if (start_d1[7]) begin
				k_is_nl_a3 <= nl_is_1;
				k_is_nl_c0 <= nl_is_1; k_is_nl_c1 <= nl_is_1;
				k_is_nl_d0 <= nl_is_1; k_is_nl_d1 <= nl_is_1;
				k_is_nl_g  <= {3{nl_is_1}};
			end else if (issue_step_ctlk3) begin
				k_is_nl_a3 <= k_is_nl_a0 ? ~(|f_nl_last) : (rq_k == f_nl_m2);
				k_is_nl_c0 <= k_is_nl_a0 ? ~(|f_nl_last) : (rq_k == f_nl_m2);
				k_is_nl_c1 <= k_is_nl_a0 ? ~(|f_nl_last) : (rq_k == f_nl_m2);
				k_is_nl_d0 <= k_is_nl_a0 ? ~(|f_nl_last) : (rq_k == f_nl_m2);
				k_is_nl_d1 <= k_is_nl_a0 ? ~(|f_nl_last) : (rq_k == f_nl_m2);
				k_is_nl_g  <= {3{k_is_nl_a0 ? ~(|f_nl_last) : (rq_k == f_nl_m2)}};
			end
		end
`else
		end else begin
			if (clr_k || start_k) begin
				rq_k[7:0] <= 8'd0;
				k_is_nl_r <= !clr_k && nl_is_1;
			end else if (issue_step_ctlk) begin
				if (k_is_nl_a0) begin
					rq_k[7:0] <= 8'd0;
					k_is_nl_r <= ~(|f_nl_last);
				end else begin
					rq_k[7:0] <= rq_k_inc[7:0];
					k_is_nl_r <= (rq_k == f_nl_m2);
				end
			end
			if (clr_k_b || start_k_b) begin
				rq_k[15:8] <= 8'd0;
			end else if (issue_step_ctlk) begin
				rq_k[15:8] <= k_is_nl_a0b ? 8'd0 : rq_k_inc[15:8];
			end
		end
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
			rq_row <= 16'd0;
			row_is_last_r <= 1'b0;
`ifdef SYNTH_ASIC
		end else begin
			if (abort_d1_r0) rq_row[7:0]  <= 8'd0;
			else if (issue_step_ctlr  && k_is_nl_d0) rq_row[7:0]  <= rq_row_inc[7:0];
			if (abort_d1_r1) rq_row[15:8] <= 8'd0;
			else if (issue_step_ctlr2 && k_is_nl_d1) rq_row[15:8] <= rq_row_inc[15:8];
			if (start_d1[1]) row_is_last_r <= ~(|(fb_h_c0 ^ 16'd1));
			else if (issue_step_ctlk && k_is_nl_d1) row_is_last_r <= (rq_row == f_h_m2);
		end
`else
		end else begin
			if (clr_r) begin
				rq_row[7:0] <= 8'd0;
				row_is_last_r <= 1'b0;
			end else if (start_r) begin
				rq_row[7:0] <= 8'd0;
				row_is_last_r <= ~(|(fb_h_c0 ^ 16'd1));
			end else if (issue_step_ctlr && k_is_nl_b0) begin
				rq_row[7:0] <= rq_row_inc[7:0];
				row_is_last_r <= (rq_row == f_h_m2);
			end
			if (clr_r_b || start_r_b) begin
				rq_row[15:8] <= 8'd0;
			end else if (issue_step_ctlr && k_is_nl_b0) begin
				rq_row[15:8] <= rq_row_inc[15:8];
			end
		end
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
`ifdef SYNTH_ASIC
			enable_q_ab <= 11'd0;
			start_d1 <= 16'd0;
			start_d2 <= 8'd0;
			frame_nz_d1 <= 2'd0;
			fmt_16_d1 <= 4'd0;
			rb_lo_nz32_d1 <= 5'd0; rb_lo_nz16_d1 <= 5'd0;
			abort_d1_l0 <= 1'b0; abort_d1_l1 <= 1'b0; abort_d1_l2 <= 1'b0; abort_d1_err <= 1'b0; abort_d1_used <= 1'b0;
			abort_d1_nr <= 1'b0; abort_d1_up0 <= 1'b0; abort_d1_up1 <= 1'b0;
			abort_d1_k0 <= 1'b0; abort_d1_k1 <= 1'b0; abort_d1_r0 <= 1'b0; abort_d1_r1 <= 1'b0;
			abort_d1_acc <= 12'd0;
			abort_d1_of  <= 5'd0;
			abort_d2_sl <= 4'd0; abort_d2_sr <= 3'd0; abort_d2_up <= 12'd0;
		end else begin
			enable_q_ab <= {15{en_nclr}};
			start_d1 <= {16{start}};
			start_d2[0] <= start_d1[0];
			start_d2[1] <= start_d1[1];
			start_d2[2] <= start_d1[2];
			start_d2[3] <= start_d1[8];
			start_d2[4] <= start_d1[12];
			start_d2[5] <= start_d1[13];
			start_d2[6] <= start_d1[1];
			start_d2[7] <= start_d1[1];
			frame_nz_d1 <= {2{(fb_w_ff != 16'd0) && (fb_h_c0 != 16'd0)}};
			fmt_16_d1   <= {4{(format == 2'd2)}};
			rb_lo_nz32_d1 <= {5{rb_lo_nz_32}};
			rb_lo_nz16_d1 <= {5{rb_lo_nz_16}};
			abort_d1_l0   <= abort_v[1];
			abort_d1_l1   <= abort_v[1];
			abort_d1_l2   <= abort_v[1];
			abort_d1_err  <= abort_v[10];
			abort_d1_used <= abort_v[1];
			abort_d1_nr   <= abort_v[1];
			abort_d1_up0  <= abort_v[1];
			abort_d1_up1  <= abort_v[1];
			abort_d1_k0   <= abort_v[10];
			abort_d1_k1   <= abort_v[10];
			abort_d1_r0   <= abort_v[10];
			abort_d1_r1   <= abort_v[10];
			abort_d1_acc[7:0]  <= {8{abort_v[1]}};
			abort_d1_acc[11:8] <= {4{abort_v[10]}};
			abort_d1_of        <= {5{abort_v[14]}};
			abort_d2_sl <= {4{abort_d1_l1}};
			abort_d2_sr <= {3{abort_d1_l1}};
			abort_d2_up[5:0]  <= {6{abort_d1_up0}};
			abort_d2_up[11:6] <= {6{abort_d1_up1}};
		end
`else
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
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
			used        <= {(LFIFO_LOG2 + 1){1'b0}};
			used_ge31_r <= 1'b0;
			used_ge32_r <= 1'b0;
`ifdef SYNTH_ASIC
		end else if (abort_d1_used) begin
`else
		end else if (clr_used || abort_used) begin
`endif
			used        <= {(LFIFO_LOG2 + 1){1'b0}};
			used_ge31_r <= 1'b0;
			used_ge32_r <= 1'b0;
		end else begin
			case ({take_used && (tag_q == epoch),
`ifdef SYNTH_ASIC
				l_pop_v[4]
`else
				l_pop
`endif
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

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			f_nl_last <= 16'd0;
`ifdef SYNTH_ASIC
		else begin
			if (start_d2[5]) f_nl_last[13:0]  <= calc_nl_last[13:0];
			if (start_d2[4]) f_nl_last[15:14] <= calc_nl_last[15:14];
		end
`else
		else if (start_fnl)
			f_nl_last <= calc_nl_last;
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			f_nl_m2 <= 16'd0;
`ifdef SYNTH_ASIC
		else begin
			if (start_d1[14]) f_nl_m2[13:0]  <= calc_nl_m2[13:0];
			if (start_d1[15]) f_nl_m2[15:14] <= calc_nl_m2[15:14];
		end
`else
		else if (start_fnm)
			f_nl_m2 <= calc_nl_m2;
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			f_h_last <= 16'd0;
`ifdef SYNTH_ASIC
		else begin
			if (start_d2[2]) f_h_last[9:0]   <= calc_h_last[9:0];
			if (start_d2[3]) f_h_last[15:10] <= calc_h_last[15:10];
		end
`else
		else if (start_fhl)
			f_h_last <= calc_h_last;
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			f_h_m2 <= 16'd0;
`ifdef SYNTH_ASIC
		else begin
			if (start_d1[15]) f_h_m2[12:0]  <= calc_h_m2[12:0];
			if (start_d1[13]) f_h_m2[13]    <= calc_h_m2[13];
			if (start_d2[4])  f_h_m2[15:14] <= calc_h_m2[15:14];
		end
`else
		else if (start_fhm)
			f_h_m2 <= calc_h_m2;
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
			epoch <= 4'd0;
			tag_q <= 4'd0;
			rq_active <= 1'b0;
			req_valid <= 1'b0;
`ifdef SYNTH_ASIC
			epoch_b <= 4'd0;
			req_valid_ctl <= 1'b0; req_valid_tag <= 1'b0;
			req_valid_l0 <= 1'b0; req_valid_l1 <= 1'b0; req_valid_l2 <= 1'b0;
			req_valid_l3 <= 1'b0;
`endif
			inflight <= {(LFIFO_LOG2 + 1){1'b0}};
`ifndef SYNTH_ASIC
			f_nl <= 16'd0;
`endif
			f_16 <= 1'b0;
			f_16_lo0 <= 1'b0;
			f_16_lo1 <= 1'b0;
			f_16_hi0 <= 1'b0;
			f_16_hi1 <= 1'b0;
`ifdef SYNTH_ASIC
			rq_active_v <= 13'd0;
		end else begin
			inflight <= infl_next;
			if (abort_v[7]) begin
				epoch   <= epoch_inc;
				epoch_b <= epoch_inc;
			end
			if (abort_v[7]) begin
				rq_active <= 1'b0;
			end else if (start_d1[12]) begin
				rq_active <= fb_w_ff != 16'd0 && fb_h_c0 != 16'd0;
			end else if (issue_step_ctla) begin
				if (k_is_nl_d1 && row_is_last_r)
					rq_active <= 1'b0;
			end

			if (abort_v[3])
				rq_active_v[2:0] <= 3'd0;
			else if (start_d1[12])
				rq_active_v[2:0] <= {3{fb_w_ff != 16'd0 && fb_h_c0 != 16'd0}};
			else if (issue_step_ctlk && k_is_nl_d1 && row_is_last_r)
				rq_active_v[2:0] <= 3'd0;

			if (abort_v[13])
				rq_active_v[5:3] <= 3'd0;
			else if (start_d1[12])
				rq_active_v[5:3] <= {3{fb_w_ff != 16'd0 && fb_h_c0 != 16'd0}};
			else if (issue_step_ctlk && k_is_nl_d1 && row_is_last_r)
				rq_active_v[5:3] <= 3'd0;

			if (abort_v[5])
				rq_active_v[8:6] <= 3'd0;
			else if (start_d1[12])
				rq_active_v[8:6] <= {3{fb_w_ff != 16'd0 && fb_h_c0 != 16'd0}};
			else if (issue_step_ctlk && k_is_nl_d1 && row_is_last_r)
				rq_active_v[8:6] <= 3'd0;

			if (abort_v[13])
				rq_active_v[11:9] <= 3'd0;
			else if (start_d1[12])
				rq_active_v[11:9] <= {3{fb_w_ff != 16'd0 && fb_h_c0 != 16'd0}};
			else if (issue_step_ctlk && k_is_nl_d1 && row_is_last_r)
				rq_active_v[11:9] <= 3'd0;

			if (abort_v[7])
				rq_active_v[12] <= 1'b0;
			else if (start_d1[12])
				rq_active_v[12] <= fb_w_ff != 16'd0 && fb_h_c0 != 16'd0;
			else if (issue_step_ctlk && k_is_nl_d1 && row_is_last_r)
				rq_active_v[12] <= 1'b0;

			if (clr_iss) begin
				if (!req_v_ctl || take_ctl)
					req_valid <= 1'b0;
			end else if (issue_step_ctla) begin
				req_valid <= 1'b1;
				tag_q <= epoch;
			end else if (take_ctl) begin
				req_valid <= 1'b0;
			end

			if (issue_step_ctla) begin
				req_valid_ctl <= 1'b1; req_valid_tag <= 1'b1;
				req_valid_l0 <= 1'b1; req_valid_l1 <= 1'b1; req_valid_l2 <= 1'b1;
				req_valid_l3 <= 1'b1;
			end else if (take_ctl) begin
				req_valid_ctl <= 1'b0; req_valid_tag <= 1'b0;
				req_valid_l0 <= 1'b0; req_valid_l1 <= 1'b0; req_valid_l2 <= 1'b0;
				req_valid_l3 <= 1'b0;
			end

			if (start_d1[1]) f_16 <= fmt_is16_c;
			if (start_d2[3]) begin
				f_16_lo0 <= fmt_is16_c;
				f_16_lo1 <= fmt_is16_c;
				f_16_hi0 <= fmt_is16_c;
				f_16_hi1 <= fmt_is16_c;
			end
		end
`else
		end else if (clr_ctl0) begin
			epoch <= epoch_inc;
			if (!req_v_ctl || take_ctl) begin
				tag_q <= 4'd0;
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
			if (abort_ctl) begin
				epoch <= epoch_inc;
				rq_active <= 1'b0;
			end
			if (start_ctl0) begin
				if (take_ctl)
					req_valid <= 1'b0;
				rq_active <= fb_w_ff != 16'd0 && fb_h_c0 != 16'd0;
				f_nl <= 16'd0;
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
`endif
	end

`ifndef SYNTH_ASIC
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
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
`endif

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			req_line_lo <= 14'd0;
`ifdef SYNTH_ASIC
		else begin
			if (issue_step_rql)  req_line_lo[6:0]  <= rq_cur_lo[6:0];
			if (issue_step_rql2) req_line_lo[13:7] <= rq_cur_lo[13:7];
		end
`else
		else begin
			if (clr_rqline_lo) begin
				req_line_lo[6:0]  <= 7'd0;
				req_line_lo[13:7] <= 7'd0;
			end else begin
				if (issue_step_rql)  req_line_lo[6:0]  <= rq_cur_lo[6:0];
				if (issue_step_rqlb) req_line_lo[13:7] <= rq_cur_lo[13:7];
			end
		end
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			req_line_hi <= {(AW-14){1'b0}};
`ifndef SYNTH_ASIC
		else if (clr_rqline_hi)
			req_line_hi <= {(AW-14){1'b0}};
`endif
		else if (issue_step_rqh)
			req_line_hi <= rq_cur_hi;
	end

	wire [63:0] fb_base_ext = {fb_base_hi, fb_base};
	wire [63:0] fb_stride_ext = {32'd0, fb_stride};
`ifndef SYNTH_ASIC
	wire [AW-1:0] rq_cur_src_lo = start_curl ? fb_base_ext[LINE_SHIFT +: AW] : rq_next_row_r;
	wire [AW-1:0] rq_cur_src_hi = start_curh ? fb_base_ext[LINE_SHIFT +: AW] : rq_next_row_r;
`endif

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			rq_cur_lo <= 14'd0;
`ifdef SYNTH_ASIC
		else begin
			if (start_d1[2])
				rq_cur_lo[4:0] <= fb_base_ext[LINE_SHIFT +: 5];
			else if (issue_step_curl)
				rq_cur_lo[4:0] <= k_is_nl_a1 ? rq_next_row_r[4:0] : rq_cur_inc[4:0];
			if (start_d1[8])
				rq_cur_lo[9:5] <= fb_base_ext[LINE_SHIFT + 5 +: 5];
			else if (issue_step_curl2)
				rq_cur_lo[9:5] <= k_is_nl_a2 ? rq_next_row_r[9:5] : rq_cur_inc[9:5];
			if (start_d1[1])
				rq_cur_lo[11:10] <= fb_base_ext[LINE_SHIFT + 10 +: 2];
			else if (issue_step_rowh2)
				rq_cur_lo[11:10] <= k_is_nl_a3 ? rq_next_row_r[11:10] : rq_cur_inc[11:10];
			if (start_d1[13])
				rq_cur_lo[13:12] <= fb_base_ext[LINE_SHIFT + 12 +: 2];
			else if (issue_step_rowh2)
				rq_cur_lo[13:12] <= k_is_nl_a3 ? rq_next_row_r[13:12] : rq_cur_inc[13:12];
		end
`else
		else if (clr_curl)
			rq_cur_lo <= 14'd0;
		else if (start_curl || issue_step_curl)
			rq_cur_lo <= (start_curl || k_is_nl_a1) ? rq_cur_src_lo[13:0] : rq_cur_inc[13:0];
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			rq_cur_hi <= {(AW-14){1'b0}};
`ifdef SYNTH_ASIC
		else begin
			if (start_d1[3])
				rq_cur_hi[19:14] <= fb_base_ext[LINE_SHIFT + 14 +: 6];
			else if (issue_step_curh)
				rq_cur_hi[19:14] <= k_is_nl_b0 ? rq_next_row_r[19:14] : rq_cur_inc[19:14];
			if (start_d1[9])
				rq_cur_hi[AW-1:20] <= fb_base_ext[LINE_SHIFT + 20 +: AW - 20];
			else if (issue_step_curh2)
				rq_cur_hi[AW-1:20] <= k_is_nl_b2 ? rq_next_row_r[AW-1:20] : rq_cur_inc[AW-1:20];
		end
`else
		else if (clr_curh)
			rq_cur_hi <= {(AW-14){1'b0}};
		else if (start_curh || issue_step_curh)
			rq_cur_hi <= (start_curh || k_is_nl_b1) ? rq_cur_src_hi[AW-1:14] : rq_cur_inc[AW-1:14];
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			rq_row_line_lo <= 16'd0;
`ifdef SYNTH_ASIC
		else begin
			if (start_d1[4]) rq_row_line_lo[6:0] <= fb_base[LINE_SHIFT +: 7];
			else if (issue_step_rowl && k_is_nl_b1) rq_row_line_lo[6:0] <= rq_next_row_lo_r[6:0];
			if (start_d1[10]) rq_row_line_lo[13:7] <= fb_base[LINE_SHIFT + 7 +: 7];
			else if (issue_step_rowl2 && k_is_nl_c0) rq_row_line_lo[13:7] <= rq_next_row_lo_r[13:7];
			if (start_d1[5]) rq_row_line_lo[15:14] <= fb_base[LINE_SHIFT + 14 +: 2];
			else if (issue_step_rowh && k_is_nl_c0) rq_row_line_lo[15:14] <= rq_next_row_lo_r[15:14];
		end
`else
		else begin
			if (clr_rowl)
				rq_row_line_lo[7:0] <= 8'd0;
			else if (start_rowl)
				rq_row_line_lo[7:0] <= fb_base[LINE_SHIFT +: 8];
			else if (issue_step_rowl && k_is_nl_a1)
				rq_row_line_lo[7:0] <= rq_next_row_lo_r[7:0];
			if (clr_rowl_b)
				rq_row_line_lo[15:8] <= 8'd0;
			else if (start_rowl_b)
				rq_row_line_lo[15:8] <= fb_base[LINE_SHIFT + 8 +: 8];
			else if (issue_step_rowl && k_is_nl_a1b)
				rq_row_line_lo[15:8] <= rq_next_row_lo_r[15:8];
		end
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			rq_row_line_hi <= {(AW-16){1'b0}};
`ifdef SYNTH_ASIC
		else begin
			if (start_d1[5])
				rq_row_line_hi[19:16] <= fb_base_ext[LINE_SHIFT + 16 +: 4];
			else if (issue_step_rowh && k_is_nl_c1)
				rq_row_line_hi[19:16] <= rq_next_row_hi[19:16];
			if (start_d1[11])
				rq_row_line_hi[AW-2:20] <= fb_base_ext[LINE_SHIFT + 20 +: AW - 21];
			else if (issue_step_rowh2 && k_is_nl_c1)
				rq_row_line_hi[AW-2:20] <= rq_next_row_hi[AW-2:20];
			if (start_d1[13])
				rq_row_line_hi[AW-1] <= fb_base_ext[LINE_SHIFT + AW - 1];
			else if (issue_step_rowh2 && k_is_nl_c1)
				rq_row_line_hi[AW-1] <= rq_next_row_hi[AW-1];
		end
`else
		else if (clr_rowh)
			rq_row_line_hi <= {(AW-16){1'b0}};
		else if (start_rowh)
			rq_row_line_hi <= fb_base_ext[LINE_SHIFT + 16 +: AW - 16];
		else if (issue_step_rowh && k_is_nl_b1)
			rq_row_line_hi <= rq_next_row_hi;
`endif
	end

`ifdef SYNTH_ASIC
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
			nrow_st          <= 2'd0;
			nrow_c16_q       <= 1'b0;
			nrow_rdy_r       <= 1'b0;
			nrow_rdy_nr      <= 1'b0;
			nrow_rdy_nr2     <= 1'b0;
			nrow_rdy_nhi     <= 1'b0;
			nrow_rdy_v       <= 3'd0;
			rq_next_row_lo   <= 16'd0;
			rq_next_row_lo_r <= 16'd0;
			rq_next_row_hi   <= {(AW-16){1'b0}};
		end else if (abort_d1_nr || (issue_step_nr && k_is_nl_d1)) begin
			nrow_st      <= 2'd0;
			nrow_c16_q   <= 1'b0;
			nrow_rdy_r   <= 1'b0;
			nrow_rdy_nr  <= 1'b0;
			nrow_rdy_nr2 <= 1'b0;
			nrow_rdy_nhi <= 1'b0;
			nrow_rdy_v   <= 3'd0;
		end else if (nrow_st == 2'd0) begin
			rq_next_row_lo   <= nrow_lo_w;
			rq_next_row_lo_r <= nrow_lo_w;
			nrow_c16_q       <= nrow_c16_w;
			nrow_st          <= 2'd1;
		end else if (nrow_st == 2'd1) begin
			rq_next_row_hi <= nrow_hi_w;
			nrow_st        <= 2'd2;
			nrow_rdy_r     <= 1'b1;
			nrow_rdy_nr    <= 1'b1;
			nrow_rdy_nr2   <= 1'b1;
			nrow_rdy_nhi   <= 1'b1;
			nrow_rdy_v     <= 3'b111;
		end
	end
`else
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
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
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			rq_next_row_lo <= 16'd0;
		else if (!nrow_rdy_nr)
			rq_next_row_lo <= nrow_sum_w[15:0];
	end
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			rq_next_row_lo_r <= 16'd0;
		else if (!nrow_rdy_nr2)
			rq_next_row_lo_r <= nrow_sum_w[15:0];
	end
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			rq_next_row_hi <= {(AW-16){1'b0}};
		else if (!nrow_rdy_nhi)
			rq_next_row_hi <= nrow_sum_w[AW-1:16];
	end
`endif

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			f_stride_lo <= 14'd0;
`ifdef SYNTH_ASIC
		else if (start_d1[0])
			f_stride_lo <= fb_stride[LINE_SHIFT +: 14];
`else
		else if (clr_strl)
			f_stride_lo <= 14'd0;
		else if (start_strl)
			f_stride_lo <= fb_stride[LINE_SHIFT +: 14];
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			f_stride_hi <= {(AW-14){1'b0}};
`ifdef SYNTH_ASIC
		else begin
			if (start_d1[1]) f_stride_hi[15:14]    <= fb_stride_ext[LINE_SHIFT + 14 +: 2];
			if (start_d2[7]) f_stride_hi[AW-1:16]  <= fb_stride_ext[LINE_SHIFT + 16 +: AW - 16];
		end
`else
		else if (clr_strh)
			f_stride_hi <= {(AW-14){1'b0}};
		else if (start_strh)
			f_stride_hi <= fb_stride_ext[LINE_SHIFT + 14 +: AW - 14];
`endif
	end

	localparam NUM_L_SLICES = LW / 16;
	localparam NUM_L_GROUPS = 4;
	localparam SLICES_PER_GROUP = NUM_L_SLICES / NUM_L_GROUPS;

	/* Sliced line FIFO (Rule 2 fanout isolation for 512-bit width) */
	wire l_valid;
	wire [LW-1:0] l_data;
	wire l_pop;
	wire l_in_ready = 1'b1;	/* always 1 when a response comes: the requests wait for room */
	wire keep_in = rsp_read && rsp_tag[3:0] == epoch && !abort_rsp_in;
`ifdef SYNTH_ASIC
	wire keep_in_ksrc = rsp_read && rsp_tag[3:0] == epoch_b && !abort_rsp_in;
`endif
	(* keep = "true", equivalent_register_removal = "no" *) reg rsp_keep_ctl;
`ifdef SYNTH_ASIC
	localparam NUM_K_GRPS = NUM_L_SLICES * 4;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NUM_K_GRPS-1:0] rsp_keep_grp;
	wire [NUM_L_SLICES-1:0] rsp_err_grp = {NUM_L_SLICES{1'b0}};
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] keep_in_k;
	(* keep = "true", equivalent_register_removal = "no" *) reg keep_in_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg rsp_keep_lwp, rsp_keep_err, rsp_keep_err0, rsp_keep_err1;
`else
	(* keep = "true", equivalent_register_removal = "no" *) reg [NUM_L_SLICES-1:0] rsp_keep_grp;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NUM_L_SLICES-1:0] rsp_err_grp;
`endif
	reg rsp_err_ctl;
	reg [LW-1:0] rsp_rdata_q;
`ifdef SYNTH_ASIC
	reg rsp_err_d2;
	reg [LW-1:0] rsp_rdata_q2;
`endif
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
			rsp_keep_ctl <= 1'b0;
			rsp_err_ctl  <= 1'b0;
`ifdef SYNTH_ASIC
			rsp_err_d2    <= 1'b0;
			rsp_keep_lwp  <= 1'b0;
			rsp_keep_err  <= 1'b0;
			rsp_keep_err0 <= 1'b0;
			rsp_keep_err1 <= 1'b0;
			keep_in_k     <= 8'd0;
			keep_in_b     <= 1'b0;
		end else begin
			if (abort_rsp_in1) begin
				rsp_keep_ctl  <= 1'b0;
				rsp_err_ctl   <= 1'b0;
				rsp_err_d2    <= 1'b0;
				rsp_keep_lwp  <= 1'b0;
				rsp_keep_err  <= 1'b0;
				rsp_keep_err0 <= 1'b0;
				rsp_keep_err1 <= 1'b0;
			end else begin
				rsp_keep_ctl  <= keep_in;
				rsp_err_ctl   <= keep_in && rsp_error;
				rsp_err_d2    <= rsp_err_ctl;
				rsp_keep_lwp  <= keep_in_b;
				rsp_keep_err  <= keep_in_b;
				rsp_keep_err0 <= keep_in_b;
				rsp_keep_err1 <= keep_in_b;
			end
			if (abort_rsp_in) begin
				keep_in_k <= 8'd0;
				keep_in_b <= 1'b0;
			end else begin
				keep_in_k <= {8{keep_in_ksrc}};
				keep_in_b <= keep_in_ksrc;
			end
		end
`else
		end else if (abort_rsp_in) begin
			rsp_keep_ctl <= 1'b0;
			rsp_err_ctl  <= 1'b0;
		end else begin
			rsp_keep_ctl <= keep_in;
			rsp_err_ctl  <= keep_in && rsp_error;
		end
`endif
	end
`ifdef SYNTH_ASIC
	genvar gk;
	generate
		for (gk = 0; gk < 8; gk = gk + 1) begin : g_rkgrp
			localparam integer K_LO = gk * (NUM_K_GRPS / 8);
			always @(posedge clk or posedge dma_rst_high) begin
				if (dma_rst_high)
					rsp_keep_grp[K_LO +: (NUM_K_GRPS / 8)] <= {(NUM_K_GRPS / 8){1'b0}};
				else
					rsp_keep_grp[K_LO +: (NUM_K_GRPS / 8)] <= {(NUM_K_GRPS / 8){keep_in_k[gk]}};
			end
		end
	endgenerate
`else
	localparam integer GRP_LO = (NUM_L_SLICES > 16) ? 16 : NUM_L_SLICES;
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			rsp_keep_grp[GRP_LO-1:0] <= {GRP_LO{1'b0}};
		else if (abort_rsp_k0)
			rsp_keep_grp[GRP_LO-1:0] <= {GRP_LO{1'b0}};
		else
			rsp_keep_grp[GRP_LO-1:0] <= {GRP_LO{keep_in}};
	end
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			rsp_err_grp[GRP_LO-1:0] <= {GRP_LO{1'b0}};
		else if (abort_rsp_e0)
			rsp_err_grp[GRP_LO-1:0] <= {GRP_LO{1'b0}};
		else
			rsp_err_grp[GRP_LO-1:0] <= {GRP_LO{keep_in && rsp_error}};
	end
	generate
	if (NUM_L_SLICES > 16) begin : g_rsp_hi
		always @(posedge clk or posedge dma_rst_high) begin
			if (dma_rst_high)
				rsp_keep_grp[NUM_L_SLICES-1:16] <= {(NUM_L_SLICES-16){1'b0}};
			else if (abort_rsp_k1)
				rsp_keep_grp[NUM_L_SLICES-1:16] <= {(NUM_L_SLICES-16){1'b0}};
			else
				rsp_keep_grp[NUM_L_SLICES-1:16] <= {(NUM_L_SLICES-16){keep_in}};
		end
		always @(posedge clk or posedge dma_rst_high) begin
			if (dma_rst_high)
				rsp_err_grp[NUM_L_SLICES-1:16] <= {(NUM_L_SLICES-16){1'b0}};
			else if (abort_rsp_e1)
				rsp_err_grp[NUM_L_SLICES-1:16] <= {(NUM_L_SLICES-16){1'b0}};
			else
				rsp_err_grp[NUM_L_SLICES-1:16] <= {(NUM_L_SLICES-16){keep_in && rsp_error}};
		end
	end
	endgenerate
`endif
	always @(posedge clk) begin
		rsp_rdata_q <= rsp_rdata;
`ifdef SYNTH_ASIC
		rsp_rdata_q2 <= rsp_rdata_q;
`endif
	end
	wire keep = rsp_keep_ctl;

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			err <= 1'b0;
		else if (clr_err)
			err <= 1'b0;
		else
			err <= keep_in && rsp_error;
	end

	reg [LFIFO_LOG2:0] l_wp, l_rp, l_rp_p1;
`ifdef SYNTH_ASIC
	(* keep = "true" *) reg [LFIFO_LOG2:0] l_wp_a;
`endif
	wire [LFIFO_LOG2:0] l_wp_next, l_rp_p1_next;
	wire [1:0] l_fifo_co_unused;
`ifdef SYNTH_ASIC
	am_add #(.W(LFIFO_LOG2 + 1)) a_lwp (.a(l_wp_a),  .b({(LFIFO_LOG2 + 1){1'b0}}), .ci(1'b1), .s(l_wp_next),    .co(l_fifo_co_unused[0]));
`else
	am_add #(.W(LFIFO_LOG2 + 1)) a_lwp (.a(l_wp),    .b({(LFIFO_LOG2 + 1){1'b0}}), .ci(1'b1), .s(l_wp_next),    .co(l_fifo_co_unused[0]));
`endif
	am_add #(.W(LFIFO_LOG2 + 1)) a_lrp (.a(l_rp_p1), .b({(LFIFO_LOG2 + 1){1'b0}}), .ci(1'b1), .s(l_rp_p1_next), .co(l_fifo_co_unused[1]));

	reg l_valid_r;
`ifdef SYNTH_ASIC
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] l_valid_v;
	wire l_will_empty = (l_rp_p1 == l_wp);
`else
	reg [LFIFO_LOG2:0] l_wp_d1;
	reg keep_d1;
	wire l_will_empty = (l_rp_p1 == l_wp_d1);
`endif
	assign l_valid = l_valid_r;

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
			l_wp <= {(LFIFO_LOG2 + 1){1'b0}};
`ifdef SYNTH_ASIC
		end else if (abort_d1_l1) begin
			l_wp <= {(LFIFO_LOG2 + 1){1'b0}};
		end else begin
			if (rsp_keep_lwp)
				l_wp <= l_wp_next;
		end
	end

`ifdef SYNTH_ASIC
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			l_wp_a <= {(LFIFO_LOG2 + 1){1'b0}};
		else if (abort_d1_l2)
			l_wp_a <= {(LFIFO_LOG2 + 1){1'b0}};
		else if (rsp_keep_lwp)
			l_wp_a <= l_wp_next;
	end
`endif

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
			l_rp <= {(LFIFO_LOG2 + 1){1'b0}};
			l_rp_p1 <= {{LFIFO_LOG2{1'b0}}, 1'b1};
			l_valid_r <= 1'b0;
			l_valid_v <= 2'd0;
		end else if (abort_d1_l0) begin
			l_rp <= {(LFIFO_LOG2 + 1){1'b0}};
			l_rp_p1 <= {{LFIFO_LOG2{1'b0}}, 1'b1};
			l_valid_r <= 1'b0;
			l_valid_v <= 2'd0;
		end else begin
			if (l_pop_v[3]) begin
				l_rp    <= l_rp_p1;
				l_rp_p1 <= l_rp_p1_next;
			end
			case ({rsp_keep_lwp, l_pop_v[3]})
			2'b10: begin
				l_valid_r <= 1'b1;
				l_valid_v <= 2'b11;
			end
			2'b01: begin
				l_valid_r <= !l_will_empty;
				l_valid_v <= {2{!l_will_empty}};
			end
			default: ;
			endcase
		end
	end
`else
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

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
			l_rp_p1 <= {{LFIFO_LOG2{1'b0}}, 1'b1};
			l_valid_r <= 1'b0;
			l_wp_d1 <= {(LFIFO_LOG2 + 1){1'b0}};
			keep_d1 <= 1'b0;
		end else if (abort_lfifo1) begin
			l_rp_p1 <= {{LFIFO_LOG2{1'b0}}, 1'b1};
			l_valid_r <= 1'b0;
			l_wp_d1 <= {(LFIFO_LOG2 + 1){1'b0}};
			keep_d1 <= 1'b0;
		end else begin
			l_wp_d1 <= l_wp;
			keep_d1 <= keep;
			if (l_pop)
				l_rp_p1 <= l_rp_p1_next;
			case ({keep_d1, l_pop})
			2'b10: l_valid_r <= 1'b1;
			2'b01: l_valid_r <= !l_will_empty;
			2'b11: l_valid_r <= 1'b1;
			default: ;
			endcase
		end
	end
`endif

`ifdef SYNTH_KINTEX7
	localparam NUM_BUFS = NUM_L_SLICES * 4;
	wire [NUM_BUFS-1:0] keep_b;
	wire [NUM_BUFS-1:0] l_pop_b;
	wire [NUM_BUFS-1:0] rsp_error_b;

	wire [3:0] keep_tree;
	wire [3:0] l_pop_tree;
	wire [3:0] rsp_error_tree;
	genvar gti;
	generate
		for (gti = 0; gti < 4; gti = gti + 1) begin : g_slice_tree
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_t_k (.I0(keep), .O(keep_tree[gti]));
			(* keep = "true" *) LUT4 #(.INIT(16'hA800)) u_t_p (.I0(px_valid_k7), .I1(row_end_pop), .I2(ppl_match), .I3(px_ready), .O(l_pop_tree[gti]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_t_e (.I0(rsp_err_ctl), .O(rsp_error_tree[gti]));
		end
	endgenerate

	genvar gki;
	generate
		for (gki = 0; gki < NUM_BUFS; gki = gki + 1) begin : g_slice_bufs
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_k (.I0(keep_tree[gki / 16]), .O(keep_b[gki]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_p (.I0(l_pop_tree[gki / 16]), .O(l_pop_b[gki]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_e (.I0(rsp_error_tree[gki / 16]), .O(rsp_error_b[gki]));
		end
	endgenerate

	wire [LFIFO_LOG2-1:0] l_wp_tree [0:7];
	wire [LFIFO_LOG2-1:0] l_rp_tree [0:7];
	genvar gptr;
	generate
		for (gptr = 0; gptr < 8; gptr = gptr + 1) begin : g_ptr_tree
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_wp0 (.I0(l_wp_next[0]), .O(l_wp_tree[gptr][0]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_wp1 (.I0(l_wp_next[1]), .O(l_wp_tree[gptr][1]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_wp2 (.I0(l_wp_next[2]), .O(l_wp_tree[gptr][2]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_wp3 (.I0(l_wp_next[3]), .O(l_wp_tree[gptr][3]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_wp4 (.I0(l_wp_next[4]), .O(l_wp_tree[gptr][4]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rp0 (.I0(l_rp_p1[0]),   .O(l_rp_tree[gptr][0]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rp1 (.I0(l_rp_p1[1]),   .O(l_rp_tree[gptr][1]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rp2 (.I0(l_rp_p1[2]),   .O(l_rp_tree[gptr][2]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rp3 (.I0(l_rp_p1[3]),   .O(l_rp_tree[gptr][3]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rp4 (.I0(l_rp_p1[4]),   .O(l_rp_tree[gptr][4]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	localparam NUM_BUFS = NUM_L_SLICES * 4;
	wire [NUM_BUFS-1:0] keep_b;
	wire [NUM_BUFS-1:0] l_pop_b;
	wire [NUM_BUFS-1:0] rsp_error_b;

	wire [3:0] keep_tree;
	wire [3:0] l_pop_tree;
	wire [3:0] rsp_error_tree;
	genvar gti;
	generate
		for (gti = 0; gti < 4; gti = gti + 1) begin : g_slice_tree
			assign keep_tree[gti] = keep;
			assign l_pop_tree[gti] = l_pop;
			assign rsp_error_tree[gti] = rsp_err_ctl;
		end
	endgenerate

	genvar gki;
	generate
		for (gki = 0; gki < NUM_BUFS; gki = gki + 1) begin : g_slice_bufs
			assign keep_b[gki] = keep_tree[gki / 16];
			assign l_pop_b[gki] = l_pop_tree[gki / 16];
			assign rsp_error_b[gki] = rsp_error_tree[gki / 16];
		end
	endgenerate

	wire [LFIFO_LOG2-1:0] l_wp_tree [0:3];
	wire [LFIFO_LOG2-1:0] l_rp_tree [0:3];
	genvar gptr;
	generate
		for (gptr = 0; gptr < 4; gptr = gptr + 1) begin : g_ptr_tree
			assign l_wp_tree[gptr][0] = l_wp_next[0];
			assign l_wp_tree[gptr][1] = l_wp_next[1];
			assign l_wp_tree[gptr][2] = l_wp_next[2];
			assign l_wp_tree[gptr][3] = l_wp_next[3];
			assign l_wp_tree[gptr][4] = l_wp_next[4];
			assign l_rp_tree[gptr][0] = l_rp_p1[0];
			assign l_rp_tree[gptr][1] = l_rp_p1[1];
			assign l_rp_tree[gptr][2] = l_rp_p1[2];
			assign l_rp_tree[gptr][3] = l_rp_p1[3];
			assign l_rp_tree[gptr][4] = l_rp_p1[4];
		end
	endgenerate
`elsif SYNTH_ASIC
	wire [4:0] l_pop_v;
	wire [21:0] push_v;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] rsp_keep_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [LFIFO_LOG2-1:0] s_wp_err, s_rp_err;
	reg err_mem_lo0 [0:LFIFO-1], err_mem_lo1 [0:LFIFO-1];
	reg err_mem_hi0 [0:LFIFO-1], err_mem_hi1 [0:LFIFO-1];
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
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
	(* max_fanout = 16 *) reg [LFIFO_LOG2-1:0] s_wp;
	(* max_fanout = 16 *) reg [LFIFO_LOG2-1:0] s_rp;

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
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
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_ab_lgt (.I0(abort_t1), .O(abort_lg_tree[galg]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [7:0] abort_lg_tree;
	genvar galg;
	generate
		for (galg = 0; galg < 8; galg = galg + 1) begin : g_ab_lg_tree
			assign abort_lg_tree[galg] = abort_t1;
		end
	endgenerate
`endif

`ifdef SYNTH_ASIC
	localparam integer SLICES_PER_BANK = (NUM_L_SLICES * 4) / 8;
	genvar ibnk, islc;
	generate
	for (ibnk = 0; ibnk < 8; ibnk = ibnk + 1) begin : g_l_bank
		(* keep = "true", equivalent_register_removal = "no" *) reg [LFIFO_LOG2-1:0] s_wp_b;
		(* keep = "true", equivalent_register_removal = "no" *) reg [LFIFO_LOG2-1:0] s_rp_b;
		always @(posedge clk or posedge dma_rst_high) begin
			if (dma_rst_high) begin
				s_wp_b <= {LFIFO_LOG2{1'b0}};
				s_rp_b <= {LFIFO_LOG2{1'b0}};
			end else begin
				if (abort_d2_sl[ibnk / 2])
					s_wp_b <= {LFIFO_LOG2{1'b0}};
				else if (rsp_keep_b[ibnk])
					s_wp_b <= l_wp_next[LFIFO_LOG2-1:0];

				if (abort_d2_sr[ibnk / 3])
					s_rp_b <= {LFIFO_LOG2{1'b0}};
				else if (l_pop_v[ibnk / 3])
					s_rp_b <= l_rp_p1[LFIFO_LOG2-1:0];
			end
		end
		for (islc = 0; islc < SLICES_PER_BANK; islc = islc + 1) begin : g_l_grp
			localparam integer IGRP_A = ibnk * SLICES_PER_BANK + islc;
			reg [3:0] grp_mem [0:LFIFO-1];
			always @(posedge clk) begin
				if (rsp_keep_grp[IGRP_A])
					grp_mem[s_wp_b] <= rsp_rdata_q2[IGRP_A*4 +: 4];
			end
			assign l_data[IGRP_A*4 +: 4] = grp_mem[s_rp_b];
		end
	end
	endgenerate
`else
	genvar igrp;
	generate
	for (igrp = 0; igrp < NUM_L_SLICES * 4; igrp = igrp + 1) begin : g_l_grp
`ifdef SYNTH_KINTEX7
		wire abort_grp;
		(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_ab_grp (.I0(abort_lg_tree[igrp / 16]), .O(abort_grp));
		(* max_fanout = 16 *) reg [LFIFO_LOG2-1:0] s_wp_r;
		(* max_fanout = 16 *) reg [LFIFO_LOG2-1:0] s_rp_r;
		always @(posedge clk or posedge dma_rst_high) begin
			if (dma_rst_high) begin
				s_wp_r <= {LFIFO_LOG2{1'b0}};
				s_rp_r <= {LFIFO_LOG2{1'b0}};
			end else if (abort_grp) begin
				s_wp_r <= {LFIFO_LOG2{1'b0}};
				s_rp_r <= {LFIFO_LOG2{1'b0}};
			end else begin
				if (keep_b[igrp])
					s_wp_r <= l_wp_tree[igrp / 8];
				if (l_pop_b[igrp])
					s_rp_r <= l_rp_tree[igrp / 8];
			end
		end

		wire [4:0] dpra_nxt = l_pop_b[igrp] ? l_rp_tree[igrp / 8] : s_rp_r;
		wire [3:0] dpo_w;
		(* dont_touch = "true" *) reg [3:0] l_data_q;
		always @(posedge clk)
			l_data_q <= dpo_w;
		assign l_data[igrp*4 +: 4] = l_data_q;

		RAM32X1D u_ram0 (
			.WCLK(clk), .WE(keep_b[igrp]),
			.D(rsp_error_b[igrp] ? 1'b0 : rsp_rdata_q[igrp*4 + 0]),
			.A0(s_wp_r[0]), .A1(s_wp_r[1]), .A2(s_wp_r[2]), .A3(s_wp_r[3]), .A4(s_wp_r[4]),
			.DPRA0(dpra_nxt[0]), .DPRA1(dpra_nxt[1]), .DPRA2(dpra_nxt[2]), .DPRA3(dpra_nxt[3]), .DPRA4(dpra_nxt[4]),
			.SPO(), .DPO(dpo_w[0])
		);
		RAM32X1D u_ram1 (
			.WCLK(clk), .WE(keep_b[igrp]),
			.D(rsp_error_b[igrp] ? 1'b0 : rsp_rdata_q[igrp*4 + 1]),
			.A0(s_wp_r[0]), .A1(s_wp_r[1]), .A2(s_wp_r[2]), .A3(s_wp_r[3]), .A4(s_wp_r[4]),
			.DPRA0(dpra_nxt[0]), .DPRA1(dpra_nxt[1]), .DPRA2(dpra_nxt[2]), .DPRA3(dpra_nxt[3]), .DPRA4(dpra_nxt[4]),
			.SPO(), .DPO(dpo_w[1])
		);
		RAM32X1D u_ram2 (
			.WCLK(clk), .WE(keep_b[igrp]),
			.D(rsp_error_b[igrp] ? 1'b0 : rsp_rdata_q[igrp*4 + 2]),
			.A0(s_wp_r[0]), .A1(s_wp_r[1]), .A2(s_wp_r[2]), .A3(s_wp_r[3]), .A4(s_wp_r[4]),
			.DPRA0(dpra_nxt[0]), .DPRA1(dpra_nxt[1]), .DPRA2(dpra_nxt[2]), .DPRA3(dpra_nxt[3]), .DPRA4(dpra_nxt[4]),
			.SPO(), .DPO(dpo_w[2])
		);
		RAM32X1D u_ram3 (
			.WCLK(clk), .WE(keep_b[igrp]),
			.D(rsp_error_b[igrp] ? 1'b0 : rsp_rdata_q[igrp*4 + 3]),
			.A0(s_wp_r[0]), .A1(s_wp_r[1]), .A2(s_wp_r[2]), .A3(s_wp_r[3]), .A4(s_wp_r[4]),
			.DPRA0(dpra_nxt[0]), .DPRA1(dpra_nxt[1]), .DPRA2(dpra_nxt[2]), .DPRA3(dpra_nxt[3]), .DPRA4(dpra_nxt[4]),
			.SPO(), .DPO(dpo_w[3])
		);
`elsif SYNTH_KINTEX_ULTRASCALE
		wire abort_grp;
		assign abort_grp = abort_lg_tree[igrp / 16];
		(* max_fanout = 16 *) reg [LFIFO_LOG2-1:0] s_wp_r;
		(* max_fanout = 16 *) reg [LFIFO_LOG2-1:0] s_rp_r;
		always @(posedge clk or posedge dma_rst_high) begin
			if (dma_rst_high) begin
				s_wp_r <= {LFIFO_LOG2{1'b0}};
				s_rp_r <= {LFIFO_LOG2{1'b0}};
			end else if (abort_grp) begin
				s_wp_r <= {LFIFO_LOG2{1'b0}};
				s_rp_r <= {LFIFO_LOG2{1'b0}};
			end else begin
				if (keep_b[igrp])
					s_wp_r <= l_wp_tree[igrp / 8];
				if (l_pop_b[igrp])
					s_rp_r <= l_rp_tree[igrp / 8];
			end
		end

		wire [4:0] dpra_nxt = l_pop_b[igrp] ? l_rp_tree[igrp / 8] : s_rp_r;
		wire [3:0] dpo_w;
		(* dont_touch = "true" *) reg [3:0] l_data_q;
		always @(posedge clk)
			l_data_q <= dpo_w;
		assign l_data[igrp*4 +: 4] = l_data_q;

		RAM32X1D u_ram0 (
			.WCLK(clk), .WE(keep_b[igrp]),
			.D(rsp_error_b[igrp] ? 1'b0 : rsp_rdata_q[igrp*4 + 0]),
			.A0(s_wp_r[0]), .A1(s_wp_r[1]), .A2(s_wp_r[2]), .A3(s_wp_r[3]), .A4(s_wp_r[4]),
			.DPRA0(dpra_nxt[0]), .DPRA1(dpra_nxt[1]), .DPRA2(dpra_nxt[2]), .DPRA3(dpra_nxt[3]), .DPRA4(dpra_nxt[4]),
			.SPO(), .DPO(dpo_w[0])
		);
		RAM32X1D u_ram1 (
			.WCLK(clk), .WE(keep_b[igrp]),
			.D(rsp_error_b[igrp] ? 1'b0 : rsp_rdata_q[igrp*4 + 1]),
			.A0(s_wp_r[0]), .A1(s_wp_r[1]), .A2(s_wp_r[2]), .A3(s_wp_r[3]), .A4(s_wp_r[4]),
			.DPRA0(dpra_nxt[0]), .DPRA1(dpra_nxt[1]), .DPRA2(dpra_nxt[2]), .DPRA3(dpra_nxt[3]), .DPRA4(dpra_nxt[4]),
			.SPO(), .DPO(dpo_w[1])
		);
		RAM32X1D u_ram2 (
			.WCLK(clk), .WE(keep_b[igrp]),
			.D(rsp_error_b[igrp] ? 1'b0 : rsp_rdata_q[igrp*4 + 2]),
			.A0(s_wp_r[0]), .A1(s_wp_r[1]), .A2(s_wp_r[2]), .A3(s_wp_r[3]), .A4(s_wp_r[4]),
			.DPRA0(dpra_nxt[0]), .DPRA1(dpra_nxt[1]), .DPRA2(dpra_nxt[2]), .DPRA3(dpra_nxt[3]), .DPRA4(dpra_nxt[4]),
			.SPO(), .DPO(dpo_w[2])
		);
		RAM32X1D u_ram3 (
			.WCLK(clk), .WE(keep_b[igrp]),
			.D(rsp_error_b[igrp] ? 1'b0 : rsp_rdata_q[igrp*4 + 3]),
			.A0(s_wp_r[0]), .A1(s_wp_r[1]), .A2(s_wp_r[2]), .A3(s_wp_r[3]), .A4(s_wp_r[4]),
			.DPRA0(dpra_nxt[0]), .DPRA1(dpra_nxt[1]), .DPRA2(dpra_nxt[2]), .DPRA3(dpra_nxt[3]), .DPRA4(dpra_nxt[4]),
			.SPO(), .DPO(dpo_w[3])
		);
`else
		reg [3:0] grp_mem [0:LFIFO-1];
		reg [3:0] l_data_q;
		always @(posedge clk) begin
			if (rsp_keep_grp[igrp / 4])
`ifdef SYNTH_ASIC
				grp_mem[s_wp] <= rsp_rdata_q[igrp*4 +: 4];
`else
				grp_mem[s_wp] <= rsp_err_grp[igrp / 4] ? 4'd0 : rsp_rdata_q[igrp*4 +: 4];
`endif
			l_data_q <= grp_mem[l_pop ? l_rp_p1[LFIFO_LOG2-1:0] : s_rp];
		end
		assign l_data[igrp*4 +: 4] = l_data_q;
`endif
	end
	endgenerate
`endif

	wire [LFIFO_LOG2:0] lcount = {(LFIFO_LOG2 + 1){1'b0}};

	/* The unpacker. */
	reg up_active;
	reg [15:0] up_row, up_x;
	(* max_fanout = 16 *) reg [5:0] up_idx;
	wire [5:0] ppl = f_16 ? PPL16 : PPL32;
	wire push = px_valid && px_ready;
	wire [15:0] calc_w_last, calc_w_m2;
	reg [15:0] f_w_last, f_w_m2;
	wire [5:0] ppl_last = f_16 ? PPL16_LAST : PPL32_LAST;
	wire [5:0] ppl_m2   = f_16 ? PPL16_M2   : PPL32_M2;
	wire [7:0] up_co_unused;
`ifdef SYNTH_ASIC
	wire [3:0] wl_n0, wl_n1, wl_n2, wl_n3, wm_n0, wm_n1, wm_n2, wm_n3;
	am_sub #(.W(4)) s_wl_n0 (.a(fb_w_c0[3:0]),   .b(4'd1), .bi(1'b0), .d(wl_n0), .bo(up_co_unused[0]));
	am_sub #(.W(4)) s_wl_n1 (.a(fb_w_c0[7:4]),   .b(4'd1), .bi(1'b0), .d(wl_n1), .bo(up_co_unused[1]));
	am_sub #(.W(4)) s_wl_n2 (.a(fb_w_c0[11:8]),  .b(4'd1), .bi(1'b0), .d(wl_n2), .bo(up_co_unused[2]));
	am_sub #(.W(4)) s_wl_n3 (.a(fb_w_c0[15:12]), .b(4'd1), .bi(1'b0), .d(wl_n3), .bo(up_co_unused[3]));
	wire wl_b0 = ~(|fb_w_c0[3:0]);
	wire wl_b1 = wl_b0 && ~(|fb_w_c0[7:4]);
	wire wl_b2 = wl_b1 && ~(|fb_w_c0[11:8]);
	assign calc_w_last = {wl_b2 ? wl_n3 : fb_w_c0[15:12], wl_b1 ? wl_n2 : fb_w_c0[11:8], wl_b0 ? wl_n1 : fb_w_c0[7:4], wl_n0};

	am_sub #(.W(4)) s_wm_n0 (.a(fb_w_c1[3:0]),   .b(4'd2), .bi(1'b0), .d(wm_n0), .bo(up_co_unused[4]));
	am_sub #(.W(4)) s_wm_n1 (.a(fb_w_c1[7:4]),   .b(4'd1), .bi(1'b0), .d(wm_n1), .bo(up_co_unused[5]));
	am_sub #(.W(4)) s_wm_n2 (.a(fb_w_c1[11:8]),  .b(4'd1), .bi(1'b0), .d(wm_n2), .bo(up_co_unused[6]));
	am_sub #(.W(4)) s_wm_n3 (.a(fb_w_c1[15:12]), .b(4'd1), .bi(1'b0), .d(wm_n3), .bo(up_co_unused[7]));
	wire wm_b0 = ~(|fb_w_c1[3:1]);
	wire wm_b1 = wm_b0 && ~(|fb_w_c1[7:4]);
	wire wm_b2 = wm_b1 && ~(|fb_w_c1[11:8]);
	assign calc_w_m2 = {wm_b2 ? wm_n3 : fb_w_c1[15:12], wm_b1 ? wm_n2 : fb_w_c1[11:8], wm_b0 ? wm_n1 : fb_w_c1[7:4], wm_n0};
`else
	am_sub #(.W(16)) s_w  (.a(fb_w_c0), .b(16'd1), .bi(1'b0), .d(calc_w_last), .bo(up_co_unused[0]));
	am_sub #(.W(16)) s_wm (.a(fb_w_c1), .b(16'd2), .bi(1'b0), .d(calc_w_m2),   .bo(up_co_unused[1]));
	assign up_co_unused[7:2] = 6'd0;
`endif

	reg row_end_r;
`ifdef SYNTH_ASIC
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] row_end_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] row_end_idx;
	(* keep = "true", equivalent_register_removal = "no" *) reg [0:0] ppl_match_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] ppl_match_idx;
`endif
	wire [3:0] eq_w_m2 = {
		(up_x[15:12] == f_w_m2[15:12]),
		(up_x[11:8]  == f_w_m2[11:8]),
		(up_x[7:4]   == f_w_m2[7:4]),
		(up_x[3:0]   == f_w_m2[3:0])
	};
	wire next_is_row_end = &eq_w_m2;
	wire zero_w_last = ~(|f_w_last);
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
			row_end_r <= 1'b0;
`ifdef SYNTH_ASIC
			row_end_b   <= 5'd0;
			row_end_idx <= 6'd0;
		end else if (abort_v[8]) begin
			row_end_r   <= ~(|(fb_w_ff ^ 16'd1));
			row_end_b   <= {5{~(|(fb_w_ff ^ 16'd1))}};
			row_end_idx <= {6{~(|(fb_w_ff ^ 16'd1))}};
		end else if (push_v[5]) begin
			row_end_r   <= row_end_r ? zero_w_last : next_is_row_end;
			row_end_b   <= {5{row_end_r ? zero_w_last : next_is_row_end}};
			row_end_idx <= {6{row_end_r ? zero_w_last : next_is_row_end}};
		end
`else
		end else if (abort_row_end) begin
			row_end_r <= ~(|(fb_w_ff ^ 16'd1));
		end else if (push) begin
			if (row_end_r)
				row_end_r <= zero_w_last;
			else
				row_end_r <= next_is_row_end;
		end
`endif
	end
	wire row_end = row_end_r;
	wire [15:0] diff_h_last = up_row ^ f_h_last;
	wire row_h_end = ~(|diff_h_last);
	reg ppl_match_r;
	wire ppl_match = ppl_match_r;

`ifdef SYNTH_KINTEX7
	wire row_end_pop, row_end_x, row_end_idx0, row_end_idx1, row_end_row, row_end_act;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rep  (.I0(row_end), .O(row_end_pop));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rex  (.I0(row_end), .O(row_end_x));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rei0 (.I0(row_end), .O(row_end_idx0));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rei1 (.I0(row_end), .O(row_end_idx1));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rer  (.I0(row_end), .O(row_end_row));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_rea  (.I0(row_end), .O(row_end_act));
	wire abort_fw_l, abort_fw_m, abort_spx_l, abort_spx_h;
	wire abort_scan_l, abort_scan_h, abort_sw_l, abort_sw_h;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ab_fwl  (.I0(abort_slow), .O(abort_fw_l));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ab_fwm  (.I0(abort_slow), .O(abort_fw_m));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ab_spxl (.I0(abort_slow), .O(abort_spx_l));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ab_spxh (.I0(abort_slow), .O(abort_spx_h));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ab_scl  (.I0(abort_slow), .O(abort_scan_l));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ab_sch  (.I0(abort_slow), .O(abort_scan_h));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ab_swl  (.I0(abort_slow), .O(abort_sw_l));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_ab_swh  (.I0(abort_slow), .O(abort_sw_h));
	wire [LINE_SHIFT-2:0] up_idx_d0a, up_idx_d0b, up_idx_d0c, up_idx_d0d;
	wire [LINE_SHIFT-2:0] up_idx_d1a, up_idx_d1b, up_idx_d1c, up_idx_d1d;
	wire [LINE_SHIFT-2:0] up_idx_d2a, up_idx_d2b, up_idx_d3a, up_idx_d3b;
	genvar gui;
	generate
		for (gui = 0; gui < LINE_SHIFT - 1; gui = gui + 1) begin : g_ui_buf
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_ui0a (.I0(up_idx_m[gui]), .O(up_idx_d0a[gui]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_ui0b (.I0(up_idx_m[gui]), .O(up_idx_d0b[gui]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_ui0c (.I0(up_idx_m[gui]), .O(up_idx_d0c[gui]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_ui0d (.I0(up_idx_m[gui]), .O(up_idx_d0d[gui]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_ui1a (.I0(up_idx_m[gui]), .O(up_idx_d1a[gui]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_ui1b (.I0(up_idx_m[gui]), .O(up_idx_d1b[gui]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_ui1c (.I0(up_idx_m[gui]), .O(up_idx_d1c[gui]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_ui1d (.I0(up_idx_m[gui]), .O(up_idx_d1d[gui]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_ui2a (.I0(up_idx[gui]),   .O(up_idx_d2a[gui]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_ui2b (.I0(up_idx[gui]),   .O(up_idx_d2b[gui]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_ui3a (.I0(up_idx[gui]),   .O(up_idx_d3a[gui]));
			(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_ui3b (.I0(up_idx[gui]),   .O(up_idx_d3b[gui]));
		end
	endgenerate
	(* keep = "true" *) wire px_valid_k7 = up_active && l_valid && !frame_start && (!enable_q_ab0 || enable) && !clear;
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
	(* keep = "true" *) wire px_valid_k7 = up_active && l_valid && !frame_start && (!enable_q_ab0 || enable) && !clear;
	assign px_valid = px_valid_k7;
`elsif SYNTH_ASIC
	(* keep = "true", equivalent_register_removal = "no" *) reg [21:0] up_active_v;
	(* keep = "true", equivalent_register_removal = "no" *) reg [21:0] up_go_v;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] o_valid_q;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] ofifo_cnt;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] ofifo_wp_b [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] ofifo_rp_b [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg up_idx_p0_lo [0:15];
	(* keep = "true", equivalent_register_removal = "no" *) reg [LINE_SHIFT-2:1] up_idx_p0_m [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] up_idx_p1_lo [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [LINE_SHIFT-3:2] up_idx_p1_hi [0:3];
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
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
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

`ifndef SYNTH_ASIC
	wire f_16_lo0_p, f_16_lo1_p, f_16_hi0_p, f_16_hi1_p;
`ifdef SYNTH_KINTEX7
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_f16_lo0p (.I0(f_16_lo0), .O(f_16_lo0_p));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_f16_lo1p (.I0(f_16_lo1), .O(f_16_lo1_p));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_f16_hi0p (.I0(f_16_hi0), .O(f_16_hi0_p));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_f16_hi1p (.I0(f_16_hi1), .O(f_16_hi1_p));
`else
	assign f_16_lo0_p = f_16_lo0;
	assign f_16_lo1_p = f_16_lo1;
	assign f_16_hi0_p = f_16_hi0;
	assign f_16_hi1_p = f_16_hi1;
`endif
	assign l_pop = push && (row_end_pop || ppl_match);
	assign px_data[1:0]   = f_16_lo0_p ? l_data[{up_idx_d0a[LINE_SHIFT-2:0], 4'd0}  +: 2] : l_data[{up_idx_d0a[LINE_SHIFT-3:0], 5'd0}  +: 2];
	assign px_data[3:2]   = f_16_lo0_p ? l_data[{up_idx_d0b[LINE_SHIFT-2:0], 4'd2}  +: 2] : l_data[{up_idx_d0b[LINE_SHIFT-3:0], 5'd2}  +: 2];
	assign px_data[5:4]   = f_16_lo0_p ? l_data[{up_idx_d0c[LINE_SHIFT-2:0], 4'd4}  +: 2] : l_data[{up_idx_d0c[LINE_SHIFT-3:0], 5'd4}  +: 2];
	assign px_data[7:6]   = f_16_lo0_p ? l_data[{up_idx_d0d[LINE_SHIFT-2:0], 4'd6}  +: 2] : l_data[{up_idx_d0d[LINE_SHIFT-3:0], 5'd6}  +: 2];
	assign px_data[9:8]   = f_16_lo1_p ? l_data[{up_idx_d1a[LINE_SHIFT-2:0], 4'd8}  +: 2] : l_data[{up_idx_d1a[LINE_SHIFT-3:0], 5'd8}  +: 2];
	assign px_data[11:10] = f_16_lo1_p ? l_data[{up_idx_d1b[LINE_SHIFT-2:0], 4'd10} +: 2] : l_data[{up_idx_d1b[LINE_SHIFT-3:0], 5'd10} +: 2];
	assign px_data[13:12] = f_16_lo1_p ? l_data[{up_idx_d1c[LINE_SHIFT-2:0], 4'd12} +: 2] : l_data[{up_idx_d1c[LINE_SHIFT-3:0], 5'd12} +: 2];
	assign px_data[15:14] = f_16_lo1_p ? l_data[{up_idx_d1d[LINE_SHIFT-2:0], 4'd14} +: 2] : l_data[{up_idx_d1d[LINE_SHIFT-3:0], 5'd14} +: 2];
	assign px_data[19:16] = f_16_hi0_p ? 4'd0 : l_data[{up_idx_d2a[LINE_SHIFT-3:0], 5'd16} +: 4];
	assign px_data[23:20] = f_16_hi0_p ? 4'd0 : l_data[{up_idx_d2b[LINE_SHIFT-3:0], 5'd20} +: 4];
	assign px_data[27:24] = f_16_hi1_p ? 4'd0 : l_data[{up_idx_d3a[LINE_SHIFT-3:0], 5'd24} +: 4];
	assign px_data[31:28] = f_16_hi1_p ? 4'd0 : l_data[{up_idx_d3b[LINE_SHIFT-3:0], 5'd28} +: 4];
`endif

	/* Pipelined pixel accumulator (Rule 1 & Rule 4) */
	reg [31:0] sum_px;
	(* keep = "true" *) reg sum_push, sum_push_lo, sum_push_hi;
`ifdef SYNTH_ASIC
	(* keep = "true" *) reg sum_push_m0, sum_push_m1, sum_push_m2, push_w_m0, push_w_m1, push_w_m2;
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
			sum_px[15:0]  <= 16'd0;
			sum_px[31:16] <= 16'd0;
		end else begin
			sum_px[15:0]  <= px_data[15:0];
			sum_px[31:16] <= px_data[31:16];
		end
	end
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
			sum_push <= 1'b0; sum_push_lo <= 1'b0; sum_push_hi <= 1'b0;
			sum_push_m0 <= 1'b0; sum_push_m1 <= 1'b0; sum_push_m2 <= 1'b0;
			push_w_m0   <= 1'b0; push_w_m1   <= 1'b0; push_w_m2   <= 1'b0;
		end else if (abort_d1_of[1]) begin
			sum_push <= 1'b0; sum_push_lo <= 1'b0; sum_push_hi <= 1'b0;
			sum_push_m0 <= 1'b0; sum_push_m1 <= 1'b0; sum_push_m2 <= 1'b0;
			push_w_m0   <= 1'b0; push_w_m1   <= 1'b0; push_w_m2   <= 1'b0;
		end else begin
			sum_push <= pop_o3;
			sum_push_m0 <= pop_o3; sum_push_m1 <= pop_o3; sum_push_m2 <= pop_o3;
			push_w_m0   <= pop_o3; push_w_m1   <= pop_o3; push_w_m2   <= pop_o3;
		end
	end
`else
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
			sum_px[15:0] <= 16'd0;
		end else if (abort_spx_l) begin
			sum_px[15:0] <= 16'd0;
		end else begin
			sum_px[15:0] <= px_data[15:0];
		end
	end
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
			sum_px[31:16] <= 16'd0;
		end else if (abort_spx_h) begin
			sum_px[31:16] <= 16'd0;
		end else begin
			sum_px[31:16] <= px_data[31:16];
		end
	end
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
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
`endif

	(* max_fanout = 16 *) reg [31:0] sum_acc, words_acc;
	reg sum_c16_q, words_c16_q;
`ifdef SYNTH_ASIC
	(* keep = "true", equivalent_register_removal = "no" *) reg sum_c16_sc0, sum_c16_sc1;
	(* keep = "true", equivalent_register_removal = "no" *) reg words_c16_hi, words_c16_sc0, words_c16_sc1;
`endif

	wire [31:0] sum_next, words_inc;
	wire [15:0] scan_sum_hi_p1, scan_words_hi_p1;
	wire sum_c16_w, words_c16_w;
	wire [15:0] up_row_inc, up_x_inc;
	wire [5:0] up_idx_inc;
	wire [4:0] acc_co_unused;
`ifdef SYNTH_ASIC
	/* The unpacker's sums: carry-save 8-bit halves (<= 10 cmos3). */
	wire [7:0] sum_hi_0, sum_hi_1;
	wire [7:0] sum_scan_p1_lo, sum_scan_p1_hi;
	wire sum_c8, sum_c24_0, sum_c24_1, sum_c24_w, sum_co_un0, sum_co_un1;
	wire [7:0] sum_top_2_0, sum_top_2_1;
	wire sum_top_co2_0, sum_top_co2_1;
	wire [1:0] sum_p1_co_un;
	am_add #(.W(8)) a_sum_0   (.a(sum_acc[7:0]),   .b(sum_px[7:0]),   .ci(1'b0),      .s(sum_next[7:0]), .co(sum_c8));
	am_add #(.W(8)) a_sum_1_0 (.a(sum_acc[15:8]),  .b(sum_px[15:8]),  .ci(1'b0),      .s(sum_hi_0),       .co(sum_co_un0));
	am_add #(.W(8)) a_sum_1_1 (.a(sum_acc[15:8]),  .b(sum_px[15:8]),  .ci(1'b1),      .s(sum_hi_1),       .co(sum_co_un1));
	assign sum_next[15:8] = sum_c8 ? sum_hi_1 : sum_hi_0;
	assign sum_c16_w      = sum_c8 ? sum_co_un1 : sum_co_un0;

	am_add #(.W(8)) a_sum_2   (.a(sum_acc[23:16]), .b(sum_px[23:16]), .ci(sum_c16_q), .s(sum_next[23:16]), .co(sum_c24_w));
	am_add #(.W(8)) a_sum_3_0 (.a(sum_acc[31:24]), .b(sum_px[31:24]), .ci(1'b0),      .s(sum_top_2_0),     .co(sum_top_co2_0));
	am_add #(.W(8)) a_sum_3_1 (.a(sum_acc[31:24]), .b(sum_px[31:24]), .ci(1'b1),      .s(sum_top_2_1),     .co(sum_top_co2_1));
	assign sum_next[31:24] = sum_c24_w ? sum_top_2_1 : sum_top_2_0;
	assign sum_c24_0 = sum_top_co2_0 ^ sum_top_co2_1;
	assign sum_c24_1 = 1'b0;

	am_add #(.W(8)) a_sum_p1_l (.a(sum_acc[23:16]), .b(8'd0), .ci(1'b1), .s(sum_scan_p1_lo), .co(sum_p1_co_un[0]));
	am_add #(.W(8)) a_sum_p1_h (.a(sum_acc[31:24]), .b(8'd0), .ci(1'b1), .s(sum_scan_p1_hi), .co(sum_p1_co_un[1]));
	assign scan_sum_hi_p1 = {(&sum_acc[23:16]) ? sum_scan_p1_hi : sum_acc[31:24], sum_scan_p1_lo};

	wire [7:0] words_b0_inc, words_b1_inc, words_b2_inc, words_b3_inc;
	wire [7:0] words_p1_lo, words_p1_hi;
	wire [5:0] words_co_unused;
	am_add #(.W(8)) a_w_0 (.a(words_acc[7:0]),   .b(8'd0), .ci(1'b1), .s(words_b0_inc), .co(words_co_unused[0]));
	am_add #(.W(8)) a_w_1 (.a(words_acc[15:8]),  .b(8'd0), .ci(1'b1), .s(words_b1_inc), .co(words_co_unused[1]));
	assign words_inc[15:0] = {(&words_acc[7:0]) ? words_b1_inc : words_acc[15:8], words_b0_inc};
	assign words_c16_w = &words_acc[15:0];
	am_add #(.W(8)) a_w_2 (.a(words_acc[23:16]), .b(8'd0), .ci(1'b1), .s(words_b2_inc), .co(words_co_unused[2]));
	am_add #(.W(8)) a_w_3 (.a(words_acc[31:24]), .b(8'd0), .ci(1'b1), .s(words_b3_inc), .co(words_co_unused[3]));
	assign words_inc[31:16] = {
		(words_c16_hi && (&words_acc[23:16])) ? words_b3_inc : words_acc[31:24],
		words_c16_q ? words_b2_inc : words_acc[23:16]
	};
	am_add #(.W(8)) a_wp1_l (.a(words_acc[23:16]), .b(8'd0), .ci(1'b1), .s(words_p1_lo), .co(words_co_unused[4]));
	am_add #(.W(8)) a_wp1_h (.a(words_acc[31:24]), .b(8'd0), .ci(1'b1), .s(words_p1_hi), .co(words_co_unused[5]));
	assign scan_words_hi_p1 = {(&words_acc[23:16]) ? words_p1_hi : words_acc[31:24], words_p1_lo};

	wire [7:0] up_x_lo_inc, up_x_hi_inc;
	am_add #(.W(16)) a_urow (.a(up_row),     .b(16'd0), .ci(1'b1), .s(up_row_inc),  .co(acc_co_unused[0]));
	am_add #(.W(8))  a_ux_l (.a(up_x[7:0]),  .b(8'd0),  .ci(1'b1), .s(up_x_lo_inc), .co(acc_co_unused[1]));
	am_add #(.W(8))  a_ux_h (.a(up_x[15:8]), .b(8'd0),  .ci(1'b1), .s(up_x_hi_inc), .co(acc_co_unused[3]));
	assign up_x_inc = {(&up_x[7:0]) ? up_x_hi_inc : up_x[15:8], up_x_lo_inc};
	am_add #(.W(6))  a_uidx (.a(up_idx),     .b(6'd0),  .ci(1'b1), .s(up_idx_inc),  .co(acc_co_unused[2]));
	wire [5:0] up_idx_inc_b;
	wire uidxb_co_un;
	am_add #(.W(6))  a_uidx_b (.a(up_idx_m), .b(6'd0),  .ci(1'b1), .s(up_idx_inc_b), .co(uidxb_co_un));
	assign acc_co_unused[4] = sum_c24_0 ^ sum_c24_1 ^ (&sum_p1_co_un) ^ (&words_co_unused) ^ uidxb_co_un;
	wire unused_dma_sum_top = 1'b0;
`else
	am_add #(.W(32)) a_sum  (.a(sum_acc),   .b(sum_px), .ci(1'b0), .s(sum_next),   .co(acc_co_unused[3]));
	am_add #(.W(32)) a_w    (.a(words_acc), .b(32'd0),  .ci(1'b1), .s(words_inc),  .co(acc_co_unused[4]));
	am_add #(.W(16)) a_urow (.a(up_row),    .b(16'd0),  .ci(1'b1), .s(up_row_inc), .co(acc_co_unused[0]));
	am_add #(.W(16)) a_ux   (.a(up_x),      .b(16'd0),  .ci(1'b1), .s(up_x_inc),   .co(acc_co_unused[1]));
	am_add #(.W(6))  a_uidx (.a(up_idx),    .b(6'd0),   .ci(1'b1), .s(up_idx_inc), .co(acc_co_unused[2]));
	assign sum_c16_w = 1'b0;
	assign words_c16_w = 1'b0;
	assign scan_sum_hi_p1 = sum_acc[31:16];
	assign scan_words_hi_p1 = words_acc[31:16];
	wire unused_dma_sum_top = sum_c16_q ^ words_c16_q;
`endif

`ifdef SYNTH_ASIC
	assign done = !rq_active_done && !start_d1[12] && !up_active && !sum_push && !o_valid_q[0];
`else
	assign done = !rq_active_done && !up_active && !sum_push;
`endif

`ifdef SYNTH_KINTEX7
	wire push_w_lo, push_w_hi, push_up0, push_up1, push_idx_lo, push_idx_hi;
	(* keep = "true" *) LUT2 #(.INIT(4'h8)) u_buf_pwl   (.I0(px_valid), .I1(px_ready), .O(push_w_lo));
	(* keep = "true" *) LUT2 #(.INIT(4'h8)) u_buf_pwh   (.I0(px_valid), .I1(px_ready), .O(push_w_hi));
	(* keep = "true" *) LUT2 #(.INIT(4'h8)) u_buf_pup0  (.I0(px_valid), .I1(px_ready), .O(push_up0));
	(* keep = "true" *) LUT2 #(.INIT(4'h8)) u_buf_pup1  (.I0(px_valid), .I1(px_ready), .O(push_up1));
	(* keep = "true" *) LUT2 #(.INIT(4'h8)) u_buf_pidxl (.I0(px_valid), .I1(px_ready), .O(push_idx_lo));
	(* keep = "true" *) LUT2 #(.INIT(4'h8)) u_buf_pidxh (.I0(px_valid), .I1(px_ready), .O(push_idx_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire push_w_lo, push_w_hi, push_up0, push_up1, push_idx_lo, push_idx_hi;
	(* keep = "true" *) LUT2 #(.INIT(4'h8)) u_buf_pwl   (.I0(px_valid), .I1(px_ready), .O(push_w_lo));
	(* keep = "true" *) LUT2 #(.INIT(4'h8)) u_buf_pwh   (.I0(px_valid), .I1(px_ready), .O(push_w_hi));
	(* keep = "true" *) LUT2 #(.INIT(4'h8)) u_buf_pup0  (.I0(px_valid), .I1(px_ready), .O(push_up0));
	(* keep = "true" *) LUT2 #(.INIT(4'h8)) u_buf_pup1  (.I0(px_valid), .I1(px_ready), .O(push_up1));
	(* keep = "true" *) LUT2 #(.INIT(4'h8)) u_buf_pidxl (.I0(px_valid), .I1(px_ready), .O(push_idx_lo));
	(* keep = "true" *) LUT2 #(.INIT(4'h8)) u_buf_pidxh (.I0(px_valid), .I1(px_ready), .O(push_idx_hi));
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

`ifdef SYNTH_ASIC
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
			up_active <= 1'b0;
			up_active_v <= 22'd0;
		end else begin
			if (abort_v[9]) begin
				up_active <= 1'b0;
				up_active_v[9:0] <= 10'd0;
			end else if (start_d2[4]) begin
				up_active <= frame_nz_d1[0];
				up_active_v[9:0] <= {10{frame_nz_d1[0]}};
			end else if (push_v[1] && row_end_b[1] && row_h_end) begin
				up_active <= 1'b0;
				up_active_v[9:0] <= 10'd0;
			end

			if (abort_v[11]) begin
				up_active_v[13:10] <= 4'd0;
				up_active_v[21:14] <= 8'd0;
			end else if (start_d2[6]) begin
				up_active_v[13:10] <= {4{frame_nz_d1[1]}};
				up_active_v[21:14] <= {8{frame_nz_d1[1]}};
			end else begin
				if (push_v[1] && row_end_b[1] && row_h_end)
					up_active_v[13:10] <= 4'd0;
				if (push_v[12] && row_end_b[1] && row_h_end)
					up_active_v[21:14] <= 8'd0;
			end
		end
	end
`else
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			up_active <= 1'b0;
		else if (abort_act)
			up_active <= start_up && fb_w_ff != 16'd0 && fb_h_c0 != 16'd0;
		else if (push_up1 && row_end_act && row_h_end)
			up_active <= 1'b0;
	end
`endif

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			f_w_last <= 16'd0;
`ifdef SYNTH_ASIC
		else begin
			if (start_d2[0]) f_w_last[13:0]  <= calc_w_last[13:0];
			if (start_d2[1]) f_w_last[15:14] <= calc_w_last[15:14];
		end
`else
		else if (abort_fw_l)
			f_w_last <= calc_w_last;
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			f_w_m2 <= 16'd0;
`ifdef SYNTH_ASIC
		else begin
			if (start_d2[1]) f_w_m2[11:0]  <= calc_w_m2[11:0];
			if (start_d2[2]) f_w_m2[15:12] <= calc_w_m2[15:12];
		end
`else
		else if (abort_fw_m)
			f_w_m2 <= calc_w_m2;
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			scan_sum[15:0] <= 16'd0;
`ifdef SYNTH_ASIC
		else begin
			if (abort_d1_acc[6]) scan_sum[10:0]  <= sum_acc[10:0];
			if (abort_d1_acc[7]) scan_sum[15:11] <= sum_acc[15:11];
		end
`else
		else if (abort_scan_l)
			scan_sum[15:0] <= sum_acc[15:0];
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			scan_sum[31:16] <= 16'd0;
`ifdef SYNTH_ASIC
		else begin
			if (abort_d1_acc[7]) scan_sum[23:16] <= sum_c16_sc0 ? scan_sum_hi_p1[7:0]  : sum_acc[23:16];
			if (abort_d1_acc[8]) scan_sum[31:24] <= sum_c16_sc1 ? scan_sum_hi_p1[15:8] : sum_acc[31:24];
		end
`else
		else if (abort_scan_h)
			scan_sum[31:16] <= sum_c16_q ? scan_sum_hi_p1 : sum_acc[31:16];
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			scan_words[15:0] <= 16'd0;
`ifdef SYNTH_ASIC
		else begin
			if (abort_d1_acc[9])  scan_words[10:0]  <= words_acc[10:0];
			if (abort_d1_acc[10]) scan_words[15:11] <= words_acc[15:11];
		end
`else
		else if (abort_sw_l)
			scan_words[15:0] <= words_acc[15:0];
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			scan_words[31:16] <= 16'd0;
`ifdef SYNTH_ASIC
		else begin
			if (abort_d1_acc[10]) scan_words[23:16] <= words_c16_sc0 ? scan_words_hi_p1[7:0]  : words_acc[23:16];
			if (abort_d1_acc[11]) scan_words[31:24] <= words_c16_sc1 ? scan_words_hi_p1[15:8] : words_acc[31:24];
		end
`else
		else if (abort_sw_h)
			scan_words[31:16] <= words_c16_q ? scan_words_hi_p1 : words_acc[31:16];
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
			sum_acc[15:0] <= 16'd0;
			sum_c16_q     <= 1'b0;
`ifdef SYNTH_ASIC
			sum_c16_sc0 <= 1'b0;
			sum_c16_sc1 <= 1'b0;
		end else begin
			if (abort_d1_acc[0])      sum_acc[11:0]  <= 12'd0;
			else if (sum_push_m0 && !abort_v[3]) sum_acc[11:0]  <= sum_next[11:0];
			if (abort_d1_acc[1]) begin
				sum_acc[15:12] <= 4'd0;
				sum_c16_q      <= 1'b0;
				sum_c16_sc0    <= 1'b0;
				sum_c16_sc1    <= 1'b0;
			end else if (sum_push_m1 && !abort_v[4]) begin
				sum_acc[15:12] <= sum_next[15:12];
				sum_c16_q      <= sum_c16_w;
				sum_c16_sc0    <= sum_c16_w;
				sum_c16_sc1    <= sum_c16_w;
			end
		end
`else
		end else begin
			if (abort_sum_l) begin
				sum_acc[7:0] <= 8'd0;
			end else if (sum_push_lo) begin
				sum_acc[7:0] <= sum_next[7:0];
			end
			if (abort_sum_lb) begin
				sum_acc[15:8] <= 8'd0;
				sum_c16_q     <= 1'b0;
			end else if (sum_push_lo) begin
				sum_acc[15:8] <= sum_next[15:8];
				sum_c16_q     <= sum_c16_w;
			end
		end
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			sum_acc[31:16] <= 16'd0;
`ifdef SYNTH_ASIC
		else begin
			if (abort_d1_acc[1])      sum_acc[23:16] <= 8'd0;
			else if (sum_push_m1 && !abort_v[4]) sum_acc[23:16] <= sum_next[23:16];
			if (abort_d1_acc[2])      sum_acc[31:24] <= 8'd0;
			else if (sum_push_m2 && !abort_v[5]) sum_acc[31:24] <= sum_next[31:24];
		end
`else
		else begin
			if (abort_sum_h) sum_acc[23:16] <= 8'd0;
			else if (sum_push_hi) sum_acc[23:16] <= sum_next[23:16];
			if (abort_sum_hb) sum_acc[31:24] <= 8'd0;
			else if (sum_push_hi) sum_acc[31:24] <= sum_next[31:24];
		end
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
			words_acc[15:0] <= 16'd0;
			words_c16_q     <= 1'b0;
`ifdef SYNTH_ASIC
			words_c16_hi  <= 1'b0;
			words_c16_sc0 <= 1'b0;
			words_c16_sc1 <= 1'b0;
		end else begin
			if (abort_d1_acc[3])      words_acc[3:0]  <= 4'd0;
			else if (push_w_m0 && !abort_v[5]) words_acc[3:0]  <= words_inc[3:0];
			if (abort_d1_acc[4]) begin
				words_acc[14:4] <= 11'd0;
				words_c16_q     <= 1'b0;
				words_c16_hi    <= 1'b0;
				words_c16_sc0   <= 1'b0;
				words_c16_sc1   <= 1'b0;
			end else if (push_w_m1 && !abort_v[6]) begin
				words_acc[14:4] <= words_inc[14:4];
				words_c16_q     <= words_c16_w;
				words_c16_hi    <= words_c16_w;
				words_c16_sc0   <= words_c16_w;
				words_c16_sc1   <= words_c16_w;
			end
			if (abort_d1_acc[5])      words_acc[15] <= 1'b0;
			else if (push_w_m2 && !abort_v[7]) words_acc[15] <= words_inc[15];
		end
`else
		end else begin
			if (abort_w_l) begin
				words_acc[7:0] <= 8'd0;
			end else if (push_w_lo) begin
				words_acc[7:0] <= words_inc[7:0];
			end
			if (abort_w_lb) begin
				words_acc[15:8] <= 8'd0;
				words_c16_q     <= 1'b0;
			end else if (push_w_lo) begin
				words_acc[15:8] <= words_inc[15:8];
				words_c16_q     <= words_c16_w;
			end
		end
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			words_acc[31:16] <= 16'd0;
`ifdef SYNTH_ASIC
		else begin
			if (abort_d1_acc[5])      words_acc[27:16] <= 12'd0;
			else if (push_w_m2 && !abort_v[7]) words_acc[27:16] <= words_inc[27:16];
			if (abort_d1_acc[3])      words_acc[31:28] <= 4'd0;
			else if (push_w_m0 && !abort_v[2]) words_acc[31:28] <= words_inc[31:28];
		end
`else
		else begin
			if (abort_w_h) words_acc[23:16] <= 8'd0;
			else if (push_w_hi) words_acc[23:16] <= words_inc[23:16];
			if (abort_w_hb) words_acc[31:24] <= 8'd0;
			else if (push_w_hi) words_acc[31:24] <= words_inc[31:24];
		end
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			up_x <= 16'd0;
`ifdef SYNTH_ASIC
		else begin
			if (abort_d2_up[0])    up_x[11:0]  <= 12'd0;
			else if (push_v[2])    up_x[11:0]  <= row_end_b[2] ? 12'd0 : up_x_inc[11:0];
			if (abort_d2_up[3])    up_x[15:12] <= 4'd0;
			else if (push_v[5])    up_x[15:12] <= row_end_b[4] ? 4'd0 : up_x_inc[15:12];
		end
`else
		else begin
			if (abort_x) up_x[7:0] <= 8'd0;
			else if (push_up0) up_x[7:0] <= row_end_x ? 8'd0 : up_x_inc[7:0];
			if (abort_xb) up_x[15:8] <= 8'd0;
			else if (push_up0) up_x[15:8] <= row_end_x ? 8'd0 : up_x_inc[15:8];
		end
`endif
	end

	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] up_idx_m;
`ifdef SYNTH_ASIC
	integer ip;
`endif
	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
			up_idx[2:0]   <= 3'd0;
			up_idx_m[2:0] <= 3'd0;
			ppl_match_r   <= 1'b0;
`ifdef SYNTH_ASIC
			ppl_match_b   <= 1'b0;
			ppl_match_idx <= 6'd0;
			for (ip = 0; ip < 16; ip = ip + 1) up_idx_p0_lo[ip] <= 1'b0;
			for (ip = 0; ip < 8;  ip = ip + 1) up_idx_p0_m[ip]  <= {(LINE_SHIFT-2){1'b0}};
			for (ip = 0; ip < 8;  ip = ip + 1) up_idx_p1_lo[ip] <= 2'd0;
			for (ip = 0; ip < 4;  ip = ip + 1) up_idx_p1_hi[ip] <= {(LINE_SHIFT-4){1'b0}};
		end else begin
			if (abort_v[2]) begin
				ppl_match_b   <= 1'b0;
				ppl_match_idx <= 6'd0;
			end else if (push_v[12]) begin
				ppl_match_b   <= (row_end_b[4] || ppl_match_idx[0]) ? 1'b0 : (up_idx == ppl_m2);
				ppl_match_idx <= {6{(row_end_b[4] || ppl_match_idx[0]) ? 1'b0 : (up_idx == ppl_m2)}};
			end

			if (abort_d2_up[2]) begin
				up_idx[2:0]     <= 3'd0;
				up_idx_m[2:0]   <= 3'd0;
				up_idx_p1_lo[7] <= 2'd0;
			end else if (push_v[4]) begin
				up_idx[2:0]     <= (row_end_idx[0] || ppl_match_idx[0]) ? 3'd0 : up_idx_inc[2:0];
				up_idx_m[2:0]   <= (row_end_idx[0] || ppl_match_idx[0]) ? 3'd0 : up_idx_inc[2:0];
				up_idx_p1_lo[7] <= (row_end_idx[0] || ppl_match_idx[0]) ? 2'd0 : up_idx_inc_b[1:0];
			end

			if (abort_d2_up[4])      for (ip = 0;  ip < 15; ip = ip + 1) up_idx_p0_lo[ip] <= 1'b0;
			else if (push_v[6]) begin
				for (ip = 0;  ip < 12; ip = ip + 1) up_idx_p0_lo[ip] <= (row_end_idx[1] || ppl_match_idx[1]) ? 1'b0 : up_idx_inc[0];
				for (ip = 12; ip < 15; ip = ip + 1) up_idx_p0_lo[ip] <= (row_end_idx[1] || ppl_match_idx[1]) ? 1'b0 : up_idx_inc_b[0];
			end

			if (abort_d2_up[5]) begin
				up_idx_p0_lo[15] <= 1'b0;
				for (ip = 0;  ip < 3;  ip = ip + 1) up_idx_p0_m[ip]  <= {(LINE_SHIFT-2){1'b0}};
			end else if (push_v[7]) begin
				up_idx_p0_lo[15] <= (row_end_idx[2] || ppl_match_idx[2]) ? 1'b0 : up_idx_inc_b[0];
				for (ip = 0;  ip < 3;  ip = ip + 1) up_idx_p0_m[ip]  <= (row_end_idx[2] || ppl_match_idx[2]) ? {(LINE_SHIFT-2){1'b0}} : up_idx_inc[LINE_SHIFT-2:1];
			end

			if (abort_d2_up[6]) begin
				for (ip = 3;  ip < 6;  ip = ip + 1) up_idx_p0_m[ip]  <= {(LINE_SHIFT-2){1'b0}};
				up_idx_p1_hi[0] <= {(LINE_SHIFT-4){1'b0}};
			end else if (push_v[8]) begin
				for (ip = 3;  ip < 6;  ip = ip + 1) up_idx_p0_m[ip]  <= (row_end_idx[3] || ppl_match_idx[3]) ? {(LINE_SHIFT-2){1'b0}} : up_idx_inc[LINE_SHIFT-2:1];
				up_idx_p1_hi[0] <= (row_end_idx[3] || ppl_match_idx[3]) ? {(LINE_SHIFT-4){1'b0}} : up_idx_inc_b[LINE_SHIFT-3:2];
			end

			if (abort_d2_up[7]) begin
				up_idx_p0_m[6]  <= {(LINE_SHIFT-2){1'b0}};
				up_idx_p0_m[7]  <= {(LINE_SHIFT-2){1'b0}};
				for (ip = 1;  ip < 3;  ip = ip + 1) up_idx_p1_hi[ip] <= {(LINE_SHIFT-4){1'b0}};
			end else if (push_v[9]) begin
				up_idx_p0_m[6]  <= (row_end_idx[4] || ppl_match_idx[4]) ? {(LINE_SHIFT-2){1'b0}} : up_idx_inc[LINE_SHIFT-2:1];
				up_idx_p0_m[7]  <= (row_end_idx[4] || ppl_match_idx[4]) ? {(LINE_SHIFT-2){1'b0}} : up_idx_inc[LINE_SHIFT-2:1];
				for (ip = 1;  ip < 3;  ip = ip + 1) up_idx_p1_hi[ip] <= (row_end_idx[4] || ppl_match_idx[4]) ? {(LINE_SHIFT-4){1'b0}} : up_idx_inc_b[LINE_SHIFT-3:2];
			end

			if (abort_d2_up[3])      up_idx_p1_hi[3] <= {(LINE_SHIFT-4){1'b0}};
			else if (push_v[15])     up_idx_p1_hi[3] <= (row_end_idx[4] || ppl_match_idx[4]) ? {(LINE_SHIFT-4){1'b0}} : up_idx_inc_b[LINE_SHIFT-3:2];

			if (abort_d2_up[8])      for (ip = 0; ip < 7; ip = ip + 1) up_idx_p1_lo[ip] <= 2'd0;
			else if (push_v[10])     for (ip = 0; ip < 7; ip = ip + 1) up_idx_p1_lo[ip] <= (row_end_idx[5] || ppl_match_idx[5]) ? 2'd0 : up_idx_inc_b[1:0];
		end
`else
		end else if (abort_idx) begin
			up_idx[2:0]   <= 3'd0;
			up_idx_m[2:0] <= 3'd0;
			ppl_match_r   <= 1'b0;
		end else if (push_idx_lo) begin
			up_idx[2:0]   <= row_end_idx0 ? 3'd0 : (ppl_match ? 3'd0 : up_idx_inc[2:0]);
			up_idx_m[2:0] <= row_end_idx0 ? 3'd0 : (ppl_match ? 3'd0 : up_idx_inc[2:0]);
			ppl_match_r   <= (row_end_idx0 || ppl_match) ? 1'b0 : (up_idx == ppl_m2);
		end
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high) begin
			up_idx[5:3]   <= 3'd0;
			up_idx_m[5:3] <= 3'd0;
`ifdef SYNTH_ASIC
		end else begin
			if (abort_d2_up[2]) begin
				up_idx[5:3]   <= 3'd0;
				up_idx_m[5:3] <= 3'd0;
			end else if (push_v[4]) begin
				up_idx[5:3]   <= (row_end_idx[0] || ppl_match_idx[0]) ? 3'd0 : up_idx_inc[5:3];
				up_idx_m[5:3] <= (row_end_idx[0] || ppl_match_idx[0]) ? 3'd0 : up_idx_inc[5:3];
			end
		end
`else
		end else if (abort_idx) begin
			up_idx[5:3]   <= 3'd0;
			up_idx_m[5:3] <= 3'd0;
		end else if (push_idx_hi) begin
			up_idx[5:3]   <= row_end_idx1 ? 3'd0 : (ppl_match ? 3'd0 : up_idx_inc[5:3]);
			up_idx_m[5:3] <= row_end_idx1 ? 3'd0 : (ppl_match ? 3'd0 : up_idx_inc[5:3]);
		end
`endif
	end

	always @(posedge clk or posedge dma_rst_high) begin
		if (dma_rst_high)
			up_row <= 16'd0;
`ifdef SYNTH_ASIC
		else begin
			if (abort_d2_up[1])                     up_row[14:0] <= 15'd0;
			else if (push_v[3] && row_end_b[3])     up_row[14:0] <= up_row_inc[14:0];
			if (abort_d2_up[3])                     up_row[15]   <= 1'b0;
			else if (push_v[5] && row_end_b[4])     up_row[15]   <= up_row_inc[15];
		end
`else
		else begin
			if (abort_row) up_row[7:0] <= 8'd0;
			else if (push_up1 && row_end_row) up_row[7:0] <= up_row_inc[7:0];
			if (abort_rowb) up_row[15:8] <= 8'd0;
			else if (push_up1 && row_end_row) up_row[15:8] <= up_row_inc[15:8];
		end
`endif
	end

	wire unused_ok = &{1'b0, fb_base[LINE_SHIFT-1:0], fb_stride[LINE_SHIFT-1:0],
		rsp_tag[7:4], l_in_ready, up_idx[5:LINE_SHIFT-1], up_idx_m[5:LINE_SHIFT-1], row_co_unused_v, rq_co_unused,
		up_co_unused, acc_co_unused, u_co_unused, rsp_err_ctl, f_nl, f_w, f_h, ppl,
`ifdef SYNTH_ASIC
		rsp_err_grp, unused_clr_rq, unused_pwb, ofifo_co_un,
		rq_active_iss, abort_ctl, k_is_nl, keep, ppl_match, sum_push_lo, sum_push_hi,
`else
		abort_rsp_k1, abort_rsp_e1,
`endif
		unused_dma_sum_top, l_fifo_co_unused, nrow_c16_q,
		nrow_rdy_nr, nrow_rdy_nr2, nrow_rdy_nhi};
endmodule

`default_nettype wire
