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
	parameter LFIFO_LOG2 = 5,	/* 32 entries (ws001-p038) */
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
	output reg req_valid_ctl,
	output reg req_valid_tag,
	output reg req_valid_l0,
	output reg req_valid_l1,
	output reg req_valid_l2,
	output reg req_valid_l3,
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

	(* keep = "true", equivalent_register_removal = "no" *) reg [14:0] enable_q_ab;
	wire enable_q = enable_q_ab[0];
	wire enable_q_ab0 = enable_q_ab[0];
	wire enable_q_ab1 = enable_q_ab[1];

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
	reg [6:0] epoch;
	(* keep = "true", equivalent_register_removal = "no" *) reg [6:0] epoch_b;
	reg [6:0] tag_q;
	assign req_tag = {1'b0, tag_q};
	reg [1:0] f_fmt;
	assign active_fmt = f_fmt;

	/* The frame's parameters. */
	reg [13:0] f_stride_lo;
	reg [AW-1:14] f_stride_hi;
	wire [AW-1:0] f_stride = {f_stride_hi, f_stride_lo};
	wire [15:0] f_w = 16'd0, f_h = 16'd0;
	(* keep = "true" *) reg f_16, f_16_lo0, f_16_lo1, f_16_hi0, f_16_hi1;
	localparam RB16_W = 17 - LINE_SHIFT;
	localparam RB32_W = 18 - LINE_SHIFT;
	wire [15:0] rb_hi_32 = {{(16 - RB32_W){1'b0}}, fb_w_nl0[15:LINE_SHIFT-2]};
	wire [15:0] rb_hi_16 = {{(16 - RB16_W){1'b0}}, fb_w_nl1[15:LINE_SHIFT-1]};
	wire rb_lo_nz_32 = |fb_w_nl0[LINE_SHIFT-3:0];
	wire rb_lo_nz_16 = |fb_w_nl1[LINE_SHIFT-2:0];
	wire [15:0] calc_nl_last, calc_nl_m2;
	wire nl_is_1;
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
	assign calc_nl_last = {(nfx16 && fmt_is16_lh) ? nl_last_16[15:8] : nl_last_32[15:8], (nfx16 && fmt_is16_ll) ? nl_last_16[7:0] : nl_last_32[7:0]};
	assign calc_nl_m2   = {(nfx16 && fmt_is16_mh) ? nl_m2_16[15:8]   : nl_m2_32[15:8],   (nfx16 && fmt_is16_ml) ? nl_m2_16[7:0]   : nl_m2_32[7:0]};
	wire nl_is_1_32 = ~(|rb_hi_32) || (~(|(rb_hi_32 ^ 16'd1)) && !rb_lo_nz32_d1[4]);
	wire nl_is_1_16 = ~(|rb_hi_16) || (~(|(rb_hi_16 ^ 16'd1)) && !rb_lo_nz16_d1[4]);
	assign nl_is_1 = (nfx16 && fmt_is16_n) ? nl_is_1_16 : nl_is_1_32;

	/* Requests. */
	reg rq_active;
	(* extract_reset = "no" *) reg [15:0] rq_k;
	(* extract_reset = "no" *) reg [15:0] rq_row;
	reg k_is_nl_r, row_is_last_r;
	wire [15:0] f_nl = 16'd0;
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
	wire req_valid_iss = req_valid, req_valid_idle = req_valid;
	wire req_v_ctl = req_valid;
	wire req_ready_iss = req_ready;
	wire take = req_valid && req_ready;
	wire take_infl = take, take_used = take, take_ctl = take;
	wire unused_clr_rq = 1'b0;
	wire rsp_read = rsp_valid && !rsp_write;
	localparam [LFIFO_LOG2-1:0] LFIFO_M1_LO = LFIFO - 1;
	localparam [LFIFO_LOG2-1:0] LFIFO_M2_LO = LFIFO - 2;
	(* max_fanout = 16 *) reg [LFIFO_LOG2:0] used;
	reg used_ge31_r, used_ge32_r;
	wire [LFIFO_LOG2:0] used_inc, used_dec;
	wire [1:0] u_co_unused;
	am_add #(.W(LFIFO_LOG2 + 1)) a_uinc (.a(used), .b({(LFIFO_LOG2 + 1){1'b0}}), .ci(1'b1), .s(used_inc), .co(u_co_unused[0]));
	am_sub #(.W(LFIFO_LOG2 + 1)) s_udec (.a(used), .b({(LFIFO_LOG2 + 1){1'b0}}), .bi(1'b1), .d(used_dec), .bo(u_co_unused[1]));

	wire rq_active_iss = rq_active;
	wire rq_active_done = rq_active;
	(* keep = "true", equivalent_register_removal = "no" *) reg nrow_rdy_r, nrow_rdy_nr, nrow_rdy_nr2, nrow_rdy_nhi;
	wire iss_room = req_valid_iss ? (!used_ge31_r && req_ready_iss) : !used_ge32_r;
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
	wire [15:0] rq_row_inc, calc_h_last, calc_h_m2, rq_k_inc;
	(* max_fanout = 16 *) reg [15:0] f_nl_last, f_nl_m2, f_h_last, f_h_m2;
	wire [AW-1:0] rq_cur_inc;
	wire [13:0] rq_co_unused;

	assign rq_co_unused[0] = 1'b0;
	am_add #(.W(LFIFO_LOG2 + 1)) a_infl (.a(inflight), .b({(LFIFO_LOG2 + 1){1'b0}}), .ci(1'b1), .s(infl_inc),
		.co(rq_co_unused[1]));
	am_sub #(.W(LFIFO_LOG2 + 1)) s_infl (.a(inflight), .b({(LFIFO_LOG2 + 1){1'b0}}), .bi(1'b1), .d(infl_dec),
		.bo(rq_co_unused[2]));
	am_add #(.W(7)) a_epoch (.a(epoch), .b(7'd0), .ci(1'b1), .s(epoch_inc), .co(rq_co_unused[3]));
	assign rq_co_unused[4] = 1'b0;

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

	/* 2-cycle pipelined carry-select adder for rq_next_row_r = rq_row_line + f_stride. */
	wire [3:0] nrow_n0, nrow_n1_0, nrow_n1_1;
	wire [7:0] nrow_b1_0, nrow_b1_1, nrow_b2;
	wire [AW-25:0] nrow_b3_0, nrow_b3_1;
	wire nrow_c4, nrow_c8_0, nrow_c8_1, nrow_c16_0, nrow_c16_1, nrow_c24;
	wire [1:0] nrow_hi_co_un;
	am_add #(.W(4)) a_nrow_0a   (.a(rq_row_line[3:0]),   .b(f_stride[3:0]),   .ci(1'b0),       .s(nrow_n0),   .co(nrow_c4));
	am_add #(.W(4)) a_nrow_0b_0 (.a(rq_row_line[7:4]),   .b(f_stride[7:4]),   .ci(1'b0),       .s(nrow_n1_0), .co(nrow_c8_0));
	am_add #(.W(4)) a_nrow_0b_1 (.a(rq_row_line[7:4]),   .b(f_stride[7:4]),   .ci(1'b1),       .s(nrow_n1_1), .co(nrow_c8_1));
	am_add #(.W(8)) a_nrow_1_0  (.a(rq_row_line[15:8]),  .b(f_stride[15:8]),  .ci(1'b0),       .s(nrow_b1_0), .co(nrow_c16_0));
	am_add #(.W(8)) a_nrow_1_1  (.a(rq_row_line[15:8]),  .b(f_stride[15:8]),  .ci(1'b1),       .s(nrow_b1_1), .co(nrow_c16_1));
	am_add #(.W(8)) a_nrow_2    (.a(rq_row_line[23:16]), .b(f_stride[23:16]), .ci(nrow_c16_q), .s(nrow_b2),   .co(nrow_c24));
	am_add #(.W(AW-24)) a_nrow_3_0 (.a(rq_row_line[AW-1:24]), .b(f_stride[AW-1:24]), .ci(1'b0), .s(nrow_b3_0), .co(nrow_hi_co_un[0]));
	am_add #(.W(AW-24)) a_nrow_3_1 (.a(rq_row_line[AW-1:24]), .b(f_stride[AW-1:24]), .ci(1'b1), .s(nrow_b3_1), .co(nrow_hi_co_un[1]));
	wire nrow_c8 = nrow_c4 ? nrow_c8_1 : nrow_c8_0;
	wire [15:0] nrow_lo_w = {
		nrow_c8 ? nrow_b1_1 : nrow_b1_0,
		nrow_c4 ? nrow_n1_1 : nrow_n1_0,
		nrow_n0
	};
	wire nrow_c16_0_cmp = (rq_row_line[15:8] >  ~f_stride[15:8]);
	wire nrow_c16_1_cmp = (rq_row_line[15:8] >= ~f_stride[15:8]);
	wire nrow_c16_w = nrow_c8 ? nrow_c16_1_cmp : nrow_c16_0_cmp;
	wire [AW-1:16] nrow_hi_w = {nrow_c24 ? nrow_b3_1 : nrow_b3_0, nrow_b2};

	/* 8-bit/4-bit chunks for AW-bit rq_cur increment (<= 10 cmos3). */
	wire [7:0] cur_b0, cur_b2;
	wire [3:0] cur_b1_lo, cur_b1_hi;
	wire [AW-25:0] cur_b3;
	wire [3:0] cur_co_unused;
	am_add #(.W(8))     a_cur_0   (.a(rq_cur[7:0]),     .b(8'd0),            .ci(1'b1), .s(cur_b0),    .co(cur_co_unused[0]));
	am_add #(.W(4))     a_cur_1a  (.a(rq_cur[11:8]),    .b(4'd0),            .ci(1'b1), .s(cur_b1_lo), .co(cur_co_unused[1]));
	am_add #(.W(4))     a_cur_1b  (.a(rq_cur[15:12]),   .b(4'd0),            .ci(1'b1), .s(cur_b1_hi), .co(cur_co_unused[3]));
	am_add #(.W(8))     a_cur_2   (.a(rq_cur[23:16]),   .b(8'd0),            .ci(1'b1), .s(cur_b2),    .co(cur_co_unused[2]));
	am_add #(.W(AW-24)) a_cur_3   (.a(rq_cur[AW-1:24]), .b({(AW-24){1'b0}}), .ci(1'b1), .s(cur_b3),    .co(rq_co_unused[11]));
	wire cur_g0  = &rq_cur[7:0];
	wire cur_g1a = &rq_cur[11:8];
	wire cur_g1  = cur_g1a && (&rq_cur[15:12]);
	wire cur_g2  = &rq_cur[23:16];
	wire cur_a1  = cur_g0 && cur_g1;
	wire cur_a2  = cur_a1 && cur_g2;
	wire [7:0] cur_b1 = {cur_g1a ? cur_b1_hi : rq_cur[15:12], cur_b1_lo};
	assign rq_cur_inc = {
		cur_a2 ? cur_b3 : rq_cur[AW-1:24],
		cur_a1 ? cur_b2 : rq_cur[23:16],
		cur_g0 ? cur_b1 : rq_cur[15:8],
		cur_b0
	};
	assign rq_co_unused[12] = &cur_co_unused;
	assign rq_co_unused[13] = (&nrow_hi_co_un) ^ nrow_c16_0 ^ nrow_c16_1;

	wire k_is_nl = k_is_nl_r;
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
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rq_k <= 16'd0;
			k_is_nl_r <= 1'b0;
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
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rq_row <= 16'd0;
			row_is_last_r <= 1'b0;
		end else begin
			if (abort_d1_r0) rq_row[7:0]  <= 8'd0;
			else if (issue_step_ctlr  && k_is_nl_d0) rq_row[7:0]  <= rq_row_inc[7:0];
			if (abort_d1_r1) rq_row[15:8] <= 8'd0;
			else if (issue_step_ctlr2 && k_is_nl_d1) rq_row[15:8] <= rq_row_inc[15:8];
			if (start_d1[1]) row_is_last_r <= ~(|(fb_h_c0 ^ 16'd1));
			else if (issue_step_ctlk && k_is_nl_d1) row_is_last_r <= (rq_row == f_h_m2);
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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
	end

	wire l_pop;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			used        <= {(LFIFO_LOG2 + 1){1'b0}};
			used_ge31_r <= 1'b0;
			used_ge32_r <= 1'b0;
		end else if (abort_d1_used) begin
			used        <= {(LFIFO_LOG2 + 1){1'b0}};
			used_ge31_r <= 1'b0;
			used_ge32_r <= 1'b0;
		end else begin
			case ({take_used && (tag_q == epoch),
				l_pop_v[4]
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
		if (!rst_n)
			f_nl_last <= 16'd0;
		else begin
			if (start_d2[5]) f_nl_last[13:0]  <= calc_nl_last[13:0];
			if (start_d2[4]) f_nl_last[15:14] <= calc_nl_last[15:14];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			f_nl_m2 <= 16'd0;
		else begin
			if (start_d1[14]) f_nl_m2[13:0]  <= calc_nl_m2[13:0];
			if (start_d1[15]) f_nl_m2[15:14] <= calc_nl_m2[15:14];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			f_h_last <= 16'd0;
		else begin
			if (start_d2[2]) f_h_last[9:0]   <= calc_h_last[9:0];
			if (start_d2[3]) f_h_last[15:10] <= calc_h_last[15:10];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			f_h_m2 <= 16'd0;
		else begin
			if (start_d1[15]) f_h_m2[12:0]  <= calc_h_m2[12:0];
			if (start_d1[13]) f_h_m2[13]    <= calc_h_m2[13];
			if (start_d2[4])  f_h_m2[15:14] <= calc_h_m2[15:14];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			epoch <= 7'd0;
			tag_q <= 7'd0;
			f_fmt <= 2'd0;
			rq_active <= 1'b0;
			req_valid <= 1'b0;
			epoch_b <= 7'd0;
			req_valid_ctl <= 1'b0; req_valid_tag <= 1'b0;
			req_valid_l0 <= 1'b0; req_valid_l1 <= 1'b0; req_valid_l2 <= 1'b0;
			req_valid_l3 <= 1'b0;
			inflight <= {(LFIFO_LOG2 + 1){1'b0}};
			f_16 <= 1'b0;
			f_16_lo0 <= 1'b0;
			f_16_lo1 <= 1'b0;
			f_16_hi0 <= 1'b0;
			f_16_hi1 <= 1'b0;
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

			if (start_d1[1]) begin
				f_16 <= fmt_is16_c;
				f_fmt <= format;
			end else if (!enable || clear) begin
				f_fmt <= format;
			end
			if (start_d2[3]) begin
				f_16_lo0 <= fmt_is16_c;
				f_16_lo1 <= fmt_is16_c;
				f_16_hi0 <= fmt_is16_c;
				f_16_hi1 <= fmt_is16_c;
			end
		end
	end


	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			req_line_lo <= 14'd0;
		else begin
			if (issue_step_rql)  req_line_lo[6:0]  <= rq_cur_lo[6:0];
			if (issue_step_rql2) req_line_lo[13:7] <= rq_cur_lo[13:7];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			req_line_hi <= {(AW-14){1'b0}};
		else if (issue_step_rqh)
			req_line_hi <= rq_cur_hi;
	end

	wire [63:0] fb_base_ext = {fb_base_hi, fb_base};
	wire [63:0] fb_stride_ext = {32'd0, fb_stride};

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rq_cur_lo <= 14'd0;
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
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rq_cur_hi <= {(AW-14){1'b0}};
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
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rq_row_line_lo <= 16'd0;
		else begin
			if (start_d1[4]) rq_row_line_lo[6:0] <= fb_base[LINE_SHIFT +: 7];
			else if (issue_step_rowl && k_is_nl_b1) rq_row_line_lo[6:0] <= rq_next_row_lo_r[6:0];
			if (start_d1[10]) rq_row_line_lo[13:7] <= fb_base[LINE_SHIFT + 7 +: 7];
			else if (issue_step_rowl2 && k_is_nl_c0) rq_row_line_lo[13:7] <= rq_next_row_lo_r[13:7];
			if (start_d1[5]) rq_row_line_lo[15:14] <= fb_base[LINE_SHIFT + 14 +: 2];
			else if (issue_step_rowh && k_is_nl_c0) rq_row_line_lo[15:14] <= rq_next_row_lo_r[15:14];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rq_row_line_hi <= {(AW-16){1'b0}};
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
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			f_stride_lo <= 14'd0;
		else if (start_d1[0])
			f_stride_lo <= fb_stride[LINE_SHIFT +: 14];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			f_stride_hi <= {(AW-14){1'b0}};
		else begin
			if (start_d1[1]) f_stride_hi[15:14]    <= fb_stride_ext[LINE_SHIFT + 14 +: 2];
			if (start_d2[7]) f_stride_hi[AW-1:16]  <= fb_stride_ext[LINE_SHIFT + 16 +: AW - 16];
		end
	end

	localparam NUM_L_SLICES = LW / 16;
	localparam NUM_L_GROUPS = 4;
	localparam SLICES_PER_GROUP = NUM_L_SLICES / NUM_L_GROUPS;

	/* Sliced line FIFO (Rule 2 fanout isolation for 512-bit width) */
	wire l_valid;
	wire [LW-1:0] l_data;
	wire l_in_ready = 1'b1;	/* always 1 when a response comes: the requests wait for room */
	wire keep_in = rsp_read && rsp_tag[6:0] == epoch && !abort_rsp_in;
	wire keep_in_ksrc = rsp_read && rsp_tag[6:0] == epoch_b && !abort_rsp_in;
	(* keep = "true", equivalent_register_removal = "no" *) reg rsp_keep_ctl;
	localparam NUM_K_GRPS = NUM_L_SLICES * 4;
	wire [NUM_K_GRPS-1:0] rsp_keep_grp;
	wire [NUM_L_SLICES-1:0] rsp_err_grp = {NUM_L_SLICES{1'b0}};
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] keep_in_k;
	(* keep = "true", equivalent_register_removal = "no" *) reg keep_in_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg rsp_keep_lwp, rsp_keep_err, rsp_keep_err0, rsp_keep_err1;
	reg rsp_err_ctl;
	reg [LW-1:0] rsp_rdata_q;
	reg rsp_err_d2;
	reg [LW-1:0] rsp_rdata_q2;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rsp_keep_ctl <= 1'b0;
			rsp_err_ctl  <= 1'b0;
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
	end
	genvar gk;
	generate
		for (gk = 0; gk < 8; gk = gk + 1) begin : g_rkgrp
			localparam integer K_LO = gk * (NUM_K_GRPS / 8);
			(* keep = "true", equivalent_register_removal = "no" *) reg [(NUM_K_GRPS / 8)-1:0] rsp_keep_grp_b;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					rsp_keep_grp_b <= {(NUM_K_GRPS / 8){1'b0}};
				else
					rsp_keep_grp_b <= {(NUM_K_GRPS / 8){keep_in_k[gk]}};
			end
			assign rsp_keep_grp[K_LO +: (NUM_K_GRPS / 8)] = rsp_keep_grp_b;
		end
	endgenerate
	always @(posedge clk) begin
		rsp_rdata_q <= rsp_rdata;
		rsp_rdata_q2 <= rsp_rdata_q;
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
	(* keep = "true" *) reg [LFIFO_LOG2:0] l_wp_a;
	wire [LFIFO_LOG2:0] l_wp_next, l_rp_p1_next;
	wire [1:0] l_fifo_co_unused;
	am_add #(.W(LFIFO_LOG2 + 1)) a_lwp (.a(l_wp_a),  .b({(LFIFO_LOG2 + 1){1'b0}}), .ci(1'b1), .s(l_wp_next),    .co(l_fifo_co_unused[0]));
	am_add #(.W(LFIFO_LOG2 + 1)) a_lrp (.a(l_rp_p1), .b({(LFIFO_LOG2 + 1){1'b0}}), .ci(1'b1), .s(l_rp_p1_next), .co(l_fifo_co_unused[1]));

	reg l_valid_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] l_valid_v;
	wire l_will_empty = (l_rp_p1 == l_wp);
	assign l_valid = l_valid_r;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			l_wp <= {(LFIFO_LOG2 + 1){1'b0}};
		end else if (abort_d1_l1) begin
			l_wp <= {(LFIFO_LOG2 + 1){1'b0}};
		end else begin
			if (rsp_keep_lwp)
				l_wp <= l_wp_next;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			l_wp_a <= {(LFIFO_LOG2 + 1){1'b0}};
		else if (abort_d1_l2)
			l_wp_a <= {(LFIFO_LOG2 + 1){1'b0}};
		else if (rsp_keep_lwp)
			l_wp_a <= l_wp_next;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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

	wire [4:0] l_pop_v;
	wire [21:0] push_v;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] rsp_keep_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [LFIFO_LOG2-1:0] s_wp_err, s_rp_err;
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


	localparam integer SLICES_PER_BANK = (NUM_L_SLICES * 4) / 8;
	genvar ibnk, islc;
	generate
	for (ibnk = 0; ibnk < 8; ibnk = ibnk + 1) begin : g_l_bank
		(* keep = "true", equivalent_register_removal = "no" *) reg [LFIFO_LOG2-1:0] s_wp_b;
		(* keep = "true", equivalent_register_removal = "no" *) reg [LFIFO_LOG2-1:0] s_rp_b;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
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

	wire [LFIFO_LOG2:0] lcount = {(LFIFO_LOG2 + 1){1'b0}};

	/* The unpacker. */
	reg up_active;
	reg [15:0] up_row, up_x;
	(* max_fanout = 16 *) reg [2:0] up_idx_lo, up_idx_hi;
	wire [5:0] up_idx = {up_idx_hi, up_idx_lo};
	/* FIXED_VGA: 32 bpp only, so the RGB565 paths are constant and trimmed. */
	wire f_16_u = (FIXED_VGA != 0) ? 1'b0 : f_16;
	wire f_16_lo0_u = (FIXED_VGA != 0) ? 1'b0 : f_16_lo0;
	wire f_16_lo1_u = (FIXED_VGA != 0) ? 1'b0 : f_16_lo1;
	wire f_16_hi0_u = (FIXED_VGA != 0) ? 1'b0 : f_16_hi0;
	wire f_16_hi1_u = (FIXED_VGA != 0) ? 1'b0 : f_16_hi1;
	wire [5:0] ppl = f_16_u ? PPL16 : PPL32;
	wire push = px_valid && px_ready;
	wire [15:0] calc_w_last, calc_w_m2;
	reg [15:0] f_w_last, f_w_m2;
	wire [5:0] ppl_last = f_16_u ? PPL16_LAST : PPL32_LAST;
	wire [5:0] ppl_m2   = f_16_u ? PPL16_M2   : PPL32_M2;
	wire [7:0] up_co_unused;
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

	reg row_end_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] row_end_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] row_end_idx;
	(* keep = "true", equivalent_register_removal = "no" *) reg [0:0] ppl_match_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] ppl_match_idx;
	wire [3:0] eq_w_m2 = {
		(up_x[15:12] == f_w_m2[15:12]),
		(up_x[11:8]  == f_w_m2[11:8]),
		(up_x[7:4]   == f_w_m2[7:4]),
		(up_x[3:0]   == f_w_m2[3:0])
	};
	wire next_is_row_end = &eq_w_m2;
	wire zero_w_last = ~(|f_w_last);
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			row_end_r <= 1'b0;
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
	end
	wire row_end = row_end_r;
	wire [15:0] diff_h_last = up_row ^ f_h_last;
	wire row_h_end = ~(|diff_h_last);
	reg ppl_match_r;
	wire ppl_match = ppl_match_r;

	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] up_idx_m_lo, up_idx_m_hi;
	wire [5:0] up_idx_m = {up_idx_m_hi, up_idx_m_lo};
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


	/* Pipelined pixel accumulator (Rule 1 & Rule 4) */
	reg [15:0] sum_px_lo, sum_px_hi;
	wire [31:0] sum_px = {sum_px_hi, sum_px_lo};
	(* keep = "true" *) reg sum_push, sum_push_lo, sum_push_hi;
	(* keep = "true" *) reg sum_push_m0, sum_push_m1, sum_push_m2, push_w_m0, push_w_m1, push_w_m2;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			sum_px_lo  <= 16'd0;
			sum_px_hi <= 16'd0;
		end else begin
			sum_px_lo  <= px_data[15:0];
			sum_px_hi <= px_data[31:16];
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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

	/* Halves written by their own always blocks. */
	(* max_fanout = 16 *) reg [15:0] sum_acc_lo, sum_acc_hi, words_acc_lo, words_acc_hi;
	wire [31:0] sum_acc = {sum_acc_hi, sum_acc_lo};
	wire [31:0] words_acc = {words_acc_hi, words_acc_lo};
	reg sum_c16_q, words_c16_q;
	(* keep = "true", equivalent_register_removal = "no" *) reg sum_c16_sc0, sum_c16_sc1;
	(* keep = "true", equivalent_register_removal = "no" *) reg words_c16_hi, words_c16_sc0, words_c16_sc1;

	wire [31:0] sum_next, words_inc;
	wire [15:0] scan_sum_hi_p1, scan_words_hi_p1;
	wire sum_c16_w, words_c16_w;
	wire [15:0] up_row_inc, up_x_inc;
	wire [5:0] up_idx_inc;
	wire [4:0] acc_co_unused;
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

	wire [3:0] up_x_n0, up_x_n1, up_x_n2, up_x_n3;
	wire [3:0] ux_co_un;
	am_add #(.W(16)) a_urow (.a(up_row),     .b(16'd0), .ci(1'b1), .s(up_row_inc),  .co(acc_co_unused[0]));
	am_add #(.W(4))  a_ux_n0 (.a(up_x[3:0]),   .b(4'd0), .ci(1'b1), .s(up_x_n0), .co(ux_co_un[0]));
	am_add #(.W(4))  a_ux_n1 (.a(up_x[7:4]),   .b(4'd0), .ci(1'b1), .s(up_x_n1), .co(ux_co_un[1]));
	am_add #(.W(4))  a_ux_n2 (.a(up_x[11:8]),  .b(4'd0), .ci(1'b1), .s(up_x_n2), .co(ux_co_un[2]));
	am_add #(.W(4))  a_ux_n3 (.a(up_x[15:12]), .b(4'd0), .ci(1'b1), .s(up_x_n3), .co(ux_co_un[3]));
	wire ux_c4  = &up_x[3:0];
	wire ux_c8  = ux_c4 && (&up_x[7:4]);
	wire ux_c12 = ux_c8 && (&up_x[11:8]);
	assign up_x_inc = {ux_c12 ? up_x_n3 : up_x[15:12], ux_c8 ? up_x_n2 : up_x[11:8], ux_c4 ? up_x_n1 : up_x[7:4], up_x_n0};
	assign acc_co_unused[1] = ux_co_un[0] ^ ux_co_un[1];
	assign acc_co_unused[3] = ux_co_un[2] ^ ux_co_un[3];
	am_add #(.W(6))  a_uidx (.a(up_idx),     .b(6'd0),  .ci(1'b1), .s(up_idx_inc),  .co(acc_co_unused[2]));
	wire [5:0] up_idx_inc_b;
	wire uidxb_co_un;
	am_add #(.W(6))  a_uidx_b (.a(up_idx_m), .b(6'd0),  .ci(1'b1), .s(up_idx_inc_b), .co(uidxb_co_un));
	assign acc_co_unused[4] = sum_c24_0 ^ sum_c24_1 ^ (&sum_p1_co_un) ^ (&words_co_unused) ^ uidxb_co_un;
	wire unused_dma_sum_top = 1'b0;

	assign done = !rq_active_done && !start_d1[12] && !up_active && !sum_push && !o_valid_q[0];

	wire unused_pwb = &{1'b0, push};

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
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

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			f_w_last <= 16'd0;
		else begin
			if (start_d2[0]) f_w_last[13:0]  <= calc_w_last[13:0];
			if (start_d2[1]) f_w_last[15:14] <= calc_w_last[15:14];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			f_w_m2 <= 16'd0;
		else begin
			if (start_d2[1]) f_w_m2[11:0]  <= calc_w_m2[11:0];
			if (start_d2[2]) f_w_m2[15:12] <= calc_w_m2[15:12];
		end
	end

	/* Halves written by their own always blocks. */
	reg [15:0] scan_sum_lo, scan_sum_hi, scan_words_lo, scan_words_hi;
	assign scan_sum = {scan_sum_hi, scan_sum_lo};
	assign scan_words = {scan_words_hi, scan_words_lo};

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			scan_sum_lo <= 16'd0;
		else begin
			if (abort_d1_acc[6]) scan_sum_lo[10:0]  <= sum_acc[10:0];
			if (abort_d1_acc[7]) scan_sum_lo[15:11] <= sum_acc[15:11];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			scan_sum_hi <= 16'd0;
		else begin
			if (abort_d1_acc[7]) scan_sum_hi[7:0] <= sum_c16_sc0 ? scan_sum_hi_p1[7:0]  : sum_acc[23:16];
			if (abort_d1_acc[8]) scan_sum_hi[15:8] <= sum_c16_sc1 ? scan_sum_hi_p1[15:8] : sum_acc[31:24];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			scan_words_lo <= 16'd0;
		else begin
			if (abort_d1_acc[9])  scan_words_lo[10:0]  <= words_acc[10:0];
			if (abort_d1_acc[10]) scan_words_lo[15:11] <= words_acc[15:11];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			scan_words_hi <= 16'd0;
		else begin
			if (abort_d1_acc[10]) scan_words_hi[7:0] <= words_c16_sc0 ? scan_words_hi_p1[7:0]  : words_acc[23:16];
			if (abort_d1_acc[11]) scan_words_hi[15:8] <= words_c16_sc1 ? scan_words_hi_p1[15:8] : words_acc[31:24];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			sum_acc_lo <= 16'd0;
			sum_c16_q     <= 1'b0;
			sum_c16_sc0 <= 1'b0;
			sum_c16_sc1 <= 1'b0;
		end else begin
			if (abort_d1_acc[0])      sum_acc_lo[11:0]  <= 12'd0;
			else if (sum_push_m0 && !abort_v[3]) sum_acc_lo[11:0]  <= sum_next[11:0];
			if (abort_d1_acc[1]) begin
				sum_acc_lo[15:12] <= 4'd0;
				sum_c16_q      <= 1'b0;
				sum_c16_sc0    <= 1'b0;
				sum_c16_sc1    <= 1'b0;
			end else if (sum_push_m1 && !abort_v[4]) begin
				sum_acc_lo[15:12] <= sum_next[15:12];
				sum_c16_q      <= sum_c16_w;
				sum_c16_sc0    <= sum_c16_w;
				sum_c16_sc1    <= sum_c16_w;
			end
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			sum_acc_hi <= 16'd0;
		else begin
			if (abort_d1_acc[1])      sum_acc_hi[7:0] <= 8'd0;
			else if (sum_push_m1 && !abort_v[4]) sum_acc_hi[7:0] <= sum_next[23:16];
			if (abort_d1_acc[2])      sum_acc_hi[15:8] <= 8'd0;
			else if (sum_push_m2 && !abort_v[5]) sum_acc_hi[15:8] <= sum_next[31:24];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			words_acc_lo <= 16'd0;
			words_c16_q     <= 1'b0;
			words_c16_hi  <= 1'b0;
			words_c16_sc0 <= 1'b0;
			words_c16_sc1 <= 1'b0;
		end else begin
			if (abort_d1_acc[3])      words_acc_lo[3:0]  <= 4'd0;
			else if (push_w_m0 && !abort_v[5]) words_acc_lo[3:0]  <= words_inc[3:0];
			if (abort_d1_acc[4]) begin
				words_acc_lo[14:4] <= 11'd0;
				words_c16_q     <= 1'b0;
				words_c16_hi    <= 1'b0;
				words_c16_sc0   <= 1'b0;
				words_c16_sc1   <= 1'b0;
			end else if (push_w_m1 && !abort_v[6]) begin
				words_acc_lo[14:4] <= words_inc[14:4];
				words_c16_q     <= words_c16_w;
				words_c16_hi    <= words_c16_w;
				words_c16_sc0   <= words_c16_w;
				words_c16_sc1   <= words_c16_w;
			end
			if (abort_d1_acc[5])      words_acc_lo[15] <= 1'b0;
			else if (push_w_m2 && !abort_v[7]) words_acc_lo[15] <= words_inc[15];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			words_acc_hi <= 16'd0;
		else begin
			if (abort_d1_acc[5])      words_acc_hi[11:0] <= 12'd0;
			else if (push_w_m2 && !abort_v[7]) words_acc_hi[11:0] <= words_inc[27:16];
			if (abort_d1_acc[3])      words_acc_hi[15:12] <= 4'd0;
			else if (push_w_m0 && !abort_v[2]) words_acc_hi[15:12] <= words_inc[31:28];
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			up_x <= 16'd0;
		else begin
			if (abort_d2_up[0])    up_x[11:0]  <= 12'd0;
			else if (push_v[2])    up_x[11:0]  <= row_end_b[2] ? 12'd0 : up_x_inc[11:0];
			if (abort_d2_up[3])    up_x[15:12] <= 4'd0;
			else if (push_v[5])    up_x[15:12] <= row_end_b[4] ? 4'd0 : up_x_inc[15:12];
		end
	end

	integer ip;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			up_idx_lo   <= 3'd0;
			up_idx_m_lo <= 3'd0;
			ppl_match_r   <= 1'b0;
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
				up_idx_lo     <= 3'd0;
				up_idx_m_lo   <= 3'd0;
				up_idx_p1_lo[7] <= 2'd0;
			end else if (push_v[4]) begin
				up_idx_lo     <= (row_end_idx[0] || ppl_match_idx[0]) ? 3'd0 : up_idx_inc[2:0];
				up_idx_m_lo   <= (row_end_idx[0] || ppl_match_idx[0]) ? 3'd0 : up_idx_inc[2:0];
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
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			up_idx_hi   <= 3'd0;
			up_idx_m_hi <= 3'd0;
		end else begin
			if (abort_d2_up[2]) begin
				up_idx_hi   <= 3'd0;
				up_idx_m_hi <= 3'd0;
			end else if (push_v[4]) begin
				up_idx_hi   <= (row_end_idx[0] || ppl_match_idx[0]) ? 3'd0 : up_idx_inc[5:3];
				up_idx_m_hi <= (row_end_idx[0] || ppl_match_idx[0]) ? 3'd0 : up_idx_inc[5:3];
			end
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			up_row <= 16'd0;
		else begin
			if (abort_d2_up[1])                     up_row[14:0] <= 15'd0;
			else if (push_v[3] && row_end_b[3])     up_row[14:0] <= up_row_inc[14:0];
			if (abort_d2_up[3])                     up_row[15]   <= 1'b0;
			else if (push_v[5] && row_end_b[4])     up_row[15]   <= up_row_inc[15];
		end
	end

	wire unused_ok = &{1'b0, fb_base[LINE_SHIFT-1:0], fb_stride[LINE_SHIFT-1:0],
		rsp_tag[7], l_in_ready, up_idx[5:LINE_SHIFT-1], up_idx_m[5:LINE_SHIFT-1], row_co_unused_v, rq_co_unused,
		up_co_unused, acc_co_unused, u_co_unused, rsp_err_ctl, f_nl, f_w, f_h, ppl,
		rsp_err_grp, unused_clr_rq, unused_pwb, ofifo_co_un,
		rq_active_iss, abort_ctl, k_is_nl, keep, ppl_match, sum_push_lo, sum_push_hi,
		unused_dma_sum_top, l_fifo_co_unused, nrow_c16_q,
		nrow_rdy_nr, nrow_rdy_nr2, nrow_rdy_nhi};
endmodule

`default_nettype wire
