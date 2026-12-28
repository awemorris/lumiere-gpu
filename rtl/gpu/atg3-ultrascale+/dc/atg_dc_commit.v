/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_dc_commit: Double-buffered display plane registers (pending and active)
 * with atomic VSYNC switch and flip-record request handoff.
 *
 * Holds two independent channels: Primary (+ optional video underlay lane
 * when DC_LANES != 0) and Cursor.  Software writes pending registers on the
 * 7-bit register bus (1 word per cycle) and triggers a commit register last.
 * Only a committed set switches to active on VSYNC (all registers in one
 * cycle), or immediately on IMMEDIATE / ENABLE == 0.  While a channel is busy
 * (waiting for VSYNC or waiting for its flip record acknowledgement), writes
 * to that channel have no effect and set sticky BAD_WRITE.
 *
 * On take or cancel, the module pulses taken / taken_cancel and samples
 * timestamp and frame_count in the taken cycle for the flip-record request,
 * holding the request until rec_ack completes it once.  Board reset (rst_n)
 * clears state; CTRL.RESET (core_rst_n) preserves all display state and
 * pending/record requests while masking CP-side writes and acks.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_dc_commit #(
	parameter DC_LANES = 1	/* 1: include underlay lane registers; 0: primary + cursor only */
) (
	input  wire        clk,
	input  wire        rst_n,		/* board reset (active-low) */
	input  wire        core_rst_n,		/* CTRL.RESET (active-low): preserves state, masks CP write/ack */

	/* Register interface (7-bit index, 0x40..0x7F range) */
	input  wire        w_en,
	input  wire [6:0]  w_idx,
	input  wire [31:0] w_data,
	input  wire        r_en,
	input  wire [6:0]  r_idx,
	output wire [31:0] r_data,

	/* Display timing and control inputs */
	input  wire        vsync,
	input  wire        enable,
	input  wire        mode_set,
	input  wire        disp_reset,
	input  wire [63:0] timestamp,
	input  wire [31:0] frame_count,

	/* Status and event outputs */
	output wire [1:0]  busy,		/* [0] primary+lane, [1] cursor */
	output wire [1:0]  pending,		/* [0] primary+lane vsync wait, [1] cursor vsync wait */
	output wire [1:0]  taken,		/* [0] primary+lane taken pulse, [1] cursor taken pulse */
	output wire [1:0]  taken_cancel,	/* [0] primary+lane cancel flag, [1] cursor cancel flag */
	output wire        bad_write,		/* sticky BAD_WRITE (W1C via REG_STATUS[6]) */

	/* Active primary plane (Plane 0) */
	output wire        active_has_image,
	output wire [63:0] active_pri_base,
	output wire [31:0] active_pri_stride,
	output wire [7:0]  active_pri_fmt,
	output wire [1:0]  active_pri_dcfmt,
	output wire        active_pri_alpha,

	/* Active video underlay lane (all 0 when DC_LANES == 0) */
	output wire        active_lane_en,
	output wire        active_lane_over_pri,
	output wire [63:0] active_lane_y_base,
	output wire [63:0] active_lane_c_base,
	output wire [31:0] active_lane_y_stride,
	output wire [31:0] active_lane_c_stride,
	output wire [11:0] active_lane_x0,
	output wire [11:0] active_lane_y0,
	output wire [11:0] active_lane_x1,
	output wire [11:0] active_lane_y1,
	output wire        active_lane_src_x_odd,
	output wire        active_lane_src_y_odd,
	output wire        active_lane_right_edge,
	output wire [1:0]  active_lane_matrix,
	output wire        active_lane_full_range,

	/* Active cursor plane (Plane 1) */
	output wire        active_has_cursor_image,
	output wire [63:0] active_cur_base,
	output wire [7:0]  active_cur_fmt,
	output wire [15:0] active_cur_pos_x,
	output wire [15:0] active_cur_pos_y,
	output wire        active_cur_show,
	output wire        active_cur_buf,
	output wire        active_cur_swap,

	/* Primary flip-record request interface */
	output wire        pri_rec_valid,
	input  wire        pri_rec_ack,
	output wire [30:0] pri_rec_cookie,
	output wire        pri_rec_cancel,
	output wire [63:0] pri_rec_pa,
	output wire        pri_rec_en,
	output wire        pri_rec_irq,
	output wire [63:0] pri_rec_ts,
	output wire [31:0] pri_rec_fc,

	/* Cursor flip-record request interface */
	output wire        cur_rec_valid,
	input  wire        cur_rec_ack,
	output wire [30:0] cur_rec_cookie,
	output wire        cur_rec_cancel,
	output wire [63:0] cur_rec_pa,
	output wire        cur_rec_en,
	output wire        cur_rec_irq,
	output wire [63:0] cur_rec_ts,
	output wire [31:0] cur_rec_fc
);
	/* Register index map (single authoritative definition). */
	localparam [6:0] REG_STATUS          = 7'h40;
	localparam [6:0] REG_LAST_COOKIE_PRI = 7'h41;
	localparam [6:0] REG_LAST_COOKIE_CUR = 7'h42;

	localparam [6:0] REG_PRI_BASE_LO     = 7'h48;
	localparam [6:0] REG_PRI_BASE_HI     = 7'h49;
	localparam [6:0] REG_PRI_STRIDE      = 7'h4A;
	localparam [6:0] REG_PRI_FMT         = 7'h4B;
	localparam [6:0] REG_PRI_COOKIE      = 7'h4C;
	localparam [6:0] REG_PRI_REC_PA_LO   = 7'h4D;
	localparam [6:0] REG_PRI_REC_PA_HI   = 7'h4E;
	localparam [6:0] REG_PRI_COMMIT      = 7'h4F;

	localparam [6:0] REG_CUR_BASE_LO     = 7'h50;
	localparam [6:0] REG_CUR_BASE_HI     = 7'h51;
	localparam [6:0] REG_CUR_FMT         = 7'h52;
	localparam [6:0] REG_CUR_POS         = 7'h54;
	localparam [6:0] REG_CUR_CTRL        = 7'h55;
	localparam [6:0] REG_CUR_COOKIE      = 7'h56;
	localparam [6:0] REG_CUR_REC_PA_LO   = 7'h57;
	localparam [6:0] REG_CUR_REC_PA_HI   = 7'h58;
	localparam [6:0] REG_CUR_COMMIT      = 7'h59;

	localparam [6:0] REG_LANE_Y_BASE_LO  = 7'h60;
	localparam [6:0] REG_LANE_Y_BASE_HI  = 7'h61;
	localparam [6:0] REG_LANE_C_BASE_LO  = 7'h62;
	localparam [6:0] REG_LANE_C_BASE_HI  = 7'h63;
	localparam [6:0] REG_LANE_Y_STRIDE   = 7'h64;
	localparam [6:0] REG_LANE_C_STRIDE   = 7'h65;
	localparam [6:0] REG_LANE_RECT_TL    = 7'h66;
	localparam [6:0] REG_LANE_RECT_BR    = 7'h67;
	localparam [6:0] REG_LANE_CFG        = 7'h68;

	/* Control state (board reset only; preserved across CTRL.RESET). */
	reg        r_enable_q;
	reg        r_bad_write;
	reg [1:0]  r_taken;
	reg [1:0]  r_taken_cancel;
	reg        r_cur_swap;
	reg [31:0] r_last_cookie_pri;
	reg [31:0] r_last_cookie_cur;

	reg        r_pri_vsync_pend;
	reg        r_pri_rec_arm;
	reg        r_pri_rec_valid;
	reg        r_pri_pend_upd_pri;
	reg        r_pri_pend_rec_en;
	reg        r_pri_pend_rec_irq;
	reg        r_act_has_image;

	reg        r_cur_vsync_pend;
	reg        r_cur_rec_arm;
	reg        r_cur_rec_valid;
	reg        r_cur_pend_img;
	reg        r_cur_pend_pos;
	reg        r_cur_pend_rec_en;
	reg        r_cur_pend_rec_irq;
	reg        r_act_has_cur_image;
	reg        r_act_cur_show;
	reg        r_act_cur_buf;
	reg [15:0] r_act_cur_pos_x;
	reg [15:0] r_act_cur_pos_y;

	/* Pending and active data registers (no async reset). */
	reg [31:0] r_pend_pri_base_lo;
	reg [31:0] r_pend_pri_base_hi;
	reg [31:0] r_pend_pri_stride;
	reg [7:0]  r_pend_pri_fmt;
	reg [1:0]  r_pend_pri_dcfmt;
	reg [30:0] r_pend_pri_cookie;
	reg [31:0] r_pend_pri_rec_pa_lo;
	reg [31:0] r_pend_pri_rec_pa_hi;

	reg [31:0] r_act_pri_base_lo;
	reg [31:0] r_act_pri_base_hi;
	reg [31:0] r_act_pri_stride;
	reg [7:0]  r_act_pri_fmt;
	reg [1:0]  r_act_pri_dcfmt;

	reg [30:0] r_pri_rec_cookie;
	reg        r_pri_rec_cancel;
	reg [31:0] r_pri_rec_pa_lo;
	reg [31:0] r_pri_rec_pa_hi;
	reg        r_pri_rec_irq;
	reg [31:0] r_pri_rec_ts_lo;
	reg [31:0] r_pri_rec_ts_hi;
	reg [31:0] r_pri_rec_fc;

	reg [31:0] r_pend_cur_base_lo;
	reg [31:0] r_pend_cur_base_hi;
	reg [7:0]  r_pend_cur_fmt;
	reg [15:0] r_pend_cur_pos_x;
	reg [15:0] r_pend_cur_pos_y;
	reg        r_pend_cur_show;
	reg [30:0] r_pend_cur_cookie;
	reg [31:0] r_pend_cur_rec_pa_lo;
	reg [31:0] r_pend_cur_rec_pa_hi;

	reg [31:0] r_act_cur_base_lo;
	reg [31:0] r_act_cur_base_hi;
	reg [7:0]  r_act_cur_fmt;

	reg [30:0] r_cur_rec_cookie;
	reg        r_cur_rec_cancel;
	reg [31:0] r_cur_rec_pa_lo;
	reg [31:0] r_cur_rec_pa_hi;
	reg        r_cur_rec_irq;
	reg [31:0] r_cur_rec_ts_lo;
	reg [31:0] r_cur_rec_ts_hi;
	reg [31:0] r_cur_rec_fc;

	/* Mask CP-side writes and acks during CTRL.RESET and board reset. */
	wire w_en_eff        = w_en && core_rst_n && rst_n;
	wire pri_rec_ack_eff = pri_rec_ack && core_rst_n;
	wire cur_rec_ack_eff = cur_rec_ack && core_rst_n;
	wire en_fall         = r_enable_q && !enable;

	wire pri_rec_pend_w  = r_pri_rec_arm || r_pri_rec_valid;
	wire cur_rec_pend_w  = r_cur_rec_arm || r_cur_rec_valid;
	wire pri_busy_w      = r_pri_vsync_pend || pri_rec_pend_w;
	wire cur_busy_w      = r_cur_vsync_pend || cur_rec_pend_w;

	/* Write address decode. */
	wire w_hit_status      = (w_idx == REG_STATUS);
	wire w_hit_pri_base_lo = (w_idx == REG_PRI_BASE_LO);
	wire w_hit_pri_base_hi = (w_idx == REG_PRI_BASE_HI);
	wire w_hit_pri_stride  = (w_idx == REG_PRI_STRIDE);
	wire w_hit_pri_fmt     = (w_idx == REG_PRI_FMT);
	wire w_hit_pri_cookie  = (w_idx == REG_PRI_COOKIE);
	wire w_hit_pri_rec_lo  = (w_idx == REG_PRI_REC_PA_LO);
	wire w_hit_pri_rec_hi  = (w_idx == REG_PRI_REC_PA_HI);
	wire w_hit_pri_commit  = (w_idx == REG_PRI_COMMIT);
	wire w_is_pri_reg = w_hit_pri_base_lo || w_hit_pri_base_hi ||
		w_hit_pri_stride || w_hit_pri_fmt || w_hit_pri_cookie ||
		w_hit_pri_rec_lo || w_hit_pri_rec_hi || w_hit_pri_commit;

	wire w_hit_cur_base_lo = (w_idx == REG_CUR_BASE_LO);
	wire w_hit_cur_base_hi = (w_idx == REG_CUR_BASE_HI);
	wire w_hit_cur_fmt     = (w_idx == REG_CUR_FMT);
	wire w_hit_cur_pos     = (w_idx == REG_CUR_POS);
	wire w_hit_cur_ctrl    = (w_idx == REG_CUR_CTRL);
	wire w_hit_cur_cookie  = (w_idx == REG_CUR_COOKIE);
	wire w_hit_cur_rec_lo  = (w_idx == REG_CUR_REC_PA_LO);
	wire w_hit_cur_rec_hi  = (w_idx == REG_CUR_REC_PA_HI);
	wire w_hit_cur_commit  = (w_idx == REG_CUR_COMMIT);
	wire w_is_cur_reg = w_hit_cur_base_lo || w_hit_cur_base_hi ||
		w_hit_cur_fmt || w_hit_cur_pos || w_hit_cur_ctrl ||
		w_hit_cur_cookie || w_hit_cur_rec_lo || w_hit_cur_rec_hi ||
		w_hit_cur_commit;

	wire w_is_lane_reg;

	/* Primary commit decode. */
	wire w_pri_commit_hit = w_en_eff && w_hit_pri_commit;
	wire w_pri_upd_pri    = w_data[0];
	wire w_pri_upd_lane   = w_data[1];
	wire w_pri_lane_en    = w_data[2];
	wire w_pri_rec_en     = w_data[3];
	wire w_pri_imm        = w_data[4];
	wire w_pri_rec_irq    = w_data[5];
	wire w_pri_lane_over  = w_data[6];
	wire w_pri_cancel     = w_data[7];

	wire w_pri_commit_bad =
		(w_pri_rec_irq && !w_pri_rec_en) ||
		(!w_pri_cancel && !w_pri_upd_pri && !w_pri_upd_lane) ||
		(!w_pri_cancel && w_pri_upd_lane && (DC_LANES == 0)) ||
		(!w_pri_cancel && w_pri_upd_lane && w_pri_imm);

	wire w_pri_commit_ok   = w_pri_commit_hit && !pri_busy_w && !disp_reset && !w_pri_commit_bad;
	wire pri_auto_cancel   = (DC_LANES != 0) && !w_pri_cancel && !w_pri_upd_pri &&
		w_pri_upd_lane && w_pri_lane_en && !r_act_has_image;
	wire pri_commit_cancel = w_pri_commit_ok && (w_pri_cancel || pri_auto_cancel);
	wire pri_imm_take      = w_pri_commit_ok && !w_pri_cancel && !pri_auto_cancel &&
		(!enable || w_pri_imm);
	wire pri_queue_vsync   = w_pri_commit_ok && !w_pri_cancel && !pri_auto_cancel &&
		enable && !w_pri_imm;

	wire pri_pend_cancel   = r_pri_vsync_pend && (disp_reset || en_fall);
	wire pri_vsync_take    = r_pri_vsync_pend && !disp_reset && !en_fall && enable && vsync;

	/* Cursor commit decode. */
	wire w_cur_commit_hit = w_en_eff && w_hit_cur_commit;
	wire w_cur_upd_img    = w_data[0];
	wire w_cur_upd_pos    = w_data[1];
	wire w_cur_rec_en     = w_data[3];
	wire w_cur_imm        = w_data[4];
	wire w_cur_rec_irq    = w_data[5];
	wire w_cur_cancel     = w_data[7];

	wire w_cur_commit_bad =
		(w_cur_rec_irq && !w_cur_rec_en) ||
		(!w_cur_cancel && !w_cur_upd_img && !w_cur_upd_pos) ||
		(!w_cur_cancel && !w_cur_upd_img && (w_cur_rec_en || w_cur_rec_irq));

	wire w_cur_commit_ok   = w_cur_commit_hit && !cur_busy_w && !disp_reset && !w_cur_commit_bad;
	wire cur_commit_cancel = w_cur_commit_ok && w_cur_cancel;
	wire cur_imm_take      = w_cur_commit_ok && !w_cur_cancel && (!enable || w_cur_imm);
	wire cur_queue_vsync   = w_cur_commit_ok && !w_cur_cancel && enable && !w_cur_imm;

	wire cur_pend_cancel   = r_cur_vsync_pend && (disp_reset || (en_fall && r_cur_pend_img));
	wire cur_pend_pos_drop = r_cur_vsync_pend && !disp_reset && en_fall && !r_cur_pend_img;
	wire cur_vsync_take    = r_cur_vsync_pend && !disp_reset && !en_fall && enable && vsync;

	/* Active register load enables. */
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 32 *) wire pri_load_pri =
		(pri_vsync_take && r_pri_pend_upd_pri) || (pri_imm_take && w_pri_upd_pri);
	(* max_fanout = 32 *) wire cur_load_img =
		(cur_vsync_take && r_cur_pend_img) || (cur_imm_take && w_cur_upd_img);
	(* max_fanout = 32 *) wire cur_load_pos =
		(cur_vsync_take && r_cur_pend_pos) || (cur_imm_take && w_cur_upd_pos) ||
		cur_pend_pos_drop;
	(* max_fanout = 32 *) wire w_pri_wr = w_en_eff && !pri_busy_w && !disp_reset;
	(* max_fanout = 32 *) wire w_cur_wr = w_en_eff && !cur_busy_w && !disp_reset;
`else
	wire pri_load_pri =
		(pri_vsync_take && r_pri_pend_upd_pri) || (pri_imm_take && w_pri_upd_pri);
	wire cur_load_img =
		(cur_vsync_take && r_cur_pend_img) || (cur_imm_take && w_cur_upd_img);
	wire cur_load_pos =
		(cur_vsync_take && r_cur_pend_pos) || (cur_imm_take && w_cur_upd_pos) ||
		cur_pend_pos_drop;
	wire w_pri_wr = w_en_eff && !pri_busy_w && !disp_reset;
	wire w_cur_wr = w_en_eff && !cur_busy_w && !disp_reset;
`endif

	/* BAD_WRITE detection and W1C. */
	wire w_bad_pri = w_en_eff && (w_is_pri_reg || w_is_lane_reg) && (pri_busy_w || disp_reset);
	wire w_bad_cur = w_en_eff && w_is_cur_reg && (cur_busy_w || disp_reset);
	wire w_bad_cmd =
		(w_pri_commit_hit && !pri_busy_w && !disp_reset && w_pri_commit_bad) ||
		(w_cur_commit_hit && !cur_busy_w && !disp_reset && w_cur_commit_bad);
	wire bad_write_set = w_bad_pri || w_bad_cur || w_bad_cmd;
	wire bad_write_clr = w_en_eff && w_hit_status && w_data[6];

	/* Main control registers (board reset only). */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_enable_q          <= 1'b0;
			r_bad_write         <= 1'b0;
			r_taken             <= 2'b00;
			r_taken_cancel      <= 2'b00;
			r_cur_swap          <= 1'b0;
			r_last_cookie_pri   <= 32'd0;
			r_last_cookie_cur   <= 32'd0;
			r_pri_vsync_pend    <= 1'b0;
			r_pri_rec_arm       <= 1'b0;
			r_pri_rec_valid     <= 1'b0;
			r_pri_pend_upd_pri  <= 1'b0;
			r_pri_pend_rec_en   <= 1'b0;
			r_pri_pend_rec_irq  <= 1'b0;
			r_act_has_image     <= 1'b0;
			r_cur_vsync_pend    <= 1'b0;
			r_cur_rec_arm       <= 1'b0;
			r_cur_rec_valid     <= 1'b0;
			r_cur_pend_img      <= 1'b0;
			r_cur_pend_pos      <= 1'b0;
			r_cur_pend_rec_en   <= 1'b0;
			r_cur_pend_rec_irq  <= 1'b0;
			r_act_has_cur_image <= 1'b0;
			r_act_cur_show      <= 1'b0;
			r_act_cur_buf       <= 1'b0;
			r_act_cur_pos_x     <= 16'd0;
			r_act_cur_pos_y     <= 16'd0;
			r_pend_pri_cookie   <= 31'd0;
			r_pend_cur_cookie   <= 31'd0;
			r_pend_cur_pos_x    <= 16'd0;
			r_pend_cur_pos_y    <= 16'd0;
			r_pend_cur_show     <= 1'b0;
		end else begin
			r_enable_q     <= enable;
			r_taken        <= 2'b00;
			r_taken_cancel <= 2'b00;
			r_cur_swap     <= 1'b0;
			r_pri_rec_arm  <= 1'b0;
			r_cur_rec_arm  <= 1'b0;

			if (bad_write_set)
				r_bad_write <= 1'b1;
			else if (bad_write_clr)
				r_bad_write <= 1'b0;

			if (w_pri_wr && w_hit_pri_cookie)
				r_pend_pri_cookie <= w_data[30:0];
			if (w_cur_wr && w_hit_cur_cookie)
				r_pend_cur_cookie <= w_data[30:0];
			if (w_cur_wr && w_hit_cur_pos) begin
				r_pend_cur_pos_x <= w_data[15:0];
				r_pend_cur_pos_y <= w_data[31:16];
			end
			if (w_cur_wr && w_hit_cur_ctrl)
				r_pend_cur_show <= w_data[0];

			/* Primary channel state transitions. */
			if (pri_pend_cancel) begin
				r_pri_vsync_pend  <= 1'b0;
				r_taken[0]        <= 1'b1;
				r_taken_cancel[0] <= 1'b1;
				r_last_cookie_pri <= {1'b1, r_pend_pri_cookie};
				r_pri_rec_arm     <= r_pri_pend_rec_en;
			end else if (pri_vsync_take) begin
				r_pri_vsync_pend  <= 1'b0;
				r_taken[0]        <= 1'b1;
				r_taken_cancel[0] <= 1'b0;
				r_last_cookie_pri <= {1'b0, r_pend_pri_cookie};
				r_pri_rec_arm     <= r_pri_pend_rec_en;
			end else if (pri_commit_cancel) begin
				r_taken[0]         <= 1'b1;
				r_taken_cancel[0]  <= 1'b1;
				r_last_cookie_pri  <= {1'b1, r_pend_pri_cookie};
				r_pri_rec_arm      <= w_pri_rec_en;
				r_pri_pend_rec_irq <= w_pri_rec_irq;
			end else if (pri_imm_take) begin
				r_taken[0]         <= 1'b1;
				r_taken_cancel[0]  <= 1'b0;
				r_last_cookie_pri  <= {1'b0, r_pend_pri_cookie};
				r_pri_rec_arm      <= w_pri_rec_en;
				r_pri_pend_rec_irq <= w_pri_rec_irq;
			end else if (pri_queue_vsync) begin
				r_pri_vsync_pend   <= 1'b1;
				r_pri_pend_upd_pri <= w_pri_upd_pri;
				r_pri_pend_rec_en  <= w_pri_rec_en;
				r_pri_pend_rec_irq <= w_pri_rec_irq;
			end

			if (r_pri_rec_arm)
				r_pri_rec_valid <= 1'b1;
			else if (r_pri_rec_valid && pri_rec_ack_eff)
				r_pri_rec_valid <= 1'b0;

			if (disp_reset)
				r_act_has_image <= 1'b0;
			else if (pri_load_pri)
				r_act_has_image <= 1'b1;

			/* Cursor channel state transitions. */
			if (cur_pend_cancel) begin
				r_cur_vsync_pend <= 1'b0;
				if (r_cur_pend_img) begin
					r_taken[1]        <= 1'b1;
					r_taken_cancel[1] <= 1'b1;
					r_last_cookie_cur <= {1'b1, r_pend_cur_cookie};
					r_cur_rec_arm     <= r_cur_pend_rec_en;
				end
			end else if (cur_pend_pos_drop) begin
				r_cur_vsync_pend <= 1'b0;
			end else if (cur_vsync_take) begin
				r_cur_vsync_pend <= 1'b0;
				if (r_cur_pend_img) begin
					r_taken[1]        <= 1'b1;
					r_taken_cancel[1] <= 1'b0;
					r_last_cookie_cur <= {1'b0, r_pend_cur_cookie};
					r_cur_rec_arm     <= r_cur_pend_rec_en;
				end
			end else if (cur_commit_cancel) begin
				r_taken[1]         <= 1'b1;
				r_taken_cancel[1]  <= 1'b1;
				r_last_cookie_cur  <= {1'b1, r_pend_cur_cookie};
				r_cur_rec_arm      <= w_cur_rec_en;
				r_cur_pend_rec_irq <= w_cur_rec_irq;
			end else if (cur_imm_take) begin
				if (w_cur_upd_img) begin
					r_taken[1]         <= 1'b1;
					r_taken_cancel[1]  <= 1'b0;
					r_last_cookie_cur  <= {1'b0, r_pend_cur_cookie};
					r_cur_rec_arm      <= w_cur_rec_en;
					r_cur_pend_rec_irq <= w_cur_rec_irq;
				end
			end else if (cur_queue_vsync) begin
				r_cur_vsync_pend   <= 1'b1;
				r_cur_pend_img     <= w_cur_upd_img;
				r_cur_pend_pos     <= w_cur_upd_pos;
				r_cur_pend_rec_en  <= w_cur_rec_en;
				r_cur_pend_rec_irq <= w_cur_rec_irq;
			end

			if (r_cur_rec_arm)
				r_cur_rec_valid <= 1'b1;
			else if (r_cur_rec_valid && cur_rec_ack_eff)
				r_cur_rec_valid <= 1'b0;

			if (disp_reset) begin
				r_act_has_cur_image <= 1'b0;
				r_act_cur_show      <= 1'b0;
				r_act_cur_buf       <= 1'b0;
				r_act_cur_pos_x     <= 16'd0;
				r_act_cur_pos_y     <= 16'd0;
			end else begin
				if (cur_load_img) begin
					r_act_has_cur_image <= 1'b1;
					r_act_cur_buf       <= ~r_act_cur_buf;
					r_cur_swap          <= 1'b1;
				end
				if (cur_load_pos) begin
					r_act_cur_pos_x <= r_pend_cur_pos_x;
					r_act_cur_pos_y <= r_pend_cur_pos_y;
					r_act_cur_show  <= r_pend_cur_show;
				end
			end
		end
	end

	/* Primary and cursor data registers (no async reset). */
	always @(posedge clk) begin
		if (w_pri_wr) begin
			if (w_hit_pri_base_lo)
				r_pend_pri_base_lo <= w_data;
			if (w_hit_pri_base_hi)
				r_pend_pri_base_hi <= w_data;
			if (w_hit_pri_stride)
				r_pend_pri_stride <= w_data;
			if (w_hit_pri_fmt) begin
				r_pend_pri_fmt   <= w_data[7:0];
				r_pend_pri_dcfmt <= w_data[17:16];
			end
			if (w_hit_pri_rec_lo)
				r_pend_pri_rec_pa_lo <= w_data;
			if (w_hit_pri_rec_hi)
				r_pend_pri_rec_pa_hi <= w_data;
		end

		if (pri_load_pri) begin
			r_act_pri_base_lo <= r_pend_pri_base_lo;
			r_act_pri_base_hi <= r_pend_pri_base_hi;
			r_act_pri_stride  <= r_pend_pri_stride;
			r_act_pri_fmt     <= r_pend_pri_fmt;
			r_act_pri_dcfmt   <= r_pend_pri_dcfmt;
		end

		if (r_pri_rec_arm) begin
			r_pri_rec_cookie <= r_pend_pri_cookie;
			r_pri_rec_cancel <= r_taken_cancel[0];
			r_pri_rec_pa_lo  <= r_pend_pri_rec_pa_lo;
			r_pri_rec_pa_hi  <= r_pend_pri_rec_pa_hi;
			r_pri_rec_irq    <= r_pri_pend_rec_irq;
			r_pri_rec_ts_lo  <= timestamp[31:0];
			r_pri_rec_ts_hi  <= timestamp[63:32];
			r_pri_rec_fc     <= frame_count;
		end

		if (w_cur_wr) begin
			if (w_hit_cur_base_lo)
				r_pend_cur_base_lo <= w_data;
			if (w_hit_cur_base_hi)
				r_pend_cur_base_hi <= w_data;
			if (w_hit_cur_fmt)
				r_pend_cur_fmt <= w_data[7:0];
			if (w_hit_cur_rec_lo)
				r_pend_cur_rec_pa_lo <= w_data;
			if (w_hit_cur_rec_hi)
				r_pend_cur_rec_pa_hi <= w_data;
		end

		if (cur_load_img) begin
			r_act_cur_base_lo <= r_pend_cur_base_lo;
			r_act_cur_base_hi <= r_pend_cur_base_hi;
			r_act_cur_fmt     <= r_pend_cur_fmt;
		end

		if (r_cur_rec_arm) begin
			r_cur_rec_cookie <= r_pend_cur_cookie;
			r_cur_rec_cancel <= r_taken_cancel[1];
			r_cur_rec_pa_lo  <= r_pend_cur_rec_pa_lo;
			r_cur_rec_pa_hi  <= r_pend_cur_rec_pa_hi;
			r_cur_rec_irq    <= r_cur_pend_rec_irq;
			r_cur_rec_ts_lo  <= timestamp[31:0];
			r_cur_rec_ts_hi  <= timestamp[63:32];
			r_cur_rec_fc     <= frame_count;
		end
	end

	/* Optional video underlay lane registers (removed when DC_LANES == 0). */
	wire [31:0] lane_rdata;

	generate
	if (DC_LANES != 0) begin : g_lane
		reg        r_pri_pend_upd_lane;
		reg        r_pri_pend_lane_en;
		reg        r_pri_pend_lane_over;
		reg        r_act_pri_alpha;
		reg        r_act_lane_en;
		reg        r_act_lane_over_pri;

		reg        r_pend_pri_alpha;
		reg [31:0] r_pend_lane_y_base_lo;
		reg [31:0] r_pend_lane_y_base_hi;
		reg [31:0] r_pend_lane_c_base_lo;
		reg [31:0] r_pend_lane_c_base_hi;
		reg [31:0] r_pend_lane_y_stride;
		reg [31:0] r_pend_lane_c_stride;
		reg [11:0] r_pend_lane_x0;
		reg [11:0] r_pend_lane_y0;
		reg [11:0] r_pend_lane_x1;
		reg [11:0] r_pend_lane_y1;
		reg        r_pend_lane_src_x_odd;
		reg        r_pend_lane_src_y_odd;
		reg        r_pend_lane_right_edge;
		reg [1:0]  r_pend_lane_matrix;
		reg        r_pend_lane_full_range;

		reg [31:0] r_act_lane_y_base_lo;
		reg [31:0] r_act_lane_y_base_hi;
		reg [31:0] r_act_lane_c_base_lo;
		reg [31:0] r_act_lane_c_base_hi;
		reg [31:0] r_act_lane_y_stride;
		reg [31:0] r_act_lane_c_stride;
		reg [11:0] r_act_lane_x0;
		reg [11:0] r_act_lane_y0;
		reg [11:0] r_act_lane_x1;
		reg [11:0] r_act_lane_y1;
		reg        r_act_lane_src_x_odd;
		reg        r_act_lane_src_y_odd;
		reg        r_act_lane_right_edge;
		reg [1:0]  r_act_lane_matrix;
		reg        r_act_lane_full_range;

		wire w_hit_lane_y_lo  = (w_idx == REG_LANE_Y_BASE_LO);
		wire w_hit_lane_y_hi  = (w_idx == REG_LANE_Y_BASE_HI);
		wire w_hit_lane_c_lo  = (w_idx == REG_LANE_C_BASE_LO);
		wire w_hit_lane_c_hi  = (w_idx == REG_LANE_C_BASE_HI);
		wire w_hit_lane_ystr  = (w_idx == REG_LANE_Y_STRIDE);
		wire w_hit_lane_cstr  = (w_idx == REG_LANE_C_STRIDE);
		wire w_hit_lane_tl    = (w_idx == REG_LANE_RECT_TL);
		wire w_hit_lane_br    = (w_idx == REG_LANE_RECT_BR);
		wire w_hit_lane_cfg   = (w_idx == REG_LANE_CFG);

		assign w_is_lane_reg = w_hit_lane_y_lo || w_hit_lane_y_hi ||
			w_hit_lane_c_lo || w_hit_lane_c_hi || w_hit_lane_ystr ||
			w_hit_lane_cstr || w_hit_lane_tl || w_hit_lane_br ||
			w_hit_lane_cfg;

`ifdef SYNTH_KINTEX_ULTRASCALE
		(* max_fanout = 32 *) wire pri_load_lane = !disp_reset && !en_fall && !mode_set &&
			((pri_vsync_take && r_pri_pend_upd_lane && r_pri_pend_lane_en) ||
			 (pri_imm_take && w_pri_upd_lane && w_pri_lane_en));
`else
		wire pri_load_lane = !disp_reset && !en_fall && !mode_set &&
			((pri_vsync_take && r_pri_pend_upd_lane && r_pri_pend_lane_en) ||
			 (pri_imm_take && w_pri_upd_lane && w_pri_lane_en));
`endif

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				r_pri_pend_upd_lane  <= 1'b0;
				r_pri_pend_lane_en   <= 1'b0;
				r_pri_pend_lane_over <= 1'b0;
				r_pend_pri_alpha     <= 1'b0;
				r_act_pri_alpha      <= 1'b0;
				r_act_lane_en        <= 1'b0;
				r_act_lane_over_pri  <= 1'b0;
			end else begin
				if (w_pri_wr && w_hit_pri_fmt)
					r_pend_pri_alpha <= w_data[8];
				if (pri_queue_vsync) begin
					r_pri_pend_upd_lane  <= w_pri_upd_lane;
					r_pri_pend_lane_en   <= w_pri_upd_lane && w_pri_lane_en;
					r_pri_pend_lane_over <= w_pri_upd_lane && w_pri_lane_en && w_pri_lane_over;
				end

				if (disp_reset)
					r_act_pri_alpha <= 1'b0;
				else if (pri_load_pri)
					r_act_pri_alpha <= r_pend_pri_alpha;

				if (disp_reset || en_fall || mode_set) begin
					r_act_lane_en       <= 1'b0;
					r_act_lane_over_pri <= 1'b0;
				end else if (pri_vsync_take && r_pri_pend_upd_lane) begin
					r_act_lane_en       <= r_pri_pend_lane_en;
					r_act_lane_over_pri <= r_pri_pend_lane_over;
				end else if (pri_imm_take && w_pri_upd_lane) begin
					r_act_lane_en       <= w_pri_lane_en;
					r_act_lane_over_pri <= w_pri_lane_en && w_pri_lane_over;
				end
			end
		end

		always @(posedge clk) begin
			if (w_pri_wr) begin
				if (w_hit_lane_y_lo)
					r_pend_lane_y_base_lo <= w_data;
				if (w_hit_lane_y_hi)
					r_pend_lane_y_base_hi <= w_data;
				if (w_hit_lane_c_lo)
					r_pend_lane_c_base_lo <= w_data;
				if (w_hit_lane_c_hi)
					r_pend_lane_c_base_hi <= w_data;
				if (w_hit_lane_ystr)
					r_pend_lane_y_stride <= w_data;
				if (w_hit_lane_cstr)
					r_pend_lane_c_stride <= w_data;
				if (w_hit_lane_tl) begin
					r_pend_lane_x0 <= w_data[11:0];
					r_pend_lane_y0 <= w_data[27:16];
				end
				if (w_hit_lane_br) begin
					r_pend_lane_x1 <= w_data[11:0];
					r_pend_lane_y1 <= w_data[27:16];
				end
				if (w_hit_lane_cfg) begin
					r_pend_lane_src_x_odd  <= w_data[0];
					r_pend_lane_src_y_odd  <= w_data[1];
					r_pend_lane_right_edge <= w_data[2];
					r_pend_lane_matrix     <= w_data[9:8];
					r_pend_lane_full_range <= w_data[10];
				end
			end

			if (pri_load_lane) begin
				r_act_lane_y_base_lo  <= r_pend_lane_y_base_lo;
				r_act_lane_y_base_hi  <= r_pend_lane_y_base_hi;
				r_act_lane_c_base_lo  <= r_pend_lane_c_base_lo;
				r_act_lane_c_base_hi  <= r_pend_lane_c_base_hi;
				r_act_lane_y_stride   <= r_pend_lane_y_stride;
				r_act_lane_c_stride   <= r_pend_lane_c_stride;
				r_act_lane_x0         <= r_pend_lane_x0;
				r_act_lane_y0         <= r_pend_lane_y0;
				r_act_lane_x1         <= r_pend_lane_x1;
				r_act_lane_y1         <= r_pend_lane_y1;
				r_act_lane_src_x_odd  <= r_pend_lane_src_x_odd;
				r_act_lane_src_y_odd  <= r_pend_lane_src_y_odd;
				r_act_lane_right_edge <= r_pend_lane_right_edge;
				r_act_lane_matrix     <= r_pend_lane_matrix;
				r_act_lane_full_range <= r_pend_lane_full_range;
			end
		end

		assign active_pri_alpha       = r_act_pri_alpha;
		assign active_lane_en         = r_act_lane_en;
		assign active_lane_over_pri   = r_act_lane_over_pri;
		assign active_lane_y_base     = {r_act_lane_y_base_hi, r_act_lane_y_base_lo};
		assign active_lane_c_base     = {r_act_lane_c_base_hi, r_act_lane_c_base_lo};
		assign active_lane_y_stride   = r_act_lane_y_stride;
		assign active_lane_c_stride   = r_act_lane_c_stride;
		assign active_lane_x0         = r_act_lane_x0;
		assign active_lane_y0         = r_act_lane_y0;
		assign active_lane_x1         = r_act_lane_x1;
		assign active_lane_y1         = r_act_lane_y1;
		assign active_lane_src_x_odd  = r_act_lane_src_x_odd;
		assign active_lane_src_y_odd  = r_act_lane_src_y_odd;
		assign active_lane_right_edge = r_act_lane_right_edge;
		assign active_lane_matrix     = r_act_lane_matrix;
		assign active_lane_full_range = r_act_lane_full_range;

		reg [31:0] lane_rdata_c;
		always @(*) begin
			lane_rdata_c = 32'd0;
			if (r_en && r_act_lane_en) begin
				case (r_idx)
				REG_LANE_Y_BASE_LO: lane_rdata_c = r_act_lane_y_base_lo;
				REG_LANE_Y_BASE_HI: lane_rdata_c = r_act_lane_y_base_hi;
				REG_LANE_C_BASE_LO: lane_rdata_c = r_act_lane_c_base_lo;
				REG_LANE_C_BASE_HI: lane_rdata_c = r_act_lane_c_base_hi;
				REG_LANE_Y_STRIDE:  lane_rdata_c = r_act_lane_y_stride;
				REG_LANE_C_STRIDE:  lane_rdata_c = r_act_lane_c_stride;
				REG_LANE_RECT_TL:   lane_rdata_c = {4'd0, r_act_lane_y0, 4'd0, r_act_lane_x0};
				REG_LANE_RECT_BR:   lane_rdata_c = {4'd0, r_act_lane_y1, 4'd0, r_act_lane_x1};
				REG_LANE_CFG:       lane_rdata_c = {21'd0, r_act_lane_full_range,
					r_act_lane_matrix, 5'd0, r_act_lane_right_edge,
					r_act_lane_src_y_odd, r_act_lane_src_x_odd};
				default:            lane_rdata_c = 32'd0;
				endcase
			end
		end
		assign lane_rdata = lane_rdata_c;
	end else begin : g_no_lane
		assign w_is_lane_reg          = 1'b0;
		assign active_pri_alpha       = 1'b0;
		assign active_lane_en         = 1'b0;
		assign active_lane_over_pri   = 1'b0;
		assign active_lane_y_base     = 64'd0;
		assign active_lane_c_base     = 64'd0;
		assign active_lane_y_stride   = 32'd0;
		assign active_lane_c_stride   = 32'd0;
		assign active_lane_x0         = 12'd0;
		assign active_lane_y0         = 12'd0;
		assign active_lane_x1         = 12'd0;
		assign active_lane_y1         = 12'd0;
		assign active_lane_src_x_odd  = 1'b0;
		assign active_lane_src_y_odd  = 1'b0;
		assign active_lane_right_edge = 1'b0;
		assign active_lane_matrix     = 2'd0;
		assign active_lane_full_range = 1'b0;
		assign lane_rdata             = 32'd0;
	end
	endgenerate

	/* Combinational read mux (same cycle as r_en, 0 when !r_en or unmapped). */
	wire [31:0] status_word = {
		17'd0,
		r_act_cur_buf,
		r_act_cur_show,
		active_lane_over_pri,
		active_pri_alpha,
		active_lane_en,
		r_act_has_cur_image,
		r_act_has_image,
		1'b0,
		r_bad_write,
		cur_rec_pend_w,
		pri_rec_pend_w,
		r_cur_vsync_pend,
		r_pri_vsync_pend,
		cur_busy_w,
		pri_busy_w
	};

	reg [31:0] base_rdata_c;
	always @(*) begin
		base_rdata_c = 32'd0;
		if (r_en) begin
			case (r_idx)
			REG_STATUS:          base_rdata_c = status_word;
			REG_LAST_COOKIE_PRI: base_rdata_c = r_last_cookie_pri;
			REG_LAST_COOKIE_CUR: base_rdata_c = r_last_cookie_cur;
			REG_PRI_BASE_LO:     base_rdata_c = r_act_has_image ? r_act_pri_base_lo : 32'd0;
			REG_PRI_BASE_HI:     base_rdata_c = r_act_has_image ? r_act_pri_base_hi : 32'd0;
			REG_PRI_STRIDE:      base_rdata_c = r_act_has_image ? r_act_pri_stride  : 32'd0;
			REG_PRI_FMT:         base_rdata_c = r_act_has_image ?
				{14'd0, r_act_pri_dcfmt, 7'd0, active_pri_alpha, r_act_pri_fmt} : 32'd0;
			REG_CUR_BASE_LO:     base_rdata_c = r_act_has_cur_image ? r_act_cur_base_lo : 32'd0;
			REG_CUR_BASE_HI:     base_rdata_c = r_act_has_cur_image ? r_act_cur_base_hi : 32'd0;
			REG_CUR_FMT:         base_rdata_c = r_act_has_cur_image ? {24'd0, r_act_cur_fmt} : 32'd0;
			REG_CUR_POS:         base_rdata_c = {r_act_cur_pos_y, r_act_cur_pos_x};
			REG_CUR_CTRL:        base_rdata_c = {31'd0, r_act_cur_show};
			default:             base_rdata_c = 32'd0;
			endcase
		end
	end

	assign r_data = base_rdata_c | lane_rdata;

	/* Output port assignments (registered). */
	assign busy                    = {cur_busy_w, pri_busy_w};
	assign pending                 = {r_cur_vsync_pend, r_pri_vsync_pend};
	assign taken                   = r_taken;
	assign taken_cancel            = r_taken_cancel;
	assign bad_write               = r_bad_write;

	assign active_has_image        = r_act_has_image;
	assign active_pri_base         = {r_act_pri_base_hi, r_act_pri_base_lo};
	assign active_pri_stride       = r_act_pri_stride;
	assign active_pri_fmt          = r_act_pri_fmt;
	assign active_pri_dcfmt        = r_act_pri_dcfmt;

	assign active_has_cursor_image = r_act_has_cur_image;
	assign active_cur_base         = {r_act_cur_base_hi, r_act_cur_base_lo};
	assign active_cur_fmt          = r_act_cur_fmt;
	assign active_cur_pos_x        = r_act_cur_pos_x;
	assign active_cur_pos_y        = r_act_cur_pos_y;
	assign active_cur_show         = r_act_cur_show;
	assign active_cur_buf          = r_act_cur_buf;
	assign active_cur_swap         = r_cur_swap;

	assign pri_rec_valid           = r_pri_rec_valid;
	assign pri_rec_cookie          = r_pri_rec_cookie;
	assign pri_rec_cancel          = r_pri_rec_cancel;
	assign pri_rec_pa              = {r_pri_rec_pa_hi, r_pri_rec_pa_lo};
	assign pri_rec_en              = r_pri_rec_valid;
	assign pri_rec_irq             = r_pri_rec_irq;
	assign pri_rec_ts              = {r_pri_rec_ts_hi, r_pri_rec_ts_lo};
	assign pri_rec_fc              = r_pri_rec_fc;

	assign cur_rec_valid           = r_cur_rec_valid;
	assign cur_rec_cookie          = r_cur_rec_cookie;
	assign cur_rec_cancel          = r_cur_rec_cancel;
	assign cur_rec_pa              = {r_cur_rec_pa_hi, r_cur_rec_pa_lo};
	assign cur_rec_en              = r_cur_rec_valid;
	assign cur_rec_irq             = r_cur_rec_irq;
	assign cur_rec_ts              = {r_cur_rec_ts_hi, r_cur_rec_ts_lo};
	assign cur_rec_fc              = r_cur_rec_fc;
endmodule
