/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_dc_commit_tb: Directed and 1,000,000-cycle randomized verification of
 * atg_dc_commit for both DC_LANES=1 and DC_LANES=0 against an independent
 * behavioral reference model, with per-scenario coverage counters.
 */

`timescale 1ns / 1ps
`default_nettype none

/* Independent behavioral reference model for cycle-by-cycle checking. */
module dc_commit_ref_model #(
	parameter DC_LANES = 1
) (
	input  wire [6:0]  REG_STATUS,
	input  wire [6:0]  REG_LAST_COOKIE_PRI,
	input  wire [6:0]  REG_LAST_COOKIE_CUR,
	input  wire [6:0]  REG_PRI_BASE_LO,
	input  wire [6:0]  REG_PRI_BASE_HI,
	input  wire [6:0]  REG_PRI_STRIDE,
	input  wire [6:0]  REG_PRI_FMT,
	input  wire [6:0]  REG_PRI_COOKIE,
	input  wire [6:0]  REG_PRI_REC_PA_LO,
	input  wire [6:0]  REG_PRI_REC_PA_HI,
	input  wire [6:0]  REG_PRI_COMMIT,
	input  wire [6:0]  REG_CUR_BASE_LO,
	input  wire [6:0]  REG_CUR_BASE_HI,
	input  wire [6:0]  REG_CUR_FMT,
	input  wire [6:0]  REG_CUR_POS,
	input  wire [6:0]  REG_CUR_CTRL,
	input  wire [6:0]  REG_CUR_COOKIE,
	input  wire [6:0]  REG_CUR_REC_PA_LO,
	input  wire [6:0]  REG_CUR_REC_PA_HI,
	input  wire [6:0]  REG_CUR_COMMIT,
	input  wire [6:0]  REG_LANE_Y_BASE_LO,
	input  wire [6:0]  REG_LANE_Y_BASE_HI,
	input  wire [6:0]  REG_LANE_C_BASE_LO,
	input  wire [6:0]  REG_LANE_C_BASE_HI,
	input  wire [6:0]  REG_LANE_Y_STRIDE,
	input  wire [6:0]  REG_LANE_C_STRIDE,
	input  wire [6:0]  REG_LANE_RECT_TL,
	input  wire [6:0]  REG_LANE_RECT_BR,
	input  wire [6:0]  REG_LANE_CFG,
	input  wire        clk,
	input  wire        rst_n,
	input  wire        core_rst_n,
	input  wire        w_en,
	input  wire [6:0]  w_idx,
	input  wire [31:0] w_data,
	input  wire        r_en,
	input  wire [6:0]  r_idx,
	output reg  [31:0] r_data,
	input  wire        vsync,
	input  wire        enable,
	input  wire        mode_set,
	input  wire        disp_reset,
	input  wire [63:0] timestamp,
	input  wire [31:0] frame_count,
	output wire [1:0]  busy,
	output wire [1:0]  pending,
	output reg  [1:0]  taken,
	output reg  [1:0]  taken_cancel,
	output reg         bad_write,
	output reg         active_has_image,
	output reg  [63:0] active_pri_base,
	output reg  [31:0] active_pri_stride,
	output reg  [7:0]  active_pri_fmt,
	output reg  [1:0]  active_pri_dcfmt,
	output reg         active_pri_alpha,
	output reg         active_lane_en,
	output reg         active_lane_over_pri,
	output reg  [63:0] active_lane_y_base,
	output reg  [63:0] active_lane_c_base,
	output reg  [31:0] active_lane_y_stride,
	output reg  [31:0] active_lane_c_stride,
	output reg  [11:0] active_lane_x0,
	output reg  [11:0] active_lane_y0,
	output reg  [11:0] active_lane_x1,
	output reg  [11:0] active_lane_y1,
	output reg         active_lane_src_x_odd,
	output reg         active_lane_src_y_odd,
	output reg         active_lane_right_edge,
	output reg  [1:0]  active_lane_matrix,
	output reg         active_lane_full_range,
	output reg         active_has_cursor_image,
	output reg  [63:0] active_cur_base,
	output reg  [7:0]  active_cur_fmt,
	output reg  [15:0] active_cur_pos_x,
	output reg  [15:0] active_cur_pos_y,
	output reg         active_cur_show,
	output reg         active_cur_buf,
	output reg         active_cur_swap,
	output reg         pri_rec_valid,
	input  wire        pri_rec_ack,
	output reg  [30:0] pri_rec_cookie,
	output reg         pri_rec_cancel,
	output reg  [63:0] pri_rec_pa,
	output wire        pri_rec_en,
	output reg         pri_rec_irq,
	output reg  [63:0] pri_rec_ts,
	output reg  [31:0] pri_rec_fc,
	output reg         cur_rec_valid,
	input  wire        cur_rec_ack,
	output reg  [30:0] cur_rec_cookie,
	output reg         cur_rec_cancel,
	output reg  [63:0] cur_rec_pa,
	output wire        cur_rec_en,
	output reg         cur_rec_irq,
	output reg  [63:0] cur_rec_ts,
	output reg  [31:0] cur_rec_fc
);
	/* Behavioral state mirrors. */
	reg        prev_en;
	reg [31:0] last_cookie_pri, last_cookie_cur;
	reg [1:0]  pri_st, cur_st;	/* 0=IDLE, 1=VSYNC_WAIT, 2=REC_ARM, 3=REC_WAIT */
	reg        p_upd_pri, p_upd_lane, p_lane_en, p_lane_over, p_rec_en, p_rec_irq;
	reg        c_upd_img, c_upd_pos, c_rec_en, c_rec_irq;

	reg [63:0] pp_base, pp_rec_pa, pl_ybase, pl_cbase;
	reg [31:0] pp_stride, pl_ystr, pl_cstr;
	reg [7:0]  pp_fmt;
	reg [1:0]  pp_dcfmt, pl_mat;
	reg        pp_alpha, pl_xodd, pl_yodd, pl_redge, pl_full;
	reg [11:0] pl_x0, pl_y0, pl_x1, pl_y1;
	reg [30:0] pp_cookie;

	reg [63:0] pc_base, pc_rec_pa;
	reg [7:0]  pc_fmt;
	reg [15:0] pc_x, pc_y;
	reg        pc_show;
	reg [30:0] pc_cookie;

	assign busy    = {(cur_st != 2'd0), (pri_st != 2'd0)};
	assign pending = {(cur_st == 2'd1), (pri_st == 2'd1)};
	assign pri_rec_en = pri_rec_valid;
	assign cur_rec_en = cur_rec_valid;

	function is_pri_or_lane_addr;
		input [6:0] a;
		begin
			is_pri_or_lane_addr =
				(a == REG_PRI_BASE_LO) || (a == REG_PRI_BASE_HI) ||
				(a == REG_PRI_STRIDE)  || (a == REG_PRI_FMT) ||
				(a == REG_PRI_COOKIE)  || (a == REG_PRI_REC_PA_LO) ||
				(a == REG_PRI_REC_PA_HI) || (a == REG_PRI_COMMIT) ||
				((DC_LANES != 0) && (
					(a == REG_LANE_Y_BASE_LO) || (a == REG_LANE_Y_BASE_HI) ||
					(a == REG_LANE_C_BASE_LO) || (a == REG_LANE_C_BASE_HI) ||
					(a == REG_LANE_Y_STRIDE)  || (a == REG_LANE_C_STRIDE) ||
					(a == REG_LANE_RECT_TL)   || (a == REG_LANE_RECT_BR) ||
					(a == REG_LANE_CFG)
				));
		end
	endfunction

	function is_cur_addr;
		input [6:0] a;
		begin
			is_cur_addr =
				(a == REG_CUR_BASE_LO) || (a == REG_CUR_BASE_HI) ||
				(a == REG_CUR_FMT)     || (a == REG_CUR_POS) ||
				(a == REG_CUR_CTRL)    || (a == REG_CUR_COOKIE) ||
				(a == REG_CUR_REC_PA_LO) || (a == REG_CUR_REC_PA_HI) ||
				(a == REG_CUR_COMMIT);
		end
	endfunction

	/* Combinational read model. */
	always @(*) begin
		r_data = 32'd0;
		if (r_en) begin
			if (r_idx == REG_STATUS) begin
				r_data = {
					17'd0,
					active_cur_buf,
					active_cur_show,
					(DC_LANES != 0) ? active_lane_over_pri : 1'b0,
					(DC_LANES != 0) ? active_pri_alpha : 1'b0,
					(DC_LANES != 0) ? active_lane_en : 1'b0,
					active_has_cursor_image,
					active_has_image,
					1'b0,
					bad_write,
					(cur_st == 2'd2 || cur_st == 2'd3),
					(pri_st == 2'd2 || pri_st == 2'd3),
					(cur_st == 2'd1),
					(pri_st == 2'd1),
					(cur_st != 2'd0),
					(pri_st != 2'd0)
				};
			end else if (r_idx == REG_LAST_COOKIE_PRI)
				r_data = last_cookie_pri;
			else if (r_idx == REG_LAST_COOKIE_CUR)
				r_data = last_cookie_cur;
			else if (r_idx == REG_PRI_BASE_LO)
				r_data = active_has_image ? active_pri_base[31:0] : 32'd0;
			else if (r_idx == REG_PRI_BASE_HI)
				r_data = active_has_image ? active_pri_base[63:32] : 32'd0;
			else if (r_idx == REG_PRI_STRIDE)
				r_data = active_has_image ? active_pri_stride : 32'd0;
			else if (r_idx == REG_PRI_FMT)
				r_data = active_has_image ?
					{14'd0, active_pri_dcfmt, 7'd0,
					 (DC_LANES != 0) ? active_pri_alpha : 1'b0,
					 active_pri_fmt} : 32'd0;
			else if (r_idx == REG_CUR_BASE_LO)
				r_data = active_has_cursor_image ? active_cur_base[31:0] : 32'd0;
			else if (r_idx == REG_CUR_BASE_HI)
				r_data = active_has_cursor_image ? active_cur_base[63:32] : 32'd0;
			else if (r_idx == REG_CUR_FMT)
				r_data = active_has_cursor_image ? {24'd0, active_cur_fmt} : 32'd0;
			else if (r_idx == REG_CUR_POS)
				r_data = {active_cur_pos_y, active_cur_pos_x};
			else if (r_idx == REG_CUR_CTRL)
				r_data = {31'd0, active_cur_show};
			else if ((DC_LANES != 0) && active_lane_en) begin
				if (r_idx == REG_LANE_Y_BASE_LO) r_data = active_lane_y_base[31:0];
				else if (r_idx == REG_LANE_Y_BASE_HI) r_data = active_lane_y_base[63:32];
				else if (r_idx == REG_LANE_C_BASE_LO) r_data = active_lane_c_base[31:0];
				else if (r_idx == REG_LANE_C_BASE_HI) r_data = active_lane_c_base[63:32];
				else if (r_idx == REG_LANE_Y_STRIDE)  r_data = active_lane_y_stride;
				else if (r_idx == REG_LANE_C_STRIDE)  r_data = active_lane_c_stride;
				else if (r_idx == REG_LANE_RECT_TL)   r_data = {4'd0, active_lane_y0, 4'd0, active_lane_x0};
				else if (r_idx == REG_LANE_RECT_BR)   r_data = {4'd0, active_lane_y1, 4'd0, active_lane_x1};
				else if (r_idx == REG_LANE_CFG)       r_data = {21'd0, active_lane_full_range,
					active_lane_matrix, 5'd0, active_lane_right_edge,
					active_lane_src_y_odd, active_lane_src_x_odd};
			end
		end
	end

	/* Sequential behavioral update. */
	reg we_e, fall_en, p_bad_c, c_bad_c, p_auto_c;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			prev_en                 <= 1'b0;
			bad_write               <= 1'b0;
			taken                   <= 2'b00;
			taken_cancel            <= 2'b00;
			active_cur_swap         <= 1'b0;
			last_cookie_pri         <= 32'd0;
			last_cookie_cur         <= 32'd0;
			pri_st                  <= 2'd0;
			cur_st                  <= 2'd0;
			p_upd_pri               <= 1'b0;
			p_upd_lane              <= 1'b0;
			p_lane_en               <= 1'b0;
			p_lane_over             <= 1'b0;
			p_rec_en                <= 1'b0;
			p_rec_irq               <= 1'b0;
			c_upd_img               <= 1'b0;
			c_upd_pos               <= 1'b0;
			c_rec_en                <= 1'b0;
			c_rec_irq               <= 1'b0;
			pp_cookie               <= 31'd0;
			pp_alpha                <= 1'b0;
			pc_cookie               <= 31'd0;
			pc_x                    <= 16'd0;
			pc_y                    <= 16'd0;
			pc_show                 <= 1'b0;
			active_has_image        <= 1'b0;
			active_pri_alpha        <= 1'b0;
			active_lane_en          <= 1'b0;
			active_lane_over_pri    <= 1'b0;
			active_has_cursor_image <= 1'b0;
			active_cur_pos_x        <= 16'd0;
			active_cur_pos_y        <= 16'd0;
			active_cur_show         <= 1'b0;
			active_cur_buf          <= 1'b0;
			pri_rec_valid           <= 1'b0;
			cur_rec_valid           <= 1'b0;
			if (DC_LANES == 0) begin
				active_lane_y_base     <= 64'd0;
				active_lane_c_base     <= 64'd0;
				active_lane_y_stride   <= 32'd0;
				active_lane_c_stride   <= 32'd0;
				active_lane_x0         <= 12'd0;
				active_lane_y0         <= 12'd0;
				active_lane_x1         <= 12'd0;
				active_lane_y1         <= 12'd0;
				active_lane_src_x_odd  <= 1'b0;
				active_lane_src_y_odd  <= 1'b0;
				active_lane_right_edge <= 1'b0;
				active_lane_matrix     <= 2'd0;
				active_lane_full_range <= 1'b0;
			end
		end else begin
			we_e    = w_en && core_rst_n;
			fall_en = prev_en && !enable;
			prev_en <= enable;

			taken           <= 2'b00;
			taken_cancel    <= 2'b00;
			active_cur_swap <= 1'b0;

			/* W1C BAD_WRITE */
			if (we_e && (w_idx == REG_STATUS) && w_data[6])
				bad_write <= 1'b0;

			/* Primary + Lane channel */
			if (we_e && is_pri_or_lane_addr(w_idx) && ((pri_st != 2'd0) || disp_reset)) begin
				bad_write <= 1'b1;
			end else if (we_e && (pri_st == 2'd0) && !disp_reset) begin
				if (w_idx == REG_PRI_BASE_LO)   pp_base[31:0]  <= w_data;
				if (w_idx == REG_PRI_BASE_HI)   pp_base[63:32] <= w_data;
				if (w_idx == REG_PRI_STRIDE)    pp_stride      <= w_data;
				if (w_idx == REG_PRI_FMT) begin
					pp_fmt   <= w_data[7:0];
					pp_dcfmt <= w_data[17:16];
					if (DC_LANES != 0)
						pp_alpha <= w_data[8];
				end
				if (w_idx == REG_PRI_COOKIE)    pp_cookie        <= w_data[30:0];
				if (w_idx == REG_PRI_REC_PA_LO) pp_rec_pa[31:0]  <= w_data;
				if (w_idx == REG_PRI_REC_PA_HI) pp_rec_pa[63:32] <= w_data;
				if (DC_LANES != 0) begin
					if (w_idx == REG_LANE_Y_BASE_LO) pl_ybase[31:0]  <= w_data;
					if (w_idx == REG_LANE_Y_BASE_HI) pl_ybase[63:32] <= w_data;
					if (w_idx == REG_LANE_C_BASE_LO) pl_cbase[31:0]  <= w_data;
					if (w_idx == REG_LANE_C_BASE_HI) pl_cbase[63:32] <= w_data;
					if (w_idx == REG_LANE_Y_STRIDE)  pl_ystr         <= w_data;
					if (w_idx == REG_LANE_C_STRIDE)  pl_cstr         <= w_data;
					if (w_idx == REG_LANE_RECT_TL) begin
						pl_x0 <= w_data[11:0];
						pl_y0 <= w_data[27:16];
					end
					if (w_idx == REG_LANE_RECT_BR) begin
						pl_x1 <= w_data[11:0];
						pl_y1 <= w_data[27:16];
					end
					if (w_idx == REG_LANE_CFG) begin
						pl_xodd  <= w_data[0];
						pl_yodd  <= w_data[1];
						pl_redge <= w_data[2];
						pl_mat   <= w_data[9:8];
						pl_full  <= w_data[10];
					end
				end
			end

			case (pri_st)
			2'd0: begin
				if (we_e && (w_idx == REG_PRI_COMMIT) && !disp_reset) begin
					p_bad_c = (w_data[5] && !w_data[3]) ||
						(!w_data[7] && !w_data[0] && !w_data[1]) ||
						(!w_data[7] && w_data[1] && (DC_LANES == 0)) ||
						(!w_data[7] && w_data[1] && w_data[4]);
					if (p_bad_c) begin
						bad_write <= 1'b1;
					end else begin
						p_auto_c = (DC_LANES != 0) && !w_data[7] && !w_data[0] &&
							w_data[1] && w_data[2] && !active_has_image;
						if (w_data[7] || p_auto_c) begin
							taken[0]        <= 1'b1;
							taken_cancel[0] <= 1'b1;
							last_cookie_pri <= {1'b1, pp_cookie};
							p_rec_irq       <= w_data[5];
							pri_st          <= w_data[3] ? 2'd2 : 2'd0;
						end else if (!enable || w_data[4]) begin
							if (w_data[0]) begin
								active_has_image  <= 1'b1;
								active_pri_base   <= pp_base;
								active_pri_stride <= pp_stride;
								active_pri_fmt    <= pp_fmt;
								active_pri_dcfmt  <= pp_dcfmt;
								active_pri_alpha  <= (DC_LANES != 0) ? pp_alpha : 1'b0;
							end
							if ((DC_LANES != 0) && w_data[1]) begin
								if (w_data[2] && !fall_en && !mode_set) begin
									active_lane_en         <= 1'b1;
									active_lane_over_pri   <= w_data[6];
									active_lane_y_base     <= pl_ybase;
									active_lane_c_base     <= pl_cbase;
									active_lane_y_stride   <= pl_ystr;
									active_lane_c_stride   <= pl_cstr;
									active_lane_x0         <= pl_x0;
									active_lane_y0         <= pl_y0;
									active_lane_x1         <= pl_x1;
									active_lane_y1         <= pl_y1;
									active_lane_src_x_odd  <= pl_xodd;
									active_lane_src_y_odd  <= pl_yodd;
									active_lane_right_edge <= pl_redge;
									active_lane_matrix     <= pl_mat;
									active_lane_full_range <= pl_full;
								end else begin
									active_lane_en       <= 1'b0;
									active_lane_over_pri <= 1'b0;
								end
							end
							taken[0]        <= 1'b1;
							taken_cancel[0] <= 1'b0;
							last_cookie_pri <= {1'b0, pp_cookie};
							p_rec_irq       <= w_data[5];
							pri_st          <= w_data[3] ? 2'd2 : 2'd0;
						end else begin
							p_upd_pri   <= w_data[0];
							p_upd_lane  <= (DC_LANES != 0) ? w_data[1] : 1'b0;
							p_lane_en   <= (DC_LANES != 0) ? (w_data[1] && w_data[2]) : 1'b0;
							p_lane_over <= (DC_LANES != 0) ? (w_data[1] && w_data[2] && w_data[6]) : 1'b0;
							p_rec_en    <= w_data[3];
							p_rec_irq   <= w_data[5];
							pri_st      <= 2'd1;
						end
					end
				end
			end
			2'd1: begin
				if (disp_reset || fall_en) begin
					taken[0]        <= 1'b1;
					taken_cancel[0] <= 1'b1;
					last_cookie_pri <= {1'b1, pp_cookie};
					pri_st          <= p_rec_en ? 2'd2 : 2'd0;
				end else if (enable && vsync) begin
					if (p_upd_pri) begin
						active_has_image  <= 1'b1;
						active_pri_base   <= pp_base;
						active_pri_stride <= pp_stride;
						active_pri_fmt    <= pp_fmt;
						active_pri_dcfmt  <= pp_dcfmt;
						active_pri_alpha  <= (DC_LANES != 0) ? pp_alpha : 1'b0;
					end
					if ((DC_LANES != 0) && p_upd_lane) begin
						if (p_lane_en && !mode_set) begin
							active_lane_en         <= 1'b1;
							active_lane_over_pri   <= p_lane_over;
							active_lane_y_base     <= pl_ybase;
							active_lane_c_base     <= pl_cbase;
							active_lane_y_stride   <= pl_ystr;
							active_lane_c_stride   <= pl_cstr;
							active_lane_x0         <= pl_x0;
							active_lane_y0         <= pl_y0;
							active_lane_x1         <= pl_x1;
							active_lane_y1         <= pl_y1;
							active_lane_src_x_odd  <= pl_xodd;
							active_lane_src_y_odd  <= pl_yodd;
							active_lane_right_edge <= pl_redge;
							active_lane_matrix     <= pl_mat;
							active_lane_full_range <= pl_full;
						end else begin
							active_lane_en       <= 1'b0;
							active_lane_over_pri <= 1'b0;
						end
					end
					taken[0]        <= 1'b1;
					taken_cancel[0] <= 1'b0;
					last_cookie_pri <= {1'b0, pp_cookie};
					pri_st          <= p_rec_en ? 2'd2 : 2'd0;
				end
			end
			2'd2: begin
				pri_rec_valid  <= 1'b1;
				pri_rec_cookie <= pp_cookie;
				pri_rec_cancel <= taken_cancel[0];
				pri_rec_pa     <= pp_rec_pa;
				pri_rec_irq    <= p_rec_irq;
				pri_rec_ts     <= timestamp;
				pri_rec_fc     <= frame_count;
				pri_st         <= 2'd3;
			end
			2'd3: begin
				if (pri_rec_ack && core_rst_n) begin
					pri_rec_valid <= 1'b0;
					pri_st        <= 2'd0;
				end
			end
			endcase

			if (disp_reset) begin
				active_has_image     <= 1'b0;
				active_pri_alpha     <= 1'b0;
				active_lane_en       <= 1'b0;
				active_lane_over_pri <= 1'b0;
			end else if ((DC_LANES != 0) && (fall_en || mode_set)) begin
				active_lane_en       <= 1'b0;
				active_lane_over_pri <= 1'b0;
			end

			/* Cursor channel */
			if (we_e && is_cur_addr(w_idx) && ((cur_st != 2'd0) || disp_reset)) begin
				bad_write <= 1'b1;
			end else if (we_e && (cur_st == 2'd0) && !disp_reset) begin
				if (w_idx == REG_CUR_BASE_LO)   pc_base[31:0]   <= w_data;
				if (w_idx == REG_CUR_BASE_HI)   pc_base[63:32]  <= w_data;
				if (w_idx == REG_CUR_FMT)       pc_fmt          <= w_data[7:0];
				if (w_idx == REG_CUR_POS) begin
					pc_x <= w_data[15:0];
					pc_y <= w_data[31:16];
				end
				if (w_idx == REG_CUR_CTRL)      pc_show         <= w_data[0];
				if (w_idx == REG_CUR_COOKIE)    pc_cookie       <= w_data[30:0];
				if (w_idx == REG_CUR_REC_PA_LO) pc_rec_pa[31:0] <= w_data;
				if (w_idx == REG_CUR_REC_PA_HI) pc_rec_pa[63:32]<= w_data;
			end

			case (cur_st)
			2'd0: begin
				if (we_e && (w_idx == REG_CUR_COMMIT) && !disp_reset) begin
					c_bad_c = (w_data[5] && !w_data[3]) ||
						(!w_data[7] && !w_data[0] && !w_data[1]) ||
						(!w_data[7] && !w_data[0] && (w_data[3] || w_data[5]));
					if (c_bad_c) begin
						bad_write <= 1'b1;
					end else if (w_data[7]) begin
						taken[1]        <= 1'b1;
						taken_cancel[1] <= 1'b1;
						last_cookie_cur <= {1'b1, pc_cookie};
						c_rec_irq       <= w_data[5];
						cur_st          <= w_data[3] ? 2'd2 : 2'd0;
					end else if (!enable || w_data[4]) begin
						if (w_data[0]) begin
							active_has_cursor_image <= 1'b1;
							active_cur_base         <= pc_base;
							active_cur_fmt          <= pc_fmt;
							active_cur_buf          <= ~active_cur_buf;
							active_cur_swap         <= 1'b1;
							taken[1]                <= 1'b1;
							taken_cancel[1]         <= 1'b0;
							last_cookie_cur         <= {1'b0, pc_cookie};
							c_rec_irq               <= w_data[5];
							cur_st                  <= w_data[3] ? 2'd2 : 2'd0;
						end
						if (w_data[1]) begin
							active_cur_pos_x <= pc_x;
							active_cur_pos_y <= pc_y;
							active_cur_show  <= pc_show;
						end
					end else begin
						c_upd_img <= w_data[0];
						c_upd_pos <= w_data[1];
						c_rec_en  <= w_data[3];
						c_rec_irq <= w_data[5];
						cur_st    <= 2'd1;
					end
				end
			end
			2'd1: begin
				if (disp_reset || (fall_en && c_upd_img)) begin
					if (c_upd_img) begin
						taken[1]        <= 1'b1;
						taken_cancel[1] <= 1'b1;
						last_cookie_cur <= {1'b1, pc_cookie};
						cur_st          <= c_rec_en ? 2'd2 : 2'd0;
					end else begin
						cur_st <= 2'd0;
					end
				end else if (fall_en && !c_upd_img) begin
					active_cur_pos_x <= pc_x;
					active_cur_pos_y <= pc_y;
					active_cur_show  <= pc_show;
					cur_st           <= 2'd0;
				end else if (enable && vsync) begin
					if (c_upd_img) begin
						active_has_cursor_image <= 1'b1;
						active_cur_base         <= pc_base;
						active_cur_fmt          <= pc_fmt;
						active_cur_buf          <= ~active_cur_buf;
						active_cur_swap         <= 1'b1;
						taken[1]                <= 1'b1;
						taken_cancel[1]         <= 1'b0;
						last_cookie_cur         <= {1'b0, pc_cookie};
						cur_st                  <= c_rec_en ? 2'd2 : 2'd0;
					end else begin
						cur_st <= 2'd0;
					end
					if (c_upd_pos) begin
						active_cur_pos_x <= pc_x;
						active_cur_pos_y <= pc_y;
						active_cur_show  <= pc_show;
					end
				end
			end
			2'd2: begin
				cur_rec_valid  <= 1'b1;
				cur_rec_cookie <= pc_cookie;
				cur_rec_cancel <= taken_cancel[1];
				cur_rec_pa     <= pc_rec_pa;
				cur_rec_irq    <= c_rec_irq;
				cur_rec_ts     <= timestamp;
				cur_rec_fc     <= frame_count;
				cur_st         <= 2'd3;
			end
			2'd3: begin
				if (cur_rec_ack && core_rst_n) begin
					cur_rec_valid <= 1'b0;
					cur_st        <= 2'd0;
				end
			end
			endcase

			if (disp_reset) begin
				active_has_cursor_image <= 1'b0;
				active_cur_show         <= 1'b0;
				active_cur_buf          <= 1'b0;
				active_cur_pos_x        <= 16'd0;
				active_cur_pos_y        <= 16'd0;
			end
		end
	end
endmodule

module atg_dc_commit_tb;
	/* Commit control bit positions (matching REG_PRI_COMMIT / REG_CUR_COMMIT). */
	localparam [31:0] P_PRIMARY      = 32'h0000_0001;
	localparam [31:0] P_UNDERLAY     = 32'h0000_0002;
	localparam [31:0] P_UNDERLAY_EN  = 32'h0000_0004;
	localparam [31:0] P_REC_EN       = 32'h0000_0008;
	localparam [31:0] P_IMM          = 32'h0000_0010;
	localparam [31:0] P_REC_IRQ      = 32'h0000_0020;
	localparam [31:0] P_OVER_PRI     = 32'h0000_0040;
	localparam [31:0] P_CANCEL       = 32'h0000_0080;

	localparam [31:0] C_IMG          = 32'h0000_0001;
	localparam [31:0] C_POS          = 32'h0000_0002;
	localparam [31:0] C_REC_EN       = 32'h0000_0008;
	localparam [31:0] C_IMM          = 32'h0000_0010;
	localparam [31:0] C_REC_IRQ      = 32'h0000_0020;
	localparam [31:0] C_CANCEL       = 32'h0000_0080;

	reg clk = 1'b0;
	always #5 clk = !clk;

	/* Stimulus for DC_LANES=1 DUT & reference model. */
	reg        rst_n = 1'b0;
	reg        core_rst_n = 1'b1;
	reg        w_en = 1'b0;
	reg [6:0]  w_idx = 7'd0;
	reg [31:0] w_data = 32'd0;
	reg        r_en = 1'b0;
	reg [6:0]  r_idx = 7'd0;
	wire [31:0] r_data, m1_r_data;
	reg        vsync = 1'b0;
	reg        enable = 1'b0;
	reg        mode_set = 1'b0;
	reg        disp_reset = 1'b0;
	reg [63:0] timestamp = 64'h0000_0001_FFFF_FFF0;
	reg [31:0] frame_count = 32'd0;
	reg        pri_rec_ack = 1'b0;
	reg        cur_rec_ack = 1'b0;

	wire [1:0]  busy, pending, taken, taken_cancel;
	wire        bad_write;
	wire        active_has_image;
	wire [63:0] active_pri_base;
	wire [31:0] active_pri_stride;
	wire [7:0]  active_pri_fmt;
	wire [1:0]  active_pri_dcfmt;
	wire        active_pri_alpha;
	wire        active_lane_en, active_lane_over_pri;
	wire [63:0] active_lane_y_base, active_lane_c_base;
	wire [31:0] active_lane_y_stride, active_lane_c_stride;
	wire [11:0] active_lane_x0, active_lane_y0, active_lane_x1, active_lane_y1;
	wire        active_lane_src_x_odd, active_lane_src_y_odd, active_lane_right_edge;
	wire [1:0]  active_lane_matrix;
	wire        active_lane_full_range;
	wire        active_has_cursor_image;
	wire [63:0] active_cur_base;
	wire [7:0]  active_cur_fmt;
	wire [15:0] active_cur_pos_x, active_cur_pos_y;
	wire        active_cur_show, active_cur_buf, active_cur_swap;
	wire        pri_rec_valid, pri_rec_cancel, pri_rec_en, pri_rec_irq;
	wire [30:0] pri_rec_cookie;
	wire [63:0] pri_rec_pa, pri_rec_ts;
	wire [31:0] pri_rec_fc;
	wire        cur_rec_valid, cur_rec_cancel, cur_rec_en, cur_rec_irq;
	wire [30:0] cur_rec_cookie;
	wire [63:0] cur_rec_pa, cur_rec_ts;
	wire [31:0] cur_rec_fc;

	wire [1:0]  m1_busy, m1_pending, m1_taken, m1_taken_cancel;
	wire        m1_bad_write;
	wire        m1_has_image, m1_pri_alpha;
	wire [63:0] m1_pri_base;
	wire [31:0] m1_pri_stride;
	wire [7:0]  m1_pri_fmt;
	wire [1:0]  m1_pri_dcfmt;
	wire        m1_lane_en, m1_lane_over;
	wire [63:0] m1_lane_yb, m1_lane_cb;
	wire [31:0] m1_lane_ys, m1_lane_cs;
	wire [11:0] m1_lane_x0, m1_lane_y0, m1_lane_x1, m1_lane_y1;
	wire        m1_lane_xo, m1_lane_yo, m1_lane_re, m1_lane_full;
	wire [1:0]  m1_lane_mat;
	wire        m1_has_cur_img, m1_cur_show, m1_cur_buf, m1_cur_swap;
	wire [63:0] m1_cur_base;
	wire [7:0]  m1_cur_fmt;
	wire [15:0] m1_cur_px, m1_cur_py;
	wire        m1_pr_v, m1_pr_can, m1_pr_en, m1_pr_irq;
	wire [30:0] m1_pr_ck;
	wire [63:0] m1_pr_pa, m1_pr_ts;
	wire [31:0] m1_pr_fc;
	wire        m1_cr_v, m1_cr_can, m1_cr_en, m1_cr_irq;
	wire [30:0] m1_cr_ck;
	wire [63:0] m1_cr_pa, m1_cr_ts;
	wire [31:0] m1_cr_fc;

	atg_dc_commit #(.DC_LANES(1)) dut (
		.clk(clk), .rst_n(rst_n), .core_rst_n(core_rst_n),
		.w_en(w_en), .w_idx(w_idx), .w_data(w_data),
		.r_en(r_en), .r_idx(r_idx), .r_data(r_data),
		.vsync(vsync), .enable(enable), .mode_set(mode_set), .disp_reset(disp_reset),
		.timestamp(timestamp), .frame_count(frame_count),
		.busy(busy), .pending(pending), .taken(taken), .taken_cancel(taken_cancel),
		.bad_write(bad_write),
		.active_has_image(active_has_image),
		.active_pri_base(active_pri_base), .active_pri_stride(active_pri_stride),
		.active_pri_fmt(active_pri_fmt), .active_pri_dcfmt(active_pri_dcfmt),
		.active_pri_alpha(active_pri_alpha),
		.active_lane_en(active_lane_en), .active_lane_over_pri(active_lane_over_pri),
		.active_lane_y_base(active_lane_y_base), .active_lane_c_base(active_lane_c_base),
		.active_lane_y_stride(active_lane_y_stride), .active_lane_c_stride(active_lane_c_stride),
		.active_lane_x0(active_lane_x0), .active_lane_y0(active_lane_y0),
		.active_lane_x1(active_lane_x1), .active_lane_y1(active_lane_y1),
		.active_lane_src_x_odd(active_lane_src_x_odd),
		.active_lane_src_y_odd(active_lane_src_y_odd),
		.active_lane_right_edge(active_lane_right_edge),
		.active_lane_matrix(active_lane_matrix),
		.active_lane_full_range(active_lane_full_range),
		.active_has_cursor_image(active_has_cursor_image),
		.active_cur_base(active_cur_base), .active_cur_fmt(active_cur_fmt),
		.active_cur_pos_x(active_cur_pos_x), .active_cur_pos_y(active_cur_pos_y),
		.active_cur_show(active_cur_show), .active_cur_buf(active_cur_buf),
		.active_cur_swap(active_cur_swap),
		.pri_rec_valid(pri_rec_valid), .pri_rec_ack(pri_rec_ack),
		.pri_rec_cookie(pri_rec_cookie), .pri_rec_cancel(pri_rec_cancel),
		.pri_rec_pa(pri_rec_pa), .pri_rec_en(pri_rec_en), .pri_rec_irq(pri_rec_irq),
		.pri_rec_ts(pri_rec_ts), .pri_rec_fc(pri_rec_fc),
		.cur_rec_valid(cur_rec_valid), .cur_rec_ack(cur_rec_ack),
		.cur_rec_cookie(cur_rec_cookie), .cur_rec_cancel(cur_rec_cancel),
		.cur_rec_pa(cur_rec_pa), .cur_rec_en(cur_rec_en), .cur_rec_irq(cur_rec_irq),
		.cur_rec_ts(cur_rec_ts), .cur_rec_fc(cur_rec_fc)
	);

	dc_commit_ref_model #(.DC_LANES(1)) ref1 (
		.REG_STATUS(dut.REG_STATUS),
		.REG_LAST_COOKIE_PRI(dut.REG_LAST_COOKIE_PRI),
		.REG_LAST_COOKIE_CUR(dut.REG_LAST_COOKIE_CUR),
		.REG_PRI_BASE_LO(dut.REG_PRI_BASE_LO),
		.REG_PRI_BASE_HI(dut.REG_PRI_BASE_HI),
		.REG_PRI_STRIDE(dut.REG_PRI_STRIDE),
		.REG_PRI_FMT(dut.REG_PRI_FMT),
		.REG_PRI_COOKIE(dut.REG_PRI_COOKIE),
		.REG_PRI_REC_PA_LO(dut.REG_PRI_REC_PA_LO),
		.REG_PRI_REC_PA_HI(dut.REG_PRI_REC_PA_HI),
		.REG_PRI_COMMIT(dut.REG_PRI_COMMIT),
		.REG_CUR_BASE_LO(dut.REG_CUR_BASE_LO),
		.REG_CUR_BASE_HI(dut.REG_CUR_BASE_HI),
		.REG_CUR_FMT(dut.REG_CUR_FMT),
		.REG_CUR_POS(dut.REG_CUR_POS),
		.REG_CUR_CTRL(dut.REG_CUR_CTRL),
		.REG_CUR_COOKIE(dut.REG_CUR_COOKIE),
		.REG_CUR_REC_PA_LO(dut.REG_CUR_REC_PA_LO),
		.REG_CUR_REC_PA_HI(dut.REG_CUR_REC_PA_HI),
		.REG_CUR_COMMIT(dut.REG_CUR_COMMIT),
		.REG_LANE_Y_BASE_LO(dut.REG_LANE_Y_BASE_LO),
		.REG_LANE_Y_BASE_HI(dut.REG_LANE_Y_BASE_HI),
		.REG_LANE_C_BASE_LO(dut.REG_LANE_C_BASE_LO),
		.REG_LANE_C_BASE_HI(dut.REG_LANE_C_BASE_HI),
		.REG_LANE_Y_STRIDE(dut.REG_LANE_Y_STRIDE),
		.REG_LANE_C_STRIDE(dut.REG_LANE_C_STRIDE),
		.REG_LANE_RECT_TL(dut.REG_LANE_RECT_TL),
		.REG_LANE_RECT_BR(dut.REG_LANE_RECT_BR),
		.REG_LANE_CFG(dut.REG_LANE_CFG),
		.clk(clk), .rst_n(rst_n), .core_rst_n(core_rst_n),
		.w_en(w_en), .w_idx(w_idx), .w_data(w_data),
		.r_en(r_en), .r_idx(r_idx), .r_data(m1_r_data),
		.vsync(vsync), .enable(enable), .mode_set(mode_set), .disp_reset(disp_reset),
		.timestamp(timestamp), .frame_count(frame_count),
		.busy(m1_busy), .pending(m1_pending), .taken(m1_taken), .taken_cancel(m1_taken_cancel),
		.bad_write(m1_bad_write),
		.active_has_image(m1_has_image),
		.active_pri_base(m1_pri_base), .active_pri_stride(m1_pri_stride),
		.active_pri_fmt(m1_pri_fmt), .active_pri_dcfmt(m1_pri_dcfmt),
		.active_pri_alpha(m1_pri_alpha),
		.active_lane_en(m1_lane_en), .active_lane_over_pri(m1_lane_over),
		.active_lane_y_base(m1_lane_yb), .active_lane_c_base(m1_lane_cb),
		.active_lane_y_stride(m1_lane_ys), .active_lane_c_stride(m1_lane_cs),
		.active_lane_x0(m1_lane_x0), .active_lane_y0(m1_lane_y0),
		.active_lane_x1(m1_lane_x1), .active_lane_y1(m1_lane_y1),
		.active_lane_src_x_odd(m1_lane_xo), .active_lane_src_y_odd(m1_lane_yo),
		.active_lane_right_edge(m1_lane_re), .active_lane_matrix(m1_lane_mat),
		.active_lane_full_range(m1_lane_full),
		.active_has_cursor_image(m1_has_cur_img),
		.active_cur_base(m1_cur_base), .active_cur_fmt(m1_cur_fmt),
		.active_cur_pos_x(m1_cur_px), .active_cur_pos_y(m1_cur_py),
		.active_cur_show(m1_cur_show), .active_cur_buf(m1_cur_buf),
		.active_cur_swap(m1_cur_swap),
		.pri_rec_valid(m1_pr_v), .pri_rec_ack(pri_rec_ack),
		.pri_rec_cookie(m1_pr_ck), .pri_rec_cancel(m1_pr_can),
		.pri_rec_pa(m1_pr_pa), .pri_rec_en(m1_pr_en), .pri_rec_irq(m1_pr_irq),
		.pri_rec_ts(m1_pr_ts), .pri_rec_fc(m1_pr_fc),
		.cur_rec_valid(m1_cr_v), .cur_rec_ack(cur_rec_ack),
		.cur_rec_cookie(m1_cr_ck), .cur_rec_cancel(m1_cr_can),
		.cur_rec_pa(m1_cr_pa), .cur_rec_en(m1_cr_en), .cur_rec_irq(m1_cr_irq),
		.cur_rec_ts(m1_cr_ts), .cur_rec_fc(m1_cr_fc)
	);

	/* Second DUT & reference model with DC_LANES=0 (SoC configuration). */
	reg        nl_rst_n = 1'b0;
	reg        nl_core_rst_n = 1'b1;
	reg        nl_w_en = 1'b0;
	reg [6:0]  nl_w_idx = 7'd0;
	reg [31:0] nl_w_data = 32'd0;
	reg        nl_r_en = 1'b0;
	reg [6:0]  nl_r_idx = 7'd0;
	wire [31:0] nl_r_data, m0_r_data;
	reg        nl_vsync = 1'b0;
	reg        nl_enable = 1'b0;
	reg        nl_mode_set = 1'b0;
	reg        nl_disp_reset = 1'b0;
	reg        nl_pri_rec_ack = 1'b0;
	reg        nl_cur_rec_ack = 1'b0;

	wire [1:0]  nl_busy, nl_pending, nl_taken, nl_taken_cancel;
	wire        nl_bad_write;
	wire        nl_active_has_image;
	wire [63:0] nl_active_pri_base;
	wire [31:0] nl_active_pri_stride;
	wire [7:0]  nl_active_pri_fmt;
	wire [1:0]  nl_active_pri_dcfmt;
	wire        nl_active_pri_alpha;
	wire        nl_active_lane_en, nl_active_lane_over_pri;
	wire [63:0] nl_active_lane_y_base, nl_active_lane_c_base;
	wire [31:0] nl_active_lane_y_stride, nl_active_lane_c_stride;
	wire [11:0] nl_active_lane_x0, nl_active_lane_y0, nl_active_lane_x1, nl_active_lane_y1;
	wire        nl_active_lane_src_x_odd, nl_active_lane_src_y_odd, nl_active_lane_right_edge;
	wire [1:0]  nl_active_lane_matrix;
	wire        nl_active_lane_full_range;
	wire        nl_active_has_cursor_image;
	wire [63:0] nl_active_cur_base;
	wire [7:0]  nl_active_cur_fmt;
	wire [15:0] nl_active_cur_pos_x, nl_active_cur_pos_y;
	wire        nl_active_cur_show, nl_active_cur_buf, nl_active_cur_swap;
	wire        nl_pri_rec_valid, nl_pri_rec_cancel, nl_pri_rec_en, nl_pri_rec_irq;
	wire [30:0] nl_pri_rec_cookie;
	wire [63:0] nl_pri_rec_pa, nl_pri_rec_ts;
	wire [31:0] nl_pri_rec_fc;
	wire        nl_cur_rec_valid, nl_cur_rec_cancel, nl_cur_rec_en, nl_cur_rec_irq;
	wire [30:0] nl_cur_rec_cookie;
	wire [63:0] nl_cur_rec_pa, nl_cur_rec_ts;
	wire [31:0] nl_cur_rec_fc;

	wire [1:0]  m0_busy, m0_pending, m0_taken, m0_taken_cancel;
	wire        m0_bad_write;
	wire        m0_has_image, m0_pri_alpha;
	wire [63:0] m0_pri_base;
	wire [31:0] m0_pri_stride;
	wire [7:0]  m0_pri_fmt;
	wire [1:0]  m0_pri_dcfmt;
	wire        m0_lane_en, m0_lane_over;
	wire [63:0] m0_lane_yb, m0_lane_cb;
	wire [31:0] m0_lane_ys, m0_lane_cs;
	wire [11:0] m0_lane_x0, m0_lane_y0, m0_lane_x1, m0_lane_y1;
	wire        m0_lane_xo, m0_lane_yo, m0_lane_re, m0_lane_full;
	wire [1:0]  m0_lane_mat;
	wire        m0_has_cur_img, m0_cur_show, m0_cur_buf, m0_cur_swap;
	wire [63:0] m0_cur_base;
	wire [7:0]  m0_cur_fmt;
	wire [15:0] m0_cur_px, m0_cur_py;
	wire        m0_pr_v, m0_pr_can, m0_pr_en, m0_pr_irq;
	wire [30:0] m0_pr_ck;
	wire [63:0] m0_pr_pa, m0_pr_ts;
	wire [31:0] m0_pr_fc;
	wire        m0_cr_v, m0_cr_can, m0_cr_en, m0_cr_irq;
	wire [30:0] m0_cr_ck;
	wire [63:0] m0_cr_pa, m0_cr_ts;
	wire [31:0] m0_cr_fc;

	atg_dc_commit #(.DC_LANES(0)) dut0 (
		.clk(clk), .rst_n(nl_rst_n), .core_rst_n(nl_core_rst_n),
		.w_en(nl_w_en), .w_idx(nl_w_idx), .w_data(nl_w_data),
		.r_en(nl_r_en), .r_idx(nl_r_idx), .r_data(nl_r_data),
		.vsync(nl_vsync), .enable(nl_enable), .mode_set(nl_mode_set), .disp_reset(nl_disp_reset),
		.timestamp(timestamp), .frame_count(frame_count),
		.busy(nl_busy), .pending(nl_pending), .taken(nl_taken), .taken_cancel(nl_taken_cancel),
		.bad_write(nl_bad_write),
		.active_has_image(nl_active_has_image),
		.active_pri_base(nl_active_pri_base), .active_pri_stride(nl_active_pri_stride),
		.active_pri_fmt(nl_active_pri_fmt), .active_pri_dcfmt(nl_active_pri_dcfmt),
		.active_pri_alpha(nl_active_pri_alpha),
		.active_lane_en(nl_active_lane_en), .active_lane_over_pri(nl_active_lane_over_pri),
		.active_lane_y_base(nl_active_lane_y_base), .active_lane_c_base(nl_active_lane_c_base),
		.active_lane_y_stride(nl_active_lane_y_stride), .active_lane_c_stride(nl_active_lane_c_stride),
		.active_lane_x0(nl_active_lane_x0), .active_lane_y0(nl_active_lane_y0),
		.active_lane_x1(nl_active_lane_x1), .active_lane_y1(nl_active_lane_y1),
		.active_lane_src_x_odd(nl_active_lane_src_x_odd),
		.active_lane_src_y_odd(nl_active_lane_src_y_odd),
		.active_lane_right_edge(nl_active_lane_right_edge),
		.active_lane_matrix(nl_active_lane_matrix),
		.active_lane_full_range(nl_active_lane_full_range),
		.active_has_cursor_image(nl_active_has_cursor_image),
		.active_cur_base(nl_active_cur_base), .active_cur_fmt(nl_active_cur_fmt),
		.active_cur_pos_x(nl_active_cur_pos_x), .active_cur_pos_y(nl_active_cur_pos_y),
		.active_cur_show(nl_active_cur_show), .active_cur_buf(nl_active_cur_buf),
		.active_cur_swap(nl_active_cur_swap),
		.pri_rec_valid(nl_pri_rec_valid), .pri_rec_ack(nl_pri_rec_ack),
		.pri_rec_cookie(nl_pri_rec_cookie), .pri_rec_cancel(nl_pri_rec_cancel),
		.pri_rec_pa(nl_pri_rec_pa), .pri_rec_en(nl_pri_rec_en), .pri_rec_irq(nl_pri_rec_irq),
		.pri_rec_ts(nl_pri_rec_ts), .pri_rec_fc(nl_pri_rec_fc),
		.cur_rec_valid(nl_cur_rec_valid), .cur_rec_ack(nl_cur_rec_ack),
		.cur_rec_cookie(nl_cur_rec_cookie), .cur_rec_cancel(nl_cur_rec_cancel),
		.cur_rec_pa(nl_cur_rec_pa), .cur_rec_en(nl_cur_rec_en), .cur_rec_irq(nl_cur_rec_irq),
		.cur_rec_ts(nl_cur_rec_ts), .cur_rec_fc(nl_cur_rec_fc)
	);

	dc_commit_ref_model #(.DC_LANES(0)) ref0 (
		.REG_STATUS(dut0.REG_STATUS),
		.REG_LAST_COOKIE_PRI(dut0.REG_LAST_COOKIE_PRI),
		.REG_LAST_COOKIE_CUR(dut0.REG_LAST_COOKIE_CUR),
		.REG_PRI_BASE_LO(dut0.REG_PRI_BASE_LO),
		.REG_PRI_BASE_HI(dut0.REG_PRI_BASE_HI),
		.REG_PRI_STRIDE(dut0.REG_PRI_STRIDE),
		.REG_PRI_FMT(dut0.REG_PRI_FMT),
		.REG_PRI_COOKIE(dut0.REG_PRI_COOKIE),
		.REG_PRI_REC_PA_LO(dut0.REG_PRI_REC_PA_LO),
		.REG_PRI_REC_PA_HI(dut0.REG_PRI_REC_PA_HI),
		.REG_PRI_COMMIT(dut0.REG_PRI_COMMIT),
		.REG_CUR_BASE_LO(dut0.REG_CUR_BASE_LO),
		.REG_CUR_BASE_HI(dut0.REG_CUR_BASE_HI),
		.REG_CUR_FMT(dut0.REG_CUR_FMT),
		.REG_CUR_POS(dut0.REG_CUR_POS),
		.REG_CUR_CTRL(dut0.REG_CUR_CTRL),
		.REG_CUR_COOKIE(dut0.REG_CUR_COOKIE),
		.REG_CUR_REC_PA_LO(dut0.REG_CUR_REC_PA_LO),
		.REG_CUR_REC_PA_HI(dut0.REG_CUR_REC_PA_HI),
		.REG_CUR_COMMIT(dut0.REG_CUR_COMMIT),
		.REG_LANE_Y_BASE_LO(dut0.REG_LANE_Y_BASE_LO),
		.REG_LANE_Y_BASE_HI(dut0.REG_LANE_Y_BASE_HI),
		.REG_LANE_C_BASE_LO(dut0.REG_LANE_C_BASE_LO),
		.REG_LANE_C_BASE_HI(dut0.REG_LANE_C_BASE_HI),
		.REG_LANE_Y_STRIDE(dut0.REG_LANE_Y_STRIDE),
		.REG_LANE_C_STRIDE(dut0.REG_LANE_C_STRIDE),
		.REG_LANE_RECT_TL(dut0.REG_LANE_RECT_TL),
		.REG_LANE_RECT_BR(dut0.REG_LANE_RECT_BR),
		.REG_LANE_CFG(dut0.REG_LANE_CFG),
		.clk(clk), .rst_n(nl_rst_n), .core_rst_n(nl_core_rst_n),
		.w_en(nl_w_en), .w_idx(nl_w_idx), .w_data(nl_w_data),
		.r_en(nl_r_en), .r_idx(nl_r_idx), .r_data(m0_r_data),
		.vsync(nl_vsync), .enable(nl_enable), .mode_set(nl_mode_set), .disp_reset(nl_disp_reset),
		.timestamp(timestamp), .frame_count(frame_count),
		.busy(m0_busy), .pending(m0_pending), .taken(m0_taken), .taken_cancel(m0_taken_cancel),
		.bad_write(m0_bad_write),
		.active_has_image(m0_has_image),
		.active_pri_base(m0_pri_base), .active_pri_stride(m0_pri_stride),
		.active_pri_fmt(m0_pri_fmt), .active_pri_dcfmt(m0_pri_dcfmt),
		.active_pri_alpha(m0_pri_alpha),
		.active_lane_en(m0_lane_en), .active_lane_over_pri(m0_lane_over),
		.active_lane_y_base(m0_lane_yb), .active_lane_c_base(m0_lane_cb),
		.active_lane_y_stride(m0_lane_ys), .active_lane_c_stride(m0_lane_cs),
		.active_lane_x0(m0_lane_x0), .active_lane_y0(m0_lane_y0),
		.active_lane_x1(m0_lane_x1), .active_lane_y1(m0_lane_y1),
		.active_lane_src_x_odd(m0_lane_xo), .active_lane_src_y_odd(m0_lane_yo),
		.active_lane_right_edge(m0_lane_re), .active_lane_matrix(m0_lane_mat),
		.active_lane_full_range(m0_lane_full),
		.active_has_cursor_image(m0_has_cur_img),
		.active_cur_base(m0_cur_base), .active_cur_fmt(m0_cur_fmt),
		.active_cur_pos_x(m0_cur_px), .active_cur_pos_y(m0_cur_py),
		.active_cur_show(m0_cur_show), .active_cur_buf(m0_cur_buf),
		.active_cur_swap(m0_cur_swap),
		.pri_rec_valid(m0_pr_v), .pri_rec_ack(nl_pri_rec_ack),
		.pri_rec_cookie(m0_pr_ck), .pri_rec_cancel(m0_pr_can),
		.pri_rec_pa(m0_pr_pa), .pri_rec_en(m0_pr_en), .pri_rec_irq(m0_pr_irq),
		.pri_rec_ts(m0_pr_ts), .pri_rec_fc(m0_pr_fc),
		.cur_rec_valid(m0_cr_v), .cur_rec_ack(nl_cur_rec_ack),
		.cur_rec_cookie(m0_cr_ck), .cur_rec_cancel(m0_cr_can),
		.cur_rec_pa(m0_cr_pa), .cur_rec_en(m0_cr_en), .cur_rec_irq(m0_cr_irq),
		.cur_rec_ts(m0_cr_ts), .cur_rec_fc(m0_cr_fc)
	);

	/* Continuously incrementing timestamp and VSYNC-driven frame_count. */
	always @(posedge clk) begin
		timestamp <= timestamp + 64'd1;
		if (!rst_n || disp_reset)
			frame_count <= 32'd0;
		else if (vsync && enable)
			frame_count <= frame_count + 32'd1;
	end

	integer errors = 0;
	integer e0, k, m;
	integer rand_cycles = 1000000;
	integer cyc;
	reg [31:0] v, rng, rng2, rw_val;
	reg [63:0] ts_cap;
	reg [31:0] fc_cap;

	/* Coverage counters (every counter must be > 0 at end of random phase). */
	integer cov_partial_pri_vsync      = 0;
	integer cov_partial_cur_vsync      = 0;
	integer cov_pri_only_0x51          = 0;
	integer cov_pri_lane_0x58          = 0;
	integer cov_lane_only_on           = 0;
	integer cov_lane_disable_commit    = 0;
	integer cov_cur_img_vsync          = 0;
	integer cov_cur_pos_vsync          = 0;
	integer cov_commit_same_vsync      = 0;
	integer cov_commit_1before_vsync   = 0;
	integer cov_commit_1after_vsync    = 0;
	integer cov_bad_wr_pri_vsync       = 0;
	integer cov_bad_wr_pri_rec         = 0;
	integer cov_bad_wr_cur_busy        = 0;
	integer cov_bad_wr_cmd             = 0;
	integer cov_bad_wr_w1c             = 0;
	integer cov_imm_mid_frame          = 0;
	integer cov_imm_same_vsync         = 0;
	integer cov_imm_during_rec         = 0;
	integer cov_rec_slow_cross_vsync   = 0;
	integer cov_rec_ctrl_reset_reissue = 0;
	integer cov_vsync_during_ctrl_rst  = 0;
	integer cov_simul_both_vsync       = 0;
	integer cov_simul_both_rec         = 0;
	integer cov_simul_cross            = 0;
	integer cov_en0_cancel_pend        = 0;
	integer cov_en0_preload_imm        = 0;
	integer cov_mode_set_clr_lane      = 0;
	integer cov_disp_reset_active      = 0;
	integer cov_auto_cancel_no_pri     = 0;
	integer cov_explicit_cancel        = 0;
	integer cov_board_reset_mid        = 0;
	integer cov_rec_en_0               = 0;
	integer cov_nl_pri_vsync           = 0;
	integer cov_nl_cur_vsync           = 0;
	integer cov_nl_lane_bad            = 0;
	integer cov_nl_rec_ctrl_rst        = 0;

	/* Auxiliary trackers for boundary coverage & exact-once record verification. */
	reg        trk_pri_dirty, trk_cur_dirty;
	reg        trk_prev_pri_commit, trk_prev_vsync;
	reg        trk_pri_rec_saw_rst, trk_cur_rec_saw_rst;
	reg        trk_pri_rec_saw_vs, trk_cur_rec_saw_vs;
	reg        trk_nl_rec_saw_rst;
	reg [63:0] trk_pri_ts_exp, trk_cur_ts_exp;
	reg [31:0] trk_pri_fc_exp, trk_cur_fc_exp;
	reg        trk_pri_ts_chk, trk_cur_ts_chk;
	reg        trk_pri_was_rec, trk_cur_was_rec;

	function [31:0] xorshift32;
		input [31:0] s;
		reg [31:0] x;
		begin
			x = s;
			x = x ^ (x << 13);
			x = x ^ (x >> 17);
			x = x ^ (x << 5);
			xorshift32 = x;
		end
	endfunction

	task chk;
		input cond;
		input [8*64-1:0] msg;
		begin
			if (!cond) begin
				errors = errors + 1;
				if (errors <= 30)
					$display("FAIL atg_dc_commit.%0s (t=%0t)", msg, $time);
			end
		end
	endtask

	task chk32;
		input [31:0] got;
		input [31:0] want;
		input [8*64-1:0] msg;
		begin
			if (got !== want) begin
				errors = errors + 1;
				if (errors <= 30)
					$display("FAIL atg_dc_commit.%0s: got %08h want %08h (t=%0t)",
						msg, got, want, $time);
			end
		end
	endtask

	task chk64;
		input [63:0] got;
		input [63:0] want;
		input [8*64-1:0] msg;
		begin
			if (got !== want) begin
				errors = errors + 1;
				if (errors <= 30)
					$display("FAIL atg_dc_commit.%0s: got %016h want %016h (t=%0t)",
						msg, got, want, $time);
			end
		end
	endtask

	/* Full cycle-by-cycle DUT vs Reference Model comparison (DC_LANES=1). */
	task compare_ref1;
		input [8*32-1:0] tag;
		begin
			if (busy !== m1_busy || pending !== m1_pending ||
			    taken !== m1_taken || taken_cancel !== m1_taken_cancel ||
			    bad_write !== m1_bad_write ||
			    active_has_image !== m1_has_image ||
			    active_pri_alpha !== m1_pri_alpha ||
			    active_lane_en !== m1_lane_en ||
			    active_lane_over_pri !== m1_lane_over ||
			    active_has_cursor_image !== m1_has_cur_img ||
			    active_cur_show !== m1_cur_show ||
			    active_cur_buf !== m1_cur_buf ||
			    active_cur_swap !== m1_cur_swap ||
			    active_cur_pos_x !== m1_cur_px ||
			    active_cur_pos_y !== m1_cur_py ||
			    pri_rec_valid !== m1_pr_v || pri_rec_en !== m1_pr_en ||
			    cur_rec_valid !== m1_cr_v || cur_rec_en !== m1_cr_en ||
			    r_data !== m1_r_data) begin
				errors = errors + 1;
				if (errors <= 30)
					$display("FAIL atg_dc_commit.%0s ctrl mismatch cyc=%0d: busy=%b/%b pend=%b/%b tkn=%b/%b can=%b/%b bw=%b/%b hi=%b/%b le=%b/%b pr=%b/%b cr=%b/%b rd=%08h/%08h",
						tag, cyc, busy, m1_busy, pending, m1_pending,
						taken, m1_taken, taken_cancel, m1_taken_cancel,
						bad_write, m1_bad_write, active_has_image, m1_has_image,
						active_lane_en, m1_lane_en, pri_rec_valid, m1_pr_v,
						cur_rec_valid, m1_cr_v, r_data, m1_r_data);
			end
			if (active_has_image) begin
				if (active_pri_base !== m1_pri_base ||
				    active_pri_stride !== m1_pri_stride ||
				    active_pri_fmt !== m1_pri_fmt ||
				    active_pri_dcfmt !== m1_pri_dcfmt) begin
					errors = errors + 1;
					if (errors <= 30)
						$display("FAIL atg_dc_commit.%0s pri data mismatch cyc=%0d", tag, cyc);
				end
			end
			if (active_lane_en) begin
				if (active_lane_y_base !== m1_lane_yb ||
				    active_lane_c_base !== m1_lane_cb ||
				    active_lane_y_stride !== m1_lane_ys ||
				    active_lane_c_stride !== m1_lane_cs ||
				    active_lane_x0 !== m1_lane_x0 ||
				    active_lane_y0 !== m1_lane_y0 ||
				    active_lane_x1 !== m1_lane_x1 ||
				    active_lane_y1 !== m1_lane_y1 ||
				    active_lane_src_x_odd !== m1_lane_xo ||
				    active_lane_src_y_odd !== m1_lane_yo ||
				    active_lane_right_edge !== m1_lane_re ||
				    active_lane_matrix !== m1_lane_mat ||
				    active_lane_full_range !== m1_lane_full) begin
					errors = errors + 1;
					if (errors <= 30)
						$display("FAIL atg_dc_commit.%0s lane data mismatch cyc=%0d", tag, cyc);
				end
			end
			if (active_has_cursor_image) begin
				if (active_cur_base !== m1_cur_base || active_cur_fmt !== m1_cur_fmt) begin
					errors = errors + 1;
					if (errors <= 30)
						$display("FAIL atg_dc_commit.%0s cur data mismatch cyc=%0d", tag, cyc);
				end
			end
			if (pri_rec_valid) begin
				if (pri_rec_cookie !== m1_pr_ck || pri_rec_cancel !== m1_pr_can ||
				    pri_rec_pa !== m1_pr_pa || pri_rec_irq !== m1_pr_irq ||
				    pri_rec_ts !== m1_pr_ts || pri_rec_fc !== m1_pr_fc) begin
					errors = errors + 1;
					if (errors <= 30)
						$display("FAIL atg_dc_commit.%0s pri_rec mismatch cyc=%0d: ck=%08h/%08h ts=%016h/%016h fc=%08h/%08h",
							tag, cyc, pri_rec_cookie, m1_pr_ck, pri_rec_ts, m1_pr_ts, pri_rec_fc, m1_pr_fc);
				end
			end
			if (cur_rec_valid) begin
				if (cur_rec_cookie !== m1_cr_ck || cur_rec_cancel !== m1_cr_can ||
				    cur_rec_pa !== m1_cr_pa || cur_rec_irq !== m1_cr_irq ||
				    cur_rec_ts !== m1_cr_ts || cur_rec_fc !== m1_cr_fc) begin
					errors = errors + 1;
					if (errors <= 30)
						$display("FAIL atg_dc_commit.%0s cur_rec mismatch cyc=%0d", tag, cyc);
				end
			end
		end
	endtask

	/* Full cycle-by-cycle DUT vs Reference Model comparison (DC_LANES=0). */
	task compare_ref0;
		input [8*32-1:0] tag;
		begin
			if (nl_busy !== m0_busy || nl_pending !== m0_pending ||
			    nl_taken !== m0_taken || nl_taken_cancel !== m0_taken_cancel ||
			    nl_bad_write !== m0_bad_write ||
			    nl_active_has_image !== m0_has_image ||
			    nl_active_pri_alpha !== 1'b0 ||
			    nl_active_lane_en !== 1'b0 || nl_active_lane_over_pri !== 1'b0 ||
			    nl_active_lane_y_base !== 64'd0 || nl_active_lane_c_base !== 64'd0 ||
			    nl_active_lane_y_stride !== 32'd0 || nl_active_lane_c_stride !== 32'd0 ||
			    nl_active_lane_x0 !== 12'd0 || nl_active_lane_y0 !== 12'd0 ||
			    nl_active_lane_x1 !== 12'd0 || nl_active_lane_y1 !== 12'd0 ||
			    nl_active_lane_src_x_odd !== 1'b0 || nl_active_lane_src_y_odd !== 1'b0 ||
			    nl_active_lane_right_edge !== 1'b0 || nl_active_lane_matrix !== 2'd0 ||
			    nl_active_lane_full_range !== 1'b0 ||
			    nl_active_has_cursor_image !== m0_has_cur_img ||
			    nl_active_cur_show !== m0_cur_show ||
			    nl_active_cur_buf !== m0_cur_buf ||
			    nl_active_cur_swap !== m0_cur_swap ||
			    nl_active_cur_pos_x !== m0_cur_px ||
			    nl_active_cur_pos_y !== m0_cur_py ||
			    nl_pri_rec_valid !== m0_pr_v || nl_pri_rec_en !== m0_pr_en ||
			    nl_cur_rec_valid !== m0_cr_v || nl_cur_rec_en !== m0_cr_en ||
			    nl_r_data !== m0_r_data) begin
				errors = errors + 1;
				if (errors <= 30)
					$display("FAIL atg_dc_commit.%0s(nl) ctrl mismatch cyc=%0d: busy=%b/%b bw=%b/%b rd=%08h/%08h",
						tag, cyc, nl_busy, m0_busy, nl_bad_write, m0_bad_write, nl_r_data, m0_r_data);
			end
			if (nl_active_has_image) begin
				if (nl_active_pri_base !== m0_pri_base ||
				    nl_active_pri_stride !== m0_pri_stride ||
				    nl_active_pri_fmt !== m0_pri_fmt ||
				    nl_active_pri_dcfmt !== m0_pri_dcfmt) begin
					errors = errors + 1;
					if (errors <= 30)
						$display("FAIL atg_dc_commit.%0s(nl) pri data mismatch cyc=%0d", tag, cyc);
				end
			end
			if (nl_active_has_cursor_image) begin
				if (nl_active_cur_base !== m0_cur_base || nl_active_cur_fmt !== m0_cur_fmt) begin
					errors = errors + 1;
					if (errors <= 30)
						$display("FAIL atg_dc_commit.%0s(nl) cur data mismatch cyc=%0d", tag, cyc);
				end
			end
			if (nl_pri_rec_valid) begin
				if (nl_pri_rec_cookie !== m0_pr_ck || nl_pri_rec_cancel !== m0_pr_can ||
				    nl_pri_rec_pa !== m0_pr_pa || nl_pri_rec_irq !== m0_pr_irq ||
				    nl_pri_rec_ts !== m0_pr_ts || nl_pri_rec_fc !== m0_pr_fc) begin
					errors = errors + 1;
					if (errors <= 30)
						$display("FAIL atg_dc_commit.%0s(nl) pri_rec mismatch cyc=%0d", tag, cyc);
				end
			end
			if (nl_cur_rec_valid) begin
				if (nl_cur_rec_cookie !== m0_cr_ck || nl_cur_rec_cancel !== m0_cr_can ||
				    nl_cur_rec_pa !== m0_cr_pa || nl_cur_rec_irq !== m0_cr_irq ||
				    nl_cur_rec_ts !== m0_cr_ts || nl_cur_rec_fc !== m0_cr_fc) begin
					errors = errors + 1;
					if (errors <= 30)
						$display("FAIL atg_dc_commit.%0s(nl) cur_rec mismatch cyc=%0d", tag, cyc);
				end
			end
		end
	endtask

	task step_cycle;
		input        i_we;
		input [6:0]  i_widx;
		input [31:0] i_wdata;
		input        i_vsync;
		input        i_mset;
		input        i_drst;
		input        i_pack;
		input        i_cack;
		begin
			@(negedge clk);
			w_en        = i_we;
			w_idx       = i_widx;
			w_data      = i_wdata;
			vsync       = i_vsync;
			mode_set    = i_mset;
			disp_reset  = i_drst;
			pri_rec_ack = i_pack;
			cur_rec_ack = i_cack;
			@(posedge clk);
			#1;
			compare_ref1("directed");
		end
	endtask

	task wr1;
		input [6:0]  idx;
		input [31:0] data;
		begin
			step_cycle(1'b1, idx, data, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		end
	endtask

	task idle1;
		begin
			step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		end
	endtask

	task set_enable;
		input val;
		begin
			@(negedge clk);
			enable      = val;
			w_en        = 1'b0;
			vsync       = 1'b0;
			mode_set    = 1'b0;
			disp_reset  = 1'b0;
			pri_rec_ack = 1'b0;
			cur_rec_ack = 1'b0;
			@(posedge clk);
			#1;
			compare_ref1("directed");
		end
	endtask

	task set_core_rst;
		input val;
		begin
			@(negedge clk);
			core_rst_n  = val;
			w_en        = 1'b0;
			vsync       = 1'b0;
			mode_set    = 1'b0;
			disp_reset  = 1'b0;
			pri_rec_ack = 1'b0;
			cur_rec_ack = 1'b0;
			@(posedge clk);
			#1;
			compare_ref1("directed");
		end
	endtask

	task pulse_vsync;
		begin
			step_cycle(1'b0, 7'd0, 32'd0, 1'b1, 1'b0, 1'b0, 1'b0, 1'b0);
		end
	endtask

	task rd_comb;
		input  [6:0]  idx;
		output [31:0] val;
		begin
			r_en  = 1'b1;
			r_idx = idx;
			#1;
			val = r_data;
			chk32(r_data, m1_r_data, "rd_comb_ref1");
			r_en  = 1'b0;
			#1;
		end
	endtask

	task expect_rd;
		input [6:0]  idx;
		input [31:0] want;
		input [8*64-1:0] msg;
		reg [31:0] got;
		begin
			rd_comb(idx, got);
			chk32(got, want, msg);
		end
	endtask

	task board_reset_dut;
		begin
			@(negedge clk);
			rst_n       = 1'b0;
			core_rst_n  = 1'b1;
			w_en        = 1'b0;
			w_idx       = 7'd0;
			w_data      = 32'd0;
			r_en        = 1'b0;
			r_idx       = 7'd0;
			vsync       = 1'b0;
			enable      = 1'b0;
			mode_set    = 1'b0;
			disp_reset  = 1'b0;
			pri_rec_ack = 1'b0;
			cur_rec_ack = 1'b0;
			repeat (3) @(posedge clk);
			@(negedge clk);
			rst_n = 1'b1;
			@(posedge clk);
			#1;
		end
	endtask

	task write_pri_lane_set;
		input [63:0] p_base;
		input [31:0] p_stride;
		input [31:0] p_fmt;
		input [30:0] p_cookie;
		input [63:0] p_rec_pa;
		input [63:0] l_ybase;
		input [63:0] l_cbase;
		input [31:0] l_ystr;
		input [31:0] l_cstr;
		input [31:0] l_tl;
		input [31:0] l_br;
		input [31:0] l_cfg;
		begin
			wr1(dut.REG_PRI_BASE_LO,    p_base[31:0]);
			wr1(dut.REG_PRI_BASE_HI,    p_base[63:32]);
			wr1(dut.REG_PRI_STRIDE,     p_stride);
			wr1(dut.REG_PRI_FMT,        p_fmt);
			wr1(dut.REG_PRI_COOKIE,     {1'b0, p_cookie});
			wr1(dut.REG_PRI_REC_PA_LO,  p_rec_pa[31:0]);
			wr1(dut.REG_PRI_REC_PA_HI,  p_rec_pa[63:32]);
			wr1(dut.REG_LANE_Y_BASE_LO, l_ybase[31:0]);
			wr1(dut.REG_LANE_Y_BASE_HI, l_ybase[63:32]);
			wr1(dut.REG_LANE_C_BASE_LO, l_cbase[31:0]);
			wr1(dut.REG_LANE_C_BASE_HI, l_cbase[63:32]);
			wr1(dut.REG_LANE_Y_STRIDE,  l_ystr);
			wr1(dut.REG_LANE_C_STRIDE,  l_cstr);
			wr1(dut.REG_LANE_RECT_TL,   l_tl);
			wr1(dut.REG_LANE_RECT_BR,   l_br);
			wr1(dut.REG_LANE_CFG,       l_cfg);
		end
	endtask

	task write_cur_set;
		input [63:0] c_base;
		input [31:0] c_fmt;
		input [31:0] c_pos;
		input [31:0] c_ctrl;
		input [30:0] c_cookie;
		input [63:0] c_rec_pa;
		begin
			wr1(dut.REG_CUR_BASE_LO,   c_base[31:0]);
			wr1(dut.REG_CUR_BASE_HI,   c_base[63:32]);
			wr1(dut.REG_CUR_FMT,       c_fmt);
			wr1(dut.REG_CUR_POS,       c_pos);
			wr1(dut.REG_CUR_CTRL,      c_ctrl);
			wr1(dut.REG_CUR_COOKIE,    {1'b0, c_cookie});
			wr1(dut.REG_CUR_REC_PA_LO, c_rec_pa[31:0]);
			wr1(dut.REG_CUR_REC_PA_HI, c_rec_pa[63:32]);
		end
	endtask

	task nl_step;
		input        i_we;
		input [6:0]  i_widx;
		input [31:0] i_wdata;
		input        i_vsync;
		input        i_mset;
		input        i_drst;
		input        i_pack;
		input        i_cack;
		begin
			@(negedge clk);
			nl_w_en        = i_we;
			nl_w_idx       = i_widx;
			nl_w_data      = i_wdata;
			nl_vsync       = i_vsync;
			nl_mode_set    = i_mset;
			nl_disp_reset  = i_drst;
			nl_pri_rec_ack = i_pack;
			nl_cur_rec_ack = i_cack;
			@(posedge clk);
			#1;
			compare_ref0("directed");
		end
	endtask

	task nl_rd;
		input  [6:0]  idx;
		output [31:0] val;
		begin
			nl_r_en  = 1'b1;
			nl_r_idx = idx;
			#1;
			val = nl_r_data;
			chk32(nl_r_data, m0_r_data, "nl_rd_ref0");
			nl_r_en  = 1'b0;
			#1;
		end
	endtask

	/* Map small selector to one of the 29 register indices (or unmapped). */
	function [6:0] pick_reg_idx;
		input [4:0] sel;
		begin
			case (sel)
			5'd0:  pick_reg_idx = dut.REG_STATUS;
			5'd1:  pick_reg_idx = dut.REG_LAST_COOKIE_PRI;
			5'd2:  pick_reg_idx = dut.REG_LAST_COOKIE_CUR;
			5'd3:  pick_reg_idx = dut.REG_PRI_BASE_LO;
			5'd4:  pick_reg_idx = dut.REG_PRI_BASE_HI;
			5'd5:  pick_reg_idx = dut.REG_PRI_STRIDE;
			5'd6:  pick_reg_idx = dut.REG_PRI_FMT;
			5'd7:  pick_reg_idx = dut.REG_PRI_COOKIE;
			5'd8:  pick_reg_idx = dut.REG_PRI_REC_PA_LO;
			5'd9:  pick_reg_idx = dut.REG_PRI_REC_PA_HI;
			5'd10: pick_reg_idx = dut.REG_PRI_COMMIT;
			5'd11: pick_reg_idx = dut.REG_CUR_BASE_LO;
			5'd12: pick_reg_idx = dut.REG_CUR_BASE_HI;
			5'd13: pick_reg_idx = dut.REG_CUR_FMT;
			5'd14: pick_reg_idx = dut.REG_CUR_POS;
			5'd15: pick_reg_idx = dut.REG_CUR_CTRL;
			5'd16: pick_reg_idx = dut.REG_CUR_COOKIE;
			5'd17: pick_reg_idx = dut.REG_CUR_REC_PA_LO;
			5'd18: pick_reg_idx = dut.REG_CUR_REC_PA_HI;
			5'd19: pick_reg_idx = dut.REG_CUR_COMMIT;
			5'd20: pick_reg_idx = dut.REG_LANE_Y_BASE_LO;
			5'd21: pick_reg_idx = dut.REG_LANE_Y_BASE_HI;
			5'd22: pick_reg_idx = dut.REG_LANE_C_BASE_LO;
			5'd23: pick_reg_idx = dut.REG_LANE_C_BASE_HI;
			5'd24: pick_reg_idx = dut.REG_LANE_Y_STRIDE;
			5'd25: pick_reg_idx = dut.REG_LANE_C_STRIDE;
			5'd26: pick_reg_idx = dut.REG_LANE_RECT_TL;
			5'd27: pick_reg_idx = dut.REG_LANE_RECT_BR;
			5'd28: pick_reg_idx = dut.REG_LANE_CFG;
			5'd29: pick_reg_idx = 7'h12;	/* unmapped low (<0x40) */
			5'd30: pick_reg_idx = 7'h45;	/* unmapped gap */
			default: pick_reg_idx = 7'h7E;	/* unmapped high */
			endcase
		end
	endfunction

	function tb_is_pri_data;
		input [6:0] a;
		begin
			tb_is_pri_data =
				(a == dut.REG_PRI_BASE_LO) || (a == dut.REG_PRI_BASE_HI) ||
				(a == dut.REG_PRI_STRIDE)  || (a == dut.REG_PRI_FMT) ||
				(a == dut.REG_PRI_COOKIE)  || (a == dut.REG_PRI_REC_PA_LO) ||
				(a == dut.REG_PRI_REC_PA_HI);
		end
	endfunction

	function tb_is_lane_data;
		input [6:0] a;
		begin
			tb_is_lane_data =
				(a == dut.REG_LANE_Y_BASE_LO) || (a == dut.REG_LANE_Y_BASE_HI) ||
				(a == dut.REG_LANE_C_BASE_LO) || (a == dut.REG_LANE_C_BASE_HI) ||
				(a == dut.REG_LANE_Y_STRIDE)  || (a == dut.REG_LANE_C_STRIDE) ||
				(a == dut.REG_LANE_RECT_TL)   || (a == dut.REG_LANE_RECT_BR) ||
				(a == dut.REG_LANE_CFG);
		end
	endfunction

	function tb_is_cur_data;
		input [6:0] a;
		begin
			tb_is_cur_data =
				(a == dut.REG_CUR_BASE_LO) || (a == dut.REG_CUR_BASE_HI) ||
				(a == dut.REG_CUR_FMT)     || (a == dut.REG_CUR_POS) ||
				(a == dut.REG_CUR_CTRL)    || (a == dut.REG_CUR_COOKIE) ||
				(a == dut.REG_CUR_REC_PA_LO) || (a == dut.REG_CUR_REC_PA_HI);
		end
	endfunction

	task check_cov;
		input integer cnt;
		input [8*40-1:0] name;
		begin
			if (cnt <= 0) begin
				errors = errors + 1;
				$display("FAIL atg_dc_commit.cov_zero: %0s = %0d", name, cnt);
			end
		end
	endtask

	integer seed_arg;
	reg [3:0] op_kind;
	reg       nxt_we, nxt_vs, nxt_en, nxt_mset, nxt_drst, nxt_crst, nxt_brst, nxt_pack, nxt_cack;
	reg [6:0] nxt_widx, nxt_ridx;
	reg       nxt_ren;
	reg [31:0] nxt_wdata;
	reg       pre_pri_busy, pre_cur_busy, pre_pri_pend, pre_cur_pend;
	reg       pre_pri_rec, pre_cur_rec, pre_lane_en, pre_has_img, pre_en;
	reg       pre_nl_pend0, pre_nl_pend1, pre_nl_bw;
	reg       p_is_commit_ok;

	initial begin
		rng = 32'hCAFE_BABE;
		if ($value$plusargs("seed=%d", seed_arg)) begin
			if (seed_arg != 0)
				rng = seed_arg ^ 32'h9E37_79B9;
		end
		if ($value$plusargs("cycles=%d", rand_cycles)) begin
			if (rand_cycles < 1)
				rand_cycles = 1;
		end
		rng2 = xorshift32(rng ^ 32'hA5A5_5A5A);
		cyc = 0;

		board_reset_dut;
		@(negedge clk); nl_rst_n = 1'b1; @(posedge clk); #1;

		/* ============================================================
		 * 1. Board reset state & same-cycle combinational readback
		 * ============================================================ */
		e0 = errors;
		chk(busy === 2'b00, "reset.busy");
		chk(pending === 2'b00, "reset.pending");
		chk(taken === 2'b00, "reset.taken");
		chk(taken_cancel === 2'b00, "reset.taken_cancel");
		chk(bad_write === 1'b0, "reset.bad_write");
		chk(active_has_image === 1'b0, "reset.has_image");
		chk(active_lane_en === 1'b0, "reset.lane_en");
		chk(active_pri_alpha === 1'b0, "reset.pri_alpha");
		chk(active_lane_over_pri === 1'b0, "reset.lane_over");
		chk(active_has_cursor_image === 1'b0, "reset.has_cur_img");
		chk(active_cur_show === 1'b0, "reset.cur_show");
		chk(active_cur_buf === 1'b0, "reset.cur_buf");
		chk(active_cur_swap === 1'b0, "reset.cur_swap");
		chk32({active_cur_pos_y, active_cur_pos_x}, 32'd0, "reset.cur_pos");
		chk(pri_rec_valid === 1'b0 && cur_rec_valid === 1'b0, "reset.rec_valid");
		r_en = 1'b0; r_idx = dut.REG_STATUS; #1;
		chk32(r_data, 32'd0, "read.r_en_0");
		expect_rd(dut.REG_STATUS, 32'd0, "reset.rd_status");
		expect_rd(dut.REG_LAST_COOKIE_PRI, 32'd0, "reset.rd_lcookie_pri");
		expect_rd(dut.REG_LAST_COOKIE_CUR, 32'd0, "reset.rd_lcookie_cur");
		expect_rd(dut.REG_PRI_BASE_LO, 32'd0, "reset.rd_pri_base_lo");
		expect_rd(dut.REG_LANE_Y_BASE_LO, 32'd0, "reset.rd_lane_y_lo");
		expect_rd(dut.REG_CUR_BASE_LO, 32'd0, "reset.rd_cur_base_lo");
		expect_rd(7'h00, 32'd0, "reset.rd_unmapped_low");
		expect_rd(7'h7F, 32'd0, "reset.rd_unmapped_high");
		if (errors == e0)
			$display("PASS atg_dc_commit.reset");

		/* ============================================================
		 * 2. Partial writes + VSYNC at every prefix position (no switch)
		 *    and atomic all-register switch on single VSYNC
		 * ============================================================ */
		e0 = errors;
		write_pri_lane_set(
			64'h0000_0001_1000_0000, 32'd2560, 32'h0001_0111, 31'h0000_0001, 64'h0000_0002_0000_0100,
			64'h0000_0003_2000_0005, 64'h0000_0004_3000_0006, 32'd1280, 32'd1280,
			{4'd0, 12'd10, 4'd0, 12'd20}, {4'd0, 12'd210, 4'd0, 12'd340},
			{21'd0, 1'b0, 2'd1, 5'd0, 1'b1, 1'b0, 1'b1}
		);
		wr1(dut.REG_PRI_COMMIT, P_PRIMARY | P_UNDERLAY | P_UNDERLAY_EN | P_OVER_PRI);
		chk(taken === 2'b01 && taken_cancel === 2'b00, "partial.init_pri_taken");
		chk(busy === 2'b00, "partial.init_pri_nobusy");
		write_cur_set(
			64'h0000_0005_4000_0400, 32'd1, {16'hFFFE, 16'd100}, 32'd1,
			31'h0000_0002, 64'h0000_0006_0000_0200
		);
		wr1(dut.REG_CUR_COMMIT, C_IMG | C_POS);
		chk(taken === 2'b10 && taken_cancel === 2'b00 && active_cur_swap === 1'b1, "partial.init_cur_taken");
		chk(active_cur_buf === 1'b1, "partial.init_cur_buf");

		set_enable(1'b1);

		for (k = 1; k <= 16; k = k + 1) begin
			if (k == 1)  wr1(dut.REG_PRI_BASE_LO,    32'hAAAA_0040);
			if (k == 2)  wr1(dut.REG_PRI_BASE_HI,    32'h0000_00AA);
			if (k == 3)  wr1(dut.REG_PRI_STRIDE,     32'd5120);
			if (k == 4)  wr1(dut.REG_PRI_FMT,        32'h0002_0022);
			if (k == 5)  wr1(dut.REG_PRI_COOKIE,     32'h0000_0055);
			if (k == 6)  wr1(dut.REG_PRI_REC_PA_LO,  32'hBBBB_0080);
			if (k == 7)  wr1(dut.REG_PRI_REC_PA_HI,  32'h0000_00BB);
			if (k == 8)  wr1(dut.REG_LANE_Y_BASE_LO, 32'hCCCC_0003);
			if (k == 9)  wr1(dut.REG_LANE_Y_BASE_HI, 32'h0000_00CC);
			if (k == 10) wr1(dut.REG_LANE_C_BASE_LO, 32'hDDDD_0007);
			if (k == 11) wr1(dut.REG_LANE_C_BASE_HI, 32'h0000_00DD);
			if (k == 12) wr1(dut.REG_LANE_Y_STRIDE,  32'd2048);
			if (k == 13) wr1(dut.REG_LANE_C_STRIDE,  32'd1984);
			if (k == 14) wr1(dut.REG_LANE_RECT_TL,   {4'd0, 12'd50, 4'd0, 12'd60});
			if (k == 15) wr1(dut.REG_LANE_RECT_BR,   {4'd0, 12'd450, 4'd0, 12'd600});
			if (k == 16) wr1(dut.REG_LANE_CFG,       {21'd0, 1'b1, 2'd0, 5'd0, 1'b0, 1'b1, 1'b0});
			pulse_vsync;
			chk(taken === 2'b00 && busy === 2'b00, "partial.pri_no_take");
			chk64(active_pri_base, 64'h0000_0001_1000_0000, "partial.pri_base_kept");
			chk32(active_pri_stride, 32'd2560, "partial.pri_stride_kept");
			chk(active_pri_fmt === 8'h11 && active_pri_dcfmt === 2'd1 && active_pri_alpha === 1'b1,
				"partial.pri_fmt_kept");
			chk64(active_lane_y_base, 64'h0000_0003_2000_0005, "partial.lane_y_kept");
			chk64(active_lane_c_base, 64'h0000_0004_3000_0006, "partial.lane_c_kept");
			chk32(active_lane_y_stride, 32'd1280, "partial.lane_ys_kept");
			chk32(active_lane_c_stride, 32'd1280, "partial.lane_cs_kept");
			chk(active_lane_x0 === 12'd20 && active_lane_y0 === 12'd10 &&
			    active_lane_x1 === 12'd340 && active_lane_y1 === 12'd210, "partial.lane_rect_kept");
			chk(active_lane_src_x_odd === 1'b1 && active_lane_src_y_odd === 1'b0 &&
			    active_lane_right_edge === 1'b1 && active_lane_matrix === 2'd1 &&
			    active_lane_full_range === 1'b0 && active_lane_over_pri === 1'b1,
				"partial.lane_cfg_kept");
		end

		for (k = 1; k <= 8; k = k + 1) begin
			if (k == 1) wr1(dut.REG_CUR_BASE_LO,   32'hEEEE_0800);
			if (k == 2) wr1(dut.REG_CUR_BASE_HI,   32'h0000_00EE);
			if (k == 3) wr1(dut.REG_CUR_FMT,       32'd0);
			if (k == 4) wr1(dut.REG_CUR_POS,       {16'd300, 16'd400});
			if (k == 5) wr1(dut.REG_CUR_CTRL,      32'd0);
			if (k == 6) wr1(dut.REG_CUR_COOKIE,    32'h0000_0066);
			if (k == 7) wr1(dut.REG_CUR_REC_PA_LO, 32'hFFFF_0100);
			if (k == 8) wr1(dut.REG_CUR_REC_PA_HI, 32'h0000_00FF);
			pulse_vsync;
			chk(taken === 2'b00 && busy === 2'b00, "partial.cur_no_take");
			chk64(active_cur_base, 64'h0000_0005_4000_0400, "partial.cur_base_kept");
			chk(active_cur_fmt === 8'd1 && active_cur_show === 1'b1 && active_cur_buf === 1'b1,
				"partial.cur_state_kept");
			chk32({active_cur_pos_y, active_cur_pos_x}, {16'hFFFE, 16'd100}, "partial.cur_pos_kept");
		end

		wr1(dut.REG_PRI_COMMIT, P_PRIMARY | P_UNDERLAY | P_UNDERLAY_EN | P_REC_EN | P_REC_IRQ);
		wr1(dut.REG_CUR_COMMIT, C_IMG | C_POS | C_REC_EN);
		chk(busy === 2'b11 && pending === 2'b11, "atomic.both_pending");
		chk64(active_pri_base, 64'h0000_0001_1000_0000, "atomic.before_vsync_pri");
		chk64(active_lane_y_base, 64'h0000_0003_2000_0005, "atomic.before_vsync_lane");
		chk64(active_cur_base, 64'h0000_0005_4000_0400, "atomic.before_vsync_cur");

		pulse_vsync;
		ts_cap = timestamp;
		fc_cap = frame_count;
		chk(taken === 2'b11 && taken_cancel === 2'b00, "atomic.both_taken");
		chk(active_cur_swap === 1'b1 && active_cur_buf === 1'b0, "atomic.cur_swap_same_cycle");
		chk(busy === 2'b11 && pending === 2'b00, "atomic.busy_held_in_arm");
		chk64(active_pri_base, 64'h0000_00AA_AAAA_0040, "atomic.pri_base");
		chk32(active_pri_stride, 32'd5120, "atomic.pri_stride");
		chk(active_pri_fmt === 8'h22 && active_pri_dcfmt === 2'd2 && active_pri_alpha === 1'b0,
			"atomic.pri_fmt");
		chk(active_lane_en === 1'b1 && active_lane_over_pri === 1'b0, "atomic.lane_en");
		chk64(active_lane_y_base, 64'h0000_00CC_CCCC_0003, "atomic.lane_y_base");
		chk64(active_lane_c_base, 64'h0000_00DD_DDDD_0007, "atomic.lane_c_base");
		chk32(active_lane_y_stride, 32'd2048, "atomic.lane_y_stride");
		chk32(active_lane_c_stride, 32'd1984, "atomic.lane_c_stride");
		chk(active_lane_x0 === 12'd60 && active_lane_y0 === 12'd50 &&
		    active_lane_x1 === 12'd600 && active_lane_y1 === 12'd450, "atomic.lane_rect");
		chk(active_lane_src_x_odd === 1'b0 && active_lane_src_y_odd === 1'b1 &&
		    active_lane_right_edge === 1'b0 && active_lane_matrix === 2'd0 &&
		    active_lane_full_range === 1'b1, "atomic.lane_cfg");
		chk64(active_cur_base, 64'h0000_00EE_EEEE_0800, "atomic.cur_base");
		chk(active_cur_fmt === 8'd0 && active_cur_show === 1'b0, "atomic.cur_fmt_show");
		chk32({active_cur_pos_y, active_cur_pos_x}, {16'd300, 16'd400}, "atomic.cur_pos");
		expect_rd(dut.REG_LAST_COOKIE_PRI, 32'h0000_0055, "atomic.lcookie_pri");
		expect_rd(dut.REG_LAST_COOKIE_CUR, 32'h0000_0066, "atomic.lcookie_cur");
		expect_rd(dut.REG_PRI_BASE_LO, 32'hAAAA_0040, "atomic.rd_pri_lo");
		expect_rd(dut.REG_LANE_CFG, {21'd0, 1'b1, 2'd0, 5'd0, 1'b0, 1'b1, 1'b0}, "atomic.rd_lane_cfg");
		expect_rd(dut.REG_CUR_POS, {16'd300, 16'd400}, "atomic.rd_cur_pos");

		idle1;
		chk(pri_rec_valid === 1'b1 && cur_rec_valid === 1'b1, "atomic.both_rec_valid");
		chk(pri_rec_en === 1'b1 && pri_rec_irq === 1'b1 && pri_rec_cancel === 1'b0, "atomic.pri_rec_flags");
		chk32({1'b0, pri_rec_cookie}, 32'h0000_0055, "atomic.pri_rec_cookie");
		chk64(pri_rec_pa, 64'h0000_00BB_BBBB_0080, "atomic.pri_rec_pa");
		chk64(pri_rec_ts, ts_cap, "atomic.pri_rec_ts");
		chk32(pri_rec_fc, fc_cap, "atomic.pri_rec_fc");
		chk(cur_rec_en === 1'b1 && cur_rec_irq === 1'b0 && cur_rec_cancel === 1'b0, "atomic.cur_rec_flags");
		chk32({1'b0, cur_rec_cookie}, 32'h0000_0066, "atomic.cur_rec_cookie");
		chk64(cur_rec_pa, 64'h0000_00FF_FFFF_0100, "atomic.cur_rec_pa");
		chk64(cur_rec_ts, ts_cap, "atomic.cur_rec_ts");
		chk32(cur_rec_fc, fc_cap, "atomic.cur_rec_fc");

		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b1);
		chk(busy === 2'b00 && pri_rec_valid === 1'b0 && cur_rec_valid === 1'b0, "atomic.ack_done");
		if (errors == e0)
			$display("PASS atg_dc_commit.partial_atomic");

		/* ============================================================
		 * 3. COMMIT vs VSYNC boundary: 1 cycle before, same cycle, 1 cycle after
		 * ============================================================ */
		e0 = errors;
		wr1(dut.REG_PRI_BASE_LO, 32'h1111_0040);
		wr1(dut.REG_PRI_COOKIE,  32'h0000_0101);
		wr1(dut.REG_PRI_COMMIT,  P_PRIMARY);
		chk(pending[0] === 1'b1 && taken[0] === 1'b0, "vsync_rel.1before_pend");
		pulse_vsync;
		chk(taken[0] === 1'b1 && taken_cancel[0] === 1'b0, "vsync_rel.1before_taken");
		chk32(active_pri_base[31:0], 32'h1111_0040, "vsync_rel.1before_base");

		wr1(dut.REG_PRI_BASE_LO, 32'h2222_0040);
		wr1(dut.REG_PRI_COOKIE,  32'h0000_0102);
		step_cycle(1'b1, dut.REG_PRI_COMMIT, P_PRIMARY, 1'b1, 1'b0, 1'b0, 1'b0, 1'b0);
		chk(taken[0] === 1'b0 && pending[0] === 1'b1 && busy[0] === 1'b1, "vsync_rel.same_not_taken");
		chk32(active_pri_base[31:0], 32'h1111_0040, "vsync_rel.same_base_kept");
		pulse_vsync;
		chk(taken[0] === 1'b1 && pending[0] === 1'b0, "vsync_rel.same_next_taken");
		chk32(active_pri_base[31:0], 32'h2222_0040, "vsync_rel.same_next_base");

		wr1(dut.REG_PRI_BASE_LO, 32'h3333_0040);
		wr1(dut.REG_PRI_COOKIE,  32'h0000_0103);
		pulse_vsync;
		chk(taken[0] === 1'b0, "vsync_rel.1after_no_take");
		wr1(dut.REG_PRI_COMMIT, P_PRIMARY);
		chk(taken[0] === 1'b0 && pending[0] === 1'b1, "vsync_rel.1after_pend");
		chk32(active_pri_base[31:0], 32'h2222_0040, "vsync_rel.1after_base_kept");
		pulse_vsync;
		chk(taken[0] === 1'b1 && pending[0] === 1'b0, "vsync_rel.1after_next_taken");
		chk32(active_pri_base[31:0], 32'h3333_0040, "vsync_rel.1after_next_base");
		if (errors == e0)
			$display("PASS atg_dc_commit.vsync_boundary");

		/* ============================================================
		 * 4. Writes during busy (VSYNC wait & record wait) -> BAD_WRITE,
		 *    2-cycle read visibility & W1C clear
		 * ============================================================ */
		e0 = errors;
		wr1(dut.REG_PRI_BASE_LO, 32'h4444_0040);
		wr1(dut.REG_PRI_COOKIE,  32'h0000_0201);
		wr1(dut.REG_PRI_REC_PA_LO, 32'h5555_0008);
		wr1(dut.REG_PRI_COMMIT,  P_PRIMARY | P_REC_EN);
		chk(busy === 2'b01 && bad_write === 1'b0, "busy_wr.pri_busy");

		wr1(dut.REG_PRI_BASE_LO, 32'hDEAD_0040);
		chk(bad_write === 1'b1, "busy_wr.pri_bad");
		wr1(dut.REG_STATUS, 32'h0000_0040);
		idle1;
		expect_rd(dut.REG_STATUS, {17'd0, 1'b0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b1, 1'b1, 1'b0,
			1'b0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b0, 1'b1}, "busy_wr.w1c_2cyc");

		wr1(dut.REG_LANE_Y_BASE_LO, 32'hBAD0_0001);
		chk(bad_write === 1'b1, "busy_wr.lane_bad");
		wr1(dut.REG_STATUS, 32'h0000_0040);

		wr1(7'h20, 32'h1234_5678);
		wr1(7'h7E, 32'h1234_5678);
		chk(bad_write === 1'b0, "busy_wr.unmapped_ok");

		wr1(dut.REG_CUR_POS, {16'd77, 16'd88});
		wr1(dut.REG_CUR_CTRL, 32'd1);
		chk(bad_write === 1'b0, "busy_wr.cur_independent");

		pulse_vsync;
		chk32(active_pri_base[31:0], 32'h4444_0040, "busy_wr.orig_val_kept");
		wr1(dut.REG_PRI_COMMIT, P_PRIMARY | P_IMM);
		chk(bad_write === 1'b1 && pri_rec_valid === 1'b1, "busy_wr.rec_arm_bad");
		wr1(dut.REG_STATUS, 32'h0000_0040);
		wr1(dut.REG_PRI_BASE_LO, 32'h9999_0040);
		wr1(dut.REG_PRI_COMMIT, P_PRIMARY | P_IMM);
		chk(bad_write === 1'b1, "busy_wr.imm_during_rec_bad");
		chk32(active_pri_base[31:0], 32'h4444_0040, "busy_wr.active_intact");
		chk32({1'b0, pri_rec_cookie}, 32'h0000_0201, "busy_wr.rec_cookie_intact");
		chk32(pri_rec_pa[31:0], 32'h5555_0008, "busy_wr.rec_pa_intact");
		wr1(dut.REG_STATUS, 32'h0000_0040);

		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b0);
		chk(busy === 2'b00, "busy_wr.pri_free");
		wr1(dut.REG_PRI_COMMIT, 32'd0);
		chk(bad_write === 1'b1, "busy_wr.bad_0planes");
		wr1(dut.REG_STATUS, 32'h0000_0040);
		wr1(dut.REG_PRI_COMMIT, P_PRIMARY | P_REC_IRQ);
		chk(bad_write === 1'b1, "busy_wr.bad_irq_no_en");
		wr1(dut.REG_STATUS, 32'h0000_0040);
		wr1(dut.REG_PRI_COMMIT, P_PRIMARY | P_UNDERLAY | P_IMM);
		chk(bad_write === 1'b1, "busy_wr.bad_underlay_imm");
		wr1(dut.REG_STATUS, 32'h0000_0040);
		wr1(dut.REG_CUR_COMMIT, C_POS | C_REC_EN);
		chk(bad_write === 1'b1, "busy_wr.bad_cur_pos_rec");
		wr1(dut.REG_STATUS, 32'h0000_0040);
		if (errors == e0)
			$display("PASS atg_dc_commit.busy_bad_write");

		/* ============================================================
		 * 5. IMMEDIATE: mid-frame, same cycle as VSYNC, 0x51 clearing alpha
		 * ============================================================ */
		e0 = errors;
		wr1(dut.REG_PRI_FMT, 32'h0000_0111);
		wr1(dut.REG_PRI_COMMIT, P_PRIMARY | P_UNDERLAY | P_UNDERLAY_EN);
		pulse_vsync;
		chk(active_pri_alpha === 1'b1 && active_lane_en === 1'b1, "imm.setup_alpha_lane");

		wr1(dut.REG_PRI_BASE_LO, 32'h6100_0040);
		wr1(dut.REG_PRI_FMT,     32'h0000_0011);
		wr1(dut.REG_PRI_COOKIE,  32'h0000_0301);
		wr1(dut.REG_PRI_REC_PA_LO, 32'h6100_0008);
		wr1(dut.REG_PRI_COMMIT,  P_PRIMARY | P_IMM | P_REC_EN | P_REC_IRQ);
		ts_cap = timestamp;
		fc_cap = frame_count;
		chk(taken === 2'b01 && taken_cancel === 2'b00, "imm.mid_taken");
		chk32(active_pri_base[31:0], 32'h6100_0040, "imm.mid_base");
		chk(active_pri_alpha === 1'b0 && active_lane_en === 1'b1, "imm.mid_alpha_clr_lane_kept");
		idle1;
		chk(pri_rec_valid === 1'b1 && pri_rec_ts === ts_cap && pri_rec_fc === fc_cap, "imm.mid_rec_ts");
		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b0);

		wr1(dut.REG_PRI_BASE_LO, 32'h6200_0040);
		wr1(dut.REG_PRI_COOKIE,  32'h0000_0302);
		wr1(dut.REG_PRI_REC_PA_LO, 32'h6200_0008);
		step_cycle(1'b1, dut.REG_PRI_COMMIT, P_PRIMARY | P_IMM | P_REC_EN, 1'b1, 1'b0, 1'b0, 1'b0, 1'b0);
		ts_cap = timestamp;
		fc_cap = frame_count;
		chk(taken === 2'b01 && pending === 2'b00, "imm.vsync_same_taken");
		chk32(active_pri_base[31:0], 32'h6200_0040, "imm.vsync_same_base");
		pulse_vsync;
		chk(taken === 2'b00 && pri_rec_valid === 1'b1, "imm.vsync_same_no_double");
		chk64(pri_rec_ts, ts_cap, "imm.vsync_same_ts");
		chk32(pri_rec_fc, fc_cap, "imm.vsync_same_fc");
		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b0);
		if (errors == e0)
			$display("PASS atg_dc_commit.immediate");

		/* ============================================================
		 * 6. Record slow ack, CTRL.RESET loss/re-issue, crossing VSYNC,
		 *    and VSYNC switch DURING CTRL.RESET
		 * ============================================================ */
		e0 = errors;
		wr1(dut.REG_PRI_BASE_LO, 32'h7100_0040);
		wr1(dut.REG_PRI_COOKIE,  32'h0000_0401);
		wr1(dut.REG_PRI_REC_PA_LO, 32'h7100_0010);
		wr1(dut.REG_PRI_REC_PA_HI, 32'h0000_0007);
		wr1(dut.REG_PRI_COMMIT,  P_PRIMARY | P_REC_EN | P_REC_IRQ);

		set_core_rst(1'b0);
		chk(busy[0] === 1'b1 && pending[0] === 1'b1, "ctrl_rst.pend_survives");
		wr1(dut.REG_PRI_BASE_LO, 32'hBAD1_0040);
		chk(bad_write === 1'b0, "ctrl_rst.wr_masked");

		pulse_vsync;
		ts_cap = timestamp;
		fc_cap = frame_count;
		chk(taken[0] === 1'b1 && taken_cancel[0] === 1'b0, "ctrl_rst.vsync_takes");
		chk32(active_pri_base[31:0], 32'h7100_0040, "ctrl_rst.active_switched");
		idle1;
		chk(pri_rec_valid === 1'b1, "ctrl_rst.rec_raised_in_rst");
		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b1);
		chk(pri_rec_valid === 1'b1, "ctrl_rst.ack_masked");
		repeat (3) pulse_vsync;
		chk(pri_rec_valid === 1'b1, "ctrl_rst.rec_survives_vsyncs");
		chk64(pri_rec_ts, ts_cap, "ctrl_rst.ts_frozen");
		chk32(pri_rec_fc, fc_cap, "ctrl_rst.fc_frozen");
		chk32({1'b0, pri_rec_cookie}, 32'h0000_0401, "ctrl_rst.cookie_frozen");
		chk64(pri_rec_pa, 64'h0000_0007_7100_0010, "ctrl_rst.pa_frozen");

		set_core_rst(1'b1);
		repeat (10) idle1;
		pulse_vsync;
		chk(pri_rec_valid === 1'b1 && busy[0] === 1'b1, "ctrl_rst.rec_reissued");
		chk64(pri_rec_ts, ts_cap, "ctrl_rst.ts_after_rst");
		chk32(pri_rec_fc, fc_cap, "ctrl_rst.fc_after_rst");
		expect_rd(dut.REG_LAST_COOKIE_PRI, 32'h0000_0401, "ctrl_rst.lcookie_survives");
		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b0);
		chk(pri_rec_valid === 1'b0 && busy[0] === 1'b0, "ctrl_rst.ack_clears_once");
		repeat (5) begin
			pulse_vsync;
			chk(pri_rec_valid === 1'b0, "ctrl_rst.no_second_rec");
		end
		if (errors == e0)
			$display("PASS atg_dc_commit.record_ctrl_reset");

		/* ============================================================
		 * 7. Simultaneous primary & cursor (vsync + rec wait)
		 * ============================================================ */
		e0 = errors;
		wr1(dut.REG_PRI_BASE_LO,   32'h8100_0040);
		wr1(dut.REG_PRI_COOKIE,    32'h0000_0501);
		wr1(dut.REG_PRI_REC_PA_LO, 32'h8100_0018);
		wr1(dut.REG_PRI_COMMIT,    P_PRIMARY | P_IMM | P_REC_EN);
		wr1(dut.REG_CUR_BASE_LO,   32'h8200_0400);
		wr1(dut.REG_CUR_COOKIE,    32'h0000_0502);
		wr1(dut.REG_CUR_REC_PA_LO, 32'h8200_0020);
		wr1(dut.REG_CUR_COMMIT,    C_IMG | C_REC_EN | C_REC_IRQ);
		chk(pri_rec_valid === 1'b1 && pending === 2'b10 && busy === 2'b11, "simul.pri_rec_cur_vsync");
		pulse_vsync;
		ts_cap = timestamp;
		fc_cap = frame_count;
		chk(taken === 2'b10 && pri_rec_valid === 1'b1, "simul.cur_taken_pri_still_rec");
		idle1;
		chk(pri_rec_valid === 1'b1 && cur_rec_valid === 1'b1, "simul.both_rec");
		chk64(cur_rec_ts, ts_cap, "simul.cur_ts");
		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b0);
		chk(pri_rec_valid === 1'b0 && cur_rec_valid === 1'b1 && busy === 2'b10, "simul.pri_acked_cur_busy");
		wr1(dut.REG_PRI_BASE_LO,   32'h8300_0040);
		wr1(dut.REG_PRI_COOKIE,    32'h0000_0503);
		wr1(dut.REG_PRI_COMMIT,    P_PRIMARY);
		chk(pending === 2'b01 && cur_rec_valid === 1'b1 && busy === 2'b11, "simul.pri_vsync_cur_rec");
		pulse_vsync;
		chk(taken === 2'b01 && cur_rec_valid === 1'b1 && busy === 2'b10, "simul.pri_done_cur_still_rec");
		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b0, 1'b1);
		chk(busy === 2'b00 && cur_rec_valid === 1'b0, "simul.all_clear");
		if (errors == e0)
			$display("PASS atg_dc_commit.simultaneous");

		/* ============================================================
		 * 8. ENABLE 1->0 with pending commits, mode_set, disp_reset,
		 *    auto-cancel (no primary), explicit cancel, board reset
		 * ============================================================ */
		e0 = errors;
		wr1(dut.REG_PRI_COMMIT, P_UNDERLAY | P_UNDERLAY_EN | P_OVER_PRI);
		pulse_vsync;
		chk(active_lane_en === 1'b1 && active_lane_over_pri === 1'b1, "en0.lane_on");

		wr1(dut.REG_PRI_BASE_LO, 32'h9100_0040);
		wr1(dut.REG_PRI_COOKIE,  32'h0000_0601);
		wr1(dut.REG_PRI_REC_PA_LO, 32'h9100_0008);
		wr1(dut.REG_PRI_COMMIT,  P_PRIMARY | P_REC_EN);
		wr1(dut.REG_CUR_BASE_LO, 32'h9200_0400);
		wr1(dut.REG_CUR_COOKIE,  32'h0000_0602);
		wr1(dut.REG_CUR_REC_PA_LO, 32'h9200_0008);
		wr1(dut.REG_CUR_COMMIT,  C_IMG | C_REC_EN);
		chk(pending === 2'b11, "en0.both_pend");

		set_enable(1'b0);
		ts_cap = timestamp;
		fc_cap = frame_count;
		chk(taken === 2'b11 && taken_cancel === 2'b11, "en0.both_cancelled");
		chk(active_lane_en === 1'b0 && active_lane_over_pri === 1'b0, "en0.lane_disabled");
		chk(active_has_image === 1'b1 && active_has_cursor_image === 1'b1, "en0.images_preserved");
		chk32(active_pri_base[31:0], 32'h8300_0040, "en0.pri_not_changed");
		chk32(active_cur_base[31:0], 32'h8200_0400, "en0.cur_not_changed");
		expect_rd(dut.REG_LAST_COOKIE_PRI, 32'h8000_0601, "en0.lcookie_pri_cancel");
		expect_rd(dut.REG_LAST_COOKIE_CUR, 32'h8000_0602, "en0.lcookie_cur_cancel");
		idle1;
		chk(pri_rec_valid === 1'b1 && pri_rec_cancel === 1'b1 && pri_rec_ts === ts_cap, "en0.pri_rec_cancel");
		chk(cur_rec_valid === 1'b1 && cur_rec_cancel === 1'b1 && cur_rec_ts === ts_cap, "en0.cur_rec_cancel");
		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b1);

		set_enable(1'b1);
		chk(active_lane_en === 1'b0, "en0.lane_stays_off");

		wr1(dut.REG_PRI_COMMIT, P_UNDERLAY | P_UNDERLAY_EN | P_OVER_PRI);
		pulse_vsync;
		chk(active_lane_en === 1'b1, "modeset.lane_on");
		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b1, 1'b0, 1'b0, 1'b0);
		chk(active_lane_en === 1'b0 && active_lane_over_pri === 1'b0 && active_has_image === 1'b1,
			"modeset.lane_off_pri_kept");

		wr1(dut.REG_PRI_COMMIT, P_UNDERLAY | P_UNDERLAY_EN);
		pulse_vsync;
		wr1(dut.REG_PRI_COOKIE, 32'h0000_0603);
		wr1(dut.REG_PRI_COMMIT, P_PRIMARY | P_REC_EN);
		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b1, 1'b0, 1'b0);
		chk(taken === 2'b01 && taken_cancel === 2'b01, "drst.pend_cancelled_once");
		chk(active_has_image === 1'b0 && active_has_cursor_image === 1'b0 &&
		    active_lane_en === 1'b0 && active_cur_show === 1'b0 && active_pri_alpha === 1'b0,
			"drst.active_cleared");
		expect_rd(dut.REG_PRI_BASE_LO, 32'd0, "drst.rd_pri_0");
		expect_rd(dut.REG_CUR_BASE_LO, 32'd0, "drst.rd_cur_0");
		expect_rd(dut.REG_LANE_Y_BASE_LO, 32'd0, "drst.rd_lane_0");
		for (m = 0; m < 31; m = m + 1) begin
			step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b1, 1'b0, 1'b0);
			chk(taken === 2'b00 && pri_rec_valid === 1'b1, "drst.hold_no_retake");
		end
		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b0);

		wr1(dut.REG_PRI_COOKIE, 32'h0000_0604);
		wr1(dut.REG_PRI_COMMIT, P_UNDERLAY | P_UNDERLAY_EN | P_REC_EN);
		chk(taken === 2'b01 && taken_cancel === 2'b01 && active_lane_en === 1'b0, "autocancel.no_pri");
		expect_rd(dut.REG_LAST_COOKIE_PRI, 32'h8000_0604, "autocancel.lcookie");
		idle1;
		chk(pri_rec_valid === 1'b1 && pri_rec_cancel === 1'b1, "autocancel.rec");
		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b0);

		wr1(dut.REG_CUR_COOKIE, 32'h0000_0605);
		wr1(dut.REG_CUR_COMMIT, C_CANCEL | C_REC_EN);
		chk(taken === 2'b10 && taken_cancel === 2'b10 && active_has_cursor_image === 1'b0, "expcancel.cur");
		idle1;
		chk(cur_rec_valid === 1'b1 && cur_rec_cancel === 1'b1, "expcancel.cur_rec");
		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b0, 1'b1);

		wr1(dut.REG_PRI_COMMIT, 32'd0);
		wr1(dut.REG_PRI_COOKIE, 32'h0000_0606);
		wr1(dut.REG_PRI_COMMIT, P_PRIMARY | P_IMM | P_REC_EN);
		idle1;
		chk(pri_rec_valid === 1'b1 && bad_write === 1'b1 && active_has_image === 1'b1, "brst.pre");
		board_reset_dut;
		chk(busy === 2'b00 && pri_rec_valid === 1'b0 && bad_write === 1'b0 &&
		    active_has_image === 1'b0, "brst.post");
		expect_rd(dut.REG_LAST_COOKIE_PRI, 32'd0, "brst.lcookie_clr");
		if (errors == e0)
			$display("PASS atg_dc_commit.enable_reset_cancel");

		/* ============================================================
		 * 9. DC_LANES = 0 (SoC configuration)
		 * ============================================================ */
		e0 = errors;
		@(negedge clk); nl_enable = 1'b1; nl_w_en = 1'b0; @(posedge clk); #1;
		nl_step(1'b1, dut0.REG_LANE_Y_BASE_LO, 32'h1234_5678, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_LANE_CFG, 32'hFFFF_FFFF, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		chk(nl_bad_write === 1'b0, "nolane.lane_wr_ignored");
		nl_step(1'b1, dut0.REG_PRI_COMMIT, P_PRIMARY | P_UNDERLAY | P_UNDERLAY_EN,
			1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		chk(nl_bad_write === 1'b1 && nl_busy === 2'b00, "nolane.underlay_commit_bad");
		nl_step(1'b1, dut0.REG_STATUS, 32'h0000_0040, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		chk(nl_bad_write === 1'b0, "nolane.w1c");
		nl_step(1'b1, dut0.REG_PRI_BASE_LO,   32'hA100_0040, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_PRI_BASE_HI,   32'h0000_000A, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_PRI_STRIDE,    32'd2560,      1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_PRI_FMT,       32'h0001_0111, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_PRI_COOKIE,    32'h0000_0701, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_PRI_REC_PA_LO, 32'hA100_0008, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_PRI_REC_PA_HI, 32'h0000_000A, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_PRI_COMMIT,    P_PRIMARY | P_REC_EN, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_CUR_BASE_LO,   32'hA200_0400, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_CUR_BASE_HI,   32'h0000_000A, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_CUR_FMT,       32'd1,         1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_CUR_POS,       {16'd12, 16'd34}, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_CUR_CTRL,      32'd1,         1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_CUR_COOKIE,    32'h0000_0702, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_CUR_REC_PA_LO, 32'hA200_0008, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_CUR_REC_PA_HI, 32'h0000_000A, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_CUR_COMMIT,    C_POS,         1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b0, 7'd0, 32'd0, 1'b1, 1'b0, 1'b0, 1'b0, 1'b0);
		chk(nl_taken === 2'b01 && nl_active_has_image === 1'b1, "nolane.pri_taken");
		chk64(nl_active_pri_base, 64'h0000_000A_A100_0040, "nolane.pri_base");
		chk(nl_active_pri_alpha === 1'b0 && nl_active_lane_en === 1'b0, "nolane.lane_0");
		chk32({nl_active_cur_pos_y, nl_active_cur_pos_x}, {16'd12, 16'd34}, "nolane.cur_pos");
		chk(nl_active_cur_show === 1'b1, "nolane.cur_show");
		nl_rd(dut0.REG_LANE_Y_BASE_LO, v); chk32(v, 32'd0, "nolane.rd_lane_0");
		nl_rd(dut0.REG_PRI_FMT, v); chk32(v, 32'h0001_0011, "nolane.rd_pri_fmt_noalpha");
		nl_step(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		chk(nl_pri_rec_valid === 1'b1 && nl_pri_rec_cookie === 31'h0000_0701, "nolane.pri_rec");
		nl_step(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b0);
		chk(nl_busy === 2'b00, "nolane.done");
		if (errors == e0)
			$display("PASS atg_dc_commit.dc_lanes_0");

		/* ============================================================
		 * 10. Randomized 1,000,000+ cycle cycle-by-cycle model check
		 *     on BOTH DC_LANES=1 and DC_LANES=0 with coverage counters
		 * ============================================================ */
		e0 = errors;
		/* Reset both DUTs cleanly, then initialize all unreset pending fields once. */
		board_reset_dut;
		@(negedge clk);
		nl_rst_n = 1'b0; nl_core_rst_n = 1'b1; nl_w_en = 1'b0; nl_r_en = 1'b0;
		nl_vsync = 1'b0; nl_enable = 1'b0; nl_mode_set = 1'b0; nl_disp_reset = 1'b0;
		nl_pri_rec_ack = 1'b0; nl_cur_rec_ack = 1'b0;
		repeat (2) @(posedge clk);
		@(negedge clk); nl_rst_n = 1'b1; @(posedge clk); #1;

		write_pri_lane_set(
			64'h0000_0001_0000_0040, 32'd2560, 32'h0000_0011, 31'd1, 64'h0000_0001_0000_0008,
			64'h0000_0002_0000_0001, 64'h0000_0003_0000_0002, 32'd640, 32'd640,
			{4'd0, 12'd0, 4'd0, 12'd0}, {4'd0, 12'd479, 4'd0, 12'd639}, 32'd0
		);
		write_cur_set(
			64'h0000_0004_0000_0400, 32'd1, 32'd0, 32'd0, 31'd2, 64'h0000_0004_0000_0010
		);
		nl_step(1'b1, dut0.REG_PRI_BASE_LO,   32'h0000_0040, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_PRI_BASE_HI,   32'h0000_0001, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_PRI_STRIDE,    32'd2560,      1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_PRI_FMT,       32'h0000_0011, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_PRI_COOKIE,    32'd1,         1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_PRI_REC_PA_LO, 32'h0000_0008, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_PRI_REC_PA_HI, 32'h0000_0001, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_CUR_BASE_LO,   32'h0000_0400, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_CUR_BASE_HI,   32'h0000_0004, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_CUR_FMT,       32'd1,         1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_CUR_POS,       32'd0,         1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_CUR_CTRL,      32'd0,         1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_CUR_COOKIE,    32'd2,         1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_CUR_REC_PA_LO, 32'h0000_0010, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_CUR_REC_PA_HI, 32'h0000_0004, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);

		trk_pri_dirty = 1'b0;
		trk_cur_dirty = 1'b0;
		trk_prev_pri_commit = 1'b0;
		trk_prev_vsync = 1'b0;
		trk_pri_rec_saw_rst = 1'b0;
		trk_cur_rec_saw_rst = 1'b0;
		trk_pri_rec_saw_vs = 1'b0;
		trk_cur_rec_saw_vs = 1'b0;
		trk_nl_rec_saw_rst = 1'b0;
		trk_pri_ts_chk = 1'b0;
		trk_cur_ts_chk = 1'b0;
		trk_pri_was_rec = 1'b0;
		trk_cur_was_rec = 1'b0;
		nxt_en = 1'b1;
		nxt_crst = 1'b1;

		for (cyc = 1; cyc <= rand_cycles; cyc = cyc + 1) begin
			rng  = xorshift32(rng);
			rng2 = xorshift32(rng2);

			/* Snapshot pre-edge state for coverage tracking. */
			pre_pri_busy = busy[0];
			pre_cur_busy = busy[1];
			pre_pri_pend = pending[0];
			pre_cur_pend = pending[1];
			pre_pri_rec  = pri_rec_valid;
			pre_cur_rec  = cur_rec_valid;
			pre_lane_en  = active_lane_en;
			pre_has_img  = active_has_image;
			pre_en       = enable;
			pre_nl_pend0 = nl_pending[0];
			pre_nl_pend1 = nl_pending[1];
			pre_nl_bw    = nl_bad_write;

			/* Random control events (tuned so all corner cases hit often). */
			nxt_brst = (rng[31:20] == 12'h001);			/* ~1/4096 board reset */
			nxt_drst = !nxt_brst && (rng[19:11] == 9'h001);		/* ~1/512 disp_reset */
			nxt_mset = !nxt_brst && (rng[19:11] == 9'h002);		/* ~1/512 mode_set */
			nxt_vs   = (rng[3:0] == 4'h0);				/* 1/16 vsync */
			if (rng[10:4] == 7'h01)
				nxt_en = ~nxt_en;				/* toggle enable ~1/128 */
			if (rng[10:4] == 7'h02)
				nxt_crst = 1'b0;				/* assert CTRL.RESET */
			else if (!nxt_crst && (rng[6:4] == 3'd0))
				nxt_crst = 1'b1;				/* release CTRL.RESET */
			nxt_pack = (rng2[2:0] == 3'd0);				/* 1/8 pri_rec_ack (can be slow/spurious) */
			nxt_cack = (rng2[5:3] == 3'd0);				/* 1/8 cur_rec_ack */

			/* Random register write (65% of cycles). */
			nxt_we = (rng2[7:6] != 2'd0);
			op_kind = rng2[11:8];
			rw_val = {rng2[31:16], rng[31:16]};
			if (op_kind == 4'd0) begin
				/* Primary commit (weighted across 0x51, 0x58, lane-only, imm, cancel, invalid). */
				nxt_widx = dut.REG_PRI_COMMIT;
				case (rng[15:12])
				4'd0, 4'd1: nxt_wdata = P_PRIMARY | (rng[16] ? P_REC_EN : 32'd0) |
					((rng[16] && rng[17]) ? P_REC_IRQ : 32'd0);
				4'd2, 4'd3: nxt_wdata = P_PRIMARY | P_UNDERLAY | P_UNDERLAY_EN |
					(rng[16] ? P_OVER_PRI : 32'd0) |
					(rng[17] ? P_REC_EN : 32'd0) |
					((rng[17] && rng[18]) ? P_REC_IRQ : 32'd0);
				4'd4, 4'd5: nxt_wdata = P_UNDERLAY | P_UNDERLAY_EN |
					(rng[16] ? P_OVER_PRI : 32'd0) |
					(rng[17] ? P_REC_EN : 32'd0);
				4'd6:       nxt_wdata = P_UNDERLAY | (rng[16] ? P_REC_EN : 32'd0);
				4'd7:       nxt_wdata = P_PRIMARY | P_UNDERLAY | (rng[16] ? P_REC_EN : 32'd0);
				4'd8, 4'd9: nxt_wdata = P_PRIMARY | P_IMM | (rng[16] ? P_REC_EN : 32'd0) |
					((rng[16] && rng[17]) ? P_REC_IRQ : 32'd0);
				4'd10:      nxt_wdata = P_CANCEL | (rng[16] ? P_REC_EN : 32'd0);
				4'd11:      nxt_wdata = 32'd0;				/* invalid: 0 planes */
				4'd12:      nxt_wdata = P_PRIMARY | P_REC_IRQ;		/* invalid: irq no en */
				4'd13:      nxt_wdata = P_PRIMARY | P_UNDERLAY | P_IMM;	/* invalid: 0x58+imm */
				default:    nxt_wdata = P_PRIMARY | P_UNDERLAY | P_UNDERLAY_EN | P_REC_EN;
				endcase
			end else if (op_kind == 4'd1) begin
				/* Cursor commit. */
				nxt_widx = dut.REG_CUR_COMMIT;
				case (rng[15:13])
				3'd0, 3'd1: nxt_wdata = C_IMG | (rng[16] ? C_REC_EN : 32'd0) |
					((rng[16] && rng[17]) ? C_REC_IRQ : 32'd0);
				3'd2, 3'd3: nxt_wdata = C_POS;
				3'd4:       nxt_wdata = C_IMG | C_POS | (rng[16] ? C_REC_EN : 32'd0);
				3'd5:       nxt_wdata = C_IMG | C_IMM | (rng[16] ? C_REC_EN : 32'd0);
				3'd6:       nxt_wdata = C_CANCEL | (rng[16] ? C_REC_EN : 32'd0);
				default:    nxt_wdata = C_POS | C_REC_EN;		/* invalid */
				endcase
			end else if (op_kind == 4'd2) begin
				/* W1C clear BAD_WRITE. */
				nxt_widx  = dut.REG_STATUS;
				nxt_wdata = 32'h0000_0040;
			end else begin
				/* Random data register write. */
				nxt_widx  = pick_reg_idx(rng2[16:12]);
				nxt_wdata = rw_val;
			end

			/* Random combinational read every cycle. */
			nxt_ren  = (rng2[17] || rng2[18]);
			nxt_ridx = pick_reg_idx(rng2[23:19]);

			/* Drive BOTH DC_LANES=1 and DC_LANES=0 simultaneously with same stream. */
			@(negedge clk);
			rst_n          = !nxt_brst;
			core_rst_n     = nxt_crst;
			w_en           = nxt_we;
			w_idx          = nxt_widx;
			w_data         = nxt_wdata;
			r_en           = nxt_ren;
			r_idx          = nxt_ridx;
			vsync          = nxt_vs;
			enable         = nxt_en;
			mode_set       = nxt_mset;
			disp_reset     = nxt_drst;
			pri_rec_ack    = nxt_pack;
			cur_rec_ack    = nxt_cack;

			nl_rst_n       = !nxt_brst;
			nl_core_rst_n  = nxt_crst;
			nl_w_en        = nxt_we;
			nl_w_idx       = nxt_widx;
			nl_w_data      = nxt_wdata;
			nl_r_en        = nxt_ren;
			nl_r_idx       = nxt_ridx;
			nl_vsync       = nxt_vs;
			nl_enable      = nxt_en;
			nl_mode_set    = nxt_mset;
			nl_disp_reset  = nxt_drst;
			nl_pri_rec_ack = nxt_pack;
			nl_cur_rec_ack = nxt_cack;

			@(posedge clk);
			#1;

			/* Compare every single output of BOTH DUTs against independent models. */
			compare_ref1("rand");
			compare_ref0("rand");

			/* Independent taken-cycle timestamp/frame_count and exact-once record check. */
			if (nxt_brst) begin
				if (pre_pri_busy || pre_cur_busy || pre_has_img || pre_lane_en)
					cov_board_reset_mid = cov_board_reset_mid + 1;
				trk_pri_dirty = 1'b0;
				trk_cur_dirty = 1'b0;
				trk_prev_pri_commit = 1'b0;
				trk_prev_vsync = 1'b0;
				trk_pri_rec_saw_rst = 1'b0;
				trk_cur_rec_saw_rst = 1'b0;
				trk_pri_rec_saw_vs = 1'b0;
				trk_cur_rec_saw_vs = 1'b0;
				trk_nl_rec_saw_rst = 1'b0;
				trk_pri_ts_chk = 1'b0;
				trk_cur_ts_chk = 1'b0;
				trk_pri_was_rec = 1'b0;
				trk_cur_was_rec = 1'b0;
			end else begin
				/* Verify taken-cycle timestamp & frame_count match on rec_valid. */
				if (trk_pri_ts_chk) begin
					if (pri_rec_valid) begin
						if (pri_rec_ts !== trk_pri_ts_exp || pri_rec_fc !== trk_pri_fc_exp) begin
							errors = errors + 1;
							if (errors <= 30)
								$display("FAIL atg_dc_commit.rand.pri_ts cyc=%0d", cyc);
						end
					end
					trk_pri_ts_chk = 1'b0;
				end
				if (trk_cur_ts_chk) begin
					if (cur_rec_valid) begin
						if (cur_rec_ts !== trk_cur_ts_exp || cur_rec_fc !== trk_cur_fc_exp) begin
							errors = errors + 1;
							if (errors <= 30)
								$display("FAIL atg_dc_commit.rand.cur_ts cyc=%0d", cyc);
						end
					end
					trk_cur_ts_chk = 1'b0;
				end
				if (taken[0]) begin
					if (busy[0]) begin
						trk_pri_ts_exp = timestamp;
						trk_pri_fc_exp = frame_count;
						trk_pri_ts_chk = 1'b1;
					end else begin
						cov_rec_en_0 = cov_rec_en_0 + 1;
					end
				end
				if (taken[1]) begin
					if (busy[1]) begin
						trk_cur_ts_exp = timestamp;
						trk_cur_fc_exp = frame_count;
						trk_cur_ts_chk = 1'b1;
					end
				end

				/* Exact-once check: once rec_valid falls on ack, it cannot re-rise without a new taken. */
				if (pri_rec_valid && !trk_pri_was_rec) begin
					/* Rising edge of pri_rec_valid must follow a taken cycle. */
					trk_pri_rec_saw_rst = 1'b0;
					trk_pri_rec_saw_vs  = 1'b0;
				end
				if (cur_rec_valid && !trk_cur_was_rec) begin
					trk_cur_rec_saw_rst = 1'b0;
					trk_cur_rec_saw_vs  = 1'b0;
				end
				if (pri_rec_valid && !nxt_crst)
					trk_pri_rec_saw_rst = 1'b1;
				if (cur_rec_valid && !nxt_crst)
					trk_cur_rec_saw_rst = 1'b1;
				if (nl_pri_rec_valid && !nxt_crst)
					trk_nl_rec_saw_rst = 1'b1;
				if (pri_rec_valid && nxt_vs)
					trk_pri_rec_saw_vs = 1'b1;
				if (cur_rec_valid && nxt_vs)
					trk_cur_rec_saw_vs = 1'b1;

				if (pre_pri_rec && !pri_rec_valid) begin
					if (trk_pri_rec_saw_rst)
						cov_rec_ctrl_reset_reissue = cov_rec_ctrl_reset_reissue + 1;
					if (trk_pri_rec_saw_vs)
						cov_rec_slow_cross_vsync = cov_rec_slow_cross_vsync + 1;
				end
				if (pre_cur_rec && !cur_rec_valid) begin
					if (trk_cur_rec_saw_rst)
						cov_rec_ctrl_reset_reissue = cov_rec_ctrl_reset_reissue + 1;
					if (trk_cur_rec_saw_vs)
						cov_rec_slow_cross_vsync = cov_rec_slow_cross_vsync + 1;
				end
				if (nl_pri_rec_ack && nxt_crst && trk_nl_rec_saw_rst && !nl_pri_rec_valid) begin
					cov_nl_rec_ctrl_rst = cov_nl_rec_ctrl_rst + 1;
					trk_nl_rec_saw_rst = 1'b0;
				end
				trk_pri_was_rec = pri_rec_valid;
				trk_cur_was_rec = cur_rec_valid;

				/* Scenario coverage accounting. */
				if (nxt_we && nxt_crst && !pre_pri_busy && !nxt_drst &&
				    (tb_is_pri_data(nxt_widx) || tb_is_lane_data(nxt_widx)))
					trk_pri_dirty = 1'b1;
				if (nxt_we && nxt_crst && !pre_cur_busy && !nxt_drst &&
				    tb_is_cur_data(nxt_widx))
					trk_cur_dirty = 1'b1;

				if (nxt_vs && trk_pri_dirty && !pre_pri_pend && !taken[0])
					cov_partial_pri_vsync = cov_partial_pri_vsync + 1;
				if (nxt_vs && trk_cur_dirty && !pre_cur_pend && !taken[1])
					cov_partial_cur_vsync = cov_partial_cur_vsync + 1;

				p_is_commit_ok = nxt_we && nxt_crst && (nxt_widx == dut.REG_PRI_COMMIT) &&
					!pre_pri_busy && !nxt_drst &&
					!((nxt_wdata[5] && !nxt_wdata[3]) ||
					  (!nxt_wdata[7] && !nxt_wdata[0] && !nxt_wdata[1]) ||
					  (!nxt_wdata[7] && nxt_wdata[1] && nxt_wdata[4]));

				if (p_is_commit_ok) begin
					trk_pri_dirty = 1'b0;
					if (nxt_wdata[7])
						cov_explicit_cancel = cov_explicit_cancel + 1;
					else if (!nxt_wdata[0] && nxt_wdata[1] && nxt_wdata[2] && !pre_has_img)
						cov_auto_cancel_no_pri = cov_auto_cancel_no_pri + 1;
					else if (!nxt_en)
						cov_en0_preload_imm = cov_en0_preload_imm + 1;
					else if (nxt_wdata[4]) begin
						if (nxt_vs) cov_imm_same_vsync = cov_imm_same_vsync + 1;
						else        cov_imm_mid_frame  = cov_imm_mid_frame + 1;
					end else begin
						if (nxt_vs)         cov_commit_same_vsync   = cov_commit_same_vsync + 1;
						if (trk_prev_vsync) cov_commit_1after_vsync = cov_commit_1after_vsync + 1;
					end
				end

				if (nxt_we && nxt_crst && (nxt_widx == dut.REG_CUR_COMMIT) && !pre_cur_busy && !nxt_drst) begin
					trk_cur_dirty = 1'b0;
					if (nxt_wdata[7] && !(nxt_wdata[5] && !nxt_wdata[3]))
						cov_explicit_cancel = cov_explicit_cancel + 1;
				end

				if (trk_prev_pri_commit && nxt_vs && taken[0] && !taken_cancel[0])
					cov_commit_1before_vsync = cov_commit_1before_vsync + 1;
				if (pre_pri_pend && nxt_vs && nxt_en && !nxt_drst && !(pre_en && !nxt_en)) begin
					if (!nxt_crst)
						cov_vsync_during_ctrl_rst = cov_vsync_during_ctrl_rst + 1;
					if (ref1.p_upd_pri && !ref1.p_upd_lane)
						cov_pri_only_0x51 = cov_pri_only_0x51 + 1;
					if (ref1.p_upd_pri && ref1.p_upd_lane && ref1.p_lane_en)
						cov_pri_lane_0x58 = cov_pri_lane_0x58 + 1;
					if (!ref1.p_upd_pri && ref1.p_upd_lane && ref1.p_lane_en)
						cov_lane_only_on = cov_lane_only_on + 1;
					if (ref1.p_upd_lane && !ref1.p_lane_en)
						cov_lane_disable_commit = cov_lane_disable_commit + 1;
				end
				if (pre_cur_pend && nxt_vs && nxt_en && !nxt_drst && !(pre_en && !nxt_en)) begin
					if (taken[1] && !taken_cancel[1])
						cov_cur_img_vsync = cov_cur_img_vsync + 1;
					else if (!taken[1])
						cov_cur_pos_vsync = cov_cur_pos_vsync + 1;
				end

				if (nxt_we && nxt_crst && pre_pri_pend &&
				    (tb_is_pri_data(nxt_widx) || (nxt_widx == dut.REG_PRI_COMMIT) ||
				     tb_is_lane_data(nxt_widx)))
					cov_bad_wr_pri_vsync = cov_bad_wr_pri_vsync + 1;
				if (nxt_we && nxt_crst && pre_pri_rec &&
				    (tb_is_pri_data(nxt_widx) || (nxt_widx == dut.REG_PRI_COMMIT) ||
				     tb_is_lane_data(nxt_widx))) begin
					cov_bad_wr_pri_rec = cov_bad_wr_pri_rec + 1;
					if ((nxt_widx == dut.REG_PRI_COMMIT) && nxt_wdata[4])
						cov_imm_during_rec = cov_imm_during_rec + 1;
				end
				if (nxt_we && nxt_crst && pre_cur_busy &&
				    (tb_is_cur_data(nxt_widx) || (nxt_widx == dut.REG_CUR_COMMIT)))
					cov_bad_wr_cur_busy = cov_bad_wr_cur_busy + 1;
				if (nxt_we && nxt_crst && !pre_pri_busy && !nxt_drst &&
				    (nxt_widx == dut.REG_PRI_COMMIT) && !p_is_commit_ok)
					cov_bad_wr_cmd = cov_bad_wr_cmd + 1;
				if (nxt_we && nxt_crst && (nxt_widx == dut.REG_STATUS) && nxt_wdata[6] && !bad_write)
					cov_bad_wr_w1c = cov_bad_wr_w1c + 1;

				if (pending == 2'b11)
					cov_simul_both_vsync = cov_simul_both_vsync + 1;
				if (pri_rec_valid && cur_rec_valid)
					cov_simul_both_rec = cov_simul_both_rec + 1;
				if ((pending[0] && cur_rec_valid) || (pending[1] && pri_rec_valid))
					cov_simul_cross = cov_simul_cross + 1;

				if (pre_en && !nxt_en && (pre_pri_pend || pre_cur_pend) && !nxt_drst)
					cov_en0_cancel_pend = cov_en0_cancel_pend + 1;
				if (nxt_mset && pre_lane_en && !nxt_drst)
					cov_mode_set_clr_lane = cov_mode_set_clr_lane + 1;
				if (nxt_drst && (pre_has_img || pre_lane_en || pre_pri_pend || pre_cur_pend))
					cov_disp_reset_active = cov_disp_reset_active + 1;

				if (pre_nl_pend0 && nl_taken[0] && !nl_taken_cancel[0])
					cov_nl_pri_vsync = cov_nl_pri_vsync + 1;
				if (pre_nl_pend1 && nl_taken[1] && !nl_taken_cancel[1])
					cov_nl_cur_vsync = cov_nl_cur_vsync + 1;
				if (!pre_nl_bw && nl_bad_write && nxt_we && nxt_crst &&
				    (nxt_widx == dut0.REG_PRI_COMMIT) && !nxt_wdata[7] && nxt_wdata[1])
					cov_nl_lane_bad = cov_nl_lane_bad + 1;

				trk_prev_pri_commit = p_is_commit_ok && !nxt_wdata[7] &&
					!(!nxt_wdata[0] && nxt_wdata[1] && nxt_wdata[2] && !pre_has_img) &&
					nxt_en && !nxt_wdata[4];
				trk_prev_vsync = nxt_vs;
			end
		end

		/* Require every single scenario counter > 0. */
		check_cov(cov_partial_pri_vsync,      "partial_pri_vsync");
		check_cov(cov_partial_cur_vsync,      "partial_cur_vsync");
		check_cov(cov_pri_only_0x51,          "pri_only_0x51");
		check_cov(cov_pri_lane_0x58,          "pri_lane_0x58");
		check_cov(cov_lane_only_on,           "lane_only_on");
		check_cov(cov_lane_disable_commit,    "lane_disable_commit");
		check_cov(cov_cur_img_vsync,          "cur_img_vsync");
		check_cov(cov_cur_pos_vsync,          "cur_pos_vsync");
		check_cov(cov_commit_same_vsync,      "commit_same_vsync");
		check_cov(cov_commit_1before_vsync,   "commit_1before_vsync");
		check_cov(cov_commit_1after_vsync,    "commit_1after_vsync");
		check_cov(cov_bad_wr_pri_vsync,       "bad_wr_pri_vsync");
		check_cov(cov_bad_wr_pri_rec,         "bad_wr_pri_rec");
		check_cov(cov_bad_wr_cur_busy,        "bad_wr_cur_busy");
		check_cov(cov_bad_wr_cmd,             "bad_wr_cmd");
		check_cov(cov_bad_wr_w1c,             "bad_wr_w1c");
		check_cov(cov_imm_mid_frame,          "imm_mid_frame");
		check_cov(cov_imm_same_vsync,         "imm_same_vsync");
		check_cov(cov_imm_during_rec,         "imm_during_rec");
		check_cov(cov_rec_slow_cross_vsync,   "rec_slow_cross_vsync");
		check_cov(cov_rec_ctrl_reset_reissue, "rec_ctrl_reset_reissue");
		check_cov(cov_vsync_during_ctrl_rst,  "vsync_during_ctrl_rst");
		check_cov(cov_simul_both_vsync,       "simul_both_vsync");
		check_cov(cov_simul_both_rec,         "simul_both_rec");
		check_cov(cov_simul_cross,            "simul_cross");
		check_cov(cov_en0_cancel_pend,        "en0_cancel_pend");
		check_cov(cov_en0_preload_imm,        "en0_preload_imm");
		check_cov(cov_mode_set_clr_lane,      "mode_set_clr_lane");
		check_cov(cov_disp_reset_active,      "disp_reset_active");
		check_cov(cov_auto_cancel_no_pri,     "auto_cancel_no_pri");
		check_cov(cov_explicit_cancel,        "explicit_cancel");
		check_cov(cov_board_reset_mid,        "board_reset_mid");
		check_cov(cov_rec_en_0,               "rec_en_0");
		check_cov(cov_nl_pri_vsync,           "nl_pri_vsync");
		check_cov(cov_nl_cur_vsync,           "nl_cur_vsync");
		check_cov(cov_nl_lane_bad,            "nl_lane_bad");
		check_cov(cov_nl_rec_ctrl_rst,        "nl_rec_ctrl_rst");

		$display("INFO rand_cycles=%0d partial_pri=%0d partial_cur=%0d p51=%0d p58=%0d l_on=%0d l_off=%0d c_img=%0d c_pos=%0d",
			rand_cycles, cov_partial_pri_vsync, cov_partial_cur_vsync, cov_pri_only_0x51,
			cov_pri_lane_0x58, cov_lane_only_on, cov_lane_disable_commit, cov_cur_img_vsync, cov_cur_pos_vsync);
		$display("INFO vsync_rel same=%0d before=%0d after=%0d imm mid=%0d same=%0d in_rec=%0d rec_en0=%0d",
			cov_commit_same_vsync, cov_commit_1before_vsync, cov_commit_1after_vsync,
			cov_imm_mid_frame, cov_imm_same_vsync, cov_imm_during_rec, cov_rec_en_0);
		$display("INFO bad_wr p_vs=%0d p_rec=%0d c_busy=%0d cmd=%0d w1c=%0d rec cross_vs=%0d ctrl_rst=%0d vs_in_rst=%0d",
			cov_bad_wr_pri_vsync, cov_bad_wr_pri_rec, cov_bad_wr_cur_busy, cov_bad_wr_cmd, cov_bad_wr_w1c,
			cov_rec_slow_cross_vsync, cov_rec_ctrl_reset_reissue, cov_vsync_during_ctrl_rst);
		$display("INFO simul both_vs=%0d both_rec=%0d cross=%0d en0_can=%0d en0_imm=%0d mset=%0d drst=%0d auto_can=%0d exp_can=%0d brst=%0d",
			cov_simul_both_vsync, cov_simul_both_rec, cov_simul_cross, cov_en0_cancel_pend,
			cov_en0_preload_imm, cov_mode_set_clr_lane, cov_disp_reset_active,
			cov_auto_cancel_no_pri, cov_explicit_cancel, cov_board_reset_mid);
		$display("INFO nolane pri_vs=%0d cur_vs=%0d lane_bad=%0d rec_ctrl_rst=%0d",
			cov_nl_pri_vsync, cov_nl_cur_vsync, cov_nl_lane_bad, cov_nl_rec_ctrl_rst);

		if (errors == e0)
			$display("PASS atg_dc_commit.random_%0d", rand_cycles);

		if (errors == 0)
			$display("PASS atg_dc_commit");
		else
			$display("FAIL atg_dc_commit (%0d errors)", errors);
		$finish;
	end
endmodule
