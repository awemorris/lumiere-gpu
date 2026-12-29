/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_blt_rsv_px: the pixel path of the blitter's RESOLVE (atg_blt_rsv,
 * docs/ghci.md section 8.2).  It takes row descriptors and the source
 * lines of those rows in order, averages the four samples of each pixel
 * (atg_blt_avg) and assembles the destination lines, which it hands back
 * to atg_blt_rsv as writes.
 *
 * A row descriptor (rd_*, valid/ready, a FIFO of two) is {off0, nlines,
 * w, x, drow}: the byte offset of the row's first source byte in its first
 * line, the number of source lines of the row, the row's pixels, its first
 * destination x, and the destination row's address (linear: base + y
 * stride; tiled: base + (y / 4) stride + (y % 4) 4 ps).  The source lines
 * (ln_push, ln_data) arrive in the order the descriptors name them; there
 * is no ready: atg_blt_rsv reads a line only when the FIFO (2^DEPTH_LOG2
 * lines, ln_count) has room for it.  Pixels are 2^psl bytes (1 to 16).
 *
 * Per row, the window holds up to two source lines (w0, w1) and the byte
 * pointer of the next sample group.  Each cycle one group goes through: n
 * consecutive destination pixels, n <= 4, n <= max(1, LINE_BYTES / (4 ps))
 * (the group's 4 n ps source bytes fit the two lines; a 16-byte pixel's
 * 64-byte aligned samples fill two 32-byte lines), n <= the row's rest,
 * inside one destination line (linear) or inside one tile row (tiled: 4 -
 * x % 4).  A line is loaded into the window only while the row still has
 * lines to load, so exactly nlines are taken per row; at the row's end the
 * window is emptied.  The group's average (atg_blt_avg the same cycle, or
 * atg_blt_favg for sRGB and the floats, while no other group goes) is
 * registered (stage A) and
 * merged into the assembly line (stage B), which becomes a write
 * (wr_*, valid/ready, held until taken) when a group of another line
 * comes, or when nothing more is queued.  Byte enables cover the written
 * pixels only; rows that share a line merge.
 *
 * stop (a level) empties everything at once, the FIFOs included, and
 * stops the writes; idle is 1 when nothing is queued or held.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_blt_rsv_px #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter DEPTH_LOG2 = 4,	/* source line FIFO: 2^DEPTH_LOG2 lines */
	parameter RD_W = 32 + 17 + 17 + 17 + 5	/* ADDR_W + 51 + LINE_SHIFT */
) (
	input wire clk,
	input wire rst_n,
	input wire stop,

	input wire [2:0] psl,	/* log2 of the pixel's bytes */
	input wire [2:0] fmt,
	input wire tiled,
	input wire ms2,
	input wire ds_rsv_en,
	input wire [2:0] ds_d_mode,
	input wire [2:0] ds_s_mode,
	input wire [7:0] ds_fmt,

	input wire rd_valid,
	output wire rd_ready,
	input wire [RD_W-1:0] rd_data,

	input wire ln_push,
	input wire [LINE_BYTES*8-1:0] ln_data,
	output wire [DEPTH_LOG2:0] ln_count,
	output wire ln_pop,

	output reg wr_valid,
	input wire wr_ready,
	output reg [ADDR_W-LINE_SHIFT-1:0] wr_line,
	output reg [LINE_BYTES-1:0] wr_be,
	output reg [LINE_BYTES*8-1:0] wr_data,

	output wire idle
);
	localparam LB = LINE_BYTES;
	localparam LBITS = LINE_BYTES * 8;
	localparam LS = LINE_SHIFT;
	localparam LA_W = ADDR_W - LINE_SHIFT;

	/* verilator lint_off WIDTHTRUNC */
	localparam [LS:0] LB_V = LB;
	/* verilator lint_on WIDTHTRUNC */

	/* 2-level registered reset trees for frst_n (rst_n && !stop) and rst_n (FO <= 16). */
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0]  frst_l1_n;
	(* keep = "true", equivalent_register_removal = "no" *) reg [255:0] frst_l2_n;
	(* keep = "true", equivalent_register_removal = "no" *) reg         frst_favg_n;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0]  rst_l1_n;
	(* keep = "true", equivalent_register_removal = "no" *) reg [255:0] rst_l2_n;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			frst_l1_n <= 16'd0;
			rst_l1_n  <= 16'd0;
		end else begin
			frst_l1_n <= {16{!stop}};
			rst_l1_n  <= 16'hFFFF;
		end
	end
	genvar g_fr2;
	generate
		for (g_fr2 = 0; g_fr2 < 256; g_fr2 = g_fr2 + 1) begin : g_frst_s2
			if (g_fr2 == 255) begin : g_fr2_favg
				always @(posedge clk or negedge frst_l1_n[15]) begin
					if (!frst_l1_n[15])
						frst_favg_n <= 1'b0;
					else
						frst_favg_n <= 1'b1;
				end
			end else begin : g_fr2_leaf
				always @(posedge clk or negedge frst_l1_n[g_fr2 / 16]) begin
					if (!frst_l1_n[g_fr2 / 16])
						frst_l2_n[g_fr2] <= 1'b0;
					else
						frst_l2_n[g_fr2] <= 1'b1;
				end
			end
			always @(posedge clk or negedge rst_l1_n[g_fr2 / 16]) begin
				if (!rst_l1_n[g_fr2 / 16])
					rst_l2_n[g_fr2] <= 1'b0;
				else
					rst_l2_n[g_fr2] <= 1'b1;
			end
		end
	endgenerate
	wire frst_n = frst_l2_n[0];

	/* The row descriptors (2-entry shift FIFO keeps rq_pop -> state depth <= 7 cmos3, FO <= 12). */
	(* keep = "true", dont_touch = "true" *) reg [3:0] rq0_v_rep, rq1_v_rep;
	(* keep = "true", dont_touch = "true" *) reg [15:0] rq1_vd_rep;
	(* keep = "true", dont_touch = "true" *) reg [7:0] rq_v_pop;
	reg [RD_W-1:0] rq0_data, rq1_data;
	wire rq_valid = rq0_v_rep[0];
	wire rq_pop;
	wire [31:0] rq_pop_sl;
	wire [RD_W-1:0] rq_data = rq0_data;
	wire [1:0] rq_count = {rq1_v_rep[0], rq0_v_rep[0] & ~rq1_v_rep[0]};

	assign rd_ready = !rq1_v_rep[0];
	localparam integer RQ_B0 = RD_W / 4;
	wire [3:0] rq_enq_v;
	genvar grqd;
	generate
		for (grqd = 0; grqd < 4; grqd = grqd + 1) begin : g_rq_fifo
			localparam integer RQ_LO = grqd * RQ_B0;
			localparam integer RQ_W  = (grqd == 3) ? (RD_W - 3 * RQ_B0) : RQ_B0;
			localparam integer RQ_Q0 = RQ_W / 4;
			localparam integer RQ_Q1 = RQ_W / 4;
			localparam integer RQ_Q2 = RQ_W / 4;
			localparam integer RQ_Q3 = RQ_W - (3 * (RQ_W / 4));
			assign rq_enq_v[grqd] = rd_valid && !rq1_v_rep[grqd];
			wire rq_pop_s  = rq_pop_sl[20 + grqd];
			wire rq_pop_s2 = rq_pop_sl[24 + grqd];
			wire rq0_end0  = rq_pop_s  ? (rq1_vd_rep[4*grqd+0] || rq_enq_v[grqd]) : (!rq0_v_rep[grqd] && rq_enq_v[grqd]);
			wire rq0_end1  = rq_pop_s  ? (rq1_vd_rep[4*grqd+1] || rq_enq_v[grqd]) : (!rq0_v_rep[grqd] && rq_enq_v[grqd]);
			wire rq0_end2  = rq_pop_s2 ? (rq1_vd_rep[4*grqd+2] || rq_enq_v[grqd]) : (!rq0_v_rep[grqd] && rq_enq_v[grqd]);
			wire rq0_end3  = rq_pop_s2 ? (rq1_vd_rep[4*grqd+3] || rq_enq_v[grqd]) : (!rq0_v_rep[grqd] && rq_enq_v[grqd]);
			wire rq1_end0  = !rq_pop_s  && rq0_v_rep[grqd] && rq_enq_v[grqd];
			wire rq1_end1  = !rq_pop_s2 && rq0_v_rep[grqd] && rq_enq_v[grqd];
			always @(posedge clk or negedge frst_l2_n[1 + grqd]) begin
				if (!frst_l2_n[1 + grqd]) begin
					rq0_v_rep[grqd]       <= 1'b0;
					rq1_v_rep[grqd]       <= 1'b0;
					rq1_vd_rep[4*grqd +: 4] <= 4'd0;
				end else begin
					if (rq_pop_s) begin
						rq0_v_rep[grqd]         <= rq1_v_rep[grqd] || rq_enq_v[grqd];
						rq1_v_rep[grqd]         <= 1'b0;
						rq1_vd_rep[4*grqd +: 4] <= 4'd0;
					end else begin
						if (!rq0_v_rep[grqd])
							rq0_v_rep[grqd] <= rq_enq_v[grqd];
						else if (!rq1_v_rep[grqd]) begin
							rq1_v_rep[grqd]         <= rq_enq_v[grqd];
							rq1_vd_rep[4*grqd +: 4] <= {4{rq_enq_v[grqd]}};
						end
					end
				end
			end
			always @(posedge clk) begin
				if (rq0_end0) rq0_data[RQ_LO +: RQ_Q0]               <= rq1_vd_rep[4*grqd+0] ? rq1_data[RQ_LO +: RQ_Q0]               : rd_data[RQ_LO +: RQ_Q0];
				if (rq0_end1) rq0_data[RQ_LO+RQ_Q0 +: RQ_Q1]         <= rq1_vd_rep[4*grqd+1] ? rq1_data[RQ_LO+RQ_Q0 +: RQ_Q1]         : rd_data[RQ_LO+RQ_Q0 +: RQ_Q1];
				if (rq0_end2) rq0_data[RQ_LO+RQ_Q0+RQ_Q1 +: RQ_Q2]   <= rq1_vd_rep[4*grqd+2] ? rq1_data[RQ_LO+RQ_Q0+RQ_Q1 +: RQ_Q2]   : rd_data[RQ_LO+RQ_Q0+RQ_Q1 +: RQ_Q2];
				if (rq0_end3) rq0_data[RQ_LO+RQ_Q0+RQ_Q1+RQ_Q2 +: RQ_Q3] <= rq1_vd_rep[4*grqd+3] ? rq1_data[RQ_LO+RQ_Q0+RQ_Q1+RQ_Q2 +: RQ_Q3] : rd_data[RQ_LO+RQ_Q0+RQ_Q1+RQ_Q2 +: RQ_Q3];
				if (rq1_end0) rq1_data[RQ_LO +: RQ_Q0+RQ_Q1]         <= rd_data[RQ_LO +: RQ_Q0+RQ_Q1];
				if (rq1_end1) rq1_data[RQ_LO+RQ_Q0+RQ_Q1 +: RQ_Q2+RQ_Q3] <= rd_data[RQ_LO+RQ_Q0+RQ_Q1 +: RQ_Q2+RQ_Q3];
			end
		end
		for (grqd = 0; grqd < 8; grqd = grqd + 1) begin : g_rqv_pop
			wire rq_pop_p;
			if (grqd < 4) begin : g_rqp_lo
				assign rq_pop_p = rq_pop_sl[24 + grqd];
			end else begin : g_rqp_hi
				assign rq_pop_p = rq_pop_sl[grqd];
			end
			always @(posedge clk or negedge frst_l2_n[5]) begin
				if (!frst_l2_n[5])
					rq_v_pop[grqd] <= 1'b0;
				else if (rq_pop_p)
					rq_v_pop[grqd] <= rq1_v_rep[grqd % 4] || rq_enq_v[grqd % 4];
				else if (!rq0_v_rep[grqd % 4])
					rq_v_pop[grqd] <= rq_enq_v[grqd % 4];
			end
		end
	endgenerate

	/* The source lines (1-cycle registered input stage isolates MC tree from lq.mem Check 4). */
	reg ln_push_r;
	reg [LBITS-1:0] ln_data_r;
	always @(posedge clk or negedge frst_l2_n[6]) begin
		if (!frst_l2_n[6])
			ln_push_r <= 1'b0;
		else
			ln_push_r <= ln_push;
	end
	always @(posedge clk) begin
		ln_data_r <= ln_data;
	end

	wire lq_valid;
	wire lq_pop;
	wire [LBITS-1:0] lq_data;
	wire lq_ready;
	wire [DEPTH_LOG2:0] lq_fifo_count;
	wire lncnt_co_unused;

	am_fifo #(.W(LBITS), .DEPTH_LOG2(DEPTH_LOG2)) lq (
		.clk(clk),
		.rst_n(frst_l2_n[0]),
		.in_valid(ln_push_r),
		.in_ready(lq_ready),
		.in_data(ln_data_r),
		.out_valid(lq_valid),
		.out_ready(lq_pop),
		.out_data(lq_data),
		.count(lq_fifo_count)
	);
	reg [DEPTH_LOG2:0] lq_cnt_r;
	wire [DEPTH_LOG2:0] lq_cnt_inc, lq_cnt_dec;
	wire [1:0] lq_cnt_co_unused;
	am_add #(.W(DEPTH_LOG2 + 1)) a_lq_inc (.a(lq_cnt_r), .b({{DEPTH_LOG2{1'b0}}, 1'b1}), .ci(1'b0), .s(lq_cnt_inc), .co(lq_cnt_co_unused[0]));
	am_sub #(.W(DEPTH_LOG2 + 1)) s_lq_dec (.a(lq_cnt_r), .b({{DEPTH_LOG2{1'b0}}, 1'b1}), .bi(1'b0), .d(lq_cnt_dec), .bo(lq_cnt_co_unused[1]));
	wire lq_in_fire  = ln_push_r && lq_ready;
	wire lq_out_fire = lq_pop && lq_valid;
	wire [DEPTH_LOG2:0] lq_cnt_next = (lq_in_fire == lq_out_fire) ? lq_cnt_r : (lq_in_fire ? lq_cnt_inc : lq_cnt_dec);
	always @(posedge clk or negedge frst_l2_n[6]) begin
		if (!frst_l2_n[6])
			lq_cnt_r <= {(DEPTH_LOG2 + 1){1'b0}};
		else
			lq_cnt_r <= lq_cnt_next;
	end
	am_add #(.W(DEPTH_LOG2 + 1)) a_lncnt (
		.a(lq_cnt_r),
		.b({{DEPTH_LOG2{1'b0}}, ln_push_r}),
		.ci(1'b0),
		.s(ln_count),
		.co(lncnt_co_unused)
	);

	wire [ADDR_W-1:0] d_drow = rq_data[ADDR_W-1:0];
	wire [16:0] d_x = rq_data[ADDR_W +: 17];
	wire [16:0] d_w = rq_data[ADDR_W + 17 +: 17];
	wire [16:0] d_nl = rq_data[ADDR_W + 34 +: 17];
	wire [LS-1:0] d_off = rq_data[ADDR_W + 51 +: LS];

	/* The row in progress (3-cycle setup pipeline isolates rq.rp -> daddr_ls -> m1_init -> r_n). */
	(* keep = "true", dont_touch = "true" *) reg active, setup_v, setup_v2, setup_v3;
	(* keep = "true", dont_touch = "true" *) reg [31:0] active_t, setup_v_t, setup_v2_t, setup_v3_t;
	(* keep = "true", dont_touch = "true" *) reg [51:0] setup_v_sl;
	(* keep = "true", dont_touch = "true" *) reg [35:0] setup_v2_hi;
	(* keep = "true", dont_touch = "true" *) reg [99:0] setup_v2_sl, setup_v3_sl;
	(* keep = "true", dont_touch = "true" *) reg [63:0] setup_v3_hi;
	(* keep = "true", dont_touch = "true" *) reg [135:0] setup_v3_m;
	(* keep = "true", dont_touch = "true" *) reg [99:0] active_p;
	(* keep = "true", dont_touch = "true" *) reg [135:0] active_m;
	(* keep = "true", dont_touch = "true" *) reg [11:0] lines_left_nz_t;
	(* keep = "true", dont_touch = "true" *) reg [11:0] r_last_group_t, r_last_group_m;
	(* keep = "true", dont_touch = "true" *) reg [7:0]  v0_t, v1_t;
	(* keep = "true", dont_touch = "true" *) reg [99:0] v0_sl, v1_sl;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [3:0] r_n_oh;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [95:0] r_n_oh_tree;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [4*LS-1:0] ptr_m;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [11:0] sh4_r_rep;
	reg [16:0] x;
	reg [1:0] x_lo_b;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg x_c2_lo_r, x_c2_hi_r;
	reg [16:0] rem;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [2:0] rem_lo_b, rem_lo_bc, rem_lo_bd, rem_lo_be, rem_lo_bf, rem_lo_bg, rem_lo_bh, rem_lo_bx;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg rem_hi4_r, rem_hi4_rb, rem_hi4_rc, rem_hi4_rd, rem_hi4_rg, rem_hi4_rh, rem_hi4_rx;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg rem3_rb, rem3_rc, rem3_rd, rem3_rg, rem3_rh, rem3_rx;
	reg rem_has_high;
	reg lpm1_ge7_r, lpm1_eq3_r;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [15:0] ng_init_k_r, ng_k_r;
	reg [2:0] r_n;
	reg r_last_group;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [2:0] n_geom_init_r, n_geom_init_rb, n_geom_init_rc;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [3:0] n_geom_init_oh_c;
	reg [2:0] room_l_init_r;
	reg [5:0] line_px_m1_r;
	reg [5:0] px_in_line_r;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [5:0] m1_in_line_a, m1_in_line_b;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg m1_ge8_r, m1_ge8_rb, line_px_m1_1b, line_px_m1_1c, line_px_m1_1d;
	reg [ADDR_W-1:0] drow;
	reg [ADDR_W-25:0] drow_hi_p1_r;
	reg [22:0] xb_r, xb_init_r;
	reg [16:0] lines_left;
	reg lines_left_nz;
	reg [LBITS-1:0] buf0;
	reg [LBITS-1:0] buf1;
	reg head;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [127:0] head_rep;
	localparam integer HSZ     = LBITS / 128;
	localparam integer BUF_HSZ = LBITS / 64;
	localparam integer PTR_REPS = (LINE_BYTES >= 64) ? 128 : 64;
	wire [LBITS-1:0] w0, w1;
	genvar ghs;
	generate
		for (ghs = 0; ghs < 128; ghs = ghs + 1) begin : g_head_sl
			assign w0[ghs*HSZ +: HSZ] = head_rep[ghs] ? buf1[ghs*HSZ +: HSZ] : buf0[ghs*HSZ +: HSZ];
			assign w1[ghs*HSZ +: HSZ] = head_rep[ghs] ? buf0[ghs*HSZ +: HSZ] : buf1[ghs*HSZ +: HSZ];
		end
	endgenerate
	(* keep = "true", dont_touch = "true" *) reg v0, v1;
	reg [LS-1:0] ptr;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [27:0] ptr_tree_pad;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [28*LS-1:0] ptr_tree;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [16*LS-1:0] ptr_tree_b;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [PTR_REPS*LS-1:0] ptr_rep_lo, ptr_rep_hi;

	/* Direct 3-bit nmax table from psl (cuts psl -> nmax from 12+ cmos3 to 3 cmos3). */
	wire [2:0] sh4;	/* log2 of S ps, modulo 8 as the 3-bit sum was */
	reg  [2:0] nmax;
	wire [ADDR_W-1:0] daddr;
	wire [2:0] room_t;
	wire [4:0] grp_co_unused;

	am_add #(.W(3)) a_sh4 (.a(psl), .b(ms2 ? 3'd1 : 3'd2), .ci(1'b0), .s(sh4), .co(grp_co_unused[0]));
	assign grp_co_unused[4] = 1'b0;
	always @(*) begin
		if (LINE_BYTES >= 64) begin
			case (psl)
			3'd3: nmax = 3'd2;
			3'd4: nmax = 3'd1;
			default: nmax = 3'd4;
			endcase
		end else begin
			case (psl)
			3'd2: nmax = 3'd2;
			3'd3, 3'd4: nmax = 3'd1;
			default: nmax = 3'd4;
			endcase
		end
	end
	reg [2:0] sh4_r, nmax_r, psl_r, n_geom_r;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [8:0] psl_r_rep;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg nmax_is1_r, nmax_is1_rb, nmax_is1_rc, nmax_is1_rd;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [3:0] nmax_is2_r;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [19:0] psl_oh_r;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [2:0] xb_ev_lo_r, xb_ev_hi_r;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [3:0] xb_odd_r;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [19:0] psl_oh_gb, psl_oh_gb2, psl_oh_gb3, psl_oh_gbm, psl_oh_gbm2;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [15:0] tiled_rep;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [5:0] tiled_da_r;
	/* Registered pixel byte offset (xb_r) + 24-bit Kogge-Stone daddr adder (<= 11 cmos3). */
	wire [18:0] x_t_in_init = {
		tiled_da_r[3] ? x[16:14] : 3'b000,
		tiled_da_r[4] ? x[13:10] : {2'b00, x[13:12]},
		tiled_da_r[2] ? x[9:6]   : x[11:8],
		tiled_da_r[5] ? x[5:2]   : x[7:4],
		tiled_da_r[1] ? 2'b00    : x[3:2],
		x[1:0]
	};
	wire [2:0] psl_ev_lo = {psl_oh_r[4], (psl_oh_r[3] | psl_oh_r[2]), (psl_oh_r[1] | psl_oh_r[0])};
	wire [2:0] psl_ev_hi = {psl_oh_r[9], (psl_oh_r[8] | psl_oh_r[7]), (psl_oh_r[6] | psl_oh_r[5])};
	wire [10:0] x_t_sh_init_lo =
		({11{psl_ev_lo[0]}} & x_t_in_init[10:0]) |
		({11{psl_ev_lo[1]}} & {x_t_in_init[8:0], 2'b00}) |
		({11{psl_ev_lo[2]}} & {x_t_in_init[6:0], 4'b0000});
	wire [11:0] x_t_sh_init_hi =
		({12{psl_ev_hi[0]}} & {4'd0, x_t_in_init[18:11]}) |
		({12{psl_ev_hi[1]}} & {2'd0, x_t_in_init[18:9]})  |
		({12{psl_ev_hi[2]}} & x_t_in_init[18:7]);
	wire [22:0] xb_init_w = {x_t_sh_init_hi, x_t_sh_init_lo};
	wire [23:0] da_xb24   = {
		xb_odd_r[3] ? xb_r[22:17]        : {1'b0, xb_r[22:18]},
		xb_odd_r[2] ? xb_r[16:11]        : xb_r[17:12],
		xb_odd_r[1] ? xb_r[10:5]         : xb_r[11:6],
		xb_odd_r[0] ? {xb_r[4:0], 1'b0}  : xb_r[5:0]
	};
	wire [23:0] da_a24    = drow[23:0];
	wire [23:0] da_p0     = da_a24 ^ da_xb24;
	wire [23:0] da_g0_n   = ~(da_a24 & da_xb24);
	wire [23:0] da_h0_n   = ~(da_a24 | da_xb24);
	wire [23:0] da_g1_p, da_h1_p, da_g2_n, da_h2_n, da_g3_p, da_h3_p, da_g4_n, da_h4_n, da_g5_p;
	wire [24:0] da_c;
	assign da_c[0] = 1'b0;
	genvar gda;
	generate
		for (gda = 0; gda < 24; gda = gda + 1) begin : g_da_ks
			if (gda >= 1) begin : g_da_l1_hi
				assign da_g1_p[gda] = ~(da_g0_n[gda] & (da_h0_n[gda] | da_g0_n[gda-1]));
				assign da_h1_p[gda] = ~(da_h0_n[gda] | da_h0_n[gda-1]);
			end else begin : g_da_l1_lo
				assign da_g1_p[gda] = ~da_g0_n[0];
				assign da_h1_p[gda] = ~da_h0_n[0];
			end
			if (gda >= 2) begin : g_da_l2_hi
				assign da_g2_n[gda] = ~(da_g1_p[gda] | (da_h1_p[gda] & da_g1_p[gda-2]));
				assign da_h2_n[gda] = ~(da_h1_p[gda] & da_h1_p[gda-2]);
			end else begin : g_da_l2_lo
				assign da_g2_n[gda] = ~da_g1_p[gda];
				assign da_h2_n[gda] = ~da_h1_p[gda];
			end
			if (gda >= 4) begin : g_da_l3_hi
				assign da_g3_p[gda] = ~(da_g2_n[gda] & (da_h2_n[gda] | da_g2_n[gda-4]));
				assign da_h3_p[gda] = ~(da_h2_n[gda] | da_h2_n[gda-4]);
			end else begin : g_da_l3_lo
				assign da_g3_p[gda] = ~da_g2_n[gda];
				assign da_h3_p[gda] = ~da_h2_n[gda];
			end
			if (gda >= 8) begin : g_da_l4_hi
				assign da_g4_n[gda] = ~(da_g3_p[gda] | (da_h3_p[gda] & da_g3_p[gda-8]));
				assign da_h4_n[gda] = ~(da_h3_p[gda] & da_h3_p[gda-8]);
			end else begin : g_da_l4_lo
				assign da_g4_n[gda] = ~da_g3_p[gda];
				assign da_h4_n[gda] = ~da_h3_p[gda];
			end
			if (gda >= 16) begin : g_da_l5_hi
				assign da_g5_p[gda] = ~(da_g4_n[gda] & (da_h4_n[gda] | da_g4_n[gda-16]));
			end else begin : g_da_l5_lo
				assign da_g5_p[gda] = ~da_g4_n[gda];
			end
			assign da_c[gda+1]  = (gda == 0)  ? ~da_g0_n[0] :
			                      (gda == 1)  ?  da_g1_p[1] :
			                      (gda < 4)   ? ~da_g2_n[gda] :
			                      (gda < 8)   ?  da_g3_p[gda] :
			                      (gda < 16)  ? ~da_g4_n[gda] : da_g5_p[gda];
			assign daddr[gda]   = da_p0[gda] ^ da_c[gda];
		end
	endgenerate
	assign daddr[ADDR_W-1:24] = da_c[24] ? drow_hi_p1_r : drow[ADDR_W-1:24];
	assign grp_co_unused[1] = 1'b0;
	assign grp_co_unused[2] = 1'b0;
	am_sub #(.W(3)) s_rt (.a(3'd4), .b({1'b0, x[1:0]}), .bi(1'b0), .d(room_t), .bo(grp_co_unused[3]));
	wire [2:0] rem_limit = rem_has_high ? 3'd4 : rem[2:0];

	reg [LS-1:0] daddr_ls_lin_r;

	/* Setup-stage linear byte offset (computed from registered x, drow, psl_r during setup_v). */
	wire [LS-1:0] x_b_lin_setup =
		({LS{psl_oh_r[10]}} & x[LS-1:0]) |
		({LS{psl_oh_r[11]}} & {x[LS-2:0], 1'b0}) |
		({LS{psl_oh_r[12]}} & {x[LS-3:0], 2'b00}) |
		({LS{psl_oh_r[13]}} & {x[LS-4:0], 3'b000}) |
		({LS{psl_oh_r[14]}} & {x[LS-5:0], 4'b0000});
	wire [LS-1:0] daddr_ls_init;
	wire [2:0] dls_hi0, dls_hi1;
	wire dls_c0, dls_c10, dls_c11;
	am_add #(.W(3))    a_dls_lo (.a(drow[2:0]),    .b(x_b_lin_setup[2:0]),    .ci(1'b0), .s(daddr_ls_init[2:0]), .co(dls_c0));
	am_add #(.W(LS-3)) a_dls_h0 (.a(drow[LS-1:3]), .b(x_b_lin_setup[LS-1:3]), .ci(1'b0), .s(dls_hi0[LS-4:0]),    .co(dls_c10));
	am_add #(.W(LS-3)) a_dls_h1 (.a(drow[LS-1:3]), .b(x_b_lin_setup[LS-1:3]), .ci(1'b1), .s(dls_hi1[LS-4:0]),    .co(dls_c11));
	assign daddr_ls_init[LS-1:3] = dls_c0 ? dls_hi1[LS-4:0] : dls_hi0[LS-4:0];
	wire dals_init_co = (dls_c0 ? dls_c11 : dls_c10) & dls_c10;

	wire [5:0] line_px_m1_w = (LS >= 6) ? (
		(psl_r_rep[8:6] == 3'd0) ? 6'd63 : (psl_r_rep[8:6] == 3'd1) ? 6'd31 :
		(psl_r_rep[8:6] == 3'd2) ? 6'd15 : (psl_r_rep[8:6] == 3'd3) ? 6'd7  : 6'd3
	) : (
		(psl_r_rep[8:6] == 3'd0) ? 6'd31 : (psl_r_rep[8:6] == 3'd1) ? 6'd15 :
		(psl_r_rep[8:6] == 3'd2) ? 6'd7  : (psl_r_rep[8:6] == 3'd3) ? 6'd3  : 6'd1
	);
	wire [LS-1:0] drow_sh_w =
		({LS{psl_oh_r[15]}} & drow[LS-1:0]) |
		({LS{psl_oh_r[16]}} & {1'b0, drow[LS-1:1]}) |
		({LS{psl_oh_r[17]}} & {2'd0, drow[LS-1:2]}) |
		({LS{psl_oh_r[18]}} & {3'd0, drow[LS-1:3]}) |
		({LS{psl_oh_r[19]}} & {4'd0, drow[LS-1:4]});
	wire [LS-1:0] px_raw_w;
	wire [2:0]    px_s_lo;
	wire [LS-4:0] px_s_h0, px_s_h1;
	wire px_c0, px_ch0, px_ch1;
	am_add #(.W(3))    a_px_lo (.a(drow_sh_w[2:0]),    .b(x_t_in_init[2:0]),    .ci(1'b0), .s(px_s_lo), .co(px_c0));
	am_add #(.W(LS-3)) a_px_h0 (.a(drow_sh_w[LS-1:3]), .b(x_t_in_init[LS-1:3]), .ci(1'b0), .s(px_s_h0), .co(px_ch0));
	am_add #(.W(LS-3)) a_px_h1 (.a(drow_sh_w[LS-1:3]), .b(x_t_in_init[LS-1:3]), .ci(1'b1), .s(px_s_h1), .co(px_ch1));
	assign px_raw_w = {px_c0 ? px_s_h1 : px_s_h0, px_s_lo};
	wire px_init_co_unused = (px_c0 ? px_ch1 : px_ch0) & px_ch0;
	wire [5:0] daddr_ls_init_px = {{(6 - LS){1'b0}}, (px_raw_w & line_px_m1_w[LS-1:0])};

	function [2:0] sub4_2b;
		input [1:0] b;
		case (b)
		2'd0: sub4_2b = 3'd4;
		2'd1: sub4_2b = 3'd3;
		2'd2: sub4_2b = 3'd2;
		2'd3: sub4_2b = 3'd1;
		endcase
	endfunction

	/* Carry-free 6-bit increment by 1..4 (zero CARRY4). */
	function [5:0] fn_add6;
		input [5:0] a;
		input [2:0] b;
		reg [1:0] s0, s1, s2;
		reg c2, c4;
		begin
			s0[0] = a[0] ^ b[0];
			s0[1] = a[1] ^ b[1] ^ (a[0] & b[0]);
			c2    = (a[1] & b[1]) | ((a[1] ^ b[1]) & (a[0] & b[0]));
			s1[0] = a[2] ^ b[2] ^ c2;
			s1[1] = a[3] ^ ((a[2] & b[2]) | ((a[2] ^ b[2]) & c2));
			c4    = a[3] & ((a[2] & b[2]) | ((a[2] ^ b[2]) & c2));
			s2[0] = a[4] ^ c4;
			s2[1] = a[5] ^ (a[4] & c4);
			fn_add6 = {s2, s1, s0};
		end
	endfunction

	/* Carry-free 4-bit subtraction by 1..4 (zero CARRY4). */
	function [3:0] fn_sub4;
		input [3:0] a;
		input [2:0] b;
		reg [2:0] d_lo;
		reg bo1, bo2, bo3;
		begin
			d_lo[0] = a[0] ^ b[0];
			bo1     = ~a[0] & b[0];
			d_lo[1] = a[1] ^ b[1] ^ bo1;
			bo2     = (~a[1] & b[1]) | (~(a[1] ^ b[1]) & bo1);
			d_lo[2] = a[2] ^ b[2] ^ bo2;
			bo3     = (~a[2] & b[2]) | (~(a[2] ^ b[2]) & bo2);
			fn_sub4 = {a[3] ^ bo3, d_lo};
		end
	endfunction

	/* Carry-free LS-bit subtraction (zero raw '-' in byte-shifter/BE gen). */
	function [6:0] fn_sub7;
		input [6:0] a;
		input [6:0] b;
		integer si;
		reg [6:0] d;
		reg bo;
		begin
			bo = 1'b0;
			for (si = 0; si < 7; si = si + 1) begin
				d[si] = a[si] ^ b[si] ^ bo;
				bo    = (~a[si] & b[si]) | (~(a[si] ^ b[si]) & bo);
			end
			fn_sub7 = d;
		end
	endfunction

	/* Carry-free 6-bit subtraction by 0..63 (for initial line room m1 = lpm1 - px). */
	function [5:0] fn_sub6;
		input [5:0] a;
		input [5:0] b;
		integer si;
		reg [5:0] d;
		reg bo;
		begin
			bo = 1'b0;
			for (si = 0; si < 6; si = si + 1) begin
				d[si] = a[si] ^ b[si] ^ bo;
				bo    = (~a[si] & b[si]) | (~(a[si] ^ b[si]) & bo);
			end
			fn_sub6 = d;
		end
	endfunction

	/* Fast step for m1_in_line (remaining pixels in line - 1) and r_n_next (<= 11 cmos3). */
	function [3:0] fn_sub3_k;
		input [2:0] a;
		input [2:0] k;
		begin
			case (k)
			3'd1: fn_sub3_k = {a == 3'd0, (a[2] ^ (~|a[1:0])), (a[1] ^ ~a[0]), ~a[0]};
			3'd2: fn_sub3_k = {(a < 3'd2), (a[2] ^ ~a[1]), ~a[1], a[0]};
			3'd3: fn_sub3_k = {(a < 3'd3), (a[2] ^ (~&a[1:0])), (a[1] ^ a[0]), ~a[0]};
			default: fn_sub3_k = {~a[2], ~a[2], a[1:0]};
			endcase
		end
	endfunction
	function [3:0] fn_sub4_k;
		input [3:0] a;
		input [2:0] k;
		begin
			case (k)
			3'd1: fn_sub4_k = {(a[3] ^ (~|a[2:0])), (a[2] ^ (~|a[1:0])), (a[1] ^ ~a[0]), ~a[0]};
			3'd2: fn_sub4_k = {(a[3] ^ (~|a[2:1])), (a[2] ^ ~a[1]), ~a[1], a[0]};
			3'd3: fn_sub4_k = {(a[3] ^ (a[2:0] < 3'd3)), (a[2] ^ (~&a[1:0])), (a[1] ^ a[0]), ~a[0]};
			default: fn_sub4_k = {~a[3] ^ (1'b0) ? (~a[2] ? ~a[3] : a[3]) : a[3], ~a[2], a[1:0]};
			endcase
		end
	endfunction
	wire [2:0] room_l_k_w [1:4];
	wire [2:0] room_t_k_w [1:4];
	wire [5:0] m1_next_k_w [1:4];
	wire [3:0] m1_ge8_next_k_w;

	genvar gk_p;
	generate
		wire [1:0] x_p_k [1:4];
		for (gk_p = 1; gk_p <= 4; gk_p = gk_p + 1) begin : g_p_k
			wire [5:0] m1_src = (gk_p <= 2) ? m1_in_line_a : m1_in_line_b;
			wire       m1_ge8_k = (gk_p <= 2) ? m1_ge8_r      : m1_ge8_rb;
			wire       lp_m1_k  = (gk_p <= 2) ? line_px_m1_r[1] : line_px_m1_1b;

			/* Fast constant-k subtraction of m1_in_line (k = 1..4). */
			wire [3:0] m1_sub_k = fn_sub3_k(m1_src[2:0], gk_p[2:0]);
			wire       m1_bo3_k = m1_sub_k[3];
			wire [2:0] m1_hi_k  = {
				m1_src[5] ^ (m1_bo3_k & ~m1_src[3] & ~m1_src[4]),
				m1_src[4] ^ (m1_bo3_k & ~m1_src[3]),
				m1_src[3] ^ m1_bo3_k
			};
			wire       m1_wrap_k = !m1_ge8_k && m1_bo3_k;
			assign m1_next_k_w[gk_p]       = m1_wrap_k ? line_px_m1_r : {m1_hi_k, m1_sub_k[2:0]};
			assign m1_ge8_next_k_w[gk_p-1] = m1_wrap_k ? (|line_px_m1_r[5:3]) : (|m1_hi_k);

			wire [2:0] m1_a3 = m1_src[2:0];
			wire       a_lt_k = (gk_p == 1) ? (~|m1_a3) :
			                    (gk_p == 2) ? (~m1_a3[2] & ~m1_a3[1]) :
			                    (gk_p == 3) ? (~m1_a3[2] & ~(m1_a3[1] & m1_a3[0])) : (~m1_a3[2]);
			wire rl_is4, rl_is3, rl_is2, rl_is1;
			if (gk_p == 1) begin : g_rl1
				assign rl_is4 = m1_ge8_k | m1_a3[2] | (a_lt_k & lp_m1_k);
				assign rl_is3 = ~m1_ge8_k & (~m1_a3[2] & m1_a3[1] & m1_a3[0]);
				assign rl_is2 = ~m1_ge8_k & ((~m1_a3[2] & m1_a3[1] & ~m1_a3[0]) | (a_lt_k & ~lp_m1_k));
				assign rl_is1 = ~m1_ge8_k & (~m1_a3[2] & ~m1_a3[1] & m1_a3[0]);
			end else if (gk_p == 2) begin : g_rl2
				assign rl_is4 = m1_ge8_k | (m1_a3[2] & (m1_a3[1] | m1_a3[0])) | (a_lt_k & lp_m1_k);
				assign rl_is3 = ~m1_ge8_k & (m1_a3[2] & ~m1_a3[1] & ~m1_a3[0]);
				assign rl_is2 = ~m1_ge8_k & ((~m1_a3[2] & m1_a3[1] & m1_a3[0]) | (a_lt_k & ~lp_m1_k));
				assign rl_is1 = ~m1_ge8_k & (~m1_a3[2] & m1_a3[1] & ~m1_a3[0]);
			end else if (gk_p == 3) begin : g_rl3
				assign rl_is4 = m1_ge8_k | (m1_a3[2] & m1_a3[1]) | (a_lt_k & lp_m1_k);
				assign rl_is3 = ~m1_ge8_k & (m1_a3[2] & ~m1_a3[1] & m1_a3[0]);
				assign rl_is2 = ~m1_ge8_k & ((m1_a3[2] & ~m1_a3[1] & ~m1_a3[0]) | (a_lt_k & ~lp_m1_k));
				assign rl_is1 = ~m1_ge8_k & (~m1_a3[2] & m1_a3[1] & m1_a3[0]);
			end else begin : g_rl4
				assign rl_is4 = m1_ge8_k | (&m1_a3) | (a_lt_k & lp_m1_k);
				assign rl_is3 = ~m1_ge8_k & (m1_a3[2] & m1_a3[1] & ~m1_a3[0]);
				assign rl_is2 = ~m1_ge8_k & ((m1_a3[2] & ~m1_a3[1] & m1_a3[0]) | (a_lt_k & ~lp_m1_k));
				assign rl_is1 = ~m1_ge8_k & (m1_a3[2] & ~m1_a3[1] & ~m1_a3[0]);
			end
			assign room_l_k_w[gk_p] = rl_is4 ? 3'd4 : rl_is3 ? 3'd3 : rl_is2 ? 3'd2 : 3'd1;
			assign room_t_k_w[gk_p] = sub4_2b(x_p_k[gk_p]);
		end
	endgenerate

	wire [5:0] m1_next_w = (r_n_oh[0] ? m1_next_k_w[1] : 6'd0) |
	                       (r_n_oh[1] ? m1_next_k_w[2] : 6'd0) |
	                       (r_n_oh[2] ? m1_next_k_w[3] : 6'd0) |
	                       (r_n_oh[3] ? m1_next_k_w[4] : 6'd0);
	wire m1_ge8_next_w   = |(r_n_oh & m1_ge8_next_k_w);
	wire [2:0] room_l_fast = (r_n_oh[0] ? room_l_k_w[1] : 3'd0) |
	                         (r_n_oh[1] ? room_l_k_w[2] : 3'd0) |
	                         (r_n_oh[2] ? room_l_k_w[3] : 3'd0) |
	                         (r_n_oh[3] ? room_l_k_w[4] : 3'd0);

	reg [2:0] room_l_limit_r;
	wire [2:0] n = r_n;

	/* Free-running 3-level static ms2/psl config fanout tree (FO <= 12, zero raw ms2 fanout). */
	reg ms2_s1_on, ms2_s1_raw, ms2_s1_p0, ms2_s1_p1, ms2_s1_p2, ms2_s1_p3, ms2_s1_p4;
	(* keep = "true", dont_touch = "true" *) reg [7:0]  ms2_l2_raw, ms2_l2_p2, ms2_l2_p3, ms2_l2_p4;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  ms2_l2_p1, ms2_l2_gb, ms2_p0_nptr;
	(* keep = "true", dont_touch = "true" *) reg [1:0]  ms2_l2_p0;
	(* keep = "true", dont_touch = "true" *) reg [63:0] ms2_w_raw, ms2_w_p2, ms2_w_p3, ms2_w_p4;
	(* keep = "true", dont_touch = "true" *) reg [31:0] ms2_w_p1;
	(* keep = "true", dont_touch = "true" *) reg [15:0] ms2_w_p0;
	(* keep = "true", dont_touch = "true" *) reg [19:0] ms2_gb_r;

	wire [6:0] gb_init_k [1:4], gb_init_c [1:4], gb_init_c2 [1:4], gb_m1_init_k [1:4], gb_m1_init_c [1:4];
	wire [4:0] grp_nb_init_k [1:4];
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [27:0] gb_r_v, gb_r_vb, gb_r_v1, gb_r_v1c, gb_r_v1b, gb_m1_r_v;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [23:0] need2_cand_r, shift_ge_cand_r, two_used_cand_r, two_used_cand_rb;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [15:0] sg_geB_r, n2_geB_r, setup_v2_cand;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [16*(LS-2)-1:0] sg_slo_r, n2_slo_r;
	reg  [3:0] n2_init_cand_r, sg_init_cand_r, tw_init_cand_r, tw_init_cand_rb;
	reg  [19:0] grp_nb_r_v;
	wire [6:0] gb_k [1:4], gb_kb [1:4], gb_k1 [1:4], gb_k1c [1:4], gb_k1b [1:4], gb_m1_k [1:4];
	wire [4:0] grp_nb_k [1:4];
	assign x_p_k[1] = (x[1:0] == 2'd0) ? 2'd1 : (x[1:0] == 2'd1) ? 2'd2 : (x[1:0] == 2'd2) ? 2'd3 : 2'd0;
	assign x_p_k[2] = {~x[1], x[0]};
	assign x_p_k[3] = (x[1:0] == 2'd0) ? 2'd3 : (x[1:0] == 2'd1) ? 2'd0 : (x[1:0] == 2'd2) ? 2'd1 : 2'd2;
	assign x_p_k[4] = x[1:0];

	genvar gk;
	generate
		for (gk = 1; gk <= 4; gk = gk + 1) begin : g_spec_k
			localparam [6:0] GB_M0 = {gk[5:0], 1'b0};
			localparam [6:0] GB0 = {gk[4:0], 2'b00};
			localparam [6:0] GB1 = {gk[3:0], 3'b000};
			localparam [6:0] GB2 = {gk[2:0], 4'b0000};
			localparam [6:0] GB3 = {gk[1:0], 5'b00000};
			localparam [6:0] GB4 = {gk[0],   6'b000000};
			localparam [6:0] GM_M0 = GB_M0 - 7'd1;
			localparam [6:0] GM0 = GB0 - 7'd1;
			localparam [6:0] GM1 = GB1 - 7'd1;
			localparam [6:0] GM2 = GB2 - 7'd1;
			localparam [6:0] GM3 = GB3 - 7'd1;
			localparam [6:0] GM4 = GB4 - 7'd1;
			wire [2:0] psl_k = (gk <= 2) ? psl_r_rep[2:0] : psl_r_rep[5:3];
			wire [4:0] psl_gb_oh   = psl_oh_gb[(gk-1)*5 +: 5];
			wire [4:0] psl_gb_oh2  = psl_oh_gb2[(gk-1)*5 +: 5];
			wire [4:0] psl_gb_oh3  = psl_oh_gb3[(gk-1)*5 +: 5];
			wire [4:0] psl_gbm_oh  = psl_oh_gbm[(gk-1)*5 +: 5];
			wire [4:0] psl_gbm_oh2 = psl_oh_gbm2[(gk-1)*5 +: 5];
			assign gb_init_k[gk] = ms2_gb_r[(gk-1)*5 + 0] ?
				(({7{psl_gb_oh[0]}} & GB_M0) | ({7{psl_gb_oh[1]}} & GB0) |
				 ({7{psl_gb_oh[2]}} & GB1) | ({7{psl_gb_oh[3]}} & GB2) | ({7{psl_gb_oh[4]}} & GB3)) :
				(({7{psl_gb_oh[0]}} & GB0) | ({7{psl_gb_oh[1]}} & GB1) |
				 ({7{psl_gb_oh[2]}} & GB2) | ({7{psl_gb_oh[3]}} & GB3) | ({7{psl_gb_oh[4]}} & GB4));
			assign gb_init_c[gk] = ms2_gb_r[(gk-1)*5 + 1] ?
				(({7{psl_gb_oh2[0]}} & GB_M0) | ({7{psl_gb_oh2[1]}} & GB0) |
				 ({7{psl_gb_oh2[2]}} & GB1) | ({7{psl_gb_oh2[3]}} & GB2) | ({7{psl_gb_oh2[4]}} & GB3)) :
				(({7{psl_gb_oh2[0]}} & GB0) | ({7{psl_gb_oh2[1]}} & GB1) |
				 ({7{psl_gb_oh2[2]}} & GB2) | ({7{psl_gb_oh2[3]}} & GB3) | ({7{psl_gb_oh2[4]}} & GB4));
			assign gb_init_c2[gk] = ms2_gb_r[(gk-1)*5 + 2] ?
				(({7{psl_gb_oh3[0]}} & GB_M0) | ({7{psl_gb_oh3[1]}} & GB0) |
				 ({7{psl_gb_oh3[2]}} & GB1) | ({7{psl_gb_oh3[3]}} & GB2) | ({7{psl_gb_oh3[4]}} & GB3)) :
				(({7{psl_gb_oh3[0]}} & GB0) | ({7{psl_gb_oh3[1]}} & GB1) |
				 ({7{psl_gb_oh3[2]}} & GB2) | ({7{psl_gb_oh3[3]}} & GB3) | ({7{psl_gb_oh3[4]}} & GB4));
			assign gb_m1_init_k[gk] = ms2_gb_r[(gk-1)*5 + 3] ?
				(({7{psl_gbm_oh[0]}} & GM_M0) | ({7{psl_gbm_oh[1]}} & GM0) |
				 ({7{psl_gbm_oh[2]}} & GM1) | ({7{psl_gbm_oh[3]}} & GM2) | ({7{psl_gbm_oh[4]}} & GM3)) :
				(({7{psl_gbm_oh[0]}} & GM0) | ({7{psl_gbm_oh[1]}} & GM1) |
				 ({7{psl_gbm_oh[2]}} & GM2) | ({7{psl_gbm_oh[3]}} & GM3) | ({7{psl_gbm_oh[4]}} & GM4));
			assign gb_m1_init_c[gk] = ms2_gb_r[(gk-1)*5 + 4] ?
				(({7{psl_gbm_oh2[0]}} & GM_M0) | ({7{psl_gbm_oh2[1]}} & GM0) |
				 ({7{psl_gbm_oh2[2]}} & GM1) | ({7{psl_gbm_oh2[3]}} & GM2) | ({7{psl_gbm_oh2[4]}} & GM3)) :
				(({7{psl_gbm_oh2[0]}} & GM0) | ({7{psl_gbm_oh2[1]}} & GM1) |
				 ({7{psl_gbm_oh2[2]}} & GM2) | ({7{psl_gbm_oh2[3]}} & GM3) | ({7{psl_gbm_oh2[4]}} & GM4));
			am_shift #(.W(5), .SW(3)) h_nb_k (.a(gk[4:0]), .amt(psl_k), .left(1'b1), .arith(1'b0), .y(grp_nb_init_k[gk]));

			assign gb_k[gk]     = gb_r_v[(gk-1)*7 +: 7];
			assign gb_kb[gk]    = gb_r_vb[(gk-1)*7 +: 7];
			assign gb_k1[gk]    = gb_r_v1[(gk-1)*7 +: 7];
			assign gb_k1c[gk]   = gb_r_v1c[(gk-1)*7 +: 7];
			assign gb_k1b[gk]   = gb_r_v1b[(gk-1)*7 +: 7];
			assign gb_m1_k[gk]  = gb_m1_r_v[(gk-1)*7 +: 7];
			assign grp_nb_k[gk] = grp_nb_r_v[(gk-1)*5 +: 5];
		end
	endgenerate

	/* Single-path fast pointer CLA ([LS-1:2], <= 8 cmos3) + direct wrap-carry candidates (<= 11 cmos3). */
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [47:0] r_n_tree;
	wire [16*LS-1:0] nptr_tree;
	genvar gpt, gkk;
	generate
		for (gpt = 0; gpt < 16; gpt = gpt + 1) begin : g_nptr_t
			localparam integer RO_IDX = (gpt < 8) ? 12 : 16;
			wire [3:0] rnoh_t = r_n_oh_tree[RO_IDX +: 4];
			wire [LS-1:0] pt_a = ptr_tree[gpt*LS +: LS];
			wire [LS-3:0] pt_hi_a = pt_a[LS-1:2];
			wire [LS-3:0] pt_hi_b = ptr_tree_b[gpt*LS+2 +: LS-2];
			wire [LS-3:0] np_sum_k [1:4];
			for (gkk = 1; gkk <= 4; gkk = gkk + 1) begin : g_npk
				wire [LS-3:0] pt_hi = (gkk <= 2) ? pt_hi_a : pt_hi_b;
				wire [LS-3:0] gb_hi = (gpt < 4)  ? gb_k[gkk][LS-1:2]  :
				                      (gpt < 8)  ? gb_kb[gkk][LS-1:2] :
				                      (gpt < 12) ? gb_k1[gkk][LS-1:2] : gb_k1c[gkk][LS-1:2];
				wire gb_lo1 = (gpt < 4) ? gb_k[gkk][1] :
				              (gpt < 8) ? gb_kb[gkk][1] :
				              (gpt < 12) ? gb_k1[gkk][1] : gb_k1c[gkk][1];
				wire [LS-3:0] kp0   = pt_hi ^ gb_hi;
				wire [LS-3:0] kg0n  = ~(pt_hi & gb_hi);
				wire [LS-3:0] kh0n  = ~(pt_hi | gb_hi);
				wire kc0 = pt_a[1] & gb_lo1;
				wire [LS-2:0] kc;
				assign kc[0] = kc0;
				assign kc[1] = ~(kg0n[0] & (kh0n[0] | ~kc0));
				assign kc[2] = ~(kg0n[1] & (kh0n[1] | (kg0n[0] & (kh0n[0] | ~kc0))));
				if (LS >= 6) begin : g_npk6
					wire kg1n_2 = kg0n[2] & (kh0n[2] | kg0n[1]);
					wire kh1n_2 = kh0n[2] | kh0n[1];
					assign kc[3] = ~(kg1n_2 & (kh1n_2 | (kg0n[0] & (kh0n[0] | ~kc0))));
				end
				assign np_sum_k[gkk] = kp0 ^ kc[LS-3:0];
			end
			assign nptr_tree[gpt*LS +: 2] = {pt_a[1] ^ (ms2_p0_nptr[gpt / 4] && (rnoh_t[0] || rnoh_t[2])), pt_a[0]};
			assign nptr_tree[gpt*LS+2 +: LS-2] =
				({(LS-2){rnoh_t[0]}} & np_sum_k[1]) |
				({(LS-2){rnoh_t[1]}} & np_sum_k[2]) |
				({(LS-2){rnoh_t[2]}} & np_sum_k[3]) |
				({(LS-2){rnoh_t[3]}} & np_sum_k[4]);
		end
	endgenerate

	/* Speculative wrap-carry need2/shift_ge/two_used candidates from ptr_tree[16..27] (<= 11 cmos3, FO <= 12). */
	wire [3:0] n2_next_cand_wa, n2_next_cand_wb, sg_next_cand_w, tw_next_cand_w;
	wire [3:0] n2_init_cand_w, sg_init_cand_w, tw_init_cand_w;
	wire [16*(LS-1)-1:0] sg_sum_init_v, n2_sum_init_v;
	wire [31:0] cand_init_co_unused;
	genvar gsc, gkp;
	generate
		for (gkp = 1; gkp <= 4; gkp = gkp + 1) begin : g_cand_init_p
			for (gsc = 0; gsc < 4; gsc = gsc + 1) begin : g_cand_init_s
				localparam integer CI_IDX = (gkp - 1) * 4 + gsc;
				wire [LS-2:0] sg_sum_w, n2_sum_w;
				am_add #(.W(LS-1)) a_sg_ab (.a({1'b0, gb_init_c[gkp][LS-1:2]}),  .b({1'b0, gb_init_c2[gsc+1][LS-1:2]}),  .ci(1'b0), .s(sg_sum_w), .co(cand_init_co_unused[2*CI_IDX]));
				am_add #(.W(LS-1)) a_n2_ab (.a({1'b0, gb_init_c2[gkp][LS-1:2]}), .b({1'b0, gb_m1_init_c[gsc+1][LS-1:2]}), .ci(1'b0), .s(n2_sum_w), .co(cand_init_co_unused[2*CI_IDX+1]));
				assign sg_sum_init_v[CI_IDX*(LS-1) +: (LS-1)] = sg_sum_w;
				assign n2_sum_init_v[CI_IDX*(LS-1) +: (LS-1)] = n2_sum_w;
			end
		end
		for (gsc = 0; gsc < 4; gsc = gsc + 1) begin : g_cand_k
			wire [3:0]    rnoh_ca = (gsc < 2) ? r_n_oh_tree[20 +: 4] : r_n_oh_tree[24 +: 4];
			wire [3:0]    rnoh_cb = (gsc < 2) ? r_n_oh_tree[24 +: 4] : r_n_oh_tree[20 +: 4];
			wire [LS-3:0] pt_c1   = ptr_tree[(16 + gsc)*LS + 2 +: LS-2];
			wire [LS-3:0] pt_sg   = ptr_tree[(20 + gsc)*LS + 2 +: LS-2];
			wire [LS-3:0] pt_n2   = ptr_tree[(24 + gsc)*LS + 2 +: LS-2];
			wire          n2_ci   = |ptr_tree[(20 + gsc)*LS +: 2];
			wire [6:0] gb_sg_w    = gb_k1b[gsc + 1];
			wire [6:0] gb_n2_w    = gb_m1_k[gsc + 1];
			wire [3:0] sg_co_k, n2_co_g_k, n2_co_p_k, c2_n2_k;
			for (gkp = 1; gkp <= 4; gkp = gkp + 1) begin : g_ck
				localparam integer C_IDX = (gkp - 1) * 4 + gsc;
				wire [LS-3:0] a_hi = gb_k1b[gkp][LS-1:2];
				wire [LS-3:0] s_sg = sg_slo_r[C_IDX*(LS-2) +: (LS-2)];
				wire [LS-3:0] s_n2 = n2_slo_r[C_IDX*(LS-2) +: (LS-2)];
				wire          geB_sg = sg_geB_r[C_IDX];
				wire          geB_n2 = n2_geB_r[C_IDX];
				wire c1, c2_sg, c2_n2;
				if (LS == 5) begin : g_co5
					wire [2:0] c1_g = ~(pt_c1 & a_hi), c1_h = ~(pt_c1 | a_hi);
					assign c1    = (~(c1_g[2] & (c1_h[2] | c1_g[1]))) | ((~(c1_h[2] | c1_h[1])) & ~c1_g[0]);
					wire [2:0] sg_g = ~(pt_sg & s_sg), sg_h = ~(pt_sg | s_sg);
					assign c2_sg = (~(sg_g[2] & (sg_h[2] | sg_g[1]))) | ((~(sg_h[2] | sg_h[1])) & ~sg_g[0]);
					wire [2:0] n2_g = ~(pt_n2 & s_n2), n2_h = ~(pt_n2 | s_n2);
					wire n2_g0   = n2_g[0] & (n2_h[0] | ~n2_ci);
					assign c2_n2 = (~(n2_g[2] & (n2_h[2] | n2_g[1]))) | ((~(n2_h[2] | n2_h[1])) & ~n2_g0);
				end else begin : g_co6
					wire [3:0] c1_g = ~(pt_c1 & a_hi), c1_h = ~(pt_c1 | a_hi);
					assign c1    = (~(c1_g[3] & (c1_h[3] | c1_g[2]))) | ((~(c1_h[3] | c1_h[2])) & (~(c1_g[1] & (c1_h[1] | c1_g[0]))));
					wire [3:0] sg_g = ~(pt_sg & s_sg), sg_h = ~(pt_sg | s_sg);
					assign c2_sg = (~(sg_g[3] & (sg_h[3] | sg_g[2]))) | ((~(sg_h[3] | sg_h[2])) & (~(sg_g[1] & (sg_h[1] | sg_g[0]))));
					wire [3:0] n2_g = ~(pt_n2 & s_n2), n2_h = ~(pt_n2 | s_n2);
					wire n2_c1_p = ~n2_g[0] | (~n2_h[0] & n2_ci);
					wire n2_c2_p = ~n2_g[1] | (~n2_h[1] & n2_c1_p);
					assign c2_n2 = (~(n2_g[3] & (n2_h[3] | n2_g[2]))) | ((~(n2_h[3] | n2_h[2])) & n2_c2_p);
				end
				assign sg_co_k[gkp - 1]   = geB_sg ? (~c1 | c2_sg) : (~c1 & c2_sg);
				assign n2_co_g_k[gkp - 1] = geB_n2 & ~c1;
				assign n2_co_p_k[gkp - 1] = geB_n2 | ~c1;
				assign c2_n2_k[gkp - 1]   = c2_n2;
			end
			wire sg_co  = |(rnoh_ca & sg_co_k);
			wire n2_co_a = (|(rnoh_ca & n2_co_g_k)) | (|(rnoh_ca & n2_co_p_k & c2_n2_k));
			wire n2_co_b = (|(rnoh_cb & n2_co_g_k)) | (|(rnoh_cb & n2_co_p_k & c2_n2_k));
			wire [LS-1:0] pt_pm  = ptr_m[gsc*LS +: LS];
			wire [6:0]    gbi_pm = gb_init_c[gsc + 1];
			wire [6:0]    gbm_pm = gb_m1_init_k[gsc + 1];
			wire [2:0] p_gbi = pt_pm[4:2] | gbi_pm[4:2];
			wire [2:0] g_gbi = pt_pm[4:2] & gbi_pm[4:2];
			wire co4_gbi = g_gbi[2] | (p_gbi[2] & g_gbi[1]) | (p_gbi[2] & p_gbi[1] & g_gbi[0]);
			wire ci2_gbm = |pt_pm[1:0];
			wire [2:0] p_gbm = pt_pm[4:2] | gbm_pm[4:2];
			wire [2:0] g_gbm = pt_pm[4:2] & gbm_pm[4:2];
			wire co4_gbm = g_gbm[2] | (p_gbm[2] & g_gbm[1]) | (p_gbm[2] & p_gbm[1] & g_gbm[0]) | (p_gbm[2] & p_gbm[1] & p_gbm[0] & ci2_gbm);
			if (LS == 5) begin : g_cand_ls5
				assign sg_next_cand_w[gsc]  = (|gb_sg_w[6:5]) || sg_co;
				assign n2_next_cand_wa[gsc] = (|gb_n2_w[6:5]) || n2_co_a;
				assign n2_next_cand_wb[gsc] = (|gb_n2_w[6:5]) || n2_co_b;
				assign tw_next_cand_w[gsc]  = gb_sg_w[6] || (gb_sg_w[5] && sg_co);
				assign sg_init_cand_w[gsc]  = (|gbi_pm[6:5]) || co4_gbi;
				assign tw_init_cand_w[gsc]  = gbi_pm[6] || (gbi_pm[5] && co4_gbi);
				assign n2_init_cand_w[gsc]  = (|gbm_pm[6:5]) || co4_gbm;
			end else begin : g_cand_ls6
				wire co5_gbi = (pt_pm[5] & gbi_pm[5]) | ((pt_pm[5] | gbi_pm[5]) & co4_gbi);
				wire co5_gbm = (pt_pm[5] & gbm_pm[5]) | ((pt_pm[5] | gbm_pm[5]) & co4_gbm);
				assign sg_next_cand_w[gsc]  = gb_sg_w[6] || sg_co;
				assign n2_next_cand_wa[gsc] = gb_n2_w[6] || n2_co_a;
				assign n2_next_cand_wb[gsc] = gb_n2_w[6] || n2_co_b;
				assign tw_next_cand_w[gsc]  = gb_sg_w[6] && sg_co;
				assign sg_init_cand_w[gsc]  = gbi_pm[6] || co5_gbi;
				assign tw_init_cand_w[gsc]  = gbi_pm[6] && co5_gbi;
				assign n2_init_cand_w[gsc]  = gbm_pm[6] || co5_gbm;
			end
		end
	endgenerate

	wire [5:0] need2_a_w, need2_b_w, shift_ge_r_w, shift_ge_t1_w, shift_ge_p_w, two_used_a_w, two_used_b_w, two_used_c_w, two_used_d_w, two_used_e_w;
	wire [11:0] two_used_t_w, two_used_tb_w, two_used_t1_w, two_used_t1b_w;
	genvar grc;
	generate
		for (grc = 0; grc < 6; grc = grc + 1) begin : g_ptr_cmp_r
			wire [3:0] rnoh_c  = (grc < 3) ? r_n_oh_tree[24 +: 4] : r_n_oh_tree[28 +: 4];
			wire [3:0] rnoh_nb = (grc < 3) ? r_n_oh_tree[56 +: 4] : r_n_oh_tree[60 +: 4];
			wire [3:0] rnoh_tc = (grc < 3) ? r_n_oh_tree[68 +: 4] : r_n_oh_tree[72 +: 4];
			wire [3:0] rnoh_td = (grc < 3) ? r_n_oh_tree[76 +: 4] : r_n_oh_tree[80 +: 4];
			wire [3:0] rnoh_te = (grc < 3) ? r_n_oh_tree[84 +: 4] : r_n_oh_tree[88 +: 4];
			assign need2_a_w[grc]     = |(rnoh_c  & need2_cand_r[grc*4 +: 4]);
			assign need2_b_w[grc]     = |(rnoh_nb & need2_cand_r[grc*4 +: 4]);
			assign shift_ge_r_w[grc]  = |(rnoh_c  & shift_ge_cand_r[grc*4 +: 4]);
			assign shift_ge_t1_w[grc] = |(rnoh_td & shift_ge_cand_r[grc*4 +: 4]);
			assign shift_ge_p_w[grc]  = |(rnoh_te & shift_ge_cand_r[grc*4 +: 4]);
			assign two_used_a_w[grc]  = |(rnoh_c  & two_used_cand_r[grc*4 +: 4]);
			assign two_used_b_w[grc]  = |(rnoh_tc & two_used_cand_r[grc*4 +: 4]);
			assign two_used_c_w[grc]  = |(rnoh_td & two_used_cand_rb[grc*4 +: 4]);
			assign two_used_d_w[grc]  = |(rnoh_te & two_used_cand_rb[grc*4 +: 4]);
			assign two_used_e_w[grc]  = |(rnoh_nb & two_used_cand_rb[grc*4 +: 4]);
			assign two_used_t_w[2*grc+0]   = two_used_b_w[grc];
			assign two_used_t_w[2*grc+1]   = |(rnoh_te & two_used_cand_rb[grc*4 +: 4]);
			assign two_used_tb_w[2*grc+0]  = |(rnoh_td & two_used_cand_rb[grc*4 +: 4]);
			assign two_used_tb_w[2*grc+1]  = |(rnoh_c  & two_used_cand_r[grc*4 +: 4]);
			assign two_used_t1_w[2*grc+0]  = two_used_e_w[grc];
			assign two_used_t1_w[2*grc+1]  = |(rnoh_td & two_used_cand_r[grc*4 +: 4]);
			assign two_used_t1b_w[2*grc+0] = |(rnoh_c  & two_used_cand_rb[grc*4 +: 4]);
			assign two_used_t1b_w[2*grc+1] = |(rnoh_nb & two_used_cand_r[grc*4 +: 4]);
		end
	endgenerate
	wire need2    = need2_a_w[0];
	wire shift_ge = shift_ge_r_w[0];
	wire two_used = two_used_c_w[0];
	wire [1:0] gb_co_unused = 2'd0;

	/* Window extraction via 3-stage 4:1 byte selector (<= 3 LUT6 / ~6 cmos3, FO <= 16). */
	wire [LBITS-1:0] win_align_out;
	atg_blt_align #(
		.LINE_BYTES(LINE_BYTES),
		.LINE_SHIFT(LINE_SHIFT),
		.OFF_REPS(PTR_REPS)
	) u_win_align (
		.in_data({w1, w0}),
		.off(ptr),
		.off_rep(ptr_rep_lo),
		.out_data(win_align_out)
	);
	wire [511:0] win_512;
	generate
		if (LBITS < 512) begin : g_win_pad
			wire [LBITS-1:0] win_align_hi;
			atg_blt_align #(
				.LINE_BYTES(LINE_BYTES),
				.LINE_SHIFT(LINE_SHIFT),
				.OFF_REPS(PTR_REPS)
			) u_win_align_hi (
				.in_data({{LBITS{1'b0}}, w1}),
				.off(ptr),
				.off_rep(ptr_rep_hi),
				.out_data(win_align_hi)
			);
			assign win_512 = {win_align_hi, win_align_out};
		end else begin : g_win_full
			assign win_512 = win_align_out[511:0];
		end
	endgenerate
	wire [127:0] win_512_m0 = {
		{2{win_512[63:48]}}, {2{win_512[47:32]}}, {2{win_512[31:16]}}, {2{win_512[15:0]}}
	};
	wire [255:0] win_512_m1 = {
		{2{win_512[127:96]}}, {2{win_512[95:64]}}, {2{win_512[63:32]}}, {2{win_512[31:0]}}
	};
	wire [511:0] win_512_m2 = {
		{2{win_512[255:192]}}, {2{win_512[191:128]}}, {2{win_512[127:64]}}, {2{win_512[63:0]}}
	};
	wire [511:0] win_512_m3 = {
		{2{win_512[255:128]}}, {2{win_512[127:0]}}
	};
	wire [511:0] win_512_m4 = {2{win_512[255:0]}};
	wire [511:0] win_512_eff;
	genvar gwb;
	generate
		for (gwb = 0; gwb < 64; gwb = gwb + 1) begin : g_win_eff
			if (gwb < 16) begin : g_we_lo16
				assign win_512_eff[gwb*8 +: 8] =
					({8{ms2_w_raw[gwb]}} & win_512[gwb*8 +: 8]) |
					({8{ms2_w_p0[gwb]}}  & win_512_m0[gwb*8 +: 8]) |
					({8{ms2_w_p1[gwb]}}  & win_512_m1[gwb*8 +: 8]) |
					({8{ms2_w_p2[gwb]}}  & win_512_m2[gwb*8 +: 8]) |
					({8{ms2_w_p3[gwb]}}  & win_512_m3[gwb*8 +: 8]) |
					({8{ms2_w_p4[gwb]}}  & win_512_m4[gwb*8 +: 8]);
			end else if (gwb < 32) begin : g_we_mid16
				assign win_512_eff[gwb*8 +: 8] =
					({8{ms2_w_raw[gwb]}} & win_512[gwb*8 +: 8]) |
					({8{ms2_w_p1[gwb]}}  & win_512_m1[gwb*8 +: 8]) |
					({8{ms2_w_p2[gwb]}}  & win_512_m2[gwb*8 +: 8]) |
					({8{ms2_w_p3[gwb]}}  & win_512_m3[gwb*8 +: 8]) |
					({8{ms2_w_p4[gwb]}}  & win_512_m4[gwb*8 +: 8]);
			end else begin : g_we_hi32
				assign win_512_eff[gwb*8 +: 8] =
					({8{ms2_w_raw[gwb]}} & win_512[gwb*8 +: 8]) |
					({8{ms2_w_p2[gwb]}}  & win_512_m2[gwb*8 +: 8]) |
					({8{ms2_w_p3[gwb]}}  & win_512_m3[gwb*8 +: 8]) |
					({8{ms2_w_p4[gwb]}}  & win_512_m4[gwb*8 +: 8]);
			end
		end
	endgenerate
	wire [1023:0] win = {512'd0, win_512};

	wire [127:0] avg, favg;
	(* keep = "true", dont_touch = "true" *) reg fmt_slow_r;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [9:0]   fmt_mode_r;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [119:0] fmt_mode_sl;
	wire slow = fmt_slow_r;	/* sRGB, the floats */
	(* keep = "true", dont_touch = "true" *) reg a_pend;	/* a slow group is being averaged */
	(* keep = "true", dont_touch = "true" *) reg [31:0] a_pend_t;
	(* keep = "true", dont_touch = "true" *) reg [99:0] a_pend_sl;
	(* keep = "true", dont_touch = "true" *) reg [95:0] a_pend_x;
	wire f_valid, f_ready;

	/* Stage P: Pipeline register + 1-hot unpack mode FFs (<= 11 cmos3, zero high-FO decode). */
	(* keep = "true", dont_touch = "true" *) reg p_v;
	reg [511:0] p_win;
	reg [LA_W-1:0] p_line;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [8*LS-1:0] p_off_rep;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [4:0] p_nb_lo, p_nb_hi;
	(* keep = "true", dont_touch = "true" *) reg [63:0] p_mu8_0, p_mu8_1, p_mu8_2, p_m565, p_m210, p_m1555;
	(* keep = "true", dont_touch = "true" *) reg [15:0] p_psl_s0_2, p_psl_s0_1, p_psl_s0_0;
	reg [2:0] p_fmt_r, p_psl_r;
	reg p_is_s0;

	wire [639:0] p0_u_in;
	wire [127:0] s0_val;
	genvar gj, gsm, gsb;
	generate
		for (gj = 0; gj < 16; gj = gj + 1) begin : g_av_s1
			localparam integer PP = gj / 4;
			localparam integer CH = gj % 4;
			for (gsm = 0; gsm < 4; gsm = gsm + 1) begin : g_s
				localparam integer S_SLOT = 4 * PP + gsm;
				localparam integer MIDX   = gj * 4 + gsm;
				wire [7:0]  in_b = p_win[8  * S_SLOT +: 8];
				wire [15:0] in_h = p_win[16 * S_SLOT +: 16];
				wire [31:0] in_w = p_win[32 * S_SLOT +: 32];
				wire [9:0] v_u8_0  = (CH == 0) ? {2'd0, in_b} : 10'd0;
				wire [9:0] v_u8_1  = (CH == 0) ? {2'd0, in_h[7:0]} : (CH == 1) ? {2'd0, in_h[15:8]} : 10'd0;
				wire [9:0] v_u8_2  = (CH == 0) ? {2'd0, in_w[7:0]} : (CH == 1) ? {2'd0, in_w[15:8]} :
				                     (CH == 2) ? {2'd0, in_w[23:16]} : {2'd0, in_w[31:24]};
				wire [9:0] v_565   = (CH == 0) ? {5'd0, in_h[4:0]} : (CH == 1) ? {4'd0, in_h[10:5]} :
				                     (CH == 2) ? {5'd0, in_h[15:11]} : 10'd0;
				wire [9:0] v_210   = (CH == 0) ? in_w[9:0] : (CH == 1) ? in_w[19:10] :
				                     (CH == 2) ? in_w[29:20] : {8'd0, in_w[31:30]};
				wire [9:0] v_1555  = (CH == 0) ? {5'd0, in_h[4:0]} : (CH == 1) ? {5'd0, in_h[9:5]} :
				                     (CH == 2) ? {5'd0, in_h[14:10]} : {9'd0, in_h[15]};
				assign p0_u_in[MIDX*10 +: 10] =
					({10{p_mu8_0[MIDX]}} & v_u8_0) |
					({10{p_mu8_1[MIDX]}} & v_u8_1) |
					({10{p_mu8_2[MIDX]}} & v_u8_2) |
					({10{p_m565[MIDX]}}  & v_565)  |
					({10{p_m210[MIDX]}}  & v_210)  |
					({10{p_m1555[MIDX]}} & v_1555);
			end

			wire [2:0] psl_b = {p_psl_s0_2[gj], p_psl_s0_1[gj], p_psl_s0_0[gj]};
			wire [7:0] s0_p0 = (gj < 4) ? p_win[8*(4*gj) +: 8] : 8'd0;
			wire [7:0] s0_p1 = (gj < 8) ? p_win[16*(4*(gj/2)) + 8*(gj%2) +: 8] : 8'd0;
			wire [7:0] s0_p2 = p_win[32*(4*(gj/4)) + 8*(gj%4) +: 8];
			wire [7:0] s0_p3 = p_win[64*(4*(gj/8)) + 8*(gj%8) +: 8];
			wire [7:0] s0_p4 = p_win[8*gj +: 8];
			assign s0_val[8*gj +: 8] = (psl_b == 3'd0) ? s0_p0 : (psl_b == 3'd1) ? s0_p1 :
			                           (psl_b == 3'd2) ? s0_p2 : (psl_b == 3'd3) ? s0_p3 : s0_p4;
		end
	endgenerate

	/* Stage P0: Pipeline register between format unpack and 4:2 CSA compression (<= 11 cmos3). */
	(* keep = "true", dont_touch = "true" *) reg p0_v;
	reg [639:0] p0_u;
	reg [127:0] p0_s0;
	/*
	 * GHCI 1.1 Depth/Stencil Resolve: 3-stage ASIC pipeline aligned with p0 -> p1 -> p2
	 * (depth <= 10 cmos3, FO <= 16, zero bare arithmetic).
	 *   Stage P  -> P0: 1-hot format unpack (d[0..3], nan, zero) + 8-bit stencil pair min/max
	 *   Stage P0 -> P1: 6 parallel balanced 31-bit pairwise tournament compares + final stencil
	 *   Stage P1 -> P2: 4:1 winner mux + 1-hot 128-bit format pack into p2_s0
	 */
	wire ds_d_en_w = (ds_d_mode != 3'd0);
	wire ds_s_en_w = (ds_s_mode != 3'd0);
	reg [7:0] ds_be_mask8_w;
	always @(*) begin
		if (!ds_rsv_en) begin
			ds_be_mask8_w = 8'hFF;
		end else begin
			case (ds_fmt)
			8'h70: ds_be_mask8_w = {8{ds_d_en_w}};
			8'h71: ds_be_mask8_w = {8{ds_d_en_w}};
			8'h72: ds_be_mask8_w = {8{ds_d_en_w}};
			8'h73: ds_be_mask8_w = {8{ds_s_en_w}};
			8'h74: ds_be_mask8_w = {2{ds_s_en_w, {3{ds_d_en_w}}}};
			8'h75: ds_be_mask8_w = {3'b000, ds_s_en_w, {4{ds_d_en_w}}};
			default: ds_be_mask8_w = 8'h00;
			endcase
		end
	end

	/* Free-running 3-level static DS config fanout tree (ready 3 cycles after kick, FO <= 12) */
	reg        ds_s1_en, ds_s1_is_fp, ds_s1_d_s0, ds_s1_d_min, ds_s1_s_s0, ds_s1_s_max;
	reg        ds_s1_f70, ds_s1_f71, ds_s1_f72, ds_s1_f73, ds_s1_f74, ds_s1_f75;
	reg [7:0]  ds_s1_be8;

	(* keep = "true", dont_touch = "true" *) reg [7:0]  ds_g_f70, ds_g_f714, ds_g_f72, ds_g_f73, ds_g_f74, ds_g_f75;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  ds_g2_en, ds_g2_f70, ds_g2_f71, ds_g2_f72, ds_g2_f73, ds_g2_f74, ds_g2_f75;
	(* keep = "true", dont_touch = "true" *) reg [5:0]  ds_g_fp, ds_g_dmin, ds_g_ds0;
	(* keep = "true", dont_touch = "true" *) reg [63:0] ds_p_f70, ds_p_f714, ds_p_f72, ds_p_f75;
	(* keep = "true", dont_touch = "true" *) reg [15:0] ds_ps_f73, ds_ps_f74, ds_ps_f75;
	(* keep = "true", dont_touch = "true" *) reg [15:0] ds_c_fp_0, ds_c_fp_1, ds_c_fp_2;
	(* keep = "true", dont_touch = "true" *) reg [15:0] ds_c_dmin_0, ds_c_dmin_1, ds_c_dmin_2;
	(* keep = "true", dont_touch = "true" *) reg [15:0] ds_c_ds0_0, ds_c_ds0_1, ds_c_ds0_2;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  ds_c_smax_01, ds_c_smax_23, ds_c_smax_p2;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  ds_c_ss0_01, ds_c_ss0_23, ds_c_ss0_p2;
	(* keep = "true", dont_touch = "true" *) reg [31:0] ds_en_p2, ds_f70_p2, ds_f71_p2, ds_f72_p2, ds_f73_p2, ds_f74_p2, ds_f75_p2;
	(* keep = "true", dont_touch = "true" *) reg [LB-1:0] ds_be_r;

	integer dci;
	always @(posedge clk or negedge rst_l2_n[0]) begin
		if (!rst_l2_n[0]) begin
			ds_s1_en    <= 1'b0;
			ds_s1_is_fp <= 1'b0;
			ds_s1_d_s0  <= 1'b0;
			ds_s1_d_min <= 1'b0;
			ds_s1_s_s0  <= 1'b0;
			ds_s1_s_max <= 1'b0;
			ds_s1_f70   <= 1'b0;
			ds_s1_f71   <= 1'b0;
			ds_s1_f72   <= 1'b0;
			ds_s1_f73   <= 1'b0;
			ds_s1_f74   <= 1'b0;
			ds_s1_f75   <= 1'b0;
			ds_s1_be8   <= 8'hFF;
		end else begin
			ds_s1_en    <= ds_rsv_en;
			ds_s1_is_fp <= (ds_fmt == 8'h72) || (ds_fmt == 8'h75);
			ds_s1_d_s0  <= (ds_d_mode == 3'd1);
			ds_s1_d_min <= (ds_d_mode != 3'd4);
			ds_s1_s_s0  <= (ds_s_mode == 3'd1);
			ds_s1_s_max <= (ds_s_mode == 3'd4);
			ds_s1_f70   <= (ds_fmt == 8'h70);
			ds_s1_f71   <= (ds_fmt == 8'h71);
			ds_s1_f72   <= (ds_fmt == 8'h72);
			ds_s1_f73   <= (ds_fmt == 8'h73);
			ds_s1_f74   <= (ds_fmt == 8'h74);
			ds_s1_f75   <= (ds_fmt == 8'h75);
			ds_s1_be8   <= ds_be_mask8_w;
		end
	end

	always @(posedge clk) begin
		ds_g_f70  <= {8{ds_s1_f70}};
		ds_g_f714 <= {8{ds_s1_f71 || ds_s1_f74}};
		ds_g_f72  <= {8{ds_s1_f72}};
		ds_g_f73  <= {8{ds_s1_f73}};
		ds_g_f74  <= {8{ds_s1_f74}};
		ds_g_f75  <= {8{ds_s1_f75}};

		ds_g2_en  <= {4{ds_s1_en}};
		ds_g2_f70 <= {4{ds_s1_f70}};
		ds_g2_f71 <= {4{ds_s1_f71}};
		ds_g2_f72 <= {4{ds_s1_f72}};
		ds_g2_f73 <= {4{ds_s1_f73}};
		ds_g2_f74 <= {4{ds_s1_f74}};
		ds_g2_f75 <= {4{ds_s1_f75}};

		ds_g_fp   <= {6{ds_s1_is_fp}};
		ds_g_dmin <= {6{ds_s1_d_min}};
		ds_g_ds0  <= {6{ds_s1_d_s0}};

		ds_c_smax_01 <= {4{ds_s1_s_max}};
		ds_c_smax_23 <= {4{ds_s1_s_max}};
		ds_c_smax_p2 <= {4{ds_s1_s_max}};
		ds_c_ss0_01  <= {4{ds_s1_s_s0}};
		ds_c_ss0_23  <= {4{ds_s1_s_s0}};
		ds_c_ss0_p2  <= {4{ds_s1_s_s0}};

		for (dci = 0; dci < 16; dci = dci + 1) begin
			ds_c_fp_0[dci]   <= ds_g_fp[0 + (dci / 8)];
			ds_c_fp_1[dci]   <= ds_g_fp[2 + (dci / 8)];
			ds_c_fp_2[dci]   <= ds_g_fp[4 + (dci / 8)];
			ds_c_dmin_0[dci] <= ds_g_dmin[0 + (dci / 8)];
			ds_c_dmin_1[dci] <= ds_g_dmin[2 + (dci / 8)];
			ds_c_dmin_2[dci] <= ds_g_dmin[4 + (dci / 8)];
			ds_c_ds0_0[dci]  <= ds_g_ds0[0 + (dci / 8)];
			ds_c_ds0_1[dci]  <= ds_g_ds0[2 + (dci / 8)];
			ds_c_ds0_2[dci]  <= ds_g_ds0[4 + (dci / 8)];
		end
		for (dci = 0; dci < 64; dci = dci + 1) begin
			ds_p_f70[dci]  <= ds_g_f70[dci / 8];
			ds_p_f714[dci] <= ds_g_f714[dci / 8];
			ds_p_f72[dci]  <= ds_g_f72[dci / 8];
			ds_p_f75[dci]  <= ds_g_f75[dci / 8];
		end
		for (dci = 0; dci < 16; dci = dci + 1) begin
			ds_ps_f73[dci] <= ds_g_f73[dci / 2];
			ds_ps_f74[dci] <= ds_g_f74[dci / 2];
			ds_ps_f75[dci] <= ds_g_f75[dci / 2];
		end
		for (dci = 0; dci < 32; dci = dci + 1) begin
			ds_en_p2[dci]  <= ds_g2_en[dci / 8];
			ds_f70_p2[dci] <= ds_g2_f70[dci / 8];
			ds_f71_p2[dci] <= ds_g2_f71[dci / 8];
			ds_f72_p2[dci] <= ds_g2_f72[dci / 8];
			ds_f73_p2[dci] <= ds_g2_f73[dci / 8];
			ds_f74_p2[dci] <= ds_g2_f74[dci / 8];
			ds_f75_p2[dci] <= ds_g2_f75[dci / 8];
		end
		for (dci = 0; dci < LB; dci = dci + 1)
			ds_be_r[dci] <= ds_s1_be8[dci % 8];
	end

	/* Alternating-polarity 5-level AOI/OAI 32-bit unsigned (b > a) comparator (depth <= 8 cmos3, 0 bare arithmetic) */
	function fn_u32_gt;
		input [31:0] a;
		input [31:0] b;
		reg [31:0] g0_n, h0_n;
		reg [15:0] g1_p, h1_p;
		reg [7:0]  g2_n, h2_n;
		reg [3:0]  g3_p, h3_p;
		reg [1:0]  g4_n, h4_n;
		integer ck;
		begin
			for (ck = 0; ck < 32; ck = ck + 1) begin
				g0_n[ck] = ~(b[ck] & ~a[ck]);
				h0_n[ck] = ~(b[ck] | ~a[ck]);
			end
			for (ck = 0; ck < 16; ck = ck + 1) begin
				g1_p[ck] = ~(g0_n[2*ck+1] & (h0_n[2*ck+1] | g0_n[2*ck]));
				h1_p[ck] = ~(h0_n[2*ck+1] | h0_n[2*ck]);
			end
			for (ck = 0; ck < 8; ck = ck + 1) begin
				g2_n[ck] = ~(g1_p[2*ck+1] | (h1_p[2*ck+1] & g1_p[2*ck]));
				h2_n[ck] = ~(h1_p[2*ck+1] & h1_p[2*ck]);
			end
			for (ck = 0; ck < 4; ck = ck + 1) begin
				g3_p[ck] = ~(g2_n[2*ck+1] & (h2_n[2*ck+1] | g2_n[2*ck]));
				h3_p[ck] = ~(h2_n[2*ck+1] | h2_n[2*ck]);
			end
			for (ck = 0; ck < 2; ck = ck + 1) begin
				g4_n[ck] = ~(g3_p[2*ck+1] | (h3_p[2*ck+1] & g3_p[2*ck]));
				h4_n[ck] = ~(h3_p[2*ck+1] & h3_p[2*ck]);
			end
			fn_u32_gt = ~(g4_n[1] & (h4_n[1] | g4_n[0]));
		end
	endfunction

	/* Alternating-polarity 3-level AOI/OAI 8-bit unsigned (b > a) comparator (depth <= 5 cmos3) */
	function fn_u8_gt;
		input [7:0] a;
		input [7:0] b;
		reg [7:0] g0_n, h0_n;
		reg [3:0] g1_p, h1_p;
		reg [1:0] g2_n, h2_n;
		integer ck;
		begin
			for (ck = 0; ck < 8; ck = ck + 1) begin
				g0_n[ck] = ~(b[ck] & ~a[ck]);
				h0_n[ck] = ~(b[ck] | ~a[ck]);
			end
			for (ck = 0; ck < 4; ck = ck + 1) begin
				g1_p[ck] = ~(g0_n[2*ck+1] & (h0_n[2*ck+1] | g0_n[2*ck]));
				h1_p[ck] = ~(h0_n[2*ck+1] | h0_n[2*ck]);
			end
			for (ck = 0; ck < 2; ck = ck + 1) begin
				g2_n[ck] = ~(g1_p[2*ck+1] | (h1_p[2*ck+1] & g1_p[2*ck]));
				h2_n[ck] = ~(h1_p[2*ck+1] & h1_p[2*ck]);
			end
			fn_u8_gt = ~(g2_n[1] & (h2_n[1] | g2_n[0]));
		end
	endfunction

	/* Fast 8-bit unsigned min/max/sample0 using AOI/OAI comparator (depth <= 7 cmos3) */
	function [7:0] fn_ds_u8_sel;
		input [7:0] a;
		input [7:0] b;
		input       is_max;
		input       is_s0;
		reg         pick_b;
		begin
			pick_b = !is_s0 && (is_max ? fn_u8_gt(a, b) : fn_u8_gt(b, a));
			fn_ds_u8_sel = pick_b ? b : a;
		end
	endfunction

	/* DS Resolve pipeline registers across P0 and P1 */
	/* verilator lint_off MULTIDRIVEN */
	reg [511:0] p0_ds_d, p0_ds_k, p1_ds_d;
	reg [127:0] p0_ds_s;
	reg [31:0]  p1_ds_s01, p1_ds_s23;
	(* keep = "true", dont_touch = "true" *) reg [95:0] p1_ds_w;
	/* verilator lint_on MULTIDRIVEN */

	/* Stage P -> P0 combinational unpack + monotonic sort-key + raw stencil unpack */
	wire [511:0] ds_p0_d_in, ds_p0_k_in;
	wire [127:0] ds_p0_s_in;
	/* Stage P0 -> P1 combinational 6-way pairwise wins + stencil pair min/max */
	wire [95:0]  ds_p1_w_in;
	wire [31:0]  ds_p1_s01_in, ds_p1_s23_in;
	/* Stage P1 -> P2 combinational 4:1 winner mux + final stencil + 128-bit format pack */
	wire [31:0]  ds_fin_d [0:3];
	wire [31:0]  ds_fin_s;
	wire [127:0] ds_fin_128;

	genvar gdp, gdk, gdb;
	generate
		for (gdp = 0; gdp < 4; gdp = gdp + 1) begin : g_ds_px
			wire [7:0] s_in [0:3];
			for (gdk = 0; gdk < 4; gdk = gdk + 1) begin : g_ds_s
				localparam integer DS_SL = 4 * gdp + gdk;
				wire [15:0] d16_v = p_win[16*DS_SL +: 16];
				wire [31:0] d32_v = p_win[32*DS_SL +: 32];
				wire [7:0]  s8_v  = p_win[8*DS_SL +: 8];
				wire [31:0] d_unp;

				for (gdb = 0; gdb < 4; gdb = gdb + 1) begin : g_ds_b
					localparam integer BIDX = DS_SL * 4 + gdb;
					wire [7:0] b70  = (gdb < 2) ? d16_v[(gdb & 1)*8 +: 8] : 8'd0;
					wire [7:0] b714 = (gdb < 3) ? d32_v[gdb*8 +: 8] : 8'd0;
					wire [7:0] b72  = d32_v[gdb*8 +: 8];
					if (gdp < 2) begin : g_b64
						wire [7:0] b75 = p_win[64*DS_SL + gdb*8 +: 8];
						assign d_unp[gdb*8 +: 8] =
							({8{ds_p_f70[BIDX]}}  & b70)  |
							({8{ds_p_f714[BIDX]}} & b714) |
							({8{ds_p_f72[BIDX]}}  & b72)  |
							({8{ds_p_f75[BIDX]}}  & b75);
					end else begin : g_b32
						assign d_unp[gdb*8 +: 8] =
							({8{ds_p_f70[BIDX]}}  & b70)  |
							({8{ds_p_f714[BIDX]}} & b714) |
							({8{ds_p_f72[BIDX]}}  & b72);
					end
				end

				if (gdp < 2) begin : g_s64
					wire [7:0] d64_s = p_win[64*DS_SL + 32 +: 8];
					assign s_in[gdk] =
						({8{ds_ps_f73[DS_SL]}} & s8_v)         |
						({8{ds_ps_f74[DS_SL]}} & d32_v[31:24]) |
						({8{ds_ps_f75[DS_SL]}} & d64_s);
				end else begin : g_s32
					assign s_in[gdk] =
						({8{ds_ps_f73[DS_SL]}} & s8_v)         |
						({8{ds_ps_f74[DS_SL]}} & d32_v[31:24]);
				end

				/* Order-preserving 32-bit unsigned sort key sliced across 3 independent FF banks (FO <= 11, depth <= 9) */
				wire exp_all1 = &d_unp[30:23];
				wire frac_nz  = |d_unp[22:0];
				wire sgn_s    = d_unp[31];
				wire zk_0 = ds_c_ds0_0[DS_SL] | (ds_c_fp_0[DS_SL] & exp_all1 & frac_nz);
				wire zk_1 = ds_c_ds0_1[DS_SL] | (ds_c_fp_1[DS_SL] & exp_all1 & frac_nz);
				wire zk_2 = ds_c_ds0_2[DS_SL] | (ds_c_fp_2[DS_SL] & exp_all1 & frac_nz);
				wire fl_0 = (ds_c_fp_0[DS_SL] & sgn_s) ^ ds_c_dmin_0[DS_SL];
				wire fl_1 = (ds_c_fp_1[DS_SL] & sgn_s) ^ ds_c_dmin_1[DS_SL];
				wire fl_2 = (ds_c_fp_2[DS_SL] & sgn_s) ^ ds_c_dmin_2[DS_SL];
				wire fmsb = ds_c_fp_2[DS_SL] ^ ds_c_dmin_2[DS_SL];
				wire [31:0] d_key;
				assign d_key[10:0]  = {11{~zk_0}} & (d_unp[10:0]  ^ {11{fl_0}});
				assign d_key[21:11] = {11{~zk_1}} & (d_unp[21:11] ^ {11{fl_1}});
				assign d_key[30:22] = {9{~zk_2}}  & (d_unp[30:22] ^ {9{fl_2}});
				assign d_key[31]    = (~zk_2)     & (d_unp[31]    ^ fmsb);

				assign ds_p0_d_in[DS_SL*32 +: 32] = d_unp;
				assign ds_p0_k_in[DS_SL*32 +: 32] = d_key;
				assign ds_p0_s_in[DS_SL*8  +: 8]  = s_in[gdk];
			end

			/* Stage P0 -> P1: 6 parallel 32-bit unsigned key compares + stencil pair min/max (depth <= 8) */
			wire [31:0] pk0 = p0_ds_k[(4*gdp + 0)*32 +: 32];
			wire [31:0] pk1 = p0_ds_k[(4*gdp + 1)*32 +: 32];
			wire [31:0] pk2 = p0_ds_k[(4*gdp + 2)*32 +: 32];
			wire [31:0] pk3 = p0_ds_k[(4*gdp + 3)*32 +: 32];

			wire w01 = fn_u32_gt(pk0, pk1);
			wire w02 = fn_u32_gt(pk0, pk2);
			wire w03 = fn_u32_gt(pk0, pk3);
			wire w12 = fn_u32_gt(pk1, pk2);
			wire w13 = fn_u32_gt(pk1, pk3);
			wire w23 = fn_u32_gt(pk2, pk3);

			for (gdb = 0; gdb < 4; gdb = gdb + 1) begin : g_wrep
				assign ds_p1_w_in[(gdp*4 + gdb)*6 +: 6] = {w23, w13, w12, w03, w02, w01};
			end

			wire [7:0] ps0 = p0_ds_s[(4*gdp + 0)*8 +: 8];
			wire [7:0] ps1 = p0_ds_s[(4*gdp + 1)*8 +: 8];
			wire [7:0] ps2 = p0_ds_s[(4*gdp + 2)*8 +: 8];
			wire [7:0] ps3 = p0_ds_s[(4*gdp + 3)*8 +: 8];
			assign ds_p1_s01_in[gdp*8 +: 8] = fn_ds_u8_sel(ps0, ps1, ds_c_smax_01[gdp], ds_c_ss0_01[gdp]);
			assign ds_p1_s23_in[gdp*8 +: 8] = ds_c_ss0_23[gdp] ? ps0 : fn_ds_u8_sel(ps2, ps3, ds_c_smax_23[gdp], 1'b0);

			/* Stage P1 -> P2: byte-sliced 4:1 winner mux + final stencil compare (depth <= 11) */
			assign ds_fin_s[gdp*8 +: 8] = fn_ds_u8_sel(p1_ds_s01[gdp*8 +: 8], p1_ds_s23[gdp*8 +: 8], ds_c_smax_p2[gdp], ds_c_ss0_p2[gdp]);
			for (gdb = 0; gdb < 4; gdb = gdb + 1) begin : g_fin_b
				wire [5:0] wb = p1_ds_w[(gdp*4 + gdb)*6 +: 6];
				wire s0_w = !wb[0] && !wb[1] && !wb[2];
				wire s1_w =  wb[0] && !wb[3] && !wb[4];
				wire s2_w =  wb[1] &&  wb[3] && !wb[5];
				wire s3_w =  wb[2] &&  wb[4] &&  wb[5];
				assign ds_fin_d[gdp][gdb*8 +: 8] =
					({8{s0_w}} & p1_ds_d[(4*gdp + 0)*32 + gdb*8 +: 8]) |
					({8{s1_w}} & p1_ds_d[(4*gdp + 1)*32 + gdb*8 +: 8]) |
					({8{s2_w}} & p1_ds_d[(4*gdp + 2)*32 + gdb*8 +: 8]) |
					({8{s3_w}} & p1_ds_d[(4*gdp + 3)*32 + gdb*8 +: 8]);
			end
		end
	endgenerate

	/* Stage P1 -> P2: nibble-sliced 1-hot 128-bit format pack (FO <= 4 per format FF) */
	wire [127:0] ds_pack_70 = {64'd0, ds_fin_d[3][15:0], ds_fin_d[2][15:0], ds_fin_d[1][15:0], ds_fin_d[0][15:0]};
	wire [127:0] ds_pack_71 = {8'd0, ds_fin_d[3][23:0], 8'd0, ds_fin_d[2][23:0], 8'd0, ds_fin_d[1][23:0], 8'd0, ds_fin_d[0][23:0]};
	wire [127:0] ds_pack_72 = {ds_fin_d[3], ds_fin_d[2], ds_fin_d[1], ds_fin_d[0]};
	wire [127:0] ds_pack_73 = {96'd0, ds_fin_s[31:24], ds_fin_s[23:16], ds_fin_s[15:8], ds_fin_s[7:0]};
	wire [127:0] ds_pack_74 = {ds_fin_s[31:24], ds_fin_d[3][23:0], ds_fin_s[23:16], ds_fin_d[2][23:0],
	                           ds_fin_s[15:8],  ds_fin_d[1][23:0], ds_fin_s[7:0],   ds_fin_d[0][23:0]};
	wire [127:0] ds_pack_75 = {24'd0, ds_fin_s[15:8], ds_fin_d[1], 24'd0, ds_fin_s[7:0], ds_fin_d[0]};
	genvar gdn;
	generate
		for (gdn = 0; gdn < 32; gdn = gdn + 1) begin : g_ds_pack
			assign ds_fin_128[gdn*4 +: 4] =
				({4{ds_f70_p2[gdn]}} & ds_pack_70[gdn*4 +: 4]) |
				({4{ds_f71_p2[gdn]}} & ds_pack_71[gdn*4 +: 4]) |
				({4{ds_f72_p2[gdn]}} & ds_pack_72[gdn*4 +: 4]) |
				({4{ds_f73_p2[gdn]}} & ds_pack_73[gdn*4 +: 4]) |
				({4{ds_f74_p2[gdn]}} & ds_pack_74[gdn*4 +: 4]) |
				({4{ds_f75_p2[gdn]}} & ds_pack_75[gdn*4 +: 4]);
		end
	endgenerate
	reg [LA_W-1:0] p0_line;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [8*LS-1:0] p0_off_rep;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [4:0] p0_nb_lo, p0_nb_hi;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [2:0] p0_fmt0, p0_fmt1;
	reg [2:0] p0_psl;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [7:0] p0_is_s0_rep;

	wire [191:0] avg_csa_s, avg_csa_c;
	generate
		for (gj = 0; gj < 16; gj = gj + 1) begin : g_av_csa
			wire [11:0] w0_s = {2'd0, p0_u[(gj*4 + 0)*10 +: 10]};
			wire [11:0] w1_s = {2'd0, p0_u[(gj*4 + 1)*10 +: 10]};
			wire [11:0] w2_s = {2'd0, p0_u[(gj*4 + 2)*10 +: 10]};
			wire [11:0] w3_s = {2'd0, p0_u[(gj*4 + 3)*10 +: 10]};
			wire [11:0] csa1_s = w0_s ^ w1_s ^ w2_s;
			wire [11:0] csa1_c = {((w0_s[10:0] & w1_s[10:0]) | (w1_s[10:0] & w2_s[10:0]) | (w0_s[10:0] & w2_s[10:0])), 1'b0};
			wire [11:0] csa2_s = csa1_s ^ csa1_c ^ w3_s;
			wire [11:0] csa2_c = {((csa1_s[10:0] & csa1_c[10:0]) | (csa1_c[10:0] & w3_s[10:0]) | (csa1_s[10:0] & w3_s[10:0])), 1'b0};
			assign avg_csa_s[gj*12 +: 12] = csa2_s;
			assign avg_csa_c[gj*12 +: 12] = csa2_c;
		end
	endgenerate

	/* Stage P1: Pipeline register between CSA compression and s2a/s2b boundary */
	(* keep = "true", dont_touch = "true" *) reg p1_v;
	reg [LA_W-1:0] p1_line;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [16*LS-1:0] p1_off_rep;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [4:0] p1_nb_lo, p1_nb_hi;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [2:0] p1_fmt0, p1_fmt1;
	reg [2:0] p1_psl;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [7:0] p1_is_s0_rep;
	reg [191:0] p1_csa_s;
	reg [191:0] p1_csa_c;
	reg [127:0] p1_s0;

	wire [63:0]  avg_s2a_sum_lo;
	wire [15:0]  avg_s2a_c4_s;
	wire [127:0] avg_s2a_hi0, avg_s2a_hi1;

	atg_blt_avg_s2a av_s2a (
		.csa_s_in(p1_csa_s),
		.csa_c_in(p1_csa_c),
		.sum_lo_out(avg_s2a_sum_lo),
		.c4_s_out(avg_s2a_c4_s),
		.hi0_out(avg_s2a_hi0),
		.hi1_out(avg_s2a_hi1)
	);

	/* Stage P2: Pipeline register between s2a and rounding/pack with replicated mode flags */
	(* keep = "true", dont_touch = "true" *) reg p2_v;
	reg [LA_W-1:0] p2_line;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [16*LS-1:0] p2_off_rep;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [4:0] p2_nb_lo, p2_nb_hi;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [63:0] p2_is_s0_rep;
	reg [63:0] p2_sum_lo;
	reg [15:0] p2_c4_s;
	reg [127:0] p2_hi0, p2_hi1;
	reg [127:0] p2_s0;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [15:0] p2_mf0p0, p2_mf0p1, p2_mf0p2, p2_mf1, p2_mf6, p2_mf7;

	wire [159:0] avg_q;
	wire [15:0]  avg_s2b_co_unused;
	generate
		for (gj = 0; gj < 16; gj = gj + 1) begin : g_av_s2b
			wire [3:0] sum_lo = p2_sum_lo[gj*4 +: 4];
			wire c4_s = p2_c4_s[gj];
			wire [7:0] hi0 = p2_hi0[gj*8 +: 8];
			wire [7:0] hi1 = p2_hi1[gj*8 +: 8];
			wire [2:0] p4_32;
			am_add #(.W(3)) a_p4_add (.a({1'b0, sum_lo[3:2]}), .b(3'd1), .ci(1'b0), .s(p4_32), .co(avg_s2b_co_unused[gj]));
			wire c4_p4_exact = c4_s | p4_32[2];
			wire round_up = sum_lo[1] && (sum_lo[0] || sum_lo[2]);
			wire [1:0] q_lo = round_up ? p4_32[1:0] : sum_lo[3:2];
			wire       c4_sel = round_up ? c4_p4_exact : c4_s;
			assign avg_q[10*gj +: 10] = {c4_sel ? hi1 : hi0, q_lo};
		end
	endgenerate
	wire [127:0] avg_f6_out = {
		avg_q[151:150], avg_q[149:140], avg_q[139:130], avg_q[129:120],
		avg_q[111:110], avg_q[109:100], avg_q[ 99: 90], avg_q[ 89: 80],
		avg_q[ 71: 70], avg_q[ 69: 60], avg_q[ 59: 50], avg_q[ 49: 40],
		avg_q[ 31: 30], avg_q[ 29: 20], avg_q[ 19: 10], avg_q[  9:  0]
	};
	wire [127:0] avg_f1_out = {
		64'd0,
		avg_q[144:140], avg_q[135:130], avg_q[124:120],
		avg_q[104:100], avg_q[ 95: 90], avg_q[ 84: 80],
		avg_q[ 64: 60], avg_q[ 55: 50], avg_q[ 44: 40],
		avg_q[ 24: 20], avg_q[ 15: 10], avg_q[  4:  0]
	};
	wire [127:0] avg_f7_out = {
		64'd0,
		avg_q[150], avg_q[144:140], avg_q[134:130], avg_q[124:120],
		avg_q[110], avg_q[104:100], avg_q[ 94: 90], avg_q[ 84: 80],
		avg_q[ 70], avg_q[ 64: 60], avg_q[ 54: 50], avg_q[ 44: 40],
		avg_q[ 30], avg_q[ 24: 20], avg_q[ 14: 10], avg_q[  4:  0]
	};
	wire [127:0] avg_f0_p0 = {96'd0, avg_q[127:120], avg_q[87:80], avg_q[47:40], avg_q[7:0]};
	wire [127:0] avg_f0_p1 = {64'd0, avg_q[137:130], avg_q[127:120], avg_q[97:90], avg_q[87:80],
	                          avg_q[57:50], avg_q[47:40], avg_q[17:10], avg_q[7:0]};
	wire [127:0] avg_f0_p2 = {
		avg_q[157:150], avg_q[147:140], avg_q[137:130], avg_q[127:120],
		avg_q[117:110], avg_q[107:100], avg_q[ 97: 90], avg_q[ 87: 80],
		avg_q[ 77: 70], avg_q[ 67: 60], avg_q[ 57: 50], avg_q[ 47: 40],
		avg_q[ 37: 30], avg_q[ 27: 20], avg_q[ 17: 10], avg_q[  7:  0]
	};
	generate
		for (gsb = 0; gsb < 16; gsb = gsb + 1) begin : g_avg_pack
			assign avg[8*gsb +: 8] =
				({8{p2_mf0p0[gsb]}} & avg_f0_p0[8*gsb +: 8]) |
				({8{p2_mf0p1[gsb]}} & avg_f0_p1[8*gsb +: 8]) |
				({8{p2_mf0p2[gsb]}} & avg_f0_p2[8*gsb +: 8]) |
				({8{p2_mf1[gsb]}}   & avg_f1_out[8*gsb +: 8]) |
				({8{p2_mf6[gsb]}}   & avg_f6_out[8*gsb +: 8]) |
				({8{p2_mf7[gsb]}}   & avg_f7_out[8*gsb +: 8]);
		end
	endgenerate

	/* Stage A & Stage A1 & Stage B with 3-level (4->12->64 + 96) registered backpressure tree (FF/gate FO <= 16). */
	localparam integer APX_COPIES = (LB >= 64) ? 4 : 2;
	localparam integer APX_SL_W   = (128 * APX_COPIES) / 64;
	localparam integer AON_COPIES = LB / 8;

	(* keep = "true", dont_touch = "true" *) reg a_v;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [12*LA_W-1:0] a_line_rep;
	wire [LA_W-1:0] a_line = a_line_rep[LA_W-1:0];
	reg [LS-1:0] a_off;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [LB*LS-1:0] a_off_be_rep;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [2*LB*LS-1:0] a_off_sh_rep;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [16*7-1:0] a_end_rep;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [4*7-1:0] p2_end_rep;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [2*7-1:0] fv_end_rep;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [128*APX_COPIES-1:0] a_px_rep;
	wire [127:0] a_px = a_px_rep[127:0];

	(* keep = "true", dont_touch = "true" *) reg a1_v;
	reg [LBITS-1:0] a1_shf;
	reg [LB-1:0] a1_be;

	(* keep = "true", dont_touch = "true" *) reg b_v;
	reg [LBITS-1:0] b_d;
	reg [LB-1:0] b_be;

	/* Hierarchical 4 -> 12 -> (88 + 96) shadow valid FFs + pre-registered a1_same_q (0 cmos3 compare at A1/B). */
	(* keep = "true", dont_touch = "true" *) reg [3:0]  wr_valid_r, wr_valid_r2, b_v_r, a1_v_r, a1_same_r_q;
	(* keep = "true", dont_touch = "true" *) reg [31:0] p_v_t;
	(* keep = "true", dont_touch = "true" *) reg [11:0] wr_valid_t, wr_valid_xt, b_v_t, b_v_xt, a1_v_t, a1_v_xt, a_v_t, p2_v_t, p1_v_t, p0_v_t, slow_t, a1_same_t_q;
	(* keep = "true", dont_touch = "true" *) reg [99:0] wr_valid_g, b_v_sl, a1_v_sl, a_v_sl, p2_v_sl, p1_v_sl, p0_v_sl, p_v_sl, slow_sl, a1_same_h_q;
	(* keep = "true", dont_touch = "true" *) reg [95:0] wr_valid_x, b_v_x, a1_v_x, a_v_x, p2_v_x;
	(* keep = "true", dont_touch = "true" *) reg [15:0] idle_now_q;
	(* keep = "true", dont_touch = "true" *) reg a1_same_m_q;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [12*LA_W-1:0] a1_line_rep, b_line_rep;
	wire [LA_W-1:0] a1_line = a1_line_rep[LA_W-1:0];
	wire [LA_W-1:0] b_line  = b_line_rep[LA_W-1:0];

	wire [3:0]  wr_free_r_a, wr_free_r_b, wr_clr_r, wr_take_r;
	wire [11:0] wr_free_t_a, wr_free_t_b, wr_clr_t, wr_free_xt, wr_clr_xt, pipe_to_b_t, pipe_to_p0_t, pipe_to_p1_t, pipe_to_p2_t, pipe_to_a_t, pipe_to_a1_t;
	wire [11:0] p_free_t, p0_free_t, p1_free_t, p2_free_t, a_free_t, a1_free_t, p0_en_t, p1_en_t, p2_en_t, a_en_p2_t, a_en_f_t, a1_en_t;
	wire [11:0] a1_take_t, wr_take_t, a1_take_xt, wr_take_xt, need2_ok_t, fire_t, fire_tb, fire_tc;
	wire [11:0] drop_both_t, shift_win_t, shift_win_tb, drop_both_t1, shift_win_t1, shift_win_t1b, drop_both_p, shift_win_p;
	wire [11:0] may_load_t, lq_pop_t, shift_ge_t, two_used_t;
	wire [43:0] lq_pop_m;
	wire [99:0] wr_clr_g, pipe_to_b_sl, pipe_to_p0_sl, pipe_to_p1_sl, pipe_to_p2_sl, pipe_to_a_sl, pipe_to_a1_sl;
	wire [99:0] p_free_sl, p0_free_sl, p1_free_sl, p2_free_sl, a_free_sl, a1_free_sl;
	wire [99:0] p0_en_sl, p1_en_sl, p2_en_sl, a_en_p2_sl, a_en_f_sl, a1_en_sl, a1_take_sl, wr_take_sl;
	(* keep = "true" *) wire [99:0] ds_p0_en, ds_p1_en;
	wire [99:0] fire_ctrl_sl, drop_both_sl, shift_win_sl, shift_win_sl_b, drop_both_sl1, shift_win_sl1, shift_win_sl1_b;
	wire [99:0] drop_both_psl, shift_win_psl, buf0_wr_sl, buf1_wr_sl;
	wire [135:0] fire_ctrl_m;
	wire [95:0] wr_free_x, wr_clr_x, pipe_to_a_x, pipe_to_a1_x, a_free_x, a1_free_x;
	wire [95:0] a_en_p2_x, a_en_f_x, a1_en_x, a1_take_x, wr_take_x;
	wire [11:0] eq_a_a1_c, eq_a_b_c;
	genvar gtr;
	generate
		for (gtr = 0; gtr < 12; gtr = gtr + 1) begin : g_eq_c12
			assign eq_a_a1_c[gtr] = (a_line_rep[gtr*LA_W +: LA_W] == a1_line_rep[gtr*LA_W +: LA_W]);
			assign eq_a_b_c[gtr]  = (a_line_rep[gtr*LA_W +: LA_W] == b_line_rep[gtr*LA_W +: LA_W]);
		end
		for (gtr = 0; gtr < 4; gtr = gtr + 1) begin : g_bp_r
			assign wr_free_r_a[gtr] = !wr_valid_r[gtr]  || wr_ready;
			assign wr_free_r_b[gtr] = !wr_valid_r2[gtr] || wr_ready;
			assign wr_clr_r[gtr]    = wr_valid_r[gtr]   && wr_ready;
			assign wr_take_r[gtr]   = wr_free_r_b[gtr]  && b_v_r[gtr] && (a1_v_r[gtr] ? !a1_same_r_q[gtr] : idle_now_q[gtr]);
		end
		for (gtr = 0; gtr < 32; gtr = gtr + 1) begin : g_rq_t32
			assign rq_pop_sl[gtr] = !active_t[gtr] && !setup_v_t[gtr] && !setup_v2_t[gtr] && !setup_v3_t[gtr] &&
				!p_v_t[gtr] && !a_pend_t[gtr] && rq_v_pop[gtr % 8];
		end
		for (gtr = 0; gtr < 12; gtr = gtr + 1) begin : g_bp_t
			localparam integer R_IDX  = gtr / 3;
			localparam integer C6_IDX = gtr / 2;
			localparam integer V_IDX  = (gtr < 8) ? gtr : (gtr - 8);
			assign wr_free_t_a[gtr]  = wr_free_r_a[R_IDX] || !wr_valid_t[gtr];
			assign wr_free_t_b[gtr]  = wr_free_r_b[R_IDX] || !wr_valid_t[gtr];
			assign wr_clr_t[gtr]     = wr_clr_r[R_IDX]    && wr_valid_t[gtr];
			assign wr_free_xt[gtr]   = wr_free_r_b[R_IDX] || !wr_valid_xt[gtr];
			assign wr_clr_xt[gtr]    = wr_clr_r[R_IDX]    && wr_valid_xt[gtr];
			assign pipe_to_b_t[gtr]  = p_v_t[gtr] && p0_v_t[gtr] && p1_v_t[gtr] && p2_v_t[gtr] && a_v_t[gtr] && a1_v_t[gtr] && b_v_t[gtr];
			assign pipe_to_p0_t[gtr] = p0_v_t[gtr] && p1_v_t[gtr] && p2_v_t[gtr] && a_v_t[gtr] && a1_v_t[gtr] && b_v_t[gtr];
			assign pipe_to_p1_t[gtr] = p1_v_t[gtr] && p2_v_t[gtr] && a_v_t[gtr] && a1_v_t[gtr] && b_v_t[gtr];
			assign pipe_to_p2_t[gtr] = p2_v_t[gtr] && a_v_t[gtr] && a1_v_t[gtr] && b_v_t[gtr];
			assign pipe_to_a_t[gtr]  = a_v_t[gtr] && a1_v_t[gtr] && b_v_t[gtr];
			assign pipe_to_a1_t[gtr] = a1_v_t[gtr] && b_v_t[gtr];

			assign p_free_t[gtr]     = wr_free_t_a[gtr] || !pipe_to_b_t[gtr];
			assign p0_free_t[gtr]    = !p0_v_t[gtr] || wr_free_t_a[gtr] || !pipe_to_p0_t[gtr];
			assign p1_free_t[gtr]    = !p1_v_t[gtr] || wr_free_t_a[gtr] || !pipe_to_p1_t[gtr];
			assign p2_free_t[gtr]    = !p2_v_t[gtr] || wr_free_t_b[gtr] || !pipe_to_p2_t[gtr];
			assign a_free_t[gtr]     = !a_v_t[gtr]  || wr_free_t_b[gtr] || !pipe_to_a_t[gtr];
			assign a1_free_t[gtr]    = !a1_v_t[gtr] || wr_free_t_b[gtr] || !pipe_to_a1_t[gtr];
			assign p0_en_t[gtr]      = p_v_t[gtr]  && (wr_free_t_a[gtr] || !pipe_to_p0_t[gtr]);
			assign p1_en_t[gtr]      = p0_v_t[gtr] && (wr_free_t_a[gtr] || !pipe_to_p1_t[gtr]);
			assign p2_en_t[gtr]      = p1_v_t[gtr] && (wr_free_t_a[gtr] || !pipe_to_p2_t[gtr]);
			assign a_en_p2_t[gtr]    = p2_v_t[gtr] && (wr_free_t_b[gtr] || !pipe_to_a_t[gtr]);
			assign a_en_f_t[gtr]     = a_pend_t[gtr] && f_valid;
			assign a1_en_t[gtr]      = a_v_t[gtr] && (wr_free_t_b[gtr] || !pipe_to_a1_t[gtr]);
			assign a1_take_t[gtr]    = a1_v_t[gtr] && (!b_v_t[gtr] || a1_same_t_q[gtr] || wr_free_t_b[gtr]);
			assign wr_take_t[gtr]    = wr_free_t_b[gtr] && b_v_t[gtr] && (a1_v_t[gtr] ? !a1_same_t_q[gtr] : idle_now_q[gtr]);
			assign a1_take_xt[gtr]   = a1_v_xt[gtr] && (!b_v_xt[gtr] || a1_same_t_q[gtr] || wr_free_xt[gtr]);
			assign wr_take_xt[gtr]   = wr_free_xt[gtr] && b_v_xt[gtr] && (a1_v_xt[gtr] ? !a1_same_t_q[gtr] : idle_now_q[gtr]);

			assign need2_ok_t[gtr]   = !need2_a_w[C6_IDX] || v1_t[V_IDX];
			wire fire_static_t = active_t[gtr] && v0_t[V_IDX] && !a_pend_t[gtr] && need2_ok_t[gtr];
			wire pa_any5_t     = p_v_t[gtr] || p0_v_t[gtr] || p1_v_t[gtr] || p2_v_t[gtr] || a_v_t[gtr];
			wire pa_all5_t     = p_v_t[gtr] && p0_v_t[gtr] && p1_v_t[gtr] && p2_v_t[gtr] && a_v_t[gtr];
			wire ab_all2_t     = a1_v_t[gtr] && b_v_t[gtr];
			wire pipe_ok_t     = (slow_t[gtr] ? !pa_any5_t : 1'b1) &&
				(wr_free_t_b[gtr] || (slow_t[gtr] ? !ab_all2_t : (!pa_all5_t || !ab_all2_t)));
			assign may_load_t[gtr]   = active_t[gtr] && lines_left_nz_t[gtr];
			assign lq_pop_t[gtr]     = may_load_t[gtr] && lq_valid && (!v0_t[V_IDX] || !v1_t[V_IDX]);
			assign shift_ge_t[gtr]   = shift_ge_r_w[C6_IDX] && active_t[gtr];
			assign two_used_t[gtr]   = two_used_a_w[C6_IDX] && active_t[gtr];
			assign fire_t[gtr]       = fire_static_t && pipe_ok_t;

			localparam integer BASE_SL = (gtr < 4) ? (gtr * 6) : (24 + ((gtr - 4) * 5));
			localparam integer DB_SL   = BASE_SL + 0;
			localparam integer SW_SL   = BASE_SL + 1;
			localparam integer TB_SL   = BASE_SL + 2;
			localparam integer DBP_SL  = BASE_SL + 3;
			localparam integer SWP_SL  = BASE_SL + 4;
			localparam integer DB2_SL  = 64 + gtr * 2 + 0;
			localparam integer SW2_SL  = 64 + gtr * 2 + 1;
			localparam integer FC_SL   = 88 + gtr;

			wire tb_pa_any5 = p_v_sl[TB_SL] || p0_v_sl[TB_SL] || p1_v_sl[TB_SL] || p2_v_sl[TB_SL] || a_v_sl[TB_SL];
			wire tb_pa_all5 = p_v_sl[TB_SL] && p0_v_sl[TB_SL] && p1_v_sl[TB_SL] && p2_v_sl[TB_SL] && a_v_sl[TB_SL];
			wire tb_ab_all2 = a1_v_sl[TB_SL] && b_v_sl[TB_SL];
			wire tb_pipe_ok = (slow_sl[TB_SL] ? !tb_pa_any5 : 1'b1) &&
				(wr_free_t_a[gtr] || !wr_valid_g[TB_SL] || (slow_sl[TB_SL] ? !tb_ab_all2 : (!tb_pa_all5 || !tb_ab_all2)));
			wire tb_need2   = !need2_a_w[C6_IDX] || v1_sl[TB_SL];
			assign fire_tb[gtr] = active_p[TB_SL] && v0_sl[TB_SL] && !a_pend_sl[TB_SL] && tb_need2 && tb_pipe_ok;
			assign fire_tc[gtr] = active_p[FC_SL] && v0_sl[FC_SL] && !a_pend_sl[FC_SL] &&
				(!need2_b_w[C6_IDX] || v1_sl[FC_SL]) &&
				((slow_sl[FC_SL] ? !(p_v_sl[FC_SL] || p0_v_sl[FC_SL] || p1_v_sl[FC_SL] || p2_v_sl[FC_SL] || a_v_sl[FC_SL]) : 1'b1) &&
				 (wr_free_t_b[gtr] || !wr_valid_g[FC_SL] || (slow_sl[FC_SL] ? !(a1_v_sl[FC_SL] && b_v_sl[FC_SL]) :
				  (!(p_v_sl[FC_SL] && p0_v_sl[FC_SL] && p1_v_sl[FC_SL] && p2_v_sl[FC_SL] && a_v_sl[FC_SL]) || !(a1_v_sl[FC_SL] && b_v_sl[FC_SL])))));

			wire db_pa_any5 = p_v_sl[DB_SL] || p0_v_sl[DB_SL] || p1_v_sl[DB_SL] || p2_v_sl[DB_SL] || a_v_sl[DB_SL];
			wire db_pa_all5 = p_v_sl[DB_SL] && p0_v_sl[DB_SL] && p1_v_sl[DB_SL] && p2_v_sl[DB_SL] && a_v_sl[DB_SL];
			wire db_ab_all2 = a1_v_sl[DB_SL] && b_v_sl[DB_SL];
			wire db_pipe_ok = (slow_sl[DB_SL] ? !db_pa_any5 : 1'b1) &&
				(wr_free_t_a[gtr] || !wr_valid_g[DB_SL] || (slow_sl[DB_SL] ? !db_ab_all2 : (!db_pa_all5 || !db_ab_all2)));
			wire db_need2   = !need2_a_w[C6_IDX] || v1_sl[DB_SL];
			wire db_fire    = active_p[DB_SL] && v0_sl[DB_SL] && !a_pend_sl[DB_SL] && db_need2 && db_pipe_ok;
			assign drop_both_t[gtr] = db_fire && (two_used_a_w[C6_IDX] || r_last_group_t[gtr]);

			wire sw_pa_any5 = p_v_sl[SW_SL] || p0_v_sl[SW_SL] || p1_v_sl[SW_SL] || p2_v_sl[SW_SL] || a_v_sl[SW_SL];
			wire sw_pa_all5 = p_v_sl[SW_SL] && p0_v_sl[SW_SL] && p1_v_sl[SW_SL] && p2_v_sl[SW_SL] && a_v_sl[SW_SL];
			wire sw_ab_all2 = a1_v_sl[SW_SL] && b_v_sl[SW_SL];
			wire sw_pipe_ok = (slow_sl[SW_SL] ? !sw_pa_any5 : 1'b1) &&
				(wr_free_t_a[gtr] || !wr_valid_g[SW_SL] || (slow_sl[SW_SL] ? !sw_ab_all2 : (!sw_pa_all5 || !sw_ab_all2)));
			wire sw_need2   = !need2_b_w[C6_IDX] || v1_sl[SW_SL];
			wire sw_fire    = active_p[SW_SL] && v0_sl[SW_SL] && !a_pend_sl[SW_SL] && sw_need2 && sw_pipe_ok;
			assign shift_win_t[gtr]  = sw_fire && shift_ge_r_w[C6_IDX] && !two_used_t_w[gtr];
			assign shift_win_tb[gtr] = sw_fire && shift_ge_r_w[C6_IDX] && !two_used_tb_w[gtr];

			wire db2_pa_any5 = p_v_sl[DB2_SL] || p0_v_sl[DB2_SL] || p1_v_sl[DB2_SL] || p2_v_sl[DB2_SL] || a_v_sl[DB2_SL];
			wire db2_pa_all5 = p_v_sl[DB2_SL] && p0_v_sl[DB2_SL] && p1_v_sl[DB2_SL] && p2_v_sl[DB2_SL] && a_v_sl[DB2_SL];
			wire db2_ab_all2 = a1_v_sl[DB2_SL] && b_v_sl[DB2_SL];
			wire db2_pipe_ok = (slow_sl[DB2_SL] ? !db2_pa_any5 : 1'b1) &&
				(wr_free_t_a[gtr] || !wr_valid_g[DB2_SL] || (slow_sl[DB2_SL] ? !db2_ab_all2 : (!db2_pa_all5 || !db2_ab_all2)));
			wire db2_need2   = !need2_b_w[C6_IDX] || v1_sl[DB2_SL];
			wire db2_fire    = active_p[DB2_SL] && v0_sl[DB2_SL] && !a_pend_sl[DB2_SL] && db2_need2 && db2_pipe_ok;
			assign drop_both_t1[gtr] = db2_fire && (two_used_a_w[C6_IDX] || r_last_group_t[gtr]);

			wire sw2_pa_any5 = p_v_sl[SW2_SL] || p0_v_sl[SW2_SL] || p1_v_sl[SW2_SL] || p2_v_sl[SW2_SL] || a_v_sl[SW2_SL];
			wire sw2_pa_all5 = p_v_sl[SW2_SL] && p0_v_sl[SW2_SL] && p1_v_sl[SW2_SL] && p2_v_sl[SW2_SL] && a_v_sl[SW2_SL];
			wire sw2_ab_all2 = a1_v_sl[SW2_SL] && b_v_sl[SW2_SL];
			wire sw2_pipe_ok = (slow_sl[SW2_SL] ? !sw2_pa_any5 : 1'b1) &&
				(wr_free_t_a[gtr] || !wr_valid_g[SW2_SL] || (slow_sl[SW2_SL] ? !sw2_ab_all2 : (!sw2_pa_all5 || !sw2_ab_all2)));
			wire sw2_need2   = !need2_b_w[C6_IDX] || v1_sl[SW2_SL];
			wire sw2_fire    = active_p[SW2_SL] && v0_sl[SW2_SL] && !a_pend_sl[SW2_SL] && sw2_need2 && sw2_pipe_ok;
			assign shift_win_t1[gtr]  = sw2_fire && shift_ge_t1_w[C6_IDX] && !two_used_t1_w[gtr];
			assign shift_win_t1b[gtr] = sw2_fire && shift_ge_t1_w[C6_IDX] && !two_used_t1b_w[gtr];

			wire dbp_pa_any5 = p_v_sl[DBP_SL] || p0_v_sl[DBP_SL] || p1_v_sl[DBP_SL] || p2_v_sl[DBP_SL] || a_v_sl[DBP_SL];
			wire dbp_pa_all5 = p_v_sl[DBP_SL] && p0_v_sl[DBP_SL] && p1_v_sl[DBP_SL] && p2_v_sl[DBP_SL] && a_v_sl[DBP_SL];
			wire dbp_ab_all2 = a1_v_sl[DBP_SL] && b_v_sl[DBP_SL];
			wire dbp_pipe_ok = (slow_sl[DBP_SL] ? !dbp_pa_any5 : 1'b1) &&
				(wr_free_t_b[gtr] || !wr_valid_g[DBP_SL] || (slow_sl[DBP_SL] ? !dbp_ab_all2 : (!dbp_pa_all5 || !dbp_ab_all2)));
			wire dbp_need2   = !need2_b_w[C6_IDX] || v1_sl[DBP_SL];
			wire dbp_fire    = active_p[DBP_SL] && v0_sl[DBP_SL] && !a_pend_sl[DBP_SL] && dbp_need2 && dbp_pipe_ok;
			assign drop_both_p[gtr] = dbp_fire && (two_used_c_w[C6_IDX] || r_last_group_t[gtr]);

			wire swp_pa_any5 = p_v_sl[SWP_SL] || p0_v_sl[SWP_SL] || p1_v_sl[SWP_SL] || p2_v_sl[SWP_SL] || a_v_sl[SWP_SL];
			wire swp_pa_all5 = p_v_sl[SWP_SL] && p0_v_sl[SWP_SL] && p1_v_sl[SWP_SL] && p2_v_sl[SWP_SL] && a_v_sl[SWP_SL];
			wire swp_ab_all2 = a1_v_sl[SWP_SL] && b_v_sl[SWP_SL];
			wire swp_pipe_ok = (slow_sl[SWP_SL] ? !swp_pa_any5 : 1'b1) &&
				(wr_free_t_b[gtr] || !wr_valid_g[SWP_SL] || (slow_sl[SWP_SL] ? !swp_ab_all2 : (!swp_pa_all5 || !swp_ab_all2)));
			wire swp_need2   = !need2_b_w[C6_IDX] || v1_sl[SWP_SL];
			wire swp_fire    = active_p[SWP_SL] && v0_sl[SWP_SL] && !a_pend_sl[SWP_SL] && swp_need2 && swp_pipe_ok;
			assign shift_win_p[gtr] = swp_fire && shift_ge_p_w[C6_IDX] && !two_used_d_w[C6_IDX];
		end
		for (gtr = 0; gtr < 44; gtr = gtr + 1) begin : g_lq_m
			localparam integer LQT = (gtr < 24) ? (gtr / 2) : ((gtr < 32) ? (gtr - 24) : (gtr - 32));
			assign lq_pop_m[gtr] = lq_pop_t[LQT] && (!v0_sl[(gtr < 32) ? (32 + gtr) : gtr] || !v1_sl[(gtr < 32) ? (32 + gtr) : gtr]);
		end
		for (gtr = 0; gtr < 136; gtr = gtr + 1) begin : g_fire_m
			localparam integer FT_IDX = (gtr < 60) ? (gtr % 12) : ((gtr < 108) ? ((gtr - 60) % 12) : ((gtr < 132) ? ((gtr - 108) / 2) : (gtr - 132)));
			assign fire_ctrl_m[gtr] = ((gtr < 60) ? fire_tb[FT_IDX] : fire_tc[FT_IDX]) && active_m[gtr];
		end
		for (gtr = 0; gtr < 100; gtr = gtr + 1) begin : g_bp_sl
			localparam integer T_IDX  = (gtr < 24) ? (gtr / 6) : ((gtr < 64) ? (4 + ((gtr - 24) / 5)) : ((gtr < 88) ? ((gtr - 64) / 2) : (gtr - 88)));
			localparam integer SH_SL  = (gtr < 44) ? (12 + (gtr / 6)) : ((gtr < 64) ? (8 + ((gtr - 44) / 5)) : ((gtr < 88) ? gtr : (gtr - 88)));
			wire wr_free_g_a = wr_free_t_a[T_IDX] || !wr_valid_g[gtr];
			wire wr_free_g_b = wr_free_t_b[T_IDX] || !wr_valid_g[gtr];
			assign wr_clr_g[gtr]      = wr_clr_t[T_IDX] && wr_valid_g[gtr];
			assign pipe_to_b_sl[gtr]  = p_v_sl[gtr] && p0_v_sl[gtr] && p1_v_sl[gtr] && p2_v_sl[gtr] && a_v_sl[gtr] && a1_v_sl[gtr] && b_v_sl[gtr];
			assign pipe_to_p0_sl[gtr] = p0_v_sl[gtr] && p1_v_sl[gtr] && p2_v_sl[gtr] && a_v_sl[gtr] && a1_v_sl[gtr] && b_v_sl[gtr];
			assign pipe_to_p1_sl[gtr] = p1_v_sl[gtr] && p2_v_sl[gtr] && a_v_sl[gtr] && a1_v_sl[gtr] && b_v_sl[gtr];
			assign pipe_to_p2_sl[gtr] = p2_v_sl[gtr] && a_v_sl[gtr] && a1_v_sl[gtr] && b_v_sl[gtr];
			assign pipe_to_a_sl[gtr]  = a_v_sl[gtr] && a1_v_sl[gtr] && b_v_sl[gtr];
			assign pipe_to_a1_sl[gtr] = a1_v_sl[gtr] && b_v_sl[gtr];

			assign p_free_sl[gtr]     = wr_free_g_a || !pipe_to_b_sl[gtr];
			assign p0_free_sl[gtr]    = !p0_v_sl[gtr] || wr_free_g_a || !pipe_to_p0_sl[gtr];
			assign p1_free_sl[gtr]    = !p1_v_sl[gtr] || wr_free_g_a || !pipe_to_p1_sl[gtr];
			assign p2_free_sl[gtr]    = !p2_v_sl[gtr] || wr_free_g_b || !pipe_to_p2_sl[gtr];
			assign a_free_sl[gtr]     = !a_v_sl[gtr]  || wr_free_g_b || !pipe_to_a_sl[gtr];
			assign a1_free_sl[gtr]    = !a1_v_sl[gtr] || wr_free_g_b || !pipe_to_a1_sl[gtr];

			assign p0_en_sl[gtr]      = p_v_sl[gtr]  && (wr_free_g_a || !pipe_to_p0_sl[gtr]);
			assign p1_en_sl[gtr]      = p0_v_sl[gtr] && (wr_free_g_a || !pipe_to_p1_sl[gtr]);
			assign ds_p0_en[gtr]      = p_v_sl[gtr]  && (wr_free_g_b || !pipe_to_p0_sl[gtr]);
			assign ds_p1_en[gtr]      = p0_v_sl[gtr] && (wr_free_g_b || !pipe_to_p1_sl[gtr]);
			assign p2_en_sl[gtr]      = p1_v_sl[gtr] && (wr_free_g_a || !pipe_to_p2_sl[gtr]);
			assign a_en_p2_sl[gtr]    = p2_v_sl[gtr] && (wr_free_g_b || !pipe_to_a_sl[gtr]);
			assign a_en_f_sl[gtr]     = a_pend_sl[gtr] && f_valid && (((gtr % 2) == 0) ? a_pend_t[T_IDX] : a_pend_t[T_IDX + 12]);
			assign a1_en_sl[gtr]      = a_v_sl[gtr] && (wr_free_g_b || !pipe_to_a1_sl[gtr]);
			assign a1_take_sl[gtr]    = a1_v_sl[gtr] && (!b_v_sl[gtr] || a1_same_h_q[SH_SL] || wr_free_g_b);
			assign wr_take_sl[gtr]    = wr_free_g_b && b_v_sl[gtr] && (a1_v_sl[gtr] ? !a1_same_h_q[SH_SL] : idle_now_q[gtr % 16]);

			assign fire_ctrl_sl[gtr]   = ((gtr < 64) ? fire_t[T_IDX] : ((gtr < 88) ? fire_tb[T_IDX] : fire_tc[T_IDX])) && active_p[gtr];
			assign drop_both_sl[gtr]   = drop_both_t[T_IDX];
			assign shift_win_sl[gtr]   = shift_win_t[T_IDX];
			assign shift_win_sl_b[gtr] = shift_win_tb[T_IDX];
			assign drop_both_sl1[gtr]  = drop_both_t1[T_IDX];
			assign shift_win_sl1[gtr]  = shift_win_t1[T_IDX];
			assign shift_win_sl1_b[gtr]= shift_win_t1b[T_IDX];
			assign drop_both_psl[gtr]  = drop_both_p[T_IDX];
			assign shift_win_psl[gtr]  = shift_win_p[T_IDX];
			if (gtr < 64) begin : g_buf_sl64
				assign buf0_wr_sl[gtr] = lq_pop_m[gtr / 2] && (head_rep[gtr] == v0_sl[gtr]);
				assign buf1_wr_sl[gtr] = lq_pop_m[gtr / 2] && (head_rep[gtr] != v0_sl[gtr]);
			end else begin : g_buf_hi24
				assign buf0_wr_sl[gtr] = 1'b0;
				assign buf1_wr_sl[gtr] = 1'b0;
			end
		end
		for (gtr = 0; gtr < 96; gtr = gtr + 1) begin : g_bp_x
			localparam integer XT_IDX = gtr / 8;
			localparam integer X_SH   = 20 + (gtr / 6);
			assign wr_free_x[gtr]     = wr_free_xt[XT_IDX] || !wr_valid_x[gtr];
			assign wr_clr_x[gtr]      = wr_clr_xt[XT_IDX] && wr_valid_x[gtr];
			assign pipe_to_a_x[gtr]   = a_v_x[gtr] && a1_v_x[gtr] && b_v_x[gtr];
			assign pipe_to_a1_x[gtr]  = a1_v_x[gtr] && b_v_x[gtr];
			assign a_free_x[gtr]      = !a_v_x[gtr]  || wr_free_x[gtr] || !pipe_to_a_x[gtr];
			assign a1_free_x[gtr]     = !a1_v_x[gtr] || wr_free_x[gtr] || !pipe_to_a1_x[gtr];
			assign a_en_p2_x[gtr]     = p2_v_x[gtr] && (wr_free_x[gtr] || !pipe_to_a_x[gtr]);
			assign a_en_f_x[gtr]      = a_pend_x[gtr] && a_en_f_t[XT_IDX];
			assign a1_en_x[gtr]       = a_v_x[gtr] && (wr_free_x[gtr] || !pipe_to_a1_x[gtr]);
			assign a1_take_x[gtr]     = a1_v_x[gtr] && (!b_v_x[gtr] || a1_same_h_q[X_SH] || wr_free_x[gtr]);
			assign wr_take_x[gtr]     = wr_free_x[gtr] && b_v_x[gtr] && (a1_v_x[gtr] ? !a1_same_h_q[X_SH] : idle_now_q[gtr % 16]);
		end
	endgenerate

	wire wr_free = !wr_valid || wr_ready;
	wire a1_same = a1_same_m_q;
	wire a1_take = a1_v && (!b_v || a1_same || wr_free);
	wire a1_free = !a1_v || !b_v || wr_free;
	wire a_free = !a_v || a1_free;
	wire p2_free = !p2_v || a_free;
	wire p1_free = !p1_v || p2_free;
	wire p0_free = !p0_v || p1_free;
	wire p_free = !p_v || p0_free;
	wire pa_any5 = p_v || p0_v || p1_v || p2_v || a_v;
	wire pa_all5 = p_v && p0_v && p1_v && p2_v && a_v;
	wire ab_all2 = a1_v && b_v;
	wire pipe_ok = (slow && !pa_any5 && (wr_free || !ab_all2)) || (!slow && (wr_free || !pa_all5 || !ab_all2));
	wire fire_base  = active && v0 && !a_pend && pipe_ok;
	wire fire_cond  = fire_base && (!need2 || v1);
	wire fire_ctrl  = fire_cond;

	reg fv_start;
	reg [2:0] fv_n;
	reg [511:0] fv_in_s;

	always @(posedge clk or negedge frst_l2_n[7]) begin
		if (!frst_l2_n[7]) begin
			fv_start <= 1'b0;
		end else begin
			fv_start <= fire_t[11] && slow_t[11];
		end
	end

	wire [6:0] fv_end_sum_w;
	wire fv_end_co_unused;
	am_add #(.W(7)) a_fv_end (.a({{(7-LS){1'b0}}, p_off_rep[7*LS +: LS]}), .b({2'd0, p_nb_lo}), .ci(1'b0), .s(fv_end_sum_w), .co(fv_end_co_unused));

	always @(posedge clk) begin
		fv_n <= r_n_tree[2:0];
		fv_in_s <= win_512_eff;
		if (fv_start) fv_end_rep <= {2{fv_end_sum_w}};
	end

	atg_blt_favg fv (
		.clk(clk), .rst_n(frst_favg_n), .i_valid(fv_start), .i_ready(f_ready), .fmt(fmt), .psl(psl),
		.npx(fv_n), .in_s(fv_in_s), .o_valid(f_valid), .o_ready(1'b1), .out_p(favg)
	);
	wire is_last_group = r_last_group;
	wire row_end = fire_ctrl && is_last_group;

	/* gend less one or two lines (the window's lines the group used up; only one is taken in a cycle). */
	wire shift_win = fire_ctrl && shift_ge && !two_used;
	wire drop_both = fire_ctrl && (two_used || row_end);

	/* The window after this cycle's group (before a load). */
	wire may_load = active && lines_left_nz;
	assign lq_pop = may_load && lq_valid && (!v0 || !v1);
	assign ln_pop = lq_valid && lq_pop;
	assign rq_pop = rq_pop_sl[0];

	/* Constant-offset equality Stage A byte shift (<= 9 cmos3, FO <= 12). */
	wire [LBITS-1:0] a_shf;
	genvar gkb;
	generate
		for (gkb = 0; gkb < LB; gkb = gkb + 1) begin : g_ashf_byte
			localparam integer APX_BLK = gkb / 16;
			wire [127:0] a_px_c = a_px_rep[APX_BLK*128 +: 128];

			wire [LS-1:0] off_lo = a_off_sh_rep[(2*gkb + 0)*LS +: LS];
			wire [LS-1:0] off_hi = a_off_sh_rep[(2*gkb + 1)*LS +: LS];
			wire [15:0] en16_lo, en16_hi;
			genvar gpq;
			for (gpq = 0; gpq < 16; gpq = gpq + 1) begin : g_eq16
				if (gkb >= gpq) begin : g_ge
					localparam [LS-1:0] TGT = gkb[LS-1:0] - gpq[LS-1:0];
					assign en16_lo[gpq] = (off_lo == TGT);
					assign en16_hi[gpq] = (off_hi == TGT);
				end else begin : g_lt
					assign en16_lo[gpq] = 1'b0;
					assign en16_hi[gpq] = 1'b0;
				end
			end

			genvar gbi, gi;
			for (gbi = 0; gbi < 4; gbi = gbi + 1) begin : g_nib
				wire [15:0] lo_t, hi_t;
				for (gi = 0; gi < 16; gi = gi + 1) begin : g_t
					assign lo_t[gi] = en16_lo[gi] & a_px_c[gi*8 + gbi];
					assign hi_t[gi] = en16_hi[gi] & a_px_c[gi*8 + 4 + gbi];
				end
				assign a_shf[gkb*8 + gbi]     = |lo_t;
				assign a_shf[gkb*8 + 4 + gbi] = |hi_t;
			end
		end
	endgenerate
	wire [LB-1:0] a_be;

	genvar ob;
	generate
		for (ob = 0; ob < LB; ob = ob + 1) begin : g_ones
			wire [LS-1:0] off_be = a_off_be_rep[ob*LS +: LS];
			wire [6:0]    end_be = a_end_rep[(ob / 4)*7 +: 7];
			if (ob == 0) begin : g_be0
				assign a_be[ob] = (off_be == {LS{1'b0}}) && ({{(7-LS){1'b0}}, ob[LS-1:0]} < end_be) && ds_be_r[ob];
			end else if (ob == LB - 1) begin : g_bel
				assign a_be[ob] = ({{(7-LS){1'b0}}, ob[LS-1:0]} < end_be) && ds_be_r[ob];
			end else begin : g_bem
				assign a_be[ob] = (off_be <= ob[LS-1:0]) && ({{(7-LS){1'b0}}, ob[LS-1:0]} < end_be) && ds_be_r[ob];
			end
		end
	endgenerate

	/* The row's counts: the lines left, the next pixel and the pixels left; a group's bytes. */
	wire [16:0] ll_dec, x_next, rem_next;
	wire [2:0] r_n_c1 = r_n_tree[5:3];
	wire [3:0] r_n_oh_x0 = r_n_oh_tree[4 +: 4];
	wire [4:0] grp_nb = (r_n_c1 == 3'd1) ? grp_nb_k[1] : (r_n_c1 == 3'd2) ? grp_nb_k[2] : (r_n_c1 == 3'd3) ? grp_nb_k[3] : grp_nb_k[4];
	wire [2:0] row_co_unused;

	am_sub #(.W(17)) s_ll (.a(lines_left), .b(17'd0), .bi(1'b1), .d(ll_dec), .bo(row_co_unused[0]));

	/* Balanced tree x_next (<= 4 cmos3) + 3-way even shift xb_next_w (<= 11 cmos3). */
	assign x_next[0] = x[0] ^ (r_n_oh_x0[0] | r_n_oh_x0[2]);
	assign x_next[1] = (x[1] ^ r_n_oh_x0[1]) ^ ((r_n_oh_x0[0] & x[0]) | (r_n_oh_x0[2] & ~x[0]));
	wire x_g3_2   = &x[3:2];
	wire x_g5_4   = &x[5:4];
	wire x_g7_6   = &x[7:6];
	wire x_g11_10 = &x[11:10];
	wire x_g13_12 = &x[13:12];
	wire x_g15_14 = &x[15:14];
	wire x_g4_2n  = ~(&x[4:2]);
	wire x_g7_5n  = ~(&x[7:5]);
	wire x_g9_8n  = ~(&x[9:8]);
	wire x_g9_2   = ~(x_g4_2n | x_g7_5n | x_g9_8n);
	wire x_g5_2_a = x_g5_4 & x_g3_2;
	wire x_c2_lo_g5 = x_c2_lo_r & x_g5_2_a;
	wire x_c2_hi_g9 = x_c2_hi_r & x_g9_2;
	wire x_g13_10 = x_g13_12 & x_g11_10;
	assign x_next[2]  = x[2]  ^ x_c2_lo_r;
	assign x_next[3]  = x[3]  ^ (x_c2_lo_r & x[2]);
	assign x_next[4]  = x[4]  ^ (x_c2_lo_r & x_g3_2);
	assign x_next[5]  = x[5]  ^ ((x_c2_lo_r & x[4]) & x_g3_2);
	assign x_next[6]  = x[6]  ^ x_c2_lo_g5;
	assign x_next[7]  = x[7]  ^ (x_c2_lo_g5 & x[6]);
	assign x_next[8]  = x[8]  ^ (x_c2_lo_g5 & x_g7_6);
	assign x_next[9]  = x[9]  ^ ((x_c2_lo_g5 & x[8]) & x_g7_6);
	wire [6:1] x_hi_p1 = {
		x[16] ^ (x_g15_14 & x_g13_10),
		x[15] ^ (x[14] & x_g13_10),
		x[14] ^ x_g13_10,
		x[13] ^ (x[12] & x_g11_10),
		x[12] ^ x_g11_10,
		x[11] ^ x[10]
	};
	assign x_next[10]    = x[10] ^ x_c2_hi_g9;
	assign x_next[16:11] = x_c2_hi_g9 ? x_hi_p1 : x[16:11];
	wire [3:0] x_lo_oh_next_w = {
		x_next[1] & x_next[0], x_next[1] & ~x_next[0],
		~x_next[1] & x_next[0], ~x_next[1] & ~x_next[0]
	};
	wire [18:0] x_t_in_nx = {
		tiled_da_r[3] ? x_next[16:14] : 3'b000,
		tiled_da_r[4] ? x_next[13:10] : {2'b00, x_next[13:12]},
		tiled_da_r[2] ? x_next[9:6]   : x_next[11:8],
		tiled_da_r[5] ? x_next[5:2]   : x_next[7:4],
		tiled_da_r[1] ? 2'b00         : x_next[3:2],
		x_next[1:0]
	};
	wire [10:0] x_t_sh_nx_lo =
		({11{xb_ev_lo_r[0]}} & x_t_in_nx[10:0]) |
		({11{xb_ev_lo_r[1]}} & {x_t_in_nx[8:0], 2'b00}) |
		({11{xb_ev_lo_r[2]}} & {x_t_in_nx[6:0], 4'b0000});
	wire [11:0] x_t_sh_nx_hi =
		({12{xb_ev_hi_r[0]}} & {4'd0, x_t_in_nx[18:11]}) |
		({12{xb_ev_hi_r[1]}} & {2'd0, x_t_in_nx[18:9]})  |
		({12{xb_ev_hi_r[2]}} & x_t_in_nx[18:7]);
	wire [22:0] xb_next_w = {x_t_sh_nx_hi, x_t_sh_nx_lo};
	wire x_c3_unused = 1'b0, x_co0 = 1'b0, x_co1 = 1'b0;

	wire [3:0] r_n_oh_rem = r_n_oh_tree[32 +: 4];
	wire rem_nx0 = rem[0] ^ (r_n_oh_rem[0] | r_n_oh_rem[2]);
	wire rem_nx1 = (rem[1] ^ r_n_oh_rem[1]) ^ ((r_n_oh_rem[0] & ~rem[0]) | (r_n_oh_rem[2] & rem[0]));
	wire rem_c2  = r_n_oh_rem[3] | (r_n_oh_rem[2] & ~(&rem[1:0])) | (r_n_oh_rem[1] & ~rem[1]) | (r_n_oh_rem[0] & ~(|rem[1:0]));
	wire rem_nx2 = rem[2] ^ rem_c2;
	assign rem_next[2:0] = {rem_nx2, rem_nx1, rem_nx0};
	wire rem_bo3 = (r_n_oh_rem[3] & ~rem[2]) |
	               (r_n_oh_rem[2] & (~rem[2] & ~(&rem[1:0]))) |
	               (r_n_oh_rem[1] & (~rem[2] & ~rem[1])) |
	               (r_n_oh_rem[0] & (~(|rem[2:0])));
	wire rem_p3_6  = ~(|rem[6:3]);
	wire rem_p7_10 = ~(|rem[10:7]);
	wire rem_p3_10 = rem_p3_6 & rem_p7_10;
	wire rem_bo7   = rem_bo3 & rem_p3_6;
	wire rem_bo11  = rem_bo3 & rem_p3_10;
	wire [3:0] r_hi_0 = {
		rem[6] ^ (rem_bo3 & ~(|rem[5:3])),
		rem[5] ^ (rem_bo3 & ~(|rem[4:3])),
		rem[4] ^ (rem_bo3 & ~rem[3]),
		rem[3] ^ rem_bo3
	};
	wire [3:0] r_hi_1 = {
		rem[10] ^ (rem_bo7 & ~(|rem[9:7])),
		rem[9]  ^ (rem_bo7 & ~(|rem[8:7])),
		rem[8]  ^ (rem_bo7 & ~rem[7]),
		rem[7]  ^ rem_bo7
	};
	wire [5:0] r_hi_2_m1;
	wire r_hi_2_co_unused;
	am_sub #(.W(6)) s_rem_hi2_m1 (.a(rem[16:11]), .b(6'd1), .bi(1'b0), .d(r_hi_2_m1), .bo(r_hi_2_co_unused));
	wire [5:0] r_hi_2 = rem_bo11 ? r_hi_2_m1 : rem[16:11];
	assign rem_next[16:3] = {r_hi_2, r_hi_1, r_hi_0};
	assign row_co_unused[2:1] = 2'd0;

	wire rem_hi4_next_w      = (|rem[16:5]) || (rem[4] && (rem[3] || !rem_bo3));
	wire rem_has_high_next_w = rem_hi4_r || (rem[3] && !rem_bo3);

	/* Pre-registered raw rm in ng_k_r[15:0]; split nmax clamping across a/b/c for low CG_FO & depth <= 11. */
	wire [3:0] r_n_oh_ng_a  = r_n_oh_tree[3:0];
	wire [3:0] r_n_oh_ng_b  = r_n_oh_tree[36 +: 4];
	wire [3:0] r_n_oh_ng_c  = r_n_oh_tree[40 +: 4];
	wire [3:0] r_n_oh_ng_d  = r_n_oh_tree[52 +: 4];
	wire [3:0] r_n_oh_ng2_l = r_n_oh_tree[44 +: 4];
	wire [3:0] r_n_oh_ng2_h = r_n_oh_tree[48 +: 4];
	wire [3:0] r_n_oh_ng3   = r_n_oh_tree[64 +: 4];

	wire rm_is1_a = |(r_n_oh_ng_a & ng_k_r[3:0]);
	wire rm_is2_a = |(r_n_oh_ng_a & ng_k_r[7:4]);
	wire rm_is3_a = |(r_n_oh_ng_a & ng_k_r[11:8]);
	wire rm_is4_a = |(r_n_oh_ng_a & ng_k_r[15:12]);
	wire ng_is1_a = nmax_is1_r || rm_is1_a;
	wire ng_is2_a = !nmax_is1_r && (nmax_is2_r[0] ? !rm_is1_a : rm_is2_a);
	wire ng_is3_a = !nmax_is1_r && !nmax_is2_r[0] && rm_is3_a;
	wire ng_is4_a = !nmax_is1_r && !nmax_is2_r[0] && rm_is4_a;

	wire rm_is1_d = |(r_n_oh_ng_d & ng_k_r[3:0]);
	wire rm_is2_d = |(r_n_oh_ng_d & ng_k_r[7:4]);
	wire rm_is3_d = |(r_n_oh_ng_d & ng_k_r[11:8]);
	wire rm_is4_d = |(r_n_oh_ng_d & ng_k_r[15:12]);
	wire ng_is1_d = nmax_is1_r || rm_is1_d;
	wire ng_is2_d = !nmax_is1_r && (nmax_is2_r[0] ? !rm_is1_d : rm_is2_d);
	wire ng_is3_d = !nmax_is1_r && !nmax_is2_r[0] && rm_is3_d;
	wire ng_is4_d = !nmax_is1_r && !nmax_is2_r[0] && rm_is4_d;

	wire [3:0] r_n_oh_ng_e  = r_n_oh_tree[92 +: 4];
	wire [3:0] r_n_oh_ng_f  = r_n_oh_tree[8  +: 4];

	wire [3:0] rem4_r_w  = {rem[3],   rem_lo_b};
	wire [3:0] rem4_rb_w = {rem3_rb,  rem_lo_bd};
	wire [3:0] rem4_rc_w = {rem3_rc,  rem_lo_bc};
	wire [3:0] rem4_rd_w = {rem3_rd,  rem_lo_bf};
	wire [3:0] rem4_re_w = {rem3_rc,  rem_lo_be};
	wire [3:0] rem4_rg_w = {rem3_rg,  rem_lo_bg};
	wire [3:0] rem4_rh_w = {rem3_rh,  rem_lo_bh};
	wire [3:0] rem4_rx_w = {rem3_rx,  rem_lo_bx};

	wire req1_k1 = !rem_hi4_r && (rem4_r_w == 4'd2);
	wire req1_k2 = !rem_hi4_r && (rem4_r_w == 4'd3);
	wire req1_k3 = !rem_hi4_r && (rem4_r_w == 4'd4);
	wire req1_k4 = !rem_hi4_r && (rem4_r_w == 4'd5);
	wire req2_k1 = !rem_hi4_r && (rem4_r_w == 4'd3);
	wire req2_k2 = !rem_hi4_r && (rem4_r_w == 4'd4);
	wire req2_k3 = !rem_hi4_r && (rem4_r_w == 4'd5);
	wire req2_k4 = !rem_hi4_r && (rem4_r_w == 4'd6);
	wire req3_k1 = !rem_hi4_r && (rem4_r_w == 4'd4);
	wire req3_k2 = !rem_hi4_r && (rem4_r_w == 4'd5);
	wire req3_k3 = !rem_hi4_r && (rem4_r_w == 4'd6);
	wire req3_k4 = !rem_hi4_r && (rem4_r_w == 4'd7);
	wire rge2_k1 = rem_hi4_r || (rem4_r_w >= 4'd3);
	wire rge2_k2 = rem_hi4_r || (rem4_r_w >= 4'd4);
	wire rge2_k3 = rem_hi4_r || (rem4_r_w >= 4'd5);
	wire rge2_k4 = rem_hi4_r || (rem4_r_w >= 4'd6);
	wire rge3_k1 = rem_hi4_r || (rem4_r_w >= 4'd4);
	wire rge3_k2 = rem_hi4_r || (rem4_r_w >= 4'd5);
	wire rge3_k3 = rem_hi4_r || (rem4_r_w >= 4'd6);
	wire rge3_k4 = rem_hi4_r || (rem4_r_w >= 4'd7);
	wire rge4_k1 = rem_hi4_r || (rem4_r_w >= 4'd5);
	wire rge4_k2 = rem_hi4_r || (rem4_r_w >= 4'd6);
	wire rge4_k3 = rem_hi4_r || (rem4_r_w >= 4'd7);
	wire rge4_k4 = rem_hi4_r || (rem4_r_w >= 4'd8);

	wire req1 = (r_n_oh_ng_c[0] & req1_k1) | (r_n_oh_ng_c[1] & req1_k2) | (r_n_oh_ng_c[2] & req1_k3) | (r_n_oh_ng_c[3] & req1_k4);
	wire req2 = (r_n_oh_ng_c[0] & req2_k1) | (r_n_oh_ng_c[1] & req2_k2) | (r_n_oh_ng_c[2] & req2_k3) | (r_n_oh_ng_c[3] & req2_k4);
	wire req3 = (r_n_oh_ng_c[0] & req3_k1) | (r_n_oh_ng_c[1] & req3_k2) | (r_n_oh_ng_c[2] & req3_k3) | (r_n_oh_ng_c[3] & req3_k4);
	wire rge2 = (r_n_oh_ng_c[0] & rge2_k1) | (r_n_oh_ng_c[1] & rge2_k2) | (r_n_oh_ng_c[2] & rge2_k3) | (r_n_oh_ng_c[3] & rge2_k4);
	wire rge3 = (r_n_oh_ng_c[0] & rge3_k1) | (r_n_oh_ng_c[1] & rge3_k2) | (r_n_oh_ng_c[2] & rge3_k3) | (r_n_oh_ng_c[3] & rge3_k4);
	wire rge4 = (r_n_oh_ng_c[0] & rge4_k1) | (r_n_oh_ng_c[1] & rge4_k2) | (r_n_oh_ng_c[2] & rge4_k3) | (r_n_oh_ng_c[3] & rge4_k4);

	wire req1_b = (r_n_oh_ng_d[0] & (!rem_hi4_rb && (rem4_rb_w == 4'd2))) | (r_n_oh_ng_d[1] & (!rem_hi4_rb && (rem4_rb_w == 4'd3))) | (r_n_oh_ng_d[2] & (!rem_hi4_rb && (rem4_rb_w == 4'd4))) | (r_n_oh_ng_d[3] & (!rem_hi4_rb && (rem4_rb_w == 4'd5)));
	wire req2_b = (r_n_oh_ng_d[0] & (!rem_hi4_rb && (rem4_rb_w == 4'd3))) | (r_n_oh_ng_d[1] & (!rem_hi4_rb && (rem4_rb_w == 4'd4))) | (r_n_oh_ng_d[2] & (!rem_hi4_rb && (rem4_rb_w == 4'd5))) | (r_n_oh_ng_d[3] & (!rem_hi4_rb && (rem4_rb_w == 4'd6)));
	wire req3_b = (r_n_oh_ng_d[0] & (!rem_hi4_rb && (rem4_rb_w == 4'd4))) | (r_n_oh_ng_d[1] & (!rem_hi4_rb && (rem4_rb_w == 4'd5))) | (r_n_oh_ng_d[2] & (!rem_hi4_rb && (rem4_rb_w == 4'd6))) | (r_n_oh_ng_d[3] & (!rem_hi4_rb && (rem4_rb_w == 4'd7)));
	wire rge2_b = (r_n_oh_ng_d[0] & (rem_hi4_rb || (rem4_rb_w >= 4'd3))) | (r_n_oh_ng_d[1] & (rem_hi4_rb || (rem4_rb_w >= 4'd4))) | (r_n_oh_ng_d[2] & (rem_hi4_rb || (rem4_rb_w >= 4'd5))) | (r_n_oh_ng_d[3] & (rem_hi4_rb || (rem4_rb_w >= 4'd6)));
	wire rge3_b = (r_n_oh_ng_d[0] & (rem_hi4_rb || (rem4_rb_w >= 4'd4))) | (r_n_oh_ng_d[1] & (rem_hi4_rb || (rem4_rb_w >= 4'd5))) | (r_n_oh_ng_d[2] & (rem_hi4_rb || (rem4_rb_w >= 4'd6))) | (r_n_oh_ng_d[3] & (rem_hi4_rb || (rem4_rb_w >= 4'd7)));
	wire rge4_b = (r_n_oh_ng_d[0] & (rem_hi4_rb || (rem4_rb_w >= 4'd5))) | (r_n_oh_ng_d[1] & (rem_hi4_rb || (rem4_rb_w >= 4'd6))) | (r_n_oh_ng_d[2] & (rem_hi4_rb || (rem4_rb_w >= 4'd7))) | (r_n_oh_ng_d[3] & (rem_hi4_rb || (rem4_rb_w >= 4'd8)));

	wire [2:0] room_l_next     = room_l_fast;
	wire [3:0] r_n_next_oh     = {
		ng_is4_a && rge4,
		(ng_is3_a && rge3) || (ng_is4_a && req3),
		(ng_is2_a && rge2) || ((ng_is3_a || ng_is4_a) && req2),
		ng_is1_a || req1
	};
	wire [3:0] r_n_next_oh_b   = {
		ng_is4_d && rge4_b,
		(ng_is3_d && rge3_b) || (ng_is4_d && req3_b),
		(ng_is2_d && rge2_b) || ((ng_is3_d || ng_is4_d) && req2_b),
		ng_is1_d || req1_b
	};
	wire [2:0] rn_ka_1, rn_ka_2, rn_ka_3, rn_ka_4;
	wire [2:0] rn_kb_1, rn_kb_2, rn_kb_3, rn_kb_4;
	wire [2:0] rn_kc_1, rn_kc_2, rn_kc_3, rn_kc_4;
	wire [3:0] rl_ea_k, rl_eb_k, rl_gc_k, rl_gd_k, x_c2_k;
	genvar grnk;
	generate
		for (grnk = 1; grnk <= 4; grnk = grnk + 1) begin : g_rn_k
			localparam integer GK0 = grnk - 1;
			localparam [3:0] T1 = grnk[3:0] + 4'd1;
			localparam [3:0] T2 = grnk[3:0] + 4'd2;
			localparam [3:0] T3 = grnk[3:0] + 4'd3;
			localparam [3:0] T4 = grnk[3:0] + 4'd4;

			wire rm1 = ng_k_r[0*4 + GK0];
			wire rm2 = ng_k_r[1*4 + GK0];
			wire rm3 = ng_k_r[2*4 + GK0];
			wire rm4 = ng_k_r[3*4 + GK0];

			wire k_is1_b = nmax_is1_rb || rm1;
			wire k_is2_b = !nmax_is1_rb && (nmax_is2_r[1] ? !rm1 : rm2);
			wire k_is3_b = !nmax_is1_rb && !nmax_is2_r[1] && rm3;
			wire k_is4_b = !nmax_is1_rb && !nmax_is2_r[1] && rm4;

			wire k_is1_c = nmax_is1_rc || rm1;
			wire k_is2_c = !nmax_is1_rc && (nmax_is2_r[2] ? !rm1 : rm2);
			wire k_is3_c = !nmax_is1_rc && !nmax_is2_r[2] && rm3;
			wire k_is4_c = !nmax_is1_rc && !nmax_is2_r[2] && rm4;

			wire k_is1_d = nmax_is1_rd || rm1;
			wire k_is2_d = !nmax_is1_rd && (nmax_is2_r[3] ? !rm1 : rm2);
			wire k_is3_d = !nmax_is1_rd && !nmax_is2_r[3] && rm3;
			wire k_is4_d = !nmax_is1_rd && !nmax_is2_r[3] && rm4;

			wire a_eq1 = !rem_hi4_rc && (rem4_rc_w == T1);
			wire a_eq3 = !rem_hi4_rc && (rem4_rc_w == T3);
			wire a_ge2 = rem_hi4_rc  || (rem4_rc_w >= T2);
			wire a_ge3 = rem_hi4_rc  || (rem4_rc_w >= T3);
			wire a_ge4 = rem_hi4_rc  || (rem4_rc_w >= T4);
			wire [2:0] ak = {k_is4_b & a_ge4, !k_is1_b & a_ge2 & !(k_is4_b & a_ge4), k_is1_b | a_eq1 | (k_is3_b & a_ge3) | (k_is4_b & a_eq3)};

			wire c_eq1 = !rem_hi4_rg && (rem4_rg_w == T1);
			wire c_eq3 = !rem_hi4_rg && (rem4_rg_w == T3);
			wire c_ge2 = rem_hi4_rg  || (rem4_rg_w >= T2);
			wire c_ge3 = rem_hi4_rg  || (rem4_rg_w >= T3);
			wire c_ge4 = rem_hi4_rg  || (rem4_rg_w >= T4);
			wire [2:0] ck = {k_is4_c & c_ge4, !k_is1_c & c_ge2 & !(k_is4_c & c_ge4), k_is1_c | c_eq1 | (k_is3_c & c_ge3) | (k_is4_c & c_eq3)};

			wire b_eq1 = !rem_hi4_rd && (rem4_rd_w == T1);
			wire b_eq3 = !rem_hi4_rd && (rem4_rd_w == T3);
			wire b_ge2 = rem_hi4_rd  || (rem4_rd_w >= T2);
			wire b_ge3 = rem_hi4_rd  || (rem4_rd_w >= T3);
			wire b_ge4 = rem_hi4_rd  || (rem4_rd_w >= T4);
			wire [2:0] bk = {k_is4_c & b_ge4, !k_is1_c & b_ge2 & !(k_is4_c & b_ge4), k_is1_c | b_eq1 | (k_is3_c & b_ge3) | (k_is4_c & b_eq3)};

			wire e_le1 = (rem4_re_w <= T1);
			wire e_le2 = (rem4_re_w <= T2);
			wire e_le3 = (rem4_re_w <= T3);
			wire e_le4 = (rem4_re_w <= T4);
			assign rl_ea_k[GK0] = (k_is1_b & e_le1) | (k_is2_b & e_le2) | (k_is3_b & e_le3) | (k_is4_b & e_le4);
			assign rl_eb_k[GK0] = (k_is1_c & e_le1) | (k_is2_c & e_le2) | (k_is3_c & e_le3) | (k_is4_c & e_le4);

			wire g_le1 = (rem4_rh_w <= T1);
			wire g_le2 = (rem4_rh_w <= T2);
			wire g_le3 = (rem4_rh_w <= T3);
			wire g_le4 = (rem4_rh_w <= T4);
			assign rl_gc_k[GK0] = (k_is1_b & g_le1) | (k_is2_b & g_le2) | (k_is3_b & g_le3) | (k_is4_b & g_le4);
			assign rl_gd_k[GK0] = (k_is1_c & g_le1) | (k_is2_c & g_le2) | (k_is3_c & g_le3) | (k_is4_c & g_le4);

			wire x_ge1 = rem_hi4_rx || (rem4_rx_w >= T1);
			wire x_ge2 = rem_hi4_rx || (rem4_rx_w >= T2);
			wire x_ge3 = rem_hi4_rx || (rem4_rx_w >= T3);
			wire x_ge4 = rem_hi4_rx || (rem4_rx_w >= T4);
			wire [1:0] m3 = 2'd3 - grnk[1:0];
			wire [1:0] m2 = 2'd2 - grnk[1:0];
			wire [1:0] m1 = 2'd1 - grnk[1:0];
			wire [1:0] m0 = 2'd0 - grnk[1:0];
			assign x_c2_k[GK0] =
				((x_lo_b == m3) & (k_is1_d | x_ge1)) |
				((x_lo_b == m2) & !k_is1_d & x_ge2) |
				((x_lo_b == m1) & (k_is3_d | k_is4_d) & x_ge3) |
				((x_lo_b == m0) & k_is4_d & x_ge4);

			if (grnk == 1) begin : g_rk1 assign rn_ka_1 = ak; assign rn_kc_1 = ck; assign rn_kb_1 = bk; end
			if (grnk == 2) begin : g_rk2 assign rn_ka_2 = ak; assign rn_kc_2 = ck; assign rn_kb_2 = bk; end
			if (grnk == 3) begin : g_rk3 assign rn_ka_3 = ak; assign rn_kc_3 = ck; assign rn_kb_3 = bk; end
			if (grnk == 4) begin : g_rk4 assign rn_ka_4 = ak; assign rn_kc_4 = ck; assign rn_kb_4 = bk; end
		end
	endgenerate
	wire [2:0] r_n_next   = ({3{r_n_oh_ng_c[0]}} & rn_ka_1) | ({3{r_n_oh_ng_c[1]}} & rn_ka_2) | ({3{r_n_oh_ng_c[2]}} & rn_ka_3) | ({3{r_n_oh_ng_c[3]}} & rn_ka_4);
	wire [2:0] r_n_next_c = ({3{r_n_oh_ng_f[0]}} & rn_kc_1) | ({3{r_n_oh_ng_f[1]}} & rn_kc_2) | ({3{r_n_oh_ng_f[2]}} & rn_kc_3) | ({3{r_n_oh_ng_f[3]}} & rn_kc_4);
	wire [2:0] r_n_next_b = ({3{r_n_oh_ng_d[0]}} & rn_kb_1) | ({3{r_n_oh_ng_d[1]}} & rn_kb_2) | ({3{r_n_oh_ng_d[2]}} & rn_kb_3) | ({3{r_n_oh_ng_d[3]}} & rn_kb_4);
	wire r_last_grp_nx_a = !rem_hi4_rc && (|(r_n_oh_ng_b & rl_ea_k));
	wire r_last_grp_nx_b = !rem_hi4_rc && (|(r_n_oh_ng_f & rl_eb_k));
	wire r_last_grp_nx_c = !rem_hi4_rh && (|(r_n_oh_ng_b & rl_gc_k));
	wire r_last_grp_nx_d = !rem_hi4_rh && (|(r_n_oh_ng_f & rl_gd_k));
	wire r_last_grp_next = r_last_grp_nx_a;

	wire [5:0] m1_init_w   = line_px_m1_r & ~px_in_line_r;
	wire [15:0] ng_init_k_w, ng_next_k_w;
	wire x2_nx0 = x_lo_b[0] ^ (r_n_oh_ng3[0] | r_n_oh_ng3[2]);
	wire x2_nx1 = (x_lo_b[1] ^ r_n_oh_ng3[1]) ^ ((r_n_oh_ng3[0] & x_lo_b[0]) | (r_n_oh_ng3[2] & ~x_lo_b[0]));
	wire [3:0] x2_nx_oh = {x2_nx1 & x2_nx0, x2_nx1 & ~x2_nx0, ~x2_nx1 & x2_nx0, ~x2_nx1 & ~x2_nx0};
	wire x_c2_next_w = |(r_n_oh_ng_e & x_c2_k);

	genvar gng_k, gng_j;
	generate
		wire [3:0] x_init_lo_oh_w;
		for (gng_k = 1; gng_k <= 4; gng_k = gng_k + 1) begin : g_ng_i
			wire [2:0] ia3 = m1_init_w[2:0];
			wire ige8 = |m1_init_w[5:3];
			wire ilp  = line_px_m1_r[1];
			wire ialt = (gng_k == 1) ? (~|ia3) :
			            (gng_k == 2) ? (~ia3[2] & ~ia3[1]) :
			            (gng_k == 3) ? (~ia3[2] & ~(ia3[1] & ia3[0])) : (~ia3[2]);
			wire irl4, irl3, irl2, irl1;
			if (gng_k == 1) begin : g_irl1
				assign irl4 = ige8 | ia3[2] | (ialt & ilp);
				assign irl3 = ~ige8 & (~ia3[2] & ia3[1] & ia3[0]);
				assign irl2 = ~ige8 & ((~ia3[2] & ia3[1] & ~ia3[0]) | (ialt & ~ilp));
				assign irl1 = ~ige8 & (~ia3[2] & ~ia3[1] & ia3[0]);
			end else if (gng_k == 2) begin : g_irl2
				assign irl4 = ige8 | (ia3[2] & (ia3[1] | ia3[0])) | (ialt & ilp);
				assign irl3 = ~ige8 & (ia3[2] & ~ia3[1] & ~ia3[0]);
				assign irl2 = ~ige8 & ((~ia3[2] & ia3[1] & ia3[0]) | (ialt & ~ilp));
				assign irl1 = ~ige8 & (~ia3[2] & ia3[1] & ~ia3[0]);
			end else if (gng_k == 3) begin : g_irl3
				assign irl4 = ige8 | (ia3[2] & ia3[1]) | (ialt & ilp);
				assign irl3 = ~ige8 & (ia3[2] & ~ia3[1] & ia3[0]);
				assign irl2 = ~ige8 & ((ia3[2] & ~ia3[1] & ~ia3[0]) | (ialt & ~ilp));
				assign irl1 = ~ige8 & (~ia3[2] & ia3[1] & ia3[0]);
			end else begin : g_irl4
				assign irl4 = ige8 | (&ia3) | (ialt & ilp);
				assign irl3 = ~ige8 & (ia3[2] & ia3[1] & ~ia3[0]);
				assign irl2 = ~ige8 & ((ia3[2] & ~ia3[1] & ia3[0]) | (ialt & ~ilp));
				assign irl1 = ~ige8 & (ia3[2] & ~ia3[1] & ~ia3[0]);
			end
			wire irt4 = (gng_k == 4) ? x_init_lo_oh_w[0] : (gng_k == 3) ? x_init_lo_oh_w[1] : (gng_k == 2) ? x_init_lo_oh_w[2] : x_init_lo_oh_w[3];
			wire irt3 = (gng_k == 4) ? x_init_lo_oh_w[1] : (gng_k == 3) ? x_init_lo_oh_w[2] : (gng_k == 2) ? x_init_lo_oh_w[3] : x_init_lo_oh_w[0];
			wire irt2 = (gng_k == 4) ? x_init_lo_oh_w[2] : (gng_k == 3) ? x_init_lo_oh_w[3] : (gng_k == 2) ? x_init_lo_oh_w[0] : x_init_lo_oh_w[1];
			wire irt1 = (gng_k == 4) ? x_init_lo_oh_w[3] : (gng_k == 3) ? x_init_lo_oh_w[0] : (gng_k == 2) ? x_init_lo_oh_w[1] : x_init_lo_oh_w[2];
			wire ti_k = (gng_k <= 2) ? tiled_rep[6] : tiled_rep[7];
			assign ng_init_k_w[0*4 + gng_k - 1] = ti_k ? irt1 : irl1;
			assign ng_init_k_w[1*4 + gng_k - 1] = ti_k ? irt2 : irl2;
			assign ng_init_k_w[2*4 + gng_k - 1] = ti_k ? irt3 : irl3;
			assign ng_init_k_w[3*4 + gng_k - 1] = ti_k ? irt4 : irl4;

			wire nrt4 = (gng_k == 4) ? x2_nx_oh[0] : (gng_k == 3) ? x2_nx_oh[1] : (gng_k == 2) ? x2_nx_oh[2] : x2_nx_oh[3];
			wire nrt3 = (gng_k == 4) ? x2_nx_oh[1] : (gng_k == 3) ? x2_nx_oh[2] : (gng_k == 2) ? x2_nx_oh[3] : x2_nx_oh[0];
			wire nrt2 = (gng_k == 4) ? x2_nx_oh[2] : (gng_k == 3) ? x2_nx_oh[3] : (gng_k == 2) ? x2_nx_oh[0] : x2_nx_oh[1];
			wire nrt1 = (gng_k == 4) ? x2_nx_oh[3] : (gng_k == 3) ? x2_nx_oh[0] : (gng_k == 2) ? x2_nx_oh[1] : x2_nx_oh[2];

			wire rlw4 = lpm1_ge7_r | (lpm1_eq3_r & (gng_k == 4));
			wire rlw3 = lpm1_eq3_r & (gng_k == 1);
			wire rlw2 = (lpm1_eq3_r & (gng_k == 2)) | (!lpm1_ge7_r & !lpm1_eq3_r & (gng_k != 1));
			wire rlw1 = (lpm1_eq3_r & (gng_k == 3)) | (!lpm1_ge7_r & !lpm1_eq3_r & (gng_k == 1));

			wire [3:0] rl_sel_j1, rl_sel_j2, rl_sel_j3, rl_sel_j4;
			for (gng_j = 1; gng_j <= 4; gng_j = gng_j + 1) begin : g_nx_j
				localparam [3:0] S_SUM = gng_j[3:0] + gng_k[3:0];
				localparam [3:0] S_P1  = S_SUM + 4'd1;
				localparam [3:0] S_P2  = S_SUM + 4'd2;
				localparam [3:0] S_P3  = S_SUM + 4'd3;
				wire [5:0] mj_src  = (gng_j <= 2) ? m1_in_line_a : m1_in_line_b;
				wire       mj_ge8  = (gng_j <= 2) ? m1_ge8_r     : m1_ge8_rb;
				wire       mj_lp   = (gng_j == 1) ? line_px_m1_r[1] :
				                     (gng_j == 2) ? line_px_m1_1c   :
				                     (gng_j == 3) ? line_px_m1_1b   : line_px_m1_1d;
				wire       mj_hi16 = |mj_src[5:4];
				wire       is_wrp  = !mj_ge8 && (mj_src[2:0] < gng_j[2:0]);
				wire       is_inw  = !mj_ge8 && (mj_src[2:0] >= gng_j[2:0]) && (S_SUM[3] ? 1'b1 : (mj_src[2:0] < S_SUM[2:0]));
				wire       is_s0   = !mj_hi16 && (mj_src[3:0] == S_SUM);
				wire       is_s1   = !mj_hi16 && (mj_src[3:0] == S_P1);
				wire       is_s2   = !mj_hi16 && (mj_src[3:0] == S_P2);
				wire       is_ge3  =  mj_hi16 || (mj_src[3:0] >= S_P3);
				wire [3:0] rl_jkv  = {
					(is_wrp & rlw4) | is_ge3 | (is_inw & mj_lp),
					(is_wrp & rlw3) | is_s2,
					(is_wrp & rlw2) | is_s1  | (is_inw & !mj_lp),
					(is_wrp & rlw1) | is_s0
				};
				if (gng_j == 1) begin : g_rj1 assign rl_sel_j1 = rl_jkv; end
				if (gng_j == 2) begin : g_rj2 assign rl_sel_j2 = rl_jkv; end
				if (gng_j == 3) begin : g_rj3 assign rl_sel_j3 = rl_jkv; end
				if (gng_j == 4) begin : g_rj4 assign rl_sel_j4 = rl_jkv; end
			end
			wire       t_nk       = tiled_rep[7 + gng_k];
			wire [3:0] rnoh_g2    = (gng_k <= 2) ? r_n_oh_ng2_l : r_n_oh_ng2_h;
			wire [3:0] rnoh_lin_k = {4{!t_nk}} & rnoh_g2;
			wire [3:0] rm_mux_k =
				({4{t_nk}}          & {nrt4, nrt3, nrt2, nrt1}) |
				({4{rnoh_lin_k[0]}} & rl_sel_j1) | ({4{rnoh_lin_k[1]}} & rl_sel_j2) |
				({4{rnoh_lin_k[2]}} & rl_sel_j3) | ({4{rnoh_lin_k[3]}} & rl_sel_j4);
			assign ng_next_k_w[0*4 + gng_k - 1] = rm_mux_k[0];
			assign ng_next_k_w[1*4 + gng_k - 1] = rm_mux_k[1];
			assign ng_next_k_w[2*4 + gng_k - 1] = rm_mux_k[2];
			assign ng_next_k_w[3*4 + gng_k - 1] = rm_mux_k[3];
		end
	endgenerate
	wire [2:0] room_l_init = (|m1_init_w[5:2]) ? 3'd4 :
		((m1_init_w[1:0] == 2'd3) ? 3'd4 : (m1_init_w[1:0] == 2'd2) ? 3'd3 : (m1_init_w[1:0] == 2'd1) ? 3'd2 : 3'd1);
	wire [2:0] room_t_init = sub4_2b(x[1:0]);
	wire [2:0] rm_init = tiled_rep[4] ? room_t_init :
`ifndef MUT_RSV_SPLIT
		room_l_init;
`else
		3'd4;
`endif
	wire [2:0] n_geom_init = nmax_is1_r ? 3'd1 : (nmax_is2_r[0] ? ((rm_init == 3'd1) ? 3'd1 : 3'd2) : rm_init);
	wire       rm_l_ge4_i  = |m1_init_w[5:2];
	wire [3:0] rm_l_oh_i   = {rm_l_ge4_i || (&m1_init_w[1:0]), !rm_l_ge4_i && (m1_init_w[1:0] == 2'd2), !rm_l_ge4_i && (m1_init_w[1:0] == 2'd1), !rm_l_ge4_i && (m1_init_w[1:0] == 2'd0)};
	wire [3:0] rm_t_oh_i   = {(x[1:0] == 2'd0), (x[1:0] == 2'd1), (x[1:0] == 2'd2), (x[1:0] == 2'd3)};
	wire [3:0] rm_oh_i     = tiled_rep[4] ? rm_t_oh_i : rm_l_oh_i;
	wire [3:0] n_geom_init_oh_w = {
		!nmax_is1_r && !nmax_is2_r[0] && rm_oh_i[3],
		!nmax_is1_r && !nmax_is2_r[0] && rm_oh_i[2],
		!nmax_is1_r && (nmax_is2_r[0] ? !rm_oh_i[0] : rm_oh_i[1]),
		nmax_is1_r || rm_oh_i[0]
	};
	reg [LBITS-1:0] a1_sh;	/* only the group's bytes: the average's other pixels are 0 */
	integer i;

	always @(*) begin
		for (i = 0; i < LB; i = i + 1)
			a1_sh[8 * i +: 8] = a1_be[i] ? a1_shf[8 * i +: 8] : 8'd0;
	end

	wire idle_a = !active && !setup_v && !setup_v2 && !setup_v3;
	wire idle_b = !rq_valid && !p_v && !p0_v && !p1_v;
	wire idle_c = !p2_v && !a_v && !a1_v && !a_pend;
	wire idle_now = idle_a && idle_b && idle_c;
	assign idle = idle_now && !b_v && !wr_valid;

	wire [6:0] p1_end_w;
	wire p1_end_co_unused;
	am_add #(.W(7)) a_p1_end (.a({{(7-LS){1'b0}}, p1_off_rep[0 +: LS]}), .b({2'd0, p1_nb_lo}), .ci(1'b0), .s(p1_end_w), .co(p1_end_co_unused));

	/* Non-reset datapath registers (64 sl + 96 x slices, zero stop/rst_n FO). */
	localparam integer PW_BSZ  = 8;
	localparam integer P1S_SZ  = 12;
	localparam integer B_BSZ   = LBITS / 32;
	localparam integer APX_W64 = (128 * APX_COPIES) / 64;
	localparam integer AON_W96 = (AON_COPIES * 32) / 128;
	localparam integer P2L_B0  = LA_W / 5;
	localparam integer P2L_B4  = LA_W - 4 * P2L_B0;
	localparam integer AL_W0   = (6 * LA_W <= 162) ? 3 : ((6 * LA_W + 53) / 54);
	localparam integer AL_W1   = (6 * LA_W <= 165) ? 5 : ((6 * LA_W + 32) / 33);
	genvar gsl, gx, gds_r;
	generate
		for (gsl = 0; gsl < 64; gsl = gsl + 1) begin : g_dp_sl
			always @(posedge clk) begin
				if (p0_en_sl[gsl])
					p0_u[gsl*10 +: 10] <= p0_u_in[gsl*10 +: 10];
			end
			if (gsl >= 6 && gsl < 14) begin : g_p0o_lo
				always @(posedge clk) begin
					if (p0_en_sl[gsl]) p0_off_rep[(gsl-6)*LS +: 3] <= p_off_rep[(gsl-6)*LS +: 3];
				end
			end else if (gsl >= 14 && gsl < 22) begin : g_p0o_hi
				always @(posedge clk) begin
					if (p0_en_sl[gsl]) p0_off_rep[(gsl-14)*LS+3 +: LS-3] <= p_off_rep[(gsl-14)*LS+3 +: LS-3];
				end
			end
			if (gsl == 24) begin : g_p0psl always @(posedge clk) begin if (p0_en_sl[gsl]) p0_psl <= p_psl_r; end end
			if (gsl == 25) begin : g_p0f0  always @(posedge clk) begin if (p0_en_sl[gsl]) p0_fmt0 <= p_fmt_r; end end
			if (gsl == 26) begin : g_p0f1  always @(posedge clk) begin if (p0_en_sl[gsl]) p0_fmt1 <= p_fmt_r; end end
			if (gsl == 27) begin : g_p0s0l always @(posedge clk) begin if (p0_en_sl[gsl]) p0_is_s0_rep[3:0] <= {4{p_is_s0}}; end end
			if (gsl == 28) begin : g_p0s0h always @(posedge clk) begin if (p0_en_sl[gsl]) p0_is_s0_rep[7:4] <= {4{p_is_s0}}; end end

			if (gsl < 16) begin : g_lo16
				always @(posedge clk) begin
					if (p1_en_sl[gsl])
						p1_csa_s[gsl*P1S_SZ +: P1S_SZ] <= avg_csa_s[gsl*P1S_SZ +: P1S_SZ];
					if (p2_en_sl[gsl])
						p2_c4_s[gsl] <= avg_s2a_c4_s[gsl];
				end
			end else if (gsl < 32) begin : g_hi16
				always @(posedge clk) begin
					if (p1_en_sl[gsl])
						p1_csa_c[(gsl-16)*P1S_SZ +: P1S_SZ] <= avg_csa_c[(gsl-16)*P1S_SZ +: P1S_SZ];
				end
			end else begin : g_s0_sl
				always @(posedge clk) begin
					if (p0_en_sl[gsl])
						p0_s0[(gsl-32)*4 +: 4] <= s0_val[(gsl-32)*4 +: 4];
					if (p1_en_sl[gsl])
						p1_s0[(gsl-32)*4 +: 4] <= p0_s0[(gsl-32)*4 +: 4];
					if (p2_en_sl[gsl])
						p2_s0[(gsl-32)*4 +: 4] <= ds_en_p2[gsl-32] ? ds_fin_128[(gsl-32)*4 +: 4] : p1_s0[(gsl-32)*4 +: 4];
				end
			end
			if (gsl >= 32 && gsl < 36) begin : g_pl_lo
				localparam integer LI = gsl - 32;
				always @(posedge clk) begin
					if (p1_en_sl[gsl]) p1_line[LI*P2L_B0 +: P2L_B0] <= p0_line[LI*P2L_B0 +: P2L_B0];
					if (p2_en_sl[gsl]) p2_line[LI*P2L_B0 +: P2L_B0] <= p1_line[LI*P2L_B0 +: P2L_B0];
				end
			end else if (gsl == 36) begin : g_pl_hi
				always @(posedge clk) begin
					if (p1_en_sl[gsl]) p1_line[4*P2L_B0 +: P2L_B4] <= p0_line[4*P2L_B0 +: P2L_B4];
					if (p2_en_sl[gsl]) p2_line[4*P2L_B0 +: P2L_B4] <= p1_line[4*P2L_B0 +: P2L_B4];
				end
			end
			if (gsl >= 37 && gsl < 53) begin : g_poff_sl
				localparam integer OI = gsl - 37;
				always @(posedge clk) begin
					if (p1_en_sl[gsl]) p1_off_rep[OI*LS +: LS] <= p0_off_rep[(OI / 2)*LS +: LS];
					if (p2_en_sl[gsl]) begin
						p2_off_rep[OI*LS +: LS]   <= p1_off_rep[OI*LS +: LS];
						p2_is_s0_rep[OI*4 +: 4]   <= {4{p1_is_s0_rep[OI / 2]}};
					end
				end
			end
			if (gsl >= 54 && gsl < 61) begin : g_p2end_sl
				integer gpe;
				always @(posedge clk) begin
					if (p2_en_sl[gsl]) begin
						for (gpe = 0; gpe < 4; gpe = gpe + 1)
							p2_end_rep[(gsl - 54)*4 + gpe] <= p1_end_w[((gsl - 54)*4 + gpe) % 7];
					end
				end
			end
			if (gsl == 33) begin : g_pnb_hi_sl
				always @(posedge clk) begin
					if (p1_en_sl[gsl]) p1_nb_hi <= p0_nb_hi;
					if (p2_en_sl[gsl]) p2_nb_hi <= p1_nb_hi;
				end
			end
			if (gsl == 53) begin : g_pnb_sl
				always @(posedge clk) begin
					if (p1_en_sl[gsl]) p1_nb_lo <= p0_nb_lo;
					if (p2_en_sl[gsl]) p2_nb_lo <= p1_nb_lo;
				end
			end
			if (gsl == 54) begin : g_pfm_sl
				always @(posedge clk) begin
					if (p1_en_sl[gsl]) begin
						p1_psl  <= p0_psl;
						p1_fmt0 <= p0_fmt0;
						p1_fmt1 <= p0_fmt1;
					end
				end
			end
			if (gsl == 55) begin : g_ps0_sl
				always @(posedge clk) begin
					if (p1_en_sl[gsl]) p1_is_s0_rep <= p0_is_s0_rep;
				end
			end
			if (gsl >= 54 && gsl < 64) begin : g_pmf_sl
				always @(posedge clk) begin
					if (p2_en_sl[gsl]) begin
						if (gsl == 54) p2_mf0p0[3:0]  <= {4{p1_fmt0 == 3'd0 && p1_psl[1:0] == 2'd0}};
						if (gsl == 55) p2_mf0p0[11:8] <= {4{p1_fmt1 == 3'd0 && p1_psl[1:0] == 2'd0}};
						if (gsl == 56) p2_mf0p1[3:0]  <= {4{p1_fmt0 == 3'd0 && p1_psl[1:0] == 2'd1}};
						if (gsl == 57) p2_mf0p1[11:8] <= {4{p1_fmt1 == 3'd0 && p1_psl[1:0] == 2'd1}};
						if (gsl == 58) p2_mf0p2[3:0]  <= {4{p1_fmt0 == 3'd0 && (p1_psl[1:0] == 2'd2 || p1_psl[1:0] == 2'd3)}};
						if (gsl == 59) p2_mf0p2[11:8] <= {4{p1_fmt1 == 3'd0 && (p1_psl[1:0] == 2'd2 || p1_psl[1:0] == 2'd3)}};
						if (gsl == 60) p2_mf1[3:0]    <= {4{p1_fmt0 == 3'd1}};
						if (gsl == 61) p2_mf1[11:8]   <= {4{p1_fmt1 == 3'd1}};
						if (gsl == 62) p2_mf6[3:0]    <= {4{p1_fmt0 == 3'd6}};
						if (gsl == 63) p2_mf6[11:8]   <= {4{p1_fmt1 == 3'd6}};
					end
				end
			end
			if (gsl == 34 || gsl == 35 || gsl == 36 || gsl == 53) begin : g_pmf7_sl
				always @(posedge clk) begin
					if (p2_en_sl[gsl]) begin
						if (gsl == 34) p2_mf7[3:0]   <= {4{p1_fmt0 == 3'd7}};
						if (gsl == 35) p2_mf7[7:4]   <= {4{p1_fmt0 == 3'd7}};
						if (gsl == 36) p2_mf7[11:8]  <= {4{p1_fmt1 == 3'd7}};
						if (gsl == 53) p2_mf7[15:12] <= {4{p1_fmt1 == 3'd7}};
					end
				end
			end
			if (gsl < 32) begin : g_32_sl
				localparam integer B_LO   = (B_BSZ > 8) ? 8 : B_BSZ;
				localparam integer B_LO_A = (B_BSZ > 8) ? 6 : B_BSZ;
				always @(posedge clk) begin
					if (p2_en_sl[gsl]) begin
						p2_sum_lo[gsl*2 +: 2] <= avg_s2a_sum_lo[gsl*2 +: 2];
						if (gsl >= 26)
							p2_hi0[gsl*4 +: 4] <= avg_s2a_hi0[gsl*4 +: 4];
					end
					if (a1_en_sl[gsl])
						a1_shf[gsl*B_BSZ +: B_LO_A] <= a_shf[gsl*B_BSZ +: B_LO_A];
					if (wr_take_sl[gsl])
						wr_data[gsl*B_BSZ +: B_LO] <= b_d[gsl*B_BSZ +: B_LO];
					if (a1_take_sl[gsl])
						b_d[gsl*B_BSZ +: B_LO] <= a1_same_h_q[32 + gsl] ?
							(b_d[gsl*B_BSZ +: B_LO] | a1_sh[gsl*B_BSZ +: B_LO]) :
							a1_sh[gsl*B_BSZ +: B_LO];
				end
				if (gsl < LB) begin : g_be_lo32
					always @(posedge clk) begin
						if (a1_en_sl[gsl])
							a1_be[gsl] <= a_be[gsl];
					end
					always @(posedge clk or negedge rst_n) begin
						if (!rst_n) begin
							b_be[gsl]  <= 1'b0;
							wr_be[gsl] <= 1'b0;
						end else begin
							if (a1_take_sl[gsl])
								b_be[gsl] <= a1_same_h_q[gsl / 4] ? (b_be[gsl] | a1_be[gsl]) : a1_be[gsl];
							if (wr_take_sl[gsl])
								wr_be[gsl] <= b_be[gsl];
						end
					end
				end
			end else begin : g_32_63_sl
				if (gsl < 44) begin : g_a1b_lo_sl
					localparam integer AI = gsl - 32;
					always @(posedge clk or negedge rst_n) begin
						if (!rst_n) begin
							a1_line_rep[AI*LA_W +: 10] <= 10'd0;
							b_line_rep[AI*LA_W +: 10]  <= 10'd0;
						end else begin
							if (a1_en_sl[gsl])   a1_line_rep[AI*LA_W +: 10] <= a_line_rep[(AI % 12)*LA_W +: 10];
							if (a1_take_sl[gsl]) b_line_rep[AI*LA_W +: 10]  <= a1_line_rep[AI*LA_W +: 10];
						end
					end
				end else if (gsl >= 48 && gsl < 60) begin : g_a1b_hi_sl
					localparam integer AI = gsl - 48;
					always @(posedge clk or negedge rst_n) begin
						if (!rst_n) begin
							a1_line_rep[AI*LA_W + 10 +: 10] <= 10'd0;
							b_line_rep[AI*LA_W + 10 +: 10]  <= 10'd0;
						end else begin
							if (a1_en_sl[gsl])   a1_line_rep[AI*LA_W + 10 +: 10] <= a_line_rep[(AI % 12)*LA_W + 10 +: 10];
							if (a1_take_sl[gsl]) b_line_rep[AI*LA_W + 10 +: 10]  <= a1_line_rep[AI*LA_W + 10 +: 10];
						end
					end
				end
			end
			if (LB > 32 && gsl >= 32 && gsl < LB) begin : g_be_hi64
				always @(posedge clk) begin
					if (a1_en_sl[gsl])
						a1_be[gsl] <= a_be[gsl];
				end
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						b_be[gsl]  <= 1'b0;
						wr_be[gsl] <= 1'b0;
					end else begin
						if (a1_take_sl[gsl]) b_be[gsl] <= a1_same_h_q[gsl / 4] ? (b_be[gsl] | a1_be[gsl]) : a1_be[gsl];
						if (wr_take_sl[gsl]) wr_be[gsl] <= b_be[gsl];
					end
				end
			end
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					a1_same_h_q[gsl] <= 1'b0;
				else if (a1_en_sl[gsl])
					a1_same_h_q[gsl] <= a1_take_sl[gsl] ? eq_a_a1_c[gsl % 12] : (b_v_sl[gsl] && eq_a_b_c[gsl % 12]);
			end
			always @(posedge clk) begin
				if (a_en_p2_sl[gsl])
					a_px_rep[gsl*APX_W64 +: APX_W64] <= p2_is_s0_rep[gsl] ?
						p2_s0[(gsl % (128 / APX_W64))*APX_W64 +: APX_W64] :
						avg[(gsl % (128 / APX_W64))*APX_W64 +: APX_W64];
				else if (a_en_f_sl[gsl])
					a_px_rep[gsl*APX_W64 +: APX_W64] <=
						favg[(gsl % (128 / APX_W64))*APX_W64 +: APX_W64];
				if (p_free_sl[gsl])
					p_win[gsl*PW_BSZ +: PW_BSZ] <= win_512_eff[gsl*PW_BSZ +: PW_BSZ];
				if (buf0_wr_sl[gsl])
					buf0[gsl*BUF_HSZ +: BUF_HSZ] <= lq_data[gsl*BUF_HSZ +: BUF_HSZ];
				if (buf1_wr_sl[gsl])
					buf1[gsl*BUF_HSZ +: BUF_HSZ] <= lq_data[gsl*BUF_HSZ +: BUF_HSZ];
			end
			if (gsl < 54) begin : g_aline_sl
				integer gab;
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						for (gab = 0; gab < AL_W0; gab = gab + 1)
							if ((gsl * AL_W0 + gab) < (6 * LA_W))
								a_line_rep[gsl*AL_W0 + gab] <= 1'b0;
					end else if (a_en_p2_sl[gsl]) begin
						for (gab = 0; gab < AL_W0; gab = gab + 1)
							if ((gsl * AL_W0 + gab) < (6 * LA_W))
								a_line_rep[gsl*AL_W0 + gab] <= p2_line[(gsl * AL_W0 + gab) % LA_W];
					end else if (a_en_f_sl[gsl]) begin
						for (gab = 0; gab < AL_W0; gab = gab + 1)
							if ((gsl * AL_W0 + gab) < (6 * LA_W))
								a_line_rep[gsl*AL_W0 + gab] <= p_line[(gsl * AL_W0 + gab) % LA_W];
					end
				end
			end else if (gsl == 54) begin : g_aoff_lo
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n)          a_off[2:0] <= 3'd0;
					else if (a_en_p2_sl[gsl]) a_off[2:0] <= p2_off_rep[2:0];
					else if (a_en_f_sl[gsl])  a_off[2:0] <= p_off_rep[2:0];
				end
			end else if (gsl == 55) begin : g_aoff_hi
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n)          a_off[LS-1:3] <= {(LS-3){1'b0}};
					else if (a_en_p2_sl[gsl]) a_off[LS-1:3] <= p2_off_rep[LS-1:3];
					else if (a_en_f_sl[gsl])  a_off[LS-1:3] <= p_off_rep[LS-1:3];
				end
			end
			if (gsl >= 32 && gsl < 60) begin : g_aend_sl
				integer gae;
				always @(posedge clk) begin
					if (a_en_p2_sl[gsl]) begin
						for (gae = 0; gae < 4; gae = gae + 1)
							a_end_rep[(gsl - 32)*4 + gae] <= p2_end_rep[(((gsl - 32)*4 + gae) / 28)*7 + (((gsl - 32)*4 + gae) % 7)];
					end else if (a_en_f_sl[gsl]) begin
						for (gae = 0; gae < 4; gae = gae + 1)
							a_end_rep[(gsl - 32)*4 + gae] <= fv_end_rep[(((gsl - 32)*4 + gae) / 56)*7 + (((gsl - 32)*4 + gae) % 7)];
					end
				end
			end
		end
		always @(posedge clk) begin
			if (p0_en_sl[64]) p0_line[4*P2L_B0 +: P2L_B4] <= p_line[4*P2L_B0 +: P2L_B4];
			if (p0_en_sl[65]) p0_line[0*P2L_B0 +: P2L_B0] <= p_line[0*P2L_B0 +: P2L_B0];
			if (p0_en_sl[66]) p0_line[1*P2L_B0 +: P2L_B0] <= p_line[1*P2L_B0 +: P2L_B0];
			if (p0_en_sl[67]) p0_line[2*P2L_B0 +: P2L_B0] <= p_line[2*P2L_B0 +: P2L_B0];
			if (p0_en_sl[68]) p0_line[3*P2L_B0 +: P2L_B0] <= p_line[3*P2L_B0 +: P2L_B0];
			if (p0_en_sl[69]) p0_nb_lo <= p_nb_lo;
			if (p0_en_sl[70]) p0_nb_hi <= p_nb_hi;
		end
		/* DS Resolve P0/P1 datapath registers using dedicated ds_p0_en/ds_p1_en (<= 12 FFs/leaf) */
		for (gds_r = 0; gds_r < 43; gds_r = gds_r + 1) begin : g_ds_dk_sl
			localparam integer DSW = (gds_r == 42) ? 8 : 12;
			always @(posedge clk) begin
				if (ds_p0_en[gds_r])
					p0_ds_d[gds_r*12 +: DSW] <= ds_p0_d_in[gds_r*12 +: DSW];
				if (ds_p0_en[43 + gds_r])
					p0_ds_k[gds_r*12 +: DSW] <= ds_p0_k_in[gds_r*12 +: DSW];
				if (ds_p1_en[gds_r])
					p1_ds_d[gds_r*12 +: DSW] <= p0_ds_d[gds_r*12 +: DSW];
			end
		end
		for (gds_r = 0; gds_r < 12; gds_r = gds_r + 1) begin : g_ds_w_sl
			always @(posedge clk) begin
				if (ds_p1_en[43 + gds_r])
					p1_ds_w[gds_r*8 +: 8] <= ds_p1_w_in[gds_r*8 +: 8];
			end
		end
		for (gds_r = 0; gds_r < 11; gds_r = gds_r + 1) begin : g_ds_s0_sl
			localparam integer SW = (gds_r == 10) ? 8 : 12;
			always @(posedge clk) begin
				if (ds_p0_en[86 + gds_r])
					p0_ds_s[gds_r*12 +: SW] <= ds_p0_s_in[gds_r*12 +: SW];
			end
		end
		for (gds_r = 0; gds_r < 4; gds_r = gds_r + 1) begin : g_ds_s1_sl
			always @(posedge clk) begin
				if (ds_p1_en[55 + gds_r])
					p1_ds_s01[gds_r*8 +: 8] <= ds_p1_s01_in[gds_r*8 +: 8];
				if (ds_p1_en[59 + gds_r])
					p1_ds_s23[gds_r*8 +: 8] <= ds_p1_s23_in[gds_r*8 +: 8];
			end
		end
		for (gx = 0; gx < 96; gx = gx + 1) begin : g_dp_x
			if (gx < 64) begin : g_sh_on_x
				localparam integer SH_RPT = (2 * LB) / 64;
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						a_off_sh_rep[gx*SH_RPT*LS +: SH_RPT*LS] <= {(SH_RPT*LS){1'b0}};
					end else if (a_en_p2_x[gx]) begin
						a_off_sh_rep[gx*SH_RPT*LS +: SH_RPT*LS] <= {SH_RPT{p2_off_rep[(gx / 4)*LS +: LS]}};
					end else if (a_en_f_x[gx]) begin
						a_off_sh_rep[gx*SH_RPT*LS +: SH_RPT*LS] <= {SH_RPT{p_off_rep[(gx / 8)*LS +: LS]}};
					end
				end
			end else begin : g_be_on_x
				localparam integer LI      = gx - 64;
				localparam integer OB_RPT  = LB / 32;
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						a_off_be_rep[LI*OB_RPT*LS +: OB_RPT*LS] <= {(OB_RPT*LS){1'b0}};
					end else if (a_en_p2_x[gx]) begin
						a_off_be_rep[LI*OB_RPT*LS +: OB_RPT*LS] <= {OB_RPT{p2_off_rep[(LI / 2)*LS +: LS]}};
					end else if (a_en_f_x[gx]) begin
						a_off_be_rep[LI*OB_RPT*LS +: OB_RPT*LS] <= {OB_RPT{p_off_rep[(LI / 4)*LS +: LS]}};
					end
				end
				if (B_BSZ > 8) begin : g_bd_hi_x
					always @(posedge clk) begin
						if (a1_en_x[gx])
							a1_shf[LI*B_BSZ + 6 +: (B_BSZ - 6)] <= a_shf[LI*B_BSZ + 6 +: (B_BSZ - 6)];
						if (wr_take_x[gx])
							wr_data[LI*B_BSZ + 8 +: (B_BSZ - 8)] <= b_d[LI*B_BSZ + 8 +: (B_BSZ - 8)];
						if (a1_take_x[gx])
							b_d[LI*B_BSZ + 8 +: (B_BSZ - 8)] <= a1_same_h_q[32 + LI] ?
								(b_d[LI*B_BSZ + 8 +: (B_BSZ - 8)] | a1_sh[LI*B_BSZ + 8 +: (B_BSZ - 8)]) :
								a1_sh[LI*B_BSZ + 8 +: (B_BSZ - 8)];
					end
				end
			end
		end
	endgenerate

	/* Sliced setup & pipeline control register banks (each leaf <= 15 FFs). */
	wire p_in_en0 = p_free_t[0] && !a_pend_t[0];
	wire p_in_en1 = p_free_t[1] && !a_pend_t[0];
	wire p_in_en2 = p_free_t[2] && !a_pend_t[1];
	wire p_in_en3 = p_free_t[3] && !a_pend_t[1];
	wire p_in_en4 = p_free_t[4] && !a_pend_t[2];
	wire p_in_en5 = p_free_t[5] && !a_pend_t[2];
	wire p_in_en6 = p_free_t[6] && !a_pend_t[3];

	/* Shadow valid tree reset via frst_n (isolates stop port_fo <= 15). */
	genvar gv;
	generate
		for (gv = 0; gv < 4; gv = gv + 1) begin : g_shad_r
			always @(posedge clk or negedge frst_l2_n[10 + gv]) begin
				if (!frst_l2_n[10 + gv]) begin
					wr_valid_r[gv]  <= 1'b0;
					wr_valid_r2[gv] <= 1'b0;
					b_v_r[gv]       <= 1'b0;
					a1_v_r[gv]      <= 1'b0;
				end else begin
					if (wr_clr_r[gv])  begin wr_valid_r[gv] <= 1'b0; wr_valid_r2[gv] <= 1'b0; end
					if (wr_take_r[gv]) begin wr_valid_r[gv] <= 1'b1; wr_valid_r2[gv] <= 1'b1; end
					if (a1_take_t[gv]) b_v_r[gv] <= 1'b1; else if (wr_take_r[gv]) b_v_r[gv] <= 1'b0;
					if (a1_en_t[gv])   a1_v_r[gv] <= 1'b1; else if (a1_take_t[gv]) a1_v_r[gv] <= 1'b0;
				end
			end
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					a1_same_r_q[gv] <= 1'b0;
				else if (a1_en_t[gv])
					a1_same_r_q[gv] <= a1_take_t[gv] ? eq_a_a1_c[(gv + 6) % 12] : (b_v_r[gv] && eq_a_b_c[(gv + 6) % 12]);
			end
		end
		for (gv = 0; gv < 12; gv = gv + 1) begin : g_shad_t
			always @(posedge clk or negedge frst_l2_n[14 + gv]) begin
				if (!frst_l2_n[14 + gv]) begin
					wr_valid_t[gv] <= 1'b0; wr_valid_xt[gv] <= 1'b0;
					b_v_t[gv] <= 1'b0; b_v_xt[gv] <= 1'b0; a1_v_t[gv] <= 1'b0; a1_v_xt[gv] <= 1'b0;
					a_v_t[gv] <= 1'b0; a_pend_t[gv] <= 1'b0; p2_v_t[gv] <= 1'b0; p1_v_t[gv] <= 1'b0; p0_v_t[gv] <= 1'b0; p_v_t[gv] <= 1'b0;
					active_t[gv] <= 1'b0; setup_v_t[gv] <= 1'b0; setup_v2_t[gv] <= 1'b0; setup_v3_t[gv] <= 1'b0;
				end else begin
					if (wr_clr_t[gv])   wr_valid_t[gv]  <= 1'b0;
					if (wr_take_t[gv])  wr_valid_t[gv]  <= 1'b1;
					if (wr_clr_xt[gv])  wr_valid_xt[gv] <= 1'b0;
					if (wr_take_xt[gv]) wr_valid_xt[gv] <= 1'b1;
					if (a1_take_t[gv])  b_v_t[gv] <= 1'b1;  else if (wr_take_t[gv])  b_v_t[gv] <= 1'b0;
					if (a1_take_xt[gv]) b_v_xt[gv] <= 1'b1; else if (wr_take_xt[gv]) b_v_xt[gv] <= 1'b0;
					if (a1_en_t[gv])    a1_v_t[gv] <= 1'b1; else if (a1_take_t[gv])  a1_v_t[gv] <= 1'b0;
					if (a1_en_t[gv])    a1_v_xt[gv] <= 1'b1; else if (a1_take_xt[gv]) a1_v_xt[gv] <= 1'b0;
					if (a_en_p2_t[gv] || a_en_f_t[gv]) a_v_t[gv] <= 1'b1; else if (a1_free_t[gv]) a_v_t[gv] <= 1'b0;
					if (fire_t[gv] && slow_t[gv]) a_pend_t[gv] <= 1'b1; else if (a_en_f_t[gv]) a_pend_t[gv] <= 1'b0;
					if (p2_en_t[gv])   p2_v_t[gv] <= 1'b1; else if (a_free_t[gv]) p2_v_t[gv] <= 1'b0;
					if (p1_en_t[gv])   p1_v_t[gv] <= 1'b1; else if (p2_free_t[gv]) p1_v_t[gv] <= 1'b0;
					if (p0_en_t[gv])   p0_v_t[gv] <= 1'b1; else if (p1_free_t[gv]) p0_v_t[gv] <= 1'b0;
					if (fire_t[gv] && !slow_t[gv]) p_v_t[gv] <= 1'b1; else if (p0_free_t[gv]) p_v_t[gv] <= 1'b0;

					setup_v_t[gv]  <= rq_pop_sl[gv];
					setup_v2_t[gv] <= setup_v_t[gv];
					setup_v3_t[gv] <= setup_v2_t[gv];
					if (setup_v3_t[gv]) active_t[gv] <= 1'b1;
					else if (fire_t[gv] && r_last_group_t[gv]) active_t[gv] <= 1'b0;
				end
			end
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					a1_same_t_q[gv] <= 1'b0;
				else if (a1_en_t[gv])
					a1_same_t_q[gv] <= a1_take_t[gv] ? eq_a_a1_c[gv] : (b_v_t[gv] && eq_a_b_c[gv]);
			end
			if (gv < 8) begin : g_vt8
				always @(posedge clk or negedge frst_l2_n[26 + gv]) begin
					if (!frst_l2_n[26 + gv]) begin
						v0_t[gv] <= 1'b0; v1_t[gv] <= 1'b0;
					end else begin
						if (setup_v_sl[gv] || drop_both_sl[gv]) v0_t[gv] <= 1'b0;
						else if ((gv < 4) ? shift_win_sl_b[gv] : shift_win_sl[gv]) v0_t[gv] <= v1_t[gv] | lq_pop_t[gv];
						else if (lq_pop_t[gv] && !v0_t[gv]) v0_t[gv] <= 1'b1;

						if (setup_v_sl[gv] || drop_both_sl1[gv] || shift_win_sl1[gv]) v1_t[gv] <= 1'b0;
						else if (lq_pop_t[gv] && v0_t[gv]) v1_t[gv] <= 1'b1;
					end
				end
			end
		end
		for (gv = 12; gv < 32; gv = gv + 1) begin : g_sv_t32
			always @(posedge clk or negedge frst_l2_n[22 + gv]) begin
				if (!frst_l2_n[22 + gv]) begin
					p_v_t[gv] <= 1'b0; a_pend_t[gv] <= 1'b0;
					active_t[gv] <= 1'b0; setup_v_t[gv] <= 1'b0; setup_v2_t[gv] <= 1'b0; setup_v3_t[gv] <= 1'b0;
				end else begin
					if (fire_t[gv % 12] && !slow_t[gv % 12]) p_v_t[gv] <= 1'b1; else if (p0_free_t[gv % 12]) p_v_t[gv] <= 1'b0;
					if (fire_t[gv % 12] && slow_t[gv % 12])  a_pend_t[gv] <= 1'b1; else if (a_en_f_t[gv % 12]) a_pend_t[gv] <= 1'b0;
					setup_v_t[gv]  <= rq_pop_sl[gv];
					setup_v2_t[gv] <= setup_v_t[gv];
					setup_v3_t[gv] <= setup_v2_t[gv];
					if (setup_v3_t[gv]) active_t[gv] <= 1'b1;
					else if (fire_t[gv % 12] && r_last_group_t[gv % 12]) active_t[gv] <= 1'b0;
				end
			end
		end
		for (gv = 0; gv < 52; gv = gv + 1) begin : g_sv_sl
			localparam integer RQ_SV = (gv < 24) ? (gv / 2) : ((gv < 36) ? (16 + ((gv - 24) / 3)) : (12 + ((gv - 36) / 4)));
			always @(posedge clk or negedge frst_l2_n[54 + (gv / 4)]) begin
				if (!frst_l2_n[54 + (gv / 4)]) begin
					setup_v_sl[gv] <= 1'b0;
				end else begin
					setup_v_sl[gv] <= rq_pop_sl[RQ_SV];
				end
			end
			if (gv < 36) begin : g_sv2h
				always @(posedge clk or negedge frst_l2_n[67 + (gv / 4)]) begin
					if (!frst_l2_n[67 + (gv / 4)])
						setup_v2_hi[gv] <= 1'b0;
					else
						setup_v2_hi[gv] <= setup_v_sl[24 + (gv / 3)];
				end
			end
		end
		for (gv = 0; gv < 136; gv = gv + 1) begin : g_act_m
			localparam integer FM_SV = (gv < 108) ? (gv % 64) : ((gv - 108) % 64);
			localparam integer FM_TI = (gv < 60) ? (gv % 12) : ((gv < 108) ? ((gv - 60) % 12) : ((gv < 132) ? ((gv - 108) / 2) : (gv - 132)));
			always @(posedge clk or negedge frst_l2_n[200 + (gv / 4)]) begin
				if (!frst_l2_n[200 + (gv / 4)]) begin
					setup_v3_m[gv] <= 1'b0;
					active_m[gv]   <= 1'b0;
				end else begin
					setup_v3_m[gv] <= setup_v2_sl[FM_SV];
					if (setup_v3_m[gv]) active_m[gv] <= 1'b1;
					else if (fire_ctrl_m[gv] && r_last_group_m[FM_TI]) active_m[gv] <= 1'b0;
				end
			end
		end
		for (gv = 0; gv < 100; gv = gv + 1) begin : g_shad_88
			localparam integer T_IDX = (gv < 24) ? (gv / 6) : ((gv < 64) ? (4 + ((gv - 24) / 5)) : ((gv < 88) ? ((gv - 64) / 2) : (gv - 88)));
			localparam integer LQM_I = (gv < 64) ? (gv / 2) : ((gv < 88) ? (32 + ((gv - 64) / 2)) : (32 + (gv - 88)));
			if (gv < 16) begin : g_sv2c_init
				always @(posedge clk or negedge frst_l2_n[100 + gv]) begin
					if (!frst_l2_n[100 + gv])
						setup_v2_cand[gv] <= 1'b0;
					else
						setup_v2_cand[gv] <= setup_v_sl[16 + (gv / 2)];
				end
			end
			if (gv < 64) begin : g_sv2s_lo
				always @(posedge clk or negedge frst_l2_n[100 + gv]) begin
					if (!frst_l2_n[100 + gv])
						setup_v2_sl[gv] <= 1'b0;
					else
						setup_v2_sl[gv] <= setup_v_sl[8 + (gv / 8)];
				end
			end else if (gv < 88) begin : g_sv2s_hi
				always @(posedge clk or negedge frst_l2_n[100 + gv]) begin
					if (!frst_l2_n[100 + gv])
						setup_v2_sl[gv] <= 1'b0;
					else
						setup_v2_sl[gv] <= setup_v_sl[16 + (gv - 64)];
				end
			end else begin : g_sv2s_fc
				always @(posedge clk or negedge frst_l2_n[100 + gv]) begin
					if (!frst_l2_n[100 + gv])
						setup_v2_sl[gv] <= 1'b0;
					else
						setup_v2_sl[gv] <= setup_v_sl[40 + (gv - 88)];
				end
			end
			always @(posedge clk or negedge frst_l2_n[100 + gv]) begin
				if (!frst_l2_n[100 + gv]) begin
					wr_valid_g[gv] <= 1'b0; b_v_sl[gv] <= 1'b0; a1_v_sl[gv] <= 1'b0;
					a_v_sl[gv] <= 1'b0; p2_v_sl[gv] <= 1'b0; p1_v_sl[gv] <= 1'b0; p0_v_sl[gv] <= 1'b0; p_v_sl[gv] <= 1'b0;
					a_pend_sl[gv] <= 1'b0;
					setup_v3_sl[gv] <= 1'b0; active_p[gv] <= 1'b0;
					v0_sl[gv] <= 1'b0; v1_sl[gv] <= 1'b0;
				end else begin
					if (wr_clr_g[gv])   wr_valid_g[gv] <= 1'b0;
					if (wr_take_sl[gv]) wr_valid_g[gv] <= 1'b1;
					if (a1_take_sl[gv]) b_v_sl[gv] <= 1'b1; else if (wr_take_sl[gv]) b_v_sl[gv] <= 1'b0;
					if (a1_en_sl[gv])   a1_v_sl[gv] <= 1'b1; else if (a1_take_sl[gv]) a1_v_sl[gv] <= 1'b0;
					if (a_en_p2_sl[gv] || a_en_f_sl[gv]) a_v_sl[gv] <= 1'b1; else if (a1_free_sl[gv]) a_v_sl[gv] <= 1'b0;
					if (p2_en_sl[gv]) p2_v_sl[gv] <= 1'b1; else if (a_free_sl[gv]) p2_v_sl[gv] <= 1'b0;
					if (p1_en_sl[gv]) p1_v_sl[gv] <= 1'b1; else if (p2_free_sl[gv]) p1_v_sl[gv] <= 1'b0;
					if (p0_en_sl[gv]) p0_v_sl[gv] <= 1'b1; else if (p1_free_sl[gv]) p0_v_sl[gv] <= 1'b0;
					if (fire_ctrl_sl[gv] && !slow_sl[gv]) p_v_sl[gv] <= 1'b1; else if (p0_free_sl[gv]) p_v_sl[gv] <= 1'b0;

					if (fire_ctrl_sl[gv] && slow_sl[gv]) a_pend_sl[gv] <= 1'b1;
					else if (a_en_f_sl[gv]) a_pend_sl[gv] <= 1'b0;

					setup_v3_sl[gv] <= setup_v2_sl[gv];
					if (setup_v3_sl[gv]) active_p[gv] <= 1'b1;
					else if (fire_ctrl_sl[gv] && r_last_group_t[T_IDX]) active_p[gv] <= 1'b0;

					if (gv < 24 && (gv % 2 == 1)) begin
						if (setup_v2_sl[gv] || drop_both_sl1[gv]) v0_sl[gv] <= 1'b0;
						else if ((gv % 6 == 1) ? shift_win_sl1[gv] : shift_win_sl1_b[gv]) v0_sl[gv] <= v1_sl[gv] | lq_pop_m[LQM_I];
						else if (lq_pop_m[LQM_I] && !v0_sl[gv]) v0_sl[gv] <= 1'b1;
					end else begin
						if (setup_v2_sl[gv] || drop_both_sl[gv]) v0_sl[gv] <= 1'b0;
						else if (((gv < 24 && (gv % 6 == 2 || gv % 6 == 4)) || (gv >= 24 && gv < 88 && (gv % 2 == 0))) ? shift_win_sl_b[gv] : shift_win_sl[gv]) v0_sl[gv] <= v1_sl[gv] | lq_pop_m[LQM_I];
						else if (lq_pop_m[LQM_I] && !v0_sl[gv]) v0_sl[gv] <= 1'b1;
					end

					if (setup_v2_sl[gv] || drop_both_sl1[gv] || ((gv < 24 && (gv % 6 >= 3)) ? shift_win_sl1_b[gv] : shift_win_sl1[gv])) v1_sl[gv] <= 1'b0;
					else if (lq_pop_m[LQM_I] && v0_sl[gv]) v1_sl[gv] <= 1'b1;
				end
			end
			if (gv < 64) begin : g_sv3_64
				always @(posedge clk or negedge frst_l2_n[100 + gv]) begin
					if (!frst_l2_n[100 + gv])
						setup_v3_hi[gv] <= 1'b0;
					else
						setup_v3_hi[gv] <= setup_v2_sl[gv];
				end
			end else begin : g_shad_hi24
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						slow_sl[gv]     <= 1'b0;
						a1_same_h_q[gv] <= 1'b0;
					end else begin
						if (setup_v2_sl[gv]) slow_sl[gv] <= fmt_mode_sl[T_IDX * 10];
						if (a1_en_sl[gv]) a1_same_h_q[gv] <= a1_take_sl[gv] ? eq_a_a1_c[gv % 12] : (b_v_sl[gv] && eq_a_b_c[gv % 12]);
					end
				end
				if (gv < 76) begin : g_a1b_top_sl
					localparam integer AI = gv - 64;
					always @(posedge clk or negedge rst_n) begin
						if (!rst_n) begin
							a1_line_rep[AI*LA_W + 20 +: (LA_W - 20)] <= {(LA_W - 20){1'b0}};
							b_line_rep[AI*LA_W + 20 +: (LA_W - 20)]  <= {(LA_W - 20){1'b0}};
						end else begin
							if (a1_en_sl[gv])   a1_line_rep[AI*LA_W + 20 +: (LA_W - 20)] <= a_line_rep[(AI % 12)*LA_W + 20 +: (LA_W - 20)];
							if (a1_take_sl[gv]) b_line_rep[AI*LA_W + 20 +: (LA_W - 20)]  <= a1_line_rep[AI*LA_W + 20 +: (LA_W - 20)];
						end
					end
				end
				if (gv < 97) begin : g_aline_s64
					localparam integer ASI = gv - 64;
					integer gab;
					always @(posedge clk or negedge rst_n) begin
						if (!rst_n) begin
							for (gab = 0; gab < AL_W1; gab = gab + 1)
								if ((ASI * AL_W1 + gab) < (6 * LA_W))
									a_line_rep[6*LA_W + ASI*AL_W1 + gab] <= 1'b0;
						end else if (a_en_p2_sl[gv]) begin
							for (gab = 0; gab < AL_W1; gab = gab + 1)
								if ((ASI * AL_W1 + gab) < (6 * LA_W))
									a_line_rep[6*LA_W + ASI*AL_W1 + gab] <= p2_line[(ASI * AL_W1 + gab) % LA_W];
						end else if (a_en_f_sl[gv]) begin
							for (gab = 0; gab < AL_W1; gab = gab + 1)
								if ((ASI * AL_W1 + gab) < (6 * LA_W))
									a_line_rep[6*LA_W + ASI*AL_W1 + gab] <= p_line[(ASI * AL_W1 + gab) % LA_W];
						end
					end
				end
				if (gv >= 74) begin : g_p2hi1_sl
					localparam integer PHI = gv - 74;
					localparam integer PH_W = (PHI == 25) ? 3 : 5;
					always @(posedge clk) begin
						if (p2_en_sl[gv]) begin
							p2_hi1[PHI*5 +: PH_W] <= avg_s2a_hi1[PHI*5 +: PH_W];
							p2_hi0[PHI*4 +: 4]    <= avg_s2a_hi0[PHI*4 +: 4];
						end
					end
				end
				if (gv < 74) begin : g_pmf_hi
					always @(posedge clk) begin
						if (p2_en_sl[gv]) begin
							if (gv == 64) p2_mf0p0[7:4]   <= {4{p1_fmt0 == 3'd0 && p1_psl[1:0] == 2'd0}};
							if (gv == 65) p2_mf0p0[15:12] <= {4{p1_fmt1 == 3'd0 && p1_psl[1:0] == 2'd0}};
							if (gv == 66) p2_mf0p1[7:4]   <= {4{p1_fmt0 == 3'd0 && p1_psl[1:0] == 2'd1}};
							if (gv == 67) p2_mf0p1[15:12] <= {4{p1_fmt1 == 3'd0 && p1_psl[1:0] == 2'd1}};
							if (gv == 68) p2_mf0p2[7:4]   <= {4{p1_fmt0 == 3'd0 && (p1_psl[1:0] == 2'd2 || p1_psl[1:0] == 2'd3)}};
							if (gv == 69) p2_mf0p2[15:12] <= {4{p1_fmt1 == 3'd0 && (p1_psl[1:0] == 2'd2 || p1_psl[1:0] == 2'd3)}};
							if (gv == 70) p2_mf1[7:4]     <= {4{p1_fmt0 == 3'd1}};
							if (gv == 71) p2_mf1[15:12]   <= {4{p1_fmt1 == 3'd1}};
							if (gv == 72) p2_mf6[7:4]     <= {4{p1_fmt0 == 3'd6}};
							if (gv == 73) p2_mf6[15:12]   <= {4{p1_fmt1 == 3'd6}};
						end
					end
				end
			end
		end
		for (gv = 0; gv < 96; gv = gv + 1) begin : g_shad_x
			localparam integer PX_SL  = (gv < 64) ? gv : (gv - 64);
			always @(posedge clk or negedge frst_n) begin
				if (!frst_n) begin
					wr_valid_x[gv] <= 1'b0; b_v_x[gv] <= 1'b0; a1_v_x[gv] <= 1'b0;
					a_v_x[gv] <= 1'b0; p2_v_x[gv] <= 1'b0; a_pend_x[gv] <= 1'b0;
				end else begin
					if (wr_clr_x[gv])  wr_valid_x[gv] <= 1'b0;
					if (wr_take_x[gv]) wr_valid_x[gv] <= 1'b1;
					if (a1_take_x[gv]) b_v_x[gv] <= 1'b1; else if (wr_take_x[gv]) b_v_x[gv] <= 1'b0;
					if (a1_en_x[gv])   a1_v_x[gv] <= 1'b1; else if (a1_take_x[gv]) a1_v_x[gv] <= 1'b0;
					if (a_en_p2_x[gv] || a_en_f_x[gv]) a_v_x[gv] <= 1'b1; else if (a1_free_x[gv]) a_v_x[gv] <= 1'b0;
					if (p2_en_sl[PX_SL]) p2_v_x[gv] <= 1'b1; else if (a_free_x[gv]) p2_v_x[gv] <= 1'b0;
					if (fire_ctrl_sl[PX_SL] && slow_sl[PX_SL]) a_pend_x[gv] <= 1'b1;
					else if (a_en_f_x[gv]) a_pend_x[gv] <= 1'b0;
				end
			end
		end
	endgenerate

	always @(posedge clk or negedge frst_l2_n[8]) begin
		if (!frst_l2_n[8]) begin
			idle_now_q <= 16'hFFFF;
		end else begin : b_idle_next
			reg nx_idle;
			nx_idle = !active && !setup_v && !setup_v2 && !setup_v3 && !rd_valid && !rq_valid &&
				!p_v && !p0_v && !p1_v && !p2_v && !a_v && !a_pend && (!a1_v || a1_take);
			idle_now_q <= {16{nx_idle}};
		end
	end

	/* Non-stop row & setup datapath registers (reset only on !rst_n, sliced enables <= 15 FFs). */
	wire fmt_slow_w = !ds_s1_en && (fmt == 3'd3 || fmt == 3'd4 || fmt == 3'd5);
	wire [9:0] fmt_mode_w = {
		psl[2], psl[1], psl[0],
		(fmt == 3'd7), (fmt == 3'd6), (fmt == 3'd1),
		(fmt == 3'd0 && psl == 3'd2), (fmt == 3'd0 && psl == 3'd1), (fmt == 3'd0 && psl == 3'd0),
		fmt_slow_w
	};
	localparam integer PR_STEP = PTR_REPS / 64;

	genvar gct;
	generate
		for (gct = 0; gct < 64; gct = gct + 1) begin : g_ptr_sl
			localparam integer P_TIDX = (gct < 24) ? (gct / 6) : (4 + ((gct - 24) / 5));
			wire ptr_fire_lo = fire_tb[P_TIDX] && active_p[gct];
			wire ptr_fire_hi = fire_tc[P_TIDX] && active_p[gct];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					ptr_rep_lo[gct*PR_STEP*LS +: PR_STEP*LS] <= {(PR_STEP*LS){1'b0}};
					ptr_rep_hi[gct*PR_STEP*LS +: PR_STEP*LS] <= {(PR_STEP*LS){1'b0}};
					slow_sl[gct] <= 1'b0;
				end else begin
					if (setup_v3_sl[gct])
						ptr_rep_lo[gct*PR_STEP*LS +: PR_STEP*LS] <= {PR_STEP{ptr_tree[(gct / 4)*LS +: LS]}};
					else if (ptr_fire_lo)
						ptr_rep_lo[gct*PR_STEP*LS +: PR_STEP*LS] <= {PR_STEP{nptr_tree[(gct / 4)*LS +: LS]}};

					if (setup_v3_hi[gct])
						ptr_rep_hi[gct*PR_STEP*LS +: PR_STEP*LS] <= {PR_STEP{ptr_tree[(gct / 4)*LS +: LS]}};
					else if (ptr_fire_hi)
						ptr_rep_hi[gct*PR_STEP*LS +: PR_STEP*LS] <= {PR_STEP{nptr_tree[(gct / 4)*LS +: LS]}};

					if (setup_v2_sl[gct])
						slow_sl[gct] <= fmt_mode_sl[(gct / 6)*10];
				end
			end
		end
		for (gct = 0; gct < 128; gct = gct + 1) begin : g_head_rep_sl
			if (gct < 64) begin : g_hr_lo
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n)
						head_rep[gct] <= 1'b0;
					else if (setup_v2_sl[gct] || drop_both_psl[gct])
						head_rep[gct] <= 1'b0;
					else if (shift_win_psl[gct])
						head_rep[gct] <= ~head_rep[gct];
				end
			end else begin : g_hr_hi
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n)
						head_rep[gct] <= 1'b0;
					else if (setup_v2_sl[gct - 64] || drop_both_psl[gct - 64])
						head_rep[gct] <= 1'b0;
					else if (shift_win_psl[gct - 64])
						head_rep[gct] <= ~head_rep[gct];
				end
			end
		end
		for (gct = 0; gct < 36; gct = gct + 1) begin : g_pmu_sl
			localparam integer M_IDX = (gct < 16) ? gct : ((gct < 32) ? (gct - 16) : (gct - 32));
			localparam integer F_GRP = gct / 3;
			wire [9:0] fm = fmt_mode_sl[F_GRP*10 +: 10];
			if (gct < 16) begin : g_mu_lo
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						p_mu8_0[gct*4 +: 4] <= 4'd0; p_mu8_1[gct*4 +: 4] <= 4'd0; p_mu8_2[gct*4 +: 4] <= 4'd0;
					end else if (setup_v2_hi[gct]) begin
						p_mu8_0[gct*4 +: 4] <= {4{fm[1]}};
						p_mu8_1[gct*4 +: 4] <= {4{fm[2]}};
						p_mu8_2[gct*4 +: 4] <= {4{fm[3]}};
					end
				end
			end else if (gct < 32) begin : g_mu_hi
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						p_m565[M_IDX*4 +: 4] <= 4'd0; p_m210[M_IDX*4 +: 4] <= 4'd0; p_m1555[M_IDX*4 +: 4] <= 4'd0;
					end else if (setup_v2_hi[gct]) begin
						p_m565[M_IDX*4 +: 4]  <= {4{fm[4]}};
						p_m210[M_IDX*4 +: 4]  <= {4{fm[5]}};
						p_m1555[M_IDX*4 +: 4] <= {4{fm[6]}};
					end
				end
			end else begin : g_psl_s0
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						p_psl_s0_0[M_IDX*4 +: 4] <= 4'd0; p_psl_s0_1[M_IDX*4 +: 4] <= 4'd0; p_psl_s0_2[M_IDX*4 +: 4] <= 4'd0;
					end else if (setup_v2_hi[gct]) begin
						p_psl_s0_0[M_IDX*4 +: 4] <= {4{fm[7]}};
						p_psl_s0_1[M_IDX*4 +: 4] <= {4{fm[8]}};
						p_psl_s0_2[M_IDX*4 +: 4] <= {4{fm[9]}};
					end
				end
			end
		end
	endgenerate

	wire [2:0] r_n_init_w   = (!rem_has_high && (rem[2:0] < n_geom_init_r))  ? rem[2:0] : n_geom_init_r;
	wire [2:0] r_n_init_wb  = (!rem_has_high && (rem[2:0] < n_geom_init_rb)) ? rem[2:0] : n_geom_init_rb;
	wire [3:0] r_n_init_oh   = {(r_n_init_w  == 3'd4), (r_n_init_w  == 3'd3), (r_n_init_w  == 3'd2), (r_n_init_w  == 3'd1)};
	wire [3:0] r_n_init_oh_b = {(r_n_init_wb == 3'd4), (r_n_init_wb == 3'd3), (r_n_init_wb == 3'd2), (r_n_init_wb == 3'd1)};
	wire rem_ge1_i = rem_has_high || (|rem[2:0]);
	wire rem_eq1_i = !rem_has_high && (rem[2:0] == 3'd1);
	wire rem_eq2_i = !rem_has_high && (rem[2:0] == 3'd2);
	wire rem_eq3_i = !rem_has_high && (rem[2:0] == 3'd3);
	wire rem_ge2_i = rem_has_high || rem[2] || rem[1];
	wire rem_ge3_i = rem_has_high || rem[2] || (rem[1] && rem[0]);
	wire rem_ge4_i = rem_has_high || rem[2];
	wire [3:0] r_n_init_oh_c = {
		n_geom_init_oh_c[3] && rem_ge4_i,
		(n_geom_init_oh_c[2] && rem_ge3_i) || ((n_geom_init_oh_c[2] || n_geom_init_oh_c[3]) && rem_eq3_i),
		(n_geom_init_oh_c[1] && rem_ge2_i) || (!n_geom_init_oh_c[0] && rem_eq2_i),
		(n_geom_init_oh_c[0] && rem_ge1_i) || rem_eq1_i
	};
	wire       x_c2_init_w   = r_n_init_oh_c[3] || (r_n_init_oh_c[2] && (|x[1:0])) || (r_n_init_oh_c[1] && x[1]) || (r_n_init_oh_c[0] && (&x[1:0]));
	wire       r_last_init_w = !rem_has_high && (rem[2:0] <= n_geom_init_r);
	assign x_init_lo_oh_w = {
		x[1:0] == 2'd3, x[1:0] == 2'd2, x[1:0] == 2'd1, x[1:0] == 2'd0
	};
	wire [ADDR_W-25:0] drow_hi_p1_w;
	wire drow_p1_co_unused;
	am_add #(.W(ADDR_W-24)) a_da_hi1 (.a(drow[ADDR_W-1:24]), .b({(ADDR_W-24){1'b0}}), .ci(1'b1), .s(drow_hi_p1_w), .co(drow_p1_co_unused));
	wire [4:0] psl_dec_r  = {(psl_r == 3'd4), (psl_r == 3'd3), (psl_r == 3'd2), (psl_r == 3'd1), (psl_r == 3'd0)};
	wire [4:0] psl_dec_r0 = {(psl_r_rep[2:0] == 3'd4), (psl_r_rep[2:0] == 3'd3), (psl_r_rep[2:0] == 3'd2), (psl_r_rep[2:0] == 3'd1), (psl_r_rep[2:0] == 3'd0)};
	wire [4:0] psl_dec_r1 = {(psl_r_rep[5:3] == 3'd4), (psl_r_rep[5:3] == 3'd3), (psl_r_rep[5:3] == 3'd2), (psl_r_rep[5:3] == 3'd1), (psl_r_rep[5:3] == 3'd0)};
	wire [4:0] psl_dec_r2 = {(psl_r_rep[8:6] == 3'd4), (psl_r_rep[8:6] == 3'd3), (psl_r_rep[8:6] == 3'd2), (psl_r_rep[8:6] == 3'd1), (psl_r_rep[8:6] == 3'd0)};

	integer mci;
	always @(posedge clk or negedge rst_l2_n[0]) begin
		if (!rst_l2_n[0]) begin
			ms2_s1_on  <= 1'b0;
			ms2_s1_raw <= 1'b1;
			ms2_s1_p0  <= 1'b0;
			ms2_s1_p1  <= 1'b0;
			ms2_s1_p2  <= 1'b0;
			ms2_s1_p3  <= 1'b0;
			ms2_s1_p4  <= 1'b0;
		end else begin
			ms2_s1_on  <= ms2;
			ms2_s1_raw <= !ms2_s1_on;
			ms2_s1_p0  <= ms2_s1_on && psl_dec_r[0];
			ms2_s1_p1  <= ms2_s1_on && psl_dec_r[1];
			ms2_s1_p2  <= ms2_s1_on && psl_dec_r[2];
			ms2_s1_p3  <= ms2_s1_on && psl_dec_r[3];
			ms2_s1_p4  <= ms2_s1_on && psl_dec_r[4];
		end
	end
	always @(posedge clk) begin
		ms2_l2_raw  <= {8{ms2_s1_raw}};
		ms2_l2_p0   <= {2{ms2_s1_p0}};
		ms2_l2_p1   <= {4{ms2_s1_p1}};
		ms2_l2_p2   <= {8{ms2_s1_p2}};
		ms2_l2_p3   <= {8{ms2_s1_p3}};
		ms2_l2_p4   <= {8{ms2_s1_p4}};
		ms2_l2_gb   <= {4{ms2_s1_on}};
		ms2_p0_nptr <= {4{ms2_s1_p0}};
		for (mci = 0; mci < 64; mci = mci + 1) begin
			ms2_w_raw[mci] <= ms2_l2_raw[mci / 8];
			ms2_w_p2[mci]  <= ms2_l2_p2[mci / 8];
			ms2_w_p3[mci]  <= ms2_l2_p3[mci / 8];
			ms2_w_p4[mci]  <= ms2_l2_p4[mci / 8];
		end
		for (mci = 0; mci < 32; mci = mci + 1)
			ms2_w_p1[mci] <= ms2_l2_p1[mci / 8];
		for (mci = 0; mci < 16; mci = mci + 1)
			ms2_w_p0[mci] <= ms2_l2_p0[mci / 8];
		for (mci = 0; mci < 20; mci = mci + 1)
			ms2_gb_r[mci] <= ms2_l2_gb[mci / 5];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			x <= 17'd0; x_lo_b <= 2'd0; x_c2_lo_r <= 1'b0; x_c2_hi_r <= 1'b0;
			rem <= 17'd0;
			rem_lo_b <= 3'd0; rem_lo_bc <= 3'd0; rem_lo_bd <= 3'd0; rem_lo_be <= 3'd0; rem_lo_bf <= 3'd0; rem_lo_bg <= 3'd0; rem_lo_bh <= 3'd0; rem_lo_bx <= 3'd0;
			rem_has_high <= 1'b0; rem_hi4_r <= 1'b0; rem_hi4_rb <= 1'b0; rem_hi4_rc <= 1'b0; rem_hi4_rd <= 1'b0; rem_hi4_rg <= 1'b0; rem_hi4_rh <= 1'b0; rem_hi4_rx <= 1'b0;
			rem3_rb <= 1'b0; rem3_rc <= 1'b0; rem3_rd <= 1'b0; rem3_rg <= 1'b0; rem3_rh <= 1'b0; rem3_rx <= 1'b0;
			lpm1_ge7_r <= 1'b0; lpm1_eq3_r <= 1'b0; ng_init_k_r <= 16'd0; ng_k_r <= 16'd0;
			r_n <= 3'd1; r_n_tree <= 48'd0; r_n_oh <= 4'd1; r_n_oh_tree <= 96'd0;
			r_last_group <= 1'b0; r_last_group_t <= 12'd0; r_last_group_m <= 12'd0;
			n_geom_init_r <= 3'd4; n_geom_init_rb <= 3'd4; n_geom_init_rc <= 3'd4; n_geom_init_oh_c <= 4'd8; room_l_init_r <= 3'd4;
			line_px_m1_r <= 6'd0; px_in_line_r <= 6'd0; m1_in_line_a <= 6'd0; m1_in_line_b <= 6'd0;
			m1_ge8_r <= 1'b0; m1_ge8_rb <= 1'b0; line_px_m1_1b <= 1'b0; line_px_m1_1c <= 1'b0; line_px_m1_1d <= 1'b0;
			drow <= {ADDR_W{1'b0}}; drow_hi_p1_r <= {(ADDR_W-24){1'b0}}; xb_r <= 23'd0; xb_init_r <= 23'd0;
			xb_ev_lo_r <= 3'd1; xb_ev_hi_r <= 3'd1; xb_odd_r <= 4'd0;
			lines_left <= 17'd0; lines_left_nz <= 1'b0; lines_left_nz_t <= 12'd0;
			daddr_ls_lin_r <= {LS{1'b0}}; room_l_limit_r <= 3'd4; n_geom_r <= 3'd4;
			sh4_r <= 3'd2; sh4_r_rep <= 12'd0; nmax_r <= 3'd4; psl_r <= 3'd0; psl_r_rep <= 9'd0;
			psl_oh_r <= 20'd1;
			psl_oh_gb <= 20'd1; psl_oh_gb2 <= 20'd1; psl_oh_gb3 <= 20'd1; psl_oh_gbm <= 20'd1; psl_oh_gbm2 <= 20'd1;
			nmax_is1_r <= 1'b0; nmax_is1_rb <= 1'b0; nmax_is1_rc <= 1'b0; nmax_is1_rd <= 1'b0; nmax_is2_r <= 4'd0;
			tiled_rep <= 16'd0; tiled_da_r <= 6'd0;
			fmt_slow_r <= 1'b0; fmt_mode_r <= 10'd0; fmt_mode_sl <= 120'd0; slow_t <= 12'd0;
			gb_r_v <= 28'd0; gb_r_vb <= 28'd0; gb_r_v1 <= 28'd0; gb_r_v1c <= 28'd0; gb_r_v1b <= 28'd0; gb_m1_r_v <= 28'd0; grp_nb_r_v <= 20'd0;
			sg_geB_r <= 16'd0; n2_geB_r <= 16'd0; sg_slo_r <= {(16*(LS-2)){1'b0}}; n2_slo_r <= {(16*(LS-2)){1'b0}};
			need2_cand_r <= 24'd0; shift_ge_cand_r <= 24'd0; two_used_cand_r <= 24'd0; two_used_cand_rb <= 24'd0;
			n2_init_cand_r <= 4'd0; sg_init_cand_r <= 4'd0; tw_init_cand_r <= 4'd0; tw_init_cand_rb <= 4'd0;
			head <= 1'b0; ptr <= {LS{1'b0}}; ptr_m <= {(4*LS){1'b0}}; ptr_tree <= {(28*LS){1'b0}}; ptr_tree_b <= {(16*LS){1'b0}}; ptr_tree_pad <= 28'd0;
			p_line <= {LA_W{1'b0}}; p_off_rep <= {(8*LS){1'b0}}; p_nb_lo <= 5'd0; p_nb_hi <= 5'd0;
			p_fmt_r <= 3'd0; p_psl_r <= 3'd0; p_is_s0 <= 1'b0;
			wr_line <= {LA_W{1'b0}}; a1_same_m_q <= 1'b0;
		end else begin
			if (rq_pop_sl[0])  x[10:0] <= d_x[10:0];
			if (rq_pop_sl[31]) x_lo_b  <= d_x[1:0];
			if (rq_pop_sl[1]) drow[10:0]  <= d_drow[10:0];
			if (rq_pop_sl[2]) drow[21:11] <= d_drow[21:11];
			if (rq_pop_sl[3]) begin
				drow[ADDR_W-1:22] <= d_drow[ADDR_W-1:22];
				x[16]             <= d_x[16];
			end
			if (rq_pop_sl[28]) tiled_da_r[3:0] <= {4{tiled}};
			if (rq_pop_sl[5]) begin
				rem_lo_bd <= d_w[2:0];
				rem_lo_be <= d_w[2:0];
				rem_lo_bf <= d_w[2:0];
				rem_lo_bx <= d_w[2:0];
			end
			if (rq_pop_sl[6]) begin
				rem_lo_b  <= d_w[2:0];
				rem_lo_bc <= d_w[2:0];
			end
			if (rq_pop_sl[7])  rem[5:0]  <= d_w[5:0];
			if (rq_pop_sl[16]) rem[10:6] <= d_w[10:6];
			if (rq_pop_sl[17]) begin
				rem_lo_bg  <= d_w[2:0];
				rem_hi4_rg <= |d_w[16:4];
				rem3_rg    <= d_w[3];
				rem_lo_bh  <= d_w[2:0];
				rem_hi4_rh <= |d_w[16:4];
				rem3_rh    <= d_w[3];
			end
			if (rq_pop_sl[8]) begin
				rem[16:11]   <= d_w[16:11];
				rem_has_high <= |d_w[16:3];
				rem_hi4_r    <= |d_w[16:4];
			end
			if (rq_pop_sl[4]) begin
				rem_hi4_rb <= |d_w[16:4];
				rem_hi4_rc <= |d_w[16:4];
				rem_hi4_rd <= |d_w[16:4];
				rem_hi4_rx <= |d_w[16:4];
				rem3_rb    <= d_w[3];
				rem3_rc    <= d_w[3];
				rem3_rd    <= d_w[3];
				rem3_rx    <= d_w[3];
			end
			if (rq_pop_sl[30]) begin
				nmax_r <= nmax;
				x[15]  <= d_x[15];
			end
			if (rq_pop_sl[9]) begin
				lines_left[5:0] <= d_nl[5:0];
			end else if (lq_pop_t[0]) begin
				lines_left[5:0] <= ll_dec[5:0];
			end
			if (rq_pop_sl[14]) begin
				fmt_mode_r[9:5] <= fmt_mode_w[9:5];
				x[12:11]        <= d_x[12:11];
			end
			if (rq_pop_sl[10]) begin
				lines_left[11:6] <= d_nl[11:6];
			end else if (lq_pop_t[2]) begin
				lines_left[11:6] <= ll_dec[11:6];
			end
			if (rq_pop_sl[15]) begin
				fmt_mode_r[4:0]  <= fmt_mode_w[4:0];
				x[14:13]         <= d_x[14:13];
			end
			if (rq_pop_sl[11]) begin
				lines_left[16:12] <= d_nl[16:12];
				lines_left_nz     <= (d_nl != 17'd0);
				ptr               <= d_off;
				head              <= 1'b0;
			end else begin
				if (lq_pop_t[1]) begin
					lines_left[16:12] <= ll_dec[16:12];
					lines_left_nz     <= |lines_left[16:1];
				end
				if (drop_both_p[8]) head <= 1'b0;
				else if (shift_win_p[8]) head <= ~head;
			end
			if (rq_pop_sl[12]) begin
				psl_oh_r[19:15] <= {(psl == 3'd4), (psl == 3'd3), (psl == 3'd2), (psl == 3'd1), (psl == 3'd0)};
				psl_r           <= psl;
				tiled_da_r[5:4] <= {2{tiled}};
			end
			if (rq_pop_sl[29]) psl_r_rep <= {3{psl}};
			if (rq_pop_sl[13]) begin
				sh4_r      <= sh4;
				fmt_slow_r <= fmt_slow_w;
			end

			if (setup_v_sl[0]) begin
				daddr_ls_lin_r <= daddr_ls_init;
				nmax_is2_r[1]  <= (nmax_r == 3'd2);
				nmax_is2_r[2]  <= (nmax_r == 3'd2);
				nmax_is2_r[3]  <= (nmax_r == 3'd2);
				nmax_is1_rc    <= (nmax_r == 3'd1);
				nmax_is1_rd    <= (nmax_r == 3'd1);
			end
			if (setup_v_sl[1]) begin
				line_px_m1_r  <= line_px_m1_w;
				line_px_m1_1b <= line_px_m1_w[1];
				lpm1_ge7_r    <= |line_px_m1_w[5:2];
				lpm1_eq3_r    <= !(|line_px_m1_w[5:2]) && line_px_m1_w[1];
				nmax_is1_r    <= (nmax_r == 3'd1);
				nmax_is1_rb   <= (nmax_r == 3'd1);
				nmax_is2_r[0] <= (nmax_r == 3'd2);
			end
			if (setup_v_sl[2])  begin sh4_r_rep[5:0]  <= {2{sh4_r}}; psl_oh_gbm2[14:10] <= psl_dec_r1; end
			if (setup_v_sl[23]) begin sh4_r_rep[11:6] <= {2{sh4_r}}; psl_oh_gbm2[9:5]   <= psl_dec_r0; end
			if (setup_v_sl[3])  tiled_rep[7:0]  <= {8{tiled}};
			if (setup_v_sl[4]) begin
				p_psl_r        <= psl_r_rep[5:3];
				p_is_s0        <= ds_s1_en || (fmt != 3'd0 && fmt != 3'd1 && fmt != 3'd6 && fmt != 3'd7);
				p_fmt_r        <= fmt;
				psl_oh_gbm2[19:15] <= psl_dec_r1;
			end
			if (setup_v_sl[16]) begin
				drow_hi_p1_r <= drow_hi_p1_w;
				xb_ev_lo_r   <= {psl_dec_r2[4], (psl_dec_r2[3] | psl_dec_r2[2]), (psl_dec_r2[1] | psl_dec_r2[0])};
			end
			if (setup_v_sl[5])  slow_t <= {12{fmt_slow_w}};
			if (setup_v_sl[6])  ptr_m[0 +: 2*LS]    <= {2{ptr}};
			if (setup_v_sl[7])  ptr_m[2*LS +: 2*LS] <= {2{ptr}};
			if (setup_v_sl[17]) psl_oh_r[4:0]       <= psl_dec_r;
			if (setup_v_sl[18]) psl_oh_r[9:5]       <= psl_dec_r;
			if (setup_v_sl[19]) lines_left_nz_t[5:0]  <= {6{lines_left_nz}};
			if (setup_v_sl[20]) lines_left_nz_t[11:6] <= {6{lines_left_nz}};
			if (setup_v_sl[21]) px_in_line_r          <= daddr_ls_init_px;
			if (setup_v_sl[22]) begin
				xb_ev_hi_r <= {psl_dec_r2[4], (psl_dec_r2[3] | psl_dec_r2[2]), (psl_dec_r2[1] | psl_dec_r2[0])};
				xb_odd_r   <= {4{psl_dec_r2[3] | psl_dec_r2[1]}};
			end
			if (setup_v_sl[24]) fmt_mode_sl[0*10 +: 10]  <= fmt_mode_r;
			if (setup_v_sl[25]) fmt_mode_sl[1*10 +: 10]  <= fmt_mode_r;
			if (setup_v_sl[26]) fmt_mode_sl[2*10 +: 10]  <= fmt_mode_r;
			if (setup_v_sl[27]) fmt_mode_sl[3*10 +: 10]  <= fmt_mode_r;
			if (setup_v_sl[28]) fmt_mode_sl[4*10 +: 10]  <= fmt_mode_r;
			if (setup_v_sl[29]) fmt_mode_sl[5*10 +: 10]  <= fmt_mode_r;
			if (setup_v_sl[30]) fmt_mode_sl[6*10 +: 10]  <= fmt_mode_r;
			if (setup_v_sl[31]) fmt_mode_sl[7*10 +: 10]  <= fmt_mode_r;
			if (setup_v_sl[32]) fmt_mode_sl[8*10 +: 10]  <= fmt_mode_r;
			if (setup_v_sl[33]) fmt_mode_sl[9*10 +: 10]  <= fmt_mode_r;
			if (setup_v_sl[34]) fmt_mode_sl[10*10 +: 10] <= fmt_mode_r;
			if (setup_v_sl[35]) fmt_mode_sl[11*10 +: 10] <= fmt_mode_r;
			if (setup_v_sl[36]) begin psl_oh_r[14:10] <= psl_dec_r0; line_px_m1_1c <= line_px_m1_w[1]; end
			if (setup_v_sl[37]) begin line_px_m1_1d <= line_px_m1_w[1]; psl_oh_gbm2[4:0] <= psl_dec_r0; end
			if (setup_v_sl[38]) psl_oh_gb[4:0]    <= psl_dec_r0;
			if (setup_v_sl[39]) psl_oh_gb[9:5]    <= psl_dec_r0;
			if (setup_v_sl[40]) psl_oh_gb[14:10]  <= psl_dec_r1;
			if (setup_v_sl[41]) psl_oh_gb[19:15]  <= psl_dec_r1;
			if (setup_v_sl[42]) psl_oh_gb2[4:0]   <= psl_dec_r;
			if (setup_v_sl[43]) psl_oh_gb2[9:5]   <= psl_dec_r;
			if (setup_v_sl[44]) psl_oh_gb2[14:10] <= psl_dec_r2;
			if (setup_v_sl[45]) psl_oh_gb2[19:15] <= psl_dec_r2;
			if (setup_v_sl[46]) psl_oh_gb3[4:0]   <= psl_dec_r;
			if (setup_v_sl[47]) psl_oh_gb3[9:5]   <= psl_dec_r;
			if (setup_v_sl[48]) psl_oh_gb3[14:10] <= psl_dec_r2;
			if (setup_v_sl[49]) psl_oh_gb3[19:15] <= psl_dec_r2;
			if (setup_v_sl[50]) begin psl_oh_gbm[4:0]   <= psl_dec_r0; psl_oh_gbm[9:5]   <= psl_dec_r0; end
			if (setup_v_sl[51]) begin psl_oh_gbm[14:10] <= psl_dec_r1; psl_oh_gbm[19:15] <= psl_dec_r1; end

			if (setup_v2_sl[12]) ptr_tree[16*LS +: LS] <= ptr_m[0*LS +: LS];
			if (setup_v2_sl[13]) ptr_tree[17*LS +: LS] <= ptr_m[0*LS +: LS];
			if (setup_v2_sl[14]) ptr_tree[18*LS +: LS] <= ptr_m[0*LS +: LS];
			if (setup_v2_sl[15]) ptr_tree[19*LS +: LS] <= ptr_m[0*LS +: LS];
			if (setup_v2_sl[16]) ptr_tree[20*LS +: LS] <= ptr_m[2*LS +: LS];
			if (setup_v2_sl[17]) ptr_tree[21*LS +: LS] <= ptr_m[2*LS +: LS];
			if (setup_v2_sl[18]) ptr_tree[22*LS +: LS] <= ptr_m[2*LS +: LS];
			if (setup_v2_sl[19]) ptr_tree[23*LS +: LS] <= ptr_m[2*LS +: LS];
			if (setup_v2_sl[0])  ptr_tree[24*LS +: LS] <= ptr_m[1*LS +: LS];
			if (setup_v2_sl[1])  ptr_tree[25*LS +: LS] <= ptr_m[1*LS +: LS];
			if (setup_v2_sl[2])  ptr_tree[26*LS +: LS] <= ptr_m[1*LS +: LS];
			if (setup_v2_sl[3])  ptr_tree[27*LS +: LS] <= ptr_m[1*LS +: LS];
			if (setup_v2_cand[0])  begin sg_geB_r[0]  <= sg_sum_init_v[0*(LS-1)+LS-2];  sg_slo_r[0*(LS-2)  +: LS-2] <= sg_sum_init_v[0*(LS-1)  +: LS-2]; n2_geB_r[0]  <= n2_sum_init_v[0*(LS-1)+LS-2];  n2_slo_r[0*(LS-2)  +: LS-2] <= n2_sum_init_v[0*(LS-1)  +: LS-2]; end
			if (setup_v2_cand[1])  begin sg_geB_r[1]  <= sg_sum_init_v[1*(LS-1)+LS-2];  sg_slo_r[1*(LS-2)  +: LS-2] <= sg_sum_init_v[1*(LS-1)  +: LS-2]; n2_geB_r[1]  <= n2_sum_init_v[1*(LS-1)+LS-2];  n2_slo_r[1*(LS-2)  +: LS-2] <= n2_sum_init_v[1*(LS-1)  +: LS-2]; end
			if (setup_v2_cand[2])  begin sg_geB_r[2]  <= sg_sum_init_v[2*(LS-1)+LS-2];  sg_slo_r[2*(LS-2)  +: LS-2] <= sg_sum_init_v[2*(LS-1)  +: LS-2]; n2_geB_r[2]  <= n2_sum_init_v[2*(LS-1)+LS-2];  n2_slo_r[2*(LS-2)  +: LS-2] <= n2_sum_init_v[2*(LS-1)  +: LS-2]; end
			if (setup_v2_cand[3])  begin sg_geB_r[3]  <= sg_sum_init_v[3*(LS-1)+LS-2];  sg_slo_r[3*(LS-2)  +: LS-2] <= sg_sum_init_v[3*(LS-1)  +: LS-2]; n2_geB_r[3]  <= n2_sum_init_v[3*(LS-1)+LS-2];  n2_slo_r[3*(LS-2)  +: LS-2] <= n2_sum_init_v[3*(LS-1)  +: LS-2]; end
			if (setup_v2_cand[4])  begin sg_geB_r[4]  <= sg_sum_init_v[4*(LS-1)+LS-2];  sg_slo_r[4*(LS-2)  +: LS-2] <= sg_sum_init_v[4*(LS-1)  +: LS-2]; n2_geB_r[4]  <= n2_sum_init_v[4*(LS-1)+LS-2];  n2_slo_r[4*(LS-2)  +: LS-2] <= n2_sum_init_v[4*(LS-1)  +: LS-2]; end
			if (setup_v2_cand[5])  begin sg_geB_r[5]  <= sg_sum_init_v[5*(LS-1)+LS-2];  sg_slo_r[5*(LS-2)  +: LS-2] <= sg_sum_init_v[5*(LS-1)  +: LS-2]; n2_geB_r[5]  <= n2_sum_init_v[5*(LS-1)+LS-2];  n2_slo_r[5*(LS-2)  +: LS-2] <= n2_sum_init_v[5*(LS-1)  +: LS-2]; end
			if (setup_v2_cand[6])  begin sg_geB_r[6]  <= sg_sum_init_v[6*(LS-1)+LS-2];  sg_slo_r[6*(LS-2)  +: LS-2] <= sg_sum_init_v[6*(LS-1)  +: LS-2]; n2_geB_r[6]  <= n2_sum_init_v[6*(LS-1)+LS-2];  n2_slo_r[6*(LS-2)  +: LS-2] <= n2_sum_init_v[6*(LS-1)  +: LS-2]; end
			if (setup_v2_cand[7])  begin sg_geB_r[7]  <= sg_sum_init_v[7*(LS-1)+LS-2];  sg_slo_r[7*(LS-2)  +: LS-2] <= sg_sum_init_v[7*(LS-1)  +: LS-2]; n2_geB_r[7]  <= n2_sum_init_v[7*(LS-1)+LS-2];  n2_slo_r[7*(LS-2)  +: LS-2] <= n2_sum_init_v[7*(LS-1)  +: LS-2]; end
			if (setup_v2_cand[8])  begin sg_geB_r[8]  <= sg_sum_init_v[8*(LS-1)+LS-2];  sg_slo_r[8*(LS-2)  +: LS-2] <= sg_sum_init_v[8*(LS-1)  +: LS-2]; n2_geB_r[8]  <= n2_sum_init_v[8*(LS-1)+LS-2];  n2_slo_r[8*(LS-2)  +: LS-2] <= n2_sum_init_v[8*(LS-1)  +: LS-2]; end
			if (setup_v2_cand[9])  begin sg_geB_r[9]  <= sg_sum_init_v[9*(LS-1)+LS-2];  sg_slo_r[9*(LS-2)  +: LS-2] <= sg_sum_init_v[9*(LS-1)  +: LS-2]; n2_geB_r[9]  <= n2_sum_init_v[9*(LS-1)+LS-2];  n2_slo_r[9*(LS-2)  +: LS-2] <= n2_sum_init_v[9*(LS-1)  +: LS-2]; end
			if (setup_v2_cand[10]) begin sg_geB_r[10] <= sg_sum_init_v[10*(LS-1)+LS-2]; sg_slo_r[10*(LS-2) +: LS-2] <= sg_sum_init_v[10*(LS-1) +: LS-2]; n2_geB_r[10] <= n2_sum_init_v[10*(LS-1)+LS-2]; n2_slo_r[10*(LS-2) +: LS-2] <= n2_sum_init_v[10*(LS-1) +: LS-2]; end
			if (setup_v2_cand[11]) begin sg_geB_r[11] <= sg_sum_init_v[11*(LS-1)+LS-2]; sg_slo_r[11*(LS-2) +: LS-2] <= sg_sum_init_v[11*(LS-1) +: LS-2]; n2_geB_r[11] <= n2_sum_init_v[11*(LS-1)+LS-2]; n2_slo_r[11*(LS-2) +: LS-2] <= n2_sum_init_v[11*(LS-1) +: LS-2]; end
			if (setup_v2_cand[12]) begin sg_geB_r[12] <= sg_sum_init_v[12*(LS-1)+LS-2]; sg_slo_r[12*(LS-2) +: LS-2] <= sg_sum_init_v[12*(LS-1) +: LS-2]; n2_geB_r[12] <= n2_sum_init_v[12*(LS-1)+LS-2]; n2_slo_r[12*(LS-2) +: LS-2] <= n2_sum_init_v[12*(LS-1) +: LS-2]; end
			if (setup_v2_cand[13]) begin sg_geB_r[13] <= sg_sum_init_v[13*(LS-1)+LS-2]; sg_slo_r[13*(LS-2) +: LS-2] <= sg_sum_init_v[13*(LS-1) +: LS-2]; n2_geB_r[13] <= n2_sum_init_v[13*(LS-1)+LS-2]; n2_slo_r[13*(LS-2) +: LS-2] <= n2_sum_init_v[13*(LS-1) +: LS-2]; end
			if (setup_v2_cand[14]) begin sg_geB_r[14] <= sg_sum_init_v[14*(LS-1)+LS-2]; sg_slo_r[14*(LS-2) +: LS-2] <= sg_sum_init_v[14*(LS-1) +: LS-2]; n2_geB_r[14] <= n2_sum_init_v[14*(LS-1)+LS-2]; n2_slo_r[14*(LS-2) +: LS-2] <= n2_sum_init_v[14*(LS-1) +: LS-2]; end
			if (setup_v2_cand[15]) begin sg_geB_r[15] <= sg_sum_init_v[15*(LS-1)+LS-2]; sg_slo_r[15*(LS-2) +: LS-2] <= sg_sum_init_v[15*(LS-1) +: LS-2]; n2_geB_r[15] <= n2_sum_init_v[15*(LS-1)+LS-2]; n2_slo_r[15*(LS-2) +: LS-2] <= n2_sum_init_v[15*(LS-1) +: LS-2]; end
			if (setup_v2_sl[20]) begin
				n_geom_init_r        <= n_geom_init;
				ptr_tree[14*LS +: 3] <= ptr_m[3*LS +: 3];
				ptr_tree_b[14*LS +: 3] <= ptr_m[3*LS +: 3];
			end
			if (setup_v2_sl[21]) begin
				n2_init_cand_r   <= n2_init_cand_w;
				xb_init_r[22:21] <= xb_init_w[22:21];
			end
			if (setup_v2_sl[22]) begin
				sg_init_cand_r            <= sg_init_cand_w;
				ptr_tree[14*LS+3 +: LS-3] <= ptr_m[3*LS+3 +: LS-3];
				ptr_tree_b[14*LS+3 +: LS-3] <= ptr_m[3*LS+3 +: LS-3];
			end
			if (setup_v2_sl[23]) begin
				tw_init_cand_r        <= tw_init_cand_w;
				ptr_tree[15*LS +: 3]  <= ptr_m[3*LS +: 3];
				ptr_tree_b[15*LS +: 3] <= ptr_m[3*LS +: 3];
			end
			if (setup_v2_sl[34]) tw_init_cand_rb <= tw_init_cand_w;
			if (setup_v2_sl[30]) begin
				room_l_init_r             <= room_l_init;
				ptr_tree[15*LS+3 +: LS-3] <= ptr_m[3*LS+3 +: LS-3];
				ptr_tree_b[15*LS+3 +: LS-3] <= ptr_m[3*LS+3 +: LS-3];
			end
			if (setup_v2_sl[24]) gb_m1_r_v[6:0]       <= gb_m1_init_k[1];
			if (setup_v2_sl[25]) gb_m1_r_v[13:7]      <= gb_m1_init_k[2];
			if (setup_v2_sl[26]) gb_m1_r_v[20:14]     <= gb_m1_init_k[3];
			if (setup_v2_sl[27]) gb_m1_r_v[27:21]     <= gb_m1_init_k[4];
			if (setup_v2_sl[28]) begin
				m1_in_line_a <= m1_init_w;
				m1_ge8_r     <= |m1_init_w[5:3];
			end
			if (setup_v2_sl[32]) begin
				m1_in_line_b <= m1_init_w;
				m1_ge8_rb    <= |m1_init_w[5:3];
			end
			if (setup_v2_sl[4])  gb_r_vb[6:0]    <= gb_init_k[1];
			if (setup_v2_sl[5])  gb_r_vb[13:7]   <= gb_init_k[2];
			if (setup_v2_sl[6])  gb_r_vb[20:14]  <= gb_init_k[3];
			if (setup_v2_sl[7])  gb_r_vb[27:21]  <= gb_init_k[4];
			if (setup_v2_sl[64]) ng_init_k_r[3:0]   <= ng_init_k_w[3:0];
			if (setup_v2_sl[65]) ng_init_k_r[7:4]   <= ng_init_k_w[7:4];
			if (setup_v2_sl[66]) ng_init_k_r[11:8]  <= ng_init_k_w[11:8];
			if (setup_v2_sl[67]) ng_init_k_r[15:12] <= ng_init_k_w[15:12];
			if (setup_v2_sl[35]) gb_r_v1[6:0]    <= gb_init_k[1];
			if (setup_v2_sl[59]) gb_r_v1[13:7]   <= gb_init_k[2];
			if (setup_v2_sl[60]) gb_r_v1[20:14]  <= gb_init_k[3];
			if (setup_v2_sl[63]) gb_r_v1[27:21]  <= gb_init_k[4];
			if (setup_v2_sl[36]) gb_r_v[6:0]     <= gb_init_k[1];
			if (setup_v2_sl[37]) gb_r_v[13:7]    <= gb_init_k[2];
			if (setup_v2_sl[61]) gb_r_v[20:14]   <= gb_init_k[3];
			if (setup_v2_sl[62]) gb_r_v[27:21]   <= gb_init_k[4];
			if (setup_v2_sl[8])  gb_r_v1b[6:0]   <= gb_init_k[1];
			if (setup_v2_sl[9])  gb_r_v1b[13:7]  <= gb_init_k[2];
			if (setup_v2_sl[29]) n_geom_init_rb <= n_geom_init;
			if (setup_v2_sl[33]) begin
				n_geom_init_rc   <= n_geom_init;
				n_geom_init_oh_c <= n_geom_init_oh_w;
			end
			if (setup_v2_sl[10]) gb_r_v1b[20:14] <= gb_init_k[3];
			if (setup_v2_sl[31]) tiled_rep[15:8] <= {8{tiled_rep[0]}};
			if (setup_v2_sl[11]) gb_r_v1b[27:21] <= gb_init_k[4];
			if (setup_v2_sl[12]) gb_r_v1c[6:0]   <= gb_init_k[1];
			if (setup_v2_sl[13]) gb_r_v1c[13:7]  <= gb_init_k[2];
			if (setup_v2_sl[14]) gb_r_v1c[20:14] <= gb_init_k[3];
			if (setup_v2_sl[15]) gb_r_v1c[27:21] <= gb_init_k[4];
			if (setup_v2_sl[38]) grp_nb_r_v[4:0]      <= grp_nb_init_k[1];
			if (setup_v2_sl[39]) grp_nb_r_v[9:5]      <= grp_nb_init_k[2];
			if (setup_v2_sl[42]) grp_nb_r_v[14:10]    <= grp_nb_init_k[3];
			if (setup_v2_sl[43]) grp_nb_r_v[19:15]    <= grp_nb_init_k[4];
			if (setup_v2_sl[41]) xb_init_r[6:0]       <= xb_init_w[6:0];
			if (setup_v2_sl[45]) xb_init_r[13:7]      <= xb_init_w[13:7];
			if (setup_v2_sl[46]) xb_init_r[20:14]     <= xb_init_w[20:14];
			if (setup_v2_sl[40]) begin ptr_tree[0*LS +: LS]  <= ptr_m[0*LS +: LS]; ptr_tree_b[0*LS +: LS]  <= ptr_m[0*LS +: LS]; end
			if (setup_v2_sl[44]) begin ptr_tree[1*LS +: LS]  <= ptr_m[0*LS +: LS]; ptr_tree_b[1*LS +: LS]  <= ptr_m[0*LS +: LS]; end
			if (setup_v2_sl[47]) begin ptr_tree[2*LS +: LS]  <= ptr_m[0*LS +: LS]; ptr_tree_b[2*LS +: LS]  <= ptr_m[0*LS +: LS]; end
			if (setup_v2_sl[48]) begin ptr_tree[3*LS +: LS]  <= ptr_m[0*LS +: LS]; ptr_tree_b[3*LS +: LS]  <= ptr_m[0*LS +: LS]; end
			if (setup_v2_sl[49]) begin ptr_tree[4*LS +: LS]  <= ptr_m[1*LS +: LS]; ptr_tree_b[4*LS +: LS]  <= ptr_m[1*LS +: LS]; end
			if (setup_v2_sl[50]) begin ptr_tree[5*LS +: LS]  <= ptr_m[1*LS +: LS]; ptr_tree_b[5*LS +: LS]  <= ptr_m[1*LS +: LS]; end
			if (setup_v2_sl[51]) begin ptr_tree[6*LS +: LS]  <= ptr_m[1*LS +: LS]; ptr_tree_b[6*LS +: LS]  <= ptr_m[1*LS +: LS]; end
			if (setup_v2_sl[52]) begin ptr_tree[7*LS +: LS]  <= ptr_m[1*LS +: LS]; ptr_tree_b[7*LS +: LS]  <= ptr_m[1*LS +: LS]; end
			if (setup_v2_sl[53]) begin ptr_tree[8*LS +: LS]  <= ptr_m[2*LS +: LS]; ptr_tree_b[8*LS +: LS]  <= ptr_m[2*LS +: LS]; end
			if (setup_v2_sl[54]) begin ptr_tree[9*LS +: LS]  <= ptr_m[2*LS +: LS]; ptr_tree_b[9*LS +: LS]  <= ptr_m[2*LS +: LS]; end
			if (setup_v2_sl[55]) begin ptr_tree[10*LS +: LS] <= ptr_m[2*LS +: LS]; ptr_tree_b[10*LS +: LS] <= ptr_m[2*LS +: LS]; end
			if (setup_v2_sl[56]) begin ptr_tree[11*LS +: LS] <= ptr_m[2*LS +: LS]; ptr_tree_b[11*LS +: LS] <= ptr_m[2*LS +: LS]; end
			if (setup_v2_sl[57]) begin ptr_tree[12*LS +: LS] <= ptr_m[3*LS +: LS]; ptr_tree_b[12*LS +: LS] <= ptr_m[3*LS +: LS]; end
			if (setup_v2_sl[58]) begin ptr_tree[13*LS +: LS] <= ptr_m[3*LS +: LS]; ptr_tree_b[13*LS +: LS] <= ptr_m[3*LS +: LS]; end

			if (setup_v3_m[0]) begin
				room_l_limit_r <= room_l_init_r;
				n_geom_r       <= n_geom_init_r;
			end else if (fire_ctrl_m[0]) begin
				room_l_limit_r <= room_l_next;
				n_geom_r       <= 3'd4;
			end
			if (setup_v3_m[1])       begin r_n_tree[3:0]    <= {r_n_init_w[0], r_n_init_w}; end
			else if (fire_ctrl_m[1]) begin r_n_tree[3:0]    <= {r_n_next_c[0], r_n_next};   end
			if (setup_v3_m[2])       begin r_n_tree[7:4]    <= {r_n_init_w[1:0], r_n_init_w[2:1]}; end
			else if (fire_ctrl_m[2]) begin r_n_tree[7:4]    <= {r_n_next_b[1:0], r_n_next_b[2:1]};   end
			if (setup_v3_m[3])       begin r_n_tree[11:8]   <= {r_n_init_w, r_n_init_w[2]}; end
			else if (fire_ctrl_m[3]) begin r_n_tree[11:8]   <= {r_n_next_b, r_n_next_b[2]};   end
			if (setup_v3_m[4])       begin r_n_tree[15:12]  <= {r_n_init_w[0], r_n_init_w}; end
			else if (fire_ctrl_m[4]) begin r_n_tree[15:12]  <= {r_n_next_c[0],   r_n_next_c};   end
			if (setup_v3_m[5])       begin r_n_tree[19:16]  <= {r_n_init_w[1:0], r_n_init_w[2:1]}; end
			else if (fire_ctrl_m[5]) begin r_n_tree[19:16]  <= {r_n_next_c[1:0],   r_n_next_c[2:1]};   end
			if (setup_v3_m[6])       begin r_n_tree[23:20]  <= {r_n_init_w, r_n_init_w[2]}; end
			else if (fire_ctrl_m[6]) begin r_n_tree[23:20]  <= {r_n_next_c,   r_n_next_c[2]};   end
			if (setup_v3_m[7])       begin r_n_tree[27:24] <= {r_n_init_wb[0], r_n_init_wb}; end
			else if (fire_ctrl_m[7]) begin r_n_tree[27:24] <= {r_n_next_b[0],   r_n_next_b};   end
			if (setup_v3_m[8])       begin r_n_tree[31:28] <= {r_n_init_wb[1:0], r_n_init_wb[2:1]}; end
			else if (fire_ctrl_m[8]) begin r_n_tree[31:28] <= {r_n_next_b[1:0],   r_n_next_b[2:1]};   end
			if (setup_v3_m[9])       begin r_n_tree[35:32] <= {r_n_init_wb, r_n_init_wb[2]}; end
			else if (fire_ctrl_m[9]) begin r_n_tree[35:32] <= {r_n_next_b,   r_n_next_b[2]};   end
			if (setup_v3_m[10])       begin r_n_tree[39:36] <= {r_n_init_wb[0], r_n_init_wb}; end
			else if (fire_ctrl_m[10]) begin r_n_tree[39:36] <= {r_n_next_b[0],   r_n_next_b};   end
			if (setup_v3_m[11])       begin r_n_tree[43:40] <= {r_n_init_wb[1:0], r_n_init_wb[2:1]}; end
			else if (fire_ctrl_m[11]) begin r_n_tree[43:40] <= {r_n_next_b[1:0],   r_n_next_b[2:1]};   end
			if (setup_v3_m[12])       begin r_n_tree[47:44] <= {r_n_init_wb, r_n_init_wb[2]}; end
			else if (fire_ctrl_m[12]) begin r_n_tree[47:44] <= {r_n_next_b,   r_n_next_b[2]};   end

			if (setup_v3_m[13])       r_n_oh_tree[3:0]   <= r_n_init_oh;
			else if (fire_ctrl_m[13]) r_n_oh_tree[3:0]   <= r_n_next_oh;
			if (setup_v3_m[14])       r_n_oh_tree[7:4]   <= r_n_init_oh;
			else if (fire_ctrl_m[14]) r_n_oh_tree[7:4]   <= r_n_next_oh;
			if (setup_v3_m[15])       r_n_oh_tree[11:8]  <= r_n_init_oh;
			else if (fire_ctrl_m[15]) r_n_oh_tree[11:8]  <= r_n_next_oh;
			if (setup_v3_m[16])       r_n_oh_tree[15:12] <= r_n_init_oh;
			else if (fire_ctrl_m[16]) r_n_oh_tree[15:12] <= r_n_next_oh;
			if (setup_v3_m[68])       r_n_oh_tree[19:16] <= r_n_init_oh;
			else if (fire_ctrl_m[68]) r_n_oh_tree[19:16] <= r_n_next_oh;
			if (setup_v3_m[69])       r_n_oh_tree[23:20] <= r_n_init_oh;
			else if (fire_ctrl_m[69]) r_n_oh_tree[23:20] <= r_n_next_oh;
			if (setup_v3_m[70])       r_n_oh_tree[27:24] <= r_n_init_oh;
			else if (fire_ctrl_m[70]) r_n_oh_tree[27:24] <= r_n_next_oh;
			if (setup_v3_m[71])       r_n_oh_tree[31:28] <= r_n_init_oh_b;
			else if (fire_ctrl_m[71]) r_n_oh_tree[31:28] <= r_n_next_oh;
			if (setup_v3_m[72])       r_n_oh_tree[35:32] <= r_n_init_oh_b;
			else if (fire_ctrl_m[72]) r_n_oh_tree[35:32] <= r_n_next_oh;
			if (setup_v3_m[64])       r_n_oh_tree[39:36] <= r_n_init_oh_b;
			else if (fire_ctrl_m[64]) r_n_oh_tree[39:36] <= r_n_next_oh_b;
			if (setup_v3_m[65])       r_n_oh_tree[43:40] <= r_n_init_oh_b;
			else if (fire_ctrl_m[65]) r_n_oh_tree[43:40] <= r_n_next_oh_b;
			if (setup_v3_m[66])       r_n_oh_tree[47:44] <= r_n_init_oh_b;
			else if (fire_ctrl_m[66]) r_n_oh_tree[47:44] <= r_n_next_oh_b;
			if (setup_v3_m[67])       r_n_oh_tree[51:48] <= r_n_init_oh_b;
			else if (fire_ctrl_m[67]) r_n_oh_tree[51:48] <= r_n_next_oh_b;
			if (setup_v3_m[104])       r_n_oh_tree[55:52] <= r_n_init_oh_c;
			else if (fire_ctrl_m[104]) r_n_oh_tree[55:52] <= r_n_next_oh_b;
			if (setup_v3_m[104])       r_n_oh_tree[71:68] <= r_n_init_oh_c;
			else if (fire_ctrl_m[104]) r_n_oh_tree[71:68] <= r_n_next_oh_b;
			if (setup_v3_m[105])       r_n_oh_tree[59:56] <= r_n_init_oh_c;
			else if (fire_ctrl_m[105]) r_n_oh_tree[59:56] <= r_n_next_oh_b;
			if (setup_v3_m[106])       r_n_oh_tree[63:60] <= r_n_init_oh_c;
			else if (fire_ctrl_m[106]) r_n_oh_tree[63:60] <= r_n_next_oh_b;
			if (setup_v3_m[107])       r_n_oh_tree[67:64] <= r_n_init_oh_c;
			else if (fire_ctrl_m[107]) r_n_oh_tree[67:64] <= r_n_next_oh_b;
			if (setup_v3_m[108])       r_n_oh_tree[75:72] <= r_n_init_oh_c;
			else if (fire_ctrl_m[108]) r_n_oh_tree[75:72] <= r_n_next_oh_b;
			if (setup_v3_m[109])       r_n_oh_tree[79:76] <= r_n_init_oh_c;
			else if (fire_ctrl_m[109]) r_n_oh_tree[79:76] <= r_n_next_oh;
			if (setup_v3_m[110])       r_n_oh_tree[83:80] <= r_n_init_oh_c;
			else if (fire_ctrl_m[110]) r_n_oh_tree[83:80] <= r_n_next_oh_b;
			if (setup_v3_m[111])       r_n_oh_tree[87:84] <= r_n_init_oh_c;
			else if (fire_ctrl_m[111]) r_n_oh_tree[87:84] <= r_n_next_oh;
			if (setup_v3_m[112])       r_n_oh_tree[91:88] <= r_n_init_oh_c;
			else if (fire_ctrl_m[112]) r_n_oh_tree[91:88] <= r_n_next_oh_b;
			if (setup_v3_m[127])       r_n_oh_tree[95:92] <= r_n_init_oh_c;
			else if (fire_ctrl_m[127]) r_n_oh_tree[95:92] <= r_n_next_oh_b;
			if (setup_v3_m[105])       x_c2_lo_r <= x_c2_init_w;
			else if (fire_ctrl_m[105]) x_c2_lo_r <= x_c2_next_w;
			if (setup_v3_m[106])       x_c2_hi_r <= x_c2_init_w;
			else if (fire_ctrl_m[106]) x_c2_hi_r <= x_c2_next_w;

			if (setup_v3_m[17]) begin
				r_n          <= r_n_init_w;
				r_last_group <= r_last_init_w;
			end else if (fire_ctrl_m[17]) begin
				r_n          <= r_n_next;
				r_last_group <= r_last_grp_next;
			end
			if (setup_v3_m[18])       r_n_oh <= r_n_init_oh_b;
			else if (fire_ctrl_m[18]) r_n_oh <= r_n_next_oh;
			if (setup_v3_m[19])        r_last_group_t[5:0]  <= {6{r_last_init_w}};
			else if (fire_ctrl_m[19])  r_last_group_t[5:0]  <= {6{r_last_grp_nx_a}};
			if (setup_v3_m[20])        r_last_group_t[11:6] <= {6{r_last_init_w}};
			else if (fire_ctrl_m[20])  r_last_group_t[11:6] <= {6{r_last_grp_nx_b}};
			if (setup_v3_m[125])       r_last_group_m[5:0]  <= {6{r_last_init_w}};
			else if (fire_ctrl_m[125]) r_last_group_m[5:0]  <= {6{r_last_grp_nx_c}};
			if (setup_v3_m[126])       r_last_group_m[11:6] <= {6{r_last_init_w}};
			else if (fire_ctrl_m[126]) r_last_group_m[11:6] <= {6{r_last_grp_nx_d}};

			if (setup_v3_m[48])        need2_cand_r[3:0]   <= n2_init_cand_r;
			else if (fire_ctrl_m[48])  need2_cand_r[3:0]   <= n2_next_cand_wa;
			if (setup_v3_m[49])        need2_cand_r[7:4]   <= n2_init_cand_r;
			else if (fire_ctrl_m[49])  need2_cand_r[7:4]   <= n2_next_cand_wa;
			if (setup_v3_m[50])        need2_cand_r[11:8]  <= n2_init_cand_r;
			else if (fire_ctrl_m[50])  need2_cand_r[11:8]  <= n2_next_cand_wa;
			if (setup_v3_m[51])        need2_cand_r[15:12] <= n2_init_cand_r;
			else if (fire_ctrl_m[51])  need2_cand_r[15:12] <= n2_next_cand_wb;
			if (setup_v3_m[113])       need2_cand_r[19:16] <= n2_init_cand_r;
			else if (fire_ctrl_m[113]) need2_cand_r[19:16] <= n2_next_cand_wb;
			if (setup_v3_m[114])       need2_cand_r[23:20] <= n2_init_cand_r;
			else if (fire_ctrl_m[114]) need2_cand_r[23:20] <= n2_next_cand_wb;
			if (setup_v3_m[52])        shift_ge_cand_r[3:0]   <= sg_init_cand_r;
			else if (fire_ctrl_m[52])  shift_ge_cand_r[3:0]   <= sg_next_cand_w;
			if (setup_v3_m[53])        shift_ge_cand_r[7:4]   <= sg_init_cand_r;
			else if (fire_ctrl_m[53])  shift_ge_cand_r[7:4]   <= sg_next_cand_w;
			if (setup_v3_m[54])        shift_ge_cand_r[11:8]  <= sg_init_cand_r;
			else if (fire_ctrl_m[54])  shift_ge_cand_r[11:8]  <= sg_next_cand_w;
			if (setup_v3_m[55])        shift_ge_cand_r[15:12] <= sg_init_cand_r;
			else if (fire_ctrl_m[55])  shift_ge_cand_r[15:12] <= sg_next_cand_w;
			if (setup_v3_m[115])       shift_ge_cand_r[19:16] <= sg_init_cand_r;
			else if (fire_ctrl_m[115]) shift_ge_cand_r[19:16] <= sg_next_cand_w;
			if (setup_v3_m[116])       shift_ge_cand_r[23:20] <= sg_init_cand_r;
			else if (fire_ctrl_m[116]) shift_ge_cand_r[23:20] <= sg_next_cand_w;
			if (setup_v3_m[73])        two_used_cand_r[3:0]   <= tw_init_cand_r;
			else if (fire_ctrl_m[73])  two_used_cand_r[3:0]   <= tw_next_cand_w;
			if (setup_v3_m[74])        two_used_cand_r[7:4]   <= tw_init_cand_r;
			else if (fire_ctrl_m[74])  two_used_cand_r[7:4]   <= tw_next_cand_w;
			if (setup_v3_m[75])        two_used_cand_r[11:8]  <= tw_init_cand_r;
			else if (fire_ctrl_m[75])  two_used_cand_r[11:8]  <= tw_next_cand_w;
			if (setup_v3_m[43])        two_used_cand_r[15:12] <= tw_init_cand_r;
			else if (fire_ctrl_m[43])  two_used_cand_r[15:12] <= tw_next_cand_w;
			if (setup_v3_m[117])       two_used_cand_r[19:16] <= tw_init_cand_r;
			else if (fire_ctrl_m[117]) two_used_cand_r[19:16] <= tw_next_cand_w;
			if (setup_v3_m[118])       two_used_cand_r[23:20] <= tw_init_cand_r;
			else if (fire_ctrl_m[118]) two_used_cand_r[23:20] <= tw_next_cand_w;
			if (setup_v3_m[119])       two_used_cand_rb[3:0]   <= tw_init_cand_rb;
			else if (fire_ctrl_m[119]) two_used_cand_rb[3:0]   <= tw_next_cand_w;
			if (setup_v3_m[120])       two_used_cand_rb[7:4]   <= tw_init_cand_rb;
			else if (fire_ctrl_m[120]) two_used_cand_rb[7:4]   <= tw_next_cand_w;
			if (setup_v3_m[121])       two_used_cand_rb[11:8]  <= tw_init_cand_rb;
			else if (fire_ctrl_m[121]) two_used_cand_rb[11:8]  <= tw_next_cand_w;
			if (setup_v3_m[122])       two_used_cand_rb[15:12] <= tw_init_cand_rb;
			else if (fire_ctrl_m[122]) two_used_cand_rb[15:12] <= tw_next_cand_w;
			if (setup_v3_m[123])       two_used_cand_rb[19:16] <= tw_init_cand_rb;
			else if (fire_ctrl_m[123]) two_used_cand_rb[19:16] <= tw_next_cand_w;
			if (setup_v3_m[124])       two_used_cand_rb[23:20] <= tw_init_cand_rb;
			else if (fire_ctrl_m[124]) two_used_cand_rb[23:20] <= tw_next_cand_w;

			if (setup_v3_m[56])       xb_r[5:0]   <= xb_init_r[5:0];
			else if (fire_ctrl_m[56]) xb_r[5:0]   <= xb_next_w[5:0];
			if (setup_v3_m[57])       xb_r[11:6]  <= xb_init_r[11:6];
			else if (fire_ctrl_m[57]) xb_r[11:6]  <= xb_next_w[11:6];
			if (setup_v3_m[58])       xb_r[17:12] <= xb_init_r[17:12];
			else if (fire_ctrl_m[58]) xb_r[17:12] <= xb_next_w[17:12];
			if (setup_v3_m[59])       xb_r[22:18] <= xb_init_r[22:18];
			else if (fire_ctrl_m[59]) xb_r[22:18] <= xb_next_w[22:18];

			if (fire_ctrl_m[21]) begin x[5:0] <= x_next[5:0]; x_lo_b <= x_next[1:0]; end
			if (fire_ctrl_m[22]) x[11:6]   <= x_next[11:6];
			if (fire_ctrl_m[60]) x[16:12]  <= x_next[16:12];
			if (fire_ctrl_m[132]) rem_lo_be <= rem_next[2:0];
			if (fire_ctrl_m[133]) begin
				rem_lo_bh  <= rem_next[2:0];
				rem_hi4_rh <= rem_hi4_next_w;
				rem3_rh    <= rem_next[3];
			end
			if (fire_ctrl_m[23]) rem[5:0]  <= rem_next[5:0];
			if (fire_ctrl_m[24])  rem[11:6]  <= rem_next[11:6];
			if (fire_ctrl_m[127]) begin
				rem_lo_b  <= rem_next[2:0];
				rem_lo_bc <= rem_next[2:0];
			end
			if (fire_ctrl_m[128]) begin
				rem_lo_bd  <= rem_next[2:0];
				rem_hi4_rc <= rem_hi4_next_w;
				rem3_rc    <= rem_next[3];
			end
			if (fire_ctrl_m[129]) begin
				rem_lo_bf  <= rem_next[2:0];
				rem_hi4_rd <= rem_hi4_next_w;
				rem3_rd    <= rem_next[3];
			end
			if (fire_ctrl_m[130]) begin
				rem_lo_bx  <= rem_next[2:0];
				rem_hi4_rx <= rem_hi4_next_w;
				rem3_rx    <= rem_next[3];
			end
			if (fire_ctrl_m[131]) begin
				rem_lo_bg  <= rem_next[2:0];
				rem_hi4_rg <= rem_hi4_next_w;
				rem3_rg    <= rem_next[3];
			end
			if (fire_ctrl_m[61]) rem[16:12] <= rem_next[16:12];
			if (fire_ctrl_m[25]) begin
				rem_has_high <= rem_has_high_next_w;
				rem_hi4_r    <= rem_hi4_next_w;
				rem_hi4_rb   <= rem_hi4_next_w;
				rem3_rb      <= rem_next[3];
				m1_ge8_r     <= m1_ge8_next_w;
				m1_ge8_rb    <= m1_ge8_next_w;
			end
			if (setup_v3_m[100])       ng_k_r[3:0]   <= ng_init_k_r[3:0];
			else if (fire_ctrl_m[100]) ng_k_r[3:0]   <= ng_next_k_w[3:0];
			if (setup_v3_m[101])       ng_k_r[7:4]   <= ng_init_k_r[7:4];
			else if (fire_ctrl_m[101]) ng_k_r[7:4]   <= ng_next_k_w[7:4];
			if (setup_v3_m[102])       ng_k_r[11:8]  <= ng_init_k_r[11:8];
			else if (fire_ctrl_m[102]) ng_k_r[11:8]  <= ng_next_k_w[11:8];
			if (setup_v3_m[103])       ng_k_r[15:12] <= ng_init_k_r[15:12];
			else if (fire_ctrl_m[103]) ng_k_r[15:12] <= ng_next_k_w[15:12];
			if (fire_ctrl_m[62]) m1_in_line_a <= m1_next_w;
			if (fire_ctrl_m[63]) m1_in_line_b <= m1_next_w;

			if (fire_ctrl_m[26]) ptr <= nptr_tree[0*LS +: LS];
			if (fire_ctrl_m[27]) ptr_tree[0*LS +: LS]   <= nptr_tree[0*LS +: LS];
			if (fire_ctrl_m[28]) ptr_tree[1*LS +: LS]   <= nptr_tree[1*LS +: LS];
			if (fire_ctrl_m[29]) ptr_tree[2*LS +: LS]   <= nptr_tree[2*LS +: LS];
			if (fire_ctrl_m[30]) ptr_tree[3*LS +: LS]   <= nptr_tree[3*LS +: LS];
			if (fire_ctrl_m[31]) ptr_tree[4*LS +: LS]   <= nptr_tree[4*LS +: LS];
			if (fire_ctrl_m[32]) ptr_tree[5*LS +: LS]   <= nptr_tree[5*LS +: LS];
			if (fire_ctrl_m[33]) ptr_tree[6*LS +: LS]   <= nptr_tree[6*LS +: LS];
			if (fire_ctrl_m[34]) ptr_tree[7*LS +: LS]   <= nptr_tree[7*LS +: LS];
			if (fire_ctrl_m[35]) ptr_tree[8*LS +: LS]   <= nptr_tree[8*LS +: LS];
			if (fire_ctrl_m[36]) ptr_tree[9*LS +: LS]   <= nptr_tree[9*LS +: LS];
			if (fire_ctrl_m[37]) ptr_tree[10*LS +: LS]  <= nptr_tree[10*LS +: LS];
			if (fire_ctrl_m[38]) ptr_tree[11*LS +: LS]  <= nptr_tree[11*LS +: LS];
			if (fire_ctrl_m[39]) ptr_tree[12*LS +: LS]  <= nptr_tree[12*LS +: LS];
			if (fire_ctrl_m[40]) ptr_tree[13*LS +: LS]  <= nptr_tree[13*LS +: LS];
			if (fire_ctrl_m[41]) ptr_tree[14*LS +: LS]  <= nptr_tree[14*LS +: LS];
			if (fire_ctrl_m[42]) ptr_tree[15*LS +: LS]  <= nptr_tree[15*LS +: LS];
			if (fire_ctrl_m[44]) ptr_tree[16*LS +: LS]  <= nptr_tree[0*LS +: LS];
			if (fire_ctrl_m[45]) ptr_tree[17*LS +: LS]  <= nptr_tree[1*LS +: LS];
			if (fire_ctrl_m[46]) ptr_tree[18*LS +: LS]  <= nptr_tree[2*LS +: LS];
			if (fire_ctrl_m[47]) ptr_tree[19*LS +: LS]  <= nptr_tree[3*LS +: LS];
			if (fire_ctrl_m[76]) ptr_tree[20*LS +: LS]  <= nptr_tree[4*LS +: LS];
			if (fire_ctrl_m[77]) ptr_tree[21*LS +: LS]  <= nptr_tree[5*LS +: LS];
			if (fire_ctrl_m[78]) ptr_tree[22*LS +: LS]  <= nptr_tree[6*LS +: LS];
			if (fire_ctrl_m[79]) ptr_tree[23*LS +: LS]  <= nptr_tree[7*LS +: LS];
			if (fire_ctrl_m[80]) ptr_tree[24*LS +: LS]  <= nptr_tree[8*LS +: LS];
			if (fire_ctrl_m[81]) ptr_tree[25*LS +: LS]  <= nptr_tree[9*LS +: LS];
			if (fire_ctrl_m[82]) ptr_tree[26*LS +: LS]  <= nptr_tree[10*LS +: LS];
			if (fire_ctrl_m[83]) ptr_tree[27*LS +: LS]  <= nptr_tree[11*LS +: LS];
			if (fire_ctrl_m[84])  ptr_tree_b[0*LS +: LS]  <= nptr_tree[0*LS +: LS];
			if (fire_ctrl_m[85])  ptr_tree_b[1*LS +: LS]  <= nptr_tree[1*LS +: LS];
			if (fire_ctrl_m[86])  ptr_tree_b[2*LS +: LS]  <= nptr_tree[2*LS +: LS];
			if (fire_ctrl_m[87])  ptr_tree_b[3*LS +: LS]  <= nptr_tree[3*LS +: LS];
			if (fire_ctrl_m[88])  ptr_tree_b[4*LS +: LS]  <= nptr_tree[4*LS +: LS];
			if (fire_ctrl_m[89])  ptr_tree_b[5*LS +: LS]  <= nptr_tree[5*LS +: LS];
			if (fire_ctrl_m[90])  ptr_tree_b[6*LS +: LS]  <= nptr_tree[6*LS +: LS];
			if (fire_ctrl_m[91])  ptr_tree_b[7*LS +: LS]  <= nptr_tree[7*LS +: LS];
			if (fire_ctrl_m[92])  ptr_tree_b[8*LS +: LS]  <= nptr_tree[8*LS +: LS];
			if (fire_ctrl_m[93])  ptr_tree_b[9*LS +: LS]  <= nptr_tree[9*LS +: LS];
			if (fire_ctrl_m[94])  ptr_tree_b[10*LS +: LS] <= nptr_tree[10*LS +: LS];
			if (fire_ctrl_m[95])  ptr_tree_b[11*LS +: LS] <= nptr_tree[11*LS +: LS];
			if (fire_ctrl_m[96])  ptr_tree_b[12*LS +: LS] <= nptr_tree[12*LS +: LS];
			if (fire_ctrl_m[97])  ptr_tree_b[13*LS +: LS] <= nptr_tree[13*LS +: LS];
			if (fire_ctrl_m[98])  ptr_tree_b[14*LS +: LS] <= nptr_tree[14*LS +: LS];
			if (fire_ctrl_m[99])  ptr_tree_b[15*LS +: LS] <= nptr_tree[15*LS +: LS];

			if (lq_pop_t[3]) lines_left_nz_t[5:0]  <= {6{|lines_left[16:1]}};
			if (lq_pop_t[4]) lines_left_nz_t[11:6] <= {6{|lines_left[16:1]}};

			if (p_in_en0) p_line[13:0]            <= daddr[LS +: 14];
			if (p_in_en1) p_line[LA_W-1:14]       <= daddr[ADDR_W-1:LS+14];
			if (p_in_en2) p_off_rep[0 +: 2*LS]    <= {2{daddr[LS-1:0]}};
			if (p_in_en3) p_off_rep[2*LS +: 2*LS] <= {2{daddr[LS-1:0]}};
			if (p_in_en4) p_off_rep[4*LS +: 2*LS] <= {2{daddr[LS-1:0]}};
			if (p_in_en5) p_off_rep[6*LS +: 2*LS] <= {2{daddr[LS-1:0]}};
			if (p_in_en6) begin p_nb_lo <= grp_nb; p_nb_hi <= grp_nb; end

			if (wr_take_sl[60]) wr_line[8:0]       <= b_line_rep[1*LA_W +: 9];
			if (wr_take_sl[61]) wr_line[17:9]      <= b_line_rep[1*LA_W + 9 +: 9];
			if (wr_take_sl[62]) wr_line[LA_W-1:18] <= b_line_rep[1*LA_W + 18 +: LA_W-18];
			if (a1_en_t[0])     a1_same_m_q        <= a1_take ? eq_a_a1_c[11] : (b_v && eq_a_b_c[11]);
		end
	end

	/* Master valid/state FFs ONLY (unconditional stop gating on D -> port_fo(stop) <= 15). */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			active <= 1'b0; setup_v <= 1'b0; setup_v2 <= 1'b0; setup_v3 <= 1'b0;
			v0 <= 1'b0; v1 <= 1'b0;
			p_v <= 1'b0; p0_v <= 1'b0; p1_v <= 1'b0; p2_v <= 1'b0;
			a_v <= 1'b0; a_pend <= 1'b0; a1_v <= 1'b0; b_v <= 1'b0; wr_valid <= 1'b0;
		end else begin : b_master_nx
			reg nx_active, nx_s1, nx_s2, nx_s3, nx_v0, nx_v1;
			reg nx_pv, nx_p0v, nx_p1v, nx_p2v, nx_av, nx_ap, nx_a1v, nx_bv, nx_wrv;
			reg go_ok, v_s_rest, v_f_rest, pipe_rdy_v, early_en_v, fire_ctrl_v0, fire_ctrl_v1;
			reg nxt_v0_f, nxt_v0_h, nxt_v1_f, nxt_v1_h;
			go_ok     = !stop && !rq_pop;
			nx_s1     = rq_pop;
			nx_s2     = setup_v;
			nx_s3     = setup_v2;
			nx_active = setup_v3 ? 1'b1 : ((fire_ctrl && row_end) ? 1'b0 : active);
			v_s_rest   = !(p0_v || p1_v || p2_v || a_v) && (wr_free || !(a1_v && b_v));
			v_f_rest   = !wr_free && p0_v && p1_v && p2_v && a_v && a1_v && b_v;
			pipe_rdy_v = slow ? (!p_v && v_s_rest) : !(p_v && v_f_rest);
			early_en_v = go_ok && active && v0 && !a_pend && (!need2 || v1);
			fire_ctrl_v0 = early_en_v && pipe_rdy_v;
			fire_ctrl_v1 = early_en_v && pipe_rdy_v;
			nxt_v0_f  = (two_used || row_end) ? 1'b0 : (shift_ge ? (v1 | lq_pop_t[5]) : 1'b1);
			nxt_v0_h  = go_ok && (lq_pop_t[5] ? 1'b1 : v0);
			nxt_v1_f  = (two_used || row_end || shift_ge) ? 1'b0 : (v1 | lq_pop_t[5]);
			nxt_v1_h  = go_ok && ((lq_pop_t[5] && v0) ? 1'b1 : v1);
			nx_v0     = fire_ctrl_v0 ? nxt_v0_f : nxt_v0_h;
			nx_v1     = fire_ctrl_v1 ? nxt_v1_f : nxt_v1_h;
			nx_wrv    = (a1_take && b_v && !a1_same) || (!a1_v && b_v && idle_now && wr_free) || (wr_valid && !wr_ready);
			nx_bv     = a1_take ? 1'b1 : ((!a1_v && b_v && idle_now && wr_free) ? 1'b0 : b_v);
			nx_pv     = (fire_ctrl && !slow) ? 1'b1 : (p0_free ? 1'b0 : p_v);
			nx_p0v    = (p_v  && p0_free) ? 1'b1 : (p1_free ? 1'b0 : p0_v);
			nx_p1v    = (p0_v && p1_free) ? 1'b1 : (p2_free ? 1'b0 : p1_v);
			nx_p2v    = (p1_v && p2_free) ? 1'b1 : (a_free ? 1'b0 : p2_v);
			nx_av     = ((p2_v && a_free) || (a_pend && f_valid)) ? 1'b1 : (a1_free ? 1'b0 : a_v);
			nx_a1v    = (a_v && a1_free) ? 1'b1 : (a1_take ? 1'b0 : a1_v);
			nx_ap     = (fire_ctrl && slow) ? 1'b1 : ((!(p2_v && a_free) && a_pend && f_valid) ? 1'b0 : a_pend);

			active   <= !stop && nx_active;
			setup_v  <= !stop && nx_s1;
			setup_v2 <= !stop && nx_s2;
			setup_v3 <= !stop && nx_s3;
			v0       <= nx_v0;
			v1       <= nx_v1;
			p_v      <= !stop && nx_pv;
			p0_v     <= !stop && nx_p0v;
			p1_v     <= !stop && nx_p1v;
			p2_v     <= !stop && nx_p2v;
			a_v      <= !stop && nx_av;
			a_pend   <= !stop && nx_ap;
			a1_v     <= !stop && nx_a1v;
			b_v      <= !stop && nx_bv;
			wr_valid <= !stop && nx_wrv;
		end
	end

`ifdef RSV_TRACE
	always @(posedge clk)
		if (fire_ctrl)
			$display("%m t=%0t group daddr %h n %0d ptr %0d v %b%b avg %h win0 %h", $time, daddr,
				n, ptr, v0, v1, avg[63:0], win[127:0]);
`endif

	wire unused_ok = &{1'b0, f_ready, lq_ready, win[1023:512], avg_s2b_co_unused,
		ds_p_f75[63:32], ds_ps_f75[15:8], ds_pack_70[127:64], ds_pack_73[127:32],
		ds_p0_en[99:97], ds_p1_en[99:63], p0_en_sl[99:71], p1_en_sl[99:64],
		grp_co_unused, gb_co_unused, row_co_unused, dals_init_co,
		rq_count, cand_init_co_unused,
		lq_fifo_count, lq_cnt_co_unused, px_init_co_unused, p1_end_co_unused, fv_end_co_unused,
		drow_p1_co_unused, x_c3_unused,
		lncnt_co_unused, x_co0, x_co1, dls_c11,
		rem_limit, room_t, room_l_limit_r, daddr_ls_lin_r, tiled_da_r[5:1],
		rq0_v_rep[3:1], rq1_v_rep[3:1], rq_v_pop[7:1], p2_nb_lo, p2_nb_hi, p_nb_hi,
		a_off, sh4_r, n_geom_r, rem_has_high, p_psl_r[2], nmax_r,
		a1_line_rep[12*LA_W-1:LA_W], b_line_rep[12*LA_W-1:LA_W],
		fmt_mode_sl[119:1], p1_fmt0, p1_fmt1, a_px_rep, r_n_tree[47:6], r_n_tree[2:0],
		ptr_tree_pad, v0_t, v1_t, p_v_t, p0_v_t, p1_v_t, p2_v_t, a_v_t, a1_v_t, b_v_t, wr_valid_t, wr_valid_xt,
		b_v_xt, a1_v_xt, p2_free_t, p1_free_t, p0_free_t, a_free_t, a1_free_t, a1_en_t, a1_take_t, wr_take_t,
		p_free_t, p0_en_t, p2_en_t, a_en_p2_t, p_free_sl, active_t, setup_v_t, setup_v2_t, setup_v3_t};
endmodule

`default_nettype wire
