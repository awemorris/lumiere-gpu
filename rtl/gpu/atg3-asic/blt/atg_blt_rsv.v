/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_blt_rsv: the blitter's RESOLVE (BLT_OP[2:0] = 4, docs/ghci.md
 * section 8.2): converts a 4x multisampled source rectangle to one sample
 * per pixel, streaming, through the blitter's AMB port.  It keeps its own
 * copy of the BLT range of STATE (atg_blt_cfg) and runs one resolve per
 * kick (atg_blt routes the kick here when BLT_OP[2] is 1).
 *
 * The source: sample s of pixel (x, y) at SRC_BASE + y SRC_STRIDE + (4 x +
 * s) ps (the multisampled layout of section 12.11, ps of 1 to 16 bytes;
 * the base and the stride lose their bits below 4 ps).  The destination:
 * linear, or 4x4 tiles with BLT_RESOLVE[8] (16- and 32-bit pixels; the
 * bits below ps lost).  The averages (BLT_RESOLVE[7:4], section 8.5):
 * 0 UNORM8 (8, 16, 32 bits), 1 UNORM565 (16), 2 SAMPLE0 (all), 3 SRGB8_A8
 * (32), 4 SFLOAT16 (16, 32, 64), 5 SFLOAT32 (32, 64, 128), 6
 * UNORM2_10_10_10 (32), 7 UNORM1555 (16); atg_blt_avg and atg_blt_favg.
 * The destination rectangle is clipped to [CLIP_MIN, CLIP_MAX) when
 * CLIP_MAX is not 0; the source moves with it.  Anything else (another op,
 * blend, reverse, KEEP, a sample count other than 4, another average or
 * pixel size) is refused at the kick: error of kind OPCODE the next cycle,
 * busy stays 0, no access.
 *
 * The walk: per row, a descriptor to atg_blt_rsv_px (the row's first
 * source byte, its number of source lines, its pixels, the destination
 * row's address), then the reads of the row's source lines, in order.  The
 * one request register holds a request until the MC takes it and takes the
 * next one in the same cycle; atg_blt_rsv_px's writes go before reads.  A
 * read is taken only while the reads in flight, in the register and the
 * lines waiting in atg_blt_rsv_px's FIFO are fewer than its 2^DEPTH_LOG2
 * lines (the responses have no ready; the MC answers a client in order).
 * Source and destination must not overlap (the reads do not wait for the
 * writes).
 *
 * busy is 1 from the kick to done or error.  An error response stops new
 * requests and empties atg_blt_rsv_px (no response is pushed after it);
 * when every request is answered, error of kind AXI.  Under the MC's
 * quiesce the request waits and the walk goes on after it.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_blt_rsv #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter DEPTH_LOG2 = 4,
	parameter MS4 = 1,
	parameter ENABLE_DS_RESOLVE = 0
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,

	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,

	input wire kick,
	output wire busy,
	output reg done,
	output reg error,
	output reg [3:0] error_kind,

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
	input wire rsp_error
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"

	localparam LBITS = LINE_BYTES * 8;
	localparam LS = LINE_SHIFT;
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam RD_W = ADDR_W + 51 + LINE_SHIFT;
	localparam DEPTH = 1 << DEPTH_LOG2;

	/* The BLT state (atg_blt_cfg). */
	wire [1:0] o_op;
	wire o_op2, o_blend, o_rev;
	wire [2:0] o_psl;
	wire [3:0] o_keep;
	wire [8:0] s_resolve;
	wire [31:0] s_ds_resolve;
	wire [16:0] clip_x0, clip_y0, clip_x1, clip_y1, dx, dy;
	wire [31:0] s_src_xy, dbase, dbase_hi, sbase_p, sbase_hi, dstride, sstride_p;
	wire [31:0] unused_rsv_src_slice, unused_rsv_dst_slice;
	wire [15:0] unused_rsv_depth;
	wire [LBITS-1:0] c_fill;
	wire c_ok;

	atg_blt_cfg #(.LINE_BYTES(LINE_BYTES)) cfg (
		.clk(clk), .rst_n(rst_n), .st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.op(o_op), .op2(o_op2), .resolve(s_resolve), .ds_resolve(s_ds_resolve), .blend(o_blend), .rev(o_rev),
		.psl(o_psl), .keep(o_keep), .op_ok(c_ok), .x0(clip_x0), .y0(clip_y0), .x1(clip_x1),
		.y1(clip_y1), .dx(dx), .dy(dy), .src_xy(s_src_xy), .dbase(dbase), .dbase_hi(dbase_hi), .sbase(sbase_p), .sbase_hi(sbase_hi),
		.dstride(dstride), .sstride(sstride_p), .src_slice(unused_rsv_src_slice),
		.dst_slice(unused_rsv_dst_slice), .depth(unused_rsv_depth), .fill_line(c_fill)
	);

	/* The combinations taken: the average's pixel sizes (psl). */
	wire [3:0] o_fmt = {1'b0, s_resolve[7:4] > 4'd7 ? 3'd0 : s_resolve[6:4]};
	reg [4:0] sizes;
	always @(*)
		case (s_resolve[7:4])
		GHCI_RSV_UNORM8: sizes = 5'b00111;
		GHCI_RSV_UNORM565, GHCI_RSV_UNORM1555: sizes = 5'b00010;
		GHCI_RSV_SAMPLE0: sizes = 5'b11111;
		GHCI_RSV_SRGB8_A8, GHCI_RSV_UNORM2_10_10_10: sizes = 5'b00100;
		GHCI_RSV_SFLOAT16: sizes = 5'b01110;
		GHCI_RSV_SFLOAT32: sizes = 5'b11100;
		default: sizes = 5'b00000;
		endcase
	/* GHCI 1.1 Depth/Stencil Resolve (S_BLT_DS_RESOLVE = 9'h1F9): 2-stage pre-decode aligned with atg_blt_cfg (depth <= 8) */
	localparam [8:0] S_BLT_DS_RESOLVE = 9'h1F9;
	wire [2:0] ds_d_mode       = s_ds_resolve[2:0];
	wire [2:0] ds_s_mode       = s_ds_resolve[6:4];
	wire [1:0] ds_aspect       = s_ds_resolve[9:8];
	wire [1:0] ds_samples_log2 = s_ds_resolve[11:10];
	wire [7:0] ds_fmt          = s_ds_resolve[19:12];
	wire       ds_rsv_en       = s_ds_resolve[31];

	reg       p_ds_we, p_rsv_we;
	reg [2:0] p_ds_d_mode, p_ds_s_mode;
	reg [1:0] p_ds_samp;
	reg [7:0] p_ds_fmt;
	reg [3:0] p_rsv_samp;

	reg       r_ds_fmt_ok, r_ds_modes_ok, r_ds_psl_tile_ok;
	reg       r_ds_samp_nz, r_ds_samp_ok, r_ds_samp_ms2;
	reg [2:0] r_ds_fmt_psl;
	reg       r_rsv_samp_ok, r_rsv_samp_ms2;

	reg       w_ds_fmt_ok;
	reg [2:0] w_ds_fmt_psl;
	always @(*) begin
		w_ds_fmt_ok  = 1'b1;
		w_ds_fmt_psl = 3'd2;
		case (p_ds_fmt)
		8'h70: w_ds_fmt_psl = 3'd1; /* D16_UNORM (2B) */
		8'h71: w_ds_fmt_psl = 3'd2; /* X8D24_UNORM_P32 (4B) */
		8'h72: w_ds_fmt_psl = 3'd2; /* D32_SFLOAT (4B) */
		8'h73: w_ds_fmt_psl = 3'd0; /* S8_UINT (1B) */
		8'h74: w_ds_fmt_psl = 3'd2; /* D24_UNORM_S8_UINT (4B) */
		8'h75: w_ds_fmt_psl = 3'd3; /* D32_SFLOAT_S8_UINT (8B) */
		default: w_ds_fmt_ok = 1'b0;
		endcase
	end
	wire w_ds_d_ok = (p_ds_d_mode == 3'd0) || (p_ds_d_mode == 3'd1) || (p_ds_d_mode == 3'd3) || (p_ds_d_mode == 3'd4);
	wire w_ds_s_ok = (p_ds_s_mode == 3'd0) || (p_ds_s_mode == 3'd1) || (p_ds_s_mode == 3'd3) || (p_ds_s_mode == 3'd4);
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			p_ds_we          <= 1'b0;
			p_rsv_we         <= 1'b0;
			p_ds_d_mode      <= 3'd0;
			p_ds_s_mode      <= 3'd0;
			p_ds_samp        <= 2'd0;
			p_ds_fmt         <= 8'd0;
			p_rsv_samp       <= 4'd0;
			r_ds_fmt_ok      <= 1'b0;
			r_ds_fmt_psl     <= 3'd2;
			r_ds_modes_ok    <= 1'b0;
			r_ds_psl_tile_ok <= 1'b1;
			r_ds_samp_nz     <= 1'b0;
			r_ds_samp_ok     <= 1'b0;
			r_ds_samp_ms2    <= 1'b0;
			r_rsv_samp_ok    <= 1'b0;
			r_rsv_samp_ms2   <= 1'b0;
		end else begin
			p_ds_we  <= st_we && (st_idx == S_BLT_DS_RESOLVE);
			p_rsv_we <= st_we && (st_idx == GHCI_S_BLT_RESOLVE);
			if (st_we && (st_idx == S_BLT_DS_RESOLVE)) begin
				p_ds_d_mode <= st_wdata[2:0];
				p_ds_s_mode <= st_wdata[6:4];
				p_ds_samp   <= st_wdata[11:10];
				p_ds_fmt    <= st_wdata[19:12];
			end
			if (st_we && (st_idx == GHCI_S_BLT_RESOLVE))
				p_rsv_samp <= st_wdata[3:0];
			if (p_ds_we) begin
				r_ds_fmt_ok      <= w_ds_fmt_ok;
				r_ds_fmt_psl     <= w_ds_fmt_psl;
				r_ds_modes_ok    <= w_ds_d_ok && w_ds_s_ok && (p_ds_d_mode != 3'd0 || p_ds_s_mode != 3'd0);
				r_ds_psl_tile_ok <= (w_ds_fmt_psl == 3'd1) || (w_ds_fmt_psl == 3'd2);
				r_ds_samp_nz     <= (p_ds_samp != 2'd0);
				r_ds_samp_ok     <= (p_ds_samp == 2'd1) || (p_ds_samp == 2'd2);
				r_ds_samp_ms2    <= (p_ds_samp == 2'd1);
			end
			if (p_rsv_we) begin
				r_rsv_samp_ok  <= (p_rsv_samp == 4'd1) || (p_rsv_samp == 4'd2);
				r_rsv_samp_ms2 <= (p_rsv_samp == 4'd1);
			end
		end
	end
	wire eff_samp_ok  = (ds_rsv_en && r_ds_samp_nz) ? r_ds_samp_ok  : r_rsv_samp_ok;
	wire eff_samp_ms2 = (ds_rsv_en && r_ds_samp_nz) ? r_ds_samp_ms2 : r_rsv_samp_ms2;
	wire [2:0] eff_psl = ds_rsv_en ? r_ds_fmt_psl : o_psl;
	wire op_ok_color = (MS4 != 0) && r_rsv_samp_ok && sizes[o_psl] &&
		!(s_resolve[8] && o_psl != 3'd1 && o_psl != 3'd2);
	wire op_ok_ds = (ENABLE_DS_RESOLVE != 0) &&
		r_ds_fmt_ok && r_ds_modes_ok && eff_samp_ok &&
		!(s_resolve[8] && !r_ds_psl_tile_ok);
	wire op_ok = {o_op2, o_op} == GHCI_BLT_RESOLVE && !o_blend && !o_rev && o_keep == 4'd0 &&
		(ds_rsv_en ? op_ok_ds : op_ok_color);

	/* The mode, taken at the kick (replicated for fanout <= 16). */
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [2:0] psl, psl_px, m_fmt;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [2:0] psl_rep0, psl_rep1;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg m_tiled, m_ms2;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [4:0] m_tiled_rep;
	reg       m_ds_rsv_en;
	reg [2:0] m_ds_d_mode, m_ds_s_mode;
	reg [7:0] m_ds_fmt;
	reg       abort_r;
	(* keep = "true", dont_touch = "true" *) reg [9:0] ab_r;

	/*
	 * The constants of a pixel size, by table (no shift): 4 ps - 1 (the
	 * bits below four pixels), 4 ps and 12 ps (or 2 ps - 1, 2 ps, 6 ps
	 * for 2x MSAA).
	 */
	function [63:0] by_size;
		input [2:0] pl;
		input       ms2_in;
		input [1:0] which;	/* 0: S*ps - 1, 1: S*ps, 2: 3*S*ps */
		reg [63:0] four4, low4, four, low;
		begin
			case (pl)
			3'd0: begin four4 = 64'd4; low4 = 64'd3; end
			3'd1: begin four4 = 64'd8; low4 = 64'd7; end
			3'd2: begin four4 = 64'd16; low4 = 64'd15; end
			3'd3: begin four4 = 64'd32; low4 = 64'd31; end
			3'd4: begin four4 = 64'd64; low4 = 64'd63; end
			3'd5: begin four4 = 64'd128; low4 = 64'd127; end
			3'd6: begin four4 = 64'd256; low4 = 64'd255; end
			default: begin four4 = 64'd512; low4 = 64'd511; end
			endcase
			four = ms2_in ? {1'b0, four4[63:1]} : four4;
			low  = ms2_in ? {1'b0, low4[63:1]}  : low4;
			case (which)
			2'd0: by_size = low;
			2'd1: by_size = four;
			default: by_size = {four[62:0], 1'b0} | four;
			endcase
		end
	endfunction

	/* The source's base and stride lose their bits below S ps. */
	wire [63:0] by_low64 = by_size(psl_rep0, m_ms2, 2'd0);
	wire [63:0] sbase_p64 = {sbase_hi, sbase_p};
	wire [63:0] sstride_p64 = {32'd0, sstride_p};
	wire [ADDR_W-1:0] smask = ~by_low64[ADDR_W-1:0];
	wire [ADDR_W-1:0] sbase = sbase_p64[ADDR_W-1:0] & smask;
	wire [ADDR_W-1:0] sstride = sstride_p64[ADDR_W-1:0] & smask;

	localparam [3:0] S_IDLE = 4'd0;
	localparam [3:0] S_CLIP = 4'd1;		/* delta x/y, clip emptiness */
	localparam [3:0] S_CLIP1 = 4'd10;	/* size, source origin */
	localparam [3:0] S_START = 4'd8;	/* precompute acc inputs */
	localparam [3:0] S_MUL = 4'd2;		/* row addresses: y * stride */
	localparam [3:0] S_RSTEP = 4'd9;	/* step row addresses */
	localparam [3:0] S_RCALC = 4'd3;	/* the row's source lines */
	localparam [3:0] S_RCALC1 = 4'd6;
	localparam [3:0] S_RCALC2 = 4'd7;
	localparam [3:0] S_RISSUE = 4'd4;	/* the descriptor and the reads */
	localparam [3:0] S_DRAIN = 4'd5;	/* wait for every response */

	(* keep = "true", dont_touch = "true" *) reg [3:0] state;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [15:0] fail_rep;
	wire fail = fail_rep[0];
	(* keep = "true", dont_touch = "true" *) reg fail_px_r, fail_q_r;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [5:0]  fail_q_r_tree;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [63:0] fail_q_sl;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [4:0]  r_st_clip_sl, r_st_rcalc1_sl;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [15:0] r_st_clip1_sl;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [9:0]  r_st_start_sl;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [2:0]  r_st_rcalc_sl, r_st_rstep_sl;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [11:0] r_st_rcalc2_sl;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg [3:0]  r_st_rissue_sl;
	(* equivalent_register_removal = "no", keep = "true", dont_touch = "true" *) reg        r_st_mul_sl;

	reg [16:0] x0, y0, x1, y1;
	reg        r_empty;
	reg [16:0] r_cdx, r_cdy, r_cwidth, r_crows;
	wire empty_w = x1 <= x0 || y1 <= y0;
	reg [16:0] width, rows;	/* rows: left after this one */
	reg [16:0] sx0;
	reg [1:0] ydl;		/* destination y modulo 4 (tiles) */
	/* The rows' addresses: base + y stride, then the next row's step. */
	wire [ADDR_W-1:0] dst_row, src_row;
	wire d_idle, s_idle;
	reg r_row_go, r_row_add;

	/* Registered accumulator inputs (zero pre-LUTs before dacc/sacc). */
	reg [6:0] r_d_in_tile;
	reg [ADDR_W-1:0] r_tile_step, r_tile_back, r_d_first, r_dst_back, r_dst_step;
	reg [ADDR_W-1:0] r_sbase, r_sstride;
	reg [16:0] r_y_dacc, r_sy0;

	/* S_RCALC: the row's source byte range and lines (16+16 carry-select, cmos3 <= 12). */
	wire [2:0] sh4;	/* log2 of 4 ps, modulo 8 as the 3-bit sum was */
	wire [ADDR_W-1:0] sx_b, w_b, w_bm1, r_first, r_last;
	reg [ADDR_W-1:0] r_sx_b, r_w_b, r_w_bm1;
	wire [LA_W-1:0] r_nl;
	wire [9:0] rc_co_unused;

	am_add #(.W(3)) a_sh4 (.a(psl_rep0), .b(m_ms2 ? 3'd1 : 3'd2), .ci(1'b0), .s(sh4), .co(rc_co_unused[0]));
	am_shift #(.W(ADDR_W), .SW(3)) h_sx (.a({{(ADDR_W - 17){1'b0}}, sx0}), .amt(sh4), .left(1'b1), .arith(1'b0),
		.y(sx_b));
	am_shift #(.W(ADDR_W), .SW(3)) h_w (.a({{(ADDR_W - 17){1'b0}}, width}), .amt(sh4), .left(1'b1), .arith(1'b0),
		.y(w_b));

	/* a_first = src_row + r_sx_b (16 + (ADDR_W-16) carry-select) */
	wire [15:0] af_lo;
	wire [ADDR_W-17:0] af_hi0, af_hi1;
	wire af_c0;
	am_add #(.W(16))        a_first_lo  (.a(src_row[15:0]),        .b(r_sx_b[15:0]),        .ci(1'b0), .s(af_lo),  .co(af_c0));
	am_add #(.W(ADDR_W-16)) a_first_hi0 (.a(src_row[ADDR_W-1:16]), .b(r_sx_b[ADDR_W-1:16]), .ci(1'b0), .s(af_hi0), .co(rc_co_unused[1]));
	am_add #(.W(ADDR_W-16)) a_first_hi1 (.a(src_row[ADDR_W-1:16]), .b(r_sx_b[ADDR_W-1:16]), .ci(1'b1), .s(af_hi1), .co(rc_co_unused[2]));
	assign r_first = {af_c0 ? af_hi1 : af_hi0, af_lo};

	reg [ADDR_W-1:0] r_first_r;
	reg [LA_W-1:0] r_first_m1_r;
	reg [ADDR_W-1:0] r_last_r;
	am_sub #(.W(ADDR_W)) s_wbm1 (.a(r_w_b), .b({ADDR_W{1'b0}}), .bi(1'b1), .d(w_bm1), .bo(rc_co_unused[3]));

	/* a_last = r_first_r + r_w_bm1 (16 + (ADDR_W-16) carry-select) */
	wire [15:0] al_lo;
	wire [ADDR_W-17:0] al_hi0, al_hi1;
	wire al_c0;
	am_add #(.W(16))        a_last_lo  (.a(r_first_r[15:0]),        .b(r_w_bm1[15:0]),        .ci(1'b0), .s(al_lo),  .co(al_c0));
	am_add #(.W(ADDR_W-16)) a_last_hi0 (.a(r_first_r[ADDR_W-1:16]), .b(r_w_bm1[ADDR_W-1:16]), .ci(1'b0), .s(al_hi0), .co(rc_co_unused[4]));
	am_add #(.W(ADDR_W-16)) a_last_hi1 (.a(r_first_r[ADDR_W-1:16]), .b(r_w_bm1[ADDR_W-1:16]), .ci(1'b1), .s(al_hi1), .co(rc_co_unused[5]));
	assign r_last = {al_c0 ? al_hi1 : al_hi0, al_lo};

	/* r_first_m1 = r_first_r[ADDR_W-1:LS] - 1 (computed in S_RCALC1 in parallel with a_last) */
	wire [15:0] fm1_lo;
	wire [LA_W-17:0] fm1_hi0, fm1_hi1;
	wire fm1_b0;
	am_sub #(.W(16))        s_fm1_lo  (.a(r_first_r[LS +: 16]),     .b(16'd1),              .bi(1'b0), .d(fm1_lo),  .bo(fm1_b0));
	am_sub #(.W(LA_W-16))   s_fm1_hi0 (.a(r_first_r[ADDR_W-1:LS+16]), .b({(LA_W-16){1'b0}}), .bi(1'b0), .d(fm1_hi0), .bo(rc_co_unused[6]));
	am_sub #(.W(LA_W-16))   s_fm1_hi1 (.a(r_first_r[ADDR_W-1:LS+16]), .b({(LA_W-16){1'b0}}), .bi(1'b1), .d(fm1_hi1), .bo(rc_co_unused[7]));
	wire [LA_W-1:0] r_first_m1_w = {fm1_b0 ? fm1_hi1 : fm1_hi0, fm1_lo};

	/* r_nl = r_last_r[ADDR_W-1:LS] - r_first_m1_r (= r_last - r_first + 1, 16 + (LA_W-16) carry-select) */
	wire [15:0] nl_lo;
	wire [LA_W-17:0] nl_hi0, nl_hi1;
	wire nl_b0;
	am_sub #(.W(16))        s_nl_lo  (.a(r_last_r[LS +: 16]),      .b(r_first_m1_r[15:0]),      .bi(1'b0), .d(nl_lo),  .bo(nl_b0));
	am_sub #(.W(LA_W-16))   s_nl_hi0 (.a(r_last_r[ADDR_W-1:LS+16]), .b(r_first_m1_r[LA_W-1:16]), .bi(1'b0), .d(nl_hi0), .bo(rc_co_unused[8]));
	am_sub #(.W(LA_W-16))   s_nl_hi1 (.a(r_last_r[ADDR_W-1:LS+16]), .b(r_first_m1_r[LA_W-1:16]), .bi(1'b1), .d(nl_hi1), .bo(rc_co_unused[9]));
	assign r_nl = {nl_b0 ? nl_hi1 : nl_hi0, nl_lo};

	reg desc_pend;
	reg [RD_W-1:0] desc;
	reg [LA_W-1:0] rd_line;
	reg [16:0] rd_left;

	/* The tiled destination's next row. */
	wire [63:0] by_step64 = by_size(psl_rep0, m_ms2, 2'd1);
	wire [63:0] by_back64 = by_size(psl_rep0, m_ms2, 2'd2);
	wire [63:0] dstride_ext64 = {32'd0, dstride};
	wire [ADDR_W-1:0] ext_dstride = dstride_ext64[ADDR_W-1:0];
	wire [ADDR_W-1:0] tile_step = by_step64[ADDR_W-1:0];
	wire [ADDR_W-1:0] tile_back = by_back64[ADDR_W-1:0];
	wire [ADDR_W-1:0] dst_back;
	wire [16:0] c_dy, sy0;
	wire [31:0] d_in_tile, d_first;
	wire [2:0] st_co_unused;

	am_sub #(.W(ADDR_W)) s_back (.a(ext_dstride), .b(r_tile_back), .bi(1'b0), .d(dst_back), .bo(st_co_unused[0]));
	wire [ADDR_W-1:0] dst_step_w;
	assign dst_step_w[15:0]        = m_tiled_rep[1] ? (ydl == 2'd3 ? r_dst_back[15:0]        : r_tile_step[15:0])        : ext_dstride[15:0];
	assign dst_step_w[ADDR_W-1:16] = m_tiled_rep[2] ? (ydl == 2'd3 ? r_dst_back[ADDR_W-1:16] : r_tile_step[ADDR_W-1:16]) : ext_dstride[ADDR_W-1:16];
	am_sub #(.W(17)) s_cdy (.a(y0), .b(dy), .bi(1'b0), .d(c_dy), .bo(st_co_unused[1]));
	am_add #(.W(17)) a_sy0 (.a({1'b0, s_src_xy[31:16]}), .b(r_cdy), .ci(1'b0), .s(sy0), .co(st_co_unused[2]));

	/* The first row's address within its tile row: (y mod 4) x 4 pixels, in bytes. */
	am_shift #(.W(32), .SW(3)) h_dt (.a(m_tiled_rep[3] ? {28'd0, y0[1:0], 2'b00} : 32'd0), .amt(psl_rep1), .left(1'b1),
		.arith(1'b0), .y(d_in_tile));
	wire d_first_co;
	am_add #(.W(32)) a_df (.a(dbase), .b({25'd0, r_d_in_tile}), .ci(1'b0), .s(d_first), .co(d_first_co));
	wire [31:0] dbase_hi_p1;
	wire dbase_hi_co_unused;
	am_add #(.W(32)) a_df_hi (.a(dbase_hi), .b(32'd0), .ci(d_first_co), .s(dbase_hi_p1), .co(dbase_hi_co_unused));

	wire [63:0] dfirst_ext64 = {dbase_hi_p1, d_first};
	atg_blt_acc #(.W(ADDR_W)) dacc (
		.clk(clk), .rst_n(rst_n), .go(r_row_go), .y(r_y_dacc),
		.s(ext_dstride), .b(r_d_first),
		.add(r_row_add), .d(r_dst_step), .r(dst_row), .idle(d_idle)
	);
	atg_blt_acc #(.W(ADDR_W)) sacc (
		.clk(clk), .rst_n(rst_n), .go(r_row_go), .y(r_sy0), .s(r_sstride), .b(r_sbase),
		.add(r_row_add), .d(r_sstride), .r(src_row), .idle(s_idle)
	);

	/* The pixel path. */
	wire px_rd_ready;
	wire [DEPTH_LOG2:0] ln_count;
	wire px_ln_pop;
	wire px_wr_valid;
	wire px_wr_ready;
	wire [LA_W-1:0] px_wr_line;
	wire [LINE_BYTES-1:0] px_wr_be;
	wire [LBITS-1:0] px_wr_data;
	wire px_idle;
	wire rsp_rd = rsp_valid && !rsp_write;
	wire rsp_wr = rsp_valid && rsp_write;

	/* Replicate stop/psl/m_tiled inputs to px via local FFs; slice q_wdata/q_be/q_line enables. */
	(* keep = "true", dont_touch = "true" *) reg [3:0] q_valid_r;
	(* keep = "true", dont_touch = "true" *) reg [7:0] q_valid_t;
	(* keep = "true", dont_touch = "true" *) reg [31:0] q_valid_sl;

	atg_blt_rsv_px #(
		.ADDR_W(ADDR_W),
		.LINE_BYTES(LINE_BYTES),
		.LINE_SHIFT(LINE_SHIFT),
		.DEPTH_LOG2(DEPTH_LOG2),
		.RD_W(RD_W)
	) px (
		.clk(clk),
		.rst_n(rst_n),
		.stop(fail_px_r || ab_r[0]),
		.psl(psl_px),
		.fmt(m_fmt),
		.tiled(m_tiled_rep[0]),
		.ms2(m_ms2),
		.ds_rsv_en(m_ds_rsv_en),
		.ds_d_mode(m_ds_d_mode),
		.ds_s_mode(m_ds_s_mode),
		.ds_fmt(m_ds_fmt),
		.rd_valid(desc_pend && !ab_r[0]),
		.rd_ready(px_rd_ready),
		.rd_data(desc),
		.ln_push(rsp_rd && !rsp_error && !fail_px_r && !ab_r[0]),
		.ln_data(rsp_rdata),
		.ln_count(ln_count),
		.ln_pop(px_ln_pop),
		.wr_valid(px_wr_valid),
		.wr_ready(px_wr_ready),
		.wr_line(px_wr_line),
		.wr_be(px_wr_be),
		.wr_data(px_wr_data),
		.idle(px_idle)
	);

	/* The request register. */
	reg q_valid, q_write;
	reg [LA_W-1:0] q_line;
	reg [LINE_BYTES-1:0] q_be;
	reg [LBITS-1:0] q_wdata;
	reg [DEPTH_LOG2:0] rd_out;
	reg [DEPTH_LOG2+1:0] held_r;
	reg [7:0] wr_out;

	assign req_valid = q_valid;
	assign req_write = q_write;
	assign req_line = q_line;
	assign req_be = q_be;
	assign req_wdata = q_wdata;
	assign req_tag = {7'd0, q_write};

	wire [3:0]  q_fire_r   = q_valid_r & {4{req_ready}};
	wire [3:0]  q_open_r   = (~q_valid_r | q_fire_r) & ~fail_q_r_tree[3:0] & {4{!ab_r[1]}};
	wire [5:0]  q_open_t;
	wire [5:0]  px_wr_rdy_t;
	wire [31:0] px_wr_rdy_sl;
	wire [15:0] px_wr_rdy_ctl;
	wire [1:0]  rd_take_t;
	wire [15:0] rd_take_sl;
	genvar grq;
	generate
		for (grq = 0; grq < 6; grq = grq + 1) begin : g_rq_t
			assign q_open_t[grq]    = (!q_valid_t[grq] || (q_valid_t[grq] && req_ready && !fail_q_r_tree[grq])) && !fail_q_r_tree[grq] && !ab_r[1];
			assign px_wr_rdy_t[grq] = q_open_t[grq] && px_wr_valid;
		end
		for (grq = 0; grq < 32; grq = grq + 1) begin : g_wr_sl
			assign px_wr_rdy_sl[grq] = px_wr_rdy_t[grq / 8] && !fail_q_sl[grq];
		end
		for (grq = 0; grq < 16; grq = grq + 1) begin : g_ctl_sl
			assign px_wr_rdy_ctl[grq] = px_wr_rdy_t[4 + (grq / 8)] && !fail_q_sl[32 + grq];
			assign rd_take_sl[grq]    = rd_take_t[grq / 8] && !fail_q_sl[48 + grq];
		end
	endgenerate

	wire q_fire = q_valid && req_ready;
	wire q_open = (!q_valid || q_fire) && !fail_q_r && !ab_r[1];
	assign px_wr_ready = q_open_r[0] && px_wr_valid;
	wire [DEPTH_LOG2+1:0] held_p1, held_m1, held_next;
	wire [1:0] held_co_unused;
	wire [DEPTH_LOG2:0] rd_p1, rd_m1, rd_next;
	wire [7:0] wr_p1, wr_m1, wr_next;
	wire [LA_W-1:0] rd_line_inc;
	wire [16:0] rd_left_dec, c_width, c_rows, c_dx, c_sx0, rows_dec;
	wire [1:0] ydl_inc;
	wire [12:0] q_co_unused;

	/* Track held reads (+rd_take - px_ln_pop) with local FF to decouple lq.rp -> rsv FSM. */
	am_add #(.W(DEPTH_LOG2 + 2)) a_held_p1 (.a(held_r), .b({{(DEPTH_LOG2+1){1'b0}}, 1'b1}), .ci(1'b0),
		.s(held_p1), .co(held_co_unused[0]));
	am_sub #(.W(DEPTH_LOG2 + 2)) s_held_m1 (.a(held_r), .b({{(DEPTH_LOG2+1){1'b0}}, 1'b1}), .bi(1'b0),
		.d(held_m1), .bo(held_co_unused[1]));
	assign q_co_unused[0] = 1'b0;
	wire rd_inc = q_fire && !q_write;
	wire wr_inc = q_fire && q_write;
	am_add #(.W(DEPTH_LOG2 + 1)) a_rd (.a(rd_out), .b({(DEPTH_LOG2 + 1){1'b0}}), .ci(1'b1), .s(rd_p1),
		.co(q_co_unused[1]));
	am_sub #(.W(DEPTH_LOG2 + 1)) s_rd (.a(rd_out), .b({(DEPTH_LOG2 + 1){1'b0}}), .bi(1'b1), .d(rd_m1),
		.bo(q_co_unused[2]));
	assign rd_next = (rd_inc == rsp_rd) ? rd_out : (rd_inc ? rd_p1 : rd_m1);
	am_add #(.W(8)) a_wr (.a(wr_out), .b(8'd0), .ci(1'b1), .s(wr_p1), .co(q_co_unused[3]));
	am_sub #(.W(8)) s_wr (.a(wr_out), .b(8'd0), .bi(1'b1), .d(wr_m1), .bo(q_co_unused[4]));
	assign wr_next = (wr_inc == rsp_wr) ? wr_out : (wr_inc ? wr_p1 : wr_m1);
	am_add #(.W(LA_W)) a_rl (.a(rd_line), .b({LA_W{1'b0}}), .ci(1'b1), .s(rd_line_inc), .co(q_co_unused[5]));
	am_sub #(.W(17)) s_rl (.a(rd_left), .b(17'd0), .bi(1'b1), .d(rd_left_dec), .bo(q_co_unused[6]));
	am_sub #(.W(17)) s_w (.a(x1), .b(x0), .bi(1'b0), .d(c_width), .bo(q_co_unused[7]));
	am_sub #(.W(17)) s_rows (.a(y1), .b(y0), .bi(1'b1), .d(c_rows), .bo(q_co_unused[8]));
	am_sub #(.W(17)) s_cdx (.a(x0), .b(dx), .bi(1'b0), .d(c_dx), .bo(q_co_unused[9]));
	am_add #(.W(17)) a_sx0 (.a({1'b0, s_src_xy[15:0]}), .b(r_cdx), .ci(1'b0), .s(c_sx0), .co(q_co_unused[10]));
	am_sub #(.W(17)) s_rdec (.a(rows), .b(17'd0), .bi(1'b1), .d(rows_dec), .bo(q_co_unused[11]));
	am_add #(.W(2)) a_ydl (.a(ydl), .b(2'd0), .ci(1'b1), .s(ydl_inc), .co(q_co_unused[12]));
`ifdef MUT_RSV_CREDIT
	wire credit = 1'b1;	/* no credit */
`else
	wire credit = held_r < DEPTH;
`endif
	wire rd_take = q_open_r[1] && !px_wr_valid && r_st_rissue_sl[0] && rd_left != 17'd0 && credit;
	assign rd_take_t[0] = q_open_r[2] && !px_wr_valid && r_st_rissue_sl[1] && rd_left != 17'd0 && credit;
	assign rd_take_t[1] = q_open_r[3] && !px_wr_valid && r_st_rissue_sl[2] && rd_left != 17'd0 && credit;
	assign held_next = (rd_take == px_ln_pop) ? held_r : (rd_take ? held_p1 : held_m1);

	assign busy = state != S_IDLE;
	wire [RD_W-1:0] desc_next_w = {r_first_r[LS-1:0], r_nl[16:0], width, x0, dst_row};

	localparam integer QW_SL = LBITS / 32;
	genvar gqw;
	generate
		for (gqw = 0; gqw < 32; gqw = gqw + 1) begin : g_qwdata_sl
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					q_wdata[gqw*QW_SL +: QW_SL] <= {QW_SL{1'b0}};
				else if (px_wr_rdy_sl[gqw])
					q_wdata[gqw*QW_SL +: QW_SL] <= px_wr_data[gqw*QW_SL +: QW_SL];
			end
		end
		for (gqw = 0; gqw < (LINE_BYTES / 8); gqw = gqw + 1) begin : g_qbe_sl
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					q_be[gqw*8 +: 8] <= 8'd0;
				else if (px_wr_rdy_ctl[gqw])
					q_be[gqw*8 +: 8] <= px_wr_be[gqw*8 +: 8];
				else if (rd_take_sl[gqw])
					q_be[gqw*8 +: 8] <= 8'hFF;
			end
		end
	endgenerate

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			state <= S_IDLE;
			fail_rep <= 16'd0;
			fail_px_r <= 1'b0;
			fail_q_r <= 1'b0;
			fail_q_r_tree <= 6'd0;
			fail_q_sl <= 64'd0;
			r_st_clip_sl <= 5'd0; r_st_clip1_sl <= 16'd0; r_st_start_sl <= 10'd0;
			r_st_rcalc_sl <= 3'd0; r_st_rcalc1_sl <= 5'd0; r_st_rcalc2_sl <= 12'd0;
			r_st_rissue_sl <= 4'd0; r_st_rstep_sl <= 3'd0; r_st_mul_sl <= 1'b0;
			held_r <= {(DEPTH_LOG2 + 2){1'b0}};
			done <= 1'b0;
			error <= 1'b0;
			error_kind <= 4'd0;
			psl <= 3'd2; psl_rep0 <= 3'd2; psl_rep1 <= 3'd2;
			psl_px <= 3'd2;
			m_fmt <= 3'd0;
			m_tiled <= 1'b0; m_ms2 <= 1'b0; m_tiled_rep <= 5'd0;
			m_ds_rsv_en <= 1'b0; m_ds_d_mode <= 3'd0; m_ds_s_mode <= 3'd0; m_ds_fmt <= 8'd0;
			abort_r <= 1'b0;
			ab_r <= 10'd0;
			x0 <= 17'd0;
			y0 <= 17'd0;
			x1 <= 17'd0;
			y1 <= 17'd0;
			r_empty <= 1'b0;
			r_cdx <= 17'd0;
			r_cdy <= 17'd0;
			r_cwidth <= 17'd0;
			r_crows <= 17'd0;
			width <= 17'd0;
			rows <= 17'd0;
			sx0 <= 17'd0;
			r_row_go <= 1'b0;
			r_row_add <= 1'b0;
			r_d_in_tile <= 7'd0;
			r_tile_step <= {ADDR_W{1'b0}};
			r_tile_back <= {ADDR_W{1'b0}};
			r_d_first <= {ADDR_W{1'b0}};
			r_dst_back <= {ADDR_W{1'b0}};
			r_dst_step <= {ADDR_W{1'b0}};
			r_sbase <= {ADDR_W{1'b0}};
			r_sstride <= {ADDR_W{1'b0}};
			r_y_dacc <= 17'd0;
			r_sy0 <= 17'd0;
			r_sx_b <= {ADDR_W{1'b0}};
			r_w_b <= {ADDR_W{1'b0}};
			r_w_bm1 <= {ADDR_W{1'b0}};
			r_first_r <= {ADDR_W{1'b0}};
			r_first_m1_r <= {LA_W{1'b0}};
			r_last_r <= {ADDR_W{1'b0}};
			ydl <= 2'd0;
			desc_pend <= 1'b0;
			desc <= {RD_W{1'b0}};
			rd_line <= {LA_W{1'b0}};
			rd_left <= 17'd0;
			q_valid <= 1'b0; q_valid_r <= 4'd0; q_valid_t <= 8'd0; q_valid_sl <= 32'd0;
			q_write <= 1'b0;
			q_line <= {LA_W{1'b0}};
			rd_out <= {(DEPTH_LOG2 + 1){1'b0}};
			wr_out <= 8'd0;
		end else begin
			done <= 1'b0;
			error <= 1'b0;
			r_row_go <= 1'b0;
			r_row_add <= 1'b0;

			/* The port and the outstanding requests. */
			ab_r <= {10{sess_abort}};
			rd_out <= rd_next;
			wr_out <= wr_next;
			if ((rsp_valid && rsp_error) || (ab_r[3] && state != S_IDLE)) begin
				fail_rep[7:0] <= 8'hFF;
				fail_px_r <= 1'b1;
				fail_q_r <= 1'b1;
				fail_q_r_tree <= 6'h3F;
			end
			if ((rsp_valid && rsp_error) || (ab_r[4] && state != S_IDLE))
				fail_rep[15:8] <= 8'hFF;
			if ((rsp_valid && rsp_error) || (ab_r[5] && state != S_IDLE))
				fail_q_sl[12:0] <= 13'h1FFF;
			if ((rsp_valid && rsp_error) || (ab_r[6] && state != S_IDLE))
				fail_q_sl[25:13] <= 13'h1FFF;
			if ((rsp_valid && rsp_error) || (ab_r[7] && state != S_IDLE))
				fail_q_sl[38:26] <= 13'h1FFF;
			if ((rsp_valid && rsp_error) || (ab_r[8] && state != S_IDLE))
				fail_q_sl[51:39] <= 13'h1FFF;
			if ((rsp_valid && rsp_error) || (ab_r[9] && state != S_IDLE))
				fail_q_sl[63:52] <= 12'hFFF;
			if (ab_r[0] && state != S_IDLE) begin
				abort_r <= 1'b1;
				desc_pend <= 1'b0;
			end
			if (state == S_IDLE || fail_q_r || ab_r[0])
				held_r <= {(DEPTH_LOG2 + 2){1'b0}};
			else
				held_r <= held_next;
			if (q_fire) begin
				q_valid <= 1'b0; q_valid_r <= 4'd0; q_valid_t <= 8'd0; q_valid_sl <= 32'd0;
			end
			if (px_wr_ready) begin
				q_valid <= 1'b1; q_valid_r <= 4'hF; q_valid_t <= 8'hFF; q_valid_sl <= 32'hFFFFFFFF;
				q_write <= 1'b1;
			end else if (rd_take) begin
				q_valid <= 1'b1; q_valid_r <= 4'hF; q_valid_t <= 8'hFF; q_valid_sl <= 32'hFFFFFFFF;
				q_write <= 1'b0;
			end
			if (px_wr_rdy_ctl[8])      q_line[13:0]       <= px_wr_line[13:0];
			else if (rd_take_sl[8])    q_line[13:0]       <= rd_line[13:0];
			if (px_wr_rdy_ctl[9])      q_line[LA_W-1:14]  <= px_wr_line[LA_W-1:14];
			else if (rd_take_sl[9])    q_line[LA_W-1:14]  <= rd_line[LA_W-1:14];
			if (rd_take_sl[10])        rd_line[13:0]      <= rd_line_inc[13:0];
			if (rd_take_sl[11])        rd_line[LA_W-1:14] <= rd_line_inc[LA_W-1:14];
			if (rd_take_sl[12])        rd_left[11:0]      <= rd_left_dec[11:0];
			if (rd_take_sl[13])        rd_left[16:12]     <= rd_left_dec[16:12];
			if (desc_pend && px_rd_ready)
				desc_pend <= 1'b0;

			/* 1-hot replicated state trackers (clear every cycle except transitions below). */
			r_st_clip_sl <= 5'd0; r_st_clip1_sl <= 16'd0; r_st_start_sl <= 10'd0;
			r_st_rcalc_sl <= 3'd0; r_st_rcalc1_sl <= 5'd0; r_st_rcalc2_sl <= 12'd0;
			r_st_rissue_sl <= 4'd0; r_st_rstep_sl <= 3'd0; r_st_mul_sl <= 1'b0;

			/* Sliced state datapath updates (FO <= 16 on fail_rep, r_st_*_sl, m_tiled_rep). */
			if (r_st_clip_sl[0]) begin r_empty <= empty_w; r_cdx <= c_dx; end
			if (r_st_clip_sl[1]) r_cdy <= c_dy;
			if (r_st_clip_sl[2]) r_cwidth <= c_width;
			if (r_st_clip_sl[3]) r_crows <= c_rows;

			if (r_st_clip1_sl[0] && !r_empty) width[15:0] <= r_cwidth[15:0];
			if (r_st_clip1_sl[1] && !r_empty) begin width[16] <= r_cwidth[16]; rows[14:0] <= r_crows[14:0]; end
			if (r_st_clip1_sl[2] && !r_empty) begin rows[16:15] <= r_crows[16:15]; sx0[13:0] <= c_sx0[13:0]; end
			if (r_st_clip1_sl[3] && !r_empty) begin sx0[16:14] <= c_sx0[16:14]; ydl <= y0[1:0]; r_d_in_tile <= d_in_tile[6:0]; end
			if (r_st_clip1_sl[4] && !r_empty) r_tile_step[15:0]        <= tile_step[15:0];
			if (r_st_clip1_sl[5] && !r_empty) r_tile_step[ADDR_W-1:16] <= tile_step[ADDR_W-1:16];
			if (r_st_clip1_sl[6] && !r_empty) r_tile_back[15:0]        <= tile_back[15:0];
			if (r_st_clip1_sl[7] && !r_empty) r_tile_back[ADDR_W-1:16] <= tile_back[ADDR_W-1:16];
			if (r_st_clip1_sl[8] && !r_empty) r_sbase[15:0]            <= sbase[15:0];
			if (r_st_clip1_sl[9] && !r_empty) r_sbase[ADDR_W-1:16]     <= sbase[ADDR_W-1:16];
			if (r_st_clip1_sl[10] && !r_empty) r_sstride[15:0]         <= sstride[15:0];
			if (r_st_clip1_sl[11] && !r_empty) r_sstride[ADDR_W-1:16]  <= sstride[ADDR_W-1:16];
			if (r_st_clip1_sl[12] && !r_empty) r_sy0[15:0]             <= sy0[15:0];
			if (r_st_clip1_sl[13] && !r_empty) begin r_sy0[16] <= sy0[16]; r_y_dacc[14:0] <= m_tiled_rep[3] ? {2'b00, y0[14:2]} : y0[14:0]; end
			if (r_st_clip1_sl[14] && !r_empty) r_y_dacc[16:15]         <= m_tiled_rep[3] ? y0[16:15] : y0[16:15];

			if (r_st_start_sl[0]) r_d_first[15:0]        <= dfirst_ext64[15:0];
			if (r_st_start_sl[1]) r_d_first[ADDR_W-1:16] <= dfirst_ext64[ADDR_W-1:16];
			if (r_st_start_sl[2]) r_dst_back[15:0]       <= dst_back[15:0];
			if (r_st_start_sl[3]) r_dst_back[ADDR_W-1:16] <= dst_back[ADDR_W-1:16];
			if (r_st_start_sl[4]) r_sx_b[15:0]           <= sx_b[15:0];
			if (r_st_start_sl[5]) r_sx_b[ADDR_W-1:16]    <= sx_b[ADDR_W-1:16];
			if (r_st_start_sl[6]) r_w_b[15:0]            <= w_b[15:0];
			if (r_st_start_sl[7]) begin r_w_b[ADDR_W-1:16] <= w_b[ADDR_W-1:16]; r_row_go <= 1'b1; end

			if (r_st_mul_sl) begin
				r_w_bm1[15:0]        <= w_bm1[15:0];
				r_w_bm1[ADDR_W-1:16] <= w_bm1[ADDR_W-1:16];
			end
			if (r_st_rcalc_sl[0] && !fail_rep[1]) r_first_r[15:0]        <= r_first[15:0];
			if (r_st_rcalc_sl[1] && !fail_rep[2]) r_first_r[ADDR_W-1:16] <= r_first[ADDR_W-1:16];
			if (r_st_rcalc1_sl[0] && !fail_rep[3]) r_last_r[15:0]         <= r_last[15:0];
			if (r_st_rcalc1_sl[1] && !fail_rep[4]) r_last_r[ADDR_W-1:16]  <= r_last[ADDR_W-1:16];
			if (r_st_rcalc1_sl[2] && !fail_rep[5]) r_first_m1_r[13:0]     <= r_first_m1_w[13:0];
			if (r_st_rcalc1_sl[3] && !fail_rep[6]) r_first_m1_r[LA_W-1:14] <= r_first_m1_w[LA_W-1:14];

			if (r_st_rcalc2_sl[0] && !fail_rep[7])  desc[10:0]      <= desc_next_w[10:0];
			if (r_st_rcalc2_sl[1] && !fail_rep[8])  desc[21:11]     <= desc_next_w[21:11];
			if (r_st_rcalc2_sl[2] && !fail_rep[9])  desc[32:22]     <= desc_next_w[32:22];
			if (r_st_rcalc2_sl[3] && !fail_rep[10]) desc[43:33]     <= desc_next_w[43:33];
			if (r_st_rcalc2_sl[4] && !fail_rep[11]) desc[54:44]     <= desc_next_w[54:44];
			if (r_st_rcalc2_sl[5] && !fail_rep[12]) desc[65:55]     <= desc_next_w[65:55];
			if (r_st_rcalc2_sl[6] && !fail_rep[13]) desc[76:66]     <= desc_next_w[76:66];
			if (r_st_rcalc2_sl[7] && !fail_rep[14]) desc[RD_W-1:77] <= desc_next_w[RD_W-1:77];
			if (r_st_rcalc2_sl[8] && !fail_rep[15]) rd_line[13:0]       <= r_first_r[LS +: 14];
			if (r_st_rcalc2_sl[9] && !fail_rep[15]) rd_line[LA_W-1:14]  <= r_first_r[ADDR_W-1:LS+14];
			if (r_st_rcalc2_sl[10] && !fail_rep[14]) rd_left[11:0]      <= r_nl[11:0];
			if (r_st_rcalc2_sl[11] && !fail_rep[14]) rd_left[16:12]     <= r_nl[16:12];

			case (state)
			S_IDLE:
				if (kick && !sess_abort && !ab_r[2]) begin
					abort_r <= 1'b0;
					fail_rep <= 16'd0;
					fail_px_r <= 1'b0;
					fail_q_r <= 1'b0;
					fail_q_r_tree <= 6'd0;
					fail_q_sl <= 64'd0;
					psl <= eff_psl; psl_rep0 <= eff_psl; psl_rep1 <= eff_psl;
					psl_px <= eff_psl;
					m_fmt <= o_fmt[2:0];
					m_tiled <= s_resolve[8]; m_ms2 <= eff_samp_ms2; m_tiled_rep <= {5{s_resolve[8]}};
					m_ds_rsv_en <= ds_rsv_en;
					m_ds_d_mode <= ds_d_mode;
					m_ds_s_mode <= ds_s_mode;
					m_ds_fmt    <= ds_fmt;
					if (!op_ok) begin
						error <= 1'b1;
						error_kind <= GHCI_FAULT_KIND_INVALID_OP;
					end else begin
						state <= S_CLIP;
						r_st_clip_sl <= 5'h1F;
						x0 <= clip_x0;
						y0 <= clip_y0;
						x1 <= clip_x1;
						y1 <= clip_y1;
					end
				end
			S_CLIP:
				if (fail_rep[1] || ab_r[1]) begin
					state <= S_DRAIN;
				end else begin
					state <= S_CLIP1;
					r_st_clip1_sl <= 16'hFFFF;
				end
			S_CLIP1:
				if (fail_rep[2] || ab_r[2]) begin
					state <= S_DRAIN;
				end else if (r_empty) begin
					state <= S_IDLE;
					done <= 1'b1;
				end else begin
					state <= S_START;
					r_st_start_sl <= 10'h3FF;
				end
			S_START:
				if (fail_rep[3] || ab_r[3]) begin
					state <= S_DRAIN;
				end else begin
					state <= S_MUL;
					r_st_mul_sl <= 1'b1;
				end
			S_MUL: begin
				if (fail_rep[4] || ab_r[4])
					state <= S_DRAIN;
				else if (!r_row_go && d_idle && s_idle) begin
					state <= S_RCALC;
					r_st_rcalc_sl <= 3'h7;
				end else begin
					r_st_mul_sl <= 1'b1;
				end
			end
			S_RCALC:
				if (fail_rep[5] || ab_r[5]) begin
					state <= S_DRAIN;
				end else begin
					state <= S_RCALC1;
					r_st_rcalc1_sl <= 5'h1F;
				end
			S_RCALC1:
				if (fail_rep[6] || ab_r[6]) begin
					state <= S_DRAIN;
				end else begin
					state <= S_RCALC2;
					r_st_rcalc2_sl <= 12'hFFF;
				end
			S_RCALC2:
				if (fail_rep[7] || ab_r[7]) begin
					state <= S_DRAIN;
				end else begin
					state <= S_RISSUE;
					r_st_rissue_sl <= 4'hF;
					desc_pend <= 1'b1;
				end
			S_RISSUE:
				if (fail_rep[8] || ab_r[8]) begin
					state <= S_DRAIN;
				end else if (!desc_pend && rd_left == 17'd0) begin
					if (rows == 17'd0) begin
						state <= S_DRAIN;
					end else begin
						state <= S_RSTEP;
						r_st_rstep_sl <= 3'h7;
						r_dst_step[15:0] <= dst_step_w[15:0];
						r_dst_step[ADDR_W-1:16] <= dst_step_w[ADDR_W-1:16];
						r_row_add <= 1'b1;
						rows <= rows_dec;
						ydl <= ydl_inc;
					end
				end else begin
					r_st_rissue_sl <= 4'hF;
				end
			S_RSTEP:
				if (fail_rep[9] || ab_r[9])
					state <= S_DRAIN;
				else if (!r_row_add && d_idle && s_idle) begin
					state <= S_RCALC;
					r_st_rcalc_sl <= 3'h7;
				end else begin
					r_st_rstep_sl <= 3'h7;
				end
			S_DRAIN:
				if ((px_idle || fail || abort_r || ab_r[0]) && !q_valid && rd_out == {(DEPTH_LOG2 + 1){1'b0}} &&
				    wr_out == 8'd0 && !rsp_valid) begin
					state <= S_IDLE;
					abort_r <= 1'b0;
					fail_px_r <= 1'b0;
					if (!abort_r && !ab_r[0]) begin
						if (fail) begin
							error <= 1'b1;
							error_kind <= GHCI_FAULT_KIND_AXI_ERROR;
						end else begin
							done <= 1'b1;
						end
					end
				end
			default:
				state <= S_IDLE;
			endcase
		end
	end

`ifdef RSV_TRACE
	always @(posedge clk) begin
		if (q_fire)
			$display("%m t=%0t %s line %h be %h", $time, q_write ? "W" : "R", q_line, q_be);
		if (desc_pend && px_rd_ready)
			$display("%m t=%0t desc off %0d nl %0d w %0d x %0d drow %h", $time,
				desc[RD_W-1 -: LS], desc[ADDR_W + 34 +: 17], desc[ADDR_W + 17 +: 17],
				desc[ADDR_W +: 17], desc[ADDR_W-1:0]);
	end
`endif

	wire unused_ok = &{1'b0, o_fmt[3], c_fill, c_ok, rsp_tag, r_nl[LA_W-1:17], r_last_r[LS-1:0], rc_co_unused,
		st_co_unused, q_co_unused, held_co_unused, ln_count, d_in_tile[31:7], dfirst_ext64[63:ADDR_W],
		unused_rsv_src_slice, unused_rsv_dst_slice, unused_rsv_depth,
		q_valid_sl, q_valid_t[7:6], px_wr_rdy_ctl[15:10], px_wr_rdy_ctl[7:4],
		rd_take_sl[15:14], rd_take_sl[7:4], r_st_clip_sl[4], r_st_clip1_sl[15],
		r_st_start_sl[9:8], r_st_rcalc_sl[2], r_st_rcalc1_sl[4], r_st_rstep_sl,
		r_st_rissue_sl[3], m_tiled, m_tiled_rep[4], psl,
		s_ds_resolve[30:20], s_ds_resolve[7], s_ds_resolve[3], ds_aspect, ds_samples_log2, s_resolve[3:0]};
endmodule

`default_nettype wire
