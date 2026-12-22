/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_blt_cfg: the BLT state of the blitter's engines (atg_blt_2d,
 * atg_blt_rsv) and what it means: the copy of STATE[0x000..0x00E] as the
 * CP writes them, the operation, its pixel size and options, whether the
 * engine does it, the clipped destination rectangle, the bases and strides
 * without their bits below the pixel size, and the FILL pattern of a line.
 *
 * Pixel sizes (BLT_OP[9:8], [13], docs/ghci.md sections 8.2 and 8.5):
 * 0 32 bits, 1 16, 2 64, 3 8; [13] with [9:8] = 0 128 bits; psl = log2 of
 * the bytes.  Taken: FILL and COPY of every size; TILE and UNTILE of 16-
 * and 32-bit pixels; blend-over with 32-bit FILL and COPY; the reverse
 * direction with FILL and COPY; KEEP (BLT_OP[19:16], bytes of each pixel
 * not written) with FILL and COPY of 32-bit pixels without blend-over.
 * Anything else: op_ok = 0 (op_ok is the 2D engine's; atg_blt_rsv checks
 * its own combinations from the fields).  The rectangle is the destination ∩
 * [CLIP_MIN, CLIP_MAX) when CLIP_MAX is not 0 (combinational from the
 * copy; the CP writes no BLT state while the blitter is busy).
 * See spec/gpu/blt/atg_blt_cfg.md.
 */

`timescale 1ns / 1ps
`default_nettype none

(* keep_hierarchy = "yes" *)
module atg_blt_cfg #(
	parameter LINE_BYTES = 32,
	parameter ENABLE_BLEND = 1,
	parameter ENABLE_TILE = 1
) (
	input wire clk,
	input wire rst_n,
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	/* The operation */
	output wire [1:0] op,
	output wire op2,	/* BLT_OP[2]: RESOLVE */
	output wire [8:0] resolve,	/* BLT_RESOLVE[8:0] */
	output wire blend,
	output wire rev,
	output wire [2:0] psl,	/* log2 of the pixel's bytes */
	output wire [3:0] keep,
	output wire op_ok,
	/* The clipped destination rectangle, the destination and source origins */
	output wire [16:0] x0,
	output wire [16:0] y0,
	output wire [16:0] x1,
	output wire [16:0] y1,
	output wire [16:0] dx,
	output wire [16:0] dy,
	output wire [31:0] src_xy,
	/* Bases and strides in bytes, multiples of the pixel size */
	output wire [31:0] dbase,
	output wire [31:0] dbase_hi,
	output wire [31:0] sbase,
	output wire [31:0] sbase_hi,
	output wire [31:0] dstride,
	output wire [31:0] sstride,
	output wire [31:0] src_slice,
	output wire [31:0] dst_slice,
	output wire [15:0] depth,
	/* The FILL line: the pixel repeated */
	output wire [LINE_BYTES*8-1:0] fill_line
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"

	(* max_fanout = 16 *) reg [31:0] s_op;
	(* max_fanout = 16 *) reg [31:0] s_dst_base, s_dst_base_hi, s_dst_stride, s_src_base, s_src_base_hi, s_src_stride, s_dst_xy, s_src_xy;
	(* max_fanout = 16 *) reg [31:0] s_size, s_clip_min, s_clip_max, s_resolve;
	(* max_fanout = 16 *) reg [31:0] s_src_slice, s_dst_slice, s_depth;
	(* max_fanout = 16 *) reg [127:0] s_color;	/* COLOR, COLOR1-COLOR3 */
	(* max_fanout = 16 *) reg [127:0] s_color_1;
	(* max_fanout = 16 *) reg [127:0] s_color_2;
	(* max_fanout = 16 *) reg [127:0] s_color_3;

	(* keep = "true", dont_touch = "true" *) wire rst_cfg_high = !rst_n;

	(* keep = "true", dont_touch = "true" *) reg r_st_we_d0, r_st_we_d1, r_st_we_d2, r_st_we_d3, r_st_we_d4, r_st_we_d5;
	(* keep = "true", dont_touch = "true" *) reg [8:0] r_st_idx_d0, r_st_idx_d1, r_st_idx_d2, r_st_idx_d3, r_st_idx_d4, r_st_idx_d5;
	(* keep = "true", dont_touch = "true" *) reg [15:0] r_c_lo_buf0, r_c_lo_buf1;
	(* keep = "true", dont_touch = "true" *) reg [15:0] r_c_hi_buf0, r_c_hi_buf1;
	(* keep = "true", dont_touch = "true" *) reg r_op_we_d;
	always @(posedge clk or posedge rst_cfg_high) begin
		if (rst_cfg_high) begin
			r_st_we_d0  <= 1'b0;
			r_st_we_d1  <= 1'b0;
			r_st_we_d2  <= 1'b0;
			r_st_we_d3  <= 1'b0;
			r_st_we_d4  <= 1'b0;
			r_st_we_d5  <= 1'b0;
			r_st_idx_d0 <= 9'd0;
			r_st_idx_d1 <= 9'd0;
			r_st_idx_d2 <= 9'd0;
			r_st_idx_d3 <= 9'd0;
			r_st_idx_d4 <= 9'd0;
			r_st_idx_d5 <= 9'd0;
			r_op_we_d   <= 1'b0;
		end else begin
			r_st_we_d0  <= st_we;
			r_st_we_d1  <= st_we;
			r_st_we_d2  <= st_we;
			r_st_we_d3  <= st_we;
			r_st_we_d4  <= st_we;
			r_st_we_d5  <= st_we;
			r_st_idx_d0 <= st_idx;
			r_st_idx_d1 <= st_idx;
			r_st_idx_d2 <= st_idx;
			r_st_idx_d3 <= st_idx;
			r_st_idx_d4 <= st_idx;
			r_st_idx_d5 <= st_idx;
			r_op_we_d   <= st_we && (st_idx[8:5] == 4'd0) && (st_idx[4:0] == GHCI_S_BLT_OP[4:0]);
		end
	end
	always @(posedge clk) begin
		r_c_lo_buf0 <= st_wdata[15:0];
		r_c_lo_buf1 <= st_wdata[15:0];
		r_c_hi_buf0 <= st_wdata[31:16];
		r_c_hi_buf1 <= st_wdata[31:16];
	end
	/* Note: 0-cycle path only drives s_op[15:0] (<= 11 FFs -> idx_ok fanout <= 11). */
	wire idx_ok_0 = st_we && (st_idx[8:5] == 4'd0);
	wire idx_ok_1 = idx_ok_0;
	wire idx_ok_2 = idx_ok_0;
	wire idx_ok_3 = idx_ok_0;
	wire idx_ok_4 = idx_ok_0;
	wire idx_ok_5 = idx_ok_0;
	wire idx_ok_6 = idx_ok_0;
	wire idx_ok_7 = idx_ok_0;
	wire [4:0] st_idx_0 = st_idx[4:0];
	wire [4:0] st_idx_1 = st_idx[4:0];
	wire [4:0] st_idx_2 = st_idx[4:0];
	wire [4:0] st_idx_3 = st_idx[4:0];
	wire [31:0] st_wdata_a = st_wdata;
	wire [31:0] st_wdata_b = st_wdata;
	wire [31:0] st_wdata_c = st_wdata;
	wire we_op_hi_d         = r_st_we_d0 && (r_st_idx_d0[8:5] == 4'd0) && (r_st_idx_d0[4:0] == GHCI_S_BLT_OP[4:0]);
	wire we_dst_base_hi_d   = r_st_we_d0 && (r_st_idx_d0[8:5] == 4'd0) && (r_st_idx_d0[4:0] == GHCI_S_BLT_DST_BASE[4:0]);
	wire we_dst_stride_hi_d = r_st_we_d0 && (r_st_idx_d0[8:5] == 4'd0) && (r_st_idx_d0[4:0] == GHCI_S_BLT_DST_STRIDE[4:0]);
	wire we_src_base_hi_d   = r_st_we_d0 && (r_st_idx_d0[8:5] == 4'd0) && (r_st_idx_d0[4:0] == GHCI_S_BLT_SRC_BASE[4:0]);
	wire we_src_stride_hi_d = r_st_we_d0 && (r_st_idx_d0[8:5] == 4'd0) && (r_st_idx_d0[4:0] == GHCI_S_BLT_SRC_STRIDE[4:0]);
	wire we_src_slice_hi_d  = r_st_we_d0 && (r_st_idx_d0[8:5] == 4'd0) && (r_st_idx_d0[4:0] == GHCI_S_BLT_SRC_SLICE[4:0]);
	wire we_dst_slice_hi_d  = r_st_we_d0 && (r_st_idx_d0[8:5] == 4'd0) && (r_st_idx_d0[4:0] == GHCI_S_BLT_DST_SLICE[4:0]);
	wire we_depth_hi_d      = r_st_we_d0 && (r_st_idx_d0[8:5] == 4'd0) && (r_st_idx_d0[4:0] == GHCI_S_BLT_DEPTH[4:0]);
	wire we_dst_xy_hi_d     = r_st_we_d1 && (r_st_idx_d1[8:5] == 4'd0) && (r_st_idx_d1[4:0] == GHCI_S_BLT_DST_XY[4:0]);
	wire we_src_xy_hi_d     = r_st_we_d1 && (r_st_idx_d1[8:5] == 4'd0) && (r_st_idx_d1[4:0] == GHCI_S_BLT_SRC_XY[4:0]);
	wire we_size_hi_d       = r_st_we_d1 && (r_st_idx_d1[8:5] == 4'd0) && (r_st_idx_d1[4:0] == GHCI_S_BLT_SIZE[4:0]);
	wire we_clip_min_hi_d   = r_st_we_d1 && (r_st_idx_d1[8:5] == 4'd0) && (r_st_idx_d1[4:0] == GHCI_S_BLT_CLIP_MIN[4:0]);
	wire we_clip_max_hi_d   = r_st_we_d1 && (r_st_idx_d1[8:5] == 4'd0) && (r_st_idx_d1[4:0] == GHCI_S_BLT_CLIP_MAX[4:0]);
	wire we_resolve_hi_d    = r_st_we_d1 && (r_st_idx_d1[8:5] == 4'd0) && (r_st_idx_d1[4:0] == GHCI_S_BLT_RESOLVE[4:0]);
	wire we_c0_lo_d         = r_st_we_d2 && (r_st_idx_d2[8:5] == 4'd0) && (r_st_idx_d2[4:0] == GHCI_S_BLT_COLOR[4:0]);
	wire we_c1_lo_d         = r_st_we_d2 && (r_st_idx_d2[8:5] == 4'd0) && (r_st_idx_d2[4:0] == GHCI_S_BLT_COLOR1[4:0]);
	wire we_c2_lo_d         = r_st_we_d2 && (r_st_idx_d2[8:5] == 4'd0) && (r_st_idx_d2[4:0] == GHCI_S_BLT_COLOR2[4:0]);
	wire we_c3_lo_d         = r_st_we_d2 && (r_st_idx_d2[8:5] == 4'd0) && (r_st_idx_d2[4:0] == GHCI_S_BLT_COLOR3[4:0]);
	wire we_c0_hi_d         = r_st_we_d1 && (r_st_idx_d1[8:5] == 4'd0) && (r_st_idx_d1[4:0] == GHCI_S_BLT_COLOR[4:0]);
	wire we_c1_hi_d         = r_st_we_d2 && (r_st_idx_d2[8:5] == 4'd0) && (r_st_idx_d2[4:0] == GHCI_S_BLT_COLOR1[4:0]);
	wire we_c2_hi_d         = r_st_we_d1 && (r_st_idx_d1[8:5] == 4'd0) && (r_st_idx_d1[4:0] == GHCI_S_BLT_COLOR2[4:0]);
	wire we_c3_hi_d         = r_st_we_d2 && (r_st_idx_d2[8:5] == 4'd0) && (r_st_idx_d2[4:0] == GHCI_S_BLT_COLOR3[4:0]);
	wire we_dst_base_lo_d   = r_st_we_d3 && (r_st_idx_d3[8:5] == 4'd0) && (r_st_idx_d3[4:0] == GHCI_S_BLT_DST_BASE[4:0]);
	wire we_dst_stride_lo_d = r_st_we_d3 && (r_st_idx_d3[8:5] == 4'd0) && (r_st_idx_d3[4:0] == GHCI_S_BLT_DST_STRIDE[4:0]);
	wire we_src_base_lo_d   = r_st_we_d3 && (r_st_idx_d3[8:5] == 4'd0) && (r_st_idx_d3[4:0] == GHCI_S_BLT_SRC_BASE[4:0]);
	wire we_src_stride_lo_d = r_st_we_d3 && (r_st_idx_d3[8:5] == 4'd0) && (r_st_idx_d3[4:0] == GHCI_S_BLT_SRC_STRIDE[4:0]);
	wire we_src_slice_lo_d  = r_st_we_d3 && (r_st_idx_d3[8:5] == 4'd0) && (r_st_idx_d3[4:0] == GHCI_S_BLT_SRC_SLICE[4:0]);
	wire we_dst_slice_lo_d  = r_st_we_d3 && (r_st_idx_d3[8:5] == 4'd0) && (r_st_idx_d3[4:0] == GHCI_S_BLT_DST_SLICE[4:0]);
	wire we_depth_lo_d      = r_st_we_d3 && (r_st_idx_d3[8:5] == 4'd0) && (r_st_idx_d3[4:0] == GHCI_S_BLT_DEPTH[4:0]);
	wire we_src_xy_lo_d     = r_st_we_d4 && (r_st_idx_d4[8:5] == 4'd0) && (r_st_idx_d4[4:0] == GHCI_S_BLT_SRC_XY[4:0]);
	wire we_resolve_lo_d    = r_st_we_d4 && (r_st_idx_d4[8:5] == 4'd0) && (r_st_idx_d4[4:0] == GHCI_S_BLT_RESOLVE[4:0]);
	wire we_dst_xy_lo_d     = r_st_we_d4 && (r_st_idx_d4[8:5] == 4'd0) && (r_st_idx_d4[4:0] == GHCI_S_BLT_DST_XY[4:0]);
	wire we_size_lo_d       = r_st_we_d5 && (r_st_idx_d5[8:5] == 4'd0) && (r_st_idx_d5[4:0] == GHCI_S_BLT_SIZE[4:0]);
	wire we_clip_min_lo_d   = r_st_we_d5 && (r_st_idx_d5[8:5] == 4'd0) && (r_st_idx_d5[4:0] == GHCI_S_BLT_CLIP_MIN[4:0]);
	wire we_clip_max_lo_d   = r_st_we_d5 && (r_st_idx_d5[8:5] == 4'd0) && (r_st_idx_d5[4:0] == GHCI_S_BLT_CLIP_MAX[4:0]);

	wire we_op_lo = st_we && (st_idx[8:5] == 4'd0) && (st_idx[4:0] == GHCI_S_BLT_OP[4:0]);

	always @(posedge clk or posedge rst_cfg_high) begin
		if (rst_cfg_high) begin
			s_op <= 32'd0;
			s_dst_base <= 32'd0;
			s_dst_stride <= 32'd0;
			s_src_base <= 32'd0;
			s_src_stride <= 32'd0;
			s_src_slice <= 32'd0;
			s_dst_slice <= 32'd0;
			s_depth <= 32'd1;
			s_dst_xy <= 32'd0;
			s_src_xy <= 32'd0;
			s_size <= 32'd0;
			s_color <= 128'd0;
			s_color_1 <= 128'd0;
			s_clip_min <= 32'd0;
			s_clip_max <= 32'd0;
			s_resolve <= 32'd0;
		end else begin
			if (we_op_lo) s_op[15:0] <= st_wdata[15:0];
			if (we_op_hi_d) s_op[31:16] <= r_c_hi_buf0;
			if (we_dst_base_lo_d) s_dst_base[15:0] <= r_c_lo_buf0;
			if (we_dst_base_hi_d) s_dst_base[31:16] <= r_c_hi_buf0;
			if (we_dst_stride_lo_d) s_dst_stride[15:0] <= r_c_lo_buf0;
			if (we_dst_stride_hi_d) s_dst_stride[31:16] <= r_c_hi_buf0;
			if (we_src_base_lo_d) s_src_base[15:0] <= r_c_lo_buf0;
			if (we_src_base_hi_d) s_src_base[31:16] <= r_c_hi_buf0;
			if (we_src_stride_lo_d) s_src_stride[15:0] <= r_c_lo_buf0;
			if (we_src_stride_hi_d) s_src_stride[31:16] <= r_c_hi_buf0;
			if (we_src_slice_lo_d) s_src_slice[15:0] <= r_c_lo_buf0;
			if (we_src_slice_hi_d) s_src_slice[31:16] <= r_c_hi_buf0;
			if (we_dst_slice_lo_d) s_dst_slice[15:0] <= r_c_lo_buf0;
			if (we_dst_slice_hi_d) s_dst_slice[31:16] <= r_c_hi_buf0;
			if (we_depth_lo_d) s_depth[15:0] <= r_c_lo_buf0;
			if (we_depth_hi_d) s_depth[31:16] <= r_c_hi_buf0;
			if (we_dst_xy_lo_d) s_dst_xy[15:0] <= r_c_lo_buf1;
			if (we_dst_xy_hi_d) s_dst_xy[31:16] <= r_c_hi_buf1;
			if (we_src_xy_lo_d) s_src_xy[15:0] <= r_c_lo_buf0;
			if (we_src_xy_hi_d) s_src_xy[31:16] <= r_c_hi_buf1;
			if (we_size_lo_d) s_size[15:0] <= r_c_lo_buf1;
			if (we_size_hi_d) s_size[31:16] <= r_c_hi_buf1;
			if (we_clip_min_lo_d) s_clip_min[15:0] <= r_c_lo_buf1;
			if (we_clip_min_hi_d) s_clip_min[31:16] <= r_c_hi_buf1;
			if (we_clip_max_lo_d) s_clip_max[15:0] <= r_c_lo_buf1;
			if (we_clip_max_hi_d) s_clip_max[31:16] <= r_c_hi_buf1;
			if (we_resolve_lo_d) s_resolve[15:0] <= r_c_lo_buf0;
			if (we_resolve_hi_d) s_resolve[31:16] <= r_c_hi_buf1;

			if (we_c0_lo_d) s_color[15:0]    <= r_c_lo_buf1;
			if (we_c0_hi_d) s_color[31:16]   <= r_c_hi_buf0;
			if (we_c1_lo_d) s_color[47:32]   <= r_c_lo_buf1;
			if (we_c1_hi_d) s_color[63:48]   <= r_c_hi_buf0;
			if (we_c2_lo_d) s_color[79:64]   <= r_c_lo_buf1;
			if (we_c2_hi_d) s_color[95:80]   <= r_c_hi_buf0;
			if (we_c3_lo_d) s_color[111:96]  <= r_c_lo_buf1;
			if (we_c3_hi_d) s_color[127:112] <= r_c_hi_buf0;
			s_color_1 <= s_color;
		end
	end

	/* The operation, its pixel size and whether the engine does it. */
	assign op = s_op[1:0];
	assign op2 = s_op[2];
	assign resolve = s_resolve[8:0];
	assign blend = s_op[GHCI_BLT_OP_BLEND];
	assign rev = s_op[GHCI_BLT_OP_REVERSE];
	assign keep = s_op[GHCI_BLT_OP_KEEP +: 4];
	wire p128 = s_op[GHCI_BLT_OP_PS128];
	wire [1:0] bpp = s_op[9:8];
	wire [2:0] psl_raw = p128 ? 3'd4 : bpp == 2'd0 ? 3'd2 : bpp == 2'd1 ? 3'd1 : bpp == 2'd2 ? 3'd3 : 3'd0;
	wire [2:0] psl_int;
	assign psl_int = psl_raw;
	assign psl = psl_int;

	wire [1:0] op_in = s_op[1:0];
	wire blend_in = s_op[GHCI_BLT_OP_BLEND];
	wire rev_in = s_op[GHCI_BLT_OP_REVERSE];
	wire [3:0] keep_in = s_op[GHCI_BLT_OP_KEEP +: 4];
	wire p128_in = s_op[GHCI_BLT_OP_PS128];
	wire [1:0] bpp_in = s_op[9:8];
	wire [2:0] psl_in = p128_in ? 3'd4 : bpp_in == 2'd0 ? 3'd2 : bpp_in == 2'd1 ? 3'd1 : bpp_in == 2'd2 ? 3'd3 : 3'd0;
	wire tiled_in = op_in == GHCI_BLT_TILE || op_in == GHCI_BLT_UNTILE;
	wire op_ok_blend = (ENABLE_BLEND != 0) || !blend_in;
	wire op_ok_tile  = (ENABLE_TILE != 0) || !tiled_in;
	wire op_ok_in = op_ok_blend && op_ok_tile &&
		!(p128_in && bpp_in != 2'd0) && !(blend_in && (psl_in != 3'd2 || tiled_in)) &&
		!(rev_in && tiled_in) && !(tiled_in && psl_in != 3'd1 && psl_in != 3'd2) &&
		!(keep_in != 4'd0 && (tiled_in || blend_in || psl_in != 3'd2));

	(* max_fanout = 16 *) reg r_op_ok;
	always @(posedge clk or posedge rst_cfg_high) begin
		if (rst_cfg_high) begin
			r_op_ok <= 1'b1;
		end else if (r_op_we_d) begin
			r_op_ok <= op_ok_in;
		end
	end

	assign op_ok = r_op_ok;

	/* The clipped rectangle. */
	(* keep = "true", dont_touch = "true" *) reg [8:0] r_clip_en;
	always @(posedge clk) begin
		r_clip_en <= {9{s_clip_max != 32'd0}};
	end
	assign dx = {1'b0, s_dst_xy[15:0]};
	assign dy = {1'b0, s_dst_xy[31:16]};
	wire [16:0] dx_end, dy_end;
	wire [1:0] end_co_unused;

	am_add #(.W(17)) a_dxe (.a(dx), .b({1'b0, s_size[15:0]}), .ci(1'b0), .s(dx_end), .co(end_co_unused[0]));
	am_add #(.W(17)) a_dye (.a(dy), .b({1'b0, s_size[31:16]}), .ci(1'b0), .s(dy_end), .co(end_co_unused[1]));

	(* max_fanout = 16 *) reg [16:0] r_dx_end, r_dy_end;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_dx_end <= 17'd0;
			r_dy_end <= 17'd0;
		end else begin
			r_dx_end <= dx_end;
			r_dy_end <= dy_end;
		end
	end

	wire [16:0] cx0 = {1'b0, s_clip_min[15:0]};
	wire [16:0] cy0 = {1'b0, s_clip_min[31:16]};
	wire [16:0] cx1 = {1'b0, s_clip_max[15:0]};
	wire [16:0] cy1 = {1'b0, s_clip_max[31:16]};
	wire cx0_gt_lo = (cx0 > dx);
	wire cy0_gt_lo = (cy0 > dy);
	wire cx1_lt_lo = (cx1 < r_dx_end);
	wire cy1_lt_lo = (cy1 < r_dy_end);
	wire sel_x0_lo = r_clip_en[0] && cx0_gt_lo;
	wire sel_x0_md = r_clip_en[1] && cx0_gt_lo;
	wire sel_y0_lo = r_clip_en[2] && cy0_gt_lo;
	wire sel_y0_md = r_clip_en[3] && cy0_gt_lo;
	wire sel_x1_lo = r_clip_en[4] && cx1_lt_lo;
	wire sel_x1_md = r_clip_en[5] && cx1_lt_lo;
	wire sel_y1_lo = r_clip_en[6] && cy1_lt_lo;
	wire sel_y1_md = r_clip_en[7] && cy1_lt_lo;
	wire sel_x0_hi = r_clip_en[8] && cx0_gt_lo;
	wire sel_y0_hi = r_clip_en[8] && cy0_gt_lo;
	wire sel_x1_hi = r_clip_en[8] && cx1_lt_lo;
	wire sel_y1_hi = r_clip_en[8] && cy1_lt_lo;
	assign x0[7:0]  = sel_x0_lo ? cx0[7:0]  : dx[7:0];
	assign x0[15:8] = sel_x0_md ? cx0[15:8] : dx[15:8];
	assign x0[16]   = sel_x0_hi ? cx0[16]   : dx[16];
	assign y0[7:0]  = sel_y0_lo ? cy0[7:0]  : dy[7:0];
	assign y0[15:8] = sel_y0_md ? cy0[15:8] : dy[15:8];
	assign y0[16]   = sel_y0_hi ? cy0[16]   : dy[16];
	assign x1[7:0]  = sel_x1_lo ? cx1[7:0]  : r_dx_end[7:0];
	assign x1[15:8] = sel_x1_md ? cx1[15:8] : r_dx_end[15:8];
	assign x1[16]   = sel_x1_hi ? cx1[16]   : r_dx_end[16];
	assign y1[7:0]  = sel_y1_lo ? cy1[7:0]  : r_dy_end[7:0];
	assign y1[15:8] = sel_y1_md ? cy1[15:8] : r_dy_end[15:8];
	assign y1[16]   = sel_y1_hi ? cy1[16]   : r_dy_end[16];
	assign src_xy = s_src_xy;

	/* The bits below the pixel size, 2^psl - 1, by table. */
	function [31:0] low_bits;
		input [2:0] l;
		case (l)
		3'd0: low_bits = 32'h00000000;
		3'd1: low_bits = 32'h00000001;
		3'd2: low_bits = 32'h00000003;
		3'd3: low_bits = 32'h00000007;
		3'd4: low_bits = 32'h0000000F;
		3'd5: low_bits = 32'h0000001F;
		3'd6: low_bits = 32'h0000003F;
		default: low_bits = 32'h0000007F;
		endcase
	endfunction

	/* Bases and strides without the bits below the pixel size. */
	(* keep = "true", dont_touch = "true" *) wire [31:0] low = low_bits(psl_int);
	(* keep = "true", dont_touch = "true" *) reg [4:0] r_ps_oh_root;
	(* keep = "true", dont_touch = "true" *) reg [4:0] r_ps_oh_mid [0:3];
	(* keep = "true", dont_touch = "true" *) reg [4:0] r_ps_oh_g [1:15][0:1];
	wire [4:0] ps_oh_in = {
		p128_in,
		!p128_in && (bpp_in == 2'd2),
		!p128_in && (bpp_in == 2'd0),
		!p128_in && (bpp_in == 2'd1),
		!p128_in && (bpp_in == 2'd3)
	};
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_ps_oh_root <= 5'b00100;
		end else if (r_op_we_d) begin
			r_ps_oh_root <= ps_oh_in;
		end
	end
	integer pm, pg, pn;
	always @(posedge clk) begin
		for (pm = 0; pm < 4; pm = pm + 1)
			r_ps_oh_mid[pm] <= r_ps_oh_root;
		for (pg = 1; pg < 16; pg = pg + 1)
			for (pn = 0; pn < 2; pn = pn + 1)
				r_ps_oh_g[pg][pn] <= r_ps_oh_mid[pg / 4];
	end
	wire [3:0] low_base = 4'b0000;
	wire [31:0] mask = ~low;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			s_dst_base_hi <= 32'd0;
			s_src_base_hi <= 32'd0;
		end else if (st_we) begin
			if (st_idx == GHCI_S_BLT_DST_BASE_HI) s_dst_base_hi <= st_wdata;
			if (st_idx == GHCI_S_BLT_SRC_BASE_HI) s_src_base_hi <= st_wdata;
		end
	end

	assign dbase = s_dst_base & mask;
	assign dbase_hi = s_dst_base_hi;
	assign sbase = s_src_base & mask;
	assign sbase_hi = s_src_base_hi;
	assign dstride = s_dst_stride & mask;
	assign sstride = s_src_stride & mask;
	assign src_slice = s_src_slice & mask;
	assign dst_slice = s_dst_slice & mask;
	assign depth = s_depth[15:0] != 16'd0 ? s_depth[15:0] : 16'd1;

	/*
	 * Registered 128-bit FILL pattern (replicated across 16-byte chunks of fill_line).
	 * Updates 1 cycle after STATE_BLT_OP or STATE_BLT_COLOR* write, well before S_WR/S_BURST/S_BLEND.
	 */
	wire [127:0] w_fill_pat;
	(* dont_touch = "true" *) wire [3:0] low_grp [1:15][0:1];
	genvar g, gn;
	generate
		for (g = 0; g < 16; g = g + 1) begin : g_fill_byte
			for (gn = 0; gn < 2; gn = gn + 1) begin : g_nib
				if (g == 0) begin : g_b0
					assign w_fill_pat[gn*4 +: 4] = s_color[gn*4 +: 4];
				end else begin : g_bn
					wire [4:0] oh = r_ps_oh_g[g][gn];
					localparam integer G1  = g & 1;
					localparam integer G3  = g & 3;
					localparam integer G7  = g & 7;
					localparam integer G15 = g & 15;
					wire [3:0] d0 = (g < 8) ? s_color[{4'd0,         gn[0], 2'b00} +: 4] : s_color_1[{4'd0,         gn[0], 2'b00} +: 4];
					wire [3:0] d1 = (g < 8) ? s_color[{G1[3:0],      gn[0], 2'b00} +: 4] : s_color_1[{G1[3:0],      gn[0], 2'b00} +: 4];
					wire [3:0] d2 = (g < 8) ? s_color[{G3[3:0],      gn[0], 2'b00} +: 4] : s_color_1[{G3[3:0],      gn[0], 2'b00} +: 4];
					wire [3:0] d3 = (g < 8) ? s_color[{G7[3:0],      gn[0], 2'b00} +: 4] : s_color_1[{G7[3:0],      gn[0], 2'b00} +: 4];
					wire [3:0] d4 = (g < 8) ? s_color[{G15[3:0],     gn[0], 2'b00} +: 4] : s_color_1[{G15[3:0],     gn[0], 2'b00} +: 4];
					assign w_fill_pat[g*8 + gn*4 +: 4] =
						({4{oh[0]}} & d0) | ({4{oh[1]}} & d1) | ({4{oh[2]}} & d2) |
						({4{oh[3]}} & d3) | ({4{oh[4]}} & d4);
				end
			end
		end
	endgenerate

	(* dont_touch = "true", extract_reset = "no" *) reg [127:0] r_fill_pat [0:(LINE_BYTES/16)-1];
	genvar fk;
	generate
		for (fk = 0; fk < LINE_BYTES / 16; fk = fk + 1) begin : g_fill_rep
			always @(posedge clk) begin
				r_fill_pat[fk] <= w_fill_pat;
			end
			assign fill_line[fk*128 +: 128] = r_fill_pat[fk];
		end
	endgenerate

	wire unused_ok = &{1'b0, s_op[31:20], s_op[15:14], s_op[11:10], s_op[7:5], s_op[3],
		s_resolve[31:9], end_co_unused, s_depth[31:16], s_color_2, s_color_3};
endmodule

`default_nettype wire
