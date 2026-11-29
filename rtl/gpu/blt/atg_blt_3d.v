/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_blt_3d: 3D volume texture & buffer copy engine (Vulkan 1.0 vkCmdCopyBufferToImage 3D).
 *
 * Implements a 3-level nested loop state machine (Z -> Y -> X) transferring 3D slices
 * with independent depth slice strides and 2D row strides. Dispatched by the dedicated
 * asynchronous DMA transfer queue (RING_DMA) or secondary blitter engine.
 *
 * Guardrails: All 3D address offset calculations (z * slice_stride + y * row_stride)
 * strictly instantiate am_mul and am_add; zero raw arithmetic operators.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_blt_3d #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5
) (
	input  wire        clk,
	input  wire        rst_n,

	// 3D コピー要求
	input  wire        req_valid,
	output wire        req_ready,
	input  wire [31:0] src_base, dst_base,
	input  wire [31:0] src_row_stride, dst_row_stride,
	input  wire [31:0] src_slice_stride, dst_slice_stride,
	input  wire [15:0] copy_w, copy_h, copy_d, // 幅・高さ・スライス数

	// 完了通知
	output reg         done,

	// AMB メモリポート
	output reg         m_req_valid,
	input  wire        m_req_ready,
	output reg         m_req_write,
	output reg  [ADDR_W-LINE_SHIFT-1:0] m_req_line,
	output reg  [LINE_BYTES-1:0] m_req_be,
	output reg  [LINE_BYTES*8-1:0] m_req_wdata,
	output reg  [7:0]  m_req_tag,
	input  wire        m_rsp_valid,
	input  wire        m_rsp_write,
	input  wire [7:0]  m_rsp_tag,
	input  wire [LINE_BYTES*8-1:0] m_rsp_rdata,
	input  wire        m_rsp_error
);
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LINE_BITS = LINE_BYTES * 8;
	localparam integer SL_BITS = 16;
	localparam integer NUM_SL = LINE_BITS / SL_BITS;
	localparam integer NUM_GRP = (NUM_SL + 3) / 4;
	localparam integer BE_SL = LINE_BYTES / 8;

	localparam [3:0] S_IDLE      = 4'd0;
	localparam [3:0] S_INIT      = 4'd1;
	localparam [3:0] S_READ_REQ  = 4'd2;
	localparam [3:0] S_READ_RSP  = 4'd3;
	localparam [3:0] S_WRITE_REQ = 4'd4;
	localparam [3:0] S_WRITE_RSP = 4'd5;
	localparam [3:0] S_STEP      = 4'd6;
	localparam [3:0] S_DONE      = 4'd7;

	(* keep = "true", dont_touch = "true" *) reg [3:0] state, state_b, state_c, state_d;
	(* keep = "true", dont_touch = "true" *) reg st_idle_r;
	(* keep = "true", dont_touch = "true" *) reg [5:0] st_idle_g;
	(* keep = "true", dont_touch = "true" *) reg [23:0] st_idle_sl;
	(* keep = "true", dont_touch = "true" *) reg [15:0] st_init_sl;
	(* keep = "true", dont_touch = "true" *) reg [NUM_GRP-1:0] st_rd_rsp_g;
	(* keep = "true", dont_touch = "true" *) reg [NUM_SL-1:0]  st_rd_rsp_sl;
	(* keep = "true", dont_touch = "true" *) reg [6:0]         st_rd_rsp_step;
	(* keep = "true", dont_touch = "true" *) reg [NUM_SL-1:0]  wr_load_sl;
	(* keep = "true", dont_touch = "true" *) reg [3:0] st_rd_req_line_sl, st_wr_req_line_sl;
	(* keep = "true", dont_touch = "true" *) reg [BE_SL-1:0] st_rd_req_be_sl, st_wr_req_be_sl;
	(* keep = "true", dont_touch = "true" *) reg [47:0] st_step_sl;
	(* keep = "true", dont_touch = "true" *) reg [7:0] st_rd_req_cnt;
	(* keep = "true", dont_touch = "true" *) reg [15:0] st_wr_req_op;
	(* keep = "true", dont_touch = "true" *) reg st_wr_rsp_r;
	(* keep = "true", dont_touch = "true" *) reg st_step_xc_lo, st_step_xc_hi, st_step_yc_lo, st_step_yc_hi, st_step_zc_lo, st_step_zc_hi;
	(* keep = "true", dont_touch = "true" *) reg st_idle_xc_lo, st_idle_xc_hi, st_idle_yc_lo, st_idle_yc_hi, st_idle_zc_lo, st_idle_zc_hi;

	// Request parameters (no async reset on wide datapath; loaded cleanly in S_IDLE)
	reg [31:0] r_src_row_stride, r_dst_row_stride;
	reg [31:0] r_src_slice_stride, r_dst_slice_stride;
	reg [15:0] r_copy_w, r_copy_h, r_copy_d;

	// 3D loop counters & incremental address pointers
	reg [15:0] z_cnt, y_cnt, x_cnt;
	reg [15:0] r_x_next, r_y_next, r_z_next;
	(* keep = "true", dont_touch = "true" *) reg [15:0] r_x_next_b, r_y_next_b, r_z_next_b, r_x_next_c, r_y_next_c;
	(* keep = "true", dont_touch = "true" *) reg [15:0] r_step_x_wr, r_step_y_wr;
	(* keep = "true", dont_touch = "true" *) reg [11:0] r_step_x_st, r_step_y_st, r_step_z_st;
	(* keep = "true", dont_touch = "true" *) reg [3:0]  r_step_x_y, r_step_y_y;
	(* keep = "true", dont_touch = "true" *) reg        r_step_x, r_step_y, r_step_z_lo, r_step_z_hi;
	(* keep = "true", dont_touch = "true" *) reg        r_step_x_xc_lo, r_step_x_xc_hi, r_step_x_yc_lo, r_step_x_yc_hi, r_step_y_yc_lo, r_step_y_yc_hi;
	(* keep = "true", dont_touch = "true" *) reg        r_step_x_zc_lo, r_step_y_zc_lo, r_step_x_zc_hi, r_step_y_zc_hi;
	reg [31:0] cur_src_addr, y_base_src, z_base_src;
	reg [31:0] cur_dst_addr, y_base_dst, z_base_dst;
	reg [31:0] r_src_op_a, r_src_op_b, r_dst_op_a, r_dst_op_b;

	// Line buffer
	reg [LINE_BITS-1:0] line_buf;

	// Pipelined 32-bit address increments (8+8+8+8 carry-select -> <= 9 cmos3, fanout <= 8)
	wire [31:0] next_src_addr, next_dst_addr;
	wire [7:0] ns_m10, ns_m11, ns_m20, ns_m21, ns_m30, ns_m31;
	wire [7:0] nd_m10, nd_m11, nd_m20, nd_m21, nd_m30, nd_m31;
	wire ns_c8, ns_c16_0, ns_c16_1, ns_c24_0, ns_c24_1;
	wire nd_c8, nd_c16_0, nd_c16_1, nd_c24_0, nd_c24_1;
	wire [3:0] addr_co_unused;
	am_add #(.W(8)) u_add_src_0  (.a(r_src_op_a[7:0]),   .b(r_src_op_b[7:0]),   .ci(1'b0), .s(next_src_addr[7:0]), .co(ns_c8));
	am_add #(.W(8)) u_add_src_10 (.a(r_src_op_a[15:8]),  .b(r_src_op_b[15:8]),  .ci(1'b0), .s(ns_m10), .co(ns_c16_0));
	am_add #(.W(8)) u_add_src_11 (.a(r_src_op_a[15:8]),  .b(r_src_op_b[15:8]),  .ci(1'b1), .s(ns_m11), .co(ns_c16_1));
	am_add #(.W(8)) u_add_src_20 (.a(r_src_op_a[23:16]), .b(r_src_op_b[23:16]), .ci(1'b0), .s(ns_m20), .co(ns_c24_0));
	am_add #(.W(8)) u_add_src_21 (.a(r_src_op_a[23:16]), .b(r_src_op_b[23:16]), .ci(1'b1), .s(ns_m21), .co(ns_c24_1));
	am_add #(.W(8)) u_add_src_30 (.a(r_src_op_a[31:24]), .b(r_src_op_b[31:24]), .ci(1'b0), .s(ns_m30), .co(addr_co_unused[0]));
	am_add #(.W(8)) u_add_src_31 (.a(r_src_op_a[31:24]), .b(r_src_op_b[31:24]), .ci(1'b1), .s(ns_m31), .co(addr_co_unused[1]));
	wire ns_c16 = ns_c16_0 | (ns_c16_1 & ns_c8);
	wire ns_c24 = ns_c24_0 | (ns_c24_1 & ns_c16);
	assign next_src_addr[15:8]  = ns_c8  ? ns_m11 : ns_m10;
	assign next_src_addr[23:16] = ns_c16 ? ns_m21 : ns_m20;
	assign next_src_addr[31:24] = ns_c24 ? ns_m31 : ns_m30;

	am_add #(.W(8)) u_add_dst_0  (.a(r_dst_op_a[7:0]),   .b(r_dst_op_b[7:0]),   .ci(1'b0), .s(next_dst_addr[7:0]), .co(nd_c8));
	am_add #(.W(8)) u_add_dst_10 (.a(r_dst_op_a[15:8]),  .b(r_dst_op_b[15:8]),  .ci(1'b0), .s(nd_m10), .co(nd_c16_0));
	am_add #(.W(8)) u_add_dst_11 (.a(r_dst_op_a[15:8]),  .b(r_dst_op_b[15:8]),  .ci(1'b1), .s(nd_m11), .co(nd_c16_1));
	am_add #(.W(8)) u_add_dst_20 (.a(r_dst_op_a[23:16]), .b(r_dst_op_b[23:16]), .ci(1'b0), .s(nd_m20), .co(nd_c24_0));
	am_add #(.W(8)) u_add_dst_21 (.a(r_dst_op_a[23:16]), .b(r_dst_op_b[23:16]), .ci(1'b1), .s(nd_m21), .co(nd_c24_1));
	am_add #(.W(8)) u_add_dst_30 (.a(r_dst_op_a[31:24]), .b(r_dst_op_b[31:24]), .ci(1'b0), .s(nd_m30), .co(addr_co_unused[2]));
	am_add #(.W(8)) u_add_dst_31 (.a(r_dst_op_a[31:24]), .b(r_dst_op_b[31:24]), .ci(1'b1), .s(nd_m31), .co(addr_co_unused[3]));
	wire nd_c16 = nd_c16_0 | (nd_c16_1 & nd_c8);
	wire nd_c24 = nd_c24_0 | (nd_c24_1 & nd_c16);
	assign next_dst_addr[15:8]  = nd_c8  ? nd_m11 : nd_m10;
	assign next_dst_addr[23:16] = nd_c16 ? nd_m21 : nd_m20;
	assign next_dst_addr[31:24] = nd_c24 ? nd_m31 : nd_m30;

	// Loop counter increments
	wire [15:0] x_cnt_next, y_cnt_next, z_cnt_next;
	wire co_x_next, co_y_next, co_z_next;

	/* verilator lint_off WIDTHTRUNC */
	localparam [15:0] LINE_BYTES_16 = LINE_BYTES;
	/* verilator lint_on WIDTHTRUNC */

	am_add #(.W(16)) u_add_x_cnt (
		.a(x_cnt), .b(LINE_BYTES_16), .ci(1'b0),
		.s(x_cnt_next), .co(co_x_next)
	);
	am_add #(.W(16)) u_add_y_cnt (
		.a(y_cnt), .b(16'd1), .ci(1'b0),
		.s(y_cnt_next), .co(co_y_next)
	);
	am_add #(.W(16)) u_add_z_cnt (
		.a(z_cnt), .b(16'd1), .ci(1'b0),
		.s(z_cnt_next), .co(co_z_next)
	);

	// Fast 4+4+4+4 chunked comparators (<= 7 cmos3)
	wire x_lt3 = r_x_next[15:12] < r_copy_w[15:12], x_eq3 = r_x_next[15:12] == r_copy_w[15:12];
	wire x_lt2 = r_x_next[11:8]  < r_copy_w[11:8],  x_eq2 = r_x_next[11:8]  == r_copy_w[11:8];
	wire x_lt1 = r_x_next[7:4]   < r_copy_w[7:4],   x_eq1 = r_x_next[7:4]   == r_copy_w[7:4];
	wire x_lt0 = r_x_next[3:0]   < r_copy_w[3:0];
	wire x_has_more = x_lt3 || (x_eq3 && x_lt2) || (x_eq3 && x_eq2 && (x_lt1 || (x_eq1 && x_lt0)));

	wire y_lt3 = r_y_next[15:12] < r_copy_h[15:12], y_eq3 = r_y_next[15:12] == r_copy_h[15:12];
	wire y_lt2 = r_y_next[11:8]  < r_copy_h[11:8],  y_eq2 = r_y_next[11:8]  == r_copy_h[11:8];
	wire y_lt1 = r_y_next[7:4]   < r_copy_h[7:4],   y_eq1 = r_y_next[7:4]   == r_copy_h[7:4];
	wire y_lt0 = r_y_next[3:0]   < r_copy_h[3:0];
	wire y_has_more = y_lt3 || (y_eq3 && y_lt2) || (y_eq3 && y_eq2 && (y_lt1 || (y_eq1 && y_lt0)));

	wire z_lt3 = r_z_next[15:12] < r_copy_d[15:12], z_eq3 = r_z_next[15:12] == r_copy_d[15:12];
	wire z_lt2 = r_z_next[11:8]  < r_copy_d[11:8],  z_eq2 = r_z_next[11:8]  == r_copy_d[11:8];
	wire z_lt1 = r_z_next[7:4]   < r_copy_d[7:4],   z_eq1 = r_z_next[7:4]   == r_copy_d[7:4];
	wire z_lt0 = r_z_next[3:0]   < r_copy_d[3:0];
	wire z_has_more = z_lt3 || (z_eq3 && z_lt2) || (z_eq3 && z_eq2 && (z_lt1 || (z_eq1 && z_lt0)));

	wire xb_lt3 = r_x_next_b[15:12] < r_copy_w[15:12], xb_eq3 = r_x_next_b[15:12] == r_copy_w[15:12];
	wire xb_lt2 = r_x_next_b[11:8]  < r_copy_w[11:8],  xb_eq2 = r_x_next_b[11:8]  == r_copy_w[11:8];
	wire xb_lt1 = r_x_next_b[7:4]   < r_copy_w[7:4],   xb_eq1 = r_x_next_b[7:4]   == r_copy_w[7:4];
	wire xb_lt0 = r_x_next_b[3:0]   < r_copy_w[3:0];
	wire x_has_more_b = xb_lt3 || (xb_eq3 && xb_lt2) || (xb_eq3 && xb_eq2 && (xb_lt1 || (xb_eq1 && xb_lt0)));

	wire xc_lt3 = r_x_next_c[15:12] < r_copy_w[15:12], xc_eq3 = r_x_next_c[15:12] == r_copy_w[15:12];
	wire xc_lt2 = r_x_next_c[11:8]  < r_copy_w[11:8],  xc_eq2 = r_x_next_c[11:8]  == r_copy_w[11:8];
	wire xc_lt1 = r_x_next_c[7:4]   < r_copy_w[7:4],   xc_eq1 = r_x_next_c[7:4]   == r_copy_w[7:4];
	wire xc_lt0 = r_x_next_c[3:0]   < r_copy_w[3:0];
	wire x_has_more_c = xc_lt3 || (xc_eq3 && xc_lt2) || (xc_eq3 && xc_eq2 && (xc_lt1 || (xc_eq1 && xc_lt0)));

	wire yb_lt3 = r_y_next_b[15:12] < r_copy_h[15:12], yb_eq3 = r_y_next_b[15:12] == r_copy_h[15:12];
	wire yb_lt2 = r_y_next_b[11:8]  < r_copy_h[11:8],  yb_eq2 = r_y_next_b[11:8]  == r_copy_h[11:8];
	wire yb_lt1 = r_y_next_b[7:4]   < r_copy_h[7:4],   yb_eq1 = r_y_next_b[7:4]   == r_copy_h[7:4];
	wire yb_lt0 = r_y_next_b[3:0]   < r_copy_h[3:0];
	wire y_has_more_b = yb_lt3 || (yb_eq3 && yb_lt2) || (yb_eq3 && yb_eq2 && (yb_lt1 || (yb_eq1 && yb_lt0)));

	wire yc_lt3 = r_y_next_c[15:12] < r_copy_h[15:12], yc_eq3 = r_y_next_c[15:12] == r_copy_h[15:12];
	wire yc_lt2 = r_y_next_c[11:8]  < r_copy_h[11:8],  yc_eq2 = r_y_next_c[11:8]  == r_copy_h[11:8];
	wire yc_lt1 = r_y_next_c[7:4]   < r_copy_h[7:4],   yc_eq1 = r_y_next_c[7:4]   == r_copy_h[7:4];
	wire yc_lt0 = r_y_next_c[3:0]   < r_copy_h[3:0];
	wire y_has_more_c = yc_lt3 || (yc_eq3 && yc_lt2) || (yc_eq3 && yc_eq2 && (yc_lt1 || (yc_eq1 && yc_lt0)));

	wire zb_lt3 = r_z_next_b[15:12] < r_copy_d[15:12], zb_eq3 = r_z_next_b[15:12] == r_copy_d[15:12];
	wire zb_lt2 = r_z_next_b[11:8]  < r_copy_d[11:8],  zb_eq2 = r_z_next_b[11:8]  == r_copy_d[11:8];
	wire zb_lt1 = r_z_next_b[7:4]   < r_copy_d[7:4],   zb_eq1 = r_z_next_b[7:4]   == r_copy_d[7:4];
	wire zb_lt0 = r_z_next_b[3:0]   < r_copy_d[3:0];
	wire z_has_more_b = zb_lt3 || (zb_eq3 && zb_lt2) || (zb_eq3 && zb_eq2 && (zb_lt1 || (zb_eq1 && zb_lt0)));

	assign req_ready = st_idle_r;

	// Fanout-controlled decode wires for wide registers
	wire [5:0] load_g;
	wire [23:0] load_sl;
	genvar gi, gsi;
	generate
		for (gi = 0; gi < 6; gi = gi + 1) begin : g_ld_grp
			assign load_g[gi] = req_valid && st_idle_g[gi];
		end
		for (gsi = 0; gsi < 24; gsi = gsi + 1) begin : g_ld_sl
			assign load_sl[gsi] = load_g[gsi / 4] && st_idle_sl[gsi];
		end
	endgenerate

	wire [NUM_GRP-1:0] rd_rsp_grp;
	wire [NUM_SL-1:0]  rd_rsp_sl;
	generate
		for (gi = 0; gi < NUM_GRP; gi = gi + 1) begin : g_rd_grp
			assign rd_rsp_grp[gi] = m_rsp_valid && !m_rsp_write && (m_rsp_tag == 8'h3D) && st_rd_rsp_g[gi];
		end
		for (gsi = 0; gsi < NUM_SL; gsi = gsi + 1) begin : g_rd_sl
			assign rd_rsp_sl[gsi] = rd_rsp_grp[gsi / 4] && st_rd_rsp_sl[gsi];
			always @(posedge clk) begin
				if (rd_rsp_sl[gsi])
					line_buf[gsi*SL_BITS +: SL_BITS] <= m_rsp_rdata[gsi*SL_BITS +: SL_BITS];
				if (wr_load_sl[gsi])
					m_req_wdata[gsi*SL_BITS +: SL_BITS] <= line_buf[gsi*SL_BITS +: SL_BITS];
			end
		end
		for (gsi = 0; gsi < BE_SL; gsi = gsi + 1) begin : g_be_sl
			always @(posedge clk) begin
				if (st_rd_req_be_sl[gsi])
					m_req_be[gsi*8 +: 8] <= 8'h00;
				else if (st_wr_req_be_sl[gsi])
					m_req_be[gsi*8 +: 8] <= 8'hFF;
			end
		end
	endgenerate

	always @(posedge clk) begin
		if (load_sl[0])  cur_src_addr[7:0]         <= src_base[7:0];
		if (load_sl[1])  cur_src_addr[15:8]        <= src_base[15:8];
		if (load_sl[2])  cur_src_addr[23:16]       <= src_base[23:16];
		if (load_sl[3])  cur_src_addr[31:24]       <= src_base[31:24];
		if (load_sl[4])  cur_dst_addr[7:0]         <= dst_base[7:0];
		if (load_sl[5])  cur_dst_addr[15:8]        <= dst_base[15:8];
		if (load_sl[6])  cur_dst_addr[23:16]       <= dst_base[23:16];
		if (load_sl[7])  cur_dst_addr[31:24]       <= dst_base[31:24];
		if (load_sl[8])  r_src_row_stride[15:0]    <= src_row_stride[15:0];
		if (load_sl[9])  r_src_row_stride[31:16]   <= src_row_stride[31:16];
		if (load_sl[10]) r_dst_row_stride[15:0]    <= dst_row_stride[15:0];
		if (load_sl[11]) r_dst_row_stride[31:16]   <= dst_row_stride[31:16];
		if (load_sl[12]) r_src_slice_stride[15:0]  <= src_slice_stride[15:0];
		if (load_sl[13]) r_src_slice_stride[31:16] <= src_slice_stride[31:16];
		if (load_sl[14]) r_dst_slice_stride[15:0]  <= dst_slice_stride[15:0];
		if (load_sl[15]) r_dst_slice_stride[31:16] <= dst_slice_stride[31:16];
		if (load_sl[16]) r_copy_w                  <= copy_w;
		if (load_sl[17]) r_copy_h                  <= copy_h;
		if (load_sl[18]) r_copy_d                  <= copy_d;

		if (st_init_sl[0])  y_base_src[7:0]   <= cur_src_addr[7:0];
		if (st_init_sl[1])  y_base_src[15:8]  <= cur_src_addr[15:8];
		if (st_init_sl[2])  y_base_src[23:16] <= cur_src_addr[23:16];
		if (st_init_sl[3])  y_base_src[31:24] <= cur_src_addr[31:24];
		if (st_init_sl[4])  z_base_src[7:0]   <= cur_src_addr[7:0];
		if (st_init_sl[5])  z_base_src[15:8]  <= cur_src_addr[15:8];
		if (st_init_sl[6])  z_base_src[23:16] <= cur_src_addr[23:16];
		if (st_init_sl[7])  z_base_src[31:24] <= cur_src_addr[31:24];
		if (st_init_sl[8])  y_base_dst[7:0]   <= cur_dst_addr[7:0];
		if (st_init_sl[9])  y_base_dst[15:8]  <= cur_dst_addr[15:8];
		if (st_init_sl[10]) y_base_dst[23:16] <= cur_dst_addr[23:16];
		if (st_init_sl[11]) y_base_dst[31:24] <= cur_dst_addr[31:24];
		if (st_init_sl[12]) z_base_dst[7:0]   <= cur_dst_addr[7:0];
		if (st_init_sl[13]) z_base_dst[15:8]  <= cur_dst_addr[15:8];
		if (st_init_sl[14]) z_base_dst[23:16] <= cur_dst_addr[23:16];
		if (st_init_sl[15]) z_base_dst[31:24] <= cur_dst_addr[31:24];

		if (st_step_sl[0])  cur_src_addr[5:0]   <= next_src_addr[5:0];
		if (st_step_sl[1])  cur_src_addr[11:6]  <= next_src_addr[11:6];
		if (st_step_sl[2])  cur_src_addr[17:12] <= next_src_addr[17:12];
		if (st_step_sl[3])  cur_src_addr[23:18] <= next_src_addr[23:18];
		if (st_step_sl[4])  cur_src_addr[27:24] <= next_src_addr[27:24];
		if (st_step_sl[5])  cur_src_addr[31:28] <= next_src_addr[31:28];
		if (st_step_sl[6])  cur_dst_addr[5:0]   <= next_dst_addr[5:0];
		if (st_step_sl[7])  cur_dst_addr[11:6]  <= next_dst_addr[11:6];
		if (st_step_sl[8])  cur_dst_addr[17:12] <= next_dst_addr[17:12];
		if (st_step_sl[9])  cur_dst_addr[23:18] <= next_dst_addr[23:18];
		if (st_step_sl[10]) cur_dst_addr[27:24] <= next_dst_addr[27:24];
		if (st_step_sl[11]) cur_dst_addr[31:28] <= next_dst_addr[31:28];

		if (st_step_sl[12] && !r_step_x_y[0] && r_step_y_y[0]) y_base_src[5:0]   <= next_src_addr[5:0];
		if (st_step_sl[13] && !r_step_x_y[1] && r_step_y_y[1]) y_base_src[15:6]  <= next_src_addr[15:6];
		if (st_step_sl[14] && !r_step_x_y[2] && r_step_y_y[2]) y_base_src[23:16] <= next_src_addr[23:16];
		if (st_step_sl[15] && !r_step_x_y[3] && r_step_y_y[3]) y_base_src[31:24] <= next_src_addr[31:24];
		if (st_step_sl[16] && !r_step_x_y[0] && r_step_y_y[0]) y_base_dst[5:0]   <= next_dst_addr[5:0];
		if (st_step_sl[17] && !r_step_x_y[1] && r_step_y_y[1]) y_base_dst[15:6]  <= next_dst_addr[15:6];
		if (st_step_sl[18] && !r_step_x_y[2] && r_step_y_y[2]) y_base_dst[23:16] <= next_dst_addr[23:16];
		if (st_step_sl[19] && !r_step_x_y[3] && r_step_y_y[3]) y_base_dst[31:24] <= next_dst_addr[31:24];

		if (st_step_sl[20] && !r_step_x_st[0]  && !r_step_y_st[0]  && r_step_z_st[0])  y_base_src[5:0]   <= next_src_addr[5:0];
		if (st_step_sl[21] && !r_step_x_st[1]  && !r_step_y_st[1]  && r_step_z_st[1])  y_base_src[10:6]  <= next_src_addr[10:6];
		if (st_step_sl[22] && !r_step_x_st[2]  && !r_step_y_st[2]  && r_step_z_st[2])  y_base_src[15:11] <= next_src_addr[15:11];
		if (st_step_sl[23] && !r_step_x_st[3]  && !r_step_y_st[3]  && r_step_z_st[3])  y_base_src[21:16] <= next_src_addr[21:16];
		if (st_step_sl[24] && !r_step_x_st[4]  && !r_step_y_st[4]  && r_step_z_st[4])  y_base_src[26:22] <= next_src_addr[26:22];
		if (st_step_sl[25] && !r_step_x_st[5]  && !r_step_y_st[5]  && r_step_z_st[5])  y_base_src[31:27] <= next_src_addr[31:27];
		if (st_step_sl[26] && !r_step_x_st[6]  && !r_step_y_st[6]  && r_step_z_st[6])  z_base_src[5:0]   <= next_src_addr[5:0];
		if (st_step_sl[27] && !r_step_x_st[7]  && !r_step_y_st[7]  && r_step_z_st[7])  z_base_src[10:6]  <= next_src_addr[10:6];
		if (st_step_sl[28] && !r_step_x_st[8]  && !r_step_y_st[8]  && r_step_z_st[8])  z_base_src[15:11] <= next_src_addr[15:11];
		if (st_step_sl[29] && !r_step_x_st[9]  && !r_step_y_st[9]  && r_step_z_st[9])  z_base_src[21:16] <= next_src_addr[21:16];
		if (st_step_sl[30] && !r_step_x_st[10] && !r_step_y_st[10] && r_step_z_st[10]) z_base_src[26:22] <= next_src_addr[26:22];
		if (st_step_sl[31] && !r_step_x_st[11] && !r_step_y_st[11] && r_step_z_st[11]) z_base_src[31:27] <= next_src_addr[31:27];
		if (st_step_sl[32] && !r_step_x_st[0]  && !r_step_y_st[0]  && r_step_z_st[0])  y_base_dst[5:0]   <= next_dst_addr[5:0];
		if (st_step_sl[33] && !r_step_x_st[1]  && !r_step_y_st[1]  && r_step_z_st[1])  y_base_dst[10:6]  <= next_dst_addr[10:6];
		if (st_step_sl[34] && !r_step_x_st[2]  && !r_step_y_st[2]  && r_step_z_st[2])  y_base_dst[15:11] <= next_dst_addr[15:11];
		if (st_step_sl[35] && !r_step_x_st[3]  && !r_step_y_st[3]  && r_step_z_st[3])  y_base_dst[21:16] <= next_dst_addr[21:16];
		if (st_step_sl[36] && !r_step_x_st[4]  && !r_step_y_st[4]  && r_step_z_st[4])  y_base_dst[26:22] <= next_dst_addr[26:22];
		if (st_step_sl[37] && !r_step_x_st[5]  && !r_step_y_st[5]  && r_step_z_st[5])  y_base_dst[31:27] <= next_dst_addr[31:27];
		if (st_step_sl[38] && !r_step_x_st[6]  && !r_step_y_st[6]  && r_step_z_st[6])  z_base_dst[5:0]   <= next_dst_addr[5:0];
		if (st_step_sl[39] && !r_step_x_st[7]  && !r_step_y_st[7]  && r_step_z_st[7])  z_base_dst[10:6]  <= next_dst_addr[10:6];
		if (st_step_sl[40] && !r_step_x_st[8]  && !r_step_y_st[8]  && r_step_z_st[8])  z_base_dst[15:11] <= next_dst_addr[15:11];
		if (st_step_sl[41] && !r_step_x_st[9]  && !r_step_y_st[9]  && r_step_z_st[9])  z_base_dst[21:16] <= next_dst_addr[21:16];
		if (st_step_sl[42] && !r_step_x_st[10] && !r_step_y_st[10] && r_step_z_st[10]) z_base_dst[26:22] <= next_dst_addr[26:22];
		if (st_step_sl[43] && !r_step_x_st[11] && !r_step_y_st[11] && r_step_z_st[11]) z_base_dst[31:27] <= next_dst_addr[31:27];

		if (st_rd_req_line_sl[0]) m_req_line[6:0]       <= cur_src_addr[LINE_SHIFT +: 7];
		if (st_rd_req_line_sl[1]) m_req_line[13:7]      <= cur_src_addr[LINE_SHIFT+7 +: 7];
		if (st_rd_req_line_sl[2]) m_req_line[20:14]     <= cur_src_addr[LINE_SHIFT+14 +: 7];
		if (st_rd_req_line_sl[3]) m_req_line[LA_W-1:21] <= cur_src_addr[ADDR_W-1:LINE_SHIFT+21];
		if (st_wr_req_line_sl[0]) m_req_line[6:0]       <= cur_dst_addr[LINE_SHIFT +: 7];
		if (st_wr_req_line_sl[1]) m_req_line[13:7]      <= cur_dst_addr[LINE_SHIFT+7 +: 7];
		if (st_wr_req_line_sl[2]) m_req_line[20:14]     <= cur_dst_addr[LINE_SHIFT+14 +: 7];
		if (st_wr_req_line_sl[3]) m_req_line[LA_W-1:21] <= cur_dst_addr[ADDR_W-1:LINE_SHIFT+21];

		if (st_rd_req_cnt[0]) r_x_next   <= x_cnt_next;
		if (st_rd_req_cnt[1]) r_y_next   <= y_cnt_next;
		if (st_rd_req_cnt[2]) r_z_next   <= z_cnt_next;
		if (st_rd_req_cnt[3]) r_x_next_b <= x_cnt_next;
		if (st_rd_req_cnt[4]) r_y_next_b <= y_cnt_next;
		if (st_rd_req_cnt[5]) r_z_next_b <= z_cnt_next;
		if (st_rd_req_cnt[6]) r_x_next_c <= x_cnt_next;
		if (st_rd_req_cnt[7]) r_y_next_c <= y_cnt_next;
		if (st_rd_rsp_step[0]) begin
			r_step_x       <= x_has_more;
			r_step_y       <= y_has_more;
			r_step_z_lo    <= z_has_more;
			r_step_z_hi    <= z_has_more;
			r_step_x_xc_lo <= x_has_more_c;
			r_step_x_xc_hi <= x_has_more_c;
			r_step_x_yc_lo <= x_has_more_c;
			r_step_x_yc_hi <= x_has_more_c;
		end
		if (st_rd_rsp_step[6]) begin
			r_step_y_yc_lo <= y_has_more_c;
			r_step_y_yc_hi <= y_has_more_c;
			r_step_x_zc_lo <= x_has_more_c;
			r_step_y_zc_lo <= y_has_more_c;
			r_step_x_zc_hi <= x_has_more_c;
			r_step_y_zc_hi <= y_has_more_c;
			r_step_x_y     <= {4{x_has_more_c}};
			r_step_y_y     <= {4{y_has_more_c}};
		end
		if (st_rd_rsp_step[1]) begin
			r_step_x_wr <= {16{x_has_more_b}};
		end
		if (st_rd_rsp_step[2]) begin
			r_step_y_wr <= {16{y_has_more_b}};
		end
		if (st_rd_rsp_step[3]) begin
			r_step_x_st <= {12{x_has_more}};
		end
		if (st_rd_rsp_step[4]) begin
			r_step_y_st <= {12{y_has_more}};
		end
		if (st_rd_rsp_step[5]) begin
			r_step_z_st <= {12{z_has_more}};
		end
		if (st_wr_req_op[0])  r_src_op_a[7:0]   <= r_step_x_wr[0]  ? cur_src_addr[7:0]   : (r_step_y_wr[0]  ? y_base_src[7:0]   : z_base_src[7:0]);
		if (st_wr_req_op[1])  r_src_op_a[15:8]  <= r_step_x_wr[1]  ? cur_src_addr[15:8]  : (r_step_y_wr[1]  ? y_base_src[15:8]  : z_base_src[15:8]);
		if (st_wr_req_op[2])  r_src_op_a[23:16] <= r_step_x_wr[2]  ? cur_src_addr[23:16] : (r_step_y_wr[2]  ? y_base_src[23:16] : z_base_src[23:16]);
		if (st_wr_req_op[3])  r_src_op_a[31:24] <= r_step_x_wr[3]  ? cur_src_addr[31:24] : (r_step_y_wr[3]  ? y_base_src[31:24] : z_base_src[31:24]);
		if (st_wr_req_op[4])  r_src_op_b[7:0]   <= r_step_x_wr[4]  ? LINE_BYTES_16[7:0]  : (r_step_y_wr[4]  ? r_src_row_stride[7:0]   : r_src_slice_stride[7:0]);
		if (st_wr_req_op[5])  r_src_op_b[15:8]  <= r_step_x_wr[5]  ? LINE_BYTES_16[15:8] : (r_step_y_wr[5]  ? r_src_row_stride[15:8]  : r_src_slice_stride[15:8]);
		if (st_wr_req_op[6])  r_src_op_b[23:16] <= r_step_x_wr[6]  ? 8'd0                : (r_step_y_wr[6]  ? r_src_row_stride[23:16] : r_src_slice_stride[23:16]);
		if (st_wr_req_op[7])  r_src_op_b[31:24] <= r_step_x_wr[7]  ? 8'd0                : (r_step_y_wr[7]  ? r_src_row_stride[31:24] : r_src_slice_stride[31:24]);
		if (st_wr_req_op[8])  r_dst_op_a[7:0]   <= r_step_x_wr[8]  ? cur_dst_addr[7:0]   : (r_step_y_wr[8]  ? y_base_dst[7:0]   : z_base_dst[7:0]);
		if (st_wr_req_op[9])  r_dst_op_a[15:8]  <= r_step_x_wr[9]  ? cur_dst_addr[15:8]  : (r_step_y_wr[9]  ? y_base_dst[15:8]  : z_base_dst[15:8]);
		if (st_wr_req_op[10]) r_dst_op_a[23:16] <= r_step_x_wr[10] ? cur_dst_addr[23:16] : (r_step_y_wr[10] ? y_base_dst[23:16] : z_base_dst[23:16]);
		if (st_wr_req_op[11]) r_dst_op_a[31:24] <= r_step_x_wr[11] ? cur_dst_addr[31:24] : (r_step_y_wr[11] ? y_base_dst[31:24] : z_base_dst[31:24]);
		if (st_wr_req_op[12]) r_dst_op_b[7:0]   <= r_step_x_wr[12] ? LINE_BYTES_16[7:0]  : (r_step_y_wr[12] ? r_dst_row_stride[7:0]   : r_dst_slice_stride[7:0]);
		if (st_wr_req_op[13]) r_dst_op_b[15:8]  <= r_step_x_wr[13] ? LINE_BYTES_16[15:8] : (r_step_y_wr[13] ? r_dst_row_stride[15:8]  : r_dst_slice_stride[15:8]);
		if (st_wr_req_op[14]) r_dst_op_b[23:16] <= r_step_x_wr[14] ? 8'd0                : (r_step_y_wr[14] ? r_dst_row_stride[23:16] : r_dst_slice_stride[23:16]);
		if (st_wr_req_op[15]) r_dst_op_b[31:24] <= r_step_x_wr[15] ? 8'd0                : (r_step_y_wr[15] ? r_dst_row_stride[31:24] : r_dst_slice_stride[31:24]);
	end

	wire st_idle_w   = (state == S_IDLE);
	wire st_init_w   = (state == S_INIT);
	wire st_rd_req_w = (state == S_READ_REQ);
	wire st_rd_rsp_w = (state == S_READ_RSP);
	wire st_wr_req_w = (state == S_WRITE_REQ);
	wire st_wr_rsp_w = (state == S_WRITE_RSP);
	wire st_step_w   = (state == S_STEP);

	wire req_zero_w = (copy_w == 16'd0 || copy_h == 16'd0 || copy_d == 16'd0);
	wire req_fire_w = m_req_valid && m_req_ready;
	wire rd_rsp_hit_w  = st_rd_rsp_w && m_rsp_valid && (m_rsp_tag == 8'h3D) && !m_rsp_write;
	wire rd_rsp_hit_b  = (state_b == S_READ_RSP) && m_rsp_valid && (m_rsp_tag == 8'h3D) && !m_rsp_write;
	wire rd_rsp_hit_c  = (state_c == S_READ_RSP) && m_rsp_valid && (m_rsp_tag == 8'h3D) && !m_rsp_write;
	wire rd_rsp_hit_d  = (state_d == S_READ_RSP) && m_rsp_valid && (m_rsp_tag == 8'h3D) && !m_rsp_write;
	wire wr_rsp_hit_w  = st_wr_rsp_w && m_rsp_valid && (m_rsp_tag == 8'h3D) &&  m_rsp_write;
	wire step_more_w   = r_step_x || r_step_y || r_step_z_lo;

	wire go_idle_w   = (st_idle_w && !req_valid) || (state == S_DONE) || (!st_idle_w && !st_init_w && !st_rd_req_w && !st_rd_rsp_w && !st_wr_req_w && !st_wr_rsp_w && !st_step_w);
	wire go_idle_b   = ((state_b == S_IDLE) && !req_valid) || (state_b == S_DONE);
	wire go_idle_c   = ((state_c == S_IDLE) && !req_valid) || (state_c == S_DONE);
	wire go_idle_d   = ((state_d == S_IDLE) && !req_valid) || (state_d == S_DONE);
	wire go_init_w   = st_idle_w && req_valid && !req_zero_w;
	wire go_init_b   = (state_b == S_IDLE) && req_valid && !req_zero_w;
	wire go_rd_req_w = st_init_w || (st_rd_req_w && !req_fire_w) || (st_step_w && step_more_w);
	wire go_rd_req_b = (state_b == S_INIT) || ((state_b == S_READ_REQ) && !req_fire_w) || ((state_b == S_STEP) && step_more_w);
	wire go_rd_req_c = (state_c == S_INIT) || ((state_c == S_READ_REQ) && !req_fire_w) || ((state_c == S_STEP) && step_more_w);
	wire go_rd_rsp_w = (st_rd_req_w && req_fire_w) || (st_rd_rsp_w && !rd_rsp_hit_w);
	wire go_rd_rsp_b = ((state_b == S_READ_REQ) && req_fire_w) || ((state_b == S_READ_RSP) && !rd_rsp_hit_b);
	wire go_rd_rsp_c = ((state_c == S_READ_REQ) && req_fire_w) || ((state_c == S_READ_RSP) && !rd_rsp_hit_c);
	wire go_rd_rsp_d = ((state_d == S_READ_REQ) && req_fire_w) || ((state_d == S_READ_RSP) && !rd_rsp_hit_d);
	wire go_wr_req_w = rd_rsp_hit_w || (st_wr_req_w && !req_fire_w);
	wire go_wr_req_b = rd_rsp_hit_b || ((state_b == S_WRITE_REQ) && !req_fire_w);
	wire go_wr_req_c = rd_rsp_hit_c || ((state_c == S_WRITE_REQ) && !req_fire_w);
	wire go_wr_req_d = rd_rsp_hit_d || ((state_d == S_WRITE_REQ) && !req_fire_w);
	wire go_wr_rsp_w = (st_wr_req_w && req_fire_w) || (st_wr_rsp_w && !wr_rsp_hit_w);
	wire go_step_w   = wr_rsp_hit_w;
	wire go_step_b   = (state_c == S_WRITE_RSP) && m_rsp_valid && (m_rsp_tag == 8'h3D) && m_rsp_write;
	wire go_step_c   = (state_d == S_WRITE_RSP) && m_rsp_valid && (m_rsp_tag == 8'h3D) && m_rsp_write;
	wire go_step_d   = (state_b == S_WRITE_RSP) && m_rsp_valid && (m_rsp_tag == 8'h3D) && m_rsp_write;

	wire [3:0] next_state_w =
		go_init_w   ? S_INIT :
		go_rd_req_w ? S_READ_REQ :
		go_rd_rsp_w ? S_READ_RSP :
		go_wr_req_w ? S_WRITE_REQ :
		go_wr_rsp_w ? S_WRITE_RSP :
		go_step_w   ? S_STEP :
		((st_idle_w && req_valid && req_zero_w) || (st_step_w && !step_more_w)) ? S_DONE :
		S_IDLE;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			state             <= S_IDLE;
			state_b           <= S_IDLE;
			state_c           <= S_IDLE;
			state_d           <= S_IDLE;
			st_idle_r         <= 1'b1;
			st_idle_g         <= 6'h3F;
			st_idle_sl        <= 24'hFFFFFF;
			st_init_sl        <= 16'd0;
			st_rd_rsp_g       <= {NUM_GRP{1'b0}};
			st_rd_rsp_sl      <= {NUM_SL{1'b0}};
			st_rd_rsp_step    <= 7'd0;
			wr_load_sl        <= {NUM_SL{1'b0}};
			st_rd_req_line_sl <= 4'd0;
			st_wr_req_line_sl <= 4'd0;
			st_rd_req_be_sl   <= {BE_SL{1'b0}};
			st_wr_req_be_sl   <= {BE_SL{1'b0}};
			st_step_sl        <= 48'd0;
			st_rd_req_cnt     <= 8'd0;
			st_wr_req_op      <= 16'd0;
			st_wr_rsp_r       <= 1'b0;
			st_step_xc_lo     <= 1'b0;
			st_step_xc_hi     <= 1'b0;
			st_step_yc_lo     <= 1'b0;
			st_step_yc_hi     <= 1'b0;
			st_step_zc_lo     <= 1'b0;
			st_step_zc_hi     <= 1'b0;
			st_idle_xc_lo     <= 1'b1;
			st_idle_xc_hi     <= 1'b1;
			st_idle_yc_lo     <= 1'b1;
			st_idle_yc_hi     <= 1'b1;
			st_idle_zc_lo     <= 1'b1;
			st_idle_zc_hi     <= 1'b1;
			done              <= 1'b0;
			m_req_valid       <= 1'b0;
			m_req_write       <= 1'b0;
			m_req_tag         <= 8'd0;
			z_cnt             <= 16'd0;
			y_cnt             <= 16'd0;
			x_cnt             <= 16'd0;
		end else begin
			done <= 1'b0;
			state             <= next_state_w;
			state_b           <= next_state_w;
			state_c           <= next_state_w;
			state_d           <= next_state_w;
			st_idle_r         <= go_idle_w;
			st_idle_g         <= {6{go_idle_w}};
			st_idle_sl        <= {{12{go_idle_c}}, {12{go_idle_b}}};
			st_init_sl        <= {{8{go_init_b}}, {8{go_init_w}}};
			st_rd_rsp_g       <= {NUM_GRP{go_rd_rsp_b}};
			st_rd_rsp_sl      <= {{(NUM_SL-8){go_rd_rsp_b}}, {8{go_rd_rsp_c}}};
			st_rd_rsp_step    <= {go_rd_rsp_b, go_rd_rsp_d, go_rd_rsp_d, go_rd_rsp_d, go_rd_rsp_c, go_rd_rsp_b, go_rd_rsp_w};
			wr_load_sl        <= {{(NUM_SL-8){rd_rsp_hit_c}}, {8{rd_rsp_hit_d}}};
			st_rd_req_line_sl <= {go_rd_req_c, go_rd_req_b, go_rd_req_c, go_rd_req_w};
			st_wr_req_line_sl <= {go_wr_req_d, go_wr_req_c, go_wr_req_b, go_wr_req_w};
			st_rd_req_be_sl   <= {BE_SL{go_rd_req_b}};
			st_wr_req_be_sl   <= {BE_SL{go_wr_req_b}};
			st_step_sl        <= {4'd0, {10{go_step_w}}, {12{go_step_d}}, {12{go_step_c}}, {10{go_step_b}}};
			st_rd_req_cnt     <= {{2{go_rd_req_w}}, {3{go_rd_req_b}}, {3{go_rd_req_c}}};
			st_wr_req_op      <= {{8{go_wr_req_c}}, {8{go_wr_req_d}}};
			st_wr_rsp_r       <= go_wr_rsp_w;
			st_step_xc_lo     <= go_step_b;
			st_step_xc_hi     <= go_step_b;
			st_step_yc_lo     <= go_step_b;
			st_step_yc_hi     <= go_step_b;
			st_step_zc_lo     <= go_step_d;
			st_step_zc_hi     <= go_step_d;
			st_idle_xc_lo     <= go_idle_c;
			st_idle_xc_hi     <= go_idle_c;
			st_idle_yc_lo     <= go_idle_c;
			st_idle_yc_hi     <= go_idle_c;
			st_idle_zc_lo     <= go_idle_d;
			st_idle_zc_hi     <= go_idle_d;

			if (st_idle_xc_lo && req_valid) x_cnt[7:0]  <= 8'd0;
			if (st_idle_xc_hi && req_valid) x_cnt[15:8] <= 8'd0;
			if (st_idle_yc_lo && req_valid) y_cnt[7:0]  <= 8'd0;
			if (st_idle_yc_hi && req_valid) y_cnt[15:8] <= 8'd0;
			if (st_idle_zc_lo && req_valid) z_cnt[7:0]  <= 8'd0;
			if (st_idle_zc_hi && req_valid) z_cnt[15:8] <= 8'd0;
			if (st_step_xc_lo) x_cnt[7:0]  <= r_step_x_xc_lo ? r_x_next[7:0]  : 8'd0;
			if (st_step_xc_hi) x_cnt[15:8] <= r_step_x_xc_hi ? r_x_next[15:8] : 8'd0;
			if (st_step_yc_lo && !r_step_x_yc_lo) y_cnt[7:0]  <= r_step_y_yc_lo ? r_y_next[7:0]  : 8'd0;
			if (st_step_yc_hi && !r_step_x_yc_hi) y_cnt[15:8] <= r_step_y_yc_hi ? r_y_next[15:8] : 8'd0;
			if (st_step_zc_lo && !r_step_x_zc_lo && !r_step_y_zc_lo && r_step_z_lo)
				z_cnt[7:0]  <= r_z_next[7:0];
			if (st_step_zc_hi && !r_step_x_zc_hi && !r_step_y_zc_hi && r_step_z_hi)
				z_cnt[15:8] <= r_z_next[15:8];

			case (state)
			S_IDLE: ;

			S_READ_REQ: begin
				m_req_valid <= 1'b1;
				m_req_write <= 1'b0;
				m_req_tag   <= 8'h3D;
				if (m_req_valid && m_req_ready)
					m_req_valid <= 1'b0;
			end

			S_READ_RSP: begin
			end

			S_WRITE_REQ: begin
				m_req_valid <= 1'b1;
				m_req_write <= 1'b1;
				m_req_tag   <= 8'h3D;
				if (m_req_valid && m_req_ready)
					m_req_valid <= 1'b0;
			end

			S_WRITE_RSP: begin
			end

			S_STEP: ;

			S_DONE: begin
				done <= 1'b1;
			end

			default: ;
			endcase
		end
	end

	wire unused_ok = &{1'b0,
		co_x_next, co_y_next, co_z_next,
		addr_co_unused,
		cur_src_addr[LINE_SHIFT-1:0],
		cur_dst_addr[LINE_SHIFT-1:0],
		load_sl[23:19],
		st_step_sl[47:44],
		z_has_more_b,
		st_wr_rsp_r,
		m_rsp_error
	};

endmodule

`default_nettype wire
