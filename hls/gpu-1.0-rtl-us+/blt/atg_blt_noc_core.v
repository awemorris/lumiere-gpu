/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_blt_noc_core: Stage 4 FPGA UltraScale+ LUT6-optimized & pipelined XLS RTL.
 * - Replaces combinational am_mul(LAT=0) with pipelined DSP48E2 am_mul(LAT=2)
 * - Splits 25-level Stage 0 datapath into 4 balanced pipeline stages (s0..s3)
 * - Uses am_skid_usp #(.RST_DATA(0), .SYNC_RST(1)) on streaming ports
 * - Separates control (sync reset) and datapath (no reset) registers
 * - arith-lint = 0 (all arithmetic via am_add/am_sub/am_mul/am_shift)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_blt_noc_core (
	input  wire         clk,
	input  wire         rst_n,
	input  wire [631:0] _cmd_r,
	input  wire         _cmd_r_vld,
	input  wire         _rsp_s_rdy,
	input  wire         _amb_req_s_rdy,
	input  wire [265:0] _amb_rsp_r,
	input  wire         _amb_rsp_r_vld,
	output wire         _cmd_r_rdy,
	output wire [321:0] _rsp_s,
	output wire         _rsp_s_vld,
	output wire [324:0] _amb_req_s,
	output wire         _amb_req_s_vld,
	output wire         _amb_rsp_r_rdy
);
	localparam [2:0] BLT_OP_FILL    = 3'd0;
	localparam [2:0] BLT_OP_COPY_2D = 3'd1;
	localparam [2:0] BLT_OP_COPY_3D = 3'd2;

	localparam [4:0] BLT_PX_32B  = 5'd4;
	localparam [4:0] BLT_PX_64B  = 5'd8;
	localparam [4:0] BLT_PX_128B = 5'd16;

	/* Input skid buffer */
	wire [631:0] cmd_skid;
	wire         cmd_skid_vld;
	wire         cmd_skid_rdy;
	am_skid_usp #(.W(632), .RST_DATA(0), .SYNC_RST(1)) u_cmd_skid (
		.clk(clk), .rst_n(rst_n),
		.in_valid(_cmd_r_vld), .in_ready(_cmd_r_rdy), .in_data(_cmd_r),
		.out_valid(cmd_skid_vld), .out_ready(cmd_skid_rdy), .out_data(cmd_skid)
	);

	/* Unpack BltCmd */
	wire [2:0]   c_op               = cmd_skid[631:629];
	wire [4:0]   c_px_bytes         = cmd_skid[628:624];
	wire [31:0]  c_src_base         = cmd_skid[623:592];
	wire [31:0]  c_dst_base         = cmd_skid[591:560];
	wire [31:0]  c_src_row_stride   = cmd_skid[559:528];
	wire [31:0]  c_dst_row_stride   = cmd_skid[527:496];
	wire [31:0]  c_src_slice_stride = cmd_skid[495:464];
	wire [31:0]  c_dst_slice_stride = cmd_skid[463:432];
	wire [15:0]  c_src_x            = cmd_skid[431:416];
	wire [15:0]  c_src_y            = cmd_skid[415:400];
	wire [15:0]  c_dst_x            = cmd_skid[399:384];
	wire [15:0]  c_dst_y            = cmd_skid[383:368];
	wire [15:0]  c_z                = cmd_skid[367:352];
	wire [15:0]  c_w                = cmd_skid[351:336];
	wire [15:0]  c_h                = cmd_skid[335:320];
	wire [15:0]  c_clip_min_x       = cmd_skid[319:304];
	wire [15:0]  c_clip_min_y       = cmd_skid[303:288];
	wire [15:0]  c_clip_max_x       = cmd_skid[287:272];
	wire [15:0]  c_clip_max_y       = cmd_skid[271:256];
	wire [127:0] c_fill_color       = cmd_skid[255:128];
	wire [127:0] c_msaa_samples     = cmd_skid[127:0];

	/* Stage 0a: end_x, end_y, x0, y0, max_x, max_y, fill_data, MSAA partial sums */
	wire [15:0] x0_c = (c_dst_x > c_clip_min_x) ? c_dst_x : c_clip_min_x;
	wire [15:0] y0_c = (c_dst_y > c_clip_min_y) ? c_dst_y : c_clip_min_y;
	wire [16:0] end_x_c, end_y_c;
	wire end_x_co, end_y_co;
	am_add #(.W(17)) u_end_x (.a({1'b0, c_dst_x}), .b({1'b0, c_w}), .ci(1'b0), .s(end_x_c), .co(end_x_co));
	am_add #(.W(17)) u_end_y (.a({1'b0, c_dst_y}), .b({1'b0, c_h}), .ci(1'b0), .s(end_y_c), .co(end_y_co));

	wire [16:0] max_x_c = (c_clip_max_x == 16'd0) ? 17'h0FFFF : {1'b0, c_clip_max_x};
	wire [16:0] max_y_c = (c_clip_max_y == 16'd0) ? 17'h0FFFF : {1'b0, c_clip_max_y};

	reg [15:0] s0a_x0, s0a_y0;
	reg [16:0] s0a_end_x, s0a_end_y, s0a_max_x, s0a_max_y;
	reg [127:0] s0a_fill_data;
	reg         s0a_is_read, s0a_is_3d;
	reg [4:0]   s0a_px_bytes;
	reg [31:0]  s0a_src_base, s0a_dst_base;
	reg [31:0]  s0a_src_row_stride, s0a_dst_row_stride;
	reg [31:0]  s0a_src_slice_stride, s0a_dst_slice_stride;
	reg [15:0]  s0a_src_x, s0a_src_y, s0a_z;
	reg [8:0]   s0a_sum_r01, s0a_sum_r23, s0a_sum_g01, s0a_sum_g23;
	reg [8:0]   s0a_sum_b01, s0a_sum_b23, s0a_sum_a01, s0a_sum_a23;

	/* Stage 0b: x1, y1, rect_valid, rect_w, rect_h */
	wire [16:0] x1 = (s0a_end_x < s0a_max_x) ? s0a_end_x : s0a_max_x;
	wire [16:0] y1 = (s0a_end_y < s0a_max_y) ? s0a_end_y : s0a_max_y;
	wire rect_valid_c = (x1 > {1'b0, s0a_x0}) && (y1 > {1'b0, s0a_y0});

	wire [15:0] rect_w_raw, rect_h_raw;
	wire rect_w_bo, rect_h_bo;
	am_sub #(.W(16)) u_rw (.a(x1[15:0]), .b(s0a_x0), .bi(1'b0), .d(rect_w_raw), .bo(rect_w_bo));
	am_sub #(.W(16)) u_rh (.a(y1[15:0]), .b(s0a_y0), .bi(1'b0), .d(rect_h_raw), .bo(rect_h_bo));

	wire [64:0] rect_c = rect_valid_c ?
		{s0a_x0, s0a_y0, rect_w_raw, rect_h_raw, 1'b1} : 65'd0;
	wire [15:0] rect_x_c = rect_valid_c ? s0a_x0 : 16'd0;
	wire [15:0] rect_y_c = rect_valid_c ? s0a_y0 : 16'd0;

	reg [127:0] fill_data_c;
	always @(*) begin
		case (c_px_bytes)
			BLT_PX_32B:  fill_data_c = {4{c_fill_color[31:0]}};
			BLT_PX_64B:  fill_data_c = {c_fill_color[63:0], c_fill_color[63:0]};
			BLT_PX_128B: fill_data_c = c_fill_color;
			default:     fill_data_c = {4{c_fill_color[31:0]}};
		endcase
	end

	/* MSAA 4x UNORM8 partial sums (8-bit + 8-bit -> 9-bit) */
	function [7:0] msaa_ch;
		input [127:0] smp;
		input integer idx;
		input integer ch;
		begin
			msaa_ch = smp[idx*32 + ch*8 +: 8];
		end
	endfunction

	wire [8:0] sum_r01, sum_r23, sum_g01, sum_g23, sum_b01, sum_b23, sum_a01, sum_a23;
	wire [7:0] msaa_co;
	am_add #(.W(9)) u_sr01 (.a({1'b0, msaa_ch(c_msaa_samples,0,3)}), .b({1'b0, msaa_ch(c_msaa_samples,1,3)}), .ci(1'b0), .s(sum_r01), .co(msaa_co[0]));
	am_add #(.W(9)) u_sr23 (.a({1'b0, msaa_ch(c_msaa_samples,2,3)}), .b({1'b0, msaa_ch(c_msaa_samples,3,3)}), .ci(1'b0), .s(sum_r23), .co(msaa_co[1]));
	am_add #(.W(9)) u_sg01 (.a({1'b0, msaa_ch(c_msaa_samples,0,2)}), .b({1'b0, msaa_ch(c_msaa_samples,1,2)}), .ci(1'b0), .s(sum_g01), .co(msaa_co[2]));
	am_add #(.W(9)) u_sg23 (.a({1'b0, msaa_ch(c_msaa_samples,2,2)}), .b({1'b0, msaa_ch(c_msaa_samples,3,2)}), .ci(1'b0), .s(sum_g23), .co(msaa_co[3]));
	am_add #(.W(9)) u_sb01 (.a({1'b0, msaa_ch(c_msaa_samples,0,1)}), .b({1'b0, msaa_ch(c_msaa_samples,1,1)}), .ci(1'b0), .s(sum_b01), .co(msaa_co[4]));
	am_add #(.W(9)) u_sb23 (.a({1'b0, msaa_ch(c_msaa_samples,2,1)}), .b({1'b0, msaa_ch(c_msaa_samples,3,1)}), .ci(1'b0), .s(sum_b23), .co(msaa_co[5]));
	am_add #(.W(9)) u_sa01 (.a({1'b0, msaa_ch(c_msaa_samples,0,0)}), .b({1'b0, msaa_ch(c_msaa_samples,1,0)}), .ci(1'b0), .s(sum_a01), .co(msaa_co[6]));
	am_add #(.W(9)) u_sa23 (.a({1'b0, msaa_ch(c_msaa_samples,2,0)}), .b({1'b0, msaa_ch(c_msaa_samples,3,0)}), .ci(1'b0), .s(sum_a23), .co(msaa_co[7]));

	/* Pipeline control: s0a -> s0 -> s1 -> s2 (am_mul LAT=2) -> s3 -> s4 (p0/p1) */
	reg s0a_vld, s0_vld, s1_vld, s2_vld, s3_vld, s4_vld;
	wire s4_rdy;
	wire pipe_en = ~s4_vld | s4_rdy;
	assign cmd_skid_rdy = pipe_en;

	/* Stage 0 registers (datapath, no reset) */
	reg [64:0]  s0_rect;
	reg [127:0] s0_fill_data;
	reg         s0_is_read, s0_is_3d;
	reg [4:0]   s0_px_bytes;
	reg [31:0]  s0_src_base, s0_dst_base;
	reg [31:0]  s0_src_row_stride, s0_dst_row_stride;
	reg [31:0]  s0_src_slice_stride, s0_dst_slice_stride;
	reg [15:0]  s0_src_x, s0_src_y, s0_rect_x, s0_rect_y, s0_z;
	reg [8:0]   s0_sum_r01, s0_sum_r23, s0_sum_g01, s0_sum_g23;
	reg [8:0]   s0_sum_b01, s0_sum_b23, s0_sum_a01, s0_sum_a23;

	/* Stage 1 & Stage 2: DSP48E2 am_mul (LAT=2) + sideband delay */
	wire [47:0] mul_sz_full, mul_sy_full, mul_dz_full, mul_dy_full;
	wire [20:0] mul_sx, mul_dx;
	am_mul #(.AW(16), .BW(32), .SIGNED(0), .LAT(2)) u_mul_sz (.clk(clk), .en(pipe_en), .a(s0_z),      .b(s0_src_slice_stride), .p(mul_sz_full));
	am_mul #(.AW(16), .BW(32), .SIGNED(0), .LAT(2)) u_mul_sy (.clk(clk), .en(pipe_en), .a(s0_src_y),  .b(s0_src_row_stride),   .p(mul_sy_full));
	am_mul #(.AW(16), .BW(32), .SIGNED(0), .LAT(2)) u_mul_dz (.clk(clk), .en(pipe_en), .a(s0_z),      .b(s0_dst_slice_stride), .p(mul_dz_full));
	am_mul #(.AW(16), .BW(32), .SIGNED(0), .LAT(2)) u_mul_dy (.clk(clk), .en(pipe_en), .a(s0_rect_y), .b(s0_dst_row_stride),   .p(mul_dy_full));
	am_mul #(.AW(16), .BW(5),  .SIGNED(0), .LAT(2)) u_mul_sx (.clk(clk), .en(pipe_en), .a(s0_src_x),  .b(s0_px_bytes),         .p(mul_sx));
	am_mul #(.AW(16), .BW(5),  .SIGNED(0), .LAT(2)) u_mul_dx (.clk(clk), .en(pipe_en), .a(s0_rect_x), .b(s0_px_bytes),         .p(mul_dx));

	reg [64:0]  s1_rect, s2_rect;
	reg [127:0] s1_fill_data, s2_fill_data;
	reg         s1_is_read, s2_is_read, s1_is_3d, s2_is_3d;
	reg [4:0]   s1_px_bytes, s2_px_bytes;
	reg [31:0]  s1_src_base, s2_src_base, s1_dst_base, s2_dst_base;
	reg [15:0]  s1_src_x, s2_src_x, s1_rect_x, s2_rect_x;
	reg [8:0]   s1_sum_r01, s1_sum_r23, s1_sum_g01, s1_sum_g23;
	reg [8:0]   s1_sum_b01, s1_sum_b23, s1_sum_a01, s1_sum_a23;
	reg [31:0]  s2_resolved_px;

	/* Stage 1 -> 2 MSAA final sum & RNE rounding */
	wire [9:0] sum_r, sum_g, sum_b, sum_a;
	wire [3:0] sum_co;
	am_add #(.W(10)) u_sr (.a({1'b0, s1_sum_r01}), .b({1'b0, s1_sum_r23}), .ci(1'b0), .s(sum_r), .co(sum_co[0]));
	am_add #(.W(10)) u_sg (.a({1'b0, s1_sum_g01}), .b({1'b0, s1_sum_g23}), .ci(1'b0), .s(sum_g), .co(sum_co[1]));
	am_add #(.W(10)) u_sb (.a({1'b0, s1_sum_b01}), .b({1'b0, s1_sum_b23}), .ci(1'b0), .s(sum_b), .co(sum_co[2]));
	am_add #(.W(10)) u_sa (.a({1'b0, s1_sum_a01}), .b({1'b0, s1_sum_a23}), .ci(1'b0), .s(sum_a), .co(sum_co[3]));

	wire [7:0] r_inc, g_inc, b_inc, a_inc;
	wire [3:0] inc_co;
	am_add #(.W(8)) u_ri (.a(sum_r[9:2]), .b(8'd1), .ci(1'b0), .s(r_inc), .co(inc_co[0]));
	am_add #(.W(8)) u_gi (.a(sum_g[9:2]), .b(8'd1), .ci(1'b0), .s(g_inc), .co(inc_co[1]));
	am_add #(.W(8)) u_bi (.a(sum_b[9:2]), .b(8'd1), .ci(1'b0), .s(b_inc), .co(inc_co[2]));
	am_add #(.W(8)) u_ai (.a(sum_a[9:2]), .b(8'd1), .ci(1'b0), .s(a_inc), .co(inc_co[3]));

	wire [7:0] r_rne = ((sum_r[1:0] == 2'd3) || ((sum_r[1:0] == 2'd2) && sum_r[2])) ? r_inc : sum_r[9:2];
	wire [7:0] g_rne = ((sum_g[1:0] == 2'd3) || ((sum_g[1:0] == 2'd2) && sum_g[2])) ? g_inc : sum_g[9:2];
	wire [7:0] b_rne = ((sum_b[1:0] == 2'd3) || ((sum_b[1:0] == 2'd2) && sum_b[2])) ? b_inc : sum_b[9:2];
	wire [7:0] a_rne = ((sum_a[1:0] == 2'd3) || ((sum_a[1:0] == 2'd2) && sum_a[2])) ? a_inc : sum_a[9:2];

	/* Stage 2 -> 3: First-level 32-bit address adds */
	wire [31:0] s2_src_a, s2_src_b, s2_dst_a, s2_dst_b;
	wire [3:0]  s2_add_co;
	wire [31:0] s2_src_x_term = s2_is_3d ? {16'd0, s2_src_x} : {11'd0, mul_sx};
	wire [31:0] s2_dst_x_term = s2_is_3d ? {16'd0, s2_rect_x} : {11'd0, mul_dx};
	wire [31:0] s2_src_z_term = s2_is_3d ? mul_sz_full[31:0] : 32'd0;
	wire [31:0] s2_dst_z_term = s2_is_3d ? mul_dz_full[31:0] : 32'd0;

	am_add #(.W(32)) u_sa1 (.a(s2_src_base),       .b(mul_sy_full[31:0]), .ci(1'b0), .s(s2_src_a), .co(s2_add_co[0]));
	am_add #(.W(32)) u_sb1 (.a(s2_src_z_term),     .b(s2_src_x_term),     .ci(1'b0), .s(s2_src_b), .co(s2_add_co[1]));
	am_add #(.W(32)) u_da1 (.a(s2_dst_base),       .b(mul_dy_full[31:0]), .ci(1'b0), .s(s2_dst_a), .co(s2_add_co[2]));
	am_add #(.W(32)) u_db1 (.a(s2_dst_z_term),     .b(s2_dst_x_term),     .ci(1'b0), .s(s2_dst_b), .co(s2_add_co[3]));

	reg [64:0]  s3_rect;
	reg [127:0] s3_fill_data;
	reg         s3_is_read;
	reg [4:0]   s3_px_bytes;
	reg [31:0]  s3_src_a, s3_src_b, s3_dst_a, s3_dst_b;
	reg [31:0]  s3_resolved_px;

	/* Stage 3 -> 4: Final 32-bit address adds */
	wire [31:0] s3_src_addr, s3_dst_addr;
	wire [1:0]  s3_addr_co;
	am_add #(.W(32)) u_saddr (.a(s3_src_a), .b(s3_src_b), .ci(1'b0), .s(s3_src_addr), .co(s3_addr_co[0]));
	am_add #(.W(32)) u_daddr (.a(s3_dst_a), .b(s3_dst_b), .ci(1'b0), .s(s3_dst_addr), .co(s3_addr_co[1]));

	wire [31:0] s3_target_addr = s3_is_read ? s3_src_addr : s3_dst_addr;
	reg [31:0] s3_base_mask;
	always @(*) begin
		case (s3_px_bytes)
			BLT_PX_32B:  s3_base_mask = 32'h000F;
			BLT_PX_64B:  s3_base_mask = 32'h00FF;
			BLT_PX_128B: s3_base_mask = 32'hFFFF;
			default:     s3_base_mask = 32'h000F;
		endcase
	end
	wire [31:0] s3_be_shifted;
	am_shift #(.W(32), .SW(5), .DIR(2)) u_be_shl (
		.a(s3_base_mask), .amt(s3_target_addr[4:0]), .left(1'b1), .arith(1'b0), .y(s3_be_shifted)
	);
	wire [31:0] s3_amb_be = s3_is_read ? 32'hFFFF_FFFF : s3_be_shifted;

	/* Stage 4 (NoC issue + response join) */
	reg [31:0]  ops_completed;
	wire [31:0] next_ops;
	wire        ops_co;
	am_add #(.W(32)) u_ops_inc (.a(ops_completed), .b(32'd1), .ci(1'b0), .s(next_ops), .co(ops_co));

	reg [64:0]  s4_rect;
	reg [127:0] s4_fill_data;
	reg         s4_is_read;
	reg [31:0]  s4_src_addr, s4_dst_addr;
	reg [26:0]  s4_line;
	reg [31:0]  s4_amb_be;
	reg [31:0]  s4_resolved_px;
	reg         s4_req_sent;

	/* Output skid buffers for _amb_req_s and _rsp_s */
	wire        amb_req_skid_rdy;
	wire        amb_req_skid_vld = s4_vld && s4_rect[0] && !s4_req_sent;
	wire [324:0] amb_req_dat = {
		~s4_is_read,
		s4_line,
		s4_amb_be,
		{s4_fill_data, s4_fill_data},
		{1'b0, ops_completed[6:0]},
		1'b0
	};
	am_skid_usp #(.W(325), .RST_DATA(0), .SYNC_RST(1)) u_amb_req_skid (
		.clk(clk), .rst_n(rst_n),
		.in_valid(amb_req_skid_vld), .in_ready(amb_req_skid_rdy), .in_data(amb_req_dat),
		.out_valid(_amb_req_s_vld), .out_ready(_amb_req_s_rdy), .out_data(_amb_req_s)
	);

	wire [265:0] amb_rsp_skid;
	wire         amb_rsp_skid_vld;
	wire         amb_rsp_skid_rdy;
	am_skid_usp #(.W(266), .RST_DATA(0), .SYNC_RST(1)) u_amb_rsp_skid (
		.clk(clk), .rst_n(rst_n),
		.in_valid(_amb_rsp_r_vld), .in_ready(_amb_rsp_r_rdy), .in_data(_amb_rsp_r),
		.out_valid(amb_rsp_skid_vld), .out_ready(amb_rsp_skid_rdy), .out_data(amb_rsp_skid)
	);

	wire s4_req_done = !s4_rect[0] || s4_req_sent || amb_req_skid_rdy;
	wire s4_rsp_ok   = !s4_rect[0] || amb_rsp_skid_vld;
	wire s4_mem_ok   = !s4_rect[0] || ~amb_rsp_skid[0];

	wire rsp_skid_rdy;
	wire rsp_skid_vld = s4_vld && s4_req_done && s4_rsp_ok;
	wire [321:0] rsp_dat = {
		s4_mem_ok,
		s4_rect,
		s4_src_addr,
		s4_dst_addr,
		s4_fill_data,
		s4_resolved_px,
		next_ops
	};
	am_skid_usp #(.W(322), .RST_DATA(0), .SYNC_RST(1)) u_rsp_skid (
		.clk(clk), .rst_n(rst_n),
		.in_valid(rsp_skid_vld), .in_ready(rsp_skid_rdy), .in_data(rsp_dat),
		.out_valid(_rsp_s_vld), .out_ready(_rsp_s_rdy), .out_data(_rsp_s)
	);

	wire s4_finish = s4_vld && s4_req_done && s4_rsp_ok && rsp_skid_rdy;
	assign amb_rsp_skid_rdy = s4_finish && s4_rect[0];
	assign s4_rdy = s4_finish;

	/* Datapath registers (NO reset) */
	always @(posedge clk) begin
		if (pipe_en) begin
			s0a_x0               <= x0_c;
			s0a_y0               <= y0_c;
			s0a_end_x            <= end_x_c;
			s0a_end_y            <= end_y_c;
			s0a_max_x            <= max_x_c;
			s0a_max_y            <= max_y_c;
			s0a_fill_data        <= fill_data_c;
			s0a_is_read          <= (c_op == BLT_OP_COPY_2D) || (c_op == BLT_OP_COPY_3D);
			s0a_is_3d            <= (c_op == BLT_OP_COPY_3D);
			s0a_px_bytes         <= c_px_bytes;
			s0a_src_base         <= c_src_base;
			s0a_dst_base         <= c_dst_base;
			s0a_src_row_stride   <= c_src_row_stride;
			s0a_dst_row_stride   <= c_dst_row_stride;
			s0a_src_slice_stride <= c_src_slice_stride;
			s0a_dst_slice_stride <= c_dst_slice_stride;
			s0a_src_x            <= c_src_x;
			s0a_src_y            <= c_src_y;
			s0a_z                <= c_z;
			s0a_sum_r01 <= sum_r01; s0a_sum_r23 <= sum_r23;
			s0a_sum_g01 <= sum_g01; s0a_sum_g23 <= sum_g23;
			s0a_sum_b01 <= sum_b01; s0a_sum_b23 <= sum_b23;
			s0a_sum_a01 <= sum_a01; s0a_sum_a23 <= sum_a23;

			s0_rect             <= rect_c;
			s0_fill_data        <= s0a_fill_data;
			s0_is_read          <= s0a_is_read;
			s0_is_3d            <= s0a_is_3d;
			s0_px_bytes         <= s0a_px_bytes;
			s0_src_base         <= s0a_src_base;
			s0_dst_base         <= s0a_dst_base;
			s0_src_row_stride   <= s0a_src_row_stride;
			s0_dst_row_stride   <= s0a_dst_row_stride;
			s0_src_slice_stride <= s0a_src_slice_stride;
			s0_dst_slice_stride <= s0a_dst_slice_stride;
			s0_src_x            <= s0a_src_x;
			s0_src_y            <= s0a_src_y;
			s0_rect_x           <= rect_x_c;
			s0_rect_y           <= rect_y_c;
			s0_z                <= s0a_z;
			s0_sum_r01 <= s0a_sum_r01; s0_sum_r23 <= s0a_sum_r23;
			s0_sum_g01 <= s0a_sum_g01; s0_sum_g23 <= s0a_sum_g23;
			s0_sum_b01 <= s0a_sum_b01; s0_sum_b23 <= s0a_sum_b23;
			s0_sum_a01 <= s0a_sum_a01; s0_sum_a23 <= s0a_sum_a23;

			s1_rect      <= s0_rect;
			s1_fill_data <= s0_fill_data;
			s1_is_read   <= s0_is_read;
			s1_is_3d     <= s0_is_3d;
			s1_px_bytes  <= s0_px_bytes;
			s1_src_base  <= s0_src_base;
			s1_dst_base  <= s0_dst_base;
			s1_src_x     <= s0_src_x;
			s1_rect_x    <= s0_rect_x;
			s1_sum_r01 <= s0_sum_r01; s1_sum_r23 <= s0_sum_r23;
			s1_sum_g01 <= s0_sum_g01; s1_sum_g23 <= s0_sum_g23;
			s1_sum_b01 <= s0_sum_b01; s1_sum_b23 <= s0_sum_b23;
			s1_sum_a01 <= s0_sum_a01; s1_sum_a23 <= s0_sum_a23;

			s2_rect        <= s1_rect;
			s2_fill_data   <= s1_fill_data;
			s2_is_read     <= s1_is_read;
			s2_is_3d       <= s1_is_3d;
			s2_px_bytes    <= s1_px_bytes;
			s2_src_base    <= s1_src_base;
			s2_dst_base    <= s1_dst_base;
			s2_src_x       <= s1_src_x;
			s2_rect_x      <= s1_rect_x;
			s2_resolved_px <= {r_rne, g_rne, b_rne, a_rne};

			s3_rect        <= s2_rect;
			s3_fill_data   <= s2_fill_data;
			s3_is_read     <= s2_is_read;
			s3_px_bytes    <= s2_px_bytes;
			s3_src_a       <= s2_src_a;
			s3_src_b       <= s2_src_b;
			s3_dst_a       <= s2_dst_a;
			s3_dst_b       <= s2_dst_b;
			s3_resolved_px <= s2_resolved_px;

			s4_rect        <= s3_rect;
			s4_fill_data   <= s3_fill_data;
			s4_is_read     <= s3_is_read;
			s4_src_addr    <= s3_src_addr;
			s4_dst_addr    <= s3_dst_addr;
			s4_line        <= s3_target_addr[31:5];
			s4_amb_be      <= s3_amb_be;
			s4_resolved_px <= s3_resolved_px;
		end
	end

	/* Control registers (synchronous reset) */
	always @(posedge clk) begin
		if (!rst_n) begin
			s0a_vld       <= 1'b0;
			s0_vld        <= 1'b0;
			s1_vld        <= 1'b0;
			s2_vld        <= 1'b0;
			s3_vld        <= 1'b0;
			s4_vld        <= 1'b0;
			s4_req_sent   <= 1'b0;
			ops_completed <= 32'd0;
		end else begin
			if (pipe_en) begin
				s0a_vld <= cmd_skid_vld;
				s0_vld  <= s0a_vld;
				s1_vld <= s0_vld;
				s2_vld <= s1_vld;
				s3_vld <= s2_vld;
				s4_vld <= s3_vld;
				s4_req_sent <= 1'b0;
			end else if (amb_req_skid_vld && amb_req_skid_rdy) begin
				s4_req_sent <= 1'b1;
			end

			if (s4_finish)
				ops_completed <= next_ops;
		end
	end

	wire unused_ok = &{1'b0,
		end_x_co, end_y_co, rect_w_bo, rect_h_bo,
		msaa_co, sum_co, inc_co, s2_add_co, s3_addr_co, ops_co,
		mul_sz_full[47:32], mul_sy_full[47:32],
		mul_dz_full[47:32], mul_dy_full[47:32],
		amb_rsp_skid[265:1]
	};
endmodule

`default_nettype wire
