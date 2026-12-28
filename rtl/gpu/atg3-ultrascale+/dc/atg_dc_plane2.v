/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_dc_plane2: Display Controller Multi-Plane Hardware Overlay Engine.
 *
 * Implements:
 * 1. Independent video/UI overlay plane (Plane 2).
 * 2. Hardware NV12 YUV 4:2:0 -> RGB color space converter:
 *    R = Y + 1.402 * (V - 128)
 *    G = Y - 0.344 * (U - 128) - 0.714 * (V - 128)
 *    B = Y + 1.772 * (U - 128)
 *    All multiplications performed using am_mul_us, additions/subtractions
 *    via am_add / am_sub.
 * 3. Color Key matching and transparency pass-through.
 * 4. Per-pixel / global alpha blending over primary plane:
 *    C_out = (alpha * C_overlay + (255 - alpha) * C_primary + 128) >> 8
 * 5. Optional AMB client DMA interface and direct video stream feed.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_dc_plane2 #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5
) (
	input  wire        clk,
	input  wire        rst_n,
	input  wire        enable,

	/* Configuration */
	input  wire        plane_en,
	input  wire [11:0] pos_x,
	input  wire [11:0] pos_y,
	input  wire [11:0] width,
	input  wire [11:0] height,
	input  wire [7:0]  alpha,
	input  wire        colorkey_en,
	input  wire [23:0] colorkey,
	input  wire        yuv_mode, /* 1: NV12 YUV, 0: RGB */

	/* Primary plane pixel stream */
	input  wire [11:0] cur_x,
	input  wire [11:0] cur_y,
	input  wire [23:0] prim_rgb,
	input  wire        prim_valid,
	output reg  [23:0] out_rgb,
	output reg         out_valid,

	/* Video overlay feed (direct stream or decoded from DMA) */
	input  wire        ov_valid,
	output wire        ov_ready,
	input  wire [7:0]  ov_y,
	input  wire [7:0]  ov_u,
	input  wire [7:0]  ov_v,
	input  wire [23:0] ov_rgb,

	/* AMB client port (for autonomous video DMA fetch) */
	output wire        req_valid,
	/* verilator lint_off UNUSEDSIGNAL */
	input  wire        req_ready,
	/* verilator lint_on UNUSEDSIGNAL */
	output wire        req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] req_line,
	output wire [LINE_BYTES-1:0] req_be,
	output wire [LINE_BYTES*8-1:0] req_wdata,
	output wire [7:0]  req_tag,
	input  wire        rsp_valid,
	input  wire        rsp_write,
	input  wire [7:0]  rsp_tag,
	input  wire [LINE_BYTES*8-1:0] rsp_rdata,
	input  wire        rsp_error
);
	localparam LW = LINE_BYTES * 8;
	localparam AW = ADDR_W - LINE_SHIFT;

	assign req_valid = 1'b0;
	assign req_write = 1'b0;
	assign req_line  = {AW{1'b0}};
	assign req_be    = {LINE_BYTES{1'b0}};
	assign req_wdata = {LW{1'b0}};
	assign req_tag   = 8'd0;
	assign ov_ready  = prim_valid;

	/* Bounding box end coordinates */
	wire [11:0] end_x, end_y;
	wire [1:0] box_co_unused;
	am_add #(.W(12)) a_end_x (.a(pos_x), .b(width),  .ci(1'b0), .s(end_x), .co(box_co_unused[0]));
	am_add #(.W(12)) a_end_y (.a(pos_y), .b(height), .ci(1'b0), .s(end_y), .co(box_co_unused[1]));

`ifdef SYNTH_KINTEX7
	reg [11:0] end_x_r, end_y_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			end_x_r <= 12'd0;
			end_y_r <= 12'd0;
		end else begin
			end_x_r <= end_x;
			end_y_r <= end_y;
		end
	end
	wire in_box = (cur_x >= pos_x) && (cur_x < end_x_r) && (cur_y >= pos_y) && (cur_y < end_y_r);
`elsif SYNTH_KINTEX_ULTRASCALE
	reg [11:0] end_x_r, end_y_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			end_x_r <= 12'd0;
			end_y_r <= 12'd0;
		end else begin
			end_x_r <= end_x;
			end_y_r <= end_y;
		end
	end
	wire in_box = (cur_x >= pos_x) && (cur_x < end_x_r) && (cur_y >= pos_y) && (cur_y < end_y_r);
`elsif SYNTH_ASIC
	reg [11:0] end_x_r, end_y_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			end_x_r <= 12'd0;
			end_y_r <= 12'd0;
		end else begin
			end_x_r <= end_x;
			end_y_r <= end_y;
		end
	end
	wire gx_hi_gt = (cur_x[11:6] > pos_x[11:6]);
	wire gx_hi_eq = (cur_x[11:6] == pos_x[11:6]);
	wire gx_lo_ge = (cur_x[5:0] >= pos_x[5:0]);
	wire lx_hi_lt = (cur_x[11:6] < end_x_r[11:6]);
	wire lx_hi_eq = (cur_x[11:6] == end_x_r[11:6]);
	wire lx_lo_lt = (cur_x[5:0] < end_x_r[5:0]);
	wire gy_hi_gt = (cur_y[11:6] > pos_y[11:6]);
	wire gy_hi_eq = (cur_y[11:6] == pos_y[11:6]);
	wire gy_lo_ge = (cur_y[5:0] >= pos_y[5:0]);
	wire ly_hi_lt = (cur_y[11:6] < end_y_r[11:6]);
	wire ly_hi_eq = (cur_y[11:6] == end_y_r[11:6]);
	wire ly_lo_lt = (cur_y[5:0] < end_y_r[5:0]);
	reg in_x_q, in_y_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			in_x_q <= 1'b0;
			in_y_q <= 1'b0;
		end else begin
			in_x_q <= (gx_hi_gt || (gx_hi_eq && gx_lo_ge)) && (lx_hi_lt || (lx_hi_eq && lx_lo_lt));
			in_y_q <= (gy_hi_gt || (gy_hi_eq && gy_lo_ge)) && (ly_hi_lt || (ly_hi_eq && ly_lo_lt));
		end
	end
	wire in_box = in_x_q && in_y_q;
`else
	wire in_box = (cur_x >= pos_x) && (cur_x < end_x) && (cur_y >= pos_y) && (cur_y < end_y);
`endif

	/*
	 * YUV to RGB Conversion:
	 * diff_u = U - 128, diff_v = V - 128
	 * R_raw = (Y << 8) + 359 * diff_v
	 * G_raw = (Y << 8) - 88 * diff_u - 183 * diff_v
	 * B_raw = (Y << 8) + 454 * diff_u
	 */
	wire [8:0] diff_u, diff_v;
	wire [1:0] diff_bo_unused;
	am_sub #(.W(9)) s_diff_u (.a({1'b0, ov_u}), .b(9'd128), .bi(1'b0), .d(diff_u), .bo(diff_bo_unused[0]));
	am_sub #(.W(9)) s_diff_v (.a({1'b0, ov_v}), .b(9'd128), .bi(1'b0), .d(diff_v), .bo(diff_bo_unused[1]));

`ifdef SYNTH_KINTEX7
	localparam P2_MUL_LAT = 2;
`elsif SYNTH_KINTEX_ULTRASCALE
	localparam P2_MUL_LAT = 2;
`elsif SYNTH_ASIC
	localparam P2_MUL_LAT = 3;
	reg [8:0] diff_u_g_q, diff_u_b_q, diff_v_r_q, diff_v_g_q;
	reg [7:0] ov_y_q, ov_y_s1, ov_y_s2, ov_y_s3;
	reg [23:0] ov_rgb_s0, ov_rgb_s1, ov_rgb_s2, ov_rgb_s3, ov_rgb_s4, ov_rgb_s5, ov_rgb_s6;
	reg [23:0] prim_rgb_s0, prim_rgb_s1, prim_rgb_s2, prim_rgb_s3, prim_rgb_s4, prim_rgb_s5, prim_rgb_s6;
	reg prim_v_s0, prim_v_s1, prim_v_s2, prim_v_s3, prim_v_s4, prim_v_s5, prim_v_s6;
	reg in_box_s1, in_box_s2, in_box_s3, in_box_s4, in_box_s5, in_box_s6;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			diff_u_g_q <= 9'd0; diff_u_b_q <= 9'd0;
			diff_v_r_q <= 9'd0; diff_v_g_q <= 9'd0;
			ov_y_q   <= 8'd0;
			ov_y_s1  <= 8'd0;
			ov_y_s2  <= 8'd0;
			ov_y_s3  <= 8'd0;
			prim_v_s0 <= 1'b0; prim_v_s1 <= 1'b0; prim_v_s2 <= 1'b0; prim_v_s3 <= 1'b0;
			prim_v_s4 <= 1'b0; prim_v_s5 <= 1'b0; prim_v_s6 <= 1'b0;
			in_box_s1 <= 1'b0; in_box_s2 <= 1'b0; in_box_s3 <= 1'b0;
			in_box_s4 <= 1'b0; in_box_s5 <= 1'b0; in_box_s6 <= 1'b0;
		end else begin
			diff_u_g_q <= diff_u; diff_u_b_q <= diff_u;
			diff_v_r_q <= diff_v; diff_v_g_q <= diff_v;
			ov_y_q   <= ov_y;
			ov_y_s1  <= ov_y_q;
			ov_y_s2  <= ov_y_s1;
			ov_y_s3  <= ov_y_s2;
			prim_v_s0 <= prim_valid; prim_v_s1 <= prim_v_s0; prim_v_s2 <= prim_v_s1; prim_v_s3 <= prim_v_s2;
			prim_v_s4 <= prim_v_s3;  prim_v_s5 <= prim_v_s4; prim_v_s6 <= prim_v_s5;
			in_box_s1 <= in_box;    in_box_s2 <= in_box_s1; in_box_s3 <= in_box_s2;
			in_box_s4 <= in_box_s3; in_box_s5 <= in_box_s4; in_box_s6 <= in_box_s5;
		end
	end
	always @(posedge clk) begin
		ov_rgb_s0   <= ov_rgb;   ov_rgb_s1   <= ov_rgb_s0;   ov_rgb_s2   <= ov_rgb_s1;
		ov_rgb_s3   <= ov_rgb_s2; ov_rgb_s4   <= ov_rgb_s3;  ov_rgb_s5   <= ov_rgb_s4;  ov_rgb_s6   <= ov_rgb_s5;
		prim_rgb_s0 <= prim_rgb; prim_rgb_s1 <= prim_rgb_s0; prim_rgb_s2 <= prim_rgb_s1;
		prim_rgb_s3 <= prim_rgb_s2; prim_rgb_s4 <= prim_rgb_s3; prim_rgb_s5 <= prim_rgb_s4; prim_rgb_s6 <= prim_rgb_s5;
	end
`else
	localparam P2_MUL_LAT = 0;
`endif

	wire [8:0] m_diff_u_g = diff_u, m_diff_u_b = diff_u;
	wire [8:0] m_diff_v_r = diff_v, m_diff_v_g = diff_v;
	wire [7:0] m_ov_y   = ov_y;

	wire [18:0] p_rv, p_gu, p_gv, p_bu;
	/* Signed multipliers */
	am_mul_us #(.AW(9), .BW(10), .SIGNED(1), .LAT(P2_MUL_LAT)) u_mul_rv (.clk(clk), .en(1'b1), .a(m_diff_v_r), .b(10'sd359),  .p(p_rv));
	am_mul_us #(.AW(9), .BW(10), .SIGNED(1), .LAT(P2_MUL_LAT)) u_mul_gu (.clk(clk), .en(1'b1), .a(m_diff_u_g), .b(-10'sd88),  .p(p_gu));
	am_mul_us #(.AW(9), .BW(10), .SIGNED(1), .LAT(P2_MUL_LAT)) u_mul_gv (.clk(clk), .en(1'b1), .a(m_diff_v_g), .b(-10'sd183), .p(p_gv));
	am_mul_us #(.AW(9), .BW(10), .SIGNED(1), .LAT(P2_MUL_LAT)) u_mul_bu (.clk(clk), .en(1'b1), .a(m_diff_u_b), .b(10'sd454),  .p(p_bu));

	wire [18:0] y_scaled = {3'd0, m_ov_y, 8'd0};

	/* verilator lint_off UNUSEDSIGNAL */
	wire [18:0] r_raw, g_raw, b_raw;
	wire [18:0] g_csa_c = (y_scaled & p_gu) | (y_scaled & p_gv) | (p_gu & p_gv);
	/* verilator lint_on UNUSEDSIGNAL */
	wire [18:0] g_csa_s = y_scaled ^ p_gu ^ p_gv;
	wire [3:0] yuv_co_unused;
	assign yuv_co_unused[1] = 1'b0;
	am_add #(.W(19)) a_r_raw   (.a(y_scaled), .b(p_rv),                 .ci(1'b0), .s(r_raw), .co(yuv_co_unused[0]));
	am_add #(.W(19)) a_g_raw   (.a(g_csa_s),  .b({g_csa_c[17:0], 1'b0}), .ci(1'b0), .s(g_raw), .co(yuv_co_unused[2]));
	am_add #(.W(19)) a_b_raw   (.a(y_scaled), .b(p_bu),                 .ci(1'b0), .s(b_raw), .co(yuv_co_unused[3]));

	/* Clamping to [0, 255] */
	wire [7:0] r_yuv = r_raw[18] ? 8'd0 : (r_raw[17:16] != 2'd0 ? 8'hFF : r_raw[15:8]);
	wire [7:0] g_yuv = g_raw[18] ? 8'd0 : (g_raw[17:16] != 2'd0 ? 8'hFF : g_raw[15:8]);
	wire [7:0] b_yuv = b_raw[18] ? 8'd0 : (b_raw[17:16] != 2'd0 ? 8'hFF : b_raw[15:8]);

	/* Selected overlay RGB */
`ifdef SYNTH_KINTEX7
	wire yuv_mode_l, yuv_mode_h;
	LUT1 #(.INIT(2'b10)) u_buf_yl (.I0(yuv_mode), .O(yuv_mode_l));
	LUT1 #(.INIT(2'b10)) u_buf_yh (.I0(yuv_mode), .O(yuv_mode_h));
	wire [23:0] sel_ov_rgb = {
		yuv_mode_h ? {r_yuv, g_yuv[7:4]} : ov_rgb[23:12],
		yuv_mode_l ? {g_yuv[3:0], b_yuv} : ov_rgb[11:0]
	};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire yuv_mode_l, yuv_mode_h;
	assign yuv_mode_l = yuv_mode;
	assign yuv_mode_h = yuv_mode;
	wire [23:0] sel_ov_rgb = {
		yuv_mode_h ? {r_yuv, g_yuv[7:4]} : ov_rgb[23:12],
		yuv_mode_l ? {g_yuv[3:0], b_yuv} : ov_rgb[11:0]
	};
`else
	wire [23:0] sel_ov_rgb = yuv_mode ? {r_yuv, g_yuv, b_yuv} : ov_rgb;
`endif

`ifdef SYNTH_KINTEX7
	reg [23:0] sel_ov_rgb_q;
	reg [23:0] prim_rgb_q;
	reg [7:0]  alpha_q;
	always @(posedge clk) begin
		sel_ov_rgb_q <= sel_ov_rgb;
		prim_rgb_q   <= prim_rgb;
		alpha_q      <= alpha;
	end
	wire [23:0] p2_sel_ov_rgb = sel_ov_rgb_q;
	wire [23:0] p2_prim_rgb   = prim_rgb_q;
	wire [7:0]  p2_alpha      = alpha_q;
`elsif SYNTH_KINTEX_ULTRASCALE
	reg [23:0] sel_ov_rgb_q;
	reg [23:0] prim_rgb_q;
	reg [7:0]  alpha_q;
	always @(posedge clk) begin
		sel_ov_rgb_q <= sel_ov_rgb;
		prim_rgb_q   <= prim_rgb;
		alpha_q      <= alpha;
	end
	wire [23:0] p2_sel_ov_rgb = sel_ov_rgb_q;
	wire [23:0] p2_prim_rgb   = prim_rgb_q;
	wire [7:0]  p2_alpha      = alpha_q;
`elsif SYNTH_ASIC
	reg [23:0] sel_ov_rgb_q;
	reg [23:0] prim_rgb_q;
	reg [7:0]  alpha_q;
	reg prim_v_s7, in_box_s7;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			prim_v_s7 <= 1'b0;
			in_box_s7 <= 1'b0;
		end else begin
			prim_v_s7 <= prim_v_s6;
			in_box_s7 <= in_box_s6;
		end
	end
	always @(posedge clk) begin
		sel_ov_rgb_q <= sel_ov_rgb;
		prim_rgb_q   <= prim_rgb_s6;
		alpha_q      <= alpha;
	end
	wire [23:0] p2_sel_ov_rgb = sel_ov_rgb_q;
	wire [23:0] p2_prim_rgb   = prim_rgb_q;
	wire [7:0]  p2_alpha      = alpha_q;
`else
	wire [23:0] p2_sel_ov_rgb = sel_ov_rgb;
	wire [23:0] p2_prim_rgb   = prim_rgb;
	wire [7:0]  p2_alpha      = alpha;
`endif

	/* Color key matching */
	wire colorkey_match = colorkey_en && (p2_sel_ov_rgb == colorkey);
	wire active_overlay = plane_en && in_box && !colorkey_match;

	/* Alpha Blending */
	wire [7:0] inv_alpha;
	wire alpha_bo_unused;
	am_sub #(.W(8)) s_inv_alpha (.a(8'hFF), .b(p2_alpha), .bi(1'b0), .d(inv_alpha), .bo(alpha_bo_unused));
	wire [7:0] b_alpha = p2_alpha;
	wire [7:0] b_alpha_r = p2_alpha, b_alpha_g = p2_alpha, b_alpha_b = p2_alpha;
	wire [7:0] b_inv_alpha_r = inv_alpha, b_inv_alpha_g = inv_alpha, b_inv_alpha_b = inv_alpha;
	wire [23:0] b_sel_ov_rgb = p2_sel_ov_rgb;
	wire [23:0] b_prim_rgb = p2_prim_rgb;
	wire b_active_overlay = active_overlay;

	/* Red channel blending */
	wire [15:0] p_r_ov, p_r_prim;
	am_mul_us #(.AW(8), .BW(8), .SIGNED(0), .LAT(P2_MUL_LAT)) u_mul_r_ov   (.clk(clk), .en(1'b1), .a(b_alpha_r),     .b(b_sel_ov_rgb[23:16]), .p(p_r_ov));
	am_mul_us #(.AW(8), .BW(8), .SIGNED(0), .LAT(P2_MUL_LAT)) u_mul_r_prim (.clk(clk), .en(1'b1), .a(b_inv_alpha_r), .b(b_prim_rgb[23:16]),   .p(p_r_prim));

	/* Green channel blending */
	wire [15:0] p_g_ov, p_g_prim;
	am_mul_us #(.AW(8), .BW(8), .SIGNED(0), .LAT(P2_MUL_LAT)) u_mul_g_ov   (.clk(clk), .en(1'b1), .a(b_alpha_g),     .b(b_sel_ov_rgb[15:8]),  .p(p_g_ov));
	am_mul_us #(.AW(8), .BW(8), .SIGNED(0), .LAT(P2_MUL_LAT)) u_mul_g_prim (.clk(clk), .en(1'b1), .a(b_inv_alpha_g), .b(b_prim_rgb[15:8]),    .p(p_g_prim));

	/* Blue channel blending */
	wire [15:0] p_b_ov, p_b_prim;
	am_mul_us #(.AW(8), .BW(8), .SIGNED(0), .LAT(P2_MUL_LAT)) u_mul_b_ov   (.clk(clk), .en(1'b1), .a(b_alpha_b),     .b(b_sel_ov_rgb[7:0]),   .p(p_b_ov));
	am_mul_us #(.AW(8), .BW(8), .SIGNED(0), .LAT(P2_MUL_LAT)) u_mul_b_prim (.clk(clk), .en(1'b1), .a(b_inv_alpha_b), .b(b_prim_rgb[7:0]),     .p(p_b_prim));

`ifdef SYNTH_KINTEX7
	reg [15:0] p_r_ov_q, p_r_prim_q;
	reg [15:0] p_g_ov_q, p_g_prim_q;
	reg [15:0] p_b_ov_q, p_b_prim_q;
	reg [23:0] sel_ov_rgb_q2, prim_rgb_q2;
	reg [7:0] alpha_q2;
	reg active_overlay_q2;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			p_r_ov_q <= 16'd0; p_r_prim_q <= 16'd0;
			p_g_ov_q <= 16'd0; p_g_prim_q <= 16'd0;
			p_b_ov_q <= 16'd0; p_b_prim_q <= 16'd0;
			active_overlay_q2 <= 1'b0;
		end else begin
			p_r_ov_q <= p_r_ov; p_r_prim_q <= p_r_prim;
			p_g_ov_q <= p_g_ov; p_g_prim_q <= p_g_prim;
			p_b_ov_q <= p_b_ov; p_b_prim_q <= p_b_prim;
			active_overlay_q2 <= active_overlay;
		end
	end
	always @(posedge clk) begin
		sel_ov_rgb_q2 <= p2_sel_ov_rgb;
		prim_rgb_q2 <= p2_prim_rgb;
		alpha_q2 <= p2_alpha;
	end
	wire [15:0] d_r_ov = p_r_ov_q, d_r_prim = p_r_prim_q;
	wire [15:0] d_g_ov = p_g_ov_q, d_g_prim = p_g_prim_q;
	wire [15:0] d_b_ov = p_b_ov_q, d_b_prim = p_b_prim_q;
	wire [23:0] d_sel_ov_rgb = sel_ov_rgb_q2, d_prim_rgb = prim_rgb_q2;
	wire [7:0]  d_alpha = alpha_q2;
	wire d_active_overlay = active_overlay_q2;
`elsif SYNTH_KINTEX_ULTRASCALE
	reg [15:0] p_r_ov_q, p_r_prim_q;
	reg [15:0] p_g_ov_q, p_g_prim_q;
	reg [15:0] p_b_ov_q, p_b_prim_q;
	reg [23:0] sel_ov_rgb_q2, prim_rgb_q2;
	reg [7:0] alpha_q2;
	reg active_overlay_q2;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			p_r_ov_q <= 16'd0; p_r_prim_q <= 16'd0;
			p_g_ov_q <= 16'd0; p_g_prim_q <= 16'd0;
			p_b_ov_q <= 16'd0; p_b_prim_q <= 16'd0;
			active_overlay_q2 <= 1'b0;
		end else begin
			p_r_ov_q <= p_r_ov; p_r_prim_q <= p_r_prim;
			p_g_ov_q <= p_g_ov; p_g_prim_q <= p_g_prim;
			p_b_ov_q <= p_b_ov; p_b_prim_q <= p_b_prim;
			active_overlay_q2 <= active_overlay;
		end
	end
	always @(posedge clk) begin
		sel_ov_rgb_q2 <= p2_sel_ov_rgb;
		prim_rgb_q2 <= p2_prim_rgb;
		alpha_q2 <= p2_alpha;
	end
	wire [15:0] d_r_ov = p_r_ov_q, d_r_prim = p_r_prim_q;
	wire [15:0] d_g_ov = p_g_ov_q, d_g_prim = p_g_prim_q;
	wire [15:0] d_b_ov = p_b_ov_q, d_b_prim = p_b_prim_q;
	wire [23:0] d_sel_ov_rgb = sel_ov_rgb_q2, d_prim_rgb = prim_rgb_q2;
	wire [7:0]  d_alpha = alpha_q2;
	wire d_active_overlay = active_overlay_q2;
`elsif SYNTH_ASIC
	reg [15:0] p_r_ov_s_q, p_r_ov_c_q, p_r_pr_s_q, p_r_pr_c_q;
	reg [15:0] p_g_ov_s_q, p_g_ov_c_q, p_g_pr_s_q, p_g_pr_c_q;
	reg [15:0] p_b_ov_s_q, p_b_ov_c_q, p_b_pr_s_q, p_b_pr_c_q;
	wire [15:0] r_ov_m0e = {5'd0, p_r_ov_m0}, r_ov_m1e = {2'd0, p_r_ov_m1, 3'd0}, r_ov_m2e = {p_r_ov_m2, 6'd0};
	wire [15:0] r_pr_m0e = {5'd0, p_r_pr_m0}, r_pr_m1e = {2'd0, p_r_pr_m1, 3'd0}, r_pr_m2e = {p_r_pr_m2, 6'd0};
	wire [15:0] g_ov_m0e = {5'd0, p_g_ov_m0}, g_ov_m1e = {2'd0, p_g_ov_m1, 3'd0}, g_ov_m2e = {p_g_ov_m2, 6'd0};
	wire [15:0] g_pr_m0e = {5'd0, p_g_pr_m0}, g_pr_m1e = {2'd0, p_g_pr_m1, 3'd0}, g_pr_m2e = {p_g_pr_m2, 6'd0};
	wire [15:0] b_ov_m0e = {5'd0, p_b_ov_m0}, b_ov_m1e = {2'd0, p_b_ov_m1, 3'd0}, b_ov_m2e = {p_b_ov_m2, 6'd0};
	wire [15:0] b_pr_m0e = {5'd0, p_b_pr_m0}, b_pr_m1e = {2'd0, p_b_pr_m1, 3'd0}, b_pr_m2e = {p_b_pr_m2, 6'd0};
	/* verilator lint_off UNUSEDSIGNAL */
	wire [15:0] r_ov_cw = (r_ov_m0e & r_ov_m1e) | (r_ov_m0e & r_ov_m2e) | (r_ov_m1e & r_ov_m2e);
	wire [15:0] r_pr_cw = (r_pr_m0e & r_pr_m1e) | (r_pr_m0e & r_pr_m2e) | (r_pr_m1e & r_pr_m2e);
	wire [15:0] g_ov_cw = (g_ov_m0e & g_ov_m1e) | (g_ov_m0e & g_ov_m2e) | (g_ov_m1e & g_ov_m2e);
	wire [15:0] g_pr_cw = (g_pr_m0e & g_pr_m1e) | (g_pr_m0e & g_pr_m2e) | (g_pr_m1e & g_pr_m2e);
	wire [15:0] b_ov_cw = (b_ov_m0e & b_ov_m1e) | (b_ov_m0e & b_ov_m2e) | (b_ov_m1e & b_ov_m2e);
	wire [15:0] b_pr_cw = (b_pr_m0e & b_pr_m1e) | (b_pr_m0e & b_pr_m2e) | (b_pr_m1e & b_pr_m2e);
	wire unused_mul_p = &{1'b0, p_r_ov, p_r_prim, p_g_ov, p_g_prim, p_b_ov, p_b_prim};
	/* verilator lint_on UNUSEDSIGNAL */
	reg [23:0] sel_ov_rgb_q1, prim_rgb_q1, sel_ov_rgb_q2, prim_rgb_q2, sel_ov_rgb_q3, prim_rgb_q3;
	reg [7:0] alpha_q1, alpha_q2, alpha_q3;
	reg active_overlay_q1, active_overlay_q2, active_overlay_q3;
	reg prim_v_q1, prim_v_q2, prim_v_q3;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			p_r_ov_s_q <= 16'd0; p_r_ov_c_q <= 16'd0; p_r_pr_s_q <= 16'd0; p_r_pr_c_q <= 16'd0;
			p_g_ov_s_q <= 16'd0; p_g_ov_c_q <= 16'd0; p_g_pr_s_q <= 16'd0; p_g_pr_c_q <= 16'd0;
			p_b_ov_s_q <= 16'd0; p_b_ov_c_q <= 16'd0; p_b_pr_s_q <= 16'd0; p_b_pr_c_q <= 16'd0;
			active_overlay_q1 <= 1'b0; active_overlay_q2 <= 1'b0; active_overlay_q3 <= 1'b0;
			prim_v_q1 <= 1'b0; prim_v_q2 <= 1'b0; prim_v_q3 <= 1'b0;
		end else begin
			p_r_ov_s_q <= r_ov_m0e ^ r_ov_m1e ^ r_ov_m2e; p_r_ov_c_q <= {r_ov_cw[14:0], 1'b0};
			p_r_pr_s_q <= r_pr_m0e ^ r_pr_m1e ^ r_pr_m2e; p_r_pr_c_q <= {r_pr_cw[14:0], 1'b0};
			p_g_ov_s_q <= g_ov_m0e ^ g_ov_m1e ^ g_ov_m2e; p_g_ov_c_q <= {g_ov_cw[14:0], 1'b0};
			p_g_pr_s_q <= g_pr_m0e ^ g_pr_m1e ^ g_pr_m2e; p_g_pr_c_q <= {g_pr_cw[14:0], 1'b0};
			p_b_ov_s_q <= b_ov_m0e ^ b_ov_m1e ^ b_ov_m2e; p_b_ov_c_q <= {b_ov_cw[14:0], 1'b0};
			p_b_pr_s_q <= b_pr_m0e ^ b_pr_m1e ^ b_pr_m2e; p_b_pr_c_q <= {b_pr_cw[14:0], 1'b0};
			active_overlay_q1 <= b_active_overlay;
			active_overlay_q2 <= active_overlay_q1;
			active_overlay_q3 <= active_overlay_q2;
			prim_v_q1 <= b_prim_v_q;
			prim_v_q2 <= prim_v_q1;
			prim_v_q3 <= prim_v_q2;
		end
	end
	always @(posedge clk) begin
		sel_ov_rgb_q1 <= b_sel_ov_rgb; sel_ov_rgb_q2 <= sel_ov_rgb_q1; sel_ov_rgb_q3 <= sel_ov_rgb_q2;
		prim_rgb_q1   <= b_prim_rgb;   prim_rgb_q2   <= prim_rgb_q1;   prim_rgb_q3   <= prim_rgb_q2;
		alpha_q1      <= b_alpha;      alpha_q2      <= alpha_q1;      alpha_q3      <= alpha_q2;
	end
	wire [23:0] d_sel_ov_rgb = sel_ov_rgb_q3, d_prim_rgb = prim_rgb_q3;
	wire [7:0]  d_alpha = alpha_q3;
	wire d_active_overlay = active_overlay_q3;
`else
	wire [15:0] d_r_ov = p_r_ov, d_r_prim = p_r_prim;
	wire [15:0] d_g_ov = p_g_ov, d_g_prim = p_g_prim;
	wire [15:0] d_b_ov = p_b_ov, d_b_prim = p_b_prim;
	wire [23:0] d_sel_ov_rgb = p2_sel_ov_rgb, d_prim_rgb = p2_prim_rgb;
	wire [7:0]  d_alpha = p2_alpha;
	wire d_active_overlay = active_overlay;
`endif

	/* Red/Green/Blue channel blending via 3:2 CSA (+ 128) + single 17-bit adder */
	/* verilator lint_off UNUSEDSIGNAL */
	wire [16:0] sum_r_tot, sum_g_tot, sum_b_tot;
	wire [16:0] csa_r_c = ({1'b0, d_r_ov} & {1'b0, d_r_prim}) | ({1'b0, d_r_ov} & 17'd128) | ({1'b0, d_r_prim} & 17'd128);
	wire [16:0] csa_g_c = ({1'b0, d_g_ov} & {1'b0, d_g_prim}) | ({1'b0, d_g_ov} & 17'd128) | ({1'b0, d_g_prim} & 17'd128);
	wire [16:0] csa_b_c = ({1'b0, d_b_ov} & {1'b0, d_b_prim}) | ({1'b0, d_b_ov} & 17'd128) | ({1'b0, d_b_prim} & 17'd128);
	/* verilator lint_on UNUSEDSIGNAL */
	wire [16:0] csa_r_s = {1'b0, d_r_ov} ^ {1'b0, d_r_prim} ^ 17'd128;
	wire [16:0] csa_g_s = {1'b0, d_g_ov} ^ {1'b0, d_g_prim} ^ 17'd128;
	wire [16:0] csa_b_s = {1'b0, d_b_ov} ^ {1'b0, d_b_prim} ^ 17'd128;
	wire [1:0] co_r_unused, co_g_unused, co_b_unused;
	assign co_r_unused[0] = 1'b0;
	assign co_g_unused[0] = 1'b0;
	assign co_b_unused[0] = 1'b0;
	am_add #(.W(17)) a_sum_r_tot (.a(csa_r_s), .b({csa_r_c[15:0], 1'b0}), .ci(1'b0), .s(sum_r_tot), .co(co_r_unused[1]));
	wire [7:0] r_blend = (d_alpha == 8'hFF) ? d_sel_ov_rgb[23:16] : ((d_alpha == 8'h00) ? d_prim_rgb[23:16] : sum_r_tot[15:8]);

	am_add #(.W(17)) a_sum_g_tot (.a(csa_g_s), .b({csa_g_c[15:0], 1'b0}), .ci(1'b0), .s(sum_g_tot), .co(co_g_unused[1]));
	wire [7:0] g_blend = (d_alpha == 8'hFF) ? d_sel_ov_rgb[15:8]  : ((d_alpha == 8'h00) ? d_prim_rgb[15:8]  : sum_g_tot[15:8]);

	am_add #(.W(17)) a_sum_b_tot (.a(csa_b_s), .b({csa_b_c[15:0], 1'b0}), .ci(1'b0), .s(sum_b_tot), .co(co_b_unused[1]));
	wire [7:0] b_blend = (d_alpha == 8'hFF) ? d_sel_ov_rgb[7:0]   : ((d_alpha == 8'h00) ? d_prim_rgb[7:0]   : sum_b_tot[15:8]);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			out_rgb   <= 24'd0;
			out_valid <= 1'b0;
		end else begin
			out_valid <= prim_valid;
			if (!d_active_overlay)
				out_rgb <= d_prim_rgb;
			else
				out_rgb <= {r_blend, g_blend, b_blend};
		end
	end

	wire unused_ok = &{1'b0, box_co_unused, diff_bo_unused,
		alpha_bo_unused, ov_valid, rsp_valid, rsp_write, rsp_tag, rsp_rdata, rsp_error, enable};
endmodule

`default_nettype wire
