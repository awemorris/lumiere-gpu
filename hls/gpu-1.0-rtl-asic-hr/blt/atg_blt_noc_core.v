/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_blt_noc_core: 2-stage elastic BLT command processor with AMBA NoC
 * request/response channels.
 *
 * Stage 0 (p0):
 *   - Unpacks 632-bit BltCmd, clips destination rectangle against scissor box.
 *   - Computes 2D/3D source and destination byte addresses, write byte-enable
 *     mask, replicated fill data (4B/8B/16B), and 4x MSAA RGBA8 RNE resolve.
 *   - Issues one AmbReq on _amb_req_s when the clipped rectangle is non-empty.
 *
 * Stage 1 (p1):
 *   - Waits for _amb_rsp_r when a request was issued (p1_rect_valid_q).
 *   - Packs 322-bit BltRsp and emits it on _rsp_s.
 *
 * Interface contract:
 *   - Class E (elastic valid/ready on _cmd_r, _rsp_s, _amb_req_s, _amb_rsp_r).
 *   - 2-entry skid buffers on all four streaming channels.
 *   - Synchronous active-low reset (rst_n) on control/FSM FFs; datapath FFs
 *     are reset-free.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_blt_noc_core (
	input wire          clk,
	input wire          rst_n,
	input wire [631:0]  _cmd_r,
	input wire          _cmd_r_vld,
	input wire          _rsp_s_rdy,
	input wire          _amb_req_s_rdy,
	input wire [265:0]  _amb_rsp_r,
	input wire          _amb_rsp_r_vld,
	output wire         _cmd_r_rdy,
	output wire [321:0] _rsp_s,
	output wire         _rsp_s_vld,
	output wire [324:0] _amb_req_s,
	output wire         _amb_req_s_vld,
	output wire         _amb_rsp_r_rdy
);
	localparam [2:0]
		BLT_OP_COPY_2D = 3'd1,
		BLT_OP_COPY_3D = 3'd2;

	localparam [4:0]
		BLT_PX_32B  = 5'd4,
		BLT_PX_64B  = 5'd8,
		BLT_PX_128B = 5'd16;

	/* ------------------------------------------------------------------
	 * Channel Skid Buffers (_cmd_r, _amb_rsp_r inputs; _amb_req_s, _rsp_s outputs)
	 * ------------------------------------------------------------------ */
	reg [631:0] cmd_buf_q;
	reg         cmd_buf_vld_q;
	reg [631:0] cmd_skid_q;
	reg         cmd_skid_vld_q;

	reg [265:0] amb_rsp_buf_q;
	reg         amb_rsp_buf_vld_q;
	reg [265:0] amb_rsp_skid_q;
	reg         amb_rsp_skid_vld_q;

	reg [324:0] amb_req_buf_q;
	reg         amb_req_buf_vld_q;
	reg [324:0] amb_req_skid_q;
	reg         amb_req_skid_vld_q;
	reg         amb_req_sent_q;

	reg [321:0] rsp_buf_q;
	reg         rsp_buf_vld_q;
	reg [321:0] rsp_skid_q;
	reg         rsp_skid_vld_q;

	wire         cmd_core_vld     = cmd_buf_vld_q | cmd_skid_vld_q;
	wire [631:0] cmd_core_data    = cmd_skid_vld_q ? cmd_skid_q : cmd_buf_q;
	wire         cmd_skid_free    = ~cmd_skid_vld_q;
	wire         cmd_flop_rdy     = cmd_skid_free | ~cmd_buf_vld_q;

	wire         amb_rsp_core_vld  = amb_rsp_buf_vld_q | amb_rsp_skid_vld_q;
	wire [265:0] amb_rsp_core_data = amb_rsp_skid_vld_q ? amb_rsp_skid_q : amb_rsp_buf_q;
	wire         amb_rsp_skid_free = ~amb_rsp_skid_vld_q;
	wire         amb_rsp_flop_rdy  = amb_rsp_skid_free | ~amb_rsp_buf_vld_q;

	wire         amb_req_skid_free = ~amb_req_skid_vld_q;
	wire         amb_req_flop_rdy  = amb_req_skid_free | ~amb_req_buf_vld_q;

	wire         rsp_skid_free     = ~rsp_skid_vld_q;
	wire         rsp_flop_rdy      = rsp_skid_free | ~rsp_buf_vld_q;

	/* ------------------------------------------------------------------
	 * BltCmd (632-bit) Unpack (MSB-first struct, LSB-first arrays)
	 * ------------------------------------------------------------------ */
	wire [2:0]  cmd_op               = cmd_core_data[631:629];
	wire [4:0]  cmd_px_bytes         = cmd_core_data[628:624];
	wire [31:0] cmd_src_base         = cmd_core_data[623:592];
	wire [31:0] cmd_dst_base         = cmd_core_data[591:560];
	wire [31:0] cmd_src_row_stride   = cmd_core_data[559:528];
	wire [31:0] cmd_dst_row_stride   = cmd_core_data[527:496];
	wire [31:0] cmd_src_slice_stride = cmd_core_data[495:464];
	wire [31:0] cmd_dst_slice_stride = cmd_core_data[463:432];
	wire [15:0] cmd_src_x            = cmd_core_data[431:416];
	wire [15:0] cmd_src_y            = cmd_core_data[415:400];
	wire [15:0] cmd_dst_x            = cmd_core_data[399:384];
	wire [15:0] cmd_dst_y            = cmd_core_data[383:368];
	wire [15:0] cmd_z                = cmd_core_data[367:352];
	wire [15:0] cmd_w                = cmd_core_data[351:336];
	wire [15:0] cmd_h                = cmd_core_data[335:320];
	wire [15:0] cmd_clip_min_x       = cmd_core_data[319:304];
	wire [15:0] cmd_clip_min_y       = cmd_core_data[303:288];
	wire [15:0] cmd_clip_max_x       = cmd_core_data[287:272];
	wire [15:0] cmd_clip_max_y       = cmd_core_data[271:256];

	wire [31:0] cmd_fill_c0 = cmd_core_data[159:128];
	wire [31:0] cmd_fill_c1 = cmd_core_data[191:160];
	wire [31:0] cmd_fill_c2 = cmd_core_data[223:192];
	wire [31:0] cmd_fill_c3 = cmd_core_data[255:224];

	wire [31:0] cmd_msaa_samples [0:3];
	assign cmd_msaa_samples[0] = cmd_core_data[31:0];
	assign cmd_msaa_samples[1] = cmd_core_data[63:32];
	assign cmd_msaa_samples[2] = cmd_core_data[95:64];
	assign cmd_msaa_samples[3] = cmd_core_data[127:96];

	/* ------------------------------------------------------------------
	 * Stage 0: Scissor Clipping
	 * ------------------------------------------------------------------ */
	wire [16:0] dst_end_x;
	wire [16:0] dst_end_y;

	/* verilator lint_off PINCONNECTEMPTY */
	am_add #(.W(17)) u_add_end_x (.a({1'b0, cmd_dst_x}), .b({1'b0, cmd_w}), .ci(1'b0), .s(dst_end_x), .co());
	am_add #(.W(17)) u_add_end_y (.a({1'b0, cmd_dst_y}), .b({1'b0, cmd_h}), .ci(1'b0), .s(dst_end_y), .co());
	/* verilator lint_on PINCONNECTEMPTY */

	/* Scissor max=0 means unclipped (0xFFFF) */
	wire [16:0] clip_hi_x = {1'b0, (cmd_clip_max_x == 16'd0) ? 16'hffff : cmd_clip_max_x};
	wire [16:0] clip_hi_y = {1'b0, (cmd_clip_max_y == 16'd0) ? 16'hffff : cmd_clip_max_y};
	wire [15:0] clip_x0   = (cmd_dst_x > cmd_clip_min_x) ? cmd_dst_x : cmd_clip_min_x;
	wire [15:0] clip_y0   = (cmd_dst_y > cmd_clip_min_y) ? cmd_dst_y : cmd_clip_min_y;
	wire [16:0] clip_x1   = (dst_end_x < clip_hi_x) ? dst_end_x : clip_hi_x;
	wire [16:0] clip_y1   = (dst_end_y < clip_hi_y) ? dst_end_y : clip_hi_y;

	wire        rect_empty_x = (clip_x1 <= {1'b0, clip_x0});
	wire        rect_empty_y = (clip_y1 <= {1'b0, clip_y0});
	wire        rect_valid   = ~(rect_empty_x || rect_empty_y);

	wire [15:0] clip_w_raw;
	wire [15:0] clip_h_raw;
	/* verilator lint_off PINCONNECTEMPTY */
	am_sub #(.W(16)) u_sub_clip_w (.a(clip_x1[15:0]), .b(clip_x0), .bi(1'b0), .d(clip_w_raw), .bo());
	am_sub #(.W(16)) u_sub_clip_h (.a(clip_y1[15:0]), .b(clip_y0), .bi(1'b0), .d(clip_h_raw), .bo());
	/* verilator lint_on PINCONNECTEMPTY */

	wire [15:0] rect_x = rect_valid ? clip_x0    : 16'd0;
	wire [15:0] rect_y = rect_valid ? clip_y0    : 16'd0;
	wire [15:0] rect_w = rect_valid ? clip_w_raw : 16'd0;
	wire [15:0] rect_h = rect_valid ? clip_h_raw : 16'd0;

	/* ------------------------------------------------------------------
	 * Stage 0: 2D & 3D Address Generation
	 * ------------------------------------------------------------------ */
	wire is_copy_2d = (cmd_op == BLT_OP_COPY_2D);
	wire is_copy_3d = (cmd_op == BLT_OP_COPY_3D);
	wire is_read    = is_copy_2d || is_copy_3d;

	wire [47:0] src_z_off_full;
	wire [47:0] src_y_off_full;
	wire [20:0] src_x_off;
	wire [47:0] dst_z_off_full;
	wire [47:0] dst_y_off_full;
	wire [20:0] dst_x_off;

	am_mul #(.AW(16), .BW(32), .SIGNED(0), .LAT(0)) u_mul_src_z (.clk(1'b0), .en(1'b1), .a(cmd_z),     .b(cmd_src_slice_stride), .p(src_z_off_full));
	am_mul #(.AW(16), .BW(32), .SIGNED(0), .LAT(0)) u_mul_src_y (.clk(1'b0), .en(1'b1), .a(cmd_src_y), .b(cmd_src_row_stride),   .p(src_y_off_full));
	am_mul #(.AW(16), .BW(5),  .SIGNED(0), .LAT(0)) u_mul_src_x (.clk(1'b0), .en(1'b1), .a(cmd_src_x), .b(cmd_px_bytes),         .p(src_x_off));
	am_mul #(.AW(16), .BW(32), .SIGNED(0), .LAT(0)) u_mul_dst_z (.clk(1'b0), .en(1'b1), .a(cmd_z),     .b(cmd_dst_slice_stride), .p(dst_z_off_full));
	am_mul #(.AW(16), .BW(32), .SIGNED(0), .LAT(0)) u_mul_dst_y (.clk(1'b0), .en(1'b1), .a(rect_y),    .b(cmd_dst_row_stride),   .p(dst_y_off_full));
	am_mul #(.AW(16), .BW(5),  .SIGNED(0), .LAT(0)) u_mul_dst_x (.clk(1'b0), .en(1'b1), .a(rect_x),    .b(cmd_px_bytes),         .p(dst_x_off));

	wire [31:0] src_z_off = src_z_off_full[31:0];
	wire [31:0] src_y_off = src_y_off_full[31:0];
	wire [31:0] dst_z_off = dst_z_off_full[31:0];
	wire [31:0] dst_y_off = dst_y_off_full[31:0];

	wire [31:0] src_3d_base_x;
	wire [31:0] src_3d_zy;
	wire [31:0] src_addr_3d;
	wire [31:0] src_2d_base_y;
	wire [31:0] src_addr_2d;

	wire [31:0] dst_3d_base_x;
	wire [31:0] dst_3d_zy;
	wire [31:0] dst_addr_3d;
	wire [31:0] dst_2d_base_y;
	wire [31:0] dst_addr_2d;

	/* verilator lint_off PINCONNECTEMPTY */
	am_add #(.W(32)) u_add_src3d_bx (.a({16'd0, cmd_src_x}), .b(cmd_src_base),      .ci(1'b0), .s(src_3d_base_x), .co());
	am_add #(.W(32)) u_add_src3d_zy (.a(src_z_off),          .b(src_y_off),         .ci(1'b0), .s(src_3d_zy),     .co());
	am_add #(.W(32)) u_add_src3d    (.a(src_3d_base_x),      .b(src_3d_zy),         .ci(1'b0), .s(src_addr_3d),   .co());
	am_add #(.W(32)) u_add_src2d_by (.a(cmd_src_base),       .b(src_y_off),         .ci(1'b0), .s(src_2d_base_y), .co());
	am_add #(.W(32)) u_add_src2d    (.a(src_2d_base_y),      .b({11'd0, src_x_off}), .ci(1'b0), .s(src_addr_2d),   .co());

	am_add #(.W(32)) u_add_dst3d_bx (.a({16'd0, rect_x}),    .b(cmd_dst_base),      .ci(1'b0), .s(dst_3d_base_x), .co());
	am_add #(.W(32)) u_add_dst3d_zy (.a(dst_z_off),          .b(dst_y_off),         .ci(1'b0), .s(dst_3d_zy),     .co());
	am_add #(.W(32)) u_add_dst3d    (.a(dst_3d_base_x),      .b(dst_3d_zy),         .ci(1'b0), .s(dst_addr_3d),   .co());
	am_add #(.W(32)) u_add_dst2d_by (.a(cmd_dst_base),       .b(dst_y_off),         .ci(1'b0), .s(dst_2d_base_y), .co());
	am_add #(.W(32)) u_add_dst2d    (.a(dst_2d_base_y),      .b({11'd0, dst_x_off}), .ci(1'b0), .s(dst_addr_2d),   .co());
	/* verilator lint_on PINCONNECTEMPTY */

	wire [31:0] src_addr = is_copy_3d ? src_addr_3d : src_addr_2d;
	wire [31:0] dst_addr = is_copy_3d ? dst_addr_3d : dst_addr_2d;

	/* ------------------------------------------------------------------
	 * Stage 0: Fill Replication & Write Byte-Enable Mask
	 * ------------------------------------------------------------------ */
	reg [31:0] fill_data_0;
	reg [31:0] fill_data_1;
	reg [31:0] fill_data_2;
	reg [31:0] fill_data_3;
	reg [31:0] base_mask;

	always @(*) begin
		case (cmd_px_bytes)
			BLT_PX_128B: begin
				fill_data_0 = cmd_fill_c0;
				fill_data_1 = cmd_fill_c1;
				fill_data_2 = cmd_fill_c2;
				fill_data_3 = cmd_fill_c3;
				base_mask   = 32'h0000_ffff;
			end
			BLT_PX_64B: begin
				fill_data_0 = cmd_fill_c0;
				fill_data_1 = cmd_fill_c1;
				fill_data_2 = cmd_fill_c0;
				fill_data_3 = cmd_fill_c1;
				base_mask   = 32'h0000_00ff;
			end
			default: begin
				fill_data_0 = cmd_fill_c0;
				fill_data_1 = cmd_fill_c0;
				fill_data_2 = cmd_fill_c0;
				fill_data_3 = cmd_fill_c0;
				base_mask   = 32'h0000_000f;
			end
		endcase
	end

	wire [31:0] write_be;
	am_shift #(.W(32), .SW(5), .DIR(2)) u_shl_write_be (
		.a(base_mask),
		.amt(dst_addr_2d[4:0]),
		.left(1'b1),
		.arith(1'b0),
		.y(write_be)
	);

	/* ------------------------------------------------------------------
	 * Stage 0: 4x MSAA RGBA8 Round-to-Nearest-Even (RNE) Resolve
	 * ------------------------------------------------------------------ */
	wire [7:0] resolved_ch [0:3];
	genvar ch;
	generate
		for (ch = 0; ch < 4; ch = ch + 1) begin : g_msaa_ch
			localparam integer HI = (3 - ch) * 8 + 7;
			localparam integer LO = (3 - ch) * 8;

			wire [7:0] s0 = cmd_msaa_samples[0][HI:LO];
			wire [7:0] s1 = cmd_msaa_samples[1][HI:LO];
			wire [7:0] s2 = cmd_msaa_samples[2][HI:LO];
			wire [7:0] s3 = cmd_msaa_samples[3][HI:LO];

			wire [8:0] sum_01;
			wire [8:0] sum_23;
			wire [9:0] sum_all;
			wire [7:0] q_plus1;

			/* verilator lint_off PINCONNECTEMPTY */
			am_add #(.W(9))  u_add_01  (.a({1'b0, s0}),     .b({1'b0, s1}),     .ci(1'b0), .s(sum_01),  .co());
			am_add #(.W(9))  u_add_23  (.a({1'b0, s2}),     .b({1'b0, s3}),     .ci(1'b0), .s(sum_23),  .co());
			am_add #(.W(10)) u_add_all (.a({1'b0, sum_01}), .b({1'b0, sum_23}), .ci(1'b0), .s(sum_all), .co());
			am_add #(.W(8))  u_add_rne (.a(sum_all[9:2]),   .b(8'd1),           .ci(1'b0), .s(q_plus1), .co());
			/* verilator lint_on PINCONNECTEMPTY */

			wire [1:0] rem      = sum_all[1:0];
			wire       round_up = (rem == 2'd3) || ((rem == 2'd2) && sum_all[2]);
			assign resolved_ch[ch] = round_up ? q_plus1 : sum_all[9:2];
		end
	endgenerate

	wire [31:0] resolved_px = {resolved_ch[0], resolved_ch[1], resolved_ch[2], resolved_ch[3]};

	/* ------------------------------------------------------------------
	 * Pipeline Handshake & Operation Counter
	 * ------------------------------------------------------------------ */
	reg [31:0] ops_cnt_q;
	wire [31:0] next_ops;
	/* verilator lint_off PINCONNECTEMPTY */
	am_add #(.W(32)) u_add_ops (.a(ops_cnt_q), .b(32'd1), .ci(1'b0), .s(next_ops), .co());
	/* verilator lint_on PINCONNECTEMPTY */

	reg         p1_valid_q;
	reg         p1_rect_valid_q;
	reg [15:0]  p1_rect_x_q;
	reg [15:0]  p1_rect_y_q;
	reg [15:0]  p1_rect_w_q;
	reg [15:0]  p1_rect_h_q;
	reg [31:0]  p1_src_addr_q;
	reg [31:0]  p1_dst_addr_q;
	reg [31:0]  p1_fill_data_q [0:3];
	reg [31:0]  p1_resolved_px_q;
	reg [31:0]  p1_next_ops_q;

	wire p1_inputs_vld = ~p1_rect_valid_q || amb_rsp_core_vld;
	wire rsp_core_vld  = p1_valid_q && p1_inputs_vld;
	wire p1_stage_done = rsp_core_vld && rsp_flop_rdy;

	wire p0_out_rdy    = ~p1_valid_q || p1_stage_done;
	wire p0_amb_rdy    = amb_req_flop_rdy || amb_req_sent_q || ~rect_valid;
	wire p0_stage_done = cmd_core_vld && p0_out_rdy && p0_amb_rdy;

	/* Pack 325-bit AmbReq: {write, line[26:0], be[31:0], wdata[255:0], tag[7:0], chk} */
	wire [26:0]  target_line = is_read ? src_addr[31:5] : dst_addr_2d[31:5];
	wire [255:0] wdata_line  = {
		fill_data_3, fill_data_2, fill_data_1, fill_data_0,
		fill_data_3, fill_data_2, fill_data_1, fill_data_0
	};
	wire [324:0] amb_req_pkt = {
		~is_read,
		target_line,
		is_read ? 32'hffff_ffff : write_be,
		wdata_line,
		{1'b0, ops_cnt_q[6:0]},
		1'b0
	};

	wire amb_req_core_vld = cmd_core_vld && rect_valid && ~amb_req_sent_q;

	/* Stage 1: Check response error when an AMB transaction was issued */
	wire amb_rsp_err = p1_rect_valid_q && amb_rsp_core_data[0];
	wire mem_ok      = ~amb_rsp_err;

	/* Pack 322-bit BltRsp */
	wire [64:0]  p1_rect_pkt = {p1_rect_x_q, p1_rect_y_q, p1_rect_w_q, p1_rect_h_q, p1_rect_valid_q};
	wire [321:0] rsp_pkt     = {
		mem_ok,
		p1_rect_pkt,
		p1_src_addr_q,
		p1_dst_addr_q,
		{p1_fill_data_q[3], p1_fill_data_q[2], p1_fill_data_q[1], p1_fill_data_q[0]},
		p1_resolved_px_q,
		p1_next_ops_q
	};

	/* Skid buffer load/clear strobes */
	wire cmd_load_en         = _cmd_r_vld && cmd_flop_rdy;
	wire cmd_skid_load_en    = cmd_buf_vld_q && cmd_skid_free && ~p0_stage_done;
	wire cmd_skid_clear_en   = cmd_skid_vld_q && p0_stage_done;
	wire cmd_skid_vld_en     = cmd_skid_load_en || cmd_skid_clear_en;

	wire amb_rsp_consume     = p1_stage_done && p1_rect_valid_q;
	wire amb_rsp_load_en     = _amb_rsp_r_vld && amb_rsp_flop_rdy;
	wire amb_rsp_skid_load   = amb_rsp_buf_vld_q && amb_rsp_skid_free && ~amb_rsp_consume;
	wire amb_rsp_skid_clear  = amb_rsp_skid_vld_q && amb_rsp_consume;
	wire amb_rsp_skid_vld_en = amb_rsp_skid_load || amb_rsp_skid_clear;

	wire amb_req_load_en     = amb_req_core_vld && amb_req_flop_rdy;
	wire amb_req_skid_load   = amb_req_buf_vld_q && amb_req_skid_free && ~_amb_req_s_rdy;
	wire amb_req_skid_clear  = amb_req_skid_vld_q && _amb_req_s_rdy;
	wire amb_req_skid_vld_en = amb_req_skid_load || amb_req_skid_clear;
	wire amb_req_done_en     = amb_req_load_en || (rect_valid && p0_stage_done);

	wire rsp_load_en         = rsp_core_vld && rsp_flop_rdy;
	wire rsp_skid_load_en    = rsp_buf_vld_q && rsp_skid_free && ~_rsp_s_rdy;
	wire rsp_skid_clear_en   = rsp_skid_vld_q && _rsp_s_rdy;
	wire rsp_skid_vld_en     = rsp_skid_load_en || rsp_skid_clear_en;

	/* Datapath registers (reset-free) */
	always @(posedge clk) begin
		if (p0_stage_done) begin
			p1_next_ops_q    <= next_ops;
			p1_src_addr_q    <= src_addr;
			p1_dst_addr_q    <= dst_addr;
			p1_rect_valid_q  <= rect_valid;
			p1_fill_data_q[0] <= fill_data_0;
			p1_fill_data_q[1] <= fill_data_1;
			p1_fill_data_q[2] <= fill_data_2;
			p1_fill_data_q[3] <= fill_data_3;
			p1_resolved_px_q <= resolved_px;
			p1_rect_x_q      <= rect_x;
			p1_rect_y_q      <= rect_y;
			p1_rect_w_q      <= rect_w;
			p1_rect_h_q      <= rect_h;
		end
		if (amb_req_skid_load)
			amb_req_skid_q <= amb_req_buf_q;
		if (amb_req_load_en)
			amb_req_buf_q <= amb_req_pkt;
		if (amb_rsp_skid_load)
			amb_rsp_skid_q <= amb_rsp_buf_q;
		if (amb_rsp_load_en)
			amb_rsp_buf_q <= _amb_rsp_r;
		if (cmd_skid_load_en)
			cmd_skid_q <= cmd_buf_q;
		if (cmd_load_en)
			cmd_buf_q <= _cmd_r;
		if (rsp_skid_load_en)
			rsp_skid_q <= rsp_buf_q;
		if (rsp_load_en)
			rsp_buf_q <= rsp_pkt;
	end

	/* Control registers (synchronous active-low reset) */
	always @(posedge clk) begin
		if (!rst_n) begin
			ops_cnt_q         <= 32'd0;
			p1_valid_q        <= 1'b0;
			amb_req_sent_q    <= 1'b0;
			amb_req_buf_vld_q <= 1'b0;
			amb_req_skid_vld_q <= 1'b0;
			amb_rsp_buf_vld_q <= 1'b0;
			amb_rsp_skid_vld_q <= 1'b0;
			cmd_buf_vld_q     <= 1'b0;
			cmd_skid_vld_q    <= 1'b0;
			rsp_buf_vld_q     <= 1'b0;
			rsp_skid_vld_q    <= 1'b0;
		end else begin
			if (p0_stage_done)
				ops_cnt_q <= next_ops;
			if (p0_stage_done || p1_stage_done)
				p1_valid_q <= p0_stage_done;
			if (amb_req_done_en)
				amb_req_sent_q <= amb_req_load_en && ~(rect_valid && p0_stage_done);

			if (amb_req_skid_vld_en)
				amb_req_skid_vld_q <= amb_req_skid_free;
			if (amb_req_flop_rdy)
				amb_req_buf_vld_q <= amb_req_core_vld;

			if (amb_rsp_skid_vld_en)
				amb_rsp_skid_vld_q <= amb_rsp_skid_free;
			if (amb_rsp_flop_rdy)
				amb_rsp_buf_vld_q <= _amb_rsp_r_vld;

			if (cmd_skid_vld_en)
				cmd_skid_vld_q <= cmd_skid_free;
			if (cmd_flop_rdy)
				cmd_buf_vld_q <= _cmd_r_vld;

			if (rsp_skid_vld_en)
				rsp_skid_vld_q <= rsp_skid_free;
			if (rsp_flop_rdy)
				rsp_buf_vld_q <= rsp_core_vld;
		end
	end

	assign _cmd_r_rdy     = cmd_flop_rdy;
	assign _rsp_s         = rsp_skid_vld_q ? rsp_skid_q : rsp_buf_q;
	assign _rsp_s_vld     = rsp_buf_vld_q | rsp_skid_vld_q;
	assign _amb_req_s     = amb_req_skid_vld_q ? amb_req_skid_q : amb_req_buf_q;
	assign _amb_req_s_vld = amb_req_buf_vld_q | amb_req_skid_vld_q;
	assign _amb_rsp_r_rdy = amb_rsp_flop_rdy;

	wire unused_ok = &{
		1'b0,
		amb_rsp_core_data[265:1],
		src_z_off_full[47:32],
		src_y_off_full[47:32],
		dst_z_off_full[47:32],
		dst_y_off_full[47:32]
	};
endmodule

`default_nettype wire
