/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_blt_core: 2D Blitter core (Stage 2 Base RTL, Verilog-2005, arith-lint = 0).
 *
 * Interface Contract: Class E (valid/ready on all channels, 1-deep skid buffers).
 *
 * Boundary Struct Bit-Maps (MSB-first):
 *   _ctrl_r    [51:0]  StatePipe : {we[51], idx[50:41], wdata[40:9], ctrl[8:1], core_rst_n[0]}
 *   _kick_r    [266:0] BltKick   : {op[266:264], dst_addr[263:232], src_addr[231:200],
 *                                   dst_pitch[199:184], src_pitch[183:168], width[167:152],
 *                                   height[151:136], color[135:8], fmt[7:0]}
 *   _abort_r   [0:0]   bool      : {abort[0]}
 *   _amb_req_s [619:0] AmbReq    : {write[619], line[618:585], be[584:521], wdata[520:9],
 *                                   tag[8:1], nocache[0]}
 *   _amb_rsp_r [522:0] AmbRsp    : {write[522], tag[521:514], rdata[513:2], error[1], nocache[0]}
 *   _status_s  [2:0]   BltStatus : {busy[2], done[1], error[0]}
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_blt_core (
	input  wire         clk,
	input  wire         rst_n,
	input  wire [51:0]  _ctrl_r,
	input  wire         _ctrl_r_vld,
	output wire         _ctrl_r_rdy,
	input  wire [266:0] _kick_r,
	input  wire         _kick_r_vld,
	output wire         _kick_r_rdy,
	input  wire         _abort_r,
	input  wire         _abort_r_vld,
	output wire         _abort_r_rdy,
	output wire [619:0] _amb_req_s,
	output wire         _amb_req_s_vld,
	input  wire         _amb_req_s_rdy,
	input  wire [522:0] _amb_rsp_r,
	input  wire         _amb_rsp_r_vld,
	output wire         _amb_rsp_r_rdy,
	output wire [2:0]   _status_s,
	output wire         _status_s_vld,
	input  wire         _status_s_rdy
);

	/* ========================================================================
	 * Localparams
	 * ======================================================================== */

	localparam [2:0] BLT_OP_FILL = 3'd0;
	localparam [2:0] BLT_OP_COPY = 3'd1;

	localparam [2:0] ST_IDLE        = 3'd0;
	localparam [2:0] ST_READ_REQ    = 3'd1;
	localparam [2:0] ST_READ_RSP    = 3'd2;
	localparam [2:0] ST_WRITE_PREP  = 3'd3;
	localparam [2:0] ST_WRITE_REQ   = 3'd4;
	localparam [2:0] ST_WRITE_RSP   = 3'd5;
	localparam [2:0] ST_ABORT_DRAIN = 3'd6;

	localparam [7:0] FMT_R8_UNORM           = 8'h10;
	localparam [7:0] FMT_R8G8_UNORM         = 8'h18;
	localparam [7:0] FMT_R16G16B16A16_FLOAT = 8'h44;
	localparam [7:0] FMT_R32G32B32A32_FLOAT = 8'h6C;

	/* ========================================================================
	 * Pipeline & Skid Buffer Registers
	 * ======================================================================== */

	reg         p0_ctrl_v_q;
	reg         p0_ctrl_core_rst_n_q;
	reg         p1_inputs_vld_q;

	reg         ctrl_not_latched_q;
	reg         abort_not_latched_q;
	reg         amb_rsp_not_latched_q;
	reg         kick_not_latched_q;

	reg  [51:0] ctrl_dat_q;
	reg         ctrl_vld_q;
	reg  [51:0] ctrl_skid_dat_q;
	reg         ctrl_skid_vld_q;

	reg [266:0] kick_dat_q;
	reg         kick_vld_q;
	reg [266:0] kick_skid_dat_q;
	reg         kick_skid_vld_q;

	reg         abort_dat_q;
	reg         abort_vld_q;
	reg         abort_skid_dat_q;
	reg         abort_skid_vld_q;

	reg [522:0] amb_rsp_dat_q;
	reg         amb_rsp_vld_q;
	reg [522:0] amb_rsp_skid_dat_q;
	reg         amb_rsp_skid_vld_q;

	reg [619:0] amb_req_dat_q;
	reg         amb_req_vld_q;
	reg [619:0] amb_req_skid_dat_q;
	reg         amb_req_skid_vld_q;
	reg         amb_req_already_done_q;

	reg   [2:0] status_dat_q;
	reg         status_vld_q;
	reg   [2:0] status_skid_dat_q;
	reg         status_skid_vld_q;
	reg         status_already_done_q;

	/* ========================================================================
	 * Architectural FSM State Registers
	 * ======================================================================== */

	reg   [2:0] fsm_q;
	reg   [2:0] kick_op_q;
	reg  [15:0] kick_dst_pitch_q;
	reg  [15:0] kick_src_pitch_q;
	reg  [15:0] kick_width_q;
	reg  [15:0] kick_height_q;
	reg [127:0] kick_color_q;
	reg   [4:0] bpp_bytes_q;
	reg  [15:0] base_mask_q;
	reg  [15:0] cur_x_q;
	reg  [15:0] cur_y_q;
	reg  [31:0] row_dst_addr_q;
	reg  [31:0] row_src_addr_q;
	reg  [31:0] cur_dst_addr_q;
	reg  [31:0] cur_src_addr_q;
	reg [511:0] rd_data_q;
	reg [127:0] wr_pixel_q;
	reg  [63:0] wr_be_q;
	reg         is_last_x_q;
	reg         is_last_y_q;
	reg         pending_rsp_q;

	reg   [2:0] fsm_d;
	reg   [2:0] kick_op_d;
	reg  [15:0] kick_dst_pitch_d;
	reg  [15:0] kick_src_pitch_d;
	reg  [15:0] kick_width_d;
	reg  [15:0] kick_height_d;
	reg [127:0] kick_color_d;
	reg   [4:0] bpp_bytes_d;
	reg  [15:0] base_mask_d;
	reg  [15:0] cur_x_d;
	reg  [15:0] cur_y_d;
	reg  [31:0] row_dst_addr_d;
	reg  [31:0] row_src_addr_d;
	reg  [31:0] cur_dst_addr_d;
	reg  [31:0] cur_src_addr_d;
	reg [511:0] rd_data_d;
	reg [127:0] wr_pixel_d;
	reg  [63:0] wr_be_d;
	reg         is_last_x_d;
	reg         is_last_y_d;
	reg         pending_rsp_d;

	/* ========================================================================
	 * Handshake & Skid Control Wires
	 * ======================================================================== */

	reg         amb_req_send;
	reg [619:0] amb_req_buf;
	reg         status_send;
	reg   [2:0] status_buf;

	wire amb_req_from_skid_rdy = ~amb_req_skid_vld_q;
	wire amb_req_flop_rdy      = amb_req_from_skid_rdy | ~amb_req_vld_q;
	wire status_from_skid_rdy  = ~status_skid_vld_q;
	wire status_flop_rdy       = status_from_skid_rdy | ~status_vld_q;

	wire active_outputs_rdy =
		(amb_req_flop_rdy | amb_req_already_done_q | ~amb_req_send) &
		(status_flop_rdy | status_already_done_q | ~status_send);

	wire p1_stage_done  = p1_inputs_vld_q & active_outputs_rdy;
	wire stage0_out_rdy = ~p1_inputs_vld_q | p1_stage_done;

	/* --- Input channel: ctrl_r (Stage 0) --- */
	wire        ctrl_vld_or       = ctrl_vld_q | ctrl_skid_vld_q;
	wire [51:0] ctrl_dat_sel      = ctrl_skid_vld_q ? ctrl_skid_dat_q : ctrl_dat_q;
	wire        ctrl_v            = ctrl_vld_or & ctrl_not_latched_q;
	wire [51:0] ctrl_dat          = ctrl_v ? ctrl_dat_sel : 52'd0;
	wire        ctrl_core_rst_n   = ctrl_dat[0];
	wire        ctrl_consumed     = stage0_out_rdy & ctrl_not_latched_q;
	wire        ctrl_from_skid    = ~ctrl_skid_vld_q;
	wire        ctrl_flop_rdy     = ctrl_from_skid | ~ctrl_vld_q;
	wire        ctrl_load_en      = _ctrl_r_vld & ctrl_flop_rdy;
	wire        ctrl_skid_dat_en  = ctrl_vld_q & ctrl_from_skid & ~ctrl_consumed;
	wire        ctrl_skid_vld_en  = ctrl_skid_dat_en | (ctrl_skid_vld_q & ctrl_consumed);
	wire        ctrl_not_latch_en = ~ctrl_vld_or | stage0_out_rdy;

	/* --- Input channel: abort_r (Stage 1) --- */
	wire        abort_vld_or       = abort_vld_q | abort_skid_vld_q;
	wire        abort_dat_sel      = abort_skid_vld_q ? abort_skid_dat_q : abort_dat_q;
	wire        abort_v            = abort_vld_or & abort_not_latched_q;
	wire        abort_dat          = abort_v ? abort_dat_sel : 1'b0;
	wire        abort_consumed     = p1_stage_done & abort_not_latched_q;
	wire        abort_from_skid    = ~abort_skid_vld_q;
	wire        abort_flop_rdy     = abort_from_skid | ~abort_vld_q;
	wire        abort_load_en      = _abort_r_vld & abort_flop_rdy;
	wire        abort_skid_dat_en  = abort_vld_q & abort_from_skid & ~abort_consumed;
	wire        abort_skid_vld_en  = abort_skid_dat_en | (abort_skid_vld_q & abort_consumed);
	wire        abort_not_latch_en = (p1_inputs_vld_q & ~abort_vld_or) | p1_stage_done;

	/* --- Input channel: amb_rsp_r (Stage 1) --- */
	wire         amb_rsp_vld_or       = amb_rsp_vld_q | amb_rsp_skid_vld_q;
	wire [522:0] amb_rsp_dat_sel      = amb_rsp_skid_vld_q ? amb_rsp_skid_dat_q : amb_rsp_dat_q;
	wire         rsp_v                = amb_rsp_vld_or & amb_rsp_not_latched_q;
	wire [522:0] rsp_dat              = rsp_v ? amb_rsp_dat_sel : 523'd0;
	wire         amb_rsp_consumed     = p1_stage_done & amb_rsp_not_latched_q;
	wire         amb_rsp_from_skid    = ~amb_rsp_skid_vld_q;
	wire         amb_rsp_flop_rdy     = amb_rsp_from_skid | ~amb_rsp_vld_q;
	wire         amb_rsp_load_en      = _amb_rsp_r_vld & amb_rsp_flop_rdy;
	wire         amb_rsp_skid_dat_en  = amb_rsp_vld_q & amb_rsp_from_skid & ~amb_rsp_consumed;
	wire         amb_rsp_skid_vld_en  = amb_rsp_skid_dat_en |
	                                    (amb_rsp_skid_vld_q & amb_rsp_consumed);
	wire         amb_rsp_not_latch_en = (p1_inputs_vld_q & ~amb_rsp_vld_or) | p1_stage_done;

	/* --- Input channel: kick_r (Stage 1, conditional on ST_IDLE) --- */
	wire         sw_reset            = p0_ctrl_v_q & ~p0_ctrl_core_rst_n_q;
	wire         do_abort            = abort_v & abort_dat;
	wire         can_recv_kick       = ~sw_reset & ~do_abort & (fsm_q == ST_IDLE);
	wire         kick_vld_or         = kick_vld_q | kick_skid_vld_q;
	wire [266:0] kick_dat_sel        = kick_skid_vld_q ? kick_skid_dat_q : kick_dat_q;
	wire         kick_active         = can_recv_kick & kick_not_latched_q;
	wire         kick_v              = kick_vld_or & kick_active;
	wire [266:0] kick_dat            = kick_v ? kick_dat_sel : 267'd0;
	wire         kick_consumed       = p1_stage_done & kick_active;
	wire         kick_from_skid      = ~kick_skid_vld_q;
	wire         kick_flop_rdy       = kick_from_skid | ~kick_vld_q;
	wire         kick_load_en        = _kick_r_vld & kick_flop_rdy;
	wire         kick_skid_dat_en    = kick_vld_q & kick_from_skid & ~kick_consumed;
	wire         kick_skid_vld_en    = kick_skid_dat_en | (kick_skid_vld_q & kick_consumed);
	wire         kick_not_latch_en   = (p1_inputs_vld_q & ~kick_vld_or & can_recv_kick) |
	                                   p1_stage_done;

	/* --- Output channel: amb_req_s --- */
	wire amb_req_vld_buf         = p1_inputs_vld_q & amb_req_send & ~amb_req_already_done_q;
	wire amb_req_load_en         = amb_req_vld_buf & amb_req_flop_rdy;
	wire amb_req_skid_dat_en     = amb_req_vld_q & amb_req_from_skid_rdy & ~_amb_req_s_rdy;
	wire amb_req_skid_vld_en     = amb_req_skid_dat_en | (amb_req_skid_vld_q & _amb_req_s_rdy);
	wire amb_req_done_this_cycle = amb_req_send & p1_stage_done;
	wire amb_req_already_done_en = amb_req_load_en | amb_req_done_this_cycle;
	wire amb_req_already_done_d  = amb_req_load_en & ~amb_req_done_this_cycle;

	/* --- Output channel: status_s --- */
	wire status_vld_buf          = p1_inputs_vld_q & status_send & ~status_already_done_q;
	wire status_load_en          = status_vld_buf & status_flop_rdy;
	wire status_skid_dat_en      = status_vld_q & status_from_skid_rdy & ~_status_s_rdy;
	wire status_skid_vld_en      = status_skid_dat_en | (status_skid_vld_q & _status_s_rdy);
	wire status_done_this_cycle  = status_send & p1_stage_done;
	wire status_already_done_en  = status_load_en | status_done_this_cycle;
	wire status_already_done_d   = status_load_en & ~status_done_this_cycle;

	/* ========================================================================
	 * Boundary Struct Unpack (MSB-first)
	 * ======================================================================== */

	wire   [2:0] kick_op        = kick_dat[266:264];
	wire  [31:0] kick_dst_addr  = kick_dat[263:232];
	wire  [31:0] kick_src_addr  = kick_dat[231:200];
	wire  [15:0] kick_dst_pitch = kick_dat[199:184];
	wire  [15:0] kick_src_pitch = kick_dat[183:168];
	wire  [15:0] kick_width     = kick_dat[167:152];
	wire  [15:0] kick_height    = kick_dat[151:136];
	wire [127:0] kick_color     = kick_dat[135:8];
	wire   [7:0] kick_fmt       = kick_dat[7:0];

	wire [511:0] rsp_rdata      = rsp_dat[513:2];
	wire         rsp_error      = rsp_dat[1];

	/* ========================================================================
	 * Datapath Arithmetic & Format Decode (hw_add / hw_shift, arith-lint = 0)
	 * ======================================================================== */

	reg   [4:0] kick_bpp_bytes;
	reg  [15:0] kick_base_mask;

	always @(*) begin
		case (kick_fmt)
			FMT_R8_UNORM: begin
				kick_bpp_bytes = 5'd1;
				kick_base_mask = 16'h0001;
			end
			FMT_R8G8_UNORM: begin
				kick_bpp_bytes = 5'd2;
				kick_base_mask = 16'h0003;
			end
			FMT_R16G16B16A16_FLOAT: begin
				kick_bpp_bytes = 5'd8;
				kick_base_mask = 16'h00FF;
			end
			FMT_R32G32B32A32_FLOAT: begin
				kick_bpp_bytes = 5'd16;
				kick_base_mask = 16'hFFFF;
			end
			default: begin
				kick_bpp_bytes = 5'd4;
				kick_base_mask = 16'h000F;
			end
		endcase
	end

	wire  [15:0] next_x;
	wire  [15:0] next_y;
	wire  [31:0] next_cur_dst_addr;
	wire  [31:0] next_cur_src_addr;
	wire  [31:0] next_row_dst_addr;
	wire  [31:0] next_row_src_addr;
	wire [511:0] rd_shifted;
	wire  [63:0] wr_be_shifted;
	wire [511:0] wr_data_shifted;

	wire   [5:0] src_off      = cur_src_addr_q[5:0];
	wire   [5:0] dst_off      = cur_dst_addr_q[5:0];
	wire   [8:0] src_bit_sh   = {src_off, 3'b000};
	wire   [8:0] dst_bit_sh   = {dst_off, 3'b000};
	wire  [33:0] src_line34   = {8'h00, cur_src_addr_q[31:6]};
	wire  [33:0] dst_line34   = {8'h00, cur_dst_addr_q[31:6]};

	/* verilator lint_off PINCONNECTEMPTY */
	hw_add #(.W(16)) u_add_next_x (
		.a(cur_x_q),
		.b(16'h0001),
		.ci(1'b0),
		.s(next_x),
		.co()
	);

	hw_add #(.W(16)) u_add_next_y (
		.a(cur_y_q),
		.b(16'h0001),
		.ci(1'b0),
		.s(next_y),
		.co()
	);

	hw_shift #(.W(512), .SW(9), .DIR(1)) u_shrl_rd_px (
		.a(rd_data_q),
		.amt(src_bit_sh),
		.left(1'b0),
		.arith(1'b0),
		.y(rd_shifted)
	);

	hw_add #(.W(32)) u_add_cur_dst (
		.a(cur_dst_addr_q),
		.b({27'd0, bpp_bytes_q}),
		.ci(1'b0),
		.s(next_cur_dst_addr),
		.co()
	);

	hw_add #(.W(32)) u_add_cur_src (
		.a(cur_src_addr_q),
		.b({27'd0, bpp_bytes_q}),
		.ci(1'b0),
		.s(next_cur_src_addr),
		.co()
	);

	hw_shift #(.W(64), .SW(6), .DIR(2)) u_shll_wr_be (
		.a({48'd0, base_mask_q}),
		.amt(dst_off),
		.left(1'b1),
		.arith(1'b0),
		.y(wr_be_shifted)
	);

	hw_shift #(.W(512), .SW(9), .DIR(2)) u_shll_wr_data (
		.a({384'd0, wr_pixel_q}),
		.amt(dst_bit_sh),
		.left(1'b1),
		.arith(1'b0),
		.y(wr_data_shifted)
	);

	hw_add #(.W(32)) u_add_row_dst (
		.a(row_dst_addr_q),
		.b({16'h0000, kick_dst_pitch_q}),
		.ci(1'b0),
		.s(next_row_dst_addr),
		.co()
	);

	hw_add #(.W(32)) u_add_row_src (
		.a(row_src_addr_q),
		.b({16'h0000, kick_src_pitch_q}),
		.ci(1'b0),
		.s(next_row_src_addr),
		.co()
	);
	/* verilator lint_on PINCONNECTEMPTY */

	/* ========================================================================
	 * Next-State FSM Combinational Logic
	 * ======================================================================== */

	wire kick_op_valid = (kick_op == BLT_OP_FILL) || (kick_op == BLT_OP_COPY);

	always @(*) begin
		fsm_d            = fsm_q;
		kick_op_d        = kick_op_q;
		kick_dst_pitch_d = kick_dst_pitch_q;
		kick_src_pitch_d = kick_src_pitch_q;
		kick_width_d     = kick_width_q;
		kick_height_d    = kick_height_q;
		kick_color_d     = kick_color_q;
		bpp_bytes_d      = bpp_bytes_q;
		base_mask_d      = base_mask_q;
		cur_x_d          = cur_x_q;
		cur_y_d          = cur_y_q;
		row_dst_addr_d   = row_dst_addr_q;
		row_src_addr_d   = row_src_addr_q;
		cur_dst_addr_d   = cur_dst_addr_q;
		cur_src_addr_d   = cur_src_addr_q;
		rd_data_d        = rd_data_q;
		wr_pixel_d       = wr_pixel_q;
		wr_be_d          = wr_be_q;
		is_last_x_d      = is_last_x_q;
		is_last_y_d      = is_last_y_q;
		pending_rsp_d    = pending_rsp_q;

		amb_req_send     = 1'b0;
		amb_req_buf      = 620'd0;
		status_send      = 1'b0;
		status_buf       = 3'b000;

		if (sw_reset) begin
			if (fsm_q != ST_IDLE) begin
				status_send = 1'b1;
				status_buf  = 3'b000;
			end
			fsm_d            = ST_IDLE;
			kick_op_d        = 3'd0;
			kick_dst_pitch_d = 16'd0;
			kick_src_pitch_d = 16'd0;
			kick_width_d     = 16'd0;
			kick_height_d    = 16'd0;
			kick_color_d     = 128'd0;
			bpp_bytes_d      = 5'd0;
			base_mask_d      = 16'd0;
			cur_x_d          = 16'd0;
			cur_y_d          = 16'd0;
			row_dst_addr_d   = 32'd0;
			row_src_addr_d   = 32'd0;
			cur_dst_addr_d   = 32'd0;
			cur_src_addr_d   = 32'd0;
			rd_data_d        = 512'd0;
			wr_pixel_d       = 128'd0;
			wr_be_d          = 64'd0;
			is_last_x_d      = 1'b0;
			is_last_y_d      = 1'b0;
			pending_rsp_d    = 1'b0;
		end else if (do_abort) begin
			if (pending_rsp_q && !rsp_v) begin
				fsm_d         = ST_ABORT_DRAIN;
				pending_rsp_d = 1'b1;
			end else begin
				if (fsm_q != ST_IDLE) begin
					status_send = 1'b1;
					status_buf  = 3'b000;
				end
				fsm_d            = ST_IDLE;
				kick_op_d        = 3'd0;
				kick_dst_pitch_d = 16'd0;
				kick_src_pitch_d = 16'd0;
				kick_width_d     = 16'd0;
				kick_height_d    = 16'd0;
				kick_color_d     = 128'd0;
				bpp_bytes_d      = 5'd0;
				base_mask_d      = 16'd0;
				cur_x_d          = 16'd0;
				cur_y_d          = 16'd0;
				row_dst_addr_d   = 32'd0;
				row_src_addr_d   = 32'd0;
				cur_dst_addr_d   = 32'd0;
				cur_src_addr_d   = 32'd0;
				rd_data_d        = 512'd0;
				wr_pixel_d       = 128'd0;
				wr_be_d          = 64'd0;
				is_last_x_d      = 1'b0;
				is_last_y_d      = 1'b0;
				pending_rsp_d    = 1'b0;
			end
		end else begin
			case (fsm_q)
				ST_ABORT_DRAIN: begin
					if (rsp_v) begin
						status_send      = 1'b1;
						status_buf       = 3'b000;
						fsm_d            = ST_IDLE;
						kick_op_d        = 3'd0;
						kick_dst_pitch_d = 16'd0;
						kick_src_pitch_d = 16'd0;
						kick_width_d     = 16'd0;
						kick_height_d    = 16'd0;
						kick_color_d     = 128'd0;
						bpp_bytes_d      = 5'd0;
						base_mask_d      = 16'd0;
						cur_x_d          = 16'd0;
						cur_y_d          = 16'd0;
						row_dst_addr_d   = 32'd0;
						row_src_addr_d   = 32'd0;
						cur_dst_addr_d   = 32'd0;
						cur_src_addr_d   = 32'd0;
						rd_data_d        = 512'd0;
						wr_pixel_d       = 128'd0;
						wr_be_d          = 64'd0;
						is_last_x_d      = 1'b0;
						is_last_y_d      = 1'b0;
						pending_rsp_d    = 1'b0;
					end
				end

				ST_IDLE: begin
					if (kick_v) begin
						if (!kick_op_valid) begin
							status_send      = 1'b1;
							status_buf       = 3'b011;
							fsm_d            = ST_IDLE;
							kick_op_d        = 3'd0;
							kick_dst_pitch_d = 16'd0;
							kick_src_pitch_d = 16'd0;
							kick_width_d     = 16'd0;
							kick_height_d    = 16'd0;
							kick_color_d     = 128'd0;
							bpp_bytes_d      = 5'd0;
							base_mask_d      = 16'd0;
							cur_x_d          = 16'd0;
							cur_y_d          = 16'd0;
							row_dst_addr_d   = 32'd0;
							row_src_addr_d   = 32'd0;
							cur_dst_addr_d   = 32'd0;
							cur_src_addr_d   = 32'd0;
							rd_data_d        = 512'd0;
							wr_pixel_d       = 128'd0;
							wr_be_d          = 64'd0;
							is_last_x_d      = 1'b0;
							is_last_y_d      = 1'b0;
							pending_rsp_d    = 1'b0;
						end else if ((kick_width == 16'd0) || (kick_height == 16'd0)) begin
							status_send      = 1'b1;
							status_buf       = 3'b010;
							fsm_d            = ST_IDLE;
							kick_op_d        = 3'd0;
							kick_dst_pitch_d = 16'd0;
							kick_src_pitch_d = 16'd0;
							kick_width_d     = 16'd0;
							kick_height_d    = 16'd0;
							kick_color_d     = 128'd0;
							bpp_bytes_d      = 5'd0;
							base_mask_d      = 16'd0;
							cur_x_d          = 16'd0;
							cur_y_d          = 16'd0;
							row_dst_addr_d   = 32'd0;
							row_src_addr_d   = 32'd0;
							cur_dst_addr_d   = 32'd0;
							cur_src_addr_d   = 32'd0;
							rd_data_d        = 512'd0;
							wr_pixel_d       = 128'd0;
							wr_be_d          = 64'd0;
							is_last_x_d      = 1'b0;
							is_last_y_d      = 1'b0;
							pending_rsp_d    = 1'b0;
						end else begin
							status_send      = 1'b1;
							status_buf       = 3'b100;
							fsm_d            = (kick_op == BLT_OP_COPY) ?
							                   ST_READ_REQ : ST_WRITE_PREP;
							kick_op_d        = kick_op;
							kick_dst_pitch_d = kick_dst_pitch;
							kick_src_pitch_d = kick_src_pitch;
							kick_width_d     = kick_width;
							kick_height_d    = kick_height;
							kick_color_d     = kick_color;
							bpp_bytes_d      = kick_bpp_bytes;
							base_mask_d      = kick_base_mask;
							cur_x_d          = 16'd0;
							cur_y_d          = 16'd0;
							row_dst_addr_d   = kick_dst_addr;
							row_src_addr_d   = kick_src_addr;
							cur_dst_addr_d   = kick_dst_addr;
							cur_src_addr_d   = kick_src_addr;
							rd_data_d        = 512'd0;
							wr_pixel_d       = 128'd0;
							wr_be_d          = 64'd0;
							is_last_x_d      = 1'b0;
							is_last_y_d      = 1'b0;
							pending_rsp_d    = 1'b0;
						end
					end
				end

				ST_READ_REQ: begin
					amb_req_send  = 1'b1;
					amb_req_buf   = {1'b0, src_line34, 64'd0, 512'd0, 8'd1, 1'b0};
					fsm_d         = ST_READ_RSP;
					pending_rsp_d = 1'b1;
				end

				ST_READ_RSP: begin
					if (rsp_v) begin
						if (rsp_error) begin
							status_send      = 1'b1;
							status_buf       = 3'b011;
							fsm_d            = ST_IDLE;
							kick_op_d        = 3'd0;
							kick_dst_pitch_d = 16'd0;
							kick_src_pitch_d = 16'd0;
							kick_width_d     = 16'd0;
							kick_height_d    = 16'd0;
							kick_color_d     = 128'd0;
							bpp_bytes_d      = 5'd0;
							base_mask_d      = 16'd0;
							cur_x_d          = 16'd0;
							cur_y_d          = 16'd0;
							row_dst_addr_d   = 32'd0;
							row_src_addr_d   = 32'd0;
							cur_dst_addr_d   = 32'd0;
							cur_src_addr_d   = 32'd0;
							rd_data_d        = 512'd0;
							wr_pixel_d       = 128'd0;
							wr_be_d          = 64'd0;
							is_last_x_d      = 1'b0;
							is_last_y_d      = 1'b0;
							pending_rsp_d    = 1'b0;
						end else begin
							fsm_d         = ST_WRITE_PREP;
							rd_data_d     = rsp_rdata;
							pending_rsp_d = 1'b0;
						end
					end
				end

				ST_WRITE_PREP: begin
					wr_pixel_d  = (kick_op_q == BLT_OP_COPY) ? rd_shifted[127:0] : kick_color_q;
					wr_be_d     = wr_be_shifted;
					is_last_x_d = (next_x == kick_width_q);
					is_last_y_d = (next_y == kick_height_q);
					fsm_d       = ST_WRITE_REQ;
				end

				ST_WRITE_REQ: begin
					amb_req_send  = 1'b1;
					amb_req_buf   = {1'b1, dst_line34, wr_be_q, wr_data_shifted,
					                 8'd2, 1'b0};
					fsm_d         = ST_WRITE_RSP;
					pending_rsp_d = 1'b1;
				end

				default: begin
					/* ST_WRITE_RSP */
					if (rsp_v) begin
						if (rsp_error) begin
							status_send      = 1'b1;
							status_buf       = 3'b011;
							fsm_d            = ST_IDLE;
							kick_op_d        = 3'd0;
							kick_dst_pitch_d = 16'd0;
							kick_src_pitch_d = 16'd0;
							kick_width_d     = 16'd0;
							kick_height_d    = 16'd0;
							kick_color_d     = 128'd0;
							bpp_bytes_d      = 5'd0;
							base_mask_d      = 16'd0;
							cur_x_d          = 16'd0;
							cur_y_d          = 16'd0;
							row_dst_addr_d   = 32'd0;
							row_src_addr_d   = 32'd0;
							cur_dst_addr_d   = 32'd0;
							cur_src_addr_d   = 32'd0;
							rd_data_d        = 512'd0;
							wr_pixel_d       = 128'd0;
							wr_be_d          = 64'd0;
							is_last_x_d      = 1'b0;
							is_last_y_d      = 1'b0;
							pending_rsp_d    = 1'b0;
						end else if (!is_last_x_q) begin
							fsm_d          = (kick_op_q == BLT_OP_COPY) ?
							                 ST_READ_REQ : ST_WRITE_PREP;
							cur_x_d        = next_x;
							cur_dst_addr_d = next_cur_dst_addr;
							cur_src_addr_d = next_cur_src_addr;
							pending_rsp_d  = 1'b0;
						end else if (!is_last_y_q) begin
							fsm_d          = (kick_op_q == BLT_OP_COPY) ?
							                 ST_READ_REQ : ST_WRITE_PREP;
							cur_x_d        = 16'd0;
							cur_y_d        = next_y;
							row_dst_addr_d = next_row_dst_addr;
							row_src_addr_d = next_row_src_addr;
							cur_dst_addr_d = next_row_dst_addr;
							cur_src_addr_d = next_row_src_addr;
							pending_rsp_d  = 1'b0;
						end else begin
							status_send      = 1'b1;
							status_buf       = 3'b010;
							fsm_d            = ST_IDLE;
							kick_op_d        = 3'd0;
							kick_dst_pitch_d = 16'd0;
							kick_src_pitch_d = 16'd0;
							kick_width_d     = 16'd0;
							kick_height_d    = 16'd0;
							kick_color_d     = 128'd0;
							bpp_bytes_d      = 5'd0;
							base_mask_d      = 16'd0;
							cur_x_d          = 16'd0;
							cur_y_d          = 16'd0;
							row_dst_addr_d   = 32'd0;
							row_src_addr_d   = 32'd0;
							cur_dst_addr_d   = 32'd0;
							cur_src_addr_d   = 32'd0;
							rd_data_d        = 512'd0;
							wr_pixel_d       = 128'd0;
							wr_be_d          = 64'd0;
							is_last_x_d      = 1'b0;
							is_last_y_d      = 1'b0;
							pending_rsp_d    = 1'b0;
						end
					end
				end
			endcase
		end
	end

	/* ========================================================================
	 * Sequential Logic
	 * ======================================================================== */

	/* Data-only registers (no reset, matching XLS skid/pipe FFs) */
	always @(posedge clk) begin
		if (stage0_out_rdy) begin
			p0_ctrl_v_q          <= ctrl_v;
			p0_ctrl_core_rst_n_q <= ctrl_core_rst_n;
		end
		if (ctrl_skid_dat_en)    ctrl_skid_dat_q    <= ctrl_dat_q;
		if (ctrl_load_en)        ctrl_dat_q         <= _ctrl_r;
		if (kick_skid_dat_en)    kick_skid_dat_q    <= kick_dat_q;
		if (kick_load_en)        kick_dat_q         <= _kick_r;
		if (abort_skid_dat_en)   abort_skid_dat_q   <= abort_dat_q;
		if (abort_load_en)       abort_dat_q        <= _abort_r;
		if (amb_rsp_skid_dat_en) amb_rsp_skid_dat_q <= amb_rsp_dat_q;
		if (amb_rsp_load_en)     amb_rsp_dat_q      <= _amb_rsp_r;
		if (amb_req_skid_dat_en) amb_req_skid_dat_q <= amb_req_dat_q;
		if (amb_req_load_en)     amb_req_dat_q      <= amb_req_buf;
		if (status_skid_dat_en)  status_skid_dat_q  <= status_dat_q;
		if (status_load_en)      status_dat_q       <= status_buf;
	end

	/* Control, valid, and FSM state registers */
	always @(posedge clk) begin
		if (!rst_n) begin
			p1_inputs_vld_q        <= 1'b0;
			ctrl_not_latched_q     <= 1'b1;
			abort_not_latched_q    <= 1'b1;
			amb_rsp_not_latched_q  <= 1'b1;
			kick_not_latched_q     <= 1'b1;

			ctrl_vld_q             <= 1'b0;
			ctrl_skid_vld_q        <= 1'b0;
			kick_vld_q             <= 1'b0;
			kick_skid_vld_q        <= 1'b0;
			abort_vld_q            <= 1'b0;
			abort_skid_vld_q       <= 1'b0;
			amb_rsp_vld_q          <= 1'b0;
			amb_rsp_skid_vld_q     <= 1'b0;

			amb_req_vld_q          <= 1'b0;
			amb_req_skid_vld_q     <= 1'b0;
			amb_req_already_done_q <= 1'b0;
			status_vld_q           <= 1'b0;
			status_skid_vld_q      <= 1'b0;
			status_already_done_q  <= 1'b0;

			fsm_q                  <= ST_IDLE;
			kick_op_q              <= 3'd0;
			kick_dst_pitch_q       <= 16'd0;
			kick_src_pitch_q       <= 16'd0;
			kick_width_q           <= 16'd0;
			kick_height_q          <= 16'd0;
			kick_color_q           <= 128'd0;
			bpp_bytes_q            <= 5'd0;
			base_mask_q            <= 16'd0;
			cur_x_q                <= 16'd0;
			cur_y_q                <= 16'd0;
			row_dst_addr_q         <= 32'd0;
			row_src_addr_q         <= 32'd0;
			cur_dst_addr_q         <= 32'd0;
			cur_src_addr_q         <= 32'd0;
			rd_data_q              <= 512'd0;
			wr_pixel_q             <= 128'd0;
			wr_be_q                <= 64'd0;
			is_last_x_q            <= 1'b0;
			is_last_y_q            <= 1'b0;
			pending_rsp_q          <= 1'b0;
		end else begin
			if (stage0_out_rdy | p1_stage_done) p1_inputs_vld_q <= stage0_out_rdy;
			if (ctrl_not_latch_en)    ctrl_not_latched_q    <= stage0_out_rdy;
			if (abort_not_latch_en)   abort_not_latched_q   <= p1_stage_done;
			if (amb_rsp_not_latch_en) amb_rsp_not_latched_q <= p1_stage_done;
			if (kick_not_latch_en)    kick_not_latched_q    <= p1_stage_done;

			if (ctrl_flop_rdy)       ctrl_vld_q         <= _ctrl_r_vld;
			if (ctrl_skid_vld_en)    ctrl_skid_vld_q    <= ctrl_from_skid;
			if (kick_flop_rdy)       kick_vld_q         <= _kick_r_vld;
			if (kick_skid_vld_en)    kick_skid_vld_q    <= kick_from_skid;
			if (abort_flop_rdy)      abort_vld_q        <= _abort_r_vld;
			if (abort_skid_vld_en)   abort_skid_vld_q   <= abort_from_skid;
			if (amb_rsp_flop_rdy)    amb_rsp_vld_q      <= _amb_rsp_r_vld;
			if (amb_rsp_skid_vld_en) amb_rsp_skid_vld_q <= amb_rsp_from_skid;

			if (amb_req_flop_rdy)        amb_req_vld_q          <= amb_req_vld_buf;
			if (amb_req_skid_vld_en)     amb_req_skid_vld_q     <= amb_req_from_skid_rdy;
			if (amb_req_already_done_en) amb_req_already_done_q <= amb_req_already_done_d;
			if (status_flop_rdy)         status_vld_q           <= status_vld_buf;
			if (status_skid_vld_en)      status_skid_vld_q      <= status_from_skid_rdy;
			if (status_already_done_en)  status_already_done_q  <= status_already_done_d;

			if (p1_stage_done) begin
				fsm_q            <= fsm_d;
				kick_op_q        <= kick_op_d;
				kick_dst_pitch_q <= kick_dst_pitch_d;
				kick_src_pitch_q <= kick_src_pitch_d;
				kick_width_q     <= kick_width_d;
				kick_height_q    <= kick_height_d;
				kick_color_q     <= kick_color_d;
				bpp_bytes_q      <= bpp_bytes_d;
				base_mask_q      <= base_mask_d;
				cur_x_q          <= cur_x_d;
				cur_y_q          <= cur_y_d;
				row_dst_addr_q   <= row_dst_addr_d;
				row_src_addr_q   <= row_src_addr_d;
				cur_dst_addr_q   <= cur_dst_addr_d;
				cur_src_addr_q   <= cur_src_addr_d;
				rd_data_q        <= rd_data_d;
				wr_pixel_q       <= wr_pixel_d;
				wr_be_q          <= wr_be_d;
				is_last_x_q      <= is_last_x_d;
				is_last_y_q      <= is_last_y_d;
				pending_rsp_q    <= pending_rsp_d;
			end
		end
	end

	/* ========================================================================
	 * Output Assignments
	 * ======================================================================== */

	assign _ctrl_r_rdy    = ctrl_flop_rdy;
	assign _kick_r_rdy    = kick_flop_rdy;
	assign _abort_r_rdy   = abort_flop_rdy;
	assign _amb_rsp_r_rdy = amb_rsp_flop_rdy;

	assign _amb_req_s     = amb_req_skid_vld_q ? amb_req_skid_dat_q : amb_req_dat_q;
	assign _amb_req_s_vld = amb_req_vld_q | amb_req_skid_vld_q;

	assign _status_s      = status_skid_vld_q ? status_skid_dat_q : status_dat_q;
	assign _status_s_vld  = status_vld_q | status_skid_vld_q;

	wire unused_ok = &{
		1'b0,
		ctrl_dat[51:1],
		rsp_dat[522:514],
		rsp_dat[0],
		rd_shifted[511:128]
	};

endmodule

`default_nettype wire
