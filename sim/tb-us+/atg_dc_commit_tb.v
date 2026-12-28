/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_dc_commit_tb: Unit testbench for atg_dc_commit (both DC_LANES=1 and
 * DC_LANES=0 configurations).  Covers partial writes vs VSYNC, atomic
 * same-cycle switch, COMMIT vs VSYNC boundary timing, busy/BAD_WRITE,
 * IMMEDIATE, flip-record handshake across slow acks / CTRL.RESET / next
 * VSYNC, simultaneous primary+cursor wait, ENABLE=0 / mode_set / disp_reset,
 * board reset, taken-cycle timestamp/frame_count capture, and 1-word/cycle
 * continuous writes with same-cycle combinational readback.
 */

`timescale 1ns / 1ps
`default_nettype none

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

	/* Shared clock-domain stimulus for DUT (DC_LANES=1). */
	reg        rst_n = 1'b0;
	reg        core_rst_n = 1'b1;
	reg        w_en = 1'b0;
	reg [6:0]  w_idx = 7'd0;
	reg [31:0] w_data = 32'd0;
	reg        r_en = 1'b0;
	reg [6:0]  r_idx = 7'd0;
	wire [31:0] r_data;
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

	/* Second DUT with DC_LANES=0 (SoC configuration). */
	reg        nl_rst_n = 1'b0;
	reg        nl_core_rst_n = 1'b1;
	reg        nl_w_en = 1'b0;
	reg [6:0]  nl_w_idx = 7'd0;
	reg [31:0] nl_w_data = 32'd0;
	reg        nl_r_en = 1'b0;
	reg [6:0]  nl_r_idx = 7'd0;
	wire [31:0] nl_r_data;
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
	reg [31:0] v;
	reg [63:0] ts_cap;
	reg [31:0] fc_cap;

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

	/* Single-cycle write: drives inputs before posedge, returns after posedge. */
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
			enable = val;
			w_en = 1'b0;
			vsync = 1'b0;
			mode_set = 1'b0;
			disp_reset = 1'b0;
			pri_rec_ack = 1'b0;
			cur_rec_ack = 1'b0;
			@(posedge clk);
			#1;
		end
	endtask

	task set_core_rst;
		input val;
		begin
			@(negedge clk);
			core_rst_n = val;
			w_en = 1'b0;
			vsync = 1'b0;
			mode_set = 1'b0;
			disp_reset = 1'b0;
			pri_rec_ack = 1'b0;
			cur_rec_ack = 1'b0;
			@(posedge clk);
			#1;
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

	/* Write full primary + lane staging set back-to-back (1 word/cycle). */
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

	/* DC_LANES=0 helpers. */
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
			nl_r_en  = 1'b0;
			#1;
		end
	endtask

	initial begin
		/* Release dut0 reset too so it runs cleanly. */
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
		/* r_en == 0 must return 0 even with mapped r_idx */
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
		/* Preload initial active state while enable=0 (immediate). */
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

		/* Turn scanout ON. */
		set_enable(1'b1);

		/* Write Primary+Lane prefixes k=1..16 and pulse VSYNC after each prefix. */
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

		/* Write Cursor prefixes k=1..8 and pulse VSYNC after each prefix. */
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

		/* Now commit BOTH Primary+Lane and Cursor, verify nothing changed before VSYNC,
		 * then pulse VSYNC once and check EVERY SINGLE register switches in THAT exact cycle. */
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
		/* ALL active primary + lane + cursor outputs must have new values right now. */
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

		/* Next cycle: both record requests assert with exact taken-cycle ts & fc. */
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

		/* Ack both records and confirm busy clears cleanly. */
		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b1);
		chk(busy === 2'b00 && pri_rec_valid === 1'b0 && cur_rec_valid === 1'b0, "atomic.ack_done");
		if (errors == e0)
			$display("PASS atg_dc_commit.partial_atomic");

		/* ============================================================
		 * 3. COMMIT vs VSYNC boundary: 1 cycle before, same cycle, 1 cycle after
		 * ============================================================ */
		e0 = errors;
		/* 3a: COMMIT 1 cycle before VSYNC -> taken on that VSYNC. */
		wr1(dut.REG_PRI_BASE_LO, 32'h1111_0040);
		wr1(dut.REG_PRI_COOKIE,  32'h0000_0101);
		wr1(dut.REG_PRI_COMMIT,  P_PRIMARY);
		chk(pending[0] === 1'b1 && taken[0] === 1'b0, "vsync_rel.1before_pend");
		pulse_vsync;
		chk(taken[0] === 1'b1 && taken_cancel[0] === 1'b0, "vsync_rel.1before_taken");
		chk32(active_pri_base[31:0], 32'h1111_0040, "vsync_rel.1before_base");

		/* 3b: COMMIT on SAME cycle as VSYNC -> NOT taken on that VSYNC, taken on NEXT. */
		wr1(dut.REG_PRI_BASE_LO, 32'h2222_0040);
		wr1(dut.REG_PRI_COOKIE,  32'h0000_0102);
		step_cycle(1'b1, dut.REG_PRI_COMMIT, P_PRIMARY, 1'b1, 1'b0, 1'b0, 1'b0, 1'b0);
		chk(taken[0] === 1'b0 && pending[0] === 1'b1 && busy[0] === 1'b1, "vsync_rel.same_not_taken");
		chk32(active_pri_base[31:0], 32'h1111_0040, "vsync_rel.same_base_kept");
		pulse_vsync;
		chk(taken[0] === 1'b1 && pending[0] === 1'b0, "vsync_rel.same_next_taken");
		chk32(active_pri_base[31:0], 32'h2222_0040, "vsync_rel.same_next_base");

		/* 3c: COMMIT 1 cycle AFTER VSYNC -> pending, taken on NEXT VSYNC. */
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

		/* Attempt writes to primary & lane while pri_busy == 1. */
		wr1(dut.REG_PRI_BASE_LO, 32'hDEAD_0040);
		chk(bad_write === 1'b1, "busy_wr.pri_bad");
		/* Clear BAD_WRITE via W1C; check visibility 2 cycles later. */
		wr1(dut.REG_STATUS, 32'h0000_0040);
		idle1;
		expect_rd(dut.REG_STATUS, {17'd0, 1'b0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b1, 1'b1, 1'b0,
			1'b0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b0, 1'b1}, "busy_wr.w1c_2cyc");

		/* Lane write while pri_busy == 1 -> BAD_WRITE. */
		wr1(dut.REG_LANE_Y_BASE_LO, 32'hBAD0_0001);
		chk(bad_write === 1'b1, "busy_wr.lane_bad");
		wr1(dut.REG_STATUS, 32'h0000_0040);

		/* Unmapped write while busy -> NO BAD_WRITE. */
		wr1(7'h20, 32'h1234_5678);
		wr1(7'h7E, 32'h1234_5678);
		chk(bad_write === 1'b0, "busy_wr.unmapped_ok");

		/* Cursor write while ONLY primary is busy -> ALLOWED, NO BAD_WRITE. */
		wr1(dut.REG_CUR_POS, {16'd77, 16'd88});
		wr1(dut.REG_CUR_CTRL, 32'd1);
		chk(bad_write === 1'b0, "busy_wr.cur_independent");

		/* Take primary at VSYNC -> enters pri_rec_arm, then pri_rec_valid. */
		pulse_vsync;
		chk32(active_pri_base[31:0], 32'h4444_0040, "busy_wr.orig_val_kept");
		/* Write during pri_rec_arm (taken cycle) -> BAD_WRITE! */
		wr1(dut.REG_PRI_COMMIT, P_PRIMARY | P_IMM);
		chk(bad_write === 1'b1 && pri_rec_valid === 1'b1, "busy_wr.rec_arm_bad");
		wr1(dut.REG_STATUS, 32'h0000_0040);
		/* Write IMMEDIATE during pri_rec_valid -> BAD_WRITE, record intact! */
		wr1(dut.REG_PRI_BASE_LO, 32'h9999_0040);
		wr1(dut.REG_PRI_COMMIT, P_PRIMARY | P_IMM);
		chk(bad_write === 1'b1, "busy_wr.imm_during_rec_bad");
		chk32(active_pri_base[31:0], 32'h4444_0040, "busy_wr.active_intact");
		chk32({1'b0, pri_rec_cookie}, 32'h0000_0201, "busy_wr.rec_cookie_intact");
		chk32(pri_rec_pa[31:0], 32'h5555_0008, "busy_wr.rec_pa_intact");
		wr1(dut.REG_STATUS, 32'h0000_0040);

		/* Ack primary record; test invalid COMMIT encodings. */
		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b0);
		chk(busy === 2'b00, "busy_wr.pri_free");
		wr1(dut.REG_PRI_COMMIT, 32'd0); /* 0 planes */
		chk(bad_write === 1'b1, "busy_wr.bad_0planes");
		wr1(dut.REG_STATUS, 32'h0000_0040);
		wr1(dut.REG_PRI_COMMIT, P_PRIMARY | P_REC_IRQ); /* IRQ without REC_EN */
		chk(bad_write === 1'b1, "busy_wr.bad_irq_no_en");
		wr1(dut.REG_STATUS, 32'h0000_0040);
		wr1(dut.REG_PRI_COMMIT, P_PRIMARY | P_UNDERLAY | P_IMM); /* 0x58 + IMM */
		chk(bad_write === 1'b1, "busy_wr.bad_underlay_imm");
		wr1(dut.REG_STATUS, 32'h0000_0040);
		wr1(dut.REG_CUR_COMMIT, C_POS | C_REC_EN); /* 0x54 + REC_EN */
		chk(bad_write === 1'b1, "busy_wr.bad_cur_pos_rec");
		wr1(dut.REG_STATUS, 32'h0000_0040);
		if (errors == e0)
			$display("PASS atg_dc_commit.busy_bad_write");

		/* ============================================================
		 * 5. IMMEDIATE: mid-frame, same cycle as VSYNC, and 0x51 clearing alpha
		 * ============================================================ */
		e0 = errors;
		/* Set alpha=1 and lane active first via 0x58. */
		wr1(dut.REG_PRI_FMT, 32'h0000_0111); /* alpha=1 */
		wr1(dut.REG_PRI_COMMIT, P_PRIMARY | P_UNDERLAY | P_UNDERLAY_EN);
		pulse_vsync;
		chk(active_pri_alpha === 1'b1 && active_lane_en === 1'b1, "imm.setup_alpha_lane");

		/* 5a: Mid-frame IMMEDIATE 0x51 (clears alpha=0, preserves lane!). */
		wr1(dut.REG_PRI_BASE_LO, 32'h6100_0040);
		wr1(dut.REG_PRI_FMT,     32'h0000_0011); /* alpha=0 */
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

		/* 5b: IMMEDIATE on SAME cycle as VSYNC (takes once, no double-trigger). */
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

		/* Assert CTRL.RESET (core_rst_n = 0) BEFORE VSYNC! */
		set_core_rst(1'b0);
		chk(busy[0] === 1'b1 && pending[0] === 1'b1, "ctrl_rst.pend_survives");
		/* Spurious write during CTRL.RESET must be masked (no BAD_WRITE). */
		wr1(dut.REG_PRI_BASE_LO, 32'hBAD1_0040);
		chk(bad_write === 1'b0, "ctrl_rst.wr_masked");

		/* VSYNC arrives DURING CTRL.RESET -> must switch active & raise record! */
		pulse_vsync;
		ts_cap = timestamp;
		fc_cap = frame_count;
		chk(taken[0] === 1'b1 && taken_cancel[0] === 1'b0, "ctrl_rst.vsync_takes");
		chk32(active_pri_base[31:0], 32'h7100_0040, "ctrl_rst.active_switched");
		idle1;
		chk(pri_rec_valid === 1'b1, "ctrl_rst.rec_raised_in_rst");
		/* Spurious rec_ack during CTRL.RESET must be masked! */
		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b1);
		chk(pri_rec_valid === 1'b1, "ctrl_rst.ack_masked");
		/* Cross multiple VSYNCs while rec_valid is held. */
		repeat (3) pulse_vsync;
		chk(pri_rec_valid === 1'b1, "ctrl_rst.rec_survives_vsyncs");
		chk64(pri_rec_ts, ts_cap, "ctrl_rst.ts_frozen");
		chk32(pri_rec_fc, fc_cap, "ctrl_rst.fc_frozen");
		chk32({1'b0, pri_rec_cookie}, 32'h0000_0401, "ctrl_rst.cookie_frozen");
		chk64(pri_rec_pa, 64'h0000_0007_7100_0010, "ctrl_rst.pa_frozen");

		/* Release CTRL.RESET, simulate delayed writer (HALTED/FAULTED) then ack once. */
		set_core_rst(1'b1);
		repeat (10) idle1;
		pulse_vsync;
		chk(pri_rec_valid === 1'b1 && busy[0] === 1'b1, "ctrl_rst.rec_reissued");
		chk64(pri_rec_ts, ts_cap, "ctrl_rst.ts_after_rst");
		chk32(pri_rec_fc, fc_cap, "ctrl_rst.fc_after_rst");
		expect_rd(dut.REG_LAST_COOKIE_PRI, 32'h0000_0401, "ctrl_rst.lcookie_survives");
		/* Single ack ends request permanently (must not re-trigger). */
		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b0);
		chk(pri_rec_valid === 1'b0 && busy[0] === 1'b0, "ctrl_rst.ack_clears_once");
		repeat (5) begin
			pulse_vsync;
			chk(pri_rec_valid === 1'b0, "ctrl_rst.no_second_rec");
		end
		if (errors == e0)
			$display("PASS atg_dc_commit.record_ctrl_reset");

		/* ============================================================
		 * 7. Simultaneous primary & cursor (cross-states: vsync + rec wait)
		 * ============================================================ */
		e0 = errors;
		/* Put primary into record wait via IMMEDIATE, cursor into VSYNC wait. */
		wr1(dut.REG_PRI_BASE_LO,   32'h8100_0040);
		wr1(dut.REG_PRI_COOKIE,    32'h0000_0501);
		wr1(dut.REG_PRI_REC_PA_LO, 32'h8100_0018);
		wr1(dut.REG_PRI_COMMIT,    P_PRIMARY | P_IMM | P_REC_EN);
		wr1(dut.REG_CUR_BASE_LO,   32'h8200_0400);
		wr1(dut.REG_CUR_COOKIE,    32'h0000_0502);
		wr1(dut.REG_CUR_REC_PA_LO, 32'h8200_0020);
		wr1(dut.REG_CUR_COMMIT,    C_IMG | C_REC_EN | C_REC_IRQ);
		chk(pri_rec_valid === 1'b1 && pending === 2'b10 && busy === 2'b11, "simul.pri_rec_cur_vsync");
		/* VSYNC takes cursor while primary remains in record wait. */
		pulse_vsync;
		ts_cap = timestamp;
		fc_cap = frame_count;
		chk(taken === 2'b10 && pri_rec_valid === 1'b1, "simul.cur_taken_pri_still_rec");
		idle1;
		chk(pri_rec_valid === 1'b1 && cur_rec_valid === 1'b1, "simul.both_rec");
		chk64(cur_rec_ts, ts_cap, "simul.cur_ts");
		/* Ack primary only; queue new primary while cursor still waits for record. */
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
		 *    auto-cancel (no primary), explicit cancel
		 * ============================================================ */
		e0 = errors;
		/* Ensure lane is active. */
		wr1(dut.REG_PRI_COMMIT, P_UNDERLAY | P_UNDERLAY_EN | P_OVER_PRI);
		pulse_vsync;
		chk(active_lane_en === 1'b1 && active_lane_over_pri === 1'b1, "en0.lane_on");

		/* Queue both primary and cursor commits, then drop ENABLE 1->0. */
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

		/* Re-enable scanout: lane MUST remain disabled. */
		set_enable(1'b1);
		chk(active_lane_en === 1'b0, "en0.lane_stays_off");

		/* Re-enable lane, then pulse mode_set -> lane disabled, primary preserved. */
		wr1(dut.REG_PRI_COMMIT, P_UNDERLAY | P_UNDERLAY_EN | P_OVER_PRI);
		pulse_vsync;
		chk(active_lane_en === 1'b1, "modeset.lane_on");
		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b1, 1'b0, 1'b0, 1'b0);
		chk(active_lane_en === 1'b0 && active_lane_over_pri === 1'b0 && active_has_image === 1'b1,
			"modeset.lane_off_pri_kept");

		/* Re-enable lane, queue pending primary, then 32-cycle disp_reset pulse. */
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
		/* Hold disp_reset for 31 more cycles: taken must stay 0, rec_valid must rise & hold. */
		for (m = 0; m < 31; m = m + 1) begin
			step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b1, 1'b0, 1'b0);
			chk(taken === 2'b00 && pri_rec_valid === 1'b1, "drst.hold_no_retake");
		end
		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b0);

		/* Auto-cancel: lane-only enable while active_has_image == 0. */
		wr1(dut.REG_PRI_COOKIE, 32'h0000_0604);
		wr1(dut.REG_PRI_COMMIT, P_UNDERLAY | P_UNDERLAY_EN | P_REC_EN);
		chk(taken === 2'b01 && taken_cancel === 2'b01 && active_lane_en === 1'b0, "autocancel.no_pri");
		expect_rd(dut.REG_LAST_COOKIE_PRI, 32'h8000_0604, "autocancel.lcookie");
		idle1;
		chk(pri_rec_valid === 1'b1 && pri_rec_cancel === 1'b1, "autocancel.rec");
		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b1, 1'b0);

		/* Explicit CANCEL on cursor. */
		wr1(dut.REG_CUR_COOKIE, 32'h0000_0605);
		wr1(dut.REG_CUR_COMMIT, C_CANCEL | C_REC_EN);
		chk(taken === 2'b10 && taken_cancel === 2'b10 && active_has_cursor_image === 1'b0, "expcancel.cur");
		idle1;
		chk(cur_rec_valid === 1'b1 && cur_rec_cancel === 1'b1, "expcancel.cur_rec");
		step_cycle(1'b0, 7'd0, 32'd0, 1'b0, 1'b0, 1'b0, 1'b0, 1'b1);

		/* Mid-run board reset clears EVERYTHING including rec_valid, cookies, bad_write. */
		wr1(dut.REG_PRI_COMMIT, 32'd0); /* trigger bad_write */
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
		@(negedge clk); nl_enable = 1'b1; @(posedge clk); #1;
		/* Writes to lane registers ignored (no BAD_WRITE, reads 0). */
		nl_step(1'b1, dut0.REG_LANE_Y_BASE_LO, 32'h1234_5678, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_LANE_CFG, 32'hFFFF_FFFF, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		chk(nl_bad_write === 1'b0, "nolane.lane_wr_ignored");
		/* Commit with UNDERLAY bit -> BAD_WRITE! */
		nl_step(1'b1, dut0.REG_PRI_COMMIT, P_PRIMARY | P_UNDERLAY | P_UNDERLAY_EN,
			1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		chk(nl_bad_write === 1'b1 && nl_busy === 2'b00, "nolane.underlay_commit_bad");
		nl_step(1'b1, dut0.REG_STATUS, 32'h0000_0040, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		chk(nl_bad_write === 1'b0, "nolane.w1c");
		/* Normal primary-only 0x51 + cursor 0x51/0x54 work cleanly; alpha forced 0. */
		nl_step(1'b1, dut0.REG_PRI_BASE_LO,   32'hA100_0040, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_PRI_BASE_HI,   32'h0000_000A, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_PRI_STRIDE,    32'd2560,      1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_PRI_FMT,       32'h0001_0111, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_PRI_COOKIE,    32'h0000_0701, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_PRI_REC_PA_LO, 32'hA100_0008, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_PRI_COMMIT,    P_PRIMARY | P_REC_EN, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_CUR_POS,       {16'd12, 16'd34}, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
		nl_step(1'b1, dut0.REG_CUR_CTRL,      32'd1,         1'b0, 1'b0, 1'b0, 1'b0, 1'b0);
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

		if (errors == 0)
			$display("PASS atg_dc_commit");
		else
			$display("FAIL atg_dc_commit (%0d errors)", errors);
		$finish;
	end
endmodule
