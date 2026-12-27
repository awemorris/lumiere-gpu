/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_msaa_smp_tb: verifies multisampled texf sample-index modulo S
 * addressing (S=2, S=4), coordinate OOB on MSAA images, and LOD OOB on
 * non-MSAA images in atg_tu_addr.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_msaa_smp_tb;
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg st_we = 1'b0;
	reg [9:0] st_idx = 10'd0;
	reg [31:0] st_wdata = 32'd0;
	reg tx_valid = 1'b0;
	reg [7:0] tx_op = 8'd0;
	reg [5:0] tx_slot = 6'd0, tx_samp_slot = 6'd0;
	reg [3:0] tx_mask = 4'hF;
	reg [639:0] tx_coord = 640'd0;
	reg [15:0] tx_tag = 16'd0;
	wire tx_ready, ta_valid, ta_last, desc_busy, addr_busy;
	wire [511:0] ta_addr;
	wire [15:0] ta_bord;
	wire [127:0] ta_wts;
	wire [15:0] ta_tag;
	wire [3:0] ta_mask;
	wire [49:0] ta_ctl;
	wire [127:0] ta_value;

	atg_tu_addr #(
		.ENABLE_MSAA(1),
		.ENABLE_MIPMAP(1)
	) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.desc_busy(desc_busy), .addr_busy(addr_busy),
		.tx_valid(tx_valid), .tx_ready(tx_ready), .tx_op(tx_op),
		.tx_slot(tx_slot), .tx_samp_slot(tx_samp_slot), .tx_vs(1'b0),
		.tx_mask(tx_mask), .tx_coord(tx_coord), .tx_off(12'd0),
		.tx_tag(tx_tag), .tx_last(1'b1),
		.ta_valid(ta_valid), .ta_ready(1'b1),
		.ta_addr(ta_addr), .ta_base_hi(), .ta_addr_cy(), .ta_tbuf_hi(),
		.ta_bord(ta_bord), .ta_wts(ta_wts), .ta_tag(ta_tag),
		.ta_mask(ta_mask), .ta_ctl(ta_ctl), .ta_bcol_idx(),
		.ta_red_mode(), .ta_ycbcr_en(), .ta_ycbcr_idx(),
		.ta_value(ta_value), .ta_last(ta_last)
	);

	reg tx_hs = 1'b0;
	reg ta_hs = 1'b0;
	reg [511:0] ta_addr_r = 512'd0;
	reg [15:0] ta_bord_r = 16'd0;
	always @(posedge clk) begin
		tx_hs <= rst_n && tx_valid && tx_ready;
		ta_hs <= rst_n && ta_valid;
		if (rst_n && ta_valid) begin
			ta_addr_r <= ta_addr;
			ta_bord_r <= ta_bord;
		end
	end

	integer errs = 0;

	task wr_st(input [9:0] idx, input [31:0] val);
		begin
			while (desc_busy || addr_busy)
				@(negedge clk);
			st_we = 1'b1;
			st_idx = idx;
			st_wdata = val;
			@(negedge clk);
			st_we = 1'b0;
		end
	endtask

	task cfg_slot(input [31:0] base, input [15:0] w, input [15:0] h, input [3:0] nlev, input [3:0] smp_log2);
		begin
			wr_st(10'h090, base);
			wr_st(10'h091, {h, w});
			wr_st(10'h092, {16'd1, smp_log2, 4'd0, 4'd0, nlev});
			wr_st(10'h093, 32'd0);
			wr_st(10'h094, 32'd0);
			wr_st(10'h095, 32'd0);
			wr_st(10'h096, 32'h00000020);
			wr_st(10'h097, 32'd0);
			while (desc_busy || addr_busy)
				@(negedge clk);
		end
	endtask

	task run_texf(
		input [31:0] x0, input [31:0] y0, input [31:0] s0,
		input [31:0] x1, input [31:0] y1, input [31:0] s1,
		input [31:0] x2, input [31:0] y2, input [31:0] s2,
		input [31:0] x3, input [31:0] y3, input [31:0] s3
	);
		integer t;
		reg got;
		begin
			tx_coord = 640'd0;
			tx_coord[  0 +: 32] = x0; tx_coord[ 32 +: 32] = y0; tx_coord[ 64 +: 32] = s0;
			tx_coord[160 +: 32] = x1; tx_coord[192 +: 32] = y1; tx_coord[224 +: 32] = s1;
			tx_coord[320 +: 32] = x2; tx_coord[352 +: 32] = y2; tx_coord[384 +: 32] = s2;
			tx_coord[480 +: 32] = x3; tx_coord[512 +: 32] = y3; tx_coord[544 +: 32] = s3;
			tx_op = 8'h02;
			tx_slot = 6'd0;
			tx_samp_slot = 6'd0;
			tx_mask = 4'hF;
			tx_tag = tx_tag + 16'd1;
			tx_valid = 1'b1;
			@(negedge clk);
			t = 0;
			while (!tx_hs && t < 200) begin
				@(negedge clk);
				t = t + 1;
			end
			tx_valid = 1'b0;
			got = ta_hs;
			t = 0;
			while (!got && t < 200) begin
				@(negedge clk);
				t = t + 1;
				if (ta_hs) got = 1'b1;
			end
			if (!got) begin
				$display("FAIL atg_tu_msaa_smp: timeout waiting for ta_valid");
				errs = errs + 1;
			end
		end
	endtask

	task chk_lane(input integer gl, input exp_oob, input [31:0] exp_addr, input [8*24-1:0] label);
		reg got_oob;
		reg [31:0] got_addr;
		begin
			got_oob  = ta_bord_r[gl * 4];
			got_addr = ta_addr_r[gl * 128 +: 32];
			if (got_oob !== exp_oob || (!exp_oob && got_addr !== exp_addr)) begin
				$display("FAIL atg_tu_msaa_smp (%0s lane %0d): oob=%b (exp %b) addr=%08x (exp %08x)",
					label, gl, got_oob, exp_oob, got_addr, exp_addr);
				errs = errs + 1;
			end
		end
	endtask

	localparam [31:0] BASE = 32'h0010_0000;

	initial begin
		repeat (3) @(negedge clk);
		rst_n = 1'b1;
		repeat (2) @(negedge clk);

		/* 2x MSAA (S=2, w=8, h=4, row_bytes=8*2*4=64) */
		cfg_slot(BASE, 16'd8, 16'd4, 4'd1, 4'd1);
		run_texf(
			32'd1, 32'd2, 32'd0,
			32'd1, 32'd2, 32'd1,
			32'd1, 32'd2, 32'd2,
			32'd1, 32'd2, 32'hFFFF_FFFF
		);
		chk_lane(0, 1'b0, BASE + 32'd2 * 32'd64 + (32'd1 * 32'd2 + 32'd0) * 32'd4, "ms2_s0");
		chk_lane(1, 1'b0, BASE + 32'd2 * 32'd64 + (32'd1 * 32'd2 + 32'd1) * 32'd4, "ms2_s1");
		chk_lane(2, 1'b0, BASE + 32'd2 * 32'd64 + (32'd1 * 32'd2 + 32'd0) * 32'd4, "ms2_s2_mod2");
		chk_lane(3, 1'b0, BASE + 32'd2 * 32'd64 + (32'd1 * 32'd2 + 32'd1) * 32'd4, "ms2_sm1_mod2");

		run_texf(
			32'd3, 32'd1, 32'd16,
			32'd3, 32'd1, 32'd17,
			32'd8, 32'd1, 32'd0,
			32'd3, 32'd4, 32'd0
		);
		chk_lane(0, 1'b0, BASE + 32'd1 * 32'd64 + (32'd3 * 32'd2 + 32'd0) * 32'd4, "ms2_s16_mod2");
		chk_lane(1, 1'b0, BASE + 32'd1 * 32'd64 + (32'd3 * 32'd2 + 32'd1) * 32'd4, "ms2_s17_mod2");
		chk_lane(2, 1'b1, 32'd0, "ms2_x_oob");
		chk_lane(3, 1'b1, 32'd0, "ms2_y_oob");

		/* 4x MSAA (S=4, w=8, h=4, row_bytes=8*4*4=128) */
		cfg_slot(BASE, 16'd8, 16'd4, 4'd1, 4'd2);
		run_texf(
			32'd2, 32'd1, 32'd4,
			32'd2, 32'd1, 32'd5,
			32'd2, 32'd1, 32'hFFFF_FFFF,
			32'd2, 32'd1, 32'd18
		);
		chk_lane(0, 1'b0, BASE + 32'd1 * 32'd128 + (32'd2 * 32'd4 + 32'd0) * 32'd4, "ms4_s4_mod4");
		chk_lane(1, 1'b0, BASE + 32'd1 * 32'd128 + (32'd2 * 32'd4 + 32'd1) * 32'd4, "ms4_s5_mod4");
		chk_lane(2, 1'b0, BASE + 32'd1 * 32'd128 + (32'd2 * 32'd4 + 32'd3) * 32'd4, "ms4_sm1_mod4");
		chk_lane(3, 1'b0, BASE + 32'd1 * 32'd128 + (32'd2 * 32'd4 + 32'd2) * 32'd4, "ms4_s18_mod4");

		/* Non-MSAA (S=1, nlev=2): OOB lod must still set oob=1 */
		cfg_slot(BASE, 16'd8, 16'd4, 4'd2, 4'd0);
		run_texf(
			32'd1, 32'd1, 32'd0,
			32'd1, 32'd1, 32'd1,
			32'd1, 32'd1, 32'd2,
			32'd1, 32'd1, 32'hFFFF_FFFF
		);
		chk_lane(0, 1'b0, BASE + 32'd1 * 32'd32 + 32'd1 * 32'd4, "noms_lod0");
		chk_lane(1, 1'b0, BASE + 32'd128 + 32'd1 * 32'd16 + 32'd1 * 32'd4, "noms_lod1");
		chk_lane(2, 1'b1, 32'd0, "noms_lod2_oob");
		chk_lane(3, 1'b1, 32'd0, "noms_lodm1_oob");

		if (errs == 0)
			$display("PASS atg_tu_msaa_smp");
		else
			$display("FAIL atg_tu_msaa_smp: %0d errors", errs);
		$finish;
	end
endmodule

`default_nettype wire
