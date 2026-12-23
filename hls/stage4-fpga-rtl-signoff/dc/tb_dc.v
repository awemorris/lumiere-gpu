/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * tb_dc: Self-checking Verilog-2005 testbench for atg_dc.
 *   - Exercises Class E valid/ready handshakes with randomized backpressure
 *   - Covers dc.x unit tests: 16-pixel extraction, zero-startup-bubble scanout,
 *     watermarks (urgent/panic), stale pre-disable AmbRsp drop, AMB error -> black line,
 *     and disable FIFO clear pulse + clean restart.
 */

`timescale 1ns / 1ps
`default_nettype none

module tb_dc;

	reg         clk;
	reg         rst_n;

	/* DcConfig channel */
	reg         cfg_valid;
	wire        cfg_ready;
	reg         cfg_enable;
	reg  [39:0] cfg_fb_base;
	reg  [15:0] cfg_pitch_bytes;

	/* DcPixelOut channel */
	wire        px_valid;
	reg         px_ready;
	wire [23:0] px_rgb;
	wire        px_de;
	wire        px_hs;
	wire        px_vs;
	wire [29:0] px_tmds;
	wire        dc_urgent;
	wire        dc_panic;

	/* Lumiere 64B AMB Client Port */
	wire        amb_req_valid;
	reg         amb_req_ready;
	wire        amb_req_write;
	wire [33:0] amb_req_line;
	wire [63:0] amb_req_be;
	wire [511:0] amb_req_wdata;
	wire [7:0]  amb_req_tag;
	wire        amb_req_nocache;
	reg         amb_rsp_valid;
	reg         amb_rsp_write;
	reg  [7:0]  amb_rsp_tag;
	reg  [511:0] amb_rsp_rdata;
	reg         amb_rsp_error;
	reg         amb_rsp_nocache;

	atg_dc dut (
		.clk             (clk),
		.rst_n           (rst_n),
		.cfg_valid       (cfg_valid),
		.cfg_ready       (cfg_ready),
		.cfg_enable      (cfg_enable),
		.cfg_fb_base     (cfg_fb_base),
		.cfg_pitch_bytes (cfg_pitch_bytes),
		.px_valid        (px_valid),
		.px_ready        (px_ready),
		.px_rgb          (px_rgb),
		.px_de           (px_de),
		.px_hs           (px_hs),
		.px_vs           (px_vs),
		.px_tmds         (px_tmds),
		.dc_urgent       (dc_urgent),
		.dc_panic        (dc_panic),
		.amb_req_valid   (amb_req_valid),
		.amb_req_ready   (amb_req_ready),
		.amb_req_write   (amb_req_write),
		.amb_req_line    (amb_req_line),
		.amb_req_be      (amb_req_be),
		.amb_req_wdata   (amb_req_wdata),
		.amb_req_tag     (amb_req_tag),
		.amb_req_nocache (amb_req_nocache),
		.amb_rsp_valid   (amb_rsp_valid),
		.amb_rsp_write   (amb_rsp_write),
		.amb_rsp_tag     (amb_rsp_tag),
		.amb_rsp_rdata   (amb_rsp_rdata),
		.amb_rsp_error   (amb_rsp_error),
		.amb_rsp_nocache (amb_rsp_nocache)
	);

	/* 100 MHz clock */
	initial clk = 1'b0;
	always #5 clk = ~clk;

	integer err_cnt;
	integer cyc_cnt;
	reg [31:0] lfsr;
	reg        rand_bp_en;
	reg        hold_amb_req;

	/* Watchdog */
	always @(posedge clk) begin
		if (!rst_n) begin
			cyc_cnt <= 0;
		end else begin
			cyc_cnt <= cyc_cnt + 1;
			if (cyc_cnt > 15000) begin
				$display("FAIL: watchdog timeout at cycle %0d", cyc_cnt);
				$finish;
			end
		end
	end

	/* Synchronous randomized Class E backpressure */
	always @(posedge clk) begin
		if (!rst_n) begin
			lfsr          <= 32'hCAFE_BABE;
			amb_req_ready <= 1'b1;
			px_ready      <= 1'b1;
		end else begin
			lfsr <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
			if (hold_amb_req) begin
				amb_req_ready <= 1'b0;
				px_ready      <= 1'b1;
			end else if (rand_bp_en) begin
				amb_req_ready <= lfsr[0] | lfsr[3];
				px_ready      <= lfsr[1] | lfsr[4];
			end else begin
				amb_req_ready <= 1'b1;
				px_ready      <= 1'b1;
			end
		end
	end

	task send_cfg;
		input        en;
		input [39:0] base;
		input [15:0] pitch;
		begin
			cfg_valid       <= 1'b1;
			cfg_enable      <= en;
			cfg_fb_base     <= base;
			cfg_pitch_bytes <= pitch;
			@(posedge clk);
			while (!cfg_ready) begin
				@(posedge clk);
			end
			cfg_valid <= 1'b0;
		end
	endtask

	task wait_amb_req;
		output [33:0] line_out;
		output [7:0]  tag_out;
		begin
			@(posedge clk);
			while (!(amb_req_valid && amb_req_ready)) begin
				@(posedge clk);
			end
			if (amb_req_write !== 1'b0) begin
				$display("FAIL: expected read request, got write=1");
				err_cnt = err_cnt + 1;
			end
			if (amb_req_nocache !== 1'b1) begin
				$display("FAIL: expected nocache=1");
				err_cnt = err_cnt + 1;
			end
			line_out = amb_req_line;
			tag_out  = amb_req_tag;
		end
	endtask

	task send_amb_rsp;
		input [7:0]   tag_in;
		input [511:0] rdata_in;
		input         err_in;
		begin
			amb_rsp_valid   <= 1'b1;
			amb_rsp_write   <= 1'b0;
			amb_rsp_tag     <= tag_in;
			amb_rsp_rdata   <= rdata_in;
			amb_rsp_error   <= err_in;
			amb_rsp_nocache <= 1'b1;
			@(posedge clk);
			amb_rsp_valid   <= 1'b0;
		end
	endtask

	task wait_px;
		output [23:0] rgb_out;
		output        de_out;
		output        hs_out;
		output        vs_out;
		output        urgent_out;
		output        panic_out;
		begin
			@(posedge clk);
			while (!(px_valid && px_ready)) begin
				@(posedge clk);
			end
			rgb_out    = px_rgb;
			de_out     = px_de;
			hs_out     = px_hs;
			vs_out     = px_vs;
			urgent_out = dc_urgent;
			panic_out  = dc_panic;
			if (px_tmds !== {6'd0, px_rgb}) begin
				$display("FAIL: px_tmds mismatch: got %h exp %h", px_tmds, {6'd0, px_rgb});
				err_cnt = err_cnt + 1;
			end
		end
	endtask

	function [511:0] make_line;
		input [7:0] base_val;
		integer k;
		reg [511:0] tmp;
		begin
			tmp = 512'd0;
			for (k = 0; k < 16; k = k + 1) begin
				tmp[k*32 +: 32] = {8'h00, base_val, k[7:0], (base_val ^ k[7:0])};
			end
			make_line = tmp;
		end
	endfunction

	reg [33:0] req_line;
	reg [7:0]  req_tag;
	reg [511:0] line0, line1, line_new;
	reg [23:0] got_rgb, exp_rgb;
	reg        got_de, got_hs, got_vs, got_urg, got_pan;
	reg        saw_clear;
	reg        saw_panic_deassert;
	reg        saw_urgent_deassert;
	reg        auto_amb_en;
	integer    auto_amb_cnt;
	integer    i, j;

	/* Optional 1-cycle AMB responder for bulk FIFO fill (Test 3) */
	always @(posedge clk) begin
		if (!rst_n) begin
			auto_amb_cnt <= 0;
		end else if (auto_amb_en) begin
			if (amb_req_valid && amb_req_ready) begin
				amb_rsp_valid   <= 1'b1;
				amb_rsp_write   <= 1'b0;
				amb_rsp_tag     <= amb_req_tag;
				amb_rsp_rdata   <= make_line(auto_amb_cnt[7:0]);
				amb_rsp_error   <= 1'b0;
				amb_rsp_nocache <= 1'b1;
				auto_amb_cnt    <= auto_amb_cnt + 1;
			end else begin
				amb_rsp_valid <= 1'b0;
			end
		end
	end

	initial begin
		err_cnt         = 0;
		rst_n           = 1'b0;
		rand_bp_en      = 1'b0;
		hold_amb_req    = 1'b0;
		auto_amb_en     = 1'b0;
		cfg_valid       = 1'b0;
		cfg_enable      = 1'b0;
		cfg_fb_base     = 40'd0;
		cfg_pitch_bytes = 16'd0;
		amb_rsp_valid   = 1'b0;
		amb_rsp_write   = 1'b0;
		amb_rsp_tag     = 8'd0;
		amb_rsp_rdata   = 512'd0;
		amb_rsp_error   = 1'b0;
		amb_rsp_nocache = 1'b0;

		repeat (5) @(posedge clk);
		rst_n <= 1'b1;
		repeat (3) @(posedge clk);

		/* ----------------------------------------------------------------
		 * Test 1: Reset & disabled idle state
		 * ---------------------------------------------------------------- */
		if (px_valid !== 1'b0 || amb_req_valid !== 1'b0 ||
		    dc_urgent !== 1'b0 || dc_panic !== 1'b0) begin
			$display("FAIL: Test 1 non-zero outputs while disabled");
			err_cnt = err_cnt + 1;
		end

		/* ----------------------------------------------------------------
		 * Test 2: 16-pixel extraction, zero-startup-bubble, watermarks
		 * ---------------------------------------------------------------- */
		$display("Test 2: 16-pixel extraction & zero-startup-bubble scanout...");
		rand_bp_en <= 1'b1;
		send_cfg(1'b1, 40'h00_8000_0000, 16'd2624);

		wait_amb_req(req_line, req_tag);
		if (req_line !== 34'h00_2000_000) begin
			$display("FAIL: Test 2 line0 addr got %h exp 002000000", req_line);
			err_cnt = err_cnt + 1;
		end

		line0 = make_line(8'hA0);
		line1 = make_line(8'hB0);
		send_amb_rsp(req_tag, line0, 1'b0);

		/* Service second AMB request in parallel while scanning out line0 */
		wait_amb_req(req_line, req_tag);
		if (req_line !== 34'h00_2000_001) begin
			$display("FAIL: Test 2 line1 addr got %h exp 002000001", req_line);
			err_cnt = err_cnt + 1;
		end
		send_amb_rsp(req_tag, line1, 1'b0);

		/* Verify all 16 pixels of line0 with randomized backpressure */
		for (i = 0; i < 16; i = i + 1) begin
			wait_px(got_rgb, got_de, got_hs, got_vs, got_urg, got_pan);
			exp_rgb = {8'hA0, i[7:0], (8'hA0 ^ i[7:0])};
			if (got_rgb !== exp_rgb || got_de !== 1'b1 ||
			    got_hs !== 1'b1 || got_vs !== 1'b1) begin
				$display("FAIL: Test 2 px[%0d] rgb=%h (exp %h) de=%b hs=%b vs=%b",
				         i, got_rgb, exp_rgb, got_de, got_hs, got_vs);
				err_cnt = err_cnt + 1;
			end
			if (i == 0 && (got_urg !== 1'b1 || got_pan !== 1'b1)) begin
				$display("FAIL: Test 2 expected urgent=1 panic=1 at startup");
				err_cnt = err_cnt + 1;
			end
		end

		/* Verify pixel 0 of line1 follows seamlessly (zero bubble) */
		wait_px(got_rgb, got_de, got_hs, got_vs, got_urg, got_pan);
		exp_rgb = {8'hB0, 8'h00, 8'hB0};
		if (got_rgb !== exp_rgb) begin
			$display("FAIL: Test 2 line1 px[0] got %h exp %h", got_rgb, exp_rgb);
			err_cnt = err_cnt + 1;
		end

		/* ----------------------------------------------------------------
		 * Test 3: Watermark transitions (panic < 409, urgent < 819)
		 * ---------------------------------------------------------------- */
		$display("Test 3: Watermark transitions (fill FIFO > 820 lines)...");
		rand_bp_en          <= 1'b0;
		saw_panic_deassert  = 1'b0;
		saw_urgent_deassert = 1'b0;

		/* Unblock any AMB request that fired during Test 2 scanout */
		if (dut.u_core.waiting_rsp_q) begin
			send_amb_rsp(8'd0, make_line(8'hC0), 1'b0);
		end

		/* Enable auto AMB responder so FIFO fills faster than scanout consumes */
		auto_amb_en <= 1'b1;
		while (auto_amb_cnt < 950) begin
			@(posedge clk);
			if (px_valid && dc_panic === 1'b0)  saw_panic_deassert  = 1'b1;
			if (px_valid && dc_urgent === 1'b0) saw_urgent_deassert = 1'b1;
		end
		auto_amb_en <= 1'b0;
		@(posedge clk);
		amb_rsp_valid <= 1'b0;
		repeat (10) begin
			@(posedge clk);
			if (px_valid && dc_panic === 1'b0)  saw_panic_deassert  = 1'b1;
			if (px_valid && dc_urgent === 1'b0) saw_urgent_deassert = 1'b1;
		end

		if (!saw_panic_deassert || !saw_urgent_deassert) begin
			$display("FAIL: Test 3 watermarks did not deassert (panic=%b urgent=%b)",
			         saw_panic_deassert, saw_urgent_deassert);
			err_cnt = err_cnt + 1;
		end

		/* ----------------------------------------------------------------
		 * Test 4: Disable clear pulse (DcFifoReq.clear)
		 * ---------------------------------------------------------------- */
		$display("Test 4: Disable clear pulse & FIFO pointer reset...");
		saw_clear = 1'b0;
		cfg_valid       <= 1'b1;
		cfg_enable      <= 1'b0;
		cfg_fb_base     <= 40'h00_8000_0000;
		cfg_pitch_bytes <= 16'd2624;
		@(posedge clk);
		while (!cfg_ready) begin
			if (dut.fifo_req_vld && dut.fifo_req_dat[512]) saw_clear = 1'b1;
			@(posedge clk);
		end
		cfg_valid <= 1'b0;
		for (j = 0; j < 10; j = j + 1) begin
			if (dut.fifo_req_vld && dut.fifo_req_dat[512]) saw_clear = 1'b1;
			@(posedge clk);
		end
		if (!saw_clear) begin
			$display("FAIL: Test 4 expected DcFifoReq.clear pulse on disable");
			err_cnt = err_cnt + 1;
		end
		if (dut.fifo_wr_ptr_q !== 11'd0 || dut.fifo_rd_ptr_q !== 11'd0) begin
			$display("FAIL: Test 4 FIFO pointers not reset: wr=%0d rd=%0d",
			         dut.fifo_wr_ptr_q, dut.fifo_rd_ptr_q);
			err_cnt = err_cnt + 1;
		end

		/* Drain any in-flight AMB transaction from Test 3 while disabled */
		repeat (4) @(posedge clk);
		while (dut.u_amb_wrap.inflight_cnt > 0 || dut.u_core.waiting_rsp_q) begin
			send_amb_rsp(8'd0, 512'd0, 1'b0);
			repeat (4) @(posedge clk);
		end

		/* ----------------------------------------------------------------
		 * Test 5: Stale pre-disable AmbRsp drop & AMB error -> black line
		 * ---------------------------------------------------------------- */
		$display("Test 5: Stale pre-disable AmbRsp drop & AMB error -> black line...");
		rand_bp_en <= 1'b0;
		send_cfg(1'b1, 40'h00_9000_0000, 16'd2560);

		/* Capture request before disable */
		wait_amb_req(req_line, req_tag);
		if (req_line !== 34'h00_2400_000) begin
			$display("FAIL: Test 5 new fb_base line got %h exp 002400000", req_line);
			err_cnt = err_cnt + 1;
		end

		/* Disable then re-enable BEFORE stale AmbRsp returns */
		hold_amb_req <= 1'b1;
		send_cfg(1'b0, 40'h00_9000_0000, 16'd2560);
		send_cfg(1'b1, 40'h00_9000_0000, 16'd2560);

		/* Return stale pre-disable AmbRsp with 0xDEADBE */
		send_amb_rsp(req_tag, {16{32'h00DE_ADBE}}, 1'b0);

		/* Next request after re-enable: return with error=1 */
		hold_amb_req <= 1'b0;
		wait_amb_req(req_line, req_tag);
		hold_amb_req <= 1'b1;
		send_amb_rsp(req_tag, {16{32'h00FF_FFFF}}, 1'b1);

		/* Next request: return valid line_new */
		line_new = make_line(8'h55);
		hold_amb_req <= 1'b0;
		wait_amb_req(req_line, req_tag);
		send_amb_rsp(req_tag, line_new, 1'b0);

		/* First 16 pixels must be black (0x000000) from error=1 line, NOT 0xDEADBE or 0xFFFFFF */
		for (i = 0; i < 16; i = i + 1) begin
			wait_px(got_rgb, got_de, got_hs, got_vs, got_urg, got_pan);
			if (got_rgb !== 24'h00_0000) begin
				$display("FAIL: Test 5 error line px[%0d] got %h exp 000000", i, got_rgb);
				err_cnt = err_cnt + 1;
			end
		end

		/* Pixel 16 must be pixel 0 of line_new */
		wait_px(got_rgb, got_de, got_hs, got_vs, got_urg, got_pan);
		exp_rgb = {8'h55, 8'h00, 8'h55};
		if (got_rgb !== exp_rgb) begin
			$display("FAIL: Test 5 post-error px[0] got %h exp %h", got_rgb, exp_rgb);
			err_cnt = err_cnt + 1;
		end

		if (err_cnt == 0) begin
			$display("PASS: tb_dc all tests passed!");
		end else begin
			$display("FAIL: tb_dc finished with %0d error(s)", err_cnt);
		end
		$finish;
	end

endmodule

`default_nettype wire
