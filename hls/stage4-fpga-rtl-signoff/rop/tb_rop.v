/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * tb_rop: Self-checking Verilog-2005 testbench for atg_rop.
 *   - Exercises Class E valid/ready handshakes with randomized backpressure
 *   - Covers rop.x unit tests: depth compare ops, sub-line writeback (be & wdata),
 *     hw_mul y*pitch addressing, zero-mask drop, occ_s occlusion query,
 *     AMB bus error, abort drain, and software reset (ctrl_core_rst_n=0)
 */

`timescale 1ns / 1ps
`default_nettype none

module tb_rop;

	localparam [2:0] CMP_NEVER   = 3'd0;
	localparam [2:0] CMP_LESS    = 3'd1;
	localparam [2:0] CMP_EQUAL   = 3'd2;
	localparam [2:0] CMP_LEQUAL  = 3'd3;
	localparam [2:0] CMP_GREATER = 3'd4;
	localparam [2:0] CMP_NEQUAL  = 3'd5;
	localparam [2:0] CMP_GEQUAL  = 3'd6;
	localparam [2:0] CMP_ALWAYS  = 3'd7;

	reg          clk;
	reg          rst_n;

	reg  [51:0]  ctrl_r;
	reg          ctrl_r_vld;
	wire         ctrl_r_rdy;

	reg          abort_r;
	reg          abort_r_vld;
	wire         abort_r_rdy;

	reg  [101:0] cfg_r;
	reg          cfg_r_vld;
	wire         cfg_r_rdy;

	reg  [23:0]  ord_r;
	reg          ord_r_vld;
	wire         ord_r_rdy;

	reg  [379:0] frag_r;
	reg          frag_r_vld;
	wire         frag_r_rdy;

	wire [39:0]  occ_s;
	wire         occ_s_vld;
	reg          occ_s_rdy;

	wire         amb_req_valid;
	reg          amb_req_ready;
	wire         amb_req_write;
	wire [33:0]  amb_req_line;
	wire [63:0]  amb_req_be;
	wire [511:0] amb_req_wdata;
	wire [7:0]   amb_req_tag;
	wire         amb_req_nocache;

	reg          amb_rsp_valid;
	reg          amb_rsp_write;
	reg  [7:0]   amb_rsp_tag;
	reg  [511:0] amb_rsp_rdata;
	reg          amb_rsp_error;
	reg          amb_rsp_nocache;

	atg_rop dut (
		.clk             (clk),
		.rst_n           (rst_n),
		.ctrl_r          (ctrl_r),
		.ctrl_r_vld      (ctrl_r_vld),
		.ctrl_r_rdy      (ctrl_r_rdy),
		.abort_r         (abort_r),
		.abort_r_vld     (abort_r_vld),
		.abort_r_rdy     (abort_r_rdy),
		.cfg_r           (cfg_r),
		.cfg_r_vld       (cfg_r_vld),
		.cfg_r_rdy       (cfg_r_rdy),
		.ord_r           (ord_r),
		.ord_r_vld       (ord_r_vld),
		.ord_r_rdy       (ord_r_rdy),
		.frag_r          (frag_r),
		.frag_r_vld      (frag_r_vld),
		.frag_r_rdy      (frag_r_rdy),
		.occ_s           (occ_s),
		.occ_s_vld       (occ_s_vld),
		.occ_s_rdy       (occ_s_rdy),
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

	initial clk = 1'b0;
	always #5 clk = ~clk;

	/* ========================================================================
	 * Randomized Class E Backpressure & Behavioral AMB Responder
	 * ======================================================================== */

	reg [31:0]  prng;
	reg         bp_enable;
	reg         mem_inject_err;
	integer     amb_req_count;
	reg         last_req_write;
	reg [33:0]  last_req_line;
	reg [63:0]  last_req_be;
	reg [511:0] last_req_wdata;
	reg [7:0]   last_req_tag;

	reg         rsp_pend;
	reg [2:0]   rsp_delay;
	reg         rsp_pend_write;
	reg [7:0]   rsp_pend_tag;
	reg         rsp_pend_err;

	always @(posedge clk) begin
		if (!rst_n) begin
			prng           <= 32'hACE1_2026;
			amb_req_ready  <= 1'b1;
			occ_s_rdy      <= 1'b1;
			amb_rsp_valid  <= 1'b0;
			amb_rsp_write  <= 1'b0;
			amb_rsp_tag    <= 8'd0;
			amb_rsp_rdata  <= 512'd0;
			amb_rsp_error  <= 1'b0;
			amb_rsp_nocache<= 1'b0;
			amb_req_count  <= 0;
			last_req_write <= 1'b0;
			last_req_line  <= 34'd0;
			last_req_be    <= 64'd0;
			last_req_wdata <= 512'd0;
			last_req_tag   <= 8'd0;
			rsp_pend       <= 1'b0;
			rsp_delay      <= 3'd0;
			rsp_pend_write <= 1'b0;
			rsp_pend_tag   <= 8'd0;
			rsp_pend_err   <= 1'b0;
		end else begin
			prng <= {prng[30:0], prng[31] ^ prng[21] ^ prng[1] ^ prng[0]};

			if (bp_enable) begin
				amb_req_ready <= (prng[1:0] != 2'b00);
				occ_s_rdy     <= (prng[3:2] != 2'b00);
			end else begin
				amb_req_ready <= 1'b1;
				occ_s_rdy     <= 1'b1;
			end

			amb_rsp_valid <= 1'b0;

			if (amb_req_valid && amb_req_ready) begin
				amb_req_count  <= amb_req_count + 1;
				last_req_write <= amb_req_write;
				last_req_line  <= amb_req_line;
				last_req_be    <= amb_req_be;
				last_req_wdata <= amb_req_wdata;
				last_req_tag   <= amb_req_tag;
				rsp_pend       <= 1'b1;
				rsp_delay      <= bp_enable ? prng[6:4] : 3'd1;
				rsp_pend_write <= amb_req_write;
				rsp_pend_tag   <= amb_req_tag;
				rsp_pend_err   <= mem_inject_err;
			end else if (rsp_pend) begin
				if (rsp_delay == 3'd0) begin
					amb_rsp_valid   <= 1'b1;
					amb_rsp_write   <= rsp_pend_write;
					amb_rsp_tag     <= rsp_pend_tag;
					amb_rsp_rdata   <= 512'd0;
					amb_rsp_error   <= rsp_pend_err;
					amb_rsp_nocache <= 1'b0;
					rsp_pend        <= 1'b0;
				end else begin
					rsp_delay <= rsp_delay - 3'd1;
				end
			end
		end
	end

	/* ========================================================================
	 * Helper Tasks
	 * ======================================================================== */

	integer err_cnt;

	task check_eq40;
		input [39:0] got;
		input [39:0] exp;
		input [8*48-1:0] msg;
	begin
		if (got !== exp) begin
			$display("FAIL: %0s got=0x%010x exp=0x%010x @ %0t", msg, got, exp, $time);
			err_cnt = err_cnt + 1;
		end
	end
	endtask

	task check_eq64;
		input [63:0] got;
		input [63:0] exp;
		input [8*48-1:0] msg;
	begin
		if (got !== exp) begin
			$display("FAIL: %0s got=0x%016x exp=0x%016x @ %0t", msg, got, exp, $time);
			err_cnt = err_cnt + 1;
		end
	end
	endtask

	task check_eq32;
		input [31:0] got;
		input [31:0] exp;
		input [8*48-1:0] msg;
	begin
		if (got !== exp) begin
			$display("FAIL: %0s got=0x%08x exp=0x%08x @ %0t", msg, got, exp, $time);
			err_cnt = err_cnt + 1;
		end
	end
	endtask

	task check_eq34;
		input [33:0] got;
		input [33:0] exp;
		input [8*48-1:0] msg;
	begin
		if (got !== exp) begin
			$display("FAIL: %0s got=0x%09x exp=0x%09x @ %0t", msg, got, exp, $time);
			err_cnt = err_cnt + 1;
		end
	end
	endtask

	task send_ctrl;
		input core_rst_n_val;
		reg   done;
	begin
		@(posedge clk);
		ctrl_r     <= {1'b0, 10'd0, 32'd0, 8'd0, core_rst_n_val};
		ctrl_r_vld <= 1'b1;
		done = 1'b0;
		while (!done) begin
			@(posedge clk);
			if (ctrl_r_vld && ctrl_r_rdy) begin
				ctrl_r_vld <= 1'b0;
				done = 1'b1;
			end
		end
	end
	endtask

	task send_abort;
		input flag;
		reg   done;
	begin
		@(posedge clk);
		abort_r     <= flag;
		abort_r_vld <= 1'b1;
		done = 1'b0;
		while (!done) begin
			@(posedge clk);
			if (abort_r_vld && abort_r_rdy) begin
				abort_r_vld <= 1'b0;
				done = 1'b1;
			end
		end
	end
	endtask

	task send_cfg;
		input [39:0] color_base;
		input [39:0] ds_base;
		input [15:0] pitch_bytes;
		input        depth_test_en;
		input        depth_write_en;
		input [2:0]  depth_func;
		input        stencil_en;
		reg          done;
	begin
		@(posedge clk);
		cfg_r <= {
			color_base,
			ds_base,
			pitch_bytes,
			depth_test_en,
			depth_write_en,
			depth_func,
			stencil_en
		};
		cfg_r_vld <= 1'b1;
		done = 1'b0;
		while (!done) begin
			@(posedge clk);
			if (cfg_r_vld && cfg_r_rdy) begin
				cfg_r_vld <= 1'b0;
				done = 1'b1;
			end
		end
	end
	endtask

	task send_ord_and_frag;
		input [15:0]  seq;
		input [15:0]  x;
		input [15:0]  y;
		input [3:0]   mask;
		input [127:0] color;
		input [31:0]  depth;
		reg           ord_done;
		reg           frag_done;
	begin
		@(posedge clk);
		ord_r      <= {seq, 8'd0};
		ord_r_vld  <= 1'b1;
		frag_r     <= {x, y, mask, color, depth, seq, 1'b1, 167'd0};
		frag_r_vld <= 1'b1;
		ord_done  = 1'b0;
		frag_done = 1'b0;
		while (!ord_done || !frag_done) begin
			@(posedge clk);
			if (!ord_done && ord_r_vld && ord_r_rdy) begin
				ord_r_vld <= 1'b0;
				ord_done = 1'b1;
			end
			if (!frag_done && frag_r_vld && frag_r_rdy) begin
				frag_r_vld <= 1'b0;
				frag_done = 1'b1;
			end
		end
	end
	endtask

	task wait_occ;
		output [39:0] occ_out;
		integer wd;
	begin
		wd = 0;
		@(posedge clk);
		while (!(occ_s_vld && occ_s_rdy)) begin
			@(posedge clk);
			wd = wd + 1;
			if (wd > 500) begin
				$display("FAIL: timeout waiting for occ_s @ %0t", $time);
				err_cnt = err_cnt + 1;
				disable wait_occ;
			end
		end
		occ_out = occ_s;
	end
	endtask

	/* ========================================================================
	 * Test Sequence
	 * ======================================================================== */

	reg [39:0] occ_val;
	integer    prev_reqs;
	integer    i;

	initial begin
		err_cnt        = 0;
		rst_n          = 1'b0;
		bp_enable      = 1'b0;
		mem_inject_err = 1'b0;
		ctrl_r         = 52'd0;
		ctrl_r_vld     = 1'b0;
		abort_r        = 1'b0;
		abort_r_vld    = 1'b0;
		cfg_r          = 102'd0;
		cfg_r_vld      = 1'b0;
		ord_r          = 24'd0;
		ord_r_vld      = 1'b0;
		frag_r         = 380'd0;
		frag_r_vld     = 1'b0;

		repeat (4) @(posedge clk);
		rst_n = 1'b1;
		repeat (2) @(posedge clk);

		/* Test 1: rop.x test_rop_writeback_subline_and_err (part 1: normal writeback) */
		$display("[TB] Test 1: Sub-line writeback (x=4, y=0, mask=0b0111)");
		send_cfg(40'h00_8000_0000, 40'd0, 16'd2560, 1'b1, 1'b1, CMP_LESS, 1'b1);
		send_ord_and_frag(16'd1, 16'd4, 16'd0, 4'b0111, 128'hFF00_FF00, 32'h0010_0000);
		wait_occ(occ_val);
		check_eq40(occ_val, 40'd3, "Test 1 occ");
		check_eq34(last_req_line, 34'h0_0200_0000, "Test 1 line");
		check_eq64(last_req_be, 64'h0000_0000_000F_0000, "Test 1 be");
		check_eq32(last_req_wdata[159:128], 32'hFF00_FF00, "Test 1 wdata");
		if (last_req_tag !== 8'd1 || last_req_write !== 1'b1) begin
			$display("FAIL: Test 1 tag/write");
			err_cnt = err_cnt + 1;
		end

		/* Test 2: rop.x test_rop_writeback_subline_and_err (part 2: AMB bus error) */
		$display("[TB] Test 2: AMB bus error -> occ_count unchanged");
		mem_inject_err = 1'b1;
		send_ord_and_frag(16'd2, 16'd4, 16'd0, 4'b0001, 128'h1122_3344, 32'h0010_0000);
		wait_occ(occ_val);
		check_eq40(occ_val, 40'd3, "Test 2 occ (error)");
		mem_inject_err = 1'b0;

		/* Test 3: Non-zero Y (hw_mul y*pitch + x<<2) */
		$display("[TB] Test 3: Non-zero Y (x=1, y=2, pitch=2560 -> pa=0x00_8000_1404)");
		send_ord_and_frag(16'd3, 16'd1, 16'd2, 4'b1111, 128'hCAFE_BABE, 32'h0020_0000);
		wait_occ(occ_val);
		check_eq40(occ_val, 40'd7, "Test 3 occ");
		check_eq34(last_req_line, 34'h0_0200_0050, "Test 3 line");
		check_eq64(last_req_be, 64'h0000_0000_0000_00F0, "Test 3 be");
		check_eq32(last_req_wdata[63:32], 32'hCAFE_BABE, "Test 3 wdata");

		/* Test 4: Zero mask drop (no AMB write) */
		$display("[TB] Test 4: Zero mask drop");
		prev_reqs = amb_req_count;
		send_ord_and_frag(16'd4, 16'd0, 16'd0, 4'b0000, 128'hDEAD_BEEF, 32'h0010_0000);
		wait_occ(occ_val);
		check_eq40(occ_val, 40'd7, "Test 4 occ (zero mask)");
		if (amb_req_count !== prev_reqs) begin
			$display("FAIL: Test 4 unexpected AMB request on zero mask");
			err_cnt = err_cnt + 1;
		end

		/* Test 5: Depth compare functions */
		$display("[TB] Test 5: Depth compare functions (NEVER, GREATER, EQUAL, test_en=0)");
		prev_reqs = amb_req_count;
		send_cfg(40'h00_8000_0000, 40'd0, 16'd2560, 1'b1, 1'b1, CMP_NEVER, 1'b0);
		send_ord_and_frag(16'd5, 16'd0, 16'd0, 4'b1111, 128'h1, 32'h0010_0000);
		wait_occ(occ_val);
		check_eq40(occ_val, 40'd7, "Test 5a CMP_NEVER");

		send_cfg(40'h00_8000_0000, 40'd0, 16'd2560, 1'b1, 1'b1, CMP_GREATER, 1'b0);
		send_ord_and_frag(16'd6, 16'd0, 16'd0, 4'b1111, 128'h1, 32'h0010_0000);
		wait_occ(occ_val);
		check_eq40(occ_val, 40'd7, "Test 5b CMP_GREATER");
		if (amb_req_count !== prev_reqs) begin
			$display("FAIL: Test 5a/5b unexpected AMB request on depth fail");
			err_cnt = err_cnt + 1;
		end

		send_cfg(40'h00_8000_0000, 40'd0, 16'd2560, 1'b1, 1'b1, CMP_EQUAL, 1'b0);
		send_ord_and_frag(16'd7, 16'd0, 16'd0, 4'b0101, 128'hABCD_1234, 32'h00FF_FFFF);
		wait_occ(occ_val);
		check_eq40(occ_val, 40'd9, "Test 5c CMP_EQUAL 0xFFFFFF");

		send_cfg(40'h00_8000_0000, 40'd0, 16'd2560, 1'b0, 1'b0, CMP_NEVER, 1'b0);
		send_ord_and_frag(16'd8, 16'd0, 16'd0, 4'b0011, 128'h5566_7788, 32'h0000_0000);
		wait_occ(occ_val);
		check_eq40(occ_val, 40'd11, "Test 5d depth_test_en=0");

		/* Test 6: Randomized Class E backpressure */
		$display("[TB] Test 6: Randomized Class E backpressure (8 quads)");
		bp_enable = 1'b1;
		send_cfg(40'h00_8000_0000, 40'd0, 16'd512, 1'b1, 1'b1, CMP_ALWAYS, 1'b1);
		for (i = 0; i < 8; i = i + 1) begin
			send_ord_and_frag(16'd16 + i[15:0], i[15:0], 16'd1, 4'b1010,
				{96'd0, 32'hA000_0000 + i[31:0]}, 32'h0001_0000);
			wait_occ(occ_val);
			check_eq40(occ_val, 40'd11 + ((i + 1) * 40'd2), "Test 6 bp occ");
		end
		bp_enable = 1'b0;

		/* Test 7: Abort preserves occ_count, ctrl_core_rst_n=0 resets occ_count */
		$display("[TB] Test 7: Abort & software reset");
		send_abort(1'b1);
		repeat (4) @(posedge clk);
		send_ord_and_frag(16'd30, 16'd0, 16'd0, 4'b0001, 128'h9999_8888, 32'h0001_0000);
		wait_occ(occ_val);
		check_eq40(occ_val, 40'd28, "Test 7a post-abort occ");

		send_ctrl(1'b0);
		repeat (4) @(posedge clk);
		send_ord_and_frag(16'd31, 16'd0, 16'd0, 4'b0011, 128'h7777_6666, 32'h0001_0000);
		wait_occ(occ_val);
		check_eq40(occ_val, 40'd2, "Test 7b post-sw-rst occ");

		if (err_cnt == 0) begin
			$display("PASS: tb_rop all tests passed!");
		end else begin
			$display("FAIL: tb_rop failed with %0d error(s)", err_cnt);
			$fatal(1);
		end
		$finish;
	end
endmodule

`default_nettype wire
