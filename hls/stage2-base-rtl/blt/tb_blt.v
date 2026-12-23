/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * tb_blt: Self-checking Verilog-2005 testbench for atg_blt.
 *   - Exercises Class E valid/ready handshakes with randomized backpressure
 *   - Covers blt.x unit tests: solid fill, DDR4 2D copy, zero-width, invalid op,
 *     abort drain, AMB read/write errors, and software reset (ctrl_core_rst_n=0)
 */

`timescale 1ns / 1ps
`default_nettype none

module tb_blt;

	localparam [2:0] BLT_OP_FILL = 3'd0;
	localparam [2:0] BLT_OP_COPY = 3'd1;

	localparam [7:0] FMT_R8_UNORM           = 8'h10;
	localparam [7:0] FMT_R8G8_UNORM         = 8'h18;
	localparam [7:0] FMT_R8G8B8A8_UNORM     = 8'h20;
	localparam [7:0] FMT_R16G16B16A16_FLOAT = 8'h44;
	localparam [7:0] FMT_R32G32B32A32_FLOAT = 8'h6C;

	reg          clk;
	reg          rst_n;

	reg          ctrl_valid;
	wire         ctrl_ready;
	reg          ctrl_we;
	reg  [9:0]   ctrl_idx;
	reg  [31:0]  ctrl_wdata;
	reg  [7:0]   ctrl_ctrl;
	reg          ctrl_core_rst_n;

	reg          kick_valid;
	wire         kick_ready;
	reg  [2:0]   kick_op;
	reg  [31:0]  kick_dst_addr;
	reg  [31:0]  kick_src_addr;
	reg  [15:0]  kick_dst_pitch;
	reg  [15:0]  kick_src_pitch;
	reg  [15:0]  kick_width;
	reg  [15:0]  kick_height;
	reg  [127:0] kick_color;
	reg  [7:0]   kick_fmt;

	reg          abort_valid;
	wire         abort_ready;
	reg          abort_flag;

	wire         status_valid;
	reg          status_ready;
	wire         status_busy;
	wire         status_done;
	wire         status_error;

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

	atg_blt dut (
		.clk             (clk),
		.rst_n           (rst_n),
		.ctrl_valid      (ctrl_valid),
		.ctrl_ready      (ctrl_ready),
		.ctrl_we         (ctrl_we),
		.ctrl_idx        (ctrl_idx),
		.ctrl_wdata      (ctrl_wdata),
		.ctrl_ctrl       (ctrl_ctrl),
		.ctrl_core_rst_n (ctrl_core_rst_n),
		.kick_valid      (kick_valid),
		.kick_ready      (kick_ready),
		.kick_op         (kick_op),
		.kick_dst_addr   (kick_dst_addr),
		.kick_src_addr   (kick_src_addr),
		.kick_dst_pitch  (kick_dst_pitch),
		.kick_src_pitch  (kick_src_pitch),
		.kick_width      (kick_width),
		.kick_height     (kick_height),
		.kick_color      (kick_color),
		.kick_fmt        (kick_fmt),
		.abort_valid     (abort_valid),
		.abort_ready     (abort_ready),
		.abort_flag      (abort_flag),
		.status_valid    (status_valid),
		.status_ready    (status_ready),
		.status_busy     (status_busy),
		.status_done     (status_done),
		.status_error    (status_error),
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
	 * Randomized Class E Backpressure & Behavioral AMB Memory Responder
	 * ======================================================================== */

	reg [31:0]  prng;
	reg         bp_enable;
	reg         mem_auto_rsp;
	reg         mem_inject_rd_err;
	reg         mem_inject_wr_err;
	integer     amb_req_count;

	/* Simple 64-line DDR4 behavioral store (indexed by line[5:0]) */
	reg [511:0] ddr_mem [0:63];

	/* Pending AMB response delay queue (1-deep for single-outstanding blt) */
	reg         rsp_pend;
	reg [3:0]   rsp_delay;
	reg         rsp_pend_write;
	reg [7:0]   rsp_pend_tag;
	reg [511:0] rsp_pend_rdata;
	reg         rsp_pend_err;
	reg         rsp_pend_nocache;

	integer b;
	always @(posedge clk) begin
		if (!rst_n) begin
			prng          <= 32'hACE1_2026;
			status_ready  <= 1'b1;
			amb_req_ready <= 1'b1;
			amb_rsp_valid <= 1'b0;
			amb_rsp_write <= 1'b0;
			amb_rsp_tag   <= 8'd0;
			amb_rsp_rdata <= 512'd0;
			amb_rsp_error <= 1'b0;
			amb_rsp_nocache <= 1'b0;
			rsp_pend      <= 1'b0;
			rsp_delay     <= 4'd0;
			amb_req_count <= 0;
		end else begin
			prng <= {prng[30:0], prng[31] ^ prng[21] ^ prng[1] ^ prng[0]};
			if (bp_enable) begin
				status_ready  <= prng[0] | prng[3];
				amb_req_ready <= prng[1] | prng[4];
			end else begin
				status_ready  <= 1'b1;
				amb_req_ready <= 1'b1;
			end

			amb_rsp_valid <= 1'b0;

			if (amb_req_valid && amb_req_ready) begin
				amb_req_count <= amb_req_count + 1;
				if (amb_req_write) begin
					if (!(mem_inject_wr_err)) begin
						for (b = 0; b < 64; b = b + 1) begin
							if (amb_req_be[b]) begin
								ddr_mem[amb_req_line[5:0]][b*8 +: 8] <=
									amb_req_wdata[b*8 +: 8];
							end
						end
					end
				end
				if (mem_auto_rsp) begin
					rsp_pend         <= 1'b1;
					rsp_delay        <= bp_enable ? {2'b00, prng[6:5]} : 4'd0;
					rsp_pend_write   <= amb_req_write;
					rsp_pend_tag     <= amb_req_tag;
					rsp_pend_rdata   <= ddr_mem[amb_req_line[5:0]];
					rsp_pend_err     <= amb_req_write ? mem_inject_wr_err :
					                                    mem_inject_rd_err;
					rsp_pend_nocache <= amb_req_nocache;
				end
			end else if (rsp_pend) begin
				if (rsp_delay == 4'd0) begin
					amb_rsp_valid   <= 1'b1;
					amb_rsp_write   <= rsp_pend_write;
					amb_rsp_tag     <= rsp_pend_tag;
					amb_rsp_rdata   <= rsp_pend_rdata;
					amb_rsp_error   <= rsp_pend_err;
					amb_rsp_nocache <= rsp_pend_nocache;
					rsp_pend        <= 1'b0;
				end else begin
					rsp_delay <= rsp_delay - 4'd1;
				end
			end
		end
	end

	/* ========================================================================
	 * Helper Tasks
	 * ======================================================================== */

	integer err_cnt;

	task fail;
		input [8*64-1:0] msg;
		begin
			$display("FAIL @ %0t: %0s", $time, msg);
			err_cnt = err_cnt + 1;
		end
	endtask

	task send_kick;
		input [2:0]   op;
		input [31:0]  dst_addr;
		input [31:0]  src_addr;
		input [15:0]  dst_pitch;
		input [15:0]  src_pitch;
		input [15:0]  width;
		input [15:0]  height;
		input [127:0] color;
		input [7:0]   fmt;
		begin
			kick_valid     <= 1'b1;
			kick_op        <= op;
			kick_dst_addr  <= dst_addr;
			kick_src_addr  <= src_addr;
			kick_dst_pitch <= dst_pitch;
			kick_src_pitch <= src_pitch;
			kick_width     <= width;
			kick_height    <= height;
			kick_color     <= color;
			kick_fmt       <= fmt;
			@(posedge clk);
			while (!kick_ready) @(posedge clk);
			kick_valid <= 1'b0;
		end
	endtask

	task send_abort;
		input flag;
		begin
			abort_valid <= 1'b1;
			abort_flag  <= flag;
			@(posedge clk);
			while (!abort_ready) @(posedge clk);
			abort_valid <= 1'b0;
		end
	endtask

	task send_ctrl_rst;
		input core_rst_n_val;
		begin
			ctrl_valid      <= 1'b1;
			ctrl_we         <= 1'b0;
			ctrl_idx        <= 10'd0;
			ctrl_wdata      <= 32'd0;
			ctrl_ctrl       <= 8'd0;
			ctrl_core_rst_n <= core_rst_n_val;
			@(posedge clk);
			while (!ctrl_ready) @(posedge clk);
			ctrl_valid <= 1'b0;
		end
	endtask

	task wait_status;
		input exp_busy;
		input exp_done;
		input exp_error;
		input [8*48-1:0] label;
		integer timeout;
		begin : wait_st_loop
			timeout = 0;
			forever begin
				@(posedge clk);
				if (status_valid && status_ready) begin
					if (status_busy !== exp_busy ||
					    status_done !== exp_done ||
					    status_error !== exp_error) begin
						$display("FAIL @ %0t: status (%0s) got=%b%b%b exp=%b%b%b",
						         $time, label,
						         status_busy, status_done, status_error,
						         exp_busy, exp_done, exp_error);
						err_cnt = err_cnt + 1;
					end
					disable wait_st_loop;
				end
				timeout = timeout + 1;
				if (timeout > 2000) begin
					$display("FAIL @ %0t: timeout waiting status (%0s)",
					         $time, label);
					err_cnt = err_cnt + 1;
					disable wait_st_loop;
				end
			end
		end
	endtask

	task wait_amb_req;
		output         out_write;
		output [33:0]  out_line;
		output [63:0]  out_be;
		output [511:0] out_wdata;
		output [7:0]   out_tag;
		integer timeout;
		begin : wait_req_loop
			timeout = 0;
			forever begin
				@(posedge clk);
				if (amb_req_valid && amb_req_ready) begin
					out_write = amb_req_write;
					out_line  = amb_req_line;
					out_be    = amb_req_be;
					out_wdata = amb_req_wdata;
					out_tag   = amb_req_tag;
					disable wait_req_loop;
				end
				timeout = timeout + 1;
				if (timeout > 2000) begin
					$display("FAIL @ %0t: timeout waiting amb_req", $time);
					err_cnt = err_cnt + 1;
					disable wait_req_loop;
				end
			end
		end
	endtask

	/* ========================================================================
	 * Test Sequence
	 * ======================================================================== */

	integer i;
	reg        cap_write;
	reg [33:0] cap_line;
	reg [63:0] cap_be;
	reg [511:0] cap_wdata;
	reg [7:0] cap_tag;

	initial begin
		err_cnt           = 0;
		rst_n             = 1'b0;
		bp_enable         = 1'b0;
		mem_auto_rsp      = 1'b0;
		mem_inject_rd_err = 1'b0;
		mem_inject_wr_err = 1'b0;

		ctrl_valid      = 1'b0;
		ctrl_we         = 1'b0;
		ctrl_idx        = 10'd0;
		ctrl_wdata      = 32'd0;
		ctrl_ctrl       = 8'd0;
		ctrl_core_rst_n = 1'b1;

		kick_valid      = 1'b0;
		kick_op         = 3'd0;
		kick_dst_addr   = 32'd0;
		kick_src_addr   = 32'd0;
		kick_dst_pitch  = 16'd0;
		kick_src_pitch  = 16'd0;
		kick_width      = 16'd0;
		kick_height     = 16'd0;
		kick_color      = 128'd0;
		kick_fmt        = 8'd0;

		abort_valid     = 1'b0;
		abort_flag      = 1'b0;

		for (i = 0; i < 64; i = i + 1) ddr_mem[i] = 512'd0;

		repeat (5) @(posedge clk);
		rst_n <= 1'b1;
		repeat (3) @(posedge clk);

		/* --------------------------------------------------------------------
		 * Test 1: 2x1 FILL into DDR4 (0x8000_0004), manual AMB handshake check
		 * -------------------------------------------------------------------- */
		$display("[TB] Test 1: DDR4 2x1 FILL exact placement");
		send_kick(BLT_OP_FILL, 32'h8000_0004, 32'd0, 16'd16, 16'd0,
		          16'd2, 16'd1, 128'h11223344, FMT_R8G8B8A8_UNORM);
		wait_status(1'b1, 1'b0, 1'b0, "T1 busy");

		wait_amb_req(cap_write, cap_line, cap_be, cap_wdata, cap_tag);
		if (!cap_write || cap_line !== 34'h00_2000_000 ||
		    cap_be !== 64'hF0 || cap_wdata[63:32] !== 32'h11223344) begin
			fail("T1 req0 mismatch");
		end
		amb_rsp_valid <= 1'b1;
		amb_rsp_write <= 1'b1;
		amb_rsp_tag   <= cap_tag;
		amb_rsp_rdata <= 512'd0;
		amb_rsp_error <= 1'b0;
		@(posedge clk);
		amb_rsp_valid <= 1'b0;

		wait_amb_req(cap_write, cap_line, cap_be, cap_wdata, cap_tag);
		if (!cap_write || cap_line !== 34'h00_2000_000 ||
		    cap_be !== 64'hF00 || cap_wdata[95:64] !== 32'h11223344) begin
			fail("T1 req1 mismatch");
		end
		amb_rsp_valid <= 1'b1;
		amb_rsp_write <= 1'b1;
		amb_rsp_tag   <= cap_tag;
		amb_rsp_rdata <= 512'd0;
		amb_rsp_error <= 1'b0;
		@(posedge clk);
		amb_rsp_valid <= 1'b0;

		wait_status(1'b0, 1'b1, 1'b0, "T1 done");

		/* --------------------------------------------------------------------
		 * Test 2: Zero-width kick -> immediate done without AMB traffic
		 * -------------------------------------------------------------------- */
		$display("[TB] Test 2: Zero-width kick");
		i = amb_req_count;
		send_kick(BLT_OP_FILL, 32'h8000_0000, 32'd0, 16'd16, 16'd0,
		          16'd0, 16'd2, 128'hAABBCCDD, FMT_R8G8B8A8_UNORM);
		wait_status(1'b0, 1'b1, 1'b0, "T2 zero-width done");
		if (amb_req_count !== i) fail("T2 unexpected AMB traffic");

		/* --------------------------------------------------------------------
		 * Test 3: Invalid op -> immediate error without AMB traffic
		 * -------------------------------------------------------------------- */
		$display("[TB] Test 3: Invalid op");
		i = amb_req_count;
		send_kick(3'd5, 32'h8000_0000, 32'd0, 16'd16, 16'd0,
		          16'd2, 16'd1, 128'd0, FMT_R8G8B8A8_UNORM);
		wait_status(1'b0, 1'b1, 1'b1, "T3 invalid op error");
		if (amb_req_count !== i) fail("T3 unexpected AMB traffic");

		/* --------------------------------------------------------------------
		 * Test 4: Abort during in-flight COPY read -> drains response cleanly
		 * -------------------------------------------------------------------- */
		$display("[TB] Test 4: Abort during in-flight COPY read");
		send_kick(BLT_OP_COPY, 32'h8000_0100, 32'h8000_0000, 16'd16, 16'd16,
		          16'd1, 16'd1, 128'd0, FMT_R8G8B8A8_UNORM);
		wait_status(1'b1, 1'b0, 1'b0, "T4 busy");

		wait_amb_req(cap_write, cap_line, cap_be, cap_wdata, cap_tag);
		if (cap_write) fail("T4 expected read req");

		send_abort(1'b1);
		repeat (2) @(posedge clk);
		amb_rsp_valid <= 1'b1;
		amb_rsp_write <= 1'b0;
		amb_rsp_tag   <= cap_tag;
		amb_rsp_rdata <= 512'hDEAD_BEEF;
		amb_rsp_error <= 1'b0;
		@(posedge clk);
		amb_rsp_valid <= 1'b0;

		wait_status(1'b0, 1'b0, 1'b0, "T4 abort drain done");

		/* --------------------------------------------------------------------
		 * Test 5: 2D DDR4 COPY (2x2 RGBA8) with randomized Class E backpressure
		 * -------------------------------------------------------------------- */
		$display("[TB] Test 5: 2D DDR4 COPY (2x2) with randomized backpressure");
		bp_enable    <= 1'b1;
		mem_auto_rsp <= 1'b1;
		/* Source at 0x8000_0040 (line 1) & 0x8000_0080 (line 2), dst at line 4 & 5 */
		ddr_mem[1][31:0]  = 32'h1111_2222;
		ddr_mem[1][63:32] = 32'h3333_4444;
		ddr_mem[2][31:0]  = 32'h5555_6666;
		ddr_mem[2][63:32] = 32'h7777_8888;
		ddr_mem[4] = 512'd0;
		ddr_mem[5] = 512'd0;

		send_kick(BLT_OP_COPY, 32'h8000_0104, 32'h8000_0040, 16'd64, 16'd64,
		          16'd2, 16'd2, 128'd0, FMT_R8G8B8A8_UNORM);
		wait_status(1'b1, 1'b0, 1'b0, "T5 busy");
		wait_status(1'b0, 1'b1, 1'b0, "T5 done");

		if (ddr_mem[4][63:32] !== 32'h1111_2222 ||
		    ddr_mem[4][95:64] !== 32'h3333_4444 ||
		    ddr_mem[5][63:32] !== 32'h5555_6666 ||
		    ddr_mem[5][95:64] !== 32'h7777_8888) begin
			fail("T5 copied DDR4 data mismatch");
		end

		/* --------------------------------------------------------------------
		 * Test 6: 16-byte (RGBA32F) FILL with randomized backpressure
		 * -------------------------------------------------------------------- */
		$display("[TB] Test 6: RGBA32F (16B) FILL with randomized backpressure");
		ddr_mem[6] = 512'd0;
		send_kick(BLT_OP_FILL, 32'h8000_0190, 32'd0, 16'd64, 16'd0,
		          16'd1, 16'd1, 128'hCAFE_BABE_DEAD_BEEF_0123_4567_89AB_CDEF,
		          FMT_R32G32B32A32_FLOAT);
		wait_status(1'b1, 1'b0, 1'b0, "T6 busy");
		wait_status(1'b0, 1'b1, 1'b0, "T6 done");
		if (ddr_mem[6][255:128] !==
		    128'hCAFE_BABE_DEAD_BEEF_0123_4567_89AB_CDEF) begin
			fail("T6 RGBA32F fill data mismatch");
		end

		/* --------------------------------------------------------------------
		 * Test 7: AMB Read Error & Write Error
		 * -------------------------------------------------------------------- */
		$display("[TB] Test 7: AMB Read Error & Write Error");
		mem_inject_rd_err <= 1'b1;
		send_kick(BLT_OP_COPY, 32'h8000_0200, 32'h8000_0040, 16'd16, 16'd16,
		          16'd2, 16'd1, 128'd0, FMT_R8G8B8A8_UNORM);
		wait_status(1'b1, 1'b0, 1'b0, "T7a busy");
		wait_status(1'b0, 1'b1, 1'b1, "T7a rd error");
		mem_inject_rd_err <= 1'b0;

		mem_inject_wr_err <= 1'b1;
		send_kick(BLT_OP_FILL, 32'h8000_0200, 32'd0, 16'd16, 16'd0,
		          16'd2, 16'd1, 128'h55667788, FMT_R8G8B8A8_UNORM);
		wait_status(1'b1, 1'b0, 1'b0, "T7b busy");
		wait_status(1'b0, 1'b1, 1'b1, "T7b wr error");
		mem_inject_wr_err <= 1'b0;

		/* --------------------------------------------------------------------
		 * Test 8: Software Reset (ctrl_core_rst_n = 0) while active
		 * -------------------------------------------------------------------- */
		$display("[TB] Test 8: Software reset via StatePipe");
		bp_enable    <= 1'b0;
		mem_auto_rsp <= 1'b0;
		send_kick(BLT_OP_FILL, 32'h8000_0240, 32'd0, 16'd16, 16'd0,
		          16'd4, 16'd1, 128'h12345678, FMT_R8G8B8A8_UNORM);
		wait_status(1'b1, 1'b0, 1'b0, "T8 busy");
		wait_amb_req(cap_write, cap_line, cap_be, cap_wdata, cap_tag);
		send_ctrl_rst(1'b0);
		wait_status(1'b0, 1'b0, 1'b0, "T8 sw reset");
		/* Drain the outstanding AMB response from the reset transaction */
		amb_rsp_valid <= 1'b1;
		amb_rsp_write <= 1'b1;
		amb_rsp_tag   <= cap_tag;
		amb_rsp_rdata <= 512'd0;
		amb_rsp_error <= 1'b0;
		@(posedge clk);
		amb_rsp_valid <= 1'b0;
		repeat (3) @(posedge clk);

		if (err_cnt == 0) begin
			$display("PASS: all tb_blt tests passed!");
		end else begin
			$display("FAIL: %0d error(s) in tb_blt", err_cnt);
		end
		$finish;
	end

endmodule

`default_nettype wire
