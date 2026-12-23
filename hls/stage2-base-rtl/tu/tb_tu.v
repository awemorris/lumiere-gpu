/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * tb_tu: Self-checking Verilog-2005 testbench for atg_tu.
 *   - Exercises Class E valid/ready handshakes with randomized backpressure
 *   - Covers tu.x unit tests: NULL sampler, asymmetric TEX_OP_TEXSZ, TEX_OP_TEXQLOD,
 *     oversized >4GiB fault, 32-bit OOB texf, L1 cache miss -> AMB -> L1 fill -> L1 hit,
 *     sRGB/BGRA format unpack, skewed req/desc arrival, abort drain, AMB error,
 *     and software reset (ctrl_core_rst_n=0).
 */

`timescale 1ns / 1ps
`default_nettype none

module tb_tu;

	localparam [3:0] TEX_OP_TEXL    = 4'd0;
	localparam [3:0] TEX_OP_TEXF    = 4'd1;
	localparam [3:0] TEX_OP_TEXQLOD = 4'd2;
	localparam [3:0] TEX_OP_TEXSZ   = 4'd3;

	localparam [7:0] FMT_R8_UNORM       = 8'h10;
	localparam [7:0] FMT_R8G8_UNORM     = 8'h18;
	localparam [7:0] FMT_R8G8B8A8_UNORM = 8'h20;
	localparam [7:0] FMT_R8G8B8A8_SRGB  = 8'h24;
	localparam [7:0] FMT_B8G8R8A8_UNORM = 8'h28;

	localparam [127:0] TEXEL_ZERO_ONE_F32 = 128'h3F80_0000_0000_0000_0000_0000_0000_0000;
	localparam [127:0] TEXEL_ZERO_ONE_U32 = 128'h0000_0001_0000_0000_0000_0000_0000_0000;

	reg          clk;
	reg          rst_n;

	reg          ctrl_valid;
	wire         ctrl_ready;
	reg          ctrl_we;
	reg  [9:0]   ctrl_idx;
	reg  [31:0]  ctrl_wdata;
	reg  [7:0]   ctrl_ctrl;
	reg          ctrl_core_rst_n;

	reg          abort_valid;
	wire         abort_ready;
	reg          abort_flag;

	reg          req_valid;
	wire         req_ready;
	reg  [1:0]   req_warp;
	reg  [31:0]  req_mask;
	reg  [2:0]   req_set_id;
	reg  [12:0]  req_idx;
	reg          req_vs;
	reg  [31:0]  req_u0, req_u1, req_u2, req_u3;
	reg  [31:0]  req_v0, req_v1, req_v2, req_v3;
	reg  [31:0]  req_lod0, req_lod1, req_lod2, req_lod3;
	reg  [3:0]   req_op;

	reg          desc_valid;
	wire         desc_ready;
	reg  [39:0]  desc_base_addr;
	reg  [15:0]  desc_width;
	reg  [15:0]  desc_height;
	reg  [7:0]   desc_fmt;
	reg          desc_is_null;
	reg          desc_is_int_fmt;

	wire         rsp_valid;
	reg          rsp_ready;
	wire [1:0]   rsp_warp;
	wire [127:0] rsp_rgba0;
	wire [127:0] rsp_rgba1;
	wire [127:0] rsp_rgba2;
	wire [127:0] rsp_rgba3;
	wire         rsp_fault;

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

	atg_tu dut (
		.clk             (clk),
		.rst_n           (rst_n),
		.ctrl_valid      (ctrl_valid),
		.ctrl_ready      (ctrl_ready),
		.ctrl_we         (ctrl_we),
		.ctrl_idx        (ctrl_idx),
		.ctrl_wdata      (ctrl_wdata),
		.ctrl_ctrl       (ctrl_ctrl),
		.ctrl_core_rst_n (ctrl_core_rst_n),
		.abort_valid     (abort_valid),
		.abort_ready     (abort_ready),
		.abort_flag      (abort_flag),
		.req_valid       (req_valid),
		.req_ready       (req_ready),
		.req_warp        (req_warp),
		.req_mask        (req_mask),
		.req_set_id      (req_set_id),
		.req_idx         (req_idx),
		.req_vs          (req_vs),
		.req_u0          (req_u0),
		.req_u1          (req_u1),
		.req_u2          (req_u2),
		.req_u3          (req_u3),
		.req_v0          (req_v0),
		.req_v1          (req_v1),
		.req_v2          (req_v2),
		.req_v3          (req_v3),
		.req_lod0        (req_lod0),
		.req_lod1        (req_lod1),
		.req_lod2        (req_lod2),
		.req_lod3        (req_lod3),
		.req_op          (req_op),
		.desc_valid      (desc_valid),
		.desc_ready      (desc_ready),
		.desc_base_addr  (desc_base_addr),
		.desc_width      (desc_width),
		.desc_height     (desc_height),
		.desc_fmt        (desc_fmt),
		.desc_is_null    (desc_is_null),
		.desc_is_int_fmt (desc_is_int_fmt),
		.rsp_valid       (rsp_valid),
		.rsp_ready       (rsp_ready),
		.rsp_warp        (rsp_warp),
		.rsp_rgba0       (rsp_rgba0),
		.rsp_rgba1       (rsp_rgba1),
		.rsp_rgba2       (rsp_rgba2),
		.rsp_rgba3       (rsp_rgba3),
		.rsp_fault       (rsp_fault),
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
	reg         mem_inject_err;
	integer     amb_req_count;

	reg [511:0] ddr_mem [0:63];

	reg         rsp_pend;
	reg [3:0]   rsp_delay;
	reg         rsp_pend_write;
	reg [7:0]   rsp_pend_tag;
	reg [511:0] rsp_pend_rdata;
	reg         rsp_pend_err;
	reg         rsp_pend_nocache;

	always @(posedge clk) begin
		if (!rst_n) begin
			prng          <= 32'hCAFE_BABE;
			amb_req_ready <= 1'b1;
			rsp_ready     <= 1'b1;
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
				amb_req_ready <= prng[0] | prng[2];
				rsp_ready     <= prng[1] | prng[3];
			end else begin
				amb_req_ready <= 1'b1;
				rsp_ready     <= 1'b1;
			end

			amb_rsp_valid <= 1'b0;

			if (amb_req_valid && amb_req_ready) begin
				amb_req_count <= amb_req_count + 1;
				if (mem_auto_rsp) begin
					rsp_pend         <= 1'b1;
					rsp_delay        <= bp_enable ? {2'b00, prng[5:4]} : 4'd1;
					rsp_pend_write   <= amb_req_write;
					rsp_pend_tag     <= amb_req_tag;
					rsp_pend_rdata   <= ddr_mem[amb_req_line[5:0]];
					rsp_pend_err     <= mem_inject_err;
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

	task fail_msg;
		input [8*80-1:0] msg;
		begin
			$display("FAIL @ %0t: %0s", $time, msg);
			err_cnt = err_cnt + 1;
		end
	endtask

	task send_ctrl_rst;
		input core_rst_n_val;
		begin
			@(negedge clk);
			ctrl_valid      = 1'b1;
			ctrl_we         = 1'b0;
			ctrl_idx        = 10'd0;
			ctrl_wdata      = 32'd0;
			ctrl_ctrl       = 8'd0;
			ctrl_core_rst_n = core_rst_n_val;
			@(posedge clk);
			while (!ctrl_ready) @(posedge clk);
			@(negedge clk);
			ctrl_valid = 1'b0;
		end
	endtask

	task send_abort;
		begin
			@(negedge clk);
			abort_valid = 1'b1;
			abort_flag  = 1'b1;
			@(posedge clk);
			while (!abort_ready) @(posedge clk);
			@(negedge clk);
			abort_valid = 1'b0;
			abort_flag  = 1'b0;
		end
	endtask

	task send_req;
		input [1:0]  w;
		input [31:0] u;
		input [31:0] v;
		input [3:0]  op;
		begin
			@(negedge clk);
			req_valid = 1'b1;
			req_warp  = w;
			req_mask  = 32'h0000_000F;
			req_set_id = 3'd0;
			req_idx   = 13'd0;
			req_vs    = 1'b0;
			req_u0    = u; req_u1 = 32'd0; req_u2 = 32'd0; req_u3 = 32'd0;
			req_v0    = v; req_v1 = 32'd0; req_v2 = 32'd0; req_v3 = 32'd0;
			req_lod0  = 32'd0; req_lod1 = 32'd0; req_lod2 = 32'd0; req_lod3 = 32'd0;
			req_op    = op;
			@(posedge clk);
			while (!req_ready) @(posedge clk);
			@(negedge clk);
			req_valid = 1'b0;
		end
	endtask

	task send_desc;
		input [39:0] base_addr;
		input [15:0] width;
		input [15:0] height;
		input [7:0]  fmt;
		input        is_null;
		input        is_int_fmt;
		begin
			@(negedge clk);
			desc_valid      = 1'b1;
			desc_base_addr  = base_addr;
			desc_width      = width;
			desc_height     = height;
			desc_fmt        = fmt;
			desc_is_null    = is_null;
			desc_is_int_fmt = is_int_fmt;
			@(posedge clk);
			while (!desc_ready) @(posedge clk);
			@(negedge clk);
			desc_valid = 1'b0;
		end
	endtask

	task wait_rsp;
		output [1:0]   out_warp;
		output [127:0] out_rgba0;
		output         out_fault;
		integer        cyc;
		begin
			cyc = 0;
			@(posedge clk);
			while (!rsp_valid || !rsp_ready) begin
				cyc = cyc + 1;
				if (cyc > 2000) begin
					fail_msg("Timeout waiting for rsp_valid");
					out_warp  = 2'd0;
					out_rgba0 = 128'd0;
					out_fault = 1'b1;
					disable wait_rsp;
				end
				@(posedge clk);
			end
			out_warp  = rsp_warp;
			out_rgba0 = rsp_rgba0;
			out_fault = rsp_fault;
			if ((rsp_rgba1 !== rsp_rgba0) || (rsp_rgba2 !== rsp_rgba0) ||
			    (rsp_rgba3 !== rsp_rgba0)) begin
				fail_msg("TexRsp lanes 1..3 do not match lane 0");
			end
		end
	endtask

	/* ========================================================================
	 * Test Sequence
	 * ======================================================================== */

	integer i;
	integer prev_amb_cnt;
	reg [1:0]   got_warp;
	reg [127:0] got_rgba;
	reg         got_fault;

	initial begin
		err_cnt         = 0;
		rst_n           = 1'b0;
		bp_enable       = 1'b0;
		mem_auto_rsp    = 1'b1;
		mem_inject_err  = 1'b0;
		ctrl_valid      = 1'b0;
		ctrl_we         = 1'b0;
		ctrl_idx        = 10'd0;
		ctrl_wdata      = 32'd0;
		ctrl_ctrl       = 8'd0;
		ctrl_core_rst_n = 1'b1;
		abort_valid     = 1'b0;
		abort_flag      = 1'b0;
		req_valid       = 1'b0;
		desc_valid      = 1'b0;
		req_warp        = 2'd0;
		req_mask        = 32'd0;
		req_set_id      = 3'd0;
		req_idx         = 13'd0;
		req_vs          = 1'b0;
		req_u0 = 0; req_u1 = 0; req_u2 = 0; req_u3 = 0;
		req_v0 = 0; req_v1 = 0; req_v2 = 0; req_v3 = 0;
		req_lod0 = 0; req_lod1 = 0; req_lod2 = 0; req_lod3 = 0;
		req_op          = 4'd0;
		desc_base_addr  = 40'd0;
		desc_width      = 16'd0;
		desc_height     = 16'd0;
		desc_fmt        = 8'd0;
		desc_is_null    = 1'b0;
		desc_is_int_fmt = 1'b0;

		for (i = 0; i < 64; i = i + 1) begin
			ddr_mem[i] = 512'd0;
		end

		repeat (5) @(posedge clk);
		rst_n = 1'b1;
		repeat (2) @(posedge clk);

		bp_enable = 1'b1;

		/* ----------------------------------------------------------------
		 * Test 1: NULL sampler (is_null=1, width=0)
		 * ---------------------------------------------------------------- */
		send_req(2'd1, 32'd0, 32'd0, TEX_OP_TEXL);
		send_desc(40'h00_8000_0000, 16'd16, 16'd16, FMT_R8G8B8A8_UNORM, 1'b1, 1'b0);
		wait_rsp(got_warp, got_rgba, got_fault);
		if (got_fault !== 1'b0 || got_warp !== 2'd1 || got_rgba !== TEXEL_ZERO_ONE_F32)
			fail_msg("Test 1a NULL texl mismatch");

		send_req(2'd2, 32'd0, 32'd0, TEX_OP_TEXSZ);
		send_desc(40'h00_8000_0000, 16'd0, 16'd16, FMT_R8G8B8A8_UNORM, 1'b0, 1'b0);
		wait_rsp(got_warp, got_rgba, got_fault);
		if (got_fault !== 1'b0 || got_warp !== 2'd2 || got_rgba !== 128'd0)
			fail_msg("Test 1b NULL texsz mismatch");

		/* ----------------------------------------------------------------
		 * Test 2: Asymmetric TEX_OP_TEXSZ (width=32, height=16)
		 * ---------------------------------------------------------------- */
		send_req(2'd3, 32'd0, 32'd0, TEX_OP_TEXSZ);
		send_desc(40'h00_8000_0000, 16'd32, 16'd16, FMT_R8G8B8A8_UNORM, 1'b0, 1'b0);
		wait_rsp(got_warp, got_rgba, got_fault);
		if (got_fault !== 1'b0 || got_warp !== 2'd3 ||
		    got_rgba !== {96'd0, 32'h0010_0020})
			fail_msg("Test 2 TEX_OP_TEXSZ mismatch");

		/* ----------------------------------------------------------------
		 * Test 3: TEX_OP_TEXQLOD
		 * ---------------------------------------------------------------- */
		send_req(2'd0, 32'd0, 32'd0, TEX_OP_TEXQLOD);
		send_desc(40'h00_8000_0000, 16'd16, 16'd16, FMT_R8G8B8A8_UNORM, 1'b0, 1'b0);
		wait_rsp(got_warp, got_rgba, got_fault);
		if (got_fault !== 1'b0 || got_rgba !== 128'd0)
			fail_msg("Test 3 TEX_OP_TEXQLOD mismatch");

		/* ----------------------------------------------------------------
		 * Test 4: Oversized 65535x65535x4B (> 4GiB) -> fault=1
		 * ---------------------------------------------------------------- */
		send_req(2'd1, 32'd2, 32'd0, TEX_OP_TEXF);
		send_desc(40'h00_8000_0000, 16'd65535, 16'd65535, FMT_R8G8B8A8_UNORM, 1'b0, 1'b0);
		wait_rsp(got_warp, got_rgba, got_fault);
		if (got_fault !== 1'b1 || got_warp !== 2'd1 || got_rgba !== 128'd0)
			fail_msg("Test 4 oversized image fault mismatch");

		/* ----------------------------------------------------------------
		 * Test 5: 32-bit OOB texf (u=0x0001_0000) -> no u16 truncation
		 * ---------------------------------------------------------------- */
		send_req(2'd0, 32'h0001_0000, 32'd0, TEX_OP_TEXF);
		send_desc(40'h00_8000_0000, 16'd16, 16'd16, FMT_R8G8B8A8_UNORM, 1'b0, 1'b0);
		wait_rsp(got_warp, got_rgba, got_fault);
		if (got_fault !== 1'b0 || got_rgba !== TEXEL_ZERO_ONE_F32)
			fail_msg("Test 5a 32-bit OOB float mismatch");

		send_req(2'd0, 32'd0, 32'h0001_0000, TEX_OP_TEXF);
		send_desc(40'h00_8000_0000, 16'd16, 16'd16, FMT_R8G8B8A8_UNORM, 1'b0, 1'b1);
		wait_rsp(got_warp, got_rgba, got_fault);
		if (got_fault !== 1'b0 || got_rgba !== TEXEL_ZERO_ONE_U32)
			fail_msg("Test 5b 32-bit OOB int mismatch");

		/* ----------------------------------------------------------------
		 * Test 6: L1 cache miss -> AMB -> L1 fill -> L1 hit
		 *   PA = 0x00_8000_0000 + (0*16 + 2)*4 = 0x00_8000_0008
		 *   line = 0x00_8000_0000 >> 6 = 34'h0200_0000 (index 0 in ddr_mem)
		 *   word at byte offset 8 = [95:64] = 32'hFF00_00FF (R=255, G=0, B=0, A=255)
		 *   word at byte offset 12 = [127:96] = 32'h80FF_8001 (BGRA: B=1,G=128,R=255,A=128)
		 * ---------------------------------------------------------------- */
		ddr_mem[0][95:64]  = 32'hFF00_00FF;
		ddr_mem[0][127:96] = 32'h80FF_8001;

		prev_amb_cnt = amb_req_count;
		send_req(2'd2, 32'd2, 32'd0, TEX_OP_TEXF);
		send_desc(40'h00_8000_0000, 16'd16, 16'd16, FMT_R8G8B8A8_UNORM, 1'b0, 1'b0);
		wait_rsp(got_warp, got_rgba, got_fault);
		if (got_fault !== 1'b0 || got_warp !== 2'd2 ||
		    got_rgba !== 128'h3F80_0000_0000_0000_0000_0000_3F80_0000)
			fail_msg("Test 6a L1 miss texf mismatch");
		if (amb_req_count !== prev_amb_cnt + 1)
			fail_msg("Test 6a expected 1 AMB miss fetch");

		/* L1 hit on same line (u=3, BGRA8_UNORM) */
		prev_amb_cnt = amb_req_count;
		send_desc(40'h00_8000_0000, 16'd16, 16'd16, FMT_B8G8R8A8_UNORM, 1'b0, 1'b0);
		send_req(2'd1, 32'd3, 32'd0, TEX_OP_TEXF);
		wait_rsp(got_warp, got_rgba, got_fault);
		/* A=128->0x3F008081, B=1->0x3B808081, G=128->0x3F008081, R=255->0x3F800000 */
		if (got_fault !== 1'b0 || got_warp !== 2'd1 ||
		    got_rgba !== 128'h3F00_8081_3B80_8081_3F00_8081_3F80_0000)
			fail_msg("Test 6b L1 hit BGRA8 mismatch");
		if (amb_req_count !== prev_amb_cnt)
			fail_msg("Test 6b expected 0 AMB fetches on L1 hit");

		/* ----------------------------------------------------------------
		 * Test 7: sRGB8 -> Linear8 -> FP32 on L1 hit (u=3, R8G8B8A8_SRGB)
		 *   word = 32'h80FF_8001 -> R=0x01(lin 0x01), G=0x80(lin 0x37),
		 *                           B=0xFF(lin 0xFF), A=0x80(0x3F008081)
		 * ---------------------------------------------------------------- */
		send_req(2'd0, 32'd3, 32'd0, TEX_OP_TEXL);
		send_desc(40'h00_8000_0000, 16'd16, 16'd16, FMT_R8G8B8A8_SRGB, 1'b0, 1'b0);
		wait_rsp(got_warp, got_rgba, got_fault);
		if (got_fault !== 1'b0 ||
		    got_rgba[31:0]   !== 32'h0000_0000 ||
		    got_rgba[63:32]  !== 32'h3E5C_DCDD ||
		    got_rgba[95:64]  !== 32'h3F80_0000 ||
		    got_rgba[127:96] !== 32'h3F00_8081)
			fail_msg("Test 7 sRGB8->Linear8->FP32 mismatch");

		/* ----------------------------------------------------------------
		 * Test 8: Abort while AMB response is in flight -> ST_ABORT_DRAIN
		 *   PA = 0x00_8000_0040 -> line[5:0] = 1 (miss)
		 * ---------------------------------------------------------------- */
		bp_enable    = 1'b0;
		mem_auto_rsp = 1'b0;
		prev_amb_cnt = amb_req_count;
		send_req(2'd0, 32'd0, 32'd0, TEX_OP_TEXF);
		send_desc(40'h00_8000_0040, 16'd16, 16'd16, FMT_R8G8B8A8_UNORM, 1'b0, 1'b0);

		/* Wait for AMB request to fire */
		@(posedge clk);
		while (amb_req_count == prev_amb_cnt) @(posedge clk);
		repeat (2) @(posedge clk);

		/* Assert abort while in ST_AMB_RSP */
		send_abort();
		repeat (4) @(posedge clk);
		if (rsp_valid !== 1'b0)
			fail_msg("Test 8 spurious rsp_valid after abort");

		/* Now deliver the delayed AMB response; FSM must drain and return to ST_IDLE */
		@(negedge clk);
		amb_rsp_valid   = 1'b1;
		amb_rsp_write   = 1'b0;
		amb_rsp_tag     = 8'd0;
		amb_rsp_rdata   = 512'h0000_0000;
		amb_rsp_error   = 1'b0;
		amb_rsp_nocache = 1'b0;
		@(posedge clk);
		@(negedge clk);
		amb_rsp_valid = 1'b0;
		repeat (4) @(posedge clk);
		if (rsp_valid !== 1'b0)
			fail_msg("Test 8 spurious rsp_valid after abort drain");

		/* ----------------------------------------------------------------
		 * Test 9: AMB error response -> fault=1, L1 cache NOT filled
		 * ---------------------------------------------------------------- */
		mem_auto_rsp   = 1'b1;
		mem_inject_err = 1'b1;
		bp_enable      = 1'b1;
		prev_amb_cnt   = amb_req_count;
		send_req(2'd3, 32'd0, 32'd0, TEX_OP_TEXF);
		send_desc(40'h00_8000_0080, 16'd16, 16'd16, FMT_R8G8B8A8_UNORM, 1'b0, 1'b0);
		wait_rsp(got_warp, got_rgba, got_fault);
		if (got_fault !== 1'b1 || got_warp !== 2'd3)
			fail_msg("Test 9 expected fault=1 on AMB error");

		/* Retry same line with error cleared: must miss again (was not cached) */
		mem_inject_err = 1'b0;
		ddr_mem[2][31:0] = 32'hFF00_FF00; /* R=0, G=255, B=0, A=255 */
		prev_amb_cnt = amb_req_count;
		send_req(2'd3, 32'd0, 32'd0, TEX_OP_TEXF);
		send_desc(40'h00_8000_0080, 16'd16, 16'd16, FMT_R8G8B8A8_UNORM, 1'b0, 1'b0);
		wait_rsp(got_warp, got_rgba, got_fault);
		if (got_fault !== 1'b0 || amb_req_count !== prev_amb_cnt + 1 ||
		    got_rgba !== 128'h3F80_0000_0000_0000_3F80_0000_0000_0000)
			fail_msg("Test 9b retry after AMB error mismatch");

		/* ----------------------------------------------------------------
		 * Test 10: Software reset (ctrl_core_rst_n=0) invalidates L1$
		 * ---------------------------------------------------------------- */
		send_ctrl_rst(1'b0);
		prev_amb_cnt = amb_req_count;
		send_req(2'd0, 32'd0, 32'd0, TEX_OP_TEXF);
		send_desc(40'h00_8000_0080, 16'd16, 16'd16, FMT_R8G8B8A8_UNORM, 1'b0, 1'b0);
		wait_rsp(got_warp, got_rgba, got_fault);
		if (got_fault !== 1'b0 || amb_req_count !== prev_amb_cnt + 1)
			fail_msg("Test 10 expected L1 miss after ctrl_core_rst_n=0");

		if (err_cnt == 0) begin
			$display("PASS: all tb_tu tests passed (amb_reqs=%0d)", amb_req_count);
		end else begin
			$display("FAIL: tb_tu had %0d error(s)", err_cnt);
		end
		$finish;
	end

endmodule

`default_nettype wire
