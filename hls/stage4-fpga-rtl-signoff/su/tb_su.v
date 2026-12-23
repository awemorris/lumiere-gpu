/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * tb_su: Self-checking Class E (valid/ready) Verilog-2005 testbench for atg_su.
 *   Covers su.x unit tests:
 *     1. PT write/done (vl_r) & PT special word read (pt_req_r / pt_rdata_s)
 *     2. FragLaunch -> hw_fpu_core (LAT=4) -> hw_ram_block LDS -> FragExport
 *     3. Valid cs_kick -> AMB D$ read -> FragLaunch -> AMB rsp -> abort drain
 *     4. Invalid workgroup dimensions -> SuFault (kind=1, PC)
 *     5. Software reset via ctrl_r (core_rst_n=0)
 *     6. Randomized Class E backpressure stress
 */

`timescale 1ns / 1ps
`default_nettype none

module tb_su;
	reg          clk;
	reg          rst_n;

	reg  [51:0]  ctrl_r;
	reg          ctrl_r_vld;
	wire         ctrl_r_rdy;

	reg          abort_r;
	reg          abort_r_vld;
	wire         abort_r_rdy;

	reg  [253:0] cs_kick_r;
	reg          cs_kick_r_vld;
	wire         cs_kick_r_rdy;

	reg  [42:0]  vl_r;
	reg          vl_r_vld;
	wire         vl_r_rdy;

	reg  [92:0]  fl_r;
	reg          fl_r_vld;
	wire         fl_r_rdy;

	reg  [14:0]  pt_req_r;
	reg          pt_req_r_vld;
	wire         pt_req_r_rdy;

	wire [31:0]  pt_rdata_s;
	wire         pt_rdata_s_vld;
	reg          pt_rdata_s_rdy;

	wire [7:0]   pt_done_s;
	wire         pt_done_s_vld;
	reg          pt_done_s_rdy;

	wire [438:0] tex_req_s;
	wire         tex_req_s_vld;
	reg          tex_req_s_rdy;

	reg  [514:0] tex_rsp_r;
	reg          tex_rsp_r_vld;
	wire         tex_rsp_r_rdy;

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

	wire [379:0] frag_s;
	wire         frag_s_vld;
	reg          frag_s_rdy;

	wire [36:0]  fault_s;
	wire         fault_s_vld;
	reg          fault_s_rdy;

	atg_su u_dut (
		.clk             (clk),
		.rst_n           (rst_n),
		.ctrl_r          (ctrl_r),
		.ctrl_r_vld      (ctrl_r_vld),
		.ctrl_r_rdy      (ctrl_r_rdy),
		.abort_r         (abort_r),
		.abort_r_vld     (abort_r_vld),
		.abort_r_rdy     (abort_r_rdy),
		.cs_kick_r       (cs_kick_r),
		.cs_kick_r_vld   (cs_kick_r_vld),
		.cs_kick_r_rdy   (cs_kick_r_rdy),
		.vl_r            (vl_r),
		.vl_r_vld        (vl_r_vld),
		.vl_r_rdy        (vl_r_rdy),
		.fl_r            (fl_r),
		.fl_r_vld        (fl_r_vld),
		.fl_r_rdy        (fl_r_rdy),
		.pt_req_r        (pt_req_r),
		.pt_req_r_vld    (pt_req_r_vld),
		.pt_req_r_rdy    (pt_req_r_rdy),
		.pt_rdata_s      (pt_rdata_s),
		.pt_rdata_s_vld  (pt_rdata_s_vld),
		.pt_rdata_s_rdy  (pt_rdata_s_rdy),
		.pt_done_s       (pt_done_s),
		.pt_done_s_vld   (pt_done_s_vld),
		.pt_done_s_rdy   (pt_done_s_rdy),
		.tex_req_s       (tex_req_s),
		.tex_req_s_vld   (tex_req_s_vld),
		.tex_req_s_rdy   (tex_req_s_rdy),
		.tex_rsp_r       (tex_rsp_r),
		.tex_rsp_r_vld   (tex_rsp_r_vld),
		.tex_rsp_r_rdy   (tex_rsp_r_rdy),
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
		.amb_rsp_nocache (amb_rsp_nocache),
		.frag_s          (frag_s),
		.frag_s_vld      (frag_s_vld),
		.frag_s_rdy      (frag_s_rdy),
		.fault_s         (fault_s),
		.fault_s_vld     (fault_s_vld),
		.fault_s_rdy     (fault_s_rdy)
	);

	initial clk = 1'b0;
	always #5 clk = ~clk;

	/* LFSR for randomized Class E backpressure */
	reg        rand_bp_en;
	reg [15:0] lfsr;
	always @(posedge clk) begin
		if (!rst_n) begin
			lfsr           <= 16'hBEEF;
			pt_rdata_s_rdy <= 1'b1;
			pt_done_s_rdy  <= 1'b1;
			tex_req_s_rdy  <= 1'b1;
			amb_req_ready  <= 1'b1;
			frag_s_rdy     <= 1'b1;
			fault_s_rdy    <= 1'b1;
		end else begin
			lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
			if (rand_bp_en) begin
				pt_rdata_s_rdy <= lfsr[0] | lfsr[5];
				pt_done_s_rdy  <= lfsr[1] | lfsr[6];
				tex_req_s_rdy  <= 1'b1;
				amb_req_ready  <= lfsr[2] | lfsr[7];
				frag_s_rdy     <= lfsr[3] | lfsr[8];
				fault_s_rdy    <= lfsr[4] | lfsr[9];
			end else begin
				pt_rdata_s_rdy <= 1'b1;
				pt_done_s_rdy  <= 1'b1;
				tex_req_s_rdy  <= 1'b1;
				amb_req_ready  <= 1'b1;
				frag_s_rdy     <= 1'b1;
				fault_s_rdy    <= 1'b1;
			end
		end
	end

	integer err_cnt;
	integer cyc_cnt;
	always @(posedge clk) begin
		if (!rst_n)
			cyc_cnt <= 0;
		else begin
			cyc_cnt <= cyc_cnt + 1;
			if (cyc_cnt > 5000) begin
				$display("FAIL: Watchdog timeout at cycle %0d", cyc_cnt);
				$finish;
			end
		end
	end

	task fail_msg;
		input [8*64-1:0] msg;
		begin
			$display("FAIL: %0s at t=%0t", msg, $time);
			err_cnt = err_cnt + 1;
		end
	endtask

	task send_vl;
		input [1:0]  warp_id;
		input [7:0]  vtx_slot;
		input [31:0] data;
		input        go;
		begin
			vl_r     <= {warp_id, vtx_slot, data, go};
			vl_r_vld <= 1'b1;
			@(posedge clk);
			while (!vl_r_rdy) @(posedge clk);
			vl_r_vld <= 1'b0;
		end
	endtask

	task send_fl;
		input [15:0] x;
		input [15:0] y;
		input [15:0] seq;
		input        front;
		input [11:0] layer;
		input [31:0] prim_id;
		begin
			fl_r     <= {x, y, seq, front, layer, prim_id};
			fl_r_vld <= 1'b1;
			@(posedge clk);
			while (!fl_r_rdy) @(posedge clk);
			fl_r_vld <= 1'b0;
		end
	endtask

	task send_cs_kick;
		input [9:0]  wg_x;
		input [9:0]  wg_y;
		input [9:0]  wg_z;
		input [31:0] pc;
		begin
			cs_kick_r     <= {192'd0, wg_x, wg_y, wg_z, pc};
			cs_kick_r_vld <= 1'b1;
			@(posedge clk);
			while (!cs_kick_r_rdy) @(posedge clk);
			cs_kick_r_vld <= 1'b0;
		end
	endtask

	task send_pt_req;
		input [7:0] idx;
		input [6:0] word;
		begin
			pt_req_r     <= {idx, word};
			pt_req_r_vld <= 1'b1;
			@(posedge clk);
			while (!pt_req_r_rdy) @(posedge clk);
			pt_req_r_vld <= 1'b0;
		end
	endtask

	task send_abort;
		input val;
		begin
			abort_r     <= val;
			abort_r_vld <= 1'b1;
			@(posedge clk);
			while (!abort_r_rdy) @(posedge clk);
			abort_r_vld <= 1'b0;
		end
	endtask

	task send_ctrl_reset;
		begin
			ctrl_r     <= 52'd0;
			ctrl_r_vld <= 1'b1;
			@(posedge clk);
			while (!ctrl_r_rdy) @(posedge clk);
			ctrl_r_vld <= 1'b0;
		end
	endtask

	task wait_pt_done;
		output [7:0] done_out;
		begin
			@(posedge clk);
			while (!(pt_done_s_vld && pt_done_s_rdy)) @(posedge clk);
			done_out = pt_done_s;
		end
	endtask

	task wait_pt_rdata;
		output [31:0] rdata_out;
		begin
			@(posedge clk);
			while (!(pt_rdata_s_vld && pt_rdata_s_rdy)) @(posedge clk);
			rdata_out = pt_rdata_s;
		end
	endtask

	task wait_frag;
		output [379:0] frag_out;
		begin
			@(posedge clk);
			while (!(frag_s_vld && frag_s_rdy)) @(posedge clk);
			frag_out = frag_s;
		end
	endtask

	task wait_fault;
		output [36:0] fault_out;
		begin
			@(posedge clk);
			while (!(fault_s_vld && fault_s_rdy)) @(posedge clk);
			fault_out = fault_s;
		end
	endtask

	task wait_amb_req;
		output [33:0] line_out;
		output        write_out;
		begin
			@(posedge clk);
			while (!(amb_req_valid && amb_req_ready)) @(posedge clk);
			line_out  = amb_req_line;
			write_out = amb_req_write;
		end
	endtask

	task pulse_amb_rsp;
		input err;
		begin
			amb_rsp_valid   <= 1'b1;
			amb_rsp_write   <= 1'b0;
			amb_rsp_tag     <= 8'd0;
			amb_rsp_rdata   <= 512'd0;
			amb_rsp_error   <= err;
			amb_rsp_nocache <= 1'b0;
			@(posedge clk);
			amb_rsp_valid   <= 1'b0;
		end
	endtask

	reg [7:0]   got_done;
	reg [31:0]  got_rdata;
	reg [379:0] got_frag;
	reg [36:0]  got_fault;
	reg [33:0]  got_line;
	reg         got_write;
	integer     i;

	initial begin
		err_cnt       = 0;
		rand_bp_en    = 1'b0;
		rst_n         = 1'b0;
		ctrl_r        = 52'd0;
		ctrl_r_vld    = 1'b0;
		abort_r       = 1'b0;
		abort_r_vld   = 1'b0;
		cs_kick_r     = 254'd0;
		cs_kick_r_vld = 1'b0;
		vl_r          = 43'd0;
		vl_r_vld      = 1'b0;
		fl_r          = 93'd0;
		fl_r_vld      = 1'b0;
		pt_req_r      = 15'd0;
		pt_req_r_vld  = 1'b0;
		tex_rsp_r     = 515'd0;
		tex_rsp_r_vld = 1'b0;
		amb_rsp_valid = 1'b0;
		amb_rsp_write = 1'b0;
		amb_rsp_tag   = 8'd0;
		amb_rsp_rdata = 512'd0;
		amb_rsp_error = 1'b0;
		amb_rsp_nocache = 1'b0;

		repeat (4) @(posedge clk);
		rst_n <= 1'b1;
		repeat (2) @(posedge clk);

		/* ----------------------------------------------------------------
		 * Test 1: PT write/done (vl_r) & FragLaunch -> FPU -> LDS -> FragExport
		 * -------------------------------------------------------------- */
		send_vl(2'd0, 8'h20, 32'h0, 1'b1);
		wait_pt_done(got_done);
		if (got_done !== 8'h02) fail_msg("T1 pt_done mismatch");

		/* Launch fragment with prim_id = 1.0f (0x3F800000) -> FPU FADD(1.0, 0.0) = 1.0f */
		send_fl(16'd8, 16'd4, 16'd2, 1'b1, 12'd3, 32'h3F80_0000);
		wait_frag(got_frag);
		if (got_frag[379:364] !== 16'd8) fail_msg("T1 frag x mismatch");
		if (got_frag[363:348] !== 16'd4) fail_msg("T1 frag y mismatch");
		if (got_frag[347:344] !== 4'hF)  fail_msg("T1 frag mask mismatch");
		if (got_frag[247:216] !== 32'h3F80_0000) fail_msg("T1 frag color mismatch");
		if (got_frag[215:184] !== 32'h0010_0000) fail_msg("T1 frag depth mismatch");
		if (got_frag[183:168] !== 16'd2) fail_msg("T1 frag seq mismatch");
		if (got_frag[167]     !== 1'b1)  fail_msg("T1 frag front mismatch");
		if (got_frag[166:155] !== 12'd3) fail_msg("T1 frag aux layer mismatch");

		/* Read PT special words 68 (LAYER=3) and 69 (VP_IDX=0) */
		send_pt_req(8'd0, 7'd68);
		wait_pt_rdata(got_rdata);
		if (got_rdata !== 32'd3) fail_msg("T1 pt_rdata LAYER mismatch");

		send_pt_req(8'd0, 7'd69);
		wait_pt_rdata(got_rdata);
		if (got_rdata !== 32'd0) fail_msg("T1 pt_rdata VP_IDX mismatch");

		/* ----------------------------------------------------------------
		 * Test 2: Valid cs_kick -> AMB D$ req + frag + AMB rsp + abort drain
		 * -------------------------------------------------------------- */
		send_cs_kick(10'd1, 10'd1, 10'd1, 32'h0000_2000);
		wait_amb_req(got_line, got_write);
		if (got_write !== 1'b0) fail_msg("T2 amb_req_write mismatch");
		if (got_line !== 34'h0000_0080) fail_msg("T2 amb_req_line mismatch");

		send_fl(16'd2, 16'd3, 16'd4, 1'b1, 12'd1, 32'h4000_0000);
		pulse_amb_rsp(1'b0);
		wait_frag(got_frag);
		if (got_frag[379:364] !== 16'd2) fail_msg("T2 frag x mismatch");
		if (got_frag[247:216] !== 32'h4000_0000) fail_msg("T2 frag color mismatch");

		send_abort(1'b1);
		wait_pt_done(got_done);
		if (got_done !== 8'h00) fail_msg("T2 abort pt_done clear mismatch");
		send_abort(1'b0);

		/* ----------------------------------------------------------------
		 * Test 3: Abort drain with in-flight AMB request
		 * -------------------------------------------------------------- */
		send_cs_kick(10'd2, 10'd4, 10'd2, 32'h0000_3000);
		wait_amb_req(got_line, got_write);
		if (got_line !== 34'h0000_00C0) fail_msg("T3 amb_req_line mismatch");
		send_abort(1'b1);
		wait_pt_done(got_done);
		send_abort(1'b0);
		repeat (3) @(posedge clk);
		pulse_amb_rsp(1'b0);
		repeat (3) @(posedge clk);

		/* Verify SU recovered cleanly */
		send_fl(16'd11, 16'd12, 16'd13, 1'b0, 12'd5, 32'h4040_0000);
		wait_frag(got_frag);
		if (got_frag[379:364] !== 16'd11) fail_msg("T3 recovery frag x mismatch");
		if (got_frag[247:216] !== 32'h4040_0000) fail_msg("T3 recovery color mismatch");

		/* ----------------------------------------------------------------
		 * Test 4: Invalid wg_size -> SuFault (kind=1, PC)
		 * -------------------------------------------------------------- */
		send_cs_kick(10'd0, 10'd1, 10'd1, 32'h0000_1040);
		wait_fault(got_fault);
		if (got_fault[36]    !== 1'b1)          fail_msg("T4 fault valid mismatch");
		if (got_fault[35:32] !== 4'd1)          fail_msg("T4 fault kind mismatch");
		if (got_fault[31:0]  !== 32'h0000_1040) fail_msg("T4 fault pc mismatch");

		/* 3D Z-axis overflow: 16 * 2 * 4 = 128 > 64 */
		send_cs_kick(10'd16, 10'd2, 10'd4, 32'h0000_1080);
		wait_fault(got_fault);
		if (got_fault[36]    !== 1'b1)          fail_msg("T4b fault valid mismatch");
		if (got_fault[35:32] !== 4'd1)          fail_msg("T4b fault kind mismatch");
		if (got_fault[31:0]  !== 32'h0000_1080) fail_msg("T4b fault pc mismatch");

		/* ----------------------------------------------------------------
		 * Test 5: Software reset via ctrl_r (core_rst_n=0)
		 * -------------------------------------------------------------- */
		send_ctrl_reset();
		wait_pt_done(got_done);
		if (got_done !== 8'h00) fail_msg("T5 sw reset pt_done mismatch");

		/* ----------------------------------------------------------------
		 * Test 6: Randomized Class E backpressure stress
		 * -------------------------------------------------------------- */
		rand_bp_en <= 1'b1;
		for (i = 0; i < 6; i = i + 1) begin
			send_vl(2'd0, {i[2:0], 5'd0}, 32'd0, 1'b1);
			wait_pt_done(got_done);

			send_fl(16'd20 + i[15:0], 16'd30 + i[15:0], i[15:0], 1'b1,
			        12'd7, 32'h3F80_0000);
			wait_frag(got_frag);
			if (got_frag[379:364] !== (16'd20 + i[15:0]))
				fail_msg("T6 frag x mismatch");
			if (got_frag[247:216] !== 32'h3F80_0000)
				fail_msg("T6 frag color mismatch");

			send_pt_req(8'd0, 7'd68);
			wait_pt_rdata(got_rdata);
			if (got_rdata !== 32'd7) fail_msg("T6 pt_rdata mismatch");
		end
		rand_bp_en <= 1'b0;
		repeat (4) @(posedge clk);

		if (err_cnt == 0) begin
			$display("PASS: tb_su all tests passed (%0d cycles)", cyc_cnt);
		end else begin
			$display("FAIL: tb_su failed with %0d errors", err_cnt);
		end
		$finish;
	end
endmodule

`default_nettype wire
