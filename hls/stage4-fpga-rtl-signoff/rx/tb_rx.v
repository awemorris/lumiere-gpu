/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * tb_rx: Self-checking Class E (valid/ready) Verilog-2005 testbench for atg_rx.
 *   Covers rx.x unit tests:
 *     1. Primitive-to-fragment launch & signed hw_mul (LAT=2)
 *     2. Negative coordinates inside guard band
 *     3. Guard-band culling & last=1 prim_id reset
 *     4. Guard-band boundary values (-2048, +2047 pass; -2049, +2048 cull)
 *     5. Abort drain with in-flight PT read
 *     6. Software reset via ctrl_r (core_rst_n=0)
 *     7. Randomized Class E backpressure stress
 */

`timescale 1ns / 1ps
`default_nettype none

module tb_rx;
	reg         clk;
	reg         rst_n;

	reg  [51:0] ctrl_r;
	reg         ctrl_r_vld;
	wire        ctrl_r_rdy;

	reg  [26:0] prim_r;
	reg         prim_r_vld;
	wire        prim_r_rdy;

	reg         abort_r;
	reg         abort_r_vld;
	wire        abort_r_rdy;

	wire [14:0] pt_req_s;
	wire        pt_req_s_vld;
	reg         pt_req_s_rdy;

	reg  [31:0] pt_rdata_r;
	reg         pt_rdata_r_vld;
	wire        pt_rdata_r_rdy;

	wire [23:0] ord_s;
	wire        ord_s_vld;
	reg         ord_s_rdy;

	wire [92:0] fl_s;
	wire        fl_s_vld;
	reg         fl_s_rdy;

	wire        busy_s;
	wire        busy_s_vld;
	reg         busy_s_rdy;

	atg_rx u_dut (
		.clk            (clk),
		.rst_n          (rst_n),
		.ctrl_r         (ctrl_r),
		.ctrl_r_vld     (ctrl_r_vld),
		.ctrl_r_rdy     (ctrl_r_rdy),
		.prim_r         (prim_r),
		.prim_r_vld     (prim_r_vld),
		.prim_r_rdy     (prim_r_rdy),
		.abort_r        (abort_r),
		.abort_r_vld    (abort_r_vld),
		.abort_r_rdy    (abort_r_rdy),
		.pt_req_s       (pt_req_s),
		.pt_req_s_vld   (pt_req_s_vld),
		.pt_req_s_rdy   (pt_req_s_rdy),
		.pt_rdata_r     (pt_rdata_r),
		.pt_rdata_r_vld (pt_rdata_r_vld),
		.pt_rdata_r_rdy (pt_rdata_r_rdy),
		.ord_s          (ord_s),
		.ord_s_vld      (ord_s_vld),
		.ord_s_rdy      (ord_s_rdy),
		.fl_s           (fl_s),
		.fl_s_vld       (fl_s_vld),
		.fl_s_rdy       (fl_s_rdy),
		.busy_s         (busy_s),
		.busy_s_vld     (busy_s_vld),
		.busy_s_rdy     (busy_s_rdy)
	);

	initial clk = 1'b0;
	always #5 clk = ~clk;

	/* LFSR for randomized Class E backpressure */
	reg        rand_bp_en;
	reg [15:0] lfsr;
	always @(posedge clk) begin
		if (!rst_n) begin
			lfsr         <= 16'hACE1;
			pt_req_s_rdy <= 1'b1;
			ord_s_rdy    <= 1'b1;
			fl_s_rdy     <= 1'b1;
			busy_s_rdy   <= 1'b1;
		end else begin
			lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
			if (rand_bp_en) begin
				pt_req_s_rdy <= lfsr[0] | lfsr[4];
				ord_s_rdy    <= lfsr[1] | lfsr[5];
				fl_s_rdy     <= lfsr[2] | lfsr[6];
				busy_s_rdy   <= lfsr[3] | lfsr[7];
			end else begin
				pt_req_s_rdy <= 1'b1;
				ord_s_rdy    <= 1'b1;
				fl_s_rdy     <= 1'b1;
				busy_s_rdy   <= 1'b1;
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

	task send_prim;
		input [7:0] vtx0;
		input [7:0] vtx1;
		input [7:0] vtx2;
		input [1:0] kind;
		input       last;
		begin
			prim_r     <= {vtx0, vtx1, vtx2, kind, last};
			prim_r_vld <= 1'b1;
			@(posedge clk);
			while (!prim_r_rdy) @(posedge clk);
			prim_r_vld <= 1'b0;
		end
	endtask

	task send_pt_rdata;
		input [15:0] qx;
		input [15:0] qy;
		begin
			pt_rdata_r     <= {qy, qx};
			pt_rdata_r_vld <= 1'b1;
			@(posedge clk);
			while (!pt_rdata_r_rdy) @(posedge clk);
			pt_rdata_r_vld <= 1'b0;
		end
	endtask

	task send_ctrl_rst;
		input core_rst_n;
		begin
			ctrl_r     <= {1'b0, 10'd0, 32'd0, 8'd0, core_rst_n};
			ctrl_r_vld <= 1'b1;
			@(posedge clk);
			while (!ctrl_r_rdy) @(posedge clk);
			ctrl_r_vld <= 1'b0;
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

	task expect_busy;
		input exp_b;
		begin
			@(posedge clk);
			while (!busy_s_vld || !busy_s_rdy) @(posedge clk);
			if (busy_s !== exp_b) begin
				$display("FAIL: busy_s=%b expected %b at t=%0t", busy_s, exp_b, $time);
				err_cnt = err_cnt + 1;
			end
		end
	endtask

	task expect_pt_req;
		input [7:0] exp_idx;
		input [6:0] exp_word;
		begin
			@(posedge clk);
			while (!pt_req_s_vld || !pt_req_s_rdy) @(posedge clk);
			if (pt_req_s !== {exp_idx, exp_word}) begin
				$display("FAIL: pt_req_s=%h expected %h at t=%0t",
					pt_req_s, {exp_idx, exp_word}, $time);
				err_cnt = err_cnt + 1;
			end
		end
	endtask

	task run_frag_pass_case;
		input [7:0]  vtx0;
		input        last;
		input [15:0] qx;
		input [15:0] qy;
		input [15:0] exp_seq;
		input [31:0] exp_prim_id;
		reg          got_busy1;
		reg          got_pt_req;
		reg          sent_pt_rsp;
		reg          got_ord;
		reg          got_fl;
		reg          got_busy0;
		begin
			got_busy1   = 1'b0;
			got_pt_req  = 1'b0;
			sent_pt_rsp = 1'b0;
			got_ord     = 1'b0;
			got_fl      = 1'b0;
			got_busy0   = 1'b0;

			send_prim(vtx0, 8'd1, 8'd2, 2'd2, last);
			while (!got_busy1 || !got_pt_req || !got_ord || !got_fl || !got_busy0) begin
				@(posedge clk);
				if (busy_s_vld && busy_s_rdy) begin
					if (!got_busy1) begin
						if (busy_s !== 1'b1)
							fail_msg("Expected busy_s=1 on kick");
						got_busy1 = 1'b1;
					end else if (!got_busy0) begin
						if (busy_s !== 1'b0)
							fail_msg("Expected busy_s=0 on frag launch");
						got_busy0 = 1'b1;
					end else begin
						fail_msg("Unexpected extra busy_s event");
					end
				end
				if (pt_req_s_vld && pt_req_s_rdy) begin
					if (pt_req_s !== {vtx0, 7'd0}) begin
						$display("FAIL: pt_req_s=%h expected %h at t=%0t",
							pt_req_s, {vtx0, 7'd0}, $time);
						err_cnt = err_cnt + 1;
					end
					got_pt_req = 1'b1;
				end
				if (got_busy1 && got_pt_req && !sent_pt_rsp) begin
					send_pt_rdata(qx, qy);
					sent_pt_rsp = 1'b1;
				end
				if (ord_s_vld && ord_s_rdy) begin
					if (ord_s !== {exp_seq, 8'h00}) begin
						$display("FAIL: ord_s=%h expected %h at t=%0t",
							ord_s, {exp_seq, 8'h00}, $time);
						err_cnt = err_cnt + 1;
					end
					got_ord = 1'b1;
				end
				if (fl_s_vld && fl_s_rdy) begin
					if (fl_s !== {qx, qy, exp_seq, 1'b1, 12'h000, exp_prim_id}) begin
						$display("FAIL: fl_s=%h expected %h at t=%0t",
							fl_s, {qx, qy, exp_seq, 1'b1, 12'h000, exp_prim_id}, $time);
						err_cnt = err_cnt + 1;
					end
					got_fl = 1'b1;
				end
			end
		end
	endtask

	task run_cull_case;
		input [7:0]  vtx0;
		input        last;
		input [15:0] qx;
		input [15:0] qy;
		reg          got_busy1;
		reg          got_pt_req;
		reg          sent_pt_rsp;
		reg          got_busy0;
		begin
			got_busy1   = 1'b0;
			got_pt_req  = 1'b0;
			sent_pt_rsp = 1'b0;
			got_busy0   = 1'b0;

			send_prim(vtx0, 8'd1, 8'd2, 2'd2, last);
			while (!got_busy1 || !got_pt_req || !got_busy0) begin
				@(posedge clk);
				if (ord_s_vld || fl_s_vld)
					fail_msg("Unexpected ord_s/fl_s on culled primitive");
				if (busy_s_vld && busy_s_rdy) begin
					if (!got_busy1) begin
						if (busy_s !== 1'b1)
							fail_msg("Expected busy_s=1 on cull kick");
						got_busy1 = 1'b1;
					end else if (!got_busy0) begin
						if (busy_s !== 1'b0)
							fail_msg("Expected busy_s=0 on culled primitive");
						got_busy0 = 1'b1;
					end else begin
						fail_msg("Unexpected extra busy_s event on cull");
					end
				end
				if (pt_req_s_vld && pt_req_s_rdy) begin
					if (pt_req_s !== {vtx0, 7'd0}) begin
						$display("FAIL: pt_req_s=%h expected %h at t=%0t",
							pt_req_s, {vtx0, 7'd0}, $time);
						err_cnt = err_cnt + 1;
					end
					got_pt_req = 1'b1;
				end
				if (got_busy1 && got_pt_req && !sent_pt_rsp) begin
					send_pt_rdata(qx, qy);
					sent_pt_rsp = 1'b1;
				end
			end
		end
	endtask

	integer k;

	initial begin
		err_cnt        = 0;
		rand_bp_en     = 1'b0;
		rst_n          = 1'b0;
		ctrl_r         = 52'd0;
		ctrl_r_vld     = 1'b0;
		prim_r         = 27'd0;
		prim_r_vld     = 1'b0;
		abort_r        = 1'b0;
		abort_r_vld    = 1'b0;
		pt_rdata_r     = 32'd0;
		pt_rdata_r_vld = 1'b0;

		repeat (5) @(posedge clk);
		rst_n = 1'b1;
		repeat (2) @(posedge clk);

		/* Test 1: rx.x prim-to-frag (x=16, y=32, last=0) -> seq=0, prim_id=0 */
		run_frag_pass_case(8'd0, 1'b0, 16'd16, 16'd32, 16'd0, 32'd0);

		/* Test 2: Negative coords inside guard band (x=-200, y=-100) -> seq=1, prim_id=1 */
		run_frag_pass_case(8'd1, 1'b0, -16'sd200, -16'sd100, 16'd1, 32'd1);

		/* Test 3: rx.x guard-band cull (x=3000, last=1) resets prim_id, preserves seq */
		run_cull_case(8'd3, 1'b1, 16'd3000, 16'd0);
		run_frag_pass_case(8'd4, 1'b0, 16'd10, 16'd20, 16'd2, 32'd0);

		/* Test 4: Guard-band exact boundary values */
		run_frag_pass_case(8'd5, 1'b0, -16'sd2048, 16'sd2047, 16'd3, 32'd1);
		run_cull_case(8'd6, 1'b0, -16'sd2049, 16'sd0);
		run_cull_case(8'd7, 1'b1, 16'sd0, 16'sd2048);

		/* Test 5: Abort drain while PT read is in-flight */
		send_prim(8'd8, 8'd1, 8'd2, 2'd2, 1'b0);
		expect_busy(1'b1);
		expect_pt_req(8'd8, 7'd0);
		send_abort(1'b1);
		repeat (3) @(posedge clk);
		if (busy_s_vld)
			fail_msg("busy_s_vld asserted before pending PT read drained");
		send_pt_rdata(16'd100, 16'd100);
		expect_busy(1'b0);
		/* After abort, seq_cnt and prim_id are reset to 0 */
		run_frag_pass_case(8'd9, 1'b0, 16'd50, 16'd60, 16'd0, 32'd0);

		/* Test 6: Software reset via ctrl_r (core_rst_n=0) */
		send_prim(8'd10, 8'd1, 8'd2, 2'd2, 1'b0);
		expect_busy(1'b1);
		expect_pt_req(8'd10, 7'd0);
		send_ctrl_rst(1'b0);
		expect_busy(1'b0);
		/* Drain stale PT response if any and verify reset state */
		send_pt_rdata(16'd1, 16'd1);
		repeat (2) @(posedge clk);

		/* Test 7: Randomized Class E backpressure stress */
		rand_bp_en = 1'b1;
		for (k = 0; k < 8; k = k + 1) begin
			if ((k % 3) == 2)
				run_cull_case(k[7:0], 1'b1, 16'd2500, 16'd0);
			else
				run_frag_pass_case(k[7:0], 1'b0, 16'd10 + k[15:0], -16'sd20,
					k[15:0] - (k / 3), k[31:0] % 3);
		end
		rand_bp_en = 1'b0;

		repeat (5) @(posedge clk);
		if (err_cnt == 0)
			$display("PASS: tb_rx all tests passed!");
		else
			$display("FAIL: tb_rx finished with %0d error(s)", err_cnt);
		$finish;
	end
endmodule

`default_nettype wire
