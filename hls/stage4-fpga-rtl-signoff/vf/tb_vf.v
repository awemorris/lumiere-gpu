/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * tb_vf: Self-checking latency-insensitive (Class E) Verilog-2005 testbench for atg_vf.
 *   - Randomized valid/ready backpressure on all output & AMB channels
 *   - Independent per-channel scoreboard monitors (order-checked, latency-independent)
 *   - Covers TRI_LIST, TRI_FAN, TRI_STRIP, vertex_offset/first_index fetch, and abort drain
 */

`timescale 1ns / 1ps
`default_nettype none

module tb_vf;
	localparam [3:0] TOPO_POINT_LIST = 4'd0;
	localparam [3:0] TOPO_TRI_LIST   = 4'd3;
	localparam [3:0] TOPO_TRI_STRIP  = 4'd4;
	localparam [3:0] TOPO_TRI_FAN    = 4'd5;
	localparam integer Q_DEPTH       = 64;

	reg          clk;
	reg          rst_n;
	reg  [51:0]  ctrl_r;
	reg          ctrl_r_vld;
	wire         ctrl_r_rdy;
	reg  [164:0] kick_r;
	reg          kick_r_vld;
	wire         kick_r_rdy;
	reg          abort_r;
	reg          abort_r_vld;
	wire         abort_r_rdy;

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

	wire [42:0]  vl_s;
	wire         vl_s_vld;
	reg          vl_s_rdy;
	wire [26:0]  prim_s;
	wire         prim_s_vld;
	reg          prim_s_rdy;
	wire         busy_s;
	wire         busy_s_vld;
	reg          busy_s_rdy;

	reg  [31:0]  lfsr;
	reg          bp_enable;
	integer      err_cnt;

	/* Scoreboard queues */
	reg  [42:0]  exp_vl_q   [0:Q_DEPTH-1];
	integer      exp_vl_wr, exp_vl_rd;
	reg  [26:0]  exp_prim_q [0:Q_DEPTH-1];
	integer      exp_prim_wr, exp_prim_rd;
	reg          exp_busy_q [0:Q_DEPTH-1];
	integer      exp_busy_wr, exp_busy_rd;

	/* Captured AMB requests */
	reg  [33:0]  got_req_line_q [0:Q_DEPTH-1];
	reg  [7:0]   got_req_tag_q  [0:Q_DEPTH-1];
	integer      got_req_wr, got_req_rd;

	atg_vf dut (
		.clk             (clk),
		.rst_n           (rst_n),
		.ctrl_r          (ctrl_r),
		.ctrl_r_vld      (ctrl_r_vld),
		.ctrl_r_rdy      (ctrl_r_rdy),
		.kick_r          (kick_r),
		.kick_r_vld      (kick_r_vld),
		.kick_r_rdy      (kick_r_rdy),
		.abort_r         (abort_r),
		.abort_r_vld     (abort_r_vld),
		.abort_r_rdy     (abort_r_rdy),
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
		.vl_s            (vl_s),
		.vl_s_vld        (vl_s_vld),
		.vl_s_rdy        (vl_s_rdy),
		.prim_s          (prim_s),
		.prim_s_vld      (prim_s_vld),
		.prim_s_rdy      (prim_s_rdy),
		.busy_s          (busy_s),
		.busy_s_vld      (busy_s_vld),
		.busy_s_rdy      (busy_s_rdy)
	);

	always #5 clk = ~clk;

	/* Randomized Class E backpressure generator */
	always @(posedge clk) begin
		if (!rst_n) begin
			lfsr          <= 32'hACE1_1337;
			amb_req_ready <= 1'b1;
			vl_s_rdy      <= 1'b1;
			prim_s_rdy    <= 1'b1;
			busy_s_rdy    <= 1'b1;
		end else begin
			lfsr <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
			if (bp_enable) begin
				amb_req_ready <= lfsr[0] | lfsr[4];
				vl_s_rdy      <= lfsr[1] | lfsr[5];
				prim_s_rdy    <= lfsr[2] | lfsr[6];
				busy_s_rdy    <= lfsr[3] | lfsr[7];
			end else begin
				amb_req_ready <= 1'b1;
				vl_s_rdy      <= 1'b1;
				prim_s_rdy    <= 1'b1;
				busy_s_rdy    <= 1'b1;
			end
		end
	end

	/* Independent output monitors */
	always @(posedge clk) begin
		if (rst_n) begin
			if (amb_req_valid && amb_req_ready) begin
				if (amb_req_write !== 1'b0) begin
					$display("FAIL @%0t: unexpected amb_req_write=1", $time);
					err_cnt = err_cnt + 1;
				end
				got_req_line_q[got_req_wr] = amb_req_line;
				got_req_tag_q[got_req_wr]  = amb_req_tag;
				got_req_wr                 = got_req_wr + 1;
			end
			if (vl_s_vld && vl_s_rdy) begin
				if (exp_vl_rd >= exp_vl_wr) begin
					$display("FAIL @%0t: unexpected vl_s=%h", $time, vl_s);
					err_cnt = err_cnt + 1;
				end else if (vl_s !== exp_vl_q[exp_vl_rd]) begin
					$display("FAIL @%0t: vl_s={warp=%0d,slot=%0d,data=0x%08h,go=%b} exp={%0d,%0d,0x%08h,%b}",
					         $time, vl_s[42:41], vl_s[40:33], vl_s[32:1], vl_s[0],
					         exp_vl_q[exp_vl_rd][42:41], exp_vl_q[exp_vl_rd][40:33],
					         exp_vl_q[exp_vl_rd][32:1], exp_vl_q[exp_vl_rd][0]);
					err_cnt = err_cnt + 1;
				end
				exp_vl_rd = exp_vl_rd + 1;
			end
			if (prim_s_vld && prim_s_rdy) begin
				if (exp_prim_rd >= exp_prim_wr) begin
					$display("FAIL @%0t: unexpected prim_s=%h", $time, prim_s);
					err_cnt = err_cnt + 1;
				end else if (prim_s !== exp_prim_q[exp_prim_rd]) begin
					$display("FAIL @%0t: prim_s={v0=%0d,v1=%0d,v2=%0d,kind=%0d,last=%b} exp={%0d,%0d,%0d,%0d,%b}",
					         $time, prim_s[26:19], prim_s[18:11], prim_s[10:3], prim_s[2:1], prim_s[0],
					         exp_prim_q[exp_prim_rd][26:19], exp_prim_q[exp_prim_rd][18:11],
					         exp_prim_q[exp_prim_rd][10:3], exp_prim_q[exp_prim_rd][2:1],
					         exp_prim_q[exp_prim_rd][0]);
					err_cnt = err_cnt + 1;
				end
				exp_prim_rd = exp_prim_rd + 1;
			end
			if (busy_s_vld && busy_s_rdy) begin
				if (exp_busy_rd >= exp_busy_wr) begin
					$display("FAIL @%0t: unexpected busy_s=%b", $time, busy_s);
					err_cnt = err_cnt + 1;
				end else if (busy_s !== exp_busy_q[exp_busy_rd]) begin
					$display("FAIL @%0t: busy_s=%b expected=%b",
					         $time, busy_s, exp_busy_q[exp_busy_rd]);
					err_cnt = err_cnt + 1;
				end
				exp_busy_rd = exp_busy_rd + 1;
			end
		end
	end

	task automatic push_vl;
		input [1:0]  warp;
		input [7:0]  slot;
		input [31:0] data;
		input        go;
		begin
			exp_vl_q[exp_vl_wr] = {warp, slot, data, go};
			exp_vl_wr = exp_vl_wr + 1;
		end
	endtask

	task automatic push_prim;
		input [7:0] v0;
		input [7:0] v1;
		input [7:0] v2;
		input [1:0] kind;
		input       last;
		begin
			exp_prim_q[exp_prim_wr] = {v0, v1, v2, kind, last};
			exp_prim_wr = exp_prim_wr + 1;
		end
	endtask

	task automatic push_busy;
		input val;
		begin
			exp_busy_q[exp_busy_wr] = val;
			exp_busy_wr = exp_busy_wr + 1;
		end
	endtask

	task automatic send_ctrl;
		input        we;
		input [9:0]  idx;
		input [31:0] wdata;
		input [7:0]  ctrl_bits;
		input        core_rst_n;
		begin
			ctrl_r     <= {we, idx, wdata, ctrl_bits, core_rst_n};
			ctrl_r_vld <= 1'b1;
			@(posedge clk);
			while (!(ctrl_r_vld && ctrl_r_rdy)) @(posedge clk);
			ctrl_r_vld <= 1'b0;
		end
	endtask

	task automatic send_kick;
		input [31:0] index_count;
		input [31:0] instance_count;
		input [31:0] first_index;
		input [31:0] vertex_offset;
		input [31:0] first_instance;
		input        indexed;
		input [3:0]  topology;
		begin
			kick_r     <= {index_count, instance_count, first_index,
			               vertex_offset, first_instance, indexed, topology};
			kick_r_vld <= 1'b1;
			@(posedge clk);
			while (!(kick_r_vld && kick_r_rdy)) @(posedge clk);
			kick_r_vld <= 1'b0;
		end
	endtask

	task automatic send_abort;
		input val;
		begin
			abort_r     <= val;
			abort_r_vld <= 1'b1;
			@(posedge clk);
			while (!(abort_r_vld && abort_r_rdy)) @(posedge clk);
			abort_r_vld <= 1'b0;
		end
	endtask

	task automatic send_amb_rsp;
		input [7:0]   tag;
		input [511:0] rdata;
		input         err;
		begin
			amb_rsp_valid   <= 1'b1;
			amb_rsp_write   <= 1'b0;
			amb_rsp_tag     <= tag;
			amb_rsp_rdata   <= rdata;
			amb_rsp_error   <= err;
			amb_rsp_nocache <= 1'b0;
			@(posedge clk);
			while (!amb_rsp_valid) @(posedge clk);
			amb_rsp_valid   <= 1'b0;
		end
	endtask

	task automatic wait_and_respond_fetch;
		input [33:0]  exp_line;
		input [7:0]   exp_slot;
		input [511:0] rdata;
		reg   [7:0]   tag;
		begin
			while (got_req_rd >= got_req_wr) @(posedge clk);
			if (got_req_line_q[got_req_rd] !== exp_line ||
			    got_req_tag_q[got_req_rd]  !== exp_slot) begin
				$display("FAIL @%0t: amb_req={line=0x%09h,tag=%0d} exp={0x%09h,%0d}",
				         $time, got_req_line_q[got_req_rd], got_req_tag_q[got_req_rd],
				         exp_line, exp_slot);
				err_cnt = err_cnt + 1;
			end
			tag        = got_req_tag_q[got_req_rd];
			got_req_rd = got_req_rd + 1;
			send_amb_rsp(tag, rdata, 1'b0);
		end
	endtask

	task automatic wait_queues_empty;
		begin
			while (exp_vl_rd < exp_vl_wr ||
			       exp_prim_rd < exp_prim_wr ||
			       exp_busy_rd < exp_busy_wr) begin
				@(posedge clk);
			end
		end
	endtask

	reg [7:0]   abort_tag;
	reg [511:0] line_data;

	initial begin
		clk             = 1'b0;
		rst_n           = 1'b0;
		ctrl_r          = 52'd0;
		ctrl_r_vld      = 1'b0;
		kick_r          = 165'd0;
		kick_r_vld      = 1'b0;
		abort_r         = 1'b0;
		abort_r_vld     = 1'b0;
		amb_rsp_valid   = 1'b0;
		amb_rsp_write   = 1'b0;
		amb_rsp_tag     = 8'd0;
		amb_rsp_rdata   = 512'd0;
		amb_rsp_error   = 1'b0;
		amb_rsp_nocache = 1'b0;
		bp_enable       = 1'b1;
		err_cnt         = 0;
		exp_vl_wr       = 0;
		exp_vl_rd       = 0;
		exp_prim_wr     = 0;
		exp_prim_rd     = 0;
		exp_busy_wr     = 0;
		exp_busy_rd     = 0;
		got_req_wr      = 0;
		got_req_rd      = 0;

		repeat (4) @(posedge clk);
		rst_n <= 1'b1;
		repeat (2) @(posedge clk);

		/* Configure vb_base = 0x8000_0000 via StatePipe idx 0x10 */
		send_ctrl(1'b1, 10'h010, 32'h8000_0000, 8'h00, 1'b1);

		/* 1. Non-multiple TRI_LIST index_count=4 -> 1 triangle (slots 0,1,2) */
		line_data = {384'd0, 32'h1111_0002, 96'd0, 32'h1111_0001, 96'd0, 32'h1111_0000};
		push_busy(1'b1);
		push_vl(2'd0, 8'd0, 32'h1111_0000, 1'b0);
		push_vl(2'd0, 8'd1, 32'h1111_0001, 1'b0);
		push_vl(2'd0, 8'd2, 32'h1111_0002, 1'b1);
		push_prim(8'd0, 8'd1, 8'd2, 2'd2, 1'b1);
		push_busy(1'b0);
		send_kick(32'd4, 32'd1, 32'd0, 32'd0, 32'd0, 1'b0, TOPO_TRI_LIST);
		wait_and_respond_fetch(34'h00_2000_000, 8'd0, line_data);
		wait_and_respond_fetch(34'h00_2000_000, 8'd1, line_data);
		wait_and_respond_fetch(34'h00_2000_000, 8'd2, line_data);
		wait_queues_empty();

		/* 2. 4-vertex TOPO_TRI_FAN -> tri0(4,5,3), tri1(5,6,3) */
		push_busy(1'b1);
		push_vl(2'd0, 8'd3, 32'd0, 1'b0);
		push_vl(2'd0, 8'd4, 32'd0, 1'b0);
		push_vl(2'd0, 8'd5, 32'd0, 1'b1);
		push_prim(8'd4, 8'd5, 8'd3, 2'd2, 1'b0);
		push_vl(2'd0, 8'd6, 32'd0, 1'b1);
		push_prim(8'd5, 8'd6, 8'd3, 2'd2, 1'b1);
		push_busy(1'b0);
		send_kick(32'd4, 32'd1, 32'd0, 32'd0, 32'd0, 1'b0, TOPO_TRI_FAN);
		wait_and_respond_fetch(34'h00_2000_000, 8'd3, 512'd0);
		wait_and_respond_fetch(34'h00_2000_000, 8'd4, 512'd0);
		wait_and_respond_fetch(34'h00_2000_000, 8'd5, 512'd0);
		wait_and_respond_fetch(34'h00_2000_000, 8'd6, 512'd0);
		wait_queues_empty();

		/* 3. 4-vertex TOPO_TRI_STRIP -> tri0(7,8,9), tri1(8,10,9) */
		push_busy(1'b1);
		push_vl(2'd0, 8'd7,  32'd0, 1'b0);
		push_vl(2'd0, 8'd8,  32'd0, 1'b0);
		push_vl(2'd0, 8'd9,  32'd0, 1'b1);
		push_prim(8'd7, 8'd8, 8'd9, 2'd2, 1'b0);
		push_vl(2'd0, 8'd10, 32'd0, 1'b1);
		push_prim(8'd8, 8'd10, 8'd9, 2'd2, 1'b1);
		push_busy(1'b0);
		send_kick(32'd4, 32'd1, 32'd0, 32'd0, 32'd0, 1'b0, TOPO_TRI_STRIP);
		wait_and_respond_fetch(34'h00_2000_000, 8'd7,  512'd0);
		wait_and_respond_fetch(34'h00_2000_000, 8'd8,  512'd0);
		wait_and_respond_fetch(34'h00_2000_000, 8'd9,  512'd0);
		wait_and_respond_fetch(34'h00_2000_000, 8'd10, 512'd0);
		wait_queues_empty();

		/* 4. POINT_LIST with first_index=5, vertex_offset=-2 -> base_v=3 (byte_off=48) */
		line_data = {96'd0, 32'hDEAD_BEEF, 384'd0};
		push_busy(1'b1);
		push_vl(2'd0, 8'd11, 32'hDEAD_BEEF, 1'b1);
		push_prim(8'd11, 8'd0, 8'd0, 2'd0, 1'b1);
		push_busy(1'b0);
		send_kick(32'd1, 32'd1, 32'd5, 32'hFFFF_FFFE, 32'd0, 1'b0, TOPO_POINT_LIST);
		wait_and_respond_fetch(34'h00_2000_000, 8'd11, line_data);
		wait_queues_empty();

		/* 5. Abort drain with in-flight AMB response */
		push_busy(1'b1);
		send_kick(32'd3, 32'd1, 32'd0, 32'd0, 32'd0, 1'b0, TOPO_TRI_LIST);
		while (got_req_rd >= got_req_wr) @(posedge clk);
		abort_tag  = got_req_tag_q[got_req_rd];
		got_req_rd = got_req_rd + 1;
		repeat (3) @(posedge clk);
		send_abort(1'b1);
		repeat (4) @(posedge clk);
		if (exp_busy_rd < exp_busy_wr) begin
			/* Wait for busy=1 to finish if still backpressured, then verify busy=0 hasn't arrived */
			while (exp_busy_rd < exp_busy_wr) @(posedge clk);
		end
		if (busy_s_vld || vl_s_vld || prim_s_vld) begin
			$display("FAIL @%0t: premature output during ST_ABORT_DRAIN", $time);
			err_cnt = err_cnt + 1;
		end
		push_busy(1'b0);
		send_amb_rsp(abort_tag, 512'd0, 1'b0);
		wait_queues_empty();

		/* 6. Recovery check after abort: pt_slot resets to 0 */
		push_busy(1'b1);
		push_vl(2'd0, 8'd0, 32'd0, 1'b1);
		push_prim(8'd0, 8'd0, 8'd0, 2'd0, 1'b1);
		push_busy(1'b0);
		send_kick(32'd1, 32'd1, 32'd0, 32'd0, 32'd0, 1'b0, TOPO_POINT_LIST);
		wait_and_respond_fetch(34'h00_2000_000, 8'd0, 512'd0);
		wait_queues_empty();

		repeat (4) @(posedge clk);
		if (err_cnt == 0) begin
			$display("PASS: tb_vf all 6 tests passed");
		end else begin
			$display("FAIL: tb_vf %0d error(s)", err_cnt);
			$fatal(1);
		end
		$finish;
	end

	/* Watchdog timeout */
	initial begin
		#500000;
		$display("FAIL: tb_vf timeout (vl %0d/%0d, prim %0d/%0d, busy %0d/%0d, req %0d/%0d)",
		         exp_vl_rd, exp_vl_wr, exp_prim_rd, exp_prim_wr,
		         exp_busy_rd, exp_busy_wr, got_req_rd, got_req_wr);
		$fatal(1);
	end
endmodule

`default_nettype wire
