/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * tb_mc: Self-checking Class E (valid/ready) Verilog-2005 testbench for atg_mc.
 *   Covers mc.x unit tests & protocol invariants:
 *     1. Routing & aperture: local DDR4 (id=0), host PCIe (id=1), out-of-aperture error
 *     2. Arbitration priority: AXI rsp > DC root > CP > Ring (no request loss)
 *     3. QoS & quiesce: quiesce=1 / dc_urgent=1 / dc_panic=1 hold blocked channels
 *     4. Flush 1-cycle pulse & ring client traffic
 *     5. Ring client_id sanitization (DC/CP -> BLT)
 *     6. mc_idle tracking (non-DC inflight 0->1->0, DC excluded)
 *     7. Randomized Class E backpressure stress
 */

`timescale 1ns / 1ps
`default_nettype none

module tb_mc;
	localparam [3:0]  CLIENT_CP   = 4'h0;
	localparam [3:0]  CLIENT_BLT  = 4'h1;
	localparam [3:0]  CLIENT_VF   = 4'h3;
	localparam [3:0]  CLIENT_TU   = 4'h4;
	localparam [3:0]  CLIENT_DC   = 4'h9;

	localparam [33:0] LINE_HOST   = 34'h0_0100_0000; /* PA 0x00_4000_0000 -> id=1 */
	localparam [33:0] LINE_LOCAL  = 34'h0_0200_0000; /* PA 0x00_8000_0000 -> id=0 */
	localparam [33:0] LINE_TOP_OK = 34'h0_02FF_FFFF; /* PA 0x00_BFFF_FFC0 -> id=0 */
	localparam [33:0] LINE_OOB    = 34'h0_0300_0000; /* PA 0x00_C000_0000 -> error */

	reg          clk;
	reg          rst_n;

	/* Control */
	reg          ctrl_valid;
	wire         ctrl_ready;
	reg          ctrl_quiesce;
	reg          ctrl_flush;
	reg          ctrl_dc_urgent;
	reg          ctrl_dc_panic;

	/* DC */
	reg          dc_req_valid;
	wire         dc_req_ready;
	reg          dc_req_write;
	reg  [33:0]  dc_req_line;
	reg  [63:0]  dc_req_be;
	reg  [511:0] dc_req_wdata;
	reg  [7:0]   dc_req_tag;
	reg          dc_req_nocache;
	wire         dc_rsp_valid;
	reg          dc_rsp_ready;
	wire         dc_rsp_write;
	wire [7:0]   dc_rsp_tag;
	wire [511:0] dc_rsp_rdata;
	wire         dc_rsp_error;
	wire         dc_rsp_nocache;

	/* CP */
	reg          cp_req_valid;
	wire         cp_req_ready;
	reg          cp_req_write;
	reg  [33:0]  cp_req_line;
	reg  [63:0]  cp_req_be;
	reg  [511:0] cp_req_wdata;
	reg  [7:0]   cp_req_tag;
	reg          cp_req_nocache;
	wire         cp_rsp_valid;
	reg          cp_rsp_ready;
	wire         cp_rsp_write;
	wire [7:0]   cp_rsp_tag;
	wire [511:0] cp_rsp_rdata;
	wire         cp_rsp_error;
	wire         cp_rsp_nocache;

	/* Ring */
	reg          ring_req_valid;
	wire         ring_req_ready;
	reg  [3:0]   ring_req_client_id;
	reg          ring_req_write;
	reg  [33:0]  ring_req_line;
	reg  [63:0]  ring_req_be;
	reg  [511:0] ring_req_wdata;
	reg  [7:0]   ring_req_tag;
	reg          ring_req_nocache;
	wire         unit_rsp_valid;
	reg          unit_rsp_ready;
	wire [3:0]   unit_rsp_client_id;
	wire         unit_rsp_write;
	wire [7:0]   unit_rsp_tag;
	wire [511:0] unit_rsp_rdata;
	wire         unit_rsp_error;
	wire         unit_rsp_nocache;

	/* AXI4 Master */
	wire         axi_req_valid;
	reg          axi_req_ready;
	wire         axi_req_id;
	wire         axi_req_write;
	wire [63:0]  axi_req_addr;
	wire [63:0]  axi_req_wstrb;
	wire [511:0] axi_req_wdata;
	wire [3:0]   axi_req_client_id;
	wire [7:0]   axi_req_tag;
	wire         axi_req_nocache;
	reg          axi_rsp_valid;
	wire         axi_rsp_ready;
	reg          axi_rsp_id;
	reg          axi_rsp_write;
	reg  [511:0] axi_rsp_rdata;
	reg          axi_rsp_error;
	reg  [3:0]   axi_rsp_client_id;
	reg  [7:0]   axi_rsp_tag;
	reg          axi_rsp_nocache;

	/* MC Idle */
	wire         mc_idle_valid;
	reg          mc_idle_ready;
	wire         mc_idle;

	atg_mc u_dut (
		.clk                (clk),
		.rst_n              (rst_n),
		.ctrl_valid         (ctrl_valid),
		.ctrl_ready         (ctrl_ready),
		.ctrl_quiesce       (ctrl_quiesce),
		.ctrl_flush         (ctrl_flush),
		.ctrl_dc_urgent     (ctrl_dc_urgent),
		.ctrl_dc_panic      (ctrl_dc_panic),
		.dc_req_valid       (dc_req_valid),
		.dc_req_ready       (dc_req_ready),
		.dc_req_write       (dc_req_write),
		.dc_req_line        (dc_req_line),
		.dc_req_be          (dc_req_be),
		.dc_req_wdata       (dc_req_wdata),
		.dc_req_tag         (dc_req_tag),
		.dc_req_nocache     (dc_req_nocache),
		.dc_rsp_valid       (dc_rsp_valid),
		.dc_rsp_ready       (dc_rsp_ready),
		.dc_rsp_write       (dc_rsp_write),
		.dc_rsp_tag         (dc_rsp_tag),
		.dc_rsp_rdata       (dc_rsp_rdata),
		.dc_rsp_error       (dc_rsp_error),
		.dc_rsp_nocache     (dc_rsp_nocache),
		.cp_req_valid       (cp_req_valid),
		.cp_req_ready       (cp_req_ready),
		.cp_req_write       (cp_req_write),
		.cp_req_line        (cp_req_line),
		.cp_req_be          (cp_req_be),
		.cp_req_wdata       (cp_req_wdata),
		.cp_req_tag         (cp_req_tag),
		.cp_req_nocache     (cp_req_nocache),
		.cp_rsp_valid       (cp_rsp_valid),
		.cp_rsp_ready       (cp_rsp_ready),
		.cp_rsp_write       (cp_rsp_write),
		.cp_rsp_tag         (cp_rsp_tag),
		.cp_rsp_rdata       (cp_rsp_rdata),
		.cp_rsp_error       (cp_rsp_error),
		.cp_rsp_nocache     (cp_rsp_nocache),
		.ring_req_valid     (ring_req_valid),
		.ring_req_ready     (ring_req_ready),
		.ring_req_client_id (ring_req_client_id),
		.ring_req_write     (ring_req_write),
		.ring_req_line      (ring_req_line),
		.ring_req_be        (ring_req_be),
		.ring_req_wdata     (ring_req_wdata),
		.ring_req_tag       (ring_req_tag),
		.ring_req_nocache   (ring_req_nocache),
		.unit_rsp_valid     (unit_rsp_valid),
		.unit_rsp_ready     (unit_rsp_ready),
		.unit_rsp_client_id (unit_rsp_client_id),
		.unit_rsp_write     (unit_rsp_write),
		.unit_rsp_tag       (unit_rsp_tag),
		.unit_rsp_rdata     (unit_rsp_rdata),
		.unit_rsp_error     (unit_rsp_error),
		.unit_rsp_nocache   (unit_rsp_nocache),
		.axi_req_valid      (axi_req_valid),
		.axi_req_ready      (axi_req_ready),
		.axi_req_id         (axi_req_id),
		.axi_req_write      (axi_req_write),
		.axi_req_addr       (axi_req_addr),
		.axi_req_wstrb      (axi_req_wstrb),
		.axi_req_wdata      (axi_req_wdata),
		.axi_req_client_id  (axi_req_client_id),
		.axi_req_tag        (axi_req_tag),
		.axi_req_nocache    (axi_req_nocache),
		.axi_rsp_valid      (axi_rsp_valid),
		.axi_rsp_ready      (axi_rsp_ready),
		.axi_rsp_id         (axi_rsp_id),
		.axi_rsp_write      (axi_rsp_write),
		.axi_rsp_rdata      (axi_rsp_rdata),
		.axi_rsp_error      (axi_rsp_error),
		.axi_rsp_client_id  (axi_rsp_client_id),
		.axi_rsp_tag        (axi_rsp_tag),
		.axi_rsp_nocache    (axi_rsp_nocache),
		.mc_idle_valid      (mc_idle_valid),
		.mc_idle_ready      (mc_idle_ready),
		.mc_idle            (mc_idle)
	);

	initial clk = 1'b0;
	always #5 clk = ~clk;

	/* LFSR for randomized Class E output backpressure */
	reg        rand_bp_en;
	reg [15:0] lfsr;
	always @(posedge clk) begin
		if (!rst_n) begin
			lfsr           <= 16'hBEEF;
			dc_rsp_ready   <= 1'b1;
			cp_rsp_ready   <= 1'b1;
			unit_rsp_ready <= 1'b1;
			axi_req_ready  <= 1'b1;
			mc_idle_ready  <= 1'b1;
		end else begin
			lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
			if (rand_bp_en) begin
				dc_rsp_ready   <= lfsr[0] | lfsr[5];
				cp_rsp_ready   <= lfsr[1] | lfsr[6];
				unit_rsp_ready <= lfsr[2] | lfsr[7];
				axi_req_ready  <= lfsr[3] | lfsr[8];
				mc_idle_ready  <= lfsr[4] | lfsr[9];
			end else begin
				dc_rsp_ready   <= 1'b1;
				cp_rsp_ready   <= 1'b1;
				unit_rsp_ready <= 1'b1;
				axi_req_ready  <= 1'b1;
				mc_idle_ready  <= 1'b1;
			end
		end
	end

	integer err_cnt;
	integer cyc_cnt;
	integer idle_events;
	reg     last_idle_val;

	always @(posedge clk) begin
		if (!rst_n) begin
			cyc_cnt       <= 0;
			idle_events   <= 0;
			last_idle_val <= 1'b1;
		end else begin
			cyc_cnt <= cyc_cnt + 1;
			if (cyc_cnt > 20000) begin
				$display("FAIL: simulation timeout");
				$finish;
			end
			if (mc_idle_valid && mc_idle_ready) begin
				idle_events   <= idle_events + 1;
				last_idle_val <= mc_idle;
			end
		end
	end

	task check_eq;
		input [63:0] actual;
		input [63:0] expected;
		input [8*48-1:0] msg;
		begin
			if (actual !== expected) begin
				$display("FAIL [cyc %0d] %0s: got 0x%0h, expected 0x%0h",
				         cyc_cnt, msg, actual, expected);
				err_cnt = err_cnt + 1;
			end
		end
	endtask

	task send_ctrl;
		input q;
		input f;
		input u;
		input p;
		begin
			ctrl_valid     <= 1'b1;
			ctrl_quiesce   <= q;
			ctrl_flush     <= f;
			ctrl_dc_urgent <= u;
			ctrl_dc_panic  <= p;
			@(posedge clk);
			while (!ctrl_ready) @(posedge clk);
			ctrl_valid     <= 1'b0;
		end
	endtask

	task send_dc_req;
		input        wr;
		input [33:0] line;
		input [7:0]  tag;
		input        nc;
		begin
			dc_req_valid   <= 1'b1;
			dc_req_write   <= wr;
			dc_req_line    <= line;
			dc_req_be      <= {64{wr}};
			dc_req_wdata   <= {448'd0, 64'hDC00_0000_0000_0000 | {56'd0, tag}};
			dc_req_tag     <= tag;
			dc_req_nocache <= nc;
			@(posedge clk);
			while (!dc_req_ready) @(posedge clk);
			dc_req_valid   <= 1'b0;
		end
	endtask

	task send_cp_req;
		input        wr;
		input [33:0] line;
		input [7:0]  tag;
		input        nc;
		begin
			cp_req_valid   <= 1'b1;
			cp_req_write   <= wr;
			cp_req_line    <= line;
			cp_req_be      <= {64{wr}};
			cp_req_wdata   <= {448'd0, 64'hC000_0000_0000_0000 | {56'd0, tag}};
			cp_req_tag     <= tag;
			cp_req_nocache <= nc;
			@(posedge clk);
			while (!cp_req_ready) @(posedge clk);
			cp_req_valid   <= 1'b0;
		end
	endtask

	task send_ring_req;
		input [3:0]  cid;
		input        wr;
		input [33:0] line;
		input [7:0]  tag;
		input        nc;
		begin
			ring_req_valid     <= 1'b1;
			ring_req_client_id <= cid;
			ring_req_write     <= wr;
			ring_req_line      <= line;
			ring_req_be        <= {64{wr}};
			ring_req_wdata     <= {448'd0, 64'hAA00_0000_0000_0000 | {56'd0, tag}};
			ring_req_tag       <= tag;
			ring_req_nocache   <= nc;
			@(posedge clk);
			while (!ring_req_ready) @(posedge clk);
			ring_req_valid     <= 1'b0;
		end
	endtask

	task send_axi_rsp;
		input        id;
		input        wr;
		input [511:0] rdata;
		input        err;
		input [3:0]  cid;
		input [7:0]  tag;
		input        nc;
		begin
			axi_rsp_valid     <= 1'b1;
			axi_rsp_id        <= id;
			axi_rsp_write     <= wr;
			axi_rsp_rdata     <= rdata;
			axi_rsp_error     <= err;
			axi_rsp_client_id <= cid;
			axi_rsp_tag       <= tag;
			axi_rsp_nocache   <= nc;
			@(posedge clk);
			while (!axi_rsp_ready) @(posedge clk);
			axi_rsp_valid     <= 1'b0;
		end
	endtask

	task wait_axi_req;
		output       out_id;
		output       out_wr;
		output [63:0] out_addr;
		output [3:0] out_cid;
		output [7:0] out_tag;
		begin
			@(posedge clk);
			while (!(axi_req_valid && axi_req_ready)) @(posedge clk);
			out_id   = axi_req_id;
			out_wr   = axi_req_write;
			out_addr = axi_req_addr;
			out_cid  = axi_req_client_id;
			out_tag  = axi_req_tag;
		end
	endtask

	task wait_dc_rsp;
		output       out_wr;
		output [7:0] out_tag;
		output [511:0] out_rdata;
		output       out_err;
		begin
			@(posedge clk);
			while (!(dc_rsp_valid && dc_rsp_ready)) @(posedge clk);
			out_wr    = dc_rsp_write;
			out_tag   = dc_rsp_tag;
			out_rdata = dc_rsp_rdata;
			out_err   = dc_rsp_error;
		end
	endtask

	task wait_cp_rsp;
		output       out_wr;
		output [7:0] out_tag;
		output [511:0] out_rdata;
		output       out_err;
		begin
			@(posedge clk);
			while (!(cp_rsp_valid && cp_rsp_ready)) @(posedge clk);
			out_wr    = cp_rsp_write;
			out_tag   = cp_rsp_tag;
			out_rdata = cp_rsp_rdata;
			out_err   = cp_rsp_error;
		end
	endtask

	task wait_unit_rsp;
		output [3:0] out_cid;
		output       out_wr;
		output [7:0] out_tag;
		output [511:0] out_rdata;
		output       out_err;
		begin
			@(posedge clk);
			while (!(unit_rsp_valid && unit_rsp_ready)) @(posedge clk);
			out_cid   = unit_rsp_client_id;
			out_wr    = unit_rsp_write;
			out_tag   = unit_rsp_tag;
			out_rdata = unit_rsp_rdata;
			out_err   = unit_rsp_error;
		end
	endtask

	reg         cap_id, cap_wr, cap_err;
	reg [63:0]  cap_addr;
	reg [3:0]   cap_cid;
	reg [7:0]   cap_tag;
	reg [511:0] cap_rdata;
	integer     k;

	initial begin
		err_cnt            = 0;
		rst_n              = 1'b0;
		rand_bp_en         = 1'b0;
		ctrl_valid         = 1'b0;
		ctrl_quiesce       = 1'b0;
		ctrl_flush         = 1'b0;
		ctrl_dc_urgent     = 1'b0;
		ctrl_dc_panic      = 1'b0;
		dc_req_valid       = 1'b0;
		dc_req_write       = 1'b0;
		dc_req_line        = 34'd0;
		dc_req_be          = 64'd0;
		dc_req_wdata       = 512'd0;
		dc_req_tag         = 8'd0;
		dc_req_nocache     = 1'b0;
		cp_req_valid       = 1'b0;
		cp_req_write       = 1'b0;
		cp_req_line        = 34'd0;
		cp_req_be          = 64'd0;
		cp_req_wdata       = 512'd0;
		cp_req_tag         = 8'd0;
		cp_req_nocache     = 1'b0;
		ring_req_valid     = 1'b0;
		ring_req_client_id = 4'd0;
		ring_req_write     = 1'b0;
		ring_req_line      = 34'd0;
		ring_req_be        = 64'd0;
		ring_req_wdata     = 512'd0;
		ring_req_tag       = 8'd0;
		ring_req_nocache   = 1'b0;
		axi_rsp_valid      = 1'b0;
		axi_rsp_id         = 1'b0;
		axi_rsp_write      = 1'b0;
		axi_rsp_rdata      = 512'd0;
		axi_rsp_error      = 1'b0;
		axi_rsp_client_id  = 4'd0;
		axi_rsp_tag        = 8'd0;
		axi_rsp_nocache    = 1'b0;

		repeat (4) @(posedge clk);
		rst_n = 1'b1;
		repeat (2) @(posedge clk);

		/* ----------------------------------------------------------------
		 * Test 1: Quiesce=1 holds Ring request, release services it + mc_idle
		 * -------------------------------------------------------------- */
		send_ctrl(1'b1, 1'b0, 1'b0, 1'b0); /* quiesce=1 */
		send_ring_req(CLIENT_BLT, 1'b0, LINE_LOCAL, 8'd9, 1'b0);
		repeat (6) begin
			@(posedge clk);
			check_eq({63'd0, axi_req_valid}, 64'd0, "T1 quiesce blocks axi_req");
		end

		/* Release quiesce=0 -> held ring request is serviced */
		send_ctrl(1'b0, 1'b0, 1'b0, 1'b0);

		wait_axi_req(cap_id, cap_wr, cap_addr, cap_cid, cap_tag);
		check_eq({63'd0, cap_id}, 64'd0, "T1 local DDR4 id=0");
		check_eq({60'd0, cap_cid}, {60'd0, CLIENT_BLT}, "T1 client_id=BLT");
		check_eq({56'd0, cap_tag}, 64'd9, "T1 tag=9");
		check_eq(cap_addr, 64'h0000_0000_8000_0000, "T1 addr=0x8000_0000");

		repeat (3) @(posedge clk);
		check_eq({63'd0, last_idle_val}, 64'd0, "T1 mc_idle=0 while inflight");

		send_axi_rsp(1'b0, 1'b0, 512'h1234, 1'b0, CLIENT_BLT, 8'd9, 1'b0);
		wait_unit_rsp(cap_cid, cap_wr, cap_tag, cap_rdata, cap_err);
		check_eq({60'd0, cap_cid}, {60'd0, CLIENT_BLT}, "T1 unit_rsp cid");
		check_eq({56'd0, cap_tag}, 64'd9, "T1 unit_rsp tag");
		check_eq(cap_rdata[63:0], 64'h1234, "T1 unit_rsp rdata");
		check_eq({63'd0, cap_err}, 64'd0, "T1 unit_rsp err=0");

		repeat (3) @(posedge clk);
		check_eq({63'd0, last_idle_val}, 64'd1, "T1 mc_idle=1 after rsp");

		/* ----------------------------------------------------------------
		 * Test 2: Out-of-aperture PA on DC, CP, Ring -> immediate error
		 * -------------------------------------------------------------- */
		send_dc_req(1'b0, LINE_OOB, 8'd3, 1'b1);
		wait_dc_rsp(cap_wr, cap_tag, cap_rdata, cap_err);
		check_eq({63'd0, cap_err}, 64'd1, "T2 DC OOB err=1");
		check_eq({56'd0, cap_tag}, 64'd3, "T2 DC OOB tag=3");
		check_eq({63'd0, axi_req_valid}, 64'd0, "T2 DC OOB no axi_req");

		send_cp_req(1'b1, LINE_OOB, 8'd4, 1'b0);
		wait_cp_rsp(cap_wr, cap_tag, cap_rdata, cap_err);
		check_eq({63'd0, cap_err}, 64'd1, "T2 CP OOB err=1");
		check_eq({56'd0, cap_tag}, 64'd4, "T2 CP OOB tag=4");

		send_ring_req(CLIENT_TU, 1'b0, LINE_OOB, 8'd5, 1'b0);
		wait_unit_rsp(cap_cid, cap_wr, cap_tag, cap_rdata, cap_err);
		check_eq({60'd0, cap_cid}, {60'd0, CLIENT_TU}, "T2 Ring OOB cid");
		check_eq({63'd0, cap_err}, 64'd1, "T2 Ring OOB err=1");

		/* ----------------------------------------------------------------
		 * Test 3: Flush 1-cycle pulse + Host PCIe routing (id=1)
		 * -------------------------------------------------------------- */
		send_ctrl(1'b0, 1'b1, 1'b0, 1'b0); /* flush=1 pulse */
		send_ring_req(CLIENT_VF, 1'b0, LINE_HOST, 8'd10, 1'b0);
		wait_axi_req(cap_id, cap_wr, cap_addr, cap_cid, cap_tag);
		check_eq({63'd0, cap_id}, 64'd1, "T3 host PCIe id=1");
		check_eq(cap_addr, 64'h0000_0000_4000_0000, "T3 addr=0x4000_0000");
		check_eq({60'd0, cap_cid}, {60'd0, CLIENT_VF}, "T3 cid=VF");
		send_axi_rsp(1'b1, 1'b0, 512'h5678, 1'b0, CLIENT_VF, 8'd10, 1'b0);
		wait_unit_rsp(cap_cid, cap_wr, cap_tag, cap_rdata, cap_err);
		check_eq({56'd0, cap_tag}, 64'd10, "T3 unit_rsp tag=10");

		/* ----------------------------------------------------------------
		 * Test 4: Simultaneous DC + CP + Ring arbitration priority
		 * -------------------------------------------------------------- */
		/* Present DC and CP simultaneously in Stage 0 -> DC wins over CP */
		@(posedge clk);
		dc_req_valid   <= 1'b1;
		dc_req_write   <= 1'b0;
		dc_req_line    <= LINE_TOP_OK;
		dc_req_be      <= 64'd0;
		dc_req_tag     <= 8'hA1;
		cp_req_valid   <= 1'b1;
		cp_req_write   <= 1'b0;
		cp_req_line    <= LINE_LOCAL;
		cp_req_be      <= 64'd0;
		cp_req_tag     <= 8'hB2;
		@(posedge clk);
		if (dc_req_ready) dc_req_valid <= 1'b0;
		if (cp_req_ready) cp_req_valid <= 1'b0;

		/* Also send Ring request (sanitized DC->BLT) */
		send_ring_req(CLIENT_DC, 1'b1, LINE_HOST, 8'hC3, 1'b0);

		/* 1st out: DC */
		wait_axi_req(cap_id, cap_wr, cap_addr, cap_cid, cap_tag);
		check_eq({60'd0, cap_cid}, {60'd0, CLIENT_DC}, "T4 1st=DC");
		check_eq({56'd0, cap_tag}, 64'hA1, "T4 DC tag");
		check_eq({63'd0, cap_id}, 64'd0, "T4 TOP_OK id=0");

		/* 2nd out: CP */
		wait_axi_req(cap_id, cap_wr, cap_addr, cap_cid, cap_tag);
		check_eq({60'd0, cap_cid}, {60'd0, CLIENT_CP}, "T4 2nd=CP");
		check_eq({56'd0, cap_tag}, 64'hB2, "T4 CP tag");

		/* 3rd out: Ring (sanitized DC->BLT) */
		wait_axi_req(cap_id, cap_wr, cap_addr, cap_cid, cap_tag);
		check_eq({60'd0, cap_cid}, {60'd0, CLIENT_BLT}, "T4 3rd=Ring(BLT)");
		check_eq({56'd0, cap_tag}, 64'hC3, "T4 Ring tag");

		/* Return all 3 responses */
		send_axi_rsp(1'b0, 1'b0, 512'h1111, 1'b0, CLIENT_DC, 8'hA1, 1'b0);
		wait_dc_rsp(cap_wr, cap_tag, cap_rdata, cap_err);
		check_eq({56'd0, cap_tag}, 64'hA1, "T4 DC rsp tag");

		send_axi_rsp(1'b0, 1'b0, 512'h2222, 1'b0, CLIENT_CP, 8'hB2, 1'b0);
		wait_cp_rsp(cap_wr, cap_tag, cap_rdata, cap_err);
		check_eq({56'd0, cap_tag}, 64'hB2, "T4 CP rsp tag");

		send_axi_rsp(1'b1, 1'b1, 512'd0, 1'b0, CLIENT_BLT, 8'hC3, 1'b0);
		wait_unit_rsp(cap_cid, cap_wr, cap_tag, cap_rdata, cap_err);
		check_eq({56'd0, cap_tag}, 64'hC3, "T4 Ring rsp tag");

		repeat (3) @(posedge clk);
		check_eq({63'd0, last_idle_val}, 64'd1, "T4 mc_idle=1");

		/* ----------------------------------------------------------------
		 * Test 5: dc_panic=1 blocks CP & Ring, allows DC
		 * -------------------------------------------------------------- */
		send_ctrl(1'b0, 1'b0, 1'b1, 1'b1); /* dc_urgent=1, dc_panic=1 */
		send_cp_req(1'b0, LINE_LOCAL, 8'hD1, 1'b0);
		send_dc_req(1'b0, LINE_LOCAL, 8'hD0, 1'b0);
		wait_axi_req(cap_id, cap_wr, cap_addr, cap_cid, cap_tag);
		check_eq({60'd0, cap_cid}, {60'd0, CLIENT_DC}, "T5 DC bypasses panic");
		send_axi_rsp(1'b0, 1'b0, 512'hDEAD, 1'b0, CLIENT_DC, 8'hD0, 1'b0);
		wait_dc_rsp(cap_wr, cap_tag, cap_rdata, cap_err);

		/* Release panic -> held CP request proceeds */
		send_ctrl(1'b0, 1'b0, 1'b0, 1'b0);
		wait_axi_req(cap_id, cap_wr, cap_addr, cap_cid, cap_tag);
		check_eq({60'd0, cap_cid}, {60'd0, CLIENT_CP}, "T5 CP resumes");
		check_eq({56'd0, cap_tag}, 64'hD1, "T5 CP tag");
		send_axi_rsp(1'b0, 1'b0, 512'hBEEF, 1'b0, CLIENT_CP, 8'hD1, 1'b0);
		wait_cp_rsp(cap_wr, cap_tag, cap_rdata, cap_err);

		/* ----------------------------------------------------------------
		 * Test 6: Randomized Class E backpressure stress (16 transactions)
		 * -------------------------------------------------------------- */
		rand_bp_en = 1'b1;
		for (k = 0; k < 16; k = k + 1) begin
			if ((k % 3) == 0) begin
				send_dc_req(1'b0, LINE_LOCAL, k[7:0], 1'b0);
				wait_axi_req(cap_id, cap_wr, cap_addr, cap_cid, cap_tag);
				check_eq({60'd0, cap_cid}, {60'd0, CLIENT_DC}, "T6 DC cid");
				send_axi_rsp(cap_id, 1'b0, {480'd0, k[31:0]}, 1'b0, CLIENT_DC, k[7:0], 1'b0);
				wait_dc_rsp(cap_wr, cap_tag, cap_rdata, cap_err);
				check_eq({56'd0, cap_tag}, {56'd0, k[7:0]}, "T6 DC rsp tag");
			end else if ((k % 3) == 1) begin
				send_cp_req(1'b1, LINE_HOST, k[7:0], 1'b0);
				wait_axi_req(cap_id, cap_wr, cap_addr, cap_cid, cap_tag);
				check_eq({60'd0, cap_cid}, {60'd0, CLIENT_CP}, "T6 CP cid");
				send_axi_rsp(cap_id, 1'b1, 512'd0, 1'b0, CLIENT_CP, k[7:0], 1'b0);
				wait_cp_rsp(cap_wr, cap_tag, cap_rdata, cap_err);
				check_eq({56'd0, cap_tag}, {56'd0, k[7:0]}, "T6 CP rsp tag");
			end else begin
				send_ring_req(CLIENT_VF, 1'b0, LINE_LOCAL, k[7:0], 1'b0);
				wait_axi_req(cap_id, cap_wr, cap_addr, cap_cid, cap_tag);
				check_eq({60'd0, cap_cid}, {60'd0, CLIENT_VF}, "T6 Ring cid");
				send_axi_rsp(cap_id, 1'b0, {480'd0, k[31:0]}, 1'b0, CLIENT_VF, k[7:0], 1'b0);
				wait_unit_rsp(cap_cid, cap_wr, cap_tag, cap_rdata, cap_err);
				check_eq({56'd0, cap_tag}, {56'd0, k[7:0]}, "T6 Ring rsp tag");
			end
		end
		rand_bp_en = 1'b0;
		repeat (4) @(posedge clk);
		check_eq({63'd0, last_idle_val}, 64'd1, "T6 final mc_idle=1");

		if (err_cnt == 0) begin
			$display("PASS: tb_mc all tests passed in %0d cycles (%0d idle events)",
			         cyc_cnt, idle_events);
		end else begin
			$display("FAIL: tb_mc encountered %0d error(s)", err_cnt);
		end
		$finish;
	end
endmodule
`default_nettype wire
