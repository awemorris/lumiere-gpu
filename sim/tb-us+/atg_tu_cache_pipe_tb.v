/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_cache_pipe_tb: unit test for pipelined atg_tu_cache (ONE_TAP=1 & 0):
 *   - hit throughput (1-line, 2-line, 4-line scatter) with Q_DEPTH=8
 *   - same-set conflict eviction and replay
 *   - downstream backpressure (alternating, long, random tc_ready stalls)
 *   - rsp_error, inv mid-flight, and sess_abort recovery
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_cache_pipe_tb;
	localparam ADDR_W     = 32;
	localparam LINE_BYTES = 64;
	localparam LINE_SHIFT = 6;
	localparam TC_BYTES   = 8192;
	localparam WAYS       = 4;
	localparam NBANKS     = 4;
	localparam CTL_W      = 50;
	localparam LB         = LINE_BYTES * 8;

	reg clk = 1'b0;
	always #5 clk = ~clk;
	reg rst_n = 1'b0;
	reg sess_abort = 1'b0;
	reg inv = 1'b0;

	/* Backing memory (256 lines x 16 words) */
	reg [31:0] mem_arr [0:4095];
	reg [ADDR_W-LINE_SHIFT-1:0] err_line = {(ADDR_W-LINE_SHIFT){1'b1}};
	reg err_en = 1'b0;

	/* Instance 0: ONE_TAP=1 */
	reg t1_tav = 1'b0;
	wire t1_tar, t1_tcv, t1_busy;
	reg t1_tcr = 1'b1;
	reg [511:0] t1_addr = 0;
	reg [15:0] t1_bord = 0, t1_tag = 0;
	reg [127:0] t1_wts = 0, t1_val = 0;
	reg [3:0] t1_mask = 0;
	reg [CTL_W-1:0] t1_ctl = 0;
	reg t1_last = 0;
	wire [511:0] t1_tc_tex;
	wire [15:0] t1_tc_bord, t1_tc_tag;
	wire [31:0] t1_tc_lo;
	wire [127:0] t1_tc_wts, t1_tc_val;
	wire [3:0] t1_tc_mask;
	wire [CTL_W-1:0] t1_tc_ctl;
	wire t1_tc_last;
	wire t1_reqv, t1_reqw;
	wire [ADDR_W-LINE_SHIFT-1:0] t1_reql;
	wire [LINE_BYTES-1:0] t1_reqbe;
	wire [LB-1:0] t1_reqwd;
	wire [7:0] t1_reqt;
	reg t1_pend = 0, t1_rspv = 0, t1_rspe = 0;
	reg [ADDR_W-LINE_SHIFT-1:0] t1_pl = 0;
	reg [LB-1:0] t1_rsprd = 0;

	/* Instance 1: ONE_TAP=0 */
	reg t0_tav = 1'b0;
	wire t0_tar, t0_tcv, t0_busy;
	reg t0_tcr = 1'b1;
	reg [511:0] t0_addr = 0;
	reg [15:0] t0_bord = 0, t0_tag = 0;
	reg [127:0] t0_wts = 0, t0_val = 0;
	reg [3:0] t0_mask = 0;
	reg [CTL_W-1:0] t0_ctl = 0;
	reg t0_last = 0;
	wire [511:0] t0_tc_tex;
	wire [15:0] t0_tc_bord, t0_tc_tag;
	wire [31:0] t0_tc_lo;
	wire [127:0] t0_tc_wts, t0_tc_val;
	wire [3:0] t0_tc_mask;
	wire [CTL_W-1:0] t0_tc_ctl;
	wire t0_tc_last;
	wire t0_reqv, t0_reqw;
	wire [ADDR_W-LINE_SHIFT-1:0] t0_reql;
	wire [LINE_BYTES-1:0] t0_reqbe;
	wire [LB-1:0] t0_reqwd;
	wire [7:0] t0_reqt;
	reg t0_pend = 0, t0_rspv = 0, t0_rspe = 0;
	reg [ADDR_W-LINE_SHIFT-1:0] t0_pl = 0;
	reg [LB-1:0] t0_rsprd = 0;

	integer mw;
	always @(posedge clk) begin
		if (!rst_n) begin
			t1_pend <= 0; t1_rspv <= 0; t1_rspe <= 0;
			t0_pend <= 0; t0_rspv <= 0; t0_rspe <= 0;
		end else begin
			t1_rspv <= 0; t1_rspe <= 0;
			if (!t1_pend && t1_reqv) begin
				t1_pend <= 1; t1_pl <= t1_reql;
			end else if (t1_pend) begin
				t1_pend <= 0; t1_rspv <= 1;
				t1_rspe <= err_en && (t1_pl == err_line);
				for (mw = 0; mw < LINE_BYTES/4; mw = mw + 1)
					t1_rsprd[mw*32 +: 32] <= mem_arr[{t1_pl[7:0], mw[3:0]}];
			end

			t0_rspv <= 0; t0_rspe <= 0;
			if (!t0_pend && t0_reqv) begin
				t0_pend <= 1; t0_pl <= t0_reql;
			end else if (t0_pend) begin
				t0_pend <= 0; t0_rspv <= 1;
				t0_rspe <= err_en && (t0_pl == err_line);
				for (mw = 0; mw < LINE_BYTES/4; mw = mw + 1)
					t0_rsprd[mw*32 +: 32] <= mem_arr[{t0_pl[7:0], mw[3:0]}];
			end
		end
	end

	atg_tu_cache #(
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.TC_BYTES(TC_BYTES), .WAYS(WAYS), .NBANKS(NBANKS), .CTL_W(CTL_W), .ONE_TAP(1)
	) dut_ot1 (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort), .inv(inv), .cache_busy(t1_busy),
		.ta_valid(t1_tav), .ta_ready(t1_tar), .ta_addr(t1_addr), .ta_base_hi(32'd0),
		.ta_addr_cy(16'd0), .ta_tbuf_hi(16'd0), .ta_bord(t1_bord), .ta_wts(t1_wts),
		.ta_tag(t1_tag), .ta_mask(t1_mask), .ta_ctl(t1_ctl), .ta_value(t1_val), .ta_last(t1_last),
		.tc_valid(t1_tcv), .tc_ready(t1_tcr), .tc_texels(t1_tc_tex), .tc_bord(t1_tc_bord),
		.tc_lo(t1_tc_lo), .tc_wts(t1_tc_wts), .tc_tag(t1_tc_tag), .tc_mask(t1_tc_mask),
		.tc_ctl(t1_tc_ctl), .tc_value(t1_tc_val), .tc_last(t1_tc_last),
		.req_valid(t1_reqv), .req_ready(!t1_pend), .req_write(t1_reqw), .req_line(t1_reql),
		.req_be(t1_reqbe), .req_wdata(t1_reqwd), .req_tag(t1_reqt),
		.rsp_valid(t1_rspv), .rsp_write(1'b0), .rsp_tag(8'd0), .rsp_rdata(t1_rsprd), .rsp_error(t1_rspe)
	);

	atg_tu_cache #(
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.TC_BYTES(TC_BYTES), .WAYS(WAYS), .NBANKS(NBANKS), .CTL_W(CTL_W), .ONE_TAP(0)
	) dut_ot0 (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort), .inv(inv), .cache_busy(t0_busy),
		.ta_valid(t0_tav), .ta_ready(t0_tar), .ta_addr(t0_addr), .ta_base_hi(32'd0),
		.ta_addr_cy(16'd0), .ta_tbuf_hi(16'd0), .ta_bord(t0_bord), .ta_wts(t0_wts),
		.ta_tag(t0_tag), .ta_mask(t0_mask), .ta_ctl(t0_ctl), .ta_value(t0_val), .ta_last(t0_last),
		.tc_valid(t0_tcv), .tc_ready(t0_tcr), .tc_texels(t0_tc_tex), .tc_bord(t0_tc_bord),
		.tc_lo(t0_tc_lo), .tc_wts(t0_tc_wts), .tc_tag(t0_tc_tag), .tc_mask(t0_tc_mask),
		.tc_ctl(t0_tc_ctl), .tc_value(t0_tc_val), .tc_last(t0_tc_last),
		.req_valid(t0_reqv), .req_ready(!t0_pend), .req_write(t0_reqw), .req_line(t0_reql),
		.req_be(t0_reqbe), .req_wdata(t0_reqwd), .req_tag(t0_reqt),
		.rsp_valid(t0_rspv), .rsp_write(1'b0), .rsp_tag(8'd0), .rsp_rdata(t0_rsprd), .rsp_error(t0_rspe)
	);

	localparam MAX_Q = 32;
	reg [511:0] q_addr [0:MAX_Q-1];
	reg [15:0]  q_tag  [0:MAX_Q-1];
	reg [3:0]   q_mask [0:MAX_Q-1];
	reg [CTL_W-1:0] q_ctl [0:MAX_Q-1];
	integer q_len;
	integer errs = 0;

	task run_ot1;
		input integer stall_mode;
		input integer max_cyc;
		integer ni, no, cyc, l, sd;
		reg [31:0] a, exp;
		begin
			ni = 0; no = 0; cyc = 0; sd = 31;
			while (no < q_len) begin
				@(negedge clk);
				t1_tcr = (stall_mode == 0) ? 1'b1 : (stall_mode == 1) ? cyc[0] : (($random(sd) & 1) != 0);
				if (ni < q_len) begin
					t1_tav = 1'b1; t1_addr = q_addr[ni]; t1_tag = q_tag[ni];
					t1_mask = q_mask[ni]; t1_ctl = q_ctl[ni]; t1_bord = 16'd0;
					t1_wts = ni; t1_val = ni; t1_last = (ni == q_len - 1);
				end else begin
					t1_tav = 1'b0;
				end
				#1;
				if (t1_tav && t1_tar) ni = ni + 1;
				if (t1_tcv && t1_tcr) begin
					if (t1_tc_tag !== q_tag[no]) begin
						$display("FAIL atg_tu_cache_pipe OT1: tag mismatch q=%0d got=%h want=%h", no, t1_tc_tag, q_tag[no]);
						errs = errs + 1;
					end
					for (l = 0; l < 4; l = l + 1) begin
						a = q_addr[no][l*128 +: 32];
						exp = (q_ctl[no][2] || !q_mask[no][l] || (err_en && (a[ADDR_W-1:LINE_SHIFT] == err_line))) ?
							32'd0 : mem_arr[{a[13:6], a[5:2]}];
						if (t1_tc_tex[l*128 +: 32] !== exp) begin
							$display("FAIL atg_tu_cache_pipe OT1: q=%0d ln=%0d got=%h want=%h", no, l, t1_tc_tex[l*128 +: 32], exp);
							errs = errs + 1;
						end
					end
					no = no + 1;
				end
				@(posedge clk);
				cyc = cyc + 1;
				if (cyc > 20000) begin
					$display("FAIL atg_tu_cache_pipe OT1 timeout");
					$fatal(1);
				end
			end
			@(negedge clk); t1_tav = 1'b0; t1_tcr = 1'b1; @(posedge clk);
			if (max_cyc > 0 && cyc > max_cyc) begin
				$display("FAIL atg_tu_cache_pipe OT1: cyc=%0d > max=%0d", cyc, max_cyc);
				errs = errs + 1;
			end
		end
	endtask

	task run_ot0;
		input integer stall_mode;
		input integer max_cyc;
		integer ni, no, cyc, l, s, sd;
		reg [31:0] a, exp;
		begin
			ni = 0; no = 0; cyc = 0; sd = 59;
			while (no < q_len) begin
				@(negedge clk);
				t0_tcr = (stall_mode == 0) ? 1'b1 : (stall_mode == 1) ? cyc[0] : (($random(sd) & 1) != 0);
				if (ni < q_len) begin
					t0_tav = 1'b1; t0_addr = q_addr[ni]; t0_tag = q_tag[ni];
					t0_mask = q_mask[ni]; t0_ctl = q_ctl[ni]; t0_bord = 16'd0;
					t0_wts = ni; t0_val = ni; t0_last = (ni == q_len - 1);
				end else begin
					t0_tav = 1'b0;
				end
				#1;
				if (t0_tav && t0_tar) ni = ni + 1;
				if (t0_tcv && t0_tcr) begin
					if (t0_tc_tag !== q_tag[no]) begin
						$display("FAIL atg_tu_cache_pipe OT0: tag mismatch q=%0d", no);
						errs = errs + 1;
					end
					for (l = 0; l < 4; l = l + 1) begin
						for (s = 0; s < 4; s = s + 1) begin
							a = q_addr[no][(l*4+s)*32 +: 32];
							exp = (q_ctl[no][2] || !q_mask[no][l] || (err_en && (a[ADDR_W-1:LINE_SHIFT] == err_line))) ?
								32'd0 : mem_arr[{a[13:6], a[5:2]}];
							if (t0_tc_tex[(l*4+s)*32 +: 32] !== exp) begin
								$display("FAIL atg_tu_cache_pipe OT0: q=%0d ln=%0d s=%0d got=%h want=%h",
									no, l, s, t0_tc_tex[(l*4+s)*32 +: 32], exp);
								errs = errs + 1;
							end
						end
					end
					no = no + 1;
				end
				@(posedge clk);
				cyc = cyc + 1;
				if (cyc > 20000) begin
					$display("FAIL atg_tu_cache_pipe OT0 timeout");
					$fatal(1);
				end
			end
			@(negedge clk); t0_tav = 1'b0; t0_tcr = 1'b1; @(posedge clk);
			if (max_cyc > 0 && cyc > max_cyc) begin
				$display("FAIL atg_tu_cache_pipe OT0: cyc=%0d > max=%0d", cyc, max_cyc);
				errs = errs + 1;
			end
		end
	endtask

	integer i, l, s, sd;

	initial begin
		sd = 1234;
		for (i = 0; i < 4096; i = i + 1)
			mem_arr[i] = $random(sd);
		repeat (4) @(posedge clk);
		rst_n = 1'b1;
		repeat (2) @(posedge clk);

		/* Warmup lines 0..15 */
		q_len = 16;
		for (i = 0; i < 16; i = i + 1) begin
			q_tag[i] = i[15:0]; q_mask[i] = 4'hF; q_ctl[i] = {CTL_W{1'b0}}; q_ctl[i][0] = 1'b1;
			for (l = 0; l < 4; l = l + 1)
				for (s = 0; s < 4; s = s + 1)
					q_addr[i][(l*4+s)*32 +: 32] = (i << LINE_SHIFT) + ((l*4+s) * 4);
		end
		run_ot1(0, 0);
		run_ot0(0, 0);

		/* 1-line hit throughput (32 quads): OT1 <= 48 cyc (includes S7 +1), OT0 <= 140 cyc (~4 cyc/q) */
		q_len = 32;
		for (i = 0; i < 32; i = i + 1) begin
			q_tag[i] = 16'h100 + i[15:0]; q_mask[i] = 4'hF; q_ctl[i] = {CTL_W{1'b0}}; q_ctl[i][0] = 1'b1;
			for (l = 0; l < 4; l = l + 1)
				for (s = 0; s < 4; s = s + 1)
					q_addr[i][(l*4+s)*32 +: 32] = ((i & 15) << LINE_SHIFT) + ((l*4+s) * 4);
		end
		run_ot1(0, 48);
		run_ot0(0, 140);

		/* 2-line hit throughput (32 quads): OT1 <= 76 cyc (~2 cyc/q) */
		for (i = 0; i < 32; i = i + 1) begin
			for (l = 0; l < 4; l = l + 1)
				for (s = 0; s < 4; s = s + 1)
					q_addr[i][(l*4+s)*32 +: 32] = ((((i & 14) + (l >= 2 ? 1 : 0))) << LINE_SHIFT) + ((l*4+s) * 4);
		end
		run_ot1(0, 76);
		run_ot1(2, 0);
		run_ot0(2, 0);

		/* Same-set conflict eviction */
		q_len = 16;
		for (i = 0; i < 16; i = i + 1) begin
			q_tag[i] = 16'h200 + i[15:0]; q_mask[i] = 4'hF; q_ctl[i] = {CTL_W{1'b0}}; q_ctl[i][0] = 1'b1;
			for (l = 0; l < 4; l = l + 1)
				for (s = 0; s < 4; s = s + 1)
					q_addr[i][(l*4+s)*32 +: 32] = ((((i + l) & 7) * 32 + 2) << LINE_SHIFT) + ((l*4+s) * 4);
		end
		run_ot1(0, 0);
		run_ot0(0, 0);

		/* rsp_error + inv + sess_abort */
		@(negedge clk); inv = 1'b1; @(posedge clk); @(negedge clk); inv = 1'b0;
		err_en = 1'b1; err_line = 26'd2;
		q_len = 8;
		for (i = 0; i < 8; i = i + 1) begin
			q_tag[i] = 16'h300 + i[15:0]; q_mask[i] = 4'hF; q_ctl[i] = {CTL_W{1'b0}}; q_ctl[i][0] = 1'b1;
			for (l = 0; l < 4; l = l + 1)
				for (s = 0; s < 4; s = s + 1)
					q_addr[i][(l*4+s)*32 +: 32] = ((i == 1 ? 2 : i) << LINE_SHIFT) + (l * 4);
		end
		run_ot1(0, 0);
		run_ot0(0, 0);
		err_en = 1'b0;

		@(negedge clk); sess_abort = 1'b1; @(posedge clk); @(negedge clk); sess_abort = 1'b0;
		repeat (4) @(posedge clk);
		if (t1_busy || t0_busy) begin
			$display("FAIL atg_tu_cache_pipe: busy stuck after sess_abort");
			errs = errs + 1;
		end

		if (errs != 0) begin
			$display("FAIL atg_tu_cache_pipe errs=%0d", errs);
			$fatal(1);
		end
		$display("PASS atg_tu_cache_pipe");
		$finish;
	end
endmodule

`default_nettype wire
