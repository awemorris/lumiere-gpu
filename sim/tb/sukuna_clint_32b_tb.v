/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 * sim-sources: rtl/soc/mp1/mpu/mpu-ultrascale+/interrupt/sukuna_clint.v rtl/lib/lib-v003-ultrascale+/mem/am_reg_wide.v
 */

`timescale 1ns / 1ps

module sukuna_clint_32b_tb;
	reg clk = 0;
	always #5 clk = ~clk;
	reg rst_n = 0;

	reg         req_valid = 0, req_write = 0;
	reg  [63:0] req_addr = 0, req_wdata = 0;
	reg  [7:0]  req_wstrb = 0;
	wire        req_ready, resp_valid;
	wire [63:0] resp_rdata;
	wire [1:0]  timer_irq, sw_irq;
	wire [63:0] mtime_o;

	sukuna_clint #(.NUM_HARTS(2), .XLEN(64)) dut (
		.clk_i(clk), .rst_ni(rst_n),
		.req_valid_i(req_valid), .req_write_i(req_write),
		.req_addr_i(req_addr), .req_wdata_i(req_wdata), .req_wstrb_i(req_wstrb),
		.req_ready_o(req_ready), .resp_valid_o(resp_valid), .resp_rdata_o(resp_rdata),
		.timer_irq_o(timer_irq), .software_irq_o(sw_irq), .mtime_o(mtime_o)
	);

	integer errs = 0;

	initial begin
		repeat (4) @(negedge clk);
		rst_n = 1;
		repeat (2) @(negedge clk);

		/* 1. 32-bit write to mtime upper word (0xBFFC) */
		req_valid = 1; req_write = 1; req_addr = 64'h0200_BFFC;
		req_wdata = 64'h1234_5678_0000_0000; req_wstrb = 8'hF0;
		@(negedge clk);

		/* 2. 32-bit read from mtime upper word (0xBFFC) */
		req_valid = 1; req_write = 0; req_addr = 64'h0200_BFFC;
		req_wstrb = 8'h00;
		@(negedge clk);
		req_valid = 0;
		if (resp_rdata[63:32] !== 32'h1234_5678) begin
			$display("FAIL sukuna_clint_32b_tb (mtime 0xBFFC): read=%h (exp upper=12345678)", resp_rdata);
			errs = errs + 1;
		end

		/* 3. 32-bit write to Hart 1 MSIP (0x0004) */
		@(negedge clk);
		req_valid = 1; req_write = 1; req_addr = 64'h0200_0004;
		req_wdata = 64'h0000_0001_0000_0000; req_wstrb = 8'hF0;
		@(negedge clk);

		/* 4. 32-bit read from Hart 1 MSIP (0x0004) */
		req_valid = 1; req_write = 0; req_addr = 64'h0200_0004;
		req_wstrb = 8'h00;
		@(negedge clk);
		req_valid = 0;
		if (sw_irq[1] !== 1'b1 || resp_rdata[63:32] !== 32'h0000_0001) begin
			$display("FAIL sukuna_clint_32b_tb (Hart1 MSIP 0x0004): sw_irq=%b rdata=%h (exp upper=00000001)",
			         sw_irq, resp_rdata);
			errs = errs + 1;
		end

		if (errs != 0) $fatal(1);
		$display("PASS sukuna_clint_32b_tb: CLINT 0xBFFC upper mtime & 0x0004 Hart1 MSIP 32-bit accesses passed");
		$finish;
	end

	initial begin
		#100000;
		$display("FAIL sukuna_clint_32b_tb: WATCHDOG TIMEOUT");
		$fatal(1);
	end
endmodule
