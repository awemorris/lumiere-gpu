/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_regs_diag_tb: the debug word of atg_cp_regs (debug only, GHCI
 * reserved offsets 0x07C and 0x088).  0x07C follows diag_pipe_fsm and
 * 0x088 holds the value of 0x07C at the diag_snap pulse until the power-on
 * reset.  Checked: both read 0 after reset; a non-zero x_rdata does not
 * leak into them; neighbours and aliases (other page, other bit 9 and 10,
 * unaligned) read 0; 0x17C and 0x188 return x_rdata alone (the same
 * [11:2] decode as 0x07C and 0x088 inside the extended window); reads on
 * consecutive cycles return the value of each address; writes are not
 * decoded; 0x088 survives a diag_pipe_fsm change and is cleared by rst_n.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp_regs_diag_tb;
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg reg_wr = 1'b0;
	reg [16:0] reg_waddr = 17'd0;
	reg [31:0] reg_wdata = 32'd0;
	reg reg_rd = 1'b0;
	reg [16:0] reg_raddr = 17'd0;
	wire [31:0] reg_rdata;
	wire hcr_we;
	reg [31:0] diag_v = 32'd0;
	reg snap = 1'b0;
	localparam [31:0] XR = 32'h00F0_0F00;
	integer errs = 0;

	atg_cp_regs #(.XCAP_MASK(11'd0)) dut (
		.clk(clk), .rst_n(rst_n),
		.reg_wr(reg_wr), .reg_waddr(reg_waddr), .reg_wdata(reg_wdata), .reg_wstrb(4'hF),
		.reg_rd(reg_rd), .reg_raddr(reg_raddr), .reg_rdata(reg_rdata),
		.hcr_we(hcr_we), .hcr_widx(), .hcr_wdata(), .hcr_wmask(), .hcr_ridx(),
`ifdef SYNTH_KINTEX_ULTRASCALE
		.hcr_ridx_ctl(), .hcr_ridx_ring(),
`endif
		.alias_we(), .alias_idx(), .alias_ridx(),
		.ctl_rdata(32'd0), .irq_rdata(32'd0), .ring_rdata(32'd0), .fence_rdata(32'd0),
		.dbg_rdata(32'd0), .state_rdata(32'd0), .x_rdata(XR),
		.perf_busy(4'd0), .perf_reset(1'b0), .win_en(),
		.diag_cp_pc(32'hAAAA0001), .diag_cp_status(32'hBBBB0002), .diag_pipe_fsm(diag_v),
		.diag_snap(snap),
		.cap_boot_caps(32'h1), .disp_takeover(1'b0), .timestamp_lo(), .timestamp_hi()
	);

	task chk(input [16:0] a, input [31:0] got, input [31:0] exp);
		begin
			if (got !== exp) begin
				errs = errs + 1;
				$display("FAIL read %h = %h (expected %h)", a, got, exp);
			end
		end
	endtask

	/* One read: reg_rd for one cycle, the data after it. */
	task rd(input [16:0] a, input [31:0] exp);
		begin
			@(negedge clk);
			reg_raddr = a;
			reg_rd = 1'b1;
			@(negedge clk);
			reg_rd = 1'b0;
			#1;
			chk(a, reg_rdata, exp);
		end
	endtask

	/* Two reads on consecutive cycles: the data of a, then of b. */
	task rd2(input [16:0] a, input [31:0] ea, input [16:0] b, input [31:0] eb);
		begin
			@(negedge clk);
			reg_raddr = a;
			reg_rd = 1'b1;
			@(negedge clk);
			reg_raddr = b;
			#1;
			chk(a, reg_rdata, ea);
			@(negedge clk);
			reg_rd = 1'b0;
			#1;
			chk(b, reg_rdata, eb);
		end
	endtask

	task wr(input [16:0] a, input [31:0] d);
		begin
			@(negedge clk);
			reg_waddr = a;
			reg_wdata = d;
			reg_wr = 1'b1;
			#1;
			if (hcr_we !== 1'b0) begin
				errs = errs + 1;
				$display("FAIL write %h decoded (hcr_we = %b)", a, hcr_we);
			end
			@(negedge clk);
			reg_wr = 1'b0;
		end
	endtask

	initial begin
		#22 rst_n = 1'b1;
		/* After reset both words read 0. */
		rd(17'h0007C, 32'd0);
		rd(17'h00088, 32'd0);
		/* The live value, with a non-zero x_rdata beside it (not ORed in). */
		diag_v = 32'hA5C31E87;
		repeat (3) @(posedge clk);
		rd(17'h0007C, 32'hA5C31E87);
		rd(17'h00088, 32'd0);
		/* The snapshot: 0x088 keeps the value at the pulse, 0x07C follows the input. */
		@(negedge clk);
		snap = 1'b1;
		@(negedge clk);
		snap = 1'b0;
		diag_v = 32'h5A3CE178;
		repeat (3) @(posedge clk);
		rd(17'h0007C, 32'h5A3CE178);
		rd(17'h00088, 32'hA5C31E87);
		/* Neighbours and aliases read 0 (0x078 is the retired DIAG_CP_STATUS). */
		rd(17'h00074, 32'd0);
		rd(17'h00078, 32'd0);
		rd(17'h00080, 32'd0);
		rd(17'h00084, 32'd0);
		rd(17'h0008C, 32'd0);
		rd(17'h1007C, 32'd0);
		rd(17'h10088, 32'd0);
		rd(17'h0027C, 32'd0);
		rd(17'h00288, 32'd0);
		rd(17'h0047C, 32'd0);
		rd(17'h00488, 32'd0);
		rd(17'h0007D, 32'd0);
		rd(17'h0008A, 32'd0);
		/* The window offsets with the same [11:2] pattern + bit 8 return x_rdata alone. */
		rd(17'h0017C, XR);
		rd(17'h00188, XR);
		/* Reads on consecutive cycles. */
		rd(17'h00000, 32'h47484349);
		rd2(17'h0007C, 32'h5A3CE178, 17'h00000, 32'h47484349);
		rd2(17'h00000, 32'h47484349, 17'h00088, 32'hA5C31E87);
		rd2(17'h00088, 32'hA5C31E87, 17'h0017C, XR);
		rd2(17'h0017C, XR, 17'h0007C, 32'h5A3CE178);
		rd2(17'h0007C, 32'h5A3CE178, 17'h00088, 32'hA5C31E87);
		rd2(17'h00088, 32'hA5C31E87, 17'h00188, XR);
		rd2(17'h00188, XR, 17'h00088, 32'hA5C31E87);
		rd2(17'h0007C, 32'h5A3CE178, 17'h00008, 32'h1);
		/* Writes are not decoded and change nothing. */
		wr(17'h0007C, 32'hFFFFFFFF);
		wr(17'h00088, 32'hFFFFFFFF);
		rd(17'h0007C, 32'h5A3CE178);
		rd(17'h00088, 32'hA5C31E87);
		/* 0x088 stays when the input changes and is cleared by rst_n. */
		diag_v = 32'd0;
		repeat (3) @(posedge clk);
		rd(17'h0007C, 32'd0);
		rd(17'h00088, 32'hA5C31E87);
		#3 rst_n = 1'b0;
		#20 rst_n = 1'b1;
		rd(17'h00088, 32'd0);
		rd(17'h0007C, 32'd0);
		if (errs == 0)
			$display("PASS atg_cp_regs_diag");
		else
			$display("FAIL atg_cp_regs_diag: %0d errors", errs);
		$finish;
	end
endmodule

`default_nettype wire
