/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 * sim-sources: rtl/soc/mp1/pcierp/mp_pcie_rp_ecam.v
 */

`timescale 1ns / 1ps

module mp_pcie_rp_ecam_cap_tb;
	reg clk = 0;
	always #2 clk = ~clk; /* 250 MHz */
	reg rst_n = 0;

	reg  [27:0]  s_awaddr = 28'd0, s_araddr = 28'd0;
	reg          s_awvalid = 0, s_wvalid = 0, s_arvalid = 0;
	reg  [31:0]  s_wdata = 32'd0;
	reg  [3:0]   s_wstrb = 4'hF;
	wire         s_awready, s_wready, s_bvalid, s_arready, s_rvalid;
	wire [1:0]   s_bresp, s_rresp;
	wire [31:0]  s_rdata;

	wire [7:0]   cfg_pri_bus, cfg_sec_bus, cfg_sub_bus;
	wire         cfg_bme, cfg_mse;
	wire         err_to, err_ur, err_ca;

	wire [127:0] rq_tdata;
	wire [3:0]   rq_tkeep;
	wire [61:0]  rq_tuser;
	wire         rq_tlast, rq_tvalid, rq_cancel, rq_abort_mid;
	reg          rq_tready = 1'b1;
	reg          rq_sop_tx = 1'b0;

	reg  [127:0] rc_tdata = 128'd0;
	reg  [3:0]   rc_tkeep = 4'hF;
	reg  [74:0]  rc_tuser = 75'd0;
	reg          rc_tlast = 1'b1;
	reg          rc_tvalid = 1'b0;
	wire         rc_tready;

	mp_pcie_rp_ecam #(
		.CRS_MAX_RETRIES(4'd2),
		.CRS_RETRY_DELAY(16'd8)
	) dut (
		.clk(clk), .rst_n(rst_n),
		.s_ecam_awaddr(s_awaddr), .s_ecam_awprot(3'd0), .s_ecam_awvalid(s_awvalid), .s_ecam_awready(s_awready),
		.s_ecam_wdata(s_wdata), .s_ecam_wstrb(s_wstrb), .s_ecam_wvalid(s_wvalid), .s_ecam_wready(s_wready),
		.s_ecam_bresp(s_bresp), .s_ecam_bvalid(s_bvalid), .s_ecam_bready(1'b1),
		.s_ecam_araddr(s_araddr), .s_ecam_arprot(3'd0), .s_ecam_arvalid(s_arvalid), .s_ecam_arready(s_arready),
		.s_ecam_rdata(s_rdata), .s_ecam_rresp(s_rresp), .s_ecam_rvalid(s_rvalid), .s_ecam_rready(1'b1),
		.user_lnk_up_i(1'b1),
		.cfg_current_speed_i(2'b10),
		.cfg_negotiated_width_i(3'd2),
		.ecam_en_i(1'b1),
		.cpl_timeout_cycles_i(24'd256),
		.cfg_pri_bus_o(cfg_pri_bus), .cfg_sec_bus_o(cfg_sec_bus), .cfg_sub_bus_o(cfg_sub_bus),
		.cfg_bme_o(cfg_bme), .cfg_mse_o(cfg_mse),
		.err_ecam_to_o(err_to), .err_ecam_ur_o(err_ur), .err_ecam_ca_o(err_ca),
		.rq_tdata(rq_tdata), .rq_tkeep(rq_tkeep), .rq_tuser(rq_tuser),
		.rq_tlast(rq_tlast), .rq_tvalid(rq_tvalid), .rq_tready(rq_tready),
		.rq_sop_tx_i(rq_sop_tx), .rq_cancel_o(rq_cancel), .rq_abort_mid_o(rq_abort_mid),
		.rc_tdata(rc_tdata), .rc_tkeep(rc_tkeep), .rc_tuser(rc_tuser),
		.rc_tlast(rc_tlast), .rc_tvalid(rc_tvalid), .rc_tready(rc_tready)
	);

	integer errs = 0;
	reg [31:0] rd;
	reg [1:0]  rr, br;
	reg [7:0]  cap_tag;

	task ecam_rd(input [27:0] addr, output [31:0] rdata, output [1:0] rresp);
		begin
			@(negedge clk);
			s_araddr  = addr;
			s_arvalid = 1'b1;
			@(posedge clk);
			while (!s_arready) @(posedge clk);
			@(negedge clk);
			s_arvalid = 1'b0;
			@(posedge clk);
			while (!s_rvalid) @(posedge clk);
			rdata = s_rdata;
			rresp = s_rresp;
			@(negedge clk);
		end
	endtask

	task ecam_wr(input [27:0] addr, input [31:0] wdata, output [1:0] bresp);
		begin
			@(negedge clk);
			s_awaddr  = addr;
			s_awvalid = 1'b1;
			s_wdata   = wdata;
			s_wvalid  = 1'b1;
			@(posedge clk);
			while (!(s_awready && s_wready)) @(posedge clk);
			@(negedge clk);
			s_awvalid = 1'b0;
			s_wvalid  = 1'b0;
			@(posedge clk);
			while (!s_bvalid) @(posedge clk);
			bresp = s_bresp;
			@(negedge clk);
		end
	endtask

	initial begin
		repeat (4) @(negedge clk);
		rst_n = 1;
		repeat (2) @(negedge clk);

		/* 1. Verify PCIe Cap offsets (base 0x40):
		 *    0x40 = PCIe Cap, 0x58 = Slot Ctrl/Stat (0),
		 *    0x5C = Root Ctrl/Cap (RootCap[0]=1), 0x60 = Root Status (0) */
		ecam_rd(28'h000_0040, rd, rr);
		if (rd !== 32'h0042_0010 || rr !== 2'b00) begin
			$display("FAIL 0x40 PCIe Cap: got %h resp=%b", rd, rr);
			errs = errs + 1;
		end

		ecam_rd(28'h000_0058, rd, rr);
		if (rd !== 32'h0000_0000 || rr !== 2'b00) begin
			$display("FAIL 0x58 Slot Ctrl/Stat reset: got %h (exp 00000000)", rd);
			errs = errs + 1;
		end

		ecam_rd(28'h000_005C, rd, rr);
		if (rd !== 32'h0001_0000 || rr !== 2'b00) begin
			$display("FAIL 0x5C Root Ctrl/Cap reset: got %h (exp 00010000)", rd);
			errs = errs + 1;
		end

		ecam_rd(28'h000_0060, rd, rr);
		if (rd !== 32'h0000_0000 || rr !== 2'b00) begin
			$display("FAIL 0x60 Root Status reset: got %h (exp 00000000)", rd);
			errs = errs + 1;
		end

		/* 2. Writing 0x58 (unimplemented Slot Ctrl) must NOT modify 0x5C */
		ecam_wr(28'h000_0058, 32'h0000_0010, br);
		ecam_rd(28'h000_0058, rd, rr);
		if (rd !== 32'h0000_0000) begin
			$display("FAIL 0x58 writable: got %h (exp 00000000)", rd);
			errs = errs + 1;
		end
		ecam_rd(28'h000_005C, rd, rr);
		if (rd !== 32'h0001_0000) begin
			$display("FAIL 0x5C affected by 0x58 write: got %h (exp 00010000)", rd);
			errs = errs + 1;
		end

		/* 3. Enable CRS Software Visibility via spec offset 0x5C bit 4 */
		ecam_wr(28'h000_005C, 32'h0000_0010, br);
		ecam_rd(28'h000_005C, rd, rr);
		if (rd !== 32'h0001_0010 || br !== 2'b00) begin
			$display("FAIL 0x5C Root Ctrl write/readback: got %h (exp 00010010)", rd);
			errs = errs + 1;
		end

		/* 4. Configure sec_bus=1, sub_bus=1 at 0x18 and verify CRS SV returns 0xFFFF_0001 */
		ecam_wr(28'h000_0018, 32'h0001_0100, br);

		/* Start downstream Vendor ID read (Bus 1, Dev 0, Fn 0, Reg 0x00) */
		@(negedge clk);
		s_araddr  = 28'h010_0000;
		s_arvalid = 1'b1;
		@(posedge clk);
		while (!s_arready) @(posedge clk);
		@(negedge clk);
		s_arvalid = 1'b0;

		/* Wait for RQ CfgRd0 beat */
		while (!rq_tvalid) @(posedge clk);
		cap_tag = rq_tdata[103:96];
		@(negedge clk);
		rq_sop_tx = 1'b1;
		@(posedge clk);
		@(negedge clk);
		rq_sop_tx = 1'b0;

		/* Return CRS completion (status = 3'b010, req_completed = 1) */
		rc_tdata        = 128'd0;
		rc_tdata[30]    = 1'b1;
		rc_tdata[45:43] = 3'b010;
		rc_tdata[71:64] = cap_tag;
		rc_tlast        = 1'b1;
		rc_tvalid       = 1'b1;
		@(posedge clk);
		@(negedge clk);
		rc_tvalid       = 1'b0;

		/* Wait for ECAM AXI read response */
		@(posedge clk);
		while (!s_rvalid) @(posedge clk);
		if (s_rdata !== 32'hFFFF_0001 || s_rresp !== 2'b00) begin
			$display("FAIL CRS SV via 0x5C: rdata=%h (exp FFFF0001) rresp=%b", s_rdata, s_rresp);
			errs = errs + 1;
		end

		if (errs != 0) begin
			$display("FAIL mp_pcie_rp_ecam_cap_tb: %0d errors", errs);
			$fatal(1);
		end
		$display("PASS mp_pcie_rp_ecam_cap_tb: PCIe Cap offsets 0x58/0x5C/0x60 and CRS SV verified");
		$finish;
	end

	initial begin
		#200000;
		$display("FAIL mp_pcie_rp_ecam_cap_tb: WATCHDOG TIMEOUT");
		$fatal(1);
	end
endmodule
