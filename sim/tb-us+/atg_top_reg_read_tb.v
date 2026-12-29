/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_top_reg_read_tb: end-to-end CP register read verification on atg_top
 * across both host MMIO (am_axi_regs) and JTAG (am_jtag_regs).
 * Checks A -> B -> A, 64-bit LO+HI reads, multi-beat bursts, and
 * read-immediately-after-write.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_top_reg_read_tb;
	`include "ghci_regs.vh"

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	integer errors = 0;

	/* Host AXI4/AXI3 slave port (64-bit) */
	reg  [16:0] h_awaddr  = 17'd0;
	reg  [11:0] h_awid    = 12'd0;
	reg         h_awvalid = 1'b0;
	wire        h_awready;
	reg  [63:0] h_wdata   = 64'd0;
	reg  [7:0]  h_wstrb   = 8'd0;
	reg         h_wlast   = 1'b0;
	reg         h_wvalid  = 1'b0;
	wire        h_wready;
	wire [11:0] h_bid;
	wire [1:0]  h_bresp;
	wire        h_bvalid;
	reg         h_bready  = 1'b0;
	reg  [16:0] h_araddr  = 17'd0;
	reg  [11:0] h_arid    = 12'd0;
	reg  [3:0]  h_arlen   = 4'd0;
	reg         h_arvalid = 1'b0;
	wire        h_arready;
	wire [63:0] h_rdata;
	wire [11:0] h_rid;
	wire [1:0]  h_rresp;
	wire        h_rlast;
	wire        h_rvalid;
	reg         h_rready  = 1'b0;

	/* JTAG TAP + am_jtag_regs */
	wire        tck, tdi, tdo, sel, capture, shift, update;
	wire        j_wr, j_rd, j_busy;
	wire [16:0] j_waddr, j_raddr;
	wire [31:0] j_wdata, j_rdata;
	wire [3:0]  j_wstrb;

	BSCANE2 #(.JTAG_CHAIN(2), .TCK_HALF(20)) u_bscan (
		.CAPTURE(capture), .DRCK(), .RESET(), .RUNTEST(), .SEL(sel), .SHIFT(shift),
		.TCK(tck), .TDI(tdi), .TMS(), .UPDATE(update), .TDO(tdo)
	);

	am_jtag_regs #(.RD_LAT(2)) u_jtag (
		.clk(clk), .rst_n(rst_n),
		.tck(tck), .tdi(tdi), .tdo(tdo), .sel(sel), .capture(capture),
		.shift(shift), .update(update),
		.reg_wr(j_wr), .reg_waddr(j_waddr), .reg_wdata(j_wdata), .reg_wstrb(j_wstrb),
		.reg_rd(j_rd), .reg_raddr(j_raddr), .reg_rdata(j_rdata), .bus_busy(j_busy)
	);

	atg_top #(
		.GCLK_HZ(32'd100000000),
		.LINE_BYTES(32), .LINE_SHIFT(5), .DATA_W(64),
		.HAS_JTAG(1), .HAS_BLT(0), .HAS_L2(0), .HAS_DISP(0)
	) dut (
		.clk(clk), .rst_n(rst_n), .irq(), .mem_ready(1'b1),
		.s_awaddr(h_awaddr), .s_awid(h_awid), .s_awvalid(h_awvalid), .s_awready(h_awready),
		.s_wdata(h_wdata), .s_wstrb(h_wstrb), .s_wlast(h_wlast), .s_wvalid(h_wvalid),
		.s_wready(h_wready), .s_bid(h_bid), .s_bresp(h_bresp), .s_bvalid(h_bvalid),
		.s_bready(h_bready), .s_araddr(h_araddr), .s_arid(h_arid), .s_arlen(h_arlen),
		.s_arvalid(h_arvalid), .s_arready(h_arready), .s_rdata(h_rdata), .s_rid(h_rid),
		.s_rresp(h_rresp), .s_rlast(h_rlast), .s_rvalid(h_rvalid), .s_rready(h_rready),
		.m_awid(), .m_bid(1'b0), .m_arid(), .m_rid(1'b0),
		.m_awaddr(), .m_awlen(), .m_awsize(), .m_awburst(),
		.m_awcache(), .m_awprot(), .m_awvalid(), .m_awready(1'b1),
		.m_wdata(), .m_wstrb(), .m_wlast(), .m_wvalid(), .m_wready(1'b1),
		.m_bresp(2'b00), .m_bvalid(1'b0), .m_bready(),
		.m_araddr(), .m_arlen(), .m_arsize(), .m_arburst(),
		.m_arcache(), .m_arprot(), .m_arvalid(), .m_arready(1'b1),
		.m_rdata(64'd0), .m_rresp(2'b00), .m_rlast(1'b0), .m_rvalid(1'b0), .m_rready(),
		.xr_wr(), .xr_waddr(), .xr_wdata(), .xr_wstrb(), .xr_rd(), .xr_raddr(),
		.xr_rdata(32'd0),
		.x_req_valid(1'b0), .x_req_ready(), .x_req_write(1'b0), .x_req_line(27'd0),
		.x_req_be(32'd0), .x_req_wdata(256'd0), .x_req_tag(8'd0),
		.x_rsp_valid(), .x_rsp_write(), .x_rsp_tag(), .x_rsp_rdata(), .x_rsp_error(),
		.x_vsync(1'b0),
		.pclk(1'b0), .prst_n(1'b0), .scl_i(1'b1), .sda_i(1'b1),
		.j_wr(j_wr), .j_waddr(j_waddr), .j_wdata(j_wdata), .j_wstrb(j_wstrb),
		.j_rd(j_rd), .j_raddr(j_raddr), .j_rdata(j_rdata), .j_busy(j_busy)
	);

	task fail_msg;
		input [8*80-1:0] msg;
		begin
			errors = errors + 1;
			$display("FAIL atg_top_reg_read: %0s at %0t", msg, $time);
		end
	endtask

	/* MMIO 64-bit AXI write */
	task axi_write64;
		input [16:0] addr;
		input [63:0] data;
		input [7:0]  strb;
		begin
			@(negedge clk);
			h_awaddr  = addr;
			h_awid    = 12'h0A1;
			h_awvalid = 1'b1;
			h_wdata   = data;
			h_wstrb   = strb;
			h_wlast   = 1'b1;
			h_wvalid  = 1'b1;
			h_bready  = 1'b1;
			@(posedge clk);
			while (h_awvalid || h_wvalid) begin
				if (h_awvalid && h_awready) begin @(negedge clk); h_awvalid = 1'b0; end
				if (h_wvalid && h_wready)   begin @(negedge clk); h_wvalid  = 1'b0; h_wlast = 1'b0; end
				if (h_awvalid || h_wvalid)  @(posedge clk);
			end
			while (!h_bvalid) @(posedge clk);
			if (h_bresp !== 2'b00) fail_msg("axi_write64 bresp");
			@(negedge clk);
			h_bready = 1'b0;
		end
	endtask

	/* MMIO single 32-bit write (aligned to 4B) */
	task axi_write32;
		input [16:0] addr;
		input [31:0] data;
		begin
			if (addr[2])
				axi_write64({addr[16:3], 3'b000}, {data, 32'd0}, 8'hF0);
			else
				axi_write64({addr[16:3], 3'b000}, {32'd0, data}, 8'h0F);
		end
	endtask

	/* MMIO AXI read (single or burst) */
	task axi_read_check;
		input [16:0] addr;
		input [3:0]  len;
		input [63:0] exp_data;
		input [8*40-1:0] tag;
		integer beat;
		begin
			@(negedge clk);
			h_araddr  = addr;
			h_arid    = 12'h055;
			h_arlen   = len;
			h_arvalid = 1'b1;
			h_rready  = 1'b1;
			@(posedge clk);
			while (!h_arready) @(posedge clk);
			@(negedge clk);
			h_arvalid = 1'b0;
			for (beat = 0; beat <= len; beat = beat + 1) begin
				@(posedge clk);
				while (!h_rvalid) @(posedge clk);
				if (h_rdata !== exp_data) begin
					$display("FAIL %0s beat=%0d: got %016h exp %016h", tag, beat, h_rdata, exp_data);
					errors = errors + 1;
				end
				if (h_rlast !== (beat == len)) begin
					$display("FAIL %0s beat=%0d: rlast=%b exp=%b", tag, beat, h_rlast, (beat == len));
					errors = errors + 1;
				end
			end
			@(negedge clk);
			h_rready = 1'b0;
		end
	endtask

	/* JTAG 72-bit scan */
	task jtag_scan72;
		input  [7:0]  cmd;
		input  [31:0] addr;
		input  [31:0] data;
		output [71:0] got;
		reg [127:0] o;
		begin
			u_bscan.scan(72, {56'd0, data, addr, cmd}, o);
			got = o[71:0];
		end
	endtask

	task jtag_wait_done;
		output [31:0] rdata_out;
		reg [71:0] g;
		integer t;
		begin
			t = 0;
			jtag_scan72(8'd3, 32'd0, 32'd0, g);
			while (!g[0] && t < 64) begin
				t = t + 1;
				jtag_scan72(8'd3, 32'd0, 32'd0, g);
			end
			if (!g[0]) fail_msg("jtag timeout");
			rdata_out = g[71:40];
		end
	endtask

	task jtag_write32;
		input [16:0] addr;
		input [31:0] data;
		reg [71:0] g;
		reg [31:0] dummy;
		begin
			jtag_scan72(8'd1, {15'd0, addr}, data, g);
			jtag_wait_done(dummy);
		end
	endtask

	task jtag_read_check;
		input [16:0] addr;
		input [31:0] exp_data;
		input [8*40-1:0] tag;
		reg [71:0] g;
		reg [31:0] got;
		begin
			jtag_scan72(8'd2, {15'd0, addr}, 32'd0, g);
			jtag_wait_done(got);
			if (got !== exp_data) begin
				$display("FAIL %0s: got %08h exp %08h", tag, got, exp_data);
				errors = errors + 1;
			end
		end
	endtask

	localparam [31:0] VAL_A1 = 32'hA5A5_1234;
	localparam [31:0] VAL_B1 = 32'h0000_2000;
	localparam [31:0] VAL_A2 = 32'h1122_3344;
	localparam [31:0] VAL_B2 = 32'h0000_0080;

	initial begin
		u_bscan.idle(4);
		repeat (6) @(posedge clk);
		@(negedge clk);
		rst_n = 1'b1;
		repeat (4) @(posedge clk);

		/* 1. MMIO: Write A (0x028 RING_BASE_HI) and B (0x02C RING_SIZE), then A -> B -> A */
		axi_write32(GHCI_REG_RING_BASE_HI, VAL_A1);
		axi_write32(GHCI_REG_RING_SIZE,    VAL_B1);
		axi_read_check(GHCI_REG_RING_BASE_HI, 4'd0, {VAL_B1, VAL_A1}, "MMIO_64B_AB");
		axi_read_check(GHCI_REG_RING_SIZE,    4'd0, {VAL_B1, VAL_B1}, "MMIO_B_HI");
		axi_read_check(GHCI_REG_RING_BASE_HI, 4'd0, {VAL_B1, VAL_A1}, "MMIO_A_LO");
		axi_read_check(GHCI_REG_RING_SIZE,    4'd0, {VAL_B1, VAL_B1}, "MMIO_B_HI2");

		/* 2. MMIO: Read immediately after write on A (0x028) and B (0x030 RING_WPTR) */
		axi_write32(GHCI_REG_RING_BASE_HI, VAL_A2);
		axi_read_check(GHCI_REG_RING_BASE_HI, 4'd0, {VAL_B1, VAL_A2}, "MMIO_RAW_A2");
		axi_write32(GHCI_REG_RING_WPTR, VAL_B2);
		axi_read_check(GHCI_REG_RING_WPTR,    4'd0, {32'd0, VAL_B2},  "MMIO_RAW_WPTR");

		/* 3. MMIO: 64-bit LO+HI on MAGIC/VERSION and continuous 4-beat bursts (HI & LO+HI) */
		axi_read_check(GHCI_REG_MAGIC,        4'd0, {32'h0001_0000, GHCI_MAGIC_VALUE}, "MMIO_MAGIC_VER");
		axi_read_check(GHCI_REG_RING_SIZE,    4'd3, {VAL_B1, VAL_B1}, "MMIO_BURST_HI");
		axi_read_check(GHCI_REG_RING_BASE_HI, 4'd3, {VAL_B1, VAL_A2}, "MMIO_BURST_LOHI");

		/* 4. JTAG: A -> B -> A, LO+HI, and read immediately after write */
		jtag_read_check(GHCI_REG_RING_BASE_HI, VAL_A2,           "JTAG_READ_MMIO_A2");
		jtag_read_check(GHCI_REG_RING_SIZE,    VAL_B1,           "JTAG_READ_MMIO_B1");
		jtag_read_check(GHCI_REG_RING_BASE_HI, VAL_A2,           "JTAG_READ_A2_AGAIN");
		jtag_read_check(GHCI_REG_MAGIC,        GHCI_MAGIC_VALUE, "JTAG_MAGIC");
		jtag_read_check(GHCI_REG_VERSION,      32'h0001_0000,    "JTAG_VERSION");

		jtag_write32(GHCI_REG_RING_BASE_HI, 32'hDEAD_BEEF);
		jtag_read_check(GHCI_REG_RING_BASE_HI, 32'hDEAD_BEEF, "JTAG_RAW_A");
		jtag_write32(GHCI_REG_RING_SIZE,    32'h0000_4000);
		jtag_read_check(GHCI_REG_RING_SIZE,    32'h0000_4000, "JTAG_RAW_B");
		jtag_read_check(GHCI_REG_RING_BASE_HI, 32'hDEAD_BEEF, "JTAG_ABA_A");

		/* 5. Cross-check: JTAG write -> MMIO read */
		axi_read_check(GHCI_REG_RING_BASE_HI, 4'd0, {32'h0000_4000, 32'hDEAD_BEEF}, "MMIO_AFTER_JTAG");

		if (errors == 0)
			$display("PASS atg_top_reg_read");
		else
			$display("FAIL atg_top_reg_read: %0d errors", errors);
		$finish;
	end

	initial begin
		#500000;
		$display("FAIL atg_top_reg_read: timeout");
		$finish;
	end
endmodule

`default_nettype wire
