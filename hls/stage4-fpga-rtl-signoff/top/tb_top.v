/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * tb_top: Self-checking Verilog-2005 full-chip smoke testbench for board-top
 * compatible atg_top.
 *   1. AXI4 Slave s_* MMIO REG_MAGIC (0x4748_4349) read (32-bit & 64-bit)
 *   2. AXI4 Slave s_* write REG_IRQ_ENABLE and CTRL.RUN (0x0000_0042) + readback
 *   3. AXI4 Slave s_* external register bus xr_* write/read (>= 17'h1F000)
 *   4. AXI4 Master m_* responder & tie-off / status checks
 */

`timescale 1ns / 1ps
`default_nettype none

module tb_top;

	localparam integer S_ID_W  = 4;
	localparam integer S_LEN_W = 8;
	localparam integer DATA_W  = 512;

	localparam [16:0] REG_MAGIC      = 17'h0_0000;
	localparam [16:0] REG_VERSION    = 17'h0_0004;
	localparam [16:0] REG_CTRL       = 17'h0_0014;
	localparam [16:0] REG_IRQ_ENABLE = 17'h0_003C;
	localparam [16:0] REG_XR_TEST    = 17'h1_F000;
	localparam [31:0] GHCI_MAGIC     = 32'h4748_4349;

	reg                 clk;
	reg                 rst_n;
	wire                irq;
	reg                 mem_ready;
	wire                win_en;

	/* AXI4 Slave s_* */
	reg  [16:0]         s_awaddr;
	reg  [S_ID_W-1:0]   s_awid;
	reg                 s_awvalid;
	wire                s_awready;
	reg  [63:0]         s_wdata;
	reg  [7:0]          s_wstrb;
	reg                 s_wlast;
	reg                 s_wvalid;
	wire                s_wready;
	wire [S_ID_W-1:0]   s_bid;
	wire [1:0]          s_bresp;
	wire                s_bvalid;
	reg                 s_bready;
	reg  [16:0]         s_araddr;
	reg  [S_ID_W-1:0]   s_arid;
	reg  [S_LEN_W-1:0]  s_arlen;
	reg                 s_arvalid;
	wire                s_arready;
	wire [63:0]         s_rdata;
	wire [S_ID_W-1:0]   s_rid;
	wire [1:0]          s_rresp;
	wire                s_rlast;
	wire                s_rvalid;
	reg                 s_rready;

	/* AXI4 Master m_* */
	wire                m_awid;
	reg                 m_bid;
	wire                m_arid;
	reg                 m_rid;
	wire [63:0]         m_awaddr;
	wire [7:0]          m_awlen;
	wire [2:0]          m_awsize;
	wire [1:0]          m_awburst;
	wire [3:0]          m_awcache;
	wire [2:0]          m_awprot;
	wire                m_awvalid;
	reg                 m_awready;
	wire [DATA_W-1:0]   m_wdata;
	wire [DATA_W/8-1:0] m_wstrb;
	wire                m_wlast;
	wire                m_wvalid;
	reg                 m_wready;
	reg  [1:0]          m_bresp;
	reg                 m_bvalid;
	wire                m_bready;
	wire [63:0]         m_araddr;
	wire [7:0]          m_arlen;
	wire [2:0]          m_arsize;
	wire [1:0]          m_arburst;
	wire [3:0]          m_arcache;
	wire [2:0]          m_arprot;
	wire                m_arvalid;
	reg                 m_arready;
	reg  [DATA_W-1:0]   m_rdata;
	reg  [1:0]          m_rresp;
	reg                 m_rlast;
	reg                 m_rvalid;
	wire                m_rready;

	/* External Board Register Bus */
	wire                xr_wr;
	wire [16:0]         xr_waddr;
	wire [31:0]         xr_wdata;
	wire [3:0]          xr_wstrb;
	wire                xr_rd;
	wire [16:0]         xr_raddr;
	reg  [31:0]         xr_rdata;

	/* External AMB Port */
	wire                x_req_ready;
	wire                x_rsp_valid;
	wire                x_rsp_write;
	wire [7:0]          x_rsp_tag;
	wire [511:0]        x_rsp_rdata;
	wire                x_rsp_error;

	/* JTAG Register Bus */
	reg                 j_wr;
	reg  [16:0]         j_waddr;
	reg  [31:0]         j_wdata;
	reg  [3:0]          j_wstrb;
	reg                 j_rd;
	reg  [16:0]         j_raddr;
	wire [31:0]         j_rdata;
	wire                j_busy;

	/* Pixel Clock Domain & Display / I2C */
	reg                 pclk;
	reg                 prst_n;
	wire                pclk_sel;
	wire [29:0]         tmds;
	wire [23:0]         px_rgb;
	wire                px_de;
	wire                px_hs;
	wire                px_vs;
	wire                scl_t;
	wire                sda_t;

	atg_top #(
		.S_ID_W  (S_ID_W),
		.S_LEN_W (S_LEN_W),
		.DATA_W  (DATA_W)
	) dut (
		.clk         (clk),
		.rst_n       (rst_n),
		.irq         (irq),
		.mem_ready   (mem_ready),
		.win_en      (win_en),
		.s_awaddr    (s_awaddr),
		.s_awid      (s_awid),
		.s_awvalid   (s_awvalid),
		.s_awready   (s_awready),
		.s_wdata     (s_wdata),
		.s_wstrb     (s_wstrb),
		.s_wlast     (s_wlast),
		.s_wvalid    (s_wvalid),
		.s_wready    (s_wready),
		.s_bid       (s_bid),
		.s_bresp     (s_bresp),
		.s_bvalid    (s_bvalid),
		.s_bready    (s_bready),
		.s_araddr    (s_araddr),
		.s_arid      (s_arid),
		.s_arlen     (s_arlen),
		.s_arvalid   (s_arvalid),
		.s_arready   (s_arready),
		.s_rdata     (s_rdata),
		.s_rid       (s_rid),
		.s_rresp     (s_rresp),
		.s_rlast     (s_rlast),
		.s_rvalid    (s_rvalid),
		.s_rready    (s_rready),
		.m_awid      (m_awid),
		.m_bid       (m_bid),
		.m_arid      (m_arid),
		.m_rid       (m_rid),
		.m_awaddr    (m_awaddr),
		.m_awlen     (m_awlen),
		.m_awsize    (m_awsize),
		.m_awburst   (m_awburst),
		.m_awcache   (m_awcache),
		.m_awprot    (m_awprot),
		.m_awvalid   (m_awvalid),
		.m_awready   (m_awready),
		.m_wdata     (m_wdata),
		.m_wstrb     (m_wstrb),
		.m_wlast     (m_wlast),
		.m_wvalid    (m_wvalid),
		.m_wready    (m_wready),
		.m_bresp     (m_bresp),
		.m_bvalid    (m_bvalid),
		.m_bready    (m_bready),
		.m_araddr    (m_araddr),
		.m_arlen     (m_arlen),
		.m_arsize    (m_arsize),
		.m_arburst   (m_arburst),
		.m_arcache   (m_arcache),
		.m_arprot    (m_arprot),
		.m_arvalid   (m_arvalid),
		.m_arready   (m_arready),
		.m_rdata     (m_rdata),
		.m_rresp     (m_rresp),
		.m_rlast     (m_rlast),
		.m_rvalid    (m_rvalid),
		.m_rready    (m_rready),
		.xr_wr       (xr_wr),
		.xr_waddr    (xr_waddr),
		.xr_wdata    (xr_wdata),
		.xr_wstrb    (xr_wstrb),
		.xr_rd       (xr_rd),
		.xr_raddr    (xr_raddr),
		.xr_rdata    (xr_rdata),
		.x_req_valid (1'b0),
		.x_req_ready (x_req_ready),
		.x_req_write (1'b0),
		.x_req_line  (26'd0),
		.x_req_be    (64'd0),
		.x_req_wdata (512'd0),
		.x_req_tag   (8'd0),
		.x_rsp_valid (x_rsp_valid),
		.x_rsp_write (x_rsp_write),
		.x_rsp_tag   (x_rsp_tag),
		.x_rsp_rdata (x_rsp_rdata),
		.x_rsp_error (x_rsp_error),
		.x_vsync     (1'b0),
		.j_wr        (j_wr),
		.j_waddr     (j_waddr),
		.j_wdata     (j_wdata),
		.j_wstrb     (j_wstrb),
		.j_rd        (j_rd),
		.j_raddr     (j_raddr),
		.j_rdata     (j_rdata),
		.j_busy      (j_busy),
		.pclk        (pclk),
		.prst_n      (prst_n),
		.pclk_sel    (pclk_sel),
		.tmds        (tmds),
		.px_rgb      (px_rgb),
		.px_de       (px_de),
		.px_hs       (px_hs),
		.px_vs       (px_vs),
		.scl_t       (scl_t),
		.scl_i       (1'b1),
		.sda_t       (sda_t),
		.sda_i       (1'b1)
	);

	initial clk = 1'b0;
	always #5 clk = ~clk;

	initial pclk = 1'b0;
	always #20 pclk = ~pclk;

	/* External register slave model for >= 17'h1F000 */
	reg [31:0] xr_reg_val;
	always @(posedge clk) begin
		if (!rst_n) begin
			xr_reg_val <= 32'd0;
			xr_rdata   <= 32'd0;
		end else begin
			if (xr_wr && (xr_waddr == REG_XR_TEST)) begin
				xr_reg_val <= xr_wdata;
			end
			if (xr_rd) begin
				xr_rdata <= (xr_raddr == REG_XR_TEST) ? xr_reg_val : 32'hDEAD_BEEF;
			end
		end
	end

	/* Simple AXI4 Slave responder on m_* */
	reg m_wr_aw_seen;
	reg m_wr_w_seen;
	reg m_wr_awid_q;
	always @(posedge clk) begin
		if (!rst_n) begin
			m_awready    <= 1'b1;
			m_wready     <= 1'b1;
			m_bvalid     <= 1'b0;
			m_bresp      <= 2'b00;
			m_bid        <= 1'b0;
			m_arready    <= 1'b1;
			m_rvalid     <= 1'b0;
			m_rdata      <= 512'd0;
			m_rresp      <= 2'b00;
			m_rlast      <= 1'b0;
			m_rid        <= 1'b0;
			m_wr_aw_seen <= 1'b0;
			m_wr_w_seen  <= 1'b0;
			m_wr_awid_q  <= 1'b0;
		end else begin
			if (m_bvalid && m_bready) begin
				m_bvalid <= 1'b0;
			end
			if (m_awvalid && m_awready) begin
				m_wr_aw_seen <= 1'b1;
				m_wr_awid_q  <= m_awid;
			end
			if (m_wvalid && m_wready && m_wlast) begin
				m_wr_w_seen <= 1'b1;
			end
			if ((m_wr_aw_seen || (m_awvalid && m_awready)) &&
			    (m_wr_w_seen  || (m_wvalid && m_wready && m_wlast))) begin
				m_bvalid     <= 1'b1;
				m_bresp      <= 2'b00;
				m_bid        <= (m_awvalid && m_awready) ? m_awid : m_wr_awid_q;
				m_wr_aw_seen <= 1'b0;
				m_wr_w_seen  <= 1'b0;
			end

			if (m_rvalid && m_rready) begin
				m_rvalid <= 1'b0;
			end
			if (m_arvalid && m_arready) begin
				m_rvalid <= 1'b1;
				m_rdata  <= {16{32'h0011_2233}};
				m_rresp  <= 2'b00;
				m_rlast  <= 1'b1;
				m_rid    <= m_arid;
			end
		end
	end

	task axi_write32;
		input [16:0] addr;
		input [31:0] data;
		reg aw_done;
		reg w_done;
		begin
			aw_done = 1'b0;
			w_done  = 1'b0;
			@(negedge clk);
			s_awaddr  = addr;
			s_awid    = 4'd1;
			s_awvalid = 1'b1;
			s_wdata   = addr[2] ? {data, 32'd0} : {32'd0, data};
			s_wstrb   = addr[2] ? 8'hF0 : 8'h0F;
			s_wlast   = 1'b1;
			s_wvalid  = 1'b1;
			while (!aw_done || !w_done) begin
				@(posedge clk);
				if (s_awvalid && s_awready) aw_done = 1'b1;
				if (s_wvalid  && s_wready)  w_done  = 1'b1;
				@(negedge clk);
				if (aw_done) s_awvalid = 1'b0;
				if (w_done)  s_wvalid  = 1'b0;
			end
			while (!s_bvalid) @(posedge clk);
			if (s_bresp !== 2'b00 || s_bid !== 4'd1) begin
				$display("FAIL: axi_write32 bad BRESP=%b BID=%0d", s_bresp, s_bid);
				$finish;
			end
			@(posedge clk);
		end
	endtask

	task axi_read64;
		input  [16:0] addr;
		output [63:0] rdata;
		begin
			@(negedge clk);
			s_araddr  = addr;
			s_arid    = 4'd2;
			s_arlen   = 8'd0;
			s_arvalid = 1'b1;
			@(posedge clk);
			while (!s_arready) @(posedge clk);
			@(negedge clk);
			s_arvalid = 1'b0;
			while (!s_rvalid) @(posedge clk);
			rdata = s_rdata;
			if (s_rresp !== 2'b00 || s_rid !== 4'd2 || s_rlast !== 1'b1) begin
				$display("FAIL: axi_read64 bad RRESP=%b RID=%0d RLAST=%b", s_rresp, s_rid, s_rlast);
				$finish;
			end
			@(posedge clk);
		end
	endtask

	reg [63:0] rd64;

	initial begin
		#500000;
		$display("FAIL: watchdog timeout");
		$finish;
	end

	initial begin
		rst_n     = 1'b0;
		prst_n    = 1'b0;
		mem_ready = 1'b1;
		s_awaddr  = 17'd0;
		s_awid    = 4'd0;
		s_awvalid = 1'b0;
		s_wdata   = 64'd0;
		s_wstrb   = 8'd0;
		s_wlast   = 1'b0;
		s_wvalid  = 1'b0;
		s_bready  = 1'b1;
		s_araddr  = 17'd0;
		s_arid    = 4'd0;
		s_arlen   = 8'd0;
		s_arvalid = 1'b0;
		s_rready  = 1'b1;
		j_wr      = 1'b0;
		j_waddr   = 17'd0;
		j_wdata   = 32'd0;
		j_wstrb   = 4'd0;
		j_rd      = 1'b0;
		j_raddr   = 17'd0;

		repeat (6) @(posedge clk);
		@(negedge clk);
		rst_n  = 1'b1;
		prst_n = 1'b1;
		repeat (4) @(posedge clk);

		/* Check board-top tie-offs and status outputs */
		if (win_en !== 1'b1 || pclk_sel !== 1'b0 || scl_t !== 1'b1 || sda_t !== 1'b1 ||
		    x_req_ready !== 1'b0 || x_rsp_valid !== 1'b0) begin
			$display("FAIL: tie-off mismatch win_en=%b pclk_sel=%b scl_t=%b sda_t=%b",
				win_en, pclk_sel, scl_t, sda_t);
			$finish;
		end

		/* Test 1: AXI4 Slave read REG_MAGIC (64-bit at 0x000) */
		axi_read64(REG_MAGIC, rd64);
		if (rd64[31:0] !== GHCI_MAGIC) begin
			$display("FAIL: REG_MAGIC expected 0x%08x, got 0x%08x", GHCI_MAGIC, rd64[31:0]);
			$finish;
		end
		$display("PASS: AXI4 Slave REG_MAGIC = 0x%08x (REG_VERSION = 0x%08x)",
			rd64[31:0], rd64[63:32]);

		/* Test 1b: AXI4 Slave 32-bit upper-half read at REG_VERSION (0x004) */
		axi_read64(REG_VERSION, rd64);
		if (rd64[31:0] !== rd64[63:32]) begin
			$display("FAIL: REG_VERSION 32-bit lane duplication mismatch: 0x%016x", rd64);
			$finish;
		end

		/* Test 2: AXI4 Slave write REG_IRQ_ENABLE and CTRL.RUN (0x0000_0042) + readback */
		axi_write32(REG_IRQ_ENABLE, 32'h0000_0001);
		axi_write32(REG_CTRL,       32'h0000_0042);
		axi_read64(REG_IRQ_ENABLE, rd64);
		if (rd64[63:32] !== 32'h0000_0001) begin
			$display("FAIL: REG_IRQ_ENABLE readback expected 0x00000001, got 0x%08x", rd64[63:32]);
			$finish;
		end
		axi_read64(REG_CTRL, rd64);
		if (rd64[63:32] !== 32'h0000_0042) begin
			$display("FAIL: REG_CTRL readback expected 0x00000042, got 0x%08x", rd64[63:32]);
			$finish;
		end
		$display("PASS: AXI4 Slave CTRL.RUN write & readback = 0x%08x", rd64[63:32]);

		/* Test 3: External register bus xr_* (>= 17'h1F000) */
		axi_write32(REG_XR_TEST, 32'hCAFE_BABE);
		axi_read64(REG_XR_TEST, rd64);
		if (rd64[31:0] !== 32'hCAFE_BABE) begin
			$display("FAIL: xr_rdata expected 0xCAFEBABE, got 0x%08x", rd64[31:0]);
			$finish;
		end
		$display("PASS: AXI4 Slave external xr_* write/read = 0x%08x", rd64[31:0]);

		/* Test 4: AXI4 Master idle sanity */
		if (m_awvalid !== 1'b0 || m_arvalid !== 1'b0 || m_wvalid !== 1'b0) begin
			$display("FAIL: AXI4 Master unexpected active request at idle");
			$finish;
		end
		$display("PASS: AXI4 Master m_* idle check");

		$display("ALL TESTS PASSED");
		$finish;
	end

endmodule

`default_nettype wire
