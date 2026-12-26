/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 * sim-sources: rtl/soc/mp1/eth/mp_eth_crc32.v rtl/soc/mp1/eth/mp_eth_mdio.v rtl/soc/mp1/eth/mp_eth_dma.v rtl/soc/mp1/eth/mp_eth_gmii.v
 */

`timescale 1ns / 1ps

module mp_eth_tx_mac_busy_tb;
	reg clk = 0;
	always #5 clk = ~clk; /* 100 MHz */

	reg gtx_clk = 0;
	always #4 gtx_clk = ~gtx_clk; /* 125 MHz */

	reg mii_tx_clk = 0;
	always #20 mii_tx_clk = ~mii_tx_clk; /* 25 MHz */

	reg rst_n = 0;
	reg gtx_rst_n = 0;

	/* AXI4-Lite control */
	reg  [15:0] s_awaddr = 0, s_araddr = 0;
	reg         s_awvalid = 0, s_wvalid = 0, s_arvalid = 0;
	reg  [31:0] s_wdata = 0;
	reg  [3:0]  s_wstrb = 4'hF;
	wire        s_awready, s_wready, s_bvalid, s_arready, s_rvalid;
	wire [1:0]  s_bresp, s_rresp;
	wire [31:0] s_rdata;

	/* 64-bit AXI4 DMA Master */
	wire [3:0]  m_awid, m_arid;
	wire [35:0] m_awaddr, m_araddr;
	wire [7:0]  m_awlen, m_arlen;
	wire [2:0]  m_awsize, m_arsize, m_awprot, m_arprot;
	wire [1:0]  m_awburst, m_arburst;
	wire [3:0]  m_awcache, m_arcache;
	wire        m_awvalid, m_wlast, m_wvalid, m_bready, m_arvalid, m_rready;
	wire [63:0] m_wdata;
	wire [7:0]  m_wstrb;
	reg         m_awready = 1, m_wready = 1, m_bvalid = 0, m_arready = 1, m_rvalid = 0, m_rlast = 0;
	reg  [3:0]  m_bid = 0, m_rid = 0;
	reg  [63:0] m_rdata = 0;

	wire       eth_gtx_clk_o, eth_tx_en_o, eth_tx_er_o, eth_rst_no, eth_mdc_o, eth_mdio_o, eth_mdio_oe, irq_o;
	wire [7:0] eth_txd_o;

	mp_eth_gmii #(.A_W(36), .SPEED_WIN_CYCLES(64)) dut (
		.clk(clk), .rst_n(rst_n),
		.s_axi_awaddr(s_awaddr), .s_axi_awprot(3'd0), .s_axi_awvalid(s_awvalid), .s_axi_awready(s_awready),
		.s_axi_wdata(s_wdata), .s_axi_wstrb(s_wstrb), .s_axi_wvalid(s_wvalid), .s_axi_wready(s_wready),
		.s_axi_bresp(s_bresp), .s_axi_bvalid(s_bvalid), .s_axi_bready(1'b1),
		.s_axi_araddr(s_araddr), .s_axi_arprot(3'd0), .s_axi_arvalid(s_arvalid), .s_axi_arready(s_arready),
		.s_axi_rdata(s_rdata), .s_axi_rresp(s_rresp), .s_axi_rvalid(s_rvalid), .s_axi_rready(1'b1),
		.m_axi_awid(m_awid), .m_axi_awaddr(m_awaddr), .m_axi_awlen(m_awlen), .m_axi_awsize(m_awsize),
		.m_axi_awburst(m_awburst), .m_axi_awcache(m_awcache), .m_axi_awprot(m_awprot),
		.m_axi_awvalid(m_awvalid), .m_axi_awready(m_awready),
		.m_axi_wdata(m_wdata), .m_axi_wstrb(m_wstrb), .m_axi_wlast(m_wlast),
		.m_axi_wvalid(m_wvalid), .m_axi_wready(m_wready),
		.m_axi_bid(m_bid), .m_axi_bresp(2'b00), .m_axi_bvalid(m_bvalid), .m_axi_bready(m_bready),
		.m_axi_arid(m_arid), .m_axi_araddr(m_araddr), .m_axi_arlen(m_arlen), .m_axi_arsize(m_arsize),
		.m_axi_arburst(m_arburst), .m_axi_arcache(m_arcache), .m_axi_arprot(m_arprot),
		.m_axi_arvalid(m_arvalid), .m_axi_arready(m_arready),
		.m_axi_rid(m_rid), .m_axi_rdata(m_rdata), .m_axi_rresp(2'b00),
		.m_axi_rlast(m_rlast), .m_axi_rvalid(m_rvalid), .m_axi_rready(m_rready),
		.eth_gtx_clk_i(gtx_clk), .eth_gtx_rst_ni(gtx_rst_n), .eth_gtx_clk_o(eth_gtx_clk_o),
		.eth_tx_clk_i(mii_tx_clk), .eth_tx_en_o(eth_tx_en_o), .eth_tx_er_o(eth_tx_er_o), .eth_txd_o(eth_txd_o),
		.eth_rx_clk_i(1'b0), .eth_rx_dv_i(1'b0), .eth_rx_er_i(1'b0), .eth_rxd_i(8'd0),
		.eth_rst_no(eth_rst_no), .eth_mdc_o(eth_mdc_o), .eth_mdio_i(1'b1),
		.eth_mdio_o(eth_mdio_o), .eth_mdio_oe(eth_mdio_oe), .irq_o(irq_o)
	);

	/* Simple 8 KiB 64-bit backing RAM */
	reg [63:0] mem [0:1023];
	reg        aw_act = 0;
	reg [9:0]  aw_idx = 0;
	reg [3:0]  aw_id_q = 0;
	reg        ar_act = 0;
	reg [9:0]  ar_idx = 0;
	reg [7:0]  ar_rem = 0;
	reg [3:0]  ar_id_q = 0;

	integer mi;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			aw_act   <= 0;
			m_bvalid <= 0;
			ar_act   <= 0;
			m_rvalid <= 0;
			m_rlast  <= 0;
		end else begin
			if (m_bvalid && m_bready)
				m_bvalid <= 0;
			if (!aw_act && m_awvalid && m_awready) begin
				aw_act  <= 1;
				aw_idx  <= m_awaddr[12:3];
				aw_id_q <= m_awid;
			end else if (aw_act && m_wvalid && m_wready) begin
				for (mi = 0; mi < 8; mi = mi + 1)
					if (m_wstrb[mi])
						mem[aw_idx][mi*8 +: 8] <= m_wdata[mi*8 +: 8];
				aw_idx <= aw_idx + 10'd1;
				if (m_wlast) begin
					aw_act   <= 0;
					m_bid    <= aw_id_q;
					m_bvalid <= 1;
				end
			end

			if (m_rvalid && m_rready) begin
				if (m_rlast) begin
					m_rvalid <= 0;
					m_rlast  <= 0;
					ar_act   <= 0;
				end else begin
					ar_idx   <= ar_idx + 10'd1;
					ar_rem   <= ar_rem - 8'd1;
					m_rdata  <= mem[ar_idx + 10'd1];
					m_rlast  <= (ar_rem == 8'd1);
				end
			end else if (!ar_act && m_arvalid && m_arready) begin
				ar_act   <= 1;
				ar_idx   <= m_araddr[12:3];
				ar_rem   <= m_arlen;
				ar_id_q  <= m_arid;
				m_rid    <= m_arid;
				m_rdata  <= mem[m_araddr[12:3]];
				m_rlast  <= (m_arlen == 8'd0);
				m_rvalid <= 1;
			end
		end
	end

	/* Monitor wire TX activity on gtx_clk */
	integer tx_en_cycles = 0;
	always @(posedge gtx_clk) begin
		if (!gtx_rst_n)
			tx_en_cycles <= 0;
		else if (eth_tx_en_o)
			tx_en_cycles <= tx_en_cycles + 1;
	end

	task reg_wr;
		input [15:0] addr;
		input [31:0] data;
		begin
			@(negedge clk);
			s_awaddr  = addr;
			s_wdata   = data;
			s_awvalid = 1;
			s_wvalid  = 1;
			@(posedge clk);
			while (!s_awready || !s_wready) @(posedge clk);
			@(negedge clk);
			s_awvalid = 0;
			s_wvalid  = 0;
			while (!s_bvalid) @(posedge clk);
			@(posedge clk);
		end
	endtask

	task reg_rd;
		input  [15:0] addr;
		output [31:0] data;
		begin
			@(negedge clk);
			s_araddr  = addr;
			s_arvalid = 1;
			@(posedge clk);
			while (!s_arready) @(posedge clk);
			@(negedge clk);
			s_arvalid = 0;
			while (!s_rvalid) @(posedge clk);
			data = s_rdata;
			@(posedge clk);
		end
	endtask

	integer errs = 0;
	integer wd;
	reg [31:0] st, ist;
	reg        saw_busy_after_dma;

	initial begin
		for (mi = 0; mi < 1024; mi = mi + 1) mem[mi] = 64'd0;
		for (mi = 0; mi < 16; mi = mi + 1) mem[512 + mi] = 64'h0123_4567_89AB_CDEF;

		rst_n     = 0;
		gtx_rst_n = 0;
		repeat (6) @(posedge clk);
		rst_n     = 1;
		gtx_rst_n = 1;
		repeat (10) @(posedge clk);

		/* Configure TX ring for 100M MII mode (slower wire -> clear TX_BUSY=0 && TX_MAC_BUSY=1 window) */
		mem[0] = 64'h0000_0000_8000_1000;
		mem[1] = 64'h0000_0000_C000_0040; /* OWN=1, INTR=1, len=64 */
		reg_wr(16'h0018, 32'h8000_0000); /* TX_RING_BASE_LO */
		reg_wr(16'h001C, 32'h0000_0000); /* TX_RING_BASE_HI */
		reg_wr(16'h0020, 32'd4);         /* TX_RING_LEN */
		/* CTRL: TX_EN=1, SPEED_100=1, TX_CRC_EN=1, TX_PAD_EN=1, PHY_RST_N=1 */
		reg_wr(16'h0000, 32'h0000_009D);
		repeat (10) @(posedge clk);

		/* Ring doorbell */
		reg_wr(16'h0028, 32'd1);

		/* Wait until DMA finishes (IRQ_STAT[0] == 1 and STATUS[0] TX_BUSY == 0) */
		wd = 0;
		ist = 0;
		st = 32'h1;
		while (((ist[0] == 1'b0) || (st[0] == 1'b1)) && wd < 200) begin
			reg_rd(16'h0008, ist);
			reg_rd(16'h0004, st);
			wd = wd + 1;
		end
		if (ist[0] !== 1'b1 || st[0] !== 1'b0) begin
			$display("FAIL TX DMA did not finish (ist=%h st=%h)", ist, st);
			errs = errs + 1;
		end

		/* At this moment DMA is done, wire is still shifting -> STATUS[6] TX_MAC_BUSY MUST be 1 */
		saw_busy_after_dma = st[6];
		if (!saw_busy_after_dma) begin
			$display("FAIL TX_MAC_BUSY was 0 immediately after TX DMA finished (st=%h tx_en_cycles=%0d)", st, tx_en_cycles);
			errs = errs + 1;
		end

		/* Now poll until TX_MAC_BUSY returns to 0 */
		wd = 0;
		while (st[6] == 1'b1 && wd < 2000) begin
			reg_rd(16'h0004, st);
			wd = wd + 1;
		end
		if (st[6] !== 1'b0) begin
			$display("FAIL TX_MAC_BUSY stuck at 1 (st=%h)", st);
			errs = errs + 1;
		end
		if (eth_tx_en_o !== 1'b0) begin
			$display("FAIL eth_tx_en_o still 1 after TX_MAC_BUSY cleared");
			errs = errs + 1;
		end
		/* In 100M MII mode (125 MHz gtx_clk / 25 MHz tx_clk = 5 cycles/nibble, 152 nibbles -> ~760 gtx_clk cycles) */
		if (tx_en_cycles < 700) begin
			$display("FAIL unexpected tx_en_cycles=%0d (expected >=700 for 64B MII frame)", tx_en_cycles);
			errs = errs + 1;
		end

		if (errs == 0)
			$display("PASS mp_eth_tx_mac_busy");
		else
			$display("FAIL mp_eth_tx_mac_busy (%0d errors)", errs);
		$finish;
	end
endmodule
