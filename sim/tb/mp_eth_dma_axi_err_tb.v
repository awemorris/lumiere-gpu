/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 * sim-sources: rtl/soc/mp1/eth/mp_eth_dma.v
 */

`timescale 1ns / 1ps

module mp_eth_dma_axi_err_tb;
	reg clk = 0;
	always #5 clk = ~clk;
	reg rst_n = 0;

	reg         sw_reset_i = 0, tx_en_i = 0, rx_en_i = 0;
	reg  [7:0]  tx_ring_tail_i = 0, rx_ring_tail_i = 0;
	wire [7:0]  tx_ring_head_o, rx_ring_head_o;
	wire        tx_busy_o, rx_busy_o, tx_halt_o, irq_tx_done_o, irq_rx_done_o, irq_rx_crc_err_o, irq_dma_err_o;
	wire [31:0] tx_pkt_cnt_o, rx_pkt_cnt_o, rx_crc_err_cnt_o, rx_drop_cnt_o;
	wire        tx_strm_valid_o;
	wire [9:0]  tx_strm_data_o;
	reg         rx_strm_valid_i = 0;
	wire        rx_strm_ready_o;
	reg  [35:0] rx_strm_data_i = 0;

	wire [3:0]  m_axi_awid, m_axi_arid;
	wire [35:0] m_axi_awaddr, m_axi_araddr;
	wire [7:0]  m_axi_awlen, m_axi_arlen, m_axi_wstrb;
	wire [2:0]  m_axi_awsize, m_axi_arsize, m_axi_awprot, m_axi_arprot;
	wire [1:0]  m_axi_awburst, m_axi_arburst;
	wire [3:0]  m_axi_awcache, m_axi_arcache;
	wire        m_axi_awvalid, m_axi_wlast, m_axi_wvalid, m_axi_bready;
	wire        m_axi_arvalid, m_axi_rready;
	wire [63:0] m_axi_wdata;
	reg         m_axi_awready = 0, m_axi_wready = 0, m_axi_bvalid = 0;
	reg  [1:0]  m_axi_bresp = 2'b00;
	reg         m_axi_arready = 0, m_axi_rvalid = 0, m_axi_rlast = 0;
	reg  [63:0] m_axi_rdata = 0;
	reg  [1:0]  m_axi_rresp = 2'b00;

	mp_eth_dma #(.A_W(36)) dut (
		.clk(clk), .rst_n(rst_n),
		.sw_reset_i(sw_reset_i), .tx_en_i(tx_en_i), .rx_en_i(rx_en_i),
		.rx_drop_bad_crc_i(1'b1), .rx_strip_fcs_i(1'b0), .promisc_i(1'b1),
		.mac_addr_i(48'h0200_0011_2233),
		.tx_ring_base_i(36'h0_8000_0000), .tx_ring_len_i(9'd16), .tx_ring_tail_i(tx_ring_tail_i), .tx_ring_head_o(tx_ring_head_o),
		.rx_ring_base_i(36'h0_8000_1000), .rx_ring_len_i(9'd16), .rx_ring_tail_i(rx_ring_tail_i), .rx_ring_head_o(rx_ring_head_o),
		.tx_busy_o(tx_busy_o), .rx_busy_o(rx_busy_o), .tx_halt_o(tx_halt_o),
		.irq_tx_done_o(irq_tx_done_o), .irq_rx_done_o(irq_rx_done_o),
		.irq_rx_crc_err_o(irq_rx_crc_err_o), .irq_dma_err_o(irq_dma_err_o),
		.tx_pkt_cnt_o(tx_pkt_cnt_o), .rx_pkt_cnt_o(rx_pkt_cnt_o),
		.rx_crc_err_cnt_o(rx_crc_err_cnt_o), .rx_drop_cnt_o(rx_drop_cnt_o),
		.tx_strm_valid_o(tx_strm_valid_o), .tx_strm_ready_i(1'b1), .tx_strm_data_o(tx_strm_data_o),
		.rx_strm_valid_i(rx_strm_valid_i), .rx_strm_ready_o(rx_strm_ready_o), .rx_strm_data_i(rx_strm_data_i),
		.m_axi_awid(m_axi_awid), .m_axi_awaddr(m_axi_awaddr), .m_axi_awlen(m_axi_awlen),
		.m_axi_awsize(m_axi_awsize), .m_axi_awburst(m_axi_awburst), .m_axi_awcache(m_axi_awcache),
		.m_axi_awprot(m_axi_awprot), .m_axi_awvalid(m_axi_awvalid), .m_axi_awready(m_axi_awready),
		.m_axi_wdata(m_axi_wdata), .m_axi_wstrb(m_axi_wstrb), .m_axi_wlast(m_axi_wlast),
		.m_axi_wvalid(m_axi_wvalid), .m_axi_wready(m_axi_wready),
		.m_axi_bid(4'd0), .m_axi_bresp(m_axi_bresp), .m_axi_bvalid(m_axi_bvalid), .m_axi_bready(m_axi_bready),
		.m_axi_arid(m_axi_arid), .m_axi_araddr(m_axi_araddr), .m_axi_arlen(m_axi_arlen),
		.m_axi_arsize(m_axi_arsize), .m_axi_arburst(m_axi_arburst), .m_axi_arcache(m_axi_arcache),
		.m_axi_arprot(m_axi_arprot), .m_axi_arvalid(m_axi_arvalid), .m_axi_arready(m_axi_arready),
		.m_axi_rid(4'd0), .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp),
		.m_axi_rlast(m_axi_rlast), .m_axi_rvalid(m_axi_rvalid), .m_axi_rready(m_axi_rready)
	);

	/* 32 KiB backing memory at 0x8000_0000:
	 *   TX desc ring: 0x8000_0000, RX desc ring: 0x8000_1000
	 *   TX payload  : 0x8000_4000, RX payload  : 0x8000_6000 */
	integer mode = 0;
	integer dmaerr = 0, txd = 0, rxd = 0, descrd = 0, strm = 0;
	integer errs = 0;
	reg [63:0] mem [0:4095];

	function bad_r(input [35:0] a);
		begin
			bad_r = (mode == 1 && a[15:12] == 4'h0) ||
			        (mode == 2 && a[15:12] == 4'h1 && a[7:4] == 4'h0) ||
			        (mode == 3 && a[15:12] == 4'h4 && a[11:8] == 4'h0);
		end
	endfunction

	function bad_w(input [35:0] a);
		begin
			bad_w = (mode == 4 && a[15:12] == 4'h6 && a[11:8] == 4'h0) ||
			        (mode == 5 && a[15:12] == 4'h0 && a[7:4] == 4'h0);
		end
	endfunction

	/* AXI read slave model (negedge driven) */
	always begin : rdproc
		integer n;
		reg [35:0] a;
		@(negedge clk);
		if (rst_n && m_axi_arvalid) begin
			a = m_axi_araddr;
			n = {24'd0, m_axi_arlen};
			m_axi_arready = 1;
			if (a[15:12] < 4'h2)
				descrd = descrd + 1;
			@(negedge clk);
			m_axi_arready = 0;
			while (n >= 0) begin
				m_axi_rvalid = 1;
				m_axi_rlast  = (n == 0);
				m_axi_rresp  = bad_r(a) ? 2'b11 : 2'b00;
				m_axi_rdata  = bad_r(a) ? 64'hDEADBEEF_DEADBEEF : mem[a[14:3]];
				@(posedge clk);
				while (!m_axi_rready) @(posedge clk);
				@(negedge clk);
				a = a + 36'd8;
				n = n - 1;
				m_axi_rvalid = 0;
			end
		end
	end

	/* AXI write slave model (negedge driven) */
	always begin : wrproc
		reg [35:0] a, wa;
		reg last;
		@(negedge clk);
		if (rst_n && m_axi_awvalid) begin
			a = m_axi_awaddr;
			wa = a;
			m_axi_awready = 1;
			@(negedge clk);
			m_axi_awready = 0;
			last = 0;
			m_axi_wready = 1;
			while (!last) begin
				@(posedge clk);
				if (m_axi_wvalid) begin
					last = m_axi_wlast;
					if (!bad_w(wa) && m_axi_wstrb == 8'hFF)
						mem[a[14:3]] = m_axi_wdata;
					a = a + 36'd8;
				end
			end
			@(negedge clk);
			m_axi_wready = 0;
			m_axi_bresp  = bad_w(wa) ? 2'b10 : 2'b00;
			m_axi_bvalid = 1;
			@(posedge clk);
			while (!m_axi_bready) @(posedge clk);
			@(negedge clk);
			m_axi_bvalid = 0;
		end
	end

	always @(posedge clk) begin
		if (!rst_n) begin
			dmaerr <= 0; txd <= 0; rxd <= 0; strm <= 0;
		end else begin
			if (irq_dma_err_o)   dmaerr <= dmaerr + 1;
			if (irq_tx_done_o)   txd    <= txd + 1;
			if (irq_rx_done_o)   rxd    <= rxd + 1;
			if (tx_strm_valid_o) strm   <= strm + 1;
		end
	end

	task rxw(input [35:0] d);
		begin
			@(negedge clk);
			rx_strm_data_i  = d;
			rx_strm_valid_i = 1;
			@(posedge clk);
			while (!rx_strm_ready_o) @(posedge clk);
			@(negedge clk);
			rx_strm_valid_i = 0;
		end
	endtask

	task rxframe(input [7:0] tag);
		integer k;
		begin
			rxw({2'b01, 2'b00, 24'hFFFFFF, tag});
			for (k = 1; k < 16; k = k + 1)
				rxw({2'b00, 2'b00, 24'h111111, tag});
			rxw({2'b10, 2'b00, 8'd0, 24'd0});
		end
	endtask

	task reset_scenario(input integer m);
		integer idx;
		begin
			@(negedge clk);
			rst_n           = 0;
			sw_reset_i      = 0;
			tx_en_i         = 0;
			rx_en_i         = 0;
			tx_ring_tail_i  = 0;
			rx_ring_tail_i  = 0;
			rx_strm_valid_i = 0;
			mode            = m;
			descrd          = 0;
			for (idx = 0; idx < 4096; idx = idx + 1)
				mem[idx] = 64'd0;
			for (idx = 0; idx < 16; idx = idx + 1) begin
				mem[idx*2]       = 64'h8000_4000 + idx * 256;
				mem[idx*2 + 1]   = 64'h0000_0000_C000_0040;
				mem[512 + idx*2] = 64'h8000_6000 + idx * 256;
				mem[512 + idx*2 + 1] = 64'h0000_0000_C000_0600;
			end
			repeat (6) @(negedge clk);
			rst_n = 1;
			repeat (4) @(negedge clk);
		end
	endtask

	initial begin
		/* Mode 1: TX descriptor read DECERR -> must halt after 1 desc read (no infinite re-read),
		 *         then resume cleanly when TX_EN toggles 0 -> 1 after fault clears */
		reset_scenario(1);
		tx_ring_tail_i = 8'd3;
		tx_en_i        = 1'b1;
		repeat (600) @(negedge clk);
		if (descrd != 1 || dmaerr != 2 || tx_ring_head_o != 8'd0 || strm != 0 || tx_halt_o !== 1'b1) begin
			$display("FAIL mode1 (TX desc read err): descrd=%0d (exp 1) dmaerr=%0d (exp 2) txhead=%0d strm=%0d txhalt=%b",
			         descrd, dmaerr, tx_ring_head_o, strm, tx_halt_o);
			errs = errs + 1;
		end
		/* Clear error condition and toggle TX_EN 0 -> 1 to resume */
		mode    = 0;
		tx_en_i = 1'b0;
		repeat (4) @(negedge clk);
		if (tx_halt_o !== 1'b0) begin
			$display("FAIL mode1 resume (TX_EN=0): tx_halt_o=%b (exp 0)", tx_halt_o);
			errs = errs + 1;
		end
		tx_en_i = 1'b1;
		repeat (800) @(negedge clk);
		if (tx_ring_head_o != 8'd3 || txd != 3 || strm != 195 || tx_halt_o !== 1'b0) begin
			$display("FAIL mode1 resume (TX_EN=1): txhead=%0d (exp 3) txd=%0d (exp 3) strm=%0d (exp 195) txhalt=%b",
			         tx_ring_head_o, txd, strm, tx_halt_o);
			errs = errs + 1;
		end

		/* Mode 2: RX descriptor read DECERR -> drops frame, head stays 0, 1 read per frame */
		reset_scenario(2);
		rx_ring_tail_i = 8'd8;
		rx_en_i        = 1'b1;
		repeat (4) @(negedge clk);
		rxframe(8'hA0);
		rxframe(8'hA1);
		repeat (400) @(negedge clk);
		if (rx_ring_head_o != 8'd0 || descrd != 2 || rx_drop_cnt_o != 32'd2 || dmaerr != 4) begin
			$display("FAIL mode2 (RX desc read err): rxhead=%0d descrd=%0d drop=%0d dmaerr=%0d",
			         rx_ring_head_o, descrd, rx_drop_cnt_o, dmaerr);
			errs = errs + 1;
		end

		/* Mode 3: TX payload read DECERR on desc 0 -> suppress wire TX for desc 0, write ERR+DONE, send desc 1 & 2 */
		reset_scenario(3);
		tx_ring_tail_i = 8'd3;
		tx_en_i        = 1'b1;
		repeat (600) @(negedge clk);
		if (tx_ring_head_o != 8'd3 || mem[1][33:32] !== 2'b11 || mem[3][33:32] !== 2'b01 || strm != 130) begin
			$display("FAIL mode3 (TX data read err): txhead=%0d d0_st=%b d1_st=%b strm=%0d (exp 130)",
			         tx_ring_head_o, mem[1][33:32], mem[3][33:32], strm);
			errs = errs + 1;
		end

		/* Mode 4: RX payload write SLVERR on desc 0 -> write OK=0 (status=0), advance head, desc 1 OK=1 */
		reset_scenario(4);
		rx_ring_tail_i = 8'd8;
		rx_en_i        = 1'b1;
		repeat (4) @(negedge clk);
		rxframe(8'hB0);
		rxframe(8'hB1);
		repeat (600) @(negedge clk);
		if (rx_ring_head_o != 8'd2 || mem[513][35:32] !== 4'b0000 || mem[515][32] !== 1'b1 || dmaerr < 1) begin
			$display("FAIL mode4 (RX data write err): rxhead=%0d d0_st=%b d1_ok=%b dmaerr=%0d",
			         rx_ring_head_o, mem[513][35:32], mem[515][32], dmaerr);
			errs = errs + 1;
		end

		/* Mode 5: TX writeback SLVERR on desc 0 -> pulse dmaerr, advance head cleanly */
		reset_scenario(5);
		tx_ring_tail_i = 8'd3;
		tx_en_i        = 1'b1;
		repeat (600) @(negedge clk);
		if (tx_ring_head_o != 8'd3 || dmaerr != 1 || txd != 3) begin
			$display("FAIL mode5 (TX wb err): txhead=%0d dmaerr=%0d (exp 1) txd=%0d (exp 3)",
			         tx_ring_head_o, dmaerr, txd);
			errs = errs + 1;
		end

		if (errs != 0) begin
			$display("FAIL mp_eth_dma_axi_err_tb: %0d scenarios failed", errs);
			$fatal(1);
		end
		$display("PASS mp_eth_dma_axi_err_tb: all AXI error scenarios + TX_EN 0->1 resume passed");
		$finish;
	end

	initial begin
		#5000000;
		$display("FAIL mp_eth_dma_axi_err_tb: WATCHDOG TIMEOUT");
		$fatal(1);
	end
endmodule
