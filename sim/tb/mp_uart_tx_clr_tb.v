/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 * sim-sources: rtl/soc/mp1/uart/mp_uart16550.v
 */

`timescale 1ns / 1ps

module mp_uart_tx_clr_tb;
	reg clk = 0;
	always #5 clk = ~clk;
	reg rst_n = 0;

	reg  [11:0] awaddr = 0, araddr = 0;
	reg         awvalid = 0, wvalid = 0, bready = 1, arvalid = 0, rready = 1;
	reg  [31:0] wdata = 0;
	reg  [3:0]  wstrb = 4'hF;
	wire        awready, wready, bvalid, arready, rvalid;
	wire [1:0]  bresp, rresp;
	wire [31:0] rdata;
	wire        uart_tx, irq;

	mp_uart16550 #(.DEFAULT_DIV(16'd2)) dut (
		.clk(clk), .rst_n(rst_n), .bus_rst_n(rst_n),
		.s_axi_awaddr(awaddr), .s_axi_awprot(3'd0), .s_axi_awvalid(awvalid), .s_axi_awready(awready),
		.s_axi_wdata(wdata), .s_axi_wstrb(wstrb), .s_axi_wvalid(wvalid), .s_axi_wready(wready),
		.s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(bready),
		.s_axi_araddr(araddr), .s_axi_arprot(3'd0), .s_axi_arvalid(arvalid), .s_axi_arready(arready),
		.s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rvalid(rvalid), .s_axi_rready(rready),
		.rx_inj_valid_i(1'b0), .rx_inj_data_i(8'd0),
		.uart_tx_o(uart_tx), .uart_rx_i(1'b1), .irq_o(irq)
	);

	integer tx_low_seen = 0;
	reg     monitor_en = 0;

	always @(posedge clk) begin
		if (!rst_n || !monitor_en)
			tx_low_seen <= 0;
		else if (!uart_tx)
			tx_low_seen <= tx_low_seen + 1;
	end

	task axil_wr(input [11:0] a, input [31:0] d);
		begin
			@(negedge clk);
			awaddr  = a;
			wdata   = d;
			awvalid = 1;
			wvalid  = 1;
			@(posedge clk);
			while (!(awready && wready)) @(posedge clk);
			@(negedge clk);
			awvalid = 0;
			wvalid  = 0;
		end
	endtask

	initial begin
		repeat (4) @(negedge clk);
		rst_n = 1;
		repeat (2) @(negedge clk);

		/* Push 2 bytes: byte 0 starts shifting, byte 1 waits in TX FIFO */
		axil_wr(12'h000, 32'h0000_00A5);
		axil_wr(12'h000, 32'h0000_005A);

		/* Wait until the exact negedge right after tx_busy transitions 1 -> 0 (byte 0 stop bit done) */
		while (dut.tx_busy == 1'b0) @(negedge clk);
		while (dut.tx_busy == 1'b1) @(negedge clk);

		/* On this exact negedge, tx_busy==0 && !tx_empty; assert FCR[2]=1 (TX_CLR) for the next posedge */
		awaddr     = 12'h008;
		wdata      = 32'h0000_0004;
		awvalid    = 1;
		wvalid     = 1;
		monitor_en = 1;
		@(negedge clk);
		awvalid = 0;
		wvalid  = 0;

		repeat (40) @(negedge clk);

		if (tx_low_seen != 0) begin
			$display("FAIL mp_uart_tx_clr_tb: TX_CLR on simultaneous !tx_busy && !tx_empty transmitted cleared byte (tx_low_seen=%0d)",
			         tx_low_seen);
			$fatal(1);
		end
		$display("PASS mp_uart_tx_clr_tb: TX_CLR suppressed simultaneous tx_pop cleanly");
		$finish;
	end

	initial begin
		#200000;
		$display("FAIL mp_uart_tx_clr_tb: WATCHDOG TIMEOUT");
		$fatal(1);
	end
endmodule
