/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 *
 * sim-sources: rtl/soc/mp1/sdio/mp_sdio_crc.v rtl/soc/mp1/sdio/mp_sdio.v
 *
 * Unit testbench for mp_sdio TX/RX FIFO depth (exact 128 words = 512B),
 * 4-bit block read/write data integrity, and stale-data prevention after
 * RX_FIFO_CLR, TX_FIFO_CLR, and SW_RESET.
 */

`timescale 1ns / 1ps

module mp_sdio_fifo_tb;
	reg         clk = 1'b0;
	always #5 clk = ~clk;

	reg         rst_n = 1'b0;
	reg  [15:0] s_axi_awaddr  = 16'd0;
	reg  [2:0]  s_axi_awprot  = 3'd0;
	reg         s_axi_awvalid = 1'b0;
	wire        s_axi_awready;
	reg  [31:0] s_axi_wdata   = 32'd0;
	reg  [3:0]  s_axi_wstrb   = 4'hF;
	reg         s_axi_wvalid  = 1'b0;
	wire        s_axi_wready;
	wire [1:0]  s_axi_bresp;
	wire        s_axi_bvalid;
	reg         s_axi_bready  = 1'b1;

	reg  [15:0] s_axi_araddr  = 16'd0;
	reg  [2:0]  s_axi_arprot  = 3'd0;
	reg         s_axi_arvalid = 1'b0;
	wire        s_axi_arready;
	wire [31:0] s_axi_rdata;
	wire [1:0]  s_axi_rresp;
	wire        s_axi_rvalid;
	reg         s_axi_rready  = 1'b1;

	wire        sd_clk_o;
	reg         sd_cmd_i = 1'b1;
	wire        sd_cmd_o;
	wire        sd_cmd_oe;
	reg  [3:0]  sd_dat_i = 4'hF;
	wire [3:0]  sd_dat_o;
	wire        sd_dat_oe;
	wire        irq_o;

	mp_sdio #(
		.DEFAULT_CLKDIV (16'd1),
		.DEFAULT_TIMEOUT(32'd10000)
	) dut (
		.clk          (clk),
		.rst_n        (rst_n),
		.s_axi_awaddr (s_axi_awaddr),
		.s_axi_awprot (s_axi_awprot),
		.s_axi_awvalid(s_axi_awvalid),
		.s_axi_awready(s_axi_awready),
		.s_axi_wdata  (s_axi_wdata),
		.s_axi_wstrb  (s_axi_wstrb),
		.s_axi_wvalid (s_axi_wvalid),
		.s_axi_wready (s_axi_wready),
		.s_axi_bresp  (s_axi_bresp),
		.s_axi_bvalid (s_axi_bvalid),
		.s_axi_bready (s_axi_bready),
		.s_axi_araddr (s_axi_araddr),
		.s_axi_arprot (s_axi_arprot),
		.s_axi_arvalid(s_axi_arvalid),
		.s_axi_arready(s_axi_arready),
		.s_axi_rdata  (s_axi_rdata),
		.s_axi_rresp  (s_axi_rresp),
		.s_axi_rvalid (s_axi_rvalid),
		.s_axi_rready (s_axi_rready),
		.sd_clk_o     (sd_clk_o),
		.sd_cmd_i     (sd_cmd_i),
		.sd_cmd_o     (sd_cmd_o),
		.sd_cmd_oe    (sd_cmd_oe),
		.sd_dat_i     (sd_dat_i),
		.sd_dat_o     (sd_dat_o),
		.sd_dat_oe    (sd_dat_oe),
		.irq_o        (irq_o)
	);

	localparam [15:0] REG_CTRL    = 16'h0000;
	localparam [15:0] REG_CLKDIV  = 16'h0004;
	localparam [15:0] REG_CMD     = 16'h0008;
	localparam [15:0] REG_ARG     = 16'h000C;
	localparam [15:0] REG_BLKSIZE = 16'h0010;
	localparam [15:0] REG_BLKCNT  = 16'h0014;
	localparam [15:0] REG_STATUS  = 16'h0018;
	localparam [15:0] REG_DATA    = 16'h0034;

	integer errors = 0;

	/* Watchdog so simulation can never hang */
	initial begin
		#5_000_000;
		$display("FAIL mp_sdio_fifo: watchdog timeout (fsm=%0d drx=%0d)", dut.fsm_q, dut.drx_q);
		$finish;
	end

	task axi_wr;
		input [15:0] addr;
		input [31:0] data;
		begin
			@(negedge clk);
			s_axi_awaddr  = addr;
			s_axi_awvalid = 1'b1;
			s_axi_wdata   = data;
			s_axi_wstrb   = 4'hF;
			s_axi_wvalid  = 1'b1;
			while (!(s_axi_awready && s_axi_wready)) @(negedge clk);
			@(posedge clk);
			@(negedge clk);
			s_axi_awvalid = 1'b0;
			s_axi_wvalid  = 1'b0;
			while (!s_axi_bvalid) @(negedge clk);
			@(posedge clk);
		end
	endtask

	task axi_rd;
		input  [15:0] addr;
		output [31:0] data;
		begin
			@(negedge clk);
			s_axi_araddr  = addr;
			s_axi_arvalid = 1'b1;
			while (!s_axi_arready) @(negedge clk);
			@(posedge clk);
			@(negedge clk);
			s_axi_arvalid = 1'b0;
			while (!s_axi_rvalid) @(negedge clk);
			data = s_axi_rdata;
			@(posedge clk);
		end
	endtask

	/* CRC16-CCITT helper for 4-bit DAT lanes */
	function [15:0] crc16_step;
		input [15:0] c;
		input        b;
		reg          fb;
		begin
			fb = c[15] ^ b;
			crc16_step = {c[14:12], c[11] ^ fb, c[10:5], c[4] ^ fb, c[3:0], fb};
		end
	endfunction

	/* Drive one 4-bit SD read block (nbytes, multiple of 4) onto sd_dat_i */
	reg [31:0] rx_src_words [0:127];
	reg [31:0] tx_cap_words [0:127];

	task card_send_rx_block;
		input integer nwords;
		integer w, b, i;
		reg [7:0]  cur_b;
		reg [3:0]  nib;
		reg [15:0] c0, c1, c2, c3;
		begin
			c0 = 16'd0; c1 = 16'd0; c2 = 16'd0; c3 = 16'd0;
			/* Wait for CMD TX to complete (sd_cmd_oe goes high then low) */
			while (!sd_cmd_oe) @(posedge sd_clk_o);
			while (sd_cmd_oe)  @(posedge sd_clk_o);

			/* Wait 2 SD clocks then drive start nibble 4'h0 on negedge sd_clk_o */
			@(negedge sd_clk_o);
			@(negedge sd_clk_o);
			sd_dat_i = 4'h0;
			@(posedge sd_clk_o);

			/* Drive payload bytes, high nibble then low nibble */
			for (w = 0; w < nwords; w = w + 1) begin
				for (b = 0; b < 4; b = b + 1) begin
					case (b)
						0: cur_b = rx_src_words[w][7:0];
						1: cur_b = rx_src_words[w][15:8];
						2: cur_b = rx_src_words[w][23:16];
						default: cur_b = rx_src_words[w][31:24];
					endcase
					@(negedge sd_clk_o);
					nib = cur_b[7:4];
					sd_dat_i = nib;
					c0 = crc16_step(c0, nib[0]);
					c1 = crc16_step(c1, nib[1]);
					c2 = crc16_step(c2, nib[2]);
					c3 = crc16_step(c3, nib[3]);
					@(posedge sd_clk_o);

					@(negedge sd_clk_o);
					nib = cur_b[3:0];
					sd_dat_i = nib;
					c0 = crc16_step(c0, nib[0]);
					c1 = crc16_step(c1, nib[1]);
					c2 = crc16_step(c2, nib[2]);
					c3 = crc16_step(c3, nib[3]);
					@(posedge sd_clk_o);
				end
			end

			/* Drive 16 CRC16 bits per lane */
			for (i = 15; i >= 0; i = i - 1) begin
				@(negedge sd_clk_o);
				sd_dat_i = {c3[i], c2[i], c1[i], c0[i]};
				@(posedge sd_clk_o);
			end

			/* Drive stop bit 4'hF */
			@(negedge sd_clk_o);
			sd_dat_i = 4'hF;
			@(posedge sd_clk_o);
		end
	endtask

	/* Capture one 4-bit SD write block (nwords) from sd_dat_o and send CRC OK token */
	task card_recv_tx_block;
		input integer nwords;
		integer w, b, i;
		reg [3:0] hi_n, lo_n;
		reg [7:0] cur_b;
		reg [15:0] c0, c1, c2, c3;
		reg [15:0] r0, r1, r2, r3;
		begin
			c0 = 16'd0; c1 = 16'd0; c2 = 16'd0; c3 = 16'd0;
			r0 = 16'd0; r1 = 16'd0; r2 = 16'd0; r3 = 16'd0;

			/* Wait for start bit (sd_dat_oe && sd_dat_o == 4'h0) */
			@(posedge sd_clk_o);
			while (!(sd_dat_oe && (sd_dat_o == 4'h0))) @(posedge sd_clk_o);

			for (w = 0; w < nwords; w = w + 1) begin
				tx_cap_words[w] = 32'd0;
				for (b = 0; b < 4; b = b + 1) begin
					@(posedge sd_clk_o);
					hi_n = sd_dat_o;
					c0 = crc16_step(c0, hi_n[0]);
					c1 = crc16_step(c1, hi_n[1]);
					c2 = crc16_step(c2, hi_n[2]);
					c3 = crc16_step(c3, hi_n[3]);

					@(posedge sd_clk_o);
					lo_n = sd_dat_o;
					c0 = crc16_step(c0, lo_n[0]);
					c1 = crc16_step(c1, lo_n[1]);
					c2 = crc16_step(c2, lo_n[2]);
					c3 = crc16_step(c3, lo_n[3]);

					cur_b = {hi_n, lo_n};
					case (b)
						0: tx_cap_words[w][7:0]   = cur_b;
						1: tx_cap_words[w][15:8]  = cur_b;
						2: tx_cap_words[w][23:16] = cur_b;
						default: tx_cap_words[w][31:24] = cur_b;
					endcase
				end
			end

			/* Sample 16 CRC16 bits */
			for (i = 0; i < 16; i = i + 1) begin
				@(posedge sd_clk_o);
				r0 = {r0[14:0], sd_dat_o[0]};
				r1 = {r1[14:0], sd_dat_o[1]};
				r2 = {r2[14:0], sd_dat_o[2]};
				r3 = {r3[14:0], sd_dat_o[3]};
			end
			if (r0 !== c0 || r1 !== c1 || r2 !== c2 || r3 !== c3) begin
				$display("FAIL mp_sdio_fifo: TX CRC16 mismatch got=%h/%h/%h/%h exp=%h/%h/%h/%h",
					r0, r1, r2, r3, c0, c1, c2, c3);
				errors = errors + 1;
			end

			/* Sample stop bit, wait for host to release DAT */
			@(posedge sd_clk_o);
			while (sd_dat_oe) @(posedge sd_clk_o);

			/* Send CRC OK status token: 0, 0, 1, 0, 1 on DAT0 */
			@(negedge sd_clk_o); sd_dat_i = 4'b1110; @(posedge sd_clk_o);
			@(negedge sd_clk_o); sd_dat_i = 4'b1110; @(posedge sd_clk_o);
			@(negedge sd_clk_o); sd_dat_i = 4'b1111; @(posedge sd_clk_o);
			@(negedge sd_clk_o); sd_dat_i = 4'b1110; @(posedge sd_clk_o);
			@(negedge sd_clk_o); sd_dat_i = 4'b1111; @(posedge sd_clk_o);
			/* Brief busy then release */
			@(negedge sd_clk_o); sd_dat_i = 4'b1110; @(posedge sd_clk_o);
			@(negedge sd_clk_o); sd_dat_i = 4'b1111; @(posedge sd_clk_o);
		end
	endtask

	task wait_idle;
		reg [31:0] st;
		integer guard;
		begin
			guard = 0;
			axi_rd(REG_STATUS, st);
			while ((st[0] || st[1] || st[14]) && guard < 20000) begin
				axi_rd(REG_STATUS, st);
				guard = guard + 1;
			end
			if (guard >= 20000) begin
				$display("FAIL mp_sdio_fifo: timeout waiting idle, STATUS=0x%08h", st);
				errors = errors + 1;
			end
		end
	endtask

	integer idx;
	reg [31:0] st, rd_val;

	initial begin
		rst_n = 1'b0;
		repeat (8) @(posedge clk);
		rst_n = 1'b1;
		repeat (4) @(posedge clk);

		/* Configure 4-bit bus, CLK_EN=1, CLKDIV=1 */
		axi_wr(REG_CLKDIV, 32'd1);
		axi_wr(REG_CTRL, 32'h0000_0003);
		axi_wr(REG_BLKSIZE, 32'd512);
		axi_wr(REG_BLKCNT, 32'd1);
		axi_wr(REG_ARG, 32'd0);

		/* ============================================================ */
		/* Test 1: Exact TX FIFO depth = 128 words + full 512B TX write */
		/* ============================================================ */
		axi_rd(REG_STATUS, st);
		if (!st[10] || st[11] || st[23:16] !== 8'd0) begin
			$display("FAIL mp_sdio_fifo: T1 initial TX status=0x%08h", st);
			errors = errors + 1;
		end

		for (idx = 0; idx < 128; idx = idx + 1)
			axi_wr(REG_DATA, 32'hA500_0000 | idx[31:0]);

		axi_rd(REG_STATUS, st);
		if (st[10] || !st[11] || st[23:16] !== 8'd128) begin
			$display("FAIL mp_sdio_fifo: T1 expected TX_FULL & level=128, STATUS=0x%08h", st);
			errors = errors + 1;
		end

		/* Extra 129th push must be ignored (depth strictly 128) */
		axi_wr(REG_DATA, 32'hBAD0_0080);
		axi_rd(REG_STATUS, st);
		if (!st[11] || st[23:16] !== 8'd128) begin
			$display("FAIL mp_sdio_fifo: T1 overflow push changed TX level, STATUS=0x%08h", st);
			errors = errors + 1;
		end

		/* Start 4-bit write command (CMD24, no-resp, DATA_EN=1, DATA_WRITE=1, START=1) */
		fork
			begin
				axi_wr(REG_CMD, 32'h0000_8C18);
				wait_idle();
			end
			begin
				card_recv_tx_block(128);
			end
		join

		axi_rd(REG_STATUS, st);
		if (!st[4] || st[9] || !st[10] || st[23:16] !== 8'd0) begin
			$display("FAIL mp_sdio_fifo: T1 post-TX status=0x%08h", st);
			errors = errors + 1;
		end
		for (idx = 0; idx < 128; idx = idx + 1) begin
			if (tx_cap_words[idx] !== (32'hA500_0000 | idx[31:0])) begin
				$display("FAIL mp_sdio_fifo: T1 TX word[%0d]=0x%08h exp=0x%08h",
					idx, tx_cap_words[idx], 32'hA500_0000 | idx[31:0]);
				errors = errors + 1;
			end
		end

		/* ============================================================ */
		/* Test 2: Exact RX FIFO depth = 128 words + full 512B RX read  */
		/* ============================================================ */
		for (idx = 0; idx < 128; idx = idx + 1)
			rx_src_words[idx] = 32'h5A00_0000 | idx[31:0];

		fork
			begin
				/* CMD17, no-resp, DATA_EN=1, DATA_WRITE=0, START=1 */
				axi_wr(REG_CMD, 32'h0000_8411);
				wait_idle();
			end
			begin
				card_send_rx_block(128);
			end
		join

		axi_rd(REG_STATUS, st);
		if (!st[4] || st[8] || st[12] || !st[13] || st[31:24] !== 8'd128) begin
			$display("FAIL mp_sdio_fifo: T2 expected RX_FULL & level=128, STATUS=0x%08h", st);
			errors = errors + 1;
		end

		for (idx = 0; idx < 128; idx = idx + 1) begin
			axi_rd(REG_DATA, rd_val);
			if (rd_val !== rx_src_words[idx]) begin
				$display("FAIL mp_sdio_fifo: T2 RX word[%0d]=0x%08h exp=0x%08h",
					idx, rd_val, rx_src_words[idx]);
				errors = errors + 1;
			end
		end

		axi_rd(REG_STATUS, st);
		if (!st[12] || st[13] || st[31:24] !== 8'd0) begin
			$display("FAIL mp_sdio_fifo: T2 expected RX_EMPTY after 128 pops, STATUS=0x%08h", st);
			errors = errors + 1;
		end
		axi_rd(REG_DATA, rd_val);
		if (rd_val !== 32'd0) begin
			$display("FAIL mp_sdio_fifo: T2 empty RX read returned 0x%08h (expected 0)", rd_val);
			errors = errors + 1;
		end

		/* ============================================================ */
		/* Test 3: RX_FIFO_CLR cannot read stale data                   */
		/* ============================================================ */
		axi_wr(REG_BLKSIZE, 32'd32); /* 8 words */
		for (idx = 0; idx < 8; idx = idx + 1)
			rx_src_words[idx] = 32'hCAFE_0000 | idx[31:0];

		fork
			begin
				axi_wr(REG_CMD, 32'h0000_8411);
				wait_idle();
			end
			begin
				card_send_rx_block(8);
			end
		join

		axi_rd(REG_STATUS, st);
		if (st[31:24] !== 8'd8) begin
			$display("FAIL mp_sdio_fifo: T3 pre-clear RX_LEVEL=%0d exp=8", st[31:24]);
			errors = errors + 1;
		end

		/* Assert RX_FIFO_CLR (bit 4) while keeping CLK_EN + BUS_WIDTH_4 */
		axi_wr(REG_CTRL, 32'h0000_0013);
		axi_rd(REG_STATUS, st);
		if (!st[12] || st[31:24] !== 8'd0) begin
			$display("FAIL mp_sdio_fifo: T3 post-RX_CLR not empty, STATUS=0x%08h", st);
			errors = errors + 1;
		end

		/* Must return 0, never stale 0xCAFE_00xx */
		for (idx = 0; idx < 4; idx = idx + 1) begin
			axi_rd(REG_DATA, rd_val);
			if (rd_val !== 32'd0) begin
				$display("FAIL mp_sdio_fifo: T3 stale data after RX_CLR: 0x%08h", rd_val);
				errors = errors + 1;
			end
		end

		/* Fresh read must deliver only new pattern */
		for (idx = 0; idx < 8; idx = idx + 1)
			rx_src_words[idx] = 32'hBEEF_1100 | idx[31:0];
		fork
			begin
				axi_wr(REG_CMD, 32'h0000_8411);
				wait_idle();
			end
			begin
				card_send_rx_block(8);
			end
		join
		for (idx = 0; idx < 8; idx = idx + 1) begin
			axi_rd(REG_DATA, rd_val);
			if (rd_val !== rx_src_words[idx]) begin
				$display("FAIL mp_sdio_fifo: T3 fresh RX[%0d]=0x%08h exp=0x%08h",
					idx, rd_val, rx_src_words[idx]);
				errors = errors + 1;
			end
		end

		/* ============================================================ */
		/* Test 4: SW_RESET clears TX & RX FIFOs; cannot read stale data*/
		/* ============================================================ */
		for (idx = 0; idx < 8; idx = idx + 1) begin
			rx_src_words[idx] = 32'hDEAD_2200 | idx[31:0];
			axi_wr(REG_DATA, 32'h55AA_3300 | idx[31:0]);
		end
		fork
			begin
				axi_wr(REG_CMD, 32'h0000_8411);
				wait_idle();
			end
			begin
				card_send_rx_block(8);
			end
		join

		axi_rd(REG_STATUS, st);
		if (st[23:16] !== 8'd8 || st[31:24] !== 8'd8) begin
			$display("FAIL mp_sdio_fifo: T4 pre-SW_RESET levels tx=%0d rx=%0d",
				st[23:16], st[31:24]);
			errors = errors + 1;
		end

		/* Assert SW_RESET (bit 2) + CLK_EN + BUS_WIDTH_4 */
		axi_wr(REG_CTRL, 32'h0000_0007);
		wait_idle();

		axi_rd(REG_STATUS, st);
		if (!st[10] || st[23:16] !== 8'd0 || !st[12] || st[31:24] !== 8'd0) begin
			$display("FAIL mp_sdio_fifo: T4 post-SW_RESET FIFOs not empty, STATUS=0x%08h", st);
			errors = errors + 1;
		end

		for (idx = 0; idx < 4; idx = idx + 1) begin
			axi_rd(REG_DATA, rd_val);
			if (rd_val !== 32'd0) begin
				$display("FAIL mp_sdio_fifo: T4 stale data after SW_RESET: 0x%08h", rd_val);
				errors = errors + 1;
			end
		end

		/* Verify TX_FIFO_CLR clears stale TX words and new TX block sends fresh words */
		for (idx = 0; idx < 8; idx = idx + 1)
			axi_wr(REG_DATA, 32'h1111_0000 | idx[31:0]);
		axi_wr(REG_CTRL, 32'h0000_000B); /* TX_FIFO_CLR */
		axi_rd(REG_STATUS, st);
		if (!st[10] || st[23:16] !== 8'd0) begin
			$display("FAIL mp_sdio_fifo: T4 post-TX_CLR not empty, STATUS=0x%08h", st);
			errors = errors + 1;
		end
		for (idx = 0; idx < 8; idx = idx + 1)
			axi_wr(REG_DATA, 32'h2222_0000 | idx[31:0]);
		fork
			begin
				axi_wr(REG_CMD, 32'h0000_8C18);
				wait_idle();
			end
			begin
				card_recv_tx_block(8);
			end
		join
		for (idx = 0; idx < 8; idx = idx + 1) begin
			if (tx_cap_words[idx] !== (32'h2222_0000 | idx[31:0])) begin
				$display("FAIL mp_sdio_fifo: T4 post-TX_CLR word[%0d]=0x%08h exp=0x%08h",
					idx, tx_cap_words[idx], 32'h2222_0000 | idx[31:0]);
				errors = errors + 1;
			end
		end

		if (errors == 0)
			$display("PASS mp_sdio_fifo");
		else
			$display("FAIL mp_sdio_fifo (%0d errors)", errors);
		$finish;
	end
endmodule
