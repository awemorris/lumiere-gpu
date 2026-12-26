/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 *
 * sim-sources: rtl/soc/mp1/sdio/mp_sdio_crc.v rtl/soc/mp1/sdio/mp_sdio.v
 *
 * Card output phase sweep testbench for mp_sdio (periph_clk = 100 MHz fixed):
 *   Sweeps card output delay (negedge sd_clk -> card drives CMD/DAT) from
 *   0.0 ns to 15.0 ns in 0.5 ns steps (31 phases) for BOTH CLKDIV=1 (25 MHz)
 *   and CLKDIV=2 (~16.7 MHz) = 62 phase-frequency points.
 *   At every phase, executes and verifies:
 *     - 48-bit CMD + R1 response (CRC7 checked)
 *     - 4-bit 512-byte Read (CRC16 checked, all 128 words verified)
 *     - 4-bit 512-byte Write (CRC16 checked, status token + busy + all 128 words verified)
 */

`timescale 1ns / 10ps

module mp_sdio_phase_tb;
	reg clk = 1'b0;
	always #5.00 clk = ~clk; /* 100 MHz periph_clk (10.00 ns period) */

	reg         rst_n = 1'b0;
	reg  [15:0] awaddr  = 16'd0;
	reg         awvalid = 1'b0;
	wire        awready;
	reg  [31:0] wdata   = 32'd0;
	reg  [3:0]  wstrb   = 4'hF;
	reg         wvalid  = 1'b0;
	wire        wready;
	wire [1:0]  bresp;
	wire        bvalid;
	reg         bready  = 1'b1;

	reg  [15:0] araddr  = 16'd0;
	reg         arvalid = 1'b0;
	wire        arready;
	wire [31:0] rdata;
	wire [1:0]  rresp;
	wire        rvalid;
	reg         rready  = 1'b1;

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
		.DEFAULT_TIMEOUT(32'd5000)
	) dut (
		.clk          (clk),
		.rst_n        (rst_n),
		.s_axi_awaddr (awaddr),
		.s_axi_awprot (3'd0),
		.s_axi_awvalid(awvalid),
		.s_axi_awready(awready),
		.s_axi_wdata  (wdata),
		.s_axi_wstrb  (wstrb),
		.s_axi_wvalid (wvalid),
		.s_axi_wready (wready),
		.s_axi_bresp  (bresp),
		.s_axi_bvalid (bvalid),
		.s_axi_bready (bready),
		.s_axi_araddr (araddr),
		.s_axi_arprot (3'd0),
		.s_axi_arvalid(arvalid),
		.s_axi_arready(arready),
		.s_axi_rdata  (rdata),
		.s_axi_rresp  (rresp),
		.s_axi_rvalid (rvalid),
		.s_axi_rready (rready),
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
	localparam [15:0] REG_BLKSIZE = 16'h0010;
	localparam [15:0] REG_BLKCNT  = 16'h0014;
	localparam [15:0] REG_STATUS  = 16'h0018;
	localparam [15:0] REG_RESP0   = 16'h0024;
	localparam [15:0] REG_DATA    = 16'h0034;

	integer errors = 0;
	real    phase_ns = 0.0;

	initial begin
		#100_000_000;
		$display("FAIL mp_sdio_phase: watchdog timeout");
		$finish;
	end

	function [6:0] crc7_step;
		input [6:0] c;
		input       b;
		reg         fb;
		begin
			fb = c[6] ^ b;
			crc7_step = {c[5:3], c[2] ^ fb, c[1:0], fb};
		end
	endfunction

	function [15:0] crc16_step;
		input [15:0] c;
		input        b;
		reg          fb;
		begin
			fb = c[15] ^ b;
			crc16_step = {c[14:12], c[11] ^ fb, c[10:5], c[4] ^ fb, c[3:0], fb};
		end
	endfunction

	task axi_wr;
		input [15:0] addr;
		input [31:0] data;
		begin
			@(negedge clk);
			awaddr  = addr;
			awvalid = 1'b1;
			wdata   = data;
			wstrb   = 4'hF;
			wvalid  = 1'b1;
			while (!(awready && wready)) @(negedge clk);
			@(posedge clk);
			@(negedge clk);
			awvalid = 1'b0;
			wvalid  = 1'b0;
			while (!bvalid) @(negedge clk);
			@(posedge clk);
		end
	endtask

	task axi_rd;
		input  [15:0] addr;
		output [31:0] data;
		begin
			@(negedge clk);
			araddr  = addr;
			arvalid = 1'b1;
			while (!arready) @(negedge clk);
			@(posedge clk);
			@(negedge clk);
			arvalid = 1'b0;
			while (!rvalid) @(negedge clk);
			data = rdata;
			@(posedge clk);
		end
	endtask

	task wait_idle;
		reg [31:0] st;
		integer g;
		begin
			g = 0;
			axi_rd(REG_STATUS, st);
			while ((st[0] || st[1] || st[14]) && g < 30000) begin
				axi_rd(REG_STATUS, st);
				g = g + 1;
			end
			if (g >= 30000) begin
				$display("FAIL mp_sdio_phase: wait_idle timeout phase=%.1fns st=%08h", phase_ns, st);
				errors = errors + 1;
			end
		end
	endtask

	/* Drive 48-bit R1 response with configurable phase_ns after negedge sd_clk_o.
	 * Before phase_ns elapses, drive inverted next bit so any premature sampling
	 * (e.g. missing sd_sample_d1 delay) fails cleanly once phase_ns > 10 ns. */
	task card_send_r1;
		input [5:0]  cmd_idx;
		input [31:0] payload;
		reg [47:0]   rsp;
		reg [6:0]    c7;
		integer      k;
		begin
			rsp[47:40] = {2'b00, cmd_idx};
			rsp[39:8]  = payload;
			c7 = 7'd0;
			for (k = 47; k >= 8; k = k - 1)
				c7 = crc7_step(c7, rsp[k]);
			rsp[7:0] = {c7, 1'b1};

			while (!sd_cmd_oe) @(posedge sd_clk_o);
			while (sd_cmd_oe)  @(posedge sd_clk_o);
			@(negedge sd_clk_o);
			for (k = 47; k >= 0; k = k - 1) begin
				@(negedge sd_clk_o);
				if (phase_ns > 0.0) begin
					sd_cmd_i = ~rsp[k];
					#(phase_ns);
				end
				sd_cmd_i = rsp[k];
			end
			@(negedge sd_clk_o);
			if (phase_ns > 0.0) begin
				sd_cmd_i = 1'b0;
				#(phase_ns);
			end
			sd_cmd_i = 1'b1;
		end
	endtask

	reg [31:0] rx_buf [0:127];
	reg [31:0] tx_cap [0:127];

	/* 4-bit 512B read responder with configurable phase_ns after negedge sd_clk_o
	 * and inverted pre-transition data before phase_ns. */
	task card_send_read_block;
		input integer nwords;
		integer w, b, i;
		reg [7:0]  cb;
		reg [3:0]  nib;
		reg [15:0] c0, c1, c2, c3;
		begin
			c0 = 16'd0; c1 = 16'd0; c2 = 16'd0; c3 = 16'd0;
			while (!sd_cmd_oe) @(posedge sd_clk_o);
			while (sd_cmd_oe)  @(posedge sd_clk_o);
			@(negedge sd_clk_o);
			@(negedge sd_clk_o);
			if (phase_ns > 0.0) begin
				sd_dat_i = 4'hF;
				#(phase_ns);
			end
			sd_dat_i = 4'h0; /* start bit */

			for (w = 0; w < nwords; w = w + 1) begin
				for (b = 0; b < 4; b = b + 1) begin
					case (b)
						0: cb = rx_buf[w][7:0];
						1: cb = rx_buf[w][15:8];
						2: cb = rx_buf[w][23:16];
						default: cb = rx_buf[w][31:24];
					endcase
					@(negedge sd_clk_o);
					nib = cb[7:4];
					if (phase_ns > 0.0) begin
						sd_dat_i = ~nib;
						#(phase_ns);
					end
					sd_dat_i = nib;
					c0 = crc16_step(c0, nib[0]);
					c1 = crc16_step(c1, nib[1]);
					c2 = crc16_step(c2, nib[2]);
					c3 = crc16_step(c3, nib[3]);

					@(negedge sd_clk_o);
					nib = cb[3:0];
					if (phase_ns > 0.0) begin
						sd_dat_i = ~nib;
						#(phase_ns);
					end
					sd_dat_i = nib;
					c0 = crc16_step(c0, nib[0]);
					c1 = crc16_step(c1, nib[1]);
					c2 = crc16_step(c2, nib[2]);
					c3 = crc16_step(c3, nib[3]);
				end
			end
			for (i = 15; i >= 0; i = i - 1) begin
				@(negedge sd_clk_o);
				nib = {c3[i], c2[i], c1[i], c0[i]};
				if (phase_ns > 0.0) begin
					sd_dat_i = ~nib;
					#(phase_ns);
				end
				sd_dat_i = nib;
			end
			@(negedge sd_clk_o);
			if (phase_ns > 0.0) begin
				sd_dat_i = 4'h0;
				#(phase_ns);
			end
			sd_dat_i = 4'hF;
		end
	endtask

	/* 4-bit 512B write receiver + CRC OK token & busy driven at phase_ns */
	task card_recv_write_block;
		input integer nwords;
		integer w, b, i;
		reg [3:0]  hn, ln;
		reg [7:0]  cb;
		reg [15:0] c0, c1, c2, c3, r0, r1, r2, r3;
		begin
			c0 = 16'd0; c1 = 16'd0; c2 = 16'd0; c3 = 16'd0;
			r0 = 16'd0; r1 = 16'd0; r2 = 16'd0; r3 = 16'd0;
			@(posedge sd_clk_o);
			while (!(sd_dat_oe && sd_dat_o == 4'h0)) @(posedge sd_clk_o);

			for (w = 0; w < nwords; w = w + 1) begin
				tx_cap[w] = 32'd0;
				for (b = 0; b < 4; b = b + 1) begin
					@(posedge sd_clk_o);
					hn = sd_dat_o;
					c0 = crc16_step(c0, hn[0]); c1 = crc16_step(c1, hn[1]);
					c2 = crc16_step(c2, hn[2]); c3 = crc16_step(c3, hn[3]);
					@(posedge sd_clk_o);
					ln = sd_dat_o;
					c0 = crc16_step(c0, ln[0]); c1 = crc16_step(c1, ln[1]);
					c2 = crc16_step(c2, ln[2]); c3 = crc16_step(c3, ln[3]);
					cb = {hn, ln};
					case (b)
						0: tx_cap[w][7:0]   = cb;
						1: tx_cap[w][15:8]  = cb;
						2: tx_cap[w][23:16] = cb;
						default: tx_cap[w][31:24] = cb;
					endcase
				end
			end
			for (i = 0; i < 16; i = i + 1) begin
				@(posedge sd_clk_o);
				r0 = {r0[14:0], sd_dat_o[0]};
				r1 = {r1[14:0], sd_dat_o[1]};
				r2 = {r2[14:0], sd_dat_o[2]};
				r3 = {r3[14:0], sd_dat_o[3]};
			end
			if (r0 !== c0 || r1 !== c1 || r2 !== c2 || r3 !== c3) begin
				$display("FAIL [phase=%.1fns] TX CRC16 mismatch", phase_ns);
				errors = errors + 1;
			end
			@(posedge sd_clk_o);
			while (sd_dat_oe) @(posedge sd_clk_o);

			/* Token 0_010_1 + 2 busy clocks at phase_ns */
			@(negedge sd_clk_o); #(phase_ns); sd_dat_i = 4'b1110;
			@(negedge sd_clk_o); #(phase_ns); sd_dat_i = 4'b1110;
			@(negedge sd_clk_o); #(phase_ns); sd_dat_i = 4'b1111;
			@(negedge sd_clk_o); #(phase_ns); sd_dat_i = 4'b1110;
			@(negedge sd_clk_o); #(phase_ns); sd_dat_i = 4'b1111;
			@(negedge sd_clk_o); #(phase_ns); sd_dat_i = 4'b1110;
			@(negedge sd_clk_o); #(phase_ns); sd_dat_i = 4'b1110;
			@(negedge sd_clk_o); #(phase_ns); sd_dat_i = 4'b1111;
		end
	endtask

	integer div_i, p_idx, w_i, total_pts;
	reg [31:0] st, val, exp_rsp;

	initial begin
		rst_n = 1'b0;
		repeat (8) @(posedge clk);
		rst_n = 1'b1;
		repeat (4) @(posedge clk);

		total_pts = 0;
		for (div_i = 1; div_i <= 2; div_i = div_i + 1) begin
			axi_wr(REG_CLKDIV, div_i[31:0]);
			axi_wr(REG_BLKSIZE, 32'd512);
			axi_wr(REG_BLKCNT, 32'd1);

			for (p_idx = 0; p_idx <= 30; p_idx = p_idx + 1) begin
				phase_ns = p_idx * 0.5;
				axi_wr(REG_CTRL, 32'h0000_001B); /* CLK_EN | BUS_WIDTH_4 | TX_CLR | RX_CLR */

				/* 1. CMD + R1 response (CRC7 checked) */
				exp_rsp = 32'h5A00_0000 | (div_i[31:0] << 16) | p_idx[31:0];
				fork
					begin
						axi_wr(REG_CMD, 32'h0000_814D); /* CMD13 R1 + CHECK_CRC */
						wait_idle();
					end
					begin
						card_send_r1(6'd13, exp_rsp);
					end
				join
				axi_rd(REG_STATUS, st);
				axi_rd(REG_RESP0, val);
				if (!st[3] || st[5] || st[6] || val !== exp_rsp) begin
					$display("FAIL [div=%0d phase=%.1fns R1]: st=%08h resp=%08h exp=%08h",
						div_i, phase_ns, st, val, exp_rsp);
					errors = errors + 1;
				end

				/* 2. 4-bit 512B Read */
				for (w_i = 0; w_i < 128; w_i = w_i + 1)
					rx_buf[w_i] = 32'hA000_0000 | (p_idx[31:0] << 16) | (div_i[31:0] << 8) | w_i[31:0];
				fork
					begin
						axi_wr(REG_CMD, 32'h0000_8411); /* CMD17 no-resp + DATA_EN */
						wait_idle();
					end
					begin
						card_send_read_block(128);
					end
				join
				axi_rd(REG_STATUS, st);
				if (!st[4] || st[7] || st[8] || st[31:24] !== 8'd128) begin
					$display("FAIL [div=%0d phase=%.1fns RD]: st=%08h", div_i, phase_ns, st);
					errors = errors + 1;
				end
				for (w_i = 0; w_i < 128; w_i = w_i + 1) begin
					axi_rd(REG_DATA, val);
					if (val !== rx_buf[w_i]) begin
						$display("FAIL [div=%0d phase=%.1fns RD w=%0d]: got=%08h exp=%08h",
							div_i, phase_ns, w_i, val, rx_buf[w_i]);
						errors = errors + 1;
					end
				end

				/* 3. 4-bit 512B Write */
				for (w_i = 0; w_i < 128; w_i = w_i + 1)
					axi_wr(REG_DATA, 32'h5000_0000 | (p_idx[31:0] << 16) | (div_i[31:0] << 8) | w_i[31:0]);
				fork
					begin
						axi_wr(REG_CMD, 32'h0000_8C18); /* CMD24 no-resp + DATA_EN + DATA_WRITE */
						wait_idle();
					end
					begin
						card_recv_write_block(128);
					end
				join
				axi_rd(REG_STATUS, st);
				if (!st[4] || st[7] || st[9]) begin
					$display("FAIL [div=%0d phase=%.1fns WR]: st=%08h", div_i, phase_ns, st);
					errors = errors + 1;
				end
				for (w_i = 0; w_i < 128; w_i = w_i + 1) begin
					if (tx_cap[w_i] !== (32'h5000_0000 | (p_idx[31:0] << 16) | (div_i[31:0] << 8) | w_i[31:0])) begin
						$display("FAIL [div=%0d phase=%.1fns WR w=%0d]: got=%08h",
							div_i, phase_ns, w_i, tx_cap[w_i]);
						errors = errors + 1;
					end
				end

				total_pts = total_pts + 1;
			end
		end

		if (errors == 0)
			$display("PASS mp_sdio_phase (%0d phase points, 0.0..15.0 ns @ 0.5 ns step, CLKDIV 1 & 2)", total_pts);
		else
			$display("FAIL mp_sdio_phase (%0d errors)", errors);
		$finish;
	end
endmodule
