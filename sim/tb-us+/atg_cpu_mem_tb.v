/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu_mem_tb: a small atg_cpu_mem (IMEM 64 words, DMEM 32 words) with
 * init files.  init: the files appear on the fetch, data and DMA ports.
 * ports: random traffic on the three ports at once (fetch, byte writes on
 * the data port, word writes and reads on the DMA port, IMEM writes by the
 * DMA) against a model; read latency 1, outputs held while disabled, the
 * address wraps, and x_rdata of an IMEM access is 0.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_mem_tb;
	localparam IWORDS = 64;
	localparam DWORDS = 32;

	reg clk = 1'b0;
	reg rst_n = 1'b1;
	reg i_en = 1'b0, d_en = 1'b0, x_en = 1'b0, x_we = 1'b0, x_imem = 1'b0;
	reg [31:0] i_addr = 0, d_addr = 0, d_wdata = 0, x_addr = 0, x_wdata = 0;
	reg [3:0] d_we = 4'd0;
	wire [31:0] i_rdata, d_rdata, x_rdata;
	integer seed = 1;
	integer errors = 0;
	integer i, e0, k;
	reg [31:0] mi [0:IWORDS-1];
	reg [31:0] md [0:DWORDS-1];
	reg [31:0] want_i, want_d, want_x;

	always #5 clk = !clk;

	atg_cpu_mem #(
		.IMEM_WORDS(IWORDS), .DMEM_WORDS(DWORDS),
		.IMEM_INIT("sim/tb/cpu/mem_init_i.hex"), .DMEM_INIT("sim/tb/cpu/mem_init_d.hex")
	) dut (
		.clk(clk), .rst_n(rst_n),
		.i_en(i_en), .i_addr(i_addr), .i_rdata(i_rdata),
		.d_en(d_en), .d_we(d_we), .d_addr(d_addr), .d_wdata(d_wdata), .d_rdata(d_rdata),
		.x_en(x_en), .x_we(x_we), .x_imem(x_imem), .x_addr(x_addr), .x_wdata(x_wdata),
		.x_rdata(x_rdata)
	);

	/* Board-size instance (128 KiB IMEM, 64 KiB DMEM) exercising >4096-word banks. */
	localparam KU_IWORDS = 32768;
	localparam KU_DWORDS = 16384;
	reg ku_rst_n = 1'b0;
	reg ku_i_en = 1'b0, ku_d_en = 1'b0, ku_x_en = 1'b0, ku_x_we = 1'b0, ku_x_imem = 1'b0;
	reg [31:0] ku_i_addr = 0, ku_d_addr = 0, ku_d_wdata = 0, ku_x_addr = 0, ku_x_wdata = 0;
	reg [3:0] ku_d_we = 4'd0;
	wire [31:0] ku_i_rdata, ku_d_rdata, ku_x_rdata;

	atg_cpu_mem #(
		.IMEM_WORDS(KU_IWORDS), .DMEM_WORDS(KU_DWORDS)
	) dut_ku (
		.clk(clk), .rst_n(ku_rst_n),
		.i_en(ku_i_en), .i_addr(ku_i_addr), .i_rdata(ku_i_rdata),
		.d_en(ku_d_en), .d_we(ku_d_we), .d_addr(ku_d_addr), .d_wdata(ku_d_wdata), .d_rdata(ku_d_rdata),
		.x_en(ku_x_en), .x_we(ku_x_we), .x_imem(ku_x_imem), .x_addr(ku_x_addr), .x_wdata(ku_x_wdata),
		.x_rdata(ku_x_rdata)
	);

	initial begin
		if ($value$plusargs("seed=%d", seed))
			;
		for (i = 0; i < IWORDS; i = i + 1)
			mi[i] = 32'hA000_0000 + i * 32'h0101_0101;
		for (i = 0; i < DWORDS; i = i + 1)
			md[i] = 32'hD000_0000 + i * 32'h0003_0007;
		/* init: read every word through each port. */
		e0 = errors;
		for (i = 0; i < IWORDS; i = i + 1) begin
			@(negedge clk);
			i_en = 1'b1;
			i_addr = 4 * i;
			d_en = 1'b1;
			d_addr = 4 * (i % DWORDS);
			x_en = 1'b1;
			x_imem = 1'b0;
			x_addr = 4 * ((i + 5) % DWORDS);
			@(negedge clk);
			i_en = 1'b0;
			d_en = 1'b0;
			x_en = 1'b0;
			if (x_rdata !== md[(i + 5) % DWORDS]) begin
				$display("FAIL init_x %0d: %h", i, x_rdata);
				errors = errors + 1;
			end
			@(negedge clk);
			if (i_rdata !== mi[i] || d_rdata !== md[i % DWORDS]) begin
				$display("FAIL init %0d: %h %h", i, i_rdata, d_rdata);
				errors = errors + 1;
			end
		end
		if (errors == e0)
			$display("PASS atg_cpu_mem.init");
		/* ports: random concurrent traffic. */
		e0 = errors;
		want_i = 32'hx;
		want_d = 32'hx;
		want_x = 32'hx;
		begin : blk_rand
			reg [31:0] pend_i, pend_d;
			pend_i = 32'hx;
			pend_d = 32'hx;
			for (k = 0; k < 4000; k = k + 1) begin
				@(negedge clk);
				/* Outputs of port A (2-cycle) and port B (1-cycle). */
				if (want_i !== 32'hx && i_rdata !== want_i) begin
					$display("FAIL fetch %h want %h", i_rdata, want_i);
					errors = errors + 1;
				end
				if (want_d !== 32'hx && d_rdata !== want_d) begin
					$display("FAIL data %h want %h", d_rdata, want_d);
					errors = errors + 1;
				end
				if (want_x !== 32'hx && x_rdata !== want_x) begin
					$display("FAIL dma %h want %h", x_rdata, want_x);
					errors = errors + 1;
				end
				want_i = pend_i;
				want_d = pend_d;
				i_en = $random(seed);
				i_addr = {$random(seed)} & 32'hFFFF_FFFC;	/* wraps */
				d_en = $random(seed);
				d_we = $random(seed);
				d_addr = {$random(seed)} & 32'hFFFF_FFFC;
				d_wdata = $random(seed);
				x_en = $random(seed);
				x_we = $random(seed);
				x_imem = $random(seed);
				x_addr = {$random(seed)} & 32'hFFFF_FFFC;
				/* The DMA never writes the word the data port uses in the same cycle. */
				if (!x_imem && (x_addr[6:2] == d_addr[6:2]))
					x_addr = x_addr ^ 32'h4;
				/* Nor IMEM words being fetched in the same cycle. */
				if (x_imem && (x_addr[7:2] == i_addr[7:2]))
					x_addr = x_addr ^ 32'h4;
				x_wdata = $random(seed);
				/* Model: read-first, then write. */
				if (i_en)
					pend_i = mi[i_addr[7:2]];
				if (d_en) begin
					pend_d = md[d_addr[6:2]];
				if (d_we[0]) md[d_addr[6:2]][7:0] = d_wdata[7:0];
				if (d_we[1]) md[d_addr[6:2]][15:8] = d_wdata[15:8];
				if (d_we[2]) md[d_addr[6:2]][23:16] = d_wdata[23:16];
				if (d_we[3]) md[d_addr[6:2]][31:24] = d_wdata[31:24];
			end
			if (x_en) begin
				if (x_imem) begin
					want_x = 32'd0;
					if (x_we)
						mi[x_addr[7:2]] = x_wdata;
				end else begin
					want_x = md[x_addr[6:2]];
					if (x_we)
						md[x_addr[6:2]] = x_wdata;
				end
			end
		end
		end
		if (errors == e0)
			$display("PASS atg_cpu_mem.ports");

		/* board_size: cross-bank concurrent traffic on 32768-word IMEM / 16384-word DMEM. */
		e0 = errors;
		begin : blk_board
			/* 8 addresses per 4096-word bank (8 IMEM banks -> 64 slots, 4 DMEM banks -> 32 slots). */
			reg [31:0] mi_b [0:63];
			reg [31:0] md_b [0:31];
			reg [31:0] pend_ki, pend_kd, want_ki, want_kd, want_kx;
			integer bnk, off, ia_s, da_s, xa_s;
			reg [14:0] ia_w, xia_w;
			reg [13:0] da_w, xda_w;

			@(negedge clk);
			i_en = 1'b0; d_en = 1'b0; x_en = 1'b0;
			ku_rst_n = 1'b0;
			repeat (3) @(negedge clk);
			ku_rst_n = 1'b1;

			/* Seed all 8 IMEM banks and 4 DMEM banks via DMA port B. */
			for (bnk = 0; bnk < 8; bnk = bnk + 1) begin
				for (off = 0; off < 8; off = off + 1) begin
					ia_s = bnk * 8 + off;
					mi_b[ia_s] = 32'h5100_0000 ^ (bnk << 16) ^ (off * 32'h0101_0003);
					@(negedge clk);
					ku_x_en = 1'b1;
					ku_x_we = 1'b1;
					ku_x_imem = 1'b1;
					ku_x_addr = ((bnk * 4096) + (off * 511)) << 2;
					ku_x_wdata = mi_b[ia_s];
				end
			end
			for (bnk = 0; bnk < 4; bnk = bnk + 1) begin
				for (off = 0; off < 8; off = off + 1) begin
					da_s = bnk * 8 + off;
					md_b[da_s] = 32'h5D00_0000 ^ (bnk << 16) ^ (off * 32'h0007_0105);
					@(negedge clk);
					ku_x_en = 1'b1;
					ku_x_we = 1'b1;
					ku_x_imem = 1'b0;
					ku_x_addr = ((bnk * 4096) + (off * 511)) << 2;
					ku_x_wdata = md_b[da_s];
				end
			end
			@(negedge clk);
			ku_x_en = 1'b0;
			ku_x_we = 1'b0;

			want_ki = 32'hx;
			want_kd = 32'hx;
			want_kx = 32'hx;
			pend_ki = 32'hx;
			pend_kd = 32'hx;
			for (k = 0; k < 2000; k = k + 1) begin
				@(negedge clk);
				if (want_ki !== 32'hx && ku_i_rdata !== want_ki) begin
					$display("FAIL ku fetch %h want %h", ku_i_rdata, want_ki);
					errors = errors + 1;
				end
				if (want_kd !== 32'hx && ku_d_rdata !== want_kd) begin
					$display("FAIL ku data %h want %h", ku_d_rdata, want_kd);
					errors = errors + 1;
				end
				if (want_kx !== 32'hx && ku_x_rdata !== want_kx) begin
					$display("FAIL ku dma %h want %h", ku_x_rdata, want_kx);
					errors = errors + 1;
				end
				want_ki = pend_ki;
				want_kd = pend_kd;

				ku_i_en = $random(seed);
				ia_s = {$random(seed)} & 6'h3F;
				ia_w = (ia_s[5:3] * 4096) + (ia_s[2:0] * 511);
				ku_i_addr = {15'd0, ia_w, 2'b00} | ({$random(seed)} & 32'hFFFE_0000);

				ku_d_en = $random(seed);
				ku_d_we = $random(seed);
				da_s = {$random(seed)} & 5'h1F;
				da_w = (da_s[4:3] * 4096) + (da_s[2:0] * 511);
				ku_d_addr = {16'd0, da_w, 2'b00} | ({$random(seed)} & 32'hFFFF_0000);
				ku_d_wdata = $random(seed);

				ku_x_en = $random(seed);
				ku_x_we = $random(seed);
				ku_x_imem = $random(seed);
				if (ku_x_imem) begin
					xa_s = {$random(seed)} & 6'h3F;
					if (xa_s == ia_s)
						xa_s = xa_s ^ 6'h01;
					xia_w = (xa_s[5:3] * 4096) + (xa_s[2:0] * 511);
					ku_x_addr = {15'd0, xia_w, 2'b00} | ({$random(seed)} & 32'hFFFE_0000);
				end else begin
					xa_s = {$random(seed)} & 5'h1F;
					if (xa_s == da_s)
						xa_s = xa_s ^ 5'h01;
					xda_w = (xa_s[4:3] * 4096) + (xa_s[2:0] * 511);
					ku_x_addr = {16'd0, xda_w, 2'b00} | ({$random(seed)} & 32'hFFFF_0000);
				end
				ku_x_wdata = $random(seed);

				if (ku_i_en)
					pend_ki = mi_b[ia_s];
				if (ku_d_en) begin
					pend_kd = md_b[da_s];
					if (ku_d_we[0]) md_b[da_s][7:0]   = ku_d_wdata[7:0];
					if (ku_d_we[1]) md_b[da_s][15:8]  = ku_d_wdata[15:8];
					if (ku_d_we[2]) md_b[da_s][23:16] = ku_d_wdata[23:16];
					if (ku_d_we[3]) md_b[da_s][31:24] = ku_d_wdata[31:24];
				end
				if (ku_x_en) begin
					if (ku_x_imem) begin
						want_kx = 32'd0;
						if (ku_x_we)
							mi_b[xa_s] = ku_x_wdata;
					end else begin
						want_kx = md_b[xa_s];
						if (ku_x_we)
							md_b[xa_s] = ku_x_wdata;
					end
				end
			end
		end
		if (errors == e0)
			$display("PASS atg_cpu_mem.board_size");
		if (errors == 0)
			$display("PASS atg_cpu_mem");
		$finish;
	end
endmodule

`default_nettype wire
