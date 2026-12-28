/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu_mem: IMEM and DMEM of the CP's CPU, block RAMs with initial
 * images from $readmemh.
 *
 * IMEM: port A is the core's fetch (read), port B the DMA's writes (the
 * CPFW image load).  DMEM: port A is the data port (byte writes), port B
 * the DMA (whole words).  Each read returns the word the cycle after its
 * enable and the output stays until the next enabled access (the BRAM
 * output register: atg_cpu_core relies on this for i_rdata).  A write
 * returns the old word (read-first).  Addresses are byte offsets; bits
 * above the size wrap.  x_rdata of an IMEM access is 0.  The contents are
 * not reset.  See spec/gpu/cp/atg_cpu_mem.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_mem #(
	parameter IMEM_WORDS = 8192,	/* IMEM size in 32-bit words (32 KiB) */
	parameter DMEM_WORDS = 4096,	/* DMEM size in words (16 KiB) */
	parameter IMEM_INIT = "",	/* $readmemh file of the IMEM image ("" = none) */
	parameter DMEM_INIT = "",	/* $readmemh file of the DMEM image (32-bit words; used when DMEM_INIT_B0 is "") */
	parameter DMEM_INIT_B0 = "",	/* $readmemh file of DMEM byte column 0 (bits 7:0), one byte per line ("" = use DMEM_INIT) */
	parameter DMEM_INIT_B1 = "",	/* the same for byte column 1 (bits 15:8) */
	parameter DMEM_INIT_B2 = "",	/* the same for byte column 2 (bits 23:16) */
	parameter DMEM_INIT_B3 = ""	/* the same for byte column 3 (bits 31:24) */
) (
input wire clk,
input wire rst_n,
	/* Fetch (atg_cpu_core) */
input wire i_en,
input wire [31:0] i_addr,
output reg [31:0] i_rdata,
	/* Data (from atg_cpu_win) */
input wire d_en,
input wire [3:0] d_we,
input wire [31:0] d_addr,
input wire [31:0] d_wdata,
output reg [31:0] d_rdata,
	/* DMA (from atg_cpu_dma) */
input wire x_en,
input wire x_we,
input wire x_imem,
input wire [31:0] x_addr,
input wire [31:0] x_wdata,
output wire [31:0] x_rdata
);
localparam IW = $clog2(IMEM_WORDS);
localparam DW = $clog2(DMEM_WORDS);

reg [31:0] imem [0:IMEM_WORDS-1];

	initial begin
		if (IMEM_INIT != "")
			$readmemh(IMEM_INIT, imem);
	end

wire [IW-1:0] ia = i_addr[IW+1:2];
wire [IW-1:0] xia = x_addr[IW+1:2];
wire [DW-1:0] da = d_addr[DW+1:2];
wire [DW-1:0] xda = x_addr[DW+1:2];

	/* IMEM port A: fetch. */
	always @(posedge clk) begin
		if (i_en)
			i_rdata <= imem[ia];
	end

	/* IMEM port B: DMA writes. */
	always @(posedge clk) begin
		if (x_en && x_imem && x_we)
			imem[xia] <= x_wdata;
	end

	/*
	 * DMEM: four 8-bit columns, each a true dual-port block RAM with one
	 * always block per port (port A: data, byte write enable d_we[k];
	 * port B: DMA, whole words).  The columns are initialised straight from
	 * their own $readmemh files (DMEM_INIT_Bk, one byte per line); a 32-bit
	 * image (DMEM_INIT) is split into the columns only when DMEM_INIT_B0
	 * is empty.
	 */
reg [31:0] x_word;
reg x_was_imem;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			x_was_imem <= 1'b0;
		else if (x_en)
			x_was_imem <= x_imem;
	end

	genvar gk;
	generate
		for (gk = 0; gk < 4; gk = gk + 1) begin : g_dmem_col
			(* ram_style = "block" *) reg [7:0] dmem_b [0:DMEM_WORDS-1];

			if (DMEM_INIT_B0 != "") begin : g_init_col
				if (gk == 0) begin : g_b0
					initial $readmemh(DMEM_INIT_B0, dmem_b);
				end
				if (gk == 1 && DMEM_INIT_B1 != "") begin : g_b1
					initial $readmemh(DMEM_INIT_B1, dmem_b);
				end
				if (gk == 2 && DMEM_INIT_B2 != "") begin : g_b2
					initial $readmemh(DMEM_INIT_B2, dmem_b);
				end
				if (gk == 3 && DMEM_INIT_B3 != "") begin : g_b3
					initial $readmemh(DMEM_INIT_B3, dmem_b);
				end
			end else if (DMEM_INIT != "") begin : g_init_word
			reg [31:0] img [0:DMEM_WORDS-1];
				integer init_k;
				initial begin
					$readmemh(DMEM_INIT, img);
					for (init_k = 0; init_k < DMEM_WORDS; init_k = init_k + 1)
						dmem_b[init_k] = img[init_k][gk*8 +: 8];
				end
			end

			/* DMEM port A: data, byte writes. */
			always @(posedge clk) begin
				if (d_en) begin
					d_rdata[gk*8 +: 8] <= dmem_b[da];
					if (d_we[gk])
						dmem_b[da] <= d_wdata[gk*8 +: 8];
				end
			end

			/* DMEM port B: DMA, whole words. */
			always @(posedge clk) begin
				if (x_en && !x_imem) begin
					x_word[gk*8 +: 8] <= dmem_b[xda];
					if (x_we)
						dmem_b[xda] <= x_wdata[gk*8 +: 8];
				end
			end
		end
	endgenerate

assign x_rdata = x_was_imem ? 32'd0 : x_word;

wire unused_ok = &{1'b0, i_addr[31:IW+2], i_addr[1:0], d_addr[31:DW+2], d_addr[1:0],
		x_addr[31:2], x_addr[1:0]};
endmodule

`default_nettype wire
