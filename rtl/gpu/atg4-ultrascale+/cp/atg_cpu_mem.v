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

`ifdef SYNTH_ASIC
	/* 5nm ASIC: 2-bank IMEM + 1-bank DMEM x 4-bit nibble SRAMs (ABITS+W <= 16, RD_ADDR port_fo <= 16) with 2-cycle latency. */
	localparam integer IBW = IW - 1;
	localparam integer IBANK_WORDS = IMEM_WORDS / 2;

	reg [31:0] imem [0:IMEM_WORDS-1];
	reg [31:0] dmem [0:DMEM_WORDS-1];

	wire [IW-1:0] ia  = i_addr[IW+1:2];
	wire [IW-1:0] xia = x_addr[IW+1:2];
	wire [DW-1:0] da  = d_addr[DW+1:2];
	wire [DW-1:0] xda = x_addr[DW+1:2];

	wire [IBW-1:0] ia_sub  = ia[IBW-1:0];
	wire [IBW-1:0] xia_sub = xia[IBW-1:0];
	wire           ia_bnk  = ia[IW-1];
	wire           xia_bnk = xia[IW-1];

	wire rst_mem = !rst_n;
	reg [31:0] i_q0, i_q1;
	reg [31:0] d_q, x_q;
	reg [31:0] x_word;
	reg i_en_d1_lo, i_en_d1_hi;
	reg d_en_d1_lo, d_en_d1_hi;
	reg x_en_d1_lo, x_en_d1_hi;
	reg [3:0] i_bnk_d1_r;
	reg x_wimem_d1_lo, x_wimem_d1_hi, x_wimem_d1_c0, x_wimem_d1_c1;
	reg x_was_imem_lo, x_was_imem_hi;
	reg [7:0] x_imem_wr_r [0:1];
	reg [7:0] x_dmem_wr_r, d_dmem_wr_r;
	reg [3:0] d_dmem_wr_byp_r, x_dmem_wr_byp_r;
	reg [IBW-1:0] xia_w_r [0:1];
	reg [DW-1:0] xda_w_r, xda_byp_r;
	reg [DW-1:0] da_w_r, da_byp_r;
	reg [31:0] x_wdata_i_r [0:1];
	reg [31:0] x_wdata_d_r, d_wdata_r;
	reg [3:0]  d_byp_d_r, d_byp_x_r, x_raw_d_r, x_raw_x_r;
	reg [31:0] d_byp_w_r, x_byp_w_r;

	integer bi;
	wire [3:0] d_wr_en_w = {4{d_en}} & d_we;
	wire x_iwr_w = x_en && x_imem && x_we;
	wire x_dwr_w = x_en && !x_imem && x_we;

	always @(posedge clk or posedge rst_mem) begin
		if (rst_mem) begin
			i_en_d1_lo    <= 1'b0; i_en_d1_hi <= 1'b0;
			d_en_d1_lo    <= 1'b0; d_en_d1_hi <= 1'b0;
			x_en_d1_lo    <= 1'b0; x_en_d1_hi <= 1'b0;
			i_bnk_d1_r    <= 4'd0;
			x_wimem_d1_lo <= 1'b0; x_wimem_d1_hi <= 1'b0;
			x_wimem_d1_c0 <= 1'b0; x_wimem_d1_c1 <= 1'b0;
			x_was_imem_lo <= 1'b0; x_was_imem_hi <= 1'b0;
			x_dmem_wr_r   <= 8'd0; d_dmem_wr_r <= 8'd0;
			d_dmem_wr_byp_r <= 4'd0; x_dmem_wr_byp_r <= 4'd0;
			xda_w_r       <= {DW{1'b0}}; xda_byp_r <= {DW{1'b0}};
			da_w_r        <= {DW{1'b0}}; da_byp_r  <= {DW{1'b0}};
			x_wdata_d_r   <= 32'd0; d_wdata_r <= 32'd0;
			d_byp_d_r     <= 4'd0; d_byp_x_r <= 4'd0;
			x_raw_d_r     <= 4'd0; x_raw_x_r <= 4'd0;
			d_byp_w_r     <= 32'd0; x_byp_w_r <= 32'd0;
			for (bi = 0; bi < 2; bi = bi + 1) begin
				x_imem_wr_r[bi] <= 8'd0;
				xia_w_r[bi]     <= {IBW{1'b0}};
				x_wdata_i_r[bi] <= 32'd0;
			end
		end else begin
			i_en_d1_lo <= i_en; i_en_d1_hi <= i_en;
			d_en_d1_lo <= d_en; d_en_d1_hi <= d_en;
			x_en_d1_lo <= x_en; x_en_d1_hi <= x_en;
			i_bnk_d1_r <= {4{ia_bnk}};
			for (bi = 0; bi < 2; bi = bi + 1) begin
				x_imem_wr_r[bi] <= {8{x_iwr_w && (xia_bnk == bi[0])}};
				xia_w_r[bi]     <= xia_sub;
				x_wdata_i_r[bi] <= x_wdata;
			end
			x_dmem_wr_r     <= {8{x_dwr_w}};
			x_dmem_wr_byp_r <= {4{x_dwr_w}};
			d_dmem_wr_r     <= {{2{d_wr_en_w[3]}}, {2{d_wr_en_w[2]}}, {2{d_wr_en_w[1]}}, {2{d_wr_en_w[0]}}};
			d_dmem_wr_byp_r <= d_wr_en_w;
			xda_w_r         <= xda; xda_byp_r <= xda;
			da_w_r          <= da;  da_byp_r  <= da;
			x_wdata_d_r     <= x_wdata;
			d_wdata_r       <= d_wdata;

			d_byp_d_r <= {4{(da  == da_byp_r)}}  & d_dmem_wr_byp_r;
			d_byp_x_r <= {4{(da  == xda_byp_r)}} & x_dmem_wr_byp_r;
			x_raw_d_r <= {4{(xda == da_byp_r)}}  & d_dmem_wr_byp_r;
			x_raw_x_r <= {4{(xda == xda_byp_r)}} & x_dmem_wr_byp_r;
			d_byp_w_r <= d_wdata_r;
			x_byp_w_r <= x_wdata_d_r;
			if (x_en) begin
				x_wimem_d1_lo <= x_imem; x_wimem_d1_hi <= x_imem;
				x_wimem_d1_c0 <= x_imem; x_wimem_d1_c1 <= x_imem;
			end
			if (x_en_d1_lo) x_was_imem_lo <= x_wimem_d1_lo;
			if (x_en_d1_hi) x_was_imem_hi <= x_wimem_d1_hi;
		end
	end

	/* Stage 1: 2-bank IMEM (12b x 4b) + 1-bank DMEM (12b x 4b) SRAM macros. */
	genvar gb, gn;
	generate
		for (gb = 0; gb < 2; gb = gb + 1) begin : g_imem_b
			wire [31:0] iq_bank;
			for (gn = 0; gn < 8; gn = gn + 1) begin : g_nib
				reg [3:0] imem_bn [0:IBANK_WORDS-1];
				reg [3:0] iq_r;
				integer init_k;
				initial begin
					if (IMEM_INIT != "") begin
						$readmemh(IMEM_INIT, imem);
						for (init_k = 0; init_k < IBANK_WORDS; init_k = init_k + 1)
							imem_bn[init_k] = imem[(gb * IBANK_WORDS) + init_k][gn*4 +: 4];
					end
				end
				always @(posedge clk) begin
					iq_r <= imem_bn[ia_sub];
					if (x_imem_wr_r[gb][gn]) imem_bn[xia_w_r[gb]] <= x_wdata_i_r[gb][gn*4 +: 4];
				end
				assign iq_bank[gn*4 +: 4] = iq_r;
			end
			if (gb == 0) begin : g_i0
				always @(*) i_q0 = iq_bank;
			end else begin : g_i1
				always @(*) i_q1 = iq_bank;
			end
		end

		for (gn = 0; gn < 8; gn = gn + 1) begin : g_dmem_n
			reg [3:0] dmem_n [0:DMEM_WORDS-1];
			reg [3:0] dq_r, xq_r;
			integer init_k;
			initial begin
				if (DMEM_INIT != "") begin
					$readmemh(DMEM_INIT, dmem);
					for (init_k = 0; init_k < DMEM_WORDS; init_k = init_k + 1)
						dmem_n[init_k] = dmem[init_k][gn*4 +: 4];
				end
			end
			always @(posedge clk) begin
				dq_r <= dmem_n[da];
				xq_r <= dmem_n[xda];
				if (d_dmem_wr_r[gn]) dmem_n[da_w_r]  <= d_wdata_r[gn*4 +: 4];
				if (x_dmem_wr_r[gn]) dmem_n[xda_w_r] <= x_wdata_d_r[gn*4 +: 4];
			end
			always @(*) begin
				d_q[gn*4 +: 4] = dq_r;
				x_q[gn*4 +: 4] = xq_r;
			end
		end
	endgenerate

	wire [31:0] i_q_mux = {
		i_bnk_d1_r[3] ? i_q1[31:24] : i_q0[31:24],
		i_bnk_d1_r[2] ? i_q1[23:16] : i_q0[23:16],
		i_bnk_d1_r[1] ? i_q1[15:8]  : i_q0[15:8],
		i_bnk_d1_r[0] ? i_q1[7:0]   : i_q0[7:0]
	};
	wire [31:0] d_q_mux = {
		d_byp_x_r[3] ? x_byp_w_r[31:24] : d_byp_d_r[3] ? d_byp_w_r[31:24] : d_q[31:24],
		d_byp_x_r[2] ? x_byp_w_r[23:16] : d_byp_d_r[2] ? d_byp_w_r[23:16] : d_q[23:16],
		d_byp_x_r[1] ? x_byp_w_r[15:8]  : d_byp_d_r[1] ? d_byp_w_r[15:8]  : d_q[15:8],
		d_byp_x_r[0] ? x_byp_w_r[7:0]   : d_byp_d_r[0] ? d_byp_w_r[7:0]   : d_q[7:0]
	};
	wire [31:0] x_q_mux = {
		x_raw_x_r[3] ? x_byp_w_r[31:24] : x_raw_d_r[3] ? d_byp_w_r[31:24] : x_q[31:24],
		x_raw_x_r[2] ? x_byp_w_r[23:16] : x_raw_d_r[2] ? d_byp_w_r[23:16] : x_q[23:16],
		x_raw_x_r[1] ? x_byp_w_r[15:8]  : x_raw_d_r[1] ? d_byp_w_r[15:8]  : x_q[15:8],
		x_raw_x_r[0] ? x_byp_w_r[7:0]   : x_raw_d_r[0] ? d_byp_w_r[7:0]   : x_q[7:0]
	};

	/* Stage 2: clean output registers (2-cycle total latency, hold while disabled). */
	always @(posedge clk) begin
		if (i_en_d1_lo) i_rdata[15:0]  <= i_q_mux[15:0];
		if (i_en_d1_hi) i_rdata[31:16] <= i_q_mux[31:16];
		if (d_en_d1_lo) d_rdata[15:0]  <= d_q_mux[15:0];
		if (d_en_d1_hi) d_rdata[31:16] <= d_q_mux[31:16];
		if (x_en_d1_lo && !x_wimem_d1_c0) x_word[15:0]  <= x_q_mux[15:0];
		if (x_en_d1_hi && !x_wimem_d1_c1) x_word[31:16] <= x_q_mux[31:16];
	end

	assign x_rdata[15:0]  = x_was_imem_lo ? 16'd0 : x_word[15:0];
	assign x_rdata[31:16] = x_was_imem_hi ? 16'd0 : x_word[31:16];
`else
	wire [IW-1:0] ia = i_addr[IW+1:2];
	wire [IW-1:0] xia = x_addr[IW+1:2];
	wire [DW-1:0] da = d_addr[DW+1:2];
	wire [DW-1:0] xda = x_addr[DW+1:2];

`ifdef SYNTH_KINTEX_ULTRASCALE
	localparam integer USE_SINGLE_IBANK = 1;
	localparam integer USE_SINGLE_DBANK = 1;
`else
	localparam integer USE_SINGLE_IBANK = (IMEM_WORDS <= 4096);
	localparam integer USE_SINGLE_DBANK = (DMEM_WORDS <= 4096);
`endif

	/* IMEM port A: fetch (2-cycle BRAM + output register, hold while disabled). */
	(* max_fanout = 8 *) reg i_en_d1;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			i_en_d1 <= 1'b0;
		else
			i_en_d1 <= i_en;
	end

	generate
		if (USE_SINGLE_IBANK != 0) begin : g_imem_1b
			(* ram_style = "block", cascade_height = 1 *) reg [31:0] imem [0:IMEM_WORDS-1];
			reg [31:0] imem_q;

			if (IMEM_INIT != "") begin : g_init_i
				initial $readmemh(IMEM_INIT, imem);
			end

			always @(posedge clk) begin
				if (i_en)
					imem_q <= imem[ia];
				if (i_en_d1)
					i_rdata <= imem_q;
			end

			always @(posedge clk) begin
				if (x_en && x_imem && x_we)
					imem[xia] <= x_wdata;
			end
		end else begin : g_imem_mb
			localparam integer IBANK_WORDS = 4096;
			localparam integer N_IBANKS    = (IMEM_WORDS + IBANK_WORDS - 1) / IBANK_WORDS;
			localparam integer IB_W        = $clog2(N_IBANKS);
			localparam integer ISUB_W      = 12;

			wire [ISUB_W-1:0] ia_sub  = ia[ISUB_W-1:0];
			wire [ISUB_W-1:0] xia_sub = xia[ISUB_W-1:0];
			wire [IB_W-1:0]   ia_bnk  = ia[IW-1:ISUB_W];
			wire [IB_W-1:0]   xia_bnk = xia[IW-1:ISUB_W];

			reg [IB_W-1:0] ia_bnk_d1;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					ia_bnk_d1 <= {IB_W{1'b0}};
				else if (i_en)
					ia_bnk_d1 <= ia_bnk;
			end

			wire [31:0] imem_q [0:N_IBANKS-1];
			genvar gib;
			for (gib = 0; gib < N_IBANKS; gib = gib + 1) begin : g_imem_bank
				(* ram_style = "block" *) reg [31:0] imem_b [0:IBANK_WORDS-1];
				reg [31:0] imem_qr;

				if (IMEM_INIT != "") begin : g_init_ib
					reg [31:0] img [0:IMEM_WORDS-1];
					integer init_k;
					initial begin
						$readmemh(IMEM_INIT, img);
						for (init_k = 0; init_k < IBANK_WORDS; init_k = init_k + 1) begin
							if (gib * IBANK_WORDS + init_k < IMEM_WORDS)
								imem_b[init_k] = img[gib * IBANK_WORDS + init_k];
						end
					end
				end

				always @(posedge clk) begin
					if (i_en && (ia_bnk == gib[IB_W-1:0]))
						imem_qr <= imem_b[ia_sub];
				end

				always @(posedge clk) begin
					if (x_en && x_imem && x_we && (xia_bnk == gib[IB_W-1:0]))
						imem_b[xia_sub] <= x_wdata;
				end

				assign imem_q[gib] = imem_qr;
			end

			always @(posedge clk) begin
				if (i_en_d1)
					i_rdata <= imem_q[ia_bnk_d1];
			end
		end
	endgenerate

	/*
	 * DMEM: four 8-bit columns, each a true dual-port block RAM (port A 2-cycle, port B 1-cycle).
	 */
	reg [31:0] d_q, x_word;
	reg d_en_d1;
	reg x_was_imem;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			d_en_d1    <= 1'b0;
			x_was_imem <= 1'b0;
		end else begin
			d_en_d1    <= d_en;
			if (x_en)
				x_was_imem <= x_imem;
		end
	end

	genvar gk;
	generate
		if (USE_SINGLE_DBANK != 0) begin : g_dmem_1b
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

				always @(posedge clk) begin
					if (d_en) begin
						d_q[gk*8 +: 8] <= dmem_b[da];
						if (d_we[gk])
							dmem_b[da] <= d_wdata[gk*8 +: 8];
					end
					if (d_en_d1)
						d_rdata[gk*8 +: 8] <= d_q[gk*8 +: 8];
				end

				always @(posedge clk) begin
					if (x_en && !x_imem) begin
						x_word[gk*8 +: 8] <= dmem_b[xda];
						if (x_we)
							dmem_b[xda] <= x_wdata[gk*8 +: 8];
					end
				end
			end
		end else begin : g_dmem_mb
			localparam integer DBANK_WORDS = 4096;
			localparam integer N_DBANKS    = (DMEM_WORDS + DBANK_WORDS - 1) / DBANK_WORDS;
			localparam integer DB_W        = $clog2(N_DBANKS);
			localparam integer DSUB_W      = 12;

			wire [DSUB_W-1:0] da_sub  = da[DSUB_W-1:0];
			wire [DSUB_W-1:0] xda_sub = xda[DSUB_W-1:0];
			wire [DB_W-1:0]   da_bnk  = da[DW-1:DSUB_W];
			wire [DB_W-1:0]   xda_bnk = xda[DW-1:DSUB_W];

			reg [DB_W-1:0] da_bnk_d1, xda_bnk_d1;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					da_bnk_d1  <= {DB_W{1'b0}};
					xda_bnk_d1 <= {DB_W{1'b0}};
				end else begin
					if (d_en)
						da_bnk_d1 <= da_bnk;
					if (x_en)
						xda_bnk_d1 <= xda_bnk;
				end
			end

			wire [31:0] dmem_q [0:N_DBANKS-1];
			wire [31:0] xmem_q [0:N_DBANKS-1];
			genvar gdb;
			for (gdb = 0; gdb < N_DBANKS; gdb = gdb + 1) begin : g_dmem_bank
				for (gk = 0; gk < 4; gk = gk + 1) begin : g_dmem_col
					(* ram_style = "block" *) reg [7:0] dmem_b [0:DBANK_WORDS-1];
					reg [7:0] d_qr, x_qr;

					if (DMEM_INIT_B0 != "") begin : g_init_col
						reg [7:0] img_c [0:DMEM_WORDS-1];
						integer init_k;
						if (gk == 0) begin : g_b0
							initial begin
								$readmemh(DMEM_INIT_B0, img_c);
								for (init_k = 0; init_k < DBANK_WORDS; init_k = init_k + 1)
									if (gdb * DBANK_WORDS + init_k < DMEM_WORDS)
										dmem_b[init_k] = img_c[gdb * DBANK_WORDS + init_k];
							end
						end
						if (gk == 1 && DMEM_INIT_B1 != "") begin : g_b1
							initial begin
								$readmemh(DMEM_INIT_B1, img_c);
								for (init_k = 0; init_k < DBANK_WORDS; init_k = init_k + 1)
									if (gdb * DBANK_WORDS + init_k < DMEM_WORDS)
										dmem_b[init_k] = img_c[gdb * DBANK_WORDS + init_k];
							end
						end
						if (gk == 2 && DMEM_INIT_B2 != "") begin : g_b2
							initial begin
								$readmemh(DMEM_INIT_B2, img_c);
								for (init_k = 0; init_k < DBANK_WORDS; init_k = init_k + 1)
									if (gdb * DBANK_WORDS + init_k < DMEM_WORDS)
										dmem_b[init_k] = img_c[gdb * DBANK_WORDS + init_k];
							end
						end
						if (gk == 3 && DMEM_INIT_B3 != "") begin : g_b3
							initial begin
								$readmemh(DMEM_INIT_B3, img_c);
								for (init_k = 0; init_k < DBANK_WORDS; init_k = init_k + 1)
									if (gdb * DBANK_WORDS + init_k < DMEM_WORDS)
										dmem_b[init_k] = img_c[gdb * DBANK_WORDS + init_k];
							end
						end
					end else if (DMEM_INIT != "") begin : g_init_word
						reg [31:0] img [0:DMEM_WORDS-1];
						integer init_k;
						initial begin
							$readmemh(DMEM_INIT, img);
							for (init_k = 0; init_k < DBANK_WORDS; init_k = init_k + 1)
								if (gdb * DBANK_WORDS + init_k < DMEM_WORDS)
									dmem_b[init_k] = img[gdb * DBANK_WORDS + init_k][gk*8 +: 8];
						end
					end

					always @(posedge clk) begin
						if (d_en && (da_bnk == gdb[DB_W-1:0])) begin
							d_qr <= dmem_b[da_sub];
							if (d_we[gk])
								dmem_b[da_sub] <= d_wdata[gk*8 +: 8];
						end
					end

					always @(posedge clk) begin
						if (x_en && !x_imem && (xda_bnk == gdb[DB_W-1:0])) begin
							x_qr <= dmem_b[xda_sub];
							if (x_we)
								dmem_b[xda_sub] <= x_wdata[gk*8 +: 8];
						end
					end

					assign dmem_q[gdb][gk*8 +: 8] = d_qr;
					assign xmem_q[gdb][gk*8 +: 8] = x_qr;
				end
			end

			always @(posedge clk) begin
				if (d_en_d1)
					d_rdata <= dmem_q[da_bnk_d1];
			end

			wire [31:0] x_word_mb = xmem_q[xda_bnk_d1];
			wire [31:0] d_q_mb    = dmem_q[da_bnk_d1];
			always @(*) begin
				x_word = x_word_mb;
				d_q    = d_q_mb;
			end
		end
	endgenerate

	assign x_rdata = x_was_imem ? 32'd0 : x_word;
`endif

	wire unused_ok = &{1'b0, i_addr[31:IW+2], i_addr[1:0], d_addr[31:DW+2], d_addr[1:0],
		x_addr[31:2], x_addr[1:0]};
endmodule

`default_nettype wire
