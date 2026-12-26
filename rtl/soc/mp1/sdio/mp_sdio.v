/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_sdio: 4-bit SDIO / SDHC / SDXC Host Controller (AXI4-Lite 32-bit slave).
 * Base: 0x1002_0000 (64 KiB window).
 *
 * Features:
 *   - 1-bit (DAT0) and 4-bit (DAT[3:0]) bus widths
 *   - Programmable SD clock divider: f_sd = f_clk / (2 * (CLKDIV + 1))
 *     (default 124 @ 100 MHz -> 400 kHz init; minimum effective CLKDIV is 1 -> 25 MHz;
 *      writing 0 is treated as 1 and reads back 1)
 *   - Hardware 80-clock power-up initialization pulse sequence
 *   - Hardware CRC7 generation & verification on CMD (48-bit & 136-bit R2)
 *   - 4 parallel hardware CRC16-CCITT engines on DAT[3:0]
 *   - 512-byte (128 x 32-bit) TX FIFO and 512-byte (128 x 32-bit) RX FIFO
 *   - Automatic SD clock stretching on RX FIFO full / TX FIFO empty
 *   - Single and multi-block read/write, R1/R1b/R2/R3/R6/R7 responses,
 *     write CRC status token check & card busy wait, level IRQ
 *
 * Register Map:
 *   0x00 CTRL     (RW): [0]=CLK_EN, [1]=BUS_WIDTH_4,
 *                       [2]=SW_RESET(W1P, RO=1 while pending sd_clk LOW edge;
 *                                    software performing read-modify-write on CTRL
 *                                    must clear bit 2 to avoid re-triggering SW_RESET),
 *                       [3]=TX_FIFO_CLR(W1P), [4]=RX_FIFO_CLR(W1P), [5]=INIT_CLKS(W1P),
 *                       [6]=RX_SAMPLE_FALL (0=sample on sd_rise, 1=sample on sd_fall)
 *   0x04 CLKDIV   (RW): [15:0]=DIV (default 124 -> 400 kHz @ 100 MHz;
 *                       effective divider and readback are max(1, written 16-bit);
 *                       writing 0 is treated as 1 and reads back 1; raw register is
 *                       not clamped on write so byte-wise writes work cleanly)
 *   0x08 CMD      (RW): [5:0]=IDX, [7:6]=RESP_TYPE (0=none,1=48b,2=136b,3->48b),
 *                       [8]=CHECK_CRC, [9]=CHECK_BUSY, [10]=DATA_EN,
 *                       [11]=DATA_WRITE,
 *                       [15]=START (accepted when CMD_BUSY==0 && DAT_BUSY==0 &&
 *                                   INIT_BUSY==0, or queued during pending SW_RESET
 *                                   when no INIT_CLKS/START is already queued;
 *                                   otherwise dropped with sticky STATUS[15]=1)
 *   0x0C ARG      (RW): [31:0] command argument
 *   0x10 BLKSIZE  (RW): [11:0] bytes per block (default 512)
 *   0x14 BLKCNT   (RW): [15:0] number of blocks (default 1)
 *   0x18 STATUS   (RO): [0]=CMD_BUSY (also 1 during pending SW_RESET, queued START,
 *                                     and final 8 trailing SD clocks),
 *                       [1]=DAT_BUSY (1 while DAT RX/TX active or RX FIFO push in flight;
 *                                     RX_LEVEL never increases after DAT_BUSY==0 is observed),
 *                       [2]=CARD_BUSY, [3]=CMD_DONE, [4]=DAT_DONE,
 *                       [5]=CMD_TIMEOUT, [6]=CMD_CRC_ERR, [7]=DAT_TIMEOUT,
 *                       [8]=DAT_CRC_ERR, [9]=WR_CRC_NAK, [10]=TX_EMPTY, [11]=TX_FULL,
 *                       [12]=RX_EMPTY, [13]=RX_FULL, [14]=INIT_BUSY,
 *                       [15]=CMD_BUSY_DROP (set only when START is dropped: busy engine or
 *                                           queued INIT_CLKS/START; not set for a START
 *                                           queued during pending SW_RESET),
 *                       [23:16]=TX_LEVEL(words), [31:24]=RX_LEVEL(words)
 *   0x1C IRQ_STAT (RW1C): [0]=CMD_DONE, [1]=DAT_DONE, [2]=ERR
 *   0x20 IRQ_EN   (RW): [2:0] enable mask
 *   0x24 RESP0    (RO): Short response [39:8] or Long R2 [31:0]
 *   0x28 RESP1    (RO): Long R2 [63:32]
 *   0x2C RESP2    (RO): Long R2 [95:64]
 *   0x30 RESP3    (RO): Long R2 [127:96]
 *   0x34 DATA     (RW): Write -> push TX FIFO; Read -> pop RX FIFO (little-endian)
 *   0x38 TIMEOUT  (RW): [31:0] data/busy timeout in SD clock cycles
 *                       (default 5,000,000 = 200 ms @ 25 MHz;
 *                        CMD Ncr response timeout is capped at 256 SD clocks;
 *                        read DAT timeout starts at end of CMD TX)
 *
 * Operational Guarantees & Error Behavior:
 *   - Clean sd_clk Stop & SW_RESET Escape: Clearing CLK_EN or writing SW_RESET
 *     while sd_clk is HIGH finishes the active HIGH half-period cleanly before
 *     stopping LOW (preserving min HIGH/LOW pulse width and period). Regardless
 *     of simultaneous CLK_EN=0, rx_stall/tx_stall, or any CMD/DAT state, within
 *     (CLKDIV + 1) plus a few clk cycles after writing SW_RESET, STATUS[0]/[1]/[14]
 *     and CTRL[2] read 0 and both FIFOs are empty. SW_RESET releases CMD/DAT OE
 *     immediately, cancels queued START/INIT_CLKS, and overrides same-cycle
 *     completion/timeout so STATUS result bits and IRQ_STAT clear to 0. CTRL
 *     writes with bit 2=0 during pending SW_RESET do not cancel the wait or
 *     truncate clock widths. A START written during pending SW_RESET latches
 *     ARG/BLKSIZE/BLKCNT at write time and executes once reset completes without
 *     setting STATUS[15]; a START written while INIT_CLKS is queued is dropped
 *     with STATUS[15]=1.
 *   - Parallel DAT Read (Fast Nac): For read commands (DATA_EN=1, DATA_WRITE=0),
 *     the DAT RX sub-FSM arms at the end of CMD TX so fast Nac=2 cards are
 *     captured during response reception. Read TIMEOUT counts from end of CMD TX,
 *     so both DAT_DONE (e.g., short 8B/64B blocks) and DAT_TIMEOUT may assert
 *     before CMD_DONE while response reception continues with CMD_BUSY=1 (both
 *     CMD and DAT results are preserved).
 *     On CMD_TIMEOUT, DAT RX aborts cleanly without needing SW_RESET: prior
 *     pushed words remain in RX FIFO, any partial 1..3-byte word is discarded,
 *     prior DAT_* flags are preserved, and same-edge STATUS[4]/IRQ_STAT[1] agree.
 *     Software must clear FIFOs (RX_FIFO_CLR/TX_FIFO_CLR or SW_RESET) before the
 *     next data command (non-data CMD12/CMD13 may be issued directly); leaving
 *     RX FIFO full on a new read can stall sd_clk via rx_stall and pause CMD
 *     timeout until drained.
 *   - Write Response Errors: On CMD_TIMEOUT, DAT TX does not start (0 bits
 *     driven, DAT_BUSY/DAT_DONE/DAT_TIMEOUT remain 0, pre-loaded TX FIFO words
 *     remain and must be cleared before the next write). On CMD_CRC_ERR, DAT TX
 *     still starts (if TX FIFO is empty, tx_stall holds DAT_BUSY=1 until SW_RESET;
 *     software should verify error-free CMD_DONE before pushing TX data).
 *     WR_CRC_NAK aborts remaining blocks and sets DAT_DONE=1 (TX FIFO may retain
 *     remaining words). The final 8 trailing SD clocks hold CMD_BUSY=1, DAT_BUSY=0.
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_sdio #(
	parameter [15:0] DEFAULT_CLKDIV  = 16'd124,
	parameter [31:0] DEFAULT_TIMEOUT = 32'd5_000_000
) (
	input  wire        clk,
	input  wire        rst_n,

	/* AXI4-Lite 32-bit Slave */
	input  wire [15:0] s_axi_awaddr,
	input  wire [2:0]  s_axi_awprot,
	input  wire        s_axi_awvalid,
	output wire        s_axi_awready,
	input  wire [31:0] s_axi_wdata,
	input  wire [3:0]  s_axi_wstrb,
	input  wire        s_axi_wvalid,
	output wire        s_axi_wready,
	output wire [1:0]  s_axi_bresp,
	output reg         s_axi_bvalid,
	input  wire        s_axi_bready,

	input  wire [15:0] s_axi_araddr,
	input  wire [2:0]  s_axi_arprot,
	input  wire        s_axi_arvalid,
	output wire        s_axi_arready,
	output reg  [31:0] s_axi_rdata,
	output wire [1:0]  s_axi_rresp,
	output reg         s_axi_rvalid,
	input  wire        s_axi_rready,

	/* SDIO Physical Interface (tri-state split for top-level pad buffers) */
	output wire        sd_clk_o,
	input  wire        sd_cmd_i,
	(* IOB = "TRUE" *) output reg         sd_cmd_o,
	output reg         sd_cmd_oe,
	input  wire [3:0]  sd_dat_i,
	(* IOB = "TRUE" *) output reg  [3:0]  sd_dat_o,
	output reg         sd_dat_oe,

	/* Level Interrupt */
	output wire        irq_o
);
	/* -------------------------------------------------------------------- */
	/* AXI4-Lite Handshake                                                  */
	/* -------------------------------------------------------------------- */
	reg        rst_done_q;
	reg        aw_held;
	reg [15:0] aw_addr_q;
	reg        w_held;
	reg [31:0] w_data_q;
	reg [3:0]  w_strb_q;

	/* Gate ready outputs during reset so soft-reset never accepts requests */
	assign s_axi_awready = rst_done_q && !aw_held && !s_axi_bvalid;
	assign s_axi_wready  = rst_done_q && !w_held  && !s_axi_bvalid;
	assign s_axi_bresp   = 2'b00;

	wire aw_fire = s_axi_awvalid && s_axi_awready;
	wire w_fire  = s_axi_wvalid  && s_axi_wready;

	wire        wr_do   = (aw_held || aw_fire) && (w_held || w_fire) && !s_axi_bvalid;
	wire [15:0] wr_addr = aw_held ? aw_addr_q : s_axi_awaddr;
	wire [31:0] wr_data = w_held  ? w_data_q  : s_axi_wdata;
	wire [3:0]  wr_strb = w_held  ? w_strb_q  : s_axi_wstrb;

	assign s_axi_arready = rst_done_q && !s_axi_rvalid;
	assign s_axi_rresp   = 2'b00;
	wire   rd_do         = s_axi_arvalid && s_axi_arready;

	/* -------------------------------------------------------------------- */
	/* Registers                                                            */
	/* -------------------------------------------------------------------- */
	reg        clk_en_q;
	reg        bus_width4_q;
	reg        rx_sample_fall_q;
	reg [15:0] clkdiv_q;
	reg [15:0] cmd_reg_q;
	reg [31:0] arg_q;
	reg [11:0] blksize_q;
	reg [15:0] blkcnt_q;
	reg [31:0] timeout_q;
	reg [2:0]  irq_stat_q;
	reg [2:0]  irq_en_q;

	reg [31:0] resp0_q;
	reg [31:0] resp1_q;
	reg [31:0] resp2_q;
	reg [31:0] resp3_q;

	reg        cmd_done_q;
	reg        dat_done_q;
	reg        cmd_timeout_q;
	reg        cmd_crc_err_q;
	reg        dat_timeout_q;
	reg        dat_crc_err_q;
	reg        wr_crc_nak_q;
	reg        cmd_busy_drop_q;

	wire sw_reset_pulse    = wr_do && (wr_addr[7:2] == 6'd0) && wr_strb[0] && wr_data[2];
	wire tx_fifo_clr_pulse = wr_do && (wr_addr[7:2] == 6'd0) && wr_strb[0] && wr_data[3];
	wire rx_fifo_clr_pulse = wr_do && (wr_addr[7:2] == 6'd0) && wr_strb[0] && wr_data[4];
	wire init_clks_pulse   = wr_do && (wr_addr[7:2] == 6'd0) && wr_strb[0] && wr_data[5];
	wire cmd_start_pulse   = wr_do && (wr_addr[7:2] == 6'd2) && wr_strb[1] && wr_data[15];

	/* Merge partial-strobe CMD write with stored cmd_reg_q so byte-1-only START works */
	wire [11:0] cmd_wr_merged = {
		wr_strb[1] ? wr_data[11:8] : cmd_reg_q[11:8],
		wr_strb[0] ? wr_data[7:0]  : cmd_reg_q[7:0]
	};

	assign irq_o = |(irq_stat_q & irq_en_q);

	/* -------------------------------------------------------------------- */
	/* 512-byte (128 x 32-bit) TX and RX FIFOs (SDP Distributed LUTRAM)     */
	/* -------------------------------------------------------------------- */
	(* ram_style = "distributed" *)
	/* synthesis syn_ramstyle = "distributed" */
	reg [31:0] tx_fifo [0:127];
	reg [7:0]  tx_wptr;
	reg [7:0]  tx_rptr;
	wire [7:0] tx_level = tx_wptr - tx_rptr;
	wire       tx_empty = (tx_wptr == tx_rptr);
	wire       tx_full  = (tx_level == 8'd128);

	(* ram_style = "distributed" *)
	/* synthesis syn_ramstyle = "distributed" */
	reg [31:0] rx_fifo [0:127];
	reg [7:0]  rx_wptr;
	reg [7:0]  rx_rptr;
	wire [7:0] rx_level = rx_wptr - rx_rptr;
	wire       rx_empty = (rx_wptr == rx_rptr);
	wire       rx_full  = (rx_level == 8'd128);

	wire tx_fifo_push_cpu = wr_do && (wr_addr[7:2] == 6'd13) && (|wr_strb) && !tx_full;
	wire rx_fifo_pop_cpu  = rd_do && (s_axi_araddr[7:2] == 6'd13) && !rx_empty;

	/* Internal FIFO pop/push from DAT engine */
	reg         tx_fifo_pop_eng;
	reg         rx_fifo_push_eng;
	reg  [31:0] rx_fifo_wdata_eng;
	wire        tx_fifo_we        = !(sw_reset_pulse || tx_fifo_clr_pulse) && tx_fifo_push_cpu;
	wire        rx_fifo_we        = !(sw_reset_pulse || rx_fifo_clr_pulse) && rx_fifo_push_eng && !rx_full;
	wire [31:0] tx_fifo_rdata_eng = tx_fifo[tx_rptr[6:0]];
	wire [31:0] rx_fifo_rdata_cpu = rx_fifo[rx_rptr[6:0]];

	/* Synchronous RAM writes without async reset for LUTRAM inference */
	always @(posedge clk) begin
		if (tx_fifo_we)
			tx_fifo[tx_wptr[6:0]] <= wr_data;
	end

	always @(posedge clk) begin
		if (rx_fifo_we)
			rx_fifo[rx_wptr[6:0]] <= rx_fifo_wdata_eng;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			tx_wptr <= 8'd0;
			tx_rptr <= 8'd0;
			rx_wptr <= 8'd0;
			rx_rptr <= 8'd0;
		end else begin
			if (sw_reset_pulse || tx_fifo_clr_pulse) begin
				tx_wptr <= 8'd0;
				tx_rptr <= 8'd0;
			end else begin
				if (tx_fifo_push_cpu)
					tx_wptr <= tx_wptr + 8'd1;
				if (tx_fifo_pop_eng && !tx_empty)
					tx_rptr <= tx_rptr + 8'd1;
			end

			if (sw_reset_pulse || rx_fifo_clr_pulse) begin
				rx_wptr <= 8'd0;
				rx_rptr <= 8'd0;
			end else begin
				if (rx_fifo_push_eng && !rx_full)
					rx_wptr <= rx_wptr + 8'd1;
				if (rx_fifo_pop_cpu)
					rx_rptr <= rx_rptr + 8'd1;
			end
		end
	end

	/* -------------------------------------------------------------------- */
	/* SD Clock Generator (with automatic FIFO flow-control stretching)     */
	/* -------------------------------------------------------------------- */
	localparam [3:0] ST_IDLE           = 4'd0;
	localparam [3:0] ST_INIT_CLKS      = 4'd1;
	localparam [3:0] ST_CMD_TX         = 4'd2;
	localparam [3:0] ST_CMD_WAIT_RESP  = 4'd3;
	localparam [3:0] ST_CMD_RX_RESP    = 4'd4;
	localparam [3:0] ST_CMD_WAIT_BUSY  = 4'd5;
	localparam [3:0] ST_CMD_TRAIL      = 4'd6;
	localparam [3:0] ST_DAT_RX_HOLD    = 4'd7;
	localparam [3:0] ST_DAT_TX_WAIT    = 4'd8;
	localparam [3:0] ST_DAT_TX_DATA    = 4'd9;
	localparam [3:0] ST_DAT_TX_CRC     = 4'd10;
	localparam [3:0] ST_DAT_TX_RESP    = 4'd11;
	localparam [3:0] ST_DAT_TX_BUSY    = 4'd12;

	/* Parallel DAT read sub-FSM (armed at end of ST_CMD_TX for fast Nac cards) */
	localparam [2:0] DRX_IDLE          = 3'd0;
	localparam [2:0] DRX_WAIT          = 3'd1;
	localparam [2:0] DRX_DATA          = 3'd2;
	localparam [2:0] DRX_CRC           = 3'd3;
	localparam [2:0] DRX_STOP          = 3'd4;

	reg [3:0]  fsm_q;
	reg [2:0]  drx_q;
	reg        sw_rst_pend_q;
	reg        start_pend_q;
	reg        init_clks_pend_q;
	(* IOB = "TRUE" *) reg        sd_clk_q;
	reg [15:0] div_cnt_q;

	/* Flow control stall flags (hold sd_clk LOW if FIFO blocks progress) */
	reg        tx_word_valid_q;
	reg [1:0]  dat_byte_in_word_q;
	reg [2:0]  dat_step_q;
	reg [11:0] dat_byte_cnt_q;

	wire rx_stall = (drx_q == DRX_DATA) && rx_full &&
	                (dat_byte_in_word_q == 2'd3) &&
	                (bus_width4_q ? (dat_step_q == 3'd1) : (dat_step_q == 3'd7));
	wire tx_stall = ((fsm_q == ST_DAT_TX_WAIT) || (fsm_q == ST_DAT_TX_DATA)) &&
	                !tx_word_valid_q && tx_empty;

	/* Always complete an active HIGH half-period cleanly before stopping or stalling */
	wire clk_run = sd_clk_q || (clk_en_q && !sw_rst_pend_q && !rx_stall && !tx_stall);
	wire div_hit = (div_cnt_q == 16'd0);
	wire sd_rise = clk_run && div_hit && !sd_clk_q;
	wire sd_fall = clk_run && div_hit &&  sd_clk_q;
	/* Effective divider: clamp 0 -> 1 (requires CLKDIV >= 1 for 1-stage input FF).
	 * Raw clkdiv_q is not clamped on write so byte-wise AXI writes are preserved. */
	wire [15:0] clkdiv_eff = (clkdiv_q == 16'd0) ? 16'd1 : clkdiv_q;

	/* Selectable input sampling edge (CTRL[6]: 0=sd_rise default, 1=sd_fall) */
	wire sd_sample = rx_sample_fall_q ? sd_fall : sd_rise;

	/* 1-stage pad-side input FFs (HDIOLOGIC IPFF via IOB="TRUE") + 1-cycle
	 * delayed sample strobe. Requires CLKDIV >= 1 (f_sdclk <= f_periph/4)
	 * and fanout=1 from CMD/DAT input pads so Vivado packs into IPFF. */
	(* IOB = "TRUE" *) reg       sd_cmd_in_q;
	(* IOB = "TRUE" *) reg [3:0] sd_dat_in_q;
	reg                          sd_sample_d1;

	wire sd_sample_tx_exit = (fsm_q == ST_CMD_TX && bit_cnt_q >= 8'd48) ||
	                         (fsm_q == ST_DAT_TX_CRC && bit_cnt_q >= 8'd17);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			sd_cmd_in_q  <= 1'b1;
			sd_dat_in_q  <= 4'hF;
			sd_sample_d1 <= 1'b0;
		end else begin
			sd_cmd_in_q  <= sd_cmd_i;
			sd_dat_in_q  <= sd_dat_i;
			if (sw_reset_pulse || sw_rst_pend_q)
				sd_sample_d1 <= 1'b0;
			else
				sd_sample_d1 <= sd_sample && !(rx_sample_fall_q && sd_sample_tx_exit);
		end
	end

	assign sd_clk_o = sd_clk_q;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			sd_clk_q  <= 1'b0;
			div_cnt_q <= (DEFAULT_CLKDIV == 16'd0) ? 16'd1 : DEFAULT_CLKDIV;
		end else if (sw_reset_pulse && !sd_clk_q) begin
			div_cnt_q <= clkdiv_eff;
		end else if (!clk_run) begin
			div_cnt_q <= clkdiv_eff;
		end else if (div_hit) begin
			sd_clk_q  <= ~sd_clk_q;
			div_cnt_q <= clkdiv_eff;
		end else begin
			div_cnt_q <= div_cnt_q - 16'd1;
		end
	end

	/* -------------------------------------------------------------------- */
	/* Hardware CRC7 (CMD) and 4x CRC16 (DAT[3:0])                          */
	/* -------------------------------------------------------------------- */
	reg        crc7_clr;
	reg        crc7_en;
	reg        crc7_bit;
	wire [6:0] crc7_val;
	wire [6:0] crc7_next;

	mp_sdio_crc7 u_crc7 (
		.clk       (clk),
		.rst_n     (rst_n),
		.clr_i     (crc7_clr),
		.en_i      (crc7_en),
		.bit_i     (crc7_bit),
		.crc_o     (crc7_val),
		.crc_next_o(crc7_next)
	);

	reg        crc16_clr;
	reg        crc16_en;
	reg  [3:0] crc16_bits;
	wire [15:0] crc16_val [0:3];
	wire [15:0] crc16_next_unused [0:3];

	genvar g;
	generate
		for (g = 0; g < 4; g = g + 1) begin : g_crc16
			mp_sdio_crc16 u_crc16 (
				.clk       (clk),
				.rst_n     (rst_n),
				.clr_i     (crc16_clr),
				.en_i      (crc16_en),
				.bit_i     (crc16_bits[g]),
				.crc_o     (crc16_val[g]),
				.crc_next_o(crc16_next_unused[g])
			);
		end
	endgenerate

	/* -------------------------------------------------------------------- */
	/* CMD & DAT State Machine                                              */
	/* -------------------------------------------------------------------- */
	/* Latched command parameters */
	reg [5:0]  c_idx_q;
	reg [1:0]  c_resp_type_q;
	reg        c_check_crc_q;
	reg        c_check_busy_q;
	reg        c_data_en_q;
	reg        c_data_wr_q;
	reg [31:0] c_arg_q;
	reg [11:0] c_blksize_q;
	reg [15:0] c_blkrem_q;

	/* Bit/cycle counters and shift registers */
	reg [7:0]  bit_cnt_q;
	reg [31:0] to_cnt_q;
	reg [7:0]  drx_bit_cnt_q;
	reg [31:0] drx_to_cnt_q;
	reg [47:0] cmd_tx_shift_q;
	reg [126:0] resp_shift_q;
	reg        busy_seen_low_q;

	/* SD spec Table 4-15 Ncr max = 64 clocks; cap CMD response timeout at 256 clocks
	 * while allowing smaller user values and full 32-bit timeout_q for DAT/busy waits. */
	wire [31:0] cmd_to_limit = (timeout_q < 32'd256) ? timeout_q : 32'd256;

	/* Data path working registers */
	reg [31:0] tx_word_q;
	reg [7:0]  tx_byte_q;
	reg [23:0] rx_word_q;
	reg [6:0]  rx_byte_q;
	reg [15:0] crc16_rx_shift [0:3];
	reg [15:0] crc16_tx_shift [0:3];
	reg [2:0]  wr_resp_shift_q;
	reg        wr_resp_started_q;
	reg        dat_tx_start_sent_q;

	/* Synchronized busy status for STATUS[2] (after input FF to keep pad fanout=1) */
	wire card_busy_now = !sd_dat_in_q[0];

	/* Engine idle & parallel DAT RX completion/abort helpers */
	wire eng_idle          = (fsm_q == ST_IDLE) && (drx_q == DRX_IDLE) && !rx_fifo_push_eng;
	wire cmd_timeout_abort = (fsm_q == ST_CMD_WAIT_RESP) && sd_sample_d1 && sd_cmd_in_q && (to_cnt_q >= cmd_to_limit);
	wire drx_start_hit     = bus_width4_q ? (sd_dat_in_q == 4'h0) : (sd_dat_in_q[0] == 1'b0);
	wire drx_finishing_ok  = (drx_q == DRX_STOP) && sd_sample_d1 && (c_blkrem_q <= 16'd1);
	wire drx_finishing_to  = (drx_q == DRX_WAIT) && sd_sample_d1 && !drx_start_hit && (drx_to_cnt_q >= timeout_q);
	wire drx_done_now      = (drx_q == DRX_IDLE) || drx_finishing_ok || drx_finishing_to;

	/* Combinational CRC control pulses */
	always @(*) begin
		crc7_clr   = 1'b0;
		crc7_en    = 1'b0;
		crc7_bit   = 1'b0;
		crc16_clr  = 1'b0;
		crc16_en   = 1'b0;
		crc16_bits = 4'b0000;

		if (sw_reset_pulse || sw_rst_pend_q || (eng_idle && cmd_start_pulse)) begin
			crc7_clr  = 1'b1;
			crc16_clr = 1'b1;
		end else begin
			/* CMD TX: feed bits 0..39 into CRC7 as they are shifted out */
			if (fsm_q == ST_CMD_TX && sd_fall && bit_cnt_q < 8'd40) begin
				crc7_en  = 1'b1;
				crc7_bit = cmd_tx_shift_q[47];
			end
			/* CMD RX: clear before start bit, feed response bits into CRC7 */
			if (fsm_q == ST_CMD_WAIT_RESP && sd_sample_d1 && !sd_cmd_in_q) begin
				if (c_resp_type_q == 2'd1) begin
					/* 48-bit response: start bit (0) is bit 0 of CRC7 */
					crc7_en  = 1'b1;
					crc7_bit = 1'b0;
				end else begin
					/* 136-bit R2: CRC7 covers ONLY bits [127:8] (indices 8..127) */
					crc7_clr = 1'b1;
				end
			end else if (fsm_q == ST_CMD_WAIT_RESP && !sd_sample_d1) begin
				crc7_clr = 1'b1;
			end else if (fsm_q == ST_CMD_RX_RESP && sd_sample_d1) begin
				if (c_resp_type_q == 2'd1 && bit_cnt_q < 8'd40) begin
					crc7_en  = 1'b1;
					crc7_bit = sd_cmd_in_q;
				end else if (c_resp_type_q == 2'd2 && bit_cnt_q >= 8'd8 && bit_cnt_q < 8'd128) begin
					crc7_en  = 1'b1;
					crc7_bit = sd_cmd_in_q;
				end
			end

			/* DAT RX CRC16 (parallel sub-FSM) */
			if (drx_q == DRX_WAIT) begin
				crc16_clr = 1'b1;
			end else if (drx_q == DRX_DATA && sd_sample_d1 && !cmd_timeout_abort) begin
				crc16_en   = 1'b1;
				crc16_bits = bus_width4_q ? sd_dat_in_q : {3'b000, sd_dat_in_q[0]};
			end

			/* DAT TX CRC16 */
			if (fsm_q == ST_DAT_TX_WAIT) begin
				crc16_clr = 1'b1;
			end else if (fsm_q == ST_DAT_TX_DATA && sd_fall) begin
				crc16_en = 1'b1;
				if (bus_width4_q) begin
					crc16_bits = (dat_step_q == 3'd0) ? tx_byte_q[7:4] : tx_byte_q[3:0];
				end else begin
					crc16_bits = {3'b000, tx_byte_q[7]};
				end
			end
		end
	end

	/* Next-byte helpers for DAT RX */
	wire [7:0] rx_byte_next = bus_width4_q
		? {rx_byte_q[3:0], sd_dat_in_q}
		: {rx_byte_q[6:0], sd_dat_in_q[0]};
	wire rx_byte_done = bus_width4_q ? (dat_step_q == 3'd1) : (dat_step_q == 3'd7);

	/* Next-byte selector from tx_word_q (little-endian) */
	function [7:0] sel_word_byte;
		input [31:0] w;
		input [1:0]  bidx;
		begin
			case (bidx)
				2'd0: sel_word_byte = w[7:0];
				2'd1: sel_word_byte = w[15:8];
				2'd2: sel_word_byte = w[23:16];
				2'd3: sel_word_byte = w[31:24];
			endcase
		end
	endfunction

	/* Event pulses to update IRQ_STAT cleanly */
	reg ev_cmd_done;
	reg ev_dat_done;
	reg ev_err;

	/* Sanitize reserved RESP_TYPE=2'd3 to 48-bit response (2'd1) */
	wire [1:0] wr_resp_type = (cmd_wr_merged[7:6] == 2'd3) ? 2'd1 : cmd_wr_merged[7:6];
	wire       cmd_busy_w   = sw_rst_pend_q || start_pend_q ||
	                          (fsm_q == ST_CMD_TX) || (fsm_q == ST_CMD_WAIT_RESP) ||
	                          (fsm_q == ST_CMD_RX_RESP) || (fsm_q == ST_CMD_WAIT_BUSY) ||
	                          (fsm_q == ST_CMD_TRAIL);
	wire       dat_busy_w   = (drx_q != DRX_IDLE) || rx_fifo_push_eng ||
	                          (fsm_q >= ST_DAT_TX_WAIT);
	wire       init_busy_w  = init_clks_pend_q || (fsm_q == ST_INIT_CLKS);

	/* Main sequential state machine */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			fsm_q               <= ST_IDLE;
			drx_q               <= DRX_IDLE;
			sw_rst_pend_q       <= 1'b0;
			start_pend_q        <= 1'b0;
			init_clks_pend_q    <= 1'b0;
			sd_cmd_o            <= 1'b1;
			sd_cmd_oe           <= 1'b0;
			sd_dat_o            <= 4'hF;
			sd_dat_oe           <= 1'b0;
			c_idx_q             <= 6'd0;
			c_resp_type_q       <= 2'd0;
			c_check_crc_q       <= 1'b0;
			c_check_busy_q      <= 1'b0;
			c_data_en_q         <= 1'b0;
			c_data_wr_q         <= 1'b0;
			c_arg_q             <= 32'd0;
			c_blksize_q         <= 12'd512;
			c_blkrem_q          <= 16'd0;
			bit_cnt_q           <= 8'd0;
			to_cnt_q            <= 32'd0;
			drx_bit_cnt_q       <= 8'd0;
			drx_to_cnt_q        <= 32'd0;
			cmd_tx_shift_q      <= 48'hFFFF_FFFF_FFFF;
			resp_shift_q        <= 127'd0;
			resp0_q             <= 32'd0;
			resp1_q             <= 32'd0;
			resp2_q             <= 32'd0;
			resp3_q             <= 32'd0;
			busy_seen_low_q     <= 1'b0;
			cmd_done_q          <= 1'b0;
			dat_done_q          <= 1'b0;
			cmd_timeout_q       <= 1'b0;
			cmd_crc_err_q       <= 1'b0;
			dat_timeout_q       <= 1'b0;
			dat_crc_err_q       <= 1'b0;
			wr_crc_nak_q        <= 1'b0;
			cmd_busy_drop_q     <= 1'b0;
			tx_fifo_pop_eng     <= 1'b0;
			rx_fifo_push_eng    <= 1'b0;
			rx_fifo_wdata_eng   <= 32'd0;
			tx_word_valid_q     <= 1'b0;
			tx_word_q           <= 32'd0;
			tx_byte_q           <= 8'd0;
			rx_word_q           <= 24'd0;
			rx_byte_q           <= 7'd0;
			dat_byte_in_word_q  <= 2'd0;
			dat_step_q          <= 3'd0;
			dat_byte_cnt_q      <= 12'd0;
			crc16_rx_shift[0]   <= 16'd0;
			crc16_rx_shift[1]   <= 16'd0;
			crc16_rx_shift[2]   <= 16'd0;
			crc16_rx_shift[3]   <= 16'd0;
			crc16_tx_shift[0]   <= 16'd0;
			crc16_tx_shift[1]   <= 16'd0;
			crc16_tx_shift[2]   <= 16'd0;
			crc16_tx_shift[3]   <= 16'd0;
			wr_resp_shift_q     <= 3'd0;
			wr_resp_started_q   <= 1'b0;
			dat_tx_start_sent_q <= 1'b0;
			ev_cmd_done         <= 1'b0;
			ev_dat_done         <= 1'b0;
			ev_err              <= 1'b0;
		end else if (sw_reset_pulse) begin
			fsm_q               <= ST_IDLE;
			drx_q               <= DRX_IDLE;
			sw_rst_pend_q       <= sd_clk_q && !sd_fall;
			start_pend_q        <= 1'b0;
			init_clks_pend_q    <= 1'b0;
			sd_cmd_o            <= 1'b1;
			sd_cmd_oe           <= 1'b0;
			sd_dat_o            <= 4'hF;
			sd_dat_oe           <= 1'b0;
			cmd_done_q          <= 1'b0;
			dat_done_q          <= 1'b0;
			cmd_timeout_q       <= 1'b0;
			cmd_crc_err_q       <= 1'b0;
			dat_timeout_q       <= 1'b0;
			dat_crc_err_q       <= 1'b0;
			wr_crc_nak_q        <= 1'b0;
			cmd_busy_drop_q     <= 1'b0;
			tx_fifo_pop_eng     <= 1'b0;
			rx_fifo_push_eng    <= 1'b0;
			tx_word_valid_q     <= 1'b0;
			ev_cmd_done         <= 1'b0;
			ev_dat_done         <= 1'b0;
			ev_err              <= 1'b0;
		end else if (sw_rst_pend_q) begin
			/* Waiting for active sd_clk HIGH half-period to finish cleanly */
			tx_fifo_pop_eng  <= 1'b0;
			rx_fifo_push_eng <= 1'b0;
			ev_cmd_done      <= 1'b0;
			ev_dat_done      <= 1'b0;
			ev_err           <= 1'b0;
			sd_cmd_o         <= 1'b1;
			sd_cmd_oe        <= 1'b0;
			sd_dat_o         <= 4'hF;
			sd_dat_oe        <= 1'b0;

			if (sd_fall) begin
				sw_rst_pend_q <= 1'b0;
				if (init_clks_pend_q) begin
					init_clks_pend_q <= 1'b0;
					bit_cnt_q        <= 8'd80;
					fsm_q            <= ST_INIT_CLKS;
					if (cmd_start_pulse)
						cmd_busy_drop_q <= 1'b1;
				end else if (start_pend_q) begin
					start_pend_q <= 1'b0;
					bit_cnt_q    <= 8'd0;
					fsm_q        <= ST_CMD_TX;
					if (cmd_start_pulse)
						cmd_busy_drop_q <= 1'b1;
				end else if (init_clks_pulse) begin
					bit_cnt_q <= 8'd80;
					fsm_q     <= ST_INIT_CLKS;
				end else if (cmd_start_pulse) begin
					c_idx_q         <= cmd_wr_merged[5:0];
					c_resp_type_q   <= wr_resp_type;
					c_check_crc_q   <= cmd_wr_merged[8];
					c_check_busy_q  <= cmd_wr_merged[9];
					c_data_en_q     <= cmd_wr_merged[10];
					c_data_wr_q     <= cmd_wr_merged[11];
					c_arg_q         <= arg_q;
					c_blksize_q     <= (blksize_q == 12'd0) ? 12'd512 : blksize_q;
					c_blkrem_q      <= (blkcnt_q  == 16'd0) ? 16'd1   : blkcnt_q;
					cmd_done_q      <= 1'b0;
					dat_done_q      <= 1'b0;
					cmd_timeout_q   <= 1'b0;
					cmd_crc_err_q   <= 1'b0;
					dat_timeout_q   <= 1'b0;
					dat_crc_err_q   <= 1'b0;
					wr_crc_nak_q    <= 1'b0;
					cmd_busy_drop_q <= 1'b0;
					cmd_tx_shift_q  <= {1'b0, 1'b1, cmd_wr_merged[5:0], arg_q, 8'hFF};
					bit_cnt_q       <= 8'd0;
					fsm_q           <= ST_CMD_TX;
				end
			end else begin
				if (init_clks_pulse && !init_clks_pend_q && !start_pend_q) begin
					init_clks_pend_q <= 1'b1;
				end else if (cmd_start_pulse) begin
					if (!start_pend_q && !init_clks_pend_q) begin
						/* Queue START and latch ARG/BLKSIZE/BLKCNT at write time; no CMD_BUSY_DROP */
						start_pend_q    <= 1'b1;
						c_idx_q         <= cmd_wr_merged[5:0];
						c_resp_type_q   <= wr_resp_type;
						c_check_crc_q   <= cmd_wr_merged[8];
						c_check_busy_q  <= cmd_wr_merged[9];
						c_data_en_q     <= cmd_wr_merged[10];
						c_data_wr_q     <= cmd_wr_merged[11];
						c_arg_q         <= arg_q;
						c_blksize_q     <= (blksize_q == 12'd0) ? 12'd512 : blksize_q;
						c_blkrem_q      <= (blkcnt_q  == 16'd0) ? 16'd1   : blkcnt_q;
						cmd_done_q      <= 1'b0;
						dat_done_q      <= 1'b0;
						cmd_timeout_q   <= 1'b0;
						cmd_crc_err_q   <= 1'b0;
						dat_timeout_q   <= 1'b0;
						dat_crc_err_q   <= 1'b0;
						wr_crc_nak_q    <= 1'b0;
						cmd_busy_drop_q <= 1'b0;
						cmd_tx_shift_q  <= {1'b0, 1'b1, cmd_wr_merged[5:0], arg_q, 8'hFF};
					end else begin
						cmd_busy_drop_q <= 1'b1;
					end
				end
			end
		end else begin
			/* Single-cycle defaults */
			tx_fifo_pop_eng  <= 1'b0;
			rx_fifo_push_eng <= 1'b0;
			ev_cmd_done      <= 1'b0;
			ev_dat_done      <= 1'b0;
			ev_err           <= 1'b0;

			/* Record if software writes CMD.START while controller is busy */
			if (cmd_start_pulse && !eng_idle)
				cmd_busy_drop_q <= 1'b1;

			/* Pre-fetch TX word from TX FIFO whenever needed and available */
			if ((fsm_q == ST_DAT_TX_WAIT || fsm_q == ST_DAT_TX_DATA) &&
			    !tx_word_valid_q && !tx_empty && !tx_fifo_pop_eng) begin
				tx_word_q       <= tx_fifo_rdata_eng;
				tx_byte_q       <= tx_fifo_rdata_eng[7:0];
				tx_word_valid_q <= 1'b1;
				tx_fifo_pop_eng <= 1'b1;
			end

			/* -------------------------------------------------------- */
			/* Parallel DAT Read Sub-FSM (1-bit and 4-bit)              */
			/* -------------------------------------------------------- */
			if (cmd_timeout_abort) begin
				/* Abort DAT RX cleanly on CMD timeout; suppress any same-edge push */
				drx_q <= DRX_IDLE;
			end else begin
				case (drx_q)
					DRX_IDLE: ;

					DRX_WAIT: begin
						if (sd_sample_d1) begin
							if (drx_start_hit) begin
								dat_byte_cnt_q     <= 12'd0;
								dat_byte_in_word_q <= 2'd0;
								dat_step_q         <= 3'd0;
								rx_byte_q          <= 7'd0;
								rx_word_q          <= 24'd0;
								drx_q              <= DRX_DATA;
							end else if (drx_to_cnt_q >= timeout_q) begin
								dat_timeout_q <= 1'b1;
								dat_done_q    <= 1'b1;
								ev_dat_done   <= 1'b1;
								ev_err        <= 1'b1;
								drx_q         <= DRX_IDLE;
							end else begin
								drx_to_cnt_q <= drx_to_cnt_q + 32'd1;
							end
						end
					end

					DRX_DATA: begin
						if (sd_sample_d1) begin
							rx_byte_q <= rx_byte_next[6:0];
							if (rx_byte_done) begin
								dat_step_q <= 3'd0;
								case (dat_byte_in_word_q)
									2'd0: rx_word_q[7:0]   <= rx_byte_next;
									2'd1: rx_word_q[15:8]  <= rx_byte_next;
									2'd2: rx_word_q[23:16] <= rx_byte_next;
									2'd3: begin
										rx_fifo_wdata_eng <= {rx_byte_next, rx_word_q[23:0]};
										rx_fifo_push_eng  <= 1'b1;
									end
								endcase
								dat_byte_in_word_q <= dat_byte_in_word_q + 2'd1;
								if (dat_byte_cnt_q + 12'd1 >= c_blksize_q) begin
									/* If block size not multiple of 4, push partial word */
									if (dat_byte_in_word_q != 2'd3) begin
										case (dat_byte_in_word_q)
											2'd0: rx_fifo_wdata_eng <= {24'd0, rx_byte_next};
											2'd1: rx_fifo_wdata_eng <= {16'd0, rx_byte_next, rx_word_q[7:0]};
											default: rx_fifo_wdata_eng <= {8'd0, rx_byte_next, rx_word_q[15:0]};
										endcase
										rx_fifo_push_eng <= 1'b1;
									end
									drx_bit_cnt_q <= 8'd0;
									drx_q         <= DRX_CRC;
								end else begin
									dat_byte_cnt_q <= dat_byte_cnt_q + 12'd1;
								end
							end else begin
								dat_step_q <= dat_step_q + 3'd1;
							end
						end
					end

					DRX_CRC: begin
						if (sd_sample_d1) begin
							crc16_rx_shift[0] <= {crc16_rx_shift[0][14:0], sd_dat_in_q[0]};
							crc16_rx_shift[1] <= {crc16_rx_shift[1][14:0], sd_dat_in_q[1]};
							crc16_rx_shift[2] <= {crc16_rx_shift[2][14:0], sd_dat_in_q[2]};
							crc16_rx_shift[3] <= {crc16_rx_shift[3][14:0], sd_dat_in_q[3]};
							if (drx_bit_cnt_q == 8'd15) begin
								drx_q <= DRX_STOP;
							end else begin
								drx_bit_cnt_q <= drx_bit_cnt_q + 8'd1;
							end
						end
					end

					DRX_STOP: begin
						if (sd_sample_d1) begin
							if (bus_width4_q) begin
								if ((crc16_rx_shift[0] != crc16_val[0]) ||
								    (crc16_rx_shift[1] != crc16_val[1]) ||
								    (crc16_rx_shift[2] != crc16_val[2]) ||
								    (crc16_rx_shift[3] != crc16_val[3]) ||
								    (sd_dat_in_q != 4'hF)) begin
									dat_crc_err_q <= 1'b1;
									ev_err        <= 1'b1;
								end
							end else begin
								if ((crc16_rx_shift[0] != crc16_val[0]) || !sd_dat_in_q[0]) begin
									dat_crc_err_q <= 1'b1;
									ev_err        <= 1'b1;
								end
							end

							if (c_blkrem_q <= 16'd1) begin
								dat_done_q  <= 1'b1;
								ev_dat_done <= 1'b1;
								drx_q       <= DRX_IDLE;
							end else begin
								c_blkrem_q   <= c_blkrem_q - 16'd1;
								drx_to_cnt_q <= 32'd0;
								drx_q        <= DRX_WAIT;
							end
						end
					end

					default: drx_q <= DRX_IDLE;
				endcase
			end

			case (fsm_q)
				ST_IDLE: begin
					sd_cmd_oe <= 1'b0;
					sd_cmd_o  <= 1'b1;
					sd_dat_oe <= 1'b0;
					sd_dat_o  <= 4'hF;
					if (eng_idle) begin
						if (init_clks_pulse) begin
							bit_cnt_q <= 8'd80;
							fsm_q     <= ST_INIT_CLKS;
						end else if (cmd_start_pulse) begin
							c_idx_q         <= cmd_wr_merged[5:0];
							c_resp_type_q   <= wr_resp_type;
							c_check_crc_q   <= cmd_wr_merged[8];
							c_check_busy_q  <= cmd_wr_merged[9];
							c_data_en_q     <= cmd_wr_merged[10];
							c_data_wr_q     <= cmd_wr_merged[11];
							c_arg_q         <= arg_q;
							c_blksize_q     <= (blksize_q == 12'd0) ? 12'd512 : blksize_q;
							c_blkrem_q      <= (blkcnt_q  == 16'd0) ? 16'd1   : blkcnt_q;
							cmd_done_q      <= 1'b0;
							dat_done_q      <= 1'b0;
							cmd_timeout_q   <= 1'b0;
							cmd_crc_err_q   <= 1'b0;
							dat_timeout_q   <= 1'b0;
							dat_crc_err_q   <= 1'b0;
							wr_crc_nak_q    <= 1'b0;
							cmd_busy_drop_q <= 1'b0;
							cmd_tx_shift_q  <= {1'b0, 1'b1, cmd_wr_merged[5:0], arg_q, 8'hFF};
							bit_cnt_q       <= 8'd0;
							fsm_q           <= ST_CMD_TX;
						end
					end
				end

				ST_INIT_CLKS: begin
					if (sd_fall) begin
						if (bit_cnt_q <= 8'd1) begin
							fsm_q <= ST_IDLE;
						end else begin
							bit_cnt_q <= bit_cnt_q - 8'd1;
						end
					end
				end

				ST_CMD_TX: begin
					if (sd_fall) begin
						if (bit_cnt_q < 8'd48) begin
							sd_cmd_oe <= 1'b1;
							if (bit_cnt_q < 8'd40) begin
								sd_cmd_o       <= cmd_tx_shift_q[47];
								cmd_tx_shift_q <= {cmd_tx_shift_q[46:0], 1'b1};
								if (bit_cnt_q == 8'd39) begin
									/* Load freshly computed CRC7 + stop bit 1 */
									cmd_tx_shift_q[47:40] <= {crc7_next, 1'b1};
								end
							end else begin
								sd_cmd_o       <= cmd_tx_shift_q[47];
								cmd_tx_shift_q <= {cmd_tx_shift_q[46:0], 1'b1};
							end
							bit_cnt_q <= bit_cnt_q + 8'd1;
						end else begin
							/* Finished all 48 bits; release CMD line */
							sd_cmd_oe <= 1'b0;
							sd_cmd_o  <= 1'b1;

							/* Arm parallel DAT RX immediately at end of CMD TX for fast Nac cards */
							if (c_data_en_q && !c_data_wr_q) begin
								drx_to_cnt_q       <= 32'd0;
								drx_bit_cnt_q      <= 8'd0;
								dat_byte_cnt_q     <= 12'd0;
								dat_byte_in_word_q <= 2'd0;
								dat_step_q         <= 3'd0;
								rx_word_q          <= 24'd0;
								rx_byte_q          <= 7'd0;
								drx_q              <= DRX_WAIT;
							end

							if (c_resp_type_q == 2'd0) begin
								cmd_done_q  <= 1'b1;
								ev_cmd_done <= 1'b1;
								if (c_data_en_q && !c_data_wr_q) begin
									fsm_q <= ST_DAT_RX_HOLD;
								end else if (c_data_en_q && c_data_wr_q) begin
									bit_cnt_q           <= 8'd2;
									dat_byte_cnt_q      <= 12'd0;
									dat_byte_in_word_q  <= 2'd0;
									dat_step_q          <= 3'd0;
									tx_word_valid_q     <= 1'b0;
									dat_tx_start_sent_q <= 1'b0;
									fsm_q               <= ST_DAT_TX_WAIT;
								end else begin
									bit_cnt_q <= 8'd8;
									fsm_q     <= ST_CMD_TRAIL;
								end
							end else begin
								to_cnt_q     <= 32'd0;
								resp_shift_q <= 127'd0;
								fsm_q        <= ST_CMD_WAIT_RESP;
							end
						end
					end
				end

				ST_CMD_WAIT_RESP: begin
					if (sd_sample_d1) begin
						if (!sd_cmd_in_q) begin
							/* Detected response start bit (0) */
							resp_shift_q <= 127'd0;
							bit_cnt_q    <= 8'd1;
							fsm_q        <= ST_CMD_RX_RESP;
						end else if (to_cnt_q >= cmd_to_limit) begin
							cmd_timeout_q <= 1'b1;
							cmd_done_q    <= 1'b1;
							ev_cmd_done   <= 1'b1;
							ev_err        <= 1'b1;
							fsm_q         <= ST_IDLE;
						end else begin
							to_cnt_q <= to_cnt_q + 32'd1;
						end
					end
				end

				ST_CMD_RX_RESP: begin
					if (sd_sample_d1) begin
						resp_shift_q <= {resp_shift_q[125:0], sd_cmd_in_q};
						if ((c_resp_type_q == 2'd1 && bit_cnt_q == 8'd47) ||
						    (c_resp_type_q == 2'd2 && bit_cnt_q == 8'd135)) begin
							/* Last bit (stop bit) captured in sd_cmd_in_q */
							if (c_resp_type_q == 2'd1) begin
								/* 48-bit response: resp_shift_q[38:7] = payload[31:0], [6:0] = crc7 */
								resp0_q <= resp_shift_q[38:7];
								if (c_check_crc_q && (resp_shift_q[6:0] != crc7_val || !sd_cmd_in_q)) begin
									cmd_crc_err_q <= 1'b1;
									ev_err        <= 1'b1;
								end
							end else begin
								/* 136-bit R2 response: [126:0], stop=sd_cmd_in_q */
								resp3_q <= resp_shift_q[126:95];
								resp2_q <= resp_shift_q[94:63];
								resp1_q <= resp_shift_q[62:31];
								resp0_q <= {resp_shift_q[30:0], sd_cmd_in_q};
								if (c_check_crc_q && (resp_shift_q[6:0] != crc7_val || !sd_cmd_in_q)) begin
									cmd_crc_err_q <= 1'b1;
									ev_err        <= 1'b1;
								end
							end

							cmd_done_q  <= 1'b1;
							ev_cmd_done <= 1'b1;

							if (c_data_en_q) begin
								if (!c_data_wr_q) begin
									/* Parallel DAT RX is already armed; hold until it completes */
									if (!drx_done_now) begin
										fsm_q <= ST_DAT_RX_HOLD;
									end else if (drx_finishing_to || dat_timeout_q) begin
										fsm_q <= ST_IDLE;
									end else begin
										bit_cnt_q <= 8'd8;
										fsm_q     <= ST_CMD_TRAIL;
									end
								end else begin
									/* Write: wait 2 Nwr SD clocks before driving start bit */
									bit_cnt_q           <= 8'd2;
									dat_byte_cnt_q      <= 12'd0;
									dat_byte_in_word_q  <= 2'd0;
									dat_step_q          <= 3'd0;
									tx_word_valid_q     <= 1'b0;
									dat_tx_start_sent_q <= 1'b0;
									fsm_q               <= ST_DAT_TX_WAIT;
								end
							end else if (c_check_busy_q) begin
								to_cnt_q        <= 32'd0;
								busy_seen_low_q <= 1'b0;
								fsm_q           <= ST_CMD_WAIT_BUSY;
							end else begin
								bit_cnt_q <= 8'd8;
								fsm_q     <= ST_CMD_TRAIL;
							end
						end else begin
							bit_cnt_q <= bit_cnt_q + 8'd1;
						end
					end
				end

				ST_CMD_WAIT_BUSY: begin
					if (sd_sample_d1) begin
						if (!sd_dat_in_q[0]) begin
							busy_seen_low_q <= 1'b1;
							if (to_cnt_q >= timeout_q) begin
								dat_timeout_q <= 1'b1;
								ev_err        <= 1'b1;
								fsm_q         <= ST_IDLE;
							end else begin
								to_cnt_q <= to_cnt_q + 32'd1;
							end
						end else if (busy_seen_low_q || to_cnt_q >= 32'd2) begin
							bit_cnt_q <= 8'd8;
							fsm_q     <= ST_CMD_TRAIL;
						end else begin
							to_cnt_q <= to_cnt_q + 32'd1;
						end
					end
				end

				ST_CMD_TRAIL: begin
					if (sd_fall) begin
						if (bit_cnt_q <= 8'd1) begin
							fsm_q <= ST_IDLE;
						end else begin
							bit_cnt_q <= bit_cnt_q - 8'd1;
						end
					end
				end

				ST_DAT_RX_HOLD: begin
					if (drx_finishing_ok) begin
						bit_cnt_q <= 8'd8;
						fsm_q     <= ST_CMD_TRAIL;
					end else if (drx_finishing_to || (drx_q == DRX_IDLE)) begin
						fsm_q <= ST_IDLE;
					end
				end

				/* -------------------------------------------------------- */
				/* DAT Write Path (1-bit and 4-bit)                         */
				/* -------------------------------------------------------- */
				ST_DAT_TX_WAIT: begin
					sd_dat_oe <= 1'b0;
					sd_dat_o  <= 4'hF;
					if (sd_fall && tx_word_valid_q) begin
						if (bit_cnt_q <= 8'd1) begin
							/* Drive start bit (0) on active DAT lines */
							sd_dat_oe           <= 1'b1;
							sd_dat_o            <= bus_width4_q ? 4'h0 : 4'b1110;
							dat_tx_start_sent_q <= 1'b0;
							dat_byte_cnt_q      <= 12'd0;
							dat_byte_in_word_q  <= 2'd0;
							dat_step_q          <= 3'd0;
							fsm_q               <= ST_DAT_TX_DATA;
						end else begin
							bit_cnt_q <= bit_cnt_q - 8'd1;
						end
					end
				end

				ST_DAT_TX_DATA: begin
					if (sd_fall) begin
						if (!dat_tx_start_sent_q) begin
							/* Start bit was on bus for 1 SD clock; now drive first data nibble/bit */
							dat_tx_start_sent_q <= 1'b1;
							sd_dat_oe           <= 1'b1;
							if (bus_width4_q) begin
								sd_dat_o   <= tx_byte_q[7:4];
								dat_step_q <= 3'd1;
							end else begin
								sd_dat_o   <= {3'b111, tx_byte_q[7]};
								tx_byte_q  <= {tx_byte_q[6:0], 1'b0};
								dat_step_q <= 3'd1;
							end
						end else begin
							/* Note: crc16_en was asserted for the nibble/bit being driven NOW */
							if (bus_width4_q) begin
								if (dat_step_q == 3'd1) begin
									/* Drive low nibble */
									sd_dat_o <= tx_byte_q[3:0];
									if (dat_byte_cnt_q + 12'd1 >= c_blksize_q) begin
										/* Done with payload bytes after this nibble */
										bit_cnt_q <= 8'd0;
										fsm_q     <= ST_DAT_TX_CRC;
									end else begin
										dat_byte_cnt_q <= dat_byte_cnt_q + 12'd1;
										dat_step_q     <= 3'd0;
										if (dat_byte_in_word_q == 2'd3) begin
											dat_byte_in_word_q <= 2'd0;
											tx_word_valid_q    <= 1'b0;
										end else begin
											dat_byte_in_word_q <= dat_byte_in_word_q + 2'd1;
											tx_byte_q          <= sel_word_byte(tx_word_q, dat_byte_in_word_q + 2'd1);
										end
									end
								end else begin
									/* Drive high nibble of next byte */
									sd_dat_o   <= tx_byte_q[7:4];
									dat_step_q <= 3'd1;
								end
							end else begin
								/* 1-bit mode */
								sd_dat_o  <= {3'b111, tx_byte_q[7]};
								tx_byte_q <= {tx_byte_q[6:0], 1'b0};
								if (dat_step_q == 3'd7) begin
									if (dat_byte_cnt_q + 12'd1 >= c_blksize_q) begin
										bit_cnt_q <= 8'd0;
										fsm_q     <= ST_DAT_TX_CRC;
									end else begin
										dat_byte_cnt_q <= dat_byte_cnt_q + 12'd1;
										dat_step_q     <= 3'd0;
										if (dat_byte_in_word_q == 2'd3) begin
											dat_byte_in_word_q <= 2'd0;
											tx_word_valid_q    <= 1'b0;
										end else begin
											dat_byte_in_word_q <= dat_byte_in_word_q + 2'd1;
											tx_byte_q          <= sel_word_byte(tx_word_q, dat_byte_in_word_q + 2'd1);
										end
									end
								end else begin
									dat_step_q <= dat_step_q + 3'd1;
								end
							end
						end
					end
				end

				ST_DAT_TX_CRC: begin
					if (sd_fall) begin
						if (bit_cnt_q == 8'd0) begin
							/* Snapshot finished CRC16 values and drive MSB immediately */
							sd_dat_o <= bus_width4_q
								? {crc16_val[3][15], crc16_val[2][15], crc16_val[1][15], crc16_val[0][15]}
								: {3'b111, crc16_val[0][15]};
							crc16_tx_shift[0] <= {crc16_val[0][14:0], 1'b1};
							crc16_tx_shift[1] <= {crc16_val[1][14:0], 1'b1};
							crc16_tx_shift[2] <= {crc16_val[2][14:0], 1'b1};
							crc16_tx_shift[3] <= {crc16_val[3][14:0], 1'b1};
							bit_cnt_q         <= 8'd1;
						end else if (bit_cnt_q < 8'd16) begin
							sd_dat_o <= bus_width4_q
								? {crc16_tx_shift[3][15], crc16_tx_shift[2][15], crc16_tx_shift[1][15], crc16_tx_shift[0][15]}
								: {3'b111, crc16_tx_shift[0][15]};
							crc16_tx_shift[0] <= {crc16_tx_shift[0][14:0], 1'b1};
							crc16_tx_shift[1] <= {crc16_tx_shift[1][14:0], 1'b1};
							crc16_tx_shift[2] <= {crc16_tx_shift[2][14:0], 1'b1};
							crc16_tx_shift[3] <= {crc16_tx_shift[3][14:0], 1'b1};
							bit_cnt_q         <= bit_cnt_q + 8'd1;
						end else if (bit_cnt_q == 8'd16) begin
							/* Drive end bit = 1 */
							sd_dat_o  <= 4'hF;
							bit_cnt_q <= 8'd17;
						end else begin
							/* Release DAT lines and wait for CRC status token on DAT0 */
							sd_dat_oe         <= 1'b0;
							sd_dat_o          <= 4'hF;
							wr_resp_started_q <= 1'b0;
							wr_resp_shift_q   <= 3'd0;
							bit_cnt_q         <= 8'd0;
							to_cnt_q          <= 32'd0;
							fsm_q             <= ST_DAT_TX_RESP;
						end
					end
				end

				ST_DAT_TX_RESP: begin
					if (sd_sample_d1) begin
						if (!wr_resp_started_q) begin
							if (!sd_dat_in_q[0]) begin
								wr_resp_started_q <= 1'b1;
								wr_resp_shift_q   <= 3'd0;
								bit_cnt_q         <= 8'd1;
							end else if (to_cnt_q >= timeout_q) begin
								dat_timeout_q <= 1'b1;
								dat_done_q    <= 1'b1;
								ev_dat_done   <= 1'b1;
								ev_err        <= 1'b1;
								fsm_q         <= ST_IDLE;
							end else begin
								to_cnt_q <= to_cnt_q + 32'd1;
							end
						end else begin
							wr_resp_shift_q <= {wr_resp_shift_q[1:0], sd_dat_in_q[0]};
							if (bit_cnt_q == 8'd4) begin
								/* Token bits: {start=0, status[2:0], end=1}; 3'b010 = CRC OK */
								if (wr_resp_shift_q[2:0] != 3'b010 || !sd_dat_in_q[0]) begin
									wr_crc_nak_q <= 1'b1;
									ev_err       <= 1'b1;
								end
								to_cnt_q        <= 32'd0;
								busy_seen_low_q <= 1'b0;
								fsm_q           <= ST_DAT_TX_BUSY;
							end else begin
								bit_cnt_q <= bit_cnt_q + 8'd1;
							end
						end
					end
				end

				ST_DAT_TX_BUSY: begin
					if (sd_sample_d1) begin
						if (!sd_dat_in_q[0]) begin
							busy_seen_low_q <= 1'b1;
							if (to_cnt_q >= timeout_q) begin
								dat_timeout_q <= 1'b1;
								dat_done_q    <= 1'b1;
								ev_dat_done   <= 1'b1;
								ev_err        <= 1'b1;
								fsm_q         <= ST_IDLE;
							end else begin
								to_cnt_q <= to_cnt_q + 32'd1;
							end
						end else if (busy_seen_low_q || to_cnt_q >= 32'd2) begin
							/* Abort remaining blocks immediately if card NAKed CRC */
							if (c_blkrem_q <= 16'd1 || wr_crc_nak_q) begin
								dat_done_q  <= 1'b1;
								ev_dat_done <= 1'b1;
								bit_cnt_q   <= 8'd8;
								fsm_q       <= ST_CMD_TRAIL;
							end else begin
								c_blkrem_q          <= c_blkrem_q - 16'd1;
								bit_cnt_q           <= 8'd2;
								tx_word_valid_q     <= 1'b0;
								dat_tx_start_sent_q <= 1'b0;
								fsm_q               <= ST_DAT_TX_WAIT;
							end
						end else begin
							to_cnt_q <= to_cnt_q + 32'd1;
						end
					end
				end
				default: fsm_q <= ST_IDLE;
			endcase
		end
	end

	/* -------------------------------------------------------------------- */
	/* AXI4-Lite Register Read & Write Logic                                */
	/* -------------------------------------------------------------------- */
	wire [31:0] status_word = {
		rx_level,
		tx_level,
		cmd_busy_drop_q,
		init_busy_w,
		rx_full,
		rx_empty,
		tx_full,
		tx_empty,
		wr_crc_nak_q,
		dat_crc_err_q,
		dat_timeout_q,
		cmd_crc_err_q,
		cmd_timeout_q,
		dat_done_q,
		cmd_done_q,
		card_busy_now,
		dat_busy_w,
		cmd_busy_w
	};

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rst_done_q       <= 1'b0;
			aw_held          <= 1'b0;
			aw_addr_q        <= 16'd0;
			w_held           <= 1'b0;
			w_data_q         <= 32'd0;
			w_strb_q         <= 4'd0;
			s_axi_bvalid     <= 1'b0;
			s_axi_rvalid     <= 1'b0;
			s_axi_rdata      <= 32'd0;
			clk_en_q         <= 1'b0;
			bus_width4_q     <= 1'b0;
			rx_sample_fall_q <= 1'b0;
			clkdiv_q         <= DEFAULT_CLKDIV;
			cmd_reg_q        <= 16'd0;
			arg_q            <= 32'd0;
			blksize_q        <= 12'd512;
			blkcnt_q         <= 16'd1;
			timeout_q        <= DEFAULT_TIMEOUT;
			irq_stat_q       <= 3'd0;
			irq_en_q         <= 3'd0;
		end else begin
			rst_done_q <= 1'b1;

			/* Latch IRQ events */
			if (sw_reset_pulse) begin
				irq_stat_q <= 3'd0;
			end else begin
				if (ev_cmd_done) irq_stat_q[0] <= 1'b1;
				if (ev_dat_done) irq_stat_q[1] <= 1'b1;
				if (ev_err)      irq_stat_q[2] <= 1'b1;
			end

			/* Self-clear START bit on SW_RESET or once engine and pending queue are idle */
			if (sw_reset_pulse || (eng_idle && !sw_rst_pend_q && !start_pend_q))
				cmd_reg_q[15] <= 1'b0;

			if (aw_fire && !wr_do) begin
				aw_held   <= 1'b1;
				aw_addr_q <= s_axi_awaddr;
			end
			if (w_fire && !wr_do) begin
				w_held   <= 1'b1;
				w_data_q <= s_axi_wdata;
				w_strb_q <= s_axi_wstrb;
			end

			if (wr_do) begin
				aw_held      <= 1'b0;
				w_held       <= 1'b0;
				s_axi_bvalid <= 1'b1;
				case (wr_addr[7:2])
					6'd0: begin /* 0x00 CTRL */
						if (wr_strb[0]) begin
							clk_en_q         <= wr_data[0];
							bus_width4_q     <= wr_data[1];
							rx_sample_fall_q <= wr_data[6];
						end
					end
					6'd1: begin /* 0x04 CLKDIV */
						if (wr_strb[0]) clkdiv_q[7:0]  <= wr_data[7:0];
						if (wr_strb[1]) clkdiv_q[15:8] <= wr_data[15:8];
					end
					6'd2: begin /* 0x08 CMD */
						if (wr_strb[0]) cmd_reg_q[7:0]  <= wr_data[7:0];
						if (wr_strb[1]) begin
							cmd_reg_q[14:8] <= wr_data[14:8];
							/* Latch START when idle or when queued during pending SW_RESET */
							if ((eng_idle && !sw_rst_pend_q) ||
							    (sw_rst_pend_q && !start_pend_q && !init_clks_pend_q))
								cmd_reg_q[15] <= wr_data[15];
						end
					end
					6'd3: begin /* 0x0C ARG */
						if (wr_strb[0]) arg_q[7:0]   <= wr_data[7:0];
						if (wr_strb[1]) arg_q[15:8]  <= wr_data[15:8];
						if (wr_strb[2]) arg_q[23:16] <= wr_data[23:16];
						if (wr_strb[3]) arg_q[31:24] <= wr_data[31:24];
					end
					6'd4: begin /* 0x10 BLKSIZE */
						if (wr_strb[0]) blksize_q[7:0]  <= wr_data[7:0];
						if (wr_strb[1]) blksize_q[11:8] <= wr_data[11:8];
					end
					6'd5: begin /* 0x14 BLKCNT */
						if (wr_strb[0]) blkcnt_q[7:0]  <= wr_data[7:0];
						if (wr_strb[1]) blkcnt_q[15:8] <= wr_data[15:8];
					end
					6'd7: begin /* 0x1C IRQ_STAT (RW1C) */
						if (wr_strb[0])
							irq_stat_q <= (irq_stat_q & ~wr_data[2:0]) | {ev_err, ev_dat_done, ev_cmd_done};
					end
					6'd8: begin /* 0x20 IRQ_EN */
						if (wr_strb[0]) irq_en_q <= wr_data[2:0];
					end
					6'd14: begin /* 0x38 TIMEOUT */
						if (wr_strb[0]) timeout_q[7:0]   <= wr_data[7:0];
						if (wr_strb[1]) timeout_q[15:8]  <= wr_data[15:8];
						if (wr_strb[2]) timeout_q[23:16] <= wr_data[23:16];
						if (wr_strb[3]) timeout_q[31:24] <= wr_data[31:24];
					end
					default: ;
				endcase
			end else if (s_axi_bvalid && s_axi_bready) begin
				s_axi_bvalid <= 1'b0;
			end

			if (rd_do) begin
				s_axi_rvalid <= 1'b1;
				case (s_axi_araddr[7:2])
					6'd0:  s_axi_rdata <= {25'd0, rx_sample_fall_q, 3'd0, sw_rst_pend_q, bus_width4_q, clk_en_q};
					6'd1:  s_axi_rdata <= {16'd0, clkdiv_eff};
					6'd2:  s_axi_rdata <= {16'd0, cmd_reg_q};
					6'd3:  s_axi_rdata <= arg_q;
					6'd4:  s_axi_rdata <= {20'd0, blksize_q};
					6'd5:  s_axi_rdata <= {16'd0, blkcnt_q};
					6'd6:  s_axi_rdata <= status_word;
					6'd7:  s_axi_rdata <= {29'd0, irq_stat_q};
					6'd8:  s_axi_rdata <= {29'd0, irq_en_q};
					6'd9:  s_axi_rdata <= resp0_q;
					6'd10: s_axi_rdata <= resp1_q;
					6'd11: s_axi_rdata <= resp2_q;
					6'd12: s_axi_rdata <= resp3_q;
					6'd13: s_axi_rdata <= rx_empty ? 32'd0 : rx_fifo_rdata_cpu;
					6'd14: s_axi_rdata <= timeout_q;
					default: s_axi_rdata <= 32'd0;
				endcase
			end else if (s_axi_rvalid && s_axi_rready) begin
				s_axi_rvalid <= 1'b0;
			end
		end
	end

	/* verilator lint_off UNUSEDSIGNAL */
	wire unused_ok = &{1'b0, s_axi_awprot, s_axi_arprot, wr_addr[15:8], wr_addr[1:0],
	                   s_axi_araddr[15:8], s_axi_araddr[1:0], c_idx_q, c_arg_q,
	                   crc16_next_unused[0], crc16_next_unused[1],
	                   crc16_next_unused[2], crc16_next_unused[3]};
	/* verilator lint_on UNUSEDSIGNAL */
endmodule

`default_nettype wire
