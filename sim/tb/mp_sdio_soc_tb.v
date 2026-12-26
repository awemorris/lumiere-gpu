/*
 * Moonphaser SoC v1 — Top-Level SDIO + CPU Frequency Sweep Testbench
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 *
 * Verifies mp_sdio (1-stage pad-side input FFs + delayed sample strobe)
 * integrated inside moonphaser_xcku5p_top with real Sukuna RV64G CPU,
 * DDR4 UMA, mp_soc_xbar, and a behavioral 4-bit SD card on the top-level
 * sd_clk / sd_cmd / sd_dat pads.
 *
 * Parameter CPU_DIVIDE_PARAM selects CPU clock while periph_clk stays fixed
 * at 100 MHz (10.00 ns period):
 *   CPU_DIVIDE_PARAM = 6 -> cpu_clk = 200 MHz (5.00 ns)
 *   CPU_DIVIDE_PARAM = 4 -> cpu_clk = 300 MHz (3.33 ns)
 *   CPU_DIVIDE_PARAM = 3 -> cpu_clk = 400 MHz (2.50 ns)
 *
 * CPU RV64I firmware tests:
 *   1. CLKDIV=0 write -> readback 1
 *   2. Byte-wise CLKDIV write preservation (0x0001 -> sb 0x00 -> read 1 -> sb 0x01 -> read 0x0100)
 *   3. INIT_CLKS completion
 *   4. CLKDIV=1 (25 MHz) and CLKDIV=2 (~16.7 MHz):
 *      - 4-bit 512B Write (CMD24, R1 CRC7 + 4x CRC16 + status token + busy)
 *      - 4-bit 512B Read  (CMD17, R1 CRC7 + 4x CRC16 + 128-word data match)
 */

`timescale 1ns / 1ps
`default_nettype none

/* verilator lint_off UNUSEDSIGNAL */
/* verilator lint_off UNUSEDPARAM */
/* verilator lint_off DECLFILENAME */
/* verilator lint_off SYNCASYNCNET */
/* verilator lint_off BLKSEQ */
/* verilator lint_off MULTIDRIVEN */

module IBUF (
	input  wire I,
	output wire O
);
	assign O = I;
endmodule

module IBUFDS (
	input  wire I,
	input  wire IB,
	output wire O
);
	assign O = I;
endmodule

module BUFG (
	input  wire I,
	output wire O
);
	assign O = I;
endmodule

module OBUFDS (
	input  wire I,
	output wire O,
	output wire OB
);
	assign O  = I;
	assign OB = ~I;
endmodule

module ODDRE1 #(
	parameter [0:0] IS_C_INVERTED  = 1'b0,
	parameter [0:0] IS_D1_INVERTED = 1'b0,
	parameter [0:0] IS_D2_INVERTED = 1'b0,
	parameter [0:0] SRVAL          = 1'b0
) (
	output wire Q,
	input  wire C,
	input  wire D1,
	input  wire D2,
	input  wire SR
);
	assign Q = SR ? SRVAL : (C ? D1 : D2);
endmodule

module MMCME4_BASE #(
	parameter        BANDWIDTH        = "OPTIMIZED",
	parameter real   CLKFBOUT_MULT_F  = 24.000,
	parameter real   CLKIN1_PERIOD    = 20.000,
	parameter integer DIVCLK_DIVIDE   = 1,
	parameter real   CLKOUT0_DIVIDE_F = 4.000,
	parameter integer CLKOUT1_DIVIDE  = 6,
	parameter integer CLKOUT2_DIVIDE  = 12,
	parameter integer CLKOUT3_DIVIDE  = 12,
	parameter        STARTUP_WAIT     = "FALSE"
) (
	input  wire CLKIN1,
	input  wire CLKFBIN,
	input  wire RST,
	input  wire PWRDWN,
	output wire CLKFBOUT,
	output wire CLKFBOUTB,
	output wire CLKOUT0,
	output wire CLKOUT0B,
	output wire CLKOUT1,
	output wire CLKOUT1B,
	output wire CLKOUT2,
	output wire CLKOUT2B,
	output wire CLKOUT3,
	output wire CLKOUT3B,
	output wire CLKOUT4,
	output wire CLKOUT5,
	output wire CLKOUT6,
	output reg  LOCKED
);
	/* Exact periph_clk = 100 MHz (10 ns) fixed; cpu_clk = 1200 MHz / CLKOUT1_DIVIDE */
	reg clk_cpu = 1'b0;
	reg clk_100 = 1'b0;
	reg clk_25  = 1'b0;
	reg [3:0] lock_cnt = 4'd0;

	always #5.000  clk_100 = ~clk_100; /* 100 MHz fixed */
	always #20.000 clk_25  = ~clk_25;  /* 25 MHz */

	generate
		if (CLKOUT1_DIVIDE == 3) begin : g_400m
			always #1.250 clk_cpu = ~clk_cpu; /* 400 MHz */
		end else if (CLKOUT1_DIVIDE == 4) begin : g_300m
			always #1.667 clk_cpu = ~clk_cpu; /* 300 MHz */
		end else begin : g_200m
			always #2.500 clk_cpu = ~clk_cpu; /* 200 MHz */
		end
	endgenerate

	always @(posedge CLKIN1 or posedge RST) begin
		if (RST) begin
			lock_cnt <= 4'd0;
			LOCKED   <= 1'b0;
		end else if (!LOCKED) begin
			if (lock_cnt == 4'd4)
				LOCKED <= 1'b1;
			else
				lock_cnt <= lock_cnt + 4'd1;
		end
	end

	assign CLKFBOUT  = CLKIN1;
	assign CLKFBOUTB = ~CLKIN1;
	assign CLKOUT0   = clk_cpu;
	assign CLKOUT0B  = ~clk_cpu;
	assign CLKOUT1   = (CLKOUT1_DIVIDE == 60) ? clk_25 : clk_cpu;
	assign CLKOUT1B  = ~CLKOUT1;
	assign CLKOUT2   = clk_100;
	assign CLKOUT2B  = ~clk_100;
	assign CLKOUT3   = clk_100;
	assign CLKOUT3B  = ~clk_100;
	assign CLKOUT4   = 1'b0;
	assign CLKOUT5   = 1'b0;
	assign CLKOUT6   = 1'b0;
endmodule

module BSCANE2 #(
	parameter integer JTAG_CHAIN = 3
) (
	output wire CAPTURE,
	output wire DRCK,
	output wire RESET,
	output wire RUNTEST,
	output wire SEL,
	output wire SHIFT,
	output wire TCK,
	output wire TDI,
	output wire TMS,
	output wire UPDATE,
	input  wire TDO
);
	reg drv_capture = 1'b0;
	reg drv_sel     = 1'b0;
	reg drv_shift   = 1'b0;
	reg drv_tck     = 1'b0;
	reg drv_tdi     = 1'b0;
	reg drv_update  = 1'b0;

	assign CAPTURE = drv_capture;
	assign DRCK    = drv_tck & drv_sel;
	assign RESET   = 1'b0;
	assign RUNTEST = 1'b0;
	assign SEL     = drv_sel;
	assign SHIFT   = drv_shift;
	assign TCK     = drv_tck;
	assign TDI     = drv_tdi;
	assign TMS     = 1'b0;
	assign UPDATE  = drv_update;
endmodule

module atg_xcku5p_ddr4 (
	input  wire         sys_rst,
	input  wire         c0_sys_clk_i,
	output reg          c0_init_calib_complete,
	output wire         c0_ddr4_ui_clk,
	output reg          c0_ddr4_ui_clk_sync_rst,
	input  wire         c0_ddr4_aresetn,
	inout  wire [31:0]  c0_ddr4_dq,
	inout  wire [3:0]   c0_ddr4_dqs_c,
	inout  wire [3:0]   c0_ddr4_dqs_t,
	inout  wire [3:0]   c0_ddr4_dm_dbi_n,
	output wire [16:0]  c0_ddr4_adr,
	output wire [1:0]   c0_ddr4_ba,
	output wire [0:0]   c0_ddr4_bg,
	output wire         c0_ddr4_act_n,
	output wire         c0_ddr4_reset_n,
	output wire [0:0]   c0_ddr4_ck_c,
	output wire [0:0]   c0_ddr4_ck_t,
	output wire [0:0]   c0_ddr4_cke,
	output wire [0:0]   c0_ddr4_cs_n,
	output wire [0:0]   c0_ddr4_odt,
	input  wire [3:0]   c0_ddr4_s_axi_awid,
	input  wire [29:0]  c0_ddr4_s_axi_awaddr,
	input  wire [7:0]   c0_ddr4_s_axi_awlen,
	input  wire [2:0]   c0_ddr4_s_axi_awsize,
	input  wire [1:0]   c0_ddr4_s_axi_awburst,
	input  wire         c0_ddr4_s_axi_awlock,
	input  wire [3:0]   c0_ddr4_s_axi_awcache,
	input  wire [2:0]   c0_ddr4_s_axi_awprot,
	input  wire [3:0]   c0_ddr4_s_axi_awqos,
	input  wire         c0_ddr4_s_axi_awvalid,
	output wire         c0_ddr4_s_axi_awready,
	input  wire [255:0] c0_ddr4_s_axi_wdata,
	input  wire [31:0]  c0_ddr4_s_axi_wstrb,
	input  wire         c0_ddr4_s_axi_wlast,
	input  wire         c0_ddr4_s_axi_wvalid,
	output wire         c0_ddr4_s_axi_wready,
	input  wire         c0_ddr4_s_axi_bready,
	output wire [3:0]   c0_ddr4_s_axi_bid,
	output wire [1:0]   c0_ddr4_s_axi_bresp,
	output wire         c0_ddr4_s_axi_bvalid,
	input  wire [3:0]   c0_ddr4_s_axi_arid,
	input  wire [29:0]  c0_ddr4_s_axi_araddr,
	input  wire [7:0]   c0_ddr4_s_axi_arlen,
	input  wire [2:0]   c0_ddr4_s_axi_arsize,
	input  wire [1:0]   c0_ddr4_s_axi_arburst,
	input  wire         c0_ddr4_s_axi_arlock,
	input  wire [3:0]   c0_ddr4_s_axi_arcache,
	input  wire [2:0]   c0_ddr4_s_axi_arprot,
	input  wire [3:0]   c0_ddr4_s_axi_arqos,
	input  wire         c0_ddr4_s_axi_arvalid,
	output wire         c0_ddr4_s_axi_arready,
	input  wire         c0_ddr4_s_axi_rready,
	output wire [3:0]   c0_ddr4_s_axi_rid,
	output wire [255:0] c0_ddr4_s_axi_rdata,
	output wire [1:0]   c0_ddr4_s_axi_rresp,
	output wire         c0_ddr4_s_axi_rlast,
	output wire         c0_ddr4_s_axi_rvalid,
	output wire         dbg_clk,
	output wire [511:0] dbg_bus
);
	reg ui_clk_r = 1'b0;
	always #1.5 ui_clk_r = ~ui_clk_r;
	assign c0_ddr4_ui_clk = ui_clk_r;
	assign dbg_clk = ui_clk_r;
	assign dbg_bus = 512'd0;

	assign c0_ddr4_adr     = 17'd0;
	assign c0_ddr4_ba      = 2'd0;
	assign c0_ddr4_bg      = 1'b0;
	assign c0_ddr4_act_n   = 1'b1;
	assign c0_ddr4_reset_n = 1'b1;
	assign c0_ddr4_ck_c    = 1'b0;
	assign c0_ddr4_ck_t    = 1'b1;
	assign c0_ddr4_cke     = 1'b1;
	assign c0_ddr4_cs_n    = 1'b1;
	assign c0_ddr4_odt     = 1'b0;

	reg [3:0] rst_cnt = 4'd0;
	always @(posedge ui_clk_r or posedge sys_rst) begin
		if (sys_rst) begin
			rst_cnt                 <= 4'd0;
			c0_ddr4_ui_clk_sync_rst <= 1'b1;
			c0_init_calib_complete  <= 1'b0;
		end else if (rst_cnt < 4'd8) begin
			rst_cnt                 <= rst_cnt + 4'd1;
			c0_ddr4_ui_clk_sync_rst <= (rst_cnt < 4'd4);
			c0_init_calib_complete  <= 1'b0;
		end else begin
			c0_ddr4_ui_clk_sync_rst <= 1'b0;
			c0_init_calib_complete  <= 1'b1;
		end
	end

	reg [255:0] mem [0:2047];
	integer init_i;
	initial begin
		for (init_i = 0; init_i < 2048; init_i = init_i + 1)
			mem[init_i] = 256'd0;
	end

	reg        w_act;
	reg [10:0] w_idx;
	reg [3:0]  w_id;
	reg        b_val;
	reg        r_act;
	reg [10:0] r_idx;
	reg [7:0]  r_rem;
	reg [3:0]  r_id;

	assign c0_ddr4_s_axi_awready = !w_act && !b_val;
	assign c0_ddr4_s_axi_wready  = w_act;
	assign c0_ddr4_s_axi_bid     = w_id;
	assign c0_ddr4_s_axi_bresp   = 2'b00;
	assign c0_ddr4_s_axi_bvalid  = b_val;

	assign c0_ddr4_s_axi_arready = !r_act;
	assign c0_ddr4_s_axi_rid     = r_id;
	assign c0_ddr4_s_axi_rdata   = mem[r_idx];
	assign c0_ddr4_s_axi_rresp   = 2'b00;
	assign c0_ddr4_s_axi_rlast   = r_act && (r_rem == 8'd0);
	assign c0_ddr4_s_axi_rvalid  = r_act;

	integer bi;
	always @(posedge ui_clk_r or negedge c0_ddr4_aresetn) begin
		if (!c0_ddr4_aresetn) begin
			w_act <= 1'b0; w_idx <= 11'd0; w_id <= 4'd0; b_val <= 1'b0;
			r_act <= 1'b0; r_idx <= 11'd0; r_rem <= 8'd0; r_id <= 4'd0;
		end else begin
			if (c0_ddr4_s_axi_awvalid && c0_ddr4_s_axi_awready) begin
				w_act <= 1'b1;
				w_idx <= c0_ddr4_s_axi_awaddr[15:5];
				w_id  <= c0_ddr4_s_axi_awid;
			end else if (w_act && c0_ddr4_s_axi_wvalid && c0_ddr4_s_axi_wready) begin
				for (bi = 0; bi < 32; bi = bi + 1)
					if (c0_ddr4_s_axi_wstrb[bi])
						mem[w_idx][bi*8 +: 8] <= c0_ddr4_s_axi_wdata[bi*8 +: 8];
				if (c0_ddr4_s_axi_wlast) begin
					w_act <= 1'b0;
					b_val <= 1'b1;
				end else begin
					w_idx <= w_idx + 11'd1;
				end
			end
			if (b_val && c0_ddr4_s_axi_bready)
				b_val <= 1'b0;
			if (c0_ddr4_s_axi_arvalid && c0_ddr4_s_axi_arready) begin
				r_act <= 1'b1;
				r_idx <= c0_ddr4_s_axi_araddr[15:5];
				r_rem <= c0_ddr4_s_axi_arlen;
				r_id  <= c0_ddr4_s_axi_arid;
			end else if (r_act && c0_ddr4_s_axi_rvalid && c0_ddr4_s_axi_rready) begin
				if (r_rem == 8'd0)
					r_act <= 1'b0;
				else begin
					r_idx <= r_idx + 11'd1;
					r_rem <= r_rem - 8'd1;
				end
			end
		end
	end
endmodule

module mp_sdio_soc_tb #(
	parameter integer CPU_DIVIDE_PARAM = 6
);
	reg sys_clk    = 1'b0;
	reg ddr4_clk_p = 1'b0;
	reg cpu_reset  = 1'b1;

	always #10 sys_clk    = ~sys_clk;    /* 50 MHz */
	always #5  ddr4_clk_p = ~ddr4_clk_p; /* 100 MHz */
	wire ddr4_clk_n = ~ddr4_clk_p;

	wire [31:0] ddr4_dq;
	wire [3:0]  ddr4_dqs_p, ddr4_dqs_n, ddr4_dm_n;
	wire [16:0] ddr4_addr;
	wire [1:0]  ddr4_ba;
	wire [0:0]  ddr4_bg, ddr4_ck_p, ddr4_ck_n, ddr4_cke, ddr4_cs_n, ddr4_odt;
	wire        ddr4_act_n, ddr4_reset_n;
	wire [7:0]  led;
	wire        fan_pwm;
	wire        uart_tx;
	wire        sd_clk;
	wire        sd_cmd;
	wire [3:0]  sd_dat;
	wire        eth_gtx_clk, eth_tx_en, eth_tx_er, eth_rst_n;
	wire [7:0]  eth_txd;
	wire [2:0]  hdmi_tmds_p, hdmi_tmds_n;
	wire        hdmi_tmds_clk_p, hdmi_tmds_clk_n, hdmi_oe;

	moonphaser_xcku5p_top #(
		.BOOTROM_INIT     (""),
		.ENABLE_PCIERP    (0),
		.ENABLE_GPU       (0),
		.ENABLE_ETH       (0),
		.ENABLE_JTAG_DEBUG(1),
		.CPU_DIVIDE       (CPU_DIVIDE_PARAM)
	) dut (
		.sys_clk        (sys_clk),
		.cpu_reset      (cpu_reset),
		.ddr4_clk_p     (ddr4_clk_p),
		.ddr4_clk_n     (ddr4_clk_n),
		.ddr4_dq        (ddr4_dq),
		.ddr4_dqs_p     (ddr4_dqs_p),
		.ddr4_dqs_n     (ddr4_dqs_n),
		.ddr4_dm_n      (ddr4_dm_n),
		.ddr4_addr      (ddr4_addr),
		.ddr4_ba        (ddr4_ba),
		.ddr4_bg        (ddr4_bg),
		.ddr4_act_n     (ddr4_act_n),
		.ddr4_reset_n   (ddr4_reset_n),
		.ddr4_ck_p      (ddr4_ck_p),
		.ddr4_ck_n      (ddr4_ck_n),
		.ddr4_cke       (ddr4_cke),
		.ddr4_cs_n      (ddr4_cs_n),
		.ddr4_odt       (ddr4_odt),
		.led            (led),
		.fan_pwm        (fan_pwm),
		.uart_tx        (uart_tx),
		.uart_rx        (1'b1),
		.sd_clk         (sd_clk),
		.sd_cmd         (sd_cmd),
		.sd_dat         (sd_dat),
		.eth_gtx_clk    (eth_gtx_clk),
		.eth_tx_clk     (1'b0),
		.eth_tx_en      (eth_tx_en),
		.eth_tx_er      (eth_tx_er),
		.eth_txd        (eth_txd),
		.eth_rx_clk     (1'b0),
		.eth_rx_dv      (1'b0),
		.eth_rx_er      (1'b0),
		.eth_rxd        (8'h00),
		.eth_rst_n      (eth_rst_n),
		.hdmi_tmds_p    (hdmi_tmds_p),
		.hdmi_tmds_n    (hdmi_tmds_n),
		.hdmi_tmds_clk_p(hdmi_tmds_clk_p),
		.hdmi_tmds_clk_n(hdmi_tmds_clk_n),
		.hdmi_oe        (hdmi_oe)
	);

	/* ====================================================================
	 * Behavioral 4-bit SD Card on top-level sd_clk / sd_cmd / sd_dat pads
	 * ==================================================================== */
	reg       card_cmd_oe = 1'b0;
	reg       card_cmd_o  = 1'b1;
	reg       card_dat_oe = 1'b0;
	reg [3:0] card_dat_o  = 4'hF;

	/* Pull-up idle resolution compatible with Verilator inout wires */
	assign sd_cmd = (!dut.sd_cmd_oe_w && !card_cmd_oe) ? 1'b1 : (card_cmd_oe ? card_cmd_o : 1'bz);
	assign sd_dat = (!dut.sd_dat_oe_w && !card_dat_oe) ? 4'hF : (card_dat_oe ? card_dat_o : 4'bzzzz);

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

	reg [7:0]  card_mem [0:511];
	reg [2:0]  c_st = 3'd0;
	reg [7:0]  c_cnt = 8'd0;
	reg [47:0] c_rx = 48'd0;
	reg [47:0] c_rsp = 48'd0;
	reg [5:0]  c_idx = 6'd0;
	reg        c_trig = 1'b0;

	reg [3:0]  d_st = 4'd0;
	reg [9:0]  d_bidx = 10'd0;
	reg        d_nib = 1'b0;
	reg [7:0]  d_cnt = 8'd0;
	reg [7:0]  d_byte = 8'd0;
	reg [15:0] d_c0, d_c1, d_c2, d_c3, d_r0, d_r1, d_r2, d_r3;
	reg        card_wr_crc_err = 1'b0;
	integer    wr_blocks_ok = 0;
	integer    rd_blocks_ok = 0;

	integer ck;
	reg [6:0] c7_tmp;
	reg [3:0] cur_nib;

	always @(posedge sd_clk) begin
		case (c_st)
			3'd0: begin
				if (dut.sd_cmd_oe_w && !sd_cmd) begin
					c_rx  <= {47'd0, 1'b0};
					c_cnt <= 8'd1;
					c_st  <= 3'd1;
				end
			end
			3'd1: begin
				c_rx <= {c_rx[46:0], sd_cmd};
				if (c_cnt == 8'd47) begin
					c_idx  <= c_rx[44:39];
					c_trig <= 1'b1;
					c_rsp[47:40] = {2'b00, c_rx[44:39]};
					c_rsp[39:8]  = {26'h000_0024, c_rx[44:39]}; /* 0x0000_0900 | idx */
					c7_tmp = 7'd0;
					for (ck = 47; ck >= 8; ck = ck - 1)
						c7_tmp = crc7_step(c7_tmp, c_rsp[ck]);
					c_rsp[7:0] = {c7_tmp, 1'b1};
					c_cnt <= 8'd2;
					c_st  <= 3'd2;
				end else begin
					c_cnt <= c_cnt + 8'd1;
				end
			end
			default: ;
		endcase

		/* Capture CMD24 4-bit write block */
		case (d_st)
			4'd6: begin /* WR_WAIT */
				if (dut.sd_dat_oe_w && sd_dat == 4'h0) begin
					d_bidx <= 10'd0;
					d_nib  <= 1'b0;
					d_c0   <= 16'd0; d_c1 <= 16'd0; d_c2 <= 16'd0; d_c3 <= 16'd0;
					d_st   <= 4'd7;
				end
			end
			4'd7: begin /* WR_DATA */
				d_c0 <= crc16_step(d_c0, sd_dat[0]);
				d_c1 <= crc16_step(d_c1, sd_dat[1]);
				d_c2 <= crc16_step(d_c2, sd_dat[2]);
				d_c3 <= crc16_step(d_c3, sd_dat[3]);
				if (!d_nib) begin
					d_byte[7:4] <= sd_dat;
					d_nib       <= 1'b1;
				end else begin
					card_mem[d_bidx[8:0]] <= {d_byte[7:4], sd_dat};
					d_nib                 <= 1'b0;
					if (d_bidx == 10'd511) begin
						d_cnt <= 8'd0;
						d_r0  <= 16'd0; d_r1 <= 16'd0; d_r2 <= 16'd0; d_r3 <= 16'd0;
						d_st  <= 4'd8;
					end else begin
						d_bidx <= d_bidx + 10'd1;
					end
				end
			end
			4'd8: begin /* WR_CRC */
				d_r0 <= {d_r0[14:0], sd_dat[0]};
				d_r1 <= {d_r1[14:0], sd_dat[1]};
				d_r2 <= {d_r2[14:0], sd_dat[2]};
				d_r3 <= {d_r3[14:0], sd_dat[3]};
				if (d_cnt == 8'd15)
					d_st <= 4'd9;
				else
					d_cnt <= d_cnt + 8'd1;
			end
			4'd9: begin /* WR_STOP */
				if (d_r0 != d_c0 || d_r1 != d_c1 || d_r2 != d_c2 || d_r3 != d_c3 || sd_dat != 4'hF)
					card_wr_crc_err <= 1'b1;
				else
					wr_blocks_ok <= wr_blocks_ok + 1;
				d_cnt <= 8'd0;
				d_st  <= 4'd10;
			end
			default: ;
		endcase
	end

	always @(negedge sd_clk) begin
		if (c_trig) begin
			c_trig <= 1'b0;
			if (c_idx == 6'd17) begin
				d_cnt <= 8'd3;
				d_st  <= 4'd1; /* RD_WAIT */
			end else if (c_idx == 6'd24) begin
				d_st  <= 4'd6; /* WR_WAIT */
			end
		end

		case (c_st)
			3'd2: begin
				card_cmd_oe <= 1'b0;
				if (c_cnt <= 8'd1) begin
					c_cnt <= 8'd0;
					c_st  <= 3'd3;
				end else begin
					c_cnt <= c_cnt - 8'd1;
				end
			end
			3'd3: begin
				card_cmd_oe <= 1'b1;
				card_cmd_o  <= c_rsp[47 - c_cnt];
				if (c_cnt == 8'd47)
					c_st <= 3'd4;
				else
					c_cnt <= c_cnt + 8'd1;
			end
			3'd4: begin
				card_cmd_oe <= 1'b0;
				card_cmd_o  <= 1'b1;
				c_st        <= 3'd0;
			end
			default: begin
				card_cmd_oe <= 1'b0;
				card_cmd_o  <= 1'b1;
			end
		endcase

		case (d_st)
			4'd1: begin /* RD_WAIT */
				card_dat_oe <= 1'b0;
				if (d_cnt <= 8'd1)
					d_st <= 4'd2;
				else
					d_cnt <= d_cnt - 8'd1;
			end
			4'd2: begin /* RD_START */
				card_dat_oe <= 1'b1;
				card_dat_o  <= 4'h0;
				d_bidx      <= 10'd0;
				d_nib       <= 1'b0;
				d_c0        <= 16'd0; d_c1 <= 16'd0; d_c2 <= 16'd0; d_c3 <= 16'd0;
				d_st        <= 4'd3;
			end
			4'd3: begin /* RD_DATA */
				cur_nib = d_nib ? card_mem[d_bidx[8:0]][3:0] : card_mem[d_bidx[8:0]][7:4];
				card_dat_oe <= 1'b1;
				card_dat_o  <= cur_nib;
				d_c0 <= crc16_step(d_c0, cur_nib[0]);
				d_c1 <= crc16_step(d_c1, cur_nib[1]);
				d_c2 <= crc16_step(d_c2, cur_nib[2]);
				d_c3 <= crc16_step(d_c3, cur_nib[3]);
				if (!d_nib) begin
					d_nib <= 1'b1;
				end else begin
					d_nib <= 1'b0;
					if (d_bidx == 10'd511) begin
						d_cnt <= 8'd15;
						d_st  <= 4'd4;
					end else begin
						d_bidx <= d_bidx + 10'd1;
					end
				end
			end
			4'd4: begin /* RD_CRC */
				card_dat_oe <= 1'b1;
				card_dat_o  <= {d_c3[d_cnt], d_c2[d_cnt], d_c1[d_cnt], d_c0[d_cnt]};
				if (d_cnt == 8'd0)
					d_st <= 4'd5;
				else
					d_cnt <= d_cnt - 8'd1;
			end
			4'd5: begin /* RD_STOP */
				card_dat_oe  <= 1'b1;
				card_dat_o   <= 4'hF;
				rd_blocks_ok <= rd_blocks_ok + 1;
				d_st         <= 4'd12;
			end
			4'd10: begin /* WR_TOK: 0_010_1 */
				if (!dut.sd_dat_oe_w) begin
					card_dat_oe <= 1'b1;
					case (d_cnt)
						8'd0: card_dat_o <= 4'b1110;
						8'd1: card_dat_o <= 4'b1110;
						8'd2: card_dat_o <= 4'b1111;
						8'd3: card_dat_o <= 4'b1110;
						default: card_dat_o <= 4'b1111;
					endcase
					if (d_cnt == 8'd4) begin
						d_cnt <= 8'd4;
						d_st  <= 4'd11;
					end else begin
						d_cnt <= d_cnt + 8'd1;
					end
				end
			end
			4'd11: begin /* WR_BUSY */
				card_dat_oe <= 1'b1;
				if (d_cnt > 8'd0) begin
					card_dat_o <= 4'b1110;
					d_cnt      <= d_cnt - 8'd1;
				end else begin
					card_dat_o <= 4'hF;
					d_st       <= 4'd12;
				end
			end
			4'd12: begin
				card_dat_oe <= 1'b0;
				card_dat_o  <= 4'hF;
				d_st        <= 4'd0;
			end
			default: begin
				card_dat_oe <= 1'b0;
				card_dat_o  <= 4'hF;
			end
		endcase
	end

	/* ====================================================================
	 * JTAG USER3 Loader Tasks
	 * ==================================================================== */
	task tck_cycle;
		begin
			#20 dut.g_jtag_dbg.u_jtag_dbg.bscan_dbg.drv_tck = 1'b1;
			#20 dut.g_jtag_dbg.u_jtag_dbg.bscan_dbg.drv_tck = 1'b0;
		end
	endtask

	task jtag_cmd;
		input  [7:0]  op;
		input  [31:0] arg;
		output [7:0]  flags_out;
		output [31:0] data_out;
		reg [39:0] din, dout;
		integer k;
		begin
			din  = {arg, op};
			dout = 40'd0;
			dut.g_jtag_dbg.u_jtag_dbg.bscan_dbg.drv_sel     = 1'b1;
			dut.g_jtag_dbg.u_jtag_dbg.bscan_dbg.drv_capture = 1'b1;
			tck_cycle;
			dut.g_jtag_dbg.u_jtag_dbg.bscan_dbg.drv_capture = 1'b0;
			dut.g_jtag_dbg.u_jtag_dbg.bscan_dbg.drv_shift   = 1'b1;
			for (k = 0; k < 40; k = k + 1) begin
				dut.g_jtag_dbg.u_jtag_dbg.bscan_dbg.drv_tdi = din[k];
				#20;
				dout[k] = dut.g_jtag_dbg.u_jtag_dbg.bscan_dbg.TDO;
				dut.g_jtag_dbg.u_jtag_dbg.bscan_dbg.drv_tck = 1'b1;
				#20;
				dut.g_jtag_dbg.u_jtag_dbg.bscan_dbg.drv_tck = 1'b0;
			end
			dut.g_jtag_dbg.u_jtag_dbg.bscan_dbg.drv_shift  = 1'b0;
			dut.g_jtag_dbg.u_jtag_dbg.bscan_dbg.drv_update = 1'b1;
			tck_cycle;
			dut.g_jtag_dbg.u_jtag_dbg.bscan_dbg.drv_update = 1'b0;
			flags_out = dout[7:0];
			data_out  = dout[39:8];
		end
	endtask

	task jtag_wait_ready;
		output [7:0]  flags_out;
		output [31:0] data_out;
		integer tries;
		begin
			tries = 0;
			flags_out = 8'h01;
			while (flags_out[0] && tries < 200) begin
				jtag_cmd(8'h00, 32'd0, flags_out, data_out);
				tries = tries + 1;
			end
			if (flags_out[0]) begin
				$display("FAIL [jtag_wait_ready]: timeout");
				$fatal(1, "JTAG timeout");
			end
		end
	endtask

	reg [31:0] prog [0:106];
	reg [7:0]  jf;
	reg [31:0] jd;
	integer    idx, wait_cyc;

	initial begin
		prog[  0] = 32'hF14022F3;
		prog[  1] = 32'h14029263;
		prog[  2] = 32'h10010537;
		prog[  3] = 32'h10020737;
		prog[  4] = 32'h00072223;
		prog[  5] = 32'h00472283;
		prog[  6] = 32'h00100313;
		prog[  7] = 32'h12629863;
		prog[  8] = 32'h00672223;
		prog[  9] = 32'h00070223;
		prog[ 10] = 32'h00472283;
		prog[ 11] = 32'h12629863;
		prog[ 12] = 32'h006702A3;
		prog[ 13] = 32'h00472283;
		prog[ 14] = 32'h10000393;
		prog[ 15] = 32'h12729063;
		prog[ 16] = 32'h00672223;
		prog[ 17] = 32'h02100293;
		prog[ 18] = 32'h00572023;
		prog[ 19] = 32'h01872283;
		prog[ 20] = 32'h00004337;
		prog[ 21] = 32'h0062F2B3;
		prog[ 22] = 32'hFE029AE3;
		prog[ 23] = 32'h00100413;
		prog[ 24] = 32'h00872223;
		prog[ 25] = 32'h00472283;
		prog[ 26] = 32'h10829263;
		prog[ 27] = 32'h20000293;
		prog[ 28] = 32'h00572823;
		prog[ 29] = 32'h00100293;
		prog[ 30] = 32'h00572A23;
		prog[ 31] = 32'h01B00293;
		prog[ 32] = 32'h00572023;
		prog[ 33] = 32'h01841913;
		prog[ 34] = 32'hA55A02B7;
		prog[ 35] = 32'h00594933;
		prog[ 36] = 32'h00000493;
		prog[ 37] = 32'h08000993;
		prog[ 38] = 32'h009942B3;
		prog[ 39] = 32'h02572A23;
		prog[ 40] = 32'h00148493;
		prog[ 41] = 32'hFF34CAE3;
		prog[ 42] = 32'h000092B7;
		prog[ 43] = 32'hD5828293;
		prog[ 44] = 32'h00572423;
		prog[ 45] = 32'h01872283;
		prog[ 46] = 32'h0032F313;
		prog[ 47] = 32'hFE031CE3;
		prog[ 48] = 32'h3F82F313;
		prog[ 49] = 32'h01800393;
		prog[ 50] = 32'h0A731A63;
		prog[ 51] = 32'h02472283;
		prog[ 52] = 32'h00001337;
		prog[ 53] = 32'h91830313;
		prog[ 54] = 32'h0A629263;
		prog[ 55] = 32'h01300293;
		prog[ 56] = 32'h00572023;
		prog[ 57] = 32'h000082B7;
		prog[ 58] = 32'h55128293;
		prog[ 59] = 32'h00572423;
		prog[ 60] = 32'h01872283;
		prog[ 61] = 32'h0032F313;
		prog[ 62] = 32'hFE031CE3;
		prog[ 63] = 32'h3F82F313;
		prog[ 64] = 32'h01800393;
		prog[ 65] = 32'h08731463;
		prog[ 66] = 32'h02472283;
		prog[ 67] = 32'h00001337;
		prog[ 68] = 32'h91130313;
		prog[ 69] = 32'h06629C63;
		prog[ 70] = 32'h00000493;
		prog[ 71] = 32'h03472283;
		prog[ 72] = 32'h00994333;
		prog[ 73] = 32'h06629C63;
		prog[ 74] = 32'h00148493;
		prog[ 75] = 32'hFF34C8E3;
		prog[ 76] = 32'h00140413;
		prog[ 77] = 32'h00300293;
		prog[ 78] = 32'hF25444E3;
		prog[ 79] = 32'hCAFEC2B7;
		prog[ 80] = 32'hABE28293;
		prog[ 81] = 32'h02552423;
		prog[ 82] = 32'h0000006F;
		prog[ 83] = 32'hBAD002B7;
		prog[ 84] = 32'h00128293;
		prog[ 85] = 32'h02552423;
		prog[ 86] = 32'hFF1FF06F;
		prog[ 87] = 32'hBAD002B7;
		prog[ 88] = 32'h00228293;
		prog[ 89] = 32'h02552423;
		prog[ 90] = 32'hFE1FF06F;
		prog[ 91] = 32'hBAD002B7;
		prog[ 92] = 32'h00328293;
		prog[ 93] = 32'h02552423;
		prog[ 94] = 32'hFD1FF06F;
		prog[ 95] = 32'hBAD002B7;
		prog[ 96] = 32'h00428293;
		prog[ 97] = 32'h02552423;
		prog[ 98] = 32'hFC1FF06F;
		prog[ 99] = 32'hBAD002B7;
		prog[100] = 32'h00528293;
		prog[101] = 32'h02552423;
		prog[102] = 32'hFB1FF06F;
		prog[103] = 32'hBAD002B7;
		prog[104] = 32'h00628293;
		prog[105] = 32'h02552423;
		prog[106] = 32'hFA1FF06F;

		cpu_reset = 1'b1;
		#200;
		cpu_reset = 1'b0;

		wait_cyc = 0;
		while (!(dut.mmcm_locked && dut.mem_ready_p) && wait_cyc < 500) begin
			@(posedge sys_clk);
			wait_cyc = wait_cyc + 1;
		end
		if (!(dut.mmcm_locked && dut.mem_ready_p)) begin
			$display("FAIL [init]: mmcm_locked=%b mem_ready_p=%b", dut.mmcm_locked, dut.mem_ready_p);
			$fatal(1, "Init timeout");
		end
		repeat (20) @(posedge dut.periph_clk);

		/* Hold CPU in reset, load firmware into DDR4 via JTAG */
		jtag_cmd(8'h02, 32'h0000_000F, jf, jd);
		jtag_cmd(8'h01, 32'h0000_0000, jf, jd);
		for (idx = 0; idx < 107; idx = idx + 1) begin
			jtag_cmd(8'h03, prog[idx], jf, jd);
			jtag_wait_ready(jf, jd);
		end

		/* Release CPU */
		jtag_cmd(8'h02, 32'h0000_0008, jf, jd);

		/* Wait for 0xCAFE_BABE in SysRegs.SCRATCH0 */
		wait_cyc = 0;
		while (dut.u_sysregs.scratch0 !== 32'hCAFE_BABE && wait_cyc < 200000) begin
			@(posedge dut.periph_clk);
			if (dut.u_sysregs.scratch0[31:12] == 20'hBAD00) begin
				$display("FAIL [cpu_prog]: fail code %08x (CPU_DIVIDE=%0d)",
				         dut.u_sysregs.scratch0, CPU_DIVIDE_PARAM);
				$fatal(1, "CPU firmware failed");
			end
			wait_cyc = wait_cyc + 1;
		end
		if (dut.u_sysregs.scratch0 !== 32'hCAFE_BABE) begin
			$display("FAIL [timeout]: scratch0=%08x wr_ok=%0d rd_ok=%0d (CPU_DIVIDE=%0d)",
			         dut.u_sysregs.scratch0, wr_blocks_ok, rd_blocks_ok, CPU_DIVIDE_PARAM);
			$fatal(1, "CPU completion timeout");
		end
		if (card_wr_crc_err || wr_blocks_ok != 2 || rd_blocks_ok != 2) begin
			$display("FAIL [card_chk]: crc_err=%b wr_ok=%0d rd_ok=%0d",
			         card_wr_crc_err, wr_blocks_ok, rd_blocks_ok);
			$fatal(1, "Card check failed");
		end

		$display("PASS mp_sdio_soc (CPU_DIVIDE=%0d -> %0d MHz, periph=100 MHz, CLKDIV=1&2 WR/RD 512B OK)",
		         CPU_DIVIDE_PARAM, 1200 / CPU_DIVIDE_PARAM);
		$finish;
	end
endmodule
`default_nettype wire
