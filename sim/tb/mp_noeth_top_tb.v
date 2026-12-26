/*
 * Moonphaser SoC v1 — Top-Level ENABLE_ETH=0 Verification Testbench
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 *
 * Verifies moonphaser_xcku5p_top with ENABLE_ETH=0, ENABLE_GPU=0,
 * ENABLE_PCIERP=0, ENABLE_JTAG_DEBUG=1, and MP1_NO_PCIERP_PORTS:
 *   (a) Reads and writes to ETH register window 0x1004_0000..0x1004_FFFF
 *       complete immediately without hanging, returning SLVERR (2'b10) and
 *       read data 32'hDEAD_BEEF (matching disabled GPU window behavior).
 *   (b) Real Sukuna RV64G CPU, DDR4 UMA, SDIO, UART0, SysRegs, and JTAG
 *       debug bridge (DDR4 load/readback, UART TX snoop, UART RX inject)
 *       all execute and PASS end-to-end.
 *   (c) All ETH output pins remain at exact safe idle/reset values on every
 *       cycle: eth_rst_n==0, eth_tx_en==0, eth_tx_er==0, eth_txd==8'h00,
 *       eth_gtx_clk==0, even with toggling PHY RX/TX input clocks and data.
 */

`timescale 1ns / 1ps
`default_nettype none

/* ============================================================================
 * Behavioral Simulation Primitives (Xilinx UltraScale+ & DDR4 MIG)
 * ============================================================================ */
/* verilator lint_off UNUSEDSIGNAL */
/* verilator lint_off UNUSEDPARAM */
/* verilator lint_off DECLFILENAME */
/* verilator lint_off SYNCASYNCNET */
/* verilator lint_off BLKSEQ */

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
	/* Derive fast simulation clocks (ratio-faithful, fast wall-clock):
	 *   CLKIN1 = 50 MHz (20 ns period).
	 *   Generate clk_fast (200 MHz, 5 ns period) and clk_per (100 MHz, 10 ns period). */
	reg clk_200 = 1'b0;
	reg clk_100 = 1'b0;
	reg clk_25  = 1'b0;
	reg [1:0] div4 = 2'd0;
	reg [3:0] lock_cnt = 4'd0;

	always #2.5 clk_200 = ~clk_200;
	always @(posedge clk_200) clk_100 <= ~clk_100;
	always @(posedge clk_100) begin
		div4 <= div4 + 2'd1;
		if (div4 == 2'd1 || div4 == 2'd3)
			clk_25 <= ~clk_25;
	end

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
	assign CLKOUT0   = clk_200;
	assign CLKOUT0B  = ~clk_200;
	assign CLKOUT1   = (CLKOUT1_DIVIDE == 60) ? clk_25 : clk_200;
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
	always #1.5 ui_clk_r = ~ui_clk_r; /* 333.33 MHz */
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
		end else begin
			if (rst_cnt < 4'd8) begin
				rst_cnt                 <= rst_cnt + 4'd1;
				c0_ddr4_ui_clk_sync_rst <= (rst_cnt < 4'd4);
				c0_init_calib_complete  <= 1'b0;
			end else begin
				c0_ddr4_ui_clk_sync_rst <= 1'b0;
				c0_init_calib_complete  <= 1'b1;
			end
		end
	end

	/* 64 KiB (2048 x 256-bit lines) behavioral DDR4 backing store */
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
			w_act <= 1'b0;
			w_idx <= 11'd0;
			w_id  <= 4'd0;
			b_val <= 1'b0;
			r_act <= 1'b0;
			r_idx <= 11'd0;
			r_rem <= 8'd0;
			r_id  <= 4'd0;
		end else begin
			if (c0_ddr4_s_axi_awvalid && c0_ddr4_s_axi_awready) begin
				w_act <= 1'b1;
				w_idx <= c0_ddr4_s_axi_awaddr[15:5];
				w_id  <= c0_ddr4_s_axi_awid;
			end else if (w_act && c0_ddr4_s_axi_wvalid && c0_ddr4_s_axi_wready) begin
				for (bi = 0; bi < 32; bi = bi + 1) begin
					if (c0_ddr4_s_axi_wstrb[bi])
						mem[w_idx][bi*8 +: 8] <= c0_ddr4_s_axi_wdata[bi*8 +: 8];
				end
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

/* ============================================================================
 * Top-Level Testbench
 * ============================================================================ */
module mp_noeth_top_tb;
	reg sys_clk    = 1'b0;
	reg ddr4_clk_p = 1'b0;
	reg cpu_reset  = 1'b1;

	always #10 sys_clk    = ~sys_clk;    /* 50 MHz */
	always #5  ddr4_clk_p = ~ddr4_clk_p; /* 100 MHz */
	wire ddr4_clk_n = ~ddr4_clk_p;

	/* Toggle ETH RX/TX input clocks & data aggressively to verify complete isolation */
	reg       eth_tx_clk = 1'b0;
	reg       eth_rx_clk = 1'b0;
	reg       eth_rx_dv  = 1'b0;
	reg       eth_rx_er  = 1'b0;
	reg [7:0] eth_rxd    = 8'hA5;
	always #4  eth_rx_clk = ~eth_rx_clk; /* 125 MHz */
	always #20 eth_tx_clk = ~eth_tx_clk; /* 25 MHz */
	always @(posedge eth_rx_clk) begin
		eth_rx_dv <= ~eth_rx_dv;
		eth_rx_er <= eth_rx_dv;
		eth_rxd   <= eth_rxd + 8'h1D;
	end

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
		.CPU_DIVIDE       (6)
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
		.eth_tx_clk     (eth_tx_clk),
		.eth_tx_en      (eth_tx_en),
		.eth_tx_er      (eth_tx_er),
		.eth_txd        (eth_txd),
		.eth_rx_clk     (eth_rx_clk),
		.eth_rx_dv      (eth_rx_dv),
		.eth_rx_er      (eth_rx_er),
		.eth_rxd        (eth_rxd),
		.eth_rst_n      (eth_rst_n),
		.hdmi_tmds_p    (hdmi_tmds_p),
		.hdmi_tmds_n    (hdmi_tmds_n),
		.hdmi_tmds_clk_p(hdmi_tmds_clk_p),
		.hdmi_tmds_clk_n(hdmi_tmds_clk_n),
		.hdmi_oe        (hdmi_oe)
	);

	/* ====================================================================
	 * Continuous Monitors: ETH Output Pins, ETH Bus Silence, ETH SLVERR, SDIO
	 * ==================================================================== */
	integer eth_pin_errs  = 0;
	integer eth_bus_errs  = 0;
	integer eth_rd_slverr = 0;
	integer eth_wr_slverr = 0;
	integer sd_clk_edges  = 0;

	always @(posedge sys_clk or posedge eth_rx_clk) begin
		if (eth_rst_n !== 1'b0 || eth_tx_en !== 1'b0 || eth_tx_er !== 1'b0 ||
		    eth_txd !== 8'h00 || eth_gtx_clk !== 1'b0) begin
			$display("FAIL [eth_pins]: rst_n=%b tx_en=%b tx_er=%b txd=%h gtx_clk=%b",
			         eth_rst_n, eth_tx_en, eth_tx_er, eth_txd, eth_gtx_clk);
			eth_pin_errs <= eth_pin_errs + 1;
		end
	end

	always @(posedge dut.periph_clk) begin
		if (dut.soc_rst_n_p) begin
			if (dut.eth_irq !== 1'b0 ||
			    dut.eth_m_awvalid !== 1'b0 || dut.eth_m_wvalid !== 1'b0 || dut.eth_m_arvalid !== 1'b0 ||
			    dut.m5_awvalid !== 1'b0 || dut.m5_wvalid !== 1'b0 || dut.m5_arvalid !== 1'b0) begin
				$display("FAIL [eth_bus]: irq=%b dma_v=%b/%b/%b m5_v=%b/%b/%b",
				         dut.eth_irq, dut.eth_m_awvalid, dut.eth_m_wvalid, dut.eth_m_arvalid,
				         dut.m5_awvalid, dut.m5_wvalid, dut.m5_arvalid);
				eth_bus_errs <= eth_bus_errs + 1;
			end
		end
	end

	/* Track ETH MMIO window (0x1004_0000..0x1004_FFFF) responses at mp_mmio_demux */
	reg eth_rd_pending = 1'b0;
	reg eth_wr_pending = 1'b0;
	always @(posedge dut.periph_clk) begin
		if (!dut.soc_rst_n_p) begin
			eth_rd_pending <= 1'b0;
			eth_wr_pending <= 1'b0;
		end else begin
			if (dut.u_xbar.u_mmio_demux.s_arvalid && dut.u_xbar.u_mmio_demux.s_arready &&
			    dut.u_xbar.u_mmio_demux.s_araddr[35:16] == 20'h0_1004)
				eth_rd_pending <= 1'b1;
			if (eth_rd_pending && dut.u_xbar.u_mmio_demux.s_rvalid && dut.u_xbar.u_mmio_demux.s_rready) begin
				eth_rd_pending <= 1'b0;
				if (dut.u_xbar.u_mmio_demux.s_rresp === 2'b10 && dut.u_xbar.u_mmio_demux.s_rdata === 32'hDEAD_BEEF) begin
					eth_rd_slverr <= eth_rd_slverr + 1;
				end else begin
					$display("FAIL [eth_rd_resp]: rresp=%b rdata=%08x (expected 2'b10 / DEADBEEF)",
					         dut.u_xbar.u_mmio_demux.s_rresp, dut.u_xbar.u_mmio_demux.s_rdata);
					eth_bus_errs <= eth_bus_errs + 1;
				end
			end

			if (dut.u_xbar.u_mmio_demux.s_awvalid && dut.u_xbar.u_mmio_demux.s_awready &&
			    dut.u_xbar.u_mmio_demux.s_awaddr[35:16] == 20'h0_1004)
				eth_wr_pending <= 1'b1;
			if (eth_wr_pending && dut.u_xbar.u_mmio_demux.s_bvalid && dut.u_xbar.u_mmio_demux.s_bready) begin
				eth_wr_pending <= 1'b0;
				if (dut.u_xbar.u_mmio_demux.s_bresp === 2'b10) begin
					eth_wr_slverr <= eth_wr_slverr + 1;
				end else begin
					$display("FAIL [eth_wr_resp]: bresp=%b (expected 2'b10)",
					         dut.u_xbar.u_mmio_demux.s_bresp);
					eth_bus_errs <= eth_bus_errs + 1;
				end
			end
		end
	end

	always @(posedge sd_clk)
		sd_clk_edges <= sd_clk_edges + 1;

	/* ====================================================================
	 * JTAG BSCANE2 USER3 Helper Tasks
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
		reg [39:0] din;
		reg [39:0] dout;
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
				$display("FAIL [jtag_wait_ready]: timeout waiting for busy=0");
				$fatal(1, "JTAG timeout");
			end
		end
	endtask

	/* ====================================================================
	 * RV64I Test Program (loaded into DDR4 @ 0x8000_0000 via JTAG)
	 * ==================================================================== */
	reg [31:0] prog [0:100];
	reg [7:0]  jf;
	reg [31:0] jd;
	integer    idx, wait_cyc;

	initial begin
		prog[  0] = 32'hF14022F3; /* 0x000: csrr t0, mhartid */
		prog[  1] = 32'h0E029863; /* 0x004: bne t0, x0, done_spin (park hart1) */
		prog[  2] = 32'h00000297; /* 0x008: auipc t0, 0 */
		prog[  3] = 32'h16028293; /* 0x00C: addi t0, t0, trap_handler - h0_start */
		prog[  4] = 32'h30529073; /* 0x010: csrw mtvec, t0 */
		prog[  5] = 32'h00000913; /* 0x014: li s2, 0 */
		prog[  6] = 32'h00000993; /* 0x018: li s3, 0 */
		prog[  7] = 32'h10010537; /* 0x01C: lui a0, 0x10010 (SYSREGS) */
		prog[  8] = 32'h00052283; /* 0x020: lw t0, 0(a0) (SOC_ID) */
		prog[  9] = 32'h4D505337; /* 0x024: lui t1, 0x4D505 */
		prog[ 10] = 32'h33130313; /* 0x028: addi t1, t1, 0x331 (MPS1) */
		prog[ 11] = 32'h0C629663; /* 0x02C: bne t0, t1, fail_1 */
		prog[ 12] = 32'h00852283; /* 0x030: lw t0, 8(a0) (STATUS) */
		prog[ 13] = 32'h0132F313; /* 0x034: andi t1, t0, 0x13 (cal|lock|eth_irq) */
		prog[ 14] = 32'h00300393; /* 0x038: li t2, 0x03 */
		prog[ 15] = 32'h0C731663; /* 0x03C: bne t1, t2, fail_2 */
		prog[ 16] = 32'h100405B7; /* 0x040: lui a1, 0x10040 (ETH base) */
		prog[ 17] = 32'h0005A283; /* 0x044: lw t0, 0x00(a1) (ETH CTRL rd -> SLVERR) */
		prog[ 18] = 32'h0045A283; /* 0x048: lw t0, 0x04(a1) (ETH STAT rd -> SLVERR) */
		prog[ 19] = 32'h10050637; /* 0x04C: lui a2, 0x10050 */
		prog[ 20] = 32'hFFC62283; /* 0x050: lw t0, -4(a2) (0x1004_FFFC rd -> SLVERR) */
		prog[ 21] = 32'h05500313; /* 0x054: li t1, 0x55 */
		prog[ 22] = 32'h0065A023; /* 0x058: sw t1, 0x00(a1) (ETH CTRL wr -> SLVERR) */
		prog[ 23] = 32'h0065A823; /* 0x05C: sw t1, 0x10(a1) (ETH +0x10 wr -> SLVERR) */
		prog[ 24] = 32'hFE662E23; /* 0x060: sw t1, -4(a2) (0x1004_FFFC wr -> SLVERR) */
		prog[ 25] = 32'h00300393; /* 0x064: li t2, 3 */
		prog[ 26] = 32'h0A791863; /* 0x068: bne s2, 3, fail_3 */
		prog[ 27] = 32'h0A799E63; /* 0x06C: bne s3, 3, fail_4 */
		prog[ 28] = 32'h00001697; /* 0x070: auipc a3, 1 (DDR4 scratch) */
		prog[ 29] = 32'h112232B7; /* 0x074: lui t0, 0x11223 */
		prog[ 30] = 32'h34428293; /* 0x078: addi t0, t0, 0x344 */
		prog[ 31] = 32'h0056A023; /* 0x07C: sw t0, 0(a3) */
		prog[ 32] = 32'h0006A303; /* 0x080: lw t1, 0(a3) */
		prog[ 33] = 32'h0A629A63; /* 0x084: bne t0, t1, fail_5 */
		prog[ 34] = 32'h10020737; /* 0x088: lui a4, 0x10020 (SDIO) */
		prog[ 35] = 32'h00100293; /* 0x08C: li t0, 1 */
		prog[ 36] = 32'h00572223; /* 0x090: sw t0, 4(a4) (CLKDIV=1) */
		prog[ 37] = 32'h00472303; /* 0x094: lw t1, 4(a4) */
		prog[ 38] = 32'h0A629863; /* 0x098: bne t0, t1, fail_6 */
		prog[ 39] = 32'h02100293; /* 0x09C: li t0, 0x21 (INIT_CLKS|CLK_EN) */
		prog[ 40] = 32'h00572023; /* 0x0A0: sw t0, 0(a4) (CTRL) */
		prog[ 41] = 32'h01872283; /* 0x0A4: lw t0, 0x18(a4) (STATUS) */
		prog[ 42] = 32'h00004337; /* 0x0A8: lui t1, 0x4 (0x4000) */
		prog[ 43] = 32'h0062F2B3; /* 0x0AC: and t0, t0, t1 */
		prog[ 44] = 32'hFE029AE3; /* 0x0B0: bne t0, x0, sdio_wait */
		prog[ 45] = 32'h100007B7; /* 0x0B4: lui a5, 0x10000 (UART0) */
		prog[ 46] = 32'h04F00293; /* 0x0B8: li t0, 'O' */
		prog[ 47] = 32'h0057A023; /* 0x0BC: sw 'O', THR */
		prog[ 48] = 32'h04B00293; /* 0x0C0: li t0, 'K' */
		prog[ 49] = 32'h0057A023; /* 0x0C4: sw 'K', THR */
		prog[ 50] = 32'h00A00293; /* 0x0C8: li t0, '\n' */
		prog[ 51] = 32'h0057A023; /* 0x0CC: sw '\n', THR */
		prog[ 52] = 32'h0147A283; /* 0x0D0: lw t0, 0x14(a5) (LSR) */
		prog[ 53] = 32'h0012F293; /* 0x0D4: andi t0, t0, 1 (DR) */
		prog[ 54] = 32'hFE028CE3; /* 0x0D8: beq t0, x0, uart_rx_wait */
		prog[ 55] = 32'h0007A283; /* 0x0DC: lw t0, 0(a5) (RBR) */
		prog[ 56] = 32'h05A00313; /* 0x0E0: li t1, 0x5A */
		prog[ 57] = 32'h06629A63; /* 0x0E4: bne t0, t1, fail_7 */
		prog[ 58] = 32'hCAFEC2B7; /* 0x0E8: lui t0, 0xCAFEC */
		prog[ 59] = 32'hABE28293; /* 0x0EC: addi t0, t0, -0x542 (0xCAFEBABE) */
		prog[ 60] = 32'h02552423; /* 0x0F0: sw 0xCAFEBABE, SCRATCH0 */
		prog[ 61] = 32'h0000006F; /* 0x0F4: j done_spin */
		prog[ 62] = 32'hBAD002B7; /* 0x0F8: fail_1 */
		prog[ 63] = 32'h00128293;
		prog[ 64] = 32'h02552423;
		prog[ 65] = 32'hFF1FF06F;
		prog[ 66] = 32'hBAD002B7; /* 0x108: fail_2 */
		prog[ 67] = 32'h00228293;
		prog[ 68] = 32'h02552423;
		prog[ 69] = 32'hFE1FF06F;
		prog[ 70] = 32'hBAD002B7; /* 0x118: fail_3 */
		prog[ 71] = 32'h00328293;
		prog[ 72] = 32'h02552423;
		prog[ 73] = 32'hFD1FF06F;
		prog[ 74] = 32'hBAD002B7; /* 0x128: fail_4 */
		prog[ 75] = 32'h00428293;
		prog[ 76] = 32'h02552423;
		prog[ 77] = 32'hFC1FF06F;
		prog[ 78] = 32'hBAD002B7; /* 0x138: fail_5 */
		prog[ 79] = 32'h00528293;
		prog[ 80] = 32'h02552423;
		prog[ 81] = 32'hFB1FF06F;
		prog[ 82] = 32'hBAD002B7; /* 0x148: fail_6 */
		prog[ 83] = 32'h00628293;
		prog[ 84] = 32'h02552423;
		prog[ 85] = 32'hFA1FF06F;
		prog[ 86] = 32'hBAD002B7; /* 0x158: fail_7 */
		prog[ 87] = 32'h00728293;
		prog[ 88] = 32'h02552423;
		prog[ 89] = 32'hF91FF06F;
		prog[ 90] = 32'h342022F3; /* 0x168: trap_handler: csrr t0, mcause */
		prog[ 91] = 32'h00500313; /* 0x16C: li t1, 5 */
		prog[ 92] = 32'h00629463; /* 0x170: bne t0, 5, trap_chk_st */
		prog[ 93] = 32'h00190913; /* 0x174: addi s2, s2, 1 */
		prog[ 94] = 32'h00700313; /* 0x178: li t1, 7 */
		prog[ 95] = 32'h00629463; /* 0x17C: bne t0, 7, trap_ret */
		prog[ 96] = 32'h00198993; /* 0x180: addi s3, s3, 1 */
		prog[ 97] = 32'h341022F3; /* 0x184: csrr t0, mepc */
		prog[ 98] = 32'h00428293; /* 0x188: addi t0, t0, 4 */
		prog[ 99] = 32'h34129073; /* 0x18C: csrw mepc, t0 */
		prog[100] = 32'h30200073; /* 0x190: mret */

		/* Release board reset and wait for MMCM lock + DDR4 calib */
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

		/* 1. Verify JTAG magic & DDR4 cal_done */
		jtag_cmd(8'h00, 32'd0, jf, jd);
		jtag_cmd(8'h00, 32'd0, jf, jd);
		if (jd !== 32'h4D50_4A31 || !jf[1] || !jf[7]) begin
			$display("FAIL [jtag_id]: flags=%02x data=%08x (expected MPJ1 + cal_done)", jf, jd);
			$fatal(1, "JTAG ID mismatch");
		end
		$display("INFO: JTAG USER3 online (ID=%08x flags=%02x)", jd, jf);

		/* 2. Hold CPU in reset, enable boot_ddr, load RV64 program to DDR4 @ 0x0 */
		jtag_cmd(8'h02, 32'h0000_000F, jf, jd); /* cpu_hold_rst=1, clr_uart=1, clr_err=1, boot_ddr=1 */
		jtag_cmd(8'h01, 32'h0000_0000, jf, jd); /* SET_ADDR = 0x0000_0000 (DDR4 base) */
		for (idx = 0; idx < 101; idx = idx + 1) begin
			jtag_cmd(8'h03, prog[idx], jf, jd); /* WRITE32 */
			jtag_wait_ready(jf, jd);
		end

		/* Read back word 0 and word 100 via JTAG to verify DDR4 path */
		jtag_cmd(8'h01, 32'h0000_0000, jf, jd);
		jtag_cmd(8'h04, 32'd0, jf, jd); /* READ32 */
		jtag_wait_ready(jf, jd);
		jtag_cmd(8'h05, 32'd0, jf, jd); /* GET_DATA */
		jtag_cmd(8'h00, 32'd0, jf, jd);
		if (jd !== prog[0]) begin
			$display("FAIL [jtag_ddr_rd0]: got %08x expected %08x", jd, prog[0]);
			$fatal(1, "JTAG DDR4 readback mismatch");
		end
		jtag_cmd(8'h01, 32'd100 * 32'd4, jf, jd);
		jtag_cmd(8'h04, 32'd0, jf, jd);
		jtag_wait_ready(jf, jd);
		jtag_cmd(8'h05, 32'd0, jf, jd);
		jtag_cmd(8'h00, 32'd0, jf, jd);
		if (jd !== prog[100]) begin
			$display("FAIL [jtag_ddr_rd100]: got %08x expected %08x", jd, prog[100]);
			$fatal(1, "JTAG DDR4 readback mismatch");
		end
		$display("INFO: JTAG loaded & verified 101 RV64 instructions in DDR4");

		/* 3. Release CPU reset (boot_ddr=1, cpu_hold_rst=0) */
		jtag_cmd(8'h02, 32'h0000_0008, jf, jd);

		/* 4. Wait for CPU to send "OK\n" over UART0 (captured by JTAG snoop) */
		wait_cyc = 0;
		jd = 32'd0;
		while (jd[11:0] < 12'd3 && wait_cyc < 4000) begin
			jtag_cmd(8'h08, 32'd0, jf, jd); /* UART_STAT */
			jtag_cmd(8'h05, 32'd0, jf, jd); /* GET_DATA */
			jtag_cmd(8'h00, 32'd0, jf, jd);
			wait_cyc = wait_cyc + 1;
		end
		if (jd[11:0] < 12'd3) begin
			$display("FAIL [uart_tx_snoop]: timeout (uart_count=%0d, scratch0=%08x, eth_rd=%0d, eth_wr=%0d)",
			         jd[11:0], dut.u_sysregs.scratch0, eth_rd_slverr, eth_wr_slverr);
			$fatal(1, "UART TX snoop timeout");
		end

		/* Pop "OK\n" from JTAG UART TX capture FIFO */
		jtag_cmd(8'h06, 32'd0, jf, jd); /* UART_POP4 */
		jtag_wait_ready(jf, jd);
		jtag_cmd(8'h05, 32'd0, jf, jd); /* GET_DATA */
		jtag_cmd(8'h00, 32'd0, jf, jd);
		if (jd[23:0] !== 24'h0A_4B_4F) begin
			$display("FAIL [uart_tx_bytes]: got %06x expected 0A4B4F ('OK\\n')", jd[23:0]);
			$fatal(1, "UART TX content mismatch");
		end
		$display("INFO: UART0 TX snoop verified ('OK\\n')");

		/* 5. Inject 0x5A into UART0 RX via JTAG UART_RX_PUSH */
		jtag_cmd(8'h07, 32'h0000_005A, jf, jd);

		/* 6. Wait for CPU PASS marker in SysRegs.SCRATCH0 (0xCAFE_BABE) */
		wait_cyc = 0;
		while (dut.u_sysregs.scratch0 !== 32'hCAFE_BABE && wait_cyc < 50000) begin
			@(posedge dut.periph_clk);
			if (dut.u_sysregs.scratch0[31:12] == 20'hBAD00) begin
				$display("FAIL [cpu_prog]: CPU reported fail code %08x", dut.u_sysregs.scratch0);
				$fatal(1, "CPU test program failed");
			end
			wait_cyc = wait_cyc + 1;
		end
		if (dut.u_sysregs.scratch0 !== 32'hCAFE_BABE) begin
			$display("FAIL [cpu_done]: timeout waiting for 0xCAFEBABE (scratch0=%08x)",
			         dut.u_sysregs.scratch0);
			$fatal(1, "CPU completion timeout");
		end

		/* 7. Final assertions */
		if (eth_rd_slverr != 3 || eth_wr_slverr != 3) begin
			$display("FAIL [eth_slverr]: rd=%0d wr=%0d (expected 3/3)", eth_rd_slverr, eth_wr_slverr);
			$fatal(1, "ETH SLVERR count mismatch");
		end
		if (sd_clk_edges < 80) begin
			$display("FAIL [sdio_clks]: sd_clk_edges=%0d (expected >= 80)", sd_clk_edges);
			$fatal(1, "SDIO clock count too low");
		end
		if (eth_pin_errs != 0 || eth_bus_errs != 0) begin
			$display("FAIL [eth_isolation]: pin_errs=%0d bus_errs=%0d", eth_pin_errs, eth_bus_errs);
			$fatal(1, "ETH isolation violation");
		end

		$display("PASS mp_noeth_top_tb (eth_rd_slverr=%0d eth_wr_slverr=%0d sd_clk_edges=%0d eth_pin_errs=0 eth_bus_errs=0)",
		         eth_rd_slverr, eth_wr_slverr, sd_clk_edges);
		$finish;
	end
endmodule

`default_nettype wire
