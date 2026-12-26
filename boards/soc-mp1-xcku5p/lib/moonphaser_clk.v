/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * moonphaser_clk: Clock & reset generation for Moonphaser SoC v1 on
 * HamGeek XCKU5P (xcku5p-ffvb676-2-i).
 *
 * Inputs:
 *   - sys_clk (50 MHz single-ended LVCMOS18, pin E18) -> IBUF -> BUFG -> 2x MMCME4_BASE
 *   - ddr4_clk_p/n (100 MHz differential DIFF_SSTL12, pins T24/U24) -> IBUFDS ->
 *     ref_ibuf (directly drives DDR4 c0_sys_clk_i) + BUFG ref_clk
 *
 * MMCMs (integer dividers, VCO in 800-1600 MHz per UG572):
 *   mmcm_soc (VCO = 50 MHz * 24 = 1200 MHz):
 *     CLKOUT0 (/4)  -> gpu_clk    = 300.0 MHz (configurable via GPU_DIVIDE)
 *     CLKOUT1 (/6)  -> cpu_clk    = 200.0 MHz (configurable via CPU_DIVIDE)
 *     CLKOUT2 (/12) -> periph_clk = 100.0 MHz (configurable via PER_DIVIDE; UART / SDIO / ETH regs / SysRegs / XBar)
 *   mmcm_px_eth (VCO = 50 MHz * 30 = 1500 MHz):
 *     CLKOUT1 (/60) -> pclk        = 25.0 MHz  (HDMI0 640x480@60 pixel clock)
 *     CLKOUT2 (/12) -> eth_gtx_clk = 125.0 MHz (RTL8211EG GMII TX clock)
 *     CLKOUT3 (/12) -> pclk_5x     = 125.0 MHz (HDMI0 5x TMDS DDR serializer clock)
 */

`timescale 1ns / 1ps
`default_nettype none

module moonphaser_clk #(
	parameter real    SOC_VCO_MULT = 24.000, /* 50 MHz * 24 = 1200 MHz */
	parameter real    GPU_DIVIDE   = 4.000,  /* 1200 / 4  = 300 MHz */
	parameter integer CPU_DIVIDE   = 6,      /* 1200 / 6  = 200 MHz */
	parameter integer PER_DIVIDE   = 12      /* 1200 / 12 = 100 MHz */
) (
	input  wire sys_clk,
	input  wire ddr4_clk_p,
	input  wire ddr4_clk_n,
	input  wire cpu_reset,

	output wire gpu_clk,
	output wire gpu_rst_n,
	output wire cpu_clk,
	output wire cpu_rst_n,
	output wire periph_clk,
	output wire periph_rst_n,
	output wire eth_gtx_clk,
	output wire eth_gtx_rst_n,
	output wire pclk,
	output wire pclk_5x,
	output wire prst_n,
	output wire ref_ibuf,
	output wire ref_clk,
	output wire ref_rst_n,
	output wire mmcm_locked
);
	wire sys_ibuf, sys_bufg;
	wire soc_fb_out, soc_fb_in, soc_locked;
	wire px_fb_out, px_fb_in, px_locked;
	wire gpu_raw, cpu_raw, per_raw, px_raw, gtx_raw, px5_raw;

	IBUF sys_buf (.I(sys_clk), .O(sys_ibuf));
	BUFG sys_bufg_i (.I(sys_ibuf), .O(sys_bufg));

	(* clock_buffer_type = "none" *) wire ddr4_ibuf;
	IBUFDS ddr4_buf (.I(ddr4_clk_p), .IB(ddr4_clk_n), .O(ddr4_ibuf));
	assign ref_ibuf = ddr4_ibuf;
	BUFG ref_bufg (.I(ddr4_ibuf), .O(ref_clk));

	MMCME4_BASE #(
		.BANDWIDTH("OPTIMIZED"),
		.CLKIN1_PERIOD(20.000),
		.DIVCLK_DIVIDE(1),
		.CLKFBOUT_MULT_F(SOC_VCO_MULT),
		.CLKOUT0_DIVIDE_F(GPU_DIVIDE),
		.CLKOUT1_DIVIDE(CPU_DIVIDE),
		.CLKOUT2_DIVIDE(PER_DIVIDE),
		.STARTUP_WAIT("FALSE")
	) mmcm_soc (
		.CLKIN1(sys_bufg),
		.CLKFBIN(soc_fb_in),
		.RST(cpu_reset),
		.PWRDWN(1'b0),
		.CLKFBOUT(soc_fb_out),
		.CLKFBOUTB(),
		.CLKOUT0(gpu_raw),
		.CLKOUT0B(),
		.CLKOUT1(cpu_raw),
		.CLKOUT1B(),
		.CLKOUT2(per_raw),
		.CLKOUT2B(),
		.CLKOUT3(),
		.CLKOUT3B(),
		.CLKOUT4(),
		.CLKOUT5(),
		.CLKOUT6(),
		.LOCKED(soc_locked)
	);

	MMCME4_BASE #(
		.BANDWIDTH("OPTIMIZED"),
		.CLKIN1_PERIOD(20.000),
		.DIVCLK_DIVIDE(1),
		.CLKFBOUT_MULT_F(30.000),
		.CLKOUT0_DIVIDE_F(60.000),
		.CLKOUT1_DIVIDE(60),
		.CLKOUT2_DIVIDE(12),
		.CLKOUT3_DIVIDE(12),
		.STARTUP_WAIT("FALSE")
	) mmcm_px_eth (
		.CLKIN1(sys_bufg),
		.CLKFBIN(px_fb_in),
		.RST(cpu_reset),
		.PWRDWN(1'b0),
		.CLKFBOUT(px_fb_out),
		.CLKFBOUTB(),
		.CLKOUT0(),
		.CLKOUT0B(),
		.CLKOUT1(px_raw),
		.CLKOUT1B(),
		.CLKOUT2(gtx_raw),
		.CLKOUT2B(),
		.CLKOUT3(px5_raw),
		.CLKOUT3B(),
		.CLKOUT4(),
		.CLKOUT5(),
		.CLKOUT6(),
		.LOCKED(px_locked)
	);

	BUFG soc_fb_bufg (.I(soc_fb_out), .O(soc_fb_in));
	BUFG px_fb_bufg  (.I(px_fb_out),  .O(px_fb_in));
	BUFG gpu_bufg    (.I(gpu_raw),    .O(gpu_clk));
	BUFG cpu_bufg    (.I(cpu_raw),    .O(cpu_clk));
	BUFG per_bufg    (.I(per_raw),    .O(periph_clk));
	BUFG px_bufg     (.I(px_raw),     .O(pclk));
	BUFG gtx_bufg    (.I(gtx_raw),    .O(eth_gtx_clk));
	BUFG px5_bufg    (.I(px5_raw),    .O(pclk_5x));

	assign mmcm_locked = soc_locked && px_locked;

	/* Synchronized active-low resets with replicable root pipeline FFs */
	wire soc_raw_n = !cpu_reset && soc_locked;
	wire px_raw_n  = !cpu_reset && px_locked;
	wire all_raw_n = !cpu_reset && mmcm_locked;

	wire gpu_sync_n, cpu_sync_n, per_sync_n, gtx_sync_n;
	am_sync sync_gpu (.clk(gpu_clk),     .rst_n(soc_raw_n), .d(1'b1), .q(gpu_sync_n));
	am_sync sync_cpu (.clk(cpu_clk),     .rst_n(all_raw_n), .d(1'b1), .q(cpu_sync_n));
	am_sync sync_per (.clk(periph_clk),  .rst_n(all_raw_n), .d(1'b1), .q(per_sync_n));
	am_sync sync_gtx (.clk(eth_gtx_clk), .rst_n(px_raw_n),  .d(1'b1), .q(gtx_sync_n));
	am_sync sync_px  (.clk(pclk),        .rst_n(px_raw_n),  .d(1'b1), .q(prst_n));
	am_sync sync_ref (.clk(ref_clk),     .rst_n(!cpu_reset),.d(1'b1), .q(ref_rst_n));

	(* max_fanout = 64 *) reg gpu_rst_pipe = 1'b0;
	always @(posedge gpu_clk or negedge soc_raw_n) begin
		if (!soc_raw_n) gpu_rst_pipe <= 1'b0;
		else            gpu_rst_pipe <= gpu_sync_n;
	end
	assign gpu_rst_n = gpu_rst_pipe;

	(* max_fanout = 64 *) reg cpu_rst_pipe = 1'b0;
	always @(posedge cpu_clk or negedge all_raw_n) begin
		if (!all_raw_n) cpu_rst_pipe <= 1'b0;
		else            cpu_rst_pipe <= cpu_sync_n;
	end
	assign cpu_rst_n = cpu_rst_pipe;

	(* max_fanout = 64 *) reg per_rst_pipe = 1'b0;
	always @(posedge periph_clk or negedge all_raw_n) begin
		if (!all_raw_n) per_rst_pipe <= 1'b0;
		else            per_rst_pipe <= per_sync_n;
	end
	assign periph_rst_n = per_rst_pipe;

	(* max_fanout = 64 *) reg gtx_rst_pipe = 1'b0;
	always @(posedge eth_gtx_clk or negedge px_raw_n) begin
		if (!px_raw_n) gtx_rst_pipe <= 1'b0;
		else           gtx_rst_pipe <= gtx_sync_n;
	end
	assign eth_gtx_rst_n = gtx_rst_pipe;
endmodule

`default_nettype wire
