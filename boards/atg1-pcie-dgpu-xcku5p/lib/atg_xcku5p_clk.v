/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_xcku5p_clk: Clock and reset generation for the HamGeek XCKU5P
 * (xcku5p-ffvb676-2-i).
 *
 * Inputs:
 *   - sys_clk (50 MHz single-ended LVCMOS18, pin E18) -> IBUF -> MMCME4_BASE
 *   - ddr4_clk_p/n (100 MHz differential DIFF_SSTL12, pins T24/U24) -> IBUFDS ->
 *     ref_ibuf (feeds DDR4 c0_sys_clk_i directly) and BUFG ref_clk; only with
 *     CFG_BOARD_LOCAL_DRAM (the DDR4).  Without it there are no such ports and
 *     ref_ibuf, ref_clk and ref_rst_n are 0: Bank 65 then holds only the
 *     LVDS HDMI outputs.
 *
 * Two MMCME4_BASEs, each fed by sys_clk through one BUFG (the two may sit in
 * different clock regions), so that each runs at a high VCO with integer
 * dividers (UG572: least jitter):
 *   mmcm_g  (VCO = 50 MHz * VCO_MULT, default 28.000 -> 1400 MHz):
 *     CLKOUT0: VCO / GCLK_DIVIDE -> gclk (default 4.000 -> 350.0 MHz)
 *   mmcm_px (VCO = 50 MHz * 30 = 1500 MHz):
 *     CLKOUT1: 1500 / 60 -> 25.00 MHz (640x480 pixel clock)
 *     CLKOUT3: 1500 / 12 -> 125.00 MHz (640x480 5x TMDS DDR clock)
 * The core and pixel clocks are asynchronous groups (the board XDC), so
 * nothing needs them from one MMCM.  The VCOs must stay in 800-1600 MHz.
 * The DVI output has the one 640x480@60 mode (DC_FIXED_VGA), so the pixel
 * clocks are plain BUFGs (no 720p clocks, no BUFGMUX).
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

module atg_xcku5p_clk #(
	parameter real GCLK_DIVIDE = 4.000,	/* mmcm_g's VCO / GCLK_DIVIDE (1400 / 4 = 350 MHz) */
	parameter real VCO_MULT = 28.000	/* 50 MHz * VCO_MULT = mmcm_g's VCO */
) (
	input wire sys_clk,
`ifdef CFG_BOARD_LOCAL_DRAM
	input wire ddr4_clk_p,
	input wire ddr4_clk_n,
`endif
	input wire cpu_reset,
	input wire ext_rst_n,
	output wire gclk,
	output wire grst_n,
	output wire ref_ibuf,
	output wire ref_clk,
	output wire ref_rst_n,
	output wire pclk,
	output wire pclk_5x,
	output wire prst_n
);
	wire sys_ibuf, sys_bufg;
	wire clkfb_out, clkfb_in, mmcm_locked;
	wire pxfb_out, pxfb_in, px_locked;
	wire g_out, px_a, px5_a;

	IBUF sys_buf (.I(sys_clk), .O(sys_ibuf));
	BUFG sys_bufg_i (.I(sys_ibuf), .O(sys_bufg));
`ifdef CFG_BOARD_LOCAL_DRAM
	(* clock_buffer_type = "none" *) wire ddr4_ibuf;
	IBUFDS ddr4_buf (.I(ddr4_clk_p), .IB(ddr4_clk_n), .O(ddr4_ibuf));
	assign ref_ibuf = ddr4_ibuf;
	BUFG ref_bufg (.I(ddr4_ibuf), .O(ref_clk));
`else
	assign ref_ibuf = 1'b0;
	assign ref_clk = 1'b0;
`endif

	MMCME4_BASE #(
		.BANDWIDTH("OPTIMIZED"),
		.CLKIN1_PERIOD(20.000),
		.DIVCLK_DIVIDE(1),
		.CLKFBOUT_MULT_F(VCO_MULT),
		.CLKOUT0_DIVIDE_F(GCLK_DIVIDE),
		.STARTUP_WAIT("FALSE")
	) mmcm_g (
		.CLKIN1(sys_bufg),
		.CLKFBIN(clkfb_in),
		.RST(cpu_reset),
		.PWRDWN(1'b0),
		.CLKFBOUT(clkfb_out),
		.CLKFBOUTB(),
		.CLKOUT0(g_out),
		.CLKOUT0B(),
		.CLKOUT1(),
		.CLKOUT1B(),
		.CLKOUT2(),
		.CLKOUT2B(),
		.CLKOUT3(),
		.CLKOUT3B(),
		.CLKOUT4(),
		.CLKOUT5(),
		.CLKOUT6(),
		.LOCKED(mmcm_locked)
	);

	MMCME4_BASE #(
		.BANDWIDTH("OPTIMIZED"),
		.CLKIN1_PERIOD(20.000),
		.DIVCLK_DIVIDE(1),
		.CLKFBOUT_MULT_F(30.000),
		.CLKOUT0_DIVIDE_F(60.000),
		.CLKOUT1_DIVIDE(60),
		.CLKOUT3_DIVIDE(12),
		.STARTUP_WAIT("FALSE")
	) mmcm_px (
		.CLKIN1(sys_bufg),
		.CLKFBIN(pxfb_in),
		.RST(cpu_reset),
		.PWRDWN(1'b0),
		.CLKFBOUT(pxfb_out),
		.CLKFBOUTB(),
		.CLKOUT0(),
		.CLKOUT0B(),
		.CLKOUT1(px_a),
		.CLKOUT1B(),
		.CLKOUT2(),
		.CLKOUT2B(),
		.CLKOUT3(px5_a),
		.CLKOUT3B(),
		.CLKOUT4(),
		.CLKOUT5(),
		.CLKOUT6(),
		.LOCKED(px_locked)
	);

	BUFG fb_bufg (.I(clkfb_out), .O(clkfb_in));
	BUFG pxfb_bufg (.I(pxfb_out), .O(pxfb_in));
	BUFG g_bufg (.I(g_out), .O(gclk));
	BUFG px_bufg (.I(px_a), .O(pclk));
	BUFG px5_bufg (.I(px5_a), .O(pclk_5x));

	wire grst_sync_n;
	wire grst_raw_n = !cpu_reset && mmcm_locked && ext_rst_n;
	am_sync sync_g (.clk(gclk), .rst_n(grst_raw_n), .d(1'b1), .q(grst_sync_n));

	/*
	 * Replicable reset root for non-GPU board infrastructure; ASYNC_REG on
	 * am_sync prevents Vivado from duplicating sync_g/s2_reg directly.
	 */
	(* max_fanout = 64 *) reg grst_pipe = 1'b0;
	always @(posedge gclk or negedge grst_raw_n) begin
		if (!grst_raw_n)
			grst_pipe <= 1'b0;
		else
			grst_pipe <= grst_sync_n;
	end
	assign grst_n = grst_pipe;

`ifdef CFG_BOARD_LOCAL_DRAM
	am_sync sync_ref (.clk(ref_clk), .rst_n(!cpu_reset && ext_rst_n), .d(1'b1), .q(ref_rst_n));
`else
	assign ref_rst_n = 1'b0;
`endif
	am_sync sync_p (.clk(pclk), .rst_n(!cpu_reset && px_locked && ext_rst_n), .d(1'b1), .q(prst_n));
endmodule

`default_nettype wire
