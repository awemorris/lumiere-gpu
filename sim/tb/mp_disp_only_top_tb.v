/*
 * Moonphaser SoC v1 — Display-Only Board Top-Level Integration Testbench
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

`timescale 1ns / 1ps
`default_nettype none

/* verilator lint_off UNUSEDSIGNAL */
/* verilator lint_off UNUSEDPARAM */
/* verilator lint_off DECLFILENAME */
/* verilator lint_off SYNCASYNCNET */
/* verilator lint_off BLKSEQ */

module IBUF (input wire I, output wire O); assign O = I; endmodule
module IBUFDS (input wire I, input wire IB, output wire O); assign O = I; endmodule
module BUFG (input wire I, output wire O); assign O = I; endmodule
module OBUFDS (input wire I, output wire O, output wire OB); assign O = I; assign OB = ~I; endmodule

module LUT5 #(parameter [31:0] INIT = 32'h0) (
	output wire O, input wire I0, input wire I1, input wire I2, input wire I3, input wire I4
);
	assign O = INIT[{I4, I3, I2, I1, I0}];
endmodule

module LUT6 #(parameter [63:0] INIT = 64'h0) (
	output wire O, input wire I0, input wire I1, input wire I2, input wire I3, input wire I4, input wire I5
);
	assign O = INIT[{I5, I4, I3, I2, I1, I0}];
endmodule

module ODDRE1 #(
	parameter [0:0] IS_C_INVERTED  = 1'b0,
	parameter [0:0] IS_D1_INVERTED = 1'b0,
	parameter [0:0] IS_D2_INVERTED = 1'b0,
	parameter [0:0] SRVAL          = 1'b0
) (output wire Q, input wire C, input wire D1, input wire D2, input wire SR);
	assign Q = SR ? SRVAL : (C ? D1 : D2);
endmodule

/*
 * Dual-mode MMCME4_BASE behavioral model for moonphaser_clk:
 *   - CLKFBOUT_MULT_F == 24.0 (mmcm_soc):
 *       CLKOUT0 = 300 MHz (gpu_clk, 3.333 ns)
 *       CLKOUT1 = 200 MHz (cpu_clk, 5.000 ns)
 *       CLKOUT2 = 100 MHz (periph_clk, 10.000 ns)
 *   - CLKFBOUT_MULT_F == 30.0 (mmcm_px_eth):
 *       CLKOUT1 =  25 MHz (pclk, 40.000 ns, phase-locked 1:5 to pclk_5x)
 *       CLKOUT2 = 125 MHz (eth_gtx_clk, 8.000 ns)
 *       CLKOUT3 = 125 MHz (pclk_5x, 8.000 ns)
 */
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
	input  wire CLKIN1, input wire CLKFBIN, input wire RST, input wire PWRDWN,
	output wire CLKFBOUT, output wire CLKFBOUTB,
	output wire CLKOUT0, output wire CLKOUT0B,
	output wire CLKOUT1, output wire CLKOUT1B,
	output wire CLKOUT2, output wire CLKOUT2B,
	output wire CLKOUT3, output wire CLKOUT3B,
	output wire CLKOUT4, output wire CLKOUT5, output wire CLKOUT6,
	output reg  LOCKED
);
	reg c_gpu = 1'b0;
	reg c_cpu = 1'b0;
	reg c_per = 1'b0;
	reg c_125 = 1'b0;
	reg c_25  = 1'b0;
	reg [2:0] div5_cnt = 3'd0;
	reg [3:0] lock_cnt = 4'd0;

	/* 600 MHz base for mmcm_soc (/2 -> 300 MHz, /3 -> 200 MHz, /6 -> 100 MHz) */
	always #1.667 c_gpu = ~c_gpu;
	always #2.500 c_cpu = ~c_cpu;
	always @(posedge c_cpu) c_per <= ~c_per;

	/* 125 MHz base for mmcm_px_eth, exact 5:1 divide for 25 MHz pclk */
	always #4.000 c_125 = ~c_125;
	always @(posedge c_125 or negedge c_125) begin
		if (div5_cnt == 3'd4) begin
			div5_cnt <= 3'd0;
			c_25 <= ~c_25;
		end else begin
			div5_cnt <= div5_cnt + 3'd1;
		end
	end

	always @(posedge c_per or posedge RST) begin
		if (RST) begin
			lock_cnt <= 4'd0;
			LOCKED   <= 1'b0;
		end else if (lock_cnt < 4'd8) begin
			lock_cnt <= lock_cnt + 4'd1;
			LOCKED   <= 1'b0;
		end else begin
			LOCKED   <= 1'b1;
		end
	end

	wire is_px = (CLKOUT1_DIVIDE == 60);
	assign CLKFBOUT = is_px ? c_25  : c_per;
	assign CLKFBOUTB = ~CLKFBOUT;
	assign CLKOUT0  = is_px ? c_25  : c_gpu;
	assign CLKOUT0B = ~CLKOUT0;
	assign CLKOUT1  = is_px ? c_25  : c_cpu;
	assign CLKOUT1B = ~CLKOUT1;
	assign CLKOUT2  = is_px ? c_125 : c_per;
	assign CLKOUT2B = ~CLKOUT2;
	assign CLKOUT3  = is_px ? c_125 : 1'b0;
	assign CLKOUT3B = ~CLKOUT3;
	assign CLKOUT4  = 1'b0;
	assign CLKOUT5  = 1'b0;
	assign CLKOUT6  = 1'b0;
endmodule

module BSCANE2 #(parameter integer JTAG_CHAIN = 3) (
	output wire CAPTURE, output wire DRCK, output wire RESET, output wire RUNTEST,
	output wire SEL, output wire SHIFT, output wire TCK, output wire TDI,
	output wire TMS, output wire UPDATE, input wire TDO
);
	assign CAPTURE = 1'b0; assign DRCK = 1'b0; assign RESET = 1'b0; assign RUNTEST = 1'b0;
	assign SEL = 1'b0; assign SHIFT = 1'b0; assign TCK = 1'b0; assign TDI = 1'b0;
	assign TMS = 1'b0; assign UPDATE = 1'b0;
endmodule

/*
 * Compact 256-bit AXI4 DDR4 model backing:
 *   - Low  512 KiB: DDR4 offset 0x0000_0000..0x0007_FFFF (CPU 0x8000_0000..0x8007_FFFF)
 *   - High   2 MiB: DDR4 offset 0x3FE0_0000..0x3FFF_FFFF (CPU 0xBFE0_0000..0xBFFF_FFFF)
 */
module atg_xcku5p_ddr4 (
	input  wire         sys_rst,
	input  wire         c0_sys_clk_i,
	output wire         c0_ddr4_ui_clk, output reg c0_ddr4_ui_clk_sync_rst,
	output reg          c0_init_calib_complete,
	input  wire         c0_ddr4_aresetn,
	output wire [16:0]  c0_ddr4_adr, output wire [1:0] c0_ddr4_ba, output wire [0:0] c0_ddr4_bg,
	output wire         c0_ddr4_act_n, output wire c0_ddr4_reset_n,
	output wire [0:0]   c0_ddr4_ck_c, output wire [0:0] c0_ddr4_ck_t,
	output wire [0:0]   c0_ddr4_cke, output wire [0:0] c0_ddr4_cs_n, output wire [0:0] c0_ddr4_odt,
	inout  wire [3:0]   c0_ddr4_dm_dbi_n, inout wire [31:0] c0_ddr4_dq,
	inout  wire [3:0]   c0_ddr4_dqs_c, inout wire [3:0] c0_ddr4_dqs_t,
	input  wire [3:0]   c0_ddr4_s_axi_awid, input wire [29:0] c0_ddr4_s_axi_awaddr,
	input  wire [7:0]   c0_ddr4_s_axi_awlen, input wire [2:0] c0_ddr4_s_axi_awsize,
	input  wire [1:0]   c0_ddr4_s_axi_awburst, input wire [0:0] c0_ddr4_s_axi_awlock,
	input  wire [3:0]   c0_ddr4_s_axi_awcache, input wire [2:0] c0_ddr4_s_axi_awprot,
	input  wire [3:0]   c0_ddr4_s_axi_awqos, input wire c0_ddr4_s_axi_awvalid,
	output wire         c0_ddr4_s_axi_awready,
	input  wire [255:0] c0_ddr4_s_axi_wdata, input wire [31:0] c0_ddr4_s_axi_wstrb,
	input  wire         c0_ddr4_s_axi_wlast, input wire c0_ddr4_s_axi_wvalid,
	output wire         c0_ddr4_s_axi_wready,
	input  wire         c0_ddr4_s_axi_bready, output wire [3:0] c0_ddr4_s_axi_bid,
	output wire [1:0]   c0_ddr4_s_axi_bresp, output wire c0_ddr4_s_axi_bvalid,
	input  wire [3:0]   c0_ddr4_s_axi_arid, input wire [29:0] c0_ddr4_s_axi_araddr,
	input  wire [7:0]   c0_ddr4_s_axi_arlen, input wire [2:0] c0_ddr4_s_axi_arsize,
	input  wire [1:0]   c0_ddr4_s_axi_arburst, input wire [0:0] c0_ddr4_s_axi_arlock,
	input  wire [3:0]   c0_ddr4_s_axi_arcache, input wire [2:0] c0_ddr4_s_axi_arprot,
	input  wire [3:0]   c0_ddr4_s_axi_arqos, input wire c0_ddr4_s_axi_arvalid,
	output wire         c0_ddr4_s_axi_arready,
	input  wire         c0_ddr4_s_axi_rready, output wire [3:0] c0_ddr4_s_axi_rid,
	output wire [255:0] c0_ddr4_s_axi_rdata, output wire [1:0] c0_ddr4_s_axi_rresp,
	output wire         c0_ddr4_s_axi_rlast, output wire c0_ddr4_s_axi_rvalid,
	output wire         dbg_clk, output wire [511:0] dbg_bus
);
	reg ui_clk_r = 1'b0;
	always #1.500 ui_clk_r = ~ui_clk_r; /* 333.33 MHz */
	assign c0_ddr4_ui_clk = ui_clk_r;
	assign dbg_clk = ui_clk_r;
	assign dbg_bus = 512'd0;
	assign c0_ddr4_adr = 17'd0; assign c0_ddr4_ba = 2'd0; assign c0_ddr4_bg = 1'b0;
	assign c0_ddr4_act_n = 1'b1; assign c0_ddr4_reset_n = 1'b1;
	assign c0_ddr4_ck_c = 1'b0; assign c0_ddr4_ck_t = 1'b1;
	assign c0_ddr4_cke = 1'b1; assign c0_ddr4_cs_n = 1'b1; assign c0_ddr4_odt = 1'b0;

	reg [3:0] rst_cnt = 4'd0;
	always @(posedge ui_clk_r or posedge sys_rst) begin
		if (sys_rst) begin
			rst_cnt <= 4'd0; c0_ddr4_ui_clk_sync_rst <= 1'b1; c0_init_calib_complete <= 1'b0;
		end else if (rst_cnt < 4'd8) begin
			rst_cnt <= rst_cnt + 4'd1;
			c0_ddr4_ui_clk_sync_rst <= (rst_cnt < 4'd4);
			c0_init_calib_complete  <= 1'b0;
		end else begin
			c0_ddr4_ui_clk_sync_rst <= 1'b0;
			c0_init_calib_complete  <= 1'b1;
		end
	end

	reg [255:0] mem_lo [0:16383]; /* 512 KiB: 0x0000_0000..0x0007_FFFF */
	reg [255:0] mem_fb [0:65535]; /*   2 MiB: 0x3FE0_0000..0x3FFF_FFFF */

	integer init_i;
	initial begin
		for (init_i = 0; init_i < 16384; init_i = init_i + 1)
			mem_lo[init_i] = 256'd0;
		for (init_i = 0; init_i < 65536; init_i = init_i + 1)
			mem_fb[init_i] = 256'd0;
	end

	reg        w_act, b_val, r_act;
	reg [24:0] w_line, r_line; /* [29:5] */
	reg [7:0]  r_rem;
	reg [3:0]  w_id, r_id;

	wire r_is_fb = (r_line[24:16] == 9'h1FF);
	wire r_is_lo = (r_line[24:14] == 11'd0);
	wire w_is_fb = (w_line[24:16] == 9'h1FF);
	wire w_is_lo = (w_line[24:14] == 11'd0);

	assign c0_ddr4_s_axi_awready = !w_act && !b_val;
	assign c0_ddr4_s_axi_wready  = w_act;
	assign c0_ddr4_s_axi_bid     = w_id;
	assign c0_ddr4_s_axi_bresp   = 2'b00;
	assign c0_ddr4_s_axi_bvalid  = b_val;

	assign c0_ddr4_s_axi_arready = !r_act;
	assign c0_ddr4_s_axi_rid     = r_id;
	assign c0_ddr4_s_axi_rdata   = r_is_fb ? mem_fb[r_line[15:0]] :
	                               r_is_lo ? mem_lo[r_line[13:0]] : 256'd0;
	assign c0_ddr4_s_axi_rresp   = 2'b00;
	assign c0_ddr4_s_axi_rlast   = r_act && (r_rem == 8'd0);
	assign c0_ddr4_s_axi_rvalid  = r_act;

	integer bi;
	always @(posedge ui_clk_r or negedge c0_ddr4_aresetn) begin
		if (!c0_ddr4_aresetn) begin
			w_act <= 1'b0; b_val <= 1'b0; r_act <= 1'b0;
			w_line <= 25'd0; r_line <= 25'd0; r_rem <= 8'd0; w_id <= 4'd0; r_id <= 4'd0;
		end else begin
			if (c0_ddr4_s_axi_awvalid && c0_ddr4_s_axi_awready) begin
				w_act <= 1'b1; w_line <= c0_ddr4_s_axi_awaddr[29:5]; w_id <= c0_ddr4_s_axi_awid;
			end else if (w_act && c0_ddr4_s_axi_wvalid && c0_ddr4_s_axi_wready) begin
				if (w_is_fb) begin
					for (bi = 0; bi < 32; bi = bi + 1)
						if (c0_ddr4_s_axi_wstrb[bi])
							mem_fb[w_line[15:0]][bi*8 +: 8] <= c0_ddr4_s_axi_wdata[bi*8 +: 8];
				end else if (w_is_lo) begin
					for (bi = 0; bi < 32; bi = bi + 1)
						if (c0_ddr4_s_axi_wstrb[bi])
							mem_lo[w_line[13:0]][bi*8 +: 8] <= c0_ddr4_s_axi_wdata[bi*8 +: 8];
				end
				if (c0_ddr4_s_axi_wlast) begin w_act <= 1'b0; b_val <= 1'b1; end
				else w_line <= w_line + 25'd1;
			end
			if (b_val && c0_ddr4_s_axi_bready) b_val <= 1'b0;
			if (c0_ddr4_s_axi_arvalid && c0_ddr4_s_axi_arready) begin
				r_act <= 1'b1; r_line <= c0_ddr4_s_axi_araddr[29:5];
				r_rem <= c0_ddr4_s_axi_arlen; r_id <= c0_ddr4_s_axi_arid;
			end else if (r_act && c0_ddr4_s_axi_rvalid && c0_ddr4_s_axi_rready) begin
				if (r_rem == 8'd0) r_act <= 1'b0;
				else begin r_line <= r_line + 25'd1; r_rem <= r_rem - 8'd1; end
			end
		end
	end
endmodule

module mp_disp_only_top_tb;
	`include "ghci_regs.vh"

	localparam [31:0] CPU_ST_DOORBELL   = 32'h1000_0001;
	localparam [31:0] CPU_ST_SETUP_OK   = 32'h1000_0002;
	localparam [31:0] CPU_ST_RESET_DONE = 32'h1000_0003;
	localparam [31:0] CPU_ST_ROW2_DONE  = 32'h1000_0004;
	localparam [31:0] CPU_ST_STRESS_RUN = 32'h1000_0005;
	localparam [31:0] CPU_ST_PASS       = 32'h600D_0001;

	localparam [31:0] TB_GO_STEP5       = 32'h0000_0100;
	localparam [31:0] TB_GO_STEP6       = 32'h0000_0200;
	localparam [31:0] TB_GO_STEP7       = 32'h0000_0400;
	localparam [31:0] TB_GO_FINISH      = 32'h0000_0800;

	reg sys_clk = 1'b0, ddr4_clk_p = 1'b0, cpu_reset = 1'b1;
	always #10 sys_clk    = ~sys_clk;
	always #5  ddr4_clk_p = ~ddr4_clk_p;
	wire ddr4_clk_n = ~ddr4_clk_p;

	wire [31:0] ddr4_dq;
	wire [3:0]  ddr4_dqs_p, ddr4_dqs_n, ddr4_dm_n;
	wire [16:0] ddr4_addr;
	wire [1:0]  ddr4_ba;
	wire [0:0]  ddr4_bg, ddr4_ck_p, ddr4_ck_n, ddr4_cke, ddr4_cs_n, ddr4_odt;
	wire        ddr4_act_n, ddr4_reset_n;
	wire [7:0]  led;
	wire        fan_pwm, uart_tx, sd_clk, sd_cmd;
	wire [3:0]  sd_dat;
	wire        eth_gtx_clk, eth_tx_en, eth_tx_er, eth_rst_n;
	wire [7:0]  eth_txd;
	wire [2:0]  hdmi_tmds_p, hdmi_tmds_n;
	wire        hdmi_tmds_clk_p, hdmi_tmds_clk_n, hdmi_oe;

	moonphaser_xcku5p_top #(
		.BOOTROM_INIT     (""),
		.ENABLE_PCIERP    (0),
		.ENABLE_GPU       (1),
		.ENABLE_ETH       (0),
		.ENABLE_JTAG_DEBUG(0),
		.CPU_DIVIDE       (6),
		.PER_DIVIDE       (12)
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

	/* --------------------------------------------------------------------
	 * TMDS Decoder (adapted from atg_dc_tmds_tb.v)
	 * -------------------------------------------------------------------- */
	function [7:0] tmds_decode;
		input [9:0] q;
		reg [7:0] d;
		integer j;
		begin
			d = q[9] ? ~q[7:0] : q[7:0];
			tmds_decode[0] = d[0];
			for (j = 1; j < 8; j = j + 1)
				tmds_decode[j] = q[8] ? (d[j] ^ d[j - 1]) : ~(d[j] ^ d[j - 1]);
		end
	endfunction

	function is_ctrl_sym;
		input [9:0] q;
		begin
			is_ctrl_sym = (q == 10'b1101010100) || (q == 10'b0010101011) ||
			              (q == 10'b0101010100) || (q == 10'b1010101011);
		end
	endfunction

	function [1:0] decode_ctrl;
		input [9:0] q;
		begin
			case (q)
			10'b1101010100: decode_ctrl = 2'b00;
			10'b0010101011: decode_ctrl = 2'b01;
			10'b0101010100: decode_ctrl = 2'b10;
			default:        decode_ctrl = 2'b11;
			endcase
		end
	endfunction

	function [23:0] pat1_rgb;
		input integer y;
		input integer x;
		reg [7:0] b, g, r;
		begin
			b = (x * 3 + y * 5 + 8'h11) & 8'hFF;
			g = (x * 7 + y * 11 + 8'h22) & 8'hFF;
			r = (x * 13 + y * 17 + 8'h33) & 8'hFF;
			pat1_rgb = {r, g, b};
		end
	endfunction

	function [23:0] pat2_rgb;
		input integer y;
		input integer x;
		reg [7:0] b, g, r;
		begin
			b = (x * 11 + y * 3 + 8'hA1) & 8'hFF;
			g = (x * 5 + y * 13 + 8'hB2) & 8'hFF;
			r = (x * 17 + y * 7 + 8'hC3) & 8'hFF;
			pat2_rgb = {r, g, b};
		end
	endfunction

	/* --------------------------------------------------------------------
	 * TMDS 10:1 DDR Deserializer + Full-Frame Checker
	 * -------------------------------------------------------------------- */
	reg [9:0] rx_sh [0:2];
	integer   bit_cnt = 0;
	reg       tmds_aligned = 1'b0;
	integer   align_streak = 0;

	reg       frame_locked = 1'b0;
	reg       saw_vsync_low = 1'b0;
	integer   h_cnt = 0;
	integer   v_cnt = 0;
	integer   frame_num = 0;
	reg       row2_updated = 1'b0;
	reg       row2_update_pending = 1'b0;
	reg       mut_flip_bit = 1'b0;

	/* Metrics & error counters */
	reg       doorbell_seen = 1'b0;
	time      doorbell_time_ns = 0;
	reg       first_px_seen = 1'b0;
	time      first_px_time_ns = 0;

	reg       track_b6_fifo = 1'b0;
	integer   b6_fifo_min = 999999;

	integer   err_diff = 0;
	integer   err_geom = 0;
	integer   err_px   = 0;
	integer   underflow_edges = 0;
	reg       prev_uf_tog = 1'b0;

	/* Monitor underflow_toggle on pclk and FIFO min count during B6 */
	always @(posedge dut.pclk) begin
		if (!dut.prst_n) begin
			prev_uf_tog <= 1'b0;
		end else begin
			if (dut.g_gpu.u_gpu.g_dc.g_dc_inst[0].dc.underflow_toggle !== prev_uf_tog) begin
				underflow_edges = underflow_edges + 1;
				prev_uf_tog <= dut.g_gpu.u_gpu.g_dc.g_dc_inst[0].dc.underflow_toggle;
			end
			if (track_b6_fifo && dut.g_gpu.u_gpu.g_dc.g_dc_inst[0].dc.tgen.de) begin
				if (integer'(dut.g_gpu.u_gpu.g_dc.g_dc_inst[0].dc.px_fifo_count) < b6_fifo_min)
					b6_fifo_min = integer'(dut.g_gpu.u_gpu.g_dc.g_dc_inst[0].dc.px_fifo_count);
			end
		end
	end

	/* Capture doorbell timestamp (exact periph_clk write to GHCI_RING_WPTR) */
	always @(posedge dut.periph_clk) begin
		if (!doorbell_seen && dut.u_sysregs.scratch0 == CPU_ST_DOORBELL) begin
			if (dut.pg_awvalid && dut.pg_awready && (dut.pg_awaddr == GHCI_REG_RING_WPTR)) begin
				doorbell_seen = 1'b1;
				doorbell_time_ns = $time;
			end
		end
	end

	/* Sample serialized HDMI TMDS pins on both edges of pclk_5x */
	always @(posedge dut.pclk_5x or negedge dut.pclk_5x) begin
		#1;
		if (dut.prst_n) begin
			if ((hdmi_tmds_n !== ~hdmi_tmds_p) || (hdmi_tmds_clk_n !== ~hdmi_tmds_clk_p) || (hdmi_oe !== 1'b1)) begin
				err_diff = err_diff + 1;
			end

			rx_sh[0] = {hdmi_tmds_p[0], rx_sh[0][9:1]};
			rx_sh[1] = {hdmi_tmds_p[1], rx_sh[1][9:1]};
			rx_sh[2] = {hdmi_tmds_p[2], rx_sh[2][9:1]};

			if (!tmds_aligned) begin
				if (is_ctrl_sym(rx_sh[0]) && (rx_sh[1] == 10'b1101010100) && (rx_sh[2] == 10'b1101010100)) begin
					align_streak = align_streak + 1;
					if (align_streak >= 1) begin
						tmds_aligned = 1'b1;
						bit_cnt = 0;
					end
				end else begin
					align_streak = 0;
				end
			end else begin
				bit_cnt = bit_cnt + 1;
				if (bit_cnt == 10) begin
					bit_cnt = 0;
					begin : sym_check
						reg sym_ctrl, sym_de, sym_hs, sym_vs;
						reg [1:0] cc;
						reg [23:0] got_rgb, exp_rgb;
						reg exp_de, exp_hs, exp_vs;

						sym_ctrl = is_ctrl_sym(rx_sh[0]) &&
						           (rx_sh[1] == 10'b1101010100) &&
						           (rx_sh[2] == 10'b1101010100);
						if (sym_ctrl) begin
							cc = decode_ctrl(rx_sh[0]);
							sym_de = 1'b0;
							sym_hs = cc[0];
							sym_vs = cc[1];
							got_rgb = 24'd0;
						end else begin
							sym_de = 1'b1;
							sym_hs = 1'b1;
							sym_vs = 1'b1;
							got_rgb = {tmds_decode(rx_sh[2]), tmds_decode(rx_sh[1]), tmds_decode(rx_sh[0])};
						end

						if (!frame_locked) begin
							if (sym_ctrl && !sym_vs)
								saw_vsync_low = 1'b1;
							if (saw_vsync_low && sym_de) begin
								frame_locked = 1'b1;
								h_cnt = 0;
								v_cnt = 0;
								frame_num = 1;
								if (!first_px_seen) begin
									exp_rgb = pat1_rgb(0, 0);
									if (got_rgb == exp_rgb) begin
										first_px_seen = 1'b1;
										first_px_time_ns = $time;
									end
								end
							end
						end

						if (frame_locked) begin
							exp_de = (h_cnt < 640) && (v_cnt < 480);
							exp_hs = !((h_cnt >= 656) && (h_cnt < 752));
							exp_vs = !((v_cnt >= 490) && (v_cnt < 492));

							if (sym_de !== exp_de || sym_hs !== exp_hs || sym_vs !== exp_vs) begin
								err_geom = err_geom + 1;
								if (err_geom <= 10)
									$display("FAIL geom frame=%0d y=%0d x=%0d got(de=%b hs=%b vs=%b) exp(de=%b hs=%b vs=%b)",
									         frame_num, v_cnt, h_cnt, sym_de, sym_hs, sym_vs, exp_de, exp_hs, exp_vs);
							end

							if (exp_de && sym_de) begin
								if (row2_updated && v_cnt == 2)
									exp_rgb = pat2_rgb(v_cnt, h_cnt);
								else
									exp_rgb = pat1_rgb(v_cnt, h_cnt);

								if (mut_flip_bit && frame_num == 1 && v_cnt == 0 && h_cnt == 0)
									exp_rgb = exp_rgb ^ 24'h000001;

								if (!first_px_seen && v_cnt == 0 && h_cnt == 0 && got_rgb == exp_rgb) begin
									first_px_seen = 1'b1;
									first_px_time_ns = $time;
								end

								if (got_rgb !== exp_rgb) begin
									err_px = err_px + 1;
									if (err_px <= 10)
										$display("FAIL pixel frame=%0d y=%0d x=%0d got=%06x exp=%06x",
										         frame_num, v_cnt, h_cnt, got_rgb, exp_rgb);
								end
							end

							if (h_cnt == 799) begin
								h_cnt = 0;
								if (v_cnt == 524) begin
									v_cnt = 0;
									frame_num = frame_num + 1;
									if (row2_update_pending) begin
										row2_updated = 1'b1;
										row2_update_pending = 1'b0;
									end
								end else begin
									v_cnt = v_cnt + 1;
								end
							end else begin
								h_cnt = h_cnt + 1;
							end
						end
					end
				end
			end
		end
	end

	/* --------------------------------------------------------------------
	 * Main Test Orchestration (B1..B6 + 5 Mutations)
	 * -------------------------------------------------------------------- */
	reg [31:0] prog [0:4095];
	integer i, y, x, line_idx, word_in_line, cyc;
	string hex_file, mut_str;
	reg [31:0] mut_bits;
	integer f_target;

	function is_cpu_row;
		input integer row;
		begin
			is_cpu_row = (row == 0) || (row == 1) || (row == 2) || (row == 3) ||
			             (row == 239) || (row == 240) || (row == 478) || (row == 479);
		end
	endfunction

	task wait_cpu_status;
		input [31:0] want;
		input integer max_per_cycles;
		input [8*32-1:0] label;
		integer c;
		begin
			c = 0;
			while (dut.u_sysregs.scratch0 !== want &&
			       (dut.u_sysregs.scratch0 & 32'hFFF0_0000) !== 32'hBAD0_0000 &&
			       c < max_per_cycles) begin
				@(posedge dut.periph_clk);
				c = c + 1;
			end
			if (dut.u_sysregs.scratch0 !== want) begin
				$display("FAIL mp_disp_only_top_tb (%0s): scratch0=%08x want=%08x (cycles=%0d)",
				         label, dut.u_sysregs.scratch0, want, c);
				$fatal(1, "cpu status failure");
			end
		end
	endtask

	task wait_frame_reach;
		input integer target_frame;
		input integer max_pclk;
		input [8*32-1:0] label;
		integer c;
		begin
			c = 0;
			while (frame_num < target_frame && c < max_pclk) begin
				@(posedge dut.pclk);
				c = c + 1;
				if ((dut.u_sysregs.scratch0 & 32'hFFF0_0000) === 32'hBAD0_0000) begin
					$display("FAIL mp_disp_only_top_tb (%0s): CPU reported fail %08x",
					         label, dut.u_sysregs.scratch0);
					$fatal(1, "cpu error during frame wait");
				end
			end
			if (frame_num < target_frame) begin
				$display("FAIL mp_disp_only_top_tb (%0s): timeout waiting for frame %0d (at frame=%0d aligned=%b locked=%b)",
				         label, target_frame, frame_num, tmds_aligned, frame_locked);
				$fatal(1, "frame timeout");
			end
		end
	endtask

	initial begin
		for (i = 0; i < 4096; i = i + 1)
			prog[i] = 32'h0000_0013;

		if (!$value$plusargs("hex=%s", hex_file)) begin
			$display("FAIL: +hex=<path> required");
			$fatal(1, "missing +hex");
		end
		$readmemh(hex_file, prog);

		mut_bits = 32'd0;
		mut_str  = "none";
		if ($value$plusargs("mut=%s", mut_str)) begin
			if (mut_str == "omit_flip")        mut_bits = 32'h1;
			else if (mut_str == "omit_flush")  mut_bits = 32'h2;
			else if (mut_str == "enable0")     mut_bits = 32'h4;
			else if (mut_str == "bad_comp")    mut_bits = 32'h8;
			else if (mut_str == "flip_bit")    mut_flip_bit = 1'b1;
			else if (mut_str != "none") begin
				$display("FAIL: unknown +mut=%0s", mut_str);
				$fatal(1, "unknown mutation");
			end
		end

		/* BootROM trampoline -> 0x8000_0000 */
		#1;
		dut.u_bootrom.rom[0] = 32'h0010_0293; /* addi t0, x0, 1 */
		dut.u_bootrom.rom[1] = 32'h01F2_9293; /* slli t0, t0, 31 */
		dut.u_bootrom.rom[2] = 32'h0002_8067; /* jr t0 */

		/* Load RV64 program into DDR4 low region */
		for (i = 0; i < 4096; i = i + 1)
			dut.u_mig.u_ddr4.mem_lo[i >> 3][(i & 7)*32 +: 32] = prog[i];

		/* Pre-fill FB in DDR4: CPU-owned rows poisoned with 0xDEAD_BEEF */
		for (y = 0; y < 480; y = y + 1) begin
			for (x = 0; x < 640; x = x + 1) begin
				line_idx     = (y * 640 + x) >> 3;
				word_in_line = (y * 640 + x) & 7;
				if (is_cpu_row(y))
					dut.u_mig.u_ddr4.mem_fb[line_idx][word_in_line*32 +: 32] = 32'hDEAD_BEEF;
				else
					dut.u_mig.u_ddr4.mem_fb[line_idx][word_in_line*32 +: 32] = {8'hA5, pat1_rgb(y, x)};
			end
		end

		cpu_reset = 1'b1;
		#200;
		cpu_reset = 1'b0;

		/* Pass mutation mask to CPU via SYSREGS.SCRATCH1 once out of reset */
		wait (dut.periph_rst_n === 1'b1);
		@(posedge dut.periph_clk);
		dut.u_sysregs.scratch1 = mut_bits;

		/* Wait for Step 4 completion */
		wait_cpu_status(CPU_ST_SETUP_OK, 3000000, "step4_setup");

		/* Wait for Frame 1 to finish (B1 + B2) */
		wait_frame_reach(2, 1200000, "B1_B2_frame1");
		if (err_diff != 0 || err_geom != 0 || err_px != 0) begin
			$display("FAIL B1/B2 frame1: err_diff=%0d err_geom=%0d err_px=%0d", err_diff, err_geom, err_px);
			$fatal(1, "B1/B2 failed");
		end
		$display("INFO B1/B2 PASS (frame 1: 640x480 active / 800x525 total, 0 pixel/geom errors)");

		/* Step 5: Trigger CTRL.RESET mid-Frame 2 (around line 100) and fill ring 0xFF */
		while (v_cnt < 100) @(posedge dut.pclk);
		dut.u_sysregs.scratch1 = mut_bits | TB_GO_STEP5;
		wait_cpu_status(CPU_ST_RESET_DONE, 2000000, "step5_reset");

		/* B3: Verify RESET frame (Frame 2) + 2 full frames after RESET (Frames 3 & 4) */
		wait_frame_reach(5, 1600000, "B3_post_reset_2frames");
		if (err_diff != 0 || err_geom != 0 || err_px != 0) begin
			$display("FAIL B3 post-RESET: err_diff=%0d err_geom=%0d err_px=%0d", err_diff, err_geom, err_px);
			$fatal(1, "B3 failed");
		end
		$display("INFO B3 PASS (unbroken sync & pixels across CTRL.RESET and 2+ subsequent frames)");

		/* Step 6: Trigger row 2 rewrite during Frame 5 blanking (v_cnt >= 485) so Frame 6 shows it */
		while (v_cnt < 485) @(posedge dut.pclk);
		dut.u_sysregs.scratch1 = mut_bits | TB_GO_STEP5 | TB_GO_STEP6;
		wait_cpu_status(CPU_ST_ROW2_DONE, 2000000, "step6_row2");
		/* Switch expected row 2 at the upcoming frame boundary (Frame 6) */
		row2_update_pending = 1'b1;

		/* B4: Wait for Frame 6 to complete with updated row 2 */
		f_target = frame_num + 2;
		wait_frame_reach(f_target, 1200000, "B4_row2_update");
		if (!row2_updated || err_diff != 0 || err_geom != 0 || err_px != 0) begin
			$display("FAIL B4 row2 update: updated=%b err_diff=%0d err_geom=%0d err_px=%0d",
			         row2_updated, err_diff, err_geom, err_px);
			$fatal(1, "B4 failed");
		end
		$display("INFO B4 PASS (row 2 rewrite appeared cleanly after flush)");

		/* Step 7 (B6): Start sustained CPU DDR load, verify 1 full frame + track FIFO min */
		dut.u_sysregs.scratch1 = mut_bits | TB_GO_STEP5 | TB_GO_STEP6 | TB_GO_STEP7;
		wait_cpu_status(CPU_ST_STRESS_RUN, 1000000, "step7_stress_start");
		/* Wait for next frame boundary, then track entire frame under DDR load */
		f_target = frame_num + 1;
		wait_frame_reach(f_target, 600000, "B6_align");
		track_b6_fifo = 1'b1;
		wait_frame_reach(f_target + 1, 600000, "B6_stress_frame");
		track_b6_fifo = 1'b0;

		/* Stop CPU stress and wait for final CPU PASS */
		dut.u_sysregs.scratch1 = mut_bits | TB_GO_STEP5 | TB_GO_STEP6 | TB_GO_STEP7 | TB_GO_FINISH;
		wait_cpu_status(CPU_ST_PASS, 1000000, "cpu_finish");

		/* B5: Check underrun, scanout errors, DDR error recorder */
		if (dut.g_gpu.u_gpu.g_dc.g_dc_inst[0].dc.regs.st_underflow !== 1'b0 ||
		    dut.g_gpu.u_gpu.g_dc.g_dc_inst[0].dc.regs.st_rd_err    !== 1'b0 ||
		    dut.g_gpu.u_gpu.g_dc.g_dc_inst[0].dc.regs.st_rec_err   !== 1'b0 ||
		    dut.g_gpu.u_gpu.g_dc.g_dc_inst[0].dc.regs.st_bad       !== 1'b0 ||
		    underflow_edges != 0 ||
		    dut.u_ddr_err_rec.memerr_stat_o !== 32'd0) begin
			$display("FAIL B5 error registers: st_uf=%b st_rd=%b st_rec=%b st_bad=%b uf_edges=%0d memerr=%08x",
			         dut.g_gpu.u_gpu.g_dc.g_dc_inst[0].dc.regs.st_underflow,
			         dut.g_gpu.u_gpu.g_dc.g_dc_inst[0].dc.regs.st_rd_err,
			         dut.g_gpu.u_gpu.g_dc.g_dc_inst[0].dc.regs.st_rec_err,
			         dut.g_gpu.u_gpu.g_dc.g_dc_inst[0].dc.regs.st_bad,
			         underflow_edges, dut.u_ddr_err_rec.memerr_stat_o);
			$fatal(1, "B5 failed");
		end

		if (err_diff != 0 || err_geom != 0 || err_px != 0) begin
			$display("FAIL B6 under DDR load: err_diff=%0d err_geom=%0d err_px=%0d", err_diff, err_geom, err_px);
			$fatal(1, "B6 failed");
		end

		$display("INFO B5 PASS (underrun=0 rd_err=0 rec_err=0 bad=0 uf_edges=0 memerr=0)");
		$display("INFO B6 PASS (full frame under CPU DDR load, 0 errors, min_fifo_remaining=%0d)", b6_fifo_min);
		$display("METRIC doorbell_to_first_pixel_ns=%0t (doorbell=%0t first_px=%0t)",
		         first_px_time_ns - doorbell_time_ns, doorbell_time_ns, first_px_time_ns);
		$display("METRIC b6_fifo_min_remaining=%0d", b6_fifo_min);
		$display("PASS mp_disp_only_top_tb (mut=%0s frames=%0d)", mut_str, frame_num);
		$finish;
	end
endmodule

`default_nettype wire
