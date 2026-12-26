/*
 * Moonphaser SoC v1 — Board Top-Level (moonphaser_xcku5p_top) DDR-Alias Testbench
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

module ODDRE1 #(
	parameter [0:0] IS_C_INVERTED  = 1'b0,
	parameter [0:0] IS_D1_INVERTED = 1'b0,
	parameter [0:0] IS_D2_INVERTED = 1'b0,
	parameter [0:0] SRVAL          = 1'b0
) (output wire Q, input wire C, input wire D1, input wire D2, input wire SR);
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
	input  wire CLKIN1, input wire CLKFBIN, input wire RST, input wire PWRDWN,
	output wire CLKFBOUT, output wire CLKFBOUTB,
	output wire CLKOUT0, output wire CLKOUT0B,
	output wire CLKOUT1, output wire CLKOUT1B,
	output wire CLKOUT2, output wire CLKOUT2B,
	output wire CLKOUT3, output wire CLKOUT3B,
	output wire CLKOUT4, output wire CLKOUT5, output wire CLKOUT6,
	output reg  LOCKED
);
	reg clk_200 = 1'b0, clk_100 = 1'b0, clk_25 = 1'b0;
	reg [1:0] div4 = 2'd0;
	reg [3:0] lock_cnt = 4'd0;
	always #2.5 clk_200 = ~clk_200;
	always @(posedge clk_200) clk_100 <= ~clk_100;
	always @(posedge clk_100) begin
		div4 <= div4 + 2'd1;
		if (div4 == 2'd3) clk_25 <= ~clk_25;
	end
	always @(posedge clk_100 or posedge RST) begin
		if (RST) begin lock_cnt <= 4'd0; LOCKED <= 1'b0; end
		else if (lock_cnt < 4'd8) begin lock_cnt <= lock_cnt + 4'd1; LOCKED <= 1'b0; end
		else LOCKED <= 1'b1;
	end
	assign CLKFBOUT = clk_100; assign CLKFBOUTB = ~clk_100;
	assign CLKOUT0  = clk_200; assign CLKOUT0B  = ~clk_200;
	assign CLKOUT1  = clk_200; assign CLKOUT1B  = ~clk_200;
	assign CLKOUT2  = clk_100; assign CLKOUT2B  = ~clk_100;
	assign CLKOUT3  = clk_25;  assign CLKOUT3B  = ~clk_25;
	assign CLKOUT4  = 1'b0;    assign CLKOUT5   = 1'b0;    assign CLKOUT6 = 1'b0;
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
	always #1.5 ui_clk_r = ~ui_clk_r;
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

	reg [255:0] mem [0:4095];
	integer init_i;
	initial begin
		for (init_i = 0; init_i < 4096; init_i = init_i + 1)
			mem[init_i] = 256'd0;
	end

	reg        w_act, b_val, r_act;
	reg [11:0] w_idx, r_idx;
	reg [7:0]  r_rem;
	reg [3:0]  w_id, r_id;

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
			w_act <= 1'b0; b_val <= 1'b0; r_act <= 1'b0;
			w_idx <= 12'd0; r_idx <= 12'd0; r_rem <= 8'd0; w_id <= 4'd0; r_id <= 4'd0;
		end else begin
			if (c0_ddr4_s_axi_awvalid && c0_ddr4_s_axi_awready) begin
				w_act <= 1'b1; w_idx <= c0_ddr4_s_axi_awaddr[16:5]; w_id <= c0_ddr4_s_axi_awid;
			end else if (w_act && c0_ddr4_s_axi_wvalid && c0_ddr4_s_axi_wready) begin
				for (bi = 0; bi < 32; bi = bi + 1)
					if (c0_ddr4_s_axi_wstrb[bi])
						mem[w_idx][bi*8 +: 8] <= c0_ddr4_s_axi_wdata[bi*8 +: 8];
				if (c0_ddr4_s_axi_wlast) begin w_act <= 1'b0; b_val <= 1'b1; end
				else w_idx <= w_idx + 12'd1;
			end
			if (b_val && c0_ddr4_s_axi_bready) b_val <= 1'b0;
			if (c0_ddr4_s_axi_arvalid && c0_ddr4_s_axi_arready) begin
				r_act <= 1'b1; r_idx <= c0_ddr4_s_axi_araddr[16:5];
				r_rem <= c0_ddr4_s_axi_arlen; r_id <= c0_ddr4_s_axi_arid;
			end else if (r_act && c0_ddr4_s_axi_rvalid && c0_ddr4_s_axi_rready) begin
				if (r_rem == 8'd0) r_act <= 1'b0;
				else begin r_idx <= r_idx + 12'd1; r_rem <= r_rem - 8'd1; end
			end
		end
	end
endmodule

module mp_ddr_alias_top_tb;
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
		.ENABLE_GPU       (0),
		.ENABLE_ETH       (0),
		.ENABLE_JTAG_DEBUG(0),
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

	reg [31:0] prog [0:255];
	integer i, cyc;
	string hex_file;

	initial begin
		for (i = 0; i < 256; i = i + 1) prog[i] = 32'h00000013;
		if (!$value$plusargs("hex=%s", hex_file)) begin
			$display("FAIL: +hex=<path> required");
			$fatal(1, "missing +hex");
		end
		$readmemh(hex_file, prog);

		/* BootROM trampoline -> 0x8000_0000 */
		#1;
		dut.u_bootrom.rom[0] = 32'h0010_0293; /* addi t0, x0, 1 */
		dut.u_bootrom.rom[1] = 32'h01F2_9293; /* slli t0, t0, 31 */
		dut.u_bootrom.rom[2] = 32'h0002_8067; /* jr t0 */

		/* Load RV64 test program into DDR4 offset 0 */
		for (i = 0; i < 256; i = i + 1)
			dut.u_mig.u_ddr4.mem[i >> 3][(i & 7)*32 +: 32] = prog[i];

		cpu_reset = 1'b1;
		#200;
		cpu_reset = 1'b0;

		cyc = 0;
		while (dut.u_sysregs.scratch0 === 32'd0 && cyc < 50000) begin
			@(posedge dut.periph_clk);
			cyc = cyc + 1;
		end

		if (dut.u_sysregs.scratch0 === 32'h600D_0001) begin
			$display("PASS mp_ddr_alias_top_tb (cycles=%0d)", cyc);
			$finish;
		end else begin
			$display("FAIL mp_ddr_alias_top_tb scratch0=%08x scratch1=%08x (cycles=%0d)",
			         dut.u_sysregs.scratch0, dut.u_sysregs.scratch1, cyc);
			$fatal(1, "mp_ddr_alias_top_tb failed");
		end
	end
endmodule

`default_nettype wire
