/*
 * Moonphaser SoC v1 — Top-Level Error-Register End-to-End Verification
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 *
 * Instantiates the real moonphaser_xcku5p_top (ENABLE_ETH=0, ENABLE_GPU=0,
 * ENABLE_PCIERP=0, ENABLE_JTAG_DEBUG=1) with the real Sukuna RV64G CPU,
 * L2 cache, mp_soc_xbar, mp_ddr_err_rec, mp_sysregs, and mp_jtag_debug.
 *
 * Verifies end-to-end:
 *   1. Separate MMIO W-fault only and R-fault only on M4 (SDIO), checked from
 *      both CPU (SysRegs 0x44) and JTAG (ERR_STAT word 1), then cleared via
 *      RESET_CTRL[1].
 *   2. Real CPU cbo.clean writeback DDR SLVERR at 0x8001_1040 (KIND=0).
 *   3. Real CPU cbo.flush writeback DDR DECERR at 0x8001_2080 (KIND=0).
 *   4. Real CPU L2 dirty cache eviction DDR SLVERR at 0x8001_3000 (KIND=0).
 *   5. Real CPU store-miss refill DDR DECERR at 0x8001_40C0 (KIND=1).
 *   6. All DDR write/read errors verified at distinct addresses via both CPU
 *      (SysRegs 0x48..0x50) and JTAG (ERR_STAT words 0..5), followed by
 *      separate CPU VALID-only and MORE-only W1C clears, JTAG hold retention,
 *      and JTAG clear.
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

	/* 512 KiB (16384 x 256-bit lines) behavioral DDR4 backing store */
	reg [255:0] mem [0:16383];
	integer init_i;
	initial begin
		for (init_i = 0; init_i < 16384; init_i = init_i + 1)
			mem[init_i] = 256'd0;
	end

	/* Fault-injection targets (DDR offsets from 0x8000_0000, 64B cache lines) */
	localparam [23:0] LINE_CBO_CLEAN  = 24'h000441; /* 0x0001_1040 -> SLVERR on W */
	localparam [23:0] LINE_CBO_FLUSH  = 24'h000482; /* 0x0001_2080 -> DECERR on W */
	localparam [23:0] LINE_EVICT      = 24'h0004C0; /* 0x0001_3000 -> SLVERR on W */
	localparam [23:0] LINE_STORE_MISS = 24'h000503; /* 0x0001_40C0 -> DECERR on R */

	reg        w_act;
	reg [13:0] w_idx;
	reg [3:0]  w_id;
	reg [1:0]  w_resp_q;
	reg        b_val;
	reg        r_act;
	reg [13:0] r_idx;
	reg [7:0]  r_rem;
	reg [3:0]  r_id;
	reg [1:0]  r_resp_q;

	assign c0_ddr4_s_axi_awready = !w_act && !b_val;
	assign c0_ddr4_s_axi_wready  = w_act;
	assign c0_ddr4_s_axi_bid     = w_id;
	assign c0_ddr4_s_axi_bresp   = w_resp_q;
	assign c0_ddr4_s_axi_bvalid  = b_val;

	assign c0_ddr4_s_axi_arready = !r_act;
	assign c0_ddr4_s_axi_rid     = r_id;
	assign c0_ddr4_s_axi_rdata   = mem[r_idx];
	assign c0_ddr4_s_axi_rresp   = r_resp_q;
	assign c0_ddr4_s_axi_rlast   = r_act && (r_rem == 8'd0);
	assign c0_ddr4_s_axi_rvalid  = r_act;

	integer bi;
	always @(posedge ui_clk_r or negedge c0_ddr4_aresetn) begin
		if (!c0_ddr4_aresetn) begin
			w_act    <= 1'b0;
			w_idx    <= 14'd0;
			w_id     <= 4'd0;
			w_resp_q <= 2'b00;
			b_val    <= 1'b0;
			r_act    <= 1'b0;
			r_idx    <= 14'd0;
			r_rem    <= 8'd0;
			r_id     <= 4'd0;
			r_resp_q <= 2'b00;
		end else begin
			if (c0_ddr4_s_axi_awvalid && c0_ddr4_s_axi_awready) begin
				w_act <= 1'b1;
				w_idx <= c0_ddr4_s_axi_awaddr[18:5];
				w_id  <= c0_ddr4_s_axi_awid;
				if (c0_ddr4_s_axi_awaddr[29:6] == LINE_CBO_CLEAN)
					w_resp_q <= 2'b10; /* SLVERR */
				else if (c0_ddr4_s_axi_awaddr[29:6] == LINE_CBO_FLUSH)
					w_resp_q <= 2'b11; /* DECERR */
				else if (c0_ddr4_s_axi_awaddr[29:6] == LINE_EVICT)
					w_resp_q <= 2'b10; /* SLVERR */
				else
					w_resp_q <= 2'b00;
			end else if (w_act && c0_ddr4_s_axi_wvalid && c0_ddr4_s_axi_wready) begin
				for (bi = 0; bi < 32; bi = bi + 1) begin
					if (c0_ddr4_s_axi_wstrb[bi])
						mem[w_idx][bi*8 +: 8] <= c0_ddr4_s_axi_wdata[bi*8 +: 8];
				end
				if (c0_ddr4_s_axi_wlast) begin
					w_act <= 1'b0;
					b_val <= 1'b1;
				end else begin
					w_idx <= w_idx + 14'd1;
				end
			end

			if (b_val && c0_ddr4_s_axi_bready)
				b_val <= 1'b0;

			if (c0_ddr4_s_axi_arvalid && c0_ddr4_s_axi_arready) begin
				r_act <= 1'b1;
				r_idx <= c0_ddr4_s_axi_araddr[18:5];
				r_rem <= c0_ddr4_s_axi_arlen;
				r_id  <= c0_ddr4_s_axi_arid;
				if (c0_ddr4_s_axi_araddr[29:6] == LINE_STORE_MISS)
					r_resp_q <= 2'b11; /* DECERR */
				else
					r_resp_q <= 2'b00;
			end else if (r_act && c0_ddr4_s_axi_rvalid && c0_ddr4_s_axi_rready) begin
				if (r_rem == 8'd0)
					r_act <= 1'b0;
				else begin
					r_idx <= r_idx + 14'd1;
					r_rem <= r_rem - 8'd1;
				end
			end
		end
	end
endmodule

/* ============================================================================
 * Top-Level Testbench
 * ============================================================================ */
module mp_noeth_err_top_tb;
	reg sys_clk    = 1'b0;
	reg ddr4_clk_p = 1'b0;
	reg cpu_reset  = 1'b1;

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

	task jtag_err_stat_rd;
		input  [31:0] arg;
		output [31:0] val_out;
		reg [7:0]  fl;
		reg [31:0] dt;
		begin
			jtag_cmd(8'h09, arg, fl, dt);
			jtag_wait_ready(fl, dt);
			jtag_cmd(8'h05, 32'd0, fl, dt);
			jtag_cmd(8'h00, 32'd0, fl, val_out);
		end
	endtask

	task wait_cpu_stage;
		input [31:0] exp_stage;
		integer cyc;
		begin
			cyc = 0;
			while (dut.u_sysregs.scratch0 !== exp_stage && cyc < 100000) begin
				@(posedge dut.periph_clk);
				if (dut.u_sysregs.scratch0[31:12] == 20'hBAD00) begin
					$display("FAIL [cpu_stage %08x]: CPU reported fail code=%08x got=%08x",
					         exp_stage, dut.u_sysregs.scratch0, dut.u_sysregs.scratch1);
					$fatal(1, "CPU test program failed");
				end
				cyc = cyc + 1;
			end
			if (dut.u_sysregs.scratch0 !== exp_stage) begin
				$display("FAIL [wait_cpu_stage %08x]: timeout (scratch0=%08x scratch1=%08x)",
				         exp_stage, dut.u_sysregs.scratch0, dut.u_sysregs.scratch1);
				$fatal(1, "CPU stage timeout");
			end
		end
	endtask

	task send_cpu_go;
		reg [7:0]  fl;
		reg [31:0] dt;
		begin
			jtag_cmd(8'h07, 32'h0000_00A5, fl, dt); /* UART_RX_PUSH */
			jtag_wait_ready(fl, dt);
		end
	endtask

	task check_jtag_eq;
		input [127:0] tag;
		input [31:0]  got;
		input [31:0]  exp;
		begin
			if (got !== exp) begin
				$display("FAIL [%0s]: got=0x%08x exp=0x%08x", tag, got, exp);
				$fatal(1, "JTAG mismatch");
			end
		end
	endtask

	localparam integer PROG_WORDS = 280;
	reg [31:0] prog [0:PROG_WORDS-1];
	reg [7:0]  jf;
	reg [31:0] jd;
	reg [31:0] j_caps, j_mmio, j_stat, j_lo, j_hi, j_w5;
	integer    idx, wait_cyc;

	initial begin
		prog[  0] = 32'hF14022F3; /* 0x000: csrr t0, mhartid */
		prog[  1] = 32'h34029C63; /* 0x004: bne t0, x0, done_spin */
		prog[  2] = 32'h00000297; /* 0x008: auipc t0, 0 */
		prog[  3] = 32'h38C28293; /* 0x00C: addi t0, t0, trap_handler - . */
		prog[  4] = 32'h30529073; /* 0x010: csrw mtvec, t0 */
		prog[  5] = 32'h10010437; /* 0x014: lui s0, 0x10010 */
		prog[  6] = 32'h100204B7; /* 0x018: lui s1, 0x10020 */
		prog[  7] = 32'h10000A37; /* 0x01C: lui s4, 0x10000 */
		prog[  8] = 32'h00000913; /* 0x020: addi s2, x0, 0 */
		prog[  9] = 32'h00000993; /* 0x024: addi s3, x0, 0 */
		prog[ 10] = 32'h04042283; /* 0x028: lw t0, 0x40(s0) (CAPS) */
		prog[ 11] = 32'h00028513; /* 0x02C: mv a0, t0 */
		prog[ 12] = 32'h01300593; /* 0x030: addi a1, x0, 0x13 */
		prog[ 13] = 32'h00100613; /* 0x034: addi a2, x0, 1 */
		prog[ 14] = 32'h340000EF; /* 0x038: jal ra, check_eq */
		prog[ 15] = 32'h04442283; /* 0x03C: lw t0, 0x44(s0) (MMIO_FAULT) */
		prog[ 16] = 32'h00028513; /* 0x040: mv a0, t0 */
		prog[ 17] = 32'h00000593; /* 0x044: addi a1, x0, 0 */
		prog[ 18] = 32'h00200613; /* 0x048: addi a2, x0, 2 */
		prog[ 19] = 32'h32C000EF; /* 0x04C: jal ra, check_eq */
		prog[ 20] = 32'h04842283; /* 0x050: lw t0, 0x48(s0) (MEMERR_STAT) */
		prog[ 21] = 32'h00028513; /* 0x054: mv a0, t0 */
		prog[ 22] = 32'h00000593; /* 0x058: addi a1, x0, 0 */
		prog[ 23] = 32'h00300613; /* 0x05C: addi a2, x0, 3 */
		prog[ 24] = 32'h318000EF; /* 0x060: jal ra, check_eq */
		prog[ 25] = 32'h10000537; /* 0x064: lui a0, 0x10000 */
		prog[ 26] = 32'h00150513; /* 0x068: addi a0, a0, 1 */
		prog[ 27] = 32'h2F4000EF; /* 0x06C: jal ra, sync_tb */
		prog[ 28] = 32'h00100293; /* 0x070: addi t0, x0, 1 */
		prog[ 29] = 32'h0054A223; /* 0x074: sw t0, 4(s1) (SDIO W-timeout) */
		prog[ 30] = 32'h00098513; /* 0x078: mv a0, s3 */
		prog[ 31] = 32'h00100593; /* 0x07C: addi a1, x0, 1 */
		prog[ 32] = 32'h00400613; /* 0x080: addi a2, x0, 4 */
		prog[ 33] = 32'h2F4000EF; /* 0x084: jal ra, check_eq */
		prog[ 34] = 32'h00090513; /* 0x088: mv a0, s2 */
		prog[ 35] = 32'h00000593; /* 0x08C: addi a1, x0, 0 */
		prog[ 36] = 32'h00500613; /* 0x090: addi a2, x0, 5 */
		prog[ 37] = 32'h2E4000EF; /* 0x094: jal ra, check_eq */
		prog[ 38] = 32'h04442283; /* 0x098: lw t0, 0x44(s0) (MMIO_FAULT) */
		prog[ 39] = 32'h00028513; /* 0x09C: mv a0, t0 */
		prog[ 40] = 32'h01000593; /* 0x0A0: addi a1, x0, 16 */
		prog[ 41] = 32'h00600613; /* 0x0A4: addi a2, x0, 6 */
		prog[ 42] = 32'h2D0000EF; /* 0x0A8: jal ra, check_eq */
		prog[ 43] = 32'h10000537; /* 0x0AC: lui a0, 0x10000 */
		prog[ 44] = 32'h00250513; /* 0x0B0: addi a0, a0, 2 */
		prog[ 45] = 32'h2AC000EF; /* 0x0B4: jal ra, sync_tb */
		prog[ 46] = 32'h00D00293; /* 0x0B8: addi t0, x0, 13 */
		prog[ 47] = 32'h00542A23; /* 0x0BC: sw t0, 0x14(s0) (RESET_CTRL M4=0) */
		prog[ 48] = 32'h01442303; /* 0x0C0: lw t1, 0x14(s0) */
		prog[ 49] = 32'h00F00293; /* 0x0C4: addi t0, x0, 15 */
		prog[ 50] = 32'h00542A23; /* 0x0C8: sw t0, 0x14(s0) (RESET_CTRL M4=1) */
		prog[ 51] = 32'h01442303; /* 0x0CC: lw t1, 0x14(s0) */
		prog[ 52] = 32'h04442283; /* 0x0D0: lw t0, 0x44(s0) (MMIO_FAULT) */
		prog[ 53] = 32'h00028513; /* 0x0D4: mv a0, t0 */
		prog[ 54] = 32'h00000593; /* 0x0D8: addi a1, x0, 0 */
		prog[ 55] = 32'h00700613; /* 0x0DC: addi a2, x0, 7 */
		prog[ 56] = 32'h298000EF; /* 0x0E0: jal ra, check_eq */
		prog[ 57] = 32'h10000537; /* 0x0E4: lui a0, 0x10000 */
		prog[ 58] = 32'h00350513; /* 0x0E8: addi a0, a0, 3 */
		prog[ 59] = 32'h274000EF; /* 0x0EC: jal ra, sync_tb */
		prog[ 60] = 32'h0044A283; /* 0x0F0: lw t0, 4(s1) (SDIO R-timeout) */
		prog[ 61] = 32'h00090513; /* 0x0F4: mv a0, s2 */
		prog[ 62] = 32'h00100593; /* 0x0F8: addi a1, x0, 1 */
		prog[ 63] = 32'h00800613; /* 0x0FC: addi a2, x0, 8 */
		prog[ 64] = 32'h278000EF; /* 0x100: jal ra, check_eq */
		prog[ 65] = 32'h00098513; /* 0x104: mv a0, s3 */
		prog[ 66] = 32'h00100593; /* 0x108: addi a1, x0, 1 */
		prog[ 67] = 32'h00900613; /* 0x10C: addi a2, x0, 9 */
		prog[ 68] = 32'h268000EF; /* 0x110: jal ra, check_eq */
		prog[ 69] = 32'h04442283; /* 0x114: lw t0, 0x44(s0) (MMIO_FAULT) */
		prog[ 70] = 32'h00028513; /* 0x118: mv a0, t0 */
		prog[ 71] = 32'h001005B7; /* 0x11C: lui a1, 0x00100 */
		prog[ 72] = 32'h00A00613; /* 0x120: addi a2, x0, 10 */
		prog[ 73] = 32'h254000EF; /* 0x124: jal ra, check_eq */
		prog[ 74] = 32'h10000537; /* 0x128: lui a0, 0x10000 */
		prog[ 75] = 32'h00450513; /* 0x12C: addi a0, a0, 4 */
		prog[ 76] = 32'h230000EF; /* 0x130: jal ra, sync_tb */
		prog[ 77] = 32'h00D00293; /* 0x134: addi t0, x0, 13 */
		prog[ 78] = 32'h00542A23; /* 0x138: sw t0, 0x14(s0) */
		prog[ 79] = 32'h01442303; /* 0x13C: lw t1, 0x14(s0) */
		prog[ 80] = 32'h00F00293; /* 0x140: addi t0, x0, 15 */
		prog[ 81] = 32'h00542A23; /* 0x144: sw t0, 0x14(s0) */
		prog[ 82] = 32'h01442303; /* 0x148: lw t1, 0x14(s0) */
		prog[ 83] = 32'h04442283; /* 0x14C: lw t0, 0x44(s0) (MMIO_FAULT) */
		prog[ 84] = 32'h00028513; /* 0x150: mv a0, t0 */
		prog[ 85] = 32'h00000593; /* 0x154: addi a1, x0, 0 */
		prog[ 86] = 32'h00B00613; /* 0x158: addi a2, x0, 11 */
		prog[ 87] = 32'h21C000EF; /* 0x15C: jal ra, check_eq */
		prog[ 88] = 32'h800116B7; /* 0x160: lui a3, 0x80011 */
		prog[ 89] = 32'h04068693; /* 0x164: addi a3, a3, 64 */
		prog[ 90] = 32'h02069693; /* 0x168: slli a3, a3, 32 */
		prog[ 91] = 32'h0206D693; /* 0x16C: srli a3, a3, 32 */
		prog[ 92] = 32'h111122B7; /* 0x170: lui t0, 0x11112 */
		prog[ 93] = 32'h22228293; /* 0x174: addi t0, t0, 546 */
		prog[ 94] = 32'h0056A023; /* 0x178: sw t0, 0(a3) */
		prog[ 95] = 32'h0016A00F; /* 0x17C: cbo.clean 0(a3) */
		prog[ 96] = 32'h0330000F; /* 0x180: fence rw, rw */
		prog[ 97] = 32'h04842283; /* 0x184: lw t0, 0x48(s0) */
		prog[ 98] = 32'h00028513; /* 0x188: mv a0, t0 */
		prog[ 99] = 32'h000105B7; /* 0x18C: lui a1, 0x00010 */
		prog[100] = 32'h20158593; /* 0x190: addi a1, a1, 513 */
		prog[101] = 32'h00C00613; /* 0x194: addi a2, x0, 12 */
		prog[102] = 32'h1E0000EF; /* 0x198: jal ra, check_eq */
		prog[103] = 32'h04C42283; /* 0x19C: lw t0, 0x4C(s0) */
		prog[104] = 32'h00028513; /* 0x1A0: mv a0, t0 */
		prog[105] = 32'h800115B7; /* 0x1A4: lui a1, 0x80011 */
		prog[106] = 32'h04058593; /* 0x1A8: addi a1, a1, 64 */
		prog[107] = 32'h00D00613; /* 0x1AC: addi a2, x0, 13 */
		prog[108] = 32'h1C8000EF; /* 0x1B0: jal ra, check_eq */
		prog[109] = 32'h05042283; /* 0x1B4: lw t0, 0x50(s0) */
		prog[110] = 32'h00028513; /* 0x1B8: mv a0, t0 */
		prog[111] = 32'h00000593; /* 0x1BC: addi a1, x0, 0 */
		prog[112] = 32'h00E00613; /* 0x1C0: addi a2, x0, 14 */
		prog[113] = 32'h1B4000EF; /* 0x1C4: jal ra, check_eq */
		prog[114] = 32'h10000537; /* 0x1C8: lui a0, 0x10000 */
		prog[115] = 32'h00550513; /* 0x1CC: addi a0, a0, 5 */
		prog[116] = 32'h190000EF; /* 0x1D0: jal ra, sync_tb */
		prog[117] = 32'h00300293; /* 0x1D4: addi t0, x0, 3 */
		prog[118] = 32'h04542423; /* 0x1D8: sw t0, 0x48(s0) (W1C) */
		prog[119] = 32'h800126B7; /* 0x1DC: lui a3, 0x80012 */
		prog[120] = 32'h08068693; /* 0x1E0: addi a3, a3, 128 */
		prog[121] = 32'h02069693; /* 0x1E4: slli a3, a3, 32 */
		prog[122] = 32'h0206D693; /* 0x1E8: srli a3, a3, 32 */
		prog[123] = 32'h333342B7; /* 0x1EC: lui t0, 0x33334 */
		prog[124] = 32'h44428293; /* 0x1F0: addi t0, t0, 1092 */
		prog[125] = 32'h0056A023; /* 0x1F4: sw t0, 0(a3) */
		prog[126] = 32'h0026A00F; /* 0x1F8: cbo.flush 0(a3) */
		prog[127] = 32'h0330000F; /* 0x1FC: fence rw, rw */
		prog[128] = 32'h04842283; /* 0x200: lw t0, 0x48(s0) */
		prog[129] = 32'h00028513; /* 0x204: mv a0, t0 */
		prog[130] = 32'h000205B7; /* 0x208: lui a1, 0x00020 */
		prog[131] = 32'h30158593; /* 0x20C: addi a1, a1, 769 */
		prog[132] = 32'h00F00613; /* 0x210: addi a2, x0, 15 */
		prog[133] = 32'h164000EF; /* 0x214: jal ra, check_eq */
		prog[134] = 32'h04C42283; /* 0x218: lw t0, 0x4C(s0) */
		prog[135] = 32'h00028513; /* 0x21C: mv a0, t0 */
		prog[136] = 32'h800125B7; /* 0x220: lui a1, 0x80012 */
		prog[137] = 32'h08058593; /* 0x224: addi a1, a1, 128 */
		prog[138] = 32'h01000613; /* 0x228: addi a2, x0, 16 */
		prog[139] = 32'h14C000EF; /* 0x22C: jal ra, check_eq */
		prog[140] = 32'h05042283; /* 0x230: lw t0, 0x50(s0) */
		prog[141] = 32'h00028513; /* 0x234: mv a0, t0 */
		prog[142] = 32'h00000593; /* 0x238: addi a1, x0, 0 */
		prog[143] = 32'h01100613; /* 0x23C: addi a2, x0, 17 */
		prog[144] = 32'h138000EF; /* 0x240: jal ra, check_eq */
		prog[145] = 32'h10000537; /* 0x244: lui a0, 0x10000 */
		prog[146] = 32'h00650513; /* 0x248: addi a0, a0, 6 */
		prog[147] = 32'h114000EF; /* 0x24C: jal ra, sync_tb */
		prog[148] = 32'h00300293; /* 0x250: addi t0, x0, 3 */
		prog[149] = 32'h04542423; /* 0x254: sw t0, 0x48(s0) (W1C) */
		prog[150] = 32'h800136B7; /* 0x258: lui a3, 0x80013 */
		prog[151] = 32'h02069693; /* 0x25C: slli a3, a3, 32 */
		prog[152] = 32'h0206D693; /* 0x260: srli a3, a3, 32 */
		prog[153] = 32'h555562B7; /* 0x264: lui t0, 0x55556 */
		prog[154] = 32'h66628293; /* 0x268: addi t0, t0, 1638 */
		prog[155] = 32'h0056A023; /* 0x26C: sw t0, 0(a3) (dirty victim) */
		prog[156] = 32'h00010337; /* 0x270: lui t1, 0x00010 */
		prog[157] = 32'h00600393; /* 0x274: addi t2, x0, 6 */
		prog[158] = 32'h006686B3; /* 0x278: add a3, a3, t1 */
		prog[159] = 32'h0056A023; /* 0x27C: sw t0, 0(a3) */
		prog[160] = 32'hFFF38393; /* 0x280: addi t2, t2, -1 */
		prog[161] = 32'hFE039AE3; /* 0x284: bne t2, x0, evict_loop */
		prog[162] = 32'h0330000F; /* 0x288: fence rw, rw */
		prog[163] = 32'h04842283; /* 0x28C: lw t0, 0x48(s0) */
		prog[164] = 32'h00028513; /* 0x290: mv a0, t0 */
		prog[165] = 32'h000305B7; /* 0x294: lui a1, 0x00030 */
		prog[166] = 32'h20158593; /* 0x298: addi a1, a1, 513 */
		prog[167] = 32'h01200613; /* 0x29C: addi a2, x0, 18 */
		prog[168] = 32'h0D8000EF; /* 0x2A0: jal ra, check_eq */
		prog[169] = 32'h04C42283; /* 0x2A4: lw t0, 0x4C(s0) */
		prog[170] = 32'h00028513; /* 0x2A8: mv a0, t0 */
		prog[171] = 32'h800135B7; /* 0x2AC: lui a1, 0x80013 */
		prog[172] = 32'h01300613; /* 0x2B0: addi a2, x0, 19 */
		prog[173] = 32'h0C4000EF; /* 0x2B4: jal ra, check_eq */
		prog[174] = 32'h05042283; /* 0x2B8: lw t0, 0x50(s0) */
		prog[175] = 32'h00028513; /* 0x2BC: mv a0, t0 */
		prog[176] = 32'h00000593; /* 0x2C0: addi a1, x0, 0 */
		prog[177] = 32'h01400613; /* 0x2C4: addi a2, x0, 20 */
		prog[178] = 32'h0B0000EF; /* 0x2C8: jal ra, check_eq */
		prog[179] = 32'h10000537; /* 0x2CC: lui a0, 0x10000 */
		prog[180] = 32'h00750513; /* 0x2D0: addi a0, a0, 7 */
		prog[181] = 32'h08C000EF; /* 0x2D4: jal ra, sync_tb */
		prog[182] = 32'h00300293; /* 0x2D8: addi t0, x0, 3 */
		prog[183] = 32'h04542423; /* 0x2DC: sw t0, 0x48(s0) (W1C) */
		prog[184] = 32'h800146B7; /* 0x2E0: lui a3, 0x80014 */
		prog[185] = 32'h0C068693; /* 0x2E4: addi a3, a3, 192 */
		prog[186] = 32'h02069693; /* 0x2E8: slli a3, a3, 32 */
		prog[187] = 32'h0206D693; /* 0x2EC: srli a3, a3, 32 */
		prog[188] = 32'h77700293; /* 0x2F0: addi t0, x0, 1911 */
		prog[189] = 32'h0056A023; /* 0x2F4: sw t0, 0(a3) (store miss refill) */
		prog[190] = 32'h0330000F; /* 0x2F8: fence rw, rw */
		prog[191] = 32'h0056A023; /* 0x2FC: sw t0, 0(a3) (a second one: MORE) */
		prog[192] = 32'h0330000F; /* 0x300: fence rw, rw */
		prog[193] = 32'h04842503; /* 0x304: lw a0, 0x48(s0) */
		prog[194] = 32'h000505B7; /* 0x308: lui a1, 0x00050 */
		prog[195] = 32'h31358593; /* 0x30C: addi a1, a1, 787 */
		prog[196] = 32'h01500613; /* 0x310: addi a2, x0, 21 */
		prog[197] = 32'h064000EF; /* 0x314: jal ra, check_eq */
		prog[198] = 32'h04C42283; /* 0x318: lw t0, 0x4C(s0) */
		prog[199] = 32'h00028513; /* 0x31C: mv a0, t0 */
		prog[200] = 32'h800145B7; /* 0x320: lui a1, 0x80014 */
		prog[201] = 32'h0C058593; /* 0x324: addi a1, a1, 192 */
		prog[202] = 32'h01600613; /* 0x328: addi a2, x0, 22 */
		prog[203] = 32'h04C000EF; /* 0x32C: jal ra, check_eq */
		prog[204] = 32'h05042283; /* 0x330: lw t0, 0x50(s0) */
		prog[205] = 32'h00028513; /* 0x334: mv a0, t0 */
		prog[206] = 32'h00000593; /* 0x338: addi a1, x0, 0 */
		prog[207] = 32'h01700613; /* 0x33C: addi a2, x0, 23 */
		prog[208] = 32'h038000EF; /* 0x340: jal ra, check_eq */
		prog[209] = 32'h10000537; /* 0x344: lui a0, 0x10000 */
		prog[210] = 32'h00850513; /* 0x348: addi a0, a0, 8 */
		prog[211] = 32'h014000EF; /* 0x34C: jal ra, sync_tb */
		prog[212] = 32'h0700006F; /* 0x350: j extra_w1c_tests */
		prog[213] = 32'hABE28293; /* 0x354: addi t0, t0, -1346 */
		prog[214] = 32'h02542423; /* 0x358: sw t0, 0x28(s0) (PASS) */
		prog[215] = 32'h0000006F; /* 0x35C: j done_spin */
		prog[216] = 32'h02A42423; /* 0x360: sw a0, 0x28(s0) (SCRATCH0) */
		prog[217] = 32'h014A2E03; /* 0x364: lw t3, 0x14(s4) (UART LSR) */
		prog[218] = 32'h001E7E13; /* 0x368: andi t3, t3, 1 */
		prog[219] = 32'hFE0E0CE3; /* 0x36C: beq t3, x0, sync_wait */
		prog[220] = 32'h000A2E03; /* 0x370: lw t3, 0x00(s4) (UART RBR) */
		prog[221] = 32'h00008067; /* 0x374: ret */
		prog[222] = 32'h00B50C63; /* 0x378: beq a0, a1, check_ok */
		prog[223] = 32'h02A42623; /* 0x37C: sw a0, 0x2C(s0) (SCRATCH1=got) */
		prog[224] = 32'hBAD00E37; /* 0x380: lui t3, 0xBAD00 */
		prog[225] = 32'h00CE6E33; /* 0x384: or t3, t3, a2 */
		prog[226] = 32'h03C42423; /* 0x388: sw t3, 0x28(s0) (FAIL) */
		prog[227] = 32'hFD1FF06F; /* 0x38C: j done_spin */
		prog[228] = 32'h00008067; /* 0x390: ret */
		prog[229] = 32'h34202EF3; /* 0x394: csrr t4, mcause */
		prog[230] = 32'h00500F13; /* 0x398: li t5, 5 */
		prog[231] = 32'h01EE9463; /* 0x39C: bne t4, t5, trap_chk7 */
		prog[232] = 32'h00190913; /* 0x3A0: addi s2, s2, 1 */
		prog[233] = 32'h00700F13; /* 0x3A4: li t5, 7 */
		prog[234] = 32'h01EE9463; /* 0x3A8: bne t4, t5, trap_ret */
		prog[235] = 32'h00198993; /* 0x3AC: addi s3, s3, 1 */
		prog[236] = 32'h34102EF3; /* 0x3B0: csrr t4, mepc */
		prog[237] = 32'h004E8E93; /* 0x3B4: addi t4, t4, 4 */
		prog[238] = 32'h341E9073; /* 0x3B8: csrw mepc, t4 */
		prog[239] = 32'h30200073; /* 0x3BC: mret */
		prog[240] = 32'h00100293; /* 0x3C0: addi t0, x0, 1 */
		prog[241] = 32'h04542423; /* 0x3C4: sw t0, 0x48(s0) (W1C VALID only) */
		prog[242] = 32'h04842283; /* 0x3C8: lw t0, 0x48(s0) */
		prog[243] = 32'h00028513; /* 0x3CC: mv a0, t0 */
		prog[244] = 32'h000505B7; /* 0x3D0: lui a1, 0x00050 */
		prog[245] = 32'h31258593; /* 0x3D4: addi a1, a1, 786 (VALID=0, MORE=1) */
		prog[246] = 32'h01800613; /* 0x3D8: addi a2, x0, 24 */
		prog[247] = 32'hF9DFF0EF; /* 0x3DC: jal ra, check_eq */
		prog[248] = 32'h10000537; /* 0x3E0: lui a0, 0x10000 */
		prog[249] = 32'h00950513; /* 0x3E4: addi a0, a0, 9 */
		prog[250] = 32'hF79FF0EF; /* 0x3E8: jal ra, sync_tb */
		prog[251] = 32'h800116B7; /* 0x3EC: lui a3, 0x80011 */
		prog[252] = 32'h04068693; /* 0x3F0: addi a3, a3, 64 */
		prog[253] = 32'h02069693; /* 0x3F4: slli a3, a3, 32 */
		prog[254] = 32'h0206D693; /* 0x3F8: srli a3, a3, 32 */
		prog[255] = 32'h222232B7; /* 0x3FC: lui t0, 0x22223 */
		prog[256] = 32'h0056A023; /* 0x400: sw t0, 0(a3) */
		prog[257] = 32'h0016A00F; /* 0x404: cbo.clean 0(a3) */
		prog[258] = 32'h0330000F; /* 0x408: fence rw, rw */
		prog[259] = 32'h04842283; /* 0x40C: lw t0, 0x48(s0) */
		prog[260] = 32'h00028513; /* 0x410: mv a0, t0 */
		prog[261] = 32'h000605B7; /* 0x414: lui a1, 0x00060 */
		prog[262] = 32'h20358593; /* 0x418: addi a1, a1, 515 (VALID=1, MORE=1) */
		prog[263] = 32'h01900613; /* 0x41C: addi a2, x0, 25 */
		prog[264] = 32'hF59FF0EF; /* 0x420: jal ra, check_eq */
		prog[265] = 32'h00200293; /* 0x424: addi t0, x0, 2 */
		prog[266] = 32'h04542423; /* 0x428: sw t0, 0x48(s0) (W1C MORE only) */
		prog[267] = 32'h04842283; /* 0x42C: lw t0, 0x48(s0) */
		prog[268] = 32'h00028513; /* 0x430: mv a0, t0 */
		prog[269] = 32'h000605B7; /* 0x434: lui a1, 0x00060 */
		prog[270] = 32'h20158593; /* 0x438: addi a1, a1, 513 (VALID=1, MORE=0) */
		prog[271] = 32'h01A00613; /* 0x43C: addi a2, x0, 26 */
		prog[272] = 32'hF39FF0EF; /* 0x440: jal ra, check_eq */
		prog[273] = 32'h10000537; /* 0x444: lui a0, 0x10000 */
		prog[274] = 32'h00A50513; /* 0x448: addi a0, a0, 10 */
		prog[275] = 32'hF15FF0EF; /* 0x44C: jal ra, sync_tb */
		prog[276] = 32'hCAFEC2B7; /* 0x450: lui t0, 0xcafec */
		prog[277] = 32'hABE28293; /* 0x454: addi t0, t0, -1346 */
		prog[278] = 32'h02542423; /* 0x458: sw t0, 0x28(s0) (PASS) */
		prog[279] = 32'hF01FF06F; /* 0x45C: j done_spin */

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

		/* Verify JTAG ID */
		jtag_cmd(8'h00, 32'd0, jf, jd);
		jtag_cmd(8'h00, 32'd0, jf, jd);
		if (jd !== 32'h4D50_4A31 || !jf[1] || !jf[7]) begin
			$display("FAIL [jtag_id]: flags=%02x data=%08x", jf, jd);
			$fatal(1, "JTAG ID mismatch");
		end

		/* Hold CPU, enable boot_ddr, load RV64I+Zicbom program into DDR4 */
		jtag_cmd(8'h02, 32'h0000_000F, jf, jd);
		jtag_wait_ready(jf, jd);
		jtag_cmd(8'h01, 32'h0000_0000, jf, jd);
		for (idx = 0; idx < PROG_WORDS; idx = idx + 1) begin
			jtag_cmd(8'h03, prog[idx], jf, jd);
			jtag_wait_ready(jf, jd);
		end

		/* Release CPU reset (boot_ddr=1, cpu_hold_rst=0) */
		jtag_cmd(8'h02, 32'h0000_0008, jf, jd);
		jtag_wait_ready(jf, jd);

		/* Stage 1: M4 (SDIO) W-fault only */
		wait_cpu_stage(32'h1000_0001);
		force dut.m4_awready = 1'b0;
		send_cpu_go;
		wait_cpu_stage(32'h1000_0002);
		jtag_err_stat_rd(32'd0, j_caps);
		jtag_err_stat_rd(32'd1, j_mmio);
		check_jtag_eq("jtag_caps_s1", j_caps, 32'h0000_0013);
		check_jtag_eq("jtag_wfault",  j_mmio, 32'h0000_0010);
		release dut.m4_awready;
		send_cpu_go;

		/* Stage 2: M4 (SDIO) R-fault only */
		wait_cpu_stage(32'h1000_0003);
		force dut.m4_arready = 1'b0;
		send_cpu_go;
		wait_cpu_stage(32'h1000_0004);
		jtag_err_stat_rd(32'd1, j_mmio);
		check_jtag_eq("jtag_rfault",  j_mmio, 32'h0010_0000);
		release dut.m4_arready;
		send_cpu_go;

		/* Stage 3: cbo.clean DDR write error at 0x8001_1040 (SLVERR) */
		wait_cpu_stage(32'h1000_0005);
		jtag_err_stat_rd(32'd1, j_mmio);
		jtag_err_stat_rd(32'd2, j_stat);
		jtag_err_stat_rd(32'd3, j_lo);
		jtag_err_stat_rd(32'd4, j_hi);
		check_jtag_eq("jtag_mmio_clr",   j_mmio, 32'h0000_0000);
		check_jtag_eq("jtag_clean_stat", j_stat, 32'h0001_0201);
		check_jtag_eq("jtag_clean_lo",   j_lo,   32'h8001_1040);
		check_jtag_eq("jtag_clean_hi",   j_hi,   32'h0000_0000);
		send_cpu_go;

		/* Stage 4: cbo.flush DDR write error at 0x8001_2080 (DECERR) */
		wait_cpu_stage(32'h1000_0006);
		jtag_err_stat_rd(32'd2, j_stat);
		jtag_err_stat_rd(32'd3, j_lo);
		jtag_err_stat_rd(32'd4, j_hi);
		check_jtag_eq("jtag_flush_stat", j_stat, 32'h0002_0301);
		check_jtag_eq("jtag_flush_lo",   j_lo,   32'h8001_2080);
		check_jtag_eq("jtag_flush_hi",   j_hi,   32'h0000_0000);
		send_cpu_go;

		/* Stage 5: L2 dirty eviction DDR write error at 0x8001_3000 (SLVERR) */
		wait_cpu_stage(32'h1000_0007);
		jtag_err_stat_rd(32'd2, j_stat);
		jtag_err_stat_rd(32'd3, j_lo);
		jtag_err_stat_rd(32'd4, j_hi);
		check_jtag_eq("jtag_evict_stat", j_stat, 32'h0003_0201);
		check_jtag_eq("jtag_evict_lo",   j_lo,   32'h8001_3000);
		check_jtag_eq("jtag_evict_hi",   j_hi,   32'h0000_0000);
		send_cpu_go;

		/* Stage 6: two store-miss refills with a DDR read error at 0x8001_40C0 (DECERR); the second sets MORE */
		wait_cpu_stage(32'h1000_0008);
		jtag_err_stat_rd(32'd2, j_stat);
		jtag_err_stat_rd(32'd3, j_lo);
		jtag_err_stat_rd(32'd4, j_hi);
		check_jtag_eq("jtag_smiss_stat", j_stat, 32'h0005_0313);
		check_jtag_eq("jtag_smiss_lo",   j_lo,   32'h8001_40C0);
		check_jtag_eq("jtag_smiss_hi",   j_hi,   32'h0000_0000);
		send_cpu_go;

		/* Stage 7: CPU VALID-only W1C clear (VALID=0, MORE=1 preserved) */
		wait_cpu_stage(32'h1000_0009);
		jtag_err_stat_rd(32'd2, j_stat);
		check_jtag_eq("jtag_clr_v_only", j_stat, 32'h0005_0312);
		send_cpu_go;

		/* Stage 8: Re-triggered VALID+MORE, then CPU MORE-only W1C clear (VALID=1, MORE=0) */
		wait_cpu_stage(32'h1000_000A);
		jtag_err_stat_rd(32'd2, j_stat);
		jtag_err_stat_rd(32'd3, j_lo);
		jtag_err_stat_rd(32'd4, j_hi);
		check_jtag_eq("jtag_clr_m_only", j_stat, 32'h0006_0201);
		check_jtag_eq("jtag_clr_m_lo",   j_lo,   32'h8001_1040);
		check_jtag_eq("jtag_clr_m_hi",   j_hi,   32'h0000_0000);
		send_cpu_go;

		/* Wait for CPU completion marker 0xCAFE_BABE */
		wait_cpu_stage(32'hCAFE_BABE);

		/* Hold CPU via JTAG, verify MEMERR survives hold, then clear via JTAG */
		jtag_cmd(8'h02, 32'h0000_0009, jf, jd); /* cpu_hold_rst=1, boot_ddr=1 */
		jtag_wait_ready(jf, jd);
		repeat (20) @(posedge dut.periph_clk);
		jtag_err_stat_rd(32'd5, j_w5);
		jtag_err_stat_rd(32'd2, j_stat);
		jtag_err_stat_rd(32'd3, j_lo);
		jtag_err_stat_rd(32'd4, j_hi);
		check_jtag_eq("jtag_hold_w5",   j_w5,   32'h0000_0003);
		check_jtag_eq("jtag_hold_stat", j_stat, 32'h0006_0201);
		check_jtag_eq("jtag_hold_lo",   j_lo,   32'h8001_1040);
		check_jtag_eq("jtag_hold_hi",   j_hi,   32'h0000_0000);

		/* Clear via JTAG ERR_STAT magic (0x434C_0002) */
		jtag_err_stat_rd(32'h434C_0002, j_stat);
		check_jtag_eq("jtag_clr_pre",   j_stat, 32'h0006_0201);
		jtag_err_stat_rd(32'd2, j_stat);
		jtag_err_stat_rd(32'd3, j_lo);
		jtag_err_stat_rd(32'd4, j_hi);
		check_jtag_eq("jtag_clr_stat",  j_stat, 32'h0000_0000);
		check_jtag_eq("jtag_clr_lo",    j_lo,   32'h0000_0000);
		check_jtag_eq("jtag_clr_hi",    j_hi,   32'h0000_0000);

		$display("PASS mp_noeth_err_top_tb: W-fault, R-fault, cbo.clean, cbo.flush, L2 eviction, store-miss refill, separate VALID/MORE W1C (CPU + JTAG)");
		$finish;
	end
endmodule

`default_nettype wire
