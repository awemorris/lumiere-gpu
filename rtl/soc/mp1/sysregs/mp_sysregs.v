/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_sysregs: Moonphaser SoC v1 System Control & Status Registers.
 * Base: 0x1001_0000 (64 KiB window, 32-bit AXI4-Lite slave).
 *
 * Register Map:
 *   0x00 SOC_ID          (RO): 32'h4D505331 ("MPS1")
 *   0x04 VERSION         (RO): 32'h0001_0000 (v1.0.0)
 *   0x08 STATUS          (RO): [0]=ddr4_cal_done, [1]=mmcm_locked,
 *                              [2]=gpu_irq, [3]=sdio_irq, [4]=eth_irq, [5]=uart_irq,
 *                              [6]=pcie_lnk_up, [7]=pcie_irq
 *   0x0C LED_CTRL        (RW): [7:0]=led_sw_val, [8]=led_sw_en (0=HW status, 1=SW)
 *   0x10 FAN_PWM         (RW): [7:0]=duty (0..255, default 255, floor FAN_MIN_DUTY=64),
 *                              [8]=en (default 1; 0=fail-safe 100%)
 *   0x14 RESET_CTRL      (RW): [0]=gpu_rst_n, [1]=sdio_rst_n, [2]=eth_rst_n,
 *                              [3]=pcie_rst_n (default 4'b1111)
 *   0x18 CLK_FREQ_CPU    (RO): CPU clock frequency in Hz
 *   0x1C CLK_FREQ_PERIPH (RO): Peripheral clock frequency in Hz
 *   0x20 CLK_FREQ_GPU    (RO): GPU clock frequency in Hz
 *   0x24 MEM_SIZE_MB     (RO): DDR4 size in MiB (1024)
 *   0x28 SCRATCH0        (RW): 32-bit general purpose scratch register 0
 *   0x2C SCRATCH1        (RW): 32-bit general purpose scratch register 1
 *   0x30 UPTIME_LO       (RO): Free-running periph_clk cycle counter [31:0]
 *   0x34 UPTIME_HI       (RO): Free-running periph_clk cycle counter [63:32]
 *   0x40 CAPS            (RO): [0]=MMIO_FAULT present, [1]=MEMERR_* + xbar W-drain present,
 *                              [2]=soft reset present (0), [3]=PLIC IRQ 5 wired (0),
 *                              [4]=uncached DDR4 alias window (0x8_4000_0000..0x8_7FFF_FFFF) present (1)
 *   0x44 MMIO_FAULT      (RO): [8:0]=write timeout flags (M0..M8), [24:16]=read timeout flags (M0..M8)
 *   0x48 MEMERR_STAT   (W1C/RO): [0]=VALID (W1C), [1]=MORE (W1C), [4]=KIND (RO, 0=WB/1=refill),
 *                              [9:8]=RESP (RO, 2=SLVERR/3=DECERR), [31:16]=COUNT (RO, saturating)
 *   0x4C MEMERR_ADDR_LO  (RO): Physical address [31:6], [5:0]=0
 *   0x50 MEMERR_ADDR_HI  (RO): Physical address [35:32] in [3:0], others 0
 *   0x54..0x5C Reserved  (RO): 0
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_sysregs #(
	parameter [31:0] SOC_ID          = 32'h4D50_5331, /* "MPS1" */
	parameter [31:0] SOC_VERSION     = 32'h0001_0000,
	parameter [31:0] CLK_FREQ_CPU    = 32'd200_000_000,
	parameter [31:0] CLK_FREQ_PERIPH = 32'd100_000_000,
	parameter [31:0] CLK_FREQ_GPU    = 32'd300_000_000,
	parameter [31:0] MEM_SIZE_MB     = 32'd1024,
	parameter [7:0]  FAN_MIN_DUTY    = 8'd64
) (
	input  wire        clk,
	input  wire        rst_n,
	input  wire        bus_rst_n,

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

	/* Status inputs (synchronized to clk) */
	input  wire        ddr4_cal_done_i,
	input  wire        mmcm_locked_i,
	input  wire        gpu_irq_i,
	input  wire        sdio_irq_i,
	input  wire        eth_irq_i,
	input  wire        uart_irq_i,
	input  wire        pcie_lnk_up_i,
	input  wire        pcie_irq_i,

	/* Hardware controls */
	output wire [7:0]  led_o,
	output wire        fan_pwm_o,
	output wire        gpu_sw_rst_no,
	output wire        sdio_sw_rst_no,
	output wire        eth_sw_rst_no,
	output wire        pcie_sw_rst_no,

	/* Error & capability inputs/outputs (periph_clk domain) */
	input  wire        xbar_w_drain_cap_i,
	input  wire [8:0]  mmio_w_fault_i,
	input  wire [8:0]  mmio_r_fault_i,
	input  wire [31:0] memerr_stat_i,
	input  wire [31:0] memerr_addr_lo_i,
	input  wire [31:0] memerr_addr_hi_i,
	output wire        memerr_cpu_clr_valid_o,
	output wire        memerr_cpu_clr_more_o,
	output wire [31:0] caps_o,
	output wire [31:0] mmio_fault_o
);
	/* AXI4-Lite handshake */
	reg        aw_held;
	reg [15:0] aw_addr_q;
	reg        w_held;
	reg [31:0] w_data_q;
	reg [3:0]  w_strb_q;

	wire bus_rst_eff_n = rst_n && bus_rst_n;

	assign s_axi_awready = bus_rst_eff_n && !aw_held && !s_axi_bvalid;
	assign s_axi_wready  = bus_rst_eff_n && !w_held  && !s_axi_bvalid;
	assign s_axi_bresp   = 2'b00;

	wire aw_fire = s_axi_awvalid && s_axi_awready;
	wire w_fire  = s_axi_wvalid  && s_axi_wready;

	wire        wr_do   = bus_rst_eff_n && (aw_held || aw_fire) && (w_held || w_fire) && !s_axi_bvalid;
	wire [15:0] wr_addr = aw_held ? aw_addr_q : s_axi_awaddr;
	wire [31:0] wr_data = w_held  ? w_data_q  : s_axi_wdata;
	wire [3:0]  wr_strb = w_held  ? w_strb_q  : s_axi_wstrb;

	assign s_axi_arready = bus_rst_eff_n && !s_axi_rvalid;
	assign s_axi_rresp   = 2'b00;
	wire   rd_do         = bus_rst_eff_n && s_axi_arvalid && s_axi_arready;

	/* Control registers */
	reg [7:0]  led_sw_val;
	reg        led_sw_en;
	reg [7:0]  fan_duty;
	reg        fan_en;
	reg [3:0]  reset_ctrl;
	reg [31:0] scratch0;
	reg [31:0] scratch1;
	reg [63:0] uptime_cnt;

	/* Fan PWM generator (~24.4 kHz @ 100 MHz: prescaler /16, 256-step PWM) */
	reg [11:0] pwm_cnt;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			pwm_cnt    <= 12'd0;
			uptime_cnt <= 64'd0;
		end else begin
			pwm_cnt    <= pwm_cnt + 12'd1;
			uptime_cnt <= uptime_cnt + 64'd1;
		end
	end

	/* Fail-safe: fan_en == 0 forces 100% logical duty; effective duty floored at FAN_MIN_DUTY */
	wire [7:0] fan_duty_eff = (fan_duty < FAN_MIN_DUTY) ? FAN_MIN_DUTY : fan_duty;
	assign fan_pwm_o = fan_en ? ((fan_duty_eff == 8'hFF) ? 1'b1 : (pwm_cnt[11:4] < fan_duty_eff)) : 1'b1;

	/* Hardware heartbeat + status LEDs when led_sw_en == 0 */
	wire [7:0] led_hw = {uptime_cnt[26], mmcm_locked_i, ddr4_cal_done_i,
	                     uart_irq_i, eth_irq_i, sdio_irq_i, gpu_irq_i, 1'b1};
	assign led_o          = led_sw_en ? led_sw_val : led_hw;
	assign gpu_sw_rst_no  = reset_ctrl[0];
	assign sdio_sw_rst_no = reset_ctrl[1];
	assign eth_sw_rst_no  = reset_ctrl[2];
	assign pcie_sw_rst_no = reset_ctrl[3];

	/* Error registers and capability wiring */
	assign caps_o       = {27'd0, 1'b1, 2'd0, xbar_w_drain_cap_i, 1'b1};
	assign mmio_fault_o = {7'd0, mmio_r_fault_i, 7'd0, mmio_w_fault_i};

	wire memerr_stat_wr = wr_do && (wr_addr[7:2] == 6'd18) && wr_strb[0];
	assign memerr_cpu_clr_valid_o = memerr_stat_wr && wr_data[0];
	assign memerr_cpu_clr_more_o  = memerr_stat_wr && wr_data[1];

	/* Byte-masked write helper */
	function [31:0] merge_wstrb;
		input [31:0] old_v;
		input [31:0] new_v;
		input [3:0]  strb;
		begin
			merge_wstrb = {
				strb[3] ? new_v[31:24] : old_v[31:24],
				strb[2] ? new_v[23:16] : old_v[23:16],
				strb[1] ? new_v[15:8]  : old_v[15:8],
				strb[0] ? new_v[7:0]   : old_v[7:0]
			};
		end
	endfunction

	/* AXI4-Lite bus interface state (reset on bus_rst_eff_n so mid-MMIO halt never strands RVALID/BVALID) */
	always @(posedge clk or negedge bus_rst_eff_n) begin
		if (!bus_rst_eff_n) begin
			aw_held      <= 1'b0;
			aw_addr_q    <= 16'd0;
			w_held       <= 1'b0;
			w_data_q     <= 32'd0;
			w_strb_q     <= 4'd0;
			s_axi_bvalid <= 1'b0;
			s_axi_rvalid <= 1'b0;
			s_axi_rdata  <= 32'd0;
		end else begin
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
			end else if (s_axi_bvalid && s_axi_bready) begin
				s_axi_bvalid <= 1'b0;
			end

			if (rd_do) begin
				s_axi_rvalid <= 1'b1;
				case (s_axi_araddr[7:2])
					6'd0:  s_axi_rdata <= SOC_ID;
					6'd1:  s_axi_rdata <= SOC_VERSION;
					6'd2:  s_axi_rdata <= {24'd0, pcie_irq_i, pcie_lnk_up_i,
					                       uart_irq_i, eth_irq_i, sdio_irq_i,
					                       gpu_irq_i, mmcm_locked_i, ddr4_cal_done_i};
					6'd3:  s_axi_rdata <= {23'd0, led_sw_en, led_sw_val};
					6'd4:  s_axi_rdata <= {23'd0, fan_en, fan_duty};
					6'd5:  s_axi_rdata <= {28'd0, reset_ctrl};
					6'd6:  s_axi_rdata <= CLK_FREQ_CPU;
					6'd7:  s_axi_rdata <= CLK_FREQ_PERIPH;
					6'd8:  s_axi_rdata <= CLK_FREQ_GPU;
					6'd9:  s_axi_rdata <= MEM_SIZE_MB;
					6'd10: s_axi_rdata <= scratch0;
					6'd11: s_axi_rdata <= scratch1;
					6'd12: s_axi_rdata <= uptime_cnt[31:0];
					6'd13: s_axi_rdata <= uptime_cnt[63:32];
					6'd16: s_axi_rdata <= caps_o;
					6'd17: s_axi_rdata <= mmio_fault_o;
					6'd18: s_axi_rdata <= memerr_stat_i;
					6'd19: s_axi_rdata <= memerr_addr_lo_i;
					6'd20: s_axi_rdata <= memerr_addr_hi_i;
					default: s_axi_rdata <= 32'd0;
				endcase
			end else if (s_axi_rvalid && s_axi_rready) begin
				s_axi_rvalid <= 1'b0;
			end
		end
	end

	/* System control registers (preserved across bus_rst_n so fan_pwm/LEDs/scratch never glitch) */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			led_sw_val <= 8'h00;
			led_sw_en  <= 1'b0;
			fan_duty   <= 8'hFF;
			fan_en     <= 1'b1;
			reset_ctrl <= 4'b1111;
			scratch0   <= 32'd0;
			scratch1   <= 32'd0;
		end else if (wr_do) begin
			case (wr_addr[7:2])
				6'd3: begin /* 0x0C LED_CTRL */
					if (wr_strb[0]) led_sw_val <= wr_data[7:0];
					if (wr_strb[1]) led_sw_en  <= wr_data[8];
				end
				6'd4: begin /* 0x10 FAN_PWM */
					if (wr_strb[0]) fan_duty <= wr_data[7:0];
					if (wr_strb[1]) fan_en   <= wr_data[8];
				end
				6'd5: begin /* 0x14 RESET_CTRL */
					if (wr_strb[0]) reset_ctrl <= wr_data[3:0];
				end
				6'd10: scratch0 <= merge_wstrb(scratch0, wr_data, wr_strb);
				6'd11: scratch1 <= merge_wstrb(scratch1, wr_data, wr_strb);
				default: ;
			endcase
		end
	end

	/* verilator lint_off UNUSEDSIGNAL */
	wire unused_ok = &{1'b0, s_axi_awprot, s_axi_arprot, wr_addr[15:8], wr_addr[1:0],
	                   s_axi_araddr[15:8], s_axi_araddr[1:0]};
	/* verilator lint_on UNUSEDSIGNAL */
endmodule

`default_nettype wire
