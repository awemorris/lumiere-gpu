/*
 * Moonphaser SoC v1 — Fan PWM Fail-Safe Polarity Testbench
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 * sim-sources: rtl/soc/mp1/sysregs/mp_sysregs.v rtl/soc/mp1/sysregs/mp_fan_pwm_out.v
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_fan_pwm_tb;
	reg         clk;
	reg         cpu_reset;
	reg         mmcm_locked;
	wire        periph_rst_n = !cpu_reset && mmcm_locked;

	reg  [15:0] awaddr;
	reg         awvalid;
	wire        awready;
	reg  [31:0] wdata;
	reg  [3:0]  wstrb;
	reg         wvalid;
	wire        wready;
	wire [1:0]  bresp;
	wire        bvalid;
	reg         bready;

	reg  [15:0] araddr;
	reg         arvalid;
	wire        arready;
	wire [31:0] rdata;
	wire [1:0]  rresp;
	wire        rvalid;
	reg         rready;

	wire [7:0]  led;
	wire        sys_fan_pwm;
	wire        gpu_sw_rst_n, sdio_sw_rst_n, eth_sw_rst_n, pcie_sw_rst_n;

	/* Shared board-top active-low output stage (exact instance used by moonphaser_xcku5p_top) */
	wire        fan_pwm;
	mp_fan_pwm_out u_fan_out (
		.periph_rst_n (periph_rst_n),
		.sys_fan_pwm_i(sys_fan_pwm),
		.fan_pwm_o    (fan_pwm)
	);

	mp_sysregs u_dut (
		.clk            (clk),
		.rst_n          (periph_rst_n),
		.bus_rst_n      (periph_rst_n),
		.s_axi_awaddr   (awaddr),
		.s_axi_awprot   (3'b000),
		.s_axi_awvalid  (awvalid),
		.s_axi_awready  (awready),
		.s_axi_wdata    (wdata),
		.s_axi_wstrb    (wstrb),
		.s_axi_wvalid   (wvalid),
		.s_axi_wready   (wready),
		.s_axi_bresp    (bresp),
		.s_axi_bvalid   (bvalid),
		.s_axi_bready   (bready),
		.s_axi_araddr   (araddr),
		.s_axi_arprot   (3'b000),
		.s_axi_arvalid  (arvalid),
		.s_axi_arready  (arready),
		.s_axi_rdata    (rdata),
		.s_axi_rresp    (rresp),
		.s_axi_rvalid   (rvalid),
		.s_axi_rready   (rready),
		.ddr4_cal_done_i(1'b0),
		.mmcm_locked_i  (mmcm_locked),
		.gpu_irq_i      (1'b0),
		.sdio_irq_i     (1'b0),
		.eth_irq_i      (1'b0),
		.uart_irq_i     (1'b0),
		.pcie_lnk_up_i  (1'b0),
		.pcie_irq_i     (1'b0),
		.led_o          (led),
		.fan_pwm_o      (sys_fan_pwm),
		.gpu_sw_rst_no  (gpu_sw_rst_n),
		.sdio_sw_rst_no (sdio_sw_rst_n),
		.eth_sw_rst_no  (eth_sw_rst_n),
		.pcie_sw_rst_no (pcie_sw_rst_n),
		.xbar_w_drain_cap_i    (1'b0),
		.mmio_w_fault_i        (9'd0),
		.mmio_r_fault_i        (9'd0),
		.memerr_stat_i         (32'd0),
		.memerr_addr_lo_i      (32'd0),
		.memerr_addr_hi_i      (32'd0),
		.memerr_cpu_clr_valid_o(),
		.memerr_cpu_clr_more_o (),
		.caps_o                (),
		.mmio_fault_o          ()
	);

	wire _unused_ok = &{1'b0, bresp, rresp, led, gpu_sw_rst_n, sdio_sw_rst_n,
	                    eth_sw_rst_n, pcie_sw_rst_n};

	initial clk = 1'b0;
	always #5 clk <= ~clk;

	integer err_cnt;
	integer i;
	integer low_cnt;
	reg [31:0] rd_val;

	task axi_write;
		input [15:0] addr;
		input [31:0] val;
		begin
			@(negedge clk);
			awaddr  = addr;
			awvalid = 1'b1;
			wdata   = val;
			wstrb   = 4'hF;
			wvalid  = 1'b1;
			bready  = 1'b1;
			@(posedge clk);
			while (!awready || !wready) @(posedge clk);
			@(negedge clk);
			awvalid = 1'b0;
			wvalid  = 1'b0;
			@(posedge clk);
			while (!bvalid) @(posedge clk);
			@(negedge clk);
			bready  = 1'b0;
		end
	endtask

	task axi_read;
		input  [15:0] addr;
		output [31:0] val;
		begin
			@(negedge clk);
			araddr  = addr;
			arvalid = 1'b1;
			rready  = 1'b1;
			@(posedge clk);
			while (!arready) @(posedge clk);
			@(negedge clk);
			arvalid = 1'b0;
			@(posedge clk);
			while (!rvalid) @(posedge clk);
			val = rdata;
			@(negedge clk);
			rready  = 1'b0;
		end
	endtask

	initial begin
		err_cnt     = 0;
		cpu_reset   = 1'b1;
		mmcm_locked = 1'b0;
		awaddr      = 16'd0;
		awvalid     = 1'b0;
		wdata       = 32'd0;
		wstrb       = 4'h0;
		wvalid      = 1'b0;
		bready      = 1'b0;
		araddr      = 16'd0;
		arvalid     = 1'b0;
		rready      = 1'b0;

		/* 1. Under reset + unlocked MMCM: fan_pwm MUST be 0 (full speed) */
		repeat (10) begin
			@(posedge clk);
			#1;
			if (fan_pwm !== 1'b0) begin
				$display("FAIL [reset+unlocked]: fan_pwm=%b (expected 0)", fan_pwm);
				err_cnt = err_cnt + 1;
			end
		end

		/* 2. Reset deasserted, MMCM still unlocked: fan_pwm MUST remain 0 */
		cpu_reset = 1'b0;
		repeat (10) begin
			@(posedge clk);
			#1;
			if (fan_pwm !== 1'b0) begin
				$display("FAIL [unlocked]: fan_pwm=%b (expected 0)", fan_pwm);
				err_cnt = err_cnt + 1;
			end
		end

		/* 3. MMCM locks: default fan_en=1, fan_duty=255 -> fan_pwm MUST stay 0 across full 4096-cycle PWM period */
		mmcm_locked = 1'b1;
		@(posedge clk);
		axi_read(16'h0010, rd_val);
		if (rd_val !== 32'h0000_01FF) begin
			$display("FAIL [default reg]: FAN_PWM=0x%08x (expected 0x000001ff)", rd_val);
			err_cnt = err_cnt + 1;
		end
		for (i = 0; i < 4096; i = i + 1) begin
			@(posedge clk);
			#1;
			if (fan_pwm !== 1'b0) begin
				$display("FAIL [default duty=255]: cycle %0d fan_pwm=%b (expected 0)", i, fan_pwm);
				err_cnt = err_cnt + 1;
			end
		end

		/* 4. fan_en=0, fan_duty=0 -> fail-safe 100% duty => fan_pwm MUST be 0 */
		axi_write(16'h0010, 32'h0000_0000);
		for (i = 0; i < 4096; i = i + 1) begin
			@(posedge clk);
			#1;
			if (fan_pwm !== 1'b0) begin
				$display("FAIL [fan_en=0]: cycle %0d fan_pwm=%b (expected 0)", i, fan_pwm);
				err_cnt = err_cnt + 1;
			end
		end

		/* 5. fan_en=1, fan_duty=128 -> ~50% active-low duty */
		axi_write(16'h0010, 32'h0000_0180);
		low_cnt = 0;
		for (i = 0; i < 4096; i = i + 1) begin
			@(posedge clk);
			#1;
			if (fan_pwm === 1'b0)
				low_cnt = low_cnt + 1;
		end
		if (low_cnt != 2048) begin
			$display("FAIL [duty=128]: low_cnt=%0d (expected 2048)", low_cnt);
			err_cnt = err_cnt + 1;
		end

		/* 6. fan_en=1, fan_duty=0 -> clamped to FAN_MIN_DUTY=64 (25% full-speed floor: 1024/4096 low cycles),
		 *    while register readback still returns written duty=0; re-reset clamps fan_pwm to 0 */
		axi_write(16'h0010, 32'h0000_0100);
		axi_read(16'h0010, rd_val);
		if (rd_val !== 32'h0000_0100) begin
			$display("FAIL [duty=0 readback]: FAN_PWM=0x%08x (expected 0x00000100)", rd_val);
			err_cnt = err_cnt + 1;
		end
		low_cnt = 0;
		for (i = 0; i < 4096; i = i + 1) begin
			@(posedge clk);
			#1;
			if (fan_pwm === 1'b0)
				low_cnt = low_cnt + 1;
		end
		if (low_cnt != 1024) begin
			$display("FAIL [FAN_MIN_DUTY=64 floor]: low_cnt=%0d (expected 1024)", low_cnt);
			err_cnt = err_cnt + 1;
		end
		/* Wait for a high phase (fan_pwm==1) and verify re-reset immediately clamps to 0 */
		while (fan_pwm !== 1'b1) begin
			@(posedge clk);
			#1;
		end
		cpu_reset = 1'b1;
		#1;
		if (fan_pwm !== 1'b0) begin
			$display("FAIL [re-reset clamp]: fan_pwm=%b (expected 0)", fan_pwm);
			err_cnt = err_cnt + 1;
		end

		if (err_cnt == 0)
			$display("PASS mp_fan_pwm_tb: (all fail-safe & active-low PWM checks passed)");
		else
			$fatal(1, "FAIL: mp_fan_pwm_tb (%0d errors)", err_cnt);

		$finish;
	end
endmodule

`default_nettype wire
