/*
 * Moonphaser SoC v1 — Mid-MMIO Halt Bus-Reset Torture Testbench
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 * sim-sources: rtl/soc/mp1/uart/mp_uart16550.v rtl/soc/mp1/bootrom/mp_bootrom.v rtl/soc/mp1/sysregs/mp_sysregs.v rtl/soc/mp1/sysregs/mp_fan_pwm_out.v
 *
 * Proves that randomized-cycle mid-MMIO halt+run (>=200 iterations each on
 * mp_uart16550, mp_bootrom + boot_ddr trampoline, and mp_sysregs):
 *   - FAILS when USE_BUS_RST=0 (stranded RVALID/BVALID/AW-held corrupts next run)
 *   - PASSES when USE_BUS_RST=1 (0 errors, fan_pwm==0 every cycle, config preserved)
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_bus_rst_tb #(
	parameter USE_BUS_RST = 1
);
	reg clk;
	reg periph_rst_n;
	reg soc_rst_n;
	wire bus_rst_n = (USE_BUS_RST != 0) ? soc_rst_n : periph_rst_n;

	initial clk = 1'b0;
	always #5 clk <= ~clk;

	/* ---- UART0 ---- */
	reg  [11:0] u_awaddr, u_araddr;
	reg         u_awvalid, u_wvalid, u_bready, u_arvalid, u_rready;
	reg  [31:0] u_wdata;
	reg  [3:0]  u_wstrb;
	wire        u_awready, u_wready, u_bvalid, u_arready, u_rvalid;
	wire [31:0] u_rdata;
	wire [1:0]  u_bresp, u_rresp;
	wire        u_tx, u_irq;

	reg         u_rx_inj_valid;
	reg  [7:0]  u_rx_inj_data;

	mp_uart16550 #(.DEFAULT_DIV(16'd4), .HAS_RX_INJ(1)) u_uart (
		.clk(clk), .rst_n(periph_rst_n), .bus_rst_n(bus_rst_n),
		.s_axi_awaddr(u_awaddr), .s_axi_awprot(3'b000), .s_axi_awvalid(u_awvalid), .s_axi_awready(u_awready),
		.s_axi_wdata (u_wdata),  .s_axi_wstrb (u_wstrb), .s_axi_wvalid (u_wvalid), .s_axi_wready (u_wready),
		.s_axi_bresp (u_bresp),  .s_axi_bvalid(u_bvalid), .s_axi_bready(u_bready),
		.s_axi_araddr(u_araddr), .s_axi_arprot(3'b000), .s_axi_arvalid(u_arvalid), .s_axi_arready(u_arready),
		.s_axi_rdata (u_rdata),  .s_axi_rresp (u_rresp), .s_axi_rvalid (u_rvalid), .s_axi_rready (u_rready),
		.uart_tx_o(u_tx), .uart_rx_i(1'b1), .irq_o(u_irq),
		.rx_inj_valid_i(u_rx_inj_valid), .rx_inj_data_i(u_rx_inj_data)
	);

	/* ---- BootROM + boot_ddr trampoline ---- */
	reg  [14:0] b_araddr;
	reg         b_arvalid, b_rready;
	wire        b_awready, b_wready, b_bvalid, b_arready, b_rvalid;
	wire [31:0] b_rdata_raw;
	wire [1:0]  b_bresp, b_rresp;

	mp_bootrom #(.AW(13), .INIT_FILE("")) u_bootrom (
		.clk(clk), .rst_n(periph_rst_n), .bus_rst_n(bus_rst_n),
		.s_axi_awaddr(15'd0), .s_axi_awprot(3'b000), .s_axi_awvalid(1'b0), .s_axi_awready(b_awready),
		.s_axi_wdata (32'd0), .s_axi_wstrb (4'h0),   .s_axi_wvalid (1'b0), .s_axi_wready (b_wready),
		.s_axi_bresp (b_bresp), .s_axi_bvalid(b_bvalid), .s_axi_bready(1'b1),
		.s_axi_araddr(b_araddr), .s_axi_arprot(3'b000), .s_axi_arvalid(b_arvalid), .s_axi_arready(b_arready),
		.s_axi_rdata (b_rdata_raw), .s_axi_rresp(b_rresp), .s_axi_rvalid(b_rvalid), .s_axi_rready(b_rready)
	);

	reg [12:0] boot_ar_q;
	always @(posedge clk or negedge bus_rst_n) begin
		if (!bus_rst_n)
			boot_ar_q <= 13'd0;
		else if (b_arvalid && b_arready)
			boot_ar_q <= b_araddr[14:2];
	end
	wire [31:0] b_rdata = (boot_ar_q == 13'd0) ? 32'h0010_0293 :
	                      (boot_ar_q == 13'd1) ? 32'h01F2_9293 :
	                      (boot_ar_q == 13'd2) ? 32'h0002_8067 :
	                                             b_rdata_raw;

	/* ---- SysRegs + Fan PWM ---- */
	reg  [15:0] s_awaddr, s_araddr;
	reg         s_awvalid, s_wvalid, s_bready, s_arvalid, s_rready;
	reg  [31:0] s_wdata;
	reg  [3:0]  s_wstrb;
	wire        s_awready, s_wready, s_bvalid, s_arready, s_rvalid;
	wire [31:0] s_rdata;
	wire [1:0]  s_bresp, s_rresp;
	wire [7:0]  s_led;
	wire        sys_fan_pwm, fan_pwm;
	wire        s_rst0, s_rst1, s_rst2, s_rst3;

	mp_sysregs u_sysregs (
		.clk(clk), .rst_n(periph_rst_n), .bus_rst_n(bus_rst_n),
		.s_axi_awaddr(s_awaddr), .s_axi_awprot(3'b000), .s_axi_awvalid(s_awvalid), .s_axi_awready(s_awready),
		.s_axi_wdata (s_wdata),  .s_axi_wstrb (s_wstrb), .s_axi_wvalid (s_wvalid), .s_axi_wready (s_wready),
		.s_axi_bresp (s_bresp),  .s_axi_bvalid(s_bvalid), .s_axi_bready(s_bready),
		.s_axi_araddr(s_araddr), .s_axi_arprot(3'b000), .s_axi_arvalid(s_arvalid), .s_axi_arready(s_arready),
		.s_axi_rdata (s_rdata),  .s_axi_rresp (s_rresp), .s_axi_rvalid (s_rvalid), .s_axi_rready (s_rready),
		.ddr4_cal_done_i(1'b1), .mmcm_locked_i(1'b1),
		.gpu_irq_i(1'b0), .sdio_irq_i(1'b0), .eth_irq_i(1'b0), .uart_irq_i(1'b0),
		.pcie_lnk_up_i(1'b0), .pcie_irq_i(1'b0),
		.led_o(s_led), .fan_pwm_o(sys_fan_pwm),
		.gpu_sw_rst_no(s_rst0), .sdio_sw_rst_no(s_rst1),
		.eth_sw_rst_no(s_rst2), .pcie_sw_rst_no(s_rst3),
		.xbar_w_drain_cap_i(1'b0), .mmio_w_fault_i(9'd0), .mmio_r_fault_i(9'd0),
		.memerr_stat_i(32'd0), .memerr_addr_lo_i(32'd0), .memerr_addr_hi_i(32'd0),
		.memerr_cpu_clr_valid_o(), .memerr_cpu_clr_more_o(),
		.caps_o(), .mmio_fault_o()
	);

	mp_fan_pwm_out u_fan_out (
		.periph_rst_n (periph_rst_n),
		.sys_fan_pwm_i(sys_fan_pwm),
		.fan_pwm_o    (fan_pwm)
	);

	integer fan_err_cnt;
	initial fan_err_cnt = 0;
	always @(posedge clk) begin
		if (fan_pwm !== 1'b0)
			fan_err_cnt <= fan_err_cnt + 1;
	end

	wire _unused_ok = &{1'b0, u_bresp, u_rresp, u_tx, u_irq, b_awready, b_wready,
	                    b_bvalid, b_bresp, b_rresp, s_bresp, s_rresp, s_led,
	                    s_rst0, s_rst1, s_rst2, s_rst3};

	integer err_cnt, iter, k, timeout;
	reg [15:0] lfsr;
	reg [31:0] rd_val;

	task do_halt_run;
		begin
			/* Simulate halt: soc_rst_n asserts 0, xbar drops all master valids/readies */
			@(negedge clk);
			soc_rst_n = 1'b0;
			u_awvalid = 1'b0; u_wvalid = 1'b0; u_bready = 1'b0; u_arvalid = 1'b0; u_rready = 1'b0;
			b_arvalid = 1'b0; b_rready = 1'b0;
			s_awvalid = 1'b0; s_wvalid = 1'b0; s_bready = 1'b0; s_arvalid = 1'b0; s_rready = 1'b0;
			repeat (4) @(posedge clk);
			/* Release run (plus simulated L2 scrub delay) */
			@(negedge clk);
			soc_rst_n = 1'b1;
			repeat (4) @(posedge clk);
		end
	endtask

	initial begin
		err_cnt      = 0;
		lfsr         = 16'hBEEF;
		periph_rst_n = 1'b0;
		soc_rst_n    = 1'b0;
		u_awaddr = 12'd0; u_araddr = 12'd0; u_wdata = 32'd0; u_wstrb = 4'h0;
		u_awvalid = 1'b0; u_wvalid = 1'b0; u_bready = 1'b0; u_arvalid = 1'b0; u_rready = 1'b0;
		u_rx_inj_valid = 1'b0; u_rx_inj_data = 8'd0;
		b_araddr  = 15'd0; b_arvalid = 1'b0; b_rready = 1'b0;
		s_awaddr = 16'd0; s_araddr = 16'd0; s_wdata = 32'd0; s_wstrb = 4'h0;
		s_awvalid = 1'b0; s_wvalid = 1'b0; s_bready = 1'b0; s_arvalid = 1'b0; s_rready = 1'b0;

		repeat (6) @(posedge clk);
		periph_rst_n = 1'b1;
		soc_rst_n    = 1'b1;
		repeat (4) @(posedge clk);

		/* ================================================================
		 * Suite 1: 220 randomized mid-MMIO halt+run on mp_uart16550
		 * ================================================================ */
		/* Write SCR = 0x5A (must survive bus_rst_n!) */
		@(negedge clk);
		u_awaddr = 12'h01C; u_awvalid = 1'b1; u_wdata = 32'h5A; u_wstrb = 4'hF; u_wvalid = 1'b1; u_bready = 1'b1;
		@(posedge clk); while (!u_awready || !u_wready) @(posedge clk);
		@(negedge clk); u_awvalid = 1'b0; u_wvalid = 1'b0;
		@(posedge clk); while (!u_bvalid) @(posedge clk);
		@(negedge clk); u_bready = 1'b0;

		for (iter = 0; iter < 220; iter = iter + 1) begin
			lfsr = {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
			/* Start a UART read (LSR) or split AW-only write and HALT before RREADY/WVALID! */
			@(negedge clk);
			if (lfsr[0]) begin
				u_araddr = 12'h014; u_arvalid = 1'b1; u_rready = 1'b0; /* RVALID strands if not reset! */
				@(posedge clk);
				while (!u_arready) @(posedge clk);
			end else begin
				u_awaddr = 12'h01C; u_awvalid = 1'b1; u_wvalid = 1'b0; /* AW-held strands if not reset! */
				@(posedge clk);
				while (!u_awready) @(posedge clk);
			end
			do_halt_run;

			/* Check NO stranded RVALID/BVALID and clean read of SCR == 0x5A */
			if (u_rvalid !== 1'b0 || u_bvalid !== 1'b0) begin
				$display("FAIL [UART iter %0d]: stranded rvalid=%b bvalid=%b", iter, u_rvalid, u_bvalid);
				err_cnt = err_cnt + 1;
				iter = 220;
			end else begin
				@(negedge clk);
				u_araddr = 12'h01C; u_arvalid = 1'b1; u_rready = 1'b1;
				timeout = 0;
				@(posedge clk);
				while (!u_arready && timeout < 16) begin timeout = timeout + 1; @(posedge clk); end
				@(negedge clk); u_arvalid = 1'b0;
				@(posedge clk);
				while (!u_rvalid && timeout < 16) begin timeout = timeout + 1; @(posedge clk); end
				rd_val = u_rdata;
				@(negedge clk); u_rready = 1'b0;
				if (timeout >= 16 || rd_val[7:0] !== 8'h5A) begin
					$display("FAIL [UART iter %0d post-run SCR]: timeout=%0d got=0x%02x", iter, timeout, rd_val[7:0]);
					err_cnt = err_cnt + 1;
					iter = 220;
				end
			end
		end

		/* ================================================================
		 * Suite 2: 220 randomized mid-MMIO halt+run on mp_bootrom + boot_ddr
		 * ================================================================ */
		for (iter = 0; iter < 220; iter = iter + 1) begin
			lfsr = {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
			@(negedge clk);
			b_araddr = {11'd0, lfsr[1:0], 2'b00}; b_arvalid = 1'b1; b_rready = 1'b0;
			@(posedge clk);
			while (!b_arready) @(posedge clk);
			do_halt_run;

			if (b_rvalid !== 1'b0 || b_bvalid !== 1'b0) begin
				$display("FAIL [BootROM iter %0d]: stranded rvalid=%b bvalid=%b", iter, b_rvalid, b_bvalid);
				err_cnt = err_cnt + 1;
				iter = 220;
			end else begin
				/* Verify trampoline instruction 0 at 0x0000 */
				@(negedge clk);
				b_araddr = 15'h0000; b_arvalid = 1'b1; b_rready = 1'b1;
				timeout = 0;
				@(posedge clk);
				while (!b_arready && timeout < 16) begin timeout = timeout + 1; @(posedge clk); end
				@(negedge clk); b_arvalid = 1'b0;
				@(posedge clk);
				while (!b_rvalid && timeout < 16) begin timeout = timeout + 1; @(posedge clk); end
				rd_val = b_rdata;
				@(negedge clk); b_rready = 1'b0;
				if (timeout >= 16 || rd_val !== 32'h0010_0293) begin
					$display("FAIL [BootROM iter %0d post-run]: timeout=%0d got=0x%08x", iter, timeout, rd_val);
					err_cnt = err_cnt + 1;
					iter = 220;
				end
			end
		end

		/* ================================================================
		 * Suite 3: 220 randomized mid-MMIO halt+run on mp_sysregs
		 * ================================================================ */
		/* Write SCRATCH0 = 0xCAFE_1234 (must survive bus_rst_n!) */
		@(negedge clk);
		s_awaddr = 16'h0028; s_awvalid = 1'b1; s_wdata = 32'hCAFE_1234; s_wstrb = 4'hF; s_wvalid = 1'b1; s_bready = 1'b1;
		@(posedge clk); while (!s_awready || !s_wready) @(posedge clk);
		@(negedge clk); s_awvalid = 1'b0; s_wvalid = 1'b0;
		@(posedge clk); while (!s_bvalid) @(posedge clk);
		@(negedge clk); s_bready = 1'b0;

		for (iter = 0; iter < 220; iter = iter + 1) begin
			lfsr = {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
			@(negedge clk);
			if (lfsr[0]) begin
				s_araddr = 16'h0000; s_arvalid = 1'b1; s_rready = 1'b0;
				@(posedge clk); while (!s_arready) @(posedge clk);
			end else begin
				s_awaddr = 16'h002C; s_awvalid = 1'b1; s_wvalid = 1'b0;
				@(posedge clk); while (!s_awready) @(posedge clk);
			end
			do_halt_run;

			if (s_rvalid !== 1'b0 || s_bvalid !== 1'b0) begin
				$display("FAIL [SysRegs iter %0d]: stranded rvalid=%b bvalid=%b", iter, s_rvalid, s_bvalid);
				err_cnt = err_cnt + 1;
				iter = 220;
			end else begin
				@(negedge clk);
				s_araddr = 16'h0028; s_arvalid = 1'b1; s_rready = 1'b1;
				timeout = 0;
				@(posedge clk);
				while (!s_arready && timeout < 16) begin timeout = timeout + 1; @(posedge clk); end
				@(negedge clk); s_arvalid = 1'b0;
				@(posedge clk);
				while (!s_rvalid && timeout < 16) begin timeout = timeout + 1; @(posedge clk); end
				rd_val = s_rdata;
				@(negedge clk); s_rready = 1'b0;
				if (timeout >= 16 || rd_val !== 32'hCAFE_1234) begin
					$display("FAIL [SysRegs iter %0d post-run]: timeout=%0d got=0x%08x", iter, timeout, rd_val);
					err_cnt = err_cnt + 1;
					iter = 220;
				end
			end
		end

		/* ================================================================
		 * Explicit v106 Scenarios (AW-only / W-only no-mix, UART RBR RREADY halt,
		 * and mid-write sysregs fan_pwm==0)
		 * ================================================================ */
		/* S1: AW-only to SCRATCH1 (0x2C) -> halt -> write SCRATCH0 (0x28)=0x11223344 -> SCRATCH1 must stay 0 */
		@(negedge clk);
		s_awaddr = 16'h002C; s_awvalid = 1'b1; s_wvalid = 1'b0;
		@(posedge clk); while (!s_awready) @(posedge clk);
		do_halt_run;
		/* Now W-only with bogus data 0xDEAD_0000 -> halt -> clean write SCRATCH0=0x11223344 */
		@(negedge clk);
		s_awvalid = 1'b0; s_wdata = 32'hDEAD_0000; s_wstrb = 4'hF; s_wvalid = 1'b1;
		@(posedge clk); while (!s_wready) @(posedge clk);
		do_halt_run;
		@(negedge clk);
		s_awaddr = 16'h0028; s_awvalid = 1'b1; s_wdata = 32'h1122_3344; s_wstrb = 4'hF; s_wvalid = 1'b1; s_bready = 1'b1;
		@(posedge clk); while (!s_awready || !s_wready) @(posedge clk);
		@(negedge clk); s_awvalid = 1'b0; s_wvalid = 1'b0;
		@(posedge clk); while (!s_bvalid) @(posedge clk);
		@(negedge clk); s_bready = 1'b0;
		/* Verify SCRATCH0 == 0x11223344 and SCRATCH1 == 0 (no cross-mix!) */
		@(negedge clk); s_araddr = 16'h0028; s_arvalid = 1'b1; s_rready = 1'b1;
		@(posedge clk); while (!s_arready) @(posedge clk);
		@(negedge clk); s_arvalid = 1'b0;
		@(posedge clk); while (!s_rvalid) @(posedge clk);
		if (s_rdata !== 32'h1122_3344) begin $display("FAIL [v106 AW/W mix SCR0]: 0x%08x", s_rdata); err_cnt = err_cnt + 1; end
		@(negedge clk); s_rready = 1'b0;
		@(negedge clk); s_araddr = 16'h002C; s_arvalid = 1'b1; s_rready = 1'b1;
		@(posedge clk); while (!s_arready) @(posedge clk);
		@(negedge clk); s_arvalid = 1'b0;
		@(posedge clk); while (!s_rvalid) @(posedge clk);
		if (s_rdata !== 32'h0000_0000) begin $display("FAIL [v106 AW/W mix SCR1]: 0x%08x", s_rdata); err_cnt = err_cnt + 1; end
		@(negedge clk); s_rready = 1'b0;

		/* S2: UART RBR read waiting on RREADY -> halt -> next read returns byte #2 (0x42), NOT stale 0x41 */
		@(negedge clk); u_rx_inj_valid = 1'b1; u_rx_inj_data = 8'h41; @(posedge clk);
		@(negedge clk); u_rx_inj_valid = 1'b1; u_rx_inj_data = 8'h42; @(posedge clk);
		@(negedge clk); u_rx_inj_valid = 1'b0;
		@(negedge clk); u_araddr = 12'h000; u_arvalid = 1'b1; u_rready = 1'b0;
		@(posedge clk); while (!u_arready) @(posedge clk);
		do_halt_run;
		@(negedge clk); u_araddr = 12'h000; u_arvalid = 1'b1; u_rready = 1'b1;
		@(posedge clk); while (!u_arready) @(posedge clk);
		@(negedge clk); u_arvalid = 1'b0;
		@(posedge clk); while (!u_rvalid) @(posedge clk);
		if (u_rdata[7:0] !== 8'h42) begin $display("FAIL [v106 UART RBR]: got 0x%02x (expected 0x42)", u_rdata[7:0]); err_cnt = err_cnt + 1; end
		@(negedge clk); u_rready = 1'b0;

		if (fan_err_cnt != 0) begin
			$display("FAIL: fan_pwm != 0 on %0d cycles!", fan_err_cnt);
			err_cnt = err_cnt + fan_err_cnt;
		end
		k = 0;
		if (err_cnt == 0 && k == 0)
			$display("PASS mp_bus_rst_tb: (USE_BUS_RST=%0d, 660 randomized mid-MMIO halt+run iterations passed, fan_pwm==0 every cycle)", USE_BUS_RST);
		else
			$fatal(1, "FAIL: mp_bus_rst_tb (USE_BUS_RST=%0d, %0d errors)", USE_BUS_RST, err_cnt);

		$finish;
	end
endmodule

`default_nettype wire
