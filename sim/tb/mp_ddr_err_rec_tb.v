/*
 * Moonphaser SoC v1 — DDR Error Recorder Block & Conflict Testbench
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 *
 * sim-sources: rtl/gpu/atg3-ultrascale+/lib/arith/am_add.v rtl/soc/mp1/sysregs/mp_ddr_err_rec.v rtl/soc/mp1/sysregs/mp_sysregs.v
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_ddr_err_rec_tb;
	reg clk = 1'b0;
	always #5 clk = ~clk; /* 100 MHz */

	reg rst_n     = 1'b0;
	reg bus_rst_n = 1'b0;

	/* Passive AXI4 stimulus */
	reg  [35:0] awaddr  = 36'd0;
	reg  [3:0]  awcache = 4'd0;
	reg         awvalid = 1'b0;
	reg         awready = 1'b0;
	reg  [1:0]  bresp   = 2'b00;
	reg         bvalid  = 1'b0;
	reg         bready  = 1'b0;

	reg  [35:0] araddr  = 36'd0;
	reg  [3:0]  arcache = 4'd0;
	reg         arvalid = 1'b0;
	reg         arready = 1'b0;
	reg  [1:0]  rresp   = 2'b00;
	reg         rlast   = 1'b0;
	reg         rvalid  = 1'b0;
	reg         rready  = 1'b0;

	/* Clear controls (direct or via SysRegs) */
	reg         use_sysregs_clr = 1'b0;
	reg         drv_cpu_clr_v   = 1'b0;
	reg         drv_cpu_clr_m   = 1'b0;
	reg         drv_jtag_clr    = 1'b0;

	wire        sr_cpu_clr_v, sr_cpu_clr_m;
	wire        eff_cpu_clr_v = use_sysregs_clr ? sr_cpu_clr_v : drv_cpu_clr_v;
	wire        eff_cpu_clr_m = use_sysregs_clr ? sr_cpu_clr_m : drv_cpu_clr_m;

	wire [31:0] memerr_stat, memerr_addr_lo, memerr_addr_hi;

	mp_ddr_err_rec u_dut (
		.clk             (clk),
		.rst_n           (rst_n),
		.bus_rst_n       (bus_rst_n),
		.awaddr_i        (awaddr),
		.awcache_i       (awcache),
		.awvalid_i       (awvalid),
		.awready_i       (awready),
		.bresp_i         (bresp),
		.bvalid_i        (bvalid),
		.bready_i        (bready),
		.araddr_i        (araddr),
		.arcache_i       (arcache),
		.arvalid_i       (arvalid),
		.arready_i       (arready),
		.rresp_i         (rresp),
		.rlast_i         (rlast),
		.rvalid_i        (rvalid),
		.rready_i        (rready),
		.cpu_clr_valid_i (eff_cpu_clr_v),
		.cpu_clr_more_i  (eff_cpu_clr_m),
		.jtag_clr_i      (drv_jtag_clr),
		.memerr_stat_o   (memerr_stat),
		.memerr_addr_lo_o(memerr_addr_lo),
		.memerr_addr_hi_o(memerr_addr_hi)
	);

	/* SysRegs for AXI4-Lite W1C + byte strobe + address consistency checks */
	reg  [15:0] sr_awaddr = 16'd0, sr_araddr = 16'd0;
	reg         sr_awvalid = 1'b0, sr_wvalid = 1'b0, sr_arvalid = 1'b0;
	reg  [31:0] sr_wdata = 32'd0;
	reg  [3:0]  sr_wstrb = 4'hF;
	wire        sr_awready, sr_wready, sr_bvalid, sr_arready, sr_rvalid;
	wire [1:0]  sr_bresp, sr_rresp;
	wire [31:0] sr_rdata;

	mp_sysregs u_sysregs (
		.clk(clk), .rst_n(rst_n), .bus_rst_n(bus_rst_n),
		.s_axi_awaddr(sr_awaddr), .s_axi_awprot(3'b000), .s_axi_awvalid(sr_awvalid), .s_axi_awready(sr_awready),
		.s_axi_wdata(sr_wdata), .s_axi_wstrb(sr_wstrb), .s_axi_wvalid(sr_wvalid), .s_axi_wready(sr_wready),
		.s_axi_bresp(sr_bresp), .s_axi_bvalid(sr_bvalid), .s_axi_bready(1'b1),
		.s_axi_araddr(sr_araddr), .s_axi_arprot(3'b000), .s_axi_arvalid(sr_arvalid), .s_axi_arready(sr_arready),
		.s_axi_rdata(sr_rdata), .s_axi_rresp(sr_rresp), .s_axi_rvalid(sr_rvalid), .s_axi_rready(1'b1),
		.ddr4_cal_done_i(1'b1), .mmcm_locked_i(1'b1),
		.gpu_irq_i(1'b0), .sdio_irq_i(1'b0), .eth_irq_i(1'b0), .uart_irq_i(1'b0),
		.pcie_lnk_up_i(1'b0), .pcie_irq_i(1'b0),
		.led_o(), .fan_pwm_o(),
		.gpu_sw_rst_no(), .sdio_sw_rst_no(), .eth_sw_rst_no(), .pcie_sw_rst_no(),
		.xbar_w_drain_cap_i(1'b1), .mmio_w_fault_i(9'd0), .mmio_r_fault_i(9'd0),
		.memerr_stat_i(memerr_stat), .memerr_addr_lo_i(memerr_addr_lo), .memerr_addr_hi_i(memerr_addr_hi),
		.memerr_cpu_clr_valid_o(sr_cpu_clr_v), .memerr_cpu_clr_more_o(sr_cpu_clr_m),
		.caps_o(), .mmio_fault_o()
	);

	/* Behavioral reference model for cycle-by-cycle conflict checking */
	reg        ref_en = 1'b0;
	reg        ref_v, ref_m, ref_kind;
	reg [1:0]  ref_resp;
	reg [15:0] ref_cnt;
	reg [29:0] ref_addr;
	reg        ref_w_in, ref_w_ok;
	reg [29:0] ref_w_addr;
	reg        ref_r_in, ref_r_ok, ref_r_err;
	reg [1:0]  ref_r_resp;
	reg [29:0] ref_r_addr;

	integer errs = 0;

	task check_eq32;
		input [31:0] got;
		input [31:0] exp;
		input [8*48-1:0] label;
		begin
			if (got !== exp) begin
				$display("FAIL [%0s]: got 0x%08x exp 0x%08x at t=%0t", label, got, exp, $time);
				errs = errs + 1;
			end
		end
	endtask

	task tick;
		begin
			@(posedge clk);
			#1;
		end
	endtask

	task reset_all;
		begin
			ref_en = 1'b0;
			rst_n = 1'b0;
			bus_rst_n = 1'b0;
			awvalid = 0; awready = 0; bvalid = 0; bready = 0;
			arvalid = 0; arready = 0; rvalid = 0; rready = 0; rlast = 0;
			drv_cpu_clr_v = 0; drv_cpu_clr_m = 0; drv_jtag_clr = 0;
			repeat (3) tick();
			rst_n = 1'b1;
			bus_rst_n = 1'b1;
			tick();
		end
	endtask

	task sync_ref_from_dut;
		begin
			ref_v    = memerr_stat[0];
			ref_m    = memerr_stat[1];
			ref_kind = memerr_stat[4];
			ref_resp = memerr_stat[9:8];
			ref_cnt  = memerr_stat[31:16];
			ref_addr = {memerr_addr_hi[3:0], memerr_addr_lo[31:6]};
			ref_w_in = 1'b0; ref_w_ok = 1'b0; ref_w_addr = 30'd0;
			ref_r_in = 1'b0; ref_r_ok = 1'b0; ref_r_err = 1'b0; ref_r_resp = 2'b00; ref_r_addr = 30'd0;
		end
	endtask

	/* Reference model step on every posedge when ref_en == 1 */
	always @(posedge clk) begin
		if (ref_en && rst_n && bus_rst_n) begin : ref_step
			reg wev, rev;
			reg [1:0] rrp;
			reg nv, nm;
			reg [16:0] ncnt;

			wev = bvalid && bready && ref_w_in && ref_w_ok && (bresp != 2'b00);
			rrp = ref_r_err ? ref_r_resp : rresp;
			rev = rvalid && rready && rlast && ref_r_in && ref_r_ok && (ref_r_err || (rresp != 2'b00));

			/* Update in-flight */
			if (awvalid && awready) begin
				ref_w_in   <= 1'b1;
				ref_w_ok   <= (awcache == 4'b0011) && (awaddr[35:30] == 6'b000010);
				ref_w_addr <= awaddr[35:6];
			end else if (bvalid && bready) begin
				ref_w_in   <= 1'b0;
			end

			if (arvalid && arready) begin
				ref_r_in   <= 1'b1;
				ref_r_ok   <= (arcache == 4'b0011) && (araddr[35:30] == 6'b000010);
				ref_r_addr <= araddr[35:6];
				ref_r_err  <= 1'b0;
				ref_r_resp <= 2'b00;
			end else if (rvalid && rready && rlast) begin
				ref_r_in   <= 1'b0;
				ref_r_err  <= 1'b0;
				ref_r_resp <= 2'b00;
			end else if (rvalid && rready && ref_r_in && !ref_r_err && (rresp != 2'b00)) begin
				ref_r_err  <= 1'b1;
				ref_r_resp <= rresp;
			end

			/* Clears first */
			nv   = drv_jtag_clr ? 1'b0 : (eff_cpu_clr_v ? 1'b0 : ref_v);
			nm   = drv_jtag_clr ? 1'b0 : (eff_cpu_clr_m ? 1'b0 : ref_m);
			ncnt = {1'b0, (drv_jtag_clr ? 16'd0 : ref_cnt)} + (wev ? 17'd1 : 17'd0) + (rev ? 17'd1 : 17'd0);
			ref_cnt <= ncnt[16] ? 16'hFFFF : ncnt[15:0];

			if (wev && rev) begin
				ref_v <= 1'b1;
				ref_m <= 1'b1;
				if (!nv) begin
					ref_kind <= 1'b0;
					ref_resp <= bresp;
					ref_addr <= ref_w_addr;
				end
			end else if (wev) begin
				ref_v <= 1'b1;
				if (!nv) begin
					ref_m    <= nm;
					ref_kind <= 1'b0;
					ref_resp <= bresp;
					ref_addr <= ref_w_addr;
				end else begin
					ref_m <= 1'b1;
				end
			end else if (rev) begin
				ref_v <= 1'b1;
				if (!nv) begin
					ref_m    <= nm;
					ref_kind <= 1'b1;
					ref_resp <= rrp;
					ref_addr <= ref_r_addr;
				end else begin
					ref_m <= 1'b1;
				end
			end else begin
				ref_v <= nv;
				ref_m <= nm;
				if (drv_jtag_clr) begin
					ref_kind <= 1'b0;
					ref_resp <= 2'b00;
					ref_addr <= 30'd0;
				end
			end
		end
	end

	task check_ref;
		input [8*40-1:0] label;
		reg [31:0] exp_stat, exp_lo, exp_hi;
		begin
			exp_stat = {ref_cnt, 6'd0, ref_resp, 3'd0, ref_kind, 2'd0, ref_m, ref_v};
			exp_lo   = {ref_addr[25:0], 6'd0};
			exp_hi   = {28'd0, ref_addr[29:26]};
			if (memerr_stat !== exp_stat || memerr_addr_lo !== exp_lo || memerr_addr_hi !== exp_hi) begin
				$display("FAIL [ref %0s]: stat=%08x/%08x lo=%08x/%08x hi=%08x/%08x",
					label, memerr_stat, exp_stat, memerr_addr_lo, exp_lo, memerr_addr_hi, exp_hi);
				errs = errs + 1;
			end
		end
	endtask

	task send_wr;
		input [35:0] addr;
		input [3:0]  cache;
		input [1:0]  resp;
		begin
			awaddr = addr; awcache = cache; awvalid = 1; awready = 1;
			tick();
			awvalid = 0; awready = 0;
			bresp = resp; bvalid = 1; bready = 1;
			tick();
			bvalid = 0; bready = 0;
		end
	endtask

	task send_rd_burst4;
		input [35:0] addr;
		input [3:0]  cache;
		input [1:0]  r0, r1, r2, r3;
		begin
			araddr = addr; arcache = cache; arvalid = 1; arready = 1;
			tick();
			arvalid = 0; arready = 0;
			rvalid = 1; rready = 1;
			rresp = r0; rlast = 0; tick();
			rresp = r1; rlast = 0; tick();
			rresp = r2; rlast = 0; tick();
			rresp = r3; rlast = 1; tick();
			rvalid = 0; rready = 0; rlast = 0;
		end
	endtask

	task sr_write;
		input [15:0] addr;
		input [31:0] data;
		input [3:0]  strb;
		begin
			sr_awaddr = addr; sr_awvalid = 1;
			sr_wdata  = data; sr_wstrb = strb; sr_wvalid = 1;
			tick();
			sr_awvalid = 0; sr_wvalid = 0;
			while (!sr_bvalid) tick();
			tick();
		end
	endtask

	task sr_read;
		input  [15:0] addr;
		output [31:0] data;
		begin
			sr_araddr = addr; sr_arvalid = 1;
			tick();
			sr_arvalid = 0;
			while (!sr_rvalid) tick();
			data = sr_rdata;
			tick();
		end
	endtask

	integer d, cyc, i;
	reg [3:0]  d_off;
	reg [31:0] rtmp, s1, lo1, hi1, s2;

	initial begin
		/* ================================================================= */
		/* 1. Basic filtering (DDR L2-only vs uncached/non-DDR)              */
		/* ================================================================= */
		reset_all();
		/* Uncached DDR write/read error -> ignored */
		send_wr(36'h0_8000_0040, 4'b0000, 2'b10);
		send_rd_burst4(36'h0_8000_0080, 4'b0000, 2'b11, 2'b00, 2'b00, 2'b00);
		/* BootROM / MMIO / out-of-DDR-range cacheable write error -> ignored */
		send_wr(36'h0_0001_0000, 4'b0011, 2'b10);
		send_wr(36'h0_1001_0000, 4'b0011, 2'b10);
		send_wr(36'h0_7FFF_FFC0, 4'b0011, 2'b10);
		send_wr(36'h0_C000_0000, 4'b0011, 2'b10);
		send_wr(36'h1_8000_0000, 4'b0011, 2'b10);
		/* Out-of-DDR-range cacheable read error -> ignored (below base, above end, upper bits differ) */
		send_rd_burst4(36'h0_7FFF_FFC0, 4'b0011, 2'b10, 2'b00, 2'b00, 2'b00);
		check_eq32(memerr_stat, 32'h0000_0000, "rd_below_ddr_base_ignored");
		send_rd_burst4(36'h0_C000_0000, 4'b0011, 2'b11, 2'b00, 2'b00, 2'b00);
		check_eq32(memerr_stat, 32'h0000_0000, "rd_above_ddr_end_ignored");
		send_rd_burst4(36'h1_8000_0000, 4'b0011, 2'b10, 2'b00, 2'b00, 2'b00);
		check_eq32(memerr_stat, 32'h0000_0000, "rd_upper_bits_ignored");
		/* Normal OKAY DDR write/read -> ignored */
		send_wr(36'h0_8000_1000, 4'b0011, 2'b00);
		send_rd_burst4(36'h0_8000_1040, 4'b0011, 2'b00, 2'b00, 2'b00, 2'b00);
		/* DDR stalled 1000 cycles (valid && !ready) -> ignored */
		awaddr = 36'h0_8000_2000; awcache = 4'b0011; awvalid = 1; awready = 0;
		repeat (1000) tick();
		awvalid = 0;
		check_eq32(memerr_stat, 32'h0000_0000, "filter_no_false_rec");

		/* ================================================================= */
		/* 2. Burst mid-beat error & mixed SLVERR/DECERR (first error wins)  */
		/* ================================================================= */
		/* Beat 1 SLVERR, Beat 2 DECERR -> must record FIRST non-zero (SLVERR=2) once on rlast */
		send_rd_burst4(36'h0_8123_4580, 4'b0011, 2'b00, 2'b10, 2'b11, 2'b00);
		check_eq32(memerr_stat, 32'h0001_0211, "burst_slverr_first");
		check_eq32(memerr_addr_lo, 32'h8123_4580, "burst_slverr_lo");
		check_eq32(memerr_addr_hi, 32'h0000_0000, "burst_slverr_hi");

		/* Clear via JTAG, then DECERR before SLVERR -> DECERR=3 wins */
		drv_jtag_clr = 1; tick(); drv_jtag_clr = 0;
		send_rd_burst4(36'h0_BF00_00C0, 4'b0011, 2'b11, 2'b10, 2'b00, 2'b00);
		check_eq32(memerr_stat, 32'h0001_0311, "burst_decerr_first");
		check_eq32(memerr_addr_lo, 32'hBF00_00C0, "burst_decerr_lo");

		/* Earlier beat error + different error on rlast: SLVERR -> DECERR (first wins) */
		drv_jtag_clr = 1; tick(); drv_jtag_clr = 0;
		send_rd_burst4(36'h0_8123_45C0, 4'b0011, 2'b10, 2'b00, 2'b00, 2'b11);
		check_eq32(memerr_stat, 32'h0001_0211, "burst_slverr_to_rlast_decerr");
		check_eq32(memerr_addr_lo, 32'h8123_45C0, "burst_slverr_to_rlast_lo");
		check_eq32(memerr_addr_hi, 32'h0000_0000, "burst_slverr_to_rlast_hi");

		/* Earlier beat error + different error on rlast: DECERR -> SLVERR (first wins) */
		drv_jtag_clr = 1; tick(); drv_jtag_clr = 0;
		send_rd_burst4(36'h0_BF00_0100, 4'b0011, 2'b11, 2'b00, 2'b00, 2'b10);
		check_eq32(memerr_stat, 32'h0001_0311, "burst_decerr_to_rlast_slverr");
		check_eq32(memerr_addr_lo, 32'hBF00_0100, "burst_decerr_to_rlast_lo");
		check_eq32(memerr_addr_hi, 32'h0000_0000, "burst_decerr_to_rlast_hi");

		/* Consecutive penultimate + rlast beats: SLVERR -> DECERR and DECERR -> SLVERR */
		drv_jtag_clr = 1; tick(); drv_jtag_clr = 0;
		send_rd_burst4(36'h0_8123_4600, 4'b0011, 2'b00, 2'b00, 2'b10, 2'b11);
		check_eq32(memerr_stat, 32'h0001_0211, "burst_b2_slverr_b3_decerr");
		drv_jtag_clr = 1; tick(); drv_jtag_clr = 0;
		send_rd_burst4(36'h0_BF00_0140, 4'b0011, 2'b00, 2'b00, 2'b11, 2'b10);
		check_eq32(memerr_stat, 32'h0001_0311, "burst_b2_decerr_b3_slverr");

		/* Error on last beat only -> must record */
		drv_jtag_clr = 1; tick(); drv_jtag_clr = 0;
		send_rd_burst4(36'h0_8200_0040, 4'b0011, 2'b00, 2'b00, 2'b00, 2'b10);
		check_eq32(memerr_stat, 32'h0001_0211, "burst_last_beat_err");
		check_eq32(memerr_addr_lo, 32'h8200_0040, "burst_last_beat_lo");
		check_eq32(memerr_addr_hi, 32'h0000_0000, "burst_last_beat_hi");

		/* Second read error while VALID=1 must NOT overwrite first recorded error */
		send_rd_burst4(36'h0_8300_0080, 4'b0011, 2'b11, 2'b00, 2'b00, 2'b00);
		check_eq32(memerr_stat, 32'h0002_0213, "second_rd_err_keeps_first_stat");
		check_eq32(memerr_addr_lo, 32'h8200_0040, "second_rd_err_keeps_first_lo");
		check_eq32(memerr_addr_hi, 32'h0000_0000, "second_rd_err_keeps_first_hi");

		/* Changing awaddr/awcache before B arrives preserves address latched at AW handshake */
		drv_jtag_clr = 1; tick(); drv_jtag_clr = 0;
		awaddr = 36'h0_8012_3400; awcache = 4'b0011; awvalid = 1; awready = 1; tick();
		awvalid = 0; awready = 0;
		awaddr = 36'h0_8099_9900; awcache = 4'b0000;
		tick(); tick();
		bresp = 2'b10; bvalid = 1; bready = 1; tick();
		bvalid = 0; bready = 0;
		check_eq32(memerr_stat, 32'h0001_0201, "awaddr_latched_stat");
		check_eq32(memerr_addr_lo, 32'h8012_3400, "awaddr_latched_lo");
		check_eq32(memerr_addr_hi, 32'h0000_0000, "awaddr_latched_hi");

		/* Changing araddr/arcache before R arrives preserves address latched at AR handshake */
		drv_jtag_clr = 1; tick(); drv_jtag_clr = 0;
		araddr = 36'h0_8056_7800; arcache = 4'b0011; arvalid = 1; arready = 1; tick();
		arvalid = 0; arready = 0;
		araddr = 36'h0_8077_7700; arcache = 4'b0000;
		tick();
		rvalid = 1; rready = 1; rresp = 2'b11; rlast = 1; tick();
		rvalid = 0; rready = 0; rlast = 0;
		check_eq32(memerr_stat, 32'h0001_0311, "araddr_latched_stat");
		check_eq32(memerr_addr_lo, 32'h8056_7800, "araddr_latched_lo");
		check_eq32(memerr_addr_hi, 32'h0000_0000, "araddr_latched_hi");

		/* ================================================================= */
		/* 3. All 7 same-cycle clear/error conflict priority cases           */
		/* ================================================================= */
		/* Row 1: CPU clears VALID + error -> VALID=1, new addr, MORE kept, COUNT+1 */
		reset_all();
		send_wr(36'h0_8000_0100, 4'b0011, 2'b10); /* VALID=1, MORE=0, CNT=1 */
		send_wr(36'h0_8000_0200, 4'b0011, 2'b10); /* VALID=1, MORE=1, CNT=2 */
		awaddr = 36'h0_8000_0300; awcache = 4'b0011; awvalid = 1; awready = 1; tick();
		awvalid = 0; awready = 0;
		bresp = 2'b11; bvalid = 1; bready = 1; drv_cpu_clr_v = 1; tick();
		bvalid = 0; bready = 0; drv_cpu_clr_v = 0;
		check_eq32(memerr_stat, 32'h0003_0303, "row1_cpu_clr_v_plus_err");
		check_eq32(memerr_addr_lo, 32'h8000_0300, "row1_new_addr");

		/* Row 2: CPU clears MORE only (VALID=1) + error -> VALID=1, old addr, MORE=1, COUNT+1 */
		awaddr = 36'h0_8000_0400; awcache = 4'b0011; awvalid = 1; awready = 1; tick();
		awvalid = 0; awready = 0;
		bresp = 2'b10; bvalid = 1; bready = 1; drv_cpu_clr_m = 1; tick();
		bvalid = 0; bready = 0; drv_cpu_clr_m = 0;
		check_eq32(memerr_stat, 32'h0004_0303, "row2_cpu_clr_m_plus_err");
		check_eq32(memerr_addr_lo, 32'h8000_0300, "row2_old_addr");

		/* Row 3: CPU clears VALID & MORE + error -> VALID=1, new addr, MORE=0, COUNT+1 */
		awaddr = 36'h0_8000_0500; awcache = 4'b0011; awvalid = 1; awready = 1; tick();
		awvalid = 0; awready = 0;
		bresp = 2'b10; bvalid = 1; bready = 1; drv_cpu_clr_v = 1; drv_cpu_clr_m = 1; tick();
		bvalid = 0; bready = 0; drv_cpu_clr_v = 0; drv_cpu_clr_m = 0;
		check_eq32(memerr_stat, 32'h0005_0201, "row3_cpu_clr_vm_plus_err");
		check_eq32(memerr_addr_lo, 32'h8000_0500, "row3_new_addr");

		/* Row 4: JTAG clear + error -> VALID=1, new addr, MORE=0, COUNT=1 */
		awaddr = 36'h0_8000_0600; awcache = 4'b0011; awvalid = 1; awready = 1; tick();
		awvalid = 0; awready = 0;
		bresp = 2'b11; bvalid = 1; bready = 1; drv_jtag_clr = 1; tick();
		bvalid = 0; bready = 0; drv_jtag_clr = 0;
		check_eq32(memerr_stat, 32'h0001_0301, "row4_jtag_clr_plus_err");
		check_eq32(memerr_addr_lo, 32'h8000_0600, "row4_new_addr");

		/* Row 5: CPU + JTAG clear + error -> VALID=1, new addr, MORE=0, COUNT=1 */
		awaddr = 36'h0_8000_0700; awcache = 4'b0011; awvalid = 1; awready = 1; tick();
		awvalid = 0; awready = 0;
		bresp = 2'b10; bvalid = 1; bready = 1; drv_cpu_clr_v = 1; drv_cpu_clr_m = 1; drv_jtag_clr = 1; tick();
		bvalid = 0; bready = 0; drv_cpu_clr_v = 0; drv_cpu_clr_m = 0; drv_jtag_clr = 0;
		check_eq32(memerr_stat, 32'h0001_0201, "row5_cpu_jtag_clr_plus_err");
		check_eq32(memerr_addr_lo, 32'h8000_0700, "row5_new_addr");

		/* Row 6: CPU + JTAG clear (no error) -> all 0 */
		drv_cpu_clr_v = 1; drv_jtag_clr = 1; tick();
		drv_cpu_clr_v = 0; drv_jtag_clr = 0;
		check_eq32(memerr_stat, 32'h0000_0000, "row6_cpu_jtag_clr_stat");
		check_eq32(memerr_addr_lo, 32'h0000_0000, "row6_cpu_jtag_clr_lo");
		check_eq32(memerr_addr_hi, 32'h0000_0000, "row6_cpu_jtag_clr_hi");

		/* Row 7: Simultaneous W + R errors -> W first (KIND=0), R second (MORE=1), COUNT+2 */
		awaddr = 36'h0_8000_0800; awcache = 4'b0011; awvalid = 1; awready = 1;
		araddr = 36'h0_8000_0900; arcache = 4'b0011; arvalid = 1; arready = 1;
		tick();
		awvalid = 0; awready = 0; arvalid = 0; arready = 0;
		bresp = 2'b10; bvalid = 1; bready = 1;
		rresp = 2'b11; rlast = 1; rvalid = 1; rready = 1;
		tick();
		bvalid = 0; bready = 0; rvalid = 0; rready = 0; rlast = 0;
		check_eq32(memerr_stat, 32'h0002_0203, "row7_simul_wr_rd");
		check_eq32(memerr_addr_lo, 32'h8000_0800, "row7_w_addr_wins");

		/* ================================================================= */
		/* 4. Offset sweep -4..+4 cycles against cycle-accurate ref model    */
		/* ================================================================= */
		for (d = -4; d <= 4; d = d + 1) begin
			reset_all();
			sync_ref_from_dut();
			ref_en = 1'b1;
			/* Seed one error so VALID=1 before sweep */
			send_wr(36'h0_8000_1000, 4'b0011, 2'b10);
			check_ref("sweep_seed");
			/* Arm an in-flight write for cycle 5 */
			d_off = d + 4;
			awaddr = 36'h0_8000_2000 + {26'd0, d_off, 6'd0};
			awcache = 4'b0011; awvalid = 1; awready = 1; tick();
			awvalid = 0; awready = 0;
			check_ref("sweep_aw");
			for (cyc = 0; cyc < 11; cyc = cyc + 1) begin
				bvalid = (cyc == 5);
				bready = (cyc == 5);
				bresp  = 2'b11;
				drv_cpu_clr_v = (cyc == (5 + d));
				drv_cpu_clr_m = (cyc == (5 + d));
				tick();
				check_ref("sweep_cpu_clr");
			end
			bvalid = 0; bready = 0; drv_cpu_clr_v = 0; drv_cpu_clr_m = 0;

			/* Repeat with JTAG clear at offset d */
			d_off = d + 4;
			awaddr = 36'h0_8000_3000 + {26'd0, d_off, 6'd0};
			awcache = 4'b0011; awvalid = 1; awready = 1; tick();
			awvalid = 0; awready = 0;
			for (cyc = 0; cyc < 11; cyc = cyc + 1) begin
				bvalid = (cyc == 5);
				bready = (cyc == 5);
				bresp  = 2'b10;
				drv_jtag_clr = (cyc == (5 + d));
				tick();
				check_ref("sweep_jtag_clr");
			end
			bvalid = 0; bready = 0; drv_jtag_clr = 0;
		end
		ref_en = 1'b0;

		/* ================================================================= */
		/* 5. Saturation: 0xFFFE + 2 -> 0xFFFF (no wrap!), +1 -> 0xFFFF      */
		/* ================================================================= */
		reset_all();
		/* Fast-forward COUNT to 0xFFFE via 0xFFFE/2 = 32767 simultaneous W+R pairs */
		awaddr = 36'h0_8000_4000; awcache = 4'b0011;
		araddr = 36'h0_8000_4040; arcache = 4'b0011;
		bresp  = 2'b10; rresp = 2'b11; rlast = 1'b1;
		/* Issue initial AW+AR */
		awvalid = 1; awready = 1; arvalid = 1; arready = 1; tick();
		/* Pipelined back-to-back AW+B and AR+R for 32766 cycles (each cycle +2) */
		bvalid = 1; bready = 1; rvalid = 1; rready = 1;
		repeat (32766) tick();
		/* Final pair (+2 -> 65534 = 0xFFFE) without new AW/AR */
		awvalid = 0; awready = 0; arvalid = 0; arready = 0;
		tick();
		bvalid = 0; bready = 0; rvalid = 0; rready = 0; rlast = 0;
		check_eq32(memerr_stat[31:16], 32'h0000_FFFE, "sat_at_fffe");
		/* Now simultaneous W+R (+2 from 0xFFFE) -> MUST saturate to 0xFFFF, NOT wrap! */
		awvalid = 1; awready = 1; arvalid = 1; arready = 1; tick();
		awvalid = 0; awready = 0; arvalid = 0; arready = 0;
		bvalid = 1; bready = 1; rvalid = 1; rready = 1; rlast = 1; tick();
		bvalid = 0; bready = 0; rvalid = 0; rready = 0; rlast = 0;
		check_eq32(memerr_stat[31:16], 32'h0000_FFFF, "sat_fffe_plus2");
		/* One more error -> stays 0xFFFF */
		send_wr(36'h0_8000_4080, 4'b0011, 2'b10);
		check_eq32(memerr_stat[31:16], 32'h0000_FFFF, "sat_ffff_plus1");

		/* ================================================================= */
		/* 6. SysRegs W1C byte-strobe & STAT/LO/HI/STAT address consistency  */
		/* ================================================================= */
		reset_all();
		use_sysregs_clr = 1'b1;
		sr_read(16'h0040, rtmp); check_eq32(rtmp, 32'h0000_0013, "sysregs_caps");
		sr_read(16'h0054, rtmp); check_eq32(rtmp, 32'h0000_0000, "sysregs_rsv_54");
		sr_read(16'h0058, rtmp); check_eq32(rtmp, 32'h0000_0000, "sysregs_rsv_58");
		sr_read(16'h005C, rtmp); check_eq32(rtmp, 32'h0000_0000, "sysregs_rsv_5c");

		send_wr(36'h0_8000_A000, 4'b0011, 2'b10);
		send_wr(36'h0_8000_A040, 4'b0011, 2'b11); /* VALID=1, MORE=1, COUNT=2 */
		/* Byte-strobe 4'b1110 masks byte 0 -> VALID/MORE must NOT clear */
		sr_write(16'h0048, 32'h0000_0003, 4'b1110);
		sr_read(16'h0048, rtmp); check_eq32(rtmp, 32'h0002_0203, "wstrb_masked_no_clr");
		/* Writes to RO registers (CAPS, MMIO_FAULT, ADDR_LO, ADDR_HI, reserved) clear nothing */
		sr_write(16'h0040, 32'hFFFF_FFFF, 4'b1111);
		sr_write(16'h0044, 32'hFFFF_FFFF, 4'b1111);
		sr_write(16'h004C, 32'hFFFF_FFFF, 4'b1111);
		sr_write(16'h0050, 32'hFFFF_FFFF, 4'b1111);
		sr_write(16'h0054, 32'hFFFF_FFFF, 4'b1111);
		sr_write(16'h0058, 32'hFFFF_FFFF, 4'b1111);
		sr_write(16'h005C, 32'hFFFF_FFFF, 4'b1111);
		sr_read(16'h0048, rtmp); check_eq32(rtmp, 32'h0002_0203, "ro_addr_writes_no_clr_stat");
		sr_read(16'h004C, rtmp); check_eq32(rtmp, 32'h8000_A000, "ro_addr_writes_no_clr_lo");
		sr_read(16'h0050, rtmp); check_eq32(rtmp, 32'h0000_0000, "ro_addr_writes_no_clr_hi");
		/* Clear MORE only (bit 1) -> VALID stays 1, MORE becomes 0 */
		sr_write(16'h0048, 32'h0000_0002, 4'b0001);
		sr_read(16'h0048, rtmp); check_eq32(rtmp, 32'h0002_0201, "w1c_clr_more_only");
		/* Set MORE again with another error -> VALID=1, MORE=1, COUNT=3 */
		send_wr(36'h0_8000_A080, 4'b0011, 2'b10);
		sr_read(16'h0048, rtmp); check_eq32(rtmp, 32'h0003_0203, "w1c_re_set_more");
		/* Clear VALID only (bit 0) -> VALID becomes 0, MORE stays 1, COUNT preserved */
		sr_write(16'h0048, 32'h0000_0001, 4'b0001);
		sr_read(16'h0048, rtmp); check_eq32(rtmp, 32'h0003_0202, "w1c_clr_valid_keeps_more");
		/* Clear remaining MORE */
		sr_write(16'h0048, 32'h0000_0002, 4'b0001);
		sr_read(16'h0048, rtmp); check_eq32(rtmp, 32'h0003_0200, "w1c_clr_more_after_valid");

		/* Address consistency: STAT1 -> LO -> HI -> STAT2 with mid-read clear+err */
		for (i = 0; i < 3; i = i + 1) begin
			drv_jtag_clr = 1; tick(); drv_jtag_clr = 0;
			send_wr(36'h0_8000_B000, 4'b0011, 2'b10);
			sr_read(16'h0048, s1);
			if (i == 0) begin
				sr_write(16'h0048, 32'h0000_0001, 4'b0001);
				send_wr(36'h0_8000_C000, 4'b0011, 2'b11);
			end
			sr_read(16'h004C, lo1);
			if (i == 1) begin
				sr_write(16'h0048, 32'h0000_0001, 4'b0001);
				send_wr(36'h0_8000_C000, 4'b0011, 2'b11);
			end
			sr_read(16'h0050, hi1);
			if (i == 2) begin
				sr_write(16'h0048, 32'h0000_0001, 4'b0001);
				send_wr(36'h0_8000_C000, 4'b0011, 2'b11);
			end
			sr_read(16'h0048, s2);
			if (s1[31:16] == s2[31:16]) begin
				$display("FAIL [addr_consistency case %0d]: COUNT did not change (%0d == %0d)", i, s1[31:16], s2[31:16]);
				errs = errs + 1;
			end
		end

		/* ================================================================= */
		/* 7. Lifetime: bus_rst_n clears in-flight, preserves MEMERR_*       */
		/* ================================================================= */
		awaddr = 36'h0_8000_D000; awcache = 4'b0011; awvalid = 1; awready = 1; tick();
		awvalid = 0; awready = 0;
		bus_rst_n = 1'b0; tick(); tick();
		bus_rst_n = 1'b1; tick();
		/* Stale B after bus_rst_n must NOT record because in-flight was cleared */
		bresp = 2'b10; bvalid = 1; bready = 1; tick();
		bvalid = 0; bready = 0;
		check_eq32(memerr_stat, s2, "bus_rst_preserves_stat_clears_inflight");
		/* rst_n clears MEMERR_* */
		rst_n = 1'b0; tick(); rst_n = 1'b1; tick();
		check_eq32(memerr_stat, 32'h0000_0000, "periph_rst_clears_memerr");

		if (errs == 0)
			$display("PASS mp_ddr_err_rec_tb: all filter, burst, 7-row conflict, -4..+4 sweep, saturation, W1C, consistency & lifetime tests passed");
		else
			$fatal(1, "FAIL mp_ddr_err_rec_tb: %0d errors", errs);
		$finish;
	end
endmodule

`default_nettype wire
