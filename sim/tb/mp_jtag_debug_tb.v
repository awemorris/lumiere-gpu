/*
 * Moonphaser SoC v1 — JTAG Debug Bridge, DDR4 Mux, Boot Trampoline,
 *                     UART Snoop/RX-Inject, Fan Safety & Randomized Halt TB
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 * sim-sources: rtl/lib/lib-v003-ultrascale+/bus/am_sync.v rtl/soc/mp1/sysregs/mp_sysregs.v rtl/soc/mp1/sysregs/mp_fan_pwm_out.v rtl/soc/mp1/uart/mp_uart16550.v rtl/soc/mp1/bootrom/mp_bootrom.v rtl/soc/mp1/jtag/mp_jtag_debug.v rtl/soc/mp1/jtag/mp_jtag_ddr_mux.v
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_jtag_debug_tb;
	/* 100 MHz periph_clk & ~25 MHz TCK */
	reg clk;
	reg rst_n;
	initial clk = 1'b0;
	always #5 clk <= ~clk;

	/* TAP wires (driven by TB tasks modeling BSCANE2 USER3) */
	reg  tck;
	reg  tdi;
	wire tdo;
	reg  sel;
	reg  capture;
	reg  shift;
	reg  update;

	/* JTAG debug control & status */
	wire       cpu_hold_rst;
	wire       boot_ddr;
	wire       soc_rst_n;
	wire       uart_rx_inj_valid;
	wire [7:0] uart_rx_inj_byte;

	/* Fan PWM safety monitor (must remain 0 on EVERY cycle!) */
	wire       sys_fan_pwm;
	wire       fan_pwm;
	wire [7:0] sys_led_unused;
	wire       sys_rst0, sys_rst1, sys_rst2, sys_rst3;
	wire       sys_awready, sys_wready, sys_bvalid, sys_arready, sys_rvalid;
	wire [31:0] sys_rdata;
	wire [1:0]  sys_bresp, sys_rresp;

	mp_sysregs u_sysregs (
		.clk(clk), .rst_n(rst_n), .bus_rst_n(rst_n),
		.s_axi_awaddr(16'd0), .s_axi_awprot(3'b000), .s_axi_awvalid(1'b0), .s_axi_awready(sys_awready),
		.s_axi_wdata(32'd0),  .s_axi_wstrb(4'h0),    .s_axi_wvalid(1'b0),  .s_axi_wready(sys_wready),
		.s_axi_bresp(sys_bresp), .s_axi_bvalid(sys_bvalid), .s_axi_bready(1'b1),
		.s_axi_araddr(16'd0), .s_axi_arprot(3'b000), .s_axi_arvalid(1'b0), .s_axi_arready(sys_arready),
		.s_axi_rdata(sys_rdata), .s_axi_rresp(sys_rresp), .s_axi_rvalid(sys_rvalid), .s_axi_rready(1'b1),
		.ddr4_cal_done_i(1'b1), .mmcm_locked_i(rst_n),
		.gpu_irq_i(1'b0), .sdio_irq_i(1'b0), .eth_irq_i(1'b0), .uart_irq_i(1'b0),
		.pcie_lnk_up_i(1'b0), .pcie_irq_i(1'b0),
		.led_o(sys_led_unused), .fan_pwm_o(sys_fan_pwm),
		.gpu_sw_rst_no(sys_rst0), .sdio_sw_rst_no(sys_rst1),
		.eth_sw_rst_no(sys_rst2), .pcie_sw_rst_no(sys_rst3),
		.xbar_w_drain_cap_i(1'b0), .mmio_w_fault_i(9'd0), .mmio_r_fault_i(9'd0),
		.memerr_stat_i(32'd0), .memerr_addr_lo_i(32'd0), .memerr_addr_hi_i(32'd0),
		.memerr_cpu_clr_valid_o(), .memerr_cpu_clr_more_o(),
		.caps_o(), .mmio_fault_o()
	);

	mp_fan_pwm_out u_fan_out (
		.periph_rst_n (rst_n),
		.sys_fan_pwm_i(sys_fan_pwm),
		.fan_pwm_o    (fan_pwm)
	);

	integer fan_err_cnt;
	initial fan_err_cnt = 0;
	always @(posedge clk) begin
		if (fan_pwm !== 1'b0) begin
			$display("FAIL [fan_pwm safety]: fan_pwm=%b (MUST be 0 on every cycle!)", fan_pwm);
			fan_err_cnt <= fan_err_cnt + 1;
		end
	end

	/* JTAG 256-bit AXI4 master (S1) */
	wire [3:0]   jd_awid, jd_bid, jd_arid, jd_rid;
	wire [29:0]  jd_awaddr, jd_araddr;
	wire [7:0]   jd_awlen, jd_arlen;
	wire [2:0]   jd_awsize, jd_arsize, jd_awprot, jd_arprot;
	wire [1:0]   jd_awburst, jd_arburst, jd_bresp, jd_rresp;
	wire [3:0]   jd_awcache, jd_arcache;
	wire         jd_awvalid, jd_awready, jd_wlast, jd_wvalid, jd_wready, jd_bvalid, jd_bready;
	wire         jd_arvalid, jd_arready, jd_rlast, jd_rvalid, jd_rready;
	wire [255:0] jd_wdata, jd_rdata;
	wire [31:0]  jd_wstrb;

	/* Simulated SoC crossbar DDR master (S0) */
	reg  [3:0]   s0_awid, s0_arid;
	reg  [29:0]  s0_awaddr, s0_araddr;
	reg  [7:0]   s0_awlen, s0_arlen;
	reg          s0_awvalid, s0_wvalid, s0_wlast, s0_bready;
	reg          s0_arvalid, s0_rready;
	reg  [255:0] s0_wdata;
	reg  [31:0]  s0_wstrb;
	wire         s0_awready, s0_wready, s0_bvalid, s0_arready, s0_rvalid, s0_rlast;
	wire [3:0]   s0_bid, s0_rid;
	wire [1:0]   s0_bresp, s0_rresp;
	wire [255:0] s0_rdata;

	/* Muxed 256-bit DDR4 MIG slave (M) */
	wire [3:0]   m_awid, m_bid, m_arid, m_rid;
	wire [29:0]  m_awaddr, m_araddr;
	wire [7:0]   m_awlen, m_arlen;
	wire [2:0]   m_awsize, m_arsize, m_awprot, m_arprot;
	wire [1:0]   m_awburst, m_arburst, m_bresp, m_rresp;
	wire [3:0]   m_awcache, m_arcache;
	wire         m_awvalid, m_awready, m_wlast, m_wvalid, m_wready, m_bvalid, m_bready;
	wire         m_arvalid, m_arready, m_rlast, m_rvalid, m_rready;
	wire [255:0] m_wdata, m_rdata;
	wire [31:0]  m_wstrb;

	/* UART0 + AXI4-Lite snoop + RX injection */
	reg  [11:0] u_awaddr, u_araddr;
	reg         u_awvalid, u_wvalid, u_bready, u_arvalid, u_rready;
	reg  [31:0] u_wdata;
	reg  [3:0]  u_wstrb;
	wire        u_awready, u_wready, u_bvalid, u_arready, u_rvalid;
	wire [31:0] u_rdata;
	wire [1:0]  u_bresp, u_rresp;
	wire        uart_tx, uart_irq;

	mp_uart16550 #(.DEFAULT_DIV(16'd4), .HAS_RX_INJ(1)) u_uart0 (
		.clk(clk), .rst_n(rst_n), .bus_rst_n(rst_n),
		.s_axi_awaddr(u_awaddr), .s_axi_awprot(3'b000), .s_axi_awvalid(u_awvalid), .s_axi_awready(u_awready),
		.s_axi_wdata (u_wdata),  .s_axi_wstrb (u_wstrb), .s_axi_wvalid (u_wvalid), .s_axi_wready (u_wready),
		.s_axi_bresp (u_bresp),  .s_axi_bvalid(u_bvalid), .s_axi_bready(u_bready),
		.s_axi_araddr(u_araddr), .s_axi_arprot(3'b000), .s_axi_arvalid(u_arvalid), .s_axi_arready(u_arready),
		.s_axi_rdata (u_rdata),  .s_axi_rresp (u_rresp), .s_axi_rvalid (u_rvalid), .s_axi_rready (u_rready),
		.uart_tx_o(uart_tx), .uart_rx_i(1'b1), .irq_o(uart_irq),
		.rx_inj_valid_i(uart_rx_inj_valid), .rx_inj_data_i(uart_rx_inj_byte)
	);

	reg        u2_aw_held, u2_w_held, u2_dlab_q;
	reg [5:0]  u2_awaddr_q;
	reg [7:0]  u2_wdata_q;
	reg        u2_wstrb0_q;
	wire       u2_aw_fire = u_awvalid && u_awready;
	wire       u2_w_fire  = u_wvalid  && u_wready;
	wire       u2_wr_done = (u2_aw_held || u2_aw_fire) && (u2_w_held || u2_w_fire);
	wire [5:0] u2_wr_addr = u2_aw_held ? u2_awaddr_q : u_awaddr[5:0];
	wire [7:0] u2_wr_data = u2_w_held  ? u2_wdata_q  : u_wdata[7:0];
	wire       u2_wr_s0   = u2_w_held  ? u2_wstrb0_q : u_wstrb[0];
	reg        uart_snoop_valid;
	reg [7:0]  uart_snoop_byte;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			u2_aw_held       <= 1'b0;
			u2_w_held        <= 1'b0;
			u2_awaddr_q      <= 6'd0;
			u2_wdata_q       <= 8'd0;
			u2_wstrb0_q      <= 1'b0;
			u2_dlab_q        <= 1'b0;
			uart_snoop_valid <= 1'b0;
			uart_snoop_byte  <= 8'd0;
		end else begin
			uart_snoop_valid <= 1'b0;
			if (u2_wr_done) begin
				u2_aw_held <= 1'b0;
				u2_w_held  <= 1'b0;
				if (u2_wr_s0 && (u2_wr_addr == 6'h0C))
					u2_dlab_q <= u2_wr_data[7];
				if (u2_wr_s0 && (u2_wr_addr == 6'h00) && !u2_dlab_q) begin
					uart_snoop_valid <= 1'b1;
					uart_snoop_byte  <= u2_wr_data;
				end
			end else begin
				if (u2_aw_fire) begin
					u2_aw_held  <= 1'b1;
					u2_awaddr_q <= u_awaddr[5:0];
				end
				if (u2_w_fire) begin
					u2_w_held   <= 1'b1;
					u2_wdata_q  <= u_wdata[7:0];
					u2_wstrb0_q <= u_wstrb[0];
				end
			end
		end
	end

	/* BootROM + boot_ddr 3-instruction RV64 trampoline */
	reg  [14:0] b_araddr;
	reg         b_arvalid, b_rready;
	wire        b_arready, b_rvalid, b_awready, b_wready, b_bvalid;
	wire [31:0] b_rdata_raw;
	wire [1:0]  b_bresp, b_rresp;

	mp_bootrom #(.AW(13), .INIT_FILE("")) u_bootrom (
		.clk(clk), .rst_n(rst_n), .bus_rst_n(rst_n),
		.s_axi_awaddr(15'd0), .s_axi_awprot(3'b000), .s_axi_awvalid(1'b0), .s_axi_awready(b_awready),
		.s_axi_wdata (32'd0), .s_axi_wstrb (4'h0),   .s_axi_wvalid (1'b0), .s_axi_wready (b_wready),
		.s_axi_bresp (b_bresp), .s_axi_bvalid(b_bvalid), .s_axi_bready(1'b1),
		.s_axi_araddr(b_araddr), .s_axi_arprot(3'b000), .s_axi_arvalid(b_arvalid), .s_axi_arready(b_arready),
		.s_axi_rdata (b_rdata_raw), .s_axi_rresp(b_rresp), .s_axi_rvalid(b_rvalid), .s_axi_rready(b_rready)
	);

	reg [12:0] boot_ar_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			boot_ar_q <= 13'd0;
		else if (b_arvalid && b_arready)
			boot_ar_q <= b_araddr[14:2];
	end
	wire [31:0] b_rdata = !boot_ddr          ? b_rdata_raw :
	                      (boot_ar_q == 13'd0) ? 32'h0010_0293 :
	                      (boot_ar_q == 13'd1) ? 32'h01F2_9293 :
	                      (boot_ar_q == 13'd2) ? 32'h0002_8067 :
	                                             b_rdata_raw;

	/* DUT 1: mp_jtag_debug */
	mp_jtag_debug #(.UART_FIFO_LOG2(11)) u_dbg (
		.clk                (clk),
		.rst_n              (rst_n),
		.tck                (tck),
		.tdi                (tdi),
		.tdo                (tdo),
		.sel                (sel),
		.capture            (capture),
		.shift              (shift),
		.update             (update),
		.ddr_cal_done_i      (1'b1),
		.soc_rst_n_i         (soc_rst_n),
		.cpu_hold_rst_o      (cpu_hold_rst),
		.boot_ddr_o          (boot_ddr),
		.err_caps_i          (32'd0),
		.err_mmio_fault_i    (32'd0),
		.err_memerr_stat_i   (32'd0),
		.err_memerr_addr_lo_i(32'd0),
		.err_memerr_addr_hi_i(32'd0),
		.err_memerr_clr_o    (),
		.uart_snoop_valid_i (uart_snoop_valid),
		.uart_snoop_byte_i  (uart_snoop_byte),
		.uart_rx_inj_valid_o(uart_rx_inj_valid),
		.uart_rx_inj_byte_o (uart_rx_inj_byte),
		.m_ddr_awid(jd_awid), .m_ddr_awaddr(jd_awaddr), .m_ddr_awlen(jd_awlen),
		.m_ddr_awsize(jd_awsize), .m_ddr_awburst(jd_awburst), .m_ddr_awcache(jd_awcache), .m_ddr_awprot(jd_awprot),
		.m_ddr_awvalid(jd_awvalid), .m_ddr_awready(jd_awready),
		.m_ddr_wdata(jd_wdata), .m_ddr_wstrb(jd_wstrb), .m_ddr_wlast(jd_wlast),
		.m_ddr_wvalid(jd_wvalid), .m_ddr_wready(jd_wready),
		.m_ddr_bid(jd_bid), .m_ddr_bresp(jd_bresp), .m_ddr_bvalid(jd_bvalid), .m_ddr_bready(jd_bready),
		.m_ddr_arid(jd_arid), .m_ddr_araddr(jd_araddr), .m_ddr_arlen(jd_arlen),
		.m_ddr_arsize(jd_arsize), .m_ddr_arburst(jd_arburst), .m_ddr_arcache(jd_arcache), .m_ddr_arprot(jd_arprot),
		.m_ddr_arvalid(jd_arvalid), .m_ddr_arready(jd_arready),
		.m_ddr_rid(jd_rid), .m_ddr_rdata(jd_rdata), .m_ddr_rresp(jd_rresp),
		.m_ddr_rlast(jd_rlast), .m_ddr_rvalid(jd_rvalid), .m_ddr_rready(jd_rready)
	);

	/* DUT 2: mp_jtag_ddr_mux */
	mp_jtag_ddr_mux u_mux (
		.clk          (clk),
		.rst_n        (rst_n),
		.soc_rst_req_i(cpu_hold_rst),
		.soc_rst_n_o  (soc_rst_n),
		.s0_awid(s0_awid), .s0_awaddr(s0_awaddr), .s0_awlen(s0_awlen),
		.s0_awsize(3'b101), .s0_awburst(2'b01), .s0_awcache(4'd0), .s0_awprot(3'd0),
		.s0_awvalid(s0_awvalid), .s0_awready(s0_awready),
		.s0_wdata(s0_wdata), .s0_wstrb(s0_wstrb), .s0_wlast(s0_wlast),
		.s0_wvalid(s0_wvalid), .s0_wready(s0_wready),
		.s0_bid(s0_bid), .s0_bresp(s0_bresp), .s0_bvalid(s0_bvalid), .s0_bready(s0_bready),
		.s0_arid(s0_arid), .s0_araddr(s0_araddr), .s0_arlen(s0_arlen),
		.s0_arsize(3'b101), .s0_arburst(2'b01), .s0_arcache(4'd0), .s0_arprot(3'd0),
		.s0_arvalid(s0_arvalid), .s0_arready(s0_arready),
		.s0_rid(s0_rid), .s0_rdata(s0_rdata), .s0_rresp(s0_rresp),
		.s0_rlast(s0_rlast), .s0_rvalid(s0_rvalid), .s0_rready(s0_rready),
		.s1_awid(jd_awid), .s1_awaddr(jd_awaddr), .s1_awlen(jd_awlen),
		.s1_awsize(jd_awsize), .s1_awburst(jd_awburst), .s1_awcache(jd_awcache), .s1_awprot(jd_awprot),
		.s1_awvalid(jd_awvalid), .s1_awready(jd_awready),
		.s1_wdata(jd_wdata), .s1_wstrb(jd_wstrb), .s1_wlast(jd_wlast),
		.s1_wvalid(jd_wvalid), .s1_wready(jd_wready),
		.s1_bid(jd_bid), .s1_bresp(jd_bresp), .s1_bvalid(jd_bvalid), .s1_bready(jd_bready),
		.s1_arid(jd_arid), .s1_araddr(jd_araddr), .s1_arlen(jd_arlen),
		.s1_arsize(jd_arsize), .s1_arburst(jd_arburst), .s1_arcache(jd_arcache), .s1_arprot(jd_arprot),
		.s1_arvalid(jd_arvalid), .s1_arready(jd_arready),
		.s1_rid(jd_rid), .s1_rdata(jd_rdata), .s1_rresp(jd_rresp),
		.s1_rlast(jd_rlast), .s1_rvalid(jd_rvalid), .s1_rready(jd_rready),
		.m_awid(m_awid), .m_awaddr(m_awaddr), .m_awlen(m_awlen),
		.m_awsize(m_awsize), .m_awburst(m_awburst), .m_awcache(m_awcache), .m_awprot(m_awprot),
		.m_awvalid(m_awvalid), .m_awready(m_awready),
		.m_wdata(m_wdata), .m_wstrb(m_wstrb), .m_wlast(m_wlast),
		.m_wvalid(m_wvalid), .m_wready(m_wready),
		.m_bid(m_bid), .m_bresp(m_bresp), .m_bvalid(m_bvalid), .m_bready(m_bready),
		.m_arid(m_arid), .m_araddr(m_araddr), .m_arlen(m_arlen),
		.m_arsize(m_arsize), .m_arburst(m_arburst), .m_arcache(m_arcache), .m_arprot(m_arprot),
		.m_arvalid(m_arvalid), .m_arready(m_arready),
		.m_rid(m_rid), .m_rdata(m_rdata), .m_rresp(m_rresp),
		.m_rlast(m_rlast), .m_rvalid(m_rvalid), .m_rready(m_rready)
	);

	/* Behavioral 256-bit AXI4 DDR4 MIG model with strict AXI4 protocol checker */
	reg [255:0] ddr_mem [0:255];
	reg         mig_stall_en; /* TB knob to force STREAM_RD/WR underrun/overrun */
	reg         mig_w_active;
	reg [7:0]   mig_w_idx;
	reg [7:0]   mig_w_rem;
	reg [3:0]   mig_w_id;
	reg         mig_b_valid;
	reg         mig_r_active;
	reg [7:0]   mig_r_idx;
	reg [7:0]   mig_r_rem;
	reg [3:0]   mig_r_id;
	integer     mig_proto_err;

	assign m_awready = !mig_stall_en && !mig_w_active && !mig_b_valid;
	assign m_wready  = !mig_stall_en && mig_w_active;
	assign m_bid     = mig_w_id;
	assign m_bresp   = 2'b00;
	assign m_bvalid  = mig_b_valid;

	assign m_arready = !mig_stall_en && !mig_r_active;
	assign m_rid     = mig_r_id;
	assign m_rdata   = ddr_mem[mig_r_idx];
	assign m_rresp   = 2'b00;
	assign m_rlast   = mig_r_active && (mig_r_rem == 8'd0);
	assign m_rvalid  = !mig_stall_en && mig_r_active;

	integer b_i;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			mig_w_active  <= 1'b0;
			mig_w_idx     <= 8'd0;
			mig_w_rem     <= 8'd0;
			mig_w_id      <= 4'd0;
			mig_b_valid   <= 1'b0;
			mig_r_active  <= 1'b0;
			mig_r_idx     <= 8'd0;
			mig_r_rem     <= 8'd0;
			mig_r_id      <= 4'd0;
			mig_proto_err <= 0;
		end else begin
			if (m_awvalid && m_awready) begin
				mig_w_active <= 1'b1;
				mig_w_idx    <= m_awaddr[12:5];
				mig_w_rem    <= m_awlen;
				mig_w_id     <= m_awid;
			end
			if (m_wvalid && m_wready) begin
				for (b_i = 0; b_i < 32; b_i = b_i + 1) begin
					if (m_wstrb[b_i])
						ddr_mem[mig_w_idx][b_i*8 +: 8] <= m_wdata[b_i*8 +: 8];
				end
				mig_w_idx <= mig_w_idx + 8'd1;
				if (m_wlast) begin
					if (mig_w_rem != 8'd0) begin
						$display("FAIL [MIG proto]: early WLAST with %0d beats remaining!", mig_w_rem);
						mig_proto_err <= mig_proto_err + 1;
					end
					mig_w_active <= 1'b0;
					mig_b_valid  <= 1'b1;
				end else begin
					if (mig_w_rem == 8'd0) begin
						$display("FAIL [MIG proto]: missing WLAST on final beat!");
						mig_proto_err <= mig_proto_err + 1;
					end else begin
						mig_w_rem <= mig_w_rem - 8'd1;
					end
				end
			end
			if (mig_b_valid && m_bready)
				mig_b_valid <= 1'b0;

			if (m_arvalid && m_arready) begin
				mig_r_active <= 1'b1;
				mig_r_idx    <= m_araddr[12:5];
				mig_r_rem    <= m_arlen;
				mig_r_id     <= m_arid;
			end else if (mig_r_active && m_rvalid && m_rready) begin
				if (mig_r_rem == 8'd0) begin
					mig_r_active <= 1'b0;
				end else begin
					mig_r_idx <= mig_r_idx + 8'd1;
					mig_r_rem <= mig_r_rem - 8'd1;
				end
			end
		end
	end

	wire _unused_ok = &{1'b0, m_awaddr[29:13], m_awaddr[4:0], m_awsize, m_awburst,
	                    m_awcache, m_awprot, m_araddr[29:13], m_araddr[4:0], m_arsize, m_arburst,
	                    m_arcache, m_arprot, s0_bid, s0_bresp, s0_bvalid, s0_rid, s0_rresp, s0_rlast,
	                    u_bresp, u_rresp, uart_tx, uart_irq, b_awready, b_wready,
	                    b_bvalid, b_bresp, b_rresp, line_val[255:32],
	                    sys_led_unused, sys_rst0, sys_rst1, sys_rst2, sys_rst3,
	                    sys_awready, sys_wready, sys_bvalid, sys_arready, sys_rvalid,
	                    sys_rdata, sys_bresp, sys_rresp};

	/* ====================================================================
	 * JTAG TAP Helper Tasks (20 ns half-period = 25 MHz TCK)
	 * ==================================================================== */
	task tck_cycle;
		begin
			#20 tck = 1'b1;
			#20 tck = 1'b0;
		end
	endtask

	task jtag_idle;
		input integer n;
		integer k;
		begin
			for (k = 0; k < n; k = k + 1)
				tck_cycle;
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
			sel  = 1'b1;
			capture = 1'b1;
			tck_cycle;
			capture = 1'b0;
			shift   = 1'b1;
			for (k = 0; k < 40; k = k + 1) begin
				tdi = din[k];
				#20;
				dout[k] = tdo;
				tck = 1'b1;
				#20;
				tck = 1'b0;
			end
			shift  = 1'b0;
			update = 1'b1;
			tck_cycle;
			update = 1'b0;
			flags_out = dout[7:0];
			data_out  = dout[39:8];
		end
	endtask

	/* UART0 AXI4-Lite write & read helpers */
	task uart_axi_write;
		input [11:0] addr;
		input [31:0] val;
		begin
			@(negedge clk);
			u_awaddr  = addr;
			u_awvalid = 1'b1;
			u_wdata   = val;
			u_wstrb   = 4'hF;
			u_wvalid  = 1'b1;
			u_bready  = 1'b1;
			@(posedge clk);
			while (!u_awready || !u_wready) @(posedge clk);
			@(negedge clk);
			u_awvalid = 1'b0;
			u_wvalid  = 1'b0;
			@(posedge clk);
			while (!u_bvalid) @(posedge clk);
			@(negedge clk);
			u_bready  = 1'b0;
		end
	endtask

	task uart_axi_read;
		input  [11:0] addr;
		output [31:0] val;
		begin
			@(negedge clk);
			u_araddr  = addr;
			u_arvalid = 1'b1;
			u_rready  = 1'b1;
			@(posedge clk);
			while (!u_arready) @(posedge clk);
			@(negedge clk);
			u_arvalid = 1'b0;
			@(posedge clk);
			while (!u_rvalid) @(posedge clk);
			val = u_rdata;
			@(negedge clk);
			u_rready  = 1'b0;
		end
	endtask

	/* BootROM AXI4-Lite read helper */
	task bootrom_read;
		input  [14:0] addr;
		output [31:0] val;
		begin
			@(negedge clk);
			b_araddr  = addr;
			b_arvalid = 1'b1;
			b_rready  = 1'b1;
			@(posedge clk);
			while (!b_arready) @(posedge clk);
			@(negedge clk);
			b_arvalid = 1'b0;
			@(posedge clk);
			while (!b_rvalid) @(posedge clk);
			val = b_rdata;
			@(negedge clk);
			b_rready  = 1'b0;
		end
	endtask

	/* S0 (SoC) DDR4 single-line read helper */
	task s0_read_line;
		input  [29:0]  addr;
		output [255:0] val;
		begin
			@(negedge clk);
			s0_araddr  = addr;
			s0_arlen   = 8'd0;
			s0_arvalid = 1'b1;
			s0_rready  = 1'b1;
			@(posedge clk);
			while (!s0_arready) @(posedge clk);
			@(negedge clk);
			s0_arvalid = 1'b0;
			@(posedge clk);
			while (!s0_rvalid) @(posedge clk);
			val = s0_rdata;
			@(negedge clk);
			s0_rready  = 1'b0;
		end
	endtask

	integer err_cnt;
	integer w, bit_i, iter;
	reg [15:0]  lfsr;
	reg [7:0]   fl;
	reg [31:0]  rd;
	reg [255:0] line_val;
	reg [255:0] tx_lines [0:7];
	reg [255:0] rx_line;
	reg [7:0]   uart_exp [0:6];

	initial begin
		err_cnt      = 0;
		lfsr         = 16'hACE1;
		rst_n        = 1'b0;
		mig_stall_en = 1'b0;
		tck          = 1'b0;
		tdi          = 1'b0;
		sel          = 1'b0;
		capture      = 1'b0;
		shift        = 1'b0;
		update       = 1'b0;
		s0_awid      = 4'd0; s0_awaddr = 30'd0; s0_awlen = 8'd0;
		s0_awvalid   = 1'b0; s0_wvalid = 1'b0; s0_wlast = 1'b0; s0_bready = 1'b0;
		s0_wdata     = 256'd0; s0_wstrb = 32'd0;
		s0_arid      = 4'd0; s0_araddr = 30'd0; s0_arlen = 8'd0;
		s0_arvalid   = 1'b0; s0_rready = 1'b0;
		u_awaddr     = 12'd0; u_araddr = 12'd0;
		u_awvalid    = 1'b0; u_wvalid = 1'b0; u_bready = 1'b0;
		u_arvalid    = 1'b0; u_rready = 1'b0;
		u_wdata      = 32'd0; u_wstrb = 4'h0;
		b_araddr     = 15'd0; b_arvalid = 1'b0; b_rready = 1'b0;

		for (w = 0; w < 256; w = w + 1)
			ddr_mem[w] = 256'd0;

		repeat (10) @(posedge clk);
		rst_n = 1'b1;
		repeat (10) @(posedge clk);

		/* ----------------------------------------------------------------
		 * Test 1: Power-on defaults (cpu_hold_rst=1, boot_ddr=1, soc_rst_n=0)
		 * ---------------------------------------------------------------- */
		jtag_idle(4);
		jtag_cmd(8'h00, 32'd0, fl, rd);
		if (rd !== 32'h4D50_4A31 || fl[7] !== 1'b1 || fl[2] !== 1'b1 || fl[1] !== 1'b1) begin
			$display("FAIL [T1 status]: fl=0x%02x rd=0x%08x", fl, rd);
			err_cnt = err_cnt + 1;
		end
		if (soc_rst_n !== 1'b0 || boot_ddr !== 1'b1) begin
			$display("FAIL [T1 defaults]: soc_rst_n=%b boot_ddr=%b", soc_rst_n, boot_ddr);
			err_cnt = err_cnt + 1;
		end

		/* ----------------------------------------------------------------
		 * Test 2: Single-word WRITE32 / READ32 across all 8 lanes
		 * ---------------------------------------------------------------- */
		jtag_cmd(8'h01, 32'h0000_0000, fl, rd);
		for (w = 0; w < 8; w = w + 1) begin
			jtag_cmd(8'h03, 32'hA500_0000 | (w << 8) | w, fl, rd);
			jtag_idle(4);
		end
		jtag_cmd(8'h01, 32'h0000_0000, fl, rd);
		for (w = 0; w < 8; w = w + 1) begin
			jtag_cmd(8'h04, 32'd0, fl, rd);
			jtag_idle(4);
			jtag_cmd(8'h05, 32'd0, fl, rd);
			if (rd !== (32'hA500_0000 | (w << 8) | w)) begin
				$display("FAIL [T2 lane %0d]: got 0x%08x", w, rd);
				err_cnt = err_cnt + 1;
			end
		end

		/* ----------------------------------------------------------------
		 * Test 3: Continuous 256-bit STREAM_WR + STREAM_RD (8 lines = 256B)
		 * ---------------------------------------------------------------- */
		for (w = 0; w < 8; w = w + 1)
			tx_lines[w] = {8{32'hCAFE_0000 | (w << 12) | 32'h005A}} ^ {256{w[0]}};

		jtag_cmd(8'h01, 32'h0000_0100, fl, rd);
		jtag_cmd(8'h10, 32'd0, fl, rd);
		sel     = 1'b1;
		capture = 1'b1; tck_cycle; capture = 1'b0;
		shift   = 1'b1;
		for (w = 0; w < 8; w = w + 1) begin
			for (bit_i = 0; bit_i < 256; bit_i = bit_i + 1) begin
				tdi = tx_lines[w][bit_i];
				tck_cycle;
			end
		end
		shift  = 1'b0;
		update = 1'b1; tck_cycle; update = 1'b0;
		jtag_idle(8);

		jtag_cmd(8'h01, 32'h0000_0100, fl, rd);
		jtag_cmd(8'h11, 32'd0, fl, rd);
		jtag_idle(8);
		sel     = 1'b1;
		capture = 1'b1; tck_cycle; capture = 1'b0;
		shift   = 1'b1;
		for (w = 0; w < 8; w = w + 1) begin
			rx_line = 256'd0;
			for (bit_i = 0; bit_i < 256; bit_i = bit_i + 1) begin
				tdi = 1'b0;
				#20;
				rx_line[bit_i] = tdo;
				tck = 1'b1;
				#20;
				tck = 1'b0;
			end
			if (rx_line !== tx_lines[w]) begin
				$display("FAIL [T3 stream line %0d]: mismatch", w);
				err_cnt = err_cnt + 1;
			end
		end
		shift  = 1'b0;
		update = 1'b1; tck_cycle; update = 1'b0;
		jtag_idle(8);

		/* Verify stream_err == 0 and axi_err == 0 after clean streaming */
		jtag_cmd(8'h00, 32'd0, fl, rd);
		if (fl[4] !== 1'b0 || fl[5] !== 1'b0) begin
			$display("FAIL [T3 flags]: unexpected stream_err/axi_err fl=0x%02x", fl);
			err_cnt = err_cnt + 1;
		end

		/* ----------------------------------------------------------------
		 * Test 4: STREAM_RD underrun sets stream_err (flags[4]), NOT axi_err
		 * ---------------------------------------------------------------- */
		mig_stall_en = 1'b1;
		jtag_cmd(8'h01, 32'h0000_0100, fl, rd);
		jtag_cmd(8'h11, 32'd0, fl, rd); /* STREAM_RD_ARM stalls on MIG */
		jtag_idle(4);
		sel     = 1'b1;
		capture = 1'b1; tck_cycle; capture = 1'b0; /* triggers underrun! */
		update  = 1'b1; tck_cycle; update  = 1'b0;
		mig_stall_en = 1'b0;
		jtag_idle(8);
		jtag_cmd(8'h00, 32'd0, fl, rd);
		if (fl[4] !== 1'b1 || fl[5] !== 1'b0) begin
			$display("FAIL [T4 stream_err]: expected fl[4]=1 fl[5]=0, got fl=0x%02x", fl);
			err_cnt = err_cnt + 1;
		end
		/* Clear sticky stream_err via SET_CTRL arg[2]=1 (keep cpu_hold=1, boot_ddr=1 -> 0xD) */
		jtag_cmd(8'h02, 32'h0000_000D, fl, rd);
		jtag_idle(6);
		jtag_cmd(8'h00, 32'd0, fl, rd);
		if (fl[4] !== 1'b0) begin
			$display("FAIL [T4 clear stream_err]: fl=0x%02x", fl);
			err_cnt = err_cnt + 1;
		end

		/* ----------------------------------------------------------------
		 * Test 5: boot_ddr=1 RV64 trampoline & boot_ddr=0 real BootROM
		 * ---------------------------------------------------------------- */
		bootrom_read(15'h0000, rd);
		if (rd !== 32'h0010_0293) begin $display("FAIL [T5 0x10000]: 0x%08x", rd); err_cnt = err_cnt + 1; end
		bootrom_read(15'h0004, rd);
		if (rd !== 32'h01F2_9293) begin $display("FAIL [T5 0x10004]: 0x%08x", rd); err_cnt = err_cnt + 1; end
		bootrom_read(15'h0008, rd);
		if (rd !== 32'h0002_8067) begin $display("FAIL [T5 0x10008]: 0x%08x", rd); err_cnt = err_cnt + 1; end
		bootrom_read(15'h000C, rd);
		if (rd !== 32'h0000_006F) begin $display("FAIL [T5 0x1000C]: 0x%08x", rd); err_cnt = err_cnt + 1; end

		jtag_cmd(8'h02, 32'h0000_0001, fl, rd); /* boot_ddr=0 */
		jtag_idle(6);
		bootrom_read(15'h0000, rd);
		if (rd !== 32'h0000_006F) begin $display("FAIL [T5 boot_ddr=0]: 0x%08x", rd); err_cnt = err_cnt + 1; end
		jtag_cmd(8'h02, 32'h0000_0009, fl, rd); /* boot_ddr=1 */
		jtag_idle(6);

		/* ----------------------------------------------------------------
		 * Test 6: UART0 TX snoop (UART_STAT + 4-byte UART_POP4) & UART_RX_PUSH
		 * ---------------------------------------------------------------- */
		uart_axi_write(12'h00C, 32'h0000_0083); /* LCR DLAB=1 */
		uart_axi_write(12'h000, 32'h0000_0036); /* DLL=54 (must NOT capture!) */
		uart_axi_write(12'h00C, 32'h0000_0003); /* LCR DLAB=0 */
		uart_exp[0] = "M"; uart_exp[1] = "P"; uart_exp[2] = "1";
		uart_exp[3] = " "; uart_exp[4] = "O"; uart_exp[5] = "K"; uart_exp[6] = 8'h0A;
		for (w = 0; w < 7; w = w + 1)
			uart_axi_write(12'h000, {24'd0, uart_exp[w]});
		repeat (6) @(posedge clk);

		/* Check UART_STAT == 7 */
		jtag_cmd(8'h08, 32'd0, fl, rd);
		jtag_idle(4);
		jtag_cmd(8'h05, 32'd0, fl, rd);
		if (rd !== 32'd7) begin
			$display("FAIL [T6 UART_STAT]: got %0d (expected 7)", rd);
			err_cnt = err_cnt + 1;
		end
		/* Pop first 4 bytes: "MP1 " = {8'h20, 8'h31, 8'h50, 8'h4D} */
		jtag_cmd(8'h06, 32'd0, fl, rd);
		jtag_idle(4);
		jtag_cmd(8'h05, 32'd0, fl, rd);
		if (rd !== {8'h20, 8'h31, 8'h50, 8'h4D}) begin
			$display("FAIL [T6 POP4 #1]: got 0x%08x", rd);
			err_cnt = err_cnt + 1;
		end
		/* Pop remaining 3 bytes: "OK\n" = {8'h00, 8'h0A, 8'h4B, 8'h4F} */
		jtag_cmd(8'h06, 32'd0, fl, rd);
		jtag_idle(4);
		jtag_cmd(8'h05, 32'd0, fl, rd);
		if (rd !== {8'h00, 8'h0A, 8'h4B, 8'h4F}) begin
			$display("FAIL [T6 POP4 #2]: got 0x%08x", rd);
			err_cnt = err_cnt + 1;
		end

		/* UART_RX_PUSH: inject "hi" via JTAG and read from u_uart0 RBR */
		jtag_cmd(8'h07, 32'h0000_0068, fl, rd); /* 'h' */
		jtag_idle(4);
		jtag_cmd(8'h07, 32'h0000_0069, fl, rd); /* 'i' */
		jtag_idle(4);
		uart_axi_read(12'h000, rd);
		if (rd[7:0] !== 8'h68) begin $display("FAIL [T6 RX_PUSH 0]: 0x%02x", rd[7:0]); err_cnt = err_cnt + 1; end
		uart_axi_read(12'h000, rd);
		if (rd[7:0] !== 8'h69) begin $display("FAIL [T6 RX_PUSH 1]: 0x%02x", rd[7:0]); err_cnt = err_cnt + 1; end

		/* ----------------------------------------------------------------
		 * Test 7: Randomized-cycle halt during active S0 DDR4 read/write bursts
		 *         (20 iterations: verifies 0 MIG protocol errors & clean restart)
		 * ---------------------------------------------------------------- */
		for (iter = 0; iter < 20; iter = iter + 1) begin
			lfsr = {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
			/* Release CPU/XBAR (run) */
			jtag_cmd(8'h02, 32'h0000_0008, fl, rd);
			jtag_idle(6);
			if (soc_rst_n !== 1'b1) begin
				$display("FAIL [T7 iter %0d run]: soc_rst_n=0", iter);
				err_cnt = err_cnt + 1;
			end

			if (lfsr[0]) begin
				/* Active multi-beat S0 WRITE burst, stalled/interrupted at random beat */
				@(negedge clk);
				s0_awaddr  = 30'h0000_0400 + ({22'd0, lfsr[7:4], 4'd0} << 5);
				s0_awlen   = {5'd0, lfsr[3:1]}; /* 1..8 beats */
				s0_awvalid = 1'b1;
				@(posedge clk);
				while (!s0_awready) @(posedge clk);
				@(negedge clk);
				s0_awvalid = 1'b0;
				/* Deliver 0..awlen partial beats then hang */
				for (w = 0; w < lfsr[2:1]; w = w + 1) begin
					if (w < s0_awlen) begin
						s0_wdata  = {8{16'h1234, iter[15:0]}};
						s0_wstrb  = 32'hFFFF_FFFF;
						s0_wlast  = 1'b0;
						s0_wvalid = 1'b1;
						@(posedge clk);
						while (!s0_wready) @(posedge clk);
						@(negedge clk);
						s0_wvalid = 1'b0;
					end
				end
			end else begin
				/* Active multi-beat S0 READ burst, interrupted mid-R */
				@(negedge clk);
				s0_araddr  = 30'h0000_0100;
				s0_arlen   = {5'd0, lfsr[3:1]}; /* 1..8 beats */
				s0_arvalid = 1'b1;
				s0_rready  = 1'b0; /* stalled consumer! */
				@(posedge clk);
				while (!s0_arready) @(posedge clk);
				@(negedge clk);
				s0_arvalid = 1'b0;
			end

			/* Assert HALT at this random mid-burst point! */
			jtag_cmd(8'h02, 32'h0000_0009, fl, rd);
			jtag_idle(32); /* allows mux to pad/drain any hung burst */
			if (soc_rst_n !== 1'b0) begin
				$display("FAIL [T7 iter %0d halt]: soc_rst_n=%b", iter, soc_rst_n);
				err_cnt = err_cnt + 1;
			end

			/* JTAG writes unique marker after recovery, then run & S0 reads back */
			jtag_cmd(8'h01, 32'h0000_0200, fl, rd);
			jtag_cmd(8'h03, {16'hBEEF, iter[15:0]}, fl, rd);
			jtag_idle(4);
			jtag_cmd(8'h02, 32'h0000_0008, fl, rd);
			jtag_idle(6);
			s0_read_line(30'h0000_0200, line_val);
			if (line_val[31:0] !== {16'hBEEF, iter[15:0]}) begin
				$display("FAIL [T7 iter %0d readback]: got 0x%08x", iter, line_val[31:0]);
				err_cnt = err_cnt + 1;
			end
		end

		if (mig_proto_err != 0) begin
			$display("FAIL: %0d MIG AXI4 protocol violations!", mig_proto_err);
			err_cnt = err_cnt + mig_proto_err;
		end
		if (fan_err_cnt != 0) begin
			$display("FAIL: %0d fan_pwm safety violations!", fan_err_cnt);
			err_cnt = err_cnt + fan_err_cnt;
		end

		if (err_cnt == 0)
			$display("PASS mp_jtag_debug_tb: (all 7 suites: status, W32/R32, 256b stream, stream_err, boot_ddr, UART POP4/RX_PUSH, 20x randomized-halt + 0 MIG proto err + fan_pwm==0 every cycle)");
		else
			$fatal(1, "FAIL: mp_jtag_debug_tb (%0d errors)", err_cnt);

		$finish;
	end
endmodule

`default_nettype wire
