/*
 * Moonphaser SoC v1 — Integrated Error Registers & JTAG ERR_STAT Testbench
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 *
 * sim-sources: rtl/lib/lib-v003-ultrascale+/arith/am_add.v rtl/lib/lib-v003-ultrascale+/bus/am_sync.v rtl/soc/mp1/axi/mp_soc_xbar.v rtl/soc/mp1/sysregs/mp_ddr_err_rec.v rtl/soc/mp1/sysregs/mp_sysregs.v rtl/soc/mp1/jtag/mp_jtag_debug.v rtl/soc/mp1/jtag/mp_jtag_ddr_mux.v
 *
 * Connects the CPU 128-bit AXI4 port, mp_soc_xbar, passive mp_ddr_err_rec,
 * mp_sysregs, mp_jtag_debug, and mp_jtag_ddr_mux to verify:
 *   - MMIO_FAULT all 18 bits (M0..M8 W/R), RESET_CTRL selective clearing,
 *     M3 self-fault CPU SLVERR vs JTAG readability, PCIe OKAY-on-timeout fault
 *   - W-drain + recorder integration: 127-cycle stall OKAY/COUNT=0,
 *     >=128-cycle stall SLVERR/COUNT=1 after wlast, subsequent OKAY write
 *     uncorrupted, 20,000-cycle unresumed stall produces no B and no record
 *   - DDR stall (1000 cycles) & Ethernet DMA DDR error do not record
 *   - JTAG hold -> run preserves MEMERR_* and clears MMIO_FAULT
 *   - JTAG 0x09 ERR_STAT Words 0..7 match CPU SysRegs at TCK = 1/15/30 MHz
 *   - JTAG clear: blocked outside soc_rst (including hold-pending),
 *     blocked on all 16 single-bit flips of 0x434C and non-zero arg[15:3],
 *     succeeds in soc_rst returning pre-clear STAT, zero DDR AW/AR during ERR_STAT
 *   - Existing JTAG WRITE32 / READ32 / UART_STAT commands unaffected by 4-bit opcodes
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_err_intg_tb;
	/* 100 MHz periph_clk */
	reg clk = 1'b0;
	always #5 clk = ~clk;

	reg periph_rst_n = 1'b0;

	/* JTAG TAP signals driven at configurable TCK half-period */
	reg  tck = 1'b0;
	reg  tdi = 1'b0;
	wire tdo;
	reg  sel = 1'b0, capture = 1'b0, shift = 1'b0, update = 1'b0;
	integer tck_half_ns = 33; /* ~15 MHz default */

	/* CPU 128-bit AXI4 master signals -> mp_soc_xbar & passive mp_ddr_err_rec */
	reg  [7:0]   cpu_awid = 8'd0, cpu_arid = 8'd0;
	reg  [35:0]  cpu_awaddr = 36'd0, cpu_araddr = 36'd0;
	reg  [7:0]   cpu_awlen = 8'd0, cpu_arlen = 8'd0;
	reg  [2:0]   cpu_awsize = 3'b100, cpu_arsize = 3'b100;
	reg  [1:0]   cpu_awburst = 2'b01, cpu_arburst = 2'b01;
	reg  [3:0]   cpu_awcache = 4'b0000, cpu_arcache = 4'b0000;
	reg          cpu_awvalid = 1'b0, cpu_wvalid = 1'b0, cpu_wlast = 1'b0, cpu_bready = 1'b1;
	reg          cpu_arvalid = 1'b0, cpu_rready = 1'b1;
	reg  [127:0] cpu_wdata = 128'd0;
	reg  [15:0]  cpu_wstrb = 16'hFFFF;
	wire         cpu_awready, cpu_wready, cpu_bvalid, cpu_arready, cpu_rvalid, cpu_rlast;
	wire [7:0]   cpu_bid, cpu_rid;
	wire [1:0]   cpu_bresp, cpu_rresp;
	wire [127:0] cpu_rdata;

	/* Ethernet DMA master (S2) for non-CPU DMA error filtering test */
	reg  [35:0]  eth_awaddr = 36'd0;
	reg          eth_awvalid = 1'b0, eth_wvalid = 1'b0, eth_wlast = 1'b0;
	wire         eth_awready, eth_wready, eth_bvalid;
	wire [3:0]   eth_bid;
	wire [1:0]   eth_bresp;

	/* JTAG & reset signals */
	wire        cpu_hold_rst, boot_ddr, jtag_soc_rst_n_p;
	wire        soc_rst_n_p = periph_rst_n && jtag_soc_rst_n_p;

	/* Error & SysRegs interconnect wires */
	wire [8:0]  xbar_w_fault, xbar_r_fault;
	wire        xbar_w_drain_cap;
	wire [31:0] sys_caps, sys_mmio_fault;
	wire [31:0] memerr_stat, memerr_addr_lo, memerr_addr_hi;
	wire        memerr_cpu_clr_v, memerr_cpu_clr_m, jtag_memerr_clr;
	wire        gpu_sw_rst_n, sdio_sw_rst_n, eth_sw_rst_n, pcie_sw_rst_n;

	/* MMIO slave M0..M8 wires */
	wire [14:0] m0_awaddr, m0_araddr, m1_awaddr, m1_araddr;
	wire [11:0] m2_awaddr, m2_araddr;
	wire [15:0] m3_awaddr, m3_araddr, m4_awaddr, m4_araddr, m5_awaddr, m5_araddr, m7_awaddr, m7_araddr;
	wire [27:0] m8_awaddr, m8_araddr;
	wire [2:0]  m0_awprot, m0_arprot, m1_awprot, m1_arprot, m2_awprot, m2_arprot;
	wire [2:0]  m3_awprot, m3_arprot, m4_awprot, m4_arprot, m5_awprot, m5_arprot;
	wire [2:0]  m7_awprot, m7_arprot, m8_awprot, m8_arprot;
	wire [31:0] m0_wdata, m1_wdata, m2_wdata, m3_wdata, m4_wdata, m5_wdata, m7_wdata, m8_wdata;
	wire [3:0]  m0_wstrb, m1_wstrb, m2_wstrb, m3_wstrb, m4_wstrb, m5_wstrb, m7_wstrb, m8_wstrb;
	wire        m0_awvalid, m0_wvalid, m0_bready, m0_arvalid, m0_rready;
	wire        m1_awvalid, m1_wvalid, m1_bready, m1_arvalid, m1_rready;
	wire        m2_awvalid, m2_wvalid, m2_bready, m2_arvalid, m2_rready;
	wire        m3_awvalid, m3_wvalid, m3_bready, m3_arvalid, m3_rready;
	wire        m4_awvalid, m4_wvalid, m4_bready, m4_arvalid, m4_rready;
	wire        m5_awvalid, m5_wvalid, m5_bready, m5_arvalid, m5_rready;
	wire        m7_awvalid, m7_wvalid, m7_bready, m7_arvalid, m7_rready;
	wire        m8_awvalid, m8_wvalid, m8_bready, m8_arvalid, m8_rready;

	wire        m3_awready_sr, m3_wready_sr, m3_bvalid_sr, m3_arready_sr, m3_rvalid_sr;
	wire [1:0]  m3_bresp_sr, m3_rresp_sr;
	wire [31:0] m3_rdata_sr;

	/* M6 GPU 64-bit BAR0 wires */
	wire [16:0] mg_awaddr, mg_araddr;
	wire [3:0]  mg_awid, mg_arid;
	wire [7:0]  mg_arlen;
	wire [63:0] mg_wdata;
	wire [7:0]  mg_wstrb;
	wire        mg_awvalid, mg_wlast, mg_wvalid, mg_bready, mg_arvalid, mg_rready;

	/* Per-slave stall injection masks for MMIO timeout fault tests (bit k = 1 -> slave k hangs) */
	reg [8:0] stall_wr = 9'd0;
	reg [8:0] stall_rd = 9'd0;

	/* M3 stall gate so we can trigger M3 self-fault and verify CPU fault vs JTAG read */
	wire        m3_awvalid_g = m3_awvalid && !stall_wr[3];
	wire        m3_wvalid_g  = m3_wvalid  && !stall_wr[3];
	wire        m3_awready_g = m3_awready_sr && !stall_wr[3];
	wire        m3_wready_g  = m3_wready_sr  && !stall_wr[3];
	wire        m3_bvalid_g  = m3_bvalid_sr  && !stall_wr[3];
	wire        m3_arvalid_g = m3_arvalid && !stall_rd[3];
	wire        m3_arready_g = m3_arready_sr && !stall_rd[3];
	wire        m3_rvalid_g  = m3_rvalid_sr  && !stall_rd[3];

	/* Simple AXI4-Lite responder for M0,M1,M2,M4,M5,M7,M8 */
	reg [8:0] mm_bvalid = 9'd0, mm_rvalid = 9'd0;
	wire [8:0] mm_awvalid_v = {m8_awvalid, m7_awvalid, 1'b0, m5_awvalid, m4_awvalid, 1'b0, m2_awvalid, m1_awvalid, m0_awvalid};
	wire [8:0] mm_wvalid_v  = {m8_wvalid,  m7_wvalid,  1'b0, m5_wvalid,  m4_wvalid,  1'b0, m2_wvalid,  m1_wvalid,  m0_wvalid};
	wire [8:0] mm_bready_v  = {m8_bready,  m7_bready,  1'b0, m5_bready,  m4_bready,  1'b0, m2_bready,  m1_bready,  m0_bready};
	wire [8:0] mm_arvalid_v = {m8_arvalid, m7_arvalid, 1'b0, m5_arvalid, m4_arvalid, 1'b0, m2_arvalid, m1_arvalid, m0_arvalid};
	wire [8:0] mm_rready_v  = {m8_rready,  m7_rready,  1'b0, m5_rready,  m4_rready,  1'b0, m2_rready,  m1_rready,  m0_rready};
	wire [8:0] mm_awready_v = (~stall_wr) & (~mm_bvalid);
	wire [8:0] mm_wready_v  = (~stall_wr) & (~mm_bvalid);
	wire [8:0] mm_arready_v = (~stall_rd) & (~mm_rvalid);

	/* M6 GPU 64-bit BAR0 responder */
	reg mg_bvalid = 1'b0, mg_rvalid = 1'b0;
	wire mg_awready = !stall_wr[6] && !mg_bvalid;
	wire mg_wready  = !stall_wr[6] && !mg_bvalid;
	wire mg_arready = !stall_rd[6] && !mg_rvalid;

	integer si;
	always @(posedge clk or negedge soc_rst_n_p) begin
		if (!soc_rst_n_p) begin
			mm_bvalid <= 9'd0;
			mm_rvalid <= 9'd0;
			mg_bvalid <= 1'b0;
			mg_rvalid <= 1'b0;
		end else begin
			for (si = 0; si < 9; si = si + 1) begin
				if (mm_awvalid_v[si] && mm_awready_v[si] && mm_wvalid_v[si] && mm_wready_v[si])
					mm_bvalid[si] <= 1'b1;
				else if (mm_bvalid[si] && mm_bready_v[si])
					mm_bvalid[si] <= 1'b0;

				if (mm_arvalid_v[si] && mm_arready_v[si])
					mm_rvalid[si] <= 1'b1;
				else if (mm_rvalid[si] && mm_rready_v[si])
					mm_rvalid[si] <= 1'b0;
			end
			if (mg_awvalid && mg_awready && mg_wvalid && mg_wready)
				mg_bvalid <= 1'b1;
			else if (mg_bvalid && mg_bready)
				mg_bvalid <= 1'b0;
			if (mg_arvalid && mg_arready)
				mg_rvalid <= 1'b1;
			else if (mg_rvalid && mg_rready)
				mg_rvalid <= 1'b0;
		end
	end

	/* DDR4 MIG 256-bit wires (xbar -> mux -> behavioral DDR4 model) */
	wire [3:0]   ddr_awid, ddr_bid, ddr_arid, ddr_rid;
	wire [29:0]  ddr_awaddr, ddr_araddr;
	wire [7:0]   ddr_awlen, ddr_arlen;
	wire [2:0]   ddr_awsize, ddr_arsize, ddr_awprot, ddr_arprot;
	wire [1:0]   ddr_awburst, ddr_arburst, ddr_bresp, ddr_rresp;
	wire [3:0]   ddr_awcache, ddr_arcache;
	wire         ddr_awvalid, ddr_awready, ddr_wlast, ddr_wvalid, ddr_wready, ddr_bvalid, ddr_bready;
	wire         ddr_arvalid, ddr_arready, ddr_rlast, ddr_rvalid, ddr_rready;
	wire [255:0] ddr_wdata, ddr_rdata;
	wire [31:0]  ddr_wstrb;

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

	wire [3:0]   mig_awid, mig_bid, mig_arid, mig_rid;
	wire [29:0]  mig_awaddr, mig_araddr;
	wire [7:0]   mig_awlen, mig_arlen;
	wire [2:0]   mig_awsize, mig_arsize, mig_awprot, mig_arprot;
	wire [1:0]   mig_awburst, mig_arburst, mig_bresp, mig_rresp;
	wire [3:0]   mig_awcache, mig_arcache;
	wire         mig_awvalid, mig_awready, mig_wlast, mig_wvalid, mig_wready, mig_bvalid, mig_bready;
	wire         mig_arvalid, mig_arready, mig_rlast, mig_rvalid, mig_rready;
	wire [255:0] mig_wdata, mig_rdata;
	wire [31:0]  mig_wstrb;

	/* Passive DDR Error Recorder on CPU port */
	mp_ddr_err_rec u_rec (
		.clk             (clk),
		.rst_n           (periph_rst_n),
		.bus_rst_n       (soc_rst_n_p),
		.awaddr_i        (cpu_awaddr),
		.awcache_i       (cpu_awcache),
		.awvalid_i       (cpu_awvalid),
		.awready_i       (cpu_awready),
		.bresp_i         (cpu_bresp),
		.bvalid_i        (cpu_bvalid),
		.bready_i        (cpu_bready),
		.araddr_i        (cpu_araddr),
		.arcache_i       (cpu_arcache),
		.arvalid_i       (cpu_arvalid),
		.arready_i       (cpu_arready),
		.rresp_i         (cpu_rresp),
		.rlast_i         (cpu_rlast),
		.rvalid_i        (cpu_rvalid),
		.rready_i        (cpu_rready),
		.cpu_clr_valid_i (memerr_cpu_clr_v),
		.cpu_clr_more_i  (memerr_cpu_clr_m),
		.jtag_clr_i      (jtag_memerr_clr),
		.memerr_stat_o   (memerr_stat),
		.memerr_addr_lo_o(memerr_addr_lo),
		.memerr_addr_hi_o(memerr_addr_hi)
	);

	/* SoC Crossbar (short MMIO timeouts for fast sim; real 128-cycle W_BEAT_TIMEOUT) */
	mp_soc_xbar #(
		.A_W              (36),
		.MMIO_TIMEOUT     (22'd32),
		.PCIE_MMIO_TIMEOUT(22'd64),
		.W_BEAT_TIMEOUT   (16'd128),
		.HAS_SLAVE_RST_IN (1),
		.ENABLE_PCIERP    (1),
		.PCIE_ERR_SLVERR  (0)
	) u_xbar (
		.clk          (clk),
		.rst_n        (soc_rst_n_p),
		.gpu_in_rst_i (!gpu_sw_rst_n),
		.sdio_in_rst_i(!sdio_sw_rst_n),
		.eth_in_rst_i (!eth_sw_rst_n),
		.pcie_in_rst_i(!pcie_sw_rst_n),

		.s_cpu_awid(cpu_awid), .s_cpu_awaddr(cpu_awaddr), .s_cpu_awlen(cpu_awlen),
		.s_cpu_awsize(cpu_awsize), .s_cpu_awburst(cpu_awburst), .s_cpu_awcache(cpu_awcache),
		.s_cpu_awprot(3'b000), .s_cpu_awvalid(cpu_awvalid), .s_cpu_awready(cpu_awready),
		.s_cpu_wdata(cpu_wdata), .s_cpu_wstrb(cpu_wstrb), .s_cpu_wlast(cpu_wlast),
		.s_cpu_wvalid(cpu_wvalid), .s_cpu_wready(cpu_wready),
		.s_cpu_bid(cpu_bid), .s_cpu_bresp(cpu_bresp), .s_cpu_bvalid(cpu_bvalid), .s_cpu_bready(cpu_bready),
		.s_cpu_arid(cpu_arid), .s_cpu_araddr(cpu_araddr), .s_cpu_arlen(cpu_arlen),
		.s_cpu_arsize(cpu_arsize), .s_cpu_arburst(cpu_arburst), .s_cpu_arcache(cpu_arcache),
		.s_cpu_arprot(3'b000), .s_cpu_arvalid(cpu_arvalid), .s_cpu_arready(cpu_arready),
		.s_cpu_rid(cpu_rid), .s_cpu_rdata(cpu_rdata), .s_cpu_rresp(cpu_rresp),
		.s_cpu_rlast(cpu_rlast), .s_cpu_rvalid(cpu_rvalid), .s_cpu_rready(cpu_rready),

		/* GPU S0 idle */
		.s_gpu_awid(1'b0), .s_gpu_awaddr(36'd0), .s_gpu_awlen(8'd0), .s_gpu_awsize(3'b110),
		.s_gpu_awburst(2'b01), .s_gpu_awcache(4'd0), .s_gpu_awprot(3'd0), .s_gpu_awvalid(1'b0), .s_gpu_awready(),
		.s_gpu_wdata(512'd0), .s_gpu_wstrb(64'd0), .s_gpu_wlast(1'b0), .s_gpu_wvalid(1'b0), .s_gpu_wready(),
		.s_gpu_bid(), .s_gpu_bresp(), .s_gpu_bvalid(), .s_gpu_bready(1'b1),
		.s_gpu_arid(1'b0), .s_gpu_araddr(36'd0), .s_gpu_arlen(8'd0), .s_gpu_arsize(3'b110),
		.s_gpu_arburst(2'b01), .s_gpu_arcache(4'd0), .s_gpu_arprot(3'd0), .s_gpu_arvalid(1'b0), .s_gpu_arready(),
		.s_gpu_rid(), .s_gpu_rdata(), .s_gpu_rresp(), .s_gpu_rlast(), .s_gpu_rvalid(), .s_gpu_rready(1'b1),

		/* ETH S2 (used for DMA error non-recording test) */
		.s_eth_awid(4'd0), .s_eth_awaddr(eth_awaddr), .s_eth_awlen(8'd0), .s_eth_awsize(3'b011),
		.s_eth_awburst(2'b01), .s_eth_awcache(4'b0011), .s_eth_awprot(3'd0), .s_eth_awvalid(eth_awvalid), .s_eth_awready(eth_awready),
		.s_eth_wdata(64'hDEAD_BEEF_CAFE_BABE), .s_eth_wstrb(8'hFF), .s_eth_wlast(eth_wlast), .s_eth_wvalid(eth_wvalid), .s_eth_wready(eth_wready),
		.s_eth_bid(eth_bid), .s_eth_bresp(eth_bresp), .s_eth_bvalid(eth_bvalid), .s_eth_bready(1'b1),
		.s_eth_arid(4'd0), .s_eth_araddr(36'd0), .s_eth_arlen(8'd0), .s_eth_arsize(3'b011),
		.s_eth_arburst(2'b01), .s_eth_arcache(4'd0), .s_eth_arprot(3'd0), .s_eth_arvalid(1'b0), .s_eth_arready(),
		.s_eth_rid(), .s_eth_rdata(), .s_eth_rresp(), .s_eth_rlast(), .s_eth_rvalid(), .s_eth_rready(1'b1),

		/* PCIe S3 idle */
		.s_pcie_awid(4'd0), .s_pcie_awaddr(36'd0), .s_pcie_awlen(8'd0), .s_pcie_awsize(3'b100),
		.s_pcie_awburst(2'b01), .s_pcie_awcache(4'd0), .s_pcie_awprot(3'd0), .s_pcie_awvalid(1'b0), .s_pcie_awready(),
		.s_pcie_wdata(128'd0), .s_pcie_wstrb(16'd0), .s_pcie_wlast(1'b0), .s_pcie_wvalid(1'b0), .s_pcie_wready(),
		.s_pcie_bid(), .s_pcie_bresp(), .s_pcie_bvalid(), .s_pcie_bready(1'b1),
		.s_pcie_arid(4'd0), .s_pcie_araddr(36'd0), .s_pcie_arlen(8'd0), .s_pcie_arsize(3'b100),
		.s_pcie_arburst(2'b01), .s_pcie_arcache(4'd0), .s_pcie_arprot(3'd0), .s_pcie_arvalid(1'b0), .s_pcie_arready(),
		.s_pcie_rid(), .s_pcie_rdata(), .s_pcie_rresp(), .s_pcie_rlast(), .s_pcie_rvalid(), .s_pcie_rready(1'b1),

		/* DDR4 master -> mux */
		.m_ddr_awid(ddr_awid), .m_ddr_awaddr(ddr_awaddr), .m_ddr_awlen(ddr_awlen),
		.m_ddr_awsize(ddr_awsize), .m_ddr_awburst(ddr_awburst), .m_ddr_awcache(ddr_awcache),
		.m_ddr_awprot(ddr_awprot), .m_ddr_awvalid(ddr_awvalid), .m_ddr_awready(ddr_awready),
		.m_ddr_wdata(ddr_wdata), .m_ddr_wstrb(ddr_wstrb), .m_ddr_wlast(ddr_wlast),
		.m_ddr_wvalid(ddr_wvalid), .m_ddr_wready(ddr_wready),
		.m_ddr_bid(ddr_bid), .m_ddr_bresp(ddr_bresp), .m_ddr_bvalid(ddr_bvalid), .m_ddr_bready(ddr_bready),
		.m_ddr_arid(ddr_arid), .m_ddr_araddr(ddr_araddr), .m_ddr_arlen(ddr_arlen),
		.m_ddr_arsize(ddr_arsize), .m_ddr_arburst(ddr_arburst), .m_ddr_arcache(ddr_arcache),
		.m_ddr_arprot(ddr_arprot), .m_ddr_arvalid(ddr_arvalid), .m_ddr_arready(ddr_arready),
		.m_ddr_rid(ddr_rid), .m_ddr_rdata(ddr_rdata), .m_ddr_rresp(ddr_rresp),
		.m_ddr_rlast(ddr_rlast), .m_ddr_rvalid(ddr_rvalid), .m_ddr_rready(ddr_rready),

		/* M0..M8 */
		.m0_awaddr(m0_awaddr), .m0_awprot(m0_awprot), .m0_awvalid(m0_awvalid), .m0_awready(mm_awready_v[0]),
		.m0_wdata(m0_wdata), .m0_wstrb(m0_wstrb), .m0_wvalid(m0_wvalid), .m0_wready(mm_wready_v[0]),
		.m0_bresp(2'b00), .m0_bvalid(mm_bvalid[0]), .m0_bready(m0_bready),
		.m0_araddr(m0_araddr), .m0_arprot(m0_arprot), .m0_arvalid(m0_arvalid), .m0_arready(mm_arready_v[0]),
		.m0_rdata(32'h1111_0000), .m0_rresp(2'b00), .m0_rvalid(mm_rvalid[0]), .m0_rready(m0_rready),

		.m1_awaddr(m1_awaddr), .m1_awprot(m1_awprot), .m1_awvalid(m1_awvalid), .m1_awready(mm_awready_v[1]),
		.m1_wdata(m1_wdata), .m1_wstrb(m1_wstrb), .m1_wvalid(m1_wvalid), .m1_wready(mm_wready_v[1]),
		.m1_bresp(2'b00), .m1_bvalid(mm_bvalid[1]), .m1_bready(m1_bready),
		.m1_araddr(m1_araddr), .m1_arprot(m1_arprot), .m1_arvalid(m1_arvalid), .m1_arready(mm_arready_v[1]),
		.m1_rdata(32'h1111_0001), .m1_rresp(2'b00), .m1_rvalid(mm_rvalid[1]), .m1_rready(m1_rready),

		.m2_awaddr(m2_awaddr), .m2_awprot(m2_awprot), .m2_awvalid(m2_awvalid), .m2_awready(mm_awready_v[2]),
		.m2_wdata(m2_wdata), .m2_wstrb(m2_wstrb), .m2_wvalid(m2_wvalid), .m2_wready(mm_wready_v[2]),
		.m2_bresp(2'b00), .m2_bvalid(mm_bvalid[2]), .m2_bready(m2_bready),
		.m2_araddr(m2_araddr), .m2_arprot(m2_arprot), .m2_arvalid(m2_arvalid), .m2_arready(mm_arready_v[2]),
		.m2_rdata(32'h1111_0002), .m2_rresp(2'b00), .m2_rvalid(mm_rvalid[2]), .m2_rready(m2_rready),

		.m3_awaddr(m3_awaddr), .m3_awprot(m3_awprot), .m3_awvalid(m3_awvalid), .m3_awready(m3_awready_g),
		.m3_wdata(m3_wdata), .m3_wstrb(m3_wstrb), .m3_wvalid(m3_wvalid), .m3_wready(m3_wready_g),
		.m3_bresp(m3_bresp_sr), .m3_bvalid(m3_bvalid_g), .m3_bready(m3_bready),
		.m3_araddr(m3_araddr), .m3_arprot(m3_arprot), .m3_arvalid(m3_arvalid), .m3_arready(m3_arready_g),
		.m3_rdata(m3_rdata_sr), .m3_rresp(m3_rresp_sr), .m3_rvalid(m3_rvalid_g), .m3_rready(m3_rready),

		.m4_awaddr(m4_awaddr), .m4_awprot(m4_awprot), .m4_awvalid(m4_awvalid), .m4_awready(mm_awready_v[4]),
		.m4_wdata(m4_wdata), .m4_wstrb(m4_wstrb), .m4_wvalid(m4_wvalid), .m4_wready(mm_wready_v[4]),
		.m4_bresp(2'b00), .m4_bvalid(mm_bvalid[4]), .m4_bready(m4_bready),
		.m4_araddr(m4_araddr), .m4_arprot(m4_arprot), .m4_arvalid(m4_arvalid), .m4_arready(mm_arready_v[4]),
		.m4_rdata(32'h1111_0004), .m4_rresp(2'b00), .m4_rvalid(mm_rvalid[4]), .m4_rready(m4_rready),

		.m5_awaddr(m5_awaddr), .m5_awprot(m5_awprot), .m5_awvalid(m5_awvalid), .m5_awready(mm_awready_v[5]),
		.m5_wdata(m5_wdata), .m5_wstrb(m5_wstrb), .m5_wvalid(m5_wvalid), .m5_wready(mm_wready_v[5]),
		.m5_bresp(2'b00), .m5_bvalid(mm_bvalid[5]), .m5_bready(m5_bready),
		.m5_araddr(m5_araddr), .m5_arprot(m5_arprot), .m5_arvalid(m5_arvalid), .m5_arready(mm_arready_v[5]),
		.m5_rdata(32'h1111_0005), .m5_rresp(2'b00), .m5_rvalid(mm_rvalid[5]), .m5_rready(m5_rready),

		.m_gpu_awaddr(mg_awaddr), .m_gpu_awid(mg_awid), .m_gpu_awvalid(mg_awvalid), .m_gpu_awready(mg_awready),
		.m_gpu_wdata(mg_wdata), .m_gpu_wstrb(mg_wstrb), .m_gpu_wlast(mg_wlast), .m_gpu_wvalid(mg_wvalid), .m_gpu_wready(mg_wready),
		.m_gpu_bid(4'd0), .m_gpu_bresp(2'b00), .m_gpu_bvalid(mg_bvalid), .m_gpu_bready(mg_bready),
		.m_gpu_araddr(mg_araddr), .m_gpu_arid(mg_arid), .m_gpu_arlen(mg_arlen), .m_gpu_arvalid(mg_arvalid), .m_gpu_arready(mg_arready),
		.m_gpu_rdata(64'h1111_0006), .m_gpu_rid(4'd0), .m_gpu_rresp(2'b00), .m_gpu_rlast(1'b1), .m_gpu_rvalid(mg_rvalid), .m_gpu_rready(mg_rready),

		.m7_awaddr(m7_awaddr), .m7_awprot(m7_awprot), .m7_awvalid(m7_awvalid), .m7_awready(mm_awready_v[7]),
		.m7_wdata(m7_wdata), .m7_wstrb(m7_wstrb), .m7_wvalid(m7_wvalid), .m7_wready(mm_wready_v[7]),
		.m7_bresp(2'b00), .m7_bvalid(mm_bvalid[7]), .m7_bready(m7_bready),
		.m7_araddr(m7_araddr), .m7_arprot(m7_arprot), .m7_arvalid(m7_arvalid), .m7_arready(mm_arready_v[7]),
		.m7_rdata(32'h1111_0007), .m7_rresp(2'b00), .m7_rvalid(mm_rvalid[7]), .m7_rready(m7_rready),

		.m8_awaddr(m8_awaddr), .m8_awprot(m8_awprot), .m8_awvalid(m8_awvalid), .m8_awready(mm_awready_v[8]),
		.m8_wdata(m8_wdata), .m8_wstrb(m8_wstrb), .m8_wvalid(m8_wvalid), .m8_wready(mm_wready_v[8]),
		.m8_bresp(2'b00), .m8_bvalid(mm_bvalid[8]), .m8_bready(m8_bready),
		.m8_araddr(m8_araddr), .m8_arprot(m8_arprot), .m8_arvalid(m8_arvalid), .m8_arready(mm_arready_v[8]),
		.m8_rdata(32'h1111_0008), .m8_rresp(2'b00), .m8_rvalid(mm_rvalid[8]), .m8_rready(m8_rready),

		.m_pcie_mmio_awid(), .m_pcie_mmio_awaddr(), .m_pcie_mmio_awlen(), .m_pcie_mmio_awsize(),
		.m_pcie_mmio_awburst(), .m_pcie_mmio_awcache(), .m_pcie_mmio_awprot(), .m_pcie_mmio_awvalid(), .m_pcie_mmio_awready(1'b1),
		.m_pcie_mmio_wdata(), .m_pcie_mmio_wstrb(), .m_pcie_mmio_wlast(), .m_pcie_mmio_wvalid(), .m_pcie_mmio_wready(1'b1),
		.m_pcie_mmio_bid(8'd0), .m_pcie_mmio_bresp(2'b00), .m_pcie_mmio_bvalid(1'b0), .m_pcie_mmio_bready(),
		.m_pcie_mmio_arid(), .m_pcie_mmio_araddr(), .m_pcie_mmio_arlen(), .m_pcie_mmio_arsize(),
		.m_pcie_mmio_arburst(), .m_pcie_mmio_arcache(), .m_pcie_mmio_arprot(), .m_pcie_mmio_arvalid(), .m_pcie_mmio_arready(1'b1),
		.m_pcie_mmio_rid(8'd0), .m_pcie_mmio_rdata(128'd0), .m_pcie_mmio_rresp(2'b00), .m_pcie_mmio_rlast(1'b1), .m_pcie_mmio_rvalid(1'b0), .m_pcie_mmio_rready(),

		.mmio_w_fault_o(xbar_w_fault),
		.mmio_r_fault_o(xbar_r_fault),
		.w_drain_cap_o (xbar_w_drain_cap)
	);

	/* SysRegs on M3 */
	mp_sysregs u_sysregs (
		.clk(clk), .rst_n(periph_rst_n), .bus_rst_n(soc_rst_n_p),
		.s_axi_awaddr(m3_awaddr), .s_axi_awprot(m3_awprot), .s_axi_awvalid(m3_awvalid_g), .s_axi_awready(m3_awready_sr),
		.s_axi_wdata(m3_wdata), .s_axi_wstrb(m3_wstrb), .s_axi_wvalid(m3_wvalid_g), .s_axi_wready(m3_wready_sr),
		.s_axi_bresp(m3_bresp_sr), .s_axi_bvalid(m3_bvalid_sr), .s_axi_bready(m3_bready),
		.s_axi_araddr(m3_araddr), .s_axi_arprot(m3_arprot), .s_axi_arvalid(m3_arvalid_g), .s_axi_arready(m3_arready_sr),
		.s_axi_rdata(m3_rdata_sr), .s_axi_rresp(m3_rresp_sr), .s_axi_rvalid(m3_rvalid_sr), .s_axi_rready(m3_rready),
		.ddr4_cal_done_i(1'b1), .mmcm_locked_i(1'b1),
		.gpu_irq_i(1'b0), .sdio_irq_i(1'b0), .eth_irq_i(1'b0), .uart_irq_i(1'b0),
		.pcie_lnk_up_i(1'b0), .pcie_irq_i(1'b0),
		.led_o(), .fan_pwm_o(),
		.gpu_sw_rst_no(gpu_sw_rst_n), .sdio_sw_rst_no(sdio_sw_rst_n),
		.eth_sw_rst_no(eth_sw_rst_n), .pcie_sw_rst_no(pcie_sw_rst_n),
		.xbar_w_drain_cap_i(xbar_w_drain_cap),
		.mmio_w_fault_i(xbar_w_fault),
		.mmio_r_fault_i(xbar_r_fault),
		.memerr_stat_i(memerr_stat),
		.memerr_addr_lo_i(memerr_addr_lo),
		.memerr_addr_hi_i(memerr_addr_hi),
		.memerr_cpu_clr_valid_o(memerr_cpu_clr_v),
		.memerr_cpu_clr_more_o(memerr_cpu_clr_m),
		.caps_o(sys_caps),
		.mmio_fault_o(sys_mmio_fault)
	);

	/* JTAG Debug Bridge + DDR Mux */
	reg        uart_snoop_v = 1'b0;
	reg [7:0]  uart_snoop_b = 8'd0;

	mp_jtag_debug #(.UART_FIFO_LOG2(8)) u_jtag (
		.clk(clk), .rst_n(periph_rst_n),
		.tck(tck), .tdi(tdi), .tdo(tdo),
		.sel(sel), .capture(capture), .shift(shift), .update(update),
		.ddr_cal_done_i(1'b1),
		.soc_rst_n_i(soc_rst_n_p),
		.cpu_hold_rst_o(cpu_hold_rst),
		.boot_ddr_o(boot_ddr),
		.err_caps_i(sys_caps),
		.err_mmio_fault_i(sys_mmio_fault),
		.err_memerr_stat_i(memerr_stat),
		.err_memerr_addr_lo_i(memerr_addr_lo),
		.err_memerr_addr_hi_i(memerr_addr_hi),
		.err_memerr_clr_o(jtag_memerr_clr),
		.uart_snoop_valid_i(uart_snoop_v), .uart_snoop_byte_i(uart_snoop_b),
		.uart_rx_inj_valid_o(), .uart_rx_inj_byte_o(),
		.m_ddr_awid(jd_awid), .m_ddr_awaddr(jd_awaddr), .m_ddr_awlen(jd_awlen),
		.m_ddr_awsize(jd_awsize), .m_ddr_awburst(jd_awburst), .m_ddr_awcache(jd_awcache),
		.m_ddr_awprot(jd_awprot), .m_ddr_awvalid(jd_awvalid), .m_ddr_awready(jd_awready),
		.m_ddr_wdata(jd_wdata), .m_ddr_wstrb(jd_wstrb), .m_ddr_wlast(jd_wlast),
		.m_ddr_wvalid(jd_wvalid), .m_ddr_wready(jd_wready),
		.m_ddr_bid(jd_bid), .m_ddr_bresp(jd_bresp), .m_ddr_bvalid(jd_bvalid), .m_ddr_bready(jd_bready),
		.m_ddr_arid(jd_arid), .m_ddr_araddr(jd_araddr), .m_ddr_arlen(jd_arlen),
		.m_ddr_arsize(jd_arsize), .m_ddr_arburst(jd_arburst), .m_ddr_arcache(jd_arcache),
		.m_ddr_arprot(jd_arprot), .m_ddr_arvalid(jd_arvalid), .m_ddr_arready(jd_arready),
		.m_ddr_rid(jd_rid), .m_ddr_rdata(jd_rdata), .m_ddr_rresp(jd_rresp),
		.m_ddr_rlast(jd_rlast), .m_ddr_rvalid(jd_rvalid), .m_ddr_rready(jd_rready)
	);

	mp_jtag_ddr_mux u_ddr_mux (
		.clk(clk), .rst_n(periph_rst_n),
		.soc_rst_req_i(cpu_hold_rst),
		.soc_rst_n_o(jtag_soc_rst_n_p),
		.s0_awid(ddr_awid), .s0_awaddr(ddr_awaddr), .s0_awlen(ddr_awlen),
		.s0_awsize(ddr_awsize), .s0_awburst(ddr_awburst), .s0_awcache(ddr_awcache), .s0_awprot(ddr_awprot),
		.s0_awvalid(ddr_awvalid), .s0_awready(ddr_awready),
		.s0_wdata(ddr_wdata), .s0_wstrb(ddr_wstrb), .s0_wlast(ddr_wlast),
		.s0_wvalid(ddr_wvalid), .s0_wready(ddr_wready),
		.s0_bid(ddr_bid), .s0_bresp(ddr_bresp), .s0_bvalid(ddr_bvalid), .s0_bready(ddr_bready),
		.s0_arid(ddr_arid), .s0_araddr(ddr_araddr), .s0_arlen(ddr_arlen),
		.s0_arsize(ddr_arsize), .s0_arburst(ddr_arburst), .s0_arcache(ddr_arcache), .s0_arprot(ddr_arprot),
		.s0_arvalid(ddr_arvalid), .s0_arready(ddr_arready),
		.s0_rid(ddr_rid), .s0_rdata(ddr_rdata), .s0_rresp(ddr_rresp),
		.s0_rlast(ddr_rlast), .s0_rvalid(ddr_rvalid), .s0_rready(ddr_rready),
		.s1_awid(jd_awid), .s1_awaddr(jd_awaddr), .s1_awlen(jd_awlen),
		.s1_awsize(jd_awsize), .s1_awburst(jd_awburst), .s1_awcache(jd_arcache), .s1_awprot(jd_awprot),
		.s1_awvalid(jd_awvalid), .s1_awready(jd_awready),
		.s1_wdata(jd_wdata), .s1_wstrb(jd_wstrb), .s1_wlast(jd_wlast),
		.s1_wvalid(jd_wvalid), .s1_wready(jd_wready),
		.s1_bid(jd_bid), .s1_bresp(jd_bresp), .s1_bvalid(jd_bvalid), .s1_bready(jd_bready),
		.s1_arid(jd_arid), .s1_araddr(jd_araddr), .s1_arlen(jd_arlen),
		.s1_arsize(jd_arsize), .s1_arburst(jd_arburst), .s1_arcache(jd_arcache), .s1_arprot(jd_arprot),
		.s1_arvalid(jd_arvalid), .s1_arready(jd_arready),
		.s1_rid(jd_rid), .s1_rdata(jd_rdata), .s1_rresp(jd_rresp),
		.s1_rlast(jd_rlast), .s1_rvalid(jd_rvalid), .s1_rready(jd_rready),
		.m_awid(mig_awid), .m_awaddr(mig_awaddr), .m_awlen(mig_awlen),
		.m_awsize(mig_awsize), .m_awburst(mig_awburst), .m_awcache(mig_awcache), .m_awprot(mig_awprot),
		.m_awvalid(mig_awvalid), .m_awready(mig_awready),
		.m_wdata(mig_wdata), .m_wstrb(mig_wstrb), .m_wlast(mig_wlast),
		.m_wvalid(mig_wvalid), .m_wready(mig_wready),
		.m_bid(mig_bid), .m_bresp(mig_bresp), .m_bvalid(mig_bvalid), .m_bready(mig_bready),
		.m_arid(mig_arid), .m_araddr(mig_araddr), .m_arlen(mig_arlen),
		.m_arsize(mig_arsize), .m_arburst(mig_arburst), .m_arcache(mig_arcache), .m_arprot(mig_arprot),
		.m_arvalid(mig_arvalid), .m_arready(mig_arready),
		.m_rid(mig_rid), .m_rdata(mig_rdata), .m_rresp(mig_rresp),
		.m_rlast(mig_rlast), .m_rvalid(mig_rvalid), .m_rready(mig_rready)
	);

	/* Behavioral 256-bit DDR4 MIG slave (4 KiB = 128 x 32B words, stall & error injection) */
	reg [255:0] ddr_mem [0:511];
	reg         ddr_stall_all      = 1'b0;
	reg [1:0]   ddr_inj_bresp      = 2'b00;
	reg [1:0]   ddr_inj_rresp      = 2'b00;
	reg [1:0]   ddr_inj_rresp_last = 2'b00;
	reg         ddr_inj_rresp_mix  = 1'b0;

	reg         mw_active = 1'b0;
	reg [3:0]   mw_id = 4'd0;
	reg [8:0]   mw_idx = 9'd0;
	reg         mb_valid_q = 1'b0;
	reg [3:0]   mb_id_q = 4'd0;
	reg [1:0]   mb_resp_q = 2'b00;

	reg         mr_active = 1'b0;
	reg [3:0]   mr_id = 4'd0;
	reg [8:0]   mr_idx = 9'd0;
	reg [7:0]   mr_rem = 8'd0;
	reg         mr_valid_q = 1'b0;
	reg [3:0]   mr_id_q = 4'd0;
	reg [255:0] mr_data_q = 256'd0;
	reg [1:0]   mr_resp_q = 2'b00;
	reg         mr_last_q = 1'b0;

	assign mig_awready = !ddr_stall_all && !mw_active && !mb_valid_q;
	assign mig_wready  = !ddr_stall_all && mw_active;
	assign mig_bid     = mb_id_q;
	assign mig_bresp   = mb_resp_q;
	assign mig_bvalid  = mb_valid_q;

	assign mig_arready = !ddr_stall_all && !mr_active && !mr_valid_q;
	assign mig_rid     = mr_id_q;
	assign mig_rdata   = mr_data_q;
	assign mig_rresp   = mr_resp_q;
	assign mig_rlast   = mr_last_q;
	assign mig_rvalid  = mr_valid_q;

	integer bi;
	always @(posedge clk or negedge periph_rst_n) begin
		if (!periph_rst_n) begin
			mw_active <= 1'b0; mb_valid_q <= 1'b0;
			mr_active <= 1'b0; mr_valid_q <= 1'b0;
		end else begin
			if (mig_awvalid && mig_awready) begin
				mw_active <= 1'b1;
				mw_id     <= mig_awid;
				mw_idx    <= mig_awaddr[13:5];
			end
			if (mig_wvalid && mig_wready) begin
				for (bi = 0; bi < 32; bi = bi + 1) begin
					if (mig_wstrb[bi])
						ddr_mem[mw_idx][bi*8 +: 8] <= mig_wdata[bi*8 +: 8];
				end
				mw_idx <= mw_idx + 9'd1;
				if (mig_wlast) begin
					mw_active  <= 1'b0;
					mb_valid_q <= 1'b1;
					mb_id_q    <= mw_id;
					mb_resp_q  <= ddr_inj_bresp;
				end
			end
			if (mb_valid_q && mig_bready)
				mb_valid_q <= 1'b0;

			if (mig_arvalid && mig_arready) begin
				mr_active <= 1'b1;
				mr_id     <= mig_arid;
				mr_idx    <= mig_araddr[13:5];
				mr_rem    <= mig_arlen;
			end
			if (mr_valid_q && mig_rready)
				mr_valid_q <= 1'b0;
			if (mr_active && (!mr_valid_q || mig_rready)) begin
				mr_valid_q <= 1'b1;
				mr_id_q    <= mr_id;
				mr_data_q  <= ddr_mem[mr_idx];
				mr_resp_q  <= (ddr_inj_rresp_mix && (mr_rem == 8'd0)) ? ddr_inj_rresp_last : ddr_inj_rresp;
				mr_last_q  <= (mr_rem == 8'd0);
				mr_idx     <= mr_idx + 9'd1;
				if (mr_rem == 8'd0)
					mr_active <= 1'b0;
				else
					mr_rem <= mr_rem - 8'd1;
			end
		end
	end

	/* Monitor: during ERR_STAT commands, JTAG must NEVER assert DDR AW/AR,
	 * and JTAG clear must fire on the EXACT same edge as rdata32_p capture (no extra FF). */
	reg chk_no_jtag_ddr = 1'b0;
	integer errs = 0;
	always @(posedge clk) begin
		if (chk_no_jtag_ddr && (jd_awvalid || jd_arvalid)) begin
			$display("FAIL [no_ddr_on_err_stat]: jd_awvalid=%b jd_arvalid=%b", jd_awvalid, jd_arvalid);
			errs = errs + 1;
		end
		if (periph_rst_n && jtag_memerr_clr && (u_jtag.p_state != 3'd0)) begin
			$display("FAIL [jtag_clr_extra_ff]: jtag_memerr_clr asserted in p_state=%0d (must be same edge as P_IDLE capture)", u_jtag.p_state);
			errs = errs + 1;
		end
	end

	/* ---------------- Helper Tasks ---------------- */
	task tick; begin @(posedge clk); #1; end endtask

	task jtag_scan40;
		input  [7:0]  op;
		input  [31:0] arg;
		output [7:0]  fl_out;
		output [31:0] data_out;
		reg [39:0] tx, rx;
		integer b;
		begin
			tx = {arg, op};
			rx = 40'd0;
			sel = 1'b1;
			capture = 1'b1; shift = 1'b0; update = 1'b0;
			#tck_half_ns; tck = 1'b1; #tck_half_ns; tck = 1'b0;
			capture = 1'b0; shift = 1'b1;
			for (b = 0; b < 40; b = b + 1) begin
				tdi = tx[b];
				rx[b] = tdo;
				#tck_half_ns; tck = 1'b1; #tck_half_ns; tck = 1'b0;
			end
			shift = 1'b0; update = 1'b1;
			#tck_half_ns; tck = 1'b1; #tck_half_ns; tck = 1'b0;
			update = 1'b0;
			repeat (4) begin #tck_half_ns; tck = 1'b1; #tck_half_ns; tck = 1'b0; end
			fl_out   = rx[7:0];
			data_out = rx[39:8];
		end
	endtask

	task jtag_set_ctrl;
		input [31:0] ctrl;
		reg [7:0] fl; reg [31:0] d;
		begin
			jtag_scan40(8'h02, ctrl, fl, d);
			jtag_scan40(8'h00, 32'd0, fl, d);
			while (fl[0]) jtag_scan40(8'h00, 32'd0, fl, d);
		end
	endtask

	task jtag_err_read;
		input  [31:0] arg;
		output [31:0] val;
		reg [7:0] fl; reg [31:0] d;
		begin
			chk_no_jtag_ddr = 1'b1;
			jtag_scan40(8'h09, arg, fl, d);
			jtag_scan40(8'h05, 32'd0, fl, d);
			while (fl[0]) jtag_scan40(8'h05, 32'd0, fl, d);
			val = d;
			chk_no_jtag_ddr = 1'b0;
		end
	endtask

	task cpu_mmio_write;
		input  [35:0] addr;
		input  [31:0] data;
		output [1:0]  resp;
		reg aw_done, w_done;
		begin
			cpu_awaddr = addr; cpu_awlen = 8'd0; cpu_awsize = 3'b010; cpu_awcache = 4'b0000;
			cpu_awvalid = 1'b1;
			cpu_wdata = {4{data}}; cpu_wstrb = 16'h000F << addr[3:0]; cpu_wlast = 1'b1; cpu_wvalid = 1'b1;
			aw_done = 1'b0; w_done = 1'b0;
			while (!(aw_done && w_done)) begin
				@(posedge clk);
				if (cpu_awvalid && cpu_awready) aw_done = 1'b1;
				if (cpu_wvalid  && cpu_wready)  w_done  = 1'b1;
				#1;
				if (aw_done) cpu_awvalid = 1'b0;
				if (w_done)  begin cpu_wvalid = 1'b0; cpu_wlast = 1'b0; end
			end
			while (!cpu_bvalid) tick();
			resp = cpu_bresp;
			tick();
		end
	endtask

	task cpu_mmio_read;
		input  [35:0] addr;
		output [31:0] data;
		output [1:0]  resp;
		begin
			cpu_araddr = addr; cpu_arlen = 8'd0; cpu_arsize = 3'b010; cpu_arcache = 4'b0000;
			cpu_arvalid = 1'b1;
			while (!cpu_arready) tick();
			tick();
			cpu_arvalid = 1'b0;
			while (!cpu_rvalid) tick();
			data = cpu_rdata[addr[3:2]*32 +: 32];
			resp = cpu_rresp;
			tick();
		end
	endtask

	/* CPU 4-beat (64B) cacheable DDR write with configurable mid-burst W stall */
	task cpu_ddr_wr_stall;
		input  [35:0] addr;
		input  integer stall_cyc;
		input  [127:0] pat;
		output [1:0]  resp;
		integer b;
		begin
			cpu_awaddr = addr; cpu_awlen = 8'd3; cpu_awsize = 3'b100; cpu_awcache = 4'b0011;
			cpu_awvalid = 1'b1;
			while (!cpu_awready) tick();
			tick();
			cpu_awvalid = 1'b0;
			/* Beat 0 */
			cpu_wdata = pat; cpu_wstrb = 16'hFFFF; cpu_wlast = 1'b0; cpu_wvalid = 1'b1;
			while (!cpu_wready) tick();
			tick();
			cpu_wvalid = 1'b0;
			/* Stall mid-burst */
			repeat (stall_cyc) tick();
			/* Beats 1..3 */
			for (b = 1; b < 4; b = b + 1) begin
				cpu_wdata = pat + b; cpu_wstrb = 16'hFFFF; cpu_wlast = (b == 3); cpu_wvalid = 1'b1;
				while (!cpu_wready) tick();
				tick();
			end
			cpu_wvalid = 1'b0; cpu_wlast = 1'b0;
			while (!cpu_bvalid) tick();
			resp = cpu_bresp;
			tick();
		end
	endtask

	/* CPU 4-beat (64B) cacheable DDR read, capturing per-beat RRESP */
	task cpu_ddr_rd_burst4;
		input  [35:0] addr;
		output [1:0]  r0, r1, r2, r3;
		integer b;
		begin
			cpu_araddr = addr; cpu_arlen = 8'd3; cpu_arsize = 3'b100; cpu_arcache = 4'b0011;
			cpu_arvalid = 1'b1;
			while (!cpu_arready) tick();
			tick();
			cpu_arvalid = 1'b0;
			r0 = 2'b00; r1 = 2'b00; r2 = 2'b00; r3 = 2'b00;
			for (b = 0; b < 4; b = b + 1) begin
				while (!cpu_rvalid) tick();
				if (b == 0) r0 = cpu_rresp;
				if (b == 1) r1 = cpu_rresp;
				if (b == 2) r2 = cpu_rresp;
				if (b == 3) r3 = cpu_rresp;
				tick();
			end
		end
	endtask

	task check32;
		input [31:0] got, exp;
		input [8*48-1:0] lbl;
		begin
			if (got !== exp) begin
				$display("FAIL [%0s]: got 0x%08x exp 0x%08x", lbl, got, exp);
				errs = errs + 1;
			end
		end
	endtask

	reg [31:0] rval, jval, cpu_v;
	reg [1:0]  resp, rb0, rb1, rb2, rb3;
	reg [7:0]  fl;
	reg [35:0] mmio_base [0:8];
	integer k, f;

	initial begin
		mmio_base[0] = 36'h0_0001_0000; /* M0 BootROM */
		mmio_base[1] = 36'h0_0002_0000; /* M1 OCM */
		mmio_base[2] = 36'h0_1000_0000; /* M2 UART0 */
		mmio_base[3] = 36'h0_1001_0000; /* M3 SysRegs */
		mmio_base[4] = 36'h0_1002_0000; /* M4 SDIO */
		mmio_base[5] = 36'h0_1004_0000; /* M5 ETH */
		mmio_base[6] = 36'h0_2000_0000; /* M6 GPU */
		mmio_base[7] = 36'h0_1005_0000; /* M7 PCIe CSR */
		mmio_base[8] = 36'h0_3000_0000; /* M8 PCIe ECAM */

		periph_rst_n = 1'b0;
		repeat (5) tick();
		periph_rst_n = 1'b1;
		repeat (5) tick();

		/* Release CPU from JTAG hold */
		jtag_set_ctrl(32'h0000_0008); /* hold=0, boot_ddr=1 */
		repeat (10) tick();

		/* Verify CAPS == 0x13 via CPU and JTAG */
		cpu_mmio_read(36'h0_1001_0040, rval, resp);
		check32(rval, 32'h0000_0013, "cpu_caps");
		jtag_err_read(32'd0, jval);
		check32(jval, 32'h0000_0013, "jtag_caps");

		/* ================================================================= */
		/* Suite 1 (xbar W-drain timeout SLVERR + DDR error recording)       */
		/* ================================================================= */
		/* 1a. 127-cycle stall -> OKAY, COUNT=0 */
		cpu_ddr_wr_stall(36'h0_8000_1000, 127, 128'hAAAA_BBBB_CCCC_DDDD, resp);
		check32({30'd0, resp}, 32'd0, "wdrain_127_okay");
		cpu_mmio_read(36'h0_1001_0048, rval, resp);
		check32(rval, 32'h0000_0000, "wdrain_127_cnt0");

		/* 1b. Exact 128-cycle stall -> SLVERR after wlast, COUNT=1, KIND=0, ADDR=0x8000_2000 */
		cpu_ddr_wr_stall(36'h0_8000_2000, 128, 128'h1111_2222_3333_4444, resp);
		check32({30'd0, resp}, 32'd2, "wdrain_128_slverr");
		cpu_mmio_read(36'h0_1001_0048, rval, resp);
		check32(rval, 32'h0001_0201, "wdrain_128_stat");
		cpu_mmio_read(36'h0_1001_004C, rval, resp);
		check32(rval, 32'h8000_2000, "wdrain_128_addr_lo");
		cpu_mmio_read(36'h0_1001_0050, rval, resp);
		check32(rval, 32'h0000_0000, "wdrain_128_addr_hi");

		/* 1c. Subsequent normal write -> OKAY, data intact, COUNT stays 1 */
		cpu_ddr_wr_stall(36'h0_8000_3000, 0, 128'h5555_6666_7777_8888, resp);
		check32({30'd0, resp}, 32'd0, "wdrain_next_okay");
		cpu_mmio_read(36'h0_1001_0048, rval, resp);
		check32(rval, 32'h0001_0201, "wdrain_next_cnt_same");
		if (ddr_mem[9'h180][127:0] !== 128'h5555_6666_7777_8888) begin
			$display("FAIL [wdrain_next_data]: got %032x", ddr_mem[9'h180][127:0]);
			errs = errs + 1;
		end

		/* 1d. Ethernet DMA DDR SLVERR does NOT increment MEMERR_STAT */
		ddr_inj_bresp = 2'b10;
		eth_awaddr = 36'h0_8000_3800; eth_awvalid = 1'b1; eth_wvalid = 1'b1; eth_wlast = 1'b1;
		begin : eth_hs
			reg eaw, ew;
			eaw = 1'b0; ew = 1'b0;
			while (!(eaw && ew)) begin
				@(posedge clk);
				if (eth_awvalid && eth_awready) eaw = 1'b1;
				if (eth_wvalid  && eth_wready)  ew  = 1'b1;
				#1;
				if (eaw) eth_awvalid = 1'b0;
				if (ew)  begin eth_wvalid = 1'b0; eth_wlast = 1'b0; end
			end
		end
		while (!eth_bvalid) tick();
		tick();
		ddr_inj_bresp = 2'b00;
		cpu_mmio_read(36'h0_1001_0048, rval, resp);
		check32(rval, 32'h0001_0201, "dma_err_ignored");

		/* ================================================================= */
		/* Suite 2 (JTAG ERR_STAT at 1/15/30 MHz + Clear + 11 cmds)          */
		/* ================================================================= */
		for (f = 0; f < 3; f = f + 1) begin
			if (f == 0) tck_half_ns = 500; /* 1 MHz */
			if (f == 1) tck_half_ns = 33;  /* 15 MHz */
			if (f == 2) tck_half_ns = 17;  /* ~30 MHz */
			#3; /* shift phase relative to periph_clk */
			jtag_err_read(32'd0, jval); check32(jval, 32'h0000_0013, "tck_w0");
			jtag_err_read(32'd1, jval); check32(jval, 32'h0000_0000, "tck_w1");
			jtag_err_read(32'd2, jval); check32(jval, 32'h0001_0201, "tck_w2");
			jtag_err_read(32'd3, jval); check32(jval, 32'h8000_2000, "tck_w3");
			jtag_err_read(32'd4, jval); check32(jval, 32'h0000_0000, "tck_w4");
			jtag_err_read(32'd5, jval); check32(jval, 32'h0000_0000, "tck_w5_run");
			jtag_err_read(32'd6, jval); check32(jval, 32'h0000_0000, "tck_w6");
			jtag_err_read(32'd7, jval); check32(jval, 32'h0000_0000, "tck_w7");
		end
		tck_half_ns = 33;

		/* Clear MUST NOT work while running (soc_rst_n_p == 1) */
		jtag_err_read(32'h434C_0002, jval);
		check32(jval, 32'h0001_0201, "clr_blocked_running_ret");
		jtag_err_read(32'd2, jval);
		check32(jval, 32'h0001_0201, "clr_blocked_running_persist");

		/* Hold pending while DDR stalled: soc_rst_n_p stays 1, clear MUST NOT work, JTAG still readable */
		ddr_stall_all = 1'b1;
		cpu_araddr = 36'h0_8000_1000; cpu_arlen = 8'd0; cpu_arsize = 3'b100; cpu_arcache = 4'b0011;
		cpu_arvalid = 1'b1;
		repeat (20) tick(); /* AR sent into xbar/mux, stalled at MIG */
		jtag_set_ctrl(32'h0000_0009); /* hold=1 */
		repeat (10) tick();
		jtag_err_read(32'd5, jval);
		check32(jval, 32'h0000_0002, "w5_halt_pending");
		jtag_err_read(32'h434C_0002, jval);
		jtag_err_read(32'd2, jval);
		check32(jval, 32'h0001_0201, "clr_blocked_halt_pending");
		/* Release DDR stall -> SoC reset asserts */
		ddr_stall_all = 1'b0;
		cpu_arvalid = 1'b0;
		repeat (30) tick();
		jtag_err_read(32'd5, jval);
		check32(jval, 32'h0000_0003, "w5_held_soc_rst");

		/* While held: all 16 single-bit flips of 0x434C must NOT clear */
		for (k = 0; k < 16; k = k + 1) begin
			jtag_err_read(((32'h0000_434C ^ (32'd1 << k)) << 16) | 32'd2, jval);
			jtag_err_read(32'd2, jval);
			check32(jval, 32'h0001_0201, "clr_bad_magic_persist");
		end
		/* Non-zero arg[15:3] must NOT clear */
		jtag_err_read(32'h434C_000A, jval);
		jtag_err_read(32'd2, jval);
		check32(jval, 32'h0001_0201, "clr_nonzero_mid_persist");

		/* Clear magic on any word other than word 2 must NOT clear */
		for (k = 0; k < 8; k = k + 1) begin
			if (k != 2) begin
				jtag_err_read(32'h434C_0000 | k[31:0], jval);
				jtag_err_read(32'd2, jval);
				check32(jval, 32'h0001_0201, "clr_wrong_word_persist");
			end
		end

		/* ERR_STAT arriving while JTAG debug is busy must be dropped */
		jtag_scan40(8'h01, 32'h0000_0024, fl, jval); /* SET_ADDR */
		jtag_scan40(8'h03, 32'hBEEF_1234, fl, jval); /* WRITE32 */
		jtag_scan40(8'h00, 32'd0, fl, jval);
		while (fl[0]) jtag_scan40(8'h00, 32'd0, fl, jval);
		ddr_stall_all = 1'b1;
		jtag_scan40(8'h01, 32'h0000_0024, fl, jval); /* SET_ADDR */
		jtag_scan40(8'h04, 32'd0, fl, jval);         /* READ32 -> hangs in P_RD_ADDR */
		jtag_scan40(8'h09, 32'h434C_0002, fl, jval); /* ERR_STAT clear while busy -> MUST drop */
		if (!fl[0]) begin
			$display("FAIL [err_stat_busy_drop]: expected busy flag=1 during stalled READ32");
			errs = errs + 1;
		end
		ddr_stall_all = 1'b0;
		jtag_scan40(8'h05, 32'd0, fl, jval);
		while (fl[0]) jtag_scan40(8'h05, 32'd0, fl, jval);
		check32(jval, 32'hBEEF_1234, "err_stat_busy_drop_rdata");
		jtag_err_read(32'd2, jval);
		check32(jval, 32'h0001_0201, "err_stat_busy_drop_no_clr");

		/* Valid clear in soc_rst: returns pre-clear STAT, then Word 2 == 0 */
		jtag_err_read(32'h434C_0002, jval);
		check32(jval, 32'h0001_0201, "clr_ok_returns_pre");
		jtag_err_read(32'd2, jval);
		check32(jval, 32'h0000_0000, "clr_ok_zeroed");

		/* Existing JTAG WRITE32 / READ32 / UART_STAT still work (4-bit opcode check) */
		jtag_scan40(8'h01, 32'h0000_0020, fl, jval); /* SET_ADDR */
		jtag_scan40(8'h03, 32'hCAFE_BABE, fl, jval); /* WRITE32 */
		jtag_scan40(8'h00, 32'd0, fl, jval);
		while (fl[0]) jtag_scan40(8'h00, 32'd0, fl, jval);
		jtag_scan40(8'h01, 32'h0000_0020, fl, jval);
		jtag_scan40(8'h04, 32'd0, fl, jval);         /* READ32 */
		jtag_scan40(8'h00, 32'd0, fl, jval);
		while (fl[0]) jtag_scan40(8'h00, 32'd0, fl, jval);
		jtag_scan40(8'h05, 32'd0, fl, jval);
		jtag_scan40(8'h05, 32'd0, fl, jval);
		check32(jval, 32'hCAFE_BABE, "jtag_w32_r32_ok");

		uart_snoop_v = 1'b1; uart_snoop_b = 8'h41; tick();
		uart_snoop_v = 1'b0; tick();
		jtag_scan40(8'h08, 32'd0, fl, jval); /* UART_STAT */
		jtag_scan40(8'h05, 32'd0, fl, jval);
		while (fl[0]) jtag_scan40(8'h05, 32'd0, fl, jval);
		check32(jval, 32'd1, "jtag_uart_stat_ok");

		/* Release CPU again */
		jtag_set_ctrl(32'h0000_0008);
		repeat (10) tick();

		/* ================================================================= */
		/* Suite 3 (MMIO_FAULT all 18 bits + RESET_CTRL + M3 + PCIe)         */
		/* ================================================================= */
		/* Test M4, M5, M6, M7, M8 W+R faults and selective RESET_CTRL clear */
		for (k = 4; k <= 8; k = k + 1) begin
			/* Write fault */
			stall_wr = (9'd1 << k);
			cpu_mmio_write(mmio_base[k], 32'h1234_5678, resp);
			stall_wr = 9'd0;
			if (k == 7 || k == 8)
				check32({30'd0, resp}, 32'd0, "pcie_wr_to_okay");
			else
				check32({30'd0, resp}, 32'd2, "mmio_wr_to_slverr");
			cpu_mmio_read(36'h0_1001_0044, rval, resp);
			check32(rval, (32'd1 << k), "mmio_w_fault_bit");

			/* Read fault (first clear via its RESET_CTRL so demux doesn't short-circuit!) */
			if (k == 4) cpu_mmio_write(36'h0_1001_0014, 32'hD, resp); /* sdio_rst_n=0 */
			if (k == 5) cpu_mmio_write(36'h0_1001_0014, 32'hB, resp); /* eth_rst_n=0 */
			if (k == 6) cpu_mmio_write(36'h0_1001_0014, 32'hE, resp); /* gpu_rst_n=0 */
			if (k == 7 || k == 8) cpu_mmio_write(36'h0_1001_0014, 32'h7, resp); /* pcie_rst_n=0 */
			repeat (6) tick();
			cpu_mmio_write(36'h0_1001_0014, 32'hF, resp);
			repeat (10) tick();
			cpu_mmio_read(36'h0_1001_0044, rval, resp);
			check32(rval, 32'h0000_0000, "mmio_rst_clears_w_fault");

			stall_rd = (9'd1 << k);
			cpu_mmio_read(mmio_base[k], rval, resp);
			stall_rd = 9'd0;
			cpu_mmio_read(36'h0_1001_0044, rval, resp);
			check32(rval, (32'd1 << (16 + k)), "mmio_r_fault_bit");

			/* Wrong peripheral reset must NOT clear this bit */
			if (k == 4) cpu_mmio_write(36'h0_1001_0014, 32'hB, resp); /* reset eth, not sdio */
			else        cpu_mmio_write(36'h0_1001_0014, 32'hD, resp); /* reset sdio */
			repeat (6) tick();
			cpu_mmio_write(36'h0_1001_0014, 32'hF, resp);
			repeat (10) tick();
			cpu_mmio_read(36'h0_1001_0044, rval, resp);
			check32(rval, (32'd1 << (16 + k)), "mmio_other_rst_keeps_fault");

			/* Proper reset clears it */
			if (k == 4) cpu_mmio_write(36'h0_1001_0014, 32'hD, resp);
			if (k == 5) cpu_mmio_write(36'h0_1001_0014, 32'hB, resp);
			if (k == 6) cpu_mmio_write(36'h0_1001_0014, 32'hE, resp);
			if (k == 7 || k == 8) cpu_mmio_write(36'h0_1001_0014, 32'h7, resp);
			repeat (6) tick();
			cpu_mmio_write(36'h0_1001_0014, 32'hF, resp);
			repeat (10) tick();
			cpu_mmio_read(36'h0_1001_0044, rval, resp);
			check32(rval, 32'h0000_0000, "mmio_rst_clears_r_fault");
		end

		/* Test M0, M1, M2 W+R faults (persist across RESET_CTRL) */
		for (k = 0; k <= 2; k = k + 1) begin
			stall_wr = (9'd1 << k);
			cpu_mmio_write(mmio_base[k], 32'h1, resp);
			stall_wr = 9'd0;
			cpu_mmio_read(36'h0_1001_0044, rval, resp);
			check32(rval, (32'd1 << k), "m012_w_fault");
			/* Pulse all RESET_CTRL bits -> M0..M2 MUST persist */
			cpu_mmio_write(36'h0_1001_0014, 32'h0, resp);
			repeat (6) tick();
			cpu_mmio_write(36'h0_1001_0014, 32'hF, resp);
			repeat (10) tick();
			cpu_mmio_read(36'h0_1001_0044, rval, resp);
			check32(rval, (32'd1 << k), "m012_w_persist");
			/* Clear via JTAG halt->run so we can also test R fault on same slave */
			jtag_set_ctrl(32'h0000_0009); repeat (10) tick();
			jtag_set_ctrl(32'h0000_0008); repeat (10) tick();

			stall_rd = (9'd1 << k);
			cpu_mmio_read(mmio_base[k], rval, resp);
			stall_rd = 9'd0;
			cpu_mmio_read(36'h0_1001_0044, rval, resp);
			check32(rval, (32'd1 << (16 + k)), "m012_r_fault");
			jtag_set_ctrl(32'h0000_0009); repeat (10) tick();
			jtag_set_ctrl(32'h0000_0008); repeat (10) tick();
		end

		/* Test M3 (SysRegs) self-fault: CPU gets SLVERR, JTAG reads exact bit! */
		/* Also seed a DDR error first to verify hold->run preserves MEMERR and clears MMIO_FAULT */
		cpu_ddr_wr_stall(36'h0_8000_2400, 140, 128'h9999_AAAA_BBBB_CCCC, resp);
		stall_wr = (9'd1 << 3);
		cpu_mmio_write(36'h0_1001_0028, 32'h5A5A_5A5A, resp);
		stall_wr = 9'd0;
		check32({30'd0, resp}, 32'd2, "m3_w_fault_slverr");
		/* CPU read of SysRegs now returns SLVERR */
		cpu_mmio_read(36'h0_1001_0044, cpu_v, resp);
		check32({30'd0, resp}, 32'd2, "m3_cpu_locked_out");
		/* JTAG still reads exact MMIO_FAULT = bit 3! */
		jtag_err_read(32'd1, jval);
		check32(jval, 32'h0000_0008, "m3_jtag_reads_w_fault");

		/* Also test M3 read fault after halt->run */
		jtag_set_ctrl(32'h0000_0009); repeat (10) tick();
		/* Lifetime check: while held, MMIO_FAULT == 0, MEMERR_* still 1 */
		jtag_err_read(32'd1, jval); check32(jval, 32'h0000_0000, "hold_clears_mmio");
		jtag_err_read(32'd2, jval); check32(jval, 32'h0001_0201, "hold_keeps_memerr");
		jtag_set_ctrl(32'h0000_0008); repeat (10) tick();
		cpu_mmio_read(36'h0_1001_0048, rval, resp);
		check32(rval, 32'h0001_0201, "run_keeps_memerr");

		stall_rd = (9'd1 << 3);
		cpu_mmio_read(36'h0_1001_0000, cpu_v, resp);
		stall_rd = 9'd0;
		jtag_err_read(32'd1, jval);
		check32(jval, 32'h0008_0000, "m3_jtag_reads_r_fault");
		jtag_set_ctrl(32'h0000_0009); repeat (10) tick();
		jtag_set_ctrl(32'h0000_0008); repeat (10) tick();

		/* ================================================================= */
		/* Suite 4 (20,000-cycle unresumed W stall -> no B, no record)       */
		/* ================================================================= */
		cpu_awaddr = 36'h0_8000_4000; cpu_awlen = 8'd3; cpu_awsize = 3'b100; cpu_awcache = 4'b0011;
		cpu_awvalid = 1'b1;
		while (!cpu_awready) tick();
		tick();
		cpu_awvalid = 1'b0;
		cpu_wdata = 128'hF00D_F00D; cpu_wstrb = 16'hFFFF; cpu_wlast = 1'b0; cpu_wvalid = 1'b1;
		while (!cpu_wready) tick();
		tick();
		cpu_wvalid = 1'b0;
		/* Hold W stalled for 20,000 cycles: B must NEVER assert and COUNT must stay 1 */
		for (k = 0; k < 20000; k = k + 1) begin
			tick();
			if (cpu_bvalid) begin
				$display("FAIL [wdrain_20k_no_b]: premature B at cycle %0d", k);
				errs = errs + 1;
				k = 20000;
			end
		end
		jtag_err_read(32'd2, jval);
		check32(jval, 32'h0001_0201, "wdrain_20k_no_record");

		/* ================================================================= */
		/* Suite 5 (Single read burst with mixed error RESPs: first wins)    */
		/* ================================================================= */
		/* Reset bus & clear MEMERR via JTAG so Suite 5 starts cleanly */
		jtag_set_ctrl(32'h0000_0009); repeat (10) tick();
		jtag_err_read(32'h434C_0002, jval);
		jtag_set_ctrl(32'h0000_0008); repeat (10) tick();

		/* 5a. SLVERR on first MIG beat -> DECERR on last MIG beat: SLVERR wins */
		ddr_inj_rresp_mix  = 1'b1;
		ddr_inj_rresp      = 2'b10;
		ddr_inj_rresp_last = 2'b11;
		cpu_ddr_rd_burst4(36'h0_8000_5000, rb0, rb1, rb2, rb3);
		check32({30'd0, rb0}, 32'd2, "mix_rd_s2d_b0");
		check32({30'd0, rb3}, 32'd3, "mix_rd_s2d_b3");
		cpu_mmio_read(36'h0_1001_0048, rval, resp);
		check32(rval, 32'h0001_0211, "mix_rd_s2d_stat");
		cpu_mmio_read(36'h0_1001_004C, rval, resp);
		check32(rval, 32'h8000_5000, "mix_rd_s2d_lo");
		jtag_err_read(32'd2, jval);
		check32(jval, 32'h0001_0211, "mix_rd_s2d_jtag");

		/* Clear VALID+MORE via CPU W1C */
		cpu_mmio_write(36'h0_1001_0048, 32'h0000_0003, resp);

		/* 5b. DECERR on first MIG beat -> SLVERR on last MIG beat: DECERR wins */
		ddr_inj_rresp      = 2'b11;
		ddr_inj_rresp_last = 2'b10;
		cpu_ddr_rd_burst4(36'h0_8000_5040, rb0, rb1, rb2, rb3);
		check32({30'd0, rb0}, 32'd3, "mix_rd_d2s_b0");
		check32({30'd0, rb3}, 32'd2, "mix_rd_d2s_b3");
		cpu_mmio_read(36'h0_1001_0048, rval, resp);
		check32(rval, 32'h0002_0311, "mix_rd_d2s_stat");
		cpu_mmio_read(36'h0_1001_004C, rval, resp);
		check32(rval, 32'h8000_5040, "mix_rd_d2s_lo");
		jtag_err_read(32'd2, jval);
		check32(jval, 32'h0002_0311, "mix_rd_d2s_jtag");

		ddr_inj_rresp_mix  = 1'b0;
		ddr_inj_rresp      = 2'b00;
		ddr_inj_rresp_last = 2'b00;

		if (errs == 0)
			$display("PASS mp_err_intg_tb: all MMIO_FAULT 18b, W-drain 127/140/20k, JTAG ERR_STAT 1/15/30MHz, clear, lifetime, mixed-RRESP & existing-cmd checks passed");
		else
			$fatal(1, "FAIL mp_err_intg_tb: %0d errors", errs);
		$finish;
	end

	/* Simulation watchdog */
	initial begin
		#2_000_000;
		$fatal(1, "FAIL mp_err_intg_tb: WATCHDOG TIMEOUT at t=%0t", $time);
	end
endmodule

`default_nettype wire
