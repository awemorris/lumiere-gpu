/*
 * Moonphaser SoC v1 — HamGeek XCKU5P Top Level (xcku5p-ffvb676-2-i)
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Integrates:
 *   - Sukuna RV64G + Sv39 CPU (`sukuna_top`, RESET_PC = 0x0001_0000, internal CLINT + PLIC)
 *   - Lumiere GPU (`atg_top`, gpu-v003-ultrascale+, UMA HOST_LIMIT = 0xC000_0000, HDMI0 640x480@60, JTAG)
 *   - DDR4 MIG 1 GiB UMA (`moonphaser_mig` -> `atg_xcku5p_ddr4`, 0x8000_0000..0xBFFF_FFFF)
 *   - 4-bit SDIO / SDHC / SDXC Controller (`mp_sdio`, 0x1002_0000, Bank 84 LVCMOS33)
 *   - RTL8211EG 1000/100M GMII Ethernet MAC (`mp_eth_gmii`, 0x1004_0000, Bank 87 LVCMOS33)
 *   - Lightweight PCIe Gen3 x4 Root Port (`mp_pcie_rp_xcku5p`, CSR 0x1005_0000, ECAM 0x3000_0000,
 *     MMIO32 0x4000_0000..0x5FFF_FFFF, MMIO64 0x4_0000_0000..0x7_FFFF_FFFF, Inbound DMA -> DDR4 UMA)
 *   - NS16550A UART0 (`mp_uart16550`, 0x1000_0000, UART1 Bank 67 LVCMOS18)
 *   - SoC SysRegs (`mp_sysregs`, 0x1001_0000, LEDs / Fan PWM / DDR4 cal_done / SW reset)
 *   - 32 KiB BootROM (`mp_bootrom`, 0x0001_0000) + 32 KiB OCM SRAM (`mp_ocm`, 0x0002_0000)
 *   - 36-bit Interconnect + 256-bit 4-Master UMA Memory Crossbar (`mp_soc_xbar`, DECERR guards)
 *
 * Schematic note (HamGeek XCKU5P, XCKU5P原理图.pdf, 11/10/2025):
 *   All 24 I/O pins of Bank 87 are occupied by GMII (TXD[7:0], RXD[7:0], GTX_CLK, TXCLK,
 *   TXEN, TXER, RXCLK, RXDV, RXER, RSTB). RTL8211EG MDC/MDIO (U30 pins 53/54) have 10K
 *   pull-ups to +3.3V and are NOT routed to any FPGA pin; the PHY uses hardware straps
 *   (GMII mode, PHYAD=1, Auto-Neg enabled). Define ETH_MDIO_PINS only if fly-wired.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

`ifndef CFG_SU_NPHYS
`define CFG_SU_NPHYS 4
`endif
`ifndef CFG_SU_NWARPS
`define CFG_SU_NWARPS 2
`endif
`ifndef CFG_SU_GRP_W
`define CFG_SU_GRP_W 3
`endif
`ifndef CFG_SU_NREGS
`define CFG_SU_NREGS 32
`endif
`ifndef CFG_SU_LDS_KB
`define CFG_SU_LDS_KB 1
`endif

module moonphaser_xcku5p_top #(
	parameter NSU               = 1,
`ifdef CFG_CP_USE_RV32_CORE
	parameter HAS_CPU           = (`CFG_CP_USE_RV32_CORE != 0),
`else
	parameter HAS_CPU           = 1,
`endif
`ifdef CFG_HAS_BLT
	parameter HAS_BLT           = (`CFG_HAS_BLT != 0),
`else
	parameter HAS_BLT           = 0,
`endif
`ifdef CFG_MC_L2_CACHE_KB
	parameter HAS_L2            = (`CFG_MC_L2_CACHE_KB != 0 ? 1 : 0),
`else
	parameter HAS_L2            = 0,
`endif
	parameter BOOTROM_INIT      = "bootrom.hex",
	parameter ENABLE_PCIERP     = 1,
	parameter ENABLE_GPU        = 1,
	parameter ENABLE_ETH        = 1,
	parameter ENABLE_JTAG_DEBUG = 0,
	parameter integer CPU_DIVIDE = 6,
	parameter integer GPU_DIVIDE = 4,
	parameter integer PER_DIVIDE = 12,
	parameter CPU_IMEM_INIT     = "atg1-cp-kc705.imem.hex",
	parameter CPU_DMEM_INIT     = "atg1-cp-kc705.dmem.hex",
	parameter CPU_DMEM_INIT_B0  = "atg1-cp-kc705.dmem.b0.hex",
	parameter CPU_DMEM_INIT_B1  = "atg1-cp-kc705.dmem.b1.hex",
	parameter CPU_DMEM_INIT_B2  = "atg1-cp-kc705.dmem.b2.hex",
	parameter CPU_DMEM_INIT_B3  = "atg1-cp-kc705.dmem.b3.hex"
) (
	/* Clocks & Reset */
	input  wire        sys_clk,
	input  wire        cpu_reset,
	input  wire        ddr4_clk_p,
	input  wire        ddr4_clk_n,

	/* DDR4 SDRAM (2x MT40A256M16GE-075E, 32-bit, 1 GiB) */
	inout  wire [31:0] ddr4_dq,
	inout  wire [3:0]  ddr4_dqs_p,
	inout  wire [3:0]  ddr4_dqs_n,
	inout  wire [3:0]  ddr4_dm_n,
	output wire [16:0] ddr4_addr,
	output wire [1:0]  ddr4_ba,
	output wire [0:0]  ddr4_bg,
	output wire        ddr4_act_n,
	output wire        ddr4_reset_n,
	output wire [0:0]  ddr4_ck_p,
	output wire [0:0]  ddr4_ck_n,
	output wire [0:0]  ddr4_cke,
	output wire [0:0]  ddr4_cs_n,
	output wire [0:0]  ddr4_odt,

	/* Status LEDs & Cooling Fan PWM */
	output wire [7:0]  led,
	output wire        fan_pwm,

	/* UART0 (Board UART1 via CP2105, Bank 67 LVCMOS18) */
	output wire        uart_tx,
	input  wire        uart_rx,

	/* 4-bit SDIO MicroSD Slot (Bank 84 LVCMOS33) */
	output wire        sd_clk,
	inout  wire        sd_cmd,
	inout  wire [3:0]  sd_dat,

	/* Realtek RTL8211EG GMII Ethernet (Bank 87 LVCMOS33) */
	output wire        eth_gtx_clk,
	input  wire        eth_tx_clk,
	output wire        eth_tx_en,
	output wire        eth_tx_er,
	output wire [7:0]  eth_txd,
	input  wire        eth_rx_clk,
	input  wire        eth_rx_dv,
	input  wire        eth_rx_er,
	input  wire [7:0]  eth_rxd,
	output wire        eth_rst_n,
`ifdef ETH_MDIO_PINS
	output wire        eth_mdc,
	inout  wire        eth_mdio,
`endif

	/* HDMI0 Direct TMDS Output (Bank 65 DIFF_SSTL12 + Bank 84 LVCMOS33 OE) */
	output wire [2:0]  hdmi_tmds_p,
	output wire [2:0]  hdmi_tmds_n,
	output wire        hdmi_tmds_clk_p,
	output wire        hdmi_tmds_clk_n,
	output wire        hdmi_oe
`ifndef MP1_NO_PCIERP_PORTS
	,
	/* PCIe Gen3 x4 Root Port (GTY Quad X0Y15 / PCIE4 X0Y0) */
	input  wire        pcie_refclk_p,
	input  wire        pcie_refclk_n,
	input  wire        pcie_perst_n,
	output wire [3:0]  pcie_txp,
	output wire [3:0]  pcie_txn,
	input  wire [3:0]  pcie_rxp,
	input  wire [3:0]  pcie_rxn
`endif
);
	/* Elaboration check: CPU_DIVIDE must be >= 1 and evenly divide 1200 MHz VCO */
	generate
		if ((CPU_DIVIDE < 1) || ((1200 % CPU_DIVIDE) != 0)) begin : g_invalid_cpu_divide
			INVALID_CPU_DIVIDE_MUST_DIVIDE_1200_MHZ u_invalid_cpu_divide();
		end
	endgenerate

	/* Elaboration check: GPU_DIVIDE must be >= 1 and evenly divide 1200 MHz VCO */
	generate
		if ((GPU_DIVIDE < 1) || ((1200 % GPU_DIVIDE) != 0)) begin : g_invalid_gpu_divide
			INVALID_GPU_DIVIDE_MUST_DIVIDE_1200_MHZ u_invalid_gpu_divide();
		end
	endgenerate

	/* Elaboration check: PER_DIVIDE must be >= 1 and evenly divide 1200 MHz VCO */
	generate
		if ((PER_DIVIDE < 1) || ((1200 % PER_DIVIDE) != 0)) begin : g_invalid_per_divide
			INVALID_PER_DIVIDE_MUST_DIVIDE_1200_MHZ u_invalid_per_divide();
		end
	endgenerate

`ifdef MP1_NO_PCIERP_PORTS
	/* Elaboration check: MP1_NO_PCIERP_PORTS requires ENABLE_PCIERP == 0 */
	generate
		if (ENABLE_PCIERP != 0) begin : g_invalid_no_pcierp_ports
			INVALID_MP1_NO_PCIERP_PORTS_REQUIRES_ENABLE_PCIERP_0 u_invalid_no_pcierp_ports();
		end
	endgenerate
`endif

	localparam [31:0]  GPU_CLK_HZ    = 32'd1_200_000_000 / GPU_DIVIDE;
	localparam [31:0]  CPU_CLK_HZ    = 32'd1_200_000_000 / CPU_DIVIDE;
	localparam [31:0]  PERIPH_CLK_HZ = 32'd1_200_000_000 / PER_DIVIDE;
	localparam [31:0] HOST_LIMIT    = 32'hC000_0000; /* 1 GiB DDR4 UMA at 0x8000_0000..0xBFFF_FFFF */

	/* -------------------------------------------------------------------- */
	/* Clock & Reset Generation                                             */
	/* -------------------------------------------------------------------- */
	wire gpu_clk, gpu_rst_n;
	wire cpu_clk, cpu_rst_n;
	wire periph_clk, periph_rst_n;
	wire eth_gtx_clk_int, eth_gtx_rst_n;
	wire pclk, pclk_5x, prst_n;
	wire ref_ibuf, ref_clk, ref_rst_n;
	wire mmcm_locked;

	moonphaser_clk #(
		.SOC_VCO_MULT(24.000),
		.GPU_DIVIDE(GPU_DIVIDE * 1.0),
		.CPU_DIVIDE(CPU_DIVIDE),
		.PER_DIVIDE(PER_DIVIDE)
	) u_clk (
		.sys_clk      (sys_clk),
		.ddr4_clk_p   (ddr4_clk_p),
		.ddr4_clk_n   (ddr4_clk_n),
		.cpu_reset    (cpu_reset),
		.gpu_clk      (gpu_clk),
		.gpu_rst_n    (gpu_rst_n),
		.cpu_clk      (cpu_clk),
		.cpu_rst_n    (cpu_rst_n),
		.periph_clk   (periph_clk),
		.periph_rst_n (periph_rst_n),
		.eth_gtx_clk  (eth_gtx_clk_int),
		.eth_gtx_rst_n(eth_gtx_rst_n),
		.pclk         (pclk),
		.pclk_5x      (pclk_5x),
		.prst_n       (prst_n),
		.ref_ibuf     (ref_ibuf),
		.ref_clk      (ref_clk),
		.ref_rst_n    (ref_rst_n),
		.mmcm_locked  (mmcm_locked)
	);

	/* -------------------------------------------------------------------- */
	/* Interrupt & Control Wires                                            */
	/* -------------------------------------------------------------------- */
	wire gpu_irq_g, gpu_irq_p;
	wire sdio_irq, eth_irq, uart_irq;
	wire mem_ready_p, mem_ready_g;
	wire gpu_sw_rst_n, sdio_sw_rst_n, eth_sw_rst_n, pcie_sw_rst_n;
	wire gpu_sw_rst_g;
	wire gpu_rst_eff_p;
	wire pcie_lnk_up_p, pcie_irq_p, pcie_rst_eff_p;
	wire [7:0] pcie_msi_cpu_sync;
	wire [3:0] pcie_intx_cpu_sync;

	am_sync sync_gpu_irq    (.clk(periph_clk), .rst_n(periph_rst_n), .d(gpu_irq_g),     .q(gpu_irq_p));
	am_sync sync_gpu_rst    (.clk(gpu_clk),    .rst_n(gpu_rst_n),    .d(gpu_sw_rst_n),  .q(gpu_sw_rst_g));
	am_sync sync_gpu_rst_fb (.clk(periph_clk), .rst_n(periph_rst_n), .d(gpu_rst_eff_n), .q(gpu_rst_eff_p));

	/* Clean CPU+CDC+XBAR+DMA reset gate & UART RX inject (used when ENABLE_JTAG_DEBUG == 1) */
	wire        soc_rst_n_p;
	wire        cpu_rst_eff_n;
	wire        jtag_boot_ddr;
	wire        jtag_uart_rx_valid;
	wire [7:0]  jtag_uart_rx_byte;

	/* Register combinational peripheral IRQ ORs in periph_clk before crossing to cpu_clk */
	reg [2:0] periph_irq_q;
	always @(posedge periph_clk or negedge periph_rst_n) begin
		if (!periph_rst_n)
			periph_irq_q <= 3'd0;
		else
			periph_irq_q <= {uart_irq, eth_irq, sdio_irq};
	end

	/* Sync PLIC external interrupts into cpu_clk domain:
	 *   IRQ1     = Lumiere GPU, IRQ2 = SDIO, IRQ3 = Ethernet MAC, IRQ4 = UART0
	 *   IRQ8..15 = PCIe MSI 0..7
	 *   IRQ16..19= PCIe INTx INTA..INTD */
	wire [3:0] irq_cpu_sync;
	am_sync #(.W(4)) sync_plic_irq (
		.clk  (cpu_clk),
		.rst_n(cpu_rst_eff_n),
		.d    ({periph_irq_q, gpu_irq_p}),
		.q    (irq_cpu_sync)
	);
	wire [31:0] plic_ext_irq = {12'd0, pcie_intx_cpu_sync, pcie_msi_cpu_sync, 3'd0, irq_cpu_sync, 1'b0};

	/* -------------------------------------------------------------------- */
	/* Sukuna RV64G CPU (cpu_clk) + CDC -> periph_clk                       */
	/* -------------------------------------------------------------------- */
	wire        cpu_awvalid, cpu_awready, cpu_wvalid, cpu_wready, cpu_wlast;
	wire        cpu_bvalid, cpu_bready, cpu_arvalid, cpu_arready, cpu_rvalid, cpu_rready, cpu_rlast;
	wire [63:0] cpu_awaddr, cpu_araddr;
	wire [7:0]  cpu_awid, cpu_bid, cpu_arid, cpu_rid;
	wire [7:0]  cpu_awlen, cpu_arlen;
	wire [2:0]  cpu_awsize, cpu_arsize, cpu_awprot, cpu_arprot;
	wire [1:0]  cpu_awburst, cpu_arburst, cpu_bresp, cpu_rresp;
	wire        cpu_awlock, cpu_arlock;
	wire [3:0]  cpu_awcache, cpu_arcache, cpu_awqos, cpu_arqos;
	wire [127:0] cpu_wdata, cpu_rdata;
	wire [15:0]  cpu_wstrb;

	sukuna_top #(
		.NUM_SOURCES(32),
		.RESET_PC   (64'h0000_0000_0001_0000)
	) u_cpu (
		.clk_i        (cpu_clk),
		.rst_ni       (cpu_rst_eff_n),
		.enable_i     (1'b1),
		.ext_irq_i    (plic_ext_irq),
		.m_axi_awvalid(cpu_awvalid), .m_axi_awready(cpu_awready), .m_axi_awaddr (cpu_awaddr),
		.m_axi_awid   (cpu_awid),    .m_axi_awlen  (cpu_awlen),   .m_axi_awsize (cpu_awsize),
		.m_axi_awburst(cpu_awburst), .m_axi_awlock (cpu_awlock),  .m_axi_awcache(cpu_awcache),
		.m_axi_awprot (cpu_awprot),  .m_axi_awqos  (cpu_awqos),
		.m_axi_wvalid (cpu_wvalid),  .m_axi_wready (cpu_wready),  .m_axi_wdata  (cpu_wdata),
		.m_axi_wstrb  (cpu_wstrb),   .m_axi_wlast  (cpu_wlast),
		.m_axi_bvalid (cpu_bvalid),  .m_axi_bready (cpu_bready),  .m_axi_bid    (cpu_bid),
		.m_axi_bresp  (cpu_bresp),
		.m_axi_arvalid(cpu_arvalid), .m_axi_arready(cpu_arready), .m_axi_araddr (cpu_araddr),
		.m_axi_arid   (cpu_arid),    .m_axi_arlen  (cpu_arlen),   .m_axi_arsize (cpu_arsize),
		.m_axi_arburst(cpu_arburst), .m_axi_arlock (cpu_arlock),  .m_axi_arcache(cpu_arcache),
		.m_axi_arprot (cpu_arprot),  .m_axi_arqos  (cpu_arqos),
		.m_axi_rvalid (cpu_rvalid),  .m_axi_rready (cpu_rready),  .m_axi_rid    (cpu_rid),
		.m_axi_rdata  (cpu_rdata),   .m_axi_rresp  (cpu_rresp),   .m_axi_rlast  (cpu_rlast)
	);

	/* CDC: cpu_clk (128-bit) -> periph_clk (128-bit, 36-bit addr) */
	wire [7:0]   xcpu_awid, xcpu_bid, xcpu_arid, xcpu_rid;
	wire [35:0]  xcpu_awaddr, xcpu_araddr;
	wire [7:0]   xcpu_awlen, xcpu_arlen;
	wire [2:0]   xcpu_awsize, xcpu_arsize, xcpu_awprot, xcpu_arprot;
	wire [1:0]   xcpu_awburst, xcpu_arburst, xcpu_bresp, xcpu_rresp;
	wire [3:0]   xcpu_awcache, xcpu_arcache;
	wire         xcpu_awvalid, xcpu_awready, xcpu_wlast, xcpu_wvalid, xcpu_wready, xcpu_bvalid, xcpu_bready;
	wire         xcpu_arvalid, xcpu_arready, xcpu_rlast, xcpu_rvalid, xcpu_rready;
	wire [127:0] xcpu_wdata, xcpu_rdata;
	wire [15:0]  xcpu_wstrb;

	/* Map CPU addresses with [63:36] != 0 to an unmapped 36-bit DECERR region */
	wire [35:0]  cpu_awaddr_36 = (|cpu_awaddr[63:36]) ? {6'b11_1111, cpu_awaddr[29:0]} : cpu_awaddr[35:0];
	wire [35:0]  cpu_araddr_36 = (|cpu_araddr[63:36]) ? {6'b11_1111, cpu_araddr[29:0]} : cpu_araddr[35:0];

	am_axi4_cdc #(
		.A_W(36), .D_W(128), .ID_W(8), .DEPTH_LOG2(3), .USE_BRAM(0)
	) u_cpu_cdc (
		.s_clk(cpu_clk), .s_rst_n(cpu_rst_eff_n),
		.s_awid(cpu_awid), .s_awaddr(cpu_awaddr_36), .s_awlen(cpu_awlen),
		.s_awsize(cpu_awsize), .s_awburst(cpu_awburst), .s_awcache(cpu_awcache), .s_awprot(cpu_awprot),
		.s_awvalid(cpu_awvalid), .s_awready(cpu_awready),
		.s_wdata(cpu_wdata), .s_wstrb(cpu_wstrb), .s_wlast(cpu_wlast),
		.s_wvalid(cpu_wvalid), .s_wready(cpu_wready),
		.s_bid(cpu_bid), .s_bresp(cpu_bresp), .s_bvalid(cpu_bvalid), .s_bready(cpu_bready),
		.s_arid(cpu_arid), .s_araddr(cpu_araddr_36), .s_arlen(cpu_arlen),
		.s_arsize(cpu_arsize), .s_arburst(cpu_arburst), .s_arcache(cpu_arcache), .s_arprot(cpu_arprot),
		.s_arvalid(cpu_arvalid), .s_arready(cpu_arready),
		.s_rid(cpu_rid), .s_rdata(cpu_rdata), .s_rresp(cpu_rresp),
		.s_rlast(cpu_rlast), .s_rvalid(cpu_rvalid), .s_rready(cpu_rready),
		.m_clk(periph_clk), .m_rst_n(soc_rst_n_p),
		.m_awid(xcpu_awid), .m_awaddr(xcpu_awaddr), .m_awlen(xcpu_awlen),
		.m_awsize(xcpu_awsize), .m_awburst(xcpu_awburst), .m_awcache(xcpu_awcache), .m_awprot(xcpu_awprot),
		.m_awvalid(xcpu_awvalid), .m_awready(xcpu_awready),
		.m_wdata(xcpu_wdata), .m_wstrb(xcpu_wstrb), .m_wlast(xcpu_wlast),
		.m_wvalid(xcpu_wvalid), .m_wready(xcpu_wready),
		.m_bid(xcpu_bid), .m_bresp(xcpu_bresp), .m_bvalid(xcpu_bvalid), .m_bready(xcpu_bready),
		.m_arid(xcpu_arid), .m_araddr(xcpu_araddr), .m_arlen(xcpu_arlen),
		.m_arsize(xcpu_arsize), .m_arburst(xcpu_arburst), .m_arcache(xcpu_arcache), .m_arprot(xcpu_arprot),
		.m_arvalid(xcpu_arvalid), .m_arready(xcpu_arready),
		.m_rid(xcpu_rid), .m_rdata(xcpu_rdata), .m_rresp(xcpu_rresp),
		.m_rlast(xcpu_rlast), .m_rvalid(xcpu_rvalid), .m_rready(xcpu_rready)
	);

	/* -------------------------------------------------------------------- */
	/* Lumiere GPU (gpu_clk, UMA HOST_LIMIT = 0xC000_0000) + JTAG           */
	/* -------------------------------------------------------------------- */
	wire        gpu_rst_eff_n = gpu_rst_n && gpu_sw_rst_g;
	wire        gpu_win_en;
	wire [16:0] gs_awaddr, gs_araddr;
	wire [3:0]  gs_awid, gs_bid, gs_arid, gs_rid;
	wire [7:0]  gs_wstrb, gs_arlen;
	wire        gs_awvalid, gs_awready, gs_wlast, gs_wvalid, gs_wready, gs_bvalid, gs_bready;
	wire        gs_arvalid, gs_arready, gs_rlast, gs_rvalid, gs_rready;
	wire [63:0] gs_wdata, gs_rdata;
	wire [1:0]  gs_bresp, gs_rresp;

	wire        gm_awid, gm_bid, gm_arid, gm_rid;
	wire [63:0] gm_awaddr, gm_araddr;
	wire [7:0]  gm_awlen, gm_arlen;
	wire [2:0]  gm_awsize, gm_arsize, gm_awprot, gm_arprot;
	wire [1:0]  gm_awburst, gm_arburst, gm_bresp, gm_rresp;
	wire [3:0]  gm_awcache, gm_arcache;
	wire        gm_awvalid, gm_awready, gm_wlast, gm_wvalid, gm_wready, gm_bvalid, gm_bready;
	wire        gm_arvalid, gm_arready, gm_rlast, gm_rvalid, gm_rready;
	wire [511:0] gm_wdata, gm_rdata;
	wire [63:0]  gm_wstrb;

	wire        j_wr, j_rd, j_busy;
	wire [16:0] j_waddr, j_raddr;
	wire [31:0] j_wdata, j_rdata;
	wire [3:0]  j_wstrb;
	wire        xr_wr, xr_rd, x_req_ready, x_rsp_valid, x_rsp_write, x_rsp_error;
	wire [16:0] xr_waddr, xr_raddr;
	wire [31:0] xr_wdata;
	wire [3:0]  xr_wstrb;
	wire [511:0] x_rsp_rdata;
	wire [7:0]   x_rsp_tag;
	wire [29:0]  tmds;
	wire [23:0]  px;
	wire         px_de_unused, px_hs_unused, px_vs_unused;

	wire [16:0] pg_awaddr, pg_araddr;
	wire [3:0]  pg_awid, pg_bid, pg_arid, pg_rid;
	wire [7:0]  pg_wstrb, pg_arlen;
	wire        pg_awvalid, pg_awready, pg_wlast, pg_wvalid, pg_wready, pg_bvalid, pg_bready;
	wire        pg_arvalid, pg_arready, pg_rlast, pg_rvalid, pg_rready;
	wire [63:0] pg_wdata, pg_rdata;
	wire [1:0]  pg_bresp, pg_rresp;

	wire         xgpu_awid, xgpu_bid, xgpu_arid, xgpu_rid;
	wire [35:0]  xgpu_awaddr, xgpu_araddr;
	wire [7:0]   xgpu_awlen, xgpu_arlen;
	wire [2:0]   xgpu_awsize, xgpu_arsize, xgpu_awprot, xgpu_arprot;
	wire [1:0]   xgpu_awburst, xgpu_arburst, xgpu_bresp, xgpu_rresp;
	wire [3:0]   xgpu_awcache, xgpu_arcache;
	wire         xgpu_awvalid, xgpu_awready, xgpu_wlast, xgpu_wvalid, xgpu_wready, xgpu_bvalid, xgpu_bready;
	wire         xgpu_arvalid, xgpu_arready, xgpu_rlast, xgpu_rvalid, xgpu_rready;
	wire [511:0] xgpu_wdata, xgpu_rdata;
	wire [63:0]  xgpu_wstrb;

	generate
		if (ENABLE_GPU != 0) begin : g_gpu
	moonphaser_jtag u_jtag (
		.clk(gpu_clk), .rst_n(gpu_rst_eff_n),
		.j_wr(j_wr), .j_waddr(j_waddr), .j_wdata(j_wdata), .j_wstrb(j_wstrb),
		.j_rd(j_rd), .j_raddr(j_raddr), .j_rdata(j_rdata), .j_busy(j_busy)
	);

	atg_top #(
		.GCLK_HZ(GPU_CLK_HZ),
		.S_ID_W(4),
		.S_LEN_W(8),
		.LINE_BYTES(64),
		.LINE_SHIFT(6),
		.DATA_W(512),
		.LOCAL_BASE(32'h0000_0000),
		.LOCAL_BYTES(32'h0000_0000),
		.WINDOW_BYTES(32'h0000_0000),
		.HOST_LIMIT(HOST_LIMIT),
		.SUBSYSTEM_VENDOR(16'h10EE),
		.SUBSYSTEM_DEVICE(16'h0034),
		.HAS_CPU(HAS_CPU),
		.CPU_IMEM_INIT(CPU_IMEM_INIT),
		.CPU_DMEM_INIT(CPU_DMEM_INIT),
		.CPU_DMEM_INIT_B0(CPU_DMEM_INIT_B0),
		.CPU_DMEM_INIT_B1(CPU_DMEM_INIT_B1),
		.CPU_DMEM_INIT_B2(CPU_DMEM_INIT_B2),
		.CPU_DMEM_INIT_B3(CPU_DMEM_INIT_B3),
		.CPU_IMEM_WORDS(32768),
		.CPU_DMEM_WORDS(16384),
		.NSU(`ifdef CFG_NSU `CFG_NSU `else NSU `endif),
		.USE_NOC_FABRIC(`ifdef CFG_USE_NOC_FABRIC (`CFG_USE_NOC_FABRIC != 0) `else 0 `endif),
		.HAS_VF(`ifdef CFG_HAS_VF (`CFG_HAS_VF != 0) `else 1 `endif),
		.HAS_RX(`ifdef CFG_HAS_RX (`CFG_HAS_RX != 0) `else 1 `endif),
		.HAS_TU(`ifdef CFG_HAS_TU (`CFG_HAS_TU != 0) `else 1 `endif),
		.HAS_ROP(`ifdef CFG_HAS_ROP (`CFG_HAS_ROP != 0) `else 1 `endif),
		.HAS_BLT(HAS_BLT),
		.HAS_JTAG(1),
		.HAS_DISP(`ifdef CFG_HAS_DISP (`CFG_HAS_DISP != 0) `else 1 `endif),
		.NUM_DC(1),
		.VK13_PROFILE(`ifdef CFG_VK13_PROFILE (`CFG_VK13_PROFILE != 0) `else 0 `endif),
		.DC_HAS_I2C(0),
`ifdef CFG_DC_ENABLE_CURSOR
		.DC_HAS_CURSOR(`CFG_DC_ENABLE_CURSOR != 0),
`else
		.DC_HAS_CURSOR(0),
`endif
		.DC_FIFO_LOG2(11),
		.DC_PX_FMT(0),
		.DC_FIXED_VGA(1),
		.DC_VGA_PCLK_KHZ(32'd25000),
		.ROP_STENCIL(1),
		.RX_ENABLE_CPOLY(0),
		.HAS_TEX_MIPMAP(`ifdef CFG_TU_ENABLE_MIPMAP (`CFG_TU_ENABLE_MIPMAP != 0) `else 0 `endif),
		.TU_NEAREST_ONLY(1),
		.TU_ONE_TAP(1),
		.TU_L1_CACHE_KB(`ifdef CFG_TU_L1_CACHE_KB `CFG_TU_L1_CACHE_KB `else 2 `endif),
		.VF_CACHE_LINES(`ifdef CFG_VF_CACHE_LINES `CFG_VF_CACHE_LINES `else 2 `endif),
		.ENABLE_MIRROR_CLAMP_TO_EDGE(`ifdef CFG_ENABLE_MIRROR_CLAMP_TO_EDGE (`CFG_ENABLE_MIRROR_CLAMP_TO_EDGE != 0) `else 0 `endif),
		.SU_NPHYS(`CFG_SU_NPHYS),
		.SU_NWARPS(`CFG_SU_NWARPS),
		.SU_WARP_W($clog2(`CFG_SU_NWARPS)),
		.SU_GRP_W(`CFG_SU_GRP_W),
		.SU_NREGS(`CFG_SU_NREGS),
		.SU_SB_ENTRIES(4),
		.SU_SBE_W(2),
`ifdef CFG_ENABLE_FP16
		.SU_PACKED(1),
`else
		.SU_PACKED(0),
`endif
`ifdef CFG_ENABLE_SUBGROUP
		.SU_SUBGROUP(1),
`else
		.SU_SUBGROUP(0),
`endif
		.SU_FRAG_RESERVE(1),
		.SU_LDS_BYTES(`CFG_SU_LDS_KB * 1024),
		.SU_VARY_WORDS(64),
`ifdef CFG_MC_ENABLE_PROT
		.HAS_PROT(`CFG_MC_ENABLE_PROT),
`else
		.HAS_PROT(0),
`endif
		.PROT_SLOTS(31),
		.PROT_GRANTS(64),
		.PROT_GIDX_W(6),
		.PROT_PLB(16),
		.PROT_PLB_W(4),
		.HAS_L2(HAS_L2),
`ifdef CFG_MC_L2_WAYS
		.L2_WAYS(`CFG_MC_L2_WAYS),
`else
		.L2_WAYS(2),
`endif
`ifdef CFG_MC_L2_CACHE_KB
		.L2_SET_W(`CFG_MC_L2_CACHE_KB != 0 ? $clog2(((`CFG_MC_L2_CACHE_KB != 0 ? `CFG_MC_L2_CACHE_KB : 16) * 1024) / (64 * `ifdef CFG_MC_L2_WAYS `CFG_MC_L2_WAYS `else 2 `endif)) : 8)
`else
		.L2_SET_W(8)
`endif
	) u_gpu (
		.clk(gpu_clk), .rst_n(gpu_rst_eff_n), .irq(gpu_irq_g),
		.mem_ready(mem_ready_g), .win_en(gpu_win_en),
		.s_awaddr(gs_awaddr), .s_awid(gs_awid), .s_awvalid(gs_awvalid), .s_awready(gs_awready),
		.s_wdata(gs_wdata), .s_wstrb(gs_wstrb), .s_wlast(gs_wlast), .s_wvalid(gs_wvalid),
		.s_wready(gs_wready), .s_bid(gs_bid), .s_bresp(gs_bresp), .s_bvalid(gs_bvalid),
		.s_bready(gs_bready), .s_araddr(gs_araddr), .s_arid(gs_arid), .s_arlen(gs_arlen),
		.s_arvalid(gs_arvalid), .s_arready(gs_arready), .s_rdata(gs_rdata), .s_rid(gs_rid),
		.s_rresp(gs_rresp), .s_rlast(gs_rlast), .s_rvalid(gs_rvalid), .s_rready(gs_rready),
		.m_awid(gm_awid), .m_bid(gm_bid), .m_arid(gm_arid), .m_rid(gm_rid),
		.m_awaddr(gm_awaddr), .m_awlen(gm_awlen), .m_awsize(gm_awsize), .m_awburst(gm_awburst),
		.m_awcache(gm_awcache), .m_awprot(gm_awprot), .m_awvalid(gm_awvalid), .m_awready(gm_awready),
		.m_wdata(gm_wdata), .m_wstrb(gm_wstrb), .m_wlast(gm_wlast), .m_wvalid(gm_wvalid),
		.m_wready(gm_wready), .m_bresp(gm_bresp), .m_bvalid(gm_bvalid), .m_bready(gm_bready),
		.m_araddr(gm_araddr), .m_arlen(gm_arlen), .m_arsize(gm_arsize), .m_arburst(gm_arburst),
		.m_arcache(gm_arcache), .m_arprot(gm_arprot), .m_arvalid(gm_arvalid), .m_arready(gm_arready),
		.m_rdata(gm_rdata), .m_rresp(gm_rresp), .m_rlast(gm_rlast), .m_rvalid(gm_rvalid),
		.m_rready(gm_rready),
		.xr_wr(xr_wr), .xr_waddr(xr_waddr), .xr_wdata(xr_wdata), .xr_wstrb(xr_wstrb),
		.xr_rd(xr_rd), .xr_raddr(xr_raddr), .xr_rdata(32'd0),
		.x_req_valid(1'b0), .x_req_ready(x_req_ready), .x_req_write(1'b0),
		.x_req_line(26'd0), .x_req_be(64'd0), .x_req_wdata(512'd0), .x_req_tag(8'd0),
		.x_rsp_valid(x_rsp_valid), .x_rsp_write(x_rsp_write), .x_rsp_tag(x_rsp_tag),
		.x_rsp_rdata(x_rsp_rdata), .x_rsp_error(x_rsp_error), .x_vsync(1'b0),
		.j_wr(j_wr), .j_waddr(j_waddr), .j_wdata(j_wdata), .j_wstrb(j_wstrb),
		.j_rd(j_rd), .j_raddr(j_raddr), .j_rdata(j_rdata), .j_busy(j_busy),
		.pclk(pclk), .prst_n(prst_n), .pclk_sel(),
		.tmds(tmds), .px_rgb(px), .px_de(px_de_unused), .px_hs(px_hs_unused), .px_vs(px_vs_unused),
		.scl_t(), .scl_i(1'b1), .sda_t(), .sda_i(1'b1)
	);

	/* GPU BAR0 CDC: periph_clk -> gpu_clk (64-bit AXI4) */
	am_axi_cdc #(.A_W(17), .ID_W(4), .LEN_W(8), .D_W(64), .DEPTH_LOG2(2)) u_gpu_bar0_cdc (
		.s_clk(periph_clk), .s_rst_n(soc_rst_n_p),
		.s_awaddr(pg_awaddr), .s_awid(pg_awid), .s_awvalid(pg_awvalid), .s_awready(pg_awready),
		.s_wdata(pg_wdata), .s_wstrb(pg_wstrb), .s_wlast(pg_wlast), .s_wvalid(pg_wvalid),
		.s_wready(pg_wready), .s_bid(pg_bid), .s_bresp(pg_bresp), .s_bvalid(pg_bvalid),
		.s_bready(pg_bready), .s_araddr(pg_araddr), .s_arid(pg_arid), .s_arlen(pg_arlen),
		.s_arvalid(pg_arvalid), .s_arready(pg_arready), .s_rdata(pg_rdata), .s_rid(pg_rid),
		.s_rresp(pg_rresp), .s_rlast(pg_rlast), .s_rvalid(pg_rvalid), .s_rready(pg_rready),
		.m_clk(gpu_clk), .m_rst_n(gpu_rst_eff_n),
		.m_awaddr(gs_awaddr), .m_awid(gs_awid), .m_awvalid(gs_awvalid), .m_awready(gs_awready),
		.m_wdata(gs_wdata), .m_wstrb(gs_wstrb), .m_wlast(gs_wlast), .m_wvalid(gs_wvalid),
		.m_wready(gs_wready), .m_bid(gs_bid), .m_bresp(gs_bresp), .m_bvalid(gs_bvalid),
		.m_bready(gs_bready), .m_araddr(gs_araddr), .m_arid(gs_arid), .m_arlen(gs_arlen),
		.m_arvalid(gs_arvalid), .m_arready(gs_arready), .m_rdata(gs_rdata), .m_rid(gs_rid),
		.m_rresp(gs_rresp), .m_rlast(gs_rlast), .m_rvalid(gs_rvalid), .m_rready(gs_rready)
	);

	/* GPU Memory Master CDC: gpu_clk (512-bit) -> periph_clk (512-bit) */
	am_axi4_cdc #(
		.A_W(36), .D_W(512), .ID_W(1), .DEPTH_LOG2(3), .USE_BRAM(0)
	) u_gpu_mem_cdc (
		.s_clk(gpu_clk), .s_rst_n(gpu_rst_eff_n),
		.s_awid(gm_awid), .s_awaddr(gm_awaddr[35:0]), .s_awlen(gm_awlen),
		.s_awsize(gm_awsize), .s_awburst(gm_awburst), .s_awcache(gm_awcache), .s_awprot(gm_awprot),
		.s_awvalid(gm_awvalid), .s_awready(gm_awready),
		.s_wdata(gm_wdata), .s_wstrb(gm_wstrb), .s_wlast(gm_wlast),
		.s_wvalid(gm_wvalid), .s_wready(gm_wready),
		.s_bid(gm_bid), .s_bresp(gm_bresp), .s_bvalid(gm_bvalid), .s_bready(gm_bready),
		.s_arid(gm_arid), .s_araddr(gm_araddr[35:0]), .s_arlen(gm_arlen),
		.s_arsize(gm_arsize), .s_arburst(gm_arburst), .s_arcache(gm_arcache), .s_arprot(gm_arprot),
		.s_arvalid(gm_arvalid), .s_arready(gm_arready),
		.s_rid(gm_rid), .s_rdata(gm_rdata), .s_rresp(gm_rresp),
		.s_rlast(gm_rlast), .s_rvalid(gm_rvalid), .s_rready(gm_rready),
		.m_clk(periph_clk), .m_rst_n(soc_rst_n_p),
		.m_awid(xgpu_awid), .m_awaddr(xgpu_awaddr), .m_awlen(xgpu_awlen),
		.m_awsize(xgpu_awsize), .m_awburst(xgpu_awburst), .m_awcache(xgpu_awcache), .m_awprot(xgpu_awprot),
		.m_awvalid(xgpu_awvalid), .m_awready(xgpu_awready),
		.m_wdata(xgpu_wdata), .m_wstrb(xgpu_wstrb), .m_wlast(xgpu_wlast),
		.m_wvalid(xgpu_wvalid), .m_wready(xgpu_wready),
		.m_bid(xgpu_bid), .m_bresp(xgpu_bresp), .m_bvalid(xgpu_bvalid), .m_bready(xgpu_bready),
		.m_arid(xgpu_arid), .m_araddr(xgpu_araddr), .m_arlen(xgpu_arlen),
		.m_arsize(xgpu_arsize), .m_arburst(xgpu_arburst), .m_arcache(xgpu_arcache), .m_arprot(xgpu_arprot),
		.m_arvalid(xgpu_arvalid), .m_arready(xgpu_arready),
		.m_rid(xgpu_rid), .m_rdata(xgpu_rdata), .m_rresp(xgpu_rresp),
		.m_rlast(xgpu_rlast), .m_rvalid(xgpu_rvalid), .m_rready(xgpu_rready)
	);
		end else begin : g_no_gpu
			assign gpu_irq_g    = 1'b0;
			assign gpu_win_en   = 1'b0;
			assign tmds         = 30'd0;
			assign px           = 24'd0;
			assign px_de_unused = 1'b0;
			assign px_hs_unused = 1'b0;
			assign px_vs_unused = 1'b0;
			assign j_wr         = 1'b0;
			assign j_rd         = 1'b0;
			assign j_busy       = 1'b0;
			assign j_waddr      = 17'd0;
			assign j_raddr      = 17'd0;
			assign j_wdata      = 32'd0;
			assign j_rdata      = 32'd0;
			assign j_wstrb      = 4'd0;
			assign xr_wr        = 1'b0;
			assign xr_rd        = 1'b0;
			assign xr_waddr     = 17'd0;
			assign xr_raddr     = 17'd0;
			assign xr_wdata     = 32'd0;
			assign xr_wstrb     = 4'd0;
			assign x_req_ready  = 1'b0;
			assign x_rsp_valid  = 1'b0;
			assign x_rsp_write  = 1'b0;
			assign x_rsp_error  = 1'b0;
			assign x_rsp_rdata  = 512'd0;
			assign x_rsp_tag    = 8'd0;
			assign gm_awaddr    = 64'd0;
			assign gm_araddr    = 64'd0;
			assign pg_awready   = 1'b0;
			assign pg_wready    = 1'b0;
			assign pg_bid       = 4'd0;
			assign pg_bresp     = 2'b11;
			assign pg_bvalid    = 1'b0;
			assign pg_arready   = 1'b0;
			assign pg_rid       = 4'd0;
			assign pg_rdata     = 64'd0;
			assign pg_rresp     = 2'b11;
			assign pg_rlast     = 1'b0;
			assign pg_rvalid    = 1'b0;
			assign xgpu_awid    = 1'b0;
			assign xgpu_awaddr  = 36'd0;
			assign xgpu_awlen   = 8'd0;
			assign xgpu_awsize  = 3'd6;
			assign xgpu_awburst = 2'b01;
			assign xgpu_awcache = 4'd0;
			assign xgpu_awprot  = 3'd0;
			assign xgpu_awvalid = 1'b0;
			assign xgpu_wdata   = 512'd0;
			assign xgpu_wstrb   = 64'd0;
			assign xgpu_wlast   = 1'b0;
			assign xgpu_wvalid  = 1'b0;
			assign xgpu_bready  = 1'b0;
			assign xgpu_arid    = 1'b0;
			assign xgpu_araddr  = 36'd0;
			assign xgpu_arlen   = 8'd0;
			assign xgpu_arsize  = 3'd6;
			assign xgpu_arburst = 2'b01;
			assign xgpu_arcache = 4'd0;
			assign xgpu_arprot  = 3'd0;
			assign xgpu_arvalid = 1'b0;
			assign xgpu_rready  = 1'b0;
		end
	endgenerate

	/* -------------------------------------------------------------------- */
	/* Unified 36-bit Interconnect & 256-bit DDR4 Memory Crossbar           */
	/* -------------------------------------------------------------------- */
	/* Ethernet DMA master wires */
	wire [3:0]  eth_m_awid, eth_m_bid, eth_m_arid, eth_m_rid;
	wire [35:0] eth_m_awaddr, eth_m_araddr;
	wire [7:0]  eth_m_awlen, eth_m_arlen;
	wire [2:0]  eth_m_awsize, eth_m_arsize, eth_m_awprot, eth_m_arprot;
	wire [1:0]  eth_m_awburst, eth_m_arburst, eth_m_bresp, eth_m_rresp;
	wire [3:0]  eth_m_awcache, eth_m_arcache;
	wire        eth_m_awvalid, eth_m_awready, eth_m_wlast, eth_m_wvalid, eth_m_wready, eth_m_bvalid, eth_m_bready;
	wire        eth_m_arvalid, eth_m_arready, eth_m_rlast, eth_m_rvalid, eth_m_rready;
	wire [63:0] eth_m_wdata, eth_m_rdata;
	wire [7:0]  eth_m_wstrb;

	/* DDR4 256-bit master wires */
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

	/* MMIO slave wires M0..M5, M7 (PCIe CSR), M8 (PCIe ECAM) */
	wire [14:0] m0_awaddr, m0_araddr, m1_awaddr, m1_araddr;
	wire [11:0] m2_awaddr, m2_araddr;
	wire [15:0] m3_awaddr, m3_araddr, m4_awaddr, m4_araddr, m5_awaddr, m5_araddr, m7_awaddr, m7_araddr;
	wire [27:0] m8_awaddr, m8_araddr;
	wire [2:0]  m0_awprot, m0_arprot, m1_awprot, m1_arprot, m2_awprot, m2_arprot;
	wire [2:0]  m3_awprot, m3_arprot, m4_awprot, m4_arprot, m5_awprot, m5_arprot;
	wire [2:0]  m7_awprot, m7_arprot, m8_awprot, m8_arprot;
	wire        m0_awvalid, m0_awready, m0_wvalid, m0_wready, m0_bvalid, m0_bready, m0_arvalid, m0_arready, m0_rvalid, m0_rready;
	wire        m1_awvalid, m1_awready, m1_wvalid, m1_wready, m1_bvalid, m1_bready, m1_arvalid, m1_arready, m1_rvalid, m1_rready;
	wire        m2_awvalid, m2_awready, m2_wvalid, m2_wready, m2_bvalid, m2_bready, m2_arvalid, m2_arready, m2_rvalid, m2_rready;
	wire        m3_awvalid, m3_awready, m3_wvalid, m3_wready, m3_bvalid, m3_bready, m3_arvalid, m3_arready, m3_rvalid, m3_rready;
	wire        m4_awvalid, m4_awready, m4_wvalid, m4_wready, m4_bvalid, m4_bready, m4_arvalid, m4_arready, m4_rvalid, m4_rready;
	wire        m5_awvalid, m5_awready, m5_wvalid, m5_wready, m5_bvalid, m5_bready, m5_arvalid, m5_arready, m5_rvalid, m5_rready;
	wire        m7_awvalid, m7_awready, m7_wvalid, m7_wready, m7_bvalid, m7_bready, m7_arvalid, m7_arready, m7_rvalid, m7_rready;
	wire        m8_awvalid, m8_awready, m8_wvalid, m8_wready, m8_bvalid, m8_bready, m8_arvalid, m8_arready, m8_rvalid, m8_rready;
	wire [31:0] m0_wdata, m0_rdata, m1_wdata, m1_rdata, m2_wdata, m2_rdata;
	wire [31:0] m3_wdata, m3_rdata, m4_wdata, m4_rdata, m5_wdata, m5_rdata;
	wire [31:0] m7_wdata, m7_rdata, m8_wdata, m8_rdata;
	wire [3:0]  m0_wstrb, m1_wstrb, m2_wstrb, m3_wstrb, m4_wstrb, m5_wstrb, m7_wstrb, m8_wstrb;
	wire [1:0]  m0_bresp, m0_rresp, m1_bresp, m1_rresp, m2_bresp, m2_rresp;
	wire [1:0]  m3_bresp, m3_rresp, m4_bresp, m4_rresp, m5_bresp, m5_rresp;
	wire [1:0]  m7_bresp, m7_rresp, m8_bresp, m8_rresp;

	/* PCIe Outbound MMIO (periph_clk 128-bit AXI4) & Inbound DMA (periph_clk 128-bit AXI4) */
	wire [7:0]   xpm_awid, xpm_bid, xpm_arid, xpm_rid;
	wire [35:0]  xpm_awaddr, xpm_araddr;
	wire [7:0]   xpm_awlen, xpm_arlen;
	wire [2:0]   xpm_awsize, xpm_arsize, xpm_awprot, xpm_arprot;
	wire [1:0]   xpm_awburst, xpm_arburst, xpm_bresp, xpm_rresp;
	wire [3:0]   xpm_awcache, xpm_arcache;
	wire         xpm_awvalid, xpm_awready, xpm_wlast, xpm_wvalid, xpm_wready, xpm_bvalid, xpm_bready;
	wire         xpm_arvalid, xpm_arready, xpm_rlast, xpm_rvalid, xpm_rready;
	wire [127:0] xpm_wdata, xpm_rdata;
	wire [15:0]  xpm_wstrb;

	wire [3:0]   xpd_awid, xpd_bid, xpd_arid, xpd_rid;
	wire [35:0]  xpd_awaddr, xpd_araddr;
	wire [7:0]   xpd_awlen, xpd_arlen;
	wire [2:0]   xpd_awsize, xpd_arsize, xpd_awprot, xpd_arprot;
	wire [1:0]   xpd_awburst, xpd_arburst, xpd_bresp, xpd_rresp;
	wire [3:0]   xpd_awcache, xpd_arcache;
	wire         xpd_awvalid, xpd_awready, xpd_wlast, xpd_wvalid, xpd_wready, xpd_bvalid, xpd_bready;
	wire         xpd_arvalid, xpd_arready, xpd_rlast, xpd_rvalid, xpd_rready;
	wire [127:0] xpd_wdata, xpd_rdata;
	wire [15:0]  xpd_wstrb;

	wire [8:0]  xbar_mmio_w_fault;
	wire [8:0]  xbar_mmio_r_fault;
	wire        xbar_w_drain_cap;
	wire [31:0] sys_caps;
	wire [31:0] sys_mmio_fault;
	wire [31:0] memerr_stat;
	wire [31:0] memerr_addr_lo;
	wire [31:0] memerr_addr_hi;
	wire        memerr_cpu_clr_valid;
	wire        memerr_cpu_clr_more;
	wire        jtag_memerr_clr;

	/* Passive CPU DDR error recorder (periph_clk, post-u_cpu_cdc) */
	mp_ddr_err_rec u_ddr_err_rec (
		.clk             (periph_clk),
		.rst_n           (periph_rst_n),
		.bus_rst_n       (soc_rst_n_p),
		.awaddr_i        (xcpu_awaddr),
		.awcache_i       (xcpu_awcache),
		.awvalid_i       (xcpu_awvalid),
		.awready_i       (xcpu_awready),
		.bresp_i         (xcpu_bresp),
		.bvalid_i        (xcpu_bvalid),
		.bready_i        (xcpu_bready),
		.araddr_i        (xcpu_araddr),
		.arcache_i       (xcpu_arcache),
		.arvalid_i       (xcpu_arvalid),
		.arready_i       (xcpu_arready),
		.rresp_i         (xcpu_rresp),
		.rlast_i         (xcpu_rlast),
		.rvalid_i        (xcpu_rvalid),
		.rready_i        (xcpu_rready),
		.cpu_clr_valid_i (memerr_cpu_clr_valid),
		.cpu_clr_more_i  (memerr_cpu_clr_more),
		.jtag_clr_i      (jtag_memerr_clr),
		.memerr_stat_o   (memerr_stat),
		.memerr_addr_lo_o(memerr_addr_lo),
		.memerr_addr_hi_o(memerr_addr_hi)
	);

	mp_soc_xbar #(
		.A_W             (36),
		.HAS_SLAVE_RST_IN(1),
		.ENABLE_PCIERP   (ENABLE_PCIERP)
	) u_xbar (
		.clk          (periph_clk),   .rst_n        (soc_rst_n_p),
		.gpu_in_rst_i ((ENABLE_GPU == 0) || !gpu_sw_rst_n || !gpu_rst_eff_p),
		.sdio_in_rst_i(!sdio_sw_rst_n),
		.eth_in_rst_i ((ENABLE_ETH == 0) || !eth_sw_rst_n),
		.pcie_in_rst_i(!pcie_sw_rst_n || !pcie_rst_eff_p),
		.s_cpu_awid   (xcpu_awid),    .s_cpu_awaddr (xcpu_awaddr),  .s_cpu_awlen  (xcpu_awlen),
		.s_cpu_awsize (xcpu_awsize),  .s_cpu_awburst(xcpu_awburst), .s_cpu_awcache(xcpu_awcache),
		.s_cpu_awprot (xcpu_awprot),  .s_cpu_awvalid(xcpu_awvalid), .s_cpu_awready(xcpu_awready),
		.s_cpu_wdata  (xcpu_wdata),   .s_cpu_wstrb  (xcpu_wstrb),   .s_cpu_wlast  (xcpu_wlast),
		.s_cpu_wvalid (xcpu_wvalid),  .s_cpu_wready (xcpu_wready),  .s_cpu_bid    (xcpu_bid),
		.s_cpu_bresp  (xcpu_bresp),   .s_cpu_bvalid (xcpu_bvalid),  .s_cpu_bready (xcpu_bready),
		.s_cpu_arid   (xcpu_arid),    .s_cpu_araddr (xcpu_araddr),  .s_cpu_arlen  (xcpu_arlen),
		.s_cpu_arsize (xcpu_arsize),  .s_cpu_arburst(xcpu_arburst), .s_cpu_arcache(xcpu_arcache),
		.s_cpu_arprot (xcpu_arprot),  .s_cpu_arvalid(xcpu_arvalid), .s_cpu_arready(xcpu_arready),
		.s_cpu_rid    (xcpu_rid),     .s_cpu_rdata  (xcpu_rdata),   .s_cpu_rresp  (xcpu_rresp),
		.s_cpu_rlast  (xcpu_rlast),   .s_cpu_rvalid (xcpu_rvalid),  .s_cpu_rready (xcpu_rready),
		.s_gpu_awid   (xgpu_awid),    .s_gpu_awaddr (xgpu_awaddr),  .s_gpu_awlen  (xgpu_awlen),
		.s_gpu_awsize (xgpu_awsize),  .s_gpu_awburst(xgpu_awburst), .s_gpu_awcache(xgpu_awcache),
		.s_gpu_awprot (xgpu_awprot),  .s_gpu_awvalid(xgpu_awvalid), .s_gpu_awready(xgpu_awready),
		.s_gpu_wdata  (xgpu_wdata),   .s_gpu_wstrb  (xgpu_wstrb),   .s_gpu_wlast  (xgpu_wlast),
		.s_gpu_wvalid (xgpu_wvalid),  .s_gpu_wready (xgpu_wready),  .s_gpu_bid    (xgpu_bid),
		.s_gpu_bresp  (xgpu_bresp),   .s_gpu_bvalid (xgpu_bvalid),  .s_gpu_bready (xgpu_bready),
		.s_gpu_arid   (xgpu_arid),    .s_gpu_araddr (xgpu_araddr),  .s_gpu_arlen  (xgpu_arlen),
		.s_gpu_arsize (xgpu_arsize),  .s_gpu_arburst(xgpu_arburst), .s_gpu_arcache(xgpu_arcache),
		.s_gpu_arprot (xgpu_arprot),  .s_gpu_arvalid(xgpu_arvalid), .s_gpu_arready(xgpu_arready),
		.s_gpu_rid    (xgpu_rid),     .s_gpu_rdata  (xgpu_rdata),   .s_gpu_rresp  (xgpu_rresp),
		.s_gpu_rlast  (xgpu_rlast),   .s_gpu_rvalid (xgpu_rvalid),  .s_gpu_rready (xgpu_rready),
		.s_eth_awid   (eth_m_awid),   .s_eth_awaddr (eth_m_awaddr), .s_eth_awlen  (eth_m_awlen),
		.s_eth_awsize (eth_m_awsize), .s_eth_awburst(eth_m_awburst),.s_eth_awcache(eth_m_awcache),
		.s_eth_awprot (eth_m_awprot), .s_eth_awvalid(eth_m_awvalid),.s_eth_awready(eth_m_awready),
		.s_eth_wdata  (eth_m_wdata),  .s_eth_wstrb  (eth_m_wstrb),  .s_eth_wlast  (eth_m_wlast),
		.s_eth_wvalid (eth_m_wvalid), .s_eth_wready (eth_m_wready), .s_eth_bid    (eth_m_bid),
		.s_eth_bresp  (eth_m_bresp),  .s_eth_bvalid (eth_m_bvalid), .s_eth_bready (eth_m_bready),
		.s_eth_arid   (eth_m_arid),   .s_eth_araddr (eth_m_araddr), .s_eth_arlen  (eth_m_arlen),
		.s_eth_arsize (eth_m_arsize), .s_eth_arburst(eth_m_arburst),.s_eth_arcache(eth_m_arcache),
		.s_eth_arprot (eth_m_arprot), .s_eth_arvalid(eth_m_arvalid),.s_eth_arready(eth_m_arready),
		.s_eth_rid    (eth_m_rid),    .s_eth_rdata  (eth_m_rdata),  .s_eth_rresp  (eth_m_rresp),
		.s_eth_rlast  (eth_m_rlast),  .s_eth_rvalid (eth_m_rvalid), .s_eth_rready (eth_m_rready),
		.s_pcie_awid  (xpd_awid),     .s_pcie_awaddr(xpd_awaddr),   .s_pcie_awlen (xpd_awlen),
		.s_pcie_awsize(xpd_awsize),   .s_pcie_awburst(xpd_awburst), .s_pcie_awcache(xpd_awcache),
		.s_pcie_awprot(xpd_awprot),   .s_pcie_awvalid(xpd_awvalid), .s_pcie_awready(xpd_awready),
		.s_pcie_wdata (xpd_wdata),    .s_pcie_wstrb (xpd_wstrb),    .s_pcie_wlast (xpd_wlast),
		.s_pcie_wvalid(xpd_wvalid),   .s_pcie_wready(xpd_wready),   .s_pcie_bid   (xpd_bid),
		.s_pcie_bresp (xpd_bresp),    .s_pcie_bvalid(xpd_bvalid),   .s_pcie_bready(xpd_bready),
		.s_pcie_arid  (xpd_arid),     .s_pcie_araddr(xpd_araddr),   .s_pcie_arlen (xpd_arlen),
		.s_pcie_arsize(xpd_arsize),   .s_pcie_arburst(xpd_arburst), .s_pcie_arcache(xpd_arcache),
		.s_pcie_arprot(xpd_arprot),   .s_pcie_arvalid(xpd_arvalid), .s_pcie_arready(xpd_arready),
		.s_pcie_rid   (xpd_rid),      .s_pcie_rdata (xpd_rdata),    .s_pcie_rresp (xpd_rresp),
		.s_pcie_rlast (xpd_rlast),    .s_pcie_rvalid(xpd_rvalid),   .s_pcie_rready(xpd_rready),
		.m_ddr_awid   (ddr_awid),     .m_ddr_awaddr (ddr_awaddr),   .m_ddr_awlen  (ddr_awlen),
		.m_ddr_awsize (ddr_awsize),   .m_ddr_awburst(ddr_awburst),  .m_ddr_awcache(ddr_awcache),
		.m_ddr_awprot (ddr_awprot),   .m_ddr_awvalid(ddr_awvalid),  .m_ddr_awready(ddr_awready),
		.m_ddr_wdata  (ddr_wdata),    .m_ddr_wstrb  (ddr_wstrb),    .m_ddr_wlast  (ddr_wlast),
		.m_ddr_wvalid (ddr_wvalid),   .m_ddr_wready (ddr_wready),   .m_ddr_bid    (ddr_bid),
		.m_ddr_bresp  (ddr_bresp),    .m_ddr_bvalid (ddr_bvalid),   .m_ddr_bready (ddr_bready),
		.m_ddr_arid   (ddr_arid),     .m_ddr_araddr (ddr_araddr),   .m_ddr_arlen  (ddr_arlen),
		.m_ddr_arsize (ddr_arsize),   .m_ddr_arburst(ddr_arburst),  .m_ddr_arcache(ddr_arcache),
		.m_ddr_arprot (ddr_arprot),   .m_ddr_arvalid(ddr_arvalid),  .m_ddr_arready(ddr_arready),
		.m_ddr_rid    (ddr_rid),      .m_ddr_rdata  (ddr_rdata),    .m_ddr_rresp  (ddr_rresp),
		.m_ddr_rlast  (ddr_rlast),    .m_ddr_rvalid (ddr_rvalid),   .m_ddr_rready (ddr_rready),
		.m0_awaddr(m0_awaddr), .m0_awprot(m0_awprot), .m0_awvalid(m0_awvalid), .m0_awready(m0_awready),
		.m0_wdata (m0_wdata),  .m0_wstrb (m0_wstrb),  .m0_wvalid (m0_wvalid),  .m0_wready (m0_wready),
		.m0_bresp (m0_bresp),  .m0_bvalid(m0_bvalid), .m0_bready (m0_bready),
		.m0_araddr(m0_araddr), .m0_arprot(m0_arprot), .m0_arvalid(m0_arvalid), .m0_arready(m0_arready),
		.m0_rdata (m0_rdata),  .m0_rresp (m0_rresp),  .m0_rvalid (m0_rvalid),  .m0_rready (m0_rready),
		.m1_awaddr(m1_awaddr), .m1_awprot(m1_awprot), .m1_awvalid(m1_awvalid), .m1_awready(m1_awready),
		.m1_wdata (m1_wdata),  .m1_wstrb (m1_wstrb),  .m1_wvalid (m1_wvalid),  .m1_wready (m1_wready),
		.m1_bresp (m1_bresp),  .m1_bvalid(m1_bvalid), .m1_bready (m1_bready),
		.m1_araddr(m1_araddr), .m1_arprot(m1_arprot), .m1_arvalid(m1_arvalid), .m1_arready(m1_arready),
		.m1_rdata (m1_rdata),  .m1_rresp (m1_rresp),  .m1_rvalid (m1_rvalid),  .m1_rready (m1_rready),
		.m2_awaddr(m2_awaddr), .m2_awprot(m2_awprot), .m2_awvalid(m2_awvalid), .m2_awready(m2_awready),
		.m2_wdata (m2_wdata),  .m2_wstrb (m2_wstrb),  .m2_wvalid (m2_wvalid),  .m2_wready (m2_wready),
		.m2_bresp (m2_bresp),  .m2_bvalid(m2_bvalid), .m2_bready (m2_bready),
		.m2_araddr(m2_araddr), .m2_arprot(m2_arprot), .m2_arvalid(m2_arvalid), .m2_arready(m2_arready),
		.m2_rdata (m2_rdata),  .m2_rresp (m2_rresp),  .m2_rvalid (m2_rvalid),  .m2_rready (m2_rready),
		.m3_awaddr(m3_awaddr), .m3_awprot(m3_awprot), .m3_awvalid(m3_awvalid), .m3_awready(m3_awready),
		.m3_wdata (m3_wdata),  .m3_wstrb (m3_wstrb),  .m3_wvalid (m3_wvalid),  .m3_wready (m3_wready),
		.m3_bresp (m3_bresp),  .m3_bvalid(m3_bvalid), .m3_bready (m3_bready),
		.m3_araddr(m3_araddr), .m3_arprot(m3_arprot), .m3_arvalid(m3_arvalid), .m3_arready(m3_arready),
		.m3_rdata (m3_rdata),  .m3_rresp (m3_rresp),  .m3_rvalid (m3_rvalid),  .m3_rready (m3_rready),
		.m4_awaddr(m4_awaddr), .m4_awprot(m4_awprot), .m4_awvalid(m4_awvalid), .m4_awready(m4_awready),
		.m4_wdata (m4_wdata),  .m4_wstrb (m4_wstrb),  .m4_wvalid (m4_wvalid),  .m4_wready (m4_wready),
		.m4_bresp (m4_bresp),  .m4_bvalid(m4_bvalid), .m4_bready (m4_bready),
		.m4_araddr(m4_araddr), .m4_arprot(m4_arprot), .m4_arvalid(m4_arvalid), .m4_arready(m4_arready),
		.m4_rdata (m4_rdata),  .m4_rresp (m4_rresp),  .m4_rvalid (m4_rvalid),  .m4_rready (m4_rready),
		.m5_awaddr(m5_awaddr), .m5_awprot(m5_awprot), .m5_awvalid(m5_awvalid), .m5_awready(m5_awready),
		.m5_wdata (m5_wdata),  .m5_wstrb (m5_wstrb),  .m5_wvalid (m5_wvalid),  .m5_wready (m5_wready),
		.m5_bresp (m5_bresp),  .m5_bvalid(m5_bvalid), .m5_bready (m5_bready),
		.m5_araddr(m5_araddr), .m5_arprot(m5_arprot), .m5_arvalid(m5_arvalid), .m5_arready(m5_arready),
		.m5_rdata (m5_rdata),  .m5_rresp (m5_rresp),  .m5_rvalid (m5_rvalid),  .m5_rready (m5_rready),
		.m_gpu_awaddr(pg_awaddr), .m_gpu_awid(pg_awid), .m_gpu_awvalid(pg_awvalid), .m_gpu_awready(pg_awready),
		.m_gpu_wdata (pg_wdata),  .m_gpu_wstrb(pg_wstrb), .m_gpu_wlast(pg_wlast), .m_gpu_wvalid(pg_wvalid),
		.m_gpu_wready(pg_wready), .m_gpu_bid(pg_bid), .m_gpu_bresp(pg_bresp), .m_gpu_bvalid(pg_bvalid),
		.m_gpu_bready(pg_bready), .m_gpu_araddr(pg_araddr), .m_gpu_arid(pg_arid), .m_gpu_arlen(pg_arlen),
		.m_gpu_arvalid(pg_arvalid), .m_gpu_arready(pg_arready), .m_gpu_rdata(pg_rdata), .m_gpu_rid(pg_rid),
		.m_gpu_rresp(pg_rresp), .m_gpu_rlast(pg_rlast), .m_gpu_rvalid(pg_rvalid), .m_gpu_rready(pg_rready),
		.m7_awaddr(m7_awaddr), .m7_awprot(m7_awprot), .m7_awvalid(m7_awvalid), .m7_awready(m7_awready),
		.m7_wdata (m7_wdata),  .m7_wstrb (m7_wstrb),  .m7_wvalid (m7_wvalid),  .m7_wready (m7_wready),
		.m7_bresp (m7_bresp),  .m7_bvalid(m7_bvalid), .m7_bready (m7_bready),
		.m7_araddr(m7_araddr), .m7_arprot(m7_arprot), .m7_arvalid(m7_arvalid), .m7_arready(m7_arready),
		.m7_rdata (m7_rdata),  .m7_rresp (m7_rresp),  .m7_rvalid (m7_rvalid),  .m7_rready (m7_rready),
		.m8_awaddr(m8_awaddr), .m8_awprot(m8_awprot), .m8_awvalid(m8_awvalid), .m8_awready(m8_awready),
		.m8_wdata (m8_wdata),  .m8_wstrb (m8_wstrb),  .m8_wvalid (m8_wvalid),  .m8_wready (m8_wready),
		.m8_bresp (m8_bresp),  .m8_bvalid(m8_bvalid), .m8_bready (m8_bready),
		.m8_araddr(m8_araddr), .m8_arprot(m8_arprot), .m8_arvalid(m8_arvalid), .m8_arready(m8_arready),
		.m8_rdata (m8_rdata),  .m8_rresp (m8_rresp),  .m8_rvalid (m8_rvalid),  .m8_rready (m8_rready),
		.m_pcie_mmio_awid   (xpm_awid),    .m_pcie_mmio_awaddr (xpm_awaddr),  .m_pcie_mmio_awlen  (xpm_awlen),
		.m_pcie_mmio_awsize (xpm_awsize),  .m_pcie_mmio_awburst(xpm_awburst), .m_pcie_mmio_awcache(xpm_awcache),
		.m_pcie_mmio_awprot (xpm_awprot),  .m_pcie_mmio_awvalid(xpm_awvalid), .m_pcie_mmio_awready(xpm_awready),
		.m_pcie_mmio_wdata  (xpm_wdata),   .m_pcie_mmio_wstrb  (xpm_wstrb),   .m_pcie_mmio_wlast  (xpm_wlast),
		.m_pcie_mmio_wvalid (xpm_wvalid),  .m_pcie_mmio_wready (xpm_wready),  .m_pcie_mmio_bid    (xpm_bid),
		.m_pcie_mmio_bresp  (xpm_bresp),   .m_pcie_mmio_bvalid (xpm_bvalid),  .m_pcie_mmio_bready (xpm_bready),
		.m_pcie_mmio_arid   (xpm_arid),    .m_pcie_mmio_araddr (xpm_araddr),  .m_pcie_mmio_arlen  (xpm_arlen),
		.m_pcie_mmio_arsize (xpm_arsize),  .m_pcie_mmio_arburst(xpm_arburst), .m_pcie_mmio_arcache(xpm_arcache),
		.m_pcie_mmio_arprot (xpm_arprot),  .m_pcie_mmio_arvalid(xpm_arvalid), .m_pcie_mmio_arready(xpm_arready),
		.m_pcie_mmio_rid    (xpm_rid),     .m_pcie_mmio_rdata  (xpm_rdata),   .m_pcie_mmio_rresp  (xpm_rresp),
		.m_pcie_mmio_rlast  (xpm_rlast),   .m_pcie_mmio_rvalid (xpm_rvalid),  .m_pcie_mmio_rready (xpm_rready),
		.mmio_w_fault_o     (xbar_mmio_w_fault),
		.mmio_r_fault_o     (xbar_mmio_r_fault),
		.w_drain_cap_o      (xbar_w_drain_cap)
	);

	/* -------------------------------------------------------------------- */
	/* Peripherals: BootROM, OCM, UART0, SysRegs, SDIO, Ethernet MAC        */
	/* -------------------------------------------------------------------- */
	wire [31:0] bootrom_rdata_raw;
	mp_bootrom #(.AW(13), .INIT_FILE(BOOTROM_INIT)) u_bootrom (
		.clk(periph_clk), .rst_n(periph_rst_n), .bus_rst_n(soc_rst_n_p),
		.s_axi_awaddr(m0_awaddr), .s_axi_awprot(m0_awprot), .s_axi_awvalid(m0_awvalid), .s_axi_awready(m0_awready),
		.s_axi_wdata (m0_wdata),  .s_axi_wstrb (m0_wstrb),  .s_axi_wvalid (m0_wvalid),  .s_axi_wready (m0_wready),
		.s_axi_bresp (m0_bresp),  .s_axi_bvalid(m0_bvalid), .s_axi_bready (m0_bready),
		.s_axi_araddr(m0_araddr), .s_axi_arprot(m0_arprot), .s_axi_arvalid(m0_arvalid), .s_axi_arready(m0_arready),
		.s_axi_rdata (bootrom_rdata_raw), .s_axi_rresp (m0_rresp), .s_axi_rvalid (m0_rvalid), .s_axi_rready (m0_rready)
	);

	generate
		if (ENABLE_JTAG_DEBUG != 0) begin : g_boot_ddr_trampoline
			/* RV64-safe 3-instruction DDR4 trampoline (0x10000..0x10008 -> 0x0000_0000_8000_0000) */
			reg [12:0] boot_ar_q;
			always @(posedge periph_clk or negedge soc_rst_n_p) begin
				if (!soc_rst_n_p)
					boot_ar_q <= 13'd0;
				else if (m0_arvalid && m0_arready)
					boot_ar_q <= m0_araddr[14:2];
			end
			assign m0_rdata = !jtag_boot_ddr      ? bootrom_rdata_raw :
			                  (boot_ar_q == 13'd0) ? 32'h0010_0293 : /* addi t0, x0, 1 */
			                  (boot_ar_q == 13'd1) ? 32'h01F2_9293 : /* slli t0, t0, 31 */
			                  (boot_ar_q == 13'd2) ? 32'h0002_8067 : /* jr t0 */
			                                         bootrom_rdata_raw;
		end else begin : g_no_boot_ddr_trampoline
			assign m0_rdata = bootrom_rdata_raw;
		end
	endgenerate

	mp_ocm #(.AW(13)) u_ocm (
		.clk(periph_clk), .rst_n(soc_rst_n_p),
		.s_axi_awaddr(m1_awaddr), .s_axi_awprot(m1_awprot), .s_axi_awvalid(m1_awvalid), .s_axi_awready(m1_awready),
		.s_axi_wdata (m1_wdata),  .s_axi_wstrb (m1_wstrb),  .s_axi_wvalid (m1_wvalid),  .s_axi_wready (m1_wready),
		.s_axi_bresp (m1_bresp),  .s_axi_bvalid(m1_bvalid), .s_axi_bready (m1_bready),
		.s_axi_araddr(m1_araddr), .s_axi_arprot(m1_arprot), .s_axi_arvalid(m1_arvalid), .s_axi_arready(m1_arready),
		.s_axi_rdata (m1_rdata),  .s_axi_rresp (m1_rresp),  .s_axi_rvalid (m1_rvalid),  .s_axi_rready (m1_rready)
	);

	mp_uart16550 #(.DEFAULT_DIV(16'd54), .HAS_RX_INJ(ENABLE_JTAG_DEBUG)) u_uart0 (
		.clk(periph_clk), .rst_n(periph_rst_n), .bus_rst_n(soc_rst_n_p),
		.s_axi_awaddr(m2_awaddr), .s_axi_awprot(m2_awprot), .s_axi_awvalid(m2_awvalid), .s_axi_awready(m2_awready),
		.s_axi_wdata (m2_wdata),  .s_axi_wstrb (m2_wstrb),  .s_axi_wvalid (m2_wvalid),  .s_axi_wready (m2_wready),
		.s_axi_bresp (m2_bresp),  .s_axi_bvalid(m2_bvalid), .s_axi_bready (m2_bready),
		.s_axi_araddr(m2_araddr), .s_axi_arprot(m2_arprot), .s_axi_arvalid(m2_arvalid), .s_axi_arready(m2_arready),
		.s_axi_rdata (m2_rdata),  .s_axi_rresp (m2_rresp),  .s_axi_rvalid (m2_rvalid),  .s_axi_rready (m2_rready),
		.uart_tx_o(uart_tx), .uart_rx_i(uart_rx), .irq_o(uart_irq),
		.rx_inj_valid_i(jtag_uart_rx_valid), .rx_inj_data_i(jtag_uart_rx_byte)
	);

	/* Active-low fan PWM on HamGeek XCKU5P (0 = full speed, 1 = stopped/min).
	 * Shared mp_fan_pwm_out stage inverts sys_fan_pwm and forces 0 whenever !periph_rst_n. */
	wire sys_fan_pwm;
	mp_fan_pwm_out u_fan_pwm_out (
		.periph_rst_n (periph_rst_n),
		.sys_fan_pwm_i(sys_fan_pwm),
		.fan_pwm_o    (fan_pwm)
	);

	mp_sysregs #(
		.CLK_FREQ_CPU   (CPU_CLK_HZ),
		.CLK_FREQ_PERIPH(PERIPH_CLK_HZ),
		.CLK_FREQ_GPU   (GPU_CLK_HZ),
		.MEM_SIZE_MB    (32'd1024)
	) u_sysregs (
		.clk(periph_clk), .rst_n(periph_rst_n), .bus_rst_n(soc_rst_n_p),
		.s_axi_awaddr(m3_awaddr), .s_axi_awprot(m3_awprot), .s_axi_awvalid(m3_awvalid), .s_axi_awready(m3_awready),
		.s_axi_wdata (m3_wdata),  .s_axi_wstrb (m3_wstrb),  .s_axi_wvalid (m3_wvalid),  .s_axi_wready (m3_wready),
		.s_axi_bresp (m3_bresp),  .s_axi_bvalid(m3_bvalid), .s_axi_bready (m3_bready),
		.s_axi_araddr(m3_araddr), .s_axi_arprot(m3_arprot), .s_axi_arvalid(m3_arvalid), .s_axi_arready(m3_arready),
		.s_axi_rdata (m3_rdata),  .s_axi_rresp (m3_rresp),  .s_axi_rvalid (m3_rvalid),  .s_axi_rready (m3_rready),
		.ddr4_cal_done_i(mem_ready_p),
		.mmcm_locked_i  (mmcm_locked),
		.gpu_irq_i      (gpu_irq_p),
		.sdio_irq_i     (sdio_irq),
		.eth_irq_i      (eth_irq),
		.uart_irq_i     (uart_irq),
		.pcie_lnk_up_i  (pcie_lnk_up_p),
		.pcie_irq_i     (pcie_irq_p),
		.led_o          (led),
		.fan_pwm_o      (sys_fan_pwm),
		.gpu_sw_rst_no  (gpu_sw_rst_n),
		.sdio_sw_rst_no (sdio_sw_rst_n),
		.eth_sw_rst_no  (eth_sw_rst_n),
		.pcie_sw_rst_no (pcie_sw_rst_n),
		.xbar_w_drain_cap_i    (xbar_w_drain_cap),
		.mmio_w_fault_i        (xbar_mmio_w_fault),
		.mmio_r_fault_i        (xbar_mmio_r_fault),
		.memerr_stat_i         (memerr_stat),
		.memerr_addr_lo_i      (memerr_addr_lo),
		.memerr_addr_hi_i      (memerr_addr_hi),
		.memerr_cpu_clr_valid_o(memerr_cpu_clr_valid),
		.memerr_cpu_clr_more_o (memerr_cpu_clr_more),
		.caps_o                (sys_caps),
		.mmio_fault_o          (sys_mmio_fault)
	);

	/* 4-bit SDIO tri-state pads (inferred IOBUF on UltraScale+ Bank 84 LVCMOS33) */
	wire       sd_cmd_o_w, sd_cmd_oe_w, sd_dat_oe_w;
	wire [3:0] sd_dat_o_w;
	assign sd_cmd = sd_cmd_oe_w ? sd_cmd_o_w : 1'bz;
	assign sd_dat = sd_dat_oe_w ? sd_dat_o_w : 4'bzzzz;

	mp_sdio #(.DEFAULT_CLKDIV(16'd124)) u_sdio (
		.clk(periph_clk), .rst_n(soc_rst_n_p && sdio_sw_rst_n),
		.s_axi_awaddr(m4_awaddr), .s_axi_awprot(m4_awprot), .s_axi_awvalid(m4_awvalid), .s_axi_awready(m4_awready),
		.s_axi_wdata (m4_wdata),  .s_axi_wstrb (m4_wstrb),  .s_axi_wvalid (m4_wvalid),  .s_axi_wready (m4_wready),
		.s_axi_bresp (m4_bresp),  .s_axi_bvalid(m4_bvalid), .s_axi_bready (m4_bready),
		.s_axi_araddr(m4_araddr), .s_axi_arprot(m4_arprot), .s_axi_arvalid(m4_arvalid), .s_axi_arready(m4_arready),
		.s_axi_rdata (m4_rdata),  .s_axi_rresp (m4_rresp),  .s_axi_rvalid (m4_rvalid),  .s_axi_rready (m4_rready),
		.sd_clk_o (sd_clk),
		.sd_cmd_i (sd_cmd),
		.sd_cmd_o (sd_cmd_o_w),
		.sd_cmd_oe(sd_cmd_oe_w),
		.sd_dat_i (sd_dat),
		.sd_dat_o (sd_dat_o_w),
		.sd_dat_oe(sd_dat_oe_w),
		.irq_o    (sdio_irq)
	);

	/* Realtek RTL8211EG GMII Ethernet MAC (ENABLE_ETH = 1 default) */
	wire eth_mdc_w, eth_mdio_o_w, eth_mdio_oe_w, eth_mdio_i_w;
`ifdef ETH_MDIO_PINS
	assign eth_mdc      = eth_mdc_w;
	assign eth_mdio     = eth_mdio_oe_w ? eth_mdio_o_w : 1'bz;
	assign eth_mdio_i_w = eth_mdio;
`else
	/* HamGeek XCKU5P schematic leaves RTL8211EG MDC/MDIO pulled up to +3.3V (R137/R138)
	 * with no FPGA pin connection; tie MDIO idle high. */
	assign eth_mdio_i_w = 1'b1;
`endif

	generate
		if (ENABLE_ETH != 0) begin : g_eth
			/* Buffer Ethernet RX clock onto global clock network */
			wire eth_rx_clk_ibuf, eth_rx_clk_bufg;
			IBUF u_eth_rxclk_ibuf (.I(eth_rx_clk), .O(eth_rx_clk_ibuf));
			BUFG u_eth_rxclk_bufg (.I(eth_rx_clk_ibuf), .O(eth_rx_clk_bufg));

			/* Forward 180-deg inverted 125 MHz GTX_CLK to PHY pin via ODDRE1 (D1=0, D2=1)
			 * so GTX_CLK rises at the midpoint (+4.0 ns) of the 8 ns TX data valid window. */
			wire eth_gtx_clk_raw;
			ODDRE1 #(
				.IS_C_INVERTED(1'b0),
				.IS_D1_INVERTED(1'b0),
				.IS_D2_INVERTED(1'b0),
				.SRVAL(1'b0)
			) u_eth_gtx_oddr (
				.Q(eth_gtx_clk), .C(eth_gtx_clk_raw), .D1(1'b0), .D2(1'b1), .SR(1'b0)
			);

			mp_eth_gmii #(.A_W(36)) u_eth (
				.clk(periph_clk), .rst_n(soc_rst_n_p && eth_sw_rst_n),
				.s_axi_awaddr(m5_awaddr), .s_axi_awprot(m5_awprot), .s_axi_awvalid(m5_awvalid), .s_axi_awready(m5_awready),
				.s_axi_wdata (m5_wdata),  .s_axi_wstrb (m5_wstrb),  .s_axi_wvalid (m5_wvalid),  .s_axi_wready (m5_wready),
				.s_axi_bresp (m5_bresp),  .s_axi_bvalid(m5_bvalid), .s_axi_bready (m5_bready),
				.s_axi_araddr(m5_araddr), .s_axi_arprot(m5_arprot), .s_axi_arvalid(m5_arvalid), .s_axi_arready(m5_arready),
				.s_axi_rdata (m5_rdata),  .s_axi_rresp (m5_rresp),  .s_axi_rvalid (m5_rvalid),  .s_axi_rready (m5_rready),
				.m_axi_awid   (eth_m_awid),   .m_axi_awaddr (eth_m_awaddr), .m_axi_awlen  (eth_m_awlen),
				.m_axi_awsize (eth_m_awsize), .m_axi_awburst(eth_m_awburst),.m_axi_awcache(eth_m_awcache),
				.m_axi_awprot (eth_m_awprot), .m_axi_awvalid(eth_m_awvalid),.m_axi_awready(eth_m_awready),
				.m_axi_wdata  (eth_m_wdata),  .m_axi_wstrb  (eth_m_wstrb),  .m_axi_wlast  (eth_m_wlast),
				.m_axi_wvalid (eth_m_wvalid), .m_axi_wready (eth_m_wready), .m_axi_bid    (eth_m_bid),
				.m_axi_bresp  (eth_m_bresp),  .m_axi_bvalid (eth_m_bvalid), .m_axi_bready (eth_m_bready),
				.m_axi_arid   (eth_m_arid),   .m_axi_araddr (eth_m_araddr), .m_axi_arlen  (eth_m_arlen),
				.m_axi_arsize (eth_m_arsize), .m_axi_arburst(eth_m_arburst),.m_axi_arcache(eth_m_arcache),
				.m_axi_arprot (eth_m_arprot), .m_axi_arvalid(eth_m_arvalid),.m_axi_arready(eth_m_arready),
				.m_axi_rid    (eth_m_rid),    .m_axi_rdata  (eth_m_rdata),  .m_axi_rresp  (eth_m_rresp),
				.m_axi_rlast  (eth_m_rlast),  .m_axi_rvalid (eth_m_rvalid), .m_axi_rready (eth_m_rready),
				.eth_gtx_clk_i (eth_gtx_clk_int),
				.eth_gtx_rst_ni(eth_gtx_rst_n),
				.eth_gtx_clk_o (eth_gtx_clk_raw),
				.eth_tx_clk_i  (eth_tx_clk),
				.eth_tx_en_o   (eth_tx_en),
				.eth_tx_er_o   (eth_tx_er),
				.eth_txd_o     (eth_txd),
				.eth_rx_clk_i  (eth_rx_clk_bufg),
				.eth_rx_dv_i   (eth_rx_dv),
				.eth_rx_er_i   (eth_rx_er),
				.eth_rxd_i     (eth_rxd),
				.eth_rst_no    (eth_rst_n),
				.eth_mdc_o     (eth_mdc_w),
				.eth_mdio_i    (eth_mdio_i_w),
				.eth_mdio_o    (eth_mdio_o_w),
				.eth_mdio_oe   (eth_mdio_oe_w),
				.irq_o         (eth_irq)
			);
		end else begin : g_no_eth
			/* Hold PHY in reset and drive GMII TX outputs & clock to safe idle low */
			assign eth_rst_n     = 1'b0;
			assign eth_tx_en     = 1'b0;
			assign eth_tx_er     = 1'b0;
			assign eth_txd       = 8'd0;
			assign eth_gtx_clk   = 1'b0;
			assign eth_mdc_w     = 1'b0;
			assign eth_mdio_o_w  = 1'b0;
			assign eth_mdio_oe_w = 1'b0;
			assign eth_irq       = 1'b0;

			/* ETH MMIO window (0x1004_0000) is intercepted by u_xbar via eth_in_rst_i=1,
			 * returning immediate SLVERR (2'b10) and read data 32'hDEAD_BEEF without hanging. */
			assign m5_awready = 1'b0;
			assign m5_wready  = 1'b0;
			assign m5_bresp   = 2'b11;
			assign m5_bvalid  = 1'b0;
			assign m5_arready = 1'b0;
			assign m5_rdata   = 32'd0;
			assign m5_rresp   = 2'b11;
			assign m5_rvalid  = 1'b0;

			/* Tie off ETH DMA AXI4 master port cleanly */
			assign eth_m_awid    = 4'd0;
			assign eth_m_awaddr  = 36'd0;
			assign eth_m_awlen   = 8'd0;
			assign eth_m_awsize  = 3'd3;
			assign eth_m_awburst = 2'b01;
			assign eth_m_awcache = 4'd0;
			assign eth_m_awprot  = 3'd0;
			assign eth_m_awvalid = 1'b0;
			assign eth_m_wdata   = 64'd0;
			assign eth_m_wstrb   = 8'd0;
			assign eth_m_wlast   = 1'b0;
			assign eth_m_wvalid  = 1'b0;
			assign eth_m_bready  = 1'b0;
			assign eth_m_arid    = 4'd0;
			assign eth_m_araddr  = 36'd0;
			assign eth_m_arlen   = 8'd0;
			assign eth_m_arsize  = 3'd3;
			assign eth_m_arburst = 2'b01;
			assign eth_m_arcache = 4'd0;
			assign eth_m_arprot  = 3'd0;
			assign eth_m_arvalid = 1'b0;
			assign eth_m_rready  = 1'b0;

			/* verilator lint_off UNUSEDSIGNAL */
			wire unused_no_eth = &{1'b0, eth_gtx_clk_int, eth_gtx_rst_n, eth_sw_rst_n,
			                       eth_tx_clk, eth_rx_clk, eth_rx_dv, eth_rx_er, eth_rxd, eth_mdio_i_w,
			                       m5_awaddr, m5_awprot, m5_awvalid, m5_wdata, m5_wstrb, m5_wvalid,
			                       m5_bready, m5_araddr, m5_arprot, m5_arvalid, m5_rready,
			                       eth_m_awready, eth_m_wready, eth_m_bid, eth_m_bresp, eth_m_bvalid,
			                       eth_m_arready, eth_m_rid, eth_m_rdata, eth_m_rresp, eth_m_rlast,
			                       eth_m_rvalid};
			/* verilator lint_on UNUSEDSIGNAL */
		end
	endgenerate

	/* -------------------------------------------------------------------- */
	/* Lightweight PCIe Gen3 x4 Root Port (ENABLE_PCIERP = 1 default) */
	/* -------------------------------------------------------------------- */
	generate
`ifndef MP1_NO_PCIERP_PORTS
		if (ENABLE_PCIERP != 0) begin : g_pcierp
			wire        pcie_user_clk, pcie_user_rst_n, pcie_lnk_up_u;
			wire [7:0]  pcie_msi_u;
			wire [3:0]  pcie_intx_u;

			/* RP CSR CDC: periph_clk (100 MHz) -> pcie_user_clk (250 MHz) */
			wire [11:0] pcie_csr_awaddr, pcie_csr_araddr;
			wire        pcie_csr_awvalid, pcie_csr_awready, pcie_csr_wvalid, pcie_csr_wready;
			wire        pcie_csr_bvalid, pcie_csr_bready, pcie_csr_arvalid, pcie_csr_arready;
			wire        pcie_csr_rvalid, pcie_csr_rready;
			wire [31:0] pcie_csr_wdata, pcie_csr_rdata;
			wire [3:0]  pcie_csr_wstrb;
			wire [1:0]  pcie_csr_bresp, pcie_csr_rresp;
			wire        pcie_csr_awid_unused, pcie_csr_wlast_unused, pcie_csr_arid_unused, pcie_csr_arlen_unused;
			wire        m7_bid_unused, m7_rid_unused, m7_rlast_unused;

			am_axi_cdc #(.A_W(12), .ID_W(1), .LEN_W(1), .D_W(32), .DEPTH_LOG2(2)) u_pcie_csr_cdc (
				.s_clk(periph_clk), .s_rst_n(periph_rst_n),
				.s_awaddr(m7_awaddr[11:0]), .s_awid(1'b0), .s_awvalid(m7_awvalid), .s_awready(m7_awready),
				.s_wdata(m7_wdata), .s_wstrb(m7_wstrb), .s_wlast(1'b1), .s_wvalid(m7_wvalid), .s_wready(m7_wready),
				.s_bid(m7_bid_unused), .s_bresp(m7_bresp), .s_bvalid(m7_bvalid), .s_bready(m7_bready),
				.s_araddr(m7_araddr[11:0]), .s_arid(1'b0), .s_arlen(1'b0), .s_arvalid(m7_arvalid), .s_arready(m7_arready),
				.s_rdata(m7_rdata), .s_rid(m7_rid_unused), .s_rresp(m7_rresp), .s_rlast(m7_rlast_unused),
				.s_rvalid(m7_rvalid), .s_rready(m7_rready),
				.m_clk(pcie_user_clk), .m_rst_n(pcie_user_rst_n),
				.m_awaddr(pcie_csr_awaddr), .m_awid(pcie_csr_awid_unused), .m_awvalid(pcie_csr_awvalid), .m_awready(pcie_csr_awready),
				.m_wdata(pcie_csr_wdata), .m_wstrb(pcie_csr_wstrb), .m_wlast(pcie_csr_wlast_unused),
				.m_wvalid(pcie_csr_wvalid), .m_wready(pcie_csr_wready),
				.m_bid(1'b0), .m_bresp(pcie_csr_bresp), .m_bvalid(pcie_csr_bvalid), .m_bready(pcie_csr_bready),
				.m_araddr(pcie_csr_araddr), .m_arid(pcie_csr_arid_unused), .m_arlen(pcie_csr_arlen_unused),
				.m_arvalid(pcie_csr_arvalid), .m_arready(pcie_csr_arready),
				.m_rdata(pcie_csr_rdata), .m_rid(1'b0), .m_rresp(pcie_csr_rresp), .m_rlast(1'b1),
				.m_rvalid(pcie_csr_rvalid), .m_rready(pcie_csr_rready)
			);

			/* ECAM CDC: periph_clk (100 MHz) -> pcie_user_clk (250 MHz) */
			wire [27:0] pcie_ecam_awaddr, pcie_ecam_araddr;
			wire        pcie_ecam_awvalid, pcie_ecam_awready, pcie_ecam_wvalid, pcie_ecam_wready;
			wire        pcie_ecam_bvalid, pcie_ecam_bready, pcie_ecam_arvalid, pcie_ecam_arready;
			wire        pcie_ecam_rvalid, pcie_ecam_rready;
			wire [31:0] pcie_ecam_wdata, pcie_ecam_rdata;
			wire [3:0]  pcie_ecam_wstrb;
			wire [1:0]  pcie_ecam_bresp, pcie_ecam_rresp;
			wire        pcie_ecam_awid_unused, pcie_ecam_wlast_unused, pcie_ecam_arid_unused, pcie_ecam_arlen_unused;
			wire        m8_bid_unused, m8_rid_unused, m8_rlast_unused;

			am_axi_cdc #(.A_W(28), .ID_W(1), .LEN_W(1), .D_W(32), .DEPTH_LOG2(2)) u_pcie_ecam_cdc (
				.s_clk(periph_clk), .s_rst_n(periph_rst_n),
				.s_awaddr(m8_awaddr), .s_awid(1'b0), .s_awvalid(m8_awvalid), .s_awready(m8_awready),
				.s_wdata(m8_wdata), .s_wstrb(m8_wstrb), .s_wlast(1'b1), .s_wvalid(m8_wvalid), .s_wready(m8_wready),
				.s_bid(m8_bid_unused), .s_bresp(m8_bresp), .s_bvalid(m8_bvalid), .s_bready(m8_bready),
				.s_araddr(m8_araddr), .s_arid(1'b0), .s_arlen(1'b0), .s_arvalid(m8_arvalid), .s_arready(m8_arready),
				.s_rdata(m8_rdata), .s_rid(m8_rid_unused), .s_rresp(m8_rresp), .s_rlast(m8_rlast_unused),
				.s_rvalid(m8_rvalid), .s_rready(m8_rready),
				.m_clk(pcie_user_clk), .m_rst_n(pcie_user_rst_n),
				.m_awaddr(pcie_ecam_awaddr), .m_awid(pcie_ecam_awid_unused), .m_awvalid(pcie_ecam_awvalid), .m_awready(pcie_ecam_awready),
				.m_wdata(pcie_ecam_wdata), .m_wstrb(pcie_ecam_wstrb), .m_wlast(pcie_ecam_wlast_unused),
				.m_wvalid(pcie_ecam_wvalid), .m_wready(pcie_ecam_wready),
				.m_bid(1'b0), .m_bresp(pcie_ecam_bresp), .m_bvalid(pcie_ecam_bvalid), .m_bready(pcie_ecam_bready),
				.m_araddr(pcie_ecam_araddr), .m_arid(pcie_ecam_arid_unused), .m_arlen(pcie_ecam_arlen_unused),
				.m_arvalid(pcie_ecam_arvalid), .m_arready(pcie_ecam_arready),
				.m_rdata(pcie_ecam_rdata), .m_rid(1'b0), .m_rresp(pcie_ecam_rresp), .m_rlast(1'b1),
				.m_rvalid(pcie_ecam_rvalid), .m_rready(pcie_ecam_rready)
			);

			/* Outbound MMIO32/MMIO64 CDC: periph_clk (128-bit) -> pcie_user_clk (128-bit) */
			wire [7:0]   pcie_mmio_awid, pcie_mmio_bid, pcie_mmio_arid, pcie_mmio_rid;
			wire [35:0]  pcie_mmio_awaddr, pcie_mmio_araddr;
			wire [7:0]   pcie_mmio_awlen, pcie_mmio_arlen;
			wire [2:0]   pcie_mmio_awsize, pcie_mmio_arsize, pcie_mmio_awprot_unused, pcie_mmio_arprot_unused;
			wire [1:0]   pcie_mmio_awburst, pcie_mmio_arburst, pcie_mmio_bresp, pcie_mmio_rresp;
			wire [3:0]   pcie_mmio_awcache_unused, pcie_mmio_arcache_unused;
			wire         pcie_mmio_awvalid, pcie_mmio_awready, pcie_mmio_wlast, pcie_mmio_wvalid, pcie_mmio_wready;
			wire         pcie_mmio_bvalid, pcie_mmio_bready, pcie_mmio_arvalid, pcie_mmio_arready;
			wire         pcie_mmio_rlast, pcie_mmio_rvalid, pcie_mmio_rready;
			wire [127:0] pcie_mmio_wdata, pcie_mmio_rdata;
			wire [15:0]  pcie_mmio_wstrb;

			am_axi4_cdc #(.A_W(36), .D_W(128), .ID_W(8), .DEPTH_LOG2(3), .USE_BRAM(0)) u_pcie_mmio_cdc (
				.s_clk(periph_clk), .s_rst_n(periph_rst_n),
				.s_awid(xpm_awid), .s_awaddr(xpm_awaddr), .s_awlen(xpm_awlen),
				.s_awsize(xpm_awsize), .s_awburst(xpm_awburst), .s_awcache(xpm_awcache), .s_awprot(xpm_awprot),
				.s_awvalid(xpm_awvalid), .s_awready(xpm_awready),
				.s_wdata(xpm_wdata), .s_wstrb(xpm_wstrb), .s_wlast(xpm_wlast),
				.s_wvalid(xpm_wvalid), .s_wready(xpm_wready),
				.s_bid(xpm_bid), .s_bresp(xpm_bresp), .s_bvalid(xpm_bvalid), .s_bready(xpm_bready),
				.s_arid(xpm_arid), .s_araddr(xpm_araddr), .s_arlen(xpm_arlen),
				.s_arsize(xpm_arsize), .s_arburst(xpm_arburst), .s_arcache(xpm_arcache), .s_arprot(xpm_arprot),
				.s_arvalid(xpm_arvalid), .s_arready(xpm_arready),
				.s_rid(xpm_rid), .s_rdata(xpm_rdata), .s_rresp(xpm_rresp),
				.s_rlast(xpm_rlast), .s_rvalid(xpm_rvalid), .s_rready(xpm_rready),
				.m_clk(pcie_user_clk), .m_rst_n(pcie_user_rst_n),
				.m_awid(pcie_mmio_awid), .m_awaddr(pcie_mmio_awaddr), .m_awlen(pcie_mmio_awlen),
				.m_awsize(pcie_mmio_awsize), .m_awburst(pcie_mmio_awburst),
				.m_awcache(pcie_mmio_awcache_unused), .m_awprot(pcie_mmio_awprot_unused),
				.m_awvalid(pcie_mmio_awvalid), .m_awready(pcie_mmio_awready),
				.m_wdata(pcie_mmio_wdata), .m_wstrb(pcie_mmio_wstrb), .m_wlast(pcie_mmio_wlast),
				.m_wvalid(pcie_mmio_wvalid), .m_wready(pcie_mmio_wready),
				.m_bid(pcie_mmio_bid), .m_bresp(pcie_mmio_bresp), .m_bvalid(pcie_mmio_bvalid), .m_bready(pcie_mmio_bready),
				.m_arid(pcie_mmio_arid), .m_araddr(pcie_mmio_araddr), .m_arlen(pcie_mmio_arlen),
				.m_arsize(pcie_mmio_arsize), .m_arburst(pcie_mmio_arburst),
				.m_arcache(pcie_mmio_arcache_unused), .m_arprot(pcie_mmio_arprot_unused),
				.m_arvalid(pcie_mmio_arvalid), .m_arready(pcie_mmio_arready),
				.m_rid(pcie_mmio_rid), .m_rdata(pcie_mmio_rdata), .m_rresp(pcie_mmio_rresp),
				.m_rlast(pcie_mmio_rlast), .m_rvalid(pcie_mmio_rvalid), .m_rready(pcie_mmio_rready)
			);

			/* Inbound DMA CDC: pcie_user_clk (128-bit) -> periph_clk (128-bit -> mp_mem_xbar_256) */
			wire [3:0]   pcie_dma_awid, pcie_dma_bid, pcie_dma_arid, pcie_dma_rid;
			wire [35:0]  pcie_dma_awaddr, pcie_dma_araddr;
			wire [7:0]   pcie_dma_awlen, pcie_dma_arlen;
			wire [2:0]   pcie_dma_awsize, pcie_dma_arsize, pcie_dma_awprot, pcie_dma_arprot;
			wire [1:0]   pcie_dma_awburst, pcie_dma_arburst, pcie_dma_bresp, pcie_dma_rresp;
			wire [3:0]   pcie_dma_awcache, pcie_dma_arcache;
			wire         pcie_dma_awvalid, pcie_dma_awready, pcie_dma_wlast, pcie_dma_wvalid, pcie_dma_wready;
			wire         pcie_dma_bvalid, pcie_dma_bready, pcie_dma_arvalid, pcie_dma_arready;
			wire         pcie_dma_rlast, pcie_dma_rvalid, pcie_dma_rready;
			wire [127:0] pcie_dma_wdata, pcie_dma_rdata;
			wire [15:0]  pcie_dma_wstrb;

			am_axi4_cdc #(.A_W(36), .D_W(128), .ID_W(4), .DEPTH_LOG2(3), .USE_BRAM(0)) u_pcie_dma_cdc (
				.s_clk(pcie_user_clk), .s_rst_n(pcie_user_rst_n),
				.s_awid(pcie_dma_awid), .s_awaddr(pcie_dma_awaddr), .s_awlen(pcie_dma_awlen),
				.s_awsize(pcie_dma_awsize), .s_awburst(pcie_dma_awburst), .s_awcache(pcie_dma_awcache), .s_awprot(pcie_dma_awprot),
				.s_awvalid(pcie_dma_awvalid), .s_awready(pcie_dma_awready),
				.s_wdata(pcie_dma_wdata), .s_wstrb(pcie_dma_wstrb), .s_wlast(pcie_dma_wlast),
				.s_wvalid(pcie_dma_wvalid), .s_wready(pcie_dma_wready),
				.s_bid(pcie_dma_bid), .s_bresp(pcie_dma_bresp), .s_bvalid(pcie_dma_bvalid), .s_bready(pcie_dma_bready),
				.s_arid(pcie_dma_arid), .s_araddr(pcie_dma_araddr), .s_arlen(pcie_dma_arlen),
				.s_arsize(pcie_dma_arsize), .s_arburst(pcie_dma_arburst), .s_arcache(pcie_dma_arcache), .s_arprot(pcie_dma_arprot),
				.s_arvalid(pcie_dma_arvalid), .s_arready(pcie_dma_arready),
				.s_rid(pcie_dma_rid), .s_rdata(pcie_dma_rdata), .s_rresp(pcie_dma_rresp),
				.s_rlast(pcie_dma_rlast), .s_rvalid(pcie_dma_rvalid), .s_rready(pcie_dma_rready),
				.m_clk(periph_clk), .m_rst_n(periph_rst_n),
				.m_awid(xpd_awid), .m_awaddr(xpd_awaddr), .m_awlen(xpd_awlen),
				.m_awsize(xpd_awsize), .m_awburst(xpd_awburst), .m_awcache(xpd_awcache), .m_awprot(xpd_awprot),
				.m_awvalid(xpd_awvalid), .m_awready(xpd_awready),
				.m_wdata(xpd_wdata), .m_wstrb(xpd_wstrb), .m_wlast(xpd_wlast),
				.m_wvalid(xpd_wvalid), .m_wready(xpd_wready),
				.m_bid(xpd_bid), .m_bresp(xpd_bresp), .m_bvalid(xpd_bvalid), .m_bready(xpd_bready),
				.m_arid(xpd_arid), .m_araddr(xpd_araddr), .m_arlen(xpd_arlen),
				.m_arsize(xpd_arsize), .m_arburst(xpd_arburst), .m_arcache(xpd_arcache), .m_arprot(xpd_arprot),
				.m_arvalid(xpd_arvalid), .m_arready(xpd_arready),
				.m_rid(xpd_rid), .m_rdata(xpd_rdata), .m_rresp(xpd_rresp),
				.m_rlast(xpd_rlast), .m_rvalid(xpd_rvalid), .m_rready(xpd_rready)
			);

			mp_pcie_rp_xcku5p #(
				.MMIO_DATA_W      (128),
				.MMIO_ID_W        (8),
				.DMA_ID_W         (4),
				.RP_VENDOR_ID     (16'h10EE),
				.RP_DEVICE_ID     (16'h9134),
				.DEFAULT_MSI_ADDR (64'h0000_0000_FEE0_0000),
				.DEFAULT_DMA_BASE (64'h0000_0000_8000_0000),
				.DEFAULT_DMA_LIMIT(64'h0000_0000_BFFF_FFFF)
			) u_pcierp (
				.pcie_refclk_p (pcie_refclk_p),
				.pcie_refclk_n (pcie_refclk_n),
				.pcie_perst_n  (pcie_perst_n),
				.sw_rst_ni     (pcie_sw_rst_n),
				.pcie_txp      (pcie_txp),
				.pcie_txn      (pcie_txn),
				.pcie_rxp      (pcie_rxp),
				.pcie_rxn      (pcie_rxn),
				.user_clk_o    (pcie_user_clk),
				.user_rst_no   (pcie_user_rst_n),
				.user_lnk_up_o (pcie_lnk_up_u),
				.s_csr_awaddr  (pcie_csr_awaddr),  .s_csr_awprot (3'b000),
				.s_csr_awvalid (pcie_csr_awvalid), .s_csr_awready(pcie_csr_awready),
				.s_csr_wdata   (pcie_csr_wdata),   .s_csr_wstrb  (pcie_csr_wstrb),
				.s_csr_wvalid  (pcie_csr_wvalid),  .s_csr_wready (pcie_csr_wready),
				.s_csr_bresp   (pcie_csr_bresp),   .s_csr_bvalid (pcie_csr_bvalid),
				.s_csr_bready  (pcie_csr_bready),
				.s_csr_araddr  (pcie_csr_araddr),  .s_csr_arprot (3'b000),
				.s_csr_arvalid (pcie_csr_arvalid), .s_csr_arready(pcie_csr_arready),
				.s_csr_rdata   (pcie_csr_rdata),   .s_csr_rresp  (pcie_csr_rresp),
				.s_csr_rvalid  (pcie_csr_rvalid),  .s_csr_rready (pcie_csr_rready),
				.s_ecam_awaddr (pcie_ecam_awaddr), .s_ecam_awprot (3'b000),
				.s_ecam_awvalid(pcie_ecam_awvalid),.s_ecam_awready(pcie_ecam_awready),
				.s_ecam_wdata  (pcie_ecam_wdata),  .s_ecam_wstrb  (pcie_ecam_wstrb),
				.s_ecam_wvalid (pcie_ecam_wvalid), .s_ecam_wready (pcie_ecam_wready),
				.s_ecam_bresp  (pcie_ecam_bresp),  .s_ecam_bvalid (pcie_ecam_bvalid),
				.s_ecam_bready (pcie_ecam_bready),
				.s_ecam_araddr (pcie_ecam_araddr), .s_ecam_arprot (3'b000),
				.s_ecam_arvalid(pcie_ecam_arvalid),.s_ecam_arready(pcie_ecam_arready),
				.s_ecam_rdata  (pcie_ecam_rdata),  .s_ecam_rresp  (pcie_ecam_rresp),
				.s_ecam_rvalid (pcie_ecam_rvalid), .s_ecam_rready (pcie_ecam_rready),
				.s_mmio_awid   (pcie_mmio_awid),   .s_mmio_awaddr (pcie_mmio_awaddr),
				.s_mmio_awlen  (pcie_mmio_awlen),  .s_mmio_awsize (pcie_mmio_awsize),
				.s_mmio_awburst(pcie_mmio_awburst),.s_mmio_awvalid(pcie_mmio_awvalid),
				.s_mmio_awready(pcie_mmio_awready),.s_mmio_wdata  (pcie_mmio_wdata),
				.s_mmio_wstrb  (pcie_mmio_wstrb),  .s_mmio_wlast  (pcie_mmio_wlast),
				.s_mmio_wvalid (pcie_mmio_wvalid), .s_mmio_wready (pcie_mmio_wready),
				.s_mmio_bid    (pcie_mmio_bid),    .s_mmio_bresp  (pcie_mmio_bresp),
				.s_mmio_bvalid (pcie_mmio_bvalid), .s_mmio_bready (pcie_mmio_bready),
				.s_mmio_arid   (pcie_mmio_arid),   .s_mmio_araddr (pcie_mmio_araddr),
				.s_mmio_arlen  (pcie_mmio_arlen),  .s_mmio_arsize (pcie_mmio_arsize),
				.s_mmio_arburst(pcie_mmio_arburst),.s_mmio_arvalid(pcie_mmio_arvalid),
				.s_mmio_arready(pcie_mmio_arready),.s_mmio_rid    (pcie_mmio_rid),
				.s_mmio_rdata  (pcie_mmio_rdata),  .s_mmio_rresp  (pcie_mmio_rresp),
				.s_mmio_rlast  (pcie_mmio_rlast),  .s_mmio_rvalid (pcie_mmio_rvalid),
				.s_mmio_rready (pcie_mmio_rready),
				.m_axi_awid    (pcie_dma_awid),    .m_axi_awaddr  (pcie_dma_awaddr),
				.m_axi_awlen   (pcie_dma_awlen),   .m_axi_awsize  (pcie_dma_awsize),
				.m_axi_awburst (pcie_dma_awburst), .m_axi_awcache (pcie_dma_awcache),
				.m_axi_awprot  (pcie_dma_awprot),  .m_axi_awvalid (pcie_dma_awvalid),
				.m_axi_awready (pcie_dma_awready), .m_axi_wdata   (pcie_dma_wdata),
				.m_axi_wstrb   (pcie_dma_wstrb),   .m_axi_wlast   (pcie_dma_wlast),
				.m_axi_wvalid  (pcie_dma_wvalid),  .m_axi_wready  (pcie_dma_wready),
				.m_axi_bid     (pcie_dma_bid),     .m_axi_bresp   (pcie_dma_bresp),
				.m_axi_bvalid  (pcie_dma_bvalid),  .m_axi_bready  (pcie_dma_bready),
				.m_axi_arid    (pcie_dma_arid),    .m_axi_araddr  (pcie_dma_araddr),
				.m_axi_arlen   (pcie_dma_arlen),   .m_axi_arsize  (pcie_dma_arsize),
				.m_axi_arburst (pcie_dma_arburst), .m_axi_arcache (pcie_dma_arcache),
				.m_axi_arprot  (pcie_dma_arprot),  .m_axi_arvalid (pcie_dma_arvalid),
				.m_axi_arready (pcie_dma_arready), .m_axi_rid     (pcie_dma_rid),
				.m_axi_rdata   (pcie_dma_rdata),   .m_axi_rresp   (pcie_dma_rresp),
				.m_axi_rlast   (pcie_dma_rlast),   .m_axi_rvalid  (pcie_dma_rvalid),
				.m_axi_rready  (pcie_dma_rready),
				.irq_o         (pcie_msi_u),
				.intx_o        (pcie_intx_u)
			);

			/* Register PCIe MSI vector and combined IRQ in pcie_user_clk before CDC */
			reg       pcie_irq_u_q;
			reg [7:0] pcie_msi_u_q;
			always @(posedge pcie_user_clk or negedge pcie_user_rst_n) begin
				if (!pcie_user_rst_n) begin
					pcie_irq_u_q <= 1'b0;
					pcie_msi_u_q <= 8'd0;
				end else begin
					pcie_irq_u_q <= (|pcie_msi_u) || (|pcie_intx_u);
					pcie_msi_u_q <= pcie_msi_u;
				end
			end

			/* Sync PCIe status/reset into periph_clk and IRQs into cpu_clk */
			am_sync sync_pcie_rst_fb (.clk(periph_clk), .rst_n(periph_rst_n), .d(pcie_user_rst_n), .q(pcie_rst_eff_p));
			am_sync sync_pcie_lnk    (.clk(periph_clk), .rst_n(periph_rst_n), .d(pcie_lnk_up_u),   .q(pcie_lnk_up_p));
			am_sync sync_pcie_irq_p  (.clk(periph_clk), .rst_n(periph_rst_n), .d(pcie_irq_u_q),    .q(pcie_irq_p));
			am_sync #(.W(8)) sync_pcie_msi  (.clk(cpu_clk), .rst_n(cpu_rst_n), .d(pcie_msi_u_q), .q(pcie_msi_cpu_sync));
			am_sync #(.W(4)) sync_pcie_intx (.clk(cpu_clk), .rst_n(cpu_rst_n), .d(pcie_intx_u),  .q(pcie_intx_cpu_sync));
		end else begin : g_no_pcierp
			assign pcie_txp           = 4'd0;
			assign pcie_txn           = 4'd0;
`else
		if (1) begin : g_no_pcierp
`endif
			assign pcie_rst_eff_p     = 1'b0;
			assign pcie_lnk_up_p      = 1'b0;
			assign pcie_irq_p         = 1'b0;
			assign pcie_msi_cpu_sync  = 8'd0;
			assign pcie_intx_cpu_sync = 4'd0;

			assign m7_awready = 1'b0; assign m7_wready = 1'b0;
			assign m7_bresp   = 2'b11; assign m7_bvalid = 1'b0;
			assign m7_arready = 1'b0; assign m7_rdata  = 32'd0;
			assign m7_rresp   = 2'b11; assign m7_rvalid = 1'b0;

			assign m8_awready = 1'b0; assign m8_wready = 1'b0;
			assign m8_bresp   = 2'b11; assign m8_bvalid = 1'b0;
			assign m8_arready = 1'b0; assign m8_rdata  = 32'd0;
			assign m8_rresp   = 2'b11; assign m8_rvalid = 1'b0;

			assign xpm_awready = 1'b0; assign xpm_wready = 1'b0;
			assign xpm_bid     = 8'd0; assign xpm_bresp  = 2'b11; assign xpm_bvalid = 1'b0;
			assign xpm_arready = 1'b0; assign xpm_rid    = 8'd0;  assign xpm_rdata  = 128'd0;
			assign xpm_rresp   = 2'b11; assign xpm_rlast = 1'b0;  assign xpm_rvalid = 1'b0;

			assign xpd_awid    = 4'd0;  assign xpd_awaddr = 36'd0; assign xpd_awlen   = 8'd0;
			assign xpd_awsize  = 3'd4;  assign xpd_awburst = 2'b01; assign xpd_awcache = 4'd0;
			assign xpd_awprot  = 3'd0;  assign xpd_awvalid = 1'b0;
			assign xpd_wdata   = 128'd0; assign xpd_wstrb = 16'd0; assign xpd_wlast   = 1'b0;
			assign xpd_wvalid  = 1'b0;  assign xpd_bready = 1'b0;
			assign xpd_arid    = 4'd0;  assign xpd_araddr = 36'd0; assign xpd_arlen   = 8'd0;
			assign xpd_arsize  = 3'd4;  assign xpd_arburst = 2'b01; assign xpd_arcache = 4'd0;
			assign xpd_arprot  = 3'd0;  assign xpd_arvalid = 1'b0; assign xpd_rready  = 1'b0;
		end
	endgenerate

	/* -------------------------------------------------------------------- */
	/* Optional JTAG Debug / DDR4 Loader / UART0 TX Capture (Chain 3)       */
	/* -------------------------------------------------------------------- */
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

	generate
		if (ENABLE_JTAG_DEBUG != 0) begin : g_jtag_dbg
			/* Snoop UART0 AXI4-Lite writes (m2) to capture TX bytes (DLAB==0, addr==0x00) */
			reg        u2_aw_held, u2_w_held, u2_dlab_q;
			reg [5:0]  u2_awaddr_q;
			reg [7:0]  u2_wdata_q;
			reg        u2_wstrb0_q;
			wire       u2_aw_fire = m2_awvalid && m2_awready;
			wire       u2_w_fire  = m2_wvalid  && m2_wready;
			wire       u2_wr_done = (u2_aw_held || u2_aw_fire) && (u2_w_held || u2_w_fire);
			wire [5:0] u2_wr_addr = u2_aw_held ? u2_awaddr_q : m2_awaddr[5:0];
			wire [7:0] u2_wr_data = u2_w_held  ? u2_wdata_q  : m2_wdata[7:0];
			wire       u2_wr_s0   = u2_w_held  ? u2_wstrb0_q : m2_wstrb[0];

			reg        uart_snoop_valid;
			reg [7:0]  uart_snoop_byte;

			always @(posedge periph_clk or negedge periph_rst_n) begin
				if (!periph_rst_n) begin
					u2_dlab_q <= 1'b0;
				end else if (soc_rst_n_p && u2_wr_done && u2_wr_s0 && (u2_wr_addr == 6'h0C)) begin
					u2_dlab_q <= u2_wr_data[7];
				end
			end

			always @(posedge periph_clk or negedge soc_rst_n_p) begin
				if (!soc_rst_n_p) begin
					u2_aw_held       <= 1'b0;
					u2_w_held        <= 1'b0;
					u2_awaddr_q      <= 6'd0;
					u2_wdata_q       <= 8'd0;
					u2_wstrb0_q      <= 1'b0;
					uart_snoop_valid <= 1'b0;
					uart_snoop_byte  <= 8'd0;
				end else begin
					uart_snoop_valid <= 1'b0;
					if (u2_wr_done) begin
						u2_aw_held <= 1'b0;
						u2_w_held  <= 1'b0;
						if (u2_wr_s0 && (u2_wr_addr == 6'h00) && !u2_dlab_q) begin
							uart_snoop_valid <= 1'b1;
							uart_snoop_byte  <= u2_wr_data;
						end
					end else begin
						if (u2_aw_fire) begin
							u2_aw_held  <= 1'b1;
							u2_awaddr_q <= m2_awaddr[5:0];
						end
						if (u2_w_fire) begin
							u2_w_held   <= 1'b1;
							u2_wdata_q  <= m2_wdata[7:0];
							u2_wstrb0_q <= m2_wstrb[0];
						end
					end
				end
			end

			wire        jtag_cpu_hold_rst;
			wire        jtag_soc_rst_n_p;
			wire        jtag_soc_rst_n_c;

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

			moonphaser_jtag_dbg #(.UART_FIFO_LOG2(11)) u_jtag_dbg (
				.clk                (periph_clk),
				.rst_n              (periph_rst_n),
				.ddr_cal_done_i      (mem_ready_p),
				.soc_rst_n_i         (soc_rst_n_p),
				.cpu_hold_rst_o      (jtag_cpu_hold_rst),
				.boot_ddr_o          (jtag_boot_ddr),
				.err_caps_i          (sys_caps),
				.err_mmio_fault_i    (sys_mmio_fault),
				.err_memerr_stat_i   (memerr_stat),
				.err_memerr_addr_lo_i(memerr_addr_lo),
				.err_memerr_addr_hi_i(memerr_addr_hi),
				.err_memerr_clr_o    (jtag_memerr_clr),
				.uart_snoop_valid_i (uart_snoop_valid),
				.uart_snoop_byte_i  (uart_snoop_byte),
				.uart_rx_inj_valid_o(jtag_uart_rx_valid),
				.uart_rx_inj_byte_o (jtag_uart_rx_byte),
				.m_ddr_awid        (jd_awid),    .m_ddr_awaddr (jd_awaddr),  .m_ddr_awlen  (jd_awlen),
				.m_ddr_awsize      (jd_awsize),  .m_ddr_awburst(jd_awburst), .m_ddr_awcache(jd_awcache),
				.m_ddr_awprot      (jd_awprot),  .m_ddr_awvalid(jd_awvalid), .m_ddr_awready(jd_awready),
				.m_ddr_wdata       (jd_wdata),   .m_ddr_wstrb  (jd_wstrb),   .m_ddr_wlast  (jd_wlast),
				.m_ddr_wvalid      (jd_wvalid),  .m_ddr_wready (jd_wready),  .m_ddr_bid    (jd_bid),
				.m_ddr_bresp       (jd_bresp),   .m_ddr_bvalid (jd_bvalid),  .m_ddr_bready (jd_bready),
				.m_ddr_arid        (jd_arid),    .m_ddr_araddr (jd_araddr),  .m_ddr_arlen  (jd_arlen),
				.m_ddr_arsize      (jd_arsize),  .m_ddr_arburst(jd_arburst), .m_ddr_arcache(jd_arcache),
				.m_ddr_arprot      (jd_arprot),  .m_ddr_arvalid(jd_arvalid), .m_ddr_arready(jd_arready),
				.m_ddr_rid         (jd_rid),     .m_ddr_rdata  (jd_rdata),   .m_ddr_rresp  (jd_rresp),
				.m_ddr_rlast       (jd_rlast),   .m_ddr_rvalid (jd_rvalid),  .m_ddr_rready (jd_rready)
			);

			mp_jtag_ddr_mux u_jtag_ddr_mux (
				.clk          (periph_clk),
				.rst_n        (periph_rst_n),
				.soc_rst_req_i(jtag_cpu_hold_rst),
				.soc_rst_n_o  (jtag_soc_rst_n_p),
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

			am_sync #(.W(1), .RESET_VALUE(1'b0)) sync_jtag_soc_rst (
				.clk  (cpu_clk),
				.rst_n(cpu_rst_n),
				.d    (jtag_soc_rst_n_p),
				.q    (jtag_soc_rst_n_c)
			);

			assign soc_rst_n_p   = periph_rst_n && jtag_soc_rst_n_p;
			assign cpu_rst_eff_n = cpu_rst_n    && jtag_soc_rst_n_c;
		end else begin : g_no_jtag_dbg
			assign soc_rst_n_p        = periph_rst_n;
			assign cpu_rst_eff_n      = cpu_rst_n;
			assign jtag_boot_ddr      = 1'b0;
			assign jtag_memerr_clr    = 1'b0;
			assign jtag_uart_rx_valid = 1'b0;
			assign jtag_uart_rx_byte  = 8'd0;

			assign mig_awid    = ddr_awid;    assign mig_awaddr  = ddr_awaddr;  assign mig_awlen   = ddr_awlen;
			assign mig_awsize  = ddr_awsize;  assign mig_awburst = ddr_awburst; assign mig_awcache = ddr_awcache;
			assign mig_awprot  = ddr_awprot;  assign mig_awvalid = ddr_awvalid; assign ddr_awready = mig_awready;
			assign mig_wdata   = ddr_wdata;   assign mig_wstrb   = ddr_wstrb;   assign mig_wlast   = ddr_wlast;
			assign mig_wvalid  = ddr_wvalid;  assign ddr_wready  = mig_wready;  assign ddr_bid     = mig_bid;
			assign ddr_bresp   = mig_bresp;   assign ddr_bvalid  = mig_bvalid;  assign mig_bready  = ddr_bready;
			assign mig_arid    = ddr_arid;    assign mig_araddr  = ddr_araddr;  assign mig_arlen   = ddr_arlen;
			assign mig_arsize  = ddr_arsize;  assign mig_arburst = ddr_arburst; assign mig_arcache = ddr_arcache;
			assign mig_arprot  = ddr_arprot;  assign mig_arvalid = ddr_arvalid; assign ddr_arready = mig_arready;
			assign ddr_rid     = mig_rid;     assign ddr_rdata   = mig_rdata;   assign ddr_rresp   = mig_rresp;
			assign ddr_rlast   = mig_rlast;   assign ddr_rvalid  = mig_rvalid;  assign mig_rready  = ddr_rready;
		end
	endgenerate

	/* -------------------------------------------------------------------- */
	/* DDR4 1 GiB UMA Memory Controller (atg_xcku5p_ddr4)                   */
	/* -------------------------------------------------------------------- */
	moonphaser_mig u_mig (
		.clk            (periph_clk),
		.rst_n          (periph_rst_n),
		.gpu_clk        (gpu_clk),
		.gpu_rst_n      (gpu_rst_eff_n),
		.ref_ibuf       (ref_ibuf),
		.sys_rst_n      (ref_rst_n),
		.mem_ready_o    (mem_ready_p),
		.mem_ready_gpu_o(mem_ready_g),
		.s_awid(mig_awid), .s_awaddr(mig_awaddr), .s_awlen(mig_awlen),
		.s_awsize(mig_awsize), .s_awburst(mig_awburst), .s_awcache(mig_awcache), .s_awprot(mig_awprot),
		.s_awvalid(mig_awvalid), .s_awready(mig_awready),
		.s_wdata(mig_wdata), .s_wstrb(mig_wstrb), .s_wlast(mig_wlast),
		.s_wvalid(mig_wvalid), .s_wready(mig_wready),
		.s_bid(mig_bid), .s_bresp(mig_bresp), .s_bvalid(mig_bvalid), .s_bready(mig_bready),
		.s_arid(mig_arid), .s_araddr(mig_araddr), .s_arlen(mig_arlen),
		.s_arsize(mig_arsize), .s_arburst(mig_arburst), .s_arcache(mig_arcache), .s_arprot(mig_arprot),
		.s_arvalid(mig_arvalid), .s_arready(mig_arready),
		.s_rid(mig_rid), .s_rdata(mig_rdata), .s_rresp(mig_rresp),
		.s_rlast(mig_rlast), .s_rvalid(mig_rvalid), .s_rready(mig_rready),
		.ddr4_dq(ddr4_dq), .ddr4_dqs_p(ddr4_dqs_p), .ddr4_dqs_n(ddr4_dqs_n),
		.ddr4_dm_n(ddr4_dm_n), .ddr4_addr(ddr4_addr), .ddr4_ba(ddr4_ba), .ddr4_bg(ddr4_bg),
		.ddr4_act_n(ddr4_act_n), .ddr4_reset_n(ddr4_reset_n), .ddr4_ck_p(ddr4_ck_p),
		.ddr4_ck_n(ddr4_ck_n), .ddr4_cke(ddr4_cke), .ddr4_cs_n(ddr4_cs_n), .ddr4_odt(ddr4_odt)
	);

	/* -------------------------------------------------------------------- */
	/* HDMI0 10:1 DDR TMDS Serializer (pclk 25 MHz -> pclk_5x 125 MHz)      */
	/* -------------------------------------------------------------------- */
	reg tmds_tog = 1'b0;
	always @(posedge pclk or negedge prst_n) begin
		if (!prst_n)
			tmds_tog <= 1'b0;
		else
			tmds_tog <= !tmds_tog;
	end

	reg [2:0] tmds_tog_s = 3'd0;
	reg [2:0] tmds_mod5 = 3'd0;
	reg [9:0] tmds_sh [0:2];
	wire tmds_load = (tmds_tog_s[2] ^ tmds_tog_s[1]);
	always @(posedge pclk_5x) begin
		tmds_tog_s <= {tmds_tog_s[1:0], tmds_tog};
		if (tmds_load || tmds_mod5 == 3'd4) begin
			tmds_mod5  <= 3'd0;
			tmds_sh[0] <= tmds[9:0];
			tmds_sh[1] <= tmds[19:10];
			tmds_sh[2] <= tmds[29:20];
		end else begin
			tmds_mod5  <= tmds_mod5 + 3'd1;
			tmds_sh[0] <= {2'b00, tmds_sh[0][9:2]};
			tmds_sh[1] <= {2'b00, tmds_sh[1][9:2]};
			tmds_sh[2] <= {2'b00, tmds_sh[2][9:2]};
		end
	end

	genvar g_tmds;
	generate
		for (g_tmds = 0; g_tmds < 3; g_tmds = g_tmds + 1) begin : g_hdmi_tx
			wire tmds_ddr;
			ODDRE1 #(
				.IS_C_INVERTED(1'b0),
				.IS_D1_INVERTED(1'b0),
				.IS_D2_INVERTED(1'b0),
				.SRVAL(1'b0)
			) tmds_oddr (
				.Q(tmds_ddr), .C(pclk_5x),
				.D1(tmds_sh[g_tmds][0]), .D2(tmds_sh[g_tmds][1]), .SR(1'b0)
			);
			OBUFDS tmds_obuf (.I(tmds_ddr), .O(hdmi_tmds_p[g_tmds]), .OB(hdmi_tmds_n[g_tmds]));
		end
	endgenerate

	wire hdmi_clk_ddr;
	ODDRE1 #(
		.IS_C_INVERTED(1'b0),
		.IS_D1_INVERTED(1'b0),
		.IS_D2_INVERTED(1'b0),
		.SRVAL(1'b0)
	) hdmi_clk_out (
		.Q(hdmi_clk_ddr), .C(pclk), .D1(1'b0), .D2(1'b1), .SR(1'b0)
	);
	OBUFDS hdmi_clk_obuf (.I(hdmi_clk_ddr), .O(hdmi_tmds_clk_p), .OB(hdmi_tmds_clk_n));
	assign hdmi_oe = 1'b1;

	/* verilator lint_off UNUSEDSIGNAL */
	wire unused_ok = &{1'b0, ref_clk, gpu_win_en, px, px_de_unused, px_hs_unused, px_vs_unused,
	                   cpu_awaddr[63:36], cpu_araddr[63:36], cpu_awlock, cpu_arlock,
	                   cpu_awqos, cpu_arqos, gm_awaddr[63:36], gm_araddr[63:36],
	                   xr_wr, xr_waddr, xr_wdata, xr_wstrb, xr_rd, xr_raddr,
	                   x_req_ready, x_rsp_valid, x_rsp_write, x_rsp_error, x_rsp_rdata, x_rsp_tag,
	                   eth_mdc_w, eth_mdio_o_w, eth_mdio_oe_w};
	/* verilator lint_on UNUSEDSIGNAL */
endmodule

`default_nettype wire
