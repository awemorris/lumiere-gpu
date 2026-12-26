/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_soc_xbar.v: Moonphaser SoC v1 36-bit Interconnect & 256-bit Memory Crossbar.
 *
 * Modules provided:
 *   1. mp_mmio_demux       : 36-bit AXI4-Lite 1-to-9 decoder + DECERR guard +
 *                            per-slave soft-reset SLVERR & watchdog timeout + stale response drain
 *   2. mp_axil32_to_gpu64  : 32-bit AXI4-Lite -> 64-bit AXI4 adapter for Lumiere GPU BAR0
 *   3. mp_cpu_axi128_split : Sukuna 128-bit AXI4 -> DDR4 (0x8000_0000..0xBFFF_FFFF) vs
 *                            PCIe Outbound MMIO (0x4000_0000..0x5FFF_FFFF, 0x4_0000_0000..0x7_FFFF_FFFF)
 *                            vs 32-bit AXI4-Lite MMIO
 *   4. mp_mem_xbar_256     : 4-Master (GPU 512b, CPU 128b, ETH DMA 64b, PCIe Inb DMA 128b) ->
 *                            full-width 256-bit DDR4 MIG (30b addr, size=3'b101) with DDR range
 *                            DECERR guard, mid-flight reset / beat-stall burst completion, and
 *                            stale-read drain
 *   5. mp_soc_xbar         : Integrated SoC interconnect top
 *
 * Master Burst Interface Contracts (m10):
 *   - S0 (Lumiere GPU, 512-bit): 64-byte beats (awsize/arsize=3'd6), 64-byte aligned addresses,
 *     INCR bursts of 1..128 beats (awlen/arlen[7]==0) targeting DDR4 (0x8000_0000..0xBFFF_FFFF).
 *   - S1 (Sukuna CPU DDR4, 128-bit): 16-byte aligned INCR bursts (packed to full-width 256-bit
 *     32-byte beats on m_ddr so DDR4 MIG works with C0.DDR4_AxiNarrowBurst = false).
 *   - S2 (Ethernet DMA, 64-bit): 8-byte aligned INCR bursts (packed to full-width 256-bit
 *     32-byte beats on m_ddr).
 *   - S3 (PCIe RP Inbound DMA, 128-bit): 16-byte aligned INCR bursts (packed to full-width
 *     256-bit 32-byte beats on m_ddr).
 *   - Any S0/S1/S2/S3 access outside 0x0_8000_0000..0x0_BFFF_FFFF returns DECERR (2'b11) without
 *     touching DDR4 MIG.
 *
 * Memory Map (36-bit internal AXI address space):
 *   0x0_0000_0000 - 0x0_0000_FFFF : Unmapped / NULL Guard     -> DECERR (2'b11)
 *   0x0_0001_0000 - 0x0_0001_7FFF : M0 BootROM (32 KiB)
 *   0x0_0002_0000 - 0x0_0002_7FFF : M1 OCM SRAM (32 KiB)
 *   0x0_1000_0000 - 0x0_1000_0FFF : M2 UART0 (NS16550A, 4 KiB)
 *   0x0_1001_0000 - 0x0_1001_FFFF : M3 SoC SysRegs (64 KiB)
 *   0x0_1002_0000 - 0x0_1002_FFFF : M4 SDIO Controller (64 KiB)
 *   0x0_1004_0000 - 0x0_1004_FFFF : M5 Ethernet MAC (64 KiB)
 *   0x0_1005_0000 - 0x0_1005_FFFF : M7 PCIe RP CSRs (64 KiB; DECERR if ENABLE_PCIERP=0)
 *   0x0_2000_0000 - 0x0_200F_FFFF : M6 Lumiere GPU BAR0 (1 MiB)
 *   0x0_3000_0000 - 0x0_3FFF_FFFF : M8 PCIe ECAM (256 MiB; DECERR if ENABLE_PCIERP=0)
 *   0x0_4000_0000 - 0x0_5FFF_FFFF : PCIe 32-bit MMIO (512 MiB; 128b AXI4; DECERR if ENABLE_PCIERP=0)
 *   0x0_8000_0000 - 0x0_BFFF_FFFF : DDR4 MIG UMA (1 GiB, addr[29:0])
 *   0x4_0000_0000 - 0x7_FFFF_FFFF : PCIe 64-bit MMIO (16 GiB; 128b AXI4; DECERR if ENABLE_PCIERP=0)
 */

`timescale 1ns / 1ps
`default_nettype none

/* ============================================================================
 * 1. mp_mmio_demux: 36-bit AXI4-Lite 1-to-9 Decoder + DECERR/SLVERR Guard
 * ============================================================================ */
module mp_mmio_demux #(
	parameter        A_W               = 36,
	parameter [21:0] MMIO_TIMEOUT      = 22'd4096,
	parameter [21:0] PCIE_MMIO_TIMEOUT = 22'd2_000_000,
	parameter        HAS_SLAVE_RST_IN  = 0,
	parameter        ENABLE_PCIERP     = 1,
	parameter        PCIE_ERR_SLVERR   = 0
) (
	input  wire           clk,
	input  wire           rst_n,

	/* Optional active-high per-slave reset status (bit k = 1 -> slave M{k} in reset) */
	input  wire [8:0]     slave_in_rst_i,

	/* Upstream 32-bit AXI4-Lite Slave */
	input  wire [A_W-1:0] s_awaddr,
	input  wire [2:0]     s_awprot,
	input  wire           s_awvalid,
	output wire           s_awready,
	input  wire [31:0]    s_wdata,
	input  wire [3:0]     s_wstrb,
	input  wire           s_wvalid,
	output wire           s_wready,
	output reg  [1:0]     s_bresp,
	output reg            s_bvalid,
	input  wire           s_bready,

	input  wire [A_W-1:0] s_araddr,
	input  wire [2:0]     s_arprot,
	input  wire           s_arvalid,
	output wire           s_arready,
	output reg  [31:0]    s_rdata,
	output reg  [1:0]     s_rresp,
	output reg            s_rvalid,
	input  wire           s_rready,

	/* M0: BootROM (0x0001_0000, 32 KiB) */
	output wire [14:0]    m0_awaddr,  output wire [2:0] m0_awprot, output wire m0_awvalid, input  wire m0_awready,
	output wire [31:0]    m0_wdata,   output wire [3:0] m0_wstrb,  output wire m0_wvalid,  input  wire m0_wready,
	input  wire [1:0]     m0_bresp,   input  wire       m0_bvalid, output wire m0_bready,
	output wire [14:0]    m0_araddr,  output wire [2:0] m0_arprot, output wire m0_arvalid, input  wire m0_arready,
	input  wire [31:0]    m0_rdata,   input  wire [1:0] m0_rresp,  input  wire m0_rvalid,  output wire m0_rready,

	/* M1: OCM SRAM (0x0002_0000, 32 KiB) */
	output wire [14:0]    m1_awaddr,  output wire [2:0] m1_awprot, output wire m1_awvalid, input  wire m1_awready,
	output wire [31:0]    m1_wdata,   output wire [3:0] m1_wstrb,  output wire m1_wvalid,  input  wire m1_wready,
	input  wire [1:0]     m1_bresp,   input  wire       m1_bvalid, output wire m1_bready,
	output wire [14:0]    m1_araddr,  output wire [2:0] m1_arprot, output wire m1_arvalid, input  wire m1_arready,
	input  wire [31:0]    m1_rdata,   input  wire [1:0] m1_rresp,  input  wire m1_rvalid,  output wire m1_rready,

	/* M2: UART0 (0x1000_0000, 4 KiB) */
	output wire [11:0]    m2_awaddr,  output wire [2:0] m2_awprot, output wire m2_awvalid, input  wire m2_awready,
	output wire [31:0]    m2_wdata,   output wire [3:0] m2_wstrb,  output wire m2_wvalid,  input  wire m2_wready,
	input  wire [1:0]     m2_bresp,   input  wire       m2_bvalid, output wire m2_bready,
	output wire [11:0]    m2_araddr,  output wire [2:0] m2_arprot, output wire m2_arvalid, input  wire m2_arready,
	input  wire [31:0]    m2_rdata,   input  wire [1:0] m2_rresp,  input  wire m2_rvalid,  output wire m2_rready,

	/* M3: SoC SysRegs (0x1001_0000, 64 KiB) */
	output wire [15:0]    m3_awaddr,  output wire [2:0] m3_awprot, output wire m3_awvalid, input  wire m3_awready,
	output wire [31:0]    m3_wdata,   output wire [3:0] m3_wstrb,  output wire m3_wvalid,  input  wire m3_wready,
	input  wire [1:0]     m3_bresp,   input  wire       m3_bvalid, output wire m3_bready,
	output wire [15:0]    m3_araddr,  output wire [2:0] m3_arprot, output wire m3_arvalid, input  wire m3_arready,
	input  wire [31:0]    m3_rdata,   input  wire [1:0] m3_rresp,  input  wire m3_rvalid,  output wire m3_rready,

	/* M4: SDIO (0x1002_0000, 64 KiB) */
	output wire [15:0]    m4_awaddr,  output wire [2:0] m4_awprot, output wire m4_awvalid, input  wire m4_awready,
	output wire [31:0]    m4_wdata,   output wire [3:0] m4_wstrb,  output wire m4_wvalid,  input  wire m4_wready,
	input  wire [1:0]     m4_bresp,   input  wire       m4_bvalid, output wire m4_bready,
	output wire [15:0]    m4_araddr,  output wire [2:0] m4_arprot, output wire m4_arvalid, input  wire m4_arready,
	input  wire [31:0]    m4_rdata,   input  wire [1:0] m4_rresp,  input  wire m4_rvalid,  output wire m4_rready,

	/* M5: Ethernet MAC (0x1004_0000, 64 KiB) */
	output wire [15:0]    m5_awaddr,  output wire [2:0] m5_awprot, output wire m5_awvalid, input  wire m5_awready,
	output wire [31:0]    m5_wdata,   output wire [3:0] m5_wstrb,  output wire m5_wvalid,  input  wire m5_wready,
	input  wire [1:0]     m5_bresp,   input  wire       m5_bvalid, output wire m5_bready,
	output wire [15:0]    m5_araddr,  output wire [2:0] m5_arprot, output wire m5_arvalid, input  wire m5_arready,
	input  wire [31:0]    m5_rdata,   input  wire [1:0] m5_rresp,  input  wire m5_rvalid,  output wire m5_rready,

	/* M6: Lumiere GPU BAR0 (0x2000_0000, 1 MiB) */
	output wire [19:0]    m6_awaddr,  output wire [2:0] m6_awprot, output wire m6_awvalid, input  wire m6_awready,
	output wire [31:0]    m6_wdata,   output wire [3:0] m6_wstrb,  output wire m6_wvalid,  input  wire m6_wready,
	input  wire [1:0]     m6_bresp,   input  wire       m6_bvalid, output wire m6_bready,
	output wire [19:0]    m6_araddr,  output wire [2:0] m6_arprot, output wire m6_arvalid, input  wire m6_arready,
	input  wire [31:0]    m6_rdata,   input  wire [1:0] m6_rresp,  input  wire m6_rvalid,  output wire m6_rready,

	/* M7: PCIe RP CSRs (0x1005_0000, 64 KiB) */
	output wire [15:0]    m7_awaddr,  output wire [2:0] m7_awprot, output wire m7_awvalid, input  wire m7_awready,
	output wire [31:0]    m7_wdata,   output wire [3:0] m7_wstrb,  output wire m7_wvalid,  input  wire m7_wready,
	input  wire [1:0]     m7_bresp,   input  wire       m7_bvalid, output wire m7_bready,
	output wire [15:0]    m7_araddr,  output wire [2:0] m7_arprot, output wire m7_arvalid, input  wire m7_arready,
	input  wire [31:0]    m7_rdata,   input  wire [1:0] m7_rresp,  input  wire m7_rvalid,  output wire m7_rready,

	/* M8: PCIe ECAM (0x3000_0000, 256 MiB) */
	output wire [27:0]    m8_awaddr,  output wire [2:0] m8_awprot, output wire m8_awvalid, input  wire m8_awready,
	output wire [31:0]    m8_wdata,   output wire [3:0] m8_wstrb,  output wire m8_wvalid,  input  wire m8_wready,
	input  wire [1:0]     m8_bresp,   input  wire       m8_bvalid, output wire m8_bready,
	output wire [27:0]    m8_araddr,  output wire [2:0] m8_arprot, output wire m8_arvalid, input  wire m8_arready,
	input  wire [31:0]    m8_rdata,   input  wire [1:0] m8_rresp,  input  wire m8_rvalid,  output wire m8_rready,

	/* Sticky per-slave timeout fault flags (M0..M8; NOT drain flags) */
	output wire [8:0]     w_fault_o,
	output wire [8:0]     r_fault_o
);
	localparam [3:0] SEL_BOOTROM   = 4'd0;
	localparam [3:0] SEL_OCM       = 4'd1;
	localparam [3:0] SEL_UART      = 4'd2;
	localparam [3:0] SEL_SYSREGS   = 4'd3;
	localparam [3:0] SEL_SDIO      = 4'd4;
	localparam [3:0] SEL_ETH       = 4'd5;
	localparam [3:0] SEL_GPU       = 4'd6;
	localparam [3:0] SEL_PCIE_CSR  = 4'd7;
	localparam [3:0] SEL_PCIE_ECAM = 4'd8;
	localparam [3:0] SEL_DECERR    = 4'd15;

	wire [8:0] slave_in_rst;
	generate
		if (HAS_SLAVE_RST_IN != 0) begin : g_srst
			assign slave_in_rst = slave_in_rst_i;
		end else begin : g_no_srst
			assign slave_in_rst = 9'd0;
			/* verilator lint_off UNUSEDSIGNAL */
			wire unused_srst = &{1'b0, slave_in_rst_i};
			/* verilator lint_on UNUSEDSIGNAL */
		end
	endgenerate

	function [3:0] decode_addr;
		input [A_W-1:12] a;
		begin
			if (a[35:15] == 21'h00_0002)                             /* 0x0_0001_0000 .. 0x0_0001_7FFF */
				decode_addr = SEL_BOOTROM;
			else if (a[35:15] == 21'h00_0004)                        /* 0x0_0002_0000 .. 0x0_0002_7FFF */
				decode_addr = SEL_OCM;
			else if (a[35:12] == 24'h01_0000)                        /* 0x0_1000_0000 .. 0x0_1000_0FFF */
				decode_addr = SEL_UART;
			else if (a[35:16] == 20'h0_1001)                         /* 0x0_1001_0000 .. 0x0_1001_FFFF */
				decode_addr = SEL_SYSREGS;
			else if (a[35:16] == 20'h0_1002)                         /* 0x0_1002_0000 .. 0x0_1002_FFFF */
				decode_addr = SEL_SDIO;
			else if (a[35:16] == 20'h0_1004)                         /* 0x0_1004_0000 .. 0x0_1004_FFFF */
				decode_addr = SEL_ETH;
			else if ((ENABLE_PCIERP != 0) && (a[35:16] == 20'h0_1005)) /* 0x0_1005_0000 .. 0x0_1005_FFFF */
				decode_addr = SEL_PCIE_CSR;
			else if (a[35:20] == 16'h0200)                           /* 0x0_2000_0000 .. 0x0_200F_FFFF */
				decode_addr = SEL_GPU;
			else if ((ENABLE_PCIERP != 0) && (a[35:28] == 8'h03))    /* 0x0_3000_0000 .. 0x0_3FFF_FFFF */
				decode_addr = SEL_PCIE_ECAM;
			else
				decode_addr = SEL_DECERR;
		end
	endfunction

	/* ---------------- Write Channel FSM ---------------- */
	localparam [1:0] W_IDLE = 2'd0;
	localparam [1:0] W_FWD  = 2'd1;
	localparam [1:0] W_WAIT = 2'd2;
	localparam [1:0] W_RESP = 2'd3;

	reg [1:0]     wst_q;
	reg [3:0]     wsel_q;
	reg [A_W-1:0] waddr_q;
	reg [2:0]     wprot_q;
	reg [31:0]    wdata_q;
	reg [3:0]     wstrb_q;
	reg           aw_done_q;
	reg           w_done_q;
	reg           s_aw_cap_q;
	reg           s_w_cap_q;
	reg [21:0]    w_to_cnt_q;
	reg [8:0]     w_drain_q;
	reg [8:0]     w_fault_q;
	reg [8:0]     r_fault_q;
	wire [8:0]    slave_fault = w_fault_q | r_fault_q;
	assign w_fault_o = w_fault_q;
	assign r_fault_o = r_fault_q;

	assign s_awready = (wst_q == W_IDLE) && !s_aw_cap_q;
	assign s_wready  = (wst_q == W_IDLE) && !s_w_cap_q;

	wire saw_fire = s_awvalid && s_awready;
	wire sw_fire  = s_wvalid  && s_wready;

	wire [8:0] m_awready_vec = {m8_awready, m7_awready, m6_awready, m5_awready, m4_awready, m3_awready, m2_awready, m1_awready, m0_awready};
	wire [8:0] m_wready_vec  = {m8_wready,  m7_wready,  m6_wready,  m5_wready,  m4_wready,  m3_wready,  m2_wready,  m1_wready,  m0_wready};
	wire [8:0] m_bvalid_vec  = {m8_bvalid,  m7_bvalid,  m6_bvalid,  m5_bvalid,  m4_bvalid,  m3_bvalid,  m2_bvalid,  m1_bvalid,  m0_bvalid};

	reg [1:0] cur_m_bresp;
	always @(*) begin
		case (wsel_q)
			SEL_BOOTROM:   cur_m_bresp = m0_bresp;
			SEL_OCM:       cur_m_bresp = m1_bresp;
			SEL_UART:      cur_m_bresp = m2_bresp;
			SEL_SYSREGS:   cur_m_bresp = m3_bresp;
			SEL_SDIO:      cur_m_bresp = m4_bresp;
			SEL_ETH:       cur_m_bresp = m5_bresp;
			SEL_GPU:       cur_m_bresp = m6_bresp;
			SEL_PCIE_CSR:  cur_m_bresp = m7_bresp;
			SEL_PCIE_ECAM: cur_m_bresp = m8_bresp;
			default:       cur_m_bresp = 2'b11; /* DECERR */
		endcase
	end

	wire cur_m_awready  = (wsel_q < 4'd9) ? m_awready_vec[wsel_q] : 1'b1;
	wire cur_m_wready   = (wsel_q < 4'd9) ? m_wready_vec[wsel_q]  : 1'b1;
	wire cur_m_bvalid   = (wsel_q < 4'd9) ? m_bvalid_vec[wsel_q]  : 1'b1;
	wire cur_w_in_rst   = (wsel_q < 4'd9) ? slave_in_rst[wsel_q]  : 1'b0;
	wire cur_w_draining = (wsel_q < 4'd9) ? w_drain_q[wsel_q]     : 1'b0;
	wire [21:0] cur_w_timeout = ((wsel_q == SEL_PCIE_CSR) || (wsel_q == SEL_PCIE_ECAM))
		? PCIE_MMIO_TIMEOUT : MMIO_TIMEOUT;

	wire fwd_aw = (wst_q == W_FWD) && !aw_done_q && !cur_w_in_rst && !cur_w_draining;
	wire fwd_w  = (wst_q == W_FWD) && !w_done_q  && !cur_w_in_rst && !cur_w_draining;
	wire fwd_b  = (wst_q == W_WAIT);

	assign m0_awaddr = waddr_q[14:0]; assign m0_awprot = wprot_q; assign m0_awvalid = fwd_aw && (wsel_q == SEL_BOOTROM);
	assign m0_wdata  = wdata_q;       assign m0_wstrb  = wstrb_q; assign m0_wvalid  = fwd_w  && (wsel_q == SEL_BOOTROM);
	assign m0_bready = (fwd_b && (wsel_q == SEL_BOOTROM)) || w_drain_q[0];

	assign m1_awaddr = waddr_q[14:0]; assign m1_awprot = wprot_q; assign m1_awvalid = fwd_aw && (wsel_q == SEL_OCM);
	assign m1_wdata  = wdata_q;       assign m1_wstrb  = wstrb_q; assign m1_wvalid  = fwd_w  && (wsel_q == SEL_OCM);
	assign m1_bready = (fwd_b && (wsel_q == SEL_OCM)) || w_drain_q[1];

	assign m2_awaddr = waddr_q[11:0]; assign m2_awprot = wprot_q; assign m2_awvalid = fwd_aw && (wsel_q == SEL_UART);
	assign m2_wdata  = wdata_q;       assign m2_wstrb  = wstrb_q; assign m2_wvalid  = fwd_w  && (wsel_q == SEL_UART);
	assign m2_bready = (fwd_b && (wsel_q == SEL_UART)) || w_drain_q[2];

	assign m3_awaddr = waddr_q[15:0]; assign m3_awprot = wprot_q; assign m3_awvalid = fwd_aw && (wsel_q == SEL_SYSREGS);
	assign m3_wdata  = wdata_q;       assign m3_wstrb  = wstrb_q; assign m3_wvalid  = fwd_w  && (wsel_q == SEL_SYSREGS);
	assign m3_bready = (fwd_b && (wsel_q == SEL_SYSREGS)) || w_drain_q[3];

	assign m4_awaddr = waddr_q[15:0]; assign m4_awprot = wprot_q; assign m4_awvalid = fwd_aw && (wsel_q == SEL_SDIO);
	assign m4_wdata  = wdata_q;       assign m4_wstrb  = wstrb_q; assign m4_wvalid  = fwd_w  && (wsel_q == SEL_SDIO);
	assign m4_bready = (fwd_b && (wsel_q == SEL_SDIO)) || w_drain_q[4];

	assign m5_awaddr = waddr_q[15:0]; assign m5_awprot = wprot_q; assign m5_awvalid = fwd_aw && (wsel_q == SEL_ETH);
	assign m5_wdata  = wdata_q;       assign m5_wstrb  = wstrb_q; assign m5_wvalid  = fwd_w  && (wsel_q == SEL_ETH);
	assign m5_bready = (fwd_b && (wsel_q == SEL_ETH)) || w_drain_q[5];

	assign m6_awaddr = waddr_q[19:0]; assign m6_awprot = wprot_q; assign m6_awvalid = fwd_aw && (wsel_q == SEL_GPU);
	assign m6_wdata  = wdata_q;       assign m6_wstrb  = wstrb_q; assign m6_wvalid  = fwd_w  && (wsel_q == SEL_GPU);
	assign m6_bready = (fwd_b && (wsel_q == SEL_GPU)) || w_drain_q[6];

	assign m7_awaddr = waddr_q[15:0]; assign m7_awprot = wprot_q; assign m7_awvalid = fwd_aw && (wsel_q == SEL_PCIE_CSR);
	assign m7_wdata  = wdata_q;       assign m7_wstrb  = wstrb_q; assign m7_wvalid  = fwd_w  && (wsel_q == SEL_PCIE_CSR);
	assign m7_bready = (fwd_b && (wsel_q == SEL_PCIE_CSR)) || w_drain_q[7];

	assign m8_awaddr = waddr_q[27:0]; assign m8_awprot = wprot_q; assign m8_awvalid = fwd_aw && (wsel_q == SEL_PCIE_ECAM);
	assign m8_wdata  = wdata_q;       assign m8_wstrb  = wstrb_q; assign m8_wvalid  = fwd_w  && (wsel_q == SEL_PCIE_ECAM);
	assign m8_bready = (fwd_b && (wsel_q == SEL_PCIE_ECAM)) || w_drain_q[8];

	wire [A_W-1:12] eff_waddr_hi    = s_aw_cap_q ? waddr_q[A_W-1:12] : s_awaddr[A_W-1:12];
	wire [3:0]      w_dec_sel       = decode_addr(eff_waddr_hi);
	wire            w_dec_in_rst    = (w_dec_sel < 4'd9) ? slave_in_rst[w_dec_sel] : 1'b0;
	wire            w_dec_fault     = (w_dec_sel < 4'd9) ? slave_fault[w_dec_sel]  : 1'b0;
	wire            w_dec_is_pcie   = (w_dec_sel == SEL_PCIE_CSR) || (w_dec_sel == SEL_PCIE_ECAM);
	wire            cur_w_is_pcie   = (wsel_q == SEL_PCIE_CSR)    || (wsel_q == SEL_PCIE_ECAM);
	wire [1:0]      w_dec_err_bresp = (w_dec_is_pcie && (PCIE_ERR_SLVERR == 0)) ? 2'b00 : 2'b10;
	wire [1:0]      cur_w_err_bresp = (cur_w_is_pcie && (PCIE_ERR_SLVERR == 0)) ? 2'b00 : 2'b10;

	integer wi;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			wst_q      <= W_IDLE;
			wsel_q     <= SEL_DECERR;
			waddr_q    <= {A_W{1'b0}};
			wprot_q    <= 3'd0;
			wdata_q    <= 32'd0;
			wstrb_q    <= 4'd0;
			aw_done_q  <= 1'b0;
			w_done_q   <= 1'b0;
			s_aw_cap_q <= 1'b0;
			s_w_cap_q  <= 1'b0;
			w_to_cnt_q <= 22'd0;
			w_drain_q  <= 9'd0;
			w_fault_q  <= 9'd0;
			s_bvalid   <= 1'b0;
			s_bresp    <= 2'b00;
		end else begin
			/* Drain late B responses from timed-out slaves outside W_WAIT */
			for (wi = 0; wi < 9; wi = wi + 1) begin
				if (slave_in_rst[wi]) begin
					w_drain_q[wi] <= 1'b0;
					w_fault_q[wi] <= 1'b0;
				end else if (w_drain_q[wi] && m_bvalid_vec[wi] && !(fwd_b && (wsel_q == wi[3:0])))
					w_drain_q[wi] <= 1'b0;
			end

			case (wst_q)
				W_IDLE: begin
					if (saw_fire) begin
						waddr_q    <= s_awaddr;
						wprot_q    <= s_awprot;
						s_aw_cap_q <= 1'b1;
					end
					if (sw_fire) begin
						wdata_q   <= s_wdata;
						wstrb_q   <= s_wstrb;
						s_w_cap_q <= 1'b1;
					end
					if ((s_aw_cap_q || saw_fire) && (s_w_cap_q || sw_fire)) begin
						s_aw_cap_q <= 1'b0;
						s_w_cap_q  <= 1'b0;
						wsel_q     <= w_dec_sel;
						aw_done_q  <= 1'b0;
						w_done_q   <= 1'b0;
						w_to_cnt_q <= 22'd0;
						if (w_dec_sel == SEL_DECERR) begin
							s_bvalid <= 1'b1;
							s_bresp  <= 2'b11; /* DECERR */
							wst_q    <= W_RESP;
						end else if (w_dec_in_rst || w_dec_fault) begin
							s_bvalid <= 1'b1;
							s_bresp  <= w_dec_err_bresp; /* target slave in reset or sticky fault */
							wst_q    <= W_RESP;
						end else begin
							wst_q <= W_FWD;
						end
					end
				end

				W_FWD: begin
					if (cur_w_in_rst) begin
						s_bvalid <= 1'b1;
						s_bresp  <= cur_w_err_bresp; /* reset during forward */
						wst_q    <= W_RESP;
					end else begin
						if (!cur_w_draining && !aw_done_q && cur_m_awready)
							aw_done_q <= 1'b1;
						if (!cur_w_draining && !w_done_q && cur_m_wready)
							w_done_q <= 1'b1;
						if (!cur_w_draining && (aw_done_q || cur_m_awready) && (w_done_q || cur_m_wready)) begin
							w_to_cnt_q <= 22'd0;
							wst_q      <= W_WAIT;
						end else if (w_to_cnt_q >= cur_w_timeout) begin
							s_bvalid <= 1'b1;
							s_bresp  <= cur_w_err_bresp; /* slave stalled/unresponsive */
							if (wsel_q < 4'd9) begin
								w_fault_q[wsel_q] <= 1'b1;
								if (aw_done_q || w_done_q)
									w_drain_q[wsel_q] <= 1'b1;
							end
							wst_q    <= W_RESP;
						end else begin
							w_to_cnt_q <= w_to_cnt_q + 22'd1;
						end
					end
				end

				W_WAIT: begin
					if (cur_m_bvalid) begin
						s_bvalid <= 1'b1;
						s_bresp  <= cur_m_bresp;
						wst_q    <= W_RESP;
					end else if (cur_w_in_rst) begin
						s_bvalid <= 1'b1;
						s_bresp  <= cur_w_err_bresp; /* target entered reset */
						wst_q    <= W_RESP;
					end else if (w_to_cnt_q >= cur_w_timeout) begin
						s_bvalid <= 1'b1;
						s_bresp  <= cur_w_err_bresp; /* B response timeout */
						if (wsel_q < 4'd9) begin
							w_drain_q[wsel_q] <= 1'b1;
							w_fault_q[wsel_q] <= 1'b1;
						end
						wst_q    <= W_RESP;
					end else begin
						w_to_cnt_q <= w_to_cnt_q + 22'd1;
					end
				end

				W_RESP: begin
					if (s_bready) begin
						s_bvalid <= 1'b0;
						wst_q    <= W_IDLE;
					end
				end
			endcase
		end
	end

	/* ---------------- Read Channel FSM ---------------- */
	localparam [1:0] R_IDLE = 2'd0;
	localparam [1:0] R_FWD  = 2'd1;
	localparam [1:0] R_WAIT = 2'd2;
	localparam [1:0] R_RESP = 2'd3;

	reg [1:0]  rst_q;
	reg [3:0]  rsel_q;
	reg [27:0] raddr_q;
	reg [2:0]  rprot_q;
	reg [21:0] r_to_cnt_q;
	reg [8:0]  r_drain_q;

	assign s_arready = (rst_q == R_IDLE);

	wire [8:0] m_arready_vec = {m8_arready, m7_arready, m6_arready, m5_arready, m4_arready, m3_arready, m2_arready, m1_arready, m0_arready};
	wire [8:0] m_rvalid_vec  = {m8_rvalid,  m7_rvalid,  m6_rvalid,  m5_rvalid,  m4_rvalid,  m3_rvalid,  m2_rvalid,  m1_rvalid,  m0_rvalid};

	wire cur_m_arready  = (rsel_q < 4'd9) ? m_arready_vec[rsel_q] : 1'b1;
	wire cur_m_rvalid   = (rsel_q < 4'd9) ? m_rvalid_vec[rsel_q]  : 1'b1;
	wire cur_r_in_rst   = (rsel_q < 4'd9) ? slave_in_rst[rsel_q]  : 1'b0;
	wire cur_r_draining = (rsel_q < 4'd9) ? r_drain_q[rsel_q]     : 1'b0;
	wire [21:0] cur_r_timeout = ((rsel_q == SEL_PCIE_CSR) || (rsel_q == SEL_PCIE_ECAM))
		? PCIE_MMIO_TIMEOUT : MMIO_TIMEOUT;

	reg [31:0] cur_m_rdata;
	reg [1:0]  cur_m_rresp;
	always @(*) begin
		case (rsel_q)
			SEL_BOOTROM:   begin cur_m_rdata = m0_rdata; cur_m_rresp = m0_rresp; end
			SEL_OCM:       begin cur_m_rdata = m1_rdata; cur_m_rresp = m1_rresp; end
			SEL_UART:      begin cur_m_rdata = m2_rdata; cur_m_rresp = m2_rresp; end
			SEL_SYSREGS:   begin cur_m_rdata = m3_rdata; cur_m_rresp = m3_rresp; end
			SEL_SDIO:      begin cur_m_rdata = m4_rdata; cur_m_rresp = m4_rresp; end
			SEL_ETH:       begin cur_m_rdata = m5_rdata; cur_m_rresp = m5_rresp; end
			SEL_GPU:       begin cur_m_rdata = m6_rdata; cur_m_rresp = m6_rresp; end
			SEL_PCIE_CSR:  begin cur_m_rdata = m7_rdata; cur_m_rresp = m7_rresp; end
			SEL_PCIE_ECAM: begin cur_m_rdata = m8_rdata; cur_m_rresp = m8_rresp; end
			default:       begin cur_m_rdata = 32'hDEAD_BEEF; cur_m_rresp = 2'b11; end
		endcase
	end

	wire fwd_ar = (rst_q == R_FWD) && !cur_r_in_rst && !cur_r_draining;
	wire fwd_r  = (rst_q == R_WAIT);

	assign m0_araddr = raddr_q[14:0]; assign m0_arprot = rprot_q; assign m0_arvalid = fwd_ar && (rsel_q == SEL_BOOTROM);   assign m0_rready = (fwd_r && (rsel_q == SEL_BOOTROM))   || r_drain_q[0];
	assign m1_araddr = raddr_q[14:0]; assign m1_arprot = rprot_q; assign m1_arvalid = fwd_ar && (rsel_q == SEL_OCM);       assign m1_rready = (fwd_r && (rsel_q == SEL_OCM))       || r_drain_q[1];
	assign m2_araddr = raddr_q[11:0]; assign m2_arprot = rprot_q; assign m2_arvalid = fwd_ar && (rsel_q == SEL_UART);      assign m2_rready = (fwd_r && (rsel_q == SEL_UART))      || r_drain_q[2];
	assign m3_araddr = raddr_q[15:0]; assign m3_arprot = rprot_q; assign m3_arvalid = fwd_ar && (rsel_q == SEL_SYSREGS);   assign m3_rready = (fwd_r && (rsel_q == SEL_SYSREGS))   || r_drain_q[3];
	assign m4_araddr = raddr_q[15:0]; assign m4_arprot = rprot_q; assign m4_arvalid = fwd_ar && (rsel_q == SEL_SDIO);      assign m4_rready = (fwd_r && (rsel_q == SEL_SDIO))      || r_drain_q[4];
	assign m5_araddr = raddr_q[15:0]; assign m5_arprot = rprot_q; assign m5_arvalid = fwd_ar && (rsel_q == SEL_ETH);       assign m5_rready = (fwd_r && (rsel_q == SEL_ETH))       || r_drain_q[5];
	assign m6_araddr = raddr_q[19:0]; assign m6_arprot = rprot_q; assign m6_arvalid = fwd_ar && (rsel_q == SEL_GPU);       assign m6_rready = (fwd_r && (rsel_q == SEL_GPU))       || r_drain_q[6];
	assign m7_araddr = raddr_q[15:0]; assign m7_arprot = rprot_q; assign m7_arvalid = fwd_ar && (rsel_q == SEL_PCIE_CSR);  assign m7_rready = (fwd_r && (rsel_q == SEL_PCIE_CSR))  || r_drain_q[7];
	assign m8_araddr = raddr_q[27:0]; assign m8_arprot = rprot_q; assign m8_arvalid = fwd_ar && (rsel_q == SEL_PCIE_ECAM); assign m8_rready = (fwd_r && (rsel_q == SEL_PCIE_ECAM)) || r_drain_q[8];

	wire [3:0]  r_dec_sel       = decode_addr(s_araddr[A_W-1:12]);
	wire        r_dec_in_rst    = (r_dec_sel < 4'd9) ? slave_in_rst[r_dec_sel] : 1'b0;
	wire        r_dec_fault     = (r_dec_sel < 4'd9) ? slave_fault[r_dec_sel]  : 1'b0;
	wire        r_dec_is_pcie   = (r_dec_sel == SEL_PCIE_CSR) || (r_dec_sel == SEL_PCIE_ECAM);
	wire        cur_r_is_pcie   = (rsel_q == SEL_PCIE_CSR)    || (rsel_q == SEL_PCIE_ECAM);
	wire [1:0]  r_dec_err_rresp = (r_dec_is_pcie && (PCIE_ERR_SLVERR == 0)) ? 2'b00 : 2'b10;
	wire [31:0] r_dec_err_rdata = (r_dec_is_pcie && (PCIE_ERR_SLVERR == 0)) ? 32'hFFFF_FFFF : 32'hDEAD_BEEF;
	wire [1:0]  cur_r_err_rresp = (cur_r_is_pcie && (PCIE_ERR_SLVERR == 0)) ? 2'b00 : 2'b10;
	wire [31:0] cur_r_err_rdata = (cur_r_is_pcie && (PCIE_ERR_SLVERR == 0)) ? 32'hFFFF_FFFF : 32'hDEAD_BEEF;

	integer ri;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rst_q      <= R_IDLE;
			rsel_q     <= SEL_DECERR;
			raddr_q    <= 28'd0;
			rprot_q    <= 3'd0;
			r_to_cnt_q <= 22'd0;
			r_drain_q  <= 9'd0;
			r_fault_q  <= 9'd0;
			s_rvalid   <= 1'b0;
			s_rdata    <= 32'd0;
			s_rresp    <= 2'b00;
		end else begin
			/* Drain late R responses from timed-out slaves outside R_WAIT */
			for (ri = 0; ri < 9; ri = ri + 1) begin
				if (slave_in_rst[ri]) begin
					r_drain_q[ri] <= 1'b0;
					r_fault_q[ri] <= 1'b0;
				end else if (r_drain_q[ri] && m_rvalid_vec[ri] && !(fwd_r && (rsel_q == ri[3:0])))
					r_drain_q[ri] <= 1'b0;
			end

			case (rst_q)
				R_IDLE: begin
					if (s_arvalid) begin
						raddr_q    <= s_araddr[27:0];
						rprot_q    <= s_arprot;
						rsel_q     <= r_dec_sel;
						r_to_cnt_q <= 22'd0;
						if (r_dec_sel == SEL_DECERR) begin
							s_rvalid <= 1'b1;
							s_rdata  <= 32'hDEAD_BEEF;
							s_rresp  <= 2'b11; /* DECERR */
							rst_q    <= R_RESP;
						end else if (r_dec_in_rst || r_dec_fault) begin
							s_rvalid <= 1'b1;
							s_rdata  <= r_dec_err_rdata;
							s_rresp  <= r_dec_err_rresp; /* target slave in reset or sticky fault */
							rst_q    <= R_RESP;
						end else begin
							rst_q <= R_FWD;
						end
					end
				end

				R_FWD: begin
					if (cur_r_in_rst) begin
						s_rvalid <= 1'b1;
						s_rdata  <= cur_r_err_rdata;
						s_rresp  <= cur_r_err_rresp;
						rst_q    <= R_RESP;
					end else if (!cur_r_draining && cur_m_arready) begin
						r_to_cnt_q <= 22'd0;
						rst_q      <= R_WAIT;
					end else if (r_to_cnt_q >= cur_r_timeout) begin
						s_rvalid <= 1'b1;
						s_rdata  <= cur_r_err_rdata;
						s_rresp  <= cur_r_err_rresp; /* AR stalled/unresponsive */
						if (rsel_q < 4'd9)
							r_fault_q[rsel_q] <= 1'b1;
						rst_q    <= R_RESP;
					end else begin
						r_to_cnt_q <= r_to_cnt_q + 22'd1;
					end
				end

				R_WAIT: begin
					if (cur_m_rvalid) begin
						s_rvalid <= 1'b1;
						s_rdata  <= cur_m_rdata;
						s_rresp  <= cur_m_rresp;
						rst_q    <= R_RESP;
					end else if (cur_r_in_rst) begin
						s_rvalid <= 1'b1;
						s_rdata  <= cur_r_err_rdata;
						s_rresp  <= cur_r_err_rresp; /* target entered reset */
						rst_q    <= R_RESP;
					end else if (r_to_cnt_q >= cur_r_timeout) begin
						s_rvalid <= 1'b1;
						s_rdata  <= cur_r_err_rdata;
						s_rresp  <= cur_r_err_rresp; /* R response timeout */
						if (rsel_q < 4'd9) begin
							r_drain_q[rsel_q] <= 1'b1;
							r_fault_q[rsel_q] <= 1'b1;
						end
						rst_q    <= R_RESP;
					end else begin
						r_to_cnt_q <= r_to_cnt_q + 22'd1;
					end
				end

				R_RESP: begin
					if (s_rready) begin
						s_rvalid <= 1'b0;
						rst_q    <= R_IDLE;
					end
				end
			endcase
		end
	end
endmodule

/* ============================================================================
 * 2. mp_axil32_to_gpu64: 32-bit AXI4-Lite -> 64-bit AXI4 for Lumiere GPU BAR0
 * ============================================================================ */
module mp_axil32_to_gpu64 (
	input  wire        clk,
	input  wire        rst_n,

	/* 32-bit AXI4-Lite Slave (1 MiB window, low 17 bits reach GHCI BAR0) */
	input  wire [19:0] s_awaddr,
	input  wire [2:0]  s_awprot,
	input  wire        s_awvalid,
	output wire        s_awready,
	input  wire [31:0] s_wdata,
	input  wire [3:0]  s_wstrb,
	input  wire        s_wvalid,
	output wire        s_wready,
	output wire [1:0]  s_bresp,
	output wire        s_bvalid,
	input  wire        s_bready,

	input  wire [19:0] s_araddr,
	input  wire [2:0]  s_arprot,
	input  wire        s_arvalid,
	output wire        s_arready,
	output wire [31:0] s_rdata,
	output wire [1:0]  s_rresp,
	output wire        s_rvalid,
	input  wire        s_rready,

	/* 64-bit AXI4 Master (to am_axi_cdc -> atg_top.s_*) */
	output wire [16:0] m_awaddr,
	output wire [3:0]  m_awid,
	output wire        m_awvalid,
	input  wire        m_awready,
	output wire [63:0] m_wdata,
	output wire [7:0]  m_wstrb,
	output wire        m_wlast,
	output wire        m_wvalid,
	input  wire        m_wready,
	input  wire [3:0]  m_bid,
	input  wire [1:0]  m_bresp,
	input  wire        m_bvalid,
	output wire        m_bready,

	output wire [16:0] m_araddr,
	output wire [3:0]  m_arid,
	output wire [7:0]  m_arlen,
	output wire        m_arvalid,
	input  wire        m_arready,
	input  wire [63:0] m_rdata,
	input  wire [3:0]  m_rid,
	input  wire [1:0]  m_rresp,
	input  wire        m_rlast,
	input  wire        m_rvalid,
	output wire        m_rready
);
	/* Write lane steering: clear aw_seen_q as soon as W fires (reset/timeout safe) */
	reg aw_lane_hi_q;
	reg aw_seen_q;
	wire aw_fire = s_awvalid && s_awready;
	wire w_fire  = s_wvalid  && s_wready;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			aw_lane_hi_q <= 1'b0;
			aw_seen_q    <= 1'b0;
		end else begin
			if (aw_fire && !w_fire) begin
				aw_lane_hi_q <= s_awaddr[2];
				aw_seen_q    <= 1'b1;
			end else if (w_fire) begin
				aw_seen_q <= 1'b0;
			end
		end
	end

	wire w_hi = aw_fire ? s_awaddr[2] : (aw_seen_q ? aw_lane_hi_q : s_awaddr[2]);

	assign m_awaddr  = {s_awaddr[16:3], 3'b000};
	assign m_awid    = 4'd0;
	assign m_awvalid = s_awvalid;
	assign s_awready = m_awready;

	assign m_wdata   = {s_wdata, s_wdata};
	assign m_wstrb   = w_hi ? {s_wstrb, 4'b0000} : {4'b0000, s_wstrb};
	assign m_wlast   = 1'b1;
	assign m_wvalid  = s_wvalid;
	assign s_wready  = m_wready;

	assign s_bresp   = m_bresp;
	assign s_bvalid  = m_bvalid;
	assign m_bready  = s_bready;

	/* Read lane steering */
	reg ar_lane_hi_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			ar_lane_hi_q <= 1'b0;
		else if (s_arvalid && s_arready)
			ar_lane_hi_q <= s_araddr[2];
	end

	assign m_araddr  = {s_araddr[16:3], 3'b000};
	assign m_arid    = 4'd0;
	assign m_arlen   = 8'd0;
	assign m_arvalid = s_arvalid;
	assign s_arready = m_arready;

	assign s_rdata   = ar_lane_hi_q ? m_rdata[63:32] : m_rdata[31:0];
	assign s_rresp   = m_rresp;
	assign s_rvalid  = m_rvalid;
	assign m_rready  = s_rready;

	/* verilator lint_off UNUSEDSIGNAL */
	wire unused_ok = &{1'b0, s_awaddr[19:17], s_awaddr[1:0], s_awprot,
	                   s_araddr[19:17], s_araddr[1:0], s_arprot, m_bid, m_rid, m_rlast};
	/* verilator lint_on UNUSEDSIGNAL */
endmodule

/* ============================================================================
 * 3. mp_cpu_axi128_split: Route Sukuna 128-bit AXI4 to DDR4 vs PCIe MMIO vs
 *    32-bit AXI4-Lite MMIO
 * ============================================================================ */
module mp_cpu_axi128_split #(
	parameter A_W              = 36,
	parameter ID_W             = 8,
	parameter ENABLE_PCIERP    = 1,
	parameter HAS_SLAVE_RST_IN = 0,
	parameter PCIE_ERR_SLVERR  = 0
) (
	input  wire            clk,
	input  wire            rst_n,

	/* Optional active-high PCIe RP reset status (enabled when HAS_SLAVE_RST_IN=1) */
	input  wire            pcie_in_rst_i,

	/* Slave: Sukuna CPU 128-bit AXI4 */
	input  wire [ID_W-1:0] s_awid,
	input  wire [A_W-1:0]  s_awaddr,
	input  wire [7:0]      s_awlen,
	input  wire [2:0]      s_awsize,
	input  wire [1:0]      s_awburst,
	input  wire [3:0]      s_awcache,
	input  wire [2:0]      s_awprot,
	input  wire            s_awvalid,
	output wire            s_awready,
	input  wire [127:0]    s_wdata,
	input  wire [15:0]     s_wstrb,
	input  wire            s_wlast,
	input  wire            s_wvalid,
	output wire            s_wready,
	output reg  [ID_W-1:0] s_bid,
	output reg  [1:0]      s_bresp,
	output reg             s_bvalid,
	input  wire            s_bready,

	input  wire [ID_W-1:0] s_arid,
	input  wire [A_W-1:0]  s_araddr,
	input  wire [7:0]      s_arlen,
	input  wire [2:0]      s_arsize,
	input  wire [1:0]      s_arburst,
	input  wire [3:0]      s_arcache,
	input  wire [2:0]      s_arprot,
	input  wire            s_arvalid,
	output wire            s_arready,
	output reg  [ID_W-1:0] s_rid,
	output reg  [127:0]    s_rdata,
	output reg  [1:0]      s_rresp,
	output reg             s_rlast,
	output reg             s_rvalid,
	input  wire            s_rready,

	/* Master 0: DDR4 128-bit AXI4 (0x0_8000_0000 .. 0x0_BFFF_FFFF) */
	output wire [ID_W-1:0] ddr_awid,
	output wire [A_W-1:0]  ddr_awaddr,
	output wire [7:0]      ddr_awlen,
	output wire [2:0]      ddr_awsize,
	output wire [1:0]      ddr_awburst,
	output wire [3:0]      ddr_awcache,
	output wire [2:0]      ddr_awprot,
	output wire            ddr_awvalid,
	input  wire            ddr_awready,
	output wire [127:0]    ddr_wdata,
	output wire [15:0]     ddr_wstrb,
	output wire            ddr_wlast,
	output wire            ddr_wvalid,
	input  wire            ddr_wready,
	input  wire [ID_W-1:0] ddr_bid,
	input  wire [1:0]      ddr_bresp,
	input  wire            ddr_bvalid,
	output wire            ddr_bready,

	output wire [ID_W-1:0] ddr_arid,
	output wire [A_W-1:0]  ddr_araddr,
	output wire [7:0]      ddr_arlen,
	output wire [2:0]      ddr_arsize,
	output wire [1:0]      ddr_arburst,
	output wire [3:0]      ddr_arcache,
	output wire [2:0]      ddr_arprot,
	output wire            ddr_arvalid,
	input  wire            ddr_arready,
	input  wire [ID_W-1:0] ddr_rid,
	input  wire [127:0]    ddr_rdata,
	input  wire [1:0]      ddr_rresp,
	input  wire            ddr_rlast,
	input  wire            ddr_rvalid,
	output wire            ddr_rready,

	/* Master 1: MMIO / BootROM / OCM 32-bit AXI4-Lite */
	output reg  [A_W-1:0]  mmio_awaddr,
	output reg  [2:0]      mmio_awprot,
	output reg             mmio_awvalid,
	input  wire            mmio_awready,
	output reg  [31:0]     mmio_wdata,
	output reg  [3:0]      mmio_wstrb,
	output reg             mmio_wvalid,
	input  wire            mmio_wready,
	input  wire [1:0]      mmio_bresp,
	input  wire            mmio_bvalid,
	output wire            mmio_bready,

	output reg  [A_W-1:0]  mmio_araddr,
	output reg  [2:0]      mmio_arprot,
	output reg             mmio_arvalid,
	input  wire            mmio_arready,
	input  wire [31:0]     mmio_rdata,
	input  wire [1:0]      mmio_rresp,
	input  wire            mmio_rvalid,
	output wire            mmio_rready,

	/* Master 2: PCIe Outbound MMIO32/MMIO64 128-bit AXI4
	 *   MMIO32: 0x0_4000_0000 .. 0x0_5FFF_FFFF (512 MiB)
	 *   MMIO64: 0x4_0000_0000 .. 0x7_FFFF_FFFF (16 GiB) */
	output wire [ID_W-1:0] pcie_awid,
	output wire [A_W-1:0]  pcie_awaddr,
	output wire [7:0]      pcie_awlen,
	output wire [2:0]      pcie_awsize,
	output wire [1:0]      pcie_awburst,
	output wire [3:0]      pcie_awcache,
	output wire [2:0]      pcie_awprot,
	output wire            pcie_awvalid,
	input  wire            pcie_awready,
	output wire [127:0]    pcie_wdata,
	output wire [15:0]     pcie_wstrb,
	output wire            pcie_wlast,
	output wire            pcie_wvalid,
	input  wire            pcie_wready,
	input  wire [ID_W-1:0] pcie_bid,
	input  wire [1:0]      pcie_bresp,
	input  wire            pcie_bvalid,
	output wire            pcie_bready,

	output wire [ID_W-1:0] pcie_arid,
	output wire [A_W-1:0]  pcie_araddr,
	output wire [7:0]      pcie_arlen,
	output wire [2:0]      pcie_arsize,
	output wire [1:0]      pcie_arburst,
	output wire [3:0]      pcie_arcache,
	output wire [2:0]      pcie_arprot,
	output wire            pcie_arvalid,
	input  wire            pcie_arready,
	input  wire [ID_W-1:0] pcie_rid,
	input  wire [127:0]    pcie_rdata,
	input  wire [1:0]      pcie_rresp,
	input  wire            pcie_rlast,
	input  wire            pcie_rvalid,
	output wire            pcie_rready
);
	wire pcie_in_rst;
	generate
		if (HAS_SLAVE_RST_IN != 0) begin : g_prst
			assign pcie_in_rst = pcie_in_rst_i;
		end else begin : g_no_prst
			assign pcie_in_rst = 1'b0;
			/* verilator lint_off UNUSEDSIGNAL */
			wire unused_prst = &{1'b0, pcie_in_rst_i};
			/* verilator lint_on UNUSEDSIGNAL */
		end
	endgenerate

	localparam [1:0]   PCIE_RST_RESP  = (PCIE_ERR_SLVERR == 0) ? 2'b00 : 2'b10;
	localparam [127:0] PCIE_RST_RDATA = (PCIE_ERR_SLVERR == 0) ? {4{32'hFFFF_FFFF}} : {4{32'hDEAD_BEEF}};

	/* DDR4 window: 0x0_8000_0000 .. 0x0_BFFF_FFFF */
	/* Uncached DDR4 alias window: 0x8_4000_0000 .. 0x8_7FFF_FFFF (AxCACHE == 4'b0000 only) */
	wire aw_is_ddr_alias = (s_awaddr[35:30] == 6'b10_0001) && (s_awcache == 4'b0000);
	wire ar_is_ddr_alias = (s_araddr[35:30] == 6'b10_0001) && (s_arcache == 4'b0000);
	wire aw_is_ddr       = (s_awaddr[35:30] == 6'b00_0010) || aw_is_ddr_alias;
	wire ar_is_ddr       = (s_araddr[35:30] == 6'b00_0010) || ar_is_ddr_alias;
	/* PCIe Outbound MMIO32 (0x0_4000_0000..0x0_5FFF_FFFF) & MMIO64 (0x4_0000_0000..0x7_FFFF_FFFF) */
	wire aw_is_pcie = (ENABLE_PCIERP != 0) &&
	                  ((s_awaddr[35:29] == 7'b000_0010) || (s_awaddr[35:34] == 2'b01));
	wire ar_is_pcie = (ENABLE_PCIERP != 0) &&
	                  ((s_araddr[35:29] == 7'b000_0010) || (s_araddr[35:34] == 2'b01));

	/* ---------------- Write Path FSM ---------------- */
	localparam [3:0] WS_IDLE       = 4'd0;
	localparam [3:0] WS_DDR_AW     = 4'd1;
	localparam [3:0] WS_DDR_W      = 4'd2;
	localparam [3:0] WS_DDR_B      = 4'd3;
	localparam [3:0] WS_MMIO_W     = 4'd4;
	localparam [3:0] WS_MMIO_ISS   = 4'd5;
	localparam [3:0] WS_MMIO_B     = 4'd6;
	localparam [3:0] WS_RESP       = 4'd7;
	localparam [3:0] WS_PCIE_AW    = 4'd8;
	localparam [3:0] WS_PCIE_W     = 4'd9;
	localparam [3:0] WS_PCIE_B     = 4'd10;
	localparam [3:0] WS_PCIE_RST_W = 4'd11;

	reg [3:0]      ws_q;
	reg [ID_W-1:0] wid_q;
	reg [A_W-1:0]  waddr_q;
	reg [7:0]      wlen_q;
	reg [2:0]      wsize_q;
	reg [1:0]      wburst_q;
	reg [3:0]      wcache_q;
	reg [2:0]      wprot_q;
	reg [127:0]    wbeat_data_q;
	reg [15:0]     wbeat_strb_q;
	reg            wbeat_last_q;
	reg [1:0]      wsub_q;
	reg [1:0]      wsub_end_q;
	reg [1:0]      wresp_acc_q;

	assign s_awready    = (ws_q == WS_IDLE);
	assign s_wready     = (ws_q == WS_DDR_W)  ? ddr_wready  :
	                      (ws_q == WS_PCIE_W) ? (pcie_wready && !pcie_in_rst) :
	                      ((ws_q == WS_MMIO_W) || (ws_q == WS_PCIE_RST_W));
	assign ddr_awid     = wid_q;
	assign ddr_awaddr   = waddr_q;
	assign ddr_awlen    = wlen_q;
	assign ddr_awsize   = wsize_q;
	assign ddr_awburst  = wburst_q;
	assign ddr_awcache  = wcache_q;
	assign ddr_awprot   = wprot_q;
	assign ddr_awvalid  = (ws_q == WS_DDR_AW);
	assign ddr_wdata    = s_wdata;
	assign ddr_wstrb    = s_wstrb;
	assign ddr_wlast    = s_wlast;
	assign ddr_wvalid   = (ws_q == WS_DDR_W) && s_wvalid;
	assign ddr_bready   = (ws_q == WS_DDR_B);
	assign mmio_bready  = (ws_q == WS_MMIO_B);
	assign pcie_awid    = wid_q;
	assign pcie_awaddr  = waddr_q;
	assign pcie_awlen   = wlen_q;
	assign pcie_awsize  = wsize_q;
	assign pcie_awburst = wburst_q;
	assign pcie_awcache = wcache_q;
	assign pcie_awprot  = wprot_q;
	assign pcie_awvalid = (ws_q == WS_PCIE_AW) && !pcie_in_rst;
	assign pcie_wdata   = s_wdata;
	assign pcie_wstrb   = s_wstrb;
	assign pcie_wlast   = s_wlast;
	assign pcie_wvalid  = (ws_q == WS_PCIE_W) && s_wvalid && !pcie_in_rst;
	assign pcie_bready  = (ws_q == WS_PCIE_B);

	function [31:0] pick_w32;
		input [127:0] d;
		input [1:0]   lane;
		begin
			case (lane)
				2'd0: pick_w32 = d[31:0];
				2'd1: pick_w32 = d[63:32];
				2'd2: pick_w32 = d[95:64];
				2'd3: pick_w32 = d[127:96];
			endcase
		end
	endfunction

	function [3:0] pick_s4;
		input [15:0] s;
		input [1:0]  lane;
		begin
			case (lane)
				2'd0: pick_s4 = s[3:0];
				2'd1: pick_s4 = s[7:4];
				2'd2: pick_s4 = s[11:8];
				2'd3: pick_s4 = s[15:12];
			endcase
		end
	endfunction

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ws_q         <= WS_IDLE;
			wid_q        <= {ID_W{1'b0}};
			waddr_q      <= {A_W{1'b0}};
			wlen_q       <= 8'd0;
			wsize_q      <= 3'd0;
			wburst_q     <= 2'd0;
			wcache_q     <= 4'd0;
			wprot_q      <= 3'd0;
			wbeat_data_q <= 128'd0;
			wbeat_strb_q <= 16'd0;
			wbeat_last_q <= 1'b0;
			wsub_q       <= 2'd0;
			wsub_end_q   <= 2'd0;
			wresp_acc_q  <= 2'b00;
			s_bid        <= {ID_W{1'b0}};
			s_bresp      <= 2'b00;
			s_bvalid     <= 1'b0;
			mmio_awaddr  <= {A_W{1'b0}};
			mmio_awprot  <= 3'd0;
			mmio_awvalid <= 1'b0;
			mmio_wdata   <= 32'd0;
			mmio_wstrb   <= 4'd0;
			mmio_wvalid  <= 1'b0;
		end else begin
			case (ws_q)
				WS_IDLE: begin
					if (s_awvalid) begin
						wid_q       <= s_awid;
						waddr_q     <= aw_is_ddr_alias ? {6'b00_0010, s_awaddr[29:0]} : s_awaddr;
						wlen_q      <= s_awlen;
						wsize_q     <= s_awsize;
						wburst_q    <= s_awburst;
						wcache_q    <= s_awcache;
						wprot_q     <= s_awprot;
						wresp_acc_q <= 2'b00;
						if (aw_is_ddr)
							ws_q <= WS_DDR_AW;
						else if (aw_is_pcie)
							ws_q <= pcie_in_rst ? WS_PCIE_RST_W : WS_PCIE_AW;
						else
							ws_q <= WS_MMIO_W;
					end
				end

				WS_PCIE_AW: begin
					if (pcie_in_rst)
						ws_q <= WS_PCIE_RST_W;
					else if (pcie_awready)
						ws_q <= WS_PCIE_W;
				end

				WS_PCIE_W: begin
					if (pcie_in_rst)
						ws_q <= WS_PCIE_RST_W;
					else if (s_wvalid && pcie_wready && s_wlast)
						ws_q <= WS_PCIE_B;
				end

				WS_PCIE_B: begin
					if (pcie_bvalid) begin
						s_bid    <= pcie_bid;
						s_bresp  <= pcie_bresp;
						s_bvalid <= 1'b1;
						ws_q     <= WS_RESP;
					end else if (pcie_in_rst) begin
						s_bid    <= wid_q;
						s_bresp  <= PCIE_RST_RESP; /* PCIe RP in reset */
						s_bvalid <= 1'b1;
						ws_q     <= WS_RESP;
					end
				end

				WS_PCIE_RST_W: begin
					if (s_wvalid && s_wlast) begin
						s_bid    <= wid_q;
						s_bresp  <= PCIE_RST_RESP; /* PCIe RP in reset */
						s_bvalid <= 1'b1;
						ws_q     <= WS_RESP;
					end
				end

				WS_DDR_AW: begin
					if (ddr_awready)
						ws_q <= WS_DDR_W;
				end

				WS_DDR_W: begin
					if (s_wvalid && ddr_wready && s_wlast)
						ws_q <= WS_DDR_B;
				end

				WS_DDR_B: begin
					if (ddr_bvalid) begin
						s_bid    <= ddr_bid;
						s_bresp  <= ddr_bresp;
						s_bvalid <= 1'b1;
						ws_q     <= WS_RESP;
					end
				end

				WS_MMIO_W: begin
					if (s_wvalid) begin
						wbeat_data_q <= s_wdata;
						wbeat_strb_q <= s_wstrb;
						wbeat_last_q <= s_wlast;
						if (wsize_q <= 3'd2) begin
							wsub_q     <= waddr_q[3:2];
							wsub_end_q <= waddr_q[3:2];
						end else if (wsize_q == 3'd3) begin
							wsub_q     <= {waddr_q[3], 1'b0};
							wsub_end_q <= {waddr_q[3], 1'b1};
						end else begin
							wsub_q     <= 2'd0;
							wsub_end_q <= 2'd3;
						end
						ws_q <= WS_MMIO_ISS;
					end
				end

				WS_MMIO_ISS: begin
					if (!mmio_awvalid && !mmio_wvalid) begin
						mmio_awaddr  <= {waddr_q[A_W-1:4], wsub_q, 2'b00};
						mmio_awprot  <= wprot_q;
						mmio_awvalid <= 1'b1;
						mmio_wdata   <= pick_w32(wbeat_data_q, wsub_q);
						mmio_wstrb   <= pick_s4(wbeat_strb_q, wsub_q);
						mmio_wvalid  <= 1'b1;
					end else begin
						if (mmio_awvalid && mmio_awready) mmio_awvalid <= 1'b0;
						if (mmio_wvalid  && mmio_wready)  mmio_wvalid  <= 1'b0;
						if ((!mmio_awvalid || mmio_awready) && (!mmio_wvalid || mmio_wready))
							ws_q <= WS_MMIO_B;
					end
				end

				WS_MMIO_B: begin
					if (mmio_bvalid) begin
						if (mmio_bresp != 2'b00)
							wresp_acc_q <= mmio_bresp;
						if (wsub_q == wsub_end_q) begin
							if (wbeat_last_q) begin
								s_bid    <= wid_q;
								s_bresp  <= (mmio_bresp != 2'b00) ? mmio_bresp : wresp_acc_q;
								s_bvalid <= 1'b1;
								ws_q     <= WS_RESP;
							end else begin
								waddr_q <= waddr_q + {{(A_W-5){1'b0}}, 5'd16};
								ws_q    <= WS_MMIO_W;
							end
						end else begin
							wsub_q <= wsub_q + 2'd1;
							ws_q   <= WS_MMIO_ISS;
						end
					end
				end

				WS_RESP: begin
					if (s_bready) begin
						s_bvalid <= 1'b0;
						ws_q     <= WS_IDLE;
					end
				end

				default: ws_q <= WS_IDLE;
			endcase
		end
	end

	/* ---------------- Read Path FSM ---------------- */
	localparam [3:0] RS_IDLE       = 4'd0;
	localparam [3:0] RS_DDR_AR     = 4'd1;
	localparam [3:0] RS_DDR_R      = 4'd2;
	localparam [3:0] RS_MMIO_AR    = 4'd3;
	localparam [3:0] RS_MMIO_R     = 4'd4;
	localparam [3:0] RS_MMIO_OUT   = 4'd5;
	localparam [3:0] RS_PCIE_AR    = 4'd6;
	localparam [3:0] RS_PCIE_R     = 4'd7;
	localparam [3:0] RS_PCIE_RST_R = 4'd8;

	reg [3:0]      rs_q;
	reg [ID_W-1:0] rid_q;
	reg [A_W-1:0]  raddr_q;
	reg [7:0]      rlen_q;
	reg [2:0]      rsize_q;
	reg [1:0]      rburst_q;
	reg [3:0]      rcache_q;
	reg [2:0]      rprot_q;
	reg [1:0]      rsub_q;
	reg [1:0]      rsub_end_q;
	reg [127:0]    rbeat_q;
	reg [1:0]      rresp_acc_q;

	assign s_arready    = (rs_q == RS_IDLE);
	assign ddr_arid     = rid_q;
	assign ddr_araddr   = raddr_q;
	assign ddr_arlen    = rlen_q;
	assign ddr_arsize   = rsize_q;
	assign ddr_arburst  = rburst_q;
	assign ddr_arcache  = rcache_q;
	assign ddr_arprot   = rprot_q;
	assign ddr_arvalid  = (rs_q == RS_DDR_AR);
	assign ddr_rready   = (rs_q == RS_DDR_R) && (!s_rvalid || s_rready);
	assign mmio_rready  = (rs_q == RS_MMIO_R);
	assign pcie_arid    = rid_q;
	assign pcie_araddr  = raddr_q;
	assign pcie_arlen   = rlen_q;
	assign pcie_arsize  = rsize_q;
	assign pcie_arburst = rburst_q;
	assign pcie_arcache = rcache_q;
	assign pcie_arprot  = rprot_q;
	assign pcie_arvalid = (rs_q == RS_PCIE_AR) && !pcie_in_rst;
	assign pcie_rready  = (rs_q == RS_PCIE_R) && (!s_rvalid || s_rready) && !pcie_in_rst;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rs_q         <= RS_IDLE;
			rid_q        <= {ID_W{1'b0}};
			raddr_q      <= {A_W{1'b0}};
			rlen_q       <= 8'd0;
			rsize_q      <= 3'd0;
			rburst_q     <= 2'd0;
			rcache_q     <= 4'd0;
			rprot_q      <= 3'd0;
			rsub_q       <= 2'd0;
			rsub_end_q   <= 2'd0;
			rbeat_q      <= 128'd0;
			rresp_acc_q  <= 2'b00;
			s_rid        <= {ID_W{1'b0}};
			s_rdata      <= 128'd0;
			s_rresp      <= 2'b00;
			s_rlast      <= 1'b0;
			s_rvalid     <= 1'b0;
			mmio_araddr  <= {A_W{1'b0}};
			mmio_arprot  <= 3'd0;
			mmio_arvalid <= 1'b0;
		end else begin
			if (s_rvalid && s_rready && ((rs_q == RS_DDR_R) || (rs_q == RS_PCIE_R) || (rs_q == RS_PCIE_RST_R)))
				s_rvalid <= 1'b0;

			case (rs_q)
				RS_IDLE: begin
					s_rvalid <= 1'b0;
					if (s_arvalid) begin
						rid_q       <= s_arid;
						raddr_q     <= ar_is_ddr_alias ? {6'b00_0010, s_araddr[29:0]} : s_araddr;
						rlen_q      <= s_arlen;
						rsize_q     <= s_arsize;
						rburst_q    <= s_arburst;
						rcache_q    <= s_arcache;
						rprot_q     <= s_arprot;
						rbeat_q     <= 128'd0;
						rresp_acc_q <= 2'b00;
						if (ar_is_ddr) begin
							rs_q <= RS_DDR_AR;
						end else if (ar_is_pcie) begin
							rs_q <= pcie_in_rst ? RS_PCIE_RST_R : RS_PCIE_AR;
						end else begin
							if (s_arsize <= 3'd2) begin
								rsub_q     <= s_araddr[3:2];
								rsub_end_q <= s_araddr[3:2];
							end else if (s_arsize == 3'd3) begin
								rsub_q     <= {s_araddr[3], 1'b0};
								rsub_end_q <= {s_araddr[3], 1'b1};
							end else begin
								rsub_q     <= 2'd0;
								rsub_end_q <= 2'd3;
							end
							rs_q <= RS_MMIO_AR;
						end
					end
				end

				RS_PCIE_AR: begin
					if (pcie_in_rst)
						rs_q <= RS_PCIE_RST_R;
					else if (pcie_arready)
						rs_q <= RS_PCIE_R;
				end

				RS_PCIE_R: begin
					if (pcie_in_rst) begin
						rs_q <= RS_PCIE_RST_R;
					end else if (pcie_rvalid && pcie_rready) begin
						s_rid    <= pcie_rid;
						s_rdata  <= pcie_rdata;
						s_rresp  <= pcie_rresp;
						s_rlast  <= pcie_rlast;
						s_rvalid <= 1'b1;
						if (pcie_rlast)
							rs_q <= RS_MMIO_OUT; /* Wait for s_rready on last beat */
						else if (rlen_q != 8'd0)
							rlen_q <= rlen_q - 8'd1;
					end
				end

				RS_PCIE_RST_R: begin
					if (!s_rvalid || s_rready) begin
						s_rid    <= rid_q;
						s_rdata  <= PCIE_RST_RDATA;
						s_rresp  <= PCIE_RST_RESP; /* PCIe RP in reset */
						s_rlast  <= (rlen_q == 8'd0);
						s_rvalid <= 1'b1;
						if (rlen_q == 8'd0)
							rs_q <= RS_MMIO_OUT;
						else
							rlen_q <= rlen_q - 8'd1;
					end
				end

				RS_DDR_AR: begin
					if (ddr_arready)
						rs_q <= RS_DDR_R;
				end

				RS_DDR_R: begin
					if (ddr_rvalid && ddr_rready) begin
						s_rid    <= ddr_rid;
						s_rdata  <= ddr_rdata;
						s_rresp  <= ddr_rresp;
						s_rlast  <= ddr_rlast;
						s_rvalid <= 1'b1;
						if (ddr_rlast)
							rs_q <= RS_MMIO_OUT; /* Wait for s_rready on last beat */
					end
				end

				RS_MMIO_AR: begin
					if (!mmio_arvalid) begin
						mmio_araddr  <= {raddr_q[A_W-1:4], rsub_q, 2'b00};
						mmio_arprot  <= rprot_q;
						mmio_arvalid <= 1'b1;
					end else if (mmio_arready) begin
						mmio_arvalid <= 1'b0;
						rs_q         <= RS_MMIO_R;
					end
				end

				RS_MMIO_R: begin
					if (mmio_rvalid) begin
						case (rsub_q)
							2'd0: rbeat_q[31:0]   <= mmio_rdata;
							2'd1: rbeat_q[63:32]  <= mmio_rdata;
							2'd2: rbeat_q[95:64]  <= mmio_rdata;
							2'd3: rbeat_q[127:96] <= mmio_rdata;
						endcase
						if (mmio_rresp != 2'b00)
							rresp_acc_q <= mmio_rresp;
						if (rsub_q == rsub_end_q) begin
							s_rid <= rid_q;
							case (rsub_q)
								2'd0: s_rdata <= {rbeat_q[127:32], mmio_rdata};
								2'd1: s_rdata <= {rbeat_q[127:64], mmio_rdata, rbeat_q[31:0]};
								2'd2: s_rdata <= {rbeat_q[127:96], mmio_rdata, rbeat_q[63:0]};
								2'd3: s_rdata <= {mmio_rdata, rbeat_q[95:0]};
							endcase
							s_rresp  <= (mmio_rresp != 2'b00) ? mmio_rresp : rresp_acc_q;
							s_rlast  <= (rlen_q == 8'd0);
							s_rvalid <= 1'b1;
							rs_q     <= RS_MMIO_OUT;
						end else begin
							rsub_q <= rsub_q + 2'd1;
							rs_q   <= RS_MMIO_AR;
						end
					end
				end

				RS_MMIO_OUT: begin
					if (s_rready) begin
						s_rvalid <= 1'b0;
						if (s_rlast) begin
							rs_q <= RS_IDLE;
						end else begin
							rlen_q      <= rlen_q - 8'd1;
							raddr_q     <= raddr_q + {{(A_W-5){1'b0}}, 5'd16};
							rbeat_q     <= 128'd0;
							rresp_acc_q <= 2'b00;
							rsub_q      <= 2'd0;
							rsub_end_q  <= 2'd3;
							rs_q        <= RS_MMIO_AR;
						end
					end
				end

				default: rs_q <= RS_IDLE;
			endcase
		end
	end
endmodule

/* ============================================================================
 * 4. mp_mem_xbar_256: 4-Master (GPU 512b, CPU 128b, ETH 64b, PCIe 128b) -> 256b DDR4 MIG
 *    - Always emits full-width 256-bit (size=3'b101, 32-byte aligned) bursts to MIG
 *    - Enforces DDR4 window [0x0_8000_0000 .. 0x0_BFFF_FFFF] with DECERR (2'b11)
 *    - Protects MIG against mid-flight master resets / abandoned W bursts:
 *        pads remaining DDR beats with WSTRB=0 and exact WLAST == awlen,
 *        drains remaining DDR R beats without leaking stale data to reset master.
 * ============================================================================ */
module mp_mem_xbar_256 #(
	parameter        A_W              = 36,
	parameter [15:0] W_BEAT_TIMEOUT   = 16'd128,
	parameter        HAS_SLAVE_RST_IN = 0
) (
	input  wire           clk,
	input  wire           rst_n,

	/* Optional active-high master reset status (S0=GPU, S2=ETH, S3=PCIe) */
	input  wire           s0_in_rst_i,
	input  wire           s2_in_rst_i,
	input  wire           s3_in_rst_i,

	/* S0: Lumiere GPU (512-bit AXI4; contract: 64B beats, 64B aligned, len<=127) */
	input  wire           s0_awid,
	input  wire [A_W-1:0] s0_awaddr,
	input  wire [7:0]     s0_awlen,
	input  wire [2:0]     s0_awsize,
	input  wire [1:0]     s0_awburst,
	input  wire [3:0]     s0_awcache,
	input  wire [2:0]     s0_awprot,
	input  wire           s0_awvalid,
	output wire           s0_awready,
	input  wire [511:0]   s0_wdata,
	input  wire [63:0]    s0_wstrb,
	input  wire           s0_wlast,
	input  wire           s0_wvalid,
	output wire           s0_wready,
	output reg            s0_bid,
	output reg  [1:0]     s0_bresp,
	output reg            s0_bvalid,
	input  wire           s0_bready,
	input  wire           s0_arid,
	input  wire [A_W-1:0] s0_araddr,
	input  wire [7:0]     s0_arlen,
	input  wire [2:0]     s0_arsize,
	input  wire [1:0]     s0_arburst,
	input  wire [3:0]     s0_arcache,
	input  wire [2:0]     s0_arprot,
	input  wire           s0_arvalid,
	output wire           s0_arready,
	output reg            s0_rid,
	output reg  [511:0]   s0_rdata,
	output reg  [1:0]     s0_rresp,
	output reg            s0_rlast,
	output reg            s0_rvalid,
	input  wire           s0_rready,

	/* S1: Sukuna CPU DDR4 (128-bit AXI4; contract: 16B aligned INCR bursts) */
	input  wire [7:0]     s1_awid,
	input  wire [A_W-1:0] s1_awaddr,
	input  wire [7:0]     s1_awlen,
	input  wire [2:0]     s1_awsize,
	input  wire [1:0]     s1_awburst,
	input  wire [3:0]     s1_awcache,
	input  wire [2:0]     s1_awprot,
	input  wire           s1_awvalid,
	output wire           s1_awready,
	input  wire [127:0]   s1_wdata,
	input  wire [15:0]    s1_wstrb,
	input  wire           s1_wlast,
	input  wire           s1_wvalid,
	output wire           s1_wready,
	output reg  [7:0]     s1_bid,
	output reg  [1:0]     s1_bresp,
	output reg            s1_bvalid,
	input  wire           s1_bready,
	input  wire [7:0]     s1_arid,
	input  wire [A_W-1:0] s1_araddr,
	input  wire [7:0]     s1_arlen,
	input  wire [2:0]     s1_arsize,
	input  wire [1:0]     s1_arburst,
	input  wire [3:0]     s1_arcache,
	input  wire [2:0]     s1_arprot,
	input  wire           s1_arvalid,
	output wire           s1_arready,
	output reg  [7:0]     s1_rid,
	output reg  [127:0]   s1_rdata,
	output reg  [1:0]     s1_rresp,
	output reg            s1_rlast,
	output reg            s1_rvalid,
	input  wire           s1_rready,

	/* S2: Ethernet DMA (64-bit AXI4; contract: 8B aligned INCR bursts) */
	input  wire [3:0]     s2_awid,
	input  wire [A_W-1:0] s2_awaddr,
	input  wire [7:0]     s2_awlen,
	input  wire [2:0]     s2_awsize,
	input  wire [1:0]     s2_awburst,
	input  wire [3:0]     s2_awcache,
	input  wire [2:0]     s2_awprot,
	input  wire           s2_awvalid,
	output wire           s2_awready,
	input  wire [63:0]    s2_wdata,
	input  wire [7:0]     s2_wstrb,
	input  wire           s2_wlast,
	input  wire           s2_wvalid,
	output wire           s2_wready,
	output reg  [3:0]     s2_bid,
	output reg  [1:0]     s2_bresp,
	output reg            s2_bvalid,
	input  wire           s2_bready,
	input  wire [3:0]     s2_arid,
	input  wire [A_W-1:0] s2_araddr,
	input  wire [7:0]     s2_arlen,
	input  wire [2:0]     s2_arsize,
	input  wire [1:0]     s2_arburst,
	input  wire [3:0]     s2_arcache,
	input  wire [2:0]     s2_arprot,
	input  wire           s2_arvalid,
	output wire           s2_arready,
	output reg  [3:0]     s2_rid,
	output reg  [63:0]    s2_rdata,
	output reg  [1:0]     s2_rresp,
	output reg            s2_rlast,
	output reg            s2_rvalid,
	input  wire           s2_rready,

	/* S3: PCIe RP Inbound DMA (128-bit AXI4; contract: 16B aligned INCR bursts) */
	input  wire [3:0]     s3_awid,
	input  wire [A_W-1:0] s3_awaddr,
	input  wire [7:0]     s3_awlen,
	input  wire [2:0]     s3_awsize,
	input  wire [1:0]     s3_awburst,
	input  wire [3:0]     s3_awcache,
	input  wire [2:0]     s3_awprot,
	input  wire           s3_awvalid,
	output wire           s3_awready,
	input  wire [127:0]   s3_wdata,
	input  wire [15:0]    s3_wstrb,
	input  wire           s3_wlast,
	input  wire           s3_wvalid,
	output wire           s3_wready,
	output reg  [3:0]     s3_bid,
	output reg  [1:0]     s3_bresp,
	output reg            s3_bvalid,
	input  wire           s3_bready,
	input  wire [3:0]     s3_arid,
	input  wire [A_W-1:0] s3_araddr,
	input  wire [7:0]     s3_arlen,
	input  wire [2:0]     s3_arsize,
	input  wire [1:0]     s3_arburst,
	input  wire [3:0]     s3_arcache,
	input  wire [2:0]     s3_arprot,
	input  wire           s3_arvalid,
	output wire           s3_arready,
	output reg  [3:0]     s3_rid,
	output reg  [127:0]   s3_rdata,
	output reg  [1:0]     s3_rresp,
	output reg            s3_rlast,
	output reg            s3_rvalid,
	input  wire           s3_rready,

	/* Master: DDR4 MIG (30-bit addr, 256-bit full-width data, 4-bit ID) */
	output reg  [3:0]     m_awid,
	output reg  [29:0]    m_awaddr,
	output reg  [7:0]     m_awlen,
	output reg  [2:0]     m_awsize,
	output reg  [1:0]     m_awburst,
	output reg  [3:0]     m_awcache,
	output reg  [2:0]     m_awprot,
	output reg            m_awvalid,
	input  wire           m_awready,
	output reg  [255:0]   m_wdata,
	output reg  [31:0]    m_wstrb,
	output reg            m_wlast,
	output reg            m_wvalid,
	input  wire           m_wready,
	input  wire [3:0]     m_bid,
	input  wire [1:0]     m_bresp,
	input  wire           m_bvalid,
	output wire           m_bready,
	output reg  [3:0]     m_arid,
	output reg  [29:0]    m_araddr,
	output reg  [7:0]     m_arlen,
	output reg  [2:0]     m_arsize,
	output reg  [1:0]     m_arburst,
	output reg  [3:0]     m_arcache,
	output reg  [2:0]     m_arprot,
	output reg            m_arvalid,
	input  wire           m_arready,
	input  wire [3:0]     m_rid,
	input  wire [255:0]   m_rdata,
	input  wire [1:0]     m_rresp,
	input  wire           m_rlast,
	input  wire           m_rvalid,
	output wire           m_rready
);
	wire s0_in_rst, s2_in_rst, s3_in_rst;
	generate
		if (HAS_SLAVE_RST_IN != 0) begin : g_mrst
			assign s0_in_rst = s0_in_rst_i;
			assign s2_in_rst = s2_in_rst_i;
			assign s3_in_rst = s3_in_rst_i;
		end else begin : g_no_mrst
			assign s0_in_rst = 1'b0;
			assign s2_in_rst = 1'b0;
			assign s3_in_rst = 1'b0;
			/* verilator lint_off UNUSEDSIGNAL */
			wire unused_mrst = &{1'b0, s0_in_rst_i, s2_in_rst_i, s3_in_rst_i};
			/* verilator lint_on UNUSEDSIGNAL */
		end
	endgenerate

	/* Round-robin helper for 4 requestors */
	function [1:0] rr4;
		input [3:0] req;
		input [1:0] last;
		begin
			case (last)
				2'd0: rr4 = req[1] ? 2'd1 : (req[2] ? 2'd2 : (req[3] ? 2'd3 : 2'd0));
				2'd1: rr4 = req[2] ? 2'd2 : (req[3] ? 2'd3 : (req[0] ? 2'd0 : 2'd1));
				2'd2: rr4 = req[3] ? 2'd3 : (req[0] ? 2'd0 : (req[1] ? 2'd1 : 2'd2));
				default: rr4 = req[0] ? 2'd0 : (req[1] ? 2'd1 : (req[2] ? 2'd2 : 2'd3));
			endcase
		end
	endfunction

	/* DDR4 valid window: 0x0_8000_0000 .. 0x0_BFFF_FFFF */
	wire s0_aw_in_ddr = (s0_awaddr[A_W-1:30] == 6'b00_0010);
	wire s1_aw_in_ddr = (s1_awaddr[A_W-1:30] == 6'b00_0010);
	wire s2_aw_in_ddr = (s2_awaddr[A_W-1:30] == 6'b00_0010);
	wire s3_aw_in_ddr = (s3_awaddr[A_W-1:30] == 6'b00_0010);
	wire s0_ar_in_ddr = (s0_araddr[A_W-1:30] == 6'b00_0010);
	wire s1_ar_in_ddr = (s1_araddr[A_W-1:30] == 6'b00_0010);
	wire s2_ar_in_ddr = (s2_araddr[A_W-1:30] == 6'b00_0010);
	wire s3_ar_in_ddr = (s3_araddr[A_W-1:30] == 6'b00_0010);

	/* Upsized 256-bit DDR burst length calculations (always exact full-width 32B beats) */
	wire [8:0] s1_aw_sum    = {8'd0, s1_awaddr[4]}   + {1'b0, s1_awlen};
	wire [9:0] s2_aw_sum    = {8'd0, s2_awaddr[4:3]} + {2'b0, s2_awlen};
	wire [8:0] s3_aw_sum    = {8'd0, s3_awaddr[4]}   + {1'b0, s3_awlen};
	wire [7:0] s1_aw_ddrlen = s1_aw_sum[8:1];
	wire [7:0] s2_aw_ddrlen = s2_aw_sum[9:2];
	wire [7:0] s3_aw_ddrlen = s3_aw_sum[8:1];

	wire [8:0] s1_ar_sum    = {8'd0, s1_araddr[4]}   + {1'b0, s1_arlen};
	wire [9:0] s2_ar_sum    = {8'd0, s2_araddr[4:3]} + {2'b0, s2_arlen};
	wire [8:0] s3_ar_sum    = {8'd0, s3_araddr[4]}   + {1'b0, s3_arlen};
	wire [7:0] s1_ar_ddrlen = s1_ar_sum[8:1];
	wire [7:0] s2_ar_ddrlen = s2_ar_sum[9:2];
	wire [7:0] s3_ar_ddrlen = s3_ar_sum[8:1];

	/* ---------------- Write Arbiter & Width Adapter ---------------- */
	localparam [3:0] MW_IDLE      = 4'd0;
	localparam [3:0] MW_AW        = 4'd1;
	localparam [3:0] MW_S0_LO     = 4'd2;
	localparam [3:0] MW_S0_HI     = 4'd3;
	localparam [3:0] MW_NARROW    = 4'd4;
	localparam [3:0] MW_B         = 4'd5;
	localparam [3:0] MW_BRESP     = 4'd6;
	localparam [3:0] MW_ABORT_PAD = 4'd7;
	localparam [3:0] MW_DECERR_W  = 4'd8;

	reg [3:0]   mw_q;
	reg [1:0]   w_grant_q;
	reg [1:0]   w_rr_last_q;
	reg [7:0]   w_orig_id_q;
	reg [1:0]   w_lane_q;
	reg [7:0]   w_ddr_rem_q;
	reg [7:0]   w_s_rem_q;
	reg [15:0]  w_to_cnt_q;
	reg         w_aborted_q;
	reg [255:0] w_pack_data_q;
	reg [31:0]  w_pack_strb_q;
	reg [255:0] w_s0_hi_data_q;
	reg [31:0]  w_s0_hi_strb_q;
	reg [3:0]   w_drain_q;
	reg [3:0]   w_drain_b_q;
	reg         w_drain_id0_q;
	reg [7:0]   w_drain_id1_q;
	reg [3:0]   w_drain_id2_q;
	reg [3:0]   w_drain_id3_q;

	wire [3:0] w_port_busy = w_drain_q | w_drain_b_q | {s3_bvalid, s2_bvalid, s1_bvalid, s0_bvalid};
	wire [3:0] w_req       = {(s3_awvalid && !s3_in_rst && !w_port_busy[3]),
	                          (s2_awvalid && !s2_in_rst && !w_port_busy[2]),
	                          (s1_awvalid               && !w_port_busy[1]),
	                          (s0_awvalid && !s0_in_rst && !w_port_busy[0])};
	wire [1:0] w_pick      = rr4(w_req, w_rr_last_q);

	wire w_cur_in_rst = (w_grant_q == 2'd0) ? s0_in_rst :
	                    ((w_grant_q == 2'd2) ? s2_in_rst :
	                    ((w_grant_q == 2'd3) ? s3_in_rst : 1'b0));

	assign s0_awready = (mw_q == MW_IDLE) && (|w_req) && (w_pick == 2'd0);
	assign s1_awready = (mw_q == MW_IDLE) && (|w_req) && (w_pick == 2'd1);
	assign s2_awready = (mw_q == MW_IDLE) && (|w_req) && (w_pick == 2'd2);
	assign s3_awready = (mw_q == MW_IDLE) && (|w_req) && (w_pick == 2'd3);

	wire m_w_can_load    = !m_wvalid || m_wready;
	wire w_not_timed_out = (w_to_cnt_q < W_BEAT_TIMEOUT);

	assign s0_wready = !s0_in_rst && (
		w_drain_q[0] ||
		((mw_q == MW_S0_LO)    && m_w_can_load && w_not_timed_out) ||
		((mw_q == MW_DECERR_W) && (w_grant_q == 2'd0) && w_not_timed_out));
	assign s1_wready =
		w_drain_q[1] ||
		((mw_q == MW_NARROW)   && (w_grant_q == 2'd1) && m_w_can_load && w_not_timed_out) ||
		((mw_q == MW_DECERR_W) && (w_grant_q == 2'd1) && w_not_timed_out);
	assign s2_wready = !s2_in_rst && (
		w_drain_q[2] ||
		((mw_q == MW_NARROW)   && (w_grant_q == 2'd2) && m_w_can_load && w_not_timed_out) ||
		((mw_q == MW_DECERR_W) && (w_grant_q == 2'd2) && w_not_timed_out));
	assign s3_wready = !s3_in_rst && (
		w_drain_q[3] ||
		((mw_q == MW_NARROW)   && (w_grant_q == 2'd3) && m_w_can_load && w_not_timed_out) ||
		((mw_q == MW_DECERR_W) && (w_grant_q == 2'd3) && w_not_timed_out));
	assign m_bready  = (mw_q == MW_B);

	/* Combinational 256-bit write-beat packer for S1 (128b), S2 (64b), and S3 (128b) */
	wire [127:0] s13_wdata = (w_grant_q == 2'd1) ? s1_wdata : s3_wdata;
	wire [15:0]  s13_wstrb = (w_grant_q == 2'd1) ? s1_wstrb : s3_wstrb;
	reg [255:0] s12_next_data;
	reg [31:0]  s12_next_strb;
	always @(*) begin
		s12_next_data = w_pack_data_q;
		s12_next_strb = w_pack_strb_q;
		if ((w_grant_q == 2'd1) || (w_grant_q == 2'd3)) begin
			if (!w_lane_q[0]) begin
				s12_next_data[127:0]   = s13_wdata;
				s12_next_strb[15:0]    = s13_wstrb;
			end else begin
				s12_next_data[255:128] = s13_wdata;
				s12_next_strb[31:16]   = s13_wstrb;
			end
		end else begin
			case (w_lane_q)
				2'd0: begin s12_next_data[63:0]    = s2_wdata; s12_next_strb[7:0]   = s2_wstrb; end
				2'd1: begin s12_next_data[127:64]  = s2_wdata; s12_next_strb[15:8]  = s2_wstrb; end
				2'd2: begin s12_next_data[191:128] = s2_wdata; s12_next_strb[23:16] = s2_wstrb; end
				2'd3: begin s12_next_data[255:192] = s2_wdata; s12_next_strb[31:24] = s2_wstrb; end
			endcase
		end
	end

	wire s1_emit_256 = (w_lane_q[0] == 1'b1) || (w_s_rem_q == 8'd0) || s1_wlast;
	wire s2_emit_256 = (w_lane_q == 2'd3)    || (w_s_rem_q == 8'd0) || s2_wlast;
	wire s3_emit_256 = (w_lane_q[0] == 1'b1) || (w_s_rem_q == 8'd0) || s3_wlast;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			mw_q           <= MW_IDLE;
			w_grant_q      <= 2'd0;
			w_rr_last_q    <= 2'd2;
			w_orig_id_q    <= 8'd0;
			w_lane_q       <= 2'd0;
			w_ddr_rem_q    <= 8'd0;
			w_s_rem_q      <= 8'd0;
			w_to_cnt_q     <= 16'd0;
			w_aborted_q    <= 1'b0;
			w_pack_data_q  <= 256'd0;
			w_pack_strb_q  <= 32'd0;
			w_s0_hi_data_q <= 256'd0;
			w_s0_hi_strb_q <= 32'd0;
			w_drain_q      <= 4'd0;
			w_drain_b_q    <= 4'd0;
			w_drain_id0_q  <= 1'b0;
			w_drain_id1_q  <= 8'd0;
			w_drain_id2_q  <= 4'd0;
			w_drain_id3_q  <= 4'd0;
			m_awid         <= 4'd0;
			m_awaddr       <= 30'd0;
			m_awlen        <= 8'd0;
			m_awsize       <= 3'b101;
			m_awburst      <= 2'b01;
			m_awcache      <= 4'd0;
			m_awprot       <= 3'd0;
			m_awvalid      <= 1'b0;
			m_wdata        <= 256'd0;
			m_wstrb        <= 32'd0;
			m_wlast        <= 1'b0;
			m_wvalid       <= 1'b0;
			s0_bid         <= 1'b0; s0_bresp <= 2'b00; s0_bvalid <= 1'b0;
			s1_bid         <= 8'd0; s1_bresp <= 2'b00; s1_bvalid <= 1'b0;
			s2_bid         <= 4'd0; s2_bresp <= 2'b00; s2_bvalid <= 1'b0;
			s3_bid         <= 4'd0; s3_bresp <= 2'b00; s3_bvalid <= 1'b0;
		end else begin
			if (m_wvalid && m_wready)
				m_wvalid <= 1'b0;

			/* Per-port W drain & synthetic SLVERR B delivery for timed-out live masters */
			if (s0_in_rst) begin
				w_drain_q[0] <= 1'b0;
				if (w_drain_b_q[0]) begin
					w_drain_b_q[0] <= 1'b0;
					s0_bvalid      <= 1'b0;
				end
			end else if (w_drain_q[0] && s0_wvalid && s0_wlast) begin
				w_drain_q[0]   <= 1'b0;
				w_drain_b_q[0] <= 1'b1;
				s0_bid         <= w_drain_id0_q;
				s0_bresp       <= 2'b10; /* SLVERR: write beat timeout */
				s0_bvalid      <= 1'b1;
			end else if (w_drain_b_q[0] && s0_bvalid && s0_bready) begin
				w_drain_b_q[0] <= 1'b0;
				s0_bvalid      <= 1'b0;
			end

			if (w_drain_q[1] && s1_wvalid && s1_wlast) begin
				w_drain_q[1]   <= 1'b0;
				w_drain_b_q[1] <= 1'b1;
				s1_bid         <= w_drain_id1_q;
				s1_bresp       <= 2'b10; /* SLVERR: write beat timeout */
				s1_bvalid      <= 1'b1;
			end else if (w_drain_b_q[1] && s1_bvalid && s1_bready) begin
				w_drain_b_q[1] <= 1'b0;
				s1_bvalid      <= 1'b0;
			end

			if (s2_in_rst) begin
				w_drain_q[2] <= 1'b0;
				if (w_drain_b_q[2]) begin
					w_drain_b_q[2] <= 1'b0;
					s2_bvalid      <= 1'b0;
				end
			end else if (w_drain_q[2] && s2_wvalid && s2_wlast) begin
				w_drain_q[2]   <= 1'b0;
				w_drain_b_q[2] <= 1'b1;
				s2_bid         <= w_drain_id2_q;
				s2_bresp       <= 2'b10; /* SLVERR: write beat timeout */
				s2_bvalid      <= 1'b1;
			end else if (w_drain_b_q[2] && s2_bvalid && s2_bready) begin
				w_drain_b_q[2] <= 1'b0;
				s2_bvalid      <= 1'b0;
			end

			if (s3_in_rst) begin
				w_drain_q[3] <= 1'b0;
				if (w_drain_b_q[3]) begin
					w_drain_b_q[3] <= 1'b0;
					s3_bvalid      <= 1'b0;
				end
			end else if (w_drain_q[3] && s3_wvalid && s3_wlast) begin
				w_drain_q[3]   <= 1'b0;
				w_drain_b_q[3] <= 1'b1;
				s3_bid         <= w_drain_id3_q;
				s3_bresp       <= 2'b10; /* SLVERR: write beat timeout */
				s3_bvalid      <= 1'b1;
			end else if (w_drain_b_q[3] && s3_bvalid && s3_bready) begin
				w_drain_b_q[3] <= 1'b0;
				s3_bvalid      <= 1'b0;
			end

			case (mw_q)
				MW_IDLE: begin
					if (|w_req) begin
						w_grant_q     <= w_pick;
						w_rr_last_q   <= w_pick;
						w_to_cnt_q    <= 16'd0;
						w_aborted_q   <= 1'b0;
						w_pack_data_q <= 256'd0;
						w_pack_strb_q <= 32'd0;
						case (w_pick)
							2'd0: begin /* GPU 512b -> 2x 256b beats */
								w_orig_id_q <= {7'd0, s0_awid};
								w_s_rem_q   <= {1'b0, s0_awlen[6:0]};
								if (!s0_aw_in_ddr) begin
									mw_q <= MW_DECERR_W;
								end else begin
									m_awvalid   <= 1'b1;
									m_awid      <= {2'd0, 1'b0, s0_awid};
									m_awaddr    <= {s0_awaddr[29:5], 5'b00000};
									m_awlen     <= {s0_awlen[6:0], 1'b1};
									w_ddr_rem_q <= {s0_awlen[6:0], 1'b1};
									m_awsize    <= 3'b101; /* 32 bytes */
									m_awburst   <= s0_awburst;
									m_awcache   <= s0_awcache;
									m_awprot    <= s0_awprot;
									mw_q        <= MW_AW;
								end
							end
							2'd1: begin /* CPU 128b -> packed 256b full-width beats */
								w_orig_id_q <= s1_awid;
								w_lane_q    <= {1'b0, s1_awaddr[4]};
								w_s_rem_q   <= s1_awlen;
								if (!s1_aw_in_ddr) begin
									mw_q <= MW_DECERR_W;
								end else begin
									m_awvalid   <= 1'b1;
									m_awid      <= {2'd1, s1_awid[1:0]};
									m_awaddr    <= {s1_awaddr[29:5], 5'b00000};
									m_awlen     <= s1_aw_ddrlen;
									w_ddr_rem_q <= s1_aw_ddrlen;
									m_awsize    <= 3'b101; /* 32 bytes */
									m_awburst   <= s1_awburst;
									m_awcache   <= s1_awcache;
									m_awprot    <= s1_awprot;
									mw_q        <= MW_AW;
								end
							end
							2'd2: begin /* ETH DMA 64b -> packed 256b full-width beats */
								w_orig_id_q <= {4'd0, s2_awid};
								w_lane_q    <= s2_awaddr[4:3];
								w_s_rem_q   <= s2_awlen;
								if (!s2_aw_in_ddr) begin
									mw_q <= MW_DECERR_W;
								end else begin
									m_awvalid   <= 1'b1;
									m_awid      <= {2'd2, s2_awid[1:0]};
									m_awaddr    <= {s2_awaddr[29:5], 5'b00000};
									m_awlen     <= s2_aw_ddrlen;
									w_ddr_rem_q <= s2_aw_ddrlen;
									m_awsize    <= 3'b101; /* 32 bytes */
									m_awburst   <= s2_awburst;
									m_awcache   <= s2_awcache;
									m_awprot    <= s2_awprot;
									mw_q        <= MW_AW;
								end
							end
							default: begin /* PCIe Inbound DMA 128b -> packed 256b full-width beats */
								w_orig_id_q <= {4'd0, s3_awid};
								w_lane_q    <= {1'b0, s3_awaddr[4]};
								w_s_rem_q   <= s3_awlen;
								if (!s3_aw_in_ddr) begin
									mw_q <= MW_DECERR_W;
								end else begin
									m_awvalid   <= 1'b1;
									m_awid      <= {2'd3, s3_awid[1:0]};
									m_awaddr    <= {s3_awaddr[29:5], 5'b00000};
									m_awlen     <= s3_aw_ddrlen;
									w_ddr_rem_q <= s3_aw_ddrlen;
									m_awsize    <= 3'b101; /* 32 bytes */
									m_awburst   <= s3_awburst;
									m_awcache   <= s3_awcache;
									m_awprot    <= s3_awprot;
									mw_q        <= MW_AW;
								end
							end
						endcase
					end
				end

				MW_AW: begin
					if (w_cur_in_rst)
						w_aborted_q <= 1'b1;
					if (m_awready) begin
						m_awvalid  <= 1'b0;
						w_to_cnt_q <= 16'd0;
						if (w_aborted_q || w_cur_in_rst)
							mw_q <= MW_ABORT_PAD;
						else
							mw_q <= (w_grant_q == 2'd0) ? MW_S0_LO : MW_NARROW;
					end
				end

				MW_S0_LO: begin
					if (w_cur_in_rst) begin
						w_aborted_q <= 1'b1;
						mw_q        <= MW_ABORT_PAD;
					end else if (w_to_cnt_q >= W_BEAT_TIMEOUT) begin
						w_aborted_q   <= 1'b1;
						w_drain_q[0]  <= 1'b1;
						w_drain_id0_q <= w_orig_id_q[0];
						mw_q          <= MW_ABORT_PAD;
					end else if (s0_wvalid && m_w_can_load) begin
						w_to_cnt_q     <= 16'd0;
						m_wvalid       <= 1'b1;
						m_wdata        <= s0_wdata[255:0];
						m_wstrb        <= s0_wstrb[31:0];
						m_wlast        <= (w_ddr_rem_q == 8'd0);
						w_s0_hi_data_q <= s0_wdata[511:256];
						w_s0_hi_strb_q <= s0_wstrb[63:32];
						if (w_ddr_rem_q == 8'd0) begin
							mw_q <= MW_B;
						end else begin
							w_ddr_rem_q <= w_ddr_rem_q - 8'd1;
							if (s0_wlast && (w_s_rem_q != 8'd0))
								w_s_rem_q <= 8'd0; /* Early wlast: finish HI then pad */
							mw_q <= MW_S0_HI;
						end
					end else if (m_w_can_load) begin
						w_to_cnt_q <= w_to_cnt_q + 16'd1;
					end
				end

				MW_S0_HI: begin
					if (w_cur_in_rst)
						w_aborted_q <= 1'b1;
					if (m_w_can_load) begin
						m_wvalid <= 1'b1;
						m_wdata  <= w_s0_hi_data_q;
						m_wstrb  <= (w_aborted_q || w_cur_in_rst) ? 32'd0 : w_s0_hi_strb_q;
						m_wlast  <= (w_ddr_rem_q == 8'd0);
						if (w_ddr_rem_q == 8'd0) begin
							mw_q <= MW_B;
						end else begin
							w_ddr_rem_q <= w_ddr_rem_q - 8'd1;
							if (w_aborted_q || w_cur_in_rst) begin
								mw_q <= MW_ABORT_PAD;
							end else if (w_s_rem_q == 8'd0) begin
								mw_q <= MW_ABORT_PAD;
							end else begin
								w_s_rem_q  <= w_s_rem_q - 8'd1;
								w_to_cnt_q <= 16'd0;
								mw_q       <= MW_S0_LO;
							end
						end
					end
				end

				MW_NARROW: begin
					if (w_cur_in_rst) begin
						w_aborted_q <= 1'b1;
						mw_q        <= MW_ABORT_PAD;
					end else if (w_to_cnt_q >= W_BEAT_TIMEOUT) begin
						w_aborted_q          <= 1'b1;
						w_drain_q[w_grant_q] <= 1'b1;
						case (w_grant_q)
							2'd1:    w_drain_id1_q <= w_orig_id_q;
							2'd2:    w_drain_id2_q <= w_orig_id_q[3:0];
							default: w_drain_id3_q <= w_orig_id_q[3:0];
						endcase
						mw_q <= MW_ABORT_PAD;
					end else if (w_grant_q == 2'd1) begin
						if (s1_wvalid && m_w_can_load) begin
							w_to_cnt_q <= 16'd0;
							w_lane_q   <= {1'b0, ~w_lane_q[0]};
							if (s1_emit_256) begin
								m_wvalid      <= 1'b1;
								m_wdata       <= s12_next_data;
								m_wstrb       <= s12_next_strb;
								m_wlast       <= (w_ddr_rem_q == 8'd0);
								w_pack_data_q <= 256'd0;
								w_pack_strb_q <= 32'd0;
								if (w_ddr_rem_q == 8'd0) begin
									mw_q <= MW_B;
								end else begin
									w_ddr_rem_q <= w_ddr_rem_q - 8'd1;
									if (s1_wlast || (w_s_rem_q == 8'd0))
										mw_q <= MW_ABORT_PAD;
									else
										w_s_rem_q <= w_s_rem_q - 8'd1;
								end
							end else begin
								w_pack_data_q <= s12_next_data;
								w_pack_strb_q <= s12_next_strb;
								w_s_rem_q     <= w_s_rem_q - 8'd1;
							end
						end else if (m_w_can_load) begin
							w_to_cnt_q <= w_to_cnt_q + 16'd1;
						end
					end else if (w_grant_q == 2'd2) begin
						if (s2_wvalid && m_w_can_load) begin
							w_to_cnt_q <= 16'd0;
							w_lane_q   <= w_lane_q + 2'd1;
							if (s2_emit_256) begin
								m_wvalid      <= 1'b1;
								m_wdata       <= s12_next_data;
								m_wstrb       <= s12_next_strb;
								m_wlast       <= (w_ddr_rem_q == 8'd0);
								w_pack_data_q <= 256'd0;
								w_pack_strb_q <= 32'd0;
								if (w_ddr_rem_q == 8'd0) begin
									mw_q <= MW_B;
								end else begin
									w_ddr_rem_q <= w_ddr_rem_q - 8'd1;
									if (s2_wlast || (w_s_rem_q == 8'd0))
										mw_q <= MW_ABORT_PAD;
									else
										w_s_rem_q <= w_s_rem_q - 8'd1;
								end
							end else begin
								w_pack_data_q <= s12_next_data;
								w_pack_strb_q <= s12_next_strb;
								w_s_rem_q     <= w_s_rem_q - 8'd1;
							end
						end else if (m_w_can_load) begin
							w_to_cnt_q <= w_to_cnt_q + 16'd1;
						end
					end else begin
						if (s3_wvalid && m_w_can_load) begin
							w_to_cnt_q <= 16'd0;
							w_lane_q   <= {1'b0, ~w_lane_q[0]};
							if (s3_emit_256) begin
								m_wvalid      <= 1'b1;
								m_wdata       <= s12_next_data;
								m_wstrb       <= s12_next_strb;
								m_wlast       <= (w_ddr_rem_q == 8'd0);
								w_pack_data_q <= 256'd0;
								w_pack_strb_q <= 32'd0;
								if (w_ddr_rem_q == 8'd0) begin
									mw_q <= MW_B;
								end else begin
									w_ddr_rem_q <= w_ddr_rem_q - 8'd1;
									if (s3_wlast || (w_s_rem_q == 8'd0))
										mw_q <= MW_ABORT_PAD;
									else
										w_s_rem_q <= w_s_rem_q - 8'd1;
								end
							end else begin
								w_pack_data_q <= s12_next_data;
								w_pack_strb_q <= s12_next_strb;
								w_s_rem_q     <= w_s_rem_q - 8'd1;
							end
						end else if (m_w_can_load) begin
							w_to_cnt_q <= w_to_cnt_q + 16'd1;
						end
					end
				end

				MW_ABORT_PAD: begin
					/* Flush any already-accepted partial narrow beat, then pad remaining
					 * DDR beats with WSTRB=0 so MIG always sees exact awlen + wlast. */
					if (w_cur_in_rst)
						w_aborted_q <= 1'b1;
					if (m_w_can_load) begin
						m_wvalid      <= 1'b1;
						m_wdata       <= w_pack_data_q;
						m_wstrb       <= w_pack_strb_q;
						m_wlast       <= (w_ddr_rem_q == 8'd0);
						w_pack_data_q <= 256'd0;
						w_pack_strb_q <= 32'd0;
						if (w_ddr_rem_q == 8'd0)
							mw_q <= MW_B;
						else
							w_ddr_rem_q <= w_ddr_rem_q - 8'd1;
					end
				end

				MW_DECERR_W: begin
					/* Out-of-DDR-range write: drain W beats cleanly and return DECERR;
					 * on beat timeout (live master), hand off to per-port W drain + SLVERR B. */
					if (w_cur_in_rst) begin
						mw_q <= MW_IDLE;
					end else if (w_to_cnt_q >= W_BEAT_TIMEOUT) begin
						w_drain_q[w_grant_q] <= 1'b1;
						case (w_grant_q)
							2'd0:    w_drain_id0_q <= w_orig_id_q[0];
							2'd1:    w_drain_id1_q <= w_orig_id_q;
							2'd2:    w_drain_id2_q <= w_orig_id_q[3:0];
							default: w_drain_id3_q <= w_orig_id_q[3:0];
						endcase
						mw_q <= MW_IDLE;
					end else if ((w_grant_q == 2'd0 && s0_wvalid) ||
					             (w_grant_q == 2'd1 && s1_wvalid) ||
					             (w_grant_q == 2'd2 && s2_wvalid) ||
					             (w_grant_q == 2'd3 && s3_wvalid)) begin
						w_to_cnt_q <= 16'd0;
						if ((w_s_rem_q == 8'd0) ||
						    (w_grant_q == 2'd0 && s0_wlast) ||
						    (w_grant_q == 2'd1 && s1_wlast) ||
						    (w_grant_q == 2'd2 && s2_wlast) ||
						    (w_grant_q == 2'd3 && s3_wlast)) begin
							case (w_grant_q)
								2'd0: begin s0_bid <= w_orig_id_q[0];   s0_bresp <= 2'b11; s0_bvalid <= 1'b1; end
								2'd1: begin s1_bid <= w_orig_id_q;      s1_bresp <= 2'b11; s1_bvalid <= 1'b1; end
								2'd2: begin s2_bid <= w_orig_id_q[3:0]; s2_bresp <= 2'b11; s2_bvalid <= 1'b1; end
								default: begin s3_bid <= w_orig_id_q[3:0]; s3_bresp <= 2'b11; s3_bvalid <= 1'b1; end
							endcase
							mw_q <= MW_BRESP;
						end else begin
							w_s_rem_q <= w_s_rem_q - 8'd1;
						end
					end else begin
						w_to_cnt_q <= w_to_cnt_q + 16'd1;
					end
				end

				MW_B: begin
					if (w_cur_in_rst)
						w_aborted_q <= 1'b1;
					if (m_bvalid) begin
						if (w_aborted_q || w_cur_in_rst) begin
							mw_q <= MW_IDLE;
						end else begin
							case (w_grant_q)
								2'd0: begin s0_bid <= w_orig_id_q[0];   s0_bresp <= m_bresp; s0_bvalid <= 1'b1; end
								2'd1: begin s1_bid <= w_orig_id_q;      s1_bresp <= m_bresp; s1_bvalid <= 1'b1; end
								2'd2: begin s2_bid <= w_orig_id_q[3:0]; s2_bresp <= m_bresp; s2_bvalid <= 1'b1; end
								default: begin s3_bid <= w_orig_id_q[3:0]; s3_bresp <= m_bresp; s3_bvalid <= 1'b1; end
							endcase
							mw_q <= MW_BRESP;
						end
					end
				end

				MW_BRESP: begin
					if (w_cur_in_rst) begin
						case (w_grant_q)
							2'd0: s0_bvalid <= 1'b0;
							2'd2: s2_bvalid <= 1'b0;
							2'd3: s3_bvalid <= 1'b0;
							default: ;
						endcase
						mw_q <= MW_IDLE;
					end else begin
						case (w_grant_q)
							2'd0: if (s0_bready) begin s0_bvalid <= 1'b0; mw_q <= MW_IDLE; end
							2'd1: if (s1_bready) begin s1_bvalid <= 1'b0; mw_q <= MW_IDLE; end
							2'd2: if (s2_bready) begin s2_bvalid <= 1'b0; mw_q <= MW_IDLE; end
							default: if (s3_bready) begin s3_bvalid <= 1'b0; mw_q <= MW_IDLE; end
						endcase
					end
				end

				default: mw_q <= MW_IDLE;
			endcase
		end
	end

	/* ---------------- Read Arbiter & Width Adapter ---------------- */
	localparam [3:0] MR_IDLE         = 4'd0;
	localparam [3:0] MR_AR           = 4'd1;
	localparam [3:0] MR_S0_LO        = 4'd2;
	localparam [3:0] MR_S0_HI        = 4'd3;
	localparam [3:0] MR_NARROW_FETCH = 4'd4;
	localparam [3:0] MR_NARROW_SEND  = 4'd5;
	localparam [3:0] MR_WAIT         = 4'd6;
	localparam [3:0] MR_DRAIN        = 4'd7;
	localparam [3:0] MR_DECERR_R     = 4'd8;

	reg [3:0]   mr_q;
	reg [1:0]   r_grant_q;
	reg [1:0]   r_rr_last_q;
	reg [7:0]   r_orig_id_q;
	reg [1:0]   r_lane_q;
	reg [7:0]   r_s_rem_q;
	reg         r_aborted_q;
	reg [255:0] r_pack_buf_q;
	reg [1:0]   r_pack_resp_q;
	reg         r_pack_ddr_last_q;

	wire [3:0] r_req  = {(s3_arvalid && !s3_in_rst), (s2_arvalid && !s2_in_rst), s1_arvalid, (s0_arvalid && !s0_in_rst)};
	wire [1:0] r_pick = rr4(r_req, r_rr_last_q);

	wire r_cur_in_rst = (r_grant_q == 2'd0) ? s0_in_rst :
	                    ((r_grant_q == 2'd2) ? s2_in_rst :
	                    ((r_grant_q == 2'd3) ? s3_in_rst : 1'b0));

	assign s0_arready = (mr_q == MR_IDLE) && (|r_req) && (r_pick == 2'd0);
	assign s1_arready = (mr_q == MR_IDLE) && (|r_req) && (r_pick == 2'd1);
	assign s2_arready = (mr_q == MR_IDLE) && (|r_req) && (r_pick == 2'd2);
	assign s3_arready = (mr_q == MR_IDLE) && (|r_req) && (r_pick == 2'd3);

	wire s0_r_can = !s0_rvalid || s0_rready;
	wire s1_r_can = !s1_rvalid || s1_rready;
	wire s2_r_can = !s2_rvalid || s2_rready;
	wire s3_r_can = !s3_rvalid || s3_rready;

	assign m_rready = (mr_q == MR_S0_LO) ||
	                  (mr_q == MR_NARROW_FETCH) ||
	                  (mr_q == MR_DRAIN) ||
	                  ((mr_q == MR_S0_HI) && (s0_r_can || r_cur_in_rst));

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			mr_q              <= MR_IDLE;
			r_grant_q         <= 2'd0;
			r_rr_last_q       <= 2'd2;
			r_orig_id_q       <= 8'd0;
			r_lane_q          <= 2'd0;
			r_s_rem_q         <= 8'd0;
			r_aborted_q       <= 1'b0;
			r_pack_buf_q      <= 256'd0;
			r_pack_resp_q     <= 2'b00;
			r_pack_ddr_last_q <= 1'b0;
			m_arid            <= 4'd0;
			m_araddr          <= 30'd0;
			m_arlen           <= 8'd0;
			m_arsize          <= 3'b101;
			m_arburst         <= 2'b01;
			m_arcache         <= 4'd0;
			m_arprot          <= 3'd0;
			m_arvalid         <= 1'b0;
			s0_rid            <= 1'b0; s0_rdata <= 512'd0; s0_rresp <= 2'b00; s0_rlast <= 1'b0; s0_rvalid <= 1'b0;
			s1_rid            <= 8'd0; s1_rdata <= 128'd0; s1_rresp <= 2'b00; s1_rlast <= 1'b0; s1_rvalid <= 1'b0;
			s2_rid            <= 4'd0; s2_rdata <= 64'd0;  s2_rresp <= 2'b00; s2_rlast <= 1'b0; s2_rvalid <= 1'b0;
			s3_rid            <= 4'd0; s3_rdata <= 128'd0; s3_rresp <= 2'b00; s3_rlast <= 1'b0; s3_rvalid <= 1'b0;
		end else begin
			if (s0_rvalid && s0_rready) s0_rvalid <= 1'b0;
			if (s1_rvalid && s1_rready) s1_rvalid <= 1'b0;
			if (s2_rvalid && s2_rready) s2_rvalid <= 1'b0;
			if (s3_rvalid && s3_rready) s3_rvalid <= 1'b0;

			case (mr_q)
				MR_IDLE: begin
					if (|r_req) begin
						r_grant_q   <= r_pick;
						r_rr_last_q <= r_pick;
						r_aborted_q <= 1'b0;
						case (r_pick)
							2'd0: begin /* GPU 512b -> 2x 256b beats */
								r_orig_id_q <= {7'd0, s0_arid};
								r_s_rem_q   <= {1'b0, s0_arlen[6:0]};
								if (!s0_ar_in_ddr) begin
									mr_q <= MR_DECERR_R;
								end else begin
									m_arvalid <= 1'b1;
									m_arid    <= {2'd0, 1'b0, s0_arid};
									m_araddr  <= {s0_araddr[29:5], 5'b00000};
									m_arlen   <= {s0_arlen[6:0], 1'b1};
									m_arsize  <= 3'b101;
									m_arburst <= s0_arburst;
									m_arcache <= s0_arcache;
									m_arprot  <= s0_arprot;
									mr_q      <= MR_AR;
								end
							end
							2'd1: begin /* CPU 128b -> full-width 256b beats */
								r_orig_id_q <= s1_arid;
								r_lane_q    <= {1'b0, s1_araddr[4]};
								r_s_rem_q   <= s1_arlen;
								if (!s1_ar_in_ddr) begin
									mr_q <= MR_DECERR_R;
								end else begin
									m_arvalid <= 1'b1;
									m_arid    <= {2'd1, s1_arid[1:0]};
									m_araddr  <= {s1_araddr[29:5], 5'b00000};
									m_arlen   <= s1_ar_ddrlen;
									m_arsize  <= 3'b101;
									m_arburst <= s1_arburst;
									m_arcache <= s1_arcache;
									m_arprot  <= s1_arprot;
									mr_q      <= MR_AR;
								end
							end
							2'd2: begin /* ETH DMA 64b -> full-width 256b beats */
								r_orig_id_q <= {4'd0, s2_arid};
								r_lane_q    <= s2_araddr[4:3];
								r_s_rem_q   <= s2_arlen;
								if (!s2_ar_in_ddr) begin
									mr_q <= MR_DECERR_R;
								end else begin
									m_arvalid <= 1'b1;
									m_arid    <= {2'd2, s2_arid[1:0]};
									m_araddr  <= {s2_araddr[29:5], 5'b00000};
									m_arlen   <= s2_ar_ddrlen;
									m_arsize  <= 3'b101;
									m_arburst <= s2_arburst;
									m_arcache <= s2_arcache;
									m_arprot  <= s2_arprot;
									mr_q      <= MR_AR;
								end
							end
							default: begin /* PCIe Inbound DMA 128b -> full-width 256b beats */
								r_orig_id_q <= {4'd0, s3_arid};
								r_lane_q    <= {1'b0, s3_araddr[4]};
								r_s_rem_q   <= s3_arlen;
								if (!s3_ar_in_ddr) begin
									mr_q <= MR_DECERR_R;
								end else begin
									m_arvalid <= 1'b1;
									m_arid    <= {2'd3, s3_arid[1:0]};
									m_araddr  <= {s3_araddr[29:5], 5'b00000};
									m_arlen   <= s3_ar_ddrlen;
									m_arsize  <= 3'b101;
									m_arburst <= s3_arburst;
									m_arcache <= s3_arcache;
									m_arprot  <= s3_arprot;
									mr_q      <= MR_AR;
								end
							end
						endcase
					end
				end

				MR_AR: begin
					if (r_cur_in_rst)
						r_aborted_q <= 1'b1;
					if (m_arready) begin
						m_arvalid <= 1'b0;
						if (r_aborted_q || r_cur_in_rst)
							mr_q <= MR_DRAIN;
						else
							mr_q <= (r_grant_q == 2'd0) ? MR_S0_LO : MR_NARROW_FETCH;
					end
				end

				MR_S0_LO: begin
					if (r_cur_in_rst) begin
						s0_rvalid <= 1'b0;
						if (m_rvalid && m_rlast)
							mr_q <= MR_IDLE;
						else
							mr_q <= MR_DRAIN;
					end else if (m_rvalid) begin
						r_pack_buf_q  <= m_rdata;
						r_pack_resp_q <= m_rresp;
						mr_q          <= MR_S0_HI;
					end
				end

				MR_S0_HI: begin
					if (r_cur_in_rst) begin
						s0_rvalid <= 1'b0;
						if (m_rvalid && m_rlast)
							mr_q <= MR_IDLE;
						else
							mr_q <= MR_DRAIN;
					end else if (m_rvalid && s0_r_can) begin
						s0_rid    <= r_orig_id_q[0];
						s0_rdata  <= {m_rdata, r_pack_buf_q};
						s0_rresp  <= (m_rresp != 2'b00) ? m_rresp : r_pack_resp_q;
						s0_rlast  <= m_rlast;
						s0_rvalid <= 1'b1;
						mr_q      <= m_rlast ? MR_WAIT : MR_S0_LO;
					end
				end

				MR_NARROW_FETCH: begin
					if (r_cur_in_rst) begin
						s2_rvalid <= 1'b0;
						s3_rvalid <= 1'b0;
						if (m_rvalid && m_rlast)
							mr_q <= MR_IDLE;
						else
							mr_q <= MR_DRAIN;
					end else if (m_rvalid) begin
						r_pack_buf_q      <= m_rdata;
						r_pack_resp_q     <= m_rresp;
						r_pack_ddr_last_q <= m_rlast;
						mr_q              <= MR_NARROW_SEND;
					end
				end

				MR_NARROW_SEND: begin
					if (r_cur_in_rst) begin
						s2_rvalid <= 1'b0;
						s3_rvalid <= 1'b0;
						mr_q      <= r_pack_ddr_last_q ? MR_IDLE : MR_DRAIN;
					end else if (r_grant_q == 2'd1) begin
						if (s1_r_can) begin
							s1_rid    <= r_orig_id_q;
							s1_rdata  <= r_lane_q[0] ? r_pack_buf_q[255:128] : r_pack_buf_q[127:0];
							s1_rresp  <= r_pack_resp_q;
							s1_rlast  <= (r_s_rem_q == 8'd0);
							s1_rvalid <= 1'b1;
							if (r_s_rem_q == 8'd0) begin
								mr_q <= MR_WAIT;
							end else begin
								r_s_rem_q <= r_s_rem_q - 8'd1;
								if (r_lane_q[0]) begin
									r_lane_q <= 2'd0;
									mr_q     <= MR_NARROW_FETCH;
								end else begin
									r_lane_q <= 2'd1;
								end
							end
						end
					end else if (r_grant_q == 2'd2) begin
						if (s2_r_can) begin
							s2_rid <= r_orig_id_q[3:0];
							case (r_lane_q)
								2'd0: s2_rdata <= r_pack_buf_q[63:0];
								2'd1: s2_rdata <= r_pack_buf_q[127:64];
								2'd2: s2_rdata <= r_pack_buf_q[191:128];
								2'd3: s2_rdata <= r_pack_buf_q[255:192];
							endcase
							s2_rresp  <= r_pack_resp_q;
							s2_rlast  <= (r_s_rem_q == 8'd0);
							s2_rvalid <= 1'b1;
							if (r_s_rem_q == 8'd0) begin
								mr_q <= MR_WAIT;
							end else begin
								r_s_rem_q <= r_s_rem_q - 8'd1;
								if (r_lane_q == 2'd3) begin
									r_lane_q <= 2'd0;
									mr_q     <= MR_NARROW_FETCH;
								end else begin
									r_lane_q <= r_lane_q + 2'd1;
								end
							end
						end
					end else begin
						if (s3_r_can) begin
							s3_rid    <= r_orig_id_q[3:0];
							s3_rdata  <= r_lane_q[0] ? r_pack_buf_q[255:128] : r_pack_buf_q[127:0];
							s3_rresp  <= r_pack_resp_q;
							s3_rlast  <= (r_s_rem_q == 8'd0);
							s3_rvalid <= 1'b1;
							if (r_s_rem_q == 8'd0) begin
								mr_q <= MR_WAIT;
							end else begin
								r_s_rem_q <= r_s_rem_q - 8'd1;
								if (r_lane_q[0]) begin
									r_lane_q <= 2'd0;
									mr_q     <= MR_NARROW_FETCH;
								end else begin
									r_lane_q <= 2'd1;
								end
							end
						end
					end
				end

				MR_DRAIN: begin
					/* Drain remaining DDR4 read beats cleanly without forwarding to reset master */
					s0_rvalid <= 1'b0;
					s2_rvalid <= 1'b0;
					s3_rvalid <= 1'b0;
					if (m_rvalid && m_rlast)
						mr_q <= MR_IDLE;
				end

				MR_DECERR_R: begin
					/* Out-of-DDR-range read: return arlen+1 DECERR beats without touching MIG */
					if (r_cur_in_rst) begin
						s0_rvalid <= 1'b0;
						s2_rvalid <= 1'b0;
						s3_rvalid <= 1'b0;
						mr_q      <= MR_IDLE;
					end else if (r_grant_q == 2'd0 && s0_r_can) begin
						s0_rid    <= r_orig_id_q[0];
						s0_rdata  <= {16{32'hDEAD_BEEF}};
						s0_rresp  <= 2'b11;
						s0_rlast  <= (r_s_rem_q == 8'd0);
						s0_rvalid <= 1'b1;
						if (r_s_rem_q == 8'd0) mr_q <= MR_WAIT;
						else r_s_rem_q <= r_s_rem_q - 8'd1;
					end else if (r_grant_q == 2'd1 && s1_r_can) begin
						s1_rid    <= r_orig_id_q;
						s1_rdata  <= {4{32'hDEAD_BEEF}};
						s1_rresp  <= 2'b11;
						s1_rlast  <= (r_s_rem_q == 8'd0);
						s1_rvalid <= 1'b1;
						if (r_s_rem_q == 8'd0) mr_q <= MR_WAIT;
						else r_s_rem_q <= r_s_rem_q - 8'd1;
					end else if (r_grant_q == 2'd2 && s2_r_can) begin
						s2_rid    <= r_orig_id_q[3:0];
						s2_rdata  <= {2{32'hDEAD_BEEF}};
						s2_rresp  <= 2'b11;
						s2_rlast  <= (r_s_rem_q == 8'd0);
						s2_rvalid <= 1'b1;
						if (r_s_rem_q == 8'd0) mr_q <= MR_WAIT;
						else r_s_rem_q <= r_s_rem_q - 8'd1;
					end else if (r_grant_q == 2'd3 && s3_r_can) begin
						s3_rid    <= r_orig_id_q[3:0];
						s3_rdata  <= {4{32'hDEAD_BEEF}};
						s3_rresp  <= 2'b11;
						s3_rlast  <= (r_s_rem_q == 8'd0);
						s3_rvalid <= 1'b1;
						if (r_s_rem_q == 8'd0) mr_q <= MR_WAIT;
						else r_s_rem_q <= r_s_rem_q - 8'd1;
					end
				end

				MR_WAIT: begin
					if (r_cur_in_rst) begin
						s0_rvalid <= 1'b0;
						s2_rvalid <= 1'b0;
						s3_rvalid <= 1'b0;
						mr_q      <= MR_IDLE;
					end else if ((r_grant_q == 2'd0 && (!s0_rvalid || s0_rready)) ||
					             (r_grant_q == 2'd1 && (!s1_rvalid || s1_rready)) ||
					             (r_grant_q == 2'd2 && (!s2_rvalid || s2_rready)) ||
					             (r_grant_q == 2'd3 && (!s3_rvalid || s3_rready))) begin
						mr_q <= MR_IDLE;
					end
				end

				default: mr_q <= MR_IDLE;
			endcase
		end
	end

`ifdef SIMULATION
	/* Protocol contract checks (m10): verify S0 GPU 64B-aligned <=128-beat bursts */
	always @(posedge clk) begin
		if (rst_n) begin
			if (s0_awvalid && s0_awready && (s0_awsize != 3'd6 || s0_awlen[7] || s0_awaddr[5:0] != 6'd0))
				$display("WARNING[mp_mem_xbar_256]: S0 GPU AW violates 64B/<=128-beat contract addr=%h len=%0d size=%0d",
				         s0_awaddr, s0_awlen, s0_awsize);
			if (s0_arvalid && s0_arready && (s0_arsize != 3'd6 || s0_arlen[7] || s0_araddr[5:0] != 6'd0))
				$display("WARNING[mp_mem_xbar_256]: S0 GPU AR violates 64B/<=128-beat contract addr=%h len=%0d size=%0d",
				         s0_araddr, s0_arlen, s0_arsize);
		end
	end
`endif

	/* verilator lint_off UNUSEDSIGNAL */
	wire unused_ok = &{1'b0, s0_awaddr[4:0], s0_araddr[4:0], s0_awlen[7], s0_arlen[7],
	                   s0_awsize, s0_arsize, s1_awaddr[3:0], s1_araddr[3:0],
	                   s1_awsize, s1_arsize, s2_awaddr[2:0], s2_araddr[2:0],
	                   s2_awsize, s2_arsize, s3_awaddr[3:0], s3_araddr[3:0],
	                   s3_awsize, s3_arsize, s1_aw_sum[0], s2_aw_sum[1:0], s3_aw_sum[0],
	                   s1_ar_sum[0], s2_ar_sum[1:0], s3_ar_sum[0], m_bid, m_rid};
	/* verilator lint_on UNUSEDSIGNAL */
endmodule

/* ============================================================================
 * 5. mp_soc_xbar: Unified Moonphaser SoC Interconnect Top
 * ============================================================================ */
module mp_soc_xbar #(
	parameter        A_W               = 36,
	parameter [21:0] MMIO_TIMEOUT      = 22'd4096,
	parameter [21:0] PCIE_MMIO_TIMEOUT = 22'd2_000_000,
	parameter [15:0] W_BEAT_TIMEOUT    = 16'd128,
	parameter        HAS_SLAVE_RST_IN  = 0,
	parameter        ENABLE_PCIERP     = 1,
	parameter        PCIE_ERR_SLVERR   = 0
) (
	input  wire           clk,
	input  wire           rst_n,

	/* Optional active-high peripheral/master reset inputs (enabled when HAS_SLAVE_RST_IN=1) */
	input  wire           gpu_in_rst_i,
	input  wire           sdio_in_rst_i,
	input  wire           eth_in_rst_i,
	input  wire           pcie_in_rst_i,

	/* CPU Master (Sukuna RV64G 128-bit AXI4) */
	input  wire [7:0]     s_cpu_awid,
	input  wire [A_W-1:0] s_cpu_awaddr,
	input  wire [7:0]     s_cpu_awlen,
	input  wire [2:0]     s_cpu_awsize,
	input  wire [1:0]     s_cpu_awburst,
	input  wire [3:0]     s_cpu_awcache,
	input  wire [2:0]     s_cpu_awprot,
	input  wire           s_cpu_awvalid,
	output wire           s_cpu_awready,
	input  wire [127:0]   s_cpu_wdata,
	input  wire [15:0]    s_cpu_wstrb,
	input  wire           s_cpu_wlast,
	input  wire           s_cpu_wvalid,
	output wire           s_cpu_wready,
	output wire [7:0]     s_cpu_bid,
	output wire [1:0]     s_cpu_bresp,
	output wire           s_cpu_bvalid,
	input  wire           s_cpu_bready,
	input  wire [7:0]     s_cpu_arid,
	input  wire [A_W-1:0] s_cpu_araddr,
	input  wire [7:0]     s_cpu_arlen,
	input  wire [2:0]     s_cpu_arsize,
	input  wire [1:0]     s_cpu_arburst,
	input  wire [3:0]     s_cpu_arcache,
	input  wire [2:0]     s_cpu_arprot,
	input  wire           s_cpu_arvalid,
	output wire           s_cpu_arready,
	output wire [7:0]     s_cpu_rid,
	output wire [127:0]   s_cpu_rdata,
	output wire [1:0]     s_cpu_rresp,
	output wire           s_cpu_rlast,
	output wire           s_cpu_rvalid,
	input  wire           s_cpu_rready,

	/* GPU Memory Master (Lumiere 512-bit AXI4) */
	input  wire           s_gpu_awid,
	input  wire [A_W-1:0] s_gpu_awaddr,
	input  wire [7:0]     s_gpu_awlen,
	input  wire [2:0]     s_gpu_awsize,
	input  wire [1:0]     s_gpu_awburst,
	input  wire [3:0]     s_gpu_awcache,
	input  wire [2:0]     s_gpu_awprot,
	input  wire           s_gpu_awvalid,
	output wire           s_gpu_awready,
	input  wire [511:0]   s_gpu_wdata,
	input  wire [63:0]    s_gpu_wstrb,
	input  wire           s_gpu_wlast,
	input  wire           s_gpu_wvalid,
	output wire           s_gpu_wready,
	output wire           s_gpu_bid,
	output wire [1:0]     s_gpu_bresp,
	output wire           s_gpu_bvalid,
	input  wire           s_gpu_bready,
	input  wire           s_gpu_arid,
	input  wire [A_W-1:0] s_gpu_araddr,
	input  wire [7:0]     s_gpu_arlen,
	input  wire [2:0]     s_gpu_arsize,
	input  wire [1:0]     s_gpu_arburst,
	input  wire [3:0]     s_gpu_arcache,
	input  wire [2:0]     s_gpu_arprot,
	input  wire           s_gpu_arvalid,
	output wire           s_gpu_arready,
	output wire           s_gpu_rid,
	output wire [511:0]   s_gpu_rdata,
	output wire [1:0]     s_gpu_rresp,
	output wire           s_gpu_rlast,
	output wire           s_gpu_rvalid,
	input  wire           s_gpu_rready,

	/* Ethernet DMA Master (64-bit AXI4) */
	input  wire [3:0]     s_eth_awid,
	input  wire [A_W-1:0] s_eth_awaddr,
	input  wire [7:0]     s_eth_awlen,
	input  wire [2:0]     s_eth_awsize,
	input  wire [1:0]     s_eth_awburst,
	input  wire [3:0]     s_eth_awcache,
	input  wire [2:0]     s_eth_awprot,
	input  wire           s_eth_awvalid,
	output wire           s_eth_awready,
	input  wire [63:0]    s_eth_wdata,
	input  wire [7:0]     s_eth_wstrb,
	input  wire           s_eth_wlast,
	input  wire           s_eth_wvalid,
	output wire           s_eth_wready,
	output wire [3:0]     s_eth_bid,
	output wire [1:0]     s_eth_bresp,
	output wire           s_eth_bvalid,
	input  wire           s_eth_bready,
	input  wire [3:0]     s_eth_arid,
	input  wire [A_W-1:0] s_eth_araddr,
	input  wire [7:0]     s_eth_arlen,
	input  wire [2:0]     s_eth_arsize,
	input  wire [1:0]     s_eth_arburst,
	input  wire [3:0]     s_eth_arcache,
	input  wire [2:0]     s_eth_arprot,
	input  wire           s_eth_arvalid,
	output wire           s_eth_arready,
	output wire [3:0]     s_eth_rid,
	output wire [63:0]    s_eth_rdata,
	output wire [1:0]     s_eth_rresp,
	output wire           s_eth_rlast,
	output wire           s_eth_rvalid,
	input  wire           s_eth_rready,

	/* PCIe RP Inbound DMA Master (128-bit AXI4) */
	input  wire [3:0]     s_pcie_awid,
	input  wire [A_W-1:0] s_pcie_awaddr,
	input  wire [7:0]     s_pcie_awlen,
	input  wire [2:0]     s_pcie_awsize,
	input  wire [1:0]     s_pcie_awburst,
	input  wire [3:0]     s_pcie_awcache,
	input  wire [2:0]     s_pcie_awprot,
	input  wire           s_pcie_awvalid,
	output wire           s_pcie_awready,
	input  wire [127:0]   s_pcie_wdata,
	input  wire [15:0]    s_pcie_wstrb,
	input  wire           s_pcie_wlast,
	input  wire           s_pcie_wvalid,
	output wire           s_pcie_wready,
	output wire [3:0]     s_pcie_bid,
	output wire [1:0]     s_pcie_bresp,
	output wire           s_pcie_bvalid,
	input  wire           s_pcie_bready,
	input  wire [3:0]     s_pcie_arid,
	input  wire [A_W-1:0] s_pcie_araddr,
	input  wire [7:0]     s_pcie_arlen,
	input  wire [2:0]     s_pcie_arsize,
	input  wire [1:0]     s_pcie_arburst,
	input  wire [3:0]     s_pcie_arcache,
	input  wire [2:0]     s_pcie_arprot,
	input  wire           s_pcie_arvalid,
	output wire           s_pcie_arready,
	output wire [3:0]     s_pcie_rid,
	output wire [127:0]   s_pcie_rdata,
	output wire [1:0]     s_pcie_rresp,
	output wire           s_pcie_rlast,
	output wire           s_pcie_rvalid,
	input  wire           s_pcie_rready,

	/* DDR4 MIG Master (30-bit addr, 256-bit data) */
	output wire [3:0]     m_ddr_awid,
	output wire [29:0]    m_ddr_awaddr,
	output wire [7:0]     m_ddr_awlen,
	output wire [2:0]     m_ddr_awsize,
	output wire [1:0]     m_ddr_awburst,
	output wire [3:0]     m_ddr_awcache,
	output wire [2:0]     m_ddr_awprot,
	output wire           m_ddr_awvalid,
	input  wire           m_ddr_awready,
	output wire [255:0]   m_ddr_wdata,
	output wire [31:0]    m_ddr_wstrb,
	output wire           m_ddr_wlast,
	output wire           m_ddr_wvalid,
	input  wire           m_ddr_wready,
	input  wire [3:0]     m_ddr_bid,
	input  wire [1:0]     m_ddr_bresp,
	input  wire           m_ddr_bvalid,
	output wire           m_ddr_bready,
	output wire [3:0]     m_ddr_arid,
	output wire [29:0]    m_ddr_araddr,
	output wire [7:0]     m_ddr_arlen,
	output wire [2:0]     m_ddr_arsize,
	output wire [1:0]     m_ddr_arburst,
	output wire [3:0]     m_ddr_arcache,
	output wire [2:0]     m_ddr_arprot,
	output wire           m_ddr_arvalid,
	input  wire           m_ddr_arready,
	input  wire [3:0]     m_ddr_rid,
	input  wire [255:0]   m_ddr_rdata,
	input  wire [1:0]     m_ddr_rresp,
	input  wire           m_ddr_rlast,
	input  wire           m_ddr_rvalid,
	output wire           m_ddr_rready,

	/* MMIO Peripheral Masters (AXI4-Lite 32-bit) */
	/* M0: BootROM */
	output wire [14:0]    m0_awaddr,  output wire [2:0] m0_awprot, output wire m0_awvalid, input  wire m0_awready,
	output wire [31:0]    m0_wdata,   output wire [3:0] m0_wstrb,  output wire m0_wvalid,  input  wire m0_wready,
	input  wire [1:0]     m0_bresp,   input  wire       m0_bvalid, output wire m0_bready,
	output wire [14:0]    m0_araddr,  output wire [2:0] m0_arprot, output wire m0_arvalid, input  wire m0_arready,
	input  wire [31:0]    m0_rdata,   input  wire [1:0] m0_rresp,  input  wire m0_rvalid,  output wire m0_rready,

	/* M1: OCM SRAM */
	output wire [14:0]    m1_awaddr,  output wire [2:0] m1_awprot, output wire m1_awvalid, input  wire m1_awready,
	output wire [31:0]    m1_wdata,   output wire [3:0] m1_wstrb,  output wire m1_wvalid,  input  wire m1_wready,
	input  wire [1:0]     m1_bresp,   input  wire       m1_bvalid, output wire m1_bready,
	output wire [14:0]    m1_araddr,  output wire [2:0] m1_arprot, output wire m1_arvalid, input  wire m1_arready,
	input  wire [31:0]    m1_rdata,   input  wire [1:0] m1_rresp,  input  wire m1_rvalid,  output wire m1_rready,

	/* M2: UART0 */
	output wire [11:0]    m2_awaddr,  output wire [2:0] m2_awprot, output wire m2_awvalid, input  wire m2_awready,
	output wire [31:0]    m2_wdata,   output wire [3:0] m2_wstrb,  output wire m2_wvalid,  input  wire m2_wready,
	input  wire [1:0]     m2_bresp,   input  wire       m2_bvalid, output wire m2_bready,
	output wire [11:0]    m2_araddr,  output wire [2:0] m2_arprot, output wire m2_arvalid, input  wire m2_arready,
	input  wire [31:0]    m2_rdata,   input  wire [1:0] m2_rresp,  input  wire m2_rvalid,  output wire m2_rready,

	/* M3: SysRegs */
	output wire [15:0]    m3_awaddr,  output wire [2:0] m3_awprot, output wire m3_awvalid, input  wire m3_awready,
	output wire [31:0]    m3_wdata,   output wire [3:0] m3_wstrb,  output wire m3_wvalid,  input  wire m3_wready,
	input  wire [1:0]     m3_bresp,   input  wire       m3_bvalid, output wire m3_bready,
	output wire [15:0]    m3_araddr,  output wire [2:0] m3_arprot, output wire m3_arvalid, input  wire m3_arready,
	input  wire [31:0]    m3_rdata,   input  wire [1:0] m3_rresp,  input  wire m3_rvalid,  output wire m3_rready,

	/* M4: SDIO */
	output wire [15:0]    m4_awaddr,  output wire [2:0] m4_awprot, output wire m4_awvalid, input  wire m4_awready,
	output wire [31:0]    m4_wdata,   output wire [3:0] m4_wstrb,  output wire m4_wvalid,  input  wire m4_wready,
	input  wire [1:0]     m4_bresp,   input  wire       m4_bvalid, output wire m4_bready,
	output wire [15:0]    m4_araddr,  output wire [2:0] m4_arprot, output wire m4_arvalid, input  wire m4_arready,
	input  wire [31:0]    m4_rdata,   input  wire [1:0] m4_rresp,  input  wire m4_rvalid,  output wire m4_rready,

	/* M5: Ethernet MAC */
	output wire [15:0]    m5_awaddr,  output wire [2:0] m5_awprot, output wire m5_awvalid, input  wire m5_awready,
	output wire [31:0]    m5_wdata,   output wire [3:0] m5_wstrb,  output wire m5_wvalid,  input  wire m5_wready,
	input  wire [1:0]     m5_bresp,   input  wire       m5_bvalid, output wire m5_bready,
	output wire [15:0]    m5_araddr,  output wire [2:0] m5_arprot, output wire m5_arvalid, input  wire m5_arready,
	input  wire [31:0]    m5_rdata,   input  wire [1:0] m5_rresp,  input  wire m5_rvalid,  output wire m5_rready,

	/* M6: Lumiere GPU BAR0 (64-bit AXI4 ready for am_axi_cdc -> atg_top.s_*) */
	output wire [16:0]    m_gpu_awaddr,
	output wire [3:0]     m_gpu_awid,
	output wire           m_gpu_awvalid,
	input  wire           m_gpu_awready,
	output wire [63:0]    m_gpu_wdata,
	output wire [7:0]     m_gpu_wstrb,
	output wire           m_gpu_wlast,
	output wire           m_gpu_wvalid,
	input  wire           m_gpu_wready,
	input  wire [3:0]     m_gpu_bid,
	input  wire [1:0]     m_gpu_bresp,
	input  wire           m_gpu_bvalid,
	output wire           m_gpu_bready,
	output wire [16:0]    m_gpu_araddr,
	output wire [3:0]     m_gpu_arid,
	output wire [7:0]     m_gpu_arlen,
	output wire           m_gpu_arvalid,
	input  wire           m_gpu_arready,
	input  wire [63:0]    m_gpu_rdata,
	input  wire [3:0]     m_gpu_rid,
	input  wire [1:0]     m_gpu_rresp,
	input  wire           m_gpu_rlast,
	input  wire           m_gpu_rvalid,
	output wire           m_gpu_rready,

	/* M7: PCIe RP CSRs (0x1005_0000, 64 KiB, AXI4-Lite 32-bit) */
	output wire [15:0]    m7_awaddr,  output wire [2:0] m7_awprot, output wire m7_awvalid, input  wire m7_awready,
	output wire [31:0]    m7_wdata,   output wire [3:0] m7_wstrb,  output wire m7_wvalid,  input  wire m7_wready,
	input  wire [1:0]     m7_bresp,   input  wire       m7_bvalid, output wire m7_bready,
	output wire [15:0]    m7_araddr,  output wire [2:0] m7_arprot, output wire m7_arvalid, input  wire m7_arready,
	input  wire [31:0]    m7_rdata,   input  wire [1:0] m7_rresp,  input  wire m7_rvalid,  output wire m7_rready,

	/* M8: PCIe ECAM (0x3000_0000, 256 MiB, AXI4-Lite 32-bit) */
	output wire [27:0]    m8_awaddr,  output wire [2:0] m8_awprot, output wire m8_awvalid, input  wire m8_awready,
	output wire [31:0]    m8_wdata,   output wire [3:0] m8_wstrb,  output wire m8_wvalid,  input  wire m8_wready,
	input  wire [1:0]     m8_bresp,   input  wire       m8_bvalid, output wire m8_bready,
	output wire [27:0]    m8_araddr,  output wire [2:0] m8_arprot, output wire m8_arvalid, input  wire m8_arready,
	input  wire [31:0]    m8_rdata,   input  wire [1:0] m8_rresp,  input  wire m8_rvalid,  output wire m8_rready,

	/* PCIe Outbound MMIO32/MMIO64 (128-bit AXI4 master -> CDC -> mp_pcie_rp_xcku5p.s_mmio_*) */
	output wire [7:0]     m_pcie_mmio_awid,
	output wire [A_W-1:0] m_pcie_mmio_awaddr,
	output wire [7:0]     m_pcie_mmio_awlen,
	output wire [2:0]     m_pcie_mmio_awsize,
	output wire [1:0]     m_pcie_mmio_awburst,
	output wire [3:0]     m_pcie_mmio_awcache,
	output wire [2:0]     m_pcie_mmio_awprot,
	output wire           m_pcie_mmio_awvalid,
	input  wire           m_pcie_mmio_awready,
	output wire [127:0]   m_pcie_mmio_wdata,
	output wire [15:0]    m_pcie_mmio_wstrb,
	output wire           m_pcie_mmio_wlast,
	output wire           m_pcie_mmio_wvalid,
	input  wire           m_pcie_mmio_wready,
	input  wire [7:0]     m_pcie_mmio_bid,
	input  wire [1:0]     m_pcie_mmio_bresp,
	input  wire           m_pcie_mmio_bvalid,
	output wire           m_pcie_mmio_bready,
	output wire [7:0]     m_pcie_mmio_arid,
	output wire [A_W-1:0] m_pcie_mmio_araddr,
	output wire [7:0]     m_pcie_mmio_arlen,
	output wire [2:0]     m_pcie_mmio_arsize,
	output wire [1:0]     m_pcie_mmio_arburst,
	output wire [3:0]     m_pcie_mmio_arcache,
	output wire [2:0]     m_pcie_mmio_arprot,
	output wire           m_pcie_mmio_arvalid,
	input  wire           m_pcie_mmio_arready,
	input  wire [7:0]     m_pcie_mmio_rid,
	input  wire [127:0]   m_pcie_mmio_rdata,
	input  wire [1:0]     m_pcie_mmio_rresp,
	input  wire           m_pcie_mmio_rlast,
	input  wire           m_pcie_mmio_rvalid,
	output wire           m_pcie_mmio_rready,

	/* Error status & capability outputs -> SysRegs */
	output wire [8:0]     mmio_w_fault_o,
	output wire [8:0]     mmio_r_fault_o,
	output wire           w_drain_cap_o
);
	assign w_drain_cap_o = 1'b1;
	wire gpu_in_rst, sdio_in_rst, eth_in_rst, pcie_in_rst;
	generate
		if (HAS_SLAVE_RST_IN != 0) begin : g_rst_in
			/* Delay deassertion of async-domain resets (GPU, PCIe) by 4 cycles
			 * so downstream CDC FIFO reset synchronizers always deassert first.
			 * Assertion remains immediate. */
			reg [3:0] gpu_rst_rel_q;
			reg [3:0] pcie_rst_rel_q;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					gpu_rst_rel_q  <= 4'b0000;
					pcie_rst_rel_q <= 4'b0000;
				end else begin
					if (gpu_in_rst_i)
						gpu_rst_rel_q <= 4'b0000;
					else
						gpu_rst_rel_q <= {gpu_rst_rel_q[2:0], 1'b1};

					if (pcie_in_rst_i)
						pcie_rst_rel_q <= 4'b0000;
					else
						pcie_rst_rel_q <= {pcie_rst_rel_q[2:0], 1'b1};
				end
			end
			assign gpu_in_rst  = gpu_in_rst_i  || !gpu_rst_rel_q[3];
			assign sdio_in_rst = sdio_in_rst_i;
			assign eth_in_rst  = eth_in_rst_i;
			assign pcie_in_rst = pcie_in_rst_i || !pcie_rst_rel_q[3];
		end else begin : g_no_rst_in
			assign gpu_in_rst  = 1'b0;
			assign sdio_in_rst = 1'b0;
			assign eth_in_rst  = 1'b0;
			assign pcie_in_rst = 1'b0;
			/* verilator lint_off UNUSEDSIGNAL */
			wire unused_rst_in = &{1'b0, gpu_in_rst_i, sdio_in_rst_i, eth_in_rst_i, pcie_in_rst_i};
			/* verilator lint_on UNUSEDSIGNAL */
		end
	endgenerate

	/* Internal CPU -> DDR4 128-bit path */
	wire [7:0]     cd_awid, cd_bid, cd_arid, cd_rid;
	wire [A_W-1:0] cd_awaddr, cd_araddr;
	wire [7:0]     cd_awlen, cd_arlen;
	wire [2:0]     cd_awsize, cd_arsize, cd_awprot, cd_arprot;
	wire [1:0]     cd_awburst, cd_arburst, cd_bresp, cd_rresp;
	wire [3:0]     cd_awcache, cd_arcache;
	wire           cd_awvalid, cd_awready, cd_wlast, cd_wvalid, cd_wready, cd_bvalid, cd_bready;
	wire           cd_arvalid, cd_arready, cd_rlast, cd_rvalid, cd_rready;
	wire [127:0]   cd_wdata, cd_rdata;
	wire [15:0]    cd_wstrb;

	/* Internal CPU -> MMIO 32-bit AXI4-Lite path */
	wire [A_W-1:0] cm_awaddr, cm_araddr;
	wire [2:0]     cm_awprot, cm_arprot;
	wire           cm_awvalid, cm_awready, cm_wvalid, cm_wready, cm_bvalid, cm_bready;
	wire           cm_arvalid, cm_arready, cm_rvalid, cm_rready;
	wire [31:0]    cm_wdata, cm_rdata;
	wire [3:0]     cm_wstrb;
	wire [1:0]     cm_bresp, cm_rresp;

	/* Internal Demux M6 -> GPU 64-bit bridge */
	wire [19:0]    g32_awaddr, g32_araddr;
	wire [2:0]     g32_awprot, g32_arprot;
	wire           g32_awvalid, g32_awready, g32_wvalid, g32_wready, g32_bvalid, g32_bready;
	wire           g32_arvalid, g32_arready, g32_rvalid, g32_rready;
	wire [31:0]    g32_wdata, g32_rdata;
	wire [3:0]     g32_wstrb;
	wire [1:0]     g32_bresp, g32_rresp;

	mp_cpu_axi128_split #(
		.A_W             (A_W),
		.ID_W            (8),
		.ENABLE_PCIERP   (ENABLE_PCIERP),
		.HAS_SLAVE_RST_IN(HAS_SLAVE_RST_IN),
		.PCIE_ERR_SLVERR (PCIE_ERR_SLVERR)
	) u_cpu_split (
		.clk          (clk),          .rst_n        (rst_n),
		.pcie_in_rst_i(pcie_in_rst),
		.s_awid       (s_cpu_awid),   .s_awaddr     (s_cpu_awaddr), .s_awlen      (s_cpu_awlen),
		.s_awsize     (s_cpu_awsize), .s_awburst    (s_cpu_awburst),.s_awcache    (s_cpu_awcache),
		.s_awprot     (s_cpu_awprot), .s_awvalid    (s_cpu_awvalid),.s_awready    (s_cpu_awready),
		.s_wdata      (s_cpu_wdata),  .s_wstrb      (s_cpu_wstrb),  .s_wlast      (s_cpu_wlast),
		.s_wvalid     (s_cpu_wvalid), .s_wready     (s_cpu_wready), .s_bid        (s_cpu_bid),
		.s_bresp      (s_cpu_bresp),  .s_bvalid     (s_cpu_bvalid), .s_bready     (s_cpu_bready),
		.s_arid       (s_cpu_arid),   .s_araddr     (s_cpu_araddr), .s_arlen      (s_cpu_arlen),
		.s_arsize     (s_cpu_arsize), .s_arburst    (s_cpu_arburst),.s_arcache    (s_cpu_arcache),
		.s_arprot     (s_cpu_arprot), .s_arvalid    (s_cpu_arvalid),.s_arready    (s_cpu_arready),
		.s_rid        (s_cpu_rid),    .s_rdata      (s_cpu_rdata),  .s_rresp      (s_cpu_rresp),
		.s_rlast      (s_cpu_rlast),  .s_rvalid     (s_cpu_rvalid), .s_rready     (s_cpu_rready),
		.ddr_awid     (cd_awid),      .ddr_awaddr   (cd_awaddr),    .ddr_awlen    (cd_awlen),
		.ddr_awsize   (cd_awsize),    .ddr_awburst  (cd_awburst),   .ddr_awcache  (cd_awcache),
		.ddr_awprot   (cd_awprot),    .ddr_awvalid  (cd_awvalid),   .ddr_awready  (cd_awready),
		.ddr_wdata    (cd_wdata),     .ddr_wstrb    (cd_wstrb),     .ddr_wlast    (cd_wlast),
		.ddr_wvalid   (cd_wvalid),    .ddr_wready   (cd_wready),    .ddr_bid      (cd_bid),
		.ddr_bresp    (cd_bresp),     .ddr_bvalid   (cd_bvalid),    .ddr_bready   (cd_bready),
		.ddr_arid     (cd_arid),      .ddr_araddr   (cd_araddr),    .ddr_arlen    (cd_arlen),
		.ddr_arsize   (cd_arsize),    .ddr_arburst  (cd_arburst),   .ddr_arcache  (cd_arcache),
		.ddr_arprot   (cd_arprot),    .ddr_arvalid  (cd_arvalid),   .ddr_arready  (cd_arready),
		.ddr_rid      (cd_rid),       .ddr_rdata    (cd_rdata),     .ddr_rresp    (cd_rresp),
		.ddr_rlast    (cd_rlast),     .ddr_rvalid   (cd_rvalid),    .ddr_rready   (cd_rready),
		.mmio_awaddr  (cm_awaddr),    .mmio_awprot  (cm_awprot),    .mmio_awvalid (cm_awvalid),
		.mmio_awready (cm_awready),   .mmio_wdata   (cm_wdata),     .mmio_wstrb   (cm_wstrb),
		.mmio_wvalid  (cm_wvalid),    .mmio_wready  (cm_wready),    .mmio_bresp   (cm_bresp),
		.mmio_bvalid  (cm_bvalid),    .mmio_bready  (cm_bready),    .mmio_araddr  (cm_araddr),
		.mmio_arprot  (cm_arprot),    .mmio_arvalid (cm_arvalid),   .mmio_arready (cm_arready),
		.mmio_rdata   (cm_rdata),     .mmio_rresp   (cm_rresp),     .mmio_rvalid  (cm_rvalid),
		.mmio_rready  (cm_rready),
		.pcie_awid    (m_pcie_mmio_awid),    .pcie_awaddr  (m_pcie_mmio_awaddr),
		.pcie_awlen   (m_pcie_mmio_awlen),   .pcie_awsize  (m_pcie_mmio_awsize),
		.pcie_awburst (m_pcie_mmio_awburst), .pcie_awcache (m_pcie_mmio_awcache),
		.pcie_awprot  (m_pcie_mmio_awprot),  .pcie_awvalid (m_pcie_mmio_awvalid),
		.pcie_awready (m_pcie_mmio_awready), .pcie_wdata   (m_pcie_mmio_wdata),
		.pcie_wstrb   (m_pcie_mmio_wstrb),   .pcie_wlast   (m_pcie_mmio_wlast),
		.pcie_wvalid  (m_pcie_mmio_wvalid),  .pcie_wready  (m_pcie_mmio_wready),
		.pcie_bid     (m_pcie_mmio_bid),     .pcie_bresp   (m_pcie_mmio_bresp),
		.pcie_bvalid  (m_pcie_mmio_bvalid),  .pcie_bready  (m_pcie_mmio_bready),
		.pcie_arid    (m_pcie_mmio_arid),    .pcie_araddr  (m_pcie_mmio_araddr),
		.pcie_arlen   (m_pcie_mmio_arlen),   .pcie_arsize  (m_pcie_mmio_arsize),
		.pcie_arburst (m_pcie_mmio_arburst), .pcie_arcache (m_pcie_mmio_arcache),
		.pcie_arprot  (m_pcie_mmio_arprot),  .pcie_arvalid (m_pcie_mmio_arvalid),
		.pcie_arready (m_pcie_mmio_arready), .pcie_rid     (m_pcie_mmio_rid),
		.pcie_rdata   (m_pcie_mmio_rdata),   .pcie_rresp   (m_pcie_mmio_rresp),
		.pcie_rlast   (m_pcie_mmio_rlast),   .pcie_rvalid  (m_pcie_mmio_rvalid),
		.pcie_rready  (m_pcie_mmio_rready)
	);

	mp_mmio_demux #(
		.A_W              (A_W),
		.MMIO_TIMEOUT     (MMIO_TIMEOUT),
		.PCIE_MMIO_TIMEOUT(PCIE_MMIO_TIMEOUT),
		.HAS_SLAVE_RST_IN (HAS_SLAVE_RST_IN),
		.ENABLE_PCIERP    (ENABLE_PCIERP),
		.PCIE_ERR_SLVERR  (PCIE_ERR_SLVERR)
	) u_mmio_demux (
		.clk           (clk),          .rst_n         (rst_n),
		.slave_in_rst_i({pcie_in_rst, pcie_in_rst, gpu_in_rst, eth_in_rst, sdio_in_rst, 4'b0000}),
		.s_awaddr   (cm_awaddr),   .s_awprot   (cm_awprot),   .s_awvalid  (cm_awvalid), .s_awready  (cm_awready),
		.s_wdata    (cm_wdata),    .s_wstrb    (cm_wstrb),    .s_wvalid   (cm_wvalid),  .s_wready   (cm_wready),
		.s_bresp    (cm_bresp),    .s_bvalid   (cm_bvalid),   .s_bready   (cm_bready),
		.s_araddr   (cm_araddr),   .s_arprot   (cm_arprot),   .s_arvalid  (cm_arvalid), .s_arready  (cm_arready),
		.s_rdata    (cm_rdata),    .s_rresp    (cm_rresp),    .s_rvalid   (cm_rvalid),  .s_rready   (cm_rready),
		.m0_awaddr  (m0_awaddr),   .m0_awprot  (m0_awprot),   .m0_awvalid (m0_awvalid), .m0_awready (m0_awready),
		.m0_wdata   (m0_wdata),    .m0_wstrb   (m0_wstrb),    .m0_wvalid  (m0_wvalid),  .m0_wready  (m0_wready),
		.m0_bresp   (m0_bresp),    .m0_bvalid  (m0_bvalid),   .m0_bready  (m0_bready),
		.m0_araddr  (m0_araddr),   .m0_arprot  (m0_arprot),   .m0_arvalid (m0_arvalid), .m0_arready (m0_arready),
		.m0_rdata   (m0_rdata),    .m0_rresp   (m0_rresp),    .m0_rvalid  (m0_rvalid),  .m0_rready  (m0_rready),
		.m1_awaddr  (m1_awaddr),   .m1_awprot  (m1_awprot),   .m1_awvalid (m1_awvalid), .m1_awready (m1_awready),
		.m1_wdata   (m1_wdata),    .m1_wstrb   (m1_wstrb),    .m1_wvalid  (m1_wvalid),  .m1_wready  (m1_wready),
		.m1_bresp   (m1_bresp),    .m1_bvalid  (m1_bvalid),   .m1_bready  (m1_bready),
		.m1_araddr  (m1_araddr),   .m1_arprot  (m1_arprot),   .m1_arvalid (m1_arvalid), .m1_arready (m1_arready),
		.m1_rdata   (m1_rdata),    .m1_rresp   (m1_rresp),    .m1_rvalid  (m1_rvalid),  .m1_rready  (m1_rready),
		.m2_awaddr  (m2_awaddr),   .m2_awprot  (m2_awprot),   .m2_awvalid (m2_awvalid), .m2_awready (m2_awready),
		.m2_wdata   (m2_wdata),    .m2_wstrb   (m2_wstrb),    .m2_wvalid  (m2_wvalid),  .m2_wready  (m2_wready),
		.m2_bresp   (m2_bresp),    .m2_bvalid  (m2_bvalid),   .m2_bready  (m2_bready),
		.m2_araddr  (m2_araddr),   .m2_arprot  (m2_arprot),   .m2_arvalid (m2_arvalid), .m2_arready (m2_arready),
		.m2_rdata   (m2_rdata),    .m2_rresp   (m2_rresp),    .m2_rvalid  (m2_rvalid),  .m2_rready  (m2_rready),
		.m3_awaddr  (m3_awaddr),   .m3_awprot  (m3_awprot),   .m3_awvalid (m3_awvalid), .m3_awready (m3_awready),
		.m3_wdata   (m3_wdata),    .m3_wstrb   (m3_wstrb),    .m3_wvalid  (m3_wvalid),  .m3_wready  (m3_wready),
		.m3_bresp   (m3_bresp),    .m3_bvalid  (m3_bvalid),   .m3_bready  (m3_bready),
		.m3_araddr  (m3_araddr),   .m3_arprot  (m3_arprot),   .m3_arvalid (m3_arvalid), .m3_arready (m3_arready),
		.m3_rdata   (m3_rdata),    .m3_rresp   (m3_rresp),    .m3_rvalid  (m3_rvalid),  .m3_rready  (m3_rready),
		.m4_awaddr  (m4_awaddr),   .m4_awprot  (m4_awprot),   .m4_awvalid (m4_awvalid), .m4_awready (m4_awready),
		.m4_wdata   (m4_wdata),    .m4_wstrb   (m4_wstrb),    .m4_wvalid  (m4_wvalid),  .m4_wready  (m4_wready),
		.m4_bresp   (m4_bresp),    .m4_bvalid  (m4_bvalid),   .m4_bready  (m4_bready),
		.m4_araddr  (m4_araddr),   .m4_arprot  (m4_arprot),   .m4_arvalid (m4_arvalid), .m4_arready (m4_arready),
		.m4_rdata   (m4_rdata),    .m4_rresp   (m4_rresp),    .m4_rvalid  (m4_rvalid),  .m4_rready  (m4_rready),
		.m5_awaddr  (m5_awaddr),   .m5_awprot  (m5_awprot),   .m5_awvalid (m5_awvalid), .m5_awready (m5_awready),
		.m5_wdata   (m5_wdata),    .m5_wstrb   (m5_wstrb),    .m5_wvalid  (m5_wvalid),  .m5_wready  (m5_wready),
		.m5_bresp   (m5_bresp),    .m5_bvalid  (m5_bvalid),   .m5_bready  (m5_bready),
		.m5_araddr  (m5_araddr),   .m5_arprot  (m5_arprot),   .m5_arvalid (m5_arvalid), .m5_arready (m5_arready),
		.m5_rdata   (m5_rdata),    .m5_rresp   (m5_rresp),    .m5_rvalid  (m5_rvalid),  .m5_rready  (m5_rready),
		.m6_awaddr  (g32_awaddr),  .m6_awprot  (g32_awprot),  .m6_awvalid (g32_awvalid),.m6_awready (g32_awready),
		.m6_wdata   (g32_wdata),   .m6_wstrb   (g32_wstrb),   .m6_wvalid  (g32_wvalid), .m6_wready  (g32_wready),
		.m6_bresp   (g32_bresp),   .m6_bvalid  (g32_bvalid),  .m6_bready  (g32_bready),
		.m6_araddr  (g32_araddr),  .m6_arprot  (g32_arprot),  .m6_arvalid (g32_arvalid),.m6_arready (g32_arready),
		.m6_rdata   (g32_rdata),   .m6_rresp   (g32_rresp),   .m6_rvalid  (g32_rvalid), .m6_rready  (g32_rready),
		.m7_awaddr  (m7_awaddr),   .m7_awprot  (m7_awprot),   .m7_awvalid (m7_awvalid), .m7_awready (m7_awready),
		.m7_wdata   (m7_wdata),    .m7_wstrb   (m7_wstrb),    .m7_wvalid  (m7_wvalid),  .m7_wready  (m7_wready),
		.m7_bresp   (m7_bresp),    .m7_bvalid  (m7_bvalid),   .m7_bready  (m7_bready),
		.m7_araddr  (m7_araddr),   .m7_arprot  (m7_arprot),   .m7_arvalid (m7_arvalid), .m7_arready (m7_arready),
		.m7_rdata   (m7_rdata),    .m7_rresp   (m7_rresp),    .m7_rvalid  (m7_rvalid),  .m7_rready  (m7_rready),
		.m8_awaddr  (m8_awaddr),   .m8_awprot  (m8_awprot),   .m8_awvalid (m8_awvalid), .m8_awready (m8_awready),
		.m8_wdata   (m8_wdata),    .m8_wstrb   (m8_wstrb),    .m8_wvalid  (m8_wvalid),  .m8_wready  (m8_wready),
		.m8_bresp   (m8_bresp),    .m8_bvalid  (m8_bvalid),   .m8_bready  (m8_bready),
		.m8_araddr  (m8_araddr),   .m8_arprot  (m8_arprot),   .m8_arvalid (m8_arvalid), .m8_arready (m8_arready),
		.m8_rdata   (m8_rdata),    .m8_rresp   (m8_rresp),    .m8_rvalid  (m8_rvalid),  .m8_rready  (m8_rready),
		.w_fault_o  (mmio_w_fault_o),
		.r_fault_o  (mmio_r_fault_o)
	);

	mp_axil32_to_gpu64 u_gpu_bar0 (
		.clk       (clk),          .rst_n     (rst_n && !gpu_in_rst),
		.s_awaddr  (g32_awaddr),   .s_awprot  (g32_awprot),   .s_awvalid (g32_awvalid), .s_awready (g32_awready),
		.s_wdata   (g32_wdata),    .s_wstrb   (g32_wstrb),    .s_wvalid  (g32_wvalid),  .s_wready  (g32_wready),
		.s_bresp   (g32_bresp),    .s_bvalid  (g32_bvalid),   .s_bready  (g32_bready),
		.s_araddr  (g32_araddr),   .s_arprot  (g32_arprot),   .s_arvalid (g32_arvalid), .s_arready (g32_arready),
		.s_rdata   (g32_rdata),    .s_rresp   (g32_rresp),    .s_rvalid  (g32_rvalid),  .s_rready  (g32_rready),
		.m_awaddr  (m_gpu_awaddr), .m_awid    (m_gpu_awid),   .m_awvalid (m_gpu_awvalid),.m_awready (m_gpu_awready),
		.m_wdata   (m_gpu_wdata),  .m_wstrb   (m_gpu_wstrb),  .m_wlast   (m_gpu_wlast), .m_wvalid  (m_gpu_wvalid),
		.m_wready  (m_gpu_wready), .m_bid     (m_gpu_bid),    .m_bresp   (m_gpu_bresp), .m_bvalid  (m_gpu_bvalid),
		.m_bready  (m_gpu_bready), .m_araddr  (m_gpu_araddr), .m_arid    (m_gpu_arid),  .m_arlen   (m_gpu_arlen),
		.m_arvalid (m_gpu_arvalid),.m_arready (m_gpu_arready),.m_rdata   (m_gpu_rdata), .m_rid     (m_gpu_rid),
		.m_rresp   (m_gpu_rresp),  .m_rlast   (m_gpu_rlast),  .m_rvalid  (m_gpu_rvalid),.m_rready  (m_gpu_rready)
	);

	mp_mem_xbar_256 #(
		.A_W             (A_W),
		.W_BEAT_TIMEOUT  (W_BEAT_TIMEOUT),
		.HAS_SLAVE_RST_IN(HAS_SLAVE_RST_IN)
	) u_mem_xbar (
		.clk        (clk),          .rst_n      (rst_n),
		.s0_in_rst_i(gpu_in_rst),   .s2_in_rst_i(eth_in_rst),   .s3_in_rst_i(pcie_in_rst),
		.s0_awid    (s_gpu_awid),   .s0_awaddr  (s_gpu_awaddr), .s0_awlen   (s_gpu_awlen),
		.s0_awsize  (s_gpu_awsize), .s0_awburst (s_gpu_awburst),.s0_awcache (s_gpu_awcache),
		.s0_awprot  (s_gpu_awprot), .s0_awvalid (s_gpu_awvalid),.s0_awready (s_gpu_awready),
		.s0_wdata   (s_gpu_wdata),  .s0_wstrb   (s_gpu_wstrb),  .s0_wlast   (s_gpu_wlast),
		.s0_wvalid  (s_gpu_wvalid), .s0_wready  (s_gpu_wready), .s0_bid     (s_gpu_bid),
		.s0_bresp   (s_gpu_bresp),  .s0_bvalid  (s_gpu_bvalid), .s0_bready  (s_gpu_bready),
		.s0_arid    (s_gpu_arid),   .s0_araddr  (s_gpu_araddr), .s0_arlen   (s_gpu_arlen),
		.s0_arsize  (s_gpu_arsize), .s0_arburst (s_gpu_arburst),.s0_arcache (s_gpu_arcache),
		.s0_arprot  (s_gpu_arprot), .s0_arvalid (s_gpu_arvalid),.s0_arready (s_gpu_arready),
		.s0_rid     (s_gpu_rid),    .s0_rdata   (s_gpu_rdata),  .s0_rresp   (s_gpu_rresp),
		.s0_rlast   (s_gpu_rlast),  .s0_rvalid  (s_gpu_rvalid), .s0_rready  (s_gpu_rready),
		.s1_awid    (cd_awid),      .s1_awaddr  (cd_awaddr),    .s1_awlen   (cd_awlen),
		.s1_awsize  (cd_awsize),    .s1_awburst (cd_awburst),   .s1_awcache (cd_awcache),
		.s1_awprot  (cd_awprot),    .s1_awvalid (cd_awvalid),   .s1_awready (cd_awready),
		.s1_wdata   (cd_wdata),     .s1_wstrb   (cd_wstrb),     .s1_wlast   (cd_wlast),
		.s1_wvalid  (cd_wvalid),    .s1_wready  (cd_wready),    .s1_bid     (cd_bid),
		.s1_bresp   (cd_bresp),     .s1_bvalid  (cd_bvalid),    .s1_bready  (cd_bready),
		.s1_arid    (cd_arid),      .s1_araddr  (cd_araddr),    .s1_arlen   (cd_arlen),
		.s1_arsize  (cd_arsize),    .s1_arburst (cd_arburst),   .s1_arcache (cd_arcache),
		.s1_arprot  (cd_arprot),    .s1_arvalid (cd_arvalid),   .s1_arready (cd_arready),
		.s1_rid     (cd_rid),       .s1_rdata   (cd_rdata),     .s1_rresp   (cd_rresp),
		.s1_rlast   (cd_rlast),     .s1_rvalid  (cd_rvalid),    .s1_rready  (cd_rready),
		.s2_awid    (s_eth_awid),   .s2_awaddr  (s_eth_awaddr), .s2_awlen   (s_eth_awlen),
		.s2_awsize  (s_eth_awsize), .s2_awburst (s_eth_awburst),.s2_awcache (s_eth_awcache),
		.s2_awprot  (s_eth_awprot), .s2_awvalid (s_eth_awvalid),.s2_awready (s_eth_awready),
		.s2_wdata   (s_eth_wdata),  .s2_wstrb   (s_eth_wstrb),  .s2_wlast   (s_eth_wlast),
		.s2_wvalid  (s_eth_wvalid), .s2_wready  (s_eth_wready), .s2_bid     (s_eth_bid),
		.s2_bresp   (s_eth_bresp),  .s2_bvalid  (s_eth_bvalid), .s2_bready  (s_eth_bready),
		.s2_arid    (s_eth_arid),   .s2_araddr  (s_eth_araddr), .s2_arlen   (s_eth_arlen),
		.s2_arsize  (s_eth_arsize), .s2_arburst (s_eth_arburst),.s2_arcache (s_eth_arcache),
		.s2_arprot  (s_eth_arprot), .s2_arvalid (s_eth_arvalid),.s2_arready (s_eth_arready),
		.s2_rid     (s_eth_rid),    .s2_rdata   (s_eth_rdata),  .s2_rresp   (s_eth_rresp),
		.s2_rlast   (s_eth_rlast),  .s2_rvalid  (s_eth_rvalid), .s2_rready  (s_eth_rready),
		.s3_awid    (s_pcie_awid),  .s3_awaddr  (s_pcie_awaddr),.s3_awlen   (s_pcie_awlen),
		.s3_awsize  (s_pcie_awsize),.s3_awburst (s_pcie_awburst),.s3_awcache(s_pcie_awcache),
		.s3_awprot  (s_pcie_awprot),.s3_awvalid (s_pcie_awvalid),.s3_awready(s_pcie_awready),
		.s3_wdata   (s_pcie_wdata), .s3_wstrb   (s_pcie_wstrb), .s3_wlast   (s_pcie_wlast),
		.s3_wvalid  (s_pcie_wvalid),.s3_wready  (s_pcie_wready),.s3_bid     (s_pcie_bid),
		.s3_bresp   (s_pcie_bresp), .s3_bvalid  (s_pcie_bvalid),.s3_bready  (s_pcie_bready),
		.s3_arid    (s_pcie_arid),  .s3_araddr  (s_pcie_araddr),.s3_arlen   (s_pcie_arlen),
		.s3_arsize  (s_pcie_arsize),.s3_arburst (s_pcie_arburst),.s3_arcache(s_pcie_arcache),
		.s3_arprot  (s_pcie_arprot),.s3_arvalid (s_pcie_arvalid),.s3_arready(s_pcie_arready),
		.s3_rid     (s_pcie_rid),   .s3_rdata   (s_pcie_rdata), .s3_rresp   (s_pcie_rresp),
		.s3_rlast   (s_pcie_rlast), .s3_rvalid  (s_pcie_rvalid),.s3_rready  (s_pcie_rready),
		.m_awid     (m_ddr_awid),   .m_awaddr   (m_ddr_awaddr), .m_awlen    (m_ddr_awlen),
		.m_awsize   (m_ddr_awsize), .m_awburst  (m_ddr_awburst),.m_awcache  (m_ddr_awcache),
		.m_awprot   (m_ddr_awprot), .m_awvalid  (m_ddr_awvalid),.m_awready  (m_ddr_awready),
		.m_wdata    (m_ddr_wdata),  .m_wstrb    (m_ddr_wstrb),  .m_wlast    (m_ddr_wlast),
		.m_wvalid   (m_ddr_wvalid), .m_wready   (m_ddr_wready), .m_bid      (m_ddr_bid),
		.m_bresp    (m_ddr_bresp),  .m_bvalid   (m_ddr_bvalid), .m_bready   (m_ddr_bready),
		.m_arid     (m_ddr_arid),   .m_araddr   (m_ddr_araddr), .m_arlen    (m_ddr_arlen),
		.m_arsize   (m_ddr_arsize), .m_arburst  (m_ddr_arburst),.m_arcache  (m_ddr_arcache),
		.m_arprot   (m_ddr_arprot), .m_arvalid  (m_ddr_arvalid),.m_arready  (m_ddr_arready),
		.m_rid      (m_ddr_rid),    .m_rdata    (m_ddr_rdata),  .m_rresp    (m_ddr_rresp),
		.m_rlast    (m_ddr_rlast),  .m_rvalid   (m_ddr_rvalid), .m_rready   (m_ddr_rready)
	);
endmodule

`default_nettype wire
