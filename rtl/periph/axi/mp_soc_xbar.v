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
 *   1. mp_mmio_demux       : 36-bit AXI4-Lite 1-to-7 decoder + DECERR guard responder
 *   2. mp_axil32_to_gpu64  : 32-bit AXI4-Lite -> 64-bit AXI4 adapter for Lumiere GPU BAR0
 *   3. mp_cpu_axi128_split : Sukuna 128-bit AXI4 -> DDR4 (0x8000_0000..0xBFFF_FFFF) vs 32-bit MMIO
 *   4. mp_mem_xbar_256     : 3-Master (GPU 512b, CPU 128b, ETH DMA 64b) -> 256-bit DDR4 MIG (30b addr)
 *   5. mp_soc_xbar         : Integrated SoC interconnect top
 *
 * Memory Map (36-bit internal AXI address space):
 *   0x0_0000_0000 - 0x0_0000_FFFF : Unmapped / NULL Guard     -> DECERR (2'b11)
 *   0x0_0001_0000 - 0x0_0001_7FFF : M0 BootROM (32 KiB)
 *   0x0_0002_0000 - 0x0_0002_7FFF : M1 OCM SRAM (32 KiB)
 *   0x0_1000_0000 - 0x0_1000_0FFF : M2 UART0 (NS16550A, 4 KiB)
 *   0x0_1001_0000 - 0x0_1001_FFFF : M3 SoC SysRegs (64 KiB)
 *   0x0_1002_0000 - 0x0_1002_FFFF : M4 SDIO Controller (64 KiB)
 *   0x0_1004_0000 - 0x0_1004_FFFF : M5 Ethernet MAC (64 KiB)
 *   0x0_2000_0000 - 0x0_200F_FFFF : M6 Lumiere GPU BAR0 (1 MiB)
 *   0x0_3000_0000 - 0x0_3FFF_FFFF : Reserved PCIe ECAM        -> DECERR (2'b11)
 *   0x0_4000_0000 - 0x0_5FFF_FFFF : Reserved PCIe 32-bit MMIO -> DECERR (2'b11)
 *   0x0_8000_0000 - 0x0_BFFF_FFFF : DDR4 MIG UMA (1 GiB, addr[29:0])
 *   0x4_0000_0000 - 0x7_FFFF_FFFF : Reserved PCIe 64-bit MMIO -> DECERR (2'b11)
 */

`timescale 1ns / 1ps
`default_nettype none

/* ============================================================================
 * 1. mp_mmio_demux: 36-bit AXI4-Lite 1-to-7 Decoder + DECERR Guard
 * ============================================================================ */
module mp_mmio_demux #(
	parameter A_W = 36
) (
	input  wire           clk,
	input  wire           rst_n,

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
	input  wire [31:0]    m6_rdata,   input  wire [1:0] m6_rresp,  input  wire m6_rvalid,  output wire m6_rready
);
	localparam [2:0] SEL_BOOTROM = 3'd0;
	localparam [2:0] SEL_OCM     = 3'd1;
	localparam [2:0] SEL_UART    = 3'd2;
	localparam [2:0] SEL_SYSREGS = 3'd3;
	localparam [2:0] SEL_SDIO    = 3'd4;
	localparam [2:0] SEL_ETH     = 3'd5;
	localparam [2:0] SEL_GPU     = 3'd6;
	localparam [2:0] SEL_DECERR  = 3'd7;

	function [2:0] decode_addr;
		input [A_W-1:12] a;
		begin
			if (a[35:15] == 21'h00_0002)      /* 0x0_0001_0000 .. 0x0_0001_7FFF */
				decode_addr = SEL_BOOTROM;
			else if (a[35:15] == 21'h00_0004) /* 0x0_0002_0000 .. 0x0_0002_7FFF */
				decode_addr = SEL_OCM;
			else if (a[35:12] == 24'h01_0000) /* 0x0_1000_0000 .. 0x0_1000_0FFF */
				decode_addr = SEL_UART;
			else if (a[35:16] == 20'h0_1001)  /* 0x0_1001_0000 .. 0x0_1001_FFFF */
				decode_addr = SEL_SYSREGS;
			else if (a[35:16] == 20'h0_1002)  /* 0x0_1002_0000 .. 0x0_1002_FFFF */
				decode_addr = SEL_SDIO;
			else if (a[35:16] == 20'h0_1004)  /* 0x0_1004_0000 .. 0x0_1004_FFFF */
				decode_addr = SEL_ETH;
			else if (a[35:20] == 16'h0200)    /* 0x0_2000_0000 .. 0x0_200F_FFFF */
				decode_addr = SEL_GPU;
			else
				/* NULL guard 0x0000_0000..0x0000_FFFF, PCIe ECAM 0x3000_0000,
				 * PCIe 32b MMIO 0x4000_0000, PCIe 64b MMIO 0x4_0000_0000, etc. */
				decode_addr = SEL_DECERR;
		end
	endfunction

	/* ---------------- Write Channel FSM ---------------- */
	localparam [1:0] W_IDLE = 2'd0;
	localparam [1:0] W_FWD  = 2'd1;
	localparam [1:0] W_WAIT = 2'd2;
	localparam [1:0] W_RESP = 2'd3;

	reg [1:0]     wst_q;
	reg [2:0]     wsel_q;
	reg [A_W-1:0] waddr_q;
	reg [2:0]     wprot_q;
	reg [31:0]    wdata_q;
	reg [3:0]     wstrb_q;
	reg           aw_done_q;
	reg           w_done_q;
	reg           s_aw_cap_q;
	reg           s_w_cap_q;

	assign s_awready = (wst_q == W_IDLE) && !s_aw_cap_q;
	assign s_wready  = (wst_q == W_IDLE) && !s_w_cap_q;

	wire saw_fire = s_awvalid && s_awready;
	wire sw_fire  = s_wvalid  && s_wready;

	wire [6:0] m_awready_vec = {m6_awready, m5_awready, m4_awready, m3_awready, m2_awready, m1_awready, m0_awready};
	wire [6:0] m_wready_vec  = {m6_wready,  m5_wready,  m4_wready,  m3_wready,  m2_wready,  m1_wready,  m0_wready};
	wire [6:0] m_bvalid_vec  = {m6_bvalid,  m5_bvalid,  m4_bvalid,  m3_bvalid,  m2_bvalid,  m1_bvalid,  m0_bvalid};

	reg [1:0] cur_m_bresp;
	always @(*) begin
		case (wsel_q)
			SEL_BOOTROM: cur_m_bresp = m0_bresp;
			SEL_OCM:     cur_m_bresp = m1_bresp;
			SEL_UART:    cur_m_bresp = m2_bresp;
			SEL_SYSREGS: cur_m_bresp = m3_bresp;
			SEL_SDIO:    cur_m_bresp = m4_bresp;
			SEL_ETH:     cur_m_bresp = m5_bresp;
			SEL_GPU:     cur_m_bresp = m6_bresp;
			default:     cur_m_bresp = 2'b11; /* DECERR */
		endcase
	end

	wire cur_m_awready = (wsel_q < 3'd7) ? m_awready_vec[wsel_q] : 1'b1;
	wire cur_m_wready  = (wsel_q < 3'd7) ? m_wready_vec[wsel_q]  : 1'b1;
	wire cur_m_bvalid  = (wsel_q < 3'd7) ? m_bvalid_vec[wsel_q]  : 1'b1;

	wire fwd_aw = (wst_q == W_FWD) && !aw_done_q;
	wire fwd_w  = (wst_q == W_FWD) && !w_done_q;
	wire fwd_b  = (wst_q == W_WAIT);

	assign m0_awaddr = waddr_q[14:0]; assign m0_awprot = wprot_q; assign m0_awvalid = fwd_aw && (wsel_q == SEL_BOOTROM);
	assign m0_wdata  = wdata_q;       assign m0_wstrb  = wstrb_q; assign m0_wvalid  = fwd_w  && (wsel_q == SEL_BOOTROM);
	assign m0_bready = fwd_b && (wsel_q == SEL_BOOTROM);

	assign m1_awaddr = waddr_q[14:0]; assign m1_awprot = wprot_q; assign m1_awvalid = fwd_aw && (wsel_q == SEL_OCM);
	assign m1_wdata  = wdata_q;       assign m1_wstrb  = wstrb_q; assign m1_wvalid  = fwd_w  && (wsel_q == SEL_OCM);
	assign m1_bready = fwd_b && (wsel_q == SEL_OCM);

	assign m2_awaddr = waddr_q[11:0]; assign m2_awprot = wprot_q; assign m2_awvalid = fwd_aw && (wsel_q == SEL_UART);
	assign m2_wdata  = wdata_q;       assign m2_wstrb  = wstrb_q; assign m2_wvalid  = fwd_w  && (wsel_q == SEL_UART);
	assign m2_bready = fwd_b && (wsel_q == SEL_UART);

	assign m3_awaddr = waddr_q[15:0]; assign m3_awprot = wprot_q; assign m3_awvalid = fwd_aw && (wsel_q == SEL_SYSREGS);
	assign m3_wdata  = wdata_q;       assign m3_wstrb  = wstrb_q; assign m3_wvalid  = fwd_w  && (wsel_q == SEL_SYSREGS);
	assign m3_bready = fwd_b && (wsel_q == SEL_SYSREGS);

	assign m4_awaddr = waddr_q[15:0]; assign m4_awprot = wprot_q; assign m4_awvalid = fwd_aw && (wsel_q == SEL_SDIO);
	assign m4_wdata  = wdata_q;       assign m4_wstrb  = wstrb_q; assign m4_wvalid  = fwd_w  && (wsel_q == SEL_SDIO);
	assign m4_bready = fwd_b && (wsel_q == SEL_SDIO);

	assign m5_awaddr = waddr_q[15:0]; assign m5_awprot = wprot_q; assign m5_awvalid = fwd_aw && (wsel_q == SEL_ETH);
	assign m5_wdata  = wdata_q;       assign m5_wstrb  = wstrb_q; assign m5_wvalid  = fwd_w  && (wsel_q == SEL_ETH);
	assign m5_bready = fwd_b && (wsel_q == SEL_ETH);

	assign m6_awaddr = waddr_q[19:0]; assign m6_awprot = wprot_q; assign m6_awvalid = fwd_aw && (wsel_q == SEL_GPU);
	assign m6_wdata  = wdata_q;       assign m6_wstrb  = wstrb_q; assign m6_wvalid  = fwd_w  && (wsel_q == SEL_GPU);
	assign m6_bready = fwd_b && (wsel_q == SEL_GPU);

	wire [A_W-1:12] eff_waddr_hi = s_aw_cap_q ? waddr_q[A_W-1:12] : s_awaddr[A_W-1:12];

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
			s_bvalid   <= 1'b0;
			s_bresp    <= 2'b00;
		end else begin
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
						wsel_q     <= decode_addr(eff_waddr_hi);
						aw_done_q  <= 1'b0;
						w_done_q   <= 1'b0;
						if (decode_addr(eff_waddr_hi) == SEL_DECERR) begin
							s_bvalid <= 1'b1;
							s_bresp  <= 2'b11; /* DECERR */
							wst_q    <= W_RESP;
						end else begin
							wst_q <= W_FWD;
						end
					end
				end

				W_FWD: begin
					if (!aw_done_q && cur_m_awready)
						aw_done_q <= 1'b1;
					if (!w_done_q && cur_m_wready)
						w_done_q <= 1'b1;
					if ((aw_done_q || cur_m_awready) && (w_done_q || cur_m_wready))
						wst_q <= W_WAIT;
				end

				W_WAIT: begin
					if (cur_m_bvalid) begin
						s_bvalid <= 1'b1;
						s_bresp  <= cur_m_bresp;
						wst_q    <= W_RESP;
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
	reg [2:0]  rsel_q;
	reg [19:0] raddr_q;
	reg [2:0]  rprot_q;

	assign s_arready = (rst_q == R_IDLE);

	wire [6:0] m_arready_vec = {m6_arready, m5_arready, m4_arready, m3_arready, m2_arready, m1_arready, m0_arready};
	wire [6:0] m_rvalid_vec  = {m6_rvalid,  m5_rvalid,  m4_rvalid,  m3_rvalid,  m2_rvalid,  m1_rvalid,  m0_rvalid};

	wire cur_m_arready = (rsel_q < 3'd7) ? m_arready_vec[rsel_q] : 1'b1;
	wire cur_m_rvalid  = (rsel_q < 3'd7) ? m_rvalid_vec[rsel_q]  : 1'b1;

	reg [31:0] cur_m_rdata;
	reg [1:0]  cur_m_rresp;
	always @(*) begin
		case (rsel_q)
			SEL_BOOTROM: begin cur_m_rdata = m0_rdata; cur_m_rresp = m0_rresp; end
			SEL_OCM:     begin cur_m_rdata = m1_rdata; cur_m_rresp = m1_rresp; end
			SEL_UART:    begin cur_m_rdata = m2_rdata; cur_m_rresp = m2_rresp; end
			SEL_SYSREGS: begin cur_m_rdata = m3_rdata; cur_m_rresp = m3_rresp; end
			SEL_SDIO:    begin cur_m_rdata = m4_rdata; cur_m_rresp = m4_rresp; end
			SEL_ETH:     begin cur_m_rdata = m5_rdata; cur_m_rresp = m5_rresp; end
			SEL_GPU:     begin cur_m_rdata = m6_rdata; cur_m_rresp = m6_rresp; end
			default:     begin cur_m_rdata = 32'hDEAD_BEEF; cur_m_rresp = 2'b11; end
		endcase
	end

	wire fwd_ar = (rst_q == R_FWD);
	wire fwd_r  = (rst_q == R_WAIT);

	assign m0_araddr = raddr_q[14:0]; assign m0_arprot = rprot_q; assign m0_arvalid = fwd_ar && (rsel_q == SEL_BOOTROM); assign m0_rready = fwd_r && (rsel_q == SEL_BOOTROM);
	assign m1_araddr = raddr_q[14:0]; assign m1_arprot = rprot_q; assign m1_arvalid = fwd_ar && (rsel_q == SEL_OCM);     assign m1_rready = fwd_r && (rsel_q == SEL_OCM);
	assign m2_araddr = raddr_q[11:0]; assign m2_arprot = rprot_q; assign m2_arvalid = fwd_ar && (rsel_q == SEL_UART);    assign m2_rready = fwd_r && (rsel_q == SEL_UART);
	assign m3_araddr = raddr_q[15:0]; assign m3_arprot = rprot_q; assign m3_arvalid = fwd_ar && (rsel_q == SEL_SYSREGS); assign m3_rready = fwd_r && (rsel_q == SEL_SYSREGS);
	assign m4_araddr = raddr_q[15:0]; assign m4_arprot = rprot_q; assign m4_arvalid = fwd_ar && (rsel_q == SEL_SDIO);    assign m4_rready = fwd_r && (rsel_q == SEL_SDIO);
	assign m5_araddr = raddr_q[15:0]; assign m5_arprot = rprot_q; assign m5_arvalid = fwd_ar && (rsel_q == SEL_ETH);     assign m5_rready = fwd_r && (rsel_q == SEL_ETH);
	assign m6_araddr = raddr_q[19:0]; assign m6_arprot = rprot_q; assign m6_arvalid = fwd_ar && (rsel_q == SEL_GPU);     assign m6_rready = fwd_r && (rsel_q == SEL_GPU);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rst_q    <= R_IDLE;
			rsel_q   <= SEL_DECERR;
			raddr_q  <= 20'd0;
			rprot_q  <= 3'd0;
			s_rvalid <= 1'b0;
			s_rdata  <= 32'd0;
			s_rresp  <= 2'b00;
		end else begin
			case (rst_q)
				R_IDLE: begin
					if (s_arvalid) begin
						raddr_q <= s_araddr[19:0];
						rprot_q <= s_arprot;
						rsel_q  <= decode_addr(s_araddr[A_W-1:12]);
						if (decode_addr(s_araddr[A_W-1:12]) == SEL_DECERR) begin
							s_rvalid <= 1'b1;
							s_rdata  <= 32'hDEAD_BEEF;
							s_rresp  <= 2'b11; /* DECERR */
							rst_q    <= R_RESP;
						end else begin
							rst_q <= R_FWD;
						end
					end
				end

				R_FWD: begin
					if (cur_m_arready)
						rst_q <= R_WAIT;
				end

				R_WAIT: begin
					if (cur_m_rvalid) begin
						s_rvalid <= 1'b1;
						s_rdata  <= cur_m_rdata;
						s_rresp  <= cur_m_rresp;
						rst_q    <= R_RESP;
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
	/* Write lane steering: latch addr[2] when AW fires (single outstanding) */
	reg aw_lane_hi_q;
	reg aw_seen_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			aw_lane_hi_q <= 1'b0;
			aw_seen_q    <= 1'b0;
		end else begin
			if (s_awvalid && s_awready) begin
				aw_lane_hi_q <= s_awaddr[2];
				aw_seen_q    <= 1'b1;
			end else if (m_bvalid && m_bready) begin
				aw_seen_q <= 1'b0;
			end
		end
	end

	wire w_hi = aw_seen_q ? aw_lane_hi_q : s_awaddr[2];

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
 * 3. mp_cpu_axi128_split: Route Sukuna 128-bit AXI4 to DDR4 vs 32-bit AXI4-Lite
 * ============================================================================ */
module mp_cpu_axi128_split #(
	parameter A_W  = 36,
	parameter ID_W = 8
) (
	input  wire            clk,
	input  wire            rst_n,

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
	output wire            mmio_rready
);
	/* DDR4 window: 0x0_8000_0000 .. 0x0_BFFF_FFFF */
	wire aw_is_ddr = (s_awaddr[35:30] == 6'b00_0010);
	wire ar_is_ddr = (s_araddr[35:30] == 6'b00_0010);

	/* ---------------- Write Path FSM ---------------- */
	localparam [2:0] WS_IDLE     = 3'd0;
	localparam [2:0] WS_DDR_AW   = 3'd1;
	localparam [2:0] WS_DDR_W    = 3'd2;
	localparam [2:0] WS_DDR_B    = 3'd3;
	localparam [2:0] WS_MMIO_W   = 3'd4;
	localparam [2:0] WS_MMIO_ISS = 3'd5;
	localparam [2:0] WS_MMIO_B   = 3'd6;
	localparam [2:0] WS_RESP     = 3'd7;

	reg [2:0]      ws_q;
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

	assign s_awready   = (ws_q == WS_IDLE);
	assign s_wready    = (ws_q == WS_DDR_W) ? ddr_wready : (ws_q == WS_MMIO_W);
	assign ddr_awid    = wid_q;
	assign ddr_awaddr  = waddr_q;
	assign ddr_awlen   = wlen_q;
	assign ddr_awsize  = wsize_q;
	assign ddr_awburst = wburst_q;
	assign ddr_awcache = wcache_q;
	assign ddr_awprot  = wprot_q;
	assign ddr_awvalid = (ws_q == WS_DDR_AW);
	assign ddr_wdata   = s_wdata;
	assign ddr_wstrb   = s_wstrb;
	assign ddr_wlast   = s_wlast;
	assign ddr_wvalid  = (ws_q == WS_DDR_W) && s_wvalid;
	assign ddr_bready  = (ws_q == WS_DDR_B);
	assign mmio_bready = (ws_q == WS_MMIO_B);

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
						waddr_q     <= s_awaddr;
						wlen_q      <= s_awlen;
						wsize_q     <= s_awsize;
						wburst_q    <= s_awburst;
						wcache_q    <= s_awcache;
						wprot_q     <= s_awprot;
						wresp_acc_q <= 2'b00;
						if (aw_is_ddr)
							ws_q <= WS_DDR_AW;
						else
							ws_q <= WS_MMIO_W;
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
			endcase
		end
	end

	/* ---------------- Read Path FSM ---------------- */
	localparam [2:0] RS_IDLE     = 3'd0;
	localparam [2:0] RS_DDR_AR   = 3'd1;
	localparam [2:0] RS_DDR_R    = 3'd2;
	localparam [2:0] RS_MMIO_AR  = 3'd3;
	localparam [2:0] RS_MMIO_R   = 3'd4;
	localparam [2:0] RS_MMIO_OUT = 3'd5;

	reg [2:0]      rs_q;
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

	assign s_arready   = (rs_q == RS_IDLE);
	assign ddr_arid    = rid_q;
	assign ddr_araddr  = raddr_q;
	assign ddr_arlen   = rlen_q;
	assign ddr_arsize  = rsize_q;
	assign ddr_arburst = rburst_q;
	assign ddr_arcache = rcache_q;
	assign ddr_arprot  = rprot_q;
	assign ddr_arvalid = (rs_q == RS_DDR_AR);
	assign ddr_rready  = (rs_q == RS_DDR_R) && (!s_rvalid || s_rready);
	assign mmio_rready = (rs_q == RS_MMIO_R);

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
			if (s_rvalid && s_rready && (rs_q == RS_DDR_R))
				s_rvalid <= 1'b0;

			case (rs_q)
				RS_IDLE: begin
					s_rvalid <= 1'b0;
					if (s_arvalid) begin
						rid_q       <= s_arid;
						raddr_q     <= s_araddr;
						rlen_q      <= s_arlen;
						rsize_q     <= s_arsize;
						rburst_q    <= s_arburst;
						rcache_q    <= s_arcache;
						rprot_q     <= s_arprot;
						rbeat_q     <= 128'd0;
						rresp_acc_q <= 2'b00;
						if (ar_is_ddr) begin
							rs_q <= RS_DDR_AR;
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
 * 4. mp_mem_xbar_256: 3-Master (GPU 512b, CPU 128b, ETH 64b) -> 256b DDR4 MIG
 * ============================================================================ */
module mp_mem_xbar_256 #(
	parameter A_W = 36
) (
	input  wire           clk,
	input  wire           rst_n,

	/* S0: Lumiere GPU (512-bit AXI4) */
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

	/* S1: Sukuna CPU DDR4 (128-bit AXI4) */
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

	/* S2: Ethernet DMA (64-bit AXI4) */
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

	/* Master: DDR4 MIG (30-bit addr, 256-bit data, 4-bit ID) */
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
	/* Round-robin helper for 3 requestors */
	function [1:0] rr3;
		input [2:0] req;
		input [1:0] last;
		begin
			case (last)
				2'd0: rr3 = req[1] ? 2'd1 : (req[2] ? 2'd2 : 2'd0);
				2'd1: rr3 = req[2] ? 2'd2 : (req[0] ? 2'd0 : 2'd1);
				default: rr3 = req[0] ? 2'd0 : (req[1] ? 2'd1 : 2'd2);
			endcase
		end
	endfunction

	/* ---------------- Write Arbiter & Width Adapter ---------------- */
	localparam [2:0] MW_IDLE   = 3'd0;
	localparam [2:0] MW_AW     = 3'd1;
	localparam [2:0] MW_S0_LO  = 3'd2;
	localparam [2:0] MW_S0_HI  = 3'd3;
	localparam [2:0] MW_NARROW = 3'd4;
	localparam [2:0] MW_B      = 3'd5;
	localparam [2:0] MW_BRESP  = 3'd6;

	reg [2:0]   mw_q;
	reg [1:0]   w_grant_q;
	reg [1:0]   w_rr_last_q;
	reg [7:0]   w_orig_id_q;
	reg [1:0]   w_lane_q;
	reg [255:0] w_s0_hi_data_q;
	reg [31:0]  w_s0_hi_strb_q;
	reg         w_s0_last_q;

	wire [2:0] w_req = {s2_awvalid, s1_awvalid, s0_awvalid};
	wire [1:0] w_pick = rr3(w_req, w_rr_last_q);

	assign s0_awready = (mw_q == MW_IDLE) && (|w_req) && (w_pick == 2'd0);
	assign s1_awready = (mw_q == MW_IDLE) && (|w_req) && (w_pick == 2'd1);
	assign s2_awready = (mw_q == MW_IDLE) && (|w_req) && (w_pick == 2'd2);

	wire m_w_can_load = !m_wvalid || m_wready;

	assign s0_wready = (mw_q == MW_S0_LO) && m_w_can_load;
	assign s1_wready = (mw_q == MW_NARROW) && (w_grant_q == 2'd1) && m_w_can_load;
	assign s2_wready = (mw_q == MW_NARROW) && (w_grant_q == 2'd2) && m_w_can_load;
	assign m_bready  = (mw_q == MW_B);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			mw_q           <= MW_IDLE;
			w_grant_q      <= 2'd0;
			w_rr_last_q    <= 2'd2;
			w_orig_id_q    <= 8'd0;
			w_lane_q       <= 2'd0;
			w_s0_hi_data_q <= 256'd0;
			w_s0_hi_strb_q <= 32'd0;
			w_s0_last_q    <= 1'b0;
			m_awid         <= 4'd0;
			m_awaddr       <= 30'd0;
			m_awlen        <= 8'd0;
			m_awsize       <= 3'd0;
			m_awburst      <= 2'd0;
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
		end else begin
			if (m_wvalid && m_wready)
				m_wvalid <= 1'b0;

			case (mw_q)
				MW_IDLE: begin
					if (|w_req) begin
						w_grant_q   <= w_pick;
						w_rr_last_q <= w_pick;
						m_awvalid   <= 1'b1;
						case (w_pick)
							2'd0: begin /* GPU 512b -> 2x 256b beats */
								w_orig_id_q <= {7'd0, s0_awid};
								m_awid      <= {2'd0, 1'b0, s0_awid};
								m_awaddr    <= s0_awaddr[29:0];
								m_awlen     <= {s0_awlen[6:0], 1'b1};
								m_awsize    <= 3'b101; /* 32 bytes */
								m_awburst   <= s0_awburst;
								m_awcache   <= s0_awcache;
								m_awprot    <= s0_awprot;
							end
							2'd1: begin /* CPU 128b narrow on 256b */
								w_orig_id_q <= s1_awid;
								w_lane_q    <= {1'b0, s1_awaddr[4]};
								m_awid      <= {2'd1, s1_awid[1:0]};
								m_awaddr    <= s1_awaddr[29:0];
								m_awlen     <= s1_awlen;
								m_awsize    <= s1_awsize;
								m_awburst   <= s1_awburst;
								m_awcache   <= s1_awcache;
								m_awprot    <= s1_awprot;
							end
							default: begin /* ETH DMA 64b narrow on 256b */
								w_orig_id_q <= {4'd0, s2_awid};
								w_lane_q    <= s2_awaddr[4:3];
								m_awid      <= {2'd2, s2_awid[1:0]};
								m_awaddr    <= s2_awaddr[29:0];
								m_awlen     <= s2_awlen;
								m_awsize    <= s2_awsize;
								m_awburst   <= s2_awburst;
								m_awcache   <= s2_awcache;
								m_awprot    <= s2_awprot;
							end
						endcase
						mw_q <= MW_AW;
					end
				end

				MW_AW: begin
					if (m_awready) begin
						m_awvalid <= 1'b0;
						mw_q      <= (w_grant_q == 2'd0) ? MW_S0_LO : MW_NARROW;
					end
				end

				MW_S0_LO: begin
					if (s0_wvalid && m_w_can_load) begin
						m_wvalid       <= 1'b1;
						m_wdata        <= s0_wdata[255:0];
						m_wstrb        <= s0_wstrb[31:0];
						m_wlast        <= 1'b0;
						w_s0_hi_data_q <= s0_wdata[511:256];
						w_s0_hi_strb_q <= s0_wstrb[63:32];
						w_s0_last_q    <= s0_wlast;
						mw_q           <= MW_S0_HI;
					end
				end

				MW_S0_HI: begin
					if (m_w_can_load) begin
						m_wvalid <= 1'b1;
						m_wdata  <= w_s0_hi_data_q;
						m_wstrb  <= w_s0_hi_strb_q;
						m_wlast  <= w_s0_last_q;
						mw_q     <= w_s0_last_q ? MW_B : MW_S0_LO;
					end
				end

				MW_NARROW: begin
					if (w_grant_q == 2'd1) begin
						if (s1_wvalid && m_w_can_load) begin
							m_wvalid <= 1'b1;
							m_wdata  <= {s1_wdata, s1_wdata};
							m_wstrb  <= w_lane_q[0] ? {s1_wstrb, 16'd0} : {16'd0, s1_wstrb};
							m_wlast  <= s1_wlast;
							w_lane_q <= {1'b0, ~w_lane_q[0]};
							if (s1_wlast)
								mw_q <= MW_B;
						end
					end else begin
						if (s2_wvalid && m_w_can_load) begin
							m_wvalid <= 1'b1;
							m_wdata  <= {s2_wdata, s2_wdata, s2_wdata, s2_wdata};
							case (w_lane_q)
								2'd0: m_wstrb <= {24'd0, s2_wstrb};
								2'd1: m_wstrb <= {16'd0, s2_wstrb, 8'd0};
								2'd2: m_wstrb <= {8'd0,  s2_wstrb, 16'd0};
								2'd3: m_wstrb <= {s2_wstrb, 24'd0};
							endcase
							m_wlast  <= s2_wlast;
							w_lane_q <= w_lane_q + 2'd1;
							if (s2_wlast)
								mw_q <= MW_B;
						end
					end
				end

				MW_B: begin
					if (m_bvalid) begin
						case (w_grant_q)
							2'd0: begin s0_bid <= w_orig_id_q[0];   s0_bresp <= m_bresp; s0_bvalid <= 1'b1; end
							2'd1: begin s1_bid <= w_orig_id_q;      s1_bresp <= m_bresp; s1_bvalid <= 1'b1; end
							default: begin s2_bid <= w_orig_id_q[3:0]; s2_bresp <= m_bresp; s2_bvalid <= 1'b1; end
						endcase
						mw_q <= MW_BRESP;
					end
				end

				MW_BRESP: begin
					case (w_grant_q)
						2'd0: if (s0_bready) begin s0_bvalid <= 1'b0; mw_q <= MW_IDLE; end
						2'd1: if (s1_bready) begin s1_bvalid <= 1'b0; mw_q <= MW_IDLE; end
						default: if (s2_bready) begin s2_bvalid <= 1'b0; mw_q <= MW_IDLE; end
					endcase
				end

				default: mw_q <= MW_IDLE;
			endcase
		end
	end

	/* ---------------- Read Arbiter & Width Adapter ---------------- */
	localparam [2:0] MR_IDLE   = 3'd0;
	localparam [2:0] MR_AR     = 3'd1;
	localparam [2:0] MR_S0_LO  = 3'd2;
	localparam [2:0] MR_S0_HI  = 3'd3;
	localparam [2:0] MR_NARROW = 3'd4;
	localparam [2:0] MR_WAIT   = 3'd5;

	reg [2:0]   mr_q;
	reg [1:0]   r_grant_q;
	reg [1:0]   r_rr_last_q;
	reg [7:0]   r_orig_id_q;
	reg [1:0]   r_lane_q;
	reg [255:0] r_s0_lo_q;
	reg [1:0]   r_s0_resp_q;

	wire [2:0] r_req  = {s2_arvalid, s1_arvalid, s0_arvalid};
	wire [1:0] r_pick = rr3(r_req, r_rr_last_q);

	assign s0_arready = (mr_q == MR_IDLE) && (|r_req) && (r_pick == 2'd0);
	assign s1_arready = (mr_q == MR_IDLE) && (|r_req) && (r_pick == 2'd1);
	assign s2_arready = (mr_q == MR_IDLE) && (|r_req) && (r_pick == 2'd2);

	wire s0_r_can = !s0_rvalid || s0_rready;
	wire s1_r_can = !s1_rvalid || s1_rready;
	wire s2_r_can = !s2_rvalid || s2_rready;

	assign m_rready = (mr_q == MR_S0_LO) ||
	                  ((mr_q == MR_S0_HI) && s0_r_can) ||
	                  ((mr_q == MR_NARROW) && ((r_grant_q == 2'd1) ? s1_r_can : s2_r_can));

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			mr_q        <= MR_IDLE;
			r_grant_q   <= 2'd0;
			r_rr_last_q <= 2'd2;
			r_orig_id_q <= 8'd0;
			r_lane_q    <= 2'd0;
			r_s0_lo_q   <= 256'd0;
			r_s0_resp_q <= 2'b00;
			m_arid      <= 4'd0;
			m_araddr    <= 30'd0;
			m_arlen     <= 8'd0;
			m_arsize    <= 3'd0;
			m_arburst   <= 2'd0;
			m_arcache   <= 4'd0;
			m_arprot    <= 3'd0;
			m_arvalid   <= 1'b0;
			s0_rid      <= 1'b0; s0_rdata <= 512'd0; s0_rresp <= 2'b00; s0_rlast <= 1'b0; s0_rvalid <= 1'b0;
			s1_rid      <= 8'd0; s1_rdata <= 128'd0; s1_rresp <= 2'b00; s1_rlast <= 1'b0; s1_rvalid <= 1'b0;
			s2_rid      <= 4'd0; s2_rdata <= 64'd0;  s2_rresp <= 2'b00; s2_rlast <= 1'b0; s2_rvalid <= 1'b0;
		end else begin
			if (s0_rvalid && s0_rready) s0_rvalid <= 1'b0;
			if (s1_rvalid && s1_rready) s1_rvalid <= 1'b0;
			if (s2_rvalid && s2_rready) s2_rvalid <= 1'b0;

			case (mr_q)
				MR_IDLE: begin
					if (|r_req) begin
						r_grant_q   <= r_pick;
						r_rr_last_q <= r_pick;
						m_arvalid   <= 1'b1;
						case (r_pick)
							2'd0: begin /* GPU 512b -> 2x 256b beats */
								r_orig_id_q <= {7'd0, s0_arid};
								m_arid      <= {2'd0, 1'b0, s0_arid};
								m_araddr    <= s0_araddr[29:0];
								m_arlen     <= {s0_arlen[6:0], 1'b1};
								m_arsize    <= 3'b101;
								m_arburst   <= s0_arburst;
								m_arcache   <= s0_arcache;
								m_arprot    <= s0_arprot;
							end
							2'd1: begin /* CPU 128b narrow on 256b */
								r_orig_id_q <= s1_arid;
								r_lane_q    <= {1'b0, s1_araddr[4]};
								m_arid      <= {2'd1, s1_arid[1:0]};
								m_araddr    <= s1_araddr[29:0];
								m_arlen     <= s1_arlen;
								m_arsize    <= s1_arsize;
								m_arburst   <= s1_arburst;
								m_arcache   <= s1_arcache;
								m_arprot    <= s1_arprot;
							end
							default: begin /* ETH DMA 64b narrow on 256b */
								r_orig_id_q <= {4'd0, s2_arid};
								r_lane_q    <= s2_araddr[4:3];
								m_arid      <= {2'd2, s2_arid[1:0]};
								m_araddr    <= s2_araddr[29:0];
								m_arlen     <= s2_arlen;
								m_arsize    <= s2_arsize;
								m_arburst   <= s2_arburst;
								m_arcache   <= s2_arcache;
								m_arprot    <= s2_arprot;
							end
						endcase
						mr_q <= MR_AR;
					end
				end

				MR_AR: begin
					if (m_arready) begin
						m_arvalid <= 1'b0;
						mr_q      <= (r_grant_q == 2'd0) ? MR_S0_LO : MR_NARROW;
					end
				end

				MR_S0_LO: begin
					if (m_rvalid) begin
						r_s0_lo_q   <= m_rdata;
						r_s0_resp_q <= m_rresp;
						mr_q        <= MR_S0_HI;
					end
				end

				MR_S0_HI: begin
					if (m_rvalid && s0_r_can) begin
						s0_rid    <= r_orig_id_q[0];
						s0_rdata  <= {m_rdata, r_s0_lo_q};
						s0_rresp  <= (m_rresp != 2'b00) ? m_rresp : r_s0_resp_q;
						s0_rlast  <= m_rlast;
						s0_rvalid <= 1'b1;
						mr_q      <= m_rlast ? MR_WAIT : MR_S0_LO;
					end
				end

				MR_NARROW: begin
					if (r_grant_q == 2'd1) begin
						if (m_rvalid && s1_r_can) begin
							s1_rid    <= r_orig_id_q;
							s1_rdata  <= r_lane_q[0] ? m_rdata[255:128] : m_rdata[127:0];
							s1_rresp  <= m_rresp;
							s1_rlast  <= m_rlast;
							s1_rvalid <= 1'b1;
							r_lane_q  <= {1'b0, ~r_lane_q[0]};
							if (m_rlast) mr_q <= MR_WAIT;
						end
					end else begin
						if (m_rvalid && s2_r_can) begin
							s2_rid    <= r_orig_id_q[3:0];
							case (r_lane_q)
								2'd0: s2_rdata <= m_rdata[63:0];
								2'd1: s2_rdata <= m_rdata[127:64];
								2'd2: s2_rdata <= m_rdata[191:128];
								2'd3: s2_rdata <= m_rdata[255:192];
							endcase
							s2_rresp  <= m_rresp;
							s2_rlast  <= m_rlast;
							s2_rvalid <= 1'b1;
							r_lane_q  <= r_lane_q + 2'd1;
							if (m_rlast) mr_q <= MR_WAIT;
						end
					end
				end

				MR_WAIT: begin
					/* Wait until final beat is accepted by winning master */
					if ((r_grant_q == 2'd0 && (!s0_rvalid || s0_rready)) ||
					    (r_grant_q == 2'd1 && (!s1_rvalid || s1_rready)) ||
					    (r_grant_q == 2'd2 && (!s2_rvalid || s2_rready))) begin
						mr_q <= MR_IDLE;
					end
				end

				default: mr_q <= MR_IDLE;
			endcase
		end
	end

	/* verilator lint_off UNUSEDSIGNAL */
	wire unused_ok = &{1'b0, s0_awaddr[A_W-1:30], s0_araddr[A_W-1:30], s0_awlen[7], s0_arlen[7],
	                   s0_awsize, s0_arsize, s1_awaddr[A_W-1:30], s1_araddr[A_W-1:30],
	                   s2_awaddr[A_W-1:30], s2_araddr[A_W-1:30], m_bid, m_rid};
	/* verilator lint_on UNUSEDSIGNAL */
endmodule

/* ============================================================================
 * 5. mp_soc_xbar: Unified Moonphaser SoC Interconnect Top
 * ============================================================================ */
module mp_soc_xbar #(
	parameter A_W = 36
) (
	input  wire           clk,
	input  wire           rst_n,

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
	output wire           m_gpu_rready
);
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

	mp_cpu_axi128_split #(.A_W(A_W), .ID_W(8)) u_cpu_split (
		.clk          (clk),          .rst_n        (rst_n),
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
		.mmio_rready  (cm_rready)
	);

	mp_mmio_demux #(.A_W(A_W)) u_mmio_demux (
		.clk        (clk),         .rst_n      (rst_n),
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
		.m6_rdata   (g32_rdata),   .m6_rresp   (g32_rresp),   .m6_rvalid  (g32_rvalid), .m6_rready  (g32_rready)
	);

	mp_axil32_to_gpu64 u_gpu_bar0 (
		.clk       (clk),          .rst_n     (rst_n),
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

	mp_mem_xbar_256 #(.A_W(A_W)) u_mem_xbar (
		.clk        (clk),          .rst_n      (rst_n),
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
