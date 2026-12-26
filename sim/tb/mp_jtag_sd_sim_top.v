/*
 * Moonphaser SoC v1 — End-to-End JTAG + Sukuna CPU + SDIO Simulation Top
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_jtag_sd_sim_top (
	input  wire         clk,
	input  wire         rst_n,

	/* JTAG BSCANE2 USER3 TAP interface */
	input  wire         tck,
	input  wire         tdi,
	output wire         tdo,
	input  wire         sel,
	input  wire         capture,
	input  wire         shift,
	input  wire         update,

	/* SDIO physical pins (connected to C++ SD card behavioral model) */
	output wire         sd_clk_o,
	input  wire         sd_cmd_i,
	output wire         sd_cmd_o,
	output wire         sd_cmd_oe,
	input  wire [3:0]   sd_dat_i,
	output wire [3:0]   sd_dat_o,
	output wire         sd_dat_oe,

	/* Debug monitors for SDIO_CLKDIV & SDIO_TIMEOUT register writes */
	output reg  [15:0]  dbg_sdio_clkdiv,
	output reg  [31:0]  dbg_sdio_clkdiv_wr_cnt,
	output reg  [31:0]  dbg_sdio_timeout,

	/* 256-bit AXI4 DDR4 port (connected to C++ DDR4 model) */
	output wire [3:0]   m_ddr_awid,
	output wire [29:0]  m_ddr_awaddr,
	output wire [7:0]   m_ddr_awlen,
	output wire [2:0]   m_ddr_awsize,
	output wire [1:0]   m_ddr_awburst,
	output wire [3:0]   m_ddr_awcache,
	output wire [2:0]   m_ddr_awprot,
	output wire         m_ddr_awvalid,
	input  wire         m_ddr_awready,
	output wire [255:0] m_ddr_wdata,
	output wire [31:0]  m_ddr_wstrb,
	output wire         m_ddr_wlast,
	output wire         m_ddr_wvalid,
	input  wire         m_ddr_wready,
	input  wire [3:0]   m_ddr_bid,
	input  wire [1:0]   m_ddr_bresp,
	input  wire         m_ddr_bvalid,
	output wire         m_ddr_bready,

	output wire [3:0]   m_ddr_arid,
	output wire [29:0]  m_ddr_araddr,
	output wire [7:0]   m_ddr_arlen,
	output wire [2:0]   m_ddr_arsize,
	output wire [1:0]   m_ddr_arburst,
	output wire [3:0]   m_ddr_arcache,
	output wire [2:0]   m_ddr_arprot,
	output wire         m_ddr_arvalid,
	input  wire         m_ddr_arready,
	input  wire [3:0]   m_ddr_rid,
	input  wire [255:0] m_ddr_rdata,
	input  wire [1:0]   m_ddr_rresp,
	input  wire         m_ddr_rlast,
	input  wire         m_ddr_rvalid,
	output wire         m_ddr_rready
);
	/* -------------------------------------------------------------------- */
	/* JTAG Debug Bridge + DDR Mux + Clean SoC Reset Gate                   */
	/* -------------------------------------------------------------------- */
	wire        cpu_hold_rst;
	wire        boot_ddr;
	wire        soc_rst_n_w;
	wire        uart_rx_inj_valid_unused;
	wire [7:0]  uart_rx_inj_byte_unused;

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

	mp_jtag_debug #(.UART_FIFO_LOG2(11)) u_jtag_dbg (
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
		.soc_rst_n_i         (soc_rst_n_w),
		.cpu_hold_rst_o      (cpu_hold_rst),
		.boot_ddr_o          (boot_ddr),
		.err_caps_i          (32'd0),
		.err_mmio_fault_i    (32'd0),
		.err_memerr_stat_i   (32'd0),
		.err_memerr_addr_lo_i(32'd0),
		.err_memerr_addr_hi_i(32'd0),
		.err_memerr_clr_o    (),
		.uart_snoop_valid_i (1'b0),
		.uart_snoop_byte_i  (8'd0),
		.uart_rx_inj_valid_o(uart_rx_inj_valid_unused),
		.uart_rx_inj_byte_o (uart_rx_inj_byte_unused),
		.m_ddr_awid         (jd_awid),    .m_ddr_awaddr (jd_awaddr),  .m_ddr_awlen  (jd_awlen),
		.m_ddr_awsize       (jd_awsize),  .m_ddr_awburst(jd_awburst), .m_ddr_awcache(jd_awcache),
		.m_ddr_awprot       (jd_awprot),  .m_ddr_awvalid(jd_awvalid), .m_ddr_awready(jd_awready),
		.m_ddr_wdata        (jd_wdata),   .m_ddr_wstrb  (jd_wstrb),   .m_ddr_wlast  (jd_wlast),
		.m_ddr_wvalid       (jd_wvalid),  .m_ddr_wready (jd_wready),  .m_ddr_bid    (jd_bid),
		.m_ddr_bresp        (jd_bresp),   .m_ddr_bvalid (jd_bvalid),  .m_ddr_bready (jd_bready),
		.m_ddr_arid         (jd_arid),    .m_ddr_araddr (jd_araddr),  .m_ddr_arlen  (jd_arlen),
		.m_ddr_arsize       (jd_arsize),  .m_ddr_arburst(jd_arburst), .m_ddr_arcache(jd_arcache),
		.m_ddr_arprot       (jd_arprot),  .m_ddr_arvalid(jd_arvalid), .m_ddr_arready(jd_arready),
		.m_ddr_rid          (jd_rid),     .m_ddr_rdata  (jd_rdata),   .m_ddr_rresp  (jd_rresp),
		.m_ddr_rlast        (jd_rlast),   .m_ddr_rvalid (jd_rvalid),  .m_ddr_rready (jd_rready)
	);

	/* S0 (CPU -> DDR4) wires into mp_jtag_ddr_mux */
	reg  [29:0]  s0_awaddr, s0_araddr;
	reg          s0_awvalid, s0_wvalid, s0_bready;
	reg          s0_arvalid, s0_rready;
	reg  [255:0] s0_wdata;
	reg  [31:0]  s0_wstrb;
	wire         s0_awready, s0_wready, s0_bvalid;
	wire [3:0]   s0_bid, s0_rid;
	wire [1:0]   s0_bresp, s0_rresp;
	wire         s0_arready, s0_rvalid, s0_rlast;
	wire [255:0] s0_rdata;

	mp_jtag_ddr_mux u_ddr_mux (
		.clk          (clk),
		.rst_n        (rst_n),
		.soc_rst_req_i(cpu_hold_rst),
		.soc_rst_n_o  (soc_rst_n_w),
		.s0_awid      (4'd0),       .s0_awaddr (s0_awaddr),  .s0_awlen  (8'd0),
		.s0_awsize    (3'b101),     .s0_awburst(2'b01),      .s0_awcache(4'd0), .s0_awprot(3'd0),
		.s0_awvalid   (s0_awvalid), .s0_awready(s0_awready),
		.s0_wdata     (s0_wdata),   .s0_wstrb  (s0_wstrb),   .s0_wlast  (1'b1),
		.s0_wvalid    (s0_wvalid),  .s0_wready (s0_wready),
		.s0_bid       (s0_bid),     .s0_bresp  (s0_bresp),   .s0_bvalid (s0_bvalid), .s0_bready(s0_bready),
		.s0_arid      (4'd0),       .s0_araddr (s0_araddr),  .s0_arlen  (8'd0),
		.s0_arsize    (3'b101),     .s0_arburst(2'b01),      .s0_arcache(4'd0), .s0_arprot(3'd0),
		.s0_arvalid   (s0_arvalid), .s0_arready(s0_arready),
		.s0_rid       (s0_rid),     .s0_rdata  (s0_rdata),   .s0_rresp  (s0_rresp),
		.s0_rlast     (s0_rlast),   .s0_rvalid (s0_rvalid),  .s0_rready (s0_rready),
		.s1_awid      (jd_awid),    .s1_awaddr (jd_awaddr),  .s1_awlen  (jd_awlen),
		.s1_awsize    (jd_awsize),  .s1_awburst(jd_awburst), .s1_awcache(jd_awcache), .s1_awprot(jd_awprot),
		.s1_awvalid   (jd_awvalid), .s1_awready(jd_awready),
		.s1_wdata     (jd_wdata),   .s1_wstrb  (jd_wstrb),   .s1_wlast  (jd_wlast),
		.s1_wvalid    (jd_wvalid),  .s1_wready (jd_wready),
		.s1_bid       (jd_bid),     .s1_bresp  (jd_bresp),   .s1_bvalid (jd_bvalid), .s1_bready(jd_bready),
		.s1_arid      (jd_arid),    .s1_araddr (jd_araddr),  .s1_arlen  (jd_arlen),
		.s1_arsize    (jd_arsize),  .s1_arburst(jd_arburst), .s1_arcache(jd_arcache), .s1_arprot(jd_arprot),
		.s1_arvalid   (jd_arvalid), .s1_arready(jd_arready),
		.s1_rid       (jd_rid),     .s1_rdata  (jd_rdata),   .s1_rresp  (jd_rresp),
		.s1_rlast     (jd_rlast),   .s1_rvalid (jd_rvalid),  .s1_rready (jd_rready),
		.m_awid       (m_ddr_awid),    .m_awaddr (m_ddr_awaddr),  .m_awlen  (m_ddr_awlen),
		.m_awsize     (m_ddr_awsize),  .m_awburst(m_ddr_awburst), .m_awcache(m_ddr_awcache), .m_awprot(m_ddr_awprot),
		.m_awvalid    (m_ddr_awvalid), .m_awready(m_ddr_awready),
		.m_wdata      (m_ddr_wdata),   .m_wstrb  (m_ddr_wstrb),   .m_wlast  (m_ddr_wlast),
		.m_wvalid     (m_ddr_wvalid),  .m_wready (m_ddr_wready),
		.m_bid        (m_ddr_bid),     .m_bresp  (m_ddr_bresp),   .m_bvalid (m_ddr_bvalid), .m_bready(m_ddr_bready),
		.m_arid       (m_ddr_arid),    .m_araddr (m_ddr_araddr),  .m_arlen  (m_ddr_arlen),
		.m_arsize     (m_ddr_arsize),  .m_arburst(m_ddr_arburst), .m_arcache(m_ddr_arcache), .m_arprot(m_ddr_arprot),
		.m_arvalid    (m_ddr_arvalid), .m_arready(m_ddr_arready),
		.m_rid        (m_ddr_rid),     .m_rdata  (m_ddr_rdata),   .m_rresp  (m_ddr_rresp),
		.m_rlast      (m_ddr_rlast),   .m_rvalid (m_ddr_rvalid),  .m_rready (m_ddr_rready)
	);

	wire soc_rst_n = rst_n && soc_rst_n_w;

	/* -------------------------------------------------------------------- */
	/* Sukuna RV64G CPU (RESET_PC = 0x0001_0000 -> boot_ddr trampoline)     */
	/* -------------------------------------------------------------------- */
	wire         cpu_awvalid, cpu_wvalid, cpu_wlast, cpu_bready;
	wire         cpu_arvalid, cpu_rready;
	wire [63:0]  cpu_awaddr, cpu_araddr;
	wire [7:0]   cpu_awid, cpu_arid, cpu_awlen, cpu_arlen;
	wire [2:0]   cpu_awsize, cpu_arsize, cpu_awprot, cpu_arprot;
	wire [1:0]   cpu_awburst, cpu_arburst;
	wire         cpu_awlock, cpu_arlock;
	wire [3:0]   cpu_awcache, cpu_arcache, cpu_awqos, cpu_arqos;
	wire [127:0] cpu_wdata;
	wire [15:0]  cpu_wstrb;

	reg          cpu_awready, cpu_wready, cpu_bvalid;
	reg  [7:0]   cpu_bid;
	reg  [1:0]   cpu_bresp;
	reg          cpu_arready, cpu_rvalid, cpu_rlast;
	reg  [7:0]   cpu_rid;
	reg  [127:0] cpu_rdata;
	reg  [1:0]   cpu_rresp;

	wire         sdio_irq;

	sukuna_top #(
		.NUM_SOURCES(32),
		.RESET_PC   (64'h0000_0000_0001_0000)
	) u_cpu (
		.clk_i        (clk),
		.rst_ni       (soc_rst_n),
		.enable_i     (1'b1),
		.ext_irq_i    ({29'd0, sdio_irq, 2'd0}),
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

	/* -------------------------------------------------------------------- */
	/* mp_sdio (4-bit SDIO Controller @ 0x1002_0000)                        */
	/* -------------------------------------------------------------------- */
	reg  [15:0] sd_awaddr, sd_araddr;
	reg         sd_awvalid, sd_wvalid, sd_bready;
	reg         sd_arvalid, sd_rready;
	reg  [31:0] sd_wdata;
	reg  [3:0]  sd_wstrb;
	wire        sd_awready, sd_wready, sd_bvalid;
	wire [1:0]  sd_bresp, sd_rresp;
	wire        sd_arready, sd_rvalid;
	wire [31:0] sd_rdata;

	mp_sdio #(.DEFAULT_CLKDIV(16'd124)) u_sdio (
		.clk          (clk),
		.rst_n        (soc_rst_n),
		.s_axi_awaddr (sd_awaddr),  .s_axi_awprot (3'b000),
		.s_axi_awvalid(sd_awvalid), .s_axi_awready(sd_awready),
		.s_axi_wdata  (sd_wdata),   .s_axi_wstrb  (sd_wstrb),
		.s_axi_wvalid (sd_wvalid),  .s_axi_wready (sd_wready),
		.s_axi_bresp  (sd_bresp),   .s_axi_bvalid (sd_bvalid), .s_axi_bready(sd_bready),
		.s_axi_araddr (sd_araddr),  .s_axi_arprot (3'b000),
		.s_axi_arvalid(sd_arvalid), .s_axi_arready(sd_arready),
		.s_axi_rdata  (sd_rdata),   .s_axi_rresp  (sd_rresp),
		.s_axi_rvalid (sd_rvalid),  .s_axi_rready (sd_rready),
		.sd_clk_o     (sd_clk_o),
		.sd_cmd_i     (sd_cmd_i),
		.sd_cmd_o     (sd_cmd_o),
		.sd_cmd_oe    (sd_cmd_oe),
		.sd_dat_i     (sd_dat_i),
		.sd_dat_o     (sd_dat_o),
		.sd_dat_oe    (sd_dat_oe),
		.irq_o        (sdio_irq)
	);

	/* -------------------------------------------------------------------- */
	/* Lightweight CPU AXI4 128-bit -> Boot Trampoline / mp_sdio / DDR S0   */
	/* -------------------------------------------------------------------- */
	localparam [2:0] TGT_DDR     = 3'd0;
	localparam [2:0] TGT_SDIO    = 3'd1;
	localparam [2:0] TGT_BOOT    = 3'd2;
	localparam [2:0] TGT_SYSREGS = 3'd3;
	localparam [2:0] TGT_ERR     = 3'd4;

	function [2:0] decode_tgt;
		input [63:0] a;
		begin
			if (a >= 64'h0000_0000_8000_0000 && a < 64'h0000_0000_C000_0000)
				decode_tgt = TGT_DDR;
			else if (a >= 64'h0000_0000_1002_0000 && a < 64'h0000_0000_1003_0000)
				decode_tgt = TGT_SDIO;
			else if (a >= 64'h0000_0000_1001_0000 && a < 64'h0000_0000_1002_0000)
				decode_tgt = TGT_SYSREGS;
			else if (a >= 64'h0000_0000_0001_0000 && a < 64'h0000_0000_0001_8000)
				decode_tgt = TGT_BOOT;
			else
				decode_tgt = TGT_ERR;
		end
	endfunction

	/* Write channel FSM */
	localparam [2:0] CW_IDLE      = 3'd0;
	localparam [2:0] CW_DATA      = 3'd1;
	localparam [2:0] CW_DDR_ISSUE = 3'd2;
	localparam [2:0] CW_DDR_RESP  = 3'd3;
	localparam [2:0] CW_SD_ISSUE  = 3'd4;
	localparam [2:0] CW_SD_RESP   = 3'd5;
	localparam [2:0] CW_B_SEND    = 3'd6;

	reg [2:0]  cw_st;
	reg [2:0]  cw_tgt;
	reg [63:0] cw_addr;
	reg [7:0]  cw_id;
	reg [1:0]  cw_resp;
	reg        cw_last;

	always @(posedge clk or negedge soc_rst_n) begin
		if (!soc_rst_n) begin
			cw_st       <= CW_IDLE;
			cw_tgt      <= TGT_DDR;
			cw_addr     <= 64'd0;
			cw_id       <= 8'd0;
			cw_resp     <= 2'b00;
			cw_last     <= 1'b0;
			cpu_awready <= 1'b0;
			cpu_wready  <= 1'b0;
			cpu_bvalid  <= 1'b0;
			cpu_bid     <= 8'd0;
			cpu_bresp   <= 2'b00;
			s0_awaddr   <= 30'd0;
			s0_awvalid  <= 1'b0;
			s0_wdata    <= 256'd0;
			s0_wstrb    <= 32'd0;
			s0_wvalid   <= 1'b0;
			s0_bready   <= 1'b0;
			sd_awaddr   <= 16'd0;
			sd_awvalid  <= 1'b0;
			sd_wdata    <= 32'd0;
			sd_wstrb    <= 4'd0;
			sd_wvalid   <= 1'b0;
			sd_bready   <= 1'b0;
		end else begin
			case (cw_st)
			CW_IDLE: begin
				cpu_bvalid <= 1'b0;
				if (cpu_awvalid && cpu_awready) begin
					cpu_awready <= 1'b0;
					cw_tgt      <= decode_tgt(cpu_awaddr);
					cw_addr     <= cpu_awaddr;
					cw_id       <= cpu_awid;
					cw_resp     <= 2'b00;
					cpu_wready  <= 1'b1;
					cw_st       <= CW_DATA;
				end else begin
					cpu_awready <= 1'b1;
				end
			end
			CW_DATA: begin
				if (cpu_wvalid && cpu_wready) begin
					cpu_wready <= 1'b0;
					cw_last    <= cpu_wlast;
					if (cw_tgt == TGT_DDR) begin
						s0_awaddr  <= {cw_addr[29:5], 5'b00000};
						s0_awvalid <= 1'b1;
						s0_wdata   <= cw_addr[4] ? {cpu_wdata, 128'd0} : {128'd0, cpu_wdata};
						s0_wstrb   <= cw_addr[4] ? {cpu_wstrb, 16'd0}  : {16'd0, cpu_wstrb};
						s0_wvalid  <= 1'b1;
						s0_bready  <= 1'b1;
						cw_st      <= CW_DDR_ISSUE;
					end else if (cw_tgt == TGT_SDIO) begin
						sd_awaddr  <= {cw_addr[15:2], 2'b00};
						sd_awvalid <= 1'b1;
						case (cw_addr[3:2])
						2'd0: begin sd_wdata <= cpu_wdata[31:0];   sd_wstrb <= cpu_wstrb[3:0];   end
						2'd1: begin sd_wdata <= cpu_wdata[63:32];  sd_wstrb <= cpu_wstrb[7:4];   end
						2'd2: begin sd_wdata <= cpu_wdata[95:64];  sd_wstrb <= cpu_wstrb[11:8];  end
						2'd3: begin sd_wdata <= cpu_wdata[127:96]; sd_wstrb <= cpu_wstrb[15:12]; end
						endcase
						sd_wvalid  <= 1'b1;
						sd_bready  <= 1'b1;
						cw_st      <= CW_SD_ISSUE;
					end else begin
						cw_resp <= 2'b11; /* DECERR */
						if (cpu_wlast) begin
							cpu_bid    <= cw_id;
							cpu_bresp  <= 2'b11;
							cpu_bvalid <= 1'b1;
							cw_st      <= CW_B_SEND;
						end else begin
							cw_addr    <= cw_addr + 64'd16;
							cpu_wready <= 1'b1;
						end
					end
				end
			end
			CW_DDR_ISSUE: begin
				if (s0_awvalid && s0_awready) s0_awvalid <= 1'b0;
				if (s0_wvalid  && s0_wready)  s0_wvalid  <= 1'b0;
				if ((!s0_awvalid || s0_awready) && (!s0_wvalid || s0_wready))
					cw_st <= CW_DDR_RESP;
			end
			CW_DDR_RESP: begin
				if (s0_bvalid && s0_bready) begin
					s0_bready <= 1'b0;
					if (s0_bresp != 2'b00)
						cw_resp <= s0_bresp;
					if (cw_last) begin
						cpu_bid    <= cw_id;
						cpu_bresp  <= (s0_bresp != 2'b00) ? s0_bresp : cw_resp;
						cpu_bvalid <= 1'b1;
						cw_st      <= CW_B_SEND;
					end else begin
						cw_addr    <= cw_addr + 64'd16;
						cpu_wready <= 1'b1;
						cw_st      <= CW_DATA;
					end
				end
			end
			CW_SD_ISSUE: begin
				if (sd_awvalid && sd_awready) sd_awvalid <= 1'b0;
				if (sd_wvalid  && sd_wready)  sd_wvalid  <= 1'b0;
				if ((!sd_awvalid || sd_awready) && (!sd_wvalid || sd_wready))
					cw_st <= CW_SD_RESP;
			end
			CW_SD_RESP: begin
				if (sd_bvalid && sd_bready) begin
					sd_bready <= 1'b0;
					if (cw_last) begin
						cpu_bid    <= cw_id;
						cpu_bresp  <= sd_bresp;
						cpu_bvalid <= 1'b1;
						cw_st      <= CW_B_SEND;
					end else begin
						cw_addr    <= cw_addr + 64'd16;
						cpu_wready <= 1'b1;
						cw_st      <= CW_DATA;
					end
				end
			end
			default: begin /* CW_B_SEND */
				if (cpu_bvalid && cpu_bready) begin
					cpu_bvalid  <= 1'b0;
					cpu_awready <= 1'b1;
					cw_st       <= CW_IDLE;
				end
			end
			endcase
		end
	end

	/* Read channel FSM */
	localparam [2:0] CR_IDLE     = 3'd0;
	localparam [2:0] CR_DDR_AR   = 3'd1;
	localparam [2:0] CR_DDR_R    = 3'd2;
	localparam [2:0] CR_SD_AR    = 3'd3;
	localparam [2:0] CR_SD_R     = 3'd4;
	localparam [2:0] CR_R_SEND   = 3'd5;

	reg [2:0]  cr_st;
	reg [2:0]  cr_tgt;
	reg [63:0] cr_addr;
	reg [7:0]  cr_id;
	reg [7:0]  cr_rem;

	/* RV64-safe 3-instruction DDR4 trampoline at 0x10000..0x10008 -> 0x8000_0000 */
	wire [127:0] boot_trampoline_128 = boot_ddr
		? {32'h0000_0013, 32'h0002_8067, 32'h01F2_9293, 32'h0010_0293}
		: {32'h0000_006F, 32'h0000_006F, 32'h0000_006F, 32'h0000_006F};

	always @(posedge clk or negedge soc_rst_n) begin
		if (!soc_rst_n) begin
			cr_st       <= CR_IDLE;
			cr_tgt      <= TGT_DDR;
			cr_addr     <= 64'd0;
			cr_id       <= 8'd0;
			cr_rem      <= 8'd0;
			cpu_arready <= 1'b0;
			cpu_rvalid  <= 1'b0;
			cpu_rlast   <= 1'b0;
			cpu_rid     <= 8'd0;
			cpu_rdata   <= 128'd0;
			cpu_rresp   <= 2'b00;
			s0_araddr   <= 30'd0;
			s0_arvalid  <= 1'b0;
			s0_rready   <= 1'b0;
			sd_araddr   <= 16'd0;
			sd_arvalid  <= 1'b0;
			sd_rready   <= 1'b0;
		end else begin
			case (cr_st)
			CR_IDLE: begin
				cpu_rvalid <= 1'b0;
				if (cpu_arvalid && cpu_arready) begin
					cpu_arready <= 1'b0;
					cr_tgt      <= decode_tgt(cpu_araddr);
					cr_addr     <= cpu_araddr;
					cr_id       <= cpu_arid;
					cr_rem      <= cpu_arlen;
					case (decode_tgt(cpu_araddr))
					TGT_DDR: begin
						s0_araddr  <= {cpu_araddr[29:5], 5'b00000};
						s0_arvalid <= 1'b1;
						s0_rready  <= 1'b1;
						cr_st      <= CR_DDR_AR;
					end
					TGT_SDIO: begin
						sd_araddr  <= {cpu_araddr[15:2], 2'b00};
						sd_arvalid <= 1'b1;
						sd_rready  <= 1'b1;
						cr_st      <= CR_SD_AR;
					end
					TGT_BOOT: begin
						cpu_rid    <= cpu_arid;
						cpu_rdata  <= (cpu_araddr[14:4] == 11'd0) ? boot_trampoline_128 : 128'd0;
						cpu_rresp  <= 2'b00;
						cpu_rlast  <= (cpu_arlen == 8'd0);
						cpu_rvalid <= 1'b1;
						cr_st      <= CR_R_SEND;
					end
					TGT_SYSREGS: begin
						cpu_rid    <= cpu_arid;
						/* 0x1001_001C = CLK_FREQ_PERIPH (100 MHz); 0x1001_0000 = SOC_ID ("MPS1") */
						cpu_rdata  <= (cpu_araddr[7:2] == 6'd7) ? {4{32'd100_000_000}} :
						              (cpu_araddr[7:2] == 6'd0) ? {4{32'h4D50_5331}} : 128'd0;
						cpu_rresp  <= 2'b00;
						cpu_rlast  <= (cpu_arlen == 8'd0);
						cpu_rvalid <= 1'b1;
						cr_st      <= CR_R_SEND;
					end
					default: begin
						cpu_rid    <= cpu_arid;
						cpu_rdata  <= 128'd0;
						cpu_rresp  <= 2'b11; /* DECERR */
						cpu_rlast  <= (cpu_arlen == 8'd0);
						cpu_rvalid <= 1'b1;
						cr_st      <= CR_R_SEND;
					end
					endcase
				end else begin
					cpu_arready <= 1'b1;
				end
			end
			CR_DDR_AR: begin
				if (s0_arvalid && s0_arready) begin
					s0_arvalid <= 1'b0;
					cr_st      <= CR_DDR_R;
				end
			end
			CR_DDR_R: begin
				if (s0_rvalid && s0_rready) begin
					s0_rready  <= 1'b0;
					cpu_rid    <= cr_id;
					cpu_rdata  <= cr_addr[4] ? s0_rdata[255:128] : s0_rdata[127:0];
					cpu_rresp  <= s0_rresp;
					cpu_rlast  <= (cr_rem == 8'd0);
					cpu_rvalid <= 1'b1;
					cr_st      <= CR_R_SEND;
				end
			end
			CR_SD_AR: begin
				if (sd_arvalid && sd_arready) begin
					sd_arvalid <= 1'b0;
					cr_st      <= CR_SD_R;
				end
			end
			CR_SD_R: begin
				if (sd_rvalid && sd_rready) begin
					sd_rready  <= 1'b0;
					cpu_rid    <= cr_id;
					cpu_rdata  <= {4{sd_rdata}};
					cpu_rresp  <= sd_rresp;
					cpu_rlast  <= (cr_rem == 8'd0);
					cpu_rvalid <= 1'b1;
					cr_st      <= CR_R_SEND;
				end
			end
			default: begin /* CR_R_SEND */
				if (cpu_rvalid && cpu_rready) begin
					cpu_rvalid <= 1'b0;
					if (cr_rem == 8'd0) begin
						cpu_arready <= 1'b1;
						cr_st       <= CR_IDLE;
					end else begin
						cr_rem  <= cr_rem - 8'd1;
						cr_addr <= cr_addr + 64'd16;
						if (cr_tgt == TGT_DDR) begin
							s0_araddr  <= {cr_addr[29:5] + (cr_addr[4] ? 25'd1 : 25'd0), 5'b00000};
							s0_arvalid <= 1'b1;
							s0_rready  <= 1'b1;
							cr_st      <= CR_DDR_AR;
						end else if (cr_tgt == TGT_BOOT) begin
							cpu_rdata  <= 128'd0;
							cpu_rresp  <= 2'b00;
							cpu_rlast  <= (cr_rem == 8'd1);
							cpu_rvalid <= 1'b1;
						end else begin
							cpu_rdata  <= 128'd0;
							cpu_rresp  <= 2'b11;
							cpu_rlast  <= (cr_rem == 8'd1);
							cpu_rvalid <= 1'b1;
						end
					end
				end
			end
			endcase
		end
	end

	/* Track SDIO_CLKDIV (0x04) & SDIO_TIMEOUT (0x38) writes for testbench verification */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			dbg_sdio_clkdiv        <= 16'd124;
			dbg_sdio_clkdiv_wr_cnt <= 32'd0;
			dbg_sdio_timeout       <= 32'd5_000_000;
		end else if ((cw_st == CW_SD_RESP) && sd_bvalid && sd_bready) begin
			if (sd_awaddr[7:2] == 6'd1) begin
				dbg_sdio_clkdiv        <= sd_wdata[15:0];
				dbg_sdio_clkdiv_wr_cnt <= dbg_sdio_clkdiv_wr_cnt + 32'd1;
			end else if (sd_awaddr[7:2] == 6'd14) begin
				dbg_sdio_timeout       <= sd_wdata;
			end
		end
	end

	/* verilator lint_off UNUSEDSIGNAL */
	wire unused_ok = &{1'b0,
	                   uart_rx_inj_valid_unused, uart_rx_inj_byte_unused,
	                   s0_bid, s0_rid, s0_rlast,
	                   cpu_awlen, cpu_awsize, cpu_awburst, cpu_awlock,
	                   cpu_awcache, cpu_awprot, cpu_awqos,
	                   cpu_arsize, cpu_arburst, cpu_arlock,
	                   cpu_arcache, cpu_arprot, cpu_arqos};
	/* verilator lint_on UNUSEDSIGNAL */
endmodule

`default_nettype wire
