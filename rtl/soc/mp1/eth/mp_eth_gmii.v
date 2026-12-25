/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_eth_gmii: Realtek RTL8211EG 1000BASE-T / 100BASE-TX GMII/MII Ethernet MAC.
 * Base: 0x1004_0000 (64 KiB window, 32-bit AXI4-Lite slave + 64-bit AXI4 DMA Master).
 *
 * Architecture:
 *   - Register / DMA domain: `clk` (`periph_clk` = 100 MHz)
 *   - GMII TX domain       : `eth_gtx_clk_i` (125 MHz for 1000M GMII; optional 100M MII nibble mode)
 *   - GMII RX domain       : `eth_rx_clk_i`  (125 MHz for 1000M GMII / 25 MHz for 100M MII)
 *   - Self-contained Gray-code async CDC FIFOs between `clk` and TX/RX PHY clock domains
 *   - Hardware IEEE 802.3 CRC-32 FCS generator (TX) and checker (RX, bad-CRC drop)
 *   - Automatic 60-byte minimum payload padding on TX + 12-byte Inter-Frame Gap (IFG)
 *   - IEEE 802.3 Clause 22 MDC/MDIO Master (`mp_eth_mdio`)
 *   - TX & RX 16-byte Ring Descriptor DMA Engine (`mp_eth_dma`, 64-bit AXI4 Master)
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_eth_afifo #(
	parameter W           = 10,
	parameter DEPTH_LOG2  = 11,
	parameter ASYNC_W_RST = 0
) (
	input  wire         w_clk,
	input  wire         w_rst_n,
	input  wire         w_valid,
	output wire         w_ready,
	input  wire [W-1:0] w_data,

	input  wire         r_clk,
	input  wire         r_rst_n,
	output wire         r_valid,
	input  wire         r_ready,
	output wire [W-1:0] r_data
);
	localparam P     = DEPTH_LOG2 + 1;
	localparam DEPTH = (1 << DEPTH_LOG2);

	(* ram_style = "block" *) reg [W-1:0] mem [0:DEPTH-1];

	reg [P-1:0] w_bin, w_gray;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] w_rgray1, w_rgray2;

	reg [P-1:0] r_bin, r_gray;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] r_wgray1, r_wgray2;

	wire         w_push      = w_valid && w_ready;
	wire [P-1:0] w_bin_next  = w_bin + {{(P-1){1'b0}}, w_push};
	wire [P-1:0] w_gray_next = w_bin_next ^ (w_bin_next >> 1);
	wire [P-1:0] full_gray   = {~w_rgray2[P-1:P-2], w_rgray2[P-3:0]};

	assign w_ready = (w_gray != full_gray);

	always @(posedge w_clk) begin
		if (w_push)
			mem[w_bin[DEPTH_LOG2-1:0]] <= w_data;
	end

	generate
		if (ASYNC_W_RST != 0) begin : g_w_arst
			always @(posedge w_clk or negedge w_rst_n) begin
				if (!w_rst_n) begin
					w_bin    <= {P{1'b0}};
					w_gray   <= {P{1'b0}};
					w_rgray1 <= {P{1'b0}};
					w_rgray2 <= {P{1'b0}};
				end else begin
					w_bin    <= w_bin_next;
					w_gray   <= w_gray_next;
					w_rgray1 <= r_gray;
					w_rgray2 <= w_rgray1;
				end
			end
		end else begin : g_w_srst
			always @(posedge w_clk) begin
				if (!w_rst_n) begin
					w_bin    <= {P{1'b0}};
					w_gray   <= {P{1'b0}};
					w_rgray1 <= {P{1'b0}};
					w_rgray2 <= {P{1'b0}};
				end else begin
					w_bin    <= w_bin_next;
					w_gray   <= w_gray_next;
					w_rgray1 <= r_gray;
					w_rgray2 <= w_rgray1;
				end
			end
		end
	endgenerate

	/* Synchronous-read BRAM + 2-entry FWFT output stage (zero bubbles, 100% throughput) */
	reg         ram_v;
	reg [W-1:0] ram_d;
	reg         out_v, skid_v;
	reg [W-1:0] out_q, skid_q;

	wire       out_pop = out_v && r_ready;
	wire [1:0] occ_now = {1'b0, out_v} + {1'b0, skid_v} + {1'b0, ram_v} - {1'b0, out_pop};
	wire       ram_has = (r_gray != r_wgray2);
	wire       ram_ren = ram_has && (occ_now <= 2'd1);

	wire [P-1:0] r_bin_next  = r_bin + {{(P-1){1'b0}}, ram_ren};
	wire [P-1:0] r_gray_next = r_bin_next ^ (r_bin_next >> 1);

	always @(posedge r_clk) begin
		if (ram_ren)
			ram_d <= mem[r_bin[DEPTH_LOG2-1:0]];
	end

	always @(posedge r_clk) begin
		if (!r_rst_n) begin
			r_bin    <= {P{1'b0}};
			r_gray   <= {P{1'b0}};
			r_wgray1 <= {P{1'b0}};
			r_wgray2 <= {P{1'b0}};
			ram_v    <= 1'b0;
			out_v    <= 1'b0;
			skid_v   <= 1'b0;
			out_q    <= {W{1'b0}};
			skid_q   <= {W{1'b0}};
		end else begin
			r_bin    <= r_bin_next;
			r_gray   <= r_gray_next;
			r_wgray1 <= w_gray;
			r_wgray2 <= r_wgray1;
			ram_v    <= ram_ren;

			if (!out_v) begin
				/* Output empty: accept incoming ram_d directly */
				if (ram_v) begin
					out_v <= 1'b1;
					out_q <= ram_d;
				end
			end else if (out_pop) begin
				/* Output consumed: shift skid -> out, ram -> skid/out */
				if (skid_v) begin
					out_q <= skid_q;
					if (ram_v) begin
						skid_v <= 1'b1;
						skid_q <= ram_d;
					end else begin
						skid_v <= 1'b0;
					end
				end else if (ram_v) begin
					out_q <= ram_d;
				end else begin
					out_v <= 1'b0;
				end
			end else begin
				/* Output stalled: park incoming ram_d in skid */
				if (ram_v) begin
					skid_v <= 1'b1;
					skid_q <= ram_d;
				end
			end
		end
	end

	assign r_valid = out_v;
	assign r_data  = out_q;
endmodule

module mp_eth_gmii #(
	parameter         A_W              = 36,
	parameter integer SPEED_WIN_CYCLES = 4096
) (
	input  wire            clk,
	input  wire            rst_n,

	/* AXI4-Lite 32-bit Control Slave */
	input  wire [15:0]     s_axi_awaddr,
	input  wire [2:0]      s_axi_awprot,
	input  wire            s_axi_awvalid,
	output wire            s_axi_awready,
	input  wire [31:0]     s_axi_wdata,
	input  wire [3:0]      s_axi_wstrb,
	input  wire            s_axi_wvalid,
	output wire            s_axi_wready,
	output wire [1:0]      s_axi_bresp,
	output reg             s_axi_bvalid,
	input  wire            s_axi_bready,

	input  wire [15:0]     s_axi_araddr,
	input  wire [2:0]      s_axi_arprot,
	input  wire            s_axi_arvalid,
	output wire            s_axi_arready,
	output reg  [31:0]     s_axi_rdata,
	output wire [1:0]      s_axi_rresp,
	output reg             s_axi_rvalid,
	input  wire            s_axi_rready,

	/* 64-bit AXI4 DMA Master */
	output wire [3:0]      m_axi_awid,
	output wire [A_W-1:0]  m_axi_awaddr,
	output wire [7:0]      m_axi_awlen,
	output wire [2:0]      m_axi_awsize,
	output wire [1:0]      m_axi_awburst,
	output wire [3:0]      m_axi_awcache,
	output wire [2:0]      m_axi_awprot,
	output wire            m_axi_awvalid,
	input  wire            m_axi_awready,

	output wire [63:0]     m_axi_wdata,
	output wire [7:0]      m_axi_wstrb,
	output wire            m_axi_wlast,
	output wire            m_axi_wvalid,
	input  wire            m_axi_wready,

	input  wire [3:0]      m_axi_bid,
	input  wire [1:0]      m_axi_bresp,
	input  wire            m_axi_bvalid,
	output wire            m_axi_bready,

	output wire [3:0]      m_axi_arid,
	output wire [A_W-1:0]  m_axi_araddr,
	output wire [7:0]      m_axi_arlen,
	output wire [2:0]      m_axi_arsize,
	output wire [1:0]      m_axi_arburst,
	output wire [3:0]      m_axi_arcache,
	output wire [2:0]      m_axi_arprot,
	output wire            m_axi_arvalid,
	input  wire            m_axi_arready,

	input  wire [3:0]      m_axi_rid,
	input  wire [63:0]     m_axi_rdata,
	input  wire [1:0]      m_axi_rresp,
	input  wire            m_axi_rlast,
	input  wire            m_axi_rvalid,
	output wire            m_axi_rready,

	/* GMII / MII PHY Interface (RTL8211EG) */
	input  wire            eth_gtx_clk_i,   /* 125 MHz reference TX clock */
	input  wire            eth_gtx_rst_ni,  /* Reset synced to eth_gtx_clk_i */
	output wire            eth_gtx_clk_o,   /* 125 MHz output clock to PHY */
	input  wire            eth_tx_clk_i,    /* 25 MHz MII TX clock from PHY (100M) */
	(* IOB = "TRUE" *) output reg             eth_tx_en_o,
	(* IOB = "TRUE" *) output reg             eth_tx_er_o,
	(* IOB = "TRUE" *) output reg  [7:0]      eth_txd_o,

	input  wire            eth_rx_clk_i,    /* 125/25 MHz RX clock from PHY */
	input  wire            eth_rx_dv_i,
	input  wire            eth_rx_er_i,
	input  wire [7:0]      eth_rxd_i,

	output wire            eth_rst_no,      /* PHY active-low reset (ETHPL_RSTB) */

	/* MDIO Interface (Clause 22) */
	output wire            eth_mdc_o,
	input  wire            eth_mdio_i,
	output wire            eth_mdio_o,
	output wire            eth_mdio_oe,

	/* Level Interrupt */
	output wire            irq_o
);
	/* -------------------------------------------------------------------- */
	/* AXI4-Lite Handshake                                                  */
	/* -------------------------------------------------------------------- */
	reg        rst_done_q;
	reg        aw_held;
	reg [15:0] aw_addr_q;
	reg        w_held;
	reg [31:0] w_data_q;
	reg [3:0]  w_strb_q;

	/* Gate ready outputs during reset so soft-reset never accepts requests */
	assign s_axi_awready = rst_done_q && !aw_held && !s_axi_bvalid;
	assign s_axi_wready  = rst_done_q && !w_held  && !s_axi_bvalid;
	assign s_axi_bresp   = 2'b00;

	wire aw_fire = s_axi_awvalid && s_axi_awready;
	wire w_fire  = s_axi_wvalid  && s_axi_wready;

	wire        wr_do   = (aw_held || aw_fire) && (w_held || w_fire) && !s_axi_bvalid;
	wire [15:0] wr_addr = aw_held ? aw_addr_q : s_axi_awaddr;
	wire [31:0] wr_data = w_held  ? w_data_q  : s_axi_wdata;
	wire [3:0]  wr_strb = w_held  ? w_strb_q  : s_axi_wstrb;

	assign s_axi_arready = rst_done_q && !s_axi_rvalid;
	assign s_axi_rresp   = 2'b00;
	wire   rd_do         = s_axi_arvalid && s_axi_arready;

	/* -------------------------------------------------------------------- */
	/* Control, Ring & MDIO Registers                                       */
	/* -------------------------------------------------------------------- */
	reg        tx_en_q;
	reg        rx_en_q;
	reg        speed_100_q;
	reg        tx_crc_en_q;
	reg        tx_pad_en_q;
	reg        rx_drop_bad_crc_q;
	reg        rx_strip_fcs_q;
	reg        phy_rst_n_q;

	reg [4:0]  irq_stat_q;
	reg [4:0]  irq_en_q;
	reg [31:0] mac_lo_q;
	reg [15:0] mac_hi_q;
	reg        promisc_q;

	reg [A_W-1:0] tx_ring_base_q;
	reg [8:0]     tx_ring_len_q;
	reg [7:0]     tx_ring_tail_q;

	reg [A_W-1:0] rx_ring_base_q;
	reg [8:0]     rx_ring_len_q;
	reg [7:0]     rx_ring_tail_q;

	reg [4:0]  mdio_regad_q;
	reg [4:0]  mdio_phyad_q;
	reg        mdio_write_q;
	reg [7:0]  mdio_clkdiv_q;
	reg [15:0] mdio_wdata_q;

	wire sw_reset_pulse   = wr_do && (wr_addr[7:2] == 6'd0)  && wr_strb[1] && wr_data[15];
	wire mdio_start_pulse = wr_do && (wr_addr[7:2] == 6'd16) && wr_strb[1] && wr_data[15] && !mdio_busy;

	/* Stretched glitch-free 2-phase CDC soft-reset sequencer (clk domain):
	 *   Phase 1 (cnt 24..9): BOTH clk-side and PHY-side FIFOs held in reset (>= 4x 25 MHz clks)
	 *   Phase 2 (cnt  8..1): clk-side released while PHY-side still held in reset (all ptrs == 0)
	 *   Done    (cnt  0)   : PHY-side released cleanly with zero stale FIFO entries. */
	reg [4:0] sw_rst_cnt_q;
	reg       clk_cdc_rst_nq;
	reg       phy_cdc_rst_nq;
	reg       rx_cdc_rst_nq;
	wire      sw_rst_active = (sw_rst_cnt_q != 5'd0);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			sw_rst_cnt_q   <= 5'd0;
			clk_cdc_rst_nq <= 1'b0;
			phy_cdc_rst_nq <= 1'b0;
			rx_cdc_rst_nq  <= 1'b0;
		end else if (sw_reset_pulse) begin
			sw_rst_cnt_q   <= 5'd24;
			clk_cdc_rst_nq <= 1'b0;
			phy_cdc_rst_nq <= 1'b0;
			rx_cdc_rst_nq  <= 1'b0;
		end else if (sw_rst_cnt_q != 5'd0) begin
			sw_rst_cnt_q   <= sw_rst_cnt_q - 5'd1;
			clk_cdc_rst_nq <= (sw_rst_cnt_q <= 5'd9);
			phy_cdc_rst_nq <= (sw_rst_cnt_q == 5'd1);
			rx_cdc_rst_nq  <= (sw_rst_cnt_q == 5'd1);
		end else begin
			clk_cdc_rst_nq <= 1'b1;
			phy_cdc_rst_nq <= 1'b1;
			rx_cdc_rst_nq  <= 1'b1;
		end
	end

	assign eth_rst_no    = phy_rst_n_q;
	assign eth_gtx_clk_o = eth_gtx_clk_i;
	assign irq_o         = |(irq_stat_q & irq_en_q);

	/* -------------------------------------------------------------------- */
	/* MDIO Master                                                          */
	/* -------------------------------------------------------------------- */
	wire        mdio_busy;
	wire        mdio_done;
	wire [15:0] mdio_rdata;

	mp_eth_mdio u_mdio (
		.clk     (clk),
		.rst_n   (rst_n),
		.start_i (mdio_start_pulse),
		.write_i (wr_strb[1] ? wr_data[13]   : mdio_write_q),
		.phyad_i (wr_strb[1] ? wr_data[12:8] : mdio_phyad_q),
		.regad_i (wr_strb[0] ? wr_data[4:0]  : mdio_regad_q),
		.wdata_i (mdio_wdata_q),
		.clkdiv_i(wr_strb[2] ? wr_data[23:16] : mdio_clkdiv_q),
		.busy_o  (mdio_busy),
		.done_o  (mdio_done),
		.rdata_o (mdio_rdata),
		.mdc_o   (eth_mdc_o),
		.mdio_i  (eth_mdio_i),
		.mdio_o  (eth_mdio_o),
		.mdio_oe (eth_mdio_oe)
	);

	/* -------------------------------------------------------------------- */
	/* Ring Descriptor DMA Engine                                           */
	/* -------------------------------------------------------------------- */
	wire [7:0]  tx_ring_head;
	wire [7:0]  rx_ring_head;
	wire        dma_tx_busy;
	wire        dma_rx_busy;
	wire        dma_tx_halt;
	wire        irq_tx_done;
	wire        irq_rx_done;
	wire        irq_rx_crc_err;
	wire        irq_dma_err;
	wire [31:0] tx_pkt_cnt;
	wire [31:0] rx_pkt_cnt;
	wire [31:0] rx_crc_err_cnt;
	wire [31:0] rx_drop_cnt;

	wire        tx_cdc_w_valid, tx_cdc_w_ready;
	wire [9:0]  tx_cdc_w_data;
	wire        rx_cdc_r_valid, rx_cdc_r_ready;
	wire [35:0] rx_cdc_r_data;

	mp_eth_dma #(.A_W(A_W)) u_dma (
		.clk              (clk),
		.rst_n            (rst_n),
		.sw_reset_i       (sw_reset_pulse),
		.tx_en_i          (tx_en_q && !sw_rst_active),
		.rx_en_i          (rx_en_q && !sw_rst_active),
		.rx_drop_bad_crc_i(rx_drop_bad_crc_q),
		.rx_strip_fcs_i   (rx_strip_fcs_q),
		.promisc_i        (promisc_q),
		.mac_addr_i       ({mac_hi_q, mac_lo_q}),
		.tx_ring_base_i   (tx_ring_base_q),
		.tx_ring_len_i    (tx_ring_len_q),
		.tx_ring_tail_i   (tx_ring_tail_q),
		.tx_ring_head_o   (tx_ring_head),
		.rx_ring_base_i   (rx_ring_base_q),
		.rx_ring_len_i    (rx_ring_len_q),
		.rx_ring_tail_i   (rx_ring_tail_q),
		.rx_ring_head_o   (rx_ring_head),
		.tx_busy_o        (dma_tx_busy),
		.rx_busy_o        (dma_rx_busy),
		.tx_halt_o        (dma_tx_halt),
		.irq_tx_done_o    (irq_tx_done),
		.irq_rx_done_o    (irq_rx_done),
		.irq_rx_crc_err_o (irq_rx_crc_err),
		.irq_dma_err_o    (irq_dma_err),
		.tx_pkt_cnt_o     (tx_pkt_cnt),
		.rx_pkt_cnt_o     (rx_pkt_cnt),
		.rx_crc_err_cnt_o (rx_crc_err_cnt),
		.rx_drop_cnt_o    (rx_drop_cnt),
		.tx_strm_valid_o  (tx_cdc_w_valid),
		.tx_strm_ready_i  (tx_cdc_w_ready),
		.tx_strm_data_o   (tx_cdc_w_data),
		.rx_strm_valid_i  (rx_cdc_r_valid),
		.rx_strm_ready_o  (rx_cdc_r_ready),
		.rx_strm_data_i   (rx_cdc_r_data),
		.m_axi_awid       (m_axi_awid),
		.m_axi_awaddr     (m_axi_awaddr),
		.m_axi_awlen      (m_axi_awlen),
		.m_axi_awsize     (m_axi_awsize),
		.m_axi_awburst    (m_axi_awburst),
		.m_axi_awcache    (m_axi_awcache),
		.m_axi_awprot     (m_axi_awprot),
		.m_axi_awvalid    (m_axi_awvalid),
		.m_axi_awready    (m_axi_awready),
		.m_axi_wdata      (m_axi_wdata),
		.m_axi_wstrb      (m_axi_wstrb),
		.m_axi_wlast      (m_axi_wlast),
		.m_axi_wvalid     (m_axi_wvalid),
		.m_axi_wready     (m_axi_wready),
		.m_axi_bid        (m_axi_bid),
		.m_axi_bresp      (m_axi_bresp),
		.m_axi_bvalid     (m_axi_bvalid),
		.m_axi_bready     (m_axi_bready),
		.m_axi_arid       (m_axi_arid),
		.m_axi_araddr     (m_axi_araddr),
		.m_axi_arlen      (m_axi_arlen),
		.m_axi_arsize     (m_axi_arsize),
		.m_axi_arburst    (m_axi_arburst),
		.m_axi_arcache    (m_axi_arcache),
		.m_axi_arprot     (m_axi_arprot),
		.m_axi_arvalid    (m_axi_arvalid),
		.m_axi_arready    (m_axi_arready),
		.m_axi_rid        (m_axi_rid),
		.m_axi_rdata      (m_axi_rdata),
		.m_axi_rresp      (m_axi_rresp),
		.m_axi_rlast      (m_axi_rlast),
		.m_axi_rvalid     (m_axi_rvalid),
		.m_axi_rready     (m_axi_rready)
	);

	/* -------------------------------------------------------------------- */
	/* TX Async CDC FIFO (clk -> eth_gtx_clk_i)                             */
	/* -------------------------------------------------------------------- */
	wire       tx_mac_valid;
	reg        tx_mac_ready;
	wire [9:0] tx_mac_data;

	wire tx_fifo_rst_n = clk_cdc_rst_nq;
	(* ASYNC_REG = "TRUE" *) reg tx_rst_s1, tx_rst_s2;
	always @(posedge eth_gtx_clk_i or negedge eth_gtx_rst_ni) begin
		if (!eth_gtx_rst_ni) begin
			tx_rst_s1 <= 1'b0;
			tx_rst_s2 <= 1'b0;
		end else begin
			tx_rst_s1 <= phy_cdc_rst_nq;
			tx_rst_s2 <= tx_rst_s1;
		end
	end
	wire tx_mac_rst_n = eth_gtx_rst_ni && tx_rst_s2;

	/* Sync TX control flags and MII 25 MHz eth_tx_clk_i into eth_gtx_clk_i */
	(* ASYNC_REG = "TRUE" *) reg [2:0] tx_cfg_s1, tx_cfg_s2;
	(* ASYNC_REG = "TRUE" *) reg       txclk_s1, txclk_s2;
	reg       txclk_s3;
	reg [4:0] txclk_alive_cnt_q;
	always @(posedge eth_gtx_clk_i) begin
		if (!tx_mac_rst_n) begin
			tx_cfg_s1         <= 3'b011;
			tx_cfg_s2         <= 3'b011;
			txclk_s1          <= 1'b0;
			txclk_s2          <= 1'b0;
			txclk_s3          <= 1'b0;
			txclk_alive_cnt_q <= 5'd0;
		end else begin
			tx_cfg_s1 <= {speed_100_q, tx_pad_en_q, tx_crc_en_q};
			tx_cfg_s2 <= tx_cfg_s1;
			txclk_s1  <= eth_tx_clk_i;
			txclk_s2  <= txclk_s1;
			txclk_s3  <= txclk_s2;
			if (txclk_s2 != txclk_s3)
				txclk_alive_cnt_q <= 5'd31;
			else if (txclk_alive_cnt_q != 5'd0)
				txclk_alive_cnt_q <= txclk_alive_cnt_q - 5'd1;
		end
	end
	wire tx_crc_en_sync = tx_cfg_s2[0];
	wire tx_pad_en_sync = tx_cfg_s2[1];
	wire tx_sp100_sync  = tx_cfg_s2[2];
	wire txclk_rise     = txclk_s2 && !txclk_s3;
	wire txclk_alive    = (txclk_alive_cnt_q != 5'd0);
	/* In 100M MII mode, pace nibbles strictly on PHY's 25 MHz eth_tx_clk_i rising
	 * edge whenever eth_tx_clk_i is toggling (falls back to gtx_clk if tied static). */
	wire tx_step_en     = (!tx_sp100_sync) ? 1'b1 : (txclk_alive ? txclk_rise : 1'b1);

	/* Store-and-forward TX frame counter (12-bit, > 2048-entry FIFO capacity -> never aliases) */
	reg [11:0] tx_eof_bin_q, tx_eof_gray_q;
	wire       tx_eof_push = tx_cdc_w_valid && tx_cdc_w_ready && (tx_cdc_w_data[9:8] == 2'b10);
	wire [11:0] tx_eof_bin_next  = tx_eof_bin_q + 12'd1;
	wire [11:0] tx_eof_gray_next = tx_eof_bin_next ^ (tx_eof_bin_next >> 1);

	always @(posedge clk) begin
		if (!tx_fifo_rst_n) begin
			tx_eof_bin_q  <= 12'd0;
			tx_eof_gray_q <= 12'd0;
		end else if (tx_eof_push) begin
			tx_eof_bin_q  <= tx_eof_bin_next;
			tx_eof_gray_q <= tx_eof_gray_next;
		end
	end

	(* ASYNC_REG = "TRUE" *) reg [11:0] tx_eof_g1, tx_eof_g2;
	reg [11:0] tx_eof_done_bin_q, tx_eof_done_gray_q;
	reg [11:0] tx_wire_done_bin_q, tx_wire_done_gray_q;
	reg        tx_mac_active_q;
	always @(posedge eth_gtx_clk_i) begin
		if (!tx_mac_rst_n) begin
			tx_eof_g1 <= 12'd0;
			tx_eof_g2 <= 12'd0;
		end else begin
			tx_eof_g1 <= tx_eof_gray_q;
			tx_eof_g2 <= tx_eof_g1;
		end
	end
	wire tx_frame_ready = (tx_eof_g2 != tx_eof_done_gray_q);

	(* ASYNC_REG = "TRUE" *) reg [11:0] tx_wire_done_g1, tx_wire_done_g2;
	(* ASYNC_REG = "TRUE" *) reg        tx_mac_busy_s1, tx_mac_busy_s2;
	always @(posedge clk) begin
		if (!tx_fifo_rst_n) begin
			tx_wire_done_g1 <= 12'd0;
			tx_wire_done_g2 <= 12'd0;
			tx_mac_busy_s1  <= 1'b0;
			tx_mac_busy_s2  <= 1'b0;
		end else begin
			tx_wire_done_g1 <= tx_wire_done_gray_q;
			tx_wire_done_g2 <= tx_wire_done_g1;
			tx_mac_busy_s1  <= tx_mac_active_q;
			tx_mac_busy_s2  <= tx_mac_busy_s1;
		end
	end
	wire tx_mac_busy = (tx_eof_gray_q != tx_wire_done_g2) || tx_mac_busy_s2;

	mp_eth_afifo #(.W(10), .DEPTH_LOG2(11)) u_tx_cdc (
		.w_clk  (clk),
		.w_rst_n(tx_fifo_rst_n),
		.w_valid(tx_cdc_w_valid),
		.w_ready(tx_cdc_w_ready),
		.w_data (tx_cdc_w_data),
		.r_clk  (eth_gtx_clk_i),
		.r_rst_n(tx_mac_rst_n),
		.r_valid(tx_mac_valid),
		.r_ready(tx_mac_ready),
		.r_data (tx_mac_data)
	);

	/* -------------------------------------------------------------------- */
	/* GMII / MII TX MAC (eth_gtx_clk_i domain, paced by tx_step_en)        */
	/* -------------------------------------------------------------------- */
	localparam [2:0] TX_IDLE     = 3'd0;
	localparam [2:0] TX_PREAMBLE = 3'd1;
	localparam [2:0] TX_PAYLOAD  = 3'd2;
	localparam [2:0] TX_PAD      = 3'd3;
	localparam [2:0] TX_FCS      = 3'd4;
	localparam [2:0] TX_IFG      = 3'd5;

	reg [2:0]  tx_st_q;
	reg [4:0]  tx_cnt_q;
	reg [11:0] tx_plen_q;
	reg [31:0] tx_crc_q;
	reg [31:0] tx_fcs_q;
	reg        tx_nib_hi_q;
	reg [3:0]  tx_hold_hi_q;

	wire [4:0]  tx_ifg_load = tx_sp100_sync ? 5'd23 : 5'd11; /* 96 bit times: 24 nibbles @ 100M, 12 bytes @ 1G */
	wire [7:0]  tx_crc_din = ((tx_st_q == TX_PAD) ||
	                          ((tx_st_q == TX_PAYLOAD) && (tx_mac_data[9:8] == 2'b10)))
	                         ? 8'h00 : tx_mac_data[7:0];
	wire [31:0] tx_crc_next;
	mp_eth_crc32 u_tx_crc (
		.crc_i (tx_crc_q),
		.data_i(tx_crc_din),
		.crc_o (tx_crc_next)
	);

	always @(*) begin
		tx_mac_ready = 1'b0;
		if (tx_step_en) begin
			if (tx_st_q == TX_PAYLOAD) begin
				if (!tx_sp100_sync || tx_nib_hi_q || (tx_mac_data[9:8] == 2'b10))
					tx_mac_ready = 1'b1;
			end else if (tx_st_q == TX_IDLE && tx_mac_valid && (tx_mac_data[9:8] != 2'b01)) begin
				/* Discard stale non-SOF words */
				tx_mac_ready = 1'b1;
			end
		end
	end

	wire [11:0] tx_done_bin_next      = tx_eof_done_bin_q + 12'd1;
	wire [11:0] tx_done_gray_next     = tx_done_bin_next ^ (tx_done_bin_next >> 1);
	wire [11:0] tx_wire_done_bin_next = tx_wire_done_bin_q + 12'd1;
	wire [11:0] tx_wire_done_gray_next = tx_wire_done_bin_next ^ (tx_wire_done_bin_next >> 1);

	always @(posedge eth_gtx_clk_i) begin
		if (!tx_mac_rst_n) begin
			tx_mac_active_q <= 1'b0;
		end else begin
			tx_mac_active_q <= (tx_st_q != TX_IDLE) || tx_frame_ready;
		end
	end

	always @(posedge eth_gtx_clk_i) begin
		if (!tx_mac_rst_n) begin
			tx_st_q             <= TX_IDLE;
			tx_cnt_q            <= 5'd0;
			tx_plen_q           <= 12'd0;
			tx_crc_q            <= 32'hFFFF_FFFF;
			tx_fcs_q            <= 32'd0;
			tx_nib_hi_q         <= 1'b0;
			tx_hold_hi_q        <= 4'd0;
			tx_eof_done_bin_q   <= 12'd0;
			tx_eof_done_gray_q  <= 12'd0;
			tx_wire_done_bin_q  <= 12'd0;
			tx_wire_done_gray_q <= 12'd0;
			eth_tx_en_o         <= 1'b0;
			eth_tx_er_o         <= 1'b0;
			eth_txd_o           <= 8'd0;
		end else if (tx_step_en) begin
			eth_tx_er_o <= 1'b0;
			case (tx_st_q)
				TX_IDLE: begin
					eth_tx_en_o <= 1'b0;
					eth_txd_o   <= 8'd0;
					tx_nib_hi_q <= 1'b0;
					if (tx_frame_ready && tx_mac_valid && (tx_mac_data[9:8] == 2'b01)) begin
						tx_st_q     <= TX_PREAMBLE;
						tx_cnt_q    <= 5'd0;
						tx_plen_q   <= 12'd0;
						tx_crc_q    <= 32'hFFFF_FFFF;
					end
				end

				TX_PREAMBLE: begin
					eth_tx_en_o <= 1'b1;
					if (!tx_sp100_sync) begin
						eth_txd_o <= (tx_cnt_q == 5'd7) ? 8'hD5 : 8'h55;
						if (tx_cnt_q == 5'd7) begin
							tx_st_q <= TX_PAYLOAD;
						end else begin
							tx_cnt_q <= tx_cnt_q + 5'd1;
						end
					end else begin
						/* 100M MII nibble mode: low nibble then high nibble on TXD[3:0] */
						eth_txd_o <= {4'd0, (tx_cnt_q == 5'd7 && tx_nib_hi_q) ? 4'hD : 4'h5};
						if (tx_nib_hi_q) begin
							tx_nib_hi_q <= 1'b0;
							if (tx_cnt_q == 5'd7)
								tx_st_q <= TX_PAYLOAD;
							else
								tx_cnt_q <= tx_cnt_q + 5'd1;
						end else begin
							tx_nib_hi_q <= 1'b1;
						end
					end
				end

				TX_PAYLOAD: begin
					if (tx_mac_valid) begin
						if (tx_mac_data[9:8] == 2'b10) begin
							/* EOF marker reached */
							tx_eof_done_bin_q  <= tx_done_bin_next;
							tx_eof_done_gray_q <= tx_done_gray_next;
							if (tx_pad_en_sync && (tx_plen_q < 12'd60)) begin
								eth_tx_en_o <= 1'b1;
								eth_txd_o   <= 8'h00;
								if (!tx_sp100_sync) begin
									tx_crc_q  <= tx_crc_next;
									tx_plen_q <= tx_plen_q + 12'd1;
									if (tx_plen_q + 12'd1 >= 12'd60) begin
										if (tx_crc_en_sync) begin
											tx_fcs_q <= ~tx_crc_next;
											tx_cnt_q <= 5'd0;
											tx_st_q  <= TX_FCS;
										end else begin
											tx_cnt_q <= tx_ifg_load;
											tx_st_q  <= TX_IFG;
										end
									end else begin
										tx_st_q <= TX_PAD;
									end
								end else begin
									tx_nib_hi_q <= 1'b1;
									tx_st_q     <= TX_PAD;
								end
							end else if (tx_crc_en_sync) begin
								eth_tx_en_o <= 1'b1;
								tx_fcs_q    <= ~tx_crc_q;
								if (!tx_sp100_sync) begin
									eth_txd_o <= ~tx_crc_q[7:0];
									tx_cnt_q  <= 5'd1;
								end else begin
									eth_txd_o   <= {4'd0, ~tx_crc_q[3:0]};
									tx_nib_hi_q <= 1'b1;
									tx_cnt_q    <= 5'd0;
								end
								tx_st_q <= TX_FCS;
							end else begin
								eth_tx_en_o <= 1'b0;
								eth_txd_o   <= 8'd0;
								tx_cnt_q    <= tx_ifg_load;
								tx_st_q     <= TX_IFG;
							end
						end else begin
							eth_tx_en_o <= 1'b1;
							if (!tx_sp100_sync) begin
								eth_txd_o <= tx_mac_data[7:0];
								tx_crc_q  <= tx_crc_next;
								tx_plen_q <= tx_plen_q + 12'd1;
							end else begin
								if (!tx_nib_hi_q) begin
									eth_txd_o    <= {4'd0, tx_mac_data[3:0]};
									tx_hold_hi_q <= tx_mac_data[7:4];
									tx_nib_hi_q  <= 1'b1;
								end else begin
									eth_txd_o   <= {4'd0, tx_hold_hi_q};
									tx_crc_q    <= tx_crc_next;
									tx_plen_q   <= tx_plen_q + 12'd1;
									tx_nib_hi_q <= 1'b0;
								end
							end
						end
					end else begin
						/* Should never happen due to store-and-forward DMA; protect cleanly */
						eth_tx_en_o         <= 1'b0;
						eth_txd_o           <= 8'd0;
						tx_eof_done_bin_q   <= tx_done_bin_next;
						tx_eof_done_gray_q  <= tx_done_gray_next;
						tx_wire_done_bin_q  <= tx_wire_done_bin_next;
						tx_wire_done_gray_q <= tx_wire_done_gray_next;
						tx_st_q             <= TX_IDLE;
					end
				end

				TX_PAD: begin
					eth_tx_en_o <= 1'b1;
					eth_txd_o   <= 8'h00;
					if (!tx_sp100_sync) begin
						tx_crc_q  <= tx_crc_next;
						tx_plen_q <= tx_plen_q + 12'd1;
						if (tx_plen_q + 12'd1 >= 12'd60) begin
							if (tx_crc_en_sync) begin
								tx_fcs_q <= ~tx_crc_next;
								tx_cnt_q <= 5'd0;
								tx_st_q  <= TX_FCS;
							end else begin
								tx_cnt_q <= tx_ifg_load;
								tx_st_q  <= TX_IFG;
							end
						end
					end else begin
						if (!tx_nib_hi_q) begin
							tx_nib_hi_q <= 1'b1;
						end else begin
							tx_nib_hi_q <= 1'b0;
							tx_crc_q    <= tx_crc_next;
							tx_plen_q   <= tx_plen_q + 12'd1;
							if (tx_plen_q + 12'd1 >= 12'd60) begin
								if (tx_crc_en_sync) begin
									tx_fcs_q <= ~tx_crc_next;
									tx_cnt_q <= 5'd0;
									tx_st_q  <= TX_FCS;
								end else begin
									tx_cnt_q <= tx_ifg_load;
									tx_st_q  <= TX_IFG;
								end
							end
						end
					end
				end

				TX_FCS: begin
					eth_tx_en_o <= 1'b1;
					if (!tx_sp100_sync) begin
						case (tx_cnt_q[1:0])
							2'd0: eth_txd_o <= tx_fcs_q[7:0];
							2'd1: eth_txd_o <= tx_fcs_q[15:8];
							2'd2: eth_txd_o <= tx_fcs_q[23:16];
							2'd3: eth_txd_o <= tx_fcs_q[31:24];
						endcase
						if (tx_cnt_q == 5'd3) begin
							tx_cnt_q <= tx_ifg_load;
							tx_st_q  <= TX_IFG;
						end else begin
							tx_cnt_q <= tx_cnt_q + 5'd1;
						end
					end else begin
						case (tx_cnt_q[1:0])
							2'd0: eth_txd_o <= {4'd0, tx_nib_hi_q ? tx_fcs_q[7:4]   : tx_fcs_q[3:0]};
							2'd1: eth_txd_o <= {4'd0, tx_nib_hi_q ? tx_fcs_q[15:12] : tx_fcs_q[11:8]};
							2'd2: eth_txd_o <= {4'd0, tx_nib_hi_q ? tx_fcs_q[23:20] : tx_fcs_q[19:16]};
							2'd3: eth_txd_o <= {4'd0, tx_nib_hi_q ? tx_fcs_q[31:28] : tx_fcs_q[27:24]};
						endcase
						if (tx_nib_hi_q) begin
							tx_nib_hi_q <= 1'b0;
							if (tx_cnt_q == 5'd3) begin
								tx_cnt_q <= tx_ifg_load;
								tx_st_q  <= TX_IFG;
							end else begin
								tx_cnt_q <= tx_cnt_q + 5'd1;
							end
						end else begin
							tx_nib_hi_q <= 1'b1;
						end
					end
				end

				TX_IFG: begin
					eth_tx_en_o <= 1'b0;
					eth_txd_o   <= 8'd0;
					if (tx_cnt_q == 5'd0) begin
						tx_wire_done_bin_q  <= tx_wire_done_bin_next;
						tx_wire_done_gray_q <= tx_wire_done_gray_next;
						tx_st_q             <= TX_IDLE;
					end else begin
						tx_cnt_q <= tx_cnt_q - 5'd1;
					end
				end

				default: tx_st_q <= TX_IDLE;
			endcase
		end
	end

	/* -------------------------------------------------------------------- */
	/* GMII / MII RX MAC (eth_rx_clk_i domain) + 36-bit RX Async CDC FIFO   */
	/* -------------------------------------------------------------------- */
	(* ASYNC_REG = "TRUE" *) reg rx_rst_s1, rx_rst_s2;
	always @(posedge eth_rx_clk_i or negedge rx_cdc_rst_nq) begin
		if (!rx_cdc_rst_nq) begin
			rx_rst_s1 <= 1'b0;
			rx_rst_s2 <= 1'b0;
		end else begin
			rx_rst_s1 <= 1'b1;
			rx_rst_s2 <= rx_rst_s1;
		end
	end
	wire rx_mac_rst_n = rx_rst_s2;

	(* ASYNC_REG = "TRUE" *) reg rx_sp100_s1, rx_sp100_s2;
	always @(posedge eth_rx_clk_i or negedge rx_mac_rst_n) begin
		if (!rx_mac_rst_n) begin
			rx_sp100_s1 <= 1'b0;
			rx_sp100_s2 <= 1'b0;
		end else begin
			rx_sp100_s1 <= speed_100_q;
			rx_sp100_s2 <= rx_sp100_s1;
		end
	end
	wire rx_sp100_sync = rx_sp100_s2;

	/* 1-stage input register in eth_rx_clk domain (no IOB attribute: HDIO bank has
	 * no IDELAY, so free placement balances setup and hold across the 8 ns window). */
	reg        rxdv_in_q;
	reg        rxer_in_q;
	reg [7:0]  rxd_in_q;
	always @(posedge eth_rx_clk_i or negedge rx_mac_rst_n) begin
		if (!rx_mac_rst_n) begin
			rxdv_in_q <= 1'b0;
			rxer_in_q <= 1'b0;
			rxd_in_q  <= 8'd0;
		end else begin
			rxdv_in_q <= eth_rx_dv_i;
			rxer_in_q <= eth_rx_er_i;
			rxd_in_q  <= eth_rxd_i;
		end
	end

	wire       rxdv_in = rxdv_in_q;
	wire       rxer_in = rxer_in_q;
	wire [7:0] rxd_in  = rxd_in_q;

	localparam [1:0] RX_IDLE     = 2'd0;
	localparam [1:0] RX_PRE      = 2'd1;
	localparam [1:0] RX_DATA     = 2'd2;
	localparam [1:0] RX_EOF_WAIT = 2'd3;

	reg [1:0]  rx_st_q;
	reg        rx_sof_q;
	reg        rx_er_latched_q;
	reg        rx_ovf_q;
	reg        rx_oversize_q;
	reg        rx_nib_hi_q;
	reg [3:0]  rx_nib_lo_q;
	reg [31:0] rx_crc_q;
	reg [11:0] rx_len_q;
	reg [23:0] rx_pack_q;
	reg [1:0]  rx_pack_cnt_q;

	reg        rx_cdc_w_valid;
	wire       rx_cdc_w_ready;
	reg [35:0] rx_cdc_w_data;

	wire [7:0]  rx_byte_cur = rx_sp100_sync ? {rxd_in[3:0], rx_nib_lo_q} : rxd_in;
	wire        rx_byte_vld = rx_sp100_sync ? rx_nib_hi_q : 1'b1;
	wire [31:0] rx_crc_next;

	mp_eth_crc32 u_rx_crc (
		.crc_i (rx_crc_q),
		.data_i(rx_byte_cur),
		.crc_o (rx_crc_next)
	);

	/* Overflow occurred on the previous registered push attempt */
	wire rx_push_ovf_now = rx_cdc_w_valid && !rx_cdc_w_ready;
	wire rx_ovf_eff      = rx_ovf_q || rx_push_ovf_now;
	wire rx_is_runt      = !rx_ovf_eff && (rx_len_q < 12'd64);
	wire rx_is_rxer      = !rx_ovf_eff && !rx_is_runt && rx_er_latched_q;
	wire rx_crc_ok       = !rx_ovf_eff && !rx_is_runt && !rx_er_latched_q && (rx_crc_q == 32'hDEBB_20E3);

	wire [1:0]  eof_rem_eff  = rx_oversize_q ? 2'd0 : rx_pack_cnt_q;
	wire [23:0] eof_tail_eff = rx_oversize_q ? 24'd0 : rx_pack_q;
	wire [35:0] rx_eof_word  =
		rx_crc_ok   ? {2'b10, eof_rem_eff, 7'd0, rx_oversize_q, eof_tail_eff} :
		rx_ovf_eff  ? {2'b11, 2'b10, 32'd0} :
		rx_is_runt  ? {2'b11, 2'b11, 32'd0} :
		rx_is_rxer  ? {2'b11, 2'b01, eof_rem_eff, 5'd0, rx_oversize_q, eof_tail_eff} :
		              {2'b11, 2'b00, eof_rem_eff, 5'd0, rx_oversize_q, eof_tail_eff};

	always @(posedge eth_rx_clk_i or negedge rx_mac_rst_n) begin
		if (!rx_mac_rst_n) begin
			rx_st_q         <= RX_IDLE;
			rx_sof_q        <= 1'b0;
			rx_er_latched_q <= 1'b0;
			rx_ovf_q        <= 1'b0;
			rx_oversize_q   <= 1'b0;
			rx_nib_hi_q     <= 1'b0;
			rx_nib_lo_q     <= 4'd0;
			rx_crc_q        <= 32'hFFFF_FFFF;
			rx_len_q        <= 12'd0;
			rx_pack_q       <= 24'd0;
			rx_pack_cnt_q   <= 2'd0;
			rx_cdc_w_valid  <= 1'b0;
			rx_cdc_w_data   <= 36'd0;
		end else begin
			/* Default clear valid once accepted (or dropped on payload overflow) */
			if (rx_st_q != RX_EOF_WAIT) begin
				if (rx_push_ovf_now)
					rx_ovf_q <= 1'b1;
				rx_cdc_w_valid <= 1'b0;
			end

			case (rx_st_q)
				RX_IDLE: begin
					rx_nib_hi_q     <= 1'b0;
					rx_er_latched_q <= 1'b0;
					rx_ovf_q        <= 1'b0;
					rx_oversize_q   <= 1'b0;
					rx_pack_cnt_q   <= 2'd0;
					rx_pack_q       <= 24'd0;
					if (rxdv_in) begin
						if (!rx_sp100_sync) begin
							if (rxd_in == 8'h55) begin
								rx_st_q <= RX_PRE;
							end else if (rxd_in == 8'hD5) begin
								rx_st_q  <= RX_DATA;
								rx_sof_q <= 1'b1;
								rx_crc_q <= 32'hFFFF_FFFF;
								rx_len_q <= 12'd0;
							end
						end else begin
							if (rxd_in[3:0] == 4'h5)
								rx_st_q <= RX_PRE;
						end
					end
				end

				RX_PRE: begin
					if (!rxdv_in) begin
						rx_st_q <= RX_IDLE;
					end else if (!rx_sp100_sync) begin
						if (rxd_in == 8'hD5) begin
							rx_st_q       <= RX_DATA;
							rx_sof_q      <= 1'b1;
							rx_ovf_q      <= 1'b0;
							rx_oversize_q <= 1'b0;
							rx_pack_cnt_q <= 2'd0;
							rx_pack_q     <= 24'd0;
							rx_crc_q      <= 32'hFFFF_FFFF;
							rx_len_q      <= 12'd0;
						end else if (rxd_in != 8'h55) begin
							rx_st_q <= RX_IDLE;
						end
					end else begin
						if (rxd_in[3:0] == 4'hD) begin
							rx_st_q       <= RX_DATA;
							rx_sof_q      <= 1'b1;
							rx_ovf_q      <= 1'b0;
							rx_oversize_q <= 1'b0;
							rx_nib_hi_q   <= 1'b0;
							rx_pack_cnt_q <= 2'd0;
							rx_pack_q     <= 24'd0;
							rx_crc_q      <= 32'hFFFF_FFFF;
							rx_len_q      <= 12'd0;
						end
					end
				end

				RX_DATA: begin
					if (!rxdv_in) begin
						/* End of frame: emit EOF marker and guarantee FIFO acceptance */
						rx_cdc_w_valid <= 1'b1;
						rx_cdc_w_data  <= rx_eof_word;
						rx_st_q        <= RX_EOF_WAIT;
					end else begin
						if (rxer_in)
							rx_er_latched_q <= 1'b1;
						if (rx_sp100_sync) begin
							if (!rx_nib_hi_q) begin
								rx_nib_lo_q <= rxd_in[3:0];
								rx_nib_hi_q <= 1'b1;
							end else begin
								rx_nib_hi_q <= 1'b0;
							end
						end
						if (rx_byte_vld) begin
							rx_crc_q <= rx_crc_next;
							if (rx_len_q < 12'd2048) begin
								rx_len_q <= rx_len_q + 12'd1;
								if (!rx_ovf_eff) begin
									case (rx_pack_cnt_q)
										2'd0: begin
											rx_pack_q[7:0]   <= rx_byte_cur;
											rx_pack_q[23:8]  <= 16'd0;
											rx_pack_cnt_q    <= 2'd1;
										end
										2'd1: begin
											rx_pack_q[15:8]  <= rx_byte_cur;
											rx_pack_cnt_q    <= 2'd2;
										end
										2'd2: begin
											rx_pack_q[23:16] <= rx_byte_cur;
											rx_pack_cnt_q    <= 2'd3;
										end
										2'd3: begin
											rx_cdc_w_valid <= 1'b1;
											rx_cdc_w_data  <= {rx_sof_q ? 2'b01 : 2'b00, 2'b00,
											                   rx_byte_cur, rx_pack_q[23:0]};
											rx_sof_q       <= 1'b0;
											rx_pack_cnt_q  <= 2'd0;
											rx_pack_q      <= 24'd0;
										end
									endcase
								end
							end else begin
								/* Exceeded 2048-byte internal buffer: flag oversize truncation */
								rx_oversize_q <= 1'b1;
							end
						end
					end
				end

				RX_EOF_WAIT: begin
					if (rx_cdc_w_ready) begin
						rx_cdc_w_valid <= 1'b0;
						rx_st_q        <= RX_IDLE;
					end
				end
			endcase
		end
	end

	mp_eth_afifo #(.W(36), .DEPTH_LOG2(10), .ASYNC_W_RST(1)) u_rx_cdc (
		.w_clk  (eth_rx_clk_i),
		.w_rst_n(rx_mac_rst_n),
		.w_valid(rx_cdc_w_valid),
		.w_ready(rx_cdc_w_ready),
		.w_data (rx_cdc_w_data),
		.r_clk  (clk),
		.r_rst_n(tx_fifo_rst_n),
		.r_valid(rx_cdc_r_valid),
		.r_ready(rx_cdc_r_ready),
		.r_data (rx_cdc_r_data)
	);

	/* -------------------------------------------------------------------- */
	/* RX Clock Frequency / Link Speed Detector (eth_rx_clk_i -> clk CDC)   */
	/*                                                                      */
	/* Counts eth_rx_clk_i rising edges via a free-running Gray counter and */
	/* samples deltas every SPEED_WIN_CYCLES of clk (100 MHz; default 4096  */
	/* cycles = 40.96 us). Reset only by !rst_n so CTRL.SW_RESET does not   */
	/* disturb link-speed reporting:                                        */
	/*   2'b00 = Link Down / RX clock stopped (<  1.25 MHz)                 */
	/*   2'b01 = 10M  (~  2.5 MHz; 1.25..12.5 MHz — unsupported by MAC)     */
	/*   2'b10 = 100M (~ 25   MHz; 12.5..75   MHz — set CTRL.SPEED_100=1)   */
	/*   2'b11 = 1000M(~125   MHz; >= 75      MHz — set CTRL.SPEED_100=0)   */
	/* -------------------------------------------------------------------- */
	localparam integer SPD_WIN_W       = ($clog2(SPEED_WIN_CYCLES) < 2) ? 2 : $clog2(SPEED_WIN_CYCLES);
	localparam integer SPD_CNT_W       = $clog2(SPEED_WIN_CYCLES * 2 + 16);
	localparam [31:0]  SPD_WIN_LAST_32 = SPEED_WIN_CYCLES - 1;
	localparam [31:0]  SPD_TH_10M_32   = (SPEED_WIN_CYCLES >= 80) ? (SPEED_WIN_CYCLES / 80) : 1;
	localparam [31:0]  SPD_TH_100M_32  = (SPEED_WIN_CYCLES >= 8)  ? (SPEED_WIN_CYCLES / 8)  : 2;
	localparam [31:0]  SPD_TH_1000M_32 = (SPEED_WIN_CYCLES >= 4)  ? ((SPEED_WIN_CYCLES * 3) / 4) : 3;

	localparam [SPD_WIN_W-1:0] SPD_WIN_LAST = SPD_WIN_LAST_32[SPD_WIN_W-1:0];
	localparam [SPD_CNT_W-1:0] SPD_TH_10M   = SPD_TH_10M_32[SPD_CNT_W-1:0];
	localparam [SPD_CNT_W-1:0] SPD_TH_100M  = SPD_TH_100M_32[SPD_CNT_W-1:0];
	localparam [SPD_CNT_W-1:0] SPD_TH_1000M = SPD_TH_1000M_32[SPD_CNT_W-1:0];

	(* ASYNC_REG = "TRUE" *) reg rx_spd_rst_s1, rx_spd_rst_s2;
	always @(posedge eth_rx_clk_i or negedge rst_n) begin
		if (!rst_n) begin
			rx_spd_rst_s1 <= 1'b0;
			rx_spd_rst_s2 <= 1'b0;
		end else begin
			rx_spd_rst_s1 <= 1'b1;
			rx_spd_rst_s2 <= rx_spd_rst_s1;
		end
	end

	reg  [SPD_CNT_W-1:0] rx_spd_bin_q, rx_spd_gray_q;
	wire [SPD_CNT_W-1:0] rx_spd_bin_next  = rx_spd_bin_q + {{(SPD_CNT_W-1){1'b0}}, 1'b1};
	wire [SPD_CNT_W-1:0] rx_spd_gray_next = rx_spd_bin_next ^ (rx_spd_bin_next >> 1);

	always @(posedge eth_rx_clk_i or negedge rst_n) begin
		if (!rst_n) begin
			rx_spd_bin_q  <= {SPD_CNT_W{1'b0}};
			rx_spd_gray_q <= {SPD_CNT_W{1'b0}};
		end else if (rx_spd_rst_s2) begin
			rx_spd_bin_q  <= rx_spd_bin_next;
			rx_spd_gray_q <= rx_spd_gray_next;
		end
	end

	(* ASYNC_REG = "TRUE" *) reg [SPD_CNT_W-1:0] rx_spd_g1, rx_spd_g2;
	reg [SPD_CNT_W-1:0] rx_spd_bin_sync;
	integer spd_gi;
	always @(*) begin
		rx_spd_bin_sync[SPD_CNT_W-1] = rx_spd_g2[SPD_CNT_W-1];
		for (spd_gi = SPD_CNT_W - 2; spd_gi >= 0; spd_gi = spd_gi - 1)
			rx_spd_bin_sync[spd_gi] = rx_spd_bin_sync[spd_gi + 1] ^ rx_spd_g2[spd_gi];
	end

	reg  [SPD_WIN_W-1:0] rx_spd_win_cnt_q;
	reg  [SPD_CNT_W-1:0] rx_spd_prev_q;
	reg  [1:0]           rx_speed_q;
	reg                  rx_clk_alive_q;
	reg                  rx_speed_valid_q;
	wire [SPD_CNT_W-1:0] rx_spd_delta = rx_spd_bin_sync - rx_spd_prev_q;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rx_spd_g1        <= {SPD_CNT_W{1'b0}};
			rx_spd_g2        <= {SPD_CNT_W{1'b0}};
			rx_spd_win_cnt_q <= {SPD_WIN_W{1'b0}};
			rx_spd_prev_q    <= {SPD_CNT_W{1'b0}};
			rx_speed_q       <= 2'b00;
			rx_clk_alive_q   <= 1'b0;
			rx_speed_valid_q <= 1'b0;
		end else begin
			rx_spd_g1 <= rx_spd_gray_q;
			rx_spd_g2 <= rx_spd_g1;

			if (rx_spd_win_cnt_q == SPD_WIN_LAST) begin
				rx_spd_win_cnt_q <= {SPD_WIN_W{1'b0}};
				rx_spd_prev_q    <= rx_spd_bin_sync;
				rx_speed_valid_q <= 1'b1;
				if (rx_spd_delta >= SPD_TH_1000M) begin
					rx_speed_q     <= 2'b11;
					rx_clk_alive_q <= 1'b1;
				end else if (rx_spd_delta >= SPD_TH_100M) begin
					rx_speed_q     <= 2'b10;
					rx_clk_alive_q <= 1'b1;
				end else if (rx_spd_delta >= SPD_TH_10M) begin
					rx_speed_q     <= 2'b01;
					rx_clk_alive_q <= 1'b1;
				end else begin
					rx_speed_q     <= 2'b00;
					rx_clk_alive_q <= 1'b0;
				end
			end else begin
				rx_spd_win_cnt_q <= rx_spd_win_cnt_q + {{(SPD_WIN_W-1){1'b0}}, 1'b1};
			end
		end
	end

	/* -------------------------------------------------------------------- */
	/* AXI4-Lite Register Access                                            */
	/* -------------------------------------------------------------------- */
	wire [4:0] irq_events = {irq_dma_err, mdio_done, irq_rx_crc_err, irq_rx_done, irq_tx_done};

	wire [31:0] ctrl_word = {
		23'd0,
		1'b0, /* bit 8 reserved (loopback removed; use PHY MDIO BMCR[14] or external cable) */
		phy_rst_n_q,
		rx_strip_fcs_q,
		rx_drop_bad_crc_q,
		tx_pad_en_q,
		tx_crc_en_q,
		speed_100_q,
		rx_en_q,
		tx_en_q
	};

	wire [31:0] status_word = {
		12'd0,
		rx_speed_valid_q,
		rx_clk_alive_q,
		rx_speed_q,
		9'd0,
		tx_mac_busy,
		dma_tx_halt,
		(rx_ring_head == rx_ring_tail_q),
		(tx_ring_head == tx_ring_tail_q),
		mdio_busy,
		dma_rx_busy,
		dma_tx_busy
	};

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rst_done_q        <= 1'b0;
			aw_held           <= 1'b0;
			aw_addr_q         <= 16'd0;
			w_held            <= 1'b0;
			w_data_q          <= 32'd0;
			w_strb_q          <= 4'd0;
			s_axi_bvalid      <= 1'b0;
			s_axi_rvalid      <= 1'b0;
			s_axi_rdata       <= 32'd0;
			tx_en_q           <= 1'b0;
			rx_en_q           <= 1'b0;
			speed_100_q       <= 1'b0;
			tx_crc_en_q       <= 1'b1;
			tx_pad_en_q       <= 1'b1;
			rx_drop_bad_crc_q <= 1'b1;
			rx_strip_fcs_q    <= 1'b1;
			phy_rst_n_q       <= 1'b1;
			irq_stat_q        <= 5'd0;
			irq_en_q          <= 5'd0;
			mac_lo_q          <= 32'h0011_2233;
			mac_hi_q          <= 16'h0200;
			promisc_q         <= 1'b1;
			tx_ring_base_q    <= {A_W{1'b0}};
			tx_ring_len_q     <= 9'd16;
			tx_ring_tail_q    <= 8'd0;
			rx_ring_base_q    <= {A_W{1'b0}};
			rx_ring_len_q     <= 9'd16;
			rx_ring_tail_q    <= 8'd0;
			mdio_regad_q      <= 5'd0;
			mdio_phyad_q      <= 5'd1; /* RTL8211EG strap PHYAD = 1 */
			mdio_write_q      <= 1'b0;
			mdio_clkdiv_q     <= 8'd19; /* 100 MHz / 40 = 2.5 MHz */
			mdio_wdata_q      <= 16'd0;
		end else begin
			rst_done_q <= 1'b1;
			if (sw_reset_pulse) begin
				irq_stat_q     <= 5'd0;
				tx_ring_tail_q <= 8'd0;
				rx_ring_tail_q <= 8'd0;
			end else begin
				irq_stat_q <= irq_stat_q | irq_events;
			end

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
				case (wr_addr[7:2])
					6'd0: begin /* 0x00 CTRL */
						if (wr_strb[0]) begin
							tx_en_q           <= wr_data[0];
							rx_en_q           <= wr_data[1];
							speed_100_q       <= wr_data[2];
							tx_crc_en_q       <= wr_data[3];
							tx_pad_en_q       <= wr_data[4];
							rx_drop_bad_crc_q <= wr_data[5];
							rx_strip_fcs_q    <= wr_data[6];
							phy_rst_n_q       <= wr_data[7];
						end
					end
					6'd2: begin /* 0x08 IRQ_STAT (RW1C) */
						if (wr_strb[0])
							irq_stat_q <= (irq_stat_q & ~wr_data[4:0]) | irq_events;
					end
					6'd3: begin /* 0x0C IRQ_EN */
						if (wr_strb[0]) irq_en_q <= wr_data[4:0];
					end
					6'd4: begin /* 0x10 MAC_LO */
						if (wr_strb[0]) mac_lo_q[7:0]   <= wr_data[7:0];
						if (wr_strb[1]) mac_lo_q[15:8]  <= wr_data[15:8];
						if (wr_strb[2]) mac_lo_q[23:16] <= wr_data[23:16];
						if (wr_strb[3]) mac_lo_q[31:24] <= wr_data[31:24];
					end
					6'd5: begin /* 0x14 MAC_HI */
						if (wr_strb[0]) mac_hi_q[7:0]  <= wr_data[7:0];
						if (wr_strb[1]) mac_hi_q[15:8] <= wr_data[15:8];
						if (wr_strb[3]) promisc_q      <= wr_data[31];
					end
					6'd6: begin /* 0x18 TX_RING_BASE_LO */
						if (wr_strb[0]) tx_ring_base_q[7:0]   <= wr_data[7:0];
						if (wr_strb[1]) tx_ring_base_q[15:8]  <= wr_data[15:8];
						if (wr_strb[2]) tx_ring_base_q[23:16] <= wr_data[23:16];
						if (wr_strb[3]) tx_ring_base_q[31:24] <= wr_data[31:24];
					end
					6'd7: begin /* 0x1C TX_RING_BASE_HI */
						if (wr_strb[0]) tx_ring_base_q[A_W-1:32] <= wr_data[A_W-33:0];
					end
					6'd8: begin /* 0x20 TX_RING_LEN */
						if (wr_strb[0]) tx_ring_len_q[7:0] <= wr_data[7:0];
						if (wr_strb[1]) tx_ring_len_q[8]   <= wr_data[8];
					end
					6'd10: begin /* 0x28 TX_RING_TAIL */
						if (wr_strb[0]) tx_ring_tail_q <= wr_data[7:0];
					end
					6'd11: begin /* 0x2C RX_RING_BASE_LO */
						if (wr_strb[0]) rx_ring_base_q[7:0]   <= wr_data[7:0];
						if (wr_strb[1]) rx_ring_base_q[15:8]  <= wr_data[15:8];
						if (wr_strb[2]) rx_ring_base_q[23:16] <= wr_data[23:16];
						if (wr_strb[3]) rx_ring_base_q[31:24] <= wr_data[31:24];
					end
					6'd12: begin /* 0x30 RX_RING_BASE_HI */
						if (wr_strb[0]) rx_ring_base_q[A_W-1:32] <= wr_data[A_W-33:0];
					end
					6'd13: begin /* 0x34 RX_RING_LEN */
						if (wr_strb[0]) rx_ring_len_q[7:0] <= wr_data[7:0];
						if (wr_strb[1]) rx_ring_len_q[8]   <= wr_data[8];
					end
					6'd15: begin /* 0x3C RX_RING_TAIL */
						if (wr_strb[0]) rx_ring_tail_q <= wr_data[7:0];
					end
					6'd16: begin /* 0x40 MDIO_CTRL */
						if (wr_strb[0]) mdio_regad_q  <= wr_data[4:0];
						if (wr_strb[1]) begin
							mdio_phyad_q <= wr_data[12:8];
							mdio_write_q <= wr_data[13];
						end
						if (wr_strb[2]) mdio_clkdiv_q <= wr_data[23:16];
					end
					6'd17: begin /* 0x44 MDIO_WDATA */
						if (wr_strb[0]) mdio_wdata_q[7:0]  <= wr_data[7:0];
						if (wr_strb[1]) mdio_wdata_q[15:8] <= wr_data[15:8];
					end
					default: ;
				endcase
			end else if (s_axi_bvalid && s_axi_bready) begin
				s_axi_bvalid <= 1'b0;
			end

			if (rd_do) begin
				s_axi_rvalid <= 1'b1;
				case (s_axi_araddr[7:2])
					6'd0:  s_axi_rdata <= ctrl_word;
					6'd1:  s_axi_rdata <= status_word;
					6'd2:  s_axi_rdata <= {27'd0, irq_stat_q};
					6'd3:  s_axi_rdata <= {27'd0, irq_en_q};
					6'd4:  s_axi_rdata <= mac_lo_q;
					6'd5:  s_axi_rdata <= {promisc_q, 15'd0, mac_hi_q};
					6'd6:  s_axi_rdata <= tx_ring_base_q[31:0];
					6'd7:  s_axi_rdata <= {{(64-A_W){1'b0}}, tx_ring_base_q[A_W-1:32]};
					6'd8:  s_axi_rdata <= {23'd0, tx_ring_len_q};
					6'd9:  s_axi_rdata <= {24'd0, tx_ring_head};
					6'd10: s_axi_rdata <= {24'd0, tx_ring_tail_q};
					6'd11: s_axi_rdata <= rx_ring_base_q[31:0];
					6'd12: s_axi_rdata <= {{(64-A_W){1'b0}}, rx_ring_base_q[A_W-1:32]};
					6'd13: s_axi_rdata <= {23'd0, rx_ring_len_q};
					6'd14: s_axi_rdata <= {24'd0, rx_ring_head};
					6'd15: s_axi_rdata <= {24'd0, rx_ring_tail_q};
					6'd16: s_axi_rdata <= {8'd0, mdio_clkdiv_q, 2'd0, mdio_write_q,
					                       mdio_phyad_q, 3'd0, mdio_regad_q};
					6'd17: s_axi_rdata <= {16'd0, mdio_wdata_q};
					6'd18: s_axi_rdata <= {16'd0, mdio_rdata};
					6'd20: s_axi_rdata <= tx_pkt_cnt;
					6'd21: s_axi_rdata <= rx_pkt_cnt;
					6'd22: s_axi_rdata <= rx_crc_err_cnt;
					6'd23: s_axi_rdata <= rx_drop_cnt;
					default: s_axi_rdata <= 32'd0;
				endcase
			end else if (s_axi_rvalid && s_axi_rready) begin
				s_axi_rvalid <= 1'b0;
			end
		end
	end

	/* verilator lint_off UNUSEDSIGNAL */
	wire unused_ok = &{1'b0, s_axi_awprot, s_axi_arprot, wr_addr[15:8], wr_addr[1:0],
	                   s_axi_araddr[15:8], s_axi_araddr[1:0]};
	/* verilator lint_on UNUSEDSIGNAL */
endmodule

`default_nettype wire
