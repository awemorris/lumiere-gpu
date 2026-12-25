/*
 * Moonphaser SoC — Lightweight PCIe Gen3 x4 Root Port
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_pcie_rp_core: Pure-RTL lightweight PCIe Gen3 x4 Root Port soft bridge
 *                  targeting Xilinx UltraScale+ pcie4_uscale_plus native
 *                  128-bit AXI4-Stream RQ/RC/CQ/CC interfaces at 250 MHz.
 *
 * Moonphaser SoC v1 Address Map Alignment:
 *   - RP CSRs          : AXI4-Lite 32-bit slave (4 KiB)
 *   - Outbound ECAM    : AXI4-Lite 32-bit slave (28-bit offset = 256 MiB @ 0x3000_0000)
 *   - Outbound MMIO    : AXI4 64/128-bit slave (36-bit addr: 32-bit 0x4000_0000..0x5FFF_FFFF,
 *                        64-bit 0x04_0000_0000..0x07_FFFF_FFFF)
 *   - Inbound DMA      : AXI4 128-bit master (DDR4 UMA default 0x8000_0000..0xBFFF_FFFF)
 *   - Interrupts       : 8 MSI vectors (irq_o[7:0]) + 4 virtual-wire INTx (intx_o[3:0])
 *
 * All interfaces operate in a single clock domain (clk = 250 MHz user_clk) with
 * synchronous active-low reset (rst_n).
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_pcie_rp_core #(
	parameter integer MMIO_DATA_W       = 128,
	parameter integer MMIO_STRB_W       = MMIO_DATA_W / 8,
	parameter integer MMIO_ID_W         = 4,
	parameter integer DMA_ID_W          = 4,
	parameter [15:0]  RP_VENDOR_ID      = 16'h10EE,
	parameter [15:0]  RP_DEVICE_ID      = 16'h9134,
	parameter [63:0]  DEFAULT_MSI_ADDR  = 64'h0000_0000_FEE0_0000,
	parameter [63:0]  DEFAULT_DMA_BASE  = 64'h0000_0000_8000_0000,
	parameter [63:0]  DEFAULT_DMA_LIMIT = 64'h0000_0000_BFFF_FFFF,
	parameter [23:0]  DEFAULT_TIMEOUT   = 24'd4_000_000
) (
	input  wire                   clk,
	input  wire                   rst_n,

	/* -------------------------------------------------------------------------
	 * RP Control CSRs (AXI4-Lite 32-bit slave)
	 * ------------------------------------------------------------------------- */
	input  wire [11:0]            s_csr_awaddr,
	input  wire [2:0]             s_csr_awprot,
	input  wire                   s_csr_awvalid,
	output wire                   s_csr_awready,
	input  wire [31:0]            s_csr_wdata,
	input  wire [3:0]             s_csr_wstrb,
	input  wire                   s_csr_wvalid,
	output wire                   s_csr_wready,
	output wire [1:0]             s_csr_bresp,
	output wire                   s_csr_bvalid,
	input  wire                   s_csr_bready,
	input  wire [11:0]            s_csr_araddr,
	input  wire [2:0]             s_csr_arprot,
	input  wire                   s_csr_arvalid,
	output wire                   s_csr_arready,
	output wire [31:0]            s_csr_rdata,
	output wire [1:0]             s_csr_rresp,
	output wire                   s_csr_rvalid,
	input  wire                   s_csr_rready,

	/* -------------------------------------------------------------------------
	 * Outbound ECAM Config Bridge (AXI4-Lite 32-bit slave, 28-bit = 256 MiB)
	 * ------------------------------------------------------------------------- */
	input  wire [27:0]            s_ecam_awaddr,
	input  wire [2:0]             s_ecam_awprot,
	input  wire                   s_ecam_awvalid,
	output wire                   s_ecam_awready,
	input  wire [31:0]            s_ecam_wdata,
	input  wire [3:0]             s_ecam_wstrb,
	input  wire                   s_ecam_wvalid,
	output wire                   s_ecam_wready,
	output wire [1:0]             s_ecam_bresp,
	output wire                   s_ecam_bvalid,
	input  wire                   s_ecam_bready,
	input  wire [27:0]            s_ecam_araddr,
	input  wire [2:0]             s_ecam_arprot,
	input  wire                   s_ecam_arvalid,
	output wire                   s_ecam_arready,
	output wire [31:0]            s_ecam_rdata,
	output wire [1:0]             s_ecam_rresp,
	output wire                   s_ecam_rvalid,
	input  wire                   s_ecam_rready,

	/* -------------------------------------------------------------------------
	 * Outbound MMIO Bridge (AXI4 64/128-bit slave, 36-bit address)
	 * ------------------------------------------------------------------------- */
	input  wire [MMIO_ID_W-1:0]   s_mmio_awid,
	input  wire [35:0]            s_mmio_awaddr,
	input  wire [7:0]             s_mmio_awlen,
	input  wire [2:0]             s_mmio_awsize,
	input  wire [1:0]             s_mmio_awburst,
	input  wire                   s_mmio_awvalid,
	output wire                   s_mmio_awready,
	input  wire [MMIO_DATA_W-1:0] s_mmio_wdata,
	input  wire [MMIO_STRB_W-1:0] s_mmio_wstrb,
	input  wire                   s_mmio_wlast,
	input  wire                   s_mmio_wvalid,
	output wire                   s_mmio_wready,
	output wire [MMIO_ID_W-1:0]   s_mmio_bid,
	output wire [1:0]             s_mmio_bresp,
	output wire                   s_mmio_bvalid,
	input  wire                   s_mmio_bready,
	input  wire [MMIO_ID_W-1:0]   s_mmio_arid,
	input  wire [35:0]            s_mmio_araddr,
	input  wire [7:0]             s_mmio_arlen,
	input  wire [2:0]             s_mmio_arsize,
	input  wire [1:0]             s_mmio_arburst,
	input  wire                   s_mmio_arvalid,
	output wire                   s_mmio_arready,
	output wire [MMIO_ID_W-1:0]   s_mmio_rid,
	output wire [MMIO_DATA_W-1:0] s_mmio_rdata,
	output wire [1:0]             s_mmio_rresp,
	output wire                   s_mmio_rlast,
	output wire                   s_mmio_rvalid,
	input  wire                   s_mmio_rready,

	/* -------------------------------------------------------------------------
	 * Inbound DMA Master (AXI4 128-bit master -> DDR4 UMA)
	 * ------------------------------------------------------------------------- */
	output wire [DMA_ID_W-1:0]    m_axi_awid,
	output wire [35:0]            m_axi_awaddr,
	output wire [7:0]             m_axi_awlen,
	output wire [2:0]             m_axi_awsize,
	output wire [1:0]             m_axi_awburst,
	output wire [3:0]             m_axi_awcache,
	output wire [2:0]             m_axi_awprot,
	output wire                   m_axi_awvalid,
	input  wire                   m_axi_awready,
	output wire [127:0]           m_axi_wdata,
	output wire [15:0]            m_axi_wstrb,
	output wire                   m_axi_wlast,
	output wire                   m_axi_wvalid,
	input  wire                   m_axi_wready,
	input  wire [DMA_ID_W-1:0]    m_axi_bid,
	input  wire [1:0]             m_axi_bresp,
	input  wire                   m_axi_bvalid,
	output wire                   m_axi_bready,
	output wire [DMA_ID_W-1:0]    m_axi_arid,
	output wire [35:0]            m_axi_araddr,
	output wire [7:0]             m_axi_arlen,
	output wire [2:0]             m_axi_arsize,
	output wire [1:0]             m_axi_arburst,
	output wire [3:0]             m_axi_arcache,
	output wire [2:0]             m_axi_arprot,
	output wire                   m_axi_arvalid,
	input  wire                   m_axi_arready,
	input  wire [DMA_ID_W-1:0]    m_axi_rid,
	input  wire [127:0]           m_axi_rdata,
	input  wire [1:0]             m_axi_rresp,
	input  wire                   m_axi_rlast,
	input  wire                   m_axi_rvalid,
	output wire                   m_axi_rready,

	/* -------------------------------------------------------------------------
	 * UltraScale+ pcie4_uscale_plus Native 128-bit AXI4-Stream Interfaces
	 * ------------------------------------------------------------------------- */
	/* Requester Request (RQ): RP -> PCIe Core */
	output wire [127:0]           s_axis_rq_tdata,
	output wire [3:0]             s_axis_rq_tkeep,
	output wire [61:0]            s_axis_rq_tuser,
	output wire                   s_axis_rq_tlast,
	output wire                   s_axis_rq_tvalid,
	input  wire [3:0]             s_axis_rq_tready,

	/* Requester Completion (RC): PCIe Core -> RP */
	input  wire [127:0]           m_axis_rc_tdata,
	input  wire [3:0]             m_axis_rc_tkeep,
	input  wire [74:0]            m_axis_rc_tuser,
	input  wire                   m_axis_rc_tlast,
	input  wire                   m_axis_rc_tvalid,
	output wire                   m_axis_rc_tready,

	/* Completer Request (CQ): PCIe Core -> RP */
	input  wire [127:0]           m_axis_cq_tdata,
	input  wire [3:0]             m_axis_cq_tkeep,
	input  wire [87:0]            m_axis_cq_tuser,
	input  wire                   m_axis_cq_tlast,
	input  wire                   m_axis_cq_tvalid,
	output wire                   m_axis_cq_tready,
	output wire [1:0]             pcie_cq_np_req,

	/* Completer Completion (CC): RP -> PCIe Core */
	output wire [127:0]           s_axis_cc_tdata,
	output wire [3:0]             s_axis_cc_tkeep,
	output wire [32:0]            s_axis_cc_tuser,
	output wire                   s_axis_cc_tlast,
	output wire                   s_axis_cc_tvalid,
	input  wire [3:0]             s_axis_cc_tready,

	/* PCIe Hard Block Link & Config Status */
	input  wire                   user_lnk_up,
	input  wire [5:0]             cfg_ltssm_state,
	input  wire [1:0]             cfg_current_speed,
	input  wire [2:0]             cfg_negotiated_width,
	input  wire [1:0]             cfg_max_payload,
	input  wire [2:0]             cfg_max_read_req,

	/* Interrupt Outputs */
	output wire [7:0]             irq_o,
	output wire [3:0]             intx_o
);

	/* Internal CSR <-> Submodule wiring */
	wire        msi_catch_en;
	wire        inb_dma_force_en;
	wire        mmio_err_slverr;
	wire        ecam_en;
	wire [63:0] msi_addr;
	wire [23:0] cpl_timeout_cycles;
	wire [63:0] dma_base;
	wire [63:0] dma_limit;

	wire [7:0]  cfg_pri_bus;
	wire [7:0]  cfg_sec_bus;
	wire [7:0]  cfg_sub_bus;
	wire        cfg_bme;
	wire        cfg_mse;

	wire [7:0]  msi_set;
	wire [3:0]  intx_set;
	wire [3:0]  intx_clr;

	wire        err_ecam_to;
	wire        err_ecam_ur;
	wire        err_ecam_ca;
	wire        err_mmio_to;
	wire        err_mmio_ur;
	wire        err_mmio_ca;
	wire        err_inb_wr_oob;
	wire        err_inb_rd_oob;

	/* Internal RQ streams -> Arbiter */
	wire [127:0] ecam_rq_tdata, mmio_wr_rq_tdata, mmio_rd_rq_tdata;
	wire [3:0]   ecam_rq_tkeep, mmio_wr_rq_tkeep, mmio_rd_rq_tkeep;
	wire [61:0]  ecam_rq_tuser, mmio_wr_rq_tuser, mmio_rd_rq_tuser;
	wire         ecam_rq_tlast, mmio_wr_rq_tlast, mmio_rd_rq_tlast;
	wire         ecam_rq_tvalid, mmio_wr_rq_tvalid, mmio_rd_rq_tvalid;
	wire         ecam_rq_tready, mmio_wr_rq_tready, mmio_rd_rq_tready;
	wire         ecam_rq_cancel, ecam_rq_abort_mid, ecam_rq_sop_tx;
	wire         mmio_wr_rq_cancel, mmio_wr_rq_abort_mid, mmio_wr_rq_sop_tx;
	wire         mmio_rd_rq_cancel, mmio_rd_rq_sop_tx;

	/* Internal RC streams <- Demux */
	wire [127:0] ecam_rc_tdata, mmio_rc_tdata;
	wire [3:0]   ecam_rc_tkeep, mmio_rc_tkeep;
	wire [74:0]  ecam_rc_tuser, mmio_rc_tuser;
	wire         ecam_rc_tlast, mmio_rc_tlast;
	wire         ecam_rc_tvalid, mmio_rc_tvalid;
	wire         ecam_rc_tready, mmio_rc_tready;

	mp_pcie_rp_csr #(
		.DEFAULT_MSI_ADDR  (DEFAULT_MSI_ADDR),
		.DEFAULT_DMA_BASE  (DEFAULT_DMA_BASE),
		.DEFAULT_DMA_LIMIT (DEFAULT_DMA_LIMIT),
		.DEFAULT_TIMEOUT   (DEFAULT_TIMEOUT)
	) u_csr (
		.clk                    (clk),
		.rst_n                  (rst_n),
		.s_csr_awaddr           (s_csr_awaddr),
		.s_csr_awprot           (s_csr_awprot),
		.s_csr_awvalid          (s_csr_awvalid),
		.s_csr_awready          (s_csr_awready),
		.s_csr_wdata            (s_csr_wdata),
		.s_csr_wstrb            (s_csr_wstrb),
		.s_csr_wvalid           (s_csr_wvalid),
		.s_csr_wready           (s_csr_wready),
		.s_csr_bresp            (s_csr_bresp),
		.s_csr_bvalid           (s_csr_bvalid),
		.s_csr_bready           (s_csr_bready),
		.s_csr_araddr           (s_csr_araddr),
		.s_csr_arprot           (s_csr_arprot),
		.s_csr_arvalid          (s_csr_arvalid),
		.s_csr_arready          (s_csr_arready),
		.s_csr_rdata            (s_csr_rdata),
		.s_csr_rresp            (s_csr_rresp),
		.s_csr_rvalid           (s_csr_rvalid),
		.s_csr_rready           (s_csr_rready),
		.user_lnk_up_i          (user_lnk_up),
		.cfg_ltssm_state_i      (cfg_ltssm_state),
		.cfg_current_speed_i    (cfg_current_speed),
		.cfg_negotiated_width_i (cfg_negotiated_width),
		.cfg_max_payload_i      (cfg_max_payload),
		.cfg_max_read_req_i     (cfg_max_read_req),
		.cfg_pri_bus_i          (cfg_pri_bus),
		.cfg_sec_bus_i          (cfg_sec_bus),
		.cfg_sub_bus_i          (cfg_sub_bus),
		.msi_set_i              (msi_set),
		.intx_set_i             (intx_set),
		.intx_clr_i             (intx_clr),
		.err_ecam_to_i          (err_ecam_to),
		.err_ecam_ur_i          (err_ecam_ur),
		.err_ecam_ca_i          (err_ecam_ca),
		.err_mmio_to_i          (err_mmio_to),
		.err_mmio_ur_i          (err_mmio_ur),
		.err_mmio_ca_i          (err_mmio_ca),
		.err_inb_wr_oob_i       (err_inb_wr_oob),
		.err_inb_rd_oob_i       (err_inb_rd_oob),
		.msi_catch_en_o         (msi_catch_en),
		.inb_dma_force_en_o     (inb_dma_force_en),
		.mmio_err_slverr_o      (mmio_err_slverr),
		.ecam_en_o              (ecam_en),
		.msi_addr_o             (msi_addr),
		.cpl_timeout_cycles_o   (cpl_timeout_cycles),
		.dma_base_o             (dma_base),
		.dma_limit_o            (dma_limit),
		.irq_o                  (irq_o),
		.intx_o                 (intx_o)
	);

	mp_pcie_rp_ecam #(
		.RP_VENDOR_ID (RP_VENDOR_ID),
		.RP_DEVICE_ID (RP_DEVICE_ID)
	) u_ecam (
		.clk                    (clk),
		.rst_n                  (rst_n),
		.s_ecam_awaddr          (s_ecam_awaddr),
		.s_ecam_awprot          (s_ecam_awprot),
		.s_ecam_awvalid         (s_ecam_awvalid),
		.s_ecam_awready         (s_ecam_awready),
		.s_ecam_wdata           (s_ecam_wdata),
		.s_ecam_wstrb           (s_ecam_wstrb),
		.s_ecam_wvalid          (s_ecam_wvalid),
		.s_ecam_wready          (s_ecam_wready),
		.s_ecam_bresp           (s_ecam_bresp),
		.s_ecam_bvalid          (s_ecam_bvalid),
		.s_ecam_bready          (s_ecam_bready),
		.s_ecam_araddr          (s_ecam_araddr),
		.s_ecam_arprot          (s_ecam_arprot),
		.s_ecam_arvalid         (s_ecam_arvalid),
		.s_ecam_arready         (s_ecam_arready),
		.s_ecam_rdata           (s_ecam_rdata),
		.s_ecam_rresp           (s_ecam_rresp),
		.s_ecam_rvalid          (s_ecam_rvalid),
		.s_ecam_rready          (s_ecam_rready),
		.user_lnk_up_i          (user_lnk_up),
		.cfg_current_speed_i    (cfg_current_speed),
		.cfg_negotiated_width_i (cfg_negotiated_width),
		.ecam_en_i              (ecam_en),
		.cpl_timeout_cycles_i   (cpl_timeout_cycles),
		.cfg_pri_bus_o          (cfg_pri_bus),
		.cfg_sec_bus_o          (cfg_sec_bus),
		.cfg_sub_bus_o          (cfg_sub_bus),
		.cfg_bme_o              (cfg_bme),
		.cfg_mse_o              (cfg_mse),
		.err_ecam_to_o          (err_ecam_to),
		.err_ecam_ur_o          (err_ecam_ur),
		.err_ecam_ca_o          (err_ecam_ca),
		.rq_tdata               (ecam_rq_tdata),
		.rq_tkeep               (ecam_rq_tkeep),
		.rq_tuser               (ecam_rq_tuser),
		.rq_tlast               (ecam_rq_tlast),
		.rq_tvalid              (ecam_rq_tvalid),
		.rq_tready              (ecam_rq_tready),
		.rq_sop_tx_i            (ecam_rq_sop_tx),
		.rq_cancel_o            (ecam_rq_cancel),
		.rq_abort_mid_o         (ecam_rq_abort_mid),
		.rc_tdata               (ecam_rc_tdata),
		.rc_tkeep               (ecam_rc_tkeep),
		.rc_tuser               (ecam_rc_tuser),
		.rc_tlast               (ecam_rc_tlast),
		.rc_tvalid              (ecam_rc_tvalid),
		.rc_tready              (ecam_rc_tready)
	);

	mp_pcie_rp_out_mmio #(
		.DATA_W (MMIO_DATA_W),
		.STRB_W (MMIO_STRB_W),
		.ID_W   (MMIO_ID_W)
	) u_out_mmio (
		.clk                  (clk),
		.rst_n                (rst_n),
		.s_mmio_awid          (s_mmio_awid),
		.s_mmio_awaddr        (s_mmio_awaddr),
		.s_mmio_awlen         (s_mmio_awlen),
		.s_mmio_awsize        (s_mmio_awsize),
		.s_mmio_awburst       (s_mmio_awburst),
		.s_mmio_awvalid       (s_mmio_awvalid),
		.s_mmio_awready       (s_mmio_awready),
		.s_mmio_wdata         (s_mmio_wdata),
		.s_mmio_wstrb         (s_mmio_wstrb),
		.s_mmio_wlast         (s_mmio_wlast),
		.s_mmio_wvalid        (s_mmio_wvalid),
		.s_mmio_wready        (s_mmio_wready),
		.s_mmio_bid           (s_mmio_bid),
		.s_mmio_bresp         (s_mmio_bresp),
		.s_mmio_bvalid        (s_mmio_bvalid),
		.s_mmio_bready        (s_mmio_bready),
		.s_mmio_arid          (s_mmio_arid),
		.s_mmio_araddr        (s_mmio_araddr),
		.s_mmio_arlen         (s_mmio_arlen),
		.s_mmio_arsize        (s_mmio_arsize),
		.s_mmio_arburst       (s_mmio_arburst),
		.s_mmio_arvalid       (s_mmio_arvalid),
		.s_mmio_arready       (s_mmio_arready),
		.s_mmio_rid           (s_mmio_rid),
		.s_mmio_rdata         (s_mmio_rdata),
		.s_mmio_rresp         (s_mmio_rresp),
		.s_mmio_rlast         (s_mmio_rlast),
		.s_mmio_rvalid        (s_mmio_rvalid),
		.s_mmio_rready        (s_mmio_rready),
		.user_lnk_up_i        (user_lnk_up),
		.cfg_pri_bus_i        (cfg_pri_bus),
		.mmio_err_slverr_i    (mmio_err_slverr),
		.cpl_timeout_cycles_i (cpl_timeout_cycles),
		.err_mmio_to_o        (err_mmio_to),
		.err_mmio_ur_o        (err_mmio_ur),
		.err_mmio_ca_o        (err_mmio_ca),
		.wr_rq_tdata          (mmio_wr_rq_tdata),
		.wr_rq_tkeep          (mmio_wr_rq_tkeep),
		.wr_rq_tuser          (mmio_wr_rq_tuser),
		.wr_rq_tlast          (mmio_wr_rq_tlast),
		.wr_rq_tvalid         (mmio_wr_rq_tvalid),
		.wr_rq_tready         (mmio_wr_rq_tready),
		.wr_rq_sop_tx_i       (mmio_wr_rq_sop_tx),
		.wr_rq_cancel_o       (mmio_wr_rq_cancel),
		.wr_rq_abort_mid_o    (mmio_wr_rq_abort_mid),
		.rd_rq_tdata          (mmio_rd_rq_tdata),
		.rd_rq_tkeep          (mmio_rd_rq_tkeep),
		.rd_rq_tuser          (mmio_rd_rq_tuser),
		.rd_rq_tlast          (mmio_rd_rq_tlast),
		.rd_rq_tvalid         (mmio_rd_rq_tvalid),
		.rd_rq_tready         (mmio_rd_rq_tready),
		.rd_rq_sop_tx_i       (mmio_rd_rq_sop_tx),
		.rd_rq_cancel_o       (mmio_rd_rq_cancel),
		.rd_rc_tdata          (mmio_rc_tdata),
		.rd_rc_tkeep          (mmio_rc_tkeep),
		.rd_rc_tuser          (mmio_rc_tuser),
		.rd_rc_tlast          (mmio_rc_tlast),
		.rd_rc_tvalid         (mmio_rc_tvalid),
		.rd_rc_tready         (mmio_rc_tready)
	);

	mp_pcie_rp_rq_arb u_rq_arb (
		.clk          (clk),
		.rst_n        (rst_n),
		.s0_tdata     (ecam_rq_tdata),
		.s0_tkeep     (ecam_rq_tkeep),
		.s0_tuser     (ecam_rq_tuser),
		.s0_tlast     (ecam_rq_tlast),
		.s0_tvalid    (ecam_rq_tvalid),
		.s0_tready    (ecam_rq_tready),
		.s0_cancel    (ecam_rq_cancel),
		.s0_abort_mid (ecam_rq_abort_mid),
		.s0_sop_tx_o  (ecam_rq_sop_tx),
		.s1_tdata     (mmio_wr_rq_tdata),
		.s1_tkeep     (mmio_wr_rq_tkeep),
		.s1_tuser     (mmio_wr_rq_tuser),
		.s1_tlast     (mmio_wr_rq_tlast),
		.s1_tvalid    (mmio_wr_rq_tvalid),
		.s1_tready    (mmio_wr_rq_tready),
		.s1_cancel    (mmio_wr_rq_cancel),
		.s1_abort_mid (mmio_wr_rq_abort_mid),
		.s1_sop_tx_o  (mmio_wr_rq_sop_tx),
		.s2_tdata     (mmio_rd_rq_tdata),
		.s2_tkeep     (mmio_rd_rq_tkeep),
		.s2_tuser     (mmio_rd_rq_tuser),
		.s2_tlast     (mmio_rd_rq_tlast),
		.s2_tvalid    (mmio_rd_rq_tvalid),
		.s2_tready    (mmio_rd_rq_tready),
		.s2_cancel    (mmio_rd_rq_cancel),
		.s2_sop_tx_o  (mmio_rd_rq_sop_tx),
		.m_tdata      (s_axis_rq_tdata),
		.m_tkeep      (s_axis_rq_tkeep),
		.m_tuser      (s_axis_rq_tuser),
		.m_tlast      (s_axis_rq_tlast),
		.m_tvalid     (s_axis_rq_tvalid),
		.m_tready     (s_axis_rq_tready[0])
	);

	mp_pcie_rp_rc_demux u_rc_demux (
		.clk       (clk),
		.rst_n     (rst_n),
		.s_tdata   (m_axis_rc_tdata),
		.s_tkeep   (m_axis_rc_tkeep),
		.s_tuser   (m_axis_rc_tuser),
		.s_tlast   (m_axis_rc_tlast),
		.s_tvalid  (m_axis_rc_tvalid),
		.s_tready  (m_axis_rc_tready),
		.m0_tdata  (ecam_rc_tdata),
		.m0_tkeep  (ecam_rc_tkeep),
		.m0_tuser  (ecam_rc_tuser),
		.m0_tlast  (ecam_rc_tlast),
		.m0_tvalid (ecam_rc_tvalid),
		.m0_tready (ecam_rc_tready),
		.m1_tdata  (mmio_rc_tdata),
		.m1_tkeep  (mmio_rc_tkeep),
		.m1_tuser  (mmio_rc_tuser),
		.m1_tlast  (mmio_rc_tlast),
		.m1_tvalid (mmio_rc_tvalid),
		.m1_tready (mmio_rc_tready)
	);

	mp_pcie_rp_inb_dma #(
		.DMA_ID_W (DMA_ID_W)
	) u_inb_dma (
		.clk                (clk),
		.rst_n              (rst_n),
		.m_axis_cq_tdata    (m_axis_cq_tdata),
		.m_axis_cq_tkeep    (m_axis_cq_tkeep),
		.m_axis_cq_tuser    (m_axis_cq_tuser),
		.m_axis_cq_tlast    (m_axis_cq_tlast),
		.m_axis_cq_tvalid   (m_axis_cq_tvalid),
		.m_axis_cq_tready   (m_axis_cq_tready),
		.pcie_cq_np_req_o   (pcie_cq_np_req),
		.s_axis_cc_tdata    (s_axis_cc_tdata),
		.s_axis_cc_tkeep    (s_axis_cc_tkeep),
		.s_axis_cc_tuser    (s_axis_cc_tuser),
		.s_axis_cc_tlast    (s_axis_cc_tlast),
		.s_axis_cc_tvalid   (s_axis_cc_tvalid),
		.s_axis_cc_tready   (s_axis_cc_tready[0]),
		.m_axi_awid         (m_axi_awid),
		.m_axi_awaddr       (m_axi_awaddr),
		.m_axi_awlen        (m_axi_awlen),
		.m_axi_awsize       (m_axi_awsize),
		.m_axi_awburst      (m_axi_awburst),
		.m_axi_awcache      (m_axi_awcache),
		.m_axi_awprot       (m_axi_awprot),
		.m_axi_awvalid      (m_axi_awvalid),
		.m_axi_awready      (m_axi_awready),
		.m_axi_wdata        (m_axi_wdata),
		.m_axi_wstrb        (m_axi_wstrb),
		.m_axi_wlast        (m_axi_wlast),
		.m_axi_wvalid       (m_axi_wvalid),
		.m_axi_wready       (m_axi_wready),
		.m_axi_bid          (m_axi_bid),
		.m_axi_bresp        (m_axi_bresp),
		.m_axi_bvalid       (m_axi_bvalid),
		.m_axi_bready       (m_axi_bready),
		.m_axi_arid         (m_axi_arid),
		.m_axi_araddr       (m_axi_araddr),
		.m_axi_arlen        (m_axi_arlen),
		.m_axi_arsize       (m_axi_arsize),
		.m_axi_arburst      (m_axi_arburst),
		.m_axi_arcache      (m_axi_arcache),
		.m_axi_arprot       (m_axi_arprot),
		.m_axi_arvalid      (m_axi_arvalid),
		.m_axi_arready      (m_axi_arready),
		.m_axi_rid          (m_axi_rid),
		.m_axi_rdata        (m_axi_rdata),
		.m_axi_rresp        (m_axi_rresp),
		.m_axi_rlast        (m_axi_rlast),
		.m_axi_rvalid       (m_axi_rvalid),
		.m_axi_rready       (m_axi_rready),
		.cfg_pri_bus_i      (cfg_pri_bus),
		.cfg_bme_i          (cfg_bme),
		.inb_dma_force_en_i (inb_dma_force_en),
		.msi_catch_en_i     (msi_catch_en),
		.msi_addr_i         (msi_addr),
		.dma_base_i         (dma_base),
		.dma_limit_i        (dma_limit),
		.msi_set_o          (msi_set),
		.intx_set_o         (intx_set),
		.intx_clr_o         (intx_clr),
		.err_inb_wr_oob_o   (err_inb_wr_oob),
		.err_inb_rd_oob_o   (err_inb_rd_oob)
	);

	wire unused_ok = &{1'b0, s_axis_rq_tready[3:1], s_axis_cc_tready[3:1], cfg_mse};

endmodule

`default_nettype wire
