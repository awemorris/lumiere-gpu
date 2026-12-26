/*
 * Moonphaser SoC — Lightweight PCIe Gen3 x4 Root Port
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_pcie_rp_xcku5p: Kintex UltraScale+ (xcku5p-ffvb676-2-i) board-level wrapper
 *                    connecting mp_pcie_rp_core to Xilinx pcie4_uscale_plus
 *                    configured in Root Port Gen3 x4 128-bit @ 250 MHz mode.
 *
 * Expected Vivado IP module name: mp_pcie4_uscale_plus_rp
 * (See rtl/soc/mp1/pcierp/README.md for exact create_ip Tcl settings,
 *  and mp_pcie4_uscale_plus_rp_stub.v for lint-only port verification.)
 *
 * Reset Domain Note:
 *   user_rst_no deasserts synchronously in user_clk_o when both pcie_perst_n
 *   is deasserted and user_reset from the hard block is low. SoC integration
 *   must place a reset-isolating async AXI CDC bridge between SoC clocks and
 *   user_clk_o so a transceiver/link user_reset event never stalls SoC fabrics.
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_pcie_rp_xcku5p #(
	parameter integer MMIO_DATA_W       = 128,
	parameter integer MMIO_STRB_W       = MMIO_DATA_W / 8,
	parameter integer MMIO_ID_W         = 4,
	parameter integer DMA_ID_W          = 4,
	parameter [15:0]  RP_VENDOR_ID      = 16'h10EE,
	parameter [15:0]  RP_DEVICE_ID      = 16'h9134,
	parameter [63:0]  DEFAULT_MSI_ADDR  = 64'h0000_0000_FEE0_0000,
	parameter [63:0]  DEFAULT_DMA_BASE  = 64'h0000_0000_8000_0000,
	parameter [63:0]  DEFAULT_DMA_LIMIT = 64'h0000_0000_BFFF_FFFF
) (
	/* PCIe Physical Interface (Gen3 x4 + 100 MHz RefClk + PERST#) */
	input  wire                   pcie_refclk_p,
	input  wire                   pcie_refclk_n,
	input  wire                   pcie_perst_n,
	input  wire                   sw_rst_ni,
	output wire [3:0]             pcie_txp,
	output wire [3:0]             pcie_txn,
	input  wire [3:0]             pcie_rxp,
	input  wire [3:0]             pcie_rxn,

	/* Generated 250 MHz PCIe User Clock, Sync Reset & Link Up */
	output wire                   user_clk_o,
	output wire                   user_rst_no,
	output wire                   user_lnk_up_o,

	/* RP CSRs (AXI4-Lite 32-bit, user_clk_o domain) */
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

	/* Outbound ECAM (AXI4-Lite 32-bit, 28-bit offset, user_clk_o domain) */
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

	/* Outbound MMIO (AXI4 64/128-bit slave, 36-bit addr, user_clk_o domain) */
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

	/* Inbound DMA (AXI4 128-bit master -> DDR4 UMA, user_clk_o domain) */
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

	/* Interrupts (user_clk_o domain) */
	output wire [7:0]             irq_o,
	output wire [3:0]             intx_o
);

	wire sys_clk;
	wire sys_clk_gt;
	wire user_clk;
	wire user_reset;
	wire user_lnk_up;

	/* 100 MHz PCIe differential reference clock buffer */
	IBUFDS_GTE4 #(
		.REFCLK_EN_TX_PATH  (1'b0),
		.REFCLK_HROW_CK_SEL (2'b00),
		.REFCLK_ICNTL_RX    (2'b00)
	) u_refclk_buf (
		.I     (pcie_refclk_p),
		.IB    (pcie_refclk_n),
		.CEB   (1'b0),
		.O     (sys_clk_gt),
		.ODIV2 (sys_clk)
	);

	/* Synchronized active-low reset for user_clk domain */
	wire rst_async_n = pcie_perst_n && !user_reset && sw_rst_ni;
	(* ASYNC_REG = "TRUE" *) reg [1:0] rst_sync_r;
	always @(posedge user_clk or negedge rst_async_n) begin
		if (!rst_async_n)
			rst_sync_r <= 2'b00;
		else
			rst_sync_r <= {rst_sync_r[0], 1'b1};
	end

	wire user_rst_n = rst_sync_r[1];
	assign user_clk_o    = user_clk;
	assign user_rst_no   = user_rst_n;
	assign user_lnk_up_o = user_lnk_up;

	/* Native 128-bit AXI4-Stream wires between pcie4_uscale_plus and mp_pcie_rp_core */
	wire [127:0] s_axis_rq_tdata;
	wire [3:0]   s_axis_rq_tkeep;
	wire [61:0]  s_axis_rq_tuser;
	wire         s_axis_rq_tlast;
	wire         s_axis_rq_tvalid;
	wire [3:0]   s_axis_rq_tready;

	wire [127:0] m_axis_rc_tdata;
	wire [3:0]   m_axis_rc_tkeep;
	wire [74:0]  m_axis_rc_tuser;
	wire         m_axis_rc_tlast;
	wire         m_axis_rc_tvalid;
	wire         m_axis_rc_tready;

	wire [127:0] m_axis_cq_tdata;
	wire [3:0]   m_axis_cq_tkeep;
	wire [87:0]  m_axis_cq_tuser;
	wire         m_axis_cq_tlast;
	wire         m_axis_cq_tvalid;
	wire         m_axis_cq_tready;
	wire [1:0]   pcie_cq_np_req;

	wire [127:0] s_axis_cc_tdata;
	wire [3:0]   s_axis_cc_tkeep;
	wire [32:0]  s_axis_cc_tuser;
	wire         s_axis_cc_tlast;
	wire         s_axis_cc_tvalid;
	wire [3:0]   s_axis_cc_tready;

	wire [5:0]   cfg_ltssm_state;
	wire [1:0]   cfg_current_speed;
	wire [2:0]   cfg_negotiated_width;
	wire [1:0]   cfg_max_payload;
	wire [2:0]   cfg_max_read_req;

	/* Xilinx pcie4_uscale_plus:1.3 IP instance (Root Port Gen3 x4, 128-bit @ 250 MHz) */
	mp_pcie4_uscale_plus_rp u_pcie4_ip (
		.pci_exp_txp          (pcie_txp),
		.pci_exp_txn          (pcie_txn),
		.pci_exp_rxp          (pcie_rxp),
		.pci_exp_rxn          (pcie_rxn),
		.sys_clk              (sys_clk),
		.sys_clk_gt           (sys_clk_gt),
		.sys_reset            (pcie_perst_n),
		.user_clk             (user_clk),
		.user_reset           (user_reset),
		.user_lnk_up          (user_lnk_up),

		.s_axis_rq_tdata      (s_axis_rq_tdata),
		.s_axis_rq_tkeep      (s_axis_rq_tkeep),
		.s_axis_rq_tuser      (s_axis_rq_tuser),
		.s_axis_rq_tlast      (s_axis_rq_tlast),
		.s_axis_rq_tvalid     (s_axis_rq_tvalid),
		.s_axis_rq_tready     (s_axis_rq_tready),

		.m_axis_rc_tdata      (m_axis_rc_tdata),
		.m_axis_rc_tkeep      (m_axis_rc_tkeep),
		.m_axis_rc_tuser      (m_axis_rc_tuser),
		.m_axis_rc_tlast      (m_axis_rc_tlast),
		.m_axis_rc_tvalid     (m_axis_rc_tvalid),
		.m_axis_rc_tready     (m_axis_rc_tready),

		.m_axis_cq_tdata      (m_axis_cq_tdata),
		.m_axis_cq_tkeep      (m_axis_cq_tkeep),
		.m_axis_cq_tuser      (m_axis_cq_tuser),
		.m_axis_cq_tlast      (m_axis_cq_tlast),
		.m_axis_cq_tvalid     (m_axis_cq_tvalid),
		.m_axis_cq_tready     (m_axis_cq_tready),
		.pcie_cq_np_req       (pcie_cq_np_req),

		.s_axis_cc_tdata      (s_axis_cc_tdata),
		.s_axis_cc_tkeep      (s_axis_cc_tkeep),
		.s_axis_cc_tuser      (s_axis_cc_tuser),
		.s_axis_cc_tlast      (s_axis_cc_tlast),
		.s_axis_cc_tvalid     (s_axis_cc_tvalid),
		.s_axis_cc_tready     (s_axis_cc_tready),

		.cfg_ltssm_state                 (cfg_ltssm_state),
		.cfg_current_speed               (cfg_current_speed),
		.cfg_negotiated_width            (cfg_negotiated_width),
		.cfg_max_payload                 (cfg_max_payload),
		.cfg_max_read_req                (cfg_max_read_req),

		/* Required pcie4_cfg_control inputs (PG213: cfg_link_training_enable MUST be 1) */
		.cfg_link_training_enable        (1'b1),
		.cfg_config_space_enable         (1'b1),
		.cfg_hot_reset_in                (1'b0),
		.cfg_req_pm_transition_l23_ready (1'b0),
		.cfg_ds_port_number              (8'h01),
		.cfg_ds_bus_number               (8'h00),
		.cfg_ds_device_number            (5'h00),
		.cfg_dsn                         (64'd0),
		.cfg_power_state_change_ack      (1'b0),
		.cfg_err_cor_in                  (1'b0),
		.cfg_err_uncor_in                (1'b0),
		.cfg_flr_done                    (4'd0),
		.cfg_vf_flr_func_num             (8'd0),
		.cfg_vf_flr_done                 (1'b0),

		/* Unused pcie4_cfg_mesg_tx / cfg_fc / cfg_interrupt / cfg_msi / cfg_pm inputs */
		.cfg_msg_transmit                             (1'b0),
		.cfg_msg_transmit_type                        (3'd0),
		.cfg_msg_transmit_data                        (32'd0),
		.cfg_fc_sel                                   (3'd0),
		.cfg_interrupt_int                            (4'd0),
		.cfg_interrupt_pending                        (4'd0),
		.cfg_interrupt_msi_select                     (2'd0),
		.cfg_interrupt_msi_int                        (32'd0),
		.cfg_interrupt_msi_pending_status             (32'd0),
		.cfg_interrupt_msi_pending_status_data_enable (1'b0),
		.cfg_interrupt_msi_pending_status_function_num(2'd0),
		.cfg_interrupt_msi_attr                       (3'd0),
		.cfg_interrupt_msi_tph_present                (1'b0),
		.cfg_interrupt_msi_tph_type                   (2'd0),
		.cfg_interrupt_msi_tph_st_tag                 (8'd0),
		.cfg_interrupt_msi_function_number            (8'd0),
		.cfg_pm_aspm_l1_entry_reject                  (1'b0),
		.cfg_pm_aspm_tx_l0s_entry_disable             (1'b0)
	);

	mp_pcie_rp_core #(
		.MMIO_DATA_W       (MMIO_DATA_W),
		.MMIO_STRB_W       (MMIO_STRB_W),
		.MMIO_ID_W         (MMIO_ID_W),
		.DMA_ID_W          (DMA_ID_W),
		.RP_VENDOR_ID      (RP_VENDOR_ID),
		.RP_DEVICE_ID      (RP_DEVICE_ID),
		.DEFAULT_MSI_ADDR  (DEFAULT_MSI_ADDR),
		.DEFAULT_DMA_BASE  (DEFAULT_DMA_BASE),
		.DEFAULT_DMA_LIMIT (DEFAULT_DMA_LIMIT)
	) u_rp_core (
		.clk                  (user_clk),
		.rst_n                (user_rst_n),

		.s_csr_awaddr         (s_csr_awaddr),
		.s_csr_awprot         (s_csr_awprot),
		.s_csr_awvalid        (s_csr_awvalid),
		.s_csr_awready        (s_csr_awready),
		.s_csr_wdata          (s_csr_wdata),
		.s_csr_wstrb          (s_csr_wstrb),
		.s_csr_wvalid         (s_csr_wvalid),
		.s_csr_wready         (s_csr_wready),
		.s_csr_bresp          (s_csr_bresp),
		.s_csr_bvalid         (s_csr_bvalid),
		.s_csr_bready         (s_csr_bready),
		.s_csr_araddr         (s_csr_araddr),
		.s_csr_arprot         (s_csr_arprot),
		.s_csr_arvalid        (s_csr_arvalid),
		.s_csr_arready        (s_csr_arready),
		.s_csr_rdata          (s_csr_rdata),
		.s_csr_rresp          (s_csr_rresp),
		.s_csr_rvalid         (s_csr_rvalid),
		.s_csr_rready         (s_csr_rready),

		.s_ecam_awaddr        (s_ecam_awaddr),
		.s_ecam_awprot        (s_ecam_awprot),
		.s_ecam_awvalid       (s_ecam_awvalid),
		.s_ecam_awready       (s_ecam_awready),
		.s_ecam_wdata         (s_ecam_wdata),
		.s_ecam_wstrb         (s_ecam_wstrb),
		.s_ecam_wvalid        (s_ecam_wvalid),
		.s_ecam_wready        (s_ecam_wready),
		.s_ecam_bresp         (s_ecam_bresp),
		.s_ecam_bvalid        (s_ecam_bvalid),
		.s_ecam_bready        (s_ecam_bready),
		.s_ecam_araddr        (s_ecam_araddr),
		.s_ecam_arprot        (s_ecam_arprot),
		.s_ecam_arvalid       (s_ecam_arvalid),
		.s_ecam_arready       (s_ecam_arready),
		.s_ecam_rdata         (s_ecam_rdata),
		.s_ecam_rresp         (s_ecam_rresp),
		.s_ecam_rvalid        (s_ecam_rvalid),
		.s_ecam_rready        (s_ecam_rready),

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

		.m_axi_awid           (m_axi_awid),
		.m_axi_awaddr         (m_axi_awaddr),
		.m_axi_awlen          (m_axi_awlen),
		.m_axi_awsize         (m_axi_awsize),
		.m_axi_awburst        (m_axi_awburst),
		.m_axi_awcache        (m_axi_awcache),
		.m_axi_awprot         (m_axi_awprot),
		.m_axi_awvalid        (m_axi_awvalid),
		.m_axi_awready        (m_axi_awready),
		.m_axi_wdata          (m_axi_wdata),
		.m_axi_wstrb          (m_axi_wstrb),
		.m_axi_wlast          (m_axi_wlast),
		.m_axi_wvalid         (m_axi_wvalid),
		.m_axi_wready         (m_axi_wready),
		.m_axi_bid            (m_axi_bid),
		.m_axi_bresp          (m_axi_bresp),
		.m_axi_bvalid         (m_axi_bvalid),
		.m_axi_bready         (m_axi_bready),
		.m_axi_arid           (m_axi_arid),
		.m_axi_araddr         (m_axi_araddr),
		.m_axi_arlen          (m_axi_arlen),
		.m_axi_arsize         (m_axi_arsize),
		.m_axi_arburst        (m_axi_arburst),
		.m_axi_arcache        (m_axi_arcache),
		.m_axi_arprot         (m_axi_arprot),
		.m_axi_arvalid        (m_axi_arvalid),
		.m_axi_arready        (m_axi_arready),
		.m_axi_rid            (m_axi_rid),
		.m_axi_rdata          (m_axi_rdata),
		.m_axi_rresp          (m_axi_rresp),
		.m_axi_rlast          (m_axi_rlast),
		.m_axi_rvalid         (m_axi_rvalid),
		.m_axi_rready         (m_axi_rready),

		.s_axis_rq_tdata      (s_axis_rq_tdata),
		.s_axis_rq_tkeep      (s_axis_rq_tkeep),
		.s_axis_rq_tuser      (s_axis_rq_tuser),
		.s_axis_rq_tlast      (s_axis_rq_tlast),
		.s_axis_rq_tvalid     (s_axis_rq_tvalid),
		.s_axis_rq_tready     (s_axis_rq_tready),

		.m_axis_rc_tdata      (m_axis_rc_tdata),
		.m_axis_rc_tkeep      (m_axis_rc_tkeep),
		.m_axis_rc_tuser      (m_axis_rc_tuser),
		.m_axis_rc_tlast      (m_axis_rc_tlast),
		.m_axis_rc_tvalid     (m_axis_rc_tvalid),
		.m_axis_rc_tready     (m_axis_rc_tready),

		.m_axis_cq_tdata      (m_axis_cq_tdata),
		.m_axis_cq_tkeep      (m_axis_cq_tkeep),
		.m_axis_cq_tuser      (m_axis_cq_tuser),
		.m_axis_cq_tlast      (m_axis_cq_tlast),
		.m_axis_cq_tvalid     (m_axis_cq_tvalid),
		.m_axis_cq_tready     (m_axis_cq_tready),
		.pcie_cq_np_req       (pcie_cq_np_req),

		.s_axis_cc_tdata      (s_axis_cc_tdata),
		.s_axis_cc_tkeep      (s_axis_cc_tkeep),
		.s_axis_cc_tuser      (s_axis_cc_tuser),
		.s_axis_cc_tlast      (s_axis_cc_tlast),
		.s_axis_cc_tvalid     (s_axis_cc_tvalid),
		.s_axis_cc_tready     (s_axis_cc_tready),

		.user_lnk_up          (user_lnk_up),
		.cfg_ltssm_state      (cfg_ltssm_state),
		.cfg_current_speed    (cfg_current_speed),
		.cfg_negotiated_width (cfg_negotiated_width),
		.cfg_max_payload      (cfg_max_payload),
		.cfg_max_read_req     (cfg_max_read_req),

		.irq_o                (irq_o),
		.intx_o               (intx_o)
	);

endmodule

`default_nettype wire
