/*
 * Moonphaser SoC — Lightweight PCIe Gen3 x4 Root Port
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_pcie_rp_csr: Root Port Control & Status Registers (AXI4-Lite 32-bit).
 *
 * Register Map (12-bit byte offset):
 *   0x000  RP_ID               (RO)   0x4D50_0100 ("MP" v1.0)
 *   0x004  RP_LINK_STATUS      (RO)   [0] lnk_up, [6:1] ltssm, [9:8] speed,
 *                                     [14:12] width, [17:16] mps, [22:20] mrrs
 *   0x008  RP_CTRL             (RW)   [0] msi_catch_en (rst 1),
 *                                     [1] inb_dma_force_en (rst 1),
 *                                     [2] mmio_err_slverr (rst 0),
 *                                     [3] ecam_en (rst 1),
 *                                     [8] cnt_clear (W1P)
 *   0x00C  RP_BUS_NUM          (RO)   {8'd0, sub_bus, sec_bus, pri_bus}
 *   0x010  RP_MSI_ADDR_LO      (RW)   MSI doorbell addr[31:0] (rst 0xFEE0_0000)
 *   0x014  RP_MSI_ADDR_HI      (RW)   MSI doorbell addr[63:32] (rst 0x0000_0000)
 *   0x018  RP_MSI_ENABLE       (RW)   [7:0] MSI vector enable mask (rst 0x00)
 *   0x01C  RP_MSI_PENDING      (RW1C) [7:0] MSI vector pending bits
 *   0x020  RP_MSI_STATUS       (RO)   [7:0] msi_pending & msi_enable (= irq_o)
 *   0x024  RP_INTX_STATUS      (RO)   [3:0] live virtual-wire INTA..D (= intx_o)
 *   0x028  RP_CPL_TIMEOUT      (RW)   [23:0] completion timeout cycles (rst 4000000 = 16 ms)
 *   0x02C  RP_DMA_BASE_LO      (RW)   Inbound UMA base[31:0] (rst 0x8000_0000)
 *   0x030  RP_DMA_BASE_HI      (RW)   Inbound UMA base[63:32] (rst 0x0000_0000)
 *   0x034  RP_DMA_LIMIT_LO     (RW)   Inbound UMA limit[31:0] (rst 0xBFFF_FFFF)
 *   0x038  RP_DMA_LIMIT_HI     (RW)   Inbound UMA limit[63:32] (rst 0x0000_0000)
 *   0x040  RP_ERR_TIMEOUT_CNT  (RO)   [15:0] completion timeout count
 *   0x044  RP_ERR_UR_CNT       (RO)   [15:0] unsupported request count
 *   0x048  RP_ERR_CA_CNT       (RO)   [15:0] completer abort / RC err count
 *   0x04C  RP_ERR_INB_OOB_CNT  (RO)   [15:0] inbound out-of-range count
 *   0x050  RP_ERR_STATUS       (RW1C) [7:0] sticky error flags
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_pcie_rp_csr #(
	parameter [63:0] DEFAULT_MSI_ADDR  = 64'h0000_0000_FEE0_0000,
	parameter [63:0] DEFAULT_DMA_BASE  = 64'h0000_0000_8000_0000,
	parameter [63:0] DEFAULT_DMA_LIMIT = 64'h0000_0000_BFFF_FFFF,
	parameter [23:0] DEFAULT_TIMEOUT   = 24'd4_000_000
) (
	input  wire        clk,
	input  wire        rst_n,

	/* AXI4-Lite 32-bit slave */
	input  wire [11:0] s_csr_awaddr,
	input  wire [2:0]  s_csr_awprot,
	input  wire        s_csr_awvalid,
	output wire        s_csr_awready,
	input  wire [31:0] s_csr_wdata,
	input  wire [3:0]  s_csr_wstrb,
	input  wire        s_csr_wvalid,
	output wire        s_csr_wready,
	output reg  [1:0]  s_csr_bresp,
	output reg         s_csr_bvalid,
	input  wire        s_csr_bready,
	input  wire [11:0] s_csr_araddr,
	input  wire [2:0]  s_csr_arprot,
	input  wire        s_csr_arvalid,
	output wire        s_csr_arready,
	output reg  [31:0] s_csr_rdata,
	output reg  [1:0]  s_csr_rresp,
	output reg         s_csr_rvalid,
	input  wire        s_csr_rready,

	/* PCIe hard block status inputs */
	input  wire        user_lnk_up_i,
	input  wire [5:0]  cfg_ltssm_state_i,
	input  wire [1:0]  cfg_current_speed_i,
	input  wire [2:0]  cfg_negotiated_width_i,
	input  wire [1:0]  cfg_max_payload_i,
	input  wire [2:0]  cfg_max_read_req_i,

	/* Bus numbers mirrored from ECAM local Type 1 header */
	input  wire [7:0]  cfg_pri_bus_i,
	input  wire [7:0]  cfg_sec_bus_i,
	input  wire [7:0]  cfg_sub_bus_i,

	/* Inbound MSI & INTx event pulses */
	input  wire [7:0]  msi_set_i,
	input  wire [3:0]  intx_set_i,
	input  wire [3:0]  intx_clr_i,

	/* Error event pulses */
	input  wire        err_ecam_to_i,
	input  wire        err_ecam_ur_i,
	input  wire        err_ecam_ca_i,
	input  wire        err_mmio_to_i,
	input  wire        err_mmio_ur_i,
	input  wire        err_mmio_ca_i,
	input  wire        err_inb_wr_oob_i,
	input  wire        err_inb_rd_oob_i,

	/* Control & config outputs to bridge submodules */
	output reg         msi_catch_en_o,
	output reg         inb_dma_force_en_o,
	output reg         mmio_err_slverr_o,
	output reg         ecam_en_o,
	output wire [63:0] msi_addr_o,
	output reg  [23:0] cpl_timeout_cycles_o,
	output wire [63:0] dma_base_o,
	output wire [63:0] dma_limit_o,

	/* Interrupt outputs */
	output wire [7:0]  irq_o,
	output wire [3:0]  intx_o
);

	localparam [31:0] RP_ID_VAL = 32'h4D50_0100;

	/* Programmable registers */
	reg [31:0] msi_addr_lo_r;
	reg [31:0] msi_addr_hi_r;
	reg [7:0]  msi_enable_r;
	reg [7:0]  msi_pending_r;
	reg [3:0]  intx_status_r;
	reg [31:0] dma_base_lo_r;
	reg [31:0] dma_base_hi_r;
	reg [31:0] dma_limit_lo_r;
	reg [31:0] dma_limit_hi_r;

	/* Error counters and sticky flags */
	reg [15:0] err_to_cnt_r;
	reg [15:0] err_ur_cnt_r;
	reg [15:0] err_ca_cnt_r;
	reg [15:0] err_oob_cnt_r;
	reg [7:0]  err_status_r;

	/* AXI4-Lite write hold registers (supports AW/W in any relative order) */
	reg        aw_hold_r;
	reg [11:0] aw_addr_r;
	reg        w_hold_r;
	reg [31:0] w_data_r;
	reg [3:0]  w_strb_r;

	wire       wr_can_fire;
	wire [11:0] wr_addr;
	wire [31:0] wr_data;
	wire [3:0]  wr_strb;
	wire        aw_ready_w;
	wire        w_ready_w;
	wire        ar_ready_w;

	assign aw_ready_w    = !aw_hold_r && !s_csr_bvalid;
	assign w_ready_w     = !w_hold_r && !s_csr_bvalid;
	assign s_csr_awready = aw_ready_w;
	assign s_csr_wready  = w_ready_w;
	assign ar_ready_w    = !s_csr_rvalid;
	assign s_csr_arready = ar_ready_w;

	assign wr_can_fire = !s_csr_bvalid &&
	                     (aw_hold_r || s_csr_awvalid) &&
	                     (w_hold_r  || s_csr_wvalid);
	assign wr_addr     = aw_hold_r ? aw_addr_r : s_csr_awaddr;
	assign wr_data     = w_hold_r  ? w_data_r  : s_csr_wdata;
	assign wr_strb     = w_hold_r  ? w_strb_r  : s_csr_wstrb;

	assign msi_addr_o  = {msi_addr_hi_r, msi_addr_lo_r[31:2], 2'b00};
	assign dma_base_o  = {dma_base_hi_r, dma_base_lo_r};
	assign dma_limit_o = {dma_limit_hi_r, dma_limit_lo_r};
	assign irq_o       = msi_pending_r & msi_enable_r;
	assign intx_o      = intx_status_r;

	/* Error event helpers */
	wire [1:0] to_inc  = {1'b0, err_ecam_to_i} + {1'b0, err_mmio_to_i};
	wire [1:0] ur_inc  = {1'b0, err_ecam_ur_i} + {1'b0, err_mmio_ur_i};
	wire [1:0] ca_inc  = {1'b0, err_ecam_ca_i} + {1'b0, err_mmio_ca_i};
	wire [1:0] oob_inc = {1'b0, err_inb_wr_oob_i} + {1'b0, err_inb_rd_oob_i};
	wire [7:0] err_evt = {
		err_inb_rd_oob_i,
		err_inb_wr_oob_i,
		err_mmio_ca_i,
		err_mmio_ur_i,
		err_mmio_to_i,
		err_ecam_ca_i,
		err_ecam_ur_i,
		err_ecam_to_i
	};

	/* Helper for byte-masked 32-bit write */
	function [31:0] mask_wr32;
		input [31:0] old_val;
		input [31:0] new_val;
		input [3:0]  strb;
		begin
			mask_wr32[7:0]   = strb[0] ? new_val[7:0]   : old_val[7:0];
			mask_wr32[15:8]  = strb[1] ? new_val[15:8]  : old_val[15:8];
			mask_wr32[23:16] = strb[2] ? new_val[23:16] : old_val[23:16];
			mask_wr32[31:24] = strb[3] ? new_val[31:24] : old_val[31:24];
		end
	endfunction

	wire cnt_clr_pulse = wr_can_fire && (wr_addr[11:2] == 10'h002) &&
	                     wr_strb[1] && wr_data[8];

	/* Write channel & CSR state updates */
	always @(posedge clk) begin
		if (!rst_n) begin
			aw_hold_r            <= 1'b0;
			aw_addr_r            <= 12'd0;
			w_hold_r             <= 1'b0;
			w_data_r             <= 32'd0;
			w_strb_r             <= 4'd0;
			s_csr_bvalid         <= 1'b0;
			s_csr_bresp          <= 2'b00;
			msi_catch_en_o       <= 1'b1;
			inb_dma_force_en_o   <= 1'b1;
			mmio_err_slverr_o    <= 1'b0;
			ecam_en_o            <= 1'b1;
			msi_addr_lo_r        <= DEFAULT_MSI_ADDR[31:0];
			msi_addr_hi_r        <= DEFAULT_MSI_ADDR[63:32];
			msi_enable_r         <= 8'h00;
			msi_pending_r        <= 8'h00;
			intx_status_r        <= 4'h0;
			cpl_timeout_cycles_o <= DEFAULT_TIMEOUT;
			dma_base_lo_r        <= DEFAULT_DMA_BASE[31:0];
			dma_base_hi_r        <= DEFAULT_DMA_BASE[63:32];
			dma_limit_lo_r       <= DEFAULT_DMA_LIMIT[31:0];
			dma_limit_hi_r       <= DEFAULT_DMA_LIMIT[63:32];
			err_to_cnt_r         <= 16'd0;
			err_ur_cnt_r         <= 16'd0;
			err_ca_cnt_r         <= 16'd0;
			err_oob_cnt_r        <= 16'd0;
			err_status_r         <= 8'h00;
		end else begin
			/* AXI4-Lite B response handshake */
			if (s_csr_bvalid && s_csr_bready)
				s_csr_bvalid <= 1'b0;

			/* Latch AW / W when only one arrives before firing */
			if (!wr_can_fire) begin
				if (s_csr_awvalid && aw_ready_w) begin
					aw_hold_r <= 1'b1;
					aw_addr_r <= s_csr_awaddr;
				end
				if (s_csr_wvalid && w_ready_w) begin
					w_hold_r <= 1'b1;
					w_data_r <= s_csr_wdata;
					w_strb_r <= s_csr_wstrb;
				end
			end else begin
				aw_hold_r    <= 1'b0;
				w_hold_r     <= 1'b0;
				s_csr_bvalid <= 1'b1;
				s_csr_bresp  <= 2'b00;
			end

			/* INTx virtual wire update: clear on link down per PCIe spec; assert wins over deassert */
			if (!user_lnk_up_i)
				intx_status_r <= 4'h0;
			else
				intx_status_r <= (intx_status_r & ~intx_clr_i) | intx_set_i;

			/* Error counters (saturating 16-bit) */
			if (cnt_clr_pulse) begin
				err_to_cnt_r  <= 16'd0;
				err_ur_cnt_r  <= 16'd0;
				err_ca_cnt_r  <= 16'd0;
				err_oob_cnt_r <= 16'd0;
			end else begin
				if (err_to_cnt_r <= (16'hFFFF - {14'd0, to_inc}))
					err_to_cnt_r <= err_to_cnt_r + {14'd0, to_inc};
				else
					err_to_cnt_r <= 16'hFFFF;

				if (err_ur_cnt_r <= (16'hFFFF - {14'd0, ur_inc}))
					err_ur_cnt_r <= err_ur_cnt_r + {14'd0, ur_inc};
				else
					err_ur_cnt_r <= 16'hFFFF;

				if (err_ca_cnt_r <= (16'hFFFF - {14'd0, ca_inc}))
					err_ca_cnt_r <= err_ca_cnt_r + {14'd0, ca_inc};
				else
					err_ca_cnt_r <= 16'hFFFF;

				if (err_oob_cnt_r <= (16'hFFFF - {14'd0, oob_inc}))
					err_oob_cnt_r <= err_oob_cnt_r + {14'd0, oob_inc};
				else
					err_oob_cnt_r <= 16'hFFFF;
			end

			/* MSI Pending (W1C cleared first, HW set wins if simultaneous) */
			if (wr_can_fire && (wr_addr[11:2] == 10'h007) && wr_strb[0])
				msi_pending_r <= (msi_pending_r & ~wr_data[7:0]) | msi_set_i;
			else
				msi_pending_r <= msi_pending_r | msi_set_i;

			/* Sticky error status (W1C cleared first, HW set wins if simultaneous) */
			if (wr_can_fire && (wr_addr[11:2] == 10'h014) && wr_strb[0])
				err_status_r <= (err_status_r & ~wr_data[7:0]) | err_evt;
			else
				err_status_r <= err_status_r | err_evt;

			/* Register writes */
			if (wr_can_fire) begin
				case (wr_addr[11:2])
					10'h002: begin /* 0x008 RP_CTRL */
						if (wr_strb[0]) begin
							msi_catch_en_o     <= wr_data[0];
							inb_dma_force_en_o <= wr_data[1];
							mmio_err_slverr_o  <= wr_data[2];
							ecam_en_o          <= wr_data[3];
						end
					end
					10'h004: begin /* 0x010 RP_MSI_ADDR_LO */
						msi_addr_lo_r <= mask_wr32(msi_addr_lo_r, {wr_data[31:2], 2'b00}, wr_strb);
					end
					10'h005: begin /* 0x014 RP_MSI_ADDR_HI */
						msi_addr_hi_r <= mask_wr32(msi_addr_hi_r, wr_data, wr_strb);
					end
					10'h006: begin /* 0x018 RP_MSI_ENABLE */
						if (wr_strb[0])
							msi_enable_r <= wr_data[7:0];
					end
					10'h00A: begin /* 0x028 RP_CPL_TIMEOUT */
						if (wr_strb[0]) cpl_timeout_cycles_o[7:0]   <= wr_data[7:0];
						if (wr_strb[1]) cpl_timeout_cycles_o[15:8]  <= wr_data[15:8];
						if (wr_strb[2]) cpl_timeout_cycles_o[23:16] <= wr_data[23:16];
					end
					10'h00B: begin /* 0x02C RP_DMA_BASE_LO */
						dma_base_lo_r <= mask_wr32(dma_base_lo_r, wr_data, wr_strb);
					end
					10'h00C: begin /* 0x030 RP_DMA_BASE_HI */
						dma_base_hi_r <= mask_wr32(dma_base_hi_r, wr_data, wr_strb);
					end
					10'h00D: begin /* 0x034 RP_DMA_LIMIT_LO */
						dma_limit_lo_r <= mask_wr32(dma_limit_lo_r, wr_data, wr_strb);
					end
					10'h00E: begin /* 0x038 RP_DMA_LIMIT_HI */
						dma_limit_hi_r <= mask_wr32(dma_limit_hi_r, wr_data, wr_strb);
					end
					default: begin
						/* RO / W1C (handled above) / reserved */
					end
				endcase
			end
		end
	end

	/* Read channel */
	reg [31:0] rdata_mux;
	always @(*) begin
		case (s_csr_araddr[11:2])
			10'h000: rdata_mux = RP_ID_VAL;
			10'h001: rdata_mux = {
				9'd0,
				cfg_max_read_req_i,
				2'd0,
				cfg_max_payload_i,
				1'b0,
				cfg_negotiated_width_i,
				2'd0,
				cfg_current_speed_i,
				1'b0,
				cfg_ltssm_state_i,
				user_lnk_up_i
			};
			10'h002: rdata_mux = {
				28'd0,
				ecam_en_o,
				mmio_err_slverr_o,
				inb_dma_force_en_o,
				msi_catch_en_o
			};
			10'h003: rdata_mux = {8'd0, cfg_sub_bus_i, cfg_sec_bus_i, cfg_pri_bus_i};
			10'h004: rdata_mux = {msi_addr_lo_r[31:2], 2'b00};
			10'h005: rdata_mux = msi_addr_hi_r;
			10'h006: rdata_mux = {24'd0, msi_enable_r};
			10'h007: rdata_mux = {24'd0, msi_pending_r};
			10'h008: rdata_mux = {24'd0, irq_o};
			10'h009: rdata_mux = {28'd0, intx_status_r};
			10'h00A: rdata_mux = {8'd0, cpl_timeout_cycles_o};
			10'h00B: rdata_mux = dma_base_lo_r;
			10'h00C: rdata_mux = dma_base_hi_r;
			10'h00D: rdata_mux = dma_limit_lo_r;
			10'h00E: rdata_mux = dma_limit_hi_r;
			10'h010: rdata_mux = {16'd0, err_to_cnt_r};
			10'h011: rdata_mux = {16'd0, err_ur_cnt_r};
			10'h012: rdata_mux = {16'd0, err_ca_cnt_r};
			10'h013: rdata_mux = {16'd0, err_oob_cnt_r};
			10'h014: rdata_mux = {24'd0, err_status_r};
			default: rdata_mux = 32'd0;
		endcase
	end

	always @(posedge clk) begin
		if (!rst_n) begin
			s_csr_rvalid <= 1'b0;
			s_csr_rdata  <= 32'd0;
			s_csr_rresp  <= 2'b00;
		end else begin
			if (s_csr_rvalid && s_csr_rready)
				s_csr_rvalid <= 1'b0;

			if (s_csr_arvalid && ar_ready_w) begin
				s_csr_rvalid <= 1'b1;
				s_csr_rdata  <= rdata_mux;
				s_csr_rresp  <= 2'b00;
			end
		end
	end

	wire unused_ok = &{1'b0, s_csr_awprot, s_csr_arprot, s_csr_awaddr[1:0], s_csr_araddr[1:0],
	                   wr_addr[1:0]};

endmodule

`default_nettype wire
