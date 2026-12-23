/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_top: Board-top compatible GPU wrapper (Stage 4 FPGA RTL Signoff).
 *   - Matches the exact parameters and ports expected by boards/xcku5p/atg_xcku5p_top.v
 *   - Wraps atg_top_core (u_gpu_core) with:
 *     1. hw_axi_regs + Class E register bridge (AXI4 Slave s_* + JTAG j_* -> reg_req/reg_rdata & xr_*)
 *     2. hw_axi_master + hw_fifo (u_gpu_core axi_req/axi_rsp -> AXI4 Master m_*)
 *     3. hw_afifo (dc_px_* clk -> pclk tmds/px_*)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_top #(
	parameter integer GCLK_HZ          = 400000000,
	parameter integer S_ID_W           = 4,
	parameter integer S_LEN_W          = 8,
	parameter integer LINE_BYTES       = 64,
	parameter integer LINE_SHIFT       = 6,
	parameter integer DATA_W           = 512,
	parameter [31:0]  LOCAL_BASE       = 32'h80000000,
	parameter [31:0]  LOCAL_BYTES      = 32'h40000000,
	parameter [31:0]  WINDOW_BYTES     = 32'h04000000,
	parameter [31:0]  HOST_LIMIT       = 32'h80000000,
	parameter [15:0]  SUBSYSTEM_VENDOR = 16'h10EE,
	parameter [15:0]  SUBSYSTEM_DEVICE = 16'h0007,
	parameter integer HAS_CPU          = 1,
	parameter         CPU_IMEM_INIT    = "atg1-cp-kc705.imem.hex",
	parameter         CPU_DMEM_INIT    = "atg1-cp-kc705.dmem.hex",
	parameter         CPU_DMEM_INIT_B0 = "atg1-cp-kc705.dmem.b0.hex",
	parameter         CPU_DMEM_INIT_B1 = "atg1-cp-kc705.dmem.b1.hex",
	parameter         CPU_DMEM_INIT_B2 = "atg1-cp-kc705.dmem.b2.hex",
	parameter         CPU_DMEM_INIT_B3 = "atg1-cp-kc705.dmem.b3.hex",
	parameter integer CPU_IMEM_WORDS   = 32768,
	parameter integer CPU_DMEM_WORDS   = 16384,
	parameter integer NSU              = 1,
	parameter integer USE_NOC_FABRIC   = 0,
	parameter integer HAS_VF           = 1,
	parameter integer HAS_RX           = 1,
	parameter integer HAS_TU           = 1,
	parameter integer HAS_ROP          = 1,
	parameter integer HAS_BLT          = 0,
	parameter integer HAS_JTAG         = 1,
	parameter integer HAS_DISP         = 1,
	parameter integer DC_HAS_I2C       = 0,
	parameter integer DC_HAS_CURSOR    = 1,
	parameter integer DC_FIFO_LOG2     = 11,
	parameter integer DC_PX_FMT        = 0,
	parameter integer DC_FIXED_VGA     = 1,
	parameter [31:0]  DC_VGA_PCLK_KHZ  = 32'd25000,
	parameter integer ROP_STENCIL      = 1,
	parameter integer RX_ENABLE_CPOLY  = 0,
	parameter integer TU_NEAREST_ONLY  = 1,
	parameter integer TU_ONE_TAP       = 1,
	parameter integer SU_NPHYS         = 4,
	parameter integer SU_NWARPS        = 4,
	parameter integer SU_WARP_W        = 2,
	parameter integer SU_GRP_W         = 3,
	parameter integer SU_NREGS         = 32,
	parameter integer SU_SB_ENTRIES    = 4,
	parameter integer SU_SBE_W         = 2,
	parameter integer SU_PACKED        = 0,
	parameter integer SU_SUBGROUP      = 0,
	parameter integer SU_FRAG_RESERVE  = 1,
	parameter integer SU_LDS_BYTES     = 1024,
	parameter integer SU_VARY_WORDS    = 64,
	parameter integer HAS_PROT         = 0,
	parameter integer PROT_SLOTS       = 31,
	parameter integer PROT_GRANTS      = 64,
	parameter integer PROT_GIDX_W      = 6,
	parameter integer PROT_PLB         = 16,
	parameter integer PROT_PLB_W       = 4,
	parameter integer HAS_L2           = 0,
	parameter integer L2_WAYS          = 2,
	parameter integer L2_SET_W         = 8
) (
	input  wire                clk,
	input  wire                rst_n,
	output wire                irq,
	input  wire                mem_ready,
	output wire                win_en,
	/* AXI4 Slave (64-bit, 17-bit address) */
	input  wire [16:0]         s_awaddr,
	input  wire [S_ID_W-1:0]   s_awid,
	input  wire                s_awvalid,
	output wire                s_awready,
	input  wire [63:0]         s_wdata,
	input  wire [7:0]          s_wstrb,
	input  wire                s_wlast,
	input  wire                s_wvalid,
	output wire                s_wready,
	output wire [S_ID_W-1:0]   s_bid,
	output wire [1:0]          s_bresp,
	output wire                s_bvalid,
	input  wire                s_bready,
	input  wire [16:0]         s_araddr,
	input  wire [S_ID_W-1:0]   s_arid,
	input  wire [S_LEN_W-1:0]  s_arlen,
	input  wire                s_arvalid,
	output wire                s_arready,
	output wire [63:0]         s_rdata,
	output wire [S_ID_W-1:0]   s_rid,
	output wire [1:0]          s_rresp,
	output wire                s_rlast,
	output wire                s_rvalid,
	input  wire                s_rready,
	/* AXI4 Master (512-bit, 64-bit address, 1-bit ID) */
	output wire                m_awid,
	input  wire                m_bid,
	output wire                m_arid,
	input  wire                m_rid,
	output wire [63:0]         m_awaddr,
	output wire [7:0]          m_awlen,
	output wire [2:0]          m_awsize,
	output wire [1:0]          m_awburst,
	output wire [3:0]          m_awcache,
	output wire [2:0]          m_awprot,
	output wire                m_awvalid,
	input  wire                m_awready,
	output wire [DATA_W-1:0]   m_wdata,
	output wire [DATA_W/8-1:0] m_wstrb,
	output wire                m_wlast,
	output wire                m_wvalid,
	input  wire                m_wready,
	input  wire [1:0]          m_bresp,
	input  wire                m_bvalid,
	output wire                m_bready,
	output wire [63:0]         m_araddr,
	output wire [7:0]          m_arlen,
	output wire [2:0]          m_arsize,
	output wire [1:0]          m_arburst,
	output wire [3:0]          m_arcache,
	output wire [2:0]          m_arprot,
	output wire                m_arvalid,
	input  wire                m_arready,
	input  wire [DATA_W-1:0]   m_rdata,
	input  wire [1:0]          m_rresp,
	input  wire                m_rlast,
	input  wire                m_rvalid,
	output wire                m_rready,
	/* External Board Register Bus (addr >= 17'h1F000) */
	output wire                xr_wr,
	output wire [16:0]         xr_waddr,
	output wire [31:0]         xr_wdata,
	output wire [3:0]          xr_wstrb,
	output wire                xr_rd,
	output wire [16:0]         xr_raddr,
	input  wire [31:0]         xr_rdata,
	/* External AMB Port (tied off) */
	input  wire                x_req_valid,
	output wire                x_req_ready,
	input  wire                x_req_write,
	input  wire [25:0]         x_req_line,
	input  wire [63:0]         x_req_be,
	input  wire [511:0]        x_req_wdata,
	input  wire [7:0]          x_req_tag,
	output wire                x_rsp_valid,
	output wire                x_rsp_write,
	output wire [7:0]          x_rsp_tag,
	output wire [511:0]        x_rsp_rdata,
	output wire                x_rsp_error,
	input  wire                x_vsync,
	/* JTAG Register Bus */
	input  wire                j_wr,
	input  wire [16:0]         j_waddr,
	input  wire [31:0]         j_wdata,
	input  wire [3:0]          j_wstrb,
	input  wire                j_rd,
	input  wire [16:0]         j_raddr,
	output wire [31:0]         j_rdata,
	output wire                j_busy,
	/* Pixel Clock Domain & Display / I2C */
	input  wire                pclk,
	input  wire                prst_n,
	output wire                pclk_sel,
	output wire [29:0]         tmds,
	output wire [23:0]         px_rgb,
	output wire                px_de,
	output wire                px_hs,
	output wire                px_vs,
	output wire                scl_t,
	input  wire                scl_i,
	output wire                sda_t,
	input  wire                sda_i
);

	localparam integer PA_BITS          = 40;
	localparam integer OUTSTANDING_LOG2 = 4;

	/* ========================================================================
	 * 1. AXI4 Slave & JTAG -> Class E Register Bridge + External xr_*
	 * ======================================================================== */

	wire        axi_reg_wr;
	wire [16:0] axi_reg_waddr;
	wire [31:0] axi_reg_wdata;
	wire [3:0]  axi_reg_wstrb;
	wire        axi_reg_rd;
	wire [16:0] axi_reg_raddr;
	wire [31:0] axi_reg_rdata;

	wire        ar_is_ext = (s_araddr >= 17'h1F000);
	reg         ar_cache_valid;
	reg  [31:0] ar_cache_lo;
	reg  [31:0] ar_cache_hi;

	wire        axi_s_arvalid = s_arvalid && (ar_is_ext || ar_cache_valid);
	wire        axi_s_arready;
	assign s_arready = axi_s_arready && (ar_is_ext || ar_cache_valid);

	hw_axi_regs #(
		.ADDR_BITS (17),
		.ID_W      (S_ID_W),
		.LEN_W     (S_LEN_W)
	) u_axi_regs (
		.clk       (clk),
		.rst_n     (rst_n),
		.s_awaddr  (s_awaddr),
		.s_awid    (s_awid),
		.s_awvalid (s_awvalid),
		.s_awready (s_awready),
		.s_wdata   (s_wdata),
		.s_wstrb   (s_wstrb),
		.s_wlast   (s_wlast),
		.s_wvalid  (s_wvalid),
		.s_wready  (s_wready),
		.s_bid     (s_bid),
		.s_bresp   (s_bresp),
		.s_bvalid  (s_bvalid),
		.s_bready  (s_bready),
		.s_araddr  (s_araddr),
		.s_arid    (s_arid),
		.s_arlen   (s_arlen),
		.s_arvalid (axi_s_arvalid),
		.s_arready (axi_s_arready),
		.s_rdata   (s_rdata),
		.s_rid     (s_rid),
		.s_rresp   (s_rresp),
		.s_rlast   (s_rlast),
		.s_rvalid  (s_rvalid),
		.s_rready  (s_rready),
		.reg_wr    (axi_reg_wr),
		.reg_waddr (axi_reg_waddr),
		.reg_wdata (axi_reg_wdata),
		.reg_wstrb (axi_reg_wstrb),
		.reg_rd    (axi_reg_rd),
		.reg_raddr (axi_reg_raddr),
		.reg_rdata (axi_reg_rdata)
	);

	wire axi_wr_is_ext  = axi_reg_wr && (axi_reg_waddr >= 17'h1F000);
	wire axi_wr_is_core = axi_reg_wr && (axi_reg_waddr < 17'h1F000);
	wire axi_rd_is_ext  = axi_reg_rd && (axi_reg_raddr >= 17'h1F000);
	wire j_wr_is_ext    = j_wr && (j_waddr >= 17'h1F000);
	wire j_wr_is_core   = j_wr && (j_waddr < 17'h1F000);
	wire j_rd_is_ext    = j_rd && (j_raddr >= 17'h1F000);

	assign xr_wr    = axi_wr_is_ext || j_wr_is_ext;
	assign xr_waddr = axi_wr_is_ext ? axi_reg_waddr : j_waddr;
	assign xr_wdata = axi_wr_is_ext ? axi_reg_wdata : j_wdata;
	assign xr_wstrb = axi_wr_is_ext ? axi_reg_wstrb : j_wstrb;
	assign xr_rd    = axi_rd_is_ext || j_rd_is_ext;
	assign xr_raddr = axi_rd_is_ext ? axi_reg_raddr : j_raddr;

	reg        axi_reg_rdata_sel_xr;
	reg [31:0] axi_reg_rdata_q;
	reg        j_rd_xr_q;

	always @(posedge clk) begin
		if (!rst_n) begin
			axi_reg_rdata_sel_xr <= 1'b0;
			axi_reg_rdata_q      <= 32'd0;
			j_rd_xr_q            <= 1'b0;
		end else begin
			if (axi_reg_rd) begin
				axi_reg_rdata_sel_xr <= axi_rd_is_ext;
				axi_reg_rdata_q      <= axi_reg_raddr[2] ? ar_cache_hi : ar_cache_lo;
			end
			if (j_rd) begin
				j_rd_xr_q <= j_rd_is_ext;
			end
		end
	end

	assign axi_reg_rdata = axi_reg_rdata_sel_xr ? xr_rdata : axi_reg_rdata_q;
	assign j_rdata       = j_rd_xr_q ? xr_rdata : 32'd0;

	/* Write FIFO for u_gpu_core Class E reg_req */
	wire        wr_fifo_in_valid = axi_wr_is_core || j_wr_is_core;
	wire        wr_fifo_in_ready;
	wire [49:0] wr_fifo_in_data  = axi_wr_is_core ?
		{1'b1, axi_reg_waddr, axi_reg_wdata} :
		{1'b1, j_waddr, j_wdata};
	wire        wr_fifo_out_valid;
	wire        wr_fifo_out_ready;
	wire [49:0] wr_fifo_out_data;
	wire [3:0]  wr_fifo_count;

	hw_fifo #(
		.W          (50),
		.DEPTH_LOG2 (3),
		.SYNC_RST   (1)
	) u_reg_wr_fifo (
		.clk       (clk),
		.rst_n     (rst_n),
		.in_valid  (wr_fifo_in_valid),
		.in_ready  (wr_fifo_in_ready),
		.in_data   (wr_fifo_in_data),
		.out_valid (wr_fifo_out_valid),
		.out_ready (wr_fifo_out_ready),
		.out_data  (wr_fifo_out_data),
		.count     (wr_fifo_count)
	);

	/* Read prefetch FSM for u_gpu_core Class E reg_req / reg_rdata */
	localparam [2:0] RD_IDLE    = 3'd0;
	localparam [2:0] RD_REQ_LO  = 3'd1;
	localparam [2:0] RD_WAIT_LO = 3'd2;
	localparam [2:0] RD_REQ_HI  = 3'd3;
	localparam [2:0] RD_WAIT_HI = 3'd4;

	reg  [2:0]  rd_state;
	reg  [16:0] ar_fetch_addr;

	wire        core_reg_req_valid;
	wire        core_reg_req_ready;
	wire        core_reg_req_write;
	wire [16:0] core_reg_req_addr;
	wire [31:0] core_reg_req_wdata;
	wire        core_reg_rdata_valid;
	wire        core_reg_rdata_ready;
	wire [31:0] core_reg_rdata_data;

	always @(posedge clk) begin
		if (!rst_n) begin
			rd_state       <= RD_IDLE;
			ar_fetch_addr  <= 17'd0;
			ar_cache_valid <= 1'b0;
			ar_cache_lo    <= 32'd0;
			ar_cache_hi    <= 32'd0;
		end else begin
			if (s_rvalid && s_rready && s_rlast) begin
				ar_cache_valid <= 1'b0;
			end
			case (rd_state)
				RD_IDLE: begin
					if (s_arvalid && !ar_is_ext && !ar_cache_valid && !wr_fifo_out_valid) begin
						if (!s_araddr[2]) begin
							ar_fetch_addr <= {s_araddr[16:3], 3'b000};
							rd_state      <= RD_REQ_LO;
						end else begin
							ar_fetch_addr <= {s_araddr[16:3], 3'b100};
							rd_state      <= RD_REQ_HI;
						end
					end
				end
				RD_REQ_LO: begin
					if (core_reg_req_ready) begin
						rd_state <= RD_WAIT_LO;
					end
				end
				RD_WAIT_LO: begin
					if (core_reg_rdata_valid) begin
						ar_cache_lo   <= core_reg_rdata_data;
						ar_fetch_addr <= {ar_fetch_addr[16:3], 3'b100};
						rd_state      <= RD_REQ_HI;
					end
				end
				RD_REQ_HI: begin
					if (core_reg_req_ready) begin
						rd_state <= RD_WAIT_HI;
					end
				end
				RD_WAIT_HI: begin
					if (core_reg_rdata_valid) begin
						ar_cache_hi    <= core_reg_rdata_data;
						ar_cache_valid <= 1'b1;
						rd_state       <= RD_IDLE;
					end
				end
				default: begin
					rd_state <= RD_IDLE;
				end
			endcase
		end
	end

	wire rd_issuing_req = (rd_state == RD_REQ_LO) || (rd_state == RD_REQ_HI);
	wire wr_issuing_req = (rd_state == RD_IDLE) && wr_fifo_out_valid;

	assign core_reg_req_valid   = rd_issuing_req || wr_issuing_req;
	assign core_reg_req_write   = rd_issuing_req ? 1'b0 : 1'b1;
	assign core_reg_req_addr    = rd_issuing_req ? ar_fetch_addr : wr_fifo_out_data[48:32];
	assign core_reg_req_wdata   = rd_issuing_req ? 32'd0 : wr_fifo_out_data[31:0];
	assign wr_fifo_out_ready    = wr_issuing_req && core_reg_req_ready;
	assign core_reg_rdata_ready = 1'b1;

	assign j_busy = !wr_fifo_in_ready || wr_fifo_out_valid || (rd_state != RD_IDLE);

	/* ========================================================================
	 * 2. u_gpu_core (atg_top_core)
	 * ======================================================================== */

	wire         core_pkt_ready;
	wire         core_mem_ready_ready;
	wire         core_irq_valid;
	wire         core_irq_data;

	wire         axi_req_valid;
	wire         axi_req_ready;
	wire         axi_req_id;
	wire         axi_req_write;
	wire [63:0]  axi_req_addr;
	wire [63:0]  axi_req_wstrb;
	wire [511:0] axi_req_wdata;
	wire [3:0]   axi_req_client_id;
	wire [7:0]   axi_req_tag;
	wire         axi_req_nocache;

	wire         axi_rsp_valid;
	wire         axi_rsp_ready;
	wire         axi_rsp_id;
	wire         axi_rsp_write;
	wire [511:0] axi_rsp_rdata;
	wire         axi_rsp_error;
	wire [3:0]   axi_rsp_client_id;
	wire [7:0]   axi_rsp_tag;
	wire         axi_rsp_nocache;

	wire         core_dc_cfg_ready;
	wire         dc_px_valid;
	wire         dc_px_ready;
	wire [23:0]  dc_px_rgb;
	wire         dc_px_de;
	wire         dc_px_hs;
	wire         dc_px_vs;
	wire [29:0]  dc_px_tmds;

	wire         core_cpu_win_out_valid;
	wire         core_cpu_win_out_fw_running;
	wire         core_cpu_win_out_wdt_hold;
	wire         core_cpu_win_out_uop_valid;
	wire [31:0]  core_cpu_win_out_uop_data;
	wire         core_cpu_win_out_dma_error;

	atg_top_core #(
		.LINE_BYTES       (LINE_BYTES),
		.LINE_SHIFT       (LINE_SHIFT),
		.PA_BITS          (PA_BITS),
		.OUTSTANDING_LOG2 (3),
		.CPU_MEM_ADDR_W   (12)
	) u_gpu_core (
		.clk                    (clk),
		.rst_n                  (rst_n),
		.reg_req_valid          (core_reg_req_valid),
		.reg_req_ready          (core_reg_req_ready),
		.reg_req_write          (core_reg_req_write),
		.reg_req_addr           (core_reg_req_addr),
		.reg_req_wdata          (core_reg_req_wdata),
		.reg_rdata_valid        (core_reg_rdata_valid),
		.reg_rdata_ready        (core_reg_rdata_ready),
		.reg_rdata_data         (core_reg_rdata_data),
		.pkt_valid              (1'b0),
		.pkt_ready              (core_pkt_ready),
		.pkt_data               (32'd0),
		.mem_ready_valid        (1'b1),
		.mem_ready_ready        (core_mem_ready_ready),
		.mem_ready              (mem_ready),
		.irq_valid              (core_irq_valid),
		.irq_ready              (1'b1),
		.irq                    (core_irq_data),
		.axi_req_valid          (axi_req_valid),
		.axi_req_ready          (axi_req_ready),
		.axi_req_id             (axi_req_id),
		.axi_req_write          (axi_req_write),
		.axi_req_addr           (axi_req_addr),
		.axi_req_wstrb          (axi_req_wstrb),
		.axi_req_wdata          (axi_req_wdata),
		.axi_req_client_id      (axi_req_client_id),
		.axi_req_tag            (axi_req_tag),
		.axi_req_nocache        (axi_req_nocache),
		.axi_rsp_valid          (axi_rsp_valid),
		.axi_rsp_ready          (axi_rsp_ready),
		.axi_rsp_id             (axi_rsp_id),
		.axi_rsp_write          (axi_rsp_write),
		.axi_rsp_rdata          (axi_rsp_rdata),
		.axi_rsp_error          (axi_rsp_error),
		.axi_rsp_client_id      (axi_rsp_client_id),
		.axi_rsp_tag            (axi_rsp_tag),
		.axi_rsp_nocache        (axi_rsp_nocache),
		.dc_cfg_valid           (1'b0),
		.dc_cfg_ready           (core_dc_cfg_ready),
		.dc_cfg_enable          (1'b0),
		.dc_cfg_fb_base         ({PA_BITS{1'b0}}),
		.dc_cfg_pitch_bytes     (16'd0),
		.dc_px_valid            (dc_px_valid),
		.dc_px_ready            (dc_px_ready),
		.dc_px_rgb              (dc_px_rgb),
		.dc_px_de               (dc_px_de),
		.dc_px_hs               (dc_px_hs),
		.dc_px_vs               (dc_px_vs),
		.dc_px_tmds             (dc_px_tmds),
		.cpu_win_out_valid      (core_cpu_win_out_valid),
		.cpu_win_out_ready      (1'b1),
		.cpu_win_out_fw_running (core_cpu_win_out_fw_running),
		.cpu_win_out_wdt_hold   (core_cpu_win_out_wdt_hold),
		.cpu_win_out_uop_valid  (core_cpu_win_out_uop_valid),
		.cpu_win_out_uop_data   (core_cpu_win_out_uop_data),
		.cpu_win_out_dma_error  (core_cpu_win_out_dma_error),
		.cpu_mem_load_en        (1'b0),
		.cpu_mem_load_addr      (12'd0),
		.cpu_mem_load_wdata     (32'd0)
	);

	/* ========================================================================
	 * 3. AXI4 Master Bridge (hw_axi_master + hw_fifo)
	 * ======================================================================== */

	wire         mst_idle;
	wire         mst_rsp_valid;
	wire         mst_rsp_write;
	wire [12:0]  mst_rsp_user;
	wire [511:0] mst_rsp_rdata;
	wire         mst_rsp_error;

	wire         mst_req_id = (axi_req_addr >= 64'h0000_0000_8000_0000) ? 1'b0 : 1'b1;

	/* Register-slice (hw_skid) isolating atg_mc_core's 655b output skid CE from hw_axi_master */
	localparam integer AXI_REQ_SKID_W = 649;
	wire [AXI_REQ_SKID_W-1:0] skid_req_in_dat = {
		axi_req_write,
		axi_req_addr[63:LINE_SHIFT],
		axi_req_wstrb,
		axi_req_wdata,
		mst_req_id,
		axi_req_nocache,
		axi_req_client_id,
		axi_req_tag
	};
	wire                      skid_req_out_vld;
	wire                      skid_req_out_rdy;
	wire [AXI_REQ_SKID_W-1:0] skid_req_out_dat;

	hw_skid #(
		.W        (AXI_REQ_SKID_W),
		.RST_DATA (0)
	) u_axi_req_skid (
		.clk       (clk),
		.rst_n     (rst_n),
		.in_valid  (axi_req_valid),
		.in_ready  (axi_req_ready),
		.in_data   (skid_req_in_dat),
		.out_valid (skid_req_out_vld),
		.out_ready (skid_req_out_rdy),
		.out_data  (skid_req_out_dat)
	);

	hw_axi_master #(
		.ADDR_W           (64),
		.LINE_BYTES       (LINE_BYTES),
		.LINE_SHIFT       (LINE_SHIFT),
		.DATA_W           (DATA_W),
		.UW               (13),
		.OUTSTANDING_LOG2 (OUTSTANDING_LOG2),
		.NID              (2),
		.ID_W             (1),
		.KEY_W            (4)
	) u_axi_master (
		.clk       (clk),
		.rst_n     (rst_n),
		.halt      (1'b0),
		.idle      (mst_idle),
		.req_valid (skid_req_out_vld),
		.req_ready (skid_req_out_rdy),
		.req_write (skid_req_out_dat[648]),
		.req_line  (skid_req_out_dat[647:590]),
		.req_be    (skid_req_out_dat[589:526]),
		.req_wdata (skid_req_out_dat[525:14]),
		.req_user  (skid_req_out_dat[12:0]),
		.req_id    (skid_req_out_dat[13]),
		.req_key   (skid_req_out_dat[11:8]),
		.rsp_valid (mst_rsp_valid),
		.rsp_write (mst_rsp_write),
		.rsp_user  (mst_rsp_user),
		.rsp_rdata (mst_rsp_rdata),
		.rsp_error (mst_rsp_error),
		.m_awid    (m_awid),
		.m_awaddr  (m_awaddr),
		.m_awlen   (m_awlen),
		.m_awsize  (m_awsize),
		.m_awburst (m_awburst),
		.m_awcache (m_awcache),
		.m_awprot  (m_awprot),
		.m_awvalid (m_awvalid),
		.m_awready (m_awready),
		.m_wdata   (m_wdata),
		.m_wstrb   (m_wstrb),
		.m_wlast   (m_wlast),
		.m_wvalid  (m_wvalid),
		.m_wready  (m_wready),
		.m_bid     (m_bid),
		.m_bresp   (m_bresp),
		.m_bvalid  (m_bvalid),
		.m_bready  (m_bready),
		.m_arid    (m_arid),
		.m_araddr  (m_araddr),
		.m_arlen   (m_arlen),
		.m_arsize  (m_arsize),
		.m_arburst (m_arburst),
		.m_arcache (m_arcache),
		.m_arprot  (m_arprot),
		.m_arvalid (m_arvalid),
		.m_arready (m_arready),
		.m_rid     (m_rid),
		.m_rdata   (m_rdata),
		.m_rresp   (m_rresp),
		.m_rlast   (m_rlast),
		.m_rvalid  (m_rvalid),
		.m_rready  (m_rready)
	);

	wire         rsp_fifo_in_ready;
	wire [527:0] rsp_fifo_out_data;
	wire [4:0]   rsp_fifo_count;

	hw_fifo #(
		.W          (528),
		.DEPTH_LOG2 (4),
		.SYNC_RST   (1)
	) u_axi_rsp_fifo (
		.clk       (clk),
		.rst_n     (rst_n),
		.in_valid  (mst_rsp_valid),
		.in_ready  (rsp_fifo_in_ready),
		.in_data   ({mst_rsp_write, mst_rsp_rdata, mst_rsp_error, mst_rsp_user, 1'b0}),
		.out_valid (axi_rsp_valid),
		.out_ready (axi_rsp_ready),
		.out_data  (rsp_fifo_out_data),
		.count     (rsp_fifo_count)
	);

	assign axi_rsp_write     = rsp_fifo_out_data[527];
	assign axi_rsp_rdata     = rsp_fifo_out_data[526:15];
	assign axi_rsp_error     = rsp_fifo_out_data[14];
	assign axi_rsp_nocache   = rsp_fifo_out_data[13];
	assign axi_rsp_client_id = rsp_fifo_out_data[12:9];
	assign axi_rsp_tag       = rsp_fifo_out_data[8:1];
	assign axi_rsp_id        = rsp_fifo_out_data[0];

	/* ========================================================================
	 * 4. Display Pixel Clock Domain Crossing (hw_afifo)
	 * ======================================================================== */

	wire        px_afifo_w_ready;
	wire        px_afifo_r_valid;
	wire [56:0] px_afifo_r_data;

	assign dc_px_ready = px_afifo_w_ready;

	hw_afifo #(
		.W          (57),
		.DEPTH_LOG2 (4)
	) u_px_afifo (
		.w_clk   (clk),
		.w_rst_n (rst_n),
		.w_valid (dc_px_valid),
		.w_ready (px_afifo_w_ready),
		.w_data  ({dc_px_tmds, dc_px_rgb, dc_px_de, dc_px_hs, dc_px_vs}),
		.r_clk   (pclk),
		.r_rst_n (prst_n),
		.r_valid (px_afifo_r_valid),
		.r_ready (1'b1),
		.r_data  (px_afifo_r_data)
	);

	assign {tmds, px_rgb, px_de, px_hs, px_vs} = px_afifo_r_valid ? px_afifo_r_data : 57'd0;

	/* ========================================================================
	 * 5. Miscellaneous Top-Level Outputs & Tie-Offs
	 * ======================================================================== */

	assign win_en      = mem_ready;
	assign irq         = core_irq_valid ? core_irq_data : 1'b0;
	assign pclk_sel    = 1'b0;
	assign scl_t       = 1'b1;
	assign sda_t       = 1'b1;
	assign x_req_ready = 1'b0;
	assign x_rsp_valid = 1'b0;
	assign x_rsp_write = 1'b0;
	assign x_rsp_tag   = 8'd0;
	assign x_rsp_rdata = 512'd0;
	assign x_rsp_error = 1'b0;

	wire unused_ok = &{
		1'b0,
		axi_reg_wstrb,
		axi_req_id,
		wr_fifo_count,
		rsp_fifo_in_ready,
		rsp_fifo_count,
		mst_idle,
		core_pkt_ready,
		core_mem_ready_ready,
		core_dc_cfg_ready,
		core_cpu_win_out_valid,
		core_cpu_win_out_fw_running,
		core_cpu_win_out_wdt_hold,
		core_cpu_win_out_uop_valid,
		core_cpu_win_out_uop_data,
		core_cpu_win_out_dma_error,
		x_req_valid,
		x_req_write,
		x_req_line,
		x_req_be,
		x_req_wdata,
		x_req_tag,
		x_vsync,
		scl_i,
		sda_i
	};

endmodule

`default_nettype wire
