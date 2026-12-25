/*
 * Moonphaser SoC — Lightweight PCIe Gen3 x4 Root Port
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_pcie_rp_inb_dma: Inbound Completer Request Engine (m_axis_cq -> AXI4 Master
 *                     128-bit + s_axis_cc + MSI / INTx Catcher).
 *
 * Handling of Incoming PG213 128-bit DWORD-Aligned CQ Packets:
 *   1. PCIe Messages (req_type 4'b1100/1101/1110):
 *      - Msg Code 0x20..0x23 -> Assert INTA..D (intx_set_o)
 *      - Msg Code 0x24..0x27 -> Deassert INTA..D (intx_clr_o)
 *   2. MSI Doorbell MWr (req_type == 4'b0001 && msi_catch_en && addr[63:2] == msi_addr[63:2]):
 *      - Latches MSI vector (payload_dw0[2:0] -> msi_set_o[7:0]); NO DDR write.
 *   3. Inbound DMA MWr (addr..end within [dma_base..dma_limit] && 36b && dma_allow):
 *      - Issues 128-bit AXI4 INCR burst write via an 8-DW circular lane-aligning
 *        queue handling arbitrary 4-byte alignment and first_be/last_be masking.
 *      - Waits for AXI B response (checking bresp) before accepting the next CQ
 *        packet to guarantee strict Posted-Write-before-MSI ordering in DDR4 UMA.
 *   4. Inbound DMA MRd (addr..end within [dma_base..dma_limit] && 36b && dma_allow):
 *      - Splits reads on natural 128-byte boundaries (simultaneously satisfying
 *        both 64 B and 128 B RCB rules, 128 B MPS, and 4 KiB AXI boundaries) with
 *        exact PCIe Base Spec byte_count and lower_addr fields.
 *      - Buffers each full <= 128 B (<= 8 AXI beats) chunk before transmitting on
 *        s_axis_cc so s_axis_cc_tvalid NEVER deasserts mid-packet (PG213 rule).
 *      - On AXI RRESP error, emits a clean 1-beat Completer Abort (CA) Cpl.
 *   5. Out-of-range or unsupported Non-Posted requests (IORd/IOWr/Atomics/MRdLk/Cfg):
 *      - Emits 1-beat Completer Completion (Cpl) with status = UR (3'b001) on s_axis_cc.
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_pcie_rp_inb_dma #(
	parameter integer DMA_ID_W = 4
) (
	input  wire                clk,
	input  wire                rst_n,

	/* PCIe Core m_axis_cq (128-bit DWORD-aligned) */
	input  wire [127:0]        m_axis_cq_tdata,
	input  wire [3:0]          m_axis_cq_tkeep,
	input  wire [87:0]         m_axis_cq_tuser,
	input  wire                m_axis_cq_tlast,
	input  wire                m_axis_cq_tvalid,
	output wire                m_axis_cq_tready,
	output wire [1:0]          pcie_cq_np_req_o,

	/* PCIe Core s_axis_cc (128-bit DWORD-aligned) */
	output reg  [127:0]        s_axis_cc_tdata,
	output reg  [3:0]          s_axis_cc_tkeep,
	output reg  [32:0]         s_axis_cc_tuser,
	output reg                 s_axis_cc_tlast,
	output reg                 s_axis_cc_tvalid,
	input  wire                s_axis_cc_tready,

	/* AXI4 Master 128-bit (to DDR4 UMA interconnect) */
	output wire [DMA_ID_W-1:0] m_axi_awid,
	output reg  [35:0]         m_axi_awaddr,
	output reg  [7:0]          m_axi_awlen,
	output wire [2:0]          m_axi_awsize,
	output wire [1:0]          m_axi_awburst,
	output wire [3:0]          m_axi_awcache,
	output wire [2:0]          m_axi_awprot,
	output reg                 m_axi_awvalid,
	input  wire                m_axi_awready,

	output reg  [127:0]        m_axi_wdata,
	output reg  [15:0]         m_axi_wstrb,
	output reg                 m_axi_wlast,
	output reg                 m_axi_wvalid,
	input  wire                m_axi_wready,

	input  wire [DMA_ID_W-1:0] m_axi_bid,
	input  wire [1:0]          m_axi_bresp,
	input  wire                m_axi_bvalid,
	output wire                m_axi_bready,

	output wire [DMA_ID_W-1:0] m_axi_arid,
	output reg  [35:0]         m_axi_araddr,
	output reg  [7:0]          m_axi_arlen,
	output wire [2:0]          m_axi_arsize,
	output wire [1:0]          m_axi_arburst,
	output wire [3:0]          m_axi_arcache,
	output wire [2:0]          m_axi_arprot,
	output reg                 m_axi_arvalid,
	input  wire                m_axi_arready,

	input  wire [DMA_ID_W-1:0] m_axi_rid,
	input  wire [127:0]        m_axi_rdata,
	input  wire [1:0]          m_axi_rresp,
	input  wire                m_axi_rlast,
	input  wire                m_axi_rvalid,
	output wire                m_axi_rready,

	/* Control & config from CSR / ECAM */
	input  wire [7:0]          cfg_pri_bus_i,
	input  wire                cfg_bme_i,
	input  wire                inb_dma_force_en_i,
	input  wire                msi_catch_en_i,
	input  wire [63:0]         msi_addr_i,
	input  wire [63:0]         dma_base_i,
	input  wire [63:0]         dma_limit_i,

	/* Event pulses to CSR */
	output reg  [7:0]          msi_set_o,
	output reg  [3:0]          intx_set_o,
	output reg  [3:0]          intx_clr_o,
	output reg                 err_inb_wr_oob_o,
	output reg                 err_inb_rd_oob_o
);

	/* Constant AXI4 Master attributes */
	assign m_axi_awid       = {DMA_ID_W{1'b0}};
	assign m_axi_awsize     = 3'b100; /* 16 bytes */
	assign m_axi_awburst    = 2'b01;  /* INCR */
	assign m_axi_awcache    = 4'b0011;
	assign m_axi_awprot     = 3'b000;
	assign m_axi_arid       = {DMA_ID_W{1'b0}};
	assign m_axi_arsize     = 3'b100; /* 16 bytes */
	assign m_axi_arburst    = 2'b01;  /* INCR */
	assign m_axi_arcache    = 4'b0011;
	assign m_axi_arprot     = 3'b000;
	assign pcie_cq_np_req_o = 2'b01;  /* Continuously request Non-Posted CQ credits */

	wire [15:0] rp_cpl_id_w = {cfg_pri_bus_i, 5'd0, 3'd0};
	wire        dma_allow_w = cfg_bme_i || inb_dma_force_en_i;

	localparam [3:0] ST_IDLE       = 4'd0;
	localparam [3:0] ST_DEC0       = 4'd1;
	localparam [3:0] ST_DEC1       = 4'd2;
	localparam [3:0] ST_MSI_DATA   = 4'd3;
	localparam [3:0] ST_DRAIN_CQ   = 4'd4;
	localparam [3:0] ST_WR_AW      = 4'd5;
	localparam [3:0] ST_WR_RUN     = 4'd6;
	localparam [3:0] ST_WR_B       = 4'd7;
	localparam [3:0] ST_RD_CHUNK   = 4'd8;
	localparam [3:0] ST_RD_COLLECT = 4'd9;
	localparam [3:0] ST_RD_SEND    = 4'd10;
	localparam [3:0] ST_CC_UR      = 4'd11;
	localparam [3:0] ST_CC_WAIT    = 4'd12;

	reg [3:0]  state_r;

	/* Latched CQ Descriptor (Beat 0) */
	reg [63:0] cq_addr_r;
	reg [1:0]  cq_at_r;
	reg [10:0] cq_dw_cnt_r;
	reg [3:0]  cq_req_type_r;
	reg [15:0] cq_req_id_r;
	reg [7:0]  cq_tag_r;
	reg [7:0]  cq_msg_code_r;
	reg [2:0]  cq_tc_r;
	reg [2:0]  cq_attr_r;
	reg [3:0]  cq_first_be_r;
	reg [3:0]  cq_last_be_r;
	reg        cq_hdr_tlast_r;
	reg        cq_pkt_done_r;
	reg        drain_then_ur_r;

	/* Stage 0 -> Stage 1 decode pipeline registers (250 MHz 64-bit timing split) */
	reg [63:0] cq_end_addr_r;
	reg        is_msi_hit_r;
	reg        is_msg_r;
	reg        is_mwr_r;
	reg        is_mrd_r;
	reg        is_np_other_r;
	reg [1:0]  first_byte_off_r;
	reg [1:0]  lead_sub_r;
	reg [12:0] total_bytes_rem_r;

	/* Active DMA working registers */
	reg [63:0] cur_addr_r;
	reg [10:0] total_dw_rem_r;    /* Total DWs remaining across entire TLP */
	reg [10:0] wr_dw_idx_r;       /* DW index processed so far in MWr (0..1023) */
	reg [8:0]  axi_beats_rem_r;   /* AXI W beats remaining (1..256) */

	/* Read chunk & store-and-forward CC registers (guarantees zero-bubble CC) */
	reg        rd_first_chunk_r;
	reg [5:0]  rd_chunk_dw_r;     /* DWs in current CplD chunk (1..32) */
	reg [5:0]  rd_cc_dw_rem_r;    /* DWs still to transmit on s_axis_cc */
	reg [1:0]  rd_start_lane_r;
	reg        rd_cc_hdr_sent_r;
	reg [6:0]  rd_cc_lower_addr_r;
	reg [12:0] rd_cc_byte_cnt_r;
	reg        rd_axi_err_r;
	reg [2:0]  rd_buf_wr_idx_r;
	reg [3:0]  rd_axi_beats_rem_r;
	reg [2:0]  rd_send_beat_idx_r;
	reg [1:0]  rd_send_lane_r;

	/* 8 x 128-bit store-and-forward buffer for one <= 128 B RCB-aligned CplD chunk */
	reg [127:0] rd_buf [0:7];

	/* 8-DW circular lane-aligning queue for MWr (data + 4-bit byte strobe) */
	reg [31:0] q_data [0:7];
	reg [3:0]  q_strb [0:7];
	reg [2:0]  q_rd_ptr;
	reg [2:0]  q_wr_ptr;
	reg [3:0]  q_cnt;

	wire [2:0] rp0 = q_rd_ptr;
	wire [2:0] rp1 = q_rd_ptr + 3'd1;
	wire [2:0] rp2 = q_rd_ptr + 3'd2;
	wire [2:0] rp3 = q_rd_ptr + 3'd3;

	wire [2:0] wp0 = q_wr_ptr;
	wire [2:0] wp1 = q_wr_ptr + 3'd1;
	wire [2:0] wp2 = q_wr_ptr + 3'd2;
	wire [2:0] wp3 = q_wr_ptr + 3'd3;

	/* Handshake signals */
	assign m_axis_cq_tready = (state_r == ST_IDLE) ||
	                          (state_r == ST_MSI_DATA) ||
	                          (state_r == ST_DRAIN_CQ) ||
	                          ((state_r == ST_WR_RUN) && !cq_pkt_done_r && (q_cnt <= 4'd4));
	assign m_axi_bready     = (state_r == ST_WR_B);
	assign m_axi_rready     = (state_r == ST_RD_COLLECT);

	/* First-byte offset & byte count combinational helpers (evaluated in ST_DEC0) */
	reg [1:0]  dec_first_off;
	reg [1:0]  dec_trail_sub;
	reg [12:0] dec_byte_cnt;

	always @(*) begin
		if (cq_first_be_r[0])      dec_first_off = 2'd0;
		else if (cq_first_be_r[1]) dec_first_off = 2'd1;
		else if (cq_first_be_r[2]) dec_first_off = 2'd2;
		else if (cq_first_be_r[3]) dec_first_off = 2'd3;
		else                       dec_first_off = 2'd0;

		if (cq_last_be_r[3])      dec_trail_sub = 2'd0;
		else if (cq_last_be_r[2]) dec_trail_sub = 2'd1;
		else if (cq_last_be_r[1]) dec_trail_sub = 2'd2;
		else                      dec_trail_sub = 2'd3;

		if (cq_dw_cnt_r == 11'd0) begin
			dec_byte_cnt = 13'd1;
		end else if (cq_dw_cnt_r == 11'd1) begin
			casez (cq_first_be_r)
				4'b1??1:          dec_byte_cnt = 13'd4;
				4'b01?1, 4'b1?10: dec_byte_cnt = 13'd3;
				4'b0011, 4'b0110,
				4'b1100:          dec_byte_cnt = 13'd2;
				default:          dec_byte_cnt = 13'd1;
			endcase
		end else begin
			dec_byte_cnt = {cq_dw_cnt_r, 2'b00} - {11'd0, dec_first_off} - {11'd0, dec_trail_sub};
		end
	end

	/* Stage 1 range check (evaluated in ST_DEC1 from registered cq_end_addr_r; 36-bit safe) */
	wire in_dma_range_w = dma_allow_w && (cq_dw_cnt_r != 11'd0) &&
	                      (cq_addr_r >= dma_base_i) &&
	                      (cq_end_addr_r <= dma_limit_i) &&
	                      (cq_end_addr_r >= cq_addr_r) &&
	                      (cq_addr_r[63:36] == 28'd0) &&
	                      (cq_end_addr_r[63:36] == 28'd0);

	/* Burst beat count for MWr: ((start_lane + dw_cnt + 3) >> 2), guaranteed 1..256 */
	wire [11:0] wr_padded_dw  = {10'd0, cq_addr_r[3:2]} + {1'b0, cq_dw_cnt_r} + 12'd3;
	wire [8:0]  wr_num_beats  = wr_padded_dw[10:2];

	/* Read chunk sizing: stop at next 128 B boundary (multiple of both 64 B & 128 B RCB) */
	wire [5:0]  dw_to_rcb_w   = 6'd32 - {1'b0, cur_addr_r[6:2]}; /* 1..32 DWs */
	wire [5:0]  next_chunk_dw = (total_dw_rem_r > {5'd0, dw_to_rcb_w}) ?
	                            dw_to_rcb_w : total_dw_rem_r[5:0];
	/* Because next_chunk_dw <= 32 - cur_addr[6:2], lane + next_chunk_dw <= 32 (1..8 beats) */
	wire [5:0]  rd_padded_dw  = {4'd0, cur_addr_r[3:2]} + next_chunk_dw + 6'd3;
	wire [3:0]  rd_num_beats  = rd_padded_dw[5:2];               /* 1..8 AXI beats */
	wire [7:0]  rd_arlen_w    = {4'd0, rd_num_beats} - 8'd1;     /* 0..7 */

	/* Write-run push & pop helpers */
	wire       wr_cq_fire = (state_r == ST_WR_RUN) && m_axis_cq_tvalid && m_axis_cq_tready;
	wire [2:0] wr_push_n  = wr_cq_fire ?
	                        ((total_dw_rem_r >= 11'd4) ? 3'd4 : total_dw_rem_r[2:0]) :
	                        3'd0;

	/* Compute per-lane byte enables for incoming CQ payload DWs */
	function [3:0] calc_wr_be;
		input [10:0] idx;
		input [10:0] total_dw;
		input [3:0]  fbe;
		input [3:0]  lbe;
		begin
			if (idx == 11'd0)
				calc_wr_be = fbe;
			else if (idx == (total_dw - 11'd1))
				calc_wr_be = lbe;
			else
				calc_wr_be = 4'b1111;
		end
	endfunction

	wire [3:0] wr_be0 = calc_wr_be(wr_dw_idx_r,         cq_dw_cnt_r, cq_first_be_r, cq_last_be_r);
	wire [3:0] wr_be1 = calc_wr_be(wr_dw_idx_r + 11'd1, cq_dw_cnt_r, cq_first_be_r, cq_last_be_r);
	wire [3:0] wr_be2 = calc_wr_be(wr_dw_idx_r + 11'd2, cq_dw_cnt_r, cq_first_be_r, cq_last_be_r);
	wire [3:0] wr_be3 = calc_wr_be(wr_dw_idx_r + 11'd3, cq_dw_cnt_r, cq_first_be_r, cq_last_be_r);

	wire       axi_w_accept = !m_axi_wvalid || m_axi_wready;
	wire       wr_can_pop   = (state_r == ST_WR_RUN) && axi_w_accept && (axi_beats_rem_r != 9'd0) &&
	                          ((q_cnt >= 4'd4) || (cq_pkt_done_r && (q_cnt != 4'd0)));
	wire [3:0] wr_pop_n     = wr_can_pop ? ((q_cnt >= 4'd4) ? 4'd4 : q_cnt) : 4'd0;

	/* Store-and-forward CC read-out alignment (zero-bubble streaming from rd_buf[0:7]) */
	wire        cc_accept = !s_axis_cc_tvalid || s_axis_cc_tready;

	wire [127:0] rd_buf0 = rd_buf[0];
	reg  [31:0]  rd_dw0_sel;
	always @(*) begin
		case (rd_start_lane_r)
			2'd0:    rd_dw0_sel = rd_buf0[31:0];
			2'd1:    rd_dw0_sel = rd_buf0[63:32];
			2'd2:    rd_dw0_sel = rd_buf0[95:64];
			default: rd_dw0_sel = rd_buf0[127:96];
		endcase
	end

	wire [2:0]   rd_next_beat_idx = rd_send_beat_idx_r + 3'd1;
	wire [127:0] rd_lo_beat       = rd_buf[rd_send_beat_idx_r];
	wire [95:0]  rd_hi_beat       = (rd_send_beat_idx_r == 3'd7) ? 96'd0 : rd_buf[rd_next_beat_idx][95:0];
	reg  [127:0] rd_pay_aligned;
	always @(*) begin
		case (rd_send_lane_r)
			2'd0:    rd_pay_aligned = rd_lo_beat;
			2'd1:    rd_pay_aligned = {rd_hi_beat[31:0],  rd_lo_beat[127:32]};
			2'd2:    rd_pay_aligned = {rd_hi_beat[63:0],  rd_lo_beat[127:64]};
			default: rd_pay_aligned = {rd_hi_beat[95:0],  rd_lo_beat[127:96]};
		endcase
	end

	wire [127:0] rd_pay_masked = {
		(rd_cc_dw_rem_r >= 6'd4) ? rd_pay_aligned[127:96] : 32'd0,
		(rd_cc_dw_rem_r >= 6'd3) ? rd_pay_aligned[95:64]  : 32'd0,
		(rd_cc_dw_rem_r >= 6'd2) ? rd_pay_aligned[63:32]  : 32'd0,
		rd_pay_aligned[31:0]
	};

	/* PG213 96-bit Completer Completion Descriptors */
	wire [95:0] cc_desc_ok_w = {
		1'b0,                   /* [95]     Force ECRC */
		cq_attr_r,              /* [94:92]  Attr */
		cq_tc_r,                /* [91:89]  TC */
		1'b1,                   /* [88]     Completer ID Enable */
		rp_cpl_id_w,            /* [87:72]  Completer ID */
		cq_tag_r,               /* [71:64]  Tag */
		cq_req_id_r,            /* [63:48]  Requester ID */
		1'b0,                   /* [47]     Reserved */
		1'b0,                   /* [46]     Poisoned */
		3'b000,                 /* [45:43]  Completion Status = SC */
		{5'd0, rd_chunk_dw_r},  /* [42:32]  Dword Count */
		2'b00,                  /* [31:30]  Reserved */
		1'b0,                   /* [29]     Locked Read Completion */
		rd_cc_byte_cnt_r,       /* [28:16]  Byte Count */
		6'd0,                   /* [15:10]  Reserved */
		cq_at_r,                /* [9:8]    AT */
		1'b0,                   /* [7]      Reserved */
		rd_cc_lower_addr_r      /* [6:0]    Lower Address */
	};

	wire [95:0] cc_desc_ca_w = {
		1'b0,                   /* [95]     Force ECRC */
		cq_attr_r,              /* [94:92]  Attr */
		cq_tc_r,                /* [91:89]  TC */
		1'b1,                   /* [88]     Completer ID Enable */
		rp_cpl_id_w,            /* [87:72]  Completer ID */
		cq_tag_r,               /* [71:64]  Tag */
		cq_req_id_r,            /* [63:48]  Requester ID */
		1'b0,                   /* [47]     Reserved */
		1'b0,                   /* [46]     Poisoned */
		3'b100,                 /* [45:43]  Completion Status = CA */
		11'd0,                  /* [42:32]  Dword Count = 0 */
		2'b00,                  /* [31:30]  Reserved */
		1'b0,                   /* [29]     Locked Read Completion */
		rd_cc_byte_cnt_r,       /* [28:16]  Byte Count */
		6'd0,                   /* [15:10]  Reserved */
		2'b00,                  /* [9:8]    AT = 0 */
		1'b0,                   /* [7]      Reserved */
		rd_cc_lower_addr_r      /* [6:0]    Lower Address */
	};

	wire [95:0] cc_desc_ur_w = {
		1'b0,                         /* [95]     Force ECRC */
		cq_attr_r,                    /* [94:92]  Attr */
		cq_tc_r,                      /* [91:89]  TC */
		1'b1,                         /* [88]     Completer ID Enable */
		rp_cpl_id_w,                  /* [87:72]  Completer ID */
		cq_tag_r,                     /* [71:64]  Tag */
		cq_req_id_r,                  /* [63:48]  Requester ID */
		1'b0,                         /* [47]     Reserved */
		1'b0,                         /* [46]     Poisoned */
		3'b001,                       /* [45:43]  Completion Status = UR */
		11'd0,                        /* [42:32]  Dword Count = 0 */
		2'b00,                        /* [31:30]  Reserved */
		(cq_req_type_r == 4'b0111),   /* [29]     Locked Read Completion */
		13'd0,                        /* [28:16]  Byte Count = 0 */
		6'd0,                         /* [15:10]  Reserved */
		2'b00,                        /* [9:8]    AT = 0 */
		1'b0,                         /* [7]      Reserved */
		7'd0                          /* [6:0]    Lower Address = 0 */
	};

	function [3:0] cc_dw_tkeep;
		input [5:0] rem_dw;
		begin
			if (rem_dw >= 6'd4)      cc_dw_tkeep = 4'b1111;
			else if (rem_dw == 6'd3) cc_dw_tkeep = 4'b0111;
			else if (rem_dw == 6'd2) cc_dw_tkeep = 4'b0011;
			else                     cc_dw_tkeep = 4'b0001;
		end
	endfunction

	/* Bytes delivered by current read chunk (for remaining byte_count tracking) */
	wire [12:0] chunk_bytes_delivered = rd_first_chunk_r ?
	                                    ({5'd0, rd_chunk_dw_r, 2'b00} - {11'd0, lead_sub_r}) :
	                                    {5'd0, rd_chunk_dw_r, 2'b00};

	always @(posedge clk) begin
		if (!rst_n) begin
			state_r            <= ST_IDLE;
			cq_addr_r          <= 64'd0;
			cq_at_r            <= 2'd0;
			cq_dw_cnt_r        <= 11'd0;
			cq_req_type_r      <= 4'd0;
			cq_req_id_r        <= 16'd0;
			cq_tag_r           <= 8'd0;
			cq_msg_code_r      <= 8'd0;
			cq_tc_r            <= 3'd0;
			cq_attr_r          <= 3'd0;
			cq_first_be_r      <= 4'd0;
			cq_last_be_r       <= 4'd0;
			cq_hdr_tlast_r     <= 1'b0;
			cq_pkt_done_r      <= 1'b0;
			drain_then_ur_r    <= 1'b0;

			cq_end_addr_r      <= 64'd0;
			is_msi_hit_r       <= 1'b0;
			is_msg_r           <= 1'b0;
			is_mwr_r           <= 1'b0;
			is_mrd_r           <= 1'b0;
			is_np_other_r      <= 1'b0;
			first_byte_off_r   <= 2'd0;
			lead_sub_r         <= 2'd0;
			total_bytes_rem_r  <= 13'd0;

			cur_addr_r         <= 64'd0;
			total_dw_rem_r     <= 11'd0;
			wr_dw_idx_r        <= 11'd0;
			axi_beats_rem_r    <= 9'd0;

			rd_first_chunk_r   <= 1'b0;
			rd_chunk_dw_r      <= 6'd0;
			rd_cc_dw_rem_r     <= 6'd0;
			rd_start_lane_r    <= 2'd0;
			rd_cc_hdr_sent_r   <= 1'b0;
			rd_cc_lower_addr_r <= 7'd0;
			rd_cc_byte_cnt_r   <= 13'd0;
			rd_axi_err_r       <= 1'b0;
			rd_buf_wr_idx_r    <= 3'd0;
			rd_axi_beats_rem_r <= 4'd0;
			rd_send_beat_idx_r <= 3'd0;
			rd_send_lane_r     <= 2'd0;

			q_rd_ptr           <= 3'd0;
			q_wr_ptr           <= 3'd0;
			q_cnt              <= 4'd0;

			m_axi_awaddr       <= 36'd0;
			m_axi_awlen        <= 8'd0;
			m_axi_awvalid      <= 1'b0;
			m_axi_wdata        <= 128'd0;
			m_axi_wstrb        <= 16'd0;
			m_axi_wlast        <= 1'b0;
			m_axi_wvalid       <= 1'b0;
			m_axi_araddr       <= 36'd0;
			m_axi_arlen        <= 8'd0;
			m_axi_arvalid      <= 1'b0;

			s_axis_cc_tdata    <= 128'd0;
			s_axis_cc_tkeep    <= 4'd0;
			s_axis_cc_tuser    <= 33'd0;
			s_axis_cc_tlast    <= 1'b0;
			s_axis_cc_tvalid   <= 1'b0;

			msi_set_o          <= 8'd0;
			intx_set_o         <= 4'd0;
			intx_clr_o         <= 4'd0;
			err_inb_wr_oob_o   <= 1'b0;
			err_inb_rd_oob_o   <= 1'b0;
		end else begin
			msi_set_o        <= 8'd0;
			intx_set_o       <= 4'd0;
			intx_clr_o       <= 4'd0;
			err_inb_wr_oob_o <= 1'b0;
			err_inb_rd_oob_o <= 1'b0;

			if (m_axi_awvalid && m_axi_awready)
				m_axi_awvalid <= 1'b0;
			if (m_axi_wvalid && m_axi_wready)
				m_axi_wvalid <= 1'b0;
			if (m_axi_arvalid && m_axi_arready)
				m_axi_arvalid <= 1'b0;
			if (s_axis_cc_tvalid && s_axis_cc_tready)
				s_axis_cc_tvalid <= 1'b0;

			case (state_r)
				ST_IDLE: begin
					if (m_axis_cq_tvalid) begin
						cq_at_r        <= m_axis_cq_tdata[1:0];
						cq_addr_r      <= {m_axis_cq_tdata[63:2], 2'b00};
						cq_dw_cnt_r    <= m_axis_cq_tdata[74:64];
						cq_req_type_r  <= m_axis_cq_tdata[78:75];
						cq_req_id_r    <= m_axis_cq_tdata[95:80];
						cq_tag_r       <= m_axis_cq_tdata[103:96];
						cq_msg_code_r  <= m_axis_cq_tdata[111:104];
						cq_tc_r        <= m_axis_cq_tdata[123:121];
						cq_attr_r      <= m_axis_cq_tdata[126:124];
						cq_first_be_r  <= m_axis_cq_tuser[3:0];
						cq_last_be_r   <= m_axis_cq_tuser[7:4];
						cq_hdr_tlast_r <= m_axis_cq_tlast;
						cq_pkt_done_r  <= m_axis_cq_tlast;
						state_r        <= ST_DEC0;
					end
				end

				/* Stage 0 decode: compute end address, MSI match, byte count */
				ST_DEC0: begin
					cq_end_addr_r     <= cq_addr_r + {51'd0, cq_dw_cnt_r, 2'b00} - 64'd1;
					is_msg_r          <= (cq_req_type_r == 4'b1100) ||
					                     (cq_req_type_r == 4'b1101) ||
					                     (cq_req_type_r == 4'b1110);
					is_mwr_r          <= (cq_req_type_r == 4'b0001);
					is_mrd_r          <= (cq_req_type_r == 4'b0000);
					/* All unsupported Non-Posted requests must return UR Completion */
					is_np_other_r     <= (cq_req_type_r == 4'b0010) || /* IORd */
					                     (cq_req_type_r == 4'b0011) || /* IOWr */
					                     (cq_req_type_r == 4'b0100) || /* FetchAdd AtomicOp */
					                     (cq_req_type_r == 4'b0101) || /* Swap AtomicOp */
					                     (cq_req_type_r == 4'b0110) || /* CAS AtomicOp */
					                     (cq_req_type_r == 4'b0111) || /* MRdLk */
					                     (cq_req_type_r == 4'b1000) || /* CfgRd0 */
					                     (cq_req_type_r == 4'b1001) || /* CfgRd1 */
					                     (cq_req_type_r == 4'b1010) || /* CfgWr0 */
					                     (cq_req_type_r == 4'b1011);   /* CfgWr1 */
					is_msi_hit_r      <= msi_catch_en_i &&
					                     (cq_req_type_r == 4'b0001) &&
					                     (cq_addr_r[63:2] == msi_addr_i[63:2]);
					first_byte_off_r  <= dec_first_off;
					lead_sub_r        <= dec_first_off;
					total_bytes_rem_r <= dec_byte_cnt;
					state_r           <= ST_DEC1;
				end

				/* Stage 1 decode: range check & dispatch */
				ST_DEC1: begin
					if (is_msg_r) begin
						/* Decode legacy INTx virtual wire messages */
						case (cq_msg_code_r)
							8'h20: intx_set_o <= 4'b0001; /* Assert_INTA */
							8'h21: intx_set_o <= 4'b0010; /* Assert_INTB */
							8'h22: intx_set_o <= 4'b0100; /* Assert_INTC */
							8'h23: intx_set_o <= 4'b1000; /* Assert_INTD */
							8'h24: intx_clr_o <= 4'b0001; /* Deassert_INTA */
							8'h25: intx_clr_o <= 4'b0010; /* Deassert_INTB */
							8'h26: intx_clr_o <= 4'b0100; /* Deassert_INTC */
							8'h27: intx_clr_o <= 4'b1000; /* Deassert_INTD */
							default: begin end
						endcase
						drain_then_ur_r <= 1'b0;
						state_r         <= cq_hdr_tlast_r ? ST_IDLE : ST_DRAIN_CQ;
					end else if (is_msi_hit_r) begin
						if (cq_hdr_tlast_r) begin
							state_r <= ST_IDLE;
						end else begin
							state_r <= ST_MSI_DATA;
						end
					end else if (is_mwr_r) begin
						if (in_dma_range_w && !cq_hdr_tlast_r) begin
							/* Pre-seed circular queue with start_lane zero-strobe DWs */
							q_rd_ptr        <= 3'd0;
							q_wr_ptr        <= {1'b0, cq_addr_r[3:2]};
							q_cnt           <= {2'b00, cq_addr_r[3:2]};
							q_data[0]       <= 32'd0; q_strb[0] <= 4'd0;
							q_data[1]       <= 32'd0; q_strb[1] <= 4'd0;
							q_data[2]       <= 32'd0; q_strb[2] <= 4'd0;
							total_dw_rem_r  <= cq_dw_cnt_r;
							wr_dw_idx_r     <= 11'd0;
							axi_beats_rem_r <= wr_num_beats;
							m_axi_awaddr    <= {cq_addr_r[35:4], 4'b0000};
							m_axi_awlen     <= wr_num_beats[7:0] - 8'd1;
							m_axi_awvalid   <= 1'b1;
							state_r         <= ST_WR_AW;
						end else begin
							err_inb_wr_oob_o <= 1'b1;
							drain_then_ur_r  <= 1'b0;
							state_r          <= cq_hdr_tlast_r ? ST_IDLE : ST_DRAIN_CQ;
						end
					end else if (is_mrd_r) begin
						if (in_dma_range_w) begin
							cur_addr_r       <= cq_addr_r;
							total_dw_rem_r   <= cq_dw_cnt_r;
							rd_first_chunk_r <= 1'b1;
							state_r          <= ST_RD_CHUNK;
						end else begin
							err_inb_rd_oob_o <= 1'b1;
							drain_then_ur_r  <= 1'b1;
							state_r          <= cq_hdr_tlast_r ? ST_CC_UR : ST_DRAIN_CQ;
						end
					end else if (is_np_other_r) begin
						err_inb_rd_oob_o <= 1'b1;
						drain_then_ur_r  <= 1'b1;
						state_r          <= cq_hdr_tlast_r ? ST_CC_UR : ST_DRAIN_CQ;
					end else begin
						err_inb_wr_oob_o <= 1'b1;
						drain_then_ur_r  <= 1'b0;
						state_r          <= cq_hdr_tlast_r ? ST_IDLE : ST_DRAIN_CQ;
					end
				end

				/* Capture MSI vector from first payload DW (tdata[2:0] -> 8 vectors) */
				ST_MSI_DATA: begin
					if (m_axis_cq_tvalid) begin
						msi_set_o       <= (8'h01 << m_axis_cq_tdata[2:0]);
						drain_then_ur_r <= 1'b0;
						state_r         <= m_axis_cq_tlast ? ST_IDLE : ST_DRAIN_CQ;
					end
				end

				ST_DRAIN_CQ: begin
					if (m_axis_cq_tvalid && m_axis_cq_tlast)
						state_r <= drain_then_ur_r ? ST_CC_UR : ST_IDLE;
				end

				/* Issue AXI4 AW and move into data streaming */
				ST_WR_AW: begin
					if (!m_axi_awvalid || m_axi_awready)
						state_r <= ST_WR_RUN;
				end

				ST_WR_RUN: begin
					/* Push CQ payload beats into circular queue */
					if (wr_cq_fire) begin
						if (wr_push_n >= 3'd1) begin q_data[wp0] <= m_axis_cq_tdata[31:0];   q_strb[wp0] <= wr_be0; end
						if (wr_push_n >= 3'd2) begin q_data[wp1] <= m_axis_cq_tdata[63:32];  q_strb[wp1] <= wr_be1; end
						if (wr_push_n >= 3'd3) begin q_data[wp2] <= m_axis_cq_tdata[95:64];  q_strb[wp2] <= wr_be2; end
						if (wr_push_n >= 3'd4) begin q_data[wp3] <= m_axis_cq_tdata[127:96]; q_strb[wp3] <= wr_be3; end
						total_dw_rem_r <= total_dw_rem_r - {8'd0, wr_push_n};
						wr_dw_idx_r    <= wr_dw_idx_r + {8'd0, wr_push_n};
						if (m_axis_cq_tlast)
							cq_pkt_done_r <= 1'b1;
					end

					/* Pop 128-bit beats onto AXI4 W channel */
					if (wr_can_pop) begin
						m_axi_wvalid    <= 1'b1;
						m_axi_wdata     <= {
							(q_cnt >= 4'd4) ? q_data[rp3] : 32'd0,
							(q_cnt >= 4'd3) ? q_data[rp2] : 32'd0,
							(q_cnt >= 4'd2) ? q_data[rp1] : 32'd0,
							q_data[rp0]
						};
						m_axi_wstrb     <= {
							(q_cnt >= 4'd4) ? q_strb[rp3] : 4'd0,
							(q_cnt >= 4'd3) ? q_strb[rp2] : 4'd0,
							(q_cnt >= 4'd2) ? q_strb[rp1] : 4'd0,
							q_strb[rp0]
						};
						m_axi_wlast     <= (axi_beats_rem_r == 9'd1);
						axi_beats_rem_r <= axi_beats_rem_r - 9'd1;
					end

					q_wr_ptr <= q_wr_ptr + wr_push_n;
					q_rd_ptr <= q_rd_ptr + wr_pop_n[2:0];
					q_cnt    <= q_cnt + {1'b0, wr_push_n} - wr_pop_n;

					if (wr_can_pop && (axi_beats_rem_r == 9'd1))
						state_r <= ST_WR_B;
				end

				/* Wait for AXI4 B response (enforces DMA-before-MSI global visibility) */
				ST_WR_B: begin
					if (m_axi_bvalid && (!m_axi_wvalid || m_axi_wready)) begin
						if (m_axi_bresp != 2'b00)
							err_inb_wr_oob_o <= 1'b1;
						state_r <= ST_IDLE;
					end
				end

				/* Launch next RCB-aligned (<= 128 B) AXI4 AR & collect into rd_buf */
				ST_RD_CHUNK: begin
					rd_chunk_dw_r      <= next_chunk_dw;
					rd_cc_dw_rem_r     <= next_chunk_dw;
					rd_start_lane_r    <= cur_addr_r[3:2];
					rd_cc_hdr_sent_r   <= 1'b0;
					rd_cc_lower_addr_r <= rd_first_chunk_r ?
					                      {cur_addr_r[6:2], first_byte_off_r} :
					                      cur_addr_r[6:0];
					rd_cc_byte_cnt_r   <= total_bytes_rem_r;
					rd_axi_err_r       <= 1'b0;
					rd_buf_wr_idx_r    <= 3'd0;
					rd_axi_beats_rem_r <= rd_num_beats;

					m_axi_araddr       <= {cur_addr_r[35:4], 4'b0000};
					m_axi_arlen        <= rd_arlen_w;
					m_axi_arvalid      <= 1'b1;
					state_r            <= ST_RD_COLLECT;
				end

				/* Collect all AXI R beats for this chunk before asserting s_axis_cc_tvalid */
				ST_RD_COLLECT: begin
					if (m_axi_rvalid) begin
						rd_buf[rd_buf_wr_idx_r] <= m_axi_rdata;
						rd_buf_wr_idx_r         <= rd_buf_wr_idx_r + 3'd1;
						rd_axi_beats_rem_r      <= rd_axi_beats_rem_r - 4'd1;
						if (m_axi_rresp != 2'b00)
							rd_axi_err_r <= 1'b1;
						if (rd_axi_beats_rem_r == 4'd1)
							state_r <= ST_RD_SEND;
					end
				end

				/* Transmit entire buffered CplD continuously (s_axis_cc_tvalid never drops mid-pkt) */
				ST_RD_SEND: begin
					if (cc_accept) begin
						if (!rd_cc_hdr_sent_r) begin
							if (rd_axi_err_r) begin
								s_axis_cc_tvalid <= 1'b1;
								s_axis_cc_tdata  <= {32'd0, cc_desc_ca_w};
								s_axis_cc_tkeep  <= 4'b0111;
								s_axis_cc_tuser  <= 33'd0;
								s_axis_cc_tlast  <= 1'b1;
								state_r          <= ST_CC_WAIT;
							end else begin
								s_axis_cc_tvalid   <= 1'b1;
								s_axis_cc_tdata    <= {rd_dw0_sel, cc_desc_ok_w};
								s_axis_cc_tkeep    <= 4'b1111;
								s_axis_cc_tuser    <= 33'd0;
								s_axis_cc_tlast    <= (rd_chunk_dw_r == 6'd1);
								rd_cc_hdr_sent_r   <= 1'b1;
								rd_cc_dw_rem_r     <= rd_chunk_dw_r - 6'd1;
								rd_send_beat_idx_r <= (rd_start_lane_r == 2'd3) ? 3'd1 : 3'd0;
								rd_send_lane_r     <= rd_start_lane_r + 2'd1;
								if (rd_chunk_dw_r == 6'd1) begin
									if (total_dw_rem_r > 11'd1) begin
										total_dw_rem_r    <= total_dw_rem_r - 11'd1;
										total_bytes_rem_r <= (total_bytes_rem_r > chunk_bytes_delivered) ?
										                     (total_bytes_rem_r - chunk_bytes_delivered) : 13'd0;
										cur_addr_r        <= cur_addr_r + 64'd4;
										rd_first_chunk_r  <= 1'b0;
										state_r           <= ST_RD_CHUNK;
									end else begin
										state_r <= ST_CC_WAIT;
									end
								end
							end
						end else begin
							s_axis_cc_tvalid   <= 1'b1;
							s_axis_cc_tdata    <= rd_pay_masked;
							s_axis_cc_tkeep    <= cc_dw_tkeep(rd_cc_dw_rem_r);
							s_axis_cc_tuser    <= 33'd0;
							s_axis_cc_tlast    <= (rd_cc_dw_rem_r <= 6'd4);
							rd_send_beat_idx_r <= rd_send_beat_idx_r + 3'd1;
							rd_cc_dw_rem_r     <= (rd_cc_dw_rem_r > 6'd4) ? (rd_cc_dw_rem_r - 6'd4) : 6'd0;
							if (rd_cc_dw_rem_r <= 6'd4) begin
								if (total_dw_rem_r > {5'd0, rd_chunk_dw_r}) begin
									total_dw_rem_r    <= total_dw_rem_r - {5'd0, rd_chunk_dw_r};
									total_bytes_rem_r <= (total_bytes_rem_r > chunk_bytes_delivered) ?
									                     (total_bytes_rem_r - chunk_bytes_delivered) : 13'd0;
									cur_addr_r        <= cur_addr_r + {56'd0, rd_chunk_dw_r, 2'b00};
									rd_first_chunk_r  <= 1'b0;
									state_r           <= ST_RD_CHUNK;
								end else begin
									state_r <= ST_CC_WAIT;
								end
							end
						end
					end
				end

				/* Emit 1-beat UR Completer Completion (Cpl, 0 DW payload) */
				ST_CC_UR: begin
					if (cc_accept) begin
						s_axis_cc_tvalid <= 1'b1;
						s_axis_cc_tdata  <= {32'd0, cc_desc_ur_w};
						s_axis_cc_tkeep  <= 4'b0111;
						s_axis_cc_tuser  <= 33'd0;
						s_axis_cc_tlast  <= 1'b1;
						state_r          <= ST_CC_WAIT;
					end
				end

				ST_CC_WAIT: begin
					if (!s_axis_cc_tvalid || s_axis_cc_tready)
						state_r <= ST_IDLE;
				end

				default: state_r <= ST_IDLE;
			endcase
		end
	end

	wire unused_ok = &{1'b0, m_axis_cq_tkeep, m_axis_cq_tuser[87:8],
	                   m_axis_cq_tdata[127], m_axis_cq_tdata[120:112], m_axis_cq_tdata[79],
	                   m_axi_bid, m_axi_rid, m_axi_rlast,
	                   msi_addr_i[1:0], wr_padded_dw[11], wr_padded_dw[1:0],
	                   rd_padded_dw[1:0], wr_num_beats[8],
	                   cur_addr_r[63:36]};

endmodule

`default_nettype wire
