/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_eth_dma: Store-and-Forward Ring Descriptor DMA Engine for RTL8211EG GMII MAC.
 *   - 64-bit AXI4 Master (36-bit physical address -> DDR4 UMA 0x8000_0000..0xBFFF_FFFF)
 *   - 16-byte Ring Descriptors (2 x 64-bit words, 16-byte aligned ring base):
 *       Word 0 (+0x00): buf_addr[63:0] (8-byte aligned physical address; low 3 bits masked)
 *       Word 1 (+0x08): [15:0]=len (RX: buffer capacity in bytes, 0 = 2048B default;
 *                                   written back with received length),
 *                       [30]=INTR (1 = assert TX_DONE/RX_DONE IRQ on completion),
 *                       [31]=OWN (1 = MAC owned; cleared by MAC on completion),
 *                       [47:32]=status:
 *         TX status: [32]=DONE, [33]=ERR (invalid length: 0 or >1536)
 *         RX status: [32]=OK, [33]=CRC_ERR, [34]=RX_ER, [35]=TRUNC
 *   - Double-buffered (2 x 2048-byte ping-pong) BRAM RX packet buffer draining
 *     36-bit (4 bytes/cycle = 400 MB/s @ 100 MHz) RX CDC stream concurrently with DMA
 *   - Internal 2048-byte BRAM TX packet buffer (eliminates GMII TX underrun)
 *   - AXI4-compliant 4 KiB burst boundary clipping & graceful in-flight burst
 *     completion on sw_reset_i (never leaves an orphaned AW/W or AR burst on the crossbar)
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_eth_dma #(
	parameter A_W = 36
) (
	input  wire            clk,
	input  wire            rst_n,

	/* Control & Ring Configuration */
	input  wire            sw_reset_i,
	input  wire            tx_en_i,
	input  wire            rx_en_i,
	input  wire            rx_drop_bad_crc_i,
	input  wire            rx_strip_fcs_i,
	input  wire            promisc_i,
	input  wire [47:0]     mac_addr_i,

	input  wire [A_W-1:0]  tx_ring_base_i,
	input  wire [8:0]      tx_ring_len_i,
	input  wire [7:0]      tx_ring_tail_i,
	output reg  [7:0]      tx_ring_head_o,

	input  wire [A_W-1:0]  rx_ring_base_i,
	input  wire [8:0]      rx_ring_len_i,
	input  wire [7:0]      rx_ring_tail_i,
	output reg  [7:0]      rx_ring_head_o,

	/* Status & Statistics */
	output wire            tx_busy_o,
	output wire            rx_busy_o,
	output wire            tx_halt_o,
	output reg             irq_tx_done_o,
	output reg             irq_rx_done_o,
	output reg             irq_rx_crc_err_o,
	output reg             irq_dma_err_o,
	output reg  [31:0]     tx_pkt_cnt_o,
	output reg  [31:0]     rx_pkt_cnt_o,
	output reg  [31:0]     rx_crc_err_cnt_o,
	output reg  [31:0]     rx_drop_cnt_o,

	/* Stream to TX MAC CDC FIFO: {tag[1:0], byte[7:0]}
	 *   2'b01=SOF, 2'b00=DATA, 2'b10=EOF */
	output reg             tx_strm_valid_o,
	input  wire            tx_strm_ready_i,
	output reg  [9:0]      tx_strm_data_o,

	/* Stream from RX MAC CDC FIFO (36-bit, 4 bytes/entry):
	 *   [35:34]=tag:
	 *     2'b01 = SOF     ([31:0] = first 4 wire bytes, little-endian)
	 *     2'b00 = DATA    ([31:0] = next 4 wire bytes, little-endian)
	 *     2'b10 = EOF_OK  ([33:32]=rem 0..3, [24]=oversize_trunc, [23:0]=tail bytes)
	 *     2'b11 = EOF_ERR ([33:32]=err: 0=CRC, 1=RX_ER, 2=OVF, 3=RUNT;
	 *                      [31:30]=rem 0..3, [24]=oversize_trunc, [23:0]=tail bytes) */
	input  wire            rx_strm_valid_i,
	output wire            rx_strm_ready_o,
	input  wire [35:0]     rx_strm_data_i,

	/* 64-bit AXI4 Master Interface */
	output wire [3:0]      m_axi_awid,
	output reg  [A_W-1:0]  m_axi_awaddr,
	output reg  [7:0]      m_axi_awlen,
	output wire [2:0]      m_axi_awsize,
	output wire [1:0]      m_axi_awburst,
	output wire [3:0]      m_axi_awcache,
	output wire [2:0]      m_axi_awprot,
	output reg             m_axi_awvalid,
	input  wire            m_axi_awready,

	output wire [63:0]     m_axi_wdata,
	output reg  [7:0]      m_axi_wstrb,
	output reg             m_axi_wlast,
	output reg             m_axi_wvalid,
	input  wire            m_axi_wready,

	input  wire [3:0]      m_axi_bid,
	input  wire [1:0]      m_axi_bresp,
	input  wire            m_axi_bvalid,
	output wire            m_axi_bready,

	output wire [3:0]      m_axi_arid,
	output reg  [A_W-1:0]  m_axi_araddr,
	output reg  [7:0]      m_axi_arlen,
	output wire [2:0]      m_axi_arsize,
	output wire [1:0]      m_axi_arburst,
	output wire [3:0]      m_axi_arcache,
	output wire [2:0]      m_axi_arprot,
	output reg             m_axi_arvalid,
	input  wire            m_axi_arready,

	input  wire [3:0]      m_axi_rid,
	input  wire [63:0]     m_axi_rdata,
	input  wire [1:0]      m_axi_rresp,
	input  wire            m_axi_rlast,
	input  wire            m_axi_rvalid,
	output wire            m_axi_rready
);
	/* Static AXI4 attributes */
	assign m_axi_awid    = 4'd0;
	assign m_axi_awsize  = 3'b011; /* 8 bytes */
	assign m_axi_awburst = 2'b01;  /* INCR */
	assign m_axi_awcache = 4'b0011;
	assign m_axi_awprot  = 3'b000;
	assign m_axi_bready  = 1'b1;

	assign m_axi_arid    = 4'd0;
	assign m_axi_arsize  = 3'b011; /* 8 bytes */
	assign m_axi_arburst = 2'b01;  /* INCR */
	assign m_axi_arcache = 4'b0011;
	assign m_axi_arprot  = 3'b000;
	assign m_axi_rready  = 1'b1;

	/* Effective ring length mask helper */
	wire [8:0] tx_len_eff = (tx_ring_len_i == 9'd0) ? 9'd16 : tx_ring_len_i;
	wire [8:0] rx_len_eff = (rx_ring_len_i == 9'd0) ? 9'd16 : rx_ring_len_i;

	function [7:0] next_idx;
		input [7:0] idx;
		input [8:0] rlen;
		begin
			if ({1'b0, idx} + 9'd1 >= rlen)
				next_idx = 8'd0;
			else
				next_idx = idx + 8'd1;
		end
	endfunction

	/* -------------------------------------------------------------------- */
	/* Packet Buffers (Simple Dual-Port Synchronous BRAMs):                 */
	/*   tx_buf: 2048B (256 x 64-bit)                                       */
	/*   rx_buf: 2 x 2048B ping-pong slots (512 x 64-bit = 1 RAMB36E2)      */
	/* -------------------------------------------------------------------- */
	(* ram_style = "block" *) reg [63:0] tx_buf [0:255];
	(* ram_style = "block" *) reg [63:0] rx_buf [0:511];

	/* -------------------------------------------------------------------- */
	/* RX Stream Collector (36-bit RX CDC FIFO -> 2-slot ping-pong rx_buf)  */
	/* -------------------------------------------------------------------- */
	reg [1:0]  rx_slot_ready_q;
	reg        rx_wr_slot_q;
	reg        rx_rd_slot_q;
	reg [11:0] rx_slot_len_q   [0:1];
	reg        rx_slot_bad_q   [0:1];
	reg        rx_slot_rxer_q  [0:1];
	reg        rx_slot_trunc_q [0:1];

	reg        rx_in_frame_q;
	reg [31:0] rx_lo_word_q;
	reg [11:0] rx_byte_cnt_q;
	reg [47:0] rx_dst_mac_q;
	reg        rx_dma_consume;
	reg        rx_col_drop_q;

	/* Allow draining CDC FIFO into write slot whenever it is free */
	assign rx_strm_ready_o = !rx_slot_ready_q[rx_wr_slot_q] && !sw_reset_i;

	wire [1:0]  rx_tag   = rx_strm_data_i[35:34];
	wire [1:0]  rx_meta  = rx_strm_data_i[33:32];
	wire [31:0] rx_w32   = rx_strm_data_i[31:0];
	wire        rx_fire  = rx_strm_valid_i && rx_strm_ready_o;

	/* Network/wire byte order comparison: mac_addr_i[47:40] = first wire byte */
	wire rx_mac_match = promisc_i ||
	                    (rx_dst_mac_q == 48'hFFFF_FFFF_FFFF) ||
	                    (rx_dst_mac_q == mac_addr_i);

	/* Residual tail calculations on EOF */
	wire [1:0]  eof_rem_ok  = rx_meta;
	wire [1:0]  eof_rem_err = rx_strm_data_i[31:30];
	wire        eof_ov_tr   = rx_strm_data_i[24];
	wire [23:0] eof_tail    = rx_strm_data_i[23:0];
	wire [11:0] eof_tot_ok  = rx_byte_cnt_q + {10'd0, eof_rem_ok};
	wire [11:0] eof_tot_err = rx_byte_cnt_q + {10'd0, eof_rem_err};

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rx_slot_ready_q    <= 2'b00;
			rx_wr_slot_q       <= 1'b0;
			rx_rd_slot_q       <= 1'b0;
			rx_slot_len_q[0]   <= 12'd0;
			rx_slot_len_q[1]   <= 12'd0;
			rx_slot_bad_q[0]   <= 1'b0;
			rx_slot_bad_q[1]   <= 1'b0;
			rx_slot_rxer_q[0]  <= 1'b0;
			rx_slot_rxer_q[1]  <= 1'b0;
			rx_slot_trunc_q[0] <= 1'b0;
			rx_slot_trunc_q[1] <= 1'b0;
			rx_in_frame_q      <= 1'b0;
			rx_lo_word_q       <= 32'd0;
			rx_byte_cnt_q      <= 12'd0;
			rx_dst_mac_q       <= 48'd0;
			rx_crc_err_cnt_o   <= 32'd0;
			irq_rx_crc_err_o   <= 1'b0;
			rx_col_drop_q      <= 1'b0;
		end else if (sw_reset_i) begin
			rx_slot_ready_q    <= 2'b00;
			rx_wr_slot_q       <= 1'b0;
			rx_rd_slot_q       <= 1'b0;
			rx_in_frame_q      <= 1'b0;
			rx_byte_cnt_q      <= 12'd0;
			irq_rx_crc_err_o   <= 1'b0;
			rx_col_drop_q      <= 1'b0;
		end else begin
			irq_rx_crc_err_o <= 1'b0;
			rx_col_drop_q    <= 1'b0;

			if (rx_dma_consume) begin
				rx_slot_ready_q[rx_rd_slot_q] <= 1'b0;
				rx_rd_slot_q                  <= ~rx_rd_slot_q;
			end

			if (rx_fire) begin
				case (rx_tag)
					2'b01: begin /* SOF: first 4 wire bytes */
						if (rx_in_frame_q && rx_en_i)
							rx_col_drop_q <= 1'b1; /* Previous frame lacked EOF */
						rx_in_frame_q         <= 1'b1;
						rx_lo_word_q          <= rx_w32;
						rx_byte_cnt_q         <= 12'd4;
						rx_dst_mac_q[47:40]   <= rx_w32[7:0];
						rx_dst_mac_q[39:32]   <= rx_w32[15:8];
						rx_dst_mac_q[31:24]   <= rx_w32[23:16];
						rx_dst_mac_q[23:16]   <= rx_w32[31:24];
					end

					2'b00: begin /* DATA: next 4 wire bytes */
						if (rx_in_frame_q && (rx_byte_cnt_q < 12'd2048)) begin
							if (rx_byte_cnt_q == 12'd4) begin
								rx_dst_mac_q[15:8] <= rx_w32[7:0];
								rx_dst_mac_q[7:0]  <= rx_w32[15:8];
							end
							if (!rx_byte_cnt_q[2]) begin
								rx_lo_word_q <= rx_w32;
							end
							rx_byte_cnt_q <= rx_byte_cnt_q + 12'd4;
						end
					end

					2'b10: begin /* EOF_OK */
						if (rx_in_frame_q) begin
							rx_in_frame_q <= 1'b0;
							if (rx_en_i && rx_mac_match && (eof_tot_ok >= 12'd14)) begin
								rx_slot_ready_q[rx_wr_slot_q] <= 1'b1;
								rx_slot_bad_q[rx_wr_slot_q]   <= 1'b0;
								rx_slot_rxer_q[rx_wr_slot_q]  <= 1'b0;
								rx_slot_trunc_q[rx_wr_slot_q] <= eof_ov_tr;
								if (eof_ov_tr)
									rx_slot_len_q[rx_wr_slot_q] <= 12'd2048;
								else
									rx_slot_len_q[rx_wr_slot_q] <= (rx_strip_fcs_i && (eof_tot_ok >= 12'd4))
										? (eof_tot_ok - 12'd4)
										: eof_tot_ok;
								rx_wr_slot_q <= ~rx_wr_slot_q;
							end
						end
					end

					2'b11: begin /* EOF_ERR: rx_meta = 0:CRC, 1:RX_ER, 2:OVF, 3:RUNT */
						rx_in_frame_q <= 1'b0;
						if (rx_en_i) begin
							if ((rx_meta == 2'b00) || (rx_meta == 2'b01)) begin
								rx_crc_err_cnt_o <= rx_crc_err_cnt_o + 32'd1;
								irq_rx_crc_err_o <= 1'b1;
								if (!rx_drop_bad_crc_i && rx_in_frame_q) begin
									rx_slot_ready_q[rx_wr_slot_q] <= 1'b1;
									rx_slot_bad_q[rx_wr_slot_q]   <= 1'b1;
									rx_slot_rxer_q[rx_wr_slot_q]  <= (rx_meta == 2'b01);
									rx_slot_trunc_q[rx_wr_slot_q] <= eof_ov_tr;
									rx_slot_len_q[rx_wr_slot_q]   <= eof_ov_tr ? 12'd2048 : eof_tot_err;
									rx_wr_slot_q                  <= ~rx_wr_slot_q;
								end
							end else begin
								/* Overflow (2'b10) or Runt <64B (2'b11): drop cleanly */
								rx_col_drop_q <= 1'b1;
							end
						end
					end
				endcase
			end
		end
	end

	/* -------------------------------------------------------------------- */
	/* TX Stream Sender (tx_buf -> TX CDC FIFO)                             */
	/* -------------------------------------------------------------------- */
	reg        tx_send_start;
	reg [11:0] tx_send_len_q;
	reg        tx_send_active_q;
	reg [11:0] tx_send_pos_q;
	reg        tx_send_eof_q;
	reg [63:0] tx_send_word_q;

	function [7:0] sel_u64_byte;
		input [63:0] w;
		input [2:0]  b;
		begin
			case (b)
				3'd0: sel_u64_byte = w[7:0];
				3'd1: sel_u64_byte = w[15:8];
				3'd2: sel_u64_byte = w[23:16];
				3'd3: sel_u64_byte = w[31:24];
				3'd4: sel_u64_byte = w[39:32];
				3'd5: sel_u64_byte = w[47:40];
				3'd6: sel_u64_byte = w[55:48];
				3'd7: sel_u64_byte = w[63:56];
			endcase
		end
	endfunction

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			tx_send_active_q <= 1'b0;
			tx_send_pos_q    <= 12'd0;
			tx_send_eof_q    <= 1'b0;
			tx_strm_valid_o  <= 1'b0;
			tx_strm_data_o   <= 10'd0;
		end else if (sw_reset_i) begin
			tx_send_active_q <= 1'b0;
			tx_strm_valid_o  <= 1'b0;
		end else begin
			if (!tx_send_active_q) begin
				tx_strm_valid_o <= 1'b0;
				if (tx_send_start) begin
					tx_send_active_q <= 1'b1;
					tx_send_pos_q    <= 12'd0;
					tx_send_eof_q    <= 1'b0;
				end
			end else begin
				if (!tx_strm_valid_o || tx_strm_ready_i) begin
					if (tx_send_eof_q) begin
						tx_strm_valid_o  <= 1'b0;
						tx_send_active_q <= 1'b0;
					end else if (tx_send_pos_q >= tx_send_len_q) begin
						/* Emit EOF marker */
						tx_strm_valid_o <= 1'b1;
						tx_strm_data_o  <= {2'b10, 8'h00};
						tx_send_eof_q   <= 1'b1;
					end else begin
						tx_strm_valid_o <= 1'b1;
						tx_strm_data_o  <= {
							(tx_send_pos_q == 12'd0) ? 2'b01 : 2'b00,
							sel_u64_byte(tx_send_word_q, tx_send_pos_q[2:0])
						};
						tx_send_pos_q <= tx_send_pos_q + 12'd1;
					end
				end
			end
		end
	end

	/* -------------------------------------------------------------------- */
	/* Unified 64-bit AXI4 DMA Engine FSM                                   */
	/* -------------------------------------------------------------------- */
	localparam [3:0] D_IDLE        = 4'd0;
	localparam [3:0] D_RX_DESC_AR  = 4'd1;
	localparam [3:0] D_RX_DESC_R   = 4'd2;
	localparam [3:0] D_RX_DATA_AW  = 4'd3;
	localparam [3:0] D_RX_DATA_W   = 4'd4;
	localparam [3:0] D_RX_DATA_B   = 4'd5;
	localparam [3:0] D_RX_WB_AW    = 4'd6;
	localparam [3:0] D_RX_WB_W     = 4'd7;
	localparam [3:0] D_RX_WB_B     = 4'd8;
	localparam [3:0] D_TX_DESC_AR  = 4'd9;
	localparam [3:0] D_TX_DESC_R   = 4'd10;
	localparam [3:0] D_TX_DATA_AR  = 4'd11;
	localparam [3:0] D_TX_DATA_R   = 4'd12;
	localparam [3:0] D_TX_WB_AW    = 4'd13;
	localparam [3:0] D_TX_WB_W     = 4'd14;
	localparam [3:0] D_TX_WB_B     = 4'd15;

	reg [3:0]     dma_q;
	reg           sw_rst_pend_q;
	reg [A_W-1:0] cur_desc_addr_q;
	reg [A_W-1:0] cur_buf_addr_q;
	reg [63:0]    cur_desc_w1_q;
	reg [11:0]    cur_len_q;
	reg           cur_trunc_q;
	reg           cur_tx_err_q;
	reg           cur_axi_err_q;
	reg           tx_halt_q;
	reg [8:0]     cur_words_tot_q;
	reg [8:0]     cur_word_idx_q;
	reg [7:0]     cur_burst_rem_q;
	reg           desc_beat_q;
	reg [63:0]    m_axi_wdata_wb_q;
	reg [63:0]    rx_buf_rdata_q;

	assign m_axi_wdata = (dma_q == D_RX_DATA_W) ? rx_buf_rdata_q : m_axi_wdata_wb_q;

	wire rx_cur_ready = rx_slot_ready_q[rx_rd_slot_q];
	wire [11:0] rx_cur_len   = rx_slot_len_q[rx_rd_slot_q];
	wire        rx_cur_bad   = rx_slot_bad_q[rx_rd_slot_q];
	wire        rx_cur_rxer  = rx_slot_rxer_q[rx_rd_slot_q];
	wire        rx_cur_trunc = rx_slot_trunc_q[rx_rd_slot_q];

	assign tx_busy_o = tx_send_active_q || (dma_q >= D_TX_DESC_AR);
	assign rx_busy_o = (|rx_slot_ready_q) || ((dma_q >= D_RX_DESC_AR) && (dma_q <= D_RX_WB_B));
	assign tx_halt_o = tx_halt_q;

	/* 4 KiB AXI4 burst boundary clipping for both RX writes and TX reads */
	wire [A_W-1:0] cur_data_addr  = cur_buf_addr_q + {{(A_W-12){1'b0}}, cur_word_idx_q, 3'b000};
	wire [9:0]     words_to_4k    = 10'd512 - {1'b0, cur_data_addr[11:3]};
	wire [8:0]     rem_words      = cur_words_tot_q - cur_word_idx_q;
	wire [4:0]     burst_cap_16   = (rem_words > 9'd16) ? 5'd16 : rem_words[4:0];
	wire [4:0]     burst_cap_4k   = ({5'd0, burst_cap_16} > words_to_4k) ? words_to_4k[4:0] : burst_cap_16;
	wire [7:0]     next_burst_len = {3'd0, burst_cap_4k} - 8'd1;

	/* Effective RX buffer capacity from descriptor Word 1 [15:0] (0 -> default 2048B) */
	wire [11:0] rx_desc_buf_cap = ((m_axi_rdata[15:0] == 16'd0) || (m_axi_rdata[15:0] > 16'd2048))
		? 12'd2048 : m_axi_rdata[11:0];
	wire        rx_eff_trunc    = rx_cur_trunc || (rx_cur_len > rx_desc_buf_cap);
	wire [11:0] rx_eff_len      = (rx_cur_len > rx_desc_buf_cap) ? rx_desc_buf_cap : rx_cur_len;
	wire [8:0]  rx_eff_words    = rx_eff_len[11:3] + ((rx_eff_len[2:0] != 3'd0) ? 9'd1 : 9'd0);

	function [7:0] last_word_strb;
		input [2:0] rem_bytes;
		begin
			case (rem_bytes)
				3'd0: last_word_strb = 8'b1111_1111;
				3'd1: last_word_strb = 8'b0000_0001;
				3'd2: last_word_strb = 8'b0000_0011;
				3'd3: last_word_strb = 8'b0000_0111;
				3'd4: last_word_strb = 8'b0000_1111;
				3'd5: last_word_strb = 8'b0001_1111;
				3'd6: last_word_strb = 8'b0011_1111;
				3'd7: last_word_strb = 8'b0111_1111;
			endcase
		end
	endfunction

	/* 16-byte aligned ring base addresses */
	wire [A_W-1:0] rx_ring_base_al = {rx_ring_base_i[A_W-1:4], 4'b0000};
	wire [A_W-1:0] tx_ring_base_al = {tx_ring_base_i[A_W-1:4], 4'b0000};
	wire [A_W-1:0] rx_desc_addr_next = rx_ring_base_al + {{(A_W-12){1'b0}}, rx_ring_head_o, 4'b0000};
	wire [A_W-1:0] tx_desc_addr_next = tx_ring_base_al + {{(A_W-12){1'b0}}, tx_ring_head_o, 4'b0000};

	wire rst_req_now = sw_reset_i || sw_rst_pend_q;

	/* -------------------------------------------------------------------- */
	/* Synchronous Simple Dual-Port BRAM Processes (no async reset)         */
	/* -------------------------------------------------------------------- */
	wire        tx_buf_we       = (dma_q == D_TX_DATA_R) && m_axi_rvalid;
	wire [7:0]  tx_buf_waddr    = cur_word_idx_q[7:0];
	wire [63:0] tx_buf_wdata    = m_axi_rdata;
	wire        tx_buf_re_start = !sw_reset_i && !tx_send_active_q && tx_send_start;
	wire        tx_buf_re_next  = !sw_reset_i && tx_send_active_q &&
	                              (!tx_strm_valid_o || tx_strm_ready_i) &&
	                              !tx_send_eof_q && (tx_send_pos_q < tx_send_len_q) &&
	                              (tx_send_pos_q[2:0] == 3'd7);
	wire        tx_buf_re       = tx_buf_re_start || tx_buf_re_next;
	wire [7:0]  tx_buf_raddr    = tx_buf_re_start ? 8'd0 : (tx_send_pos_q[10:3] + 8'd1);

	always @(posedge clk) begin
		if (tx_buf_we)
			tx_buf[tx_buf_waddr] <= tx_buf_wdata;
	end

	always @(posedge clk) begin
		if (tx_buf_re)
			tx_send_word_q <= tx_buf[tx_buf_raddr];
	end

	reg         rx_buf_we;
	reg  [63:0] rx_buf_wdata;
	wire [8:0]  rx_buf_waddr = {rx_wr_slot_q, rx_byte_cnt_q[10:3]};

	always @(*) begin
		rx_buf_we    = 1'b0;
		rx_buf_wdata = 64'd0;
		if (!sw_reset_i && rx_fire && rx_in_frame_q && (rx_byte_cnt_q < 12'd2048)) begin
			case (rx_tag)
				2'b00: begin
					if (rx_byte_cnt_q[2]) begin
						rx_buf_we    = 1'b1;
						rx_buf_wdata = {rx_w32, rx_lo_word_q};
					end
				end
				2'b10: begin
					if (rx_byte_cnt_q[2]) begin
						rx_buf_we    = 1'b1;
						rx_buf_wdata = {8'd0, eof_tail, rx_lo_word_q};
					end else if (eof_rem_ok != 2'd0) begin
						rx_buf_we    = 1'b1;
						rx_buf_wdata = {40'd0, eof_tail};
					end
				end
				2'b11: begin
					if (rx_en_i && ((rx_meta == 2'b00) || (rx_meta == 2'b01)) && !rx_drop_bad_crc_i) begin
						if (rx_byte_cnt_q[2]) begin
							rx_buf_we    = 1'b1;
							rx_buf_wdata = {8'd0, eof_tail, rx_lo_word_q};
						end else if (eof_rem_err != 2'd0) begin
							rx_buf_we    = 1'b1;
							rx_buf_wdata = {40'd0, eof_tail};
						end
					end
				end
				default: ;
			endcase
		end
	end

	wire        rx_buf_re_aw = (dma_q == D_RX_DATA_AW) && !m_axi_awvalid && !rst_req_now;
	wire        rx_buf_re_w  = (dma_q == D_RX_DATA_W)  && m_axi_wready && (cur_burst_rem_q != 8'd0);
	wire        rx_buf_re    = rx_buf_re_aw || rx_buf_re_w;
	wire [8:0]  rx_buf_raddr = rx_buf_re_aw
		? {rx_rd_slot_q, cur_word_idx_q[7:0]}
		: {rx_rd_slot_q, cur_word_idx_q[7:0] + 8'd1};

	always @(posedge clk) begin
		if (rx_buf_we)
			rx_buf[rx_buf_waddr] <= rx_buf_wdata;
	end

	always @(posedge clk) begin
		if (rx_buf_re)
			rx_buf_rdata_q <= rx_buf[rx_buf_raddr];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			dma_q            <= D_IDLE;
			sw_rst_pend_q    <= 1'b0;
			tx_ring_head_o   <= 8'd0;
			rx_ring_head_o   <= 8'd0;
			irq_tx_done_o    <= 1'b0;
			irq_rx_done_o    <= 1'b0;
			irq_dma_err_o    <= 1'b0;
			tx_pkt_cnt_o     <= 32'd0;
			rx_pkt_cnt_o     <= 32'd0;
			rx_drop_cnt_o    <= 32'd0;
			rx_dma_consume   <= 1'b0;
			tx_send_start    <= 1'b0;
			tx_send_len_q    <= 12'd0;
			cur_desc_addr_q  <= {A_W{1'b0}};
			cur_buf_addr_q   <= {A_W{1'b0}};
			cur_desc_w1_q    <= 64'd0;
			cur_len_q        <= 12'd0;
			cur_trunc_q      <= 1'b0;
			cur_tx_err_q     <= 1'b0;
			cur_axi_err_q    <= 1'b0;
			tx_halt_q        <= 1'b0;
			cur_words_tot_q  <= 9'd0;
			cur_word_idx_q   <= 9'd0;
			cur_burst_rem_q  <= 8'd0;
			desc_beat_q      <= 1'b0;
			m_axi_awaddr     <= {A_W{1'b0}};
			m_axi_awlen      <= 8'd0;
			m_axi_awvalid    <= 1'b0;
			m_axi_wdata_wb_q <= 64'd0;
			m_axi_wstrb      <= 8'd0;
			m_axi_wlast      <= 1'b0;
			m_axi_wvalid     <= 1'b0;
			m_axi_araddr     <= {A_W{1'b0}};
			m_axi_arlen      <= 8'd0;
			m_axi_arvalid    <= 1'b0;
		end else begin
			irq_tx_done_o  <= 1'b0;
			irq_rx_done_o  <= 1'b0;
			irq_dma_err_o  <= 1'b0;
			rx_dma_consume <= 1'b0;
			tx_send_start  <= 1'b0;

			if (sw_reset_i)
				sw_rst_pend_q <= 1'b1;

			if (rx_col_drop_q && !rst_req_now)
				rx_drop_cnt_o <= rx_drop_cnt_o + 32'd1;

			case (dma_q)
				D_IDLE: begin
					if (rst_req_now) begin
						sw_rst_pend_q  <= 1'b0;
						tx_ring_head_o <= 8'd0;
						rx_ring_head_o <= 8'd0;
						m_axi_awvalid  <= 1'b0;
						m_axi_wvalid   <= 1'b0;
						m_axi_arvalid  <= 1'b0;
					end else if (rx_cur_ready && !rx_dma_consume) begin
						if (rx_en_i && (rx_ring_head_o != rx_ring_tail_i)) begin
							cur_desc_addr_q <= rx_desc_addr_next;
							cur_axi_err_q   <= 1'b0;
							m_axi_araddr    <= rx_desc_addr_next;
							m_axi_arlen     <= 8'd1; /* 2 beats = 16-byte descriptor */
							m_axi_arvalid   <= 1'b1;
							desc_beat_q     <= 1'b0;
							dma_q           <= D_RX_DESC_AR;
						end else begin
							/* RX ring full or disabled -> drop frame */
							rx_dma_consume <= 1'b1;
							rx_drop_cnt_o  <= rx_drop_cnt_o + 32'd1;
						end
					end else if (tx_en_i && !tx_halt_q && !tx_send_active_q && (tx_ring_head_o != tx_ring_tail_i)) begin
						cur_desc_addr_q <= tx_desc_addr_next;
						cur_axi_err_q   <= 1'b0;
						m_axi_araddr    <= tx_desc_addr_next;
						m_axi_arlen     <= 8'd1; /* 2 beats = 16-byte descriptor */
						m_axi_arvalid   <= 1'b1;
						desc_beat_q     <= 1'b0;
						dma_q           <= D_TX_DESC_AR;
					end
				end

				/* ---------------- RX DMA Path ---------------- */
				D_RX_DESC_AR: begin
					if (m_axi_arready) begin
						m_axi_arvalid <= 1'b0;
						dma_q         <= D_RX_DESC_R;
					end
				end

				D_RX_DESC_R: begin
					if (m_axi_rvalid) begin
						if (m_axi_rresp != 2'b00 && !rst_req_now) begin
							irq_dma_err_o <= 1'b1;
							cur_axi_err_q <= 1'b1;
						end
						if (!desc_beat_q) begin
							/* Mask low 3 bits to enforce 8-byte aligned buffer address */
							cur_buf_addr_q <= {m_axi_rdata[A_W-1:3], 3'b000};
							desc_beat_q    <= 1'b1;
						end else begin
							cur_desc_w1_q <= m_axi_rdata;
							if (rst_req_now) begin
								dma_q <= D_IDLE;
							end else if (cur_axi_err_q || (m_axi_rresp != 2'b00)) begin
								rx_dma_consume <= 1'b1;
								rx_drop_cnt_o  <= rx_drop_cnt_o + 32'd1;
								dma_q          <= D_IDLE;
							end else if (m_axi_rdata[31]) begin
								/* OWN == 1: clamp to descriptor buffer length and DMA payload */
								cur_len_q       <= rx_eff_len;
								cur_trunc_q     <= rx_eff_trunc;
								cur_words_tot_q <= rx_eff_words;
								cur_word_idx_q  <= 9'd0;
								if (rx_eff_words == 9'd0) begin
									m_axi_awaddr  <= cur_desc_addr_q + {{(A_W-4){1'b0}}, 4'h8};
									m_axi_awlen   <= 8'd0;
									m_axi_awvalid <= 1'b1;
									dma_q         <= D_RX_WB_AW;
								end else begin
									dma_q <= D_RX_DATA_AW;
								end
							end else begin
								/* Descriptor not owned by MAC -> drop */
								rx_dma_consume <= 1'b1;
								rx_drop_cnt_o  <= rx_drop_cnt_o + 32'd1;
								dma_q          <= D_IDLE;
							end
						end
					end
				end

				D_RX_DATA_AW: begin
					if (!m_axi_awvalid) begin
						if (rst_req_now) begin
							dma_q <= D_IDLE;
						end else begin
							m_axi_awaddr    <= cur_data_addr;
							m_axi_awlen     <= next_burst_len;
							m_axi_awvalid   <= 1'b1;
							cur_burst_rem_q <= next_burst_len;
						end
					end else if (m_axi_awready) begin
						m_axi_awvalid <= 1'b0;
						m_axi_wvalid  <= 1'b1;
						m_axi_wstrb   <= rst_req_now ? 8'h00 :
							(((cur_word_idx_q + 9'd1) == cur_words_tot_q)
								? last_word_strb(cur_len_q[2:0]) : 8'hFF);
						m_axi_wlast   <= (cur_burst_rem_q == 8'd0);
						dma_q         <= D_RX_DATA_W;
					end
				end

				D_RX_DATA_W: begin
					if (m_axi_wready) begin
						if (cur_burst_rem_q == 8'd0) begin
							m_axi_wvalid   <= 1'b0;
							m_axi_wlast    <= 1'b0;
							cur_word_idx_q <= cur_word_idx_q + 9'd1;
							dma_q          <= D_RX_DATA_B;
						end else begin
							cur_burst_rem_q <= cur_burst_rem_q - 8'd1;
							cur_word_idx_q  <= cur_word_idx_q + 9'd1;
							m_axi_wstrb     <= rst_req_now ? 8'h00 :
								(((cur_word_idx_q + 9'd2) == cur_words_tot_q)
									? last_word_strb(cur_len_q[2:0]) : 8'hFF);
							m_axi_wlast     <= (cur_burst_rem_q == 8'd1);
						end
					end
				end

				D_RX_DATA_B: begin
					if (m_axi_bvalid) begin
						if (rst_req_now) begin
							dma_q <= D_IDLE;
						end else begin
							if (m_axi_bresp != 2'b00) begin
								irq_dma_err_o <= 1'b1;
								cur_axi_err_q <= 1'b1;
							end
							if ((m_axi_bresp != 2'b00) || (cur_word_idx_q >= cur_words_tot_q)) begin
								/* Write back RX descriptor Word 1 (+0x08) */
								m_axi_awaddr  <= cur_desc_addr_q + {{(A_W-4){1'b0}}, 4'h8};
								m_axi_awlen   <= 8'd0;
								m_axi_awvalid <= 1'b1;
								dma_q         <= D_RX_WB_AW;
							end else begin
								dma_q <= D_RX_DATA_AW;
							end
						end
					end
				end

				D_RX_WB_AW: begin
					if (m_axi_awready) begin
						m_axi_awvalid    <= 1'b0;
						m_axi_wvalid     <= 1'b1;
						m_axi_wdata_wb_q <= {
							16'd0,
							12'd0, cur_trunc_q, rx_cur_rxer, rx_cur_bad, (!rx_cur_bad && !cur_trunc_q && !cur_axi_err_q),
							1'b0, cur_desc_w1_q[30], 14'd0,
							4'd0, cur_len_q
						};
						m_axi_wstrb      <= rst_req_now ? 8'h00 : 8'hFF;
						m_axi_wlast      <= 1'b1;
						dma_q            <= D_RX_WB_W;
					end
				end

				D_RX_WB_W: begin
					if (m_axi_wready) begin
						m_axi_wvalid <= 1'b0;
						m_axi_wlast  <= 1'b0;
						dma_q        <= D_RX_WB_B;
					end
				end

				D_RX_WB_B: begin
					if (m_axi_bvalid) begin
						if (rst_req_now) begin
							dma_q <= D_IDLE;
						end else begin
							if (m_axi_bresp != 2'b00)
								irq_dma_err_o <= 1'b1;
							rx_dma_consume <= 1'b1;
							rx_ring_head_o <= next_idx(rx_ring_head_o, rx_len_eff);
							rx_pkt_cnt_o   <= rx_pkt_cnt_o + 32'd1;
							if (cur_desc_w1_q[30])
								irq_rx_done_o <= 1'b1;
							dma_q <= D_IDLE;
						end
					end
				end

				/* ---------------- TX DMA Path ---------------- */
				D_TX_DESC_AR: begin
					if (m_axi_arready) begin
						m_axi_arvalid <= 1'b0;
						dma_q         <= D_TX_DESC_R;
					end
				end

				D_TX_DESC_R: begin
					if (m_axi_rvalid) begin
						if (m_axi_rresp != 2'b00 && !rst_req_now) begin
							irq_dma_err_o <= 1'b1;
							cur_axi_err_q <= 1'b1;
						end
						if (!desc_beat_q) begin
							cur_buf_addr_q <= {m_axi_rdata[A_W-1:3], 3'b000};
							desc_beat_q    <= 1'b1;
						end else begin
							cur_desc_w1_q <= m_axi_rdata;
							if (rst_req_now) begin
								dma_q <= D_IDLE;
							end else if (cur_axi_err_q || (m_axi_rresp != 2'b00)) begin
								tx_halt_q <= 1'b1;
								dma_q     <= D_IDLE;
							end else if (m_axi_rdata[31]) begin
								if ((m_axi_rdata[15:0] > 16'd0) && (m_axi_rdata[15:0] <= 16'd1536)) begin
									cur_len_q       <= m_axi_rdata[11:0];
									cur_tx_err_q    <= 1'b0;
									cur_words_tot_q <= m_axi_rdata[11:3] +
									                   ((m_axi_rdata[2:0] != 3'd0) ? 9'd1 : 9'd0);
									cur_word_idx_q  <= 9'd0;
									dma_q           <= D_TX_DATA_AR;
								end else begin
									/* Invalid TX length (0 or >1536): write back ERR+DONE, advance head */
									cur_len_q     <= m_axi_rdata[11:0];
									cur_tx_err_q  <= 1'b1;
									irq_dma_err_o <= 1'b1;
									m_axi_awaddr  <= cur_desc_addr_q + {{(A_W-4){1'b0}}, 4'h8};
									m_axi_awlen   <= 8'd0;
									m_axi_awvalid <= 1'b1;
									dma_q         <= D_TX_WB_AW;
								end
							end else begin
								/* Not owned by MAC -> stay idle */
								dma_q <= D_IDLE;
							end
						end
					end
				end

				D_TX_DATA_AR: begin
					if (!m_axi_arvalid) begin
						if (rst_req_now) begin
							dma_q <= D_IDLE;
						end else begin
							m_axi_araddr  <= cur_data_addr;
							m_axi_arlen   <= next_burst_len;
							m_axi_arvalid <= 1'b1;
						end
					end else if (m_axi_arready) begin
						m_axi_arvalid <= 1'b0;
						dma_q         <= D_TX_DATA_R;
					end
				end

				D_TX_DATA_R: begin
					if (m_axi_rvalid) begin
						if (m_axi_rresp != 2'b00 && !rst_req_now) begin
							irq_dma_err_o <= 1'b1;
							cur_axi_err_q <= 1'b1;
						end
						cur_word_idx_q <= cur_word_idx_q + 9'd1;
						if (m_axi_rlast) begin
							if (rst_req_now) begin
								dma_q <= D_IDLE;
							end else if (cur_axi_err_q || (m_axi_rresp != 2'b00)) begin
								/* Abort wire TX on AXI read error; write back ERR+DONE */
								cur_tx_err_q  <= 1'b1;
								m_axi_awaddr  <= cur_desc_addr_q + {{(A_W-4){1'b0}}, 4'h8};
								m_axi_awlen   <= 8'd0;
								m_axi_awvalid <= 1'b1;
								dma_q         <= D_TX_WB_AW;
							end else if ((cur_word_idx_q + 9'd1) >= cur_words_tot_q) begin
								/* Kick TX streamer into GMII TX CDC FIFO */
								tx_send_len_q <= cur_len_q;
								tx_send_start <= 1'b1;
								/* Write back TX descriptor Word 1 (+0x08) */
								m_axi_awaddr  <= cur_desc_addr_q + {{(A_W-4){1'b0}}, 4'h8};
								m_axi_awlen   <= 8'd0;
								m_axi_awvalid <= 1'b1;
								dma_q         <= D_TX_WB_AW;
							end else begin
								dma_q <= D_TX_DATA_AR;
							end
						end
					end
				end

				D_TX_WB_AW: begin
					if (m_axi_awready) begin
						m_axi_awvalid    <= 1'b0;
						m_axi_wvalid     <= 1'b1;
						m_axi_wdata_wb_q <= {
							16'd0,
							14'd0, cur_tx_err_q, 1'b1, /* [33]=ERR, [32]=DONE */
							1'b0, cur_desc_w1_q[30], 14'd0,
							4'd0, cur_len_q
						};
						m_axi_wstrb      <= rst_req_now ? 8'h00 : 8'hFF;
						m_axi_wlast      <= 1'b1;
						dma_q            <= D_TX_WB_W;
					end
				end

				D_TX_WB_W: begin
					if (m_axi_wready) begin
						m_axi_wvalid <= 1'b0;
						m_axi_wlast  <= 1'b0;
						dma_q        <= D_TX_WB_B;
					end
				end

				D_TX_WB_B: begin
					if (m_axi_bvalid) begin
						if (rst_req_now) begin
							dma_q <= D_IDLE;
						end else begin
							if (m_axi_bresp != 2'b00)
								irq_dma_err_o <= 1'b1;
							tx_ring_head_o <= next_idx(tx_ring_head_o, tx_len_eff);
							if (!cur_tx_err_q)
								tx_pkt_cnt_o <= tx_pkt_cnt_o + 32'd1;
							if (cur_desc_w1_q[30])
								irq_tx_done_o <= 1'b1;
							dma_q <= D_IDLE;
						end
					end
				end
			endcase

			if (sw_reset_i || !tx_en_i)
				tx_halt_q <= 1'b0;
		end
	end

	/* verilator lint_off UNUSEDSIGNAL */
	wire unused_ok = &{1'b0, m_axi_bid, m_axi_rid, cur_desc_w1_q[63:31], cur_desc_w1_q[29:0],
	                   rx_strm_data_i[29:25], tx_ring_base_i[3:0], rx_ring_base_i[3:0],
	                   cur_word_idx_q[8], cur_data_addr[2:0]};
	/* verilator lint_on UNUSEDSIGNAL */
endmodule

`default_nettype wire
