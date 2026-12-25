/*
 * Moonphaser SoC v1
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_eth_dma: Store-and-Forward Ring Descriptor DMA Engine for RTL8211EG GMII MAC.
 *   - 64-bit AXI4 Master (36-bit physical address -> DDR4 UMA 0x8000_0000..0xBFFF_FFFF)
 *   - 16-byte Ring Descriptors (2 x 64-bit words):
 *       Word 0 (+0x00): buf_addr[63:0] (8-byte aligned physical address)
 *       Word 1 (+0x08): [15:0]=len, [30]=INTR, [31]=OWN, [47:32]=status
 *         TX status: [32]=DONE, [33]=ERR
 *         RX status: [32]=OK, [33]=CRC_ERR, [34]=RX_ER, [35]=TRUNC
 *   - Internal 2048-byte BRAM TX packet buffer (eliminates GMII TX underrun)
 *   - Internal 2048-byte BRAM RX packet buffer (drops bad-CRC frames before DDR4 write)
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

	/* Stream from RX MAC CDC FIFO: {tag[1:0], byte[7:0]}
	 *   2'b01=SOF, 2'b00=DATA, 2'b10=EOF_OK, 2'b11=EOF_BAD */
	input  wire            rx_strm_valid_i,
	output wire            rx_strm_ready_o,
	input  wire [9:0]      rx_strm_data_i,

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

	output reg  [63:0]     m_axi_wdata,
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
	/* 2048-byte (256 x 64-bit) Packet Buffers (BRAM-friendly)              */
	/* -------------------------------------------------------------------- */
	(* ram_style = "block" *) reg [63:0] tx_buf [0:255];
	(* ram_style = "block" *) reg [63:0] rx_buf [0:255];

	/* -------------------------------------------------------------------- */
	/* RX Stream Collector (RX CDC FIFO -> rx_buf)                          */
	/* -------------------------------------------------------------------- */
	reg        rx_pkt_ready_q;
	reg        rx_pkt_bad_q;
	reg        rx_pkt_rxer_q;
	reg [11:0] rx_pkt_len_q;
	reg        rx_in_frame_q;
	reg [63:0] rx_pack_word_q;
	reg [11:0] rx_byte_cnt_q;
	reg [47:0] rx_dst_mac_q;
	reg        rx_dma_consume;

	assign rx_strm_ready_o = !rx_pkt_ready_q;

	wire [1:0] rx_tag  = rx_strm_data_i[9:8];
	wire [7:0] rx_byte = rx_strm_data_i[7:0];
	wire       rx_fire = rx_strm_valid_i && rx_strm_ready_o;

	wire rx_mac_match = promisc_i ||
	                    (rx_dst_mac_q == 48'hFFFF_FFFF_FFFF) ||
	                    (rx_dst_mac_q == mac_addr_i);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rx_pkt_ready_q   <= 1'b0;
			rx_pkt_bad_q     <= 1'b0;
			rx_pkt_rxer_q    <= 1'b0;
			rx_pkt_len_q     <= 12'd0;
			rx_in_frame_q    <= 1'b0;
			rx_pack_word_q   <= 64'd0;
			rx_byte_cnt_q    <= 12'd0;
			rx_dst_mac_q     <= 48'd0;
			rx_crc_err_cnt_o <= 32'd0;
			irq_rx_crc_err_o <= 1'b0;
		end else if (sw_reset_i) begin
			rx_pkt_ready_q   <= 1'b0;
			rx_in_frame_q    <= 1'b0;
			rx_byte_cnt_q    <= 12'd0;
			irq_rx_crc_err_o <= 1'b0;
		end else begin
			irq_rx_crc_err_o <= 1'b0;

			if (rx_dma_consume)
				rx_pkt_ready_q <= 1'b0;

			if (rx_fire) begin
				case (rx_tag)
					2'b01: begin /* SOF: first byte of frame */
						rx_in_frame_q       <= 1'b1;
						rx_byte_cnt_q       <= 12'd1;
						rx_pack_word_q      <= {56'd0, rx_byte};
						rx_dst_mac_q[7:0]   <= rx_byte;
					end
					2'b00: begin /* DATA: subsequent bytes */
						if (rx_in_frame_q && (rx_byte_cnt_q < 12'd2048)) begin
							/* Capture destination MAC bytes 1..5 */
							case (rx_byte_cnt_q)
								12'd1: rx_dst_mac_q[15:8]  <= rx_byte;
								12'd2: rx_dst_mac_q[23:16] <= rx_byte;
								12'd3: rx_dst_mac_q[31:24] <= rx_byte;
								12'd4: rx_dst_mac_q[39:32] <= rx_byte;
								12'd5: rx_dst_mac_q[47:40] <= rx_byte;
								default: ;
							endcase
							case (rx_byte_cnt_q[2:0])
								3'd0: rx_pack_word_q        <= {56'd0, rx_byte};
								3'd1: rx_pack_word_q[15:8]  <= rx_byte;
								3'd2: rx_pack_word_q[23:16] <= rx_byte;
								3'd3: rx_pack_word_q[31:24] <= rx_byte;
								3'd4: rx_pack_word_q[39:32] <= rx_byte;
								3'd5: rx_pack_word_q[47:40] <= rx_byte;
								3'd6: rx_pack_word_q[55:48] <= rx_byte;
								3'd7: begin
									rx_pack_word_q[63:56] <= rx_byte;
									rx_buf[rx_byte_cnt_q[10:3]] <= {rx_byte, rx_pack_word_q[55:0]};
								end
							endcase
							rx_byte_cnt_q <= rx_byte_cnt_q + 12'd1;
						end
					end
					2'b10, 2'b11: begin /* EOF_OK or EOF_BAD */
						if (rx_in_frame_q) begin
							rx_in_frame_q <= 1'b0;
							/* Flush trailing partial 64-bit word */
							if (rx_byte_cnt_q[2:0] != 3'd0)
								rx_buf[rx_byte_cnt_q[10:3]] <= rx_pack_word_q;

							if (rx_tag == 2'b11) begin
								rx_crc_err_cnt_o <= rx_crc_err_cnt_o + 32'd1;
								irq_rx_crc_err_o <= 1'b1;
								if (!rx_drop_bad_crc_i && rx_en_i) begin
									rx_pkt_ready_q <= 1'b1;
									rx_pkt_bad_q   <= 1'b1;
									rx_pkt_rxer_q  <= rx_byte[0];
									rx_pkt_len_q   <= rx_byte_cnt_q;
								end
							end else if (rx_en_i && rx_mac_match && (rx_byte_cnt_q >= 12'd14)) begin
								rx_pkt_ready_q <= 1'b1;
								rx_pkt_bad_q   <= 1'b0;
								rx_pkt_rxer_q  <= 1'b0;
								rx_pkt_len_q   <= (rx_strip_fcs_i && (rx_byte_cnt_q >= 12'd4))
									? (rx_byte_cnt_q - 12'd4)
									: rx_byte_cnt_q;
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
			tx_send_word_q   <= 64'd0;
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
					tx_send_word_q   <= tx_buf[8'd0];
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
						if (tx_send_pos_q[2:0] == 3'd7)
							tx_send_word_q <= tx_buf[tx_send_pos_q[10:3] + 8'd1];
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
	reg [A_W-1:0] cur_desc_addr_q;
	reg [A_W-1:0] cur_buf_addr_q;
	reg [63:0]    cur_desc_w1_q;
	reg [11:0]    cur_len_q;
	reg [8:0]     cur_words_tot_q;
	reg [8:0]     cur_word_idx_q;
	reg [7:0]     cur_burst_rem_q;
	reg           desc_beat_q;

	assign tx_busy_o = tx_send_active_q || (dma_q >= D_TX_DESC_AR);
	assign rx_busy_o = rx_pkt_ready_q || ((dma_q >= D_RX_DESC_AR) && (dma_q <= D_RX_WB_B));

	wire [8:0] rx_words_needed = ({1'b0, rx_pkt_len_q[10:3]} + ((rx_pkt_len_q[2:0] != 3'd0) ? 9'd1 : 9'd0));
	wire [8:0] rem_words       = cur_words_tot_q - cur_word_idx_q;
	/* Burst up to 16 beats (128 bytes), clipped to remaining words */
	wire [7:0] next_burst_len  = (rem_words > 9'd16) ? 8'd15 : (rem_words[7:0] - 8'd1);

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

	wire [A_W-1:0] rx_desc_addr_next = rx_ring_base_i + {{(A_W-12){1'b0}}, rx_ring_head_o, 4'b0000};
	wire [A_W-1:0] tx_desc_addr_next = tx_ring_base_i + {{(A_W-12){1'b0}}, tx_ring_head_o, 4'b0000};

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			dma_q            <= D_IDLE;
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
			cur_words_tot_q  <= 9'd0;
			cur_word_idx_q   <= 9'd0;
			cur_burst_rem_q  <= 8'd0;
			desc_beat_q      <= 1'b0;
			m_axi_awaddr     <= {A_W{1'b0}};
			m_axi_awlen      <= 8'd0;
			m_axi_awvalid    <= 1'b0;
			m_axi_wdata      <= 64'd0;
			m_axi_wstrb      <= 8'd0;
			m_axi_wlast      <= 1'b0;
			m_axi_wvalid     <= 1'b0;
			m_axi_araddr     <= {A_W{1'b0}};
			m_axi_arlen      <= 8'd0;
			m_axi_arvalid    <= 1'b0;
		end else if (sw_reset_i) begin
			dma_q            <= D_IDLE;
			tx_ring_head_o   <= 8'd0;
			rx_ring_head_o   <= 8'd0;
			irq_tx_done_o    <= 1'b0;
			irq_rx_done_o    <= 1'b0;
			irq_dma_err_o    <= 1'b0;
			rx_dma_consume   <= 1'b0;
			tx_send_start    <= 1'b0;
			m_axi_awvalid    <= 1'b0;
			m_axi_wvalid     <= 1'b0;
			m_axi_arvalid    <= 1'b0;
		end else begin
			irq_tx_done_o  <= 1'b0;
			irq_rx_done_o  <= 1'b0;
			irq_dma_err_o  <= 1'b0;
			rx_dma_consume <= 1'b0;
			tx_send_start  <= 1'b0;

			case (dma_q)
				D_IDLE: begin
					if (rx_pkt_ready_q && !rx_dma_consume) begin
						if (rx_en_i && (rx_ring_head_o != rx_ring_tail_i)) begin
							cur_desc_addr_q <= rx_desc_addr_next;
							cur_len_q       <= rx_pkt_len_q;
							cur_words_tot_q <= rx_words_needed;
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
					end else if (tx_en_i && !tx_send_active_q && (tx_ring_head_o != tx_ring_tail_i)) begin
						cur_desc_addr_q <= tx_desc_addr_next;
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
						if (m_axi_rresp != 2'b00)
							irq_dma_err_o <= 1'b1;
						if (!desc_beat_q) begin
							cur_buf_addr_q <= m_axi_rdata[A_W-1:0];
							desc_beat_q    <= 1'b1;
						end else begin
							cur_desc_w1_q <= m_axi_rdata;
							if (m_axi_rdata[31]) begin
								/* OWN == 1: DMA payload to cur_buf_addr_q */
								cur_word_idx_q <= 9'd0;
								dma_q          <= D_RX_DATA_AW;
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
						m_axi_awaddr    <= cur_buf_addr_q + {{(A_W-12){1'b0}}, cur_word_idx_q, 3'b000};
						m_axi_awlen     <= next_burst_len;
						m_axi_awvalid   <= 1'b1;
						cur_burst_rem_q <= next_burst_len;
					end else if (m_axi_awready) begin
						m_axi_awvalid <= 1'b0;
						m_axi_wvalid  <= 1'b1;
						m_axi_wdata   <= rx_buf[cur_word_idx_q[7:0]];
						m_axi_wstrb   <= ((cur_word_idx_q + 9'd1) == cur_words_tot_q)
							? last_word_strb(cur_len_q[2:0]) : 8'hFF;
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
							m_axi_wdata     <= rx_buf[cur_word_idx_q[7:0] + 8'd1];
							m_axi_wstrb     <= ((cur_word_idx_q + 9'd2) == cur_words_tot_q)
								? last_word_strb(cur_len_q[2:0]) : 8'hFF;
							m_axi_wlast     <= (cur_burst_rem_q == 8'd1);
						end
					end
				end

				D_RX_DATA_B: begin
					if (m_axi_bvalid) begin
						if (m_axi_bresp != 2'b00)
							irq_dma_err_o <= 1'b1;
						if (cur_word_idx_q >= cur_words_tot_q) begin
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

				D_RX_WB_AW: begin
					if (m_axi_awready) begin
						m_axi_awvalid <= 1'b0;
						m_axi_wvalid  <= 1'b1;
						m_axi_wdata   <= {
							16'd0,
							13'd0, rx_pkt_rxer_q, rx_pkt_bad_q, !rx_pkt_bad_q,
							1'b0, cur_desc_w1_q[30], 14'd0,
							4'd0, cur_len_q
						};
						m_axi_wstrb   <= 8'hFF;
						m_axi_wlast   <= 1'b1;
						dma_q         <= D_RX_WB_W;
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
						rx_dma_consume <= 1'b1;
						rx_ring_head_o <= next_idx(rx_ring_head_o, rx_len_eff);
						rx_pkt_cnt_o   <= rx_pkt_cnt_o + 32'd1;
						irq_rx_done_o  <= 1'b1;
						dma_q          <= D_IDLE;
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
						if (m_axi_rresp != 2'b00)
							irq_dma_err_o <= 1'b1;
						if (!desc_beat_q) begin
							cur_buf_addr_q <= m_axi_rdata[A_W-1:0];
							desc_beat_q    <= 1'b1;
						end else begin
							cur_desc_w1_q <= m_axi_rdata;
							if (m_axi_rdata[31] && (m_axi_rdata[15:0] > 16'd0) && (m_axi_rdata[15:0] <= 16'd1536)) begin
								cur_len_q       <= m_axi_rdata[11:0];
								cur_words_tot_q <= {1'b0, m_axi_rdata[10:3]} +
								                   ((m_axi_rdata[2:0] != 3'd0) ? 9'd1 : 9'd0);
								cur_word_idx_q  <= 9'd0;
								dma_q           <= D_TX_DATA_AR;
							end else begin
								/* Not owned or zero/invalid len -> stay idle */
								dma_q <= D_IDLE;
							end
						end
					end
				end

				D_TX_DATA_AR: begin
					if (!m_axi_arvalid) begin
						m_axi_araddr  <= cur_buf_addr_q + {{(A_W-12){1'b0}}, cur_word_idx_q, 3'b000};
						m_axi_arlen   <= next_burst_len;
						m_axi_arvalid <= 1'b1;
					end else if (m_axi_arready) begin
						m_axi_arvalid <= 1'b0;
						dma_q         <= D_TX_DATA_R;
					end
				end

				D_TX_DATA_R: begin
					if (m_axi_rvalid) begin
						if (m_axi_rresp != 2'b00)
							irq_dma_err_o <= 1'b1;
						tx_buf[cur_word_idx_q[7:0]] <= m_axi_rdata;
						cur_word_idx_q <= cur_word_idx_q + 9'd1;
						if (m_axi_rlast) begin
							if ((cur_word_idx_q + 9'd1) >= cur_words_tot_q) begin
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
						m_axi_awvalid <= 1'b0;
						m_axi_wvalid  <= 1'b1;
						m_axi_wdata   <= {
							16'd0,
							16'h0001, /* DONE = 1 */
							1'b0, cur_desc_w1_q[30], 14'd0,
							4'd0, cur_len_q
						};
						m_axi_wstrb   <= 8'hFF;
						m_axi_wlast   <= 1'b1;
						dma_q         <= D_TX_WB_W;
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
						tx_ring_head_o <= next_idx(tx_ring_head_o, tx_len_eff);
						tx_pkt_cnt_o   <= tx_pkt_cnt_o + 32'd1;
						irq_tx_done_o  <= 1'b1;
						dma_q          <= D_IDLE;
					end
				end
			endcase
		end
	end

	/* verilator lint_off UNUSEDSIGNAL */
	wire unused_ok = &{1'b0, m_axi_bid, m_axi_rid, cur_desc_w1_q[63:31], cur_desc_w1_q[29:0],
	                   rx_pkt_len_q[11]};
	/* verilator lint_on UNUSEDSIGNAL */
endmodule

`default_nettype wire
