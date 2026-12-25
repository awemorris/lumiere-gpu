/*
 * Moonphaser SoC — Lightweight PCIe Gen3 x4 Root Port
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_pcie_rp_out_mmio: Outbound MMIO Bridge (AXI4 Slave 64/128-bit, 36-bit addr).
 *
 * Supported Moonphaser SoC v1 PCIe MMIO Windows:
 *   - 32-bit MMIO: 0x0_4000_0000 .. 0x0_5FFF_FFFF (emits 3DW MWr/MRd; addr[63:32]=0)
 *   - 64-bit MMIO: 0x4_0000_0000 .. 0x7_FFFF_FFFF (emits 4DW MWr/MRd; addr[63:32]!=0)
 *
 * Features:
 *   - Parameterized DATA_W = 128 (default) or 64.
 *   - Independent Write (MWr) and Read (MRd + CplD) engines with separate RQ
 *     ports to avoid Posted/Non-Posted head-of-line blocking.
 *   - Single-beat narrow (1B/2B/4B/8B/16B) and full-width INCR burst support,
 *     automatically chunked to <= 128 B (32 DW, MPS-safe) and 4 KiB page boundaries.
 *   - Partial/sparse WSTRB handling on both single and burst writes: never emits
 *     illegal multi-DW MWr with first_be==0 or last_be==0 or unstrobed interior DWs.
 *   - Container-clamped unaligned AXI4 reads (never reads beyond AXI transfer container).
 *   - Rotating 6-bit-safe PCIe Tags (0x20..0x3F; 0x00..0x1F reserved for ECAM) with
 *     per-tag lifetime tracking until hard block Request Completed (rc_tdata[30]).
 *   - Global RC packet-boundary tracking across all states so drained/stale multi-beat
 *     completions never desynchronize subsequent reads.
 *   - Split-completion (multiple CplD per MRd) reassembly via an 8-DW circular
 *     lane-aligning queue.
 *   - Programmable timeout & link-down handling in BOTH RQ-send and RC-wait states
 *     with clean RQ arbiter cancellation / mid-packet discontinue.
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_pcie_rp_out_mmio #(
	parameter integer DATA_W = 128,
	parameter integer STRB_W = DATA_W / 8,
	parameter integer ID_W   = 4
) (
	input  wire              clk,
	input  wire              rst_n,

	/* AXI4 Slave interface */
	input  wire [ID_W-1:0]   s_mmio_awid,
	input  wire [35:0]       s_mmio_awaddr,
	input  wire [7:0]        s_mmio_awlen,
	input  wire [2:0]        s_mmio_awsize,
	input  wire [1:0]        s_mmio_awburst,
	input  wire              s_mmio_awvalid,
	output wire              s_mmio_awready,

	input  wire [DATA_W-1:0] s_mmio_wdata,
	input  wire [STRB_W-1:0] s_mmio_wstrb,
	input  wire              s_mmio_wlast,
	input  wire              s_mmio_wvalid,
	output wire              s_mmio_wready,

	output reg  [ID_W-1:0]   s_mmio_bid,
	output reg  [1:0]        s_mmio_bresp,
	output reg               s_mmio_bvalid,
	input  wire              s_mmio_bready,

	input  wire [ID_W-1:0]   s_mmio_arid,
	input  wire [35:0]       s_mmio_araddr,
	input  wire [7:0]        s_mmio_arlen,
	input  wire [2:0]        s_mmio_arsize,
	input  wire [1:0]        s_mmio_arburst,
	input  wire              s_mmio_arvalid,
	output wire              s_mmio_arready,

	output reg  [ID_W-1:0]   s_mmio_rid,
	output reg  [DATA_W-1:0] s_mmio_rdata,
	output reg  [1:0]        s_mmio_rresp,
	output reg               s_mmio_rlast,
	output reg               s_mmio_rvalid,
	input  wire              s_mmio_rready,

	/* Control & config */
	input  wire              user_lnk_up_i,
	input  wire [7:0]        cfg_pri_bus_i,
	input  wire              mmio_err_slverr_i,
	input  wire [23:0]       cpl_timeout_cycles_i,

	/* Error pulses */
	output reg               err_mmio_to_o,
	output reg               err_mmio_ur_o,
	output reg               err_mmio_ca_o,

	/* Write RQ output (to arbiter port 1) */
	output reg  [127:0]      wr_rq_tdata,
	output reg  [3:0]        wr_rq_tkeep,
	output reg  [61:0]       wr_rq_tuser,
	output reg               wr_rq_tlast,
	output reg               wr_rq_tvalid,
	input  wire              wr_rq_tready,
	input  wire              wr_rq_sop_tx_i,
	output wire              wr_rq_cancel_o,
	output wire              wr_rq_abort_mid_o,

	/* Read RQ output (to arbiter port 2) */
	output reg  [127:0]      rd_rq_tdata,
	output reg  [3:0]        rd_rq_tkeep,
	output reg  [61:0]       rd_rq_tuser,
	output reg               rd_rq_tlast,
	output reg               rd_rq_tvalid,
	input  wire              rd_rq_tready,
	input  wire              rd_rq_sop_tx_i,
	output wire              rd_rq_cancel_o,

	/* Read RC input (from demux port 1, Tags 0x20..0xFF) */
	input  wire [127:0]      rd_rc_tdata,
	input  wire [3:0]        rd_rc_tkeep,
	input  wire [74:0]       rd_rc_tuser,
	input  wire              rd_rc_tlast,
	input  wire              rd_rc_tvalid,
	output wire              rd_rc_tready
);

	localparam integer BEATS_DW        = DATA_W / 32;            /* 4 or 2 */
	localparam [2:0]   FULL_SIZE       = (DATA_W == 64) ? 3'd3 : 3'd4;
	localparam [4:0]   MAX_CHUNK_BEATS = (DATA_W == 64) ? 5'd16 : 5'd8;

	wire [15:0] rp_req_id_w = {cfg_pri_bus_i, 5'd0, 3'd0};

	/* Window decode helper */
	wire aw_win_ok = ((s_mmio_awaddr[35:29] == 7'b0000_010) ||
	                  (s_mmio_awaddr[35:34] == 2'b01)) && user_lnk_up_i;
	wire ar_win_ok = ((s_mmio_araddr[35:29] == 7'b0000_010) ||
	                  (s_mmio_araddr[35:34] == 2'b01)) && user_lnk_up_i;

	/* =========================================================================
	 * 1. Outbound Write Engine (AXI4 AW/W/B -> PCIe MWr on wr_rq_*)
	 * ========================================================================= */
	localparam [2:0] WR_IDLE          = 3'd0;
	localparam [2:0] WR_DRAIN         = 3'd1;
	localparam [2:0] WR_NARROW_W      = 3'd2;
	localparam [2:0] WR_PART_EMIT     = 3'd3;
	localparam [2:0] WR_BURST_COLLECT = 3'd4;
	localparam [2:0] WR_RQ_HDR        = 3'd5;
	localparam [2:0] WR_RQ_DATA       = 3'd6;
	localparam [2:0] WR_B             = 3'd7;

	reg [2:0]        wr_state_r;
	reg [ID_W-1:0]   wr_id_r;
	reg [35:0]       wr_cur_addr_r;
	reg [35:0]       wr_chunk_addr_r;
	reg [35:0]       wr_tlp_addr_r;
	reg [2:0]        wr_size_r;
	reg              wr_narrow_r;
	reg              wr_use_narrow_data_r;
	reg              wr_is_last_r;
	reg [3:0]        wr_first_be_r;
	reg [3:0]        wr_last_be_r;
	reg [5:0]        wr_tlp_dw_cnt_r;   /* 1..32 DWords */
	reg [5:0]        wr_dw_rem_r;
	reg [4:0]        wr_buf_beats_r;    /* beats collected in current chunk (0..16) */
	reg [2:0]        wr_send_idx_r;     /* 128-bit beat index into wr_buf (0..7) */
	reg [127:0]      wr_narrow_data_r;
	reg [127:0]      wr_part_data_r;
	reg [15:0]       wr_part_strb_r;
	reg [35:0]       wr_part_base_r;
	reg              wr_pend_v_r;
	reg              wr_pend_last_r;
	reg [23:0]       wr_to_cnt_r;
	reg              wr_sent_on_wire_r;
	reg              wr_err_ur_p;
	reg              wr_err_to_p;

	/* 8 x 128-bit chunk payload buffer (128 bytes max per MWr TLP) */
	reg [127:0]      wr_buf_r [0:7];

	assign s_mmio_awready = (wr_state_r == WR_IDLE);
	assign s_mmio_wready  = (wr_state_r == WR_DRAIN) ||
	                        (wr_state_r == WR_NARROW_W) ||
	                        (wr_state_r == WR_BURST_COLLECT);

	wire wr_to_hit = (wr_to_cnt_r >= cpl_timeout_cycles_i);
	assign wr_rq_cancel_o    = !wr_sent_on_wire_r &&
	                           (wr_state_r == WR_RQ_DATA) &&
	                           (wr_to_hit || !user_lnk_up_i);
	assign wr_rq_abort_mid_o = wr_sent_on_wire_r &&
	                           (wr_state_r == WR_RQ_DATA) &&
	                           (wr_to_hit || !user_lnk_up_i);

	/* Bus-width extension for incoming W beat */
	wire [127:0] w_data_ext;
	wire [15:0]  w_strb_ext;
	wire         w_strb_all1 = (s_mmio_wstrb == {STRB_W{1'b1}});
	generate
		if (DATA_W == 128) begin : gen_w128_ext
			assign w_data_ext = s_mmio_wdata;
			assign w_strb_ext = s_mmio_wstrb;
		end else begin : gen_w64_ext
			assign w_data_ext = {64'd0, s_mmio_wdata};
			assign w_strb_ext = {8'd0, s_mmio_wstrb};
		end
	endgenerate

	/* Check if an incoming partial beat in WR_BURST_COLLECT continues contiguously from lane 0 */
	reg       c0_ok;
	reg [2:0] c0_dw;
	reg [3:0] c0_lbe;
	always @(*) begin
		if (w_strb_ext[15:12] != 4'd0) begin
			c0_ok  = (w_strb_ext[3:0] == 4'hF) && (w_strb_ext[7:4] == 4'hF) &&
			         (w_strb_ext[11:8] == 4'hF);
			c0_dw  = 3'd4;
			c0_lbe = w_strb_ext[15:12];
		end else if (w_strb_ext[11:8] != 4'd0) begin
			c0_ok  = (w_strb_ext[3:0] == 4'hF) && (w_strb_ext[7:4] == 4'hF);
			c0_dw  = 3'd3;
			c0_lbe = w_strb_ext[11:8];
		end else if (w_strb_ext[7:4] != 4'd0) begin
			c0_ok  = (w_strb_ext[3:0] == 4'hF);
			c0_dw  = 3'd2;
			c0_lbe = w_strb_ext[7:4];
		end else if (w_strb_ext[3:0] != 4'd0) begin
			c0_ok  = 1'b1;
			c0_dw  = 3'd1;
			c0_lbe = w_strb_ext[3:0];
		end else begin
			c0_ok  = 1'b0;
			c0_dw  = 3'd0;
			c0_lbe = 4'd0;
		end
	end

	/* Partial/sparse beat analyzer operating on registered wr_part_strb_r / wr_part_data_r */
	wire [3:0] p_lane_nz;
	assign p_lane_nz[0] = (wr_part_strb_r[3:0]   != 4'd0);
	assign p_lane_nz[1] = (wr_part_strb_r[7:4]   != 4'd0);
	assign p_lane_nz[2] = (wr_part_strb_r[11:8]  != 4'd0);
	assign p_lane_nz[3] = (wr_part_strb_r[15:12] != 4'd0);

	reg         p_any_strb;
	reg [1:0]   p_first_lane;
	reg [1:0]   p_last_lane;
	reg [2:0]   p_dw_cnt;
	reg [3:0]   p_first_be;
	reg [3:0]   p_last_be;
	reg         p_is_contig;
	reg [127:0] p_shift_data;
	reg [15:0]  p_clear_first_mask;

	always @(*) begin
		p_any_strb = |p_lane_nz;
		if (p_lane_nz[0])      p_first_lane = 2'd0;
		else if (p_lane_nz[1]) p_first_lane = 2'd1;
		else if (p_lane_nz[2]) p_first_lane = 2'd2;
		else                   p_first_lane = 2'd3;

		if (p_lane_nz[3])      p_last_lane = 2'd3;
		else if (p_lane_nz[2]) p_last_lane = 2'd2;
		else if (p_lane_nz[1]) p_last_lane = 2'd1;
		else                   p_last_lane = 2'd0;

		p_dw_cnt = {1'b0, p_last_lane} - {1'b0, p_first_lane} + 3'd1;

		case (p_first_lane)
			2'd0:    begin p_first_be = wr_part_strb_r[3:0];   p_clear_first_mask = 16'h000F; end
			2'd1:    begin p_first_be = wr_part_strb_r[7:4];   p_clear_first_mask = 16'h00F0; end
			2'd2:    begin p_first_be = wr_part_strb_r[11:8];  p_clear_first_mask = 16'h0F00; end
			default: begin p_first_be = wr_part_strb_r[15:12]; p_clear_first_mask = 16'hF000; end
		endcase

		if (p_dw_cnt == 3'd1) begin
			p_last_be = 4'b0000;
		end else begin
			case (p_last_lane)
				2'd1:    p_last_be = wr_part_strb_r[7:4];
				2'd2:    p_last_be = wr_part_strb_r[11:8];
				default: p_last_be = wr_part_strb_r[15:12];
			endcase
		end

		/* Interior DWs strictly between p_first_lane and p_last_lane must be 4'hF for 1-TLP emit */
		p_is_contig = 1'b1;
		if ((p_first_lane == 2'd0) && (p_last_lane >= 2'd2) && (wr_part_strb_r[7:4] != 4'hF))
			p_is_contig = 1'b0;
		if ((p_first_lane <= 2'd1) && (p_last_lane == 2'd3) && (wr_part_strb_r[11:8] != 4'hF))
			p_is_contig = 1'b0;

		case (p_first_lane)
			2'd0:    p_shift_data = wr_part_data_r;
			2'd1:    p_shift_data = {32'd0, wr_part_data_r[127:32]};
			2'd2:    p_shift_data = {64'd0, wr_part_data_r[127:64]};
			default: p_shift_data = {96'd0, wr_part_data_r[127:96]};
		endcase
	end

	wire [35:0] wr_part_tlp_addr = (DATA_W == 64) ?
	                               {wr_part_base_r[35:3], p_first_lane[0], 2'b00} :
	                               {wr_part_base_r[35:4], p_first_lane, 2'b00};

	/* Narrow address increment based on wr_size_r */
	reg [35:0] wr_narrow_inc;
	always @(*) begin
		case (wr_size_r)
			3'd0:    wr_narrow_inc = 36'd1;
			3'd1:    wr_narrow_inc = 36'd2;
			3'd2:    wr_narrow_inc = 36'd4;
			3'd3:    wr_narrow_inc = 36'd8;
			default: wr_narrow_inc = 36'd16;
		endcase
	end

	wire [35:0] wr_full_inc        = (DATA_W == 64) ? 36'd8 : 36'd16;
	wire        wr_at_4k_end       = (DATA_W == 64) ?
	                                 (wr_cur_addr_r[11:3] == 9'h1FF) :
	                                 (wr_cur_addr_r[11:4] == 8'hFF);

	/* MWr RQ descriptor (PG213 128-bit DWORD-aligned) */
	wire [127:0] wr_rq_desc_w = {
		1'b0,                        /* [127]     Force ECRC */
		3'b000,                      /* [126:124] Attr */
		3'b000,                      /* [123:121] TC */
		1'b1,                        /* [120]     Requester ID Enable */
		16'd0,                       /* [119:104] Completer ID */
		8'h00,                       /* [103:96]  Tag (unused for posted MWr) */
		rp_req_id_w,                 /* [95:80]   Requester ID */
		1'b0,                        /* [79]      Poisoned */
		4'b0001,                     /* [78:75]   Memory Write (MWr) */
		{5'd0, wr_tlp_dw_cnt_r},     /* [74:64]   Dword Count (1..32) */
		{28'd0, wr_tlp_addr_r[35:2]},/* [63:2]    Address[63:2] */
		2'b00                        /* [1:0]     AT */
	};
	wire [61:0] wr_rq_tuser_w = {
		54'd0,
		wr_last_be_r,                /* [7:4] last_be */
		wr_first_be_r                /* [3:0] first_be */
	};

	function [3:0] dw_to_tkeep;
		input [5:0] rem_dw;
		begin
			if (rem_dw >= 6'd4)      dw_to_tkeep = 4'b1111;
			else if (rem_dw == 6'd3) dw_to_tkeep = 4'b0111;
			else if (rem_dw == 6'd2) dw_to_tkeep = 4'b0011;
			else                     dw_to_tkeep = 4'b0001;
		end
	endfunction

	wire [4:0] wr_next_beats = wr_buf_beats_r + 5'd1;
	wire [5:0] wr_prev_dw    = (DATA_W == 64) ? {wr_buf_beats_r, 1'b0} : {wr_buf_beats_r[3:0], 2'b00};
	wire [5:0] wr_chunk_dw   = (DATA_W == 64) ? {wr_next_beats, 1'b0} : {wr_next_beats[3:0], 2'b00};
	wire       wr_already_wlast = wr_is_last_r || (wr_pend_v_r && wr_pend_last_r);

	always @(posedge clk) begin
		if (!rst_n) begin
			wr_state_r           <= WR_IDLE;
			wr_id_r              <= {ID_W{1'b0}};
			wr_cur_addr_r        <= 36'd0;
			wr_chunk_addr_r      <= 36'd0;
			wr_tlp_addr_r        <= 36'd0;
			wr_size_r            <= 3'd0;
			wr_narrow_r          <= 1'b0;
			wr_use_narrow_data_r <= 1'b0;
			wr_is_last_r         <= 1'b0;
			wr_first_be_r        <= 4'd0;
			wr_last_be_r         <= 4'd0;
			wr_tlp_dw_cnt_r      <= 6'd0;
			wr_dw_rem_r          <= 6'd0;
			wr_buf_beats_r       <= 5'd0;
			wr_send_idx_r        <= 3'd0;
			wr_narrow_data_r     <= 128'd0;
			wr_part_data_r       <= 128'd0;
			wr_part_strb_r       <= 16'd0;
			wr_part_base_r       <= 36'd0;
			wr_pend_v_r          <= 1'b0;
			wr_pend_last_r       <= 1'b0;
			wr_to_cnt_r          <= 24'd0;
			wr_sent_on_wire_r    <= 1'b0;
			wr_err_ur_p          <= 1'b0;
			wr_err_to_p          <= 1'b0;

			s_mmio_bid           <= {ID_W{1'b0}};
			s_mmio_bresp         <= 2'b00;
			s_mmio_bvalid        <= 1'b0;

			wr_rq_tvalid         <= 1'b0;
			wr_rq_tdata          <= 128'd0;
			wr_rq_tkeep          <= 4'd0;
			wr_rq_tuser          <= 62'd0;
			wr_rq_tlast          <= 1'b0;
		end else begin
			wr_err_ur_p <= 1'b0;
			wr_err_to_p <= 1'b0;

			if (wr_rq_sop_tx_i)
				wr_sent_on_wire_r <= 1'b1;

			case (wr_state_r)
				WR_IDLE: begin
					if (s_mmio_awvalid) begin
						wr_id_r        <= s_mmio_awid;
						wr_size_r      <= s_mmio_awsize;
						wr_pend_v_r    <= 1'b0;
						wr_part_strb_r <= 16'd0;
						if (!aw_win_ok) begin
							wr_err_ur_p <= 1'b1;
							wr_state_r  <= WR_DRAIN;
						end else if ((s_mmio_awlen == 8'd0) || (s_mmio_awsize < FULL_SIZE)) begin
							wr_narrow_r   <= 1'b1;
							wr_cur_addr_r <= s_mmio_awaddr;
							wr_state_r    <= WR_NARROW_W;
						end else begin
							wr_narrow_r     <= 1'b0;
							wr_buf_beats_r  <= 5'd0;
							wr_cur_addr_r   <= (DATA_W == 64) ?
							                   {s_mmio_awaddr[35:3], 3'b000} :
							                   {s_mmio_awaddr[35:4], 4'b0000};
							wr_chunk_addr_r <= (DATA_W == 64) ?
							                   {s_mmio_awaddr[35:3], 3'b000} :
							                   {s_mmio_awaddr[35:4], 4'b0000};
							wr_state_r      <= WR_BURST_COLLECT;
						end
					end
				end

				WR_DRAIN: begin
					if (s_mmio_wvalid && s_mmio_wlast) begin
						s_mmio_bid    <= wr_id_r;
						s_mmio_bresp  <= mmio_err_slverr_i ? 2'b10 : 2'b00;
						s_mmio_bvalid <= 1'b1;
						wr_state_r    <= WR_B;
					end
				end

				WR_NARROW_W: begin
					if (s_mmio_wvalid) begin
						wr_is_last_r   <= s_mmio_wlast;
						wr_part_data_r <= w_data_ext;
						wr_part_strb_r <= w_strb_ext;
						wr_part_base_r <= (DATA_W == 64) ?
						                  {wr_cur_addr_r[35:3], 3'b000} :
						                  {wr_cur_addr_r[35:4], 4'b0000};
						wr_cur_addr_r  <= wr_cur_addr_r + wr_narrow_inc;
						wr_state_r     <= WR_PART_EMIT;
					end
				end

				/* Emit valid PCIe MWr TLP(s) for a partial or sparse beat */
				WR_PART_EMIT: begin
					if (!p_any_strb) begin
						if (wr_is_last_r) begin
							s_mmio_bid    <= wr_id_r;
							s_mmio_bresp  <= 2'b00;
							s_mmio_bvalid <= 1'b1;
							wr_state_r    <= WR_B;
						end else if (wr_narrow_r) begin
							wr_state_r <= WR_NARROW_W;
						end else begin
							wr_chunk_addr_r <= wr_cur_addr_r;
							wr_buf_beats_r  <= 5'd0;
							wr_state_r      <= WR_BURST_COLLECT;
						end
					end else begin
						wr_tlp_addr_r        <= wr_part_tlp_addr;
						wr_first_be_r        <= p_first_be;
						wr_use_narrow_data_r <= 1'b1;
						wr_sent_on_wire_r    <= 1'b0;
						wr_to_cnt_r          <= 24'd0;
						if (p_is_contig) begin
							wr_tlp_dw_cnt_r  <= {3'd0, p_dw_cnt};
							wr_last_be_r     <= p_last_be;
							wr_narrow_data_r <= p_shift_data;
							wr_part_strb_r   <= 16'd0;
						end else begin
							/* Sparse hole: emit lowest non-zero lane as 1-DW TLP, then continue */
							wr_tlp_dw_cnt_r  <= 6'd1;
							wr_last_be_r     <= 4'b0000;
							wr_narrow_data_r <= {96'd0, p_shift_data[31:0]};
							wr_part_strb_r   <= wr_part_strb_r & ~p_clear_first_mask;
						end
						wr_state_r <= WR_RQ_HDR;
					end
				end

				WR_BURST_COLLECT: begin
					if (s_mmio_wvalid) begin
						if (w_strb_all1) begin
							/* Fast path: full-strobe beat */
							if (DATA_W == 128) begin
								wr_buf_r[wr_buf_beats_r[2:0]] <= w_data_ext;
							end else begin
								if (!wr_buf_beats_r[0])
									wr_buf_r[wr_buf_beats_r[3:1]][63:0]   <= w_data_ext[63:0];
								else
									wr_buf_r[wr_buf_beats_r[3:1]][127:64] <= w_data_ext[63:0];
							end

							wr_first_be_r  <= 4'b1111;
							wr_last_be_r   <= 4'b1111;
							wr_cur_addr_r  <= wr_cur_addr_r + wr_full_inc;
							wr_buf_beats_r <= wr_next_beats;

							if (s_mmio_wlast || (wr_next_beats == MAX_CHUNK_BEATS) || wr_at_4k_end) begin
								wr_is_last_r         <= s_mmio_wlast;
								wr_tlp_addr_r        <= wr_chunk_addr_r;
								wr_tlp_dw_cnt_r      <= wr_chunk_dw;
								wr_use_narrow_data_r <= 1'b0;
								wr_pend_v_r          <= 1'b0;
								wr_sent_on_wire_r    <= 1'b0;
								wr_to_cnt_r          <= 24'd0;
								wr_state_r           <= WR_RQ_HDR;
							end
						end else if ((wr_buf_beats_r != 5'd0) && c0_ok) begin
							/* Partial trailing beat contiguous from lane 0 -> append & flush chunk */
							if (DATA_W == 128) begin
								wr_buf_r[wr_buf_beats_r[2:0]] <= w_data_ext;
							end else begin
								if (!wr_buf_beats_r[0])
									wr_buf_r[wr_buf_beats_r[3:1]][63:0]   <= w_data_ext[63:0];
								else
									wr_buf_r[wr_buf_beats_r[3:1]][127:64] <= w_data_ext[63:0];
							end

							wr_first_be_r        <= 4'b1111;
							wr_last_be_r         <= c0_lbe;
							wr_cur_addr_r        <= wr_cur_addr_r + wr_full_inc;
							wr_is_last_r         <= s_mmio_wlast;
							wr_tlp_addr_r        <= wr_chunk_addr_r;
							wr_tlp_dw_cnt_r      <= wr_prev_dw + {3'd0, c0_dw};
							wr_use_narrow_data_r <= 1'b0;
							wr_pend_v_r          <= 1'b0;
							wr_sent_on_wire_r    <= 1'b0;
							wr_to_cnt_r          <= 24'd0;
							wr_state_r           <= WR_RQ_HDR;
						end else if (wr_buf_beats_r == 5'd0) begin
							/* Leading partial beat -> emit cleanly via WR_PART_EMIT */
							wr_part_data_r  <= w_data_ext;
							wr_part_strb_r  <= w_strb_ext;
							wr_part_base_r  <= wr_cur_addr_r;
							wr_is_last_r    <= s_mmio_wlast;
							wr_cur_addr_r   <= wr_cur_addr_r + wr_full_inc;
							wr_chunk_addr_r <= wr_cur_addr_r + wr_full_inc;
							wr_pend_v_r     <= 1'b0;
							wr_state_r      <= WR_PART_EMIT;
						end else begin
							/* Non-contiguous partial beat after buffered beats -> flush buf, then emit held */
							wr_part_data_r       <= w_data_ext;
							wr_part_strb_r       <= w_strb_ext;
							wr_part_base_r       <= wr_cur_addr_r;
							wr_pend_v_r          <= 1'b1;
							wr_pend_last_r       <= s_mmio_wlast;
							wr_cur_addr_r        <= wr_cur_addr_r + wr_full_inc;
							wr_is_last_r         <= 1'b0;
							wr_tlp_addr_r        <= wr_chunk_addr_r;
							wr_tlp_dw_cnt_r      <= wr_prev_dw;
							wr_first_be_r        <= 4'b1111;
							wr_last_be_r         <= 4'b1111;
							wr_use_narrow_data_r <= 1'b0;
							wr_sent_on_wire_r    <= 1'b0;
							wr_to_cnt_r          <= 24'd0;
							wr_state_r           <= WR_RQ_HDR;
						end
					end
				end

				WR_RQ_HDR: begin
					if (!wr_rq_tvalid) begin
						if (!user_lnk_up_i) begin
							wr_err_ur_p    <= 1'b1;
							wr_part_strb_r <= 16'd0;
							wr_pend_v_r    <= 1'b0;
							if (wr_already_wlast) begin
								s_mmio_bid    <= wr_id_r;
								s_mmio_bresp  <= mmio_err_slverr_i ? 2'b10 : 2'b00;
								s_mmio_bvalid <= 1'b1;
								wr_state_r    <= WR_B;
							end else begin
								wr_state_r <= WR_DRAIN;
							end
						end else begin
							wr_rq_tvalid <= 1'b1;
							wr_rq_tdata  <= wr_rq_desc_w;
							wr_rq_tkeep  <= 4'b1111;
							wr_rq_tuser  <= wr_rq_tuser_w;
							wr_rq_tlast  <= 1'b0;
						end
					end else if (wr_rq_tready) begin
						wr_rq_tvalid  <= 1'b1;
						wr_rq_tdata   <= wr_use_narrow_data_r ? wr_narrow_data_r : wr_buf_r[3'd0];
						wr_rq_tkeep   <= dw_to_tkeep(wr_tlp_dw_cnt_r);
						wr_rq_tuser   <= 62'd0;
						wr_rq_tlast   <= (wr_tlp_dw_cnt_r <= 6'd4);
						wr_dw_rem_r   <= (wr_tlp_dw_cnt_r > 6'd4) ? (wr_tlp_dw_cnt_r - 6'd4) : 6'd0;
						wr_send_idx_r <= 3'd1;
						wr_to_cnt_r   <= 24'd0;
						wr_state_r    <= WR_RQ_DATA;
					end else if (!user_lnk_up_i || wr_to_hit) begin
						wr_rq_tvalid   <= 1'b0;
						wr_part_strb_r <= 16'd0;
						wr_pend_v_r    <= 1'b0;
						if (!user_lnk_up_i)
							wr_err_ur_p <= 1'b1;
						else
							wr_err_to_p <= 1'b1;
						if (wr_already_wlast) begin
							s_mmio_bid    <= wr_id_r;
							s_mmio_bresp  <= mmio_err_slverr_i ? 2'b10 : 2'b00;
							s_mmio_bvalid <= 1'b1;
							wr_state_r    <= WR_B;
						end else begin
							wr_state_r <= WR_DRAIN;
						end
					end else begin
						wr_to_cnt_r <= wr_to_cnt_r + 24'd1;
					end
				end

				WR_RQ_DATA: begin
					if (wr_rq_tvalid && wr_rq_tready) begin
						wr_to_cnt_r <= 24'd0;
						if (wr_rq_tlast) begin
							wr_rq_tvalid <= 1'b0;
							if (wr_part_strb_r != 16'd0) begin
								/* More sparse lanes remaining in same partial beat */
								wr_state_r <= WR_PART_EMIT;
							end else if (wr_pend_v_r) begin
								/* Emit held partial beat after buffered chunk flushed */
								wr_pend_v_r     <= 1'b0;
								wr_is_last_r    <= wr_pend_last_r;
								wr_chunk_addr_r <= wr_cur_addr_r;
								wr_buf_beats_r  <= 5'd0;
								wr_state_r      <= WR_PART_EMIT;
							end else if (wr_is_last_r) begin
								s_mmio_bid    <= wr_id_r;
								s_mmio_bresp  <= 2'b00;
								s_mmio_bvalid <= 1'b1;
								wr_state_r    <= WR_B;
							end else if (wr_narrow_r) begin
								wr_state_r <= WR_NARROW_W;
							end else begin
								wr_chunk_addr_r <= wr_cur_addr_r;
								wr_buf_beats_r  <= 5'd0;
								wr_state_r      <= WR_BURST_COLLECT;
							end
						end else begin
							wr_rq_tvalid  <= 1'b1;
							wr_rq_tdata   <= wr_buf_r[wr_send_idx_r];
							wr_rq_tkeep   <= dw_to_tkeep(wr_dw_rem_r);
							wr_rq_tuser   <= 62'd0;
							wr_rq_tlast   <= (wr_dw_rem_r <= 6'd4);
							wr_dw_rem_r   <= (wr_dw_rem_r > 6'd4) ? (wr_dw_rem_r - 6'd4) : 6'd0;
							wr_send_idx_r <= wr_send_idx_r + 3'd1;
						end
					end else if (!user_lnk_up_i || wr_to_hit) begin
						wr_rq_tvalid   <= 1'b0;
						wr_part_strb_r <= 16'd0;
						wr_pend_v_r    <= 1'b0;
						if (!user_lnk_up_i)
							wr_err_ur_p <= 1'b1;
						else
							wr_err_to_p <= 1'b1;
						if (wr_already_wlast) begin
							s_mmio_bid    <= wr_id_r;
							s_mmio_bresp  <= mmio_err_slverr_i ? 2'b10 : 2'b00;
							s_mmio_bvalid <= 1'b1;
							wr_state_r    <= WR_B;
						end else begin
							wr_state_r <= WR_DRAIN;
						end
					end else begin
						wr_to_cnt_r <= wr_to_cnt_r + 24'd1;
					end
				end

				WR_B: begin
					if (s_mmio_bvalid && s_mmio_bready) begin
						s_mmio_bvalid <= 1'b0;
						wr_state_r    <= WR_IDLE;
					end
				end

				default: wr_state_r <= WR_IDLE;
			endcase
		end
	end

	/* =========================================================================
	 * 2. Outbound Read Engine (AXI4 AR/R -> PCIe MRd on rd_rq_* + CplD on rd_rc_*)
	 * ========================================================================= */
	localparam [2:0] RD_IDLE       = 3'd0;
	localparam [2:0] RD_PREP       = 3'd1;
	localparam [2:0] RD_RQ_SEND    = 3'd2;
	localparam [2:0] RD_WAIT_RC    = 3'd3;
	localparam [2:0] RD_ERR_FILL   = 3'd4;
	localparam [2:0] RD_WAIT_RLAST = 3'd5;

	reg [2:0]      rd_state_r;
	reg [ID_W-1:0] rd_id_r;
	reg [35:0]     rd_cur_addr_r;
	reg [35:0]     rd_next_addr_r;
	reg [35:0]     rd_tlp_addr_r;
	reg [2:0]      rd_size_r;
	reg            rd_narrow_r;
	reg [8:0]      rd_beats_rem_r;       /* total AXI R beats remaining (0..256) */
	reg [4:0]      rd_chunk_beats_rem_r; /* AXI R beats remaining in this MRd chunk */
	reg [5:0]      rd_tlp_dw_cnt_r;      /* DWords requested in this MRd (1..32) */
	reg [5:0]      rd_req_dw_rem_r;      /* DWords not yet received from RC */
	reg [3:0]      rd_first_be_r;
	reg [3:0]      rd_last_be_r;
	reg [31:0]     rd_tag_in_use_r;      /* Tag pool 0x20..0x3F lifetime bitmap */
	reg [4:0]      rd_tag_rr_r;          /* Rotating preferred tag index (0..31) */
	reg [4:0]      rd_tag_idx_r;         /* Active tag index -> PCIe tag {3'b001, idx} */
	reg            rd_sent_on_wire_r;
	reg [23:0]     rd_to_cnt_r;
	reg            rd_rc_in_pkt_r;
	reg            rd_rc_match_r;
	reg [10:0]     rd_cpl_dw_rem_r;      /* DWs remaining in current RC CplD TLP */
	reg            rd_err_ur_p;
	reg            rd_err_to_p;

	/* 8-DW circular lane-aligning completion queue */
	reg [31:0]     rd_dw_q [0:7];
	reg [2:0]      rd_q_rd_ptr;
	reg [2:0]      rd_q_wr_ptr;
	reg [3:0]      rd_q_cnt;

	assign s_mmio_arready = (rd_state_r == RD_IDLE);

	/* Drain stale completions in all non-wait states; apply clean backpressure in RD_WAIT_RC */
	assign rd_rc_tready = (rd_state_r == RD_WAIT_RC) ? (rd_q_cnt <= 4'd4) : 1'b1;

	/* Rotating free-tag allocator over 0x20..0x3F (6-bit safe; never reuses live tag) */
	reg       rd_free_tag_found;
	reg [4:0] rd_free_tag_idx;
	reg [5:0] rti;
	reg [4:0] rcand_tag;
	always @(*) begin
		rd_free_tag_found = 1'b0;
		rd_free_tag_idx   = rd_tag_rr_r;
		rcand_tag         = 5'd0;
		for (rti = 6'd0; rti < 6'd32; rti = rti + 6'd1) begin
			rcand_tag = rd_tag_rr_r + rti[4:0];
			if (!rd_free_tag_found && !rd_tag_in_use_r[rcand_tag]) begin
				rd_free_tag_found = 1'b1;
				rd_free_tag_idx   = rcand_tag;
			end
		end
	end

	/* Global RC packet tracking & tag release (runs in ALL states) */
	wire        rd_rc_any_fire    = rd_rc_tvalid && rd_rc_tready;
	wire        rd_rc_beat0_w     = rd_rc_any_fire && !rd_rc_in_pkt_r;
	wire        rd_rc_tag_mmio_w  = (rd_rc_tdata[71:69] == 3'b001);
	wire [4:0]  rd_rc_tag_idx_w   = rd_rc_tdata[68:64];
	wire        rd_rc_req_term_w  = rd_rc_tdata[30] || (rd_rc_tdata[15:12] != 4'd0) ||
	                                (rd_rc_tdata[45:43] != 3'b000);
	wire [31:0] rd_tag_free_mask  = (rd_rc_beat0_w && rd_rc_tag_mmio_w && rd_rc_req_term_w) ?
	                                (32'd1 << rd_rc_tag_idx_w) : 32'd0;
	wire [31:0] rd_tag_alloc_mask = rd_rq_sop_tx_i ? (32'd1 << rd_tag_idx_r) : 32'd0;

	/* Chunk preparation combinational logic (container-clamped for unaligned AXI reads) */
	reg [35:0] prep_narrow_next;
	reg [5:0]  prep_narrow_dw;
	reg [3:0]  prep_narrow_fbe;
	reg [3:0]  prep_narrow_lbe;
	reg [4:0]  prep_burst_beats;

	wire [9:0] beats_to_4k_w = (DATA_W == 64) ?
	                           (10'd512 - {1'b0, rd_cur_addr_r[11:3]}) :
	                           ({1'b0, 9'd256 - {1'b0, rd_cur_addr_r[11:4]}});

	wire [3:0] fbe_from_off = (4'b1111 << rd_cur_addr_r[1:0]);

	always @(*) begin
		case (rd_size_r)
			3'd0: begin
				prep_narrow_next = rd_cur_addr_r + 36'd1;
				prep_narrow_dw   = 6'd1;
				prep_narrow_fbe  = (4'b0001 << rd_cur_addr_r[1:0]);
				prep_narrow_lbe  = 4'b0000;
			end
			3'd1: begin
				prep_narrow_next = {rd_cur_addr_r[35:1], 1'b0} + 36'd2;
				prep_narrow_dw   = 6'd1;
				prep_narrow_fbe  = rd_cur_addr_r[1] ?
				                   (rd_cur_addr_r[0] ? 4'b1000 : 4'b1100) :
				                   (rd_cur_addr_r[0] ? 4'b0010 : 4'b0011);
				prep_narrow_lbe  = 4'b0000;
			end
			3'd2: begin
				prep_narrow_next = {rd_cur_addr_r[35:2], 2'b00} + 36'd4;
				prep_narrow_dw   = 6'd1;
				prep_narrow_fbe  = fbe_from_off;
				prep_narrow_lbe  = 4'b0000;
			end
			3'd3: begin
				prep_narrow_next = {rd_cur_addr_r[35:3], 3'b000} + 36'd8;
				prep_narrow_dw   = rd_cur_addr_r[2] ? 6'd1 : 6'd2;
				prep_narrow_fbe  = fbe_from_off;
				prep_narrow_lbe  = rd_cur_addr_r[2] ? 4'b0000 : 4'b1111;
			end
			default: begin
				prep_narrow_next = {rd_cur_addr_r[35:4], 4'b0000} + 36'd16;
				prep_narrow_dw   = 6'd4 - {4'd0, rd_cur_addr_r[3:2]};
				prep_narrow_fbe  = fbe_from_off;
				prep_narrow_lbe  = (rd_cur_addr_r[3:2] == 2'd3) ? 4'b0000 : 4'b1111;
			end
		endcase

		/* Limit burst chunk to min(rd_beats_rem_r, MAX_CHUNK_BEATS, beats_to_4k_w) */
		if (rd_beats_rem_r < {4'd0, MAX_CHUNK_BEATS})
			prep_burst_beats = rd_beats_rem_r[4:0];
		else
			prep_burst_beats = MAX_CHUNK_BEATS;

		if (beats_to_4k_w < {5'd0, prep_burst_beats})
			prep_burst_beats = beats_to_4k_w[4:0];
	end

	wire [1:0]  prep_start_lane = rd_narrow_r ?
	                              ((DATA_W == 64) ? {1'b0, rd_cur_addr_r[2]} : rd_cur_addr_r[3:2]) :
	                              2'd0;
	wire [5:0]  prep_burst_dw   = (DATA_W == 64) ? {prep_burst_beats, 1'b0} : {prep_burst_beats[3:0], 2'b00};
	wire [35:0] prep_burst_inc  = (DATA_W == 64) ? {28'd0, prep_burst_beats, 3'b000} : {27'd0, prep_burst_beats, 4'b0000};
	wire        ar_unaligned_w  = (DATA_W == 64) ? (s_mmio_araddr[2:0] != 3'd0) : (s_mmio_araddr[3:0] != 4'd0);

	/* MRd RQ descriptor (PG213 128-bit DWORD-aligned) */
	wire [127:0] rd_rq_desc_w = {
		1'b0,                        /* [127]     Force ECRC */
		3'b000,                      /* [126:124] Attr */
		3'b000,                      /* [123:121] TC */
		1'b1,                        /* [120]     Requester ID Enable */
		16'd0,                       /* [119:104] Completer ID */
		{3'b001, rd_tag_idx_r},      /* [103:96]  Tag (MMIO pool 0x20..0x3F) */
		rp_req_id_w,                 /* [95:80]   Requester ID */
		1'b0,                        /* [79]      Poisoned */
		4'b0000,                     /* [78:75]   Memory Read (MRd) */
		{5'd0, rd_tlp_dw_cnt_r},     /* [74:64]   Dword Count */
		{28'd0, rd_tlp_addr_r[35:2]},/* [63:2]    Address[63:2] */
		2'b00                        /* [1:0]     AT */
	};
	wire [61:0] rd_rq_tuser_w = {
		54'd0,
		rd_last_be_r,                /* [7:4] last_be */
		rd_first_be_r                /* [3:0] first_be */
	};

	/* Queue push & pop combinational logic during RD_WAIT_RC */
	wire rd_rc_fire  = (rd_state_r == RD_WAIT_RC) && rd_rc_any_fire;
	wire rc_b0_match = rd_rc_fire && !rd_rc_in_pkt_r &&
	                   (rd_rc_tdata[71:64] == {3'b001, rd_tag_idx_r});
	wire rc_b0_ok    = rc_b0_match &&
	                   (rd_rc_tdata[45:43] == 3'b000) &&
	                   (rd_rc_tdata[15:12] == 4'd0) &&
	                   !rd_rc_tuser[42] &&
	                   (rd_rc_tdata[42:32] != 11'd0);
	wire rc_b0_err   = rc_b0_match && !rc_b0_ok;
	wire rc_bk_ok    = rd_rc_fire && rd_rc_in_pkt_r && rd_rc_match_r && !rd_rc_tuser[42];
	wire rc_bk_disc  = rd_rc_fire && rd_rc_in_pkt_r && rd_rc_match_r && rd_rc_tuser[42];

	wire rd_to_hit   = (rd_to_cnt_r >= cpl_timeout_cycles_i);
	assign rd_rq_cancel_o = (rd_state_r == RD_WAIT_RC) && !rd_sent_on_wire_r &&
	                        (rd_req_dw_rem_r != 6'd0) && !rc_b0_ok && !rc_b0_err &&
	                        (rd_to_hit || !user_lnk_up_i);

	wire [2:0] rc_push_n_raw = (rd_cpl_dw_rem_r >= 11'd4) ? 3'd4 : rd_cpl_dw_rem_r[2:0];
	wire [2:0] rc_push_n     = rc_b0_ok ? 3'd1 : (rc_bk_ok ? rc_push_n_raw : 3'd0);

	wire       axi_r_accept  = !s_mmio_rvalid || s_mmio_rready;
	wire       rd_can_pop    = (rd_state_r == RD_WAIT_RC) && axi_r_accept &&
	                           (rd_chunk_beats_rem_r != 5'd0) &&
	                           ((rd_q_cnt >= BEATS_DW[3:0]) ||
	                            ((rd_req_dw_rem_r == 6'd0) && !rd_rc_in_pkt_r && (rd_q_cnt != 4'd0)));
	wire [3:0] rd_pop_n      = rd_can_pop ?
	                           ((rd_q_cnt >= BEATS_DW[3:0]) ? BEATS_DW[3:0] : rd_q_cnt) :
	                           4'd0;

	/* Queue read/write slots */
	wire [2:0] rp0 = rd_q_rd_ptr;
	wire [2:0] rp1 = rd_q_rd_ptr + 3'd1;
	wire [2:0] rp2 = rd_q_rd_ptr + 3'd2;
	wire [2:0] rp3 = rd_q_rd_ptr + 3'd3;

	wire [2:0] wp0 = rd_q_wr_ptr;
	wire [2:0] wp1 = rd_q_wr_ptr + 3'd1;
	wire [2:0] wp2 = rd_q_wr_ptr + 3'd2;
	wire [2:0] wp3 = rd_q_wr_ptr + 3'd3;

	wire [DATA_W-1:0] pop_rdata_w;
	generate
		if (DATA_W == 128) begin : gen_pop128
			assign pop_rdata_w = {
				(rd_q_cnt >= 4'd4) ? rd_dw_q[rp3] : 32'd0,
				(rd_q_cnt >= 4'd3) ? rd_dw_q[rp2] : 32'd0,
				(rd_q_cnt >= 4'd2) ? rd_dw_q[rp1] : 32'd0,
				rd_dw_q[rp0]
			};
		end else begin : gen_pop64
			assign pop_rdata_w = {
				(rd_q_cnt >= 4'd2) ? rd_dw_q[rp1] : 32'd0,
				rd_dw_q[rp0]
			};
		end
	endgenerate

	always @(posedge clk) begin
		if (!rst_n) begin
			rd_state_r           <= RD_IDLE;
			rd_id_r              <= {ID_W{1'b0}};
			rd_cur_addr_r        <= 36'd0;
			rd_next_addr_r       <= 36'd0;
			rd_tlp_addr_r        <= 36'd0;
			rd_size_r            <= 3'd0;
			rd_narrow_r          <= 1'b0;
			rd_beats_rem_r       <= 9'd0;
			rd_chunk_beats_rem_r <= 5'd0;
			rd_tlp_dw_cnt_r      <= 6'd0;
			rd_req_dw_rem_r      <= 6'd0;
			rd_first_be_r        <= 4'd0;
			rd_last_be_r         <= 4'd0;
			rd_tag_in_use_r      <= 32'd0;
			rd_tag_rr_r          <= 5'd0;
			rd_tag_idx_r         <= 5'd0;
			rd_sent_on_wire_r    <= 1'b0;
			rd_to_cnt_r          <= 24'd0;
			rd_rc_in_pkt_r       <= 1'b0;
			rd_rc_match_r        <= 1'b0;
			rd_cpl_dw_rem_r      <= 11'd0;
			rd_err_ur_p          <= 1'b0;
			rd_err_to_p          <= 1'b0;
			err_mmio_ca_o        <= 1'b0;

			rd_q_rd_ptr          <= 3'd0;
			rd_q_wr_ptr          <= 3'd0;
			rd_q_cnt             <= 4'd0;

			s_mmio_rid           <= {ID_W{1'b0}};
			s_mmio_rdata         <= {DATA_W{1'b0}};
			s_mmio_rresp         <= 2'b00;
			s_mmio_rlast         <= 1'b0;
			s_mmio_rvalid        <= 1'b0;

			rd_rq_tvalid         <= 1'b0;
			rd_rq_tdata          <= 128'd0;
			rd_rq_tkeep          <= 4'd0;
			rd_rq_tuser          <= 62'd0;
			rd_rq_tlast          <= 1'b0;
		end else begin
			rd_err_ur_p   <= 1'b0;
			rd_err_to_p   <= 1'b0;
			err_mmio_ca_o <= 1'b0;

			/* Global tag lifetime & RC packet-boundary tracking (ALL states) */
			rd_tag_in_use_r <= (rd_tag_in_use_r & ~rd_tag_free_mask) | rd_tag_alloc_mask;
			if (rd_rq_sop_tx_i)
				rd_sent_on_wire_r <= 1'b1;

			if (rd_rc_any_fire) begin
				if (!rd_rc_in_pkt_r) begin
					if (!rd_rc_tlast) begin
						rd_rc_in_pkt_r <= 1'b1;
						rd_rc_match_r  <= rc_b0_ok;
					end
				end else if (rd_rc_tlast) begin
					rd_rc_in_pkt_r <= 1'b0;
					rd_rc_match_r  <= 1'b0;
				end
			end

			if (s_mmio_rvalid && s_mmio_rready)
				s_mmio_rvalid <= 1'b0;

			case (rd_state_r)
				RD_IDLE: begin
					if (s_mmio_arvalid) begin
						rd_id_r        <= s_mmio_arid;
						rd_size_r      <= s_mmio_arsize;
						rd_cur_addr_r  <= s_mmio_araddr;
						rd_beats_rem_r <= {1'b0, s_mmio_arlen} + 9'd1;
						rd_to_cnt_r    <= 24'd0;
						if (!ar_win_ok) begin
							rd_err_ur_p <= 1'b1;
							rd_state_r  <= RD_ERR_FILL;
						end else begin
							rd_narrow_r <= (s_mmio_arlen == 8'd0) ||
							               (s_mmio_arsize < FULL_SIZE) ||
							               ar_unaligned_w;
							rd_state_r  <= RD_PREP;
						end
					end
				end

				RD_PREP: begin
					if (!user_lnk_up_i) begin
						rd_err_ur_p <= 1'b1;
						rd_state_r  <= RD_ERR_FILL;
					end else if (rd_free_tag_found) begin
						rd_tag_idx_r      <= rd_free_tag_idx;
						rd_tag_rr_r       <= rd_free_tag_idx + 5'd1;
						rd_sent_on_wire_r <= 1'b0;
						rd_to_cnt_r       <= 24'd0;

						rd_q_rd_ptr       <= 3'd0;
						rd_q_wr_ptr       <= {1'b0, prep_start_lane};
						rd_q_cnt          <= {2'b00, prep_start_lane};
						rd_dw_q[0]        <= 32'd0;
						rd_dw_q[1]        <= 32'd0;
						rd_dw_q[2]        <= 32'd0;

						if (rd_narrow_r) begin
							rd_chunk_beats_rem_r <= 5'd1;
							rd_tlp_dw_cnt_r      <= prep_narrow_dw;
							rd_req_dw_rem_r      <= prep_narrow_dw;
							rd_first_be_r        <= prep_narrow_fbe;
							rd_last_be_r         <= prep_narrow_lbe;
							rd_tlp_addr_r        <= {rd_cur_addr_r[35:2], 2'b00};
							rd_next_addr_r       <= prep_narrow_next;
						end else begin
							rd_chunk_beats_rem_r <= prep_burst_beats;
							rd_tlp_dw_cnt_r      <= prep_burst_dw;
							rd_req_dw_rem_r      <= prep_burst_dw;
							rd_first_be_r        <= 4'b1111;
							rd_last_be_r         <= 4'b1111;
							rd_tlp_addr_r        <= (DATA_W == 64) ?
							                        {rd_cur_addr_r[35:3], 3'b000} :
							                        {rd_cur_addr_r[35:4], 4'b0000};
							rd_next_addr_r       <= rd_cur_addr_r + prep_burst_inc;
						end
						rd_state_r <= RD_RQ_SEND;
					end else if (rd_to_hit) begin
						rd_err_to_p <= 1'b1;
						rd_state_r  <= RD_ERR_FILL;
					end else begin
						rd_to_cnt_r <= rd_to_cnt_r + 24'd1;
					end
				end

				RD_RQ_SEND: begin
					if (!rd_rq_tvalid) begin
						if (!user_lnk_up_i) begin
							rd_err_ur_p <= 1'b1;
							rd_state_r  <= RD_ERR_FILL;
						end else begin
							rd_rq_tvalid <= 1'b1;
							rd_rq_tdata  <= rd_rq_desc_w;
							rd_rq_tkeep  <= 4'b1111;
							rd_rq_tuser  <= rd_rq_tuser_w;
							rd_rq_tlast  <= 1'b1;
						end
					end else if (rd_rq_tready) begin
						rd_rq_tvalid <= 1'b0;
						rd_to_cnt_r  <= 24'd0;
						rd_state_r   <= RD_WAIT_RC;
					end else if (!user_lnk_up_i) begin
						rd_rq_tvalid <= 1'b0;
						rd_err_ur_p  <= 1'b1;
						rd_state_r   <= RD_ERR_FILL;
					end else if (rd_to_hit) begin
						rd_rq_tvalid <= 1'b0;
						rd_err_to_p  <= 1'b1;
						rd_state_r   <= RD_ERR_FILL;
					end else begin
						rd_to_cnt_r <= rd_to_cnt_r + 24'd1;
					end
				end

				RD_WAIT_RC: begin
					/* 1. Push incoming matching RC data into 8-DW circular queue */
					if (rc_b0_ok) begin
						rd_dw_q[wp0]    <= rd_rc_tdata[127:96];
						rd_cpl_dw_rem_r <= rd_rc_tdata[42:32] - 11'd1;
						rd_req_dw_rem_r <= (rd_req_dw_rem_r > 6'd1) ? (rd_req_dw_rem_r - 6'd1) : 6'd0;
						rd_to_cnt_r     <= 24'd0;
					end else if (rc_bk_ok) begin
						if (rc_push_n_raw >= 3'd1) rd_dw_q[wp0] <= rd_rc_tdata[31:0];
						if (rc_push_n_raw >= 3'd2) rd_dw_q[wp1] <= rd_rc_tdata[63:32];
						if (rc_push_n_raw >= 3'd3) rd_dw_q[wp2] <= rd_rc_tdata[95:64];
						if (rc_push_n_raw >= 3'd4) rd_dw_q[wp3] <= rd_rc_tdata[127:96];
						rd_cpl_dw_rem_r <= rd_cpl_dw_rem_r - {8'd0, rc_push_n_raw};
						rd_req_dw_rem_r <= (rd_req_dw_rem_r > {3'd0, rc_push_n_raw}) ?
						                   (rd_req_dw_rem_r - {3'd0, rc_push_n_raw}) : 6'd0;
						rd_to_cnt_r     <= 24'd0;
					end

					/* Update queue pointers & occupancy atomically for simultaneous push/pop */
					rd_q_wr_ptr <= rd_q_wr_ptr + rc_push_n;
					rd_q_rd_ptr <= rd_q_rd_ptr + rd_pop_n[2:0];
					rd_q_cnt    <= rd_q_cnt + {1'b0, rc_push_n} - rd_pop_n;

					/* 2. Emit AXI4 R beat from circular queue */
					if (rd_can_pop) begin
						s_mmio_rvalid        <= 1'b1;
						s_mmio_rid           <= rd_id_r;
						s_mmio_rdata         <= pop_rdata_w;
						s_mmio_rresp         <= 2'b00;
						s_mmio_rlast         <= (rd_beats_rem_r == 9'd1);
						rd_beats_rem_r       <= rd_beats_rem_r - 9'd1;
						rd_chunk_beats_rem_r <= rd_chunk_beats_rem_r - 5'd1;
					end

					/* 3. Error / Link-down / Timeout / Chunk Completion transitions */
					if (rc_b0_err) begin
						if (rd_rc_tdata[45:43] == 3'b001)
							rd_err_ur_p <= 1'b1;
						else if (rd_rc_tdata[15:12] == 4'b1001)
							rd_err_to_p <= 1'b1;
						else
							err_mmio_ca_o <= 1'b1;
						rd_state_r <= RD_ERR_FILL;
					end else if (rc_bk_disc) begin
						err_mmio_ca_o <= 1'b1;
						rd_state_r    <= RD_ERR_FILL;
					end else if (rd_can_pop && (rd_chunk_beats_rem_r == 5'd1)) begin
						if (rd_beats_rem_r == 9'd1) begin
							rd_state_r <= RD_WAIT_RLAST;
						end else begin
							rd_cur_addr_r <= rd_next_addr_r;
							/* After an unaligned beat 0, remaining FULL_SIZE beats are aligned */
							rd_narrow_r   <= (rd_beats_rem_r == 9'd2) || (rd_size_r < FULL_SIZE);
							rd_to_cnt_r   <= 24'd0;
							rd_state_r    <= RD_PREP;
						end
					end else if ((rd_req_dw_rem_r != 6'd0) && !rc_b0_ok && !rc_bk_ok) begin
						if (!user_lnk_up_i) begin
							rd_err_ur_p <= 1'b1;
							rd_state_r  <= RD_ERR_FILL;
						end else if (rd_to_hit) begin
							rd_err_to_p <= 1'b1;
							rd_state_r  <= RD_ERR_FILL;
						end else begin
							rd_to_cnt_r <= rd_to_cnt_r + 24'd1;
						end
					end
				end

				RD_ERR_FILL: begin
					if (rd_beats_rem_r == 9'd0) begin
						rd_state_r <= RD_WAIT_RLAST;
					end else if (axi_r_accept) begin
						s_mmio_rvalid  <= 1'b1;
						s_mmio_rid     <= rd_id_r;
						s_mmio_rdata   <= {DATA_W{1'b1}};
						s_mmio_rresp   <= mmio_err_slverr_i ? 2'b10 : 2'b00;
						s_mmio_rlast   <= (rd_beats_rem_r == 9'd1);
						rd_beats_rem_r <= rd_beats_rem_r - 9'd1;
						if (rd_beats_rem_r == 9'd1)
							rd_state_r <= RD_WAIT_RLAST;
					end
				end

				RD_WAIT_RLAST: begin
					if (!s_mmio_rvalid || s_mmio_rready)
						rd_state_r <= RD_IDLE;
				end

				default: rd_state_r <= RD_IDLE;
			endcase
		end
	end

	always @(*) begin
		err_mmio_ur_o = wr_err_ur_p || rd_err_ur_p;
		err_mmio_to_o = wr_err_to_p || rd_err_to_p;
	end

	wire unused_ok = &{1'b0, s_mmio_awburst, s_mmio_arburst,
	                   rd_rc_tkeep, rd_rc_tuser[74:43], rd_rc_tuser[41:0],
	                   rd_rc_tdata[95:72], rd_rc_tdata[63:46],
	                   rd_rc_tdata[31], rd_rc_tdata[29:16], rd_rc_tdata[11:0],
	                   rd_tlp_addr_r[1:0], wr_tlp_addr_r[1:0], wr_part_base_r[2:0],
	                   rp2, rp3};

endmodule

`default_nettype wire
