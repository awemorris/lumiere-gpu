/*
 * Moonphaser SoC v1 — 2:1 256-bit AXI4 DDR4 Mux + Clean SoC Reset Gate
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_jtag_ddr_mux:
 *   Clean transaction-boundary 2:1 256-bit AXI4 multiplexer between the SoC
 *   memory crossbar (S0) and the JTAG debug master (S1), driving DDR4 MIG (M).
 *   When soc_rst_req_i is asserted (cpu_hold_rst = 1):
 *     1. Stops granting new S0 transactions immediately.
 *     2. Waits for any in-flight S0 read/write burst to complete (if S0 stalls
 *        mid-write for > 64 cycles, pads remaining W beats with wstrb=0 so MIG
 *        never hangs).
 *     3. Asserts soc_rst_n_o = 0 to cleanly reset u_cpu + u_cpu_cdc + u_xbar
 *        while keeping u_mig, u_jtag_dbg, and u_uart0 alive.
 *   Instantiated only when ENABLE_JTAG_DEBUG == 1.
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_jtag_ddr_mux (
	input  wire         clk,
	input  wire         rst_n,

	/* Active-high reset request for SoC CPU+CDC+XBAR domain (from cpu_hold_rst) */
	input  wire         soc_rst_req_i,
	output reg          soc_rst_n_o,

	/* S0: SoC Memory Crossbar (u_xbar.m_ddr_*) */
	input  wire [3:0]   s0_awid,
	input  wire [29:0]  s0_awaddr,
	input  wire [7:0]   s0_awlen,
	input  wire [2:0]   s0_awsize,
	input  wire [1:0]   s0_awburst,
	input  wire [3:0]   s0_awcache,
	input  wire [2:0]   s0_awprot,
	input  wire         s0_awvalid,
	output wire         s0_awready,
	input  wire [255:0] s0_wdata,
	input  wire [31:0]  s0_wstrb,
	input  wire         s0_wlast,
	input  wire         s0_wvalid,
	output wire         s0_wready,
	output wire [3:0]   s0_bid,
	output wire [1:0]   s0_bresp,
	output wire         s0_bvalid,
	input  wire         s0_bready,
	input  wire [3:0]   s0_arid,
	input  wire [29:0]  s0_araddr,
	input  wire [7:0]   s0_arlen,
	input  wire [2:0]   s0_arsize,
	input  wire [1:0]   s0_arburst,
	input  wire [3:0]   s0_arcache,
	input  wire [2:0]   s0_arprot,
	input  wire         s0_arvalid,
	output wire         s0_arready,
	output wire [3:0]   s0_rid,
	output wire [255:0] s0_rdata,
	output wire [1:0]   s0_rresp,
	output wire         s0_rlast,
	output wire         s0_rvalid,
	input  wire         s0_rready,

	/* S1: JTAG Debug Master (u_jtag_dbg.m_ddr_*) */
	input  wire [3:0]   s1_awid,
	input  wire [29:0]  s1_awaddr,
	input  wire [7:0]   s1_awlen,
	input  wire [2:0]   s1_awsize,
	input  wire [1:0]   s1_awburst,
	input  wire [3:0]   s1_awcache,
	input  wire [2:0]   s1_awprot,
	input  wire         s1_awvalid,
	output wire         s1_awready,
	input  wire [255:0] s1_wdata,
	input  wire [31:0]  s1_wstrb,
	input  wire         s1_wlast,
	input  wire         s1_wvalid,
	output wire         s1_wready,
	output wire [3:0]   s1_bid,
	output wire [1:0]   s1_bresp,
	output wire         s1_bvalid,
	input  wire         s1_bready,
	input  wire [3:0]   s1_arid,
	input  wire [29:0]  s1_araddr,
	input  wire [7:0]   s1_arlen,
	input  wire [2:0]   s1_arsize,
	input  wire [1:0]   s1_arburst,
	input  wire [3:0]   s1_arcache,
	input  wire [2:0]   s1_arprot,
	input  wire         s1_arvalid,
	output wire         s1_arready,
	output wire [3:0]   s1_rid,
	output wire [255:0] s1_rdata,
	output wire [1:0]   s1_rresp,
	output wire         s1_rlast,
	output wire         s1_rvalid,
	input  wire         s1_rready,

	/* M: DDR4 MIG (u_mig.s_*) */
	output wire [3:0]   m_awid,
	output wire [29:0]  m_awaddr,
	output wire [7:0]   m_awlen,
	output wire [2:0]   m_awsize,
	output wire [1:0]   m_awburst,
	output wire [3:0]   m_awcache,
	output wire [2:0]   m_awprot,
	output wire         m_awvalid,
	input  wire         m_awready,
	output wire [255:0] m_wdata,
	output wire [31:0]  m_wstrb,
	output wire         m_wlast,
	output wire         m_wvalid,
	input  wire         m_wready,
	input  wire [3:0]   m_bid,
	input  wire [1:0]   m_bresp,
	input  wire         m_bvalid,
	output wire         m_bready,
	output wire [3:0]   m_arid,
	output wire [29:0]  m_araddr,
	output wire [7:0]   m_arlen,
	output wire [2:0]   m_arsize,
	output wire [1:0]   m_arburst,
	output wire [3:0]   m_arcache,
	output wire [2:0]   m_arprot,
	output wire         m_arvalid,
	input  wire         m_arready,
	input  wire [3:0]   m_rid,
	input  wire [255:0] m_rdata,
	input  wire [1:0]   m_rresp,
	input  wire         m_rlast,
	input  wire         m_rvalid,
	output wire         m_rready
);
	/* Latch halt request until soc_rst_n_o has asserted 0 for >= 4 cycles */
	reg       soc_rst_latched;
	reg [1:0] rst_min_cnt;
	wire      rst_pend = soc_rst_req_i || soc_rst_latched;

	/* Gate S0 grants whenever reset is requested, latched, or active */
	wire s0_en = !rst_pend && soc_rst_n_o;

	/* --------------------------------------------------------------------
	 * Write Channel Arbiter (1 transaction in flight + S0 stall pad/drain)
	 * -------------------------------------------------------------------- */
	localparam [1:0] W_IDLE = 2'd0;
	localparam [1:0] W_ADDR = 2'd1;
	localparam [1:0] W_DATA = 2'd2;
	localparam [1:0] W_RESP = 2'd3;

	reg [1:0] w_state;
	reg       w_sel;       /* 0 = S0 (SoC), 1 = S1 (JTAG) */
	reg       w_prio;      /* round-robin tie-breaker */
	reg [7:0] w_beats_rem; /* remaining W beats for S0 pad/drain */
	reg [6:0] w_stall_cnt;
	reg       w_pad_mode;

	wire s0_wr_active = (w_state != W_IDLE) && !w_sel;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			w_state     <= W_IDLE;
			w_sel       <= 1'b0;
			w_prio      <= 1'b0;
			w_beats_rem <= 8'd0;
			w_stall_cnt <= 7'd0;
			w_pad_mode  <= 1'b0;
		end else begin
			case (w_state)
			W_IDLE: begin
				w_pad_mode  <= 1'b0;
				w_stall_cnt <= 7'd0;
				if ((s0_en && s0_awvalid) && s1_awvalid) begin
					w_sel   <= w_prio;
					w_prio  <= !w_prio;
					w_state <= W_ADDR;
				end else if (s1_awvalid) begin
					w_sel   <= 1'b1;
					w_prio  <= 1'b0;
					w_state <= W_ADDR;
				end else if (s0_en && s0_awvalid) begin
					w_sel   <= 1'b0;
					w_prio  <= 1'b1;
					w_state <= W_ADDR;
				end
			end
			W_ADDR: begin
				if (m_awvalid && m_awready) begin
					w_beats_rem <= m_awlen;
					w_stall_cnt <= 7'd0;
					w_pad_mode  <= 1'b0;
					w_state     <= W_DATA;
				end
			end
			W_DATA: begin
				if (m_wvalid && m_wready) begin
					w_stall_cnt <= 7'd0;
					if (m_wlast)
						w_state <= W_RESP;
					else if (w_beats_rem != 8'd0)
						w_beats_rem <= w_beats_rem - 8'd1;
				end else if (!w_sel && !s0_wvalid && rst_pend && !w_pad_mode) begin
					if (w_stall_cnt == 7'd64)
						w_pad_mode <= 1'b1;
					else
						w_stall_cnt <= w_stall_cnt + 7'd1;
				end else if (s0_wvalid) begin
					w_stall_cnt <= 7'd0;
				end
			end
			default: begin /* W_RESP */
				if (m_bvalid && m_bready) begin
					w_pad_mode <= 1'b0;
					w_state    <= W_IDLE;
				end
			end
			endcase
		end
	end

	assign m_awid     = w_sel ? s1_awid    : s0_awid;
	assign m_awaddr   = w_sel ? s1_awaddr  : s0_awaddr;
	assign m_awlen    = w_sel ? s1_awlen   : s0_awlen;
	assign m_awsize   = w_sel ? s1_awsize  : s0_awsize;
	assign m_awburst  = w_sel ? s1_awburst : s0_awburst;
	assign m_awcache  = w_sel ? s1_awcache : s0_awcache;
	assign m_awprot   = w_sel ? s1_awprot  : s0_awprot;
	assign m_awvalid  = (w_state == W_ADDR) && (w_sel ? s1_awvalid : s0_awvalid);
	assign s0_awready = (w_state == W_ADDR) && !w_sel && m_awready;
	assign s1_awready = (w_state == W_ADDR) &&  w_sel && m_awready;

	assign m_wdata    = w_sel ? s1_wdata  : (w_pad_mode ? 256'd0 : s0_wdata);
	assign m_wstrb    = w_sel ? s1_wstrb  : (w_pad_mode ? 32'd0  : s0_wstrb);
	assign m_wlast    = w_sel ? s1_wlast  : (w_pad_mode ? (w_beats_rem == 8'd0) : s0_wlast);
	assign m_wvalid   = (w_state == W_DATA) && (w_sel ? s1_wvalid : (w_pad_mode || s0_wvalid));
	assign s0_wready  = (w_state == W_DATA) && !w_sel && !w_pad_mode && m_wready;
	assign s1_wready  = (w_state == W_DATA) &&  w_sel && m_wready;

	assign s0_bid     = m_bid;
	assign s0_bresp   = m_bresp;
	assign s0_bvalid  = (w_state == W_RESP) && !w_sel && !w_pad_mode && m_bvalid;
	assign s1_bid     = m_bid;
	assign s1_bresp   = m_bresp;
	assign s1_bvalid  = (w_state == W_RESP) &&  w_sel && m_bvalid;
	assign m_bready   = (w_state == W_RESP) && (w_sel ? s1_bready : (w_pad_mode || s0_bready));

	/* --------------------------------------------------------------------
	 * Read Channel Arbiter (1 transaction in flight + S0 drain on reset)
	 * -------------------------------------------------------------------- */
	localparam [1:0] R_IDLE = 2'd0;
	localparam [1:0] R_ADDR = 2'd1;
	localparam [1:0] R_DATA = 2'd2;

	reg [1:0] r_state;
	reg       r_sel;
	reg       r_prio;

	wire s0_rd_active = (r_state != R_IDLE) && !r_sel;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_state <= R_IDLE;
			r_sel   <= 1'b0;
			r_prio  <= 1'b0;
		end else begin
			case (r_state)
			R_IDLE: begin
				if ((s0_en && s0_arvalid) && s1_arvalid) begin
					r_sel   <= r_prio;
					r_prio  <= !r_prio;
					r_state <= R_ADDR;
				end else if (s1_arvalid) begin
					r_sel   <= 1'b1;
					r_prio  <= 1'b0;
					r_state <= R_ADDR;
				end else if (s0_en && s0_arvalid) begin
					r_sel   <= 1'b0;
					r_prio  <= 1'b1;
					r_state <= R_ADDR;
				end
			end
			R_ADDR: begin
				if (m_arvalid && m_arready)
					r_state <= R_DATA;
			end
			default: begin /* R_DATA */
				if (m_rvalid && m_rready && m_rlast)
					r_state <= R_IDLE;
			end
			endcase
		end
	end

	assign m_arid     = r_sel ? s1_arid    : s0_arid;
	assign m_araddr   = r_sel ? s1_araddr  : s0_araddr;
	assign m_arlen    = r_sel ? s1_arlen   : s0_arlen;
	assign m_arsize   = r_sel ? s1_arsize  : s0_arsize;
	assign m_arburst  = r_sel ? s1_arburst : s0_arburst;
	assign m_arcache  = r_sel ? s1_arcache : s0_arcache;
	assign m_arprot   = r_sel ? s1_arprot  : s0_arprot;
	assign m_arvalid  = (r_state == R_ADDR) && (r_sel ? s1_arvalid : s0_arvalid);
	assign s0_arready = (r_state == R_ADDR) && !r_sel && m_arready;
	assign s1_arready = (r_state == R_ADDR) &&  r_sel && m_arready;

	assign s0_rid     = m_rid;
	assign s0_rdata   = m_rdata;
	assign s0_rresp   = m_rresp;
	assign s0_rlast   = m_rlast;
	assign s0_rvalid  = (r_state == R_DATA) && !r_sel && !rst_pend && m_rvalid;
	assign s1_rid     = m_rid;
	assign s1_rdata   = m_rdata;
	assign s1_rresp   = m_rresp;
	assign s1_rlast   = m_rlast;
	assign s1_rvalid  = (r_state == R_DATA) &&  r_sel && m_rvalid;
	assign m_rready   = (r_state == R_DATA) && (r_sel ? s1_rready : (rst_pend || s0_rready));

	/* --------------------------------------------------------------------
	 * Clean SoC Reset Output (holds u_cpu + u_cpu_cdc + u_xbar in reset
	 * once all in-flight S0 DDR4 transactions have drained; latches early
	 * halt pulses so a fast halt->run always asserts soc_rst_n_o == 0 for
	 * at least 4 periph_clk cycles = 8 cpu_clk cycles)
	 * -------------------------------------------------------------------- */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			soc_rst_n_o     <= 1'b0;
			soc_rst_latched <= 1'b0;
			rst_min_cnt     <= 2'd3;
		end else begin
			if (soc_rst_n_o) begin
				if (soc_rst_req_i)
					soc_rst_latched <= 1'b1;
				if (rst_pend && !s0_wr_active && !s0_rd_active) begin
					soc_rst_n_o     <= 1'b0;
					soc_rst_latched <= 1'b0;
					rst_min_cnt     <= 2'd3;
				end
			end else begin
				if (rst_min_cnt != 2'd0) begin
					rst_min_cnt <= rst_min_cnt - 2'd1;
				end else if (!soc_rst_req_i && !soc_rst_latched) begin
					soc_rst_n_o <= 1'b1;
				end
			end
		end
	end
endmodule

`default_nettype wire
