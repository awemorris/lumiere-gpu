/*
 * Moonphaser SoC — Lightweight PCIe Gen3 x4 Root Port
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_pcie_rp_rq_arb: 3-to-1 packet-aware AXI4-Stream arbiter for s_axis_rq.
 *
 * Inputs:
 *   Port 0: ECAM Config requests (CfgRd0/1, CfgWr0/1)
 *   Port 1: Outbound MMIO Writes (MWr)
 *   Port 2: Outbound MMIO Reads  (MRd)
 *
 * Rules:
 *   - Locks onto the granted port from beat 0 through tlast so multi-beat
 *     TLPs are never interleaved.
 *   - Round-robin priority rotates after each completed packet.
 *   - Registered output stage isolates timing on the 128-bit RQ interface.
 *   - Reports per-port Beat-0 wire handshakes (s*_sop_tx_o) so producers know
 *     when a request actually entered the hard block (for PG213 tag lifetime).
 *   - Supports clean cancellation of unaccepted Beat-0 requests stalled in the
 *     output register (s*_cancel), and PG213 mid-packet discontinue (tuser[11])
 *     for already-started multi-beat packets aborted on timeout/link-down.
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_pcie_rp_rq_arb (
	input  wire         clk,
	input  wire         rst_n,

	/* Port 0: ECAM */
	input  wire [127:0] s0_tdata,
	input  wire [3:0]   s0_tkeep,
	input  wire [61:0]  s0_tuser,
	input  wire         s0_tlast,
	input  wire         s0_tvalid,
	output wire         s0_tready,
	input  wire         s0_cancel,
	input  wire         s0_abort_mid,
	output wire         s0_sop_tx_o,

	/* Port 1: MMIO Write */
	input  wire [127:0] s1_tdata,
	input  wire [3:0]   s1_tkeep,
	input  wire [61:0]  s1_tuser,
	input  wire         s1_tlast,
	input  wire         s1_tvalid,
	output wire         s1_tready,
	input  wire         s1_cancel,
	input  wire         s1_abort_mid,
	output wire         s1_sop_tx_o,

	/* Port 2: MMIO Read */
	input  wire [127:0] s2_tdata,
	input  wire [3:0]   s2_tkeep,
	input  wire [61:0]  s2_tuser,
	input  wire         s2_tlast,
	input  wire         s2_tvalid,
	output wire         s2_tready,
	input  wire         s2_cancel,
	output wire         s2_sop_tx_o,

	/* Output: PCIe Core s_axis_rq (128-bit) */
	output reg  [127:0] m_tdata,
	output reg  [3:0]   m_tkeep,
	output reg  [61:0]  m_tuser,
	output reg          m_tlast,
	output reg          m_tvalid,
	input  wire         m_tready
);

	reg       locked_r;
	reg [1:0] grant_r;
	reg [1:0] rr_r;
	reg [1:0] m_port_r;
	reg       m_is_sop_r;

	wire out_accept = !m_tvalid || m_tready;

	/* Exact Beat-0 hard-block acceptance pulses (mutually exclusive with cancel) */
	assign s0_sop_tx_o = m_tvalid && m_tready && m_is_sop_r && (m_port_r == 2'd0);
	assign s1_sop_tx_o = m_tvalid && m_tready && m_is_sop_r && (m_port_r == 2'd1);
	assign s2_sop_tx_o = m_tvalid && m_tready && m_is_sop_r && (m_port_r == 2'd2);

	wire m_cancel_cur = ((m_port_r == 2'd0) && s0_cancel) ||
	                    ((m_port_r == 2'd1) && s1_cancel) ||
	                    ((m_port_r == 2'd2) && s2_cancel);
	wire m_abort_cur      = ((m_port_r == 2'd0) && s0_abort_mid) ||
	                        ((m_port_r == 2'd1) && s1_abort_mid);
	wire locked_abort_cur = ((grant_r  == 2'd0) && s0_abort_mid) ||
	                        ((grant_r  == 2'd1) && s1_abort_mid);

	/* Combinational round-robin selection when not locked */
	reg [1:0] sel_port;
	reg       sel_valid;

	always @(*) begin
		sel_port  = 2'd0;
		sel_valid = 1'b0;
		if (locked_r) begin
			sel_port = grant_r;
			case (grant_r)
				2'd0:    sel_valid = s0_tvalid;
				2'd1:    sel_valid = s1_tvalid;
				default: sel_valid = s2_tvalid;
			endcase
		end else begin
			case (rr_r)
				2'd0: begin
					if (s0_tvalid)      begin sel_port = 2'd0; sel_valid = 1'b1; end
					else if (s1_tvalid) begin sel_port = 2'd1; sel_valid = 1'b1; end
					else if (s2_tvalid) begin sel_port = 2'd2; sel_valid = 1'b1; end
				end
				2'd1: begin
					if (s1_tvalid)      begin sel_port = 2'd1; sel_valid = 1'b1; end
					else if (s2_tvalid) begin sel_port = 2'd2; sel_valid = 1'b1; end
					else if (s0_tvalid) begin sel_port = 2'd0; sel_valid = 1'b1; end
				end
				default: begin
					if (s2_tvalid)      begin sel_port = 2'd2; sel_valid = 1'b1; end
					else if (s0_tvalid) begin sel_port = 2'd0; sel_valid = 1'b1; end
					else if (s1_tvalid) begin sel_port = 2'd1; sel_valid = 1'b1; end
				end
			endcase
		end
	end

	assign s0_tready = out_accept && sel_valid && (sel_port == 2'd0);
	assign s1_tready = out_accept && sel_valid && (sel_port == 2'd1);
	assign s2_tready = out_accept && sel_valid && (sel_port == 2'd2);

	reg [127:0] mux_tdata;
	reg [3:0]   mux_tkeep;
	reg [61:0]  mux_tuser;
	reg         mux_tlast;

	always @(*) begin
		case (sel_port)
			2'd0: begin
				mux_tdata = s0_tdata;
				mux_tkeep = s0_tkeep;
				mux_tuser = s0_tuser;
				mux_tlast = s0_tlast;
			end
			2'd1: begin
				mux_tdata = s1_tdata;
				mux_tkeep = s1_tkeep;
				mux_tuser = s1_tuser;
				mux_tlast = s1_tlast;
			end
			default: begin
				mux_tdata = s2_tdata;
				mux_tkeep = s2_tkeep;
				mux_tuser = s2_tuser;
				mux_tlast = s2_tlast;
			end
		endcase
	end

	always @(posedge clk) begin
		if (!rst_n) begin
			locked_r   <= 1'b0;
			grant_r    <= 2'd0;
			rr_r       <= 2'd0;
			m_port_r   <= 2'd0;
			m_is_sop_r <= 1'b0;
			m_tvalid   <= 1'b0;
			m_tdata    <= 128'd0;
			m_tkeep    <= 4'd0;
			m_tuser    <= 62'd0;
			m_tlast    <= 1'b0;
		end else if (out_accept) begin
			if (sel_valid) begin
				m_tvalid   <= 1'b1;
				m_tdata    <= mux_tdata;
				m_tkeep    <= mux_tkeep;
				m_tuser    <= mux_tuser;
				m_tlast    <= mux_tlast;
				m_port_r   <= sel_port;
				m_is_sop_r <= !locked_r;
				if (mux_tlast) begin
					locked_r <= 1'b0;
					case (sel_port)
						2'd0:    rr_r <= 2'd1;
						2'd1:    rr_r <= 2'd2;
						default: rr_r <= 2'd0;
					endcase
				end else begin
					locked_r <= 1'b1;
					grant_r  <= sel_port;
				end
			end else if (locked_r && locked_abort_cur) begin
				/* Mid-packet abort while output is idle/advancing: emit PG213 discontinue + tlast */
				m_tvalid   <= 1'b1;
				m_tdata    <= 128'd0;
				m_tkeep    <= 4'b0001;
				m_tuser    <= {50'd0, 1'b1, 11'd0};
				m_tlast    <= 1'b1;
				m_port_r   <= grant_r;
				m_is_sop_r <= 1'b0;
				locked_r   <= 1'b0;
				case (grant_r)
					2'd0:    rr_r <= 2'd1;
					2'd1:    rr_r <= 2'd2;
					default: rr_r <= 2'd0;
				endcase
			end else begin
				m_tvalid   <= 1'b0;
				m_is_sop_r <= 1'b0;
			end
		end else begin
			/* Output is stalled (m_tvalid && !m_tready) */
			if (m_is_sop_r && m_cancel_cur) begin
				/* Beat 0 was never accepted by hard block: cleanly withdraw it */
				m_tvalid   <= 1'b0;
				m_is_sop_r <= 1'b0;
				locked_r   <= 1'b0;
			end else if (!m_is_sop_r && !m_tlast && m_abort_cur) begin
				/* Mid-packet abort: terminate with PG213 discontinue (tuser[11]) + tlast */
				m_tlast     <= 1'b1;
				m_tuser[11] <= 1'b1;
				locked_r    <= 1'b0;
			end
		end
	end

endmodule

`default_nettype wire
