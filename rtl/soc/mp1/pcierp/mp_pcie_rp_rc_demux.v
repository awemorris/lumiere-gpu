/*
 * Moonphaser SoC — Lightweight PCIe Gen3 x4 Root Port
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_pcie_rp_rc_demux: 1-to-2 packet-aware AXI4-Stream demux for m_axis_rc.
 *
 * Routes incoming Requester Completions (PG213 128-bit DWORD-aligned) by
 * inspecting Tag (tdata[71:64]) on the first beat of each packet:
 *   - Tag 0x00..0x1F (tdata[71:69] == 3'b000) -> Port 0 (ECAM Config Completions)
 *   - Tag 0x20..0xFF (tdata[71:69] != 3'b000) -> Port 1 (Outbound MMIO Read Completions;
 *                                                        MMIO allocates 0x20..0x3F)
 *
 * Registered output stage isolates timing between the PCIe hard block and
 * internal completion consumers.
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_pcie_rp_rc_demux (
	input  wire         clk,
	input  wire         rst_n,

	/* Input: PCIe Core m_axis_rc (128-bit) */
	input  wire [127:0] s_tdata,
	input  wire [3:0]   s_tkeep,
	input  wire [74:0]  s_tuser,
	input  wire         s_tlast,
	input  wire         s_tvalid,
	output wire         s_tready,

	/* Port 0: ECAM (Tag 0x00..0x1F) */
	output wire [127:0] m0_tdata,
	output wire [3:0]   m0_tkeep,
	output wire [74:0]  m0_tuser,
	output wire         m0_tlast,
	output wire         m0_tvalid,
	input  wire         m0_tready,

	/* Port 1: MMIO (Tag 0x20..0xFF; MMIO uses 0x20..0x3F) */
	output wire [127:0] m1_tdata,
	output wire [3:0]   m1_tkeep,
	output wire [74:0]  m1_tuser,
	output wire         m1_tlast,
	output wire         m1_tvalid,
	input  wire         m1_tready
);

	reg         in_pkt_r;
	reg         pkt_dst_r; /* 0 = ECAM, 1 = MMIO */

	/* Registered output pipe */
	reg         out_v_r;
	reg         out_dst_r;
	reg [127:0] out_tdata_r;
	reg [3:0]   out_tkeep_r;
	reg [74:0]  out_tuser_r;
	reg         out_tlast_r;

	wire out_ready  = out_dst_r ? m1_tready : m0_tready;
	wire out_accept = !out_v_r || out_ready;

	wire beat_dst = in_pkt_r ? pkt_dst_r : (s_tdata[71:69] != 3'b000);

	assign s_tready = out_accept;

	assign m0_tdata  = out_tdata_r;
	assign m0_tkeep  = out_tkeep_r;
	assign m0_tuser  = out_tuser_r;
	assign m0_tlast  = out_tlast_r;
	assign m0_tvalid = out_v_r && !out_dst_r;

	assign m1_tdata  = out_tdata_r;
	assign m1_tkeep  = out_tkeep_r;
	assign m1_tuser  = out_tuser_r;
	assign m1_tlast  = out_tlast_r;
	assign m1_tvalid = out_v_r && out_dst_r;

	always @(posedge clk) begin
		if (!rst_n) begin
			in_pkt_r    <= 1'b0;
			pkt_dst_r   <= 1'b0;
			out_v_r     <= 1'b0;
			out_dst_r   <= 1'b0;
			out_tdata_r <= 128'd0;
			out_tkeep_r <= 4'd0;
			out_tuser_r <= 75'd0;
			out_tlast_r <= 1'b0;
		end else if (out_accept) begin
			if (s_tvalid) begin
				out_v_r     <= 1'b1;
				out_dst_r   <= beat_dst;
				out_tdata_r <= s_tdata;
				out_tkeep_r <= s_tkeep;
				out_tuser_r <= s_tuser;
				out_tlast_r <= s_tlast;
				if (s_tlast) begin
					in_pkt_r <= 1'b0;
				end else begin
					in_pkt_r  <= 1'b1;
					pkt_dst_r <= beat_dst;
				end
			end else begin
				out_v_r <= 1'b0;
			end
		end
	end

endmodule

`default_nettype wire
