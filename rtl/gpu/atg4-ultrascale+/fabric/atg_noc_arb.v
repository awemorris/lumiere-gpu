/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_noc_arb: NREQ-to-1 AMB arbiter for joining a GPC's units (e.g. FPC, STG,
 * and optional R-CPT) onto one Top Level Fabric port (spec/atg4.md §8.1).
 *
 * - Prepends the port index above TAG_W (OUT_TAG_W = TAG_W + REQ_W) without
 *   discarding any requester tag bit.
 * - Holds the active outgoing request in output registers until m_req_ready.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_noc_arb #(
	parameter NREQ = 2,
	parameter REQ_W = (NREQ <= 2) ? 1 : ((NREQ <= 4) ? 2 : 3),
	parameter LA_W = 27,
	parameter LINE_BYTES = 32,
	parameter LINE_BITS = LINE_BYTES * 8,
	parameter TAG_W = 8,
	parameter OUT_TAG_W = TAG_W + REQ_W
) (
	input  wire clk,
	input  wire rst_n,

	/* Requesters [0..NREQ-1] */
	input  wire [NREQ-1:0]            r_req_valid,
	output wire [NREQ-1:0]            r_req_ready,
	input  wire [NREQ-1:0]            r_req_write,
	input  wire [NREQ*LA_W-1:0]       r_req_line,
	input  wire [NREQ*LINE_BYTES-1:0] r_req_be,
	input  wire [NREQ*LINE_BITS-1:0]  r_req_wdata,
	input  wire [NREQ*TAG_W-1:0]      r_req_tag,
	output reg  [NREQ-1:0]            r_rsp_valid,
	output reg  [NREQ-1:0]            r_rsp_write,
	output reg  [NREQ*TAG_W-1:0]      r_rsp_tag,
	output reg  [NREQ*LINE_BITS-1:0]  r_rsp_rdata,
	output reg  [NREQ-1:0]            r_rsp_error,

	/* Combined port to Top Level Fabric */
	output reg                        m_req_valid,
	input  wire                       m_req_ready,
	output reg                        m_req_write,
	output reg  [LA_W-1:0]            m_req_line,
	output reg  [LINE_BYTES-1:0]      m_req_be,
	output reg  [LINE_BITS-1:0]       m_req_wdata,
	output reg  [OUT_TAG_W-1:0]       m_req_tag,
	input  wire                       m_rsp_valid,
	input  wire                       m_rsp_write,
	input  wire [OUT_TAG_W-1:0]       m_rsp_tag,
	input  wire [LINE_BITS-1:0]       m_rsp_rdata,
	input  wire                       m_rsp_error
);
	localparam [REQ_W:0] NREQ_M1 = NREQ - 1;
	localparam RTAG_W = NREQ * TAG_W;
	localparam RDATA_W = NREQ * LINE_BITS;
	reg [REQ_W-1:0] rr_r;
	reg [REQ_W-1:0] pick_idx;
	reg             pick_vld;
	wire [REQ_W-1:0] pick_p1;
	wire rr_co;
	am_add #(.W(REQ_W)) u_rr_inc (.a(pick_idx), .b({REQ_W{1'b0}}), .ci(1'b1), .s(pick_p1), .co(rr_co));
	wire [REQ_W-1:0] rr_nxt = ({1'b0, pick_idx} >= NREQ_M1) ? {REQ_W{1'b0}} : pick_p1;
	integer p;
	always @(*) begin
		pick_vld = 1'b0;
		pick_idx = {REQ_W{1'b0}};
		for (p = 0; p < NREQ; p = p + 1) begin
			if ((p[REQ_W-1:0] >= rr_r) && !pick_vld && r_req_valid[p]) begin
				pick_vld = 1'b1;
				pick_idx = p[REQ_W-1:0];
			end
		end
		for (p = 0; p < NREQ; p = p + 1) begin
			if (!pick_vld && r_req_valid[p]) begin
				pick_vld = 1'b1;
				pick_idx = p[REQ_W-1:0];
			end
		end
	end

	wire out_free = !m_req_valid || m_req_ready;
	genvar gr;
	generate
	for (gr = 0; gr < NREQ; gr = gr + 1) begin : g_rdy
		assign r_req_ready[gr] = out_free && pick_vld && (pick_idx == gr[REQ_W-1:0]);
	end
	endgenerate

	integer i;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rr_r        <= {REQ_W{1'b0}};
			m_req_valid <= 1'b0;
			m_req_write <= 1'b0;
			m_req_line  <= {LA_W{1'b0}};
			m_req_be    <= {LINE_BYTES{1'b0}};
			m_req_wdata <= {LINE_BITS{1'b0}};
			m_req_tag   <= {OUT_TAG_W{1'b0}};
			r_rsp_valid <= {NREQ{1'b0}};
			r_rsp_write <= {NREQ{1'b0}};
			r_rsp_tag   <= {RTAG_W{1'b0}};
			r_rsp_rdata <= {RDATA_W{1'b0}};
			r_rsp_error <= {NREQ{1'b0}};
		end else begin
			if (out_free) begin
				m_req_valid <= pick_vld;
				if (pick_vld) begin
					m_req_write <= r_req_write[pick_idx];
					m_req_line  <= r_req_line[pick_idx * LA_W +: LA_W];
					m_req_be    <= r_req_be[pick_idx * LINE_BYTES +: LINE_BYTES];
					m_req_wdata <= r_req_wdata[pick_idx * LINE_BITS +: LINE_BITS];
					m_req_tag   <= {pick_idx, r_req_tag[pick_idx * TAG_W +: TAG_W]};
					rr_r        <= rr_nxt;
				end
			end

			for (i = 0; i < NREQ; i = i + 1) begin
				r_rsp_valid[i] <= m_rsp_valid && (m_rsp_tag[OUT_TAG_W-1:TAG_W] == i[REQ_W-1:0]);
				r_rsp_write[i] <= m_rsp_write;
				r_rsp_tag[i * TAG_W +: TAG_W] <= m_rsp_tag[TAG_W-1:0];
				r_rsp_rdata[i * LINE_BITS +: LINE_BITS] <= m_rsp_rdata;
				r_rsp_error[i] <= m_rsp_error;
			end
		end
	end

	wire unused_ok = &{1'b0, rr_co};
endmodule

`default_nettype wire
