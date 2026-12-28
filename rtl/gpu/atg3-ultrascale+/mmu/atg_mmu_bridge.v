/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mmu_bridge: Flop-to-flop virtual-to-physical AMB translation bridge
 * for gpu-v003 (GHCI 1.1 / Vulkan 1.3).
 *
 * Based on am_mmu_bridge, extended with:
 *   - 7-bit mmu_flags ([0]=V, [1]=R, [2]=W, [3]=X, [4]=C, [5]=WC, [6]=P)
 *   - COHERENT (nocache) request/response propagation (m_req_nocache, m_rsp_nocache -> u_rsp_nocache)
 *   - Protected memory (HAS_PMEM) session/page checking and m_req_prot tagging
 *   - Atomic write-equivalence (IS_ATOM) for protected-memory checks
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mmu_bridge #(
	parameter UNIT_ADDR_W = 32,
	parameter MC_ADDR_W = 40,
	parameter VA_BITS = 32,
	parameter PA_BITS = 40,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,
	parameter CHECK_PERM = 1,
	parameter HAS_PMEM = 0,
	parameter IS_ATOM = 0
) (
	input wire clk,
	input wire rst_n,

	/* Upstream AMB unit port (VA space) */
	input wire u_req_valid,
	output reg u_req_ready,
	input wire u_req_write,
	input wire u_req_exec,
	input wire [UNIT_ADDR_W-LINE_SHIFT-1:0] u_req_line,
	input wire [LINE_BYTES-1:0] u_req_be,
	input wire [LINE_BYTES*8-1:0] u_req_wdata,
	input wire [7:0] u_req_tag,
	input wire [3:0] u_req_session,
	input wire u_req_chk,
	input wire u_req_tbl,
	input wire [5:0] u_req_slot,
	output reg u_rsp_valid,
	output reg u_rsp_write,
	output reg [7:0] u_rsp_tag,
	output reg [LINE_BYTES*8-1:0] u_rsp_rdata,
	output reg u_rsp_error,
	output reg u_rsp_nocache,

	/* To/from one client slice of atg_mmu */
	output reg mmu_req_valid,
	output wire [3:0] mmu_req_session,
	output wire [VA_BITS-1:0] mmu_req_va,
	output wire [1:0] mmu_req_type,
	input wire mmu_ack,
	input wire [PA_BITS-1:0] mmu_pa,
	input wire [6:0] mmu_flags,
	input wire mmu_fault,

	/* Per-session protected flags from atg_cp_mmu */
	input wire [15:0] sess_protected,

	/* Downstream AMB port (PA space -> MC / NoC) */
	output reg m_req_valid,
	input wire m_req_ready,
	output wire m_req_write,
	output wire [MC_ADDR_W-LINE_SHIFT-1:0] m_req_line,
	output wire [LINE_BYTES-1:0] m_req_be,
	output wire [LINE_BYTES*8-1:0] m_req_wdata,
	output wire [7:0] m_req_tag,
	output wire m_req_chk,
	output wire m_req_tbl,
	output wire [5:0] m_req_slot,
	output wire [3:0] m_req_session,
	output wire [1:0] m_req_exec_type,
	output wire m_req_nocache,
	output wire m_req_prot,
	input wire m_rsp_valid,
	input wire m_rsp_write,
	input wire [7:0] m_rsp_tag,
	input wire [LINE_BYTES*8-1:0] m_rsp_rdata,
	input wire m_rsp_error,
	input wire m_rsp_nocache,

	/* L1/L2 cached hit permission fault reporting & exact in-flight counter */
	output reg perm_fault_valid,
	output reg [3:0] perm_fault_session,
	output reg [VA_BITS-1:0] perm_fault_addr,
	output reg perm_fault_write,
	output wire [7:0] inflight_cnt
);
	localparam UNIT_LA_W = UNIT_ADDR_W - LINE_SHIFT;
	localparam MC_LA_W   = MC_ADDR_W - LINE_SHIFT;
	localparam LINE_BITS = LINE_BYTES * 8;

	localparam [1:0] ST_IDLE    = 2'd0;
	localparam [1:0] ST_XLAT    = 2'd1;
	localparam [1:0] ST_MC_REQ  = 2'd2;
	localparam [1:0] ST_ERR_RSP = 2'd3;

	reg [1:0] st;

	/* Latched upstream request */
	reg q_write;
	reg q_exec;
	reg [VA_BITS-1:0] q_va;
	reg [LINE_BYTES-1:0] q_be;
	reg [LINE_BITS-1:0] q_wdata;
	reg [7:0] q_tag;
	reg [3:0] q_sess;
	reg q_chk;
	reg q_tbl;
	reg [5:0] q_slot;
	reg [MC_LA_W-1:0] q_pa_line;
	reg q_nocache;
	reg q_prot;

	wire [63:0] u_line64 = {{(64-UNIT_LA_W){1'b0}}, u_req_line};
	wire [63:0] mmu_pa64 = {{(64-PA_BITS){1'b0}}, mmu_pa};
	wire [VA_BITS-1:0] next_va = {u_line64[VA_BITS-LINE_SHIFT-1:0], {LINE_SHIFT{1'b0}}};

	wire [1:0] q_exec_type = q_exec ? 2'd2 : (q_write ? 2'd1 : 2'd0);

	/* flags: [0]=V, [1]=R, [2]=W, [3]=X, [4]=C (COHERENT), [5]=WC, [6]=P (PROTECTED) */
	wire rwx_ok = (((q_write || q_exec) || mmu_flags[1]) &&
		(!q_write || mmu_flags[2]) &&
		(!q_exec || mmu_flags[3]));
	wire sess_p  = (HAS_PMEM != 0) ? sess_protected[q_sess] : 1'b0;
	wire page_p  = (HAS_PMEM != 0) ? mmu_flags[6] : 1'b0;
	wire eff_wr  = q_write || (IS_ATOM != 0);
	wire pmem_ok = (HAS_PMEM == 0) || ((!page_p || sess_p) && (!sess_p || !eff_wr || page_p));
	wire perm_ok = (CHECK_PERM == 0) || (rwx_ok && pmem_ok);

	assign mmu_req_session = q_sess;
	assign mmu_req_va      = q_va;
	assign mmu_req_type    = q_exec_type;

	assign m_req_write     = q_write;
	assign m_req_line      = q_pa_line;
	assign m_req_be        = q_be;
	assign m_req_wdata     = q_wdata;
	assign m_req_tag       = q_tag;
	assign m_req_chk       = q_chk;
	assign m_req_tbl       = q_tbl;
	assign m_req_slot      = q_slot;
	assign m_req_session   = q_sess;
	assign m_req_exec_type = q_exec_type;
	assign m_req_nocache   = q_nocache;
	assign m_req_prot      = q_prot;

	/* Exact single-port in-flight counter (accepted u_req to delivered u_rsp) */
	reg [7:0] r_inflight;
	wire u_take = u_req_valid && u_req_ready;
	wire send_err = (st == ST_ERR_RSP) && !m_rsp_valid;
	wire u_rsp_next_v = m_rsp_valid || send_err;
	wire cnt_en  = u_take ^ u_rsp_valid;
	wire cnt_sub = u_rsp_valid;
	wire [7:0] next_inflight;
	wire unused_cnt_co;

	wire cnt_en_use  = cnt_en;
	wire cnt_sub_use = cnt_sub;
	am_addsub #(.W(8), .USE_DSP(0)) u_cnt_addsub (
		.a(r_inflight),
		.b(8'd1),
		.sub(cnt_sub_use),
		.s(next_inflight),
		.co(unused_cnt_co)
	);
	assign inflight_cnt = r_inflight;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st                 <= ST_IDLE;
			u_req_ready        <= 1'b1;
			mmu_req_valid      <= 1'b0;
			m_req_valid        <= 1'b0;
			perm_fault_valid   <= 1'b0;
			perm_fault_session <= 4'd0;
			perm_fault_addr    <= {VA_BITS{1'b0}};
			perm_fault_write   <= 1'b0;
			q_write            <= 1'b0;
			q_exec             <= 1'b0;
			q_va               <= {VA_BITS{1'b0}};
			q_be               <= {LINE_BYTES{1'b0}};
			q_wdata            <= {LINE_BITS{1'b0}};
			u_rsp_rdata        <= {LINE_BITS{1'b0}};
			q_tag              <= 8'd0;
			q_sess             <= 4'd0;
			q_chk              <= 1'b0;
			q_tbl              <= 1'b0;
			q_slot             <= 6'd0;
			q_pa_line          <= {MC_LA_W{1'b0}};
			q_nocache          <= 1'b0;
			q_prot             <= 1'b0;
			u_rsp_valid        <= 1'b0;
			u_rsp_write        <= 1'b0;
			u_rsp_tag          <= 8'd0;
			u_rsp_error        <= 1'b0;
			u_rsp_nocache      <= 1'b0;
			r_inflight         <= 8'd0;
		end else begin
			perm_fault_valid <= 1'b0;

			if (cnt_en_use)
				r_inflight <= next_inflight;

			/* Response path: real MC response beats synthetic error response */
			u_rsp_valid <= u_rsp_next_v;
			if (m_rsp_valid) begin
				u_rsp_write   <= m_rsp_write;
				u_rsp_tag     <= m_rsp_tag;
				u_rsp_rdata   <= m_rsp_rdata;
				u_rsp_error   <= m_rsp_error;
				u_rsp_nocache <= m_rsp_nocache;
			end else if (send_err) begin
				u_rsp_write   <= q_write;
				u_rsp_tag     <= q_tag;
				u_rsp_rdata   <= {LINE_BITS{1'b0}};
				u_rsp_error   <= 1'b1;
				u_rsp_nocache <= 1'b0;
			end

			case (st)
			ST_IDLE: begin
				if (u_take) begin
					u_req_ready   <= 1'b0;
					mmu_req_valid <= 1'b1;
					q_write       <= u_req_write;
					q_exec        <= u_req_exec;
					q_va          <= next_va;
					q_be          <= u_req_be;
					q_wdata       <= u_req_wdata;
					q_tag         <= u_req_tag;
					q_sess        <= u_req_session;
					q_chk         <= u_req_chk;
					q_tbl         <= u_req_tbl;
					q_slot        <= u_req_slot;
					st            <= ST_XLAT;
				end
			end

			ST_XLAT: begin
				if (mmu_fault) begin
					mmu_req_valid <= 1'b0;
					st            <= ST_ERR_RSP;
				end else if (mmu_ack) begin
					mmu_req_valid <= 1'b0;
					if (!perm_ok) begin
						perm_fault_valid   <= 1'b1;
						perm_fault_session <= q_sess;
						perm_fault_write   <= eff_wr;
						perm_fault_addr    <= q_va;
						st                 <= ST_ERR_RSP;
					end else begin
						q_pa_line   <= mmu_pa64[LINE_SHIFT +: MC_LA_W];
						q_nocache   <= mmu_flags[4];
						q_prot      <= sess_p;
						m_req_valid <= 1'b1;
						st          <= ST_MC_REQ;
					end
				end
			end

			ST_MC_REQ: begin
				if (m_req_valid && m_req_ready) begin
					m_req_valid <= 1'b0;
					u_req_ready <= 1'b1;
					st          <= ST_IDLE;
				end
			end

			ST_ERR_RSP: begin
				if (!m_rsp_valid) begin
					u_req_ready <= 1'b1;
					st          <= ST_IDLE;
				end
			end

			default: st <= ST_IDLE;
			endcase
		end
	end

	wire unused_ok = &{1'b0, unused_cnt_co, mmu_flags[6:5], mmu_flags[1:0], sess_protected, u_line64, mmu_pa64};
endmodule

`default_nettype wire
