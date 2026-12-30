/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop_dcache: 4-pair write-back depth/stencil cache for atg_rop_ds.
 *
 * Structure:
 *   - 4 pairs x 2 rows x LINE_BYTES (512 B at 64B line) in per-byte
 *     distributed RAM (1W1R, depth 8 addressed by {way[1:0], row}).
 *   - Per-row valid bits (v0, v1) and per-byte dirty masks (dirty0, dirty1).
 *   - Each pair stores both row line tags (tag0, tag1) and uses 3-bit Tree-PLRU.
 *
 * Pipeline and timing boundaries:
 *   - D0 (ST_CMP): 4-way parallel tag comparison on registered pair_l0/pair_l1;
 *     registers tag_hit_q, row_hit_q, hit_way_q, victim_q.
 *   - D1 (ST_ACT): on hit, registers 64B distributed RAM read into c_rsp_rdata;
 *     on partial hit, refills only missing covered row in same way;
 *     on miss, evicts dirty row(s) of victim, then issues up to 2 parallel AMB
 *     reads for covered row(s) only (rsp matched by rsp_tag[0]).
 *   - D2 (write hit): 1-cycle byte-enabled line write into distributed RAM and
 *     dirty mask update, returning c_rsp_valid on the next cycle.
 *
 * Ordering, flush, and abort:
 *   - cache_busy stays high while any valid entry, active FSM state, pending
 *     AMB request, or in-flight AMB response exists.
 *   - Flush drains all dirty lines and invalidates all valid bits when
 *     (!ds_core_busy && !c_req_valid) and either (idle_cnt == 16 && !up_busy)
 *     or flush_hint.  up_busy is registered at the input of the cache.
 *   - On sess_abort, any asserted m_req_valid is held until m_req_ready, no
 *     new requests are issued, and all valid/dirty bits clear once all
 *     in-flight responses drain.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rop_dcache #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 64,
	parameter LINE_SHIFT = 6,
	parameter ENABLE_PREFETCH = 0
) (
	input  wire clk,
	input  wire rst_n,
	input  wire sess_abort,
	input  wire up_busy,
	input  wire flush_hint,
	input  wire ds_core_busy,
	input  wire ds_st_we,
	/* Registered pair metadata from atg_rop_ds */
	input  wire [ADDR_W-LINE_SHIFT-1:0] pair_l0,
	input  wire [ADDR_W-LINE_SHIFT-1:0] pair_l1,
	input  wire [1:0] pair_row_nz,
	input  wire pair_row_sel,
	/* Client AMB port (from atg_rop_ds core) */
	input  wire c_req_valid,
	output wire c_req_ready,
	input  wire c_req_write,
	input  wire [ADDR_W-LINE_SHIFT-1:0] c_req_line,
	input  wire [LINE_BYTES-1:0] c_req_be,
	input  wire [LINE_BYTES*8-1:0] c_req_wdata,
	output reg  c_rsp_valid,
	output reg  c_rsp_write,
	output reg  [LINE_BYTES*8-1:0] c_rsp_rdata,
	output reg  c_rsp_error,
	/* External AMB port (to atg_rop arbiter) */
	output reg  m_req_valid,
	input  wire m_req_ready,
	output reg  m_req_write,
	output reg  [ADDR_W-LINE_SHIFT-1:0] m_req_line,
	output reg  [LINE_BYTES-1:0] m_req_be,
	output reg  [LINE_BYTES*8-1:0] m_req_wdata,
	output reg  [7:0] m_req_tag,
	input  wire m_rsp_valid,
	input  wire m_rsp_write,
	input  wire [7:0] m_rsp_tag,
	input  wire [LINE_BYTES*8-1:0] m_rsp_rdata,
	input  wire m_rsp_error,
	output wire cache_busy
);
	localparam integer LA_W = ADDR_W - LINE_SHIFT;
	localparam integer DATA_W = LINE_BYTES * 8;

	/* FSM states */
	localparam [3:0]
		ST_IDLE       = 4'd0,
		ST_CMP        = 4'd1,
		ST_ACT        = 4'd2,
		ST_EVICT_RD   = 4'd3,
		ST_EVICT_SEND = 4'd4,
		ST_EVICT_WAIT = 4'd5,
		ST_REFILL_REQ = 4'd6,
		ST_REFILL_WT  = 4'd7,
		ST_FLUSH_SCAN = 4'd8,
		ST_FLUSH_RD   = 4'd9,
		ST_FLUSH_SEND = 4'd10,
		ST_FLUSH_WAIT = 4'd11,
		ST_ABORT_DRN  = 4'd12;

	reg [3:0] st;

	/* Pair metadata: 4 pairs x 2 rows */
	reg [3:0] v0_q, v1_q;
	reg [LA_W-1:0] tag0_q [0:3];
	reg [LA_W-1:0] tag1_q [0:3];
	reg [LINE_BYTES-1:0] dirty0_q [0:3];
	reg [LINE_BYTES-1:0] dirty1_q [0:3];
	/* Per way and row: the dirty mask is not all zero.  Updated with the mask. */
	reg [3:0] dirty0_any_q, dirty1_any_q;
	reg [2:0] plru_q;

	/* In-flight AMB transaction counter (0..8) */
	reg [3:0] inflight_cnt;
	wire m_fire = m_req_valid && m_req_ready;
	wire [3:0] inflight_next =
		(m_fire && !m_rsp_valid) ? (inflight_cnt + 4'd1) :
		(!m_fire && m_rsp_valid) ? (inflight_cnt - 4'd1) :
		inflight_cnt;

	/* Idle counter (0..16) */
	reg [4:0] idle_cnt;
	wire any_valid = (|v0_q) || (|v1_q);

	/* Registered D0 -> D1 comparison outputs */
	reg        same_line_q;
	reg        eff_row_q;
	reg        tag_hit_q;
	reg        row_hit_q;
	reg [1:0]  hit_way_q;
	reg [1:0]  victim_q;
	reg [1:0]  cur_way_q;
	reg        cur_row_q;
	reg [1:0]  work_way_q;
	reg        evict_pend1_q;
	reg        evict_row_q;
	reg [1:0]  refill_pend_q;
	reg        refill_err_q;
	reg [DATA_W-1:0] refill_ret_q;
	reg [2:0]  flush_idx_q;
	reg        flush_cur_row_q;
	reg [1:0]  flush_cur_way_q;
	reg        c_pending_q;

	/* Distributed RAM: 64 byte banks x depth 8 ({way[1:0], row}) */
	reg               ram_we;
	reg  [2:0]        ram_waddr;
	reg  [LINE_BYTES-1:0] ram_be;
	reg  [DATA_W-1:0] ram_wdata;
	reg  [2:0]        ram_raddr;
	wire [DATA_W-1:0] ram_rdata;

	genvar gb;
	generate
	for (gb = 0; gb < LINE_BYTES; gb = gb + 1) begin : g_db
		(* ram_style = "distributed" *) reg [7:0] mem [0:7];
		always @(posedge clk) begin
			if (ram_we && ram_be[gb])
				mem[ram_waddr] <= ram_wdata[8 * gb +: 8];
		end
		assign ram_rdata[8 * gb +: 8] = mem[ram_raddr];
	end
	endgenerate

	/* Combinational RAM control */
	always @(*) begin
		ram_we    = 1'b0;
		ram_waddr = 3'd0;
		ram_be    = {LINE_BYTES{1'b0}};
		ram_wdata = {DATA_W{1'b0}};
		ram_raddr = 3'd0;

		/* Write port: write hit in ST_IDLE or AMB refill response in ST_REFILL_REQ/WT */
		if ((st == ST_IDLE) && c_req_valid && c_req_write && !sess_abort) begin
			ram_we    = 1'b1;
			ram_waddr = {cur_way_q, cur_row_q};
			ram_be    = c_req_be;
			ram_wdata = c_req_wdata;
		end else if ((st == ST_REFILL_REQ || st == ST_REFILL_WT) && m_rsp_valid && !m_rsp_write && !sess_abort) begin
			ram_we    = 1'b1;
			ram_waddr = {work_way_q, m_rsp_tag[0]};
			ram_be    = {LINE_BYTES{1'b1}};
			ram_wdata = m_rsp_rdata;
		end

		/* Read port: hit read in ST_ACT, evict read in ST_EVICT_RD, flush read in ST_FLUSH_RD */
		if (st == ST_ACT)
			ram_raddr = {hit_way_q, eff_row_q};
		else if (st == ST_EVICT_RD)
			ram_raddr = {work_way_q, evict_row_q};
		else if (st == ST_FLUSH_RD)
			ram_raddr = {flush_cur_way_q, flush_cur_row_q};
	end

	/* D0 combinational 4-way tag compare (inputs are FFs; outputs registered in ST_CMP) */
	wire [3:0] pair_valid = v0_q | v1_q;
	wire [3:0] tag_eq_w;
	genvar gw;
	generate
	for (gw = 0; gw < 4; gw = gw + 1) begin : g_tcmp
		assign tag_eq_w[gw] = pair_valid[gw] && (tag0_q[gw] == pair_l0) && (tag1_q[gw] == pair_l1);
	end
	endgenerate

	wire d0_same_line = (pair_l0 == pair_l1);
	wire d0_eff_row   = d0_same_line ? 1'b0 : pair_row_sel;
	wire d0_tag_hit   = |tag_eq_w;
	wire [1:0] d0_hit_way =
		tag_eq_w[0] ? 2'd0 :
		tag_eq_w[1] ? 2'd1 :
		tag_eq_w[2] ? 2'd2 : 2'd3;
	wire d0_row_v     = d0_eff_row ? v1_q[d0_hit_way] : v0_q[d0_hit_way];
	wire d0_row_hit   = d0_tag_hit && d0_row_v;

	/* Tree-PLRU victim selection (prefer invalid entry first) */
	wire [1:0] d0_victim =
		!pair_valid[0] ? 2'd0 :
		!pair_valid[1] ? 2'd1 :
		!pair_valid[2] ? 2'd2 :
		!pair_valid[3] ? 2'd3 :
		!plru_q[0]     ? (!plru_q[1] ? 2'd0 : 2'd1) :
		                 (!plru_q[2] ? 2'd2 : 2'd3);

	function [2:0] upd_plru;
		input [2:0] p;
		input [1:0] w;
		begin
			case (w)
			2'd0:    upd_plru = {p[2], 1'b1, 1'b1};
			2'd1:    upd_plru = {p[2], 1'b0, 1'b1};
			2'd2:    upd_plru = {1'b1, p[1], 1'b0};
			default: upd_plru = {1'b0, p[1], 1'b0};
			endcase
			if (p[0] && 1'b0)
				upd_plru = p;
		end
	endfunction

	/* Client handshake and busy */
	assign c_req_ready = (st == ST_IDLE) && !c_pending_q;
	assign cache_busy  = any_valid || (st != ST_IDLE) || (inflight_cnt != 4'd0) || m_req_valid || c_rsp_valid || c_pending_q;

	/* up_busy comes from a 16-bit compare in atg_rop_order: use it a cycle later. */
	reg up_busy_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			up_busy_r <= 1'b0;
		else
			up_busy_r <= up_busy;
	end

	wire flush_trig = any_valid && !ds_core_busy && !c_req_valid && !sess_abort &&
		((idle_cnt == 5'd16 && !up_busy_r) || flush_hint);

	/* Flush scan slot check */
	wire [1:0] fl_w = flush_idx_q[2:1];
	wire       fl_r = flush_idx_q[0];
	wire       fl_v = fl_r ? v1_q[fl_w] : v0_q[fl_w];
	wire       fl_dirty = fl_v && (fl_r ? dirty1_any_q[fl_w] : dirty0_any_q[fl_w]);

	/* Victim dirty flags (evaluated in ST_ACT using registered victim_q) */
	wire vic_d0 = v0_q[victim_q] && dirty0_any_q[victim_q];
	wire vic_d1 = v1_q[victim_q] && dirty1_any_q[victim_q];

	integer fi;
`ifndef SYNTHESIS
	integer dbg_flush_cnt = 0;
`endif

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st              <= ST_IDLE;
			v0_q            <= 4'd0;
			v1_q            <= 4'd0;
			plru_q          <= 3'd0;
			inflight_cnt    <= 4'd0;
			idle_cnt        <= 5'd0;
			same_line_q     <= 1'b0;
			eff_row_q       <= 1'b0;
			tag_hit_q       <= 1'b0;
			row_hit_q       <= 1'b0;
			hit_way_q       <= 2'd0;
			victim_q        <= 2'd0;
			cur_way_q       <= 2'd0;
			cur_row_q       <= 1'b0;
			work_way_q      <= 2'd0;
			evict_pend1_q   <= 1'b0;
			evict_row_q     <= 1'b0;
			refill_pend_q   <= 2'd0;
			refill_err_q    <= 1'b0;
			refill_ret_q    <= {DATA_W{1'b0}};
			flush_idx_q     <= 3'd0;
			flush_cur_row_q <= 1'b0;
			flush_cur_way_q <= 2'd0;
			c_pending_q     <= 1'b0;
			c_rsp_valid     <= 1'b0;
			c_rsp_write     <= 1'b0;
			c_rsp_rdata     <= {DATA_W{1'b0}};
			c_rsp_error     <= 1'b0;
			m_req_valid     <= 1'b0;
			m_req_write     <= 1'b0;
			m_req_line      <= {LA_W{1'b0}};
			m_req_be        <= {LINE_BYTES{1'b0}};
			m_req_wdata     <= {DATA_W{1'b0}};
			m_req_tag       <= 8'd0;
			dirty0_any_q    <= 4'd0;
			dirty1_any_q    <= 4'd0;
			for (fi = 0; fi < 4; fi = fi + 1) begin
				tag0_q[fi]   <= {LA_W{1'b0}};
				tag1_q[fi]   <= {LA_W{1'b0}};
				dirty0_q[fi] <= {LINE_BYTES{1'b0}};
				dirty1_q[fi] <= {LINE_BYTES{1'b0}};
			end
		end else begin
			c_rsp_valid  <= 1'b0;
			c_rsp_error  <= 1'b0;
			inflight_cnt <= inflight_next;

			if (m_fire)
				m_req_valid <= 1'b0;

			/* Idle counter update */
			if (ds_core_busy || c_req_valid || (st != ST_IDLE) || !any_valid || up_busy_r || sess_abort)
				idle_cnt <= 5'd0;
			else if (idle_cnt != 5'd16)
				idle_cnt <= idle_cnt + 5'd1;

			if (sess_abort && (st != ST_ABORT_DRN) &&
			    (any_valid || (st != ST_IDLE) || (inflight_cnt != 4'd0) || m_req_valid || c_pending_q || c_req_valid)) begin
				if ((st == ST_IDLE) && c_req_valid && !c_pending_q)
					c_pending_q <= 1'b1;
				st <= ST_ABORT_DRN;
			end else begin
				case (st)
				ST_IDLE: begin
					if (c_req_valid && !c_pending_q) begin
						if (c_req_write) begin
							if (cur_row_q) begin
								dirty1_q[cur_way_q]     <= dirty1_q[cur_way_q] | c_req_be;
								dirty1_any_q[cur_way_q] <= dirty1_any_q[cur_way_q] | (|c_req_be);
							end else begin
								dirty0_q[cur_way_q]     <= dirty0_q[cur_way_q] | c_req_be;
								dirty0_any_q[cur_way_q] <= dirty0_any_q[cur_way_q] | (|c_req_be);
							end
							c_rsp_valid <= 1'b1;
							c_rsp_write <= 1'b1;
						end else begin
							c_pending_q <= 1'b1;
							st          <= ST_CMP;
						end
					end else if (flush_trig) begin
						flush_idx_q <= 3'd0;
						st          <= ST_FLUSH_SCAN;
					end
				end

				/* D0: register tag compare and victim selection */
				ST_CMP: begin
					same_line_q <= d0_same_line;
					eff_row_q   <= d0_eff_row;
					tag_hit_q   <= d0_tag_hit;
					row_hit_q   <= d0_row_hit;
					hit_way_q   <= d0_hit_way;
					victim_q    <= d0_victim;
					st          <= ST_ACT;
				end

				/* D1: dispatch registered hit / partial-hit / miss */
				ST_ACT: begin
					if (row_hit_q) begin
						cur_way_q   <= hit_way_q;
						cur_row_q   <= eff_row_q;
						plru_q      <= upd_plru(plru_q, hit_way_q);
						c_pending_q <= 1'b0;
						c_rsp_valid <= 1'b1;
						c_rsp_write <= 1'b0;
						c_rsp_rdata <= ram_rdata;
						st          <= ST_IDLE;
					end else if (tag_hit_q) begin
						/* Partial hit: same pair, refill only missing requested row */
						work_way_q    <= hit_way_q;
						refill_pend_q <= eff_row_q ? 2'b10 : 2'b01;
						refill_err_q  <= 1'b0;
						st            <= ST_REFILL_REQ;
					end else begin
						/* Full miss: evict dirty row(s) of victim, then refill covered row(s) */
						work_way_q    <= victim_q;
						refill_pend_q <= same_line_q ? {1'b0, |pair_row_nz} : pair_row_nz;
						refill_err_q  <= 1'b0;
						if (vic_d0 || vic_d1) begin
							evict_pend1_q <= vic_d0 && vic_d1;
							evict_row_q   <= vic_d0 ? 1'b0 : 1'b1;
							st            <= ST_EVICT_RD;
						end else begin
							v0_q[victim_q]     <= 1'b0;
							v1_q[victim_q]     <= 1'b0;
							dirty0_q[victim_q] <= {LINE_BYTES{1'b0}};
							dirty1_q[victim_q] <= {LINE_BYTES{1'b0}};
							dirty0_any_q[victim_q] <= 1'b0;
							dirty1_any_q[victim_q] <= 1'b0;
							st                 <= ST_REFILL_REQ;
						end
					end
				end

				/* Evict dirty row(s) of work_way_q */
				ST_EVICT_RD: begin
					m_req_valid <= 1'b1;
					m_req_write <= 1'b1;
					m_req_line  <= evict_row_q ? tag1_q[work_way_q] : tag0_q[work_way_q];
					m_req_be    <= evict_row_q ? dirty1_q[work_way_q] : dirty0_q[work_way_q];
					m_req_wdata <= ram_rdata;
					m_req_tag   <= {7'd0, evict_row_q};
					if (evict_row_q) begin
						dirty1_q[work_way_q]     <= {LINE_BYTES{1'b0}};
						dirty1_any_q[work_way_q] <= 1'b0;
					end else begin
						dirty0_q[work_way_q]     <= {LINE_BYTES{1'b0}};
						dirty0_any_q[work_way_q] <= 1'b0;
					end
					st <= ST_EVICT_SEND;
				end

				ST_EVICT_SEND: begin
					if (m_fire) begin
						if (!evict_row_q && evict_pend1_q) begin
							evict_pend1_q <= 1'b0;
							evict_row_q   <= 1'b1;
							st            <= ST_EVICT_RD;
						end else begin
							evict_pend1_q <= 1'b0;
							st            <= ST_EVICT_WAIT;
						end
					end
				end

				ST_EVICT_WAIT: begin
					if (inflight_next == 4'd0) begin
						v0_q[work_way_q]     <= 1'b0;
						v1_q[work_way_q]     <= 1'b0;
						dirty0_q[work_way_q] <= {LINE_BYTES{1'b0}};
						dirty1_q[work_way_q] <= {LINE_BYTES{1'b0}};
						dirty0_any_q[work_way_q] <= 1'b0;
						dirty1_any_q[work_way_q] <= 1'b0;
						st                   <= ST_REFILL_REQ;
					end
				end

				/* Issue up to 2 back-to-back AMB reads for covered row(s) */
				ST_REFILL_REQ: begin
					if (m_rsp_valid && !m_rsp_write) begin
						if (m_rsp_error)
							refill_err_q <= 1'b1;
						if (m_rsp_tag[0] == eff_row_q)
							refill_ret_q <= m_rsp_rdata;
					end
					if (!m_req_valid || m_fire) begin
						if (refill_pend_q[0]) begin
							m_req_valid      <= 1'b1;
							m_req_write      <= 1'b0;
							m_req_line       <= pair_l0;
							m_req_be         <= {LINE_BYTES{1'b0}};
							m_req_tag        <= 8'd0;
							refill_pend_q[0] <= 1'b0;
							if (!refill_pend_q[1])
								st <= ST_REFILL_WT;
						end else if (refill_pend_q[1]) begin
							m_req_valid      <= 1'b1;
							m_req_write      <= 1'b0;
							m_req_line       <= pair_l1;
							m_req_be         <= {LINE_BYTES{1'b0}};
							m_req_tag        <= 8'd1;
							refill_pend_q[1] <= 1'b0;
							st               <= ST_REFILL_WT;
						end else begin
							st <= ST_REFILL_WT;
						end
					end
				end

				ST_REFILL_WT: begin
					if (m_rsp_valid && !m_rsp_write) begin
						if (m_rsp_error)
							refill_err_q <= 1'b1;
						if (m_rsp_tag[0] == eff_row_q)
							refill_ret_q <= m_rsp_rdata;
					end
					if (!m_req_valid && (inflight_next == 4'd0)) begin
						if (!tag_hit_q) begin
							tag0_q[work_way_q]   <= pair_l0;
							tag1_q[work_way_q]   <= pair_l1;
							v0_q[work_way_q]     <= same_line_q ? (|pair_row_nz) : pair_row_nz[0];
							v1_q[work_way_q]     <= same_line_q ? 1'b0 : pair_row_nz[1];
							dirty0_q[work_way_q] <= {LINE_BYTES{1'b0}};
							dirty1_q[work_way_q] <= {LINE_BYTES{1'b0}};
							dirty0_any_q[work_way_q] <= 1'b0;
							dirty1_any_q[work_way_q] <= 1'b0;
						end else begin
							if (eff_row_q)
								v1_q[work_way_q] <= 1'b1;
							else
								v0_q[work_way_q] <= 1'b1;
						end
						cur_way_q   <= work_way_q;
						cur_row_q   <= eff_row_q;
						plru_q      <= upd_plru(plru_q, work_way_q);
						c_pending_q <= 1'b0;
						c_rsp_valid <= 1'b1;
						c_rsp_write <= 1'b0;
						c_rsp_rdata <= (m_rsp_valid && !m_rsp_write && (m_rsp_tag[0] == eff_row_q)) ?
							m_rsp_rdata : refill_ret_q;
						c_rsp_error <= refill_err_q || (m_rsp_valid && m_rsp_error);
						st          <= ST_IDLE;
					end
				end

				/* Flush scan: write back all dirty rows then invalidate all valid bits */
				ST_FLUSH_SCAN: begin
					if (fl_dirty) begin
						flush_cur_way_q <= fl_w;
						flush_cur_row_q <= fl_r;
						st              <= ST_FLUSH_RD;
					end else if (flush_idx_q == 3'd7) begin
						st <= ST_FLUSH_WAIT;
					end else begin
						flush_idx_q <= flush_idx_q + 3'd1;
					end
				end

				ST_FLUSH_RD: begin
					m_req_valid <= 1'b1;
					m_req_write <= 1'b1;
					m_req_line  <= flush_cur_row_q ? tag1_q[flush_cur_way_q] : tag0_q[flush_cur_way_q];
					m_req_be    <= flush_cur_row_q ? dirty1_q[flush_cur_way_q] : dirty0_q[flush_cur_way_q];
					m_req_wdata <= ram_rdata;
					m_req_tag   <= {7'd0, flush_cur_row_q};
					if (flush_cur_row_q) begin
						dirty1_q[flush_cur_way_q]     <= {LINE_BYTES{1'b0}};
						dirty1_any_q[flush_cur_way_q] <= 1'b0;
					end else begin
						dirty0_q[flush_cur_way_q]     <= {LINE_BYTES{1'b0}};
						dirty0_any_q[flush_cur_way_q] <= 1'b0;
					end
					st <= ST_FLUSH_SEND;
				end

				ST_FLUSH_SEND: begin
					if (m_fire) begin
						if (flush_idx_q == 3'd7) begin
							st <= ST_FLUSH_WAIT;
						end else begin
							flush_idx_q <= flush_idx_q + 3'd1;
							st          <= ST_FLUSH_SCAN;
						end
					end
				end

				ST_FLUSH_WAIT: begin
					if (!m_req_valid && (inflight_next == 4'd0)) begin
						v0_q <= 4'd0;
						v1_q <= 4'd0;
`ifndef SYNTHESIS
						dbg_flush_cnt <= dbg_flush_cnt + 1;
`endif
						st <= ST_IDLE;
					end
				end

				/* Abort drain: hold asserted m_req_valid until accepted, drain all responses, clear state */
				ST_ABORT_DRN: begin
					if (!m_req_valid && (inflight_next == 4'd0)) begin
						v0_q <= 4'd0;
						v1_q <= 4'd0;
						dirty0_any_q <= 4'd0;
						dirty1_any_q <= 4'd0;
						for (fi = 0; fi < 4; fi = fi + 1) begin
							dirty0_q[fi] <= {LINE_BYTES{1'b0}};
							dirty1_q[fi] <= {LINE_BYTES{1'b0}};
						end
						if (c_pending_q) begin
							c_pending_q <= 1'b0;
							c_rsp_valid <= 1'b1;
							c_rsp_error <= 1'b1;
						end
						st <= ST_IDLE;
					end
				end

				default: st <= ST_IDLE;
				endcase
			end
		end
	end

	wire unused_ok = &{1'b0, ENABLE_PREFETCH[0], c_req_line, m_rsp_tag[7:1], ds_st_we};

`ifndef SYNTHESIS
	always @(posedge clk or negedge rst_n) begin
		if (rst_n && !sess_abort && ds_st_we) begin
			if ((|dirty0_q[0]) || (|dirty0_q[1]) || (|dirty0_q[2]) || (|dirty0_q[3]) ||
			    (|dirty1_q[0]) || (|dirty1_q[1]) || (|dirty1_q[2]) || (|dirty1_q[3])) begin
				$display("ERROR [atg_rop_dcache]: DS state write while dirty data present");
				$fatal(1);
			end
		end
	end

	integer ck;
	always @(posedge clk) begin
		if (rst_n) begin
			for (ck = 0; ck < 4; ck = ck + 1) begin
				if (dirty0_any_q[ck] !== (|dirty0_q[ck]) || dirty1_any_q[ck] !== (|dirty1_q[ck])) begin
					$display("ERROR [atg_rop_dcache]: dirty flag of way %0d differs from its mask", ck);
					$fatal(1);
				end
			end
		end
	end
`endif
endmodule

`default_nettype wire
