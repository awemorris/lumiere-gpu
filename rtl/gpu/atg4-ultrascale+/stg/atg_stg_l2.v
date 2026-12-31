/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_stg_l2: Shared virtual-addressed write-through L2 cache for STG (spec/atg4.md §8.2).
 *
 * - Virtual-addressed, write-through, no dirty lines.
 * - Tracks two permission/kind marks per line: data (D$/T$) and insn (I$).
 *   A read whose mark is missing misses to MC so MC checks that right.
 * - Drops matching line and spoils matching in-flight fills on:
 *   (a) store/atomic from own STCs, (b) MC write-invalidate (no ready),
 *   (c) inval_all (INVAL_L2, session bind, TLB flush, reset, scrub).
 * - Never keeps COHERENT (m_rsp_nocache) or error responses.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_stg_l2 #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 64,
	parameter LINE_SHIFT = 6,
	parameter SETS = 64,
	parameter WAYS = 4,
	parameter MAX_FILLS = 8,
	parameter MAX_STORES = 8,
	parameter TAG_W = 8
) (
	input wire clk,
	input wire rst_n,

	/* STC-side request (1/cycle) */
	input wire s_req_valid,
	output wire s_req_ready,
	input wire s_req_write,
	input wire s_req_insn,
	input wire s_req_atom,
	input wire [ADDR_W-LINE_SHIFT-1:0] s_req_line,
	input wire [LINE_BYTES-1:0] s_req_be,
	input wire [LINE_BYTES*8-1:0] s_req_wdata,
	input wire [TAG_W-1:0] s_req_tag,

	/* STC-side response (no ready: STCs always accept) */
	output reg s_rsp_valid,
	output reg s_rsp_write,
	output reg [TAG_W-1:0] s_rsp_tag,
	output reg [LINE_BYTES*8-1:0] s_rsp_rdata,
	output reg s_rsp_error,

	/* MC-side AMB port */
	output reg m_req_valid,
	input wire m_req_ready,
	output reg m_req_write,
	output reg m_req_atom,
	output reg [ADDR_W-LINE_SHIFT-1:0] m_req_line,
	output reg [LINE_BYTES-1:0] m_req_be,
	output reg [LINE_BYTES*8-1:0] m_req_wdata,
	output reg [7:0] m_req_tag,

	input wire m_rsp_valid,
	input wire m_rsp_write,
	input wire [7:0] m_rsp_tag,
	input wire [LINE_BYTES*8-1:0] m_rsp_rdata,
	input wire m_rsp_error,
	input wire m_rsp_nocache,

	/* MC write-invalidate lane (no ready) */
	input wire mc_inv_valid,
	input wire [ADDR_W-LINE_SHIFT-1:0] mc_inv_line,

	/* Full invalidation (1-cycle clear) */
	input wire inval_all,

	output wire l2_idle
);
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LINE_BITS = LINE_BYTES * 8;
	localparam SET_W = $clog2(SETS);
	localparam WAY_W = $clog2(WAYS);
	localparam VTAG_W = LA_W - SET_W;
	localparam FILL_W = $clog2(MAX_FILLS);
	localparam ST_W = $clog2(MAX_STORES);

	/* Tag & data arrays */
	reg                  l2_v     [0:SETS-1][0:WAYS-1];
	reg                  l2_mdata [0:SETS-1][0:WAYS-1];
	reg                  l2_minsn [0:SETS-1][0:WAYS-1];
	reg [VTAG_W-1:0]     l2_tag   [0:SETS-1][0:WAYS-1];
	reg [LINE_BITS-1:0]  l2_data  [0:SETS-1][0:WAYS-1];
	reg [WAY_W-1:0]      l2_repl  [0:SETS-1];

	/* Outstanding fills and stores */
	reg                  fill_v     [0:MAX_FILLS-1];
	reg                  fill_spoil [0:MAX_FILLS-1];
	reg                  fill_insn  [0:MAX_FILLS-1];
	reg [LA_W-1:0]       fill_line  [0:MAX_FILLS-1];
	reg [TAG_W-1:0]      fill_otag  [0:MAX_FILLS-1];

	reg                  st_v       [0:MAX_STORES-1];
	reg [LA_W-1:0]       st_line    [0:MAX_STORES-1];
	reg [TAG_W-1:0]      st_otag    [0:MAX_STORES-1];

	wire [SET_W-1:0]  req_set  = s_req_line[SET_W-1:0];
	wire [VTAG_W-1:0] req_vtag = s_req_line[LA_W-1:SET_W];
	wire [SET_W-1:0]  inv_set  = mc_inv_line[SET_W-1:0];
	wire [VTAG_W-1:0] inv_vtag = mc_inv_line[LA_W-1:SET_W];

	/* Port 1: STC lookup */
	wire [WAYS-1:0]           hit_way_vec;
	wire [WAYS-1:0]           hit_mdata_vec;
	wire [WAYS-1:0]           hit_minsn_vec;
	wire [WAYS*LINE_BITS-1:0] hit_data_vec;

	genvar gw;
	generate
	for (gw = 0; gw < WAYS; gw = gw + 1) begin : g_lk
		assign hit_way_vec[gw]   = l2_v[req_set][gw] && (l2_tag[req_set][gw] == req_vtag);
		assign hit_mdata_vec[gw] = hit_way_vec[gw] && l2_mdata[req_set][gw];
		assign hit_minsn_vec[gw] = hit_way_vec[gw] && l2_minsn[req_set][gw];
		assign hit_data_vec[gw*LINE_BITS +: LINE_BITS] = hit_way_vec[gw] ? l2_data[req_set][gw] : {LINE_BITS{1'b0}};
	end
	endgenerate

	wire req_tag_hit  = |hit_way_vec;
	wire req_mark_hit = s_req_insn ? (|hit_minsn_vec) : (|hit_mdata_vec);
	reg [LINE_BITS-1:0] req_hit_rdata;
	integer wi;
	always @(*) begin
		req_hit_rdata = {LINE_BITS{1'b0}};
		for (wi = 0; wi < WAYS; wi = wi + 1)
			req_hit_rdata = req_hit_rdata | hit_data_vec[wi*LINE_BITS +: LINE_BITS];
	end

	/* Port 2: MC write-invalidate lookup (dedicated tag read port) */
	wire [WAYS-1:0] inv_way_vec;
	generate
	for (gw = 0; gw < WAYS; gw = gw + 1) begin : g_inv_lk
		assign inv_way_vec[gw] = l2_v[inv_set][gw] && (l2_tag[inv_set][gw] == inv_vtag);
	end
	endgenerate

	/* Fill / store slot availability & hazard checks */
	wire [MAX_FILLS-1:0]  fill_free_vec, fill_active_vec;
	wire [MAX_STORES-1:0] st_free_vec, st_active_vec, st_match_req_vec;
	genvar gf, gs;
	generate
	for (gf = 0; gf < MAX_FILLS; gf = gf + 1) begin : g_fvec
		assign fill_active_vec[gf] = fill_v[gf];
		assign fill_free_vec[gf]   = !fill_v[gf];
	end
	for (gs = 0; gs < MAX_STORES; gs = gs + 1) begin : g_svec
		assign st_active_vec[gs]    = st_v[gs];
		assign st_free_vec[gs]      = !st_v[gs];
		assign st_match_req_vec[gs] = st_v[gs] && (st_line[gs] == s_req_line);
	end
	endgenerate

	wire has_free_fill = |fill_free_vec;
	wire has_free_st   = |st_free_vec;
	wire store_hazard  = |st_match_req_vec;

	reg [FILL_W-1:0] free_fill_idx;
	reg [ST_W-1:0]   free_st_idx;
	integer fi, si;
	always @(*) begin
		free_fill_idx = {FILL_W{1'b0}};
		for (fi = MAX_FILLS - 1; fi >= 0; fi = fi - 1)
			if (fill_free_vec[fi])
				free_fill_idx = fi[FILL_W-1:0];
		free_st_idx = {ST_W{1'b0}};
		for (si = MAX_STORES - 1; si >= 0; si = si - 1)
			if (st_free_vec[si])
				free_st_idx = si[ST_W-1:0];
	end

	wire inv_hits_req = mc_inv_valid && (mc_inv_line == s_req_line);
	wire read_hit     = !s_req_write && req_tag_hit && req_mark_hit && !store_hazard && !inv_hits_req && !inval_all;

	/* MC response has priority on s_rsp_*, so read_hit waits 1 cycle if m_rsp_valid */
	wire m_req_can_send = !m_req_valid || m_req_ready;
	assign s_req_ready = read_hit ? !m_rsp_valid :
		(s_req_write ? (m_req_can_send && has_free_st) : (m_req_can_send && has_free_fill));

	wire req_fire = s_req_valid && s_req_ready;

	/* Refill existing-way lookup for m_rsp_valid */
	wire [FILL_W-1:0] rsp_fidx = m_rsp_tag[FILL_W-1:0];
	wire [ST_W-1:0]   rsp_sidx = m_rsp_tag[ST_W-1:0];
	wire [LA_W-1:0]   rsp_fline = fill_line[rsp_fidx];
	wire [SET_W-1:0]  rsp_fset  = rsp_fline[SET_W-1:0];
	wire [VTAG_W-1:0] rsp_fvtag = rsp_fline[LA_W-1:SET_W];

	wire [WAYS-1:0] rsp_hit_way_vec;
	generate
	for (gw = 0; gw < WAYS; gw = gw + 1) begin : g_rf_lk
		assign rsp_hit_way_vec[gw] = l2_v[rsp_fset][gw] && (l2_tag[rsp_fset][gw] == rsp_fvtag);
	end
	endgenerate

	reg [WAY_W-1:0] rsp_hit_way;
	always @(*) begin
		rsp_hit_way = {WAY_W{1'b0}};
		for (wi = WAYS - 1; wi >= 0; wi = wi - 1)
			if (rsp_hit_way_vec[wi])
				rsp_hit_way = wi[WAY_W-1:0];
	end

	wire [WAY_W-1:0] rsp_repl_nxt;
	wire rsp_repl_co;
	am_add #(.W(WAY_W)) u_repl_inc (
		.a(l2_repl[rsp_fset]), .b({WAY_W{1'b0}}), .ci(1'b1),
		.s(rsp_repl_nxt), .co(rsp_repl_co)
	);

	integer s_i, w_i;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			for (s_i = 0; s_i < SETS; s_i = s_i + 1) begin
				l2_repl[s_i] <= {WAY_W{1'b0}};
				for (w_i = 0; w_i < WAYS; w_i = w_i + 1) begin
					l2_v[s_i][w_i]     <= 1'b0;
					l2_mdata[s_i][w_i] <= 1'b0;
					l2_minsn[s_i][w_i] <= 1'b0;
					l2_tag[s_i][w_i]   <= {VTAG_W{1'b0}};
					l2_data[s_i][w_i]  <= {LINE_BITS{1'b0}};
				end
			end
			for (fi = 0; fi < MAX_FILLS; fi = fi + 1) begin
				fill_v[fi]     <= 1'b0;
				fill_spoil[fi] <= 1'b0;
				fill_insn[fi]  <= 1'b0;
				fill_line[fi]  <= {LA_W{1'b0}};
				fill_otag[fi]  <= {TAG_W{1'b0}};
			end
			for (si = 0; si < MAX_STORES; si = si + 1) begin
				st_v[si]    <= 1'b0;
				st_line[si] <= {LA_W{1'b0}};
				st_otag[si] <= {TAG_W{1'b0}};
			end
			s_rsp_valid <= 1'b0;
			s_rsp_write <= 1'b0;
			s_rsp_tag   <= {TAG_W{1'b0}};
			s_rsp_rdata <= {LINE_BITS{1'b0}};
			s_rsp_error <= 1'b0;
			m_req_valid <= 1'b0;
			m_req_write <= 1'b0;
			m_req_atom  <= 1'b0;
			m_req_line  <= {LA_W{1'b0}};
			m_req_be    <= {LINE_BYTES{1'b0}};
			m_req_wdata <= {LINE_BITS{1'b0}};
			m_req_tag   <= 8'd0;
		end else begin
			s_rsp_valid <= 1'b0;
			if (m_req_valid && m_req_ready)
				m_req_valid <= 1'b0;

			/* 1. Full invalidation */
			if (inval_all) begin
				for (s_i = 0; s_i < SETS; s_i = s_i + 1)
					for (w_i = 0; w_i < WAYS; w_i = w_i + 1)
						l2_v[s_i][w_i] <= 1'b0;
				for (fi = 0; fi < MAX_FILLS; fi = fi + 1)
					if (fill_v[fi])
						fill_spoil[fi] <= 1'b1;
			end

			/* 2. MC write-invalidate */
			if (mc_inv_valid) begin
				for (w_i = 0; w_i < WAYS; w_i = w_i + 1)
					if (inv_way_vec[w_i])
						l2_v[inv_set][w_i] <= 1'b0;
				for (fi = 0; fi < MAX_FILLS; fi = fi + 1)
					if (fill_v[fi] && (fill_line[fi] == mc_inv_line))
						fill_spoil[fi] <= 1'b1;
			end

			/* 3. STC request */
			if (req_fire) begin
				if (read_hit) begin
					s_rsp_valid <= 1'b1;
					s_rsp_write <= 1'b0;
					s_rsp_tag   <= s_req_tag;
					s_rsp_rdata <= req_hit_rdata;
					s_rsp_error <= 1'b0;
				end else if (s_req_write) begin
					/* Store / atomic: drop line, spoil matching fills, forward to MC */
					for (w_i = 0; w_i < WAYS; w_i = w_i + 1)
						if (hit_way_vec[w_i])
							l2_v[req_set][w_i] <= 1'b0;
					for (fi = 0; fi < MAX_FILLS; fi = fi + 1)
						if (fill_v[fi] && (fill_line[fi] == s_req_line))
							fill_spoil[fi] <= 1'b1;
					st_v[free_st_idx]    <= 1'b1;
					st_line[free_st_idx] <= s_req_line;
					st_otag[free_st_idx] <= s_req_tag;
					m_req_valid <= 1'b1;
					m_req_write <= 1'b1;
					m_req_atom  <= s_req_atom;
					m_req_line  <= s_req_line;
					m_req_be    <= s_req_be;
					m_req_wdata <= s_req_wdata;
					m_req_tag   <= {1'b0, s_req_tag[6:5], 1'b1, {{(4-ST_W){1'b0}}, free_st_idx}};
				end else begin
					/* Read miss or missing mark: forward to MC */
					fill_v[free_fill_idx]     <= 1'b1;
					fill_spoil[free_fill_idx] <= 1'b0;
					fill_insn[free_fill_idx]  <= s_req_insn;
					fill_line[free_fill_idx]  <= s_req_line;
					fill_otag[free_fill_idx]  <= s_req_tag;
					m_req_valid <= 1'b1;
					m_req_write <= 1'b0;
					m_req_atom  <= 1'b0;
					m_req_line  <= s_req_line;
					m_req_be    <= {LINE_BYTES{1'b0}};
					m_req_wdata <= {LINE_BITS{1'b0}};
					m_req_tag   <= {1'b0, s_req_tag[6:5], 1'b0, {{(4-FILL_W){1'b0}}, free_fill_idx}};
				end
			end

			/* 4. MC response */
			if (m_rsp_valid) begin
				if (m_rsp_write) begin
					st_v[rsp_sidx] <= 1'b0;
					s_rsp_valid    <= 1'b1;
					s_rsp_write    <= 1'b1;
					s_rsp_tag      <= st_otag[rsp_sidx];
					s_rsp_rdata    <= m_rsp_rdata;
					s_rsp_error    <= m_rsp_error;
				end else begin
					fill_v[rsp_fidx] <= 1'b0;
					s_rsp_valid      <= 1'b1;
					s_rsp_write      <= 1'b0;
					s_rsp_tag        <= fill_otag[rsp_fidx];
					s_rsp_rdata      <= m_rsp_rdata;
					s_rsp_error      <= m_rsp_error;
					/* Refill only if valid, cacheable, and not spoiled */
					if (!m_rsp_error && !m_rsp_nocache && !fill_spoil[rsp_fidx] && !inval_all &&
					    !(mc_inv_valid && (mc_inv_line == rsp_fline)) &&
					    !(req_fire && s_req_write && (s_req_line == rsp_fline))) begin
						if (|rsp_hit_way_vec) begin
							l2_data[rsp_fset][rsp_hit_way]  <= m_rsp_rdata;
							if (fill_insn[rsp_fidx])
								l2_minsn[rsp_fset][rsp_hit_way] <= 1'b1;
							else
								l2_mdata[rsp_fset][rsp_hit_way] <= 1'b1;
						end else begin
							l2_v[rsp_fset][l2_repl[rsp_fset]]     <= 1'b1;
							l2_tag[rsp_fset][l2_repl[rsp_fset]]   <= rsp_fvtag;
							l2_data[rsp_fset][l2_repl[rsp_fset]]  <= m_rsp_rdata;
							l2_mdata[rsp_fset][l2_repl[rsp_fset]] <= !fill_insn[rsp_fidx];
							l2_minsn[rsp_fset][l2_repl[rsp_fset]] <= fill_insn[rsp_fidx];
							l2_repl[rsp_fset] <= rsp_repl_nxt;
						end
					end
				end
			end
		end
	end

	assign l2_idle = !(|fill_active_vec) && !(|st_active_vec) && !m_req_valid && !s_rsp_valid;

	wire unused_ok = &{1'b0, m_rsp_tag[7:3], rsp_repl_co};
endmodule

`default_nettype wire
