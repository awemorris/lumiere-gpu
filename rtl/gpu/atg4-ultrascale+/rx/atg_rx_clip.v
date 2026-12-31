/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_clip: RX primitive input and clipping: reads the vertices'
 * clip-space positions from the PT (or DRAW_RAW's screen-space vertices
 * from STATE 0x1E0-0x1E8), clips points, lines and triangles against the
 * w, near, far and guard-band planes (atg_rx_cpoly), and passes the
 * results to atg_rx_setup with weights relative to the original vertices.
 *
 * A vertex is 7 fp32 words {x, y, z, w, w0, w1, w2}.  prim_vtx[25:24] is
 * the kind (0 point (p, p, p), 1 line (a, b, b), 2 or 3 triangle); 4, 8 or
 * 12 PT words are read.  Planes in order: 0 w >= 2^-16 (always), 1 z >= 0
 * (DEPTH_CLAMP[1] = 0, or [1] without [0]), 2 z <= w ([1] without [0]),
 * 3-6 the guard band (x_off w + x_scale x within +-16383 w, the same in
 * y) when a vertex is not inside the trivial bound below.  Trivial accept
 * (fp32 compares only): every vertex has w >= 2^-16, is inside the depth
 * planes that apply, and has |x|, |y| <= 4 w with |x_off|, |y_off| <= 6144
 * and |x_scale|, |y_scale| <= 2048 (then it lies inside the guard band):
 * the primitive passes unchanged.  Otherwise atg_rx_cpoly cuts by each
 * plane that applies; a triangle comes out as a fan (v0, v_i, v_i+1), a
 * line as one line (a', b', b'); a point is passed when inside planes 0-2
 * as they apply and dropped otherwise (x and y are not clipped).  Nothing
 * left, or RAST_MODE[6] (rasterizer discard, without reading the PT): one
 * empty triangle (positions (0, 0, 0, 1)) with the last-use flags.  Only
 * the last output of a primitive carries prim_free; cl_last is on the last
 * output of the draw's last primitive.  A line's third vertex is its
 * second, a point's three are the vertex.  See spec/gpu/rx/atg_rx_clip.md.
 */

`timescale 1ns / 1ps
`default_nettype none

 module atg_rx_clip #(
	parameter ENABLE_CPOLY = 1,
	parameter ENABLE_MULTIVIEWPORT = 0,
	parameter MAX_FB_LAYERS = 1
) (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire raw_kick,
	input wire sess_abort,
	/* Primitives to the RX */
	input wire prim_valid,
	output wire prim_ready,
	input wire [25:0] prim_vtx,
	input wire [2:0] prim_free,
	input wire prim_last,
`ifdef CFG_HAS_GPC
	input wire prim_is_end,
`endif
	input wire [31:0] prim_id,
	/* PT read (shared with atg_rx_scan in atg_rx: scan has priority) */
	output wire pt_rd,
	output wire [7:0] pt_idx,
	output wire [6:0] pt_word,
	input wire [31:0] pt_rdata,
	input wire pt_busy,
	output wire pt_active,
	/* To atg_rx_setup */
	output reg cl_valid,
	input wire cl_ready,
	output wire [701:0] cl_tri,
	output wire [31:0] cl_prim_id,
	output wire [31:0] cl_layer,
	output wire [31:0] cl_vp_idx,
	output wire [3:0] cl_sel_vp,
	output wire [3:0] cl_sel_sc,
`ifdef CFG_HAS_GPC
	output reg cl_end_mark,
`endif
	output reg cl_last,
	output wire busy
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"
	localparam [8:0] S_VIEW_IDX         = 9'h02B;
	localparam [8:0] S_VP_SC_CNT        = 9'h02D;
	localparam [8:0] S_RX_VTX_EXP_FLAGS = 9'h1FA;
	localparam [31:0] ONE = 32'h3F800000;
	localparam [31:0] EPS = 32'h37800000;	/* 2^-16 */
	localparam [223:0] EMPTY = {96'd0, ONE, 96'd0};	/* (0, 0, 0, 1), weights 0 */

	wire rst_sync = !rst_n;

	/* STATE: VIEWPORT 0x050-0x053 (16-entry array when ENABLE_MULTIVIEWPORT != 0),
	 * DEPTH_CLAMP 0x059, RAST_MODE[6], VIEWPORT_IDX 0x065, S_VIEW_IDX 0x02B,
	 * S_VP_SC_CNT 0x02D, S_RX_VTX_EXP_FLAGS 0x1FA, and DRAW_RAW's words 0x1E0-0x1E8. */
	(* extract_reset = "no" *) reg [31:0] rw [0:8];
	wire [127:0] r_vp;
	wire [127:0] vp = r_vp;

	reg [1:0] dc;
	reg discard;
	reg [4:0] view_idx;
	reg multiview_en;
	reg [11:0] fb_layers;
	reg [4:0] active_vp_cnt;
	reg [4:0] active_sc_cnt;
	reg exp_layer, exp_vp_idx, exp_prim_id;
	reg [3:0] r_sel_vp, r_sel_sc;
	reg [31:0] r_v0_pt68, r_v0_pt69, r_v0_pt70;
	reg [31:0] cur_draw_prim_id;
	reg [31:0] r_out_pid_cur, r_out_layer_cur, r_out_vp_cur;
	reg [31:0] r_out_prim_id, r_out_layer, r_out_vp_idx;
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *)
`endif
	reg [3:0] r_out_sel_vp, r_out_sel_sc;
	reg r_layer_drop;
	integer s_idx;

	localparam [2:0] S_IDLE = 3'd0, S_READ = 3'd1, S_TRIV = 3'd2, S_LOAD = 3'd3,
		S_CMD = 3'd4, S_CWAIT = 3'd5, S_EMIT = 3'd6, S_OUT = 3'd7;
	reg [2:0] st;
	reg raw;
	wire [3:0] vp_rd_idx_eff = (st == S_IDLE || raw) ? 4'd0 : r_sel_vp;

	wire [31:0] st_wdata_rw = st_wdata;
	wire [15:0] st_wdata_vp [0:7];
	genvar g_rw, g_vs, g_ve;
	generate

	for (g_rw = 0; g_rw < 9; g_rw = g_rw + 1) begin : g_rw_word
		localparam [8:0] WORD_ADDR = GHCI_S_RAW + g_rw;
		wire rw_hit = st_we && (st_idx == WORD_ADDR);
		wire rw_hit_lo, rw_hit_hi;
`ifdef SYNTH_KINTEX7
		LUT1 #(.INIT(2'h2)) u_rwl (.I0(rw_hit), .O(rw_hit_lo));
		LUT1 #(.INIT(2'h2)) u_rwh (.I0(rw_hit), .O(rw_hit_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign rw_hit_lo = rw_hit;
		assign rw_hit_hi = rw_hit;
`else
		assign rw_hit_lo = rw_hit;
		assign rw_hit_hi = rw_hit;
`endif
		always @(posedge clk) begin
			if (rw_hit_lo)
				rw[g_rw][15:0] <= st_wdata_rw[15:0];
			if (rw_hit_hi)
				rw[g_rw][31:16] <= st_wdata_rw[31:16];
		end
	end

	/* 16-entry multi-viewport path: unused under GHCI 1.0 (maxViewports=1); retained for unit tests/future extensions. */
	if (ENABLE_MULTIVIEWPORT != 0) begin : g_vp_mvp
		(* ram_style = "registers", extract_reset = "no" *) reg [15:0] vp_arr [0:7][0:15];
		(* extract_reset = "no" *) reg [15:0] r_vp_l1 [0:7][0:3];
		reg [3:0] vp_idx;
		(* extract_reset = "no" *) reg [3:0] r_vp_idx_w [0:7];
		(* extract_reset = "no" *) reg [1:0] r_vp_idx_r [0:7][0:3];
		(* extract_reset = "no" *) reg [1:0] r_vp_rd_hi_d [0:7];
		(* extract_reset = "no", max_fanout = 16 *) reg [1:0] r_vp_idx_hi [0:7];
		(* extract_reset = "no" *) reg [127:0] r_vp_mvp;
		assign r_vp = r_vp_mvp;

		for (g_vs = 0; g_vs < 8; g_vs = g_vs + 1) begin : g_vp_slice
			localparam [8:0] VP_WORD_ADDR = GHCI_S_VIEWPORT + (g_vs / 2);
			localparam integer HI = (g_vs % 2) * 16;
			wire vp_s_we = st_we && (st_idx == VP_WORD_ADDR);
			assign st_wdata_vp[g_vs] = st_wdata[HI +: 16];

			for (g_ve = 0; g_ve < 16; g_ve = g_ve + 1) begin : g_ve_entry
				wire ve_we = vp_s_we && (r_vp_idx_w[g_vs] == g_ve[3:0]);
				always @(posedge clk or posedge rst_sync) begin
					if (rst_sync)
						vp_arr[g_vs][g_ve] <= 16'd0;
					else if (ve_we)
						vp_arr[g_vs][g_ve] <= st_wdata_vp[g_vs];
				end
			end

			for (g_ve = 0; g_ve < 4; g_ve = g_ve + 1) begin : g_vp_mux1
				always @(posedge clk) begin
					r_vp_l1[g_vs][g_ve] <= vp_arr[g_vs][{g_ve[1:0], r_vp_idx_r[g_vs][g_ve]}];
				end
			end

			always @(posedge clk) begin
				r_vp_mvp[16 * g_vs +: 16] <= r_vp_l1[g_vs][r_vp_idx_hi[g_vs]];
			end
		end

		wire [3:0] vp_idx_nxt_lo = (st_we && st_idx == GHCI_S_VIEWPORT_IDX) ? st_wdata[3:0] : vp_idx;
		wire [3:0] vp_idx_nxt_hi = (st_we && st_idx == GHCI_S_VIEWPORT_IDX) ? st_wdata[3:0] : vp_idx;
		wire [1:0] vp_idx_r_lo0  = vp_rd_idx_eff[1:0];
		wire [1:0] vp_idx_r_lo1  = vp_rd_idx_eff[1:0];
		wire [1:0] vp_idx_r_hi0  = vp_rd_idx_eff[1:0];
		wire [1:0] vp_idx_r_hi1  = vp_rd_idx_eff[1:0];
		always @(posedge clk or posedge rst_sync) begin
			if (rst_sync) begin
				vp_idx <= 4'd0;
				for (s_idx = 0; s_idx < 8; s_idx = s_idx + 1) begin
					r_vp_idx_w[s_idx]    <= 4'd0;
					r_vp_rd_hi_d[s_idx]  <= 2'd0;
					r_vp_idx_hi[s_idx]   <= 2'd0;
					r_vp_idx_r[s_idx][0] <= 2'd0;
					r_vp_idx_r[s_idx][1] <= 2'd0;
					r_vp_idx_r[s_idx][2] <= 2'd0;
					r_vp_idx_r[s_idx][3] <= 2'd0;
				end
			end else begin
				for (s_idx = 0; s_idx < 4; s_idx = s_idx + 1) begin
					r_vp_idx_w[s_idx]    <= vp_idx_nxt_lo;
					r_vp_rd_hi_d[s_idx]  <= vp_rd_idx_eff[3:2];
					r_vp_idx_hi[s_idx]   <= r_vp_rd_hi_d[s_idx];
					r_vp_idx_r[s_idx][0] <= vp_idx_r_lo0;
					r_vp_idx_r[s_idx][1] <= vp_idx_r_lo0;
					r_vp_idx_r[s_idx][2] <= vp_idx_r_lo1;
					r_vp_idx_r[s_idx][3] <= vp_idx_r_lo1;
				end
				for (s_idx = 4; s_idx < 8; s_idx = s_idx + 1) begin
					r_vp_idx_w[s_idx]    <= vp_idx_nxt_hi;
					r_vp_rd_hi_d[s_idx]  <= vp_rd_idx_eff[3:2];
					r_vp_idx_hi[s_idx]   <= r_vp_rd_hi_d[s_idx];
					r_vp_idx_r[s_idx][0] <= vp_idx_r_hi0;
					r_vp_idx_r[s_idx][1] <= vp_idx_r_hi0;
					r_vp_idx_r[s_idx][2] <= vp_idx_r_hi1;
					r_vp_idx_r[s_idx][3] <= vp_idx_r_hi1;
				end
				if (st_we && st_idx == GHCI_S_VIEWPORT_IDX)
					vp_idx <= st_wdata[3:0];
			end
		end
	end else begin : g_vp_single
		if (ENABLE_CPOLY != 0) begin : g_vp_single_reg
			(* extract_reset = "no" *) reg [127:0] r_vp_single;
			assign r_vp = r_vp_single;
			for (g_vs = 0; g_vs < 8; g_vs = g_vs + 1) begin : g_vp_slice
				localparam [8:0] VP_WORD_ADDR = GHCI_S_VIEWPORT + (g_vs / 2);
				localparam integer HI = (g_vs % 2) * 16;
				wire vp_s_we = st_we && (st_idx == VP_WORD_ADDR);
				assign st_wdata_vp[g_vs] = st_wdata[HI +: 16];
				always @(posedge clk or posedge rst_sync) begin
					if (rst_sync)
						r_vp_single[16 * g_vs +: 16] <= 16'd0;
					else if (vp_s_we)
						r_vp_single[16 * g_vs +: 16] <= st_wdata_vp[g_vs];
				end
			end
		end else begin : g_vp_single_none
			assign r_vp = 128'd0;
			for (g_vs = 0; g_vs < 8; g_vs = g_vs + 1) begin : g_vp_slice_stub
				assign st_wdata_vp[g_vs] = 16'd0;
			end
		end
	end
	endgenerate

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			dc            <= 2'd0;
			discard       <= 1'b0;
			view_idx      <= 5'd0;
			multiview_en  <= 1'b0;
			fb_layers     <= 12'd1;
			active_vp_cnt <= 5'd1;
			active_sc_cnt <= 5'd1;
			exp_layer     <= 1'b0;
			exp_vp_idx    <= 1'b0;
			exp_prim_id   <= 1'b0;
		end else begin
			if (st_we) begin
				if (st_idx == GHCI_S_DEPTH_CLAMP)
					dc <= st_wdata[1:0];
				if (st_idx == GHCI_S_RAST_MODE)
					discard <= st_wdata[6];
				if (st_idx == S_VIEW_IDX) begin
					view_idx     <= st_wdata[4:0];
					multiview_en <= st_wdata[8];
					fb_layers    <= (st_wdata[20:9] == 12'd0) ? 12'd1 : st_wdata[20:9];
				end
				if (st_idx == S_VP_SC_CNT) begin
					active_vp_cnt <= (st_wdata[4:0] == 5'd0) ? 5'd1 : st_wdata[4:0];
					active_sc_cnt <= (st_wdata[12:8] == 5'd0) ? 5'd1 : st_wdata[12:8];
				end
				if (st_idx == S_RX_VTX_EXP_FLAGS) begin
					exp_layer   <= st_wdata[0];
					exp_vp_idx  <= st_wdata[1];
					exp_prim_id <= st_wdata[2];
				end
			end
		end
	end

	wire p_near = !dc[1] || !dc[0];
`ifdef MUT_FARCLIP
	localparam [6:0] PL_MUT = 7'b1111011;	/* the TB's mutation check: no far plane */
`elsif MUT_WCLIP
	localparam [6:0] PL_MUT = 7'b1111110;	/* no w plane */
`else
	localparam [6:0] PL_MUT = 7'b1111111;
`endif
	wire p_far = dc[1] && !dc[0];

	reg [23:0] ent;
	reg [2:0] fl;
	reg [1:0] kind;	/* 0 point, 1 line, 2 triangle */
	reg last;

	/* Vertex positions from PT (3 vertices x 128 bits); weights [223:128] are constant */
	(* extract_reset = "no" *) reg [127:0] vv_pos [0:2];
	wire [223:0] vv0 = {32'd0, 32'd0, ONE, vv_pos[0]};
	wire [223:0] vv1 = {32'd0, ONE, 32'd0, vv_pos[1]};
	wire [223:0] vv2 = {ONE, 32'd0, 32'd0, vv_pos[2]};

	reg [3:0] rd_n;	/* PT words requested */
	(* shreg_extract = "no" *) reg [2:0] r_rd_v;	/* PT read valid shift pipe (3-cycle latency) */
	(* shreg_extract = "no" *) reg [3:0] r_rd_k1, r_rd_k2, r_rd_k3;	/* which word */
	wire rd_v3 = r_rd_v[2];
	wire [3:0] rd_k3 = r_rd_k3;
	assign pt_active = (st == S_READ) && (|r_rd_v);
	(* extract_reset = "no" *) reg [127:0] o0_pos, o1_pos, o2_pos;	/* output vertex positions */
	wire [223:0] o0, o1, o2;	/* the output primitive */
	reg [29:0] r_out_hdr;
	assign cl_prim_id = r_out_prim_id;
	assign cl_layer   = r_out_layer;
	assign cl_vp_idx  = r_out_vp_idx;
	assign cl_sel_vp  = r_out_sel_vp;
	assign cl_sel_sc  = r_out_sel_sc;
	reg ofl;	/* it is the primitive's last output (it carries the flags) */
	reg [6:0] pl;	/* planes still to cut */
	reg first;
	reg [3:0] np;	/* the polygon's vertex count */
	reg [3:0] ti;	/* EMIT: the fan triangle (v0, v_ti, v_ti+1) */
	reg [2:0] es;	/* EMIT: read step */
	integer k;

	wire [31:0] pt_rdata_b = pt_rdata;
	genvar g_v, g_w;
	generate
	for (g_v = 0; g_v < 3; g_v = g_v + 1) begin : g_vv_vtx
		for (g_w = 0; g_w < 4; g_w = g_w + 1) begin : g_vv_word
			localparam [3:0] WK = {g_v[1:0], g_w[1:0]};
			wire vvw_hit = (st == S_READ) && rd_v3 && (rd_k3 == WK);
			wire vvw_hit_lo, vvw_hit_hi;
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'h2)) u_vvwl (.I0(vvw_hit), .O(vvw_hit_lo));
			LUT1 #(.INIT(2'h2)) u_vvwh (.I0(vvw_hit), .O(vvw_hit_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign vvw_hit_lo = vvw_hit;
			assign vvw_hit_hi = vvw_hit;
`else
			assign vvw_hit_lo = vvw_hit;
			assign vvw_hit_hi = vvw_hit;
`endif
			always @(posedge clk or posedge rst_sync) begin
				if (rst_sync) begin
					vv_pos[g_v][32 * g_w +: 16]      <= 16'd0;
					vv_pos[g_v][32 * g_w + 16 +: 16] <= 16'd0;
				end else begin
					if (vvw_hit_lo) vv_pos[g_v][32 * g_w +: 16]      <= pt_rdata_b[15:0];
					if (vvw_hit_hi) vv_pos[g_v][32 * g_w + 16 +: 16] <= pt_rdata_b[31:16];
				end
			end
		end
	end
	endgenerate

	wire [3:0] rd_lim = kind == 2'd0 ? 4'd4 : kind == 2'd1 ? 4'd8 : 4'd12;
	wire [3:0] rd_lim_m1 = kind == 2'd0 ? 4'd3 : kind == 2'd1 ? 4'd7 : 4'd11;
	wire exp_any = exp_layer || exp_vp_idx || exp_prim_id;
	wire [3:0] rd_last_k = exp_any ? 4'd14 : rd_lim_m1;
	wire rd_end = exp_any ? (rd_n == 4'd15) : (rd_n == rd_lim);

	wire [31:0] v0_layer_32  = exp_layer   ? r_v0_pt68 : 32'd0;
	wire [31:0] v0_vp_32     = exp_vp_idx  ? r_v0_pt69 : 32'd0;
	wire [31:0] v0_prim_32   = exp_prim_id ? r_v0_pt70 : cur_draw_prim_id;
	wire [31:0] eff_layer_32 = multiview_en ? {27'd0, view_idx} : v0_layer_32;
	wire layer_drop_w        = !multiview_en && (eff_layer_32 >= {20'd0, fb_layers});
	wire [3:0] sel_vp_w      = (ENABLE_MULTIVIEWPORT != 0) ?
		((v0_vp_32 < {27'd0, active_vp_cnt}) ? v0_vp_32[3:0] : 4'd0) : 4'd0;
	wire [3:0] sel_sc_w      = (ENABLE_MULTIVIEWPORT != 0) ?
		((v0_vp_32 < {27'd0, active_sc_cnt}) ? v0_vp_32[3:0] : 4'd0) : 4'd0;
	wire [3:0] ld_idx;
	/* rd_n + 1, ld_idx + 1, es + 1, ti + 1, ti + 2 (pure-LUT +1/+2 on small counters) */
	wire [3:0] rd_n1 = {rd_n[3] ^ (&rd_n[2:0]), rd_n[2] ^ (&rd_n[1:0]), rd_n[1] ^ rd_n[0], ~rd_n[0]};
	wire [3:0] ld1   = {ld_idx[3] ^ (&ld_idx[2:0]), ld_idx[2] ^ (&ld_idx[1:0]), ld_idx[1] ^ ld_idx[0], ~ld_idx[0]};
	wire [2:0] es1   = {es[2] ^ (es[1] & es[0]), es[1] ^ es[0], ~es[0]};
	wire [3:0] ti1   = {ti[3] ^ (&ti[2:0]), ti[2] ^ (&ti[1:0]), ti[1] ^ ti[0], ~ti[0]};
	wire [3:0] ti2   = {ti[3] ^ (ti[2] & ti[1]), ti[2] ^ ti[1], ~ti[1], ti[0]};
	wire [4:0] cnt_carry_unused = 5'd0;
	wire [1:0] nv = kind == 2'd0 ? 2'd1 : kind == 2'd1 ? 2'd2 : 2'd3;

	/*
	 * Pipelined trivial accept & guard-band test:
	 *   - Viewport guard-band check:
	 *       |x_off| <= 6144 (31'h45C00000), |x_scale| <= 2048 (31'h45000000)
	 *       |y_off| <= 6144 (31'h45C00000), |y_scale| <= 2048 (31'h45000000)
	 *     When ENABLE_MULTIVIEWPORT == 0, share one 31-bit subtractor on viewport writes.
	 */
	wire okx_w, oky_w;
	generate
	if (ENABLE_MULTIVIEWPORT != 0) begin : g_vp_chk_mvp
		wire [30:0] vp_sub_unused [0:3];
		wire bo_vp_xoff, bo_vp_xsc, bo_vp_yoff, bo_vp_ysc;
		am_sub #(.W(31)) u_vp_xoff (.a(31'h45C00000), .b(r_vp[94:64]),  .bi(1'b0), .d(vp_sub_unused[0]), .bo(bo_vp_xoff));
		am_sub #(.W(31)) u_vp_xsc  (.a(31'h45000000), .b(r_vp[30:0]),   .bi(1'b0), .d(vp_sub_unused[1]), .bo(bo_vp_xsc));
		am_sub #(.W(31)) u_vp_yoff (.a(31'h45C00000), .b(r_vp[126:96]), .bi(1'b0), .d(vp_sub_unused[2]), .bo(bo_vp_yoff));
		am_sub #(.W(31)) u_vp_ysc  (.a(31'h45000000), .b(r_vp[62:32]),  .bi(1'b0), .d(vp_sub_unused[3]), .bo(bo_vp_ysc));

		(* extract_reset = "no" *) reg r_bo_vp_xoff, r_bo_vp_xsc, r_bo_vp_yoff, r_bo_vp_ysc;
		(* extract_reset = "no" *) reg r_okx, r_oky;
		always @(posedge clk) begin
			r_bo_vp_xoff <= bo_vp_xoff;
			r_bo_vp_xsc  <= bo_vp_xsc;
			r_bo_vp_yoff <= bo_vp_yoff;
			r_bo_vp_ysc  <= bo_vp_ysc;
			r_okx        <= !r_bo_vp_xoff && !r_bo_vp_xsc;
			r_oky        <= !r_bo_vp_yoff && !r_bo_vp_ysc;
		end
		assign okx_w = r_okx;
		assign oky_w = r_oky;
	end else begin : g_vp_chk_single
		wire vp_we0 = st_we && (st_idx == (GHCI_S_VIEWPORT + 9'd0));
		wire vp_we1 = st_we && (st_idx == (GHCI_S_VIEWPORT + 9'd1));
		wire vp_we2 = st_we && (st_idx == (GHCI_S_VIEWPORT + 9'd2));
		wire vp_we3 = st_we && (st_idx == (GHCI_S_VIEWPORT + 9'd3));
		wire vp_we_any = vp_we0 || vp_we1 || vp_we2 || vp_we3;

		(* extract_reset = "no" *) reg [30:0] r_vp_chk_data;
		(* extract_reset = "no" *) reg        r_vp_chk_off;
		reg [3:0] r_vp_chk_we;
		reg       r_bo_vp_xsc, r_bo_vp_ysc, r_bo_vp_xoff, r_bo_vp_yoff;
		reg       r_okx, r_oky;

		always @(posedge clk) begin
			if (vp_we_any) begin
				r_vp_chk_data <= st_wdata[30:0];
				r_vp_chk_off  <= vp_we2 || vp_we3;
			end
		end

		wire [30:0] vp_chk_lim = r_vp_chk_off ? 31'h45C00000 : 31'h45000000;
		wire [30:0] vp_chk_d_unused;
		wire bo_vp_w;
		am_sub #(.W(31)) u_vp_chk (.a(vp_chk_lim), .b(r_vp_chk_data), .bi(1'b0), .d(vp_chk_d_unused), .bo(bo_vp_w));

		always @(posedge clk or posedge rst_sync) begin
			if (rst_sync) begin
				r_vp_chk_we  <= 4'd0;
				r_bo_vp_xsc  <= 1'b0;
				r_bo_vp_ysc  <= 1'b0;
				r_bo_vp_xoff <= 1'b0;
				r_bo_vp_yoff <= 1'b0;
				r_okx        <= 1'b1;
				r_oky        <= 1'b1;
			end else begin
				r_vp_chk_we <= {vp_we3, vp_we2, vp_we1, vp_we0};
				if (r_vp_chk_we[0]) r_bo_vp_xsc  <= bo_vp_w;
				if (r_vp_chk_we[1]) r_bo_vp_ysc  <= bo_vp_w;
				if (r_vp_chk_we[2]) r_bo_vp_xoff <= bo_vp_w;
				if (r_vp_chk_we[3]) r_bo_vp_yoff <= bo_vp_w;
				r_okx <= !r_bo_vp_xoff && !r_bo_vp_xsc;
				r_oky <= !r_bo_vp_yoff && !r_bo_vp_ysc;
			end
		end
		assign okx_w = r_okx;
		assign oky_w = r_oky;
	end
	endgenerate

	/* Time-shared 3-stage vertex test across S_TRIV (triv_step 0..4, 1 vertex/cycle) */
	reg [2:0] triv_step;
	wire [1:0] tv_s0 = (triv_step == 3'd0) ? 2'd0 : (triv_step == 3'd1) ? 2'd1 : 2'd2;
	wire [1:0] tv_s1 = (triv_step == 3'd1) ? 2'd0 : (triv_step == 3'd2) ? 2'd1 : 2'd2;
	wire [1:0] tv_s2 = (triv_step == 3'd2) ? 2'd0 : (triv_step == 3'd3) ? 2'd1 : 2'd2;

	wire [127:0] tv_pos_s0 = (tv_s0 == 2'd0) ? vv_pos[0] : (tv_s0 == 2'd1) ? vv_pos[1] : vv_pos[2];
	wire [127:0] tv_pos_s1 = (tv_s1 == 2'd0) ? vv_pos[0] : (tv_s1 == 2'd1) ? vv_pos[1] : vv_pos[2];
	wire [127:0] tv_pos_s2 = (tv_s2 == 2'd0) ? vv_pos[0] : (tv_s2 == 2'd1) ? vv_pos[1] : vv_pos[2];

	wire [31:0] tv_z_s0 = tv_pos_s0[95:64];
	wire [31:0] tv_w_s0 = tv_pos_s0[127:96];
	wire [31:0] tv_z_s1 = tv_pos_s1[95:64];
	wire [31:0] tv_w_s1 = tv_pos_s1[127:96];
	wire [30:0] tv_x_s2 = tv_pos_s2[30:0];
	wire [30:0] tv_y_s2 = tv_pos_s2[62:32];

	wire [7:0] tv_we_w;
	wire tv_we_co_unused;
	am_add #(.W(8)) u_we (.a(tv_w_s0[30:23]), .b(8'd2), .ci(1'b0), .s(tv_we_w), .co(tv_we_co_unused));

	wire [30:0] vt_sub_unused [0:3];
	wire bo_w_eps_w, bo_w_z_w, bo_w4_x_w, bo_w4_y_w;
	(* extract_reset = "no" *) reg [30:0] r_tv_w4;
	am_sub #(.W(31)) u_w_eps (.a(tv_w_s0[30:0]), .b(EPS[30:0]), .bi(1'b0), .d(vt_sub_unused[0]), .bo(bo_w_eps_w));
	am_sub #(.W(31)) u_w_z   (.a(tv_w_s0[30:0]), .b(tv_z_s0[30:0]), .bi(1'b0), .d(vt_sub_unused[1]), .bo(bo_w_z_w));
	am_sub #(.W(31)) u_w4_x  (.a(r_tv_w4),       .b(tv_x_s2),   .bi(1'b0), .d(vt_sub_unused[2]), .bo(bo_w4_x_w));
	am_sub #(.W(31)) u_w4_y  (.a(r_tv_w4),       .b(tv_y_s2),   .bi(1'b0), .d(vt_sub_unused[3]), .bo(bo_w4_y_w));

	/* 2-LUT reductions for exponent/mantissa flags (0 CARRY4s) */
	wire w_fnz0 = |tv_w_s0[5:0];
	wire w_fnz1 = |tv_w_s0[11:6];
	wire w_fnz2 = |tv_w_s0[17:12];
	wire w_fnz3 = |tv_w_s0[22:18];
	wire z_fnz0 = |tv_z_s0[5:0];
	wire z_fnz1 = |tv_z_s0[11:6];
	wire z_fnz2 = |tv_z_s0[17:12];
	wire z_fnz3 = |tv_z_s0[22:18];
	wire w_ehi  = &tv_w_s0[30:25];
	wire w_elo  = &tv_w_s0[24:23];
	wire z_ehi  = &tv_z_s0[30:27];
	wire z_elo  = &tv_z_s0[26:23];
	wire z_enz0 = |tv_z_s0[30:27];
	wire z_enz1 = |tv_z_s0[26:23];

	(* extract_reset = "no" *) reg [7:0] r_tv_we;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`endif
	reg r_tv_w_ge_253_lo, r_tv_w_ge_253_hi;
	(* extract_reset = "no" *) reg r_tv_w_exp_ff, r_tv_w_frac_nz;
	(* extract_reset = "no" *) reg r_tv_z_exp_ff, r_tv_z_exp_nz, r_tv_z_frac_nz;
	(* extract_reset = "no" *) reg r_tv_bo_w_eps, r_tv_bo_w_z;
	(* extract_reset = "no" *) reg [2:0] r_wi, r_zi;
	(* extract_reset = "no" *) reg [2:0] r_bo_w4_x, r_bo_w4_y;

	wire w_nan_s1  = r_tv_w_exp_ff && r_tv_w_frac_nz;
	wire z_nan_s1  = r_tv_z_exp_ff && r_tv_z_frac_nz;
	wire cin_z_s1  = !z_nan_s1 && !(tv_z_s1[31] && r_tv_z_exp_nz);
	/* r_zi is only consulted when r_wi == 1 (which requires tv_w_s1[31] == 0). */
	wire fle_zw_m  = tv_z_s1[31] ? 1'b1 : !r_tv_bo_w_z;
	wire fle_zw_s1 = !z_nan_s1 && !w_nan_s1 && fle_zw_m;
	wire wi_s1     = !w_nan_s1 && !tv_w_s1[31] && !r_tv_bo_w_eps;
	wire zi_s1     = (!p_near || cin_z_s1) && (!p_far || fle_zw_s1);

	always @(posedge clk) begin
		/* Stage 0 */
		r_tv_we          <= tv_we_w;
		r_tv_bo_w_eps    <= bo_w_eps_w;
		r_tv_bo_w_z      <= bo_w_z_w;
		r_tv_w_ge_253_lo <= w_ehi && (tv_w_s0[24] || tv_w_s0[23]);
		r_tv_w_ge_253_hi <= w_ehi && (tv_w_s0[24] || tv_w_s0[23]);
		r_tv_w_exp_ff    <= w_ehi && w_elo;
		r_tv_w_frac_nz   <= w_fnz0 || w_fnz1 || w_fnz2 || w_fnz3;
		r_tv_z_exp_ff    <= z_ehi && z_elo;
		r_tv_z_exp_nz    <= z_enz0 || z_enz1;
		r_tv_z_frac_nz   <= z_fnz0 || z_fnz1 || z_fnz2 || z_fnz3;

		/* Stage 1 */
		r_tv_w4[15:0]  <= r_tv_w_ge_253_lo ? 16'h0000 : tv_w_s1[15:0];
		r_tv_w4[30:16] <= r_tv_w_ge_253_hi ? 15'h7F80 : {r_tv_we, tv_w_s1[22:16]};
		if (st == S_TRIV && triv_step == 3'd1) begin
			r_wi[0] <= wi_s1;
			r_zi[0] <= zi_s1;
		end
		if (st == S_TRIV && triv_step == 3'd2) begin
			r_wi[1] <= wi_s1;
			r_zi[1] <= zi_s1;
		end
		if (st == S_TRIV && triv_step == 3'd3) begin
			r_wi[2] <= wi_s1;
			r_zi[2] <= zi_s1;
		end

		/* Stage 2 */
		if (st == S_TRIV && triv_step == 3'd2) begin
			r_bo_w4_x[0] <= bo_w4_x_w;
			r_bo_w4_y[0] <= bo_w4_y_w;
		end
		if (st == S_TRIV && triv_step == 3'd3) begin
			r_bo_w4_x[1] <= bo_w4_x_w;
			r_bo_w4_y[1] <= bo_w4_y_w;
		end
		if (st == S_TRIV && triv_step == 3'd4) begin
			r_bo_w4_x[2] <= bo_w4_x_w;
			r_bo_w4_y[2] <= bo_w4_y_w;
		end
	end

	wire [2:0] t0 = {r_wi[0] && okx_w && oky_w && !r_bo_w4_x[0] && !r_bo_w4_y[0], r_zi[0], r_wi[0]};
	wire [2:0] t1 = {r_wi[1] && okx_w && oky_w && !r_bo_w4_x[1] && !r_bo_w4_y[1], r_zi[1], r_wi[1]};
	wire [2:0] t2 = {r_wi[2] && okx_w && oky_w && !r_bo_w4_x[2] && !r_bo_w4_y[2], r_zi[2], r_wi[2]};
	wire [2:0] ta = t0 & (nv == 2'd1 ? 3'b111 : t1) & (nv == 2'd3 ? t2 : 3'b111);
	wire accept = &ta;
	wire guard = !ta[2];
	reg [2:0] r_t0;
	reg r_accept, r_guard;

	/* The polygon (only instantiated when ENABLE_CPOLY != 0) */
	reg ld_we;
	reg [3:0] r_ld_idx;
	assign ld_idx = r_ld_idx;
	reg cmd_valid;
	reg [2:0] cmd_plane;
	wire cmd_ready, cp_done;
	wire [3:0] n_out;
	reg [3:0] rd_idx;
	wire [223:0] rd_data;
	wire ld_we_s0;

	/* Pre-computed next control signals for ld_data (when ENABLE_CPOLY != 0) */
	wire ld_trig_triv = (st == S_TRIV) && (triv_step == 3'd5);
	wire ld_trig_load = (st == S_LOAD) && !ld_we && !ld_we_s0 && (ld1 < {2'd0, nv});
	wire ld_we_nxt = ld_trig_triv || ld_trig_load;
	wire [1:0] ld_sel_nxt = (st == S_TRIV) ? 2'd0 : ((r_ld_idx == 4'd0) ? 2'd1 : 2'd2);

	genvar g_s;
	generate
	if (ENABLE_CPOLY != 0) begin : gen_cpoly
`ifndef SYNTH_KINTEX_ULTRASCALE
		(* extract_reset = "no" *)
`endif
		reg [1:0] r_ld_sel_s [0:13];
		reg [13:0] r_ld_we_s;
		(* extract_reset = "no" *) reg [223:0] ld_data;
		reg r_ld_line;
		integer ls_i;
		always @(posedge clk or posedge rst_sync) begin
			if (rst_sync) begin
				r_ld_we_s <= 14'd0;
				r_ld_line <= 1'b0;
				for (ls_i = 0; ls_i < 14; ls_i = ls_i + 1)
					r_ld_sel_s[ls_i] <= 2'd0;
			end else if (sess_abort) begin
				r_ld_we_s <= 14'd0;
				r_ld_line <= (kind == 2'd1);
			end else begin
				r_ld_we_s <= {14{ld_we_nxt}};
				r_ld_line <= (kind == 2'd1);
				for (ls_i = 0; ls_i < 14; ls_i = ls_i + 1)
					r_ld_sel_s[ls_i] <= ld_sel_nxt;
			end
		end
		assign ld_we_s0 = r_ld_we_s[0];
		for (g_s = 0; g_s < 14; g_s = g_s + 1) begin : g_ld_slice
			wire [15:0] ld_mux = (r_ld_sel_s[g_s] == 2'd0) ? vv0[16 * g_s +: 16] :
				((r_ld_sel_s[g_s] == 2'd1) ? vv1[16 * g_s +: 16] : vv2[16 * g_s +: 16]);
			always @(posedge clk) begin
				if (r_ld_we_s[g_s])
					ld_data[16 * g_s +: 16] <= ld_mux;
			end
		end
		atg_rx_cpoly cpoly (.clk(clk), .rst_n(rst_n && !sess_abort), .vp(vp), .ld_we(ld_we), .ld_idx(ld_idx),
			.ld_data(ld_data), .ld_n({2'd0, nv}), .ld_line(r_ld_line),
			.cmd_valid(cmd_valid), .cmd_ready(cmd_ready), .cmd_plane(cmd_plane),
			.cmd_first(first), .done(cp_done), .n_out(n_out), .rd_idx(rd_idx),
			.rd_data(rd_data));
	end else begin : gen_no_cpoly
		assign ld_we_s0 = 1'b0;
		assign cmd_ready = 1'b1;
		assign cp_done = 1'b1;
		assign n_out = 4'd0;
		assign rd_data = 224'd0;
	end
	endgenerate

	/* the lowest plane still to cut */
	reg [2:0] pnext;
	always @(*) begin
		pnext = 3'd0;
		for (k = 6; k >= 0; k = k - 1)
			if (pl[k])
				pnext = k[2:0];
	end

	/*
	 * Sliced o0, o1, o2 output primitive registers:
	 *   - Positions [127:0] use 8 x 16-bit slices (always).
	 *   - Weights [223:128] use 6 x 16-bit slices when ENABLE_CPOLY != 0,
	 *     or a 2-bit mode register reconstructing exact constant weights when ENABLE_CPOLY == 0.
	 */
	localparam integer OUT_SLICES = (ENABLE_CPOLY != 0) ? 14 : 8;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`else
	(* keep = "true" *)
`endif
	reg [1:0] r_osel0_s [0:OUT_SLICES-1];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`else
	(* keep = "true" *)
`endif
	reg [1:0] r_osel1_s [0:OUT_SLICES-1];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`else
	(* keep = "true" *)
`endif
	reg [1:0] r_osel2_s [0:OUT_SLICES-1];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`endif
	reg [1:0] r_ovv1_s [0:OUT_SLICES-1];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`endif
	reg [1:0] r_ovv2_s [0:OUT_SLICES-1];
	(* max_fanout = 16 *) reg [OUT_SLICES-1:0] r_owe0_s, r_owe1_s, r_owe2_s;

	wire [223:0] raw_o0 = {64'd0, ONE, ONE, rw[2], rw[1], rw[0]};
	wire [223:0] raw_o1 = {32'd0, ONE, 32'd0, ONE, rw[5], rw[4], rw[3]};
	wire [223:0] raw_o2 = {ONE, 64'd0, ONE, rw[8], rw[7], rw[6]};

	generate
	for (g_s = 0; g_s < 8; g_s = g_s + 1) begin : g_out_pos_slice
		wire [15:0] vv_o0 = vv0[16 * g_s +: 16];
		wire [15:0] vv_o1 = (r_ovv1_s[g_s] == 2'd0) ? vv0[16 * g_s +: 16] : vv1[16 * g_s +: 16];
		wire [15:0] vv_o2 = (r_ovv2_s[g_s] == 2'd0) ? vv0[16 * g_s +: 16] :
			((r_ovv2_s[g_s] == 2'd1) ? vv1[16 * g_s +: 16] : vv2[16 * g_s +: 16]);

		wire [15:0] mux_o0 = (r_osel0_s[g_s] == 2'd0) ? EMPTY[16 * g_s +: 16] :
			((r_osel0_s[g_s] == 2'd1) ? raw_o0[16 * g_s +: 16] :
			((ENABLE_CPOLY == 0 || r_osel0_s[g_s] == 2'd2) ? vv_o0 : rd_data[16 * g_s +: 16]));
		wire [15:0] mux_o1 = (r_osel1_s[g_s] == 2'd0) ? EMPTY[16 * g_s +: 16] :
			((r_osel1_s[g_s] == 2'd1) ? raw_o1[16 * g_s +: 16] :
			((ENABLE_CPOLY == 0 || r_osel1_s[g_s] == 2'd2) ? vv_o1 : rd_data[16 * g_s +: 16]));
		wire [15:0] mux_o2 = (r_osel2_s[g_s] == 2'd0) ? EMPTY[16 * g_s +: 16] :
			((r_osel2_s[g_s] == 2'd1) ? raw_o2[16 * g_s +: 16] :
			((ENABLE_CPOLY == 0 || r_osel2_s[g_s] == 2'd2) ? vv_o2 : rd_data[16 * g_s +: 16]));

		always @(posedge clk) begin
			if (r_owe0_s[g_s])
				o0_pos[16 * g_s +: 16] <= mux_o0;
			if (r_owe1_s[g_s])
				o1_pos[16 * g_s +: 16] <= mux_o1;
			if (r_owe2_s[g_s])
				o2_pos[16 * g_s +: 16] <= mux_o2;
		end
	end

	if (ENABLE_CPOLY != 0) begin : g_out_wt_full
		(* extract_reset = "no" *) reg [95:0] o0_wt, o1_wt, o2_wt;
		for (g_s = 8; g_s < 14; g_s = g_s + 1) begin : g_out_wt_slice
			localparam integer WOFF = 16 * (g_s - 8);
			wire [15:0] vv_o0 = vv0[16 * g_s +: 16];
			wire [15:0] vv_o1 = (r_ovv1_s[g_s] == 2'd0) ? vv0[16 * g_s +: 16] : vv1[16 * g_s +: 16];
			wire [15:0] vv_o2 = (r_ovv2_s[g_s] == 2'd0) ? vv0[16 * g_s +: 16] :
				((r_ovv2_s[g_s] == 2'd1) ? vv1[16 * g_s +: 16] : vv2[16 * g_s +: 16]);

			wire [15:0] mux_o0 = (r_osel0_s[g_s] == 2'd0) ? EMPTY[16 * g_s +: 16] :
				((r_osel0_s[g_s] == 2'd1) ? raw_o0[16 * g_s +: 16] :
				((r_osel0_s[g_s] == 2'd2) ? vv_o0 : rd_data[16 * g_s +: 16]));
			wire [15:0] mux_o1 = (r_osel1_s[g_s] == 2'd0) ? EMPTY[16 * g_s +: 16] :
				((r_osel1_s[g_s] == 2'd1) ? raw_o1[16 * g_s +: 16] :
				((r_osel1_s[g_s] == 2'd2) ? vv_o1 : rd_data[16 * g_s +: 16]));
			wire [15:0] mux_o2 = (r_osel2_s[g_s] == 2'd0) ? EMPTY[16 * g_s +: 16] :
				((r_osel2_s[g_s] == 2'd1) ? raw_o2[16 * g_s +: 16] :
				((r_osel2_s[g_s] == 2'd2) ? vv_o2 : rd_data[16 * g_s +: 16]));

			always @(posedge clk) begin
				if (r_owe0_s[g_s])
					o0_wt[WOFF +: 16] <= mux_o0;
				if (r_owe1_s[g_s])
					o1_wt[WOFF +: 16] <= mux_o1;
				if (r_owe2_s[g_s])
					o2_wt[WOFF +: 16] <= mux_o2;
			end
		end
		assign o0 = {o0_wt, o0_pos};
		assign o1 = {o1_wt, o1_pos};
		assign o2 = {o2_wt, o2_pos};
	end else begin : g_out_wt_compact
		/* 2-bit weight mode: 0=empty, 1=point(v0,v0,v0), 2=line(v0,v1,v1), 3=tri/raw(v0,v1,v2) */
		(* extract_reset = "no" *) reg [1:0] r_owt_mode;
		always @(posedge clk) begin
			if (r_owe0_s[0])
				r_owt_mode <= (r_osel0_s[0] == 2'd0) ? 2'd0 :
					(r_osel0_s[0] == 2'd1) ? 2'd3 :
					(r_ovv2_s[0] == 2'd0) ? 2'd1 :
					(r_ovv2_s[0] == 2'd1) ? 2'd2 : 2'd3;
		end
		wire [95:0] o0_wt = {64'd0, (r_owt_mode != 2'd0) ? ONE : 32'd0};
		wire [95:0] o1_wt = {32'd0, (r_owt_mode[1]) ? ONE : 32'd0, (r_owt_mode == 2'd1) ? ONE : 32'd0};
		wire [95:0] o2_wt = {(r_owt_mode == 2'd3) ? ONE : 32'd0, (r_owt_mode == 2'd2) ? ONE : 32'd0, (r_owt_mode == 2'd1) ? ONE : 32'd0};
		assign o0 = {o0_wt, o0_pos};
		assign o1 = {o1_wt, o1_pos};
		assign o2 = {o2_wt, o2_pos};
	end
	endgenerate

	genvar g;
	generate
	for (g = 0; g < 4; g = g + 1) begin : g_pos
		assign cl_tri[32 * g +: 32] = o0[32 * g +: 32];
		assign cl_tri[128 + 32 * g +: 32] = o1[32 * g +: 32];
		assign cl_tri[256 + 32 * g +: 32] = o2[32 * g +: 32];
	end
	for (g = 0; g < 3; g = g + 1) begin : g_wt
		assign cl_tri[384 + 32 * g +: 32] = o0[128 + 32 * g +: 32];
		assign cl_tri[480 + 32 * g +: 32] = o1[128 + 32 * g +: 32];
		assign cl_tri[576 + 32 * g +: 32] = o2[128 + 32 * g +: 32];
	end
	endgenerate
	assign cl_tri[701:672] = r_out_hdr;

	/* PT reads: vertex rd_n / 4, word rd_n % 4 (plus v0 words 68..70 for rd_n=12..14). */
	assign pt_rd = (st == S_READ) && !rd_end && !pt_busy && !sess_abort;
	assign pt_idx = (rd_n >= 4'd12) ? ent[7:0] :
		(rd_n[3:2] == 2'd0 ? ent[7:0] : rd_n[3:2] == 2'd1 ? ent[15:8] : ent[23:16]);
	assign pt_word = (rd_n == 4'd12) ? 7'd68 :
		(rd_n == 4'd13) ? 7'd69 :
		(rd_n == 4'd14) ? 7'd70 : {5'd0, rd_n[1:0]};
	reg raw_kick_pend;
	wire raw_kick_eff = raw_kick || raw_kick_pend;
	assign prim_ready = (st == S_IDLE) && !sess_abort && !raw_kick_eff;
	assign busy = (st != S_IDLE) || raw_kick_pend;

	/* Pre-computed next control signals for o0/o1/o2 slices */
	wire rk_ent_lo, rk_ent_hi, rk_trig, rk_fsm;
	wire cr_st, cr_pl, cr_val;
`ifdef SYNTH_KINTEX7
	LUT1 #(.INIT(2'h2)) u_rkel (.I0(raw_kick_eff), .O(rk_ent_lo));
	LUT1 #(.INIT(2'h2)) u_rkeh (.I0(raw_kick_eff), .O(rk_ent_hi));
	LUT1 #(.INIT(2'h2)) u_rktr (.I0(raw_kick_eff), .O(rk_trig));
	LUT1 #(.INIT(2'h2)) u_rkfs (.I0(raw_kick_eff), .O(rk_fsm));
	LUT1 #(.INIT(2'h2)) u_crst (.I0(cmd_ready), .O(cr_st));
	LUT1 #(.INIT(2'h2)) u_crpl (.I0(cmd_ready), .O(cr_pl));
	LUT1 #(.INIT(2'h2)) u_crvl (.I0(cmd_ready), .O(cr_val));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign rk_ent_lo = raw_kick_eff;
	assign rk_ent_hi = raw_kick_eff;
	assign rk_trig = raw_kick_eff;
	assign rk_fsm = raw_kick_eff;
	assign cr_st = cmd_ready;
	assign cr_pl = cmd_ready;
	assign cr_val = cmd_ready;
`else
	assign rk_ent_lo = raw_kick_eff; assign rk_ent_hi = raw_kick_eff;
	assign rk_trig = raw_kick_eff; assign rk_fsm = raw_kick_eff;
	assign cr_st = cmd_ready; assign cr_pl = cmd_ready; assign cr_val = cmd_ready;
`endif

	wire out_raw_trig   = (st == S_IDLE) && rk_trig && !sess_abort;
`ifdef CFG_HAS_GPC
	wire out_disc_trig  = (st == S_IDLE) && !rk_trig && prim_valid && !prim_is_end && discard && !sess_abort;
	reg end_mark_r, raw_end_pend;
`else
	wire out_disc_trig  = (st == S_IDLE) && !rk_trig && prim_valid && discard && !sess_abort;
`endif
	wire out_layer_drop = (st == S_TRIV) && (triv_step == 3'd6) && r_layer_drop;
	wire out_pt_ok      = (st == S_TRIV) && (triv_step == 3'd6) && !r_layer_drop && (kind == 2'd0) && (r_t0[1:0] == 2'b11);
	wire out_pt_drop    = (st == S_TRIV) && (triv_step == 3'd6) && !r_layer_drop && (kind == 2'd0) && (r_t0[1:0] != 2'b11);
	wire out_triv_acc   = (st == S_TRIV) && (triv_step == 3'd6) && !r_layer_drop && (kind != 2'd0) && r_accept;
	wire out_poly_drop  = !ENABLE_CPOLY && (st == S_TRIV) && (triv_step == 3'd6) && !r_layer_drop && (kind != 2'd0) && !r_accept;
	wire out_cwait_drop = (st == S_CWAIT) && cp_done && (n_out == 4'd0);
	wire out_all_trig   = out_raw_trig || out_disc_trig || out_layer_drop || out_pt_ok || out_pt_drop || out_triv_acc || out_poly_drop || out_cwait_drop;

	wire [1:0] osel_nxt_0 = (st == S_EMIT) ? 2'd3 :
		(out_raw_trig ? 2'd1 : ((out_pt_ok || out_triv_acc) ? 2'd2 : 2'd0));
	wire [1:0] osel_nxt_1 = (st == S_EMIT) ? 2'd3 :
		(out_raw_trig ? 2'd1 : ((out_pt_ok || out_triv_acc) ? 2'd2 : 2'd0));
	wire [1:0] osel_nxt_2 = (st == S_EMIT) ? 2'd3 :
		(out_raw_trig ? 2'd1 : ((out_pt_ok || out_triv_acc) ? 2'd2 : 2'd0));
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire [1:0] osel_nxt_lo_0 = osel_nxt_0;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire [1:0] osel_nxt_hi_0 = osel_nxt_0;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire [1:0] osel_nxt_lo_1 = osel_nxt_1;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire [1:0] osel_nxt_hi_1 = osel_nxt_1;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire [1:0] osel_nxt_lo_2 = osel_nxt_2;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire [1:0] osel_nxt_hi_2 = osel_nxt_2;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire [1:0] ovv_nxt_lo  = out_pt_ok ? 2'd0 : ((kind == 2'd1) ? 2'd1 : 2'd2);
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire [1:0] ovv_nxt_hi  = out_pt_ok ? 2'd0 : ((kind == 2'd1) ? 2'd1 : 2'd2);
	wire owe0_nxt = out_all_trig || (st == S_EMIT && es == 3'd1);
	wire owe1_nxt = out_all_trig || (st == S_EMIT && es == 3'd2);
	wire owe2_nxt = out_all_trig || (st == S_EMIT && es == 3'd3);

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			r_owe0_s  <= {OUT_SLICES{1'b0}};
			r_owe1_s  <= {OUT_SLICES{1'b0}};
			r_owe2_s  <= {OUT_SLICES{1'b0}};
			for (s_idx = 0; s_idx < OUT_SLICES; s_idx = s_idx + 1) begin
				r_osel0_s[s_idx]  <= 2'd0;
				r_osel1_s[s_idx]  <= 2'd0;
				r_osel2_s[s_idx]  <= 2'd0;
				r_ovv1_s[s_idx]   <= 2'd0;
				r_ovv2_s[s_idx]   <= 2'd0;
			end
		end else if (sess_abort) begin
			r_owe0_s  <= {OUT_SLICES{1'b0}};
			r_owe1_s  <= {OUT_SLICES{1'b0}};
			r_owe2_s  <= {OUT_SLICES{1'b0}};
		end else begin
			r_owe0_s  <= {OUT_SLICES{owe0_nxt}};
			r_owe1_s  <= {OUT_SLICES{owe1_nxt}};
			r_owe2_s  <= {OUT_SLICES{owe2_nxt}};
			for (s_idx = 0; s_idx < OUT_SLICES; s_idx = s_idx + 1) begin
				if (s_idx < 7) begin
					r_osel0_s[s_idx] <= osel_nxt_lo_0;
					r_osel1_s[s_idx] <= osel_nxt_lo_1;
					r_osel2_s[s_idx] <= osel_nxt_lo_2;
					r_ovv1_s[s_idx]  <= ovv_nxt_lo;
					r_ovv2_s[s_idx]  <= ovv_nxt_lo;
				end else begin
					r_osel0_s[s_idx] <= osel_nxt_hi_0;
					r_osel1_s[s_idx] <= osel_nxt_hi_1;
					r_osel2_s[s_idx] <= osel_nxt_hi_2;
					r_ovv1_s[s_idx]  <= ovv_nxt_hi;
					r_ovv2_s[s_idx]  <= ovv_nxt_hi;
				end
			end
		end
	end

`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire ent_we_lo = (st == S_IDLE) && (rk_ent_lo || prim_valid);
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire ent_we_hi = (st == S_IDLE) && (rk_ent_hi || prim_valid);
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire hdr_we_lo = (st == S_OUT)  && !(cl_valid && cl_ready);
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire hdr_we_hi = (st == S_OUT)  && !(cl_valid && cl_ready);

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			ent              <= 24'd0;
			r_out_hdr        <= 30'd0;
			cur_draw_prim_id <= 32'd0;
			r_v0_pt68        <= 32'd0;
			r_v0_pt69        <= 32'd0;
			r_v0_pt70        <= 32'd0;
			r_sel_vp         <= 4'd0;
			r_sel_sc         <= 4'd0;
			r_layer_drop     <= 1'b0;
			r_out_pid_cur    <= 32'd0;
			r_out_layer_cur  <= 32'd0;
			r_out_vp_cur     <= 32'd0;
			r_out_prim_id    <= 32'd0;
			r_out_layer      <= 32'd0;
			r_out_vp_idx     <= 32'd0;
			r_out_sel_vp     <= 4'd0;
			r_out_sel_sc     <= 4'd0;
		end else if (sess_abort) begin
			r_sel_vp         <= 4'd0;
			r_sel_sc         <= 4'd0;
			r_layer_drop     <= 1'b0;
		end else begin
			if (st == S_IDLE && rk_fsm) begin
				r_sel_vp        <= 4'd0;
				r_sel_sc        <= 4'd0;
				r_layer_drop    <= 1'b0;
				r_out_pid_cur   <= 32'd0;
				r_out_layer_cur <= multiview_en ? {27'd0, view_idx} : 32'd0;
				r_out_vp_cur    <= 32'd0;
			end else if (st == S_IDLE && prim_valid) begin
				cur_draw_prim_id <= prim_id;
				r_v0_pt68        <= 32'd0;
				r_v0_pt69        <= 32'd0;
				r_v0_pt70        <= 32'd0;
				r_sel_vp         <= 4'd0;
				r_sel_sc         <= 4'd0;
				r_layer_drop     <= 1'b0;
				if (discard) begin
					r_out_pid_cur   <= prim_id;
					r_out_layer_cur <= 32'd0;
					r_out_vp_cur    <= 32'd0;
				end
			end
			if (st == S_READ && rd_v3) begin
				if (rd_k3 == 4'd12) r_v0_pt68 <= pt_rdata_b;
				if (rd_k3 == 4'd13) r_v0_pt69 <= pt_rdata_b;
				if (rd_k3 == 4'd14) r_v0_pt70 <= pt_rdata_b;
			end
			if (st == S_READ && rd_v3 && rd_k3 == rd_last_k) begin
				r_sel_vp <= sel_vp_w;
				r_sel_sc <= sel_sc_w;
			end
			if (st == S_TRIV && triv_step == 3'd0) begin
				r_out_pid_cur   <= v0_prim_32;
				r_out_layer_cur <= eff_layer_32;
				r_out_vp_cur    <= v0_vp_32;
				r_layer_drop    <= layer_drop_w;
			end
			if (ent_we_lo)
				ent[11:0]  <= rk_ent_lo ? 12'd0 : prim_vtx[11:0];
			if (ent_we_hi)
				ent[23:12] <= rk_ent_hi ? 12'd0 : prim_vtx[23:12];
			if (hdr_we_lo) begin
				r_out_hdr[15:0]  <= ent[15:0];
				r_out_prim_id    <= r_out_pid_cur;
				r_out_layer      <= r_out_layer_cur;
				r_out_vp_idx     <= r_out_vp_cur;
				r_out_sel_vp     <= r_sel_vp;
				r_out_sel_sc     <= r_sel_sc;
			end
			if (hdr_we_hi)
				r_out_hdr[29:16] <= {kind, raw, ofl ? fl : 3'd0, ent[23:16]};
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			raw_kick_pend <= 1'b0;
		end else if (sess_abort) begin
			raw_kick_pend <= 1'b0;
		end else if (st == S_IDLE && raw_kick_eff) begin
			raw_kick_pend <= 1'b0;
		end else if (st != S_IDLE && raw_kick) begin
			raw_kick_pend <= 1'b1;
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			r_rd_v    <= 3'b000;
			r_rd_k1   <= 4'd0;
			r_rd_k2   <= 4'd0;
			r_rd_k3   <= 4'd0;
			ld_we     <= 1'b0;
			st        <= S_IDLE;
			cl_valid  <= 1'b0;
			cl_last   <= 1'b0;
`ifdef CFG_HAS_GPC
			cl_end_mark  <= 1'b0;
			end_mark_r   <= 1'b0;
			raw_end_pend <= 1'b0;
`endif
			cmd_valid <= 1'b0;
			triv_step <= 3'd0;
			r_t0      <= 3'd0;
			r_accept  <= 1'b0;
			r_guard   <= 1'b0;
			r_ld_idx  <= 4'd0;
			fl        <= 3'd0;
			ofl       <= 1'b0;
			last      <= 1'b0;
			raw       <= 1'b0;
			kind      <= 2'd0;
			rd_n      <= 4'd0;
			pl        <= 7'd0;
			first     <= 1'b0;
			cmd_plane <= 3'd0;
			np        <= 4'd0;
			ti        <= 4'd0;
			es        <= 3'd0;
			rd_idx    <= 4'd0;
		end else if (sess_abort) begin
			r_rd_v    <= 3'b000;
			ld_we     <= 1'b0;
			st        <= S_IDLE;
			cl_valid  <= 1'b0;
			cl_last   <= 1'b0;
`ifdef CFG_HAS_GPC
			cl_end_mark  <= 1'b0;
			end_mark_r   <= 1'b0;
			raw_end_pend <= 1'b0;
`endif
			cmd_valid <= 1'b0;
			triv_step <= 3'd0;
			rd_n      <= 4'd0;
		end else begin
			r_rd_v  <= {r_rd_v[1:0], pt_rd};
			r_rd_k1 <= rd_n;
			r_rd_k2 <= r_rd_k1;
			r_rd_k3 <= r_rd_k2;
			ld_we   <= 1'b0;
			case (st)
		S_IDLE:
			if (rk_fsm) begin
				fl <= 3'd0;
				ofl <= 1'b1;
				last <= 1'b1;
				raw <= 1'b1;
				kind <= 2'd2;
`ifdef CFG_HAS_GPC
				end_mark_r <= 1'b0;
				raw_end_pend <= 1'b1;
`endif
				st <= S_OUT;
			end else if (prim_valid) begin
`ifdef CFG_HAS_GPC
				if (prim_is_end) begin
					fl <= 3'd0;
					ofl <= 1'b1;
					last <= 1'b1;
					raw <= 1'b0;
					kind <= 2'd2;
					end_mark_r <= 1'b1;
					raw_end_pend <= 1'b0;
					st <= S_OUT;
				end else begin
`endif
				fl <= prim_free;
				ofl <= 1'b1;
				last <= prim_last;
				raw <= 1'b0;
				kind <= prim_vtx[25:24] == 2'd3 ? 2'd2 : prim_vtx[25:24];
				rd_n <= 4'd0;
`ifdef CFG_HAS_GPC
				end_mark_r <= 1'b0;
				raw_end_pend <= 1'b0;
`endif
				if (discard) begin
					kind <= 2'd2;
					st <= S_OUT;
				end else
					st <= S_READ;
`ifdef CFG_HAS_GPC
				end
`endif
			end
		S_READ: begin
			if (pt_rd)
				rd_n <= (exp_any && (rd_n == rd_lim_m1)) ? 4'd12 : rd_n1;
			if (rd_v3 && rd_k3 == rd_last_k) begin
				triv_step <= 3'd0;
				st <= S_TRIV;
			end
		end
		S_TRIV: begin
			if (triv_step != 3'd6) begin
				triv_step <= {triv_step[2] ^ (triv_step[1] & triv_step[0]),
				              triv_step[1] ^ triv_step[0],
				              ~triv_step[0]};
				if (triv_step == 3'd5) begin
					r_t0 <= t0;
					r_accept <= accept;
					r_guard <= guard;
				end
			end else begin
				triv_step <= 3'd0;
				if (r_layer_drop) begin
					kind <= 2'd2;
					ofl <= 1'b1;
					st <= S_OUT;
				end else if (kind == 2'd0) begin
					/* a point: planes 0-2 only */
					if (r_t0[1:0] != 2'b11)
						kind <= 2'd2;
					st <= S_OUT;
				end else if (r_accept) begin
					st <= S_OUT;
				end else if (!ENABLE_CPOLY) begin
					kind <= 2'd2;
					st <= S_OUT;
				end else begin
					pl <= {{4{r_guard}}, p_far, p_near, 1'b1} & PL_MUT;
					first <= 1'b1;
					ld_we <= 1'b1;
					r_ld_idx <= 4'd0;
					st <= S_LOAD;
				end
			end
		end
		S_LOAD:
			if (ld_we_s0) begin
				ld_we <= 1'b1;
				r_ld_idx <= ld1;
			end else if (!ld_we && !((kind == 2'd1 && r_ld_idx == 4'd0) || (kind == 2'd2 && r_ld_idx[3:1] == 3'd0))) begin
				st <= S_CMD;
			end
		S_CMD:
			if (cmd_valid) begin
				if (cr_val) begin
					cmd_valid <= 1'b0;
					first <= 1'b0;
				end
				if (cr_pl)
					pl[cmd_plane] <= 1'b0;
				if (cr_st)
					st <= S_CWAIT;
			end else if (pl == 7'd0) begin
				np <= n_out;
				ti <= 4'd1;
				es <= 3'd0;
				st <= S_EMIT;
			end else begin
				cmd_valid <= 1'b1;
				cmd_plane <= pnext;
			end
		S_CWAIT:
			if (cp_done) begin
				if (n_out == 4'd0) begin
					kind <= 2'd2;
					ofl <= 1'b1;
					st <= S_OUT;
				end else
					st <= S_CMD;
			end
		S_EMIT: begin
			/* read v0, v_ti, v_ti+1 (a line: v0, v1, v1); rd_data is the
			 * word of rd_idx two cycles later */
			es <= es1;
			rd_idx <= es == 3'd0 ? 4'd0 : es == 3'd1 || kind == 2'd1 ? ti : ti1;
			if (es == 3'd4) begin
				ofl <= kind == 2'd1 || ti2 == np;
				st <= S_OUT;
			end
		end
		default:	/* S_OUT */
			if (cl_valid && cl_ready) begin
				cl_valid <= 1'b0;
`ifdef CFG_HAS_GPC
				if (raw_end_pend) begin
					raw_end_pend <= 1'b0;
					end_mark_r <= 1'b1;
				end else if (ofl) begin
					end_mark_r <= 1'b0;
					st <= S_IDLE;
				end else begin
`else
				if (ofl)
					st <= S_IDLE;
				else begin
`endif
					ti <= ti1;
					es <= 3'd0;
					st <= S_EMIT;
				end
			end else begin
				cl_valid <= 1'b1;
				cl_last <= last && ofl;
`ifdef CFG_HAS_GPC
				cl_end_mark <= end_mark_r;
`endif
			end
		endcase
		end
	end
endmodule

`default_nettype wire
