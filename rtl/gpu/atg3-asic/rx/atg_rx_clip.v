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

module atg_rx_clip_asic #(
	parameter ENABLE_CPOLY = 1,
	parameter ENABLE_MULTIVIEWPORT = 0,
	parameter MAX_FB_LAYERS = 1
) (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [7:0] st_we_v,
	input wire [3:0] raw_kick_v,
	output wire [95:0] cl_valid_v,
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

	(* keep = "true", dont_touch = "true" *) reg [4:0] r_sa_l1;
	(* keep = "true", dont_touch = "true" *) reg [34:0] r_sa_int;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_sa_out;
	(* keep = "true", dont_touch = "true" *) reg r_cpoly_rst_n;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_sa_l1       <= 5'd0;
			r_sa_int      <= 35'd0;
			r_sa_out      <= 4'd0;
			r_cpoly_rst_n <= 1'b0;
		end else begin
			r_sa_l1          <= {5{sess_abort}};
			r_sa_int[6:0]    <= {7{r_sa_l1[0]}};
			r_sa_int[13:7]   <= {7{r_sa_l1[1]}};
			r_sa_int[20:14]  <= {7{r_sa_l1[2]}};
			r_sa_int[27:21]  <= {7{r_sa_l1[3]}};
			r_sa_int[34:28]  <= {7{r_sa_l1[4]}};
			r_sa_out         <= {4{sess_abort || r_sa_l1[0] || r_sa_int[0]}};
			r_cpoly_rst_n    <= !sess_abort;
		end
	end

	/* STATE: VIEWPORT 0x050-0x053 (16-entry array when ENABLE_MULTIVIEWPORT != 0),
	 * DEPTH_CLAMP 0x059, RAST_MODE[6], VIEWPORT_IDX 0x065, S_VIEW_IDX 0x02B,
	 * S_VP_SC_CNT 0x02D, S_RX_VTX_EXP_FLAGS 0x1FA, and DRAW_RAW's words 0x1E0-0x1E8. */
	(* extract_reset = "no" *) reg [31:0] rw [0:8];
	localparam [2:0] S_IDLE = 3'd0, S_READ = 3'd1, S_TRIV = 3'd2, S_LOAD = 3'd3,
		S_CMD = 3'd4, S_CWAIT = 3'd5, S_EMIT = 3'd6, S_OUT = 3'd7;
	(* max_fanout = 16 *) reg [2:0] st;
	reg raw;
	reg [4:0] view_idx;
	(* keep = "true", dont_touch = "true" *) reg [3:0] multiview_en_r;
	(* keep = "true", dont_touch = "true" *) reg multiview_en_c;
	reg [11:0] fb_layers;
	reg [4:0] active_vp_cnt;
	reg [4:0] active_sc_cnt;
	(* keep = "true", dont_touch = "true" *) reg [3:0] exp_layer_r, exp_vp_idx_r;
	(* keep = "true", dont_touch = "true" *) reg [7:0] exp_prim_id_r;
	(* keep = "true", dont_touch = "true" *) reg exp_layer_c, exp_vp_idx_c, exp_prim_id_c;
	reg [3:0] r_sel_vp, r_sel_sc;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_sel_vp_s_a [0:7];
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_sel_vp_s_b [0:7];
	reg [31:0] r_v0_pt68, r_v0_pt69, r_v0_pt70;
	reg r_v0_pt68_hi_nz, r_v0_pt69_hi_z;
	reg [31:0] cur_draw_prim_id;
	reg [31:0] r_out_pid_cur, r_out_layer_cur, r_out_vp_cur;
	reg [31:0] r_out_prim_id, r_out_layer, r_out_vp_idx;
	reg [3:0] r_out_sel_vp, r_out_sel_sc;
	reg r_layer_drop;
	(* keep = "true", dont_touch = "true" *) reg [11:0] r_meta_is_raw, r_meta_is_disc;
	(* keep = "true", dont_touch = "true" *) reg [1:0] r_we_pt68, r_we_pt69, r_we_pt70;
	(* keep = "true", dont_touch = "true" *) reg [6:0] r_we_triv0, r_hdr_meta_we;

	(* keep = "true", dont_touch = "true" *) reg [95:0] r_cl_valid_v;
	(* keep = "true", dont_touch = "true" *) reg [7:0]  r_cl_valid_rep;
	(* keep = "true", dont_touch = "true" *) reg [7:0]  r_cl_is_out;
	(* keep = "true" *) wire enter_out_w, stay_out_w, nx_cl_is_out;
	assign cl_valid_v = r_cl_valid_v;
	genvar gcl;
	generate
		for (gcl = 0; gcl < 8; gcl = gcl + 1) begin : g_clv_chunk
			(* keep = "true" *) wire clv_nxt_k = r_cl_is_out[gcl] ? !(r_cl_valid_rep[gcl] && cl_ready) : r_cl_valid_rep[gcl];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					r_cl_valid_v[12 * gcl +: 12] <= 12'd0;
					r_cl_valid_rep[gcl]          <= 1'b0;
					r_cl_is_out[gcl]             <= 1'b0;
				end else if (r_sa_int[gcl]) begin
					r_cl_valid_v[12 * gcl +: 12] <= 12'd0;
					r_cl_valid_rep[gcl]          <= 1'b0;
					r_cl_is_out[gcl]             <= 1'b0;
				end else begin
					r_cl_valid_v[12 * gcl +: 12] <= {12{clv_nxt_k}};
					r_cl_valid_rep[gcl]          <= clv_nxt_k;
					r_cl_is_out[gcl]             <= nx_cl_is_out;
				end
			end
		end
	endgenerate
	(* keep = "true", dont_touch = "true" *) reg [8:0] r_rw_hit_b0, r_rw_hit_b1, r_rw_hit_b2, r_rw_hit_b3;
	(* keep = "true", dont_touch = "true" *) reg [8:0] r_rw_fwd_b0, r_rw_fwd_b1, r_rw_fwd_b2, r_rw_fwd_b3;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [31:0] r_rw_wdata_wr, r_rw_wdata_fwd;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_st_we_rw;
	wire [31:0] rw_eff [0:8];
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_rw_hit_b0 <= 9'd0; r_rw_hit_b1 <= 9'd0; r_rw_hit_b2 <= 9'd0; r_rw_hit_b3 <= 9'd0;
			r_rw_fwd_b0 <= 9'd0; r_rw_fwd_b1 <= 9'd0; r_rw_fwd_b2 <= 9'd0; r_rw_fwd_b3 <= 9'd0;
			r_st_we_rw  <= 4'd0;
		end else begin
			r_st_we_rw <= st_we_v[3:0];
			for (s_idx = 0; s_idx < 9; s_idx = s_idx + 1) begin
				if (s_idx < 5) begin
					r_rw_hit_b0[s_idx] <= st_we_v[0] && (st_idx == GHCI_S_RAW + s_idx[8:0]);
					r_rw_hit_b1[s_idx] <= st_we_v[1] && (st_idx == GHCI_S_RAW + s_idx[8:0]);
					r_rw_hit_b2[s_idx] <= st_we_v[2] && (st_idx == GHCI_S_RAW + s_idx[8:0]);
					r_rw_hit_b3[s_idx] <= st_we_v[3] && (st_idx == GHCI_S_RAW + s_idx[8:0]);
					r_rw_fwd_b0[s_idx] <= st_we_v[0] && (st_idx == GHCI_S_RAW + s_idx[8:0]);
					r_rw_fwd_b1[s_idx] <= st_we_v[1] && (st_idx == GHCI_S_RAW + s_idx[8:0]);
					r_rw_fwd_b2[s_idx] <= st_we_v[2] && (st_idx == GHCI_S_RAW + s_idx[8:0]);
					r_rw_fwd_b3[s_idx] <= st_we_v[3] && (st_idx == GHCI_S_RAW + s_idx[8:0]);
				end else begin
					r_rw_hit_b0[s_idx] <= st_we_v[4] && (st_idx == GHCI_S_RAW + s_idx[8:0]);
					r_rw_hit_b1[s_idx] <= st_we_v[5] && (st_idx == GHCI_S_RAW + s_idx[8:0]);
					r_rw_hit_b2[s_idx] <= st_we_v[6] && (st_idx == GHCI_S_RAW + s_idx[8:0]);
					r_rw_hit_b3[s_idx] <= st_we_v[7] && (st_idx == GHCI_S_RAW + s_idx[8:0]);
					r_rw_fwd_b0[s_idx] <= st_we_v[4] && (st_idx == GHCI_S_RAW + s_idx[8:0]);
					r_rw_fwd_b1[s_idx] <= st_we_v[5] && (st_idx == GHCI_S_RAW + s_idx[8:0]);
					r_rw_fwd_b2[s_idx] <= st_we_v[6] && (st_idx == GHCI_S_RAW + s_idx[8:0]);
					r_rw_fwd_b3[s_idx] <= st_we_v[7] && (st_idx == GHCI_S_RAW + s_idx[8:0]);
				end
			end
		end
	end
	always @(posedge clk) begin
		if (st_we_v[0]) r_rw_wdata_wr[7:0]   <= st_wdata[7:0];
		if (st_we_v[1]) r_rw_wdata_wr[15:8]  <= st_wdata[15:8];
		if (st_we_v[2]) r_rw_wdata_wr[23:16] <= st_wdata[23:16];
		if (st_we_v[3]) r_rw_wdata_wr[31:24] <= st_wdata[31:24];
		if (st_we_v[4]) r_rw_wdata_fwd[7:0]   <= st_wdata[7:0];
		if (st_we_v[5]) r_rw_wdata_fwd[15:8]  <= st_wdata[15:8];
		if (st_we_v[6]) r_rw_wdata_fwd[23:16] <= st_wdata[23:16];
		if (st_we_v[7]) r_rw_wdata_fwd[31:24] <= st_wdata[31:24];
	end
	wire [127:0] r_vp;
	wire [127:0] vp = r_vp;

	reg [1:0] dc;
	reg r_p_near, r_p_far;
	reg discard;
	integer s_idx;

	wire [31:0] st_wdata_rw = st_wdata;
	wire [15:0] st_wdata_vp [0:7];
	genvar g_rw, g_vs, g_ve;
	generate

	for (g_rw = 0; g_rw < 9; g_rw = g_rw + 1) begin : g_rw_word
		localparam [8:0] WORD_ADDR = GHCI_S_RAW + g_rw;
		wire rw_hit = st_we && (st_idx == WORD_ADDR);
		wire rw_hit_lo, rw_hit_hi;
		always @(posedge clk) begin
			if (r_rw_hit_b0[g_rw]) rw[g_rw][7:0]   <= r_rw_wdata_wr[7:0];
			if (r_rw_hit_b1[g_rw]) rw[g_rw][15:8]  <= r_rw_wdata_wr[15:8];
			if (r_rw_hit_b2[g_rw]) rw[g_rw][23:16] <= r_rw_wdata_wr[23:16];
			if (r_rw_hit_b3[g_rw]) rw[g_rw][31:24] <= r_rw_wdata_wr[31:24];
		end
		assign rw_eff[g_rw] = {
			r_rw_fwd_b3[g_rw] ? r_rw_wdata_fwd[31:24] : rw[g_rw][31:24],
			r_rw_fwd_b2[g_rw] ? r_rw_wdata_fwd[23:16] : rw[g_rw][23:16],
			r_rw_fwd_b1[g_rw] ? r_rw_wdata_fwd[15:8]  : rw[g_rw][15:8],
			r_rw_fwd_b0[g_rw] ? r_rw_wdata_fwd[7:0]   : rw[g_rw][7:0]
		};
		wire unused_rw_hit = &{1'b0, rw_hit, r_st_we_rw};
	end

	/* 16-entry multi-viewport path (GHCI 1.1 MAX_VIEWPORTS > 1):
	 * 1-cycle staged writes (split 0..7 / 8..15) and nibble-replicated 4:1 -> 4:1 read muxes keep every net FO <= 12. */
	if (ENABLE_MULTIVIEWPORT != 0) begin : g_vp_mvp
		(* ram_style = "registers", extract_reset = "no" *) reg [15:0] vp_arr [0:7][0:15];
		(* extract_reset = "no" *) reg [15:0] r_vp_l1 [0:7][0:3];
		(* keep = "true", dont_touch = "true" *) reg [3:0] vp_idx;
		(* keep = "true", dont_touch = "true" *) reg [3:0] r_vp_idx_wa [0:7];
		(* keep = "true", dont_touch = "true" *) reg [3:0] r_vp_idx_wb [0:7];
		(* keep = "true", dont_touch = "true" *) reg [7:0] r_vp_we_a, r_vp_we_b;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [15:0] r_vp_wd_a [0:3];
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [15:0] r_vp_wd_b [0:3];
		(* keep = "true", dont_touch = "true" *) reg [1:0] r_vp_idx_r [0:7][0:3][0:3];
		(* keep = "true", dont_touch = "true" *) reg [1:0] r_vp_rd_hi_d [0:7][0:3];
		(* keep = "true", dont_touch = "true" *) reg [1:0] r_vp_idx_hi [0:7][0:3];
		(* extract_reset = "no" *) reg [127:0] r_vp_mvp;
		assign r_vp = r_vp_mvp;

		always @(posedge clk) begin
			r_vp_wd_a[0] <= st_wdata[15:0];  r_vp_wd_b[0] <= st_wdata[15:0];
			r_vp_wd_a[1] <= st_wdata[31:16]; r_vp_wd_b[1] <= st_wdata[31:16];
			r_vp_wd_a[2] <= st_wdata[15:0];  r_vp_wd_b[2] <= st_wdata[15:0];
			r_vp_wd_a[3] <= st_wdata[31:16]; r_vp_wd_b[3] <= st_wdata[31:16];
		end

		genvar g_nb;
		for (g_vs = 0; g_vs < 8; g_vs = g_vs + 1) begin : g_vp_slice
			localparam [8:0] VP_WORD_ADDR = GHCI_S_VIEWPORT + (g_vs / 2);
			localparam integer HI = (g_vs % 2) * 16;
			localparam integer WD_S = (g_vs / 4) * 2 + (g_vs % 2);
			wire vp_s_we_a = st_we_v[g_vs] && (st_idx == VP_WORD_ADDR);
			wire vp_s_we_b = st_we_v[(g_vs + 4) % 8] && (st_idx == VP_WORD_ADDR);
			assign st_wdata_vp[g_vs] = st_wdata[HI +: 16];

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					r_vp_we_a[g_vs] <= 1'b0;
					r_vp_we_b[g_vs] <= 1'b0;
				end else begin
					r_vp_we_a[g_vs] <= vp_s_we_a;
					r_vp_we_b[g_vs] <= vp_s_we_b;
				end
			end

			for (g_ve = 0; g_ve < 16; g_ve = g_ve + 1) begin : g_ve_entry
				(* keep = "true" *) wire ve_we_lo = (g_ve < 8) ? (r_vp_we_a[g_vs] && (r_vp_idx_wa[g_vs] == g_ve[3:0])) :
				                                                 (r_vp_we_b[g_vs] && (r_vp_idx_wb[g_vs] == g_ve[3:0]));
				(* keep = "true" *) wire ve_we_hi = (g_ve < 8) ? (r_vp_we_a[g_vs] && (r_vp_idx_wa[g_vs] == g_ve[3:0])) :
				                                                 (r_vp_we_b[g_vs] && (r_vp_idx_wb[g_vs] == g_ve[3:0]));
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						vp_arr[g_vs][g_ve] <= 16'd0;
					end else begin
						if (ve_we_lo) vp_arr[g_vs][g_ve][7:0]  <= (g_ve < 8) ? r_vp_wd_a[WD_S][7:0]  : r_vp_wd_b[WD_S][7:0];
						if (ve_we_hi) vp_arr[g_vs][g_ve][15:8] <= (g_ve < 8) ? r_vp_wd_a[WD_S][15:8] : r_vp_wd_b[WD_S][15:8];
					end
				end
			end

			for (g_ve = 0; g_ve < 4; g_ve = g_ve + 1) begin : g_vp_mux1
				for (g_nb = 0; g_nb < 4; g_nb = g_nb + 1) begin : g_vp_nb1
					always @(posedge clk) begin
						r_vp_l1[g_vs][g_ve][4*g_nb +: 4] <= vp_arr[g_vs][{g_ve[1:0], r_vp_idx_r[g_vs][g_ve][g_nb]}][4*g_nb +: 4];
					end
				end
			end

			for (g_nb = 0; g_nb < 4; g_nb = g_nb + 1) begin : g_vp_mux2
				always @(posedge clk) begin
					r_vp_mvp[16 * g_vs + 4 * g_nb +: 4] <= r_vp_l1[g_vs][r_vp_idx_hi[g_vs][g_nb]][4*g_nb +: 4];
				end
			end
		end

		(* keep = "true", dont_touch = "true" *) reg [3:0] r_vp_idx_lo, r_vp_idx_hi_w;
		integer nb_i;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				vp_idx        <= 4'd0;
				r_vp_idx_lo   <= 4'd0;
				r_vp_idx_hi_w <= 4'd0;
				for (s_idx = 0; s_idx < 8; s_idx = s_idx + 1) begin
					r_vp_idx_wa[s_idx] <= 4'd0;
					r_vp_idx_wb[s_idx] <= 4'd0;
					for (nb_i = 0; nb_i < 4; nb_i = nb_i + 1) begin
						r_vp_rd_hi_d[s_idx][nb_i] <= 2'd0;
						r_vp_idx_hi[s_idx][nb_i]  <= 2'd0;
						r_vp_idx_r[s_idx][0][nb_i] <= 2'd0;
						r_vp_idx_r[s_idx][1][nb_i] <= 2'd0;
						r_vp_idx_r[s_idx][2][nb_i] <= 2'd0;
						r_vp_idx_r[s_idx][3][nb_i] <= 2'd0;
					end
				end
			end else begin
				if (st_we_v[0] && st_idx == GHCI_S_VIEWPORT_IDX) begin
					vp_idx        <= st_wdata[3:0];
					r_vp_idx_lo   <= st_wdata[3:0];
					r_vp_idx_hi_w <= st_wdata[3:0];
				end
				for (s_idx = 0; s_idx < 4; s_idx = s_idx + 1) begin
					r_vp_idx_wa[s_idx] <= r_vp_idx_lo;
					r_vp_idx_wb[s_idx] <= r_vp_idx_lo;
					for (nb_i = 0; nb_i < 4; nb_i = nb_i + 1) begin
						r_vp_rd_hi_d[s_idx][nb_i]  <= r_sel_vp_s_a[s_idx][3:2];
						r_vp_idx_hi[s_idx][nb_i]   <= r_vp_rd_hi_d[s_idx][nb_i];
						r_vp_idx_r[s_idx][0][nb_i] <= r_sel_vp_s_a[s_idx][1:0];
						r_vp_idx_r[s_idx][1][nb_i] <= r_sel_vp_s_a[s_idx][1:0];
						r_vp_idx_r[s_idx][2][nb_i] <= r_sel_vp_s_b[s_idx][1:0];
						r_vp_idx_r[s_idx][3][nb_i] <= r_sel_vp_s_b[s_idx][1:0];
					end
				end
				for (s_idx = 4; s_idx < 8; s_idx = s_idx + 1) begin
					r_vp_idx_wa[s_idx] <= r_vp_idx_hi_w;
					r_vp_idx_wb[s_idx] <= r_vp_idx_hi_w;
					for (nb_i = 0; nb_i < 4; nb_i = nb_i + 1) begin
						r_vp_rd_hi_d[s_idx][nb_i]  <= r_sel_vp_s_a[s_idx][3:2];
						r_vp_idx_hi[s_idx][nb_i]   <= r_vp_rd_hi_d[s_idx][nb_i];
						r_vp_idx_r[s_idx][0][nb_i] <= r_sel_vp_s_a[s_idx][1:0];
						r_vp_idx_r[s_idx][1][nb_i] <= r_sel_vp_s_a[s_idx][1:0];
						r_vp_idx_r[s_idx][2][nb_i] <= r_sel_vp_s_b[s_idx][1:0];
						r_vp_idx_r[s_idx][3][nb_i] <= r_sel_vp_s_b[s_idx][1:0];
					end
				end
			end
		end
	end else begin : g_vp_single
		(* extract_reset = "no" *) reg [127:0] r_vp_single;
		assign r_vp = r_vp_single;
		for (g_vs = 0; g_vs < 8; g_vs = g_vs + 1) begin : g_vp_slice
			localparam [8:0] VP_WORD_ADDR = GHCI_S_VIEWPORT + (g_vs / 2);
			localparam integer HI = (g_vs % 2) * 16;
			(* keep = "true", dont_touch = "true" *) wire vp_s_we_l = st_we_v[g_vs] && (st_idx == VP_WORD_ADDR);
			(* keep = "true", dont_touch = "true" *) wire vp_s_we_h = st_we_v[(g_vs + 4) % 8] && (st_idx == VP_WORD_ADDR);
			assign st_wdata_vp[g_vs] = st_wdata[HI +: 16];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					r_vp_single[16 * g_vs +: 8]     <= 8'd0;
					r_vp_single[16 * g_vs + 8 +: 8] <= 8'd0;
				end else begin
					if (vp_s_we_l) r_vp_single[16 * g_vs +: 8]     <= st_wdata_vp[g_vs][7:0];
					if (vp_s_we_h) r_vp_single[16 * g_vs + 8 +: 8] <= st_wdata_vp[g_vs][15:8];
				end
			end
		end
	end
	endgenerate

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			dc             <= 2'd0;
			r_p_near       <= 1'b1;
			r_p_far        <= 1'b0;
			discard        <= 1'b0;
			view_idx       <= 5'd0;
			multiview_en_r <= 4'd0;
			multiview_en_c <= 1'b0;
			fb_layers      <= 12'd1;
			active_vp_cnt  <= 5'd1;
			active_sc_cnt  <= 5'd1;
			exp_layer_r    <= 4'd0;
			exp_vp_idx_r   <= 4'd0;
			exp_prim_id_r  <= 8'd0;
			exp_layer_c    <= 1'b0;
			exp_vp_idx_c   <= 1'b0;
			exp_prim_id_c  <= 1'b0;
		end else begin
			if (st_we_v[7]) begin
				if (st_idx == GHCI_S_DEPTH_CLAMP) begin
					dc       <= st_wdata[1:0];
					r_p_near <= !st_wdata[1] || !st_wdata[0];
					r_p_far  <= st_wdata[1] && !st_wdata[0];
				end
				if (st_idx == GHCI_S_RAST_MODE)
					discard <= st_wdata[6];
				if (st_idx == S_VIEW_IDX) begin
					view_idx       <= st_wdata[4:0];
					multiview_en_r <= {4{st_wdata[8]}};
					multiview_en_c <= st_wdata[8];
					fb_layers      <= (st_wdata[20:9] == 12'd0) ? 12'd1 : st_wdata[20:9];
				end
				if (st_idx == S_VP_SC_CNT) begin
					active_vp_cnt <= (st_wdata[4:0] == 5'd0) ? 5'd1 : st_wdata[4:0];
					active_sc_cnt <= (st_wdata[12:8] == 5'd0) ? 5'd1 : st_wdata[12:8];
				end
				if (st_idx == S_RX_VTX_EXP_FLAGS) begin
					exp_layer_r   <= {4{st_wdata[0]}};
					exp_vp_idx_r  <= {4{st_wdata[1]}};
					exp_prim_id_r <= {8{st_wdata[2]}};
					exp_layer_c   <= st_wdata[0];
					exp_vp_idx_c  <= st_wdata[1];
					exp_prim_id_c <= st_wdata[2];
				end
			end
		end
	end

	wire p_near = r_p_near;
`ifdef MUT_FARCLIP
	localparam [6:0] PL_MUT = 7'b1111011;	/* the TB's mutation check: no far plane */
`elsif MUT_WCLIP
	localparam [6:0] PL_MUT = 7'b1111110;	/* no w plane */
`else
	localparam [6:0] PL_MUT = 7'b1111111;
`endif
	wire p_far = r_p_far;
	wire [1:0] unused_dc_w = dc;

	reg [23:0] ent;
	(* max_fanout = 16 *) reg [2:0] fl;
	(* max_fanout = 16 *) reg [1:0] kind;	/* 0 point, 1 line, 2 triangle */
	reg last;

	/* Vertex positions from PT (3 vertices x 128 bits); weights [223:128] are constant */
	(* extract_reset = "no" *) reg [127:0] vv_pos [0:2];
	wire [223:0] vv0 = {32'd0, 32'd0, ONE, vv_pos[0]};
	wire [223:0] vv1 = {32'd0, ONE, 32'd0, vv_pos[1]};
	wire [223:0] vv2 = {ONE, 32'd0, 32'd0, vv_pos[2]};

	(* max_fanout = 16 *) reg [3:0] rd_n;	/* PT words requested */
	(* shreg_extract = "no", max_fanout = 16 *) reg [2:0] r_rd_v;	/* PT read valid shift pipe (3-cycle latency) */
	(* shreg_extract = "no", max_fanout = 16 *) reg [3:0] r_rd_k1, r_rd_k2, r_rd_k3;	/* which word */
	wire rd_v3 = r_rd_v[2];
	wire [3:0] rd_k3 = r_rd_k3;
	assign pt_active = (st == S_READ) && (|r_rd_v);
	(* extract_reset = "no" *) reg [223:0] o0, o1, o2;	/* the output primitive */
	reg [29:0] r_out_hdr;
	assign cl_prim_id = r_out_prim_id;
	assign cl_layer   = r_out_layer;
	assign cl_vp_idx  = r_out_vp_idx;
	assign cl_sel_vp  = r_out_sel_vp;
	assign cl_sel_sc  = r_out_sel_sc;
	reg ofl;	/* it is the primitive's last output (it carries the flags) */
	(* max_fanout = 16 *) reg [6:0] pl;	/* planes still to cut */
	reg first;
	(* max_fanout = 16 *) reg [3:0] np;	/* the polygon's vertex count */
	(* max_fanout = 16 *) reg [3:0] ti;	/* EMIT: the fan triangle (v0, v_ti, v_ti+1) */
	(* max_fanout = 16 *) reg [2:0] es;	/* EMIT: read step */
	integer k;

	(* keep = "true", dont_touch = "true" *) reg [2:0] st_vv [0:3];
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_rd_v_vv;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_rd_k3_vv [0:3];
	wire [31:0] pt_rdata_b = pt_rdata;
	genvar g_v, g_w;
	generate
	for (g_v = 0; g_v < 3; g_v = g_v + 1) begin : g_vv_vtx
		for (g_w = 0; g_w < 4; g_w = g_w + 1) begin : g_vv_word
			localparam [3:0] WK = {g_v[1:0], g_w[1:0]};
			wire vvw_hit = (st == S_READ) && rd_v3 && (rd_k3 == WK);
			wire vvw_hit_lo, vvw_hit_hi;
			assign vvw_hit_lo = vvw_hit;
			assign vvw_hit_hi = vvw_hit;
			wire vvw_hit_b0 = (st_vv[0] == S_READ) && r_rd_v_vv[0] && (r_rd_k3_vv[0] == WK);
			wire vvw_hit_b1 = (st_vv[1] == S_READ) && r_rd_v_vv[1] && (r_rd_k3_vv[1] == WK);
			wire vvw_hit_b2 = (st_vv[2] == S_READ) && r_rd_v_vv[2] && (r_rd_k3_vv[2] == WK);
			wire vvw_hit_b3 = (st_vv[3] == S_READ) && r_rd_v_vv[3] && (r_rd_k3_vv[3] == WK);
			always @(posedge clk) begin
				if (vvw_hit_b0) vv_pos[g_v][32 * g_w +: 8]       <= pt_rdata_b[7:0];
				if (vvw_hit_b1) vv_pos[g_v][32 * g_w + 8 +: 8]   <= pt_rdata_b[15:8];
				if (vvw_hit_b2) vv_pos[g_v][32 * g_w + 16 +: 8]  <= pt_rdata_b[23:16];
				if (vvw_hit_b3) vv_pos[g_v][32 * g_w + 24 +: 8]  <= pt_rdata_b[31:24];
			end
		end
	end
	endgenerate

	wire [3:0] rd_lim = kind == 2'd0 ? 4'd4 : kind == 2'd1 ? 4'd8 : 4'd12;
	wire [3:0] rd_lim_m1 = kind == 2'd0 ? 4'd3 : kind == 2'd1 ? 4'd7 : 4'd11;
	wire exp_any = exp_layer_c || exp_vp_idx_c || exp_prim_id_c;
	wire [3:0] rd_last_k = exp_any ? 4'd14 : rd_lim_m1;
	wire rd_end = exp_any ? (rd_n == 4'd15) : (rd_n == rd_lim);

	wire [31:0] v0_layer_32 = {
		{8{exp_layer_r[3]}} & r_v0_pt68[31:24], {8{exp_layer_r[2]}} & r_v0_pt68[23:16],
		{8{exp_layer_r[1]}} & r_v0_pt68[15:8],  {8{exp_layer_r[0]}} & r_v0_pt68[7:0]
	};
	wire [31:0] v0_vp_32 = {
		{8{exp_vp_idx_r[3]}} & r_v0_pt69[31:24], {8{exp_vp_idx_r[2]}} & r_v0_pt69[23:16],
		{8{exp_vp_idx_r[1]}} & r_v0_pt69[15:8],  {8{exp_vp_idx_r[0]}} & r_v0_pt69[7:0]
	};
	wire [31:0] v0_prim_32;
	genvar g_pm;
	generate
	for (g_pm = 0; g_pm < 8; g_pm = g_pm + 1) begin : g_v0_prim_mux
		assign v0_prim_32[4*g_pm +: 4] = exp_prim_id_r[g_pm] ? r_v0_pt70[4*g_pm +: 4] : cur_draw_prim_id[4*g_pm +: 4];
	end
	endgenerate
	wire [31:0] eff_layer_32 = {
		{8{!multiview_en_r[3]}} & v0_layer_32[31:24],
		{8{!multiview_en_r[2]}} & v0_layer_32[23:16],
		{8{!multiview_en_r[1]}} & v0_layer_32[15:8],
		multiview_en_r[0] ? {3'd0, view_idx} : v0_layer_32[7:0]
	};
	wire [11:0] layer_cmp_d_unused;
	wire layer_lt_bo;
	am_sub #(.W(12)) u_layer_cmp (.a(eff_layer_32[11:0]), .b(fb_layers), .bi(1'b0), .d(layer_cmp_d_unused), .bo(layer_lt_bo));
	wire layer_drop_w = !multiview_en_c && ((exp_layer_c && r_v0_pt68_hi_nz) || !layer_lt_bo);
	wire [4:0] vp_cmp_d_unused, sc_cmp_d_unused;
	wire vp_lt_bo, sc_lt_bo;
	am_sub #(.W(5)) u_vp_cmp (.a(r_v0_pt69[4:0]), .b(active_vp_cnt), .bi(1'b0), .d(vp_cmp_d_unused), .bo(vp_lt_bo));
	am_sub #(.W(5)) u_sc_cmp (.a(r_v0_pt69[4:0]), .b(active_sc_cnt), .bi(1'b0), .d(sc_cmp_d_unused), .bo(sc_lt_bo));
	wire sel_vp_ok = (ENABLE_MULTIVIEWPORT != 0) && exp_vp_idx_c && r_v0_pt69_hi_z && vp_lt_bo;
	wire sel_sc_ok = (ENABLE_MULTIVIEWPORT != 0) && exp_vp_idx_c && r_v0_pt69_hi_z && sc_lt_bo;
	wire [3:0] sel_vp_w = sel_vp_ok ? r_v0_pt69[3:0] : 4'd0;
	wire [3:0] sel_sc_w = sel_sc_ok ? r_v0_pt69[3:0] : 4'd0;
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
	 * Pipelined trivial accept & guard-band test (0 Pre-CARRY4 LUTs, 0 Post-CARRY4 LUTs):
	 *   - Viewport guard-band check:
	 *       |x_off| <= 6144 (31'h45C00000), |x_scale| <= 2048 (31'h45000000)
	 *       |y_off| <= 6144 (31'h45C00000), |y_scale| <= 2048 (31'h45000000)
	 *     Since any value <= 31'h45C00000 has exponent <= 8'h8B != 8'hFF, it cannot be NaN.
	 */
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

	/* Per-vertex pipelined comparators for S_TRIV */
	wire [7:0] we_w [0:2];
	wire [2:0] we_co_unused;
	(* extract_reset = "no" *) reg [7:0] r_we [0:2];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [2:0] r_w_ge_253_lo, r_w_ge_253_hi;
	(* extract_reset = "no" *) reg [2:0] r_w_exp_ff, r_w_exp_nz, r_w_frac_nz;
	(* extract_reset = "no" *) reg [2:0] r_z_exp_ff, r_z_exp_nz, r_z_frac_nz;
	(* extract_reset = "no" *) reg [2:0] r_bo_w_eps, r_bo_w_z, r_bo_z_w;
	(* extract_reset = "no" *) reg [30:0] r_w4 [0:2];
	(* extract_reset = "no" *) reg [2:0] r_wi, r_zi;
	(* extract_reset = "no" *) reg [2:0] r_bo_w4_x, r_bo_w4_y;

	generate
	for (g_v = 0; g_v < 3; g_v = g_v + 1) begin : g_vtest
		wire [31:0] vx = vv_pos[g_v][31:0];
		wire [31:0] vy = vv_pos[g_v][63:32];
		wire [31:0] vz = vv_pos[g_v][95:64];
		wire [31:0] vw = vv_pos[g_v][127:96];

		am_add #(.W(8)) u_we (.a(vw[30:23]), .b(8'd2), .ci(1'b0), .s(we_w[g_v]), .co(we_co_unused[g_v]));

		wire [30:0] vt_sub_unused [0:4];
		wire bo_w_eps_w, bo_w_z_w, bo_z_w_w, bo_w4_x_w, bo_w4_y_w;
		am_sub #(.W(31)) u_w_eps (.a(vw[30:0]),    .b(EPS[30:0]), .bi(1'b0), .d(vt_sub_unused[0]), .bo(bo_w_eps_w));
		am_sub #(.W(31)) u_w_z   (.a(vw[30:0]),    .b(vz[30:0]),  .bi(1'b0), .d(vt_sub_unused[1]), .bo(bo_w_z_w));
		am_sub #(.W(31)) u_z_w   (.a(vz[30:0]),    .b(vw[30:0]),  .bi(1'b0), .d(vt_sub_unused[2]), .bo(bo_z_w_w));
		am_sub #(.W(31)) u_w4_x  (.a(r_w4[g_v]),   .b(vx[30:0]),  .bi(1'b0), .d(vt_sub_unused[3]), .bo(bo_w4_x_w));
		am_sub #(.W(31)) u_w4_y  (.a(r_w4[g_v]),   .b(vy[30:0]),  .bi(1'b0), .d(vt_sub_unused[4]), .bo(bo_w4_y_w));

		/* 2-LUT reductions for exponent/mantissa flags (0 CARRY4s) */
		(* keep = "true" *) wire w_fnz0 = |vw[5:0];
		(* keep = "true" *) wire w_fnz1 = |vw[11:6];
		(* keep = "true" *) wire w_fnz2 = |vw[17:12];
		(* keep = "true" *) wire w_fnz3 = |vw[22:18];
		(* keep = "true" *) wire z_fnz0 = |vz[5:0];
		(* keep = "true" *) wire z_fnz1 = |vz[11:6];
		(* keep = "true" *) wire z_fnz2 = |vz[17:12];
		(* keep = "true" *) wire z_fnz3 = |vz[22:18];
		(* keep = "true" *) wire w_ehi  = &vw[30:25];
		(* keep = "true" *) wire w_elo  = &vw[24:23];
		(* keep = "true" *) wire w_enz0 = |vw[30:27];
		(* keep = "true" *) wire w_enz1 = |vw[26:23];
		(* keep = "true" *) wire z_ehi  = &vz[30:27];
		(* keep = "true" *) wire z_elo  = &vz[26:23];
		(* keep = "true" *) wire z_enz0 = |vz[30:27];
		(* keep = "true" *) wire z_enz1 = |vz[26:23];

		(* keep = "true" *) wire w_nan_s1  = r_w_exp_ff[g_v] && r_w_frac_nz[g_v];
		(* keep = "true" *) wire z_nan_s1  = r_z_exp_ff[g_v] && r_z_frac_nz[g_v];
		(* keep = "true" *) wire zw_zero   = !r_z_exp_nz[g_v] && !r_z_frac_nz[g_v] && !r_w_exp_nz[g_v] && !r_w_frac_nz[g_v];
		(* keep = "true" *) wire cin_z_s1  = !z_nan_s1 && !(vz[31] && r_z_exp_nz[g_v]);
		(* keep = "true" *) wire fle_zw_m  = vz[31] ? (vw[31] ? !r_bo_z_w[g_v] : 1'b1) : (vw[31] ? zw_zero : !r_bo_w_z[g_v]);
		(* keep = "true" *) wire fle_zw_s1 = !z_nan_s1 && !w_nan_s1 && fle_zw_m;

		always @(posedge clk) begin
			/* Stage 0: direct from vv_pos and am_add/am_sub */
			r_we[g_v]        <= we_w[g_v];
			r_bo_w_eps[g_v]  <= bo_w_eps_w;
			r_bo_w_z[g_v]       <= bo_w_z_w;
			r_bo_z_w[g_v]       <= bo_z_w_w;
			r_w_ge_253_lo[g_v]  <= w_ehi && (vw[24] || vw[23]);
			r_w_ge_253_hi[g_v]  <= w_ehi && (vw[24] || vw[23]);
			r_w_exp_ff[g_v]     <= w_ehi && w_elo;
			r_w_exp_nz[g_v]     <= w_enz0 || w_enz1;
			r_w_frac_nz[g_v]    <= w_fnz0 || w_fnz1 || w_fnz2 || w_fnz3;
			r_z_exp_ff[g_v]     <= z_ehi && z_elo;
			r_z_exp_nz[g_v]     <= z_enz0 || z_enz1;
			r_z_frac_nz[g_v]    <= z_fnz0 || z_fnz1 || z_fnz2 || z_fnz3;

			/* Stage 1: w4, wi, zi */
			r_w4[g_v][15:0]     <= r_w_ge_253_lo[g_v] ? 16'h0000 : vw[15:0];
			r_w4[g_v][30:16]    <= r_w_ge_253_hi[g_v] ? 15'h7F80 : {r_we[g_v], vw[22:16]};
			r_wi[g_v]           <= !w_nan_s1 && !vw[31] && !r_bo_w_eps[g_v];
			r_zi[g_v]           <= (!p_near || cin_z_s1) && (!p_far || fle_zw_s1);

			/* Stage 2: direct from r_w4 - vx/vy am_sub */
			r_bo_w4_x[g_v]   <= bo_w4_x_w;
			r_bo_w4_y[g_v]   <= bo_w4_y_w;
		end
	end
	endgenerate

	wire [2:0] t0 = {r_wi[0] && r_okx && r_oky && !r_bo_w4_x[0] && !r_bo_w4_y[0], r_zi[0], r_wi[0]};
	wire [2:0] t1 = {r_wi[1] && r_okx && r_oky && !r_bo_w4_x[1] && !r_bo_w4_y[1], r_zi[1], r_wi[1]};
	wire [2:0] t2 = {r_wi[2] && r_okx && r_oky && !r_bo_w4_x[2] && !r_bo_w4_y[2], r_zi[2], r_wi[2]};
	wire [2:0] ta = t0 & (nv == 2'd1 ? 3'b111 : t1) & (nv == 2'd3 ? t2 : 3'b111);
	wire accept = &ta;
	wire guard = !ta[2];
	(* max_fanout = 16 *) reg [2:0] triv_step;
	reg [2:0] r_t0;
	reg r_accept, r_guard;

	/* The polygon (ld_data sliced into 32 x 7-bit slices for bounded fanout <= 14) */
	reg ld_we;
	reg [3:0] r_ld_idx;
	assign ld_idx = r_ld_idx;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [1:0] r_ld_sel_s [0:31];
	(* keep = "true", dont_touch = "true" *) reg [31:0] r_ld_we_s;
	(* keep = "true", dont_touch = "true" *) reg r_ld_we_fsm;
	(* extract_reset = "no" *) reg [223:0] ld_data;
	reg cmd_valid;
	(* keep = "true", dont_touch = "true" *) reg cmd_valid_cp;
	reg [2:0] cmd_plane;
	wire cmd_ready, cp_done;
	wire [3:0] n_out;
	reg [3:0] rd_idx;
	wire [223:0] rd_data;

	genvar g_s;
	generate
	for (g_s = 0; g_s < 32; g_s = g_s + 1) begin : g_ld_slice
		wire [6:0] ld_mux = (r_ld_sel_s[g_s] == 2'd0) ? vv0[7 * g_s +: 7] :
			((r_ld_sel_s[g_s] == 2'd1) ? vv1[7 * g_s +: 7] : vv2[7 * g_s +: 7]);
		always @(posedge clk) begin
			if (r_ld_we_s[g_s])
				ld_data[7 * g_s +: 7] <= ld_mux;
		end
	end
	endgenerate

	reg r_ld_line;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_ld_line <= 1'b0;
		else
			r_ld_line <= (kind == 2'd1);
	end

	generate
	if (ENABLE_CPOLY != 0) begin : gen_cpoly
		atg_rx_cpoly cpoly (.clk(clk), .rst_n(r_cpoly_rst_n), .vp(vp), .ld_we(ld_we), .ld_idx(ld_idx),
			.ld_data(ld_data), .ld_n({2'd0, nv}), .ld_line(r_ld_line),
			.cmd_valid(cmd_valid_cp), .cmd_ready(cmd_ready), .cmd_plane(cmd_plane),
			.cmd_first(first), .done(cp_done), .n_out(n_out), .rd_idx(rd_idx),
			.rd_data(rd_data));
	end else begin : gen_no_cpoly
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
	 * Sliced o0, o1, o2 output primitive registers (32 slices x 7 bits -> fanout <= 14):
	 *   r_osel{0,1,2}_s: 0 = EMPTY, 1 = RAW, 2 = VV, 3 = RD (rd_data)
	 *   r_ovv{1,2}_s:    0 = (vv0, vv0, vv0), 1 = (vv0, vv1, vv1), 2 = (vv0, vv1, vv2)
	 */
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [63:0] r_osel0_s;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [63:0] r_osel1_s;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [63:0] r_osel2_s;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [63:0] r_ovv1_s;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [63:0] r_ovv2_s;
	(* keep = "true", dont_touch = "true" *) reg [31:0] r_owe0_s, r_owe1_s, r_owe2_s;

	wire [223:0] raw_o0 = {64'd0, ONE, ONE, rw_eff[2], rw_eff[1], rw_eff[0]};
	wire [223:0] raw_o1 = {32'd0, ONE, 32'd0, ONE, rw_eff[5], rw_eff[4], rw_eff[3]};
	wire [223:0] raw_o2 = {ONE, 64'd0, ONE, rw_eff[8], rw_eff[7], rw_eff[6]};

	generate
	for (g_s = 0; g_s < 32; g_s = g_s + 1) begin : g_out_slice
		wire [6:0] vv_o0 = vv0[7 * g_s +: 7];
		(* keep = "true" *) wire [6:0] vv_o1 = (r_ovv1_s[2 * g_s +: 2] == 2'd0) ? vv0[7 * g_s +: 7] : vv1[7 * g_s +: 7];
		(* keep = "true" *) wire [6:0] vv_o2 = (r_ovv2_s[2 * g_s +: 2] == 2'd0) ? vv0[7 * g_s +: 7] :
			((r_ovv2_s[2 * g_s +: 2] == 2'd1) ? vv1[7 * g_s +: 7] : vv2[7 * g_s +: 7]);

		(* keep = "true" *) wire [6:0] mux_o0 = (r_osel0_s[2 * g_s +: 2] == 2'd0) ? EMPTY[7 * g_s +: 7] :
			((r_osel0_s[2 * g_s +: 2] == 2'd1) ? raw_o0[7 * g_s +: 7] :
			((r_osel0_s[2 * g_s +: 2] == 2'd2) ? vv_o0 : rd_data[7 * g_s +: 7]));
		(* keep = "true" *) wire [6:0] mux_o1 = (r_osel1_s[2 * g_s +: 2] == 2'd0) ? EMPTY[7 * g_s +: 7] :
			((r_osel1_s[2 * g_s +: 2] == 2'd1) ? raw_o1[7 * g_s +: 7] :
			((r_osel1_s[2 * g_s +: 2] == 2'd2) ? vv_o1 : rd_data[7 * g_s +: 7]));
		(* keep = "true" *) wire [6:0] mux_o2 = (r_osel2_s[2 * g_s +: 2] == 2'd0) ? EMPTY[7 * g_s +: 7] :
			((r_osel2_s[2 * g_s +: 2] == 2'd1) ? raw_o2[7 * g_s +: 7] :
			((r_osel2_s[2 * g_s +: 2] == 2'd2) ? vv_o2 : rd_data[7 * g_s +: 7]));

		always @(posedge clk) begin
			if (r_owe0_s[g_s])
				o0[7 * g_s +: 7] <= mux_o0;
			if (r_owe1_s[g_s])
				o1[7 * g_s +: 7] <= mux_o1;
			if (r_owe2_s[g_s])
				o2[7 * g_s +: 7] <= mux_o2;
		end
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
	assign pt_rd = (st == S_READ) && !rd_end && !pt_busy && !r_sa_out[0];
	assign pt_idx = (rd_n[3] && rd_n[2]) ? ent[7:0] :
		(rd_n[3:2] == 2'd0 ? ent[7:0] : rd_n[3:2] == 2'd1 ? ent[15:8] : ent[23:16]);
	assign pt_word = (rd_n == 4'd12) ? 7'd68 :
		(rd_n == 4'd13) ? 7'd69 :
		(rd_n == 4'd14) ? 7'd70 : {5'd0, rd_n[1:0]};
	reg raw_kick_pend;
	wire raw_kick_eff_fsm = raw_kick_v[3] || raw_kick_pend;
	assign prim_ready = (st == S_IDLE) && !r_sa_out[1] && !raw_kick_eff_fsm;
	assign busy = (st != S_IDLE) || raw_kick_pend;

	/* Pre-computed next control signals for ld_data and o0/o1/o2 slices */
	(* keep = "true", dont_touch = "true" *) reg [2:0] st_sl_a0, st_sl_a1, st_sl_a2;
	(* keep = "true", dont_touch = "true" *) reg [2:0] st_sl_b0, st_sl_b1, st_sl_b2;
	(* keep = "true", dont_touch = "true" *) reg [2:0] st_sl_c0, st_sl_c1, st_sl_c2;
	(* keep = "true", dont_touch = "true" *) reg [2:0] r_is_triv5, r_is_triv6;
	wire ld_trig_triv_a = r_is_triv5[0];
	wire ld_trig_triv_b = r_is_triv5[1];
	wire ld_trig_triv_c = r_is_triv5[2];
	wire ld_trig_load_a = (st_sl_a0 == S_LOAD) && !ld_we && !r_ld_we_s[0]  && (ld1 < {2'd0, nv});
	wire ld_trig_load_b = (st_sl_b0 == S_LOAD) && !ld_we && !r_ld_we_s[11] && (ld1 < {2'd0, nv});
	wire ld_trig_load_c = (st_sl_c0 == S_LOAD) && !ld_we && !r_ld_we_s[22] && (ld1 < {2'd0, nv});
	wire ld_we_nxt_a = ld_trig_triv_a || ld_trig_load_a;
	wire ld_we_nxt_b = ld_trig_triv_b || ld_trig_load_b;
	wire ld_we_nxt_c = ld_trig_triv_c || ld_trig_load_c;
	wire [1:0] ld_sel_nxt_a = (st_sl_a0 == S_TRIV) ? 2'd0 : ((r_ld_idx == 4'd0) ? 2'd1 : 2'd2);
	wire [1:0] ld_sel_nxt_b = (st_sl_b0 == S_TRIV) ? 2'd0 : ((r_ld_idx == 4'd0) ? 2'd1 : 2'd2);
	wire [1:0] ld_sel_nxt_c = (st_sl_c0 == S_TRIV) ? 2'd0 : ((r_ld_idx == 4'd0) ? 2'd1 : 2'd2);

	wire rk_ent_lo, rk_ent_hi, rk_trig, rk_fsm;
	wire cr_st, cr_pl, cr_val;
	assign rk_ent_lo = raw_kick_v[0] || raw_kick_pend;
	assign rk_ent_hi = raw_kick_v[1] || raw_kick_pend;
	assign rk_trig   = raw_kick_v[2] || raw_kick_pend;
	assign rk_fsm    = raw_kick_eff_fsm;
	(* keep = "true" *) wire rk_trig_a = raw_kick_v[2] || raw_kick_pend;
	(* keep = "true" *) wire rk_trig_b = raw_kick_v[2] || raw_kick_pend;
	(* keep = "true" *) wire rk_trig_c = raw_kick_v[2] || raw_kick_pend;
	assign cr_st = cmd_ready; assign cr_pl = cmd_ready; assign cr_val = cmd_ready;

	(* keep = "true" *) wire out_raw_trig_a = (st_sl_a0 == S_IDLE) && rk_trig_a && !r_sa_out[2];
	(* keep = "true" *) wire out_raw_trig_b = (st_sl_b0 == S_IDLE) && rk_trig_b && !r_sa_out[2];
	(* keep = "true" *) wire out_raw_trig_c = (st_sl_c0 == S_IDLE) && rk_trig_c && !r_sa_out[2];
	wire out_disc_trig_a = (st_sl_a0 == S_IDLE) && !rk_trig_a && prim_valid && discard && !r_sa_out[2];
	wire out_disc_trig_b = (st_sl_b0 == S_IDLE) && !rk_trig_b && prim_valid && discard && !r_sa_out[2];
	wire out_disc_trig_c = (st_sl_c0 == S_IDLE) && !rk_trig_c && prim_valid && discard && !r_sa_out[2];

	wire triv_out_ok  = !r_layer_drop && ((kind == 2'd0) ? (r_t0[1:0] == 2'b11) : r_accept);
	wire triv_out_any = r_layer_drop || (kind == 2'd0) || r_accept || !ENABLE_CPOLY;
	wire out_triv_ok_a  = r_is_triv6[0] && triv_out_ok;
	wire out_triv_ok_b  = r_is_triv6[1] && triv_out_ok;
	wire out_triv_ok_c  = r_is_triv6[2] && triv_out_ok;
	wire out_pt_ok_a    = r_is_triv6[0] && !r_layer_drop && (kind == 2'd0) && (r_t0[1:0] == 2'b11);
	wire out_pt_ok_b    = r_is_triv6[1] && !r_layer_drop && (kind == 2'd0) && (r_t0[1:0] == 2'b11);
	wire out_pt_ok_c    = r_is_triv6[2] && !r_layer_drop && (kind == 2'd0) && (r_t0[1:0] == 2'b11);
	wire out_triv_all_a = r_is_triv6[0] && triv_out_any;
	wire out_triv_all_b = r_is_triv6[1] && triv_out_any;
	wire out_triv_all_c = r_is_triv6[2] && triv_out_any;
	wire out_cwait_drop_a = (st_sl_a0 == S_CWAIT) && cp_done && (n_out == 4'd0);
	wire out_cwait_drop_b = (st_sl_b0 == S_CWAIT) && cp_done && (n_out == 4'd0);
	wire out_cwait_drop_c = (st_sl_c0 == S_CWAIT) && cp_done && (n_out == 4'd0);
	wire out_all_trig_a = out_raw_trig_a || out_disc_trig_a || out_triv_all_a || out_cwait_drop_a;
	wire out_all_trig_b = out_raw_trig_b || out_disc_trig_b || out_triv_all_b || out_cwait_drop_b;
	wire out_all_trig_c = out_raw_trig_c || out_disc_trig_c || out_triv_all_c || out_cwait_drop_c;

	wire [1:0] osel0_nxt_a = (st_sl_a0 == S_EMIT) ? 2'd3 : (out_raw_trig_a ? 2'd1 : (out_triv_ok_a ? 2'd2 : 2'd0));
	wire [1:0] osel0_nxt_b = (st_sl_b0 == S_EMIT) ? 2'd3 : (out_raw_trig_b ? 2'd1 : (out_triv_ok_b ? 2'd2 : 2'd0));
	wire [1:0] osel0_nxt_c = (st_sl_c0 == S_EMIT) ? 2'd3 : (out_raw_trig_c ? 2'd1 : (out_triv_ok_c ? 2'd2 : 2'd0));
	wire [1:0] osel1_nxt_a = (st_sl_a1 == S_EMIT) ? 2'd3 : (out_raw_trig_a ? 2'd1 : (out_triv_ok_a ? 2'd2 : 2'd0));
	wire [1:0] osel1_nxt_b = (st_sl_b1 == S_EMIT) ? 2'd3 : (out_raw_trig_b ? 2'd1 : (out_triv_ok_b ? 2'd2 : 2'd0));
	wire [1:0] osel1_nxt_c = (st_sl_c1 == S_EMIT) ? 2'd3 : (out_raw_trig_c ? 2'd1 : (out_triv_ok_c ? 2'd2 : 2'd0));
	wire [1:0] osel2_nxt_a = (st_sl_a2 == S_EMIT) ? 2'd3 : (out_raw_trig_a ? 2'd1 : (out_triv_ok_a ? 2'd2 : 2'd0));
	wire [1:0] osel2_nxt_b = (st_sl_b2 == S_EMIT) ? 2'd3 : (out_raw_trig_b ? 2'd1 : (out_triv_ok_b ? 2'd2 : 2'd0));
	wire [1:0] osel2_nxt_c = (st_sl_c2 == S_EMIT) ? 2'd3 : (out_raw_trig_c ? 2'd1 : (out_triv_ok_c ? 2'd2 : 2'd0));
	wire [1:0] ovv1_nxt_a = out_pt_ok_a ? 2'd0 : ((kind == 2'd1) ? 2'd1 : 2'd2);
	wire [1:0] ovv1_nxt_b = out_pt_ok_b ? 2'd0 : ((kind == 2'd1) ? 2'd1 : 2'd2);
	wire [1:0] ovv1_nxt_c = out_pt_ok_c ? 2'd0 : ((kind == 2'd1) ? 2'd1 : 2'd2);
	wire [1:0] ovv2_nxt_a = out_pt_ok_a ? 2'd0 : ((kind == 2'd1) ? 2'd1 : 2'd2);
	wire [1:0] ovv2_nxt_b = out_pt_ok_b ? 2'd0 : ((kind == 2'd1) ? 2'd1 : 2'd2);
	wire [1:0] ovv2_nxt_c = out_pt_ok_c ? 2'd0 : ((kind == 2'd1) ? 2'd1 : 2'd2);
	wire owe0_nxt_a = out_all_trig_a || (st_sl_a0 == S_EMIT && es == 3'd1);
	wire owe0_nxt_b = out_all_trig_b || (st_sl_b0 == S_EMIT && es == 3'd1);
	wire owe0_nxt_c = out_all_trig_c || (st_sl_c0 == S_EMIT && es == 3'd1);
	wire owe1_nxt_a = out_all_trig_a || (st_sl_a1 == S_EMIT && es == 3'd2);
	wire owe1_nxt_b = out_all_trig_b || (st_sl_b1 == S_EMIT && es == 3'd2);
	wire owe1_nxt_c = out_all_trig_c || (st_sl_c1 == S_EMIT && es == 3'd2);
	wire owe2_nxt_a = out_all_trig_a || (st_sl_a2 == S_EMIT && es == 3'd3);
	wire owe2_nxt_b = out_all_trig_b || (st_sl_b2 == S_EMIT && es == 3'd3);
	wire owe2_nxt_c = out_all_trig_c || (st_sl_c2 == S_EMIT && es == 3'd3);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_ld_we_s   <= 32'd0;
			r_ld_we_fsm <= 1'b0;
			r_owe0_s    <= 32'd0;
			r_owe1_s    <= 32'd0;
			r_owe2_s    <= 32'd0;
		end else begin
			r_ld_we_s[10:0]  <= r_sa_int[8]  ? 11'd0 : {11{ld_we_nxt_a}};
			r_ld_we_fsm      <= r_sa_int[8]  ? 1'b0  : ld_we_nxt_a;
			r_ld_we_s[21:11] <= r_sa_int[9]  ? 11'd0 : {11{ld_we_nxt_b}};
			r_ld_we_s[31:22] <= r_sa_int[10] ? 10'd0 : {10{ld_we_nxt_c}};
			r_owe0_s[10:0]   <= r_sa_int[11] ? 11'd0 : {11{owe0_nxt_a}};
			r_owe0_s[21:11]  <= r_sa_int[12] ? 11'd0 : {11{owe0_nxt_b}};
			r_owe0_s[31:22]  <= r_sa_int[13] ? 10'd0 : {10{owe0_nxt_c}};
			r_owe1_s[10:0]   <= r_sa_int[14] ? 11'd0 : {11{owe1_nxt_a}};
			r_owe1_s[21:11]  <= r_sa_int[15] ? 11'd0 : {11{owe1_nxt_b}};
			r_owe1_s[31:22]  <= r_sa_int[16] ? 10'd0 : {10{owe1_nxt_c}};
			r_owe2_s[10:0]   <= r_sa_int[17] ? 11'd0 : {11{owe2_nxt_a}};
			r_owe2_s[21:11]  <= r_sa_int[18] ? 11'd0 : {11{owe2_nxt_b}};
			r_owe2_s[31:22]  <= r_sa_int[19] ? 10'd0 : {10{owe2_nxt_c}};
		end
	end
	always @(posedge clk) begin
		for (s_idx = 0; s_idx < 11; s_idx = s_idx + 1) begin
			r_ld_sel_s[s_idx] <= ld_sel_nxt_a;
			r_osel0_s[2 * s_idx +: 2]  <= osel0_nxt_a;
			r_osel1_s[2 * s_idx +: 2]  <= osel1_nxt_a;
			r_osel2_s[2 * s_idx +: 2]  <= osel2_nxt_a;
			r_ovv1_s[2 * s_idx +: 2]   <= ovv1_nxt_a;
			r_ovv2_s[2 * s_idx +: 2]   <= ovv2_nxt_a;
		end
		for (s_idx = 11; s_idx < 22; s_idx = s_idx + 1) begin
			r_ld_sel_s[s_idx] <= ld_sel_nxt_b;
			r_osel0_s[2 * s_idx +: 2]  <= osel0_nxt_b;
			r_osel1_s[2 * s_idx +: 2]  <= osel1_nxt_b;
			r_osel2_s[2 * s_idx +: 2]  <= osel2_nxt_b;
			r_ovv1_s[2 * s_idx +: 2]   <= ovv1_nxt_b;
			r_ovv2_s[2 * s_idx +: 2]   <= ovv2_nxt_b;
		end
		for (s_idx = 22; s_idx < 32; s_idx = s_idx + 1) begin
			r_ld_sel_s[s_idx] <= ld_sel_nxt_c;
			r_osel0_s[2 * s_idx +: 2]  <= osel0_nxt_c;
			r_osel1_s[2 * s_idx +: 2]  <= osel1_nxt_c;
			r_osel2_s[2 * s_idx +: 2]  <= osel2_nxt_c;
			r_ovv1_s[2 * s_idx +: 2]   <= ovv1_nxt_c;
			r_ovv2_s[2 * s_idx +: 2]   <= ovv2_nxt_c;
		end
	end

	(* keep = "true", dont_touch = "true" *) wire ent_we_lo = (st == S_IDLE) && (rk_ent_lo || prim_valid) && !r_sa_out[3];
	(* keep = "true", dont_touch = "true" *) wire ent_we_hi = (st == S_IDLE) && (rk_ent_hi || prim_valid) && !r_sa_out[3];
	(* keep = "true", dont_touch = "true" *) wire hdr_we_lo = (st == S_OUT)  && !(cl_valid && cl_ready);
	(* keep = "true", dont_touch = "true" *) wire hdr_we_hi = (st == S_OUT)  && !(cl_valid && cl_ready);
	wire idle_prim_we_lo = (st_sl_a0 == S_IDLE) && !rk_fsm && prim_valid && !r_sa_out[3];
	wire idle_prim_we_hi = (st_sl_b0 == S_IDLE) && !rk_fsm && prim_valid && !r_sa_out[3];
	wire rd_done_w = (st == S_READ) && rd_v3 && (rd_k3 == rd_last_k);
	assign enter_out_w  = out_all_trig_a || ((st_sl_a0 == S_EMIT) && (es == 3'd4));
	assign stay_out_w   = (st_sl_a0 == S_OUT) && !(cl_valid && cl_ready);
	assign nx_cl_is_out = enter_out_w || stay_out_w;

	/* Pre-registered per-slice write enables keep all metadata FFs FO <= 16 and depth <= 7 */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_we_pt68     <= 2'd0;
			r_we_pt69     <= 2'd0;
			r_we_pt70     <= 2'd0;
			r_we_triv0    <= 7'd0;
			r_hdr_meta_we <= 7'd0;
		end else begin
			r_we_pt68     <= r_sa_int[32] ? 2'd0 : {2{(st == S_READ) && r_rd_v[1] && (r_rd_k2 == 4'd12)}};
			r_we_pt69     <= r_sa_int[32] ? 2'd0 : {2{(st == S_READ) && r_rd_v[1] && (r_rd_k2 == 4'd13)}};
			r_we_pt70     <= r_sa_int[32] ? 2'd0 : {2{(st == S_READ) && r_rd_v[1] && (r_rd_k2 == 4'd14)}};
			r_we_triv0    <= r_sa_int[32] ? 7'd0 : {7{rd_done_w}};
			r_hdr_meta_we <= r_sa_int[33] ? 7'd0 : {7{enter_out_w}};
		end
	end

	/* Decoupled viewport/scissor selector registers (FO <= 12 per r_sa_int leaf) */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_sel_vp     <= 4'd0;
			r_sel_sc     <= 4'd0;
			r_layer_drop <= 1'b0;
		end else if (r_sa_int[20]) begin
			r_sel_vp     <= 4'd0;
			r_sel_sc     <= 4'd0;
			r_layer_drop <= 1'b0;
		end else begin
			if (st == S_IDLE) begin
				r_sel_vp     <= 4'd0;
				r_sel_sc     <= 4'd0;
				r_layer_drop <= 1'b0;
			end else if (rd_done_w) begin
				r_sel_vp <= sel_vp_w;
				r_sel_sc <= sel_sc_w;
			end else if (r_we_triv0[6]) begin
				r_layer_drop <= layer_drop_w;
			end
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_meta_is_raw  <= 12'd0;
			r_meta_is_disc <= 12'd0;
		end else if (st == S_IDLE) begin
			if (rk_fsm && !r_sa_out[3]) begin
				r_meta_is_raw  <= 12'hFFF;
				r_meta_is_disc <= 12'd0;
			end else if (prim_valid && !r_sa_out[3]) begin
				r_meta_is_raw  <= 12'd0;
				r_meta_is_disc <= {12{discard}};
			end
		end
	end

	genvar gsv;
	generate
	for (gsv = 0; gsv < 8; gsv = gsv + 1) begin : g_sel_vp_rep
		localparam integer SA_A = 21 + (gsv / 3);
		localparam integer SA_B = 24 + (gsv / 3);
		wire sv_clr_a = r_sa_int[SA_A] || (st_sl_a0 == S_IDLE);
		wire sv_clr_b = r_sa_int[SA_B] || (st_sl_b0 == S_IDLE);
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)          r_sel_vp_s_a[gsv] <= 4'd0;
			else if (sv_clr_a)   r_sel_vp_s_a[gsv] <= 4'd0;
			else if (rd_done_w)  r_sel_vp_s_a[gsv] <= sel_vp_w;
		end
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)          r_sel_vp_s_b[gsv] <= 4'd0;
			else if (sv_clr_b)   r_sel_vp_s_b[gsv] <= 4'd0;
			else if (rd_done_w)  r_sel_vp_s_b[gsv] <= sel_vp_w;
		end
	end
	endgenerate

	/* Datapath metadata registers (no r_sa_int on datapath FFs, FO <= 16 per WE leaf) */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ent              <= 24'd0;
			r_out_hdr        <= 30'd0;
			cur_draw_prim_id <= 32'd0;
			r_v0_pt68        <= 32'd0;
			r_v0_pt69        <= 32'd0;
			r_v0_pt70        <= 32'd0;
			r_v0_pt68_hi_nz  <= 1'b0;
			r_v0_pt69_hi_z   <= 1'b1;
			r_out_pid_cur    <= 32'd0;
			r_out_layer_cur  <= 32'd0;
			r_out_vp_cur     <= 32'd0;
			r_out_prim_id    <= 32'd0;
			r_out_layer      <= 32'd0;
			r_out_vp_idx     <= 32'd0;
			r_out_sel_vp     <= 4'd0;
			r_out_sel_sc     <= 4'd0;
		end else begin
			if (idle_prim_we_lo) cur_draw_prim_id[15:0]  <= prim_id[15:0];
			if (idle_prim_we_hi) cur_draw_prim_id[31:16] <= prim_id[31:16];
			if (r_we_pt68[0]) r_v0_pt68[15:0]  <= pt_rdata_b[15:0];
			if (r_we_pt68[1]) r_v0_pt68[31:16] <= pt_rdata_b[31:16];
			if (r_we_pt69[0]) r_v0_pt69[15:0]  <= pt_rdata_b[15:0];
			if (r_we_pt69[1]) begin
				r_v0_pt69[31:16] <= pt_rdata_b[31:16];
				r_v0_pt68_hi_nz  <= |r_v0_pt68[31:12];
				r_v0_pt69_hi_z   <= !(|pt_rdata_b[31:5]);
			end
			if (r_we_pt70[0]) r_v0_pt70[15:0]  <= pt_rdata_b[15:0];
			if (r_we_pt70[1]) r_v0_pt70[31:16] <= pt_rdata_b[31:16];

			if (r_we_triv0[0]) r_out_pid_cur[15:0]    <= v0_prim_32[15:0];
			if (r_we_triv0[1]) r_out_pid_cur[31:16]   <= v0_prim_32[31:16];
			if (r_we_triv0[2]) r_out_layer_cur[15:0]  <= eff_layer_32[15:0];
			if (r_we_triv0[3]) r_out_layer_cur[31:16] <= eff_layer_32[31:16];
			if (r_we_triv0[4]) r_out_vp_cur[15:0]     <= v0_vp_32[15:0];
			if (r_we_triv0[5]) r_out_vp_cur[31:16]    <= v0_vp_32[31:16];

			if (ent_we_lo)
				ent[11:0]  <= rk_ent_lo ? 12'd0 : prim_vtx[11:0];
			if (ent_we_hi)
				ent[23:12] <= rk_ent_hi ? 12'd0 : prim_vtx[23:12];
			if (hdr_we_lo)
				r_out_hdr[15:0] <= ent[15:0];
			if (r_hdr_meta_we[6]) begin
				r_out_sel_vp <= r_sel_vp;
				r_out_sel_sc <= r_sel_sc;
			end
			if (r_hdr_meta_we[0]) begin
				r_out_prim_id[7:0]   <= r_meta_is_raw[0] ? 8'd0 : (r_meta_is_disc[0] ? cur_draw_prim_id[7:0]   : r_out_pid_cur[7:0]);
				r_out_prim_id[15:8]  <= r_meta_is_raw[1] ? 8'd0 : (r_meta_is_disc[1] ? cur_draw_prim_id[15:8]  : r_out_pid_cur[15:8]);
			end
			if (r_hdr_meta_we[1]) begin
				r_out_prim_id[23:16] <= r_meta_is_raw[2] ? 8'd0 : (r_meta_is_disc[2] ? cur_draw_prim_id[23:16] : r_out_pid_cur[23:16]);
				r_out_prim_id[31:24] <= r_meta_is_raw[3] ? 8'd0 : (r_meta_is_disc[3] ? cur_draw_prim_id[31:24] : r_out_pid_cur[31:24]);
			end
			if (r_hdr_meta_we[2]) begin
				r_out_layer[7:0]     <= r_meta_is_raw[4] ? (multiview_en_c ? {3'd0, view_idx} : 8'd0) : (r_meta_is_disc[4] ? 8'd0 : r_out_layer_cur[7:0]);
				r_out_layer[15:8]    <= (r_meta_is_raw[5] || r_meta_is_disc[5]) ? 8'd0 : r_out_layer_cur[15:8];
			end
			if (r_hdr_meta_we[3]) begin
				r_out_layer[23:16]   <= (r_meta_is_raw[6] || r_meta_is_disc[6]) ? 8'd0 : r_out_layer_cur[23:16];
				r_out_layer[31:24]   <= (r_meta_is_raw[7] || r_meta_is_disc[7]) ? 8'd0 : r_out_layer_cur[31:24];
			end
			if (r_hdr_meta_we[4]) begin
				r_out_vp_idx[7:0]    <= (r_meta_is_raw[8] || r_meta_is_disc[8]) ? 8'd0 : r_out_vp_cur[7:0];
				r_out_vp_idx[15:8]   <= (r_meta_is_raw[9] || r_meta_is_disc[9]) ? 8'd0 : r_out_vp_cur[15:8];
			end
			if (r_hdr_meta_we[5]) begin
				r_out_vp_idx[23:16]  <= (r_meta_is_raw[10] || r_meta_is_disc[10]) ? 8'd0 : r_out_vp_cur[23:16];
				r_out_vp_idx[31:24]  <= (r_meta_is_raw[11] || r_meta_is_disc[11]) ? 8'd0 : r_out_vp_cur[31:24];
			end
			if (hdr_we_hi)
				r_out_hdr[29:16] <= {kind, raw, ofl ? fl : 3'd0, ent[23:16]};
		end
	end

	wire pl_load_en = r_is_triv6[0] && !r_layer_drop && (kind != 2'd0) && !r_accept && (ENABLE_CPOLY != 0);
	wire pl_clr_en  = (st == S_CMD) && cmd_valid && cr_pl;

	(* keep = "true" *) wire [2:0] nx_st_idle  = r_sa_out[3] ? S_IDLE : (rk_fsm ? S_OUT : (prim_valid ? (discard ? S_OUT : S_READ) : S_IDLE));
	(* keep = "true" *) wire [2:0] nx_st_read  = (rd_v3 && rd_k3 == rd_last_k) ? S_TRIV : S_READ;
	(* keep = "true" *) wire [2:0] nx_st_triv  = r_is_triv6[0] ? ((r_layer_drop || kind == 2'd0 || r_accept || !ENABLE_CPOLY) ? S_OUT : S_LOAD) : S_TRIV;
	(* keep = "true" *) wire       ld_not_done = r_ld_we_fsm || ld_we || (kind == 2'd1 && r_ld_idx == 4'd0) || (kind == 2'd2 && r_ld_idx[3:1] == 3'd0);
	(* keep = "true" *) wire [2:0] nx_st_load  = ld_not_done ? S_LOAD : S_CMD;
	(* keep = "true" *) wire [2:0] nx_st_cmd   = cmd_valid ? (cr_st ? S_CWAIT : S_CMD) : ((pl == 7'd0) ? S_EMIT : S_CMD);
	(* keep = "true" *) wire [2:0] nx_st_cwait = cp_done ? ((n_out == 4'd0) ? S_OUT : S_CMD) : S_CWAIT;
	(* keep = "true" *) wire [2:0] nx_st_emit  = (es == 3'd4) ? S_OUT : S_EMIT;
	(* keep = "true" *) wire [2:0] nx_st_out   = (cl_valid && cl_ready) ? (ofl ? S_IDLE : S_EMIT) : S_OUT;
	(* keep = "true" *) wire [2:0] nx_st_01    = st[0] ? nx_st_read  : nx_st_idle;
	(* keep = "true" *) wire [2:0] nx_st_23    = st[0] ? nx_st_load  : nx_st_triv;
	(* keep = "true" *) wire [2:0] nx_st_45    = st[0] ? nx_st_cwait : nx_st_cmd;
	(* keep = "true" *) wire [2:0] nx_st_67    = st[0] ? nx_st_out   : nx_st_emit;
	(* keep = "true" *) wire [2:0] nx_st_lo    = st[1] ? nx_st_23 : nx_st_01;
	(* keep = "true" *) wire [2:0] nx_st_hi    = st[1] ? nx_st_67 : nx_st_45;
	wire [2:0] nx_st_w     = st[2] ? nx_st_hi : nx_st_lo;

	/* Replicated state shadows (each r_sa_int leaf drives <= 16 FFs) */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st_sl_a0 <= S_IDLE; st_sl_a1 <= S_IDLE; st_sl_a2 <= S_IDLE; st_sl_b0 <= S_IDLE;
			st_sl_b1 <= S_IDLE; st_sl_b2 <= S_IDLE; st_sl_c0 <= S_IDLE; st_sl_c1 <= S_IDLE;
			st_sl_c2 <= S_IDLE;
			for (k = 0; k < 4; k = k + 1) st_vv[k] <= S_IDLE;
			r_rd_v <= 3'b000; r_rd_v_vv <= 4'b0000;
			r_is_triv5 <= 3'd0; r_is_triv6 <= 3'd0;
		end else begin
			st_sl_a0 <= r_sa_int[27] ? S_IDLE : nx_st_w;
			st_sl_a1 <= r_sa_int[27] ? S_IDLE : nx_st_w;
			st_sl_a2 <= r_sa_int[27] ? S_IDLE : nx_st_w;
			st_sl_b0 <= r_sa_int[27] ? S_IDLE : nx_st_w;
			st_sl_b1 <= r_sa_int[28] ? S_IDLE : nx_st_w;
			st_sl_b2 <= r_sa_int[28] ? S_IDLE : nx_st_w;
			st_sl_c0 <= r_sa_int[28] ? S_IDLE : nx_st_w;
			st_sl_c1 <= r_sa_int[28] ? S_IDLE : nx_st_w;
			st_sl_c2 <= r_sa_int[29] ? S_IDLE : nx_st_w;
			st_vv[0] <= r_sa_int[29] ? S_IDLE : nx_st_w;
			st_vv[1] <= r_sa_int[29] ? S_IDLE : nx_st_w;
			st_vv[2] <= r_sa_int[29] ? S_IDLE : nx_st_w;
			st_vv[3] <= r_sa_int[30] ? S_IDLE : nx_st_w;
			r_rd_v     <= r_sa_int[30] ? 3'b000  : {r_rd_v[1:0], pt_rd};
			r_rd_v_vv  <= r_sa_int[30] ? 4'b0000 : {4{r_rd_v[1]}};
			r_is_triv5 <= r_sa_int[30] ? 3'd0    : {3{(st == S_TRIV) && (triv_step == 3'd4)}};
			r_is_triv6 <= r_sa_int[30] ? 3'd0    : {3{(st == S_TRIV) && (triv_step == 3'd5)}};
		end
	end

	/* Main FSM control registers (split 8 FFs on r_sa_int[31] + 7 FFs on r_sa_int[34]) */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			raw_kick_pend <= 1'b0;
		end else if (r_sa_int[34]) begin
			raw_kick_pend <= 1'b0;
		end else if (st == S_IDLE && raw_kick_eff_fsm) begin
			raw_kick_pend <= 1'b0;
		end else if (st != S_IDLE && raw_kick_v[3]) begin
			raw_kick_pend <= 1'b1;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			triv_step <= 3'd0;
			rd_n      <= 4'd0;
		end else if (r_sa_int[34]) begin
			triv_step <= 3'd0;
			rd_n      <= 4'd0;
		end else begin
			case (st)
			S_IDLE: rd_n <= 4'd0;
			S_READ: begin
				if (pt_rd)
					rd_n <= (exp_any && (rd_n == rd_lim_m1)) ? 4'd12 : rd_n1;
				if (rd_v3 && rd_k3 == rd_last_k)
					triv_step <= 3'd0;
			end
			S_TRIV: begin
				if (triv_step != 3'd6)
					triv_step <= {triv_step[2] ^ (triv_step[1] & triv_step[0]),
					              triv_step[1] ^ triv_step[0],
					              ~triv_step[0]};
				else
					triv_step <= 3'd0;
			end
			default: ;
			endcase
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st           <= S_IDLE;
			ld_we        <= 1'b0;
			cl_valid     <= 1'b0;
			cl_last      <= 1'b0;
			cmd_valid    <= 1'b0;
			cmd_valid_cp <= 1'b0;
		end else if (r_sa_int[31]) begin
			st           <= S_IDLE;
			ld_we        <= 1'b0;
			cl_valid     <= 1'b0;
			cl_last      <= 1'b0;
			cmd_valid    <= 1'b0;
			cmd_valid_cp <= 1'b0;
		end else begin
			ld_we <= 1'b0;
			st    <= nx_st_w;
			case (st)
			S_IDLE: ;
			S_READ: ;
			S_TRIV: begin
				if (triv_step == 3'd6) begin
					if (!r_layer_drop && (kind != 2'd0) && !r_accept && (ENABLE_CPOLY != 0))
						ld_we <= 1'b1;
				end
			end
			S_LOAD:
				if (r_ld_we_fsm)
					ld_we <= 1'b1;
			S_CMD:
				if (cmd_valid) begin
					if (cr_val) begin
						cmd_valid    <= 1'b0;
						cmd_valid_cp <= 1'b0;
					end
				end else if (pl != 7'd0) begin
					cmd_valid    <= 1'b1;
					cmd_valid_cp <= 1'b1;
				end
			S_CWAIT: ;
			S_EMIT: ;
			default:	/* S_OUT */
				if (cl_valid && cl_ready) begin
					cl_valid <= 1'b0;
				end else begin
					cl_valid <= 1'b1;
					cl_last  <= last && ofl;
				end
			endcase
		end
	end

	/* Main FSM datapath/auxiliary registers (no r_sa_int needed; overwritten on next primitive) */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_rd_k1   <= 4'd0;
			r_rd_k2   <= 4'd0;
			r_rd_k3   <= 4'd0;
			for (k = 0; k < 4; k = k + 1)
				r_rd_k3_vv[k] <= 4'd0;
			r_t0      <= 3'd0;
			r_accept  <= 1'b0;
			r_guard   <= 1'b0;
			r_ld_idx  <= 4'd0;
			fl        <= 3'd0;
			ofl       <= 1'b0;
			last      <= 1'b0;
			raw       <= 1'b0;
			kind      <= 2'd0;
			pl        <= 7'd0;
			first     <= 1'b0;
			cmd_plane <= 3'd0;
			np        <= 4'd0;
			ti        <= 4'd0;
			es        <= 3'd0;
			rd_idx    <= 4'd0;
		end else begin
			r_rd_k1 <= rd_n;
			r_rd_k2 <= r_rd_k1;
			r_rd_k3 <= r_rd_k2;
			for (k = 0; k < 4; k = k + 1)
				r_rd_k3_vv[k] <= r_rd_k2;
			if (pl_load_en)
				pl <= {{4{r_guard}}, p_far, p_near, 1'b1} & PL_MUT;
			else if (pl_clr_en)
				pl[cmd_plane] <= 1'b0;
			case (st)
			S_IDLE: begin
				ofl <= 1'b1;
				if (rk_fsm && !r_sa_out[3]) begin
					fl   <= 3'd0;
					last <= 1'b1;
					raw  <= 1'b1;
					kind <= 2'd2;
				end else if (prim_valid && !r_sa_out[3]) begin
					fl   <= prim_free;
					last <= prim_last;
					raw  <= 1'b0;
					kind <= prim_vtx[25:24] == 2'd3 ? 2'd2 : prim_vtx[25:24];
					if (discard)
						kind <= 2'd2;
				end
			end
			S_READ: ;
			S_TRIV: begin
				if (triv_step != 3'd6) begin
					if (triv_step == 3'd5) begin
						r_t0     <= t0;
						r_accept <= accept;
						r_guard  <= guard;
					end
				end else begin
					if (r_layer_drop) begin
						kind <= 2'd2;
						ofl  <= 1'b1;
					end else if (kind == 2'd0) begin
						if (r_t0[1:0] != 2'b11)
							kind <= 2'd2;
					end else if (!r_accept && !ENABLE_CPOLY) begin
						kind <= 2'd2;
					end else if (!r_accept) begin
						first    <= 1'b1;
						r_ld_idx <= 4'd0;
					end
				end
			end
			S_LOAD:
				if (r_ld_we_fsm)
					r_ld_idx <= ld1;
			S_CMD:
				if (cmd_valid) begin
					if (cr_val)
						first <= 1'b0;
				end else if (pl == 7'd0) begin
					np <= n_out;
					ti <= 4'd1;
					es <= 3'd0;
				end else begin
					cmd_plane <= pnext;
				end
			S_CWAIT:
				if (cp_done && (n_out == 4'd0)) begin
					kind <= 2'd2;
					ofl  <= 1'b1;
				end
			S_EMIT: begin
				es <= es1;
				rd_idx <= es == 3'd0 ? 4'd0 : es == 3'd1 || kind == 2'd1 ? ti : ti1;
				if (es == 3'd4)
					ofl <= kind == 2'd1 || ti2 == np;
			end
			default:	/* S_OUT */
				if (cl_valid && cl_ready && !ofl) begin
					ti <= ti1;
					es <= 3'd0;
				end
			endcase
		end
	end
	wire unused_asic_clip = &{1'b0, st_we, raw_kick, rk_trig, MAX_FB_LAYERS != 0,
		layer_cmp_d_unused, vp_cmp_d_unused, sc_cmp_d_unused, r_cpoly_rst_n,
		r_sel_vp_s_a[0], r_sel_vp_s_b[0], r_sa_int[34]};
endmodule

(* keep_hierarchy = "yes" *)
module atg_rx_clip #(
	parameter ENABLE_CPOLY = 1,
	parameter ENABLE_MULTIVIEWPORT = 0,
	parameter MAX_FB_LAYERS = 1
) (
	input wire clk,
	input wire rst_n,
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire raw_kick,
	input wire sess_abort,
	input wire prim_valid,
	output wire prim_ready,
	input wire [25:0] prim_vtx,
	input wire [2:0] prim_free,
	input wire prim_last,
	input wire [31:0] prim_id,
	output wire pt_rd,
	output wire [7:0] pt_idx,
	output wire [6:0] pt_word,
	input wire [31:0] pt_rdata,
	input wire pt_busy,
	output wire pt_active,
	output wire cl_valid,
	input wire cl_ready,
	output wire [701:0] cl_tri,
	output wire [31:0] cl_prim_id,
	output wire [31:0] cl_layer,
	output wire [31:0] cl_vp_idx,
	output wire [3:0] cl_sel_vp,
	output wire [3:0] cl_sel_sc,
	output wire cl_last,
	output wire busy
);
	wire [95:0] unused_cl_v;
	atg_rx_clip_asic #(
		.ENABLE_CPOLY(ENABLE_CPOLY),
		.ENABLE_MULTIVIEWPORT(ENABLE_MULTIVIEWPORT),
		.MAX_FB_LAYERS(MAX_FB_LAYERS)
	) u_clip (
		.clk(clk), .rst_n(rst_n),
		.st_we(st_we), .st_we_v({8{st_we}}), .raw_kick_v({4{raw_kick}}), .cl_valid_v(unused_cl_v),
		.st_idx(st_idx), .st_wdata(st_wdata), .raw_kick(raw_kick), .sess_abort(sess_abort),
		.prim_valid(prim_valid), .prim_ready(prim_ready), .prim_vtx(prim_vtx),
		.prim_free(prim_free), .prim_last(prim_last), .prim_id(prim_id),
		.pt_rd(pt_rd), .pt_idx(pt_idx), .pt_word(pt_word), .pt_rdata(pt_rdata),
		.pt_busy(pt_busy), .pt_active(pt_active),
		.cl_valid(cl_valid), .cl_ready(cl_ready), .cl_tri(cl_tri), .cl_prim_id(cl_prim_id),
		.cl_layer(cl_layer), .cl_vp_idx(cl_vp_idx), .cl_sel_vp(cl_sel_vp), .cl_sel_sc(cl_sel_sc),
		.cl_last(cl_last), .busy(busy)
	);
	wire unused_wrap = &{1'b0, unused_cl_v};
endmodule

`default_nettype wire
