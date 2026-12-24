/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_scan: RX quad traversal & Fine Rasterizer.
 *
 * Traverses bounding boxes via Coarse Tile Rasterizer (atg_rx_coarse,
 * 8x8 pixel tiles) and evaluates coverage of 2x2 quads. Empty tiles outside
 * the triangle are skipped in 1 cycle. Trivially accepted tiles bypass edge
 * testing.
 *
 * In boundary tiles, MSAA 4x coverage (16 sample locations across 4 lanes)
 * is evaluated in parallel using 48 addsub units, resolving fq_scov and
 * fq_ccov in a single clock cycle without serialization.
 *
 * Strict Guardrails: Verilog-2005 only, zero raw arithmetic operators.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"
`ifdef CFG_ENABLE_MSAA
`define ATG_RX_DEFAULT_ENABLE_MSAA (`CFG_ENABLE_MSAA != 0)
`else
`define ATG_RX_DEFAULT_ENABLE_MSAA 0
`endif

`ifdef CFG_MSAA_SAMPLES
`define ATG_RX_DEFAULT_MSAA_SAMPLES `CFG_MSAA_SAMPLES
`else
`define ATG_RX_DEFAULT_MSAA_SAMPLES 1
`endif

`ifdef CFG_ENABLE_EARLY_Z
`define ATG_RX_DEFAULT_ENABLE_EARLY_Z (`CFG_ENABLE_EARLY_Z != 0)
`else
`define ATG_RX_DEFAULT_ENABLE_EARLY_Z 0
`endif

`ifdef CFG_COARSE_SCAN
`define ATG_RX_DEFAULT_COARSE_SCAN (`CFG_COARSE_SCAN != 0)
`else
`define ATG_RX_DEFAULT_COARSE_SCAN 0
`endif

module atg_rx_scan_asic #(
	parameter HAS_SU = 1,	/* 1: fragment warps to the SU; 0: quads straight to the ROP with DEBUG_COLOR */
	parameter ENABLE_MSAA = `ATG_RX_DEFAULT_ENABLE_MSAA,
	parameter MSAA_SAMPLES = `ATG_RX_DEFAULT_MSAA_SAMPLES,
	parameter ENABLE_EARLY_Z = `ATG_RX_DEFAULT_ENABLE_EARLY_Z,
	parameter COARSE_SCAN = `ATG_RX_DEFAULT_COARSE_SCAN
) (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire sess_abort,
	/* From atg_rx_setup */
	input wire [17:0] sp_valid_v,
	input wire [6:0]  fq_ready_v,
	input wire [6:0]  f_busy_v,
	input wire [9:0]  dx_ready_v,
	input wire [5:0]  sp_sgn_ab8_v,
	input wire [23:0] sp_sgn_crs_v,
	output wire [27:0] sp_ready_v,
	output wire [15:0] fq_valid_v,
	output wire [19:0] fq_end_v,
	output wire sp_ready,
	input wire [767:0] sp_tri,
	input wire sp_last,
	output reg pt_free,
	output reg [7:0] pt_free_idx,
	/* Covered quads of a non-raw triangle to atg_rx_frag (HAS_SU) */
	output wire fq_valid,
	output wire [31:0] fq_xy,
	output wire [15:0] fq_scov,
	output wire [3:0] fq_ccov,
	output wire fq_end,
	/* Direct fragments to the ROP (no SU: DEBUG_COLOR) */
	output reg dx_valid,
	output reg [15:0] dx_seq,
	output reg [31:0] dx_xy,
	output reg [3:0] dx_mask,
	(* extract_reset = "no" *) output reg [127:0] dx_depth,
	output reg dx_last,
	/* Sequence numbers (atg_rx_order) */
	output wire sq_req,
	input wire [15:0] sq_seq,
	output wire busy
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"
	localparam [3:0] S_IDLE = 4'd0, S_SEQ = 4'd1, S_TILE_WAIT = 4'd2, S_WALK = 4'd3,
		S_Z = 4'd4, S_EMIT = 4'd5, S_LAST = 4'd6, S_FREE = 4'd7, S_FQ = 4'd8, S_STEP = 4'd9,
		S_SAMP = 4'd10, S_EVAL = 4'd11, S_EVAL0 = 4'd12, S_EVAL1 = 4'd13, S_EVAL2 = 4'd14;
	wire coarse_tile_valid;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] sc_rst_n_l1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] sc_rst_n_l2;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_sa_l1;
	(* keep = "true", dont_touch = "true" *) reg r_sa_l2;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_sa_out;
	(* keep = "true", dont_touch = "true" *) reg [1:0] r_sa_spr_v;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			sc_rst_n_l1 <= 4'd0;
			r_sa_l1     <= 4'd0;
			r_sa_l2     <= 1'b0;
			r_sa_out    <= 4'd0;
			r_sa_spr_v  <= 2'd0;
		end else begin
			sc_rst_n_l1 <= {4{1'b1}};
			r_sa_l1     <= {4{sess_abort}};
			r_sa_l2     <= r_sa_l1[0];
			r_sa_out    <= {4{sess_abort || r_sa_l1[0] || r_sa_l2}};
			r_sa_spr_v  <= {2{sess_abort || r_sa_l1[0] || r_sa_l2}};
		end
	end
	genvar gr_sc;
	generate
		for (gr_sc = 0; gr_sc < 4; gr_sc = gr_sc + 1) begin : g_sc_rst_l2
			if (gr_sc == 0) begin : g_sc_rst_l2_0
				always @(posedge clk or negedge sc_rst_n_l1[0]) begin
					if (!sc_rst_n_l1[0]) begin
						sc_rst_n_l2[7:0] <= 8'd0;
					end else begin
						sc_rst_n_l2[1:0] <= 2'b11;
						sc_rst_n_l2[3:2] <= {2{!r_sa_l1[0]}};
						sc_rst_n_l2[4]   <= 1'b1;
						sc_rst_n_l2[7:5] <= {3{!r_sa_l1[0]}};
					end
				end
			end else begin : g_sc_rst_l2_hi
				always @(posedge clk or negedge sc_rst_n_l1[gr_sc]) begin
					if (!sc_rst_n_l1[gr_sc]) sc_rst_n_l2[8*gr_sc +: 8] <= 8'd0;
					else                     sc_rst_n_l2[8*gr_sc +: 8] <= {8{!r_sa_l1[gr_sc]}};
				end
			end
		end
	endgenerate
	wire ctv_fsm     = coarse_tile_valid_b[6];
	wire ctv_fsm_b   = coarse_tile_valid_b[7];
	wire ctv_fsm_c   = coarse_tile_valid_b[15];
	wire ctv_fsm_d   = coarse_tile_valid_b[16];
	wire ctv_fsm_e   = coarse_tile_valid_b[19];
	wire ctv_fsm_f   = coarse_tile_valid_b[20];
	wire ctv_fsm_g   = coarse_tile_valid_b[21];
	wire ctv_fend    = coarse_tile_valid_b[20];
	wire ctv_walk    = coarse_tile_valid_b[21];
	wire ctv_qx_lo   = coarse_tile_valid_b[8];
	wire ctv_qx_hi   = coarse_tile_valid_b[9];
	wire ctv_qy_lo   = coarse_tile_valid_b[17];
	wire ctv_qy_hi   = coarse_tile_valid_b[18];
	wire sp_val_fsm  = sp_valid_v[0];
	wire sp_val_edge = sp_valid_v[0];
	wire sp_val_qx_lo = sp_valid_v[9];
	wire sp_val_qx_hi = sp_valid_v[16];
	wire sp_val_qy_lo = sp_valid_v[10];
	wire sp_val_qy_hi = sp_valid_v[17];
	wire we_ent_lo   = sp_valid_v[11];
	wire we_ent_hi   = sp_valid_v[12];
	wire sp_val_ctrl = sp_valid_v[0];
	reg cur_trivial;
	(* extract_enable = "no", extract_reset = "no" *) reg [4:0] zc;
	(* fsm_encoding = "none", extract_enable = "no", keep = "true", dont_touch = "true" *) reg [3:0] st;
	(* fsm_encoding = "none", extract_enable = "no", keep = "true", dont_touch = "true" *) reg [3:0] st_fsm_src [0:21];
	(* fsm_encoding = "none", extract_enable = "no", keep = "true", dont_touch = "true" *) reg [3:0] st_ctl [0:33];
	(* fsm_encoding = "none", extract_enable = "no", keep = "true", dont_touch = "true" *) reg [3:0] st_z_s [0:47];
	(* fsm_encoding = "none", extract_enable = "no", keep = "true", dont_touch = "true" *) reg [3:0] st_z_lo [0:41];
	(* fsm_encoding = "none", extract_enable = "no", keep = "true", dont_touch = "true" *) reg [3:0] st_z_hi [0:41];
	(* fsm_encoding = "none", extract_enable = "no", keep = "true", dont_touch = "true" *) reg [3:0] st_emit_s [0:12];
	(* fsm_encoding = "none", extract_enable = "no", keep = "true", dont_touch = "true" *) reg [3:0] st_er_sl [0:23];
	(* fsm_encoding = "none", extract_enable = "no", keep = "true", dont_touch = "true" *) reg [3:0] st_ec_sl [0:23];
	(* fsm_encoding = "none", extract_enable = "no", keep = "true", dont_touch = "true" *) reg [3:0] st_eval_sl [0:9];
	(* fsm_encoding = "none", extract_enable = "no", keep = "true", dont_touch = "true" *) reg [3:0] st_ab8_sl [0:8];
	(* keep = "true", dont_touch = "true" *) reg [5:0]  r_st_idle_cv;
	(* keep = "true", dont_touch = "true" *) reg [13:0] r_st_idle_sp_a;
	(* keep = "true", dont_touch = "true" *) reg [13:0] r_st_idle_sp_b;
	(* keep = "true", dont_touch = "true" *) reg [8:0]  r_st_idle_era;
	(* keep = "true", dont_touch = "true" *) reg [18:0] r_st_walk_lve;
	(* keep = "true", dont_touch = "true" *) reg [17:0] r_st_samp_lve;
	(* keep = "true", dont_touch = "true" *) reg [8:0]  r_st_walk_enx;
	(* keep = "true", dont_touch = "true" *) reg [8:0]  r_st_samp_enx;

	(* keep = "true", dont_touch = "true" *) reg [29:0] wm_r;
	(* keep = "true", dont_touch = "true" *) reg [20:0] fend_r;
	(* keep = "true", dont_touch = "true" *) reg [27:0] r_sp_ready_v;
	(* keep = "true", dont_touch = "true" *) reg [15:0] r_fq_valid_v;
	assign sp_ready_v = r_sp_ready_v & ~{{14{r_sa_spr_v[1]}}, {14{r_sa_spr_v[0]}}};
	assign fq_valid_v = r_fq_valid_v & ~{16{r_sa_out[3]}};
	assign fq_end_v   = fend_r[19:0];
	(* keep = "true", dont_touch = "true" *) reg [111:0] r_tre_r;
	(* keep = "true", dont_touch = "true" *) reg [111:0] r_tce_r;
	(* keep = "true", dont_touch = "true" *) reg [87:0]  cur_last_r;
	(* keep = "true", dont_touch = "true" *) reg         r_tre_s0, r_tce_s0;
	(* keep = "true", dont_touch = "true" *) reg [6:0]   r_tre_s1, r_tce_s1;
	(* keep = "true", dont_touch = "true" *) reg [7:0]  cur_triv_r;
	(* keep = "true", dont_touch = "true" *) reg [19:0] pend_r;
	(* keep = "true", dont_touch = "true" *) reg [9:0]  dx_valid_r;
	(* keep = "true", dont_touch = "true" *) reg [8:0]  ms4_lm_r;
	(* keep = "true", dont_touch = "true" *) reg        ms4_a, ms4_misc_r, ms4_misc_b, ms4_misc_c, ms4_misc_d, ms4_misc_e, ms4_misc_f, ms4_fq_s_lo, ms4_fq_s_hi, ms4_fq_c, ms4_triv_r;
	(* keep = "true", dont_touch = "true" *) reg [1:0]  fi_fsm_a, fi_fsm_b, fi_fsm_c, fi_fsm_d, fi_fsm_e, fi_fsm_f, fi_fsm_g, fi_pt_lo, fi_pt_hi;
	(* extract_enable = "no", extract_reset = "no", keep = "true", dont_touch = "true" *) reg [24:0] zc_oh_arr [0:41];

	wire [3:0] st_fsm_0 = st_ctl[4];
	wire [3:0] st_fsm_1 = st_ctl[7];
	wire [3:0] st_fsm_2 = st_ctl[4];
	wire [3:0] st_fsm_3 = st_ctl[3];
	wire [3:0] st_fsm_4 = st_ctl[4];
	wire [3:0] st_fsm_5 = st;
	wire [3:0] st_fsm_6 = st_ctl[5];
	wire [3:0] st_fsm_7 = st;
	wire [3:0] st_fsm_8 = st_ctl[4];
	wire [3:0] st_fsm_main = st;
	wire [3:0] st_fsm_m1 = st_ctl[0];
	wire [3:0] st_fsm_m2 = st_ctl[2];
	wire [3:0] st_fsm_m3 = st_ctl[1];
	wire [3:0] st_fsm_m4 = st_ctl[3];
	wire [3:0] st_fsm_m5 = st_ctl[7];
	wire [3:0] st_fsm_m6 = st_ctl[5];
	wire [3:0] st_fsm_m7 = st_ctl[22];
	wire [4:0] zc_0 = zc;
	wire [4:0] zc_1 = zc;
	wire [4:0] zc_2 = zc;
	wire [4:0] zc_3 = zc;
	wire cur_trivial_cov = cur_triv_r[1];
	wire cur_trivial_scov = cur_triv_r[3];
`define SET_ST(val) begin end
`define SET_ZC(val) begin zc <= (val); end
`define SET_TRIV(val) begin cur_trivial <= (val); cur_triv_r <= {8{(val)}}; end
	(* max_fanout = 16 *) reg r_tile_row_end;
	(* max_fanout = 16 *) reg r_tile_col_end;
	(* max_fanout = 16 *) reg wm;		/* warp mode: a non-raw triangle with an SU */
	(* max_fanout = 16 *) reg fend;	/* S_FQ: the end marker (no quad) */

	/* The triangle. */
	(* extract_reset = "no", equivalent_register_removal = "no" *) reg signed [47:0] a8 [0:2];	/* A << 8: one pixel in x */
	(* extract_reset = "no", equivalent_register_removal = "no" *) reg signed [47:0] b8 [0:2];
	(* extract_reset = "no" *) reg signed [47:0] er [0:2];	/* the edges at the tile's current quad row */
	(* extract_reset = "no" *) reg signed [47:0] ec [0:2];	/* at the current quad */
	reg [15:0] bx0, by0, bx1, by1;
	(* extract_enable = "no", extract_reset = "no" *) reg [15:0] qx, qy;
	reg [31:0] az, bz, cz;
	(* extract_enable = "no", extract_reset = "no" *) reg [23:0] ent;
	reg [2:0] fl;
	reg raw;
	reg [1:0] fi;	/* S_FREE: vertex */
	integer k, k_b, k_c;	/* one per always block */

	/* Multisampling: MS_CTRL[3:0] = 1 (2x) or 2 (4x) and SAMPLE_KILL[3:0]. */
	reg ms4, ms2;
	reg [3:0] kill;

	always @(posedge clk or negedge sc_rst_n_l2[0])
		if (!sc_rst_n_l2[0]) begin
			ms4 <= 1'b0;
			ms2 <= 1'b0;
			ms4_a <= 1'b0;
			ms4_lm_r <= 9'd0;
			kill <= 4'd0;
		end else if (st_we && st_idx == GHCI_S_MS_CTRL) begin
			ms4 <= (ENABLE_MSAA != 0) && ((st_wdata[3:0] == 4'd1) || (st_wdata[3:0] == 4'd2));
			ms2 <= (ENABLE_MSAA != 0) && (st_wdata[3:0] == 4'd1);
			ms4_a <= (ENABLE_MSAA != 0) && ((st_wdata[3:0] == 4'd1) || (st_wdata[3:0] == 4'd2));
			ms4_lm_r <= {9{(ENABLE_MSAA != 0) && ((st_wdata[3:0] == 4'd1) || (st_wdata[3:0] == 4'd2))}};
		end else if (st_we && st_idx == GHCI_S_SAMPLE_KILL)
			kill <= (ENABLE_MSAA != 0) ? st_wdata[3:0] : 4'd0;

	always @(posedge clk or negedge sc_rst_n_l2[1])
		if (!sc_rst_n_l2[1]) begin
			ms4_misc_r <= 1'b0; ms4_misc_b <= 1'b0; ms4_misc_c <= 1'b0; ms4_misc_d <= 1'b0;
			ms4_misc_e <= 1'b0; ms4_misc_f <= 1'b0;
			ms4_fq_s_lo <= 1'b0; ms4_fq_s_hi <= 1'b0; ms4_fq_c <= 1'b0; ms4_triv_r <= 1'b0;
		end else begin
			ms4_misc_r <= ms4_a; ms4_misc_b <= ms4_a; ms4_misc_c <= ms4_a; ms4_misc_d <= ms4_a;
			ms4_misc_e <= ms4_a; ms4_misc_f <= ms4_a;
			ms4_fq_s_lo <= ms4_a; ms4_fq_s_hi <= ms4_a; ms4_fq_c <= ms4_a; ms4_triv_r <= ms4_a;
		end

	/* Coarse Tile Rasterizer Interface */
	reg coarse_tri_valid;
	wire coarse_tri_ready;
	wire [23:0] coarse_tile_valid_b;
	wire [4:0]  coarse_tile_last_b;
	wire [9:0]  coarse_busy_b;
	reg coarse_tile_ready;
	wire [15:0] coarse_tile_x, coarse_tile_y;
	wire [47:0] coarse_tile_e0, coarse_tile_e1, coarse_tile_e2;
	wire coarse_tile_trivial, coarse_tile_last, coarse_busy;

	reg [15:0] cur_tx, cur_ty;
	reg cur_last_tile;

	/* The edges back to the quad origin (S_IDLE), one quad right (ec + 2 A) and
	 * one row down (er + 2 B); */
	/* Registered next edges: the generic and ASIC steppers only. */
	(* extract_reset = "no" *) reg [47:0] r_er_next [0:2];
	(* extract_reset = "no" *) reg [47:0] r_ec_next [0:2];
	reg [2:0] r_er_c24, r_ec_c24;
	wire [47:0] er0 [0:2];
	wire [47:0] ec_n [0:2];
	wire [47:0] er_n [0:2];
	wire [23:0] ec_lo_w [0:2];
	wire [23:0] er_lo_w [0:2];
	wire [23:0] ec_hi_w [0:2];
	wire [23:0] er_hi_w [0:2];
	wire [2:0]  ec_c24_w, er_c24_w;
	wire [11:0] ed_carry_unused;
	genvar ge;
	generate
	for (ge = 0; ge < 3; ge = ge + 1) begin : g_er
		assign er0[ge] = sp_tri[96 * ge + 48 +: 48];
		wire [47:0] step_cx = a8[ge] <<< 1;
		wire [47:0] step_ry = b8[ge] <<< 1;
		wire ec_hi_co_u, er_hi_co_u;
		am_add #(.W(24)) u_ec_lo (.a(ec[ge][23:0]),  .b(step_cx[23:0]),  .ci(1'b0),        .s(ec_lo_w[ge]), .co(ec_c24_w[ge]));
		am_add #(.W(24)) u_ec_hi (.a(ec[ge][47:24]), .b(step_cx[47:24]), .ci(r_ec_c24[ge]), .s(ec_hi_w[ge]), .co(ec_hi_co_u));
		am_add #(.W(24)) u_er_lo (.a(er[ge][23:0]),  .b(step_ry[23:0]),  .ci(1'b0),        .s(er_lo_w[ge]), .co(er_c24_w[ge]));
		am_add #(.W(24)) u_er_hi (.a(er[ge][47:24]), .b(step_ry[47:24]), .ci(r_er_c24[ge]), .s(er_hi_w[ge]), .co(er_hi_co_u));
		assign ec_n[ge] = {ec_hi_w[ge], r_ec_next[ge][23:0]};
		assign er_n[ge] = {er_hi_w[ge], r_er_next[ge][23:0]};
		assign ed_carry_unused[4 * ge + 2] = ec_hi_co_u;
		assign ed_carry_unused[4 * ge + 3] = er_hi_co_u;
	end
	endgenerate

	/* Quad origin edge correction split across S_IDLE (x offset -> er_a_r) and S_SEQ (y offset -> ec/er) */
	wire [47:0] er_direct_init [0:2];
	generate
	if (COARSE_SCAN == 0) begin : g_er_direct
		for (ge = 0; ge < 3; ge = ge + 1) begin : g_direct_corr
			wire [47:0] ta8 = {{16{sp_tri[96 * ge + 23]}}, sp_tri[96 * ge +: 24], 8'd0};
			wire [47:0] er_a_w;
			(* extract_reset = "no" *) reg [47:0] er_a_r;
			am_sub #(.W(48)) u_er_a (
				.a(er0[ge]),
				.b(sp_tri[288] ? ta8 : 48'd0),
				.bi(1'b0),
				.d(er_a_w),
				.bo(ed_carry_unused[4 * ge])
			);
			always @(posedge clk) begin
				if (r_st_idle_era[3 * ge + 0]) er_a_r[15:0]  <= er_a_w[15:0];
				if (r_st_idle_era[3 * ge + 1]) er_a_r[31:16] <= er_a_w[31:16];
				if (r_st_idle_era[3 * ge + 2]) er_a_r[47:32] <= er_a_w[47:32];
			end
			am_sub #(.W(48)) u_er0 (
				.a(er_a_r),
				.b(by0[0] ? b8[ge] : 48'd0),
				.bi(1'b0),
				.d(er_direct_init[ge]),
				.bo(ed_carry_unused[4 * ge + 1])
			);
		end
	end else begin : g_no_direct_corr
		for (ge = 0; ge < 3; ge = ge + 1) begin : g_direct_raw
			assign er_direct_init[ge] = er0[ge];
			assign ed_carry_unused[4 * ge +: 2] = 2'b00;
		end
	end
	endgenerate

	/* Sample offsets generator */
	wire [143:0] eb_cov_unused;
	wire [143:0] lowmv;
	wire [143:0] cov_op, cov_oq, cov_op_b, cov_oq_b;
	/* we_sp_cv_v used below */
	wire [5:0] we_sp_cv_v = r_st_idle_cv & {6{sp_valid_v[13]}};
	generate
	if (ENABLE_MSAA != 0) begin : g_cov
		wire [2:0] cv_ea_s23 = {sp_tri[215], sp_tri[119], sp_tri[23]};
		atg_rx_cov_asic cv (
			.clk(clk),
			.rst_n(sc_rst_n_l2[2]),
			.i_load_v(we_sp_cv_v),
			.i_ab({sp_tri[239:216], cv_ea_s23[2], sp_tri[214:192],
			       sp_tri[143:120], cv_ea_s23[1], sp_tri[118:96],
			       sp_tri[47:24],   cv_ea_s23[0], sp_tri[22:0]}),
			.i_ec({ec[2], ec[1], ec[0]}),
			.i_start_v(12'd0),
			.i_step_v(12'd0),
			.i_sc_v(24'd0),
			.i_samp_v(24'd0),
			.i_ms2(ms2),
			.o_eb(eb_cov_unused),
			.o_lowm(lowmv),
			.o_op(cov_op),
			.o_oq(cov_oq),
			.o_op_b(cov_op_b),
			.o_oq_b(cov_oq_b)
		);
	end else begin : g_no_cov
		assign eb_cov_unused = 144'd0;
		assign lowmv = 144'd0;
		assign cov_op = 144'd0;
		assign cov_oq = 144'd0;
		assign cov_op_b = 144'd0;
		assign cov_oq_b = 144'd0;
	end
	endgenerate

	wire s_e0_a_scan_ext, s_e0_b_scan_ext, s_e1_a_scan_ext, s_e1_b_scan_ext, s_e2_a_scan_ext, s_e2_b_scan_ext;
	wire s_e0_a_scan = s_e0_a_scan_ext;
	wire s_e0_b_scan = s_e0_b_scan_ext;
	wire s_e1_a_scan = s_e1_a_scan_ext;
	wire s_e1_b_scan = s_e1_b_scan_ext;
	wire s_e2_a_scan = s_e2_a_scan_ext;
	wire s_e2_b_scan = s_e2_b_scan_ext;

	reg [31:0] t1_0, t1_1, t1_2, t1_3;
	wire [31:0] fm_r, fa_r;
	wire [3:0] se0a_ce_l = sp_sgn_crs_v[3:0],   se0b_ce_l = sp_sgn_crs_v[7:4];
	wire [3:0] se1a_ce_l = sp_sgn_crs_v[11:8],  se1b_ce_l = sp_sgn_crs_v[15:12];
	wire [3:0] se2a_ce_l = sp_sgn_crs_v[19:16], se2b_ce_l = sp_sgn_crs_v[23:20];
	wire s_e0_a_coarse_reg = sp_sgn_crs_v[0],  s_e0_b_coarse_reg = sp_sgn_crs_v[4];
	wire s_e1_a_coarse_reg = sp_sgn_crs_v[8],  s_e1_b_coarse_reg = sp_sgn_crs_v[12];
	wire s_e2_a_coarse_reg = sp_sgn_crs_v[16], s_e2_b_coarse_reg = sp_sgn_crs_v[20];
	assign s_e0_a_scan_ext = sp_sgn_crs_v[0];
	assign s_e0_b_scan_ext = sp_sgn_crs_v[4];
	assign s_e1_a_scan_ext = sp_sgn_crs_v[8];
	assign s_e1_b_scan_ext = sp_sgn_crs_v[12];
	assign s_e2_a_scan_ext = sp_sgn_crs_v[16];
	assign s_e2_b_scan_ext = sp_sgn_crs_v[20];
	wire [47:0] lowm0_muxed = {ms4_lm_r[2] ? lowmv[32 +: 16] : 16'd0, ms4_lm_r[1] ? lowmv[16 +: 16] : 16'd0, ms4_lm_r[0] ? lowmv[0 +: 16] : 16'd0};
	wire [47:0] lowm1_muxed = {ms4_lm_r[5] ? lowmv[80 +: 16] : 16'd0, ms4_lm_r[4] ? lowmv[64 +: 16] : 16'd0, ms4_lm_r[3] ? lowmv[48 +: 16] : 16'd0};
	wire [47:0] lowm2_muxed = {ms4_lm_r[8] ? lowmv[128 +: 16] : 16'd0, ms4_lm_r[7] ? lowmv[112 +: 16] : 16'd0, ms4_lm_r[6] ? lowmv[96 +: 16] : 16'd0};
	wire ms4_misc = ms4_misc_r;
	wire ms4_act = ms4;


	generate
	if (COARSE_SCAN != 0) begin : g_coarse
		atg_rx_coarse u_coarse (
			.clk(clk),
			.rst_n(sc_rst_n_l2[3]),
			.tri_valid(coarse_tri_valid),
			.tri_ready(coarse_tri_ready),
			.bbox_min_x(sp_tri[303:288]),
			.bbox_min_y(sp_tri[319:304]),
			.bbox_max_x(sp_tri[335:320]),
			.bbox_max_y(sp_tri[351:336]),
			.e0_a8({{4{se0a_ce_l[3]}}, {4{se0a_ce_l[2]}}, {4{se0a_ce_l[1]}}, {4{se0a_ce_l[0]}}, sp_tri[0 +: 24], 8'd0}),
			.e0_b8({{4{se0b_ce_l[3]}}, {4{se0b_ce_l[2]}}, {4{se0b_ce_l[1]}}, {4{se0b_ce_l[0]}}, sp_tri[24 +: 24], 8'd0}),
			.e0_er(er0[0]),
			.e1_a8({{4{se1a_ce_l[3]}}, {4{se1a_ce_l[2]}}, {4{se1a_ce_l[1]}}, {4{se1a_ce_l[0]}}, sp_tri[96 +: 24], 8'd0}),
			.e1_b8({{4{se1b_ce_l[3]}}, {4{se1b_ce_l[2]}}, {4{se1b_ce_l[1]}}, {4{se1b_ce_l[0]}}, sp_tri[96 + 24 +: 24], 8'd0}),
			.e1_er(er0[1]),
			.e2_a8({{4{se2a_ce_l[3]}}, {4{se2a_ce_l[2]}}, {4{se2a_ce_l[1]}}, {4{se2a_ce_l[0]}}, sp_tri[192 +: 24], 8'd0}),
			.e2_b8({{4{se2b_ce_l[3]}}, {4{se2b_ce_l[2]}}, {4{se2b_ce_l[1]}}, {4{se2b_ce_l[0]}}, sp_tri[192 + 24 +: 24], 8'd0}),
			.e2_er(er0[2]),
			.lowm0(lowm0_muxed),
			.lowm1(lowm1_muxed),
			.lowm2(lowm2_muxed),
			.tile_valid(coarse_tile_valid),
			.tile_valid_b(coarse_tile_valid_b),
			.tile_last_b(coarse_tile_last_b),
			.busy_b(coarse_busy_b),
			.tile_ready(coarse_tile_ready),
			.tile_x(coarse_tile_x),
			.tile_y(coarse_tile_y),
			.tile_e0(coarse_tile_e0),
			.tile_e1(coarse_tile_e1),
			.tile_e2(coarse_tile_e2),
			.tile_trivial(coarse_tile_trivial),
			.tile_last(coarse_tile_last),
			.busy(coarse_busy)
		);
	end else begin : g_no_coarse
		assign coarse_tri_ready = 1'b1;
		assign coarse_tile_valid = 1'b0;
		assign coarse_tile_valid_b = 24'd0;
		assign coarse_tile_last_b = 5'd0;
		assign coarse_busy_b = 10'd0;
		assign coarse_tile_x = 16'd0;
		assign coarse_tile_y = 16'd0;
		assign coarse_tile_e0 = 48'd0;
		assign coarse_tile_e1 = 48'd0;
		assign coarse_tile_e2 = 48'd0;
		assign coarse_tile_trivial = 1'b0;
		assign coarse_tile_last = 1'b0;
		assign coarse_busy = 1'b0;
	end
	endgenerate

	/* Hierarchical Early-Z (Hi-Z) RAM */
	wire hiz_cull;
	wire [15:0] hiz_rd_zmax;
	generate
	reg [127:0] zv;
	if (ENABLE_EARLY_Z != 0) begin : g_hiz
		wire [10:0] hiz_rd_addr = {cur_ty[8:3], cur_tx[8:4]};
		wire hiz_wr_en = (st == S_Z) && (zc == 5'd19);
		wire [10:0] hiz_wr_addr = {qy[8:3], qx[8:4]};
		wire [15:0] hiz_wr_z = zv[31:16];
		atg_rx_hiz #(
			.DEPTH_W(16),
			.TILE_ADDR_W(11)
		) u_hiz (
			.clk(clk),
			.rst_n(sc_rst_n_l2[4]),
			.clear(st_we && st_idx == GHCI_S_DEPTH),
			.rd_addr(hiz_rd_addr),
			.rd_zmax(hiz_rd_zmax),
			.wr_en(hiz_wr_en),
			.wr_addr(hiz_wr_addr),
			.wr_zmax(hiz_wr_z)
		);
		assign hiz_cull = 1'b0;
	end else begin : g_no_hiz
		assign hiz_cull = 1'b0;
		assign hiz_rd_zmax = 16'd0;
	end
	endgenerate

	/* Quad lane coordinate stepping: qx and qy are always even, so +1 is bit 0 set */
	wire [16:0] qx1 = {1'b0, qx[15:1], 1'b1};
	wire [16:0] qy1 = {1'b0, qy[15:1], 1'b1};
	wire [16:0] qx2, qy2;
	wire [3:0] qstep_carry_unused;
	assign qstep_carry_unused[1:0] = 2'b00;
	/* Pure-LUT 4-bit prefix-AND incrementer on [15:1] for +2 (<= 7 cmos3 vs 14) */
	function [16:0] scan_inc2;
		input [15:0] q;
		reg g4_0, g4_1, g4_2, c5, c9, c13;
		reg [3:0] b0, b1, b2, b3, i0, i1, i2, i3;
		begin
			b0 = q[4:1];
			b1 = q[8:5];
			b2 = q[12:9];
			b3 = {1'b0, q[15:13]};
			g4_0 = (b0[3] & b0[2]) & (b0[1] & b0[0]);
			g4_1 = (b1[3] & b1[2]) & (b1[1] & b1[0]);
			g4_2 = (b2[3] & b2[2]) & (b2[1] & b2[0]);
			c5   = g4_0;
			c9   = g4_1 & g4_0;
			c13  = g4_2 & c9;
			i0 = {b0[3] ^ (b0[2] & b0[1] & b0[0]), b0[2] ^ (b0[1] & b0[0]), b0[1] ^ b0[0], ~b0[0]};
			i1 = {b1[3] ^ (b1[2] & b1[1] & b1[0]), b1[2] ^ (b1[1] & b1[0]), b1[1] ^ b1[0], ~b1[0]};
			i2 = {b2[3] ^ (b2[2] & b2[1] & b2[0]), b2[2] ^ (b2[1] & b2[0]), b2[1] ^ b2[0], ~b2[0]};
			i3 = {b3[3] ^ (b3[2] & b3[1] & b3[0]), b3[2] ^ (b3[1] & b3[0]), b3[1] ^ b3[0], ~b3[0]};
			scan_inc2 = {
				c13 ? i3 : b3,
				c9  ? i2 : b2,
				c5  ? i1 : b1,
				i0,
				q[0]
			};
		end
	endfunction
	assign qx2 = scan_inc2(qx);
	assign qy2 = scan_inc2(qy);
	assign qstep_carry_unused[3:2] = 2'b00;

	/* Precompute ab8 = a8 + b8 */
	(* extract_reset = "no", equivalent_register_removal = "no" *) reg signed [47:0] ab8 [0:2];
	wire signed [47:0] ab8_comb [0:2];
	wire [2:0] ab8_carry_unused;
	generate
	for (ge = 0; ge < 3; ge = ge + 1) begin : g_ab8
		am_add #(.W(48)) u_ab8 (.a(a8[ge]), .b(b8[ge]), .ci(1'b0), .s(ab8_comb[ge]), .co(ab8_carry_unused[ge]));
	end
	endgenerate

	/* Lane edge values at pixel centre: ec, + A, + B, + (A + B) (2-cycle 24+24 under !SYNTH_KINTEX7) */
	wire [12*48-1:0] lve_comb;
	wire [12*24-1:0] lve_lo_w;
	wire [12*24-1:0] lve_hi_w;
	wire [11:0] lve_c24_w;
	reg  [11:0] r_lve_c24;	/* the generic and ASIC lve adders only */
	wire [8:0] lve_carry_unused;
	(* extract_reset = "no" *) reg [12*48-1:0] r_lve;
	generate
	for (ge = 0; ge < 3; ge = ge + 1) begin : g_lv
		assign lve_lo_w[24 * (4 * ge) +: 24] = ec[ge][23:0];
		assign lve_hi_w[24 * (4 * ge) +: 24] = ec[ge][47:24];
		assign lve_c24_w[4 * ge] = 1'b0;
		wire la_hi_co_u, lb_hi_co_u, lab_hi_co_u;
		am_add #(.W(24)) u_la_lo  (.a(ec[ge][23:0]),  .b(a8[ge][23:0]),  .ci(1'b0),                  .s(lve_lo_w[24*(4*ge+1) +: 24]), .co(lve_c24_w[4*ge+1]));
		am_add #(.W(24)) u_la_hi  (.a(ec[ge][47:24]), .b(a8[ge][47:24]), .ci(r_lve_c24[4*ge+1]),     .s(lve_hi_w[24*(4*ge+1) +: 24]), .co(la_hi_co_u));
		am_add #(.W(24)) u_lb_lo  (.a(ec[ge][23:0]),  .b(b8[ge][23:0]),  .ci(1'b0),                  .s(lve_lo_w[24*(4*ge+2) +: 24]), .co(lve_c24_w[4*ge+2]));
		am_add #(.W(24)) u_lb_hi  (.a(ec[ge][47:24]), .b(b8[ge][47:24]), .ci(r_lve_c24[4*ge+2]),     .s(lve_hi_w[24*(4*ge+2) +: 24]), .co(lb_hi_co_u));
		am_add #(.W(24)) u_lab_lo (.a(ec[ge][23:0]),  .b(ab8[ge][23:0]), .ci(1'b0),                  .s(lve_lo_w[24*(4*ge+3) +: 24]), .co(lve_c24_w[4*ge+3]));
		am_add #(.W(24)) u_lab_hi (.a(ec[ge][47:24]), .b(ab8[ge][47:24]), .ci(r_lve_c24[4*ge+3]),    .s(lve_hi_w[24*(4*ge+3) +: 24]), .co(lab_hi_co_u));
		assign lve_comb[48*(4*ge+0) +: 48] = {lve_hi_w[24*(4*ge+0) +: 24], lve_lo_w[24*(4*ge+0) +: 24]};
		assign lve_comb[48*(4*ge+1) +: 48] = {lve_hi_w[24*(4*ge+1) +: 24], lve_lo_w[24*(4*ge+1) +: 24]};
		assign lve_comb[48*(4*ge+2) +: 48] = {lve_hi_w[24*(4*ge+2) +: 24], lve_lo_w[24*(4*ge+2) +: 24]};
		assign lve_comb[48*(4*ge+3) +: 48] = {lve_hi_w[24*(4*ge+3) +: 24], lve_lo_w[24*(4*ge+3) +: 24]};
		assign lve_carry_unused[3 * ge + 0] = la_hi_co_u;
		assign lve_carry_unused[3 * ge + 1] = lb_hi_co_u;
		assign lve_carry_unused[3 * ge + 2] = lab_hi_co_u;
	end
	endgenerate

	genvar glva;
	generate
		for (glva = 0; glva < 12; glva = glva + 1) begin : g_lve_asic
			always @(posedge clk) begin
				if (r_st_walk_lve[glva])
					r_lve[48 * glva +: 16] <= lve_lo_w[24 * glva +: 16];
				if (r_st_walk_lve[12 + (glva / 2)])
					r_lve[48 * glva + 16 +: 8] <= lve_lo_w[24 * glva + 16 +: 8];
				if (r_st_samp_lve[glva])
					r_lve[48 * glva + 24 +: 16] <= lve_hi_w[24 * glva +: 16];
				if (r_st_samp_lve[12 + (glva / 2)])
					r_lve[48 * glva + 40 +: 8] <= lve_hi_w[24 * glva + 16 +: 8];
			end
		end
	endgenerate
	always @(posedge clk) begin
		if (r_st_walk_lve[18]) r_lve_c24 <= lve_c24_w;
	end

	/* Parallel sample evaluation: 3 edges x 4 lanes x MSAA_SAMPLES (2-cycle 24+24 under !SYNTH_KINTEX7) */
	wire [47:0] esamp_sign;
	wire [47:0] esamp_c24_w;
	reg  [47:0] r_esamp_c24;
	wire [47:0] esamp_carry_unused;
	wire [48*47-1:0] esamp_unused;
	genvar gk, gs;
	generate
	if (ENABLE_MSAA != 0) begin : g_msaa_eval
		for (ge = 0; ge < 3; ge = ge + 1) begin : g_samp_e
			for (gk = 0; gk < 4; gk = gk + 1) begin : g_samp_k
				(* keep = "true" *) wire signed [47:0] ope_k = (gk < 2) ? cov_op[48 * ge +: 48] : cov_op_b[48 * ge +: 48];
				(* keep = "true" *) wire signed [47:0] oqe_k = (gk < 2) ? cov_oq[48 * ge +: 48] : cov_oq_b[48 * ge +: 48];
				wire signed [47:0] lve_val = r_lve[48 * (4 * ge + gk) +: 48];
				wire signed [47:0] lve_val_hi = lve_val;
				for (gs = 0; gs < 4; gs = gs + 1) begin : g_samp_s
					localparam integer idx = 16 * ge + 4 * gk + gs;
					if (gs < MSAA_SAMPLES) begin : g_active_sample
						wire signed [47:0] s_off = (gs == 0 || gs == 3) ? ope_k : oqe_k;
`ifdef MUT_SAMPLE_SWAP
						wire s_sub = ms2 ? (gs == 0) : (gs == 0 || gs == 1);
`else
						wire s_sub = ms2 ? (gs == 1) : (gs == 0 || gs == 2);
`endif
						/* 26-bit CLA carry-out S_EVAL0 (3->9->26 tree, <= 7 cmos3) + 21-bit CLA carry-select S_EVAL1 */
						wire [47:0] s_off_xor = s_sub ? ~s_off : s_off;
						wire [25:0] es_g = lve_val[25:0] & s_off_xor[25:0];
						wire [25:0] es_p = lve_val[25:0] | s_off_xor[25:0];
						wire [7:0] es_g3, es_p3;
						genvar ges;
						for (ges = 0; ges < 8; ges = ges + 1) begin : g_es3
							assign es_p3[ges] = &es_p[3*ges +: 3];
							assign es_g3[ges] = es_g[3*ges+2] | (es_p[3*ges+2] & es_g[3*ges+1]) |
							                    (es_p[3*ges+2] & es_p[3*ges+1] & es_g[3*ges]);
						end
						wire es_g2t = es_g[25] | (es_p[25] & es_g[24]);
						wire es_p2t = es_p[25] & es_p[24];
						wire es_g9_0 = es_g3[2] | (es_p3[2] & es_g3[1]) | (es_p3[2] & es_p3[1] & es_g3[0]);
						wire es_p9_0 = &es_p3[2:0];
						wire es_g9_1 = es_g3[5] | (es_p3[5] & es_g3[4]) | (es_p3[5] & es_p3[4] & es_g3[3]);
						wire es_p9_1 = &es_p3[5:3];
						wire es_g8_2 = es_g2t   | (es_p2t   & es_g3[7]) | (es_p2t   & es_p3[7] & es_g3[6]);
						wire es_p8_2 = es_p2t   & es_p3[7] & es_p3[6];
						assign esamp_c24_w[idx] = es_g8_2 | (es_p8_2 & es_g9_1) | (es_p8_2 & es_p9_1 & es_g9_0) |
						                          (es_p8_2 & es_p9_1 & es_p9_0 & s_sub);
						wire [25:0] s_lo_u = {25'd0, es_g[0] & es_p[0]};

						wire [20:0] hs_g = lve_val[46:26] & s_off_xor[46:26];
						wire [20:0] hs_p = lve_val[46:26] | s_off_xor[46:26];
						wire [6:0] hs_g3, hs_p3;
						genvar ghs;
						for (ghs = 0; ghs < 7; ghs = ghs + 1) begin : g_hsg3
							assign hs_p3[ghs] = &hs_p[3*ghs +: 3];
							assign hs_g3[ghs] = hs_g[3*ghs+2] | (hs_p[3*ghs+2] & hs_g[3*ghs+1]) |
							                    (hs_p[3*ghs+2] & hs_p[3*ghs+1] & hs_g[3*ghs]);
						end
						wire hs_g6_0  = hs_g3[1] | (hs_p3[1] & hs_g3[0]);
						wire hs_p6_0  = hs_p3[1] & hs_p3[0];
						wire hs_g6_1  = hs_g3[3] | (hs_p3[3] & hs_g3[2]);
						wire hs_p6_1  = hs_p3[3] & hs_p3[2];
						wire hs_c38   = hs_g6_1 | (hs_p6_1 & hs_g6_0) | (hs_p6_1 & hs_p6_0 & r_esamp_c24[idx]);

						wire hs_c47_0 = hs_g3[6] | (hs_p3[6] & hs_g3[5]) | (hs_p3[6] & hs_p3[5] & hs_g3[4]);
						wire hs_c47_1 = hs_c47_0 | (&hs_p3[6:4]);
						wire hs_s47   = lve_val[47] ^ s_off_xor[47];
						wire hs_e0    = hs_s47 ^ hs_c47_0;
						wire hs_e1    = hs_s47 ^ hs_c47_1;
						assign esamp_sign[idx] = hs_c38 ? hs_e1 : hs_e0;
						assign esamp_carry_unused[idx] = hs_g[0];
						assign esamp_unused[47 * idx +: 47] = {21'd0, s_lo_u};
					end else begin : g_inactive_sample
						assign esamp_sign[idx] = 1'b0;
						assign esamp_c24_w[idx] = 1'b0;
						assign esamp_carry_unused[idx] = 1'b0;
						assign esamp_unused[47 * idx +: 47] = 47'd0;
					end
				end
			end
		end
	end else begin : g_no_msaa_eval
		assign esamp_sign = 48'd0;
		assign esamp_c24_w = 48'd0;
		assign esamp_carry_unused = 48'd0;
		assign esamp_unused = { (48*47){1'b0} };
	end
	endgenerate

	/* Registered sample signs and edge signs to break carry chain before coverage logic */
	(* dont_touch = "true", extract_reset = "no" *) reg [47:0] r_esamp_sign;
	(* dont_touch = "true", extract_reset = "no" *) reg [11:0] r_lve_sign;
	(* dont_touch = "true", extract_reset = "no" *) reg [3:0] r_inb;
	(* extract_reset = "no" *) reg [7:0] r_q_lt_b;

	/* Quad lane in-bounds logic: evaluated at S_WALK via pure-LUT 17-bit comparators, registered to r_inb */
	wire qx0_lt_bx0, qx0_lt_bx1, qx1_lt_bx0, qx1_lt_bx1;
	wire qy0_lt_by0, qy0_lt_by1, qy1_lt_by0, qy1_lt_by1;
	/* Balanced 2->4->8->16->17 pure-gate unsigned < (<= 8 cmos3) */
	function lt17_u;
		input [16:0] a, b;
		reg [15:0] g, p;
		reg [7:0] g2, p2;
		reg [3:0] g4, p4;
		reg [1:0] g8, p8;
		reg lt16;
		integer k2;
		begin
			g = (~a[15:0]) & b[15:0];
			p = (~a[15:0]) | b[15:0];
			for (k2 = 0; k2 < 8; k2 = k2 + 1) begin
				g2[k2] = g[2*k2+1] | (p[2*k2+1] & g[2*k2]);
				p2[k2] = p[2*k2+1] & p[2*k2];
			end
			for (k2 = 0; k2 < 4; k2 = k2 + 1) begin
				g4[k2] = g2[2*k2+1] | (p2[2*k2+1] & g2[2*k2]);
				p4[k2] = p2[2*k2+1] & p2[2*k2];
			end
			g8[0] = g4[1] | (p4[1] & g4[0]); p8[0] = p4[1] & p4[0];
			g8[1] = g4[3] | (p4[3] & g4[2]); p8[1] = p4[3] & p4[2];
			lt16  = g8[1] | (p8[1] & g8[0]);
			lt17_u = (!a[16] & b[16]) | ((!a[16] | b[16]) & lt16);
		end
	endfunction
	function u16_gt;
		input [15:0] a, b;
		begin
			u16_gt = lt17_u({1'b0, b}, {1'b0, a});
		end
	endfunction
	wire inb_d_unused = 1'b0;
	assign qx0_lt_bx0 = lt17_u({1'b0, qx}, {1'b0, bx0});
	assign qx0_lt_bx1 = lt17_u({1'b0, qx}, {1'b0, bx1});
	assign qx1_lt_bx0 = lt17_u(qx1,        {1'b0, bx0});
	assign qx1_lt_bx1 = lt17_u(qx1,        {1'b0, bx1});
	assign qy0_lt_by0 = lt17_u({1'b0, qy}, {1'b0, by0});
	assign qy0_lt_by1 = lt17_u({1'b0, qy}, {1'b0, by1});
	assign qy1_lt_by0 = lt17_u(qy1,        {1'b0, by0});
	assign qy1_lt_by1 = lt17_u(qy1,        {1'b0, by1});

	wire x0_ok = !r_q_lt_b[0] && r_q_lt_b[1];
	wire x1_ok = !r_q_lt_b[2] && r_q_lt_b[3];
	wire y0_ok = !r_q_lt_b[4] && r_q_lt_b[5];
	wire y1_ok = !r_q_lt_b[6] && r_q_lt_b[7];

	wire [3:0] inb_comb;
	assign inb_comb[0] = x0_ok && y0_ok;
	assign inb_comb[1] = x1_ok && y0_ok;
	assign inb_comb[2] = x0_ok && y1_ok;
	assign inb_comb[3] = x1_ok && y1_ok;

	/* Coverage logic: purely random logic evaluated from flops in S_EVAL */
	reg [3:0] cov_edge;
	reg [3:0] ccov_comb;
	reg [15:0] scov_comb;
	integer e, ln, sm;

	always @(*) begin
		for (ln = 0; ln < 4; ln = ln + 1) begin
			cov_edge[ln] = r_inb[ln];
			ccov_comb[ln] = r_inb[ln];
			for (e = 0; e < 3; e = e + 1) begin
				if (r_lve_sign[4 * e + ln]) begin
					cov_edge[ln] = 1'b0;
					ccov_comb[ln] = 1'b0;
				end
			end
			for (sm = 0; sm < 4; sm = sm + 1) begin
				if (ENABLE_MSAA != 0) begin
					scov_comb[4 * ln + sm] = r_inb[ln] && !kill[sm] && (sm < MSAA_SAMPLES) && (!ms2 || (sm < 2)) &&
						!r_esamp_sign[16 * 0 + 4 * ln + sm] &&
						!r_esamp_sign[16 * 1 + 4 * ln + sm] &&
						!r_esamp_sign[16 * 2 + 4 * ln + sm];
				end else begin
					scov_comb[4 * ln + sm] = (sm == 0) ? (r_inb[ln] && !kill[0] && ccov_comb[ln]) : 1'b0;
				end
			end
		end
	end

	/* Trivial accept quad coverage */
	reg [3:0] cov_triv;
	reg [15:0] scov_triv;
	always @(*) begin
		for (ln = 0; ln < 4; ln = ln + 1) begin
			cov_triv[ln] = r_inb[ln];
			for (sm = 0; sm < 4; sm = sm + 1) begin
				if (ENABLE_MSAA != 0)
					scov_triv[4 * ln + sm] = r_inb[ln] && !kill[sm] && (sm < MSAA_SAMPLES) && (!ms2 || (sm < 2));
				else
					scov_triv[4 * ln + sm] = (sm == 0) ? (r_inb[ln] && !kill[0]) : 1'b0;
			end
		end
	end

	/* Combined quad evaluation results */
	wire [3:0] cur_cov  = cur_triv_r[1] ? cov_triv : cov_edge;
	wire [3:0] cur_ccov = cur_triv_r[2] ? cov_triv : ccov_comb;
	wire [15:0] cur_scov = {cur_triv_r[4] ? scov_triv[15:8] : scov_comb[15:8],
		cur_triv_r[3] ? scov_triv[7:0] : scov_comb[7:0]};
	wire [3:0] cov1 = cur_cov & ~{4{kill[0]}};

	(* extract_enable = "no", extract_reset = "no" *) reg [15:0] scov_reg;
	(* extract_enable = "no", extract_reset = "no" *) reg [3:0] ccov_reg;
	(* extract_enable = "no", extract_reset = "no" *) reg [3:0] cov_reg;

	/* Pre-computed in S_SAMP for shallow <= 4-LUT S_EVAL (decouples kill from S_EVAL critical path) */
	reg [15:0] r_s_act_pre;
	reg [3:0]  r_lve_inb_kill;
	reg [3:0]  r_lve_inb_nokill;
	reg        r_w_empty_triv;
	wire [3:0] cov1_edge = cov_edge & ~{4{kill[0]}};
	wire [3:0] cov1_triv = cov_triv & ~{4{kill[0]}};
	wire w_empty_triv = wm_r[11] ? (ms4_triv_r ? (scov_triv == 16'd0) : (cov1_triv == 4'd0)) : (cov_triv == 4'd0);
	reg [3:0] r_quad_cov_ms4;
	reg       r_w_empty_lve;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_quad_cov_ms4_b, r_quad_cov_ms4_c, r_quad_cov_ms4_d, r_quad_cov_ms4_e, r_quad_cov_ms4_f;
	(* keep = "true", dont_touch = "true" *) reg       r_w_empty_lve_b, r_w_empty_lve_c, r_w_empty_lve_d, r_w_empty_lve_e, r_w_empty_lve_f;
	(* keep = "true", dont_touch = "true" *) reg       r_w_empty_triv_b, r_w_empty_triv_c, r_w_empty_triv_d, r_w_empty_triv_e, r_w_empty_triv_f;
	wire [15:0] s_act_asic;
	wire [3:0] quad_cov_asic;
	genvar gsi_a;
	generate
		for (gsi_a = 0; gsi_a < 16; gsi_a = gsi_a + 1) begin : g_s_act_a
			assign s_act_asic[gsi_a] = r_s_act_pre[gsi_a] &&
				!(r_esamp_sign[gsi_a] | r_esamp_sign[16 + gsi_a] | r_esamp_sign[32 + gsi_a]);
		end
		for (gsi_a = 0; gsi_a < 4; gsi_a = gsi_a + 1) begin : g_q_act_a
			assign quad_cov_asic[gsi_a] = |s_act_asic[4 * gsi_a +: 4];
		end
	endgenerate
	wire w_empty_edge_ms4 = (r_quad_cov_ms4 == 4'd0);
	wire w_empty_edge_lve = wm_r[10] ? (r_lve_inb_kill == 4'd0) : (r_lve_inb_nokill == 4'd0);
	wire w_empty_edge   = (wm_r[20] && ms4_misc_r) ? (r_quad_cov_ms4   == 4'd0) : r_w_empty_lve;
	wire w_empty_edge_b = (wm_r[21] && ms4_misc_b) ? (r_quad_cov_ms4_b == 4'd0) : r_w_empty_lve_b;
	wire w_empty_edge_c = (wm_r[22] && ms4_misc_c) ? (r_quad_cov_ms4_c == 4'd0) : r_w_empty_lve_c;
	wire w_empty_edge_d = (wm_r[23] && ms4_misc_d) ? (r_quad_cov_ms4_d == 4'd0) : r_w_empty_lve_d;
	wire w_empty_edge_e = (wm_r[24] && ms4_misc_e) ? (r_quad_cov_ms4_e == 4'd0) : r_w_empty_lve_e;
	wire w_empty_edge_f = (wm_r[25] && ms4_misc_f) ? (r_quad_cov_ms4_f == 4'd0) : r_w_empty_lve_f;
	wire w_empty   = cur_triv_r[0] ? r_w_empty_triv   : w_empty_edge;
	wire w_empty_b = cur_triv_r[1] ? r_w_empty_triv_b : w_empty_edge_b;
	wire w_empty_c = cur_triv_r[2] ? r_w_empty_triv_c : w_empty_edge_c;
	wire w_empty_d = cur_triv_r[7] ? r_w_empty_triv_d : w_empty_edge_d;
	wire w_empty_e = cur_triv_r[5] ? r_w_empty_triv_e : w_empty_edge_e;
	wire w_empty_f = cur_triv_r[6] ? r_w_empty_triv_f : w_empty_edge_f;
	wire [3:0] unused_cov1_edge = cov1_edge;

	/* Stepping within 8x8 coarse tile or bounding box (Kogge-Stone am_sub comparators) */
	wire [15:0] cur_tx_end, cur_ty_end;
	wire [1:0] tend_carry_unused;
	generate
	if (COARSE_SCAN != 0) begin : g_coarse_end
		am_add #(.W(16)) u_tx_end (.a(cur_tx), .b(16'd8), .ci(1'b0), .s(cur_tx_end), .co(tend_carry_unused[0]));
		am_add #(.W(16)) u_ty_end (.a(cur_ty), .b(16'd8), .ci(1'b0), .s(cur_ty_end), .co(tend_carry_unused[1]));
	end else begin : g_direct_end
		assign cur_tx_end = bx1;
		assign cur_ty_end = by1;
		assign tend_carry_unused = 2'd0;
	end
	endgenerate

	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
	reg [16:0] r_qx2, r_qy2;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
	reg [15:0] r_cur_tx_end, r_cur_ty_end;
	wire qx2_lt_txe, qx2_lt_bx1, qy2_lt_tye, qy2_lt_by1;
	wire tre_d_unused = 1'b0;
	assign qx2_lt_txe = lt17_u(r_qx2, {1'b0, r_cur_tx_end});
	assign qx2_lt_bx1 = lt17_u(r_qx2, {1'b0, bx1});
	assign qy2_lt_tye = lt17_u(r_qy2, {1'b0, r_cur_ty_end});
	assign qy2_lt_by1 = lt17_u(r_qy2, {1'b0, by1});
	wire tile_row_end = !qx2_lt_txe || !qx2_lt_bx1;
	wire tile_col_end = !qy2_lt_tye || !qy2_lt_by1;

	/* Depth: z = (Az i + Bz j) + Cz, i = x - bx0, j = y - by0, clamped to [0, 1].
	 * Stage 0 (zc == 0): latch dx0, dx1, dy0, dy1 (17-bit sub).
	 * Stage 1 (zc == 1): 17-bit LZC -> r_z_lz, r_z_is0 (<= 6 cmos3).
	 * Stage 2 (zc == 2): shift+pack fix2f -> r_fdx*, start fmul.
	 * Stage 3..10: fmul.
	 * Stage 11..19: fadd (two phases: Az*i + Bz*j, then + Cz).
	 * Stage 21..24: write zv, transition to S_EMIT at zc == 24.
	 */
	(* extract_enable = "no", extract_reset = "no" *) reg [24:0] zc_oh;
	reg [1:0] r_zl;
	(* extract_enable = "no", extract_reset = "no" *) reg [3:0] zmask;

	wire [16:0] dx0_comb, dy0_comb, dx1_comb, dy1_comb;
	wire [3:0] dxy_carry_unused;
	/* Zero-XOR 4x4-bit borrow lookahead with speculative 4-bit sum (<= 8 cmos3 vs 14) */
	function [16:0] scan_sub17;
		input [16:0] a;
		input [15:0] b;
		reg [15:0] gb, pb, px;
		reg [7:0] gn2, pn2;
		reg [3:0] g4, p4, c4;
		reg gn8_0, pn8_0, g8_1, p8_1;
		integer m, kb;
		reg [3:0] g4b, p4b, x4b, s0, s1;
		reg c0_1, c0_2, c0_3, c1_1, c1_2, c1_3;
		begin
			gb = (~a[15:0]) & b;
			pb = (~a[15:0]) | b;
			px = a[15:0] ^ b;
			for (kb = 0; kb < 8; kb = kb + 1) begin
				gn2[kb] = !(gb[2*kb+1] | (pb[2*kb+1] & gb[2*kb]));
				pn2[kb] = !(pb[2*kb+1] & pb[2*kb]);
			end
			for (kb = 0; kb < 4; kb = kb + 1) begin
				g4[kb] = !(gn2[2*kb+1] & (pn2[2*kb+1] | gn2[2*kb]));
				p4[kb] = !(pn2[2*kb+1] | pn2[2*kb]);
			end
			c4[0] = 1'b0;
			c4[1] = g4[0];
			gn8_0 = !(g4[1] | (p4[1] & g4[0]));
			pn8_0 = !(p4[1] & p4[0]);
			c4[2] = !gn8_0;
			c4[3] = g4[2] | (p4[2] & g4[1]) | (p4[2] & p4[1] & g4[0]);
			g8_1  = g4[3] | (p4[3] & g4[2]);
			p8_1  = p4[3] & p4[2];
			for (m = 0; m < 4; m = m + 1) begin
				g4b = gb[4*m +: 4];
				p4b = pb[4*m +: 4];
				x4b = px[4*m +: 4];
				c0_1 = g4b[0];
				c0_2 = g4b[1] | (p4b[1] & g4b[0]);
				c0_3 = g4b[2] | (p4b[2] & c0_2);
				s0 = x4b ^ {c0_3, c0_2, c0_1, 1'b0};
				c1_1 = p4b[0];
				c1_2 = g4b[1] | (p4b[1] & p4b[0]);
				c1_3 = g4b[2] | (p4b[2] & c1_2);
				s1 = x4b ^ {c1_3, c1_2, c1_1, 1'b1};
				scan_sub17[4*m +: 4] = c4[m] ? s1 : s0;
			end
			scan_sub17[16] = a[16] ^ (!( !(g8_1 | (p8_1 & !gn8_0)) ) );
		end
	endfunction
	assign dx0_comb = scan_sub17({1'b0, qx}, bx0);
	assign dy0_comb = scan_sub17({1'b0, qy}, by0);
	assign dx1_comb = scan_sub17(qx1,        bx0);
	assign dy1_comb = scan_sub17(qy1,        by0);
	assign dxy_carry_unused = 4'd0;

	(* extract_reset = "no" *) reg [16:0] r_dx0, r_dy0, r_dx1, r_dy1;

	function [5:0] lzc17;
		input [16:0] v;
		reg [2:0] gnz;
		reg [4:0] lz2, lz1, lz0;
		begin
			gnz[2] = |v[16:12];
			gnz[1] = |v[11:6];
			gnz[0] = |v[5:0];
			casez (v[16:12])
			5'b1????: lz2 = 5'd0;
			5'b01???: lz2 = 5'd1;
			5'b001??: lz2 = 5'd2;
			5'b0001?: lz2 = 5'd3;
			default:  lz2 = 5'd4;
			endcase
			casez (v[11:6])
			6'b1?????: lz1 = 5'd5;
			6'b01????: lz1 = 5'd6;
			6'b001???: lz1 = 5'd7;
			6'b0001??: lz1 = 5'd8;
			6'b00001?: lz1 = 5'd9;
			default:   lz1 = 5'd10;
			endcase
			casez (v[5:0])
			6'b1?????: lz0 = 5'd11;
			6'b01????: lz0 = 5'd12;
			6'b001???: lz0 = 5'd13;
			6'b0001??: lz0 = 5'd14;
			6'b00001?: lz0 = 5'd15;
			default:   lz0 = 5'd16;
			endcase
			lzc17 = {!(|gnz), gnz[2] ? lz2 : gnz[1] ? lz1 : lz0};
		end
	endfunction

	(* keep = "true", dont_touch = "true" *)
	reg [4:0] r_z_lz0_a, r_z_lz0_b, r_z_lz0_exp;
	(* keep = "true", dont_touch = "true" *)
	reg [4:0] r_z_lz1, r_z_lz2, r_z_lz3;
	(* keep = "true", dont_touch = "true" *)
	reg [4:0] r_z_lz1_b, r_z_lz2_b, r_z_lz3_b;
	(* keep = "true", dont_touch = "true" *)
	reg [4:0] r_z_lz1_exp, r_z_lz2_exp, r_z_lz3_exp;
	reg       r_z_is0_0, r_z_is0_0_b_unused, r_z_is0_0_e_unused, r_z_is0_1, r_z_is0_2, r_z_is0_3;
	(* keep = "true", dont_touch = "true" *) reg r_z_is0_0_hi, r_z_is0_1_hi, r_z_is0_2_hi, r_z_is0_3_hi;
	wire [5:0] lzc_dx0 = lzc17(r_dx0);
	wire [5:0] lzc_dy0 = lzc17(r_dy0);
	wire [5:0] lzc_dx1 = lzc17(r_dx1);
	wire [5:0] lzc_dy1 = lzc17(r_dy1);

	/* 2-stage coarse+fine LUT left shift by 5 bits (<= 5 cmos3 vs 11) */
	function [16:0] lsh17_lut;
		input [16:0] a;
		input [4:0] amt;
		reg [16:0] s_c;
		integer si;
		begin
			for (si = 0; si < 17; si = si + 1) begin
				case (amt[4:2])
				3'd0:    s_c[si] = a[si];
				3'd1:    s_c[si] = (si >= 4)  ? a[si - 4]  : 1'b0;
				3'd2:    s_c[si] = (si >= 8)  ? a[si - 8]  : 1'b0;
				3'd3:    s_c[si] = (si >= 12) ? a[si - 12] : 1'b0;
				3'd4:    s_c[si] = (si >= 16) ? a[si - 16] : 1'b0;
				default: s_c[si] = 1'b0;
				endcase
			end
			for (si = 0; si < 17; si = si + 1) begin
				case (amt[1:0])
				2'd0: lsh17_lut[si] = s_c[si];
				2'd1: lsh17_lut[si] = (si >= 1) ? s_c[si - 1] : 1'b0;
				2'd2: lsh17_lut[si] = (si >= 2) ? s_c[si - 2] : 1'b0;
				2'd3: lsh17_lut[si] = (si >= 3) ? s_c[si - 3] : 1'b0;
				endcase
			end
		end
	endfunction
	wire [16:0] sh_dx0_lo = lsh17_lut(r_dx0, r_z_lz0_a);
	wire sh_dx0_parts_unused = 1'b0;
	wire [16:0] sh_dx0_hi = lsh17_lut(r_dx0, r_z_lz0_b);
	wire [16:0] sh_dy0_lo = lsh17_lut(r_dy0, r_z_lz1);
	wire [16:0] sh_dy0_hi = lsh17_lut(r_dy0, r_z_lz1_b);
	wire [16:0] sh_dx1_lo = lsh17_lut(r_dx1, r_z_lz2);
	wire [16:0] sh_dx1_hi = lsh17_lut(r_dx1, r_z_lz2_b);
	wire [16:0] sh_dy1_lo = lsh17_lut(r_dy1, r_z_lz3);
	wire [16:0] sh_dy1_hi = lsh17_lut(r_dy1, r_z_lz3_b);
	wire [15:0] sh_dx0 = {sh_dx0_hi[15:8], sh_dx0_lo[7:0]};
	wire [15:0] sh_dy0 = {sh_dy0_hi[15:8], sh_dy0_lo[7:0]};
	wire [15:0] sh_dx1 = {sh_dx1_hi[15:8], sh_dx1_lo[7:0]};
	wire [15:0] sh_dy1 = {sh_dy1_hi[15:8], sh_dy1_lo[7:0]};
	wire unused_sh_z16 = &{1'b0, sh_dx0_parts_unused, sh_dx0_lo[16:8], sh_dx0_hi[16], sh_dx0_hi[7:0],
		sh_dy0_lo[16:8], sh_dy0_hi[16], sh_dy0_hi[7:0],
		sh_dx1_lo[16:8], sh_dx1_hi[16], sh_dx1_hi[7:0],
		sh_dy1_lo[16:8], sh_dy1_hi[16], sh_dy1_hi[7:0]};

	/* Pure-LUT 8'd143 - lz (lz in 0..17 -> 8'h8F - lz, <= 2 cmos3) */
	wire [7:0] exp_dx0 = r_z_lz0_exp[4] ? (r_z_lz0_exp[0] ? 8'h7E : 8'h7F) : {4'h8, ~r_z_lz0_exp[3:0]};
	wire [7:0] exp_dy0 = r_z_lz1_exp[4] ? (r_z_lz1_exp[0] ? 8'h7E : 8'h7F) : {4'h8, ~r_z_lz1_exp[3:0]};
	wire [7:0] exp_dx1 = r_z_lz2_exp[4] ? (r_z_lz2_exp[0] ? 8'h7E : 8'h7F) : {4'h8, ~r_z_lz2_exp[3:0]};
	wire [7:0] exp_dy1 = r_z_lz3_exp[4] ? (r_z_lz3_exp[0] ? 8'h7E : 8'h7F) : {4'h8, ~r_z_lz3_exp[3:0]};
	wire [3:0] exp_z_bo_u = 4'd0;

	wire [31:0] f_dx0_comb = {1'b0, (r_z_is0_0_hi ? 8'd0 : exp_dx0), (r_z_is0_0 ? 16'd0 : sh_dx0[15:0]), 7'd0};
	wire [31:0] f_dy0_comb = {1'b0, (r_z_is0_1_hi ? 8'd0 : exp_dy0), (r_z_is0_1 ? 16'd0 : sh_dy0[15:0]), 7'd0};
	wire [31:0] f_dx1_comb = {1'b0, (r_z_is0_2_hi ? 8'd0 : exp_dx1), (r_z_is0_2 ? 16'd0 : sh_dx1[15:0]), 7'd0};
	wire [31:0] f_dy1_comb = {1'b0, (r_z_is0_3_hi ? 8'd0 : exp_dy1), (r_z_is0_3 ? 16'd0 : sh_dy1[15:0]), 7'd0};

	(* extract_reset = "no" *) reg [31:0] r_fdx0, r_fdy0, r_fdx1, r_fdy1;

	wire [1:0] r_zl_next;
	wire r_zl_co_unused;
	am_add #(.W(2)) u_zl_inc (.a(r_zl), .b(2'd0), .ci(1'b1), .s(r_zl_next), .co(r_zl_co_unused));

	(* dont_touch = "true" *) reg r_is_bz_a, r_is_bz_b;
	reg r_fm_v;
	wire fm_v = r_fm_v;
`define SET_BZA(val) begin r_is_bz_a <= (val); end
`define SET_BZB(val) begin r_is_bz_b <= (val); end
`define SET_ZL(val)  begin r_zl <= (val); end

	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [31:0] r_fm_a_q0, r_fm_a_q1, r_fm_a_q2, r_fm_a_q3, r_fm_a_q4, r_fm_a_q5;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [31:0] r_fm_b_q0, r_fm_b_q1, r_fm_b_q2, r_fm_b_q3, r_fm_b_q4, r_fm_b_q5;

	reg r_fa_v;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] r_fa_a0_lo, r_fa_a0_hi, r_fa_a1_lo, r_fa_a1_hi;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] r_fa_a2_lo, r_fa_a2_hi, r_fa_a3_lo, r_fa_a3_hi;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] r_fa_a4_lo, r_fa_a4_hi, r_fa_a5_lo, r_fa_a5_hi;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] r_fa_a6_lo, r_fa_a6_hi, r_fa_a7_lo, r_fa_a7_hi;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] r_fa_a8_lo, r_fa_a8_hi, r_fa_a9_lo, r_fa_a9_hi;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] r_fa_a10_lo, r_fa_a10_hi, r_fa_a11_lo, r_fa_a11_hi;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] r_fa_b0_lo, r_fa_b0_hi, r_fa_b1_lo, r_fa_b1_hi;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] r_fa_b2_lo, r_fa_b2_hi, r_fa_b3_lo, r_fa_b3_hi;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] r_fa_b4_lo, r_fa_b4_hi, r_fa_b5_lo, r_fa_b5_hi;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] r_fa_b6_lo, r_fa_b6_hi, r_fa_b7_lo, r_fa_b7_hi;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] r_fa_b8_lo, r_fa_b8_hi, r_fa_b9_lo, r_fa_b9_hi;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [15:0] r_fa_b10_lo, r_fa_b10_hi, r_fa_b11_lo, r_fa_b11_hi;
	(* keep = "true", dont_touch = "true" *) reg [7:0] r_fa_sub_zero;
	wire [31:0] r_fa_a0  = {r_fa_a0_hi,  r_fa_a0_lo};
	wire [31:0] r_fa_a1  = {r_fa_a1_hi,  r_fa_a1_lo};
	wire [31:0] r_fa_a2  = {r_fa_a2_hi,  r_fa_a2_lo};
	wire [31:0] r_fa_a3  = {r_fa_a3_hi,  r_fa_a3_lo};
	wire [31:0] r_fa_a4  = {r_fa_a4_hi,  r_fa_a4_lo};
	wire [31:0] r_fa_a5  = {r_fa_a5_hi,  r_fa_a5_lo};
	wire [31:0] r_fa_a6  = {r_fa_a6_hi,  r_fa_a6_lo};
	wire [31:0] r_fa_a7  = {r_fa_a7_hi,  r_fa_a7_lo};
	wire [31:0] r_fa_a8  = {r_fa_a8_hi,  r_fa_a8_lo};
	wire [31:0] r_fa_a9  = {r_fa_a9_hi,  r_fa_a9_lo};
	wire [31:0] r_fa_a10 = {r_fa_a10_hi, r_fa_a10_lo};
	wire [31:0] r_fa_a11 = {r_fa_a11_hi, r_fa_a11_lo};
	wire [31:0] r_fa_b0  = {r_fa_b0_hi,  r_fa_b0_lo};
	wire [31:0] r_fa_b1  = {r_fa_b1_hi,  r_fa_b1_lo};
	wire [31:0] r_fa_b2  = {r_fa_b2_hi,  r_fa_b2_lo};
	wire [31:0] r_fa_b3  = {r_fa_b3_hi,  r_fa_b3_lo};
	wire [31:0] r_fa_b4  = {r_fa_b4_hi,  r_fa_b4_lo};
	wire [31:0] r_fa_b5  = {r_fa_b5_hi,  r_fa_b5_lo};
	wire [31:0] r_fa_b6  = {r_fa_b6_hi,  r_fa_b6_lo};
	wire [31:0] r_fa_b7  = {r_fa_b7_hi,  r_fa_b7_lo};
	wire [31:0] r_fa_b8  = {r_fa_b8_hi,  r_fa_b8_lo};
	wire [31:0] r_fa_b9  = {r_fa_b9_hi,  r_fa_b9_lo};
	wire [31:0] r_fa_b10 = {r_fa_b10_hi, r_fa_b10_lo};
	wire [31:0] r_fa_b11 = {r_fa_b11_hi, r_fa_b11_lo};
	wire [31:0] fa_r_b;
	wire fm_o, fa_o;

	atg_rx_fmul_asic #(.LAT(4)) fmul (
		.clk(clk), .rst_n(sc_rst_n_l2[5]), .i_valid(fm_v),
		.i_a0(r_fm_a_q0), .i_a1(r_fm_a_q1), .i_a2(r_fm_a_q2), .i_a3(r_fm_a_q3), .i_a4(r_fm_a_q4), .i_a5(r_fm_a_q5),
		.i_b0(r_fm_b_q0), .i_b1(r_fm_b_q1), .i_b2(r_fm_b_q2), .i_b3(r_fm_b_q3), .i_b4(r_fm_b_q4), .i_b5(r_fm_b_q5),
		.o_valid(fm_o), .o_r(fm_r)
	);
	atg_rx_fadd_asic_dual #(.LAT(4)) fadd (
		.clk(clk), .rst_n(sc_rst_n_l2[6]), .i_valid(r_fa_v),
		.i_a0(r_fa_a0), .i_a1(r_fa_a1), .i_a2(r_fa_a2), .i_a3(r_fa_a3),
		.i_a4(r_fa_a4), .i_a5(r_fa_a5), .i_a6(r_fa_a6), .i_a7(r_fa_a7),
		.i_a8(r_fa_a8), .i_a9(r_fa_a9), .i_a10(r_fa_a10), .i_a11(r_fa_a11),
		.i_b0(r_fa_b0), .i_b1(r_fa_b1), .i_b2(r_fa_b2), .i_b3(r_fa_b3),
		.i_b4(r_fa_b4), .i_b5(r_fa_b5), .i_b6(r_fa_b6), .i_b7(r_fa_b7),
		.i_b8(r_fa_b8), .i_b9(r_fa_b9), .i_b10(r_fa_b10), .i_b11(r_fa_b11),
		.i_sub_v(r_fa_sub_zero), .o_valid(fa_o), .o_r(fa_r), .o_r_b(fa_r_b)
	);
	wire is_nan_neg_lo = fa_r[31]   || (fa_r[30:23]   == 8'hFF && fa_r[22:0]   != 23'd0);
	wire is_sat_lo     = fa_r > 32'h3F800000;
	wire is_nan_neg_hi = fa_r_b[31] || (fa_r_b[30:23] == 8'hFF && fa_r_b[22:0] != 23'd0);
	wire is_sat_hi     = fa_r_b > 32'h3F800000;
	wire [15:0] zcl_lo = is_nan_neg_lo ? 16'd0 : (is_sat_lo ? 16'h0000 : fa_r[15:0]);
	wire [15:0] zcl_hi = is_nan_neg_hi ? 16'd0 : (is_sat_hi ? 16'h3F80 : fa_r_b[31:16]);
	wire [31:0] zcl = {zcl_hi, zcl_lo};

	wire [1:0] fi1;
	wire [4:0] zc1;
	wire [1:0] ct_carry_unused;
	am_add #(.W(2)) u_fi1 (.a(fi), .b(2'd0), .ci(1'b1), .s(fi1), .co(ct_carry_unused[0]));
	am_add #(.W(5)) u_zc1 (.a(zc), .b(5'd0), .ci(1'b1), .s(zc1), .co(ct_carry_unused[1]));

	/* The quad that waits for its successor */
	reg pend;
	reg [31:0] p_xy;
	reg [3:0] p_mask;
	reg [127:0] p_z;
	reg [15:0] seq;


	assign sp_ready = (st == S_IDLE) && !r_sa_out[0];
	assign sq_req = (st == S_SEQ && !wm_r[8]) && !r_sa_out[1];
	assign fq_valid = (st == S_FQ) && !r_sa_out[2];
	assign fq_xy = {qy, qx};
	assign fq_scov = fend_r[8] ? 16'd0 :
		{ms4_fq_s_hi ? scov_reg[15:8] : {3'd0, cov_reg[3] & ~kill[0], 3'd0, cov_reg[2] & ~kill[0]},
		 ms4_fq_s_lo ? scov_reg[7:0]  : {3'd0, cov_reg[1] & ~kill[0], 3'd0, cov_reg[0] & ~kill[0]}};
	assign fq_ccov = fend_r[9] ? 4'd0 : ms4_fq_c ? ccov_reg : cov_reg;
	assign fq_end = fend_r[20];
	assign busy = (st != S_IDLE);

	/* Dedicated scov_reg and cov_reg processes to isolate fanout and logic depth */
	always @(posedge clk or negedge sc_rst_n_l2[7]) begin
		if (!sc_rst_n_l2[7]) begin
			scov_reg[7:0]  <= 8'd0;
			scov_reg[15:8] <= 8'd0;
			ccov_reg       <= 4'd0;
			cov_reg        <= 4'd0;
		end else begin
			if (st_eval_sl[6] == S_EVAL) scov_reg[7:0]  <= cur_scov[7:0];
			if (st_eval_sl[7] == S_EVAL) scov_reg[15:8] <= cur_scov[15:8];
			if (st_eval_sl[8] == S_EVAL) begin
				ccov_reg <= cur_ccov;
				cov_reg  <= cur_cov;
			end
		end
	end

	always @(posedge clk) begin
		case (st_fsm_m1)
		S_IDLE: if (sp_val_qx_lo) qx[3:0] <= {sp_tri[291:289], 1'b0};
		S_SEQ: if (COARSE_SCAN == 0) qx[3:0] <= {bx0[3:1], 1'b0};
		S_TILE_WAIT: if (ctv_qx_lo) qx[3:0] <= coarse_tile_x[3:0];
		S_STEP: if (r_tre_r[48] && r_tce_r[48]) begin
			if (!cur_last_r[48] && ctv_qx_lo) qx[3:0] <= coarse_tile_x[3:0];
		end else begin
			qx[3:0] <= r_tre_r[48] ? cur_tx[3:0] : qx2[3:0];
		end
		default: ;
		endcase
	end

	always @(posedge clk) begin
		case (st_ctl[30])
		S_IDLE: if (sp_val_qx_lo) qx[7:4] <= sp_tri[295:292];
		S_SEQ: if (COARSE_SCAN == 0) qx[7:4] <= bx0[7:4];
		S_TILE_WAIT: if (ctv_qx_lo) qx[7:4] <= coarse_tile_x[7:4];
		S_STEP: if (r_tre_r[96] && r_tce_r[96]) begin
			if (!cur_last_r[80] && ctv_qx_lo) qx[7:4] <= coarse_tile_x[7:4];
		end else begin
			qx[7:4] <= r_tre_r[96] ? cur_tx[7:4] : qx2[7:4];
		end
		default: ;
		endcase
	end

	always @(posedge clk) begin
		case (st_fsm_m3)
		S_IDLE: if (sp_val_qx_hi) qx[11:8] <= sp_tri[299:296];
		S_SEQ: if (COARSE_SCAN == 0) qx[11:8] <= bx0[11:8];
		S_TILE_WAIT: if (ctv_qx_hi) qx[11:8] <= coarse_tile_x[11:8];
		S_STEP: if (r_tre_r[49] && r_tce_r[49]) begin
			if (!cur_last_r[49] && ctv_qx_hi) qx[11:8] <= coarse_tile_x[11:8];
		end else begin
			qx[11:8] <= r_tre_r[49] ? cur_tx[11:8] : qx2[11:8];
		end
		default: ;
		endcase
	end

	always @(posedge clk) begin
		case (st_ctl[31])
		S_IDLE: if (sp_val_qx_hi) qx[15:12] <= sp_tri[303:300];
		S_SEQ: if (COARSE_SCAN == 0) qx[15:12] <= bx0[15:12];
		S_TILE_WAIT: if (ctv_qx_hi) qx[15:12] <= coarse_tile_x[15:12];
		S_STEP: if (r_tre_r[97] && r_tce_r[97]) begin
			if (!cur_last_r[81] && ctv_qx_hi) qx[15:12] <= coarse_tile_x[15:12];
		end else begin
			qx[15:12] <= r_tre_r[97] ? cur_tx[15:12] : qx2[15:12];
		end
		default: ;
		endcase
	end

	always @(posedge clk) begin
		case (st_fsm_m2)
		S_IDLE: if (sp_val_qy_lo) qy[3:0] <= {sp_tri[307:305], 1'b0};
		S_SEQ: if (COARSE_SCAN == 0) qy[3:0] <= {by0[3:1], 1'b0};
		S_TILE_WAIT: if (ctv_qy_lo) qy[3:0] <= coarse_tile_y[3:0];
		S_STEP: if (r_tre_r[50] && r_tce_r[50]) begin
			if (!cur_last_r[50] && ctv_qy_lo) qy[3:0] <= coarse_tile_y[3:0];
		end else if (r_tre_r[50]) begin
			qy[3:0] <= qy2[3:0];
		end
		default: ;
		endcase
	end

	always @(posedge clk) begin
		case (st_ctl[32])
		S_IDLE: if (sp_val_qy_lo) qy[7:4] <= sp_tri[311:308];
		S_SEQ: if (COARSE_SCAN == 0) qy[7:4] <= by0[7:4];
		S_TILE_WAIT: if (ctv_qy_lo) qy[7:4] <= coarse_tile_y[7:4];
		S_STEP: if (r_tre_r[98] && r_tce_r[98]) begin
			if (!cur_last_r[82] && ctv_qy_lo) qy[7:4] <= coarse_tile_y[7:4];
		end else if (r_tre_r[98]) begin
			qy[7:4] <= qy2[7:4];
		end
		default: ;
		endcase
	end

	always @(posedge clk) begin
		case (st_ctl[15])
		S_IDLE: if (sp_val_qy_hi) qy[11:8] <= sp_tri[315:312];
		S_SEQ: if (COARSE_SCAN == 0) qy[11:8] <= by0[11:8];
		S_TILE_WAIT: if (ctv_qy_hi) qy[11:8] <= coarse_tile_y[11:8];
		S_STEP: if (r_tre_r[62] && r_tce_r[62]) begin
			if (!cur_last_r[62] && ctv_qy_hi) qy[11:8] <= coarse_tile_y[11:8];
		end else if (r_tre_r[62]) begin
			qy[11:8] <= qy2[11:8];
		end
		default: ;
		endcase
	end

	always @(posedge clk) begin
		case (st_ctl[33])
		S_IDLE: if (sp_val_qy_hi) qy[15:12] <= sp_tri[319:316];
		S_SEQ: if (COARSE_SCAN == 0) qy[15:12] <= by0[15:12];
		S_TILE_WAIT: if (ctv_qy_hi) qy[15:12] <= coarse_tile_y[15:12];
		S_STEP: if (r_tre_r[99] && r_tce_r[99]) begin
			if (!cur_last_r[83] && ctv_qy_hi) qy[15:12] <= coarse_tile_y[15:12];
		end else if (r_tre_r[99]) begin
			qy[15:12] <= qy2[15:12];
		end
		default: ;
		endcase
	end

	always @(posedge clk) begin
		if ((st_ctl[1] == S_IDLE) && sp_valid_v[3]) ent[11:0]  <= sp_tri[747:736];
		if ((st_ctl[2] == S_IDLE) && sp_valid_v[4]) ent[23:12] <= sp_tri[759:748];
	end


	wire dx_stall_emit_a = !(dx_valid_r[0] && dx_ready_v[0]);
	wire dx_stall_emit_b = !(dx_valid_r[1] && dx_ready_v[1]);
	wire dx_stall_emit_c = !(dx_valid_r[2] && dx_ready_v[2]);
	wire dx_stall_ctl_0  = !(dx_valid_r[3] && dx_ready_v[3]);
	wire dx_stall_ctl_1  = !(dx_valid_r[4] && dx_ready_v[4]);
	wire dx_stall_ctl_2  = !(dx_valid_r[5] && dx_ready_v[5]);
	wire dx_stall_ctl_3  = !(dx_valid_r[6] && dx_ready_v[6]);
	wire dx_stall_ctl_4  = !(dx_valid_r[7] && dx_ready_v[7]);
	wire dx_stall_ctl_5  = !(dx_valid_r[8] && dx_ready_v[8]);
	wire dx_stall_ctl_6  = !(dx_valid_r[9] && dx_ready_v[9]);
	wire we_dx_seq_lo  = ((st_emit_s[8] == S_EMIT) && pend_r[16] && dx_stall_emit_c) ||
		((st_emit_s[8] == S_LAST) && dx_stall_emit_c);
	wire we_dx_seq_hi  = ((st_emit_s[9] == S_EMIT) && pend_r[17] && dx_stall_emit_c) ||
		((st_emit_s[9] == S_LAST) && dx_stall_emit_c);
	always @(posedge clk or negedge sc_rst_n_l2[8]) begin
		if (!sc_rst_n_l2[8]) begin
			dx_seq <= 16'd0;
		end else begin
			if (we_dx_seq_lo) dx_seq[7:0] <= seq[7:0];
			if (we_dx_seq_hi) dx_seq[15:8] <= seq[15:8];
		end
	end

	genvar gdx;
	generate
		for (gdx = 0; gdx < 8; gdx = gdx + 1) begin : g_dx_depth_asic
			wire dx_st_d = (gdx < 4) ? dx_stall_emit_a : dx_stall_emit_b;
			wire we_pz_s  = (st_emit_s[gdx] == S_EMIT) && (!pend_r[gdx] || !dx_st_d);
			wire we_dxd_s = dx_st_d && (((st_emit_s[gdx] == S_EMIT) && pend_r[gdx]) || (st_emit_s[gdx] == S_LAST));
			wire sel_lst  = (st_emit_s[gdx] == S_LAST) && !pend_r[gdx];
			always @(posedge clk) begin
				if (we_pz_s)  p_z[gdx * 16 +: 16]      <= zv[gdx * 16 +: 16];
				if (we_dxd_s) dx_depth[gdx * 16 +: 16] <= sel_lst ? 16'd0 : p_z[gdx * 16 +: 16];
			end
		end
		for (gdx = 0; gdx < 4; gdx = gdx + 1) begin : g_dx_xy_asic
			wire we_pxy_s = (st_emit_s[8 + gdx] == S_EMIT) && (!pend_r[8 + gdx] || !dx_stall_emit_c);
			wire we_dxy_s = dx_stall_emit_c && (((st_emit_s[8 + gdx] == S_EMIT) && pend_r[8 + gdx]) || (st_emit_s[8 + gdx] == S_LAST));
			wire sel_lxy  = (st_emit_s[8 + gdx] == S_LAST) && !pend_r[8 + gdx];
			wire [7:0] src_qxy = (gdx == 0) ? qx[7:0] : (gdx == 1) ? qx[15:8] : (gdx == 2) ? qy[7:0] : qy[15:8];
			wire [7:0] src_bxy = (gdx == 0) ? {bx0[7:1], 1'b0} : (gdx == 1) ? bx0[15:8] : (gdx == 2) ? {by0[7:1], 1'b0} : by0[15:8];
			always @(posedge clk) begin
				if (we_pxy_s) p_xy[gdx * 8 +: 8]  <= src_qxy;
				if (we_dxy_s) dx_xy[gdx * 8 +: 8] <= sel_lxy ? src_bxy : p_xy[gdx * 8 +: 8];
			end
		end
	endgenerate

	always @(posedge clk or negedge sc_rst_n_l2[9]) begin
		if (!sc_rst_n_l2[9]) begin
			dx_valid <= 1'b0;
			pend     <= 1'b0;
		end else case (st_fsm_m4)
		S_IDLE: if (sp_valid_v[5]) pend <= 1'b0;
		S_EMIT: begin
			if (pend && dx_stall_ctl_0) begin
				dx_valid <= 1'b1;
			end else begin
				dx_valid <= 1'b0;
				pend     <= 1'b1;
			end
		end
		S_LAST: begin
			if (!dx_stall_ctl_0) dx_valid <= 1'b0;
			else                 dx_valid <= 1'b1;
		end
		default: ;
		endcase
	end

	always @(posedge clk or negedge sc_rst_n_l2[10]) begin
		if (!sc_rst_n_l2[10]) begin
			dx_valid_r <= 10'd0;
		end else case (st_ctl[24])
		S_EMIT: begin
			if (pend_r[17] && dx_stall_ctl_1) dx_valid_r <= 10'h3FF;
			else                              dx_valid_r <= 10'd0;
		end
		S_LAST: begin
			if (!dx_stall_ctl_1) dx_valid_r <= 10'd0;
			else                 dx_valid_r <= 10'h3FF;
		end
		default: ;
		endcase
	end

	always @(posedge clk or negedge sc_rst_n_l2[11]) begin
		if (!sc_rst_n_l2[11]) begin
			pend_r[19:10] <= 10'd0;
		end else case (st_ctl[25])
		S_IDLE: if (sp_valid_v[5]) pend_r[19:10] <= 10'd0;
		S_EMIT: if (!(pend_r[16] && dx_stall_ctl_2)) pend_r[19:10] <= 10'h3FF;
		default: ;
		endcase
	end

	always @(posedge clk or negedge sc_rst_n_l2[12]) begin
		if (!sc_rst_n_l2[12]) begin
			dx_mask <= 4'd0;
			dx_last <= 1'b0;
			p_mask  <= 4'd0;
		end else case (st_ctl[14])
		S_EMIT: begin
			if (pend_r[19] && dx_stall_ctl_1) begin
				dx_mask <= p_mask;
				dx_last <= 1'b0;
			end else begin
				p_mask  <= zmask;
			end
		end
		S_LAST: begin
			if (dx_stall_ctl_1) begin
				dx_mask <= pend_r[19] ? p_mask : 4'd0;
				dx_last <= 1'b1;
			end
		end
		default: ;
		endcase
	end

	always @(posedge clk or negedge sc_rst_n_l2[13]) begin
		if (!sc_rst_n_l2[13]) begin
			pend_r[9:0] <= 10'd0;
		end else case (st_ctl[1])
		S_IDLE: if (sp_valid_v[6]) pend_r[9:0] <= 10'd0;
		S_EMIT: if (!(pend_r[18] && dx_stall_ctl_2)) pend_r[9:0] <= 10'h3FF;
		default: ;
		endcase
	end

	always @(posedge clk or negedge sc_rst_n_l2[14]) begin
		if (!sc_rst_n_l2[14]) begin
			zc <= 5'd0;
			zc_oh <= 25'd1;
			r_zl <= 2'd0;
			r_is_bz_a <= 1'b0; r_is_bz_b <= 1'b0;
			r_fm_v <= 1'b0;
		end else case (st_fsm_m5)
		S_IDLE: begin
			r_fm_v <= 1'b0;
			r_is_bz_a <= 1'b0; r_is_bz_b <= 1'b0;
		end
		S_EVAL: begin
			zc <= 5'd0;
			zc_oh <= 25'd1;
		end
		S_Z: begin
			zc <= zc1;
			zc_oh <= {zc_oh[23:0], 1'b0};
			if (zc_oh_arr[8][2]) begin
				r_zl <= 2'd0; r_is_bz_a <= 1'b0; r_is_bz_b <= 1'b0;
				r_fm_v <= 1'b1;
			end else if (|zc_oh_arr[8][9:3]) begin
				r_zl <= r_zl_next;
			end
			if (zc_oh_arr[9][6]) begin
				r_is_bz_a <= 1'b1; r_is_bz_b <= 1'b1;
			end
			if (zc_oh_arr[8][10]) r_fm_v <= 1'b0;
		end
		default: ;
		endcase
	end

	genvar gzc;
	generate
		for (gzc = 0; gzc < 42; gzc = gzc + 1) begin : g_zcoh_asic
			always @(posedge clk or negedge sc_rst_n_l2[15]) begin
				if (!sc_rst_n_l2[15])                        zc_oh_arr[gzc][11:0] <= 12'd1;
				else if (st_z_lo[gzc] == S_EVAL)      zc_oh_arr[gzc][11:0] <= 12'd1;
				else if (st_z_lo[gzc] == S_Z)         zc_oh_arr[gzc][11:0] <= {zc_oh_arr[gzc][10:0], 1'b0};
			end
			always @(posedge clk or negedge sc_rst_n_l2[16]) begin
				if (!sc_rst_n_l2[16])                        zc_oh_arr[gzc][24:12] <= 13'd0;
				else if (st_z_hi[gzc] == S_EVAL)      zc_oh_arr[gzc][24:12] <= 13'd0;
				else if (st_z_hi[gzc] == S_Z)         zc_oh_arr[gzc][24:12] <= zc_oh_arr[gzc][23:11];
			end
		end
	endgenerate

	always @(posedge clk or negedge sc_rst_n_l2[17]) begin
		if (!sc_rst_n_l2[17]) begin
			r_fa_v <= 1'b0;
		end else if (st_z_s[28] == S_Z) begin
			if (|zc_oh_arr[28][14:11] || |zc_oh_arr[28][19:16]) r_fa_v <= 1'b1;
			if (zc_oh_arr[28][15] || zc_oh_arr[28][20])         r_fa_v <= 1'b0;
		end
	end

	wire [7:0] fma_lo0_w = (|zc_oh_arr[24][5:2]) ? az[7:0]   : bz[7:0];
	wire [7:0] fma_lo1_w = (|zc_oh_arr[25][5:2]) ? az[15:8]  : bz[15:8];
	wire [7:0] fma_hi0_w = (|zc_oh_arr[26][5:2]) ? az[23:16] : bz[23:16];
	wire [7:0] fma_hi1_w = (|zc_oh_arr[27][5:2]) ? az[31:24] : bz[31:24];
	wire [7:0] fmb_lo0_w = zc_oh_arr[28][2] ? f_dx0_comb[7:0] :
		(zc_oh_arr[28][3] || zc_oh_arr[28][5]) ? r_fdx1[7:0] :
		zc_oh_arr[28][4] ? r_fdx0[7:0] :
		(zc_oh_arr[28][6] || zc_oh_arr[28][7]) ? r_fdy0[7:0] : r_fdy1[7:0];
	wire [7:0] fmb_lo1_w = zc_oh_arr[29][2] ? f_dx0_comb[15:8] :
		(zc_oh_arr[29][3] || zc_oh_arr[29][5]) ? r_fdx1[15:8] :
		zc_oh_arr[29][4] ? r_fdx0[15:8] :
		(zc_oh_arr[29][6] || zc_oh_arr[29][7]) ? r_fdy0[15:8] : r_fdy1[15:8];
	wire [7:0] fmb_hi0_w = zc_oh_arr[30][2] ? f_dx0_comb[23:16] :
		(zc_oh_arr[30][3] || zc_oh_arr[30][5]) ? r_fdx1[23:16] :
		zc_oh_arr[30][4] ? r_fdx0[23:16] :
		(zc_oh_arr[30][6] || zc_oh_arr[30][7]) ? r_fdy0[23:16] : r_fdy1[23:16];
	wire [7:0] fmb_hi1_w = zc_oh_arr[31][2] ? f_dx0_comb[31:24] :
		(zc_oh_arr[31][3] || zc_oh_arr[31][5]) ? r_fdx1[31:24] :
		zc_oh_arr[31][4] ? r_fdx0[31:24] :
		(zc_oh_arr[31][6] || zc_oh_arr[31][7]) ? r_fdy0[31:24] : r_fdy1[31:24];
	wire [15:0] fma_lo_w_asic = {fma_lo1_w, fma_lo0_w};
	wire [15:0] fma_hi_w_asic = {fma_hi1_w, fma_hi0_w};
	wire [15:0] fmb_lo_w_asic = {fmb_lo1_w, fmb_lo0_w};
	wire [15:0] fmb_hi_w_asic = {fmb_hi1_w, fmb_hi0_w};

	always @(posedge clk) begin
		if ((st_z_s[10] == S_Z) && (|zc_oh_arr[0][9:2]))  r_fm_a_q0[15:0]  <= fma_lo_w_asic;
		if ((st_z_s[11] == S_Z) && (|zc_oh_arr[1][9:2]))  r_fm_a_q1[15:0]  <= fma_lo_w_asic;
		if ((st_z_s[12] == S_Z) && (|zc_oh_arr[2][9:2]))  r_fm_a_q2[15:0]  <= fma_lo_w_asic;
		if ((st_z_s[13] == S_Z) && (|zc_oh_arr[3][9:2]))  r_fm_a_q3[15:0]  <= fma_lo_w_asic;
		if ((st_z_s[14] == S_Z) && (|zc_oh_arr[4][9:2]))  r_fm_a_q4[15:0]  <= fma_lo_w_asic;
		if ((st_z_s[15] == S_Z) && (|zc_oh_arr[5][9:2]))  r_fm_a_q5[15:0]  <= fma_lo_w_asic;
		if ((st_z_s[16] == S_Z) && (|zc_oh_arr[6][9:2]))  r_fm_a_q0[31:16] <= fma_hi_w_asic;
		if ((st_z_s[17] == S_Z) && (|zc_oh_arr[7][9:2]))  r_fm_a_q1[31:16] <= fma_hi_w_asic;
		if ((st_z_s[18] == S_Z) && (|zc_oh_arr[8][9:2]))  r_fm_a_q2[31:16] <= fma_hi_w_asic;
		if ((st_z_s[19] == S_Z) && (|zc_oh_arr[9][9:2]))  r_fm_a_q3[31:16] <= fma_hi_w_asic;
		if ((st_z_s[20] == S_Z) && (|zc_oh_arr[10][9:2])) r_fm_a_q4[31:16] <= fma_hi_w_asic;
		if ((st_z_s[21] == S_Z) && (|zc_oh_arr[11][9:2])) r_fm_a_q5[31:16] <= fma_hi_w_asic;
		if ((st_z_s[22] == S_Z) && (|zc_oh_arr[12][9:2])) r_fm_b_q0[15:0]  <= fmb_lo_w_asic;
		if ((st_z_s[23] == S_Z) && (|zc_oh_arr[13][9:2])) r_fm_b_q1[15:0]  <= fmb_lo_w_asic;
		if ((st_z_s[24] == S_Z) && (|zc_oh_arr[14][9:2])) r_fm_b_q2[15:0]  <= fmb_lo_w_asic;
		if ((st_z_s[25] == S_Z) && (|zc_oh_arr[15][9:2])) r_fm_b_q3[15:0]  <= fmb_lo_w_asic;
		if ((st_z_s[26] == S_Z) && (|zc_oh_arr[16][9:2])) r_fm_b_q4[15:0]  <= fmb_lo_w_asic;
		if ((st_z_s[27] == S_Z) && (|zc_oh_arr[17][9:2])) r_fm_b_q5[15:0]  <= fmb_lo_w_asic;
		if ((st_z_s[28] == S_Z) && (|zc_oh_arr[18][9:2])) r_fm_b_q0[31:16] <= fmb_hi_w_asic;
		if ((st_z_s[29] == S_Z) && (|zc_oh_arr[19][9:2])) r_fm_b_q1[31:16] <= fmb_hi_w_asic;
		if ((st_z_s[30] == S_Z) && (|zc_oh_arr[20][9:2])) r_fm_b_q2[31:16] <= fmb_hi_w_asic;
		if ((st_z_s[31] == S_Z) && (|zc_oh_arr[21][9:2])) r_fm_b_q3[31:16] <= fmb_hi_w_asic;
		if ((st_z_s[32] == S_Z) && (|zc_oh_arr[22][9:2])) r_fm_b_q4[31:16] <= fmb_hi_w_asic;
		if ((st_z_s[33] == S_Z) && (|zc_oh_arr[23][9:2])) r_fm_b_q5[31:16] <= fmb_hi_w_asic;
	end

	wire [5:0] fa_a_lo0_w = zc_oh_arr[32][11] ? t1_0[5:0] :
		zc_oh_arr[32][12] ? t1_1[5:0] : zc_oh_arr[32][13] ? t1_2[5:0] : zc_oh_arr[32][14] ? t1_3[5:0] : fa_r[5:0];
	wire [5:0] fa_a_lo1_w = zc_oh_arr[33][11] ? t1_0[11:6] :
		zc_oh_arr[33][12] ? t1_1[11:6] : zc_oh_arr[33][13] ? t1_2[11:6] : zc_oh_arr[33][14] ? t1_3[11:6] : fa_r[11:6];
	wire [3:0] fa_a_lo2_w = zc_oh_arr[34][11] ? t1_0[15:12] :
		zc_oh_arr[34][12] ? t1_1[15:12] : zc_oh_arr[34][13] ? t1_2[15:12] : zc_oh_arr[34][14] ? t1_3[15:12] : fa_r[15:12];
	wire [5:0] fa_a_hi0_w = zc_oh_arr[35][11] ? t1_0[21:16] :
		zc_oh_arr[35][12] ? t1_1[21:16] : zc_oh_arr[35][13] ? t1_2[21:16] : zc_oh_arr[35][14] ? t1_3[21:16] : fa_r[21:16];
	wire [5:0] fa_a_hi1_w = zc_oh_arr[36][11] ? t1_0[27:22] :
		zc_oh_arr[36][12] ? t1_1[27:22] : zc_oh_arr[36][13] ? t1_2[27:22] : zc_oh_arr[36][14] ? t1_3[27:22] : fa_r[27:22];
	wire [3:0] fa_a_hi2_w = zc_oh_arr[37][11] ? t1_0[31:28] :
		zc_oh_arr[37][12] ? t1_1[31:28] : zc_oh_arr[37][13] ? t1_2[31:28] : zc_oh_arr[37][14] ? t1_3[31:28] : fa_r[31:28];
	wire [7:0] fa_b_lo0_w = (|zc_oh_arr[38][14:11]) ? fm_r[7:0]   : cz[7:0];
	wire [7:0] fa_b_lo1_w = (|zc_oh_arr[39][14:11]) ? fm_r[15:8]  : cz[15:8];
	wire [7:0] fa_b_hi0_w = (|zc_oh_arr[40][14:11]) ? fm_r[23:16] : cz[23:16];
	wire [7:0] fa_b_hi1_w = (|zc_oh_arr[41][14:11]) ? fm_r[31:24] : cz[31:24];
	wire [15:0] fa_a_lo_w_asic = {fa_a_lo2_w, fa_a_lo1_w, fa_a_lo0_w};
	wire [15:0] fa_a_hi_w_asic = {fa_a_hi2_w, fa_a_hi1_w, fa_a_hi0_w};
	wire [15:0] fa_b_lo_w_asic = {fa_b_lo1_w, fa_b_lo0_w};
	wire [15:0] fa_b_hi_w_asic = {fa_b_hi1_w, fa_b_hi0_w};

	always @(posedge clk) begin
		if ((st_z_s[0]  == S_Z) && ((|zc_oh_arr[0][14:11])  || (|zc_oh_arr[0][19:16])))  r_fa_a0_lo  <= fa_a_lo_w_asic;
		if ((st_z_s[1]  == S_Z) && ((|zc_oh_arr[1][14:11])  || (|zc_oh_arr[1][19:16])))  r_fa_a1_lo  <= fa_a_lo_w_asic;
		if ((st_z_s[2]  == S_Z) && ((|zc_oh_arr[2][14:11])  || (|zc_oh_arr[2][19:16])))  r_fa_a2_lo  <= fa_a_lo_w_asic;
		if ((st_z_s[3]  == S_Z) && ((|zc_oh_arr[3][14:11])  || (|zc_oh_arr[3][19:16])))  r_fa_a3_lo  <= fa_a_lo_w_asic;
		if ((st_z_s[4]  == S_Z) && ((|zc_oh_arr[4][14:11])  || (|zc_oh_arr[4][19:16])))  r_fa_a4_lo  <= fa_a_lo_w_asic;
		if ((st_z_s[5]  == S_Z) && ((|zc_oh_arr[5][14:11])  || (|zc_oh_arr[5][19:16])))  r_fa_a5_lo  <= fa_a_lo_w_asic;
		if ((st_z_s[6]  == S_Z) && ((|zc_oh_arr[6][14:11])  || (|zc_oh_arr[6][19:16])))  r_fa_a6_lo  <= fa_a_lo_w_asic;
		if ((st_z_s[7]  == S_Z) && ((|zc_oh_arr[7][14:11])  || (|zc_oh_arr[7][19:16])))  r_fa_a7_lo  <= fa_a_lo_w_asic;
		if ((st_z_s[8]  == S_Z) && ((|zc_oh_arr[8][14:11])  || (|zc_oh_arr[8][19:16])))  r_fa_a8_lo  <= fa_a_lo_w_asic;
		if ((st_z_s[9]  == S_Z) && ((|zc_oh_arr[9][14:11])  || (|zc_oh_arr[9][19:16])))  r_fa_a9_lo  <= fa_a_lo_w_asic;
		if ((st_z_s[10] == S_Z) && ((|zc_oh_arr[10][14:11]) || (|zc_oh_arr[10][19:16]))) r_fa_a10_lo <= fa_a_lo_w_asic;
		if ((st_z_s[11] == S_Z) && ((|zc_oh_arr[11][14:11]) || (|zc_oh_arr[11][19:16]))) r_fa_a11_lo <= fa_a_lo_w_asic;
		if ((st_z_s[12] == S_Z) && ((|zc_oh_arr[12][14:11]) || (|zc_oh_arr[12][19:16]))) r_fa_a0_hi  <= fa_a_hi_w_asic;
		if ((st_z_s[13] == S_Z) && ((|zc_oh_arr[13][14:11]) || (|zc_oh_arr[13][19:16]))) r_fa_a1_hi  <= fa_a_hi_w_asic;
		if ((st_z_s[14] == S_Z) && ((|zc_oh_arr[14][14:11]) || (|zc_oh_arr[14][19:16]))) r_fa_a2_hi  <= fa_a_hi_w_asic;
		if ((st_z_s[15] == S_Z) && ((|zc_oh_arr[15][14:11]) || (|zc_oh_arr[15][19:16]))) r_fa_a3_hi  <= fa_a_hi_w_asic;
		if ((st_z_s[16] == S_Z) && ((|zc_oh_arr[16][14:11]) || (|zc_oh_arr[16][19:16]))) r_fa_a4_hi  <= fa_a_hi_w_asic;
		if ((st_z_s[17] == S_Z) && ((|zc_oh_arr[17][14:11]) || (|zc_oh_arr[17][19:16]))) r_fa_a5_hi  <= fa_a_hi_w_asic;
		if ((st_z_s[18] == S_Z) && ((|zc_oh_arr[18][14:11]) || (|zc_oh_arr[18][19:16]))) r_fa_a6_hi  <= fa_a_hi_w_asic;
		if ((st_z_s[19] == S_Z) && ((|zc_oh_arr[19][14:11]) || (|zc_oh_arr[19][19:16]))) r_fa_a7_hi  <= fa_a_hi_w_asic;
		if ((st_z_s[20] == S_Z) && ((|zc_oh_arr[20][14:11]) || (|zc_oh_arr[20][19:16]))) r_fa_a8_hi  <= fa_a_hi_w_asic;
		if ((st_z_s[21] == S_Z) && ((|zc_oh_arr[21][14:11]) || (|zc_oh_arr[21][19:16]))) r_fa_a9_hi  <= fa_a_hi_w_asic;
		if ((st_z_s[22] == S_Z) && ((|zc_oh_arr[22][14:11]) || (|zc_oh_arr[22][19:16]))) r_fa_a10_hi <= fa_a_hi_w_asic;
		if ((st_z_s[23] == S_Z) && ((|zc_oh_arr[23][14:11]) || (|zc_oh_arr[23][19:16]))) r_fa_a11_hi <= fa_a_hi_w_asic;
		if ((st_z_s[24] == S_Z) && ((|zc_oh_arr[0][14:11])  || (|zc_oh_arr[0][19:16])))  r_fa_b0_lo  <= fa_b_lo_w_asic;
		if ((st_z_s[25] == S_Z) && ((|zc_oh_arr[1][14:11])  || (|zc_oh_arr[1][19:16])))  r_fa_b1_lo  <= fa_b_lo_w_asic;
		if ((st_z_s[26] == S_Z) && ((|zc_oh_arr[2][14:11])  || (|zc_oh_arr[2][19:16])))  r_fa_b2_lo  <= fa_b_lo_w_asic;
		if ((st_z_s[27] == S_Z) && ((|zc_oh_arr[3][14:11])  || (|zc_oh_arr[3][19:16])))  r_fa_b3_lo  <= fa_b_lo_w_asic;
		if ((st_z_s[28] == S_Z) && ((|zc_oh_arr[4][14:11])  || (|zc_oh_arr[4][19:16])))  r_fa_b4_lo  <= fa_b_lo_w_asic;
		if ((st_z_s[29] == S_Z) && ((|zc_oh_arr[5][14:11])  || (|zc_oh_arr[5][19:16])))  r_fa_b5_lo  <= fa_b_lo_w_asic;
		if ((st_z_s[30] == S_Z) && ((|zc_oh_arr[6][14:11])  || (|zc_oh_arr[6][19:16])))  r_fa_b6_lo  <= fa_b_lo_w_asic;
		if ((st_z_s[31] == S_Z) && ((|zc_oh_arr[7][14:11])  || (|zc_oh_arr[7][19:16])))  r_fa_b7_lo  <= fa_b_lo_w_asic;
		if ((st_z_s[32] == S_Z) && ((|zc_oh_arr[8][14:11])  || (|zc_oh_arr[8][19:16])))  r_fa_b8_lo  <= fa_b_lo_w_asic;
		if ((st_z_s[33] == S_Z) && ((|zc_oh_arr[9][14:11])  || (|zc_oh_arr[9][19:16])))  r_fa_b9_lo  <= fa_b_lo_w_asic;
		if ((st_z_s[34] == S_Z) && ((|zc_oh_arr[10][14:11]) || (|zc_oh_arr[10][19:16]))) r_fa_b10_lo <= fa_b_lo_w_asic;
		if ((st_z_s[35] == S_Z) && ((|zc_oh_arr[11][14:11]) || (|zc_oh_arr[11][19:16]))) r_fa_b11_lo <= fa_b_lo_w_asic;
		if ((st_z_s[36] == S_Z) && ((|zc_oh_arr[24][14:11]) || (|zc_oh_arr[24][19:16]))) r_fa_b0_hi  <= fa_b_hi_w_asic;
		if ((st_z_s[37] == S_Z) && ((|zc_oh_arr[25][14:11]) || (|zc_oh_arr[25][19:16]))) r_fa_b1_hi  <= fa_b_hi_w_asic;
		if ((st_z_s[38] == S_Z) && ((|zc_oh_arr[26][14:11]) || (|zc_oh_arr[26][19:16]))) r_fa_b2_hi  <= fa_b_hi_w_asic;
		if ((st_z_s[39] == S_Z) && ((|zc_oh_arr[27][14:11]) || (|zc_oh_arr[27][19:16]))) r_fa_b3_hi  <= fa_b_hi_w_asic;
		if ((st_z_s[40] == S_Z) && ((|zc_oh_arr[28][14:11]) || (|zc_oh_arr[28][19:16]))) r_fa_b4_hi  <= fa_b_hi_w_asic;
		if ((st_z_s[41] == S_Z) && ((|zc_oh_arr[29][14:11]) || (|zc_oh_arr[29][19:16]))) r_fa_b5_hi  <= fa_b_hi_w_asic;
		if ((st_z_s[42] == S_Z) && ((|zc_oh_arr[30][14:11]) || (|zc_oh_arr[30][19:16]))) r_fa_b6_hi  <= fa_b_hi_w_asic;
		if ((st_z_s[43] == S_Z) && ((|zc_oh_arr[31][14:11]) || (|zc_oh_arr[31][19:16]))) r_fa_b7_hi  <= fa_b_hi_w_asic;
		if ((st_z_s[44] == S_Z) && ((|zc_oh_arr[12][14:11]) || (|zc_oh_arr[12][19:16]))) r_fa_b8_hi  <= fa_b_hi_w_asic;
		if ((st_z_s[45] == S_Z) && ((|zc_oh_arr[13][14:11]) || (|zc_oh_arr[13][19:16]))) r_fa_b9_hi  <= fa_b_hi_w_asic;
		if ((st_z_s[46] == S_Z) && ((|zc_oh_arr[14][14:11]) || (|zc_oh_arr[14][19:16]))) r_fa_b10_hi <= fa_b_hi_w_asic;
		if ((st_z_s[47] == S_Z) && ((|zc_oh_arr[15][14:11]) || (|zc_oh_arr[15][19:16]))) r_fa_b11_hi <= fa_b_hi_w_asic;
	end

	always @(posedge clk or negedge sc_rst_n_l2[18]) begin
		if (!sc_rst_n_l2[18]) begin
			zmask <= 4'd0;
			fl <= 3'd0;
			raw <= 1'b0;
			wm <= 1'b0;
			r_inb <= 4'd0;
			r_tile_row_end <= 1'b0;
			r_tile_col_end <= 1'b0;
			r_tre_s0 <= 1'b0;
			r_tce_s0 <= 1'b0;
			r_lve_inb_nokill <= 4'd0;
		end else case (st_fsm_m6)
		S_IDLE: if (sp_valid_v[4]) begin
			fl <= sp_tri[762:760];
			raw <= sp_tri[764];
			wm <= (HAS_SU != 0) && !sp_tri[764];
		end
		S_SAMP: begin
			r_inb <= inb_comb;
			r_tile_row_end <= tile_row_end; r_tre_s0 <= tile_row_end;
			r_tile_col_end <= tile_col_end; r_tce_s0 <= tile_col_end;
		end
		S_EVAL0: begin
			for (k = 0; k < 4; k = k + 1) begin
				r_lve_inb_nokill[k] <= r_inb[k] && !r_lve[48 * k + 47] && !r_lve[48 * (4 + k) + 47] && !r_lve[48 * (8 + k) + 47];
			end
		end
		S_EVAL: begin
			if (!w_empty_b && !wm_r[26])
				zmask <= cur_cov;
		end
		default: ;
		endcase
	end

	always @(posedge clk or negedge sc_rst_n_l2[19]) begin
		if (!sc_rst_n_l2[19])
			r_lve_sign <= 12'd0;
		else if (st_eval_sl[9] == S_EVAL0)
			for (k = 0; k < 12; k = k + 1)
				r_lve_sign[k] <= r_lve[48 * k + 47];
	end

	always @(posedge clk or negedge sc_rst_n_l2[20]) begin
		if (!sc_rst_n_l2[20]) begin
			r_tre_s1 <= 7'd0; r_tce_s1 <= 7'd0;
			r_tre_r <= 112'd0;
			r_tce_r <= 112'd0;
			wm_r    <= 30'd0;
			r_fa_sub_zero <= 8'd0;
			r_w_empty_triv <= 1'b1; r_w_empty_triv_b <= 1'b1; r_w_empty_triv_c <= 1'b1;
			r_w_empty_triv_d <= 1'b1; r_w_empty_triv_e <= 1'b1; r_w_empty_triv_f <= 1'b1;
		end else begin
			if (st_ctl[4]  == S_EVAL0) begin
				r_tre_s1 <= {7{r_tre_s0}};
				r_tce_s1 <= {7{r_tce_s0}};
				r_w_empty_triv   <= w_empty_triv;
				r_w_empty_triv_b <= w_empty_triv;
			end
			if (st_ctl[5]  == S_EVAL0) begin
				r_w_empty_triv_c <= w_empty_triv;
				r_w_empty_triv_d <= w_empty_triv;
			end
			if (st_ctl[6]  == S_EVAL0) begin
				r_w_empty_triv_e <= w_empty_triv;
				r_w_empty_triv_f <= w_empty_triv;
			end
			if (st_ctl[4]  == S_EVAL1) r_tre_r[15:0]   <= {16{r_tre_s1[0]}};
			if (st_ctl[5]  == S_EVAL1) r_tce_r[15:0]   <= {16{r_tce_s1[0]}};
			if (st_ctl[6]  == S_EVAL1) r_tre_r[31:16]  <= {16{r_tre_s1[1]}};
			if (st_ctl[7]  == S_EVAL1) r_tce_r[31:16]  <= {16{r_tce_s1[1]}};
			if (st_ctl[8]  == S_EVAL1) r_tre_r[47:32]  <= {16{r_tre_s1[2]}};
			if (st_ctl[9]  == S_EVAL1) r_tce_r[47:32]  <= {16{r_tce_s1[2]}};
			if (st_ctl[10] == S_EVAL1) r_tre_r[63:48]  <= {16{r_tre_s1[3]}};
			if (st_ctl[11] == S_EVAL1) r_tce_r[63:48]  <= {16{r_tce_s1[3]}};
			if (st_ctl[19] == S_EVAL1) r_tre_r[79:64]  <= {16{r_tre_s1[4]}};
			if (st_ctl[21] == S_EVAL1) r_tce_r[79:64]  <= {16{r_tce_s1[4]}};
			if (st_ctl[26] == S_EVAL1) r_tre_r[95:80]  <= {16{r_tre_s1[5]}};
			if (st_ctl[27] == S_EVAL1) r_tce_r[95:80]  <= {16{r_tce_s1[5]}};
			if (st_ctl[28] == S_EVAL1) r_tre_r[111:96] <= {16{r_tre_s1[6]}};
			if (st_ctl[29] == S_EVAL1) r_tce_r[111:96] <= {16{r_tce_s1[6]}};
			if ((st_ctl[12] == S_IDLE) && sp_valid_v[7])
				wm_r[11:0]  <= {12{(HAS_SU != 0) && !sp_tri[764]}};
			if ((st_ctl[13] == S_IDLE) && sp_valid_v[8])
				wm_r[23:12] <= {12{(HAS_SU != 0) && !sp_tri[764]}};
			if ((st_ctl[19] == S_IDLE) && sp_valid_v[6])
				wm_r[29:24] <= {6{(HAS_SU != 0) && !sp_tri[764]}};
		end
	end

	always @(posedge clk or negedge sc_rst_n_l2[21]) begin
		if (!sc_rst_n_l2[21]) r_esamp_c24 <= 48'd0;
		else begin
			if (st_eval_sl[3] == S_EVAL0) r_esamp_c24[15:0]  <= esamp_c24_w[15:0];
			if (st_eval_sl[4] == S_EVAL0) r_esamp_c24[31:16] <= esamp_c24_w[31:16];
			if (st_eval_sl[5] == S_EVAL0) r_esamp_c24[47:32] <= esamp_c24_w[47:32];
		end
	end

	wire [4:0] we_walk_b;
	assign we_walk_b[0] = (st_ctl[6] == S_WALK);
	assign we_walk_b[1] = (st_ctl[5] == S_WALK);
	assign we_walk_b[2] = (st_ctl[23] == S_WALK);
	assign we_walk_b[3] = (st_ctl[6] == S_WALK);
	assign we_walk_b[4] = (st_ctl[5] == S_WALK);
	always @(posedge clk or negedge sc_rst_n_l2[22]) begin
		if (!sc_rst_n_l2[22]) begin
			r_q_lt_b     <= 8'd0;
			r_qx2        <= 17'd0;
			r_qy2        <= 17'd0;
			r_cur_tx_end <= 16'd0;
			r_cur_ty_end <= 16'd0;
		end else begin
			if (we_walk_b[0]) r_q_lt_b     <= {qy1_lt_by1, qy1_lt_by0, qy0_lt_by1, qy0_lt_by0, qx1_lt_bx1, qx1_lt_bx0, qx0_lt_bx1, qx0_lt_bx0};
			if (we_walk_b[1]) r_qx2[15:0]  <= qx2[15:0];
			if (we_walk_b[2]) r_qy2[15:0]  <= qy2[15:0];
			if (we_walk_b[0]) begin r_qx2[16] <= qx2[16]; r_qy2[16] <= qy2[16]; end
			if (we_walk_b[3]) r_cur_tx_end <= cur_tx_end;
			if (we_walk_b[4]) r_cur_ty_end <= cur_ty_end;
		end
	end

	wire st_ev0_k = (st_fsm_m6 == S_EVAL0);
	wire st_ev0_s = (st_fsm_m6 == S_EVAL0);
	always @(posedge clk or negedge sc_rst_n_l2[23]) begin
		if (!sc_rst_n_l2[23]) begin
			r_lve_inb_kill <= 4'd0;
		end else if (st_ev0_k) begin
			for (k_b = 0; k_b < 4; k_b = k_b + 1) begin
				r_lve_inb_kill[k_b] <= r_inb[k_b] && !kill[0] && !r_lve[48 * k_b + 47] && !r_lve[48 * (4 + k_b) + 47] && !r_lve[48 * (8 + k_b) + 47];
			end
		end
	end
	always @(posedge clk or negedge sc_rst_n_l2[24]) begin
		if (!sc_rst_n_l2[24]) begin
			r_s_act_pre <= 16'd0;
		end else if (st_ev0_s) begin
			for (k_c = 0; k_c < 4; k_c = k_c + 1) begin
				r_s_act_pre[4 * k_c + 0] <= r_inb[k_c] && !kill[0] && (0 < MSAA_SAMPLES);
				r_s_act_pre[4 * k_c + 1] <= r_inb[k_c] && !kill[1] && (1 < MSAA_SAMPLES);
				r_s_act_pre[4 * k_c + 2] <= r_inb[k_c] && !kill[2] && (2 < MSAA_SAMPLES) && !ms2;
				r_s_act_pre[4 * k_c + 3] <= r_inb[k_c] && !kill[3] && (3 < MSAA_SAMPLES) && !ms2;
			end
		end
	end

	always @(posedge clk or negedge sc_rst_n_l2[25]) begin
		if (!sc_rst_n_l2[25]) begin
			coarse_tri_valid <= 1'b0;
			coarse_tile_ready <= 1'b0;
			fend <= 1'b0;
			fi <= 2'd0;
			fi_fsm_a <= 2'd0; fi_fsm_b <= 2'd0; fi_fsm_c <= 2'd0; fi_fsm_d <= 2'd0;
		end else case (st_fsm_m7)
		S_IDLE: begin
			coarse_tile_ready <= 1'b0;
			if (sp_valid_v[14]) begin
				fend <= 1'b0;
				fi <= 2'd0;
				fi_fsm_a <= 2'd0; fi_fsm_b <= 2'd0; fi_fsm_c <= 2'd0; fi_fsm_d <= 2'd0;
				if (u16_gt(sp_tri[335:320], sp_tri[303:288]) && u16_gt(sp_tri[351:336], sp_tri[319:304]))
					coarse_tri_valid <= (COARSE_SCAN != 0);
				else
					coarse_tri_valid <= 1'b0;
			end
		end
		S_SEQ: begin
			coarse_tri_valid <= 1'b0;
			coarse_tile_ready <= 1'b0;
		end
		S_TILE_WAIT: begin
			coarse_tile_ready <= 1'b0;
			if (ctv_walk) coarse_tile_ready <= 1'b1;
			else if (!coarse_busy_b[9]) fend <= wm_r[19];
		end
		S_WALK: begin
			coarse_tile_ready <= 1'b0;
		end
		S_STEP: begin
			if (r_tre_r[91] && r_tce_r[91]) begin
				if (cur_last_r[51]) fend <= wm_r[19];
				else if (ctv_walk) coarse_tile_ready <= 1'b1;
			end
		end
		S_FQ: begin
			coarse_tile_ready <= 1'b0;
		end
		S_FREE: if (!f_busy_v[5]) begin
			fi <= fi1;
			fi_fsm_a <= fi1; fi_fsm_b <= fi1; fi_fsm_c <= fi1; fi_fsm_d <= fi1;
		end
		default: ;
		endcase
	end

	always @(posedge clk or negedge sc_rst_n_l2[26]) begin
		if (!sc_rst_n_l2[26]) begin
			fend_r[7:0] <= 8'd0;
		end else case (st_ctl[20])
		S_IDLE: if (sp_valid_v[15]) fend_r[7:0] <= 8'd0;
		S_TILE_WAIT: if (!ctv_walk && !coarse_busy_b[9]) fend_r[7:0] <= {8{wm_r[27]}};
		S_STEP: if (r_tre_r[72] && r_tce_r[72] && cur_last_r[72]) fend_r[7:0] <= {8{wm_r[27]}};
		default: ;
		endcase
	end

	always @(posedge clk or negedge sc_rst_n_l2[27]) begin
		if (!sc_rst_n_l2[27]) begin
			fi_fsm_e <= 2'd0; fi_fsm_f <= 2'd0; fi_fsm_g <= 2'd0;
		end else if (st_ctl[19] == S_IDLE && sp_valid_v[4]) begin
			fi_fsm_e <= 2'd0; fi_fsm_f <= 2'd0; fi_fsm_g <= 2'd0;
		end else if (st_ctl[19] == S_FREE && !f_busy_v[6]) begin
			fi_fsm_e <= fi1; fi_fsm_f <= fi1; fi_fsm_g <= fi1;
		end
	end

	always @(posedge clk or negedge sc_rst_n_l2[28]) begin
		if (!sc_rst_n_l2[28]) begin
			pt_free <= 1'b0;
			pt_free_idx <= 8'd0;
			fi_pt_lo <= 2'd0;
			fi_pt_hi <= 2'd0;
		end else begin
			pt_free <= 1'b0;
			if (st_emit_s[12] == S_IDLE && sp_valid_v[15]) begin
				fi_pt_lo <= 2'd0;
				fi_pt_hi <= 2'd0;
			end else if (st_emit_s[12] == S_FREE && !f_busy_v[6]) begin
				fi_pt_lo <= fi1;
				fi_pt_hi <= fi1;
				if (fi_pt_lo < 2'd3 && fl[fi_pt_lo] && !raw) begin
					pt_free <= 1'b1;
					pt_free_idx[3:0] <= ent[{fi_pt_lo, 3'd0} +: 4];
					pt_free_idx[7:4] <= ent[{fi_pt_hi, 3'b100} +: 4];
				end
			end
		end
	end

	always @(posedge clk or negedge sc_rst_n_l2[29]) begin
		if (!sc_rst_n_l2[29]) begin
			fend_r[20:8] <= 13'd0;
		end else case (st_ctl[0])
		S_IDLE: if (sp_valid_v[13]) fend_r[20:8] <= 13'd0;
		S_TILE_WAIT: if (!ctv_fend && !coarse_busy_b[9]) fend_r[20:8] <= {13{wm_r[18]}};
		S_STEP: if (r_tre_r[92] && r_tce_r[92] && cur_last_r[52]) fend_r[20:8] <= {13{wm_r[18]}};
		default: ;
		endcase
	end

	wire bbox_ok_w = u16_gt(sp_tri[335:320], sp_tri[303:288]) && u16_gt(sp_tri[351:336], sp_tri[319:304]);
	function [3:0] scan_next_st;
		input [3:0] s_in;
		input sp_v, b_ok, ctv, c_bsy, wm_i, w_emp, tre_i, tce_i, clt_i, fend_i, zc24_i, pend_i, dx_stl, fq_r, f_bsy;
		input [1:0] fi_i;
		begin
			scan_next_st = s_in;
			case (s_in)
			S_IDLE:      if (sp_v) scan_next_st = b_ok ? S_SEQ : S_FREE;
			S_SEQ:       scan_next_st = (COARSE_SCAN != 0) ? S_TILE_WAIT : S_WALK;
			S_TILE_WAIT: if (ctv) scan_next_st = S_WALK; else if (!c_bsy) scan_next_st = wm_i ? S_FQ : S_LAST;
			S_WALK:      scan_next_st = S_SAMP;
			S_SAMP:      scan_next_st = S_EVAL0;
			S_EVAL0:     scan_next_st = S_EVAL1;
			S_EVAL1:     scan_next_st = S_EVAL2;
			S_EVAL2:     scan_next_st = S_EVAL;
			S_EVAL:      if (!w_emp && wm_i) scan_next_st = S_FQ; else if (!w_emp) scan_next_st = S_Z; else scan_next_st = S_STEP;
			S_STEP:      if (tre_i && tce_i) begin
				if (clt_i) scan_next_st = wm_i ? S_FQ : S_LAST;
				else if (ctv) scan_next_st = S_WALK;
				else scan_next_st = S_TILE_WAIT;
			end else scan_next_st = S_WALK;
			S_FQ:        if (fq_r) scan_next_st = fend_i ? S_FREE : S_STEP;
			S_Z:         if (zc24_i) scan_next_st = S_EMIT;
			S_EMIT:      if (!(pend_i && dx_stl)) scan_next_st = S_STEP;
			S_LAST:      if (!dx_stl) scan_next_st = S_FREE;
			default:     if (!f_bsy && (fi_i == 2'd3)) scan_next_st = S_IDLE;
			endcase
		end
	endfunction

	wire [3:0] st_next_0  = scan_next_st(st_fsm_src[0],  sp_valid_v[0], bbox_ok_w, ctv_fsm,   coarse_busy_b[0], wm_r[0],  w_empty,   r_tre_r[53], r_tce_r[53], cur_last_r[53], fend_r[0],  zc_oh_arr[0][24], pend_r[0], dx_stall_ctl_0, fq_ready_v[0], f_busy_v[0], fi_fsm_a);
	wire [3:0] st_next_1  = scan_next_st(st_fsm_src[1],  sp_valid_v[0], bbox_ok_w, ctv_fsm,   coarse_busy_b[0], wm_r[1],  w_empty,   r_tre_r[54], r_tce_r[54], cur_last_r[54], fend_r[1],  zc_oh_arr[0][24], pend_r[1], dx_stall_ctl_0, fq_ready_v[0], f_busy_v[0], fi_fsm_a);
	wire [3:0] st_next_2  = scan_next_st(st_fsm_src[2],  sp_valid_v[0], bbox_ok_w, ctv_fsm,   coarse_busy_b[1], wm_r[2],  w_empty,   r_tre_r[55], r_tce_r[55], cur_last_r[55], fend_r[2],  zc_oh_arr[1][24], pend_r[2], dx_stall_ctl_1, fq_ready_v[0], f_busy_v[0], fi_fsm_a);
	wire [3:0] st_next_3  = scan_next_st(st_fsm_src[3],  sp_valid_v[0], bbox_ok_w, ctv_fsm_b, coarse_busy_b[1], wm_r[3],  w_empty_b, r_tre_r[56], r_tce_r[56], cur_last_r[56], fend_r[3],  zc_oh_arr[1][24], pend_r[3], dx_stall_ctl_1, fq_ready_v[1], f_busy_v[1], fi_fsm_b);
	wire [3:0] st_next_4  = scan_next_st(st_fsm_src[4],  sp_valid_v[1], bbox_ok_w, ctv_fsm_b, coarse_busy_b[2], wm_r[4],  w_empty_b, r_tre_r[57], r_tce_r[57], cur_last_r[57], fend_r[4],  zc_oh_arr[2][24], pend_r[4], dx_stall_ctl_2, fq_ready_v[1], f_busy_v[1], fi_fsm_b);
	wire [3:0] st_next_5  = scan_next_st(st_fsm_src[5],  sp_valid_v[1], bbox_ok_w, ctv_fsm_b, coarse_busy_b[2], wm_r[5],  w_empty_b, r_tre_r[58], r_tce_r[58], cur_last_r[58], fend_r[5],  zc_oh_arr[2][24], pend_r[5], dx_stall_ctl_2, fq_ready_v[1], f_busy_v[1], fi_fsm_b);
	wire [3:0] st_next_6  = scan_next_st(st_fsm_src[6],  sp_valid_v[1], bbox_ok_w, ctv_fsm_c, coarse_busy_b[3], wm_r[6],  w_empty_c, r_tre_r[59], r_tce_r[59], cur_last_r[59], fend_r[6],  zc_oh_arr[3][24], pend_r[6], dx_stall_ctl_3, fq_ready_v[2], f_busy_v[2], fi_fsm_c);
	wire [3:0] st_next_7  = scan_next_st(st_fsm_src[7],  sp_valid_v[1], bbox_ok_w, ctv_fsm_c, coarse_busy_b[3], wm_r[7],  w_empty_c, r_tre_r[60], r_tce_r[60], cur_last_r[60], fend_r[7],  zc_oh_arr[3][24], pend_r[7], dx_stall_ctl_3, fq_ready_v[2], f_busy_v[2], fi_fsm_c);
	wire [3:0] st_next_8  = scan_next_st(st_fsm_src[8],  sp_valid_v[2], bbox_ok_w, ctv_fsm_c, coarse_busy_b[4], wm_r[8],  w_empty_c, r_tre_r[61], r_tce_r[61], cur_last_r[61], fend_r[8],  zc_oh_arr[4][24], pend_r[8], dx_stall_ctl_3, fq_ready_v[2], f_busy_v[2], fi_fsm_c);
	wire [3:0] st_next_9  = scan_next_st(st_fsm_src[9],  sp_valid_v[2], bbox_ok_w, ctv_fsm_d, coarse_busy_b[4], wm_r[9],  w_empty_c, r_tre_r[62], r_tce_r[62], cur_last_r[62], fend_r[9],  zc_oh_arr[4][24], pend_r[9], dx_stall_ctl_4, fq_ready_v[3], f_busy_v[3], fi_fsm_d);
	wire [3:0] st_next_10 = scan_next_st(st_fsm_src[10], sp_valid_v[2], bbox_ok_w, ctv_fsm_d, coarse_busy_b[5], wm_r[10], w_empty_d, r_tre_r[63], r_tce_r[63], cur_last_r[63], fend_r[10], zc_oh_arr[5][24], pend_r[0], dx_stall_ctl_4, fq_ready_v[3], f_busy_v[3], fi_fsm_d);
	wire [3:0] st_next_11 = scan_next_st(st_fsm_src[11], sp_valid_v[2], bbox_ok_w, ctv_fsm_d, coarse_busy_b[5], wm_r[11], w_empty_d, r_tre_r[64], r_tce_r[64], cur_last_r[64], fend_r[11], zc_oh_arr[5][24], pend_r[1], dx_stall_ctl_4, fq_ready_v[3], f_busy_v[3], fi_fsm_d);
	wire [3:0] st_next_12 = scan_next_st(st_fsm_src[12], sp_valid_v[3], bbox_ok_w, ctv_fsm_e, coarse_busy_b[6], wm_r[12], w_empty_d, r_tre_r[65], r_tce_r[65], cur_last_r[65], fend_r[12], zc_oh_arr[6][24], pend_r[2], dx_stall_ctl_5, fq_ready_v[4], f_busy_v[4], fi_fsm_e);
	wire [3:0] st_next_13 = scan_next_st(st_fsm_src[13], sp_valid_v[3], bbox_ok_w, ctv_fsm_e, coarse_busy_b[6], wm_r[13], w_empty_e, r_tre_r[66], r_tce_r[66], cur_last_r[66], fend_r[13], zc_oh_arr[6][24], pend_r[3], dx_stall_ctl_5, fq_ready_v[4], f_busy_v[4], fi_fsm_e);
	wire [3:0] st_next_14 = scan_next_st(st_fsm_src[14], sp_valid_v[3], bbox_ok_w, ctv_fsm_e, coarse_busy_b[7], wm_r[14], w_empty_e, r_tre_r[67], r_tce_r[67], cur_last_r[67], fend_r[14], zc_oh_arr[7][24], pend_r[4], dx_stall_ctl_5, fq_ready_v[4], f_busy_v[4], fi_fsm_e);
	wire [3:0] st_next_15 = scan_next_st(st_fsm_src[15], sp_valid_v[3], bbox_ok_w, ctv_fsm_f, coarse_busy_b[7], wm_r[15], w_empty_e, r_tre_r[68], r_tce_r[68], cur_last_r[68], fend_r[15], zc_oh_arr[7][24], pend_r[5], dx_stall_ctl_6, fq_ready_v[5], f_busy_v[5], fi_fsm_f);
	wire [3:0] st_next_16 = scan_next_st(st_fsm_src[16], sp_valid_v[4], bbox_ok_w, ctv_fsm_f, coarse_busy_b[8], wm_r[16], w_empty_f, r_tre_r[69], r_tce_r[69], cur_last_r[69], fend_r[0],  zc_oh_arr[8][24], pend_r[6], dx_stall_ctl_6, fq_ready_v[5], f_busy_v[5], fi_fsm_f);
	wire [3:0] st_next_17 = scan_next_st(st_fsm_src[17], sp_valid_v[4], bbox_ok_w, ctv_fsm_g, coarse_busy_b[8], wm_r[17], w_empty_f, r_tre_r[70], r_tce_r[70], cur_last_r[70], fend_r[1],  zc_oh_arr[8][24], pend_r[7], dx_stall_ctl_6, fq_ready_v[6], f_busy_v[6], fi_fsm_g);
	wire [3:0] st_next_18 = scan_next_st(st_fsm_src[18], sp_valid_v[4], bbox_ok_w, ctv_fsm_g, coarse_busy_b[9], wm_r[18], w_empty_f, r_tre_r[71], r_tce_r[71], cur_last_r[71], fend_r[2],  zc_oh_arr[9][24], pend_r[8], dx_stall_ctl_6, fq_ready_v[6], f_busy_v[6], fi_fsm_g);

	wire nxt_walk_a = (st_fsm_src[19] == S_SEQ && (COARSE_SCAN == 0)) ||
		(st_fsm_src[19] == S_TILE_WAIT && ctv_walk) ||
		(st_fsm_src[19] == S_STEP && (!(r_tre_r[73] && r_tce_r[73]) || (!cur_last_r[73] && ctv_walk)));
	wire nxt_walk_b = (st_fsm_src[20] == S_SEQ && (COARSE_SCAN == 0)) ||
		(st_fsm_src[20] == S_TILE_WAIT && ctv_walk) ||
		(st_fsm_src[20] == S_STEP && (!(r_tre_r[74] && r_tce_r[74]) || (!cur_last_r[74] && ctv_walk)));
	wire nxt_walk_c = (st_fsm_src[21] == S_SEQ && (COARSE_SCAN == 0)) ||
		(st_fsm_src[21] == S_TILE_WAIT && ctv_walk) ||
		(st_fsm_src[21] == S_STEP && (!(r_tre_r[75] && r_tce_r[75]) || (!cur_last_r[75] && ctv_walk)));
	wire nxt_samp_a = (st_fsm_src[19] == S_WALK);
	wire nxt_samp_b = (st_fsm_src[20] == S_WALK);
	wire nxt_samp_c = (st_fsm_src[21] == S_WALK);
	wire nxt_idle_a = (st_fsm_src[19] == S_IDLE && !sp_valid_v[0]) ||
		(st_fsm_src[19] == S_FREE && !f_busy_v[3] && (fi_fsm_a == 2'd3));
	wire nxt_idle_b = (st_fsm_src[20] == S_IDLE && !sp_valid_v[1]) ||
		(st_fsm_src[20] == S_FREE && !f_busy_v[3] && (fi_fsm_b == 2'd3));
	wire nxt_idle_c = (st_fsm_src[21] == S_IDLE && !sp_valid_v[2]) ||
		(st_fsm_src[21] == S_FREE && !f_busy_v[3] && (fi_fsm_c == 2'd3));

	wire nxt_sp_rdy_a = (st_fsm_src[19] == S_IDLE && !sp_valid_v[0]) ||
		(st_fsm_src[19] == S_FREE && !f_busy_v[3] && (fi_fsm_a == 2'd3));
	wire nxt_sp_rdy_b = (st_fsm_src[20] == S_IDLE && !sp_valid_v[1]) ||
		(st_fsm_src[20] == S_FREE && !f_busy_v[3] && (fi_fsm_b == 2'd3));
	wire nxt_fq_val_a = (st_ctl[29] == S_FQ && !fq_ready_v[3]) ||
		(wm_r[28] && ((st_ctl[29] == S_TILE_WAIT && !ctv_fsm_d && !coarse_busy_b[4]) ||
		              (st_ctl[29] == S_EVAL && !w_empty_c) ||
		              (st_ctl[29] == S_STEP && r_tre_r[62] && r_tce_r[62] && cur_last_r[62])));
	wire nxt_fq_val_b = (st_ctl[30] == S_FQ && !fq_ready_v[4]) ||
		(wm_r[29] && ((st_ctl[30] == S_TILE_WAIT && !ctv_fsm_e && !coarse_busy_b[6]) ||
		              (st_ctl[30] == S_EVAL && !w_empty_d) ||
		              (st_ctl[30] == S_STEP && r_tre_r[65] && r_tce_r[65] && cur_last_r[65])));

	integer ifs;
	always @(posedge clk or negedge sc_rst_n_l2[30]) begin
		if (!sc_rst_n_l2[30]) begin
			st <= S_IDLE;
			r_sp_ready_v <= 28'hFFFFFFF;
			r_fq_valid_v <= 16'd0;
			for (ifs = 0; ifs < 22; ifs = ifs + 1) st_fsm_src[ifs] <= S_IDLE;
			for (ifs = 0; ifs < 34; ifs = ifs + 1) st_ctl[ifs] <= S_IDLE;
			for (ifs = 0; ifs < 48; ifs = ifs + 1) st_z_s[ifs] <= S_IDLE;
			for (ifs = 0; ifs < 42; ifs = ifs + 1) begin
				st_z_lo[ifs] <= S_IDLE;
				st_z_hi[ifs] <= S_IDLE;
			end
			for (ifs = 0; ifs < 13; ifs = ifs + 1) st_emit_s[ifs] <= S_IDLE;
			for (ifs = 0; ifs < 24; ifs = ifs + 1) begin
				st_er_sl[ifs] <= S_IDLE;
				st_ec_sl[ifs] <= S_IDLE;
			end
			for (ifs = 0; ifs < 10; ifs = ifs + 1) st_eval_sl[ifs] <= S_IDLE;
			for (ifs = 0; ifs < 9;  ifs = ifs + 1) st_ab8_sl[ifs]  <= S_IDLE;
			r_st_idle_cv   <= 6'h3F;
			r_st_idle_sp_a <= 14'h3FFF;
			r_st_idle_sp_b <= 14'h3FFF;
			r_st_idle_era  <= 9'h1FF;
			r_st_walk_lve  <= 19'd0;
			r_st_samp_lve  <= 18'd0;
			r_st_walk_enx  <= 9'd0;
			r_st_samp_enx  <= 9'd0;
		end else begin
			st <= st_next_0;
			for (ifs = 0;  ifs < 14; ifs = ifs + 1) st_fsm_src[ifs] <= st_next_0;
			for (ifs = 14; ifs < 22; ifs = ifs + 1) st_fsm_src[ifs] <= st_next_1;
			for (ifs = 0;  ifs < 7;  ifs = ifs + 1) st_ctl[ifs] <= st_next_1;
			for (ifs = 7;  ifs < 21; ifs = ifs + 1) st_ctl[ifs] <= st_next_2;
			for (ifs = 21; ifs < 28; ifs = ifs + 1) st_ctl[ifs] <= st_next_3;
			for (ifs = 28; ifs < 32; ifs = ifs + 1) st_ctl[ifs] <= st_next_8;
			for (ifs = 32; ifs < 34; ifs = ifs + 1) st_ctl[ifs] <= st_next_7;
			for (ifs = 0;  ifs < 8;  ifs = ifs + 1) st_eval_sl[ifs] <= st_next_3;
			for (ifs = 0;  ifs < 16; ifs = ifs + 1) st_z_s[ifs] <= st_next_4;
			for (ifs = 16; ifs < 32; ifs = ifs + 1) st_z_s[ifs] <= st_next_5;
			for (ifs = 32; ifs < 48; ifs = ifs + 1) st_z_s[ifs] <= st_next_6;
			for (ifs = 0;  ifs < 13; ifs = ifs + 1) st_emit_s[ifs] <= st_next_7;
			for (ifs = 8;  ifs < 10; ifs = ifs + 1) st_eval_sl[ifs] <= st_next_8;
			for (ifs = 0;  ifs < 9;  ifs = ifs + 1) st_ab8_sl[ifs] <= st_next_8;
			for (ifs = 0;  ifs < 12; ifs = ifs + 1) st_er_sl[ifs] <= st_next_9;
			for (ifs = 12; ifs < 24; ifs = ifs + 1) st_er_sl[ifs] <= st_next_10;
			for (ifs = 0;  ifs < 12; ifs = ifs + 1) st_ec_sl[ifs] <= st_next_11;
			for (ifs = 12; ifs < 24; ifs = ifs + 1) st_ec_sl[ifs] <= st_next_12;
			for (ifs = 0;  ifs < 14; ifs = ifs + 1) st_z_lo[ifs] <= st_next_13;
			for (ifs = 14; ifs < 28; ifs = ifs + 1) st_z_lo[ifs] <= st_next_14;
			for (ifs = 28; ifs < 42; ifs = ifs + 1) st_z_lo[ifs] <= st_next_15;
			for (ifs = 0;  ifs < 14; ifs = ifs + 1) st_z_hi[ifs] <= st_next_16;
			for (ifs = 14; ifs < 28; ifs = ifs + 1) st_z_hi[ifs] <= st_next_17;
			for (ifs = 28; ifs < 42; ifs = ifs + 1) st_z_hi[ifs] <= st_next_18;
			r_st_idle_sp_a <= {14{nxt_idle_a}};
			r_st_idle_sp_b <= {14{nxt_idle_b}};
			r_st_idle_cv   <= {6{nxt_idle_c}};
			r_st_idle_era  <= {9{nxt_idle_c}};
			r_st_walk_lve[14:0]  <= {15{nxt_walk_a}};
			r_st_samp_lve[14:0]  <= {15{nxt_samp_a}};
			r_st_walk_lve[18:15] <= {4{nxt_walk_b}};
			r_st_samp_lve[17:15] <= {3{nxt_samp_b}};
			r_st_walk_enx <= {9{nxt_walk_c}};
			r_st_samp_enx <= {9{nxt_samp_c}};
			r_sp_ready_v[13:0]  <= {14{nxt_sp_rdy_a}};
			r_sp_ready_v[27:14] <= {14{nxt_sp_rdy_b}};
			r_fq_valid_v[7:0]   <= {8{nxt_fq_val_a}};
			r_fq_valid_v[15:8]  <= {8{nxt_fq_val_b}};
		end
	end

	genvar gsa;
	generate
		for (gsa = 0; gsa < 9; gsa = gsa + 1) begin : g_ab8_asic
			localparam integer EK = gsa / 3;
			localparam integer SK = gsa % 3;
			wire [15:0] in_a8_s = (SK == 2) ? {16{sp_sgn_ab8_v[2 * EK]}} :
				(SK == 1) ? sp_tri[96*EK + 8 +: 16] : {sp_tri[96*EK +: 8], 8'd0};
			wire [15:0] in_b8_s = (SK == 2) ? {16{sp_sgn_ab8_v[2 * EK + 1]}} :
				(SK == 1) ? sp_tri[96*EK + 24 + 8 +: 16] : {sp_tri[96*EK + 24 +: 8], 8'd0};
			wire we_b8_s;
			if (gsa < 5) begin : g_we_b8_lo
				assign we_b8_s = r_st_idle_sp_a[9 + gsa];
			end else begin : g_we_b8_hi
				assign we_b8_s = r_st_idle_sp_b[gsa - 5];
			end
			wire seq_ab8_s = (st_ab8_sl[gsa] == S_SEQ);
			always @(posedge clk) begin
				if (r_st_idle_sp_a[gsa]) a8[EK][SK*16 +: 16] <= in_a8_s;
				if (we_b8_s)             b8[EK][SK*16 +: 16] <= in_b8_s;
				if (seq_ab8_s)           ab8[EK][SK*16 +: 16] <= ab8_comb[EK][SK*16 +: 16];
			end
		end

		for (gsa = 0; gsa < 24; gsa = gsa + 1) begin : g_er_ec_asic
			localparam integer EK = gsa / 8;
			localparam integer SK = gsa % 8;
			wire [5:0] in_ce_s = (EK == 0) ? coarse_tile_e0[SK*6 +: 6] :
				(EK == 1) ? coarse_tile_e1[SK*6 +: 6] : coarse_tile_e2[SK*6 +: 6];
			wire qte_er = r_tre_r[gsa] && r_tce_r[gsa];
			wire qte_ec = r_tre_r[24 + gsa] && r_tce_r[24 + gsa];
			wire cce_er = ((st_er_sl[gsa] == S_TILE_WAIT) && coarse_tile_valid_b[EK]) ||
				((st_er_sl[gsa] == S_STEP) && qte_er && !cur_last_r[gsa] && coarse_tile_valid_b[EK]);
			wire cce_ec = ((st_ec_sl[gsa] == S_TILE_WAIT) && coarse_tile_valid_b[3 + EK]) ||
				((st_ec_sl[gsa] == S_STEP) && qte_ec && !cur_last_r[24 + gsa] && coarse_tile_valid_b[3 + EK]);
			wire seq_er = (st_er_sl[gsa] == S_SEQ) && (COARSE_SCAN == 0);
			wire seq_ec = (st_ec_sl[gsa] == S_SEQ) && (COARSE_SCAN == 0);
			wire sr_er  = (st_er_sl[gsa] == S_STEP) && !qte_er && r_tre_r[gsa];
			wire sr_ec  = (st_ec_sl[gsa] == S_STEP) && !qte_ec && r_tre_r[24 + gsa];
			wire sc_ec  = (st_ec_sl[gsa] == S_STEP) && !qte_ec && !r_tre_r[24 + gsa];
			wire we_er_s = seq_er || cce_er || sr_er;
			wire we_ec_s = seq_ec || cce_ec || sr_ec || sc_ec;
			always @(posedge clk) begin
				if (we_er_s) er[EK][SK*6 +: 6] <= sr_er ? r_er_next[EK][SK*6 +: 6] :
					cce_er ? in_ce_s : er_direct_init[EK][SK*6 +: 6];
				if (we_ec_s) ec[EK][SK*6 +: 6] <= sc_ec ? r_ec_next[EK][SK*6 +: 6] :
					sr_ec ? r_er_next[EK][SK*6 +: 6] :
					cce_ec ? in_ce_s : er_direct_init[EK][SK*6 +: 6];
			end
		end
	endgenerate

	always @(posedge clk) begin
		if (r_st_idle_sp_b[4])  bx0 <= sp_tri[303:288];
		if (r_st_idle_sp_b[5])  by0 <= sp_tri[319:304];
		if (r_st_idle_sp_b[6])  bx1 <= sp_tri[335:320];
		if (r_st_idle_sp_b[7])  by1 <= sp_tri[351:336];
		if (r_st_idle_sp_b[8])  az[15:0]  <= sp_tri[367:352];
		if (r_st_idle_sp_b[9])  az[31:16] <= sp_tri[383:368];
		if (r_st_idle_sp_b[10]) bz[15:0]  <= sp_tri[399:384];
		if (r_st_idle_sp_b[11]) bz[31:16] <= sp_tri[415:400];
		if (r_st_idle_sp_b[12]) cz[15:0]  <= sp_tri[431:416];
		if (r_st_idle_sp_b[13]) cz[31:16] <= sp_tri[447:432];
	end

	always @(posedge clk or negedge sc_rst_n_l2[31]) begin
		if (!sc_rst_n_l2[31]) begin
			cur_tx <= 16'd0;
			cur_ty <= 16'd0;
			`SET_TRIV(1'b0)
			cur_last_tile <= 1'b0;
			cur_last_r <= 88'd0;
			seq <= 16'd0;
			r_esamp_sign <= 48'd0;
			r_quad_cov_ms4 <= 4'd0; r_quad_cov_ms4_b <= 4'd0; r_quad_cov_ms4_c <= 4'd0; r_quad_cov_ms4_d <= 4'd0; r_quad_cov_ms4_e <= 4'd0; r_quad_cov_ms4_f <= 4'd0;
			r_w_empty_lve <= 1'b1; r_w_empty_lve_b <= 1'b1; r_w_empty_lve_c <= 1'b1; r_w_empty_lve_d <= 1'b1; r_w_empty_lve_e <= 1'b1; r_w_empty_lve_f <= 1'b1;
		end else begin
			if (st_ctl[3] == S_SEQ) seq <= sq_seq;
			if (st_eval_sl[0] == S_EVAL1) r_esamp_sign[15:0]  <= esamp_sign[15:0];
			if (st_eval_sl[1] == S_EVAL1) r_esamp_sign[31:16] <= esamp_sign[31:16];
			if (st_eval_sl[2] == S_EVAL1) r_esamp_sign[47:32] <= esamp_sign[47:32];
			if (st_eval_sl[3] == S_EVAL2) begin
				r_quad_cov_ms4   <= quad_cov_asic;
				r_quad_cov_ms4_b <= quad_cov_asic;
				r_w_empty_lve    <= w_empty_edge_lve;
				r_w_empty_lve_b  <= w_empty_edge_lve;
			end
			if (st_eval_sl[4] == S_EVAL2) begin
				r_quad_cov_ms4_c <= quad_cov_asic;
				r_quad_cov_ms4_d <= quad_cov_asic;
				r_w_empty_lve_c  <= w_empty_edge_lve;
				r_w_empty_lve_d  <= w_empty_edge_lve;
			end
			if (st_eval_sl[5] == S_EVAL2) begin
				r_quad_cov_ms4_e <= quad_cov_asic;
				r_quad_cov_ms4_f <= quad_cov_asic;
				r_w_empty_lve_e  <= w_empty_edge_lve;
				r_w_empty_lve_f  <= w_empty_edge_lve;
			end

			if ((st_ctl[4] == S_SEQ) && (COARSE_SCAN == 0)) begin
				cur_tx[7:0] <= {bx0[7:1], 1'b0};
			end else if (((st_ctl[4] == S_TILE_WAIT) && coarse_tile_valid_b[10]) ||
			             ((st_ctl[4] == S_STEP) && r_tre_r[51] && r_tce_r[51] && !cur_last_r[51] && coarse_tile_valid_b[10])) begin
				cur_tx[7:0] <= coarse_tile_x[7:0];
			end

			if ((st_ctl[7] == S_SEQ) && (COARSE_SCAN == 0)) begin
				cur_tx[15:8] <= bx0[15:8];
			end else if (((st_ctl[7] == S_TILE_WAIT) && coarse_tile_valid_b[10]) ||
			             ((st_ctl[7] == S_STEP) && r_tre_r[93] && r_tce_r[93] && !cur_last_r[49] && coarse_tile_valid_b[10])) begin
				cur_tx[15:8] <= coarse_tile_x[15:8];
			end

			if ((st_ctl[8] == S_SEQ) && (COARSE_SCAN == 0)) begin
				cur_ty[7:0] <= {by0[7:1], 1'b0};
			end else if (((st_ctl[8] == S_TILE_WAIT) && coarse_tile_valid_b[11]) ||
			             ((st_ctl[8] == S_STEP) && r_tre_r[52] && r_tce_r[52] && !cur_last_r[52] && coarse_tile_valid_b[11])) begin
				cur_ty[7:0] <= coarse_tile_y[7:0];
			end

			if ((st_ctl[11] == S_SEQ) && (COARSE_SCAN == 0)) begin
				cur_ty[15:8] <= by0[15:8];
			end else if (((st_ctl[11] == S_TILE_WAIT) && coarse_tile_valid_b[11]) ||
			             ((st_ctl[11] == S_STEP) && r_tre_r[94] && r_tce_r[94] && !cur_last_r[50] && coarse_tile_valid_b[11])) begin
				cur_ty[15:8] <= coarse_tile_y[15:8];
			end

			if ((st_ctl[9] == S_SEQ) && (COARSE_SCAN == 0)) begin
				cur_last_r[9:0] <= 10'h3FF;
			end else if (((st_ctl[9] == S_TILE_WAIT) && coarse_tile_valid_b[12]) ||
			             ((st_ctl[9] == S_STEP) && r_tre_r[80] && r_tce_r[80] && !cur_last_r[53] && coarse_tile_valid_b[12])) begin
				cur_last_r[9:0] <= {10{coarse_tile_last}};
			end

			if ((st_ctl[10] == S_SEQ) && (COARSE_SCAN == 0)) begin
				`SET_TRIV(1'b0)
				cur_last_tile <= 1'b1;
			end else if (((st_ctl[10] == S_TILE_WAIT) && coarse_tile_valid_b[15]) ||
			             ((st_ctl[10] == S_STEP) && r_tre_r[81] && r_tce_r[81] && !cur_last_r[75] && coarse_tile_valid_b[15])) begin
				`SET_TRIV(coarse_tile_trivial)
				cur_last_tile <= coarse_tile_last;
			end

			if ((st_ctl[2] == S_SEQ) && (COARSE_SCAN == 0)) begin
				cur_last_r[17:10] <= 8'hFF;
			end else if (((st_ctl[2] == S_TILE_WAIT) && coarse_tile_valid_b[13]) ||
			             ((st_ctl[2] == S_STEP) && r_tre_r[82] && r_tce_r[82] && !cur_last_r[54] && coarse_tile_valid_b[13])) begin
				cur_last_r[17:10] <= {{3{coarse_tile_last_b[0]}}, {5{coarse_tile_last}}};
			end

			if ((st_ctl[15] == S_SEQ) && (COARSE_SCAN == 0)) begin
				cur_last_r[25:18] <= 8'hFF;
			end else if (((st_ctl[15] == S_TILE_WAIT) && coarse_tile_valid_b[10]) ||
			             ((st_ctl[15] == S_STEP) && r_tre_r[83] && r_tce_r[83] && !cur_last_r[76] && coarse_tile_valid_b[10])) begin
				cur_last_r[25:18] <= {8{coarse_tile_last_b[0]}};
			end

			if ((st_ctl[16] == S_SEQ) && (COARSE_SCAN == 0)) begin
				cur_last_r[33:26] <= 8'hFF;
			end else if (((st_ctl[16] == S_TILE_WAIT) && coarse_tile_valid_b[14]) ||
			             ((st_ctl[16] == S_STEP) && r_tre_r[84] && r_tce_r[84] && !cur_last_r[55] && coarse_tile_valid_b[14])) begin
				cur_last_r[33:26] <= {{3{coarse_tile_last_b[1]}}, {5{coarse_tile_last_b[0]}}};
			end

			if ((st_ctl[14] == S_SEQ) && (COARSE_SCAN == 0)) begin
				cur_last_r[41:34] <= 8'hFF;
			end else if (((st_ctl[14] == S_TILE_WAIT) && coarse_tile_valid_b[11]) ||
			             ((st_ctl[14] == S_STEP) && r_tre_r[85] && r_tce_r[85] && !cur_last_r[77] && coarse_tile_valid_b[11])) begin
				cur_last_r[41:34] <= {8{coarse_tile_last_b[1]}};
			end

			if ((st_ctl[17] == S_SEQ) && (COARSE_SCAN == 0)) begin
				cur_last_r[49:42] <= 8'hFF;
			end else if (((st_ctl[17] == S_TILE_WAIT) && coarse_tile_valid) ||
			             ((st_ctl[17] == S_STEP) && r_tre_r[86] && r_tce_r[86] && !cur_last_r[73] && coarse_tile_valid)) begin
				cur_last_r[49:42] <= {{3{coarse_tile_last_b[2]}}, {5{coarse_tile_last_b[1]}}};
			end

			if ((st_ctl[13] == S_SEQ) && (COARSE_SCAN == 0)) begin
				cur_last_r[57:50] <= 8'hFF;
			end else if (((st_ctl[13] == S_TILE_WAIT) && coarse_tile_valid_b[12]) ||
			             ((st_ctl[13] == S_STEP) && r_tre_r[87] && r_tce_r[87] && !cur_last_r[78] && coarse_tile_valid_b[12])) begin
				cur_last_r[57:50] <= {8{coarse_tile_last_b[2]}};
			end

			if ((st_ctl[18] == S_SEQ) && (COARSE_SCAN == 0)) begin
				cur_last_r[64:58] <= 7'h7F;
			end else if (((st_ctl[18] == S_TILE_WAIT) && coarse_tile_valid_b[22]) ||
			             ((st_ctl[18] == S_STEP) && r_tre_r[88] && r_tce_r[88] && !cur_last_r[74] && coarse_tile_valid_b[22])) begin
				cur_last_r[64:58] <= {7{coarse_tile_last_b[3]}};
			end

			if ((st_ctl[12] == S_SEQ) && (COARSE_SCAN == 0)) begin
				cur_last_r[71:65] <= 7'h7F;
			end else if (((st_ctl[12] == S_TILE_WAIT) && coarse_tile_valid_b[22]) ||
			             ((st_ctl[12] == S_STEP) && r_tre_r[89] && r_tce_r[89] && !cur_last_r[79] && coarse_tile_valid_b[22])) begin
				cur_last_r[71:65] <= {7{coarse_tile_last_b[3]}};
			end

			if ((st_ctl[21] == S_SEQ) && (COARSE_SCAN == 0)) begin
				cur_last_r[79:72] <= 8'hFF;
			end else if (((st_ctl[21] == S_TILE_WAIT) && coarse_tile_valid_b[23]) ||
			             ((st_ctl[21] == S_STEP) && r_tre_r[90] && r_tce_r[90] && !cur_last_r[72] && coarse_tile_valid_b[23])) begin
				cur_last_r[79:72] <= {8{coarse_tile_last_b[4]}};
			end

			if ((st_ctl[28] == S_SEQ) && (COARSE_SCAN == 0)) begin
				cur_last_r[87:80] <= 8'hFF;
			end else if (((st_ctl[28] == S_TILE_WAIT) && coarse_tile_valid_b[23]) ||
			             ((st_ctl[28] == S_STEP) && r_tre_r[91] && r_tce_r[91] && !cur_last_r[73] && coarse_tile_valid_b[23])) begin
				cur_last_r[87:80] <= {8{coarse_tile_last_b[4]}};
			end
		end
	end

	genvar gex;
	generate
		for (gex = 0; gex < 3; gex = gex + 1) begin : g_enx_asic
			always @(posedge clk) begin
				if (r_st_walk_enx[gex])     r_ec_next[gex][15:0]  <= ec_lo_w[gex][15:0];
				if (r_st_walk_enx[3 + gex]) r_er_next[gex][15:0]  <= er_lo_w[gex][15:0];
				if (r_st_walk_enx[6 + gex]) begin
					r_ec_next[gex][23:16] <= ec_lo_w[gex][23:16];
					r_er_next[gex][23:16] <= er_lo_w[gex][23:16];
				end
				if (r_st_samp_enx[gex])     r_ec_next[gex][39:24] <= ec_hi_w[gex][15:0];
				if (r_st_samp_enx[3 + gex]) r_er_next[gex][39:24] <= er_hi_w[gex][15:0];
				if (r_st_samp_enx[6 + gex]) begin
					r_ec_next[gex][47:40] <= ec_hi_w[gex][23:16];
					r_er_next[gex][47:40] <= er_hi_w[gex][23:16];
				end
			end
		end
	endgenerate
	always @(posedge clk) begin
		if (st_ctl[6] == S_WALK) begin
			r_ec_c24 <= ec_c24_w;
			r_er_c24 <= er_c24_w;
		end
	end

	always @(posedge clk) begin
		if ((st_z_s[0] == S_Z) && zc_oh_arr[0][0]) r_dx0[15:0] <= dx0_comb[15:0];
		if ((st_z_s[1] == S_Z) && zc_oh_arr[1][0]) begin r_dx0[16] <= dx0_comb[16]; r_dy0[14:0] <= dy0_comb[14:0]; end
		if ((st_z_s[2] == S_Z) && zc_oh_arr[2][0]) begin r_dy0[16:15] <= dy0_comb[16:15]; r_dx1[13:0] <= dx1_comb[13:0]; end
		if ((st_z_s[3] == S_Z) && zc_oh_arr[3][0]) begin r_dx1[16:14] <= dx1_comb[16:14]; r_dy1[12:0] <= dy1_comb[12:0]; end
		if ((st_z_s[4] == S_Z) && zc_oh_arr[4][0]) r_dy1[16:13] <= dy1_comb[16:13];

		if ((st_z_s[4] == S_Z) && zc_oh_arr[0][1]) begin
			{r_z_is0_0, r_z_lz0_a}          <= lzc_dx0;
			{r_z_is0_0_b_unused, r_z_lz0_b} <= lzc_dx0;
		end
		if ((st_z_s[5] == S_Z) && zc_oh_arr[1][1]) begin
			{r_z_is0_0_hi, r_z_lz0_exp}     <= lzc_dx0;
			r_z_is0_0_e_unused              <= lzc_dx0[5];
			r_z_is0_1                       <= lzc_dy0[5];
			r_z_lz1                         <= lzc_dy0[4:0];
		end
		if ((st_z_s[6] == S_Z) && zc_oh_arr[2][1]) begin
			r_z_lz1_b    <= lzc_dy0[4:0];
			r_z_lz1_exp  <= lzc_dy0[4:0];
			r_z_is0_1_hi <= lzc_dy0[5];
		end
		if ((st_z_s[7] == S_Z) && zc_oh_arr[3][1]) begin
			{r_z_is0_2, r_z_lz2} <= lzc_dx1;
			r_z_lz2_b            <= lzc_dx1[4:0];
		end
		if ((st_z_s[8] == S_Z) && zc_oh_arr[4][1]) begin
			r_z_lz2_exp          <= lzc_dx1[4:0];
			r_z_is0_2_hi         <= lzc_dx1[5];
			{r_z_is0_3, r_z_lz3} <= lzc_dy1;
		end
		if ((st_z_s[9] == S_Z) && zc_oh_arr[5][1]) begin
			r_z_lz3_b    <= lzc_dy1[4:0];
			r_z_lz3_exp  <= lzc_dy1[4:0];
			r_z_is0_3_hi <= lzc_dy1[5];
		end

		if ((st_z_s[0] == S_Z) && zc_oh_arr[0][2]) r_fdx0[15:0]  <= f_dx0_comb[15:0];
		if ((st_z_s[1] == S_Z) && zc_oh_arr[1][2]) r_fdx0[31:16] <= f_dx0_comb[31:16];
		if ((st_z_s[2] == S_Z) && zc_oh_arr[2][2]) r_fdy0[15:0]  <= f_dy0_comb[15:0];
		if ((st_z_s[3] == S_Z) && zc_oh_arr[3][2]) r_fdy0[31:16] <= f_dy0_comb[31:16];
		if ((st_z_s[4] == S_Z) && zc_oh_arr[4][2]) r_fdx1[15:0]  <= f_dx1_comb[15:0];
		if ((st_z_s[5] == S_Z) && zc_oh_arr[5][2]) r_fdx1[31:16] <= f_dx1_comb[31:16];
		if ((st_z_s[6] == S_Z) && zc_oh_arr[6][2]) r_fdy1[15:0]  <= f_dy1_comb[15:0];
		if ((st_z_s[7] == S_Z) && zc_oh_arr[7][2]) r_fdy1[31:16] <= f_dy1_comb[31:16];

		if ((st_z_s[0] == S_Z) && zc_oh_arr[0][7])  t1_0[15:0]  <= fm_r[15:0];
		if ((st_z_s[1] == S_Z) && zc_oh_arr[1][7])  t1_0[31:16] <= fm_r[31:16];
		if ((st_z_s[2] == S_Z) && zc_oh_arr[2][8])  t1_1[15:0]  <= fm_r[15:0];
		if ((st_z_s[3] == S_Z) && zc_oh_arr[3][8])  t1_1[31:16] <= fm_r[31:16];
		if ((st_z_s[4] == S_Z) && zc_oh_arr[4][9])  t1_2[15:0]  <= fm_r[15:0];
		if ((st_z_s[5] == S_Z) && zc_oh_arr[5][9])  t1_2[31:16] <= fm_r[31:16];
		if ((st_z_s[6] == S_Z) && zc_oh_arr[6][10]) t1_3[15:0]  <= fm_r[15:0];
		if ((st_z_s[7] == S_Z) && zc_oh_arr[7][10]) t1_3[31:16] <= fm_r[31:16];
	end

	genvar gzv;
	generate
		for (gzv = 0; gzv < 8; gzv = gzv + 1) begin : g_zv_asic
			wire zv_clr_s = (st_z_s[gzv] == S_Z) && zc_oh_arr[5 + gzv][0];
			wire zv_we_s  = (st_z_s[gzv] == S_Z) && zmask[gzv / 2] && zc_oh_arr[gzv][21 + (gzv / 2)];
			always @(posedge clk) begin
				if (zv_clr_s)     zv[gzv * 16 +: 16] <= 16'd0;
				else if (zv_we_s) zv[gzv * 16 +: 16] <= ((gzv % 2) == 0) ? zcl[15:0] : zcl[31:16];
			end
		end
	endgenerate

	wire unused_ok = &{1'b0, st_wdata[31:4], sp_last, fm_o, fa_o,
		sp_tri[767:765], sp_tri[735:448], qx1[16], qy1[16], qx2[16], qy2[16],
		HAS_SU != 0, coarse_tri_ready, cur_last_tile, eb_cov_unused,
		esamp_carry_unused, esamp_unused, lve_carry_unused, qstep_carry_unused, tend_carry_unused,
		dxy_carry_unused, r_zl_co_unused, ab8_carry_unused, ed_carry_unused, inb_d_unused, tre_d_unused,
		hiz_cull, hiz_rd_zmax, coarse_tri_valid, coarse_tile_ready, cur_ty, cov_op, cov_oq, cov_op_b, cov_oq_b,
		exp_z_bo_u,
		lve_comb, lve_lo_w, lve_hi_w, ec_n[0], ec_n[1], ec_n[2], er_n[0], er_n[1], er_n[2],
		ec_lo_w[0], ec_lo_w[1], ec_lo_w[2], er_lo_w[0], er_lo_w[1], er_lo_w[2],
		ec_hi_w[0], ec_hi_w[1], ec_hi_w[2], er_hi_w[0], er_hi_w[1], er_hi_w[2],
		ec_c24_w, er_c24_w,
		r_z_is0_0_b_unused, r_z_is0_0_e_unused};
	wire unused_next = &{1'b0, r_ec_next[0], r_ec_next[1], r_ec_next[2],
		r_er_next[0], r_er_next[1], r_er_next[2], r_ec_c24, r_er_c24, r_lve_c24};
endmodule

module atg_rx_scan #(
	parameter HAS_SU = 1,
	parameter ENABLE_MSAA = `ATG_RX_DEFAULT_ENABLE_MSAA,
	parameter MSAA_SAMPLES = `ATG_RX_DEFAULT_MSAA_SAMPLES,
	parameter ENABLE_EARLY_Z = `ATG_RX_DEFAULT_ENABLE_EARLY_Z,
	parameter COARSE_SCAN = `ATG_RX_DEFAULT_COARSE_SCAN
) (
	input wire clk,
	input wire rst_n,
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire sess_abort,
	input wire sp_valid,
	output wire sp_ready,
	input wire [767:0] sp_tri,
	input wire sp_last,
	output wire pt_free,
	output wire [7:0] pt_free_idx,
	output wire fq_valid,
	input wire fq_ready,
	output wire [31:0] fq_xy,
	output wire [15:0] fq_scov,
	output wire [3:0] fq_ccov,
	output wire fq_end,
	input wire f_busy,
	output wire dx_valid,
	input wire dx_ready,
	output wire [15:0] dx_seq,
	output wire [31:0] dx_xy,
	output wire [3:0] dx_mask,
	output wire [127:0] dx_depth,
	output wire dx_last,
	output wire sq_req,
	input wire [15:0] sq_seq,
	output wire busy
);
	wire [27:0] unused_spr_v;
	wire [15:0] unused_fqv_v;
	wire [19:0] unused_fqe_v;
	atg_rx_scan_asic #(
		.HAS_SU(HAS_SU),
		.ENABLE_MSAA(ENABLE_MSAA),
		.MSAA_SAMPLES(MSAA_SAMPLES),
		.ENABLE_EARLY_Z(ENABLE_EARLY_Z),
		.COARSE_SCAN(COARSE_SCAN)
	) u_scan (
		.clk(clk), .rst_n(rst_n),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata), .sess_abort(sess_abort),
		.sp_valid_v({18{sp_valid}}), .fq_ready_v({7{fq_ready}}), .f_busy_v({7{f_busy}}),
		.dx_ready_v({10{dx_ready}}),
		.sp_sgn_ab8_v({sp_tri[239], sp_tri[215], sp_tri[143], sp_tri[119], sp_tri[47], sp_tri[23]}),
		.sp_sgn_crs_v({{4{sp_tri[239]}}, {4{sp_tri[215]}}, {4{sp_tri[143]}}, {4{sp_tri[119]}}, {4{sp_tri[47]}}, {4{sp_tri[23]}}}),
		.sp_ready_v(unused_spr_v), .fq_valid_v(unused_fqv_v), .fq_end_v(unused_fqe_v),
		.sp_ready(sp_ready), .sp_tri(sp_tri), .sp_last(sp_last),
		.pt_free(pt_free), .pt_free_idx(pt_free_idx),
		.fq_valid(fq_valid), .fq_xy(fq_xy), .fq_scov(fq_scov),
		.fq_ccov(fq_ccov), .fq_end(fq_end),
		.dx_valid(dx_valid), .dx_seq(dx_seq), .dx_xy(dx_xy),
		.dx_mask(dx_mask), .dx_depth(dx_depth), .dx_last(dx_last),
		.sq_req(sq_req), .sq_seq(sq_seq), .busy(busy)
	);
	wire unused_wrap = &{1'b0, unused_spr_v, unused_fqv_v, unused_fqe_v};
endmodule

`default_nettype wire
