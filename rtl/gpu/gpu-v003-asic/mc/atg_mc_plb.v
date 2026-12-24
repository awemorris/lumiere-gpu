/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_plb: the protection lookaside buffer of session protection
 * (spec/gpu/mc/atg_mc_plb.md): PLB lines of the protection table, fully
 * associative, filled round-robin.  A line holds LINE_BYTES table bytes,
 * one per granule: the line of tag t covers the granules
 * [g0 + t * LINE_BYTES, + LINE_BYTES).
 *
 * Lookup (2-cycle ASIC SRAM pipeline): input reg (s0) -> tag match +
 * byte extraction reg (s1) -> hit, byte_data, data.
 * Fill (1-cycle registered write): fill_s0 registers fill/fill_data_en/
 * fill_tag/fill_data and writes into the next round-robin line.
 * Invalidation (2-cycle pipeline): inv_s0 registers inv_valid/inv_g/inv_n/
 * w_tag, computes ie/is_l/gs in s0->s1, compares in s1->out (w_inv, pl_v).
 * rst_n, flush and !en drop every line.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_plb #(
	parameter PLB = 4,
	parameter PLB_W = 2,	/* clog2(PLB) */
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter GW = 20,	/* granule number bits */
	parameter TAGW = 15	/* GW - LINE_SHIFT */
) (
	input wire clk,
	input wire rst_n,
	input wire flush,
	input wire en,

	input wire [GW-1:0] g0,
	input wire [TAGW-1:0] tag,
	input wire [LINE_SHIFT-1:0] byte_idx,
	output wire hit,
	output wire [LINE_BYTES*8-1:0] data,
	output wire [7:0] byte_data,

	input wire fill,
	input wire fill_data_en,
	input wire [TAGW-1:0] fill_tag,
	input wire [LINE_BYTES*8-1:0] fill_data,

	input wire inv_valid,
	input wire [GW-1:0] inv_g,
	input wire [31:0] inv_n,
	input wire [TAGW-1:0] w_tag,
	output wire w_inv
);
	localparam LB = LINE_BYTES * 8;
	localparam integer WPL = LINE_BYTES / 4;
	localparam integer WW  = LINE_SHIFT - 2;

	reg [PLB-1:0] pl_v;
	reg [PLB*TAGW-1:0] pl_tag;
	reg [PLB*LB-1:0] pl_data;
	wire [PLB-1:0] pl_inv;

	/* clr_en (flush || !en) drives <= 16 FFs total across control paths */
	wire clr_en = flush || !en;
	(* keep = "true" *) wire clr_en_f0 = flush || !en;
	(* keep = "true" *) wire clr_en_f1 = flush || !en;
	(* keep = "true" *) wire clr_en_f2 = flush || !en;
	(* keep = "true" *) wire clr_en_f3 = flush || !en;
	(* keep = "true" *) wire clr_en_f4 = flush || !en;
	(* keep = "true" *) wire clr_en_f5 = flush || !en;

	/* 2-level registered reset tree for rr_hot_sl & control FFs (supports 32B & 64B, FO <= 12). */
	(* keep = "true", equivalent_register_removal = "no" *)
	reg [3:0]  rst_s0_q;
	(* keep = "true", equivalent_register_removal = "no" *)
	reg [23:0] rst_s1_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rst_s0_q <= 4'd0;
		else
			rst_s0_q <= 4'hF;
	end
	genvar gr_p;
	generate
		for (gr_p = 0; gr_p < 24; gr_p = gr_p + 1) begin : g_rst_s1
			wire rst_p0 = rst_s0_q[gr_p / 6];
			always @(posedge clk or negedge rst_p0) begin
				if (!rst_p0)
					rst_s1_q[gr_p] <= 1'b0;
				else
					rst_s1_q[gr_p] <= 1'b1;
			end
		end
	endgenerate
	wire rst_ctl_q = rst_s1_q[23];

	/* ------------------------------------------------ 2-cycle lookup */

	localparam integer DATA_SL_W = 8;
	localparam integer N_DATA_SL = LB / DATA_SL_W;
	localparam integer DSL_GRP_SZ = 8;
	localparam integer N_DSL_GRP = (N_DATA_SL + DSL_GRP_SZ - 1) / DSL_GRP_SZ;

	(* keep = "true", dont_touch = "true" *)
	reg [PLB*TAGW-1:0]      lk_tag_r;
	(* keep = "true", dont_touch = "true" *)
	reg [N_DSL_GRP*TAGW-1:0] lk_tag_dsl_r;
	(* keep = "true", dont_touch = "true" *)
	reg [PLB*2-1:0]         lk_blo_lo_r;
	(* keep = "true", dont_touch = "true" *)
	reg [PLB*2-1:0]         lk_blo_hi_r;
	(* keep = "true", dont_touch = "true" *)
	reg [PLB*WPL-1:0]       lk_dec_lo_r;
	(* keep = "true", dont_touch = "true" *)
	reg [PLB*WPL-1:0]       lk_dec_hi_r;

	reg [WPL-1:0] bidx_dec;
	integer id;
	always @(*) begin
		for (id = 0; id < WPL; id = id + 1)
			bidx_dec[id] = (byte_idx[LINE_SHIFT-1:2] == id[WW-1:0]);
	end

	always @(posedge clk) begin
		lk_tag_r     <= {PLB{tag}};
		lk_tag_dsl_r <= {N_DSL_GRP{tag}};
		lk_blo_lo_r  <= {PLB{byte_idx[1:0]}};
		lk_blo_hi_r  <= {PLB{byte_idx[1:0]}};
		lk_dec_lo_r  <= {PLB{bidx_dec}};
		lk_dec_hi_r  <= {PLB{bidx_dec}};
	end

	wire [PLB-1:0] pl_match_c;
	reg  [PLB-1:0] pl_match_r;
	reg  [PLB*8-1:0] way_byte_r;

	/* Sliced match registers for full-line data output (<= 8 bits per slice) */
	(* keep = "true", dont_touch = "true" *)
	reg [N_DATA_SL*PLB-1:0] pl_match_dsl_r;

	wire [N_DSL_GRP*PLB-1:0] dsl_m_grp;
	genvar gm, gw_w, gdg, gds;
	generate
		for (gm = 0; gm < PLB; gm = gm + 1) begin : g_match
			wire [LB-1:0]   pl_line_w = pl_data[gm*LB +: LB];
			wire [TAGW-1:0] lk_t_w    = lk_tag_r[gm*TAGW +: TAGW];
			assign pl_match_c[gm] = pl_v[gm] && (pl_tag[gm*TAGW +: TAGW] == lk_t_w);

			wire [WPL-1:0] d_lo = lk_dec_lo_r[gm*WPL +: WPL];
			wire [WPL-1:0] d_hi = lk_dec_hi_r[gm*WPL +: WPL];
			wire [15:0] word_lo, word_hi;
			if (WPL == 16) begin : g_w16
				wire [15:0] wl_p [0:15];
				wire [15:0] wh_p [0:15];
				wire [15:0] wl_8 [0:7];
				wire [15:0] wh_8 [0:7];
				wire [15:0] wl_4 [0:3];
				wire [15:0] wh_4 [0:3];
				wire [15:0] wl_2 [0:1];
				wire [15:0] wh_2 [0:1];
				genvar gwk;
				for (gwk = 0; gwk < 16; gwk = gwk + 1) begin : g_m0
					assign wl_p[gwk] = {16{d_lo[gwk]}} & pl_line_w[gwk*32 +: 16];
					assign wh_p[gwk] = {16{d_hi[gwk]}} & pl_line_w[gwk*32+16 +: 16];
				end
				for (gwk = 0; gwk < 8; gwk = gwk + 1) begin : g_m1
					assign wl_8[gwk] = wl_p[2*gwk] | wl_p[2*gwk+1];
					assign wh_8[gwk] = wh_p[2*gwk] | wh_p[2*gwk+1];
				end
				for (gwk = 0; gwk < 4; gwk = gwk + 1) begin : g_m2
					assign wl_4[gwk] = wl_8[2*gwk] | wl_8[2*gwk+1];
					assign wh_4[gwk] = wh_8[2*gwk] | wh_8[2*gwk+1];
				end
				for (gwk = 0; gwk < 2; gwk = gwk + 1) begin : g_m3
					assign wl_2[gwk] = wl_4[2*gwk] | wl_4[2*gwk+1];
					assign wh_2[gwk] = wh_4[2*gwk] | wh_4[2*gwk+1];
				end
				assign word_lo = wl_2[0] | wl_2[1];
				assign word_hi = wh_2[0] | wh_2[1];
			end else if (WPL == 8) begin : g_w8
				wire [15:0] wl_p [0:7];
				wire [15:0] wh_p [0:7];
				wire [15:0] wl_4 [0:3];
				wire [15:0] wh_4 [0:3];
				wire [15:0] wl_2 [0:1];
				wire [15:0] wh_2 [0:1];
				genvar gwk;
				for (gwk = 0; gwk < 8; gwk = gwk + 1) begin : g_m0
					assign wl_p[gwk] = {16{d_lo[gwk]}} & pl_line_w[gwk*32 +: 16];
					assign wh_p[gwk] = {16{d_hi[gwk]}} & pl_line_w[gwk*32+16 +: 16];
				end
				for (gwk = 0; gwk < 4; gwk = gwk + 1) begin : g_m1
					assign wl_4[gwk] = wl_p[2*gwk] | wl_p[2*gwk+1];
					assign wh_4[gwk] = wh_p[2*gwk] | wh_p[2*gwk+1];
				end
				for (gwk = 0; gwk < 2; gwk = gwk + 1) begin : g_m2
					assign wl_2[gwk] = wl_4[2*gwk] | wl_4[2*gwk+1];
					assign wh_2[gwk] = wh_4[2*gwk] | wh_4[2*gwk+1];
				end
				assign word_lo = wl_2[0] | wl_2[1];
				assign word_hi = wh_2[0] | wh_2[1];
			end else begin : g_wgen
				reg [15:0] wlo_r, whi_r;
				integer kw;
				always @(*) begin
					wlo_r = 16'd0;
					whi_r = 16'd0;
					for (kw = 0; kw < WPL; kw = kw + 1) begin
						if (d_lo[kw])
							wlo_r = wlo_r | pl_line_w[kw*32 +: 16];
						if (d_hi[kw])
							whi_r = whi_r | pl_line_w[kw*32+16 +: 16];
					end
				end
				assign word_lo = wlo_r;
				assign word_hi = whi_r;
			end
			wire [31:0] way_word = {word_hi, word_lo};
			wire [1:0]  blo_lo = lk_blo_lo_r[gm*2 +: 2];
			wire [1:0]  blo_hi = lk_blo_hi_r[gm*2 +: 2];
			wire [7:0]  w_lo_pick = way_word[{blo_lo, 3'b000} +: 8];
			wire [7:0]  w_hi_pick = way_word[{blo_hi, 3'b000} +: 8];
			wire [7:0]  way_byte_c = {w_hi_pick[7:4], w_lo_pick[3:0]};

			always @(posedge clk) begin
				pl_match_r[gm] <= pl_match_c[gm];
				way_byte_r[gm*8 +: 8] <= way_byte_c;
			end
		end

		for (gdg = 0; gdg < N_DSL_GRP; gdg = gdg + 1) begin : g_dsl_grp
			for (gw_w = 0; gw_w < PLB; gw_w = gw_w + 1) begin : g_dm
				assign dsl_m_grp[gdg*PLB + gw_w] = pl_v[gw_w] &&
					(pl_tag[gw_w*TAGW +: TAGW] == lk_tag_dsl_r[gdg*TAGW +: TAGW]);
			end
			for (gds = 0; gds < DSL_GRP_SZ; gds = gds + 1) begin : g_data_sl
				localparam integer SL = gdg * DSL_GRP_SZ + gds;
				if (SL < N_DATA_SL) begin : g_act
					always @(posedge clk) begin
						pl_match_dsl_r[SL*PLB +: PLB] <= dsl_m_grp[gdg*PLB +: PLB];
					end
					reg [DATA_SL_W-1:0] d_or;
					integer kd;
					always @(*) begin
						d_or = {DATA_SL_W{1'b0}};
						for (kd = 0; kd < PLB; kd = kd + 1) begin
							if (pl_match_dsl_r[SL*PLB + kd])
								d_or = d_or | pl_data[kd*LB + SL*DATA_SL_W +: DATA_SL_W];
						end
					end
					assign data[SL*DATA_SL_W +: DATA_SL_W] = d_or;
				end
			end
		end
	endgenerate

	assign hit = |pl_match_r;

	reg [7:0] byte_or;
	integer kb;
	always @(*) begin
		byte_or = 8'd0;
		for (kb = 0; kb < PLB; kb = kb + 1) begin
			if (pl_match_r[kb])
				byte_or = byte_or | way_byte_r[kb*8 +: 8];
		end
	end
	assign byte_data = byte_or;

	/* ---------------------------------------------- 2-cycle invalidation */

	localparam integer N_INV_REP = (PLB + 1) * 2 + 1;
	(* keep = "true", dont_touch = "true" *)
	reg [N_INV_REP-1:0] inv_v_s0;
	reg [GW-1:0] inv_g_s0;
	reg [31:0] inv_n_s0;
	reg [TAGW-1:0] w_tag_s0;

	always @(posedge clk or negedge rst_ctl_q) begin
		if (!rst_ctl_q)
			inv_v_s0 <= {N_INV_REP{1'b0}};
		else
			inv_v_s0[0] <= clr_en ? 1'b0 : inv_valid;
	end
	always @(posedge clk) begin
		inv_g_s0 <= inv_g;
		inv_n_s0 <= inv_n;
		w_tag_s0 <= w_tag;
	end

	wire is_small = inv_g_s0[GW-1:LINE_SHIFT] == {TAGW{1'b0}};
	wire inv_n_zero = inv_n_s0 == 32'd0;

	/* Carry-select Kogge-Stone adder for ie_21 = inv_g_s0 + inv_n_s0 (<= 11 cmos3 even at GW=36) */
	wire [63:0] inv_n64 = {32'd0, inv_n_s0};
	wire [GW:0] ie_21;
	wire ie_ov;
	generate
		if (GW < 31) begin : g_ie_narrow
			wire ie_add_co;
			am_add #(.W(GW + 1)) u_ie_add (
				.a({1'b0, inv_g_s0}),
				.b(inv_n64[GW:0]),
				.ci(1'b0),
				.s(ie_21),
				.co(ie_add_co)
			);
			assign ie_ov = (|inv_n_s0[31:GW+1]) || ie_add_co;
		end else if (GW == 31) begin : g_ie_31
			wire ie_add_co;
			am_add #(.W(32)) u_ie_add (
				.a({1'b0, inv_g_s0}),
				.b(inv_n_s0),
				.ci(1'b0),
				.s(ie_21),
				.co(ie_add_co)
			);
			assign ie_ov = ie_add_co;
		end else begin : g_ie_wide
			localparam integer HI_W = GW + 1 - 32;
			wire [15:0] ie_l0, ie_l1_0, ie_l1_1;
			wire ie_l0_co, ie_l1_co0, ie_l1_co1;
			am_add #(.W(16)) u_ie_l0 (
				.a(inv_g_s0[15:0]),
				.b(inv_n_s0[15:0]),
				.ci(1'b0),
				.s(ie_l0),
				.co(ie_l0_co)
			);
			am_add #(.W(16)) u_ie_l1_0 (
				.a(inv_g_s0[31:16]),
				.b(inv_n_s0[31:16]),
				.ci(1'b0),
				.s(ie_l1_0),
				.co(ie_l1_co0)
			);
			am_add #(.W(16)) u_ie_l1_1 (
				.a(inv_g_s0[31:16]),
				.b(inv_n_s0[31:16]),
				.ci(1'b1),
				.s(ie_l1_1),
				.co(ie_l1_co1)
			);
			wire [31:0] ie_lo   = {ie_l0_co ? ie_l1_1 : ie_l1_0, ie_l0};
			wire [HI_W-1:0] ie_hi_0 = {1'b0, inv_g_s0[GW-1:32]};
			wire [HI_W-1:0] ie_hi_1;
			wire ie_hi_co;
			am_add #(.W(HI_W)) u_ie_hi_inc (
				.a(ie_hi_0),
				.b({HI_W{1'b0}}),
				.ci(1'b1),
				.s(ie_hi_1),
				.co(ie_hi_co)
			);
			wire [HI_W-1:0] ie_hi_c0 = ie_l1_co0 ? ie_hi_1 : ie_hi_0;
			wire [HI_W-1:0] ie_hi_c1 = ie_l1_co1 ? ie_hi_1 : ie_hi_0;
			assign ie_21 = {ie_l0_co ? ie_hi_c1 : ie_hi_c0, ie_lo};
			assign ie_ov = ie_hi_co && (ie_l0_co ? ie_l1_co1 : ie_l1_co0);
		end
	endgenerate
	wire unused_inv_n_hi = &{1'b0, inv_n64};

	/* is_l = inv_g_s0 - (1 << LINE_SHIFT): single TAGW subtractor */
	wire [TAGW-1:0] isl_hi;
	wire isl_bo_unused;
	am_sub #(.W(TAGW)) u_isl_sub (
		.a(inv_g_s0[GW-1:LINE_SHIFT]), .b({TAGW{1'b0}}), .bi(1'b1),
		.d(isl_hi), .bo(isl_bo_unused)
	);
	wire [GW-1:0] is_l_20 = {isl_hi, inv_g_s0[LINE_SHIFT-1:0]};

	wire [PLB:0] ov;
	wire [(PLB+1)*TAGW-1:0] ov_tag = {w_tag_s0, pl_tag};

	reg inv_v_r, inv_nz_r, inv_sm_r, ie_ov_r;
	reg [GW:0] ie_21_r;
	reg [GW-1:0] is_l_20_r;
	always @(posedge clk) begin
		inv_v_r   <= clr_en ? 1'b0 : inv_v_s0[0];
		inv_nz_r  <= inv_n_zero;
		inv_sm_r  <= is_small;
		ie_ov_r   <= ie_ov;
		ie_21_r   <= ie_21;
		is_l_20_r <= is_l_20;
	end

	localparam integer C0_W = 5;
	localparam integer C1_W = 5;
	localparam integer C2_W = 5;

	/* Balanced 4-bit unsigned '<' (2-bit + 2-bit tree, <= 4 cmos3) */
	function cmp4_lt;
		input [3:0] a;
		input [3:0] b;
		reg lt_hi, eq_hi, lt_lo;
		begin
			lt_hi   = (!a[3] && b[3]) || ((a[3] == b[3]) && !a[2] && b[2]);
			eq_hi   = (a[3] == b[3]) && (a[2] == b[2]);
			lt_lo   = (!a[1] && b[1]) || ((a[1] == b[1]) && !a[0] && b[0]);
			cmp4_lt = lt_hi || (eq_hi && lt_lo);
		end
	endfunction

	genvar gk;
	generate
		for (gk = 0; gk <= PLB; gk = gk + 1) begin : ovl
			wire [TAGW-1:0] t_w = ov_tag[gk*TAGW +: TAGW];
			wire [TAGW:0] gs_hi;
			wire gs_co_unused;
			am_add #(.W(TAGW + 1)) u_gs_add (
				.a({1'b0, g0[GW-1:LINE_SHIFT]}),
				.b({1'b0, t_w}),
				.ci(1'b0),
				.s(gs_hi),
				.co(gs_co_unused)
			);
			wire [GW:0] gs_21_w = {gs_hi, g0[LINE_SHIFT-1:0]};
			reg [GW:0] gs_21_r;
			always @(posedge clk)
				gs_21_r <= gs_21_w;

			/*
			 * Split compare at LINE_SHIFT: upper (TAGW+1 <= 32) bits in 8x4-bit
			 * balanced tree + parallel low LINE_SHIFT-bit compare (<= 11 cmos3).
			 */
			wire [31:0] gs_h32  = {{(32 - (TAGW + 1)){1'b0}}, gs_21_r[GW:LINE_SHIFT]};
			wire [31:0] ie_h32  = {{(32 - (TAGW + 1)){1'b0}}, ie_21_r[GW:LINE_SHIFT]};
			wire [31:0] isl_h32 = {{(32 - TAGW){1'b0}},       is_l_20_r[GW-1:LINE_SHIFT]};
			wire [LINE_SHIFT-1:0] gs_lo_c  = gs_21_r[LINE_SHIFT-1:0];
			wire [LINE_SHIFT-1:0] ie_lo_c  = ie_21_r[LINE_SHIFT-1:0];
			wire [LINE_SHIFT-1:0] isl_lo_c = is_l_20_r[LINE_SHIFT-1:0];

			wire [7:0] lt_gi_c, eq_gi_c, lt_ig_c, eq_ig_c;
			genvar gck;
			for (gck = 0; gck < 8; gck = gck + 1) begin : g_cmp4
				assign lt_gi_c[gck] = cmp4_lt(gs_h32[gck*4 +: 4],  ie_h32[gck*4 +: 4]);
				assign eq_gi_c[gck] = (gs_h32[gck*4 +: 4]  == ie_h32[gck*4 +: 4]);
				assign lt_ig_c[gck] = cmp4_lt(isl_h32[gck*4 +: 4], gs_h32[gck*4 +: 4]);
				assign eq_ig_c[gck] = (isl_h32[gck*4 +: 4] == gs_h32[gck*4 +: 4]);
			end
			wire [3:0] lt_gi_2, eq_gi_2, lt_ig_2, eq_ig_2;
			for (gck = 0; gck < 4; gck = gck + 1) begin : g_cmp_l1
				assign lt_gi_2[gck] = lt_gi_c[2*gck+1] || (eq_gi_c[2*gck+1] && lt_gi_c[2*gck]);
				assign eq_gi_2[gck] = eq_gi_c[2*gck+1] && eq_gi_c[2*gck];
				assign lt_ig_2[gck] = lt_ig_c[2*gck+1] || (eq_ig_c[2*gck+1] && lt_ig_c[2*gck]);
				assign eq_ig_2[gck] = eq_ig_c[2*gck+1] && eq_ig_c[2*gck];
			end
			wire [1:0] lt_gi_4, eq_gi_4, lt_ig_4, eq_ig_4;
			for (gck = 0; gck < 2; gck = gck + 1) begin : g_cmp_l2
				assign lt_gi_4[gck] = lt_gi_2[2*gck+1] || (eq_gi_2[2*gck+1] && lt_gi_2[2*gck]);
				assign eq_gi_4[gck] = eq_gi_2[2*gck+1] && eq_gi_2[2*gck];
				assign lt_ig_4[gck] = lt_ig_2[2*gck+1] || (eq_ig_2[2*gck+1] && lt_ig_2[2*gck]);
				assign eq_ig_4[gck] = eq_ig_2[2*gck+1] && eq_ig_2[2*gck];
			end
			wire gi_hi_lt = lt_gi_4[1] || (eq_gi_4[1] && lt_gi_4[0]);
			wire gi_hi_eq = eq_gi_4[1] && eq_gi_4[0];
			wire ig_hi_lt = lt_ig_4[1] || (eq_ig_4[1] && lt_ig_4[0]);
			wire ig_hi_eq = eq_ig_4[1] && eq_ig_4[0];
			wire gi_lo_lt = (gs_lo_c < ie_lo_c);
			wire ig_lo_lt = (isl_lo_c < gs_lo_c);
			wire gs_lt_ie  = ie_ov_r || gi_hi_lt || (gi_hi_eq && gi_lo_lt);
			wire isl_lt_gs = ig_hi_lt || (ig_hi_eq && ig_lo_lt);

			assign ov[gk] = inv_nz_r || (gs_lt_ie && (inv_sm_r || isl_lt_gs));
			wire unused_ovl = &{1'b0, gs_co_unused};
		end
	endgenerate

`ifdef MUT_PROT_STALE
	assign pl_inv = {PLB{1'b0}};
`else
	assign pl_inv = {PLB{inv_v_r}} & ov[PLB-1:0];
`endif
	assign w_inv = inv_v_r && ov[PLB];

	/* ----------------------------------------- 1-cycle registered fill */

	localparam integer FILL_SL_W  = 8;
	localparam integer N_FILL_SL  = (LB + FILL_SL_W - 1) / FILL_SL_W;
	localparam integer N_FTOP     = (N_FILL_SL + 1) / 2;
	localparam integer N_FTOP_DE  = (N_FILL_SL + 2) / 3;
	localparam integer TAGW_LO    = TAGW / 2;
	localparam integer TAGW_HI    = TAGW - TAGW_LO;

	/*
	 * 9-FF fill_s0[8:0] -> C(9,2)=36 algebraically distinct pairs (FO <= 11)
	 * 8-FF fill_de_s0[7:0] -> C(8,2)=28 algebraically distinct pairs (FO <= 12)
	 * Keeps fill FO=9, fill_data_en FO=8, clr_en/flush FO<=15 at 64B/4w.
	 */
	(* keep = "true", dont_touch = "true" *)
	reg [8:0] fill_s0;
	(* keep = "true", dont_touch = "true" *)
	reg [7:0] fill_de_s0;
	reg [TAGW-1:0] fill_tag_s0;
	reg [LB-1:0]   fill_data_s0;

	always @(posedge clk or negedge rst_ctl_q) begin
		if (!rst_ctl_q)
			fill_s0 <= 9'd0;
		else
			fill_s0 <= clr_en ? 9'd0 : {9{fill}};
	end

	always @(posedge clk) begin
		fill_de_s0   <= {8{fill_data_en}};
		fill_tag_s0  <= fill_tag;
		fill_data_s0 <= fill_data;
	end

	/* C(9,2) = 36 distinct pairs from fill_s0[8:0] */
	wire [35:0] fill_p2;
	assign fill_p2[0]  = fill_s0[0] && fill_s0[1];
	assign fill_p2[1]  = fill_s0[0] && fill_s0[2];
	assign fill_p2[2]  = fill_s0[0] && fill_s0[3];
	assign fill_p2[3]  = fill_s0[0] && fill_s0[4];
	assign fill_p2[4]  = fill_s0[0] && fill_s0[5];
	assign fill_p2[5]  = fill_s0[0] && fill_s0[6];
	assign fill_p2[6]  = fill_s0[0] && fill_s0[7];
	assign fill_p2[7]  = fill_s0[0] && fill_s0[8];
	assign fill_p2[8]  = fill_s0[1] && fill_s0[2];
	assign fill_p2[9]  = fill_s0[1] && fill_s0[3];
	assign fill_p2[10] = fill_s0[1] && fill_s0[4];
	assign fill_p2[11] = fill_s0[1] && fill_s0[5];
	assign fill_p2[12] = fill_s0[1] && fill_s0[6];
	assign fill_p2[13] = fill_s0[1] && fill_s0[7];
	assign fill_p2[14] = fill_s0[1] && fill_s0[8];
	assign fill_p2[15] = fill_s0[2] && fill_s0[3];
	assign fill_p2[16] = fill_s0[2] && fill_s0[4];
	assign fill_p2[17] = fill_s0[2] && fill_s0[5];
	assign fill_p2[18] = fill_s0[2] && fill_s0[6];
	assign fill_p2[19] = fill_s0[2] && fill_s0[7];
	assign fill_p2[20] = fill_s0[2] && fill_s0[8];
	assign fill_p2[21] = fill_s0[3] && fill_s0[4];
	assign fill_p2[22] = fill_s0[3] && fill_s0[5];
	assign fill_p2[23] = fill_s0[3] && fill_s0[6];
	assign fill_p2[24] = fill_s0[3] && fill_s0[7];
	assign fill_p2[25] = fill_s0[3] && fill_s0[8];
	assign fill_p2[26] = fill_s0[4] && fill_s0[5];
	assign fill_p2[27] = fill_s0[4] && fill_s0[6];
	assign fill_p2[28] = fill_s0[4] && fill_s0[7];
	assign fill_p2[29] = fill_s0[4] && fill_s0[8];
	assign fill_p2[30] = fill_s0[5] && fill_s0[6];
	assign fill_p2[31] = fill_s0[5] && fill_s0[7];
	assign fill_p2[32] = fill_s0[5] && fill_s0[8];
	assign fill_p2[33] = fill_s0[6] && fill_s0[7];
	assign fill_p2[34] = fill_s0[6] && fill_s0[8];
	assign fill_p2[35] = fill_s0[7] && fill_s0[8];

	/* C(8,2) = 28 distinct pairs from fill_de_s0[7:0] */
	wire [27:0] fde_p2;
	assign fde_p2[0]  = fill_de_s0[0] && fill_de_s0[1];
	assign fde_p2[1]  = fill_de_s0[0] && fill_de_s0[2];
	assign fde_p2[2]  = fill_de_s0[0] && fill_de_s0[3];
	assign fde_p2[3]  = fill_de_s0[0] && fill_de_s0[4];
	assign fde_p2[4]  = fill_de_s0[0] && fill_de_s0[5];
	assign fde_p2[5]  = fill_de_s0[0] && fill_de_s0[6];
	assign fde_p2[6]  = fill_de_s0[0] && fill_de_s0[7];
	assign fde_p2[7]  = fill_de_s0[1] && fill_de_s0[2];
	assign fde_p2[8]  = fill_de_s0[1] && fill_de_s0[3];
	assign fde_p2[9]  = fill_de_s0[1] && fill_de_s0[4];
	assign fde_p2[10] = fill_de_s0[1] && fill_de_s0[5];
	assign fde_p2[11] = fill_de_s0[1] && fill_de_s0[6];
	assign fde_p2[12] = fill_de_s0[1] && fill_de_s0[7];
	assign fde_p2[13] = fill_de_s0[2] && fill_de_s0[3];
	assign fde_p2[14] = fill_de_s0[2] && fill_de_s0[4];
	assign fde_p2[15] = fill_de_s0[2] && fill_de_s0[5];
	assign fde_p2[16] = fill_de_s0[2] && fill_de_s0[6];
	assign fde_p2[17] = fill_de_s0[2] && fill_de_s0[7];
	assign fde_p2[18] = fill_de_s0[3] && fill_de_s0[4];
	assign fde_p2[19] = fill_de_s0[3] && fill_de_s0[5];
	assign fde_p2[20] = fill_de_s0[3] && fill_de_s0[6];
	assign fde_p2[21] = fill_de_s0[3] && fill_de_s0[7];
	assign fde_p2[22] = fill_de_s0[4] && fill_de_s0[5];
	assign fde_p2[23] = fill_de_s0[4] && fill_de_s0[6];
	assign fde_p2[24] = fill_de_s0[4] && fill_de_s0[7];
	assign fde_p2[25] = fill_de_s0[5] && fill_de_s0[6];
	assign fde_p2[26] = fill_de_s0[5] && fill_de_s0[7];
	assign fde_p2[27] = fill_de_s0[6] && fill_de_s0[7];

	(* keep = "true", equivalent_register_removal = "no" *)
	reg [PLB-1:0] rr_hot_tag_lo;
	(* keep = "true", equivalent_register_removal = "no" *)
	reg [PLB-1:0] rr_hot_tag_hi;
	(* keep = "true", equivalent_register_removal = "no" *)
	reg [N_FILL_SL*PLB-1:0] rr_hot_sl;
	integer k;

	always @(posedge clk or negedge rst_ctl_q) begin
		if (!rst_ctl_q) begin
			pl_v <= {PLB{1'b0}};
		end else if (clr_en) begin
			pl_v <= {PLB{1'b0}};
		end else begin
			pl_v <= (pl_v & ~pl_inv) | ({PLB{fill_p2[32]}} & rr_hot_tag_lo);
		end
	end

	wire rst_rr_tag = rst_s1_q[22];
	always @(posedge clk or negedge rst_rr_tag) begin
		if (!rst_rr_tag) begin
			rr_hot_tag_lo <= {{(PLB-1){1'b0}}, 1'b1};
			rr_hot_tag_hi <= {{(PLB-1){1'b0}}, 1'b1};
		end else if (fill_p2[33]) begin
			rr_hot_tag_lo <= {rr_hot_tag_lo[PLB-2:0], rr_hot_tag_lo[PLB-1]};
			rr_hot_tag_hi <= {rr_hot_tag_hi[PLB-2:0], rr_hot_tag_hi[PLB-1]};
		end
	end

	localparam integer TAG_Q0 = TAGW_LO / 2;
	localparam integer TAG_Q1 = TAGW_LO - TAG_Q0;
	localparam integer TAG_Q2 = TAGW_HI / 2;
	localparam integer TAG_Q3 = TAGW_HI - TAG_Q2;
	always @(posedge clk) begin
		for (k = 0; k < PLB; k = k + 1) begin
			if (fde_p2[24] && rr_hot_tag_lo[k])
				pl_tag[k*TAGW +: TAG_Q0] <= fill_tag_s0[TAG_Q0-1:0];
			if (fde_p2[25] && rr_hot_tag_lo[k])
				pl_tag[k*TAGW + TAG_Q0 +: TAG_Q1] <= fill_tag_s0[TAGW_LO-1:TAG_Q0];
			if (fde_p2[26] && rr_hot_tag_hi[k])
				pl_tag[k*TAGW + TAGW_LO +: TAG_Q2] <= fill_tag_s0[TAGW_LO +: TAG_Q2];
			if (fde_p2[27] && rr_hot_tag_hi[k])
				pl_tag[k*TAGW + TAGW_LO + TAG_Q2 +: TAG_Q3] <= fill_tag_s0[TAGW-1:TAGW_LO+TAG_Q2];
		end
	end

	genvar gfs, gfk;
	generate
		for (gfs = 0; gfs < N_FILL_SL; gfs = gfs + 1) begin : g_fsl
			localparam integer TIDX    = (gfs * N_FTOP) / N_FILL_SL;
			localparam integer DE_IDX  = (gfs * N_FTOP_DE) / N_FILL_SL;
			localparam integer B0      = gfs * FILL_SL_W;
			localparam integer BW      = (B0 + FILL_SL_W <= LB) ? FILL_SL_W : (LB - B0);
			wire rst_rr = rst_s1_q[gfs / 3];
			always @(posedge clk or negedge rst_rr) begin
				if (!rst_rr)
					rr_hot_sl[gfs*PLB +: PLB] <= {{(PLB-1){1'b0}}, 1'b1};
				else if (fill_p2[TIDX])
					rr_hot_sl[gfs*PLB +: PLB] <= {rr_hot_sl[gfs*PLB +: PLB-1], rr_hot_sl[gfs*PLB + PLB - 1]};
			end
			for (gfk = 0; gfk < PLB; gfk = gfk + 1) begin : g_fw
				wire we_sl = fde_p2[DE_IDX] && rr_hot_sl[gfs*PLB + gfk];
				always @(posedge clk) begin
					if (we_sl)
						pl_data[gfk*LB + B0 +: BW] <= fill_data_s0[B0 +: BW];
				end
			end
		end
	endgenerate

	wire unused_ok = &{1'b0, isl_bo_unused, ie_ov_r, inv_nz_r, unused_inv_n_hi, rr_hot_tag_hi,
		clr_en_f0, clr_en_f1, clr_en_f2, clr_en_f3, clr_en_f4, clr_en_f5, fill_p2, fde_p2, rst_s1_q};
endmodule

`default_nettype wire
