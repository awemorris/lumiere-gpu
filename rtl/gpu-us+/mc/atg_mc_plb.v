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

	/* clr_en (flush || !en) drives <= 15 FFs total across control paths */
	wire clr_en = flush || !en;

	/* ------------------------------------------------ 2-cycle lookup */

	localparam integer DATA_SL_W = 8;
	localparam integer N_DATA_SL = LB / DATA_SL_W;
	localparam integer DSL_GRP_SZ = 8;
	localparam integer N_DSL_GRP = (N_DATA_SL + DSL_GRP_SZ - 1) / DSL_GRP_SZ;

`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [PLB*TAGW-1:0]      lk_tag_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_DSL_GRP*TAGW-1:0] lk_tag_dsl_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [PLB*2-1:0]         lk_blo_lo_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [PLB*2-1:0]         lk_blo_hi_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [PLB*WPL-1:0]       lk_dec_lo_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [PLB*WPL-1:0]       lk_dec_hi_r;

	reg [WPL-1:0] bidx_dec;
	integer id;
	always @(*) begin
		for (id = 0; id < WPL; id = id + 1)
			bidx_dec[id] = (byte_idx[LINE_SHIFT-1:2] == id[WW-1:0]);
	end

	integer iw;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			lk_tag_r     <= {(PLB*TAGW){1'b0}};
			lk_tag_dsl_r <= {(N_DSL_GRP*TAGW){1'b0}};
			lk_blo_lo_r  <= {(PLB*2){1'b0}};
			lk_blo_hi_r  <= {(PLB*2){1'b0}};
			lk_dec_lo_r  <= {(PLB*WPL){1'b0}};
			lk_dec_hi_r  <= {(PLB*WPL){1'b0}};
		end else begin
			lk_tag_r     <= {PLB{tag}};
			lk_tag_dsl_r <= {N_DSL_GRP{tag}};
			lk_blo_lo_r  <= {PLB{byte_idx[1:0]}};
			lk_blo_hi_r  <= {PLB{byte_idx[1:0]}};
			lk_dec_lo_r  <= {PLB{bidx_dec}};
			lk_dec_hi_r  <= {PLB{bidx_dec}};
		end
	end

	wire [PLB-1:0] pl_match_c;
	reg  [PLB-1:0] pl_match_r;
	reg  [PLB*8-1:0] way_byte_r;

	/* Sliced match registers for full-line data output (<= 8 bits per slice) */
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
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
			reg [15:0] word_lo, word_hi;
			integer kw;
			always @(*) begin
				word_lo = 16'd0;
				word_hi = 16'd0;
				for (kw = 0; kw < WPL; kw = kw + 1) begin
					if (d_lo[kw])
						word_lo = word_lo | pl_line_w[kw*32 +: 16];
					if (d_hi[kw])
						word_hi = word_hi | pl_line_w[kw*32+16 +: 16];
				end
			end
			wire [31:0] way_word = {word_hi, word_lo};
			wire [1:0]  blo_lo = lk_blo_lo_r[gm*2 +: 2];
			wire [1:0]  blo_hi = lk_blo_hi_r[gm*2 +: 2];
			wire [7:0]  w_lo_pick = way_word[{blo_lo, 3'b000} +: 8];
			wire [7:0]  w_hi_pick = way_word[{blo_hi, 3'b000} +: 8];
			wire [7:0]  way_byte_c = {w_hi_pick[7:4], w_lo_pick[3:0]};

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					pl_match_r[gm] <= 1'b0;
					way_byte_r[gm*8 +: 8] <= 8'd0;
				end else begin
					pl_match_r[gm] <= pl_match_c[gm];
					way_byte_r[gm*8 +: 8] <= way_byte_c;
				end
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
					always @(posedge clk or negedge rst_n) begin
						if (!rst_n)
							pl_match_dsl_r[SL*PLB +: PLB] <= {PLB{1'b0}};
						else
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
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_INV_REP-1:0] inv_v_s0;
	reg [GW-1:0] inv_g_s0;
	reg [31:0] inv_n_s0;
	reg [TAGW-1:0] w_tag_s0;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			inv_v_s0 <= {N_INV_REP{1'b0}};
			inv_g_s0 <= {GW{1'b0}};
			inv_n_s0 <= 32'd0;
			w_tag_s0 <= {TAGW{1'b0}};
		end else begin
			inv_v_s0[0] <= clr_en ? 1'b0 : inv_valid;
			inv_v_s0[N_INV_REP-1:1] <= {(N_INV_REP-1){inv_valid}};
			inv_g_s0 <= inv_g;
			inv_n_s0 <= inv_n;
			w_tag_s0 <= w_tag;
		end
	end

	wire is_small = inv_g_s0[GW-1:LINE_SHIFT] == {TAGW{1'b0}};
	wire inv_n_zero = inv_n_s0 == 32'd0;

	/* Single GW+1 Kogge-Stone adder for ie_21 = inv_g_s0 + inv_n_s0 (<= 11 cmos3) */
	wire [63:0] inv_n64 = {32'd0, inv_n_s0};
	wire [GW:0] ie_21;
	wire ie_add_co;
	am_add #(.W(GW + 1)) u_ie_add (
		.a({1'b0, inv_g_s0}),
		.b(inv_n64[GW:0]),
		.ci(1'b0),
		.s(ie_21),
		.co(ie_add_co)
	);
	wire ie_ov;
	generate
		if (GW < 31) begin : g_ie_ov_narrow
			assign ie_ov = (|inv_n_s0[31:GW+1]) || ie_add_co;
		end else begin : g_ie_ov_wide
			assign ie_ov = ie_add_co;
		end
	endgenerate
	wire unused_inv_n_hi = &{1'b0, inv_n64[63:32]};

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
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			inv_v_r   <= 1'b0;
			inv_nz_r  <= 1'b0;
			inv_sm_r  <= 1'b0;
			ie_ov_r   <= 1'b0;
			ie_21_r   <= {(GW+1){1'b0}};
			is_l_20_r <= {GW{1'b0}};
		end else begin
			inv_v_r   <= clr_en ? 1'b0 : inv_v_s0[0];
			inv_nz_r  <= inv_n_zero;
			inv_sm_r  <= is_small;
			ie_ov_r   <= ie_ov;
			ie_21_r   <= ie_21;
			is_l_20_r <= is_l_20;
		end
	end

	localparam integer C0_W = 5;
	localparam integer C1_W = 5;
	localparam integer C2_W = 5;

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
			wire en_gs_lo = inv_v_s0[1 + 2*gk];
			wire en_gs_hi = inv_v_s0[2 + 2*gk];
			always @(posedge clk) begin
				if (en_gs_lo)
					gs_21_r[9:0] <= gs_21_w[9:0];
				if (en_gs_hi)
					gs_21_r[GW:10] <= gs_21_w[GW:10];
			end

			/* Fast 4/3-bit balanced chunked compare (<= 11 cmos3 total to pl_v.D) */
			wire lt_gi_0 = gs_21_r[2:0]   <  ie_21_r[2:0];
			wire eq_gi_1 = gs_21_r[5:3]   == ie_21_r[5:3];
			wire lt_gi_1 = gs_21_r[5:3]   <  ie_21_r[5:3];
			wire eq_gi_2 = gs_21_r[8:6]   == ie_21_r[8:6];
			wire lt_gi_2 = gs_21_r[8:6]   <  ie_21_r[8:6];
			wire eq_gi_3 = gs_21_r[11:9]  == ie_21_r[11:9];
			wire lt_gi_3 = gs_21_r[11:9]  <  ie_21_r[11:9];
			wire eq_gi_4 = gs_21_r[14:12] == ie_21_r[14:12];
			wire lt_gi_4 = gs_21_r[14:12] <  ie_21_r[14:12];
			wire eq_gi_5 = gs_21_r[17:15] == ie_21_r[17:15];
			wire lt_gi_5 = gs_21_r[17:15] <  ie_21_r[17:15];
			wire eq_gi_6 = gs_21_r[GW:18] == ie_21_r[GW:18];
			wire lt_gi_6 = gs_21_r[GW:18] <  ie_21_r[GW:18];

			wire lt_gi_01  = lt_gi_1 || (eq_gi_1 && lt_gi_0);
			wire eq_gi_23  = eq_gi_3 && eq_gi_2;
			wire lt_gi_23  = lt_gi_3 || (eq_gi_3 && lt_gi_2);
			wire eq_gi_45  = eq_gi_5 && eq_gi_4;
			wire lt_gi_45  = lt_gi_5 || (eq_gi_5 && lt_gi_4);
			wire lt_gi_03  = lt_gi_23 || (eq_gi_23 && lt_gi_01);
			wire eq_gi_46  = eq_gi_6  && eq_gi_45;
			wire lt_gi_46  = lt_gi_6  || (eq_gi_6  && lt_gi_45);
			wire gs_lt_ie  = ie_ov_r  || lt_gi_46 || (eq_gi_46 && lt_gi_03);

			wire lt_ig_0 = is_l_20_r[2:0]    <  gs_21_r[2:0];
			wire eq_ig_1 = is_l_20_r[5:3]    == gs_21_r[5:3];
			wire lt_ig_1 = is_l_20_r[5:3]    <  gs_21_r[5:3];
			wire eq_ig_2 = is_l_20_r[8:6]    == gs_21_r[8:6];
			wire lt_ig_2 = is_l_20_r[8:6]    <  gs_21_r[8:6];
			wire eq_ig_3 = is_l_20_r[11:9]   == gs_21_r[11:9];
			wire lt_ig_3 = is_l_20_r[11:9]   <  gs_21_r[11:9];
			wire eq_ig_4 = is_l_20_r[14:12]  == gs_21_r[14:12];
			wire lt_ig_4 = is_l_20_r[14:12]  <  gs_21_r[14:12];
			wire eq_ig_5 = is_l_20_r[17:15]  == gs_21_r[17:15];
			wire lt_ig_5 = is_l_20_r[17:15]  <  gs_21_r[17:15];
			wire eq_ig_6 = is_l_20_r[GW-1:18] == gs_21_r[GW-1:18];
			wire lt_ig_6 = is_l_20_r[GW-1:18] <  gs_21_r[GW-1:18];

			wire lt_ig_01  = lt_ig_1 || (eq_ig_1 && lt_ig_0);
			wire eq_ig_23  = eq_ig_3 && eq_ig_2;
			wire lt_ig_23  = lt_ig_3 || (eq_ig_3 && lt_ig_2);
			wire eq_ig_45  = eq_ig_5 && eq_ig_4;
			wire lt_ig_45  = lt_ig_5 || (eq_ig_5 && lt_ig_4);
			wire lt_ig_03  = lt_ig_23 || (eq_ig_23 && lt_ig_01);
			wire eq_ig_46  = eq_ig_6  && eq_ig_45;
			wire lt_ig_46  = lt_ig_6  || (eq_ig_6  && lt_ig_45);
			wire isl_lt_gs = gs_21_r[GW] || lt_ig_46 || (eq_ig_46 && lt_ig_03);

			assign ov[gk] = inv_nz_r || (gs_lt_ie && (inv_sm_r || isl_lt_gs));
			wire unused_ovl = gs_co_unused;
		end
	endgenerate

`ifdef MUT_PROT_STALE
	assign pl_inv = {PLB{1'b0}};
`else
	assign pl_inv = {PLB{inv_v_r}} & ov[PLB-1:0];
`endif
	assign w_inv = inv_v_r && ov[PLB];

	/* ----------------------------------------- 1-cycle registered fill */

	localparam integer FILL_SL_W  = 16;
	localparam integer N_FILL_SL  = (LB + FILL_SL_W - 1) / FILL_SL_W;
	localparam integer N_FTOP     = (N_FILL_SL + 3) / 4;
	localparam integer N_FTOP_DE  = 8;
	localparam integer TAGW_LO    = TAGW / 2;
	localparam integer TAGW_HI    = TAGW - TAGW_LO;

`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_FTOP:0]      fill_s0;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_FTOP_DE-1:0] fill_de_s0;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg                 fill_de_tag_s0;
	reg [TAGW-1:0] fill_tag_s0;
	reg [LB-1:0]   fill_data_s0;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			fill_s0        <= {(N_FTOP+1){1'b0}};
			fill_de_s0     <= {N_FTOP_DE{1'b0}};
			fill_de_tag_s0 <= 1'b0;
			fill_tag_s0    <= {TAGW{1'b0}};
			fill_data_s0   <= {LB{1'b0}};
		end else begin
			fill_s0        <= clr_en ? {(N_FTOP+1){1'b0}} : {(N_FTOP+1){fill}};
			fill_de_s0     <= {N_FTOP_DE{fill_data_en}};
			fill_de_tag_s0 <= fill_data_en;
			fill_tag_s0    <= fill_tag;
			fill_data_s0   <= fill_data;
		end
	end

`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [PLB-1:0] rr_hot_tag_lo;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [PLB-1:0] rr_hot_tag_hi;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_FILL_SL*PLB-1:0] rr_hot_sl;
	integer k;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			pl_v          <= {PLB{1'b0}};
			rr_hot_tag_lo <= {{(PLB-1){1'b0}}, 1'b1};
			rr_hot_tag_hi <= {{(PLB-1){1'b0}}, 1'b1};
		end else if (clr_en) begin
			pl_v <= {PLB{1'b0}};
		end else begin
			pl_v <= (pl_v & ~pl_inv) | ({PLB{fill_s0[0]}} & rr_hot_tag_lo);
			if (fill_s0[0]) begin
				rr_hot_tag_lo <= {rr_hot_tag_lo[PLB-2:0], rr_hot_tag_lo[PLB-1]};
				rr_hot_tag_hi <= {rr_hot_tag_hi[PLB-2:0], rr_hot_tag_hi[PLB-1]};
			end
		end
	end

	always @(posedge clk) begin
		for (k = 0; k < PLB; k = k + 1) begin
			if (fill_de_tag_s0 && rr_hot_tag_lo[k])
				pl_tag[k*TAGW +: TAGW_LO] <= fill_tag_s0[TAGW_LO-1:0];
			if (fill_de_tag_s0 && rr_hot_tag_hi[k])
				pl_tag[k*TAGW + TAGW_LO +: TAGW_HI] <= fill_tag_s0[TAGW-1:TAGW_LO];
		end
	end

	genvar gfs, gfk;
	generate
		for (gfs = 0; gfs < N_FILL_SL; gfs = gfs + 1) begin : g_fsl
			localparam integer TIDX    = (gfs * N_FTOP) / N_FILL_SL;
			localparam integer DE_IDX  = (gfs * N_FTOP_DE) / N_FILL_SL;
			localparam integer B0      = gfs * FILL_SL_W;
			localparam integer BW      = (B0 + FILL_SL_W <= LB) ? FILL_SL_W : (LB - B0);
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					rr_hot_sl[gfs*PLB +: PLB] <= {{(PLB-1){1'b0}}, 1'b1};
				else if (fill_s0[1 + TIDX])
					rr_hot_sl[gfs*PLB +: PLB] <= {rr_hot_sl[gfs*PLB +: PLB-1], rr_hot_sl[gfs*PLB + PLB - 1]};
			end
			for (gfk = 0; gfk < PLB; gfk = gfk + 1) begin : g_fw
				wire we_sl = fill_de_s0[DE_IDX] && rr_hot_sl[gfs*PLB + gfk];
				always @(posedge clk) begin
					if (we_sl)
						pl_data[gfk*LB + B0 +: BW] <= fill_data_s0[B0 +: BW];
				end
			end
		end
	endgenerate

	wire unused_ok = &{1'b0, isl_bo_unused, ie_ov_r, inv_nz_r, unused_inv_n_hi, rr_hot_tag_hi};
endmodule

`default_nettype wire
