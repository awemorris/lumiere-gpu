`ifdef SYNTH_ASIC
/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_filter: TU filtering: converts texels (RGBA8/BGRA8 UNORM, D24,
 * D32F) to fp32 RGBA, compares depth texels with the reference of a
 * compare sampler, and blends nearest, bilinear, and over the passes of
 * 3D linear and mip linear filtering, per lane.
 *
 * the reference model tumodel is the reference; the rules (the bytes and compares,
 * bilinear R, the passes' sums A and A / (255 × 2^32) as fp32, depth
 * without compare, gather, texsz and texqlod, RGB565, R8 and R8G8, D16
 * compare, the swizzle) are in spec/gpu/tu/atg_tu_filter.md section 4.
 *
 * Pipeline (spec section 6): a pass is taken in IDLE or with its
 * predecessor's lane 3 and issues its lanes 0-3 one a cycle into 18
 * stages without stalls: P1 the lane (here), P1-P5 Dref, the compares and
 * the weights (atg_tu_fpre), P5 the channels' bytes, P5-P11 the sums
 * (atg_tu_fsum, the sums A read in P10 and written in P11), P12-P18 the
 * conversion to fp32 (atg_tu_frnd), P18 the lane's words (atg_tu_fword).
 * The quads go out through a FIFO of 4; a pass is taken only while the
 * last passes taken whose quads are not yet returned are fewer than 4.
 * idle: no quad taken and not returned and no pass with more to follow
 * pending (atg_tu hands a pass of the other path only then).
 * See spec/gpu/tu/atg_tu_filter.md.
 *
 * States: IDLE →(tc)→ RUN (lanes 0-3; the next pass is taken with lane 3)
 * → IDLE. */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"
module atg_tu_filter #(
`ifdef CFG_TU_ENABLE_BILINEAR
	parameter ENABLE_BILINEAR = `CFG_TU_ENABLE_BILINEAR,
`else
	parameter ENABLE_BILINEAR = 1,
`endif
	/* Nearest, one pass only (no bilinear, no mip or 3D linear passes):
	 * the sums are texel 0's bytes (atg_tu_fsum's and atg_tu_fpre's NEAREST). */
	parameter NEAREST_ONLY = 0,
	parameter ONE_TAP = 0,
	parameter ENABLE_SAMPLER_MINMAX = 0
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	/* From atg_tu_cache */
	input wire tc_valid,
	output wire tc_ready,
	input wire [511:0] tc_texels,
	input wire [127:0] tc_wts,
	input wire [15:0] tc_tag,
	input wire [3:0] tc_mask,
	input wire [49:0] tc_ctl,
	input wire [1:0] tc_red_mode,
	input wire [127:0] tc_value,
	input wire tc_last,
	output wire idle,
	/* Return to the SU */
	output wire tr_valid,
	input wire tr_ready,
	output wire [15:0] tr_tag,
	output wire [511:0] tr_data,
	output wire tr_last
);
	localparam IDLE = 1'b0, RUN = 1'b1;
	integer i, c, t;

	/* RGB565 as RGBA8 (for the filtered operations). */
	function [31:0] x565;
		input [15:0] w;
		x565 = {8'hFF, w[4:0], w[4:2], w[10:5], w[10:9], w[15:11], w[15:13]};
	endfunction

	/* The component that swizzle code 3-6 (R, G, B, A) takes, by its bits
	 * 1:0. */
	function [1:0] zsrc;
		input [1:0] s;
		case (s)
		2'd3: zsrc = 2'd0;
		2'd0: zsrc = 2'd1;
		2'd1: zsrc = 2'd2;
		default: zsrc = 2'd3;
		endcase
	endfunction

	/* The texel of word g of a gather: 2, 3, 1, 0. */
	function [1:0] gtx;
		input [1:0] g;
		gtx = g == 2'd0 ? 2'd2 : g == 2'd1 ? 2'd3 : g == 2'd2 ? 2'd1 : 2'd0;
	endfunction

	wire rst_inv = !rst_n;

	reg st;
	reg [4:0] st_r, st_tx_r, st_wv_r;
	reg st_exp_r;
	reg [1:0] k;
	reg [1:0] k_rdy_r [0:4];
	reg [1:0] k_tx_g_r [0:4];
	reg [1:0] k_wv_g_r [0:4];
	reg [1:0] k_tx_r [0:31];
	reg [1:0] k_wv_r [0:31];
	reg [1:0] k_wv_exp_g_r;
	reg [1:0] k_wv_exp_r [0:6];
	(* extract_reset = "no" *) reg [511:0] tx;
	(* extract_reset = "no" *) reg [127:0] wts;
	(* extract_reset = "no" *) reg [3:0] mask;
	(* extract_reset = "no" *) reg [49:20] ctl_hi;
	(* extract_reset = "no" *) reg [18:0]  ctl_lo;
	(* extract_reset = "no" *) reg [1:0]   red_mode_q;
	wire [49:0] ctl = {ctl_hi, ctl19_r[12], ctl_lo};
	(* extract_reset = "no" *) reg [15:0] ctl19_r;
	(* extract_reset = "no" *) reg [3:0] is_r8_lo_r;
	(* extract_reset = "no" *) reg [7:0] is_r8_rg8_hi_r;
	(* extract_reset = "no" *) reg [127:0] val;
	(* extract_reset = "no" *) reg [15:0] tag;
	(* extract_reset = "no" *) reg last;
	reg mid;	/* a pass with more to follow taken, its last not yet */
	reg [2:0] nq;	/* last passes taken, quads not yet returned */
	reg [4:0] nq_lt4_r;
	(* extract_reset = "no" *) reg [639:0] acc;	/* the passes' sums: lane-major, 4 × 40 bits a lane */

	wire fifo_pop = tr_valid && tr_ready;
	reg rdy;
	reg [4:0] rdy_d_r;
	reg [9:0] rdy_tk_r;
	reg [56:0] rdy_s;
	wire [4:0] take_d = {5{tc_valid}} & rdy_d_r;
	wire [9:0] take_k = {10{tc_valid}} & rdy_tk_r;
	wire take = tc_valid && rdy;
	wire [2:0] nq_main_n;
	wire [1:0] k_inc, k_inc_wv_exp, k_inc_tx [0:4], k_inc_wv [0:4], k_inc_rdy [0:4];
	wire [4:0] k_tx_nc, k_wv_nc, k_rdy_nc;
	wire nq_main_nc, k_nc, k_wv_exp_nc;

	/* tc_ready is a register (replicated: it enables the pass's fields,
	 * about 900 registers): from the next st, k and nq. */
	wire [4:0] rdy_d_g;
	genvar grd;
	generate
	for (grd = 0; grd < 5; grd = grd + 1) begin : g_rdy_d
		am_add #(.W(2)) u_k_rdy (.a(k_rdy_r[grd]), .b(2'd0), .ci(1'b1), .s(k_inc_rdy[grd]), .co(k_rdy_nc[grd]));
		am_add #(.W(2)) u_k_tx  (.a(k_tx_g_r[grd]), .b(2'd0), .ci(1'b1), .s(k_inc_tx[grd]), .co(k_tx_nc[grd]));
		am_add #(.W(2)) u_k_wv  (.a(k_wv_g_r[grd]), .b(2'd0), .ci(1'b1), .s(k_inc_wv[grd]), .co(k_wv_nc[grd]));
		assign rdy_d_g[grd] = !take_d[grd] && (nq_lt4_r[grd] || fifo_pop) &&
			((st_r[grd] == IDLE) || (st_r[grd] == RUN && k_rdy_r[grd] >= 2'd2));
	end
	endgenerate
	am_add #(.W(2)) u_k_wv_exp (.a(k_wv_exp_g_r), .b(2'd0), .ci(1'b1), .s(k_inc_wv_exp), .co(k_wv_exp_nc));

	assign tc_ready = rdy;
	assign idle = st == IDLE && !mid && nq == 3'd0;

	/* nq + (a last pass taken) - (a quad returned) */
	am_add #(.W(3)) u_nq (.a(nq), .b({3{fifo_pop}}), .ci(take && !tc_ctl[4]), .s(nq_main_n),
		.co(nq_main_nc));
	am_add #(.W(2)) u_k (.a(k), .b(2'd0), .ci(1'b1), .s(k_inc), .co(k_nc));

	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			st <= IDLE;
			st_r <= {5{IDLE}};
			st_tx_r <= {5{IDLE}};
			st_wv_r <= {5{IDLE}};
			st_exp_r <= IDLE;
			mid <= 1'b0;
			nq <= 3'd0;
			nq_lt4_r <= 5'h1F;
			rdy <= 1'b1;
			rdy_d_r <= 5'h1F;
			rdy_tk_r <= 10'h3FF;
			rdy_s <= {57{1'b1}};
		end else if (sess_abort) begin
			st <= IDLE;
			st_r <= {5{IDLE}};
			st_tx_r <= {5{IDLE}};
			st_wv_r <= {5{IDLE}};
			st_exp_r <= IDLE;
			mid <= 1'b0;
			nq <= 3'd0;
			nq_lt4_r <= 5'h1F;
			rdy <= 1'b0;
			rdy_d_r <= 5'd0;
			rdy_tk_r <= 10'd0;
			rdy_s <= {57{1'b0}};
		end else begin
			nq <= nq_main_n;
			nq_lt4_r <= {5{(nq_main_n != 3'd4)}};
			rdy <= rdy_d_g[4];
			rdy_d_r <= rdy_d_g;
			rdy_tk_r <= {10{rdy_d_g[4]}};
			for (i = 0; i < 56; i = i + 1)
				rdy_s[i] <= rdy_d_g[i / 14];
			rdy_s[56] <= rdy_d_g[4];
			if (take) begin
				st <= RUN;
				st_exp_r <= RUN;
				mid <= tc_ctl[4];
			end else if (st == RUN && k == 2'd3) begin
				st <= IDLE;
				st_exp_r <= IDLE;
			end
			for (i = 0; i < 5; i = i + 1) begin
				if (take_d[i]) begin
					st_r[i] <= RUN;
					st_tx_r[i] <= RUN;
					st_wv_r[i] <= RUN;
				end else if (st_r[i] == RUN && k_rdy_r[i] == 2'd3) begin
					st_r[i] <= IDLE;
					st_tx_r[i] <= IDLE;
					st_wv_r[i] <= IDLE;
				end
			end
		end
	end

	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			k <= 2'd0;
			k_wv_exp_g_r <= 2'd0;
			for (i = 0; i < 5; i = i + 1)  begin k_rdy_r[i] <= 2'd0; k_tx_g_r[i] <= 2'd0; k_wv_g_r[i] <= 2'd0; end
			for (i = 0; i < 7; i = i + 1)  k_wv_exp_r[i] <= 2'd0;
		end else if (sess_abort) begin
			k <= 2'd0;
			k_wv_exp_g_r <= 2'd0;
			for (i = 0; i < 5; i = i + 1)  begin k_rdy_r[i] <= 2'd0; k_tx_g_r[i] <= 2'd0; k_wv_g_r[i] <= 2'd0; end
			for (i = 0; i < 7; i = i + 1)  k_wv_exp_r[i] <= 2'd0;
		end else begin
			if (take) begin
				k <= 2'd0;
				k_wv_exp_g_r <= 2'd0;
			end else if (st_exp_r == RUN) begin
				k <= k_inc;
				k_wv_exp_g_r <= k_inc_wv_exp;
			end
			for (i = 0; i < 5; i = i + 1) begin
				if (take_d[i])
					k_rdy_r[i] <= 2'd0;
				else if (st_r[i] == RUN)
					k_rdy_r[i] <= k_inc_rdy[i];
				if (take_k[i])
					k_tx_g_r[i] <= 2'd0;
				else if (st_tx_r[i] == RUN)
					k_tx_g_r[i] <= k_inc_tx[i];
			end
			for (i = 0; i < 4; i = i + 1) begin
				if (take_k[5 + i])
					k_wv_g_r[i] <= 2'd0;
				else if (st_wv_r[i] == RUN)
					k_wv_g_r[i] <= k_inc_wv[i];
			end
			if (take_k[9])
				k_wv_g_r[4] <= 2'd0;
			else if (st_wv_r[4] == RUN)
				k_wv_g_r[4] <= k_inc_wv[4];
			for (i = 0; i < 6; i = i + 1) begin
				if (take_k[9])
					k_wv_exp_r[i] <= 2'd0;
				else if (st_exp_r == RUN)
					k_wv_exp_r[i] <= k_inc_wv_exp;
			end
			if (take)
				k_wv_exp_r[6] <= 2'd0;
			else if (st_exp_r == RUN)
				k_wv_exp_r[6] <= k_inc_wv_exp;
		end
	end

	genvar gktw;
	generate
	for (gktw = 0; gktw < 32; gktw = gktw + 1) begin : g_ktw_upd
		localparam integer TX_GRP = gktw / 7;
		localparam integer WV_TK  = (gktw < 3) ? 4 : (5 + (gktw - 3) / 7);
		localparam integer WV_GRP = (gktw < 3) ? 4 : ((gktw - 3) / 7);
		always @(posedge clk or posedge rst_inv) begin
			if (rst_inv) begin
				k_tx_r[gktw] <= 2'd0;
				k_wv_r[gktw] <= 2'd0;
			end else if (sess_abort) begin
				k_tx_r[gktw] <= 2'd0;
				k_wv_r[gktw] <= 2'd0;
			end else begin
				if (take_k[TX_GRP])
					k_tx_r[gktw] <= 2'd0;
				else if (st_tx_r[TX_GRP] == RUN)
					k_tx_r[gktw] <= k_inc_tx[TX_GRP];
				if (take_k[WV_TK])
					k_wv_r[gktw] <= 2'd0;
				else if (st_wv_r[WV_GRP] == RUN)
					k_wv_r[gktw] <= k_inc_wv[WV_GRP];
			end
		end
	end
	endgenerate

	/* The pass's fields are taken in every cycle of tc_ready (the enables
	 * do not wait for tc_valid; a cycle without one goes to IDLE). */
	always @(posedge clk) begin
		for (i = 0; i < 32; i = i + 1)
			if (rdy_s[i])
				tx[i*16 +: 16] <= tc_texels[i*16 +: 16];
		for (i = 0; i < 8; i = i + 1)
			if (rdy_s[32 + i])
				wts[i*16 +: 16] <= tc_wts[i*16 +: 16];
		for (i = 0; i < 8; i = i + 1)
			if (rdy_s[40 + i])
				val[i*16 +: 16] <= tc_value[i*16 +: 16];
		if (rdy_s[48])
			ctl_lo[15:0] <= tc_ctl[15:0];
		if (rdy_s[49]) begin
			ctl_lo[18:16] <= tc_ctl[18:16];
			ctl_hi[23:20] <= tc_ctl[23:20];
		end
		if (rdy_s[53])
			ctl_hi[31:24] <= tc_ctl[31:24];
		if (rdy_s[54])
			ctl19_r[7:0] <= {8{tc_ctl[19]}};
		if (rdy_s[55])
			ctl19_r[15:8] <= {8{tc_ctl[19]}};
		if (rdy_s[56]) begin
			is_r8_lo_r     <= {4{tc_ctl[34:27] == 8'h10}};
			is_r8_rg8_hi_r <= {8{(tc_ctl[34:27] == 8'h10) || (tc_ctl[34:27] == 8'h18)}};
		end
		if (rdy_s[50])
			ctl_hi[47:32] <= tc_ctl[47:32];
		if (rdy_s[51]) begin
			ctl_hi[49:48] <= tc_ctl[49:48];
			red_mode_q    <= (ENABLE_SAMPLER_MINMAX != 0) ? tc_red_mode : 2'd0;
			mask <= tc_mask;
			last <= tc_last;
		end
		if (rdy_s[52])
			tag <= tc_tag;
	end
	wire issue = st == RUN;

	/* ---- P1: lane k (RGB565, R8 and R8G8 as RGBA8) ---- */
	wire [127:0] lraw;
	wire [127:0] lt0;

	genvar gs;
	generate
	for (gs = 0; gs < 8; gs = gs + 1) begin : g_lraw
		assign lraw[gs*16 + 0  +: 4] = tx[{k_tx_r[gs*4 + 0], gs[2:0], 4'd0}  +: 4];
		assign lraw[gs*16 + 4  +: 4] = tx[{k_tx_r[gs*4 + 1], gs[2:0], 4'd4}  +: 4];
		assign lraw[gs*16 + 8  +: 4] = tx[{k_tx_r[gs*4 + 2], gs[2:0], 4'd8}  +: 4];
		assign lraw[gs*16 + 12 +: 4] = tx[{k_tx_r[gs*4 + 3], gs[2:0], 4'd12} +: 4];
	end
	for (gs = 0; gs < 4; gs = gs + 1) begin : g_lt0
		wire [31:0] w565 = x565(lraw[gs*32 +: 16]);
		assign lt0[gs*32 + 0  +: 8]  = ctl19_r[gs*3 + 0] ? w565[7:0]   : lraw[gs*32 + 0 +: 8];
		assign lt0[gs*32 + 8  +: 8]  = ctl19_r[gs*3 + 1] ? w565[15:8]  :
			is_r8_lo_r[gs] ? 8'd0 : lraw[gs*32 + 8 +: 8];
		assign lt0[gs*32 + 16 +: 8]  = ctl19_r[gs*3 + 2] ? w565[23:16] :
			is_r8_rg8_hi_r[gs*2]     ? 8'h00 : lraw[gs*32 + 16 +: 8];
		assign lt0[gs*32 + 24 +: 8]  = ctl19_r[13 + (gs / 2)] ? 8'hFF :
			is_r8_rg8_hi_r[gs*2 + 1] ? 8'hFF : lraw[gs*32 + 24 +: 8];
	end
	endgenerate

	reg v1;
	(* extract_reset = "no", shreg_extract = "no" *) reg [127:0] lt1;
	(* extract_reset = "no", shreg_extract = "no" *) reg [15:0] r565_1;
	(* extract_reset = "no", shreg_extract = "no" *) reg [31:0] wl1, vw1;
	(* extract_reset = "no", shreg_extract = "no" *) reg vw1_0_pre_r;
	(* extract_reset = "no", shreg_extract = "no" *) reg [4:0] vw1_t24_a_r, vw1_t24_b_r, vw1_t24_c_r;
	(* extract_reset = "no", shreg_extract = "no" *) reg [5:0] vw1_exp_b_r, vw1_exp_c_r;
	(* extract_reset = "no", shreg_extract = "no" *) reg [49:0] ctl1;
	(* extract_reset = "no", shreg_extract = "no" *) reg ctl1_d32_r;
	(* extract_reset = "no", shreg_extract = "no" *) reg [7:0] ctl1_bil_r;
	(* extract_reset = "no", shreg_extract = "no" *) reg mk1, fin1, last1;
	(* extract_reset = "no", shreg_extract = "no" *) reg [1:0] k1;
	(* extract_reset = "no", shreg_extract = "no" *) reg [15:0] tag1;
	always @(posedge clk) begin
		lt1 <= lt0;
		r565_1 <= lraw[15:0];
		for (i = 0; i < 8; i = i + 1) begin
			wl1[i*2 +: 2]      <= wts[{k_wv_r[i],      1'b0, i[2:0], 1'b0} +: 2];
			wl1[16 + i*2 +: 2] <= wts[{k_wv_r[8 + i],  1'b1, i[2:0], 1'b0} +: 2];
			vw1[i*2 +: 2]      <= val[{k_wv_r[16 + i], 1'b0, i[2:0], 1'b0} +: 2];
			vw1[16 + i*2 +: 2] <= val[{k_wv_r[24 + i], 1'b1, i[2:0], 1'b0} +: 2];
		end
		vw1_0_pre_r <= val[{k_wv_r[16], 5'd0}];
		vw1_t24_a_r <= {val[{k_wv_exp_r[1], 5'd26} +: 2], val[{k_wv_exp_r[0], 5'd23} +: 3]};
		vw1_t24_b_r <= {val[{k_wv_exp_r[3], 5'd27}],       val[{k_wv_exp_r[2], 5'd24} +: 3], val[{k_wv_exp_r[1], 5'd23}]};
		vw1_t24_c_r <= {val[{k_wv_exp_r[4], 5'd25} +: 3], val[{k_wv_exp_r[3], 5'd23} +: 2]};
		vw1_exp_b_r <= {val[{k_wv_exp_r[6], 5'd26} +: 3], val[{k_wv_exp_r[5], 5'd23} +: 3]};
		vw1_exp_c_r <= {val[{k_wv_exp_r[6], 5'd26} +: 3], val[{k_wv_exp_r[5], 5'd23} +: 3]};
		ctl1 <= ctl;
		ctl1_d32_r <= ctl[1];
		ctl1_bil_r <= {8{ENABLE_BILINEAR ? ctl[0] : 1'b0}};
		mk1 <= mask[k];
		fin1 <= !ctl[4];
		last1 <= last;
		k1 <= k;
		tag1 <= tag;
	end

	/* ---- The fields that go along: P1 → P20 ---- */
	/* {lt, r565, vw, ctl, mk, fin, last, k, tag}: 128 + 16 + 32 + 50 + 3 + 2 + 16 */
	localparam DW = 247;
	wire [DW-1:0] d1 = {lt1, r565_1, vw1, ctl1, mk1, fin1, last1, k1, tag1};
	(* extract_reset = "no" *) reg [DW-1:0] dl [2:20];
	(* extract_reset = "no" *) reg [3:0] dl_c13_18_r;
	(* extract_reset = "no" *) reg [7:0] ctl19_c13;
	reg [20:2] vd;
	always @(posedge clk) begin
		dl[2] <= d1;
		for (i = 3; i <= 20; i = i + 1)
			dl[i] <= dl[i - 1];
		dl_c13_18_r <= {4{dl[17][34]}};
		ctl19_c13 <= {8{dl[19][34]}};
	end
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			v1 <= 1'b0;
			vd <= 19'd0;
		end else if (sess_abort) begin
			v1 <= 1'b0;
			vd <= 19'd0;
		end else begin
			v1 <= issue;
			vd <= {vd[19:2], v1};
		end
	end
	wire [49:0] ctl3 = dl[3][70:21], ctl4 = dl[4][70:21], ctl13 = dl[13][70:21];
	wire [49:0] ctl16 = dl[16][70:21], ctl20 = dl[20][70:21];
	wire [127:0] lt4 = dl[4][246:119], lt16 = dl[16][246:119], lt20 = dl[20][246:119];
	wire [15:0] r565_16 = dl[16][118:103];
	wire [31:0] vw20 = dl[20][102:71];
	wire [1:0] k12 = dl[12][17:16], k13 = dl[13][17:16];
	wire v12 = vd[12], v13 = vd[13];
	wire mk20 = dl[20][20], fin20_d = dl[20][19], last20_d = dl[20][18];
	wire [1:0] k20_d = dl[20][17:16];
	wire [15:0] tag20_d = dl[20][15:0];

	/* ---- P1 → P5: Dref, the compares, the weights (atg_tu_fpre) ---- */
	wire [3:0] ok;	/* P4 */
	wire [67:0] w5_ch [0:3];
	wire [16:0] wp5;
	wire [31:0] fa5;

	atg_tu_fpre pre (
		.clk(clk), .rst_n(rst_n), .i_vw({vw1[31:1], vw1_0_pre_r}), .i_vw0_b(vw1[0]),
		.i_t24_a(vw1_t24_a_r), .i_t24_b(vw1_t24_b_r), .i_t24_c(vw1_t24_c_r), .i_exp_b(vw1_exp_b_r), .i_exp_c(vw1_exp_c_r),
		.i_lt(lt1), .i_wl(wl1), .i_bil(ctl1_bil_r), .i_p17(ctl1[17]),
		.i_p18(ctl1[18]), .i_d32(ctl1_d32_r), .i_d16(ctl1[34:27] == 8'h70), .i_op(ctl1[12:10]),
		.o_ok(ok), .o_w0(w5_ch[0]), .o_w1(w5_ch[1]), .o_w2(w5_ch[2]), .o_w3(w5_ch[3]), .o_wp(wp5), .o_fa(fa5)
	);

	/* ---- P4 → P5: the compares; the channels' bytes ---- */
	(* extract_reset = "no" *) reg ctl3_9_dup_r;
	(* extract_reset = "no" *) reg [15:0] ctl4_9_r;
	(* extract_reset = "no" *) reg [7:0] ctl4_1_r;
	always @(posedge clk) begin
		ctl3_9_dup_r <= dl[2][21 + 9];
		ctl4_9_r[7:0]  <= {8{dl[3][21 + 9]}};
		ctl4_9_r[15:8] <= {8{ctl3_9_dup_r}};
		ctl4_1_r <= {8{dl[3][21 + 1]}};
	end
	reg [127:0] by;	/* channel c, texel t: by[(c*4 + t)*8 +: 8] */
	reg [31:0] tw4;
	always @(*) begin
		for (c = 0; c < 4; c = c + 1)
			for (t = 0; t < 4; t = t + 1) begin
				tw4 = lt4[t*32 +: 32];
				if (ctl4_9_r[c*4 + t])
					/* (pass, 0, 0, 1) as bytes */
					by[(c*4 + t)*8 +: 8] = c == 0 ? {8{ok[t]}} : c == 3 ? 8'hFF : 8'd0;
				else
					/* byte of channel c: RGBA8 c, BGRA8 swaps R and B */
					by[(c*4 + t)*8 +: 8] =
						tw4[((c == 0 || c == 2) && ctl4_1_r[(c[1]*4) + t] ? 2 - c : c)*8 +: 8];
			end
	end

	(* extract_reset = "no" *) reg [127:0] by5, by5_hi;
	reg [3:0] ok5;
	always @(posedge clk) begin
		by5 <= by;
		by5_hi <= by;
		ok5 <= ok;
	end

	/* ---- P5 → P13: the sums (atg_tu_fsum a channel), written in P13 ---- */
	wire [39:0] rr [0:3];
	wire [39:0] rr_acc [0:3];
	wire [39:0] rr_rnd [0:3];
	/* lane k's sums, read in P12 and pre-gated with acc_on12_r so i_acc=1 in P13 */
	(* extract_reset = "no" *) reg [3:0] acc_on11_r;
	(* extract_reset = "no" *) reg [1:0] k11_pre_r [0:3];
	(* extract_reset = "no" *) reg [31:0] acc_on12_r;
	(* extract_reset = "no" *) reg [1:0] k12_r [0:31];
	reg [159:0] al;
	wire [159:0] al_mux;
	genvar gal;
	generate
	for (gal = 0; gal < 32; gal = gal + 1) begin : g_al
		assign al_mux[gal*5 +: 5] = acc_on12_r[gal] ? (
			k12_r[gal] == 2'd0 ? acc[gal*5 +: 5] :
			k12_r[gal] == 2'd1 ? acc[160 + gal*5 +: 5] :
			k12_r[gal] == 2'd2 ? acc[320 + gal*5 +: 5] :
			                     acc[480 + gal*5 +: 5]
		) : 5'd0;
	end
	endgenerate
	always @(posedge clk) begin
		acc_on11_r <= {4{dl[10][21 + 5]}};
		for (i = 0; i < 4; i = i + 1) k11_pre_r[i] <= dl[10][17:16];
		for (i = 0; i < 32; i = i + 1) begin
			acc_on12_r[i] <= acc_on11_r[i / 8];
			k12_r[i]      <= k11_pre_r[i / 8];
		end
		al <= al_mux;
	end
	reg [39:0] rr14 [0:3];
	genvar gc;
	generate
	if (ENABLE_SAMPLER_MINMAX != 0) begin : g_mm_pipe
		(* extract_reset = "no" *) reg [1:0] rm_p [1:13];
		integer rm_i;
		always @(posedge clk) begin
			rm_p[1] <= red_mode_q;
			for (rm_i = 2; rm_i <= 13; rm_i = rm_i + 1)
				rm_p[rm_i] <= rm_p[rm_i - 1];
		end
		for (gc = 0; gc < 4; gc = gc + 1) begin : g_mm_ch
			wire [3:0] mm_act = (NEAREST_ONLY != 0) ? 4'b0001 : {
				(w5_ch[gc][67:51] != 17'd0) && (wp5 != 17'd0),
				(w5_ch[gc][50:34] != 17'd0) && (wp5 != 17'd0),
				(w5_ch[gc][33:17] != 17'd0) && (wp5 != 17'd0),
				(w5_ch[gc][16:0]  != 17'd0) && (wp5 != 17'd0)
			};
			wire mm_is_min5 = (rm_p[5] == 2'd1);
			wire mm_is_min6 = (rm_p[6] == 2'd1);
			wire mm_is_min7 = (rm_p[7] == 2'd1);
			(* extract_reset = "no" *) reg [3:0]  mm_act_r;
			(* extract_reset = "no" *) reg [31:0] mm_by6_r;
			(* extract_reset = "no" *) reg [7:0]  mm_m01_r, mm_m23_r;
			(* extract_reset = "no" *) reg        mm_ma6_r;
			wire [7:0] mb0 = mm_act_r[0] ? mm_by6_r[0  +: 8] : (mm_is_min6 ? 8'hFF : 8'h00);
			wire [7:0] mb1 = mm_act_r[1] ? mm_by6_r[8  +: 8] : (mm_is_min6 ? 8'hFF : 8'h00);
			wire [7:0] mb2 = mm_act_r[2] ? mm_by6_r[16 +: 8] : (mm_is_min6 ? 8'hFF : 8'h00);
			wire [7:0] mb3 = mm_act_r[3] ? mm_by6_r[24 +: 8] : (mm_is_min6 ? 8'hFF : 8'h00);
			wire [7:0] m01 = mm_is_min6 ? ((mb0 < mb1) ? mb0 : mb1) : ((mb0 > mb1) ? mb0 : mb1);
			wire [7:0] m23 = mm_is_min6 ? ((mb2 < mb3) ? mb2 : mb3) : ((mb2 > mb3) ? mb2 : mb3);
			wire [7:0] m03 = mm_is_min7 ? ((mm_m01_r < mm_m23_r) ? mm_m01_r : mm_m23_r) : ((mm_m01_r > mm_m23_r) ? mm_m01_r : mm_m23_r);
			(* extract_reset = "no" *) reg [8:0] mm_d [8:13];
			integer mi;
			always @(posedge clk) begin
				mm_act_r <= mm_act;
				mm_by6_r <= by5_ch[gc];
				mm_m01_r <= m01;
				mm_m23_r <= m23;
				mm_ma6_r <= |mm_act_r;
				mm_d[8]  <= {mm_ma6_r, m03};
				for (mi = 9; mi <= 13; mi = mi + 1)
					mm_d[mi] <= mm_d[mi - 1];
			end
			wire       p_any13   = mm_d[13][8];
			wire [7:0] p_val13   = mm_d[13][7:0];
			wire       prev_any  = ctl13[5] && al[gc*40];
			wire [7:0] prev_val  = al[gc*40 + 32 +: 8];
			wire       is_min13  = (rm_p[13] == 2'd1);
			wire [7:0] comb_val  = (p_any13 && prev_any) ?
				(is_min13 ? ((p_val13 < prev_val) ? p_val13 : prev_val) :
				            ((p_val13 > prev_val) ? p_val13 : prev_val)) :
				p_any13 ? p_val13 : prev_val;
			wire       comb_any  = p_any13 || prev_any;
			wire       use_mm13  = (rm_p[13] == 2'd1) || (rm_p[13] == 2'd2);
			assign rr_acc[gc] = use_mm13 ? {comb_val, 31'd0, comb_any} : rr[gc];
			assign rr_rnd[gc] = use_mm13 ? {comb_any ? comb_val : 8'd0, 32'd0} : rr[gc];
		end
	end else begin : g_no_mm_pipe
		for (gc = 0; gc < 4; gc = gc + 1) begin : g_no_mm_ch
			assign rr_acc[gc] = rr[gc];
			assign rr_rnd[gc] = rr[gc];
		end
	end
	for (gc = 0; gc < 4; gc = gc + 1) begin : g_acc
		atg_tu_fsum #(.NEAREST(NEAREST_ONLY)) sum (
			.clk(clk), .rst_n(rst_n), .i_by(by5[gc*32 +: 32]), .i_by_hi(by5_hi[gc*32 +: 32]),
			.i_w(w5_ch[gc]), .i_wp(wp5), .i_al(al[gc*40 +: 40]),
			.i_acc(4'b1111), .o_rr(rr[gc])
		);
		always @(posedge clk)
			rr14[gc] <= rr_rnd[gc];
	end
	endgenerate
	wire [159:0] rr_all = {rr_acc[3], rr_acc[2], rr_acc[1], rr_acc[0]};
	wire [3:0] acc_lwe12 = {
		v12 && (k12 == 2'd3),
		v12 && (k12 == 2'd2),
		v12 && (k12 == 2'd1),
		v12 && (k12 == 2'd0)
	};
	reg [9:0] acc_we0_r, acc_we1_r, acc_we2_r, acc_we3_r;
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			acc_we0_r <= 10'd0;
			acc_we1_r <= 10'd0;
			acc_we2_r <= 10'd0;
			acc_we3_r <= 10'd0;
		end else if (sess_abort) begin
			acc_we0_r <= 10'd0;
			acc_we1_r <= 10'd0;
			acc_we2_r <= 10'd0;
			acc_we3_r <= 10'd0;
		end else begin
			for (i = 0; i < 10; i = i + 1) begin
				acc_we0_r[i] <= acc_lwe12[0];
				acc_we1_r[i] <= acc_lwe12[1];
				acc_we2_r[i] <= acc_lwe12[2];
				acc_we3_r[i] <= acc_lwe12[3];
			end
		end
	end
	always @(posedge clk) begin
		for (i = 0; i < 10; i = i + 1) begin
			if (acc_we0_r[i])
				acc[0 + i*16 +: 16] <= rr_all[i*16 +: 16];
			if (acc_we1_r[i])
				acc[160 + i*16 +: 16] <= rr_all[i*16 +: 16];
			if (acc_we2_r[i])
				acc[320 + i*16 +: 16] <= rr_all[i*16 +: 16];
			if (acc_we3_r[i])
				acc[480 + i*16 +: 16] <= rr_all[i*16 +: 16];
		end
	end

	reg [31:0] fa6 [6:16];
	reg [3:0] ok6 [6:20];
	always @(posedge clk) begin
		fa6[6] <= fa5;
		ok6[6] <= ok5;
		for (i = 7; i <= 16; i = i + 1)
			fa6[i] <= fa6[i - 1];
		for (i = 7; i <= 20; i = i + 1)
			ok6[i] <= ok6[i - 1];
	end
	wire [31:0] fa16 = fa6[16];
	wire [3:0] ok20 = ok6[20];


	/* ---- P14 → P20, per channel: A × 0x0101010101 = (A × 257) × 65537
	 * + A × 2^32 (P15-P16), or the other conversions' integers (P16 → P17);
	 * then rnd81: p × 2^(n + eb − 127) as fp32 rounded to nearest even, n
	 * the msb position (80 − lz, P18), eb 55, the LOD query 119, RGB565's
	 * G 49, R and B 47 (the codes 0-3); p << lz (P19); the rounding and
	 * the exponent eb + n (+ 1 on a carry) (P20). ---- */
	/* gather's component and byte, from P15's fields into P16 (the
	 * selections are registered: they drive every bit of the four
	 * channels' integers) */
	wire [49:0] ctl15 = dl[15][70:21];
	reg [2:0] gsw15;
	reg [1:0] gsrc15;
	reg [1:0] gsel16_r [0:7];
	always @(*) begin
		case (ctl15[15:14])
		2'd0: gsw15 = ctl15[38:36];
		2'd1: gsw15 = ctl15[41:39];
		2'd2: gsw15 = ctl15[44:42];
		default: gsw15 = ctl15[47:45];
		endcase
		gsrc15 = gsw15 >= 3'd3 && gsw15 <= 3'd6 ? zsrc(gsw15[1:0]) : ctl15[15:14];
	end
	always @(posedge clk)
		for (i = 0; i < 8; i = i + 1)
			gsel16_r[i] <= ctl15[1] && !gsrc15[0] ? gsrc15 ^ 2'd2 : gsrc15;
	(* extract_reset = "no" *) reg [4:0] r565_16_c5_r [0:3];
	(* extract_reset = "no" *) reg [5:0] r565_16_c6_r [0:3];
	always @(posedge clk) begin
		for (i = 0; i < 4; i = i + 1) begin
			r565_16_c5_r[i] <= (i == 0) ? dl[15][118:114] : dl[15][107:103];
			r565_16_c6_r[i] <= dl[15][113:108];
		end
	end
	reg [127:0] rn20;
	generate
	for (gc = 0; gc < 4; gc = gc + 1) begin : g_cv
		wire [31:0] gtw = lt16[gtx(gc)*32 +: 32];
		wire [31:0] rn;
		wire [2:0] rnd_sel =
			ctl15[2] ? 3'd1 : ctl15[13] ? (ctl15[8] ? 3'd2 : 3'd3) :
			ctl15[8] && !ctl15[9] && gc == 0 ? 3'd4 :
			ctl15[19] && ctl15[3] && gc == 1 ? 3'd5 :
			ctl15[19] && ctl15[3] && gc != 3 ? 3'd6 : 3'd0;
		wire [7:0] gb_slice = {
			gtw[{gsel16_r[gc*2 + 1], 3'd4} +: 4],
			gtw[{gsel16_r[gc*2],     3'd0} +: 4]
		};

		atg_tu_frnd rnd (
			.clk(clk), .rst_n(rst_n), .i_rr(rr14[gc]),
			.i_sel(rnd_sel),
			.i_fx(fa16[(gc % 2)*16 +: 16]), .i_g24(gtw[23:0]), .i_gb(gb_slice),
			.i_d24(lt16[23:0]), .i_c6(r565_16_c6_r[gc]),
			.i_c5(r565_16_c5_r[gc]), .o_rn(rn)
		);
		always @(*)
			rn20[gc*32 +: 32] = rn;
	end
	endgenerate

	/* ---- P18 → P20 → P21: the lane's words (atg_tu_fword, 2-stage pre-decode) ---- */
	wire [127:0] res;

	atg_tu_fword word (
		.clk(clk), .i_rn(rn20), .i_lt18(dl[18][246:119]), .i_vw18(dl[18][102:71]),
		.i_ok18(ok6[18]), .i_ctl18(dl[18][70:21]), .i_c13_dup(dl_c13_18_r), .i_mk18(dl[18][20]), .o_res(res)
	);

	(* extract_reset = "no" *) reg [127:0] res19;
	reg v19;
	reg outq_vld19;
	(* extract_reset = "no" *) reg fin19, last19;
	(* extract_reset = "no" *) reg [1:0] k19;
	(* extract_reset = "no" *) reg [15:0] tag19;
	wire [2:0] asmb_lwe19 = {
		vd[20] && fin20_d && (k20_d == 2'd2),
		vd[20] && fin20_d && (k20_d == 2'd1),
		vd[20] && fin20_d && (k20_d == 2'd0)
	};
	reg [7:0] asmb_we0_r, asmb_we1_r, asmb_we2_r;
	always @(posedge clk) begin
		res19 <= res;
		fin19 <= fin20_d;
		last19 <= last20_d;
		k19 <= k20_d;
		tag19 <= tag20_d;
	end
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			v19 <= 1'b0;
			outq_vld19 <= 1'b0;
			asmb_we0_r <= 8'd0;
			asmb_we1_r <= 8'd0;
			asmb_we2_r <= 8'd0;
		end else if (sess_abort) begin
			v19 <= 1'b0;
			outq_vld19 <= 1'b0;
			asmb_we0_r <= 8'd0;
			asmb_we1_r <= 8'd0;
			asmb_we2_r <= 8'd0;
		end else begin
			v19 <= vd[20];
			outq_vld19 <= vd[20] && fin20_d && (k20_d == 2'd3);
			for (i = 0; i < 8; i = i + 1) begin
				asmb_we0_r[i] <= asmb_lwe19[0];
				asmb_we1_r[i] <= asmb_lwe19[1];
				asmb_we2_r[i] <= asmb_lwe19[2];
			end
		end
	end

	/* ---- The quad's words; the FIFO of returned quads ---- */
	(* extract_reset = "no" *) reg [383:0] asmb;	/* lanes 0-2 */
	always @(posedge clk) begin
		for (i = 0; i < 8; i = i + 1) begin
			if (asmb_we0_r[i])
				asmb[0 + i*16 +: 16] <= res19[i*16 +: 16];
			if (asmb_we1_r[i])
				asmb[128 + i*16 +: 16] <= res19[i*16 +: 16];
			if (asmb_we2_r[i])
				asmb[256 + i*16 +: 16] <= res19[i*16 +: 16];
		end
	end

	wire [528:0] fo;
	wire f_in_ready;
	wire [2:0] f_count;

	atg_tu_outq #(.W(529)) outq (
		.clk(clk), .rst_n(rst_n), .flush(sess_abort), .in_valid(outq_vld19),
		.in_ready(f_in_ready), .in_data({last19, tag19, res19, asmb}), .out_valid(tr_valid),
		.out_ready(tr_ready), .out_data(fo), .count(f_count)
	);
	assign tr_data = fo[511:0];
	assign tr_tag = fo[527:512];
	assign tr_last = fo[528];

	wire unused_ok = &{1'b0, ctl3, ctl4, ctl13, ctl15, ctl16, ctl20, lt20, vw20, r565_16, mk20, ok20, ctl19_c13,
		nq_main_nc, k_nc, k_wv_exp_nc, k_tx_nc, k_wv_nc, k_rdy_nc, f_in_ready, f_count, last1, v13, k12, k13, vd[19:14], vd[11:2], v19, fin19, k19};
endmodule

`default_nettype wire
`else
/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_filter: TU filtering: converts texels (RGBA8/BGRA8 UNORM, D24,
 * D32F) to fp32 RGBA, compares depth texels with the reference of a
 * compare sampler, and blends nearest, bilinear, and over the passes of
 * 3D linear and mip linear filtering, per lane.
 *
 * the reference model tumodel is the reference; the rules (the bytes and compares,
 * bilinear R, the passes' sums A and A / (255 × 2^32) as fp32, depth
 * without compare, gather, texsz and texqlod, RGB565, R8 and R8G8, D16
 * compare, the swizzle) are in spec/gpu/tu/atg_tu_filter.md section 4.
 *
 * Pipeline (spec section 6): a pass is taken in IDLE or with its
 * predecessor's lane 3 and issues its lanes 0-3 one a cycle into 18
 * stages without stalls: P1 the lane (here), P1-P5 Dref, the compares and
 * the weights (atg_tu_fpre), P5 the channels' bytes, P5-P11 the sums
 * (atg_tu_fsum, the sums A read in P10 and written in P11), P12-P18 the
 * conversion to fp32 (atg_tu_frnd), P18 the lane's words (atg_tu_fword).
 * The quads go out through a FIFO of 4; a pass is taken only while the
 * last passes taken whose quads are not yet returned are fewer than 4.
 * idle: no quad taken and not returned and no pass with more to follow
 * pending (atg_tu hands a pass of the other path only then).
 * See spec/gpu/tu/atg_tu_filter.md.
 *
 * States: IDLE →(tc)→ RUN (lanes 0-3; the next pass is taken with lane 3)
 * → IDLE. */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"
module atg_tu_filter #(
`ifdef CFG_TU_ENABLE_BILINEAR
	parameter ENABLE_BILINEAR = `CFG_TU_ENABLE_BILINEAR,
`else
	parameter ENABLE_BILINEAR = 1,
`endif
	/* Nearest, one pass only (no bilinear, no mip or 3D linear passes):
	 * the sums are texel 0's bytes (atg_tu_fsum's and atg_tu_fpre's NEAREST). */
	parameter NEAREST_ONLY = 0,
	parameter ONE_TAP = 0,
	parameter ENABLE_SAMPLER_MINMAX = 0
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	/* From atg_tu_cache */
	input wire tc_valid,
	output wire tc_ready,
	input wire [511:0] tc_texels,
	input wire [127:0] tc_wts,
	input wire [15:0] tc_tag,
	input wire [3:0] tc_mask,
	input wire [49:0] tc_ctl,
	input wire [1:0] tc_red_mode,
	input wire [127:0] tc_value,
	input wire tc_last,
	output wire idle,
	/* Return to the SU */
	output wire tr_valid,
	input wire tr_ready,
	output wire [15:0] tr_tag,
	output wire [511:0] tr_data,
	output wire tr_last
);
	localparam IDLE = 1'b0, RUN = 1'b1;
	localparam integer NT = (ONE_TAP != 0) ? 1 : 4;
	localparam integer LTW = NT * 32;
	integer i, i_b, i_c, i_tx, c;	/* i, i_b, i_c, i_tx: one per always block */

	/* RGB565 as RGBA8 (for the filtered operations). */
	function [31:0] x565;
		input [15:0] w;
		x565 = {8'hFF, w[4:0], w[4:2], w[10:5], w[10:9], w[15:11], w[15:13]};
	endfunction

	/* The component that swizzle code 3-6 (R, G, B, A) takes, by its bits
	 * 1:0. */
	function [1:0] zsrc;
		input [1:0] s;
		case (s)
		2'd3: zsrc = 2'd0;
		2'd0: zsrc = 2'd1;
		2'd1: zsrc = 2'd2;
		default: zsrc = 2'd3;
		endcase
	endfunction

	/* The texel of word g of a gather: 2, 3, 1, 0. */
	function [1:0] gtx;
		input [1:0] g;
		gtx = g == 2'd0 ? 2'd2 : g == 2'd1 ? 2'd3 : g == 2'd2 ? 2'd1 : 2'd0;
	endfunction

`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire rst_inv = !rst_n;

	reg st;
	reg [1:0] k;
	(* extract_reset = "no" *) reg [4*LTW-1:0] tx;
	(* extract_reset = "no" *) reg [127:0] wts;
	(* extract_reset = "no" *) reg [3:0] mask;
	(* extract_reset = "no" *) reg [49:0] ctl;
	(* extract_reset = "no" *) reg [1:0]  red_mode_q;
	(* extract_reset = "no" *) reg [127:0] val;
	(* extract_reset = "no" *) reg [15:0] tag;
	(* extract_reset = "no" *) reg last;
	reg mid;	/* a pass with more to follow taken, its last not yet */
	reg [2:0] nq;	/* last passes taken, quads not yet returned */
	(* extract_reset = "no" *) reg [639:0] acc;	/* the passes' sums: lane-major, 4 × 40 bits a lane */

	wire fifo_pop = tr_valid && tr_ready;
	wire take = tc_valid && tc_ready;
	wire [2:0] nq_n;
	wire [1:0] k_inc;
	wire nq_nc, k_nc;

	/* tc_ready is a register: from the next st, k and nq. */
	(* max_fanout = 64 *) reg rdy;
	wire rdy_d = !take && ((nq != 3'd4) || fifo_pop) && ((st == IDLE) || (st == RUN && k >= 2'd2));

	assign tc_ready = rdy;
	assign idle = st == IDLE && !mid && nq == 3'd0;

	/* nq + (a last pass taken) - (a quad returned) */
	am_add #(.W(3)) u_nq (.a(nq), .b({3{fifo_pop}}), .ci(take && !tc_ctl[4]), .s(nq_n),
		.co(nq_nc));
	am_add #(.W(2)) u_k (.a(k), .b(2'd0), .ci(1'b1), .s(k_inc), .co(k_nc));

	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			st <= IDLE;
			mid <= 1'b0;
			nq <= 3'd0;
			rdy <= 1'b1;
		end else if (sess_abort) begin
			st <= IDLE;
			mid <= 1'b0;
			nq <= 3'd0;
			rdy <= 1'b0;
		end else begin
			nq <= nq_n;
			rdy <= rdy_d;
			if (take) begin
				st <= RUN;
				mid <= tc_ctl[4];
			end else if (st == RUN && k == 2'd3)
				st <= IDLE;
		end
	end

	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv)
			k <= 2'd0;
		else if (sess_abort)
			k <= 2'd0;
		else if (take)
			k <= 2'd0;
		else if (st == RUN)
			k <= k_inc;
	end

	/* The pass's fields are taken in every cycle of tc_ready (the enables
	 * do not wait for tc_valid; a cycle without one goes to IDLE). */
	generate
	if (ONE_TAP == 0) begin : g_tx_full
		always @(posedge clk) begin
			for (i_tx = 0; i_tx < 32; i_tx = i_tx + 1)
				if (rdy)
					tx[i_tx*16 +: 16] <= tc_texels[i_tx*16 +: 16];
		end
	end else begin : g_tx_one
		always @(posedge clk) begin
			for (i_tx = 0; i_tx < 4; i_tx = i_tx + 1)
				if (rdy) begin
					tx[i_tx*32 +: 16]      <= tc_texels[i_tx*128 +: 16];
					tx[i_tx*32 + 16 +: 16] <= tc_texels[i_tx*128 + 16 +: 16];
				end
		end
	end
	endgenerate
	always @(posedge clk) begin
		for (i = 0; i < 8; i = i + 1)
			if (rdy)
				wts[i*16 +: 16] <= tc_wts[i*16 +: 16];
		for (i = 0; i < 8; i = i + 1)
			if (rdy)
				val[i*16 +: 16] <= tc_value[i*16 +: 16];
		if (rdy) begin
			ctl[15:0]  <= tc_ctl[15:0];
			ctl[31:16] <= tc_ctl[31:16];
			ctl[47:32] <= tc_ctl[47:32];
			ctl[49:48] <= tc_ctl[49:48];
			red_mode_q <= (ENABLE_SAMPLER_MINMAX != 0) ? tc_red_mode : 2'd0;
			mask <= tc_mask;
			last <= tc_last;
			tag <= tc_tag;
		end
	end
	wire issue = st == RUN;

	/* ---- P1: lane k (RGB565, R8 and R8G8 as RGBA8) ---- */
	wire [1:0] k_tx [0:2*NT-1];
	wire [1:0] k_wv [0:3];
	wire [LTW-1:0] lraw;
	wire [7:0] vkf = ctl[34:27];
	wire is_r8_base = (vkf == 8'h10);
	wire is_rg8_base = (vkf == 8'h18);
	wire [NT-1:0] ctl19_lo = {NT{ctl[19]}};
	wire [NT-1:0] ctl19_hi = {NT{ctl[19]}};
	wire [NT-1:0] is_r8_lo = {NT{is_r8_base}};
	wire [NT-1:0] is_r8_hi = {NT{is_r8_base}};
	wire [NT-1:0] is_rg8_hi = {NT{is_rg8_base}};
	wire [LTW-1:0] lt0;

	genvar gs;
	generate
	if (ONE_TAP == 0) begin : g_lraw_full
		for (gs = 0; gs < 8; gs = gs + 1) begin : g_lraw
			assign k_tx[gs] = k;
			assign lraw[gs*16 +: 16] = tx[{k_tx[gs], gs[2:0], 4'd0} +: 16];
		end
	end else begin : g_lraw_one
		for (gs = 0; gs < 2; gs = gs + 1) begin : g_lraw
			assign k_tx[gs] = k;
			assign lraw[gs*16 +: 16] = tx[{k_tx[gs], gs[0], 4'd0} +: 16];
		end
	end
	for (gs = 0; gs < 4; gs = gs + 1) begin : g_kwv
		assign k_wv[gs] = k;
	end
	for (gs = 0; gs < NT; gs = gs + 1) begin : g_lt0
		wire [31:0] w565 = x565(lraw[gs*32 +: 16]);
		assign lt0[gs*32 +: 16] = ctl19_lo[gs] ? w565[15:0] :
			is_r8_lo[gs] ? {8'd0, lraw[gs*32 +: 8]} : lraw[gs*32 +: 16];
		assign lt0[gs*32 + 16 +: 16] = ctl19_hi[gs] ? w565[31:16] :
			(is_r8_hi[gs] || is_rg8_hi[gs]) ? 16'hFF00 : lraw[gs*32 + 16 +: 16];
	end
	endgenerate

	reg v1;
	(* extract_reset = "no", shreg_extract = "no" *) reg [LTW-1:0] lt1;
	(* extract_reset = "no", shreg_extract = "no" *) reg [15:0] r565_1;
	(* extract_reset = "no", shreg_extract = "no" *) reg [31:0] wl1, vw1;
	(* extract_reset = "no", shreg_extract = "no" *) reg [49:0] ctl1;
	(* extract_reset = "no", shreg_extract = "no" *) reg mk1, fin1, last1;
	(* extract_reset = "no", shreg_extract = "no" *) reg [1:0] k1;
	(* extract_reset = "no", shreg_extract = "no" *) reg [15:0] tag1;
	always @(posedge clk) begin
		lt1 <= lt0;
		r565_1 <= lraw[15:0];
		wl1 <= {wts[{k_wv[1], 5'd16} +: 16], wts[{k_wv[0], 5'd0} +: 16]};
		vw1 <= {val[{k_wv[3], 5'd16} +: 16], val[{k_wv[2], 5'd0} +: 16]};
		ctl1 <= ctl;
		mk1 <= mask[k];
		fin1 <= !ctl[4];
		last1 <= last;
		k1 <= k;
		tag1 <= tag;
	end

	/* ---- The fields that go along: P1 → P20 ---- */
	/* {lt, r565, vw, ctl, mk, fin, last, k, tag}: LTW + 16 + 32 + 50 + 3 + 2 + 16 */
	localparam integer DL_TAG = 0;
	localparam integer DL_K   = 16;
	localparam integer DL_LST = 18;
	localparam integer DL_FIN = 19;
	localparam integer DL_MK  = 20;
	localparam integer DL_CTL = 21;
	localparam integer DL_VW  = 71;
	localparam integer DL_565 = 103;
	localparam integer DL_LT  = 119;
	localparam integer DW     = DL_LT + LTW;
	wire [DW-1:0] d1 = {lt1, r565_1, vw1, ctl1, mk1, fin1, last1, k1, tag1};
	(* extract_reset = "no" *) reg [DW-1:0] dl [2:20];
	reg [20:2] vd;
	always @(posedge clk) begin
		dl[2] <= d1;
		for (i = 3; i <= 20; i = i + 1)
			dl[i] <= dl[i - 1];
	end
	wire [3:0] dl_c13_18_w;
	wire [7:0] ctl19_c13_w;
	generate
	if (ONE_TAP == 0) begin : g_c13_full
		(* extract_reset = "no" *) reg [7:0] ctl19_c13;
		(* extract_reset = "no" *) reg [3:0] dl_c13_18_r;
		always @(posedge clk) begin
			dl_c13_18_r <= {4{dl[17][DL_CTL + 13]}};
			ctl19_c13 <= {8{dl[19][DL_CTL + 13]}};
		end
		assign dl_c13_18_w = dl_c13_18_r;
		assign ctl19_c13_w = ctl19_c13;
	end else begin : g_c13_one
		assign dl_c13_18_w = 4'd0;
		assign ctl19_c13_w = 8'd0;
	end
	endgenerate
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			v1 <= 1'b0;
			vd <= 19'd0;
		end else if (sess_abort) begin
			v1 <= 1'b0;
			vd <= 19'd0;
		end else begin
			v1 <= issue;
			vd <= {vd[19:2], v1};
		end
	end
	wire [49:0] ctl3 = dl[3][DL_CTL +: 50], ctl4 = dl[4][DL_CTL +: 50], ctl13 = dl[13][DL_CTL +: 50];
	wire [49:0] ctl16 = dl[16][DL_CTL +: 50], ctl20 = dl[20][DL_CTL +: 50];
	wire [LTW-1:0] lt4 = dl[4][DL_LT +: LTW], lt16 = dl[16][DL_LT +: LTW];
	wire [LTW-1:0] lt18 = dl[18][DL_LT +: LTW], lt20 = dl[20][DL_LT +: LTW];
	wire [15:0] r565_16 = dl[16][DL_565 +: 16];
	wire [31:0] vw20 = dl[20][DL_VW +: 32];
	wire [1:0] k12 = dl[12][DL_K +: 2], k13 = dl[13][DL_K +: 2];
	wire v12 = vd[12], v13 = vd[13];
	wire mk20 = dl[20][DL_MK], fin20_d = dl[20][DL_FIN], last20_d = dl[20][DL_LST];
	wire [1:0] k20_d = dl[20][DL_K +: 2];
	wire [15:0] tag20_d = dl[20][DL_TAG +: 16];

	wire [127:0] lt1_full;
	wire [127:0] lt18_full;
	generate
	if (ONE_TAP != 0) begin : g_lt_pad
		assign lt1_full  = {96'd0, lt1};
		assign lt18_full = {96'd0, lt18};
	end else begin : g_lt_full
		assign lt1_full  = lt1;
		assign lt18_full = lt18;
	end
	endgenerate

	/* ---- P1 → P5: Dref, the compares, the weights (atg_tu_fpre) ---- */
	wire [3:0] ok;	/* P4 */
	wire [67:0] w5;
	wire [16:0] wp5;
	wire [31:0] fa5;

	atg_tu_fpre #(.NEAREST(NEAREST_ONLY), .ONE_TAP(ONE_TAP)) pre (
		.clk(clk), .rst_n(rst_n), .i_vw(vw1), .i_lt(lt1_full), .i_wl(wl1), .i_bil(ENABLE_BILINEAR ? ctl1[0] : 1'b0), .i_p17(ctl1[17]),
		.i_p18(ctl1[18]), .i_d32(ctl1[1]), .i_d16(ctl1[34:27] == 8'h70), .i_op(ctl1[12:10]),
		.o_ok(ok), .o_w(w5), .o_wp(wp5), .o_fa(fa5)
	);

	/* ---- P4 → P5: the compares; the channels' bytes ---- */
	wire [31:0] by5_ch [0:3];
	wire [3:0] ok5_w;
	genvar gb_ch;
	generate
	if (ONE_TAP == 0) begin : g_by_full
		reg [127:0] by;	/* channel c, texel t: by[(c*4 + t)*8 +: 8] */
		reg [31:0] tw4;
		integer t;
		always @(*) begin
			for (c = 0; c < 4; c = c + 1)
				for (t = 0; t < 4; t = t + 1) begin
					tw4 = lt4[t*32 +: 32];
					if (ctl4[9])
						/* (pass, 0, 0, 1) as bytes */
						by[(c*4 + t)*8 +: 8] = c == 0 ? {8{ok[t]}} : c == 3 ? 8'hFF : 8'd0;
					else
						/* byte of channel c: RGBA8 c, BGRA8 swaps R and B */
						by[(c*4 + t)*8 +: 8] =
							tw4[(ctl4[1] && c != 1 && c != 3 ? 2 - c : c)*8 +: 8];
				end
		end

		reg [127:0] by5;
		reg [3:0] ok5;
		always @(posedge clk) begin
			by5 <= by;
			ok5 <= ok;
		end
		for (gb_ch = 0; gb_ch < 4; gb_ch = gb_ch + 1) begin : g_by5_out
			assign by5_ch[gb_ch] = by5[gb_ch*32 +: 32];
		end
		assign ok5_w = ok5;
	end else begin : g_by_one
		reg [31:0] by_s0;	/* channel c, texel 0: by_s0[c*8 +: 8] */
		reg [31:0] tw4;
		always @(*) begin
			tw4 = lt4[31:0];
			for (c = 0; c < 4; c = c + 1) begin
				if (ctl4[9])
					by_s0[c*8 +: 8] = c == 0 ? {8{ok[0]}} : c == 3 ? 8'hFF : 8'd0;
				else
					by_s0[c*8 +: 8] =
						tw4[(ctl4[1] && c != 1 && c != 3 ? 2 - c : c)*8 +: 8];
			end
		end

		reg [31:0] by5_s0;
		always @(posedge clk)
			by5_s0 <= by_s0;
		for (gb_ch = 0; gb_ch < 4; gb_ch = gb_ch + 1) begin : g_by5_out
			assign by5_ch[gb_ch] = {24'd0, by5_s0[gb_ch*8 +: 8]};
		end
		assign ok5_w = 4'd0;
	end
	endgenerate

	/* ---- P5 → P13: the sums (atg_tu_fsum a channel), written in P13 ---- */
	wire [39:0] rr [0:3];
	wire [39:0] rr_acc [0:3];
	wire [39:0] rr_rnd [0:3];
	/* lane k's sums, read in P12 (the lane's previous pass wrote them 4 or
	 * more cycles before) */
	reg [159:0] al;
	always @(posedge clk)
		al <= k12 == 2'd0 ? acc[159:0] : k12 == 2'd1 ? acc[319:160] :
			k12 == 2'd2 ? acc[479:320] : acc[639:480];
	reg [39:0] rr14 [0:3];
	genvar gc;
	generate
	if (ENABLE_SAMPLER_MINMAX != 0) begin : g_mm_pipe
		(* extract_reset = "no" *) reg [1:0] rm_p [1:13];
		integer rm_i;
		always @(posedge clk) begin
			rm_p[1] <= red_mode_q;
			for (rm_i = 2; rm_i <= 13; rm_i = rm_i + 1)
				rm_p[rm_i] <= rm_p[rm_i - 1];
		end
		for (gc = 0; gc < 4; gc = gc + 1) begin : g_mm_ch
			wire [3:0] mm_act = (NEAREST_ONLY != 0) ? 4'b0001 : {
				(w5[67:51] != 17'd0) && (wp5 != 17'd0),
				(w5[50:34] != 17'd0) && (wp5 != 17'd0),
				(w5[33:17] != 17'd0) && (wp5 != 17'd0),
				(w5[16:0]  != 17'd0) && (wp5 != 17'd0)
			};
			wire mm_is_min5 = (rm_p[5] == 2'd1);
			wire mm_is_min6 = (rm_p[6] == 2'd1);
			wire mm_is_min7 = (rm_p[7] == 2'd1);
			(* extract_reset = "no" *) reg [3:0]  mm_act_r;
			(* extract_reset = "no" *) reg [31:0] mm_by6_r;
			(* extract_reset = "no" *) reg [7:0]  mm_m01_r, mm_m23_r;
			(* extract_reset = "no" *) reg        mm_ma6_r;
			wire [7:0] mb0 = mm_act_r[0] ? mm_by6_r[0  +: 8] : (mm_is_min6 ? 8'hFF : 8'h00);
			wire [7:0] mb1 = mm_act_r[1] ? mm_by6_r[8  +: 8] : (mm_is_min6 ? 8'hFF : 8'h00);
			wire [7:0] mb2 = mm_act_r[2] ? mm_by6_r[16 +: 8] : (mm_is_min6 ? 8'hFF : 8'h00);
			wire [7:0] mb3 = mm_act_r[3] ? mm_by6_r[24 +: 8] : (mm_is_min6 ? 8'hFF : 8'h00);
			wire [7:0] m01 = mm_is_min6 ? ((mb0 < mb1) ? mb0 : mb1) : ((mb0 > mb1) ? mb0 : mb1);
			wire [7:0] m23 = mm_is_min6 ? ((mb2 < mb3) ? mb2 : mb3) : ((mb2 > mb3) ? mb2 : mb3);
			wire [7:0] m03 = mm_is_min7 ? ((mm_m01_r < mm_m23_r) ? mm_m01_r : mm_m23_r) : ((mm_m01_r > mm_m23_r) ? mm_m01_r : mm_m23_r);
			(* extract_reset = "no" *) reg [8:0] mm_d [8:13];
			integer mi;
			always @(posedge clk) begin
				mm_act_r <= mm_act;
				mm_by6_r <= by5_ch[gc];
				mm_m01_r <= m01;
				mm_m23_r <= m23;
				mm_ma6_r <= |mm_act_r;
				mm_d[8]  <= {mm_ma6_r, m03};
				for (mi = 9; mi <= 13; mi = mi + 1)
					mm_d[mi] <= mm_d[mi - 1];
			end
			wire       p_any13   = mm_d[13][8];
			wire [7:0] p_val13   = mm_d[13][7:0];
			wire       prev_any  = ctl13[5] && al[gc*40];
			wire [7:0] prev_val  = al[gc*40 + 32 +: 8];
			wire       is_min13  = (rm_p[13] == 2'd1);
			wire [7:0] comb_val  = (p_any13 && prev_any) ?
				(is_min13 ? ((p_val13 < prev_val) ? p_val13 : prev_val) :
				            ((p_val13 > prev_val) ? p_val13 : prev_val)) :
				p_any13 ? p_val13 : prev_val;
			wire       comb_any  = p_any13 || prev_any;
			wire       use_mm13  = (rm_p[13] == 2'd1) || (rm_p[13] == 2'd2);
			assign rr_acc[gc] = use_mm13 ? {comb_val, 31'd0, comb_any} : rr[gc];
			assign rr_rnd[gc] = use_mm13 ? {comb_any ? comb_val : 8'd0, 32'd0} : rr[gc];
		end
	end else begin : g_no_mm_pipe
		for (gc = 0; gc < 4; gc = gc + 1) begin : g_no_mm_ch
			assign rr_acc[gc] = rr[gc];
			assign rr_rnd[gc] = rr[gc];
		end
	end
	for (gc = 0; gc < 4; gc = gc + 1) begin : g_acc
		atg_tu_fsum #(.NEAREST(NEAREST_ONLY)) sum (
			.clk(clk), .rst_n(rst_n), .i_by(by5_ch[gc]), .i_w(w5), .i_wp(wp5), .i_al(al[gc*40 +: 40]), .i_by_hi(by5_ch[gc]),
			.i_acc({4{ctl13[5]}}), .o_rr(rr[gc])
		);
		always @(posedge clk)
			rr14[gc] <= rr_rnd[gc];
	end
	endgenerate
	wire [159:0] rr_all = {rr_acc[3], rr_acc[2], rr_acc[1], rr_acc[0]};
	wire [3:0] acc_lwe12 = {
		v12 && (k12 == 2'd3),
		v12 && (k12 == 2'd2),
		v12 && (k12 == 2'd1),
		v12 && (k12 == 2'd0)
	};
	reg [9:0] acc_we0_r, acc_we1_r, acc_we2_r, acc_we3_r;
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			acc_we0_r <= 10'd0;
			acc_we1_r <= 10'd0;
			acc_we2_r <= 10'd0;
			acc_we3_r <= 10'd0;
		end else if (sess_abort) begin
			acc_we0_r <= 10'd0;
			acc_we1_r <= 10'd0;
			acc_we2_r <= 10'd0;
			acc_we3_r <= 10'd0;
		end else begin
			for (i_b = 0; i_b < 10; i_b = i_b + 1) begin
				acc_we0_r[i_b] <= acc_lwe12[0];
				acc_we1_r[i_b] <= acc_lwe12[1];
				acc_we2_r[i_b] <= acc_lwe12[2];
				acc_we3_r[i_b] <= acc_lwe12[3];
			end
		end
	end
	always @(posedge clk) begin
		for (i = 0; i < 10; i = i + 1) begin
			if (acc_we0_r[i])
				acc[0 + i*16 +: 16] <= rr_all[i*16 +: 16];
			if (acc_we1_r[i])
				acc[160 + i*16 +: 16] <= rr_all[i*16 +: 16];
			if (acc_we2_r[i])
				acc[320 + i*16 +: 16] <= rr_all[i*16 +: 16];
			if (acc_we3_r[i])
				acc[480 + i*16 +: 16] <= rr_all[i*16 +: 16];
		end
	end

	reg [31:0] fa6 [6:16];
	always @(posedge clk) begin
		fa6[6] <= fa5;
		for (i = 7; i <= 16; i = i + 1)
			fa6[i] <= fa6[i - 1];
	end
	wire [31:0] fa16 = fa6[16];
	wire [3:0] ok18_w, ok20_w;
	generate
	if (ONE_TAP == 0) begin : g_ok_pipe
		reg [3:0] ok6 [6:20];
		integer i_ok;
		always @(posedge clk) begin
			ok6[6] <= ok5_w;
			for (i_ok = 7; i_ok <= 20; i_ok = i_ok + 1)
				ok6[i_ok] <= ok6[i_ok - 1];
		end
		assign ok18_w = ok6[18];
		assign ok20_w = ok6[20];
	end else begin : g_no_ok_pipe
		assign ok18_w = 4'd0;
		assign ok20_w = 4'd0;
	end
	endgenerate


	/* ---- P14 → P20, per channel: A × 0x0101010101 = (A × 257) × 65537
	 * + A × 2^32 (P15-P16), or the other conversions' integers (P16 → P17);
	 * then rnd81: p × 2^(n + eb − 127) as fp32 rounded to nearest even, n
	 * the msb position (80 − lz, P18), eb 55, the LOD query 119, RGB565's
	 * G 49, R and B 47 (the codes 0-3); p << lz (P19); the rounding and
	 * the exponent eb + n (+ 1 on a carry) (P20). ---- */
	/* gather's component and byte, from P15's fields into P16 (the
	 * selections are registered: they drive every bit of the four
	 * channels' integers) */
	wire [49:0] ctl15 = dl[15][DL_CTL +: 50];
	wire [1:0] gsel16_w;
	generate
	if (ONE_TAP == 0) begin : g_gsel
		reg [2:0] gsw15;
		reg [1:0] gsrc15;
		reg [1:0] gsel16;
		always @(*) begin
			case (ctl15[15:14])
			2'd0: gsw15 = ctl15[38:36];
			2'd1: gsw15 = ctl15[41:39];
			2'd2: gsw15 = ctl15[44:42];
			default: gsw15 = ctl15[47:45];
			endcase
			gsrc15 = gsw15 >= 3'd3 && gsw15 <= 3'd6 ? zsrc(gsw15[1:0]) : ctl15[15:14];
		end
		always @(posedge clk)
			gsel16 <= ctl15[1] && !gsrc15[0] ? gsrc15 ^ 2'd2 : gsrc15;
		assign gsel16_w = gsel16;
	end else begin : g_no_gsel
		assign gsel16_w = 2'd0;
	end
	endgenerate
	reg [127:0] rn20;
	generate
	for (gc = 0; gc < 4; gc = gc + 1) begin : g_cv
		wire [31:0] rn;
		wire [2:0] rnd_sel;
		wire [23:0] rnd_g24;
		wire [7:0] rnd_gb;
		if (ONE_TAP == 0) begin : g_rnd_full
			wire [31:0] gtw = lt16[gtx(gc)*32 +: 32];
			assign rnd_sel =
				ctl15[2] ? 3'd1 : ctl15[13] ? (ctl15[8] ? 3'd2 : 3'd3) :
				ctl15[8] && !ctl15[9] && gc == 0 ? 3'd4 :
				ctl15[19] && ctl15[3] && gc == 1 ? 3'd5 :
				ctl15[19] && ctl15[3] && gc != 3 ? 3'd6 : 3'd0;
			assign rnd_g24 = gtw[23:0];
			assign rnd_gb  = gtw[gsel16_w*8 +: 8];
		end else begin : g_rnd_one
			assign rnd_sel =
				ctl15[2] ? 3'd1 :
				ctl15[8] && !ctl15[9] && gc == 0 ? 3'd4 :
				ctl15[19] && ctl15[3] && gc == 1 ? 3'd5 :
				ctl15[19] && ctl15[3] && gc != 3 ? 3'd6 : 3'd0;
			assign rnd_g24 = 24'd0;
			assign rnd_gb  = 8'd0;
		end

		atg_tu_frnd #(
			.NEAREST(NEAREST_ONLY),
			.ONE_TAP(ONE_TAP),
			.CH_IDX(gc)
		) rnd (
			.clk(clk), .rst_n(rst_n), .i_rr(rr14[gc]),
			.i_sel(rnd_sel),
			.i_fx(fa16[(gc % 2)*16 +: 16]), .i_g24(rnd_g24), .i_gb(rnd_gb),
			.i_d24(lt16[23:0]), .i_c6(r565_16[10:5]),
			.i_c5(gc == 0 ? r565_16[15:11] : r565_16[4:0]), .o_rn(rn)
		);
		always @(*)
			rn20[gc*32 +: 32] = rn;
	end
	endgenerate

	/* ---- P18 → P20 → P21: the lane's words (atg_tu_fword, 2-stage pre-decode) ---- */
	wire [127:0] res;

	atg_tu_fword #(.ONE_TAP(ONE_TAP)) word (
		.clk(clk), .i_rn(rn20), .i_lt18(lt18_full), .i_vw18(dl[18][DL_VW +: 32]),
		.i_ok18(ok18_w), .i_ctl18(dl[18][DL_CTL +: 50]), .i_c13_dup(dl_c13_18_w), .i_mk18(dl[18][DL_MK]), .o_res(res)
	);

	(* extract_reset = "no" *) reg [127:0] res19;
	reg v19;
	reg outq_vld19;
	(* extract_reset = "no" *) reg fin19, last19;
	(* extract_reset = "no" *) reg [1:0] k19;
	(* extract_reset = "no" *) reg [15:0] tag19;
	wire [2:0] asmb_lwe19 = {
		vd[20] && fin20_d && (k20_d == 2'd2),
		vd[20] && fin20_d && (k20_d == 2'd1),
		vd[20] && fin20_d && (k20_d == 2'd0)
	};
	reg [7:0] asmb_we0_r, asmb_we1_r, asmb_we2_r;
	always @(posedge clk) begin
		res19 <= res;
		fin19 <= fin20_d;
		last19 <= last20_d;
		k19 <= k20_d;
		tag19 <= tag20_d;
	end
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			v19 <= 1'b0;
			outq_vld19 <= 1'b0;
			asmb_we0_r <= 8'd0;
			asmb_we1_r <= 8'd0;
			asmb_we2_r <= 8'd0;
		end else if (sess_abort) begin
			v19 <= 1'b0;
			outq_vld19 <= 1'b0;
			asmb_we0_r <= 8'd0;
			asmb_we1_r <= 8'd0;
			asmb_we2_r <= 8'd0;
		end else begin
			v19 <= vd[20];
			outq_vld19 <= vd[20] && fin20_d && (k20_d == 2'd3);
			for (i_c = 0; i_c < 8; i_c = i_c + 1) begin
				asmb_we0_r[i_c] <= asmb_lwe19[0];
				asmb_we1_r[i_c] <= asmb_lwe19[1];
				asmb_we2_r[i_c] <= asmb_lwe19[2];
			end
		end
	end

	/* ---- The quad's words; the FIFO of returned quads ---- */
	(* extract_reset = "no" *) reg [383:0] asmb;	/* lanes 0-2 */
	always @(posedge clk) begin
		for (i = 0; i < 8; i = i + 1) begin
			if (asmb_we0_r[i])
				asmb[0 + i*16 +: 16] <= res19[i*16 +: 16];
			if (asmb_we1_r[i])
				asmb[128 + i*16 +: 16] <= res19[i*16 +: 16];
			if (asmb_we2_r[i])
				asmb[256 + i*16 +: 16] <= res19[i*16 +: 16];
		end
	end

	wire [528:0] fo;
	wire f_in_ready;
	wire [2:0] f_count;

	atg_tu_outq #(.W(529)) outq (
		.clk(clk), .rst_n(rst_n), .flush(sess_abort), .in_valid(outq_vld19),
		.in_ready(f_in_ready), .in_data({last19, tag19, res19, asmb}), .out_valid(tr_valid),
		.out_ready(tr_ready), .out_data(fo), .count(f_count)
	);
	assign tr_data = fo[511:0];
	assign tr_tag = fo[527:512];
	assign tr_last = fo[528];

	wire unused_ok = &{1'b0, tc_texels, ctl3, ctl4, ctl13, ctl15, ctl16, ctl20, lt16, lt20, vw20, mk20,
		ok, ok5_w, ok18_w, ok20_w, dl_c13_18_w, ctl19_c13_w, gsel16_w,
		nq_nc, k_nc, f_in_ready, f_count, last1, v13, k13, vd[19:14], vd[11:2], v19, fin19, k19};
endmodule

`default_nettype wire
`endif
