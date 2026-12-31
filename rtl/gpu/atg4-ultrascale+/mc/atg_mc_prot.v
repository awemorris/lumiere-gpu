`ifdef SYNTH_ASIC
/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_prot: the grant of the MC's root and the session protection
 * check (spec/gpu/mc/atg_mc_prot.md, docs/ghci.md section 11.6).
 *
 * Inputs: the complete request of the tree's assembly buffer (A) and, with
 * HAS_DC, that of the display controller's own entry (D); both as header
 * and data flits (spec/common/am_amb_to_rt.md; with HAS_PROT the header
 * carries chk at bit 3 and tbl and the slot after the byte enables).  It
 * grants one request per cycle to the AXI master (g_*) or refuses one
 * (bad, one cycle; the root then sends its error response).  Nothing is
 * granted or refused while err_busy (a refusal's response waits).
 *
 * Without HAS_PROT: A and D are checked against the aperture and the VRAM
 * window only, as before.
 *
 * With HAS_PROT:
 *   - A write into [tbase, + the table's bytes) without tbl is refused
 *     (protection), whatever chk says; tbase = 0: no table.
 *   - A request with chk goes from A to the judge stage J (one cycle), where
 *     the granule g = address >> 12 is looked up in the PLB (PLB lines of
 *     the protection table, fully associative, round-robin) and in the
 *     grant CAM (atg_mc_grant) at the same time.  Allowed: own (the byte's
 *     slot is the request's, not a write to a read-only byte), public (a
 *     read of a byte with [7]), or a grant.  Refused: g outside [G0, G1),
 *     tbase = 0, or a PLB hit that allows nothing.  A miss moves to the
 *     park P, which reads the table's line from memory (a walk: client
 *     0xFF, its response comes back on w_*), fills the PLB and is judged
 *     again; a walk's AXI error refuses it (bad_mem).  While P waits, the
 *     requests of other clients pass; a client with a request in J or P has
 *     its later requests wait (order per client).
 *   - Judgements are not used in a cycle where the PLB or the CAM changes
 *     (a fill, inv_valid, gw_valid): they are made again a cycle later.
 *   - inv_valid invalidates the PLB lines that overlap the granules
 *     [inv_g, inv_g + inv_n) (inv_n = 0: all).  An overlapping invalidation
 *     while a walk is out makes that walk's line stale: it is not filled
 *     and is read again; inv_pending is 1 from then until a walk's line is
 *     filled or P leaves (the firmware waits for 0 before its next
 *     invalidation).
 *   - The requests of RMW_MASK's clients (the atomic unit) are judged as
 *     writes.
 *
 * Priorities: D, then the walk, then J or P, then A.  rst_n and flush
 * empty J, P, the PLB and the CAM.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_prot #(
	parameter HAS_PROT = 0,
	parameter HAS_PMEM = 0,
	parameter HAS_DC = 0,	/* D: the root client's own entry */
	parameter NCLIENT = 2,
	parameter [NCLIENT-1:0] RMW_MASK = {NCLIENT{1'b0}},
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter VRAM_AW = 32,
	parameter [ADDR_W-1:0] VRAM_BASE = {ADDR_W{1'b0}},
	parameter [ADDR_W-1:0] LOCAL_BASE = {ADDR_W{1'b0}},
	parameter [ADDR_W-1:0] LOCAL_BYTES = {ADDR_W{1'b0}},
	parameter RW = 1,	/* route bits */
	parameter PLB = 4,	/* PLB lines */
	parameter PLB_W = 2,	/* clog2(PLB) */
	parameter NGRANT = 8,
	parameter GIDX_W = 3,	/* clog2(NGRANT) */
	parameter ROOT_KEEP = 0
) (
	input wire clk,
	input wire rst_n,
	input wire flush,

	/* A: the tree's request (held until a_take). */
	input wire a_valid,
	input wire [LINE_BYTES*8-1:0] a_head,
	input wire [LINE_BYTES*8-1:0] a_data,
	input wire a_ap,
	input wire a_atom,
	output wire a_take,

	/* D: the display controller's request (HAS_DC). */
	input wire d_valid,
	input wire [LINE_BYTES*8-1:0] d_head,
	input wire [LINE_BYTES*8-1:0] d_data,
	input wire d_ap,
	output wire d_take,

	input wire [ADDR_W-1:0] aperture_base,
	input wire [ADDR_W-1:0] aperture_limit,

	/* To am_axi_master. */
	output wire g_valid,
	input wire g_ready,
	output wire g_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] g_line,
	output wire [LINE_BYTES-1:0] g_be,
	output wire [LINE_BYTES*8-1:0] g_wdata,
	output wire [16+RW-1:0] g_user,
	output wire g_nc,
	output wire g_atom,

	/* Refusals and the requests that left the root. */
	input wire err_busy,
	output wire bad,
	output wire [20+RW+(VRAM_AW-LINE_SHIFT)+LINE_BYTES+7-1:0] bad_head,
	output wire [ADDR_W-LINE_SHIFT-1:0] bad_line,
	output wire bad_prot,
	output wire bad_mem,
	output wire bad_nofault,
	output wire done,	/* a request was granted to AXI or refused (not a walk) */
	output wire done_chk,	/* ... and it had chk */

	/* The walk's response (the AXI master's response with client 0xFF). */
	input wire w_valid,
	input wire w_error,
	input wire [LINE_BYTES*8-1:0] w_rdata,

	/* From the CP. */
	input wire [ADDR_W-1:0] tbase,
	input wire inv_valid,
	input wire [ADDR_W-13:0] inv_g,
	input wire [31:0] inv_n,
	output wire inv_pending,
	input wire gw_valid,
	input wire [GIDX_W-1:0] gw_idx,
	input wire [73:0] gw_data,

	/* PA-level protected memory (HAS_PMEM) & display flip check */
	input wire dc_prot_allow,
	input wire disp_prot_chk_valid,
	input wire [ADDR_W-1:0] disp_prot_chk_pa,
	output wire disp_prot_chk_ready,
	output wire disp_prot_chk_hit
);
	localparam P = HAS_PROT != 0;
	localparam PM = (HAS_PMEM != 0) && (HAS_PROT == 0);
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LB = LINE_BYTES * 8;
	localparam LAW = VRAM_AW - LINE_SHIFT;
	localparam HW = 20 + RW + LAW + LINE_BYTES;
	localparam HPW = HW + 7;	/* the header bits kept: up to tbl and the slot */
	localparam EXTHW = HPW + 10;	/* +{req_exec_type[1:0], req_session[3:0], CLIENT_HI[3:0]} */
	localparam GW = ADDR_W - 12;	/* granule number bits */
	localparam GS = 12 - LINE_SHIFT;	/* line bits inside a granule */
	localparam TAGW = GW - LINE_SHIFT;	/* PLB tag: the table's line index */
	localparam [ADDR_W:0] PM_LOCAL_END = {1'b0, LOCAL_BASE} + {1'b0, LOCAL_BYTES};
	localparam [GW-1:0] PM_G0 = LOCAL_BASE[ADDR_W-1:12];
	localparam [ADDR_W:0] PM_NGRAN = {1'b0, LOCAL_BYTES} >> 12;
	localparam [ADDR_W:0] PM_BYTES_RAW = (PM_NGRAN + {{(ADDR_W-2){1'b0}}, 3'd7}) >> 3;
	localparam [ADDR_W:0] PM_TBYTES = (LOCAL_BYTES != {ADDR_W{1'b0}}) ?
		(((PM_BYTES_RAW + {{(ADDR_W+1-12){1'b0}}, 12'hFFF}) >> 12) << 12) : {(ADDR_W+1){1'b0}};

	/* ------------------------------------------------ header fields */

	function [LA_W-1:0] line_of;
		input [LAW-1:0] off;	/* the header's line inside the window */
		begin
			line_of = {LA_W{1'b0}};
			line_of[LAW-1:0] = off;
			if (VRAM_AW < ADDR_W)
				line_of = line_of | (VRAM_BASE[ADDR_W-1:LINE_SHIFT] &
					~{{(ADDR_W-VRAM_AW){1'b0}}, {LAW{1'b1}}});
		end
	endfunction

	function rmw_of;
		input [7:0] client;
		integer k;
		begin
			rmw_of = 1'b0;
			for (k = 0; k < NCLIENT; k = k + 1)
				if (client == k[7:0])
					rmw_of = RMW_MASK[k];
		end
	endfunction

	/* -------------------------------------- the table and its range */

	wire [GW-1:0] g0_w = aperture_base[ADDR_W-1:12];
	wire [ADDR_W:0] lim_up;
	wire lim_up_co;
	am_add #(.W(ADDR_W+1)) lim_up_add (
		.a({1'b0, aperture_limit}), .b({{(ADDR_W+1-12){1'b0}}, 12'hFFF}), .ci(1'b0),
		.s(lim_up), .co(lim_up_co)
	);
	wire [GW:0] g1_w = lim_up[ADDR_W:12];

	reg [GW-1:0] g0_r;
	reg [GW-1:0] g0_plb_r;
	reg [GW:0] g1_r;
	reg [ADDR_W-1:0] tbase_s1, tbase_r;
	reg [ADDR_W-1:0] tbase_w_r;
	reg [LA_W:0] tbase_line_ceil_r;
	reg tb_on_s1, tb_on_r;
	reg [GW:0] g_diff_s2;
	reg [ADDR_W:0] tbytes_s3;
	reg [ADDR_W:0] tend_r;
	reg [LA_W+1:0] tend_line_ceil_r;

	/* The table's bytes: one per granule of [G0, G1), rounded up to 4 KiB. */
	wire [GW:0] g_diff;
	wire g_diff_bo;
	am_sub #(.W(GW+1)) g_diff_sub (
		.a(g1_r), .b({1'b0, g0_r}), .bi(1'b0), .d(g_diff), .bo(g_diff_bo)
	);
	wire [ADDR_W:0] tgran;
	wire tgran_co;
	am_add #(.W(ADDR_W+1)) tgran_add (
		.a({{(ADDR_W-GW){1'b0}}, g_diff_s2}), .b({{(ADDR_W+1-12){1'b0}}, 12'hFFF}), .ci(1'b0),
		.s(tgran), .co(tgran_co)
	);
	wire [ADDR_W:0] tbytes = {tgran[ADDR_W:12], 12'd0};
	wire [ADDR_W:0] tend;
	wire tend_co;
	am_add #(.W(ADDR_W+1)) tend_add (
		.a({1'b0, tbase_s1}), .b(tbytes_s3), .ci(1'b0), .s(tend), .co(tend_co)
	);
	wire [LA_W:0] tbase_line_ceil_w;
	wire tbase_ceil_co;
	am_add #(.W(LA_W+1)) tbase_ceil_add (
		.a({1'b0, tbase_s1[ADDR_W-1:LINE_SHIFT]}), .b({(LA_W+1){1'b0}}),
		.ci(|tbase_s1[LINE_SHIFT-1:0]), .s(tbase_line_ceil_w), .co(tbase_ceil_co)
	);
	wire [LA_W+1:0] tend_line_ceil_w;
	wire tend_ceil_co;
	am_add #(.W(LA_W+2)) tend_ceil_add (
		.a({1'b0, tend[ADDR_W:LINE_SHIFT]}), .b({(LA_W+2){1'b0}}),
		.ci(|tend[LINE_SHIFT-1:0]), .s(tend_line_ceil_w), .co(tend_ceil_co)
	);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			g0_r <= {GW{1'b0}};
			g0_plb_r <= {GW{1'b0}};
			g1_r <= {(GW+1){1'b0}};
			tbase_s1 <= {ADDR_W{1'b0}};
			tbase_r <= {ADDR_W{1'b0}};
			tbase_w_r <= {ADDR_W{1'b0}};
			tbase_line_ceil_r <= {(LA_W+1){1'b0}};
			tb_on_s1 <= 1'b0;
			tb_on_r <= 1'b0;
			g_diff_s2 <= {(GW+1){1'b0}};
			tbytes_s3 <= {(ADDR_W+1){1'b0}};
			tend_r <= {(ADDR_W+1){1'b0}};
			tend_line_ceil_r <= {(LA_W+2){1'b0}};
		end else begin
			g0_r <= g0_w;
			g0_plb_r <= g0_w;
			g1_r <= g1_w;
			tbase_s1 <= tbase;
			tbase_r <= tbase_s1;
			tbase_w_r <= tbase_s1;
			tbase_line_ceil_r <= tbase_line_ceil_w;
			tb_on_s1 <= P && (tbase != {ADDR_W{1'b0}});
			tb_on_r <= tb_on_s1;
			g_diff_s2 <= g_diff;
			tbytes_s3 <= tbytes;
			tend_r <= tend;
			tend_line_ceil_r <= tend_line_ceil_w;
		end
	end

	wire [GW-1:0] g0 = g0_r;
	wire [GW:0] g1 = g1_r;
	wire tb_on = tb_on_r;

	localparam integer CMP_NC = (ADDR_W + 1 + 4) / 5;

	/* Balanced 3-level 4-bit nibble unsigned compare (<= 5 cmos3 for <= 33 bits). */
	function cmp_lt_chunked;
		input [ADDR_W:0] lhs;
		input [ADDR_W:0] rhs;
		reg [15:0] lt_c, eq_c;
		reg [7:0] lt_2, eq_2;
		reg [3:0] lt_4, eq_4;
		reg [1:0] lt_8, eq_8;
		integer ci, bi, ri;
		reg [3:0] lc, rc;
		begin
			lt_c = 16'd0;
			eq_c = 16'hFFFF;
			for (ci = 0; ci < 16; ci = ci + 1) begin
				bi = ci * 4;
				lc = 4'd0;
				rc = 4'd0;
				for (ri = 0; ri < 4; ri = ri + 1) begin
					if ((bi + ri) <= ADDR_W) begin
						lc[ri] = lhs[bi + ri];
						rc[ri] = rhs[bi + ri];
					end
				end
				lt_c[ci] = (lc < rc);
				eq_c[ci] = (lc == rc);
			end
			for (ci = 0; ci < 8; ci = ci + 1) begin
				lt_2[ci] = lt_c[2*ci+1] || (eq_c[2*ci+1] && lt_c[2*ci]);
				eq_2[ci] = eq_c[2*ci+1] && eq_c[2*ci];
			end
			for (ci = 0; ci < 4; ci = ci + 1) begin
				lt_4[ci] = lt_2[2*ci+1] || (eq_2[2*ci+1] && lt_2[2*ci]);
				eq_4[ci] = eq_2[2*ci+1] && eq_2[2*ci];
			end
			for (ci = 0; ci < 2; ci = ci + 1) begin
				lt_8[ci] = lt_4[2*ci+1] || (eq_4[2*ci+1] && lt_4[2*ci]);
				eq_8[ci] = eq_4[2*ci+1] && eq_4[2*ci];
			end
			cmp_lt_chunked = lt_8[1] || (eq_8[1] && lt_8[0]);
			if (eq_8[0] && 1'b0) cmp_lt_chunked = 1'b0;
		end
	endfunction

	function tw_bad_of;
		input [LB-1:0] h;
		input [LA_W-1:0] line;
		reg [ADDR_W:0] a;
		begin
			a = {1'b0, line, {LINE_SHIFT{1'b0}}};
`ifdef MUT_PROT_TBL
			tw_bad_of = 1'b0;
`else
			tw_bad_of = tb_on && h[1] && !h[HW] &&
				!cmp_lt_chunked(a, {1'b0, tbase_r}) && cmp_lt_chunked(a, tend_r);
`endif
		end
	endfunction

	/* --------------------------------------------------- A and D */

	wire [LA_W-1:0] a_line = line_of(a_head[20+RW +: LAW]);
	wire [LA_W-1:0] d_line = line_of(d_head[20+RW +: LAW]);

	wire [GW-1:0] a_g = a_line[LA_W-1:GS];
	wire [ADDR_W:0] a_g_ext = {{(ADDR_W+1-GW){1'b0}}, a_g};
	wire [ADDR_W:0] g0_ext  = {{(ADDR_W+1-GW){1'b0}}, g0};
	wire [ADDR_W:0] g1_ext  = {{(ADDR_W-GW){1'b0}}, g1};
	wire a_rng = tb_on && !cmp_lt_chunked(a_g_ext, g0_ext) && cmp_lt_chunked(a_g_ext, g1_ext);
	wire [GW-1:0] a_idx;
	wire a_idx_bo;
	am_sub #(.W(GW)) a_idx_sub (.a(a_g), .b(g0), .bi(1'b0), .d(a_idx), .bo(a_idx_bo));

	wire [LA_W:0] a_line_ext = {1'b0, a_line};
	wire [LA_W:0] a_sub_tb_unused, a_sub_te_unused;
	wire a_lt_tb_bo, a_lt_te_bo;
	am_sub #(.W(LA_W+1)) a_tb_sub (.a(a_line_ext), .b(tbase_line_ceil_r), .bi(1'b0), .d(a_sub_tb_unused), .bo(a_lt_tb_bo));
	am_sub #(.W(LA_W+1)) a_te_sub (.a(a_line_ext), .b(tend_line_ceil_r[LA_W:0]), .bi(1'b0), .d(a_sub_te_unused), .bo(a_lt_te_bo));
	wire a_ge_tb = !a_lt_tb_bo;
	wire a_lt_te = tend_line_ceil_r[LA_W+1] || a_lt_te_bo;

	wire a_inside = a_ap && !a_head[2];
`ifdef MUT_PROT_TBL
	wire a_tw = 1'b0;
`else
	wire a_tw = tb_on && a_head[1] && !a_head[HW] && a_ge_tb && a_lt_te;
`endif
	wire unused_tw_fn = tb_on && (&{1'b0, tw_bad_of(a_head, a_line)});
`ifdef MUT_PROT_NOCHK
	wire a_chk = 1'b0;
`else
	wire a_chk = P && a_head[3];
`endif
	wire a_direct = !a_chk || !a_inside || a_tw;
	wire a_isbad = !a_inside || a_tw;
	wire d_on = HAS_DC != 0 && d_valid;
	wire d_inside = d_ap && !d_head[2];

	/* ------------------------------------------------ J, P, D_r, AD_r */

	localparam integer SL_W = 7;
	localparam integer N_SL = (LB + SL_W - 1) / SL_W;
	localparam integer N_GRP = 10;
	localparam integer SL_PER_GRP = (N_SL + N_GRP - 1) / N_GRP;
	localparam integer HD_SL_W = 7;
	localparam integer N_HD_SL = (HPW + LA_W + HD_SL_W - 1) / HD_SL_W;
	localparam integer HD_PER_GRP = (N_HD_SL + N_GRP - 1) / N_GRP;
	localparam [GW-1:0] GW_ZERO = {GW{1'b0}};

	/* Hierarchy-preserved probes at module scope for testbench compatibility */
	wire j_v, p_v, p_walk, sel_w;
	wire [7:0] p_client;

	generate
	if (PM) begin : g_pmem
		localparam [2:0] PM_IDLE      = 3'd0,
		                 PM_LK1       = 3'd1,
		                 PM_LK2       = 3'd2,
		                 PM_DECIDE    = 3'd3,
		                 PM_WALK_REQ  = 3'd4,
		                 PM_WALK_WAIT = 3'd5,
		                 PM_FILL_WAIT = 3'd6,
		                 PM_WALK_ERR  = 3'd7;
		localparam [1:0] PM_SRC_A    = 2'd0,
		                 PM_SRC_D    = 2'd1,
		                 PM_SRC_DISP = 2'd2;

		reg [2:0] pm_st;
		reg [1:0] pm_src;
		reg [GW-1:0] pm_g;
		reg pm_stale, pm_inv_pend;
		reg pm_inv_r1, pm_inv_r2, pm_chk_inv_r1, pm_chk_inv_r2;
		reg pm_w_hld_v, pm_w_hld_err;
		reg [LB-1:0] pm_w_hld_data;

		wire pm_tb_on = (LOCAL_BYTES != {ADDR_W{1'b0}}) && (tbase_r != {ADDR_W{1'b0}});
		wire [ADDR_W:0] pm_tend;
		wire pm_tend_co;
		am_add #(.W(ADDR_W+1)) u_pm_tend (
			.a({1'b0, tbase_r}), .b(PM_TBYTES), .ci(1'b0), .s(pm_tend), .co(pm_tend_co)
		);

		wire pm_d_on = (HAS_DC != 0) && d_valid;
		wire pm_d_inside = d_ap && !d_head[2];
		wire [ADDR_W:0] pm_d_addr = {1'b0, d_line, {LINE_SHIFT{1'b0}}};
		wire pm_d_in_local = (LOCAL_BYTES != {ADDR_W{1'b0}}) &&
			(pm_d_addr >= {1'b0, LOCAL_BASE}) && (pm_d_addr < PM_LOCAL_END);
		wire pm_d_need_chk = pm_tb_on && !dc_prot_allow && pm_d_inside && pm_d_in_local;
		wire pm_d_dir_ok   = pm_d_inside && !pm_d_need_chk;
		wire pm_d_dir_bad  = !pm_d_inside;

		wire pm_a_inside   = a_ap && !a_head[2];
		wire pm_a_nc       = a_head[EXTHW] || a_head[HW];
		wire pm_a_prot     = a_head[EXTHW+1];
		wire pm_a_tbl      = a_head[HW];
		wire pm_a_wr_rmw   = a_head[1] || rmw_of(a_head[19:12]);
		wire [ADDR_W:0] pm_a_addr = {1'b0, a_line, {LINE_SHIFT{1'b0}}};
		wire pm_a_in_local = (LOCAL_BYTES != {ADDR_W{1'b0}}) &&
			(pm_a_addr >= {1'b0, LOCAL_BASE}) && (pm_a_addr < PM_LOCAL_END);
		wire pm_a_in_tbl   = pm_tb_on &&
			(pm_a_addr >= {1'b0, tbase_r}) && (pm_a_addr < pm_tend);
		wire pm_a_tw_bad   = pm_a_in_tbl && a_head[1] && !pm_a_tbl;
		wire pm_a_host_bad = pm_tb_on && pm_a_inside && !pm_a_in_local && pm_a_prot && pm_a_wr_rmw;
		wire pm_a_dir_bad  = !pm_a_inside || pm_a_tw_bad || pm_a_host_bad;
		wire pm_a_dir_bprot = pm_a_inside && (pm_a_tw_bad || pm_a_host_bad);
		wire pm_a_need_chk = pm_tb_on && !pm_a_dir_bad && pm_a_in_local && !(pm_a_tbl && pm_a_in_tbl);
		wire pm_a_dir_ok   = !pm_a_dir_bad && !pm_a_need_chk;

		wire [ADDR_W:0] pm_dc_addr = {1'b0, disp_prot_chk_pa};
		wire pm_dc_in_local = (LOCAL_BYTES != {ADDR_W{1'b0}}) &&
			(pm_dc_addr >= {1'b0, LOCAL_BASE}) && (pm_dc_addr < PM_LOCAL_END);
		wire pm_dc_need_chk = disp_prot_chk_valid && pm_tb_on && pm_dc_in_local;
		wire pm_dc_dir_nohit = (pm_st == PM_IDLE || pm_src != PM_SRC_DISP) &&
			disp_prot_chk_valid && (!pm_tb_on || !pm_dc_in_local);

		wire [GW-1:0] pm_d_g_raw  = d_line[LA_W-1:GS] - PM_G0;
		wire [GW-1:0] pm_a_g_raw  = a_line[LA_W-1:GS] - PM_G0;
		wire [GW-1:0] pm_dc_g_raw = disp_prot_chk_pa[ADDR_W-1:12] - PM_G0;

		wire [TAGW-1:0] pm_tag = {3'b000, pm_g[GW-1:LINE_SHIFT+3]};
		wire [LINE_SHIFT-1:0] pm_bidx = pm_g[LINE_SHIFT+2:3];
		wire [2:0] pm_bit = pm_g[2:0];

		wire [LA_W-1:0] pm_w_line;
		wire pm_w_line_co;
		am_add #(.W(LA_W)) u_pm_wline (
			.a(tbase_r[ADDR_W-1:LINE_SHIFT]), .b({{(LA_W-TAGW){1'b0}}, pm_tag}), .ci(1'b0),
			.s(pm_w_line), .co(pm_w_line_co)
		);

		wire pm_inv_lt;
		if (PM_G0 != {GW{1'b0}}) begin : g_pm_inv_lt
			assign pm_inv_lt = inv_g < PM_G0;
		end else begin : g_pm_inv_lt0
			assign pm_inv_lt = 1'b0;
		end
		wire [GW-1:0] pm_inv_rel = inv_g - PM_G0;
		wire [GW-1:0] pm_inv_b0 = pm_inv_lt ? {GW{1'b0}} : {3'b000, pm_inv_rel[GW-1:3]};
		wire [32:0] pm_inv_sum = {30'd0, pm_inv_rel[2:0]} + {1'b0, inv_n} + 33'd7;
		wire pm_inv_all = (inv_n == 32'd0) || pm_inv_lt || pm_inv_sum[32];
		wire [31:0] pm_inv_bn = pm_inv_all ? 32'd0 : {3'b000, pm_inv_sum[31:3]};

		wire pm_inv_busy = inv_valid || pm_inv_r1;
		wire pm_inv_any  = inv_valid || pm_inv_r1 || pm_inv_r2;
		wire pm_w_v_eff  = (pm_st == PM_WALK_WAIT) && !pm_inv_busy && (w_valid || pm_w_hld_v);
		wire pm_w_err_eff = pm_w_hld_v ? pm_w_hld_err : w_error;
		wire [LB-1:0] pm_w_rdata_eff = pm_w_hld_v ? pm_w_hld_data : w_rdata;

		wire pm_pl_hit, pm_p_inv;
		wire [7:0] pm_s_b;
		wire pm_w_stale = pm_stale || (pm_inv_r2 && pm_p_inv);
		wire pm_fill = pm_w_v_eff && !pm_w_err_eff && !pm_w_stale;
		wire [LB-1:0] pm_pl_data_unused;

		atg_mc_plb #(
			.PLB(PLB), .PLB_W(PLB_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
			.GW(GW), .TAGW(TAGW)
		) u_pm_plb (
			.clk(clk), .rst_n(rst_n), .flush(flush), .en(1'b1), .g0({GW{1'b0}}),
			.tag(pm_tag), .byte_idx(pm_bidx), .hit(pm_pl_hit),
			.data(pm_pl_data_unused), .byte_data(pm_s_b),
			.fill(pm_fill), .fill_data_en(pm_fill), .fill_tag(pm_tag), .fill_data(pm_w_rdata_eff),
			.inv_valid(inv_valid), .inv_g(pm_inv_b0), .inv_n(pm_inv_bn),
			.w_tag(pm_tag), .w_inv(pm_p_inv)
		);

		wire pm_keep_d = (ROOT_KEEP != 0) && (pm_src == PM_SRC_D);
		wire pm_page_prot = pm_s_b[pm_bit];
		wire pm_dec_ready = (pm_st == PM_DECIDE) && !pm_inv_any && pm_pl_hit;
		wire pm_dec_a_viol = (!pm_a_prot && pm_page_prot) || (pm_a_prot && pm_a_wr_rmw && !pm_page_prot);
		wire pm_dec_d_viol = pm_page_prot && !dc_prot_allow;

		wire pm_g_idle_d = (pm_st == PM_IDLE) && pm_d_on && pm_d_dir_ok && (!flush || ROOT_KEEP != 0);
		wire pm_g_idle_a = (pm_st == PM_IDLE) && !pm_d_on && !pm_dc_need_chk && a_valid && pm_a_dir_ok && !flush;
		wire pm_g_dec_d  = pm_dec_ready && (pm_src == PM_SRC_D) && !pm_dec_d_viol && (!flush || ROOT_KEEP != 0);
		wire pm_g_dec_a  = pm_dec_ready && (pm_src == PM_SRC_A) && !pm_dec_a_viol && !flush;
		wire pm_g_walk   = (pm_st == PM_WALK_REQ) && (!flush || pm_keep_d);

		wire pm_sel_d = pm_g_idle_d || pm_g_dec_d;
		wire pm_sel_a = pm_g_idle_a || pm_g_dec_a;
		wire pm_sel_w = pm_g_walk;

		assign j_v      = 1'b0;
		assign p_v      = (pm_st != PM_IDLE);
		assign p_walk   = (pm_st == PM_WALK_WAIT);
		assign sel_w    = pm_sel_w;
		assign p_client = 8'd0;

		assign g_valid = !err_busy && (pm_sel_d || pm_sel_a || pm_sel_w);
		wire pm_g_fire = g_valid && g_ready;

		assign g_write = pm_sel_w ? 1'b0 : (pm_sel_d ? d_head[1] : a_head[1]);
		assign g_line  = pm_sel_w ? pm_w_line : (pm_sel_d ? d_line : a_line);
		assign g_be    = pm_sel_w ? {LINE_BYTES{1'b0}} :
			(pm_sel_d ? d_head[20+RW+LAW +: LINE_BYTES] : a_head[20+RW+LAW +: LINE_BYTES]);
		assign g_wdata = pm_sel_d ? d_data : a_data;
		assign g_user  = pm_sel_w ? {{RW{1'b0}}, 8'hFF, 7'd0, pm_keep_d} :
			(pm_sel_d ? {d_head[20 +: RW], d_head[19:4]} : {a_head[20 +: RW], a_head[19:4]});
		assign g_nc    = pm_sel_w ? 1'b1 : (pm_sel_d ? (d_head[EXTHW] || d_head[HW]) : pm_a_nc);
		assign g_atom  = pm_sel_a && a_atom;

		wire pm_b_idle_d = (pm_st == PM_IDLE) && pm_d_on && pm_d_dir_bad && (!flush || ROOT_KEEP != 0);
		wire pm_b_idle_a = (pm_st == PM_IDLE) && !pm_d_on && !pm_dc_need_chk && a_valid && pm_a_dir_bad && !flush;
		wire pm_b_dec_d  = pm_dec_ready && (pm_src == PM_SRC_D) && pm_dec_d_viol && (!flush || ROOT_KEEP != 0);
		wire pm_b_dec_a  = pm_dec_ready && (pm_src == PM_SRC_A) && pm_dec_a_viol && !flush;
		wire pm_b_err_d  = (pm_st == PM_WALK_ERR) && (pm_src == PM_SRC_D) && (!flush || ROOT_KEEP != 0);
		wire pm_b_err_a  = (pm_st == PM_WALK_ERR) && (pm_src == PM_SRC_A) && !flush;

		wire pm_bd_d = pm_b_idle_d || pm_b_dec_d || pm_b_err_d;
		wire pm_bd_a = pm_b_idle_a || pm_b_dec_a || pm_b_err_a;

		assign bad         = !err_busy && (pm_bd_d || pm_bd_a);
		assign bad_head    = pm_bd_d ? d_head[HPW-1:0] : a_head[HPW-1:0];
		assign bad_line    = pm_bd_d ? d_line : a_line;
		assign bad_prot    = (pm_b_idle_a && pm_a_dir_bprot) || pm_b_dec_a;
		assign bad_mem     = pm_b_err_d || pm_b_err_a;
		assign bad_nofault = pm_b_dec_d;

		assign d_take = (pm_g_fire && pm_sel_d) || (bad && pm_bd_d);
		assign a_take = (pm_g_fire && pm_sel_a) || (bad && pm_bd_a);
		assign done   = (pm_g_fire && !pm_sel_w) || bad;
		assign done_chk = 1'b0;
		assign inv_pending = pm_inv_pend;

		wire pm_dc_dec_done = pm_dec_ready && (pm_src == PM_SRC_DISP);
		wire pm_dc_err_done = (pm_st == PM_WALK_ERR) && (pm_src == PM_SRC_DISP);
		assign disp_prot_chk_ready = pm_dc_dir_nohit || pm_dc_dec_done || pm_dc_err_done;
		assign disp_prot_chk_hit   = pm_dc_dir_nohit ? 1'b0 : (pm_dc_err_done ? 1'b1 : pm_page_prot);

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				pm_st         <= PM_IDLE;
				pm_src        <= PM_SRC_A;
				pm_g          <= {GW{1'b0}};
				pm_stale      <= 1'b0;
				pm_inv_pend   <= 1'b0;
				pm_inv_r1     <= 1'b0;
				pm_inv_r2     <= 1'b0;
				pm_chk_inv_r1 <= 1'b0;
				pm_chk_inv_r2 <= 1'b0;
				pm_w_hld_v    <= 1'b0;
				pm_w_hld_err  <= 1'b0;
			end else begin
				pm_inv_r1     <= flush ? 1'b0 : inv_valid;
				pm_inv_r2     <= flush ? 1'b0 : pm_inv_r1;
				pm_chk_inv_r1 <= flush ? 1'b0 : ((pm_st == PM_WALK_WAIT) && inv_valid);
				pm_chk_inv_r2 <= flush ? 1'b0 : pm_chk_inv_r1;

				if (flush && !pm_keep_d) begin
					pm_st       <= PM_IDLE;
					pm_stale    <= 1'b0;
					pm_inv_pend <= 1'b0;
					pm_w_hld_v  <= 1'b0;
				end else begin
					if (pm_st == PM_WALK_WAIT && pm_inv_busy && w_valid && !pm_w_hld_v) begin
						pm_w_hld_v   <= 1'b1;
						pm_w_hld_err <= w_error;
					end else if (pm_w_v_eff && pm_w_hld_v) begin
						pm_w_hld_v <= 1'b0;
					end

					if (pm_st == PM_WALK_WAIT && inv_valid)
						pm_inv_pend <= 1'b1;
					else if (pm_chk_inv_r2) begin
						if (pm_p_inv)
							pm_stale <= 1'b1;
						else if (!pm_stale)
							pm_inv_pend <= 1'b0;
					end

					case (pm_st)
						PM_IDLE: begin
							if (pm_d_on && pm_d_need_chk && (!flush || ROOT_KEEP != 0) && !pm_inv_any) begin
								pm_src <= PM_SRC_D;
								pm_g   <= pm_d_g_raw;
								pm_st  <= PM_LK1;
							end else if (!pm_d_on && pm_dc_need_chk && !flush && !pm_inv_any) begin
								pm_src <= PM_SRC_DISP;
								pm_g   <= pm_dc_g_raw;
								pm_st  <= PM_LK1;
							end else if (!pm_d_on && !pm_dc_need_chk && a_valid && pm_a_need_chk && !flush && !pm_inv_any) begin
								pm_src <= PM_SRC_A;
								pm_g   <= pm_a_g_raw;
								pm_st  <= PM_LK1;
							end
						end
						PM_LK1: begin
							if (!pm_inv_any && !flush)
								pm_st <= PM_LK2;
						end
						PM_LK2: begin
							if (pm_inv_any || flush)
								pm_st <= PM_LK1;
							else
								pm_st <= PM_DECIDE;
						end
						PM_DECIDE: begin
							if (pm_inv_any || flush) begin
								pm_st <= PM_LK1;
							end else if (!pm_pl_hit) begin
								pm_st <= PM_WALK_REQ;
							end else if (pm_src == PM_SRC_DISP ||
							             (pm_src == PM_SRC_D && d_take) ||
							             (pm_src == PM_SRC_A && a_take)) begin
								pm_st <= PM_IDLE;
							end
						end
						PM_WALK_REQ: begin
							if (pm_g_fire && pm_sel_w) begin
								pm_stale <= 1'b0;
								pm_st    <= PM_WALK_WAIT;
							end
						end
						PM_WALK_WAIT: begin
							if (pm_w_v_eff) begin
								if (pm_w_err_eff) begin
									pm_inv_pend <= 1'b0;
									pm_st       <= PM_WALK_ERR;
								end else if (pm_w_stale) begin
									pm_st <= PM_WALK_REQ;
								end else begin
									pm_inv_pend <= 1'b0;
									pm_st       <= PM_FILL_WAIT;
								end
							end
						end
						PM_FILL_WAIT: begin
							pm_st <= PM_LK1;
						end
						PM_WALK_ERR: begin
							if (pm_src == PM_SRC_DISP ||
							    (pm_src == PM_SRC_D && d_take) ||
							    (pm_src == PM_SRC_A && a_take))
								pm_st <= PM_IDLE;
						end
						default: pm_st <= PM_IDLE;
					endcase
				end
			end
		end

		always @(posedge clk) begin
			if (pm_st == PM_WALK_WAIT && pm_inv_busy && w_valid && !pm_w_hld_v)
				pm_w_hld_data <= w_rdata;
		end

		wire unused_pm = &{1'b0, pm_tend_co, pm_w_line_co, pm_pl_data_unused,
			gw_valid, gw_idx, gw_data, a_head, d_head, a_idx, a_idx_bo, a_rng, a_tw, a_chk,
			a_direct, a_isbad, d_on, d_inside, g0_r, g0_plb_r, g1_r, tbase_w_r, tb_on_r, tend_r,
			tbase_line_ceil_r, tend_line_ceil_r, tbase_ceil_co, tend_ceil_co,
			a_sub_tb_unused, a_sub_te_unused, unused_tw_fn, lim_up, tgran, tend,
			lim_up_co, g_diff_bo, tgran_co, tend_co, aperture_base[11:0], disp_prot_chk_pa[11:0]};
	end else if (!P && HAS_DC == 0) begin : g_bypass
		/* Zero-overhead pass-through when protection and DC are both disabled */
		wire g_sel = !err_busy && a_valid && a_inside;
		assign j_v      = 1'b0;
		assign p_v      = 1'b0;
		assign p_walk   = 1'b0;
		assign sel_w    = 1'b0;
		assign p_client = 8'd0;
		assign g_valid  = g_sel;
		assign g_write  = a_head[1];
		assign g_line   = a_line;
		assign g_be     = a_head[20+RW+LAW +: LINE_BYTES];
		assign g_wdata  = a_data;
		assign g_user   = {a_head[20 +: RW], a_head[19:4]};
		assign g_nc     = a_head[EXTHW] || a_head[HW];
		assign g_atom   = g_sel && a_atom;
		assign bad      = !err_busy && a_valid && !a_inside;
		assign bad_head = a_head[HPW-1:0];
		assign bad_line = a_line;
		assign bad_prot = 1'b0;
		assign bad_mem  = 1'b0;
		assign bad_nofault = 1'b0;
		assign done     = (!err_busy && a_valid && a_inside && g_ready) ||
			(!err_busy && a_valid && !a_inside);
		assign done_chk = 1'b0;
		assign a_take   = done;
		assign d_take   = 1'b0;
		assign inv_pending = 1'b0;
		assign disp_prot_chk_ready = disp_prot_chk_valid;
		assign disp_prot_chk_hit   = 1'b0;
		wire unused_byp = &{1'b0, d_valid, d_head, d_data, d_ap, d_on, d_inside, d_line,
			w_valid, w_error, w_rdata, tbase, inv_valid, inv_g, inv_n, gw_valid, gw_idx, gw_data,
			a_idx, a_idx_bo, a_rng, a_tw, a_chk, a_direct, a_isbad, a_head,
			g0_r, g0_plb_r, g1_r, tbase_r, tbase_w_r, tb_on_r, tend_r, tbase_line_ceil_r, tend_line_ceil_r,
			tbase_ceil_co, tend_ceil_co, a_sub_tb_unused, a_sub_te_unused, unused_tw_fn,
			lim_up, tgran, tend, lim_up_co, g_diff_bo, tgran_co, tend_co, aperture_base[11:0],
			dc_prot_allow, disp_prot_chk_pa, LOCAL_BASE, LOCAL_BYTES};
	end else begin : g_prot_en

	reg [12:0] flush_r0;
	reg [41:0] flush_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			flush_r0 <= 13'd0;
			flush_r  <= 42'd0;
		end else begin
			flush_r0 <= {13{flush}};
			flush_r  <= {{2{flush_r0[4]}}, {10{flush_r0[3]}}, {10{flush_r0[2]}}, {10{flush_r0[1]}}, {10{flush_r0[0]}}};
		end
	end

	/* State signals (aliased out to module-level wires for testbench visibility) */
	reg j_v_r, j_write_r, j_nc_r, p_nc_r, d_r_nc, ad_r_nc;
	reg j_atom_r, p_atom_r, ad_r_atom;
	reg [HPW-1:0] j_head;
	reg [LB-1:0] j_data;
	reg [LA_W-1:0] j_line;
	reg [GW-1:0] j_idx, p_idx;
	reg j_rng, p_rng;
	reg p_v_r, p_walk_r, p_stale, p_err, p_write_r, inv_pend;
	reg [HPW-1:0] p_head;
	reg [LB-1:0] p_data;
	reg [LA_W-1:0] p_line;
	assign j_v = j_v_r;
	assign p_v = p_v_r;
	assign p_walk = p_walk_r;

	/* Registered D and A_direct input buffers (isolates combinational D/A from wide muxes) */
	reg d_r_v, d_r_inside, d_go_r, d_bad_r;
	reg [HPW-1:0] d_r_head;
	reg [LB-1:0]  d_r_data;
	reg [LA_W-1:0] d_r_line;

	reg ad_r_v, ad_r_inside, ad_r_tw, ad_r_chk, ad_go_r, ad_bad_r;
	reg [HPW-1:0] ad_r_head;
	reg [LB-1:0]  ad_r_data;
	reg [LA_W-1:0] ad_r_line;

	/* 3-stage lookup pipeline decoupling J/P mux -> 2-cycle PLB/CAM -> j2 */
	reg s1a_v, s1a_src_p, s1a_p_err, s1a_write;
	reg [5:0] s1a_slot;
	reg [GW-1:0] s1a_g;
	reg [TAGW-1:0] s1a_tag;
	reg [LINE_SHIFT-1:0] s1a_byte;

	reg s1b_v, s1b_src_p, s1b_p_err;
	reg [5:0] s1b_slot;

	reg s1c_v, s1c_src_p, s1c_p_err, s1c_cap;
	reg [5:0] s1c_slot;
	reg s1c_cap_m, s1c_cap_gw, s1c_cap_gw_u, s1c_sp_d, s1c_perr_u;
	reg [3:0] s1c_rng_c;
	reg s1c_ok_r, s1c_ref_r, s1c_miss_r;
	reg s1c_miss_gw_r, s1c_miss_gw_u_r;
	reg [7:0] s1c_b;
	reg s1c_hit, s1c_cam;

	/* Invalidations (2-cycle PLB inv), fill (1-cycle), CAM write (2-cycle), walk skid */
	reg inv_v_r1, inv_v_r2, gw_v_r, gw_v_r2, fill_raw_r;
	reg chg_rev_r, chg_prev_r;
	reg p_chk_inv_r1, p_chk_inv_r2;
	reg w_hld_v, w_hld_err, w_hld_go_r;
	reg [LB-1:0] w_hld_data;

	/* Stage 2 judgement state (pre-evaluated go flags in s1c -> <= 12 cmos3!) */
	reg j2_v;
	reg j2_src_p;
	reg j2_p_err;
	reg j2_ok_r;
	reg j2_ref_r;
	reg j2_miss_r;
	reg j2_go_axi_r, j2_go_bad_r, j2_go_walk_r, j2_go_j2p_r;
	reg [2:0] j2_miss_q, j2_go_axi_q, j2_go_bad_q, j2_go_walk_q, j2_go_j2p_q;

	/* Replicated control FFs keeping arbiter/mux cone fanout <= 14 */
	reg [27:0] p_v_c;
	reg [7:0]  j_v_c;
	reg [34:0] j2_v_c;
	reg [8:0]  p_walk_c;
	reg [11:0] s1a_v_c, s1b_v_c;
	reg [15:0] s1c_v_c;
	reg [8:0]  s1a_sp_c, s1b_sp_c, s1c_sp_c, j2_sp_c;
	reg        s1b_sp_b, s1c_sp_b;
	reg [N_GRP-1:0] s1c_sp_grp;
	reg [7:0] chg_prev_c, p_stale_c, w_hld_go_c;
	reg       chg_rev_qb, chg_rev_qc, chg_rev_qd;
	reg [3:0] inv_v_r1_c, gw_v_r_c;
	reg [2:0] d_go_c, d_bad_c, d_yield_q;
	reg [LB-1:0] a_data_q0, a_data_q1;
	reg [3:0] j_cap_m;
	reg [N_SL-1:0] j_cap_s;

	wire [7:0] a_client = a_head[19:12];
	wire [7:0] j_client = j_head[19:12];
	assign p_client = p_head[19:12];
	wire [7:0] ad_r_client = ad_r_head[19:12];
	wire [7:0] j2_client = j2_src_p ? p_client : j_client;

	/* Lookup arbiter: P when ready, else J (at most 1 of P and 1 of J in s1*+j2) */
	wire p_in_pipe = (s1a_v && s1a_src_p) || (s1b_v && s1b_src_p) ||
		(s1c_v && s1c_src_p) || (j2_v && j2_src_p);
	wire j_in_pipe = (s1a_v && !s1a_src_p) || (s1b_v && !s1b_src_p) ||
		(s1c_v && !s1c_src_p) || (j2_v && !j2_src_p);
	wire j1_has_p = p_v && !p_walk && !p_in_pipe;
	wire j_blocked = (p_v && p_client == j_client);
	wire j1_has_j = j_v && !j_blocked && !j_in_pipe;
	wire src_p = j1_has_p;
	wire j1_valid = P && (j1_has_p || j1_has_j);

	wire [8:0] p_in_pipe_g, j1_has_p_g, src_p_g;
	wire [3:0] j_in_pipe_g, j1_has_j_g, j1_valid_g, j1_adv_g;
	wire s1a_adv_raw = s1a_v && !chg && !s1b_v && !s1c_v;
	genvar gc_s1;
	for (gc_s1 = 0; gc_s1 < 9; gc_s1 = gc_s1 + 1) begin : g_s1a_ctrl
		assign p_in_pipe_g[gc_s1] = (s1a_v_c[gc_s1] && s1a_sp_c[gc_s1]) || (s1b_v_c[gc_s1] && s1b_sp_c[gc_s1]) ||
			(s1c_v_c[gc_s1] && s1c_sp_c[gc_s1]) || (j2_v_c[gc_s1] && j2_sp_c[gc_s1]);
		assign j1_has_p_g[gc_s1]  = p_v_c[gc_s1] && !p_walk_c[gc_s1] && !p_in_pipe_g[gc_s1];
		assign src_p_g[gc_s1]     = j1_has_p_g[gc_s1];
		if (gc_s1 < 4) begin : g_s1a_adv
			assign j_in_pipe_g[gc_s1] = (s1a_v_c[gc_s1] && !s1a_sp_c[gc_s1]) || (s1b_v_c[gc_s1] && !s1b_sp_c[gc_s1]) ||
				(s1c_v_c[gc_s1] && !s1c_sp_c[gc_s1]) || (j2_v_c[gc_s1] && !j2_sp_c[gc_s1]);
			assign j1_has_j_g[gc_s1]  = j_v_c[gc_s1] && !j_blocked && !j_in_pipe_g[gc_s1];
			assign j1_valid_g[gc_s1]  = P && (j1_has_p_g[gc_s1] || j1_has_j_g[gc_s1]);
			assign j1_adv_g[gc_s1]    = j1_valid_g[gc_s1] && (!s1a_v_c[gc_s1] || s1a_adv_raw);
		end
	end

	wire [5:0] j1_slot  = src_p_g[0] ? p_head[HW+1 +: 6] : j_head[HW+1 +: 6];
	wire [GW-1:0] j1_g;
	assign j1_g[4:0]      = src_p_g[1] ? p_line[LA_W-1-GW+5:GS]     : j_line[LA_W-1-GW+5:GS];
	assign j1_g[9:5]      = src_p_g[2] ? p_line[LA_W-1-GW+10:GS+5]  : j_line[LA_W-1-GW+10:GS+5];
	assign j1_g[14:10]    = src_p_g[3] ? p_line[LA_W-1-GW+15:GS+10] : j_line[LA_W-1-GW+15:GS+10];
	assign j1_g[GW-1:15]  = src_p_g[4] ? p_line[LA_W-1:GS+15]       : j_line[LA_W-1:GS+15];
	wire j1_write         = src_p_g[1] ? p_write_r : j_write_r;
	wire [TAGW-1:0] j1_tag;
	assign j1_tag[4:0]       = src_p_g[5] ? p_idx[LINE_SHIFT +: 5]       : j_idx[LINE_SHIFT +: 5];
	assign j1_tag[9:5]       = src_p_g[6] ? p_idx[LINE_SHIFT+5 +: 5]     : j_idx[LINE_SHIFT+5 +: 5];
	assign j1_tag[TAGW-1:10] = src_p_g[7] ? p_idx[GW-1:LINE_SHIFT+10]    : j_idx[GW-1:LINE_SHIFT+10];
	wire [LINE_SHIFT-1:0] j1_byte = src_p_g[8] ? p_idx[LINE_SHIFT-1:0] : j_idx[LINE_SHIFT-1:0];

	/* Stage 1a drives PLB and CAM inputs from pure FFs */
	wire [5:0] s_slot         = s1a_slot;
	wire [GW-1:0] s_g         = s1a_g;
	wire s_write              = s1a_write;
	wire [TAGW-1:0] s_tag     = s1a_tag;
	wire [LINE_SHIFT-1:0] s_byte = s1a_byte;

	/* The PLB and CAM */
	wire pl_hit, p_inv;
	wire [7:0] s_b;
	wire [TAGW-1:0] p_tag;
	wire fill, fill_raw;
	wire s_cam;

	wire inv_busy   = inv_valid || inv_v_r1_c[2];
	wire inv_busy_0 = inv_valid || inv_v_r1_c[0];
	wire inv_busy_1 = inv_valid || inv_v_r1_c[1];
	wire w_v_eff    = !inv_busy && (w_valid || w_hld_v);
	wire w_err_eff  = w_hld_v ? w_hld_err : w_error;

	/* Replicated slice-tree enable & select signals for wide datapaths (FF/gate FO <= 16) */
	reg [N_GRP-1:0] d_r_v_g, ad_r_v_g, j_v_g, p_v_g, w_hld_v_g, w_hld_m_g;
	reg [N_GRP-1:0] sel_j2_g, sel_j2p_g, sel_j2_hg, sel_j2p_hg;
	reg [N_GRP-1:0] flush_ga, flush_gb, flush_gc, flush_gd;
	reg [N_GRP-1:0] flush_ge, flush_gf, flush_gg, flush_gh;
	reg [N_SL-1:0]  d_r_v_sl, ad_r_v_sl, p_v_sl, w_hld_v_sl, w_hld_m_sl;
	reg [N_SL-1:0]  sel_d_sl, sel_j2_sl, sel_j2p_sl;
	reg [N_HD_SL-1:0] d_r_v_hd, ad_r_v_hd, j_v_hd, p_v_hd;
	reg [N_HD_SL-1:0] sel_d_hd, sel_j2_hd, sel_j2p_hd;

	wire [LB-1:0] w_rdata_eff;
	genvar gw_sl;
	for (gw_sl = 0; gw_sl < N_SL; gw_sl = gw_sl + 1) begin : g_wr_mux
		localparam integer B0 = gw_sl * SL_W;
		localparam integer BW = (B0 + SL_W <= LB) ? SL_W : (LB - B0);
		assign w_rdata_eff[B0 +: BW] = w_hld_m_sl[gw_sl] ?
			w_hld_data[B0 +: BW] : w_rdata[B0 +: BW];
	end

	if (P) begin : g_prot
		wire [LB-1:0] pl_data_unused;
		atg_mc_plb #(
			.PLB(PLB), .PLB_W(PLB_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT), .GW(GW),
			.TAGW(TAGW)
		) plb (
			.clk(clk), .rst_n(rst_n), .flush(flush_r[28]), .en(P), .g0(g0_plb_r), .tag(s_tag),
			.byte_idx(s_byte), .hit(pl_hit), .data(pl_data_unused), .byte_data(s_b),
			.fill(fill), .fill_data_en(fill_raw), .fill_tag(p_tag), .fill_data(w_rdata_eff),
			.inv_valid(inv_valid), .inv_g(inv_g), .inv_n(inv_n), .w_tag(p_tag), .w_inv(p_inv)
		);
		wire unused_pl_data = &{1'b0, pl_data_unused};

		wire s_cam_lo;
		wire [63:0] sg_ext = {{(64-GW){1'b0}}, s_g};
		atg_mc_grant #(.NGRANT(NGRANT), .IDX_W(GIDX_W)) cam (
			.clk(clk), .rst_n(rst_n), .flush(flush_r[29]),
			.w_valid(P && gw_valid), .w_idx(gw_idx), .w_data(gw_data),
			.slot(s_slot), .g(sg_ext[31:0]), .write(s_write), .hit(s_cam_lo)
		);
		if (GW > 32) begin : g_cam_hi
			assign s_cam = (s_g[GW-1:32] == {(GW-32){1'b0}}) && s_cam_lo;
		end else begin : g_cam_eq
			assign s_cam = s_cam_lo;
		end
	end else begin : g_no_prot
		assign pl_hit = 1'b0;
		assign s_b = 8'd0;
		assign p_inv = 1'b0;
		assign s_cam = 1'b0;
		wire unused_no_prot = &{1'b0, fill, s_tag, s_byte, inv_valid, inv_g, inv_n,
			gw_valid, gw_idx, gw_data, s_slot, s_g, s_write};
	end

	/* Stage 1c pre-evaluation directly on PLB/CAM outputs; muxed from registered copy if stalled */
	wire       s1c_write_e = s1c_sp_d ? p_write_r : j_write_r;
	wire       s1c_rng_e   = s1c_sp_d ? p_rng : j_rng;
	wire [5:0] s1c_slot_e  = s1c_slot;
	wire [2:0] s1c_eq2_w;
	assign s1c_eq2_w[0] = (s_b[1:0] == s1c_slot_e[1:0]);
	assign s1c_eq2_w[1] = (s_b[3:2] == s1c_slot_e[3:2]);
	assign s1c_eq2_w[2] = (s_b[5:4] == s1c_slot_e[5:4]);
`ifdef MUT_PROT_RO
	wire s1c_own_w = (s1c_slot_e != 6'd0) && (&s1c_eq2_w);
`else
	wire s1c_own_w = (s1c_slot_e != 6'd0) && (&s1c_eq2_w) && !(s1c_write_e && s_b[6]);
`endif
	wire s1c_pub_w  = s_b[7] && !s1c_write_e;
	wire s1c_ok_w   = s1c_rng_e && (s_cam || (pl_hit && (s1c_own_w || s1c_pub_w)));
	wire s1c_ref_w  = !s1c_rng_e || (pl_hit && !s1c_own_w && !s1c_pub_w && !s_cam);
	wire s1c_miss_w    = s1c_rng_c[0] && !s_cam && !pl_hit;
	wire s1c_miss_w_w  = s1c_rng_c[1] && !s_cam && !pl_hit;
	wire s1c_miss_w_gl = s1c_rng_c[2] && !s_cam && !pl_hit;
	wire s1c_miss_w_gu = s1c_rng_c[3] && !s_cam && !pl_hit;
	wire s1c_ok        = s1c_cap ? s1c_ok_r : s1c_ok_w;
	wire s1c_ref       = s1c_cap_m ? s1c_ref_r : s1c_ref_w;
	wire s1c_miss      = s1c_cap_m ? s1c_miss_r : s1c_miss_w;
	wire s1c_miss_wlk  = s1c_cap_m ? s1c_miss_r : s1c_miss_w_w;
	wire s1c_miss_gw   = s1c_cap_gw   ? s1c_miss_gw_r   : s1c_miss_w_gl;
	wire s1c_miss_gw_u = s1c_cap_gw_u ? s1c_miss_gw_u_r : s1c_miss_w_gu;

	/* Stage 2 evaluation (pure FFs j2_ok_r / j2_ref_r / j2_miss_r) */
	wire s_ok     = j2_ok_r;
	wire s_refuse = j2_ref_r;
	wire s_miss   = j2_miss_r;
	wire chg_nw        = inv_valid || gw_valid || chg_prev_r || (P && !p_stale && w_hld_go_r);
	wire fill_raw_w_en = P && !p_stale && !w_hld_v && !w_error;
	wire fill_raw_w    = fill_raw_w_en && w_valid;
	wire fill_raw_fast = (P && !p_stale && w_hld_go_r) || fill_raw_w;

`ifdef MUT_PROT_RECHECK
	wire chg = 1'b0;
	wire chg_rev = 1'b0;
	wire chg_rev_b = 1'b0;
	wire chg_rev_c = 1'b0;
	wire chg_rev_d = 1'b0;
	wire n_chg = 1'b1;
	wire [7:0] n_chg_g = 8'hFF;
	wire chg_nw_eff = 1'b0;
	wire inv_gw_n = 1'b1;
`else
	wire chg_rev = inv_valid || gw_valid || chg_rev_r;
	wire chg_rev_b = inv_valid || gw_valid || chg_rev_qb;
	wire chg_rev_c = inv_valid || gw_valid || chg_rev_qc;
	wire chg_rev_d = inv_valid || gw_valid || chg_rev_qd;
	wire chg     = chg_nw || fill_raw_w;
	wire n_chg   = !chg_nw && (!fill_raw_w_en || !w_valid);
	wire [7:0] n_chg_g;
	genvar gnc;
	for (gnc = 0; gnc < 8; gnc = gnc + 1) begin : g_nchg
		wire chg_nw_l  = inv_valid || gw_valid || chg_prev_c[gnc] || (P && !p_stale_c[gnc] && w_hld_go_c[gnc]);
		wire fill_nw_l = (P && !p_stale_c[gnc] && !w_hld_v && !w_error) && w_valid;
		assign n_chg_g[gnc] = !chg_nw_l && !fill_nw_l;
	end
	wire chg_nw_eff = chg_nw;
	wire inv_gw_n   = !(inv_valid || gw_valid);
`endif

	wire x_valid  = P && n_chg_g[0] && j2_v;
	wire x_rev_ok = P && !chg_rev && j2_v;
	wire x_axi    = x_rev_ok && j2_go_axi_r;
	wire x_bad    = x_rev_ok && j2_go_bad_r;
	wire x_walk   = x_valid && j2_go_walk_r;
	wire j_to_p   = x_valid && j2_go_j2p_r && !p_v_c[9];
	wire j_to_p_b = P && n_chg_g[4] && j2_v && j2_go_j2p_r && !p_v_c[24];
	wire j_to_p_c = P && n_chg_g[5] && j2_v && j2_go_j2p_r && !p_v_c[25];

	/* 2-bit chunked client ordering checks (<= 5 cmos3) */
	wire [3:0] eq_ad_c, eq_j_c, eq_p_c;
	genvar gcc;
	for (gcc = 0; gcc < 4; gcc = gcc + 1) begin : g_cli_eq
		assign eq_ad_c[gcc] = (ad_r_client[gcc*2 +: 2] == a_client[gcc*2 +: 2]);
		assign eq_j_c[gcc]  = (j_client[gcc*2 +: 2]    == a_client[gcc*2 +: 2]);
		assign eq_p_c[gcc]  = (p_client[gcc*2 +: 2]    == a_client[gcc*2 +: 2]);
	end
	wire j_eq_01 = eq_j_c[0] && eq_j_c[1];
	wire j_eq_23 = eq_j_c[2] && eq_j_c[3];
	wire p_eq_01 = eq_p_c[0] && eq_p_c[1];
	wire p_eq_23 = eq_p_c[2] && eq_p_c[3];
	wire a_blocked_jp_a = (j_v_c[0] && j_eq_01 && j_eq_23) || (p_v_c[9] && p_eq_01 && p_eq_23);
	wire a_blocked_jp_b = (j_v_c[1] && j_eq_01 && j_eq_23) || (p_v_c[10] && p_eq_01 && p_eq_23);
	wire a_blocked_jp_c = (j_v_c[6] && j_eq_01 && j_eq_23) || (p_v_c[26] && p_eq_01 && p_eq_23);
	wire a_blocked_jp_d = (j_v_c[7] && j_eq_01 && j_eq_23) || (p_v_c[27] && p_eq_01 && p_eq_23);
	wire a_blocked = (ad_r_v && (eq_ad_c[0] && eq_ad_c[1]) && (eq_ad_c[2] && eq_ad_c[3])) || a_blocked_jp_b;

	/* --------------------------------------------- the selection */

	wire [LA_W-1:0] w_line;
	wire w_line_co;

	assign p_tag = p_idx[GW-1:LINE_SHIFT];
	am_add #(.W(LA_W)) w_line_add (
		.a(tbase_w_r[ADDR_W-1:LINE_SHIFT]), .b({{(LA_W-TAGW){1'b0}}, p_tag}), .ci(1'b0),
		.s(w_line), .co(w_line_co)
	);

	/* Priorities: D_r, then walk, then J/P (j2), then A_direct (ad_r; waits when j2_v=1). */
	wire sel_d = d_go_r;
	assign sel_w = !d_r_v && x_walk;
	wire sel_x = !d_r_v && x_axi;
	wire sel_a = !d_r_v && !j2_v_c[9] && ad_go_r;
	assign g_valid = !err_busy && (sel_d || sel_w || sel_x || sel_a);

	wire bd_d = d_bad_r;
	wire bd_x = !d_r_v && x_bad;
	wire bd_a = !d_r_v && !j2_v_c[10] && ad_bad_r;
	assign bad = !err_busy && (bd_d || bd_x || bd_a);

	/* Pure FF-sliced wide muxes for g_wdata, g_head, g_line, bad_head, bad_line */
	wire [HPW-1:0]  g_head_w, bad_head_w;
	wire [LA_W-1:0] g_line_w, bad_line_w;
	wire [HPW+LA_W-1:0] d_hl   = {d_r_line,  d_r_head};
	wire [HPW+LA_W-1:0] p_hl   = {p_line,    p_head};
	wire [HPW+LA_W-1:0] j_hl   = {j_line,    j_head};
	wire [HPW+LA_W-1:0] ad_hl  = {ad_r_line, ad_r_head};
	wire [HPW+LA_W-1:0] x_hl_w, g_hl_w;

	genvar gms;
	for (gms = 0; gms < N_SL; gms = gms + 1) begin : g_wdata_mux
		localparam integer B0 = gms * SL_W;
		localparam integer BW = (B0 + SL_W <= LB) ? SL_W : (LB - B0);
		wire [BW-1:0] x_wd = sel_j2p_sl[gms] ? p_data[B0 +: BW] : j_data[B0 +: BW];
		assign g_wdata[B0 +: BW] = sel_d_sl[gms] ? d_r_data[B0 +: BW] :
			(sel_j2_sl[gms] ? x_wd : ad_r_data[B0 +: BW]);
	end
	for (gms = 0; gms < N_HD_SL; gms = gms + 1) begin : g_hl_mux
		localparam integer B0 = gms * HD_SL_W;
		localparam integer BW = (B0 + HD_SL_W <= HPW + LA_W) ? HD_SL_W : (HPW + LA_W - B0);
		assign x_hl_w[B0 +: BW] = sel_j2p_hd[gms] ? p_hl[B0 +: BW] : j_hl[B0 +: BW];
		assign g_hl_w[B0 +: BW] = sel_d_hd[gms] ? d_hl[B0 +: BW] :
			(sel_j2_hd[gms] ? x_hl_w[B0 +: BW] : ad_hl[B0 +: BW]);
	end

	assign g_head_w   = g_hl_w[HPW-1:0];
	assign g_line_w   = g_hl_w[HPW +: LA_W];
	assign bad_head_w = g_head_w;
	assign bad_line_w = g_line_w;

	/* Replicated walk-grant select slices so sel_w gate_fo <= 12 across g_line & g_user */
	localparam integer W_L_SL = 7;
	localparam integer N_WL_SL = (LA_W + W_L_SL - 1) / W_L_SL;
	localparam integer U_W = 16 + RW;
	localparam integer U_SL_W = 12;
	localparam integer N_U_SL = (U_W + U_SL_W - 1) / U_SL_W;
	reg [N_WL_SL-1:0] dr_vw_l, j2_gw_l;
	reg [N_U_SL-1:0]  dr_vw_u, j2_gw_u;
	wire [LA_W-1:0] g_line_mux_w;
	wire [U_W-1:0]  g_user_mux_w;
	wire [U_W-1:0]  g_user_nom = {g_head_w[20 +: RW], g_head_w[19:4]};
	wire [U_W-1:0]  g_user_wlk = {{RW{1'b0}}, 8'hFF, 8'h00};

	genvar gws;
	for (gws = 0; gws < N_WL_SL; gws = gws + 1) begin : g_wl_mux
		localparam integer B0 = gws * W_L_SL;
		localparam integer BW = (B0 + W_L_SL <= LA_W) ? W_L_SL : (LA_W - B0);
		wire sel_w_l = !dr_vw_l[gws] && P && n_chg_g[1] && j2_v_c[22 + gws] && j2_gw_l[gws];
		assign g_line_mux_w[B0 +: BW] = sel_w_l ? w_line[B0 +: BW] : g_line_w[B0 +: BW];
	end
	for (gws = 0; gws < N_U_SL; gws = gws + 1) begin : g_wu_mux
		localparam integer B0 = gws * U_SL_W;
		localparam integer BW = (B0 + U_SL_W <= U_W) ? U_SL_W : (U_W - B0);
		wire sel_w_u = !dr_vw_u[gws] && P && n_chg_g[1] && j2_v_c[26 + gws] && j2_gw_u[gws];
		assign g_user_mux_w[B0 +: BW] = sel_w_u ? g_user_wlk[B0 +: BW] : g_user_nom[B0 +: BW];
	end

	assign g_write  = !sel_w && g_head_w[1];
	assign g_line   = g_line_mux_w;
	assign g_be     = g_head_w[20+RW+LAW +: LINE_BYTES];
	assign g_user   = g_user_mux_w;
	wire x_nc_w     = j2_src_p ? p_nc_r : j_nc_r;
	assign g_nc     = sel_w || (sel_d ? d_r_nc : (sel_x ? x_nc_w : ad_r_nc));
	wire x_atom_w   = j2_src_p ? p_atom_r : j_atom_r;
	assign g_atom   = !sel_w && !sel_d && (sel_x ? x_atom_w : ad_r_atom);

	assign bad_head = bad_head_w;
	assign bad_line = bad_line_w;
	assign bad_prot = bd_x && !(j2_src_p && j2_p_err) || bd_a && ad_r_inside;
	assign bad_mem  = bd_x && j2_src_p && j2_p_err;
	assign bad_nofault = 1'b0;
	assign disp_prot_chk_ready = disp_prot_chk_valid;
	assign disp_prot_chk_hit   = 1'b0;

	wire d_r_take = !err_busy && ((d_go_r && g_ready) || d_bad_r);
	wire [2:0] d_r_take_g;
	genvar gd;
	for (gd = 0; gd < 3; gd = gd + 1) begin : g_dr_tk
		assign d_r_take_g[gd] = !err_busy && ((d_go_c[gd] && g_ready) || d_bad_c[gd]);
	end
	wire ad_r_take  = !err_busy && !d_r_v && !j2_v_c[11] && ((ad_go_r && g_ready) || ad_bad_r);
	wire fired_x    = !d_r_v && !err_busy && ((g_ready && x_axi) || x_bad);
	assign d_take   = (HAS_DC != 0) && d_on && !d_r_v && !d_yield_q[0];
	wire d_or_a_go  = d_go_r || (!d_r_v && !j2_v_c[9] && ad_go_r);
	assign done     = !err_busy && ((g_ready && (d_or_a_go || (!d_r_v && x_axi))) || bd_d || bd_x || bd_a);
	assign done_chk = fired_x || (ad_r_take && ad_r_chk);

	/* Direct next-cycle j2 completion without sel_w/sel_x/g_valid/g_fire chaining */
	wire j2_fin_aw  = P && !d_r_v && !err_busy && g_ready && ((!chg_rev && j2_go_axi_r) || (!chg_nw_eff && j2_go_walk_r));
	wire j2_fin_bad = P && !d_r_v && !err_busy && !chg_rev && j2_go_bad_r;
	wire j2_fin_p_a = P && !p_v_c[10] && !chg_nw_eff && j2_go_j2p_r;
	wire j2_done    = j2_v && (j2_fin_aw || j2_fin_bad || j2_fin_p_a);
	wire j2_fin_p_b = P && !p_v_c[11] && !chg_nw_eff && j2_go_j2p_r;
	wire j2_free    = !j2_v_c[11];
	wire s1c_to_j2_raw      = s1c_v && j2_free;
	wire s1c_to_j2_raw_s1c  = s1c_v_c[0] && !j2_v_c[0];
	wire s1c_to_j2_raw_s1c2 = s1c_v_c[1] && !j2_v_c[1];
	wire s1c_to_j2_raw_gw   = s1c_v_c[2] && !j2_v_c[2];
	wire s1c_to_j2_raw_q    = s1c_v_c[3] && !j2_v_c[3];
	wire s1c_to_j2     = s1c_to_j2_raw && n_chg_g[2];
	wire s1c_to_j2_a   = s1c_v_c[9]  && !j2_v_c[9]  && n_chg_g[2];
	wire s1c_to_j2_b   = s1c_v_c[10] && !j2_v_c[10] && n_chg_g[2];
	wire s1c_to_j2_c   = s1c_v_c[11] && !j2_v_c[11] && n_chg_g[3];
	wire s1a_adv_raw_c = s1a_v && !s1b_v && !s1c_v;
	wire j1_adv_raw_c  = j1_valid && (!s1a_v || s1a_adv_raw_c);

	wire j_leave_j2p_pre = P && !p_v_c[26] && j2_v && j2_go_j2p_r && (!fill_raw_w_en || !w_valid) &&
		!chg_prev_c[5] && !(P && !p_stale_c[5] && w_hld_go_c[5]);
	wire j_leave_axi_pre = P && !j2_src_p && !d_r_v && !err_busy && j2_v &&
		((g_ready && j2_go_axi_r) || j2_go_bad_r) && !chg_rev_r;
	wire j_leave = inv_gw_n && (j_leave_j2p_pre || j_leave_axi_pre);

	wire j_leave_j2p_c = P && !p_v_c[27] && j2_v_c[30] && j2_go_j2p_q[1] && (!fill_raw_w_en || !w_valid) &&
		!chg_prev_c[4] && !(P && !p_stale_c[4] && w_hld_go_c[4]);
	wire j_leave_axi_c = P && !j2_sp_c[0] && !d_r_v_g[9] && !err_busy && j2_v_c[30] &&
		((g_ready && j2_go_axi_q[1]) || j2_go_bad_q[1]) && !chg_rev_qb;
	wire j_leave_c = inv_gw_n && (j_leave_j2p_c || j_leave_axi_c);

	wire j_leave_j2p_ga = P && !p_v_c[25] && j2_v_c[29] && j2_go_j2p_q[2] && (!fill_raw_w_en || !w_valid) &&
		!chg_prev_c[3] && !(P && !p_stale_c[3] && w_hld_go_c[3]);
	wire j_leave_axi_ga = P && !j2_sp_c[1] && !d_r_v_g[8] && !err_busy && j2_v_c[29] &&
		((g_ready && j2_go_axi_q[2]) || j2_go_bad_q[2]) && !chg_rev_qc;
	wire j_leave_ga = inv_gw_n && (j_leave_j2p_ga || j_leave_axi_ga);

	wire j_leave_j2p_gb = P && !p_v_c[24] && j2_v_c[28] && j2_go_j2p_r && (!fill_raw_w_en || !w_valid) &&
		!chg_prev_c[2] && !(P && !p_stale_c[2] && w_hld_go_c[2]);
	wire j_leave_axi_gb = P && !j2_sp_c[2] && !d_r_v_g[7] && !err_busy && j2_v_c[28] &&
		((g_ready && j2_go_axi_r) || j2_go_bad_r) && !chg_rev_qd;
	wire j_leave_gb = inv_gw_n && (j_leave_j2p_gb || j_leave_axi_gb);
	wire a_to_ad = a_valid && a_direct && !a_blocked_jp_a && !ad_r_v;
	wire a_to_j  = P && a_valid && !a_direct && !a_blocked && !j_v_c[2];
	assign a_take = a_to_ad || a_to_j;

	/* ------------------------------------------- invalidation */

	assign fill_raw = P && w_v_eff && !w_err_eff && !p_stale;
	wire w_stale = p_stale || (inv_v_r2 && p_inv);
	assign fill = fill_raw && !(inv_v_r2 && p_inv);
	assign inv_pending = inv_pend;

	/* ------------------------------------------- Pipeline control */

	/* Payload registers captured unconditionally without !chg gating (bounded depth & fanout) */
	always @(posedge clk) begin
		if (j1_adv_g[0]) begin
			s1a_slot     <= j1_slot;
			s1a_g[4:0]   <= j1_g[4:0];
			s1a_write    <= j1_write;
		end
		if (j1_adv_g[1]) begin
			s1a_g[14:5]  <= j1_g[14:5];
			s1a_src_p    <= src_p_g[4];
			s1a_p_err    <= src_p_g[4] && p_err;
		end
		if (j1_adv_g[2]) begin
			s1a_g[GW-1:15] <= j1_g[GW-1:15];
			s1a_tag[6:0]   <= j1_tag[6:0];
		end
		if (j1_adv_g[3]) begin
			s1a_tag[TAGW-1:7] <= j1_tag[TAGW-1:7];
			s1a_byte          <= j1_byte;
		end
		if (s1a_v && !s1b_v && !s1c_v) begin
			s1b_src_p <= s1a_src_p;
			s1b_sp_b  <= s1a_src_p;
			s1b_p_err <= s1a_p_err;
			s1b_slot  <= s1a_slot;
		end
		if (s1b_v_c[1]) begin
			s1c_src_p  <= s1b_src_p;
			s1c_sp_d   <= s1b_src_p;
			s1c_sp_b   <= s1b_src_p;
			s1c_sp_grp <= {N_GRP{s1b_sp_b}};
			s1c_p_err  <= s1b_p_err;
		end
		if (s1b_v_c[2]) begin
			s1c_slot   <= s1b_slot;
			s1c_perr_u <= s1b_p_err;
			s1c_rng_c  <= {4{s1b_src_p ? p_rng : j_rng}};
		end
		if (s1c_v && !s1c_cap && !s1c_to_j2_raw) begin
			s1c_b           <= s_b;
			s1c_hit         <= pl_hit;
			s1c_cam         <= s_cam;
			s1c_ok_r        <= s1c_ok_w;
			s1c_ref_r       <= s1c_ref_w;
			s1c_miss_r      <= s1c_miss_w;
			s1c_miss_gw_r   <= s1c_miss_w_gl;
			s1c_miss_gw_u_r <= s1c_miss_w_gu;
		end
		if (s1c_to_j2_raw) begin
			j2_src_p     <= s1c_sp_b;
			j2_p_err     <= s1c_p_err;
			j2_ok_r      <= s1c_ok;
			j2_ref_r     <= s1c_ref;
			j2_miss_r    <= s1c_miss;
			j2_go_axi_r  <= s1c_ok && !(s1c_sp_b && s1c_p_err);
			j2_go_bad_r  <= (s1c_sp_b && s1c_p_err) || s1c_ref;
			j2_go_walk_r <= s1c_sp_b && !s1c_p_err && s1c_miss_wlk;
			j2_go_j2p_r  <= !s1c_sp_b && s1c_miss;
		end
		if (s1c_to_j2_raw_q) begin
			j2_miss_q[1:0]    <= {2{s1c_miss}};
			j2_go_axi_q[1:0]  <= {2{s1c_ok && !(s1c_sp_c[4] && s1c_p_err)}};
			j2_go_bad_q[1:0]  <= {2{(s1c_sp_c[4] && s1c_p_err) || s1c_ref}};
			j2_go_walk_q[1:0] <= {2{s1c_sp_c[4] && !s1c_p_err && s1c_miss_wlk}};
			j2_go_j2p_q[1:0]  <= {2{!s1c_sp_c[4] && s1c_miss}};
		end
		if (s1c_to_j2_raw_gw) begin
			j2_miss_q[2]    <= s1c_miss;
			j2_go_axi_q[2]  <= s1c_ok && !(s1c_sp_c[5] && s1c_p_err);
			j2_go_bad_q[2]  <= (s1c_sp_c[5] && s1c_p_err) || s1c_ref;
			j2_go_walk_q[2] <= s1c_sp_c[5] && !s1c_p_err && s1c_miss_wlk;
			j2_go_j2p_q[2]  <= !s1c_sp_c[5] && s1c_miss;
		end
	end

	wire ad_avail_bad = a_valid && !ad_r_v && (!a_inside || a_tw);
	wire ad_avail_go  = a_valid && !ad_r_v && !a_chk && a_inside && !a_tw;
	wire ad_set_bad   = ad_avail_bad && !a_blocked_jp_a;
	wire ad_set_go    = ad_avail_go  && !a_blocked_jp_a;

	wire non_d_wait_c = ad_r_v || (P && j2_v && (j2_go_bad_r || j2_go_axi_r));
	wire d_yield_hold = non_d_wait_c && ((d_on && d_head[1]) || g_ready || ad_bad_r || (P && j2_v && j2_go_bad_r));
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			d_r_v        <= 1'b0;
			d_go_r       <= 1'b0;
			d_bad_r      <= 1'b0;
			d_go_c       <= 3'd0;
			d_bad_c      <= 3'd0;
			d_yield_q    <= 3'd0;
		end else if (flush_r[0] && (ROOT_KEEP == 0)) begin
			d_r_v        <= 1'b0;
			d_go_r       <= 1'b0;
			d_bad_r      <= 1'b0;
			d_go_c       <= 3'd0;
			d_bad_c      <= 3'd0;
			d_yield_q    <= 3'd0;
		end else begin
			d_r_v    <= (d_r_v && !d_r_take) || (!d_r_v && !d_yield_q[0] && d_on && (HAS_DC != 0));
			d_go_r   <= (d_go_r && !d_r_take) || (!d_r_v && !d_yield_q[0] && d_on && (HAS_DC != 0) && d_inside);
			d_bad_r  <= (d_bad_r && !d_r_take) || (!d_r_v && !d_yield_q[0] && d_on && (HAS_DC != 0) && !d_inside);
			d_go_c   <= {3{(d_go_r && !d_r_take) || (!d_r_v && !d_yield_q[0] && d_on && (HAS_DC != 0) && d_inside)}};
			d_bad_c  <= {3{(d_bad_r && !d_r_take) || (!d_r_v && !d_yield_q[0] && d_on && (HAS_DC != 0) && !d_inside)}};
			if (HAS_DC == 0)
				d_yield_q <= 3'd0;
			else if (d_r_v && d_r_take)
				d_yield_q <= {3{d_yield_hold}};
			else if ((!d_r_v && done) || !d_yield_hold)
				d_yield_q <= 3'd0;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ad_r_v       <= 1'b0;
			ad_go_r      <= 1'b0;
			ad_bad_r     <= 1'b0;
		end else if (flush_r[0]) begin
			ad_r_v       <= 1'b0;
			ad_go_r      <= 1'b0;
			ad_bad_r     <= 1'b0;
		end else begin
			ad_r_v   <= (ad_r_v && !ad_r_take) || ad_set_go || ad_set_bad;
			ad_go_r  <= (ad_go_r && !ad_r_take) || ad_set_go;
			ad_bad_r <= (ad_bad_r && !ad_r_take) || ad_set_bad;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			s1a_v        <= 1'b0;
			s1b_v        <= 1'b0;
			s1c_v        <= 1'b0;
			s1c_cap      <= 1'b0;
			s1c_cap_m    <= 1'b0;
			s1c_cap_gw   <= 1'b0;
			s1c_cap_gw_u <= 1'b0;
			j2_v         <= 1'b0;
			w_hld_v      <= 1'b0;
			w_hld_err    <= 1'b0;
			w_hld_go_r   <= 1'b0;
		end else if (flush_r[5]) begin
			s1a_v        <= 1'b0;
			s1b_v        <= 1'b0;
			s1c_v        <= 1'b0;
			s1c_cap      <= 1'b0;
			s1c_cap_m    <= 1'b0;
			s1c_cap_gw   <= 1'b0;
			s1c_cap_gw_u <= 1'b0;
			j2_v         <= 1'b0;
			w_hld_v      <= 1'b0;
			w_hld_go_r   <= 1'b0;
		end else begin
			if (inv_busy_0 && w_valid && !w_hld_v) begin
				w_hld_v    <= 1'b1;
				w_hld_err  <= w_error;
				w_hld_go_r <= !w_error;
			end else if (!inv_busy_0 && w_hld_v) begin
				w_hld_v    <= 1'b0;
				w_hld_go_r <= 1'b0;
			end

			if (chg) begin
				s1a_v        <= 1'b0;
				s1b_v        <= 1'b0;
				s1c_v        <= 1'b0;
				s1c_cap      <= 1'b0;
				s1c_cap_m    <= 1'b0;
				s1c_cap_gw   <= 1'b0;
				s1c_cap_gw_u <= 1'b0;
			end else begin
				if (j1_adv_raw_c)
					s1a_v <= 1'b1;
				else if (s1a_adv_raw_c)
					s1a_v <= 1'b0;

				if (s1a_adv_raw_c)
					s1b_v <= 1'b1;
				else if (s1b_v)
					s1b_v <= 1'b0;

				if (s1b_v) begin
					s1c_v        <= 1'b1;
					s1c_cap      <= 1'b0;
					s1c_cap_m    <= 1'b0;
					s1c_cap_gw   <= 1'b0;
					s1c_cap_gw_u <= 1'b0;
				end else if (s1c_to_j2_raw_s1c) begin
					s1c_v        <= 1'b0;
					s1c_cap      <= 1'b0;
					s1c_cap_m    <= 1'b0;
					s1c_cap_gw   <= 1'b0;
					s1c_cap_gw_u <= 1'b0;
				end else if (s1c_v && !s1c_cap) begin
					s1c_cap      <= 1'b1;
					s1c_cap_m    <= 1'b1;
					s1c_cap_gw   <= 1'b1;
					s1c_cap_gw_u <= 1'b1;
				end
			end

			if (j2_v && (chg_rev || ((fill_raw_fast || fill_raw_r) && j2_miss_r)))
				j2_v <= 1'b0;
			else if (s1c_to_j2)
				j2_v <= 1'b1;
			else if (j2_done)
				j2_v <= 1'b0;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			inv_v_r1     <= 1'b0;
			inv_v_r2     <= 1'b0;
			gw_v_r       <= 1'b0;
			gw_v_r2      <= 1'b0;
			chg_rev_r    <= 1'b0;
			chg_rev_qb   <= 1'b0;
			chg_rev_qc   <= 1'b0;
			chg_rev_qd   <= 1'b0;
			chg_prev_r   <= 1'b0;
			fill_raw_r   <= 1'b0;
			p_chk_inv_r1 <= 1'b0;
			p_chk_inv_r2 <= 1'b0;
			chg_prev_c   <= 8'd0;
			inv_v_r1_c   <= 4'd0;
			gw_v_r_c     <= 4'd0;
			p_stale_c    <= 8'd0;
			w_hld_go_c   <= 8'd0;
		end else begin
			inv_v_r1     <= flush_r[35] ? 1'b0 : inv_valid;
			inv_v_r1_c   <= flush_r[35] ? 4'd0 : {4{inv_valid}};
			inv_v_r2     <= flush_r[35] ? 1'b0 : inv_v_r1;
			gw_v_r       <= flush_r[34] ? 1'b0 : gw_valid;
			gw_v_r_c     <= flush_r[34] ? 4'd0 : {4{gw_valid}};
			gw_v_r2      <= flush_r[34] ? 1'b0 : gw_v_r;
			chg_rev_r    <= flush_r[36] ? 1'b0 : (inv_valid || inv_v_r1_c[3] || gw_valid || gw_v_r_c[0]);
			chg_rev_qb   <= flush_r[36] ? 1'b0 : (inv_valid || inv_v_r1_c[3] || gw_valid || gw_v_r_c[0]);
			chg_rev_qc   <= flush_r[36] ? 1'b0 : (inv_valid || inv_v_r1_c[3] || gw_valid || gw_v_r_c[0]);
			chg_rev_qd   <= flush_r[36] ? 1'b0 : (inv_valid || inv_v_r1_c[3] || gw_valid || gw_v_r_c[0]);
			chg_prev_r   <= flush_r[36] ? 1'b0 : (inv_valid || inv_v_r1 || gw_valid || gw_v_r_c[1] || fill_raw_fast);
			chg_prev_c[3:0] <= flush_r[36] ? 4'd0 : {4{inv_valid || inv_v_r1 || gw_valid || gw_v_r_c[1] || fill_raw_fast}};
			chg_prev_c[7:4] <= flush_r[36] ? 4'd0 : {4{inv_valid || inv_v_r1_c[1] || gw_valid || gw_v_r_c[2] || fill_raw_fast}};
			fill_raw_r   <= flush_r[35] ? 1'b0 : fill_raw;
			p_chk_inv_r1 <= flush_r[35] ? 1'b0 : (p_walk && inv_valid);
			p_chk_inv_r2 <= flush_r[35] ? 1'b0 : p_chk_inv_r1;

			if (flush_r[40])
				p_stale_c <= 8'd0;
			else if (!d_r_v && !err_busy && g_ready && x_walk)
				p_stale_c <= 8'd0;
			else if (p_chk_inv_r2 && p_inv)
				p_stale_c <= 8'hFF;

			if (flush_r[41])
				w_hld_go_c[3:0] <= 4'd0;
			else if (inv_busy_0 && w_valid && !w_hld_v)
				w_hld_go_c[3:0] <= {4{!w_error}};
			else if (!inv_busy_0 && w_hld_v)
				w_hld_go_c[3:0] <= 4'd0;

			if (flush_r[41])
				w_hld_go_c[7:4] <= 4'd0;
			else if (inv_busy_1 && w_valid && !w_hld_v)
				w_hld_go_c[7:4] <= {4{!w_error}};
			else if (!inv_busy_1 && w_hld_v)
				w_hld_go_c[7:4] <= 4'd0;
		end
	end

	/* Replicated control FFs keeping <= 12 FFs per flush_r bit */
	wire p_walk_set_nw = P && !err_busy && g_ready && !d_r_v && !chg_nw_eff && j2_v && j2_go_walk_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			p_v_c    <= 28'd0;
			p_walk_c <= 9'd0;
			j_v_c    <= 8'd0;
			s1a_v_c  <= 12'd0;
			s1b_v_c  <= 12'd0;
			s1c_v_c  <= 16'd0;
			j2_v_c   <= 35'd0;
			s1a_sp_c <= 9'd0;
			s1b_sp_c <= 9'd0;
			s1c_sp_c <= 9'd0;
			j2_sp_c  <= 9'd0;
		end else begin
			if (flush_r[1]) begin
				p_walk_c <= 9'd0;
			end else if (w_v_eff) begin
				p_walk_c <= 9'd0;
			end else if (p_walk_set_nw) begin
				p_walk_c <= 9'h1FF;
			end
			if (flush_r[2]) begin
				p_v_c[7:0] <= 8'd0;
			end else begin
				if (fired_x && j2_src_p) p_v_c[7:0] <= 8'd0;
				if (j_to_p)              p_v_c[7:0] <= 8'hFF;
			end
			if (flush_r[3]) begin
				p_v_c[17:8] <= 10'd0;
			end else begin
				if (fired_x && j2_src_p) p_v_c[17:8] <= 10'd0;
				if (j_to_p_b)            p_v_c[17:8] <= 10'h3FF;
			end
			if (flush_r[38]) begin
				p_v_c[27:18] <= 10'd0;
			end else begin
				if (fired_x && j2_src_p) p_v_c[27:18] <= 10'd0;
				if (j_to_p_c)            p_v_c[27:18] <= 10'h3FF;
			end

			if (flush_r[34]) begin
				j_v_c <= 8'd0;
			end else begin
				if (j_leave_c) j_v_c <= 8'd0;
				if (a_to_j)    j_v_c <= 8'hFF;
			end

			if (flush_r[30]) begin
				s1a_v_c <= 12'd0;
			end else if (chg) begin
				s1a_v_c <= 12'd0;
			end else if (j1_adv_raw_c) begin
				s1a_v_c  <= 12'hFFF;
				s1a_sp_c <= {9{src_p}};
			end else if (s1a_adv_raw_c) begin
				s1a_v_c <= 12'd0;
			end

			if (flush_r[7]) begin
				s1b_v_c <= 12'd0;
			end else if (chg) begin
				s1b_v_c <= 12'd0;
			end else if (s1a_adv_raw_c) begin
				s1b_v_c  <= 12'hFFF;
				s1b_sp_c <= {9{s1a_src_p}};
			end else if (s1b_v) begin
				s1b_v_c <= 12'd0;
			end

			if (flush_r[31]) begin
				s1c_v_c[5:0] <= 6'd0;
			end else if (chg) begin
				s1c_v_c[5:0] <= 6'd0;
			end else if (s1b_v) begin
				s1c_v_c[5:0]  <= 6'h3F;
				s1c_sp_c[5:0] <= {6{s1b_src_p}};
			end else if (s1c_to_j2_raw_s1c) begin
				s1c_v_c[5:0] <= 6'd0;
			end

			if (flush_r[39]) begin
				s1c_v_c[15:6] <= 10'd0;
			end else if (!n_chg_g[7]) begin
				s1c_v_c[15:6] <= 10'd0;
			end else if (s1b_v_c[9]) begin
				s1c_v_c[15:6] <= 10'h3FF;
				s1c_sp_c[8:6] <= {3{s1b_src_p}};
			end else if (s1c_to_j2_raw_s1c2) begin
				s1c_v_c[15:6] <= 10'd0;
			end

			if (flush_r[6]) begin
				j2_v_c[10:0] <= 11'd0;
			end else if (j2_v && (chg_rev || ((fill_raw_fast || fill_raw_r) && j2_miss_r))) begin
				j2_v_c[10:0] <= 11'd0;
			end else if (s1c_to_j2_a) begin
				j2_v_c[10:0] <= 11'h7FF;
			end else if (j2_done) begin
				j2_v_c[10:0] <= 11'd0;
			end

			if (s1c_to_j2_b)
				j2_sp_c <= {9{s1c_sp_c[6]}};

			if (flush_r[32]) begin
				j2_v_c[21:11] <= 11'd0;
				j2_v_c[31]    <= 1'b0;
			end else if (j2_v && (chg_rev_b || ((fill_raw_fast || fill_raw_r) && j2_miss_q[0]))) begin
				j2_v_c[21:11] <= 11'd0;
				j2_v_c[31]    <= 1'b0;
			end else if (s1c_to_j2_c) begin
				j2_v_c[21:11] <= 11'h7FF;
				j2_v_c[31]    <= 1'b1;
			end else if (j2_v && (
				(P && !d_r_v_g[7] && !err_busy && g_ready && ((!chg_rev_b && j2_go_axi_q[0]) || (!chg_nw_eff && j2_go_walk_q[0]))) ||
				(P && !d_r_v_g[7] && !err_busy && !chg_rev_b && j2_go_bad_q[0]) ||
				(P && !p_v_c[10] && !chg_nw_eff && j2_go_j2p_q[0]))) begin
				j2_v_c[21:11] <= 11'd0;
				j2_v_c[31]    <= 1'b0;
			end

			if (flush_r[33]) begin
				j2_v_c[30:22] <= 9'd0;
				j2_v_c[34:32] <= 3'd0;
			end else if (j2_v && (chg_rev_b || ((fill_raw_fast || fill_raw_r) && j2_miss_q[0]))) begin
				j2_v_c[30:22] <= 9'd0;
				j2_v_c[34:32] <= 3'd0;
			end else if (s1c_to_j2_d) begin
				j2_v_c[30:22] <= 9'h1FF;
				j2_v_c[34:32] <= 3'h7;
			end else if (j2_v && (
				(P && !d_r_v_g[8] && !err_busy && g_ready && ((!chg_rev_b && j2_go_axi_q[0]) || (!chg_nw_eff && j2_go_walk_q[0]))) ||
				(P && !d_r_v_g[8] && !err_busy && !chg_rev_b && j2_go_bad_q[0]) ||
				(P && !p_v_c[11] && !chg_nw_eff && j2_go_j2p_q[0]))) begin
				j2_v_c[30:22] <= 9'd0;
				j2_v_c[34:32] <= 3'd0;
			end
		end
	end

	/* Replicated control trees updating d_r/ad_r/j/p/w_hld valid slices & mux select slices */
	wire d_r_set_a   = !d_yield_q[1] && d_on && (HAS_DC != 0);
	wire d_r_set_b   = !d_yield_q[2] && d_on && (HAS_DC != 0);
	wire ad_r_set_a  = a_valid && a_direct && !a_blocked_jp_c;
	wire ad_r_set_b  = a_valid && a_direct && !a_blocked_jp_d;
	wire ad_r_clr_c  = ad_r_take;
	wire j_set_c_a   = P && a_valid && !a_direct && !a_blocked_jp_c && !(ad_r_v && (eq_ad_c[0] && eq_ad_c[1]) && (eq_ad_c[2] && eq_ad_c[3]));
	wire j_set_c_b   = P && a_valid && !a_direct && !a_blocked_jp_d && !(ad_r_v && (eq_ad_c[0] && eq_ad_c[1]) && (eq_ad_c[2] && eq_ad_c[3]));
	wire j_clr_c     = j_leave_ga;
	wire j_clr_cb    = j_leave_gb;
	wire p_set_c_a   = P && n_chg_g[4] && j2_v_c[30] && j2_go_j2p_r && !p_v_c[27];
	wire p_set_c_b   = P && n_chg_g[5] && j2_v_c[29] && j2_go_j2p_r && !p_v_c[25];
	wire p_clr_c     = fired_x && j2_src_p;
	wire inv_busy_3  = inv_valid || inv_v_r1_c[3];
	wire wh_set_c_a  = inv_busy_3 && w_valid;
	wire wh_set_c_b  = inv_busy_1 && w_valid;
	wire wh_clr_c_a  = !inv_busy_3;
	wire wh_clr_c_b  = !inv_busy_1;

	wire s1c_to_j2_d = s1c_v_c[12] && !j2_v_c[31] && n_chg_g[3];
	wire j2_set_c_a  = s1c_v_c[13] && !j2_v_c[32] && n_chg_g[6];
	wire j2_set_c_b  = s1c_v_c[14] && !j2_v_c[33] && n_chg_g[7];
	wire j2_set_pa   = s1c_v_c[15] && !j2_v_c[34] && n_chg_g[6];
	wire j2_set_pb   = s1c_v_c[12] && !j2_v_c[31] && n_chg_g[7];

	wire [4:0] j2_clr_base_q;
	wire [1:0] j2_clr_base_h;
	genvar gjb;
	for (gjb = 0; gjb < 5; gjb = gjb + 1) begin : g_j2_base
		localparam integer JB_IDX = (gjb < 3) ? 1 : 2;
		localparam integer CS_IDX = (gjb < 3) ? 6 : 7;
		wire chg_r_b = (gjb < 3) ? chg_rev_c : chg_rev_d;
`ifdef MUT_PROT_RECHECK
		wire chg_nw_b = 1'b0;
`else
		wire chg_nw_b = inv_valid || gw_valid || chg_prev_c[CS_IDX] || (P && !p_stale_c[CS_IDX] && w_hld_go_c[CS_IDX]);
`endif
		wire j2_fin_aw_q  = P && !d_r_v_g[gjb] && !err_busy && g_ready && ((!chg_r_b && j2_go_axi_q[JB_IDX]) || (!chg_nw_b && j2_go_walk_q[JB_IDX]));
		wire j2_fin_bad_q = P && !d_r_v_g[gjb] && !err_busy && !chg_r_b && j2_go_bad_q[JB_IDX];
		wire j2_fin_p_b   = P && !p_v_c[14 + gjb] && !chg_nw_b && j2_go_j2p_q[JB_IDX];
		assign j2_clr_base_q[gjb] = chg_r_b || ((fill_raw_fast || fill_raw_r) && j2_miss_q[JB_IDX]) || j2_fin_aw_q || j2_fin_bad_q || j2_fin_p_b;
	end
	for (gjb = 0; gjb < 2; gjb = gjb + 1) begin : g_j2_hbase
`ifdef MUT_PROT_RECHECK
		wire chg_nw_hb = 1'b0;
`else
		wire chg_nw_hb = inv_valid || gw_valid || chg_prev_c[7] || (P && !p_stale_c[7] && w_hld_go_c[7]);
`endif
		wire j2_fin_aw_hq  = P && !d_r_v_g[5 + gjb] && !err_busy && g_ready && ((!chg_rev_d && j2_go_axi_q[2]) || (!chg_nw_hb && j2_go_walk_q[2]));
		wire j2_fin_bad_hq = P && !d_r_v_g[5 + gjb] && !err_busy && !chg_rev_d && j2_go_bad_q[2];
		wire j2_fin_p_hb   = P && !p_v_c[20 + gjb] && !chg_nw_hb && j2_go_j2p_q[2];
		assign j2_clr_base_h[gjb] = chg_rev_d || ((fill_raw_fast || fill_raw_r) && j2_miss_q[2]) || j2_fin_aw_hq || j2_fin_bad_hq || j2_fin_p_hb;
	end

	wire [N_GRP-1:0] j2_clr_mux, j2_clr_hmux;
	genvar gjm;
	for (gjm = 0; gjm < N_GRP; gjm = gjm + 1) begin : g_j2_clr
		assign j2_clr_mux[gjm]  = j2_v_c[12 + gjm] && j2_clr_base_q[gjm >> 1];
		assign j2_clr_hmux[gjm] = j2_v_c[12 + ((gjm + 4) & 7)] && j2_clr_base_h[gjm / 5];
	end

	genvar gg_v, gs_v;
	for (gg_v = 0; gg_v < N_GRP; gg_v = gg_v + 1) begin : g_rep_grp
			wire fl_g_src_a = flush_r[8 + gg_v];
			wire fl_g_src_b = flush_r[18 + gg_v];
			wire j2_clr_gg  = j2_clr_mux[gg_v];
			wire j2_clr_hg  = j2_clr_hmux[gg_v];
			wire d_set_g   = !d_r_v_g[gg_v] && ((gg_v < 5) ? d_r_set_a : d_r_set_b);
			wire d_clr_g   =  d_r_v_g[gg_v] && d_r_take_g[gg_v >> 2];
			wire ad_set_g  = !ad_r_v_g[gg_v] && ((gg_v < 5) ? ad_r_set_a : ad_r_set_b);
			wire ad_clr_g  =  ad_r_v_g[gg_v] && ad_r_clr_c;
			wire j_set_g   = !j_v_g[gg_v] && ((gg_v < 5) ? j_set_c_a : j_set_c_b);
			wire j_clr_g   =  j_v_g[gg_v] && ((gg_v < 5) ? j_clr_c : j_clr_cb);
			wire p_set_g   = !p_v_g[gg_v] && ((gg_v < 5) ? p_set_c_a : p_set_c_b);
			wire p_clr_g   =  p_v_g[gg_v] && p_clr_c;
			wire wh_set_g  = !w_hld_v_g[gg_v] && ((gg_v < 5) ? wh_set_c_a : wh_set_c_b);
			wire wh_clr_g  =  w_hld_v_g[gg_v] && wh_clr_c_a;
			wire whm_set_g = !w_hld_m_g[gg_v] && ((gg_v < 5) ? wh_set_c_a : wh_set_c_b);
			wire whm_clr_g =  w_hld_m_g[gg_v] && wh_clr_c_b;

			wire sj2_set_g  = !sel_j2_g[gg_v]  && ((gg_v < 5) ? j2_set_c_a : j2_set_c_b);
			wire sj2p_set_g = !sel_j2p_g[gg_v] && ((gg_v < 5) ? j2_set_pa  : j2_set_pb);
			wire sj2_clr_g  = j2_clr_gg;
			wire sj2_set_hg  = !sel_j2_hg[gg_v]  && ((gg_v < 5) ? j2_set_c_b : j2_set_c_a);
			wire sj2p_set_hg = !sel_j2p_hg[gg_v] && ((gg_v < 5) ? j2_set_pb  : j2_set_pa);
			wire sj2_clr_hg  = j2_clr_hg;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					flush_ga[gg_v]   <= 1'b0;
					flush_gb[gg_v]   <= 1'b0;
					flush_gc[gg_v]   <= 1'b0;
					flush_gd[gg_v]   <= 1'b0;
					flush_ge[gg_v]   <= 1'b0;
					flush_gf[gg_v]   <= 1'b0;
					flush_gg[gg_v]   <= 1'b0;
					flush_gh[gg_v]   <= 1'b0;
					d_r_v_g[gg_v]    <= 1'b0;
					ad_r_v_g[gg_v]   <= 1'b0;
					j_v_g[gg_v]      <= 1'b0;
					p_v_g[gg_v]      <= 1'b0;
					w_hld_v_g[gg_v]  <= 1'b0;
					w_hld_m_g[gg_v]  <= 1'b0;
					sel_j2_g[gg_v]   <= 1'b0;
					sel_j2p_g[gg_v]  <= 1'b0;
					sel_j2_hg[gg_v]  <= 1'b0;
					sel_j2p_hg[gg_v] <= 1'b0;
				end else begin
					flush_ga[gg_v]   <= flush_r0[5];
					flush_gb[gg_v]   <= flush_r0[6];
					flush_gc[gg_v]   <= flush_r0[7];
					flush_gd[gg_v]   <= flush_r0[8];
					flush_ge[gg_v]   <= flush_r0[9];
					flush_gf[gg_v]   <= flush_r0[10];
					flush_gg[gg_v]   <= flush_r0[11];
					flush_gh[gg_v]   <= flush_r0[12];
					if (fl_g_src_a && (ROOT_KEEP == 0)) begin
						d_r_v_g[gg_v]   <= 1'b0;
					end else begin
						if (d_clr_g)       d_r_v_g[gg_v]   <= 1'b0;
						else if (d_set_g)  d_r_v_g[gg_v]   <= 1'b1;
					end
					if (fl_g_src_a) begin
						ad_r_v_g[gg_v]  <= 1'b0;
						j_v_g[gg_v]     <= 1'b0;
						p_v_g[gg_v]     <= 1'b0;
					end else begin
						if (ad_clr_g)      ad_r_v_g[gg_v]  <= 1'b0;
						else if (ad_set_g) ad_r_v_g[gg_v]  <= 1'b1;
						if (j_set_g)       j_v_g[gg_v]     <= 1'b1;
						else if (j_clr_g)  j_v_g[gg_v]     <= 1'b0;
						if (p_set_g)       p_v_g[gg_v]     <= 1'b1;
						else if (p_clr_g)  p_v_g[gg_v]     <= 1'b0;
					end
					if (fl_g_src_b) begin
						w_hld_v_g[gg_v] <= 1'b0;
						w_hld_m_g[gg_v] <= 1'b0;
						sel_j2_g[gg_v]  <= 1'b0;
						sel_j2p_g[gg_v] <= 1'b0;
						sel_j2_hg[gg_v]  <= 1'b0;
						sel_j2p_hg[gg_v] <= 1'b0;
					end else begin
						if (wh_set_g)      w_hld_v_g[gg_v] <= 1'b1;
						else if (wh_clr_g) w_hld_v_g[gg_v] <= 1'b0;
						if (whm_set_g)     w_hld_m_g[gg_v] <= 1'b1;
						else if (whm_clr_g) w_hld_m_g[gg_v] <= 1'b0;
						if (sj2_set_g)     sel_j2_g[gg_v]  <= 1'b1;
						else if (sj2_clr_g) sel_j2_g[gg_v] <= 1'b0;
						if (sj2p_set_g)    sel_j2p_g[gg_v] <= 1'b1;
						else if (sj2_clr_g) sel_j2p_g[gg_v] <= 1'b0;
						if (sj2_set_hg)     sel_j2_hg[gg_v]  <= 1'b1;
						else if (sj2_clr_hg) sel_j2_hg[gg_v] <= 1'b0;
						if (sj2p_set_hg)    sel_j2p_hg[gg_v] <= 1'b1;
						else if (sj2_clr_hg) sel_j2p_hg[gg_v] <= 1'b0;
					end
				end
			end

			for (gs_v = 0; gs_v < SL_PER_GRP; gs_v = gs_v + 1) begin : g_sl_v
				localparam integer SL = gg_v * SL_PER_GRP + gs_v;
				if (SL < N_SL) begin : g_sl_act
					always @(posedge clk or negedge rst_n) begin
						if (!rst_n) begin
							d_r_v_sl[SL]   <= 1'b0;
							ad_r_v_sl[SL]  <= 1'b0;
							j_cap_s[SL]    <= 1'b0;
							p_v_sl[SL]     <= 1'b0;
							w_hld_v_sl[SL] <= 1'b0;
							w_hld_m_sl[SL] <= 1'b0;
							sel_d_sl[SL]   <= 1'b0;
							sel_j2_sl[SL]  <= 1'b0;
							sel_j2p_sl[SL] <= 1'b0;
						end else begin
							d_r_v_sl[SL]   <= (flush_ga[gg_v] && (ROOT_KEEP == 0)) ? 1'b0 : ((d_r_v_sl[SL]  && !d_clr_g)  || d_set_g);
							ad_r_v_sl[SL]  <= flush_gb[gg_v] ? 1'b0 : ((ad_r_v_sl[SL] && !ad_clr_g) || ad_set_g);
							j_cap_s[SL]    <= flush_gc[gg_v] ? 1'b0 : j_cap_m[SL & 3];
							p_v_sl[SL]     <= flush_gd[gg_v] ? 1'b0 : ((p_v_sl[SL]    && !p_clr_g)  || p_set_g);
							w_hld_v_sl[SL] <= flush_ge[gg_v] ? 1'b0 : ((w_hld_v_sl[SL] && !wh_clr_g) || wh_set_g);
							w_hld_m_sl[SL] <= flush_gf[gg_v] ? 1'b0 : ((w_hld_m_sl[SL] && !whm_clr_g) || whm_set_g);
							sel_d_sl[SL]   <= (flush_gg[gg_v] && (ROOT_KEEP == 0)) ? 1'b0 : ((sel_d_sl[SL]  && !d_clr_g)  || d_set_g);
							sel_j2_sl[SL]  <= flush_gh[gg_v] ? 1'b0 : ((sel_j2_sl[SL] && !sj2_clr_g) || sj2_set_g);
							if (sj2p_set_g)
								sel_j2p_sl[SL] <= s1c_sp_grp[gg_v];
						end
					end
				end
			end

			for (gs_v = 0; gs_v < HD_PER_GRP; gs_v = gs_v + 1) begin : g_hd_v
				localparam integer HSL = gg_v * HD_PER_GRP + gs_v;
				if (HSL < N_HD_SL) begin : g_hd_act
					always @(posedge clk or negedge rst_n) begin
						if (!rst_n) begin
							d_r_v_hd[HSL]   <= 1'b0;
							ad_r_v_hd[HSL]  <= 1'b0;
							j_v_hd[HSL]     <= 1'b0;
							p_v_hd[HSL]     <= 1'b0;
							sel_d_hd[HSL]   <= 1'b0;
							sel_j2_hd[HSL]  <= 1'b0;
							sel_j2p_hd[HSL] <= 1'b0;
						end else begin
							d_r_v_hd[HSL]  <= (flush_ga[gg_v] && (ROOT_KEEP == 0)) ? 1'b0 : ((d_r_v_hd[HSL]  && !d_clr_g)  || d_set_g);
							ad_r_v_hd[HSL] <= flush_gb[gg_v] ? 1'b0 : ((ad_r_v_hd[HSL] && !ad_clr_g) || ad_set_g);
							j_v_hd[HSL]    <= flush_gc[gg_v] ? 1'b0 : ((j_v_hd[HSL]    && !j_clr_g)  || j_set_g);
							p_v_hd[HSL]    <= flush_gd[gg_v] ? 1'b0 : ((p_v_hd[HSL]    && !p_clr_g)  || p_set_g);
							sel_d_hd[HSL]  <= (flush_gg[gg_v] && (ROOT_KEEP == 0)) ? 1'b0 : ((sel_d_hd[HSL]  && !d_clr_g) || d_set_g);
							sel_j2_hd[HSL] <= flush_gh[gg_v] ? 1'b0 : ((sel_j2_hd[HSL] && !sj2_clr_hg) || sj2_set_hg);
							if (sj2p_set_hg)
								sel_j2p_hd[HSL] <= s1c_sp_grp[gg_v];
						end
					end
				end
			end
		end

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				j_cap_m <= 4'd0;
			else if (flush_r[40])
				j_cap_m <= 4'd0;
			else
				j_cap_m <= {4{a_to_j}};
		end

		/* Sliced data payload registers gated ONLY by pure FFs (<= 8 FFs per slice FF) */
		for (gw_sl = 0; gw_sl < N_SL; gw_sl = gw_sl + 1) begin : g_data_sl
			localparam integer B0 = gw_sl * SL_W;
			localparam integer BW = (B0 + SL_W <= LB) ? SL_W : (LB - B0);
			always @(posedge clk) begin
				a_data_q0[B0 +: BW] <= a_data[B0 +: BW];
				a_data_q1[B0 +: BW] <= a_data_q0[B0 +: BW];
				if (!d_r_v_sl[gw_sl])
					d_r_data[B0 +: BW] <= d_data[B0 +: BW];
				if (!ad_r_v_sl[gw_sl])
					ad_r_data[B0 +: BW] <= a_data[B0 +: BW];
				if (j_cap_s[gw_sl])
					j_data[B0 +: BW] <= a_data_q1[B0 +: BW];
				if (!p_v_sl[gw_sl])
					p_data[B0 +: BW] <= j_data[B0 +: BW];
				if (!w_hld_v_sl[gw_sl])
					w_hld_data[B0 +: BW] <= w_rdata[B0 +: BW];
			end
		end

		/* Sliced header + line registers gated ONLY by pure FFs */
		wire [HPW+LA_W-1:0] d_hl_in = {d_line, d_head[HPW-1:0]};
		wire [HPW+LA_W-1:0] a_hl_in = {a_line, a_head[HPW-1:0]};
		reg  [HPW+LA_W-1:0] d_hl_r, ad_hl_r, j_hl_r, p_hl_r;
		for (gw_sl = 0; gw_sl < N_HD_SL; gw_sl = gw_sl + 1) begin : g_hl_sl
			localparam integer B0 = gw_sl * HD_SL_W;
			localparam integer BW = (B0 + HD_SL_W <= HPW + LA_W) ? HD_SL_W : (HPW + LA_W - B0);
			always @(posedge clk) begin
				if (!d_r_v_hd[gw_sl])
					d_hl_r[B0 +: BW] <= d_hl_in[B0 +: BW];
				if (!ad_r_v_hd[gw_sl])
					ad_hl_r[B0 +: BW] <= a_hl_in[B0 +: BW];
				if (!j_v_hd[gw_sl])
					j_hl_r[B0 +: BW] <= a_hl_in[B0 +: BW];
				if (!p_v_hd[gw_sl])
					p_hl_r[B0 +: BW] <= j_hl_r[B0 +: BW];
			end
		end

	/* Aliases keeping hierarchical names valid (driven by sliced header/line regs) */
	always @(*) begin
		d_r_head  = d_hl_r[HPW-1:0];
		d_r_line  = d_hl_r[HPW +: LA_W];
		ad_r_head = ad_hl_r[HPW-1:0];
		ad_r_line = ad_hl_r[HPW +: LA_W];
		j_head    = j_hl_r[HPW-1:0];
		j_line    = j_hl_r[HPW +: LA_W];
		p_head    = p_hl_r[HPW-1:0];
		p_line    = p_hl_r[HPW +: LA_W];
	end

	always @(posedge clk) begin
		if (!d_r_v) begin
			d_r_inside <= d_inside;
			d_r_nc     <= d_head[EXTHW] || d_head[HW];
		end
		if (!ad_r_v) begin
			ad_r_inside <= a_inside;
			ad_r_tw     <= a_tw;
			ad_r_chk    <= a_chk;
			ad_r_nc     <= a_head[EXTHW] || a_head[HW];
			ad_r_atom   <= a_atom;
		end
		if (!j_v_c[3])
			j_idx[GW/2-1:0] <= a_idx[GW/2-1:0];
		if (!j_v_c[4])
			j_idx[GW-1:GW/2] <= a_idx[GW-1:GW/2];
		if (!j_v_c[5]) begin
			j_rng     <= a_rng;
			j_write_r <= a_head[1] || rmw_of(a_head[19:12]);
			j_nc_r    <= a_head[EXTHW] || a_head[HW];
			j_atom_r  <= a_atom;
		end
		if (!p_v_c[12])
			p_idx[GW/2-1:0] <= j_idx[GW/2-1:0];
		if (!p_v_c[13])
			p_idx[GW-1:GW/2] <= j_idx[GW-1:GW/2];
		if (!p_v_c[11]) begin
			p_rng     <= j_rng;
			p_write_r <= j_write_r;
			p_nc_r    <= j_nc_r;
			p_atom_r  <= j_atom_r;
		end
	end

	/* ------------------------------------------- J and P control */

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			j_v_r    <= 1'b0;
			p_v_r    <= 1'b0;
			p_walk_r <= 1'b0;
			p_stale  <= 1'b0;
			p_err    <= 1'b0;
			inv_pend <= 1'b0;
		end else if (flush_r[4]) begin
			j_v_r    <= 1'b0;
			p_v_r    <= 1'b0;
			p_walk_r <= 1'b0;
			p_stale  <= 1'b0;
			p_err    <= 1'b0;
			inv_pend <= 1'b0;
		end else begin
			if (j_leave)
				j_v_r <= 1'b0;
			if (a_to_j)
				j_v_r <= 1'b1;
			if (fired_x && j2_src_p) begin
				p_v_r    <= 1'b0;
				inv_pend <= 1'b0;
			end
			if (j_to_p) begin
				p_v_r <= 1'b1;
				p_err <= 1'b0;
			end
			if (!d_r_v && !err_busy && g_ready && x_walk) begin
				p_walk_r <= 1'b1;
				p_stale  <= 1'b0;
			end
			if (p_walk && inv_valid) begin
				inv_pend <= 1'b1;
			end else if (p_chk_inv_r2) begin
				if (p_inv)
					p_stale <= 1'b1;
				else if (!p_stale)
					inv_pend <= 1'b0;
			end
			if (w_v_eff) begin
				p_walk_r <= 1'b0;
				p_err    <= w_err_eff;
				if (!w_stale)
					inv_pend <= 1'b0;
			end
		end
	end

	/* Keep replicated g_line/g_user sel_w helper FFs synchronized without bloating flush_r */
	integer gjw;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			dr_vw_l <= {N_WL_SL{1'b0}};
			j2_gw_l <= {N_WL_SL{1'b0}};
			dr_vw_u <= {N_U_SL{1'b0}};
			j2_gw_u <= {N_U_SL{1'b0}};
		end else begin
			dr_vw_l <= {N_WL_SL{(d_r_v && !d_r_take) || (!d_r_v && !d_yield_q[1] && d_on && (HAS_DC != 0))}};
			for (gjw = 0; gjw < N_WL_SL; gjw = gjw + 1) begin
				if (s1c_to_j2_raw_gw)
					j2_gw_l[gjw] <= s1c_sp_b && !s1c_p_err && s1c_miss_gw;
			end

			dr_vw_u <= {N_U_SL{(d_r_v && !d_r_take) || (!d_r_v && !d_yield_q[1] && d_on && (HAS_DC != 0))}};
			for (gjw = 0; gjw < N_U_SL; gjw = gjw + 1) begin
				if (s1c_to_j2_raw_s1c2)
					j2_gw_u[gjw] <= s1c_sp_grp[9] && !s1c_perr_u && s1c_miss_gw_u;
			end
		end
	end

	wire unused_ok = &{1'b0, a_head, d_head, g_head_w, bad_head_w, j_head, p_head, d_r_head,
		ad_r_head, ad_r_tw, ad_r_line, d_r_inside, ad_r_inside, j2_ok_r, j2_ref_r, s_ok, s_refuse, s_miss,
		lim_up, tgran, p_idx, tend, a_idx_bo, w_line_co, gw_v_r2, x_valid, chg_rev_r, fill_raw_r,
		lim_up_co, g_diff_bo, tgran_co, tend_co, aperture_base[11:0], inv_v_r2,
		tbase_ceil_co, tend_ceil_co, a_sub_tb_unused, a_sub_te_unused, unused_tw_fn,
		s1c_b, s1c_hit, s1c_cam, s1c_src_p, n_chg, gw_v_r_c, j2_fin_p_b,
		j2_v_c[30:29], s1c_to_j2, j1_adv_raw_c, g0_r, g0_plb_r, GW_ZERO, a_take, d_take,
		dc_prot_allow, disp_prot_chk_pa, LOCAL_BASE, LOCAL_BYTES};
	end
	endgenerate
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
 * atg_mc_prot: the grant of the MC's root and the session protection
 * check (spec/gpu/mc/atg_mc_prot.md, docs/ghci.md section 11.6).
 *
 * Inputs: the complete request of the tree's assembly buffer (A) and, with
 * HAS_DC, that of the display controller's own entry (D); both as header
 * and data flits (spec/common/am_amb_to_rt.md; with HAS_PROT the header
 * carries chk at bit 3 and tbl and the slot after the byte enables).  It
 * grants one request per cycle to the AXI master (g_*) or refuses one
 * (bad, one cycle; the root then sends its error response).  Nothing is
 * granted or refused while err_busy (a refusal's response waits).
 *
 * Without HAS_PROT: A and D are checked against the aperture and the VRAM
 * window only, as before.
 *
 * With HAS_PROT:
 *   - A write into [tbase, + the table's bytes) without tbl is refused
 *     (protection), whatever chk says; tbase = 0: no table.
 *   - A request with chk goes from A to the judge stage J (one cycle), where
 *     the granule g = address >> 12 is looked up in the PLB (PLB lines of
 *     the protection table, fully associative, round-robin) and in the
 *     grant CAM (atg_mc_grant) at the same time.  Allowed: own (the byte's
 *     slot is the request's, not a write to a read-only byte), public (a
 *     read of a byte with [7]), or a grant.  Refused: g outside [G0, G1),
 *     tbase = 0, or a PLB hit that allows nothing.  A miss moves to the
 *     park P, which reads the table's line from memory (a walk: client
 *     0xFF, its response comes back on w_*), fills the PLB and is judged
 *     again; a walk's AXI error refuses it (bad_mem).  While P waits, the
 *     requests of other clients pass; a client with a request in J or P has
 *     its later requests wait (order per client).
 *   - Judgements are not used in a cycle where the PLB or the CAM changes
 *     (a fill, inv_valid, gw_valid): they are made again a cycle later.
 *   - inv_valid invalidates the PLB lines that overlap the granules
 *     [inv_g, inv_g + inv_n) (inv_n = 0: all).  An overlapping invalidation
 *     while a walk is out makes that walk's line stale: it is not filled
 *     and is read again; inv_pending is 1 from then until a walk's line is
 *     filled or P leaves (the firmware waits for 0 before its next
 *     invalidation).
 *   - The requests of RMW_MASK's clients (the atomic unit) are judged as
 *     writes.
 *
 * Priorities: D, then the walk, then J or P, then A.  rst_n and flush
 * empty J, P, the PLB and the CAM.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_prot #(
	parameter HAS_PROT = 0,
	parameter HAS_PMEM = 0,
	parameter HAS_DC = 0,	/* D: the root client's own entry */
	parameter NCLIENT = 2,
	parameter [NCLIENT-1:0] RMW_MASK = {NCLIENT{1'b0}},
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter VRAM_AW = 32,
	parameter [ADDR_W-1:0] VRAM_BASE = {ADDR_W{1'b0}},
	parameter [ADDR_W-1:0] LOCAL_BASE = {ADDR_W{1'b0}},
	parameter [ADDR_W-1:0] LOCAL_BYTES = {ADDR_W{1'b0}},
	parameter RW = 1,	/* route bits */
	parameter PLB = 4,	/* PLB lines */
	parameter PLB_W = 2,	/* clog2(PLB) */
	parameter NGRANT = 8,
	parameter GIDX_W = 3,	/* clog2(NGRANT) */
	parameter ROOT_KEEP = 0
) (
	input wire clk,
	input wire rst_n,
	input wire flush,

	/* A: the tree's request (held until a_take). */
	input wire a_valid,
	input wire [LINE_BYTES*8-1:0] a_head,
	input wire [LINE_BYTES*8-1:0] a_data,
	input wire a_ap,
	input wire a_atom,
	output wire a_take,

	/* D: the display controller's request (HAS_DC). */
	input wire d_valid,
	input wire [LINE_BYTES*8-1:0] d_head,
	input wire [LINE_BYTES*8-1:0] d_data,
	input wire d_ap,
	output wire d_take,

	input wire [ADDR_W-1:0] aperture_base,
	input wire [ADDR_W-1:0] aperture_limit,

	/* To am_axi_master. */
	output wire g_valid,
	input wire g_ready,
	output wire g_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] g_line,
	output wire [LINE_BYTES-1:0] g_be,
	output wire [LINE_BYTES*8-1:0] g_wdata,
	output wire [16+RW-1:0] g_user,
	output wire g_nc,
	output wire g_atom,

	/* Refusals and the requests that left the root. */
	input wire err_busy,
	output wire bad,
	output wire [20+RW+(VRAM_AW-LINE_SHIFT)+LINE_BYTES+7-1:0] bad_head,
	output wire [ADDR_W-LINE_SHIFT-1:0] bad_line,
	output wire bad_prot,
	output wire bad_mem,
	output wire bad_nofault,
	output wire done,	/* a request was granted to AXI or refused (not a walk) */
	output wire done_chk,	/* ... and it had chk */

	/* The walk's response (the AXI master's response with client 0xFF). */
	input wire w_valid,
	input wire w_error,
	input wire [LINE_BYTES*8-1:0] w_rdata,

	/* From the CP. */
	input wire [ADDR_W-1:0] tbase,
	input wire inv_valid,
	input wire [ADDR_W-13:0] inv_g,
	input wire [31:0] inv_n,
	output wire inv_pending,
	input wire gw_valid,
	input wire [GIDX_W-1:0] gw_idx,
	input wire [73:0] gw_data,

	/* PA-level protected memory (HAS_PMEM) & display flip check */
	input wire dc_prot_allow,
	input wire disp_prot_chk_valid,
	input wire [ADDR_W-1:0] disp_prot_chk_pa,
	output wire disp_prot_chk_ready,
	output wire disp_prot_chk_hit
);
	localparam P = HAS_PROT != 0;
	localparam PM = (HAS_PMEM != 0) && (HAS_PROT == 0);
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LB = LINE_BYTES * 8;
	localparam LAW = VRAM_AW - LINE_SHIFT;
	localparam HW = 20 + RW + LAW + LINE_BYTES;
	localparam HPW = HW + 7;	/* the header bits kept: up to tbl and the slot */
	localparam EXTHW = HPW + 10;	/* +{req_exec_type[1:0], req_session[3:0], CLIENT_HI[3:0]} */
	localparam GW = ADDR_W - 12;	/* granule number bits */
	localparam GS = 12 - LINE_SHIFT;	/* line bits inside a granule */
	localparam TAGW = GW - LINE_SHIFT;	/* PLB tag: the table's line index */
	localparam [ADDR_W:0] PM_LOCAL_END = {1'b0, LOCAL_BASE} + {1'b0, LOCAL_BYTES};
	localparam [GW-1:0] PM_G0 = LOCAL_BASE[ADDR_W-1:12];
	localparam [ADDR_W:0] PM_NGRAN = {1'b0, LOCAL_BYTES} >> 12;
	localparam [ADDR_W:0] PM_BYTES_RAW = (PM_NGRAN + {{(ADDR_W-2){1'b0}}, 3'd7}) >> 3;
	localparam [ADDR_W:0] PM_TBYTES = (LOCAL_BYTES != {ADDR_W{1'b0}}) ?
		(((PM_BYTES_RAW + {{(ADDR_W+1-12){1'b0}}, 12'hFFF}) >> 12) << 12) : {(ADDR_W+1){1'b0}};

	/* ------------------------------------------------ header fields */

	function [LA_W-1:0] line_of;
		input [LAW-1:0] off;	/* the header's line inside the window */
		begin
			line_of = {LA_W{1'b0}};
			line_of[LAW-1:0] = off;
			if (VRAM_AW < ADDR_W)
				line_of = line_of | (VRAM_BASE[ADDR_W-1:LINE_SHIFT] &
					~{{(ADDR_W-VRAM_AW){1'b0}}, {LAW{1'b1}}});
		end
	endfunction

	function rmw_of;
		input [7:0] client;
		integer k;
		begin
			rmw_of = 1'b0;
			for (k = 0; k < NCLIENT; k = k + 1)
				if (client == k[7:0])
					rmw_of = RMW_MASK[k];
		end
	endfunction

	/* -------------------------------------- the table and its range */

	wire [GW-1:0] g0_w = aperture_base[ADDR_W-1:12];
	wire [ADDR_W:0] lim_up;
	wire lim_up_co;
	am_add #(.W(ADDR_W+1)) lim_up_add (
		.a({1'b0, aperture_limit}), .b({{(ADDR_W+1-12){1'b0}}, 12'hFFF}), .ci(1'b0),
		.s(lim_up), .co(lim_up_co)
	);
	wire [GW:0] g1_w = lim_up[ADDR_W:12];

	reg [GW-1:0] g0_r;
	reg [GW:0] g1_r;
	reg [ADDR_W-1:0] tbase_s1, tbase_r;
	reg tb_on_s1, tb_on_r;
	reg [GW:0] g_diff_s2;
	reg [ADDR_W:0] tbytes_s3;
	reg [ADDR_W:0] tend_r;

	/* The table's bytes: one per granule of [G0, G1), rounded up to 4 KiB. */
	wire [GW:0] g_diff;
	wire g_diff_bo;
	am_sub #(.W(GW+1)) g_diff_sub (
		.a(g1_r), .b({1'b0, g0_r}), .bi(1'b0), .d(g_diff), .bo(g_diff_bo)
	);
	wire [ADDR_W:0] tgran;
	wire tgran_co;
	am_add #(.W(ADDR_W+1)) tgran_add (
		.a({{(ADDR_W-GW){1'b0}}, g_diff_s2}), .b({{(ADDR_W+1-12){1'b0}}, 12'hFFF}), .ci(1'b0),
		.s(tgran), .co(tgran_co)
	);
	wire [ADDR_W:0] tbytes = {tgran[ADDR_W:12], 12'd0};
	wire [ADDR_W:0] tend;
	wire tend_co;
	am_add #(.W(ADDR_W+1)) tend_add (
		.a({1'b0, tbase_s1}), .b(tbytes_s3), .ci(1'b0), .s(tend), .co(tend_co)
	);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			g0_r <= {GW{1'b0}};
			g1_r <= {(GW+1){1'b0}};
			tbase_s1 <= {ADDR_W{1'b0}};
			tbase_r <= {ADDR_W{1'b0}};
			tb_on_s1 <= 1'b0;
			tb_on_r <= 1'b0;
			g_diff_s2 <= {(GW+1){1'b0}};
			tbytes_s3 <= {(ADDR_W+1){1'b0}};
			tend_r <= {(ADDR_W+1){1'b0}};
		end else begin
			g0_r <= g0_w;
			g1_r <= g1_w;
			tbase_s1 <= tbase;
			tbase_r <= tbase_s1;
			tb_on_s1 <= P && (tbase != {ADDR_W{1'b0}});
			tb_on_r <= tb_on_s1;
			g_diff_s2 <= g_diff;
			tbytes_s3 <= tbytes;
			tend_r <= tend;
		end
	end

	wire [GW-1:0] g0 = g0_r;
	wire [GW:0] g1 = g1_r;
	wire tb_on = tb_on_r;

	localparam integer CMP_NC = (ADDR_W + 1 + 4) / 5;

	/* A write into the table without tbl (with HAS_PROT and a table); chunked compare <= 8 cmos3. */
	function cmp_lt_chunked;
		input [ADDR_W:0] lhs;
		input [ADDR_W:0] rhs;
		integer ci, bi, ri;
		reg [4:0] lc, rc;
		reg res;
		begin
			res = 1'b0;
			for (ci = 0; ci < CMP_NC; ci = ci + 1) begin
				bi = ci * 5;
				lc = 5'd0;
				rc = 5'd0;
				for (ri = 0; ri < 5; ri = ri + 1) begin
					if ((bi + ri) <= ADDR_W) begin
						lc[ri] = lhs[bi + ri];
						rc[ri] = rhs[bi + ri];
					end
				end
				if (lc != rc)
					res = (lc < rc);
			end
			cmp_lt_chunked = res;
		end
	endfunction

	function tw_bad_of;
		input [LB-1:0] h;
		input [LA_W-1:0] line;
		reg [ADDR_W:0] a;
		begin
			a = {1'b0, line, {LINE_SHIFT{1'b0}}};
`ifdef MUT_PROT_TBL
			tw_bad_of = 1'b0;
`else
			tw_bad_of = tb_on && h[1] && !h[HW] &&
				!cmp_lt_chunked(a, {1'b0, tbase_r}) && cmp_lt_chunked(a, tend_r);
`endif
		end
	endfunction

	/* --------------------------------------------------- A and D */

	wire [LA_W-1:0] a_line = line_of(a_head[20+RW +: LAW]);
	wire [LA_W-1:0] d_line = line_of(d_head[20+RW +: LAW]);

	wire [GW-1:0] a_g = a_line[LA_W-1:GS];
	wire a_rng = tb_on && a_g >= g0 && {1'b0, a_g} < g1;
	wire [GW-1:0] a_idx;
	wire a_idx_bo;
	am_sub #(.W(GW)) a_idx_sub (.a(a_g), .b(g0), .bi(1'b0), .d(a_idx), .bo(a_idx_bo));

	wire a_inside = a_ap && !a_head[2];
	wire a_tw = tw_bad_of(a_head, a_line);
`ifdef MUT_PROT_NOCHK
	wire a_chk = 1'b0;
`else
	wire a_chk = P && a_head[3];
`endif
	wire a_direct = !a_chk || !a_inside || a_tw;
	wire a_isbad = !a_inside || a_tw;
	wire d_on = HAS_DC != 0 && d_valid;
	wire d_inside = d_ap && !d_head[2];

	/* ------------------------------------------------ PMEM vs J/P */
	generate
	if (PM) begin : g_pmem
		localparam [2:0] PM_IDLE      = 3'd0,
		                 PM_LK1       = 3'd1,
		                 PM_LK2       = 3'd2,
		                 PM_DECIDE    = 3'd3,
		                 PM_WALK_REQ  = 3'd4,
		                 PM_WALK_WAIT = 3'd5,
		                 PM_FILL_WAIT = 3'd6,
		                 PM_WALK_ERR  = 3'd7;
		localparam [1:0] PM_SRC_A    = 2'd0,
		                 PM_SRC_D    = 2'd1,
		                 PM_SRC_DISP = 2'd2;

		reg [2:0] pm_st;
		reg [1:0] pm_src;
		reg [GW-1:0] pm_g;
		reg pm_stale, pm_inv_pend;
		reg pm_inv_r1, pm_inv_r2, pm_chk_inv_r1, pm_chk_inv_r2;
		reg pm_w_hld_v, pm_w_hld_err;
		reg [LB-1:0] pm_w_hld_data;

		wire pm_tb_on = (LOCAL_BYTES != {ADDR_W{1'b0}}) && (tbase_r != {ADDR_W{1'b0}});
		wire [ADDR_W:0] pm_tend;
		wire pm_tend_co;
		am_add #(.W(ADDR_W+1)) u_pm_tend (
			.a({1'b0, tbase_r}), .b(PM_TBYTES), .ci(1'b0), .s(pm_tend), .co(pm_tend_co)
		);

		wire pm_d_on = d_on;
		wire pm_d_inside = d_inside;
		wire [ADDR_W:0] pm_d_addr = {1'b0, d_line, {LINE_SHIFT{1'b0}}};
		wire pm_d_in_local = (LOCAL_BYTES != {ADDR_W{1'b0}}) &&
			(pm_d_addr >= {1'b0, LOCAL_BASE}) && (pm_d_addr < PM_LOCAL_END);
		wire pm_d_need_chk = pm_tb_on && !dc_prot_allow && pm_d_inside && pm_d_in_local;
		wire pm_d_dir_ok   = pm_d_inside && !pm_d_need_chk;
		wire pm_d_dir_bad  = !pm_d_inside;

		wire pm_a_inside   = a_inside;
		wire pm_a_nc       = a_head[EXTHW] || a_head[HW];
		wire pm_a_prot     = a_head[EXTHW+1];
		wire pm_a_tbl      = a_head[HW];
		wire pm_a_wr_rmw   = a_head[1] || rmw_of(a_head[19:12]);
		wire [ADDR_W:0] pm_a_addr = {1'b0, a_line, {LINE_SHIFT{1'b0}}};
		wire pm_a_in_local = (LOCAL_BYTES != {ADDR_W{1'b0}}) &&
			(pm_a_addr >= {1'b0, LOCAL_BASE}) && (pm_a_addr < PM_LOCAL_END);
		wire pm_a_in_tbl   = pm_tb_on &&
			(pm_a_addr >= {1'b0, tbase_r}) && (pm_a_addr < pm_tend);
		wire pm_a_tw_bad   = pm_a_in_tbl && a_head[1] && !pm_a_tbl;
		wire pm_a_host_bad = pm_tb_on && pm_a_inside && !pm_a_in_local && pm_a_prot && pm_a_wr_rmw;
		wire pm_a_dir_bad  = !pm_a_inside || pm_a_tw_bad || pm_a_host_bad;
		wire pm_a_dir_bprot = pm_a_inside && (pm_a_tw_bad || pm_a_host_bad);
		wire pm_a_need_chk = pm_tb_on && !pm_a_dir_bad && pm_a_in_local && !(pm_a_tbl && pm_a_in_tbl);
		wire pm_a_dir_ok   = !pm_a_dir_bad && !pm_a_need_chk;

		wire [ADDR_W:0] pm_dc_addr = {1'b0, disp_prot_chk_pa};
		wire pm_dc_in_local = (LOCAL_BYTES != {ADDR_W{1'b0}}) &&
			(pm_dc_addr >= {1'b0, LOCAL_BASE}) && (pm_dc_addr < PM_LOCAL_END);
		wire pm_dc_need_chk = disp_prot_chk_valid && pm_tb_on && pm_dc_in_local;
		wire pm_dc_dir_nohit = (pm_st == PM_IDLE || pm_src != PM_SRC_DISP) &&
			disp_prot_chk_valid && (!pm_tb_on || !pm_dc_in_local);

		wire [GW-1:0] pm_d_g_raw  = d_line[LA_W-1:GS] - PM_G0;
		wire [GW-1:0] pm_a_g_raw  = a_line[LA_W-1:GS] - PM_G0;
		wire [GW-1:0] pm_dc_g_raw = disp_prot_chk_pa[ADDR_W-1:12] - PM_G0;

		wire [TAGW-1:0] pm_tag = {3'b000, pm_g[GW-1:LINE_SHIFT+3]};
		wire [LINE_SHIFT-1:0] pm_bidx = pm_g[LINE_SHIFT+2:3];
		wire [2:0] pm_bit = pm_g[2:0];

		wire [LA_W-1:0] pm_w_line;
		wire pm_w_line_co;
		am_add #(.W(LA_W)) u_pm_wline (
			.a(tbase_r[ADDR_W-1:LINE_SHIFT]), .b({{(LA_W-TAGW){1'b0}}, pm_tag}), .ci(1'b0),
			.s(pm_w_line), .co(pm_w_line_co)
		);

		wire pm_inv_lt;
		if (PM_G0 != {GW{1'b0}}) begin : g_pm_inv_lt
			assign pm_inv_lt = inv_g < PM_G0;
		end else begin : g_pm_inv_lt0
			assign pm_inv_lt = 1'b0;
		end
		wire [GW-1:0] pm_inv_rel = inv_g - PM_G0;
		wire [GW-1:0] pm_inv_b0 = pm_inv_lt ? {GW{1'b0}} : {3'b000, pm_inv_rel[GW-1:3]};
		wire [32:0] pm_inv_sum = {30'd0, pm_inv_rel[2:0]} + {1'b0, inv_n} + 33'd7;
		wire pm_inv_all = (inv_n == 32'd0) || pm_inv_lt || pm_inv_sum[32];
		wire [31:0] pm_inv_bn = pm_inv_all ? 32'd0 : {3'b000, pm_inv_sum[31:3]};

		wire pm_inv_busy = inv_valid || pm_inv_r1;
		wire pm_inv_any  = inv_valid || pm_inv_r1 || pm_inv_r2;
		wire pm_w_v_eff  = (pm_st == PM_WALK_WAIT) && !pm_inv_busy && (w_valid || pm_w_hld_v);
		wire pm_w_err_eff = pm_w_hld_v ? pm_w_hld_err : w_error;
		wire [LB-1:0] pm_w_rdata_eff = pm_w_hld_v ? pm_w_hld_data : w_rdata;

		wire pm_pl_hit, pm_p_inv;
		wire [7:0] pm_s_b;
		wire pm_w_stale = pm_stale || (pm_inv_r2 && pm_p_inv);
		wire pm_fill = pm_w_v_eff && !pm_w_err_eff && !pm_w_stale;
		wire [LB-1:0] pm_pl_data_unused;

		atg_mc_plb #(
			.PLB(PLB), .PLB_W(PLB_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
			.GW(GW), .TAGW(TAGW)
		) u_pm_plb (
			.clk(clk), .rst_n(rst_n), .flush(flush), .en(1'b1), .g0({GW{1'b0}}),
			.tag(pm_tag), .byte_idx(pm_bidx), .hit(pm_pl_hit),
			.data(pm_pl_data_unused), .byte_data(pm_s_b),
			.fill(pm_fill), .fill_data_en(pm_fill), .fill_tag(pm_tag), .fill_data(pm_w_rdata_eff),
			.inv_valid(inv_valid), .inv_g(pm_inv_b0), .inv_n(pm_inv_bn),
			.w_tag(pm_tag), .w_inv(pm_p_inv)
		);

		wire pm_keep_d = (ROOT_KEEP != 0) && (pm_src == PM_SRC_D);
		wire pm_page_prot = pm_s_b[pm_bit];
		wire pm_dec_ready = (pm_st == PM_DECIDE) && !pm_inv_any && pm_pl_hit;
		wire pm_dec_a_viol = (!pm_a_prot && pm_page_prot) || (pm_a_prot && pm_a_wr_rmw && !pm_page_prot);
		wire pm_dec_d_viol = pm_page_prot && !dc_prot_allow;

		wire pm_g_idle_d = (pm_st == PM_IDLE) && pm_d_on && pm_d_dir_ok && (!flush || ROOT_KEEP != 0);
		wire pm_g_idle_a = (pm_st == PM_IDLE) && !pm_d_on && !pm_dc_need_chk && a_valid && pm_a_dir_ok && !flush;
		wire pm_g_dec_d  = pm_dec_ready && (pm_src == PM_SRC_D) && !pm_dec_d_viol && (!flush || ROOT_KEEP != 0);
		wire pm_g_dec_a  = pm_dec_ready && (pm_src == PM_SRC_A) && !pm_dec_a_viol && !flush;
		wire pm_g_walk   = (pm_st == PM_WALK_REQ) && (!flush || pm_keep_d);

		wire pm_sel_d = pm_g_idle_d || pm_g_dec_d;
		wire pm_sel_a = pm_g_idle_a || pm_g_dec_a;
		wire pm_sel_w = pm_g_walk;

		assign g_valid = !err_busy && (pm_sel_d || pm_sel_a || pm_sel_w);
		wire pm_g_fire = g_valid && g_ready;

		assign g_write = pm_sel_w ? 1'b0 : (pm_sel_d ? d_head[1] : a_head[1]);
		assign g_line  = pm_sel_w ? pm_w_line : (pm_sel_d ? d_line : a_line);
		assign g_be    = pm_sel_w ? {LINE_BYTES{1'b0}} :
			(pm_sel_d ? d_head[20+RW+LAW +: LINE_BYTES] : a_head[20+RW+LAW +: LINE_BYTES]);
		assign g_wdata = pm_sel_d ? d_data : a_data;
		assign g_user  = pm_sel_w ? {{RW{1'b0}}, 8'hFF, 7'd0, pm_keep_d} :
			(pm_sel_d ? {d_head[20 +: RW], d_head[19:4]} : {a_head[20 +: RW], a_head[19:4]});
		assign g_nc    = pm_sel_w ? 1'b1 : (pm_sel_d ? (d_head[EXTHW] || d_head[HW]) : pm_a_nc);
		assign g_atom  = pm_sel_a && a_atom;

		wire pm_b_idle_d = (pm_st == PM_IDLE) && pm_d_on && pm_d_dir_bad && (!flush || ROOT_KEEP != 0);
		wire pm_b_idle_a = (pm_st == PM_IDLE) && !pm_d_on && !pm_dc_need_chk && a_valid && pm_a_dir_bad && !flush;
		wire pm_b_dec_d  = pm_dec_ready && (pm_src == PM_SRC_D) && pm_dec_d_viol && (!flush || ROOT_KEEP != 0);
		wire pm_b_dec_a  = pm_dec_ready && (pm_src == PM_SRC_A) && pm_dec_a_viol && !flush;
		wire pm_b_err_d  = (pm_st == PM_WALK_ERR) && (pm_src == PM_SRC_D) && (!flush || ROOT_KEEP != 0);
		wire pm_b_err_a  = (pm_st == PM_WALK_ERR) && (pm_src == PM_SRC_A) && !flush;

		wire pm_bd_d = pm_b_idle_d || pm_b_dec_d || pm_b_err_d;
		wire pm_bd_a = pm_b_idle_a || pm_b_dec_a || pm_b_err_a;

		assign bad         = !err_busy && (pm_bd_d || pm_bd_a);
		assign bad_head    = pm_bd_d ? d_head[HPW-1:0] : a_head[HPW-1:0];
		assign bad_line    = pm_bd_d ? d_line : a_line;
		assign bad_prot    = (pm_b_idle_a && pm_a_dir_bprot) || pm_b_dec_a;
		assign bad_mem     = pm_b_err_d || pm_b_err_a;
		assign bad_nofault = pm_b_dec_d;

		assign d_take = (pm_g_fire && pm_sel_d) || (bad && pm_bd_d);
		assign a_take = (pm_g_fire && pm_sel_a) || (bad && pm_bd_a);
		assign done   = (pm_g_fire && !pm_sel_w) || bad;
		assign done_chk = 1'b0;
		assign inv_pending = pm_inv_pend;

		wire pm_dc_dec_done = pm_dec_ready && (pm_src == PM_SRC_DISP);
		wire pm_dc_err_done = (pm_st == PM_WALK_ERR) && (pm_src == PM_SRC_DISP);
		assign disp_prot_chk_ready = pm_dc_dir_nohit || pm_dc_dec_done || pm_dc_err_done;
		assign disp_prot_chk_hit   = pm_dc_dir_nohit ? 1'b0 : (pm_dc_err_done ? 1'b1 : pm_page_prot);

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				pm_st         <= PM_IDLE;
				pm_src        <= PM_SRC_A;
				pm_g          <= {GW{1'b0}};
				pm_stale      <= 1'b0;
				pm_inv_pend   <= 1'b0;
				pm_inv_r1     <= 1'b0;
				pm_inv_r2     <= 1'b0;
				pm_chk_inv_r1 <= 1'b0;
				pm_chk_inv_r2 <= 1'b0;
				pm_w_hld_v    <= 1'b0;
				pm_w_hld_err  <= 1'b0;
			end else begin
				pm_inv_r1     <= flush ? 1'b0 : inv_valid;
				pm_inv_r2     <= flush ? 1'b0 : pm_inv_r1;
				pm_chk_inv_r1 <= flush ? 1'b0 : ((pm_st == PM_WALK_WAIT) && inv_valid);
				pm_chk_inv_r2 <= flush ? 1'b0 : pm_chk_inv_r1;

				if (flush && !pm_keep_d) begin
					pm_st       <= PM_IDLE;
					pm_stale    <= 1'b0;
					pm_inv_pend <= 1'b0;
					pm_w_hld_v  <= 1'b0;
				end else begin
					if (pm_st == PM_WALK_WAIT && pm_inv_busy && w_valid && !pm_w_hld_v) begin
						pm_w_hld_v   <= 1'b1;
						pm_w_hld_err <= w_error;
					end else if (pm_w_v_eff && pm_w_hld_v) begin
						pm_w_hld_v <= 1'b0;
					end

					if (pm_st == PM_WALK_WAIT && inv_valid)
						pm_inv_pend <= 1'b1;
					else if (pm_chk_inv_r2) begin
						if (pm_p_inv)
							pm_stale <= 1'b1;
						else if (!pm_stale)
							pm_inv_pend <= 1'b0;
					end

					case (pm_st)
						PM_IDLE: begin
							if (pm_d_on && pm_d_need_chk && (!flush || ROOT_KEEP != 0) && !pm_inv_any) begin
								pm_src <= PM_SRC_D;
								pm_g   <= pm_d_g_raw;
								pm_st  <= PM_LK1;
							end else if (!pm_d_on && pm_dc_need_chk && !flush && !pm_inv_any) begin
								pm_src <= PM_SRC_DISP;
								pm_g   <= pm_dc_g_raw;
								pm_st  <= PM_LK1;
							end else if (!pm_d_on && !pm_dc_need_chk && a_valid && pm_a_need_chk && !flush && !pm_inv_any) begin
								pm_src <= PM_SRC_A;
								pm_g   <= pm_a_g_raw;
								pm_st  <= PM_LK1;
							end
						end
						PM_LK1: begin
							if (!pm_inv_any && !flush)
								pm_st <= PM_LK2;
						end
						PM_LK2: begin
							if (pm_inv_any || flush)
								pm_st <= PM_LK1;
							else
								pm_st <= PM_DECIDE;
						end
						PM_DECIDE: begin
							if (pm_inv_any || flush) begin
								pm_st <= PM_LK1;
							end else if (!pm_pl_hit) begin
								pm_st <= PM_WALK_REQ;
							end else if (pm_src == PM_SRC_DISP ||
							             (pm_src == PM_SRC_D && d_take) ||
							             (pm_src == PM_SRC_A && a_take)) begin
								pm_st <= PM_IDLE;
							end
						end
						PM_WALK_REQ: begin
							if (pm_g_fire && pm_sel_w) begin
								pm_stale <= 1'b0;
								pm_st    <= PM_WALK_WAIT;
							end
						end
						PM_WALK_WAIT: begin
							if (pm_w_v_eff) begin
								if (pm_w_err_eff) begin
									pm_inv_pend <= 1'b0;
									pm_st       <= PM_WALK_ERR;
								end else if (pm_w_stale) begin
									pm_st <= PM_WALK_REQ;
								end else begin
									pm_inv_pend <= 1'b0;
									pm_st       <= PM_FILL_WAIT;
								end
							end
						end
						PM_FILL_WAIT: begin
							pm_st <= PM_LK1;
						end
						PM_WALK_ERR: begin
							if (pm_src == PM_SRC_DISP ||
							    (pm_src == PM_SRC_D && d_take) ||
							    (pm_src == PM_SRC_A && a_take))
								pm_st <= PM_IDLE;
						end
						default: pm_st <= PM_IDLE;
					endcase
				end
			end
		end

		always @(posedge clk) begin
			if (pm_st == PM_WALK_WAIT && pm_inv_busy && w_valid && !pm_w_hld_v)
				pm_w_hld_data <= w_rdata;
		end

		wire unused_pm = &{1'b0, pm_tend_co, pm_w_line_co, pm_pl_data_unused,
			gw_valid, gw_idx, gw_data, a_head, d_head, a_idx, a_idx_bo, a_rng, a_tw, a_chk,
			a_direct, a_isbad, g0_r, g1_r, tb_on_r, tend_r, lim_up, tgran, tend,
			lim_up_co, g_diff_bo, tgran_co, tend_co, aperture_base[11:0], disp_prot_chk_pa[11:0]};
	end else begin : g_std

	reg j_v, j_write_r, j_nc_r, j_atom_r;
	reg [HPW-1:0] j_head;
	reg [LB-1:0] j_data;
	reg [LA_W-1:0] j_line;
	reg [GW-1:0] j_idx, p_idx;
	reg j_rng, p_rng;
	reg p_v, p_walk, p_stale, p_err, p_write_r, p_nc_r, p_atom_r, inv_pend;
	reg [HPW-1:0] p_head;
	reg [LB-1:0] p_data;
	reg [LA_W-1:0] p_line;

	/* Stage 1a/1b/1c pipeline registers (matches 2-cycle PLB & CAM lookup latency) */
	reg s1_v, s1_src_p, s1_p_err, s1_rng, s1_write, s1_nc, s1_atom;
	reg [HPW-1:0] s1_head;
	reg [LB-1:0] s1_data;
	reg [LA_W-1:0] s1_line;
	reg [GW-1:0] s1_idx;

	reg s1b_v, s1b_src_p, s1b_p_err, s1b_rng, s1b_write, s1b_nc, s1b_atom;
	reg [HPW-1:0] s1b_head;
	reg [LB-1:0] s1b_data;
	reg [LA_W-1:0] s1b_line;
	reg [GW-1:0] s1b_idx;

	reg s1c_v, s1c_src_p, s1c_p_err, s1c_rng, s1c_write, s1c_nc, s1c_cap, s1c_atom;
	reg [HPW-1:0] s1c_head;
	reg [LB-1:0] s1c_data;
	reg [LA_W-1:0] s1c_line;
	reg [GW-1:0] s1c_idx;
	reg [7:0] s1c_b;
	reg s1c_hit, s1c_cam;

	/* 2-cycle invalidation, CAM write, fill, & w_valid skid tracking */
	reg inv_v_r, inv_v_r2, p_chk_inv_r, p_chk_inv_r2;
	reg gw_v_r, gw_v_r2, fill_raw_r;
	reg w_hld_v, w_hld_err;
	reg [LB-1:0] w_hld_data;

	/* ------------------------------------------- Stage 2 registers */

	reg j2_v;
	reg j2_src_p;
	reg j2_p_err;
	reg j2_write_r;
	reg j2_nc, j2_atom;
	reg [HPW-1:0] j2_head;
	reg [LB-1:0] j2_data;
	reg [LA_W-1:0] j2_line;
	reg [GW-1:0] j2_idx;
	reg j2_rng;
	reg [7:0] j2_b;
	reg j2_hit;
	reg j2_cam;

	wire [7:0] a_client = a_head[19:12];
	wire [7:0] j_client = j_head[19:12];
	wire [7:0] p_client = p_head[19:12];
	wire [7:0] s1_client = s1_head[19:12];
	wire [7:0] s1b_client = s1b_head[19:12];
	wire [7:0] s1c_client = s1c_head[19:12];
	wire [7:0] j2_client = j2_head[19:12];

	/* Stage 1 arbiter: P when ready, else J. */
	wire j1_has_p = p_v && !p_walk && !(s1_v && s1_src_p) && !(s1b_v && s1b_src_p) && !(s1c_v && s1c_src_p) && !(j2_v && j2_src_p);
	wire j_blocked = (p_v && p_client == j_client) || (s1_v && s1_src_p && s1_client == j_client) ||
		(s1b_v && s1b_src_p && s1b_client == j_client) || (s1c_v && s1c_src_p && s1c_client == j_client);
	wire j1_has_j = j_v && !j_blocked && !(s1_v && !s1_src_p) && !(s1b_v && !s1b_src_p) && !(s1c_v && !s1c_src_p) && !(j2_v && !j2_src_p);
	wire src_p = j1_has_p;
	wire j1_valid = P && (j1_has_p || j1_has_j);

	wire [HPW-1:0] j1_head = src_p ? p_head : j_head;
	wire [LA_W-1:0] j1_line = src_p ? p_line : j_line;
	wire j1_write = src_p ? p_write_r : j_write_r;
	wire j1_rng = src_p ? p_rng : j_rng;
	wire [GW-1:0] j1_idx = src_p ? p_idx : j_idx;

	/* Stage 1 lookup inputs (all pure FFs from s1_*) */
	wire [5:0] s_slot = s1_head[HW+1 +: 6];
	wire [GW-1:0] s_g = s1_line[LA_W-1:GS];
	wire s_write = s1_write;
	wire [TAGW-1:0] s_tag = s1_idx[GW-1:LINE_SHIFT];
	wire [LINE_SHIFT-1:0] s_byte = s1_idx[LINE_SHIFT-1:0];

	/* The PLB (the walk's line: p_tag, below). */
	wire pl_hit, p_inv;
	wire [7:0] s_b;
	wire [TAGW-1:0] p_tag;
	wire fill, fill_raw;
	wire s_cam;

	wire inv_busy = inv_valid || inv_v_r;
	wire w_v_eff = !inv_busy && (w_valid || w_hld_v);
	wire w_err_eff = w_hld_v ? w_hld_err : w_error;
	wire [LB-1:0] w_rdata_eff = w_hld_v ? w_hld_data : w_rdata;

	if (P) begin : g_prot
		atg_mc_plb #(
			.PLB(PLB), .PLB_W(PLB_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT), .GW(GW),
			.TAGW(TAGW)
		) plb (
			.clk(clk), .rst_n(rst_n), .flush(flush), .en(P), .g0(g0), .tag(s_tag),
			.byte_idx(s_byte), .hit(pl_hit), .data(), .byte_data(s_b),
			.fill(fill), .fill_data_en(fill_raw), .fill_tag(p_tag), .fill_data(w_rdata_eff),
			.inv_valid(inv_valid), .inv_g(inv_g), .inv_n(inv_n), .w_tag(p_tag), .w_inv(p_inv)
		);

		wire s_cam_lo;
		wire [63:0] sg_ext = {{(64-GW){1'b0}}, s_g};
		atg_mc_grant #(.NGRANT(NGRANT), .IDX_W(GIDX_W)) cam (
			.clk(clk), .rst_n(rst_n), .flush(flush),
			.w_valid(P && gw_valid), .w_idx(gw_idx), .w_data(gw_data),
			.slot(s_slot), .g(sg_ext[31:0]), .write(s_write), .hit(s_cam_lo)
		);
		if (GW > 32) begin : g_cam_hi
			assign s_cam = (s_g[GW-1:32] == {(GW-32){1'b0}}) && s_cam_lo;
		end else begin : g_cam_eq
			assign s_cam = s_cam_lo;
		end
	end else begin : g_no_prot
		assign pl_hit = 1'b0;
		assign s_b = 8'd0;
		assign p_inv = 1'b0;
		assign s_cam = 1'b0;
		wire unused_no_prot = &{1'b0, fill, s_tag, s_byte, w_rdata, inv_valid, inv_g, inv_n,
			gw_valid, gw_idx, gw_data, s_slot, s_g, s_write};
	end

	/* Stage 2 evaluation */
	wire j2_write = j2_write_r;
	wire [5:0] j2_slot = j2_head[HW+1 +: 6];
`ifdef MUT_PROT_RO
	wire s_own = j2_slot != 6'd0 && j2_b[5:0] == j2_slot;
`else
	wire s_own = j2_slot != 6'd0 && j2_b[5:0] == j2_slot && !(j2_write && j2_b[6]);
`endif
	wire s_pub = j2_b[7] && !j2_write;

	wire s_ok = j2_rng && (j2_cam || j2_hit && (s_own || s_pub));
	wire s_refuse = !j2_rng || j2_hit && !s_own && !s_pub && !j2_cam;
	wire s_miss = !s_ok && !s_refuse;

`ifdef MUT_PROT_RECHECK
	wire chg = 1'b0;
	wire chg_rev = 1'b0;
`else
	wire chg_rev = inv_valid || inv_v_r || inv_v_r2 || gw_valid || gw_v_r || gw_v_r2;
	wire chg = fill_raw || fill_raw_r || chg_rev;
`endif

	wire x_valid = P && !chg && j2_v;
	/* fill_raw only inserts new PLB grants and never revokes an already-checked hit/refuse in j2 */
	wire x_rev_ok = P && !chg_rev && j2_v;
	wire x_axi = x_rev_ok && !(j2_src_p && j2_p_err) && s_ok;
	wire x_bad = x_rev_ok && (j2_src_p && j2_p_err || s_refuse);
	wire x_walk = x_valid && j2_src_p && !j2_p_err && s_miss;
	wire j_to_p = x_valid && !j2_src_p && s_miss && !p_v;

	wire a_blocked = (j_v && j_client == a_client) || (s1_v && s1_client == a_client) ||
		(s1b_v && s1b_client == a_client) || (s1c_v && s1c_client == a_client) ||
		(p_v && p_client == a_client) || (j2_v && j2_client == a_client);
	wire a_axi = a_valid && a_direct && !a_isbad && !a_blocked;
	wire a_bad = a_valid && a_direct && a_isbad && !a_blocked;

	/* --------------------------------------------- the selection */

	wire [LA_W-1:0] w_line;
	wire w_line_co;

	assign p_tag = p_idx[GW-1:LINE_SHIFT];
	am_add #(.W(LA_W)) w_line_add (
		.a(tbase_r[ADDR_W-1:LINE_SHIFT]), .b({{(LA_W-TAGW){1'b0}}, p_tag}), .ci(1'b0),
		.s(w_line), .co(w_line_co)
	);

	/* The AXI request: D, the walk, J or P, A. */
	wire sel_d = d_on && d_inside;
	wire sel_w = !sel_d && x_walk;
	wire sel_x = !sel_d && !sel_w && x_axi;
	wire sel_a = !sel_d && !sel_w && !sel_x && a_axi;
	assign g_valid = !err_busy && (sel_d || sel_w || sel_x || sel_a);
	wire g_fire = g_valid && g_ready;

	wire [LB-1:0] g_head = sel_d ? d_head : sel_x ? {{(LB-HPW){1'b0}}, j2_head} : a_head;
	assign g_write = !sel_w && g_head[1];
	assign g_line = sel_w ? w_line : sel_d ? d_line : sel_x ? j2_line : a_line;
`ifdef SYNTH_KINTEX_ULTRASCALE
	/* Read-only D requests never use byte enables, letting D-side BE fold away. */
	wire sel_d_wr = sel_d && d_head[1];
	wire [LINE_BYTES-1:0] g_be_non_d = sel_x ? j2_head[20+RW+LAW +: LINE_BYTES] : a_head[20+RW+LAW +: LINE_BYTES];
	assign g_be = sel_d_wr ? d_head[20+RW+LAW +: LINE_BYTES] : g_be_non_d;
`else
	assign g_be = g_head[20+RW+LAW +: LINE_BYTES];
`endif
	assign g_wdata = sel_d ? d_data : sel_x ? j2_data : a_data;
	assign g_user = sel_w ? {{RW{1'b0}}, 8'hFF, 8'h00} : {g_head[20 +: RW], g_head[19:4]};
	assign g_nc = sel_w ? 1'b1 : (sel_d ? (d_head[EXTHW] || d_head[HW]) : (sel_x ? j2_nc : (a_head[EXTHW] || a_head[HW])));
	assign g_atom = !sel_w && !sel_d && (sel_x ? j2_atom : a_atom);

	/* The refusal: D, J or P, A; only when no AXI grant is made. */
	wire bd_d = d_on && !d_inside;
	wire bd_x = !bd_d && x_bad;
	wire bd_a = !bd_d && !bd_x && a_bad;
	assign bad = !err_busy && !g_fire && (bd_d || bd_x || bd_a);
	wire [LB-1:0] b_head = bd_d ? d_head : bd_x ? {{(LB-HPW){1'b0}}, j2_head} : a_head;
	assign bad_head = b_head[HPW-1:0];
	assign bad_line = bd_d ? d_line : bd_x ? j2_line : a_line;
	assign bad_prot = bd_x && !(j2_src_p && j2_p_err) || bd_a && a_inside;
	assign bad_mem = bd_x && j2_src_p && j2_p_err;
	assign bad_nofault = 1'b0;
	assign disp_prot_chk_ready = disp_prot_chk_valid;
	assign disp_prot_chk_hit   = 1'b0;

	wire fired_x = g_fire && sel_x || bad && bd_x;
	wire fired_a = g_fire && sel_a || bad && bd_a;
	assign d_take = g_fire && sel_d || bad && bd_d;
	assign done = g_fire && !sel_w || bad;
	assign done_chk = fired_x || fired_a && a_chk;

	wire j2_done = fired_x || (g_fire && sel_w) || j_to_p;
	wire s1c_advance = s1c_v && !chg && (!j2_v || j2_done);
	wire s1a_advance = s1_v && !chg && !s1b_v && !s1c_v;
	wire j1_advance = j1_valid && !chg && (!s1_v || s1a_advance);

	wire j_leave = fired_x && !j2_src_p || j_to_p;
	wire a_to_j = P && a_valid && !a_direct && !j_v;
	assign a_take = fired_a || a_to_j;

	/* ------------------------------------------- invalidation */

	assign fill_raw = P && w_v_eff && !w_err_eff && !p_stale;
	wire w_stale = p_stale || (inv_v_r2 && p_inv);
	assign fill = fill_raw && !(inv_v_r2 && p_inv);
	assign inv_pending = inv_pend;

	/* ------------------------------------------- Pipeline control */

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			s1_v <= 1'b0;
			s1b_v <= 1'b0;
			s1c_v <= 1'b0;
			s1c_cap <= 1'b0;
			j2_v <= 1'b0;
			inv_v_r <= 1'b0;
			inv_v_r2 <= 1'b0;
			p_chk_inv_r <= 1'b0;
			p_chk_inv_r2 <= 1'b0;
			gw_v_r <= 1'b0;
			gw_v_r2 <= 1'b0;
			fill_raw_r <= 1'b0;
			w_hld_v <= 1'b0;
			w_hld_err <= 1'b0;
		end else if (flush || !P) begin
			s1_v <= 1'b0;
			s1b_v <= 1'b0;
			s1c_v <= 1'b0;
			s1c_cap <= 1'b0;
			j2_v <= 1'b0;
			inv_v_r <= 1'b0;
			inv_v_r2 <= 1'b0;
			p_chk_inv_r <= 1'b0;
			p_chk_inv_r2 <= 1'b0;
			gw_v_r <= 1'b0;
			gw_v_r2 <= 1'b0;
			fill_raw_r <= 1'b0;
			w_hld_v <= 1'b0;
		end else begin
			inv_v_r <= inv_valid;
			inv_v_r2 <= inv_v_r;
			p_chk_inv_r <= p_walk && inv_valid;
			p_chk_inv_r2 <= p_chk_inv_r;
			gw_v_r <= gw_valid;
			gw_v_r2 <= gw_v_r;
			fill_raw_r <= fill_raw;
			if (inv_busy && w_valid && !w_hld_v) begin
				w_hld_v <= 1'b1;
				w_hld_err <= w_error;
			end else if (!inv_busy && w_hld_v) begin
				w_hld_v <= 1'b0;
			end

			if (chg) begin
				s1_v <= 1'b0;
				s1b_v <= 1'b0;
				s1c_v <= 1'b0;
				s1c_cap <= 1'b0;
			end else begin
				if (j1_advance)
					s1_v <= 1'b1;
				else if (s1a_advance)
					s1_v <= 1'b0;

				if (s1a_advance)
					s1b_v <= 1'b1;
				else if (s1b_v)
					s1b_v <= 1'b0;

				if (s1b_v) begin
					s1c_v <= 1'b1;
					s1c_cap <= 1'b0;
				end else if (s1c_advance) begin
					s1c_v <= 1'b0;
					s1c_cap <= 1'b0;
				end else if (s1c_v && !s1c_cap) begin
					s1c_cap <= 1'b1;
				end
			end

			if (j2_v && (chg_rev || ((fill_raw || fill_raw_r) && !(s_ok || s_refuse)))) begin
				j2_v <= 1'b0;
			end else if (s1c_advance) begin
				j2_v <= 1'b1;
			end else if (j2_done) begin
				j2_v <= 1'b0;
			end
		end
	end

	/* Stage 1a/1b/1c/2 payload: data, qualified by valid bits (no reset) */
	always @(posedge clk) begin
		if (!flush && j1_advance) begin
			s1_src_p <= src_p;
			s1_p_err <= src_p && p_err;
			s1_head  <= j1_head;
			s1_data  <= src_p ? p_data : j_data;
			s1_line  <= j1_line;
			s1_idx   <= j1_idx;
			s1_rng   <= j1_rng;
			s1_write <= j1_write;
			s1_nc    <= src_p ? p_nc_r : j_nc_r;
			s1_atom  <= src_p ? p_atom_r : j_atom_r;
		end
		if (!flush && s1a_advance) begin
			s1b_src_p <= s1_src_p;
			s1b_p_err <= s1_p_err;
			s1b_head  <= s1_head;
			s1b_data  <= s1_data;
			s1b_line  <= s1_line;
			s1b_idx   <= s1_idx;
			s1b_rng   <= s1_rng;
			s1b_write <= s1_write;
			s1b_nc    <= s1_nc;
			s1b_atom  <= s1_atom;
		end
		if (!flush && s1b_v && !chg) begin
			s1c_src_p <= s1b_src_p;
			s1c_p_err <= s1b_p_err;
			s1c_head  <= s1b_head;
			s1c_data  <= s1b_data;
			s1c_line  <= s1b_line;
			s1c_idx   <= s1b_idx;
			s1c_rng   <= s1b_rng;
			s1c_write <= s1b_write;
			s1c_nc    <= s1b_nc;
			s1c_atom  <= s1b_atom;
		end
		if (!flush && s1c_v && !s1c_cap && !s1c_advance && !chg) begin
			s1c_b   <= s_b;
			s1c_hit <= pl_hit;
			s1c_cam <= s_cam;
		end
		if (!flush && s1c_advance) begin
			j2_src_p   <= s1c_src_p;
			j2_p_err   <= s1c_p_err;
			j2_write_r <= s1c_write;
			j2_nc      <= s1c_nc;
			j2_atom    <= s1c_atom;
			j2_head    <= s1c_head;
			j2_data    <= s1c_data;
			j2_line    <= s1c_line;
			j2_idx     <= s1c_idx;
			j2_rng     <= s1c_rng;
			j2_b       <= s1c_cap ? s1c_b : s_b;
			j2_hit     <= s1c_cap ? s1c_hit : pl_hit;
			j2_cam     <= s1c_cap ? s1c_cam : s_cam;
		end
	end

	always @(posedge clk) begin
		if (inv_busy && w_valid && !w_hld_v)
			w_hld_data <= w_rdata;
	end

	/* ------------------------------------------- J and P registers */

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			j_v <= 1'b0;
			p_v <= 1'b0;
			p_walk <= 1'b0;
			p_stale <= 1'b0;
			p_err <= 1'b0;
			inv_pend <= 1'b0;
		end else if (flush || !P) begin
			j_v <= 1'b0;
			p_v <= 1'b0;
			p_walk <= 1'b0;
			p_stale <= 1'b0;
			p_err <= 1'b0;
			inv_pend <= 1'b0;
		end else begin
			if (j_leave)
				j_v <= 1'b0;
			if (a_to_j)
				j_v <= 1'b1;
			if (fired_x && j2_src_p) begin
				p_v <= 1'b0;
				inv_pend <= 1'b0;
			end
			if (j_to_p) begin
				p_v <= 1'b1;
				p_err <= 1'b0;
			end
			if (g_fire && sel_w) begin
				p_walk <= 1'b1;
				p_stale <= 1'b0;
			end
			if (p_walk && inv_valid) begin
				inv_pend <= 1'b1;
			end else if (p_chk_inv_r2) begin
				if (p_inv)
					p_stale <= 1'b1;
				else if (!p_stale && !p_chk_inv_r && !(fired_x && j2_src_p) && !(w_v_eff && !w_stale))
					inv_pend <= 1'b0;
			end
			if (w_v_eff) begin
				p_walk <= 1'b0;
				p_err <= w_err_eff;
				if (!w_stale)
					inv_pend <= 1'b0;
			end
		end
	end

	always @(posedge clk) begin
		if (a_to_j) begin
			j_head <= a_head[HPW-1:0];
			j_data <= a_data;
			j_line <= a_line;
			j_idx <= a_idx;
			j_rng <= a_rng;
			j_write_r <= a_head[1] || rmw_of(a_head[19:12]);
			j_nc_r <= a_head[EXTHW] || a_head[HW];
			j_atom_r <= a_atom;
		end
		if (j_to_p) begin
			p_head <= j2_head;
			p_data <= j2_data;
			p_line <= j2_line;
			p_idx <= j2_idx;
			p_rng <= j2_rng;
			p_write_r <= j2_write_r;
			p_nc_r <= j2_nc;
			p_atom_r <= j2_atom;
		end
	end

	wire unused_ok = &{1'b0, a_head, d_head, g_head, b_head, j_head, s1_head, s1b_head, s1c_head,
		lim_up, tgran, p_idx, tend, a_idx_bo, w_line_co, lim_up_co, g_diff_bo, tgran_co, tend_co,
		j2_head, j2_idx, aperture_base[11:0], inv_v_r, inv_v_r2, gw_v_r, gw_v_r2, fill_raw_r,
		dc_prot_allow, disp_prot_chk_pa, LOCAL_BASE, LOCAL_BYTES};
	end
	endgenerate
endmodule

`default_nettype wire
`endif
