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
	output wire g_is_dc,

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

		wire [ADDR_W:0] pm_tend_next;
		wire pm_tend_co;
		am_add #(.W(ADDR_W+1)) u_pm_tend (
			.a({1'b0, tbase_s1}), .b(PM_TBYTES), .ci(1'b0), .s(pm_tend_next), .co(pm_tend_co)
		);
		reg [ADDR_W:0] pm_tend_r;
		reg            pm_tb_on_r;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				pm_tend_r  <= {(ADDR_W+1){1'b0}};
				pm_tb_on_r <= 1'b0;
			end else begin
				pm_tend_r  <= pm_tend_next;
				pm_tb_on_r <= (LOCAL_BYTES != {ADDR_W{1'b0}}) && (tbase_s1 != {ADDR_W{1'b0}});
			end
		end
		wire pm_tb_on = pm_tb_on_r;
		wire [ADDR_W:0] pm_tend = pm_tend_r;

		wire pm_d_on = d_on;
		wire pm_d_inside = d_inside;
		wire [ADDR_W:0] pm_d_addr = {1'b0, d_line, {LINE_SHIFT{1'b0}}};
		/* verilator lint_off UNSIGNED */
		wire pm_d_in_local = (LOCAL_BYTES != {ADDR_W{1'b0}}) &&
			(pm_d_addr >= {1'b0, LOCAL_BASE}) && (pm_d_addr < PM_LOCAL_END);
		/* verilator lint_on UNSIGNED */
		wire pm_d_need_chk = pm_tb_on && !dc_prot_allow && pm_d_inside && pm_d_in_local;
		wire pm_d_dir_ok   = pm_d_inside && !pm_d_need_chk;
		wire pm_d_dir_bad  = !pm_d_inside;

		wire pm_a_inside   = a_inside;
		wire pm_a_nc       = a_head[EXTHW] || a_head[HW];
		wire pm_a_prot     = a_head[EXTHW+1];
		wire pm_a_tbl      = a_head[HW];
		wire pm_a_wr_rmw   = a_head[1] || rmw_of(a_head[19:12]);
		wire [ADDR_W:0] pm_a_addr = {1'b0, a_line, {LINE_SHIFT{1'b0}}};
		/* verilator lint_off UNSIGNED */
		wire pm_a_in_local = (LOCAL_BYTES != {ADDR_W{1'b0}}) &&
			(pm_a_addr >= {1'b0, LOCAL_BASE}) && (pm_a_addr < PM_LOCAL_END);
		/* verilator lint_on UNSIGNED */
		wire pm_a_in_tbl   = pm_tb_on &&
			(pm_a_addr >= {1'b0, tbase_r}) && (pm_a_addr < pm_tend);
		wire pm_a_tw_bad   = pm_a_in_tbl && a_head[1] && !pm_a_tbl;
		wire pm_a_host_bad = pm_tb_on && pm_a_inside && !pm_a_in_local && pm_a_prot && pm_a_wr_rmw;
		wire pm_a_dir_bad  = !pm_a_inside || pm_a_tw_bad || pm_a_host_bad;
		wire pm_a_dir_bprot = pm_a_inside && (pm_a_tw_bad || pm_a_host_bad);
		wire pm_a_need_chk = pm_tb_on && !pm_a_dir_bad && pm_a_in_local && !(pm_a_tbl && pm_a_in_tbl);
		wire pm_a_dir_ok   = !pm_a_dir_bad && !pm_a_need_chk;

		wire [ADDR_W:0] pm_dc_addr = {1'b0, disp_prot_chk_pa};
		/* verilator lint_off UNSIGNED */
		wire pm_dc_in_local = (LOCAL_BYTES != {ADDR_W{1'b0}}) &&
			(pm_dc_addr >= {1'b0, LOCAL_BASE}) && (pm_dc_addr < PM_LOCAL_END);
		/* verilator lint_on UNSIGNED */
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
		assign g_is_dc = pm_sel_d || (pm_sel_w && pm_keep_d);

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

	reg j_v, j_write_r, j_nc_r;
reg [HPW-1:0] j_head;
reg [LB-1:0] j_data;
reg [LA_W-1:0] j_line;
reg [GW-1:0] j_idx, p_idx;
reg j_rng, p_rng;
	reg p_v, p_walk, p_stale, p_err, p_write_r, p_nc_r, inv_pend;
reg [HPW-1:0] p_head;
reg [LB-1:0] p_data;
reg [LA_W-1:0] p_line;

	/* Stage 1a/1b/1c pipeline registers (matches 2-cycle PLB & CAM lookup latency) */
	reg s1_v, s1_src_p, s1_p_err, s1_rng, s1_write, s1_nc;
reg [HPW-1:0] s1_head;
reg [LB-1:0] s1_data;
reg [LA_W-1:0] s1_line;
reg [GW-1:0] s1_idx;

	reg s1b_v, s1b_src_p, s1b_p_err, s1b_rng, s1b_write, s1b_nc;
reg [HPW-1:0] s1b_head;
reg [LB-1:0] s1b_data;
reg [LA_W-1:0] s1b_line;
reg [GW-1:0] s1b_idx;

	reg s1c_v, s1c_src_p, s1c_p_err, s1c_rng, s1c_write, s1c_nc, s1c_cap;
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
	reg j2_nc;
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
assign g_be = g_head[20+RW+LAW +: LINE_BYTES];
assign g_wdata = sel_d ? d_data : sel_x ? j2_data : a_data;
assign g_user = sel_w ? {{RW{1'b0}}, 8'hFF, 8'h00} : {g_head[20 +: RW], g_head[19:4]};
	assign g_nc = sel_w ? 1'b1 : (sel_d ? (d_head[EXTHW] || d_head[HW]) : (sel_x ? j2_nc : (a_head[EXTHW] || a_head[HW])));
	assign g_is_dc = sel_d;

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
		end
		if (j_to_p) begin
			p_head <= j2_head;
			p_data <= j2_data;
			p_line <= j2_line;
			p_idx <= j2_idx;
			p_rng <= j2_rng;
			p_write_r <= j2_write_r;
			p_nc_r <= j2_nc;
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
