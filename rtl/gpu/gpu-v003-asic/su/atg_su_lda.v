/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_lda: The primitive table: the three vertices' varyings of each
 * fragment warp's primitives, written by RX before the warp starts and
 * read by lda (short results).
 *
 * Writes (pw_*): varying word pw_addr[5:0] of vertex pw_addr[7:6] of
 * primitive pw_addr[10:8] of warp pw_warp; pw_addr 0xFFF instead writes
 * the warp's primitive map (bits 3q+2..3q: the primitive of quad q; RX
 * writes it for every warp, 0 in v1 where a warp holds one triangle).
 * lda rd, imm: every lane reads PT word imm[8:2] (4 + w: varying word w)
 * of vertex imm[1:0] of its quad's primitive (0 for PT words 0-3, beyond
 * 4 + VARY_WORDS or for vertex 3); the result is on s_* SHORT_LAT cycles
 * after the group was taken, for the EXEC lanes.  The table has
 * NC = min(NPHYS/4, 2) copies in block RAM (design §3.5), read
 * synchronously: copy c reads quad p * NC + c in read cycle p, so a lane
 * group takes NR = NPHYS/4/NC cycles and x_ready is 0 in its later ones.
 * scrub (session protection, the unit idle) writes 0 to every word of
 * every copy through the table's write port, one word per cycle, while
 * scrub_busy.
 * See spec/gpu/su/atg_su_lda.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_lda #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
	parameter PRIMS = 8,	/* Primitives per warp slot */
	parameter VARY_WORDS = 32,	/* Varying words per vertex, at most 64 (KC705 64) */
	parameter SHORT_LAT = 6	/* Cycles from the group's take to the short result (one fixed pipeline for classes a and f, design §3.1.1); at least 1 + NR */
) (
	input wire clk,
	input wire rst_n,
	/* Issued instruction, one lane group per cycle (from atg_su_opd, shared by all units) */
	input wire x_valid,
	input wire [WARP_W-1:0] x_warp,
	input wire [GRP_W-1:0] x_grp,
	input wire x_last,
	input wire [SBE_W:0] x_sbe,
	input wire [15:0] x_pc,
	input wire [UOP_W-1:0] x_uop,
	input wire [NPHYS*32-1:0] x_a,
	input wire [NPHYS*32-1:0] x_b,
	input wire [NPHYS*32-1:0] x_c,
	input wire [2*NPHYS-1:0] x_mask,
	input wire [31:0] x_info,
	output wire x_ready,
	/* Short result to atg_su_wb (exactly SHORT_LAT cycles after x_valid) */
	output wire s_valid,
	output wire [7:0] s_valid_rep,
	output wire [WARP_W-1:0] s_warp,
	output wire [GRP_W-1:0] s_grp,
	output wire [6:0] s_rd,
	output wire [NPHYS*32-1:0] s_data,
	output wire [NPHYS-1:0] s_lanes,
	/* Primitive table writes (from atg_rx through the atg_su ports fl_pw_*) */
	input wire pw_we,
	input wire [WARP_W-1:0] pw_warp,
	input wire [11:0] pw_addr,
	input wire [31:0] pw_data,
	/* Session protection: clear the table */
	input wire scrub,
	output wire scrub_busy
);
`include "atg_su_uop.vh"

	localparam DW = NPHYS * 32;
	localparam NQ = NPHYS < 8 ? 1 : NPHYS / 4;	/* quads per lane group */
	localparam NC = NQ < 2 ? NQ : 2;	/* table copies (read ports) */
	localparam NR = NQ / NC;	/* read cycles per group */
	localparam PW = NR > 1 ? $clog2(NR) : 1;
	localparam PRE_R = (SHORT_LAT > 6) ? 1 : 0;	/* 1-cycle pre-address pipeline stage when SHORT_LAT > 6 */
	localparam LD = SHORT_LAT - NR - 2 - PRE_R;	/* data stages after raddr_r (1) + BRAM rq (1) + rq_pipe (1) */
	localparam DEPTH = NWARPS * PRIMS * 3 * VARY_WORDS;
	localparam AW = $clog2(DEPTH);
	localparam EW = 1 + WARP_W + GRP_W + 7 + NPHYS;
	localparam PL = $clog2(PRIMS);	/* PRIMS, VARY_WORDS, NQ and NC are powers of two */
	localparam VL = $clog2(VARY_WORDS);
	localparam RY_W = (AW > VL) ? (AW - VL) : 1;

	/*
	 * A table word's address ((warp PRIMS + prim) 3 + vertex) VARY_WORDS +
	 * word, modulo 2^AW, for prim < PRIMS and word < VARY_WORDS: the 3 x by
	 * two adders, the rest disjoint bits.
	 */
	function [AW-1:0] tab_x;	/* warp PRIMS + prim */
		input [WARP_W-1:0] w;
		input [2:0] pr;
		/* verilator lint_off WIDTHTRUNC */
		tab_x = ({{(32-WARP_W){1'b0}}, w} << PL) | {29'd0, pr};
		/* verilator lint_on WIDTHTRUNC */
	endfunction

	/* The primitive maps. */
	wire rst_p = !rst_n;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_lda0, en_post_lda1, en_post_lda2;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			en_post_lda0 <= 16'd0;
			en_post_lda1 <= 16'd0;
			en_post_lda2 <= 16'd0;
		end else begin
			en_post_lda0 <= 16'hFFFF;
			en_post_lda1 <= 16'hFFFF;
			en_post_lda2 <= 16'hFFFF;
		end
	end
	(* dont_touch = "true" *)
	wire scrub_i = scrub;
	wire [NWARPS*24-1:0] pmap;
	wire map_we = pw_we && pw_addr == 12'hFFF;
	wire pos_we = pw_we && (pw_addr[11:4] == 8'hF0) && (pw_addr[3:2] < 2'd3);
	wire layer_we = pw_we && (pw_addr == 12'hF44);
	wire vp_we    = pw_we && (pw_addr == 12'hF45);
	localparam SIDE_AW = WARP_W + 4;
	localparam SIDE_DEPTH = NWARPS * 16;
	wire side_we_in = pos_we || layer_we || vp_we;
	wire [SIDE_AW-1:0] side_wa_in = {pw_warp, layer_we ? 4'd12 : (vp_we ? 4'd13 : pw_addr[3:0])};
	reg side_we_r;
	reg [SIDE_AW-1:0] side_wa_r;
	wire [SIDE_DEPTH-1:0] side_v;
	integer pi_c2;
	genvar gsw, gss;
	generate
		for (gsw = 0; gsw < NWARPS; gsw = gsw + 1) begin : g_side_vw
			wire sc_clr_w = scrub_i && en_post_lda2[gsw % 16];
			wire w_match  = side_we_r && (side_wa_r[SIDE_AW-1:4] == gsw[WARP_W-1:0]);
			for (gss = 0; gss < 16; gss = gss + 1) begin : g_side_vs
				reg sv_bit;
				always @(posedge clk or posedge rst_p) begin
					if (rst_p)
						sv_bit <= 1'b0;
					else if (sc_clr_w)
						sv_bit <= 1'b0;
					else if (w_match && (side_wa_r[3:0] == gss[3:0]))
						sv_bit <= 1'b1;
				end
				assign side_v[gsw*16 + gss] = sv_bit;
			end
		end
	endgenerate
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			side_we_r <= 1'b0;
			side_wa_r <= {SIDE_AW{1'b0}};
		end else if (scrub_i) begin
			side_we_r <= 1'b0;
		end else begin
			side_we_r <= side_we_in;
			side_wa_r <= side_wa_in;
		end
	end
	genvar gpm;
	generate
		for (gpm = 0; gpm < NWARPS; gpm = gpm + 1) begin : g_pmap_w
			wire pm_we_b0 = map_we && (pw_warp == gpm[WARP_W-1:0]) && en_post_lda0[(gpm*3 + 0) & 15];
			wire pm_we_b1 = map_we && (pw_warp == gpm[WARP_W-1:0]) && en_post_lda0[(gpm*3 + 1) & 15];
			wire pm_we_b2 = map_we && (pw_warp == gpm[WARP_W-1:0]) && en_post_lda0[(gpm*3 + 2) & 15];
			reg [23:0] pmap_w_r;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					pmap_w_r <= 24'd0;
				end else begin
					if (pm_we_b0) pmap_w_r[7:0]   <= pw_data[7:0];
					if (pm_we_b1) pmap_w_r[15:8]  <= pw_data[15:8];
					if (pm_we_b2) pmap_w_r[23:16] <= pw_data[23:16];
				end
			end
			assign pmap[gpm*24 +: 24] = pmap_w_r;
		end
	endgenerate

	/* Table writes. */
	wire [31:0] wprim = {29'd0, pw_addr[10:8]};
	wire [31:0] wvtx = {30'd0, pw_addr[7:6]};
	wire [31:0] wword = {26'd0, pw_addr[5:0]};
	wire tab_we = pw_we && !pw_addr[11] && wvtx < 3 && wword < VARY_WORDS && wprim < PRIMS;
	wire [AW-1:0] wx = tab_x(pw_warp, wprim[2:0]);
	wire [AW-1:0] wy;
	wire wy_co_unused;
	am_add #(.W(AW)) u_wy (
		.a({wx[AW-2:0], wvtx[0] | wvtx[1]}),
		.b(wx),
		.ci(wvtx[1]),
		.s(wy),
		.co(wy_co_unused)
	);
	/* verilator lint_off WIDTHTRUNC */
	wire [AW-1:0] waddr_a = (wy << VL) | wword[AW-1:0];
	/* verilator lint_on WIDTHTRUNC */
	wire [31:0] waddr = {{(32-AW){1'b0}}, waddr_a};

	/* The write port: the RX's writes or the scrub's zeros (registered for 0-LUT BRAM ADDR, Rule 4). */
	wire sc_on;
	wire [AW-1:0] sc_a;

	wire scrub_sc, scrub_we, wd_zero_lo, wd_zero_hi;
	assign scrub_sc   = scrub_i;
	assign scrub_we   = scrub_i;
	assign wd_zero_lo = scrub_i || sc_on;
	assign wd_zero_hi = scrub_i || sc_on;
	atg_su_scrub #(.DEPTH(DEPTH), .AW(AW)) sc (
		.clk(clk), .rst_n(rst_n), .start(scrub_sc), .on(sc_on), .a(sc_a)
	);

	wire [AW-1:0] sc_a_next;
	wire sc_a_co_unused;
	am_add #(.W(AW)) u_sc_a_next (.a(sc_a), .b({AW{1'b0}}), .ci(1'b1), .s(sc_a_next), .co(sc_a_co_unused));

	assign scrub_busy = sc_on;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] t_we_c0, t_we_c1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [AW-1:0] t_wa_r0, t_wa_r1;
	reg sc_last_r;
	(* shreg_extract = "no", max_fanout = 12 *) reg [15:0] t_wd_lo_r, t_wd_hi_r;
	wire [31:0] t_wd_r = {t_wd_hi_r, t_wd_lo_r};
	wire wd_zero_b0 = (scrub_i || (sc_on && en_post_lda1[4])) && en_post_lda1[0];
	wire wd_zero_b1 = (scrub_i || (sc_on && en_post_lda1[4])) && en_post_lda1[1];
	wire wd_zero_b2 = (scrub_i || (sc_on && en_post_lda1[4])) && en_post_lda1[2];
	wire wd_zero_b3 = (scrub_i || (sc_on && en_post_lda1[4])) && en_post_lda1[3];
	wire sc_on_st = sc_on && en_post_lda1[5];
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			t_we_c0 <= 4'd0;
			t_we_c1 <= 4'd0;
			t_wa_r0 <= {AW{1'b0}};
			t_wa_r1 <= {AW{1'b0}};
			sc_last_r <= (DEPTH <= 1);
			t_wd_lo_r <= 16'd0;
			t_wd_hi_r <= 16'd0;
		end else begin
			if (scrub_we) begin
				t_we_c0 <= 4'hF;
				t_we_c1 <= 4'hF;
				t_wa_r0 <= {AW{1'b0}};
				t_wa_r1 <= {AW{1'b0}};
				sc_last_r <= (DEPTH <= 1);
			end else if (sc_on_st) begin
				t_wa_r0 <= sc_a_next;
				t_wa_r1 <= sc_a_next;
				if (sc_last_r) begin
					t_we_c0 <= 4'd0;
					t_we_c1 <= 4'd0;
				end else begin
					t_we_c0 <= 4'hF;
					t_we_c1 <= 4'hF;
					sc_last_r <= ({{(32-AW){1'b0}}, sc_a} == DEPTH - 2);
				end
			end else begin
				t_we_c0 <= {4{tab_we}};
				t_we_c1 <= {4{tab_we}};
				t_wa_r0 <= waddr[AW-1:0];
				t_wa_r1 <= waddr[AW-1:0];
			end
			t_wd_lo_r[7:0]  <= wd_zero_b0 ? 8'd0 : pw_data[7:0];
			t_wd_lo_r[15:8] <= wd_zero_b1 ? 8'd0 : pw_data[15:8];
			t_wd_hi_r[7:0]  <= wd_zero_b2 ? 8'd0 : pw_data[23:16];
			t_wd_hi_r[15:8] <= wd_zero_b3 ? 8'd0 : pw_data[31:24];
		end
	end

	/* The read cycle of the group being read: 0 takes a group from x_*. */
	(* max_fanout = 12 *) reg [PW-1:0] ph;
	wire [PW-1:0] ph_next;
	wire ph_co_unused;
	am_add #(.W(PW)) u_ph (.a(ph), .b({PW{1'b0}}), .ci(1'b1), .s(ph_next), .co(ph_co_unused));
	(* max_fanout = 12 *) wire x_ready_w = ph == {PW{1'b0}};
	assign x_ready = x_ready_w;
	wire mine = x_valid && x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_LDA && x_uop[ATG_UOP_WRD];
	(* max_fanout = 12 *) wire take = mine && x_ready_w;

	/* The group's warp, quads' primitives and immediate: from x_* in read cycle 0, then latched. */
	(* max_fanout = 12 *) reg [WARP_W-1:0] l_warp;
	(* max_fanout = 12 *) reg [GRP_W-1:0] l_grp;
	(* max_fanout = 12 *) reg [23:0] l_map;
	(* max_fanout = 12 *) reg [8:0] l_imm;
	reg [2:0] l_imm_hi;
	reg l_dyn;
	reg [NQ*5-1:0] l_xa;
	wire [WARP_W-1:0] x_warp_map, x_warp_ctl;
	assign x_warp_map = x_warp;
	assign x_warp_ctl = x_warp;
	(* max_fanout = 12 *) wire [WARP_W-1:0] c_warp = x_ready_w ? x_warp_ctl : l_warp;
	(* max_fanout = 12 *) wire [GRP_W-1:0] c_grp = x_ready_w ? x_grp : l_grp;
	wire [23:0] c_map;
	genvar gmn;
	generate
		for (gmn = 0; gmn < 6; gmn = gmn + 1) begin : g_cmap_n
			wire [WARP_W-1:0] x_warp_mn = x_warp_map & {WARP_W{en_post_lda2[gmn]}};
			wire xr_mn = x_ready_w && en_post_lda2[6 + gmn];
			reg [3:0] x_map_n;
			integer min_i;
			always @(*) begin
				x_map_n = pmap[gmn*4 +: 4];
				for (min_i = 1; min_i < NWARPS; min_i = min_i + 1)
					if (x_warp_mn == min_i[WARP_W-1:0])
						x_map_n = pmap[min_i*24 + gmn*4 +: 4];
			end
			assign c_map[gmn*4 +: 4] = xr_mn ? x_map_n : l_map[gmn*4 +: 4];
		end
	endgenerate
	(* max_fanout = 12 *) wire [8:0] c_imm = x_ready_w ? x_uop[ATG_UOP_IMM +: 9] : l_imm;
	wire [2:0] c_imm_hi = x_ready_w ? x_uop[ATG_UOP_IMM + 9 +: 3] : l_imm_hi;
	wire c_dyn = x_ready_w ? x_uop[ATG_UOP_SUB] : l_dyn;
	wire [NQ*5-1:0] c_xa;
	genvar gxq;
	generate
		for (gxq = 0; gxq < NQ; gxq = gxq + 1) begin : g_cxa
			assign c_xa[gxq*5 +: 5] = x_ready_w ? x_a[(gxq * 4) * 32 +: 5] : l_xa[gxq*5 +: 5];
		end
	endgenerate
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			ph <= {PW{1'b0}};
			l_warp <= {WARP_W{1'b0}};
			l_grp <= {GRP_W{1'b0}};
			l_imm <= 9'd0;
			l_imm_hi <= 3'd0;
			l_dyn <= 1'b0;
			l_xa <= {(NQ*5){1'b0}};
			l_map <= 24'd0;
		end else begin
			if (take) begin
				l_warp <= x_warp_ctl;
				l_grp <= x_grp;
				l_imm <= x_uop[ATG_UOP_IMM +: 9];
				l_imm_hi <= x_uop[ATG_UOP_IMM + 9 +: 3];
				l_dyn <= x_uop[ATG_UOP_SUB];
				for (pi_c2 = 0; pi_c2 < NQ; pi_c2 = pi_c2 + 1)
					l_xa[pi_c2*5 +: 5] <= x_a[(pi_c2 * 4) * 32 +: 5];
			end
			if (take && en_post_lda2[12]) l_map[7:0]   <= c_map[7:0];
			if (take && en_post_lda2[13]) l_map[15:8]  <= c_map[15:8];
			if (take && en_post_lda2[14]) l_map[23:16] <= c_map[23:16];
			if (NR > 1 && (take || !x_ready_w))
				ph <= ph_next;
		end
	end

	(* max_fanout = 12 *) wire [31:0] rword = {25'd0, c_imm[8:2]};
	wire is_pos_w   = (c_imm[8:4] == 5'd0);
	wire is_layer_w = (c_imm[8:2] == 7'd68);
	wire is_vp_w    = (c_imm[8:2] == 7'd69);
	wire is_hdr_w   = is_layer_w || is_vp_w;
	wire rword_ok   = is_pos_w || is_hdr_w || (rword < 4 + VARY_WORDS);
	wire [6:0] rvary_sub;
	wire rv_bo_unused;
	am_sub #(.W(7)) u_rvary (.a(rword[6:0]), .b(7'd4), .bi(1'b0), .d(rvary_sub), .bo(rv_bo_unused));
	(* max_fanout = 12 *) wire [6:0] rvary = (rword[6:0] >= 7'd4) ? rvary_sub : 7'd0;
	/* the quad copy 0 reads: group NQ + ph NC (disjoint bits) */
	wire [31:0] qbase = ({{(32-GRP_W){1'b0}}, c_grp} * NQ) | ({{(32-PW){1'b0}}, ph} * NC);

	/* The copies: registered read address raddr_r + am_ram_block + dedicated output pipe (MemRd == 0). */
	wire [NC*32-1:0] rq_mem, rq_pos_mem;
	reg [NC-1:0] rq_is_pos, rq_pos_v;
	(* dont_touch = "true" *) reg [NC*32-1:0] rq_pipe_mem;
	(* dont_touch = "true" *) reg [NC*32-1:0] rq_pipe_pos;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NC*4-1:0] rq_pipe_is_pos, rq_pipe_pos_v;
	wire [NC*32-1:0] rq_pipe;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NC-1:0] rq_ok_lo, rq_ok_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] rq_ok_p0, rq_ok_p1;
	genvar q, qpb;
	generate
	for (q = 0; q < NC; q = q + 1) begin : g_copy
		reg [AW-1:0] raddr_r;
		reg rok_r;
		wire [3:0] t_we_q = (q == 0) ? t_we_c0 : t_we_c1;
		wire [AW-1:0] t_wa_q = (q == 0) ? t_wa_r0 : t_wa_r1;
		wire [31:0] qi = qbase | q;
`ifdef MUT_LDA_PHASE
		wire [31:0] qm = ({{(32-GRP_W){1'b0}}, c_grp} * NQ) | q;
		wire [2:0] pqi = qm[2:0];
`else
		wire [2:0] pqi = qi[2:0];
`endif
		/* The quad's primitive (a selection: 3 bits a quad). */
		reg [2:0] prim;
		integer pq;
		always @(*) begin
			prim = c_map[2:0];
			for (pq = 1; pq < 8; pq = pq + 1)
				if (pqi == pq[2:0])
					prim = c_map[3 * pq +: 3];
		end
		wire [4:0] vtx_static = {c_imm_hi, c_imm[1:0]};
		wire [4:0] vtx_dyn_q;
		wire vtx_dyn_co_unused;
		wire [4:0] xa_q = c_xa[((NR > 1) ? (q + ph * NC) : q)*5 +: 5];
		am_add #(.W(5)) u_vtx_dyn (.a(xa_q), .b(vtx_static), .ci(1'b0), .s(vtx_dyn_q), .co(vtx_dyn_co_unused));
		wire [4:0] rvtx_q = c_dyn ? vtx_dyn_q : vtx_static;
		wire rok_q = (is_hdr_w || (rvtx_q < 5'd3)) && rword_ok;
		wire [AW-1:0] raddr_next;
		wire rok_next;
		wire [WARP_W-1:0] pos_warp_next;
		wire [1:0] pos_vtx_next, pos_comp_next;
		wire [1:0] side_sel_next;
		wire [31:0] raddr;
		if (PRE_R != 0) begin : g_pre_r
			reg [WARP_W-1:0] p1_warp;
			reg [2:0] p1_prim;
			reg [1:0] p1_rvtx, p1_pos_comp;
			reg [6:0] p1_rvary;
			reg p1_rok;
			reg [1:0] p1_side_sel;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					p1_warp     <= {WARP_W{1'b0}};
					p1_prim     <= 3'd0;
					p1_rvtx     <= 2'd0;
					p1_pos_comp <= 2'd0;
					p1_rvary    <= 7'd0;
					p1_rok      <= 1'b0;
					p1_side_sel <= 2'd0;
				end else begin
					p1_warp     <= c_warp;
					p1_prim     <= prim;
					p1_rvtx     <= rvtx_q[1:0];
					p1_pos_comp <= c_imm[3:2];
					p1_rvary    <= rvary;
					p1_rok      <= is_hdr_w ? 1'b1 : (rok_q && ({29'd0, prim} < PRIMS));
					p1_side_sel <= is_layer_w ? 2'd2 : is_vp_w ? 2'd3 : is_pos_w ? 2'd1 : 2'd0;
				end
			end
			wire [AW-1:0] rx_full = tab_x(p1_warp, p1_prim);
			wire [RY_W-1:0] rx_n = rx_full[RY_W-1:0];
			wire [RY_W-1:0] ry_n;
			wire ry_co_unused;
			am_add #(.W(RY_W)) u_ry (
				.a({rx_n[RY_W-2:0], p1_rvtx[0] | p1_rvtx[1]}),
				.b(rx_n),
				.ci(p1_rvtx[1]),
				.s(ry_n),
				.co(ry_co_unused)
			);
			/* verilator lint_off WIDTHTRUNC */
			wire [AW-1:0] ry_ext = {{(AW > RY_W ? AW - RY_W : 0){1'b0}}, ry_n};
			wire [AW-1:0] raddr_a = (ry_ext << VL) | {{(AW > 7 ? AW - 7 : 0){1'b0}}, p1_rvary};
			/* verilator lint_on WIDTHTRUNC */
			assign raddr = {{(32-AW){1'b0}}, raddr_a};
			assign raddr_next = raddr[AW-1:0];
			assign rok_next = p1_rok;
			assign pos_warp_next = p1_warp;
			assign pos_vtx_next  = p1_rvtx;
			assign pos_comp_next = p1_pos_comp;
			assign side_sel_next = p1_rok ? p1_side_sel : 2'd0;
			wire unused_rx_hi = &{1'b0, rx_full[AW-1:RY_W]};
		end else begin : g_no_pre_r
			wire [AW-1:0] rx = tab_x(c_warp, prim);
			wire [AW-1:0] ry;
			wire ry_co_unused;
			am_add #(.W(AW)) u_ry (
				.a({rx[AW-2:0], rvtx_q[0] | rvtx_q[1]}),
				.b(rx),
				.ci(rvtx_q[1]),
				.s(ry),
				.co(ry_co_unused)
			);
			/* verilator lint_off WIDTHTRUNC */
			wire [AW-1:0] raddr_a = (ry << VL) | {{(AW > 7 ? AW - 7 : 0){1'b0}}, rvary};
			/* verilator lint_on WIDTHTRUNC */
			assign raddr = {{(32-AW){1'b0}}, raddr_a};
			assign raddr_next = raddr[AW-1:0];
			assign rok_next = is_hdr_w ? 1'b1 : (rok_q && {29'd0, prim} < PRIMS);
			assign pos_warp_next = c_warp;
			assign pos_vtx_next  = rvtx_q[1:0];
			assign pos_comp_next = c_imm[3:2];
			assign side_sel_next = rok_next ? (is_layer_w ? 2'd2 : is_vp_w ? 2'd3 : is_pos_w ? 2'd1 : 2'd0) : 2'd0;
		end
		wire [SIDE_AW-1:0] side_raddr_next = {
			pos_warp_next,
			(side_sel_next == 2'd2) ? 4'd12 :
			(side_sel_next == 2'd3) ? 4'd13 : {pos_vtx_next, pos_comp_next}
		};
		reg [SIDE_AW-1:0] side_raddr_r;
		(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] side_raddr_lo_r;
		reg [15:0] side_v_w_r;
		reg side_ok_r;
		wire [15:0] side_v_w_next = side_v[{pos_warp_next, 4'd0} +: 16];
		am_ram_block #(.W(32), .ADDR_W(AW), .DEPTH(DEPTH)) u_lda_ram (
			.clk(clk),
			.ena(1'b1),
			.wea(t_we_q[0]),
			.addra(t_wa_q),
			.dina(t_wd_r),
			.enb(1'b1),
			.addrb(raddr_r),
			.doutb(rq_mem[32 * q +: 32])
		);
		am_ram_block #(.W(32), .ADDR_W(SIDE_AW), .DEPTH(SIDE_DEPTH)) u_side_ram (
			.clk(clk),
			.ena(1'b1),
			.wea(side_we_r),
			.addra(side_wa_r),
			.dina(t_wd_r),
			.enb(1'b1),
			.addrb(side_raddr_r),
			.doutb(rq_pos_mem[32 * q +: 32])
		);
		always @(posedge clk) begin
			rq_pos_v[q]  <= side_v_w_r[side_raddr_lo_r];
			rq_is_pos[q] <= side_ok_r;
		end
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				raddr_r         <= {AW{1'b0}};
				rok_r           <= 1'b0;
				side_raddr_r    <= {SIDE_AW{1'b0}};
				side_raddr_lo_r <= 4'd0;
				side_v_w_r      <= 16'd0;
				side_ok_r       <= 1'b0;
				rq_ok_lo[q]     <= 1'b0;
				rq_ok_hi[q]     <= 1'b0;
			end else begin
				raddr_r         <= raddr_next;
				rok_r           <= rok_next;
				side_raddr_r    <= side_raddr_next;
				side_raddr_lo_r <= side_raddr_next[3:0];
				side_v_w_r      <= side_v_w_next;
				side_ok_r       <= (side_sel_next != 2'd0);
				rq_ok_lo[q]     <= rok_r;
				rq_ok_hi[q]     <= rok_r;
			end
		end
		for (qpb = 0; qpb < 4; qpb = qpb + 1) begin : g_rq_mux
			assign rq_pipe[32 * q + qpb * 8 +: 8] = rq_pipe_is_pos[q*4 + qpb] ?
				(rq_pipe_pos_v[q*4 + qpb] ? rq_pipe_pos[32 * q + qpb * 8 +: 8] : 8'd0) :
				rq_pipe_mem[32 * q + qpb * 8 +: 8];
		end
		wire unused_q = &{1'b0, qi, raddr, t_we_q[3:1]};
	end
	endgenerate

	always @(posedge clk) begin : g_rq_pipe
		integer g_rqp;
		for (g_rqp = 0; g_rqp < NC; g_rqp = g_rqp + 1) begin
			rq_pipe_mem[32 * g_rqp +: 32]   <= rq_mem[32 * g_rqp +: 32];
			rq_pipe_pos[32 * g_rqp +: 32]   <= rq_pos_mem[32 * g_rqp +: 32];
			rq_pipe_is_pos[g_rqp*4 +: 4]    <= {4{rq_is_pos[g_rqp]}};
			rq_pipe_pos_v[g_rqp*4 +: 4]     <= {4{rq_pos_v[g_rqp]}};
		end
	end

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			rq_ok_p0 <= 16'd0;
			rq_ok_p1 <= 16'd0;
		end else begin
			rq_ok_p0[7:0]  <= {8{rq_ok_lo[0]}};
			rq_ok_p0[15:8] <= {8{rq_ok_hi[0]}};
			if (NC > 1) begin
				rq_ok_p1[7:0]  <= {8{rq_ok_lo[(NC > 1) ? 1 : 0]}};
				rq_ok_p1[15:8] <= {8{rq_ok_hi[(NC > 1) ? 1 : 0]}};
			end
		end
	end

	/* The reads of a group gathered: read cycle p's data is in rq_pipe 3 cycles after ph. */
	(* shreg_extract = "no", max_fanout = 12 *) reg [PW-1:0] rph_p1, rph_d1, rph_d2, rph;
	always @(posedge clk or posedge rst_p)
		if (rst_p) begin
			rph_p1 <= {PW{1'b0}};
			rph_d1 <= {PW{1'b0}};
			rph_d2 <= {PW{1'b0}};
			rph    <= {PW{1'b0}};
		end else begin
			rph_p1 <= ph;
			rph_d1 <= (PRE_R != 0) ? rph_p1 : ph;
			rph_d2 <= rph_d1;
			rph    <= rph_d2;
		end
	wire [DW-1:0] y;	/* the group's data in the cycle of its last read's */
	genvar c, gs;
	generate
	for (c = 0; c < NC; c = c + 1) begin : g_last
		wire [127:0] rq_rep = {4{rq_pipe[32 * c +: 32]}};
		for (gs = 0; gs < 16; gs = gs + 1) begin : g_last_sl
			wire rq_ok_b = (c == 0) ? rq_ok_p0[gs] : rq_ok_p1[gs];
			assign y[128 * ((NR - 1) * NC + c) + gs * 8 +: 8] = rq_ok_b ? rq_rep[gs * 8 +: 8] : 8'd0;
		end
	end
	if (NR > 1) begin : g_buf
		/* the earlier read cycles' data, held until the last */
		wire [128*NC*(NR-1)-1:0] ybuf;
		genvar p;
		for (p = 0; p < NR - 1; p = p + 1) begin : g_ph
			localparam [PW-1:0] PV = p;
			for (c = 0; c < NC; c = c + 1) begin : g_c
				wire [127:0] rq_rep_b = {4{rq_pipe[32 * c +: 32]}};
				for (gs = 0; gs < 16; gs = gs + 1) begin : g_ybuf_sl
					wire ybuf_we_s = (rph == PV) && en_post_lda1[gs];
					wire ybuf_ok_s = (c == 0) ? rq_ok_p0[gs] : rq_ok_p1[gs];
					(* shreg_extract = "no" *) reg [7:0] ybuf_sl_r;
					always @(posedge clk)
						if (ybuf_we_s)
							ybuf_sl_r <= ybuf_ok_s ? rq_rep_b[gs * 8 +: 8] : 8'd0;
					assign ybuf[128 * (p * NC + c) + gs * 8 +: 8] = ybuf_sl_r;
				end
			end
		end
		assign y[128*NC*(NR-1)-1:0] = ybuf;
	end else begin : g_nobuf
		wire unused_rph = &{1'b0, rph_d1, rph_d2, rph};
	end
	endgenerate

	/* SHORT_LAT stages of the group's control; stage 0 is registered from x_*. */
	localparam integer N_PVS = (DW / 8 + 7) / 8;
	(* shreg_extract = "no", max_fanout = 12 *) reg [SHORT_LAT-1:0] pipe_v;
	(* shreg_extract = "no", keep = "true" *) reg [7:0] pipe_v_rep;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_PVS-1:0] pipe_v_s;
	(* keep = "true", equivalent_register_removal = "no" *) reg [DW/8-1:0] pv_sl_r;
	(* shreg_extract = "no", max_fanout = 12 *) reg [EW-2:0] pipe_d [0:SHORT_LAT-1];
	integer k, kpvs;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			pipe_v <= {SHORT_LAT{1'b0}};
			pipe_v_rep <= 8'd0;
			pipe_v_s <= {N_PVS{1'b0}};
			pv_sl_r <= {(DW/8){1'b0}};
		end else begin
			pipe_v[0] <= take;
			for (k = 1; k < SHORT_LAT; k = k + 1)
				pipe_v[k] <= pipe_v[k-1];
			pipe_v_rep <= (SHORT_LAT > 1) ? {8{pipe_v[SHORT_LAT-2]}} : {8{take}};
			if (SHORT_LAT > 3)
				pipe_v_s <= {N_PVS{pipe_v[SHORT_LAT-4]}};
			else if (SHORT_LAT > 2)
				pipe_v_s <= {N_PVS{pipe_v[SHORT_LAT-3]}};
			else
				pipe_v_s <= {N_PVS{take}};
			for (kpvs = 0; kpvs < DW / 8; kpvs = kpvs + 1)
				pv_sl_r[kpvs] <= pipe_v_s[kpvs / 8];
		end
	end
	always @(posedge clk) begin
		pipe_d[0] <= {x_warp_ctl, x_grp, x_uop[ATG_UOP_RD +: 7], x_mask[NPHYS-1:0]};
		for (k = 1; k < SHORT_LAT; k = k + 1)
			pipe_d[k] <= pipe_d[k-1];
	end

	/* The data, NR+2 cycles after the take, through LD stages. */
	wire [DW-1:0] y_final;
	generate
	if (LD > 0) begin : g_dp
		wire [DW-1:0] dp_out;
		genvar gdps;
		for (gdps = 0; gdps < DW / 8; gdps = gdps + 1) begin : g_dp_sl
			wire pv_sl = pv_sl_r[gdps];
			(* shreg_extract = "no" *) reg [7:0] dp_sl [0:LD-1];
			integer kd;
			always @(posedge clk) begin
				if (LD == 1) begin
					dp_sl[0] <= pv_sl ? y[gdps*8 +: 8] : 8'd0;
				end else begin
					dp_sl[0] <= y[gdps*8 +: 8];
					for (kd = 1; kd < LD - 1; kd = kd + 1)
						dp_sl[kd] <= dp_sl[kd-1];
					dp_sl[LD-1] <= pv_sl ? dp_sl[LD-2] : 8'd0;
				end
			end
			assign dp_out[gdps*8 +: 8] = dp_sl[LD-1];
		end
		assign y_final = dp_out;
	end else begin : g_nodp
		assign y_final = y;
	end
	endgenerate

	wire [EW-1:0] o = {pipe_v[SHORT_LAT-1], pipe_d[SHORT_LAT-1]};
	assign s_valid = o[EW-1];
	assign s_valid_rep = pipe_v_rep;
	assign s_warp = o[EW-2 -: WARP_W];
	assign s_grp = o[EW-2-WARP_W -: GRP_W];
	assign s_rd = o[EW-2-WARP_W-GRP_W -: 7];
	assign s_lanes = o[NPHYS-1:0];
	generate
	if (LD > 0) begin : g_sd_direct
		assign s_data = y_final;
	end else begin : g_sd_mux
		(* dont_touch = "true" *)
		wire [NPHYS*2-1:0] s_val_sl;
		for (gs = 0; gs < NPHYS*2; gs = gs + 1) begin : g_sd_sl
			assign s_val_sl[gs] = o[EW-1];
			assign s_data[gs*16 +: 16] = s_val_sl[gs] ? y_final[gs*16 +: 16] : 16'd0;
		end
	end
	endgenerate

	wire unused_ok = &{1'b0, x_last, x_sbe, x_pc, x_a, x_b, x_c, x_mask[2*NPHYS-1:NPHYS],
		x_info, x_uop, waddr, qbase, rvary, sc_a_co_unused, wd_zero_lo, wd_zero_hi,
		en_post_lda0, en_post_lda1, en_post_lda2};
endmodule

`default_nettype wire
