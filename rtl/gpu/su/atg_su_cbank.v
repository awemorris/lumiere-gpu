/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_cbank: The constant bank: 256 words loaded by LOAD_CONST (DMA
 * from memory), read as c0-c31 operands (atg_su_opd's port) and by lwc
 * (long beats).
 *
 * LOAD_CONST (lc_kick, kept pending while a lwc group is in progress):
 * reads STATE 0x1EC (region; v1 loads region 0 only, other regions are
 * ignored), 0x1ED (byte address, word aligned) and 0x1EE (words, at most
 * CONST_WORDS) from the STATE broadcast, then reads the lines from the MC
 * one at a time and writes the words one per cycle into the bank (and the
 * first 32 into the c-operand copy); busy meanwhile.  An error response
 * ends the load (the words before it stay).  inv drops the contents: c
 * operands and lwc read 0 until the next load.  scrub (session
 * protection, the unit idle) writes 0 to every word of the bank and the
 * copy through their write port, one per cycle, while scrub_busy (a later
 * load does not show another session's words beyond its own).
 * c operands: cr_en registers the three words cr_idx[4:0], [9:5], [14:10]
 * of the copy; cr_data holds while cr_en is 0 (like the RF).
 * lwc: one lane group at a time (x_ready 1 only in IDLE): the EXEC lanes'
 * word index (rs1 + imm) mod CONST_WORDS is read one lane per cycle, then
 * one beat (l_wr 1, EXEC lanes, l_last = x_last, class m).
 *
 * States: IDLE →(load)→ LREQ →(req_ready)→ LWAIT →(rsp)→ LWR (words of
 * the line) → LREQ | IDLE; IDLE →(lwc)→ ACCESS → DRAIN → BEAT
 * →(l_ready)→ IDLE.
*/

`timescale 1ns / 1ps
`default_nettype none

module atg_su_cbank #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter CONST_WORDS = 512	/* Size in words */
) (
	input wire clk,
	input wire rst_n,
	/* Issued instruction, one lane group per cycle (from atg_su_opd, shared by all units) */
	input wire x_valid,
	input wire [WARP_W-1:0] x_warp,
	input wire [NWARPS*2-1:0] warp_stage,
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
	/* Long result to atg_su_wb (any time; wb may refuse with l_ready = 0) */
	output wire l_valid,
	input wire l_ready,
	output wire [WARP_W-1:0] l_warp,
	output wire [GRP_W-1:0] l_grp,
	output wire [6:0] l_rd,
	output wire [NPHYS*32-1:0] l_data,
	output wire [NPHYS-1:0] l_lanes,
	output wire l_wr,
	output wire l_last,
	output wire [SBE_W:0] l_sbe,
	output wire [2:0] l_cls,
	/* c-operand read port (atg_su_opd) */
	input wire cr_en,
	input wire [14:0] cr_idx,
	output wire [95:0] cr_data,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire lc_kick,
	input wire inv,
	output wire busy,
	/* AMB client port (design §4.1) */
	output wire req_valid,
	input wire req_ready,
	output wire req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] req_line,
	output wire [LINE_BYTES-1:0] req_be,
	output wire [LINE_BYTES*8-1:0] req_wdata,
	output wire [7:0] req_tag,
	input wire rsp_valid,
	input wire rsp_write,
	input wire [7:0] rsp_tag,
	input wire [LINE_BYTES*8-1:0] rsp_rdata,
	input wire rsp_error,
	/* Session protection: clear the contents */
	input wire scrub,
	output wire scrub_busy
);
`include "atg_su_uop.vh"
`include "ghci_regs.vh"
`include "atg1_regs.vh"

	localparam DW = NPHYS * 32;
	localparam LB = LINE_BYTES * 8;
	localparam CW = $clog2(CONST_WORDS);
	localparam WPL = LINE_BYTES / 4;
	localparam WW = WPL > 1 ? $clog2(WPL) : 1;
	localparam LW = NPHYS > 1 ? $clog2(NPHYS) : 1;
	localparam [3:0] IDLE = 4'd0, LREQ = 4'd1, LWAIT = 4'd2, LWR = 4'd3, ACCESS = 4'd4,
		DRAIN = 4'd5, DRAIN2 = 4'd6, BEAT = 4'd7, DRAIN3 = 4'd8;

	wire rst_p = !rst_n;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_cb0, en_post_cb1, en_post_cb2, en_post_cb3, en_post_cb4, en_post_cb5;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			en_post_cb0 <= 16'd0;
			en_post_cb1 <= 16'd0;
			en_post_cb2 <= 16'd0;
			en_post_cb3 <= 16'd0;
			en_post_cb4 <= 16'd0;
			en_post_cb5 <= 16'd0;
		end else begin
			en_post_cb0 <= 16'hFFFF;
			en_post_cb1 <= 16'hFFFF;
			en_post_cb2 <= 16'hFFFF;
			en_post_cb3 <= 16'hFFFF;
			en_post_cb4 <= 16'hFFFF;
			en_post_cb5 <= 16'hFFFF;
		end
	end
	reg [31:0] bank [0:CONST_WORDS-1];
	(* max_fanout = 12 *) reg [3:0] st;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] st_sh, st_sh_b, st_sh2, st_sh2_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] st_lwait_g, st_acc_r, lc_pend_r, lc_pend_s;
	(* keep = "true", equivalent_register_removal = "no" *) reg [16:0] st_idle_v;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] st_lwr_v;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] st_lwr_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [LB/8-1:0] st_lwait_rep;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NPHYS*4-1:0] cb_idle_res_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NPHYS-1:0] st_idle_c, lc_pend_c;
	(* keep = "true", equivalent_register_removal = "no" *) reg lc_pend_d;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] lc_pend_d_w;
	reg req_valid_r;
	(* max_fanout = 12 *) reg valid, lc_pend;
	reg [31:0] s_region, s_addr, s_addr_hi, s_words;
	reg s_region_z_r, s_words_nz_r;
	reg [CW:0] nw_clamp_r;
	reg nw_clamp_eq1_r;
	/* Load. */
	(* max_fanout = 12 *) reg [31:0] ladr, ladr_hi;	/* byte address of the next word */
	(* keep = "true", equivalent_register_removal = "no" *) reg [32*WW-1:0] lwo_bits;
	(* max_fanout = 12 *) reg [CW:0] wi, nw;	/* next word, words */
	reg [CW:0] wi_rem;
	reg wi_last_r, wi_lt32_r;
	wire [LB-1:0] lbuf;
	/* lwc. */
	wire [NPHYS*2-1:0] ridx_b0, ridx_b1, ridx_b2;
	wire [NPHYS-1:0] ridx_hi [0:CW-7];
	wire [CW-7:0] ridx_hi_sel;
	wire [DW-1:0] res;
	(* max_fanout = 12 *) reg [NPHYS-1:0] lanes;
	reg [6:0] rrd;
	(* dont_touch = "true" *) reg [WARP_W-1:0] rwarp;
	(* dont_touch = "true" *) reg [WARP_W-1:0] rwarp_ws;
	(* dont_touch = "true" *) reg [GRP_W-1:0] rgrp;
	reg rlast;
	(* dont_touch = "true" *) reg [SBE_W:0] rsbe;
	(* shreg_extract = "no", max_fanout = 12 *) reg [LW-1:0] li, pli, pli_d, pli_d2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [LW-1:0] li_ra0, li_ra1, li_ra2, li_ra3;
	(* shreg_extract = "no", max_fanout = 12 *) reg pval, pval_d, pval_d2;
	(* dont_touch = "true" *) reg [CW-1:0] ra_r;
	reg [31:0] q;
	(* dont_touch = "true" *) reg [31:0] q_pipe;
	wire [95:0] crq;
	reg b_we_r, cw_we_r, st_idle_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] b_we_b;
	(* dont_touch = "true" *) reg [CW-1:0] b_wa_r;
	reg [4:0] cw_wa_r;
	reg [31:0] b_wd_r;

	wire mine = x_valid && x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_CBANK;
	wire mine_r0 = x_valid && (x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_CBANK) && en_post_cb1[8];
	wire mine_r1 = x_valid && (x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_CBANK) && en_post_cb1[9];
	wire [31:0] imm = x_uop[ATG_UOP_IMM +: 32];
	wire [WW-1:0] lwo = ladr[2 +: WW];
	wire [31:0] lword;
	genvar glwb;
	generate
		for (glwb = 0; glwb < 32; glwb = glwb + 1) begin : g_lword_bit
			wire [WW-1:0] lwo_s = lwo_bits[glwb*WW +: WW];
			assign lword[glwb] = lbuf[{lwo_s, glwb[4:0]}];
		end
	endgenerate
	wire lc_kick_a, lc_kick_b0, lc_kick_b1, lc_kick_c;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lcka  (.I0(lc_kick), .O(lc_kick_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lckb0 (.I0(lc_kick), .O(lc_kick_b0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lckb1 (.I0(lc_kick), .O(lc_kick_b1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lckc  (.I0(lc_kick), .O(lc_kick_c));
`else
	assign lc_kick_a  = lc_kick;
	assign lc_kick_b0 = lc_kick;
	assign lc_kick_b1 = lc_kick;
	assign lc_kick_c  = lc_kick;
`endif
	assign x_ready = st_idle_r && !lc_pend && !lc_kick_a && !b_we_r;

	wire sc_on_raw, sc_on_busy, sc_on;
	wire [CW-1:0] sc_a;
	wire scrub_sc, scrub_ctl, scrub_wd;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cbsc_s  (.I0(scrub),     .O(scrub_sc));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cbsc_c  (.I0(scrub),     .O(scrub_ctl));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cbsc_w  (.I0(scrub),     .O(scrub_wd));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cbsn_bs (.I0(sc_on_raw), .O(sc_on_busy));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cbsn_ct (.I0(sc_on_raw), .O(sc_on));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign scrub_sc = scrub;
	assign scrub_ctl = scrub;
	assign scrub_wd = scrub;
	assign sc_on_busy = sc_on_raw;
	assign sc_on = sc_on_raw;
`else
	assign scrub_sc   = scrub;
	assign scrub_ctl  = scrub;
	assign scrub_wd   = scrub;
	assign sc_on_busy = sc_on_raw;
	assign sc_on      = sc_on_raw;
`endif

	atg_su_scrub #(.DEPTH(CONST_WORDS), .AW(CW)) sc (
		.clk(clk), .rst_n(rst_n), .start(scrub_sc), .on(sc_on_raw), .a(sc_a)
	);

	wire [CW-1:0] sc_a_next;
	wire sc_a_co_unused;
	am_add #(.W(CW)) u_sc_a_next (.a(sc_a), .b({CW{1'b0}}), .ci(1'b1), .s(sc_a_next), .co(sc_a_co_unused));

	assign scrub_busy = sc_on_busy;
	wire s_lc_off_we = st_we && (st_idx == GHCI_S_LC_OFFSET);
	wire s_lc_dat_we_raw = st_we && (st_idx == GHCI_S_LC_DATA);
	wire s_lc_dat_we, s_lc_dat_we_b, s_lc_dat_we_c, s_lc_dat_we_d, s_lc_dat_we_e, s_lc_dat_we_f, s_lc_dat_we_g;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slcdw0 (.I0(s_lc_dat_we_raw), .O(s_lc_dat_we));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slcdw1 (.I0(s_lc_dat_we_raw), .O(s_lc_dat_we_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slcdw2 (.I0(s_lc_dat_we_raw), .O(s_lc_dat_we_c));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slcdw3 (.I0(s_lc_dat_we_raw), .O(s_lc_dat_we_d));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slcdw4 (.I0(s_lc_dat_we_raw), .O(s_lc_dat_we_e));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slcdw5 (.I0(s_lc_dat_we_raw), .O(s_lc_dat_we_f));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_slcdw6 (.I0(s_lc_dat_we_raw), .O(s_lc_dat_we_g));
`else
	assign s_lc_dat_we   = s_lc_dat_we_raw;
	assign s_lc_dat_we_b = s_lc_dat_we_raw;
	assign s_lc_dat_we_c = s_lc_dat_we_raw;
	assign s_lc_dat_we_d = s_lc_dat_we_raw;
	assign s_lc_dat_we_e = s_lc_dat_we_raw;
	assign s_lc_dat_we_f = s_lc_dat_we_raw;
	assign s_lc_dat_we_g = s_lc_dat_we_raw;
`endif
	reg [CW-1:0] lc_off_r;
	wire [CW-1:0] lc_off_next;
	wire lc_off_co_unused;
	am_add #(.W(CW)) u_lc_off_next (.a(lc_off_r), .b({CW{1'b0}}), .ci(1'b1), .s(lc_off_next), .co(lc_off_co_unused));
	wire sc_done = ({{(32-CW){1'b0}}, sc_a} == CONST_WORDS - 1);
	wire cw_we_next = scrub_ctl ? 1'b1 : sc_on ? (!sc_done && ({{(32-CW){1'b0}}, sc_a_next} < 32)) :
		s_lc_dat_we_b ? ({{(32-CW){1'b0}}, lc_off_r} < 32) :
		(st == LWR) ? wi_lt32_r : 1'b0;
	wire [4:0] cw_wa_next = scrub_ctl ? 5'd0 : sc_on ? sc_a_next[4:0] :
		s_lc_dat_we_b ? lc_off_r[4:0] : wi[4:0];
	wire valid_next = inv ? 1'b0 :
		(s_lc_dat_we_b || (st == IDLE && lc_pend && s_region_z_r && s_words_nz_r)) ? 1'b1 : valid;
	wire [3:0] valid_next_g;
	genvar gvng;
	generate
		for (gvng = 0; gvng < 4; gvng = gvng + 1) begin : g_vn_g
			assign valid_next_g[gvng] = !inv &&
				(((s_lc_dat_we_c || (st == IDLE && lc_pend && s_region_z_r && s_words_nz_r)) && en_post_cb4[12 + gvng]) ? 1'b1 : valid);
		end
	endgenerate

	/* Sliced distributed RAM cw (8 x 4-bit slices) so each address/WE net drives <= 12 RAM primitives */
	wire [14:0] cr_idx_g [0:3];
	genvar gcg, gcb;
	generate
		for (gcg = 0; gcg < 4; gcg = gcg + 1) begin : g_cr_grp
			for (gcb = 0; gcb < 15; gcb = gcb + 1) begin : g_cr_bit
`ifdef SYNTH_KINTEX7
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_cr (.I0(cr_idx[gcb]), .O(cr_idx_g[gcg][gcb]));
`elsif SYNTH_KINTEX_ULTRASCALE
				assign cr_idx_g[gcg][gcb] = cr_idx[gcb];
`else
				assign cr_idx_g[gcg][gcb] = cr_idx[gcb];
`endif
			end
		end
	endgenerate

	(* keep = "true" *) wire cw_wa_ce_base = (scrub || sc_on || s_lc_dat_we || st == LWR);
	wire [3:0] cw_wa_ce_g;
`ifdef SYNTH_KINTEX7
	genvar gcwg;
	generate
		for (gcwg = 0; gcwg < 4; gcwg = gcwg + 1) begin : g_cw_gbuf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cwg (.I0(cw_wa_ce_base), .O(cw_wa_ce_g[gcwg]));
		end
	endgenerate
`else
	assign cw_wa_ce_g = {4{cw_wa_ce_base}};
`endif
	wire [31:0] cw_r0, cw_r1, cw_r2;
	genvar gcs, gcl, gch;
	generate
	for (gcs = 0; gcs < 8; gcs = gcs + 1) begin : g_cw_sl
		(* ram_style = "distributed" *) reg [3:0] cw_mem [0:31];
		(* dont_touch = "true" *) reg cw_we_sl_r;
		(* dont_touch = "true" *) reg [4:0] cw_wa_sl_r;
		wire [4:0] cw_wa_sl_buf;
`ifdef SYNTH_KINTEX7
		genvar gwa;
		for (gwa = 0; gwa < 5; gwa = gwa + 1) begin : g_cw_wa_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_buf_wa (.O(cw_wa_sl_buf[gwa]), .I0(cw_wa_sl_r[gwa]));
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		genvar gwa;
		for (gwa = 0; gwa < 5; gwa = gwa + 1) begin : g_cw_wa_buf
			assign cw_wa_sl_buf[gwa] = cw_wa_sl_r[gwa];
		end
`else
		assign cw_wa_sl_buf = cw_wa_sl_r;
`endif
		wire [14:0] cr_idx_sl = cr_idx_g[gcs / 2];
		wire [4:0] cr_a0_s = cr_idx_sl[4:0];
		wire [4:0] cr_a1_s = cr_idx_sl[9:5];
		wire [4:0] cr_a2_s = cr_idx_sl[14:10];
		wire cw_wa_ce_s;
`ifdef SYNTH_KINTEX7
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_wace (.I0(cw_wa_ce_g[gcs / 4]), .O(cw_wa_ce_s));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign cw_wa_ce_s = cw_wa_ce_g[gcs / 4];
`else
		assign cw_wa_ce_s = cw_wa_ce_base;
`endif
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				cw_we_sl_r <= 1'b0;
				cw_wa_sl_r <= 5'd0;
			end else begin
				cw_we_sl_r <= cw_we_next;
				if (cw_wa_ce_s)
					cw_wa_sl_r <= cw_wa_next;
			end
		end
		always @(posedge clk) begin
			if (cw_we_sl_r)
				cw_mem[cw_wa_sl_buf] <= b_wd_r[gcs*4 +: 4];
		end
		assign cw_r0[gcs*4 +: 4] = cw_mem[cr_a0_s];
		assign cw_r1[gcs*4 +: 4] = cw_mem[cr_a1_s];
		assign cw_r2[gcs*4 +: 4] = cw_mem[cr_a2_s];
	end
	endgenerate
	wire [95:0] cw_rdata = {cw_r2, cw_r1, cw_r0};

	/* Each lane's word index rs1 + imm (its low CW bits). */
	wire [NPHYS*CW-1:0] xidx;
	genvar l;
	generate
		for (l = 0; l < NPHYS; l = l + 1) begin : g_ix
			wire co_unused;
			am_add #(.W(CW)) u_ix (.a(x_a[l*32 +: CW]), .b(imm[CW-1:0]), .ci(1'b0),
				.s(xidx[l*CW +: CW]), .co(co_unused));
		end
	endgenerate

	/* The next word of a load, its address, and the next lane. */
	wire [CW:0] wi_next, wi_rem_next, nw_clamp;
	wire [31:0] ladr_next, ladr_hi_p1;
	wire [LW-1:0] li_next;
	wire wi_co_unused, wr_bo_unused, la_co, la_hi_co_unused, li_co_unused;
	am_add #(.W(CW + 1)) u_wi (.a(wi), .b({(CW + 1){1'b0}}), .ci(1'b1), .s(wi_next), .co(wi_co_unused));
	am_sub #(.W(CW + 1)) u_wi_rem (.a(wi_rem), .b({(CW + 1){1'b0}}), .bi(1'b1), .d(wi_rem_next), .bo(wr_bo_unused));
	am_add #(.W(32)) u_ladr (.a(ladr), .b(32'd4), .ci(1'b0), .s(ladr_next), .co(la_co));
	am_add #(.W(32)) u_ladr_hi (.a(ladr_hi), .b(32'd0), .ci(1'b1), .s(ladr_hi_p1), .co(la_hi_co_unused));
	am_add #(.W(LW)) u_li (.a(li), .b({LW{1'b0}}), .ci(1'b1), .s(li_next), .co(li_co_unused));
	assign nw_clamp = (s_words > CONST_WORDS) ? CONST_WORDS[CW:0] : s_words[CW:0];

	/* Sliced wide registers res, lbuf, ridx, crq to bound CE fanout <= 16 */
	wire lbuf_we_raw = (st == LWAIT) && rsp_valid;
	wire lbuf_we_h0 = lbuf_we_raw, lbuf_we_h1 = lbuf_we_raw;

	generate
	for (gcl = 0; gcl < NPHYS; gcl = gcl + 1) begin : g_cb_res
		(* shreg_extract = "no" *) reg [CW-1:0] ridx_l;
		wire mine_r_g;
`ifdef SYNTH_KINTEX7
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_mrg (.I0((gcl < 4) ? mine_r0 : mine_r1), .O(mine_r_g));
`else
		assign mine_r_g = (gcl < 4) ? mine_r0 : mine_r1;
`endif
		(* dont_touch = "true" *) wire ridx_we_l = st_idle_c[gcl] && !lc_pend_c[gcl] && mine_r_g;
		always @(posedge clk)
			if (ridx_we_l)
				ridx_l <= xidx[gcl*CW +: CW];
		assign ridx_b0[gcl*2 +: 2] = ridx_l[1:0];
		assign ridx_b1[gcl*2 +: 2] = ridx_l[3:2];
		assign ridx_b2[gcl*2 +: 2] = ridx_l[5:4];
		for (gch = 0; gch < CW - 6; gch = gch + 1) begin : g_cb_ridx_hi
			assign ridx_hi[gch][gcl] = ridx_l[6 + gch];
		end
		for (gch = 0; gch < 4; gch = gch + 1) begin : g_cb_res_b
			(* shreg_extract = "no", dont_touch = "true" *) reg [7:0] res_b;
			(* dont_touch = "true" *) reg valid_res_b;
			wire res_clr_b = cb_idle_res_r[gcl*4 + gch];
			wire res_we_b  = pval_d2 && (pli_d2 == gcl[LW-1:0]) && en_post_cb4[gch];
			always @(posedge clk or posedge rst_p) begin
				if (rst_p)
					valid_res_b <= 1'b0;
				else
					valid_res_b <= valid_next_g[(gcl / 2) & 3];
			end
			always @(posedge clk) begin
				if (res_clr_b)
					res_b <= 8'd0;
				else if (res_we_b)
					res_b <= valid_res_b ? q_pipe[gch*8 +: 8] : 8'd0;
			end
			assign res[gcl*32 + gch*8 +: 8] = res_b;
		end
	end
	for (gcl = 0; gcl < LB / 8; gcl = gcl + 1) begin : g_cb_lbuf
		(* shreg_extract = "no", dont_touch = "true" *) reg [7:0] lbuf_b;
		wire lbuf_we_b = st_lwait_rep[gcl];
		always @(posedge clk)
			if (lbuf_we_b)
				lbuf_b <= rsp_rdata[gcl*8 +: 8];
		assign lbuf[gcl*8 +: 8] = lbuf_b;
	end
	for (gcl = 0; gcl < 6; gcl = gcl + 1) begin : g_cb_crq
		(* shreg_extract = "no", dont_touch = "true" *) reg [15:0] crq_s;
		(* dont_touch = "true" *) reg valid_crq_s;
		(* dont_touch = "true" *) reg crq_rdy_s;
		wire crq_we_s;
`ifdef SYNTH_KINTEX7
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_crqwe (.I0(cr_en && crq_rdy_s), .O(crq_we_s));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign crq_we_s = cr_en && crq_rdy_s;
`else
		assign crq_we_s = cr_en && crq_rdy_s;
`endif
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				valid_crq_s <= 1'b0;
				crq_rdy_s   <= 1'b0;
			end else begin
				valid_crq_s <= valid_next;
				crq_rdy_s   <= 1'b1;
			end
		end
		always @(posedge clk) begin
			if (crq_we_s)
				crq_s <= valid_crq_s ? cw_rdata[gcl*16 +: 16] : 16'd0;
		end
		assign crq[gcl*16 +: 16] = crq_s;
	end
	for (gch = 0; gch < CW - 6; gch = gch + 1) begin : g_ridx_hi_sel
		assign ridx_hi_sel[gch] = ridx_hi[gch][li_ra3];
	end
	endgenerate

	wire s_reg_we_lo, s_reg_we_hi;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_srw_lo (.I0(st_we && (st_idx == GHCI_S_LC_REGION)), .O(s_reg_we_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_srw_hi (.I0(st_we && (st_idx == GHCI_S_LC_REGION)), .O(s_reg_we_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign s_reg_we_lo = st_we && (st_idx == GHCI_S_LC_REGION);
	assign s_reg_we_hi = st_we && (st_idx == GHCI_S_LC_REGION);
`else
	assign s_reg_we_lo = st_we && (st_idx == GHCI_S_LC_REGION);
	assign s_reg_we_hi = st_we && (st_idx == GHCI_S_LC_REGION);
`endif
	wire s_adr_we_lo, s_adr_we_hi0, s_adr_we_hi1, s_wrd_we_lo0, s_wrd_we_lo1, s_wrd_we_hi;
	wire [3:0] ladr_we_b;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_saw_lo (.I0(st_we && (st_idx == GHCI_S_LC_ADDR)),  .O(s_adr_we_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_saw_h0 (.I0(st_we && (st_idx == GHCI_S_LC_ADDR)),  .O(s_adr_we_hi0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_saw_h1 (.I0(st_we && (st_idx == GHCI_S_LC_ADDR)),  .O(s_adr_we_hi1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sww_l0 (.I0(st_we && (st_idx == GHCI_S_LC_WORDS)), .O(s_wrd_we_lo0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sww_l1 (.I0(st_we && (st_idx == GHCI_S_LC_WORDS)), .O(s_wrd_we_lo1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sww_hi (.I0(st_we && (st_idx == GHCI_S_LC_WORDS)), .O(s_wrd_we_hi));
	genvar glw;
	generate
		for (glw = 0; glw < 4; glw = glw + 1) begin : g_lwe_b
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lweb (.I0((st == IDLE && lc_pend) || (st == LWR)), .O(ladr_we_b[glw]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	assign s_adr_we_lo = st_we && (st_idx == GHCI_S_LC_ADDR);
	assign s_adr_we_hi0 = st_we && (st_idx == GHCI_S_LC_ADDR);
	assign s_adr_we_hi1 = st_we && (st_idx == GHCI_S_LC_ADDR);
	assign s_wrd_we_lo0 = st_we && (st_idx == GHCI_S_LC_WORDS);
	assign s_wrd_we_lo1 = st_we && (st_idx == GHCI_S_LC_WORDS);
	assign s_wrd_we_hi = st_we && (st_idx == GHCI_S_LC_WORDS);
	genvar glw;
	generate
		for (glw = 0; glw < 4; glw = glw + 1) begin : g_lwe_b
			assign ladr_we_b[glw] = (st == IDLE && lc_pend) || (st == LWR);
		end
	endgenerate
`else
	assign s_adr_we_lo  = st_we && (st_idx == GHCI_S_LC_ADDR);
	assign s_adr_we_hi0 = st_we && (st_idx == GHCI_S_LC_ADDR);
	assign s_adr_we_hi1 = st_we && (st_idx == GHCI_S_LC_ADDR);
	assign s_wrd_we_lo0 = st_we && (st_idx == GHCI_S_LC_WORDS);
	assign s_wrd_we_lo1 = st_we && (st_idx == GHCI_S_LC_WORDS);
	assign s_wrd_we_hi  = st_we && (st_idx == GHCI_S_LC_WORDS);
	assign ladr_we_b    = {
		((st_idle_v[3] && lc_pend_r[3]) || st_lwr_v[3]) && en_post_cb2[7],
		((st_idle_v[2] && lc_pend_r[2]) || st_lwr_v[2]) && en_post_cb2[6],
		((st_idle_v[1] && lc_pend_r[1]) || st_lwr_v[1]) && en_post_cb2[5],
		((st_idle_v[0] && lc_pend_r[0]) || st_lwr_v[0]) && en_post_cb2[4]
	};
`endif
	wire [31:0] ladr_mux_r = {
		st_idle_v[3] ? s_addr[31:24] : ladr_next[31:24],
		st_idle_v[2] ? s_addr[23:16] : ladr_next[23:16],
		st_idle_v[1] ? s_addr[15:8]  : ladr_next[15:8],
		st_idle_v[0] ? {s_addr[7:2], 2'b00} : ladr_next[7:0]
	};
	wire [WW-1:0] ladr_mux_w0 = st_idle_v[4] ? s_addr[2 +: WW] : ladr_next[2 +: WW];
	wire [WW-1:0] ladr_mux_w1 = st_idle_v[5] ? s_addr[2 +: WW] : ladr_next[2 +: WW];
	wire [WW-1:0] ladr_mux_w2 = st_idle_v[6] ? s_addr[2 +: WW] : ladr_next[2 +: WW];
	wire [7:0] ladr_we_w;
	genvar glwe;
	generate
		for (glwe = 0; glwe < 8; glwe = glwe + 1) begin : g_lwe_w
			assign ladr_we_w[glwe] = ((st_idle_v[9 + glwe] && lc_pend_d_w[glwe]) || st_lwr_v[8 + glwe]) && en_post_cb0[8 + glwe];
		end
	endgenerate

	integer klw, klw_b;
	always @(posedge clk) begin
		if (ladr_we_b[0]) ladr[7:0]   <= ladr_mux_r[7:0];
		if (ladr_we_b[1]) ladr[15:8]  <= ladr_mux_r[15:8];
		if (ladr_we_b[2]) ladr[23:16] <= ladr_mux_r[23:16];
		if (ladr_we_b[3]) begin
			ladr[31:24] <= ladr_mux_r[31:24];
			ladr_hi     <= st_idle_v[3] ? s_addr_hi : (la_co ? ladr_hi_p1 : ladr_hi);
		end
		for (klw = 0; klw < 8; klw = klw + 1) begin
			if (ladr_we_w[klw]) begin
				for (klw_b = 0; klw_b < 4; klw_b = klw_b + 1)
					lwo_bits[(klw*4 + klw_b)*WW +: WW] <= (klw < 3) ? ladr_mux_w0 : (klw < 6) ? ladr_mux_w1 : ladr_mux_w2;
			end
		end
	end

	wire l_ready_a, l_ready_b, l_ready_c;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lrdy_a (.I0(l_ready), .O(l_ready_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lrdy_b (.I0(l_ready), .O(l_ready_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lrdy_c (.I0(l_ready), .O(l_ready_c));
`else
	assign l_ready_a = l_ready;
	assign l_ready_b = l_ready;
	assign l_ready_c = l_ready;
`endif
	wire mine_li, mine_cb, mine_cb2;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_mn_li  (.I0(mine), .O(mine_li));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_mn_cb  (.I0(mine), .O(mine_cb));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_mn_cb2 (.I0(mine), .O(mine_cb2));
`else
	assign mine_li  = mine;
	assign mine_cb  = mine;
	assign mine_cb2 = mine;
`endif
	(* dont_touch = "true" *) wire li_clr_ded = st_idle_v[8] && !lc_pend_r[2] && mine_li;
	(* dont_touch = "true" *) wire li_inc_ded = st_acc_r[0];
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			li <= {LW{1'b0}};
		end else if (li_clr_ded) begin
			li <= {LW{1'b0}};
		end else if (li_inc_ded) begin
			li <= li_next;
		end
	end
	(* dont_touch = "true" *) wire li_ra_clr = st_idle_v[8] && !lc_pend_r[2] && mine_li;
	(* dont_touch = "true" *) wire li_ra_inc = st_acc_r[0];
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			li_ra0 <= {LW{1'b0}};
			li_ra1 <= {LW{1'b0}};
		end else if (li_ra_clr) begin
			li_ra0 <= {LW{1'b0}};
			li_ra1 <= {LW{1'b0}};
		end else if (li_ra_inc) begin
			li_ra0 <= li_next;
			li_ra1 <= li_next;
		end
	end

	wire [NPHYS-1:0] cb_take_ln, cb_beat_ln;
	genvar gctb;
	generate
		for (gctb = 0; gctb < NPHYS; gctb = gctb + 1) begin : g_cb_tk_ln
			assign cb_take_ln[gctb] = st_idle_c[gctb] && !lc_pend_c[gctb] && ((gctb < (NPHYS/2)) ? mine_cb : mine_cb2) && en_post_cb3[gctb & 15];
			assign cb_beat_ln[gctb] = (st == BEAT) && l_ready_a && en_post_cb3[(8 + gctb) & 15];
		end
	endgenerate
	wire cb_mine_idle = st_idle_v[7] && !lc_pend_d && mine_cb2;
	wire cb_mine_ce0 = cb_mine_idle && en_post_cb1[10];
	wire cb_mine_ce1 = cb_mine_idle && en_post_cb1[11];
	wire cb_mine_ce2 = cb_mine_idle && en_post_cb1[12];
	integer kcb;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st <= IDLE;
			st_sh <= IDLE;
			st_sh_b <= IDLE;
			st_sh2 <= IDLE;
			st_sh2_b <= IDLE;
			st_idle_r <= 1'b1;
			st_idle_v <= 17'h1FFFF;
			st_lwr_v  <= 16'd0;
			st_lwr_r  <= 8'd0;
			st_acc_r  <= 4'd0;
			st_idle_c <= {NPHYS{1'b1}};
			lc_pend_c <= {NPHYS{1'b0}};
			lc_pend_d <= 1'b0;
			lc_pend_d_w <= 8'd0;
			lc_pend_r <= 4'd0;
			lc_pend_s <= 4'd0;
			st_lwait_g <= 4'd0;
			st_lwait_rep <= {(LB/8){1'b0}};
			cb_idle_res_r <= {(NPHYS*4){1'b1}};
			req_valid_r <= 1'b0;
			valid <= 1'b0;
			lc_pend <= 1'b0;
			s_region <= 32'd0;
			s_addr <= 32'd0;
			s_words <= 32'd0;
			s_region_z_r <= 1'b1;
			s_words_nz_r <= 1'b0;
			lc_off_r <= {CW{1'b0}};
			nw_clamp_r <= {(CW+1){1'b0}};
			nw_clamp_eq1_r <= 1'b0;
			pval <= 1'b0;
			pval_d <= 1'b0;
			pval_d2 <= 1'b0;
			li_ra0 <= {LW{1'b0}};
			li_ra1 <= {LW{1'b0}};
			li_ra2 <= {LW{1'b0}};
			li_ra3 <= {LW{1'b0}};
			pli <= {LW{1'b0}};
			pli_d <= {LW{1'b0}};
			pli_d2 <= {LW{1'b0}};
			ra_r <= {CW{1'b0}};
			wi <= {(CW+1){1'b0}};
			nw <= {(CW+1){1'b0}};
			wi_rem <= {(CW+1){1'b0}};
			wi_last_r <= 1'b0;
			wi_lt32_r <= 1'b1;
			lanes <= {NPHYS{1'b0}};
			rrd <= 7'd0;
			rwarp <= {WARP_W{1'b0}};
			rwarp_ws <= {WARP_W{1'b0}};
			rgrp <= {GRP_W{1'b0}};
			rlast <= 1'b0;
			rsbe <= {(SBE_W+1){1'b0}};
		end else begin
			for (kcb = 0; kcb < NPHYS; kcb = kcb + 1) begin
				if (cb_take_ln[kcb])
					cb_idle_res_r[kcb*4 +: 4] <= 4'd0;
				else if (cb_beat_ln[kcb])
					cb_idle_res_r[kcb*4 +: 4] <= 4'hF;
			end
			for (kcb = 0; kcb < LB / 8; kcb = kcb + 1)
				st_lwait_rep[kcb] <= st_lwait_g[kcb / 8];
			if (s_reg_we_lo) s_region[15:0]  <= st_wdata[15:0];
			if (s_reg_we_hi) s_region[31:16] <= st_wdata[31:16];
			if (s_adr_we_lo)  s_addr[15:0]    <= st_wdata[15:0];
			if (s_adr_we_hi0) s_addr[23:16]   <= st_wdata[23:16];
			if (s_adr_we_hi1) s_addr[31:24]   <= st_wdata[31:24];
			if (s_wrd_we_lo0) s_words[7:0]    <= st_wdata[7:0];
			if (s_wrd_we_lo1) s_words[15:8]   <= st_wdata[15:8];
			if (s_wrd_we_hi)  s_words[31:16]  <= st_wdata[31:16];
			if (s_lc_off_we)
				lc_off_r <= st_wdata[CW-1:0];
			else if (s_lc_dat_we_f)
				lc_off_r <= lc_off_next;
			if (s_lc_dat_we_f)
				valid <= 1'b1;
			s_region_z_r   <= (s_region == 32'd0);
			s_words_nz_r   <= (s_words != 32'd0);
			nw_clamp_r     <= nw_clamp;
			nw_clamp_eq1_r <= (nw_clamp == {{CW{1'b0}}, 1'b1});
			if (lc_kick_a) begin
				lc_pend   <= 1'b1;
				lc_pend_d <= 1'b1;
				lc_pend_d_w <= 8'hFF;
			end
			if (lc_kick_c && en_post_cb5[2])
				lc_pend_r <= 4'hF;
			if (lc_kick_c && en_post_cb5[3])
				lc_pend_s <= 4'hF;
			if (lc_kick_c && en_post_cb5[4])
				lc_pend_c <= {NPHYS{1'b1}};
			if (cb_mine_ce0) lanes <= x_mask[NPHYS-1:0];
			if (cb_mine_ce1) rrd <= x_uop[ATG_UOP_RD +: 7];
			if (cb_mine_ce2) begin
				rwarp <= x_warp;
				rwarp_ws <= x_warp;
				rgrp <= x_grp;
				rlast <= x_last;
				rsbe <= x_sbe;
			end
			pval <= 1'b0;
			pval_d <= pval;
			pval_d2 <= pval_d;
			pli_d <= pli;
			pli_d2 <= pli_d;
			if (st_idle_v[7] && lc_pend_s[0])
				wi <= {(CW+1){1'b0}};
			else if (st_lwr_r[0])
				wi <= wi_next;
			if (st_idle_v[7] && lc_pend_s[1])
				wi_rem[6:0] <= nw_clamp_r[6:0];
			else if (st_lwr_r[1])
				wi_rem[6:0] <= wi_rem_next[6:0];
			if (st_idle_v[8] && lc_pend_s[2]) begin
				wi_rem[CW:7] <= nw_clamp_r[CW:7];
				wi_last_r    <= nw_clamp_eq1_r;
			end else if (st_lwr_r[4]) begin
				wi_rem[CW:7] <= wi_rem_next[CW:7];
				wi_last_r    <= (wi_rem == {{(CW-1){1'b0}}, 2'd2});
			end
			if (st_idle_v[8] && lc_pend_s[3])
				wi_lt32_r <= 1'b1;
			else if (st_lwr_r[5])
				wi_lt32_r <= (wi[CW:5] == {(CW-4){1'b0}}) && (wi[4:0] != 5'h1F);
			if (st_idle_v[8] && !lc_pend_r[3] && mine) begin
				li_ra2 <= {LW{1'b0}};
				li_ra3 <= {LW{1'b0}};
			end else if (st_acc_r[1]) begin
				li_ra2 <= li_next;
				li_ra3 <= li_next;
			end
			case (st_sh)
			IDLE:
				if (lc_pend_r[0]) begin
					lc_pend_d <= lc_kick_b0 && en_post_cb5[2];
					lc_pend_d_w <= {8{lc_kick_b0 && en_post_cb5[2]}};
					lc_pend_r <= {4{lc_kick_b0 && en_post_cb5[2]}};
					lc_pend_s <= {4{lc_kick_b1 && en_post_cb5[3]}};
					if (s_region_z_r && s_words_nz_r) begin
						st_sh <= LREQ;
						st_idle_v <= 17'd0;
					end
				end else if (mine) begin
					st_sh <= x_mask[NPHYS-1:0] == {NPHYS{1'b0}} ? BEAT : ACCESS;
					st_idle_v <= 17'd0;
				end
			LREQ: if (req_ready)
				st_sh <= LWAIT;
			LWAIT: if (rsp_valid) begin
				st_sh <= rsp_error ? IDLE : LWR;
				st_idle_v <= {17{rsp_error}};
			end
			LWR: begin
				if (wi_last_r) begin
					st_sh <= IDLE;
					st_idle_v <= 17'h1FFFF;
				end else if (&lwo)
					st_sh <= LREQ;
			end
			ACCESS: if ({{(32-LW){1'b0}}, li} == NPHYS - 1)
				st_sh <= DRAIN;
			DRAIN: st_sh <= DRAIN2;
			DRAIN2: st_sh <= DRAIN3;
			DRAIN3: st_sh <= BEAT;
			BEAT: if (l_ready_b) begin
				st_sh <= IDLE;
				st_idle_v <= 17'h1FFFF;
			end
			default: begin
				st_sh <= IDLE;
				st_idle_v <= 17'h1FFFF;
			end
			endcase
			case (st_sh_b)
			IDLE:
				if (lc_pend_r[0]) begin
					lc_pend_c <= {NPHYS{lc_kick_b1 && en_post_cb5[4]}};
					if (s_region_z_r && s_words_nz_r) begin
						st_sh_b <= LREQ;
						st_idle_c <= {NPHYS{1'b0}};
					end
				end else if (mine) begin
					st_sh_b <= x_mask[NPHYS-1:0] == {NPHYS{1'b0}} ? BEAT : ACCESS;
					st_idle_c <= {NPHYS{1'b0}};
				end
			LREQ: if (req_ready) begin
				st_sh_b <= LWAIT;
				st_lwait_g <= 4'hF;
			end
			LWAIT: if (rsp_valid) begin
				st_sh_b <= rsp_error ? IDLE : LWR;
				st_lwait_g <= 4'd0;
				st_lwr_v <= {16{!rsp_error}};
				st_idle_c <= {NPHYS{rsp_error}};
			end
			LWR: begin
				if (wi_last_r) begin
					st_sh_b <= IDLE;
					st_lwr_v <= 16'd0;
					st_idle_c <= {NPHYS{1'b1}};
				end else if (&lwo) begin
					st_sh_b <= LREQ;
					st_lwr_r <= st_lwr_r;
					st_lwr_v <= 16'd0;
				end
			end
			ACCESS: if ({{(32-LW){1'b0}}, li} == NPHYS - 1)
				st_sh_b <= DRAIN;
			DRAIN: st_sh_b <= DRAIN2;
			DRAIN2: st_sh_b <= DRAIN3;
			DRAIN3: st_sh_b <= BEAT;
			BEAT: if (l_ready_b) begin
				st_sh_b <= IDLE;
				st_idle_c <= {NPHYS{1'b1}};
			end
			default: begin
				st_sh_b <= IDLE;
				st_lwr_v <= 16'd0;
				st_idle_c <= {NPHYS{1'b1}};
			end
			endcase
			case (st_sh2)
			IDLE:
				if (lc_pend_r[1]) begin
					if (s_region_z_r && s_words_nz_r)
						st_sh2 <= LREQ;
				end else if (mine) begin
					st_sh2 <= x_mask[NPHYS-1:0] == {NPHYS{1'b0}} ? BEAT : ACCESS;
				end
			LREQ: if (req_ready) st_sh2 <= LWAIT;
			LWAIT: if (rsp_valid)
				st_sh2 <= rsp_error ? IDLE : LWR;
			LWR: begin
				if (wi_last_r)
					st_sh2 <= IDLE;
				else if (&lwo)
					st_sh2 <= LREQ;
			end
			ACCESS: if ({{(32-LW){1'b0}}, li} == NPHYS - 1)
				st_sh2 <= DRAIN;
			DRAIN: st_sh2 <= DRAIN2;
			DRAIN2: st_sh2 <= DRAIN3;
			DRAIN3: st_sh2 <= BEAT;
			BEAT: if (l_ready)
				st_sh2 <= IDLE;
			default:
				st_sh2 <= IDLE;
			endcase
			case (st_sh2_b)
			IDLE:
				if (lc_pend_r[1]) begin
					if (s_region_z_r && s_words_nz_r)
						st_sh2_b <= LREQ;
				end else if (mine) begin
					st_sh2_b <= x_mask[NPHYS-1:0] == {NPHYS{1'b0}} ? BEAT : ACCESS;
					st_acc_r  <= {4{(x_mask[NPHYS-1:0] != {NPHYS{1'b0}})}};
				end
			LREQ: if (req_ready) st_sh2_b <= LWAIT;
			LWAIT: if (rsp_valid) begin
				st_sh2_b <= rsp_error ? IDLE : LWR;
				st_lwr_r <= {8{!rsp_error}};
			end
			LWR: begin
				if (wi_last_r) begin
					st_sh2_b <= IDLE;
					st_lwr_r <= 8'd0;
				end else if (&lwo) begin
					st_sh2_b <= LREQ;
					st_lwr_r <= 8'd0;
				end
			end
			ACCESS: if ({{(32-LW){1'b0}}, li} == NPHYS - 1) begin
				st_sh2_b <= DRAIN;
				st_acc_r <= 4'd0;
			end
			DRAIN: st_sh2_b <= DRAIN2;
			DRAIN2: st_sh2_b <= DRAIN3;
			DRAIN3: st_sh2_b <= BEAT;
			BEAT: if (l_ready_c)
				st_sh2_b <= IDLE;
			default: begin
				st_sh2_b <= IDLE;
				st_acc_r <= 4'd0;
				st_lwr_r <= 8'd0;
			end
			endcase
			case (st)
			IDLE:
				if (lc_pend) begin
					lc_pend   <= lc_kick_a && en_post_cb5[5];
					nw <= nw_clamp_r;
					if (s_region_z_r && s_words_nz_r) begin
						valid <= 1'b1;
						st <= LREQ;
						st_idle_r <= 1'b0;
						req_valid_r <= 1'b1;
					end
				end else if (mine) begin
					st <= x_mask[NPHYS-1:0] == {NPHYS{1'b0}} ? BEAT : ACCESS;
					st_idle_r <= 1'b0;
				end
			LREQ: if (req_ready) begin
				st <= LWAIT;
				req_valid_r <= 1'b0;
			end
			LWAIT: if (rsp_valid) begin
				st <= rsp_error ? IDLE : LWR;
				st_idle_r <= rsp_error;
			end
			LWR: begin
				if (wi_last_r) begin
					st <= IDLE;
					st_idle_r <= 1'b1;
				end else if (&lwo) begin
					st <= LREQ;
					req_valid_r <= 1'b1;
				end
			end
			ACCESS: begin
				pval <= lanes[li];
				pli <= li;
				ra_r <= {ridx_hi_sel,
				         ridx_b2[{li_ra2, 1'b0} +: 2],
				         ridx_b1[{li_ra1, 1'b0} +: 2],
				         ridx_b0[{li_ra0, 1'b0} +: 2]};
				if ({{(32-LW){1'b0}}, li} == NPHYS - 1)
					st <= DRAIN;
			end
			DRAIN: st <= DRAIN2;
			DRAIN2: st <= DRAIN3;
			DRAIN3: st <= BEAT;
			BEAT: if (l_ready_b) begin
				st <= IDLE;
				st_idle_r <= 1'b1;
			end
			default: begin
				st <= IDLE;
				st_idle_r <= 1'b1;
			end
			endcase
			if (inv)
				valid <= 1'b0;
		end
	end

	wire b_wd_we_raw = st_lwr_v[7];
	wire [3:0] b_wd_we_b;
	wire [3:0] b_wd_zero_b;
	genvar gbw;
	generate
		for (gbw = 0; gbw < 4; gbw = gbw + 1) begin : g_bwd_we
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_buf_bwd_we (.O(b_wd_we_b[gbw]), .I0(b_wd_we_raw));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_buf_bwd_z  (.O(b_wd_zero_b[gbw]), .I0(scrub_wd || sc_on));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign b_wd_we_b[gbw] = b_wd_we_raw && en_post_cb0[gbw];
			assign b_wd_zero_b[gbw] = (scrub_wd || sc_on) && en_post_cb1[gbw];
`else
			assign b_wd_we_b[gbw] = b_wd_we_raw && en_post_cb0[gbw];
			assign b_wd_zero_b[gbw] = (scrub_wd || sc_on) && en_post_cb1[gbw];
`endif
		end
	endgenerate

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			b_wd_r <= 32'd0;
		end else begin
			if (b_wd_zero_b[0])
				b_wd_r[7:0] <= 8'd0;
			else if (s_lc_dat_we_d)
				b_wd_r[7:0] <= st_wdata[7:0];
			else if (b_wd_we_b[0])
				b_wd_r[7:0] <= lword[7:0];

			if (b_wd_zero_b[1])
				b_wd_r[15:8] <= 8'd0;
			else if (s_lc_dat_we_d)
				b_wd_r[15:8] <= st_wdata[15:8];
			else if (b_wd_we_b[1])
				b_wd_r[15:8] <= lword[15:8];

			if (b_wd_zero_b[2])
				b_wd_r[23:16] <= 8'd0;
			else if (s_lc_dat_we_c)
				b_wd_r[23:16] <= st_wdata[23:16];
			else if (b_wd_we_b[2])
				b_wd_r[23:16] <= lword[23:16];

			if (b_wd_zero_b[3])
				b_wd_r[31:24] <= 8'd0;
			else if (s_lc_dat_we_e)
				b_wd_r[31:24] <= st_wdata[31:24];
			else if (b_wd_we_b[3])
				b_wd_r[31:24] <= lword[31:24];
		end
	end

	wire sc_on_b  = sc_on && en_post_cb5[0];
	wire sc_on_cw = sc_on && en_post_cb5[1];
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			b_we_r  <= 1'b0;
			b_we_b  <= 4'd0;
			cw_we_r <= 1'b0;
			b_wa_r  <= {CW{1'b0}};
			cw_wa_r <= 5'd0;
		end else begin
			if (scrub_ctl) begin
				b_we_r <= 1'b1;
				b_we_b <= 4'hF;
				b_wa_r <= {CW{1'b0}};
			end else if (sc_on_b) begin
				b_we_r <= !sc_done;
				b_we_b <= {4{!sc_done}};
				b_wa_r <= sc_a_next;
			end else if (s_lc_dat_we) begin
				b_we_r <= 1'b1;
				b_we_b <= 4'hF;
				b_wa_r <= lc_off_r;
			end else if (st_lwr_r[2]) begin
				b_we_r <= 1'b1;
				b_we_b <= 4'hF;
				b_wa_r <= wi[CW-1:0];
			end else begin
				b_we_r <= 1'b0;
				b_we_b <= 4'd0;
			end
			if (scrub_ctl) begin
				cw_we_r <= 1'b1;
				cw_wa_r <= 5'd0;
			end else if (sc_on_cw) begin
				cw_we_r <= !sc_done && ({{(32-CW){1'b0}}, sc_a_next} < 32);
				cw_wa_r <= sc_a_next[4:0];
			end else if (s_lc_dat_we_g) begin
				cw_we_r <= ({{(32-CW){1'b0}}, lc_off_r} < 32);
				cw_wa_r <= lc_off_r[4:0];
			end else if (st_lwr_r[3]) begin
				cw_we_r <= wi < 32;
				cw_wa_r <= wi[4:0];
			end else begin
				cw_we_r <= 1'b0;
			end
		end
	end

	always @(posedge clk) begin
		if (b_we_b[0]) bank[b_wa_r][7:0]   <= b_wd_r[7:0];
		if (b_we_b[1]) bank[b_wa_r][15:8]  <= b_wd_r[15:8];
		if (b_we_b[2]) bank[b_wa_r][23:16] <= b_wd_r[23:16];
		if (b_we_b[3]) bank[b_wa_r][31:24] <= b_wd_r[31:24];
	end

	/* The bank's registered read + dedicated fabric output register (Rule 4). */
	always @(posedge clk) begin
		q <= bank[ra_r];
		q_pipe <= q;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) s_addr_hi <= 32'd0;
		else if (st_we && (st_idx == GHCI_S_LC_ADDR_HI)) s_addr_hi <= st_wdata;
	end

	assign cr_data = crq;
	assign busy = st == LREQ || st == LWAIT || st == LWR || lc_pend || (b_we_r && !sc_on);
	assign req_valid = req_valid_r;
	wire [1:0] cur_stage = warp_stage[rwarp_ws * 2 +: 2];
	wire [63:0] ladr_ext = {ladr_hi, ladr};
	assign req_write = 1'b0;
	assign req_line = ladr_ext[ADDR_W-1:LINE_SHIFT];
	assign req_be = {LINE_BYTES{1'b0}};
	assign req_wdata = {LB{1'b0}};
	assign req_tag = {6'd0, cur_stage};

	assign l_valid = st == BEAT;
	assign l_warp = rwarp;
`ifdef SYNTH_KINTEX7
	genvar glgp;
	generate
		for (glgp = 0; glgp < GRP_W; glgp = glgp + 1) begin : g_lgrp_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lgrp (.I0(rgrp[glgp]), .O(l_grp[glgp]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar glgp;
	generate
		for (glgp = 0; glgp < GRP_W; glgp = glgp + 1) begin : g_lgrp_buf
			assign l_grp[glgp] = rgrp[glgp];
		end
	endgenerate
`else
	assign l_grp = rgrp;
`endif
	assign l_rd = rrd;
	assign l_data = res;
	assign l_lanes = lanes;
	assign l_wr = 1'b1;
	assign l_last = rlast;
	assign l_sbe = rsbe;
	assign l_cls = ATG_CLS_M;

	wire unused_ok = &{1'b0, x_pc, x_b, x_c, x_mask[2*NPHYS-1:NPHYS], x_info, x_uop, imm, x_a,
		rsp_write, rsp_tag, sc_a_co_unused, wr_bo_unused, lc_off_co_unused, (NWARPS != 0), ladr[1:0], s_addr[1:0], cw_we_r, cw_wa_r};
endmodule

`default_nettype wire
