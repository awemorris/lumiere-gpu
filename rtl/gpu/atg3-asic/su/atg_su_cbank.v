/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_cbank: The constant bank: 512 words loaded by LOAD_CONST (DMA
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
 * lwc pipeline (5 stages, 1 lane/cycle on the single-port bank, II = NPHYS):
 *   C0 (input capture / lane issue): latches x_a+imm word indices and metadata,
 *      issues one lane per cycle (li = 0..NPHYS-1) or a 1-cycle zero-mask token.
 *   C1 (BRAM address): registers bank read address ra_r and pipeline metadata.
 *   C2 (BRAM read): registers bank[ra_r] into q.
 *   C3 (BRAM pipe): registers q into q_pipe.
 *   C4 (gather & OUT_Q): gathers lanes into res_acc and pushes completed beats
 *      into a 3-entry FIFO (OUT_Q) driving l_*.
 * Stall / backpressure: inflight_cnt tracks groups from x_valid&&x_ready to
 * l_valid&&l_ready (max 3); x_ready requires IDLE, !lc_pend, !lc_kick, !b_we_r,
 * !sc_on, !scrub, C0 free/last-lane, and inflight_cnt < 3 (no combinational
 * path from l_ready). C1..C3 never stall.
 * Ordering & exclusion: all lwc groups (including zero-mask groups) traverse
 * C1..C3 in strict FIFO order. LOAD_CONST starts only when pipe_empty
 * (inflight_cnt == 0). busy includes !pipe_empty.
 *
 * DMA states: IDLE ->(load)-> LREQ ->(req_ready)-> LWAIT ->(rsp)-> LWR
 * (words of the line) -> LREQ | IDLE.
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
	localparam [1:0] IDLE = 2'd0, LREQ = 2'd1, LWAIT = 2'd2, LWR = 2'd3;

	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] rst_l1_n;
	wire [63:0] rst_l2_p;
	(* keep = "true", equivalent_register_removal = "no" *) reg rst_l2_sc_n;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rst_l1_n <= 5'd0;
		else
			rst_l1_n <= 5'h1F;
	end
	genvar grt;
	generate
		for (grt = 0; grt < 4; grt = grt + 1) begin : g_rst_l2
			(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] rst_l2_p_g;
			always @(posedge clk or negedge rst_l1_n[grt]) begin
				if (!rst_l1_n[grt])
					rst_l2_p_g <= 16'hFFFF;
				else
					rst_l2_p_g <= 16'd0;
			end
			assign rst_l2_p[grt*16 +: 16] = rst_l2_p_g;
		end
	endgenerate
	always @(posedge clk or negedge rst_l1_n[4]) begin
		if (!rst_l1_n[4])
			rst_l2_sc_n <= 1'b0;
		else
			rst_l2_sc_n <= 1'b1;
	end

	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] en_post_cb0_lo, en_post_cb0_hi, en_post_cb1_lo, en_post_cb1_hi, en_post_cb2_lo, en_post_cb2_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] en_post_cb3_lo, en_post_cb3_hi, en_post_cb4_lo, en_post_cb4_hi, en_post_cb5_lo, en_post_cb5_hi;
	wire [15:0] en_post_cb0 = {en_post_cb0_hi, en_post_cb0_lo};
	wire [15:0] en_post_cb1 = {en_post_cb1_hi, en_post_cb1_lo};
	wire [15:0] en_post_cb2 = {en_post_cb2_hi, en_post_cb2_lo};
	wire [15:0] en_post_cb3 = {en_post_cb3_hi, en_post_cb3_lo};
	wire [15:0] en_post_cb4 = {en_post_cb4_hi, en_post_cb4_lo};
	wire [15:0] en_post_cb5 = {en_post_cb5_hi, en_post_cb5_lo};
	always @(posedge clk or posedge rst_l2_p[52]) begin
		if (rst_l2_p[52]) en_post_cb0_lo <= 8'd0;
		else              en_post_cb0_lo <= 8'hFF;
	end
	always @(posedge clk or posedge rst_l2_p[53]) begin
		if (rst_l2_p[53]) en_post_cb0_hi <= 8'd0;
		else              en_post_cb0_hi <= 8'hFF;
	end
	always @(posedge clk or posedge rst_l2_p[54]) begin
		if (rst_l2_p[54]) en_post_cb1_lo <= 8'd0;
		else              en_post_cb1_lo <= 8'hFF;
	end
	always @(posedge clk or posedge rst_l2_p[55]) begin
		if (rst_l2_p[55]) en_post_cb1_hi <= 8'd0;
		else              en_post_cb1_hi <= 8'hFF;
	end
	always @(posedge clk or posedge rst_l2_p[56]) begin
		if (rst_l2_p[56]) en_post_cb2_lo <= 8'd0;
		else              en_post_cb2_lo <= 8'hFF;
	end
	always @(posedge clk or posedge rst_l2_p[57]) begin
		if (rst_l2_p[57]) en_post_cb2_hi <= 8'd0;
		else              en_post_cb2_hi <= 8'hFF;
	end
	always @(posedge clk or posedge rst_l2_p[58]) begin
		if (rst_l2_p[58]) en_post_cb3_lo <= 8'd0;
		else              en_post_cb3_lo <= 8'hFF;
	end
	always @(posedge clk or posedge rst_l2_p[59]) begin
		if (rst_l2_p[59]) en_post_cb3_hi <= 8'd0;
		else              en_post_cb3_hi <= 8'hFF;
	end
	always @(posedge clk or posedge rst_l2_p[60]) begin
		if (rst_l2_p[60]) en_post_cb4_lo <= 8'd0;
		else              en_post_cb4_lo <= 8'hFF;
	end
	always @(posedge clk or posedge rst_l2_p[61]) begin
		if (rst_l2_p[61]) en_post_cb4_hi <= 8'd0;
		else              en_post_cb4_hi <= 8'hFF;
	end
	always @(posedge clk or posedge rst_l2_p[62]) begin
		if (rst_l2_p[62]) en_post_cb5_lo <= 8'd0;
		else              en_post_cb5_lo <= 8'hFF;
	end
	always @(posedge clk or posedge rst_l2_p[63]) begin
		if (rst_l2_p[63]) en_post_cb5_hi <= 8'd0;
		else              en_post_cb5_hi <= 8'hFF;
	end
	reg [31:0] bank [0:CONST_WORDS-1];
	(* max_fanout = 12 *) reg [1:0] st;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] st_sh, st_sh2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] st_lwait_g, lc_pend_r, lc_pend_s;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] st_idle_v, st_lwr_v, st_lwr_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [LB/8-1:0] st_lwait_rep;
	(* keep = "true", equivalent_register_removal = "no" *) reg lc_pend_d;
	reg req_valid_r;
	(* max_fanout = 12 *) reg valid, lc_pend;
	reg [15:0] s_region_lo, s_region_hi, s_addr_lo, s_addr_hi_w, s_words_lo, s_words_hi;
	reg [7:0]  s_addr_hi_b0, s_addr_hi_b1, s_addr_hi_b2, s_addr_hi_b3;
	wire [31:0] s_region  = {s_region_hi, s_region_lo};
	wire [31:0] s_addr    = {s_addr_hi_w, s_addr_lo};
	wire [31:0] s_addr_hi = {s_addr_hi_b3, s_addr_hi_b2, s_addr_hi_b1, s_addr_hi_b0};
	wire [31:0] s_words   = {s_words_hi, s_words_lo};
	(* keep = "true", equivalent_register_removal = "no" *) reg [WW-1:0] s_addr_w0, s_addr_w1, s_addr_w2;
	reg [1:0] cur_stage_r;
	reg s_region_z_r, s_words_nz_r;
	reg [CW:0] nw_clamp_r;
	reg nw_clamp_eq1_r;
	/* Load. */
	(* max_fanout = 12 *) reg [31:0] ladr, ladr_hi;	/* byte address of the next word */
	(* keep = "true", equivalent_register_removal = "no" *) reg [32*WW-1:0] lwo_bits;
	(* max_fanout = 12 *) reg [CW:0] wi, nw;	/* next word, words */
	reg [CW:0] wi_rem;
	reg wi_last_r, wi_lt32_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg wi_last_r0, wi_last_r1, wi_last_r2;
	wire [LB-1:0] lbuf;
	/* lwc pipeline (C0 -> C1 -> C2 -> C3 -> C4/OUT_Q). */
	wire [NPHYS*2-1:0] ridx_b0, ridx_b1, ridx_b2;
	wire [NPHYS-1:0] ridx_hi [0:CW-7];
	wire [CW-7:0] ridx_hi_sel;
	reg c0_v, c0_zero_mask;
	reg [NPHYS-1:0] c0_lanes;
	reg [6:0] c0_rd;
	(* dont_touch = "true" *)
	reg [WARP_W-1:0] c0_warp;
	(* dont_touch = "true" *)
	reg [WARP_W-1:0] rwarp_ws;
	(* dont_touch = "true" *)
	reg [GRP_W-1:0] c0_grp;
	reg c0_last;
	(* dont_touch = "true" *)
	reg [SBE_W:0] c0_sbe;
	(* shreg_extract = "no", max_fanout = 12 *) reg [LW-1:0] li;
	(* keep = "true", equivalent_register_removal = "no" *) reg [LW-1:0] li_ra0, li_ra1, li_ra2, li_ra3;
	reg p1_v, p1_lane_en, p1_end, p1_zero;
	reg [LW-1:0] p1_li;
	reg [NPHYS-1:0] p1_lanes;
	reg [6:0] p1_rd;
	reg [WARP_W-1:0] p1_warp;
	reg [GRP_W-1:0] p1_grp;
	reg p1_last;
	reg [SBE_W:0] p1_sbe;
	reg p2_v, p2_lane_en, p2_end, p2_zero;
	reg [LW-1:0] p2_li;
	reg [NPHYS-1:0] p2_lanes;
	reg [6:0] p2_rd;
	reg [WARP_W-1:0] p2_warp;
	reg [GRP_W-1:0] p2_grp;
	reg p2_last;
	reg [SBE_W:0] p2_sbe;
	reg p3_v, p3_lane_en, p3_end, p3_zero;
	reg [LW-1:0] p3_li;
	reg [NPHYS-1:0] p3_lanes;
	reg [6:0] p3_rd;
	reg [WARP_W-1:0] p3_warp;
	reg [GRP_W-1:0] p3_grp;
	reg p3_last;
	reg [SBE_W:0] p3_sbe;
	reg [DW-1:0] res_acc;
	reg valid_res_r;
	reg [DW-1:0] out_data [0:2];
	reg [NPHYS-1:0] out_lanes [0:2];
	reg [6:0] out_rd [0:2];
	reg [WARP_W-1:0] out_warp [0:2];
	reg [GRP_W-1:0] out_grp [0:2];
	reg [2:0] out_last;
	reg [SBE_W:0] out_sbe [0:2];
	reg [1:0] out_wr_ptr, out_rd_ptr, out_cnt;
	reg [1:0] inflight_cnt;
	reg x_ready_int_r;
	(* dont_touch = "true" *)
	reg [CW-1:0] ra_r;
	reg [31:0] q;
	(* dont_touch = "true" *)
	reg [31:0] q_pipe;
	wire [95:0] crq;
	reg b_we_r, cw_we_r, st_idle_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] b_we_b;
	(* dont_touch = "true" *)
	reg [CW-1:0] b_wa_r;
	reg [4:0] cw_wa_r;
	reg [7:0] b_wd_r_0, b_wd_r_1, b_wd_r_2, b_wd_r_3;
	wire [31:0] b_wd_r = {b_wd_r_3, b_wd_r_2, b_wd_r_1, b_wd_r_0};

	wire pipe_empty = (inflight_cnt == 2'd0);
	wire c0_last_lane = c0_zero_mask || ({{(32-LW){1'b0}}, li} == NPHYS - 1);
	wire c0_can_accept = !c0_v || c0_last_lane;
	wire credit_ok = (inflight_cnt != 2'd3);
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
	assign x_ready = x_ready_int_r && !lc_kick && !scrub;
	wire lwc_accept = x_valid && (x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_CBANK) && x_ready;
	wire out_push = p3_v && p3_end;
	wire out_pop = (out_cnt != 2'd0) && l_ready;
	wire [1:0] out_wr_next = (out_wr_ptr == 2'd2) ? 2'd0 : (out_wr_ptr + 2'd1);
	wire [1:0] out_rd_next = (out_rd_ptr == 2'd2) ? 2'd0 : (out_rd_ptr + 2'd1);

	wire sc_on_raw, sc_on_busy, sc_on;
	wire [CW-1:0] sc_a;
	wire scrub_sc, scrub_ctl, scrub_wd;
	assign scrub_sc   = scrub;
	assign scrub_ctl  = scrub;
	assign scrub_wd   = scrub;
	assign sc_on_busy = sc_on_raw;
	assign sc_on      = sc_on_raw;

	atg_su_scrub #(.DEPTH(CONST_WORDS), .AW(CW)) sc (
		.clk(clk), .rst_n(rst_l2_sc_n), .start(scrub_sc), .on(sc_on_raw), .a(sc_a)
	);

	wire [CW-1:0] sc_a_next;
	wire sc_a_co_unused;
	am_add #(.W(CW)) u_sc_a_next (.a(sc_a), .b({CW{1'b0}}), .ci(1'b1), .s(sc_a_next), .co(sc_a_co_unused));

	assign scrub_busy = sc_on_busy;
	wire s_lc_off_we = st_we && (st_idx == GHCI_S_LC_OFFSET);
	wire s_lc_dat_we = st_we && (st_idx == GHCI_S_LC_DATA);
	wire s_lc_dat_we_b0 = s_lc_dat_we && en_post_cb4[8];
	wire s_lc_dat_we_b1 = s_lc_dat_we && en_post_cb4[9];
	wire s_lc_dat_we_b2 = s_lc_dat_we && en_post_cb4[10];
	wire s_lc_dat_we_b3 = s_lc_dat_we && en_post_cb4[11];
	reg [CW-1:0] lc_off_r;
	wire [CW-1:0] lc_off_next;
	wire lc_off_co_unused;
	am_add #(.W(CW)) u_lc_off_next (.a(lc_off_r), .b({CW{1'b0}}), .ci(1'b1), .s(lc_off_next), .co(lc_off_co_unused));
	wire sc_done = ({{(32-CW){1'b0}}, sc_a} == CONST_WORDS - 1);
	wire sc_lt31 = !(|sc_a[CW-1:5]) && !(&sc_a[4:0]);
	wire cw_we_next = scrub_ctl ? 1'b1 : sc_on ? sc_lt31 :
		s_lc_dat_we ? ({{(32-CW){1'b0}}, lc_off_r} < 32) :
		(st == LWR) ? wi_lt32_r : 1'b0;
	wire [4:0] cw_wa_next = scrub_ctl ? 5'd0 : sc_on ? sc_a_next[4:0] :
		s_lc_dat_we ? lc_off_r[4:0] : wi[4:0];
	wire valid_next = inv ? 1'b0 :
		(s_lc_dat_we || (st == IDLE && lc_pend && pipe_empty && s_region_z_r && s_words_nz_r)) ? 1'b1 : valid;

	/* Sliced distributed RAM cw (8 x 4-bit slices) so each address/WE net drives <= 12 RAM primitives */
	wire [14:0] cr_idx_g [0:3];
	genvar gcg, gcb;
	generate
		for (gcg = 0; gcg < 4; gcg = gcg + 1) begin : g_cr_grp
			for (gcb = 0; gcb < 15; gcb = gcb + 1) begin : g_cr_bit
				assign cr_idx_g[gcg][gcb] = cr_idx[gcb];
			end
		end
	endgenerate

	wire [31:0] cw_r0, cw_r1, cw_r2;
	genvar gcs, gcl, gch;
	generate
	for (gcs = 0; gcs < 8; gcs = gcs + 1) begin : g_cw_sl
		(* ram_style = "distributed" *) reg [3:0] cw_mem [0:31];
		(* dont_touch = "true" *)
		reg cw_we_sl_r;
		(* dont_touch = "true" *)
		reg [4:0] cw_wa_sl_r;
		wire [4:0] cw_wa_sl_buf;
		assign cw_wa_sl_buf = cw_wa_sl_r;
		wire [14:0] cr_idx_sl = cr_idx_g[gcs / 2];
		wire [4:0] cr_a0_s = cr_idx_sl[4:0];
		wire [4:0] cr_a1_s = cr_idx_sl[9:5];
		wire [4:0] cr_a2_s = cr_idx_sl[14:10];
		wire cw_wa_ce_raw = (scrub || sc_on || s_lc_dat_we || st == LWR);
		wire cw_wa_ce_s;
		assign cw_wa_ce_s = cw_wa_ce_raw;
		always @(posedge clk or posedge rst_l2_p[gcs]) begin
			if (rst_l2_p[gcs]) begin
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
	wire [7:0] ladr_lo0_next, ladr_hi0_next, ladr_hi1_next;
	wire [5:0] ladr_lo1_next;
	wire la_lo0_co_u, la_lo1_co_u, la_hi0_co_u, la_hi1_co;
	am_add #(.W(8)) u_ladr_lo0 (.a(ladr[9:2]),   .b(8'd0), .ci(1'b1), .s(ladr_lo0_next), .co(la_lo0_co_u));
	am_add #(.W(6)) u_ladr_lo1 (.a(ladr[15:10]), .b(6'd0), .ci(1'b1), .s(ladr_lo1_next), .co(la_lo1_co_u));
	am_add #(.W(8)) u_ladr_hi0 (.a(ladr[23:16]), .b(8'd0), .ci(1'b1), .s(ladr_hi0_next), .co(la_hi0_co_u));
	am_add #(.W(8)) u_ladr_hi1 (.a(ladr[31:24]), .b(8'd0), .ci(1'b1), .s(ladr_hi1_next), .co(la_hi1_co));
	wire la_lo0_co = &ladr[9:2];
	wire la_lo_co  = &ladr[15:2];
	wire la_hi0_co = &ladr[23:16];
	assign ladr_next = {
		(la_lo_co && la_hi0_co) ? ladr_hi1_next : ladr[31:24],
		la_lo_co ? ladr_hi0_next : ladr[23:16],
		la_lo0_co ? ladr_lo1_next : ladr[15:10],
		ladr_lo0_next,
		ladr[1:0]
	};
	assign la_co = la_lo_co && la_hi0_co && la_hi1_co;
	wire [WW-1:0] ladr_next_w0, ladr_next_w1, ladr_next_w2;
	wire lw0_co_u, lw1_co_u, lw2_co_u;
	am_add #(.W(WW)) u_ladr_w0 (.a(ladr[2 +: WW]), .b({WW{1'b0}}), .ci(1'b1), .s(ladr_next_w0), .co(lw0_co_u));
	am_add #(.W(WW)) u_ladr_w1 (.a(ladr[2 +: WW]), .b({WW{1'b0}}), .ci(1'b1), .s(ladr_next_w1), .co(lw1_co_u));
	am_add #(.W(WW)) u_ladr_w2 (.a(ladr[2 +: WW]), .b({WW{1'b0}}), .ci(1'b1), .s(ladr_next_w2), .co(lw2_co_u));
	wire [7:0] lh_p1_0, lh_p1_1, lh_p1_2, lh_p1_3;
	wire lh_co0, lh_co1, lh_co2;
	am_add #(.W(8)) u_ladr_hi_0 (.a(ladr_hi[7:0]),   .b(8'd0), .ci(1'b1), .s(lh_p1_0), .co(lh_co0));
	am_add #(.W(8)) u_ladr_hi_1 (.a(ladr_hi[15:8]),  .b(8'd0), .ci(1'b1), .s(lh_p1_1), .co(lh_co1));
	am_add #(.W(8)) u_ladr_hi_2 (.a(ladr_hi[23:16]), .b(8'd0), .ci(1'b1), .s(lh_p1_2), .co(lh_co2));
	am_add #(.W(8)) u_ladr_hi_3 (.a(ladr_hi[31:24]), .b(8'd0), .ci(1'b1), .s(lh_p1_3), .co(la_hi_co_unused));
	assign ladr_hi_p1 = {
		(lh_co0 && lh_co1 && lh_co2) ? lh_p1_3 : ladr_hi[31:24],
		(lh_co0 && lh_co1) ? lh_p1_2 : ladr_hi[23:16],
		lh_co0 ? lh_p1_1 : ladr_hi[15:8],
		lh_p1_0
	};
	am_add #(.W(LW)) u_li (.a(li), .b({LW{1'b0}}), .ci(1'b1), .s(li_next), .co(li_co_unused));
	assign nw_clamp = (s_words > CONST_WORDS) ? CONST_WORDS[CW:0] : s_words[CW:0];

	wire [1:0] inflight_next = (lwc_accept && !out_pop) ? (inflight_cnt + 2'd1) :
	                           (!lwc_accept && out_pop) ? (inflight_cnt - 2'd1) : inflight_cnt;
	wire st_idle_next = (st == IDLE) ? !(lc_pend && pipe_empty && s_region_z_r && s_words_nz_r) :
	                    (st == LWAIT) ? (rsp_valid && rsp_error) :
	                    (st == LWR) ? wi_last_r2 : 1'b0;
	wire lc_pend_next = (st == IDLE && lc_pend && pipe_empty) ? lc_kick : (lc_kick || lc_pend);
	wire sc_on_next = scrub_sc ? 1'b1 : (sc_on && !sc_done);
	wire b_we_next = scrub_ctl ? 1'b1 : sc_on ? !sc_done : (s_lc_dat_we || st_lwr_r[2]);
	wire c0_can_accept_next = lwc_accept ? ((x_mask[NPHYS-1:0] == {NPHYS{1'b0}}) || (NPHYS == 1)) :
	                          (c0_v && !c0_last_lane) ? ({{(32-LW){1'b0}}, li_next} == NPHYS - 1) : 1'b1;
	wire credit_ok_next = (inflight_next != 2'd3);
	wire x_ready_int_next = st_idle_next && !lc_pend_next && !b_we_next && !sc_on_next &&
	                        c0_can_accept_next && credit_ok_next;

	/* Sliced wide registers lbuf, ridx, crq */
	wire lbuf_we_raw = (st == LWAIT) && rsp_valid;
	wire lbuf_we_h0 = lbuf_we_raw, lbuf_we_h1 = lbuf_we_raw;

	generate
	for (gcl = 0; gcl < NPHYS; gcl = gcl + 1) begin : g_cb_res
		(* shreg_extract = "no" *) reg [CW-1:0] ridx_l;
		always @(posedge clk)
			if (lwc_accept)
				ridx_l <= xidx[gcl*CW +: CW];
		assign ridx_b0[gcl*2 +: 2] = ridx_l[1:0];
		assign ridx_b1[gcl*2 +: 2] = ridx_l[3:2];
		assign ridx_b2[gcl*2 +: 2] = ridx_l[5:4];
		for (gch = 0; gch < CW - 6; gch = gch + 1) begin : g_cb_ridx_hi
			assign ridx_hi[gch][gcl] = ridx_l[6 + gch];
		end
	end
	for (gcl = 0; gcl < LB / 8; gcl = gcl + 1) begin : g_cb_lbuf
		(* shreg_extract = "no", dont_touch = "true" *)
		reg [7:0] lbuf_b;
		wire lbuf_we_b = st_lwait_rep[gcl];
		always @(posedge clk)
			if (lbuf_we_b)
				lbuf_b <= rsp_rdata[gcl*8 +: 8];
		assign lbuf[gcl*8 +: 8] = lbuf_b;
	end
	for (gcl = 0; gcl < 6; gcl = gcl + 1) begin : g_cb_crq
		(* shreg_extract = "no", dont_touch = "true" *)
		reg [15:0] crq_s;
		(* dont_touch = "true" *)
		reg valid_crq_s;
		(* dont_touch = "true" *)
		reg crq_rdy_s;
		wire crq_we_s;
		assign crq_we_s = cr_en && crq_rdy_s;
		always @(posedge clk or posedge rst_l2_p[8 + (gcl / 3)]) begin
			if (rst_l2_p[8 + (gcl / 3)]) begin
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
	assign s_reg_we_lo = st_we && (st_idx == GHCI_S_LC_REGION);
	assign s_reg_we_hi = st_we && (st_idx == GHCI_S_LC_REGION);
	wire s_adr_we_lo, s_adr_we_hi0, s_adr_we_hi1, s_wrd_we_lo0, s_wrd_we_lo1, s_wrd_we_hi;
	wire [3:0] ladr_we_b;
	assign s_adr_we_lo  = st_we && (st_idx == GHCI_S_LC_ADDR);
	assign s_adr_we_hi0 = st_we && (st_idx == GHCI_S_LC_ADDR);
	assign s_adr_we_hi1 = st_we && (st_idx == GHCI_S_LC_ADDR);
	assign s_wrd_we_lo0 = st_we && (st_idx == GHCI_S_LC_WORDS);
	assign s_wrd_we_lo1 = st_we && (st_idx == GHCI_S_LC_WORDS);
	assign s_wrd_we_hi  = st_we && (st_idx == GHCI_S_LC_WORDS);
	assign ladr_we_b    = {
		((st_idle_v[3] && lc_pend_r[3] && pipe_empty) || st_lwr_v[3]) && en_post_cb2[7],
		((st_idle_v[2] && lc_pend_r[2] && pipe_empty) || st_lwr_v[2]) && en_post_cb2[6],
		((st_idle_v[1] && lc_pend_r[1] && pipe_empty) || st_lwr_v[1]) && en_post_cb2[5],
		((st_idle_v[0] && lc_pend_r[0] && pipe_empty) || st_lwr_v[0]) && en_post_cb2[4]
	};
	wire [31:0] ladr_mux_r = {
		st_idle_v[3] ? s_addr[31:24] : ladr_next[31:24],
		st_idle_v[2] ? s_addr[23:16] : ladr_next[23:16],
		st_idle_v[1] ? s_addr[15:8]  : ladr_next[15:8],
		st_idle_v[0] ? {s_addr[7:2], 2'b00} : ladr_next[7:0]
	};
	wire [WW-1:0] ladr_mux_w0 = st_idle_v[4] ? s_addr_w0 : ladr_next_w0;
	wire [WW-1:0] ladr_mux_w1 = st_idle_v[5] ? s_addr_w1 : ladr_next_w1;
	wire [WW-1:0] ladr_mux_w2 = st_idle_v[6] ? s_addr_w2 : ladr_next_w2;
	wire [7:0] ladr_we_w;
	genvar glwe;
	generate
		for (glwe = 0; glwe < 8; glwe = glwe + 1) begin : g_lwe_w
			if (glwe < 3) begin : g_lw0
				assign ladr_we_w[glwe] = ((st_idle_v[4] && lc_pend_d && pipe_empty) || st_lwr_v[4]) && en_post_cb0[8 + glwe];
			end else if (glwe < 6) begin : g_lw1
				assign ladr_we_w[glwe] = ((st_idle_v[5] && lc_pend_d && pipe_empty) || st_lwr_v[5]) && en_post_cb0[8 + glwe];
			end else begin : g_lw2
				assign ladr_we_w[glwe] = ((st_idle_v[6] && lc_pend_d && pipe_empty) || st_lwr_v[6]) && en_post_cb0[8 + glwe];
			end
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

	wire [31:0] p3_word_eff = (p3_lane_en && valid_res_r) ? q_pipe : 32'd0;
	wire [DW-1:0] out_push_data;
	genvar gop;
	generate
		for (gop = 0; gop < NPHYS; gop = gop + 1) begin : g_out_push_d
			if (gop == NPHYS - 1) begin : g_last_w
				assign out_push_data[gop*32 +: 32] = p3_zero ? 32'd0 : p3_word_eff;
			end else begin : g_prev_w
				assign out_push_data[gop*32 +: 32] = p3_zero ? 32'd0 : res_acc[gop*32 +: 32];
			end
		end
	endgenerate

	integer kcb;
	always @(posedge clk or posedge rst_l2_p[10]) begin
		if (rst_l2_p[10]) begin
			st <= IDLE;
			st_sh <= IDLE;
			st_sh2 <= IDLE;
		end else begin
			case (st_sh)
			IDLE:
				if (lc_pend_r[0] && pipe_empty) begin
					if (s_region_z_r && s_words_nz_r)
						st_sh <= LREQ;
				end
			LREQ: if (req_ready) st_sh <= LWAIT;
			LWAIT: if (rsp_valid) st_sh <= rsp_error ? IDLE : LWR;
			LWR: begin
				if (wi_last_r0)
					st_sh <= IDLE;
				else if (&lwo)
					st_sh <= LREQ;
			end
			default: st_sh <= IDLE;
			endcase

			case (st_sh2)
			IDLE:
				if (lc_pend_r[1] && pipe_empty) begin
					if (s_region_z_r && s_words_nz_r)
						st_sh2 <= LREQ;
				end
			LREQ: if (req_ready) st_sh2 <= LWAIT;
			LWAIT: if (rsp_valid) st_sh2 <= rsp_error ? IDLE : LWR;
			LWR: begin
				if (wi_last_r1)
					st_sh2 <= IDLE;
				else if (&lwo)
					st_sh2 <= LREQ;
			end
			default: st_sh2 <= IDLE;
			endcase

			case (st)
			IDLE:
				if (lc_pend && pipe_empty) begin
					if (s_region_z_r && s_words_nz_r)
						st <= LREQ;
				end
			LREQ: if (req_ready) st <= LWAIT;
			LWAIT: if (rsp_valid) st <= rsp_error ? IDLE : LWR;
			LWR: begin
				if (wi_last_r2)
					st <= IDLE;
				else if (&lwo)
					st <= LREQ;
			end
			default: st <= IDLE;
			endcase
		end
	end

	always @(posedge clk or posedge rst_l2_p[11]) begin
		if (rst_l2_p[11]) begin
			st_idle_r <= 1'b1;
			st_idle_v <= 8'hFF;
		end else begin
			case (st_sh)
			IDLE:
				if (lc_pend_r[0] && pipe_empty) begin
					if (s_region_z_r && s_words_nz_r) st_idle_v <= 8'd0;
				end
			LWAIT: if (rsp_valid) st_idle_v <= {8{rsp_error}};
			LWR: if (wi_last_r0) st_idle_v <= 8'hFF;
			LREQ: ;
			default: st_idle_v <= 8'hFF;
			endcase

			case (st)
			IDLE:
				if (lc_pend && pipe_empty) begin
					if (s_region_z_r && s_words_nz_r) st_idle_r <= 1'b0;
				end
			LWAIT: if (rsp_valid) st_idle_r <= rsp_error;
			LWR: if (wi_last_r2) st_idle_r <= 1'b1;
			LREQ: ;
			default: st_idle_r <= 1'b1;
			endcase
		end
	end

	always @(posedge clk or posedge rst_l2_p[12]) begin
		if (rst_l2_p[12])
			st_lwr_v <= 8'd0;
		else begin
			case (st_sh)
			LWAIT: if (rsp_valid) st_lwr_v <= {8{!rsp_error}};
			LWR: if (wi_last_r0 || (&lwo)) st_lwr_v <= 8'd0;
			IDLE, LREQ: ;
			default: st_lwr_v <= 8'd0;
			endcase
		end
	end

	always @(posedge clk or posedge rst_l2_p[13]) begin
		if (rst_l2_p[13])
			st_lwr_r <= 8'd0;
		else begin
			case (st_sh2)
			LWAIT: if (rsp_valid) st_lwr_r <= {8{!rsp_error}};
			LWR: if (wi_last_r1 || (&lwo)) st_lwr_r <= 8'd0;
			IDLE, LREQ: ;
			default: st_lwr_r <= 8'd0;
			endcase
		end
	end

	always @(posedge clk or posedge rst_l2_p[14]) begin
		if (rst_l2_p[14]) begin
			st_lwait_g <= 4'd0;
			req_valid_r <= 1'b0;
			valid <= 1'b0;
			valid_res_r <= 1'b0;
			lc_pend <= 1'b0;
			lc_pend_d <= 1'b0;
		end else begin
			valid_res_r <= valid_next;
			if (s_lc_dat_we) valid <= 1'b1;
			if (lc_kick) begin
				lc_pend <= 1'b1;
				lc_pend_d <= 1'b1;
			end
			case (st_sh)
			IDLE: if (lc_pend_r[0] && pipe_empty) lc_pend_d <= lc_kick && en_post_cb5[2];
			LREQ: if (req_ready) st_lwait_g <= 4'hF;
			LWAIT: if (rsp_valid) st_lwait_g <= 4'd0;
			default: ;
			endcase
			case (st)
			IDLE: if (lc_pend && pipe_empty) begin
				lc_pend <= lc_kick && en_post_cb5[5];
				if (s_region_z_r && s_words_nz_r) begin
					valid <= 1'b1;
					req_valid_r <= 1'b1;
				end
			end
			LREQ: if (req_ready) req_valid_r <= 1'b0;
			LWR: if (!wi_last_r2 && (&lwo)) req_valid_r <= 1'b1;
			default: if (st != LWAIT) req_valid_r <= 1'b0;
			endcase
			if (inv) valid <= 1'b0;
		end
	end

	always @(posedge clk or posedge rst_l2_p[17]) begin
		if (rst_l2_p[17]) begin
			lc_pend_r <= 4'd0;
			lc_pend_s <= 4'd0;
		end else begin
			if (lc_kick && en_post_cb5[2])
				lc_pend_r <= 4'hF;
			else if (st_sh == IDLE && lc_pend_r[0] && pipe_empty)
				lc_pend_r <= {4{lc_kick && en_post_cb5[2]}};
			if (lc_kick && en_post_cb5[3])
				lc_pend_s <= 4'hF;
			else if (st_sh == IDLE && lc_pend_r[0] && pipe_empty)
				lc_pend_s <= {4{lc_kick && en_post_cb5[3]}};
		end
	end

	always @(posedge clk or posedge rst_l2_p[18]) begin
		if (rst_l2_p[18])
			st_lwait_rep <= {(LB/8){1'b0}};
		else begin
			for (kcb = 0; kcb < LB / 8; kcb = kcb + 1)
				st_lwait_rep[kcb] <= st_lwait_g[(kcb * 4) / LINE_BYTES];
		end
	end

	/* lwc 5-stage pipeline (C0 -> C1 -> C2 -> C3 -> C4/OUT_Q) */
	always @(posedge clk or posedge rst_l2_p[19]) begin
		if (rst_l2_p[19]) begin
			c0_v <= 1'b0;
			c0_zero_mask <= 1'b0;
			c0_lanes <= {NPHYS{1'b0}};
			c0_rd <= 7'd0;
			c0_warp <= {WARP_W{1'b0}};
			rwarp_ws <= {WARP_W{1'b0}};
			c0_grp <= {GRP_W{1'b0}};
			c0_last <= 1'b0;
			c0_sbe <= {(SBE_W+1){1'b0}};
			li <= {LW{1'b0}};
			li_ra0 <= {LW{1'b0}};
			li_ra1 <= {LW{1'b0}};
			li_ra2 <= {LW{1'b0}};
			li_ra3 <= {LW{1'b0}};
			ra_r <= {CW{1'b0}};
			p1_v <= 1'b0; p1_lane_en <= 1'b0; p1_end <= 1'b0; p1_zero <= 1'b0;
			p1_li <= {LW{1'b0}}; p1_lanes <= {NPHYS{1'b0}}; p1_rd <= 7'd0;
			p1_warp <= {WARP_W{1'b0}}; p1_grp <= {GRP_W{1'b0}}; p1_last <= 1'b0; p1_sbe <= {(SBE_W+1){1'b0}};
			p2_v <= 1'b0; p2_lane_en <= 1'b0; p2_end <= 1'b0; p2_zero <= 1'b0;
			p2_li <= {LW{1'b0}}; p2_lanes <= {NPHYS{1'b0}}; p2_rd <= 7'd0;
			p2_warp <= {WARP_W{1'b0}}; p2_grp <= {GRP_W{1'b0}}; p2_last <= 1'b0; p2_sbe <= {(SBE_W+1){1'b0}};
			p3_v <= 1'b0; p3_lane_en <= 1'b0; p3_end <= 1'b0; p3_zero <= 1'b0;
			p3_li <= {LW{1'b0}}; p3_lanes <= {NPHYS{1'b0}}; p3_rd <= 7'd0;
			p3_warp <= {WARP_W{1'b0}}; p3_grp <= {GRP_W{1'b0}}; p3_last <= 1'b0; p3_sbe <= {(SBE_W+1){1'b0}};
			res_acc <= {DW{1'b0}};
			out_wr_ptr <= 2'd0;
			out_rd_ptr <= 2'd0;
			out_cnt <= 2'd0;
			inflight_cnt <= 2'd0;
			x_ready_int_r <= 1'b1;
			out_last <= 3'd0;
			for (kcb = 0; kcb < 3; kcb = kcb + 1) begin
				out_data[kcb] <= {DW{1'b0}};
				out_lanes[kcb] <= {NPHYS{1'b0}};
				out_rd[kcb] <= 7'd0;
				out_warp[kcb] <= {WARP_W{1'b0}};
				out_grp[kcb] <= {GRP_W{1'b0}};
				out_sbe[kcb] <= {(SBE_W+1){1'b0}};
			end
		end else begin
			p1_v <= c0_v;
			if (c0_v) begin
				p1_lane_en <= !c0_zero_mask && c0_lanes[li];
				p1_li      <= li;
				p1_end     <= c0_last_lane;
				p1_zero    <= c0_zero_mask;
				p1_lanes   <= c0_lanes;
				p1_rd      <= c0_rd;
				p1_warp    <= c0_warp;
				p1_grp     <= c0_grp;
				p1_last    <= c0_last;
				p1_sbe     <= c0_sbe;
				if (!c0_zero_mask) begin
					ra_r <= {ridx_hi_sel,
					         ridx_b2[{li_ra2, 1'b0} +: 2],
					         ridx_b1[{li_ra1, 1'b0} +: 2],
					         ridx_b0[{li_ra0, 1'b0} +: 2]};
				end
			end else begin
				p1_lane_en <= 1'b0;
				p1_end     <= 1'b0;
				p1_zero    <= 1'b0;
			end

			if (lwc_accept) begin
				c0_v         <= 1'b1;
				c0_zero_mask <= (x_mask[NPHYS-1:0] == {NPHYS{1'b0}});
				c0_lanes     <= x_mask[NPHYS-1:0];
				c0_rd        <= x_uop[ATG_UOP_RD +: 7];
				c0_warp      <= x_warp;
				rwarp_ws     <= x_warp;
				c0_grp       <= x_grp;
				c0_last      <= x_last;
				c0_sbe       <= x_sbe;
				li           <= {LW{1'b0}};
				li_ra0       <= {LW{1'b0}};
				li_ra1       <= {LW{1'b0}};
				li_ra2       <= {LW{1'b0}};
				li_ra3       <= {LW{1'b0}};
			end else if (c0_v) begin
				if (c0_last_lane) begin
					c0_v <= 1'b0;
				end else begin
					li     <= li_next;
					li_ra0 <= li_next;
					li_ra1 <= li_next;
					li_ra2 <= li_next;
					li_ra3 <= li_next;
				end
			end

			p2_v       <= p1_v;
			p2_lane_en <= p1_lane_en;
			p2_li      <= p1_li;
			p2_end     <= p1_end;
			p2_zero    <= p1_zero;
			if (p1_v) begin
				p2_lanes <= p1_lanes;
				p2_rd    <= p1_rd;
				p2_warp  <= p1_warp;
				p2_grp   <= p1_grp;
				p2_last  <= p1_last;
				p2_sbe   <= p1_sbe;
			end

			p3_v       <= p2_v;
			p3_lane_en <= p2_lane_en;
			p3_li      <= p2_li;
			p3_end     <= p2_end;
			p3_zero    <= p2_zero;
			if (p2_v) begin
				p3_lanes <= p2_lanes;
				p3_rd    <= p2_rd;
				p3_warp  <= p2_warp;
				p3_grp   <= p2_grp;
				p3_last  <= p2_last;
				p3_sbe   <= p2_sbe;
			end

			if (p3_v && !p3_zero && !p3_end) begin
				res_acc[p3_li*32 +: 32] <= p3_word_eff;
			end
			if (out_push) begin
				out_data[out_wr_ptr]  <= out_push_data;
				out_lanes[out_wr_ptr] <= p3_lanes;
				out_rd[out_wr_ptr]    <= p3_rd;
				out_warp[out_wr_ptr]  <= p3_warp;
				out_grp[out_wr_ptr]   <= p3_grp;
				out_last[out_wr_ptr]  <= p3_last;
				out_sbe[out_wr_ptr]   <= p3_sbe;
				out_wr_ptr            <= out_wr_next;
			end
			if (out_pop)
				out_rd_ptr <= out_rd_next;
			if (out_push && !out_pop)
				out_cnt <= out_cnt + 2'd1;
			else if (!out_push && out_pop)
				out_cnt <= out_cnt - 2'd1;
			if (lwc_accept && !out_pop)
				inflight_cnt <= inflight_cnt + 2'd1;
			else if (!lwc_accept && out_pop)
				inflight_cnt <= inflight_cnt - 2'd1;
			x_ready_int_r <= x_ready_int_next;
		end
	end

	always @(posedge clk or posedge rst_l2_p[23]) begin
		if (rst_l2_p[23]) s_region_lo <= 16'd0;
		else if (s_reg_we_lo) s_region_lo <= st_wdata[15:0];
	end
	always @(posedge clk or posedge rst_l2_p[24]) begin
		if (rst_l2_p[24]) s_region_hi <= 16'd0;
		else if (s_reg_we_hi) s_region_hi <= st_wdata[31:16];
	end
	always @(posedge clk or posedge rst_l2_p[25]) begin
		if (rst_l2_p[25]) s_addr_lo <= 16'd0;
		else if (s_adr_we_lo) s_addr_lo <= st_wdata[15:0];
	end
	always @(posedge clk or posedge rst_l2_p[26]) begin
		if (rst_l2_p[26]) s_addr_hi_w <= 16'd0;
		else begin
			if (s_adr_we_hi0) s_addr_hi_w[7:0]  <= st_wdata[23:16];
			if (s_adr_we_hi1) s_addr_hi_w[15:8] <= st_wdata[31:24];
		end
	end
	always @(posedge clk or posedge rst_l2_p[27]) begin
		if (rst_l2_p[27]) s_words_lo <= 16'd0;
		else begin
			if (s_wrd_we_lo0) s_words_lo[7:0]  <= st_wdata[7:0];
			if (s_wrd_we_lo1) s_words_lo[15:8] <= st_wdata[15:8];
		end
	end
	always @(posedge clk or posedge rst_l2_p[28]) begin
		if (rst_l2_p[28]) s_words_hi <= 16'd0;
		else if (s_wrd_we_hi) s_words_hi <= st_wdata[31:16];
	end
	always @(posedge clk or posedge rst_l2_p[29]) begin
		if (rst_l2_p[29]) begin
			s_region_z_r <= 1'b1;
			s_words_nz_r <= 1'b0;
			lc_off_r <= {CW{1'b0}};
		end else begin
			s_region_z_r <= (s_region == 32'd0);
			s_words_nz_r <= (s_words != 32'd0);
			if (s_lc_off_we) lc_off_r <= st_wdata[CW-1:0];
			else if (s_lc_dat_we) lc_off_r <= lc_off_next;
		end
	end
	always @(posedge clk or posedge rst_l2_p[30]) begin
		if (rst_l2_p[30]) begin
			nw_clamp_r <= {(CW+1){1'b0}};
			nw_clamp_eq1_r <= 1'b0;
		end else begin
			nw_clamp_r <= nw_clamp;
			nw_clamp_eq1_r <= (nw_clamp == {{CW{1'b0}}, 1'b1});
		end
	end
	always @(posedge clk or posedge rst_l2_p[34]) begin
		if (rst_l2_p[34])
			wi <= {(CW+1){1'b0}};
		else if (st_idle_v[7] && lc_pend_s[0] && pipe_empty)
			wi <= {(CW+1){1'b0}};
		else if (st_lwr_r[0])
			wi <= wi_next;
	end
	always @(posedge clk or posedge rst_l2_p[35]) begin
		if (rst_l2_p[35])
			nw <= {(CW+1){1'b0}};
		else if (st == IDLE && lc_pend && pipe_empty)
			nw <= nw_clamp_r;
	end
	always @(posedge clk or posedge rst_l2_p[36]) begin
		if (rst_l2_p[36])
			wi_rem <= {(CW+1){1'b0}};
		else begin
			if (st_idle_v[7] && lc_pend_s[1] && pipe_empty)
				wi_rem[6:0] <= nw_clamp_r[6:0];
			else if (st_lwr_r[1])
				wi_rem[6:0] <= wi_rem_next[6:0];
			if (st_idle_v[7] && lc_pend_s[2] && pipe_empty)
				wi_rem[CW:7] <= nw_clamp_r[CW:7];
			else if (st_lwr_r[4])
				wi_rem[CW:7] <= wi_rem_next[CW:7];
		end
	end
	always @(posedge clk or posedge rst_l2_p[37]) begin
		if (rst_l2_p[37]) begin
			wi_last_r <= 1'b0;
			wi_last_r0 <= 1'b0;
			wi_last_r1 <= 1'b0;
			wi_last_r2 <= 1'b0;
			wi_lt32_r <= 1'b1;
		end else begin
			if (st_idle_v[7] && lc_pend_s[2] && pipe_empty) begin
				wi_last_r  <= nw_clamp_eq1_r;
				wi_last_r0 <= nw_clamp_eq1_r;
				wi_last_r1 <= nw_clamp_eq1_r;
				wi_last_r2 <= nw_clamp_eq1_r;
			end else if (st_lwr_r[4]) begin
				wi_last_r  <= (wi_rem == {{(CW-1){1'b0}}, 2'd2});
				wi_last_r0 <= (wi_rem == {{(CW-1){1'b0}}, 2'd2});
				wi_last_r1 <= (wi_rem == {{(CW-1){1'b0}}, 2'd2});
				wi_last_r2 <= (wi_rem == {{(CW-1){1'b0}}, 2'd2});
			end
			if (st_idle_v[7] && lc_pend_s[3] && pipe_empty)
				wi_lt32_r <= 1'b1;
			else if (st_lwr_r[5])
				wi_lt32_r <= (wi[CW:5] == {(CW-4){1'b0}}) && (wi[4:0] != 5'h1F);
		end
	end
	always @(posedge clk or posedge rst_l2_p[39]) begin
		if (rst_l2_p[39]) begin
			s_addr_w0 <= {WW{1'b0}};
			s_addr_w1 <= {WW{1'b0}};
		end else if (s_adr_we_lo) begin
			s_addr_w0 <= st_wdata[2 +: WW];
			s_addr_w1 <= st_wdata[2 +: WW];
		end
	end
	always @(posedge clk or posedge rst_l2_p[40]) begin
		if (rst_l2_p[40])
			s_addr_w2 <= {WW{1'b0}};
		else if (s_adr_we_lo)
			s_addr_w2 <= st_wdata[2 +: WW];
	end

	wire b_wd_we_raw = st_lwr_v[7];
	wire [3:0] b_wd_we_b;
	wire [3:0] b_wd_zero_b;
	genvar gbw;
	generate
		for (gbw = 0; gbw < 4; gbw = gbw + 1) begin : g_bwd_we
			assign b_wd_we_b[gbw] = b_wd_we_raw && en_post_cb0[gbw];
			assign b_wd_zero_b[gbw] = (scrub_wd || sc_on) && en_post_cb1[gbw];
		end
	endgenerate

	always @(posedge clk or posedge rst_l2_p[41]) begin
		if (rst_l2_p[41]) b_wd_r_0 <= 8'd0;
		else if (b_wd_zero_b[0]) b_wd_r_0 <= 8'd0;
		else if (s_lc_dat_we_b0) b_wd_r_0 <= st_wdata[7:0];
		else if (b_wd_we_b[0])   b_wd_r_0 <= lword[7:0];
	end
	always @(posedge clk or posedge rst_l2_p[42]) begin
		if (rst_l2_p[42]) b_wd_r_1 <= 8'd0;
		else if (b_wd_zero_b[1]) b_wd_r_1 <= 8'd0;
		else if (s_lc_dat_we_b1) b_wd_r_1 <= st_wdata[15:8];
		else if (b_wd_we_b[1])   b_wd_r_1 <= lword[15:8];
	end
	always @(posedge clk or posedge rst_l2_p[43]) begin
		if (rst_l2_p[43]) b_wd_r_2 <= 8'd0;
		else if (b_wd_zero_b[2]) b_wd_r_2 <= 8'd0;
		else if (s_lc_dat_we_b2) b_wd_r_2 <= st_wdata[23:16];
		else if (b_wd_we_b[2])   b_wd_r_2 <= lword[23:16];
	end
	always @(posedge clk or posedge rst_l2_p[44]) begin
		if (rst_l2_p[44]) b_wd_r_3 <= 8'd0;
		else if (b_wd_zero_b[3]) b_wd_r_3 <= 8'd0;
		else if (s_lc_dat_we_b3) b_wd_r_3 <= st_wdata[31:24];
		else if (b_wd_we_b[3])   b_wd_r_3 <= lword[31:24];
	end

	wire sc_on_b  = sc_on && en_post_cb5[0];
	wire sc_on_cw = sc_on && en_post_cb5[1];
	always @(posedge clk or posedge rst_l2_p[45]) begin
		if (rst_l2_p[45]) begin
			b_we_r  <= 1'b0;
			b_we_b  <= 4'd0;
			cw_we_r <= 1'b0;
			cw_wa_r <= 5'd0;
		end else begin
			if (scrub_ctl) begin
				b_we_r <= 1'b1;
				b_we_b <= 4'hF;
			end else if (sc_on_b) begin
				b_we_r <= !sc_done;
				b_we_b <= {4{!sc_done}};
			end else if (s_lc_dat_we) begin
				b_we_r <= 1'b1;
				b_we_b <= 4'hF;
			end else if (st_lwr_r[2]) begin
				b_we_r <= 1'b1;
				b_we_b <= 4'hF;
			end else begin
				b_we_r <= 1'b0;
				b_we_b <= 4'd0;
			end
			if (scrub_ctl) begin
				cw_we_r <= 1'b1;
				cw_wa_r <= 5'd0;
			end else if (sc_on_cw) begin
				cw_we_r <= sc_lt31;
				cw_wa_r <= sc_a_next[4:0];
			end else if (s_lc_dat_we) begin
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
	always @(posedge clk or posedge rst_l2_p[46]) begin
		if (rst_l2_p[46])
			b_wa_r <= {CW{1'b0}};
		else if (scrub_ctl)
			b_wa_r <= {CW{1'b0}};
		else if (sc_on_b)
			b_wa_r <= sc_a_next;
		else if (s_lc_dat_we)
			b_wa_r <= lc_off_r;
		else if (st_lwr_r[2])
			b_wa_r <= wi[CW-1:0];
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

	always @(posedge clk or posedge rst_l2_p[47]) begin
		if (rst_l2_p[47]) s_addr_hi_b0 <= 8'd0;
		else if (st_we && (st_idx == GHCI_S_LC_ADDR_HI)) s_addr_hi_b0 <= st_wdata[7:0];
	end
	always @(posedge clk or posedge rst_l2_p[48]) begin
		if (rst_l2_p[48]) s_addr_hi_b1 <= 8'd0;
		else if (st_we && (st_idx == GHCI_S_LC_ADDR_HI)) s_addr_hi_b1 <= st_wdata[15:8];
	end
	always @(posedge clk or posedge rst_l2_p[49]) begin
		if (rst_l2_p[49]) s_addr_hi_b2 <= 8'd0;
		else if (st_we && (st_idx == GHCI_S_LC_ADDR_HI)) s_addr_hi_b2 <= st_wdata[23:16];
	end
	always @(posedge clk or posedge rst_l2_p[50]) begin
		if (rst_l2_p[50]) s_addr_hi_b3 <= 8'd0;
		else if (st_we && (st_idx == GHCI_S_LC_ADDR_HI)) s_addr_hi_b3 <= st_wdata[31:24];
	end
	always @(posedge clk or posedge rst_l2_p[51]) begin
		if (rst_l2_p[51]) cur_stage_r <= 2'd0;
		else cur_stage_r <= warp_stage[rwarp_ws * 2 +: 2];
	end

	assign cr_data = crq;
	assign busy = (st != IDLE) || lc_pend || (b_we_r && !sc_on) || !pipe_empty;
	assign req_valid = req_valid_r;
	wire [63:0] ladr_ext = {ladr_hi, ladr};
	assign req_write = 1'b0;
	assign req_line = ladr_ext[ADDR_W-1:LINE_SHIFT];
	assign req_be = {LINE_BYTES{1'b0}};
	assign req_wdata = {LB{1'b0}};
	assign req_tag = {6'd0, cur_stage_r};

	assign l_valid = (out_cnt != 2'd0);
	assign l_warp = out_warp[out_rd_ptr];
	assign l_grp = out_grp[out_rd_ptr];
	assign l_rd = out_rd[out_rd_ptr];
	assign l_data = out_data[out_rd_ptr];
	assign l_lanes = out_lanes[out_rd_ptr];
	assign l_wr = 1'b1;
	assign l_last = out_last[out_rd_ptr];
	assign l_sbe = out_sbe[out_rd_ptr];
	assign l_cls = ATG_CLS_M;

	wire unused_ok = &{1'b0, x_pc, x_b, x_c, x_mask[2*NPHYS-1:NPHYS], x_info, x_uop, imm, x_a,
		rsp_write, rsp_tag, sc_a_co_unused, wr_bo_unused, lc_off_co_unused, (NWARPS != 0),
		ladr[1:0], ladr_ext, s_addr[1:0], cw_we_r, cw_wa_r, nw, lbuf_we_h0, lbuf_we_h1,
		lc_pend_r[3:2], st_lwr_r[7:6], res_acc[DW-1:(NPHYS-1)*32],
		st_idle_r, c0_can_accept, credit_ok};

`ifndef SYNTHESIS
	always @(posedge clk or posedge rst_l2_p[19]) begin
		if (!rst_l2_p[19]) begin
			if (x_ready_int_r !== (st_idle_r && !lc_pend && !b_we_r && !sc_on && c0_can_accept && credit_ok)) begin
				$display("ERROR [atg_su_cbank]: x_ready_int_r mismatch");
				$fatal(1);
			end
		end
	end
`endif
endmodule

`default_nettype wire
