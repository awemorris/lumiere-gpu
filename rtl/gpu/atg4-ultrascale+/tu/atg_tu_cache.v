/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_cache: 4-way set-associative L1 texture cache (7-stage pipeline).
 *
 * Pipeline stages:
 *   S0 (Issue): captures a quad into Q_TAB (Q_DEPTH=8) and issues 1 unique
 *      cache line/cycle with lane_vec coalescing (ONE_TAP=1) or 1 active
 *      lane/cycle across 4 tag/data ports (ONE_TAP=0). Bypass (ta_ctl[2])
 *      and zero-mask quads mark q_done immediately without entering S1..S6.
 *   S1 (TAG_RD): reads 4-way Tag BRAMs (am_bram_sdp) and vld[set].
 *   S2 (TAG_CMP): compares 4-way tags against s2_tag with vld gating.
 *   S3 (CHECK/MISS): encodes hit way -> Data BRAM raddr, or freezes S0..S3
 *      and runs a single MSHR (M_REQ -> M_WAIT -> M_WRITE [-> M_RETAG]).
 *   S4 (DATA_RD1): reads Data BRAMs (am_bram_sdp) and updates tree-PLRU.
 *   S5 (DATA_RD2): registers BRAM output (q*_reg) and unpack/border controls.
 *   S6 (EXTRACT): extracts 32-bit texels into Q_DATA[qid] and sets q_done
 *      on the final request of the quad.
 *   S7 (OUT_Q): outputs Q_TAB[q_head] / Q_DATA[q_head] in strict FIFO order.
 *
 * Stall / ordering / coherence:
 *   ta_ready requires !q_full and S0 available (no combinational path from
 *   tc_ready). On miss, S0..S3 freeze while S4..S6 drain; M_WRITE updates
 *   Tag/Data/vld/PLRU and S3 hit vectors, and M_RETAG refreshes S2 tags if
 *   S2 is valid. inv clears vld and invalidates in-flight S1..S3 lookups;
 *   sess_abort flushes Q_TAB and S0..S6 while draining any in-flight AMB
 *   response.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

module atg_tu_cache #(
	parameter ADDR_W     = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter TC_BYTES   = 8192,	/* Size in bytes (4 ways) */
	parameter WAYS       = 4,
	parameter NBANKS     = 4,	/* Number of cache banks (1, 2, 4) */
	parameter CTL_W      = 50,
	parameter ONE_TAP    = 0	/* One texel per lane (slot 0 only) */
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	input wire inv,
	output wire cache_busy,
	/* From atg_tu_addr */
	input wire ta_valid,
	output wire ta_ready,
	input wire [511:0] ta_addr,
	input wire [31:0] ta_base_hi,
	input wire [15:0] ta_addr_cy,
	input wire [15:0] ta_tbuf_hi,
	input wire [15:0] ta_bord,
	input wire [127:0] ta_wts,
	input wire [15:0] ta_tag,
	input wire [3:0] ta_mask,
	input wire [CTL_W-1:0] ta_ctl,
	input wire [127:0] ta_value,
	input wire ta_last,
	/* To atg_tu_filter */
	output wire tc_valid,
	input wire tc_ready,
	output wire [511:0] tc_texels,
	output wire [15:0] tc_bord,
	output wire [31:0] tc_lo,
	output wire [127:0] tc_wts,
	output wire [15:0] tc_tag,
	output wire [3:0] tc_mask,
	output wire [CTL_W-1:0] tc_ctl,
	output wire [127:0] tc_value,
	output wire tc_last,
	/* AMB client port */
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
	input wire rsp_error
);
	localparam LB     = LINE_BYTES * 8;
	localparam NL     = TC_BYTES / LINE_BYTES;
	localparam NSETS  = NL / WAYS;
	localparam IW     = $clog2(NSETS);
	localparam TW     = ADDR_W - LINE_SHIFT - IW;
	localparam WW     = LINE_SHIFT - 2;	/* word in the line */
	localparam RAW_AW = IW + 2;
	localparam NS     = LB / 64;
	localparam integer NT   = (ONE_TAP != 0) ? 1 : 4;
	localparam integer HI_W = (ADDR_W > 32) ? (ADDR_W - 32) : 1;

	/* Quad table & output queue depth (power of 2) */
	localparam integer Q_DEPTH = 8;
	localparam integer Q_LOG2  = 3;

	/* MSHR states */
	localparam [2:0] M_IDLE  = 3'd0,
	                 M_REQ   = 3'd1,
	                 M_WAIT  = 3'd2,
	                 M_WRITE = 3'd3,
	                 M_RETAG = 3'd4;

	wire rst_inv = !rst_n;

	/* Tree-PLRU helper functions */
	function [1:0] get_victim;
		input [3:0] v;
		input [2:0] p;
		begin
			if (!v[0]) get_victim = 2'd0;
			else if (!v[1]) get_victim = 2'd1;
			else if (!v[2]) get_victim = 2'd2;
			else if (!v[3]) get_victim = 2'd3;
			else if (!p[0]) get_victim = p[1] ? 2'd1 : 2'd0;
			else get_victim = p[2] ? 2'd3 : 2'd2;
		end
	endfunction

	function [2:0] update_plru;
		input [2:0] p;
		input [1:0] w;
		begin
			case (w)
			2'd0: update_plru = {p[2], 1'b1, 1'b1};
			2'd1: update_plru = {p[2], 1'b0, 1'b1};
			2'd2: update_plru = {1'b1, p[1], 1'b0};
			2'd3: update_plru = {1'b0, p[1], 1'b0};
			default: update_plru = p;
			endcase
		end
	endfunction

	function [31:0] compute_braw;
		input       c19;
		input [2:0] c8_6;
		input       c1;
		reg lo0, lo1, hi0, hi1, hi2, hi3;
		begin
			lo0 = (c8_6[1:0] == 2'd2) && (c19 || !c8_6[2] || !c1);
			lo1 = (c8_6[1:0] == 2'd2) && (c19 || !c8_6[2] || !c1);
			hi0 = (c8_6[1:0] == 2'd2) && !c19 && (!c8_6[2] || !c1);
			hi1 = (c8_6[1:0] == 2'd2) && !c19;
			hi2 = ((c8_6[1:0] == 2'd2) && !c19 && (!c8_6[2] || c1)) ||
			      ((c8_6[1:0] == 2'd1) && !c8_6[2] && !c19);
			hi3 = ((c8_6[1:0] == 2'd2) && !c19 && !c8_6[2]) ||
			      ((c8_6[1:0] == 2'd1) && !c8_6[2] && !c19);
			compute_braw = {{2{hi3}}, {6{hi2}}, hi1, {7{hi0}}, {8{lo1}}, {8{lo0}}};
		end
	endfunction

	/* Valid and Tree-PLRU arrays */
	(* extract_reset = "no", ram_style = "registers" *) reg [WAYS-1:0] vld [0:NSETS-1];
	(* extract_reset = "no", ram_style = "registers" *) reg [2:0]      plru [0:NSETS-1];

	/* Quad metadata table (Q_TAB) and output queue pointers */
	reg [Q_LOG2-1:0] q_head, q_tail;
	reg [Q_LOG2:0]   q_cnt;
	reg [Q_DEPTH-1:0] q_done;

	(* ram_style = "distributed" *) reg [15:0]      q_bord  [0:Q_DEPTH-1];
	(* ram_style = "distributed" *) reg [31:0]      q_lo    [0:Q_DEPTH-1];
	(* ram_style = "distributed" *) reg [127:0]     q_wts   [0:Q_DEPTH-1];
	(* ram_style = "distributed" *) reg [15:0]      q_tag   [0:Q_DEPTH-1];
	(* extract_reset = "no" *) reg [3:0]       q_mask  [0:Q_DEPTH-1];
	(* ram_style = "distributed" *) reg [CTL_W-1:0] q_ctl   [0:Q_DEPTH-1];
	(* ram_style = "distributed" *) reg [127:0]     q_value [0:Q_DEPTH-1];
	(* extract_reset = "no" *) reg [Q_DEPTH-1:0] q_last;

	wire [31:0] ta_lo_w;
	genvar glo;
	generate
		for (glo = 0; glo < 16; glo = glo + 1) begin : g_ta_lo
			assign ta_lo_w[glo*2 +: 2] = ta_addr[glo*32 +: 2];
		end
	endgenerate

	/* Quad texel data (Q_DATA): 128b/quad for ONE_TAP=1, 512b/quad for ONE_TAP=0 */
	localparam integer Q_TEX_W = (ONE_TAP != 0) ? 128 : 512;
	(* extract_reset = "no" *) reg [Q_TEX_W-1:0] q_tex [0:Q_DEPTH-1];

	wire q_full  = (q_cnt == Q_DEPTH[Q_LOG2:0]);
	wire q_empty = (q_cnt == {(Q_LOG2+1){1'b0}});

	/* Full ADDR_W-bit incoming addresses for S0 capture */
	wire [ADDR_W-1:0] ta_full_addr [0:3][0:NT-1];
	genvar gal, gas;
	generate
		for (gal = 0; gal < 4; gal = gal + 1) begin : g_ta_ln
			for (gas = 0; gas < NT; gas = gas + 1) begin : g_ta_sl
				if (ADDR_W > 32) begin : g_hi
					wire [31:0] tbhi_ext = {28'd0, ta_tbuf_hi[gal*4 +: 4]};
					wire [HI_W-1:0] hi_sum;
					wire hi_co_u;
					am_add #(.W(HI_W)) u_bhi (
						.a(ta_base_hi[HI_W-1:0]),
						.b(tbhi_ext[HI_W-1:0]),
						.ci(ta_addr_cy[gal*4 + gas]),
						.s(hi_sum),
						.co(hi_co_u)
					);
					assign ta_full_addr[gal][gas] = {hi_sum, ta_addr[gal*128 + gas*32 +: 32]};
					wire unused_hi = &{1'b0, hi_co_u, tbhi_ext};
				end else begin : g_lo
					assign ta_full_addr[gal][gas] = ta_addr[gal*128 + gas*32 +: 32];
				end
			end
		end
	endgenerate

	/* S0: captured quad waiting to issue unique lines (ONE_TAP=1) or lanes (ONE_TAP=0) */
	reg s0_v;
	reg [Q_LOG2-1:0] s0_qid;
	reg [3:0]        s0_rem;
	reg [ADDR_W-1:0] s0_addr [0:3][0:NT-1];
	reg [3:0]        s0_bord [0:NT-1];
	reg [5:0]        s0_eq;
	reg              s0_bil;
	reg [1:0]        s0_lsz;

	/* Precomputed pairwise line equality for S0 capture (ONE_TAP=1) */
	wire [5:0] ta_eq_w;
	generate
		if (ONE_TAP != 0) begin : g_ta_eq
			wire [ADDR_W-LINE_SHIFT-1:0] ta_key [0:3];
			genvar gek;
			for (gek = 0; gek < 4; gek = gek + 1) begin : g_key
				if (ADDR_W > 32) begin : g_khi
					wire [31:0] k_tbhi = {28'd0, ta_tbuf_hi[gek*4 +: 4]};
					wire [HI_W-1:0] k_hi = k_tbhi[HI_W-1:0] + {{(HI_W-1){1'b0}}, ta_addr_cy[gek*4]};
					assign ta_key[gek] = {k_hi, ta_addr[gek*128 + LINE_SHIFT +: (32 - LINE_SHIFT)]};
					wire unused_k = &{1'b0, k_tbhi};
				end else begin : g_klo
					assign ta_key[gek] = ta_addr[gek*128 + LINE_SHIFT +: (ADDR_W - LINE_SHIFT)];
				end
			end
			assign ta_eq_w = {
				(ta_key[2] == ta_key[3]),
				(ta_key[1] == ta_key[3]),
				(ta_key[1] == ta_key[2]),
				(ta_key[0] == ta_key[3]),
				(ta_key[0] == ta_key[2]),
				(ta_key[0] == ta_key[1])
			};
		end else begin : g_ta_noeq
			assign ta_eq_w = 6'd0;
		end
	endgenerate

	/* S0 combinational issuer */
	wire [1:0] s0_pick_ln = s0_rem[0] ? 2'd0 : s0_rem[1] ? 2'd1 : s0_rem[2] ? 2'd2 : 2'd3;
	wire [3:0]  s0_iss_lvec;
	wire [3:0]  s0_iss_bvec;
	wire [NT-1:0] s0_iss_use;
	wire [NT-1:0] s0_iss_bord;
	wire [NT-1:0] s0_iss_need;
	wire [ADDR_W-LINE_SHIFT-1:0] s0_iss_line [0:NT-1];
	wire [WW-1:0] s0_iss_pw  [0:3];
	wire [1:0]    s0_iss_pby [0:3];
	wire [1:0]    s0_iss_lane = s0_pick_ln;

	generate
		if (ONE_TAP != 0) begin : g_s0_one
			wire pick_bord = s0_bord[0][s0_pick_ln];
			wire [ADDR_W-LINE_SHIFT-1:0] pick_line = s0_addr[s0_pick_ln][0][ADDR_W-1:LINE_SHIFT];
			wire [3:0] pick_eq =
				(s0_pick_ln == 2'd0) ? {s0_eq[2], s0_eq[1], s0_eq[0], 1'b1} :
				(s0_pick_ln == 2'd1) ? {s0_eq[4], s0_eq[3], 1'b1, s0_eq[0]} :
				(s0_pick_ln == 2'd2) ? {s0_eq[5], 1'b1, s0_eq[3], s0_eq[1]} :
				                       {1'b1, s0_eq[5], s0_eq[4], s0_eq[2]};
			wire [3:0] line_match;
			genvar gl0;
			for (gl0 = 0; gl0 < 4; gl0 = gl0 + 1) begin : g_lm
				assign line_match[gl0] = s0_rem[gl0] && !s0_bord[0][gl0] && pick_eq[gl0];
				assign s0_iss_pw[gl0]  = s0_addr[gl0][0][2 +: WW];
				assign s0_iss_pby[gl0] = s0_addr[gl0][0][1:0];
			end
			assign s0_iss_lvec    = pick_bord ? (s0_rem & s0_bord[0]) : line_match;
			assign s0_iss_bvec    = pick_bord ? (s0_rem & s0_bord[0]) : 4'd0;
			assign s0_iss_use[0]  = 1'b1;
			assign s0_iss_bord[0] = pick_bord;
			assign s0_iss_need[0] = !pick_bord;
			assign s0_iss_line[0] = pick_line;
		end else begin : g_s0_full
			assign s0_iss_lvec   = (4'b0001 << s0_pick_ln);
			assign s0_iss_bvec   = 4'd0;
			assign s0_iss_use[0] = 1'b1;
			assign s0_iss_use[1] = s0_bil || (s0_lsz != 2'd0);
			assign s0_iss_use[2] = s0_bil || (s0_lsz == 2'd2);
			assign s0_iss_use[3] = s0_bil || (s0_lsz == 2'd2);
			genvar gs0;
			for (gs0 = 0; gs0 < 4; gs0 = gs0 + 1) begin : g_sl
				assign s0_iss_bord[gs0] = s0_bord[gs0][s0_pick_ln];
				assign s0_iss_need[gs0] = s0_iss_use[gs0] && !s0_bord[gs0][s0_pick_ln];
				assign s0_iss_line[gs0] = s0_addr[s0_pick_ln][gs0][ADDR_W-1:LINE_SHIFT];
				assign s0_iss_pw[gs0]   = s0_addr[s0_pick_ln][gs0][2 +: WW];
				assign s0_iss_pby[gs0]  = s0_addr[s0_pick_ln][gs0][1:0];
			end
		end
	endgenerate

	wire [3:0] s0_next_rem = s0_rem & ~s0_iss_lvec;
	wire       s0_last_req = (s0_next_rem == 4'd0);

	/* Pipeline registers: S1 (TAG_RD), S2 (TAG_CMP), S3 (CHECK/MISS) */
	reg s1_v, s2_v, s3_v;
	reg [Q_LOG2-1:0] s1_qid, s2_qid, s3_qid;
	reg s1_is_last, s2_is_last, s3_is_last;
	reg [1:0] s1_lane, s2_lane, s3_lane;
	reg [3:0] s1_lvec, s2_lvec, s3_lvec;
	reg [3:0] s1_bvec, s2_bvec, s3_bvec;
	reg [NT-1:0] s1_use,  s2_use,  s3_use;
	reg [NT-1:0] s1_bord, s2_bord, s3_bord;
	reg [NT-1:0] s1_need, s2_need, s3_need;
	reg [ADDR_W-LINE_SHIFT-1:0] s1_line [0:NT-1];
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *)
`endif
	reg [ADDR_W-LINE_SHIFT-1:0] s2_line [0:NT-1];
	reg [ADDR_W-LINE_SHIFT-1:0] s3_line [0:NT-1];
	reg [WW-1:0] s1_pw  [0:3], s2_pw  [0:3], s3_pw  [0:3];
	reg [1:0]    s1_pby [0:3], s2_pby [0:3], s3_pby [0:3];

	reg [WAYS-1:0] s2_vld   [0:NT-1];
	reg [WAYS-1:0] s3_hit_w [0:NT-1];
	reg [NT-1:0]   s3_slot_err;

	/* MSHR registers */
	reg [2:0] mshr_st;
	reg mshr_idle_r;
	reg req_valid_r;
	reg mshr_drop;
	reg [ADDR_W-LINE_SHIFT-1:0] mline;
	wire [IW-1:0] mline_set = mline[IW-1:0];
	wire [TW-1:0] mline_tag = mline[ADDR_W-LINE_SHIFT-1 -: TW];
	reg [1:0] fill_way_q;
	reg [LB-1:0] b_wdata_q;
	reg [NS-1:0] b_we_q;
	reg [RAW_AW-1:0] b_waddr_q;
	reg [WAYS-1:0] tag_we_q;
	reg [IW-1:0] tag_waddr_q;
	reg [TW-1:0] tag_wdata_q;

	/* S3 hit/miss decode */
	wire [NT-1:0] s3_hit;
	wire [1:0]    s3_way [0:NT-1];
	wire [NT-1:0] s3_miss;
	genvar gs3;
	generate
		for (gs3 = 0; gs3 < NT; gs3 = gs3 + 1) begin : g_s3_dec
			assign s3_hit[gs3] = !inv && (|s3_hit_w[gs3]);
			assign s3_way[gs3] = s3_hit_w[gs3][3] ? 2'd3 :
			                     s3_hit_w[gs3][2] ? 2'd2 :
			                     s3_hit_w[gs3][1] ? 2'd1 : 2'd0;
			assign s3_miss[gs3] = s3_v && s3_need[gs3] && !s3_slot_err[gs3] && !s3_hit[gs3];
		end
	endgenerate
	wire s3_any_miss = |s3_miss;
	wire [ADDR_W-LINE_SHIFT-1:0] s3_miss_line;
	generate
		if (ONE_TAP != 0) begin : g_mline_one
			assign s3_miss_line = s3_line[0];
		end else begin : g_mline_full
			wire [1:0] s3_miss_slot = s3_miss[0] ? 2'd0 :
			                          s3_miss[1] ? 2'd1 :
			                          s3_miss[2] ? 2'd2 : 2'd3;
			assign s3_miss_line = s3_line[s3_miss_slot];
		end
	endgenerate

	/* Pipeline advance: freezes S0..S3 on S3 miss or MSHR active */
	wire pipe_adv = mshr_idle_r && !s3_any_miss;
	wire s3_fire  = s3_v && pipe_adv;

	/* S0 input acceptance: no combinational path from tc_ready or ta_valid */
	wire s0_can_accept = !s0_v || (s0_last_req && pipe_adv);
	assign ta_ready = !sess_abort && !(mshr_drop && !mshr_idle_r) && !q_full && s0_can_accept;
	wire ta_accept  = ta_valid && ta_ready;
	wire ta_bypass  = ta_ctl[2] || (ta_mask == 4'd0);

	/* Tag BRAMs: NT slots x 4 ways (BRAM count unchanged) */
	wire [TW-1:0] tag_rdata [0:NT-1][0:WAYS-1];
	wire tag_re = pipe_adv || (mshr_st == M_RETAG);
	genvar gts, gtw;
	generate
		for (gts = 0; gts < NT; gts = gts + 1) begin : g_tag_slot
			wire [IW-1:0] tag_raddr_s = (mshr_st == M_RETAG) ? s2_line[gts][IW-1:0] : s1_line[gts][IW-1:0];
			for (gtw = 0; gtw < WAYS; gtw = gtw + 1) begin : g_tag_way
`ifdef SYNTH_KINTEX_ULTRASCALE
				(* ram_style = "distributed" *) reg [TW-1:0] tag_mem [0:(1<<IW)-1];
				reg [TW-1:0] tag_rdata_r;
				always @(posedge clk) begin
					if (tag_we_q[gtw])
						tag_mem[tag_waddr_q] <= tag_wdata_q;
					if (tag_re)
						tag_rdata_r <= tag_mem[tag_raddr_s];
				end
				assign tag_rdata[gts][gtw] = tag_rdata_r;
`else
				am_bram_sdp #(.W(TW), .ADDR_W(IW)) u_tag (
					.clk(clk),
					.we(tag_we_q[gtw]),
					.waddr(tag_waddr_q),
					.wdata(tag_wdata_q),
					.re(tag_re),
					.raddr(tag_raddr_s),
					.rdata(tag_rdata[gts][gtw])
				);
`endif
			end
		end
	endgenerate

	/* S4 (DATA_RD1), S5 (DATA_RD2), S6 (EXTRACT) pipeline registers */
	reg s4_v, s5_v, s6_v;
	reg [Q_LOG2-1:0] s4_qid, s5_qid, s6_qid;
	reg s4_is_last, s5_is_last, s6_is_last;
	reg [1:0] s4_lane, s5_lane, s6_lane;
	reg [3:0] s4_lvec, s5_lvec, s6_lvec;
	reg [3:0] s4_bvec, s5_bvec, s6_bvec;
	reg [NT-1:0] s4_use,  s5_use;
	reg [NT-1:0] s4_bord, s5_bord;
	reg [NT-1:0] s4_hit;
	reg [IW-1:0] s4_set [0:NT-1];
	reg [1:0]    s4_way [0:NT-1];
	reg [WW-1:0] s4_pw  [0:3], s5_pw  [0:3], s6_pw  [0:3];
	reg [1:0]    s4_pby [0:3], s5_pby [0:3];

	/* Data BRAM read addresses and output registers (BRAM count unchanged) */
	(* extract_reset = "no" *) reg [RAW_AW-1:0] b_raddr_q [0:NT-1];
	wire [LB-1:0] bank_q [0:NT-1];
	(* extract_reset = "no" *) reg [LB-1:0] q_reg [0:NT-1];

	genvar gbs, gbk;
	generate
		for (gbk = 0; gbk < NT; gbk = gbk + 1) begin : g_data_bank
			for (gbs = 0; gbs < NS; gbs = gbs + 1) begin : g_bank_slices
				am_bram_sdp #(.W(64), .ADDR_W(RAW_AW)) u_bram (
					.clk(clk),
					.we(b_we_q[gbs]),
					.waddr(b_waddr_q),
					.wdata(b_wdata_q[gbs*64 +: 64]),
					.re(1'b1),
					.raddr(b_raddr_q[gbk]),
					.rdata(bank_q[gbk][gbs*64 +: 64])
				);
			end
		end
	endgenerate

	/* S5 -> S6 registered extraction controls (4 lanes for ONE_TAP=1, 4 slots for ONE_TAP=0) */
	(* extract_reset = "no" *) reg [1:0]  s6_b0_sel   [0:3];
	(* extract_reset = "no" *) reg [3:0]  s6_b1_sel;
	(* extract_reset = "no" *) reg [3:0]  s6_b1_zero;
	(* extract_reset = "no" *) reg [3:0]  s6_b23_zero;
	(* extract_reset = "no" *) reg [3:0]  s6_pb;
	(* extract_reset = "no" *) reg [3:0]  s6_use_eff;
	(* extract_reset = "no" *) reg [31:0] s6_braw;

	/* S6 texel extraction (4 lanes in parallel for ONE_TAP=1, 4 slots for ONE_TAP=0) */
	wire [31:0] s6_tex [0:3];
	genvar gx;
	generate
		for (gx = 0; gx < 4; gx = gx + 1) begin : g_extract
			wire [LB-1:0] line_d;
			if (ONE_TAP != 0) begin : g_ld_one
				assign line_d = q_reg[0];
			end else begin : g_ld_full
				assign line_d = q_reg[gx];
			end
			wire [7:0] wd_b0 = line_d[{s6_pw[gx], 5'd0}  +: 8];
			wire [7:0] wd_b1 = line_d[{s6_pw[gx], 5'd8}  +: 8];
			wire [7:0] wd_b2 = line_d[{s6_pw[gx], 5'd16} +: 8];
			wire [7:0] wd_b3 = line_d[{s6_pw[gx], 5'd24} +: 8];
			wire [7:0] tx_b0 = (s6_b0_sel[gx] == 2'd0) ? wd_b0 :
			                   (s6_b0_sel[gx] == 2'd1) ? wd_b1 :
			                   (s6_b0_sel[gx] == 2'd2) ? wd_b2 : wd_b3;
			wire [7:0] tx_b1 = s6_b1_sel[gx] ? wd_b3 : wd_b1;
			assign s6_tex[gx][7:0]   = !s6_use_eff[gx] ? 8'd0 : s6_pb[gx] ? s6_braw[7:0]   : tx_b0;
			assign s6_tex[gx][15:8]  = s6_pb[gx] ? (s6_use_eff[gx] ? s6_braw[15:8]  : 8'd0) : s6_b1_zero[gx]  ? 8'd0 : tx_b1;
			assign s6_tex[gx][23:16] = s6_pb[gx] ? (s6_use_eff[gx] ? s6_braw[23:16] : 8'd0) : s6_b23_zero[gx] ? 8'd0 : wd_b2;
			assign s6_tex[gx][31:24] = s6_pb[gx] ? (s6_use_eff[gx] ? s6_braw[31:24] : 8'd0) : s6_b23_zero[gx] ? 8'd0 : wd_b3;
		end
	endgenerate

	/* S7: Registered texel write stage */
	reg               s7_v;
	reg [Q_LOG2-1:0]  s7_qid;
	reg               s7_is_last;
	reg [1:0]         s7_lane;
	reg [3:0]         s7_lvec;
	(* extract_reset = "no" *) reg [31:0] s7_tex [0:3];

	/* S8: In-order output from Q_TAB[q_head] / Q_DATA[q_head] */
	assign tc_valid = !q_empty && q_done[q_head];
	wire tc_pop = tc_valid && tc_ready;

	genvar gol;
	generate
		for (gol = 0; gol < 4; gol = gol + 1) begin : g_tc_out
			wire lane_tex_v = q_mask[q_head][gol] && !q_ctl[q_head][2];
			if (ONE_TAP != 0) begin : g_one
				assign tc_texels[gol*128 +: 32]      = lane_tex_v ? q_tex[q_head][gol*32 +: 32] : 32'd0;
				assign tc_texels[gol*128 + 32 +: 96] = 96'd0;
			end else begin : g_full
				assign tc_texels[gol*128 +: 128]     = lane_tex_v ? q_tex[q_head][gol*128 +: 128] : 128'd0;
			end
		end
	endgenerate

	assign tc_bord  = q_bord[q_head];
	assign tc_lo    = q_lo[q_head];
	assign tc_wts   = q_wts[q_head];
	assign tc_tag   = q_tag[q_head];
	assign tc_mask  = q_mask[q_head];
	assign tc_ctl   = q_ctl[q_head];
	assign tc_value = q_value[q_head];
	assign tc_last  = q_last[q_head];

	assign cache_busy = !q_empty || s0_v || s1_v || s2_v || s3_v || s4_v || s5_v || s6_v || s7_v || !mshr_idle_r;
	assign req_valid  = req_valid_r;
	assign req_write  = 1'b0;
	assign req_line   = mline;
	assign req_be     = {LINE_BYTES{1'b0}};
	assign req_wdata  = {LB{1'b0}};
	assign req_tag    = 8'd0;

	/* S5 helper wires for q_ctl[s5_qid] */
	wire [CTL_W-1:0] s5_ctl = q_ctl[s5_qid];
	wire [31:0]      s5_braw_w = compute_braw(s5_ctl[19], s5_ctl[8:6], s5_ctl[1]);
	wire [1:0]       s5_fmt_sz = s5_ctl[24:23];
	wire             s5_is_16  = s5_ctl[19] || (s5_fmt_sz == 2'd1);
	wire             s5_is_8   = (s5_fmt_sz == 2'd2);
	wire [1:0]       mshr_vway_w = get_victim(vld[mline_set], plru[mline_set]);

	wire [3:0] s5_use_eff_w;
	wire [3:0] s5_pb_w;
	generate
		if (ONE_TAP != 0) begin : g_s5_one
			assign s5_use_eff_w = s5_lvec & {4{s5_use[0]}};
			assign s5_pb_w      = s5_bvec;
		end else begin : g_s5_full
			assign s5_use_eff_w = s5_use;
			assign s5_pb_w      = s5_bord;
		end
	endgenerate

	/* S4 PLRU update (separate generate to keep ONE_TAP=1 indices in bounds) */
	integer pi;
	generate
		if (ONE_TAP != 0) begin : g_plru_one
			always @(posedge clk or posedge rst_inv) begin
				if (rst_inv) begin
					for (pi = 0; pi < NSETS; pi = pi + 1)
						plru[pi] <= 3'd0;
				end else if (!sess_abort) begin
					if (s4_v && s4_hit[0])
						plru[s4_set[0]] <= update_plru(plru[s4_set[0]], s4_way[0]);
					if ((mshr_st == M_WRITE) && !mshr_drop && !inv)
						plru[mline_set] <= update_plru(plru[mline_set], fill_way_q);
				end
			end
		end else begin : g_plru_full
			always @(posedge clk or posedge rst_inv) begin
				if (rst_inv) begin
					for (pi = 0; pi < NSETS; pi = pi + 1)
						plru[pi] <= 3'd0;
				end else if (!sess_abort) begin
					if (s4_v) begin
						if (s4_hit[3])
							plru[s4_set[3]] <= update_plru(plru[s4_set[3]], s4_way[3]);
						if (s4_hit[2])
							plru[s4_set[2]] <= update_plru(plru[s4_set[2]], s4_way[2]);
						if (s4_hit[1])
							plru[s4_set[1]] <= update_plru(plru[s4_set[1]], s4_way[1]);
						if (s4_hit[0])
							plru[s4_set[0]] <= update_plru(plru[s4_set[0]], s4_way[0]);
					end
					if ((mshr_st == M_WRITE) && !mshr_drop && !inv)
						plru[mline_set] <= update_plru(plru[mline_set], fill_way_q);
				end
			end
		end
	endgenerate

	/* Q_DATA write (separate generate for ONE_TAP=1 vs ONE_TAP=0 width) */
	integer qi;
	generate
		if (ONE_TAP != 0) begin : g_qtex_one
			always @(posedge clk or posedge rst_inv) begin
				if (rst_inv) begin
					for (qi = 0; qi < Q_DEPTH; qi = qi + 1)
						q_tex[qi] <= {Q_TEX_W{1'b0}};
				end else if (!sess_abort) begin
					if (s7_v) begin
						for (qi = 0; qi < 4; qi = qi + 1) begin
							if (s7_lvec[qi])
								q_tex[s7_qid][qi*32 +: 32] <= s7_tex[qi];
						end
					end
				end
			end
		end else begin : g_qtex_full
			always @(posedge clk or posedge rst_inv) begin
				if (rst_inv) begin
					for (qi = 0; qi < Q_DEPTH; qi = qi + 1)
						q_tex[qi] <= {Q_TEX_W{1'b0}};
				end else if (!sess_abort) begin
					if (s7_v)
						q_tex[s7_qid][s7_lane*128 +: 128] <= {s7_tex[3], s7_tex[2], s7_tex[1], s7_tex[0]};
				end
			end
		end
	endgenerate

	always @(posedge clk) begin
		if (ta_accept && !sess_abort) begin
			q_bord[q_tail]  <= ta_bord;
			q_lo[q_tail]    <= ta_lo_w;
			q_wts[q_tail]   <= ta_wts;
			q_tag[q_tail]   <= ta_tag;
			q_ctl[q_tail]   <= ta_ctl;
			q_value[q_tail] <= ta_value;
		end
	end

	/* Main sequential block */
	integer i, j, k;
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			q_head <= {Q_LOG2{1'b0}};
			q_tail <= {Q_LOG2{1'b0}};
			q_cnt  <= {(Q_LOG2+1){1'b0}};
			q_done <= {Q_DEPTH{1'b0}};
			q_last <= {Q_DEPTH{1'b0}};
			s0_v <= 1'b0; s0_qid <= {Q_LOG2{1'b0}}; s0_rem <= 4'd0; s0_eq <= 6'd0; s0_bil <= 1'b0; s0_lsz <= 2'd0;
			s1_v <= 1'b0; s1_qid <= {Q_LOG2{1'b0}}; s1_is_last <= 1'b0; s1_lane <= 2'd0;
			s1_lvec <= 4'd0; s1_bvec <= 4'd0; s1_use <= {NT{1'b0}}; s1_bord <= {NT{1'b0}}; s1_need <= {NT{1'b0}};
			s2_v <= 1'b0; s2_qid <= {Q_LOG2{1'b0}}; s2_is_last <= 1'b0; s2_lane <= 2'd0;
			s2_lvec <= 4'd0; s2_bvec <= 4'd0; s2_use <= {NT{1'b0}}; s2_bord <= {NT{1'b0}}; s2_need <= {NT{1'b0}};
			s3_v <= 1'b0; s3_qid <= {Q_LOG2{1'b0}}; s3_is_last <= 1'b0; s3_lane <= 2'd0;
			s3_lvec <= 4'd0; s3_bvec <= 4'd0; s3_use <= {NT{1'b0}}; s3_bord <= {NT{1'b0}}; s3_need <= {NT{1'b0}};
			s3_slot_err <= {NT{1'b0}};
			s4_v <= 1'b0; s4_qid <= {Q_LOG2{1'b0}}; s4_is_last <= 1'b0; s4_lane <= 2'd0;
			s4_lvec <= 4'd0; s4_bvec <= 4'd0; s4_use <= {NT{1'b0}}; s4_bord <= {NT{1'b0}}; s4_hit <= {NT{1'b0}};
			s5_v <= 1'b0; s5_qid <= {Q_LOG2{1'b0}}; s5_is_last <= 1'b0; s5_lane <= 2'd0;
			s5_lvec <= 4'd0; s5_bvec <= 4'd0; s5_use <= {NT{1'b0}}; s5_bord <= {NT{1'b0}};
			s6_v <= 1'b0; s6_qid <= {Q_LOG2{1'b0}}; s6_is_last <= 1'b0; s6_lane <= 2'd0;
			s6_lvec <= 4'd0; s6_bvec <= 4'd0;
			s6_b1_sel <= 4'd0; s6_b1_zero <= 4'd0; s6_b23_zero <= 4'd0;
			s6_pb <= 4'd0; s6_use_eff <= 4'd0; s6_braw <= 32'd0;
			s7_v <= 1'b0; s7_qid <= {Q_LOG2{1'b0}}; s7_is_last <= 1'b0;
			s7_lane <= 2'd0; s7_lvec <= 4'd0;
			mshr_st     <= M_IDLE;
			mshr_idle_r <= 1'b1;
			req_valid_r <= 1'b0;
			mshr_drop   <= 1'b0;
			mline       <= {(ADDR_W-LINE_SHIFT){1'b0}};
			fill_way_q  <= 2'd0;
			b_wdata_q   <= {LB{1'b0}};
			b_we_q      <= {NS{1'b0}};
			b_waddr_q   <= {RAW_AW{1'b0}};
			tag_we_q    <= {WAYS{1'b0}};
			tag_waddr_q <= {IW{1'b0}};
			tag_wdata_q <= {TW{1'b0}};
			for (i = 0; i < NT; i = i + 1) begin
				s0_bord[i]   <= 4'd0;
				s1_line[i]   <= {(ADDR_W-LINE_SHIFT){1'b0}};
				s2_line[i]   <= {(ADDR_W-LINE_SHIFT){1'b0}};
				s3_line[i]   <= {(ADDR_W-LINE_SHIFT){1'b0}};
				s2_vld[i]    <= {WAYS{1'b0}};
				s3_hit_w[i]  <= {WAYS{1'b0}};
				s4_set[i]    <= {IW{1'b0}};
				s4_way[i]    <= 2'd0;
				b_raddr_q[i] <= {RAW_AW{1'b0}};
				q_reg[i]     <= {LB{1'b0}};
			end
			for (i = 0; i < 4; i = i + 1) begin
				s1_pw[i] <= {WW{1'b0}}; s2_pw[i] <= {WW{1'b0}}; s3_pw[i] <= {WW{1'b0}};
				s4_pw[i] <= {WW{1'b0}}; s5_pw[i] <= {WW{1'b0}}; s6_pw[i] <= {WW{1'b0}};
				s1_pby[i] <= 2'd0; s2_pby[i] <= 2'd0; s3_pby[i] <= 2'd0;
				s4_pby[i] <= 2'd0; s5_pby[i] <= 2'd0;
				s6_b0_sel[i] <= 2'd0;
				for (j = 0; j < NT; j = j + 1)
					s0_addr[i][j] <= {ADDR_W{1'b0}};
			end
			for (i = 0; i < NSETS; i = i + 1)
				vld[i] <= {WAYS{1'b0}};
			for (i = 0; i < Q_DEPTH; i = i + 1)
				q_mask[i] <= 4'd0;
		end else if (sess_abort) begin
			if (inv) begin
				for (i = 0; i < NSETS; i = i + 1)
					vld[i] <= {WAYS{1'b0}};
			end
			/* Drain any in-flight AMB response cleanly, stop issuing new requests */
			if ((mshr_st == M_WAIT && !rsp_valid) || (mshr_st == M_REQ && req_valid_r && req_ready)) begin
				mshr_st     <= M_WAIT;
				mshr_idle_r <= 1'b0;
				mshr_drop   <= 1'b1;
			end else begin
				mshr_st     <= M_IDLE;
				mshr_idle_r <= 1'b1;
				mshr_drop   <= 1'b0;
			end
			req_valid_r <= 1'b0;
			b_we_q      <= {NS{1'b0}};
			tag_we_q    <= {WAYS{1'b0}};
			q_head      <= {Q_LOG2{1'b0}};
			q_tail      <= {Q_LOG2{1'b0}};
			q_cnt       <= {(Q_LOG2+1){1'b0}};
			q_done      <= {Q_DEPTH{1'b0}};
			s0_v        <= 1'b0;
			s1_v        <= 1'b0;
			s2_v        <= 1'b0;
			s3_v        <= 1'b0;
			s4_v        <= 1'b0;
			s5_v        <= 1'b0;
			s6_v        <= 1'b0;
			s7_v        <= 1'b0;
			s3_slot_err <= {NT{1'b0}};
		end else begin
			/* Default single-cycle write enables */
			b_we_q   <= {NS{1'b0}};
			tag_we_q <= {WAYS{1'b0}};

			/* Unconditional BRAM data output pipeline register (S4 -> S5) */
			for (i = 0; i < NT; i = i + 1)
				q_reg[i] <= bank_q[i];

			/* Q_TAB allocation & retirement */
			if (ta_accept) begin
				q_mask[q_tail]  <= ta_mask;
				q_last[q_tail]  <= ta_last;
				q_done[q_tail]  <= ta_bypass;
				q_tail          <= q_tail + {{(Q_LOG2-1){1'b0}}, 1'b1};
			end
			if (tc_pop) begin
				q_done[q_head] <= 1'b0;
				q_head         <= q_head + {{(Q_LOG2-1){1'b0}}, 1'b1};
			end
			if (ta_accept && !tc_pop)
				q_cnt <= q_cnt + {{Q_LOG2{1'b0}}, 1'b1};
			else if (!ta_accept && tc_pop)
				q_cnt <= q_cnt - {{Q_LOG2{1'b0}}, 1'b1};

			/* S0 -> S1 -> S2 -> S3 (advance when not stalled on miss) */
			if (pipe_adv) begin
				/* S0 -> S1 */
				s1_v       <= s0_v;
				s1_qid     <= s0_qid;
				s1_is_last <= s0_last_req;
				s1_lane    <= s0_iss_lane;
				s1_lvec    <= s0_iss_lvec;
				s1_bvec    <= s0_iss_bvec;
				s1_use     <= s0_iss_use;
				s1_bord    <= s0_iss_bord;
				s1_need    <= s0_iss_need;
				for (i = 0; i < NT; i = i + 1)
					s1_line[i] <= s0_iss_line[i];
				for (i = 0; i < 4; i = i + 1) begin
					s1_pw[i]  <= s0_iss_pw[i];
					s1_pby[i] <= s0_iss_pby[i];
				end

				/* S0 next state */
				if (s0_v && !s0_last_req) begin
					s0_rem <= s0_next_rem;
				end else if (ta_accept && !ta_bypass) begin
					s0_v   <= 1'b1;
					s0_qid <= q_tail;
					s0_rem <= ta_mask;
					s0_eq  <= ta_eq_w;
					s0_bil <= ta_ctl[0];
					s0_lsz <= ta_ctl[26:25];
					for (i = 0; i < 4; i = i + 1)
						for (j = 0; j < NT; j = j + 1)
							s0_addr[i][j] <= ta_full_addr[i][j];
					for (j = 0; j < NT; j = j + 1)
						s0_bord[j] <= {ta_bord[12 + j], ta_bord[8 + j], ta_bord[4 + j], ta_bord[0 + j]};
				end else begin
					s0_v <= 1'b0;
				end

				/* S1 -> S2 */
				s2_v       <= s1_v;
				s2_qid     <= s1_qid;
				s2_is_last <= s1_is_last;
				s2_lane    <= s1_lane;
				s2_lvec    <= s1_lvec;
				s2_bvec    <= s1_bvec;
				s2_use     <= s1_use;
				s2_bord    <= s1_bord;
				s2_need    <= s1_need;
				for (i = 0; i < NT; i = i + 1) begin
					s2_line[i] <= s1_line[i];
					s2_vld[i]  <= inv ? {WAYS{1'b0}} : vld[s1_line[i][IW-1:0]];
				end
				for (i = 0; i < 4; i = i + 1) begin
					s2_pw[i]  <= s1_pw[i];
					s2_pby[i] <= s1_pby[i];
				end

				/* S2 -> S3 */
				s3_v        <= s2_v;
				s3_qid      <= s2_qid;
				s3_is_last  <= s2_is_last;
				s3_lane     <= s2_lane;
				s3_lvec     <= s2_lvec;
				s3_bvec     <= s2_bvec;
				s3_use      <= s2_use;
				s3_bord     <= s2_bord;
				s3_need     <= s2_need;
				s3_slot_err <= {NT{1'b0}};
				for (i = 0; i < NT; i = i + 1) begin
					s3_line[i] <= s2_line[i];
					for (k = 0; k < WAYS; k = k + 1)
						s3_hit_w[i][k] <= !inv && s2_vld[i][k] &&
						                  (tag_rdata[i][k] == s2_line[i][ADDR_W-LINE_SHIFT-1 -: TW]);
				end
				for (i = 0; i < 4; i = i + 1) begin
					s3_pw[i]  <= s2_pw[i];
					s3_pby[i] <= s2_pby[i];
				end
			end else begin
				/* S0 can still accept when S0 is empty while S3 is handling a miss */
				if (!s0_v && ta_accept && !ta_bypass) begin
					s0_v   <= 1'b1;
					s0_qid <= q_tail;
					s0_rem <= ta_mask;
					s0_eq  <= ta_eq_w;
					s0_bil <= ta_ctl[0];
					s0_lsz <= ta_ctl[26:25];
					for (i = 0; i < 4; i = i + 1)
						for (j = 0; j < NT; j = j + 1)
							s0_addr[i][j] <= ta_full_addr[i][j];
					for (j = 0; j < NT; j = j + 1)
						s0_bord[j] <= {ta_bord[12 + j], ta_bord[8 + j], ta_bord[4 + j], ta_bord[0 + j]};
				end
			end

			/* S3 -> S4 (DATA_RD1): unconditional drain */
			s4_v       <= s3_fire;
			s4_qid     <= s3_qid;
			s4_is_last <= s3_is_last;
			s4_lane    <= s3_lane;
			s4_lvec    <= s3_lvec;
			s4_bvec    <= s3_bvec;
			s4_bord    <= s3_bord;
			for (i = 0; i < NT; i = i + 1) begin
				s4_use[i]    <= s3_use[i] && !s3_slot_err[i];
				s4_hit[i]    <= s3_fire && s3_need[i] && !s3_slot_err[i] && s3_hit[i];
				s4_set[i]    <= s3_line[i][IW-1:0];
				s4_way[i]    <= s3_way[i];
				b_raddr_q[i] <= {s3_line[i][IW-1:0], s3_way[i]};
			end
			for (i = 0; i < 4; i = i + 1) begin
				s4_pw[i]  <= s3_pw[i];
				s4_pby[i] <= s3_pby[i];
			end

			/* S4 -> S5 (DATA_RD2) */
			s5_v       <= s4_v;
			s5_qid     <= s4_qid;
			s5_is_last <= s4_is_last;
			s5_lane    <= s4_lane;
			s5_lvec    <= s4_lvec;
			s5_bvec    <= s4_bvec;
			s5_use     <= s4_use;
			s5_bord    <= s4_bord;
			for (i = 0; i < 4; i = i + 1) begin
				s5_pw[i]  <= s4_pw[i];
				s5_pby[i] <= s4_pby[i];
			end

			/* S5 -> S6 (EXTRACT) */
			s6_v       <= s5_v;
			s6_qid     <= s5_qid;
			s6_is_last <= s5_is_last;
			s6_lane    <= s5_lane;
			s6_lvec    <= s5_lvec;
			s6_bvec    <= s5_bvec;
			s6_braw    <= s5_braw_w;
			for (i = 0; i < 4; i = i + 1) begin
				s6_pw[i]       <= s5_pw[i];
				s6_use_eff[i]  <= s5_use_eff_w[i];
				s6_pb[i]       <= s5_pb_w[i];
				s6_b0_sel[i]   <= s5_is_8 ? s5_pby[i] : (s5_is_16 && s5_pby[i][1]) ? 2'd2 : 2'd0;
				s6_b1_sel[i]   <= s5_is_16 && s5_pby[i][1];
				s6_b1_zero[i]  <= !s5_use_eff_w[i] || s5_is_8;
				s6_b23_zero[i] <= !s5_use_eff_w[i] || s5_is_8 || s5_is_16;
			end

			/* S6 -> S7: capture extracted texels */
			s7_v       <= s6_v;
			s7_qid     <= s6_qid;
			s7_is_last <= s6_is_last;
			s7_lane    <= s6_lane;
			s7_lvec    <= s6_lvec;
			for (i = 0; i < 4; i = i + 1)
				s7_tex[i] <= s6_tex[i];

			/* S7: mark q_done on last request of quad */
			if (s7_v && s7_is_last)
				q_done[s7_qid] <= 1'b1;

			/* MSHR FSM (single miss engine) */
			case (mshr_st)
			M_IDLE: begin
				if (s3_v && s3_any_miss) begin
					mline       <= s3_miss_line;
					mshr_drop   <= inv;
					req_valid_r <= 1'b1;
					mshr_st     <= M_REQ;
					mshr_idle_r <= 1'b0;
				end
			end
			M_REQ: begin
				if (req_ready) begin
					req_valid_r <= 1'b0;
					mshr_st     <= M_WAIT;
					mshr_idle_r <= 1'b0;
				end
			end
			M_WAIT: begin
				if (rsp_valid) begin
					if (mshr_drop) begin
						mshr_drop   <= 1'b0;
						mshr_st     <= M_IDLE;
						mshr_idle_r <= 1'b1;
					end else if (rsp_error) begin
						for (i = 0; i < NT; i = i + 1) begin
							if (s3_line[i] == mline)
								s3_slot_err[i] <= 1'b1;
						end
						mshr_st     <= M_IDLE;
						mshr_idle_r <= 1'b1;
					end else if (inv) begin
						mshr_st     <= M_IDLE;
						mshr_idle_r <= 1'b1;
					end else begin
						fill_way_q  <= mshr_vway_w;
						b_wdata_q   <= rsp_rdata;
						b_we_q      <= {NS{1'b1}};
						b_waddr_q   <= {mline_set, mshr_vway_w};
						tag_we_q    <= (4'b0001 << mshr_vway_w);
						tag_waddr_q <= mline_set;
						tag_wdata_q <= mline_tag;
						mshr_st     <= M_WRITE;
						mshr_idle_r <= 1'b0;
					end
				end
			end
			M_WRITE: begin
				if (!mshr_drop && !inv) begin
					vld[mline_set][fill_way_q] <= 1'b1;
					for (i = 0; i < NT; i = i + 1) begin
						if (s3_line[i] == mline)
							s3_hit_w[i] <= (4'b0001 << fill_way_q);
						else if (s3_line[i][IW-1:0] == mline_set)
							s3_hit_w[i][fill_way_q] <= 1'b0;
					end
				end
				mshr_drop   <= 1'b0;
				mshr_st     <= s2_v ? M_RETAG : M_IDLE;
				mshr_idle_r <= !s2_v;
			end
			M_RETAG: begin
				for (i = 0; i < NT; i = i + 1)
					s2_vld[i] <= inv ? {WAYS{1'b0}} : vld[s2_line[i][IW-1:0]];
				mshr_st     <= M_IDLE;
				mshr_idle_r <= 1'b1;
			end
			default: begin
				mshr_st     <= M_IDLE;
				mshr_idle_r <= 1'b1;
			end
			endcase

			/* Cache invalidation (overrides any concurrent vld/hit set) */
			if (inv) begin
				for (i = 0; i < NSETS; i = i + 1)
					vld[i] <= {WAYS{1'b0}};
				for (i = 0; i < NT; i = i + 1) begin
					s2_vld[i]   <= {WAYS{1'b0}};
					s3_hit_w[i] <= {WAYS{1'b0}};
				end
				if (mshr_st != M_IDLE)
					mshr_drop <= 1'b1;
			end
		end
	end

	wire unused_ok = &{1'b0, rsp_write, rsp_tag, ta_base_hi, ta_addr_cy, ta_tbuf_hi,
	                   s0_bil, s0_lsz, s0_eq, s4_bvec, s5_bvec, s6_bvec, s5_bord, s6_lane, s6_lvec,
	                   (NBANKS != 0), s5_ctl};

`ifndef SYNTHESIS
	always @(posedge clk or posedge rst_inv) begin
		if (!rst_inv && !sess_abort) begin
			if (ta_accept && q_full) begin
				$display("ERROR [atg_tu_cache]: Q_TAB overflow");
				$fatal(1);
			end
			if (s7_v && q_done[s7_qid]) begin
				$display("ERROR [atg_tu_cache]: duplicate q_done write");
				$fatal(1);
			end
		end
		if (!rst_inv && (mshr_idle_r !== (mshr_st == M_IDLE))) begin
			$display("ERROR [atg_tu_cache]: mshr_idle_r mismatch");
			$fatal(1);
		end
	end
`endif
endmodule

`default_nettype wire
