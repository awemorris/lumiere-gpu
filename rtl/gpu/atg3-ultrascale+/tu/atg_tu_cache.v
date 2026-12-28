/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_cache: 4-way Set-Associative, 4-bank L1 texture cache.
 *
 * 8 KiB (KC705), 4 ways, 4 banks. 4 texels per cycle concurrent read
 * with zero bank conflicts for 2x2 bilinear footprints.
 * Tree-PLRU eviction policy per set.
 * Invalidate via inv (INVALIDATE[1] / DRAW).
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

module atg_tu_cache #(
	parameter ADDR_W     = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter TC_BYTES   = 8192,	/* Size in bytes: 8 KiB (4 ways) */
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
	(* extract_reset = "no" *) output reg [15:0] tc_bord,
	(* extract_reset = "no" *) output reg [31:0] tc_lo,
	(* extract_reset = "no" *) output reg [127:0] tc_wts,
	(* extract_reset = "no" *) output reg [15:0] tc_tag,
	(* extract_reset = "no" *) output reg [3:0] tc_mask,
	(* extract_reset = "no" *) output reg [CTL_W-1:0] tc_ctl,
	(* extract_reset = "no" *) output reg [127:0] tc_value,
	(* extract_reset = "no" *) output reg tc_last,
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
	input wire rsp_error
);
	localparam LB = LINE_BYTES * 8;
	localparam NL = TC_BYTES / LINE_BYTES;
	localparam NSETS = NL / WAYS;
	localparam IW = $clog2(NSETS);
	localparam TW = ADDR_W - LINE_SHIFT - IW;
	localparam WW = LINE_SHIFT - 2;	/* word in the line */

	localparam [3:0] IDLE          = 4'd0,
	                 IDLE_CAP      = 4'd1,
	                 MREQ          = 4'd2,
	                 MWAIT         = 4'd3,
	                 MW_WRITE      = 4'd4,
	                 LANE_WAIT     = 4'd5,
	                 LANE_FETCH    = 4'd6,
	                 LANE_EXTRACT  = 4'd7,
	                 OUT           = 4'd8,
	                 LANE_TAG_RD   = 4'd9,
	                 LANE_CMP      = 4'd10,
	                 LANE_TAG_WAIT = 4'd11,
	                 LANE_CHECK    = 4'd12;

	localparam RAW_AW = IW + 2;
	localparam NS     = LB / 64;
	localparam NGRPS  = NSETS / 4;
	localparam GRP_W  = IW - 2;
	localparam REPS   = (NGRPS + 3) / 4;
	localparam integer NT   = (ONE_TAP != 0) ? 1 : 4;
	localparam integer HI_W = (ADDR_W > 32) ? (ADDR_W - 32) : 1;

`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire rst_inv = !rst_n;

	/* 4 Banks of Block RAMs via library module am_bram_sdp (sliced into 64-bit RAMB36 units) */
	wire [LB-1:0] bank_q0;
	wire [LB-1:0] bank_q1;
	wire [LB-1:0] bank_q2;
	wire [LB-1:0] bank_q3;

	(* extract_reset = "no" *) reg [LB-1:0] q0_reg;
	wire [LB-1:0] q1_w, q2_w, q3_w;

	(* extract_reset = "no" *) reg [RAW_AW-1:0] b0_raddr_q;
	wire [RAW_AW-1:0] b1_raddr_w, b2_raddr_w, b3_raddr_w;
	reg [NS-1:0] b0_we_q;
	wire [NS-1:0] b1_we_w, b2_we_w, b3_we_w;
	(* extract_reset = "no" *) reg [RAW_AW-1:0] b0_waddr_q;
	wire [RAW_AW-1:0] b1_waddr_w, b2_waddr_w, b3_waddr_w;
	(* extract_reset = "no" *) reg [LB-1:0] b_wdata_q;
	(* extract_reset = "no" *) reg [IW-1:0] mline_set_s01_q;
	wire [IW-1:0] mline_set_s23_w;
	(* extract_reset = "no" *) reg [IW-1:0] mline_set_q;
	(* extract_reset = "no" *) reg [1:0] fill_way_q;
	(* extract_reset = "no" *) reg [TW-1:0] mline_tag_s01_q;
	wire [TW-1:0] mline_tag_s23_w;
	reg [WAYS-1:0] tag_we_s01_q;
	wire [WAYS-1:0] tag_we_s23_w;
	(* extract_reset = "no" *) reg err_match_s0_q;
	wire [2:0] err_match_hi_w;

	/* Tag read and compare pipeline registers */
	wire [TW-1:0] s0_tag_rdata [0:WAYS-1];
	wire [TW-1:0] s1_tag_rdata [0:WAYS-1];
	wire [TW-1:0] s2_tag_rdata [0:WAYS-1];
	wire [TW-1:0] s3_tag_rdata [0:WAYS-1];
	(* extract_reset = "no" *) reg [TW-1:0] s0_tag_w_q [0:WAYS-1];
	reg [WAYS-1:0] s0_vld_q;
	localparam integer N_P4 = (NSETS > 32) ? (NSETS / 32) : 1;
	(* extract_reset = "no" *) reg [WAYS-1:0] s0_vld4_q [0:N_P4-1];
	reg [WAYS-1:0] s0_hit_w_q;
	reg            s0_need_q;
	wire [WAYS-1:0] s1_hit_w_w, s2_hit_w_w, s3_hit_w_w;
	wire            s1_need_w, s2_need_w, s3_need_w;

	/* Pre-decoded group enables and one-hot set/way masks for vld and plru (fanout <= 16) */
	(* extract_reset = "no" *) reg [2:0]  rd_plru_old0;
	(* extract_reset = "no" *) reg        rd_plru_en0_w;
	(* extract_reset = "no" *) reg [NGRPS-1:0] lex_plru_grp_en0;
	(* extract_reset = "no" *) reg [3:0]  lex_set_oh0   [0:REPS-1];
	(* extract_reset = "no" *) reg [2:0]  lex_plru_new0 [0:REPS-1];
	wire [NGRPS-1:0] lex_plru_grp_en1_w, lex_plru_grp_en2_w, lex_plru_grp_en3_w;
	wire [3:0] lex_set_oh1_w [0:REPS-1];
	wire [3:0] lex_set_oh2_w [0:REPS-1];
	wire [3:0] lex_set_oh3_w [0:REPS-1];
	wire [2:0] lex_plru_new1_w [0:REPS-1];
	wire [2:0] lex_plru_new2_w [0:REPS-1];
	wire [2:0] lex_plru_new3_w [0:REPS-1];

	(* extract_reset = "no" *) reg [2:0]  mw_plru_pre;
	reg [NGRPS-1:0] mw_vld_grp_en, mw_plru_grp_en;
	(* extract_reset = "no" *) reg [3:0]  mw_vld_set_oh  [0:REPS-1];
	(* extract_reset = "no" *) reg [3:0]  mw_plru_set_oh [0:REPS-1];
	(* extract_reset = "no" *) reg [3:0]  mw_way_oh      [0:REPS-1];
	(* extract_reset = "no" *) reg [REPS*4-1:0] drop_q_rep;
	(* extract_reset = "no" *) reg [2:0]  mw_plru_new    [0:REPS-1];

	(* extract_reset = "no", ram_style = "registers" *) reg [WAYS-1:0] vld [0:NSETS-1];
	(* extract_reset = "no", ram_style = "registers" *) reg [2:0] plru [0:NSETS-1];

	reg [12:0] st;
	reg st_idle_prep_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg ta_ready_r;
	reg tc_valid_r;
	reg req_valid_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [1:0] lane;
	reg drop;
	(* extract_reset = "no" *) reg [ADDR_W-LINE_SHIFT-1:0] mline;
	(* extract_reset = "no" *) reg [IW-1:0] mline_set_v0, mline_set_v1, mline_set_v2, mline_set_v3;
	(* extract_reset = "no" *) reg [IW-1:0] mline_set_p0, mline_set_p1, mline_set_p2;
	localparam integer P4_BITS = (IW > 5) ? (IW - 5) : 1;
	(* extract_reset = "no" *) reg [N_P4-1:0] mline_vld4_q0, mline_vld4_q1, mline_vld4_q2, mline_vld4_q3;
	(* extract_reset = "no" *) reg [N_P4-1:0] mline_plru4_q0, mline_plru4_q1, mline_plru4_q2;
	(* extract_reset = "no" *) reg [1:0] miss_slot;
	reg slot_err_s0;
	wire [2:0] slot_err_hi_w;
	wire [3:0] slot_err = {slot_err_hi_w, slot_err_s0};
	(* extract_reset = "no" *) reg [127:0] ta_addr_s0_q;

	/* Current lane slot registers to decouple lane index fanout */
	(* extract_reset = "no" *) reg [ADDR_W-1:0] cur_a0;
	wire [ADDR_W-1:0] cur_a1_w, cur_a2_w, cur_a3_w;
	(* extract_reset = "no" *) reg cur_bord0;
	wire cur_bord1_w, cur_bord2_w, cur_bord3_w;
	(* extract_reset = "no" *) reg cur_mask;

	/* Pipeline registers from LANE_CHECK to LANE_READ */
	(* extract_reset = "no" *) reg [IW-1:0] rd_set0_b0, rd_set0_b1, rd_set0_b2, rd_set0_cmp;
	(* extract_reset = "no" *) reg [1:0]    rd_set0_oh;
	(* extract_reset = "no" *) reg [IW-1:2] rd_set0_grp;
	(* extract_reset = "no" *) reg [1:0]    rd_way0;
	(* extract_reset = "no" *) reg          rd_hit0;
	(* extract_reset = "no" *) reg [WW-1:0] rd_pw0_lo, rd_pw0_hi;
	(* extract_reset = "no" *) reg [1:0]    rd_pby0;
	(* extract_reset = "no" *) reg          rd_border0;
	(* extract_reset = "no" *) reg          rd_use0;
	(* extract_reset = "no" *) reg [1:0]    rd_lane;

	/* Registered per-slot controls in LANE_FETCH (1 cycle before LANE_EXTRACT) */
	(* extract_reset = "no" *) reg braw_c_lo0, braw_c_lo1, braw_c_hi0, braw_c_hi1, braw_c_hi2, braw_c_hi3;
	(* extract_reset = "no" *) reg [WW-1:0] f_pw_b0_q [0:NT-1];
	(* extract_reset = "no" *) reg [WW-1:0] f_pw_b1_q [0:NT-1];
	(* extract_reset = "no" *) reg [WW-1:0] f_pw_b2_q [0:NT-1];
	(* extract_reset = "no" *) reg [WW-1:0] f_pw_b3_q [0:NT-1];
	(* extract_reset = "no" *) reg [1:0]    f_b0_sel_lo_q [0:NT-1], f_b0_sel_hi_q [0:NT-1];
	(* extract_reset = "no" *) reg          f_b1_sel_q [0:NT-1], f_b1_zero_q [0:NT-1], f_b23_zero_q [0:NT-1];
	(* extract_reset = "no" *) reg [1:0]    f_pb_q    [0:NT-1];
	(* extract_reset = "no" *) reg [7:0]    f_use_q   [0:NT-1];
	(* extract_reset = "no" *) reg [31:0]   f_braw_q  [0:NT-1];

	/* Quad controls */
	wire bil = tc_ctl[0];
	wire [1:0] lsl = (tc_ctl[26:25] == 2'd1) ? 2'd1 :
	                 (tc_ctl[26:25] == 2'd2) ? 2'd3 : 2'd0;

	/* 4 slot addresses for current lane */
	wire [ADDR_W-1:0] a0 = cur_a0;
	wire [ADDR_W-1:0] a1 = cur_a1_w;
	wire [ADDR_W-1:0] a2 = cur_a2_w;
	wire [ADDR_W-1:0] a3 = cur_a3_w;

	wire border0 = cur_bord0;
	wire border1 = cur_bord1_w;
	wire border2 = cur_bord2_w;
	wire border3 = cur_bord3_w;

	wire [WW-1:0] pw0 = a0[2 +: WW];
	wire [WW-1:0] pw1 = a1[2 +: WW];
	wire [WW-1:0] pw2 = a2[2 +: WW];
	wire [WW-1:0] pw3 = a3[2 +: WW];

	wire [1:0] pby0 = a0[1:0];
	wire [1:0] pby1 = a1[1:0];
	wire [1:0] pby2 = a2[1:0];
	wire [1:0] pby3 = a3[1:0];

	wire [3:0] use_slot;
	assign use_slot[0] = cur_mask;
	assign use_slot[1] = (ONE_TAP == 0) && cur_mask && (bil || (tc_ctl[26:25] != 2'd0));
	assign use_slot[2] = (ONE_TAP == 0) && cur_mask && (bil || (tc_ctl[26:25] == 2'd2));
	assign use_slot[3] = (ONE_TAP == 0) && cur_mask && (bil || (tc_ctl[26:25] == 2'd2));

	/* Set indices and tags for the 4 slots */
	wire [IW-1:0] s0_set = a0[LINE_SHIFT +: IW];
	wire [IW-1:0] s1_set = a1[LINE_SHIFT +: IW];
	wire [IW-1:0] s2_set = a2[LINE_SHIFT +: IW];
	wire [IW-1:0] s3_set = a3[LINE_SHIFT +: IW];

	wire [TW-1:0] s0_tag = a0[ADDR_W-1 -: TW];
	wire [TW-1:0] s1_tag = a1[ADDR_W-1 -: TW];
	wire [TW-1:0] s2_tag = a2[ADDR_W-1 -: TW];
	wire [TW-1:0] s3_tag = a3[ADDR_W-1 -: TW];

	/* Tag hit detection across 4 ways (from registered LANE_CMP outputs) */
	wire s0_hit  = |s0_hit_w_q;
	wire [1:0] s0_way = s0_hit_w_q[3] ? 2'd3 : s0_hit_w_q[2] ? 2'd2 : s0_hit_w_q[1] ? 2'd1 : 2'd0;

	wire s1_hit  = |s1_hit_w_w;
	wire [1:0] s1_way = s1_hit_w_w[3] ? 2'd3 : s1_hit_w_w[2] ? 2'd2 : s1_hit_w_w[1] ? 2'd1 : 2'd0;

	wire s2_hit  = |s2_hit_w_w;
	wire [1:0] s2_way = s2_hit_w_w[3] ? 2'd3 : s2_hit_w_w[2] ? 2'd2 : s2_hit_w_w[1] ? 2'd1 : 2'd0;

	wire s3_hit  = |s3_hit_w_w;
	wire [1:0] s3_way = s3_hit_w_w[3] ? 2'd3 : s3_hit_w_w[2] ? 2'd2 : s3_hit_w_w[1] ? 2'd1 : 2'd0;

	/* Miss determination (fanout-bounded) */
	wire s0_miss = s0_need_q && !s0_hit;
	wire s1_miss = (ONE_TAP == 0) && s1_need_w && !s1_hit;
	wire s2_miss = (ONE_TAP == 0) && s2_need_w && !s2_hit;
	wire s3_miss = (ONE_TAP == 0) && s3_need_w && !s3_hit;
	wire any_miss = (ONE_TAP != 0) ? s0_miss : (s0_miss || s1_miss || s2_miss || s3_miss);

	wire [1:0] miss_slot_next;
	wire [ADDR_W-LINE_SHIFT-1:0] miss_line_next;
	generate
	if (ONE_TAP != 0) begin : g_miss_one
		assign miss_slot_next = 2'd0;
		assign miss_line_next = a0[ADDR_W-1:LINE_SHIFT];
	end else begin : g_miss_full
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		wire [1:0] miss_slot_next_i  = s0_miss ? 2'd0 : s1_miss ? 2'd1 : s2_miss ? 2'd2 : 2'd3;
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		wire [1:0] miss_slot_next_s0 = s0_miss ? 2'd0 : s1_miss ? 2'd1 : s2_miss ? 2'd2 : 2'd3;
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		wire [1:0] miss_slot_next_s1 = s0_miss ? 2'd0 : s1_miss ? 2'd1 : s2_miss ? 2'd2 : 2'd3;
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		wire [1:0] miss_slot_next_s2 = s0_miss ? 2'd0 : s1_miss ? 2'd1 : s2_miss ? 2'd2 : 2'd3;
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		wire [1:0] miss_slot_next_s3 = s0_miss ? 2'd0 : s1_miss ? 2'd1 : s2_miss ? 2'd2 : 2'd3;

		wire [6:0] miss_line_next_0 =
			(miss_slot_next_s0 == 2'd0) ? a0[LINE_SHIFT + 0  +: 7] :
			(miss_slot_next_s0 == 2'd1) ? a1[LINE_SHIFT + 0  +: 7] :
			(miss_slot_next_s0 == 2'd2) ? a2[LINE_SHIFT + 0  +: 7] :
			                              a3[LINE_SHIFT + 0  +: 7];
		wire [6:0] miss_line_next_1 =
			(miss_slot_next_s1 == 2'd0) ? a0[LINE_SHIFT + 7  +: 7] :
			(miss_slot_next_s1 == 2'd1) ? a1[LINE_SHIFT + 7  +: 7] :
			(miss_slot_next_s1 == 2'd2) ? a2[LINE_SHIFT + 7  +: 7] :
			                              a3[LINE_SHIFT + 7  +: 7];
		wire [6:0] miss_line_next_2 =
			(miss_slot_next_s2 == 2'd0) ? a0[LINE_SHIFT + 14 +: 7] :
			(miss_slot_next_s2 == 2'd1) ? a1[LINE_SHIFT + 14 +: 7] :
			(miss_slot_next_s2 == 2'd2) ? a2[LINE_SHIFT + 14 +: 7] :
			                              a3[LINE_SHIFT + 14 +: 7];
		wire [ADDR_W-LINE_SHIFT-22:0] miss_line_next_3 =
			(miss_slot_next_s3 == 2'd0) ? a0[ADDR_W-1 : LINE_SHIFT + 21] :
			(miss_slot_next_s3 == 2'd1) ? a1[ADDR_W-1 : LINE_SHIFT + 21] :
			(miss_slot_next_s3 == 2'd2) ? a2[ADDR_W-1 : LINE_SHIFT + 21] :
			                              a3[ADDR_W-1 : LINE_SHIFT + 21];
		assign miss_slot_next = miss_slot_next_i;
		assign miss_line_next = {miss_line_next_3, miss_line_next_2, miss_line_next_1, miss_line_next_0};
	end
	endgenerate

	/* 4 Banks read concurrently for the 4 slots */
	wire [IW-1:0] b0_set = s0_set;
	wire [1:0]    b0_way = s0_way;
	wire [IW-1:0] b1_set = s1_set;
	wire [1:0]    b1_way = s1_way;
	wire [IW-1:0] b2_set = s2_set;
	wire [1:0]    b2_way = s2_way;
	wire [IW-1:0] b3_set = s3_set;
	wire [1:0]    b3_way = s3_way;

	/* 4 Banks read addresses */
	wire [RAW_AW-1:0] b0_raddr = {b0_set, b0_way};
	wire [RAW_AW-1:0] b1_raddr = {b1_set, b1_way};
	wire [RAW_AW-1:0] b2_raddr = {b2_set, b2_way};
	wire [RAW_AW-1:0] b3_raddr = {b3_set, b3_way};

	/* Crossbar output to slots (directly from clean registered BRAM output) */
	wire [LB-1:0] slot_line_arr [0:3];
	assign slot_line_arr[0] = q0_reg;
	assign slot_line_arr[1] = q1_w;
	assign slot_line_arr[2] = q2_w;
	assign slot_line_arr[3] = q3_w;

	/* Per-slot fanout-isolated texel extraction (<= 4 LUTs, <= 16 loads per FF) */
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire [31:0] tex_masked_ln [0:3][0:NT-1];
	genvar gt, gb, gl;
	generate
	for (gt = 0; gt < NT; gt = gt + 1) begin : g_tex_slot
		wire [7:0] wd_b0, wd_b1, wd_b2, wd_b3;
		if (WW == 4) begin : g_ww4_lut
			for (gb = 0; gb < 8; gb = gb + 1) begin : g_bit
				localparam [2:0] B3 = gb[2:0];
				wire [3:0] b0_grp = {
					slot_line_arr[gt][{2'd3, f_pw_b0_q[gt][1:0], 2'd0, B3}],
					slot_line_arr[gt][{2'd2, f_pw_b0_q[gt][1:0], 2'd0, B3}],
					slot_line_arr[gt][{2'd1, f_pw_b0_q[gt][1:0], 2'd0, B3}],
					slot_line_arr[gt][{2'd0, f_pw_b0_q[gt][1:0], 2'd0, B3}]
				};
				wire [3:0] b1_grp = {
					slot_line_arr[gt][{2'd3, f_pw_b1_q[gt][1:0], 2'd1, B3}],
					slot_line_arr[gt][{2'd2, f_pw_b1_q[gt][1:0], 2'd1, B3}],
					slot_line_arr[gt][{2'd1, f_pw_b1_q[gt][1:0], 2'd1, B3}],
					slot_line_arr[gt][{2'd0, f_pw_b1_q[gt][1:0], 2'd1, B3}]
				};
				wire [3:0] b2_grp = {
					slot_line_arr[gt][{2'd3, f_pw_b2_q[gt][1:0], 2'd2, B3}],
					slot_line_arr[gt][{2'd2, f_pw_b2_q[gt][1:0], 2'd2, B3}],
					slot_line_arr[gt][{2'd1, f_pw_b2_q[gt][1:0], 2'd2, B3}],
					slot_line_arr[gt][{2'd0, f_pw_b2_q[gt][1:0], 2'd2, B3}]
				};
				wire [3:0] b3_grp = {
					slot_line_arr[gt][{2'd3, f_pw_b3_q[gt][1:0], 2'd3, B3}],
					slot_line_arr[gt][{2'd2, f_pw_b3_q[gt][1:0], 2'd3, B3}],
					slot_line_arr[gt][{2'd1, f_pw_b3_q[gt][1:0], 2'd3, B3}],
					slot_line_arr[gt][{2'd0, f_pw_b3_q[gt][1:0], 2'd3, B3}]
				};
				assign wd_b0[gb] = b0_grp[f_pw_b0_q[gt][3:2]];
				assign wd_b1[gb] = b1_grp[f_pw_b1_q[gt][3:2]];
				assign wd_b2[gb] = b2_grp[f_pw_b2_q[gt][3:2]];
				assign wd_b3[gb] = b3_grp[f_pw_b3_q[gt][3:2]];
			end
		end else begin : g_ww_gen
			assign wd_b0 = slot_line_arr[gt][{f_pw_b0_q[gt], 5'd0}  +: 8];
			assign wd_b1 = slot_line_arr[gt][{f_pw_b1_q[gt], 5'd8}  +: 8];
			assign wd_b2 = slot_line_arr[gt][{f_pw_b2_q[gt], 5'd16} +: 8];
			assign wd_b3 = slot_line_arr[gt][{f_pw_b3_q[gt], 5'd24} +: 8];
		end
		for (gl = 0; gl < 4; gl = gl + 1) begin : g_ln_rep
			wire [3:0] tx_b0_lo = (f_b0_sel_lo_q[gt] == 2'd0) ? wd_b0[3:0] :
			                                         (f_b0_sel_lo_q[gt] == 2'd1) ? wd_b1[3:0] :
			                                         (f_b0_sel_lo_q[gt] == 2'd2) ? wd_b2[3:0] : wd_b3[3:0];
			wire [3:0] tx_b0_hi = (f_b0_sel_hi_q[gt] == 2'd0) ? wd_b0[7:4] :
			                                         (f_b0_sel_hi_q[gt] == 2'd1) ? wd_b1[7:4] :
			                                         (f_b0_sel_hi_q[gt] == 2'd2) ? wd_b2[7:4] : wd_b3[7:4];
			wire [7:0] tx_b0 = {tx_b0_hi, tx_b0_lo};
			wire [7:0] tx_b1 = f_b1_sel_q[gt] ? wd_b3 : wd_b1;
			wire [31:0] tm_w;
			assign tm_w[3:0]   = !f_use_q[gt][0] ? 4'd0 : f_pb_q[gt][0] ? f_braw_q[gt][3:0]   : tx_b0[3:0];
			assign tm_w[7:4]   = !f_use_q[gt][1] ? 4'd0 : f_pb_q[gt][0] ? f_braw_q[gt][7:4]   : tx_b0[7:4];
			assign tm_w[11:8]  = f_pb_q[gt][0] ? (f_use_q[gt][2] ? f_braw_q[gt][11:8]  : 4'd0) : f_b1_zero_q[gt]  ? 4'd0 : tx_b1[3:0];
			assign tm_w[15:12] = f_pb_q[gt][0] ? (f_use_q[gt][3] ? f_braw_q[gt][15:12] : 4'd0) : f_b1_zero_q[gt]  ? 4'd0 : tx_b1[7:4];
			assign tm_w[19:16] = f_pb_q[gt][1] ? (f_use_q[gt][4] ? f_braw_q[gt][19:16] : 4'd0) : f_b23_zero_q[gt] ? 4'd0 : wd_b2[3:0];
			assign tm_w[23:20] = f_pb_q[gt][1] ? (f_use_q[gt][5] ? f_braw_q[gt][23:20] : 4'd0) : f_b23_zero_q[gt] ? 4'd0 : wd_b2[7:4];
			assign tm_w[27:24] = f_pb_q[gt][1] ? (f_use_q[gt][6] ? f_braw_q[gt][27:24] : 4'd0) : f_b23_zero_q[gt] ? 4'd0 : wd_b3[3:0];
			assign tm_w[31:28] = f_pb_q[gt][1] ? (f_use_q[gt][7] ? f_braw_q[gt][31:28] : 4'd0) : f_b23_zero_q[gt] ? 4'd0 : wd_b3[7:4];
			assign tex_masked_ln[gl][gt] = tm_w;
		end
	end
	endgenerate
`else
	wire [31:0] tex_masked [0:NT-1];
	genvar gt;
	generate
	for (gt = 0; gt < NT; gt = gt + 1) begin : g_tex_slot
		wire [7:0] wd_b0 = slot_line_arr[gt][{f_pw_b0_q[gt], 5'd0}  +: 8];
		wire [7:0] wd_b1 = slot_line_arr[gt][{f_pw_b1_q[gt], 5'd8}  +: 8];
		wire [7:0] wd_b2 = slot_line_arr[gt][{f_pw_b2_q[gt], 5'd16} +: 8];
		wire [7:0] wd_b3 = slot_line_arr[gt][{f_pw_b3_q[gt], 5'd24} +: 8];
		wire [3:0] tx_b0_lo = (f_b0_sel_lo_q[gt] == 2'd0) ? wd_b0[3:0] :
		                      (f_b0_sel_lo_q[gt] == 2'd1) ? wd_b1[3:0] :
		                      (f_b0_sel_lo_q[gt] == 2'd2) ? wd_b2[3:0] : wd_b3[3:0];
		wire [3:0] tx_b0_hi = (f_b0_sel_hi_q[gt] == 2'd0) ? wd_b0[7:4] :
		                      (f_b0_sel_hi_q[gt] == 2'd1) ? wd_b1[7:4] :
		                      (f_b0_sel_hi_q[gt] == 2'd2) ? wd_b2[7:4] : wd_b3[7:4];
		wire [7:0] tx_b0 = {tx_b0_hi, tx_b0_lo};
		wire [7:0] tx_b1 = f_b1_sel_q[gt] ? wd_b3 : wd_b1;
		assign tex_masked[gt][3:0]   = !f_use_q[gt][0] ? 4'd0 : f_pb_q[gt][0] ? f_braw_q[gt][3:0]   : tx_b0[3:0];
		assign tex_masked[gt][7:4]   = !f_use_q[gt][1] ? 4'd0 : f_pb_q[gt][0] ? f_braw_q[gt][7:4]   : tx_b0[7:4];
		assign tex_masked[gt][11:8]  = f_pb_q[gt][0] ? (f_use_q[gt][2] ? f_braw_q[gt][11:8]  : 4'd0) : f_b1_zero_q[gt]  ? 4'd0 : tx_b1[3:0];
		assign tex_masked[gt][15:12] = f_pb_q[gt][0] ? (f_use_q[gt][3] ? f_braw_q[gt][15:12] : 4'd0) : f_b1_zero_q[gt]  ? 4'd0 : tx_b1[7:4];
		assign tex_masked[gt][19:16] = f_pb_q[gt][1] ? (f_use_q[gt][4] ? f_braw_q[gt][19:16] : 4'd0) : f_b23_zero_q[gt] ? 4'd0 : wd_b2[3:0];
		assign tex_masked[gt][23:20] = f_pb_q[gt][1] ? (f_use_q[gt][5] ? f_braw_q[gt][23:20] : 4'd0) : f_b23_zero_q[gt] ? 4'd0 : wd_b2[7:4];
		assign tex_masked[gt][27:24] = f_pb_q[gt][1] ? (f_use_q[gt][6] ? f_braw_q[gt][27:24] : 4'd0) : f_b23_zero_q[gt] ? 4'd0 : wd_b3[3:0];
		assign tex_masked[gt][31:28] = f_pb_q[gt][1] ? (f_use_q[gt][7] ? f_braw_q[gt][31:28] : 4'd0) : f_b23_zero_q[gt] ? 4'd0 : wd_b3[7:4];
	end
	endgenerate
`endif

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

	function [3:0] dec2to4;
		input [1:0] x;
		begin
			case (x)
			2'd0: dec2to4 = 4'b0001;
			2'd1: dec2to4 = 4'b0010;
			2'd2: dec2to4 = 4'b0100;
			2'd3: dec2to4 = 4'b1000;
			endcase
		end
	endfunction

	wire [1:0] nxt_lane = {lane[1] ^ lane[0], ~lane[0]};
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [23:0] no_more_lanes_q;
	wire no_more_next = (lane == 2'd0) ? (tc_mask[3:2] == 2'b00) :
	                    (lane == 2'd1) ? !tc_mask[3] : 1'b1;

	assign ta_ready = ta_ready_r;
	assign tc_valid = tc_valid_r;
	assign cache_busy = !st[IDLE] || st_idle_prep_r || tc_valid_r;
	assign req_valid = req_valid_r;
	assign req_write = 1'b0;
	assign req_line = mline;
	assign req_be = {LINE_BYTES{1'b0}};
	assign req_wdata = {LB{1'b0}};
	assign req_tag = 8'd0;

	wire [IW-1:0] mline_set = mline[IW-1:0];
	wire [3:0] mline_vld_cur;
	wire [2:0] mline_plru_cur;
	generate
		if (IW > 5) begin : g_p4_hi
			wire [P4_BITS-1:0] mline_hi_v0 = mline_set_v0[IW-1:5];
			wire [P4_BITS-1:0] mline_hi_v1 = mline_set_v1[IW-1:5];
			wire [P4_BITS-1:0] mline_hi_v2 = mline_set_v2[IW-1:5];
			wire [P4_BITS-1:0] mline_hi_v3 = mline_set_v3[IW-1:5];
			wire [P4_BITS-1:0] mline_hi_p0 = mline_set_p0[IW-1:5];
			wire [P4_BITS-1:0] mline_hi_p1 = mline_set_p1[IW-1:5];
			wire [P4_BITS-1:0] mline_hi_p2 = mline_set_p2[IW-1:5];
			assign mline_vld_cur  = {mline_vld4_q3[mline_hi_v3], mline_vld4_q2[mline_hi_v2],
			                         mline_vld4_q1[mline_hi_v1], mline_vld4_q0[mline_hi_v0]};
			assign mline_plru_cur = {mline_plru4_q2[mline_hi_p2], mline_plru4_q1[mline_hi_p1], mline_plru4_q0[mline_hi_p0]};
		end else begin : g_p4_1
			assign mline_vld_cur  = {mline_vld4_q3[0], mline_vld4_q2[0], mline_vld4_q1[0], mline_vld4_q0[0]};
			assign mline_plru_cur = {mline_plru4_q2[0], mline_plru4_q1[0], mline_plru4_q0[0]};
		end
	endgenerate
	wire [WAYS-1:0] s0_vld4_cur;
	generate
		if (IW > 5) begin : g_vld4_hi
			assign s0_vld4_cur = s0_vld4_q[s0_set[IW-1:5]];
		end else begin : g_vld4_1
			assign s0_vld4_cur = s0_vld4_q[0];
		end
	endgenerate
	/* Flat 2-level SOP victim & PLRU update (<= 7 FO4) */
	wire mv0 = mline_vld_cur[0], mv1 = mline_vld_cur[1], mv2 = mline_vld_cur[2], mv3 = mline_vld_cur[3];
	wire mp0 = mline_plru_cur[0], mp1 = mline_plru_cur[1], mp2 = mline_plru_cur[2];
	wire fill_way_1 = mv0 && mv1 && (!mv2 || !mv3 || mp0);
	wire fill_way_0 = (mv0 && !mv1) || (mv0 && mv1 && mv2 && (!mv3 || (!mp0 && mp1) || (mp0 && mp2)));
	wire [1:0] fill_way = {fill_way_1, fill_way_0};
	wire [2:0] mw_plru_next = {
		(!mv0 || !mv1) ? mp2 : (!mv2 ? 1'b1 : (!mv3 ? 1'b0 : (!mp0 ? mp2 : !mp2))),
		(!mv0) ? 1'b1 : (!mv1 ? 1'b0 : ((!mv2 || !mv3 || mp0) ? mp1 : !mp1)),
		!fill_way_1
	};
	wire [RAW_AW-1:0] b_waddr = {mline_set, fill_way};

	/* Tag BRAMs: 1 or 4 slots x 4 ways (Clean single-cycle memory: 0 LUTs on ADDR and DOUT) */
	genvar gw;
	generate
	for (gw = 0; gw < WAYS; gw = gw + 1) begin : g_tag_bram
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		am_bram_sdp #(.W(TW), .ADDR_W(IW)) u_tag_s0 (
			.clk(clk), .we(tag_we_s01_q[gw]), .waddr(mline_set_s01_q), .wdata(mline_tag_s01_q),
			.re(1'b1), .raddr(s0_set), .rdata(s0_tag_rdata[gw])
		);
		if (ONE_TAP == 0) begin : g_tag_s123
`ifndef SYNTH_KINTEX_ULTRASCALE
			
`endif
			am_bram_sdp #(.W(TW), .ADDR_W(IW)) u_tag_s1 (
				.clk(clk), .we(tag_we_s01_q[gw]), .waddr(mline_set_s01_q), .wdata(mline_tag_s01_q),
				.re(1'b1), .raddr(s1_set), .rdata(s1_tag_rdata[gw])
			);
`ifndef SYNTH_KINTEX_ULTRASCALE
			
`endif
			am_bram_sdp #(.W(TW), .ADDR_W(IW)) u_tag_s2 (
				.clk(clk), .we(tag_we_s23_w[gw]), .waddr(mline_set_s23_w), .wdata(mline_tag_s23_w),
				.re(1'b1), .raddr(s2_set), .rdata(s2_tag_rdata[gw])
			);
`ifndef SYNTH_KINTEX_ULTRASCALE
			
`endif
			am_bram_sdp #(.W(TW), .ADDR_W(IW)) u_tag_s3 (
				.clk(clk), .we(tag_we_s23_w[gw]), .waddr(mline_set_s23_w), .wdata(mline_tag_s23_w),
				.re(1'b1), .raddr(s3_set), .rdata(s3_tag_rdata[gw])
			);
		end else begin : g_no_tag_s123
			assign s1_tag_rdata[gw] = {TW{1'b0}};
			assign s2_tag_rdata[gw] = {TW{1'b0}};
			assign s3_tag_rdata[gw] = {TW{1'b0}};
		end
	end
	endgenerate

	/* Data banks instantiated via 64-bit am_bram_sdp slices (1 RAMB36 per slice, fanout <= 8) */
	genvar gs;
	generate
	for (gs = 0; gs < NS; gs = gs + 1) begin : g_bank_slices
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		am_bram_sdp #(.W(64), .ADDR_W(RAW_AW)) u_bram_b0 (
			.clk(clk), .we(b0_we_q[gs]), .waddr(b0_waddr_q), .wdata(b_wdata_q[gs*64 +: 64]),
			.re(1'b1), .raddr(b0_raddr_q), .rdata(bank_q0[gs*64 +: 64])
		);
		if (NBANKS > 1 && ONE_TAP == 0) begin : g_b1
`ifndef SYNTH_KINTEX_ULTRASCALE
			
`endif
			am_bram_sdp #(.W(64), .ADDR_W(RAW_AW)) u_bram_b1 (
				.clk(clk), .we(b1_we_w[gs]), .waddr(b1_waddr_w), .wdata(b_wdata_q[gs*64 +: 64]),
				.re(1'b1), .raddr(b1_raddr_w), .rdata(bank_q1[gs*64 +: 64])
			);
		end else begin : g_b1_shared
			assign bank_q1[gs*64 +: 64] = bank_q0[gs*64 +: 64];
		end
		if (NBANKS > 2 && ONE_TAP == 0) begin : g_b23
`ifndef SYNTH_KINTEX_ULTRASCALE
			
`endif
			am_bram_sdp #(.W(64), .ADDR_W(RAW_AW)) u_bram_b2 (
				.clk(clk), .we(b2_we_w[gs]), .waddr(b2_waddr_w), .wdata(b_wdata_q[gs*64 +: 64]),
				.re(1'b1), .raddr(b2_raddr_w), .rdata(bank_q2[gs*64 +: 64])
			);
`ifndef SYNTH_KINTEX_ULTRASCALE
			
`endif
			am_bram_sdp #(.W(64), .ADDR_W(RAW_AW)) u_bram_b3 (
				.clk(clk), .we(b3_we_w[gs]), .waddr(b3_waddr_w), .wdata(b_wdata_q[gs*64 +: 64]),
				.re(1'b1), .raddr(b3_raddr_w), .rdata(bank_q3[gs*64 +: 64])
			);
		end else begin : g_b23_shared
			assign bank_q2[gs*64 +: 64] = bank_q0[gs*64 +: 64];
			assign bank_q3[gs*64 +: 64] = bank_q1[gs*64 +: 64];
		end
	end
	endgenerate

	/* Fanout-decoupled registered enables (dont_touch prevents opt_merge) */
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [3:0]        inv_l1_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [NGRPS-1:0]  inv_l2_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [7:0]        inv_ctl_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [13:0]       idle_prep_l1_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [63:0]       st_cap_a_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [63:0]       st_cap_clr_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [63:0]       tex_we_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [7:0]        st_cap_wts_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [15:0]       st_cap_val_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [21:0]       st_cap_meta_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [19:0]       st_cap_cur_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [13:0]       st_mwait_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [19:0]       cur_step_rd_r, cur_step_ex_r, cur_step_msk_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [1:0]        nxt_lane_r [0:23];
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [11:0]       mreq_ce_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [3:0]        rd_lane_lfetch_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [3:0]        st_lfetch_r;

	wire [19:0] cur_ce_s;
	wire [19:0] cur_step_g;

`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [2:0]  lchk_en;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire [3:0]  lfetch_en = {4{st[LANE_WAIT]}};
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [28:0] lchk_ce;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [3:0]  lwait_ce;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [2*REPS-1:0] lfetch_ce_rd;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [REPS-1:0]   lfetch_ce_grp;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [11:0]       lfetch_ce_f;
	wire        rsp_ok_w     = rsp_valid && !rsp_error;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire        mwait_ok_st  = st_mwait_r[0]  && rsp_ok_w;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire        mwait_ok_we0 = st_mwait_r[1]  && rsp_ok_w;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire        mwait_ok_we1 = st_mwait_r[2]  && rsp_ok_w;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire        mwait_ok_we2 = st_mwait_r[11] && rsp_ok_w;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire        mwait_ok_drp = st_mwait_r[12] && rsp_ok_w;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire        mwait_ok_pls = st_mwait_r[13] && rsp_ok_w;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire [REPS-1:0] mwait_ok_w;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire [REPS-1:0] mwait_ok_g;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire        mwait_err_a = st[MWAIT] && rsp_valid && rsp_error;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire        mwait_err_b = st[MWAIT] && rsp_valid && rsp_error;

`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire [3:0] ce_lw_vld4 = {4{st[LANE_TAG_RD] && cur_mask}};
	genvar gi;
	generate
	for (gi = 0; gi < REPS; gi = gi + 1) begin : g_mwait_ok
		assign mwait_ok_w[gi] = st_mwait_r[3 + gi] && rsp_ok_w;
		assign mwait_ok_g[gi] = st_mwait_r[7 + gi] && rsp_ok_w;
	end
	for (gi = 0; gi < 20; gi = gi + 1) begin : g_cur_ce
		assign cur_step_g[gi] = !no_more_lanes_q[4 + gi] && (cur_step_ex_r[gi] || (cur_step_rd_r[gi] && !cur_step_msk_r[gi]));
		assign cur_ce_s[gi]   = st_cap_cur_r[gi] || cur_step_g[gi];
	end
	endgenerate

`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire [1:0] ta_ctl2_b = {2{ta_ctl[2]}};
	(* extract_reset = "no" *) reg [3:0] ta_addr_cy_s0_q;
	(* extract_reset = "no" *) reg [15:0] ta_tbuf_hi_q;
	always @(posedge clk) begin
		if (st_cap_meta_r[0]) begin
			ta_addr_cy_s0_q <= {ta_addr_cy[12], ta_addr_cy[8], ta_addr_cy[4], ta_addr_cy[0]};
			ta_tbuf_hi_q    <= ta_tbuf_hi;
		end
	end

	/* Upper address bits for slot 0 (narrowed to ADDR_W - 32 bits) */
	wire [HI_W-1:0] ta_base_hi_q_w;
	generate
	if (ADDR_W > 32) begin : g_cur_hi_s0
		(* extract_reset = "no" *) reg [HI_W-1:0] ta_base_hi_q;
		always @(posedge clk) begin
			if (st_cap_meta_r[0])
				ta_base_hi_q <= ta_base_hi[HI_W-1:0];
		end
		assign ta_base_hi_q_w = ta_base_hi_q;
		wire [HI_W-1:0] ta_bhi_0 = st_cap_cur_r[4] ? ta_base_hi[HI_W-1:0] : ta_base_hi_q;
		wire [3:0]  tbhi_0   = st_cap_cur_r[4] ? ta_tbuf_hi[3:0] : ta_tbuf_hi_q[{nxt_lane_r[4], 2'b00} +: 4];
		wire [31:0] tbhi_0_32 = {28'd0, tbhi_0};
		wire cy_0 = st_cap_cur_r[4] ? ta_addr_cy[0] : ta_addr_cy_s0_q[nxt_lane_r[4]];
		wire [HI_W-1:0] ta_bhi_0_p1;
		wire bhi0_co_un;
		am_add #(.W(HI_W)) u_bhi0 (.a(ta_bhi_0), .b(tbhi_0_32[HI_W-1:0]), .ci(cy_0), .s(ta_bhi_0_p1), .co(bhi0_co_un));
		always @(posedge clk) begin
			if (cur_ce_s[4]) cur_a0[ADDR_W-1:32] <= ta_bhi_0_p1;
		end
		wire unused_bhi0 = &{1'b0, bhi0_co_un, tbhi_0_32};
	end else begin : g_no_cur_hi_s0
		assign ta_base_hi_q_w = {HI_W{1'b0}};
	end
	endgenerate

	/* Slot 0 texel output registers; slots 1-3 are wired zero when ONE_TAP != 0 */
	genvar gtl;
	generate
	for (gtl = 0; gtl < 4; gtl = gtl + 1) begin : g_tc_tex_ln
		(* extract_reset = "no" *) reg [31:0] tc_tex_s0_r;
		integer jb;
		always @(posedge clk) begin
			for (jb = 0; jb < 4; jb = jb + 1) begin
				if (st_cap_clr_r[gtl*16 + jb])
					tc_tex_s0_r[jb*8 +: 8] <= 8'd0;
				else if (tex_we_r[gtl*16 + jb])
`ifdef SYNTH_KINTEX_ULTRASCALE
					tc_tex_s0_r[jb*8 +: 8] <= tex_masked_ln[gtl][0][jb*8 +: 8];
`else
					tc_tex_s0_r[jb*8 +: 8] <= tex_masked[0][jb*8 +: 8];
`endif
			end
		end
		assign tc_texels[gtl*128 +: 32] = tc_tex_s0_r;
		if (ONE_TAP == 0) begin : g_tc_tex_s123
			(* extract_reset = "no" *) reg [95:0] tc_tex_hi_r;
			integer js, jbh;
			always @(posedge clk) begin
				for (js = 1; js < 4; js = js + 1) begin
					for (jbh = 0; jbh < 4; jbh = jbh + 1) begin
						if (st_cap_clr_r[gtl*16 + js*4 + jbh])
							tc_tex_hi_r[(js-1)*32 + jbh*8 +: 8] <= 8'd0;
						else if (tex_we_r[gtl*16 + js*4 + jbh])
`ifdef SYNTH_KINTEX_ULTRASCALE
							tc_tex_hi_r[(js-1)*32 + jbh*8 +: 8] <= tex_masked_ln[gtl][js][jbh*8 +: 8];
`else
							tc_tex_hi_r[(js-1)*32 + jbh*8 +: 8] <= tex_masked[js][jbh*8 +: 8];
`endif
					end
				end
			end
			assign tc_texels[gtl*128 + 32 +: 96] = tc_tex_hi_r;
		end else begin : g_tc_tex_zero
			assign tc_texels[gtl*128 + 32 +: 96] = 96'd0;
		end
	end
	endgenerate

	/* Slots 1-3 state, pipeline, tag compare and PLRU helpers (omitted when ONE_TAP != 0) */
	integer j1, jb1, g1, g1r, j1r, gp_i, kp_i;
	generate
	if (ONE_TAP == 0) begin : g_slots123
		(* extract_reset = "no" *) reg [LB-1:0] q1_reg, q2_reg, q3_reg;
		(* extract_reset = "no" *) reg [RAW_AW-1:0] b1_raddr_q, b2_raddr_q, b3_raddr_q;
		reg [NS-1:0] b1_we_q, b2_we_q, b3_we_q;
		(* extract_reset = "no" *) reg [RAW_AW-1:0] b1_waddr_q, b2_waddr_q, b3_waddr_q;
		(* extract_reset = "no" *) reg [IW-1:0] mline_set_s23_q;
		(* extract_reset = "no" *) reg [TW-1:0] mline_tag_s23_q;
		reg [WAYS-1:0] tag_we_s23_q;
		(* extract_reset = "no" *) reg [2:0] err_match_hi_q;
		reg [2:0] slot_err_hi_q;

		(* extract_reset = "no" *) reg [TW-1:0] s1_tag_w_q [0:WAYS-1];
		(* extract_reset = "no" *) reg [TW-1:0] s2_tag_w_q [0:WAYS-1];
		(* extract_reset = "no" *) reg [TW-1:0] s3_tag_w_q [0:WAYS-1];
		reg [WAYS-1:0] s1_vld_q, s2_vld_q, s3_vld_q;
		(* extract_reset = "no" *) reg [WAYS-1:0] s1_vld4_q [0:N_P4-1];
		(* extract_reset = "no" *) reg [WAYS-1:0] s2_vld4_q [0:N_P4-1];
		(* extract_reset = "no" *) reg [WAYS-1:0] s3_vld4_q [0:N_P4-1];
		reg [WAYS-1:0] s1_hit_w_q, s2_hit_w_q, s3_hit_w_q;
		reg            s1_need_q, s2_need_q, s3_need_q;

		(* extract_reset = "no" *) reg [127:0] ta_addr_s1_q, ta_addr_s2_q, ta_addr_s3_q;
		(* extract_reset = "no" *) reg [15:0]  ta_addr_cy_q;
		(* extract_reset = "no" *) reg [ADDR_W-1:0] cur_a1, cur_a2, cur_a3;
		(* extract_reset = "no" *) reg cur_bord1, cur_bord2, cur_bord3;

		(* extract_reset = "no" *) reg [IW-1:0] rd_set1_b0, rd_set1_b1, rd_set1_b2, rd_set1_cmp;
		(* extract_reset = "no" *) reg [IW-1:0] rd_set2_b0, rd_set2_b1, rd_set2_b2, rd_set2_cmp;
		(* extract_reset = "no" *) reg [IW-1:0] rd_set3_b0, rd_set3_b1, rd_set3_b2, rd_set3_cmp;
		(* extract_reset = "no" *) reg [1:0]    rd_set1_oh, rd_set2_oh, rd_set3_oh;
		(* extract_reset = "no" *) reg [IW-1:2] rd_set1_grp, rd_set2_grp, rd_set3_grp;
		(* extract_reset = "no" *) reg [1:0]    rd_way1, rd_way2, rd_way3;
		(* extract_reset = "no" *) reg          rd_hit1, rd_hit2, rd_hit3;
		(* extract_reset = "no" *) reg [WW-1:0] rd_pw1_lo, rd_pw1_hi, rd_pw2_lo, rd_pw2_hi, rd_pw3_lo, rd_pw3_hi;
		(* extract_reset = "no" *) reg [1:0]    rd_pby1, rd_pby2, rd_pby3;
		(* extract_reset = "no" *) reg          rd_border1, rd_border2, rd_border3;
		(* extract_reset = "no" *) reg          rd_use1, rd_use2, rd_use3;

		(* extract_reset = "no" *) reg [2:0]  rd_plru_old1, rd_plru_old2, rd_plru_old3;
		(* extract_reset = "no" *) reg        rd_plru_en1_w, rd_plru_en2_w, rd_plru_en3_w;
		(* extract_reset = "no" *) reg [NGRPS-1:0] lex_plru_grp_en1, lex_plru_grp_en2, lex_plru_grp_en3;
		(* extract_reset = "no" *) reg [3:0]  lex_set_oh1   [0:REPS-1];
		(* extract_reset = "no" *) reg [3:0]  lex_set_oh2   [0:REPS-1];
		(* extract_reset = "no" *) reg [3:0]  lex_set_oh3   [0:REPS-1];
		(* extract_reset = "no" *) reg [2:0]  lex_plru_new1 [0:REPS-1];
		(* extract_reset = "no" *) reg [2:0]  lex_plru_new2 [0:REPS-1];
		(* extract_reset = "no" *) reg [2:0]  lex_plru_new3 [0:REPS-1];

		assign q1_w = q1_reg;
		assign q2_w = q2_reg;
		assign q3_w = q3_reg;
		assign b1_raddr_w = b1_raddr_q;
		assign b2_raddr_w = b2_raddr_q;
		assign b3_raddr_w = b3_raddr_q;
		assign b1_we_w = b1_we_q;
		assign b2_we_w = b2_we_q;
		assign b3_we_w = b3_we_q;
		assign b1_waddr_w = b1_waddr_q;
		assign b2_waddr_w = b2_waddr_q;
		assign b3_waddr_w = b3_waddr_q;
		assign mline_set_s23_w = mline_set_s23_q;
		assign mline_tag_s23_w = mline_tag_s23_q;
		assign tag_we_s23_w = tag_we_s23_q;
		assign err_match_hi_w = err_match_hi_q;
		assign slot_err_hi_w = slot_err_hi_q;
		assign s1_hit_w_w = s1_hit_w_q;
		assign s2_hit_w_w = s2_hit_w_q;
		assign s3_hit_w_w = s3_hit_w_q;
		assign s1_need_w = s1_need_q;
		assign s2_need_w = s2_need_q;
		assign s3_need_w = s3_need_q;
		assign cur_a1_w = cur_a1;
		assign cur_a2_w = cur_a2;
		assign cur_a3_w = cur_a3;
		assign cur_bord1_w = cur_bord1;
		assign cur_bord2_w = cur_bord2;
		assign cur_bord3_w = cur_bord3;
		assign lex_plru_grp_en1_w = lex_plru_grp_en1;
		assign lex_plru_grp_en2_w = lex_plru_grp_en2;
		assign lex_plru_grp_en3_w = lex_plru_grp_en3;

		genvar gr123;
		for (gr123 = 0; gr123 < REPS; gr123 = gr123 + 1) begin : g_lex_out
			assign lex_set_oh1_w[gr123]   = lex_set_oh1[gr123];
			assign lex_set_oh2_w[gr123]   = lex_set_oh2[gr123];
			assign lex_set_oh3_w[gr123]   = lex_set_oh3[gr123];
			assign lex_plru_new1_w[gr123] = lex_plru_new1[gr123];
			assign lex_plru_new2_w[gr123] = lex_plru_new2[gr123];
			assign lex_plru_new3_w[gr123] = lex_plru_new3[gr123];
		end

		wire [WAYS-1:0] s1_vld4_cur, s2_vld4_cur, s3_vld4_cur;
		if (IW > 5) begin : g_vld4_hi_123
			assign s1_vld4_cur = s1_vld4_q[s1_set[IW-1:5]];
			assign s2_vld4_cur = s2_vld4_q[s2_set[IW-1:5]];
			assign s3_vld4_cur = s3_vld4_q[s3_set[IW-1:5]];
		end else begin : g_vld4_1_123
			assign s1_vld4_cur = s1_vld4_q[0];
			assign s2_vld4_cur = s2_vld4_q[0];
			assign s3_vld4_cur = s3_vld4_q[0];
		end

		wire [IW-1:0] vld4_s1_idx [0:N_P4-1];
		wire [IW-1:0] vld4_s2_idx [0:N_P4-1];
		wire [IW-1:0] vld4_s3_idx [0:N_P4-1];
		genvar gp123;
		for (gp123 = 0; gp123 < N_P4; gp123 = gp123 + 1) begin : g_vld_idx_123
			if (IW > 5) begin : g_hi
				localparam [P4_BITS-1:0] GP_HI = gp123;
				assign vld4_s1_idx[gp123] = {GP_HI, s1_set[4:0]};
				assign vld4_s2_idx[gp123] = {GP_HI, s2_set[4:0]};
				assign vld4_s3_idx[gp123] = {GP_HI, s3_set[4:0]};
			end else begin : g_lo
				assign vld4_s1_idx[gp123] = s1_set;
				assign vld4_s2_idx[gp123] = s2_set;
				assign vld4_s3_idx[gp123] = s3_set;
			end
		end

		if (ADDR_W > 32) begin : g_cur_hi_123
			wire [HI_W-1:0] ta_bhi_1 = st_cap_cur_r[9]  ? ta_base_hi[HI_W-1:0] : ta_base_hi_q_w;
			wire [HI_W-1:0] ta_bhi_2 = st_cap_cur_r[14] ? ta_base_hi[HI_W-1:0] : ta_base_hi_q_w;
			wire [HI_W-1:0] ta_bhi_3 = st_cap_cur_r[19] ? ta_base_hi[HI_W-1:0] : ta_base_hi_q_w;
			wire [3:0]  tbhi_1 = st_cap_cur_r[9]  ? ta_tbuf_hi[3:0] : ta_tbuf_hi_q[{nxt_lane_r[9],  2'b00} +: 4];
			wire [3:0]  tbhi_2 = st_cap_cur_r[14] ? ta_tbuf_hi[3:0] : ta_tbuf_hi_q[{nxt_lane_r[14], 2'b00} +: 4];
			wire [3:0]  tbhi_3 = st_cap_cur_r[19] ? ta_tbuf_hi[3:0] : ta_tbuf_hi_q[{nxt_lane_r[19], 2'b00} +: 4];
			wire [31:0] tbhi_1_32 = {28'd0, tbhi_1};
			wire [31:0] tbhi_2_32 = {28'd0, tbhi_2};
			wire [31:0] tbhi_3_32 = {28'd0, tbhi_3};
			wire cy_1 = st_cap_cur_r[9]  ? ta_addr_cy[1] : ta_addr_cy_q[{nxt_lane_r[9],  2'b01}];
			wire cy_2 = st_cap_cur_r[14] ? ta_addr_cy[2] : ta_addr_cy_q[{nxt_lane_r[14], 2'b10}];
			wire cy_3 = st_cap_cur_r[19] ? ta_addr_cy[3] : ta_addr_cy_q[{nxt_lane_r[19], 2'b11}];
			wire [HI_W-1:0] ta_bhi_1_p1, ta_bhi_2_p1, ta_bhi_3_p1;
			wire [2:0] bhi123_co_un;
			am_add #(.W(HI_W)) u_bhi1 (.a(ta_bhi_1), .b(tbhi_1_32[HI_W-1:0]), .ci(cy_1), .s(ta_bhi_1_p1), .co(bhi123_co_un[0]));
			am_add #(.W(HI_W)) u_bhi2 (.a(ta_bhi_2), .b(tbhi_2_32[HI_W-1:0]), .ci(cy_2), .s(ta_bhi_2_p1), .co(bhi123_co_un[1]));
			am_add #(.W(HI_W)) u_bhi3 (.a(ta_bhi_3), .b(tbhi_3_32[HI_W-1:0]), .ci(cy_3), .s(ta_bhi_3_p1), .co(bhi123_co_un[2]));
			always @(posedge clk) begin
				if (cur_ce_s[9])  cur_a1[ADDR_W-1:32] <= ta_bhi_1_p1;
				if (cur_ce_s[14]) cur_a2[ADDR_W-1:32] <= ta_bhi_2_p1;
				if (cur_ce_s[19]) cur_a3[ADDR_W-1:32] <= ta_bhi_3_p1;
			end
			wire unused_bhi123 = &{1'b0, bhi123_co_un, tbhi_1_32, tbhi_2_32, tbhi_3_32};
		end

		always @(posedge clk) begin
			q1_reg <= bank_q1;
			q2_reg <= bank_q2;
			q3_reg <= bank_q3;
			for (j1 = 0; j1 < WAYS; j1 = j1 + 1) begin
				s1_tag_w_q[j1] <= s1_tag_rdata[j1];
				s2_tag_w_q[j1] <= s2_tag_rdata[j1];
				s3_tag_w_q[j1] <= s3_tag_rdata[j1];
			end
			if (st_cap_meta_r[0])
				ta_addr_cy_q <= ta_addr_cy;
			for (j1 = 0; j1 < 4; j1 = j1 + 1) begin
				for (jb1 = 0; jb1 < 4; jb1 = jb1 + 1) begin
					if (st_cap_a_r[j1*16 + 4  + jb1]) ta_addr_s1_q[j1*32 + jb1*8 +: 8] <= ta_addr[j1*128 + 32 + jb1*8 +: 8];
					if (st_cap_a_r[j1*16 + 8  + jb1]) ta_addr_s2_q[j1*32 + jb1*8 +: 8] <= ta_addr[j1*128 + 64 + jb1*8 +: 8];
					if (st_cap_a_r[j1*16 + 12 + jb1]) ta_addr_s3_q[j1*32 + jb1*8 +: 8] <= ta_addr[j1*128 + 96 + jb1*8 +: 8];
				end
			end

			if (lchk_ce[2])  b1_raddr_q <= b1_raddr;
			if (lchk_ce[3]) begin
				b2_raddr_q <= b2_raddr;
				b3_raddr_q <= b3_raddr;
			end
			if (lchk_ce[5]) begin
				rd_set1_b0 <= s1_set;
				rd_set1_b1 <= s1_set;
				rd_way1    <= s1_way;
			end
			if (lchk_ce[6]) begin
				rd_set2_b0 <= s2_set;
				rd_set2_b1 <= s2_set;
				rd_way2    <= s2_way;
			end
			if (lchk_ce[7]) begin
				rd_set3_b0 <= s3_set;
				rd_set3_b1 <= s3_set;
				rd_way3    <= s3_way;
			end
			if (lchk_ce[27]) begin
				rd_set1_oh <= s1_set[1:0];
				rd_set2_oh <= s2_set[1:0];
				rd_set3_oh <= s3_set[1:0];
			end
			if (lchk_ce[28]) begin
				rd_set1_grp <= s1_set[IW-1:2];
				rd_set2_grp <= s2_set[IW-1:2];
				rd_set3_grp <= s3_set[IW-1:2];
			end
			if (lchk_ce[8]) begin
				rd_hit1 <= use_slot[1] && !border1 && s1_hit;
				rd_hit2 <= use_slot[2] && !border2 && s2_hit;
				rd_hit3 <= use_slot[3] && !border3 && s3_hit;
			end
			if (lchk_ce[10]) begin
				rd_pw1_lo <= pw1;
				rd_pw1_hi <= pw1;
			end
			if (lchk_ce[15]) begin
				rd_pw2_lo <= pw2;
				rd_pw2_hi <= pw2;
			end
			if (lchk_ce[16]) begin
				rd_pw3_lo <= pw3;
				rd_pw3_hi <= pw3;
			end
			if (lchk_ce[11]) rd_pby1 <= pby1;
			if (lchk_ce[12]) begin
				rd_pby2 <= pby2;
				rd_pby3 <= pby3;
			end
			if (lchk_ce[13]) begin
				rd_border1 <= border1;
				rd_border2 <= border2;
				rd_border3 <= border3;
			end
			if (lchk_ce[14]) begin
				rd_use1     <= use_slot[1] && !slot_err[1];
				rd_use2     <= use_slot[2] && !slot_err[2];
				rd_use3     <= use_slot[3] && !slot_err[3];
				rd_set1_b2  <= s1_set;
				rd_set1_cmp <= s1_set;
			end
			if (lchk_ce[17]) begin
				rd_set2_b2  <= s2_set;
				rd_set2_cmp <= s2_set;
			end
			if (lchk_ce[18]) begin
				rd_set3_b2  <= s3_set;
				rd_set3_cmp <= s3_set;
			end

			if (cur_ce_s[5])  cur_a1[5:0] <= st_cap_cur_r[5]  ? ta_addr[37:32]  : ta_addr_s1_q[{nxt_lane_r[5],  5'd0} +: 6];
			if (cur_ce_s[6])  cur_a1[7:6] <= st_cap_cur_r[6]  ? ta_addr[39:38]  : ta_addr_s1_q[{nxt_lane_r[6],  5'd6} +: 2];
			if (cur_ce_s[10]) cur_a2[5:0] <= st_cap_cur_r[10] ? ta_addr[69:64]  : ta_addr_s2_q[{nxt_lane_r[10], 5'd0} +: 6];
			if (cur_ce_s[11]) cur_a2[7:6] <= st_cap_cur_r[11] ? ta_addr[71:70]  : ta_addr_s2_q[{nxt_lane_r[11], 5'd6} +: 2];
			if (cur_ce_s[15]) cur_a3[5:0] <= st_cap_cur_r[15] ? ta_addr[101:96] : ta_addr_s3_q[{nxt_lane_r[15], 5'd0} +: 6];
			if (cur_ce_s[16]) cur_a3[7:6] <= st_cap_cur_r[16] ? ta_addr[103:102]: ta_addr_s3_q[{nxt_lane_r[16], 5'd6} +: 2];
			for (j1 = 1; j1 < 3; j1 = j1 + 1) begin
				if (cur_ce_s[6 + j1])  cur_a1[j1*8 +: 8] <= st_cap_cur_r[6 + j1]  ? ta_addr[32 + j1*8 +: 8] : ta_addr_s1_q[{nxt_lane_r[6 + j1],  j1[1:0], 3'b000} +: 8];
				if (cur_ce_s[11 + j1]) cur_a2[j1*8 +: 8] <= st_cap_cur_r[11 + j1] ? ta_addr[64 + j1*8 +: 8] : ta_addr_s2_q[{nxt_lane_r[11 + j1], j1[1:0], 3'b000} +: 8];
				if (cur_ce_s[16 + j1]) cur_a3[j1*8 +: 8] <= st_cap_cur_r[16 + j1] ? ta_addr[96 + j1*8 +: 8] : ta_addr_s3_q[{nxt_lane_r[16 + j1], j1[1:0], 3'b000} +: 8];
			end
			if (cur_ce_s[9]) begin
				cur_a1[27:24] <= st_cap_cur_r[9] ? ta_addr[59:56] : ta_addr_s1_q[{nxt_lane_r[9], 5'd24} +: 4];
				cur_a1[28 +: ((ADDR_W >= 32) ? 4 : (ADDR_W - 28))] <= st_cap_cur_r[9] ? ta_addr[60 +: ((ADDR_W >= 32) ? 4 : (ADDR_W - 28))] : ta_addr_s1_q[{nxt_lane_r[21], 5'd28} +: ((ADDR_W >= 32) ? 4 : (ADDR_W - 28))];
			end
			if (cur_ce_s[14]) begin
				cur_a2[27:24] <= st_cap_cur_r[14] ? ta_addr[91:88] : ta_addr_s2_q[{nxt_lane_r[14], 5'd24} +: 4];
				cur_a2[28 +: ((ADDR_W >= 32) ? 4 : (ADDR_W - 28))] <= st_cap_cur_r[14] ? ta_addr[92 +: ((ADDR_W >= 32) ? 4 : (ADDR_W - 28))] : ta_addr_s2_q[{nxt_lane_r[22], 5'd28} +: ((ADDR_W >= 32) ? 4 : (ADDR_W - 28))];
			end
			if (cur_ce_s[19]) begin
				cur_a3[27:24] <= st_cap_cur_r[19] ? ta_addr[123:120] : ta_addr_s3_q[{nxt_lane_r[19], 5'd24} +: 4];
				cur_a3[28 +: ((ADDR_W >= 32) ? 4 : (ADDR_W - 28))] <= st_cap_cur_r[19] ? ta_addr[124 +: ((ADDR_W >= 32) ? 4 : (ADDR_W - 28))] : ta_addr_s3_q[{nxt_lane_r[23], 5'd28} +: ((ADDR_W >= 32) ? 4 : (ADDR_W - 28))];
			end

			if (lwait_ce[1]) begin
				rd_plru_old1  <= {plru[rd_set1_b2][2], plru[rd_set1_b1][1], plru[rd_set1_b0][0]};
				rd_plru_en1_w <= rd_hit1 && (rd_set1_cmp != rd_set0_cmp || !rd_hit0);
			end
			if (lwait_ce[2]) begin
				rd_plru_old2  <= {plru[rd_set2_b2][2], plru[rd_set2_b1][1], plru[rd_set2_b0][0]};
				rd_plru_en2_w <= rd_hit2 &&
				                 (rd_set2_cmp != rd_set0_cmp || !rd_hit0) &&
				                 (rd_set2_cmp != rd_set1_cmp || !rd_hit1);
			end
			if (lwait_ce[3]) begin
				rd_plru_old3  <= {plru[rd_set3_b2][2], plru[rd_set3_b1][1], plru[rd_set3_b0][0]};
				rd_plru_en3_w <= rd_hit3 &&
				                 (rd_set3_cmp != rd_set0_cmp || !rd_hit0) &&
				                 (rd_set3_cmp != rd_set1_cmp || !rd_hit1) &&
				                 (rd_set3_cmp != rd_set2_cmp || !rd_hit2);
			end

			for (j1 = 0; j1 < REPS; j1 = j1 + 1) begin
				if (lfetch_ce_rd[2*j1]) begin
					lex_set_oh1[j1] <= dec2to4(rd_set1_oh);
					lex_set_oh2[j1] <= dec2to4(rd_set2_oh);
					lex_set_oh3[j1] <= dec2to4(rd_set3_oh);
				end
				if (lfetch_ce_rd[2*j1 + 1]) begin
					lex_plru_new1[j1] <= update_plru(rd_plru_old1, rd_way1);
					lex_plru_new2[j1] <= update_plru(rd_plru_old2, rd_way2);
					lex_plru_new3[j1] <= update_plru(rd_plru_old3, rd_way3);
				end
			end

			if (lfetch_ce_f[3]) begin
				f_pw_b0_q[1] <= rd_pw1_lo; f_pw_b1_q[1] <= rd_pw1_lo;
				f_pw_b2_q[1] <= rd_pw1_hi; f_pw_b3_q[1] <= rd_pw1_hi;
			end
			if (lfetch_ce_f[4]) begin
				f_pb_q[1]  <= {2{rd_border1}};
				f_use_q[1] <= {8{rd_use1}};
			end
			if (lfetch_ce_f[5]) begin
				f_b0_sel_lo_q[1] <= (tc_ctl[24:23] == 2'd2) ? rd_pby1 :
				                    ((tc_ctl[19] || (tc_ctl[24:23] == 2'd1)) && rd_pby1[1]) ? 2'd2 : 2'd0;
				f_b0_sel_hi_q[1] <= (tc_ctl[24:23] == 2'd2) ? rd_pby1 :
				                    ((tc_ctl[19] || (tc_ctl[24:23] == 2'd1)) && rd_pby1[1]) ? 2'd2 : 2'd0;
				f_b1_sel_q[1]    <= (tc_ctl[19] || (tc_ctl[24:23] == 2'd1)) && rd_pby1[1];
				f_b1_zero_q[1]   <= !rd_use1 || (tc_ctl[24:23] == 2'd2);
				f_b23_zero_q[1]  <= !rd_use1 || (tc_ctl[24:23] == 2'd2) || tc_ctl[19] || (tc_ctl[24:23] == 2'd1);
			end
			if (lfetch_ce_f[6]) begin
				f_pw_b0_q[2] <= rd_pw2_lo; f_pw_b1_q[2] <= rd_pw2_lo;
				f_pw_b2_q[2] <= rd_pw2_hi; f_pw_b3_q[2] <= rd_pw2_hi;
			end
			if (lfetch_ce_f[7]) begin
				f_pb_q[2]  <= {2{rd_border2}};
				f_use_q[2] <= {8{rd_use2}};
			end
			if (lfetch_ce_f[8]) begin
				f_b0_sel_lo_q[2] <= (tc_ctl[24:23] == 2'd2) ? rd_pby2 :
				                    ((tc_ctl[19] || (tc_ctl[24:23] == 2'd1)) && rd_pby2[1]) ? 2'd2 : 2'd0;
				f_b0_sel_hi_q[2] <= (tc_ctl[24:23] == 2'd2) ? rd_pby2 :
				                    ((tc_ctl[19] || (tc_ctl[24:23] == 2'd1)) && rd_pby2[1]) ? 2'd2 : 2'd0;
				f_b1_sel_q[2]    <= (tc_ctl[19] || (tc_ctl[24:23] == 2'd1)) && rd_pby2[1];
				f_b1_zero_q[2]   <= !rd_use2 || (tc_ctl[24:23] == 2'd2);
				f_b23_zero_q[2]  <= !rd_use2 || (tc_ctl[24:23] == 2'd2) || tc_ctl[19] || (tc_ctl[24:23] == 2'd1);
			end
			if (lfetch_ce_f[9]) begin
				f_pw_b0_q[3] <= rd_pw3_lo; f_pw_b1_q[3] <= rd_pw3_lo;
				f_pw_b2_q[3] <= rd_pw3_hi; f_pw_b3_q[3] <= rd_pw3_hi;
			end
			if (lfetch_ce_f[10]) begin
				f_pb_q[3]  <= {2{rd_border3}};
				f_use_q[3] <= {8{rd_use3}};
			end
			if (lfetch_ce_f[11]) begin
				f_b0_sel_lo_q[3] <= (tc_ctl[24:23] == 2'd2) ? rd_pby3 :
				                    ((tc_ctl[19] || (tc_ctl[24:23] == 2'd1)) && rd_pby3[1]) ? 2'd2 : 2'd0;
				f_b0_sel_hi_q[3] <= (tc_ctl[24:23] == 2'd2) ? rd_pby3 :
				                    ((tc_ctl[19] || (tc_ctl[24:23] == 2'd1)) && rd_pby3[1]) ? 2'd2 : 2'd0;
				f_b1_sel_q[3]    <= (tc_ctl[19] || (tc_ctl[24:23] == 2'd1)) && rd_pby3[1];
				f_b1_zero_q[3]   <= !rd_use3 || (tc_ctl[24:23] == 2'd2);
				f_b23_zero_q[3]  <= !rd_use3 || (tc_ctl[24:23] == 2'd2) || tc_ctl[19] || (tc_ctl[24:23] == 2'd1);
			end
			for (j1 = 1; j1 < 4; j1 = j1 + 1) begin
				if (lchk_ce[17 + 2*j1]) f_braw_q[j1][15:0]  <= f_braw_q[0][15:0];
				if (lchk_ce[18 + 2*j1]) f_braw_q[j1][31:16] <= f_braw_q[0][31:16];
			end

			if (mreq_ce_r[3])  mline_set_s23_q <= mline_set;
			if (mreq_ce_r[5]) begin
				err_match_hi_q[0] <= (a1[ADDR_W-1:LINE_SHIFT] == mline);
				err_match_hi_q[1] <= (a2[ADDR_W-1:LINE_SHIFT] == mline);
				err_match_hi_q[2] <= (a3[ADDR_W-1:LINE_SHIFT] == mline);
			end
			if (mreq_ce_r[7])  mline_tag_s23_q <= mline[ADDR_W-LINE_SHIFT-1 -: TW];
			if (mreq_ce_r[9])  b1_waddr_q <= b_waddr;
			if (mreq_ce_r[10]) b2_waddr_q <= b_waddr;
			if (mreq_ce_r[11]) b3_waddr_q <= b_waddr;

			if (ce_lw_vld4[1]) begin
				for (g1 = 0; g1 < N_P4; g1 = g1 + 1)
					s1_vld4_q[g1] <= (inv_ctl_r[7] || inv) ? {WAYS{1'b0}} : vld[vld4_s1_idx[g1]];
			end
			if (ce_lw_vld4[2]) begin
				for (g1 = 0; g1 < N_P4; g1 = g1 + 1)
					s2_vld4_q[g1] <= (inv_ctl_r[7] || inv) ? {WAYS{1'b0}} : vld[vld4_s2_idx[g1]];
			end
			if (ce_lw_vld4[3]) begin
				for (g1 = 0; g1 < N_P4; g1 = g1 + 1)
					s3_vld4_q[g1] <= (inv_ctl_r[7] || inv) ? {WAYS{1'b0}} : vld[vld4_s3_idx[g1]];
			end

			if (st_cap_meta_r[8])
				cur_bord1 <= ta_bord[1];
			else if (st[LANE_TAG_RD] && !cur_mask && !no_more_lanes_q[1])
				cur_bord1 <= tc_bord[{nxt_lane_r[0], 2'b01}];
			else if (st[LANE_EXTRACT] && !no_more_lanes_q[1])
				cur_bord1 <= tc_bord[{nxt_lane_r[0], 2'b01}];

			if (st_cap_meta_r[21]) begin
				cur_bord2 <= ta_bord[2];
				cur_bord3 <= ta_bord[3];
			end else if (st[LANE_TAG_RD] && !cur_mask && !no_more_lanes_q[1]) begin
				cur_bord2 <= tc_bord[{nxt_lane_r[0], 2'b10}];
				cur_bord3 <= tc_bord[{nxt_lane_r[0], 2'b11}];
			end else if (st[LANE_EXTRACT] && !no_more_lanes_q[1]) begin
				cur_bord2 <= tc_bord[{nxt_lane_r[0], 2'b10}];
				cur_bord3 <= tc_bord[{nxt_lane_r[0], 2'b11}];
			end
		end

		always @(posedge clk or posedge rst_inv) begin
			if (rst_inv) begin
				slot_err_hi_q    <= 3'd0;
				b1_we_q          <= {NS{1'b0}};
				b2_we_q          <= {NS{1'b0}};
				b3_we_q          <= {NS{1'b0}};
				tag_we_s23_q     <= {WAYS{1'b0}};
				s1_vld_q         <= {WAYS{1'b0}};
				s2_vld_q         <= {WAYS{1'b0}};
				s3_vld_q         <= {WAYS{1'b0}};
				s1_hit_w_q       <= {WAYS{1'b0}};
				s2_hit_w_q       <= {WAYS{1'b0}};
				s3_hit_w_q       <= {WAYS{1'b0}};
				s1_need_q        <= 1'b0;
				s2_need_q        <= 1'b0;
				s3_need_q        <= 1'b0;
				lex_plru_grp_en1 <= {NGRPS{1'b0}};
				lex_plru_grp_en2 <= {NGRPS{1'b0}};
				lex_plru_grp_en3 <= {NGRPS{1'b0}};
			end else if (sess_abort) begin
				slot_err_hi_q    <= 3'd0;
				b1_we_q          <= {NS{1'b0}};
				b2_we_q          <= {NS{1'b0}};
				b3_we_q          <= {NS{1'b0}};
				tag_we_s23_q     <= {WAYS{1'b0}};
				lex_plru_grp_en1 <= {NGRPS{1'b0}};
				lex_plru_grp_en2 <= {NGRPS{1'b0}};
				lex_plru_grp_en3 <= {NGRPS{1'b0}};
			end else begin
				for (g1r = 0; g1r < NGRPS; g1r = g1r + 1) begin
					lex_plru_grp_en1[g1r] <= lfetch_ce_grp[g1r >> 2] && rd_plru_en1_w && (rd_set1_grp == g1r[GRP_W-1:0]);
					lex_plru_grp_en2[g1r] <= lfetch_ce_grp[g1r >> 2] && rd_plru_en2_w && (rd_set2_grp == g1r[GRP_W-1:0]);
					lex_plru_grp_en3[g1r] <= lfetch_ce_grp[g1r >> 2] && rd_plru_en3_w && (rd_set3_grp == g1r[GRP_W-1:0]);
				end
				if (st_cap_meta_r[14])
					slot_err_hi_q <= 3'd0;
				else if (st[LANE_EXTRACT] || (st[LANE_TAG_RD] && !cur_mask && !no_more_lanes_q[3]))
					slot_err_hi_q <= 3'd0;
				else if (mwait_err_a)
					slot_err_hi_q <= slot_err_hi_q | err_match_hi_q;

				if (st[LANE_TAG_WAIT]) begin
					s1_vld_q <= (inv_ctl_r[1] || inv) ? {WAYS{1'b0}} : s1_vld4_cur;
					s2_vld_q <= (inv_ctl_r[2] || inv) ? {WAYS{1'b0}} : s2_vld4_cur;
					s3_vld_q <= (inv_ctl_r[3] || inv) ? {WAYS{1'b0}} : s3_vld4_cur;
				end
				if (st[LANE_CMP]) begin
					for (j1r = 0; j1r < WAYS; j1r = j1r + 1) begin
						s1_hit_w_q[j1r] <= !(inv_ctl_r[4] || inv) && ({s1_vld_q[j1r], s1_tag_w_q[j1r]} == {1'b1, s1_tag});
						s2_hit_w_q[j1r] <= !(inv_ctl_r[5] || inv) && ({s2_vld_q[j1r], s2_tag_w_q[j1r]} == {1'b1, s2_tag});
						s3_hit_w_q[j1r] <= !(inv_ctl_r[5] || inv) && ({s3_vld_q[j1r], s3_tag_w_q[j1r]} == {1'b1, s3_tag});
					end
					s1_need_q <= use_slot[1] && !border1 && !slot_err[1];
					s2_need_q <= use_slot[2] && !border2 && !slot_err[2];
					s3_need_q <= use_slot[3] && !border3 && !slot_err[3];
				end
				if (st[MWAIT]) begin
					if (mwait_ok_we0) b1_we_q <= {NS{1'b1}};
					if (mwait_ok_we1) begin
						b2_we_q <= {NS{1'b1}};
						b3_we_q <= {NS{1'b1}};
					end
					if (mwait_ok_we2) begin
						for (j1r = 0; j1r < WAYS; j1r = j1r + 1)
							tag_we_s23_q[j1r] <= (fill_way_q == j1r[1:0]);
					end
				end else if (st[MW_WRITE]) begin
					b1_we_q      <= {NS{1'b0}};
					b2_we_q      <= {NS{1'b0}};
					b3_we_q      <= {NS{1'b0}};
					tag_we_s23_q <= {WAYS{1'b0}};
				end
				if (inv_ctl_r[1]) s1_vld_q <= {WAYS{1'b0}};
				if (inv_ctl_r[2]) s2_vld_q <= {WAYS{1'b0}};
				if (inv_ctl_r[3]) s3_vld_q <= {WAYS{1'b0}};
				if (inv_ctl_r[4]) s1_hit_w_q <= {WAYS{1'b0}};
				if (inv_ctl_r[5]) begin
					s2_hit_w_q <= {WAYS{1'b0}};
					s3_hit_w_q <= {WAYS{1'b0}};
				end
			end
		end
	end else begin : g_no_slots123
		assign q1_w = {LB{1'b0}};
		assign q2_w = {LB{1'b0}};
		assign q3_w = {LB{1'b0}};
		assign b1_raddr_w = {RAW_AW{1'b0}};
		assign b2_raddr_w = {RAW_AW{1'b0}};
		assign b3_raddr_w = {RAW_AW{1'b0}};
		assign b1_we_w = {NS{1'b0}};
		assign b2_we_w = {NS{1'b0}};
		assign b3_we_w = {NS{1'b0}};
		assign b1_waddr_w = {RAW_AW{1'b0}};
		assign b2_waddr_w = {RAW_AW{1'b0}};
		assign b3_waddr_w = {RAW_AW{1'b0}};
		assign mline_set_s23_w = {IW{1'b0}};
		assign mline_tag_s23_w = {TW{1'b0}};
		assign tag_we_s23_w = {WAYS{1'b0}};
		assign err_match_hi_w = 3'd0;
		assign slot_err_hi_w = 3'd0;
		assign s1_hit_w_w = {WAYS{1'b0}};
		assign s2_hit_w_w = {WAYS{1'b0}};
		assign s3_hit_w_w = {WAYS{1'b0}};
		assign s1_need_w = 1'b0;
		assign s2_need_w = 1'b0;
		assign s3_need_w = 1'b0;
		assign cur_a1_w = {ADDR_W{1'b0}};
		assign cur_a2_w = {ADDR_W{1'b0}};
		assign cur_a3_w = {ADDR_W{1'b0}};
		assign cur_bord1_w = 1'b0;
		assign cur_bord2_w = 1'b0;
		assign cur_bord3_w = 1'b0;
		assign lex_plru_grp_en1_w = {NGRPS{1'b0}};
		assign lex_plru_grp_en2_w = {NGRPS{1'b0}};
		assign lex_plru_grp_en3_w = {NGRPS{1'b0}};
		genvar gr123;
		for (gr123 = 0; gr123 < REPS; gr123 = gr123 + 1) begin : g_lex_zero
			assign lex_set_oh1_w[gr123]   = 4'd0;
			assign lex_set_oh2_w[gr123]   = 4'd0;
			assign lex_set_oh3_w[gr123]   = 4'd0;
			assign lex_plru_new1_w[gr123] = 3'd0;
			assign lex_plru_new2_w[gr123] = 3'd0;
			assign lex_plru_new3_w[gr123] = 3'd0;
		end
	end
	endgenerate

	integer j, jb0, g_idx, k_idx, w_idx;
	always @(posedge clk) begin
		/* Unconditional pipeline registers for BRAM write data and BRAM read data */
		b_wdata_q   <= rsp_rdata;
		q0_reg      <= bank_q0;
		f_braw_q[0] <= {{2{braw_c_hi3}}, {6{braw_c_hi2}}, braw_c_hi1, {7{braw_c_hi0}}, {8{braw_c_lo1}}, {8{braw_c_lo0}}};
		for (j = 0; j < WAYS; j = j + 1) begin
			s0_tag_w_q[j] <= s0_tag_rdata[j];
		end

		/* Slice-enabled wide input capture registers (fanout <= 8..16 per enable) */
		for (j = 0; j < 4; j = j + 1) begin
			for (jb0 = 0; jb0 < 4; jb0 = jb0 + 1) begin
				if (st_cap_a_r[j*16 + jb0])
					ta_addr_s0_q[j*32 + jb0*8 +: 8] <= ta_addr[j*128 + jb0*8 +: 8];
			end
		end
		for (j = 0; j < 8; j = j + 1) begin
			if (st_cap_wts_r[j])
				tc_wts[j*16 +: 16]   <= ta_wts[j*16 +: 16];
			if (st_cap_val_r[j*2 + 0])
				tc_value[j*16 + 0 +: 8] <= ta_value[j*16 + 0 +: 8];
			if (st_cap_val_r[j*2 + 1])
				tc_value[j*16 + 8 +: 8] <= ta_value[j*16 + 8 +: 8];
		end

		if (st_cap_meta_r[0]) tc_bord <= ta_bord;
		if (st_cap_meta_r[1]) begin
			for (j = 0; j < 8; j = j + 1)
				tc_lo[{1'b0, j[2:0], 1'b0} +: 2] <= ta_addr[{1'b0, j[2:0], 5'b00000} +: 2];
		end
		if (st_cap_meta_r[2]) begin
			for (j = 8; j < 16; j = j + 1)
				tc_lo[{j[3:0], 1'b0} +: 2] <= ta_addr[{j[3:0], 5'b00000} +: 2];
		end
		if (st_cap_meta_r[3]) tc_tag <= ta_tag;
		if (st_cap_meta_r[4]) tc_ctl[7:0]   <= {ta_ctl[7:3], ta_ctl2_b[1], ta_ctl[1:0]};
		if (st_cap_meta_r[5]) tc_ctl[15:8]  <= ta_ctl[15:8];
		if (st_cap_meta_r[6]) tc_ctl[23:16] <= ta_ctl[23:16];
		if (st_cap_meta_r[7]) tc_ctl[31:24] <= ta_ctl[31:24];
		if (st_cap_meta_r[10]) tc_ctl[39:32] <= ta_ctl[39:32];
		if (st_cap_meta_r[11]) tc_ctl[47:40] <= ta_ctl[47:40];
		if (st_cap_meta_r[13]) begin
			tc_ctl[CTL_W-1:48] <= ta_ctl[CTL_W-1:48];
			tc_mask       <= ta_mask;
			tc_last       <= ta_last;
		end

		if (lchk_ce[0]) begin
			mline[6:0]   <= miss_line_next[6:0];
			mline_set_v0 <= miss_line_next[IW-1:0];
		end
		if (lchk_ce[25]) begin
			mline[13:7] <= miss_line_next[13:7];
			miss_slot   <= miss_slot_next;
		end
		if (lchk_ce[1]) begin
			mline[20:14] <= miss_line_next[20:14];
			mline_set_v1 <= miss_line_next[IW-1:0];
		end
		if (lchk_ce[26]) begin
			mline[ADDR_W-LINE_SHIFT-1:21] <= miss_line_next[ADDR_W-LINE_SHIFT-1:21];
			rd_lane <= lane;
		end
		if (lchk_ce[2])
			b0_raddr_q <= b0_raddr;
		if (lchk_ce[4]) begin
			rd_set0_b0 <= s0_set;
			rd_set0_b1 <= s0_set;
			rd_way0    <= s0_way;
		end
		if (lchk_ce[27])
			rd_set0_oh  <= s0_set[1:0];
		if (lchk_ce[28])
			rd_set0_grp <= s0_set[IW-1:2];
		if (lchk_ce[8]) begin
			rd_hit0 <= use_slot[0] && !border0 && s0_hit;
			mline_set_v2 <= miss_line_next[IW-1:0];
		end
		if (lchk_ce[9]) begin
			rd_pw0_lo <= pw0;
			rd_pw0_hi <= pw0;
			mline_set_v3 <= miss_line_next[IW-1:0];
		end
		if (lchk_ce[10])
			mline_set_p0 <= miss_line_next[IW-1:0];
		if (lchk_ce[11]) begin
			rd_pby0 <= pby0;
			mline_set_p1 <= miss_line_next[IW-1:0];
		end
		if (lchk_ce[12])
			mline_set_p2 <= miss_line_next[IW-1:0];
		if (lchk_ce[13]) begin
			rd_border0  <= border0;
			rd_set0_b2  <= s0_set;
			rd_set0_cmp <= s0_set;
		end
		if (lchk_ce[14])
			rd_use0     <= use_slot[0] && !slot_err[0];

		if (cur_ce_s[0])
			cur_a0[5:0] <= st_cap_cur_r[0] ? ta_addr[5:0] : ta_addr_s0_q[{nxt_lane_r[0], 5'd0} +: 6];
		if (cur_ce_s[1])
			cur_a0[7:6] <= st_cap_cur_r[1] ? ta_addr[7:6] : ta_addr_s0_q[{nxt_lane_r[1], 5'd6} +: 2];
		for (j = 1; j < 3; j = j + 1) begin
			if (cur_ce_s[1 + j])
				cur_a0[j*8 +: 8] <= st_cap_cur_r[1 + j] ? ta_addr[0 + j*8 +: 8] : ta_addr_s0_q[{nxt_lane_r[1 + j], j[1:0], 3'b000} +: 8];
		end
		if (cur_ce_s[4]) begin
			cur_a0[27:24] <= st_cap_cur_r[4] ? ta_addr[27:24] : ta_addr_s0_q[{nxt_lane_r[4], 5'd24} +: 4];
			cur_a0[28 +: ((ADDR_W >= 32) ? 4 : (ADDR_W - 28))] <= st_cap_cur_r[4] ? ta_addr[28 +: ((ADDR_W >= 32) ? 4 : (ADDR_W - 28))] : ta_addr_s0_q[{nxt_lane_r[20], 5'd28} +: ((ADDR_W >= 32) ? 4 : (ADDR_W - 28))];
		end

		if (lwait_ce[0]) begin
			rd_plru_old0  <= {plru[rd_set0_b2][2], plru[rd_set0_b1][1], plru[rd_set0_b0][0]};
			rd_plru_en0_w <= rd_hit0;
		end

		for (j = 0; j < REPS; j = j + 1) begin
			if (lfetch_ce_rd[2*j])
				lex_set_oh0[j] <= dec2to4(rd_set0_oh);
			if (lfetch_ce_rd[2*j + 1])
				lex_plru_new0[j] <= update_plru(rd_plru_old0, rd_way0);
		end
		if (lfetch_ce_f[0]) begin
			f_pw_b0_q[0] <= rd_pw0_lo; f_pw_b1_q[0] <= rd_pw0_lo;
			f_pw_b2_q[0] <= rd_pw0_hi; f_pw_b3_q[0] <= rd_pw0_hi;
		end
		if (lfetch_ce_f[1]) begin
			f_pb_q[0]  <= {2{rd_border0}};
			f_use_q[0] <= {8{rd_use0}};
		end
		if (lfetch_ce_f[2]) begin
			f_b0_sel_lo_q[0] <= (tc_ctl[24:23] == 2'd2) ? rd_pby0 :
			                    ((tc_ctl[19] || (tc_ctl[24:23] == 2'd1)) && rd_pby0[1]) ? 2'd2 : 2'd0;
			f_b0_sel_hi_q[0] <= (tc_ctl[24:23] == 2'd2) ? rd_pby0 :
			                    ((tc_ctl[19] || (tc_ctl[24:23] == 2'd1)) && rd_pby0[1]) ? 2'd2 : 2'd0;
			f_b1_sel_q[0]    <= (tc_ctl[19] || (tc_ctl[24:23] == 2'd1)) && rd_pby0[1];
			f_b1_zero_q[0]   <= !rd_use0 || (tc_ctl[24:23] == 2'd2);
			f_b23_zero_q[0]  <= !rd_use0 || (tc_ctl[24:23] == 2'd2) || tc_ctl[19] || (tc_ctl[24:23] == 2'd1);
		end

		if (mreq_ce_r[0])  mline_set_q     <= mline_set;
		if (mreq_ce_r[1])  mline_set_s01_q <= mline_set;
		if (mreq_ce_r[2])  fill_way_q      <= fill_way;
		if (mreq_ce_r[4])  mw_plru_pre     <= mw_plru_next;
		if (mreq_ce_r[5])
			err_match_s0_q <= (a0[ADDR_W-1:LINE_SHIFT] == mline);
		if (mreq_ce_r[6])  mline_tag_s01_q <= mline[ADDR_W-LINE_SHIFT-1 -: TW];
		if (mreq_ce_r[8])  b0_waddr_q <= b_waddr;

		for (j = 0; j < REPS; j = j + 1) begin
			if (mwait_ok_w[j]) begin
				mw_vld_set_oh[j]     <= dec2to4(mline_set_q[1:0]);
				mw_plru_set_oh[j]    <= dec2to4(mline_set_q[1:0]);
				mw_way_oh[j]         <= dec2to4(fill_way_q);
			end
			if (mwait_ok_drp)
				drop_q_rep[j*4 +: 4] <= {4{drop || inv_ctl_r[6] || inv}};
			if (mwait_ok_pls)
				mw_plru_new[j]       <= mw_plru_pre;
		end
	end

	/* Tree-PLRU array update */
	generate
	if (ONE_TAP == 0) begin : g_plru_full
		always @(posedge clk or posedge rst_inv) begin
			if (rst_inv) begin
				for (gp_i = 0; gp_i < NSETS; gp_i = gp_i + 1)
					plru[gp_i] <= 3'd0;
			end else if (!sess_abort) begin
				for (gp_i = 0; gp_i < NGRPS; gp_i = gp_i + 1) begin
					for (kp_i = 0; kp_i < 4; kp_i = kp_i + 1) begin
						if (lex_plru_grp_en0[gp_i] && lex_set_oh0[gp_i >> 2][kp_i])
							plru[gp_i*4 + kp_i] <= lex_plru_new0[gp_i >> 2];
						else if (lex_plru_grp_en1_w[gp_i] && lex_set_oh1_w[gp_i >> 2][kp_i])
							plru[gp_i*4 + kp_i] <= lex_plru_new1_w[gp_i >> 2];
						else if (lex_plru_grp_en2_w[gp_i] && lex_set_oh2_w[gp_i >> 2][kp_i])
							plru[gp_i*4 + kp_i] <= lex_plru_new2_w[gp_i >> 2];
						else if (lex_plru_grp_en3_w[gp_i] && lex_set_oh3_w[gp_i >> 2][kp_i])
							plru[gp_i*4 + kp_i] <= lex_plru_new3_w[gp_i >> 2];
						else if (mw_plru_grp_en[gp_i] && mw_plru_set_oh[gp_i >> 2][kp_i])
							plru[gp_i*4 + kp_i] <= mw_plru_new[gp_i >> 2];
					end
				end
			end
		end
	end else begin : g_plru_one
		always @(posedge clk or posedge rst_inv) begin
			if (rst_inv) begin
				for (gp_i = 0; gp_i < NSETS; gp_i = gp_i + 1)
					plru[gp_i] <= 3'd0;
			end else if (!sess_abort) begin
				for (gp_i = 0; gp_i < NGRPS; gp_i = gp_i + 1) begin
					for (kp_i = 0; kp_i < 4; kp_i = kp_i + 1) begin
						if (lex_plru_grp_en0[gp_i] && lex_set_oh0[gp_i >> 2][kp_i])
							plru[gp_i*4 + kp_i] <= lex_plru_new0[gp_i >> 2];
						else if (mw_plru_grp_en[gp_i] && mw_plru_set_oh[gp_i >> 2][kp_i])
							plru[gp_i*4 + kp_i] <= mw_plru_new[gp_i >> 2];
					end
				end
			end
		end
	end
	endgenerate

	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			st <= 13'd1 << IDLE;
			st_idle_prep_r <= 1'b0;
			ta_ready_r     <= 1'b0;
			inv_l1_r       <= 4'd0;
			inv_l2_r       <= {NGRPS{1'b0}};
			inv_ctl_r      <= 8'd0;
			idle_prep_l1_r <= 14'd0;
			st_cap_a_r     <= 64'd0;
			st_cap_clr_r   <= 64'd0;
			tex_we_r       <= 64'd0;
			st_cap_wts_r   <= 8'd0;
			st_cap_val_r   <= 16'd0;
			st_cap_meta_r  <= 22'd0;
			st_cap_cur_r   <= 20'd0;
			st_mwait_r     <= 14'd0;
			cur_step_rd_r  <= 20'd0;
			cur_step_ex_r  <= 20'd0;
			cur_step_msk_r <= 20'd0;
			mreq_ce_r      <= 12'd0;
			rd_lane_lfetch_r <= 4'd0;
			st_lfetch_r    <= 4'd0;
			for (j = 0; j < 24; j = j + 1)
				nxt_lane_r[j] <= 2'd0;
			tc_valid_r <= 1'b0;
			req_valid_r <= 1'b0;
			lane <= 2'd0;
			cur_mask <= 1'b0;
			no_more_lanes_q <= 24'd0;
			drop <= 1'b0;
			slot_err_s0 <= 1'b0;
			lchk_en <= 3'd0;
			lchk_ce <= 29'd0;
			lwait_ce <= 4'd0;
			lfetch_ce_rd <= {(2*REPS){1'b0}};
			lfetch_ce_grp <= {REPS{1'b0}};
			lfetch_ce_f <= 12'd0;
			b0_we_q <= {NS{1'b0}};
			tag_we_s01_q <= {WAYS{1'b0}};
			s0_vld_q <= {WAYS{1'b0}};
			s0_hit_w_q <= {WAYS{1'b0}};
			s0_need_q <= 1'b0;
			lex_plru_grp_en0 <= {NGRPS{1'b0}};
			mw_vld_grp_en    <= {NGRPS{1'b0}};
			mw_plru_grp_en   <= {NGRPS{1'b0}};
			for (g_idx = 0; g_idx < NSETS; g_idx = g_idx + 1)
				vld[g_idx] <= {WAYS{1'b0}};
		end else if (sess_abort) begin
			/* Preserve invalidation sweep during abort */
			inv_l1_r  <= {4{inv}};
			inv_ctl_r <= {8{inv}};
			for (g_idx = 0; g_idx < NGRPS; g_idx = g_idx + 1) begin
				inv_l2_r[g_idx] <= inv_l1_r[g_idx >> 2];
				for (k_idx = 0; k_idx < 4; k_idx = k_idx + 1) begin
					if (inv_l2_r[g_idx])
						vld[g_idx*4 + k_idx] <= {WAYS{1'b0}};
				end
			end
			/* Drain any in-flight AMB response cleanly, stop issuing new requests */
			if ((st[MWAIT] && !rsp_valid) || (st[MREQ] && req_valid_r && req_ready)) begin
				st         <= 13'd1 << MWAIT;
				st_mwait_r <= 14'h3FFF;
				drop       <= 1'b1;
			end else begin
				st         <= 13'd1 << IDLE;
				st_mwait_r <= 14'd0;
				drop       <= 1'b0;
			end
			st_idle_prep_r   <= 1'b0;
			ta_ready_r       <= 1'b0;
			tc_valid_r       <= 1'b0;
			req_valid_r      <= 1'b0;
			idle_prep_l1_r   <= 14'd0;
			st_cap_a_r       <= 64'd0;
			st_cap_clr_r     <= 64'd0;
			tex_we_r         <= 64'd0;
			st_cap_wts_r     <= 8'd0;
			st_cap_val_r     <= 16'd0;
			st_cap_meta_r    <= 22'd0;
			st_cap_cur_r     <= 20'd0;
			cur_step_rd_r    <= 20'd0;
			cur_step_ex_r    <= 20'd0;
			cur_step_msk_r   <= 20'd0;
			mreq_ce_r        <= 12'd0;
			rd_lane_lfetch_r <= 4'd0;
			st_lfetch_r      <= 4'd0;
			lane             <= 2'd0;
			cur_mask         <= 1'b0;
			no_more_lanes_q  <= 24'd0;
			slot_err_s0      <= 1'b0;
			lchk_en          <= 3'd0;
			lchk_ce          <= 29'd0;
			lwait_ce         <= 4'd0;
			lfetch_ce_rd     <= {(2*REPS){1'b0}};
			lfetch_ce_grp    <= {REPS{1'b0}};
			lfetch_ce_f      <= 12'd0;
			b0_we_q          <= {NS{1'b0}};
			tag_we_s01_q     <= {WAYS{1'b0}};
			lex_plru_grp_en0 <= {NGRPS{1'b0}};
			mw_vld_grp_en    <= {NGRPS{1'b0}};
			mw_plru_grp_en   <= {NGRPS{1'b0}};
		end else begin
			lchk_en   <= {3{st[LANE_TAG_WAIT]}};
			lchk_ce   <= {{9{lchk_en[2]}}, {10{lchk_en[1]}}, {10{lchk_en[0]}}};
			lwait_ce      <= {4{st[LANE_CHECK] && !any_miss}};
			lfetch_ce_rd  <= {(2*REPS){lfetch_en[0]}};
			lfetch_ce_grp <= {REPS{lfetch_en[1]}};
			lfetch_ce_f   <= {{3{lfetch_en[3]}}, {3{lfetch_en[2]}}, {3{lfetch_en[1]}}, {3{lfetch_en[0]}}};
			inv_l1_r  <= {4{inv}};
			inv_ctl_r <= {8{inv}};
			for (g_idx = 0; g_idx < NGRPS; g_idx = g_idx + 1) begin
				inv_l2_r[g_idx] <= inv_l1_r[g_idx >> 2];
				lex_plru_grp_en0[g_idx] <= lfetch_ce_grp[g_idx >> 2] && rd_plru_en0_w && (rd_set0_grp == g_idx[GRP_W-1:0]);
				mw_vld_grp_en[g_idx]    <= mwait_ok_g[g_idx >> 2] && (mline_set_q[IW-1:2] == g_idx[GRP_W-1:0]);
				mw_plru_grp_en[g_idx]   <= mwait_ok_g[g_idx >> 2] && (mline_set_q[IW-1:2] == g_idx[GRP_W-1:0]);
				for (k_idx = 0; k_idx < 4; k_idx = k_idx + 1) begin
					if (inv_l2_r[g_idx])
						vld[g_idx*4 + k_idx] <= {WAYS{1'b0}};
					else if (mw_vld_grp_en[g_idx] && mw_vld_set_oh[g_idx >> 2][k_idx]) begin
						for (w_idx = 0; w_idx < WAYS; w_idx = w_idx + 1) begin
							if (mw_way_oh[g_idx >> 2][w_idx])
								vld[g_idx*4 + k_idx][w_idx] <= !drop_q_rep[g_idx];
						end
					end
				end
			end

			/* Flat parallel one-hot FSM transitions with 2-cycle IDLE_PREP -> IDLE_CAP handshake */
			st[IDLE]          <= (st[IDLE] && !ta_valid) || (st[OUT] && tc_ready);
			st_idle_prep_r    <= st[IDLE] && ta_valid;
			idle_prep_l1_r    <= {14{st[IDLE] && ta_valid}};
			st[IDLE_CAP]      <= st_idle_prep_r;
			ta_ready_r        <= st_idle_prep_r;
			st_cap_a_r        <= {{16{idle_prep_l1_r[3]}}, {16{idle_prep_l1_r[2]}}, {16{idle_prep_l1_r[1]}}, {16{idle_prep_l1_r[0]}}};
			st_cap_clr_r      <= {{16{idle_prep_l1_r[7]}}, {16{idle_prep_l1_r[6]}}, {16{idle_prep_l1_r[5]}}, {16{idle_prep_l1_r[4]}}};
			st_cap_wts_r      <= {8{idle_prep_l1_r[8]}};
			st_cap_val_r      <= {16{idle_prep_l1_r[9]}};
			st_cap_meta_r     <= {{8{idle_prep_l1_r[13]}}, {14{idle_prep_l1_r[10]}}};
			st_cap_cur_r      <= {{4{idle_prep_l1_r[12]}}, {16{idle_prep_l1_r[11]}}};

			st[MREQ]          <= (st[LANE_CHECK] && any_miss) || (st[MREQ] && !req_ready);
			mreq_ce_r         <= {12{(st[LANE_CHECK] && any_miss) || (st[MREQ] && !req_ready)}};
			st[MWAIT]         <= (st[MREQ] && req_ready) || (st[MWAIT] && !mwait_err_b && !mwait_ok_st);
			st_mwait_r        <= {14{(st[MREQ] && req_ready) || (st[MWAIT] && !mwait_err_b && !mwait_ok_st)}};
			st[MW_WRITE]      <= mwait_ok_st;
			st[LANE_WAIT]     <= st[LANE_CHECK] && !any_miss;
			st[LANE_FETCH]    <= st[LANE_WAIT];
			st_lfetch_r       <= {4{st[LANE_WAIT]}};
			rd_lane_lfetch_r  <= {2{rd_lane}};
			st[LANE_EXTRACT]  <= st[LANE_FETCH];
			tex_we_r          <= {
				{16{st_lfetch_r[3] && (rd_lane_lfetch_r[3:2] == 2'd3)}},
				{16{st_lfetch_r[2] && (rd_lane_lfetch_r[3:2] == 2'd2)}},
				{16{st_lfetch_r[1] && (rd_lane_lfetch_r[1:0] == 2'd1)}},
				{16{st_lfetch_r[0] && (rd_lane_lfetch_r[1:0] == 2'd0)}}
			};
			st[OUT]           <= (st[IDLE_CAP] && ta_ctl2_b[0]) ||
			                     (st[LANE_TAG_RD] && !cur_mask && no_more_lanes_q[2]) ||
			                     (st[LANE_EXTRACT] && no_more_lanes_q[2]) ||
			                     (st[OUT] && !tc_ready);
			st[LANE_TAG_RD]   <= (st[IDLE_CAP] && !ta_ctl2_b[0]) ||
			                     (st[LANE_TAG_RD] && !cur_mask && !no_more_lanes_q[2]) ||
			                     (st[LANE_EXTRACT] && !no_more_lanes_q[2]) ||
			                     mwait_err_b || st[MW_WRITE];
			cur_step_rd_r     <= {20{(st[IDLE_CAP] && !ta_ctl2_b[0]) || (st[LANE_TAG_RD] && !cur_mask && !no_more_lanes_q[2]) || (st[LANE_EXTRACT] && !no_more_lanes_q[2]) || mwait_err_b || st[MW_WRITE]}};
			cur_step_ex_r     <= {20{st[LANE_FETCH]}};
			cur_step_msk_r    <= {20{st[IDLE_CAP] ? ta_mask[0] : ((st[LANE_TAG_RD] && !cur_mask && !no_more_lanes_q[2]) || (st[LANE_EXTRACT] && !no_more_lanes_q[2])) ? tc_mask[nxt_lane] : cur_mask}};
			st[LANE_CMP]      <= st[LANE_TAG_WAIT];
			st[LANE_CHECK]    <= st[LANE_CMP];
			st[LANE_TAG_WAIT] <= st[LANE_TAG_RD] && cur_mask;
			tc_valid_r        <= (st[IDLE_CAP] && ta_ctl2_b[0]) ||
			                     (st[LANE_TAG_RD] && !cur_mask && no_more_lanes_q[2]) ||
			                     (st[LANE_EXTRACT] && no_more_lanes_q[2]) ||
			                     (st[OUT] && !tc_ready);

			if (st_cap_meta_r[14])
				slot_err_s0 <= 1'b0;
			else if (st[LANE_EXTRACT] || (st[LANE_TAG_RD] && !cur_mask && !no_more_lanes_q[3]))
				slot_err_s0 <= 1'b0;
			else if (mwait_err_a)
				slot_err_s0 <= slot_err_s0 | err_match_s0_q;

			if (st_cap_meta_r[9]) begin
				lane <= 2'd0;
				cur_mask <= ta_mask[0];
			end else if ((st[LANE_TAG_RD] && !cur_mask && !no_more_lanes_q[0]) || (st[LANE_EXTRACT] && !no_more_lanes_q[0])) begin
				lane <= nxt_lane;
				cur_mask <= tc_mask[nxt_lane];
			end

			if (st_cap_meta_r[15]) begin
				for (j = 0; j < 6; j = j + 1)
					nxt_lane_r[j] <= 2'd1;
			end else if ((st[LANE_TAG_RD] && !cur_mask && !no_more_lanes_q[0]) || (st[LANE_EXTRACT] && !no_more_lanes_q[0])) begin
				for (j = 0; j < 6; j = j + 1)
					nxt_lane_r[j] <= {nxt_lane[1] ^ nxt_lane[0], ~nxt_lane[0]};
			end

			if (st_cap_meta_r[16]) begin
				for (j = 6; j < 12; j = j + 1)
					nxt_lane_r[j] <= 2'd1;
			end else if ((st[LANE_TAG_RD] && !cur_mask && !no_more_lanes_q[0]) || (st[LANE_EXTRACT] && !no_more_lanes_q[0])) begin
				for (j = 6; j < 12; j = j + 1)
					nxt_lane_r[j] <= {nxt_lane[1] ^ nxt_lane[0], ~nxt_lane[0]};
			end

			if (st_cap_meta_r[17]) begin
				for (j = 12; j < 18; j = j + 1)
					nxt_lane_r[j] <= 2'd1;
			end else if ((st[LANE_TAG_RD] && !cur_mask && !no_more_lanes_q[0]) || (st[LANE_EXTRACT] && !no_more_lanes_q[0])) begin
				for (j = 12; j < 18; j = j + 1)
					nxt_lane_r[j] <= {nxt_lane[1] ^ nxt_lane[0], ~nxt_lane[0]};
			end

			if (st_cap_meta_r[18]) begin
				for (j = 18; j < 24; j = j + 1)
					nxt_lane_r[j] <= 2'd1;
			end else if ((st[LANE_TAG_RD] && !cur_mask && !no_more_lanes_q[0]) || (st[LANE_EXTRACT] && !no_more_lanes_q[0])) begin
				for (j = 18; j < 24; j = j + 1)
					nxt_lane_r[j] <= {nxt_lane[1] ^ nxt_lane[0], ~nxt_lane[0]};
			end

			if (st_cap_meta_r[19]) begin
				no_more_lanes_q[11:0] <= {12{ta_mask[3:1] == 3'b000}};
			end else if ((st[LANE_TAG_RD] && !cur_mask && !no_more_lanes_q[0]) || (st[LANE_EXTRACT] && !no_more_lanes_q[0])) begin
				no_more_lanes_q[11:0] <= {12{no_more_next}};
			end

			if (st_cap_meta_r[20]) begin
				no_more_lanes_q[23:12] <= {12{ta_mask[3:1] == 3'b000}};
			end else if ((st[LANE_TAG_RD] && !cur_mask && !no_more_lanes_q[0]) || (st[LANE_EXTRACT] && !no_more_lanes_q[0])) begin
				no_more_lanes_q[23:12] <= {12{no_more_next}};
			end

			if (st[LANE_TAG_WAIT])
				s0_vld_q <= (inv_ctl_r[0] || inv) ? {WAYS{1'b0}} : s0_vld4_cur;

			if (st[LANE_CMP]) begin
				for (j = 0; j < WAYS; j = j + 1)
					s0_hit_w_q[j] <= !(inv_ctl_r[4] || inv) && ({s0_vld_q[j], s0_tag_w_q[j]} == {1'b1, s0_tag});
				s0_need_q <= use_slot[0] && !border0 && !slot_err[0];
			end

			if (st[LANE_CHECK] && any_miss) begin
				drop <= inv_ctl_r[6] || inv;
				req_valid_r <= 1'b1;
			end else if (st[MREQ] && req_ready) begin
				req_valid_r <= 1'b0;
			end

			if (st[MWAIT]) begin
				if (mwait_ok_we0)
					b0_we_q <= {NS{1'b1}};
				if (mwait_ok_we2) begin
					for (j = 0; j < WAYS; j = j + 1)
						tag_we_s01_q[j] <= (fill_way_q == j[1:0]);
				end
			end else if (st[MW_WRITE]) begin
				b0_we_q <= {NS{1'b0}};
				tag_we_s01_q <= {WAYS{1'b0}};
			end

			if (inv_ctl_r[0]) s0_vld_q <= {WAYS{1'b0}};
			if (inv_ctl_r[4]) s0_hit_w_q <= {WAYS{1'b0}};
			if (inv_ctl_r[6] || inv)
				drop <= 1'b1;
		end
	end

	/* Index mux outside always so IW <= 5 elaborates without [4:0] out-of-range slices */
	wire [IW-1:0] vld4_s0_idx  [0:N_P4-1];
	wire [IW-1:0] mline_v0_idx [0:N_P4-1];
	wire [IW-1:0] mline_v1_idx [0:N_P4-1];
	wire [IW-1:0] mline_v2_idx [0:N_P4-1];
	wire [IW-1:0] mline_v3_idx [0:N_P4-1];
	wire [IW-1:0] mline_p0_idx [0:N_P4-1];
	wire [IW-1:0] mline_p1_idx [0:N_P4-1];
	wire [IW-1:0] mline_p2_idx [0:N_P4-1];

	genvar gp;
	generate
		for (gp = 0; gp < N_P4; gp = gp + 1) begin : g_vld_idx
			if (IW > 5) begin : g_hi
				localparam [P4_BITS-1:0] GP_HI = gp;
				assign vld4_s0_idx[gp]  = {GP_HI, s0_set[4:0]};
				assign mline_v0_idx[gp] = {GP_HI, mline_set_v0[4:0]};
				assign mline_v1_idx[gp] = {GP_HI, mline_set_v1[4:0]};
				assign mline_v2_idx[gp] = {GP_HI, mline_set_v2[4:0]};
				assign mline_v3_idx[gp] = {GP_HI, mline_set_v3[4:0]};
				assign mline_p0_idx[gp] = {GP_HI, mline_set_p0[4:0]};
				assign mline_p1_idx[gp] = {GP_HI, mline_set_p1[4:0]};
				assign mline_p2_idx[gp] = {GP_HI, mline_set_p2[4:0]};
			end else begin : g_lo
				assign vld4_s0_idx[gp]  = s0_set;
				assign mline_v0_idx[gp] = mline_set_v0;
				assign mline_v1_idx[gp] = mline_set_v1;
				assign mline_v2_idx[gp] = mline_set_v2;
				assign mline_v3_idx[gp] = mline_set_v3;
				assign mline_p0_idx[gp] = mline_set_p0;
				assign mline_p1_idx[gp] = mline_set_p1;
				assign mline_p2_idx[gp] = mline_set_p2;
			end
		end
	endgenerate

	/* Reset-free bank lookup capture registers (avoid rst_n on FF enables) */
	always @(posedge clk) begin
		if (ce_lw_vld4[0]) begin
			for (g_idx = 0; g_idx < N_P4; g_idx = g_idx + 1)
				s0_vld4_q[g_idx] <= (inv_ctl_r[7] || inv) ? {WAYS{1'b0}} : vld[vld4_s0_idx[g_idx]];
		end
		if (st[LANE_CHECK] && any_miss) begin
			for (g_idx = 0; g_idx < N_P4; g_idx = g_idx + 1) begin
				mline_vld4_q0[g_idx]  <= vld[mline_v0_idx[g_idx]][0];
				mline_vld4_q1[g_idx]  <= vld[mline_v1_idx[g_idx]][1];
				mline_vld4_q2[g_idx]  <= vld[mline_v2_idx[g_idx]][2];
				mline_vld4_q3[g_idx]  <= vld[mline_v3_idx[g_idx]][3];
				mline_plru4_q0[g_idx] <= plru[mline_p0_idx[g_idx]][0];
				mline_plru4_q1[g_idx] <= plru[mline_p1_idx[g_idx]][1];
				mline_plru4_q2[g_idx] <= plru[mline_p2_idx[g_idx]][2];
			end
		end
	end

	/* Datapath border and unpack control registers: free-running without reset */
	always @(posedge clk) begin
		if (st_cap_meta_r[8])
			cur_bord0 <= ta_bord[0];
		else if (st[LANE_TAG_RD] && !cur_mask && !no_more_lanes_q[1])
			cur_bord0 <= tc_bord[{nxt_lane_r[0], 2'b00}];
		else if (st[LANE_EXTRACT] && !no_more_lanes_q[1])
			cur_bord0 <= tc_bord[{nxt_lane_r[0], 2'b00}];

		if (st[LANE_TAG_RD] && cur_mask) begin
			braw_c_lo0 <= (tc_ctl[7:6] == 2'd2) && (tc_ctl[19] || !tc_ctl[8] || !tc_ctl[1]);
			braw_c_lo1 <= (tc_ctl[7:6] == 2'd2) && (tc_ctl[19] || !tc_ctl[8] || !tc_ctl[1]);
			braw_c_hi0 <= (tc_ctl[7:6] == 2'd2) && !tc_ctl[19] && (!tc_ctl[8] || !tc_ctl[1]);
			braw_c_hi1 <= (tc_ctl[7:6] == 2'd2) && !tc_ctl[19];
			braw_c_hi2 <= ((tc_ctl[7:6] == 2'd2) && !tc_ctl[19] && (!tc_ctl[8] || tc_ctl[1])) ||
			              ((tc_ctl[7:6] == 2'd1) && !tc_ctl[8] && !tc_ctl[19]);
			braw_c_hi3 <= ((tc_ctl[7:6] == 2'd2) && !tc_ctl[19] && !tc_ctl[8]) ||
			              ((tc_ctl[7:6] == 2'd1) && !tc_ctl[8] && !tc_ctl[19]);
		end
	end

	wire unused_ok = &{1'b0, rsp_write, rsp_tag, st_cap_meta_r[12], ta_base_hi, ta_base_hi_q_w,
	                   ta_addr_cy, ta_tbuf_hi_q, err_match_hi_w,
	                   miss_slot, a0[ADDR_W-1:LINE_SHIFT], a1, a2, a3,
	                   pw1, pw2, pw3, pby1, pby2, pby3, s1_tag, s2_tag, s3_tag,
	                   b1_raddr, b2_raddr, b3_raddr, lsl, (NBANKS != 0),
	                   s1_tag_rdata[0], s2_tag_rdata[0], s3_tag_rdata[0],
	                   bank_q1[0], bank_q2[0], bank_q3[0],
	                   q1_w[0], q2_w[0], q3_w[0],
	                   lex_plru_grp_en1_w, lex_plru_grp_en2_w, lex_plru_grp_en3_w,
	                   lex_set_oh1_w[0], lex_set_oh2_w[0], lex_set_oh3_w[0],
	                   lex_plru_new1_w[0], lex_plru_new2_w[0], lex_plru_new3_w[0]};
endmodule

`default_nettype wire
