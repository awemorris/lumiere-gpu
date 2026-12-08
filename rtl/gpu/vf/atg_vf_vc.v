/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_vf_vc: Post-Transform Vertex Cache (PT-VC, Phase 033):
 * 32-entry fully-associative post-transform vertex cache for indexed draws.
 * Caches transformed vertex clip positions and varying attributes to eliminate
 * redundant vertex shader execution for shared vertices in index meshes.
 *
 * Lookup is zero-cycle combinational CAM match.
 * On hit: bypasses SU vertex shader issue and reuses cached vertex data.
 * On miss: vertex proceeds through SU, and result is committed upon shader completion.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_vf_vc #(
	parameter NENTRIES = 32,
	parameter VDATA_W  = 512,	/* Clip position (x, y, z, w) + point size + varyings */
	parameter SLOT_W   = 5
) (
	input  wire clk,
	input  wire rst_n,
	input  wire flush,	/* Cache flush on draw call boundary */

	/* Index lookup port */
	input  wire        lookup_valid,
	input  wire [31:0] lookup_index,
	output wire        hit,
	output wire [VDATA_W-1:0] hit_vdata,
	output wire [SLOT_W-1:0]  hit_slot,

	/* SU shader completion commit port */
	input  wire        commit_valid,
	input  wire [31:0] commit_index,
	input  wire [VDATA_W-1:0] commit_vdata
);
	(* keep = "true" *) wire rst_sync = !rst_n;

	/* Replicate entry_idx for 2x16-slice data muxes + control so eq gates have fanout <= 16 */
	reg [31:0]         entry_idx_a [0:NENTRIES-1];
	reg [31:0]         entry_idx_b [0:NENTRIES-1];
	reg [31:0]         entry_idx_c [0:NENTRIES-1];
	reg [VDATA_W-1:0]  entry_vdata [0:NENTRIES-1];
	(* keep = "true", equivalent_register_removal = "no" *) reg [NENTRIES-1:0] entry_valid_sl [0:31];
	(* keep = "true", equivalent_register_removal = "no" *) reg [NENTRIES-1:0] entry_valid_c;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NENTRIES-1:0] entry_valid_m0;
	/* 32-bit one-hot allocation pointers (0-cycle decode, updated in lo/hi halves for <= 16 loads) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [NENTRIES-1:0] alloc_ptr_w [0:1];
	(* keep = "true", equivalent_register_removal = "no" *) reg [NENTRIES-1:0] alloc_ptr_l [0:3];
	(* keep = "true", equivalent_register_removal = "no" *) reg [NENTRIES-1:0] alloc_ptr_ctrl, alloc_ptr_fwd;

	/* Stage C1 registers: commit_valid/flush captured as direct D; hit computed from registered c1_match */
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] c1_valid_ap, c1_flushed_ap;
	(* keep = "true", equivalent_register_removal = "no" *) reg [11:0] c1_valid_i_sl, c1_flushed_i_sl;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] c1_valid_wr_lo, c1_valid_wr_hi, c1_flushed_wr_lo, c1_flushed_wr_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] c1_valid_lu_lo, c1_valid_lu_hi, c1_flushed_lu_lo, c1_flushed_lu_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] c1_valid_ev_lo, c1_valid_ev_hi, c1_flushed_ev_lo, c1_flushed_ev_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] c1_valid_by_sl, c1_flushed_by_sl;
	(* keep = "true", equivalent_register_removal = "no" *) reg        c1_valid_ctrl_lo, c1_valid_ctrl_hi, c1_flushed_ctrl_lo, c1_flushed_ctrl_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg        c1_valid_by_ctrl, c1_flushed_by_ctrl;
	(* keep = "true", equivalent_register_removal = "no" *) reg [11:0] c1_valid_c0, c1_flushed_c0;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]  c1_valid_fwd, c1_flushed_fwd;
	(* keep = "true", equivalent_register_removal = "no" *) reg        c1_valid_ev_c_lo, c1_valid_ev_c_hi, c1_flushed_ev_c_lo, c1_flushed_ev_c_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg        c1_valid_ev_m_lo, c1_valid_ev_m_hi, c1_flushed_ev_m_lo, c1_flushed_ev_m_hi;

	/* Fanout-bounded flush tree (<= 16 loads per leaf) */
	genvar gi, gs, gk;
	wire [63:0] flush_sl;
	wire [23:0] flush_ap;
	wire [31:0] flush_fl;
	generate
`ifdef SYNTH_KINTEX7
		wire [7:0] flush_m;
		for (gi = 0; gi < 8; gi = gi + 1) begin : g_fl_m
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_fl_m (.O(flush_m[gi]), .I0(flush));
		end
		for (gi = 0; gi < 64; gi = gi + 1) begin : g_fl_sl
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_fl_sl (.O(flush_sl[gi]), .I0(flush_m[gi[5:3]]));
		end
		for (gi = 0; gi < 24; gi = gi + 1) begin : g_fl_ap
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_fl_ap (.O(flush_ap[gi]), .I0(flush_m[gi % 8]));
		end
		for (gi = 0; gi < 32; gi = gi + 1) begin : g_fl_fl
			(* KEEP = "TRUE", DONT_TOUCH = "TRUE" *)
			LUT1 #(.INIT(2'b10)) u_fl_fl (.O(flush_fl[gi]), .I0(flush_m[gi[4:2]]));
		end
`else
		assign flush_sl = {64{flush}};
		assign flush_ap = {24{flush}};
		assign flush_fl = {32{flush}};
`endif
	endgenerate

	(* keep = "true", equivalent_register_removal = "no" *) reg [NENTRIES-1:0] c1_match_w [0:1];
	(* keep = "true", equivalent_register_removal = "no" *) reg [NENTRIES-1:0] c1_match_l [0:3];
	(* keep = "true", equivalent_register_removal = "no" *) reg [NENTRIES-1:0] c1_match_ctrl, c1_match_i, c1_match_fwd;
	(* keep = "true", equivalent_register_removal = "no" *) reg [16:0] c1_hit_w_grp [0:1];
	(* keep = "true", equivalent_register_removal = "no" *) reg [16:0] c1_hit_lu_grp [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [16:0] c1_hit_ev_grp [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [16:0] c1_hit_ctrl_grp, c1_hit_i_grp, c1_hit_fwd_grp, c1_hit_ev_c_grp, c1_hit_ev_c_grp_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [16:0] c1_hit_ap_grp [0:15];

	(* keep = "true" *) wire [3:0] c1_hit_w0_b, c1_hit_w1_b;
	(* keep = "true" *) wire [7:0] c1_hit_lu_b [0:7];
	(* dont_touch = "true" *) wire [15:0] c1_hit_ev_b [0:7];
	(* keep = "true" *) wire [3:0] c1_hit_ctrl_b, c1_hit_ev_c_b;
	(* keep = "true" *) wire [7:0] c1_hit_i_b, c1_hit_fwd_b;
	(* keep = "true" *) wire [15:0] c1_hit_ap;
	generate
		for (gs = 0; gs < 4; gs = gs + 1) begin : g_hit_red4
			assign c1_hit_w0_b[gs]   = |c1_hit_w_grp[0];
			assign c1_hit_w1_b[gs]   = |c1_hit_w_grp[1];
			assign c1_hit_ctrl_b[gs] = |c1_hit_ctrl_grp;
			assign c1_hit_ev_c_b[gs] = |c1_hit_ev_c_grp;
		end
		for (gs = 0; gs < 8; gs = gs + 1) begin : g_hit_red8
			assign c1_hit_i_b[gs]   = |c1_hit_i_grp;
			assign c1_hit_fwd_b[gs] = |c1_hit_fwd_grp;
			for (gk = 0; gk < 8; gk = gk + 1) begin : g_hit_red8_b
				assign c1_hit_lu_b[gs][gk] = |c1_hit_lu_grp[gs];
			end
			for (gk = 0; gk < 16; gk = gk + 1) begin : g_hit_red16_b
`ifdef SYNTH_KINTEX7
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_chev (.I0(|c1_hit_ev_grp[gs]), .O(c1_hit_ev_b[gs][gk]));
`else
				assign c1_hit_ev_b[gs][gk] = |c1_hit_ev_grp[gs];
`endif
			end
		end
		for (gs = 0; gs < 16; gs = gs + 1) begin : g_hit_red16
			assign c1_hit_ap[gs] = |c1_hit_ap_grp[gs];
		end
	endgenerate

	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] c1_idx_a0, c1_idx_a1, c1_idx_b0, c1_idx_b1, c1_idx_c0, c1_idx_c1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] c1_idx_cmp0, c1_idx_cmp1, c1_idx_cmp2, c1_idx_cmp3, c1_idx_cmp4, c1_idx_cmp5;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] c1_idx_cmp6, c1_idx_cmp7, c1_idx_cmp8, c1_idx_cmp9, c1_idx_cmp10, c1_idx_cmp11;
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] c1_idx_lu_a, c1_idx_lu_b, c1_idx_lu_c;
	(* keep = "true", equivalent_register_removal = "no" *) reg [VDATA_W-1:0] c1_vdata_0, c1_vdata_1, c1_vdata_lu;

	wire [NENTRIES-1:0] c1_alloc_w [0:1];
	wire [NENTRIES-1:0] c1_alloc_lu [0:7];
	wire [NENTRIES-1:0] c1_alloc_ev [0:7];
	wire [NENTRIES-1:0] c1_alloc_ctrl, c1_alloc_i, c1_alloc_fwd;
	generate
		for (gs = 0; gs < 4; gs = gs + 1) begin: g_c1_alloc_bytes
			assign c1_alloc_w[0][8*gs +: 8] = c1_hit_w0_b[gs]   ? c1_match_w[0][8*gs +: 8] : alloc_ptr_w[0][8*gs +: 8];
			assign c1_alloc_w[1][8*gs +: 8] = c1_hit_w1_b[gs]   ? c1_match_w[1][8*gs +: 8] : alloc_ptr_w[1][8*gs +: 8];
			assign c1_alloc_ctrl[8*gs +: 8] = c1_hit_ctrl_b[gs] ? c1_match_ctrl[8*gs +: 8] : alloc_ptr_ctrl[8*gs +: 8];
		end
		for (gs = 0; gs < 8; gs = gs + 1) begin: g_c1_alloc_nibble
			assign c1_alloc_i[4*gs +: 4]    = c1_hit_i_b[gs]    ? c1_match_i[4*gs +: 4]    : alloc_ptr_ctrl[4*gs +: 4];
			assign c1_alloc_fwd[4*gs +: 4]  = c1_hit_fwd_b[gs]  ? c1_match_fwd[4*gs +: 4]  : alloc_ptr_fwd[4*gs +: 4];
		end
		for (gs = 0; gs < 8; gs = gs + 1) begin : g_c1_alloc_l
			for (gk = 0; gk < 8; gk = gk + 1) begin : g_c1_alloc_lb
				assign c1_alloc_lu[gs][4*gk +: 4] = c1_hit_lu_b[gs][gk] ? c1_match_l[gs >> 1][4*gk +: 4] : alloc_ptr_l[gs >> 1][4*gk +: 4];
			end
			for (gk = 0; gk < 16; gk = gk + 1) begin : g_c1_alloc_eb
				assign c1_alloc_ev[gs][2*gk +: 2] = c1_hit_ev_b[gs][gk] ? c1_match_l[gs >> 1][2*gk +: 2] : alloc_ptr_l[gs >> 1][2*gk +: 2];
			end
		end
	endgenerate

	/* Stage C0 incoming commit match: compare raw entry against commit_index first (CARRY4),
	 * then mask evicted entry in 1 LUT5/LUT6 per 2-entry group so c1_hit_ev_c_grp -> c0_grp_hit is <= 3 LUTs */
	wire [NENTRIES-1:0] c0_match_raw;
	wire [NENTRIES-1:0] c0_match_masked;
	(* keep = "true" *) wire c1_evc_0_t0 = |c1_hit_ev_c_grp[5:0];
	(* keep = "true" *) wire c1_evc_0_t1 = |c1_hit_ev_c_grp[11:6];
	(* keep = "true" *) wire c1_evc_0_t2 = |c1_hit_ev_c_grp[16:12];
	(* keep = "true" *) wire c1_evc_1_t0 = |c1_hit_ev_c_grp[5:0];
	(* keep = "true" *) wire c1_evc_1_t1 = |c1_hit_ev_c_grp[11:6];
	(* keep = "true" *) wire c1_evc_1_t2 = |c1_hit_ev_c_grp[16:12];
	(* keep = "true" *) wire c1_evc_m0_t0 = |c1_hit_ev_c_grp[5:0];
	(* keep = "true" *) wire c1_evc_m0_t1 = |c1_hit_ev_c_grp[11:6];
	(* keep = "true" *) wire c1_evc_m0_t2 = |c1_hit_ev_c_grp[16:12];
	(* keep = "true" *) wire c1_evc_m1_t0 = |c1_hit_ev_c_grp[5:0];
	(* keep = "true" *) wire c1_evc_m1_t1 = |c1_hit_ev_c_grp[11:6];
	(* keep = "true" *) wire c1_evc_m1_t2 = |c1_hit_ev_c_grp[16:12];
	(* keep = "true" *) wire c1_evc_2_t0 = |c1_hit_ev_c_grp_b[5:0];
	(* keep = "true" *) wire c1_evc_2_t1 = |c1_hit_ev_c_grp_b[11:6];
	(* keep = "true" *) wire c1_evc_2_t2 = |c1_hit_ev_c_grp_b[16:12];
	(* keep = "true" *) wire c1_evc_3_t0 = |c1_hit_ev_c_grp_b[5:0];
	(* keep = "true" *) wire c1_evc_3_t1 = |c1_hit_ev_c_grp_b[11:6];
	(* keep = "true" *) wire c1_evc_3_t2 = |c1_hit_ev_c_grp_b[16:12];
	(* keep = "true" *) wire c1_evc_4_t0 = |c1_hit_ev_c_grp_b[5:0];
	(* keep = "true" *) wire c1_evc_4_t1 = |c1_hit_ev_c_grp_b[11:6];
	(* keep = "true" *) wire c1_evc_4_t2 = |c1_hit_ev_c_grp_b[16:12];
	wire [3:0] c1_evict_grp_0, c1_evict_grp_1, c1_evict_grp_2, c1_evict_grp_3, c1_evict_grp_4, c1_evict_grp_m;
	generate
		for (gs = 0; gs < 4; gs = gs + 1) begin: g_c0_eff_b
			assign c1_evict_grp_0[gs] = c1_valid_fwd[gs] && !c1_flushed_fwd[gs] && !c1_evc_0_t0 && !c1_evc_0_t1 && !c1_evc_0_t2;
			assign c1_evict_grp_1[gs] = c1_valid_fwd[gs] && !c1_flushed_fwd[gs] && !c1_evc_1_t0 && !c1_evc_1_t1 && !c1_evc_1_t2;
			assign c1_evict_grp_2[gs] = c1_valid_fwd[gs] && !c1_flushed_fwd[gs] && !c1_evc_2_t0 && !c1_evc_2_t1 && !c1_evc_2_t2;
			assign c1_evict_grp_3[gs] = c1_valid_fwd[gs] && !c1_flushed_fwd[gs] && !c1_evc_3_t0 && !c1_evc_3_t1 && !c1_evc_3_t2;
			assign c1_evict_grp_4[gs] = c1_valid_fwd[gs] && !c1_flushed_fwd[gs] && !c1_evc_4_t0 && !c1_evc_4_t1 && !c1_evc_4_t2;
			assign c1_evict_grp_m[gs] = (gs < 2)
				? (c1_valid_fwd[gs] && !c1_flushed_fwd[gs] && !c1_evc_m0_t0 && !c1_evc_m0_t1 && !c1_evc_m0_t2)
				: (c1_valid_fwd[gs] && !c1_flushed_fwd[gs] && !c1_evc_m1_t0 && !c1_evc_m1_t1 && !c1_evc_m1_t2);
			for (gi = 8*gs; gi < 8*gs + 8; gi = gi + 1) begin: g_e
				assign c0_match_masked[gi] = c0_match_raw[gi] && !(c1_evict_grp_m[gs] && alloc_ptr_fwd[gi]);
			end
		end
		for (gi = 0; gi < NENTRIES; gi = gi + 1) begin: g_commit_match
			assign c0_match_raw[gi] = ({entry_valid_m0[gi], entry_idx_a[gi]} == {1'b1, commit_index});
		end
	endgenerate

	wire c0_same_c1_0  = c1_valid_c0[0]  && !c1_flushed_c0[0]  && (c1_idx_cmp0  == commit_index);
	wire c0_same_c1_1  = c1_valid_c0[1]  && !c1_flushed_c0[1]  && (c1_idx_cmp1  == commit_index);
	wire c0_same_c1_2  = c1_valid_c0[2]  && !c1_flushed_c0[2]  && (c1_idx_cmp2  == commit_index);
	wire c0_same_c1_3  = c1_valid_c0[3]  && !c1_flushed_c0[3]  && (c1_idx_cmp3  == commit_index);
	wire c0_same_c1_4  = c1_valid_c0[4]  && !c1_flushed_c0[4]  && (c1_idx_cmp4  == commit_index);
	wire c0_same_c1_5  = c1_valid_c0[5]  && !c1_flushed_c0[5]  && (c1_idx_cmp5  == commit_index);
	wire c0_same_c1_6  = c1_valid_c0[6]  && !c1_flushed_c0[6]  && (c1_idx_cmp6  == commit_index);
	wire c0_same_c1_7  = c1_valid_c0[7]  && !c1_flushed_c0[7]  && (c1_idx_cmp7  == commit_index);
	wire c0_same_c1_8  = c1_valid_c0[8]  && !c1_flushed_c0[8]  && (c1_idx_cmp8  == commit_index);
	wire c0_same_c1_9  = c1_valid_c0[9]  && !c1_flushed_c0[9]  && (c1_idx_cmp9  == commit_index);
	wire c0_same_c1_10 = c1_valid_c0[10] && !c1_flushed_c0[10] && (c1_idx_cmp10 == commit_index);
	wire c0_same_c1_11 = c1_valid_c0[11] && !c1_flushed_c0[11] && (c1_idx_cmp11 == commit_index);

	/* 17-bit partial ORs (16x 2-entry groups + c0_same_c1, 5 replicated copies for fanout <= 8) */
	wire [16:0] c0_grp_hit_0, c0_grp_hit_1, c0_grp_hit_2, c0_grp_hit_3, c0_grp_hit_4;
	generate
		for (gs = 0; gs < 16; gs = gs + 1) begin: g_c0_grp16
			(* dont_touch = "true" *) wire g_hit_0 = (c0_match_raw[2*gs] && !(c1_evict_grp_0[gs >> 2] && alloc_ptr_fwd[2*gs])) || (c0_match_raw[2*gs + 1] && !(c1_evict_grp_0[gs >> 2] && alloc_ptr_fwd[2*gs + 1]));
			(* dont_touch = "true" *) wire g_hit_1 = (c0_match_raw[2*gs] && !(c1_evict_grp_1[gs >> 2] && alloc_ptr_fwd[2*gs])) || (c0_match_raw[2*gs + 1] && !(c1_evict_grp_1[gs >> 2] && alloc_ptr_fwd[2*gs + 1]));
			(* dont_touch = "true" *) wire g_hit_2 = (c0_match_raw[2*gs] && !(c1_evict_grp_2[gs >> 2] && alloc_ptr_fwd[2*gs])) || (c0_match_raw[2*gs + 1] && !(c1_evict_grp_2[gs >> 2] && alloc_ptr_fwd[2*gs + 1]));
			(* dont_touch = "true" *) wire g_hit_3 = (c0_match_raw[2*gs] && !(c1_evict_grp_3[gs >> 2] && alloc_ptr_fwd[2*gs])) || (c0_match_raw[2*gs + 1] && !(c1_evict_grp_3[gs >> 2] && alloc_ptr_fwd[2*gs + 1]));
			(* dont_touch = "true" *) wire g_hit_4 = (c0_match_raw[2*gs] && !(c1_evict_grp_4[gs >> 2] && alloc_ptr_fwd[2*gs])) || (c0_match_raw[2*gs + 1] && !(c1_evict_grp_4[gs >> 2] && alloc_ptr_fwd[2*gs + 1]));
			assign c0_grp_hit_0[gs] = g_hit_0;
			assign c0_grp_hit_1[gs] = g_hit_1;
			assign c0_grp_hit_2[gs] = g_hit_2;
			assign c0_grp_hit_3[gs] = g_hit_3;
			assign c0_grp_hit_4[gs] = g_hit_4;
		end
	endgenerate
	assign c0_grp_hit_0[16] = c0_same_c1_4;
	assign c0_grp_hit_1[16] = c0_same_c1_5;
	assign c0_grp_hit_2[16] = c0_same_c1_6;
	assign c0_grp_hit_3[16] = c0_same_c1_7;
	assign c0_grp_hit_4[16] = c0_same_c1_8;

	wire [NENTRIES-1:0] c0_match_fwd;
	assign c0_match_fwd[7:0]   = c0_same_c1_0 ? c1_alloc_fwd[7:0]   : c0_match_masked[7:0];
	assign c0_match_fwd[15:8]  = c0_same_c1_1 ? c1_alloc_fwd[15:8]  : c0_match_masked[15:8];
	assign c0_match_fwd[23:16] = c0_same_c1_2 ? c1_alloc_fwd[23:16] : c0_match_masked[23:16];
	assign c0_match_fwd[31:24] = c0_same_c1_3 ? c1_alloc_fwd[31:24] : c0_match_masked[31:24];

	/* CAM Lookup logic (0-cycle; active-low != comparators + early valid-data pre-gating) */
	wire c1_eq_lu_a_n = (c1_idx_lu_a != lookup_index);
	wire c1_eq_lu_b_n = (c1_idx_lu_b != lookup_index);
	wire c1_eq_lu_c_n = (c1_idx_lu_c != lookup_index);
	wire c1_hit_lu_ctrl = !(c1_eq_lu_c_n | !(c1_valid_by_ctrl && !c1_flushed_by_ctrl));
	wire [31:0] c1_hit_lu_sl;
	generate
		for (gs = 0; gs < 16; gs = gs + 1) begin: g_c1_lu_sl
			wire en_by_a_n = !(c1_valid_by_sl[gs]    && !c1_flushed_by_sl[gs]);
			wire en_by_b_n = !(c1_valid_by_sl[16+gs] && !c1_flushed_by_sl[16+gs]);
			assign c1_hit_lu_sl[gs]    = !(c1_eq_lu_a_n | en_by_a_n);
			assign c1_hit_lu_sl[16+gs] = !(c1_eq_lu_b_n | en_by_b_n);
		end
	endgenerate

	wire [NENTRIES-1:0] eq_lu_a_n, eq_lu_b_n, eq_lu_c_n;
	wire [NENTRIES-1:0] c1_mask_lu [0:31];
	wire [NENTRIES-1:0] c1_mask_ev [0:31];
	wire [NENTRIES-1:0] match_sl   [0:31];
	wire [NENTRIES-1:0] match_ctrl;
	wire [NENTRIES-1:0] c1_mask_ctrl_w;
	generate
		for (gi = 0; gi < NENTRIES; gi = gi + 1) begin: g_match
			wire cv_ctrl = (gi < 16) ? (c1_valid_ctrl_lo && !c1_flushed_ctrl_lo) : (c1_valid_ctrl_hi && !c1_flushed_ctrl_hi);
			assign eq_lu_a_n[gi] = (entry_idx_a[gi] != lookup_index);
			assign eq_lu_b_n[gi] = (entry_idx_b[gi] != lookup_index);
			assign eq_lu_c_n[gi] = (entry_idx_c[gi] != lookup_index);

			assign c1_mask_ctrl_w[gi] = cv_ctrl && c1_alloc_ctrl[gi];
			wire en_ctrl_n = !(entry_valid_c[gi] && !c1_mask_ctrl_w[gi]);
			assign match_ctrl[gi] = ~(eq_lu_c_n[gi] | en_ctrl_n);
			for (gs = 0; gs < 32; gs = gs + 1) begin: g_msl
				wire cv_lu = (gi < 16) ? (c1_valid_lu_lo[gs] && !c1_flushed_lu_lo[gs]) : (c1_valid_lu_hi[gs] && !c1_flushed_lu_hi[gs]);
				wire cv_ev = (gi < 16) ? (c1_valid_ev_lo[gs] && !c1_flushed_ev_lo[gs]) : (c1_valid_ev_hi[gs] && !c1_flushed_ev_hi[gs]);
				assign c1_mask_lu[gs][gi] = cv_lu && c1_alloc_lu[gs >> 2][gi];
				assign c1_mask_ev[gs][gi] = cv_ev && c1_alloc_ev[gs >> 2][gi];
				wire en_sl_n = !(entry_valid_sl[gs][gi] && !c1_mask_lu[gs][gi]);
				assign match_sl[gs][gi] = (gs < 16) ?
					~(eq_lu_a_n[gi] | en_sl_n) :
					~(eq_lu_b_n[gi] | en_sl_n);
			end
		end
	endgenerate

	/* Balanced 5-level binary NOR/NAND tree for cam_hit, with c1_hit_lu_ctrl & lookup_valid fused via AOI at root */
	wire [15:0] lu_n1;
	wire [7:0]  lu_p2;
	wire [3:0]  lu_n3;
	wire [1:0]  lu_p4;
	generate
		for (gi = 0; gi < 16; gi = gi + 1) begin: g_lu1
			assign lu_n1[gi] = ~(match_ctrl[2*gi] | match_ctrl[2*gi+1]);
		end
		for (gi = 0; gi < 8; gi = gi + 1) begin: g_lu2
			assign lu_p2[gi] = ~(lu_n1[2*gi] & lu_n1[2*gi+1]);
		end
		for (gi = 0; gi < 4; gi = gi + 1) begin: g_lu3
			assign lu_n3[gi] = ~(lu_p2[2*gi] | lu_p2[2*gi+1]);
		end
		for (gi = 0; gi < 2; gi = gi + 1) begin: g_lu4
			assign lu_p4[gi] = ~(lu_n3[2*gi] & lu_n3[2*gi+1]);
		end
	endgenerate
	wire cam_hit_n = ~(lu_p4[0] | lu_p4[1]);
	assign hit = ~((!c1_hit_lu_ctrl & cam_hit_n) | !lookup_valid);

	/* One-hot to binary slot index (OR-mask tree, 0-cycle) */
	wire [SLOT_W-1:0] cam_slot, c1_slot;
	generate
		for (gi = 0; gi < SLOT_W; gi = gi + 1) begin: g_slot_enc
			wire [NENTRIES-1:0] cam_sbits, c1_sbits;
			genvar sj;
			for (sj = 0; sj < NENTRIES; sj = sj + 1) begin: g_sb
				assign cam_sbits[sj] = (((sj >> gi) & 1) != 0) ? match_ctrl[sj] : 1'b0;
				assign c1_sbits[sj]  = (((sj >> gi) & 1) != 0) ? c1_alloc_ctrl[sj] : 1'b0;
			end
			assign cam_slot[gi] = |cam_sbits;
			assign c1_slot[gi]  = |c1_sbits;
		end
	endgenerate
	assign hit_slot = c1_hit_lu_ctrl ? c1_slot : cam_slot;

	/* Balanced 5-level binary NAND/NOR tree for hit_vdata (entries 0..31 -> 16->8->4->2->1 + C1 root fuse) */
	wire [VDATA_W-1:0] vd_n0 [0:31];
	wire [VDATA_W-1:0] vd_p1 [0:15];
	wire [VDATA_W-1:0] vd_n2 [0:7];
	wire [VDATA_W-1:0] vd_p3 [0:3];
	wire [VDATA_W-1:0] vd_n4 [0:1];
	wire [VDATA_W-1:0] vd_c1_n;
	generate
		for (gs = 0; gs < 32; gs = gs + 1) begin: g_vd0_sl
			for (gi = 0; gi < 32; gi = gi + 1) begin: g_vd0_e
				assign vd_n0[gi][16*gs +: 16] = ~(entry_vdata[gi][16*gs +: 16] & {16{match_sl[gs][gi]}});
			end
			assign vd_c1_n[16*gs +: 16] = ~(c1_vdata_lu[16*gs +: 16] & {16{c1_hit_lu_sl[gs]}});
		end
		for (gi = 0; gi < 16; gi = gi + 1) begin: g_vd1
			assign vd_p1[gi] = ~(vd_n0[2*gi] & vd_n0[2*gi+1]);
		end
		for (gi = 0; gi < 8; gi = gi + 1) begin: g_vd2
			assign vd_n2[gi] = ~(vd_p1[2*gi] | vd_p1[2*gi+1]);
		end
		for (gi = 0; gi < 4; gi = gi + 1) begin: g_vd3
			assign vd_p3[gi] = ~(vd_n2[2*gi] & vd_n2[2*gi+1]);
		end
		for (gi = 0; gi < 2; gi = gi + 1) begin: g_vd4
			assign vd_n4[gi] = ~(vd_p3[2*gi] | vd_p3[2*gi+1]);
		end
	endgenerate
	wire [VDATA_W-1:0] vd_or32 = ~(vd_n4[0] & vd_n4[1]);
	assign hit_vdata = vd_or32 | ~vd_c1_n;

	/* Stage C1 payload registers without reset/flush/commit_valid gating */
	integer si, si_hit;
	always @(posedge clk) begin
		c1_idx_a0   <= commit_index;
		c1_idx_a1   <= commit_index;
		c1_idx_b0   <= commit_index;
		c1_idx_b1   <= commit_index;
		c1_idx_c0   <= commit_index;
		c1_idx_c1   <= commit_index;
		c1_idx_cmp0  <= commit_index;
		c1_idx_cmp1  <= commit_index;
		c1_idx_cmp2  <= commit_index;
		c1_idx_cmp3  <= commit_index;
		c1_idx_cmp4  <= commit_index;
		c1_idx_cmp5  <= commit_index;
		c1_idx_cmp6  <= commit_index;
		c1_idx_cmp7  <= commit_index;
		c1_idx_cmp8  <= commit_index;
		c1_idx_cmp9  <= commit_index;
		c1_idx_cmp10 <= commit_index;
		c1_idx_cmp11 <= commit_index;
		c1_idx_lu_a  <= commit_index;
		c1_idx_lu_b  <= commit_index;
		c1_idx_lu_c  <= commit_index;
		c1_vdata_0   <= commit_vdata;
		c1_vdata_1   <= commit_vdata;
		c1_vdata_lu  <= commit_vdata;

		c1_match_w[0]  <= c0_match_fwd;
		c1_match_w[1]  <= c0_match_fwd;
		c1_match_l[0]  <= c0_match_fwd;
		c1_match_l[1]  <= c0_match_fwd;
		c1_match_l[2]  <= c0_match_fwd;
		c1_match_l[3]  <= c0_match_fwd;
		c1_match_ctrl  <= c0_match_fwd;
		c1_match_i     <= c0_match_fwd;
		c1_match_fwd   <= c0_match_fwd;
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			c1_hit_w_grp[0] <= 17'd0; c1_hit_w_grp[1] <= 17'd0;
			for (si_hit = 0; si_hit < 8; si_hit = si_hit + 1) begin
				c1_hit_lu_grp[si_hit] <= 17'd0;
				c1_hit_ev_grp[si_hit] <= 17'd0;
			end
			c1_hit_ctrl_grp <= 17'd0; c1_hit_i_grp    <= 17'd0;
			c1_hit_fwd_grp  <= 17'd0; c1_hit_ev_c_grp <= 17'd0; c1_hit_ev_c_grp_b <= 17'd0;
			for (si_hit = 0; si_hit < 16; si_hit = si_hit + 1)
				c1_hit_ap_grp[si_hit] <= 17'd0;
		end else if (commit_valid) begin
			c1_hit_w_grp[0] <= c0_grp_hit_0;
			c1_hit_w_grp[1] <= c0_grp_hit_0;
			for (si_hit = 0; si_hit < 8; si_hit = si_hit + 1) begin
				c1_hit_lu_grp[si_hit] <= c0_grp_hit_1;
				c1_hit_ev_grp[si_hit] <= c0_grp_hit_2;
			end
			c1_hit_ctrl_grp <= c0_grp_hit_0;
			c1_hit_i_grp    <= c0_grp_hit_0;
			c1_hit_fwd_grp  <= c0_grp_hit_0;
			c1_hit_ev_c_grp <= c0_grp_hit_0;
			c1_hit_ev_c_grp_b <= c0_grp_hit_1;
			for (si_hit = 0; si_hit < 8; si_hit = si_hit + 1) begin
				c1_hit_ap_grp[si_hit]     <= c0_grp_hit_3;
				c1_hit_ap_grp[8 + si_hit] <= c0_grp_hit_4;
			end
		end
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			for (si = 0; si < 32; si = si + 1)
				entry_valid_sl[si] <= {NENTRIES{1'b0}};
			entry_valid_c  <= {NENTRIES{1'b0}};
			entry_valid_m0 <= {NENTRIES{1'b0}};
			for (si = 0; si < 2; si = si + 1)
				alloc_ptr_w[si] <= {{NENTRIES-1{1'b0}}, 1'b1};
			for (si = 0; si < 4; si = si + 1)
				alloc_ptr_l[si] <= {{NENTRIES-1{1'b0}}, 1'b1};
			alloc_ptr_ctrl <= {{NENTRIES-1{1'b0}}, 1'b1};
			alloc_ptr_fwd  <= {{NENTRIES-1{1'b0}}, 1'b1};
			c1_valid_ap      <= 16'd0; c1_flushed_ap      <= 16'd0;
			c1_valid_i_sl    <= 12'd0; c1_flushed_i_sl    <= 12'd0;
			c1_valid_wr_lo   <= 32'd0; c1_valid_wr_hi     <= 32'd0;
			c1_flushed_wr_lo <= 32'd0; c1_flushed_wr_hi   <= 32'd0;
			c1_valid_lu_lo   <= 32'd0; c1_valid_lu_hi     <= 32'd0;
			c1_flushed_lu_lo <= 32'd0; c1_flushed_lu_hi   <= 32'd0;
			c1_valid_ev_lo   <= 32'd0; c1_valid_ev_hi     <= 32'd0;
			c1_flushed_ev_lo <= 32'd0; c1_flushed_ev_hi   <= 32'd0;
			c1_valid_by_sl   <= 32'd0; c1_flushed_by_sl   <= 32'd0;
			c1_valid_ctrl_lo <= 1'b0;  c1_valid_ctrl_hi   <= 1'b0;
			c1_flushed_ctrl_lo <= 1'b0; c1_flushed_ctrl_hi <= 1'b0;
			c1_valid_by_ctrl <= 1'b0;  c1_flushed_by_ctrl <= 1'b0;
			c1_valid_c0      <= 12'd0; c1_flushed_c0      <= 12'd0;
			c1_valid_fwd     <= 4'd0;  c1_flushed_fwd     <= 4'd0;
			c1_valid_ev_c_lo <= 1'b0;  c1_valid_ev_c_hi   <= 1'b0;
			c1_flushed_ev_c_lo <= 1'b0; c1_flushed_ev_c_hi <= 1'b0;
			c1_valid_ev_m_lo <= 1'b0;  c1_valid_ev_m_hi   <= 1'b0;
			c1_flushed_ev_m_lo <= 1'b0; c1_flushed_ev_m_hi <= 1'b0;
		end else begin
			for (si = 0; si < 32; si = si + 1) begin : blk_ev_sl
				if (flush_sl[2*si])     entry_valid_sl[si][15:0]  <= 16'd0;
				else                    entry_valid_sl[si][15:0]  <= entry_valid_sl[si][15:0]  | c1_mask_ev[si][15:0];
				if (flush_sl[2*si + 1]) entry_valid_sl[si][31:16] <= 16'd0;
				else                    entry_valid_sl[si][31:16] <= entry_valid_sl[si][31:16] | c1_mask_ev[si][31:16];
			end
			if (flush_ap[0])  entry_valid_c[15:0]   <= 16'd0;
			else              entry_valid_c[15:0]   <= entry_valid_c[15:0]   | ((c1_valid_ev_c_lo && !c1_flushed_ev_c_lo) ? c1_alloc_ctrl[15:0]  : 16'd0);
			if (flush_ap[1])  entry_valid_c[31:16]  <= 16'd0;
			else              entry_valid_c[31:16]  <= entry_valid_c[31:16]  | ((c1_valid_ev_c_hi && !c1_flushed_ev_c_hi) ? c1_alloc_ctrl[31:16] : 16'd0);
			if (flush_ap[2])  entry_valid_m0[15:0]  <= 16'd0;
			else              entry_valid_m0[15:0]  <= entry_valid_m0[15:0]  | ((c1_valid_ev_m_lo && !c1_flushed_ev_m_lo) ? c1_alloc_fwd[15:0]   : 16'd0);
			if (flush_ap[3])  entry_valid_m0[31:16] <= 16'd0;
			else              entry_valid_m0[31:16] <= entry_valid_m0[31:16] | ((c1_valid_ev_m_hi && !c1_flushed_ev_m_hi) ? c1_alloc_fwd[31:16]  : 16'd0);

			for (si = 0; si < 2; si = si + 1) begin : blk_ap_w
				if (flush_ap[4 + 2*si])
					alloc_ptr_w[si][15:0] <= 16'h0001;
				else if (c1_valid_ap[2*si] && !c1_flushed_ap[2*si] && !c1_hit_ap[2*si])
					alloc_ptr_w[si][15:0] <= {alloc_ptr_w[si][14:0], alloc_ptr_w[si][31]};
				if (flush_ap[4 + 2*si + 1])
					alloc_ptr_w[si][31:16] <= 16'h0000;
				else if (c1_valid_ap[2*si+1] && !c1_flushed_ap[2*si+1] && !c1_hit_ap[2*si+1])
					alloc_ptr_w[si][31:16] <= alloc_ptr_w[si][30:15];
			end
			for (si = 0; si < 4; si = si + 1) begin : blk_ap_l
				if (flush_ap[8 + 2*si])
					alloc_ptr_l[si][15:0] <= 16'h0001;
				else if (c1_valid_ap[4+2*si] && !c1_flushed_ap[4+2*si] && !c1_hit_ap[4+2*si])
					alloc_ptr_l[si][15:0] <= {alloc_ptr_l[si][14:0], alloc_ptr_l[si][31]};
				if (flush_ap[8 + 2*si + 1])
					alloc_ptr_l[si][31:16] <= 16'h0000;
				else if (c1_valid_ap[4+2*si+1] && !c1_flushed_ap[4+2*si+1] && !c1_hit_ap[4+2*si+1])
					alloc_ptr_l[si][31:16] <= alloc_ptr_l[si][30:15];
			end
			if (flush_ap[16])
				alloc_ptr_ctrl[15:0] <= 16'h0001;
			else if (c1_valid_ap[12] && !c1_flushed_ap[12] && !c1_hit_ap[12])
				alloc_ptr_ctrl[15:0] <= {alloc_ptr_ctrl[14:0], alloc_ptr_ctrl[31]};
			if (flush_ap[17])
				alloc_ptr_ctrl[31:16] <= 16'h0000;
			else if (c1_valid_ap[13] && !c1_flushed_ap[13] && !c1_hit_ap[13])
				alloc_ptr_ctrl[31:16] <= alloc_ptr_ctrl[30:15];
			if (flush_ap[18])
				alloc_ptr_fwd[15:0] <= 16'h0001;
			else if (c1_valid_ap[14] && !c1_flushed_ap[14] && !c1_hit_ap[14])
				alloc_ptr_fwd[15:0] <= {alloc_ptr_fwd[14:0], alloc_ptr_fwd[31]};
			if (flush_ap[19])
				alloc_ptr_fwd[31:16] <= 16'h0000;
			else if (c1_valid_ap[15] && !c1_flushed_ap[15] && !c1_hit_ap[15])
				alloc_ptr_fwd[31:16] <= alloc_ptr_fwd[30:15];

			c1_valid_ap      <= {16{commit_valid}}; c1_flushed_ap      <= {16{flush_fl[0]}};
			c1_valid_i_sl    <= {12{commit_valid}}; c1_flushed_i_sl    <= {12{flush_fl[1]}};
			c1_valid_wr_lo   <= {32{commit_valid}}; c1_valid_wr_hi     <= {32{commit_valid}};
			c1_flushed_wr_lo <= {{16{flush_fl[16]}}, {16{flush_fl[2]}}};
			c1_flushed_wr_hi <= {{16{flush_fl[17]}}, {16{flush_fl[3]}}};
			c1_valid_lu_lo   <= {32{commit_valid}}; c1_valid_lu_hi     <= {32{commit_valid}};
			c1_flushed_lu_lo <= {{16{flush_fl[18]}}, {16{flush_fl[4]}}};
			c1_flushed_lu_hi <= {{16{flush_fl[19]}}, {16{flush_fl[5]}}};
			c1_valid_ev_lo   <= {32{commit_valid}}; c1_valid_ev_hi     <= {32{commit_valid}};
			c1_flushed_ev_lo <= {{16{flush_fl[20]}}, {16{flush_fl[6]}}};
			c1_flushed_ev_hi <= {{16{flush_fl[21]}}, {16{flush_fl[7]}}};
			c1_valid_by_sl   <= {32{commit_valid}};
			c1_flushed_by_sl <= {flush_fl[8], flush_fl[8], flush_fl[8], flush_fl[8], flush_fl[8], flush_fl[8], flush_fl[8], flush_fl[8],
			                     flush_fl[9], flush_fl[9], flush_fl[9], flush_fl[9], flush_fl[9], flush_fl[9], flush_fl[9], flush_fl[9],
			                     flush_fl[10], flush_fl[10], flush_fl[10], flush_fl[10], flush_fl[10], flush_fl[10], flush_fl[10], flush_fl[10],
			                     flush_fl[11], flush_fl[11], flush_fl[11], flush_fl[11], flush_fl[11], flush_fl[11], flush_fl[11], flush_fl[11]};
			c1_valid_ctrl_lo <= commit_valid;       c1_valid_ctrl_hi   <= commit_valid;
			c1_flushed_ctrl_lo <= flush_fl[12];     c1_flushed_ctrl_hi <= flush_fl[12];
			c1_valid_by_ctrl <= commit_valid;       c1_flushed_by_ctrl <= flush_fl[12];
			c1_valid_c0      <= {12{commit_valid}}; c1_flushed_c0      <= {12{flush_fl[13]}};
			c1_valid_fwd     <= {4{commit_valid}};  c1_flushed_fwd     <= {4{flush_fl[14]}};
			c1_valid_ev_c_lo <= commit_valid;       c1_valid_ev_c_hi   <= commit_valid;
			c1_flushed_ev_c_lo <= flush_fl[14];     c1_flushed_ev_c_hi <= flush_fl[14];
			c1_valid_ev_m_lo <= commit_valid;       c1_valid_ev_m_hi   <= commit_valid;
			c1_flushed_ev_m_lo <= flush_fl[15];     c1_flushed_ev_m_hi <= flush_fl[15];
		end
	end

	generate
		for (gi = 0; gi < NENTRIES; gi = gi + 1) begin: g_entry_wr
			wire wr_ia_0 = ((gi < 16) ? (c1_valid_i_sl[0]  && !c1_flushed_i_sl[0])  : (c1_valid_i_sl[1]  && !c1_flushed_i_sl[1]))  && c1_alloc_i[gi];
			wire wr_ia_1 = ((gi < 16) ? (c1_valid_i_sl[2]  && !c1_flushed_i_sl[2])  : (c1_valid_i_sl[3]  && !c1_flushed_i_sl[3]))  && c1_alloc_i[gi];
			wire wr_ib_0 = ((gi < 16) ? (c1_valid_i_sl[4]  && !c1_flushed_i_sl[4])  : (c1_valid_i_sl[5]  && !c1_flushed_i_sl[5]))  && c1_alloc_i[gi];
			wire wr_ib_1 = ((gi < 16) ? (c1_valid_i_sl[6]  && !c1_flushed_i_sl[6])  : (c1_valid_i_sl[7]  && !c1_flushed_i_sl[7]))  && c1_alloc_i[gi];
			wire wr_ic_0 = ((gi < 16) ? (c1_valid_i_sl[8]  && !c1_flushed_i_sl[8])  : (c1_valid_i_sl[9]  && !c1_flushed_i_sl[9]))  && c1_alloc_i[gi];
			wire wr_ic_1 = ((gi < 16) ? (c1_valid_i_sl[10] && !c1_flushed_i_sl[10]) : (c1_valid_i_sl[11] && !c1_flushed_i_sl[11])) && c1_alloc_i[gi];
			always @(posedge clk) begin
				if (wr_ia_0) entry_idx_a[gi][15:0]  <= (gi < 16) ? c1_idx_a0[15:0]  : c1_idx_a1[15:0];
				if (wr_ia_1) entry_idx_a[gi][31:16] <= (gi < 16) ? c1_idx_a0[31:16] : c1_idx_a1[31:16];
				if (wr_ib_0) entry_idx_b[gi][15:0]  <= (gi < 16) ? c1_idx_b0[15:0]  : c1_idx_b1[15:0];
				if (wr_ib_1) entry_idx_b[gi][31:16] <= (gi < 16) ? c1_idx_b0[31:16] : c1_idx_b1[31:16];
				if (wr_ic_0) entry_idx_c[gi][15:0]  <= (gi < 16) ? c1_idx_c0[15:0]  : c1_idx_c1[15:0];
				if (wr_ic_1) entry_idx_c[gi][31:16] <= (gi < 16) ? c1_idx_c0[31:16] : c1_idx_c1[31:16];
			end
			for (gs = 0; gs < 32; gs = gs + 1) begin: g_v_wr
				wire wr_v_en = ((gi < 16) ? (c1_valid_wr_lo[gs] && !c1_flushed_wr_lo[gs]) : (c1_valid_wr_hi[gs] && !c1_flushed_wr_hi[gs])) && c1_alloc_w[gs >> 4][gi];
				always @(posedge clk) begin
					if (wr_v_en)
						entry_vdata[gi][16*gs +: 16] <= (gi < 16) ? c1_vdata_0[16*gs +: 16] : c1_vdata_1[16*gs +: 16];
				end
			end
		end
	endgenerate
endmodule

`default_nettype wire
