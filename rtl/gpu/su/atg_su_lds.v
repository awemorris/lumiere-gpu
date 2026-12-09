/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_lds: Shared memory (LDS): lds/sts/atom (the shared form, atom sub[4])
 * per lane, LDS_BYTES of block RAM per SU (4 KiB by default, 16 KiB KC705),
 * word addressed; returns as long beats.
 *
 * One lane group at a time (x_ready is 1 only in IDLE).  The word
 * address of lane l is ((rs1 + imm) >> 2) mod LDS_BYTES/4 (atom: rs1, no
 * immediate).  The lanes go through the RAM's one port one per cycle
 * (lane 0 first; for sts a later lane wins on the same word): lds reads
 * the EXEC lanes (the read data is registered, one more cycle at the
 * end), sts writes the side-effect lanes; atom takes two cycles per
 * side-effect lane, the read and then the write of the new value
 * (docs/ghci.md section 12.5: sub[3:0] the operation, rs2 the operand, rs3
 * cmpxchg's compare value), so each lane's read-modify-write is whole
 * before the next lane's read: lanes on the same word act in lane order,
 * and as the unit takes one group at a time, every atom is indivisible
 * with respect to every other LDS access.  Then one beat: lds l_wr 1 with
 * the EXEC lanes, atom l_wr = the uop's WRD with the side-effect lanes
 * (the old values), sts l_wr 0; l_last = x_last, class m.  A group without
 * lanes returns at once.
 *
 * States: IDLE →(group)→ ACCESS (NPHYS cycles, atom 2 NPHYS) → DRAIN →
 * BEAT →(l_ready)→ IDLE.  scrub (session protection, the unit idle) writes
 * 0 to every word through the RAM's write port, one per cycle, while
 * scrub_busy.
*/

`timescale 1ns / 1ps
`default_nettype none

module atg_su_lds #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
	parameter LDS_BYTES = 4096	/* Size in bytes */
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
	/* Session protection: clear the contents */
	input wire scrub,
	output wire scrub_busy,
	/* Port B: Mesh Read Port */
	input wire mesh_rd_en,
	input wire [$clog2(LDS_BYTES/4)-1:0] mesh_rd_addr,
	output wire [31:0] mesh_rd_data
);
`include "atg_su_uop.vh"

	localparam DW = NPHYS * 32;
	localparam NW = LDS_BYTES / 4;
	localparam AW = $clog2(NW);
	localparam LW = NPHYS > 1 ? $clog2(NPHYS) : 1;
	localparam [2:0] IDLE = 3'd0, ACCESS = 3'd1, DRAIN1 = 3'd2, DRAIN2 = 3'd3,
		DRAIN3 = 3'd4, BEAT = 3'd5;

`ifdef SYNTH_KINTEX7
	(* ram_style = "block" *)
	/* synthesis syn_ramstyle = "block" */
`elsif SYNTH_KINTEX_ULTRASCALE
	(* ram_style = "block" *)
	/* synthesis syn_ramstyle = "block" */
`else
	(* ram_style = "block" *)
`endif
	reg [31:0] ram [0:NW-1];
	integer init_i;
	initial begin
		for (init_i = 0; init_i < NW; init_i = init_i + 1)
			ram[init_i] = 32'd0;
	end
	wire rst_p = !rst_n;
	wire scrub_sc, scrub_sc2, scrub_sc3, scrub_we, scrub_ctl, scrub_li_raw, scrub_wd_raw;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scsc  (.I0(scrub), .O(scrub_sc));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scsc2 (.I0(scrub), .O(scrub_sc2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scsc3 (.I0(scrub), .O(scrub_sc3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scwe  (.I0(scrub), .O(scrub_we));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scctl (.I0(scrub), .O(scrub_ctl));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scli  (.I0(scrub), .O(scrub_li_raw));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scwd  (.I0(scrub), .O(scrub_wd_raw));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign scrub_sc = scrub;
	assign scrub_sc2 = scrub;
	assign scrub_sc3 = scrub;
	assign scrub_we = scrub;
	assign scrub_ctl = scrub;
	assign scrub_li_raw = scrub;
	assign scrub_wd_raw = scrub;
`else
	assign scrub_sc  = scrub;
	assign scrub_sc2 = scrub;
	assign scrub_sc3 = scrub;
	assign scrub_we  = scrub && en_post_lds6[12];
	assign scrub_ctl = scrub && en_post_lds6[13];
	assign scrub_li_raw = scrub;
	assign scrub_wd_raw = scrub;
`endif
	wire scrub_li = scrub_li_raw && en_post_lds6[14];
	wire scrub_wd = scrub_wd_raw && en_post_lds6[15];
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_lds7, en_post_lds8, en_post_lds9;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			en_post_lds7 <= 16'd0;
			en_post_lds8 <= 16'd0;
			en_post_lds9 <= 16'd0;
		end else begin
			en_post_lds7 <= 16'hFFFF;
			en_post_lds8 <= 16'hFFFF;
			en_post_lds9 <= 16'hFFFF;
		end
	end
	wire sc_on_a, sc_on_b;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scona (.I0(sc_on), .O(sc_on_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sconb (.I0(sc_on), .O(sc_on_b));
`else
	assign sc_on_a = sc_on;
	assign sc_on_b = sc_on;
`endif
	wire lds_take_raw_base = !scrub_ctl && !sc_on_a && (st == IDLE) && mine && !ram_we_r;
	wire lds_take_raw, lds_take_raw_a, lds_take_raw_b;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ltr0 (.I0(lds_take_raw_base), .O(lds_take_raw));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ltra (.I0(lds_take_raw_base), .O(lds_take_raw_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ltrb (.I0(lds_take_raw_base), .O(lds_take_raw_b));
`else
	assign lds_take_raw   = lds_take_raw_base;
	assign lds_take_raw_a = lds_take_raw_base;
	assign lds_take_raw_b = lds_take_raw_base;
`endif
	wire lds_take_g0, lds_take_g1, lds_take_li0, lds_take_li1;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ltkg0  (.I0(lds_take_raw), .O(lds_take_g0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ltkg1  (.I0(lds_take_raw), .O(lds_take_g1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ltkli0 (.I0(lds_take_raw), .O(lds_take_li0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ltkli1 (.I0(lds_take_raw), .O(lds_take_li1));
`else
	assign lds_take_g0  = lds_take_raw && en_post_lds0[10];
	assign lds_take_g1  = lds_take_raw && en_post_lds0[11];
	assign lds_take_li0 = lds_take_raw && en_post_lds8[0];
	assign lds_take_li1 = lds_take_raw && en_post_lds8[1];
`endif
	wire lds_idle_chk_0 = (st == IDLE) && mine && !ram_we_r && en_post_lds0[12];
	wire lds_idle_chk_1 = (st == IDLE) && mine && !ram_we_r && en_post_lds0[13];
	wire lds_idle_chk_2 = (st == IDLE) && mine && !ram_we_r && en_post_lds0[14];
	wire lds_idle_chk_3 = (st == IDLE) && mine && !ram_we_r && en_post_lds0[15];
	(* max_fanout = 12 *) reg [2:0] st;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NPHYS-1:0] st_idle_m, st_beat_m, ram_we_m;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NPHYS-1:0] lds_idle_a;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NPHYS*4-1:0] lds_idle_d, lds_idle_c, lds_idle_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_lds0, en_post_lds1, en_post_lds2, en_post_lds3, en_post_lds4, en_post_lds5, en_post_lds6;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			en_post_lds0 <= 16'd0;
			en_post_lds1 <= 16'd0;
			en_post_lds2 <= 16'd0;
			en_post_lds3 <= 16'd0;
			en_post_lds4 <= 16'd0;
			en_post_lds5 <= 16'd0;
			en_post_lds6 <= 16'd0;
		end else begin
			en_post_lds0 <= 16'hFFFF;
			en_post_lds1 <= 16'hFFFF;
			en_post_lds2 <= 16'hFFFF;
			en_post_lds3 <= 16'hFFFF;
			en_post_lds4 <= 16'hFFFF;
			en_post_lds5 <= 16'hFFFF;
			en_post_lds6 <= 16'hFFFF;
		end
	end
	wire [NPHYS*AW-1:0] radr;
	wire [DW-1:0] rdat, rcmp, res;
	(* max_fanout = 12 *) reg [NPHYS-1:0] lanes;
	(* shreg_extract = "no" *) reg [15:0] atom_b_lo, atom_b_hi, atom_c_lo, atom_c_hi;
	wire [31:0] atom_b = {atom_b_hi, atom_b_lo};
	wire [31:0] atom_c = {atom_c_hi, atom_c_lo};
	(* max_fanout = 12 *) reg rsts, ratom, rwrd;
	(* keep = "true", equivalent_register_removal = "no" *) reg ratom_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] ratom_v;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] st_acc_v;
	(* max_fanout = 12 *) reg [2:0] aph;
	(* max_fanout = 12 *) reg [3:0] rsub;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] rsub_w0, rsub_w1, rsub_w2, rsub_w3, rsub_a0, rsub_a1, rsub_a2, rsub_a3, rsub_s0, rsub_s1, rsub_s2, rsub_s3, rsub_s4, rsub_s5, rsub_s6, rsub_s7;
	reg [6:0] rrd;
	reg [WARP_W-1:0] rwarp;
	reg [GRP_W-1:0] rgrp;
	reg rlast;
	reg [SBE_W:0] rsbe;
	(* shreg_extract = "no", max_fanout = 12 *) reg [LW-1:0] li, pli_1, pli_2, pli_3;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [LW-1:0] li_radr, li_lane, li_lane1, li_lane2, li_lane3, li_lane4, li_atom;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [LW-1:0] li_rdat_s0, li_rdat_s1, li_rdat_s2, li_rdat_s3, li_rdat_s4, li_rdat_s5, li_rdat_s6, li_rdat_s7;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [LW-1:0] li_rdat_s8, li_rdat_s9, li_rdat_s10, li_rdat_s11, li_rdat_s12, li_rdat_s13, li_rdat_s14, li_rdat_s15;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [LW-1:0] li_rcmp_s0, li_rcmp_s1, li_rcmp_s2, li_rcmp_s3, li_rcmp_s4, li_rcmp_s5, li_rcmp_s6, li_rcmp_s7;
	(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg [LW-1:0] li_rcmp_s8, li_rcmp_s9, li_rcmp_s10, li_rcmp_s11, li_rcmp_s12, li_rcmp_s13, li_rcmp_s14, li_rcmp_s15;
	reg [NPHYS-1:0] li_radr_oh;
	(* dont_touch = "true" *) reg [NPHYS-1:0] li_radr_oh_hi;
	reg sc_done_r, sc_done_addr_r;
	reg [31:0] asum_r, w_other_r;
	(* shreg_extract = "no", max_fanout = 12 *) reg pval_1, pval_2, pval_3;
	reg [AW-1:0] ram_addr_r;
	(* max_fanout = 12 *) reg ram_we_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] ram_we_b;
	wire [31:0] ram_wd_r;
	reg [31:0] q;
	(* dont_touch = "true" *) reg [31:0] q_pipe;

	(* max_fanout = 12 *) wire mine = x_valid && x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_LDS;
	(* max_fanout = 12 *) wire is_sts = x_uop[ATG_UOP_OP +: 8] == ATG_LDS_STS;
	(* max_fanout = 12 *) wire is_atom = x_uop[ATG_UOP_OP +: 8] == ATG_LDS_ATOM;
	wire use_xmask_hi_a = (is_sts || is_atom) && en_post_lds5[8];
	wire [NPHYS-1:0] xl = use_xmask_hi_a ? x_mask[2*NPHYS-1:NPHYS] : x_mask[NPHYS-1:0];
	wire xl_zero = (is_sts || is_atom) ? (x_mask[2*NPHYS-1:NPHYS] == {NPHYS{1'b0}}) : (x_mask[NPHYS-1:0] == {NPHYS{1'b0}});
	(* max_fanout = 12 *) wire [31:0] imm = is_atom ? 32'd0 : x_uop[ATG_UOP_IMM +: 32];
	/* Lane li's word address (parallel 4-lane group tree using pre-decoded 1-hot li_radr_oh). */
	localparam integer NG_ADR = (NPHYS >= 32) ? 8 : (NPHYS >= 16) ? 4 : (NPHYS >= 8) ? 2 : 1;
	wire [NG_ADR*AW-1:0] a_grp;
	genvar gg_a, gl_a;
	generate
		for (gg_a = 0; gg_a < NG_ADR; gg_a = gg_a + 1) begin : g_adr_grp
			wire [3:0] gm;
			for (gl_a = 0; gl_a < 4; gl_a = gl_a + 1) begin : g_adr_ln
				localparam integer LI_A = gg_a * 4 + gl_a;
				assign gm[gl_a] = (LI_A < NPHYS) && ((NG_ADR > 1 && gg_a < (NG_ADR/2)) ? li_radr_oh[LI_A] : li_radr_oh_hi[LI_A]);
			end
			assign a_grp[gg_a*AW +: AW] =
				(gm[0] ? radr[((gg_a*4 + 0) < NPHYS ? (gg_a*4 + 0) : 0)*AW +: AW] : {AW{1'b0}}) |
				(gm[1] ? radr[((gg_a*4 + 1) < NPHYS ? (gg_a*4 + 1) : 0)*AW +: AW] : {AW{1'b0}}) |
				(gm[2] ? radr[((gg_a*4 + 2) < NPHYS ? (gg_a*4 + 2) : 0)*AW +: AW] : {AW{1'b0}}) |
				(gm[3] ? radr[((gg_a*4 + 3) < NPHYS ? (gg_a*4 + 3) : 0)*AW +: AW] : {AW{1'b0}});
		end
	endgenerate
	reg [AW-1:0] a_mux;
	integer ga;
	always @(*) begin
		a_mux = {AW{1'b0}};
		for (ga = 0; ga < NG_ADR; ga = ga + 1)
			a_mux = a_mux | a_grp[ga*AW +: AW];
	end
	(* max_fanout = 12 *) wire [AW-1:0] a = a_mux;
	(* max_fanout = 12 *) wire lane_on   = lanes[li_lane];
	wire lane_on_b = lanes[li_lane1];
	wire lane_on_d = lanes[li_lane2];
	wire lane_on_c = lanes[li_lane3];
	wire lane_on_e = lanes[li_lane4];
	/* An atom lane's read-modify-write uses q_pipe (dedicated fabric register after BRAM q). */
	wire [31:0] cur_rdat = {
		rdat[{li_rdat_s15, 5'd30} +: 2], rdat[{li_rdat_s14, 5'd28} +: 2],
		rdat[{li_rdat_s13, 5'd26} +: 2], rdat[{li_rdat_s12, 5'd24} +: 2],
		rdat[{li_rdat_s11, 5'd22} +: 2], rdat[{li_rdat_s10, 5'd20} +: 2],
		rdat[{li_rdat_s9,  5'd18} +: 2], rdat[{li_rdat_s8,  5'd16} +: 2],
		rdat[{li_rdat_s7,  5'd14} +: 2], rdat[{li_rdat_s6,  5'd12} +: 2],
		rdat[{li_rdat_s5,  5'd10} +: 2], rdat[{li_rdat_s4,  5'd8}  +: 2],
		rdat[{li_rdat_s3,  5'd6}  +: 2], rdat[{li_rdat_s2,  5'd4}  +: 2],
		rdat[{li_rdat_s1,  5'd2}  +: 2], rdat[{li_rdat_s0,  5'd0}  +: 2]
	};
	wire [31:0] cur_rcmp = {
		rcmp[{li_rcmp_s15, 5'd30} +: 2], rcmp[{li_rcmp_s14, 5'd28} +: 2],
		rcmp[{li_rcmp_s13, 5'd26} +: 2], rcmp[{li_rcmp_s12, 5'd24} +: 2],
		rcmp[{li_rcmp_s11, 5'd22} +: 2], rcmp[{li_rcmp_s10, 5'd20} +: 2],
		rcmp[{li_rcmp_s9,  5'd18} +: 2], rcmp[{li_rcmp_s8,  5'd16} +: 2],
		rcmp[{li_rcmp_s7,  5'd14} +: 2], rcmp[{li_rcmp_s6,  5'd12} +: 2],
		rcmp[{li_rcmp_s5,  5'd10} +: 2], rcmp[{li_rcmp_s4,  5'd8}  +: 2],
		rcmp[{li_rcmp_s3,  5'd6}  +: 2], rcmp[{li_rcmp_s2,  5'd4}  +: 2],
		rcmp[{li_rcmp_s1,  5'd2}  +: 2], rcmp[{li_rcmp_s0,  5'd0}  +: 2]
	};
	wire [15:0] asum_lo_s, asum_hi_s;
	wire        asum_lo_co, asum_hi_co_unused;
	(* dont_touch = "true" *) reg  [15:0] asum_lo_r;
	(* dont_touch = "true" *) reg         asum_cy_r;
	wire [7:0] atom_is_sub_n = {
		(rsub_s7 == 4'd5), (rsub_s6 == 4'd5), (rsub_s5 == 4'd5), (rsub_s4 == 4'd5),
		(rsub_s3 == 4'd5), (rsub_s2 == 4'd5), (rsub_s1 == 4'd5), (rsub_s0 == 4'd5)
	};
	wire [31:0] atom_b_as = {
		atom_is_sub_n[7] ? ~atom_b[31:28] : atom_b[31:28],
		atom_is_sub_n[6] ? ~atom_b[27:24] : atom_b[27:24],
		atom_is_sub_n[5] ? ~atom_b[23:20] : atom_b[23:20],
		atom_is_sub_n[4] ? ~atom_b[19:16] : atom_b[19:16],
		atom_is_sub_n[3] ? ~atom_b[15:12] : atom_b[15:12],
		atom_is_sub_n[2] ? ~atom_b[11:8]  : atom_b[11:8],
		atom_is_sub_n[1] ? ~atom_b[7:4]   : atom_b[7:4],
		atom_is_sub_n[0] ? ~atom_b[3:0]   : atom_b[3:0]
	};
	am_add #(.W(16)) u_asum_lo (.a(q_pipe[15:0]),  .b(atom_b_as[15:0]),  .ci(atom_is_sub_n[0]), .s(asum_lo_s), .co(asum_lo_co));
	am_add #(.W(16)) u_asum_hi (.a(q_pipe[31:16]), .b(atom_b_as[31:16]), .ci(asum_cy_r),   .s(asum_hi_s), .co(asum_hi_co_unused));
	wire [31:0] asum = {asum_hi_s, asum_lo_r};

	/* Atomic comparisons (fanout = 2 each into the two 16-bit write-data slices). */
`ifdef MUT_LDS_ATOM_NOCMP
	wire [31:0] atom_cmp_rhs = atom_b;
`else
	wire [31:0] atom_cmp_rhs = atom_c;
`endif
	/* Parallel 4-byte unsigned/signed compare registered at aph==3, reduced at aph==4 (<= 9 cmos3). */
	wire [3:0] cmp_eq_b, cmp_lt_b;
	genvar gcb;
	generate
		for (gcb = 0; gcb < 4; gcb = gcb + 1) begin : g_atom_cmp_b
			assign cmp_eq_b[gcb] = (q_pipe[gcb*8 +: 8] == atom_b[gcb*8 +: 8]);
			assign cmp_lt_b[gcb] = (q_pipe[gcb*8 +: 8] <  atom_b[gcb*8 +: 8]);
		end
	endgenerate
	reg [3:0] cmp_eq_b_r, cmp_lt_b_r;
	reg       cmp_eq_r, cmp_sign_xor_r, cmp_old31_r;
	reg       rsub_is_sgt_r, rsub_is_slt_r, rsub_is_ugt_r, rsub_is_ult_r, rsub_is_cas_r, rsub_is_const1_r;
	wire cmp_ab_eq = &cmp_eq_b_r;
	wire cmp_ult_t3 = cmp_lt_b_r[3];
	wire cmp_ult_t2 = cmp_eq_b_r[3] && cmp_lt_b_r[2];
	wire cmp_ult_t1 = cmp_eq_b_r[3] && cmp_eq_b_r[2] && cmp_lt_b_r[1];
	wire cmp_ult_t0 = cmp_eq_b_r[3] && cmp_eq_b_r[2] && cmp_eq_b_r[1] && cmp_lt_b_r[0];
	wire cmp_ult = cmp_ult_t3 || cmp_ult_t2 || cmp_ult_t1 || cmp_ult_t0;
	wire cmp_want_ult   = rsub_is_ult_r || (rsub_is_slt_r && !cmp_sign_xor_r);
	wire cmp_want_ugt   = rsub_is_ugt_r || (rsub_is_sgt_r && !cmp_sign_xor_r);
	wire cmp_want_c1    = rsub_is_const1_r || (rsub_is_cas_r && !cmp_eq_r) ||
		(cmp_sign_xor_r && ((rsub_is_sgt_r && !cmp_old31_r) || (rsub_is_slt_r && cmp_old31_r)));
	wire use_old_flat   = cmp_want_c1 || (cmp_want_ult && cmp_ult) || (cmp_want_ugt && !cmp_ult && !cmp_ab_eq);
	wire cmp_eq  = cmp_eq_r;
	wire cmp_eq_w = (q_pipe == atom_cmp_rhs);
	wire unused_cmp_diff = 1'b0;

`ifdef MUT_LDS_ATOM_RAW
	wire atom_active = 1'b0;
`else
	wire atom_active   = ratom_v[0] && lane_on;
	wire atom_active_b = ratom_v[1] && lane_on_b;
	wire atom_active_d = ratom_v[2] && lane_on_d;
	wire atom_active_c = ratom_v[3] && lane_on_c;
	wire atom_active_e = ratom_v[4] && lane_on_e;
	wire atom_active_f = atom_active_e && en_post_lds5[15];
`endif
	(* dont_touch = "true" *) reg x_ready_r;
	assign x_ready = x_ready_r;

	/* Session protection scrub counter. */
	wire sc_on, sc_on2, sc_on3;
	wire sc_on2_a, sc_on2_b, sc_on2_c, sc_on3_a, sc_on3_b;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scon2a (.I0(sc_on2), .O(sc_on2_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scon2b (.I0(sc_on2), .O(sc_on2_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scon2c (.I0(sc_on2), .O(sc_on2_c));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scon3a (.I0(sc_on3), .O(sc_on3_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scon3b (.I0(sc_on3), .O(sc_on3_b));
`else
	assign sc_on2_a = sc_on2; assign sc_on2_b = sc_on2; assign sc_on2_c = sc_on2;
	assign sc_on3_a = sc_on3; assign sc_on3_b = sc_on3;
`endif
	wire [AW-1:0] sc_a, sc_a2_unused, sc_a3_unused;

	atg_su_scrub #(.DEPTH(NW), .AW(AW)) sc (
		.clk(clk), .rst_n(rst_n), .start(scrub_sc), .on(sc_on), .a(sc_a)
	);
	atg_su_scrub #(.DEPTH(NW), .AW(AW)) sc2 (
		.clk(clk), .rst_n(rst_n), .start(scrub_sc2 && en_post_lds7[0]), .on(sc_on2), .a(sc_a2_unused)
	);
	atg_su_scrub #(.DEPTH(NW), .AW(AW)) sc3 (
		.clk(clk), .rst_n(rst_n), .start(scrub_sc3 && en_post_lds7[1]), .on(sc_on3), .a(sc_a3_unused)
	);

	wire [AW+1:0] imm_raw = is_atom ? {(AW+2){1'b0}} : x_uop[ATG_UOP_IMM +: AW+2];
	wire [AW+1:0] imm_hi  = imm_raw & {en_post_lds0[AW+1:0]};
	(* dont_touch = "true" *) wire lds_atom_base_lo = !scrub_ctl && !sc_on && (st == ACCESS) && ratom && (aph == 3'd3) && en_post_lds9[8];
	(* dont_touch = "true" *) wire lds_atom_base_hi = !scrub_ctl && !sc_on && (st == ACCESS) && ratom && (aph == 3'd3) && en_post_lds9[9];
	wire [NPHYS*AW-1:0] xadr;
	genvar l, glh;
	generate
		for (l = 0; l < NPHYS; l = l + 1) begin : g_adr
			wire [AW+1:0] imm_l;
`ifdef SYNTH_KINTEX7
			genvar gbimm;
			for (gbimm = 0; gbimm < AW+2; gbimm = gbimm + 1) begin : g_buf_imm
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_buf_imm (.I0(imm[gbimm]), .O(imm_l[gbimm]));
			end
`elsif SYNTH_KINTEX_ULTRASCALE
			genvar gbimm;
			for (gbimm = 0; gbimm < AW+2; gbimm = gbimm + 1) begin : g_buf_imm
				assign imm_l[gbimm] = imm[gbimm];
			end
`else
			assign imm_l = (l < (NPHYS / 2)) ? imm_raw : imm_hi;
`endif
			wire [AW+1:0] ba;
			wire co_unused;
			am_add #(.W(AW + 2)) u_ba (.a(x_a[l*32 +: AW + 2]), .b(imm_l), .ci(1'b0), .s(ba),
				.co(co_unused));
			assign xadr[l*AW +: AW] = ba[AW+1:2];
			wire unused_b = &{1'b0, ba[1:0]};

			wire lds_take_l = lds_idle_a[l];
			(* shreg_extract = "no" *) reg [AW-1:0] radr_l_r;
			always @(posedge clk)
				if (lds_take_l)
					radr_l_r <= xadr[l*AW +: AW];
			assign radr[l*AW +: AW] = radr_l_r;

			for (glh = 0; glh < 4; glh = glh + 1) begin : g_lds_byte
				wire lds_take_dat = lds_idle_d[l*4 + glh];
				wire lds_take_cmp = lds_idle_c[l*4 + glh];
				wire lds_take_res = lds_idle_r[l*4 + glh];
				wire lds_atom_we_b = (((l < (NPHYS / 2)) ? lds_atom_base_lo : lds_atom_base_hi) && en_post_lds2[4 + glh]) && lanes[l] && (li == l[LW-1:0]);
				wire lds_rd_we_b   = (pval_3 && ((l < (NPHYS / 2)) ? en_post_lds2[glh] : en_post_lds9[glh])) && (pli_3 == l[LW-1:0]);
				wire lds_q_we_b = lds_rd_we_b || lds_atom_we_b;
				(* shreg_extract = "no" *) reg [7:0] rdat_b_r, rcmp_b_r, res_b_r;
				always @(posedge clk) begin
					if (lds_take_dat)
						rdat_b_r <= x_b[l*32 + glh*8 +: 8];
					if (lds_take_cmp)
						rcmp_b_r <= x_c[l*32 + glh*8 +: 8];
					if (lds_take_res)
						res_b_r <= 8'd0;
					else if (lds_q_we_b)
						res_b_r <= q_pipe[glh*8 +: 8];
				end
				assign rdat[l*32 + glh*8 +: 8] = rdat_b_r;
				assign rcmp[l*32 + glh*8 +: 8] = rcmp_b_r;
				assign res[l*32 + glh*8 +: 8]  = res_b_r;
			end
		end

		for (glh = 0; glh < 4; glh = glh + 1) begin : g_wd_byte
			wire [3:0] rsub_wb = (glh == 0) ? rsub_w0 : (glh == 1) ? rsub_w1 : (glh == 2) ? rsub_w2 : rsub_w3;
			wire [3:0] rsub_ab = (glh == 0) ? rsub_a0 : (glh == 1) ? rsub_a1 : (glh == 2) ? rsub_a2 : rsub_a3;
			wire use_old_b = use_old_flat && en_post_lds3[glh];
			wire [7:0] old_b = q_pipe[glh*8 +: 8];
			wire [7:0] b_b   = atom_b[glh*8 +: 8];
			wire [7:0] w_other_b =
				(rsub_wb == 4'd0) ? (old_b & b_b) :
				(rsub_wb == 4'd1) ? (old_b | b_b) :
				(rsub_wb == 4'd2) ? (old_b ^ b_b) :
				(use_old_b ? old_b : b_b);
			wire is_addsub_b  = (rsub_ab == 4'd4) || (rsub_ab == 4'd5);
			wire wd_zero_b    = (scrub_wd || sc_on2) && en_post_lds3[4 + glh];
			wire wd_atom_b    = st_acc_v[0] && atom_active_b && (aph == 3'd5) && en_post_lds3[4 + glh];
			wire wd_sts_b     = st_acc_v[0] && !atom_active_b && !ratom_b && rsts && lane_on_b && en_post_lds3[8 + glh];
			wire wr_atom_en_0, wr_atom_en_1;
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wrae0 (.I0(st_acc_v[1] && atom_active_b && (aph == 3'd4)), .O(wr_atom_en_0));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wrae1 (.I0(st_acc_v[1] && atom_active_b && (aph == 3'd4)), .O(wr_atom_en_1));
`else
			assign wr_atom_en_0 = st_acc_v[1] && atom_active_b && (aph == 3'd4) && en_post_lds3[12 + glh];
			assign wr_atom_en_1 = st_acc_v[1] && atom_active_b && (aph == 3'd4) && en_post_lds2[8 + glh];
`endif
			wire [7:0] w_atom_b = is_addsub_b ? asum_r[glh*8 +: 8] : w_other_r[glh*8 +: 8];
			(* shreg_extract = "no", dont_touch = "true" *) reg [7:0] ram_wd_b_r;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p)
					ram_wd_b_r <= 8'd0;
				else if (wd_zero_b)
					ram_wd_b_r <= 8'd0;
				else if (wd_atom_b)
					ram_wd_b_r <= w_atom_b;
				else if (wd_sts_b)
					ram_wd_b_r <= cur_rdat[glh*8 +: 8];
			end
			assign ram_wd_r[glh*8 +: 8] = ram_wd_b_r;
			always @(posedge clk) begin
				if (wr_atom_en_0)
					asum_r[glh*8 +: 8]    <= asum[glh*8 +: 8];
				if (wr_atom_en_1)
					w_other_r[glh*8 +: 8] <= w_other_b;
			end
		end
	endgenerate

	/* The next lane. */
	wire [LW-1:0] li_next, li_next_b;
	wire li_co_unused;
	am_add #(.W(LW)) u_li (.a(li), .b({LW{1'b0}}), .ci(1'b1), .s(li_next), .co(li_co_unused));
`ifdef SYNTH_KINTEX7
	genvar gli;
	generate
		for (gli = 0; gli < LW; gli = gli + 1) begin : g_libuf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lib (.I0(li_next[gli]), .O(li_next_b[gli]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar gli;
	generate
		for (gli = 0; gli < LW; gli = gli + 1) begin : g_libuf
			assign li_next_b[gli] = li_next[gli];
		end
	endgenerate
`else
	assign li_next_b = li_next;
`endif
	wire [LW-1:0] li_next_s [0:7];
	genvar glns;
	generate
		for (glns = 0; glns < 4; glns = glns + 1) begin : g_li_nxt_s
			assign li_next_s[glns] = li_next & {LW{en_post_lds5[glns]}};
		end
		for (glns = 4; glns < 8; glns = glns + 1) begin : g_li_nxt_sb
			assign li_next_s[glns] = li_next_b & {LW{en_post_lds5[glns]}};
		end
	endgenerate
	wire lds_acc_step_dat0 = !scrub_li && !sc_on2_a && st_acc_v[0] && (!atom_active_d || (aph == 3'd6));
	wire lds_acc_step_dat0_l;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lasd0l (.I0(lds_acc_step_dat0), .O(lds_acc_step_dat0_l));
`else
	assign lds_acc_step_dat0_l = lds_acc_step_dat0;
`endif
	wire lds_acc_step_dat1 = !scrub_li && !sc_on2_a && st_acc_v[1] && (!atom_active_d || (aph == 3'd6));
	wire lds_acc_step_cmp0 = !scrub_li && !sc_on2_a && st_acc_v[2] && (!atom_active_c || (aph == 3'd6));
	wire lds_acc_step_cmp1 = !scrub_li && !sc_on2_a && st_acc_v[3] && (!atom_active_c || (aph == 3'd6));
	wire lds_acc_step_raw0 = !scrub_li && !sc_on3_a && st_acc_v[0] && (!atom_active_e || (aph == 3'd6)) && en_post_lds8[2];
	wire lds_acc_step_raw1 = !scrub_li && !sc_on3_a && st_acc_v[0] && (!atom_active_e || (aph == 3'd6)) && en_post_lds8[3];
	wire lds_li_ok_oh      = !scrub_li && !sc_on2_b && en_post_lds8[5];
	wire lds_li_ok_g0      = !scrub_li && !sc_on2_b && en_post_lds8[6];
	wire lds_li_ok_g1      = !scrub_li && !sc_on2_b && en_post_lds8[7];
	wire lds_li_ok_tk      = !scrub_li && !sc_on2_c && en_post_lds8[8];
	wire lds_li_ok_bt      = !scrub_li && !sc_on2_c && en_post_lds8[9];
	wire lds_wd_ok_tk      = !scrub_wd && !sc_on3_b && en_post_lds8[10];
	wire lds_wd_ok_bt      = !scrub_wd && !sc_on3_b && en_post_lds8[11];
	wire lds_bt_a_en       = (st == BEAT) && l_ready && en_post_lds8[12];
	wire lds_bt_b_en       = (st == BEAT) && l_ready && en_post_lds8[13];
	wire lds_li_clr_oh0   = lds_li_ok_oh && lds_idle_chk_0 && en_post_lds5[10];
	wire lds_li_clr_oh1   = lds_li_ok_oh && lds_idle_chk_1 && en_post_lds5[11];
	wire lds_li_inc_oh0   = lds_acc_step_raw1 && en_post_lds5[12];
	wire lds_li_inc_oh1   = lds_acc_step_raw1 && en_post_lds5[13];

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			li_radr_oh    <= {{(NPHYS-1){1'b0}}, 1'b1};
			li_radr_oh_hi <= {{(NPHYS-1){1'b0}}, 1'b1};
		end else begin
			if (lds_li_clr_oh0)
				li_radr_oh <= {{(NPHYS-1){1'b0}}, 1'b1};
			else if (lds_li_inc_oh0)
				li_radr_oh <= {li_radr_oh[NPHYS-2:0], 1'b0};
			if (lds_li_clr_oh1)
				li_radr_oh_hi <= {{(NPHYS-1){1'b0}}, 1'b1};
			else if (lds_li_inc_oh1)
				li_radr_oh_hi <= {li_radr_oh_hi[NPHYS-2:0], 1'b0};
		end
	end

	wire [7:0] lds_li_clr_g, lds_li_inc_g;
	genvar glig;
	generate
		for (glig = 0; glig < 8; glig = glig + 1) begin : g_li_en
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_liclr (.I0(((glig < 4) ? lds_li_ok_g0 : lds_li_ok_g1) && lds_idle_chk_2), .O(lds_li_clr_g[glig]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_liinc (.I0((glig < 2) ? lds_acc_step_dat0 : (glig < 4) ? lds_acc_step_dat1 : (glig < 6) ? lds_acc_step_cmp0 : lds_acc_step_cmp1), .O(lds_li_inc_g[glig]));
`else
			assign lds_li_clr_g[glig] = ((glig < 4) ? lds_li_ok_g0 : lds_li_ok_g1) && lds_idle_chk_2 && en_post_lds4[glig];
			assign lds_li_inc_g[glig] = ((glig < 2) ? lds_acc_step_dat0 : (glig < 4) ? lds_acc_step_dat1 : (glig < 6) ? lds_acc_step_cmp0 : lds_acc_step_cmp1) && en_post_lds4[8 + glig];
`endif
		end
	endgenerate
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			li_rdat_s0  <= {LW{1'b0}}; li_rdat_s1  <= {LW{1'b0}}; li_rdat_s2  <= {LW{1'b0}}; li_rdat_s3  <= {LW{1'b0}};
			li_rdat_s4  <= {LW{1'b0}}; li_rdat_s5  <= {LW{1'b0}}; li_rdat_s6  <= {LW{1'b0}}; li_rdat_s7  <= {LW{1'b0}};
			li_rdat_s8  <= {LW{1'b0}}; li_rdat_s9  <= {LW{1'b0}}; li_rdat_s10 <= {LW{1'b0}}; li_rdat_s11 <= {LW{1'b0}};
			li_rdat_s12 <= {LW{1'b0}}; li_rdat_s13 <= {LW{1'b0}}; li_rdat_s14 <= {LW{1'b0}}; li_rdat_s15 <= {LW{1'b0}};
			li_rcmp_s0  <= {LW{1'b0}}; li_rcmp_s1  <= {LW{1'b0}}; li_rcmp_s2  <= {LW{1'b0}}; li_rcmp_s3  <= {LW{1'b0}};
			li_rcmp_s4  <= {LW{1'b0}}; li_rcmp_s5  <= {LW{1'b0}}; li_rcmp_s6  <= {LW{1'b0}}; li_rcmp_s7  <= {LW{1'b0}};
			li_rcmp_s8  <= {LW{1'b0}}; li_rcmp_s9  <= {LW{1'b0}}; li_rcmp_s10 <= {LW{1'b0}}; li_rcmp_s11 <= {LW{1'b0}};
			li_rcmp_s12 <= {LW{1'b0}}; li_rcmp_s13 <= {LW{1'b0}}; li_rcmp_s14 <= {LW{1'b0}}; li_rcmp_s15 <= {LW{1'b0}};
		end else begin
			if (lds_li_clr_g[0]) begin li_rdat_s0 <= {LW{1'b0}}; li_rdat_s1 <= {LW{1'b0}}; li_rdat_s2 <= {LW{1'b0}}; li_rdat_s3 <= {LW{1'b0}}; end
			else if (lds_li_inc_g[0]) begin li_rdat_s0 <= li_next_s[0]; li_rdat_s1 <= li_next_s[0]; li_rdat_s2 <= li_next_s[0]; li_rdat_s3 <= li_next_s[0]; end
			if (lds_li_clr_g[1]) begin li_rdat_s4 <= {LW{1'b0}}; li_rdat_s5 <= {LW{1'b0}}; li_rdat_s6 <= {LW{1'b0}}; li_rdat_s7 <= {LW{1'b0}}; end
			else if (lds_li_inc_g[1]) begin li_rdat_s4 <= li_next_s[1]; li_rdat_s5 <= li_next_s[1]; li_rdat_s6 <= li_next_s[1]; li_rdat_s7 <= li_next_s[1]; end
			if (lds_li_clr_g[2]) begin li_rdat_s8 <= {LW{1'b0}}; li_rdat_s9 <= {LW{1'b0}}; li_rdat_s10 <= {LW{1'b0}}; li_rdat_s11 <= {LW{1'b0}}; end
			else if (lds_li_inc_g[2]) begin li_rdat_s8 <= li_next_s[2]; li_rdat_s9 <= li_next_s[2]; li_rdat_s10 <= li_next_s[2]; li_rdat_s11 <= li_next_s[2]; end
			if (lds_li_clr_g[3]) begin li_rdat_s12 <= {LW{1'b0}}; li_rdat_s13 <= {LW{1'b0}}; li_rdat_s14 <= {LW{1'b0}}; li_rdat_s15 <= {LW{1'b0}}; end
			else if (lds_li_inc_g[3]) begin li_rdat_s12 <= li_next_s[3]; li_rdat_s13 <= li_next_s[3]; li_rdat_s14 <= li_next_s[3]; li_rdat_s15 <= li_next_s[3]; end
			if (lds_li_clr_g[4]) begin li_rcmp_s0 <= {LW{1'b0}}; li_rcmp_s1 <= {LW{1'b0}}; li_rcmp_s2 <= {LW{1'b0}}; li_rcmp_s3 <= {LW{1'b0}}; end
			else if (lds_li_inc_g[4]) begin li_rcmp_s0 <= li_next_s[4]; li_rcmp_s1 <= li_next_s[4]; li_rcmp_s2 <= li_next_s[4]; li_rcmp_s3 <= li_next_s[4]; end
			if (lds_li_clr_g[5]) begin li_rcmp_s4 <= {LW{1'b0}}; li_rcmp_s5 <= {LW{1'b0}}; li_rcmp_s6 <= {LW{1'b0}}; li_rcmp_s7 <= {LW{1'b0}}; end
			else if (lds_li_inc_g[5]) begin li_rcmp_s4 <= li_next_s[5]; li_rcmp_s5 <= li_next_s[5]; li_rcmp_s6 <= li_next_s[5]; li_rcmp_s7 <= li_next_s[5]; end
			if (lds_li_clr_g[6]) begin li_rcmp_s8 <= {LW{1'b0}}; li_rcmp_s9 <= {LW{1'b0}}; li_rcmp_s10 <= {LW{1'b0}}; li_rcmp_s11 <= {LW{1'b0}}; end
			else if (lds_li_inc_g[6]) begin li_rcmp_s8 <= li_next_s[6]; li_rcmp_s9 <= li_next_s[6]; li_rcmp_s10 <= li_next_s[6]; li_rcmp_s11 <= li_next_s[6]; end
			if (lds_li_clr_g[7]) begin li_rcmp_s12 <= {LW{1'b0}}; li_rcmp_s13 <= {LW{1'b0}}; li_rcmp_s14 <= {LW{1'b0}}; li_rcmp_s15 <= {LW{1'b0}}; end
			else if (lds_li_inc_g[7]) begin li_rcmp_s12 <= li_next_s[7]; li_rcmp_s13 <= li_next_s[7]; li_rcmp_s14 <= li_next_s[7]; li_rcmp_s15 <= li_next_s[7]; end
		end
	end

	wire [AW-1:0] sc_a_next;
	wire sc_a_co_unused;
	am_add #(.W(AW)) u_sc_a_next (.a(sc_a), .b({AW{1'b0}}), .ci(1'b1), .s(sc_a_next), .co(sc_a_co_unused));

`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_scb_out (.I0(sc_on), .O(scrub_busy));
`else
	assign scrub_busy = sc_on;
`endif

	wire lds_idle_ce_a0, lds_idle_ce_a0b, lds_idle_ce_a1_0, lds_idle_ce_a1_1, lds_idle_ce_a1_2, lds_idle_ce_a1_3, lds_idle_ce_b0, lds_idle_ce_b1;
	wire atom_bc_ce_raw = !scrub_ctl && !sc_on_a && st_acc_v[2] && atom_active_b && (aph == 3'd0);
	wire atom_bc_ce_0, atom_bc_ce_1, atom_bc_ce_2, atom_bc_ce_3, atom_bc_ce_4, atom_bc_ce_5, atom_bc_ce_6, atom_bc_ce_7;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_abc0 (.I0(atom_bc_ce_raw), .O(atom_bc_ce_0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_abc1 (.I0(atom_bc_ce_raw), .O(atom_bc_ce_1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_abc2 (.I0(atom_bc_ce_raw), .O(atom_bc_ce_2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_abc3 (.I0(atom_bc_ce_raw), .O(atom_bc_ce_3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_abc4 (.I0(atom_bc_ce_raw), .O(atom_bc_ce_4));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_abc5 (.I0(atom_bc_ce_raw), .O(atom_bc_ce_5));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_abc6 (.I0(atom_bc_ce_raw), .O(atom_bc_ce_6));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_abc7 (.I0(atom_bc_ce_raw), .O(atom_bc_ce_7));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_licea0  (.I0(lds_take_raw_a), .O(lds_idle_ce_a0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_licea0b (.I0(lds_take_raw_a), .O(lds_idle_ce_a0b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_licea10 (.I0(lds_take_raw_a), .O(lds_idle_ce_a1_0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_licea11 (.I0(lds_take_raw_a), .O(lds_idle_ce_a1_1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_licea13 (.I0(lds_take_raw_b), .O(lds_idle_ce_a1_3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_licea12 (.I0(lds_take_raw_b), .O(lds_idle_ce_a1_2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_liceb0  (.I0(lds_take_raw_b), .O(lds_idle_ce_b0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_liceb1  (.I0(lds_take_raw_b), .O(lds_idle_ce_b1));
`else
	assign atom_bc_ce_0 = atom_bc_ce_raw && en_post_lds1[0];
	assign atom_bc_ce_1 = atom_bc_ce_raw && en_post_lds1[1];
	assign atom_bc_ce_2 = atom_bc_ce_raw && en_post_lds1[2];
	assign atom_bc_ce_3 = atom_bc_ce_raw && en_post_lds1[3];
	assign atom_bc_ce_4 = atom_bc_ce_raw && en_post_lds1[4];
	assign atom_bc_ce_5 = atom_bc_ce_raw && en_post_lds1[5];
	assign atom_bc_ce_6 = atom_bc_ce_raw && en_post_lds1[6];
	assign atom_bc_ce_7 = atom_bc_ce_raw && en_post_lds1[7];
	assign lds_idle_ce_a0   = lds_take_raw && en_post_lds1[8];
	assign lds_idle_ce_a0b  = lds_take_raw && en_post_lds5[14];
	assign lds_idle_ce_a1_0 = lds_take_raw && en_post_lds1[9];
	assign lds_idle_ce_a1_1 = lds_take_raw && en_post_lds1[12];
	assign lds_idle_ce_a1_3 = lds_take_raw && en_post_lds9[11];
	assign lds_idle_ce_a1_2 = lds_take_raw && en_post_lds1[13];
	assign lds_idle_ce_b0   = lds_take_raw && en_post_lds1[10];
	assign lds_idle_ce_b1   = lds_take_raw && en_post_lds1[11];
`endif
	wire rsub_s_raw = st_acc_v[0] && (aph == 3'd0);
	wire rsub_s_en0 = rsub_s_raw && en_post_lds6[3];
	wire rsub_s_en1 = rsub_s_raw && en_post_lds7[0];
	wire rsub_s_en2 = rsub_s_raw && en_post_lds7[1];
	wire rsub_s_en3 = rsub_s_raw && en_post_lds5[9];
	wire ram_addr_lds_en = st_acc_v[2] && ((atom_active_f && ((aph == 3'd0) || (aph == 3'd5))) || (!atom_active_f && !ratom));
	wire ram_addr_lds_lo = !scrub_we && !sc_on_b && ram_addr_lds_en && en_post_lds6[12];
	wire ram_addr_lds_hi = !scrub_we && !sc_on_b && ram_addr_lds_en && en_post_lds6[13];
	wire ram_addr_sc_lo  = sc_on_b && !sc_done_addr_r && en_post_lds6[14];
	wire ram_addr_sc_hi  = sc_on_b && !sc_done_addr_r && en_post_lds6[15];
	wire lds_we_lds = st_acc_v[1] && ((atom_active_f && (aph == 3'd5)) || (!atom_active_f && !ratom && rsts && lane_on));
	wire lds_we_all = scrub_wd || (!scrub_wd && sc_on3 && !sc_done_r && en_post_lds8[14]) || (!scrub_wd && !sc_on3 && lds_we_lds && en_post_lds8[15]);
	wire lds_we_b = lds_we_all && en_post_lds0[8];
	wire lds_we_m = lds_we_all && en_post_lds0[9];
	wire [NPHYS-1:0] lds_take_ln_a, lds_take_ln_b, lds_take_ln_c, lds_beat_ln_a, lds_beat_ln_b, lds_beat_ln_c;
	genvar glt;
	generate
		for (glt = 0; glt < NPHYS; glt = glt + 1) begin : g_lds_tk_ln
			wire tk_raw_a = lds_li_ok_tk && st_idle_m[glt] && mine && !ram_we_m[glt];
			wire tk_raw_b = lds_wd_ok_tk && st_idle_m[glt] && mine && !ram_we_m[glt];
			wire bt_raw_a = lds_li_ok_bt && st_beat_m[glt] && lds_bt_a_en;
			wire bt_raw_b = lds_wd_ok_bt && st_beat_m[glt] && lds_bt_b_en;
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ltka (.I0(tk_raw_a && en_post_lds6[4 + (glt % 4)]),  .O(lds_take_ln_a[glt]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ltkb (.I0(tk_raw_b && en_post_lds6[8 + (glt % 4)]),  .O(lds_take_ln_b[glt]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ltkc (.I0(tk_raw_b && en_post_lds7[4 + (glt % 4)]),  .O(lds_take_ln_c[glt]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lbta (.I0(bt_raw_a && en_post_lds7[8 + (glt % 4)]),  .O(lds_beat_ln_a[glt]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lbtb (.I0(bt_raw_b && en_post_lds7[12 + (glt % 4)]), .O(lds_beat_ln_b[glt]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lbtc (.I0(bt_raw_b && en_post_lds7[4 + (glt % 4)]),  .O(lds_beat_ln_c[glt]));
`else
			assign lds_take_ln_a[glt] = tk_raw_a && en_post_lds6[4 + (glt % 4)];
			assign lds_take_ln_b[glt] = tk_raw_b && en_post_lds6[8 + (glt % 4)];
			assign lds_take_ln_c[glt] = tk_raw_b && en_post_lds7[4 + (glt % 4)];
			assign lds_beat_ln_a[glt] = bt_raw_a && en_post_lds7[8 + (glt % 4)];
			assign lds_beat_ln_b[glt] = bt_raw_b && en_post_lds7[12 + (glt % 4)];
			assign lds_beat_ln_c[glt] = bt_raw_b && en_post_lds7[4 + (glt % 4)];
`endif
		end
	endgenerate

	wire atom_aph3_raw = !scrub_ctl && !sc_on_a && st_acc_v[3] && atom_active_b && (aph == 3'd3);
	wire atom_aph3_a0  = atom_aph3_raw && en_post_lds6[0];
	wire atom_aph3_a1  = atom_aph3_raw && en_post_lds6[1];
	wire atom_aph3_c   = atom_aph3_raw && en_post_lds6[2];
	always @(posedge clk) begin
		if (atom_aph3_a0)
			asum_lo_r[7:0] <= asum_lo_s[7:0];
		if (atom_aph3_a1) begin
			asum_lo_r[15:8] <= asum_lo_s[15:8];
			asum_cy_r       <= asum_lo_co;
		end
		if (atom_aph3_c) begin
			cmp_eq_b_r     <= cmp_eq_b;
			cmp_lt_b_r     <= cmp_lt_b;
			cmp_eq_r       <= cmp_eq_w;
			cmp_sign_xor_r <= (q_pipe[31] != atom_b[31]);
			cmp_old31_r    <= q_pipe[31];
		end
	end

	integer kln;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st <= IDLE;
			x_ready_r <= 1'b1;
			st_idle_m <= {NPHYS{1'b1}};
			st_beat_m <= {NPHYS{1'b0}};
			st_acc_v  <= 4'd0;
			ram_we_m  <= {NPHYS{1'b0}};
			lds_idle_a <= {NPHYS{1'b1}};
			lds_idle_d <= {(NPHYS*4){1'b1}};
			lds_idle_c <= {(NPHYS*4){1'b1}};
			lds_idle_r <= {(NPHYS*4){1'b1}};
			li <= {LW{1'b0}};
			li_radr <= {LW{1'b0}};
			li_lane <= {LW{1'b0}};
			li_lane1 <= {LW{1'b0}};
			li_lane2 <= {LW{1'b0}};
			li_lane3 <= {LW{1'b0}};
			li_lane4 <= {LW{1'b0}};
			li_atom <= {LW{1'b0}};
			sc_done_r <= 1'b0;
			sc_done_addr_r <= 1'b0;
			pli_1 <= {LW{1'b0}};
			pli_2 <= {LW{1'b0}};
			pli_3 <= {LW{1'b0}};
			pval_1 <= 1'b0;
			pval_2 <= 1'b0;
			pval_3 <= 1'b0;
			aph <= 3'd0;
			ram_addr_r <= {AW{1'b0}};
			ram_we_r <= 1'b0;
			ram_we_b <= 4'd0;
			lanes <= {NPHYS{1'b0}};
			rsts <= 1'b0;
			ratom <= 1'b0;
			ratom_b <= 1'b0;
			ratom_v <= 5'd0;
			rwrd <= 1'b0;
			rsub <= 4'd0;
			rsub_w0 <= 4'd0; rsub_w1 <= 4'd0; rsub_w2 <= 4'd0; rsub_w3 <= 4'd0;
			rsub_a0 <= 4'd0; rsub_a1 <= 4'd0; rsub_a2 <= 4'd0; rsub_a3 <= 4'd0;
			rsub_s0 <= 4'd0; rsub_s1 <= 4'd0; rsub_s2 <= 4'd0; rsub_s3 <= 4'd0;
			rsub_s4 <= 4'd0; rsub_s5 <= 4'd0; rsub_s6 <= 4'd0; rsub_s7 <= 4'd0;
			rrd <= 7'd0;
			rwarp <= {WARP_W{1'b0}};
			rgrp <= {GRP_W{1'b0}};
			rlast <= 1'b0;
			rsbe <= {(SBE_W+1){1'b0}};
		end else begin
			for (kln = 0; kln < NPHYS; kln = kln + 1) begin
				if (lds_take_ln_a[kln]) begin
					lds_idle_a[kln] <= 1'b0;
					lds_idle_d[kln*4 +: 4] <= 4'd0;
				end else if (lds_beat_ln_a[kln]) begin
					lds_idle_a[kln] <= 1'b1;
					lds_idle_d[kln*4 +: 4] <= 4'hF;
				end
				if (lds_take_ln_b[kln])
					lds_idle_c[kln*4 +: 4] <= 4'd0;
				else if (lds_beat_ln_b[kln])
					lds_idle_c[kln*4 +: 4] <= 4'hF;
				if (lds_take_ln_c[kln])
					lds_idle_r[kln*4 +: 4] <= 4'd0;
				else if (lds_beat_ln_c[kln])
					lds_idle_r[kln*4 +: 4] <= 4'hF;
			end
			if (lds_idle_ce_a0) begin
				lanes <= xl;
				rsts <= is_sts;
				rwrd <= x_uop[ATG_UOP_WRD];
			end
			if (lds_idle_ce_a0b) begin
				ratom <= is_atom;
				ratom_b <= is_atom;
				ratom_v <= {5{is_atom}};
			end
			if (lds_idle_ce_a1_0) begin
				rsub <= x_uop[ATG_UOP_SUB +: 4];
				rsub_is_sgt_r    <= (x_uop[ATG_UOP_SUB +: 4] == 4'd6);
				rsub_is_slt_r    <= (x_uop[ATG_UOP_SUB +: 4] == 4'd7);
				rsub_is_ugt_r    <= (x_uop[ATG_UOP_SUB +: 4] == 4'd8);
				rsub_is_ult_r    <= (x_uop[ATG_UOP_SUB +: 4] == 4'd9);
				rsub_is_cas_r    <= (x_uop[ATG_UOP_SUB +: 4] == 4'd10);
				rsub_is_const1_r <= x_uop[ATG_UOP_SUB + 3] &&
					(x_uop[ATG_UOP_SUB + 2] || (x_uop[ATG_UOP_SUB + 1] && x_uop[ATG_UOP_SUB + 0]));
			end
			if (lds_idle_ce_a1_1) begin
				rsub_w0 <= x_uop[ATG_UOP_SUB +: 4];
				rsub_w1 <= x_uop[ATG_UOP_SUB +: 4];
			end
			if (lds_idle_ce_a1_3) begin
				rsub_w2 <= x_uop[ATG_UOP_SUB +: 4];
				rsub_w3 <= x_uop[ATG_UOP_SUB +: 4];
			end
			if (lds_idle_ce_a1_2) begin
				rsub_a0 <= x_uop[ATG_UOP_SUB +: 4];
				rsub_a1 <= x_uop[ATG_UOP_SUB +: 4];
				rsub_a2 <= x_uop[ATG_UOP_SUB +: 4];
				rsub_a3 <= x_uop[ATG_UOP_SUB +: 4];
			end
			if (rsub_s_en0) begin
				rsub_s0 <= rsub;
				rsub_s1 <= rsub;
			end
			if (rsub_s_en1) begin
				rsub_s2 <= rsub;
				rsub_s3 <= rsub;
			end
			if (rsub_s_en2) begin
				rsub_s4 <= rsub;
				rsub_s5 <= rsub;
			end
			if (rsub_s_en3) begin
				rsub_s6 <= rsub;
				rsub_s7 <= rsub;
			end
			if (lds_idle_ce_b0)
				rrd <= x_uop[ATG_UOP_RD +: 7];
			if (lds_idle_ce_b1) begin
				rwarp <= x_warp;
				rgrp <= x_grp;
				rlast <= x_last;
				rsbe <= x_sbe;
			end

			pval_1 <= 1'b0;
			pval_2 <= pval_1;
			pval_3 <= pval_2;
			pli_2 <= pli_1;
			pli_3 <= pli_2;
			ram_we_r <= 1'b0;
			ram_we_m <= {NPHYS{1'b0}};
			ram_we_b <= 4'd0;
			sc_done_r      <= !scrub_we && sc_on && ({{(32-AW){1'b0}}, sc_a_next} == NW - 1);
			sc_done_addr_r <= !scrub_we && sc_on && ({{(32-AW){1'b0}}, sc_a_next} == NW - 1);

			if (lds_take_li0) begin
				li <= {LW{1'b0}};
				li_radr <= {LW{1'b0}};
				li_lane <= {LW{1'b0}};
				li_lane1 <= {LW{1'b0}};
			end else if (lds_acc_step_raw0) begin
				li <= li_next;
				li_radr <= li_next;
				li_lane <= li_next;
				li_lane1 <= li_next;
			end
			if (lds_take_li1) begin
				li_lane2 <= {LW{1'b0}};
				li_lane3 <= {LW{1'b0}};
				li_lane4 <= {LW{1'b0}};
				li_atom  <= {LW{1'b0}};
			end else if (lds_acc_step_dat0_l) begin
				li_lane2 <= li_next_b;
				li_lane3 <= li_next_b;
				li_lane4 <= li_next_b;
				li_atom  <= li_next_b;
			end
			if (lds_we_b) begin
				ram_we_r <= 1'b1;
				ram_we_b <= 4'hF;
			end
			if (lds_we_m)
				ram_we_m <= {NPHYS{1'b1}};
			if (scrub_we)
				ram_addr_r[4:0] <= 5'd0;
			else if (ram_addr_sc_lo)
				ram_addr_r[4:0] <= sc_a_next[4:0];
			else if (ram_addr_lds_lo)
				ram_addr_r[4:0] <= a[4:0];
			if (scrub_we)
				ram_addr_r[AW-1:5] <= {(AW-5){1'b0}};
			else if (ram_addr_sc_hi)
				ram_addr_r[AW-1:5] <= sc_a_next[AW-1:5];
			else if (ram_addr_lds_hi)
				ram_addr_r[AW-1:5] <= a[AW-1:5];
			if (lds_li_ok_oh && lds_idle_chk_3 && en_post_lds7[3]) begin
				st_idle_m <= {NPHYS{1'b0}};
			end else if (!scrub_li && !sc_on2 && en_post_lds7[3] && (st == BEAT) && l_ready) begin
				st_idle_m <= {NPHYS{1'b1}};
			end
			if (lds_li_ok_bt && lds_idle_chk_3 && en_post_lds8[4]) begin
				st_beat_m <= {NPHYS{xl_zero}};
			end else if (!scrub_li && !sc_on2 && en_post_lds8[4] && (st == DRAIN3)) begin
				st_beat_m <= {NPHYS{1'b1}};
			end else if (!scrub_li && !sc_on2 && en_post_lds8[4] && (st == BEAT) && l_ready) begin
				st_beat_m <= {NPHYS{1'b0}};
			end
			if (!scrub_we && !sc_on && en_post_lds7[2]) begin
				case (st)
				IDLE: if (mine && !ram_we_r && en_post_lds7[4]) begin
					st <= xl_zero ? BEAT : ACCESS;
					x_ready_r <= 1'b0;
					st_acc_v  <= {4{!xl_zero}};
				end else begin
					x_ready_r <= !lds_we_b;
				end
				ACCESS: begin
					x_ready_r <= 1'b0;
					if (atom_active && en_post_lds9[10]) begin
						if (aph == 3'd6 && ({{(32-LW){1'b0}}, li_atom} == NPHYS - 1)) begin
							st <= DRAIN1;
							st_acc_v <= 4'd0;
						end
					end else begin
						pval_1 <= lane_on && !rsts && !ratom;
						pli_1 <= li;
						if ({{(32-LW){1'b0}}, li_atom} == NPHYS - 1) begin
							st <= DRAIN1;
							st_acc_v <= 4'd0;
						end
					end
				end
				DRAIN1: begin
					st <= DRAIN2;
					x_ready_r <= 1'b0;
				end
				DRAIN2: begin
					st <= DRAIN3;
					x_ready_r <= 1'b0;
				end
				DRAIN3: begin
					st <= BEAT;
					x_ready_r <= 1'b0;
				end
				default: if (l_ready) begin
					st <= IDLE;
					x_ready_r <= !lds_we_b;
				end else begin
					x_ready_r <= 1'b0;
				end
				endcase
			end else begin
				x_ready_r <= (st == IDLE) && !lds_we_b;
			end
		end
	end

	(* dont_touch = "true" *) wire lds_aph_en = !scrub_we && !sc_on && en_post_lds7[2];
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			aph <= 3'd0;
		end else if (lds_aph_en) begin
			case (st)
			IDLE: if (mine && !ram_we_r && en_post_lds7[4])
				aph <= 3'd0;
			ACCESS: if (atom_active && en_post_lds9[10]) begin
				case (aph)
				3'd0: aph <= 3'd1;
				3'd1: aph <= 3'd2;
				3'd2: aph <= 3'd3;
				3'd3: aph <= 3'd4;
				3'd4: aph <= 3'd5;
				3'd5: aph <= 3'd6;
				default: aph <= 3'd0;
				endcase
			end else begin
				aph <= 3'd0;
			end
			default: ;
			endcase
		end
	end

	/* Datapath atomic operands: free-running without reset */
	always @(posedge clk) begin
		if (atom_bc_ce_0) atom_b_lo[7:0]  <= cur_rdat[7:0];
		if (atom_bc_ce_1) atom_b_lo[15:8] <= cur_rdat[15:8];
		if (atom_bc_ce_2) atom_b_hi[7:0]  <= cur_rdat[23:16];
		if (atom_bc_ce_3) atom_b_hi[15:8] <= cur_rdat[31:24];
		if (atom_bc_ce_4) atom_c_lo[7:0]  <= cur_rcmp[7:0];
		if (atom_bc_ce_5) atom_c_lo[15:8] <= cur_rcmp[15:8];
		if (atom_bc_ce_6) atom_c_hi[7:0]  <= cur_rcmp[23:16];
		if (atom_bc_ce_7) atom_c_hi[15:8] <= cur_rcmp[31:24];
	end

	/* Port A: Registered address + dedicated fabric output register q_pipe (Rule 4). */
	always @(posedge clk) begin
		if (ram_we_b[0]) ram[ram_addr_r][7:0]   <= ram_wd_r[7:0];
		if (ram_we_b[1]) ram[ram_addr_r][15:8]  <= ram_wd_r[15:8];
		if (ram_we_b[2]) ram[ram_addr_r][23:16] <= ram_wd_r[23:16];
		if (ram_we_b[3]) ram[ram_addr_r][31:24] <= ram_wd_r[31:24];
		q <= ram[ram_addr_r];
		q_pipe <= q;
	end

	/* Port B: Registered read + dedicated fabric output register mesh_rd_data_r (Rule 4). */
	reg [31:0] mesh_rd_q;
	(* dont_touch = "true" *) reg [31:0] mesh_rd_data_r;
	always @(posedge clk) begin
		if (mesh_rd_en)
			mesh_rd_q <= ram[mesh_rd_addr];
		mesh_rd_data_r <= mesh_rd_q;
	end
	assign mesh_rd_data = mesh_rd_data_r;

	assign l_valid = st == BEAT;
	assign l_warp = rwarp;
	assign l_grp = rgrp;
	assign l_rd = rrd;
	assign l_data = res;
	assign l_lanes = lanes;
	assign l_wr = ratom_b ? rwrd : !rsts;
	assign l_last = rlast;
	assign l_sbe = rsbe;
	assign l_cls = ATG_CLS_M;

	wire unused_ok = &{1'b0, x_pc, x_info, x_uop, imm, x_a, rsub, sc_a_co_unused, sc_a2_unused, sc_a3_unused, en_post_lds7, en_post_lds9, (NWARPS != 0)};
endmodule

`default_nettype wire
