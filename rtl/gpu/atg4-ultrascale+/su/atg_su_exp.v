/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_exp: the fragment export buffer: exp of the colour attachments
 * 0-3 (0x100 + 16 k + c, CAPS[30]) and DEPTH (0x104) by fragment warps
 * into the warp's buffer, drained to the ROP after the warp's end, in
 * sequence-number order, by atg_su_exp_drain (one beat per exported
 * attachment of each quad); the slot release (xr_*) of every ended warp.
 * The PT and its allocator are atg_su_pt.
 *
 * The warp's quads come from the RX's register writes (fl_*): r3 (z) of
 * every lane is the depth unless the shader exports 0x104, r4/r5 (the
 * pixel centre, x + 0.5 and y + 0.5) of lane 4q give quad q's position;
 * fl_go gives the coverage and the sequence number (fl_info).  A quad of
 * the warp is one with coverage (RX packs the quads from lane 0).
 * ex_mask = the covered lanes that some fragment exp wrote under the
 * side-effect mask (EXEC & coverage & ~KILLED).  Storage: NPHYS lane
 * banks × 18 words (R, G, B, A of 4 attachments, depth, z) × NWARPS×32/NPHYS
 * rows, written one word per bank per cycle, read asynchronously (a
 * quad's 4 lanes are in 4 banks of one row).  The warp's attachments
 * (rtw) are those some fragment exp of a colour wrote under a non-empty
 * side-effect mask; every beat of a quad carries the same ex_mask.
 *
 * Multisampling (docs/ghci.md section 12.11): the RX's r6 (the lane's
 * samples after the sample mask test) is snooped like r3 (a lane the RX
 * did not write takes 1111); exp 0x105 (SAMPLE_MASK) keeps the last value
 * written per lane; the quad's sample mask is r6 AND that value (1111 when
 * none), lane l at ex_aux bits 4 l + s.  A lane whose mask is 0 does not go
 * out (ex_mask).  ex_aux also carries the lanes that exported DEPTH and the
 * warp's d_s (the RX's table words 0xFF8-0xFFB, one per sample; 0 for a
 * warp without them: the slot's copy is cleared at its release).
 * ex_aux = {rt[1:0], qlast, qfirst, nocol, front, d_s, zexp, smask}: the
 * beat's attachment, its place in the quad, no colour, the warp's facing.
 * scrub (session protection, the unit idle) writes 0 to every row of every
 * bank through each array's write port, one row per cycle, while
 * scrub_busy (a component a fragment does not export is not another
 * session's).
 * See spec/gpu/su/atg_su_exp.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_exp #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
	parameter LDS_BYTES = 4096,	/* Shared memory bytes */
	parameter LDS_AW = $clog2(LDS_BYTES / 4),
`ifdef CFG_ENABLE_MESH
	parameter HAS_MESH = (`CFG_ENABLE_MESH != 0),
`else
	parameter HAS_MESH = 0,
`endif
	parameter MRT_COUNT = 8,	/* Colour attachments supported (1..8) */
	parameter DUAL_SOURCE = 1	/* Dual-source color1 export support (0/1) */
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	output wire exp_busy,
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
	input wire x_is_mesh,
	output wire x_ready,
	/* Export to the ROP (atg_rop) */
	output wire ex_valid,
	input wire ex_ready,
	output wire [15:0] ex_seq,
	output wire [31:0] ex_xy,
	output wire [3:0] ex_mask,
	output wire [511:0] ex_color,
	output wire [511:0] ex_color1,
	output wire ex_has_src1,
	output wire [127:0] ex_depth,
	output wire ex_last,
	input wire [15:0] ex_next,
	/* Fragment warps from the RX (snooped: atg_su fl_*) */
	input wire fl_we,
	input wire [WARP_W-1:0] fl_slot,
	input wire [5:0] fl_reg,
	input wire [4:0] fl_lane,
	input wire [31:0] fl_data,
	input wire fl_go,
	input wire [95:0] fl_info,
	input wire fl_pw_we,
	input wire [11:0] fl_pw_addr,
`ifdef CFG_HAS_STG
	input wire [3:0] fl_pw_wmask,
	input wire [127:0] fl_pw_data,
`else
	input wire [31:0] fl_pw_data,
`endif
	/* The beat's attachment and multisampling to the ROP */
	output wire [166:0] ex_aux,	/* {layer[11:0], rt, qlast, qfirst, nocol, front, d_s, zexp, smask} */
	/* Slot release (atg_su_sched) */
	output wire xr_valid,
	output wire [WARP_W-1:0] xr_warp,
	input wire wc_end,
	input wire [WARP_W-1:0] wc_warp,
	/* Session protection: clear the buffer */
	input wire scrub,
	output wire scrub_busy,
	/* Meshlet Primitive Export to RX (atg_rx_setup) */
	output wire mesh_valid,
	input wire mesh_ready,
	output wire [701:0] mesh_tri,
	output wire mesh_last,
	output wire [15:0] mesh_id,
	output wire mesh_busy,
	/* LDS Port B Read Interface */
	output wire mesh_lds_rd_en,
	output wire [LDS_AW-1:0] mesh_lds_rd_addr,
	input wire [31:0] mesh_lds_rd_data,
	output reg exp_fault,
	output reg [WARP_W-1:0] exp_fault_warp,
	output reg [15:0] exp_fault_pc
);
`include "atg_su_uop.vh"

	wire [WARP_W-1:0] fl_slot_top, fl_slot_gw_in;
`ifdef SYNTH_KINTEX7
	genvar gfs;
	generate
		for (gfs = 0; gfs < WARP_W; gfs = gfs + 1) begin : g_fls_buf
			LUT1 #(.INIT(2'b10)) u_flst (.I0(fl_slot[gfs]), .O(fl_slot_top[gfs]));
			LUT1 #(.INIT(2'b10)) u_flsg (.I0(fl_slot[gfs]), .O(fl_slot_gw_in[gfs]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar gfs;
	generate
		for (gfs = 0; gfs < WARP_W; gfs = gfs + 1) begin : g_fls_buf
			assign fl_slot_top[gfs] = fl_slot[gfs];
			assign fl_slot_gw_in[gfs] = fl_slot[gfs];
		end
	endgenerate
`else
	assign fl_slot_top   = fl_slot;
	assign fl_slot_gw_in = fl_slot;
`endif


	localparam G = 32 / NPHYS;
	localparam ROWS = NWARPS * G;
	localparam RW = ROWS > 1 ? $clog2(ROWS) : 1;
	localparam G_W = $clog2(G);	/* G is a power of two: warp G + group are disjoint bits */
	localparam RT_SLOTS = (MRT_COUNT <= 1) ? 1 : ((MRT_COUNT <= 2) ? 2 : ((MRT_COUNT <= 4) ? 4 : 8));
	localparam RT_AW = (RT_SLOTS == 1) ? 0 : ((RT_SLOTS == 2) ? 1 : ((RT_SLOTS == 4) ? 2 : 3));
	localparam C_DEPTH = ROWS * RT_SLOTS;
	localparam CAW = RW + RT_AW;
	localparam [2:0] RT_MAX = (MRT_COUNT >= 8) ? 3'd7 : ((MRT_COUNT <= 1) ? 3'd0 : (MRT_COUNT[2:0] - 3'd1));

	/* ---- Per warp. */
	reg [NWARPS-1:0] fr;	/* the warp's facing (fl_info[48]) */
	reg [11:0] w_layer [0:NWARPS-1];	/* the warp's render-target layer (fl_info[60:49]) */
	reg [NWARPS*8-1:0] rtw;	/* the attachments exported (8 attachments) */
	reg [NWARPS*3-1:0] rtw_fl_r;
	reg [NWARPS-1:0] rtw_amo_r;
	wire [NWARPS-1:0] has_src1_w;	/* whether the warp exported src1 (COLOR1) */
	wire [NWARPS*32-1:0] cov, xp, dw;	/* coverage, exported lanes, depth written */
	wire [NWARPS*32-1:0] smw, r6w;	/* SAMPLE_MASK exported, r6 written by the RX */
	wire [NWARPS*128-1:0] dsv;	/* the warp's d_s */

	/*
	 * 1-cycle input pipeline stage on x_* to isolate OPD -> EXP long route from LUTRAM write ports.
	 * Timing invariant (0-cycle margin):
	 *   - With r_x_*, LUTRAM/rtw/has_src1_r/mesh writes take effect 2 cycles after exp issues.
	 *   - wc_end arrives from atg_su_exec's registered wc_v 1 cycle after END issues.
	 *   - Single-issue from opd guarantees the last exp issues >= 1 cycle before END, so its
	 *     writes complete by wc_end before drain starts reading. Dual-issue or an earlier wc_end
	 *     would violate this ordering and require delaying wc_end (or bypassing r_x_*).
	 */
	wire rst_exp_p = !rst_n;
	reg r_x_valid;
	reg [WARP_W-1:0] r_x_warp;
	reg [GRP_W-1:0] r_x_grp;
	reg [3:0] r_x_unit;
	reg [31:0] r_x_tgt;
	(* equivalent_register_removal = "no" *) reg [NPHYS-1:0] r_x_side;
	(* equivalent_register_removal = "no" *) reg [NPHYS-1:0] r_x_side_bnk;
	(* equivalent_register_removal = "no" *) reg [G*NPHYS-1:0] r_x_side_shf;
	reg [17:0] r_x_info;
	reg r_ex_col, r_ex_col1, r_ex_dep, r_ex_sm, r_ex_mesh;
	reg [NPHYS*32-1:0] r_x_b;
	wire [31:0] imm_in = x_uop[ATG_UOP_IMM +: 32];
	wire ex_exp_in = x_valid && (x_uop[ATG_UOP_UNIT +: 4] == ATG_UNIT_EXP);
	wire ex_frag_in = ex_exp_in && (x_info[17:16] == 2'd1);
	wire [2:0] tk_in = imm_in[6:4];
	wire ex_vert_ok = (x_info[17:16] == 2'd0) &&
		((imm_in <= 32'd7) || (imm_in >= 32'h10 && imm_in < 32'h50));
	wire ex_frag_ok = (x_info[17:16] == 2'd1) &&
		(((imm_in[31:7] == 25'd2) && (imm_in[3:2] == 2'd0)) ||
		 ((imm_in[31:4] == 28'h010) && (imm_in[3:2] == 2'b10)) ||
		 (imm_in == 32'h104) || (imm_in == 32'h105));
	always @(posedge clk or posedge rst_exp_p) begin
		if (rst_exp_p) begin
			r_x_valid <= 1'b0;
			r_x_warp  <= {WARP_W{1'b0}};
			r_x_grp   <= {GRP_W{1'b0}};
			r_x_unit  <= 4'd0;
			r_x_tgt   <= 32'd0;
			r_x_side     <= {NPHYS{1'b0}};
			r_x_side_bnk <= {NPHYS{1'b0}};
			r_x_side_shf <= {(G*NPHYS){1'b0}};
			r_x_info  <= 18'd0;
			r_ex_col  <= 1'b0;
			r_ex_col1 <= 1'b0;
			r_ex_dep  <= 1'b0;
			r_ex_sm   <= 1'b0;
			r_ex_mesh <= 1'b0;
			exp_fault <= 1'b0;
			exp_fault_warp <= {WARP_W{1'b0}};
			exp_fault_pc <= 16'd0;
		end else if (sess_abort) begin
			r_x_valid <= 1'b0;
			r_ex_col  <= 1'b0;
			r_ex_col1 <= 1'b0;
			r_ex_dep  <= 1'b0;
			r_ex_sm   <= 1'b0;
			r_ex_mesh <= 1'b0;
			exp_fault <= 1'b0;
		end else begin
			exp_fault <= ex_exp_in && !ex_vert_ok && !ex_frag_ok &&
				!((HAS_MESH != 0) && x_is_mesh && (imm_in == 32'h200));
			exp_fault_warp <= x_warp;
			exp_fault_pc <= x_pc;
			r_x_valid <= x_valid;
			r_x_warp  <= x_warp;
			r_x_grp   <= x_grp;
			r_x_unit  <= x_uop[ATG_UOP_UNIT +: 4];
			r_x_tgt   <= imm_in;
			r_x_side     <= x_mask[2*NPHYS-1:NPHYS];
			r_x_side_bnk <= x_mask[2*NPHYS-1:NPHYS];
			r_x_side_shf <= {G{x_mask[2*NPHYS-1:NPHYS]}};
			r_x_info  <= x_info[17:0];
			r_ex_col  <= ex_frag_in && (imm_in[31:7] == 25'd2) && (imm_in[3:2] == 2'd0) &&
				((MRT_COUNT >= 8) || (tk_in <= RT_MAX));
			r_ex_col1 <= (DUAL_SOURCE != 0) && ex_frag_in && (imm_in[31:4] == 28'h010) && (imm_in[3:2] == 2'b10);
			r_ex_dep  <= ex_frag_in && (imm_in == 32'h104);
			r_ex_sm   <= ex_frag_in && (imm_in == 32'h105);
			r_ex_mesh <= ex_exp_in && (imm_in == 32'h200);
		end
	end
	always @(posedge clk) begin
		r_x_b <= x_b;
	end

	/* ---- Exports of fragment warps: colour k component c at 0x100 + 16 k + c;
	 * 0x108 + c is the second colour (src1) of attachment 0 for dual-source blending. */
	wire [31:0] tgt = r_x_tgt;
	wire ex_frag = r_x_valid && r_x_unit == ATG_UNIT_EXP && r_x_info[17:16] == 2'd1;
	wire [2:0] tk = tgt[6:4];
	wire ex_col  = r_ex_col;
	wire ex_col1 = r_ex_col1;
	wire ex_dep  = r_ex_dep;
	wire ex_sm   = r_ex_sm;
	wire ex_op   = ex_col || ex_dep || ex_sm;
	wire [2:0] tk_xcrow, tk_rtw;
	genvar gtk;
	generate
		for (gtk = 0; gtk < 3; gtk = gtk + 1) begin : g_tk_buf
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_tkxc (.I0(tk[gtk]), .O(tk_xcrow[gtk]));
			LUT1 #(.INIT(2'b10)) u_tkrt (.I0(tk[gtk]), .O(tk_rtw[gtk]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign tk_xcrow[gtk] = tk[gtk];
			assign tk_rtw[gtk] = tk[gtk];
`else
			assign tk_xcrow[gtk] = tk[gtk];
			assign tk_rtw[gtk]   = tk[gtk];
`endif
		end
	endgenerate
	wire [1:0] comp = tgt[1:0];

	wire [WARP_W-1:0] x_warp_row;
	wire [WARP_W-1:0] x_warp_ctrl;
	wire [WARP_W-1:0] x_warp_rtw;
	genvar gxwb;
	generate
		for (gxwb = 0; gxwb < WARP_W; gxwb = gxwb + 1) begin : g_xwarp_buf
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_xwr (.I0(r_x_warp[gxwb]), .O(x_warp_row[gxwb]));
			LUT1 #(.INIT(2'b10)) u_xwc (.I0(r_x_warp[gxwb]), .O(x_warp_ctrl[gxwb]));
			LUT1 #(.INIT(2'b10)) u_xwt (.I0(r_x_warp[gxwb]), .O(x_warp_rtw[gxwb]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign x_warp_row[gxwb] = r_x_warp[gxwb];
			assign x_warp_ctrl[gxwb] = r_x_warp[gxwb];
			assign x_warp_rtw[gxwb] = r_x_warp[gxwb];
`else
			assign x_warp_row[gxwb]  = r_x_warp[gxwb];
			assign x_warp_ctrl[gxwb] = r_x_warp[gxwb];
			assign x_warp_rtw[gxwb]  = r_x_warp[gxwb];
`endif
		end
	endgenerate

	wire [GRP_W-1:0] x_grp_row;
	wire [GRP_W-1:0] x_grp_sw0;
	wire [GRP_W-1:0] x_grp_sw1;
	genvar gxgb;
	generate
		for (gxgb = 0; gxgb < GRP_W; gxgb = gxgb + 1) begin : g_xgrp_buf
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_xg_row (.I0(r_x_grp[gxgb]), .O(x_grp_row[gxgb]));
			LUT1 #(.INIT(2'b10)) u_xg_sw0 (.I0(r_x_grp[gxgb]), .O(x_grp_sw0[gxgb]));
			LUT1 #(.INIT(2'b10)) u_xg_sw1 (.I0(r_x_grp[gxgb]), .O(x_grp_sw1[gxgb]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign x_grp_row[gxgb] = r_x_grp[gxgb];
			assign x_grp_sw0[gxgb] = r_x_grp[gxgb];
			assign x_grp_sw1[gxgb] = r_x_grp[gxgb];
`else
			assign x_grp_row[gxgb] = r_x_grp[gxgb];
			assign x_grp_sw0[gxgb] = r_x_grp[gxgb];
			assign x_grp_sw1[gxgb] = r_x_grp[gxgb];
`endif
		end
	endgenerate

	wire [31:0] xrow = ({{(32-WARP_W){1'b0}}, x_warp_row} << G_W) | ({{(32-GRP_W){1'b0}}, x_grp_row} % G);
	wire [31:0] side_shf_g;
	wire [NPHYS-1:0] side_cmp;
	wire [NPHYS-1:0] side_bnk;
	genvar gsb, gsh;
	generate
		for (gsb = 0; gsb < NPHYS; gsb = gsb + 1) begin : g_side_buf
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_scmp (.I0(r_x_side[gsb]),     .O(side_cmp[gsb]));
			LUT1 #(.INIT(2'b10)) u_sbnk (.I0(r_x_side_bnk[gsb]), .O(side_bnk[gsb]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign side_cmp[gsb] = r_x_side[gsb];
			assign side_bnk[gsb] = r_x_side_bnk[gsb];
`else
			assign side_cmp[gsb] = r_x_side[gsb];
			assign side_bnk[gsb] = r_x_side_bnk[gsb];
`endif
		end
		for (gsh = 0; gsh < 32; gsh = gsh + 1) begin : g_side_shf_buf
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_sshf (.I0(r_x_side_shf[gsh]), .O(side_shf_g[gsh]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign side_shf_g[gsh] = r_x_side_shf[gsh];
`else
			assign side_shf_g[gsh] = r_x_side_shf[gsh];
`endif
		end
	endgenerate
	wire [31:0] lane0 = {{(32-GRP_W){1'b0}}, x_grp_row} * NPHYS;
	wire [31:0] side_w_raw, side_w;
	genvar gg;
	generate
		if (G == 1) begin : g_sw_g1
			assign side_w_raw = side_shf_g;
		end else begin : g_sw_gn
			for (gg = 0; gg < G; gg = gg + 1) begin : g_sw_loop
				wire [GRP_W-1:0] xg_sw = (gg < G / 2) ? x_grp_sw0 : x_grp_sw1;
				assign side_w_raw[gg * NPHYS +: NPHYS] = (xg_sw == gg[GRP_W-1:0]) ? side_shf_g[gg * NPHYS +: NPHYS] : {NPHYS{1'b0}};
			end
		end
		for (gg = 0; gg < 32; gg = gg + 1) begin : g_sw_out
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_sw_o (.I0(side_w_raw[gg]), .O(side_w[gg]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign side_w[gg] = side_w_raw[gg];
`else
			assign side_w[gg] = side_w_raw[gg];
`endif
		end
	endgenerate
	wire [4:0] fl_lane_z;
	genvar gzln;
	generate
		for (gzln = 0; gzln < 5; gzln = gzln + 1) begin : g_zlane_buf

`ifdef SYNTH_KINTEX7
			assign fl_lane_z[gzln] = fl_lane[gzln];
`elsif SYNTH_KINTEX_ULTRASCALE
			assign fl_lane_z[gzln] = fl_lane[gzln];
`else
			assign fl_lane_z[gzln] = fl_lane[gzln];
`endif

		end
	endgenerate
	wire [31:0] zrow = ({{(32-WARP_W){1'b0}}, fl_slot_top} << G_W) | ({27'd0, fl_lane_z} / NPHYS);
	wire [31:0] zbank = {27'd0, fl_lane_z} % NPHYS;
	wire [31:0] fq = {{(25-WARP_W){1'b0}}, fl_slot_top, fl_lane_z[4:2], 4'd0};

	/* ---- The drain (atg_su_exp_drain): the beat of warp dwarp, quad dq, attachment drt. */
	wire [WARP_W-1:0] dwarp;
	wire [2:0] dq;
	wire [2:0] drt;
	wire [68*WARP_W-1:0] dwarp_rep;
	wire [172*3-1:0] dq_rep;
	wire dfirst, dlastb, dnocol;
	wire [31:0] dcov, dxp_raw, ddw, dsm, dr6;
	genvar gwm, gwn;
	generate
		for (gwm = 0; gwm < 2; gwm = gwm + 1) begin : g_wmux_sl
			for (gwn = 0; gwn < 4; gwn = gwn + 1) begin : g_wmux_n
				wire [WARP_W-1:0] dw_cov_s;
				wire [WARP_W-1:0] dw_xp_s;
				wire [WARP_W-1:0] dw_dw_s;
				wire [WARP_W-1:0] dw_sm_s;
				wire [WARP_W-1:0] dw_r6_s;
				genvar gb;
				for (gb = 0; gb < WARP_W; gb = gb + 1) begin : g_wm_buf
`ifdef SYNTH_KINTEX7
					assign dw_cov_s[gb] = dwarp_rep[(16 + gwm*5 + 0)*WARP_W + gb];
					assign dw_xp_s[gb]  = dwarp_rep[(16 + gwm*5 + 1)*WARP_W + gb];
					assign dw_dw_s[gb]  = dwarp_rep[(16 + gwm*5 + 2)*WARP_W + gb];
					assign dw_sm_s[gb]  = dwarp_rep[(16 + gwm*5 + 3)*WARP_W + gb];
					assign dw_r6_s[gb]  = dwarp_rep[(16 + gwm*5 + 4)*WARP_W + gb];
`elsif SYNTH_KINTEX_ULTRASCALE
					assign dw_cov_s[gb] = dwarp_rep[(16 + gwm*5 + 0)*WARP_W + gb];
					assign dw_xp_s[gb]  = dwarp_rep[(16 + gwm*5 + 1)*WARP_W + gb];
					assign dw_dw_s[gb]  = dwarp_rep[(16 + gwm*5 + 2)*WARP_W + gb];
					assign dw_sm_s[gb]  = dwarp_rep[(16 + gwm*5 + 3)*WARP_W + gb];
					assign dw_r6_s[gb]  = dwarp_rep[(16 + gwm*5 + 4)*WARP_W + gb];
`else
					assign dw_cov_s[gb] = dwarp_rep[(46 + gwm*4 + gwn)*WARP_W + gb];
					assign dw_xp_s[gb]  = dwarp_rep[(16 + gwm*5 + 1)*WARP_W + gb];
					assign dw_dw_s[gb]  = dwarp_rep[(54 + gwm*4 + gwn)*WARP_W + gb];
					assign dw_sm_s[gb]  = dwarp_rep[(16 + gwm*5 + 3)*WARP_W + gb];
					assign dw_r6_s[gb]  = dwarp_rep[(16 + gwm*5 + 4)*WARP_W + gb];
`endif
				end
				assign dcov[gwm*16 + gwn*4 +: 4]    = cov[dw_cov_s*32 + gwm*16 + gwn*4 +: 4];
				assign dxp_raw[gwm*16 + gwn*4 +: 4] = xp[dw_xp_s*32 + gwm*16 + gwn*4 +: 4];
				assign ddw[gwm*16 + gwn*4 +: 4]     = dw[dw_dw_s*32 + gwm*16 + gwn*4 +: 4];
				assign dsm[gwm*16 + gwn*4 +: 4]     = smw[dw_sm_s*32 + gwm*16 + gwn*4 +: 4];
				assign dr6[gwm*16 + gwn*4 +: 4]     = r6w[dw_r6_s*32 + gwm*16 + gwn*4 +: 4];
			end
		end
	endgenerate
	wire [WARP_W-1:0] dw_rtw, dw_rtw_lo, dw_rtw_hi;
	wire [7:0] d_rtw_in;
	genvar gbr;
	generate
		for (gbr = 0; gbr < WARP_W; gbr = gbr + 1) begin : g_dw_rtw_buf
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_dwrtw (.I0(dwarp_rep[26*WARP_W + gbr]), .O(dw_rtw[gbr]));
			assign dw_rtw_lo[gbr] = dw_rtw[gbr];
			assign dw_rtw_hi[gbr] = dw_rtw[gbr];
`elsif SYNTH_KINTEX_ULTRASCALE
			assign dw_rtw[gbr] = dwarp_rep[26*WARP_W + gbr];
			assign dw_rtw_lo[gbr] = dw_rtw[gbr];
			assign dw_rtw_hi[gbr] = dw_rtw[gbr];
`else
			assign dw_rtw[gbr]    = dwarp_rep[66*WARP_W + gbr];
			assign dw_rtw_lo[gbr] = dwarp_rep[26*WARP_W + gbr];
			assign dw_rtw_hi[gbr] = dwarp_rep[43*WARP_W + gbr];
`endif
		end
	endgenerate
	assign d_rtw_in = {rtw[dw_rtw_hi*8 + 4 +: 4], rtw[dw_rtw_lo*8 +: 4]};
	wire [2:0] d_rtw_fl_in  = rtw_fl_r[dwarp_rep[63*WARP_W +: WARP_W]*3 +: 3];
	wire       d_rtw_amo_in = rtw_amo_r[dwarp_rep[62*WARP_W +: WARP_W]];
	atg_su_exp_drain #(.NWARPS(NWARPS), .WARP_W(WARP_W)) drain (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort), .fl_go(fl_go), .fl_slot(fl_slot_top), .fl_seq(fl_info[47:32]),
		.wc_end(wc_end), .wc_warp(wc_warp), .d_cov(dcov), .d_rtw(d_rtw_in),
		.d_rtw_fl(d_rtw_fl_in), .d_rtw_amo(d_rtw_amo_in),
		.d_warp(dwarp), .d_q(dq), .d_rt(drt), .d_warp_rep(dwarp_rep), .d_q_rep(dq_rep),
		.d_first(dfirst), .d_lastb(dlastb),
		.d_nocol(dnocol), .ex_valid(ex_valid), .ex_ready(ex_ready), .ex_seq(ex_seq),
		.ex_last(ex_last), .ex_next(ex_next), .xr_valid(xr_valid), .xr_warp(xr_warp)
	);

	wire [2:0] dq_dl, dq_dl_dqs, dq_dl_rsm, dq_dl_zsm;
	wire [2:0] dq_dl_zsm_0, dq_dl_zsm_1;
`ifdef SYNTH_KINTEX7
	genvar gdqdl;
	generate
		for (gdqdl = 0; gdqdl < 3; gdqdl = gdqdl + 1) begin : g_dqdl_buf
			LUT1 #(.INIT(2'b10)) u_dqdl0 (.I0(dq_rep[4*3 + gdqdl]), .O(dq_dl[gdqdl]));
			LUT1 #(.INIT(2'b10)) u_dqdl1 (.I0(dq_rep[4*3 + gdqdl]), .O(dq_dl_dqs[gdqdl]));
			LUT1 #(.INIT(2'b10)) u_dqdl2 (.I0(dq_rep[5*3 + gdqdl]), .O(dq_dl_rsm[gdqdl]));
			LUT1 #(.INIT(2'b10)) u_dqdl3 (.I0(dq_rep[5*3 + gdqdl]), .O(dq_dl_zsm_0[gdqdl]));
			LUT1 #(.INIT(2'b10)) u_dqdl4 (.I0(dq_rep[5*3 + gdqdl]), .O(dq_dl_zsm_1[gdqdl]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar gdqdl;
	generate
		for (gdqdl = 0; gdqdl < 3; gdqdl = gdqdl + 1) begin : g_dqdl_buf
			assign dq_dl[gdqdl] = dq_rep[4*3 + gdqdl];
			assign dq_dl_dqs[gdqdl] = dq_rep[4*3 + gdqdl];
			assign dq_dl_rsm[gdqdl] = dq_rep[5*3 + gdqdl];
			assign dq_dl_zsm_0[gdqdl] = dq_rep[5*3 + gdqdl];
			assign dq_dl_zsm_1[gdqdl] = dq_rep[5*3 + gdqdl];
		end
	endgenerate
`else
	assign dq_dl       = dq_rep[4*3 +: 3];
	assign dq_dl_dqs   = dq_rep[4*3 +: 3];
	assign dq_dl_rsm   = dq_rep[5*3 +: 3];
	assign dq_dl_zsm_0 = dq_rep[5*3 +: 3];
	assign dq_dl_zsm_1 = dq_rep[5*3 +: 3];
`endif

	wire [4:0] dl0       = {dq_dl, 2'b00};
	wire [4:0] dl0_rsm   = {dq_dl_rsm, 2'b00};
	wire [4:0] dl0_zsm_0 = {dq_dl_zsm_0, 2'b00};
	wire [4:0] dl0_zsm_1 = {dq_dl_zsm_1, 2'b00};
	wire [31:0] drow = {{(32-WARP_W){1'b0}}, dwarp_rep[64*WARP_W +: WARP_W]} * G + {27'd0, dl0} / NPHYS;
	wire [CAW-1:0] dcrow, xcrow;
	generate
		if (RT_AW == 0) begin : g_crow_single
			assign dcrow = drow[RW-1:0];
			assign xcrow = xrow[RW-1:0];
		end else begin : g_crow_mrt
			assign dcrow = {drow[RW-1:0], drt[RT_AW-1:0]};
			assign xcrow = {xrow[RW-1:0], tk_xcrow[RT_AW-1:0]};
		end
	endgenerate
	wire [31:0] dqs = ({{(32-WARP_W){1'b0}}, dwarp_rep[65*WARP_W +: WARP_W]} * 8 + {29'd0, dq_dl_dqs}) * 16;
	wire [31:0] dxp = dxp_raw & dcov;

	wire [3:0] col_comp_match;
	wire [3:0] col1_comp_match;
	genvar gcm;
	generate
		for (gcm = 0; gcm < 4; gcm = gcm + 1) begin : g_comp_match
			assign col_comp_match[gcm]  = ex_col  && (comp == gcm[1:0]);
			assign col1_comp_match[gcm] = ex_col1 && (comp == gcm[1:0]);
		end
	endgenerate

	wire [3:0] col_match_q [0:1];
	wire [3:0] col1_match_q [0:1];
	wire dep_q [0:1];
	wire sm_q [0:1];
	wire [CAW-1:0] xcrow_q [0:1];
	wire [RW-1:0] xrow_q [0:1];
	genvar gmq, gmc, gq_bit;
	generate
		for (gmq = 0; gmq < 2; gmq = gmq + 1) begin : g_match_q
			for (gmc = 0; gmc < 4; gmc = gmc + 1) begin : g_match_c
`ifdef SYNTH_KINTEX7
				LUT1 #(.INIT(2'b10)) u_cm  (.I0(col_comp_match[gmc]),  .O(col_match_q[gmq][gmc]));
				LUT1 #(.INIT(2'b10)) u_cm1 (.I0(col1_comp_match[gmc]), .O(col1_match_q[gmq][gmc]));
`elsif SYNTH_KINTEX_ULTRASCALE
				assign col_match_q[gmq][gmc] = col_comp_match[gmc];
				assign col1_match_q[gmq][gmc] = col1_comp_match[gmc];
`else
				assign col_match_q[gmq][gmc]  = col_comp_match[gmc];
				assign col1_match_q[gmq][gmc] = col1_comp_match[gmc];
`endif
			end
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_dpq (.I0(ex_dep), .O(dep_q[gmq]));
			LUT1 #(.INIT(2'b10)) u_smq (.I0(ex_sm),  .O(sm_q[gmq]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign dep_q[gmq] = ex_dep;
			assign sm_q[gmq] = ex_sm;
`else
			assign dep_q[gmq] = ex_dep;
			assign sm_q[gmq]  = ex_sm;
`endif
			for (gq_bit = 0; gq_bit < CAW; gq_bit = gq_bit + 1) begin : g_quad_xcbit
`ifdef SYNTH_KINTEX7
				LUT1 #(.INIT(2'b10)) u_qxc (.I0(xcrow[gq_bit]), .O(xcrow_q[gmq][gq_bit]));
`elsif SYNTH_KINTEX_ULTRASCALE
				assign xcrow_q[gmq][gq_bit] = xcrow[gq_bit];
`else
				assign xcrow_q[gmq][gq_bit] = xcrow[gq_bit];
`endif
			end
			for (gq_bit = 0; gq_bit < RW; gq_bit = gq_bit + 1) begin : g_quad_xrbit
`ifdef SYNTH_KINTEX7
				LUT1 #(.INIT(2'b10)) u_qxr (.I0(xrow[gq_bit]), .O(xrow_q[gmq][gq_bit]));
`elsif SYNTH_KINTEX_ULTRASCALE
				assign xrow_q[gmq][gq_bit] = xrow[gq_bit];
`else
				assign xrow_q[gmq][gq_bit] = xrow[gq_bit];
`endif
			end
		end
	endgenerate

	/* The scrub: rows of the attachments' arrays; the others take its row / RT_SLOTS. */
	wire sc_on;
	wire [CAW-1:0] sc_a;

	atg_su_scrub #(.DEPTH(C_DEPTH), .AW(CAW)) sc (
		.clk(clk), .rst_n(rst_n), .start(scrub), .on(sc_on), .a(sc_a)
	);

	assign scrub_busy = sc_on;

	/* NPHYS lane banks × {R, G, B, A of RT_SLOTS attachments, depth, z} and {SAMPLE_MASK, r6}. */
	wire [NPHYS*192-1:0] rdat;
	wire [NPHYS*128-1:0] rdat1;
	wire [NPHYS*8-1:0] rsm;
	genvar b, bs, bh;
	generate
	wire [NPHYS-1:0] sc_on_bnk;
	genvar gscb;
	for (gscb = 0; gscb < NPHYS; gscb = gscb + 1) begin : g_sc_buf
`ifdef SYNTH_KINTEX7
		LUT1 #(.INIT(2'b10)) u_sconb (.I0(sc_on), .O(sc_on_bnk[gscb]));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign sc_on_bnk[gscb] = sc_on;
`else
		assign sc_on_bnk[gscb] = sc_on;
`endif
	end

	wire [CAW-1:0] sc_a_pair [0:3];
	genvar gsp, gsa_b;
	for (gsp = 0; gsp < 4; gsp = gsp + 1) begin : g_sca_pair
		for (gsa_b = 0; gsa_b < CAW; gsa_b = gsa_b + 1) begin : g_sca_pb
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_scap (.I0(sc_a[gsa_b]), .O(sc_a_pair[gsp][gsa_b]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign sc_a_pair[gsp][gsa_b] = sc_a[gsa_b];
`else
			assign sc_a_pair[gsp][gsa_b] = sc_a[gsa_b];
`endif
		end
	end

	wire [CAW-1:0] dcrow_pair [0:NPHYS-1];
	wire [RW-1:0] drow_pair [0:NPHYS-1];
	localparam integer N_DRTP = (NPHYS + 3) / 4;
	wire [2:0] drt_pair [0:N_DRTP-1];
	genvar gdp, gdpr;
	for (gdpr = 0; gdpr < N_DRTP; gdpr = gdpr + 1) begin : g_drt_pair
		genvar gdrb;
		for (gdrb = 0; gdrb < 3; gdrb = gdrb + 1) begin : g_drt_b
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_drtp (.I0(drt[gdrb]), .O(drt_pair[gdpr][gdrb]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign drt_pair[gdpr][gdrb] = drt[gdrb];
`else
			assign drt_pair[gdpr][gdrb] = drt[gdrb];
`endif
		end
	end
	for (gdp = 0; gdp < NPHYS; gdp = gdp + 1) begin : g_dr_pair
		wire [WARP_W-1:0] dw_b = dwarp_rep[gdp*WARP_W +: WARP_W];
		wire [2:0] dq_b = dq_rep[(gdp / 4)*3 +: 3];
		wire [31:0] drow_b = {{(32-WARP_W){1'b0}}, dw_b} * G + {27'd0, dq_b, 2'b00} / NPHYS;
		assign drow_pair[gdp] = drow_b[RW-1:0];
		if (RT_AW == 0) begin : g_dcr_s
			assign dcrow_pair[gdp] = drow_b[RW-1:0];
		end else begin : g_dcr_m
			assign dcrow_pair[gdp] = {drow_b[RW-1:0], drt_pair[gdp / 4][RT_AW-1:0]};
		end
	end

	wire [RW-1:0] zrow_g [0:NPHYS-1];
	wire [NPHYS-1:0] fl_mr6_en_g;
	wire fl_mr6_en_raw = fl_we && (fl_reg == 6'd6);
	genvar gzg, gzb;
	for (gzg = 0; gzg < NPHYS; gzg = gzg + 1) begin : g_zrow_g
`ifdef SYNTH_KINTEX7
		LUT1 #(.INIT(2'b10)) u_fm6g (.I0(fl_mr6_en_raw), .O(fl_mr6_en_g[gzg]));
		for (gzb = 0; gzb < RW; gzb = gzb + 1) begin : g_zrow_gb
			LUT1 #(.INIT(2'b10)) u_zrg (.I0(zrow[gzb]), .O(zrow_g[gzg][gzb]));
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		assign fl_mr6_en_g[gzg] = fl_mr6_en_raw;
		for (gzb = 0; gzb < RW; gzb = gzb + 1) begin : g_zrow_gb
			assign zrow_g[gzg][gzb] = zrow[gzb];
		end
`else
		assign fl_mr6_en_g[gzg] = fl_mr6_en_raw;
		assign zrow_g[gzg]      = zrow[RW-1:0];
`endif
	end

	wire rst_p;
	for (b = 0; b < NPHYS; b = b + 1) begin : g_bank
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
`endif
		wire b_sc_on_c0_we, b_sc_on_c0_sl;
		wire b_sc_on_c1_we, b_sc_on_c1_sl;
		wire b_sc_on_r0_we, b_sc_on_r1_we;
		wire [3:0] b_sc_on_r_sl;
`ifdef SYNTH_KINTEX7
		LUT1 #(.INIT(2'b10)) u_bsc_c0w (.I0(sc_on_bnk[b]), .O(b_sc_on_c0_we));
		LUT1 #(.INIT(2'b10)) u_bsc_c0s (.I0(sc_on_bnk[b]), .O(b_sc_on_c0_sl));
		LUT1 #(.INIT(2'b10)) u_bsc_c1w (.I0(sc_on_bnk[b]), .O(b_sc_on_c1_we));
		LUT1 #(.INIT(2'b10)) u_bsc_c1s (.I0(sc_on_bnk[b]), .O(b_sc_on_c1_sl));
		LUT1 #(.INIT(2'b10)) u_bsc_r0w (.I0(sc_on_bnk[b]), .O(b_sc_on_r0_we));
		LUT1 #(.INIT(2'b10)) u_bsc_r1w (.I0(sc_on_bnk[b]), .O(b_sc_on_r1_we));
		LUT1 #(.INIT(2'b10)) u_bsc_rs0 (.I0(sc_on_bnk[b]), .O(b_sc_on_r_sl[0]));
		LUT1 #(.INIT(2'b10)) u_bsc_rs1 (.I0(sc_on_bnk[b]), .O(b_sc_on_r_sl[1]));
		LUT1 #(.INIT(2'b10)) u_bsc_rs2 (.I0(sc_on_bnk[b]), .O(b_sc_on_r_sl[2]));
		LUT1 #(.INIT(2'b10)) u_bsc_rs3 (.I0(sc_on_bnk[b]), .O(b_sc_on_r_sl[3]));
`elsif SYNTH_KINTEX_ULTRASCALE
		assign b_sc_on_c0_we = sc_on_bnk[b];
		assign b_sc_on_c0_sl = sc_on_bnk[b];
		assign b_sc_on_c1_we = sc_on_bnk[b];
		assign b_sc_on_c1_sl = sc_on_bnk[b];
		assign b_sc_on_r0_we = sc_on_bnk[b];
		assign b_sc_on_r1_we = sc_on_bnk[b];
		assign b_sc_on_r_sl[0] = sc_on_bnk[b];
		assign b_sc_on_r_sl[1] = sc_on_bnk[b];
		assign b_sc_on_r_sl[2] = sc_on_bnk[b];
		assign b_sc_on_r_sl[3] = sc_on_bnk[b];
`else
		assign b_sc_on_c0_we   = sc_on_bnk[b];
		assign b_sc_on_c0_sl   = sc_on_bnk[b];
		assign b_sc_on_c1_we   = sc_on_bnk[b];
		assign b_sc_on_c1_sl   = sc_on_bnk[b];
		assign b_sc_on_r0_we   = sc_on_bnk[b];
		assign b_sc_on_r1_we   = sc_on_bnk[b];
		assign b_sc_on_r_sl[0] = sc_on_bnk[b];
		assign b_sc_on_r_sl[1] = sc_on_bnk[b];
		assign b_sc_on_r_sl[2] = sc_on_bnk[b];
		assign b_sc_on_r_sl[3] = sc_on_bnk[b];
`endif

		localparam b_half = (b >= NPHYS/2) ? 1 : 0;
		localparam b_quad = (b * 4) / NPHYS;
		wire [CAW-1:0] b_sc_a_c0, b_sc_a_c1;
		wire [RW-1:0] b_sc_ar_0, b_sc_ar_1;
		genvar gsa;
		for (gsa = 0; gsa < CAW; gsa = gsa + 1) begin : g_b_sca
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_bsca0 (.I0(sc_a_pair[b_quad][gsa]), .O(b_sc_a_c0[gsa]));
			LUT1 #(.INIT(2'b10)) u_bsca1 (.I0(sc_a_pair[b_quad][gsa]), .O(b_sc_a_c1[gsa]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign b_sc_a_c0[gsa] = sc_a_pair[b_quad][gsa];
			assign b_sc_a_c1[gsa] = sc_a_pair[b_quad][gsa];
`else
			assign b_sc_a_c0[gsa] = sc_a_pair[b_quad][gsa];
			assign b_sc_a_c1[gsa] = sc_a_pair[b_quad][gsa];
`endif
		end
		for (gsa = 0; gsa < RW; gsa = gsa + 1) begin : g_b_scar
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_bscar0 (.I0(sc_a_pair[b_quad][gsa + RT_AW]), .O(b_sc_ar_0[gsa]));
			LUT1 #(.INIT(2'b10)) u_bscar1 (.I0(sc_a_pair[b_quad][gsa + RT_AW]), .O(b_sc_ar_1[gsa]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign b_sc_ar_0[gsa] = sc_a_pair[b_quad][gsa + RT_AW];
			assign b_sc_ar_1[gsa] = sc_a_pair[b_quad][gsa + RT_AW];
`else
			assign b_sc_ar_0[gsa] = sc_a_pair[b_quad][gsa + RT_AW];
			assign b_sc_ar_1[gsa] = sc_a_pair[b_quad][gsa + RT_AW];
`endif
		end
		wire [CAW-1:0] b_xcrow_0, b_xcrow_1;
		wire [RW-1:0] b_xrow_0, b_xrow_1;
		genvar gxc, gxr;
		for (gxc = 0; gxc < CAW; gxc = gxc + 1) begin : g_b_xc
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_bxc0 (.I0(xcrow_q[b_half][gxc]), .O(b_xcrow_0[gxc]));
			LUT1 #(.INIT(2'b10)) u_bxc1 (.I0(xcrow_q[b_half][gxc]), .O(b_xcrow_1[gxc]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign b_xcrow_0[gxc] = xcrow_q[b_half][gxc];
			assign b_xcrow_1[gxc] = xcrow_q[b_half][gxc];
`else
			assign b_xcrow_0[gxc] = xcrow_q[b_half][gxc];
			assign b_xcrow_1[gxc] = xcrow_q[b_half][gxc];
`endif
		end
		for (gxr = 0; gxr < RW; gxr = gxr + 1) begin : g_b_xr
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_bxr0 (.I0(xrow_q[b_half][gxr]), .O(b_xrow_0[gxr]));
			LUT1 #(.INIT(2'b10)) u_bxr1 (.I0(xrow_q[b_half][gxr]), .O(b_xrow_1[gxr]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign b_xrow_0[gxr] = xrow_q[b_half][gxr];
			assign b_xrow_1[gxr] = xrow_q[b_half][gxr];
`else
			assign b_xrow_0[gxr] = xrow_q[b_half][gxr];
			assign b_xrow_1[gxr] = xrow_q[b_half][gxr];
`endif
		end
		wire [RW-1:0] b_zrow = zrow_g[b];
		wire [RW-1:0] b_zrow_m6, b_zrow_0, b_zrow_1;
		genvar gbzw;
		for (gbzw = 0; gbzw < RW; gbzw = gbzw + 1) begin : g_bzw_buf
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_bzwm (.I0(b_zrow[gbzw]), .O(b_zrow_m6[gbzw]));
			LUT1 #(.INIT(2'b10)) u_bzw0 (.I0(b_zrow[gbzw]), .O(b_zrow_0[gbzw]));
			LUT1 #(.INIT(2'b10)) u_bzw1 (.I0(b_zrow[gbzw]), .O(b_zrow_1[gbzw]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign b_zrow_m6[gbzw] = b_zrow[gbzw];
			assign b_zrow_0[gbzw] = b_zrow[gbzw];
			assign b_zrow_1[gbzw] = b_zrow[gbzw];
`else
			assign b_zrow_m6[gbzw] = b_zrow[gbzw];
			assign b_zrow_0[gbzw]  = b_zrow[gbzw];
			assign b_zrow_1[gbzw]  = b_zrow[gbzw];
`endif
		end
		wire [CAW-1:0] b_dcrow_0, b_dcrow_1;
		wire [RW-1:0] b_drow_0, b_drow_1, b_drow_rsm;
		genvar gbd;
		for (gbd = 0; gbd < CAW; gbd = gbd + 1) begin : g_b_dcrow
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_bdcr0 (.I0(dcrow_pair[b][gbd]), .O(b_dcrow_0[gbd]));
			LUT1 #(.INIT(2'b10)) u_bdcr1 (.I0(dcrow_pair[b][gbd]), .O(b_dcrow_1[gbd]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign b_dcrow_0[gbd] = dcrow_pair[b][gbd];
			assign b_dcrow_1[gbd] = dcrow_pair[b][gbd];
`else
			assign b_dcrow_0[gbd] = dcrow_pair[b][gbd];
			assign b_dcrow_1[gbd] = dcrow_pair[b][gbd];
`endif
		end
		for (gbd = 0; gbd < RW; gbd = gbd + 1) begin : g_b_drow
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_bdr0 (.I0(drow_pair[b][gbd]), .O(b_drow_0[gbd]));
			LUT1 #(.INIT(2'b10)) u_bdr1 (.I0(drow_pair[b][gbd]), .O(b_drow_1[gbd]));
			LUT1 #(.INIT(2'b10)) u_bdrr (.I0(drow_pair[b][gbd]), .O(b_drow_rsm[gbd]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign b_drow_0[gbd] = drow_pair[b][gbd];
			assign b_drow_1[gbd] = drow_pair[b][gbd];
			assign b_drow_rsm[gbd] = drow_pair[b][gbd];
`else
			assign b_drow_0[gbd]   = drow_pair[b][gbd];
			assign b_drow_1[gbd]   = drow_pair[b][gbd];
			assign b_drow_rsm[gbd] = drow_pair[b][gbd];
`endif
		end
		wire b_we_0 = b_sc_on_c0_we || (side_bnk[b] && col_match_q[b_half][0]);
		wire b_we_1 = b_sc_on_c0_we || (side_bnk[b] && col_match_q[b_half][1]);
		wire b_we_2 = b_sc_on_c1_we || (side_bnk[b] && col_match_q[b_half][2]);
		wire b_we_3 = b_sc_on_c1_we || (side_bnk[b] && col_match_q[b_half][3]);
		wire b_we_s0 = b_sc_on_r0_we || (side_bnk[b] && col1_match_q[b_half][0]);
		wire b_we_s1 = b_sc_on_r0_we || (side_bnk[b] && col1_match_q[b_half][1]);
		wire b_we_s2 = b_sc_on_r1_we || (side_bnk[b] && col1_match_q[b_half][2]);
		wire b_we_s3 = b_sc_on_r1_we || (side_bnk[b] && col1_match_q[b_half][3]);
		wire b_we_m4 = b_sc_on_r0_we || (side_bnk[b] && dep_q[b_half]);
		wire b_we_mz = b_sc_on_r1_we || (fl_we && fl_reg == 6'd3 && zbank == b);

		wire [RW-1:0] drow_rsm = b_drow_rsm;
		wire we_m5  = b_sc_on_r1_we || (side_bnk[b] && sm_q[b_half]);
		wire we_mr6 = b_sc_on_r1_we || (fl_mr6_en_g[b] && (zbank == b));
		wire [CAW-1:0] c_wa_w = b_sc_on_c0_sl ? b_sc_a_c0 : b_xcrow_0;
		wire [RW-1:0]  r_wa_w = b_sc_on_r_sl[0] ? b_sc_ar_0 : b_xrow_0;
		wire [RW-1:0]  z_wa_w = b_sc_on_r_sl[0] ? b_sc_ar_0 : b_zrow_0;
		wire [31:0]    d_w    = b_sc_on_c0_sl ? 32'd0 : r_x_b[32 * b +: 32];
		wire [31:0]    fd_w   = b_sc_on_r_sl[0] ? 32'd0 : fl_data;

		/* Registered LUTRAM write stage (2 copies of c_wa keep fanout <= 6 RAM32M16 each). */
		reg w_we_0_r, w_we_1_r, w_we_2_r, w_we_3_r;
		reg w_we_m4_r, w_we_mz_r, w_we_m5_r, w_we_mr6_r;
		(* shreg_extract = "no" *) reg [CAW-1:0] w_c_wa_01_r, w_c_wa_23_r;
		(* shreg_extract = "no" *) reg [RW-1:0]  w_r_wa_r, w_z_wa_r;
		(* shreg_extract = "no" *) reg [31:0]    w_d_r, w_fd_r;
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				w_we_0_r   <= 1'b0;
				w_we_1_r   <= 1'b0;
				w_we_2_r   <= 1'b0;
				w_we_3_r   <= 1'b0;
				w_we_m4_r  <= 1'b0;
				w_we_mz_r  <= 1'b0;
				w_we_m5_r  <= 1'b0;
				w_we_mr6_r <= 1'b0;
			end else begin
				w_we_0_r   <= b_we_0;
				w_we_1_r   <= b_we_1;
				w_we_2_r   <= b_we_2;
				w_we_3_r   <= b_we_3;
				w_we_m4_r  <= b_we_m4;
				w_we_mz_r  <= b_we_mz;
				w_we_m5_r  <= we_m5;
				w_we_mr6_r <= we_mr6;
			end
		end
		always @(posedge clk) begin
			w_c_wa_01_r <= c_wa_w;
			w_c_wa_23_r <= c_wa_w;
			w_r_wa_r    <= r_wa_w;
			w_z_wa_r    <= z_wa_w;
			w_d_r       <= d_w;
			w_fd_r      <= fd_w;
		end

		(* ram_style = "distributed" *) reg [3:0]  m5  [0:ROWS-1];
		(* ram_style = "distributed" *) reg [3:0]  mr6 [0:ROWS-1];
		(* ram_style = "distributed" *) reg [31:0] m0  [0:C_DEPTH-1];
		(* ram_style = "distributed" *) reg [31:0] m1  [0:C_DEPTH-1];
		(* ram_style = "distributed" *) reg [31:0] m2  [0:C_DEPTH-1];
		(* ram_style = "distributed" *) reg [31:0] m3  [0:C_DEPTH-1];
		(* ram_style = "distributed" *) reg [31:0] m4  [0:ROWS-1];
		(* ram_style = "distributed" *) reg [31:0] mz  [0:ROWS-1];
		always @(posedge clk) begin
			if (w_we_m5_r)  m5[w_r_wa_r]     <= w_d_r[3:0];
			if (w_we_mr6_r) mr6[w_z_wa_r]    <= w_fd_r[3:0];
			if (w_we_0_r)   m0[w_c_wa_01_r]  <= w_d_r;
			if (w_we_1_r)   m1[w_c_wa_01_r]  <= w_d_r;
			if (w_we_2_r)   m2[w_c_wa_23_r]  <= w_d_r;
			if (w_we_3_r)   m3[w_c_wa_23_r]  <= w_d_r;
			if (w_we_m4_r)  m4[w_r_wa_r]     <= w_d_r;
			if (w_we_mz_r)  mz[w_z_wa_r]     <= w_fd_r;
		end
		assign rsm[8 * b +: 8]         = {m5[drow_rsm], mr6[drow_rsm]};
		assign rdat[192 * b + 0   +: 32] = m0[b_dcrow_0];
		assign rdat[192 * b + 32  +: 32] = m1[b_dcrow_0];
		assign rdat[192 * b + 64  +: 32] = m2[b_dcrow_1];
		assign rdat[192 * b + 96  +: 32] = m3[b_dcrow_1];
		assign rdat[192 * b + 128 +: 32] = m4[b_drow_0];
		assign rdat[192 * b + 160 +: 32] = mz[b_drow_1];

		if (DUAL_SOURCE != 0) begin : g_ms1
			reg w_we_s0_r, w_we_s1_r, w_we_s2_r, w_we_s3_r;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					w_we_s0_r <= 1'b0;
					w_we_s1_r <= 1'b0;
					w_we_s2_r <= 1'b0;
					w_we_s3_r <= 1'b0;
				end else begin
					w_we_s0_r <= b_we_s0;
					w_we_s1_r <= b_we_s1;
					w_we_s2_r <= b_we_s2;
					w_we_s3_r <= b_we_s3;
				end
			end
			(* ram_style = "distributed" *) reg [31:0] ms1_0 [0:ROWS-1];
			(* ram_style = "distributed" *) reg [31:0] ms1_1 [0:ROWS-1];
			(* ram_style = "distributed" *) reg [31:0] ms1_2 [0:ROWS-1];
			(* ram_style = "distributed" *) reg [31:0] ms1_3 [0:ROWS-1];
			always @(posedge clk) begin
				if (w_we_s0_r) ms1_0[w_r_wa_r] <= w_d_r;
				if (w_we_s1_r) ms1_1[w_r_wa_r] <= w_d_r;
				if (w_we_s2_r) ms1_2[w_r_wa_r] <= w_d_r;
				if (w_we_s3_r) ms1_3[w_r_wa_r] <= w_d_r;
			end
			assign rdat1[128 * b + 0  +: 32] = ms1_0[b_drow_0];
			assign rdat1[128 * b + 32 +: 32] = ms1_1[b_drow_0];
			assign rdat1[128 * b + 64 +: 32] = ms1_2[b_drow_1];
			assign rdat1[128 * b + 96 +: 32] = ms1_3[b_drow_1];
		end else begin : g_no_ms1
			assign rdat1[128 * b +: 128] = 128'd0;
			wire unused_s_we = &{1'b0, b_we_s0, b_we_s1, b_we_s2, b_we_s3};
		end
		wire unused_bank_rep = &{1'b0, b_sc_on_c1_sl, b_sc_on_r_sl[3:1], b_sc_a_c1, b_sc_ar_1, b_xcrow_1, b_xrow_1, b_zrow_m6, b_zrow_1};
	end
	endgenerate

	/* The quad's lanes i = 0..3 are lanes 4 dq + i, banks (4 dq + i) mod NPHYS. */
	wire [511:0] col, col1;
	wire [127:0] dep;
	reg [7:0] ls;
	reg [15:0] smask;
	reg [3:0] zexp;
	reg [3:0] smok;
	integer i;

	genvar gi, gch;
	generate
		for (gi = 0; gi < 4; gi = gi + 1) begin : g_qmux
			wire [2:0] dq_col  = dq_rep[(8 + gi*3 + 0)*3 +: 3];
			wire [2:0] dq_col1 = dq_rep[(8 + gi*3 + 1)*3 +: 3];
			wire [2:0] dq_dep  = dq_rep[(136 + gi)*3 +: 3];
			wire [4:0] lane_col  = {dq_col,  gi[1:0]} & (NPHYS - 1);
			wire [4:0] lane_col1 = {dq_col1, gi[1:0]} & (NPHYS - 1);
			wire [4:0] lane_dep  = {dq_dep,  gi[1:0]} & (NPHYS - 1);
			wire q_ddw_ch0_lo, q_ddw_ch0_hi, q_ddw_ch1_lo, q_ddw_ch1_hi;
`ifdef SYNTH_KINTEX7
			wire [2:0] dq_qddw = dq_rep[(140 + gi)*3 +: 3];
			wire q_ddw = ddw[{dq_qddw, gi[1:0]}];
			LUT1 #(.INIT(2'b10)) u_qddw0 (.I0(q_ddw), .O(q_ddw_ch0_lo));
			LUT1 #(.INIT(2'b10)) u_qddw1 (.I0(q_ddw), .O(q_ddw_ch1_lo));
			assign q_ddw_ch0_hi = q_ddw_ch0_lo;
			assign q_ddw_ch1_hi = q_ddw_ch1_lo;
`elsif SYNTH_KINTEX_ULTRASCALE
			wire [2:0] dq_qddw = dq_rep[(140 + gi)*3 +: 3];
			wire q_ddw = ddw[{dq_qddw, gi[1:0]}];
			assign q_ddw_ch0_lo = q_ddw;
			assign q_ddw_ch0_hi = q_ddw;
			assign q_ddw_ch1_lo = q_ddw;
			assign q_ddw_ch1_hi = q_ddw;
`else
			wire [2:0] dq_qddw_00 = dq_rep[(140 + gi)*3 +: 3];
			wire [2:0] dq_qddw_01 = dq_rep[(144 + gi)*3 +: 3];
			wire [2:0] dq_qddw_10 = dq_rep[(148 + gi)*3 +: 3];
			wire [2:0] dq_qddw_11 = dq_rep[(152 + gi)*3 +: 3];
			assign q_ddw_ch0_lo = ddw[{dq_qddw_00, gi[1:0]}];
			assign q_ddw_ch0_hi = ddw[{dq_qddw_01, gi[1:0]}];
			assign q_ddw_ch1_lo = ddw[{dq_qddw_10, gi[1:0]}];
			assign q_ddw_ch1_hi = ddw[{dq_qddw_11, gi[1:0]}];
`endif


			for (gch = 0; gch < 8; gch = gch + 1) begin : g_c_sl
				wire [4:0] lane_col_ch_lo, lane_col_ch_hi;
				wire [4:0] lane_col1_ch_lo, lane_col1_ch_hi;
				genvar glb;
				for (glb = 0; glb < 5; glb = glb + 1) begin : g_lbuf
`ifdef SYNTH_KINTEX7
					LUT1 #(.INIT(2'b10)) u_lc_lo  (.I0(lane_col[glb]),  .O(lane_col_ch_lo[glb]));
					LUT1 #(.INIT(2'b10)) u_lc_hi  (.I0(lane_col[glb]),  .O(lane_col_ch_hi[glb]));
					LUT1 #(.INIT(2'b10)) u_lc1_lo (.I0(lane_col1[glb]), .O(lane_col1_ch_lo[glb]));
					LUT1 #(.INIT(2'b10)) u_lc1_hi (.I0(lane_col1[glb]), .O(lane_col1_ch_hi[glb]));
`elsif SYNTH_KINTEX_ULTRASCALE
					assign lane_col_ch_lo[glb] = lane_col[glb];
					assign lane_col_ch_hi[glb] = lane_col[glb];
					assign lane_col1_ch_lo[glb] = lane_col1[glb];
					assign lane_col1_ch_hi[glb] = lane_col1[glb];
`else
					wire [2:0] dq_col_lo  = dq_rep[(8 + gi*16 + gch*2 + 0)*3 +: 3];
					wire [2:0] dq_col_hi  = dq_rep[(8 + gi*16 + gch*2 + 1)*3 +: 3];
					wire [2:0] dq_col1_lo = dq_rep[(72 + gi*16 + gch*2 + 0)*3 +: 3];
					wire [2:0] dq_col1_hi = dq_rep[(72 + gi*16 + gch*2 + 1)*3 +: 3];
					wire [4:0] l_c_lo  = {dq_col_lo,  gi[1:0]} & (NPHYS - 1);
					wire [4:0] l_c_hi  = {dq_col_hi,  gi[1:0]} & (NPHYS - 1);
					wire [4:0] l_c1_lo = {dq_col1_lo, gi[1:0]} & (NPHYS - 1);
					wire [4:0] l_c1_hi = {dq_col1_hi, gi[1:0]} & (NPHYS - 1);
					assign lane_col_ch_lo[glb]  = l_c_lo[glb];
					assign lane_col_ch_hi[glb]  = l_c_hi[glb];
					assign lane_col1_ch_lo[glb] = l_c1_lo[glb];
					assign lane_col1_ch_hi[glb] = l_c1_hi[glb];
`endif
				end
				reg [7:0] col_lo_r, col_hi_r;
				integer k_col;
				always @(*) begin
					col_lo_r = 8'd0;
					col_hi_r = 8'd0;
					for (k_col = 0; k_col < NPHYS; k_col = k_col + 1) begin
						if (lane_col_ch_lo == k_col[4:0])
							col_lo_r = rdat[k_col * 192 + gch * 16 +: 8];
						if (lane_col_ch_hi == k_col[4:0])
							col_hi_r = rdat[k_col * 192 + gch * 16 + 8 +: 8];
					end
				end
				assign col[128 * gi + gch * 16 +: 8]     = col_lo_r;
				assign col[128 * gi + gch * 16 + 8 +: 8] = col_hi_r;
				if (DUAL_SOURCE != 0) begin : g_col1_mux
					reg [7:0] col1_lo_r, col1_hi_r;
					integer k_col1;
					always @(*) begin
						col1_lo_r = 8'd0;
						col1_hi_r = 8'd0;
						for (k_col1 = 0; k_col1 < NPHYS; k_col1 = k_col1 + 1) begin
							if (lane_col1_ch_lo == k_col1[4:0])
								col1_lo_r = rdat1[k_col1 * 128 + gch * 16 +: 8];
							if (lane_col1_ch_hi == k_col1[4:0])
								col1_hi_r = rdat1[k_col1 * 128 + gch * 16 + 8 +: 8];
						end
					end
					assign col1[128 * gi + gch * 16 +: 8]     = col1_lo_r;
					assign col1[128 * gi + gch * 16 + 8 +: 8] = col1_hi_r;
				end else begin : g_no_col1_mux
					assign col1[128 * gi + gch * 16 +: 16] = 16'd0;
				end
			end
			for (gch = 0; gch < 2; gch = gch + 1) begin : g_d_sl
				wire [4:0] lane_dep_m4_lo, lane_dep_m4_hi;
				wire [4:0] lane_dep_mz_lo, lane_dep_mz_hi;
				genvar gdb;
				for (gdb = 0; gdb < 5; gdb = gdb + 1) begin : g_dbuf
`ifdef SYNTH_KINTEX7
					LUT1 #(.INIT(2'b10)) u_dm4l (.I0(lane_dep[gdb]), .O(lane_dep_m4_lo[gdb]));
					LUT1 #(.INIT(2'b10)) u_dm4h (.I0(lane_dep[gdb]), .O(lane_dep_m4_hi[gdb]));
					LUT1 #(.INIT(2'b10)) u_dmzl (.I0(lane_dep[gdb]), .O(lane_dep_mz_lo[gdb]));
					LUT1 #(.INIT(2'b10)) u_dmzh (.I0(lane_dep[gdb]), .O(lane_dep_mz_hi[gdb]));
`elsif SYNTH_KINTEX_ULTRASCALE
					assign lane_dep_m4_lo[gdb] = lane_dep[gdb];
					assign lane_dep_m4_hi[gdb] = lane_dep[gdb];
					assign lane_dep_mz_lo[gdb] = lane_dep[gdb];
					assign lane_dep_mz_hi[gdb] = lane_dep[gdb];
`else
					assign lane_dep_m4_lo[gdb] = lane_dep[gdb];
					assign lane_dep_m4_hi[gdb] = lane_dep[gdb];
					assign lane_dep_mz_lo[gdb] = lane_dep[gdb];
					assign lane_dep_mz_hi[gdb] = lane_dep[gdb];
`endif
				end
				reg [7:0] w_m4_lo, w_m4_hi, w_mz_lo, w_mz_hi;
				integer k_dep;
				always @(*) begin
					w_m4_lo = 8'd0;
					w_m4_hi = 8'd0;
					w_mz_lo = 8'd0;
					w_mz_hi = 8'd0;
					for (k_dep = 0; k_dep < NPHYS; k_dep = k_dep + 1) begin
						if (lane_dep_m4_lo == k_dep[4:0])
							w_m4_lo = rdat[k_dep * 192 + (8 + gch) * 16 +: 8];
						if (lane_dep_m4_hi == k_dep[4:0])
							w_m4_hi = rdat[k_dep * 192 + (8 + gch) * 16 + 8 +: 8];
						if (lane_dep_mz_lo == k_dep[4:0])
							w_mz_lo = rdat[k_dep * 192 + (10 + gch) * 16 +: 8];
						if (lane_dep_mz_hi == k_dep[4:0])
							w_mz_hi = rdat[k_dep * 192 + (10 + gch) * 16 + 8 +: 8];
					end
				end
				wire q_ddw_cur_lo = (gch == 0) ? q_ddw_ch0_lo : q_ddw_ch1_lo;
				wire q_ddw_cur_hi = (gch == 0) ? q_ddw_ch0_hi : q_ddw_ch1_hi;
				assign dep[32 * gi + gch * 16 +: 8]      = q_ddw_cur_lo ? w_m4_lo : w_mz_lo;
				assign dep[32 * gi + gch * 16 + 8 +: 8]  = q_ddw_cur_hi ? w_m4_hi : w_mz_hi;
			end
		end
	endgenerate

	wire [4:0] dl0_rsm_a, dl0_rsm_b;
`ifdef SYNTH_KINTEX7
	genvar gdrb;
	generate
		for (gdrb = 0; gdrb < 5; gdrb = gdrb + 1) begin : g_dl0rsm_buf
			LUT1 #(.INIT(2'b10)) u_drsma (.I0(dl0_rsm[gdrb]), .O(dl0_rsm_a[gdrb]));
			LUT1 #(.INIT(2'b10)) u_drsmb (.I0(dl0_rsm[gdrb]), .O(dl0_rsm_b[gdrb]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar gdrb;
	generate
		for (gdrb = 0; gdrb < 5; gdrb = gdrb + 1) begin : g_dl0rsm_buf
			assign dl0_rsm_a[gdrb] = dl0_rsm[gdrb];
			assign dl0_rsm_b[gdrb] = dl0_rsm[gdrb];
		end
	endgenerate
`else
	assign dl0_rsm_a = dl0_rsm;
	assign dl0_rsm_b = dl0_rsm;
	wire [16*5-1:0] dl0_rsm_s;
	wire [4*5-1:0] dl0_zsm_ddw, dl0_zsm_dr6, dl0_zsm_dsm;
	genvar gdr_s;
	generate
		for (gdr_s = 0; gdr_s < 16; gdr_s = gdr_s + 1) begin : g_dl0rsm_asic
			assign dl0_rsm_s[gdr_s*5 +: 5] = dl0_rsm;
		end
		for (gdr_s = 0; gdr_s < 4; gdr_s = gdr_s + 1) begin : g_dl0zsm_asic
			wire [2:0] dq_z_ddw = dq_rep[5*3 +: 3];
			wire [2:0] dq_z_dr6 = dq_rep[5*3 +: 3];
			wire [2:0] dq_z_dsm = dq_rep[5*3 +: 3];
			assign dl0_zsm_ddw[gdr_s*5 +: 5] = {dq_z_ddw, 2'b00};
			assign dl0_zsm_dr6[gdr_s*5 +: 5] = {dq_z_dr6, 2'b00};
			assign dl0_zsm_dsm[gdr_s*5 +: 5] = {dq_z_dsm, 2'b00};
		end
	endgenerate
	wire unused_dl0_rsm_ab = &{1'b0, dl0_rsm_a, dl0_rsm_b};
`endif
	always @(*) begin
		ls = 8'd0;
		for (i = 0; i < 4; i = i + 1) begin
`ifdef SYNTH_KINTEX7
			ls = rsm[8 * (({27'd0, (i < 2) ? dl0_rsm_a : dl0_rsm_b} + i) % NPHYS) +: 8];
			zexp[i] = ddw[((i < 2) ? dl0_zsm_0 : dl0_zsm_1) + i[4:0]];
`ifdef MUT_SMASK_AND
			smask[4 * i +: 4] = (dr6[((i < 2) ? dl0_zsm_0 : dl0_zsm_1) + i[4:0]] ? ls[3:0] : 4'hF) &
				(dsm[((i < 2) ? dl0_zsm_0 : dl0_zsm_1) + i[4:0]] ? ls[7:4] & ls[3:0] : 4'hF);
`else
			smask[4 * i +: 4] = (dr6[((i < 2) ? dl0_zsm_0 : dl0_zsm_1) + i[4:0]] ? ls[3:0] : 4'hF) &
				(dsm[((i < 2) ? dl0_zsm_0 : dl0_zsm_1) + i[4:0]] ? ls[7:4] : 4'hF);
`endif
`elsif SYNTH_KINTEX_ULTRASCALE
			ls = rsm[8 * (({27'd0, (i < 2) ? dl0_rsm_a : dl0_rsm_b} + i) % NPHYS) +: 8];
			zexp[i] = ddw[((i < 2) ? dl0_zsm_0 : dl0_zsm_1) + i[4:0]];
`ifdef MUT_SMASK_AND
			smask[4 * i +: 4] = (dr6[((i < 2) ? dl0_zsm_0 : dl0_zsm_1) + i[4:0]] ? ls[3:0] : 4'hF) &
				(dsm[((i < 2) ? dl0_zsm_0 : dl0_zsm_1) + i[4:0]] ? ls[7:4] & ls[3:0] : 4'hF);
`else
			smask[4 * i +: 4] = (dr6[((i < 2) ? dl0_zsm_0 : dl0_zsm_1) + i[4:0]] ? ls[3:0] : 4'hF) &
				(dsm[((i < 2) ? dl0_zsm_0 : dl0_zsm_1) + i[4:0]] ? ls[7:4] : 4'hF);
`endif
`else
			ls[1:0] = rsm[8 * (({27'd0, dl0_rsm_s[(i*4 + 0)*5 +: 5]} + i) % NPHYS) + 0 +: 2];
			ls[3:2] = rsm[8 * (({27'd0, dl0_rsm_s[(i*4 + 1)*5 +: 5]} + i) % NPHYS) + 2 +: 2];
			ls[5:4] = rsm[8 * (({27'd0, dl0_rsm_s[(i*4 + 2)*5 +: 5]} + i) % NPHYS) + 4 +: 2];
			ls[7:6] = rsm[8 * (({27'd0, dl0_rsm_s[(i*4 + 3)*5 +: 5]} + i) % NPHYS) + 6 +: 2];
			zexp[i] = ddw[dl0_zsm_ddw[i*5 +: 5] + i[4:0]];
`ifdef MUT_SMASK_AND
			smask[4 * i +: 4] = (dr6[dl0_zsm_dr6[i*5 +: 5] + i[4:0]] ? ls[3:0] : 4'hF) &
				(dsm[dl0_zsm_dsm[i*5 +: 5] + i[4:0]] ? ls[7:4] & ls[3:0] : 4'hF);
`else
			smask[4 * i +: 4] = (dr6[dl0_zsm_dr6[i*5 +: 5] + i[4:0]] ? ls[3:0] : 4'hF) &
				(dsm[dl0_zsm_dsm[i*5 +: 5] + i[4:0]] ? ls[7:4] : 4'hF);
`endif
`endif
			smok[i] = smask[4 * i +: 4] != 4'd0;
		end
	end

	wire [127:0] dsv_mux;
	genvar gds;
	generate
		for (gds = 0; gds < 8; gds = gds + 1) begin : g_dsv_sl
`ifdef SYNTH_KINTEX7
			wire [WARP_W-1:0] dw_sl_lo, dw_sl_hi;
			genvar gwb;
			for (gwb = 0; gwb < WARP_W; gwb = gwb + 1) begin : g_dw_buf
				LUT1 #(.INIT(2'b10)) u_dw_lo (.I0(dwarp_rep[(27 + gds)*WARP_W + gwb]), .O(dw_sl_lo[gwb]));
				LUT1 #(.INIT(2'b10)) u_dw_hi (.I0(dwarp_rep[(27 + gds)*WARP_W + gwb]), .O(dw_sl_hi[gwb]));
			end
			assign dsv_mux[gds * 16 +: 8]     = dsv[{dw_sl_lo, gds[2:0], 4'd0} +: 8];
			assign dsv_mux[gds * 16 + 8 +: 8] = dsv[{dw_sl_hi, gds[2:0], 4'd8} +: 8];
`elsif SYNTH_KINTEX_ULTRASCALE
			wire [WARP_W-1:0] dw_sl_lo, dw_sl_hi;
			genvar gwb;
			for (gwb = 0; gwb < WARP_W; gwb = gwb + 1) begin : g_dw_buf
				assign dw_sl_lo[gwb] = dwarp_rep[(27 + gds)*WARP_W + gwb];
				assign dw_sl_hi[gwb] = dwarp_rep[(27 + gds)*WARP_W + gwb];
			end
			assign dsv_mux[gds * 16 +: 8]     = dsv[{dw_sl_lo, gds[2:0], 4'd0} +: 8];
			assign dsv_mux[gds * 16 + 8 +: 8] = dsv[{dw_sl_hi, gds[2:0], 4'd8} +: 8];
`else
			genvar gc, gwb;
			for (gc = 0; gc < 8; gc = gc + 1) begin : g_dsv_c
				localparam integer DSV_E = gds * 8 + gc;
				wire dsv_ep = (DSV_E < 16) ? 1'b1 :
				              (DSV_E < 32) ? 1'b1 :
				              (DSV_E < 48) ? 1'b1 :
				                             1'b1;
				wire [WARP_W-1:0] dw_sl_c;
				for (gwb = 0; gwb < WARP_W; gwb = gwb + 1) begin : g_dw_buf
					assign dw_sl_c[gwb] = dwarp_rep[(27 + gds)*WARP_W + gwb] && dsv_ep;
				end
				assign dsv_mux[gds * 16 + gc * 2 +: 2] = dsv[{dw_sl_c, gds[2:0], gc[2:0], 1'b0} +: 2];
			end
			wire unused_dsv_e3 = &{1'b0};
`endif
		end
	endgenerate

	assign x_ready = 1'b1;

	/* Shared floor(fl_data) converter for quad x/y coordinates and LUTRAM storage. */
	wire [3:0]  fx_sh_raw;
	wire [15:0] fx_m;
	wire        fx_bo_unused;
	am_sub #(.W(4)) u_fx_sh (.a(4'd14), .b(fl_data[26:23]), .bi(1'b0), .d(fx_sh_raw), .bo(fx_bo_unused));
	am_shift #(.W(16), .SW(4), .DIR(1)) u_fx_m (.a({1'b1, fl_data[22:8]}), .amt(fx_sh_raw), .left(1'b0), .arith(1'b0), .y(fx_m));
	wire [15:0] w_fx_floor =
		(fl_data[31] || fl_data[30:23] < 8'd127) ? 16'd0 :
		(fl_data[30:23] > 8'd142) ? 16'hFFFF : fx_m;

	localparam integer Q_DEPTH = NWARPS * 8;
	localparam integer Q_AW    = WARP_W + 3;
	(* ram_style = "distributed" *) reg [15:0] qx_mem [0:Q_DEPTH-1];
	(* ram_style = "distributed" *) reg [15:0] qy_mem [0:Q_DEPTH-1];
	wire qx_we = fl_we && (fl_lane[1:0] == 2'd0) && (fl_reg == 6'd4);
	wire qy_we = fl_we && (fl_lane[1:0] == 2'd0) && (fl_reg == 6'd5);
	wire [Q_AW-1:0] q_wa   = {fl_slot_top, fl_lane[4:2]};
	wire [Q_AW-1:0] q_ra_x = {dwarp_rep[35*WARP_W +: WARP_W], dq_rep[5*3 +: 3]};
	wire [Q_AW-1:0] q_ra_y = {dwarp_rep[39*WARP_W +: WARP_W], dq_rep[6*3 +: 3]};
	always @(posedge clk) begin
		if (qx_we) qx_mem[q_wa] <= w_fx_floor;
		if (qy_we) qy_mem[q_wa] <= w_fx_floor;
	end
	wire [15:0] qx_out = qx_mem[q_ra_x];
	wire [15:0] qy_out = qy_mem[q_ra_y];
	assign ex_xy = {qy_out, qx_out};
	assign ex_mask = dxp[dl0 +: 4] & smok;
	wire [2:0] drt_ex;
`ifdef SYNTH_KINTEX7
	genvar gdx;
	generate
		for (gdx = 0; gdx < 3; gdx = gdx + 1) begin : g_drtex
			LUT1 #(.INIT(2'b10)) u_drte (.I0(drt[gdx]), .O(drt_ex[gdx]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar gdx;
	generate
		for (gdx = 0; gdx < 3; gdx = gdx + 1) begin : g_drtex
			assign drt_ex[gdx] = drt[gdx];
		end
	endgenerate
`else
	assign drt_ex = drt;
`endif
`ifdef MUT_EXP_FRONT
	assign ex_aux = {w_layer[dw_rtw], drt_ex, dlastb, dfirst, dnocol, 1'b1, dsv_mux,
		zexp & dxp[dl0 +: 4], smask};
`else
	assign ex_aux = {w_layer[dw_rtw], drt_ex, dlastb, dfirst, dnocol, fr[dw_rtw], dsv_mux,
		zexp & dxp[dl0 +: 4], smask};
`endif
	assign ex_color = col;
	assign ex_color1 = col1;
	assign ex_has_src1 = (DUAL_SOURCE != 0) ? has_src1_w[dw_rtw] : 1'b0;
	assign ex_depth = dep;

	localparam integer NG_FL = (NWARPS + 3) / 4;
	wire [4:0] fl_lane_q [0:NG_FL-1];
	genvar gw, gq, gflq, gflqn;
	generate
		for (gflq = 0; gflq < NG_FL; gflq = gflq + 1) begin : g_fl_lane_q
			for (gflqn = 0; gflqn < 5; gflqn = gflqn + 1) begin : g_fl_lane_qb
`ifdef SYNTH_KINTEX7
				LUT1 #(.INIT(2'b10)) u_flq (.I0(fl_lane[gflqn]), .O(fl_lane_q[gflq][gflqn]));
`elsif SYNTH_KINTEX_ULTRASCALE
				assign fl_lane_q[gflq][gflqn] = fl_lane[gflqn];
`else
				assign fl_lane_q[gflq][gflqn] = fl_lane[gflqn];
`endif
			end
		end
		for (gw = 0; gw < NWARPS; gw = gw + 1) begin : g_w_ctrl
			wire [4:0] fl_lane_g = fl_lane_q[gw / 4];
			wire rst_w = !rst_n;
			wire [4:0] w_fl_lane_h0 = fl_lane_g;
			wire [4:0] w_fl_lane_h1 = fl_lane_g;
			wire fl_slot_gw0 = (fl_slot == gw[WARP_W-1:0]);
			wire fl_slot_gw1 = (fl_slot == gw[WARP_W-1:0]);
			wire fl_go_gw0   = fl_go;
			wire fl_go_gw1   = fl_go;

			wire w_dsv_en = fl_pw_we && (fl_pw_addr[11:2] == 10'h3FE) && fl_slot_gw0;
			wire w_warp_hit = (x_warp_ctrl == gw[WARP_W-1:0]);
			wire w_ex_op_w  = ex_op && w_warp_hit;
			wire w_ex_dep_w = ex_dep && w_warp_hit;
			wire w_ex_sm_w  = ex_sm && w_warp_hit;

			for (gq = 0; gq < 2; gq = gq + 1) begin : g_wh
				wire [4:0] wh_lane = (gq == 0) ? w_fl_lane_h0 : w_fl_lane_h1;
				wire fl_slot_gq = (gq == 0) ? fl_slot_gw0 : fl_slot_gw1;
				wire fl_go_gq   = (gq == 0) ? fl_go_gw0   : fl_go_gw1;
				wire xr_clr_wh  = xr_valid && (xr_warp == gw[WARP_W-1:0]);
				wire cov_we_s   = fl_go_gq && fl_slot_gq;
				wire xp_clr_s   = fl_go_gq && fl_slot_gq;
				wire dw_clr_s   = fl_go_gq && fl_slot_gq;
				wire smw_clr_s  = fl_go_gq && fl_slot_gq;
				wire w_r6_we_s  = fl_we && (fl_reg == 6'd6) && fl_slot_gq && (wh_lane[4] == gq[0]);
				reg [15:0] r6w_sl, cov_sl, xp_sl, dw_sl, smw_sl;
				wire [15:0] side_w_sl = side_w[gq*16 +: 16];
				wire [15:0] r6_set_oh = 16'd1 << wh_lane[3:0];
				always @(posedge clk or posedge rst_w) begin
					if (rst_w) begin
						r6w_sl <= 16'd0;
						xp_sl  <= 16'd0;
						dw_sl  <= 16'd0;
						smw_sl <= 16'd0;
					end else begin
						if (xr_clr_wh)
							r6w_sl <= 16'd0;
						else if (w_r6_we_s)
							r6w_sl <= r6w_sl | r6_set_oh;
						if (xp_clr_s)
							xp_sl <= 16'd0;
						else if (w_ex_op_w)
							xp_sl <= xp_sl | side_w_sl;
						if (dw_clr_s)
							dw_sl <= 16'd0;
						else if (w_ex_dep_w)
							dw_sl <= dw_sl | side_w_sl;
						if (smw_clr_s)
							smw_sl <= 16'd0;
						else if (w_ex_sm_w)
							smw_sl <= smw_sl | side_w_sl;
					end
				end
				always @(posedge clk) begin
					if (cov_we_s)
						cov_sl <= fl_info[gq*16 +: 16];
				end
				assign r6w[gw*32 + gq*16 +: 16] = r6w_sl;
				assign cov[gw*32 + gq*16 +: 16] = cov_sl;
				assign xp[gw*32 + gq*16 +: 16]  = xp_sl;
				assign dw[gw*32 + gq*16 +: 16]  = dw_sl;
				assign smw[gw*32 + gq*16 +: 16] = smw_sl;
			end
			for (gq = 0; gq < 8; gq = gq + 1) begin : g_wq
				wire xr_clr_wq = xr_valid && (xr_warp == gw[WARP_W-1:0]);
`ifdef CFG_HAS_STG
				wire dsv_we_s  = w_dsv_en && fl_pw_wmask[gq[2:1]];
`else
				wire dsv_we_s  = w_dsv_en && (fl_pw_addr[1:0] == gq[2:1]);
`endif
				reg [15:0] dsv_sl;
				always @(posedge clk) begin
					if (rst_w || xr_clr_wq)
						dsv_sl <= 16'd0;
					else if (dsv_we_s)
`ifdef CFG_HAS_STG
						dsv_sl <= fl_pw_data[(gq[2:1] * 32) + (gq[0] * 16) +: 16];
`else
						dsv_sl <= fl_pw_data[(gq[0] * 16) +: 16];
`endif
				end
				assign dsv[gw*128 + gq*16 +: 16] = dsv_sl;
			end
		end
	endgenerate

	wire side_any = (side_cmp != {NPHYS{1'b0}});
	wire side_any_rtw0, side_any_rtw1, side_any_has1;
	wire ex_col_w0, ex_col_w1;
	wire [WARP_W-1:0] x_warp_rtw_g [0:7];
	wire [WARP_W-1:0] x_warp_rtw_b;
	wire fl_go_fr, fl_go_has1;
	wire [2:0] tk_rtw_g [0:NWARPS-1];
`ifdef SYNTH_KINTEX7
	LUT1 #(.INIT(2'b10)) u_sart0 (.I0(side_any), .O(side_any_rtw0));
	LUT1 #(.INIT(2'b10)) u_sart1 (.I0(side_any), .O(side_any_rtw1));
	LUT1 #(.INIT(2'b10)) u_sahas (.I0(side_any), .O(side_any_has1));
	LUT1 #(.INIT(2'b10)) u_excw0 (.I0(ex_col),   .O(ex_col_w0));
	LUT1 #(.INIT(2'b10)) u_excw1 (.I0(ex_col),   .O(ex_col_w1));
	LUT1 #(.INIT(2'b10)) u_fgfr  (.I0(fl_go),    .O(fl_go_fr));
	LUT1 #(.INIT(2'b10)) u_fgh1  (.I0(fl_go),    .O(fl_go_has1));
	genvar gxwr, gxwg;
	generate
		for (gxwg = 0; gxwg < NWARPS; gxwg = gxwg + 1) begin : g_tkrtw_g
			for (gxwr = 0; gxwr < 3; gxwr = gxwr + 1) begin : g_tkrtw_b
				LUT1 #(.INIT(2'b10)) u_tkrg (.I0(tk_rtw[gxwr]), .O(tk_rtw_g[gxwg][gxwr]));
			end
		end
		for (gxwg = 0; gxwg < 8; gxwg = gxwg + 1) begin : g_xwrtw_g
			for (gxwr = 0; gxwr < WARP_W; gxwr = gxwr + 1) begin : g_xwrtw_b
				LUT1 #(.INIT(2'b10)) u_xwra (.I0(x_warp_rtw[gxwr]), .O(x_warp_rtw_g[gxwg][gxwr]));
			end
		end
		for (gxwr = 0; gxwr < WARP_W; gxwr = gxwr + 1) begin : g_xwrtw_ab
			LUT1 #(.INIT(2'b10)) u_xwrb (.I0(x_warp_rtw[gxwr]), .O(x_warp_rtw_b[gxwr]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	assign side_any_rtw0 = side_any;
	assign side_any_rtw1 = side_any;
	assign side_any_has1 = side_any;
	assign ex_col_w0 = ex_col;
	assign ex_col_w1 = ex_col;
	assign fl_go_fr = fl_go;
	assign fl_go_has1 = fl_go;
	genvar gxwr, gxwg;
	generate
		for (gxwg = 0; gxwg < NWARPS; gxwg = gxwg + 1) begin : g_tkrtw_g
			for (gxwr = 0; gxwr < 3; gxwr = gxwr + 1) begin : g_tkrtw_b
				assign tk_rtw_g[gxwg][gxwr] = tk_rtw[gxwr];
			end
		end
		for (gxwg = 0; gxwg < 8; gxwg = gxwg + 1) begin : g_xwrtw_g
			for (gxwr = 0; gxwr < WARP_W; gxwr = gxwr + 1) begin : g_xwrtw_b
				assign x_warp_rtw_g[gxwg][gxwr] = x_warp_rtw[gxwr];
			end
		end
		for (gxwr = 0; gxwr < WARP_W; gxwr = gxwr + 1) begin : g_xwrtw_ab
			assign x_warp_rtw_b[gxwr] = x_warp_rtw[gxwr];
		end
	endgenerate
`else
	assign side_any_rtw0 = side_any;
	assign side_any_rtw1 = side_any;
	assign side_any_has1 = side_any;
	assign ex_col_w0     = ex_col;
	assign ex_col_w1     = ex_col;
	assign fl_go_fr      = fl_go;
	assign fl_go_has1    = fl_go;
	genvar gxwg;
	generate
		for (gxwg = 0; gxwg < NWARPS; gxwg = gxwg + 1) begin : g_tkrtw_g
			assign tk_rtw_g[gxwg] = tk_rtw;
		end
		for (gxwg = 0; gxwg < 8; gxwg = gxwg + 1) begin : g_xwrtw_g
			assign x_warp_rtw_g[gxwg] = x_warp_rtw;
		end
	endgenerate
	assign x_warp_rtw_b  = x_warp_rtw;
`endif


	assign rst_p = !rst_n;
	genvar grtw;
	generate
		for (grtw = 0; grtw < NWARPS; grtw = grtw + 1) begin : g_rtw_w
			wire [WARP_W-1:0] xwr_s = x_warp_rtw_g[grtw / 2];
			wire [2:0] tk_rtw_s = tk_rtw_g[grtw];
			wire [7:0] tk_rtw_oh = {
				(tk_rtw_s == 3'd7), (tk_rtw_s == 3'd6), (tk_rtw_s == 3'd5), (tk_rtw_s == 3'd4),
				(tk_rtw_s == 3'd3), (tk_rtw_s == 3'd2), (tk_rtw_s == 3'd1), (tk_rtw_s == 3'd0)
			};
			wire rtw_set = (xwr_s[WARP_W-1] ? ex_col_w1 : ex_col_w0) &&
				(xwr_s[WARP_W-1] ? side_any_rtw1 : side_any_rtw0) && (xwr_s == grtw[WARP_W-1:0]);
			wire fl_clr_rtw = fl_go_fr && (fl_slot_top == grtw[WARP_W-1:0]);
			wire [7:0] rtw_next = fl_clr_rtw
				? (rtw_set ? tk_rtw_oh : 8'd0)
				: (rtw[grtw*8 +: 8] | tk_rtw_oh);
			wire rfl_lo_nz = |rtw_next[3:0];
			wire rfl_hi_nz = |rtw_next[7:4];
			wire [1:0] rfl_lo_i = rtw_next[0] ? 2'd0 : rtw_next[1] ? 2'd1 : rtw_next[2] ? 2'd2 : 2'd3;
			wire [1:0] rfl_hi_i = rtw_next[4] ? 2'd0 : rtw_next[5] ? 2'd1 : rtw_next[6] ? 2'd2 : 2'd3;
			wire [2:0] rtw_fl_next = rfl_lo_nz ? {1'b0, rfl_lo_i} : (rfl_hi_nz ? {1'b1, rfl_hi_i} : 3'd0);
			wire ramo_gt1_lo = (rtw_next[3] & rtw_next[2]) | (rtw_next[1] & rtw_next[0]) | ((rtw_next[3] | rtw_next[2]) & (rtw_next[1] | rtw_next[0]));
			wire ramo_gt1_hi = (rtw_next[7] & rtw_next[6]) | (rtw_next[5] & rtw_next[4]) | ((rtw_next[7] | rtw_next[6]) & (rtw_next[5] | rtw_next[4]));
			wire rtw_amo_next = !(ramo_gt1_lo || ramo_gt1_hi || (rfl_lo_nz && rfl_hi_nz));
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					fr[grtw] <= 1'b0;
					w_layer[grtw] <= 12'd0;
					rtw[grtw*8 +: 8] <= 8'd0;
					rtw_fl_r[grtw*3 +: 3] <= 3'd0;
					rtw_amo_r[grtw] <= 1'b1;
				end else begin
					if (fl_clr_rtw) begin
						fr[grtw] <= fl_info[48];
						w_layer[grtw] <= fl_info[60:49];
					end
					if (fl_clr_rtw || rtw_set) begin
						rtw[grtw*8 +: 8] <= rtw_next;
						rtw_fl_r[grtw*3 +: 3] <= rtw_fl_next;
						rtw_amo_r[grtw] <= rtw_amo_next;
					end
				end
			end
		end
	endgenerate

	generate
		if (DUAL_SOURCE != 0) begin : g_has_src1_reg
			reg [NWARPS-1:0] has_src1_r;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					has_src1_r <= {NWARPS{1'b0}};
				end else begin
					if (fl_go_has1)
						has_src1_r[fl_slot_top] <= 1'b0;
					if (ex_col1 && side_any_has1)
						has_src1_r[x_warp_rtw_b] <= 1'b1;
				end
			end
			assign has_src1_w = has_src1_r;
		end else begin : g_no_has_src1_reg
			assign has_src1_w = {NWARPS{1'b0}};
		end
	endgenerate

	/* ---- Unified Meshlet Primitive Export Sequencer */
	wire ex_mesh = !sess_abort && r_ex_mesh;
	assign exp_busy = ex_valid || mesh_busy;
	wire [7:0] mesh_k_prim = r_x_b[7:0];
	wire [7:0] mesh_k_vert = r_x_b[15:8];
	wire [9:0] mesh_pb_10 = 10'd512;
	wire [LDS_AW-1:0] mesh_k_pbase = mesh_pb_10[LDS_AW > 10 ? 9 : LDS_AW-1 : 0];

	wire mesh_done_unused;

	wire [9:0] mesh_vb_10 = 10'd256;
	wire [LDS_AW-1:0] mesh_k_vbase = mesh_vb_10[LDS_AW > 10 ? 9 : LDS_AW-1 : 0];

	generate
	if (HAS_MESH != 0) begin : g_mesh
		atg_su_exp_mesh #(.AW(LDS_AW), .DATA_W(32)) u_mesh (
			.clk(clk), .rst_n(rst_n),
			.kick_valid(ex_mesh),
			.kick_mesh_id(r_x_info[15:0]),
			.kick_prim_count(mesh_k_prim),
			.kick_vert_count(mesh_k_vert),
			.kick_prim_base(mesh_k_pbase),
			.kick_pos_base({LDS_AW{1'b0}}),
			.kick_var_base(mesh_k_vbase),
			.busy(mesh_busy),
			.done(mesh_done_unused),
			.lds_rd_en(mesh_lds_rd_en),
			.lds_rd_addr(mesh_lds_rd_addr),
			.lds_rd_data(mesh_lds_rd_data),
			.mesh_valid(mesh_valid),
			.mesh_ready(mesh_ready),
			.mesh_tri(mesh_tri),
			.mesh_last(mesh_last),
			.mesh_id(mesh_id)
		);
	end else begin : g_no_mesh
		assign mesh_busy = 1'b0;
		assign mesh_done_unused = 1'b0;
		assign mesh_lds_rd_en = 1'b0;
		assign mesh_lds_rd_addr = {LDS_AW{1'b0}};
		assign mesh_valid = 1'b0;
		assign mesh_tri = 702'd0;
		assign mesh_last = 1'b0;
		assign mesh_id = 16'd0;
		wire unused_no_mesh = &{1'b0, ex_mesh, mesh_k_prim, mesh_k_vert, mesh_k_pbase,
			mesh_k_vbase, mesh_ready, mesh_lds_rd_data};
	end
	endgenerate

`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
	wire unused_exp_asic = &{1'b0, dl0_zsm_0, dl0_zsm_1, dq_dl_zsm_0, dq_dl_zsm_1};
`endif
	wire unused_ok = &{1'b0, x_last, x_sbe, x_pc, x_a, x_c, x_mask[NPHYS-1:0], x_info[31:18],
		x_uop, fl_info[95:61], fl_data[7:0], fx_bo_unused, tgt, xrow, lane0, zrow, drow, fq, dqs, mesh_done_unused,
		mesh_pb_10, mesh_vb_10, dwarp, dq, dcrow, dq_rep, dwarp_rep, fl_slot_gw_in};
endmodule

module atg_su_exp_ch_mux #(
	parameter NPHYS = 8,
	parameter CH_W = 192,
	parameter HI = 0,
	parameter integer CH_IDX = 0
) (
	input wire [NPHYS*CH_W-1:0] all_rdat,
	input wire [4:0] l_idx,
	output reg [7:0] byte_out
);
	localparam OFF = CH_IDX * 16 + (HI ? 8 : 0);
	integer k;
	always @(*) begin
		byte_out = 8'd0;
		for (k = 0; k < NPHYS; k = k + 1) begin
			if (l_idx[4:0] == k[4:0])
				byte_out = all_rdat[k * CH_W + OFF +: 8];
		end
	end
endmodule

`default_nettype wire
