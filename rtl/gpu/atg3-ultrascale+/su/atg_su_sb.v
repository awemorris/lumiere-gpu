/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_sb: The issue stage with the per-warp scoreboard (design
 * §3.1.1): checks the operand ranges of an instruction against the warp's
 * outstanding long operations, the wait counters and write-back
 * stalls; issues to atg_su_opd with an entry, or replays.
 *
 * u_* (one instruction at a time, from atg_su_dec) ends in one of:
 *   - issue (i_valid && i_ready): fb kind 0, or 1 for a branch/end/bar;
 *   - replay (fb kind 2, no issue): a long hazard (an operand range meets a
 *     scoreboard entry), no free entry, a counter not low enough for
 *     wait/fence/end; atg_su_sched fetches the pc again after wake;
 *   - consumed without issue: nop, a satisfied wait (fb 0), ILL (fault, fb 1);
 *   - hold (u_ready 0): wb_stall, atg_su_opd busy, or the short interlock.
 * The short interlock: the results of classes a and f come SHORT_LAT
 * cycles after their group is on the bus, without bypass.  Issued
 * instructions are kept in order until their last group leaves atg_su_opd
 * (x_end); a short writer then counts down SHORT_LAT+1 cycles.  A reader
 * of its rd waits while the instruction is still before the bus or the
 * count is above G+1 (G = 32/NPHYS groups); a long writer of the same rd
 * waits until the count ends (its result could overtake).
 * A release and an allocation of the same entry in one cycle: the release
 * first.  wake[w] pulses on every release of warp w.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_sb #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter NREGS = 64,	/* GPRs per thread: 32 or 64 (r0..r62 at most; 63 is rq) */
	parameter SB_ENTRIES = 4,	/* Scoreboard entries per warp (KC705 8) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
	parameter SHORT_LAT = 6,	/* Cycles from x_valid to the short result */
	parameter BYPASS = 0,	/* Short interlock bypass support (0: stall until RF write, 1: bypass) */
	parameter FAST_REL = 1	/* 1: 1-cycle combinational issue; 0: 3-stage registered issue pipeline */
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	/* From atg_su_dec */
	input wire u_valid,
	output wire u_ready,
	input wire [WARP_W-1:0] u_warp,
	input wire [15:0] u_pc,
	input wire [UOP_W-1:0] u_uop,
	/* To atg_su_opd */
	output wire i_valid,
	input wire i_ready,
	output wire [WARP_W-1:0] i_warp,
	output wire [15:0] i_pc,
	output wire [UOP_W-1:0] i_uop,
	output wire [SBE_W:0] i_sbe,
	input wire x_end,
	/* To atg_su_sched */
	output wire fb_valid,
	output wire [WARP_W-1:0] fb_warp,
	output wire [1:0] fb_kind,
	output wire [NWARPS-1:0] wake,
	/* Releases (from atg_su_wb) */
	input wire rel_valid,
	input wire [WARP_W-1:0] rel_warp,
	input wire [SBE_W:0] rel_sbe,
	input wire [2:0] rel_cls,
	input wire wb_stall,
	output wire busy,
	output wire fault,
	output wire [15:0] fault_pc,
	output wire [WARP_W-1:0] fault_warp,
	output wire [NWARPS-1:0] warp_ready
);
`include "atg_su_uop.vh"

	localparam G = 32 / NPHYS;
	localparam SHORT_BP_WAIT_ALU = 3 + G;
	localparam SHORT_BP_WAIT_FPU = 2 + G;
	localparam NE = NWARPS * SB_ENTRIES;
	localparam CNT_W = 6;
	localparam NSC = SHORT_LAT + 1;	/* short writers counting down (shift register stages 0..SHORT_LAT) */
	localparam NIF = 4;
	localparam NE_W = $clog2(NE);	/* issued, not yet past atg_su_opd */
	localparam [7:0] ATG_LSU_ATOMD64 = 8'd8;
	localparam [7:0] ATG_LSU_ATOMD64_A64 = 8'd9;
	localparam [7:0] ATG_LDS_ATOMD64 = 8'd3;

	wire rst_p = !rst_n;

	wire [WARP_W-1:0] u_warp_r, u_warp_ev, u_warp_r0, u_warp_r1, u_warp_r2, u_warp_r3, u_warp_cnt;
	wire [WARP_W-1:0] u_warp_m, u_warp_f, u_warp_c, u_warp_w, u_warp_out;

`ifdef SYNTH_KINTEX7
	genvar guwo;
	generate
		for (guwo = 0; guwo < WARP_W; guwo = guwo + 1) begin : g_uwo_buf
			LUT1 #(.INIT(2'b10)) u_uwr  (.I0(u_warp[guwo]), .O(u_warp_r[guwo]));
			LUT1 #(.INIT(2'b10)) u_uwev (.I0(u_warp[guwo]), .O(u_warp_ev[guwo]));
			LUT1 #(.INIT(2'b10)) u_uwr0 (.I0(u_warp[guwo]), .O(u_warp_r0[guwo]));
			LUT1 #(.INIT(2'b10)) u_uwr1 (.I0(u_warp[guwo]), .O(u_warp_r1[guwo]));
			LUT1 #(.INIT(2'b10)) u_uwr2 (.I0(u_warp[guwo]), .O(u_warp_r2[guwo]));
			LUT1 #(.INIT(2'b10)) u_uwr3 (.I0(u_warp[guwo]), .O(u_warp_r3[guwo]));
			LUT1 #(.INIT(2'b10)) u_uwct (.I0(u_warp[guwo]), .O(u_warp_cnt[guwo]));
			LUT1 #(.INIT(2'b10)) u_uwm  (.I0(u_warp[guwo]), .O(u_warp_m[guwo]));
			LUT1 #(.INIT(2'b10)) u_uwf  (.I0(u_warp[guwo]), .O(u_warp_f[guwo]));
			LUT1 #(.INIT(2'b10)) u_uwc  (.I0(u_warp[guwo]), .O(u_warp_c[guwo]));
			LUT1 #(.INIT(2'b10)) u_uww  (.I0(u_warp[guwo]), .O(u_warp_w[guwo]));
			LUT1 #(.INIT(2'b10)) u_uwo  (.I0(u_warp[guwo]), .O(u_warp_out[guwo]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar guwo;
	generate
		for (guwo = 0; guwo < WARP_W; guwo = guwo + 1) begin : g_uwo_buf
			assign u_warp_r[guwo] = u_warp[guwo];
			assign u_warp_ev[guwo] = u_warp[guwo];
			assign u_warp_r0[guwo] = u_warp[guwo];
			assign u_warp_r1[guwo] = u_warp[guwo];
			assign u_warp_r2[guwo] = u_warp[guwo];
			assign u_warp_r3[guwo] = u_warp[guwo];
			assign u_warp_cnt[guwo] = u_warp[guwo];
			assign u_warp_m[guwo] = u_warp[guwo];
			assign u_warp_f[guwo] = u_warp[guwo];
			assign u_warp_c[guwo] = u_warp[guwo];
			assign u_warp_w[guwo] = u_warp[guwo];
			assign u_warp_out[guwo] = u_warp[guwo];
		end
	endgenerate
`else
	assign u_warp_r   = u_warp;
	assign u_warp_ev  = u_warp;
	assign u_warp_r0  = u_warp;
	assign u_warp_r1  = u_warp;
	assign u_warp_r2  = u_warp;
	assign u_warp_r3  = u_warp;
	assign u_warp_cnt = u_warp;
	assign u_warp_m   = u_warp;
	assign u_warp_f   = u_warp;
	assign u_warp_c   = u_warp;
	assign u_warp_w   = u_warp;
	assign u_warp_out = u_warp;
`endif


	/* The uop's fields. */
	wire [3:0] unit = u_uop[ATG_UOP_UNIT +: 4];
	wire [7:0] op = u_uop[ATG_UOP_OP +: 8];
	wire [2:0] cls = u_uop[ATG_UOP_CLS +: 3];
	wire [6:0] rd = u_uop[ATG_UOP_RD +: 7];
	wire [6:0] rs1 = u_uop[ATG_UOP_RS1 +: 7];
	wire [6:0] rs2 = u_uop[ATG_UOP_RS2 +: 7];
	wire [6:0] rs3 = u_uop[ATG_UOP_RS3 +: 7];

	wire rs1_lt63 = !rs1[6] && (rs1[5:0] != 6'h3F);
	wire rs2_lt63 = !rs2[6] && (rs2[5:0] != 6'h3F);
	wire rs3_lt63 = !rs3[6] && (rs3[5:0] != 6'h3F);
	wire rs1_lt62 = !rs1[6] && (rs1[5:1] != 5'h1F);
	wire rs2_lt62 = !rs2[6] && (rs2[5:1] != 5'h1F);
	wire rs3_lt62 = !rs3[6] && (rs3[5:1] != 5'h1F);
	wire rd_lt63  = !rd[6]  && (rd[5:0]  != 6'h3F);

	wire [5:0] rs1p_lo, rs2p_lo, rs3p_lo;
	wire [6:0] rs1p = {1'b0, rs1p_lo};
	wire [6:0] rs2p = {1'b0, rs2p_lo};
	wire [6:0] rs3p = {1'b0, rs3p_lo};

	wire wrd = u_uop[ATG_UOP_WRD];
	wire pair = u_uop[ATG_UOP_PAIR];
	wire ill = u_uop[ATG_UOP_ILL];
	wire wide_2 = u_uop[ATG_UOP_NDST +: 3] == 3'd2;
	wire wide = (u_uop[ATG_UOP_NDST +: 3] == 3'd4) || wide_2;
	wire is_long = cls == ATG_CLS_M || cls == ATG_CLS_T || cls == ATG_CLS_X;
	wire [31:0] imm = u_uop[ATG_UOP_IMM +: 32];
	wire src1 = u_uop[ATG_UOP_USE1] && rs1_lt63;
	wire src2 = u_uop[ATG_UOP_USE2] && rs2_lt63;
	wire src3 = u_uop[ATG_UOP_USE3] && rs3_lt63;
	wire src4 = pair && rs1_lt62;
	/* A texture .3 form with Dref also reads rs1+3 (rs3 + 1). */
	wire [5:0] rd_p1, rd_p2, rd_p3;
	generate
	if (FAST_REL == 0 && NREGS <= 32) begin : g_idx_add_bm32
		assign rs1p_lo = 6'd0;
		assign rs2p_lo = 6'd0;
		assign rs3p_lo = 6'd0;
		assign rd_p1   = 6'd0;
		assign rd_p2   = 6'd0;
		assign rd_p3   = 6'd0;
	end else begin : g_idx_add
		wire [5:0] rd_in_p1 = rd[5:0];
		wire [5:0] rd_in_p2 = rd[5:0];
		wire [5:0] rd_in_p3 = rd[5:0];
		wire [5:0] rd_p2_raw, rd_p3_raw;
		am_add #(.W(6)) u_add_rs1p (.a(rs1[5:0]), .b(6'd1), .ci(1'b0), .s(rs1p_lo), .co());
		am_add #(.W(6)) u_add_rs2p (.a(rs2[5:0]), .b(6'd1), .ci(1'b0), .s(rs2p_lo), .co());
		am_add #(.W(6)) u_add_rs3p (.a(rs3[5:0]), .b(6'd1), .ci(1'b0), .s(rs3p_lo), .co());
		am_add #(.W(6)) u_add_rdp1 (.a(rd_in_p1), .b(6'd1), .ci(1'b0), .s(rd_p1), .co());
		am_add #(.W(6)) u_add_rdp2 (.a(rd_in_p2), .b(6'd2), .ci(1'b0), .s(rd_p2_raw), .co());
		am_add #(.W(6)) u_add_rdp3 (.a(rd_in_p3), .b(6'd3), .ci(1'b0), .s(rd_p3_raw), .co());
		assign rd_p2 = wide_2 ? rd_p1 : rd_p2_raw;
		assign rd_p3 = wide_2 ? rd_p1 : rd_p3_raw;
	end
	endgenerate
	wire is_atom64_op = ((unit == ATG_UNIT_LSU) && ((op == ATG_LSU_ATOMD64) || (op == ATG_LSU_ATOMD64_A64))) ||
		((unit == ATG_UNIT_LDS) && (op == ATG_LDS_ATOMD64));
	wire src5 = ((unit == ATG_UNIT_TEX && u_uop[ATG_UOP_THREE] && op[ATG_TEX_CFORM]) ||
		(is_atom64_op && u_uop[ATG_UOP_USE3])) && rs3_lt62;
	wire tex_rmode = (unit == ATG_UNIT_TEX) && u_uop[ATG_UOP_SUB + 4];
	wire [5:0] r_tex_src  = {u_uop[ATG_UOP_TEX_HI +: 2], u_uop[ATG_UOP_SUB +: 4]};
	wire [5:0] r_samp_src = u_uop[ATG_UOP_SAMP_SLOT +: 6];
	wire src6 = tex_rmode && (r_tex_src < 6'd63);
	wire src7 = tex_rmode && (op[1:0] != 2'd2) && (op[1:0] != 2'd3) && (r_samp_src < 6'd63);
	wire src8 = (((unit == ATG_UNIT_LSU) && (op == ATG_LSU_SD64)) || is_atom64_op) && rs2_lt62;
	wire dst = wrd && rd_lt63;

	/* Scoreboard entries, warp-major, and per-warp class counters. */
	reg [NE-1:0] e_valid;
	reg [NWARPS*CNT_W-1:0] cm;
	reg [NWARPS*CNT_W-1:0] ct;
	reg [NWARPS*CNT_W-1:0] cx;

	/* The release of this cycle, applied before the checks when FAST_REL != 0. */
	wire rel_e = rel_valid && rel_sbe != {(SBE_W+1){1'b1}};
	/* warp SB_ENTRIES + entry (an entry index's top bit carries into the warp). */
	wire [WARP_W-1:0] rel_w;
	wire [WARP_W-1:0] rel_sbe_top = rel_sbe[SBE_W];
	am_add #(.W(WARP_W)) u_add_relw (
		.a(rel_warp),
		.b(rel_sbe_top),
		.ci(1'b0),
		.s(rel_w),
		.co()
	);
	wire [NE_W-1:0] rel_idx = {rel_w, rel_sbe[SBE_W-1:0]};
	wire [3:0] rel_e_q = {4{rel_e}};
	wire [NE-1:0] rel_clr_mask;
	genvar gre;
	generate
		for (gre = 0; gre < NE; gre = gre + 1) begin : g_rel_clr
			assign rel_clr_mask[gre] = rel_e_q[(gre * 4) / NE] && (rel_idx == gre[NE_W-1:0]);
		end
	endgenerate
	wire [NE-1:0] ev_comb = e_valid & ~rel_clr_mask;
	integer n;
	wire [NE-1:0] ev = (FAST_REL != 0) ? ev_comb : e_valid;

	/* Check if register x matches entry (single register or wide 4-register window). */
	function hit_entry;
		input [5:0] x;
		input [5:0] r0, r1, r2, r3;
		input is_wide;
		begin
			hit_entry = (x == r0) || (is_wide && ((x == r1) || (x == r2) || (x == r3)));
		end
	endfunction

	/* Short writers: issued and not past atg_su_opd (in order), then counting in shift register. */
	reg [NIF-1:0] f_valid;
	reg [NSC-1:0] c_valid;

	function hit;
		input [6:0] x;
		input [6:0] r;
		hit = x == r;
	endfunction

	wire issued;
	wire issued_long;
	wire go_gate;
	wire [NE-1:0] alloc_v_en;
	wire c_valid_in;

	/* Delay counter increment by 1 cycle to completely decouple counter updates
	 * from the 5ns hazard checking critical path. */
	reg [NWARPS-1:0] inc_m, inc_t, inc_x;

	/* Each warp's counters: + 1 at an issue of the class, - 1 at its release.
	 * Structural am_add and am_sub instances per warp. */
	wire [NWARPS*CNT_W-1:0] cm_next, ct_next, cx_next;
	wire [NWARPS*CNT_W-1:0] warp_rcm, warp_rct, warp_rcx;
	genvar gq;
	generate
		for (gq = 0; gq < NWARPS; gq = gq + 1) begin : g_cnt
			wire rw = rel_valid && rel_warp == gq[WARP_W-1:0];
			wire im = inc_m[gq], rm = rw && rel_cls == ATG_CLS_M;
			wire it = inc_t[gq], rt = rw && rel_cls == ATG_CLS_T;
			wire ix = inc_x[gq], rx = rw && rel_cls == ATG_CLS_X;

			wire [CNT_W-1:0] w_cm = cm[gq*CNT_W +: CNT_W];
			wire [CNT_W-1:0] w_ct = ct[gq*CNT_W +: CNT_W];
			wire [CNT_W-1:0] w_cx = cx[gq*CNT_W +: CNT_W];

			wire [CNT_W-1:0] w_cm_p1, w_cm_m1;
			wire [CNT_W-1:0] w_ct_p1, w_ct_m1;
			wire [CNT_W-1:0] w_cx_p1, w_cx_m1;

			am_add #(.W(CNT_W)) u_cm_p1 (.a(w_cm), .b(6'd1), .ci(1'b0), .s(w_cm_p1), .co());
			am_sub #(.W(CNT_W)) u_cm_m1 (.a(w_cm), .b(6'd1), .bi(1'b0), .d(w_cm_m1), .bo());
			am_add #(.W(CNT_W)) u_ct_p1 (.a(w_ct), .b(6'd1), .ci(1'b0), .s(w_ct_p1), .co());
			am_sub #(.W(CNT_W)) u_ct_m1 (.a(w_ct), .b(6'd1), .bi(1'b0), .d(w_ct_m1), .bo());
			am_add #(.W(CNT_W)) u_cx_p1 (.a(w_cx), .b(6'd1), .ci(1'b0), .s(w_cx_p1), .co());
			am_sub #(.W(CNT_W)) u_cx_m1 (.a(w_cx), .b(6'd1), .bi(1'b0), .d(w_cx_m1), .bo());

			assign cm_next[gq*CNT_W +: CNT_W] = (im && !rm) ? w_cm_p1 : (rm && !im && (w_cm != {CNT_W{1'b0}})) ? w_cm_m1 : w_cm;
			assign ct_next[gq*CNT_W +: CNT_W] = (it && !rt) ? w_ct_p1 : (rt && !it && (w_ct != {CNT_W{1'b0}})) ? w_ct_m1 : w_ct;
			assign cx_next[gq*CNT_W +: CNT_W] = (ix && !rx) ? w_cx_p1 : (rx && !ix && (w_cx != {CNT_W{1'b0}})) ? w_cx_m1 : w_cx;

			assign warp_rcm[gq*CNT_W +: CNT_W] = (FAST_REL != 0 && rm && (w_cm != {CNT_W{1'b0}})) ? w_cm_m1 : w_cm;
			assign warp_rct[gq*CNT_W +: CNT_W] = (FAST_REL != 0 && rt && (w_ct != {CNT_W{1'b0}})) ? w_ct_m1 : w_ct;
			assign warp_rcx[gq*CNT_W +: CNT_W] = (FAST_REL != 0 && rx && (w_cx != {CNT_W{1'b0}})) ? w_cx_m1 : w_cx;
		end
	endgenerate

	wire is_wait = unit == ATG_UNIT_CTL;
	wire is_fence = unit == ATG_UNIT_LSU && op == ATG_LSU_FENCE;
	wire is_end = unit == ATG_UNIT_EXEC && op == ATG_EXEC_END;
	wire is_nop = unit == ATG_UNIT_NONE;
	wire need_e = is_long && wrd;
	wire wc_kind = unit == ATG_UNIT_EXEC && (op <= ATG_EXEC_BEXZ || op == ATG_EXEC_END ||
		op == ATG_EXEC_BAR);
	wire short_w = (cls == ATG_CLS_A || cls == ATG_CLS_F) && dst;

	wire        hz_long;
	wire        have_free;
	wire [SBE_W:0] free_e;
	wire        hz_short;
	wire        cnt_wait;
	wire        cnt_full;
	wire [NWARPS-1:0] pipe_wake;
	wire        pipe_replay_long;
	wire        pipe_replay_eff;
	wire        pipe_replay;
	wire        pipe_no_issue;
	wire        pipe_fast_ready;
	wire        pipe_ill_st3;
	wire        pipe_wc_kind_st3;

	/* State storage for the non-bitmask configurations. */
	generate
	if (FAST_REL == 0 && NREGS <= 32) begin : g_pipe_issue_bm32
		/* 3-stage registered issue pipeline with per-warp 32-bit busy vectors */
		localparam integer READ_CUT = (SHORT_LAT > G) ? (SHORT_LAT - G) : 0;
		localparam integer TAIL_LEN = NSC - READ_CUT;
		localparam integer USE_D5   = (READ_CUT >= 6 && TAIL_LEN >= 5) ? 1 : 0;
		localparam integer D5_MAX   = (NSC > 6) ? (NSC - 6) : 1;
		localparam integer C_RAW    = USE_D5 ? 5 : ((NSC > 1) ? (NSC - 1) : 1);

		wire clr_s = rst_p || sess_abort;
		(* fsm_encoding = "none" *) reg [1:0] st_issue;
		wire s0_en = u_valid && (st_issue == 2'd0) && !rst_p;
		wire s1_en = u_valid && (st_issue == 2'd1) && !rst_p;
		wire s2_en = (st_issue == 2'd2);

		/* Stage 0 combinational 5-to-32 one-hot operand masks (2 bits per LUT6). */
		wire src1_v = src1 && !rs1[5];
		wire src4_v = src4 && !rs1[5];
		wire src2_v = src2 && !rs2[5];
		wire src8_v = src8 && !rs2[5];
		wire src3_v = src3 && !rs3[5];
		wire src5_v = src5 && !rs3[5];
		wire src6_v = src6 && !r_tex_src[5];
		wire src7_v = src7 && !r_samp_src[5];
		wire dst_v  = dst && !rd[5];
		wire wide4  = (u_uop[ATG_UOP_NDST +: 3] == 3'd4);

		wire [31:0] oh_rs1 = 32'd1 << rs1[4:0];
		wire [31:0] oh_rs2 = 32'd1 << rs2[4:0];
		wire [31:0] oh_rs3 = 32'd1 << rs3[4:0];
		wire [31:0] oh_tex = 32'd1 << r_tex_src[4:0];
		wire [31:0] oh_smp = 32'd1 << r_samp_src[4:0];
		wire [31:0] oh_rd  = 32'd1 << rd[4:0];

		wire [31:0] m12_w = ({32{src1_v}} & oh_rs1) | ({32{src4_v}} & {oh_rs1[30:0], 1'b0}) | ({32{src2_v}} & oh_rs2);
		wire [31:0] m23_w = ({32{src8_v}} & {oh_rs2[30:0], 1'b0}) | ({32{src3_v}} & oh_rs3) | ({32{src5_v}} & {oh_rs3[30:0], 1'b0});
		wire [31:0] m67_w = ({32{src6_v}} & oh_tex) | ({32{src7_v}} & oh_smp);
		wire [31:0] src_m_w    = m12_w | m23_w | m67_w;
		wire [31:0] dst_m_w    = {32{dst_v}} & (oh_rd | ({32{wide}} & {oh_rd[30:0], 1'b0}) |
			({32{wide4}} & ({oh_rd[29:0], 2'b00} | {oh_rd[28:0], 3'b000})));
		wire [31:0] long_chk_w = src_m_w | dst_m_w;

		/* Per-entry 32-bit long-op busy masks (cleared synchronously on release/reset/abort). */
		reg [NE*32-1:0] e_mask;
		wire [NWARPS*32-1:0] warp_lm_w;
		genvar glm_w, glm_j;
		for (glm_w = 0; glm_w < NWARPS; glm_w = glm_w + 1) begin : g_wlm
			reg [31:0] wlm;
			integer ej;
			always @(*) begin
				wlm = 32'd0;
				for (ej = 0; ej < SB_ENTRIES; ej = ej + 1)
					wlm = wlm | e_mask[(glm_w * SB_ENTRIES + ej) * 32 +: 32];
			end
			assign warp_lm_w[glm_w*32 +: 32] = wlm;
		end

		/* In-flight short-writer 4-entry ring buffer (one-hot head/tail pointers). */
		reg [NIF-1:0]        f_hd_oh;
		reg [NIF-1:0]        f_tl_oh;
		reg [NIF-1:0]        f_occ;
		reg [NIF*WARP_W-1:0] f_ent_w;
		reg [NIF-1:0]        f_ent_short;
		reg [NIF*32-1:0]     f_ent_m;

		wire f_pop  = x_end && f_valid[0];
		wire f_push = issued && !(x_end && !f_valid[0]);
		wire [1:0] f_hd_idx = {f_hd_oh[3] | f_hd_oh[2], f_hd_oh[3] | f_hd_oh[1]};
		wire [WARP_W-1:0] f_hd_warp  = f_ent_w[f_hd_idx*WARP_W +: WARP_W];
		wire              f_hd_short = f_ent_short[f_hd_idx];
		wire [31:0]       f_hd_mask  = f_ent_m[f_hd_idx*32 +: 32];
		assign c_valid_in = f_pop && f_hd_short;

		/* Per-warp short countdown shift registers (pre-registered reader and all-stage masks). */
		(* shreg_extract = "no" *) reg [NWARPS*C_RAW*32-1:0]  c_oh;
		(* shreg_extract = "no" *) reg [NWARPS*D5_MAX*32-1:0] d5;
		reg [NWARPS*32-1:0] c_rd_r;
		reg [NWARPS*32-1:0] c_all_r;

		wire [NWARPS-1:0]    f_pop_w;
		wire [NWARPS*32-1:0] d5_next_w;
		wire [NWARPS*32-1:0] c_rd_next_w;
		wire [NWARPS*32-1:0] c_all_next_w;
		genvar gcw;
		for (gcw = 0; gcw < NWARPS; gcw = gcw + 1) begin : g_cmask
			assign f_pop_w[gcw] = f_pop && (f_hd_warp == gcw[WARP_W-1:0]);
			wire [31:0] c_in_g = {32{f_pop_w[gcw]}} & f_hd_mask;
			if (USE_D5 != 0) begin : g_d5
				assign d5_next_w[gcw*32 +: 32] =
					c_oh[(gcw*C_RAW + 0)*32 +: 32] |
					c_oh[(gcw*C_RAW + 1)*32 +: 32] |
					c_oh[(gcw*C_RAW + 2)*32 +: 32] |
					c_oh[(gcw*C_RAW + 3)*32 +: 32] |
					c_oh[(gcw*C_RAW + 4)*32 +: 32];
				reg [31:0] rdm, tlm;
				integer dt;
				always @(*) begin
					rdm = c_in_g;
					for (dt = 1; dt <= READ_CUT - 5; dt = dt + 5) begin
						if (dt == 1)
							rdm = rdm | d5_next_w[gcw*32 +: 32];
						else
							rdm = rdm | d5[(gcw*D5_MAX + (dt - 2))*32 +: 32];
					end
					if (READ_CUT == 6)
						rdm = rdm | d5_next_w[gcw*32 +: 32];
					else
						rdm = rdm | d5[(gcw*D5_MAX + (READ_CUT - 7))*32 +: 32];

					tlm = 32'd0;
					for (dt = READ_CUT; dt <= NSC - 5; dt = dt + 5)
						tlm = tlm | d5[(gcw*D5_MAX + (dt - 2))*32 +: 32];
					tlm = tlm | d5[(gcw*D5_MAX + (NSC - 7))*32 +: 32];
				end
				assign c_rd_next_w[gcw*32 +: 32]  = rdm;
				assign c_all_next_w[gcw*32 +: 32] = rdm | tlm;
			end else begin : g_raw
				assign d5_next_w[gcw*32 +: 32] = 32'd0;
				reg [31:0] rdm, tlm;
				integer ct_i;
				always @(*) begin
					rdm = (READ_CUT > 0) ? c_in_g : 32'd0;
					for (ct_i = 0; ct_i < READ_CUT - 1; ct_i = ct_i + 1)
						rdm = rdm | c_oh[(gcw*C_RAW + ct_i)*32 +: 32];
					tlm = (READ_CUT == 0) ? c_in_g : 32'd0;
					for (ct_i = (READ_CUT > 0 ? READ_CUT - 1 : 0); ct_i < NSC - 1; ct_i = ct_i + 1)
						tlm = tlm | c_oh[(gcw*C_RAW + ct_i)*32 +: 32];
				end
				assign c_rd_next_w[gcw*32 +: 32]  = rdm;
				assign c_all_next_w[gcw*32 +: 32] = rdm | tlm;
			end
		end

		/* Stage 0 -> 1 registers */
		reg [31:0] w_long_mask_r, r_src_mask_r, r_dst_mask_r, r_long_chk_r;
		reg        r_is_long, r_need_e;
		reg        r_is_wait, r_is_fence, r_is_end;
		reg [2:0]  r_cls;
		reg [11:0] r_imm12;
		reg [WARP_W-1:0] r_warp;
		reg [SB_ENTRIES-1:0] w_ev_r;
		reg [CNT_W-1:0]      w_rcm_r, w_rct_r, w_rcx_r;

		/* Stage 1 -> 2 registers */
		reg [3:0]       r_lh_bits;
		reg [3:0]       r_sh_src_bits;
		reg [3:0]       r_sh_dst_bits;
		reg             r_have_free;
		reg [SBE_W:0]   r_free_e;
		reg [NE-1:0]    r_alloc_mask;
		reg             r_cnt_wait, r_cnt_full;
		reg             r_rel_s1, r_rel_s2;

		reg [SBE_W:0] w_free_e_s1;
		integer s1j;
		always @(*) begin
			w_free_e_s1 = {(SBE_W+1){1'b1}};
			for (s1j = SB_ENTRIES - 1; s1j >= 0; s1j = s1j - 1)
				if (!w_ev_r[s1j])
					w_free_e_s1 = s1j[SBE_W:0];
		end

		/* Stage 1 short busy masks for r_warp (2 LUT levels before bytewise dot-products). */
		wire [NIF-1:0] f_hit_w;
		genvar gfh;
		for (gfh = 0; gfh < NIF; gfh = gfh + 1) begin : g_fhw
			assign f_hit_w[gfh] = f_occ[gfh] && (f_ent_w[gfh*WARP_W +: WARP_W] == r_warp);
		end
		wire [31:0] f_lo_m = ({32{f_hit_w[0]}} & f_ent_m[0*32 +: 32]) | ({32{f_hit_w[1]}} & f_ent_m[1*32 +: 32]);
		wire [31:0] f_hi_m = ({32{f_hit_w[2]}} & f_ent_m[2*32 +: 32]) | ({32{f_hit_w[3]}} & f_ent_m[3*32 +: 32]);
		reg [31:0] c_rd_sel, c_all_sel;
		integer csw;
		always @(*) begin
			c_rd_sel  = 32'd0;
			c_all_sel = 32'd0;
			for (csw = 0; csw < NWARPS; csw = csw + 1) begin
				if (r_warp == csw[WARP_W-1:0]) begin
					c_rd_sel  = c_rd_r[csw*32 +: 32];
					c_all_sel = c_all_r[csw*32 +: 32];
				end
			end
		end
		wire [31:0] srd_mask = f_lo_m | f_hi_m | c_rd_sel;
		wire [31:0] swr_mask = f_lo_m | f_hi_m | c_all_sel;

		/* Stage 2 -> 3 registers */
		reg r_hz_long_r, r_hz_short_r;
		reg r_replay_long_r, r_replay_eff_r, r_replay_r, r_no_issue_r, r_fast_ready_r;
		reg r_ill_st3, r_wc_kind_st3, r_rel_s3;

		wire hz_long_s2     = |r_lh_bits;
		wire hz_short_s2    = (|r_sh_src_bits) || (|r_sh_dst_bits);
		wire replay_long_s2 = !ill && (hz_long_s2 || r_cnt_full || (need_e && !r_have_free));
		wire replay_eff_s2  = replay_long_s2 || ((is_fence || is_end) && r_cnt_wait);
		wire replay_s2      = replay_long_s2 || (!is_long && r_cnt_wait);
		wire no_issue_s2    = ill || is_nop || is_wait || replay_eff_s2;
		wire fast_ready_s2  = ill || is_nop || is_wait;

		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				st_issue <= 2'd0;
				f_hd_oh  <= 4'b0001;
				f_tl_oh  <= 4'b0001;
				f_occ    <= 4'b0000;
			end else if (sess_abort) begin
				st_issue <= 2'd0;
				f_hd_oh  <= 4'b0001;
				f_tl_oh  <= 4'b0001;
				f_occ    <= 4'b0000;
			end else begin
				if (!u_valid)
					st_issue <= 2'd0;
				else if (st_issue == 2'd0)
					st_issue <= 2'd1;
				else if (st_issue == 2'd1)
					st_issue <= 2'd2;
				else if (st_issue == 2'd2)
					st_issue <= 2'd3;
				else
					st_issue <= 2'd0;

				if (f_pop)
					f_hd_oh <= {f_hd_oh[NIF-2:0], f_hd_oh[NIF-1]};
				if (f_push)
					f_tl_oh <= {f_tl_oh[NIF-2:0], f_tl_oh[NIF-1]};
				f_occ <= (f_occ & ~(f_pop ? f_hd_oh : {NIF{1'b0}})) | (f_push ? f_tl_oh : {NIF{1'b0}});
			end
		end

		integer sw, sk, sq, sb_w, sb_s;
		always @(posedge clk) begin
			/* Long-op entry masks (FDRE synchronous clear on release/reset/abort) */
			for (sq = 0; sq < NE; sq = sq + 1) begin
				if (clr_s || (!alloc_v_en[sq] && rel_clr_mask[sq]))
					e_mask[sq*32 +: 32] <= 32'd0;
				else if (alloc_v_en[sq])
					e_mask[sq*32 +: 32] <= r_dst_mask_r;
			end

			/* Short-writer ring buffer payload */
			for (sk = 0; sk < NIF; sk = sk + 1) begin
				if (clr_s || ((f_pop && f_hd_oh[sk]) && !(f_push && f_tl_oh[sk])) ||
				    ((f_push && f_tl_oh[sk]) && !(short_w && !rd[5])))
					f_ent_m[sk*32 +: 32] <= 32'd0;
				else if (f_push && f_tl_oh[sk])
					f_ent_m[sk*32 +: 32] <= oh_rd;
				if (f_push && f_tl_oh[sk]) begin
					f_ent_w[sk*WARP_W +: WARP_W] <= u_warp_r;
					f_ent_short[sk]              <= short_w;
				end
			end

			/* Short countdown shift line and pre-registered masks */
			for (sb_w = 0; sb_w < NWARPS; sb_w = sb_w + 1) begin
				if (clr_s || !f_pop_w[sb_w])
					c_oh[(sb_w*C_RAW + 0)*32 +: 32] <= 32'd0;
				else
					c_oh[(sb_w*C_RAW + 0)*32 +: 32] <= f_hd_mask;
				if (clr_s) begin
					for (sb_s = 1; sb_s < C_RAW; sb_s = sb_s + 1)
						c_oh[(sb_w*C_RAW + sb_s)*32 +: 32] <= 32'd0;
					for (sb_s = 0; sb_s < D5_MAX; sb_s = sb_s + 1)
						d5[(sb_w*D5_MAX + sb_s)*32 +: 32] <= 32'd0;
					c_rd_r[sb_w*32 +: 32]  <= 32'd0;
					c_all_r[sb_w*32 +: 32] <= 32'd0;
				end else begin
					for (sb_s = 1; sb_s < C_RAW; sb_s = sb_s + 1)
						c_oh[(sb_w*C_RAW + sb_s)*32 +: 32] <= c_oh[(sb_w*C_RAW + sb_s - 1)*32 +: 32];
					if (USE_D5 != 0) begin
						d5[(sb_w*D5_MAX + 0)*32 +: 32] <= d5_next_w[sb_w*32 +: 32];
						for (sb_s = 1; sb_s < D5_MAX; sb_s = sb_s + 1)
							d5[(sb_w*D5_MAX + sb_s)*32 +: 32] <= d5[(sb_w*D5_MAX + sb_s - 1)*32 +: 32];
					end
					c_rd_r[sb_w*32 +: 32]  <= c_rd_next_w[sb_w*32 +: 32];
					c_all_r[sb_w*32 +: 32] <= c_all_next_w[sb_w*32 +: 32];
				end
			end

			if (s0_en) begin
				r_src_mask_r <= src_m_w;
				r_dst_mask_r <= dst_m_w;
				r_long_chk_r <= long_chk_w;
				r_is_long    <= is_long;
				r_need_e     <= need_e;
				r_is_wait    <= is_wait;
				r_is_fence   <= is_fence;
				r_is_end     <= is_end;
				r_cls        <= cls;
				r_imm12      <= imm[11:0];
				r_warp       <= u_warp_r;
				r_rel_s1     <= rel_valid && (rel_warp == u_warp_r);
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (u_warp_r == sw[WARP_W-1:0]) begin
						w_long_mask_r <= warp_lm_w[sw*32 +: 32];
						w_ev_r        <= e_valid[sw*SB_ENTRIES +: SB_ENTRIES];
						w_rcm_r       <= cm[sw*CNT_W +: CNT_W];
						w_rct_r       <= ct[sw*CNT_W +: CNT_W];
						w_rcx_r       <= cx[sw*CNT_W +: CNT_W];
					end
				end
			end

			if (s1_en) begin
				r_rel_s2 <= r_rel_s1 || (rel_valid && (rel_warp == r_warp));
				for (sk = 0; sk < 4; sk = sk + 1) begin
					r_lh_bits[sk]     <= |(w_long_mask_r[sk*8 +: 8] & r_long_chk_r[sk*8 +: 8]);
					r_sh_src_bits[sk] <= |(srd_mask[sk*8 +: 8]      & r_src_mask_r[sk*8 +: 8]);
					r_sh_dst_bits[sk] <= r_is_long && |(swr_mask[sk*8 +: 8] & r_dst_mask_r[sk*8 +: 8]);
				end

				r_have_free <= ~(&w_ev_r);
				r_free_e    <= w_free_e_s1;
				r_cnt_wait <= (r_is_wait && !((w_rcm_r <= {2'd0, r_imm12[3:0]}) && (w_rct_r <= {2'd0, r_imm12[7:4]}) && (w_rcx_r <= {2'd0, r_imm12[11:8]}))) ||
					(r_is_fence && r_imm12[0] && (w_rcm_r != 0)) ||
					(r_is_end && (w_rcm_r != 0 || w_rct_r != 0 || w_rcx_r != 0));
				r_cnt_full <= r_is_long && (
					(r_cls == ATG_CLS_M && w_rcm_r == {CNT_W{1'b1}}) ||
					(r_cls == ATG_CLS_T && w_rct_r == {CNT_W{1'b1}}) ||
					(r_cls == ATG_CLS_X && w_rcx_r == {CNT_W{1'b1}})
				);
				for (sw = 0; sw < NE; sw = sw + 1)
					r_alloc_mask[sw] <= r_need_e && !w_ev_r[sw[SBE_W-1:0]] && (w_free_e_s1[SBE_W-1:0] == sw[SBE_W-1:0]) && (r_warp == sw[NE_W-1:SBE_W]);
			end

			if (s2_en) begin
				r_hz_long_r     <= hz_long_s2;
				r_hz_short_r    <= hz_short_s2;
				r_replay_long_r <= replay_long_s2;
				r_replay_eff_r  <= replay_eff_s2;
				r_replay_r      <= replay_s2;
				r_no_issue_r    <= no_issue_s2;
				r_fast_ready_r  <= fast_ready_s2;
				r_ill_st3       <= ill;
				r_wc_kind_st3   <= wc_kind;
				r_rel_s3        <= r_rel_s2 || (rel_valid && (rel_warp == r_warp));
			end
		end

		assign hz_long          = r_hz_long_r;
		assign have_free        = r_have_free;
		assign free_e           = r_free_e;
		assign hz_short         = r_hz_short_r;
		assign cnt_wait         = r_cnt_wait;
		assign cnt_full         = r_cnt_full;
		assign go_gate          = (st_issue == 2'd3);
		assign pipe_replay_long = r_replay_long_r;
		assign pipe_replay_eff  = r_replay_eff_r;
		assign pipe_replay      = r_replay_r;
		assign pipe_no_issue    = r_no_issue_r;
		assign pipe_fast_ready  = r_fast_ready_r;
		assign pipe_ill_st3     = r_ill_st3;
		assign pipe_wc_kind_st3 = r_wc_kind_st3;
		genvar gpw, gae;
		for (gpw = 0; gpw < NWARPS; gpw = gpw + 1) begin : g_pw
			assign pipe_wake[gpw] = (st_issue == 2'd3) && r_rel_s3 && (r_warp == gpw[WARP_W-1:0]);
		end
		for (gae = 0; gae < NE; gae = gae + 1) begin : g_am
			assign alloc_v_en[gae] = issued_long && r_alloc_mask[gae];
		end
		wire unused_bm32 = &{1'b0, u_warp_ev, u_warp_r0, u_warp_r1, u_warp_r2, u_warp_r3, u_warp_cnt, u_warp_m, u_warp_f, rs1p, rs2p, rs3p, rd_p1, rd_p2, rd_p3, ev, d5, d5_next_w};
	end else begin : g_std_sb
		reg [NE*6-1:0] e_r0;
		reg [NE*6-1:0] e_r1;
		reg [NE*6-1:0] e_r2;
		reg [NE*6-1:0] e_r3;
		reg [NE-1:0]   e_wide;
		reg [NIF-1:0]  f_valid_warp, f_valid_rd_lo, f_valid_rd_hi, f_valid_pipe;
		reg [NIF*WARP_W-1:0] f_warp;
		reg [NIF*7-1:0]      f_rd;
		reg [NIF-1:0]        f_short;
		reg [NIF-1:0]        f_pipe_alu;
		reg [NIF-1:0]        f_pipe_fpu;
		reg [NSC*WARP_W-1:0] c_warp;
		reg [NSC*6-1:0]      c_rd;
		reg [NSC-1:0]        c_pipe_alu;
		reg [NSC-1:0]        c_pipe_fpu;

	if (FAST_REL == 0) begin : g_pipe_issue
		/* 3-State Registered Issue Pipeline (st_issue: 0 -> 1 -> 2):
		 * State 0: Register decoded operand indices and muxed warp scoreboard/counters (<= 3 LUTs)
		 * State 1: Register per-entry long/short hazard matches, free entry, and counter checks (<= 4 LUTs)
		 * State 2: Combine hazard flags and drive i_valid / u_ready / fb_valid / alloc (<= 3 LUTs)
		 */
		(* fsm_encoding = "none" *) reg [1:0] st_issue;

		/* Stage 0 -> 1 registers */
		reg [5:0] r_rs1, r_rs2, r_rs3, r_rs1p, r_rs2p, r_rs3p, r_tex_r, r_samp_r;
		reg [5:0] r_rd, r_rd_p1, r_rd_p2, r_rd_p3;
		reg       r_src1, r_src2, r_src3, r_src4, r_src5, r_src6, r_src7, r_src8, r_dst;
		reg       r_wide, r_is_long, r_need_e;
		reg       r_is_wait, r_is_fence, r_is_end;
		reg [2:0] r_cls;
		reg [11:0] r_imm12;
		reg [WARP_W-1:0] r_warp;

		wire [5:0] r_rs1_e, r_rs1_f, r_rs1_c;
		wire [5:0] r_rs2_e, r_rs2_f, r_rs2_c;
		wire [5:0] r_rs3_e, r_rs3_f, r_rs3_c;
		wire [5:0] r_rs1p_e, r_rs1p_f, r_rs1p_c;
		wire [5:0] r_rs3p_e, r_rs3p_f, r_rs3p_c;
		wire [5:0] r_rd_e, r_rd_f, r_rd_c, r_rd_o;
		wire [5:0] r_rd_p1_e, r_rd_p1_f, r_rd_p1_c, r_rd_p1_o;
		wire [5:0] r_rd_p2_e, r_rd_p2_f, r_rd_p2_c, r_rd_p2_o;
		wire [5:0] r_rd_p3_e, r_rd_p3_f, r_rd_p3_c, r_rd_p3_o;
		wire       r_wide_e, r_wide_f, r_wide_c, r_wide_o;

		wire [WARP_W-1:0] r_warp_e, r_warp_f, r_warp_c, r_warp_c1, r_warp_w;

		reg [SB_ENTRIES-1:0]   w_ev_r;
		wire [SB_ENTRIES-1:0]  w_ev_r_hit, w_ev_r_free, w_ev_r_alloc;

`ifdef SYNTH_KINTEX7
		genvar gsb_b;
		for (gsb_b = 0; gsb_b < 6; gsb_b = gsb_b + 1) begin : g_sb_rbuf
			LUT1 #(.INIT(2'b10)) u_rs1e  (.I0(r_rs1[gsb_b]),   .O(r_rs1_e[gsb_b]));
			LUT1 #(.INIT(2'b10)) u_rs1f  (.I0(r_rs1[gsb_b]),   .O(r_rs1_f[gsb_b]));
			assign r_rs1_c[gsb_b] = r_rs1_f[gsb_b];
			LUT1 #(.INIT(2'b10)) u_rs2e  (.I0(r_rs2[gsb_b]),   .O(r_rs2_e[gsb_b]));
			LUT1 #(.INIT(2'b10)) u_rs2f  (.I0(r_rs2[gsb_b]),   .O(r_rs2_f[gsb_b]));
			assign r_rs2_c[gsb_b] = r_rs2_f[gsb_b];
			LUT1 #(.INIT(2'b10)) u_rs3e  (.I0(r_rs3[gsb_b]),   .O(r_rs3_e[gsb_b]));
			LUT1 #(.INIT(2'b10)) u_rs3f  (.I0(r_rs3[gsb_b]),   .O(r_rs3_f[gsb_b]));
			assign r_rs3_c[gsb_b] = r_rs3_f[gsb_b];
			LUT1 #(.INIT(2'b10)) u_rs1pe (.I0(r_rs1p[gsb_b]),  .O(r_rs1p_e[gsb_b]));
			LUT1 #(.INIT(2'b10)) u_rs1pf (.I0(r_rs1p[gsb_b]),  .O(r_rs1p_f[gsb_b]));
			assign r_rs1p_c[gsb_b] = r_rs1p_f[gsb_b];
			LUT1 #(.INIT(2'b10)) u_rs3pe (.I0(r_rs3p[gsb_b]),  .O(r_rs3p_e[gsb_b]));
			LUT1 #(.INIT(2'b10)) u_rs3pf (.I0(r_rs3p[gsb_b]),  .O(r_rs3p_f[gsb_b]));
			assign r_rs3p_c[gsb_b] = r_rs3p_f[gsb_b];
			LUT1 #(.INIT(2'b10)) u_rde   (.I0(r_rd[gsb_b]),    .O(r_rd_e[gsb_b]));
			LUT1 #(.INIT(2'b10)) u_rdf   (.I0(r_rd[gsb_b]),    .O(r_rd_f[gsb_b]));
			assign r_rd_c[gsb_b] = r_rd_f[gsb_b];
			LUT1 #(.INIT(2'b10)) u_rdo   (.I0(r_rd[gsb_b]),    .O(r_rd_o[gsb_b]));
			LUT1 #(.INIT(2'b10)) u_rdp1e (.I0(r_rd_p1[gsb_b]), .O(r_rd_p1_e[gsb_b]));
			LUT1 #(.INIT(2'b10)) u_rdp1f (.I0(r_rd_p1[gsb_b]), .O(r_rd_p1_f[gsb_b]));
			assign r_rd_p1_c[gsb_b] = r_rd_p1_f[gsb_b];
			LUT1 #(.INIT(2'b10)) u_rdp1o (.I0(r_rd_p1[gsb_b]), .O(r_rd_p1_o[gsb_b]));
			LUT1 #(.INIT(2'b10)) u_rdp2e (.I0(r_rd_p2[gsb_b]), .O(r_rd_p2_e[gsb_b]));
			LUT1 #(.INIT(2'b10)) u_rdp2f (.I0(r_rd_p2[gsb_b]), .O(r_rd_p2_f[gsb_b]));
			assign r_rd_p2_c[gsb_b] = r_rd_p2_f[gsb_b];
			LUT1 #(.INIT(2'b10)) u_rdp2o (.I0(r_rd_p2[gsb_b]), .O(r_rd_p2_o[gsb_b]));
			LUT1 #(.INIT(2'b10)) u_rdp3e (.I0(r_rd_p3[gsb_b]), .O(r_rd_p3_e[gsb_b]));
			LUT1 #(.INIT(2'b10)) u_rdp3f (.I0(r_rd_p3[gsb_b]), .O(r_rd_p3_f[gsb_b]));
			assign r_rd_p3_c[gsb_b] = r_rd_p3_f[gsb_b];
			LUT1 #(.INIT(2'b10)) u_rdp3o (.I0(r_rd_p3[gsb_b]), .O(r_rd_p3_o[gsb_b]));
		end
		LUT1 #(.INIT(2'b10)) u_rwde (.I0(r_wide), .O(r_wide_e));
		LUT1 #(.INIT(2'b10)) u_rwdf (.I0(r_wide), .O(r_wide_f));
		assign r_wide_c = r_wide_f;
		LUT1 #(.INIT(2'b10)) u_rwdo (.I0(r_wide), .O(r_wide_o));
		for (gsb_b = 0; gsb_b < WARP_W; gsb_b = gsb_b + 1) begin : g_sb_wbuf
			LUT1 #(.INIT(2'b10)) u_rwe (.I0(r_warp[gsb_b]), .O(r_warp_e[gsb_b]));
			LUT1 #(.INIT(2'b10)) u_rwf (.I0(r_warp[gsb_b]), .O(r_warp_f[gsb_b]));
			LUT1 #(.INIT(2'b10)) u_rwc  (.I0(r_warp[gsb_b]), .O(r_warp_c[gsb_b]));
			LUT1 #(.INIT(2'b10)) u_rwc1 (.I0(r_warp[gsb_b]), .O(r_warp_c1[gsb_b]));
			LUT1 #(.INIT(2'b10)) u_rww (.I0(r_warp[gsb_b]), .O(r_warp_w[gsb_b]));
		end
		for (gsb_b = 0; gsb_b < SB_ENTRIES; gsb_b = gsb_b + 1) begin : g_sb_evbuf
			LUT1 #(.INIT(2'b10)) u_evh (.I0(w_ev_r[gsb_b]), .O(w_ev_r_hit[gsb_b]));
			LUT1 #(.INIT(2'b10)) u_evf (.I0(w_ev_r[gsb_b]), .O(w_ev_r_free[gsb_b]));
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		genvar gsb_b;
		for (gsb_b = 0; gsb_b < 6; gsb_b = gsb_b + 1) begin : g_sb_rbuf
			assign r_rs1_e[gsb_b] = r_rs1[gsb_b];
			assign r_rs1_f[gsb_b] = r_rs1[gsb_b];
			assign r_rs1_c[gsb_b] = r_rs1[gsb_b];
			assign r_rs2_e[gsb_b] = r_rs2[gsb_b];
			assign r_rs2_f[gsb_b] = r_rs2[gsb_b];
			assign r_rs2_c[gsb_b] = r_rs2[gsb_b];
			assign r_rs3_e[gsb_b] = r_rs3[gsb_b];
			assign r_rs3_f[gsb_b] = r_rs3[gsb_b];
			assign r_rs3_c[gsb_b] = r_rs3[gsb_b];
			assign r_rs1p_e[gsb_b] = r_rs1p[gsb_b];
			assign r_rs1p_f[gsb_b] = r_rs1p[gsb_b];
			assign r_rs1p_c[gsb_b] = r_rs1p[gsb_b];
			assign r_rs3p_e[gsb_b] = r_rs3p[gsb_b];
			assign r_rs3p_f[gsb_b] = r_rs3p[gsb_b];
			assign r_rs3p_c[gsb_b] = r_rs3p[gsb_b];
			assign r_rd_e[gsb_b] = r_rd[gsb_b];
			assign r_rd_f[gsb_b] = r_rd[gsb_b];
			assign r_rd_c[gsb_b] = r_rd[gsb_b];
			assign r_rd_o[gsb_b] = r_rd[gsb_b];
			assign r_rd_p1_e[gsb_b] = r_rd_p1[gsb_b];
			assign r_rd_p1_f[gsb_b] = r_rd_p1[gsb_b];
			assign r_rd_p1_c[gsb_b] = r_rd_p1[gsb_b];
			assign r_rd_p1_o[gsb_b] = r_rd_p1[gsb_b];
			assign r_rd_p2_e[gsb_b] = r_rd_p2[gsb_b];
			assign r_rd_p2_f[gsb_b] = r_rd_p2[gsb_b];
			assign r_rd_p2_c[gsb_b] = r_rd_p2[gsb_b];
			assign r_rd_p2_o[gsb_b] = r_rd_p2[gsb_b];
			assign r_rd_p3_e[gsb_b] = r_rd_p3[gsb_b];
			assign r_rd_p3_f[gsb_b] = r_rd_p3[gsb_b];
			assign r_rd_p3_c[gsb_b] = r_rd_p3[gsb_b];
			assign r_rd_p3_o[gsb_b] = r_rd_p3[gsb_b];
		end
		assign r_wide_e = r_wide;
		assign r_wide_f = r_wide;
		assign r_wide_c = r_wide;
		assign r_wide_o = r_wide;
		for (gsb_b = 0; gsb_b < WARP_W; gsb_b = gsb_b + 1) begin : g_sb_wbuf
			assign r_warp_e[gsb_b] = r_warp[gsb_b];
			assign r_warp_f[gsb_b] = r_warp[gsb_b];
			assign r_warp_c[gsb_b] = r_warp[gsb_b];
			assign r_warp_c1[gsb_b] = r_warp[gsb_b];
			assign r_warp_w[gsb_b] = r_warp[gsb_b];
		end
		for (gsb_b = 0; gsb_b < SB_ENTRIES; gsb_b = gsb_b + 1) begin : g_sb_evbuf
			assign w_ev_r_hit[gsb_b] = w_ev_r[gsb_b];
			assign w_ev_r_free[gsb_b] = w_ev_r[gsb_b];
		end
`else
		reg [5:0] r_rs1_e_r, r_rs1_e1_r, r_rs1_f_r, r_rs1_c_r, r_rs2_e_r, r_rs2_e1_r, r_rs2_f_r, r_rs2_c_r, r_rs3_e_r, r_rs3_e1_r, r_rs3_f_r, r_rs3_c_r;
		reg [5:0] r_rs1p_e_r, r_rs1p_e1_r, r_rs1p_f_r, r_rs1p_c_r, r_rs3p_e_r, r_rs3p_e1_r, r_rs3p_f_r, r_rs3p_c_r;
		reg [5:0] r_rd_e_r, r_rd_e1_r, r_rd_f_r, r_rd_c_r;
		wire [5:0] r_rd_e1 = r_rd_e1_r, r_rs1_e1 = r_rs1_e1_r, r_rs2_e1 = r_rs2_e1_r, r_rs3_e1 = r_rs3_e1_r, r_rs1p_e1 = r_rs1p_e1_r, r_rs3p_e1 = r_rs3p_e1_r;
		reg [5:0] r_rd_p1_e_r, r_rd_p1_f_r, r_rd_p1_c_r;
		reg [5:0] r_rd_p2_e_r, r_rd_p2_f_r, r_rd_p2_c_r;
		reg [5:0] r_rd_p3_e_r, r_rd_p3_f_r, r_rd_p3_c_r;
		reg [23:0] r_rd_ob, r_rd_p1_ob, r_rd_p2_ob, r_rd_p3_ob;
		reg [3:0]  r_wide_ob;
		reg r_wide_e_r, r_wide_f_r, r_wide_c_r;
		reg [WARP_W-1:0] r_warp_e_r, r_warp_f_r, r_warp_c_r, r_warp_c1_r, r_warp_w_r;
		reg [SB_ENTRIES-1:0] w_ev_r_hit_r, w_ev_r_free_r, w_ev_r_alloc_r, w_ev_r_alloc_hi_r;

		assign r_rs1_e = r_rs1_e_r;   assign r_rs1_f = r_rs1_f_r;   assign r_rs1_c = r_rs1_c_r;
		assign r_rs2_e = r_rs2_e_r;   assign r_rs2_f = r_rs2_f_r;   assign r_rs2_c = r_rs2_c_r;
		assign r_rs3_e = r_rs3_e_r;   assign r_rs3_f = r_rs3_f_r;   assign r_rs3_c = r_rs3_c_r;
		assign r_rs1p_e = r_rs1p_e_r; assign r_rs1p_f = r_rs1p_f_r; assign r_rs1p_c = r_rs1p_c_r;
		assign r_rs3p_e = r_rs3p_e_r; assign r_rs3p_f = r_rs3p_f_r; assign r_rs3p_c = r_rs3p_c_r;
		assign r_rd_e = r_rd_e_r;     assign r_rd_f = r_rd_f_r;     assign r_rd_c = r_rd_c_r;     assign r_rd_o = r_rd_ob[5:0];
		assign r_rd_p1_e = r_rd_p1_e_r; assign r_rd_p1_f = r_rd_p1_f_r; assign r_rd_p1_c = r_rd_p1_c_r; assign r_rd_p1_o = r_rd_p1_ob[5:0];
		assign r_rd_p2_e = r_rd_p2_e_r; assign r_rd_p2_f = r_rd_p2_f_r; assign r_rd_p2_c = r_rd_p2_c_r; assign r_rd_p2_o = r_rd_p2_ob[5:0];
		assign r_rd_p3_e = r_rd_p3_e_r; assign r_rd_p3_f = r_rd_p3_f_r; assign r_rd_p3_c = r_rd_p3_c_r; assign r_rd_p3_o = r_rd_p3_ob[5:0];
		assign r_wide_e = r_wide_e_r; assign r_wide_f = r_wide_f_r; assign r_wide_c = r_wide_c_r; assign r_wide_o = r_wide_ob[0];

		assign r_warp_e = r_warp_e_r;
		assign r_warp_f = r_warp_f_r;
		assign r_warp_c  = r_warp_c_r;
		assign r_warp_c1 = r_warp_c1_r;
		assign r_warp_w = r_warp_w_r;

		assign w_ev_r_hit   = w_ev_r_hit_r;
		assign w_ev_r_free  = w_ev_r_free_r;
`endif
`ifndef SYNTH_ASIC
		assign w_ev_r_alloc = w_ev_r;
`else
		assign w_ev_r_alloc = w_ev_r_alloc_r;
`endif
`ifdef SYNTH_KINTEX7
		wire [5:0] r_rd_e1 = r_rd_e, r_rs1_e1 = r_rs1_e, r_rs2_e1 = r_rs2_e, r_rs3_e1 = r_rs3_e, r_rs1p_e1 = r_rs1p_e, r_rs3p_e1 = r_rs3p_e;
		wire [SB_ENTRIES-1:0] w_ev_r_alloc_hi_r = w_ev_r_alloc;
`elsif SYNTH_KINTEX_ULTRASCALE
		wire [5:0] r_rd_e1 = r_rd_e, r_rs1_e1 = r_rs1_e, r_rs2_e1 = r_rs2_e, r_rs3_e1 = r_rs3_e, r_rs1p_e1 = r_rs1p_e, r_rs3p_e1 = r_rs3p_e;
		wire [SB_ENTRIES-1:0] w_ev_r_alloc_hi_r = w_ev_r_alloc;
`endif

		reg [SB_ENTRIES*6-1:0] w_er0_r, w_er1_r, w_er2_r, w_er3_r;
		reg [SB_ENTRIES-1:0]   w_ewd_r;
		reg [CNT_W-1:0]        w_rcm_r, w_rct_r, w_rcx_r;

		/* Stage 1 -> 2 registers */
		reg [SB_ENTRIES-1:0] r_ehit_r12, r_ehit_r345, r_ehit_w;
		reg                  r_have_free;
		reg [SBE_W:0]        r_free_e;
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg [NE-1:0] r_alloc_mask;
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg [NE-1:0] r_alloc_mask_hi;
		reg                  r_cnt_wait, r_cnt_full;
		reg [NIF-1:0]        r_f_hit_r12, r_f_hit_r345w;
		reg [NSC-1:0]        r_c_hit_r12, r_c_hit_r345w;
		reg                  r_rel_s1, r_rel_s2;

		reg [SBE_W:0] w_free_e_s1;
		integer s1j;
		always @(*) begin
			w_free_e_s1 = {(SBE_W+1){1'b1}};
			for (s1j = SB_ENTRIES - 1; s1j >= 0; s1j = s1j - 1)
				if (!w_ev_r_free[s1j])
					w_free_e_s1 = s1j[SBE_W:0];
		end

		/* Stage 2 -> 3 registers (OR-reduction & replay/issue flags) */
		reg r_hz_long_r, r_hz_short_r;
		reg r_replay_long_r, r_replay_eff_r, r_replay_r, r_no_issue_r, r_fast_ready_r;
		reg r_ill_st3, r_wc_kind_st3, r_rel_s3;

		wire hz_long_s2 = (|r_ehit_r12) || (|r_ehit_r345) || (|r_ehit_w);
		wire hz_short_s2 = (|r_f_hit_r12) || (|r_f_hit_r345w) || (|r_c_hit_r12) || (|r_c_hit_r345w);
		wire replay_long_s2 = !ill && (hz_long_s2 || r_cnt_full || (need_e && !r_have_free));
		wire replay_eff_s2 = replay_long_s2 || ((is_fence || is_end) && r_cnt_wait);
		wire replay_s2 = replay_long_s2 || (!is_long && r_cnt_wait);
		wire no_issue_s2 = ill || is_nop || is_wait || replay_eff_s2;
		wire fast_ready_s2 = ill || is_nop || is_wait;

`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg [1:0] st_issue_s0 [0:5];
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		reg [1:0] st_issue_s1 [0:3];
		wire s2_en = (st_issue == 2'd2);

		wire s0_we_0, s0_we_0e, s0_we_0h, s0_we_0f, s0_we_0c, s0_we_0d, s0_we_0g, s0_we_1, s0_we_1e, s0_we_1h, s0_we_1f, s0_we_1c, s0_we_1d, s0_we_2, s0_we_2e, s0_we_2h, s0_we_2f;
		wire s0_we_3, s0_we_3e, s0_we_3f, s0_we_4, s0_we_4e, s0_we_4f, s0_we_5, s0_we_5b, s0_we_6, s0_we_7, s0_we_7b, s0_we_7b2, s0_we_7b3, s0_we_7c;
		wire s0_we_o0, s0_we_o1, s0_we_o2, s0_we_o3, s0_we_p0, s0_we_p1, s0_we_p2, s0_we_p3;
		wire s0_we_8a, s0_we_8b, s0_we_8c, s0_we_8d, s0_we_9a, s0_we_9b, s0_we_9c, s0_we_9d;
		wire s0_we_10a, s0_we_10b, s0_we_10c, s0_we_10d, s0_we_11a, s0_we_11b, s0_we_11c, s0_we_11d;
		wire s0_we_cnt, s0_we_cnt_a, s0_we_cnt_b;

		wire s1_we_0, s1_we_1, s1_we_2a, s1_we_2b, s1_we_2c, s1_we_2d;
		wire s1_we_3a, s1_we_3b, s1_we_3c, s1_we_3d, s1_we_4, s1_we_5, s1_we_5b, s1_we_6, s1_we_6b;
		wire s0_en = u_valid && (st_issue == 2'd0) && !rst_p;
		wire s1_en = u_valid && (st_issue == 2'd1) && !rst_p;

`ifdef SYNTH_KINTEX7
		LUT1 #(.INIT(2'b10)) u_s0w0   (.I0(s0_en), .O(s0_we_0));
		LUT1 #(.INIT(2'b10)) u_s0w1   (.I0(s0_en), .O(s0_we_1));
		LUT1 #(.INIT(2'b10)) u_s0w2   (.I0(s0_en), .O(s0_we_2));
		LUT1 #(.INIT(2'b10)) u_s0w3   (.I0(s0_en), .O(s0_we_3));
		LUT1 #(.INIT(2'b10)) u_s0w4   (.I0(s0_en), .O(s0_we_4));
		LUT1 #(.INIT(2'b10)) u_s0w5   (.I0(s0_en), .O(s0_we_5));
		LUT1 #(.INIT(2'b10)) u_s0w6   (.I0(s0_en), .O(s0_we_6));
		LUT1 #(.INIT(2'b10)) u_s0w7   (.I0(s0_en), .O(s0_we_7));
		LUT1 #(.INIT(2'b10)) u_s0w8a  (.I0(s0_en), .O(s0_we_8a));
		LUT1 #(.INIT(2'b10)) u_s0w8b  (.I0(s0_en), .O(s0_we_8b));
		LUT1 #(.INIT(2'b10)) u_s0w9a  (.I0(s0_en), .O(s0_we_9a));
		LUT1 #(.INIT(2'b10)) u_s0w9b  (.I0(s0_en), .O(s0_we_9b));
		LUT1 #(.INIT(2'b10)) u_s0w10a (.I0(s0_en), .O(s0_we_10a));
		LUT1 #(.INIT(2'b10)) u_s0w10b (.I0(s0_en), .O(s0_we_10b));
		LUT1 #(.INIT(2'b10)) u_s0w11a (.I0(s0_en), .O(s0_we_11a));
		LUT1 #(.INIT(2'b10)) u_s0w11b (.I0(s0_en), .O(s0_we_11b));
		LUT1 #(.INIT(2'b10)) u_s0wcnt (.I0(s0_en), .O(s0_we_cnt));
		LUT1 #(.INIT(2'b10)) u_s1w0   (.I0(s1_en), .O(s1_we_0));
		LUT1 #(.INIT(2'b10)) u_s1w1   (.I0(s1_en), .O(s1_we_1));
		LUT1 #(.INIT(2'b10)) u_s1w2a  (.I0(s1_en), .O(s1_we_2a));
		LUT1 #(.INIT(2'b10)) u_s1w2b  (.I0(s1_en), .O(s1_we_2b));
		LUT1 #(.INIT(2'b10)) u_s1w3a  (.I0(s1_en), .O(s1_we_3a));
		LUT1 #(.INIT(2'b10)) u_s1w3b  (.I0(s1_en), .O(s1_we_3b));
		LUT1 #(.INIT(2'b10)) u_s1w4   (.I0(s1_en), .O(s1_we_4));
		LUT1 #(.INIT(2'b10)) u_s1w5   (.I0(s1_en), .O(s1_we_5));
		LUT1 #(.INIT(2'b10)) u_s1w6   (.I0(s1_en), .O(s1_we_6));
		assign s0_we_4e    = s0_we_4;
		assign s0_we_7b3   = s0_we_7;
		assign s0_we_8c    = s0_we_8a;
		assign s0_we_8d    = s0_we_8b;
		assign s0_we_9c    = s0_we_9a;
		assign s0_we_9d    = s0_we_9b;
		assign s0_we_10c   = s0_we_10a;
		assign s0_we_10d   = s0_we_10b;
		assign s0_we_11c   = s0_we_11a;
		assign s0_we_11d   = s0_we_11b;
		assign s0_we_cnt_a = s0_we_cnt;
		assign s0_we_cnt_b = s0_we_cnt;
		assign s1_we_2c    = s1_we_2a;
		assign s1_we_2d    = s1_we_2b;
		assign s1_we_3c    = s1_we_3a;
		assign s1_we_3d    = s1_we_3b;
		assign s1_we_5b    = s1_we_5;
		assign s1_we_6b    = s1_we_6;
`elsif SYNTH_KINTEX_ULTRASCALE
		assign s0_we_0 = s0_en;
		assign s0_we_1 = s0_en;
		assign s0_we_2 = s0_en;
		assign s0_we_3 = s0_en;
		assign s0_we_4 = s0_en;
		assign s0_we_5 = s0_en;
		assign s0_we_6 = s0_en;
		assign s0_we_7 = s0_en;
		assign s0_we_8a = s0_en;
		assign s0_we_8b = s0_en;
		assign s0_we_9a = s0_en;
		assign s0_we_9b = s0_en;
		assign s0_we_10a = s0_en;
		assign s0_we_10b = s0_en;
		assign s0_we_11a = s0_en;
		assign s0_we_11b = s0_en;
		assign s0_we_cnt = s0_en;
		assign s1_we_0 = s1_en;
		assign s1_we_1 = s1_en;
		assign s1_we_2a = s1_en;
		assign s1_we_2b = s1_en;
		assign s1_we_3a = s1_en;
		assign s1_we_3b = s1_en;
		assign s1_we_4 = s1_en;
		assign s1_we_5 = s1_en;
		assign s1_we_6 = s1_en;
		assign s0_we_4e    = s0_en;
		assign s0_we_7b3   = s0_en;
		assign s0_we_8c    = s0_en;
		assign s0_we_8d    = s0_en;
		assign s0_we_9c    = s0_en;
		assign s0_we_9d    = s0_en;
		assign s0_we_10c   = s0_en;
		assign s0_we_10d   = s0_en;
		assign s0_we_11c   = s0_en;
		assign s0_we_11d   = s0_en;
		assign s0_we_cnt_a = s0_en;
		assign s0_we_cnt_b = s0_en;
		assign s1_we_2c    = s1_en;
		assign s1_we_2d    = s1_en;
		assign s1_we_3c    = s1_en;
		assign s1_we_3d    = s1_en;
		assign s1_we_5b    = s1_en;
		assign s1_we_6b    = s1_en;
`else
		wire st_s0_eq0 = (st_issue_s0[0] == 2'd0);
		wire st_s0_eq1 = (st_issue_s0[1] == 2'd0);
		wire st_s0_eq2 = (st_issue_s0[2] == 2'd0);
		wire st_s0_eq3 = (st_issue_s0[3] == 2'd0);
		wire st_s0_eq4 = (st_issue_s0[4] == 2'd0);
		wire st_s0_eq5 = (st_issue_s0[5] == 2'd0);
		wire st_s1_eq0 = (st_issue_s1[0] == 2'd1);
		wire st_s1_eq1 = (st_issue_s1[1] == 2'd1);
		wire st_s1_eq2 = (st_issue_s1[2] == 2'd1);
		wire st_s1_eq3 = (st_issue_s1[3] == 2'd1);

		assign s0_we_0     = st_s0_eq0;
		assign s0_we_0e    = st_s0_eq0;
		assign s0_we_0h    = st_s0_eq0;
		assign s0_we_0f    = st_s0_eq0;
		assign s0_we_0c    = st_s0_eq0;
		assign s0_we_0d    = st_s0_eq0;
		assign s0_we_0g    = st_s0_eq0;
		assign s0_we_1     = st_s0_eq0;
		assign s0_we_1e    = st_s0_eq0;
		assign s0_we_1h    = st_s0_eq0;
		assign s0_we_1f    = st_s0_eq0;
		assign s0_we_1c    = st_s0_eq1;
		assign s0_we_1d    = st_s0_eq1;
		assign s0_we_2     = st_s0_eq1;
		assign s0_we_2e    = st_s0_eq1;
		assign s0_we_2h    = st_s0_eq1;
		assign s0_we_2f    = st_s0_eq1;
		assign s0_we_3     = st_s0_eq1;
		assign s0_we_3e    = st_s0_eq1;
		assign s0_we_3f    = st_s0_eq1;
		assign s0_we_4     = st_s0_eq2;
		assign s0_we_4e    = st_s0_eq2;
		assign s0_we_4f    = st_s0_eq2;
		assign s0_we_5     = st_s0_eq2;
		assign s0_we_5b    = st_s0_eq2;
		assign s0_we_6     = st_s0_eq2;
		assign s0_we_7     = st_s0_eq2;
		assign s0_we_7c    = st_s0_eq2;
		assign s0_we_7b    = st_s0_eq3;
		assign s0_we_7b2   = st_s0_eq3;
		assign s0_we_7b3   = st_s0_eq3;
		assign s0_we_o0    = st_s0_eq3;
		assign s0_we_o1    = st_s0_eq3;
		assign s0_we_o2    = st_s0_eq3;
		assign s0_we_o3    = st_s0_eq3;
		assign s0_we_p0    = st_s0_eq3;
		assign s0_we_p1    = st_s0_eq3;
		assign s0_we_p2    = st_s0_eq4;
		assign s0_we_p3    = st_s0_eq4;
		assign s0_we_8a    = st_s0_eq4;
		assign s0_we_8c    = st_s0_eq4;
		assign s0_we_8b    = st_s0_eq4;
		assign s0_we_8d    = st_s0_eq4;
		assign s0_we_9a    = st_s0_eq4;
		assign s0_we_9c    = st_s0_eq4;
		assign s0_we_9b    = st_s0_eq4;
		assign s0_we_9d    = st_s0_eq4;
		assign s0_we_10a   = st_s0_eq5;
		assign s0_we_10c   = st_s0_eq5;
		assign s0_we_10b   = st_s0_eq5;
		assign s0_we_10d   = st_s0_eq5;
		assign s0_we_11a   = st_s0_eq5;
		assign s0_we_11c   = st_s0_eq5;
		assign s0_we_11b   = st_s0_eq5;
		assign s0_we_11d   = st_s0_eq5;
		assign s0_we_cnt   = st_s0_eq5;
		assign s0_we_cnt_a = st_s0_eq5;
		assign s0_we_cnt_b = st_s0_eq5;

		assign s1_we_0  = st_s1_eq0;
		assign s1_we_1  = st_s1_eq0;
		assign s1_we_2a = st_s1_eq0;
		assign s1_we_2b = st_s1_eq0;
		assign s1_we_2c = st_s1_eq1;
		assign s1_we_2d = st_s1_eq1;
		assign s1_we_3a = st_s1_eq1;
		assign s1_we_3b = st_s1_eq1;
		assign s1_we_3c = st_s1_eq2;
		assign s1_we_3d = st_s1_eq2;
		assign s1_we_4  = st_s1_eq2;
		assign s1_we_5  = st_s1_eq3;
		assign s1_we_5b = st_s1_eq3;
		assign s1_we_6  = st_s1_eq3;
		assign s1_we_6b = st_s1_eq3;
`endif

		integer sw, sj, sm;
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				st_issue    <= 2'd0;
				for (sw = 0; sw < 6; sw = sw + 1) st_issue_s0[sw] <= 2'd0;
				for (sw = 0; sw < 4; sw = sw + 1) st_issue_s1[sw] <= 2'd0;
			end else if (sess_abort) begin
				st_issue    <= 2'd0;
				for (sw = 0; sw < 6; sw = sw + 1) st_issue_s0[sw] <= 2'd0;
				for (sw = 0; sw < 4; sw = sw + 1) st_issue_s1[sw] <= 2'd0;
			end else begin
				if (!u_valid) begin
					st_issue <= 2'd0;
					for (sw = 0; sw < 6; sw = sw + 1) st_issue_s0[sw] <= 2'd0;
					for (sw = 0; sw < 4; sw = sw + 1) st_issue_s1[sw] <= 2'd0;
				end else if (st_issue == 2'd0) begin
					st_issue <= 2'd1;
					for (sw = 0; sw < 6; sw = sw + 1) st_issue_s0[sw] <= 2'd1;
					for (sw = 0; sw < 4; sw = sw + 1) st_issue_s1[sw] <= 2'd1;
				end else if (st_issue == 2'd1) begin
					st_issue <= 2'd2;
					for (sw = 0; sw < 6; sw = sw + 1) st_issue_s0[sw] <= 2'd2;
					for (sw = 0; sw < 4; sw = sw + 1) st_issue_s1[sw] <= 2'd2;
				end else if (st_issue == 2'd2) begin
					st_issue <= 2'd3;
					for (sw = 0; sw < 6; sw = sw + 1) st_issue_s0[sw] <= 2'd3;
					for (sw = 0; sw < 4; sw = sw + 1) st_issue_s1[sw] <= 2'd3;
				end else begin
					st_issue <= 2'd0;
					for (sw = 0; sw < 6; sw = sw + 1) st_issue_s0[sw] <= 2'd0;
					for (sw = 0; sw < 4; sw = sw + 1) st_issue_s1[sw] <= 2'd0;
				end
			end
		end

		wire [WARP_W-1:0] uw_g0    = u_warp;
		wire [WARP_W-1:0] uw_g1    = u_warp;
		wire [WARP_W-1:0] uw_7     = uw_g0;
		wire [WARP_W-1:0] uw_7c    = uw_g0;
		wire [WARP_W-1:0] uw_7b    = uw_g0;
		wire [WARP_W-1:0] uw_7b2   = uw_g0;
		wire [WARP_W-1:0] uw_7b3   = uw_g1;
		wire [WARP_W-1:0] uw_8a    = uw_g0;
		wire [WARP_W-1:0] uw_8c    = uw_g0;
		wire [WARP_W-1:0] uw_8b    = uw_g0;
		wire [WARP_W-1:0] uw_8d    = uw_g0;
		wire [WARP_W-1:0] uw_9a    = uw_g0;
		wire [WARP_W-1:0] uw_9c    = uw_g0;
		wire [WARP_W-1:0] uw_9b    = uw_g0;
		wire [WARP_W-1:0] uw_9d    = uw_g0;
		wire [WARP_W-1:0] uw_10a   = uw_g1;
		wire [WARP_W-1:0] uw_10c   = uw_g1;
		wire [WARP_W-1:0] uw_10b   = uw_g1;
		wire [WARP_W-1:0] uw_10d   = uw_g1;
		wire [WARP_W-1:0] uw_11a   = uw_g1;
		wire [WARP_W-1:0] uw_11c   = uw_g1;
		wire [WARP_W-1:0] uw_11b   = uw_g1;
		wire [WARP_W-1:0] uw_11d   = uw_g1;
		wire [WARP_W-1:0] uw_cnt   = uw_g1;
		wire [WARP_W-1:0] uw_cnt_a = uw_g1;
		wire [WARP_W-1:0] uw_cnt_b = uw_g1;
		wire [5:0] rd_b0    = rd[5:0];
		wire [5:0] rd_b1    = rd[5:0];
		wire [5:0] rd_c_in  = rd[5:0];
		wire [5:0] rd_p1_b0 = rd_p1;
		wire [5:0] rd_p1_b1 = rd_p1;
		wire [5:0] rd_p1_c  = rd_p1;
		wire [5:0] rd_p3_c  = rd_p3;
		wire [5:0] rd_p2_b0 = rd_p2;
		wire [5:0] rd_p2_b1 = rd_p2;
		wire [5:0] rd_p3_b0 = rd_p3;
		wire [5:0] rd_p3_b1 = rd_p3;
		wire unused_sb_post = &{1'b0, u_warp_ev, u_warp_r0, u_warp_r1, u_warp_r2, u_warp_r3, u_warp_cnt};
		always @(posedge clk) begin
			if (s0_we_0) begin
				r_rs1 <= rs1[5:0];
				r_rs2 <= rs2[5:0];
			end
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
			if (s0_we_0e) begin
				r_rs1_e_r <= rs1[5:0];
				r_rs2_e_r <= rs2[5:0];
			end
			if (s0_we_0h) begin
				r_rs1_e1_r <= rs1[5:0];
				r_rs2_e1_r <= rs2[5:0];
			end
			if (s0_we_0f) begin
				r_rs1_f_r <= rs1[5:0];
				r_rs2_f_r <= rs2[5:0];
			end
			if (s0_we_0c) begin
				r_rs1_c_r  <= rs1[5:0];
				r_rs2_c_r  <= rs2[5:0];
			end
			if (s0_we_0d) begin
				r_rs3_c_r  <= rs3[5:0];
				r_rs1p_c_r <= rs1p_lo;
			end
			if (s0_we_0g) begin
				r_rs3p_c_r <= rs3p_lo;
			end
`endif
`endif
			if (s0_we_1) begin
				r_rs3  <= rs3[5:0];
				r_rs1p <= rs1p_lo;
			end
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
			if (s0_we_1e) begin
				r_rs3_e_r  <= rs3[5:0];
				r_rs1p_e_r <= rs1p_lo;
			end
			if (s0_we_1h) begin
				r_rs3_e1_r  <= rs3[5:0];
				r_rs1p_e1_r <= rs1p_lo;
			end
			if (s0_we_1f) begin
				r_rs3_f_r  <= rs3[5:0];
				r_rs1p_f_r <= rs1p_lo;
			end
			if (s0_we_1c) begin
				r_rd_c_r    <= rd_c_in;
				r_rd_p1_c_r <= rd_p1_c;
			end
			if (s0_we_1d) begin
				r_rd_p2_c_r <= rd_p2;
				r_rd_p3_c_r <= rd_p3_c;
				r_wide_c_r  <= wide;
			end
`endif
`endif
			if (s0_we_2) begin
				r_rs3p <= rs3p_lo;
				r_rd   <= rd_b0;
			end
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
			if (s0_we_2e) begin
				r_rs3p_e_r <= rs3p_lo;
				r_rd_e_r   <= rd_b0;
			end
			if (s0_we_2h) begin
				r_rs3p_e1_r <= rs3p_lo;
				r_rd_e1_r   <= rd_b0;
			end
			if (s0_we_2f) begin
				r_rs3p_f_r <= rs3p_lo;
				r_rd_f_r   <= rd_b0;
			end
`endif
`endif
			if (s0_we_3) begin
				r_rd_p1 <= rd_p1;
				r_rd_p2 <= rd_p2;
			end
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
			if (s0_we_3e) begin
				r_rd_p1_e_r <= rd_p1;
				r_rd_p2_e_r <= rd_p2;
			end
			if (s0_we_3f) begin
				r_rd_p1_f_r <= rd_p1;
				r_rd_p2_f_r <= rd_p2;
			end
`endif
`endif
			if (s0_we_4) begin
				r_rd_p3 <= rd_p3;
				r_src1  <= src1;
				r_src2  <= src2;
				r_src3  <= src3;
				r_src4  <= src4;
				r_src5  <= src5;
				r_src6  <= src6;
				r_src7  <= src7;
				r_src8  <= src8;
				r_tex_r  <= r_tex_src;
				r_samp_r <= r_samp_src;
				r_rs2p   <= rs2p[5:0];
			end
			if (s0_we_4e) begin
				r_dst       <= dst;
				r_wide      <= wide;
				r_is_long   <= is_long;
				r_need_e    <= need_e;
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
				r_rd_p3_e_r <= rd_p3;
				r_wide_e_r  <= wide;
				r_wide_f_r  <= wide;
`endif
`endif
			end
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
			if (s0_we_4f) begin
				r_rd_p3_f_r <= rd_p3;
			end
			if (s0_we_o0) begin r_rd_ob[0*6 +: 6] <= rd_b1; r_rd_p1_ob[0*6 +: 6] <= rd_p1_b0; end
			if (s0_we_o1) begin r_rd_ob[1*6 +: 6] <= rd_b1; r_rd_p1_ob[1*6 +: 6] <= rd_p1_b0; end
			if (s0_we_o2) begin r_rd_ob[2*6 +: 6] <= rd_b1; r_rd_p1_ob[2*6 +: 6] <= rd_p1_b1; end
			if (s0_we_o3) begin r_rd_ob[3*6 +: 6] <= rd_b1; r_rd_p1_ob[3*6 +: 6] <= rd_p1_b1; end
			if (s0_we_p0) begin r_rd_p2_ob[0*6 +: 6] <= rd_p2_b0; r_rd_p3_ob[0*6 +: 6] <= rd_p3_b0; r_wide_ob[0] <= wide; end
			if (s0_we_p1) begin r_rd_p2_ob[1*6 +: 6] <= rd_p2_b0; r_rd_p3_ob[1*6 +: 6] <= rd_p3_b0; r_wide_ob[1] <= wide; end
			if (s0_we_p2) begin r_rd_p2_ob[2*6 +: 6] <= rd_p2_b1; r_rd_p3_ob[2*6 +: 6] <= rd_p3_b1; r_wide_ob[2] <= wide; end
			if (s0_we_p3) begin r_rd_p2_ob[3*6 +: 6] <= rd_p2_b1; r_rd_p3_ob[3*6 +: 6] <= rd_p3_b1; r_wide_ob[3] <= wide; end
`endif
`endif
			if (s0_we_5) begin
				r_is_wait  <= is_wait;
				r_is_fence <= is_fence;
				r_is_end   <= is_end;
				r_cls      <= cls;
				r_warp     <= u_warp_r;
				r_rel_s1   <= rel_valid && (rel_warp == u_warp_r);
			end
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
			if (s0_we_5b) begin
				r_warp_e_r  <= u_warp_r;
				r_warp_f_r  <= u_warp_r;
				r_warp_c_r  <= u_warp_r;
				r_warp_c1_r <= u_warp_r;
				r_warp_w_r  <= u_warp_r;
			end
`endif
`endif
			if (s0_we_6) begin
				r_imm12 <= imm[11:0];
			end
			if (s0_we_7) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_7 == sw[WARP_W-1:0]) begin
						w_ev_r       <= e_valid[sw*SB_ENTRIES +: SB_ENTRIES];
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
						w_ev_r_hit_r <= e_valid[sw*SB_ENTRIES +: SB_ENTRIES];
`endif
`endif
					end
				end
			end
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
			if (s0_we_7c) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_7c == sw[WARP_W-1:0]) begin
						w_ev_r_free_r <= e_valid[sw*SB_ENTRIES +: SB_ENTRIES];
					end
				end
			end
			if (s0_we_7b) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_7b == sw[WARP_W-1:0]) begin
						w_ev_r_alloc_r    <= e_valid[sw*SB_ENTRIES +: SB_ENTRIES];
					end
				end
			end
			if (s0_we_7b2) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_7b2 == sw[WARP_W-1:0]) begin
						w_ev_r_alloc_hi_r <= e_valid[sw*SB_ENTRIES +: SB_ENTRIES];
					end
				end
			end
`endif
`endif
			if (s0_we_7b3) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_7b3 == sw[WARP_W-1:0]) begin
						w_ewd_r           <= e_wide[sw*SB_ENTRIES +: SB_ENTRIES];
					end
				end
			end
			if (s0_we_8a) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_8a == sw[WARP_W-1:0]) begin
						w_er0_r[SB_ENTRIES*3/2-1:0] <= e_r0[sw*SB_ENTRIES*6 +: SB_ENTRIES*3/2];
					end
				end
			end
			if (s0_we_8c) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_8c == sw[WARP_W-1:0]) begin
						w_er0_r[SB_ENTRIES*3-1:SB_ENTRIES*3/2] <= e_r0[sw*SB_ENTRIES*6 + SB_ENTRIES*3/2 +: SB_ENTRIES*3/2];
					end
				end
			end
			if (s0_we_8b) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_8b == sw[WARP_W-1:0]) begin
						w_er0_r[SB_ENTRIES*9/2-1:SB_ENTRIES*3] <= e_r0[sw*SB_ENTRIES*6 + SB_ENTRIES*3 +: SB_ENTRIES*3/2];
					end
				end
			end
			if (s0_we_8d) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_8d == sw[WARP_W-1:0]) begin
						w_er0_r[SB_ENTRIES*6-1:SB_ENTRIES*9/2] <= e_r0[sw*SB_ENTRIES*6 + SB_ENTRIES*9/2 +: SB_ENTRIES*3/2];
					end
				end
			end
			if (s0_we_9a) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_9a == sw[WARP_W-1:0]) begin
						w_er1_r[SB_ENTRIES*3/2-1:0] <= e_r1[sw*SB_ENTRIES*6 +: SB_ENTRIES*3/2];
					end
				end
			end
			if (s0_we_9c) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_9c == sw[WARP_W-1:0]) begin
						w_er1_r[SB_ENTRIES*3-1:SB_ENTRIES*3/2] <= e_r1[sw*SB_ENTRIES*6 + SB_ENTRIES*3/2 +: SB_ENTRIES*3/2];
					end
				end
			end
			if (s0_we_9b) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_9b == sw[WARP_W-1:0]) begin
						w_er1_r[SB_ENTRIES*9/2-1:SB_ENTRIES*3] <= e_r1[sw*SB_ENTRIES*6 + SB_ENTRIES*3 +: SB_ENTRIES*3/2];
					end
				end
			end
			if (s0_we_9d) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_9d == sw[WARP_W-1:0]) begin
						w_er1_r[SB_ENTRIES*6-1:SB_ENTRIES*9/2] <= e_r1[sw*SB_ENTRIES*6 + SB_ENTRIES*9/2 +: SB_ENTRIES*3/2];
					end
				end
			end
			if (s0_we_10a) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_10a == sw[WARP_W-1:0]) begin
						w_er2_r[SB_ENTRIES*3/2-1:0] <= e_r2[sw*SB_ENTRIES*6 +: SB_ENTRIES*3/2];
					end
				end
			end
			if (s0_we_10c) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_10c == sw[WARP_W-1:0]) begin
						w_er2_r[SB_ENTRIES*3-1:SB_ENTRIES*3/2] <= e_r2[sw*SB_ENTRIES*6 + SB_ENTRIES*3/2 +: SB_ENTRIES*3/2];
					end
				end
			end
			if (s0_we_10b) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_10b == sw[WARP_W-1:0]) begin
						w_er2_r[SB_ENTRIES*9/2-1:SB_ENTRIES*3] <= e_r2[sw*SB_ENTRIES*6 + SB_ENTRIES*3 +: SB_ENTRIES*3/2];
					end
				end
			end
			if (s0_we_10d) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_10d == sw[WARP_W-1:0]) begin
						w_er2_r[SB_ENTRIES*6-1:SB_ENTRIES*9/2] <= e_r2[sw*SB_ENTRIES*6 + SB_ENTRIES*9/2 +: SB_ENTRIES*3/2];
					end
				end
			end
			if (s0_we_11a) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_11a == sw[WARP_W-1:0]) begin
						w_er3_r[SB_ENTRIES*3/2-1:0] <= e_r3[sw*SB_ENTRIES*6 +: SB_ENTRIES*3/2];
					end
				end
			end
			if (s0_we_11c) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_11c == sw[WARP_W-1:0]) begin
						w_er3_r[SB_ENTRIES*3-1:SB_ENTRIES*3/2] <= e_r3[sw*SB_ENTRIES*6 + SB_ENTRIES*3/2 +: SB_ENTRIES*3/2];
					end
				end
			end
			if (s0_we_11b) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_11b == sw[WARP_W-1:0]) begin
						w_er3_r[SB_ENTRIES*9/2-1:SB_ENTRIES*3] <= e_r3[sw*SB_ENTRIES*6 + SB_ENTRIES*3 +: SB_ENTRIES*3/2];
					end
				end
			end
			if (s0_we_11d) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_11d == sw[WARP_W-1:0]) begin
						w_er3_r[SB_ENTRIES*6-1:SB_ENTRIES*9/2] <= e_r3[sw*SB_ENTRIES*6 + SB_ENTRIES*9/2 +: SB_ENTRIES*3/2];
					end
				end
			end
			if (s0_we_cnt) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_cnt == sw[WARP_W-1:0]) begin
						w_rcm_r <= cm[sw*CNT_W +: CNT_W];
					end
				end
			end
			if (s0_we_cnt_a) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_cnt_a == sw[WARP_W-1:0]) begin
						w_rct_r <= ct[sw*CNT_W +: CNT_W];
					end
				end
			end
			if (s0_we_cnt_b) begin
				for (sw = 0; sw < NWARPS; sw = sw + 1) begin
					if (uw_cnt_b == sw[WARP_W-1:0]) begin
						w_rcx_r <= cx[sw*CNT_W +: CNT_W];
					end
				end
			end

			if (s1_we_0) begin
				r_rel_s2 <= r_rel_s1 || (rel_valid && (rel_warp == r_warp_w));
				for (sj = 0; sj < SB_ENTRIES; sj = sj + 1) begin
					r_ehit_r12[sj] <= w_ev_r_hit[sj] && (
						(r_src1 && hit_entry((sj < (SB_ENTRIES / 2)) ? r_rs1_e : r_rs1_e1, w_er0_r[sj*6 +: 6], w_er1_r[sj*6 +: 6], w_er2_r[sj*6 +: 6], w_er3_r[sj*6 +: 6], w_ewd_r[sj])) ||
						(r_src2 && hit_entry((sj < (SB_ENTRIES / 2)) ? r_rs2_e : r_rs2_e1, w_er0_r[sj*6 +: 6], w_er1_r[sj*6 +: 6], w_er2_r[sj*6 +: 6], w_er3_r[sj*6 +: 6], w_ewd_r[sj]))
					);
					r_ehit_r345[sj] <= w_ev_r_hit[sj] && (
						(r_src3 && hit_entry((sj < (SB_ENTRIES / 2)) ? r_rs3_e  : r_rs3_e1,  w_er0_r[sj*6 +: 6], w_er1_r[sj*6 +: 6], w_er2_r[sj*6 +: 6], w_er3_r[sj*6 +: 6], w_ewd_r[sj])) ||
						(r_src4 && hit_entry((sj < (SB_ENTRIES / 2)) ? r_rs1p_e : r_rs1p_e1, w_er0_r[sj*6 +: 6], w_er1_r[sj*6 +: 6], w_er2_r[sj*6 +: 6], w_er3_r[sj*6 +: 6], w_ewd_r[sj])) ||
						(r_src5 && hit_entry((sj < (SB_ENTRIES / 2)) ? r_rs3p_e : r_rs3p_e1, w_er0_r[sj*6 +: 6], w_er1_r[sj*6 +: 6], w_er2_r[sj*6 +: 6], w_er3_r[sj*6 +: 6], w_ewd_r[sj])) ||
						(r_src6 && hit_entry(r_tex_r,  w_er0_r[sj*6 +: 6], w_er1_r[sj*6 +: 6], w_er2_r[sj*6 +: 6], w_er3_r[sj*6 +: 6], w_ewd_r[sj])) ||
						(r_src7 && hit_entry(r_samp_r, w_er0_r[sj*6 +: 6], w_er1_r[sj*6 +: 6], w_er2_r[sj*6 +: 6], w_er3_r[sj*6 +: 6], w_ewd_r[sj])) ||
						(r_src8 && hit_entry(r_rs2p,   w_er0_r[sj*6 +: 6], w_er1_r[sj*6 +: 6], w_er2_r[sj*6 +: 6], w_er3_r[sj*6 +: 6], w_ewd_r[sj]))
					);
					r_ehit_w[sj] <= w_ev_r_hit[sj] && r_dst && (
						(w_er0_r[sj*6 +: 6] == ((sj < (SB_ENTRIES / 2)) ? r_rd_e : r_rd_e1)) ||
						(r_wide_e && (w_er0_r[sj*6 +: 6] == r_rd_p1_e || w_er0_r[sj*6 +: 6] == r_rd_p2_e || w_er0_r[sj*6 +: 6] == r_rd_p3_e)) ||
						(w_ewd_r[sj] && (((sj < (SB_ENTRIES / 2)) ? r_rd_e : r_rd_e1) == w_er1_r[sj*6 +: 6] || ((sj < (SB_ENTRIES / 2)) ? r_rd_e : r_rd_e1) == w_er2_r[sj*6 +: 6] || ((sj < (SB_ENTRIES / 2)) ? r_rd_e : r_rd_e1) == w_er3_r[sj*6 +: 6]))
					);
				end
			end
			if (s1_we_1) begin
				r_have_free <= ~(&w_ev_r_free);
				r_free_e    <= w_free_e_s1;
				r_cnt_wait <= (r_is_wait && !((w_rcm_r <= {2'd0, r_imm12[3:0]}) && (w_rct_r <= {2'd0, r_imm12[7:4]}) && (w_rcx_r <= {2'd0, r_imm12[11:8]}))) ||
					(r_is_fence && r_imm12[0] && (w_rcm_r != 0)) ||
					(r_is_end && (w_rcm_r != 0 || w_rct_r != 0 || w_rcx_r != 0));
				r_cnt_full <= r_is_long && (
					(r_cls == ATG_CLS_M && w_rcm_r == {CNT_W{1'b1}}) ||
					(r_cls == ATG_CLS_T && w_rct_r == {CNT_W{1'b1}}) ||
					(r_cls == ATG_CLS_X && w_rcx_r == {CNT_W{1'b1}})
				);
			end
			if (s1_we_2a) begin
				for (sw = 0; sw < NE/4; sw = sw + 1)
					r_alloc_mask[sw] <= r_need_e && !w_ev_r_alloc[sw[SBE_W-1:0]] && (w_free_e_s1[SBE_W-1:0] == sw[SBE_W-1:0]) && (r_warp_e == sw[NE_W-1:SBE_W]);
			end
			if (s1_we_2b) begin
				for (sw = NE/4; sw < NE/2; sw = sw + 1)
					r_alloc_mask[sw] <= r_need_e && !w_ev_r_alloc[sw[SBE_W-1:0]] && (w_free_e_s1[SBE_W-1:0] == sw[SBE_W-1:0]) && (r_warp_e == sw[NE_W-1:SBE_W]);
			end
			if (s1_we_2c) begin
				for (sw = NE/2; sw < (3*NE)/4; sw = sw + 1)
					r_alloc_mask[sw] <= r_need_e && !w_ev_r_alloc[sw[SBE_W-1:0]] && (w_free_e_s1[SBE_W-1:0] == sw[SBE_W-1:0]) && (r_warp_e == sw[NE_W-1:SBE_W]);
			end
			if (s1_we_2d) begin
				for (sw = (3*NE)/4; sw < NE; sw = sw + 1)
					r_alloc_mask[sw] <= r_need_e && !w_ev_r_alloc[sw[SBE_W-1:0]] && (w_free_e_s1[SBE_W-1:0] == sw[SBE_W-1:0]) && (r_warp_e == sw[NE_W-1:SBE_W]);
			end
			if (s1_we_3a) begin
				for (sw = 0; sw < NE/4; sw = sw + 1)
					r_alloc_mask_hi[sw] <= r_need_e && !w_ev_r_alloc_hi_r[sw[SBE_W-1:0]] && (w_free_e_s1[SBE_W-1:0] == sw[SBE_W-1:0]) && (r_warp_e == sw[NE_W-1:SBE_W]);
			end
			if (s1_we_3b) begin
				for (sw = NE/4; sw < NE/2; sw = sw + 1)
					r_alloc_mask_hi[sw] <= r_need_e && !w_ev_r_alloc_hi_r[sw[SBE_W-1:0]] && (w_free_e_s1[SBE_W-1:0] == sw[SBE_W-1:0]) && (r_warp_e == sw[NE_W-1:SBE_W]);
			end
			if (s1_we_3c) begin
				for (sw = NE/2; sw < (3*NE)/4; sw = sw + 1)
					r_alloc_mask_hi[sw] <= r_need_e && !w_ev_r_alloc_hi_r[sw[SBE_W-1:0]] && (w_free_e_s1[SBE_W-1:0] == sw[SBE_W-1:0]) && (r_warp_e == sw[NE_W-1:SBE_W]);
			end
			if (s1_we_3d) begin
				for (sw = (3*NE)/4; sw < NE; sw = sw + 1)
					r_alloc_mask_hi[sw] <= r_need_e && !w_ev_r_alloc_hi_r[sw[SBE_W-1:0]] && (w_free_e_s1[SBE_W-1:0] == sw[SBE_W-1:0]) && (r_warp_e == sw[NE_W-1:SBE_W]);
			end
			if (s1_we_4) begin
				for (sm = 0; sm < NIF; sm = sm + 1) begin
					r_f_hit_r12[sm] <= f_valid_warp[sm] && f_short[sm] && (f_warp[sm*WARP_W +: WARP_W] == r_warp_f) && !f_rd[sm*7 + 6] && (
						(r_src1 && (r_rs1_f == f_rd[sm*7 +: 6])) ||
						(r_src2 && (r_rs2_f == f_rd[sm*7 +: 6]))
					);
					r_f_hit_r345w[sm] <= f_valid_warp[sm] && f_short[sm] && (f_warp[sm*WARP_W +: WARP_W] == r_warp_f) && !f_rd[sm*7 + 6] && (
						(r_src3 && (r_rs3_f  == f_rd[sm*7 +: 6])) ||
						(r_src4 && (r_rs1p_f == f_rd[sm*7 +: 6])) ||
						(r_src5 && (r_rs3p_f == f_rd[sm*7 +: 6])) ||
						(r_src6 && (r_tex_r  == f_rd[sm*7 +: 6])) ||
						(r_src7 && (r_samp_r == f_rd[sm*7 +: 6])) ||
						(r_src8 && (r_rs2p   == f_rd[sm*7 +: 6])) ||
						(r_dst && r_is_long && (f_rd[sm*7 +: 6] != 6'h3F) && (
							(f_rd[sm*7 +: 6] == r_rd_f) ||
							(r_wide_f && (f_rd[sm*7 +: 6] == r_rd_p1_f || f_rd[sm*7 +: 6] == r_rd_p2_f || f_rd[sm*7 +: 6] == r_rd_p3_f))
						))
					);
				end
			end
			if (s1_we_5) begin
				for (sm = 0; sm < NSC/2; sm = sm + 1) begin
					r_c_hit_r12[sm] <= c_valid[sm] && (c_warp[sm*WARP_W +: WARP_W] == r_warp_c) && ((SHORT_LAT + 1 - sm) > G + 1) && (
						(r_src1 && (r_rs1_c == c_rd[sm*6 +: 6])) ||
						(r_src2 && (r_rs2_c == c_rd[sm*6 +: 6]))
					);
				end
			end
			if (s1_we_5b) begin
				for (sm = NSC/2; sm < NSC; sm = sm + 1) begin
					r_c_hit_r12[sm] <= c_valid[sm] && (c_warp[sm*WARP_W +: WARP_W] == r_warp_c) && ((SHORT_LAT + 1 - sm) > G + 1) && (
						(r_src1 && (r_rs1_c == c_rd[sm*6 +: 6])) ||
						(r_src2 && (r_rs2_c == c_rd[sm*6 +: 6]))
					);
				end
			end
			if (s1_we_6) begin
				for (sm = 0; sm < NSC/2; sm = sm + 1) begin
					r_c_hit_r345w[sm] <= c_valid[sm] && (c_warp[sm*WARP_W +: WARP_W] == r_warp_c1) && (
						(((SHORT_LAT + 1 - sm) > G + 1) && (
							(r_src3 && (r_rs3_c  == c_rd[sm*6 +: 6])) ||
							(r_src4 && (r_rs1p_c == c_rd[sm*6 +: 6])) ||
							(r_src5 && (r_rs3p_c == c_rd[sm*6 +: 6])) ||
							(r_src6 && (r_tex_r  == c_rd[sm*6 +: 6])) ||
							(r_src7 && (r_samp_r == c_rd[sm*6 +: 6])) ||
							(r_src8 && (r_rs2p   == c_rd[sm*6 +: 6]))
						)) ||
						(r_dst && r_is_long && (
							(c_rd[sm*6 +: 6] == r_rd_c) ||
							(r_wide_c && (c_rd[sm*6 +: 6] == r_rd_p1_c || c_rd[sm*6 +: 6] == r_rd_p2_c || c_rd[sm*6 +: 6] == r_rd_p3_c))
						))
					);
				end
			end
			if (s1_we_6b) begin
				for (sm = NSC/2; sm < NSC; sm = sm + 1) begin
					r_c_hit_r345w[sm] <= c_valid[sm] && (c_warp[sm*WARP_W +: WARP_W] == r_warp_c1) && (
						(((SHORT_LAT + 1 - sm) > G + 1) && (
							(r_src3 && (r_rs3_c  == c_rd[sm*6 +: 6])) ||
							(r_src4 && (r_rs1p_c == c_rd[sm*6 +: 6])) ||
							(r_src5 && (r_rs3p_c == c_rd[sm*6 +: 6])) ||
							(r_src6 && (r_tex_r  == c_rd[sm*6 +: 6])) ||
							(r_src7 && (r_samp_r == c_rd[sm*6 +: 6])) ||
							(r_src8 && (r_rs2p   == c_rd[sm*6 +: 6]))
						)) ||
						(r_dst && r_is_long && (
							(c_rd[sm*6 +: 6] == r_rd_c) ||
							(r_wide_c && (c_rd[sm*6 +: 6] == r_rd_p1_c || c_rd[sm*6 +: 6] == r_rd_p2_c || c_rd[sm*6 +: 6] == r_rd_p3_c))
						))
					);
				end
			end
			if (s2_en) begin
				r_hz_long_r     <= hz_long_s2;
				r_hz_short_r    <= hz_short_s2;
				r_replay_long_r <= replay_long_s2;
				r_replay_eff_r  <= replay_eff_s2;
				r_replay_r      <= replay_s2;
				r_no_issue_r    <= no_issue_s2;
				r_fast_ready_r  <= fast_ready_s2;
				r_ill_st3       <= ill;
				r_wc_kind_st3   <= wc_kind;
				r_rel_s3        <= r_rel_s2 || (rel_valid && (rel_warp == r_warp_w));
			end
		end

		assign hz_long   = r_hz_long_r;
		assign have_free = r_have_free;
		assign free_e    = r_free_e;
		assign hz_short  = r_hz_short_r;
		assign cnt_wait  = r_cnt_wait;
		assign cnt_full  = r_cnt_full;
		assign go_gate   = (st_issue == 2'd3);
		assign pipe_replay_long = r_replay_long_r;
		assign pipe_replay_eff  = r_replay_eff_r;
		assign pipe_replay      = r_replay_r;
		assign pipe_no_issue    = r_no_issue_r;
		assign pipe_fast_ready  = r_fast_ready_r;
		assign pipe_ill_st3     = r_ill_st3;
		assign pipe_wc_kind_st3 = r_wc_kind_st3;
		genvar gpw;
		for (gpw = 0; gpw < NWARPS; gpw = gpw + 1) begin : g_pw
			assign pipe_wake[gpw] = (st_issue == 2'd3) && r_rel_s3 && (r_warp_w == gpw[WARP_W-1:0]);
		end
	end else begin : g_comb_issue
		assign pipe_wake = {NWARPS{1'b0}};
		assign pipe_replay_long = 1'b0;
		assign pipe_replay_eff  = 1'b0;
		assign pipe_replay      = 1'b0;
		assign pipe_no_issue    = 1'b0;
		assign pipe_fast_ready  = 1'b0;
		assign pipe_ill_st3     = 1'b0;
		assign pipe_wc_kind_st3 = 1'b0;
		/* Per-warp parallel long hazard checks and free entry search. */
		wire [NWARPS-1:0] warp_hz_long;
		wire [NWARPS-1:0] warp_have_free;
		wire [NWARPS*(SBE_W+1)-1:0] warp_free_e;

		genvar gw, gj;
		for (gw = 0; gw < NWARPS; gw = gw + 1) begin : g_whz
			wire [SB_ENTRIES-1:0] entry_hit;
			for (gj = 0; gj < SB_ENTRIES; gj = gj + 1) begin : g_ehit
				localparam EIDX = gw * SB_ENTRIES + gj;
				wire ev_val = ev[EIDX];
				wire [5:0] er0 = e_r0[EIDX*6 +: 6];
				wire [5:0] er1 = e_r1[EIDX*6 +: 6];
				wire [5:0] er2 = e_r2[EIDX*6 +: 6];
				wire [5:0] er3 = e_r3[EIDX*6 +: 6];
				wire ewd = e_wide[EIDX];

				wire rhit = (src1 && hit_entry(rs1[5:0], er0, er1, er2, er3, ewd)) ||
				            (src2 && hit_entry(rs2[5:0], er0, er1, er2, er3, ewd)) ||
				            (src3 && hit_entry(rs3[5:0], er0, er1, er2, er3, ewd)) ||
				            (src4 && hit_entry(rs1p[5:0], er0, er1, er2, er3, ewd)) ||
				            (src5 && hit_entry(rs3p[5:0], er0, er1, er2, er3, ewd)) ||
				            (src6 && hit_entry(r_tex_src, er0, er1, er2, er3, ewd)) ||
				            (src7 && hit_entry(r_samp_src, er0, er1, er2, er3, ewd)) ||
				            (src8 && hit_entry(rs2p[5:0], er0, er1, er2, er3, ewd));
				wire whit = dst && (
				            (er0 == rd[5:0]) ||
				            (wide && (er0 == rd_p1 || er0 == rd_p2 || er0 == rd_p3)) ||
				            (ewd && (rd[5:0] == er1 || rd[5:0] == er2 || rd[5:0] == er3)));

				assign entry_hit[gj] = ev_val && (rhit || whit);
			end

			assign warp_hz_long[gw] = |entry_hit;

			wire [SB_ENTRIES-1:0] wev = ev[gw*SB_ENTRIES +: SB_ENTRIES];
			assign warp_have_free[gw] = ~(&wev);
			reg [SBE_W:0] w_free;
			integer ej;
			always @(*) begin
				w_free = {(SBE_W+1){1'b1}};
				for (ej = SB_ENTRIES - 1; ej >= 0; ej = ej - 1)
					if (!wev[ej])
						w_free = ej[SBE_W:0];
			end
			assign warp_free_e[gw*(SBE_W+1) +: (SBE_W+1)] = w_free;
		end

		assign hz_long = warp_hz_long[u_warp_w];
		assign have_free = warp_have_free[u_warp_w];
		reg [SBE_W:0] free_e_c;
		integer mfe;
		always @(*) begin
			free_e_c = {(SBE_W+1){1'b1}};
			for (mfe = 0; mfe < NWARPS; mfe = mfe + 1)
				if (u_warp_m == mfe[WARP_W-1:0])
					free_e_c = warp_free_e[mfe*(SBE_W+1) +: (SBE_W+1)];
		end
		assign free_e = free_e_c;

		reg [CNT_W-1:0] rcm, rct, rcx;
		integer urw;
		always @(*) begin
			{rcm, rct, rcx} = {(3*CNT_W){1'b0}};
			for (urw = 0; urw < NWARPS; urw = urw + 1)
				if (u_warp_m == urw[WARP_W-1:0]) begin
					{rcm, rct, rcx} = {warp_rcm[urw*CNT_W +: CNT_W], warp_rct[urw*CNT_W +: CNT_W],
						warp_rcx[urw*CNT_W +: CNT_W]};
				end
		end

		reg hz_short_c;
		integer m;
		always @(*) begin
			hz_short_c = 1'b0;
			for (m = 0; m < NIF; m = m + 1)
				if (f_valid[m] && f_short[m] && f_warp[(m)*WARP_W +: WARP_W] == u_warp_f) begin
					if ((!BYPASS || is_long || !(f_pipe_alu[m] || f_pipe_fpu[m]) || (G < 4)) &&
					    ((src1 && hit(rs1, f_rd[(m)*7 +: 7])) || (src2 && hit(rs2, f_rd[(m)*7 +: 7])) ||
					    (src3 && hit(rs3, f_rd[(m)*7 +: 7])) || (src4 && hit(rs1p, f_rd[(m)*7 +: 7])) ||
					    (src5 && hit(rs3p, f_rd[(m)*7 +: 7])) ||
					    (src6 && hit({1'b0, r_tex_src}, f_rd[(m)*7 +: 7])) ||
					    (src7 && hit({1'b0, r_samp_src}, f_rd[(m)*7 +: 7])) ||
					    (src8 && hit(rs2p, f_rd[(m)*7 +: 7]))))
						hz_short_c = 1'b1;
					if (dst && is_long && (f_rd[(m)*7 +: 7] < 7'd63) &&
					    (hit(f_rd[(m)*7 +: 7], {1'b0, rd[5:0]}) ||
					     (wide && (hit(f_rd[(m)*7 +: 7], {1'b0, rd_p1}) ||
					               hit(f_rd[(m)*7 +: 7], {1'b0, rd_p2}) ||
					               hit(f_rd[(m)*7 +: 7], {1'b0, rd_p3})))))
						hz_short_c = 1'b1;
				end
			for (m = 0; m < NSC; m = m + 1)
				if (c_valid[m] && c_warp[(m)*WARP_W +: WARP_W] == u_warp_f) begin
					if (((!BYPASS && (SHORT_LAT + 1 - m) > G + 1) ||
					     (BYPASS && is_long && (SHORT_LAT + 1 - m) > 1) ||
					     (BYPASS && !is_long && !c_pipe_alu[m] && !c_pipe_fpu[m] && (SHORT_LAT + 1 - m) > G + 1) ||
					     (BYPASS && !is_long && c_pipe_alu[m] && (SHORT_LAT + 1 - m) > SHORT_BP_WAIT_ALU) ||
					     (BYPASS && !is_long && c_pipe_fpu[m] && (SHORT_LAT + 1 - m) > SHORT_BP_WAIT_FPU)) &&
					    ((src1 && hit(rs1, {1'b0, c_rd[(m)*6 +: 6]})) ||
					    (src2 && hit(rs2, {1'b0, c_rd[(m)*6 +: 6]})) || (src3 && hit(rs3, {1'b0, c_rd[(m)*6 +: 6]})) ||
					    (src4 && hit(rs1p, {1'b0, c_rd[(m)*6 +: 6]})) ||
					    (src5 && hit(rs3p, {1'b0, c_rd[(m)*6 +: 6]})) ||
					    (src6 && hit({1'b0, r_tex_src}, {1'b0, c_rd[(m)*6 +: 6]})) ||
					    (src7 && hit({1'b0, r_samp_src}, {1'b0, c_rd[(m)*6 +: 6]})) ||
					    (src8 && hit(rs2p, {1'b0, c_rd[(m)*6 +: 6]}))))
						hz_short_c = 1'b1;
					if (dst && is_long &&
					    (c_rd[(m)*6 +: 6] == rd[5:0] ||
					     (wide && (c_rd[(m)*6 +: 6] == rd_p1 ||
					               c_rd[(m)*6 +: 6] == rd_p2 ||
					               c_rd[(m)*6 +: 6] == rd_p3))))
						hz_short_c = 1'b1;
				end
		end
		assign hz_short = hz_short_c;

		wire inc_any = inc_m[u_warp_c] || inc_t[u_warp_c] || inc_x[u_warp_c];
		wire wait_ok = !inc_any && (rcm <= {2'd0, imm[3:0]}) && (rct <= {2'd0, imm[7:4]}) && (rcx <= {2'd0, imm[11:8]});
		assign cnt_wait = (is_wait && !wait_ok) || (is_fence && imm[0] && (rcm != 0 || inc_m[u_warp_c])) ||
			(is_end && (rcm != 0 || rct != 0 || rcx != 0 || inc_any));
		wire [CNT_W-1:0] rcc = cls == ATG_CLS_M ? rcm : cls == ATG_CLS_T ? rct : rcx;
		assign cnt_full = is_long && rcc == {CNT_W{1'b1}};
		assign go_gate  = 1'b1;
	end

		wire [23:0] e_wr_r0_b, e_wr_r1_b, e_wr_r2_b, e_wr_r3_b;
		wire [3:0]  e_wr_wide_b;
		wire [NE-1:0] alloc_e_en;
		wire [NE-1:0] alloc_e_en_hi, alloc_e_en_hi2;
		wire u_valid_g0 = u_valid;
		wire u_valid_g1 = u_valid;
		wire u_valid_g2 = u_valid;
		wire [3:0] u_valid_al_b     = {4{u_valid_g0}};
		wire [3:0] u_valid_al_hi_b  = {4{u_valid_g1}};
		wire [7:0] u_valid_al_hi2_b = {8{u_valid_g2}};
		wire [3:0] go_gate_b        = {4{go_gate}};
		wire [3:0] go_gate_hi_b     = {4{go_gate}};
		wire [3:0] go_gate_hi2_b    = {4{go_gate}};
		wire [3:0] issued_long_b    = {4{issued_long}};
		wire alloc_s = issued_long && need_e;
		wire [NE_W-1:0] alloc_idx_s = {u_warp_r, free_e[SBE_W-1:0]};
		genvar gqe;
		if (FAST_REL == 0) begin : g_ewr_pipe
`ifdef SYNTH_ASIC
			assign e_wr_r0_b   = g_pipe_issue.r_rd_ob;
			assign e_wr_r1_b   = g_pipe_issue.r_rd_p1_ob;
			assign e_wr_r2_b   = g_pipe_issue.r_rd_p2_ob;
			assign e_wr_r3_b   = g_pipe_issue.r_rd_p3_ob;
			assign e_wr_wide_b = g_pipe_issue.r_wide_ob;
`else
			assign e_wr_r0_b   = {4{g_pipe_issue.r_rd_o}};
			assign e_wr_r1_b   = {4{g_pipe_issue.r_rd_p1_o}};
			assign e_wr_r2_b   = {4{g_pipe_issue.r_rd_p2_o}};
			assign e_wr_r3_b   = {4{g_pipe_issue.r_rd_p3_o}};
			assign e_wr_wide_b = {4{g_pipe_issue.r_wide_o}};
`endif
			for (gqe = 0; gqe < NE; gqe = gqe + 1) begin : g_am
				localparam integer BK = (gqe * 4) / NE;
				localparam integer BK8 = (gqe * 8) / NE;
				assign alloc_e_en[gqe]     = u_valid_al_b[BK] && go_gate_b[BK] && g_pipe_issue.r_alloc_mask[gqe];
				assign alloc_e_en_hi[gqe]  = u_valid_al_hi_b[BK] && go_gate_hi_b[BK] && g_pipe_issue.r_alloc_mask_hi[gqe];
				assign alloc_e_en_hi2[gqe] = u_valid_al_hi2_b[BK8] && go_gate_hi2_b[BK] && g_pipe_issue.r_alloc_mask_hi[gqe];
				assign alloc_v_en[gqe]     = issued_long_b[BK] && g_pipe_issue.r_alloc_mask[gqe];
			end
		end else begin : g_ewr_comb
			assign e_wr_r0_b   = {4{rd[5:0]}};
			assign e_wr_r1_b   = {4{rd_p1}};
			assign e_wr_r2_b   = {4{rd_p2}};
			assign e_wr_r3_b   = {4{rd_p3}};
			assign e_wr_wide_b = {4{wide}};
			for (gqe = 0; gqe < NE; gqe = gqe + 1) begin : g_am
				localparam integer BK = (gqe * 4) / NE;
				localparam integer BK8 = (gqe * 8) / NE;
				assign alloc_e_en[gqe]     = u_valid_al_b[BK] && go_gate_b[BK] && need_e && have_free && (alloc_idx_s == gqe[NE_W-1:0]);
				assign alloc_e_en_hi[gqe]  = u_valid_al_b[BK] && go_gate_b[BK] && need_e && have_free && (alloc_idx_s == gqe[NE_W-1:0]);
				assign alloc_e_en_hi2[gqe] = u_valid_al_hi2_b[BK8] && go_gate_hi2_b[BK] && need_e && have_free && (alloc_idx_s == gqe[NE_W-1:0]);
				assign alloc_v_en[gqe]     = alloc_s && (alloc_idx_s == gqe[NE_W-1:0]);
			end
		end

		wire x_end_ctl, x_end_alu, x_end_fpu, x_end_sh, x_end_w0, x_end_w1;
		wire x_end_fw, x_end_frl, x_end_frh, x_end_fp;
		wire [NIF-1:0] x_end_rd_lo;
		wire [5:0] x_end_rd_hi;
		wire issued_fw, issued_frl, issued_frh, issued_fp;
		assign x_end_ctl   = x_end;
		assign x_end_alu   = x_end;
		assign x_end_fpu   = x_end;
		assign x_end_sh    = x_end;
		assign x_end_w0    = x_end;
		assign x_end_w1    = x_end;
		assign x_end_fw    = x_end;
		assign x_end_frl   = x_end;
		assign x_end_frh   = x_end;
		assign x_end_fp    = x_end;
		assign x_end_rd_lo = {NIF{x_end}};
		assign x_end_rd_hi = {6{x_end}};
		assign issued_fw   = issued;
		assign issued_frl  = issued;
		assign issued_frh  = issued;
		assign issued_fp   = issued;
		wire [3:0] rd_fq_lo0 = rd[3:0];
		wire [3:0] rd_fq_lo1 = rd[3:0];
		wire [2:0] rd_fq_hi0 = rd[6:4];
		wire [2:0] rd_fq_hi1 = rd[6:4];

		assign c_valid_in = x_end_ctl && f_valid[0] && f_short[0];

		integer sq_r, sq_d;
		always @(posedge clk or posedge rst_p) begin
			if (rst_p) begin
				f_valid_warp  <= {NIF{1'b0}};
				f_valid_rd_lo <= {NIF{1'b0}};
				f_valid_rd_hi <= {NIF{1'b0}};
				f_valid_pipe  <= {NIF{1'b0}};
				for (sq_r = 0; sq_r < NIF; sq_r = sq_r + 1) begin
					f_pipe_alu[sq_r] <= 1'b0;
					f_pipe_fpu[sq_r] <= 1'b0;
				end
				for (sq_r = 0; sq_r < NSC; sq_r = sq_r + 1) begin
					c_pipe_alu[sq_r] <= 1'b0;
					c_pipe_fpu[sq_r] <= 1'b0;
				end
			end else if (sess_abort) begin
				f_valid_warp  <= {NIF{1'b0}};
				f_valid_rd_lo <= {NIF{1'b0}};
				f_valid_rd_hi <= {NIF{1'b0}};
				f_valid_pipe  <= {NIF{1'b0}};
				f_pipe_alu    <= {NIF{1'b0}};
				f_pipe_fpu    <= {NIF{1'b0}};
				c_pipe_alu    <= {NSC{1'b0}};
				c_pipe_fpu    <= {NSC{1'b0}};
			end else begin
				c_pipe_alu[0] <= f_pipe_alu[0];
				c_pipe_fpu[0] <= f_pipe_fpu[0];
				for (sq_r = 1; sq_r < NSC; sq_r = sq_r + 1) begin
					c_pipe_alu[sq_r] <= c_pipe_alu[sq_r-1];
					c_pipe_fpu[sq_r] <= c_pipe_fpu[sq_r-1];
				end

				f_valid_warp <= x_end_fw ?
					(issued_fw ? f_valid_warp : {1'b0, f_valid_warp[NIF-1:1]}) :
					(issued_fw ? {f_valid_warp[NIF-2:0], 1'b1} : f_valid_warp);
				f_valid_rd_lo <= x_end_frl ?
					(issued_frl ? f_valid_rd_lo : {1'b0, f_valid_rd_lo[NIF-1:1]}) :
					(issued_frl ? {f_valid_rd_lo[NIF-2:0], 1'b1} : f_valid_rd_lo);
				f_valid_rd_hi <= x_end_frh ?
					(issued_frh ? f_valid_rd_hi : {1'b0, f_valid_rd_hi[NIF-1:1]}) :
					(issued_frh ? {f_valid_rd_hi[NIF-2:0], 1'b1} : f_valid_rd_hi);
				f_valid_pipe <= x_end_fp ?
					(issued_fp ? f_valid_pipe : {1'b0, f_valid_pipe[NIF-1:1]}) :
					(issued_fp ? {f_valid_pipe[NIF-2:0], 1'b1} : f_valid_pipe);

				for (sq_r = 0; sq_r < NIF - 1; sq_r = sq_r + 1) begin
					f_pipe_alu[sq_r] <= x_end_alu ?
						(f_valid_pipe[sq_r+1] ? f_pipe_alu[sq_r+1] : (unit == ATG_UNIT_ALU)) :
						(f_valid_pipe[sq_r]   ? f_pipe_alu[sq_r]   : (unit == ATG_UNIT_ALU));
					f_pipe_fpu[sq_r] <= x_end_fpu ?
						(f_valid_pipe[sq_r+1] ? f_pipe_fpu[sq_r+1] : (unit == ATG_UNIT_FPU)) :
						(f_valid_pipe[sq_r]   ? f_pipe_fpu[sq_r]   : (unit == ATG_UNIT_FPU));
				end
				f_pipe_alu[NIF-1] <= x_end_alu ?
					(unit == ATG_UNIT_ALU) :
					(f_valid_pipe[NIF-1] ? f_pipe_alu[NIF-1] : (unit == ATG_UNIT_ALU));
				f_pipe_fpu[NIF-1] <= x_end_fpu ?
					(unit == ATG_UNIT_FPU) :
					(f_valid_pipe[NIF-1] ? f_pipe_fpu[NIF-1] : (unit == ATG_UNIT_FPU));
			end
		end

		always @(posedge clk) begin
			for (sq_d = 0; sq_d < NE; sq_d = sq_d + 1) begin
				if (alloc_e_en[sq_d]) begin
					e_r0[sq_d*6 +: 6] <= e_wr_r0_b[((sq_d*4)/NE)*6 +: 6];
					e_r1[sq_d*6 +: 6] <= e_wr_r1_b[((sq_d*4)/NE)*6 +: 6];
				end
				if (alloc_e_en_hi[sq_d]) begin
					e_r2[sq_d*6 +: 6] <= e_wr_r2_b[((sq_d*4)/NE)*6 +: 6];
					e_wide[sq_d]      <= e_wr_wide_b[(sq_d*4)/NE];
				end
				if (alloc_e_en_hi2[sq_d]) begin
					e_r3[sq_d*6 +: 6] <= e_wr_r3_b[((sq_d*4)/NE)*6 +: 6];
				end
			end

			c_warp[0 +: WARP_W] <= f_warp[0 +: WARP_W];
			c_rd[0 +: 6]        <= f_rd[5:0];
			for (sq_d = 1; sq_d < NSC; sq_d = sq_d + 1) begin
				c_warp[sq_d*WARP_W +: WARP_W] <= c_warp[(sq_d-1)*WARP_W +: WARP_W];
				c_rd[sq_d*6 +: 6]             <= c_rd[(sq_d-1)*6 +: 6];
			end

			for (sq_d = 0; sq_d < NIF - 1; sq_d = sq_d + 1) begin
				f_warp[sq_d*WARP_W +: WARP_W] <= ((sq_d < (NIF / 2)) ? x_end_w0 : x_end_w1) ?
					(f_valid_warp[sq_d+1] ? f_warp[(sq_d+1)*WARP_W +: WARP_W] : u_warp_r) :
					(f_valid_warp[sq_d]   ? f_warp[sq_d*WARP_W +: WARP_W]     : u_warp_r);
				f_rd[sq_d*7 +: 4] <= x_end_rd_lo[sq_d] ?
					(f_valid_rd_lo[sq_d+1] ? f_rd[(sq_d+1)*7 +: 4] : ((sq_d < 6) ? rd_fq_lo0 : rd_fq_lo1)) :
					(f_valid_rd_lo[sq_d]   ? f_rd[sq_d*7 +: 4]     : ((sq_d < 6) ? rd_fq_lo0 : rd_fq_lo1));
				f_rd[sq_d*7 + 4 +: 3] <= x_end_rd_hi[sq_d / 2] ?
					(f_valid_rd_hi[sq_d+1] ? f_rd[(sq_d+1)*7 + 4 +: 3] : ((sq_d < 6) ? rd_fq_hi0 : rd_fq_hi1)) :
					(f_valid_rd_hi[sq_d]   ? f_rd[sq_d*7 + 4 +: 3]     : ((sq_d < 6) ? rd_fq_hi0 : rd_fq_hi1));
				f_short[sq_d] <= x_end_sh ?
					(f_valid_warp[sq_d+1] ? f_short[sq_d+1] : short_w) :
					(f_valid_warp[sq_d]   ? f_short[sq_d]   : short_w);
			end
			f_warp[(NIF-1)*WARP_W +: WARP_W] <= (x_end_w1 || !f_valid_warp[NIF-1]) ? u_warp_r : f_warp[(NIF-1)*WARP_W +: WARP_W];
			f_rd[(NIF-1)*7 +: 4]             <= (x_end_rd_lo[NIF-1] || !f_valid_rd_lo[NIF-1]) ? rd_fq_lo1 : f_rd[(NIF-1)*7 +: 4];
			f_rd[(NIF-1)*7 + 4 +: 3]         <= (x_end_rd_hi[5] || !f_valid_rd_hi[NIF-1]) ? rd_fq_hi1 : f_rd[(NIF-1)*7 + 4 +: 3];
			f_short[NIF-1]                   <= (x_end_sh || !f_valid_warp[NIF-1]) ? short_w  : f_short[NIF-1];
		end
	end
	endgenerate

	wire replay_long = (FAST_REL == 0) ? pipe_replay_long : (!ill && (hz_long || cnt_full || (need_e && !have_free)));
	wire is_cnt_dep = is_fence || is_end;
	wire replay_eff = (FAST_REL == 0) ? pipe_replay_eff : (replay_long || (is_cnt_dep && cnt_wait));
	wire replay = (FAST_REL == 0) ? pipe_replay : (replay_long || (!is_long && cnt_wait));
	wire hold = wb_stall || hz_short || f_valid[NIF-1];
	wire go = !sess_abort && u_valid && go_gate && !hold;
	wire no_issue = (FAST_REL == 0) ? pipe_no_issue : (ill || is_nop || is_wait || replay_eff);
	assign i_valid = go && !no_issue;
	assign issued = i_valid && i_ready;
	assign issued_long = go && !(FAST_REL == 0 ? pipe_ill_st3 : ill) && !replay_long && i_ready;
	wire fast_ready = i_ready || ((FAST_REL == 0) ? pipe_fast_ready : (ill || is_nop || is_wait));
	assign u_ready = sess_abort ? 1'b1 : (go && fast_ready);
	assign i_warp = u_warp_out;
	assign i_pc = u_pc;
	assign i_uop = u_uop;
	assign i_sbe = need_e ? free_e : {(SBE_W+1){1'b1}};

	wire issued_cand = !no_issue && i_ready;
	wire u_valid_wr = u_valid;
	wire u_valid_fb = u_valid;
	assign fb_valid = !sess_abort && u_valid_fb && u_ready;
	assign fb_warp = u_warp_out;
	wire ill_eff = (FAST_REL == 0) ? pipe_ill_st3 : ill;
	wire wc_kind_eff = (FAST_REL == 0) ? pipe_wc_kind_st3 : wc_kind;
	assign fb_kind = ill_eff ? 2'd1 : replay ? 2'd2 : (issued_cand && wc_kind_eff) ? 2'd1 : 2'd0;
	assign fault = !sess_abort && go && ill_eff;
	assign fault_pc = u_pc;
	assign fault_warp = u_warp_out;

	genvar w;
	generate
		for (w = 0; w < NWARPS; w = w + 1) begin : wk
			assign wake[w] = (rel_valid && rel_warp == w[WARP_W-1:0]) || pipe_wake[w];
		end
	endgenerate

	/* State updates. */
	integer gi;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			inc_m <= {NWARPS{1'b0}};
			inc_t <= {NWARPS{1'b0}};
			inc_x <= {NWARPS{1'b0}};
		end else if (sess_abort) begin
			inc_m <= {NWARPS{1'b0}};
			inc_t <= {NWARPS{1'b0}};
			inc_x <= {NWARPS{1'b0}};
		end else begin
			for (gi = 0; gi < NWARPS; gi = gi + 1) begin
				inc_m[gi] <= issued_long && (u_warp_c == gi[WARP_W-1:0]) && (cls == ATG_CLS_M);
				inc_t[gi] <= issued_long && (u_warp_c == gi[WARP_W-1:0]) && (cls == ATG_CLS_T);
				inc_x[gi] <= issued_long && (u_warp_c == gi[WARP_W-1:0]) && (cls == ATG_CLS_X);
			end
		end
	end

	wire x_end_fv  = x_end;
	wire issued_fv = issued;
	integer q;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			e_valid <= {NE{1'b0}};
			cm <= {(NWARPS*CNT_W){1'b0}};
			ct <= {(NWARPS*CNT_W){1'b0}};
			cx <= {(NWARPS*CNT_W){1'b0}};
			f_valid <= {NIF{1'b0}};
			c_valid <= {NSC{1'b0}};
		end else if (sess_abort) begin
			e_valid <= {NE{1'b0}};
			cm <= {(NWARPS*CNT_W){1'b0}};
			ct <= {(NWARPS*CNT_W){1'b0}};
			cx <= {(NWARPS*CNT_W){1'b0}};
			f_valid <= {NIF{1'b0}};
			c_valid <= {NSC{1'b0}};
		end else begin
			for (q = 0; q < NE; q = q + 1) begin
				if (alloc_v_en[q])
					e_valid[q] <= 1'b1;
				else
					e_valid[q] <= ev_comb[q];
			end
			cm <= cm_next;
			ct <= ct_next;
			cx <= cx_next;

			c_valid[0] <= c_valid_in;
			for (q = 1; q < NSC; q = q + 1)
				c_valid[q] <= c_valid[q-1];

			f_valid <= x_end_fv ?
				(issued_fv ? f_valid : {1'b0, f_valid[NIF-1:1]}) :
				(issued_fv ? {f_valid[NIF-2:0], 1'b1} : f_valid);
		end
	end

	reg any_c;
	always @(*) begin
		any_c = |e_valid || |f_valid || |c_valid;
		for (n = 0; n < NWARPS; n = n + 1)
			if (cm[(n)*CNT_W +: CNT_W] != 0 || ct[(n)*CNT_W +: CNT_W] != 0 || cx[(n)*CNT_W +: CNT_W] != 0)
				any_c = 1'b1;
	end
	assign busy = any_c;

	/* Warp readiness feedback to scheduler */
	reg [NWARPS-1:0] r_warp_ready;
	genvar gw_r;
	generate
		for (gw_r = 0; gw_r < NWARPS; gw_r = gw_r + 1) begin : g_wr
			wire [SB_ENTRIES-1:0] w_ev = e_valid[gw_r * SB_ENTRIES +: SB_ENTRIES];
			wire w_u_hold = u_valid_wr && (u_warp_w == gw_r[WARP_W-1:0]) && !i_valid;
			wire w_rdy = !(|w_ev) && !w_u_hold;

			always @(posedge clk or posedge rst_p) begin
				if (rst_p)
					r_warp_ready[gw_r] <= 1'b0;
				else
					r_warp_ready[gw_r] <= w_rdy;
			end
			assign warp_ready[gw_r] = r_warp_ready[gw_r];
		end
	endgenerate

	wire unused_ok = &{1'b0, imm[31:12], u_uop};
endmodule

`default_nettype wire
