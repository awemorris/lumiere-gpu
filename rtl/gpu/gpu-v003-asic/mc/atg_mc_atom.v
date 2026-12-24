/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_atom: The MC's atomic unit: one read-modify-write at a time for
 * the SUs' atomics (design §4.1): reads the line, applies the operation to
 * one word, writes the word back (byte enables of that word only), returns
 * the old value.  An MC client of its own (placed next to atg_mc in
 * atg_top).
 *
 * Requests (at_*, one per SU): valid/ready, the payload held until ready.
 * In IDLE the unit takes one requester, round-robin from the one after the
 * last taken (at_ready is that requester's bit, in the same cycle).  The
 * operation (at_op, atg_su_lsu's at_op = the atom sub of docs/ghci.md
 * §12.5): 0 and, 1 or, 2 xor, 3 xchg, 4 add, 5 sub, 6 smax, 7 smin,
 * 8 umax, 9 umin, 10 cmpxchg (at_a stored when the old value equals at_b);
 * 11-15 (never sent by the SU) store the old value back.  The response is
 * a one-cycle pulse on the requester's at_rsp_valid with at_old and
 * at_error (shared by all requesters, valid with the pulse), after the
 * write's response (so the SU's cm counter covers the BRESP).
 *
 * AMB: one request outstanding, tag 0; the read's response is matched by
 * rsp_write 0, the write's by rsp_write 1.  rsp_error on the read: no
 * write, at_error 1 and at_old 0 (the MC has raised the fault); rsp_error
 * on the write: at_error 1 with the old value.  Atomicity: other clients'
 * plain writes to the word between the read and the write are not
 * excluded in v1 (spec §4).
 *
 * States: IDLE ->(request)-> RREQ ->(req_ready)-> RWAIT ->(read rsp)-> CALC
 * -> CALC2 -> WREQ ->(req_ready)-> WWAIT ->(write rsp)-> IDLE;
 * RWAIT ->(rsp_error)-> IDLE.
 * Behaviour: spec/gpu/mc/atg_mc_atom.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_atom #(
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter NATOM = 1,	/* Requesters (one per SU) */
	parameter AW = 1,	/* clog2(NATOM), at least 1 */
	parameter ENABLE_INT64_ATOMIC = 0
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	/* Atomic requests (packed, SU 0 in the low bits) */
	input wire [NATOM-1:0] at_valid,
	output wire [NATOM-1:0] at_ready,
	input wire [NATOM*4-1:0] at_op,
	input wire [NATOM*(ADDR_W-2)-1:0] at_addr,
	input wire [NATOM*32-1:0] at_a,
	input wire [NATOM*32-1:0] at_b,
	input wire [NATOM*2-1:0] at_stage,
	output reg [NATOM-1:0] at_rsp_valid,
	output reg [31:0] at_old,
	output reg at_error,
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
	input wire rsp_error
);
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam WPL = LINE_BYTES / 4;
	localparam WW = LINE_SHIFT - 2;
	localparam [2:0] IDLE = 3'd0, RREQ = 3'd1, RWAIT = 3'd2, CALC = 3'd5,
		CALC2 = 3'd6, WREQ = 3'd3, WWAIT = 3'd4;
	localparam integer N_BE_SL = (LINE_BYTES + 7) / 8;

	/* 2-level registered reset tree (FO <= 16 on rst_n and every tree node) */
	(* keep = "true", equivalent_register_removal = "no" *)
	reg [3:0]  rst_s0_q;
	(* keep = "true", equivalent_register_removal = "no" *)
	reg [15:0] rst_s1_q;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rst_s0_q <= 4'd0;
		else
			rst_s0_q <= 4'hF;
	end

	genvar gr_a;
	generate
		for (gr_a = 0; gr_a < 16; gr_a = gr_a + 1) begin : g_rst_s1
			wire rst_s0_w = rst_s0_q[gr_a / 4];
			always @(posedge clk or negedge rst_s0_w) begin
				if (!rst_s0_w)
					rst_s1_q[gr_a] <= 1'b0;
				else
					rst_s1_q[gr_a] <= 1'b1;
			end
		end
	endgenerate

	wire rst_fsm   = rst_s1_q[0];
	wire rst_idle0 = rst_s1_q[1];
	wire rst_idle1 = rst_s1_q[2];
	wire rst_rw    = rst_s1_q[3];
	wire rst_c1    = rst_s1_q[4];
	wire rst_c2    = rst_s1_q[5];
	wire rst_be    = rst_s1_q[6];
	wire rst_wr    = rst_s1_q[7];
	wire rst_ww    = rst_s1_q[8];
	wire rst_rsp0  = rst_s1_q[9];
	wire rst_old0  = rst_s1_q[10];
	wire rst_old1  = rst_s1_q[11];
	wire rst_abort = rst_s1_q[12];

	(* keep = "true", equivalent_register_removal = "no" *)
	reg [2:0] rst_rel_q;
	always @(posedge clk or negedge rst_fsm) begin
		if (!rst_fsm)
			rst_rel_q <= 3'd0;
		else
			rst_rel_q <= 3'b111;
	end

	reg [2:0] st;
	(* keep = "true", equivalent_register_removal = "no" *)
	reg abort_r, abort_r_id0a, abort_r_id0b, abort_r_id1a, abort_r_id1b;
	(* keep = "true", equivalent_register_removal = "no" *)
	reg abort_r_c1, abort_r_c2a, abort_r_c2b, abort_r_wra, abort_r_wrb, abort_r_rsp;
	(* keep = "true" *) wire sa_n0 = ~sess_abort;
	(* keep = "true" *) wire sa_n1 = ~sess_abort;
	(* keep = "true" *) wire sa_0  = ~sa_n0;
	(* keep = "true" *) wire sa_1  = ~sa_n1;
	wire abort_eff      = sa_0 || abort_r;
	wire abort_eff_id0a = sa_0 || abort_r_id0a;
	wire abort_eff_id0b = sa_0 || abort_r_id0b;
	wire abort_eff_id1a = sa_0 || abort_r_id1a;
	wire abort_eff_id1b = sa_0 || abort_r_id1b;
	wire abort_eff_c1   = sa_1 || abort_r_c1;
	wire abort_eff_c2a  = sa_1 || abort_r_c2a;
	wire abort_eff_c2b  = sa_1 || abort_r_c2b;
	wire abort_eff_wra  = sa_1 || abort_r_wra;
	wire abort_eff_wrb  = sa_1 || abort_r_wrb;
	wire abort_eff_rsp  = sa_1 || abort_r_rsp;
	(* keep = "true", equivalent_register_removal = "no" *)
	reg [21:0] st_idle_g;
	(* keep = "true", equivalent_register_removal = "no" *)
	reg [14:0] st_rwait_g;
	(* keep = "true", equivalent_register_removal = "no" *)
	reg [1:0] st_calc_g;
	(* keep = "true", equivalent_register_removal = "no" *)
	reg [11:0] st_calc2_g;
	(* keep = "true", equivalent_register_removal = "no" *)
	reg [N_BE_SL-1:0] st_wreq_g;
	(* keep = "true", dont_touch = "true" *)
	reg st_rreq_a, st_rreq_b;
	(* keep = "true", equivalent_register_removal = "no" *)
	reg st_wreq_fsm_r;
	(* keep = "true", equivalent_register_removal = "no" *)
	reg [5:0] st_wwait_g;
	(* keep = "true", equivalent_register_removal = "no" *)
	reg [3:0] rreq_clr_r;
	(* keep = "true", equivalent_register_removal = "no" *)
	reg [3:0] st_calc_en_r;
	(* keep = "true", equivalent_register_removal = "no" *)
	reg [2:0] st_calc2_en_r;
	(* keep = "true", equivalent_register_removal = "no" *)
	reg out_busy_r, out_req_valid_r, out_req_write_r;

	reg [AW-1:0] rr, rk;
	(* keep = "true", dont_touch = "true" *)
	reg [2*AW-1:0] rr_m;
	(* keep = "true", dont_touch = "true" *)
	reg [16*AW-1:0] rr_g;
	reg [3:0] rop;
	(* keep = "true", dont_touch = "true" *)
	reg [15:0] rop_q;
	reg [LA_W-1:0] rline;
	(* keep = "true", dont_touch = "true" *)
	reg [4*WW-1:0] rwi_g;
	(* keep = "true", dont_touch = "true" *)
	reg [WW-1:0] rwi_be_copy;
	(* keep = "true", dont_touch = "true" *)
	reg [32*WW-1:0] rwi_sl;
	reg [31:0] ra_ar, ra_cmp, rb;
	reg [31:0] rold_ar, rold_cmp;
	reg [LINE_BYTES-1:0] rbe;

	reg [31:0] res_add_r, res_sub_r, res_and_r, res_or_r, res_xor_r;
	(* keep = "true", dont_touch = "true" *)
	reg [3:0] cmp_gts_q, cmp_lts_q, cmp_gtu_q, cmp_ltu_q, cmp_cas_q;
	(* keep = "true", dont_touch = "true" *)
	reg [31:0] rword_new_0, rword_new_1;
	(* keep = "true", dont_touch = "true" *)
	reg [N_BE_SL-1:0] st_calc_be_g;

	/*
	 * The next requester: the first valid one after rr, round the ring:
	 * the lowest valid index above rr, else the lowest valid index.
	 * Replicated across 16 groups so rr, pick, and take stay <= 16 fanout.
	 */
	wire any = (|at_valid) && !sa_0;
	wire [15:0] take_g;
	wire [16*AW-1:0] pick_g;
	genvar gp;
	generate
		for (gp = 0; gp < 16; gp = gp + 1) begin : g_pick
			wire [AW-1:0] rr_gp = rr_g[gp*AW +: AW];
			reg [AW-1:0] hi_pick, lo_pick;
			reg hi_any;
			integer ip;
			always @(*) begin
				hi_pick = {AW{1'b0}};
				lo_pick = {AW{1'b0}};
				hi_any = 1'b0;
				for (ip = NATOM - 1; ip >= 0; ip = ip - 1) begin
					if (at_valid[ip]) begin
						lo_pick = ip[AW-1:0];
						if (ip > {{(32 - AW){1'b0}}, rr_gp}) begin
							hi_pick = ip[AW-1:0];
							hi_any = 1'b1;
						end
					end
				end
			end
			assign pick_g[gp*AW +: AW] = hi_any ? hi_pick : lo_pick;
			if (gp == 0 || gp == 10 || gp == 13) begin : g_tk_idle
				assign take_g[gp] = st_idle_g[0] && any;
			end else if (gp >= 1 && gp <= 10) begin : g_tk_hold
				assign take_g[gp] = st_idle_g[gp];
			end else if (gp >= 11 && gp <= 12) begin : g_tk_hold2
				assign take_g[gp] = st_idle_g[gp - 2];
			end else begin : g_tk_unused
				assign take_g[gp] = 1'b0;
			end
		end
	endgenerate

	wire [AW-1:0] pick = pick_g[0 +: AW];
	wire take = take_g[0];

	/* Per-group requester payload selection (st_idle_g[9:0] isolated, <= 16 FFs per bit) */
	wire [AW-1:0] pg0  = pick_g[0*AW +: AW];
	wire [AW-1:0] pg1  = pick_g[1*AW +: AW];
	wire [AW-1:0] pg2  = pick_g[2*AW +: AW];
	wire [AW-1:0] pg3  = pick_g[3*AW +: AW];
	wire [AW-1:0] pg4  = pick_g[4*AW +: AW];
	wire [AW-1:0] pg5  = pick_g[5*AW +: AW];
	wire [AW-1:0] pg6  = pick_g[6*AW +: AW];
	wire [AW-1:0] pg7  = pick_g[7*AW +: AW];
	wire [AW-1:0] pg8  = pick_g[8*AW +: AW];
	wire [AW-1:0] pg9  = pick_g[9*AW +: AW];
	wire [AW-1:0] pg10 = pick_g[10*AW +: AW];
	wire [AW-1:0] pg11 = pick_g[11*AW +: AW];
	wire [AW-1:0] pg12 = pick_g[12*AW +: AW];
	wire take_clr_idle = st_idle_g[19] && any && rst_rel_q[1];
	wire take_commit   = st_idle_g[0] && any && rst_rel_q[2];
	wire take_rk       = st_idle_g[18] && any && rst_rel_q[2];
	localparam integer ATOM_AW = ADDR_W - 2;
	reg [ATOM_AW-1:0] pick_addr_rline_hi, pick_addr_rline_lo;
	reg [WW-1:0] pick_rwi;
	reg [31:0] pick_a_ar_lo, pick_a_ar_hi, pick_a_cmp_lo, pick_a_cmp_hi;
	reg [31:0] pick_b_lo, pick_b_hi;
	reg [3:0] pick_op, pick_op_q;
	reg [1:0] pick_stage;
	integer ip2;
	always @(*) begin
		pick_addr_rline_hi = {ATOM_AW{1'b0}};
		pick_addr_rline_lo = {ATOM_AW{1'b0}};
		pick_rwi = {WW{1'b0}};
		pick_a_ar_lo = 32'd0;
		pick_a_ar_hi = 32'd0;
		pick_a_cmp_lo = 32'd0;
		pick_a_cmp_hi = 32'd0;
		pick_b_lo = 32'd0;
		pick_b_hi = 32'd0;
		pick_op = 4'd0;
		pick_op_q = 4'd0;
		pick_stage = 2'd0;
		for (ip2 = 0; ip2 < NATOM; ip2 = ip2 + 1) begin
			if ({{(32 - AW){1'b0}}, pg1} == ip2)
				pick_addr_rline_hi = at_addr[ip2*ATOM_AW +: ATOM_AW];
			if ({{(32 - AW){1'b0}}, pg2} == ip2)
				pick_addr_rline_lo = at_addr[ip2*ATOM_AW +: ATOM_AW];
			if ({{(32 - AW){1'b0}}, pg11} == ip2)
				pick_rwi = at_addr[ip2*ATOM_AW +: WW];
			if ({{(32 - AW){1'b0}}, pg3} == ip2)
				pick_a_ar_lo = at_a[ip2*32 +: 32];
			if ({{(32 - AW){1'b0}}, pg4} == ip2)
				pick_a_ar_hi = at_a[ip2*32 +: 32];
			if ({{(32 - AW){1'b0}}, pg5} == ip2)
				pick_a_cmp_lo = at_a[ip2*32 +: 32];
			if ({{(32 - AW){1'b0}}, pg6} == ip2)
				pick_a_cmp_hi = at_a[ip2*32 +: 32];
			if ({{(32 - AW){1'b0}}, pg7} == ip2)
				pick_b_lo = at_b[ip2*32 +: 32];
			if ({{(32 - AW){1'b0}}, pg8} == ip2)
				pick_b_hi = at_b[ip2*32 +: 32];
			if ({{(32 - AW){1'b0}}, pg9} == ip2)
				pick_op_q = at_op[ip2*4 +: 4];
			if ({{(32 - AW){1'b0}}, pg0} == ip2) begin
				pick_op = at_op[ip2*4 +: 4];
				pick_stage = at_stage[ip2*2 +: 2];
			end
		end
	end
	wire [ADDR_W-1:0] badr_hi = {pick_addr_rline_hi, 2'b00};
	wire [ADDR_W-1:0] badr_lo = {pick_addr_rline_lo, 2'b00};
	wire [63:0] badr_ext_hi = {{(64-ADDR_W){1'b0}}, badr_hi};
	wire [63:0] badr_ext_lo = {{(64-ADDR_W){1'b0}}, badr_lo};
	wire [31:0] badr_rwi = {{(32-WW){1'b0}}, pick_rwi};

	genvar g;
	generate
		for (g = 0; g < NATOM; g = g + 1) begin : g_ready
			assign at_ready[g] = rst_rel_q[2] && take_g[10] && (pg10 == g[AW-1:0]);
		end
	endgenerate

	/* The old word in the read's line, extracted per-bit via replicated rwi_sl (balanced mux tree <= 8 cmos3). */
	wire [31:0] rword;
	genvar gb_w, gwi;
	generate
		for (gb_w = 0; gb_w < 32; gb_w = gb_w + 1) begin : g_rword
			wire [WW-1:0] rwi_b = rwi_sl[gb_w*WW +: WW];
			wire [WPL-1:0] w_bits;
			for (gwi = 0; gwi < WPL; gwi = gwi + 1) begin : g_wbit
				assign w_bits[gwi] = rsp_rdata[gwi*32 + gb_w];
			end
			if (WPL == 16) begin : g_mux16
				wire [3:0] m4;
				assign m4[0] = rwi_b[1] ? (rwi_b[0] ? w_bits[3]  : w_bits[2])  : (rwi_b[0] ? w_bits[1]  : w_bits[0]);
				assign m4[1] = rwi_b[1] ? (rwi_b[0] ? w_bits[7]  : w_bits[6])  : (rwi_b[0] ? w_bits[5]  : w_bits[4]);
				assign m4[2] = rwi_b[1] ? (rwi_b[0] ? w_bits[11] : w_bits[10]) : (rwi_b[0] ? w_bits[9]  : w_bits[8]);
				assign m4[3] = rwi_b[1] ? (rwi_b[0] ? w_bits[15] : w_bits[14]) : (rwi_b[0] ? w_bits[13] : w_bits[12]);
				assign rword[gb_w] = rwi_b[3] ? (rwi_b[2] ? m4[3] : m4[2]) : (rwi_b[2] ? m4[1] : m4[0]);
			end else if (WPL == 8) begin : g_mux8
				wire [1:0] m4;
				assign m4[0] = rwi_b[1] ? (rwi_b[0] ? w_bits[3] : w_bits[2]) : (rwi_b[0] ? w_bits[1] : w_bits[0]);
				assign m4[1] = rwi_b[1] ? (rwi_b[0] ? w_bits[7] : w_bits[6]) : (rwi_b[0] ? w_bits[5] : w_bits[4]);
				assign rword[gb_w] = rwi_b[2] ? m4[1] : m4[0];
			end else begin : g_mux_gen
				assign rword[gb_w] = w_bits[rwi_b];
			end
		end
	endgenerate

	/* Written word's byte enables (split across 4 rwi copies so ff_fo <= 12) */
	localparam integer BE_Q0 = (WPL + 3) / 4;
	localparam integer BE_Q1 = (WPL + 1) / 2;
	localparam integer BE_Q2 = (3 * WPL + 3) / 4;
	wire [WW-1:0] rwi_be_0 = rwi_be_copy;
	wire [WW-1:0] rwi_be_1 = rwi_g[1*WW +: WW];
	wire [WW-1:0] rwi_be_2 = rwi_g[2*WW +: WW];
	wire [WW-1:0] rwi_be_3 = rwi_g[3*WW +: WW];
	reg [LINE_BYTES-1:0] be_w;
	integer ib;
	always @(*) begin
		for (ib = 0; ib < WPL; ib = ib + 1) begin
			if (ib < BE_Q0)
				be_w[ib*4 +: 4] = {{(32 - WW){1'b0}}, rwi_be_0} == ib ? 4'hF : 4'h0;
			else if (ib < BE_Q1)
				be_w[ib*4 +: 4] = {{(32 - WW){1'b0}}, rwi_be_1} == ib ? 4'hF : 4'h0;
			else if (ib < BE_Q2)
				be_w[ib*4 +: 4] = {{(32 - WW){1'b0}}, rwi_be_2} == ib ? 4'hF : 4'h0;
			else
				be_w[ib*4 +: 4] = {{(32 - WW){1'b0}}, rwi_be_3} == ib ? 4'hF : 4'h0;
		end
	end

	genvar gbe;
	generate
		for (gbe = 0; gbe < N_BE_SL; gbe = gbe + 1) begin : g_rbe_sl
			localparam integer B0 = gbe * 8;
			localparam integer BW = (B0 + 8 <= LINE_BYTES) ? 8 : (LINE_BYTES - B0);
			always @(posedge clk) begin
				if (st_calc_be_g[gbe])
					rbe[B0 +: BW] <= be_w[B0 +: BW];
			end
		end
	endgenerate

	/* Stage CALC1: 32-bit Kogge-Stone add/sub, 4-byte parallel compare, bitwise ops */
	wire [31:0] as_add, as_sub;
	wire add_c1_0_unused, sub_b_unused;
	am_add #(.W(32)) u_add (.a(rold_ar), .b(ra_ar), .ci(1'b0), .s(as_add), .co(add_c1_0_unused));
	am_sub #(.W(32)) u_sub (.a(rold_ar), .b(ra_ar), .bi(1'b0), .d(as_sub), .bo(sub_b_unused));

	wire [3:0] eq_b, lt_b;
	genvar gb;
	generate
		for (gb = 0; gb < 4; gb = gb + 1) begin : g_cmp_b
			assign eq_b[gb] = (rold_cmp[gb*8 +: 8] == ra_cmp[gb*8 +: 8]);
			assign lt_b[gb] = (rold_cmp[gb*8 +: 8] <  ra_cmp[gb*8 +: 8]);
		end
	endgenerate
	wire cmp_eq   = &eq_b;
	wire cmp_lt_u = lt_b[3] || (eq_b[3] && (lt_b[2] || (eq_b[2] && (lt_b[1] || (eq_b[1] && lt_b[0])))));
	wire cmp_gt_u = !cmp_lt_u && !cmp_eq;
	wire cmp_lt_s = (rold_cmp[31] ^ ra_cmp[31]) ? rold_cmp[31] : cmp_lt_u;
	wire cmp_gt_s = !cmp_lt_s && !cmp_eq;
	wire cmp_cas  = (rold_cmp == rb);

	/* Stage CALC2: 8-bit sliced result muxing using replicated rop_q and cmp_*_q */
	wire [31:0] new_word;
	genvar gq;
	generate
		for (gq = 0; gq < 4; gq = gq + 1) begin : g_nw_q
			wire [3:0] rop_gq = rop_q[gq*4 +: 4];
			reg pick_ra_q;
			always @(*) begin
				case (rop_gq)
				4'd3:  pick_ra_q = 1'b1;
				4'd6:  pick_ra_q = !cmp_gts_q[gq];
				4'd7:  pick_ra_q = !cmp_lts_q[gq];
				4'd8:  pick_ra_q = !cmp_gtu_q[gq];
				4'd9:  pick_ra_q = !cmp_ltu_q[gq];
				4'd10: pick_ra_q = cmp_cas_q[gq];
				default: pick_ra_q = 1'b0;
				endcase
			end
			wire [7:0] cmp_or_pass_q = pick_ra_q ? ra_cmp[gq*8 +: 8] : rold_cmp[gq*8 +: 8];
			reg [7:0] nw_slice;
			always @(*) begin
				case (rop_gq)
				4'd0: nw_slice = res_and_r[gq*8 +: 8];
				4'd1: nw_slice = res_or_r[gq*8 +: 8];
				4'd2: nw_slice = res_xor_r[gq*8 +: 8];
				4'd4: nw_slice = res_add_r[gq*8 +: 8];
				4'd5: nw_slice = res_sub_r[gq*8 +: 8];
				default: nw_slice = cmp_or_pass_q;
				endcase
			end
			assign new_word[gq*8 +: 8] = nw_slice;
		end
	endgenerate

	wire [7:0] rwait_ok_g = st_rwait_g[7:0];
	wire abort_clr_fsm = (st == RWAIT && rsp_valid && !rsp_write && abort_eff) ||
	                     ((st == CALC || st == CALC2) && abort_eff) ||
	                     (st_wwait_g[0] && rsp_valid && rsp_write);
	wire abort_set_fsm = sa_0 && !st_idle_g[0];
	wire next_abort_w  = abort_clr_fsm ? 1'b0 : (abort_set_fsm ? 1'b1 : abort_r);

	always @(posedge clk or negedge rst_abort) begin
		if (!rst_abort) begin
			abort_r      <= 1'b0;
			abort_r_id0a <= 1'b0;
			abort_r_id0b <= 1'b0;
			abort_r_id1a <= 1'b0;
			abort_r_id1b <= 1'b0;
			abort_r_c1   <= 1'b0;
			abort_r_c2a  <= 1'b0;
			abort_r_c2b  <= 1'b0;
			abort_r_wra  <= 1'b0;
			abort_r_wrb  <= 1'b0;
			abort_r_rsp  <= 1'b0;
		end else begin
			abort_r      <= next_abort_w;
			abort_r_id0a <= next_abort_w;
			abort_r_id0b <= next_abort_w;
			abort_r_id1a <= next_abort_w;
			abort_r_id1b <= next_abort_w;
			abort_r_c1   <= next_abort_w;
			abort_r_c2a  <= next_abort_w;
			abort_r_c2b  <= next_abort_w;
			abort_r_wra  <= next_abort_w;
			abort_r_wrb  <= next_abort_w;
			abort_r_rsp  <= next_abort_w;
		end
	end

	reg [1:0] rstage;
	integer ir;
	always @(posedge clk or negedge rst_fsm) begin
		if (!rst_fsm) begin
			st <= IDLE;
			st_rreq_a <= 1'b0;
			st_rreq_b <= 1'b0;
			st_wreq_fsm_r <= 1'b0;
			out_busy_r <= 1'b0;
			out_req_valid_r <= 1'b0;
			out_req_write_r <= 1'b0;
			at_error <= 1'b0;
		end else begin
			if (take_commit) begin
				st <= RREQ;
				st_rreq_a <= 1'b1;
				st_rreq_b <= 1'b1;
				out_busy_r <= 1'b1;
				out_req_valid_r <= 1'b1;
				out_req_write_r <= 1'b0;
			end
			case (st)
			IDLE: ;
			RREQ: begin
				if (req_ready) begin
					st <= RWAIT;
					st_rreq_a <= 1'b0;
					st_rreq_b <= 1'b0;
					out_req_valid_r <= 1'b0;
				end
			end
			RWAIT: if (rsp_valid && !rsp_write) begin
				if (abort_eff) begin
					st <= IDLE;
					out_busy_r <= 1'b0;
				end else if (rsp_error) begin
					at_error <= 1'b1;
					st <= IDLE;
					out_busy_r <= 1'b0;
				end else begin
					st <= CALC;
				end
			end
			CALC: begin
				if (abort_eff) begin
					st <= IDLE;
					out_busy_r <= 1'b0;
				end else begin
					st <= CALC2;
				end
			end
			CALC2: begin
				if (abort_eff) begin
					st <= IDLE;
					out_busy_r <= 1'b0;
				end else begin
					st <= WREQ;
					out_req_valid_r <= 1'b1;
					out_req_write_r <= 1'b1;
				end
			end
			WREQ: if (req_ready) begin
				st <= WWAIT;
				out_req_valid_r <= 1'b0;
				out_req_write_r <= 1'b0;
			end
			WWAIT: ;
			default: begin
				st <= IDLE;
				out_busy_r <= 1'b0;
				out_req_valid_r <= 1'b0;
				out_req_write_r <= 1'b0;
			end
			endcase
			if (st_wwait_g[0] && rsp_valid && rsp_write) begin
				if (!abort_eff)
					at_error <= rsp_error;
				st <= IDLE;
				out_busy_r <= 1'b0;
			end
			if (st_wreq_fsm_r && req_ready)
				st_wreq_fsm_r <= 1'b0;
			else if (st_calc2_en_r[2])
				st_wreq_fsm_r <= !abort_eff;
		end
	end

	always @(posedge clk or negedge rst_idle0) begin
		if (!rst_idle0) begin
			st_idle_g[9:0] <= 10'h3FF;
		end else begin
			if (st_idle_g[0] && any && rst_rel_q[0])
				st_idle_g[4:0] <= 5'd0;
			else if ((st_rwait_g[13] && rsp_valid && !rsp_write && (rsp_error || abort_eff_id0a)) ||
			         (abort_eff_id0a && (st_calc_en_r[0] || st_calc2_en_r[0])) ||
			         (st_wwait_g[4] && rsp_valid && rsp_write))
				st_idle_g[4:0] <= 5'h1F;
			if (st_idle_g[5] && any && rst_rel_q[0])
				st_idle_g[9:5] <= 5'd0;
			else if ((st_rwait_g[13] && rsp_valid && !rsp_write && (rsp_error || abort_eff_id0b)) ||
			         (abort_eff_id0b && (st_calc_en_r[0] || st_calc2_en_r[0])) ||
			         (st_wwait_g[4] && rsp_valid && rsp_write))
				st_idle_g[9:5] <= 5'h1F;
		end
	end

	always @(posedge clk or negedge rst_idle1) begin
		if (!rst_idle1) begin
			st_idle_g[21:10] <= 12'hFFF;
		end else begin
			if (st_idle_g[18] && any && rst_rel_q[1])
				st_idle_g[15:10] <= 6'd0;
			else if ((st_rwait_g[14] && rsp_valid && !rsp_write && (rsp_error || abort_eff_id1a)) ||
			         (abort_eff_id1a && (st_calc_en_r[1] || st_calc2_en_r[1])) ||
			         (st_wwait_g[5] && rsp_valid && rsp_write))
				st_idle_g[15:10] <= 6'h3F;
			if (take_clr_idle)
				st_idle_g[21:16] <= 6'd0;
			else if ((st_rwait_g[14] && rsp_valid && !rsp_write && (rsp_error || abort_eff_id1b)) ||
			         (abort_eff_id1b && (st_calc_en_r[1] || st_calc2_en_r[1])) ||
			         (st_wwait_g[5] && rsp_valid && rsp_write))
				st_idle_g[21:16] <= 6'h3F;
		end
	end

	always @(posedge clk or negedge rst_rw) begin
		if (!rst_rw) begin
			st_rwait_g <= 15'd0;
		end else begin
			if (st_rreq_a && req_ready)
				st_rwait_g[7:0] <= 8'hFF;
			else if (st_rwait_g[0] && rsp_valid && !rsp_write)
				st_rwait_g[7:0] <= 8'd0;

			if (st_rreq_b)
				st_rwait_g[14:8] <= 7'h7F;
			else if (st_calc_en_r[2] || st_idle_g[1])
				st_rwait_g[14:8] <= 7'd0;
		end
	end

	always @(posedge clk or negedge rst_c1) begin
		if (!rst_c1) begin
			st_calc_g    <= 2'd0;
			st_calc_en_r <= 4'd0;
		end else begin
			if (st_rwait_g[12] && rsp_valid && !rsp_write && !rsp_error && !abort_eff_c1)
				st_calc_en_r <= 4'hF;
			else
				st_calc_en_r <= 4'd0;

			if (st_rwait_g[8])
				st_calc_g <= 2'b11;
			else if (st_calc_en_r[0] || st_idle_g[18])
				st_calc_g <= 2'd0;
		end
	end

	always @(posedge clk or negedge rst_c2) begin
		if (!rst_c2) begin
			st_calc2_g    <= 12'd0;
			st_calc2_en_r <= 3'd0;
		end else begin
			if (st_calc_en_r[0]) begin
				st_calc2_g[5:0] <= abort_eff_c2a ? 6'd0 : 6'h3F;
				st_calc2_en_r[0] <= !abort_eff_c2a;
			end else begin
				if (st_calc2_en_r[0]) st_calc2_g[5:0] <= 6'd0;
				st_calc2_en_r[0] <= 1'b0;
			end
			if (st_calc_en_r[1]) begin
				st_calc2_g[11:6] <= abort_eff_c2b ? 6'd0 : 6'h3F;
				st_calc2_en_r[1] <= !abort_eff_c2b;
			end else begin
				if (st_calc2_en_r[1]) st_calc2_g[11:6] <= 6'd0;
				st_calc2_en_r[1] <= 1'b0;
			end
			st_calc2_en_r[2] <= st_calc_en_r[2] && !abort_eff_c2b;
		end
	end

	always @(posedge clk or negedge rst_be) begin
		if (!rst_be)
			st_calc_be_g <= {N_BE_SL{1'b0}};
		else begin
			if (st_rwait_g[9])
				st_calc_be_g[N_BE_SL/2-1:0] <= {(N_BE_SL/2){1'b1}};
			else if (st_calc_en_r[3] || st_idle_g[16])
				st_calc_be_g[N_BE_SL/2-1:0] <= {(N_BE_SL/2){1'b0}};
			if (st_rwait_g[10])
				st_calc_be_g[N_BE_SL-1:N_BE_SL/2] <= {(N_BE_SL - N_BE_SL/2){1'b1}};
			else if (st_calc_en_r[1] || st_idle_g[17])
				st_calc_be_g[N_BE_SL-1:N_BE_SL/2] <= {(N_BE_SL - N_BE_SL/2){1'b0}};
		end
	end

	always @(posedge clk or negedge rst_wr) begin
		if (!rst_wr) begin
			st_wreq_g  <= {N_BE_SL{1'b0}};
			rreq_clr_r <= 4'd0;
		end else begin
			if (st_calc2_en_r[1])
				st_wreq_g[N_BE_SL/2-1:0] <= abort_eff_wra ? {(N_BE_SL/2){1'b0}} : {(N_BE_SL/2){1'b1}};
			else if (st_wwait_g[2])
				st_wreq_g[N_BE_SL/2-1:0] <= {(N_BE_SL/2){1'b0}};
			if (st_calc2_en_r[2])
				st_wreq_g[N_BE_SL-1:N_BE_SL/2] <= abort_eff_wrb ? {(N_BE_SL - N_BE_SL/2){1'b0}} : {(N_BE_SL - N_BE_SL/2){1'b1}};
			else if (st_wwait_g[3])
				st_wreq_g[N_BE_SL-1:N_BE_SL/2] <= {(N_BE_SL - N_BE_SL/2){1'b0}};

			if (st_idle_g[19] && any)
				rreq_clr_r <= 4'hF;
			else
				rreq_clr_r <= 4'd0;
		end
	end

	always @(posedge clk or negedge rst_ww) begin
		if (!rst_ww)
			st_wwait_g <= 6'd0;
		else if (st_wreq_fsm_r && req_ready)
			st_wwait_g <= 6'h3F;
		else if ((st_idle_g[0] && st_wwait_g[0]) || (st_wwait_g[0] && rsp_valid && rsp_write))
			st_wwait_g <= 6'd0;
	end

	always @(posedge clk or negedge rst_old0) begin
		if (!rst_old0)
			at_old[15:0] <= 16'd0;
		else begin
			if (rreq_clr_r[0]) at_old[7:0]  <= 8'd0;
			if (rreq_clr_r[1]) at_old[15:8] <= 8'd0;
			if (st_calc2_g[8])  at_old[7:0]  <= rold_cmp[7:0];
			if (st_calc2_g[9])  at_old[15:8] <= rold_cmp[15:8];
		end
	end

	always @(posedge clk or negedge rst_old1) begin
		if (!rst_old1)
			at_old[31:16] <= 16'd0;
		else begin
			if (rreq_clr_r[2]) at_old[23:16] <= 8'd0;
			if (rreq_clr_r[3]) at_old[31:24] <= 8'd0;
			if (st_calc2_g[10]) at_old[23:16] <= rold_cmp[23:16];
			if (st_calc2_g[11]) at_old[31:24] <= rold_cmp[31:24];
		end
	end

	always @(posedge clk) begin
		/* Unconditional 1-level rwi and 2-level rr replication (fanout <= 8 per FF) */
		for (ir = 0; ir < 32; ir = ir + 1)
			rwi_sl[ir*WW +: WW] <= rwi_g[(ir / 8)*WW +: WW];
		rr_m <= {2{rr}};
		for (ir = 0; ir < 16; ir = ir + 1)
			rr_g[ir*AW +: AW] <= rr_m[(ir / 8)*AW +: AW];

		if (take_commit)
			rr <= pg0;

		/* Sliced IDLE capture (<= 12 FFs per st_idle_g bit -> FO <= 16) */
		if (st_idle_g[18]) begin
			rop_q[15:8] <= {2{pick_op_q}};
		end
		if (st_idle_g[1]) begin
			rwi_g[0*WW +: WW] <= badr_rwi[WW-1:0];
			rwi_g[1*WW +: WW] <= badr_rwi[WW-1:0];
		end
		if (st_idle_g[16]) begin
			rwi_g[2*WW +: WW] <= badr_rwi[WW-1:0];
			rwi_g[3*WW +: WW] <= badr_rwi[WW-1:0];
		end
		if (st_idle_g[2])
			rline[LA_W-1:LA_W-7] <= badr_ext_hi[ADDR_W-1:LINE_SHIFT+LA_W-7];
		if (st_idle_g[20])
			rline[LA_W-8:LA_W/2] <= badr_ext_hi[LINE_SHIFT+LA_W-8:LINE_SHIFT+LA_W/2];
		if (st_idle_g[3])
			rline[LA_W/2-1:7] <= badr_ext_lo[LINE_SHIFT+LA_W/2-1:LINE_SHIFT+7];
		if (st_idle_g[21])
			rline[6:0] <= badr_ext_lo[LINE_SHIFT+6:LINE_SHIFT];
		if (st_idle_g[4])
			ra_ar[7:0] <= pick_a_ar_lo[7:0];
		if (st_idle_g[5])
			ra_ar[15:8] <= pick_a_ar_lo[15:8];
		if (st_idle_g[6])
			ra_ar[23:16] <= pick_a_ar_hi[23:16];
		if (st_idle_g[7])
			ra_ar[31:24] <= pick_a_ar_hi[31:24];
		if (st_idle_g[8])
			ra_cmp[7:0] <= pick_a_cmp_lo[7:0];
		if (st_idle_g[9])
			ra_cmp[15:8] <= pick_a_cmp_lo[15:8];
		if (st_idle_g[10])
			ra_cmp[23:16] <= pick_a_cmp_hi[23:16];
		if (st_idle_g[11])
			ra_cmp[31:24] <= pick_a_cmp_hi[31:24];
		if (st_idle_g[12])
			rb[7:0] <= pick_b_lo[7:0];
		if (st_idle_g[13])
			rb[15:8] <= pick_b_lo[15:8];
		if (st_idle_g[14])
			rb[23:16] <= pick_b_hi[23:16];
		if (st_idle_g[15])
			rb[31:24] <= pick_b_hi[31:24];
		if (st_idle_g[19]) begin
			rstage <= pick_stage;
			rop <= pick_op;
		end
		if (st_idle_g[17]) begin
			rop_q[7:0]  <= {2{pick_op_q}};
			rwi_be_copy <= badr_rwi[WW-1:0];
		end
		if (take_rk)
			rk <= pg12;

		/* Sliced RWAIT rold capture (<= 8 FFs per rwait_ok_g bit -> FO <= 16) */
		if (rwait_ok_g[0]) rold_ar[7:0]    <= rword[7:0];
		if (rwait_ok_g[1]) rold_ar[15:8]   <= rword[15:8];
		if (rwait_ok_g[2]) rold_ar[23:16]  <= rword[23:16];
		if (rwait_ok_g[3]) rold_ar[31:24]  <= rword[31:24];
		if (rwait_ok_g[4]) rold_cmp[7:0]   <= rword[7:0];
		if (rwait_ok_g[5]) rold_cmp[15:8]  <= rword[15:8];
		if (rwait_ok_g[6]) rold_cmp[23:16] <= rword[23:16];
		if (rwait_ok_g[7]) rold_cmp[31:24] <= rword[31:24];

		/* Unconditional CALC1 ALU capture (no enable mux -> <= 11 cmos3, zero FO) */
		res_add_r <= as_add;
		res_sub_r <= as_sub;
		res_and_r <= rold_ar & ra_ar;
		res_or_r  <= rold_ar | ra_ar;
		res_xor_r <= rold_ar ^ ra_ar;

		if (st_calc_g[0]) begin
			cmp_gtu_q <= {4{cmp_gt_u}};
			cmp_ltu_q <= {4{cmp_lt_u}};
			cmp_cas_q <= {4{cmp_cas}};
		end
		if (st_calc_g[1]) begin
			cmp_gts_q <= {4{cmp_gt_s}};
			cmp_lts_q <= {4{cmp_lt_s}};
		end

		/* Sliced CALC2 write-word capture (<= 8 FFs per st_calc2_g bit -> FO <= 16) */
		if (st_calc2_g[0]) rword_new_0[7:0]   <= new_word[7:0];
		if (st_calc2_g[1]) rword_new_0[15:8]  <= new_word[15:8];
		if (st_calc2_g[2]) rword_new_0[23:16] <= new_word[23:16];
		if (st_calc2_g[3]) rword_new_0[31:24] <= new_word[31:24];
		if (st_calc2_g[4]) rword_new_1[7:0]   <= new_word[7:0];
		if (st_calc2_g[5]) rword_new_1[15:8]  <= new_word[15:8];
		if (st_calc2_g[6]) rword_new_1[23:16] <= new_word[23:16];
		if (st_calc2_g[7]) rword_new_1[31:24] <= new_word[31:24];
	end

	always @(posedge clk or negedge rst_rsp0) begin
		if (!rst_rsp0) begin
			at_rsp_valid <= {NATOM{1'b0}};
		end else begin
			at_rsp_valid <= {NATOM{1'b0}};
			for (ir = 0; ir < NATOM; ir = ir + 1) begin
				if (ir < 8) begin
					if (!abort_eff_rsp && ((st_rwait_g[10] && rsp_valid && !rsp_write && rsp_error) ||
					     (st_wwait_g[1] && rsp_valid && rsp_write)) && (rk == ir[AW-1:0]))
						at_rsp_valid[ir] <= 1'b1;
				end else begin
					if (!abort_eff_rsp && ((st_rwait_g[11] && rsp_valid && !rsp_write && rsp_error) ||
					     (st_wwait_g[2] && rsp_valid && rsp_write)) && (rk == ir[AW-1:0]))
						at_rsp_valid[ir] <= 1'b1;
				end
			end
		end
	end

	wire [LINE_BYTES-1:0] req_be_w;
	genvar gbe_o;
	generate
		for (gbe_o = 0; gbe_o < N_BE_SL; gbe_o = gbe_o + 1) begin : g_be_out
			localparam integer B0 = gbe_o * 8;
			localparam integer BW = (B0 + 8 <= LINE_BYTES) ? 8 : (LINE_BYTES - B0);
			assign req_be_w[B0 +: BW] = st_wreq_g[gbe_o] ? rbe[B0 +: BW] : {BW{1'b0}};
		end
	endgenerate
	assign busy = out_busy_r;
	assign req_valid = out_req_valid_r;
	assign req_write = out_req_write_r;
	assign req_line = rline;
	assign req_be = req_be_w;
	assign req_wdata = {{(WPL/2){rword_new_1}}, {(WPL - WPL/2){rword_new_0}}};
	assign req_tag = {6'd0, rstage};

	wire unused_ok = &{1'b0, rsp_tag, badr_hi[1:0], badr_lo[1:0], badr_rwi[31:WW], rop, rr,
		add_c1_0_unused, sub_b_unused, N_BE_SL[0], take_g[15:14], take_g[12:11], take_g[9:1],
		pg1, pg2, pg3, pg4, pg5, pg6, pg7, pg8, pg9, pg11, (ENABLE_INT64_ATOMIC != 0)};
endmodule

`default_nettype wire
