/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_exp_drain: the drain of atg_su_exp: picks the ended fragment warp
 * whose sequence number is the ROP's next one, sends its quads to the ROP
 * one beat per ex_ready, and releases the slots (xr_*).
 *
 * A quad goes out as one beat per colour attachment the warp exported
 * (d_rtw, ascending; d_rt names it), or as one beat without colour
 * (d_nocol) when the warp exported none.  d_first and d_lastb mark the
 * quad's first and last beat; ex_last is the last beat of the warp's last
 * quad (the quads with coverage, packed from lane 0).  atg_su_exp supplies
 * the selected warp's coverage and attachments (d_cov, d_rtw by d_warp)
 * and the beat's data (by d_warp, d_q, d_rt).
 *
 * States: IDLE →(an ended fragment warp whose number is ex_next)→ FIRST
 * (the first attachment) → DRAIN (one beat per ex_ready) →(last beat)→ RET
 * (xr_valid) → IDLE.  Vertex and compute warps release the cycle after
 * wc_end; a drain's release waits a cycle when both fall together.  See
 * spec/gpu/su/atg_su_exp_drain.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_exp_drain #(
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2	/* log2(NWARPS) */
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	/* The warps (snooped by atg_su_exp) */
	input wire fl_go,
	input wire [WARP_W-1:0] fl_slot,
	input wire [15:0] fl_seq,
	input wire wc_end,
	input wire [WARP_W-1:0] wc_warp,
	/* The draining warp (atg_su_exp's buffer, selected by d_warp) */
	input wire [31:0] d_cov,
	input wire [7:0] d_rtw,
	input wire [2:0] d_rtw_fl,
	input wire d_rtw_amo,
	output reg [WARP_W-1:0] d_warp,
	output reg [2:0] d_q,
	output reg [2:0] d_rt,
	(* keep = "true", dont_touch = "true" *)
	output wire [68*WARP_W-1:0] d_warp_rep,
	(* keep = "true", dont_touch = "true" *)
	output wire [172*3-1:0] d_q_rep,
	output wire d_first,
	output wire d_lastb,
	output wire d_nocol,
	/* To the ROP */
	output wire ex_valid,
	input wire ex_ready,
	output wire [15:0] ex_seq,
	output wire ex_last,
	input wire [15:0] ex_next,
	/* Slot release (atg_su_sched) */
	output wire xr_valid,
	output wire [WARP_W-1:0] xr_warp
);
	localparam [1:0] S_IDLE = 2'd0, S_FIRST = 2'd1, S_DRAIN = 2'd2, S_RET = 2'd3;

	(* dont_touch = "true" *)
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] rst_s0_n;
	wire [127:0] rst_s1_p;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) rst_s0_n <= 16'd0;
		else        rst_s0_n <= 16'hFFFF;
	end
	genvar gr_d0, gr_d1;
	generate
		for (gr_d0 = 0; gr_d0 < 16; gr_d0 = gr_d0 + 1) begin : g_rst_s1
			for (gr_d1 = 0; gr_d1 < 8; gr_d1 = gr_d1 + 1) begin : g_rst_b
				(* keep = "true", equivalent_register_removal = "no" *) reg rst_b_r;
				always @(posedge clk or negedge rst_s0_n[gr_d0]) begin
					if (!rst_s0_n[gr_d0]) rst_b_r <= 1'b1;
					else                  rst_b_r <= 1'b0;
				end
				assign rst_s1_p[gr_d0*8 + gr_d1] = rst_b_r;
			end
		end
	endgenerate

	(* max_fanout = 12 *) reg [NWARPS-1:0] frag, ended;
	wire [NWARPS*16-1:0] seq;
	(* max_fanout = 12 *) reg [1:0] st;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] st_fa, st_fb;
	(* max_fanout = 12 *) reg vx_v;	/* a vertex/compute warp's release, this cycle */
	(* max_fanout = 12 *) reg [WARP_W-1:0] vx_w;

	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_ed0, en_post_ed1, en_post_ed2, en_post_ed3;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_ed4, en_post_ed5, en_post_ed6, en_post_ed7, en_post_ed8, en_post_ed9, en_post_ed10, en_post_ed11, en_post_ed12, en_post_ed13, en_post_ed14;
	/* Pre-latched in S_FIRST for the draining warp (valid throughout S_DRAIN) */
	(* max_fanout = 12 *) reg [7:0] rtw_r;
	(* max_fanout = 12 *) reg [2:0] low_rtw_r;
	(* max_fanout = 12 *) reg       nocol_r;
	(* max_fanout = 12 *) reg [7:1] q_nz_r;
	(* max_fanout = 12 *) reg       d_lastb_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] d_q_ql;
	(* keep = "true" *) reg qlast_r;

	/* the attachments above and below the beat's (using registered rtw_r) */
	reg [7:0] above_m, below_m;
	integer ab;
	always @(*)
		for (ab = 0; ab < 8; ab = ab + 1) begin
			above_m[ab] = ab > d_rt;
			below_m[ab] = ab < d_rt;
		end
	(* keep = "true" *) wire [7:0] above = rtw_r & above_m;
	(* keep = "true" *) wire [7:0] below = rtw_r & below_m;
	wire [2:0] dq1 = {d_q[2] ^ (&d_q[1:0]), d_q[1] ^ d_q[0], ~d_q[0]};

	wire [7:1] q_nz = {
		|d_cov[31:28], |d_cov[27:24], |d_cov[23:20], |d_cov[19:16],
		|d_cov[15:12], |d_cov[11:8],  |d_cov[7:4]
	};
	(* keep = "true" *) wire qlast_lo = (dq1[1:0] == 2'd0) ? !q_nz_r[1] :
	                                    (dq1[1:0] == 2'd1) ? !q_nz_r[2] :
	                                    (dq1[1:0] == 2'd2) ? !q_nz_r[3] : !q_nz_r[4];
	(* keep = "true" *) wire qlast_hi = (dq1[1:0] == 2'd0) ? !q_nz_r[5] :
	                                    (dq1[1:0] == 2'd1) ? !q_nz_r[6] :
	                                    (dq1[1:0] == 2'd2) ? !q_nz_r[7] : 1'b1;
	(* keep = "true" *) wire qlast_next = dq1[2] ? qlast_hi : qlast_lo;
	(* keep = "true" *) wire qlast = qlast_r;

	(* keep = "true" *) wire above_lo_nz = |above[3:1];
	(* keep = "true" *) wire d_lastb_w   = d_lastb_r;

	(* keep = "true" *) wire [2:0] low_above = {
		!above_lo_nz,
		above[1] ? 1'b0 : (above[2] || above[3]) ? 1'b1 : (above[4] || above[5]) ? 1'b0 : 1'b1,
		above[1] || (!above[2] && (above[3] || (!above[4] && (above[5] || !above[6]))))
	};
	/* Fast <= 5 cmos3 at-most-one-bit check on 8b vector: avoids am_msb + second shifter before d_lastb_r. */
	function automatic at_most_one_8;
		input [7:0] v;
		reg gt1_lo, gt1_hi, any_lo, any_hi;
		begin
			any_lo = |v[3:0];
			any_hi = |v[7:4];
			gt1_lo = (v[3] & v[2]) | (v[1] & v[0]) | ((v[3] | v[2]) & (v[1] | v[0]));
			gt1_hi = (v[7] & v[6]) | (v[5] & v[4]) | ((v[7] | v[6]) & (v[5] | v[4]));
			at_most_one_8 = !(gt1_lo || gt1_hi || (any_lo && any_hi));
		end
	endfunction

	assign d_nocol = nocol_r;
	assign d_first = below == 8'd0;
	assign d_lastb = d_lastb_w;

	/* An ended fragment warp whose sequence number is the ROP's next one.
	 * Flat priority encoder over frag & ended & seq_eq_r (<= 5 cmos3). */
	reg [NWARPS-1:0] seq_eq_r;
	wire [NWARPS-1:0] cand_vec = frag & ended & seq_eq_r;
	wire cand_v = |cand_vec;
	wire [WARP_W-1:0] cand;
	generate
		if (NWARPS == 2) begin : g_cw2
			assign cand = !cand_vec[0] && cand_vec[1];
		end else if (NWARPS == 4) begin : g_cw4
			assign cand = {
				!cand_vec[0] && !cand_vec[1] && (cand_vec[2] || cand_vec[3]),
				(!cand_vec[0] && cand_vec[1]) || (!cand_vec[0] && !cand_vec[2] && cand_vec[3])
			};
		end else begin : g_cw8
			wire c_lo_nz = |cand_vec[3:0];
			wire [1:0] c_lo = {
				!cand_vec[0] && !cand_vec[1] && (cand_vec[2] || cand_vec[3]),
				(!cand_vec[0] && cand_vec[1]) || (!cand_vec[0] && !cand_vec[2] && cand_vec[3])
			};
			wire [1:0] c_hi = {
				!cand_vec[4] && !cand_vec[5] && (cand_vec[6] || cand_vec[7]),
				(!cand_vec[4] && cand_vec[5]) || (!cand_vec[4] && !cand_vec[6] && cand_vec[7])
			};
			assign cand = {!c_lo_nz, c_lo_nz ? c_lo : c_hi};
		end
	endgenerate

	(* keep = "true", equivalent_register_removal = "no" *) reg sess_abort_ex_r, sess_abort_xr_r;
	assign ex_valid = !sess_abort_ex_r && (st == S_DRAIN);
	(* dont_touch = "true" *)
	reg [WARP_W-1:0] d_warp_seq;
	(* keep = "true", equivalent_register_removal = "no" *) reg [WARP_W-1:0] d_warp_seq0, d_warp_seq1, d_warp_seq2, d_warp_seq3;
	assign ex_seq = {
		seq[{d_warp_seq3, 4'd12} +: 4],
		seq[{d_warp_seq2, 4'd8}  +: 4],
		seq[{d_warp_seq1, 4'd4}  +: 4],
		seq[{d_warp_seq0, 4'd0}  +: 4]
	};
	assign ex_last = d_lastb_w && qlast;
	assign xr_valid = !sess_abort_xr_r && (vx_v || st == S_RET);
	assign xr_warp = vx_v ? vx_w : d_warp;

	wire flr_lo_nz = |d_rtw[3:0];
	wire flr_hi_nz = |d_rtw[7:4];
	wire [1:0] flr_lo_idx = d_rtw[0] ? 2'd0 : d_rtw[1] ? 2'd1 : d_rtw[2] ? 2'd2 : 2'd3;
	wire [1:0] flr_hi_idx = d_rtw[4] ? 2'd0 : d_rtw[5] ? 2'd1 : d_rtw[6] ? 2'd2 : 2'd3;
	(* keep = "true" *) wire [2:0] first_low_rtw = flr_lo_nz ? {1'b0, flr_lo_idx} : (flr_hi_nz ? {1'b1, flr_hi_idx} : 3'd0);

	/* Balanced fanout trees for d_warp_rep (68*WARP_W FFs) and d_q_rep (172*3 FFs) <= 16 loads each */
	wire warp_ce_raw = (st == S_IDLE) && cand_v;
	wire q_ce_raw    = (st == S_DRAIN) && ex_ready && d_lastb_w && !qlast;
	wire [11:0] warp_ce_b;
	wire [42:0] q_clr_ce_b;
	wire [12*WARP_W-1:0] cand_b;
	wire [42:0] q_ce_b;
	wire [43*3-1:0] dq1_b;
	wire [7:0] q_clr_ce_mid = {8{warp_ce_raw}} & en_post_ed3[7:0];
	wire [7:0] q_ce_mid     = {8{q_ce_raw}}    & en_post_ed3[15:8];
	wire [2:0] dq1_mid_0 = dq1 & {3{en_post_ed2[6]}};
	wire [2:0] dq1_mid_1 = dq1 & {3{en_post_ed2[7]}};
	wire [2:0] dq1_mid_2 = dq1 & {3{en_post_ed2[8]}};
	wire [2:0] dq1_mid_3 = dq1 & {3{en_post_ed2[9]}};
	wire [2:0] dq1_mid_4 = dq1 & {3{en_post_ed2[10]}};
	wire [2:0] dq1_mid_5 = dq1 & {3{en_post_ed2[11]}};
	wire [2:0] dq1_mid_6 = dq1 & {3{en_post_ed2[12]}};
	wire [2:0] dq1_mid_7 = dq1 & {3{en_post_ed2[13]}};
	wire unused_ed_mid = &{1'b0, en_post_ed4, en_post_ed5, en_post_ed6, en_post_ed7, en_post_ed8, en_post_ed9, en_post_ed10, en_post_ed11, en_post_ed12, en_post_ed13, en_post_ed14, first_low_rtw, q_clr_ce_mid, q_ce_mid, dq1_mid_0, dq1_mid_1, dq1_mid_2, dq1_mid_3, dq1_mid_4, dq1_mid_5, dq1_mid_6, dq1_mid_7};
	genvar gdb_i;
	generate
		for (gdb_i = 0; gdb_i < 12; gdb_i = gdb_i + 1) begin : g_wrep_buf
			assign warp_ce_b[gdb_i]  = warp_ce_raw && en_post_ed0[gdb_i];
			assign cand_b[gdb_i*WARP_W +: WARP_W] = cand & {WARP_W{en_post_ed1[gdb_i]}};
		end
		for (gdb_i = 0; gdb_i < 43; gdb_i = gdb_i + 1) begin : g_qrep_buf
			wire en_qclr, en_qce, en_dq1;
			if (gdb_i < 16) begin : g_ed_lo
				assign en_qclr = en_post_ed7[gdb_i];
				assign en_qce  = en_post_ed4[gdb_i];
				assign en_dq1  = en_post_ed10[gdb_i];
			end else if (gdb_i < 32) begin : g_ed_mid
				assign en_qclr = en_post_ed8[gdb_i - 16];
				assign en_qce  = en_post_ed5[gdb_i - 16];
				assign en_dq1  = en_post_ed11[gdb_i - 16];
			end else begin : g_ed_hi
				assign en_qclr = en_post_ed9[gdb_i - 32];
				assign en_qce  = en_post_ed6[gdb_i - 32];
				assign en_dq1  = en_post_ed12[gdb_i - 32];
			end
			wire [2:0] dq1_src = (gdb_i < 6)  ? dq1_mid_0 : (gdb_i < 12) ? dq1_mid_1 :
			                     (gdb_i < 18) ? dq1_mid_2 : (gdb_i < 24) ? dq1_mid_3 :
			                     (gdb_i < 30) ? dq1_mid_4 : (gdb_i < 36) ? dq1_mid_5 :
			                     (gdb_i < 42) ? dq1_mid_6 : dq1_mid_7;
			assign q_clr_ce_b[gdb_i]   = q_clr_ce_mid[gdb_i / 6] && en_qclr;
			assign q_ce_b[gdb_i]       = q_ce_mid[gdb_i / 6] && en_qce;
			assign dq1_b[gdb_i*3 +: 3] = dq1_src & {3{en_dq1}};
		end
	endgenerate

	integer sqi;
	wire fl_go_ctl = fl_go && en_post_ed2[14];
	wire warp_ce_idle0 = warp_ce_raw && en_post_ed2[5];
	wire warp_ce_idle1 = warp_ce_raw && en_post_ed2[6];
	wire st_first_a = (st_fa == S_FIRST);
	wire st_first_b = (st_fb == S_FIRST);
	wire [NWARPS-1:0] fl_go_w [0:3];
	genvar gfgw, gfgn;
	generate
		for (gfgw = 0; gfgw < NWARPS; gfgw = gfgw + 1) begin : g_flgw
			for (gfgn = 0; gfgn < 4; gfgn = gfgn + 1) begin : g_flgn
				assign fl_go_w[gfgn][gfgw] = fl_go && (fl_slot == gfgw[WARP_W-1:0]) && en_post_ed0[(gfgw * 4 + gfgn) % 16] && en_post_ed2[gfgn];
			end
		end
	endgenerate
	wire [WARP_W-1:0] fl_slot_c = fl_slot & {WARP_W{en_post_ed2[4]}};
	always @(posedge clk or posedge rst_s1_p[0])  begin if (rst_s1_p[0])  en_post_ed0  <= 16'd0; else en_post_ed0  <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[1])  begin if (rst_s1_p[1])  en_post_ed1  <= 16'd0; else en_post_ed1  <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[2])  begin if (rst_s1_p[2])  en_post_ed2  <= 16'd0; else en_post_ed2  <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[3])  begin if (rst_s1_p[3])  en_post_ed3  <= 16'd0; else en_post_ed3  <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[4])  begin if (rst_s1_p[4])  en_post_ed4  <= 16'd0; else en_post_ed4  <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[5])  begin if (rst_s1_p[5])  en_post_ed5  <= 16'd0; else en_post_ed5  <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[6])  begin if (rst_s1_p[6])  en_post_ed6  <= 16'd0; else en_post_ed6  <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[7])  begin if (rst_s1_p[7])  en_post_ed7  <= 16'd0; else en_post_ed7  <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[8])  begin if (rst_s1_p[8])  en_post_ed8  <= 16'd0; else en_post_ed8  <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[9])  begin if (rst_s1_p[9])  en_post_ed9  <= 16'd0; else en_post_ed9  <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[10]) begin if (rst_s1_p[10]) en_post_ed10 <= 16'd0; else en_post_ed10 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[11]) begin if (rst_s1_p[11]) en_post_ed11 <= 16'd0; else en_post_ed11 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[12]) begin if (rst_s1_p[12]) en_post_ed12 <= 16'd0; else en_post_ed12 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[13]) begin if (rst_s1_p[13]) en_post_ed13 <= 16'd0; else en_post_ed13 <= 16'hFFFF; end
	always @(posedge clk or posedge rst_s1_p[14]) begin if (rst_s1_p[14]) en_post_ed14 <= 16'd0; else en_post_ed14 <= 16'hFFFF; end

	genvar g_sq, g_wr, g_qr;
	generate
		for (g_sq = 0; g_sq < NWARPS; g_sq = g_sq + 1) begin : g_seq_rst
			reg [15:0] seq_w_r;
			always @(posedge clk or posedge rst_s1_p[15 + g_sq]) begin
				if (rst_s1_p[15 + g_sq]) seq_w_r <= 16'd0;
				else begin
					if (fl_go_w[0][g_sq]) seq_w_r[3:0]   <= fl_seq[3:0];
					if (fl_go_w[1][g_sq]) seq_w_r[7:4]   <= fl_seq[7:4];
					if (fl_go_w[2][g_sq]) seq_w_r[11:8]  <= fl_seq[11:8];
					if (fl_go_w[3][g_sq]) seq_w_r[15:12] <= fl_seq[15:12];
				end
			end
			assign seq[g_sq*16 +: 16] = seq_w_r;
		end
		for (g_wr = 0; g_wr < 68; g_wr = g_wr + 8) begin : g_dwrep_rst
			localparam integer WR_N = ((g_wr + 8) <= 68) ? 8 : (68 - g_wr);
			(* keep = "true", dont_touch = "true" *) reg [WR_N*WARP_W-1:0] dwrep_sl;
			integer wi;
			always @(posedge clk or posedge rst_s1_p[19 + (g_wr / 8)]) begin
				if (rst_s1_p[19 + (g_wr / 8)])
					dwrep_sl <= {(WR_N*WARP_W){1'b0}};
				else begin
					for (wi = 0; wi < WR_N; wi = wi + 1)
						if (warp_ce_b[(g_wr + wi) / 6])
							dwrep_sl[wi*WARP_W +: WARP_W] <= cand_b[((g_wr + wi) / 6)*WARP_W +: WARP_W];
				end
			end
			assign d_warp_rep[g_wr*WARP_W +: WR_N*WARP_W] = dwrep_sl;
		end
		for (g_qr = 0; g_qr < 172; g_qr = g_qr + 5) begin : g_dqrep_rst
			localparam integer QR_N = ((g_qr + 5) <= 172) ? 5 : (172 - g_qr);
			(* keep = "true", dont_touch = "true" *) reg [QR_N*3-1:0] dqrep_sl;
			integer qi;
			always @(posedge clk or posedge rst_s1_p[28 + (g_qr / 5)]) begin
				if (rst_s1_p[28 + (g_qr / 5)])
					dqrep_sl <= {(QR_N*3){1'b0}};
				else begin
					for (qi = 0; qi < QR_N; qi = qi + 1)
						if (q_clr_ce_b[(g_qr + qi) / 4])
							dqrep_sl[qi*3 +: 3] <= 3'd0;
						else if (q_ce_b[(g_qr + qi) / 4])
							dqrep_sl[qi*3 +: 3] <= dq1_b[((g_qr + qi) / 4)*3 +: 3];
				end
			end
			assign d_q_rep[g_qr*3 +: QR_N*3] = dqrep_sl;
		end
	endgenerate

	wire sa_ed_a = sess_abort && en_post_ed1[12];
	wire sa_ed_b = sess_abort && en_post_ed1[13];
	wire sa_ed_c = sess_abort && en_post_ed1[14];

	always @(posedge clk or posedge rst_s1_p[68]) begin
		if (rst_s1_p[68]) begin
			sess_abort_ex_r <= 1'b0;
			sess_abort_xr_r <= 1'b0;
		end else begin
			sess_abort_ex_r <= sess_abort;
			sess_abort_xr_r <= sess_abort;
		end
	end

	always @(posedge clk or posedge rst_s1_p[63]) begin
		if (rst_s1_p[63]) begin
			frag            <= {NWARPS{1'b0}};
			ended           <= {NWARPS{1'b0}};
			seq_eq_r        <= {NWARPS{1'b0}};
			vx_v            <= 1'b0;
			vx_w            <= {WARP_W{1'b0}};
		end else begin
			if (sa_ed_a) begin
				frag  <= {NWARPS{1'b0}};
				ended <= {NWARPS{1'b0}};
			end else begin
				if (wc_end && frag[wc_warp])
					ended[wc_warp] <= 1'b1;
				if (fl_go_ctl) begin
					frag[fl_slot_c]  <= 1'b1;
					ended[fl_slot_c] <= 1'b0;
				end
				if (st == S_RET && !vx_v) begin
					frag[d_warp]  <= 1'b0;
					ended[d_warp] <= 1'b0;
				end
			end
			if (sa_ed_b) begin
				seq_eq_r <= {NWARPS{1'b0}};
				vx_v     <= 1'b0;
			end else begin
				for (sqi = 0; sqi < NWARPS; sqi = sqi + 1)
					seq_eq_r[sqi] <= (st == S_IDLE || st == S_RET) && (seq[sqi*16 +: 16] == ex_next);
				vx_v <= wc_end && !frag[wc_warp];
				vx_w <= wc_warp;
			end
		end
	end

	always @(posedge clk or posedge rst_s1_p[64]) begin
		if (rst_s1_p[64]) begin
			st    <= S_IDLE;
			st_fa <= S_IDLE;
			st_fb <= S_IDLE;
			d_q   <= 3'd0;
			d_q_ql<= 3'd0;
			qlast_r <= 1'b1;
		end else if (sa_ed_c) begin
			st    <= S_IDLE;
			st_fa <= S_IDLE;
			st_fb <= S_IDLE;
		end else begin
			if (st_first_b)
				qlast_r <= !q_nz[1];
			case (st)
			S_IDLE: if (warp_ce_idle1) begin
				d_q    <= 3'd0;
				d_q_ql <= 3'd0;
				st     <= S_FIRST;
				st_fa  <= S_FIRST;
				st_fb  <= S_FIRST;
			end
			S_FIRST: begin
				st    <= S_DRAIN;
				st_fa <= S_DRAIN;
				st_fb <= S_DRAIN;
			end
			S_DRAIN: if (ex_ready) begin
				if (d_lastb_w && qlast) begin
					st    <= S_RET;
					st_fa <= S_RET;
					st_fb <= S_RET;
				end else if (d_lastb_w && !qlast) begin
					if (en_post_ed2[15]) begin
						d_q    <= dq1_b[0 +: 3];
						d_q_ql <= dq1_b[0 +: 3];
					end
					if (en_post_ed2[14])
						qlast_r <= qlast_next;
				end
			end
			default: if (!vx_v) begin
				st    <= S_IDLE;
				st_fa <= S_IDLE;
				st_fb <= S_IDLE;
			end
			endcase
		end
	end

	always @(posedge clk or posedge rst_s1_p[65]) begin
		if (rst_s1_p[65]) begin
			d_warp      <= {WARP_W{1'b0}};
			d_warp_seq  <= {WARP_W{1'b0}};
			d_warp_seq0 <= {WARP_W{1'b0}};
			d_warp_seq1 <= {WARP_W{1'b0}};
			d_warp_seq2 <= {WARP_W{1'b0}};
			d_warp_seq3 <= {WARP_W{1'b0}};
		end else if (st == S_IDLE && warp_ce_idle0) begin
			d_warp      <= cand_b[0 +: WARP_W];
			d_warp_seq  <= cand_b[0 +: WARP_W];
			d_warp_seq0 <= cand_b[0 +: WARP_W];
			d_warp_seq1 <= cand_b[0 +: WARP_W];
			d_warp_seq2 <= cand_b[0 +: WARP_W];
			d_warp_seq3 <= cand_b[0 +: WARP_W];
		end
	end

	always @(posedge clk or posedge rst_s1_p[66]) begin
		if (rst_s1_p[66]) begin
			d_rt      <= 3'd0;
			rtw_r     <= 8'd0;
			low_rtw_r <= 3'd0;
			nocol_r   <= 1'b1;
		end else begin
			if (st_first_a) begin
				rtw_r     <= d_rtw;
				low_rtw_r <= d_rtw_fl;
				nocol_r   <= (d_rtw == 8'd0);
			end
			if (st_first_b)
				d_rt <= d_rtw_fl;
			else if (st == S_DRAIN && ex_ready) begin
				if (!d_lastb_w)
					d_rt <= low_above;
				else if (!qlast && en_post_ed2[14])
					d_rt <= low_rtw_r;
			end
		end
	end

	always @(posedge clk or posedge rst_s1_p[67]) begin
		if (rst_s1_p[67]) begin
			q_nz_r    <= 7'd0;
			d_lastb_r <= 1'b1;
		end else begin
			if (st_first_b) begin
				q_nz_r    <= q_nz;
				d_lastb_r <= d_rtw_amo;
			end else if (st == S_DRAIN && ex_ready) begin
				if (!d_lastb_w)
					d_lastb_r <= at_most_one_8(above);
				else if (!qlast && en_post_ed2[14])
					d_lastb_r <= at_most_one_8(rtw_r);
			end
		end
	end

	wire unused_ok = &{1'b0, d_cov[3:0], rst_s1_p[127:69], en_post_ed1[15], d_q_ql, d_warp_seq};
endmodule

`default_nettype wire
